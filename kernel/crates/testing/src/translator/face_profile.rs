//! Faces of the model as the profile of an extrude, a revolve or a sweep of the program: CADFS takes a
//! planar face (`CAP_FACE`, `SWEPT_FACE`, `SPLIT`, `COPY` … of a feature) among the regions of its `entities`. The
//! kernel's tool features take regions of sketches, so the translation builds what CADFS builds from
//! them: per face a sketch on it into which the face is projected (`Convert`, as a sketch on a face gets the edges of
//! its face, [`Builder::imprint`]), and as the profile the regions of that sketch that lie in the face, its area without
//! its holes. The entities of the projection carry the edges of the face as their sources, so a later query that names
//! the faces swept from them by the entities those edges come from finds them, as for an imprint.

use pm_face_algorithms::{Containment, FaceAlgorithmsFaceRef};
use pm_features::prelude::*;
use pm_features::{BasePlane, Feature, FeatureFailure, Located, Need, PlaneChoice, SketchFeature};
use pm_geometry::Surface;
use pm_naming::{Name, Reference, Token};
use pm_numerics::Vec2;
use pm_sketch::{DerivationKind, Sketch, SketchEdit};

use super::{Builder, TranslationError, flattened_union, kind_of, query_error, reference, syntax};
use crate::featurescript::Expr;

impl Builder<'_> {
    /// The profiles of the union `entities` of a tool feature of the program, grouped as the kernel's features take
    /// them: the regions its sketch queries name, grouped by sketch ([`Builder::regions`]), then per face of the model
    /// it names ([`is_model_face`]) the regions of a sketch on the face that lie in it ([`Builder::face_regions`]). The
    /// sketches on the faces are inserted into the part before the feature.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for anything but a union; those of [`Builder::regions`],
    /// [`Builder::face_names`] and [`Builder::face_regions`].
    ///
    /// # Cost
    /// That of [`Builder::regions`]; per face a sketch, its regeneration and a classification of a point per region.
    pub(super) fn profile_groups(
        &mut self,
        entities: &Expr,
    ) -> Result<Result<Vec<Vec<Reference>>, FeatureFailure>, TranslationError> {
        let Expr::Call(f, args) = entities else {
            return Err(syntax("a union of regions"));
        };
        let [Expr::List(queries)] = args.as_slice() else {
            return Err(syntax("a union of regions"));
        };
        if f != "qUnion" {
            return Err(syntax("a union of regions"));
        }
        let (faces, regions): (Vec<Expr>, Vec<Expr>) = flattened_union(queries).into_iter().partition(is_model_face);
        let mut groups = if regions.is_empty() {
            Vec::new()
        } else {
            self.regions(&Expr::Call("qUnion".to_string(), vec![Expr::List(regions)]))?
        };
        let mut named: Vec<Name> = Vec::new();
        for query in &faces {
            for name in self.face_names(query)? {
                if !named.contains(&name) {
                    named.push(name);
                }
            }
        }
        for name in named {
            let face = reference(self.state(), name)?;
            match self.face_regions(&face)? {
                Ok(regions) if regions.is_empty() => return Err(query_error("a region in a face", entities)),
                Ok(regions) => groups.push(regions),
                Err(failure) => return Ok(Err(failure)),
            }
        }
        Ok(Ok(groups))
    }

    /// The regions of a new sketch on the planar face `face` into which the face is projected (`Convert`) that lie in
    /// the face: a point inside each region ([`pm_sketch::Region::interior_points`]) classified against the face. The
    /// sketch is inserted at the end of the part and regenerated.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a face that gives no frame of a sketch (no plane);
    /// [`TranslationError::Query`] for a face that does not resolve. The failure of the sketch as it regenerates is
    /// returned as such.
    ///
    /// # Cost
    /// The projection of the edges of the face, the regeneration of the sketch, and per region the classification of
    /// one point against the face.
    fn face_regions(&mut self, face: &Reference) -> Result<Result<Vec<Reference>, FeatureFailure>, TranslationError> {
        let frame = self
            .face_frame(face)
            .ok_or_else(|| TranslationError::Unsupported("a profile of a face that is no plane".to_string()))?;
        let state = self.state();
        let resolution = face
            .resolve(state, Need::One)
            .map_err(|e| TranslationError::Query(format!("a face of a profile: {e:?}")))?;
        let Some(&Located::Face(id)) = resolution.hits.first() else {
            return Err(TranslationError::Query("a face of a profile".to_string()));
        };
        let derived = state
            .derived(DerivationKind::Convert, &resolution.hits, &frame)
            .map_err(|e| TranslationError::Query(format!("the projection of a face: {e:?}")))?;
        let name = self.part.new_feature_name(Token::Sketch);
        let edits = [SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: vec![face.clone()],
            construction: false,
            derived,
        }];
        let blank = Sketch::new(name.clone(), BasePlane::Top.frame(false));
        let (sketch, _) = blank
            .edit(&edits)
            .map_err(|e| TranslationError::Query(format!("the projection of a face: {e:?}")))?;
        let at = self.part.insert(Feature::Sketch(SketchFeature::new(
            name.clone(),
            PlaneChoice::On(face.clone()),
            false,
            sketch,
        )));
        if let Err(failure) = self.part.regenerate(at) {
            return Ok(Err(failure));
        }
        let state = self.state();
        let entry = state
            .sketch(&name)
            .ok_or_else(|| TranslationError::Query("the sketch of a face".to_string()))?;
        let world_face = state.world().face(id);
        let Surface::Plane(_) = world_face.surface() else {
            return Err(TranslationError::Unsupported(
                "a profile of a face that is no plane".to_string(),
            ));
        };
        let mut inside = Vec::new();
        for region in &entry.regions {
            let within = region.interior_points().find_map(|p| {
                let point = entry.sketch.frame().global(p);
                let uv = world_face.surface().uv_of(point, Vec2::ZERO)?;
                match world_face.classify(uv) {
                    Containment::Inside => Some(true),
                    Containment::Outside => Some(false),
                    // A point on an edge tells nothing; the next point inside the region decides.
                    Containment::Boundary(..) => None,
                }
            });
            if within == Some(true) {
                inside.push(reference(state, region.name.clone())?);
            }
        }
        Ok(Ok(inside))
    }
}

/// True if `query` names faces of the model, not regions of a sketch: a `makeQuery` of `FACE` of an operation that is
/// no imprint of a sketch.
pub(super) fn is_model_face(query: &Expr) -> bool {
    let Expr::Call(f, args) = query else {
        return false;
    };
    f == "makeQuery"
        && matches!(args.get(2), Some(Expr::Name(n)) if n == "FACE")
        && kind_of(args) != Some("IMPRINT")
        && !args
            .first()
            .and_then(Expr::feature_id)
            .is_some_and(|(_, op)| op == "imprint")
}

#[cfg(test)]
mod tests {
    use super::super::tests::{ALL_REGIONS, assert_volumes, extrude, extrude_query, rectangle, translate};
    use super::*;

    /// The box 20 × 10 × 5 of [`rectangle`] extruded by `F1`, and the extrude `F2` of its top face by 3 with `more`.
    fn on_top(more: &str) -> String {
        let top = extrude_query("CAP_FACE", "FACE", &["E0"], ", \"isStart\" : false");
        format!(
            "{}\n{}\nextrude(context, id + \"F2\", {{\"entities\" : qUnion([{top}]), \"depth\" : 3 * mm{more}}});",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0)
        )
    }

    #[test]
    fn a_face_of_the_model_among_the_regions_is_extruded_by_its_area() {
        let new = translate(&on_top("")).expect("translated");
        assert!(new.result.is_ok(), "{:?}", new.result.as_ref().err().map(|f| &f.error));
        assert_volumes(&new, &[600.0, 1000.0]);
        let added = translate(&on_top(", \"operationType\" : NewBodyOperationType.ADD")).expect("translated");
        assert_volumes(&added, &[1600.0]);
    }

    #[test]
    fn a_query_of_a_face_of_the_model_is_no_region_query() {
        let query = |op: &str, kind: &str| {
            Expr::Call(
                "makeQuery".to_string(),
                vec![
                    Expr::Add(
                        Box::new(Expr::Name("id".to_string())),
                        Box::new(Expr::String(op.to_string())),
                    ),
                    Expr::String(kind.to_string()),
                    Expr::Name("FACE".to_string()),
                    Expr::Map(Vec::new()),
                ],
            )
        };
        assert!(is_model_face(&query("F1.opExtrude", "CAP_FACE")));
        assert!(!is_model_face(&query("F0.imprint", "IMPRINT")));
    }
}
