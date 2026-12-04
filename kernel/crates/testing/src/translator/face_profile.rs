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
use pm_sketch::{DerivationKind, Sketch, SketchEdit, SketchSpace};

use super::{Builder, TranslationError, flattened_union, is_body_face_query, query_error, reference, syntax};
use crate::featurescript::Expr;

/// The profiles of the union of a tool feature of the program, grouped as the kernel's features take them
/// ([`Builder::profile_groups`]).
///
/// # Invariants
/// `groups` is not empty unless the union names no region, and `leading` indexes a group where it is not; both made
/// by [`Builder::profile_groups`].
pub(super) struct ProfileGroups {
    /// The regions of one sketch per group, those of sketches of the program first, then those of the faces of the
    /// model.
    pub(super) groups: Vec<Vec<Reference>>,
    /// The group of the first query of the union, whose plane gives the direction of an extrude of all groups: the
    /// first group of a face of the model if the union begins with a face query, the first group otherwise (that of
    /// the sketch of the first region query, unless it names no region).
    pub(super) leading: usize,
}

impl Builder<'_> {
    /// The profiles of the union `entities` of a tool feature of the program, grouped as the kernel's features take
    /// them: the regions its sketch queries name, grouped by sketch ([`Builder::regions`]), then per face of the model
    /// it names ([`is_body_face_query`]) the regions of a sketch on the face that lie in it ([`Builder::face_regions`]). The
    /// sketches on the faces are inserted into the part before the feature. The group of the first query of the union
    /// leads ([`ProfileGroups::leading`]).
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
    ) -> Result<Result<ProfileGroups, FeatureFailure>, TranslationError> {
        let Expr::Call(f, args) = entities else {
            return Err(syntax("a union of regions"));
        };
        let [Expr::List(queries)] = args.as_slice() else {
            return Err(syntax("a union of regions"));
        };
        if f != "qUnion" {
            return Err(syntax("a union of regions"));
        }
        let queries = flattened_union(queries);
        let face_first = queries.first().is_some_and(is_body_face_query);
        let (faces, regions): (Vec<Expr>, Vec<Expr>) = queries.into_iter().partition(is_body_face_query);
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
        // The first face query names the first of the faces, whose group follows those of the regions.
        let leading = if face_first { groups.len() } else { 0 };
        for name in named {
            let face = reference(self.state(), name)?;
            match self.face_regions(&face)? {
                Ok(regions) if regions.is_empty() => return Err(query_error("a region in a face", entities)),
                Ok(regions) => groups.push(regions),
                Err(failure) => return Ok(Err(failure)),
            }
        }
        Ok(Ok(ProfileGroups { groups, leading }))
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
            .derived(
                DerivationKind::Convert,
                &resolution.hits,
                &frame,
                SketchSpace::Planar,
                None,
            )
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

#[cfg(test)]
mod tests {
    use super::super::tests::{ALL_REGIONS, assert_volumes, extrude, extrude_query, rectangle, translate, volumes};
    use super::*;
    use crate::runner::figures;
    use crate::translator::Translation;
    use pm_features::{FeatureError, ParameterError};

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

    /// The box of [`on_top`] with the extrude `F2` of `faces` (a union of queries) by 3, added.
    fn added_faces(faces: &str) -> String {
        format!(
            "{}\n{}\nextrude(context, id + \"F2\", {{\"entities\" : qUnion([{faces}]), \"depth\" : 3 * mm, \
             \"operationType\" : NewBodyOperationType.ADD}});",
            rectangle(""),
            extrude("F1", ALL_REGIONS, 5.0)
        )
    }

    /// The bottom and top of the box of the only body of `translation`.
    fn heights(translation: &Translation) -> (f64, f64) {
        let state = translation.part.current();
        let [body] = state.bodies() else {
            panic!("one body, not {}", state.bodies().len());
        };
        let figures = figures(state.world().body(*body)).expect("measurable");
        (figures.min[2], figures.max[2])
    }

    #[test]
    fn the_faces_of_one_extrude_go_in_the_direction_of_the_first() {
        let top = extrude_query("CAP_FACE", "FACE", &["E0"], ", \"isStart\" : false");
        let bottom = extrude_query("CAP_FACE", "FACE", &["E0"], ", \"isStart\" : true");
        // The top first: both go up, the bottom into the box, where it adds nothing.
        let up = translate(&added_faces(&format!("{top}, {bottom}"))).expect("translated");
        assert!(up.result.is_ok(), "{:?}", up.result.as_ref().err().map(|f| &f.error));
        assert_volumes(&up, &[1600.0]);
        let (low, high) = heights(&up);
        assert!(low.abs() < 1e-9 && (high - 8.0).abs() < 1e-9, "{low} to {high}");
        // The bottom first: both go down, the top through the box and out below it by 3 − 5 < 0, nothing.
        let down = translate(&added_faces(&format!("{bottom}, {top}"))).expect("translated");
        assert!(
            down.result.is_ok(),
            "{:?}",
            down.result.as_ref().err().map(|f| &f.error)
        );
        assert_volumes(&down, &[1600.0]);
        let (low, high) = heights(&down);
        assert!((low + 3.0).abs() < 1e-9 && (high - 5.0).abs() < 1e-9, "{low} to {high}");
    }

    #[test]
    fn a_face_beside_its_own_direction_is_extruded_as_the_first_alone() {
        // The general case of one direction: a face whose plane faces the same way as the first goes the same way as
        // it would alone. The top of the box beside a region of a sketch on Top extrudes up as the top alone.
        let top = extrude_query("CAP_FACE", "FACE", &["E0"], ", \"isStart\" : false");
        let alone = translate(&added_faces(&top)).expect("translated");
        let beside = translate(&added_faces(&format!("qSketchRegion(id + \"F0\", false), {top}"))).expect("translated");
        assert!(
            beside.result.is_ok(),
            "{:?}",
            beside.result.as_ref().err().map(|f| &f.error)
        );
        assert_eq!(heights(&alone), heights(&beside));
        assert_eq!(volumes(&alone), volumes(&beside));
    }

    /// [`rectangle`] on Top, a circle of radius 1 on a sketch `F3` in the plane `F2` through its line along x, tilted by
    /// `angle` degrees against Top, and the extrude `F4` of the regions of both sketches by 5, those of Top first.
    fn tilted_circle_beside(angle: f64) -> String {
        format!(
            "{}\ncPlane(context, id + \"F2\", {{\"entities\" : qUnion([sQuery(id + \"F0.wireOp\", EDGE, \"E0\")]), \
             \"cplaneType\" : CPlaneType.LINE_ANGLE, \"angle\" : {angle} * degree, \"width\" : 150 * mm, \
             \"height\" : 150 * mm}});\n\
             var sketch = newSketch(context, id + \"F3\", {{\"sketchPlane\" : qUnion([qCreatedBy(id + \"F2.planeOp\", \
             FACE)])}});\nskCircle(sketch, \"E4\", {{\"center\": v(30, 30) * mm, \"radius\": 1 * mm}});\
             \nskSolve(sketch);\n{}",
            rectangle(""),
            extrude(
                "F4",
                "qUnion([qSketchRegion(id + \"F0\", false), qSketchRegion(id + \"F3\", false)])",
                5.0
            )
        )
    }

    #[test]
    fn regions_in_planes_oblique_to_the_first_go_in_its_direction() {
        let translation = translate(&tilted_circle_beside(45.0)).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.as_ref().err().map(|f| &f.error)
        );
        // The circle goes up along the normal of Top by 5, oblique to its plane: its area times the height it gains,
        // 5 · cos 45°, and its box only rises, it does not move across.
        let height = 5.0 * std::f64::consts::FRAC_1_SQRT_2;
        assert_volumes(&translation, &[std::f64::consts::PI * height, 1000.0]);
        let state = translation.part.current();
        let circle = state
            .bodies()
            .iter()
            .map(|&b| figures(state.world().body(b)).expect("measurable"))
            .find(|f| f.volume < 100.0)
            .expect("the body of the circle");
        let across = std::f64::consts::SQRT_2;
        assert!((circle.max[0] - circle.min[0] - 2.0).abs() < 1e-6, "{circle:?}");
        assert!((circle.max[1] - circle.min[1] - across).abs() < 1e-6, "{circle:?}");
        assert!(
            (circle.max[2] - circle.min[2] - (across + 5.0)).abs() < 1e-6,
            "{circle:?}"
        );
    }

    #[test]
    fn regions_in_a_plane_along_the_direction_of_the_first_fail_in_the_kernel() {
        let translation = translate(&tilted_circle_beside(0.0)).expect("translated");
        let failure = translation
            .result
            .expect_err("the direction lies in the plane of the circle");
        assert!(
            matches!(
                failure.error,
                FeatureError::Parameter(ParameterError::DirectionInSketchPlane)
            ),
            "{:?}",
            failure.error
        );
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
        assert!(is_body_face_query(&query("F1.opExtrude", "CAP_FACE")));
        assert!(!is_body_face_query(&query("F0.imprint", "IMPRINT")));
    }
}
