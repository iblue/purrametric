//! The translation of old curves: the references to curves (an entity of a sketch, an edge, a curve feature), the old
//! `projectCurve` as a Project Curve, and an old plane normal to a curve feature at one of its ends.
//!
//! A curve feature of the earlier code base became one feature of the kernel, whose construction curve has the name of
//! that feature; a reference `{"kind": "curve", "id"}` is that curve. The old projection always rebuilt what it
//! projected as one NURBS of its `degree` within its `tolerance`; the kernel keeps the exact pieces on the Faces, so
//! the two numbers have no counterpart, and a sweep along the curve has a Face per piece where the old one had a Face
//! per run between corners.

use pm_features::{
    FaceScope, Feature, PlaneDefinition, PlaneFeature, PointChoice, ProjectCurveFeature, ProjectionSense,
};
use pm_naming::{Name, Reference, Token};
use pm_numerics::LINEAR_RESOLUTION;
use serde_json::Value;

use super::document::{OldFeature, old_edge, vec3};
use super::solids::against;
use super::{Builder, Step, reference, unsupported};
use crate::translator::TranslationError;

impl Builder {
    /// The reference to an old curve: an entity of a sketch `{"kind": "sketchCurve", "sketch", "entity"}`, a curve
    /// feature `{"kind": "curve", "id"}` ([`Builder::curve_feature`]) or an edge `{"kind": "edge", "faces", "at"}`
    /// (also without its kind).
    ///
    /// # Errors
    /// [`TranslationError::Query`] for a curve that is not there; [`TranslationError::Unsupported`] for another kind.
    pub(super) fn curve(&self, f: &OldFeature<'_>, curve: &Value) -> Result<Reference, TranslationError> {
        match curve.get("kind").and_then(Value::as_str) {
            Some("sketchCurve") => {
                let sketch = curve.get("sketch").and_then(Value::as_str).unwrap_or_default();
                let entity = curve.get("entity").and_then(Value::as_str).unwrap_or_default();
                let name = self
                    .sketches
                    .get(sketch)
                    .and_then(|s| s.entities.get(entity))
                    .cloned()
                    .ok_or_else(|| TranslationError::Query(format!("no curve {entity} of {sketch}")))?;
                reference(self.state(), name)
            }
            Some("curve") => self.curve_feature(curve.get("id").and_then(Value::as_str).unwrap_or_default()),
            Some("edge") | None => self.edge(f, &old_edge(curve)?),
            Some(other) => Err(unsupported(format!("a curve of the kind {other}"))),
        }
    }

    /// The reference to the construction curve of the old curve feature `id`: the curve of the last feature of the
    /// kernel it became.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if that feature put no curve into the current state (it failed, or it is no curve
    /// feature).
    pub(super) fn curve_feature(&self, id: &str) -> Result<Reference, TranslationError> {
        let state = self.state();
        let name = self
            .features
            .get(id)
            .and_then(|names| names.last())
            .filter(|name| state.curves().any(|c| c.name() == *name))
            .cloned()
            .ok_or_else(|| TranslationError::Query(format!("no curve {id}")))?;
        reference(state, name)
    }

    /// An old `projectCurve` as a Project Curve: the curves of its sketch (as a profile takes them) or its curve
    /// feature, along the normal of its plane, else of the plane they lie in, onto its Faces (every Face where it
    /// names none), both ways or to one side; hidden where it was not shown.
    ///
    /// The side follows the old normal: `forward` (along it) and `reverse` are exchanged where the normal of the
    /// kernel runs against it, for a chosen plane as [`Builder::plane_choice`] says, for the plane of a sketch by the
    /// direction the kernel takes from the sketch against the normal of the old sketch.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for a projection without a source; [`TranslationError::Query`] for a reference
    /// that does not resolve; [`TranslationError::Unsupported`] for another `direction`, and for one side of the plane
    /// of a curve feature, whose old normal the file does not give.
    pub(super) fn project_curve(&mut self, f: &OldFeature<'_>) -> Step {
        let (source, old_normal) = match (f.text("curve"), f.text("sketch")) {
            (Some(id), _) => (vec![self.curve_feature(id)?], None),
            (None, Some(id)) => {
                let sketch = self.old_sketch(Some(id))?.clone();
                (self.curves(&sketch, None)?, Some(sketch.old.z()))
            }
            (None, None) => return Err(TranslationError::Syntax("the source of a projection of curves".into())),
        };
        let (along, turned) = match f.get("plane").filter(|p| !p.is_null()) {
            Some(plane) => {
                let (choice, turned) = self.plane_choice(f, plane)?;
                (Some(choice), Some(turned))
            }
            None => (None, None),
        };
        let mut faces = Vec::new();
        for name in f.strings("faces") {
            faces.extend(self.faces(f, name)?);
        }
        let faces = if faces.is_empty() {
            FaceScope::Every
        } else {
            FaceScope::Chosen(faces)
        };
        let old_sense = match f.text("direction") {
            None | Some("both") => ProjectionSense::Both,
            Some("forward") => ProjectionSense::Along,
            Some("reverse") => ProjectionSense::Against,
            Some(other) => return Err(unsupported(format!("a projection to the side {other}"))),
        };
        let name = self.part.new_feature_name(Token::ProjectCurve);
        let sense = match old_sense {
            ProjectionSense::Both => old_sense,
            ProjectionSense::Along | ProjectionSense::Against => {
                let exchanged = match (turned, old_normal) {
                    (Some(turned), _) => turned,
                    (None, Some(old)) => {
                        // The direction of a projection both ways is the normal of its plane.
                        let probe = Feature::ProjectCurve(ProjectCurveFeature::new(
                            name.clone(),
                            source.clone(),
                            None,
                            faces.clone(),
                            ProjectionSense::Both,
                        ));
                        let (_, normal) = probe
                            .projection_direction(self.state(), self.part.features())
                            .ok_or_else(|| {
                                TranslationError::Query(format!(
                                    "the plane of the source of {} does not resolve",
                                    f.id()
                                ))
                            })?;
                        against(normal, old)
                    }
                    (None, None) => {
                        return Err(unsupported("a projection of a curve feature to one side of its plane"));
                    }
                };
                match (old_sense, exchanged) {
                    (_, false) => old_sense,
                    (ProjectionSense::Along, true) => ProjectionSense::Against,
                    (_, true) => ProjectionSense::Along,
                }
            }
        };
        let mut feature = ProjectCurveFeature::new(name, source, along, faces, sense);
        feature.set_hidden(!shown(f));
        Ok(self.add(Feature::ProjectCurve(feature)))
    }

    /// An old plane normal to a curve feature (mode `normal`, `path` the id of the curve feature) as a Plane normal to
    /// its translated curve at the end where the old plane lay: the end at the origin of the old plane as the earlier
    /// code base locates it after the feature, within the tolerance of the point and the linear resolution, its normal
    /// that of the old plane. The old `atEnd` is not read: the translated curve need not run the way the old one ran.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a plane normal to the path of a sketch; [`TranslationError::Query`] for a
    /// curve that is not there, a plane the earlier code base did not locate, or one at neither end of the curve.
    pub(super) fn plane_normal_to_curve(&mut self, f: &OldFeature<'_>) -> Step {
        let id = f
            .text("path")
            .ok_or_else(|| TranslationError::Syntax("the path of a plane normal to it".into()))?;
        if self.sketches.contains_key(id) {
            return Err(unsupported("a plane normal to the path of a sketch"));
        }
        let curve = self.curve_feature(id)?;
        let located = f
            .located()
            .and_then(|l| l.get("after"))
            .and_then(|a| a.get("plane"))
            .ok_or_else(|| TranslationError::Query(format!("the plane {} is not located", f.id())))?;
        let (Some(origin), Some(normal)) = (located.get("origin").and_then(vec3), located.get("z").and_then(vec3))
        else {
            return Err(TranslationError::Query(format!("the plane {} is not located", f.id())));
        };
        let state = self.state();
        let entry = state
            .curves()
            .find(|c| c.name() == curve.name())
            .expect("the reference of a curve feature resolves to its curve");
        let pieces = entry.chain().pieces();
        let points = entry.point_names().len();
        // The ends: the start, and of an open curve its end; their tangents in the direction of the curve.
        let first = &pieces[0];
        let last = &pieces[pieces.len() - 1];
        let mut ends = vec![(0, first.tangent_at(first.start_parameter()))];
        if !entry.chain().is_closed() {
            ends.push((points - 1, last.tangent_at(last.end_parameter())));
        }
        let (index, tangent) = ends
            .into_iter()
            .find(|&(i, _)| entry.point(i).coincides(origin, entry.tolerance(i) + LINEAR_RESOLUTION))
            .ok_or_else(|| TranslationError::Query(format!("the plane {} lies at neither end of {id}", f.id())))?;
        let tangent = tangent
            .normalized()
            .expect("a curve of the kernel is regular at its ends");
        let point: Name = entry.point_names()[index].clone();
        let point = PointChoice::On(reference(state, point)?);
        let flip = against(tangent, normal);
        let name = self.part.new_feature_name(Token::Plane);
        self.planes.insert(f.id().to_string(), name.clone());
        let definition = PlaneDefinition::NormalToCurve { curve, point };
        Ok(self.add(Feature::Plane(PlaneFeature::new(name, definition, flip))))
    }
}

/// Whether the old feature `f` was shown: neither `visible: false` nor hidden by the user.
fn shown(f: &OldFeature<'_>) -> bool {
    f.get("visible").and_then(Value::as_bool) != Some(false) && !f.flag("userHidden")
}
