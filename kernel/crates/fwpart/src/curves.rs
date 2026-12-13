//! The translation of old curves: the references to curves (an entity of a sketch, an edge, a curve feature), the old
//! `helix` as a Helix, the old `projectCurve` as a Project Curve, the old `editCurve` as an Edit Curve, and an old
//! plane normal to a curve feature at one of its ends.
//!
//! A curve feature of the earlier code base became one feature of the kernel, whose construction curve has the name of
//! that feature; a reference `{"kind": "curve", "id"}` is that curve. The old projection always rebuilt what it
//! projected as one NURBS of its `degree` within its `tolerance`, its ends held and its corners kept; the Project Curve
//! takes the same rebuild per run between corners.
//!
//! The old helix wound about the normal of its sketch through the centre of a circle of it, from the point of the
//! circle at its start angle, counted from the x axis of the old sketch towards its y axis, along the normal or, with
//! `reverse`, against it, and right-handed about the way it rose unless `leftHand`. The Helix of the kernel is the same
//! curve told in the frame the kernel gives the sketch:
//!
//! | Old | Helix |
//! |---|---|
//! | `sketch` | the circle: the first circle of the sketch that is no construction geometry, else its first circle, in the order of the file, as the old regeneration took it |
//! | `definedBy` `pitchRevs` (also missing), `heightRevs`, `heightPitch` | the size by the two of `pitch`, `revolutions` and `height` it names; the third is not read, the file keeps a stale one |
//! | `reverse` | reversed where the old way of rising runs against the normal of the kernel's sketch |
//! | `startAngle` | the angle of the old start from the x axis of the kernel's sketch, counterclockwise about the way the helix rises: the old angle where both sketches have one x axis, negated where the old helix rose against the old normal, and beyond that turned by the angle between the two x axes |
//! | `leftHand` | left-handed, as it is: both count the hand about the way the helix rises |
//! | (none) | no taper |
//!
//! An expression drives the pitch, the revolutions and the height as it drove the old ones, and the start angle where
//! the kernel's is the old one or its opposite (composed as `-(…)`); a start angle turned by the angle between the x
//! axes is no expression of the old one, and an expression there makes the helix unsupported.

use pm_expression::NumberKind;
use pm_features::{
    ControlMove, Coordinate, EditCurveFeature, FaceScope, Feature, FeatureParameter, HelixFeature, HelixSize, Located,
    MoveFrame, PlaneDefinition, PlaneFeature, PointChoice, ProjectCurveFeature, ProjectionSense,
};
use pm_geometric_algorithms::{Rebuild, RebuildMethod};
use pm_geometry::greville_abscissae;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, atan2, classify};
use pm_sketch::EntityGeometry;
use serde_json::Value;

use super::document::{Fields, OldFeature, old_edge, old_number, vec3};
use super::solids::against;
use super::{Builder, Step, reference, unsupported};
use crate::TranslationError;

impl Builder {
    /// The reference to an old curve: an entity of a sketch `{"kind": "sketchCurve", "sketch", "entity"}`, a curve
    /// feature `{"kind": "curve", "id"}` ([`Builder::curve_feature`]) or an edge `{"kind": "edge", "faces", "at"}`
    /// (also without its kind).
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a curve that is not there; [`TranslationError::Unsupported`] for another
    /// kind.
    pub(super) fn curve(&self, f: &OldFeature<'_>, curve: &Fields<'_>) -> Result<Reference, TranslationError> {
        match curve.text("kind") {
            Some("sketchCurve") => {
                let sketch = curve.text("sketch").unwrap_or_default();
                let entity = curve.text("entity").unwrap_or_default();
                let name = self
                    .sketches
                    .get(sketch)
                    .and_then(|s| s.entities.get(entity))
                    .cloned()
                    .ok_or_else(|| TranslationError::Unresolved(format!("no curve {entity} of {sketch}")))?;
                reference(self.state(), name)
            }
            Some("curve") => self.curve_feature(curve.text("id").unwrap_or_default()),
            Some("edge") | None => self.edge(f, &old_edge(curve)?),
            Some(other) => Err(unsupported(format!("a curve of the kind {other}"))),
        }
    }

    /// An old `helix` as a Helix: the same curve, told in the frame the kernel gives its sketch (the table of the
    /// module).
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a helix whose sketch is not there or has no circle, which the old
    /// regeneration failed as well; [`TranslationError::Unsupported`] for a number whose expression has no value, and
    /// for an expression as a start angle the kernel counts from another x axis.
    pub(super) fn helix(&mut self, f: &OldFeature<'_>) -> Step {
        let sketch = self.old_sketch(f.text("sketch"))?.clone();
        let state = self.state();
        let entry = state
            .sketch(&sketch.feature)
            .ok_or_else(|| TranslationError::Unresolved(format!("the sketch of the helix {} is not there", f.id())))?;
        // The entities of the kernel's sketch stand in the order of the file ([`OldSketch`]).
        let circles = || {
            entry
                .sketch
                .own_entities()
                .map(|(_, entity)| entity)
                .filter(|entity| matches!(entity.geometry, EntityGeometry::Circle(_)))
        };
        let circle = circles()
            .find(|entity| !entity.construction)
            .or_else(|| circles().next())
            .ok_or_else(|| TranslationError::Unresolved(format!("the sketch of the helix {} has no circle", f.id())))?;
        let circle = reference(state, circle.name.clone())?;

        let values = self.part.variable_values();
        let pitch = f.driven_number("pitch", 0.0, NumberKind::Length, values)?;
        let revolutions = f.driven_number("revolutions", 0.0, NumberKind::Plain, values)?;
        let height = f.driven_number("height", 0.0, NumberKind::Length, values)?;
        let (size, mut drivers) = match f.text("definedBy") {
            Some("heightRevs") => (
                HelixSize::HeightRevolutions {
                    height: height.real(),
                    revolutions: revolutions.real(),
                },
                vec![
                    height.driver(FeatureParameter::Height),
                    revolutions.driver(FeatureParameter::Revolutions),
                ],
            ),
            Some("heightPitch") => (
                HelixSize::HeightPitch {
                    height: height.real(),
                    pitch: pitch.real(),
                },
                vec![
                    height.driver(FeatureParameter::Height),
                    pitch.driver(FeatureParameter::Pitch),
                ],
            ),
            _ => (
                HelixSize::PitchRevolutions {
                    pitch: pitch.real(),
                    revolutions: revolutions.real(),
                },
                vec![
                    pitch.driver(FeatureParameter::Pitch),
                    revolutions.driver(FeatureParameter::Revolutions),
                ],
            ),
        };

        // The way the old helix rose, and the old x axis seen from the kernel's about it: the old start angle counts
        // from the old x axis counterclockwise about the old normal, the kernel's from its x axis about the rise.
        let old_rises_against = f.flag("reverse");
        let rise = if old_rises_against {
            -sketch.old.z()
        } else {
            sketch.old.z()
        };
        let across = rise.cross(sketch.kernel.x());
        let turned = atan2(sketch.old.x().dot(across), sketch.old.x().dot(sketch.kernel.x()));
        let old_angle = f.driven_number("startAngle", 0.0, NumberKind::Angle, values)?;
        let counted = if old_rises_against {
            old_angle.negated(values)?
        } else {
            old_angle
        };
        let start_angle = match classify(turned, ANGULAR_RESOLUTION) {
            Comparison::Within => {
                drivers.push(counted.driver(FeatureParameter::StartAngle));
                counted.real()
            }
            Comparison::Less | Comparison::Greater => {
                if counted.driver(FeatureParameter::StartAngle).is_some() {
                    return Err(unsupported(
                        "an expression as the start angle of a helix on a sketch whose x axis the kernel turns",
                    ));
                }
                turned + counted.real()
            }
        };

        let name = self.part.new_feature_name(Token::Helix);
        let mut helix = Feature::Helix(HelixFeature::new(
            name,
            circle,
            size,
            NO_TAPER,
            f.flag("leftHand"),
            start_angle,
            against(sketch.kernel.z(), rise),
        ));
        helix.set_drivers(drivers.into_iter().flatten().collect());
        helix.set_hidden(!shown(f));
        Ok(self.add(helix))
    }

    /// The reference to the construction curve of the old curve feature `id`: the curve of the last feature of the
    /// kernel it became.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if that feature put no curve into the current state (it failed, or it is no
    /// curve feature).
    pub(super) fn curve_feature(&self, id: &str) -> Result<Reference, TranslationError> {
        let state = self.state();
        let name = self
            .features
            .get(id)
            .and_then(|names| names.last())
            .filter(|name| state.curves().any(|c| c.name() == *name))
            .cloned()
            .ok_or_else(|| TranslationError::Unresolved(format!("no curve {id}")))?;
        reference(state, name)
    }

    /// An old `projectCurve` as a Project Curve: the curves of its sketch (as a profile takes them) or its curve
    /// feature, along the normal of its plane, else of the plane they lie in, onto its Faces (every Face where it
    /// names none), both ways or to one side, rebuilt of its `degree` (3 where absent) within its `tolerance` (0.001
    /// where absent) as the old projection always was ([`ProjectCurveFeature::rebuild_within`]), an expression of
    /// either driving it; hidden where it was not shown.
    ///
    /// The side follows the old normal: `forward` (along it) and `reverse` are exchanged where the normal of the
    /// kernel runs against it, for a chosen plane as [`Builder::plane_choice`] says, for the plane of a sketch by the
    /// direction the kernel takes from the sketch against the normal of the old sketch.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for a projection without a source; [`TranslationError::Unresolved`] for a
    /// reference that does not resolve; [`TranslationError::Unsupported`] for another `direction`, for one side of the
    /// plane of a curve feature, whose old normal the file does not give.
    pub(super) fn project_curve(&mut self, f: &OldFeature<'_>) -> Step {
        let (source, old_normal) = match (f.text("curve"), f.text("sketch")) {
            (Some(id), _) => (vec![self.curve_feature(id)?], None),
            (None, Some(id)) => {
                let sketch = self.old_sketch(Some(id))?.clone();
                (self.curves(&sketch, None)?, Some(sketch.old.z()))
            }
            (None, None) => {
                return Err(TranslationError::Malformed(
                    "the source of a projection of curves".into(),
                ));
            }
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
                                TranslationError::Unresolved(format!(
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
        let values = self.part.variable_values();
        let degree = f.driven_number("degree", OLD_PROJECTION_DEGREE, NumberKind::Count, values)?;
        let tolerance = f.driven_number("tolerance", OLD_PROJECTION_TOLERANCE, NumberKind::Length, values)?;
        let rebuild = ProjectCurveFeature::rebuild_within(degree.count(), tolerance.real());
        let mut feature = ProjectCurveFeature::new(name, source, along, faces, sense).with_rebuild(Some(rebuild));
        feature.set_hidden(!shown(f));
        let mut feature = Feature::ProjectCurve(feature);
        let drivers = [
            degree.driver(FeatureParameter::Degree),
            tolerance.driver(FeatureParameter::Tolerance),
        ];
        feature.set_drivers(drivers.into_iter().flatten().collect());
        Ok(self.add(feature))
    }

    /// An old `editCurve` as an Edit Curve: its `curves` as the inputs, its rebuild (`method`, `degree`, `count`,
    /// `tolerance`, `keepEnds`, `keepTangents`, `keepCorners` with the old defaults), its `entries` as moves, its
    /// `plane` as the plane it flattens onto where `planar`; hidden where it was not shown.
    ///
    /// An entry acts on control point `cv` of `of` (the count of the translated base where absent), at the share the
    /// report of the feature without moves gives that point where `of` is the count of the base, else at the share the
    /// old regeneration matched it by: the Greville abscissa of `cv` among `of` control points over uniform clamped
    /// knots. Its `dx`, `dy`, `dz` are the offset in the world; `ref`, a vertex or a point of a sketch, is its
    /// reference point; `weight` its weight; `disabled` makes it inactive. An entry beyond the count of the base (`cv`
    /// not below it, `of` absent or equal to it) and one whose `ref` does not resolve did nothing in the old
    /// regeneration and are left out. An expression drives the degree, the count, the tolerance and the offsets, which
    /// are the old numbers; one at the control point, the count of an entry or a weight is unsupported.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for an input that does not resolve; [`TranslationError::Unsupported`] for
    /// another `method`, an entry in the frame of the curve (whose old frame the file does not locate), `planar`
    /// without a plane, an expression where none drives, and a number its kind does not take ([`old_number`]);
    /// [`TranslationError::Malformed`] for an entry without `cv` or one beyond its `of`.
    pub(super) fn edit_curve(&mut self, f: &OldFeature<'_>) -> Step {
        let inputs = f
            .list("curves")
            .iter()
            .map(|c| self.curve(f, c))
            .collect::<Result<Vec<_>, _>>()?;
        let values = self.part.variable_values().clone();
        let old_degree = f.driven_number("degree", OLD_EDIT_DEGREE, NumberKind::Count, &values)?;
        let degree = old_degree.count();
        let mut drivers: Vec<_> = old_degree.driver(FeatureParameter::Degree).into_iter().collect();
        // Of the count and the tolerance the old rebuild read the one of its method.
        let method = match f.text("method").unwrap_or("count") {
            "count" => {
                f.unused(&["tolerance"]);
                let count = f.driven_number("count", f64::from(degree) + 1.0, NumberKind::Count, &values)?;
                drivers.extend(count.driver(FeatureParameter::ControlPoints));
                RebuildMethod::Count(count.count())
            }
            "tolerance" => {
                f.unused(&["count"]);
                let tolerance = f.driven_number("tolerance", OLD_EDIT_TOLERANCE, NumberKind::Length, &values)?;
                drivers.extend(tolerance.driver(FeatureParameter::Tolerance));
                RebuildMethod::Tolerance(tolerance.real())
            }
            other => return Err(unsupported(format!("a rebuild by {other}"))),
        };
        let rebuild = Rebuild {
            degree,
            method,
            hold_ends: f.get("keepEnds").and_then(Value::as_bool) != Some(false),
            hold_tangents: f.flag("keepTangents"),
            keep_corners: f.flag("keepCorners"),
        };
        let flatten_onto = match (f.flag("planar"), f.get("plane")) {
            (false, _) => None,
            (true, Some(plane)) => Some(self.plane_choice(f, plane)?.0),
            (true, None) => return Err(unsupported("an edit of a curve flattened onto no plane")),
        };
        let name = self.part.new_feature_name(Token::EditCurve);
        // The base as the feature without moves rebuilds it, in a copy of the part: its count and the shares of its
        // control points, from the report the feature hands out with its curve.
        let bare = Feature::EditCurve(EditCurveFeature::new(
            name.clone(),
            inputs.clone(),
            rebuild,
            Vec::new(),
            flatten_onto.clone(),
        ));
        let mut trial = self.part.clone();
        let at = trial.insert(bare);
        let shares = match (trial.regenerate(at), trial.state_after(at)) {
            (Ok(()), Some(state)) => match state.locate(&name) {
                Some(Located::Curve(c)) => state.curve_at(c).edit().map(|r| r.shares.clone()),
                _ => None,
            },
            _ => None,
        }
        .unwrap_or_default();
        let mut moves = Vec::new();
        let plain = |value: Option<&Value>, default: f64, kind: NumberKind| {
            let number = old_number(value, default, kind, &values)?;
            match number.expression {
                None => Ok(number),
                Some(_) => Err(unsupported("an expression at an entry of an edit of a curve")),
            }
        };
        for entry in f.get("entries").and_then(Value::as_array).into_iter().flatten() {
            let cv = entry
                .get("cv")
                .filter(|v| !v.is_null())
                .ok_or_else(|| TranslationError::Malformed("the control point of an entry".into()))?;
            let cv = plain(Some(cv), 0.0, NumberKind::Count)?.count();
            let count = u32::try_from(shares.len()).expect("a base has fewer than 2³² control points");
            let of = match entry.get("of").filter(|v| !v.is_null()) {
                None => count,
                Some(of) => plain(Some(of), 0.0, NumberKind::Count)?.count(),
            };
            if of == count && cv >= count {
                continue;
            }
            if cv >= of {
                return Err(TranslationError::Malformed(format!(
                    "an entry at control point {cv} of {of}"
                )));
            }
            if entry
                .get("frame")
                .and_then(Value::as_str)
                .is_some_and(|frame| frame != "world")
            {
                return Err(unsupported("an entry in the frame of the curve"));
            }
            let to = match entry.get("ref").filter(|v| !v.is_null()) {
                None => None,
                Some(point) => match self.point(point) {
                    Ok(point) => Some(point),
                    Err(TranslationError::Unresolved(_)) => continue,
                    Err(other) => return Err(other),
                },
            };
            let share = if of == count {
                shares[cv as usize]
            } else {
                old_share(degree, cv, of)
            };
            let index = moves.len();
            let mut offset = [0.0; 3];
            for (k, (key, axis)) in [("dx", Coordinate::X), ("dy", Coordinate::Y), ("dz", Coordinate::Z)]
                .into_iter()
                .enumerate()
            {
                let value = old_number(entry.get(key), 0.0, NumberKind::Length, &values)?;
                offset[k] = value.real();
                drivers.extend(value.driver(FeatureParameter::MoveOffset(index, axis)));
            }
            let weight = match entry.get("weight").filter(|v| !v.is_null()) {
                None => None,
                Some(w) => Some(plain(Some(w), 1.0, NumberKind::Plain)?.real()),
            };
            moves.push(
                ControlMove::new(cv, of, share)
                    .with_offset(MoveFrame::World, Vec3::from(offset))
                    .with_to(to)
                    .with_weight(weight)
                    .with_active(entry.get("disabled").and_then(Value::as_bool) != Some(true)),
            );
        }
        let mut feature = EditCurveFeature::new(name, inputs, rebuild, moves, flatten_onto);
        feature.set_hidden(!shown(f));
        let mut feature = Feature::EditCurve(feature);
        feature.set_drivers(drivers);
        Ok(self.add(feature))
    }

    /// An old plane normal to a curve feature (mode `normal`, `path` the id of the curve feature) as a Plane normal to
    /// its translated curve at the end where the old plane lay: the end at the origin of the old plane as the earlier
    /// code base locates it after the feature, within the tolerance of the point and the linear resolution, its normal
    /// that of the old plane. The old `atEnd` is not read: the translated curve need not run the way the old one ran.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a plane normal to the path of a sketch; [`TranslationError::Unresolved`]
    /// for a curve that is not there, a plane the earlier code base did not locate, or one at neither end of the curve.
    pub(super) fn plane_normal_to_curve(&mut self, f: &OldFeature<'_>) -> Step {
        let id = f
            .text("path")
            .ok_or_else(|| TranslationError::Malformed("the path of a plane normal to it".into()))?;
        if self.sketches.contains_key(id) {
            return Err(unsupported("a plane normal to the path of a sketch"));
        }
        let curve = self.curve_feature(id)?;
        // Which end of the path the old plane lay at and the way its normal ran are taken from the located plane
        // below, the frame the old regeneration left after `atEnd` and `flip`.
        f.unused(&["atEnd", "flip"]);
        let located = f
            .located()
            .and_then(|l| l.get("after"))
            .and_then(|a| a.get("plane"))
            .ok_or_else(|| TranslationError::Unresolved(format!("the plane {} is not located", f.id())))?;
        let (Some(origin), Some(normal)) = (located.get("origin").and_then(vec3), located.get("z").and_then(vec3))
        else {
            return Err(TranslationError::Unresolved(format!(
                "the plane {} is not located",
                f.id()
            )));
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
            .ok_or_else(|| TranslationError::Unresolved(format!("the plane {} lies at neither end of {id}", f.id())))?;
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

/// The degree of an old projection without one.
const OLD_PROJECTION_DEGREE: f64 = 3.0;

/// The taper of the Helix of an old helix: the old helix lay on a cylinder, the cone of the kernel with no opening.
const NO_TAPER: f64 = 0.0;

/// The tolerance of an old projection without one, in mm.
const OLD_PROJECTION_TOLERANCE: f64 = 0.001;

/// The degree of an old edit of a curve without one.
const OLD_EDIT_DEGREE: f64 = 5.0;

/// The tolerance of an old edit of a curve by a tolerance without one, in mm.
const OLD_EDIT_TOLERANCE: f64 = 0.01;

/// The share the old regeneration matched an entry made on control point `cv` of `of` by: its Greville abscissa among
/// `of` control points of `degree` over uniform clamped knots on [0, 1].
///
/// # Preconditions
/// `cv` < `of`; `of` > `degree`.
fn old_share(degree: u32, cv: u32, of: u32) -> f64 {
    let p = degree as usize;
    let n = of as usize;
    assert!(n > p, "an old entry counts more control points than its degree");
    let spans = n - p;
    let mut knots = vec![0.0; p + 1];
    knots.extend((1..spans).map(|i| i as f64 / spans as f64));
    knots.extend(std::iter::repeat_n(1.0, p + 1));
    greville_abscissae(p, &knots, false)[cv as usize]
}

/// Whether the old feature `f` was shown: neither `visible: false` nor hidden by the user.
fn shown(f: &OldFeature<'_>) -> bool {
    f.get("visible").and_then(Value::as_bool) != Some(false) && !f.flag("userHidden")
}
