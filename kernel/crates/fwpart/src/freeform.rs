//! The translation of an old `freeform` (made by the old commands Rebuild Face and Freeform alike) into a Freeform.
//!
//! | Old | Freeform |
//! |---|---|
//! | `faces` | the faces at the points the block `located` gives for each old face name |
//! | `degreeU`, `degreeV` | the degree, [`OLD_FREEFORM_DEGREE`] where missing |
//! | `spansU`, `spansV` | the spans, [`OLD_FREEFORM_SPANS`] where missing |
//! | `useTolerance` | false; spans by a tolerance are unsupported |
//! | `direction` | the edge at its point, none for `null`; with entries the one the old net gives (below) |
//! | `extend`, `shrink` | 0 and true; an extension or a net over the domain of the surface is unsupported |
//! | `edges` | a condition of every edge of the faces: the old one where the file gives one, else the old default |
//! | `edits` | the entries: the space from `of`, the points and offset by the two nets (below) |
//! | `proportional`, `symmetric`, `disabled` of an entry | the falloff, the mirror plane, enabled unless `disabled` |
//!
//! **The old default** of an edge was free on an open edge, G1 where the normals of its two faces lie within
//! [`OLD_TANGENT_ANGLE`] of each other at [`OLD_TANGENT_SEGMENTS`] + 1 places at equal steps along it, G0 otherwise.
//! The kernel's default differs (G1 where the faces join smoothly within its own tolerance), so every edge gets the old
//! default written as its condition, judged on the translated input: the result does not follow the difference.
//!
//! **The space of an entry** is the net it was made on: `of` control points per direction at the degree of the
//! feature, the spans `of` − degree; where that is below 1, the degree `of` − 1 and one span.
//!
//! **The two nets.** On a face of four sides whose old net was laid on its corners, the old net and the new one have
//! the same control points up to a symmetry of the square. The block `located` gives the corner control points of the
//! old net in space (`freeform`, per old face name, `corners` in the order (0, 0), (n, 0), (0, m), (n, m)). Each must
//! coincide, within the reach of references ([`locate::reach`]), with a corner of the face, so that the side from the
//! old (0, 0) to (n, 0) is one side of the face; its first edge becomes the `direction`, and the new net then runs
//! along the old one, or against it along its first direction where that side runs against the loop of the face. So
//! the points of an entry are those of the old file, i reversed where the net runs against it. Its offset is
//! re-expressed in the axes of the new frame, which are those of the old one up to their order and signs:
//!
//! | Frame | Axes of the old frame in the new one |
//! |---|---|
//! | `world` | the same |
//! | `surface` | the first reversed with the first direction, the second and the normal the same |
//! | `plane`, a standard plane | as the old standard frame (the one of the sketches) lies in that of the base plane |
//!
//! An expression of an offset follows its axis, composed as `-(…)` where the axis is reversed. Unsupported are a net
//! not laid on the corners of its face (the old net laid by a box, which the kernel does not build), the frame of a
//! plane feature or of a face (the file gives no old axes for them), and entries on a feature of several faces, whose
//! net the old file does not locate per face (the kernel refuses entries there as well).

use std::cmp::Ordering;

use pm_analysis::prelude::*;
use pm_analysis::{ContinuityStatus, EdgeKind};
use pm_expression::{Expression, NumberKind};
use pm_face_algorithms::FaceAlgorithmsFaceRef;
use pm_features::{
    Coordinate, Feature, FeatureParameter, FreeformCondition, FreeformEntry, FreeformFeature, FreeformFrame,
    FreeformParameters, PlaneChoice,
};
use pm_geometric_algorithms::NetSpace;
use pm_geometry::{Continuity, ContinuityTolerances};
use pm_naming::Token;
use pm_numerics::{ANGULAR_RESOLUTION, MAX_LOCAL_TOL, Vec3, compare_exact};
use pm_topology::{EdgeId, FaceId};
use serde_json::Value;

use super::document::{OldFeature, OldNumber, continuity, old_edge, old_number, vec3};
use super::sketch::standard_frame;
use super::{Builder, Step, locate, unsupported};
use crate::TranslationError;

/// The degree of an old net where the file gives none: that of the earlier application's new Freeform.
pub(super) const OLD_FREEFORM_DEGREE: f64 = 5.0;

/// The spans of an old net where the file gives none: one.
pub(super) const OLD_FREEFORM_SPANS: f64 = 1.0;

/// The largest angle between the normals of the two faces of an edge at which the old default held the edge tangent
/// (G1): one degree, the rule of the earlier application.
pub(super) const OLD_TANGENT_ANGLE: f64 = std::f64::consts::PI / 180.0;

/// The segments of an edge at whose ends the old default compared the normals: eight, nine places with both ends, the
/// rule of the earlier application.
pub(super) const OLD_TANGENT_SEGMENTS: usize = 8;

/// The tolerance of a level of continuity the judgement of the old default does not read (G2 and G3, above the G1 it
/// judges up to): positive and finite, as the measure asks, its value without effect.
const UNREAD_TOLERANCE: f64 = 1.0;

/// The tolerances the old default is judged with: the angle of the old rule, and the gap at the bound of every local
/// tolerance, which the gap of an edge of a valid World does not exceed, so that the angle alone decides.
const OLD_DEFAULT_TOLERANCES: ContinuityTolerances = ContinuityTolerances {
    gap: MAX_LOCAL_TOL,
    angle: OLD_TANGENT_ANGLE,
    curvature: UNREAD_TOLERANCE,
    rate: UNREAD_TOLERANCE,
};

/// The four sides of a face that has a square map.
const SQUARE_SIDES: usize = 4;

/// The axes of an old frame in the new one: per new axis (x, y, normal) the old axis it is and whether it runs against
/// it.
type AxisMap = [(usize, bool); 3];

/// The axes of a frame that is the same in both.
const SAME_AXES: AxisMap = [(0, false), (1, false), (2, false)];

/// The coordinates of an offset by axis, as the kernel's numbers name them.
const COORDINATES: [Coordinate; 3] = [Coordinate::X, Coordinate::Y, Coordinate::Z];

/// A number of the feature and the expression that drives it.
type Driver = (FeatureParameter, Expression);

/// The old keys of the offset by axis.
const OFFSET_KEYS: [&str; 3] = ["dx", "dy", "dz"];

/// How the new net of an entry's face runs against the old one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct NetTurn {
    /// The edge the new net's first direction runs along: the first edge of the side of the old (0, 0) and (n, 0).
    pub direction: EdgeId,
    /// Whether the new net runs against the old one along its first direction.
    pub reversed: bool,
}

impl Builder {
    /// An old `freeform` as a Freeform (see the module).
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a face or an edge that is not there, or entries whose old net the file does
    /// not locate; [`TranslationError::Malformed`] for an entry without a well-formed `of` or points; those of the
    /// module's unsupported options as [`TranslationError::Unsupported`].
    pub(super) fn freeform(&mut self, f: &OldFeature<'_>) -> Step {
        let names = f.strings("faces");
        let mut ids = Vec::new();
        for name in &names {
            ids.extend(self.face_ids(f, name)?);
        }
        if ids.is_empty() {
            return Err(TranslationError::Unresolved("a freeform without faces".into()));
        }
        let values = self.part.variable_values().clone();
        if f.flag("useTolerance") {
            return Err(unsupported("a freeform with spans by a tolerance"));
        }
        // The tolerance the old freeform read for its spans only with `useTolerance`.
        f.unused(&["tolerance"]);
        let extend = old_number(f.get("extend"), 0.0, NumberKind::Plain, &values)?.real();
        if compare_exact(extend, 0.0, "a number of the file as it is: an extension of 0 is none") == Ordering::Greater {
            return Err(unsupported("a freeform net extended beyond its face"));
        }
        if f.get("shrink").and_then(Value::as_bool) == Some(false) {
            return Err(unsupported("a freeform net over the domain of its surface"));
        }
        let count = |key: &str, default: f64| -> Result<usize, TranslationError> {
            let number = old_number(f.get(key), default, NumberKind::Count, &values)?;
            match number.expression {
                None => Ok(number.count() as usize),
                Some(_) => Err(unsupported(format!("an expression at {key} of a freeform"))),
            }
        };
        let space = NetSpace {
            degree: [
                count("degreeU", OLD_FREEFORM_DEGREE)?,
                count("degreeV", OLD_FREEFORM_DEGREE)?,
            ],
            spans: [
                count("spansU", OLD_FREEFORM_SPANS)?,
                count("spansV", OLD_FREEFORM_SPANS)?,
            ],
        };
        let entries = f.get("edits").and_then(Value::as_array).cloned().unwrap_or_default();
        let (direction, reversed) = match (entries.is_empty(), names.as_slice(), ids.as_slice()) {
            (true, _, _) => match f.object("direction") {
                None => (None, false),
                Some(edge) => (Some(self.edge_id(f, &old_edge(&edge)?)?), false),
            },
            (false, [name], [face]) => {
                // The direction of the old net, which the corners of the located net give.
                f.unused(&["direction"]);
                match self.net_turn(f, name, *face)? {
                    Some(turn) => (Some(turn.direction), turn.reversed),
                    // A face without four sides has no square map, which the feature reports as it regenerates.
                    None => (None, false),
                }
            }
            (false, _, _) => return Err(unsupported("entries of a freeform of several faces")),
        };
        let direction = direction.map(|edge| self.edge_reference(edge)).transpose()?;
        let edges = self.conditions(f, &ids)?;
        let (edits, drivers) = self.entries(f, &entries, space, reversed)?;
        let faces = ids
            .iter()
            .map(|&face| self.face_reference(face))
            .collect::<Result<Vec<_>, _>>()?;
        let name = self.part.new_feature_name(Token::Freeform);
        let parameters = FreeformParameters {
            direction,
            edges,
            edits,
            ..FreeformParameters::new(faces, space)
        };
        let mut feature = Feature::Freeform(FreeformFeature::new(name, parameters));
        feature.set_drivers(drivers);
        Ok(self.add(feature))
    }

    /// The condition of every edge of `faces` in the current state, in the order of the faces and their lanes, each
    /// edge once: the one of the old `edges` of `f` where it names the edge (`Free` or `G0` to `G3`), else the old
    /// default (see the module); then the edges the old `edges` names that lie on none of the faces, which the feature
    /// reports as unused.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for an edge that is not there or whose continuity cannot be measured;
    /// [`TranslationError::Unsupported`] for another condition.
    fn conditions(&self, f: &OldFeature<'_>, faces: &[FaceId]) -> Result<Vec<FreeformCondition>, TranslationError> {
        let world = self.state().world();
        let mut edges: Vec<EdgeId> = Vec::new();
        for &face in faces {
            for edge in world.face(face).edges() {
                if !edges.contains(&edge.id()) {
                    edges.push(edge.id());
                }
            }
        }
        let judged = world.continuity(&edges, Continuity::G1, &OLD_DEFAULT_TOLERANCES, OLD_TANGENT_SEGMENTS);
        let mut conditions: Vec<(EdgeId, Option<Continuity>)> = Vec::new();
        for (&edge, judged) in edges.iter().zip(judged) {
            let judged =
                judged.map_err(|e| TranslationError::Unresolved(format!("the continuity of an edge: {e:?}")))?;
            let condition = match (judged.kind, judged.status) {
                (EdgeKind::Open, _) => None,
                (EdgeKind::Judged, Some(ContinuityStatus::Ok)) => Some(Continuity::G1),
                (EdgeKind::Judged | EdgeKind::Corner, _) => Some(Continuity::G0),
            };
            conditions.push((edge, condition));
        }
        for old in f.list("edges") {
            let edge = self.edge_id(f, &old_edge(&old)?)?;
            let condition = match old.text("continuity") {
                Some("Free") => None,
                Some(name) => Some(continuity(name)?),
                None => {
                    return Err(TranslationError::Malformed(format!(
                        "the condition of an edge of {}",
                        f.id()
                    )));
                }
            };
            match conditions.iter_mut().find(|(e, _)| *e == edge) {
                Some(entry) => entry.1 = condition,
                None => conditions.push((edge, condition)),
            }
        }
        conditions
            .into_iter()
            .map(|(edge, condition)| Ok(FreeformCondition::new(self.edge_reference(edge)?, condition)))
            .collect()
    }

    /// How the new net of `face`, the face of the old face `name` of `f`, runs against the old net (see the module);
    /// none for a face without four sides of lanes, which has no square map.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a file that does not locate the corners of the old net, or corners that
    /// more than one side of the face could begin; [`TranslationError::Unsupported`] for an old net not laid on the
    /// corners of the face.
    pub(super) fn net_turn(
        &self,
        f: &OldFeature<'_>,
        name: &str,
        face: FaceId,
    ) -> Result<Option<NetTurn>, TranslationError> {
        let old: Vec<Vec3> = f
            .located()
            .and_then(|l| l.get("freeform"))
            .and_then(|b| b.get(name))
            .and_then(|b| b.get("corners"))
            .and_then(Value::as_array)
            .map(|corners| corners.iter().filter_map(vec3).collect())
            .unwrap_or_default();
        let [o00, on0, o0m, onm] = <[Vec3; 4]>::try_from(old).map_err(|_| {
            TranslationError::Unresolved(format!(
                "the net of the face {name} of the freeform {} is not located",
                f.id()
            ))
        })?;
        let state = self.state();
        let world = state.world();
        let side_lanes = world.face(face).side_lanes();
        if side_lanes.len() != SQUARE_SIDES {
            return Ok(None);
        }
        let mut corners = Vec::with_capacity(SQUARE_SIDES);
        for side in &side_lanes {
            match world.lane(side[0]).start_vertex() {
                Some(vertex) => corners.push(vertex.point()),
                None => return Ok(None),
            }
        }
        let reach = locate::reach(state);
        let at = |k: usize, point: Vec3| corners[k % SQUARE_SIDES].coincides(point, reach);
        let mut turns = Vec::new();
        for k in 0..SQUARE_SIDES {
            // The new net from corner k: (0, 0), (n, 0), (n, m), (0, m) at the corners k to k + 3 in the loop's order.
            if at(k, o00) && at(k + 1, on0) && at(k + 2, onm) && at(k + 3, o0m) {
                turns.push((k, false));
            }
            if at(k, on0) && at(k + 1, o00) && at(k + 2, o0m) && at(k + 3, onm) {
                turns.push((k, true));
            }
        }
        match turns.as_slice() {
            [(k, reversed)] => Ok(Some(NetTurn {
                direction: world.lane(side_lanes[*k][0]).edge().id(),
                reversed: *reversed,
            })),
            [] => Err(unsupported("an old freeform net not laid on the corners of its face")),
            _ => Err(TranslationError::Unresolved(format!(
                "the net of the face {name} of the freeform {} begins at several sides",
                f.id()
            ))),
        }
    }

    /// The entries of the old `edits` with the drivers of their numbers (see the module): `space` is the net of the
    /// feature, `reversed` whether the new net runs against the old one along its first direction.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for an entry without a well-formed `of`, a point that is no pair of counts
    /// within it, or a frame `plane` without a plane; [`TranslationError::Unsupported`] for a frame the module lists,
    /// an expression without a value; those of [`Builder::plane_choice`].
    fn entries(
        &self,
        f: &OldFeature<'_>,
        entries: &[Value],
        space: NetSpace,
        reversed: bool,
    ) -> Result<(Vec<FreeformEntry>, Vec<Driver>), TranslationError> {
        let values = self.part.variable_values().clone();
        let mut edits = Vec::new();
        let mut drivers = Vec::new();
        for (index, entry) in entries.iter().enumerate() {
            let syntax = |what: &str| TranslationError::Malformed(format!("{what} of entry {index} of {}", f.id()));
            let of = match entry.get("of").filter(|of| !of.is_null()) {
                None => space.counts(),
                Some(of) => pair(of).ok_or_else(|| syntax("the net"))?,
            };
            let entry_space = old_space(space.degree, of);
            let counts = entry_space.counts();
            let points = entry
                .get("points")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .map(|point| match pair(point) {
                    Some([i, j]) if i < counts[0] && j < counts[1] => {
                        Ok([if reversed { counts[0] - 1 - i } else { i }, j])
                    }
                    _ => Err(syntax("a point")),
                })
                .collect::<Result<Vec<_>, _>>()?;
            let (frame, axes) = match entry.get("frame").and_then(Value::as_str).unwrap_or("world") {
                "world" => (FreeformFrame::World, SAME_AXES),
                "surface" => (FreeformFrame::Surface, [(0, reversed), (1, false), (2, false)]),
                "plane" => {
                    let plane = entry
                        .get("plane")
                        .filter(|p| !p.is_null())
                        .ok_or_else(|| syntax("the plane"))?;
                    let (choice, axes) = self.plane_axes(f, plane)?;
                    (FreeformFrame::Plane(choice), axes)
                }
                other => return Err(unsupported(format!("an entry of a freeform in the frame {other}"))),
            };
            let old = OFFSET_KEYS
                .into_iter()
                .map(|key| old_number(entry.get(key), 0.0, NumberKind::Length, &values))
                .collect::<Result<Vec<OldNumber>, _>>()?;
            let mut offset = [0.0; 3];
            for (k, &(axis, against)) in axes.iter().enumerate() {
                let number = if against {
                    old[axis].negated(&values)?
                } else {
                    old[axis].clone()
                };
                offset[k] = number.real();
                drivers.extend(number.driver(FeatureParameter::MoveOffset(edits.len(), COORDINATES[k])));
            }
            let radius = old_number(entry.get("proportional"), 0.0, NumberKind::Plain, &values)?;
            drivers.extend(radius.driver(FeatureParameter::MoveRadius(edits.len())));
            let symmetric = match entry.get("symmetric").filter(|p| !p.is_null()) {
                None => None,
                Some(plane) => Some(self.plane_choice(f, plane)?.0),
            };
            edits.push(FreeformEntry {
                face: 0,
                space: entry_space,
                points,
                frame,
                offset: Vec3::from(offset),
                radius: radius.real(),
                symmetric,
                enabled: entry.get("disabled").and_then(Value::as_bool) != Some(true),
            });
        }
        Ok((edits, drivers))
    }

    /// The plane choice of the old plane reference `plane` of an entry and the axes of its old frame in the new one:
    /// those of the old standard frame ([`standard_frame`]) in the frame of its base plane.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a plane feature or a face, whose old axes the file does not give; those of
    /// [`Builder::plane_choice`].
    fn plane_axes(&self, f: &OldFeature<'_>, plane: &Value) -> Result<(PlaneChoice, AxisMap), TranslationError> {
        let (choice, _) = self.plane_choice(f, plane)?;
        let (old, new) = match (plane.get("kind").and_then(Value::as_str), &choice) {
            (Some("std"), PlaneChoice::Base(base)) => {
                let id = plane.get("id").and_then(Value::as_str).unwrap_or_default();
                let old = standard_frame(id).ok_or_else(|| unsupported(format!("the standard plane {id}")))?;
                (old, base.frame(false))
            }
            _ => {
                return Err(unsupported(
                    "an entry of a freeform in the frame of a plane feature or a face",
                ));
            }
        };
        let old_axes = [old.x(), old.y(), old.z()];
        let mut axes = SAME_AXES;
        for (k, new_axis) in [new.x(), new.y(), new.z()].into_iter().enumerate() {
            // The axes of both are the exact unit vectors of the world: each new one is an old one or its reverse.
            let j = (0..old_axes.len())
                .find(|&j| new_axis.is_parallel_within(old_axes[j], 1.0, ANGULAR_RESOLUTION))
                .expect("the axes of a standard frame and of a base plane are axes of the world");
            axes[k] = (
                j,
                !new_axis.is_same_direction_within(old_axes[j], 1.0, ANGULAR_RESOLUTION),
            );
        }
        Ok((choice, axes))
    }
}

/// A pair of counts `[a, b]` of the file; none for anything else.
fn pair(value: &Value) -> Option<[usize; 2]> {
    match value.as_array()?.as_slice() {
        [a, b] => Some([usize::try_from(a.as_u64()?).ok()?, usize::try_from(b.as_u64()?).ok()?]),
        _ => None,
    }
}

/// The space of an old entry made on a net of `of` control points per direction at the degree `degree` of the
/// feature: spans `of` − degree, or where that is below 1 the degree `of` − 1 and one span. An `of` below 2 gives a
/// degree of 0, which the feature refuses as it regenerates.
pub(super) fn old_space(degree: [usize; 2], of: [usize; 2]) -> NetSpace {
    let mut space = NetSpace { degree, spans: [1, 1] };
    for axis in 0..2 {
        if of[axis] > degree[axis] {
            space.spans[axis] = of[axis] - degree[axis];
        } else {
            space.degree[axis] = of[axis].saturating_sub(1);
        }
    }
    space
}
