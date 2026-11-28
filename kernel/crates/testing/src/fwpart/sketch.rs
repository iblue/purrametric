//! The translation of an old sketch: its points at the positions the old regeneration solved them to, carried through
//! space from the old frame of the sketch into the frame the kernel gives the sketch on the same plane, and its
//! entities on them. The constraints are not translated: the geometry is that of the old part, which is what the
//! features after it build on.
//!
//! | Old entity | Entity of the kernel |
//! |---|---|
//! | `line` (p1, p2) | Line |
//! | `circle` (c, r) | Circle |
//! | `arc` (c, p1, p2), counterclockwise from p1 to p2 in the old frame | Arc from p1 over its middle to p2 |
//! | `ellipse` (c, p the end of one semi-axis, r the other semi-axis) | Ellipse |
//! | `spline` (pts), cubic through the points by chord length, natural ends | Spline through the points at the chord-length nodes |
//! | `point` (p) | Point |
//!
//! Ends of entities that lie within [`JOIN_DISTANCE`] of each other in the kernel's frame are one point, so that the
//! regions close where the old profiles did.

use std::collections::BTreeMap;
use std::f64::consts::TAU;

use pm_features::{BasePlane, Feature, FeatureFailure, PlaneChoice, SketchFeature};
use pm_geometry::{CubicEnds, Frame};
use pm_naming::{Name, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, atan2, compare_with_tolerance, sin_cos,
};
use pm_sketch::{
    ArcEntity, CircleEntity, EllipseEntity, EntityGeometry, InterpolatingSplineEntity, LineEntity, PointEntity, Sketch,
    SketchEdit, SketchRef,
};
use serde_json::Value;

use super::document::{OldFeature, number, vec3};
use super::{Builder, Step, locate, reference, unsupported};
use crate::translator::{JOIN_DISTANCE, TranslationError};

/// The lever over which the normal of an old sketch and that of the kernel's sketch on the same plane are compared, in
/// mm: a millimetre of the plane, so that the linear resolution bounds the angle between them. Both come from the same
/// plane, so they agree far closer; the check catches a sketch placed on another plane.
const PLANE_LEVER: f64 = 1.0;

/// A sketch of the old part as the kernel has it.
///
/// Invariant: `entities` and `points` name objects of the sketch of `feature`; `old` and `kernel` lie in one plane.
/// Established by [`Builder::sketch`].
#[derive(Clone, Debug)]
pub(super) struct OldSketch {
    /// The name of the sketch feature of the kernel.
    pub feature: Name,
    /// Per id of an old entity the name of the entity of the kernel.
    pub entities: BTreeMap<String, Name>,
    /// Per id of an old point the name of the point of the kernel.
    pub points: BTreeMap<String, Name>,
    /// The frame of the old sketch, in which its coordinates are given.
    pub old: Frame,
    /// The frame the kernel gives the sketch.
    pub kernel: Frame,
}

/// The frame of an old standard plane: `front` the x-y plane, `top` the x-z plane with the normal +Y, `right` the y-z
/// plane with the normal +X.
fn standard_frame(id: &str) -> Option<Frame> {
    let frame = |x: Vec3, y: Vec3, z: Vec3| Frame::from_axes(Vec3::ZERO, x, y, z);
    match id {
        "front" => Some(frame(Vec3::X, Vec3::Y, Vec3::Z)),
        "top" => Some(frame(Vec3::X, -Vec3::Z, Vec3::Y)),
        "right" => Some(frame(-Vec3::Z, Vec3::Y, Vec3::X)),
        _ => None,
    }
}

/// The base plane of the kernel in the plane of an old standard plane: front Top, top Front, right Right.
fn standard_plane(id: &str) -> Option<BasePlane> {
    match id {
        "front" => Some(BasePlane::Top),
        "top" => Some(BasePlane::Front),
        "right" => Some(BasePlane::Right),
        _ => None,
    }
}

/// The frame `{"origin", "x", "y", "z"}` of the block `located`.
fn located_frame(value: &Value) -> Option<Frame> {
    let axis = |key: &str| value.get(key).and_then(vec3);
    Some(Frame::from_axes(axis("origin")?, axis("x")?, axis("y")?, axis("z")?))
}

/// The points of an old sketch as the kernel's frame has them, joined within [`JOIN_DISTANCE`], with the edits that
/// create them.
struct Points {
    /// The edits so far.
    edits: Vec<SketchEdit>,
    /// The points created so far: their position and the edit that creates them.
    placed: Vec<(Vec2, usize)>,
}

impl Points {
    /// The point at `p`: one created before within [`JOIN_DISTANCE`], or a new one.
    fn at(&mut self, p: Vec2) -> SketchRef {
        let near = self.placed.iter().find(|(q, _)| q.coincides(p, JOIN_DISTANCE));
        let edit = match near {
            Some(&(_, edit)) => edit,
            None => {
                let edit = self.edits.len();
                self.edits.push(SketchEdit::AddPoint {
                    position: Vec3::new(p.x, p.y, 0.0),
                });
                self.placed.push((p, edit));
                edit
            }
        };
        SketchRef::Created { edit, index: 0 }
    }

    /// A point of its own at `p`, joined with none: the middle of an arc.
    fn own(&mut self, p: Vec2) -> SketchRef {
        let edit = self.edits.len();
        self.edits.push(SketchEdit::AddPoint {
            position: Vec3::new(p.x, p.y, 0.0),
        });
        SketchRef::Created { edit, index: 0 }
    }
}

/// An old sketch while its entities are read: its points in the old frame and the carrying into the kernel's.
struct Reading<'a> {
    /// The old points by id, in the old frame.
    old: BTreeMap<&'a str, Vec2>,
    /// The frame of the old sketch.
    from: Frame,
    /// The frame of the kernel.
    to: Frame,
}

impl Reading<'_> {
    /// The position of the old point `id` in the old frame.
    fn old(&self, id: Option<&str>) -> Result<Vec2, TranslationError> {
        id.and_then(|id| self.old.get(id).copied())
            .ok_or_else(|| TranslationError::Syntax(format!("a sketch point {id:?}")))
    }

    /// The point `p` of the old frame in the kernel's.
    fn carry(&self, p: Vec2) -> Vec2 {
        let local = self.to.local(self.from.global(Vec3::new(p.x, p.y, 0.0)));
        Vec2::new(local.x, local.y)
    }
}

impl Builder {
    /// Translates the old sketch `f` into a sketch feature: on the base plane, the plane feature or the face it lies
    /// on, its points carried into the kernel's frame, its entities on them.
    pub(super) fn sketch(&mut self, f: &OldFeature<'_>) -> Step {
        let plane = f
            .get("plane")
            .ok_or_else(|| TranslationError::Syntax("the plane of a sketch".into()))?;
        let id = plane.get("id").and_then(Value::as_str).unwrap_or_default();
        let (placement, standard) = match plane.get("kind").and_then(Value::as_str) {
            Some("std") => {
                let base = standard_plane(id).ok_or_else(|| unsupported(format!("the standard plane {id}")))?;
                (PlaneChoice::Base(base), standard_frame(id))
            }
            Some("feature") => {
                let name = self
                    .planes
                    .get(id)
                    .cloned()
                    .ok_or_else(|| TranslationError::Query(format!("no plane {id}")))?;
                (PlaneChoice::On(reference(self.state(), name)?), None)
            }
            Some("face") => {
                let faces = locate::faces_at(self.state(), &f.face_points(id)?)?;
                let [face] = faces.as_slice() else {
                    return Err(TranslationError::Query(format!(
                        "the face {id} is {} faces",
                        faces.len()
                    )));
                };
                let name = self.state().world().face(*face).name().clone();
                (PlaneChoice::On(reference(self.state(), name)?), None)
            }
            other => return Err(unsupported(format!("a sketch on {other:?}"))),
        };
        let old = f
            .located()
            .and_then(|l| l.get("frame"))
            .and_then(located_frame)
            .or(standard)
            .ok_or_else(|| TranslationError::Query(format!("no frame of the sketch {}", f.id())))?;
        let name = self.part.new_feature_name(Token::Sketch);
        let blank = Sketch::new(name.clone(), BasePlane::Top.frame(false));
        let kernel = match SketchFeature::new(name.clone(), placement.clone(), false, blank.clone()).frame(self.state())
        {
            Ok(frame) => frame,
            Err(_) => {
                // The plane does not resolve: the sketch fails as it regenerates, with the reason.
                let feature = SketchFeature::new(name, placement, false, blank);
                return Ok(self.add(Feature::Sketch(feature)));
            }
        };
        if !old.z().is_parallel_within(kernel.z(), PLANE_LEVER, LINEAR_RESOLUTION) {
            return Err(TranslationError::Query(format!(
                "the plane of the sketch {} is another",
                f.id()
            )));
        }
        let solved = f.located().and_then(|l| l.get("points"));
        let mut positions: BTreeMap<&str, Vec2> = BTreeMap::new();
        for p in f.get("points").and_then(Value::as_array).into_iter().flatten() {
            let Some(pid) = p.get("id").and_then(Value::as_str) else {
                return Err(TranslationError::Syntax("a sketch point without id".into()));
            };
            let at = solved
                .and_then(|s| s.get(pid))
                .and_then(Value::as_array)
                .and_then(|xy| Some(Vec2::new(xy.first()?.as_f64()?, xy.get(1)?.as_f64()?)));
            let at = match at {
                Some(at) => at,
                None => Vec2::new(
                    number(p.get("x"), 0.0).map_err(|()| unsupported("an expression in a sketch point"))?,
                    number(p.get("y"), 0.0).map_err(|()| unsupported("an expression in a sketch point"))?,
                ),
            };
            positions.insert(pid, at);
        }
        let reading = Reading {
            old: positions,
            from: old,
            to: kernel,
        };
        let mut points = Points {
            edits: Vec::new(),
            placed: Vec::new(),
        };
        let mut entities: Vec<(String, usize)> = Vec::new();
        for e in f.get("entities").and_then(Value::as_array).into_iter().flatten() {
            let eid = e
                .get("id")
                .and_then(Value::as_str)
                .ok_or_else(|| TranslationError::Syntax("a sketch entity without id".into()))?;
            let construction = e.get("construction").and_then(Value::as_bool) == Some(true);
            let Some(geometry) = entity(e, &reading, &mut points)? else {
                continue;
            };
            entities.push((eid.to_string(), points.edits.len()));
            points.edits.push(SketchEdit::AddEntity { geometry, construction });
        }
        let point_edits: Vec<(String, Vec2)> = reading.old.iter().map(|(id, p)| (id.to_string(), *p)).collect();
        let (sketch, names) = match blank.edit(&points.edits) {
            Ok(solved) => solved,
            Err(error) => {
                return Ok(Err(FeatureFailure {
                    feature: self.part.features().len(),
                    feature_name: name,
                    error: pm_features::FeatureError::Sketch(error),
                }));
            }
        };
        let entities: BTreeMap<String, Name> = entities
            .into_iter()
            .map(|(id, edit)| (id, names[edit][0].clone()))
            .collect();
        let mut named_points = BTreeMap::new();
        for (id, p) in point_edits {
            let carried = reading.carry(p);
            if let Some(&(_, edit)) = points.placed.iter().find(|(q, _)| q.coincides(carried, JOIN_DISTANCE)) {
                named_points.insert(id, names[edit][0].clone());
            }
        }
        self.sketches.insert(
            f.id().to_string(),
            OldSketch {
                feature: name.clone(),
                entities,
                points: named_points,
                old,
                kernel,
            },
        );
        Ok(self.add(Feature::Sketch(SketchFeature::new(name, placement, false, sketch))))
    }
}

/// The entity of the kernel for the old entity `e`, its points from `points`; none for an entity that has no curve
/// in the kernel's frame (a line whose ends are one point).
///
/// # Errors
/// [`TranslationError::Syntax`] for an entity whose points are missing; [`TranslationError::Unsupported`] for a kind
/// of entity the kernel lacks.
fn entity(
    e: &Value,
    r: &Reading<'_>,
    points: &mut Points,
) -> Result<Option<EntityGeometry<SketchRef>>, TranslationError> {
    let key = |k: &str| e.get(k).and_then(Value::as_str);
    let geometry = match e.get("type").and_then(Value::as_str) {
        Some("line") => {
            let (a, b) = (r.carry(r.old(key("p1"))?), r.carry(r.old(key("p2"))?));
            let (start, end) = (points.at(a), points.at(b));
            if start == end {
                return Ok(None);
            }
            EntityGeometry::Line(LineEntity { start, end })
        }
        Some("circle") => {
            let center = points.at(r.carry(r.old(key("c"))?));
            let radius = number(e.get("r"), 0.0)
                .map_err(|()| unsupported("an expression in a circle"))?
                .abs();
            EntityGeometry::Circle(CircleEntity { center, radius })
        }
        Some("arc") => {
            let (c, a, b) = (r.old(key("c"))?, r.old(key("p1"))?, r.old(key("p2"))?);
            let a0 = atan2(a.y - c.y, a.x - c.x);
            let sweep = (atan2(b.y - c.y, b.x - c.x) - a0).rem_euclid(TAU);
            // An arc from a point back to it runs all the way round, as the old sketch draws it.
            let sweep = match compare_with_tolerance(sweep, 0.0, ANGULAR_RESOLUTION) {
                Comparison::Within | Comparison::Less => TAU,
                Comparison::Greater => sweep,
            };
            let (sin, cos) = sin_cos(a0 + sweep / 2.0);
            let mid = c + Vec2::new(cos, sin) * (a - c).length();
            EntityGeometry::Arc(ArcEntity {
                center: points.at(r.carry(c)),
                start: points.at(r.carry(a)),
                mid: points.own(r.carry(mid)),
                end: points.at(r.carry(b)),
            })
        }
        Some("ellipse") => {
            let (c, p) = (r.old(key("c"))?, r.old(key("p"))?);
            let minor = number(e.get("r"), 0.0)
                .map_err(|()| unsupported("an expression in an ellipse"))?
                .abs();
            let along = (p - c) * (1.0 / (p - c).length());
            let q = c + Vec2::new(-along.y, along.x) * minor;
            EntityGeometry::Ellipse(EllipseEntity {
                center: points.at(r.carry(c)),
                major: points.at(r.carry(p)),
                minor: points.at(r.carry(q)),
            })
        }
        Some("spline") => {
            let ids: Vec<&str> = e
                .get("pts")
                .and_then(Value::as_array)
                .map(|l| l.iter().filter_map(Value::as_str).collect())
                .unwrap_or_default();
            let carried: Vec<Vec2> = ids
                .iter()
                .map(|&id| r.old(Some(id)).map(|p| r.carry(p)))
                .collect::<Result<_, _>>()?;
            let closed = e.get("closed").and_then(Value::as_bool) == Some(true);
            spline(&carried, closed, points)?
        }
        Some("point") => EntityGeometry::Point(PointEntity {
            point: points.at(r.carry(r.old(key("p"))?)),
        }),
        other => return Err(unsupported(format!("the sketch entity {other:?}"))),
    };
    Ok(Some(geometry))
}

/// The spline through `carried` (the fit points in the kernel's frame) as the old sketch draws it: open with natural
/// ends at the chord-length nodes, or closed at the kernel's centripetal nodes, which the kernel takes for a closed
/// spline; a point repeated in a row is dropped.
///
/// # Errors
/// [`TranslationError::Unsupported`] for fewer than two distinct points, three for a closed spline.
fn spline(carried: &[Vec2], closed: bool, points: &mut Points) -> Result<EntityGeometry<SketchRef>, TranslationError> {
    let mut fit: Vec<Vec2> = Vec::with_capacity(carried.len());
    for &p in carried {
        let repeated = fit.last().is_some_and(|q: &Vec2| q.coincides(p, JOIN_DISTANCE));
        if !repeated {
            fit.push(p);
        }
    }
    if closed && fit.len() > 2 {
        let (first, last) = (fit[0], fit[fit.len() - 1]);
        if first.coincides(last, JOIN_DISTANCE) {
            fit.pop();
        }
    }
    if fit.len() < 2 || closed && fit.len() < 3 {
        return Err(unsupported("a spline through too few points"));
    }
    let (ends, nodes) = if closed {
        (CubicEnds::Closed, None)
    } else {
        let mut lengths = vec![0.0];
        for pair in fit.windows(2) {
            let last = lengths[lengths.len() - 1];
            lengths.push(last + (pair[1] - pair[0]).length());
        }
        let total = lengths[lengths.len() - 1];
        (
            CubicEnds::Open([None, None]),
            Some(lengths.iter().map(|l| l / total).collect()),
        )
    };
    let refs: Vec<SketchRef> = fit.iter().map(|&p| points.at(p)).collect();
    Ok(EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
        points: refs,
        ends,
        nodes,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_old_standard_planes_lie_in_the_planes_of_the_base_planes_they_become() {
        for id in ["front", "top", "right"] {
            let old = standard_frame(id).expect("a standard plane");
            let base = standard_plane(id).expect("a standard plane");
            assert!(
                old.z().is_parallel_within(base.normal(), 1.0, ANGULAR_RESOLUTION),
                "{id}"
            );
            assert_eq!(old.x().cross(old.y()), old.z(), "{id} is right-handed");
        }
        assert!(standard_frame("bottom").is_none());
    }

    #[test]
    fn a_point_is_carried_through_space_from_the_old_frame_into_the_kernels() {
        // The old top plane and the kernel's Front plane: the same plane with opposite normals.
        let reading = Reading {
            old: BTreeMap::new(),
            from: standard_frame("top").expect("a standard plane"),
            to: BasePlane::Front.frame(false),
        };
        let p = Vec2::new(3.0, 4.0);
        let space = reading.from.global(Vec3::new(p.x, p.y, 0.0));
        let carried = reading.carry(p);
        let back = reading.to.global(Vec3::new(carried.x, carried.y, 0.0));
        assert!((back - space).length() < 1e-12);
    }

    #[test]
    fn ends_within_the_join_distance_are_one_point_and_a_middle_is_a_point_of_its_own() {
        let mut points = Points {
            edits: Vec::new(),
            placed: Vec::new(),
        };
        let a = points.at(Vec2::new(1.0, 1.0));
        let b = points.at(Vec2::new(1.0, 1.0 + JOIN_DISTANCE / 2.0));
        assert_eq!(a, b);
        let c = points.at(Vec2::new(1.0, 1.0 + 2.0 * JOIN_DISTANCE));
        assert_ne!(a, c);
        let mid = points.own(Vec2::new(1.0, 1.0));
        assert_ne!(a, mid);
        assert_eq!(points.edits.len(), 3);
    }

    #[test]
    fn an_open_spline_takes_the_chord_length_nodes_and_drops_a_repeated_point() {
        let mut points = Points {
            edits: Vec::new(),
            placed: Vec::new(),
        };
        let fit = [
            Vec2::new(0.0, 0.0),
            Vec2::new(1.0, 0.0),
            Vec2::new(1.0, 0.0),
            Vec2::new(4.0, 0.0),
        ];
        let EntityGeometry::InterpolatingSpline(s) = spline(&fit, false, &mut points).expect("a spline") else {
            panic!("a spline");
        };
        assert_eq!(s.points.len(), 3);
        assert_eq!(s.nodes, Some(vec![0.0, 0.25, 1.0]));
        assert_eq!(s.ends, CubicEnds::Open([None, None]));
        assert!(spline(&fit[..1], false, &mut points).is_err());
    }
}
