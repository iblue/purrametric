//! What a profile that keeps its direction sweeps along a path ([`super::SweepOrientation::Kept`]): whether it sweeps a
//! body at all ([`carry`]), decided for the whole path at once, and the surfaces of its side faces ([`surfaces`]).
//!
//! A point c of the profile and a place P of the path give the point c + P: the sweep is the sum of the two. It arises
//! once from one c and one P, and is regular there, in two cases:
//!
//! - **The path crosses the plane of the profile one way:** the height P · N over that plane, N its normal, grows (or
//!   falls) all along the path. Then the height of a point of the sweep tells P, and what is left tells c. This serves
//!   a profile with a face and one of curves.
//! - **The profile crosses the plane of the path one way:** the path lies in a plane with the normal M, and c · M grows
//!   (or falls) all along every contour. Then the height of a point over the plane of the path tells c, and what is
//!   left tells P, once if the path does not meet itself. This serves curves only, for it leaves no room for a face: a
//!   contour that comes back to its start does not run one way.
//!
//! In the second case the path may run along the plane of the profile, rise and fall, or close. Every other sweep is
//! refused: where neither holds, a point may arise twice, or the tangents of a contour and of the path may run along
//! each other.

use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, CurvePart, CurvesPlane, FOLD_HALVINGS, Line, Plane};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Range, Transform, Vec3, classify,
    compare_with_tolerance, larger_tolerance,
};
use pm_topology::{Direction, EdgeId, World};

use super::{Carry, Course, Motion, SweepError, SweepOrientation, carried_surface};
use crate::planar::{CurveSpan, SpanJoint, first_meeting};
use crate::product::{Profile, Swept};

/// A segment of the path as a piece of a curve.
///
/// Invariant: the segment runs from `start` to `end`, over the range [t0, t1] of `curve`, t0 < t1, against its
/// parameter where `reversed`. Established by [`Segment::of`].
struct Segment {
    curve: Curve,
    t0: f64,
    t1: f64,
    reversed: bool,
    start: Vec3,
    end: Vec3,
}

impl Segment {
    /// The segment of the motion `motion` that starts at `start`; none for a translation by nothing.
    ///
    /// # Preconditions
    /// The motion does not turn the profile.
    fn of(motion: &Motion, start: Vec3) -> Option<Segment> {
        Some(match motion {
            Motion::Translation(vector) => {
                let direction = vector.normalized()?;
                Segment {
                    curve: Curve::Line(Line::new(start, direction)),
                    t0: 0.0,
                    t1: vector.length(),
                    reversed: false,
                    start,
                    end: start + *vector,
                }
            }
            Motion::Along(carried, to) => {
                let (at, spine) = (carried.at(), carried.spine());
                let moved = Transform::from_translation(start - spine.eval(at));
                let curve = spine.transformed(&moved);
                let (t0, t1) = Range::spanning(at, *to).ends();
                Segment {
                    end: curve.eval(*to),
                    curve,
                    t0,
                    t1,
                    reversed: motion.rails_reversed(),
                    start,
                }
            }
            Motion::Turn(..) => unreachable!("a profile that keeps its direction is not turned"),
        })
    }
}

/// To which side the profile `p` is carried by the way `course`, which does not turn it (see the module for the two
/// cases); none for a way along which it turns, and for a single straight segment, whose motion is that of a
/// translation either way.
///
/// # Returns
/// [`Carry::Through`] with the side of the plane of the profile the path runs to, or for a profile of curves that
/// crosses the plane of the path instead [`Carry::Within`]: its front is the product of its contours with the motion.
///
/// # Errors
/// - [`SweepError::ClosedPath`] for a closed path and a profile with a face: no closed path runs one way.
/// - [`SweepError::TooShort`] with the height of a segment over the plane of the profile, or with its length, that does
///   not reach the minimum size; for curves that cross the plane of the path with the height of an edge over that
///   plane.
/// - [`SweepError::AlongProfile`] with the first segment that runs along the plane of the profile somewhere or through
///   it to both sides, [`SweepError::Reverses`] with the first that runs to the other side than the one before it,
///   where the profile does not cross the plane of the path one way either.
/// - [`SweepError::MeetsItself`] with two segments where a path in a plane, whose profile crosses it, meets itself.
///
/// # Cost
/// The cones of the tangents of the path, for a smooth segment one to a few; for curves the path does not carry out of
/// their plane the plane of the path, the cones of the tangents of the profile and the meetings of the segments
/// ([`first_meeting`]).
pub(super) fn carry(world: &World, p: &Profile, course: &Course, tol: f64) -> Result<Option<Carry>, SweepError> {
    if course.orientation == SweepOrientation::FollowsPath || matches!(course.motions[..], [Motion::Translation(_)]) {
        return Ok(None);
    }
    if course.closed && p.cap.is_some() {
        return Err(SweepError::ClosedPath);
    }
    let mut at = p.origin;
    let mut path = Vec::with_capacity(course.motions.len());
    for motion in &course.motions {
        let segment = Segment::of(motion, at).ok_or(SweepError::TooShort(0.0))?;
        at = segment.end;
        path.push(segment);
    }
    match (through_profile(&path, p, tol), &p.cap) {
        (Ok(up), _) => Ok(Some(Carry::Through(up))),
        (Err(error), Some(_)) => Err(error),
        (Err(error), None) => {
            let Some(normal) = plane_of(&path, p.normal) else {
                return Err(error);
            };
            if !crosses_path(world, p, normal, tol)? {
                return Err(error);
            }
            stays_clear(&path, course.closed, normal)?;
            Ok(Some(Carry::Within(true)))
        }
    }
}

/// The side of its plane to which the path `path` carries the profile `p`: true along its normal. Per segment the
/// tangents of the path against the normal ([`side_of_tangents`]), and the height it gains against the minimum size.
///
/// # Errors
/// Those of [`carry`] for a path that does not cross that plane one way.
fn through_profile(path: &[Segment], p: &Profile, tol: f64) -> Result<bool, SweepError> {
    let mut up = None;
    for (index, s) in (0..).zip(path) {
        let forward = if s.reversed { -p.normal } else { p.normal };
        let side =
            side_of_tangents(&s.curve, (s.t0, s.t1), forward, p.size, tol).ok_or(SweepError::AlongProfile(index))?;
        if up.is_some_and(|first| first != side) {
            return Err(SweepError::Reverses(index));
        }
        up = Some(side);
        let height = (s.end - s.start).dot(p.normal);
        // A height within the tolerance of the minimum size does not surely reach it, and fails as below it.
        match compare_with_tolerance(height.abs(), MIN_FEATURE_FACTOR * tol, tol) {
            Comparison::Less | Comparison::Within => return Err(SweepError::TooShort(height)),
            Comparison::Greater => {}
        }
    }
    Ok(up.expect("a path has at least one segment"))
}

/// The unit normal of the plane the path `path` lies in; for a straight one that of the plane through it and the normal
/// `across` of the profile, for the strips the path sweeps lie to both sides of the path in the plane of the profile.
/// None for a path in no plane within the linear resolution, and for a straight one along `across`.
fn plane_of(path: &[Segment], across: Vec3) -> Option<Vec3> {
    let parts: Vec<CurvePart<'_>> = path
        .iter()
        .map(|s| CurvePart {
            curve: &s.curve,
            t0: s.t0,
            t1: s.t1,
            tol: LINEAR_RESOLUTION,
        })
        .collect();
    match Plane::of_curves(&parts, &[]) {
        CurvesPlane::In(plane) => Some(plane.frame().z()),
        CurvesPlane::Straight { line: Some(line), .. } => line.direction().cross(across).normalized(),
        CurvesPlane::Straight { line: None, .. } | CurvesPlane::Off(_) | CurvesPlane::AtTolerance(_) => None,
        CurvesPlane::Known(_) => unreachable!("no plane is given as known"),
    }
}

/// Whether every contour of the profile `p` crosses the planes with the unit normal `normal` one way, each to a side of
/// its own.
///
/// # Errors
/// [`SweepError::TooShort`] with the height an edge gains along `normal` where it does not reach the minimum size: the
/// strip the edge sweeps is narrower than its height.
fn crosses_path(world: &World, p: &Profile, normal: Vec3, tol: f64) -> Result<bool, SweepError> {
    for contour in &p.contours {
        let mut ahead = None;
        for step in contour {
            let edge = world.edge(step.edge);
            let (curve, t0, t1) = (edge.curve(), edge.t0(), edge.t1());
            let along = match step.direction {
                Direction::Along => normal,
                Direction::Against => -normal,
            };
            let Some(side) = side_of_tangents(curve, (t0, t1), along, p.size, tol) else {
                return Ok(false);
            };
            if ahead.is_some_and(|first| first != side) {
                return Ok(false);
            }
            ahead = Some(side);
            let height = (curve.eval(t1) - curve.eval(t0)).dot(normal).abs();
            // A height within the tolerance of the minimum size does not surely reach it, and fails as below it.
            match compare_with_tolerance(height, MIN_FEATURE_FACTOR * tol, tol) {
                Comparison::Less | Comparison::Within => return Err(SweepError::TooShort(height)),
                Comparison::Greater => {}
            }
        }
    }
    Ok(true)
}

/// Decides that the path `path` in a plane with the unit normal `normal` meets itself nowhere but where its segments
/// follow each other, around it where `closed` ([`first_meeting`]).
///
/// # Errors
/// [`SweepError::MeetsItself`] with the two segments; [`SweepError::TooShort`] with the length of a segment that does
/// not reach the minimum size.
fn stays_clear(path: &[Segment], closed: bool, normal: Vec3) -> Result<(), SweepError> {
    for s in path {
        let length = s
            .curve
            .length(s.t0, s.t1)
            .expect("a segment of a path is regular, so the quadrature of its speed converges");
        // A length within the tolerance of the minimum size does not surely reach it, and fails as below it.
        match compare_with_tolerance(length, MIN_FEATURE_FACTOR * LINEAR_RESOLUTION, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => return Err(SweepError::TooShort(length)),
            Comparison::Greater => {}
        }
    }
    let spans: Vec<CurveSpan<'_>> = path
        .iter()
        .map(|s| CurveSpan {
            curve: &s.curve,
            t0: s.t0,
            t1: s.t1,
            tol: LINEAR_RESOLUTION,
        })
        .collect();
    let n = path.len();
    let joints: Vec<SpanJoint> = (0..if closed { n } else { n - 1 })
        .map(|k| SpanJoint {
            first: k,
            second: (k + 1) % n,
            point: path[k].end,
            tol: LINEAR_RESOLUTION,
        })
        .collect();
    match first_meeting(&spans, &joints, normal, &|_, _, _| true) {
        None => Ok(()),
        Some((a, b)) => {
            let index = |k: usize| u32::try_from(k).expect("a path has fewer than 2³² segments");
            Err(SweepError::MeetsItself(index(a), index(b)))
        }
    }
}

/// The side of the unit direction `along` to which every tangent of `curve` over the range points, true towards it;
/// none where one runs across it or they point to both sides. A tangent runs across it where its cosine to it, on the
/// lever `size`, lies within `tol`, or within the angular resolution. Decided per cell of the curve by the cone of its
/// tangents, halved up to [`FOLD_HALVINGS`] times where a cell is not clear of that.
///
/// # Cost
/// A cone of tangents per cell: one for a line, few for a curve whose tangents stay clear, at most
/// 2^([`FOLD_HALVINGS`] + 1) for one with a tangent near the bound.
fn side_of_tangents(curve: &Curve, (t0, t1): (f64, f64), along: Vec3, size: f64, tol: f64) -> Option<bool> {
    let bound = larger_tolerance(tol, ANGULAR_RESOLUTION * size);
    let mut side = None;
    let mut cells = vec![(t0, t1, 0)];
    while let Some((a, b, depth)) = cells.pop() {
        let cone = curve.tangent_cone(a, b);
        let (lowest, highest) = (-cone.largest_dot([-along]), cone.largest_dot([along]));
        let of_cell = match (classify(lowest * size, bound), classify(highest * size, bound)) {
            (Comparison::Greater, _) => true,
            (_, Comparison::Less) => false,
            _ if depth == FOLD_HALVINGS => return None,
            _ => {
                let middle = (a + b) / 2.0;
                cells.push((middle, b, depth + 1));
                cells.push((a, middle, depth + 1));
                continue;
            }
        };
        if side.is_some_and(|first| first != of_cell) {
            return None;
        }
        side = Some(of_cell);
    }
    side
}

/// The surfaces the edges of the profile `p`, moved by `place`, sweep in the segment `motion`: along a line that of the
/// extrusion, otherwise the translational surface of the two curves in its simplest form
/// ([`GeometricAlgorithmsCurve::sweep_along`]).
///
/// # Preconditions
/// The motion does not turn the profile; [`carry`] has decided the path.
///
/// # Cost
/// A surface per edge.
pub(super) fn surfaces(world: &World, p: &Profile, place: &Transform, motion: &Motion) -> BTreeMap<EdgeId, Swept> {
    let swept = |e: EdgeId| match motion {
        Motion::Translation(vector) => {
            let edge = world.edge(e);
            Swept::Extruded(edge.curve().transformed(place).extrude(*vector, edge.tolerance()))
        }
        Motion::Along(carried, to) => carried_surface(world, e, place, carried, *to),
        Motion::Turn(..) => unreachable!("a profile that keeps its direction is not turned"),
    };
    p.edges.iter().map(|&e| (e, swept(e))).collect()
}
