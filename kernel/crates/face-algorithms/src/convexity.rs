//! The opening of an edge between its two faces (convex, concave or smooth) and the direction of an edge at its vertex,
//! both read from the normals of its faces. Decided here and not in the oriented geometry, because they need a
//! tolerance.

use std::cmp::Ordering;
use std::f64::consts::PI;

use pm_geometry::{CurveEval, PCurveEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, Extremum, MAX_LOCAL_TOL, NORMAL_ROUNDING, Vec3, classify, compare_exact,
    compare_with_tolerance, floored_tolerance, larger_exact, part_bounds,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeRef, LaneRef, VertexId};

use crate::{Convexity, Cusp};

/// The share of the stretch between two places of an edge within which the place where its faces turn least is found
/// ([`least_turn`]). Around a least value the angle rises with the square of the distance, so that it is found to about
/// the square of this share of what it rises over the stretch, below the angular resolution.
const LEAST_TURN_SHARE: f64 = 1e-6;

/// See [`crate::FaceAlgorithmsEdgeRef::joins_smoothly_at`].
pub(crate) fn joins_smoothly_at(edge: EdgeRef<'_>, t: f64, size: f64) -> bool {
    edge.is_smooth() || (edge.lanes().count() == 2 && !edge.is_slit() && convexity(edge, t, size) == Convexity::Smooth)
}

/// See [`crate::FaceAlgorithmsEdgeRef::joins_smoothly_along`].
pub(crate) fn joins_smoothly_along(edge: EdgeRef<'_>, samples: usize) -> bool {
    assert!(
        samples >= 2,
        "the places along an edge include its two ends, got {samples}"
    );
    if edge.is_smooth() {
        return true;
    }
    let mut lanes = edge.lanes();
    let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) else {
        return false;
    };
    if edge.is_slit() {
        return false;
    }
    let tol = floored_tolerance(edge.tolerance());
    let joins_over = |t: f64, size: f64| {
        let na = a.face().normal(a.pcurve().eval(t));
        let nb = b.face().normal(b.pcurve().eval(t));
        na.is_same_direction_within(nb, size, tol)
    };
    // Both faces hold the edge, so they extend at least as far as it does: normals that differ over the reach of the
    // edge differ over the faces, and the boxes of the faces are asked only for an edge that passes here. A sharp
    // edge costs two normals and three points of its curve.
    let curve = edge.curve();
    let (start, middle, end) = (curve.eval(edge.t0()), edge.middle(), curve.eval(edge.t1()));
    let reach = larger_exact(
        start.dist(middle),
        middle.dist(end),
        "the two halves of the chord of an edge, the longer of which the faces reach at least; a tie changes nothing",
    );
    if !joins_over(edge.t0(), reach) {
        return false;
    }
    let size = a.face().space_box().union(&b.face().space_box()).diagonal();
    part_bounds(edge.t0(), edge.t1(), samples - 1).all(|t| joins_over(t, size))
}

/// See [`crate::FaceAlgorithmsEdgeRef::convexity`].
pub(crate) fn convexity(edge: EdgeRef<'_>, t: f64, size: f64) -> Convexity {
    assert!(
        size.is_finite() && compare_exact(size, 0.0, "a length against none") != Ordering::Less,
        "the size an edge is seen over is finite and not negative, got {size}"
    );
    let opening = opening(edge, t);
    match classify(opening * size, MAX_LOCAL_TOL) {
        Comparison::Less => Convexity::Concave(-opening),
        Comparison::Within => Convexity::Smooth,
        Comparison::Greater => Convexity::Convex(opening),
    }
}

/// See [`crate::FaceAlgorithmsEdgeRef::middle_convexity`].
pub(crate) fn middle_convexity(edge: EdgeRef<'_>) -> Convexity {
    convexity(edge, (edge.t0() + edge.t1()) / 2.0, edge.space_box().diagonal())
}

/// See [`crate::FaceAlgorithmsEdgeRef::opening`]. Smoothness along the whole edge is stored, not measured: a smooth
/// edge answers without evaluating geometry.
pub(crate) fn opening(edge: EdgeRef<'_>, t: f64) -> f64 {
    if edge.is_smooth() {
        return 0.0;
    }
    let mut lanes = edge.lanes();
    let (Some(a), Some(b)) = (lanes.next(), lanes.next()) else {
        panic!(
            "the opening of an edge needs two lanes, got {}",
            edge.data().lane_count()
        );
    };
    // Two lanes in two loops of one face (a side edge on both rims of the side face of a twisted sweep) open like
    // two faces: each lane has its place (u, v) on the face.
    assert!(!edge.is_slit(), "the opening of an edge needs two loops, not a slit");
    let turn = turn_across(a, b, t);
    // Within the angular resolution the faces do not turn across the edge.
    match classify(turn, ANGULAR_RESOLUTION) {
        Comparison::Within => return 0.0,
        Comparison::Less | Comparison::Greater => {}
    }
    let angle = turn.abs();
    match compare_with_tolerance(angle, PI, ANGULAR_RESOLUTION) {
        Comparison::Less => turn,
        // The normals are opposite within the angular resolution: the faces fold onto each other. The edge is the
        // limit of a convex wedge as its angle goes to 0 or of a concave one as the empty space closes, and only the
        // curvatures tell which. Where they do not either, the faces lie on each other: a wedge of no thickness,
        // which the check of the body finds, not the convexity of its edge.
        Comparison::Within | Comparison::Greater => match cusp_at(edge, t, edge.tolerance()) {
            Some(Cusp::Crack) => -angle,
            Some(Cusp::Knife) | None => angle,
        },
    }
}

/// The turn from the normal of the face of `a` to that of the face of `b`, two lanes of one edge, about the edge at t:
/// positive where the faces bend outwards, in (−π, π].
///
/// The face of `a` lies left of the tangent of its lane, so the normals turn right-handed about that tangent where the
/// faces bend outwards. Only what they turn across the edge counts, in size as in sign: on an edge that both faces
/// hold within its tolerance only, their normals can lean against each other along the edge as well
/// ([`crate::FaceAlgorithmsEdgeRef::opening`]). Where the curve of the edge stands still it gives no direction to turn
/// about, and the angle between the normals is the turn, outwards.
///
/// # Cost
/// The normals of both faces and the tangent of the edge.
fn turn_across(a: LaneRef<'_>, b: LaneRef<'_>, t: f64) -> f64 {
    let [na, nb] = [a, b].map(|lane| OrientedLaneRef::normal(lane, t));
    match a.tangent(t).normalized() {
        Some(along) => na.angle_about(nb, along),
        None => na.angle(nb),
    }
}

/// See [`crate::FaceAlgorithmsEdgeRef::least_turn`].
pub(crate) fn least_turn(edge: EdgeRef<'_>, samples: usize) -> (f64, f64) {
    assert!(
        samples >= 2,
        "the places along an edge include its two ends, got {samples}"
    );
    let turn = |t: f64| opening(edge, t).abs();
    let less = |a: f64, b: f64| {
        compare_exact(
            a,
            b,
            "angles between the normals of one edge, the least of which is sought; a tie keeps the first",
        ) == Ordering::Less
    };
    let places: Vec<(f64, f64)> = part_bounds(edge.t0(), edge.t1(), samples - 1)
        .map(|t| (t, turn(t)))
        .collect();
    let last = places.len() - 1;
    let least = places
        .iter()
        .copied()
        .reduce(|best, place| if less(place.1, best.1) { place } else { best })
        .expect("an edge has places");
    // Faces that turn alike at every place turn so along the whole edge, as along every edge of a box and every rim.
    if places
        .iter()
        .all(|&(_, angle)| classify(angle - least.1, ANGULAR_RESOLUTION) == Comparison::Within)
    {
        return least;
    }
    // The last place of a ring is its first one: beside it lie the second and the last but one.
    let ring = edge.is_ring();
    let beside = |k: usize| {
        let before = if k > 0 { Some(k - 1) } else { ring.then(|| last - 1) };
        let after = if k < last { Some(k + 1) } else { ring.then_some(1) };
        [before, after]
    };
    (0..=last)
        .filter(|&k| beside(k).into_iter().flatten().all(|n| !less(places[n].1, places[k].1)))
        .map(|k| {
            let (a, b) = (places[k.saturating_sub(1)].0, places[(k + 1).min(last)].0);
            let (t, value) = Extremum::maximize(|t| -turn(t), a, b, LEAST_TURN_SHARE * (b - a));
            (t, -value)
        })
        .fold(least, |best, place| if less(place.1, best.1) { place } else { best })
}

/// See [`crate::FaceAlgorithmsEdgeRef::cusp_at`].
pub(crate) fn cusp_at(edge: EdgeRef<'_>, t: f64, tol: f64) -> Option<Cusp> {
    let mut lanes = edge.lanes();
    let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) else {
        return None;
    };
    let size = edge.space_box().diagonal();
    let [na, nb] = [a, b].map(|lane| OrientedLaneRef::normal(lane, t));
    match na.side_within(nb, size, tol) {
        Comparison::Less => {}
        Comparison::Within | Comparison::Greater => return None,
    }
    // The faces part to the side of the normal of the first one where their normal curvatures across the edge, each
    // for its own normal, add up to less than zero: the empty space lies between them.
    let parting = a.normal_curvature_across(t)? + b.normal_curvature_across(t)?;
    match classify(parting, 2.0 * tol / (size * size)) {
        Comparison::Less => Some(Cusp::Crack),
        Comparison::Greater => Some(Cusp::Knife),
        Comparison::Within => None,
    }
}

/// See [`crate::FaceAlgorithmsEdgeRef::direction_at`].
pub(crate) fn direction_at(edge: EdgeRef<'_>, v: VertexId) -> (f64, Option<Vec3>) {
    direction_leaving(edge, edge.leaving(v))
}

/// See [`crate::FaceAlgorithmsEdgeRef::direction_at_end`].
pub(crate) fn direction_at_end(edge: EdgeRef<'_>, at_end: bool) -> (f64, Option<Vec3>) {
    direction_leaving(edge, edge.leaving_end(at_end))
}

/// The direction of `edge` at the parameter `t` of an end, from the tangent `derivative` of its curve there pointing
/// away from that end ([`EdgeRef::leaving`]): that of [`crate::FaceAlgorithmsEdgeRef::direction_at`].
fn direction_leaving(edge: EdgeRef<'_>, (t, derivative): (f64, Vec3)) -> (f64, Option<Vec3>) {
    let Some(along) = derivative.normalized() else {
        return (t, None);
    };
    (t, Some(crossing(edge, t, along).unwrap_or(along)))
}

/// The direction in which the surfaces of the two faces of `edge` cross at t, n_a × n_b normalized, with the sense of
/// `along`, the unit tangent of the curve of the edge there; empty where the normals of the faces do not resolve the
/// angle between them ([`crate::FaceAlgorithmsEdgeRef::direction_at`]).
///
/// The normals are taken at the points of the lanes, s = sin θ = |n_a × n_b| for the angle θ between them. The
/// tolerance τ of the edge holds its curve and the points of its lanes within τ of both surfaces, so each point of a
/// lane lies within 2τ of the surface it is not on, and so up to w = 2τ / s across from the line in which the two
/// surfaces cross. There the normals turn from those on that line by up to the largest principal curvature of each
/// surface times w, besides their rounding ([`NORMAL_ROUNDING`] each): that sum is the uncertainty of the normals. The
/// normals resolve the angle between them where s is larger than it, three-valued with the angular resolution as the
/// tolerance; where it is not certainly larger (within or below), the direction of their cross product is the choice
/// of that uncertainty, and the faces give none. Normals parallel within the angular resolution give none either.
///
/// The direction of the faces turns by the uncertainty over s (below one radian where they resolve the angle). Where it
/// stands on the tangent of the curve within that turn, it is no direction of this edge, whose curve runs along both
/// faces, and the curve gives no sense to it: the curve gives the direction.
///
/// # Cost
/// O(1) for an edge stored as smooth, a slit or an edge without two lanes. Otherwise the second derivatives of both
/// surfaces.
fn crossing(edge: EdgeRef<'_>, t: f64, along: Vec3) -> Option<Vec3> {
    if edge.is_smooth() || edge.is_slit() {
        return None;
    }
    let mut lanes = edge.lanes();
    let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) else {
        return None;
    };
    // The unit normal of the surface of the face at the point of the lane, and the largest turn of that normal per unit
    // of length moved on the surface. Its orientation does not matter: the sense comes from the curve.
    let normal = |lane: LaneRef<'_>| {
        let d = lane.own_derivatives(t, 2);
        Some((d.normal()?, d.fundamental_forms()?.principal().largest_magnitude()))
    };
    let ((na, ka), (nb, kb)) = (normal(a)?, normal(b)?);
    let cross = na.cross(nb);
    let sine = cross.length();
    // The sine of the angle between unit normals, not negative: within the angular resolution they are parallel.
    match classify(sine, ANGULAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => return None,
        Comparison::Greater => {}
    }
    // Twice the tolerance: a point of a lane within it of the curve, which lies within it of the other surface.
    let across = 2.0 * edge.tolerance() / sine;
    // The rounding of two normals and their turn over the distance across.
    let uncertainty = 2.0 * NORMAL_ROUNDING + (ka + kb) * across;
    match compare_with_tolerance(sine, uncertainty, ANGULAR_RESOLUTION) {
        Comparison::Greater => {}
        Comparison::Less | Comparison::Within => return None,
    }
    let direction = cross * (1.0 / sine);
    // The cosine of the angle between two unit vectors, which misses the right angle by about its value.
    match classify(direction.dot(along), uncertainty / sine) {
        Comparison::Greater => Some(direction),
        Comparison::Less => Some(-direction),
        Comparison::Within => None,
    }
}
