//! Whether a point lies in a face, and a point surely inside a face.
//!
//! The region of a face is bounded by its loops: the face lies left of every lane, in (u, v) too, as the oriented
//! geometry gives the tangents. The test therefore starts from a point on the boundary whose left side is inside (the
//! middle of the first lane) instead of a point at infinity, which closed surfaces do not have, and counts the signed
//! crossings of the path from there to the point: leaving the face −1, entering +1. Whether a point lies on the
//! boundary is decided before, in space, because the tolerance of an edge is a length in space.

use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Contact, CurvePoint, PreparedPCurve};
use pm_geometry::{CurveEval, Line2, PCurve, PCurveEval, Surface, SurfaceEval, periods_meeting};
use std::cell::LazyCell;
use std::cmp::Ordering;

use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Range, Vec2, atan2, classify as classify_value, compare_exact,
    compare_parameters, compare_with_tolerance, equal_exact, first_order_reach, is_tangent_within, larger_exact,
    largest_exact, parameter_resolution_at, parameter_step, part_middles, sin,
};
use pm_topology::{Direction, Facing, LanePos};
use pm_trace::{Counter, Module, Trace};

use crate::lanes::LaneIndex;
use crate::source::FaceSource;
use crate::{CLASSIFY_MAX_RETRIES, CLASSIFY_RETRY_FRACTION, Containment, UV_CROSSING_TOL};

/// Length up to which a path of the point-in-face test that crosses a lane beside the point is resolved at the finest
/// tolerance, in the parameter plane. At the coarse one a path no longer than that tolerance meets the lane at both its
/// ends, and one a few times as long still grazes what lies beside them; the ends of a path of more than ten times
/// [`UV_CROSSING_TOL`] lie well apart.
const SHORT_PATH: f64 = 10.0 * UV_CROSSING_TOL;

/// How many tolerances of a vertex the start of a path keeps from it: the ends of the lanes that meet there lie within
/// one of it, within a second their curves may still run past each other, and the third is for what they turn there.
const CLEAR_OF_VERTEX: f64 = 3.0;

/// See [`crate::FaceAlgorithmsFaceRef::classify`].
pub(crate) fn classify<'w, S: FaceSource<'w>>(source: S, uv: Vec2) -> Containment {
    classify_in(source, uv, None)
}

/// [`classify`], with the lanes near the point and the paths found through `index` (built over `source`) instead of
/// testing the box of every lane.
pub(crate) fn classify_in<'w, S: FaceSource<'w>>(source: S, uv: Vec2, index: Option<&LaneIndex>) -> Containment {
    attempt_in(source, uv, index).unwrap_or_else(|| {
        inconsistent(
            source,
            format!("every path to {uv:?} in a face is degenerate from every lane after {CLASSIFY_MAX_RETRIES} moves"),
        )
    })
}

/// [`classify_in`], empty where every path to `uv` is degenerate: on a face whose loops an operation is rebuilding, as
/// the sewing of a blend asks, that is no defect of a finished face.
pub(crate) fn attempt_in<'w, S: FaceSource<'w>>(source: S, uv: Vec2, index: Option<&LaneIndex>) -> Option<Containment> {
    query_in(source, uv, index).unwrap_or_else(|sum| {
        inconsistent(
            source,
            format!("the crossings of the path to {uv:?} in a face sum to {sum}, neither 0 nor -1"),
        )
    })
}

/// The shared classification query, returning inconsistent crossing counts to a caller planning an unfinished
/// boundary. Created faces treat those counts as bugs through `attempt_in`.
///
/// # Preconditions
/// `uv` lies in the domain of the surface: the boundary is decided at its point in space.
pub(crate) fn query_in<'w, S: FaceSource<'w>>(
    source: S,
    uv: Vec2,
    index: Option<&LaneIndex>,
) -> Result<Option<Containment>, i32> {
    Trace::count(Counter::Classifications, 1);
    if source.loop_count() == 0 {
        return Ok(Some(Containment::Inside));
    }
    if let Some(boundary) = boundary_in_space(source, uv, index) {
        return Ok(Some(boundary));
    }
    side_by_crossings(source, uv, index)
}

/// See [`crate::FaceAlgorithmsFaceRef::try_lies_within_against`]: the side of the place beyond the box `reach`, as far
/// beyond its upper corner as the box is wide and high, by the crossings of its paths alone ([`side_by_crossings`]). On
/// a surface without periods the lanes all lie in the box and the plane beyond it is connected, so that every place
/// beyond the box lies on the side of this one. The place is a place of the parameter plane and is not evaluated on the
/// surface: it need not lie in the domain of the surface.
pub(crate) fn lies_within<'w, S: FaceSource<'w>>(source: S, reach: Box2) -> Option<bool> {
    if source.loop_count() == 0 || source.surface().is_periodic() || !reach.is_finite() {
        return Some(false);
    }
    Trace::count(Counter::Classifications, 1);
    // A loop bounds an area, so its box has width and height, and this place lies beyond it.
    let beyond = reach.max + (reach.max - reach.min);
    let side = side_by_crossings(source, beyond, None).ok().flatten();
    side.map(|side| side == Containment::Outside)
}

/// The side of `uv` against the region of `source` by the signed crossings of a path to it in the parameter plane
/// alone: inside where they sum to 0, outside at −1, the sum itself where it is neither; empty where every path is
/// degenerate. Nothing is evaluated on the surface at `uv`.
///
/// # Preconditions
/// `source` has a loop. `uv` lies off the boundary: [`boundary_in_space`] decided that before, or the caller knows it
/// of a place beyond the box of the lanes.
///
/// # Cost
/// O(lanes × shifts by periods) intersections in the parameter plane per path, with an index only of the lanes near it
/// and first along the shortest path; only where all coarse paths fail, two points per lane, one Lipschitz bound of the
/// surface and the paths again ([`spatial_tolerance`]), and only where those fail too the paths once more
/// ([`finest_tolerance`]).
fn side_by_crossings<'w, S: FaceSource<'w>>(
    source: S,
    uv: Vec2,
    index: Option<&LaneIndex>,
) -> Result<Option<Containment>, i32> {
    let found;
    let openings = match index {
        Some(index) => index.openings(),
        None => {
            found = openings(source);
            &found[..]
        }
    };
    // Every copy of the point by whole periods has the side of the point, since the lanes are taken at every shift: a
    // path runs to the copy nearest to its start, the short way.
    let path_from = |start: Vec2| (start, source.surface().unrolled(uv, start));
    let side = |path: (Vec2, Vec2), reference: LanePos, tol: f64, openings: &[[Vec2; 2]]| {
        crossing_sum(source, path, reference, (index, openings), tol).map(|sum| match sum {
            0 => Ok(Containment::Inside),
            -1 => Ok(Containment::Outside),
            sum => Err(sum),
        })
    };
    // A finer path may pass between two lanes at any vertex: every joint closes its loop.
    let joints: LazyCell<Vec<[Vec2; 2]>, _> =
        LazyCell::new(|| source.lanes().filter_map(|lane| joint(source, lane)).collect());
    // The path from the place of a lane beside the point is short, crosses that lane squarely and meets few others.
    // From the middle of a long lane the path to a point just beside it runs along the lane, within the tolerance of it
    // over many of its spans, and is no clean crossing of it.
    let range = || index.map_or_else(|| source.uv_box(), LaneIndex::face_range);
    let beside = |index: &LaneIndex| {
        index.nearest_first(uv).find_map(|reference| {
            let path = path_from(start_beside(source, uv, reference, index)?);
            match classify_value((path.1 - path.0).length(), SHORT_PATH) {
                Comparison::Greater => side(path, reference, UV_CROSSING_TOL, openings),
                Comparison::Less | Comparison::Within => side(path, reference, finest_tolerance(range(), uv), &joints),
            }
        })
    };
    if let Some(side) = index.and_then(beside) {
        return side.map(Some);
    }
    // When every move on the first lane is degenerate, the next lanes serve as references in turn: the left of every
    // lane is inside, and a point on the extension of a straight lane cannot be classified from that lane. With an
    // index the lanes nearest to the point come first, so that the path crosses few lanes.
    let from = |reference: LanePos, tol: f64, openings: &[[Vec2; 2]]| {
        let edge = source.lane_edge(reference);
        let (t0, t1) = (edge.t0(), edge.t1());
        let middle = (t0 + t1) / 2.0;
        (0..=CLASSIFY_MAX_RETRIES).find_map(|attempt| {
            let t = middle + retry_steps(attempt) * CLASSIFY_RETRY_FRACTION * (t1 - t0);
            side(
                path_from(source.lane_pcurve(reference).eval(t)),
                reference,
                tol,
                openings,
            )
        })
    };
    // A path can graze a vertex or a lane within the tolerance though the point is clear of the boundary in space, which
    // was decided before and stays final: where every path does, the crossings are resolved at finer tolerances.
    let paths = |tol: f64, openings: &[[Vec2; 2]]| match index {
        Some(ix) => ix
            .nearest_first(uv)
            .find_map(|reference| from(reference, tol, openings)),
        None => source.lanes().find_map(|reference| from(reference, tol, openings)),
    };
    if let Some(side) = paths(UV_CROSSING_TOL, openings) {
        return side.map(Some);
    }
    // At the coarse tolerance they are the same paths.
    let finer = |tol: f64| match compare_parameters(tol, UV_CROSSING_TOL) {
        Comparison::Less => paths(tol, &joints),
        Comparison::Within | Comparison::Greater => None,
    };
    spatial_tolerance(source.surface(), range(), uv)
        .and_then(finer)
        .or_else(|| finer(finest_tolerance(range(), uv)))
        .transpose()
}

/// The parameter tolerance that covers no more than the linear resolution in space around the boundary of a face on
/// `surface`, whose range is `lanes`, and `uv`; empty where the surface gives no bound for it. A fixed distance in the
/// parameter plane can cover more than the edge tolerance in space: a Lipschitz bound L gives
/// |S(p) − S(q)| ≤ L |p − q|, hence [`LINEAR_RESOLUTION`] / L.
///
/// # Cost
/// One Lipschitz bound of the surface over the box of the lanes and `uv`.
fn spatial_tolerance(surface: &Surface, lanes: Box2, uv: Vec2) -> Option<f64> {
    let domain = surface.domain(lanes.union(&Box2::from_points([uv]))).range;
    // Derivative bounds require a rectangle in the domain, which holds the point being classified. A surface
    // that ends where a face ends (the tip of a blend at a run-out) may have the box of the lanes reach beyond
    // it, by what the hull of a fitted lane overshoots: the bound over the part in the domain serves the paths
    // in it. A point beyond the domain is no point of the surface; the bound serves the paths to it where it
    // lies beyond the box of the lanes by more than the coarse tolerance: the paths meet lanes only in that
    // box, whose part in the domain the rectangle holds, and none of them ends near a lane.
    if !domain.contains(uv) && lanes.expanded(UV_CROSSING_TOL).contains(uv) {
        return None;
    }
    let tol = parameter_step(LINEAR_RESOLUTION, surface.lipschitz(domain)?)?;
    match compare_parameters(tol, 0.0) {
        Comparison::Less | Comparison::Within => None,
        Comparison::Greater => Some(tol),
    }
}

/// The parameter resolution over the boundary of a face, whose range is `lanes`, and `uv`
/// ([`parameter_resolution_at`]): the finest tolerance of a path.
///
/// A point just beyond a vertex needs it: every path to it from inside the face passes the vertex at a fraction of its
/// distance from it, the sine of the angle between them, and near a corner between two lanes at a small angle that is
/// a small fraction for all of them. The point can lie clear of the vertex in space while no path does.
fn finest_tolerance(lanes: Box2, uv: Vec2) -> f64 {
    let reach = lanes.union(&Box2::from_points([uv]));
    parameter_resolution_at(largest_exact(
        [
            reach.min.x.abs(),
            reach.min.y.abs(),
            reach.max.x.abs(),
            reach.max.y.abs(),
        ],
        0.0,
        "magnitudes of the coordinates of a box, of which the largest bounds the resolution; a tie changes nothing",
    ))
}

/// The joint of `lane` with the next one of its loop in the parameter plane: between the end of the lane and the start
/// of the next one, in the turn of the surface in which it lies nearest to that end. It runs as the lanes do with the
/// face on the left ([`FaceSource::uv_tangent`]), on an inward face from the start of the next one back to the end of
/// the lane. Empty at a pole of the surface, where the loop jumps along the parameter that names one point.
///
/// # Cost
/// Two evaluations of a curve in the parameter plane and a question to the poles of the surface.
fn joint<'w, S: FaceSource<'w>>(source: S, lane: LanePos) -> Option<[Vec2; 2]> {
    let ends = |lane: LanePos| {
        let (edge, pcurve) = (source.lane_edge(lane), source.lane_pcurve(lane));
        let (start, end) = (pcurve.eval(edge.t0()), pcurve.eval(edge.t1()));
        match source.lane_direction(lane) {
            Direction::Along => (start, end),
            Direction::Against => (end, start),
        }
    };
    let next = LanePos {
        index: (lane.index + 1) % source.lane_count(lane.r#loop),
        ..lane
    };
    let (end, start) = (ends(lane).1, ends(next).0);
    let surface = source.surface();
    if surface.is_pole(end, LINEAR_RESOLUTION) {
        return None;
    }
    let start = surface.unrolled(start, end);
    Some(match source.facing() {
        Facing::Outward => [end, start],
        Facing::Inward => [start, end],
    })
}

/// The openings of the loops of `source` in the parameter plane that a path at [`UV_CROSSING_TOL`] may pass: the joints
/// ([`joint`]) at the vertices whose local tolerance is above the linear resolution. There the end of a lane and the
/// start of the next one may lie apart by as much as that tolerance, far more than a path keeps from the end of a lane,
/// and a path between them passes the boundary without meeting a lane, or meets the end of a lane that runs past the
/// other. The segment over the opening closes the loop: crossed like a lane ([`crossing_sum`]), it makes the count that
/// of a closed curve. A finer path asks every joint of the loops ([`side_by_crossings`]).
///
/// # Cost
/// The tolerances of the vertices of every lane, and a joint at each above the linear resolution; an allocation only
/// where there is one.
pub(crate) fn openings<'w, S: FaceSource<'w>>(source: S) -> Vec<[Vec2; 2]> {
    source
        .lanes()
        .filter(|&lane| {
            compare_exact(
                source.lane_edge(lane).largest_vertex_tolerance(),
                LINEAR_RESOLUTION,
                "a stored tolerance against the resolution it is at least: beyond it the vertex has one of its own",
            ) == Ordering::Greater
        })
        .filter_map(|lane| joint(source, lane))
        .collect()
}

/// What the path from `start` along the unit `direction` over `length` adds to its sum ([`crossing_sum`]) by crossing
/// the segments `openings` ([`openings`]), each shifted by the multiples of the periods at which it can reach the path.
///
/// Decided exactly by the sides of the two ends of a segment: a path within the tolerance of either of them meets the
/// lane that ends there within it, and is degenerate by that hit.
///
/// # Cost
/// Two cross products per opening and shift.
fn across_openings(
    openings: &[[Vec2; 2]],
    (start, direction, length): (Vec2, Vec2, f64),
    periods: (Option<f64>, Option<f64>),
) -> i32 {
    let reach = Box2::from_points([start, start + direction * length]);
    let exceeds = |a: f64, b: f64| {
        compare_exact(
            a,
            b,
            "offsets of the ends of an opening from a path that passes neither within its tolerance",
        ) == Ordering::Greater
    };
    openings
        .iter()
        .flat_map(|&[a, b]| {
            shifts(move || Box2::from_points([a, b]), reach, periods).map(move |shift| [a + shift, b + shift])
        })
        .map(|[a, b]| {
            let (from, to) = (direction.cross(a - start), direction.cross(b - start));
            let to_left = match (exceeds(from, 0.0), exceeds(to, 0.0)) {
                (true, false) => true,
                (false, true) => false,
                (true, true) | (false, false) => return 0,
            };
            let along = (a - start).dot(direction) + from / (from - to) * (b - a).dot(direction);
            match (exceeds(along, 0.0), exceeds(length, along), to_left) {
                (true, true, true) => 1,
                (true, true, false) => -1,
                (false, _, _) | (_, false, _) => 0,
            }
        })
        .sum()
}

/// Where the path to `uv` starts that crosses `lane` squarely: the place of the lane where the distance from the point
/// is least along it ([`PreparedPCurve::place_beside`]). None where that place is an end of the lane, from which a path
/// may run along it, and where the left of the lane is not known to be inside the face there ([`is_left_inside`]).
///
/// # Cost
/// That of [`PreparedPCurve::place_beside`] and of [`is_left_inside`].
fn start_beside<'w, S: FaceSource<'w>>(source: S, uv: Vec2, lane: LanePos, index: &LaneIndex) -> Option<Vec2> {
    let edge = source.lane_edge(lane);
    let (t0, t1) = (edge.t0(), edge.t1());
    let curve = source.lane_pcurve(lane);
    let copy = source.surface().unrolled(uv, curve.eval((t0 + t1) / 2.0));
    let place = index.curve(lane).place_beside(copy);
    let is_end = |end: f64| equal_exact(&place, &end, "a place kept in a range, on an end of it or not");
    (!is_end(t0) && !is_end(t1) && is_left_inside(source, lane, place, index)).then(|| curve.eval(place))
}

/// Whether the left of `lane` at the parameter `t` of its edge lies inside the face for certain: the place keeps
/// [`CLEAR_OF_VERTEX`] from the vertices of the edge, and no lane of another edge comes within the tolerances of both
/// edges. Nearer than that the lanes may run past each other or lie on each other, and what lies on the left of the one
/// may lie on the right of the other. The other lane of the same edge runs along the same curve, and a path that starts
/// there counts it as well ([`crossing_sum`]).
///
/// # Cost
/// An evaluation of the edge and a projection onto every edge whose box holds the place.
fn is_left_inside<'w, S: FaceSource<'w>>(source: S, lane: LanePos, t: f64, index: &LaneIndex) -> bool {
    let edge = source.lane_edge(lane);
    let at = edge.curve().eval(t);
    let is_beyond = |distance: f64, reach: f64| match classify_value(distance, reach) {
        Comparison::Greater => true,
        Comparison::Within | Comparison::Less => false,
    };
    edge.vertices()
        .all(|vertex| is_beyond(vertex.point().dist(at), CLEAR_OF_VERTEX * vertex.tolerance()))
        && index.near_in_space(at, edge.tolerance()).all(|other| {
            let beside = source.lane_edge(other);
            let reach = || edge.tolerance() + beside.tolerance();
            beside.id() == edge.id() || is_beyond(index.edge_curve(other).project(at).1, reach())
        })
}

/// The move of the reference point at an attempt, in steps of [`CLASSIFY_RETRY_FRACTION`]: none, then alternately
/// to both sides of the middle, one step and then two.
fn retry_steps(attempt: usize) -> f64 {
    let steps = attempt.div_ceil(2) as f64;
    if attempt % 2 == 1 { steps } else { -steps }
}

/// `Boundary` with the nearest lane if the point x = surface(uv) lies within the tolerance of the edge of a lane:
/// candidates are the lanes whose edge has a box, grown by its tolerance, that contains x (found through `index`, which
/// keeps those boxes, or by the box of every edge); for those the projection of x onto the curve. The smallest distance
/// wins, on equal distances the first lane.
fn boundary_in_space<'w, S: FaceSource<'w>>(source: S, uv: Vec2, index: Option<&LaneIndex>) -> Option<Containment> {
    let x = source.surface().eval(uv.x, uv.y);
    let mut best: Option<(f64, LanePos, f64)> = None;
    let mut consider = |lane: LanePos| {
        let edge = source.lane_edge(lane);
        // An index keeps the curves of the edges prepared.
        let (t, distance) = match index {
            Some(ix) => ix.edge_curve(lane).project(x),
            None => edge.curve().project(x, edge.t0(), edge.t1()),
        };
        match classify_value(distance, edge.tolerance()) {
            // The point lies within the tolerance of the edge. A distance is not negative, so it never lies below
            // zero by more than the tolerance.
            Comparison::Less | Comparison::Within => {}
            Comparison::Greater => return,
        }
        let nearer = best.is_none_or(|(d, _, _)| {
            compare_exact(
                distance,
                d,
                "distances to the candidates, the nearer of which wins; on a tie the first lane stays",
            ) == Ordering::Less
        });
        if nearer {
            best = Some((distance, lane, t));
        }
    };
    match index {
        Some(ix) => ix.near_in_space(x, 0.0).for_each(&mut consider),
        None => source
            .lanes()
            .filter(|&lane| {
                let edge = source.lane_edge(lane);
                edge.space_box().expanded(edge.tolerance()).contains(x)
            })
            .for_each(&mut consider),
    }
    best.map(|(_, lane, t)| Containment::Boundary(lane, t))
}

/// The signed sum of the crossings of the path from `start` (on the reference lane, at its parameter) to `end` with the
/// lanes and with the segments `openings` that close their loops ([`openings`]); empty
/// if the path is degenerate: through a vertex, touching or along a lane, or ending exactly on a lane in (u, v). The
/// path begins on the left of the reference lane, the side of the face: at the start, the reference lane counts only
/// if the path leaves to its right, the partner of an edge with the face on both sides (a slit, or the ring along which a
/// torus is cut open) only if it leaves to its left.
///
/// A path that leaves its lane at a small angle stays within the tolerance of it over a stretch far longer than the
/// tolerance ([`first_order_reach`]), and the intersection reports the one meeting of that stretch anywhere in it, not
/// at the start. Where it reports none at the start, the first meeting with the lane within the stretch is that of the
/// start. E.g. from the middle of a ring to a point 2.3 · 10⁻⁵ beside it, half a turn on.
///
/// A point within [`UV_CROSSING_TOL`] of a lane in (u, v) need not lie within the tolerance of its edge in space,
/// which decided the boundary before: on a cylinder of radius 2 a point 1.3·10⁻⁵ from an edge along u lies
/// 6.6·10⁻⁶ from its lane. Every path to it ends at the lane, and were that degenerate, no path would decide. The
/// hit at the end counts if the point lies on the side of the lane the path turned to: then the path crossed it.
/// The coarse paths use [`UV_CROSSING_TOL`]; if none decides, [`side_by_crossings`] resolves them finer.
/// The start alike: on a face narrower in
/// (u, v) than [`UV_CROSSING_TOL`] (a sliver 1.3·10⁻⁵ wide in u on a cylinder of radius 82, 10⁻³ in space) the
/// middle of the reference lane lies within it of the lane across, and the path leaving away from that lane meets it
/// at its start. The hit there counts if the start lies on the side of the lane the path turned away from.
///
/// The path also runs along a lane where it meets it at an angle within what the curvature of the lane leaves open
/// ([`is_tangent_within`] with `tol`, the path being straight): there the lane, bending, crosses back
/// within about the tolerance, and the two crossings are one hit whose tangent may be that of either.
fn crossing_sum<'w, S: FaceSource<'w>>(
    source: S,
    (start, end): (Vec2, Vec2),
    reference: LanePos,
    (index, openings): (Option<&LaneIndex>, &[[Vec2; 2]]),
    tol: f64,
) -> Option<i32> {
    let path = end - start;
    let length = path.length();
    match classify_value(length, tol) {
        // A path not longer than the tolerance meets every lane near it at its start and its end: degenerate. A
        // length is not negative.
        Comparison::Less | Comparison::Within => return None,
        Comparison::Greater => {}
    }
    let direction = path * (1.0 / length);
    let reference_edge = source.lane_edge(reference).id();
    let mut sum = 0;
    // Of the reference lane and of its partner on a slit: whether a meeting at the start was reported, and the first
    // one in the stretch beside the lane, with whether the path goes to its left there.
    let mut met_at_start = [false; 2];
    let mut beside: [Option<(f64, bool)>; 2] = [None; 2];
    for_each_hit(source, start, direction, length, index, tol, |hit| {
        let tangent = source.uv_tangent(hit.lane, hit.s);
        let turn = tangent.cross(direction);
        let angle = atan2(turn.abs(), tangent.dot(direction).abs());
        let curvature = source.uv_curvature(hit.lane, hit.s).unwrap_or(0.0);
        if is_tangent_within(angle, curvature, tol) {
            return None;
        }
        // The path is not tangent to the lane (tested just before): the angle between them exceeds the angular
        // resolution, so the cross product is not zero, and its sign is that of the angle.
        let to_left = compare_exact(
            turn,
            0.0,
            "the cross product of a path and a lane it is not tangent to, which is not zero",
        ) == Ordering::Greater;
        let at_start = at_path_start(hit.t, tol);
        let own = usize::from(hit.lane != reference);
        // The partner runs along the reference lane in any turn of the surface: where the face goes all the way around
        // to the other side of the edge, a period away. Another turn of the reference lane itself is another place.
        let on_own_edge = (own == 1 || !hit.shifted) && source.lane_edge(hit.lane).id() == reference_edge;
        if on_own_edge && at_start {
            met_at_start[own] = true;
            if hit.contact == Contact::Tangential {
                // The path leaves along the lane: which side it takes is not decided by the tangents.
                return None;
            }
            // The path starts on the left of the reference lane, so on the right of its partner on a slit; only a
            // change of side counts.
            let from_left = hit.lane == reference;
            sum += i32::from(to_left) - i32::from(from_left);
            return Some(());
        }
        if hit.contact == Contact::Tangential || hit.at_vertex {
            return None;
        }
        if at_start {
            // The start lies within the tolerance of another lane in (u, v), on a face narrower there than it: the
            // path crossed that lane only if the start lies on the side the path turned away from. On the lane
            // itself the side is not decided, and the path is degenerate.
            let on_turned_side = match side_of_lane(tangent, hit.on_lane, start) {
                Comparison::Within => return None,
                Comparison::Greater => to_left,
                Comparison::Less => !to_left,
            };
            if on_turned_side {
                return Some(());
            }
        }
        match compare_with_tolerance(hit.t, length, tol) {
            // The point lies off the boundary in space (decided before), but within the tolerance of the lane in
            // (u, v): the path crossed it if the point lies on the side the path turned to. On the lane itself the
            // side is not decided, and the path is degenerate. The intersection reports meetings on the segment
            // [0, length], so none lies beyond its end by more than the tolerance; were one there, it would lie at
            // the end as well.
            Comparison::Within | Comparison::Greater => {
                let on_turned_side = match side_of_lane(tangent, hit.on_lane, end) {
                    Comparison::Within => return None,
                    Comparison::Greater => to_left,
                    Comparison::Less => !to_left,
                };
                if !on_turned_side {
                    return Some(());
                }
            }
            Comparison::Less => {}
        }
        sum += if to_left { 1 } else { -1 };
        let in_stretch = || match classify_value(hit.t, first_order_reach(sin(angle), tol)) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        let is_first = beside[own].is_none_or(|(t, _)| {
            compare_exact(
                hit.t,
                t,
                "places along one path, the first of which counts; a tie is one place",
            ) == Ordering::Less
        });
        if on_own_edge && is_first && in_stretch() {
            beside[own] = Some((hit.t, to_left));
        }
        Some(())
    })?;
    for (own, met) in met_at_start.into_iter().enumerate() {
        if let (false, Some((_, to_left))) = (met, beside[own]) {
            // Counted as a crossing from the other side; at the start only the change of side counts.
            let crossed = if to_left { 1 } else { -1 };
            sum += i32::from(to_left) - i32::from(own == 0) - crossed;
        }
    }
    Some(sum + across_openings(openings, (start, direction, length), source.surface().periods()))
}

/// True if the hit at the arc length `t` along a path of the point-in-face test lies at its start: within
/// `tol` of it in the parameter plane. The intersection reports meetings on the segment [0, length], so none lies
/// before its start by more than the tolerance; were one there, it would lie at the start as well.
fn at_path_start(t: f64, tol: f64) -> bool {
    match classify_value(t, tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// The side of the point `p` against the lane through `on_lane` along its tangent `tangent` in (u, v): the sign of
/// tangent × (p − on_lane), `Greater` on the left. `Within` where the offset of `p` from the line of the tangent does
/// not exceed the parameter resolution at the coordinates of `p` ([`parameter_resolution_at`]): no coordinate is known
/// more finely, so the measurement does not put the point on a side. The cross product is the offset times the length
/// of the tangent, and so is its tolerance.
///
/// A point off the boundary in space by more than the tolerance of its edge lies farther from the lane in (u, v) than
/// the parameter resolution unless the surface stretches a parameter step of 10⁻¹² by more than the linear resolution,
/// which no surface of the model space does; `Within` is the point on the lane.
fn side_of_lane(tangent: Vec2, on_lane: Vec2, p: Vec2) -> Comparison {
    let magnitude = larger_exact(
        p.x.abs(),
        p.y.abs(),
        "magnitudes of the coordinates of one point, of which the larger bounds the resolution; a tie changes nothing",
    );
    classify_value(
        tangent.cross(p - on_lane),
        tangent.length() * parameter_resolution_at(magnitude),
    )
}

/// A meeting of a segment in the parameter plane with a lane.
#[derive(Clone, Copy, Debug)]
pub(crate) struct UvHit {
    /// The parameter on the segment (its arc length from the start).
    pub(crate) t: f64,
    /// The lane.
    pub(crate) lane: LanePos,
    /// The parameter on the lane.
    pub(crate) s: f64,
    /// Whether the segment crosses or touches the lane.
    pub(crate) contact: Contact,
    /// True if the hit lies within the tolerance of an end of the lane on an edge with vertices, or of the joint of two
    /// copies of a ring whose curve in the parameter plane winds: a segment passing that place within the tolerance
    /// need not cross the lane, and a path through it is degenerate. The copies of such a ring lie on one line, which a
    /// path leaving the ring at a shallow angle does not cross again; its distance from the joint a period on may still
    /// be within the tolerance, where the end of the copy took the place of the crossing. On a cylinder of radius 2.5 a
    /// path from the middle of a ring to a point 1.1 · 10⁻⁵ beside it, half a turn and more on, counted a crossing
    /// there.
    pub(crate) at_vertex: bool,
    /// True if the lane was shifted by a period to meet the segment.
    pub(crate) shifted: bool,
    /// The point of the (shifted) lane at `s`.
    pub(crate) on_lane: Vec2,
}

/// A lane that a segment of the parameter plane may meet, as [`for_each_near_lane`] visits it.
struct NearLane<'p> {
    lane: LanePos,
    /// The whole periods by which the lane is moved to meet the segment.
    shift: Vec2,
    /// The curve of the lane, where it lies.
    prepared: &'p PreparedPCurve,
    /// The line of the segment moved back by `shift`, so that the one curve of the lane serves every shift.
    path: PCurve,
}

/// Visits the lanes that the segment from `start` along the unit `direction` over `length` may meet within `tol`, each
/// loop shifted by the multiples of the periods of the surface at which its range can reach the segment, until `visit`
/// returns empty, which is then the result. With `index` (built over `source`), the lanes whose box, shifted by a
/// multiple of the periods at which the range of all lanes can reach the segment, meets it: the same lanes and shifts.
///
/// # Cost
/// A box per lane and shift, or the queries of the trees of `index`; without an index a curve prepared per lane
/// visited.
fn for_each_near_lane<'w, S: FaceSource<'w>>(
    source: S,
    (start, direction, length): (Vec2, Vec2, f64),
    index: Option<&LaneIndex>,
    tol: f64,
    mut visit: impl FnMut(NearLane<'_>) -> Option<()>,
) -> Option<()> {
    let reach = Box2::from_points([start, start + direction * length]).expanded(tol);
    let periods = source.surface().periods();
    let path = |shift: Vec2| PCurve::Line2(Line2::new(start - shift, direction));
    match index {
        // An index keeps the curves of the lanes prepared.
        Some(ix) => {
            for shift in shifts(|| ix.range(), reach, periods) {
                for lane in ix.near_in_plane(LaneIndex::moved(reach, -shift)) {
                    visit(NearLane {
                        lane,
                        shift,
                        prepared: ix.curve(lane),
                        path: path(shift),
                    })?;
                }
            }
        }
        None => {
            for r#loop in 0..source.loop_count() {
                for shift in shifts(|| source.loop_uv_box(r#loop), reach, periods) {
                    for index in 0..source.lane_count(r#loop) {
                        let lane = LanePos { r#loop, index };
                        let edge = source.lane_edge(lane);
                        let (t0, t1) = (edge.t0(), edge.t1());
                        let curve = source.lane_pcurve(lane);
                        if !LaneIndex::moved(curve.bounding_box(t0, t1), shift).intersects(&reach) {
                            continue;
                        }
                        visit(NearLane {
                            lane,
                            shift,
                            prepared: &PreparedPCurve::new(curve.clone(), t0, t1),
                            path: path(shift),
                        })?;
                    }
                }
            }
        }
    }
    Some(())
}

/// Visits the hits of the segment from `start` along the unit `direction` over `length` with every lane it may meet
/// ([`for_each_near_lane`]); empty if the segment runs along a lane, an intersection fails or `visit` returns empty,
/// which ends the visit. `tol` bounds distances in the parameter plane.
///
/// # Cost
/// An intersection per lane and shift whose box meets the segment; no allocation besides the results of the
/// intersections (and the queries of the trees of `index`).
fn for_each_hit<'w, S: FaceSource<'w>>(
    source: S,
    start: Vec2,
    direction: Vec2,
    length: f64,
    index: Option<&LaneIndex>,
    tol: f64,
    mut visit: impl FnMut(UvHit) -> Option<()>,
) -> Option<()> {
    for_each_near_lane(source, (start, direction, length), index, tol, |near| {
        let NearLane {
            lane,
            shift,
            prepared,
            path,
        } = near;
        let points = segment_meets(&path, length, prepared, tol)?;
        if points.is_empty() {
            return Some(());
        }
        let edge = source.lane_edge(lane);
        let (t0, t1) = (edge.t0(), edge.t1());
        let shifted = !equal_exact(
            &shift,
            &Vec2::ZERO,
            "a shift by whole periods, exactly 0 where there is none",
        );
        let on_lane = |t: f64| prepared.curve().eval(t) + shift;
        // On a ring whose curve in the parameter plane winds (it ends whole periods on from its start), the end is the
        // start of the next copy, which reports the same hit. The ends of any other ring are one place, but only as
        // near as its curve was fitted, which can be farther than `tol`.
        let wound = edge.is_ring() && source.surface().turns_between(on_lane(t0), on_lane(t1)) != (0, 0);
        for p in &points {
            let at = p.position.xy() + shift;
            let near = |t: f64| on_lane(t).coincides(at, tol);
            if wound && near(t1) {
                continue;
            }
            visit(UvHit {
                t: p.t,
                lane,
                s: p.s,
                contact: p.contact,
                at_vertex: (wound || !edge.is_ring()) && (near(t0) || near(t1)),
                shifted,
                on_lane: on_lane(p.s),
            })?;
        }
        Some(())
    })
}

/// The meetings of the line `segment` over [0, `length`] with the curve `other` over its range, ascending; empty if the
/// segment runs along the curve within `tol` in the parameter plane or the intersection fails. The caller leaves out the
/// curves whose box misses the box of the segment grown by `tol`, which meet it nowhere.
fn segment_meets(segment: &PCurve, length: f64, other: &PreparedPCurve, tol: f64) -> Option<Vec<CurvePoint>> {
    let x = segment.intersect_prepared(other, 0.0, length, tol).ok()?;
    x.overlaps.is_empty().then_some(x.points)
}

/// How the segment of a [`first_crossing`] meets the curves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Way {
    /// The first meeting farther than [`UV_CROSSING_TOL`] from the start, at this distance along the segment.
    Crossing(f64),
    /// No meeting: the segment leaves the box of the curves without meeting one.
    Free,
    /// Nothing can be told: the segment runs along a curve, or an intersection fails.
    Undecided,
}

/// How the segment from `start` along the unit `direction` over `length` meets the curves `curves` (each with its
/// range), each shifted by the multiples of the periods of `surface` at which its box can reach the segment: at the
/// first meeting farther than [`UV_CROSSING_TOL`] from `start` ([`Way::Crossing`]), not at all ([`Way::Free`]), or
/// undecided where it runs along a curve or an intersection fails. The curves need not form loops nor be aligned, e.g.
/// the boundary of the common region of two faces, made of pieces of the edges of both.
///
/// # Cost
/// An intersection per curve and shift whose box meets the segment; the shifted copies of the curves.
pub(crate) fn first_crossing<'c>(
    surface: &Surface,
    start: Vec2,
    direction: Vec2,
    length: f64,
    curves: impl Iterator<Item = (&'c PCurve, f64, f64)>,
) -> Way {
    let segment = PCurve::Line2(Line2::new(start, direction));
    let reach = Box2::from_points([start, start + direction * length]).expanded(UV_CROSSING_TOL);
    let mut first: Option<f64> = None;
    for (curve, t0, t1) in curves {
        for shift in shifts(|| curve.bounding_box(t0, t1), reach, surface.periods()) {
            let shifted = curve.shifted(shift);
            if !shifted.bounding_box(t0, t1).intersects(&reach) {
                continue;
            }
            let shifted = PreparedPCurve::new(shifted, t0, t1);
            let Some(meetings) = segment_meets(&segment, length, &shifted, UV_CROSSING_TOL) else {
                return Way::Undecided;
            };
            for p in meetings {
                if at_path_start(p.t, UV_CROSSING_TOL) {
                    continue;
                }
                let nearer = first.is_none_or(|f| {
                    compare_exact(
                        p.t,
                        f,
                        "arc lengths along one segment, the first of which wins; a tie is the same distance",
                    ) == Ordering::Less
                });
                if nearer {
                    first = Some(p.t);
                }
            }
        }
    }
    first.map_or(Way::Free, Way::Crossing)
}

/// See [`crate::FaceAlgorithmsFaceRef::lies_beside`]: the rectangle `uv` grown by the parameter length that covers
/// `tol` ([`Surface::grown_range`]); no lane comes near one of its sides ([`for_each_near_lane`], every loop shifted
/// by the periods at which it can reach the side), no loop lies inside it (the start of its first lane, shifted alike),
/// and its lower corner lies outside the face. Where no loop meets the rectangle, every point of it lies on the same
/// side of the boundary, so one corner decides. A face without loops is the whole surface: nothing lies beside it.
///
/// A side along a Lane, a failed intersection or an undecided corner leaves a meeting possible.
/// The optional index belongs to `source` and supplies the prepared curves for repeated queries.
///
/// # Cost
/// The growing of the rectangle; per side and lane and shift whose box meets it the question
/// whether they touch ([`GeometricAlgorithmsPCurve::touches`]); per loop and shift a
/// containment; one classification.
pub(crate) fn lies_beside<'w, S: FaceSource<'w>>(source: S, uv: Box2, tol: f64, index: Option<&LaneIndex>) -> bool {
    if source.loop_count() == 0 {
        return false;
    }
    let rect = source.surface().grown_range(uv, tol);
    if rect.is_empty() {
        return false;
    }
    let corners = [
        rect.min,
        Vec2::new(rect.max.x, rect.min.y),
        rect.max,
        Vec2::new(rect.min.x, rect.max.y),
    ];
    for k in 0..corners.len() {
        let (p, q) = (corners[k], corners[(k + 1) % corners.len()]);
        // A side of no length: the rectangle is a line, whose other sides cover it.
        let Some(direction) = (q - p).normalized() else {
            continue;
        };
        let side = (p, direction, (q - p).length());
        let clear = for_each_near_lane(source, side, index, UV_CROSSING_TOL, |near| {
            let touched = near.path.touches(near.prepared, 0.0, side.2, UV_CROSSING_TOL);
            (!touched).then_some(())
        });
        if clear.is_none() {
            return false;
        }
    }
    let periods = source.surface().periods();
    for r#loop in 0..source.loop_count() {
        if source.lane_count(r#loop) == 0 {
            continue;
        }
        let lane = LanePos { r#loop, index: 0 };
        let start = source.lane_pcurve(lane).eval(source.lane_edge(lane).t0());
        if shifts(|| source.loop_uv_box(r#loop), rect, periods).any(|shift| rect.contains(start + shift)) {
            return false;
        }
    }
    attempt_in(source, rect.min, index) == Some(Containment::Outside)
}

/// The shifts by multiples of the periods (u, v) at which the box `range` can reach the box `reach` of a segment, u
/// by u and in each v by v; none for an empty box, that of a face without lanes. Without a period the coordinate of
/// the shift is 0. Without any period the one shift is 0 and `range` is not asked for: the caller tests the box of
/// every curve it visits at that shift, of which a face without lanes has none.
///
/// # Cost
/// That of `range` where there is a period.
fn shifts(
    range: impl FnOnce() -> Box2,
    reach: Box2,
    (pu, pv): (Option<f64>, Option<f64>),
) -> impl Iterator<Item = Vec2> {
    let axis = |b: Box2, k: usize| Range::new(b.min.component(k), b.max.component(k));
    let (us, vs) = if pu.is_none() && pv.is_none() {
        (0..1, 0..1)
    } else {
        let range = range();
        if range.is_empty() {
            (0..0, 0..0)
        } else {
            (
                periods_meeting(axis(range, 0), axis(reach, 0), pu),
                periods_meeting(axis(range, 1), axis(reach, 1), pv),
            )
        }
    };
    us.flat_map(move |ku| {
        vs.clone()
            .map(move |kv| Vec2::new(ku as f64 * pu.unwrap_or(0.0), kv as f64 * pv.unwrap_or(0.0)))
    })
}

/// See [`crate::FaceAlgorithmsFaceRef::inner_point`]: the first of the [`inner_points`].
pub(crate) fn inner_point<'w, S: FaceSource<'w>>(source: S) -> Vec2 {
    inner_points(source).next().unwrap_or_else(|| {
        inconsistent(
            source,
            "no line of constant parameter through the middle of a lane meets the face inside".to_string(),
        )
    })
}

/// See [`crate::FaceAlgorithmsFaceRef::inner_points`]: on lines of constant v, then of constant u; without loops the
/// middle of the range and the middles of its quarters.
pub(crate) fn inner_points<'w, S: FaceSource<'w>>(source: S) -> impl Iterator<Item = Vec2> {
    let range = source.uv_box();
    let (without_loops, with_loops) = if source.loop_count() == 0 {
        let centre = (range.min + range.max) * 0.5;
        let quarters = [range.min, range.max].into_iter().flat_map(move |u| {
            [range.min, range.max]
                .into_iter()
                .map(move |v| (Vec2::new(u.x, v.y) + centre) * 0.5)
        });
        (Some(std::iter::once(centre).chain(quarters)), None)
    } else {
        let on_lines = inner_points_on_lines(source, range, 1).chain(inner_points_on_lines(source, range, 0));
        (None, Some(on_lines))
    };
    without_loops
        .into_iter()
        .flatten()
        .chain(with_loops.into_iter().flatten())
}

/// The points inside the face on the lines of constant coordinate `level_axis` (0 for u, 1 for v) over `range`, line
/// by line: through the middle of the range, the middles of the lanes, and the middles between those
/// ([`between_levels`]); per line the middles of its pieces inside the face, from the longest on (among pieces of one
/// length the first along the line). Computed as they are asked for: a line is intersected when its first point is
/// asked, a piece classified when it is its turn.
fn inner_points_on_lines<'w, S: FaceSource<'w>>(
    source: S,
    range: Box2,
    level_axis: usize,
) -> impl Iterator<Item = Vec2> {
    let centre = (range.min + range.max) * 0.5;
    let middles: Vec<f64> = source
        .lanes()
        .map(|lane| {
            let edge = source.lane_edge(lane);
            let middle = source.lane_pcurve(lane).eval((edge.t0() + edge.t1()) / 2.0);
            middle.component(level_axis)
        })
        .collect();
    let between = middles.clone();
    let levels = std::iter::once(centre.component(level_axis))
        .chain(middles)
        .chain(std::iter::once_with(move || between_levels(&between, range, level_axis)).flatten());
    // A level taken before (the middles of two lanes at one height) would give its points again.
    let mut taken: Vec<f64> = Vec::new();
    levels.flat_map(move |level| {
        let again = taken.iter().any(|t| {
            equal_exact(
                t,
                &level,
                "levels as computed: the same line only where they are the same number",
            )
        });
        taken.push(level);
        let line = LevelLine::new(range, level_axis, level);
        // A line taken before gave its points already.
        let mut pieces = if again { Vec::new() } else { line.pieces(source, None) };
        // The longest first; the sort is stable, so that among pieces of one length the first along the line stays
        // first.
        pieces.sort_by(|a, b| {
            compare_exact(
                b.1 - b.0,
                a.1 - a.0,
                "lengths of pieces, the longest of which comes first; a tie keeps their order along the line",
            )
        });
        pieces
            .into_iter()
            .map(move |(from, to)| line.at((from + to) / 2.0))
            .filter(move |&point| classify(source, point) == Containment::Inside)
    })
}

/// See [`crate::FaceAlgorithmsFaceRef::spread_points`].
pub(crate) fn spread_points<'w, S: FaceSource<'w>>(source: S, lines: usize) -> impl Iterator<Item = Vec2> {
    assert!(lines > 0, "points spread over a face lie on at least one line");
    let index = LaneIndex::of(source);
    let range = index.face_range();
    part_middles(range.min.y, range.max.y, lines).flat_map(move |v| {
        let line = LevelLine::new(range, 1, v);
        line.pieces(source, Some(&index))
            .into_iter()
            .flat_map(|(from, to)| {
                let share = (to - from) / line.length * lines as f64;
                part_middles(from, to, (share.round() as usize).max(1))
            })
            .map(|t| line.at(t))
            .filter(|&point| classify_in(source, point, Some(&index)) == Containment::Inside)
            .collect::<Vec<Vec2>>()
    })
}

/// A line of one constant coordinate across a range of (u, v), by its arc length from the lower end of the range on.
#[derive(Clone, Copy)]
struct LevelLine {
    start: Vec2,
    direction: Vec2,
    length: f64,
}

impl LevelLine {
    /// The line on which the coordinate `level_axis` (0 for u, 1 for v) is `level`, across `range`.
    fn new(range: Box2, level_axis: usize, level: f64) -> LevelLine {
        let along = 1 - level_axis;
        LevelLine {
            start: range.min.with_component(level_axis, level),
            direction: Vec2::ZERO.with_component(along, 1.0),
            length: range.max.component(along) - range.min.component(along),
        }
    }

    /// The point at the arc length `t`.
    fn at(&self, t: f64) -> Vec2 {
        self.start + self.direction * t
    }

    /// The pieces of the line between its ends and its cuts with the lanes of the face, inside it and outside, in their
    /// order, but for those not longer than [`UV_CROSSING_TOL`], which have no middle clear of their ends. None where
    /// the line runs along a lane: there it has no pieces to tell apart. With an `index` of the lanes only those near
    /// the line are asked, by their prepared curves.
    ///
    /// # Cost
    /// The intersections of the line with the lanes.
    fn pieces<'w, S: FaceSource<'w>>(&self, source: S, index: Option<&LaneIndex>) -> Vec<(f64, f64)> {
        let mut cuts: Vec<f64> = vec![0.0, self.length];
        let hits = for_each_hit(
            source,
            self.start,
            self.direction,
            self.length,
            index,
            UV_CROSSING_TOL,
            |hit| {
                cuts.push(hit.t);
                Some(())
            },
        );
        if hits.is_none() {
            return Vec::new();
        }
        cuts.sort_by(|a, b| {
            compare_exact(
                *a,
                *b,
                "arc lengths along one line, sorted exactly: a tolerance would not be transitive",
            )
        });
        cuts.windows(2)
            // The cuts are sorted, so no piece is negative.
            .filter(|w| match classify_value(w[1] - w[0], UV_CROSSING_TOL) {
                Comparison::Less | Comparison::Within => false,
                Comparison::Greater => true,
            })
            .map(|w| (w[0], w[1]))
            .collect()
    }
}

/// The levels of coordinate `axis` that [`inner_point`] tries after the middle of the range and the middles of the
/// lanes: the middles between consecutive ones of those middles and the ends of the range, ascending, where they lie
/// farther apart than [`UV_CROSSING_TOL`]. Between two consecutive levels no lane of constant v lies (each one's
/// middle is a level), so a line there runs along no lane, and the middles cover the range of the face.
///
/// # Cost
/// O(n log n) for n lanes, one allocation for the sorted levels and one for the result; computed only when the levels
/// before fail.
fn between_levels(middles: &[f64], range: Box2, axis: usize) -> Vec<f64> {
    let ends = [range.min.component(axis), range.max.component(axis)];
    let mut levels: Vec<f64> = middles.iter().copied().chain(ends).collect();
    levels.sort_by(|a, b| {
        compare_exact(
            *a,
            *b,
            "levels of a coordinate, sorted exactly: a tolerance would not be transitive",
        )
    });
    levels
        .windows(2)
        .filter(|w| match compare_with_tolerance(w[1], w[0], UV_CROSSING_TOL) {
            Comparison::Greater => true,
            // Consecutive levels within the tolerance are one level, and leave no middle between them; the levels
            // are sorted, so none lies below the one before.
            Comparison::Within | Comparison::Less => false,
        })
        .map(|w| (w[0] + w[1]) / 2.0)
        .collect()
}

/// Raises [`BugKind::Inconsistent`] for the face of `source`.
#[cold]
fn inconsistent<'w, S: FaceSource<'w>>(source: S, detail: String) -> ! {
    Bug::raise(
        BugKind::Inconsistent,
        Module::FaceAlgorithms,
        source.name().cloned().into_iter().collect(),
        detail,
    )
}
