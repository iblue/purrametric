//! A branch of the intersection of two surfaces straight through the points where it crosses another branch.
//!
//! Where both surfaces have one normal and their difference across it is an indefinite form of second order, two
//! branches cross, and the intersection ends all four halves there, at a point `Junction`. The direction of a branch,
//! n_a × n_b, vanishes at that point and turns round beyond it, so neither it nor its derivatives are determined there
//! by the surfaces as elsewhere; but each branch runs straight on, a smooth curve: the two halves along opposite half
//! directions of the crossing are one branch. Where a line runs through the point across which the second derivatives
//! of a surface jump, the halves leave along the directions of the sides they run on, and the half way round is the
//! opposite one ([`crossing_directions`]).
//!
//! **The joined curve.** Within the zone s₀ of the crossing ([`crossing_directions`]) the surfaces lie within the
//! tolerance of each other across the branch further than the crossing is away, and the points of a half are not exact
//! there. The joined curve is both halves as they are up to the borders of their zones and a quintic piece from each
//! border into the crossing ([`pm_geometry::Nurbs::bridged`]). Each half has a direction there, its half direction, and
//! a curvature ([`curvature_in_crossing`]). Where the surfaces are smooth these are the same for both, and the pieces
//! take them. Across a line where the second derivatives of a surface jump the branch has a corner, and the curvatures
//! differ: the pieces take the mean of both halves, and the turn from the direction of the one to that of the other is
//! spread evenly over their length. So the joined curve is C2 and runs through the crossing, and it leaves the halves
//! only in the zone, by at most a tenth of the angle of the corner times the length of a piece, which is less than the
//! surfaces leave open there. Halves in closed form that lie on one curve are that curve over both ranges.
//!
//! **The end of a half.** A half alone ends in the crossing in the same way ([`into_crossing`]). Two surfaces that
//! touch do so within the noise of their data: they miss each other there by a gap g, and what they cut out beside the
//! crossing is a hyperbola about the half directions. At the distance s from the crossing it lies g / (q · s) off the
//! branch of surfaces that touch, q = √|det Q| the rate at which they part across a half direction, and its curvature
//! differs by 2 · g / (q · s³): a gap far below the linear resolution bends the last points of a half without a bound.
//! So those points say nothing about the branch, nor do those in the zone of the crossing, in which the surfaces lie
//! within the tolerance across it. Tracing gives no points of the surfaces there but the foot of its guide, and does so
//! from the last node of the guide outside the zone on, a whole step of the march away: beside a shallow crossing the
//! guide runs off the branch on that step by far more than the tolerance, along surfaces that hardly part. The half is
//! its data up to the last break outside all three, at which the gap no longer bends it ([`bent_reach`]), and one
//! quintic piece from there into the crossing, along the half direction.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{
    C1_JOINT_ORDER, Curve, CurveEval, Join, Nurbs, NurbsCurve, NurbsCurve2, NurbsError, PCurve, PCurveEval, Surface,
    SurfaceEval, unroll,
};
use pm_numerics::{
    CORRECTOR_TARGET, Comparison, InnerProductSpace, LINEAR_RESOLUTION, Placement, Range, Vec2, Vec3, cbrt, classify,
    compare_exact, compare_parameters, compare_with_tolerance, larger_tolerance, largest_exact, same_parameter,
    smaller_exact, sqrt,
};

use crate::check::deviations_on_surfaces;
use crate::curve_distance::project;
use crate::march::{GuidePoint, MARCH_MIN_STEP, MARCH_TARGET_ANGLE, SurfacePair};
use crate::result::{BranchEnds, IntersectionBranch, IntersectionError, IntersectionPoint, SurfaceIntersection};
use crate::surface_surface::Raw;
use crate::surface_traced::{crossing_directions, in_touch_zone, second_order, sides_about};

/// `branch` of `intersection` run straight on through the first `through` points of the intersection, those of the
/// hints ([`crate::Hints::through`]): where it ends at one of them it is continued by the half opposite to it, until it
/// ends at none. Empty where it runs through a point of these neither so nor between its ends.
///
/// # Preconditions
/// `branch` is a branch of `intersection`, the intersection of `surfaces` with `through` points of the hints, which the
/// tolerance `tol` decided.
///
/// # Errors
/// [`IntersectionError::NotConverged`] where the joined curve cannot be proven regular.
///
/// # Cost
/// Per point the second order of both surfaces, a point of every branch that ends there, and the curve and its curves in
/// the parameter planes anew.
pub(crate) fn continued_through(
    surfaces: [&Surface; 2],
    intersection: &SurfaceIntersection,
    branch: IntersectionBranch,
    through: usize,
    tol: f64,
) -> Result<Option<IntersectionBranch>, IntersectionError> {
    let mut branch = branch;
    let mut open: Vec<usize> = (0..through).collect();
    while let Some(k) = open.iter().position(|&j| end_at(&branch, j).is_some()) {
        let junction = open.swap_remove(k);
        let point = &intersection.points[junction];
        let next = opposite(surfaces, intersection, &branch, junction, tol);
        let Some(next) = next else {
            return Ok(None);
        };
        let Some(joined) = joined(surfaces, &branch, next, junction, point, tol)? else {
            return Ok(None);
        };
        branch = joined;
    }
    // A point the branch does not end at lies on it between its ends: a closed form does not end there.
    let runs_through = open.iter().all(|&j| {
        let (_, distance) = project(&branch.curve, intersection.points[j].position, branch.t0, branch.t1);
        classify(distance, tol + branch.tolerance()) == Comparison::Within
    });
    Ok(runs_through.then_some(branch))
}

/// The end of `branch` at the point `point` of the intersection: 0 its start, 1 its end; the end where both lie there.
fn end_at(branch: &IntersectionBranch, point: usize) -> Option<usize> {
    match branch.ends {
        BranchEnds::Open(_, end) if end == point => Some(1),
        BranchEnds::Open(start, _) if start == point => Some(0),
        BranchEnds::Open(..) | BranchEnds::Closed => None,
    }
}

/// The parameter of `branch` at its end `end`.
fn parameter_at(branch: &IntersectionBranch, end: usize) -> f64 {
    if end == 0 { branch.t0 } else { branch.t1 }
}

/// The unit direction in which `branch` leaves its end `end`, the point `p` of a crossing: towards its point at the
/// length `length` along it, at most its middle.
fn leaving(branch: &IntersectionBranch, end: usize, p: Vec3, length: f64) -> Option<Vec3> {
    let t = parameter_at(branch, end);
    let speed = branch.curve.derivatives(t, 1).at(1).length();
    let half = (branch.t1 - branch.t0) / 2.0;
    // A speed of 0 leaves the middle.
    let step = match compare_exact(
        length,
        half * speed,
        "a length against half a branch, the smaller is taken",
    ) {
        Ordering::Less => length / speed,
        Ordering::Equal | Ordering::Greater => half,
    };
    let inner = if end == 0 { t + step } else { t - step };
    (branch.curve.eval(inner) - p).normalized()
}

/// The branch that continues another through a crossing, its end there and the half directions of both with their zones.
type Continued<'i> = (&'i IntersectionBranch, usize, [(Vec3, f64); 2]);

/// The branch that continues `branch` through the crossing at the point `junction` of `intersection`, with the end it
/// has there and the half directions of `branch` and of it, each with its zone: the one that leaves along the half direction opposite to the one
/// `branch` leaves along. Empty where the surfaces do not cross there or no branch leaves that way.
fn opposite<'i>(
    surfaces: [&Surface; 2],
    intersection: &'i SurfaceIntersection,
    branch: &IntersectionBranch,
    junction: usize,
    tol: f64,
) -> Option<Continued<'i>> {
    let point = &intersection.points[junction];
    let p = GuidePoint {
        position: point.position,
        uv_a: point.uv_a,
        uv_b: point.uv_b,
    };
    let halves = crossing_directions(surfaces, &p, tol);
    let nearest = |d: Vec3| {
        (0..halves.len()).min_by(|&x, &y| {
            compare_exact(
                halves[x].0.angle(d),
                halves[y].0.angle(d),
                "angles to the half directions, the nearest of which a branch leaves along; on a tie the first",
            )
        })
    };
    // Beyond every zone of the crossing the points of a half are exact; its direction is read there.
    let reach = halves
        .iter()
        .fold(0.0, |most, &(_, length)| larger_tolerance(most, length));
    let leaves = |b: &IntersectionBranch, end: usize| nearest(leaving(b, end, p.position, reach)?);
    let from = leaves(branch, end_at(branch, junction)?)?;
    intersection.branches.iter().find_map(|other| {
        let end = end_at(other, junction)?;
        // The difference of the surfaces changes its sign from one half direction to the next: their number is even,
        // and the one half way round is the straight way on, between the same signs on either side.
        let across = (from + halves.len() / 2) % halves.len();
        (halves.len().is_multiple_of(2) && leaves(other, end)? == across).then_some((
            other,
            end,
            [halves[from], halves[across]],
        ))
    })
}

/// `branch` continued beyond its end at the point `point` (`junction` its index) by `next`, see the module; `arriving`
/// and `onward` are the half directions `branch` and `next` leave the crossing along, each with its zone. Empty where
/// the halves are neither data of a traced branch nor on one curve, where a surface is singular in the crossing, or
/// where the joined curve leaves the surfaces by more than the tolerance.
///
/// # Errors
/// [`IntersectionError::NotConverged`] where the joined curve cannot be proven regular.
fn joined(
    surfaces: [&Surface; 2],
    branch: &IntersectionBranch,
    (next, next_end, [(arriving, zone), (onward, next_zone)]): Continued<'_>,
    junction: usize,
    point: &IntersectionPoint,
    tol: f64,
) -> Result<Option<IntersectionBranch>, IntersectionError> {
    let Some(end) = end_at(branch, junction) else {
        return Ok(None);
    };
    let BranchEnds::Open(next_start, next_stop) = next.ends else {
        return Ok(None);
    };
    let far = if next_end == 0 { next_stop } else { next_start };
    let BranchEnds::Open(start, stop) = branch.ends else {
        return Ok(None);
    };
    let ends = if end == 1 {
        BranchEnds::Open(start, far)
    } else {
        BranchEnds::Open(far, stop)
    };
    let deviation = larger_tolerance(branch.deviation, next.deviation);
    let lies = |off: f64| match compare_with_tolerance(off, tol, deviation) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    if branch.curve == next.curve {
        // One curve over both ranges, which meet at the crossing up to the period of the curve: the curves of this half
        // in the parameter planes go on over the other.
        let (own, other) = (parameter_at(branch, end), parameter_at(next, next_end));
        let other = branch.curve.period().map_or(other, |p| unroll(other, own, p));
        if end == next_end || !same_parameter(own, other) {
            return Ok(None);
        }
        let length = next.t1 - next.t0;
        let (t0, t1, beyond) = if end == 1 {
            (branch.t0, branch.t1 + length, (branch.t1, branch.t1 + length))
        } else {
            (branch.t0 - length, branch.t1, (branch.t0 - length, branch.t0))
        };
        let off = off_surfaces(surfaces, &branch.curve, [&branch.pcurve_a, &branch.pcurve_b], beyond);
        return Ok(lies(off).then(|| IntersectionBranch {
            t0,
            t1,
            ends,
            deviation: larger_tolerance(deviation, off),
            ..branch.clone()
        }));
    }
    let (Some(first), Some(second)) = (Data::of(branch), Data::of(next)) else {
        return Ok(None);
    };
    let failed = |_: NurbsError| IntersectionError::NotConverged(point.position);
    // Each half runs into the crossing, with a break at the border of its zone.
    let into = |data: Data, end: usize, zone: f64| {
        let data = if end == 1 { data } else { data.reversed() };
        data.broken_before_end(zone).map_err(failed)
    };
    let (first, until) = into(first, end, zone)?;
    let (second, from) = into(second, next_end, next_zone)?;
    // The second runs on from there again.
    let near = first.uv_at(until);
    let (second, from) = (second.reversed().laid(surfaces, -from, near), -from);
    let widths = [
        first.curve.eval(until).dist(point.position),
        point.position.dist(second.curve.eval(from)),
    ];
    let at = GuidePoint {
        position: point.position,
        uv_a: point.uv_a,
        uv_b: point.uv_b,
    };
    let bend = |half: Vec3| curvature_in_crossing(surfaces, &at, half);
    let (Some(before), Some(after)) = (bend(arriving), bend(onward)) else {
        return Ok(None);
    };
    // The mean of both halves, and the turn from the direction of the one to that of the other over the two pieces.
    let along = (onward - arriving) * 0.5;
    let bend = (before + after) * 0.5 + (onward + arriving) * (1.0 / (widths[0] + widths[1]));
    let Some(between) = nodes_at(surfaces, &at, near, (along, bend), widths) else {
        return Ok(None);
    };
    let behind = widths[0] + widths[1] - between.iter().map(|(length, _)| length).sum::<f64>();
    let whole = first.bridged(until, &between, behind, &second, from).map_err(failed)?;
    let whole = if end == 1 { whole } else { whole.reversed() };
    let (t0, t1) = whole.curve.knots().range();
    let across = until + widths[0] + widths[1];
    let across = if end == 1 { (until, across) } else { (-across, -until) };
    let curve = Curve::Nurbs(Arc::new(whole.curve));
    let [pcurve_a, pcurve_b] = whole.pcurves.map(|c| PCurve::Nurbs2(Arc::new(c)));
    let off = off_surfaces(surfaces, &curve, [&pcurve_a, &pcurve_b], across);
    Ok(lies(off).then(|| IntersectionBranch {
        curve,
        pcurve_a,
        pcurve_b,
        t0,
        t1,
        ends,
        contact: branch.contact,
        deviation: larger_tolerance(deviation, off),
    }))
}

/// The traced branch `raw` of the surfaces `a` and `b` with a node of the branch at each parameter of `stops`: there
/// the data take the point of both surfaces in the plane across them ([`SurfacePair::correct`]) with the direction, the
/// curvature and the rates on both surfaces that the surfaces give ([`SurfacePair::node`]), on two quintic pieces from
/// the break before that parameter to the break after it ([`pm_geometry::Nurbs::bridged`]); the parameter of the data
/// keeps its speed and its acceleration along the branch there. Everywhere else the data stay as they are.
///
/// The data of a traced branch reach its points, tangents and curvatures at their nodes; between two nodes they lie
/// within the accuracy of the pieces, and their direction is that of a quintic, off by that accuracy over the length
/// of a piece. A point at which the branch is split is an end of two edges, whose directions there others read (an
/// edge that continues another, a cross section of a round across it), so it is made a node.
///
/// Empty where the branch is closed or is not the data of a traced branch (a closed form, exact as it is), and where
/// no stop is given. A stop without a break of the data on both sides of it at least the shortest step of the march
/// away ([`MARCH_MIN_STEP`], the shortest piece of such data), or at which the corrector finds no point or the
/// surfaces do not cut across, gets no node; a break nearer to a stop than that gives way to its node. Nor does a stop
/// in a zone of touch ([`in_touch_zone`] at the tolerance `tol`, over the diagonal `extent` of the space of the
/// search): there the surfaces determine neither the direction nor the curvature of the branch, the node would take the
/// error of their normals for them, and the data run through the stop as the nodes beside it give them. The corner in
/// which the contact curves of two blends cross on a common support is such a stop: their cut ends there.
///
/// # Preconditions
/// Every stop lies in the range of the data of `raw`, whose curves in the parameter planes lie on `a` and `b`.
///
/// # Cost
/// Per stop one corrector, the second order of both surfaces twice and the three curves of the data anew.
pub(crate) fn with_nodes_at([a, b]: [&Surface; 2], raw: &Raw, stops: &[f64], (tol, extent): (f64, f64)) -> Option<Raw> {
    if raw.closed || stops.is_empty() {
        return None;
    }
    let mut data = Data::of_curves(&raw.curve, [&raw.pcurve_a, &raw.pcurve_b])?;
    let pair = SurfacePair::new(a.clone(), b.clone(), None);
    for &t in stops {
        let [Some(until), Some(from)] = data.breaks_about(t) else {
            continue;
        };
        let [at, velocity, acceleration, ..] = data.curve.derivatives_at(t, 2);
        let (Some(along), [uv_a, uv_b]) = (velocity.normalized(), data.uv_at(t)) else {
            continue;
        };
        // The point of both surfaces, in the turns of the periodic parameters in which the data lie there.
        let in_turn = |surface: &Surface, uv: Vec2, near: Vec2| {
            let (period_u, period_v) = surface.periods();
            Vec2::new(
                period_u.map_or(uv.x, |p| unroll(uv.x, near.x, p)),
                period_v.map_or(uv.y, |p| unroll(uv.y, near.y, p)),
            )
        };
        let Some(node) = pair.correct(at, along, uv_a, uv_b).ok().and_then(|exact| {
            let exact = GuidePoint {
                uv_a: in_turn(a, exact.uv_a, uv_a),
                uv_b: in_turn(b, exact.uv_b, uv_b),
                ..exact
            };
            pair.node(exact, t)
                .filter(|node| !in_touch_zone([a, b], &exact, node.direction(), tol, extent))
        }) else {
            continue;
        };
        // The node runs with n_a × n_b; the data run with it or against it.
        let with_data = compare_exact(
            node.tangent.dot(along),
            0.0,
            "the cosine between the direction of the branch from the surfaces and that of its data, near 1 or -1",
        ) == Ordering::Greater;
        let sign = if with_data { 1.0 } else { -1.0 };
        // The parameter of the data runs along the branch at this speed, with this acceleration.
        let (speed, bend) = (velocity.length(), acceleration.dot(along));
        let (first, second) = (sign * speed, speed * speed);
        let node = (
            [
                node.position,
                node.tangent * first,
                node.curvature * second + node.tangent * (sign * bend),
            ],
            [
                [
                    node.uv_a,
                    node.rate_a * first,
                    node.accel_a * second + node.rate_a * (sign * bend),
                ],
                [
                    node.uv_b,
                    node.rate_b * first,
                    node.accel_b * second + node.rate_b * (sign * bend),
                ],
            ],
        );
        let Ok(bridged) = data.bridged(until, &[(t - until, node)], from - t, &data, from) else {
            continue;
        };
        data = bridged;
    }
    let [on_a, on_b] = data.pcurves;
    Some(Raw {
        curve: Curve::Nurbs(Arc::new(data.curve)),
        pcurve_a: PCurve::Nurbs2(Arc::new(on_a)),
        pcurve_b: PCurve::Nurbs2(Arc::new(on_b)),
        ..raw.clone()
    })
}

/// A node of a joined curve: how far it lies behind the one before it, and the jet of the branch there.
type Node = (f64, Jet);

/// The point and the first two derivatives of the curve of a branch at one parameter, and those of its curves in the
/// parameter planes.
type Jet = (Join<Vec3>, [Join<Vec2>; 2]);

/// The nodes of a branch that runs through the crossing `p` with the first derivative `along` and the second `bend`,
/// `widths` behind the node before and before the node behind: the point with these, and the same of the curves in the
/// parameter planes, the parts in the tangent plane of each surface, their parameters next to `near`. Where a line of a
/// surface runs through the point across which its derivatives jump ([`sides_about`]), two nodes, the linear
/// resolution before the point and as far behind it, each with the rate of the parameters on its side: between them the
/// curve in the parameter plane turns. Empty where a surface is singular.
///
/// # Cost
/// The second derivatives of both surfaces per node.
fn nodes_at(
    surfaces: [&Surface; 2],
    p: &GuidePoint,
    near: [Vec2; 2],
    (along, bend): (Vec3, Vec3),
    widths: [f64; 2],
) -> Option<Vec<Node>> {
    let uvs = [p.uv_a, p.uv_b];
    let node = |by: f64| node_beside(surfaces, p, near, (along, bend), by, along * by);
    let turns = (0..2).any(|k| sides_about(surfaces[k], uvs[k]).len() > 1);
    let room = smaller_exact(
        widths[0],
        widths[1],
        "lengths of two pieces, the shorter of which must hold a node",
    );
    let apart = compare_with_tolerance(room, LINEAR_RESOLUTION, LINEAR_RESOLUTION) == Comparison::Greater;
    if !(turns && apart) {
        return Some(vec![(widths[0], node(0.0)?)]);
    }
    let step = LINEAR_RESOLUTION;
    Some(vec![(widths[0] - step, node(-step)?), (2.0 * step, node(step)?)])
}

/// The jet of a branch `by` along it from the crossing `p`, which it runs through with the first derivative `along` and
/// the second `bend`: the point and both, and the same of the curves in the parameter planes, the parts in the tangent
/// plane of each surface, their parameters next to `near`. The derivatives of a surface are those of the side to which
/// `side` leads from `p`, where a line runs through it across which they jump ([`on_side`]). Empty where a surface is
/// singular.
///
/// # Cost
/// The second derivatives of both surfaces.
fn node_beside(
    surfaces: [&Surface; 2],
    p: &GuidePoint,
    near: [Vec2; 2],
    (along, bend): (Vec3, Vec3),
    by: f64,
    side: Vec3,
) -> Option<Jet> {
    let uvs = [p.uv_a, p.uv_b];
    let on = |k: usize| {
        let at = on_side(surfaces[k], uvs[k], side);
        let d = surfaces[k].derivatives(at.x, at.y, 2);
        let rate = d.parameters_of(along)?;
        let uv = surfaces[k].unrolled(uvs[k], near[k]);
        Some([uv + rate * by, rate, d.acceleration_of(rate, bend)?])
    };
    Some(([p.position + along * by, along, bend], [on(0)?, on(1)?]))
}

/// The place of `surface` at the parameters `uv`, the foot of a crossing, whose derivatives are those of the side to
/// which the direction `way` leads from there ([`Surface::side_towards`]), where a line runs through it across which
/// the second derivatives jump. It does where it passes within the linear resolution
/// ([`Surface::on_joints_within`]), by the same rule as in [`sides_about`].
fn on_side(surface: &Surface, uv: Vec2, way: Vec3) -> Vec2 {
    let on = surface.on_joints_within(uv, C1_JOINT_ORDER, LINEAR_RESOLUTION);
    surface.side_towards(on, way, 0.0, C1_JOINT_ORDER)
}

/// The curvature vector in the crossing `p` of the branch that leaves it along the half direction `half`, a unit
/// vector.
///
/// Along the common normal n the branch bends as both surfaces do along `half`. Across, along m = n × `half`, its
/// curvature λ is the one with which the third derivatives of a curve on either surface with this tangent and second
/// derivative agree along n ([`pm_geometry::SurfaceDerivatives::normal_term`]): the surfaces part there to the third
/// order only by a term linear in λ, with the factor 3 · Q(`half`, m), see [`crossing_directions`].
///
/// Empty where a surface is singular or the surfaces do not part across `half` (Q(`half`, m) = 0).
///
/// # Cost
/// The third derivatives of both surfaces.
fn curvature_in_crossing(surfaces: [&Surface; 2], p: &GuidePoint, half: Vec3) -> Option<Vec3> {
    let of = |surface: &Surface, uv: Vec2| {
        let at = on_side(surface, uv, half);
        Some(surface.derivatives(at.x, at.y, 3))
    };
    let (a, b) = (of(surfaces[0], p.uv_a)?, of(surfaces[1], p.uv_b)?);
    let normal = a.normal()?;
    let across = normal.cross(half);
    let along_normal = normal * ((a.normal_term(normal, &[half])? + b.normal_term(normal, &[half])?) / 2.0);
    let apart = |bend: f64| {
        let second = along_normal + across * bend;
        Some(a.normal_term(normal, &[half, second])? - b.normal_term(normal, &[half, second])?)
    };
    let (straight, bent) = (apart(0.0)?, apart(1.0)?);
    let rate = bent - straight;
    if compare_exact(rate, 0.0, "a rate that divides, whose zero alone leaves no curvature") == Ordering::Equal {
        return None;
    }
    Some(along_normal + across * (-straight / rate))
}

/// How much of the curvature of the surfaces the gap between them at a crossing may add to a branch at a point that
/// still counts ([`bent_reach`]): a thousandth. The curvature a branch has there is then known to about that share,
/// more exactly than anything read from it asks (the distance to which a curve can be offset, the steps along it). The
/// reach grows only with the cube root of its inverse. A choice.
const GAP_BEND: f64 = 1e-3;

/// How far from the crossing at `p` the gap g between the surfaces there bends the branches (see the module): up to the
/// distance s at which it adds the share [`GAP_BEND`] of κ, the largest curvature of the surfaces, to their curvature,
/// s³ = 2 · g / (q · κ · [`GAP_BEND`]); at most as far as a branch of the curvature κ turns by a step of the march
/// ([`MARCH_TARGET_ANGLE`]), so that one piece still follows it. The gap is that between the points of the surfaces at
/// their parameters of `p`. Empty where a surface has no curvature there, or where they do not part (q = 0).
///
/// # Cost
/// The second derivatives of both surfaces.
fn bent_reach(surfaces: [&Surface; 2], p: &GuidePoint) -> Option<f64> {
    let (_, [q11, q12, q22]) = second_order(surfaces, p)?;
    let rate = sqrt((q11 * q22 - q12 * q12).abs());
    let [a, b] = [(surfaces[0], p.uv_a), (surfaces[1], p.uv_b)].map(|(s, uv)| s.derivatives(uv.x, uv.y, 2));
    let curvatures = [a.fundamental_forms()?.principal(), b.fundamental_forms()?.principal()];
    let bend = largest_exact(
        curvatures.map(|k| k.largest_magnitude()),
        0.0,
        "magnitudes of curvatures, the largest of which counts; a tie changes nothing",
    );
    let parts = rate * bend;
    if compare_exact(parts, 0.0, "a product of magnitudes, whose zero alone gives no reach") != Ordering::Greater {
        return None;
    }
    let gap = a.at(0, 0).dist(b.at(0, 0));
    Some(smaller_exact(
        cbrt(2.0 * gap / (parts * GAP_BEND)),
        MARCH_TARGET_ANGLE / bend,
        "the reach of the gap against that of one piece, the smaller of which counts; a tie changes nothing",
    ))
}

/// The branch `raw` of the surfaces with its end `end` (0 its start, 1 its end), which lies at the crossing `p` of
/// branches, run into `p` along the half direction it leaves it along: its data up to the last break outside the zone
/// of the crossing ([`crossing_directions`]), the reach of the gap between the surfaces there ([`bent_reach`]) and the
/// stretch over which tracing only followed its guide ([`crate::march::TracedBranch::zone_ranges`]), then one quintic
/// piece into `p`, see the module. In `p` it has the direction and the curvature of the branch of surfaces that touch
/// there ([`curvature_in_crossing`]). The range and the deviation of the branch stay as they are.
///
/// Empty, the branch to be kept as it is, where its end does not lie at `p` within the tolerance `tol` or the surfaces
/// do not cross there, where the branch is not the data of a traced one or has no break that far from `p`, and where
/// the piece would lie farther off a surface than both the traced data in its place and the gap in `p`, which no branch
/// through `p` avoids: one piece does not follow the surfaces there.
///
/// # Cost
/// The third derivatives of the surfaces, the data of the branch built anew and the piece compared with both surfaces;
/// the traced data in its place too where the piece lies farther off them than the gap.
pub(crate) fn into_crossing(surfaces: [&Surface; 2], raw: &Raw, end: usize, p: &GuidePoint, tol: f64) -> Option<Raw> {
    if raw.closed || !raw.curve.eval([raw.t0, raw.t1][end]).coincides(p.position, tol) {
        return None;
    }
    let halves = crossing_directions(surfaces, p, tol);
    let reach = largest_exact(
        halves.iter().map(|&(_, length)| length).chain(bent_reach(surfaces, p)),
        0.0,
        "lengths about a crossing, the largest of which counts; a tie changes nothing",
    );
    let data = Data::of_curves(&raw.curve, [&raw.pcurve_a, &raw.pcurve_b])?;
    let guided = raw.traced.as_ref().and_then(|curve| curve.zone_ranges()[end]);
    // Both run into the crossing at the end of their range, the last stretch of it the one that is only guided.
    let (data, range, exact) = if end == 1 {
        (data, Range::new(raw.t0, raw.t1), guided.map(|(lo, _)| lo))
    } else {
        (data.reversed(), Range::new(-raw.t1, -raw.t0), guided.map(|(_, hi)| -hi))
    };
    let until = data.break_beyond(range, exact.unwrap_or(range.hi()), (p.position, reach))?;
    let width = range.hi() - until;
    let chord = data.curve.eval(until) - p.position;
    let back = chord.normalized()?;
    let (half, _) = halves.into_iter().min_by(|x, y| {
        compare_exact(
            x.0.angle(back),
            y.0.angle(back),
            "angles to the half directions, the nearest of which a branch leaves along; on a tie the first",
        )
    })?;
    // The parameter runs on evenly, as fast as the piece needs it to end where the range does.
    let speed = chord.length() / width;
    let along = half * -speed;
    let bend = curvature_in_crossing(surfaces, p, half)? * (speed * speed);
    let node = node_beside(surfaces, p, data.uv_at(until), (along, bend), 0.0, half)?;
    let ended = data.ended_at(until, width, node).ok()?;
    let (ended, piece) = if end == 1 {
        (ended, (until, range.hi()))
    } else {
        (ended.reversed(), (-range.hi(), -until))
    };
    let curve = Curve::Nurbs(Arc::new(ended.curve));
    let [pcurve_a, pcurve_b] = ended.pcurves.map(|c| PCurve::Nurbs2(Arc::new(c)));
    let off = off_surfaces(surfaces, &curve, [&pcurve_a, &pcurve_b], piece);
    let within = |bound: f64| match compare_with_tolerance(off, bound, CORRECTOR_TARGET) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    let gap = || {
        surfaces[0]
            .eval(p.uv_a.x, p.uv_a.y)
            .dist(surfaces[1].eval(p.uv_b.x, p.uv_b.y))
    };
    let traced = || off_surfaces(surfaces, &raw.curve, [&raw.pcurve_a, &raw.pcurve_b], piece);
    (within(gap()) || within(traced())).then(|| Raw {
        curve,
        pcurve_a,
        pcurve_b,
        ..raw.clone()
    })
}

/// How far a branch with these curves lies off the surfaces over the range from t0 to t1 at most, the farther of both
/// ([`crate::check::deviations_on_surfaces`]).
fn off_surfaces(surfaces: [&Surface; 2], curve: &Curve, pcurves: [&PCurve; 2], (t0, t1): (f64, f64)) -> f64 {
    let [a, b] = deviations_on_surfaces(curve, [0, 1].map(|k| (surfaces[k], pcurves[k])), t0, t1);
    larger_tolerance(a, b)
}

/// The data of a traced branch: its curve and its curves in the parameter planes, open C2 quintics on the same breaks.
#[derive(Clone)]
struct Data {
    curve: NurbsCurve,
    pcurves: [NurbsCurve2; 2],
}

impl Data {
    /// The data of `branch` over its range; empty where it is no such data.
    fn of(branch: &IntersectionBranch) -> Option<Data> {
        let data = Data::of_curves(&branch.curve, [&branch.pcurve_a, &branch.pcurve_b])?;
        let (t0, t1) = data.curve.knots().range();
        (same_parameter(t0, branch.t0) && same_parameter(t1, branch.t1)).then_some(data)
    }

    /// The data of these curves over the whole range of their knots; empty where they are no such data.
    fn of_curves(curve: &Curve, pcurves: [&PCurve; 2]) -> Option<Data> {
        let (Curve::Nurbs(c), [PCurve::Nurbs2(a), PCurve::Nurbs2(b)]) = (curve, pcurves) else {
            return None;
        };
        let quintic = !c.knots().is_periodic()
            && c.c2_quintic_layout().is_ok()
            && a.c2_quintic_layout().is_ok()
            && b.c2_quintic_layout().is_ok();
        quintic.then(|| Data {
            curve: c.as_ref().clone(),
            pcurves: [a.as_ref().clone(), b.as_ref().clone()],
        })
    }

    /// The same data run the other way.
    fn reversed(&self) -> Data {
        Data {
            curve: self.curve.reversed(),
            pcurves: [self.pcurves[0].reversed(), self.pcurves[1].reversed()],
        }
    }

    /// The last break before `t` and the first behind it that lie at least the shortest step of the march away
    /// ([`MARCH_MIN_STEP`], the shortest piece of such data); empty on a side without one.
    fn breaks_about(&self, t: f64) -> [Option<f64>; 2] {
        let knots = self.curve.knots();
        let apart = |at: f64, other: f64| {
            compare_exact(
                other - at,
                MARCH_MIN_STEP,
                "the distance of two parameters of the data against the shortest step, a bound of the march",
            ) != Ordering::Less
        };
        let before = knots.intervals().map(|(_, lo, _)| lo).take_while(|&lo| apart(lo, t));
        [
            before.last(),
            knots.intervals().map(|(_, _, hi)| hi).find(|&hi| apart(t, hi)),
        ]
    }

    /// The data with a break at the length `length` before their end, and its parameter: the same curves up to there
    /// and one piece from there to the end. The data as they are, and their start, where no break lies far enough
    /// before that place for a piece ([`Data::breaks_about`]).
    ///
    /// # Errors
    /// As for [`pm_geometry::Nurbs::bridged`].
    fn broken_before_end(&self, length: f64) -> Result<(Data, f64), NurbsError> {
        let (start, end) = self.curve.knots().range();
        let t = end - length / self.curve.derivative(end).length();
        let [Some(until), _] = self.breaks_about(t) else {
            return Ok((self.clone(), start));
        };
        let data = self.bridged(until, &[(t - until, self.jet_at(t))], end - t, self, end)?;
        let last = data.curve.knots().intervals().next_back().map(|(_, lo, _)| lo);
        Ok((data, last.expect("a curve has a piece")))
    }

    /// The last break within `range` before its end, at `last` or before it, whose point lies farther from `p` than
    /// `reach`; empty where none does. A break at the border within the linear resolution lies beyond it.
    fn break_beyond(&self, range: Range, last: f64, (p, reach): (Vec3, f64)) -> Option<f64> {
        let beyond = |t: f64| match compare_with_tolerance(self.curve.eval(t).dist(p), reach, LINEAR_RESOLUTION) {
            Comparison::Less => false,
            Comparison::Within | Comparison::Greater => true,
        };
        let starts = self.curve.knots().intervals().rev().map(|(_, a, _)| a);
        starts.take_while(|&t| range.holds(t) != Placement::Before).find(|&t| {
            compare_parameters(t, range.hi()) == Comparison::Less
                && compare_parameters(t, last) != Comparison::Greater
                && beyond(t)
        })
    }

    /// The data up to the break `until`, then one piece of the length `width` to `node`, see
    /// [`pm_geometry::Nurbs::ended_at`].
    ///
    /// # Errors
    /// As for [`pm_geometry::Nurbs::ended_at`].
    fn ended_at(&self, until: f64, width: f64, (node, on): Jet) -> Result<Data, NurbsError> {
        let curve = self.curve.ended_at(until, width, node)?;
        let lane = |k: usize| {
            self.pcurves[k]
                .ended_at(until, width, on[k])
                .map(|c| c.on_knots(curve.knots()))
        };
        Ok(Data {
            pcurves: [lane(0)?, lane(1)?],
            curve,
        })
    }

    /// The jet of the data at `t`.
    fn jet_at(&self, t: f64) -> Jet {
        fn of<P: InnerProductSpace>(c: &Nurbs<P>, t: f64) -> Join<P> {
            let [point, first, second, ..] = c.derivatives_at(t, 2);
            [point, first, second]
        }
        (of(&self.curve, t), [0, 1].map(|k| of(&self.pcurves[k], t)))
    }

    /// The parameters on both surfaces at `t`.
    fn uv_at(&self, t: f64) -> [Vec2; 2] {
        [0, 1].map(|k| PCurveEval::eval(&self.pcurves[k], t))
    }

    /// The data with its curves in the parameter planes moved by whole periods of the surfaces, so that at `t` each lies
    /// next to the parameters `near`.
    fn laid(self, surfaces: [&Surface; 2], t: f64, near: [Vec2; 2]) -> Data {
        let [a, b] = self.pcurves;
        let on = |k: usize, c: NurbsCurve2| match surfaces[k].unrolled_pcurve(&PCurve::Nurbs2(Arc::new(c)), t, near[k])
        {
            PCurve::Nurbs2(c) => c.as_ref().clone(),
            _ => unreachable!("a NURBS curve moved is one"),
        };
        Data {
            pcurves: [on(0, a), on(1, b)],
            curve: self.curve,
        }
    }

    /// Both joined through the nodes `between` of the curve and of its curves in the parameter planes after `until`, see
    /// [`pm_geometry::Nurbs::bridged`].
    ///
    /// # Errors
    /// As for [`pm_geometry::Nurbs::bridged`].
    fn bridged(&self, until: f64, between: &[Node], width: f64, next: &Data, from: f64) -> Result<Data, NurbsError> {
        let nodes: Vec<(f64, Join<Vec3>)> = between.iter().map(|&(length, (node, _))| (length, node)).collect();
        let curve = self.curve.bridged(until, &nodes, width, &next.curve, from)?;
        let lane = |k: usize| {
            let nodes: Vec<(f64, Join<Vec2>)> = between.iter().map(|&(length, (_, on))| (length, on[k])).collect();
            self.pcurves[k]
                .bridged(until, &nodes, width, &next.pcurves[k], from)
                .map(|c| c.on_knots(curve.knots()))
        };
        Ok(Data {
            pcurves: [lane(0)?, lane(1)?],
            curve,
        })
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_geometry::{Cylinder, LoftBlend, LoftSection, LoftSurface, NurbsSurface, SectionMap};
    use pm_numerics::{Box2, Box3, asin, atan, sqrt};

    use super::*;
    use crate::prelude::*;
    use crate::surface_test_support::{TOL, frame, plane};
    use crate::{BranchGuess, BranchNear, SearchRegion};

    /// How far the surfaces of the tests reach in x and y.
    const REACH: f64 = 2.0;

    /// The graph z = f(x, y) over the square of [`REACH`], at (u, v) = (x, y); exact where f is cubic in each.
    fn graph(f: impl Fn(f64, f64) -> f64) -> Surface {
        let breaks = vec![-REACH, 0.5, REACH];
        let (s, off) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| Ok(Vec3::new(x, y, f(x, y))))
            .expect("a smooth graph");
        assert!(off < 1e-9, "{off}");
        Surface::Nurbs(Arc::new(s))
    }

    /// The rise of the surfaces of the tests that leave a common plane to the third order.
    const RISE: f64 = 0.4;

    /// The tolerance and the diagonal of the space of a search over the whole of [`region`].
    fn looked_at() -> (f64, f64) {
        (TOL, region(-REACH, REACH).space.diagonal())
    }

    /// The search region of a graph and the plane z = 0 for x in [`x0`, `x1`].
    fn region(x0: f64, x1: f64) -> SearchRegion {
        let square = Box2::new(Vec2::new(x0, -REACH), Vec2::new(x1, REACH));
        SearchRegion {
            uv_a: square,
            uv_b: Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0)),
            space: Box3::new(Vec3::new(-REACH, -REACH, -20.0), Vec3::new(REACH, REACH, 20.0)),
        }
    }

    /// The branch of the graph `a` and the plane z = 0 near `at`, along `along`, through `through`.
    fn near(a: &Surface, region: &SearchRegion, at: Vec3, along: Vec3, through: &[Vec3]) -> Option<BranchNear> {
        let b = plane(Vec3::ZERO, Vec3::Z);
        let guess = BranchGuess {
            point: at,
            along,
            uv_a: Vec2::new(at.x, at.y),
            uv_b: b.implicit().expect("a plane").uv_of(at, Vec2::ZERO),
        };
        let found = a.branch_near(&b, region, &guess, through, TOL).expect("a crossing");
        // The roles swapped, the same branch.
        let swapped = b
            .branch_near(a, &region.swapped(), &guess.swapped(), through, TOL)
            .expect("a crossing");
        assert_eq!(found.is_some(), swapped.is_some());
        if let (Some(x), Some(y)) = (&found, &swapped) {
            assert!(x.branch.curve.eval(x.at).dist(y.branch.curve.eval(y.at)) < TOL);
            for end in [0, 1] {
                let p = x.branch.curve.eval(parameter_at(&x.branch, end));
                assert!(
                    [0, 1]
                        .map(|e| y.branch.curve.eval(parameter_at(&y.branch, e)).dist(p) < TOL)
                        .contains(&true)
                );
            }
        }
        found
    }

    /// The branch lies on y = `bend` · x² in z = 0 and runs from x = −[`REACH`] to [`REACH`], its curves on both surfaces
    /// with it and its second derivative continuous at every break.
    fn check_whole(found: &BranchNear, a: &Surface, bend: f64) {
        let branch = &found.branch;
        let xs = [branch.t0, branch.t1].map(|t| branch.curve.eval(t).x);
        assert!(
            (xs[0].abs() - REACH).abs() < TOL && (xs[0] + xs[1]).abs() < TOL,
            "{xs:?}"
        );
        for i in 0..=400 {
            let t = branch.t0 + (branch.t1 - branch.t0) * f64::from(i) / 400.0;
            let p = branch.curve.eval(t);
            let off = Vec2::new(
                (p.y - bend * p.x * p.x) / sqrt(1.0 + 4.0 * bend * bend * p.x * p.x),
                p.z,
            )
            .length();
            assert!(off < 2.0 * TOL, "{off} off at {p:?}");
            let uv = branch.pcurve_a.eval(t);
            assert!(a.eval(uv.x, uv.y).dist(p) < 2.0 * TOL);
        }
        let Curve::Nurbs(c) = &branch.curve else {
            panic!("a traced branch is data");
        };
        assert_eq!(c.c2_quintic_layout(), Ok(()));
        let BranchEnds::Open(start, stop) = branch.ends else {
            panic!("an open branch");
        };
        for (point, t) in [(start, branch.t0), (stop, branch.t1)] {
            assert!(found.points[point].position.dist(branch.curve.eval(t)) < TOL);
        }
    }

    #[test]
    fn a_branch_runs_straight_through_the_point_where_it_crosses_another() {
        // z = x (y − x²/5): the branches x = 0 and y = x²/5 cross at the origin.
        let a = graph(|x, y| x * (y - 0.2 * x * x));
        for x in [-1.1, 1.1] {
            let at = Vec3::new(x, 0.2 * x * x, 0.0);
            let found = near(&a, &region(-REACH, REACH), at, Vec3::X, &[Vec3::ZERO]).expect("a branch");
            check_whole(&found, &a, 0.2);
            assert!((found.branch.curve.eval(found.at).x - x).abs() < TOL);
        }
        // Not told of the crossing, the branch ends there.
        let at = Vec3::new(1.1, 0.2 * 1.1 * 1.1, 0.0);
        if let Some(found) = near(&a, &region(-REACH, REACH), at, Vec3::X, &[]) {
            let branch = &found.branch;
            let ends = [branch.t0, branch.t1].map(|t| branch.curve.eval(t));
            assert!(ends.iter().all(|p| p.x > -TOL), "{ends:?}");
        }
    }

    #[test]
    fn a_branch_runs_straight_through_crossings_on_both_sides_of_where_it_starts() {
        // z = y (x² − 1) / 2: the branch y = 0 crosses x = −1 and x = 1.
        let a = graph(|x, y| 0.5 * y * (x * x - 1.0));
        let through = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(-1.0, 0.0, 0.0)];
        let found = near(&a, &region(-REACH, REACH), Vec3::new(0.1, 0.0, 0.0), Vec3::X, &through).expect("a branch");
        check_whole(&found, &a, 0.0);
    }

    #[test]
    fn a_branch_runs_through_a_crossing_the_surfaces_miss_by_less_than_the_tolerance() {
        // Lifted by a part of the tolerance the branches are the two arms of a narrow hyperbola.
        for lift in [-0.4 * TOL, 0.4 * TOL] {
            let a = graph(|x, y| x * (y - 0.2 * x * x) + lift);
            let at = Vec3::new(1.1, 0.2 * 1.1 * 1.1 - lift / 1.1, 0.0);
            let found = near(&a, &region(-REACH, REACH), at, Vec3::X, &[Vec3::ZERO]).expect("a branch");
            let branch = &found.branch;
            let xs = [branch.t0, branch.t1].map(|t| branch.curve.eval(t).x);
            assert!(
                (xs[0] + xs[1]).abs() < TOL && (xs[0].abs() - REACH).abs() < TOL,
                "{xs:?}"
            );
            for i in 0..=400 {
                let t = branch.t0 + (branch.t1 - branch.t0) * f64::from(i) / 400.0;
                let p = branch.curve.eval(t);
                let uv = branch.pcurve_a.eval(t);
                assert!(a.eval(uv.x, uv.y).dist(p) < TOL + branch.tolerance(), "at {p:?}");
            }
        }
    }

    #[test]
    fn a_branch_that_does_not_run_straight_through_a_point_is_none() {
        let a = graph(|x, y| x * (y - 0.2 * x * x));
        let at = Vec3::new(1.1, 0.2 * 1.1 * 1.1, 0.0);
        // A point of the other branch, at which nothing crosses.
        let beside = Vec3::new(0.0, 1.0, 0.0);
        assert_eq!(near(&a, &region(-REACH, REACH), at, Vec3::X, &[beside]), None);
        // The region ends at the crossing: the half beyond it lies outside.
        assert_eq!(near(&a, &region(0.0, REACH), at, Vec3::X, &[Vec3::ZERO]), None);
    }

    #[test]
    fn a_branch_in_closed_form_is_its_curve_over_the_ranges_on_both_sides_of_the_crossing() {
        // Two cylinders of radius 1 about x and z cross in two ellipses through (0, ±1, 0); the branch near (1, 0, 1).
        let a = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::X), 1.0));
        let b = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 1.0));
        let at = Vec3::new(1.0, 1.0, 1.0) * (1.0 / sqrt(2.0)) + Vec3::Y * (0.5 - 1.0 / sqrt(2.0));
        let on = Vec3::new(at.x, sqrt(1.0 - at.x * at.x), at.x);
        let uv = |s: &Surface| s.uv_of(on, Vec2::ZERO).expect("a cylinder");
        let around = |uv: Vec2| Box2::new(uv - Vec2::new(2.0, 3.0), uv + Vec2::new(2.0, 3.0));
        let top = Vec3::Y;
        let about = [
            a.uv_of(top, uv(&a)).expect("a cylinder"),
            b.uv_of(top, uv(&b)).expect("a cylinder"),
        ];
        let region = SearchRegion {
            uv_a: around(about[0]),
            uv_b: around(about[1]),
            space: Box3::new(Vec3::new(-2.0, -2.0, -2.0), Vec3::new(2.0, 2.0, 2.0)),
        };
        let guess = BranchGuess {
            point: on,
            along: Vec3::new(1.0, -1.0, 1.0).normalized().expect("not zero"),
            uv_a: uv(&a),
            uv_b: uv(&b),
        };
        let found = a
            .branch_near(&b, &region, &guess, &[top], TOL)
            .expect("two ellipses")
            .expect("a branch");
        let branch = &found.branch;
        assert!(matches!(branch.curve, Curve::Ellipse(_)), "{}", branch.curve);
        let xs = [branch.t0, branch.t1].map(|t| branch.curve.eval(t).x);
        assert!(xs[0] * xs[1] < 0.0, "on both sides of the crossing: {xs:?}");
        let (_, off) = project(&branch.curve, top, branch.t0, branch.t1);
        assert!(off < TOL);
    }

    /// The branch of the graph `a` and the plane z = 0 through the origin, as the branch of a search before the hints.
    fn raw_branch(a: &Surface) -> Raw {
        raw_branch_near(a, Vec3::ZERO, Vec3::X)
    }

    /// The branch of the graph `a` and the plane z = 0 near `at` along `along`, as the branch of a search before the
    /// hints.
    fn raw_branch_near(a: &Surface, at: Vec3, along: Vec3) -> Raw {
        let found = near(a, &region(-REACH, REACH), at, along, &[]).expect("a branch");
        Raw {
            curve: found.branch.curve.clone(),
            pcurve_a: found.branch.pcurve_a.clone(),
            pcurve_b: found.branch.pcurve_b.clone(),
            t0: found.branch.t0,
            t1: found.branch.t1,
            closed: false,
            contact: found.branch.contact,
            limits: [None, None],
            ends: [None, None],
            uncertain: [None, None],
            deviation: found.branch.deviation,
            traced: None,
        }
    }

    #[test]
    fn a_stop_of_a_traced_branch_becomes_a_node_of_the_branch() {
        // The graph z = y − 0.3 x² − 0.05 x³ cuts z = 0 in a curve whose curvature changes along it.
        let a = graph(|x, y| y - 0.3 * x * x - 0.05 * x * x * x);
        let b = plane(Vec3::ZERO, Vec3::Z);
        let raw = raw_branch(&a);
        let Curve::Nurbs(data) = &raw.curve else {
            panic!("a traced branch is data");
        };
        // A stop inside a piece of the data, away from its breaks.
        let (_, lo, hi) = data
            .knots()
            .intervals()
            .max_by(|x, y| (x.2 - x.1).total_cmp(&(y.2 - y.1)))
            .expect("the data have pieces");
        let stop = lo + 0.37 * (hi - lo);
        let exact = with_nodes_at([&a, &b], &raw, &[stop], looked_at()).expect("a traced branch takes a node");
        // The node lies on both surfaces and runs along the line in which they cross.
        let p = exact.curve.eval(stop);
        let uv = exact.pcurve_a.eval(stop);
        assert!(p.z.abs() < 1e-12 && a.eval(uv.x, uv.y).dist(p) < 1e-12, "{p:?}");
        let crossing = a
            .normal(uv.x, uv.y)
            .cross(Vec3::Z)
            .normalized()
            .expect("the surfaces cross");
        let along = exact.curve.derivative(stop).normalized().expect("a regular curve");
        assert!(crossing.cross(along).length() < 1e-10, "{crossing:?} against {along:?}");
        // The parameter of the data keeps its speed there.
        let (before, after) = (
            raw.curve.derivative(stop).length(),
            exact.curve.derivative(stop).length(),
        );
        assert!((before - after).abs() < 1e-12, "{before} against {after}");
        // The data stay within their accuracy everywhere, and beyond the breaks around the stop they are the same
        // pieces, within the rounding of building the curve anew.
        for i in 0..=200 {
            let t = raw.t0 + (raw.t1 - raw.t0) * f64::from(i) / 200.0;
            let moved = exact.curve.eval(t).dist(raw.curve.eval(t));
            assert!(moved < TOL, "{moved} at {t}");
            if t < lo - TOL || t > hi + TOL {
                assert!(moved < 1e-12, "{moved} at {t}");
            }
        }
    }

    #[test]
    fn a_branch_without_data_or_stops_takes_no_node() {
        let a = graph(|x, y| y - 0.3 * x * x);
        let b = plane(Vec3::ZERO, Vec3::Z);
        let raw = raw_branch(&a);
        assert!(with_nodes_at([&a, &b], &raw, &[], looked_at()).is_none(), "no stop");
        // A stop nearer to an end of the data than the shortest step has no break beyond it.
        let at_end = with_nodes_at([&a, &b], &raw, &[raw.t0], looked_at()).expect("the data stay");
        assert_eq!(at_end.curve, raw.curve);
        // A closed form is exact as it is.
        let line = Raw::exact(
            Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::X)),
            PCurve::Line2(pm_geometry::Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
            PCurve::Line2(pm_geometry::Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
            (0.0, 1.0),
            false,
            crate::Contact::Transversal,
        );
        assert!(with_nodes_at([&b, &b], &line, &[0.5], looked_at()).is_none());
    }

    #[test]
    fn a_stop_where_the_surfaces_touch_takes_no_node_from_the_error_of_their_normals() {
        // The graph z = c (y³ − x³) meets z = 0 in the line x = y alone and touches it at the origin to the third
        // order. A slope along the line, such as the error of a fit leaves, says there that the branch runs across the
        // line.
        let slope = 1e-8;
        let a = graph(|x, y| RISE * (y * y * y - x * x * x) + slope * (x + y));
        let b = plane(Vec3::ZERO, Vec3::Z);
        let along = Vec3::new(1.0, 1.0, 0.0) * (1.0 / sqrt(2.0));
        let raw = raw_branch_near(&a, Vec3::new(1.0, 1.0, 0.0), along);
        let (stop, off) = project(&raw.curve, Vec3::ZERO, raw.t0, raw.t1);
        assert!(off < TOL, "the branch runs through the touch: {off}");
        let there = GuidePoint {
            position: Vec3::ZERO,
            uv_a: Vec2::ZERO,
            uv_b: b.implicit().expect("a plane").uv_of(Vec3::ZERO, Vec2::ZERO),
        };
        let node = SurfacePair::new(a.clone(), b.clone(), None)
            .node(there, 0.0)
            .expect("the normals differ by more than the angular resolution");
        assert!(
            node.tangent.dot(along).abs() < 0.1,
            "the normals say {:?}",
            node.tangent
        );
        let kept = with_nodes_at([&a, &b], &raw, &[stop], looked_at()).expect("the data stay");
        assert_eq!(kept.curve, raw.curve);
        // A stop of the same branch beyond the zone of the touch becomes a node as any.
        let beside = with_nodes_at([&a, &b], &raw, &[stop + 0.5], looked_at()).expect("the data stay");
        assert_ne!(beside.curve, raw.curve);
    }

    /// The radius of the cylinder about x of the cut near a touch, a round.
    const ROUND: f64 = 1.423;

    /// The cylinder about x of radius [`ROUND`] and the one about z of the radius `corner`, whose axes stand so that
    /// the first reaches `gap` beyond the second at (0, `corner`, 0), where both have the normal y; with the region of
    /// the cut about that point.
    fn cylinders_beside_a_touch(corner: f64, gap: f64) -> ([Surface; 2], SearchRegion, Vec3) {
        let touch = Vec3::new(0.0, corner, 0.0);
        let about = |origin: Vec3, axis: Vec3| {
            pm_geometry::Frame::new(origin, axis, Vec3::Y).expect("the axis is perpendicular to y")
        };
        let round = Surface::Cylinder(Cylinder::new(
            about(Vec3::new(0.0, corner - ROUND + gap, 0.0), Vec3::X),
            ROUND,
        ));
        let wall = Surface::Cylinder(Cylinder::new(about(Vec3::ZERO, Vec3::Z), corner));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-1.2, -REACH), Vec2::new(1.2, REACH)),
            uv_b: Box2::new(Vec2::new(-0.8, -REACH), Vec2::new(0.8, REACH)),
            space: Box3::new(
                touch - Vec3::new(REACH, REACH, REACH),
                touch + Vec3::new(REACH, REACH, REACH),
            ),
        };
        ([round, wall], region, touch)
    }

    #[test]
    fn the_curvature_of_a_branch_in_a_crossing_is_that_of_the_branch_beside_it() {
        // x · (y + 0.3 · x²) vanishes along x = 0 and along y = −0.3 · x², which bends by −0.6.
        let graph = graph(|x, y| x * (y + 0.3 * x * x));
        let flat = plane(Vec3::ZERO, Vec3::Z);
        let origin = GuidePoint {
            position: Vec3::ZERO,
            uv_a: Vec2::ZERO,
            uv_b: Vec2::ZERO,
        };
        for (half, expected) in [
            (Vec3::X, Vec3::new(0.0, -0.6, 0.0)),
            (-Vec3::X, Vec3::new(0.0, -0.6, 0.0)),
            (Vec3::Y, Vec3::ZERO),
            (-Vec3::Y, Vec3::ZERO),
        ] {
            for surfaces in [[&graph, &flat], [&flat, &graph]] {
                let bend = curvature_in_crossing(surfaces, &origin, half).expect("the surfaces part");
                assert!(bend.dist(expected) < 1e-12, "{bend:?} along {half:?}");
            }
        }
        // Two cylinders that touch: along (√R, 0, √r) the branch bends by 1/(R + r) towards both axes.
        let ([round, wall], _, touch) = cylinders_beside_a_touch(3.0, 0.0);
        let at = GuidePoint {
            position: touch,
            uv_a: Vec2::ZERO,
            uv_b: Vec2::ZERO,
        };
        let half = Vec3::new(sqrt(3.0), 0.0, sqrt(ROUND)) * (1.0 / sqrt(3.0 + ROUND));
        let bend = curvature_in_crossing([&round, &wall], &at, half).expect("the surfaces part");
        assert!(bend.dist(Vec3::Y * (-1.0 / (3.0 + ROUND))) < 1e-12, "{bend:?}");
        // Surfaces that lie on each other do not part.
        assert!(curvature_in_crossing([&flat, &flat], &origin, Vec3::X).is_none());
    }

    #[test]
    fn a_half_runs_into_a_crossing_as_if_the_surfaces_touched_whatever_gap_the_noise_leaves() {
        // Two cylinders that touch in one point cross there in two curves. With the angle φ about the round each is
        // x = ±√(2r) · sin(φ/2) · √(R + y), y = R − r + r · cos φ, z = r · sin φ. In the point it has the curvature
        // 1/(R + r) and the direction (√R, 0, √r). A gap of any size below the tolerance changes neither.
        for corner in [3.0, 13.367] {
            for gap in [0.0, 1e-12, 1e-10, -1e-10, 1e-9, -1e-9, 1e-8, -1e-8, 1e-7, -1e-7] {
                let ([a, b], region, touch) = cylinders_beside_a_touch(corner, gap);
                let hints = crate::Hints {
                    through: vec![touch],
                    ..crate::Hints::default()
                };
                let x = a.intersect(&b, &region, &hints, TOL).expect("decided");
                assert!(x.uncertain.is_empty(), "R = {corner}, gap {gap}");
                let halves: Vec<(&IntersectionBranch, usize)> = x
                    .branches
                    .iter()
                    .flat_map(|branch| end_at(branch, 0).map(|end| (branch, end)))
                    .collect();
                assert_eq!(halves.len(), 4, "R = {corner}, gap {gap}");
                let expected = 1.0 / (corner + ROUND);
                let along = Vec3::new(sqrt(corner), 0.0, sqrt(ROUND)) * (1.0 / sqrt(corner + ROUND));
                for (branch, end) in halves {
                    let at = parameter_at(branch, end);
                    let into = if end == 1 { -1.0 } else { 1.0 };
                    let d = branch.curve.derivatives(at, 2);
                    let t = d.at(1).normalized().expect("regular");
                    let direction = Vec3::new(t.x.abs(), t.y, t.z.abs());
                    assert!(
                        direction.dist(along) < 1e-9,
                        "R = {corner}, gap {gap}: {t:?} at the crossing"
                    );
                    // The stretch over which the exact curvature stays within a tenth of that in the point.
                    let stretch = corner.min(3.0) / 10.0;
                    for k in 0..=300 {
                        let t = at + into * stretch * f64::from(k) / 300.0;
                        let d = branch.curve.derivatives(t, 2);
                        let curvature = d.curvature().expect("regular").length();
                        assert!(
                            (curvature / expected - 1.0).abs() < 0.1,
                            "R = {corner}, gap {gap}: curvature {curvature} at {t}, {expected} in the crossing"
                        );
                    }
                    let on = [&branch.pcurve_a, &branch.pcurve_b];
                    let off = off_surfaces([&a, &b], &branch.curve, on, (branch.t0, branch.t1));
                    assert!(off < TOL, "R = {corner}, gap {gap}: {off} off the surfaces");
                }
            }
        }
    }

    #[test]
    fn a_half_leaves_a_shallow_crossing_along_the_branch_over_the_whole_step_of_its_guide() {
        // Rounds of the radius r on the rims of two columns side by side, in the plan at the distance `apart`: tori
        // that touch the top in the contact circles of the radii R − r. Where these cross, in X, both have the normal
        // of the top, and the crease between them starts there; it runs where both circles are equally far, down to the
        // crossing Y of the columns. The nearer r is to the size at which the circles part, the flatter they cross.
        for (radii, apart, r) in [
            ([10.0, 5.0], sqrt(125.0), 1.0),
            ([10.0, 5.0], sqrt(125.0), 1.9),
            ([10.0, 7.0], 14.0, 1.49),
            ([10.0, 10.0], 16.0, 1.999),
            ([40.0, 37.0], 65.0, 5.99),
        ] {
            let crossing = |[a, b]: [f64; 2], z: f64| {
                let x = (apart * apart + a * a - b * b) / (2.0 * apart);
                Vec3::new(x, sqrt(a * a - x * x), z)
            };
            let (x, y) = (crossing(radii.map(|radius| radius - r), r), crossing(radii, 0.0));
            let [a, b] = [0.0, 1.0].map(|k| {
                let axis = frame(Vec3::X * (k * apart), Vec3::Z);
                let radius: f64 = if k > 0.5 { radii[1] } else { radii[0] };
                Surface::Torus(pm_geometry::Torus::new(axis, radius - r, r))
            });
            let half_turn = Box2::new(Vec2::new(-PI, -PI), Vec2::new(PI, PI));
            let about = |surface: &Surface| {
                let ends = [x, y].map(|p| surface.project(p, half_turn).0);
                surface.grown_range(Box2::from_points(ends), x.dist(y))
            };
            let region = SearchRegion {
                uv_a: about(&a),
                uv_b: about(&b),
                space: Box3::from_points([x, y]).expanded(x.dist(y)),
            };
            let hints = crate::Hints {
                through: vec![x, y],
                touching: vec![0],
                ..crate::Hints::default()
            };
            let found = a.intersect_through(&b, &region, &hints, TOL).expect("decided");
            let crease = found
                .branches
                .iter()
                .find(|branch| end_at(branch, 0).is_some() && end_at(branch, 1).is_some())
                .unwrap_or_else(|| panic!("no crease from X to Y at r = {r}"));
            for k in 0..=1000 {
                let p = crease
                    .curve
                    .eval(crease.t0 + (crease.t1 - crease.t0) * f64::from(k) / 1000.0);
                let beyond = [0, 1].map(|n| {
                    let axis = Vec3::new(apart * n as f64, 0.0, p.z);
                    p.dist(axis) - (radii[n] - r)
                });
                let across = beyond[0] - beyond[1];
                assert!(
                    across.abs() < TOL,
                    "{radii:?}, r = {r}: {across} across the crease at {} from X",
                    p.dist(x)
                );
            }
        }
    }

    #[test]
    fn an_end_that_is_no_crossing_or_no_data_stays_as_it_is() {
        // The surfaces cut across along the whole branch: no half direction at its end.
        let a = graph(|x, y| y - 0.3 * x * x);
        let b = plane(Vec3::ZERO, Vec3::Z);
        let raw = raw_branch(&a);
        let position = raw.curve.eval(raw.t1);
        let p = GuidePoint {
            position,
            uv_a: raw.pcurve_a.eval(raw.t1),
            uv_b: raw.pcurve_b.eval(raw.t1),
        };
        assert!(crossing_directions([&a, &b], &p, TOL).is_empty());
        assert!(into_crossing([&a, &b], &raw, 1, &p, TOL).is_none());
        // Closed forms are exact up to their ends, as the lines in which two saddles cross a plane.
        let saddle = graph(|x, y| x * y);
        let origin = GuidePoint {
            position: Vec3::ZERO,
            uv_a: Vec2::ZERO,
            uv_b: Vec2::ZERO,
        };
        assert_eq!(crossing_directions([&saddle, &b], &origin, TOL).len(), 4);
        let line = Raw::exact(
            Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::X)),
            PCurve::Line2(pm_geometry::Line2::new(Vec2::ZERO, Vec2::X)),
            PCurve::Line2(pm_geometry::Line2::new(Vec2::ZERO, Vec2::X)),
            (0.0, 1.0),
            false,
            crate::Contact::Transversal,
        );
        assert!(into_crossing([&saddle, &b], &line, 0, &origin, TOL).is_none());
    }

    /// Half the width across y of the wall of a branch with a corner; beyond the reach of its cut with the saddle.
    const WALL_REACH: f64 = 4.0;

    /// The curvature of the saddle of a branch with a corner, along x and along y.
    const SADDLE: f64 = 0.2;

    /// How fast the curvature of that saddle along x changes with x.
    const SADDLE_CHANGE: f64 = 0.06;

    /// A wall along y over an arc of the radius `radius` that ends at the origin, where it runs straight on along x,
    /// and a saddle that touches it there; with the region of their cut and the parameters of the wall at a point of
    /// it. The wall is z = R − √(R² − x²) before the origin and z = 0 beyond, so its second derivatives jump across the
    /// line x = 0 through the touch.
    fn wall_and_saddle(radius: f64) -> ([Surface; 2], SearchRegion, impl Fn(Vec3) -> Vec2) {
        // The arc begins a little before the region.
        let angle = 1.25 * REACH / radius;
        let section = |y: f64| {
            let frame = pm_geometry::Frame::new(Vec3::new(0.0, y, radius), -Vec3::Y, -Vec3::Z).expect("not parallel");
            let map = SectionMap::Affine {
                t_start: -angle,
                t_end: 0.0,
            };
            LoftSection::new(Curve::Circle(pm_geometry::Circle::new(frame, radius)), map)
        };
        let arc = LoftSurface::new(
            vec![section(-WALL_REACH), section(WALL_REACH)],
            LoftBlend::new(&[0.0, 1.0]),
        );
        let wall = Surface::Loft(Arc::new(arc.straight_beyond(Range::new(0.0, 1.0))));
        let saddle = graph(|x, y| SADDLE / 2.0 * (y * y - x * x) + SADDLE_CHANGE / 6.0 * x * x * x);
        let on_wall = move |p: Vec3| {
            let along = if p.x < 0.0 { asin(p.x / radius) * radius } else { p.x };
            Vec2::new(1.0 + along / (radius * angle), 0.5 + p.y / (2.0 * WALL_REACH))
        };
        let corner = Vec3::new(REACH, WALL_REACH, 0.0);
        let region = SearchRegion {
            uv_a: Box2::from_points([on_wall(-corner), on_wall(corner)]),
            uv_b: Box2::from_points([Vec2::new(-REACH, -REACH), Vec2::new(REACH, REACH)]),
            space: Box3::new(Vec3::new(-REACH, -REACH, -1.0), Vec3::new(REACH, REACH, 1.0)),
        };
        ([wall, saddle], region, on_wall)
    }

    /// How far the data of a traced branch may lie beside the exact one: a fifth of the tolerance of its surfaces.
    const TRACED: f64 = TOL / 5.0;

    #[test]
    fn a_branch_with_a_corner_in_a_crossing_is_its_halves_and_turns_in_the_zone() {
        // The hint lies in the crossing, or beside the line by less than the linear resolution.
        for (radius, beside) in [
            (402.0, 0.0),
            (402.0, 2e-9),
            (402.0, -2e-9),
            (123.8, 0.0),
            (123.8, 1e-6),
            (10.9, 0.0),
        ] {
            let ([wall, saddle], region, on_wall) = wall_and_saddle(radius);
            // Where the saddle has the height of the wall.
            let exact = |x: f64| {
                let z = if x < 0.0 {
                    radius - sqrt(radius * radius - x * x)
                } else {
                    0.0
                };
                let square = x * x - SADDLE_CHANGE / 3.0 / SADDLE * x * x * x + 2.0 * z / SADDLE;
                Vec3::new(x, sqrt(square).copysign(x), z)
            };
            // The branch leaves the touch at 45° beyond it, before it steeper: corners of 0.0031, 0.01 and 0.09.
            let corner = atan(sqrt(1.0 + 1.0 / (radius * SADDLE))) - std::f64::consts::FRAC_PI_4;
            let at = exact(1.1);
            let guess = BranchGuess {
                point: at,
                along: Vec3::new(1.0, 1.0, 0.0) * (1.0 / sqrt(2.0)),
                uv_a: on_wall(at),
                uv_b: Vec2::new(at.x, at.y),
            };
            let hint = Vec3::X * beside;
            for (a, b, region, guess) in [
                (&wall, &saddle, region, guess),
                (&saddle, &wall, region.swapped(), guess.swapped()),
            ] {
                let context = format!("corner {corner}, hint {beside} beside the line");
                let found = a
                    .branch_near(b, &region, &guess, &[hint], TOL)
                    .expect("a crossing")
                    .unwrap_or_else(|| panic!("{context}: no branch"));
                let branch = &found.branch;
                let Curve::Nurbs(data) = &branch.curve else {
                    panic!("a traced branch is data");
                };
                assert_eq!(data.c2_quintic_layout(), Ok(()));
                let on = [&branch.pcurve_a, &branch.pcurve_b];
                let off = off_surfaces([a, b], &branch.curve, on, (branch.t0, branch.t1));
                assert!(off < TRACED, "{context}: {off} off the surfaces");
                let (middle, missed) = project(&branch.curve, Vec3::ZERO, branch.t0, branch.t1);
                assert!(missed < TRACED, "{context}: {missed} past the crossing");
                let origin = GuidePoint {
                    position: Vec3::ZERO,
                    uv_a: a.unrolled(PCurveEval::eval(on[0], middle), Vec2::ZERO),
                    uv_b: b.unrolled(PCurveEval::eval(on[1], middle), Vec2::ZERO),
                };
                let halves = crossing_directions([a, b], &origin, TOL);
                let zone = halves.iter().fold(0.0, |most: f64, &(_, length)| most.max(length));
                assert!(halves.len() == 4 && zone < 0.01, "{context}: {halves:?}");
                // Outside the zone it is the exact branch, which turns by less than 0.1. Within it lies at most a
                // tenth of the corner times the zone beside it, at one x by √2 more, and turns by at most about twice
                // the corner over the zone.
                for i in 0..=4000 {
                    let t = branch.t0 + (branch.t1 - branch.t0) * f64::from(i) / 4000.0;
                    let near = middle + (t - middle) / 1000.0;
                    for t in [t, near] {
                        let d = branch.curve.derivatives(t, 2);
                        let p = d.at(0);
                        let (apart, curvature) = (p.dist(exact(p.x)), d.curvature().expect("regular").length());
                        let (away, turned) = if p.length() > zone {
                            (0.0, 0.0)
                        } else {
                            (0.15 * corner * zone, 2.1 * corner / zone)
                        };
                        assert!(apart < away + TRACED, "{context}: {apart} beside the branch at {p:?}");
                        assert!(curvature < turned + 0.1, "{context}: curvature {curvature} at {p:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn a_branch_through_a_smooth_crossing_is_both_halves_as_they_run_into_it() {
        for (corner, gap) in [
            (3.0, 0.0),
            (3.0, 1e-9),
            (3.0, -1e-7),
            (13.367, 0.0),
            (13.367, 1e-9),
            (13.367, -1e-7),
        ] {
            let ([a, b], region, touch) = cylinders_beside_a_touch(corner, gap);
            let hints = crate::Hints {
                through: vec![touch],
                ..crate::Hints::default()
            };
            let halves = a.intersect(&b, &region, &hints, TOL).expect("decided").branches;
            assert_eq!(halves.len(), 4, "R = {corner}, gap {gap}");
            let half = &halves[0];
            let middle = (half.t0 + half.t1) / 2.0;
            let guess = BranchGuess {
                point: half.curve.eval(middle),
                along: half.curve.derivative(middle).normalized().expect("regular"),
                uv_a: half.pcurve_a.eval(middle),
                uv_b: half.pcurve_b.eval(middle),
            };
            let found = a
                .branch_near(&b, &region, &guess, &[touch], TOL)
                .expect("a crossing")
                .expect("a branch through the touch");
            let branch = &found.branch;
            // In the touch it bends as both halves do.
            let (at, missed) = project(&branch.curve, touch, branch.t0, branch.t1);
            assert!(missed < TRACED, "R = {corner}, gap {gap}: {missed} past the touch");
            let bend = branch.curve.derivatives(at, 2).curvature().expect("regular");
            let expected = Vec3::Y * (-1.0 / (corner + ROUND));
            assert!(
                bend.dist(expected) < 1e-8,
                "R = {corner}, gap {gap}: {bend:?} against {expected:?}"
            );
            for i in 0..=1000 {
                let t = branch.t0 + (branch.t1 - branch.t0) * f64::from(i) / 1000.0;
                let p = branch.curve.eval(t);
                let beside = halves
                    .iter()
                    .map(|half| project(&half.curve, p, half.t0, half.t1).1)
                    .fold(f64::INFINITY, f64::min);
                assert!(
                    beside < TRACED,
                    "R = {corner}, gap {gap}: {beside} beside the halves at {p:?}"
                );
            }
        }
    }

    #[test]
    fn data_broken_before_their_end_are_the_same_curves_up_to_there() {
        let a = graph(|x, y| y - 0.3 * x * x - 0.05 * x * x * x);
        let raw = raw_branch(&a);
        let data = Data::of_curves(&raw.curve, [&raw.pcurve_a, &raw.pcurve_b]).expect("a traced branch");
        let (start, end) = data.curve.knots().range();
        for length in [0.01, 0.3, 1.1] {
            let (broken, at) = data.broken_before_end(length).expect("regular");
            assert!((broken.curve.eval(at).dist(data.curve.eval(end)) - length).abs() < 0.1 * length);
            assert_eq!(broken.curve.c2_quintic_layout(), Ok(()));
            // One piece from there to the end, both ends as before.
            let last = broken.curve.knots().intervals().next_back().expect("a piece");
            assert!(
                last.1 == at && (last.2 - end).abs() < 1e-12,
                "{last:?} against {at} and {end}"
            );
            for i in 0..=100 {
                let t = start + (at - start) * f64::from(i) / 100.0;
                let apart = broken.curve.eval(t).dist(data.curve.eval(t));
                let [on, before] = [&broken, &data].map(|d| d.uv_at(t)[0]);
                assert!(apart < 1e-12 && (on - before).length() < 1e-12, "{apart} apart at {t}");
            }
            assert!(broken.curve.eval(end).dist(data.curve.eval(end)) < 1e-12);
        }
        // Data without a break so far before their end keep all their pieces.
        let (whole, at) = data.broken_before_end(100.0).expect("regular");
        assert_eq!((&whole.curve, at), (&data.curve, start));
    }
}
