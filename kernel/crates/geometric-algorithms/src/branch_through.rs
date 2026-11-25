//! A branch of the intersection of two surfaces straight through the points where it crosses another branch.
//!
//! Where both surfaces have one normal and their difference across it is an indefinite form of second order, two
//! branches cross, and the intersection ends all four halves there, at a point `Junction`. The direction of a branch,
//! n_a × n_b, vanishes at that point and turns round beyond it, so neither it nor its derivatives are determined there
//! by the surfaces as elsewhere; but each branch runs straight on, a smooth curve: the two halves along opposite half
//! directions of the crossing are one branch.
//!
//! **The joined curve.** Within the zone s₀ of the crossing ([`crossing_directions`]) the surfaces lie within the
//! tolerance of each other across the branch further than the crossing is away, and the points of a half are not exact
//! there. The joined curve is the first half up to its last break outside the zone, two quintic pieces that meet in the
//! crossing, and the opposite half from its first break outside ([`pm_geometry::Nurbs::bridged`]). The node in the
//! crossing has its point, the direction of the branch there (the half direction, from the second order of the
//! surfaces) and the curvature of the piece from break to break. Halves in closed form that lie on one curve are that
//! curve over both ranges.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{
    Curve, CurveEval, Join, NurbsCurve, NurbsCurve2, NurbsError, PCurve, PCurveEval, Surface, SurfaceEval, unroll,
};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec2, Vec3, classify, compare_exact, compare_with_tolerance, larger_tolerance,
    same_parameter,
};

use crate::check::deviation_on_surface;
use crate::curve_distance::project;
use crate::march::GuidePoint;
use crate::result::{BranchEnds, IntersectionBranch, IntersectionError, IntersectionPoint, SurfaceIntersection};
use crate::surface_traced::crossing_directions;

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

/// The branch that continues `branch` through the crossing at the point `junction` of `intersection`, with the end it
/// has there and the half direction of `branch` with its zone: the one that leaves along the half direction opposite to the one
/// `branch` leaves along. Empty where the surfaces do not cross there or no branch leaves that way.
fn opposite<'i>(
    surfaces: [&Surface; 2],
    intersection: &'i SurfaceIntersection,
    branch: &IntersectionBranch,
    junction: usize,
    tol: f64,
) -> Option<(&'i IntersectionBranch, usize, (Vec3, f64))> {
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
        // The half directions come in pairs, a line both ways.
        (leaves(other, end)? == (from ^ 1)).then_some((other, end, halves[from]))
    })
}

/// `branch` continued beyond its end at the point `point` (`junction` its index) by `next`, see the module; `arriving` is
/// the half direction `branch` leaves the crossing along. Empty where the halves are neither data of a traced branch nor
/// on one curve, or the joined curve leaves the surfaces by more than the tolerance.
///
/// # Errors
/// [`IntersectionError::NotConverged`] where the joined curve cannot be proven regular.
fn joined(
    surfaces: [&Surface; 2],
    branch: &IntersectionBranch,
    (next, next_end, (arriving, zone)): (&IntersectionBranch, usize, (Vec3, f64)),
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
    let off = |curve: &Curve, [a, b]: [&PCurve; 2], (t0, t1): (f64, f64)| {
        larger_tolerance(
            deviation_on_surface(curve, surfaces[0], a, t0, t1),
            deviation_on_surface(curve, surfaces[1], b, t0, t1),
        )
    };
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
        let off = off(&branch.curve, [&branch.pcurve_a, &branch.pcurve_b], beyond);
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
    // Both run towards the crossing and away from it: the one that ends there forwards, the other from there on.
    let first = if end == 1 { first } else { first.reversed() };
    let second = if next_end == 0 { second } else { second.reversed() };
    let (Some(until), Some(from)) = (
        first.break_outside(1, point.position, zone),
        second.break_outside(0, point.position, zone),
    ) else {
        return Ok(None);
    };
    let second = second.laid(surfaces, from, first.uv_at(until));
    let widths = [
        first.curve.eval(until).dist(point.position),
        point.position.dist(second.curve.eval(from)),
    ];
    let failed = |_: NurbsError| IntersectionError::NotConverged(point.position);
    let direct = first
        .curve
        .bridged(until, &[], widths[0] + widths[1], &second.curve, from)
        .map_err(failed)?;
    let bend = direct.derivatives_at(until + widths[0], 2)[2];
    let near = first.uv_at(until);
    let Some(node) = node_at(surfaces, point, near, arriving * -1.0, bend) else {
        return Ok(None);
    };
    let whole = first
        .bridged(until, (widths[0], node), widths[1], &second, from)
        .map_err(failed)?;
    let whole = if end == 1 { whole } else { whole.reversed() };
    let (t0, t1) = whole.curve.knots().range();
    let across = until + widths[0] + widths[1];
    let across = if end == 1 { (until, across) } else { (-across, -until) };
    let curve = Curve::Nurbs(Arc::new(whole.curve));
    let [pcurve_a, pcurve_b] = whole.pcurves.map(|c| PCurve::Nurbs2(Arc::new(c)));
    let off = off(&curve, [&pcurve_a, &pcurve_b], across);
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

/// The node of a branch in the crossing `point`: the point with the unit direction `along` and the second derivative
/// `bend` of the curve, and the same of the curves in the parameter planes, the parts in the tangent plane of each
/// surface, their parameters next to `near`. Empty where a surface is singular.
///
/// # Cost
/// The second derivatives of both surfaces.
fn node_at(
    surfaces: [&Surface; 2],
    point: &IntersectionPoint,
    near: [Vec2; 2],
    along: Vec3,
    bend: Vec3,
) -> Option<(Join<Vec3>, [Join<Vec2>; 2])> {
    let on = |k: usize, uv: Vec2| {
        let uv = surfaces[k].unrolled(uv, near[k]);
        let d = surfaces[k].derivatives(uv.x, uv.y, 2);
        let rate = d.parameters_of(along)?;
        Some([uv, rate, d.acceleration_of(rate, bend)?])
    };
    Some(([point.position, along, bend], [on(0, point.uv_a)?, on(1, point.uv_b)?]))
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
        let (Curve::Nurbs(c), PCurve::Nurbs2(a), PCurve::Nurbs2(b)) =
            (&branch.curve, &branch.pcurve_a, &branch.pcurve_b)
        else {
            return None;
        };
        let (t0, t1) = c.knots().range();
        let whole = same_parameter(t0, branch.t0) && same_parameter(t1, branch.t1);
        let quintic = !c.knots().is_periodic()
            && c.c2_quintic_layout().is_ok()
            && a.c2_quintic_layout().is_ok()
            && b.c2_quintic_layout().is_ok();
        (whole && quintic).then(|| Data {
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

    /// The break nearest to the end `end` whose point lies outside the zone of the length `zone` about `p`, or at its
    /// border within the linear resolution; the other end where none lies between.
    fn break_outside(&self, end: usize, p: Vec3, zone: f64) -> Option<f64> {
        let outside = |t: &f64| match compare_with_tolerance(self.curve.eval(*t).dist(p), zone, LINEAR_RESOLUTION) {
            Comparison::Less => false,
            Comparison::Within | Comparison::Greater => true,
        };
        let knots = self.curve.knots();
        let (t0, t1) = knots.range();
        if end == 1 {
            knots.intervals().rev().map(|(_, a, _)| a).find(outside).or(Some(t0))
        } else {
            knots.intervals().map(|(_, _, b)| b).find(outside).or(Some(t1))
        }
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

    /// Both joined through a node of the curve and of its curves in the parameter planes, `length` after `until`, see
    /// [`pm_geometry::Nurbs::bridged`].
    ///
    /// # Errors
    /// As for [`pm_geometry::Nurbs::bridged`].
    fn bridged(
        &self,
        until: f64,
        (length, (node, on)): (f64, (Join<Vec3>, [Join<Vec2>; 2])),
        width: f64,
        next: &Data,
        from: f64,
    ) -> Result<Data, NurbsError> {
        let curve = self.curve.bridged(until, &[(length, node)], width, &next.curve, from)?;
        let lane = |k: usize| {
            self.pcurves[k]
                .bridged(until, &[(length, on[k])], width, &next.pcurves[k], from)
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
    use pm_geometry::{Cylinder, NurbsSurface};
    use pm_numerics::{Box2, Box3, sqrt};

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
}
