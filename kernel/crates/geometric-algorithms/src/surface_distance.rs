//! The projection of a point onto a surface over a parameter range.
//!
//! The analytic surfaces project in closed form: their inverse `uv_of` gives the nearest point of the whole surface,
//! and the distance has no other local minimum (on a surface of revolution the nearest point of every circle about
//! the axis lies in the half plane of the point, and along the meridian there the distance grows with the angle or
//! is convex). So if that point lies in the range it is the answer; otherwise the answer lies on the rim of the range,
//! and every side of the rim is a line or a circle, where the same holds once more. The general way samples and
//! refines; the closed form is an optimization tested against it.
//!
//! The start values of the general way see a basin of the distance only where one of them lies in it, and a surface
//! that turns sharply between two of them has basins that hold none. The foot is therefore checked against the whole of
//! the span areas near the point where the surface is polynomial or rational over them
//! ([`pm_geometry::SquaredPatchDistance`]): a place nearer than it by more than [`NEARER_FOOT_MARGIN`] leads to the
//! foot of its basin. The other surfaces of the general way (a loft, an offset, the sweep where its sections do not
//! answer) have no such proof.
//!
//! A blend surface is a circle in v at every u: its projection is closed in v and searched in u only
//! ([`pm_geometry::BlendSurface::nearest`]), a special case of the general way tested against it.

use std::cell::{Cell, OnceCell};
use std::cmp::{Ordering, Reverse};
use std::collections::BinaryHeap;
use std::f64::consts::TAU;

use pm_geometry::{
    AnalyticSurface, Curve, CurveEval, ExtrusionSurface, ParameterAxis, SquaredPatchDistance, Surface, SurfaceEval,
    SweepSurface, representative_in,
};
use pm_numerics::{
    Box2, Box3, BoxTree, Comparison, Extremum, Minimum, Newton, Range, Vec2, Vec3, classify, compare_exact,
    compare_with_tolerance, is_sliver, larger_exact, sign_of_bound, smaller_exact,
};
use pm_trace::{Counter, Trace};

use crate::curve_distance::{PreparedCurve, distance_samples};
use crate::{DISTANCE_SAMPLES, Lying, NEARER_FOOT_MARGIN, PROJECTION_TARGET, Verify};

#[cfg(test)]
mod nearest_tests;

/// The projection of a point onto a surface over `uv`: ((u, v), distance).
///
/// # Preconditions
/// `uv` is finite for a NURBS and a loft surface, which have no closed form; for a sweep surface finite where its spine
/// or its profile is no line and not periodic (see [`project_sweep`]).
pub(crate) fn project(surface: &Surface, point: Vec3, uv: Box2) -> (Vec2, f64) {
    assert!(!uv.is_empty(), "a projection needs a range, got the empty box");
    Trace::count(Counter::Projections, 1);
    match surface {
        Surface::Plane(s) => project_analytic(s, point, uv),
        Surface::Cylinder(s) => project_analytic(s, point, uv),
        Surface::Cone(s) => project_analytic(s, point, uv),
        Surface::Sphere(s) => project_analytic(s, point, uv),
        Surface::Torus(s) => project_analytic(s, point, uv),
        Surface::Nurbs(_) | Surface::Subd(_) | Surface::Loft(_) | Surface::GuidedLoft(_) | Surface::Offset(_) => {
            project_general(surface, point, uv)
        }
        Surface::Sweep(sweep) => project_sweep(surface, sweep, point, uv),
        Surface::Blend(b) => b.nearest(point, uv, PROJECTION_TARGET),
        Surface::Extrusion(s) => project_extrusion(surface, s, point, uv),
    }
}

/// The projection of `point` onto `surface` over `uv` ([`project`]) where it lies within `reach`: the same foot and
/// distance, none where every point of the surface over `uv` lies farther. The general projection searches only where
/// the box of a span area comes within the reach ([`project_general_within`]); every other projection is computed and
/// compared.
///
/// # Preconditions
/// As for [`project`]; `reach` is not NaN.
///
/// # Cost
/// At most that of [`project`]. By the general way, where no area comes within the reach, the boxes of the span areas
/// and no evaluation.
pub(crate) fn project_within(surface: &Surface, point: Vec3, uv: Box2, reach: f64) -> Option<(Vec2, f64)> {
    assert!(!uv.is_empty(), "a projection needs a range, got the empty box");
    assert!(!reach.is_nan(), "a reach to project within is a number");
    match surface {
        Surface::Nurbs(_) | Surface::Subd(_) | Surface::Loft(_) | Surface::GuidedLoft(_) | Surface::Offset(_) => {
            Trace::count(Counter::Projections, 1);
            project_general_within(surface, point, uv, reach)
        }
        Surface::Extrusion(s) => {
            Trace::count(Counter::Projections, 1);
            project_general_within(surface, point, extrusion_range(s, point, uv), reach)
        }
        Surface::Plane(_)
        | Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Torus(_)
        | Surface::Sweep(_)
        | Surface::Blend(_) => Some(project(surface, point, uv)).filter(|&(_, distance)| within_reach(distance, reach)),
    }
}

/// True if a point at `distance` lies within `reach`, a point at the reach included.
fn within_reach(distance: f64, reach: f64) -> bool {
    compare_exact(
        distance,
        reach,
        "a distance against the bound as given: within it, a point within",
    ) != Ordering::Greater
}

/// True if [`project`] projects onto `surface` by the general way ([`project_general`]) over the range as given, so that
/// one projection prepared over a range ([`OntoSurface`]) gives for each point what [`project`] gives. The types of the
/// arm of [`project`] that takes the general way.
fn projects_generally(surface: &Surface) -> bool {
    matches!(
        surface,
        Surface::Nurbs(_) | Surface::Subd(_) | Surface::Loft(_) | Surface::GuidedLoft(_) | Surface::Offset(_)
    )
}

/// [`project`] for a sequence of points on one range. The general projection shares its span boxes and the
/// evaluations of its start values. All other projections keep their own search, including the cross sections
/// of a sweep.
///
/// # Preconditions
/// Those of [`project`]. Every call with the same `prepared` uses the same `surface` and `uv`.
///
/// # Cost
/// As for [`project`], with one [`General::new`] for the sequence where the general projection applies.
pub(crate) fn project_repeatedly<'s>(
    surface: &'s Surface,
    point: Vec3,
    uv: Box2,
    prepared: &OnceCell<OntoSurface<'s>>,
) -> (Vec2, f64) {
    if projects_generally(surface) {
        prepared.get_or_init(|| OntoSurface::new(surface, uv)).project(point)
    } else {
        project(surface, point, uv)
    }
}

/// True if a point of the surface over `uv` lies within `distance` of `point`: for a blend surface its decision
/// ([`pm_geometry::BlendSurface::within`], to the target of a projection), which stops at the first point within it;
/// otherwise whether the projection lies within it ([`project_within`]).
///
/// # Preconditions
/// As for [`project`]; `distance` is not NaN.
///
/// # Cost
/// At most that of [`project`], by the general way that of [`project_within`].
pub(crate) fn within(surface: &Surface, point: Vec3, uv: Box2, distance: f64) -> bool {
    match surface {
        Surface::Blend(b) => {
            assert!(!uv.is_empty(), "a projection needs a range, got the empty box");
            Trace::count(Counter::Projections, 1);
            b.within(point, uv, distance, PROJECTION_TARGET)
        }
        _ => project_within(surface, point, uv, distance).is_some(),
    }
}

/// See [`crate::GeometricAlgorithmsSurface::sample_points`].
pub(crate) fn sample_points(surface: &Surface, uv: Box2) -> Vec<Vec2> {
    assert!(
        uv.is_finite() && !uv.is_empty(),
        "the samples of a surface need a finite range, got {uv:?}"
    );
    let (us, vs) = surface.spans(uv);
    let (us, vs) = (distance_samples(&us), distance_samples(&vs));
    us.iter()
        .flat_map(|&u| vs.iter().map(move |&v| Vec2::new(u, v)))
        .collect()
}

/// See [`crate::GeometricAlgorithmsSurface::lying_at`].
pub(crate) fn lying_at(
    surface: &Surface,
    (other, other_uv): (&Surface, Box2),
    points: impl IntoIterator<Item = Vec2>,
    (inside, inside_other): (impl Fn(Vec2) -> bool, impl Fn(Vec2) -> bool),
    tol: f64,
    verify: Verify,
) -> Lying {
    assert!(
        compare_exact(tol, 0.0, "a tolerance as given, checked as the precondition") == Ordering::Greater,
        "a tolerance is positive, got {tol}"
    );
    let foot_of = |at: Vec2| project(other, surface.eval(at.x, at.y), other_uv);
    // A distance against the tolerance: within it the point lies on the other surface.
    let farther = |distance: f64| match classify(distance, tol) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    };
    let mut first = None;
    for at in points {
        if first.is_none() {
            // Any point may be the first counted one: only those inside are projected.
            if !inside(at) {
                continue;
            }
            let (foot, distance) = foot_of(at);
            if !inside_other(foot) {
                continue;
            }
            if farther(distance) {
                return Lying::Apart;
            }
            first = Some((at, foot));
            if verify == Verify::FirstCounted {
                break;
            }
        } else {
            // With the first found, a point changes the answer only where it lies farther than the tolerance.
            let (foot, distance) = foot_of(at);
            if farther(distance) && inside(at) && inside_other(foot) {
                return Lying::Apart;
            }
        }
    }
    match first {
        Some((p, q)) => Lying::On(p, q),
        None => Lying::NoCommonPoint,
    }
}

/// The best parameter on one side of the rim, a line or a circle along which the distance has a single minimum per
/// period at `foot`: the foot if a representative lies in [lo, hi], otherwise the nearer finite end (on equal
/// distances `lo`).
fn best_on_side(foot: f64, lo: f64, hi: f64, circle: bool, distance: impl Fn(f64) -> f64) -> f64 {
    if let Some(inside) = representative_in(foot, lo, hi, circle.then_some(TAU)) {
        return inside;
    }
    match (lo.is_finite(), hi.is_finite()) {
        (true, true) => match compare_exact(
            distance(hi),
            distance(lo),
            "the nearer of two candidates, on equal distances lo, so the answer does not depend on rounding",
        ) {
            Ordering::Less => hi,
            Ordering::Equal | Ordering::Greater => lo,
        },
        (true, false) => lo,
        (false, true) => hi,
        (false, false) => foot,
    }
}

/// A finite reference inside the range, for unrolling the inverse: the middle where both bounds are finite, else the
/// finite bound, else 0.
fn reference(lo: f64, hi: f64) -> f64 {
    match (lo.is_finite(), hi.is_finite()) {
        (true, true) => (lo + hi) / 2.0,
        (true, false) => lo,
        (false, true) => hi,
        (false, false) => 0.0,
    }
}

/// Keeps the better of two candidates: the smaller distance, on equal distances the lexicographically smaller (u, v).
/// Compared exactly, so that the winner does not depend on the order of the candidates.
fn better(best: &mut Option<(Vec2, f64)>, uv: Vec2, d: f64) {
    let replace = match best {
        None => true,
        Some((b, bd)) => {
            compare_exact(
                d,
                *bd,
                "the nearer of candidates, a total order with (u, v) so that their order does not matter",
            )
            .then(compare_exact(
                uv.x,
                b.x,
                "candidates at equal distances, ordered by (u, v) so that their order does not matter",
            ))
            .then(compare_exact(
                uv.y,
                b.y,
                "candidates at equal distances, ordered by (u, v) so that their order does not matter",
            )) == Ordering::Less
        }
    };
    if replace {
        *best = Some((uv, d));
    }
}

/// The closed form for an analytic surface (see the module).
///
/// # Cost
/// O(1): one inverse and at most four feet on the sides of the rim.
fn project_analytic<S: AnalyticSurface + SurfaceEval>(s: &S, p: Vec3, uv: Box2) -> (Vec2, f64) {
    let (u0, u1, v0, v1) = (uv.min.x, uv.max.x, uv.min.y, uv.max.y);
    let near = Vec2::new(reference(u0, u1), reference(v0, v1));
    let foot = s.uv_of(p, near);
    let (pu, pv) = s.periods();
    if let (Some(u), Some(v)) = (
        representative_in(foot.x, u0, u1, pu),
        representative_in(foot.y, v0, v1, pv),
    ) {
        let at = Vec2::new(u, v);
        return (at, p.dist(s.eval(u, v)));
    }
    let mut best = None;
    for u in [u0, u1] {
        if u.is_finite() {
            let v = best_on_side(s.foot_on_u_line(p, u), v0, v1, S::U_LINES_ARE_CIRCLES, |v| {
                p.dist(s.eval(u, v))
            });
            better(&mut best, Vec2::new(u, v), p.dist(s.eval(u, v)));
        }
    }
    for v in [v0, v1] {
        if v.is_finite() {
            let u = best_on_side(s.foot_on_v_line(p, v), u0, u1, S::V_LINES_ARE_CIRCLES, |u| {
                p.dist(s.eval(u, v))
            });
            better(&mut best, Vec2::new(u, v), p.dist(s.eval(u, v)));
        }
    }
    best.expect("a range outside of which the nearest point lies has a finite side")
}

/// The extrusion by the general way, on a range made finite ([`extrusion_range`]).
fn project_extrusion(surface: &Surface, e: &ExtrusionSurface, p: Vec3, uv: Box2) -> (Vec2, f64) {
    project_general(surface, p, extrusion_range(e, p, uv))
}

/// The part of the range `uv` of the extrusion `e` that holds the nearest point to `p` over it, finite. In v the optimum at fixed u is the foot (p − P(u)) · d
/// clamped into [v0, v1]; the foot lies within the range of (p − q) · d over the box of the profile, so cutting [v0,
/// v1] to it (or to the end nearest to it) changes no clamped value. In u an unbounded range of a periodic profile is
/// cut to one period.
///
/// # Preconditions
/// `uv` is bounded in u unless the profile is periodic.
///
/// # Cost
/// The box of the profile over the range.
fn extrusion_range(e: &ExtrusionSurface, p: Vec3, uv: Box2) -> Box2 {
    let (mut u0, mut u1) = (uv.min.x, uv.max.x);
    if !(u0.is_finite() && u1.is_finite()) {
        let period = e
            .profile()
            .period()
            .expect("the projection onto an extrusion needs a bounded range in u or a periodic profile");
        if u0.is_finite() {
            u1 = u0 + period;
        } else if u1.is_finite() {
            u0 = u1 - period;
        } else {
            (u0, u1) = (0.0, period);
        }
    }
    let profile = e.profile().bounding_box(u0, u1);
    let d = e.direction();
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for corner in profile.corners() {
        let foot = (p - corner).dot(d);
        lo = smaller_exact(
            lo,
            foot,
            "feet of the corners, the outermost of which bound them; a tie changes nothing",
        );
        hi = larger_exact(
            hi,
            foot,
            "feet of the corners, the outermost of which bound them; a tie changes nothing",
        );
    }
    // Cutting [v0, v1] to the range of the feet changes no clamped value, whichever way a tie goes.
    let (v0, v1) =
        if compare_exact(uv.max.y, lo, "a bound against the feet; a tie changes no clamped value") == Ordering::Less {
            (uv.max.y, uv.max.y)
        } else if compare_exact(uv.min.y, hi, "a bound against the feet; a tie changes no clamped value")
            == Ordering::Greater
        {
            (uv.min.y, uv.min.y)
        } else {
            (
                larger_exact(uv.min.y, lo, "a bound cut to the feet; a tie changes no clamped value"),
                smaller_exact(uv.max.y, hi, "a bound cut to the feet; a tie changes no clamped value"),
            )
        };
    Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
}

/// Projection onto a Sweep from the nearest section candidate at the feet of `p` on the spine. For a profile
/// in the normal plane through the spine, every point of the Surface is in such a section at its station.
/// Newton refines the nearest candidate over `uv`.
///
/// For an oblique or displaced profile, compare the result with a general projection unless the distance
/// already meets the projection target. Also search generally if Newton stops at a bound or fails to converge.
/// The search uses the part of `uv` that can hold a nearer point, bounded along the screw of a helix and
/// reduced to a period for an unbounded periodic profile. Keep the candidate if that search is unbounded.
/// Without a section candidate the general projection uses `uv` itself.
///
////// # Preconditions
/// `uv` is not empty; finite where the general projection is the answer (see [`project`]).
///
/// # Cost
/// The feet on the spine ([`spine_feet`]), per foot a projection onto the profile and an evaluation; Newton on the
/// surface from the best and a profile extent along the tangent. The general projection costs the span areas it
/// searches: along the screw of a helix the turns that can hold a nearer point; otherwise all of `uv`, which along a
/// twisted helix grow with the turns it holds.
pub(crate) fn project_sweep(surface: &Surface, s: &SweepSurface, p: Vec3, uv: Box2) -> (Vec2, f64) {
    if let Some((u0, u1)) = searched_range(s.profile(), uv.min.x, uv.max.x, s.profile().period_start())
        && let Some((mut start, mut d0)) = sweep_start(surface, s, p, uv, (u0, u1))
    {
        if let Ok(foot) = surface.foot(p, start, uv, PROJECTION_TARGET) {
            let d = p.dist(surface.eval(foot.x, foot.y));
            if compare_exact(
                d,
                d0,
                "the distances of the foot and its start, the nearer wins and on a tie the foot",
            ) != Ordering::Greater
            {
                (start, d0) = (foot, d);
            }
            match classify(d0, PROJECTION_TARGET) {
                Comparison::Less | Comparison::Within => return (start, d0),
                Comparison::Greater => {}
            }
            // Only a profile in the normal plane through the spine, turned with it, makes its station a foot on the
            // spine. Otherwise a converged foot can be on the far side of the swept profile.
            let spine = s.spine().derivatives(s.at(), 1);
            let tangent = spine.at(1).normalized().expect("the spine of a Sweep has a tangent");
            let height = spine.at(0).dot(tangent);
            let (low, high) = s.profile().extent_along(u0, u1, tangent);
            let in_plane = |h: f64| match classify(h - height, PROJECTION_TARGET) {
                Comparison::Within => true,
                Comparison::Less | Comparison::Greater => false,
            };
            if s.motion().follows() && in_plane(low) && in_plane(high) {
                return (start, d0);
            }
        }
        let uv = Box2::new(Vec2::new(u0, uv.min.y), Vec2::new(u1, uv.max.y));
        let region = match s.near_range(p, d0, (u0, u1)) {
            Some((v0, v1)) => uv.intersection(&Box2::new(Vec2::new(uv.min.x, v0), Vec2::new(uv.max.x, v1))),
            None => uv,
        };
        if region.is_empty() || !region.is_finite() {
            return (start, d0);
        }
        let (found, d) = project_general(surface, p, region);
        return if compare_exact(
            d,
            d0,
            "the distances of the general projection and the start, the nearer of which wins",
        ) == Ordering::Greater
        {
            (start, d0)
        } else {
            (found, d)
        };
    }
    project_general(surface, p, uv)
}

/// The start of [`project_sweep`]: the nearest of the candidates from the cross sections at the feet of `p` on the
/// spine, on every run around a closed spine, ((u, v), distance); on equal distances the first foot. Empty where the
/// spine cannot be searched. The profile range is the one returned by [`searched_range`].
fn sweep_start(surface: &Surface, s: &SweepSurface, p: Vec3, uv: Box2, (u0, u1): (f64, f64)) -> Option<(Vec2, f64)> {
    let (range, feet) = spine_feet(s, p, uv.min.y, uv.max.y)?;
    let profile = PreparedCurve::new(s.profile(), u0, u1);
    let mut best: Option<(Vec2, f64)> = None;
    for v in feet
        .into_iter()
        .flat_map(|(foot, _)| s.parameters_at_spine_point(foot, range))
    {
        let back = s.motion().transform(v).inverse().apply_point(p);
        let (u, _) = profile.project(back);
        let d = p.dist(surface.eval(u, v));
        if best.is_none_or(|(_, b)| {
            compare_exact(
                d,
                b,
                "distances of the candidates, the nearest of which starts Newton; a tie the first",
            ) == Ordering::Less
        }) {
            best = Some((Vec2::new(u, v), d));
        }
    }
    best
}

/// The feet of `p` on the spine of `s` over [v0, v1] as the cross sections search them, with the range searched: the
/// feet over the range of [`searched_range`] ([`PreparedCurve::feet`]). Where the spine bounds the parameters at which
/// its distance from `p` can be stationary ([`pm_geometry::SurfaceCurve::feet_range`], a helix on a cylinder), only
/// the part of [v0, v1] within that range is searched, beyond which the distance grows away from it, so that the
/// whole surface along an unbounded helix is searched over the turns about the point; where that range lies beyond an
/// end of [v0, v1], the distance grows from that end into [v0, v1], and the end is the only foot. Empty where the range
/// cannot be searched.
///
/// # Cost
/// That of [`PreparedCurve::feet`] over the range searched: along a helix O(turns of the range of the feet), however
/// many turns [v0, v1] holds.
fn spine_feet(s: &SweepSurface, p: Vec3, v0: f64, v1: f64) -> Option<(Range, Vec<(f64, f64)>)> {
    let spine = s.spine();
    let window = match spine {
        Curve::Surface(on) => on.feet_range(p),
        Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) => None,
    };
    let (t0, t1) = match window {
        None => searched_range(spine, v0, v1, s.at())?,
        Some((w0, w1)) => {
            // At or beyond an end the distance grows from that end into the range; either side of a tie finds the
            // end as the foot.
            let end = if compare_exact(
                w1,
                v0,
                "the range of the feet against an end; a tie finds that end alike",
            ) != Ordering::Greater
            {
                Some(v0)
            } else if compare_exact(
                w0,
                v1,
                "the range of the feet against an end; a tie finds that end alike",
            ) != Ordering::Less
            {
                Some(v1)
            } else {
                None
            };
            if let Some(end) = end {
                return Some((Range::new(end, end), vec![(end, p.dist(spine.eval(end)))]));
            }
            (
                larger_exact(
                    v0,
                    w0,
                    "an end of the range and of the feet, the inner of which bounds the search",
                ),
                smaller_exact(
                    v1,
                    w1,
                    "an end of the range and of the feet, the inner of which bounds the search",
                ),
            )
        }
    };
    Some((Range::new(t0, t1), PreparedCurve::new(spine, t0, t1).feet(p)))
}

/// The range of a curve the cross sections search over [t0, t1]: the range itself where it is finite or the curve a
/// line (projected in closed form); otherwise the range of its domain within it where that is finite, or one period
/// from `anchor` (from the finite end, if any) on a periodic curve; or, on an open NURBS curve continued without end
/// beyond its knots, the range of its knots within [t0, t1], from where Newton on the surface reaches the continuation
/// (the start of the search lies where the curve has its data). Empty where none of these holds.
fn searched_range(curve: &Curve, t0: f64, t1: f64, anchor: f64) -> Option<(f64, f64)> {
    if (t0.is_finite() && t1.is_finite()) || matches!(curve, Curve::Line(_)) {
        return Some((t0, t1));
    }
    if let Some(range) = curve.domain(t0, t1).range
        && range.lo().is_finite()
        && range.hi().is_finite()
    {
        return Some((range.lo(), range.hi()));
    }
    if let Curve::Nurbs(n) = curve
        && !n.knots().is_periodic()
    {
        let (lo, hi) = n.knots().range();
        let (a, b) = (
            larger_exact(
                t0,
                lo,
                "an end of the request and of the knots, the inner of which bounds the search",
            ),
            smaller_exact(
                t1,
                hi,
                "an end of the request and of the knots, the inner of which bounds the search",
            ),
        );
        if compare_exact(
            a,
            b,
            "the ends of the searched range, empty where the request misses the knots",
        ) != Ordering::Greater
        {
            return Some((a, b));
        }
    }
    let period = curve.period()?;
    Some(if t0.is_finite() {
        (t0, t0 + period)
    } else if t1.is_finite() {
        (t1 - period, t1)
    } else {
        (anchor, anchor + period)
    })
}

/// The general projection over a finite range: the distance at [`crate::DISTANCE_SAMPLES`] start values per span and
/// direction (a grid with the rim and the corners); along each side of the rim Newton in one unknown from every start
/// value whose distance is a local minimum along the side (not larger than its neighbours on it), inside Newton in two
/// unknowns on the gradient of ½·|S − p|², bounded by the range, from every start value whose distance is a local
/// minimum of the grid (not larger than its eight neighbours, of an inner value the inner ones). A start from which
/// Newton does not converge (also one that runs into the rim, which the sides cover) contributes only itself. The
/// smallest distance wins, on equal distances the smallest (u, v). From there the lowest place is sought where the
/// winner is no foot, and then in the basins that hold no start value ([`General::nearest_from`]).
///
/// The span areas are visited by the distance of their boxes from the point, nearest first, and an area whose box lies
/// farther than the best candidate so far is left out. Every start value belongs to one area and lies in its box, and
/// so does every candidate it gives that could win. The grid is evaluated where an area or the neighbours of its local
/// minima need it, so the starts are those of the whole grid on the areas visited.
///
/// # Preconditions
/// `uv` is finite.
///
/// # Cost
/// A box per span area, then O([`crate::DISTANCE_SAMPLES`]²) evaluations and a Newton solve per local minimum on
/// every area whose box comes within the best distance, usually a few, and the check of these areas; allocations for
/// the spans, the areas and the grid.
pub(crate) fn project_general(s: &Surface, p: Vec3, uv: Box2) -> (Vec2, f64) {
    General::new(s, uv).project(s, p, uv)
}

/// What the general projection onto a surface over a range needs of it besides the point: the start values per
/// direction, the number of spans per direction, the boxes of the span areas, u outer, v inner, and, on first use and
/// kept for every later projection, the points of the surface at the start values and the squared distance from the
/// areas.
///
/// The points are kept per area, each allocated when the area is first touched, so that a single projection pays only
/// for the areas it visits. The areas are ordered for each point by a walk over a tree of their boxes
/// ([`BoxTree::nearest_first`]), in the order of a sort by (distance, index); the areas the tree cannot hold (an empty
/// box, outside the fit of a blend, or an unbounded one) are merged in at the place that sort gives them.
struct General {
    starts: [Vec<f64>; 2],
    spans: [usize; 2],
    areas: NearestAreas,
    /// Per span area (u outer, v inner) the points at the start values it owns (see [`General::owned`]), u outer,
    /// each NaN until evaluated; the area unallocated until touched.
    points: Vec<OnceCell<Box<[Cell<Vec3>]>>>,
    /// Per span area what decides whether it holds a place nearer to a point than a distance, none where the surface
    /// has no polynomial form there; unset until asked.
    nearness: Vec<OnceCell<Option<Box<SquaredPatchDistance>>>>,
}

/// The step at which [`lowest_about`] goes over from the descent to Newton, as a share of the distance of two start
/// values: a millionth, from where Newton converges at once. Where a direction has no speed, as at a pole, the steps
/// shrink to it by quarters, in 10 evaluations.
const LAST_STEP: f64 = 1e-6;

/// The most start values of a direction that a span area owns and its neighbours reach: the [`DISTANCE_SAMPLES`] it
/// owns (the last area of a direction also its end, one more) and the neighbour on each side that its local minima are
/// compared with, less one, as the first area has none before it.
const AREA_STARTS: usize = DISTANCE_SAMPLES + 2;

/// The distances of a point from the surface at the start values of one span area and of the ring of neighbours around
/// it, each computed on first use: the comparisons of the neighbours of every start value read each distance once
/// instead of evaluating the point and its square root again.
///
/// Invariant: `cells` holds NaN or the distance at the start value (i, j) with `first.0 ≤ i < first.0 + AREA_STARTS`,
/// likewise j. Established by [`AreaDistances::new`].
struct AreaDistances<'a> {
    general: &'a General,
    surface: &'a Surface,
    point: Vec3,
    first: (usize, usize),
    cells: [Cell<f64>; AREA_STARTS * AREA_STARTS],
}

impl<'a> AreaDistances<'a> {
    /// The distances of `point` from `surface` over the area that owns the start values `is` × `js` of `general` and
    /// the ring around them.
    ///
    /// # Cost
    /// An array of [`AREA_STARTS`]² NaN; no evaluation yet.
    fn new(
        general: &'a General,
        surface: &'a Surface,
        point: Vec3,
        (is, js): (&std::ops::Range<usize>, &std::ops::Range<usize>),
    ) -> AreaDistances<'a> {
        AreaDistances {
            general,
            surface,
            point,
            first: (is.start.saturating_sub(1), js.start.saturating_sub(1)),
            cells: std::array::from_fn(|_| Cell::new(f64::NAN)),
        }
    }

    /// The distance at the start value (i, j), evaluated on first use.
    ///
    /// # Preconditions
    /// (i, j) lies in the area or its ring of neighbours.
    fn at(&self, i: usize, j: usize) -> f64 {
        let (di, dj) = (i - self.first.0, j - self.first.1);
        assert!(
            di < AREA_STARTS && dj < AREA_STARTS,
            "the start value ({i}, {j}) lies beyond the ring around the area"
        );
        let cell = &self.cells[di * AREA_STARTS + dj];
        if cell.get().is_nan() {
            cell.set(self.point.dist(self.general.point(self.surface, i, j)));
        }
        cell.get()
    }
}

impl General {
    /// The surface `s` over `uv` prepared for [`project_general`].
    ///
    /// # Preconditions
    /// `uv` is finite.
    ///
    /// # Cost
    /// The spans, a box per span area and the tree of the boxes; eight allocations.
    fn new(s: &Surface, uv: Box2) -> General {
        assert!(
            uv.is_finite(),
            "the general projection onto a surface needs a finite range, got {uv:?}"
        );
        let (us, vs) = s.spans(uv);
        let spans = [(us.len() - 1).max(1), (vs.len() - 1).max(1)];
        let boxes = s.span_boxes(uv);
        assert_eq!(
            boxes.len(),
            spans[0] * spans[1],
            "a surface has a box per span area of its spans"
        );
        General {
            starts: [distance_samples(&us), distance_samples(&vs)],
            spans,
            points: (0..boxes.len()).map(|_| OnceCell::new()).collect(),
            nearness: (0..boxes.len()).map(|_| OnceCell::new()).collect(),
            areas: NearestAreas::new(boxes),
        }
    }

    /// The indices of the start values in direction `axis` that span `k` owns ([`owned_starts`]).
    fn owned(&self, axis: usize, k: usize) -> std::ops::Range<usize> {
        owned_starts(self.starts[axis].len(), self.spans[axis], k)
    }

    /// The point of `s` at the start values (i, j), evaluated on first use.
    fn point(&self, s: &Surface, i: usize, j: usize) -> Vec3 {
        let (a, b) = (
            (i / DISTANCE_SAMPLES).min(self.spans[0] - 1),
            (j / DISTANCE_SAMPLES).min(self.spans[1] - 1),
        );
        let (is, js) = (self.owned(0, a), self.owned(1, b));
        let area = self.points[a * self.spans[1] + b].get_or_init(|| {
            vec![Cell::new(Vec3::new(f64::NAN, f64::NAN, f64::NAN)); is.len() * js.len()].into_boxed_slice()
        });
        let cell = &area[(i - is.start) * js.len() + (j - js.start)];
        if cell.get().x.is_nan() {
            cell.set(s.eval(self.starts[0][i], self.starts[1][j]));
        }
        cell.get()
    }

    /// The region of span area `k`.
    fn region(&self, k: usize) -> Box2 {
        let areas = [k / self.spans[1], k % self.spans[1]];
        let bound = |axis: usize, after: usize| {
            let starts = &self.starts[axis];
            starts[((areas[axis] + after) * DISTANCE_SAMPLES).min(starts.len() - 1)]
        };
        Box2::new(Vec2::new(bound(0, 0), bound(1, 0)), Vec2::new(bound(0, 1), bound(1, 1)))
    }

    /// The step from one start value of span area `k` to the next, in u and in v.
    fn cell(&self, k: usize) -> Vec2 {
        let region = self.region(k);
        (region.max - region.min) * (1.0 / DISTANCE_SAMPLES as f64)
    }

    /// The squared distance from span area `k` of `s`, prepared on first use; none where the surface is not one
    /// polynomial or rational function there, or the area is a sliver.
    fn nearness(&self, s: &Surface, k: usize) -> Option<&SquaredPatchDistance> {
        self.nearness[k]
            .get_or_init(|| {
                let region = self.region(k);
                let (min, max) = (region.min, region.max);
                (!is_sliver(min.x, max.x) && !is_sliver(min.y, max.y))
                    .then(|| s.squared_distance_over(region).map(Box::new))
                    .flatten()
            })
            .as_deref()
    }

    /// The nearest place of the surface to `p`, from `best`, the nearest one the start values gave. Where `best` is no
    /// minimum of the distance, as Newton failed from the start value it is, the lowest place about it takes its place
    /// ([`lowest_about`]); then the areas `visited`, each with the distance of its box, are asked for a place nearer by
    /// more than [`NEARER_FOOT_MARGIN`], from which the same is done again. Within the margin of the point nothing is
    /// asked: `best` is the point itself.
    ///
    /// # Preconditions
    /// Every area not in `visited` is farther than `best`.
    ///
    /// # Cost
    /// One evaluation, and usually one ask per visited area, a few operations per coefficient of its squared distance,
    /// which is prepared on the first; per basin found the search of its lowest place.
    fn nearest_from(
        &self,
        s: &Surface,
        p: Vec3,
        uv: Box2,
        mut best: (Vec2, f64),
        visited: &[(f64, usize)],
    ) -> (Vec2, f64) {
        loop {
            if sign_of_bound(best.1 - NEARER_FOOT_MARGIN) != Ordering::Greater {
                return best;
            }
            let mut is_foot = is_minimum_at(s, p, best.0, uv);
            if !is_foot {
                let own = visited
                    .iter()
                    .map(|&(_, k)| k)
                    .find(|&k| self.region(k).contains(best.0));
                let cell = own.map_or(uv.max - uv.min, |k| self.cell(k));
                best = lowest_about(s, p, best, cell, uv);
                is_foot = is_minimum_at(s, p, best.0, uv);
            }
            let distance = best.1 - NEARER_FOOT_MARGIN;
            if sign_of_bound(distance) != Ordering::Greater {
                return best;
            }
            // A place that is no minimum over the area proves nothing about the places beside it.
            let foot = is_foot.then_some(best.0);
            let nearer = visited
                .iter()
                .filter(|&&(reach, _)| within_reach(reach, distance))
                .find_map(|&(_, k)| self.nearness(s, k)?.nearer_than(p, distance, foot));
            let Some(at) = nearer else {
                return best;
            };
            let next = (at, p.dist(s.eval(at.x, at.y)));
            // Not nearer only where the rounding of the proof found a place: `best` is the nearest up to it.
            if !is_nearer(next.1, best.1) {
                return best;
            }
            best = next;
        }
    }

    /// [`project_general`] of `p` onto `s` over `uv`, for which this was prepared.
    #[allow(
        clippy::too_many_lines,
        reason = "the walk over the areas with the sides of the rim and the inner minima of each, as one procedure"
    )]
    fn project(&self, s: &Surface, p: Vec3, uv: Box2) -> (Vec2, f64) {
        let starts = &self.starts;
        let [su, sv] = starts;
        let (nu, nv) = (su.len(), sv.len());
        let rim = |i: usize, j: usize| i == 0 || j == 0 || i + 1 == nu || j + 1 == nv;
        // True if the value at (i, j) is not larger than those of its neighbours among `steps` within the grid; inside,
        // the rim does not count, so that a minimum just inside a rim that falls towards it is not hidden by the rim.
        let lowest = |at: &AreaDistances<'_>, i: usize, j: usize, steps: &[(isize, isize)]| {
            steps
                .iter()
                .all(|&(di, dj)| match (i.checked_add_signed(di), j.checked_add_signed(dj)) {
                    (Some(k), Some(l)) if k < nu && l < nv && (rim(i, j) || !rim(k, l)) => {
                        compare_exact(
                            at.at(i, j),
                            at.at(k, l),
                            "distances of samples: a local minimum of the grid starts Newton, a tie from both",
                        ) != Ordering::Greater
                    }
                    _ => true,
                })
        };
        // The span areas by the distance of their boxes, nearest first, on equal distances by index.
        let spans_v = self.spans[1];
        let areas = self.areas.nearest_first(p).map(|(r, k)| (r, k / spans_v, k % spans_v));
        let mut best = None;
        let mut visited = Vec::new();
        let around = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)];
        for (reach, a, b) in areas {
            if best.is_some_and(|(_, d): (Vec2, f64)| farther_than_best(reach, d)) {
                break;
            }
            let area = a * spans_v + b;
            // Not even at the margin beyond which a foot is no tie of the best: neither its candidates nor its check.
            if best.is_some_and(|(_, d): (Vec2, f64)| {
                self.nearness(s, area)
                    .is_some_and(|from| from.is_beyond(p, d + NEARER_FOOT_MARGIN))
            }) {
                continue;
            }
            visited.push((reach, area));
            let (is, js) = (self.owned(0, a), self.owned(1, b));
            let at = AreaDistances::new(self, s, p, (&is, &js));
            for i in is.clone() {
                for j in js.clone() {
                    better(&mut best, Vec2::new(su[i], sv[j]), at.at(i, j));
                }
            }
            let mut consider = |q: Vec2| better(&mut best, q, p.dist(s.eval(q.x, q.y)));
            // The sides of the rim in the area: the v lines at u0 and u1 (v free), then the u lines at v0 and v1 (u free).
            for line in [ParameterAxis::V, ParameterAxis::U] {
                let (axis, fixed) = (line.index(), line.other().index());
                let (lo, hi) = (uv.min.component(axis), uv.max.component(axis));
                let last = starts[fixed].len() - 1;
                let (own_fixed, own_axis) = match line {
                    ParameterAxis::V => (&is, &js),
                    ParameterAxis::U => (&js, &is),
                };
                for (side, index) in [(uv.min.component(fixed), 0), (uv.max.component(fixed), last)] {
                    if !own_fixed.contains(&index) {
                        continue;
                    }
                    for k in own_axis.clone() {
                        let (i, j, steps) = match line {
                            ParameterAxis::V => (index, k, [(0, -1), (0, 1)]),
                            ParameterAxis::U => (k, index, [(-1, 0), (1, 0)]),
                        };
                        if !lowest(&at, i, j, &steps) {
                            continue;
                        }
                        if let Some(q) = side_foot(s, p, line, side, starts[axis][k], (lo, hi)) {
                            consider(q);
                        }
                    }
                }
            }
            for i in is.clone() {
                for j in js.clone() {
                    if lowest(&at, i, j, &around)
                        && let Ok(foot) = s.foot(p, Vec2::new(su[i], sv[j]), uv, PROJECTION_TARGET)
                    {
                        consider(foot);
                    }
                }
            }
        }
        let best = best.expect("a finite range has corners");
        self.nearest_from(s, p, uv, best, &visited)
    }

    /// [`project_general_within`] of `p` onto `s` over `uv`, for which this was prepared.
    fn project_within(&self, s: &Surface, p: Vec3, uv: Box2, reach: f64) -> Option<(Vec2, f64)> {
        if !self.areas.any_within(p, reach) {
            return None;
        }
        Some(self.project(s, p, uv)).filter(|&(_, distance)| within_reach(distance, reach))
    }
}

/// True if the distance `d` is smaller than `than`: of two places of a surface the nearer one, a tie being none.
fn is_nearer(d: f64, than: f64) -> bool {
    compare_exact(
        d,
        than,
        "distances of two places of one surface, of which the nearer leads to the lower minimum",
    ) == Ordering::Less
}

/// A local minimum of the distance of `p` from `s` over `uv` about `start`, a place with its distance, from which
/// Newton need not find it: ((u, v), distance), not farther than `start` within [`PROJECTION_TARGET`]. The distance is
/// followed downhill ([`Extremum::descend`]), and from where that ends Newton gives the foot to the target of a
/// projection.
///
/// # Parameters
/// - `cell`: how far the first step may go in u and in v, e.g. the distance of two start values.
///
/// # Preconditions
/// `start` lies in `uv`, which is finite.
///
/// # Cost
/// An evaluation of the second derivatives per step downhill, usually 3 to 10, and a Newton solve; no allocation.
fn lowest_about(s: &Surface, p: Vec3, start: (Vec2, f64), cell: Vec2, uv: Box2) -> (Vec2, f64) {
    let half_square = |q: Vec2| {
        let at = s.derivatives(q.x, q.y, 2);
        let offset = at.at(0, 0) - p;
        let ([slope_u, slope_v], bend) = at.squared_distance_derivatives(p);
        (offset.dot(offset) / 2.0, Vec2::new(slope_u, slope_v), bend)
    };
    let with_distance = |q: Vec2| (q, p.dist(s.eval(q.x, q.y)));
    let low = with_distance(Extremum::descend(half_square, start.0, uv, cell, LAST_STEP));
    // Newton from the lowest place goes on to its foot, or away from it to a farther one.
    let foot = s.foot_within(p, low.0, uv, PROJECTION_TARGET).ok().map(Minimum::point);
    let foot = foot
        .map(with_distance)
        .filter(|foot| match compare_with_tolerance(foot.1, low.1, PROJECTION_TARGET) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        });
    foot.unwrap_or(low)
}

/// Whether the distance of `p` from `s` over `uv` is known to have a local minimum at the place `q`: along u and v it
/// stands still, or falls only beyond a side of `uv` that `q` lies on, and over the directions in which it stands still
/// its Hessian is positive definite. False for a saddle and a maximum, and where the second order does not tell, e.g.
/// at a place where one of the directions has no speed.
///
/// # Cost
/// One evaluation with the second derivatives, no allocation.
fn is_minimum_at(s: &Surface, p: Vec3, q: Vec2, uv: Box2) -> bool {
    let at = s.derivatives(q.x, q.y, 2);
    let (slope, hessian) = at.squared_distance_derivatives(p);
    let speeds = [at.at(1, 0).length(), at.at(0, 1).length()];
    let mut is_held = [false; 2];
    for axis in 0..2 {
        let side = match classify(slope[axis], PROJECTION_TARGET * speeds[axis]) {
            Comparison::Within => continue,
            Comparison::Greater => uv.min,
            Comparison::Less => uv.max,
        };
        is_held[axis] = compare_exact(
            q.component(axis),
            side.component(axis),
            "a place against the side it is held on, which gives it the same number",
        ) == Ordering::Equal;
        if !is_held[axis] {
            return false;
        }
    }
    let is_positive = |x: f64| {
        compare_exact(
            x,
            0.0,
            "a minor of a Hessian as computed: a place where rounding hides a minimum is searched about without harm",
        ) == Ordering::Greater
    };
    let along = |axis: usize| is_held[axis] || is_positive(hessian[axis][axis]);
    let determinant = hessian[0][0] * hessian[1][1] - hessian[0][1] * hessian[1][0];
    along(0) && along(1) && (is_held[0] || is_held[1] || is_positive(determinant))
}

/// [`project_general`] where the nearest point lies within `reach` of `p`, none where it lies farther. The boxes of the
/// span areas hold the surface over `uv`: where none comes within the reach, no point of the surface does, which
/// needs no search. Otherwise the whole search runs, so the foot is that of [`project_general`] whatever the reach.
///
/// # Preconditions
/// `uv` is finite.
///
/// # Cost
/// The boxes of the span areas, and where one comes within the reach [`project_general`].
fn project_general_within(s: &Surface, p: Vec3, uv: Box2, reach: f64) -> Option<(Vec2, f64)> {
    General::new(s, uv).project_within(s, p, uv, reach)
}

/// The indices of the start values of a direction with `count` of them over `spans` spans that span `k` owns:
/// [`DISTANCE_SAMPLES`] from its start, the last span also its end.
fn owned_starts(count: usize, spans: usize, k: usize) -> std::ops::Range<usize> {
    let lo = k * DISTANCE_SAMPLES;
    let hi = if k + 1 == spans { count } else { lo + DISTANCE_SAMPLES };
    lo..hi.min(count)
}

/// The foot of `p` on a side of the rim of a range, the parameter line `line` at `side` (the u line at v = `side`
/// for [`ParameterAxis::U`]), by Newton in one unknown from `start`, bounded by [lo, hi] (`bounds`); empty where it
/// does not converge or the line does not move, and where `start` is an end of the bounds from which the distance
/// grows into the line (the slope of the squared distance points out of it beyond the target): the nearest point of
/// the line about the start is the start itself, which the projection has as a candidate already.
///
/// # Cost
/// A Newton solve in one unknown, no allocation.
fn side_foot(s: &Surface, p: Vec3, line: ParameterAxis, side: f64, start: f64, bounds: (f64, f64)) -> Option<Vec2> {
    let axis = line.index();
    let point = |x: f64| Vec2::new(side, side).with_component(axis, x);
    let q = point(start);
    let target = PROJECTION_TARGET * s.derivatives(q.x, q.y, 1).along(line).at(1).length();
    let along = |x: &[f64; 1]| {
        let q = point(x[0]);
        let (slope, curvature) = s.derivatives(q.x, q.y, 2).along(line).squared_distance_derivatives(p);
        ([slope], [[curvature]])
    };
    if compare_exact(
        target,
        0.0,
        "a target from a speed as computed: only 0 means the line does not move",
    ) != Ordering::Greater
    {
        return None;
    }
    let first = along(&[start]);
    // A start at an end of the line from which the distance grows into the line: the nearest point of the line
    // near it is that end, the start itself, a candidate already.
    let rises = |end: f64, inward: Comparison| {
        compare_exact(start, end, "a start value against an end of its line, both as given") == Ordering::Equal
            && classify(first.0[0], target) == inward
    };
    if rises(bounds.0, Comparison::Greater) || rises(bounds.1, Comparison::Less) {
        return None;
    }
    let [w] = Newton::minimize_from(along, first, [start], [bounds.0], [bounds.1], target).ok()?;
    Some(point(w))
}

/// True if a span area whose box lies at the distance `reach` from the point lies farther than the best candidate so
/// far, at the distance `best`: it holds no better candidate, and the visit stops. Exact: a box at the best distance
/// may hold a candidate that wins the tie by (u, v), so it is visited.
fn farther_than_best(reach: f64, best: f64) -> bool {
    compare_exact(
        reach,
        best,
        "the distance of a box against the best candidate: only a farther box holds no better one",
    ) == Ordering::Greater
}

/// The order of span areas as (distance of their box, index): nearest first, on equal distances by index, exactly, so
/// that the order of the visit does not depend on rounding.
fn nearer_area(x: (f64, usize), y: (f64, usize)) -> Ordering {
    compare_exact(
        x.0,
        y.0,
        "distances of boxes, sorted exactly with the index as the tie break",
    )
    .then(x.1.cmp(&y.1))
}

/// The span areas of a range by the boxes of the surface over them, to visit them nearest to a point first (see
/// [`General`]).
///
/// The first search over the areas takes them from a heap of all their distances, which costs a pass over the boxes
/// and a few steps for the areas it gives out; the tree of the boxes is built only for a second search, which then
/// finds its areas without a pass over all. A general projection that is asked once (the usual one) so pays no tree.
///
/// Invariant: `boxes` holds the box of every area. Once built, `tree` holds the finite, non-empty boxes of `boxes`,
/// `tree_areas` the area of each, `loose` the other areas ascending. Established by [`NearestAreas::new`].
struct NearestAreas {
    boxes: Vec<Box3>,
    searched: Cell<bool>,
    tree: OnceCell<AreaTree>,
}

/// The tree over the finite boxes of the areas of [`NearestAreas`] and the areas it cannot hold.
struct AreaTree {
    tree: BoxTree,
    tree_areas: Vec<usize>,
    loose: Vec<usize>,
}

/// An area waiting in the heap of the first search of [`NearestAreas`]: the distance of its box and its index, ordered
/// exactly by both ([`nearer_area`]).
struct Waiting {
    reach: f64,
    area: usize,
}

impl PartialEq for Waiting {
    fn eq(&self, other: &Waiting) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}

impl Eq for Waiting {}

impl PartialOrd for Waiting {
    fn partial_cmp(&self, other: &Waiting) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Waiting {
    fn cmp(&self, other: &Waiting) -> Ordering {
        nearer_area((self.reach, self.area), (other.reach, other.area))
    }
}

impl NearestAreas {
    /// The areas of the boxes `boxes`, one per area.
    ///
    /// # Cost
    /// None beyond keeping the boxes.
    fn new(boxes: Vec<Box3>) -> NearestAreas {
        NearestAreas {
            boxes,
            searched: Cell::new(false),
            tree: OnceCell::new(),
        }
    }

    /// The distance of the box of area `k` from `p`; 0 for an empty box.
    fn reach(&self, k: usize, p: Vec3) -> f64 {
        let bounds = &self.boxes[k];
        if bounds.is_empty() { 0.0 } else { bounds.distance_to(p) }
    }

    /// True if the box of an area comes within `reach` of `p` ([`NearestAreas::reach`]).
    ///
    /// # Cost
    /// A pass over the boxes up to the first within the reach.
    fn any_within(&self, p: Vec3, reach: f64) -> bool {
        (0..self.boxes.len()).any(|k| within_reach(self.reach(k, p), reach))
    }

    /// The areas as (distance of their box from `p`, area), nearest first, on equal distances by index; an empty box
    /// at distance 0.
    ///
    /// # Cost
    /// The first search: a pass over the boxes and O(log n) per area taken, one allocation of n entries. Every later
    /// one: that of [`BoxTree::nearest_first`] for the areas taken, and a sort of the areas the tree cannot hold; the
    /// first of them builds the tree, O(n log n).
    fn nearest_first(&self, p: Vec3) -> Box<dyn Iterator<Item = (f64, usize)> + '_> {
        if !self.searched.replace(true) {
            let mut waiting: BinaryHeap<Reverse<Waiting>> = (0..self.boxes.len())
                .map(|k| {
                    Reverse(Waiting {
                        reach: self.reach(k, p),
                        area: k,
                    })
                })
                .collect();
            return Box::new(std::iter::from_fn(move || {
                waiting.pop().map(|Reverse(w)| (w.reach, w.area))
            }));
        }
        let indexed = self.tree.get_or_init(|| {
            let (tree_areas, loose): (Vec<usize>, Vec<usize>) =
                (0..self.boxes.len()).partition(|&k| !self.boxes[k].is_empty() && self.boxes[k].is_finite());
            AreaTree {
                tree: BoxTree::new(tree_areas.iter().map(|&k| self.boxes[k]).collect()),
                tree_areas,
                loose,
            }
        });
        let mut loose: Vec<(f64, usize)> = indexed.loose.iter().map(|&k| (self.reach(k, p), k)).collect();
        loose.sort_by(|x, y| nearer_area(*x, *y));
        let mut loose = loose.into_iter().peekable();
        let mut near = indexed
            .tree
            .nearest_first(p)
            .map(move |i| {
                let k = indexed.tree_areas[i];
                (self.reach(k, p), k)
            })
            .peekable();
        Box::new(std::iter::from_fn(move || {
            let take_loose = match (loose.peek(), near.peek()) {
                (Some(x), Some(y)) => nearer_area(*x, *y).is_lt(),
                (Some(_), None) => true,
                (None, _) => false,
            };
            if take_loose { loose.next() } else { near.next() }
        }))
    }
}

/// A surface over a range prepared for many projections, as [`crate::curve_distance::PreparedCurve`] prepares a curve:
/// for the general projection its start values and the boxes of its span areas, computed once, so that the many
/// projections onto the same range (the probes of the intersection of a curve with the surface) do not compute them
/// again; the other types need nothing (a blend surface keeps the bounds of its spans with its fit,
/// [`pm_geometry::BlendSurface::nearest`]).
///
/// Invariant: [`OntoSurface::new`] prepares the general projection over the given range for the surfaces of
/// [`projects_generally`] and for sweeps. The probes of a curve against a sweep search the whole range.
///
/// # Cost
/// One box per span area for the general projection, no allocation otherwise.
pub(crate) struct OntoSurface<'s> {
    surface: &'s Surface,
    uv: Box2,
    general: Option<General>,
}

impl<'s> OntoSurface<'s> {
    /// `surface` over `uv`, prepared.
    ///
    /// # Preconditions
    /// Those of [`project`]. The range must also be finite for a sweep.
    pub(crate) fn new(surface: &'s Surface, uv: Box2) -> OntoSurface<'s> {
        assert!(!uv.is_empty(), "a projection needs a range, got the empty box");
        let general = match surface {
            Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => Some(General::new(surface, uv)),
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Blend(_)
            | Surface::Extrusion(_) => None,
        };
        OntoSurface { surface, uv, general }
    }

    /// The surface it projects onto.
    pub(crate) fn surface(&self) -> &'s Surface {
        self.surface
    }

    /// The range of the surface it projects onto.
    pub(crate) fn uv(&self) -> Box2 {
        self.uv
    }

    /// The projection of `point`, as [`project`] gives it except on a sweep, where it is [`project_general`].
    pub(crate) fn project(&self, point: Vec3) -> (Vec2, f64) {
        match &self.general {
            Some(general) => {
                Trace::count(Counter::Projections, 1);
                general.project(self.surface, point, self.uv)
            }
            None => project(self.surface, point, self.uv),
        }
    }
}

/// A surface over a range onto which many points are projected, as [`crate::PreparedCurve`] is a curve: each projection
/// gives what the one onto the surface gives ([`crate::GeometricAlgorithmsSurface::project_within`]), to the bit. On a
/// surface searched by its span areas over the range as given (NURBS, loft, guided loft, offset) the boxes of the areas
/// and the points at the start values are computed once for all of them, which is most of what a projection evaluates
/// there; every other type is asked anew.
///
/// Invariant: `general`, once a projection asked for it, prepares the general projection onto `surface` over `uv`, for
/// the surfaces of [`projects_generally`] only. Established by [`PreparedSurface::project_within`].
///
/// # Cost
/// Nothing until a projection asks; then on a surface searched by its span areas a box per area, and per area visited
/// its [`DISTANCE_SAMPLES`]² points.
///
/// # Examples
/// ```
/// use std::sync::Arc;
///
/// use pm_geometric_algorithms::{GeometricAlgorithmsSurface, PreparedSurface};
/// use pm_geometry::{KnotVector, NurbsSurface, Surface};
/// use pm_numerics::{Box2, Vec2, Vec3};
///
/// // A square with the side 4 whose one corner is raised by 1.
/// let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
/// let corners = [(0.0, 0.0, 0.0), (0.0, 4.0, 0.0), (4.0, 0.0, 0.0), (4.0, 4.0, 1.0)];
/// let corners = corners.map(|(x, y, z)| Vec3::new(x, y, z)).to_vec();
/// let patch = NurbsSurface::new(Arc::clone(&linear), linear, corners, Vec::new()).expect("a ruled patch");
/// let patch = Surface::Nurbs(Arc::new(patch));
/// let range = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
/// let prepared = PreparedSurface::new(&patch, range);
/// for point in [Vec3::new(1.0, 1.0, 3.0), Vec3::new(3.0, 2.0, 4.0)] {
///     assert_eq!(prepared.project_within(point, 10.0), Some(patch.project(point, range)));
///     assert_eq!(prepared.project_within(point, 1.0), None);
/// }
/// ```
pub struct PreparedSurface<'s> {
    surface: &'s Surface,
    uv: Box2,
    general: OnceCell<General>,
}

impl<'s> PreparedSurface<'s> {
    /// `surface` over `uv` for the projection of many points.
    ///
    /// # Parameters
    /// - `surface`: the surface to project onto.
    /// - `uv`: the range of it the feet lie in.
    ///
    /// # Returns
    /// The prepared surface, with nothing computed yet.
    ///
    /// # Preconditions
    /// Those of [`crate::GeometricAlgorithmsSurface::project`] for the range; that it is finite where the surface needs
    /// that is checked by the first projection.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::PreparedSurface;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let square = PreparedSurface::new(&plane, Box2::new(Vec2::ZERO, Vec2::new(4.0, 4.0)));
    /// // Beyond a side of the square the foot lies on that side.
    /// assert_eq!(square.project_within(Vec3::new(5.0, 1.0, 0.0), 2.0), Some((Vec2::new(4.0, 1.0), 1.0)));
    /// ```
    pub fn new(surface: &'s Surface, uv: Box2) -> PreparedSurface<'s> {
        assert!(!uv.is_empty(), "a projection needs a range, got the empty box");
        PreparedSurface {
            surface,
            uv,
            general: OnceCell::new(),
        }
    }

    /// The nearest point of the surface over the range to `point` where it lies within `reach`, as
    /// [`crate::GeometricAlgorithmsSurface::project_within`] gives it.
    ///
    /// # Parameters
    /// - `point`: the point, in the coordinates of the surface.
    /// - `reach`: the largest distance that counts, in model units; a point exactly at it counts.
    ///
    /// # Returns
    /// ((u, v), distance), none where the distance is larger than `reach`.
    ///
    /// # Preconditions
    /// Those of [`crate::GeometricAlgorithmsSurface::project_within`].
    ///
    /// # Cost
    /// That of [`crate::GeometricAlgorithmsSurface::project_within`], on a surface searched by its span areas less
    /// the boxes and the points a projection before it computed: usually a Newton solve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::PreparedSurface;
    /// use pm_geometry::{Cylinder, Frame, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let mantle = Surface::Cylinder(Cylinder::new(frame, 1.0));
    /// let half = PreparedSurface::new(&mantle, Box2::new(Vec2::ZERO, Vec2::new(std::f64::consts::PI, 2.0)));
    /// let outside = Vec3::new(3.0, 0.0, 1.0);
    /// assert_eq!(half.project_within(outside, 2.5), Some((Vec2::new(0.0, 1.0), 2.0)));
    /// assert_eq!(half.project_within(outside, 1.5), None);
    /// ```
    pub fn project_within(&self, point: Vec3, reach: f64) -> Option<(Vec2, f64)> {
        if !projects_generally(self.surface) {
            return project_within(self.surface, point, self.uv, reach);
        }
        assert!(!reach.is_nan(), "a reach to project within is a number");
        Trace::count(Counter::Projections, 1);
        let general = self.general.get_or_init(|| General::new(self.surface, self.uv));
        general.project_within(self.surface, point, self.uv, reach)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use pm_geometry::{Cone, Curve, Cylinder, Ellipse, Frame, Plane, Sphere, Torus};

    use super::*;
    use pm_trace::{TraceLevel, monotonic_clock};

    use crate::surface_test_support::{growing_blend, rim_blend};

    fn frame() -> Frame {
        Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel")
    }

    fn points() -> Vec<Vec3> {
        let mut points = Vec::new();
        for i in 0..5 {
            for j in 0..4 {
                for k in 0..3 {
                    let (x, y, z) = (i as f64 - 2.0, j as f64 - 1.5, k as f64 - 1.0);
                    points.push(Vec3::new(x * 1.7 + 0.5, y * 1.9 + 1.0, z * 2.3 - 1.0));
                }
            }
        }
        points
    }

    fn compare(surface: &Surface, regions: &[Box2]) {
        for &region in regions {
            for p in points() {
                let (uv, d) = project(surface, p, region);
                let (uvg, dg) = project_general(surface, p, region);
                assert!(region.contains(uv), "{uv:?} lies outside {region:?}");
                assert!(
                    (d - dg).abs() < 1e-7,
                    "{p:?} over {region:?}: {d} at {uv:?} against {dg} at {uvg:?}"
                );
            }
        }
    }

    fn b(u0: f64, u1: f64, v0: f64, v1: f64) -> Box2 {
        Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
    }

    #[test]
    fn the_plane_in_closed_form_matches_the_general_way() {
        compare(
            &Surface::Plane(Plane::new(frame())),
            &[b(-1.0, 1.0, -0.5, 2.0), b(-5.0, 5.0, -5.0, 5.0)],
        );
    }

    #[test]
    fn the_cylinder_in_closed_form_matches_the_general_way() {
        let s = Surface::Cylinder(Cylinder::new(frame(), 1.5));
        compare(
            &s,
            &[b(0.0, TAU, -1.0, 1.0), b(0.5, 2.0, -0.5, 2.0), b(-3.0, -2.0, 0.0, 0.1)],
        );
    }

    #[test]
    fn the_cone_in_closed_form_matches_the_general_way() {
        let cone = Cone::new(frame(), 1.0, 0.5);
        let s = Surface::Cone(cone);
        let apex = cone.apex_v();
        compare(
            &s,
            &[b(0.0, TAU, apex, 2.0), b(0.5, 2.0, -0.5, 2.0), b(3.0, 4.0, apex, 0.0)],
        );
    }

    #[test]
    fn the_sphere_in_closed_form_matches_the_general_way() {
        let s = Surface::Sphere(Sphere::new(frame(), 1.5));
        compare(
            &s,
            &[
                b(0.0, TAU, -FRAC_PI_2, FRAC_PI_2),
                b(0.5, 2.0, -0.5, 1.0),
                b(-3.0, -2.0, 1.0, 1.5),
            ],
        );
    }

    #[test]
    fn the_torus_in_closed_form_matches_the_general_way() {
        let ring = Surface::Torus(Torus::new(frame(), 2.0, 0.7));
        compare(
            &ring,
            &[b(0.0, TAU, 0.0, TAU), b(0.5, 2.0, -0.5, 1.0), b(-3.0, -2.0, 2.0, 4.0)],
        );
        let apple = Torus::new(frame(), 0.5, 1.5);
        let end = apple.spindle_end();
        compare(
            &Surface::Torus(apple),
            &[b(0.0, TAU, -end, end), b(0.5, 2.0, -0.5, 1.0)],
        );
        let lemon = Torus::new(frame(), -0.5, 1.5);
        let end = lemon.spindle_end();
        compare(&Surface::Torus(lemon), &[b(0.0, TAU, -end, end), b(0.5, 2.0, 0.0, end)]);
    }

    #[test]
    fn repeated_projections_share_the_grid_and_give_the_same_feet_as_individual_projections() {
        let range = b(0.0, 1.0, 0.0, 1.0);
        let linear =
            std::sync::Arc::new(pm_geometry::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        let corners = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 3.0, 0.5),
            Vec3::new(4.0, 0.0, -0.5),
            Vec3::new(4.0, 3.0, 0.0),
        ];
        let patch = pm_geometry::NurbsSurface::new(std::sync::Arc::clone(&linear), linear, corners, Vec::new())
            .expect("a ruled patch");
        let nurbs = Surface::Nurbs(std::sync::Arc::new(patch));
        let plane = Surface::Plane(Plane::new(frame()));
        // The patch uses the general grid, the plane its inverse and a sweep its cross sections.
        for (surface, uv, general) in [(nurbs, range, true), (plane, range, false)]
            .into_iter()
            .chain(sweeps().into_iter().map(|(s, uv)| (s, uv, false)))
        {
            let prepared = OnceCell::new();
            for p in points() {
                let foot = project_repeatedly(&surface, p, uv, &prepared);
                assert_eq!(foot, project(&surface, p, uv), "{surface} at {p:?}");
                assert_eq!(prepared.get().is_some(), general, "{surface}");
            }
        }
    }

    /// A quarter of a cylinder about z as a general surface, one of a kind projected in closed form, an extrusion and the
    /// sweeps, each over a range.
    fn projected_surfaces() -> Vec<(Surface, Box2)> {
        let linear =
            std::sync::Arc::new(pm_geometry::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        let corners = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 3.0, 0.5),
            Vec3::new(4.0, 0.0, -0.5),
            Vec3::new(4.0, 3.0, 0.0),
        ];
        let patch = pm_geometry::NurbsSurface::new(std::sync::Arc::clone(&linear), linear, corners, Vec::new())
            .expect("a ruled patch");
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        let extrusion = ExtrusionSurface::new(ellipse, frame().z());
        let blend = rim_blend();
        let on_blend = blend.domain(b(0.0, 1.0, -PI, PI)).range;
        [
            (Surface::Nurbs(std::sync::Arc::new(patch)), b(0.0, 1.0, 0.0, 1.0)),
            (Surface::Plane(Plane::new(frame())), b(-1.0, 1.0, -0.5, 2.0)),
            (Surface::Cylinder(Cylinder::new(frame(), 1.5)), b(0.5, 2.0, -0.5, 2.0)),
            (
                Surface::Extrusion(std::sync::Arc::new(extrusion)),
                b(0.0, 2.0, -1.0, 1.0),
            ),
            (blend, on_blend),
        ]
        .into_iter()
        .chain(sweeps())
        .collect()
    }

    #[test]
    fn a_projection_within_a_reach_is_the_projection_wherever_that_lies_within_it() {
        for (surface, uv) in projected_surfaces() {
            for p in points() {
                let whole = project(&surface, p, uv);
                let distance = whole.1;
                // At the distance itself, the next number below it, and well to either side.
                let below = f64::from_bits(distance.to_bits() - 1);
                for reach in [0.0, 0.5 * distance, below, distance, 2.0 * distance, f64::INFINITY] {
                    let expected = (distance <= reach).then_some(whole);
                    assert_eq!(
                        project_within(&surface, p, uv, reach),
                        expected,
                        "{surface} at {p:?} within {reach}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_prepared_surface_projects_to_the_bit_as_the_surface_and_evaluates_its_start_values_once() {
        for (surface, uv) in projected_surfaces() {
            let prepared = PreparedSurface::new(&surface, uv);
            for p in points() {
                let (_, distance) = project(&surface, p, uv);
                for reach in [0.5 * distance, distance, f64::INFINITY] {
                    assert_eq!(
                        prepared.project_within(p, reach),
                        project_within(&surface, p, uv, reach),
                        "{surface} at {p:?} within {reach}"
                    );
                }
            }
        }
        // The second point near the first finds the points of the grid there.
        let (surface, uv) = projected_surfaces().swap_remove(0);
        let prepared = PreparedSurface::new(&surface, uv);
        let evaluations = |x: f64| {
            let (_, record) = Trace::record(TraceLevel::Spans, "Test 1".to_string(), monotonic_clock, || {
                prepared.project_within(Vec3::new(x, 1.5, 1.0), f64::INFINITY)
            });
            record.expect("recorded").counters.get(Counter::SurfaceEvaluations)
        };
        let (first, second) = (evaluations(2.0), evaluations(2.1));
        assert!(
            second + (DISTANCE_SAMPLES * DISTANCE_SAMPLES) as u64 <= first,
            "{first} and {second}"
        );
    }

    #[test]
    fn a_point_beyond_the_reach_of_every_box_costs_no_evaluation_of_a_general_surface() {
        let (surface, uv) = projected_surfaces().swap_remove(0);
        let evaluations = |reach: f64| {
            let (_, record) = Trace::record(TraceLevel::Spans, "Test 1".to_string(), monotonic_clock, || {
                project_within(&surface, Vec3::new(2.0, 1.5, 9.0), uv, reach)
            });
            record.expect("recorded").counters.get(Counter::SurfaceEvaluations)
        };
        assert_eq!(evaluations(5.0), 0);
        assert!(evaluations(10.0) > 0);
    }

    #[test]
    fn the_areas_come_nearest_first_on_every_search_and_the_tree_is_built_for_the_second() {
        // Boxes of every kind: near and far, two at one distance (ordered by index), an empty one (distance 0), a
        // half-unbounded one (which the tree cannot hold) and one that holds the point.
        let boxes = vec![
            Box3::new(Vec3::new(5.0, 0.0, 0.0), Vec3::new(6.0, 1.0, 1.0)),
            Box3::new(Vec3::new(-6.0, 0.0, 0.0), Vec3::new(-5.0, 1.0, 1.0)),
            Box3::empty(),
            Box3::new(Vec3::new(-1.0, -1.0, 9.0), Vec3::new(f64::INFINITY, 1.0, 10.0)),
            Box3::new(Vec3::new(-0.5, -0.5, -0.5), Vec3::new(0.5, 0.5, 0.5)),
            Box3::new(Vec3::new(0.0, 3.0, 0.0), Vec3::new(1.0, 4.0, 1.0)),
            Box3::new(Vec3::new(0.0, 0.0, -4.0), Vec3::new(1.0, 1.0, -3.0)),
            Box3::new(Vec3::new(-2.0, -2.0, 4.0), Vec3::new(2.0, 2.0, 5.0)),
        ];
        let p = Vec3::ZERO;
        let mut expected: Vec<(f64, usize)> = boxes
            .iter()
            .enumerate()
            .map(|(k, b)| (if b.is_empty() { 0.0 } else { b.distance_to(p) }, k))
            .collect();
        expected.sort_by(|x, y| nearer_area(*x, *y));
        let areas = NearestAreas::new(boxes);
        assert_eq!(areas.nearest_first(p).collect::<Vec<_>>(), expected, "the first search");
        assert!(areas.tree.get().is_none(), "a single search builds no tree");
        assert_eq!(
            areas.nearest_first(p).collect::<Vec<_>>(),
            expected,
            "the second search"
        );
        assert!(areas.tree.get().is_some(), "the second search builds the tree");
        let q = Vec3::new(3.0, -2.0, 7.0);
        let mut expected: Vec<(f64, usize)> = (0..areas.boxes.len()).map(|k| (areas.reach(k, q), k)).collect();
        expected.sort_by(|x, y| nearer_area(*x, *y));
        assert_eq!(
            areas.nearest_first(q).collect::<Vec<_>>(),
            expected,
            "another point, by the tree"
        );
    }

    #[test]
    fn the_distances_of_an_area_and_its_ring_are_those_of_the_points_at_its_start_values() {
        // A cylinder over three quarters of a turn: three areas in u, one in v.
        let surface = Surface::Cylinder(Cylinder::new(frame(), 1.5));
        let range = b(0.0, 3.0 * FRAC_PI_2, -1.0, 2.0);
        let general = General::new(&surface, range);
        assert_eq!(general.spans, [3, 1]);
        let p = Vec3::new(0.3, -2.0, 1.1);
        for a in 0..3 {
            let (is, js) = (general.owned(0, a), general.owned(1, 0));
            let at = AreaDistances::new(&general, &surface, p, (&is, &js));
            // Every start value of the area and the ring of neighbours around it.
            for i in is.start.saturating_sub(1)..=(is.end).min(general.starts[0].len() - 1) {
                for j in 0..general.starts[1].len() {
                    let expected = p.dist(surface.eval(general.starts[0][i], general.starts[1][j]));
                    assert_eq!(at.at(i, j), expected, "area {a}, start value ({i}, {j})");
                    assert_eq!(at.at(i, j), expected, "again");
                }
            }
        }
    }

    #[test]
    fn an_unbounded_range_projects_in_closed_form() {
        let s = Surface::Cylinder(Cylinder::new(frame(), 1.5));
        let p = frame().global(Vec3::new(3.0, 0.0, 7.0));
        let (uv, d) = project(&s, p, b(-PI, PI, f64::NEG_INFINITY, f64::INFINITY));
        assert!((uv - Vec2::new(0.0, 7.0)).length() < 1e-12);
        assert!((d - 1.5).abs() < 1e-12);
        let (uv, _) = project(&s, p, b(-PI, PI, f64::NEG_INFINITY, 2.0));
        assert_eq!(uv.y, 2.0);
    }

    #[test]
    fn a_nurbs_cylinder_projects_as_the_cylinder() {
        // The general way on a NURBS surface against the closed form of the cylinder it is: a quarter of the cylinder
        // of radius 2 about z, z from 0 to 3, rational and quadratic in u, and the same quarter of the analytic one.
        let clamped = |degree: usize| {
            let mut knots = vec![0.0; degree + 1];
            knots.extend(std::iter::repeat_n(1.0, degree + 1));
            std::sync::Arc::new(pm_geometry::KnotVector::new(degree, knots, false).expect("valid knots"))
        };
        let arc = [
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ];
        let (mut points, mut weights) = (Vec::new(), Vec::new());
        for (i, p) in arc.iter().enumerate() {
            for z in [0.0, 3.0] {
                points.push(*p + Vec3::new(0.0, 0.0, z));
                weights.push(if i == 1 { std::f64::consts::FRAC_1_SQRT_2 } else { 1.0 });
            }
        }
        let nurbs = pm_geometry::NurbsSurface::new(clamped(2), clamped(1), points, weights).expect("regular");
        let nurbs = Surface::Nurbs(std::sync::Arc::new(nurbs));
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(axis, 2.0));
        let onto = OntoSurface::new(&nurbs, b(0.0, 1.0, 0.0, 1.0));
        for p in points_around() {
            let (uv, d) = project(&nurbs, p, b(0.0, 1.0, 0.0, 1.0));
            let (_, expected) = project(&cylinder, p, b(0.0, FRAC_PI_2, 0.0, 3.0));
            assert!((d - expected).abs() < 1e-9, "{p:?}: {d} at {uv:?} against {expected}");
            assert_eq!(onto.project(p), (uv, d), "prepared once, the same at {p:?}");
        }
    }

    #[test]
    fn a_foot_on_a_side_is_not_sought_from_an_end_where_the_distance_grows_into_the_side() {
        // The flat patch over [0, 4] × [0, 3] in z = 0, its side v = 0 along x. A point beyond x = 0 is nearest to the
        // end u = 0 of the side: from there the distance grows into it, and no Newton runs; from the other end Newton
        // runs to the end u = 0, where the slope points out of the side but does not vanish.
        let linear =
            std::sync::Arc::new(pm_geometry::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        let corners = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 3.0, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
            Vec3::new(4.0, 3.0, 0.0),
        ];
        let patch = pm_geometry::NurbsSurface::new(std::sync::Arc::clone(&linear), linear, corners, Vec::new())
            .expect("a plane");
        let s = Surface::Nurbs(std::sync::Arc::new(patch));
        let beyond = Vec3::new(-1.0, -0.5, 0.2);
        assert_eq!(side_foot(&s, beyond, ParameterAxis::U, 0.0, 0.0, (0.0, 1.0)), None);
        let inside = Vec3::new(1.0, -0.5, 0.2);
        let foot = side_foot(&s, inside, ParameterAxis::U, 0.0, 1.0, (0.0, 1.0)).expect("a foot inside the side");
        assert!((foot.x - 0.25).abs() < 1e-9 && foot.y == 0.0, "{foot:?}");
        // The projection takes the corner all the same.
        let (uv, d) = project(&s, beyond, b(0.0, 1.0, 0.0, 1.0));
        assert!(
            uv.x.abs() < 1e-12 && uv.y.abs() < 1e-12 && (d - beyond.length()).abs() < 1e-12,
            "{uv:?} {d}"
        );
    }

    /// Points around the quarter of the cylinder of radius 2 about z between the x and the y axis, z from 0 to 3:
    /// inside and outside, beyond its ends and its rims.
    fn points_around() -> Vec<Vec3> {
        let mut points = Vec::new();
        for i in -1..=5 {
            for r in [0.5, 1.9, 2.0, 3.5] {
                for z in [-1.0, 0.0, 1.3, 3.0, 4.5] {
                    let (sin, cos) = pm_numerics::sin_cos(i as f64 * 0.4);
                    points.push(Vec3::new(r * cos, r * sin, z));
                }
            }
        }
        points
    }

    /// The points of the tests of a blend surface: around and on its band at u, near its supports and far off.
    fn points_near_a_blend(blend: &Surface, us: &[f64]) -> Vec<Vec3> {
        let mut points = Vec::new();
        for &u in us {
            for v in [-2.8, -1.0, 0.0, 0.6, 2.0] {
                let on = blend.eval(u, v);
                let n = blend.normal(u, v);
                for offset in [0.0, 0.3, -0.7, 2.5, -6.0] {
                    points.push(on + n * offset + Vec3::new(0.4, -0.2, 0.1) * offset.abs());
                }
            }
        }
        points.push(Vec3::new(40.0, -30.0, 25.0));
        points
    }

    #[test]
    fn a_blend_surface_closed_in_v_projects_as_the_general_way() {
        // Closed in v and searched in u against the grid in u and v of the general way: the same distance, the foot in
        // the range; prepared once, the same. The ranges: the band, beyond the edge into the continuation, a part
        // of the turn (the foot often at its rim), a little patch, and more than a turn in v.
        let cases = [
            (
                growing_blend(),
                vec![
                    b(0.0, 10.0, -PI, PI),
                    b(-3.0, 13.0, -PI, PI),
                    b(2.0, 6.0, -0.5, 0.8),
                    b(4.0, 4.5, 0.0, 0.3),
                ],
                vec![-2.0, 0.0, 3.3, 7.9, 10.0, 12.5],
            ),
            (
                rim_blend(),
                vec![b(0.5, 2.0, -PI, PI), b(0.0, 2.6, -4.0, 4.0), b(0.9, 1.4, -1.5, -0.2)],
                vec![0.2, 0.5, 1.1, 2.0, 2.4],
            ),
        ];
        for (blend, regions, us) in cases {
            for region in regions {
                let onto = OntoSurface::new(&blend, region);
                for p in points_near_a_blend(&blend, &us) {
                    let (uv, d) = project(&blend, p, region);
                    let (uvg, dg) = project_general(&blend, p, region);
                    assert!(region.contains(uv), "{uv:?} lies outside {region:?}");
                    assert!(
                        (p.dist(blend.eval(uv.x, uv.y)) - d).abs() < 1e-12,
                        "the distance at the foot"
                    );
                    assert!(
                        (d - dg).abs() < 1e-7,
                        "{p:?} over {region:?}: {d} at {uv:?} against {dg} at {uvg:?}"
                    );
                    assert_eq!(onto.project(p), (uv, d), "prepared once, the same at {p:?}");
                }
            }
        }
    }

    /// The rule of [`lying_at`] without asking the predicates only where they matter: every point is counted or not,
    /// then a counted point farther than `tol` makes it apart, otherwise the first counted one is the answer.
    fn lying_by_all(
        surface: &Surface,
        (other, other_uv): (&Surface, Box2),
        points: &[Vec2],
        (inside, inside_other): (impl Fn(Vec2) -> bool, impl Fn(Vec2) -> bool),
        tol: f64,
    ) -> Lying {
        let counted: Vec<(Vec2, Vec2, f64)> = points
            .iter()
            .filter(|&&at| inside(at))
            .map(|&at| {
                let (foot, d) = project(other, surface.eval(at.x, at.y), other_uv);
                (at, foot, d)
            })
            .filter(|&(_, foot, _)| inside_other(foot))
            .collect();
        if counted.iter().any(|&(_, _, d)| d > tol) {
            return Lying::Apart;
        }
        counted
            .first()
            .map_or(Lying::NoCommonPoint, |&(p, q, _)| Lying::On(p, q))
    }

    /// [`lying_at`] measuring every counted point.
    fn lying_over(
        surface: &Surface,
        other: (&Surface, Box2),
        points: impl IntoIterator<Item = Vec2>,
        predicates: (impl Fn(Vec2) -> bool, impl Fn(Vec2) -> bool),
        tol: f64,
    ) -> Lying {
        lying_at(surface, other, points, predicates, tol, Verify::EveryPoint)
    }

    /// The plane through `origin` with the normal `normal`.
    fn flat(origin: Vec3, normal: Vec3) -> Surface {
        Surface::Plane(Plane::new(Frame::new(origin, normal, Vec3::X).expect("not parallel")))
    }

    #[test]
    fn the_samples_of_a_surface_run_over_u_then_v_with_the_ends() {
        let plane = flat(Vec3::ZERO, Vec3::Z);
        let points = sample_points(&plane, b(-1.0, 1.0, 0.0, 4.0));
        // A plane is one span in each direction.
        let per_direction = DISTANCE_SAMPLES + 1;
        assert_eq!(points.len(), per_direction * per_direction);
        assert_eq!(points[0], Vec2::new(-1.0, 0.0));
        assert_eq!(points[per_direction - 1], Vec2::new(-1.0, 4.0));
        assert_eq!(*points.last().expect("not empty"), Vec2::new(1.0, 4.0));
        assert!(
            points
                .windows(2)
                .all(|w| w[0].x < w[1].x || (w[0].x == w[1].x && w[0].y < w[1].y))
        );
    }

    #[test]
    fn a_surface_lies_on_another_within_the_tolerance_over_the_points_counted() {
        let plane = flat(Vec3::ZERO, Vec3::Z);
        let uv = b(-1.0, 1.0, -1.0, 1.0);
        let points = sample_points(&plane, uv);
        let tol = 1e-6;
        let all = |_: Vec2| true;
        // Within the tolerance: the first point counted.
        let near = flat(Vec3::new(0.0, 0.0, 0.5 * tol), Vec3::Z);
        assert_eq!(
            lying_over(&plane, (&near, uv), points.iter().copied(), (all, all), tol),
            Lying::On(points[0], points[0])
        );
        // A tilted plane is apart at the first point already, and, counting only the middle, within.
        let tilted = flat(Vec3::ZERO, Vec3::new(0.0, 0.1, 1.0));
        assert_eq!(
            lying_over(&plane, (&tilted, uv), points.iter().copied(), (all, all), tol),
            Lying::Apart
        );
        let middle = |p: Vec2| p.length() <= 1e-3;
        assert_eq!(
            lying_over(&plane, (&tilted, uv), points.iter().copied(), (middle, all), tol),
            Lying::On(Vec2::ZERO, Vec2::ZERO)
        );
        // Counting nothing, on either side.
        let nothing = |_: Vec2| false;
        for lying in [
            lying_over(&plane, (&near, uv), points.iter().copied(), (nothing, all), tol),
            lying_over(&plane, (&near, uv), points.iter().copied(), (all, nothing), tol),
        ] {
            assert_eq!(lying, Lying::NoCommonPoint);
        }
        // Apart only by a counted point after the first: the planes cross in the line of the first points (v = 0).
        let crossing = flat(Vec3::ZERO, Vec3::new(0.0, 1e-3, 1.0));
        let line_first = [Vec2::new(0.0, 0.0), Vec2::new(0.5, 0.0), Vec2::new(0.0, 0.5)];
        assert_eq!(
            lying_over(&plane, (&crossing, uv), line_first, (all, all), tol),
            Lying::Apart
        );
        assert_eq!(
            lying_over(
                &plane,
                (&crossing, uv),
                line_first[..2].iter().copied(),
                (all, all),
                tol
            ),
            Lying::On(line_first[0], line_first[0])
        );
    }

    #[test]
    fn the_first_counted_point_ends_the_search_for_surfaces_known_to_be_one() {
        // Equal definitions: the first counted point ends the search, and it is the one every point counted gives.
        let plane = flat(Vec3::ZERO, Vec3::Z);
        let uv = b(-1.0, 1.0, -1.0, 1.0);
        let points = sample_points(&plane, uv);
        let all = |_: Vec2| true;
        let first = lying_at(
            &plane,
            (&plane, uv),
            points.iter().copied(),
            (all, all),
            1e-6,
            Verify::FirstCounted,
        );
        assert_eq!(
            first,
            lying_over(&plane, (&plane, uv), points.iter().copied(), (all, all), 1e-6)
        );
        // It asks nothing of the points after the first.
        let asked = std::cell::Cell::new(0_usize);
        let counted = |_: Vec2| {
            asked.set(asked.get() + 1);
            true
        };
        let lying = lying_at(
            &plane,
            (&plane, uv),
            points.iter().copied(),
            (counted, counted),
            1e-6,
            Verify::FirstCounted,
        );
        assert_eq!(lying, Lying::On(points[0], points[0]));
        assert_eq!(asked.get(), 2, "the first point and its foot, nothing after");
        // Counted points farther away make no difference to it, as they would to the measure of every point: the
        // planes cross in the line of the first point.
        let tilted = flat(Vec3::ZERO, Vec3::new(0.0, 0.1, 1.0));
        let along_then_away = [Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0)];
        let first_only = lying_at(
            &plane,
            (&tilted, uv),
            along_then_away,
            (all, all),
            1e-6,
            Verify::FirstCounted,
        );
        assert_eq!(first_only, Lying::On(along_then_away[0], along_then_away[0]));
        assert_eq!(
            lying_over(&plane, (&tilted, uv), along_then_away, (all, all), 1e-6),
            Lying::Apart
        );
    }

    #[test]
    fn asking_the_predicates_only_where_they_matter_answers_as_counting_every_point() {
        // Planes through each other, a cylinder against a wider one and a sphere against itself, counted in parts of
        // their ranges: the answers with the predicates asked where needed are those of counting every point.
        let uv = b(-2.0, 2.0, -2.0, 2.0);
        let turn = b(0.0, TAU, -2.0, 2.0);
        let cylinder = |r: f64| Surface::Cylinder(Cylinder::new(frame(), r));
        let sphere = Surface::Sphere(Sphere::new(frame(), 2.0));
        let latitude = b(0.0, TAU, -1.5, 1.5);
        let pairs = [
            (flat(Vec3::ZERO, Vec3::Z), flat(Vec3::ZERO, Vec3::Z), uv, uv),
            (
                flat(Vec3::ZERO, Vec3::Z),
                flat(Vec3::ZERO, Vec3::new(0.0, 0.2, 1.0)),
                uv,
                uv,
            ),
            (
                flat(Vec3::ZERO, Vec3::Z),
                flat(Vec3::new(1.0, 0.0, 0.0), Vec3::Z),
                uv,
                b(-1.0, 0.5, -1.0, 1.0),
            ),
            (cylinder(1.5), cylinder(1.5), turn, turn),
            (cylinder(1.5), cylinder(1.6), turn, turn),
            (sphere.clone(), sphere, latitude, b(1.0, 4.0, -1.0, 1.0)),
        ];
        let predicates: [fn(Vec2) -> bool; 4] = [|_| true, |_| false, |p| p.x > 0.7, |p| p.y > 0.0 && p.x < 2.0];
        for (s, other, range, other_range) in &pairs {
            let points = sample_points(s, *range);
            for inside in predicates {
                for inside_other in predicates {
                    let found = lying_over(
                        s,
                        (other, *other_range),
                        points.iter().copied(),
                        (inside, inside_other),
                        1e-6,
                    );
                    let expected = lying_by_all(s, (other, *other_range), &points, (inside, inside_other), 1e-6);
                    assert_eq!(found, expected, "{s:?} against {other:?}");
                }
            }
        }
    }

    #[test]
    fn once_a_counted_point_is_found_the_predicates_are_asked_only_beyond_the_tolerance() {
        let plane = flat(Vec3::ZERO, Vec3::Z);
        let uv = b(-1.0, 1.0, -1.0, 1.0);
        let points = sample_points(&plane, uv);
        let asked = std::cell::Cell::new((0_usize, 0_usize));
        let inside = |_: Vec2| {
            asked.set((asked.get().0 + 1, asked.get().1));
            true
        };
        let inside_other = |_: Vec2| {
            asked.set((asked.get().0, asked.get().1 + 1));
            true
        };
        let lying = lying_over(&plane, (&plane, uv), points, (inside, inside_other), 1e-6);
        assert_eq!(lying, Lying::On(Vec2::new(-1.0, -1.0), Vec2::new(-1.0, -1.0)));
        assert_eq!(asked.get(), (1, 1), "every further point lies on the other plane");
    }

    #[test]
    fn the_extrusion_projects_by_the_general_way_also_unbounded() {
        let d = Vec3::new(0.3, 0.1, 1.0).normalized().expect("not zero");
        let e = ExtrusionSurface::new(Curve::Ellipse(Ellipse::new(frame(), 2.0, 1.0)), d);
        let s = Surface::Extrusion(std::sync::Arc::new(e));
        for p in points() {
            let (uv, dist) = project(
                &s,
                p,
                b(f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY),
            );
            assert!((p.dist(s.eval(uv.x, uv.y)) - dist).abs() < 1e-12);
            for i in 0..40 {
                for j in -20..=20 {
                    let q = s.eval(TAU * i as f64 / 40.0, j as f64 * 0.5);
                    assert!(dist <= p.dist(q) + 1e-9);
                }
            }
        }
    }

    /// Sweeps of a circle of radius 0.5 off the spine, and of a line across it, along a line, a circle and an ellipse,
    /// without and with twist, and twisted by whole turns along the circle; last, along a helix about its axis (see
    /// [`helix_sweeps`]).
    fn sweeps() -> Vec<(Surface, Box2)> {
        use pm_geometry::{Circle, Line, SweepSurface, Twist};
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(-6.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
            6.0,
        ));
        let ellipse = Curve::Ellipse(Ellipse::new(
            Frame::new(Vec3::new(-6.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
            6.0,
            4.0,
        ));
        // In the plane y = 0, across every spine at v = 0 (each starts at the origin along y).
        let round = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.3, 0.0, 0.2), Vec3::Y, Vec3::X).expect("not parallel"),
            0.5,
        ));
        let across = Curve::Line(Line::new(Vec3::new(-1.0, 0.0, -1.0), Vec3::Z));
        let mut out = Vec::new();
        for (spine, v1) in [(line, 8.0), (circle, 2.5), (ellipse, 1.2)] {
            let at = 0.0;
            for twist in [Twist::Rate(0.0), Twist::Rate(0.3)] {
                for (profile, u) in [(round.clone(), (0.0, TAU)), (across.clone(), (0.0, 2.0))] {
                    let sweep = SweepSurface::new(profile, spine.clone(), Vec3::Z, at, twist);
                    out.push((Surface::Sweep(std::sync::Arc::new(sweep)), b(u.0, u.1, 0.0, v1)));
                }
            }
        }
        let whole = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(-6.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
            6.0,
        ));
        let band = SweepSurface::new(
            round.clone(),
            whole.clone(),
            Vec3::Z,
            0.0,
            Twist::Turns { turns: 1, runs: 2 },
        );
        out.push((Surface::Sweep(std::sync::Arc::new(band)), b(0.0, TAU, 0.0, 2.0 * TAU)));
        let turned = SweepSurface::new(round, whole, Vec3::Z, 0.0, Twist::Turns { turns: 1, runs: 1 });
        out.push((Surface::Sweep(std::sync::Arc::new(turned)), b(0.0, TAU, 0.0, TAU)));
        out.extend(helix_sweeps());
        out
    }

    /// Sweeps along a helix of radius 2 about the line x = −2 along z, rising 6 per turn, two turns over its parameter
    /// [0, 1], which starts at the origin, with the direction along its axis (a screw motion): of a circle of radius 0.5
    /// off the helix and of a line beside it, both across it at its start, over four turns, of which the feet of a point
    /// near the surface lie on fewer ([`pm_geometry::SurfaceCurve::feet_range`]).
    fn helix_sweeps() -> Vec<(Surface, Box2)> {
        use pm_geometry::{Circle, Line, SurfaceCurve, SweepSurface, Twist};
        let axis = Frame::new(Vec3::new(-2.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
        let helix = Curve::Surface(std::sync::Arc::new(SurfaceCurve::helix(
            &axis, 2.0, 12.0, 2.0, false, 0.0,
        )));
        let across = helix.derivative(0.0).normalized().expect("a helix has a tangent");
        let round = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.3, 0.0, 0.0), across, Vec3::X).expect("not parallel"),
            0.5,
        ));
        let beside = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::X.cross(across)));
        [(round, (0.0, TAU)), (beside, (-1.0, 1.0))]
            .into_iter()
            .map(|(profile, (u0, u1))| {
                let sweep = SweepSurface::new(profile, helix.clone(), Vec3::Z, 0.0, Twist::Rate(0.0));
                (Surface::Sweep(std::sync::Arc::new(sweep)), b(u0, u1, 0.0, 2.0))
            })
            .collect()
    }

    #[test]
    fn points_on_both_sides_of_an_oblique_tube_project_back_on_each_turn() {
        use pm_geometry::{Circle, SurfaceCurve, Twist};
        use std::sync::Arc;
        // A three-turn helix of pitch 24. The whole section lies behind the normal plane at the start.
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap();
        let spine = Curve::Surface(Arc::new(SurfaceCurve::helix(&axis, 33.0, 72.0, 3.0, false, 0.0)));
        let frame = Frame::new(Vec3::new(40.0, -11.0, -4.0), Vec3::new(0.8, 0.6, 0.0), Vec3::Z).unwrap();
        let circle = Curve::Circle(Circle::new(frame, 5.0));
        let surface = Surface::Sweep(Arc::new(SweepSurface::new(
            circle,
            spine,
            Vec3::Z,
            0.0,
            Twist::Rate(0.0),
        )));
        let region = b(0.0, TAU, 0.0, 1.0);
        // Opposite sides of the profile at stations inside each of the three turns.
        for u in [1.5, 1.7, 2.0, 5.0] {
            for v in [0.06, 0.4, 0.7] {
                let p = surface.eval(u, v);
                let (uv, d) = project(&surface, p, region);
                let (_, general) = project_general(&surface, p, region);
                assert!(d <= PROJECTION_TARGET, "{u} {v} gave {uv:?}, distance {d}");
                assert!(p.coincides(surface.eval(uv.x, uv.y), PROJECTION_TARGET));
                assert!((d - general).abs() <= PROJECTION_TARGET);
            }
        }
    }

    /// The circle of [`sweeps`] moved along the circle and the ellipse without turning, as far as the spine crosses its
    /// plane.
    fn translational_sweeps() -> Vec<(Surface, Box2)> {
        use pm_geometry::{SweepMotion, SweepSurface};
        [4, 8]
            .map(|k| {
                let (turning, range) = sweeps().swap_remove(k);
                let Surface::Sweep(sweep) = &turning else {
                    unreachable!("a sweep")
                };
                let motion = SweepMotion::translating(sweep.spine().clone(), sweep.at());
                let moved = SweepSurface::along(sweep.profile().clone(), motion);
                let v1 = range.max.y.min(1.2);
                let range = b(range.min.x, range.max.x, 0.0, v1);
                (Surface::Sweep(std::sync::Arc::new(moved)), range)
            })
            .into()
    }

    #[test]
    fn a_sweep_projects_from_its_cross_sections_as_the_general_way_does() {
        for (s, range) in sweeps().into_iter().chain(translational_sweeps()) {
            let Surface::Sweep(sweep) = &s else {
                unreachable!("a sweep")
            };
            for i in 1..8 {
                for j in 1..8 {
                    let (u, v) = (
                        range.min.x + (range.max.x - range.min.x) * f64::from(i) / 8.0,
                        range.min.y + (range.max.y - range.min.y) * f64::from(j) / 8.0,
                    );
                    let on = s.eval(u, v);
                    for offset in [0.0, 0.05, -0.1] {
                        let p = on + s.normal(u, v) * offset;
                        let (uv, d) = project_sweep(&s, sweep, p, range);
                        let (_, general) = project_general(&s, p, range);
                        assert!((p.dist(s.eval(uv.x, uv.y)) - d).abs() < 1e-12);
                        assert!(
                            (d - general).abs() < 1e-7,
                            "{sweep} at ({u}, {v}) + {offset}: {d} against {general}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn a_closed_profile_is_searched_over_one_period_from_its_start_where_the_range_is_unbounded() {
        // The circle across the circular spine, with no bound on the parameter of the circle.
        let (s, range) = sweeps().swap_remove(4);
        let Surface::Sweep(sweep) = &s else {
            unreachable!("a sweep")
        };
        let unbounded = b(f64::NEG_INFINITY, f64::INFINITY, range.min.y, range.max.y);
        let p = s.eval(1.3, 0.9);
        let (uv, d) = project_sweep(&s, sweep, p, unbounded);
        assert!(d < 1e-9 && s.eval(uv.x, uv.y).dist(p) < 1e-9, "{uv:?} {d}");
    }

    #[test]
    fn a_sweep_along_a_helix_projects_over_its_whole_surface_from_the_turns_about_the_point() {
        for (s, range) in helix_sweeps() {
            let Surface::Sweep(sweep) = &s else {
                unreachable!("a sweep")
            };
            let region = s.defined_region().expect("a sweep has a region of its definition");
            let whole = b(range.min.x, range.max.x, f64::NEG_INFINITY, f64::INFINITY);
            for v in [-13.7, 0.4, 40.3] {
                let u = range.min.x + (range.max.x - range.min.x) * 0.3;
                let on = s.eval(u, v);
                for uv in [region, whole] {
                    let (found, d) = project_sweep(&s, sweep, on, uv);
                    assert!(
                        d < 1e-8 && (found - Vec2::new(u, v)).length() < 1e-9,
                        "{sweep} at {v}: {found:?} {d}"
                    );
                }
                // Beside the surface: as over the turns about the point.
                let p = on + s.normal(u, v) * 0.2;
                let near = b(range.min.x, range.max.x, v - 1.0, v + 1.0);
                let (_, expected) = project_sweep(&s, sweep, p, near);
                for uv in [region, whole] {
                    let (_, d) = project_sweep(&s, sweep, p, uv);
                    assert!((d - expected).abs() < 1e-8, "{sweep} at {v}: {d} against {expected}");
                }
            }
        }
    }

    #[test]
    fn a_sweep_along_a_helix_whose_nearest_point_lies_on_an_end_of_a_long_range_is_projected_over_the_turns_about_it() {
        // Beyond the end v = 1 of a range that reaches far back over the turns below, which hold no nearer point: Newton
        // ends on that end, and the general projection searches only the turns that can hold a nearer point.
        for (s, range) in helix_sweeps() {
            let Surface::Sweep(sweep) = &s else {
                unreachable!("a sweep")
            };
            let (u0, u1) = (range.min.x, range.max.x);
            let p = s.eval(u0 + (u1 - u0) * 0.3, 1.05);
            let (found, d) = project_sweep(&s, sweep, p, b(u0, u1, -1.0e5, 1.0));
            let (_, general) = project_general(&s, p, b(u0, u1, -1.0, 1.0));
            assert!((d - general).abs() < 1e-7, "{sweep}: {d} against {general}");
            assert!((found.y - 1.0).abs() < 1e-9, "{sweep}: on the end, {found:?}");
        }
    }

    #[test]
    fn a_sweep_along_a_line_projects_over_the_whole_surface() {
        let (s, _) = sweeps().swap_remove(3);
        let Surface::Sweep(sweep) = &s else {
            unreachable!("a sweep")
        };
        let whole = b(f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY);
        for v in [-40.0, 3.0, 100.0] {
            let p = s.eval(0.7, v);
            let (uv, d) = project_sweep(&s, sweep, p, whole);
            assert!(d < 1e-9 && (uv - Vec2::new(0.7, v)).length() < 1e-9, "{uv:?} {d}");
        }
    }
}
