//! The projection of a point onto a surface over a parameter range.
//!
//! The analytic surfaces project in closed form: their inverse `uv_of` gives the nearest point of the whole surface,
//! and the distance has no other local minimum (on a surface of revolution the nearest point of every circle about
//! the axis lies in the half plane of the point, and along the meridian there the distance grows with the angle or
//! is convex). So if that point lies in the range it is the answer; otherwise the answer lies on the rim of the range,
//! and every side of the rim is a line or a circle, where the same holds once more. The general way samples and
//! refines; the closed form is an optimization tested against it.

use std::f64::consts::TAU;

use pm_geometry::{AnalyticSurface, CurveEval, ExtrusionSurface, Surface, SurfaceEval, representative_in};
use pm_numerics::{Box2, Newton, Vec2, Vec3};
use pm_trace::{Counter, Trace};

use crate::curve_distance::distance_samples;
use crate::{DistanceCheck, PROJECTION_TARGET};

/// The projection of a point onto a surface over `uv`: ((u, v), distance).
///
/// # Preconditions
/// `uv` is finite for a NURBS surface, which has no closed form.
pub(crate) fn project(surface: &Surface, point: Vec3, uv: Box2) -> (Vec2, f64) {
    assert!(!uv.is_empty(), "a projection needs a range, got the empty box");
    Trace::count(Counter::Projections, 1);
    match surface {
        Surface::Plane(s) => project_analytic(s, point, uv),
        Surface::Cylinder(s) => project_analytic(s, point, uv),
        Surface::Cone(s) => project_analytic(s, point, uv),
        Surface::Sphere(s) => project_analytic(s, point, uv),
        Surface::Torus(s) => project_analytic(s, point, uv),
        Surface::Nurbs(_) => project_general(surface, point, uv),
        Surface::Extrusion(s) => project_extrusion(surface, s, point, uv),
    }
}

/// See [`crate::GeometricAlgorithmsSurface::max_distance`]: at [`DISTANCE_SAMPLES`]² start values per span area of
/// `uv` (the ends of the spans included), those for which `inside` holds, the distance of the point from `other` over
/// `other_uv`; the largest, or the first beyond `tol`.
///
/// Deviation: without refining a local maximum between the start values. Every pair whose largest distance the
/// boolean asks for (planes, coaxial cylinders, extrusions of the same profile) has a distance that is constant or
/// varies linearly between the start values; the refinement joins with surfaces whose distance curves within a span.
pub(crate) fn max_distance(
    surface: &Surface,
    other: &Surface,
    uv: Box2,
    other_uv: Box2,
    inside: impl Fn(Vec2) -> bool,
    tol: f64,
) -> DistanceCheck {
    assert!(tol > 0.0, "a tolerance is positive, got {tol}");
    assert!(
        uv.is_finite() && !uv.is_empty(),
        "the largest distance needs a finite range, got {uv:?}"
    );
    let (us, vs) = surface.spans(uv);
    let (us, vs) = (distance_samples(&us), distance_samples(&vs));
    let mut largest: f64 = 0.0;
    for &u in &us {
        for &v in &vs {
            let at = Vec2::new(u, v);
            if !inside(at) {
                continue;
            }
            let p = surface.eval(u, v);
            let (_, d) = project(other, p, other_uv);
            if d > tol {
                return DistanceCheck::Exceeds(p, d);
            }
            largest = largest.max(d);
        }
    }
    DistanceCheck::Within(largest)
}

/// The best parameter on one side of the rim, a line or a circle along which the distance has a single minimum per
/// period at `foot`: the foot if a representative lies in [lo, hi], otherwise the nearer finite end (on equal
/// distances `lo`).
fn best_on_side(foot: f64, lo: f64, hi: f64, circle: bool, distance: impl Fn(f64) -> f64) -> f64 {
    if let Some(inside) = representative_in(foot, lo, hi, circle.then_some(TAU)) {
        return inside;
    }
    match (lo.is_finite(), hi.is_finite()) {
        (true, true) => {
            if distance(hi) < distance(lo) {
                hi
            } else {
                lo
            }
        }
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
fn better(best: &mut Option<(Vec2, f64)>, uv: Vec2, d: f64) {
    let replace = match best {
        None => true,
        Some((b, bd)) => d < *bd || (d == *bd && (uv.x, uv.y) < (b.x, b.y)),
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

/// The extrusion by the general way, on a range made finite. In v the optimum at fixed u is the foot (p − P(u)) · d
/// clamped into [v0, v1]; the foot lies within the range of (p − q) · d over the box of the profile, so cutting [v0,
/// v1] to it (or to the end nearest to it) changes no clamped value. In u an unbounded range of a periodic profile is
/// cut to one period.
fn project_extrusion(surface: &Surface, e: &ExtrusionSurface, p: Vec3, uv: Box2) -> (Vec2, f64) {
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
        lo = lo.min(foot);
        hi = hi.max(foot);
    }
    let (v0, v1) = if uv.max.y < lo {
        (uv.max.y, uv.max.y)
    } else if uv.min.y > hi {
        (uv.min.y, uv.min.y)
    } else {
        (uv.min.y.max(lo), uv.max.y.min(hi))
    };
    project_general(surface, p, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)))
}

/// The general projection over a finite range: the corners; along each side of the rim
/// [`crate::DISTANCE_SAMPLES`] start values per span and Newton in one unknown; inside [`crate::DISTANCE_SAMPLES`]²
/// start values per span area and Newton in two unknowns on the gradient of ½·|S − p|², bounded by the range. A start
/// from which Newton does not converge (also one that runs into the rim, which the sides cover) contributes only
/// itself.
///
/// # Preconditions
/// `uv` is finite.
///
/// # Cost
/// O(span areas · [`crate::DISTANCE_SAMPLES`]²) Newton solves; allocations for the spans.
pub(crate) fn project_general(s: &Surface, p: Vec3, uv: Box2) -> (Vec2, f64) {
    let (u0, u1, v0, v1) = (uv.min.x, uv.max.x, uv.min.y, uv.max.y);
    assert!(
        uv.is_finite(),
        "the general projection onto a surface needs a finite range, got {uv:?}"
    );
    let (us, vs) = s.spans(uv);
    let mut best = None;
    let mut consider = |q: Vec2| better(&mut best, q, p.dist(s.eval(q.x, q.y)));
    let starts = [distance_samples(&us), distance_samples(&vs)];
    // The sides of the rim: the v lines at u0 and u1 (axis 1 free), then the u lines at v0 and v1 (axis 0 free).
    for axis in [1, 0] {
        let fixed = 1 - axis;
        let (lo, hi) = (uv.min.component(axis), uv.max.component(axis));
        for side in [uv.min.component(fixed), uv.max.component(fixed)] {
            let at = |x: f64| Vec2::new(side, side).with_component(axis, x);
            for &start in &starts[axis] {
                let q = at(start);
                consider(q);
                let target = PROJECTION_TARGET * s.derivatives(q.x, q.y, 1).along(axis).at(1).length();
                let along = |x: &[f64; 1]| {
                    let q = at(x[0]);
                    let (slope, curvature) = s.derivatives(q.x, q.y, 2).along(axis).squared_distance_derivatives(p);
                    ([slope], [[curvature]])
                };
                if target > 0.0
                    && let Ok([w]) = Newton::solve(along, [start], [lo], [hi], target)
                {
                    consider(at(w));
                }
            }
        }
    }
    let [su, sv] = &starts;
    for &u in su {
        for &v in sv {
            consider(Vec2::new(u, v));
            let start = s.derivatives(u, v, 1);
            let target = PROJECTION_TARGET * start.at(1, 0).length().max(start.at(0, 1).length());
            let gradient = |x: &[f64; 2]| {
                let d = s.derivatives(x[0], x[1], 2);
                let offset = d.at(0, 0) - p;
                let (su, sv) = (d.at(1, 0), d.at(0, 1));
                let cross = su.dot(sv) + offset.dot(d.at(1, 1));
                (
                    [offset.dot(su), offset.dot(sv)],
                    [
                        [su.dot(su) + offset.dot(d.at(2, 0)), cross],
                        [cross, sv.dot(sv) + offset.dot(d.at(0, 2))],
                    ],
                )
            };
            if target > 0.0
                && let Ok([a, b]) = Newton::solve(gradient, [u, v], [u0, v0], [u1, v1], target)
            {
                consider(Vec2::new(a, b));
            }
        }
    }
    best.expect("a finite range has corners")
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use pm_geometry::{Cone, Curve, Cylinder, Ellipse, Frame, Plane, Sphere, Torus};

    use super::*;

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
}
