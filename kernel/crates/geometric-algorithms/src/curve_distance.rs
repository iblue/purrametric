//! Distances of curves: the projection of a point onto a curve and the largest distance between two curves.
//!
//! The general way samples [`DISTANCE_SAMPLES`] start values per span and refines from each; the closed forms of line
//! and circle are optimizations that give the same result within the tolerance and are tested against it.

use std::f64::consts::TAU;

use pm_geometry::{Circle, Curve, CurveEval, Line, representative_from};
use pm_numerics::{Newton, Roots, Vec3, is_finite_range};
use pm_trace::{Counter, Trace};

use crate::{DISTANCE_SAMPLES, DistanceCheck, PROJECTION_TARGET};

/// The projection of a point onto a curve over [t0, t1]: (t, distance).
pub(crate) fn project(curve: &Curve, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
    assert!(t0 <= t1, "a projection needs t0 <= t1, got [{t0}, {t1}]");
    Trace::count(Counter::Projections, 1);
    match curve {
        Curve::Line(line) => project_line(line, point, t0, t1),
        Curve::Circle(circle) => project_circle(circle, point, t0, t1),
        Curve::Ellipse(_) => project_general(curve, point, t0, t1),
    }
}

/// The foot (p − o) · d, clamped into the range: the squared distance is a convex quadratic in t.
fn project_line(line: &Line, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
    let t = (point - line.origin()).dot(line.direction()).clamp(t0, t1);
    (t, point.dist(line.eval(t)))
}

/// The angle of `point` about the axis, as the first representative from t0 on if it lies in the range: the distance
/// to the circle grows with the angle from there, up to the opposite angle. Otherwise the nearer end, on equal
/// distances t0. On the axis every point is nearest; then t0.
fn project_circle(circle: &Circle, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
    assert!(
        is_finite_range(t0, t1),
        "a projection onto a circle needs a finite range t0 <= t1, got [{t0}, {t1}]"
    );
    let l = circle.frame().local(point);
    if l.x == 0.0 && l.y == 0.0 {
        return (t0, point.dist(circle.eval(t0)));
    }
    let angle = l.azimuth();
    let first = representative_from(angle, t0, TAU);
    if first <= t1 {
        return (first, point.dist(circle.eval(first)));
    }
    nearer_end(circle, point, t0, t1)
}

/// The nearer of the two ends; on equal distances t0.
fn nearer_end(curve: &impl CurveEval, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
    let (d0, d1) = (point.dist(curve.eval(t0)), point.dist(curve.eval(t1)));
    if d1 < d0 { (t1, d1) } else { (t0, d0) }
}

/// True if the piece of `curve` over [t0, t1] is longer than `tol`: its end or its middle lies farther than `tol`
/// from its start. The middle counts too, so that a whole closed curve, whose ends are one point, is long.
pub(crate) fn is_longer_than(curve: &Curve, t0: f64, t1: f64, tol: f64) -> bool {
    let start = curve.eval(t0);
    start.dist(curve.eval(t1)) > tol || start.dist(curve.eval((t0 + t1) / 2.0)) > tol
}

/// The start values of the general ways (projections, distances, checks) on a range divided into `spans`:
/// [`DISTANCE_SAMPLES`] equal pieces per span, from the start of each span, and the end of the last.
///
/// # Preconditions
/// `spans` is not empty and ascending, as [`CurveEval::spans`] delivers it.
///
/// # Cost
/// One allocation of spans · [`DISTANCE_SAMPLES`] + 1 values.
pub(crate) fn distance_samples(spans: &[f64]) -> Vec<f64> {
    let last = *spans.last().expect("spans contain the ends of the range");
    let mut samples = Vec::with_capacity(spans.len() * DISTANCE_SAMPLES + 1);
    for w in spans.windows(2) {
        for j in 0..DISTANCE_SAMPLES {
            samples.push(w[0] + (w[1] - w[0]) * (j as f64 / DISTANCE_SAMPLES as f64));
        }
    }
    samples.push(last);
    samples
}

/// The start values of the general way on `curve` over [t0, t1]: [`distance_samples`] of its spans.
pub(crate) fn samples(curve: &Curve, t0: f64, t1: f64) -> Vec<f64> {
    distance_samples(&curve.spans(t0, t1))
}

/// The general projection: from every start value Newton on f(t) = (C − p) · C′ with f′ = C′ · C′ + (C − p) · C″,
/// bounded by the range; the ends and the start values themselves are candidates too. A start from which Newton does
/// not converge contributes only itself. The smallest distance wins, on equal distances the smallest parameter.
///
/// # Preconditions
/// The range is finite.
///
/// # Cost
/// O(spans · [`DISTANCE_SAMPLES`]) Newton solves; one allocation for the start values.
pub(crate) fn project_general(curve: &Curve, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
    assert!(
        is_finite_range(t0, t1),
        "the general projection needs a finite range t0 <= t1, got [{t0}, {t1}]"
    );
    let mut best = nearer_end(curve, point, t0, t1);
    let mut consider = |t: f64| {
        let d = point.dist(curve.eval(t));
        if d < best.1 || (d == best.1 && t < best.0) {
            best = (t, d);
        }
    };
    for start in samples(curve, t0, t1) {
        consider(start);
        let speed = curve.derivative(start).length();
        if speed == 0.0 {
            continue;
        }
        let gradient = |x: &[f64; 1]| {
            let (slope, curvature) = curve.derivatives(x[0], 2).squared_distance_derivatives(point);
            ([slope], [[curvature]])
        };
        if let Ok([t]) = Newton::solve(gradient, [start], [t0], [t1], PROJECTION_TARGET * speed) {
            consider(t);
        }
    }
    best
}

/// The separation of `a` at t from `b` over [s0, s1]: the foot s, the distance d, and D′ and D″ of D(t) = ½·d².
///
/// D′ = (A − B) · A′ by the envelope theorem (the foot is a minimum in s). D″ = A′ · A′ + (A − B) · A″ − (A′ · B′) · s′
/// with s′ = (A′ · B′) / (B′ · B′ − (A − B) · B″) from differentiating (A − B) · B′ = 0, where the foot lies inside
/// the range; at an end s′ = 0. Where the denominator is not positive (beyond a centre of curvature of b) the last
/// term is left out; the root searches that use D″ are safeguarded and need only a usable slope.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Separation {
    pub(crate) s: f64,
    pub(crate) distance: f64,
    pub(crate) slope: f64,
    pub(crate) curvature: f64,
}

pub(crate) fn separation(a: &Curve, b: &Curve, t: f64, s0: f64, s1: f64) -> Separation {
    let da = a.derivatives(t, 2);
    let (s, distance) = project(b, da.at(0), s0, s1);
    let db = b.derivatives(s, 2);
    let offset = da.at(0) - db.at(0);
    let (slope, mut curvature) = da.squared_distance_derivatives(db.at(0));
    let denominator = db.at(1).dot(db.at(1)) - offset.dot(db.at(2));
    if s > s0 && s < s1 && denominator > 0.0 {
        let coupling = da.at(1).dot(db.at(1));
        curvature -= coupling * coupling / denominator;
    }
    Separation {
        s,
        distance,
        slope,
        curvature,
    }
}

/// D′ and D″ of the separation of `a` at `x` from `b` over [s0, s1] (see [`Separation`]): the function whose roots the
/// searches for the extremes of the distance refine.
pub(crate) fn separation_slope(a: &Curve, b: &Curve, x: f64, s0: f64, s1: f64) -> (f64, f64) {
    let s = separation(a, b, x, s0, s1);
    (s.slope, s.curvature)
}

/// The largest distance of `a` over [t0, t1] from `b` over [s0, s1]: at every start value, and at the local maxima
/// between start values where D′ changes from positive to negative, found by the safeguarded root search on D′.
/// Stops at the first point farther than `tol`, in the order of the start values. A bracket whose root search fails
/// (only for values that are not numbers) contributes its start values only.
///
/// # Cost
/// O(spans · [`DISTANCE_SAMPLES`]) projections onto `b`, plus a root search per local maximum.
pub(crate) fn max_distance_between(
    a: &Curve,
    b: &Curve,
    t0: f64,
    t1: f64,
    s0: f64,
    s1: f64,
    tol: f64,
) -> DistanceCheck {
    assert!(tol > 0.0, "a tolerance is positive, got {tol}");
    let ts = samples(a, t0, t1);
    let mut largest: f64 = 0.0;
    let mut previous: Option<(f64, Separation)> = None;
    for &t in &ts {
        let here = separation(a, b, t, s0, s1);
        if here.distance > tol {
            return DistanceCheck::Exceeds(a.eval(t), here.distance);
        }
        largest = largest.max(here.distance);
        if let Some((tp, before)) = previous
            && before.slope > 0.0
            && here.slope < 0.0
            && let Ok(x) = Roots::find_in(|x| separation_slope(a, b, x, s0, s1), tp, t, 0.0)
        {
            let d = separation(a, b, x, s0, s1).distance;
            if d > tol {
                return DistanceCheck::Exceeds(a.eval(x), d);
            }
            largest = largest.max(d);
        }
        previous = Some((t, here));
    }
    DistanceCheck::Within(largest)
}

/// The largest distance of `a` over [t0, t1] from the whole of `b`.
pub(crate) fn max_distance_to_curve(a: &Curve, b: &Curve, t0: f64, t1: f64, tol: f64) -> DistanceCheck {
    assert!(
        is_finite_range(t0, t1),
        "the largest distance needs a finite range, got [{t0}, {t1}]"
    );
    let (s0, s1) = b.principal_range(f64::NEG_INFINITY, f64::INFINITY);
    max_distance_between(a, b, t0, t1, s0, s1, tol)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_geometry::{Ellipse, Frame};

    use super::*;

    fn frame() -> Frame {
        Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel")
    }

    fn points() -> Vec<Vec3> {
        let mut points = Vec::new();
        for i in 0..7 {
            for j in 0..5 {
                let (x, y) = (i as f64 - 3.0, j as f64 - 2.0);
                points.push(Vec3::new(x * 1.3, y * 1.1 + 0.2, 0.3 * x - 0.7));
            }
        }
        points
    }

    #[test]
    fn the_line_in_closed_form_matches_the_general_way() {
        let line = Curve::Line(Line::new(
            Vec3::new(1.0, 0.0, 2.0),
            Vec3::new(1.0, 2.0, -2.0) * (1.0 / 3.0),
        ));
        for p in points() {
            let (t, d) = project(&line, p, -2.0, 3.0);
            let (tg, dg) = project_general(&line, p, -2.0, 3.0);
            assert!((d - dg).abs() < 1e-9, "{p:?}: {d} against {dg}");
            assert!((t - tg).abs() < 1e-6);
        }
    }

    #[test]
    fn the_circle_in_closed_form_matches_the_general_way() {
        let circle = Curve::Circle(Circle::new(frame(), 2.0));
        for (t0, t1) in [(0.0, TAU), (0.3, 1.9), (-2.0, 0.5), (1.0, 1.0 + 3.0 * PI)] {
            for p in points() {
                let (t, d) = project(&circle, p, t0, t1);
                let (tg, dg) = project_general(&circle, p, t0, t1);
                assert!((d - dg).abs() < 1e-9, "{p:?} over [{t0}, {t1}]: {d} against {dg}");
                assert!(circle.eval(t).dist(circle.eval(tg)) < 1e-5);
            }
        }
    }

    #[test]
    fn a_point_on_the_axis_projects_to_the_start() {
        let c = Circle::new(frame(), 2.0);
        let (t, d) = project_circle(&c, frame().global(Vec3::new(0.0, 0.0, 1.5)), 0.5, 2.0);
        assert_eq!(t, 0.5);
        assert!((d - 2.5).abs() < 1e-14);
    }

    #[test]
    fn the_projection_onto_an_ellipse_is_a_foot() {
        let e = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        for p in points() {
            let (t, d) = project(&e, p, 0.0, TAU);
            let deriv = e.derivatives(t, 1);
            assert!(((deriv.at(0) - p).dot(deriv.at(1))).abs() < 1e-6);
            for k in 0..100 {
                let other = TAU * k as f64 / 100.0;
                assert!(d <= p.dist(e.eval(other)) + 1e-12);
            }
        }
    }

    #[test]
    fn the_largest_distance_of_concentric_circles_is_the_difference_of_the_radii() {
        let a = Curve::Circle(Circle::new(frame(), 2.0));
        let b = Curve::Circle(Circle::new(frame(), 2.5));
        let DistanceCheck::Within(d) = max_distance_to_curve(&a, &b, 0.0, 1.0, 1.0) else {
            panic!("within 1");
        };
        assert!((d - 0.5).abs() < 1e-12);
        match max_distance_to_curve(&a, &b, 0.0, 1.0, 0.1) {
            DistanceCheck::Exceeds(at, d) => {
                assert!((d - 0.5).abs() < 1e-12);
                assert!(at.dist(a.eval(0.0)) < 1e-12);
            }
            other => panic!("expected the first point to exceed, got {other:?}"),
        }
    }

    #[test]
    fn the_largest_distance_finds_a_maximum_between_start_values() {
        // A line along the major axis of an ellipse, distance largest at the ends of the minor axis.
        let e = Curve::Ellipse(Ellipse::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            3.0,
            1.0,
        ));
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let DistanceCheck::Within(d) = max_distance_to_curve(&e, &line, 0.3, 2.9, 2.0) else {
            panic!("within 2");
        };
        assert!((d - 1.0).abs() < 1e-12);
    }
}
