//! Checks shared by the tests of every type: derivatives against difference quotients, boxes and cones against
//! sampled points and directions, and transforms against transformed points.

use pm_numerics::{Box2, Box3, Mat3, Transform, Vec2, Vec3};

use crate::eval::{CurveEval, PCurveEval, SurfaceEval};
use crate::{MAX_DERIVATIVE_ORDER, NormalCone};

/// Step of the central difference quotients.
const STEP: f64 = 1e-5;

/// Accepted error of a central difference against an analytic derivative, relative to the size of the values
/// (the quotient has an error of order STEP² plus rounding over STEP).
const DIFFERENCE_TOLERANCE: f64 = 1e-6;

/// Samples per direction when checking boxes and cones.
const SAMPLES: usize = 24;

/// Slack of boxes against sampled points: rounding of the evaluation. Cones have none: every type grows its cone by
/// the angular resolution for the rounding.
const SLACK: f64 = 1e-9;

/// A rigid motion with a rotation about an oblique axis and a translation.
pub(crate) fn motion() -> Transform {
    Transform::from_rotation(Vec3::new(1.0, -2.0, 0.5), 0.7)
        .then(&Transform::from_translation(Vec3::new(3.0, -1.0, 2.0)))
}

/// A reflection in the plane x = 1.
pub(crate) fn reflection() -> Transform {
    Transform::new(
        Mat3::from_rows(Vec3::new(-1.0, 0.0, 0.0), Vec3::Y, Vec3::Z),
        Vec3::new(2.0, 0.0, 0.0),
    )
}

fn close3(a: Vec3, b: Vec3, scale: f64) -> bool {
    a.dist(b) <= DIFFERENCE_TOLERANCE * (1.0 + scale)
}

fn close2(a: Vec2, b: Vec2, scale: f64) -> bool {
    (a - b).length() <= DIFFERENCE_TOLERANCE * (1.0 + scale)
}

fn samples(lo: f64, hi: f64) -> impl Iterator<Item = f64> {
    (0..=SAMPLES).map(move |i| lo + (hi - lo) * i as f64 / SAMPLES as f64)
}

/// Every derivative up to the maximal order matches the central difference of the derivative one order below, the
/// point matches `eval` and the normal is the normalized S_u × S_v.
pub(crate) fn check_surface_derivatives(s: &impl SurfaceEval, u: f64, v: f64) {
    let d = s.derivatives(u, v, MAX_DERIVATIVE_ORDER);
    let scale = d.at(0, 0).length() + d.at(1, 0).length() + d.at(0, 1).length();
    assert!(close3(d.at(0, 0), s.eval(u, v), scale), "the point at ({u}, {v})");
    for k in 1..=MAX_DERIVATIVE_ORDER {
        for i in 0..=k {
            let j = k - i;
            let quotient = if i > 0 {
                let plus = s.derivatives(u + STEP, v, MAX_DERIVATIVE_ORDER).at(i - 1, j);
                let minus = s.derivatives(u - STEP, v, MAX_DERIVATIVE_ORDER).at(i - 1, j);
                (plus - minus) * (0.5 / STEP)
            } else {
                let plus = s.derivatives(u, v + STEP, MAX_DERIVATIVE_ORDER).at(i, j - 1);
                let minus = s.derivatives(u, v - STEP, MAX_DERIVATIVE_ORDER).at(i, j - 1);
                (plus - minus) * (0.5 / STEP)
            };
            assert!(
                close3(d.at(i, j), quotient, scale),
                "the derivative ({i}, {j}) at ({u}, {v}): {:?} against {quotient:?}",
                d.at(i, j)
            );
        }
    }
    if let Some(n) = d.normal() {
        assert!(close3(s.normal(u, v), n, 0.0), "the normal at ({u}, {v})");
    }
    let low = s.derivatives(u, v, 1);
    assert_eq!(low.at(1, 0), d.at(1, 0));
}

/// Every sampled point of `region` lies in the box, and every sampled normal in the cone.
pub(crate) fn check_surface_bounds(s: &impl SurfaceEval, region: Box2) {
    let b = s.bounding_box(region).expanded(SLACK);
    let cone = s.normal_cone(region);
    let extents = EXTENT_DIRECTIONS.map(|d| {
        let d = d.normalized().expect("not zero");
        let (lo, hi) = s.extent_along(region, d);
        let (box_lo, box_hi) = s.bounding_box(region).extent_along(d);
        assert!(
            lo >= box_lo - SLACK && hi <= box_hi + SLACK,
            "the extent along {d:?}, [{lo}, {hi}], is wider than that of the box, [{box_lo}, {box_hi}]"
        );
        (d, lo - SLACK, hi + SLACK)
    });
    let directions = extents.map(|(d, _, _)| d);
    for (&d, (lo, hi)) in directions.iter().zip(s.extents_along(region, &directions)) {
        assert_eq!(
            (lo.to_bits(), hi.to_bits()),
            (
                s.extent_along(region, d).0.to_bits(),
                s.extent_along(region, d).1.to_bits()
            ),
            "the extents along several directions are those along each"
        );
    }
    for u in samples(region.min.x, region.max.x) {
        for v in samples(region.min.y, region.max.y) {
            let p = s.eval(u, v);
            assert!(b.contains(p), "the point at ({u}, {v}) = {p:?} lies outside {b:?}");
            check_in_cone(&cone, s.normal(u, v));
            for &(d, lo, hi) in &extents {
                let x = p.dot(d);
                assert!(
                    lo <= x && x <= hi,
                    "the point at ({u}, {v}) lies outside the extent along {d:?}"
                );
            }
        }
    }
}

/// Directions along no axis, along which [`check_surface_bounds`] checks the extent of a surface.
const EXTENT_DIRECTIONS: [Vec3; 3] = [
    Vec3::new(1.0, 1.0, 0.0),
    Vec3::new(0.3, -0.5, 1.0),
    Vec3::new(-2.0, 0.7, 0.4),
];

/// The box is not much larger than the sampled points: every face of the box is reached within `tightness`.
pub(crate) fn check_surface_box_is_tight(s: &impl SurfaceEval, region: Box2, tightness: f64) {
    let b = s.bounding_box(region);
    let sampled = Box3::from_points(
        samples(region.min.x, region.max.x)
            .flat_map(|u| samples(region.min.y, region.max.y).map(move |v| s.eval(u, v))),
    );
    assert!(
        sampled.expanded(tightness).contains(b.min) && sampled.expanded(tightness).contains(b.max),
        "the box {b:?} is not tight around {sampled:?}"
    );
}

fn check_in_cone(cone: &NormalCone, direction: Vec3) {
    assert!(
        cone.contains(direction),
        "the direction {direction:?} lies outside the cone {cone:?}"
    );
}

/// The transformed surface evaluates to the transformed points.
pub(crate) fn check_surface_transform(s: &impl SurfaceEval, t: &Transform, u: f64, v: f64) {
    let image = s.transformed(t);
    let p = t.apply_point(s.eval(u, v));
    assert!(
        close3(image.eval(u, v), p, p.length()),
        "the transformed point at ({u}, {v})"
    );
    let n = image.normal(u, v);
    let expected = t.apply_vector(s.normal(u, v)) * if t.is_mirror() { -1.0 } else { 1.0 };
    assert!(close3(n, expected, 0.0), "the transformed normal at ({u}, {v})");
}

/// Every derivative up to the maximal order matches the central difference of the derivative one order below.
pub(crate) fn check_curve_derivatives(c: &impl CurveEval, t: f64) {
    let d = c.derivatives(t, MAX_DERIVATIVE_ORDER);
    let scale = d.at(0).length() + d.at(1).length();
    assert!(close3(d.at(0), c.eval(t), scale), "the point at {t}");
    for k in 1..=MAX_DERIVATIVE_ORDER {
        let plus = c.derivatives(t + STEP, MAX_DERIVATIVE_ORDER).at(k - 1);
        let minus = c.derivatives(t - STEP, MAX_DERIVATIVE_ORDER).at(k - 1);
        let quotient = (plus - minus) * (0.5 / STEP);
        assert!(close3(d.at(k), quotient, scale), "the derivative {k} at {t}");
    }
}

/// Every sampled point lies in the box and every sampled tangent in the tangent cone.
pub(crate) fn check_curve_bounds(c: &impl CurveEval, t0: f64, t1: f64) {
    let b = c.bounding_box(t0, t1).expanded(SLACK);
    let cone = c.tangent_cone(t0, t1);
    for t in samples(t0, t1) {
        assert!(b.contains(c.eval(t)), "the point at {t} lies outside {b:?}");
        let tangent = c.derivative(t).normalized().expect("regular");
        check_in_cone(&cone, tangent);
    }
}

/// The transformed curve evaluates to the transformed points.
pub(crate) fn check_curve_transform(c: &impl CurveEval, t: &Transform, at: f64) {
    let image = c.transformed(t);
    let p = t.apply_point(c.eval(at));
    assert!(close3(image.eval(at), p, p.length()), "the transformed point at {at}");
}

/// Every derivative matches the central difference, and every sampled point lies in the box.
pub(crate) fn check_pcurve(c: &impl PCurveEval, t0: f64, t1: f64) {
    for t in samples(t0, t1) {
        let d = c.derivatives(t, MAX_DERIVATIVE_ORDER);
        let scale = d.at(0).length() + d.at(1).length();
        assert!(close2(d.at(0), c.eval(t), scale), "the point at {t}");
        for k in 1..=MAX_DERIVATIVE_ORDER {
            let plus = c.derivatives(t + STEP, MAX_DERIVATIVE_ORDER).at(k - 1);
            let minus = c.derivatives(t - STEP, MAX_DERIVATIVE_ORDER).at(k - 1);
            let quotient = (plus - minus) * (0.5 / STEP);
            assert!(close2(d.at(k), quotient, scale), "the derivative {k} at {t}");
        }
    }
    let b = c.bounding_box(t0, t1).expanded(SLACK);
    for t in samples(t0, t1) {
        assert!(b.contains(c.eval(t)), "the point at {t} lies outside {b:?}");
    }
}
