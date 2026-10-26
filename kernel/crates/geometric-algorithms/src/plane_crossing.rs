//! Where a piece of a curve crosses a plane, e.g. where an edge of the model pierces the plane of a sketch: in closed
//! form, because the height of every analytic curve above a plane is a line or a sinusoid of its parameter.
//!
//! A curve that lies in the plane, or in a parallel one, crosses it nowhere: whether it does is decided with the rule
//! for directions of the tolerance model, its direction (or the normal of its plane) against the normal of the plane
//! times the size of the piece.

use std::f64::consts::TAU;

use pm_geometry::{Curve, CurveEval, Frame, representative_from};
use pm_numerics::{acos, atan2, sqrt};

/// See [`crate::GeometricAlgorithmsCurve::plane_crossings`].
pub(crate) fn plane_crossings(curve: &Curve, t0: f64, t1: f64, frame: &Frame, tol: f64) -> Vec<f64> {
    assert!(
        t0 <= t1 && t0.is_finite() && t1.is_finite(),
        "a piece of a curve has a finite range t0 <= t1, got {t0} and {t1}"
    );
    assert!(tol > 0.0, "a tolerance is positive, got {tol}");
    let size = curve.bounding_box(t0, t1).diagonal();
    let normal = frame.z();
    let height = |p| frame.local(p).z;
    // The conic o + a·cos t·x + b·sin t·y: its height h(t) = h₀ + p·cos t + q·sin t = h₀ + R·cos(t − φ) is zero at
    // t = φ ± acos(−h₀ / R), from t0 on within a period; nowhere if it lies parallel to the plane or does not reach it.
    let conic = |f: &Frame, a: f64, b: f64| {
        let (p, q) = (a * f.x().dot(normal), b * f.y().dot(normal));
        let amplitude = sqrt(p * p + q * q);
        if f.z().cross(normal).length() * size <= tol {
            return Vec::new();
        }
        let ratio = -height(f.origin()) / amplitude;
        if ratio.abs() > 1.0 {
            return Vec::new();
        }
        let (phase, spread) = (atan2(q, p), acos(ratio));
        let first = representative_from(phase - spread, t0, TAU);
        if spread == 0.0 {
            vec![first]
        } else {
            vec![first, representative_from(phase + spread, t0, TAU)]
        }
    };
    let mut crossings = match curve {
        Curve::Line(line) => {
            let rate = line.direction().dot(normal);
            if rate.abs() * size <= tol {
                return Vec::new();
            }
            vec![-height(line.origin()) / rate]
        }
        Curve::Circle(circle) => conic(circle.frame(), circle.radius(), circle.radius()),
        Curve::Ellipse(ellipse) => conic(ellipse.frame(), ellipse.major(), ellipse.minor()),
    };
    crossings.retain(|&t| t0 <= t && t <= t1);
    crossings.sort_by(f64::total_cmp);
    crossings.dedup();
    crossings
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use pm_geometry::{Circle, Line};
    use pm_numerics::{LINEAR_RESOLUTION, Vec3};

    use super::*;

    fn ground() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    #[test]
    fn a_line_crosses_once_within_its_range_and_never_in_the_plane() {
        let line = Curve::Line(Line::new(Vec3::new(1.0, 2.0, -3.0), Vec3::new(0.0, 0.6, 0.8)));
        assert_eq!(
            plane_crossings(&line, 0.0, 10.0, &ground(), LINEAR_RESOLUTION),
            vec![3.75]
        );
        assert!(plane_crossings(&line, 0.0, 3.0, &ground(), LINEAR_RESOLUTION).is_empty());
        let flat = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert!(plane_crossings(&flat, 0.0, 10.0, &ground(), LINEAR_RESOLUTION).is_empty());
    }

    #[test]
    fn an_upright_circle_crosses_twice_in_the_order_of_its_parameter() {
        // Radius 2 around (0, 0, 1) in the plane y = 0, its y axis along −z: its height is 1 − 2·sin t.
        let frame = Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Y, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let crossings = plane_crossings(&circle, 0.0, TAU, &ground(), LINEAR_RESOLUTION);
        assert_eq!(crossings.len(), 2);
        for &t in &crossings {
            assert!(circle.eval(t).z.abs() <= 1e-12, "{t}");
        }
        assert!(crossings[0] < crossings[1]);
        // The half from π to 2π stays above the plane; the quarter up to π/2 crosses once.
        assert!(plane_crossings(&circle, PI, TAU, &ground(), LINEAR_RESOLUTION).is_empty());
        assert_eq!(
            plane_crossings(&circle, 0.0, FRAC_PI_2, &ground(), LINEAR_RESOLUTION).len(),
            1
        );
    }

    #[test]
    fn a_circle_parallel_to_the_plane_or_out_of_reach_crosses_nowhere() {
        let parallel = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::X).expect("not parallel"),
            2.0,
        ));
        assert!(plane_crossings(&parallel, 0.0, TAU, &ground(), LINEAR_RESOLUTION).is_empty());
        let high = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Y, Vec3::X).expect("not parallel"),
            2.0,
        ));
        assert!(plane_crossings(&high, 0.0, TAU, &ground(), LINEAR_RESOLUTION).is_empty());
    }
}
