//! Where a piece of a curve crosses a plane, e.g. where an edge of the model pierces the plane of a sketch: in closed
//! form, because the height of every analytic curve above a plane is a line or a sinusoid of its parameter.
//!
//! A curve that lies in the plane, or in a parallel one, crosses it nowhere: whether it does is decided with the rule
//! for directions of the tolerance model, its direction (or the normal of its plane) against the normal of the plane
//! times the size of the piece.

use std::f64::consts::TAU;

use pm_geometry::{Curve, CurveEval, Frame, representative_from};
use pm_numerics::{acos, atan2, cos, sqrt};

/// The height of a curve above the plane z = 0 of a frame as a function of its parameter: a line rises linearly, a
/// conic o + a·cos t·x + b·sin t·y oscillates as h₀ + p·cos t + q·sin t = h₀ + R·cos(t − φ). The one place where the
/// height of a curve is written in closed form, for the crossings with a plane and the intersection of a curve with a
/// plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Height {
    /// h(t) = `h0` + `rate` · t.
    Linear {
        /// The height at t = 0.
        h0: f64,
        /// The change per unit of t.
        rate: f64,
    },
    /// h(t) = `h0` + `amplitude` · cos(t − `phase`).
    Sinusoid {
        /// The height of the centre.
        h0: f64,
        /// R ≥ 0.
        amplitude: f64,
        /// φ, where the curve is highest.
        phase: f64,
    },
}

impl Height {
    /// The height of `curve` above the plane z = 0 of `frame`.
    pub(crate) fn of(curve: &Curve, frame: &Frame) -> Height {
        let normal = frame.z();
        let conic = |f: &Frame, a: f64, b: f64| {
            let (p, q) = (a * f.x().dot(normal), b * f.y().dot(normal));
            Height::Sinusoid {
                h0: frame.local(f.origin()).z,
                amplitude: sqrt(p * p + q * q),
                phase: atan2(q, p),
            }
        };
        match curve {
            Curve::Line(line) => Height::Linear {
                h0: frame.local(line.origin()).z,
                rate: line.direction().dot(normal),
            },
            Curve::Circle(circle) => conic(circle.frame(), circle.radius(), circle.radius()),
            Curve::Ellipse(ellipse) => conic(ellipse.frame(), ellipse.major(), ellipse.minor()),
        }
    }

    /// The height at t.
    pub(crate) fn at(&self, t: f64) -> f64 {
        match *self {
            Height::Linear { h0, rate } => h0 + rate * t,
            Height::Sinusoid { h0, amplitude, phase } => h0 + amplitude * cos(t - phase),
        }
    }
}

/// True if the piece of `curve` of size `size` (the diagonal of its box) lies parallel to the plane z = 0 of `frame`
/// by the rule for directions of the tolerance model: the sine of the angle between its direction (a line) or the
/// normal of its plane (a conic) and the plane, times `size`, is at most `tol`.
pub(crate) fn is_parallel(curve: &Curve, frame: &Frame, size: f64, tol: f64) -> bool {
    let normal = frame.z();
    match curve {
        Curve::Line(line) => line.direction().dot(normal).abs() * size <= tol,
        Curve::Circle(circle) => circle.frame().z().cross(normal).length() * size <= tol,
        Curve::Ellipse(ellipse) => ellipse.frame().z().cross(normal).length() * size <= tol,
    }
}

/// See [`crate::GeometricAlgorithmsCurve::plane_crossings`].
pub(crate) fn plane_crossings(curve: &Curve, t0: f64, t1: f64, frame: &Frame, tol: f64) -> Vec<f64> {
    assert!(
        t0 <= t1 && t0.is_finite() && t1.is_finite(),
        "a piece of a curve has a finite range t0 <= t1, got {t0} and {t1}"
    );
    assert!(tol > 0.0, "a tolerance is positive, got {tol}");
    let size = curve.bounding_box(t0, t1).diagonal();
    if is_parallel(curve, frame, size, tol) {
        return Vec::new();
    }
    // A sinusoid is zero at t = φ ± acos(−h₀ / R), from t0 on within a period; nowhere if it does not reach the
    // plane.
    let mut crossings = match Height::of(curve, frame) {
        Height::Linear { h0, rate } => vec![-h0 / rate],
        Height::Sinusoid { h0, amplitude, phase } => {
            let ratio = -h0 / amplitude;
            if ratio.abs() > 1.0 {
                return Vec::new();
            }
            let spread = acos(ratio);
            let first = representative_from(phase - spread, t0, TAU);
            if spread == 0.0 {
                vec![first]
            } else {
                vec![first, representative_from(phase + spread, t0, TAU)]
            }
        }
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
