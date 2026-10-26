//! The geometric check of an edge: how far the curve of a lane on its surface lies from the curve of the edge at the
//! same parameter. Without topology: it gets the geometry, and the caller compares with the tolerance.

use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval, Surface, SurfaceEval};

use crate::DISTANCE_SAMPLES;

/// See [`crate::GeometricAlgorithmsCurve::deviation_on_surface`].
pub(crate) fn deviation_on_surface(curve: &Curve, surface: &Surface, pcurve: &PCurve, t0: f64, t1: f64) -> f64 {
    assert!(
        t0 <= t1 && t0.is_finite() && t1.is_finite(),
        "a deviation is measured over a finite range t0 <= t1, got [{t0}, {t1}]"
    );
    let mut bounds = CurveEval::spans(curve, t0, t1);
    bounds.extend(PCurveEval::spans(pcurve, t0, t1));
    bounds.sort_by(f64::total_cmp);
    bounds.dedup();
    let deviation = |t: f64| {
        let uv = pcurve.eval(t);
        surface.eval(uv.x, uv.y).dist(curve.eval(t))
    };
    let mut worst = deviation(t0);
    for w in bounds.windows(2) {
        for k in 1..=DISTANCE_SAMPLES {
            let t = w[0] + (w[1] - w[0]) * k as f64 / DISTANCE_SAMPLES as f64;
            worst = worst.max(deviation(t));
        }
    }
    worst
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, Cylinder, Frame, Line2};
    use pm_numerics::{Vec2, Vec3};

    use super::*;

    #[test]
    fn a_rim_lies_on_its_cylinder_and_a_shifted_one_does_not() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let rim = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
        assert!(deviation_on_surface(&circle, &cylinder, &rim, 0.0, TAU) < 1e-14);
        let higher = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.1), Vec2::new(1.0, 0.0)));
        assert!((deviation_on_surface(&circle, &cylinder, &higher, 0.0, TAU) - 0.1).abs() < 1e-14);
    }
}
