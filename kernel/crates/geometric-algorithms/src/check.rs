//! The geometric check of an edge: how far the curve of a lane on its surface lies from the curve of the edge at the
//! same parameter. Without topology: it gets the geometry, and the caller compares with the tolerance.

use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval, Surface};
use std::cmp::Ordering;

use pm_numerics::{compare_exact, is_finite_range};

use crate::curve_distance::distance_samples;

/// See [`crate::GeometricAlgorithmsCurve::deviation_on_surface`].
pub(crate) fn deviation_on_surface(curve: &Curve, surface: &Surface, pcurve: &PCurve, t0: f64, t1: f64) -> f64 {
    assert!(
        is_finite_range(t0, t1),
        "a deviation is measured over a finite range t0 <= t1, got [{t0}, {t1}]"
    );
    let mut bounds = CurveEval::spans(curve, t0, t1);
    bounds.extend(PCurveEval::spans(pcurve, t0, t1));
    bounds.sort_by(|a, b| {
        compare_exact(
            *a,
            *b,
            "bounds of spans, sorted exactly: a tolerance would not be transitive, and equal ones are merged",
        )
    });
    bounds.dedup();
    worst_on_surface(curve, surface, pcurve, &distance_samples(&bounds)).0
}

/// See [`crate::GeometricAlgorithmsCurve::worst_on_surface`].
pub(crate) fn worst_on_surface(curve: &Curve, surface: &Surface, pcurve: &PCurve, at: &[f64]) -> (f64, f64) {
    assert!(!at.is_empty(), "a deviation is measured at one place at least");
    at.iter().fold((0.0, at[0]), |worst, &t| {
        let d = pcurve.eval_on(surface, t).dist(curve.eval(t));
        let farther = compare_exact(
            d,
            worst.0,
            "distances at the samples, of which the largest is the deviation; on a tie the first place stays",
        ) == Ordering::Greater;
        if farther { (d, t) } else { worst }
    })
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

    #[test]
    fn the_worst_place_of_a_rim_is_where_it_leaves_its_cylinder_farthest() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        // A rim that climbs from the circle to 0.1 above it over a turn: farthest at its end.
        let climbing = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.1 / TAU)));
        let (deviation, t) = worst_on_surface(&circle, &cylinder, &climbing, &[0.0, 1.0, TAU / 2.0, TAU]);
        assert!((deviation - 0.1).abs() < 1e-14, "{deviation}");
        assert_eq!(t, TAU);
        // The deviation over the samples of the spans is the same measure at more places.
        assert!((deviation_on_surface(&circle, &cylinder, &climbing, 0.0, TAU) - deviation).abs() < 1e-14);
        // On the surface the worst place is the first, of equal ones.
        let rim = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
        assert_eq!(worst_on_surface(&circle, &cylinder, &rim, &[0.5, 3.0]).1, 0.5);
    }
}
