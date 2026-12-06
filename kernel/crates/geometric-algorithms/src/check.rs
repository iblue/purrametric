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
    if is_defined_by(curve, surface, pcurve) {
        return 0.0;
    }
    sampled_deviation(curve, surface, pcurve, t0, t1)
}

/// The deviation at the samples of the spans of both curves, the measure the proof of [`is_defined_by`] replaces
/// where it applies.
fn sampled_deviation(curve: &Curve, surface: &Surface, pcurve: &PCurve, t0: f64, t1: f64) -> f64 {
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
    sampled_worst(curve, surface, pcurve, &distance_samples(&bounds)).0
}

/// True if `curve` is defined as `pcurve` on `surface`: a curve on a surface whose surface and curve in the parameter
/// plane are equal to these. Its point at every parameter is then the surface at the point of the curve in the
/// parameter plane, both evaluated by the same functions on the same values: the deviation is exactly zero at every
/// parameter, so no sample is needed to know it.
///
/// # Cost
/// A comparison of two surfaces and two curves in the parameter plane, O(1) for shared definitions and for analytic
/// values, O(data) for equal values that are not shared.
fn is_defined_by(curve: &Curve, surface: &Surface, pcurve: &PCurve) -> bool {
    matches!(curve, Curve::Surface(on) if on.surface() == surface && on.pcurve() == pcurve)
}

/// See [`crate::GeometricAlgorithmsCurve::worst_on_surface`].
pub(crate) fn worst_on_surface(curve: &Curve, surface: &Surface, pcurve: &PCurve, at: &[f64]) -> (f64, f64) {
    assert!(!at.is_empty(), "a deviation is measured at one place at least");
    if is_defined_by(curve, surface, pcurve) {
        return (0.0, at[0]);
    }
    sampled_worst(curve, surface, pcurve, at)
}

/// The largest distance at the places `at` and the first place where it is measured, by evaluation.
fn sampled_worst(curve: &Curve, surface: &Surface, pcurve: &PCurve, at: &[f64]) -> (f64, f64) {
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

    #[test]
    fn a_curve_defined_as_the_curve_of_a_lane_on_its_surface_has_no_deviation_as_the_samples_measure() {
        // The proof against the general case: the samples of the same curve on the same surface measure exactly zero
        // too, over the rim of a cylinder as a curve on it, and a curve on a surface with another curve in the
        // parameter plane is measured.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let rim = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.5), Vec2::new(1.0, 0.0)));
        let curve = Curve::Surface(std::sync::Arc::new(pm_geometry::SurfaceCurve::new(
            cylinder.clone(),
            rim.clone(),
        )));
        assert!(is_defined_by(&curve, &cylinder, &rim));
        assert_eq!(deviation_on_surface(&curve, &cylinder, &rim, 0.0, TAU), 0.0);
        assert_eq!(sampled_deviation(&curve, &cylinder, &rim, 0.0, TAU), 0.0);
        assert_eq!(worst_on_surface(&curve, &cylinder, &rim, &[0.5, 3.0]), (0.0, 0.5));
        let higher = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.6), Vec2::new(1.0, 0.0)));
        assert!(!is_defined_by(&curve, &cylinder, &higher));
        assert!((deviation_on_surface(&curve, &cylinder, &higher, 0.0, TAU) - 0.1).abs() < 1e-14);
        let wider = Surface::Cylinder(Cylinder::new(frame, 2.5));
        assert!(!is_defined_by(&curve, &wider, &rim));
        assert!(!is_defined_by(&Curve::Circle(Circle::new(frame, 2.0)), &cylinder, &rim));
    }
}
