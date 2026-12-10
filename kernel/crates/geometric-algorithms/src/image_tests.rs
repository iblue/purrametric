//! Tests of the images of curves along a direction ([`crate::GeometricAlgorithmsCurve::image_along`]).

use std::f64::consts::PI;
use std::sync::Arc;

use pm_geometry::{Circle, Curve, CurveEval, Cylinder, Frame, Line, NurbsCurve2, PCurve, Plane, Surface, SurfaceCurve};
use pm_numerics::{FIT_ACCURACY, Vec2, Vec3};

use crate::GeometricAlgorithmsCurve;
use crate::create::{FitEnds, fitted_curve};

/// The plane z = 0.
fn ground() -> Plane {
    Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"))
}

/// The point `p` moved along `d` onto `plane`.
fn moved(p: Vec3, d: Vec3, plane: &Plane) -> Vec3 {
    p + d * plane.distance_along(p, d)
}

/// The largest distance of the image from the moved points of `curve` over [t0, t1], at 33 places.
fn largest_gap(curve: &Curve, (t0, t1): (f64, f64), d: Vec3, plane: &Plane) -> f64 {
    let image = curve
        .image_along(t0, t1, d, plane)
        .expect("converges")
        .expect("a regular image");
    (0..=32)
        .map(|k| t0 + (t1 - t0) * k as f64 / 32.0)
        .map(|t| image.curve.eval(image.at(t)).dist(moved(curve.eval(t), d, plane)))
        .fold(0.0, f64::max)
}

#[test]
fn a_line_has_its_exact_image() {
    let d = Vec3::new(1.0, 0.0, 1.0).normalized().expect("not zero");
    let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 2.0), Vec3::Y));
    let image = line
        .image_along(0.0, 3.0, d, &ground())
        .expect("converges")
        .expect("a regular image");
    assert_eq!(image.deviation, 0.0);
    assert!(largest_gap(&line, (0.0, 3.0), d, &ground()) < 1e-12);
    assert!((image.source(image.at(1.7)) - 1.7).abs() < 1e-12);
}

#[test]
fn an_arc_whose_plane_holds_the_direction_is_taken_by_its_fit() {
    // An arc in the plane y = 0 between 10° and 80°: its image along z is a segment of the x axis.
    let circle = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).expect("a frame"),
        2.0,
    ));
    let range = (PI / 18.0, 4.0 * PI / 9.0);
    let image = circle
        .image_along(range.0, range.1, Vec3::Z, &ground())
        .expect("converges")
        .expect("regular");
    assert!(image.deviation > 0.0 && image.deviation <= FIT_ACCURACY);
    assert!(largest_gap(&circle, range, Vec3::Z, &ground()) <= 2.0 * FIT_ACCURACY);
    // The ends are held: the image starts and ends at the images of the ends of the arc.
    for t in [range.0, range.1] {
        assert!(
            image
                .curve
                .eval(image.at(t))
                .dist(moved(circle.eval(t), Vec3::Z, &ground()))
                < 1e-12
        );
    }
}

#[test]
fn an_exact_image_agrees_with_the_image_of_the_fit() {
    // A circle tilted against the direction: its exact image, an ellipse, against the image of its fit.
    let tilted = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 1.0, 2.0), Vec3::X).expect("a frame");
    let circle = Curve::Circle(Circle::new(tilted, 1.5));
    let range = (0.2, 2.9);
    let exact = circle
        .image_along(range.0, range.1, Vec3::Z, &ground())
        .expect("converges")
        .expect("regular");
    assert_eq!(exact.deviation, 0.0);
    let (fit, deviation) = fitted_curve(&circle, range.0, range.1, FitEnds::Held).expect("converges");
    let (of_fit, scale, shift) = Curve::Nurbs(Arc::new(fit))
        .projected_along(Vec3::Z, &ground())
        .expect("regular");
    for k in 0..=16 {
        let t = range.0 + (range.1 - range.0) * k as f64 / 16.0;
        let gap = exact.curve.eval(exact.at(t)).dist(of_fit.eval(scale * t + shift));
        assert!(gap <= deviation + 1e-12, "{gap} at {t}");
    }
}

#[test]
fn a_helix_is_taken_by_its_fit() {
    let cylinder = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let line = NurbsCurve2::from_c2_quintics(
        &[0.0, 1.0],
        &[std::array::from_fn(|k| Vec2::new(k as f64, 0.6 * k as f64))],
        None,
    )
    .expect("regular");
    let helix = Curve::Surface(Arc::new(SurfaceCurve::new(cylinder, PCurve::Nurbs2(Arc::new(line)))));
    let image = helix
        .image_along(0.0, 1.0, Vec3::Z, &ground())
        .expect("converges")
        .expect("regular");
    assert!(image.deviation > 0.0 && image.deviation <= FIT_ACCURACY);
    assert!(largest_gap(&helix, (0.0, 1.0), Vec3::Z, &ground()) <= 2.0 * FIT_ACCURACY);
}
