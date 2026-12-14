//! The procedural cross section of a width: the ball whose contact points lie the width apart, its radius solved per
//! place, against the circle of the radius of a right angle where the angle between the supports does not change, and
//! on an edge where it does.

use std::f64::consts::{PI, SQRT_2};
use std::sync::Arc;

use pm_geometry::test_support::blend_fixtures::{box_parts, seeds};
use pm_geometry::test_support::plane;
use pm_geometry::*;
use pm_numerics::{LINEAR_RESOLUTION, TARGET_DIVISOR, Vec3};

use crate::prelude::*;

/// How close the fit comes to the closed form: its accuracy, doubled for the error between the places of measurement.
const FIT_MATCH: f64 = 2.0 * pm_numerics::FIT_ACCURACY;

/// How close an exact cross section comes to the closed form: the target of Newton.
const SECTION_MATCH: f64 = LINEAR_RESOLUTION / TARGET_DIVISOR;

/// The section of the width `width` with the curve `curve`.
fn width(width: f64, curve: BallCurve) -> Arc<BlendSection> {
    Arc::new(BlendSection::Ball {
        size: BallSize::Width(Law::Constant(width)),
        curve,
    })
}

/// The procedural blend of `section` between `left` and `right` along `edge` over `range`, the centre on the negative
/// side of both.
fn procedural(
    left: &Surface,
    right: &Surface,
    section: Arc<BlendSection>,
    edge: &Curve,
    range: (f64, f64),
) -> BlendSurface {
    BlendSurface::new(
        BlendSupport::Surface(left.clone(), NormalSide::Negative),
        BlendSupport::Surface(right.clone(), NormalSide::Negative),
        section,
        edge.clone(),
        range.0,
        range.1,
        BlendStart::Edge(seeds(left, right, edge, range.0)),
    )
    .expect("the ball of the width fits")
}

#[test]
fn a_width_at_a_right_angle_is_the_circle_of_its_radius() {
    let (front, top, edge) = box_parts();
    let general = procedural(&front, &top, width(2.0, BallCurve::Arc), &edge, (0.0, 5.0));
    let special = procedural(
        &front,
        &top,
        Arc::new(BlendSection::circular(Law::Constant(2.0 / SQRT_2))),
        &edge,
        (0.0, 5.0),
    );
    assert_eq!(general.profile(), SectionProfile::Circle);
    for u in [0.0, 1.7, 5.0] {
        let (a, b) = (
            general.section_at(u).expect("a width"),
            special.section_at(u).expect("a circle"),
        );
        assert!(a.ball.dist(b.ball) < SECTION_MATCH, "the centre at {u}");
        for i in 0..2 {
            assert!(
                a.contacts[i].position.dist(b.contacts[i].position) < SECTION_MATCH,
                "the contact {i} at {u}"
            );
        }
        assert!((a.contacts[0].position.dist(a.contacts[1].position) - 2.0).abs() < SECTION_MATCH);
        for v in [-0.9, -0.3, 0.0, 0.5, 0.9] {
            assert!(
                general.eval(u, v).dist(special.eval(u, v)) < FIT_MATCH,
                "the surface at {u}, {v}"
            );
        }
    }
}

/// The rim of a cylinder of radius 5 about z cut by the plane through (0, 0, 3) tilted by [`TILT`] about the y axis,
/// the material inside and below: the angle between the supports changes along the edge, an ellipse.
fn oblique_rim() -> (Surface, Surface, Curve) {
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let (s, c) = pm_numerics::sin_cos(TILT);
    let normal = Vec3::new(s, 0.0, c);
    let cut = plane(Vec3::new(0.0, 0.0, 3.0), normal);
    let frame = Frame::new(Vec3::new(0.0, 0.0, 3.0), normal, Vec3::new(c, 0.0, -s)).expect("a frame");
    (mantle, cut, Curve::Ellipse(Ellipse::new(frame, 5.0 / c, 5.0)))
}

/// The tilt of the plane of [`oblique_rim`] against the axis of the cylinder.
const TILT: f64 = 0.35;

#[test]
fn a_width_on_an_edge_whose_angle_changes_keeps_its_contact_points_the_width_apart() {
    let (mantle, cut, rim) = oblique_rim();
    for curve in [
        BallCurve::Arc,
        BallCurve::Conic {
            rho: Law::Constant(0.6),
        },
    ] {
        let surface = procedural(&mantle, &cut, width(1.5, curve.clone()), &rim, (0.0, 2.0 * PI));
        let mut radii = Vec::new();
        for k in 0..16 {
            let u = 2.0 * PI * k as f64 / 16.0;
            let c = surface.section_at(u).expect("a cross section");
            let (l, r) = (c.contacts[0].position, c.contacts[1].position);
            assert!(
                (l.dist(r) - 1.5).abs() < SECTION_MATCH,
                "{curve:?} at {u}: the width {}",
                l.dist(r)
            );
            // Both contact points are feet of one ball.
            let radius = l.dist(c.ball);
            assert!(
                (r.dist(c.ball) - radius).abs() < SECTION_MATCH,
                "{curve:?} at {u}: one ball"
            );
            radii.push(radius);
            // The surface meets the contact points where the profile places them and touches the supports there.
            for (i, support) in [&mantle, &cut].into_iter().enumerate() {
                let v = c.contacts[i].v;
                assert!(
                    surface.eval(u, v).dist(c.contacts[i].position) < FIT_MATCH,
                    "{curve:?} at {u}: {i}"
                );
                let uv = support
                    .uv_of(c.contacts[i].position, c.contacts[i].uv)
                    .expect("on the support");
                assert!(surface.normal(u, v).cross(support.normal(uv.x, uv.y)).length() < 1e-5);
            }
        }
        // The angle between the supports changes along the ellipse, and the radius with it.
        let (least, most) = radii
            .iter()
            .fold((f64::INFINITY, 0.0_f64), |(a, b), &r| (a.min(r), b.max(r)));
        assert!(most - least > 1e-3, "{curve:?}: the radius varies, {least} to {most}");
        assert_eq!(surface.band_folds(0.0, 2.0 * PI), None);
    }
}

#[test]
fn the_contact_points_of_a_width_before_its_surface_lie_the_width_apart() {
    let (mantle, cut, rim) = oblique_rim();
    let section = width(1.5, BallCurve::Arc);
    let [l, r] = BlendSurface::contact_points(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(cut.clone(), NormalSide::Negative),
        section,
        rim.clone(),
        (0.0, 2.0 * PI),
        1.0,
        seeds(&mantle, &cut, &rim, 1.0),
    )
    .expect("the ball of the width fits");
    assert!((l.dist(r) - 1.5).abs() < SECTION_MATCH);
}
