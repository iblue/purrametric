//! The procedural cross section of a width: the ball whose contact points lie the width apart, its radius solved per
//! place, against the circle of the radius of a right angle where the angle between the supports does not change, and
//! on an edge where it does.

use std::f64::consts::{PI, SQRT_2};
use std::sync::Arc;

use pm_geometry::test_support::blend_fixtures::{box_parts, oblique_rim, seeds};
use pm_geometry::*;
use pm_numerics::{LINEAR_RESOLUTION, TARGET_DIVISOR};

use crate::prelude::*;

/// How close the fit comes to the closed form: its accuracy, doubled for the error between the places of measurement.
const FIT_MATCH: f64 = 2.0 * pm_numerics::FIT_ACCURACY;

/// How close an exact cross section comes to the closed form: the target of Newton.
const SECTION_MATCH: f64 = LINEAR_RESOLUTION / TARGET_DIVISOR;

/// The section of the width `width` with the curve `curve`.
fn width(width: Law, curve: BallCurve) -> Arc<BlendSection> {
    Arc::new(BlendSection::Ball {
        size: BallSize::Width(width),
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
    let first = Sample { at: 0.0, value: 2.0 };
    let last = Sample { at: 1.0, value: 3.0 };
    let length = 5.0;
    for law in [
        Law::Constant(first.value),
        Law::linear(first, last),
        Law::smooth(first, last),
    ] {
        let general = procedural(&front, &top, width(law.clone(), BallCurve::Arc), &edge, (0.0, length));
        let special = procedural(
            &front,
            &top,
            Arc::new(BlendSection::circular(law.scaled(1.0 / SQRT_2))),
            &edge,
            (0.0, length),
        );
        assert_eq!(general.profile(), SectionProfile::Circle);
        for u in [0.0, 1.7, length] {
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
            let gap = a.contacts[0].position - a.contacts[1].position;
            let rate = a.contact_rates[0] - a.contact_rates[1];
            assert!((gap.length() - law.at(u / length)).abs() < SECTION_MATCH);
            assert!((gap.normalized().unwrap().dot(rate) * length - law.derivative(u / length)).abs() < SECTION_MATCH);
            for v in [-0.9, -0.3, 0.0, 0.5, 0.9] {
                assert!(
                    general.eval(u, v).dist(special.eval(u, v)) < FIT_MATCH,
                    "the surface at {u}, {v}"
                );
            }
        }
    }
}

/// Continuing either linear course by the length of the Edge
/// reaches zero. The regular sections end before the sign changes.
#[test]
fn radius_and_width_have_the_same_limit_on_extension() {
    let (front, top, edge) = box_parts();
    let length = 5.0;
    let law = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 });
    for section in [
        width(law.clone(), BallCurve::Arc),
        Arc::new(BlendSection::circular(law.scaled(1.0 / SQRT_2))),
    ] {
        let surface = procedural(&front, &top, section, &edge, (0.0, length));
        let build = super::Build::of_surface(&surface);
        let seed = build.first().unwrap();
        let before = build.solve(-length / 2.0, seed.x).unwrap();
        assert!((before.radius - 0.5 / SQRT_2).abs() < SECTION_MATCH);
        for at in [-length, -2.0 * length] {
            assert!(matches!(
                build.solve(at, seed.x),
                Err(pm_numerics::SolveError::NotConverged)
            ));
        }
    }
}

#[test]
fn a_width_on_an_edge_whose_angle_changes_keeps_its_contact_points_the_width_apart() {
    let (mantle, cut, rim) = oblique_rim();
    for curve in [
        BallCurve::Arc,
        BallCurve::Conic {
            rho: Law::Constant(0.6),
        },
    ] {
        let surface = procedural(
            &mantle,
            &cut,
            width(Law::Constant(1.5), curve.clone()),
            &rim,
            (0.0, 2.0 * PI),
        );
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
    let section = width(Law::Constant(1.5), BallCurve::Arc);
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
