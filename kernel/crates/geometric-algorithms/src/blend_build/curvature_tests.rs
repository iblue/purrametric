//! The curvature-continuous station at a solution of the system of a ball ([`pm_geometry::CurvatureStation`]): its
//! springs, and its rates against differences of its neighbours along the edge, in both directions along the edge with
//! the supports in either order.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_geometry::test_support::blend_fixtures::{oblique_rim, seeds};
use pm_geometry::*;

use super::Build;
use crate::prelude::*;

mod closing;
mod thin;
mod tip;
mod transverse;

/// The radius of the ball of the blend.
const BALL: f64 = 1.5;

/// The ball between `left` and `right` along `edge` from zero to `end`. The centre is on the negative side of both.
fn ball_blend(left: &Surface, right: &Surface, edge: &Curve, size: BallSize, end: f64) -> BlendSurface {
    ball_over(left, right, edge, size, (0.0, end))
}

/// A ball on an oriented interval of the Edge with the centre on the negative side of both supports.
fn ball_over(left: &Surface, right: &Surface, edge: &Curve, size: BallSize, (start, end): (f64, f64)) -> BlendSurface {
    BlendSurface::new(
        BlendSupport::Surface(left.clone(), NormalSide::Negative),
        BlendSupport::Surface(right.clone(), NormalSide::Negative),
        Arc::new(BlendSection::Ball {
            size,
            curve: BallCurve::Arc,
        }),
        edge.clone(),
        start,
        end,
        BlendStart::Edge(seeds(left, right, edge, start)),
    )
    .expect("the ball fits")
}

#[test]
fn the_rates_of_a_curvature_station_are_those_of_differences_of_its_neighbours_in_both_directions() {
    // On the oblique rim the angle between the supports and the curvature of the trace of the cylinder change along the
    // edge, so every part of the station moves. The rates of the lengths, of κ and of the points at fixed normalized
    // places, beyond the springs too, against central differences of the stations at u ± h marched from u. The same
    // blend along the reversed edge with the supports swapped is the same station at 2π − u from the other spring:
    // its lengths reversed, its point at w that at −w, its rates negated.
    let (mantle, cut, rim) = oblique_rim();
    let (forward, backward) = (
        ball_blend(&mantle, &cut, &rim, BallSize::Radius(Law::Constant(BALL)), 2.0 * PI),
        ball_blend(
            &cut,
            &mantle,
            &rim.reversed(),
            BallSize::Radius(Law::Constant(BALL)),
            2.0 * PI,
        ),
    );
    let (ahead, behind) = (Build::of_surface(&forward), Build::of_surface(&backward));
    let (first_ahead, first_behind) = (
        ahead.first().expect("a first section"),
        behind.first().expect("a first section"),
    );
    let h = 1e-4;
    let places = [-1.3, -1.0, -0.4, 0.0, 0.5, 1.0, 1.3];
    for shape in [0.3, 0.5, 1.0] {
        for u in [0.4, 1.3, 2.6, 4.1, 5.5] {
            let case = format!("shape {shape} at {u}");
            let station = |b: &Build, from: &SectionSolution, supports: [&Surface; 2], u: f64| {
                let s = b.march(from, u).expect("a cross section");
                (s, CurvatureStation::at(supports, &s, shape).expect("a station"))
            };
            let forward = [&mantle, &cut];
            let (s, here) = station(&ahead, &first_ahead, forward, u);
            let ((_, next), (_, previous)) = (station(&ahead, &s, forward, u + h), station(&ahead, &s, forward, u - h));
            assert!(
                here.arc.point_normalized(-1.0).dist(s.contacts[0]) < 1e-9,
                "{case}: the left spring"
            );
            assert!(
                here.arc.point_normalized(1.0).dist(s.contacts[1]) < 1e-9,
                "{case}: the right spring"
            );
            for k in 0..3 {
                let expected = (next.arc.lengths()[k] - previous.arc.lengths()[k]) / (2.0 * h);
                let got = here.rate.lengths()[k];
                assert!(
                    (got - expected).abs() < 1e-6,
                    "{case}: length {k}, {got} against {expected}"
                );
            }
            let kappa = |c: &CurvatureStation| 1.0 / c.arc.middle_radius();
            let expected = (kappa(&next) - kappa(&previous)) / (2.0 * h);
            assert!(
                (here.rate.middle_curvature() - expected).abs() < 1e-6,
                "{case}: κ, {} against {expected}",
                here.rate.middle_curvature()
            );
            let (_, there) = station(&behind, &first_behind, [&cut, &mantle], 2.0 * PI - u);
            for k in 0..3 {
                assert!(
                    (there.arc.lengths()[2 - k] - here.arc.lengths()[k]).abs() < 1e-9,
                    "{case}: length {k} from the other spring"
                );
            }
            for w in places {
                let expected = (next.arc.point_normalized(w) - previous.arc.point_normalized(w)) * (0.5 / h);
                let got = here.arc.point_normalized_rate(&here.rate, w);
                assert!(
                    (got - expected).length() < 1e-6,
                    "{case}: w {w}, {got:?} against {expected:?}"
                );
                // With shape 1 the one joint is the end of the transition from one spring in one station and from the
                // other in the other: they agree within the target of Newton of the layout.
                assert!(
                    there.arc.point_normalized(-w).dist(here.arc.point_normalized(w)) < 1e-8,
                    "{case}: w {w} from the other spring, {}",
                    there.arc.point_normalized(-w).dist(here.arc.point_normalized(w))
                );
                let reversed = there.arc.point_normalized_rate(&there.rate, -w);
                assert!(
                    (reversed + got).length() < 1e-7,
                    "{case}: w {w}, the rate from the other spring {reversed:?} against {got:?}"
                );
            }
            assert!(here.rate.lengths()[0].abs() > 1e-3, "{case}: a rate worth testing");
        }
    }
}

/// Two equal perpendicular cylinders meet tangentially at the pole.
/// The spring ball and both contacts have a common limiting plane.
/// Only one cylinder curves along X there.
#[test]
fn the_two_springs_of_a_fading_joint_have_different_limiting_forms() {
    use pm_numerics::{LINEAR_RESOLUTION, Vec3, atan2, sqrt};

    // The middle radius at the right angle is half the cylinder radius.
    const R: f64 = 6.0;
    const SHAPE: f64 = 0.5;
    let r = R * curvature_spring_ratio(SHAPE) / 2.0;
    let a = R - r;
    let supports = [(-Vec3::Y, Vec3::X), (Vec3::X, Vec3::Y)]
        .map(|(axis, x)| Surface::Cylinder(Cylinder::new(Frame::new(Vec3::ZERO, axis, x).unwrap(), R)));
    let curvatures = supports.each_ref().map(|cylinder| {
        let d = cylinder.derivatives(PI / 2.0, 0.0, 2);
        assert!(d.normal().unwrap().coincides(Vec3::Z, pm_numerics::ANGULAR_RESOLUTION));
        let direction = d.parameters_of(Vec3::X).unwrap();
        d.fundamental_forms().unwrap().normal_curvature(direction).abs()
    });
    for (got, expected) in curvatures.into_iter().zip([1.0 / R, 0.0]) {
        assert!((got - expected).abs() * R * R < LINEAR_RESOLUTION);
    }

    // For a small turn θ the spring curvature tends to k = 1/(2R).
    // Dividing the sum of the three lengths by θ gives
    // 1/(κ + k) + 1/(2κ) = r for the limiting middle curvature κ.
    let k = 1.0 / (2.0 * R);
    let b = 3.0 - 2.0 * r * k;
    let middle = (b + sqrt(b * b + 8.0 * r * k)) / (4.0 * r);
    // Each transition has length θ/(2(κ+k)) with θ ≈ √2 c.
    let threshold = sqrt(2.0) * (middle + k) * LINEAR_RESOLUTION;
    for c in [0.5, 2.0 * threshold, threshold / 2.0] {
        let s = sqrt(1.0 - c * c);
        let phi = atan2(s, c);
        let velocity = -c / s;
        let mut ball = SectionSolution {
            u: c,
            x: [phi, -a * c, phi, a * c],
            rate: [-1.0 / s, -a, -1.0 / s, a],
            ball: Vec3::new(c, c, s) * a,
            ball_rate: Vec3::new(1.0, 1.0, velocity) * a,
            radius: r,
            radius_rate: 0.0,
            radius_accel: 0.0,
            contacts: [Vec3::new(R * c, a * c, R * s), Vec3::new(a * c, R * c, R * s)],
            contact_rates: [Vec3::new(R, a, R * velocity), Vec3::new(a, R, R * velocity)],
        };
        let mut faces = supports.each_ref();
        for _ in 0..2 {
            let station = CurvatureStation::at(faces, &ball, SHAPE);
            if c < threshold {
                assert!(matches!(station, Err(LayoutError::NoLayout)));
            } else {
                let station = station.unwrap();
                if c <= 2.0 * threshold {
                    assert!((1.0 / station.arc.middle_radius() - middle).abs() * R * R < LINEAR_RESOLUTION);
                }
                // Project the transverse tangent onto the cylinder meridian.
                // Its squared projection is s²/(1+s²) on both supports.
                let jet = SpringJet {
                    curvature: s * s / ((1.0 + s * s) * R),
                    rate: 0.0,
                };
                let expected = CurvatureArc::layout(ball.ball, ball.contacts, [jet; 2], SHAPE, false).unwrap();
                for (got, want) in station.arc.lengths().into_iter().zip(expected.lengths()) {
                    assert!((got - want).abs() < LINEAR_RESOLUTION);
                }
            }
            faces.reverse();
            ball.x.rotate_left(2);
            ball.rate.rotate_left(2);
            ball.contacts.reverse();
            ball.contact_rates.reverse();
        }
    }
}
