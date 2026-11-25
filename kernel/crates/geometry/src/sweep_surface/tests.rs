use std::f64::consts::{FRAC_PI_4, PI};

use super::*;
use crate::ellipse::Ellipse;
use crate::extrusion::ExtrusionSurface;
use crate::knots::KnotVector;
use crate::nurbs::NurbsCurve;
use crate::test_support::*;

fn plane_frame() -> Frame {
    Frame::new(Vec3::new(0.5, -1.0, 0.25), Vec3::Z, Vec3::X).expect("not parallel")
}

/// A circle of radius 0.4 about the spine at `at`, in its normal plane.
fn ring_about(spine: &Curve, binormal: Vec3, at: f64, radius: f64) -> Curve {
    let tangent = spine.derivative(at).normalized().expect("a tangent");
    let frame = Frame::new(spine.eval(at), tangent, binormal).expect("not parallel");
    Curve::Circle(Circle::new(frame, radius))
}

/// An ellipse in an oblique plane through the spine at `at`, off its centre: the general profile.
fn oblique_about(spine: &Curve, at: f64) -> Curve {
    let p = spine.eval(at);
    let frame = Frame::new(
        p + Vec3::new(0.1, 0.05, 0.2),
        Vec3::new(0.3, 0.2, 1.0),
        Vec3::new(1.0, 0.1, 0.0),
    )
    .expect("not parallel");
    Curve::Ellipse(Ellipse::new(frame, 0.35, 0.2))
}

fn line_spine() -> Curve {
    Curve::Line(Line::new(Vec3::new(1.0, 2.0, 0.25), Vec3::new(0.6, 0.8, 0.0)))
}

fn circle_spine() -> Curve {
    Curve::Circle(Circle::new(plane_frame(), 3.0))
}

fn ellipse_spine() -> Curve {
    Curve::Ellipse(Ellipse::new(plane_frame(), 4.0, 2.5))
}

/// A planar cubic with two knot intervals, an S with an inflection.
fn nurbs_spine() -> Curve {
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(0.0, 0.0, 0.25),
        Vec3::new(2.0, 1.0, 0.25),
        Vec3::new(4.0, -1.0, 0.25),
        Vec3::new(6.0, 1.5, 0.25),
        Vec3::new(8.0, 0.0, 0.25),
    ];
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ))
}

/// Sweeps along every type of spine, with and without twist, with a ring and an oblique profile.
fn sweeps() -> Vec<(SweepSurface, f64)> {
    let mut out = Vec::new();
    for (spine, at) in [
        (line_spine(), 0.5),
        (circle_spine(), 0.7),
        (ellipse_spine(), 1.2),
        (nurbs_spine(), 0.3),
    ] {
        for twist in [Twist::Rate(0.0), Twist::Rate(0.6), Twist::Rate(-1.3)] {
            out.push((
                SweepSurface::new(ring_about(&spine, Vec3::Z, at, 0.4), spine.clone(), Vec3::Z, at, twist),
                at,
            ));
            out.push((
                SweepSurface::new(oblique_about(&spine, at), spine.clone(), -Vec3::Z, at, twist),
                at,
            ));
        }
    }
    out
}

#[test]
fn the_profile_lies_where_it_is_given() {
    for (s, at) in sweeps() {
        for u in [0.0, 1.0, 2.5, 4.0] {
            assert!(s.eval(u, at).dist(s.profile().eval(u)) < 1e-12, "{s}");
        }
    }
}

#[test]
fn derivatives_match_differences() {
    for (s, at) in sweeps() {
        // Within the knots of the NURBS spine: its cubic extension has derivatives too steep for the differences.
        for (u, dv) in [(0.3, 0.0), (2.0, 0.45), (5.0, -0.25)] {
            check_surface_derivatives(&s, u, at + dv);
        }
    }
}

#[test]
fn the_fourth_derivatives_match_the_differences_of_the_third() {
    for (s, at) in sweeps() {
        for (u, dv) in [(0.3, 0.0), (2.0, 0.45), (5.0, -0.25)] {
            check_fourth_derivatives(&s, u, at + dv);
        }
    }
}

#[test]
fn a_sweep_of_a_rational_profile_has_no_fourth_derivatives() {
    // A quarter circle as a rational quadratic: its fourth derivative has no closed form here.
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(1.0, 2.0, 0.65),
        Vec3::new(1.0, 2.0, 1.05),
        Vec3::new(1.4, 2.0, 1.05),
    ];
    let profile = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, vec![1.0, w, 1.0]).expect("regular"),
    ));
    let s = SweepSurface::new(profile, line_spine(), Vec3::Z, 0.5, Twist::Rate(0.6));
    assert!(s.fourth_derivatives(0.4, 0.7).is_none());
}

#[test]
fn the_speed_along_the_spine_and_the_normal_follow_the_formulas() {
    // On a perpendicular profile: |S_v · T| = |P′|·(1 − κ·x) and the normal along a(c′ × T) + rate·(c′ · r)·T.
    let spine = circle_spine();
    let rate = 0.7;
    let s = SweepSurface::new(
        ring_about(&spine, Vec3::Z, 0.0, 0.5),
        spine.clone(),
        Vec3::Z,
        0.0,
        Twist::Rate(rate),
    );
    for (u, v) in [(0.2, 0.1), (1.9, 1.0), (4.0, -0.8)] {
        let m = s.motion().moving(v, 0);
        let d = s.derivatives(u, v, 1);
        let r = d.at(0, 0) - m.point[0];
        let normal = Vec3::Z.cross(m.tangent);
        let x = r.dot(normal);
        let kappa = 1.0 / 3.0;
        let speed = spine.derivative(v).length();
        assert!((d.at(0, 1).dot(m.tangent) - speed * (1.0 - kappa * x)).abs() < 1e-12);
        let c = d.at(1, 0);
        let expected = c.cross(m.tangent) * (1.0 - kappa * x) + m.tangent * (rate * c.dot(r));
        assert!(expected.normalized().expect("regular").dist(s.normal(u, v)) < 1e-12);
    }
}

#[test]
fn box_and_cone_contain_the_region() {
    for (s, at) in sweeps() {
        for (u0, u1, v0, v1) in [(0.2, 1.3, -0.4, 0.3), (0.0, TAU, -0.2, 0.25), (3.0, 3.4, 0.05, 0.1)] {
            check_surface_bounds(&s, Box2::new(Vec2::new(u0, at + v0), Vec2::new(u1, at + v1)));
        }
    }
}

#[test]
fn the_bounds_shrink_with_the_region() {
    for (s, at) in sweeps() {
        let region = Box2::new(Vec2::new(0.5, at - 0.2), Vec2::new(1.5, at + 0.2));
        let mut b = s.bounding_box(region).diagonal();
        let mut cone = s.normal_cone(region).half_angle();
        let mut r = region;
        for _ in 0..10 {
            r = r.quarters()[1];
            let (nb, nc) = (s.bounding_box(r).diagonal(), s.normal_cone(r).half_angle());
            assert!(nb < b * 0.75, "{s}: the box of a quarter, {nb}, against {b}");
            assert!(nc <= cone, "{s}: the cone of a quarter, {nc}, against {cone}");
            check_surface_bounds(&s, r);
            (b, cone) = (nb, nc);
        }
        // The oblique profile runs nearly along the spine at places, where the normal is short against the boxes it
        // comes from: the cone shrinks with the region, from a larger start.
        assert!(cone < 0.1, "{s}: the cone of a small region is narrow, got {cone}");
    }
}

#[test]
fn the_derivative_bounds_hold() {
    for (s, at) in sweeps() {
        let region = Box2::new(Vec2::new(0.5, at - 0.3), Vec2::new(2.0, at + 0.2));
        check_surface_derivative_bounds(&s, region, Vec2::new(3.0, 3.0));
    }
}

#[test]
fn transformed_keeps_the_parametrization_also_in_a_mirror() {
    for (s, at) in sweeps() {
        check_surface_transform(&s, &motion(), 0.4, at - 0.2);
        check_surface_transform(&s, &reflection(), 2.0, at + 0.3);
    }
}

#[test]
fn a_straight_sweep_without_twist_is_the_extrusion() {
    let spine = line_spine();
    let profile = oblique_about(&spine, 0.5);
    let s = SweepSurface::new(profile.clone(), spine, Vec3::Z, 0.5, Twist::Rate(0.0));
    let e = ExtrusionSurface::new(profile, Vec3::new(0.6, 0.8, 0.0));
    for (u, v) in [(0.0, 0.5), (1.0, 2.0), (4.0, -3.0)] {
        assert!(s.eval(u, v).dist(e.eval(u, v - 0.5)) < 1e-12);
        assert!(s.normal(u, v).dist(e.normal(u, v - 0.5)) < 1e-12);
    }
}

#[test]
fn a_ring_about_a_straight_spine_is_a_cylinder_at_every_twist() {
    let spine = line_spine();
    let axis = Line::new(Vec3::new(1.0, 2.0, 0.25), Vec3::new(0.6, 0.8, 0.0));
    for rate in [0.0, 0.8, -2.5] {
        let s = SweepSurface::new(
            ring_about(&spine, Vec3::Z, 0.5, 0.4),
            spine.clone(),
            Vec3::Z,
            0.5,
            Twist::Rate(rate),
        );
        let frame = Frame::new(axis.origin(), axis.direction(), Vec3::Z).expect("not parallel");
        let cylinder = Cylinder::new(frame, 0.4);
        for (u, v) in [(0.0, 0.5), (1.0, 2.0), (4.0, -3.0)] {
            let p = s.eval(u, v);
            let (d, gradient) = crate::eval::AnalyticSurface::signed_distance(&cylinder, p);
            assert!(d.abs() < 1e-12, "on the cylinder, off by {d}");
            assert!(s.normal(u, v).cross(gradient).length() < 1e-12);
        }
    }
}

#[test]
fn a_ring_about_a_circular_spine_without_twist_is_a_torus() {
    let spine = circle_spine();
    let s = SweepSurface::new(
        ring_about(&spine, Vec3::Z, 0.7, 0.5),
        spine,
        Vec3::Z,
        0.7,
        Twist::Rate(0.0),
    );
    let torus = Torus::new(plane_frame(), 3.0, 0.5);
    for (u, v) in [(0.0, 0.5), (1.0, 2.0), (4.0, -3.0)] {
        let p = s.eval(u, v);
        let (d, gradient) = crate::eval::AnalyticSurface::signed_distance(&torus, p);
        assert!(d.abs() < 1e-12, "on the torus, off by {d}");
        assert!(s.normal(u, v).cross(gradient).length() < 1e-12);
    }
}

#[test]
fn the_arc_length_of_an_ellipse_and_a_nurbs_spine_is_that_of_the_quadrature() {
    for (spine, at) in [(ellipse_spine(), 1.2), (nurbs_spine(), 0.3)] {
        let s = SweepSurface::new(
            ring_about(&spine, Vec3::Z, at, 0.3),
            spine.clone(),
            Vec3::Z,
            at,
            Twist::Rate(0.5),
        );
        for v in [at, at + 0.01, at + 0.6, at - 0.25, 0.95, 1.4, -0.2] {
            let direct = spine.arc_length_from(at, v, 0).expect("converges")[0];
            let kept = s.motion().spine_length(v);
            assert!((kept - direct).abs() < 1e-10, "{spine} at {v}: {kept} against {direct}");
        }
    }
    // Over several periods of a closed spine the length grows by whole periods.
    let spine = ellipse_spine();
    let s = SweepSurface::new(
        ring_about(&spine, Vec3::Z, 1.2, 0.3),
        spine.clone(),
        Vec3::Z,
        1.2,
        Twist::Rate(0.5),
    );
    let period = spine.length(0.0, TAU).expect("converges");
    for k in [-2.0, 1.0, 3.0] {
        let shifted = s.motion().spine_length(2.0 + k * TAU) - s.motion().spine_length(2.0);
        assert!((shifted - k * period).abs() < 1e-9, "{shifted} against {}", k * period);
    }
}

#[test]
fn whole_turns_close_over_a_period_and_a_rate_does_not() {
    let spine = ellipse_spine();
    let at = 1.2;
    let turns = SweepSurface::new(
        ring_about(&spine, Vec3::Z, at, 0.3),
        spine.clone(),
        Vec3::Z,
        at,
        Twist::Turns { turns: 2, runs: 1 },
    );
    assert_eq!(turns.periods(), (Some(TAU), Some(TAU)));
    for (u, v) in [(0.3, 0.2), (2.0, 4.0), (5.0, -1.0)] {
        assert!(turns.eval(u, v).dist(turns.eval(u, v + TAU)) < 1e-10);
    }
    let length = spine.length(0.0, TAU).expect("converges");
    assert!((turns.motion().rate() - 2.0 * TAU / length).abs() < 1e-12);
    let rate = SweepSurface::new(
        ring_about(&spine, Vec3::Z, at, 0.3),
        spine.clone(),
        Vec3::Z,
        at,
        Twist::Rate(0.3),
    );
    assert_eq!(rate.periods(), (Some(TAU), None));
    let none = SweepSurface::new(
        ring_about(&spine, Vec3::Z, at, 0.3),
        spine,
        Vec3::Z,
        at,
        Twist::Rate(0.0),
    );
    assert_eq!(none.periods(), (Some(TAU), Some(TAU)));
}

#[test]
fn the_parameter_lines_run_on_the_surface_with_its_parameter() {
    let mut cases = sweeps();
    // A point on a straight spine, and one on the axis of a circular spine.
    let spine = line_spine();
    let through = Curve::Line(Line::new(spine.eval(0.5), Vec3::Z));
    cases.push((SweepSurface::new(through, spine, Vec3::Z, 0.5, Twist::Rate(0.4)), 0.5));
    for (s, at) in cases {
        for u in [0.0, 0.7, 2.2] {
            let Some(line) = s.parameter_line(ParameterAxis::V, u) else {
                continue;
            };
            for v in [at, at + 0.3, at - 0.8] {
                assert!(
                    line.eval(v).dist(s.eval(u, v)) < 1e-9,
                    "{s}: the v line at u = {u}, v = {v}"
                );
            }
        }
        for v in [at, at + 0.3, at - 0.8] {
            let line = s.parameter_line(ParameterAxis::U, v).expect("the moved profile");
            for u in [0.0, 0.7, 2.2] {
                assert!(
                    line.eval(u).dist(s.eval(u, v)) < 1e-12,
                    "{s}: the u line at v = {v}, u = {u}"
                );
            }
        }
    }
}

#[test]
fn the_v_lines_fold_to_the_simplest_type() {
    let spine = line_spine();
    let twisted = SweepSurface::new(
        ring_about(&spine, Vec3::Z, 0.5, 0.4),
        spine.clone(),
        Vec3::Z,
        0.5,
        Twist::Rate(0.8),
    );
    match twisted.parameter_line(ParameterAxis::V, 1.0) {
        Some(Curve::Surface(c)) => assert!(matches!(c.surface(), Surface::Cylinder(_))),
        other => panic!("a helix on a cylinder, got {other:?}"),
    }
    let straight = SweepSurface::new(
        ring_about(&spine, Vec3::Z, 0.5, 0.4),
        spine,
        Vec3::Z,
        0.5,
        Twist::Rate(0.0),
    );
    assert!(matches!(
        straight.parameter_line(ParameterAxis::V, 1.0),
        Some(Curve::Line(_))
    ));
    let spine = circle_spine();
    let tube = SweepSurface::new(
        ring_about(&spine, Vec3::Z, 0.7, 0.5),
        spine.clone(),
        -Vec3::Z,
        0.7,
        Twist::Rate(0.3),
    );
    match tube.parameter_line(ParameterAxis::V, 1.0) {
        Some(Curve::Surface(c)) => assert!(matches!(c.surface(), Surface::Torus(_))),
        other => panic!("a line on a torus, got {other:?}"),
    }
    let ring = SweepSurface::new(
        ring_about(&spine, Vec3::Z, 0.7, 0.5),
        spine,
        Vec3::Z,
        0.7,
        Twist::Rate(0.0),
    );
    assert!(matches!(
        ring.parameter_line(ParameterAxis::V, 1.0),
        Some(Curve::Circle(_))
    ));
    for (s, u) in [(&twisted, 1.0), (&tube, 1.0), (&ring, 1.0)] {
        let line = s.parameter_line(ParameterAxis::V, u).expect("a line");
        for v in [0.2, 0.7, 1.9] {
            assert!(line.eval(v).dist(s.eval(u, v)) < 1e-12, "{s}");
        }
    }
}

#[test]
fn the_spans_in_v_bound_the_turn_of_the_frame() {
    let spine = line_spine();
    let rate = 1.5;
    let s = SweepSurface::new(
        ring_about(&spine, Vec3::Z, 0.5, 0.4),
        spine,
        Vec3::Z,
        0.5,
        Twist::Rate(rate),
    );
    let (_, vs) = s.spans(Box2::new(Vec2::new(0.0, -2.0), Vec2::new(1.0, 4.0)));
    let step = SWEEP_SPAN_ANGLE / rate;
    assert!(vs.len() > 3);
    for w in vs.windows(2) {
        assert!(w[1] - w[0] <= step * (1.0 + 1e-12));
    }
    for w in vs[1..vs.len() - 1].windows(2) {
        assert!((w[1] - w[0] - step).abs() < 1e-12);
        let mid = (w[0] + w[1]) / 2.0;
        assert!((s.span_widths(0.5, mid).y - step).abs() < 1e-12);
    }
    // Along a NURBS spine the tangent turns by at most a quarter per span.
    let spine = nurbs_spine();
    let s = SweepSurface::new(
        ring_about(&spine, Vec3::Z, 0.3, 0.3),
        spine.clone(),
        Vec3::Z,
        0.3,
        Twist::Rate(0.0),
    );
    let (_, vs) = s.spans(Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)));
    for w in vs.windows(2) {
        let (a, b) = (spine.derivative(w[0]), spine.derivative(w[1]));
        assert!(a.angle(b) <= SWEEP_SPAN_ANGLE + 1e-12);
        let mid = (w[0] + w[1]) / 2.0;
        assert!((s.span_widths(0.5, mid).y - (w[1] - w[0])).abs() < 1e-12);
    }
}

#[test]
fn the_motion_carries_the_profile_onto_the_u_line() {
    let spine = ellipse_spine();
    let s = SweepSurface::new(oblique_about(&spine, 1.2), spine, Vec3::Z, 1.2, Twist::Rate(FRAC_PI_4));
    let m = s.motion().transform(2.0);
    assert!(!m.is_mirror());
    for u in [0.0, 1.0, 3.0] {
        assert!(m.apply_point(s.profile().eval(u)).dist(s.eval(u, 2.0)) < 1e-12);
    }
}

#[test]
fn the_domain_is_that_of_profile_and_spine() {
    let (s, _) = sweeps().swap_remove(0);
    let within = Box2::new(Vec2::new(-1.0, -5.0), Vec2::new(2.0, 5.0));
    assert_eq!(s.domain(within), Domain::unlimited(within));
    assert!(s.domain(Box2::empty()).range.is_empty());
}

#[test]
fn the_description_names_profile_spine_and_twist() {
    let spine = circle_spine();
    let s = SweepSurface::new(
        ring_about(&spine, Vec3::Z, 0.0, 0.5),
        spine,
        Vec3::Z,
        0.0,
        Twist::Turns { turns: 3, runs: 1 },
    );
    assert_eq!(s.to_string(), "sweep of circle r=0.5 along circle r=3, 3 turns");
}

#[test]
fn half_a_turn_over_a_period_closes_over_two_periods_and_turns_the_section_over_one() {
    let spine = ellipse_spine();
    let at = 1.2;
    let half = SweepSurface::new(
        ring_about(&spine, Vec3::Z, at, 0.3),
        spine.clone(),
        Vec3::Z,
        at,
        Twist::Turns { turns: 1, runs: 2 },
    );
    assert_eq!(half.periods(), (Some(TAU), Some(2.0 * TAU)));
    for (u, v) in [(0.3, 0.2), (2.0, 4.0), (5.0, -1.0)] {
        assert!(half.eval(u, v).dist(half.eval(u, v + 2.0 * TAU)) < 1e-10);
        // The ring about the spine is mapped onto itself by half a turn, its point u onto u + π.
        assert!(half.eval(u, v + TAU).dist(half.eval(u + PI, v)) < 1e-9);
    }
    let length = spine.length(0.0, TAU).expect("converges");
    assert!((half.motion().rate() - PI / length).abs() < 1e-12);
}

#[test]
fn a_point_of_the_spine_has_a_parameter_on_every_run() {
    let spine = ellipse_spine();
    let surface = |twist| {
        SweepSurface::new(
            ring_about(&spine, Vec3::Z, 1.2, 0.3),
            spine.clone(),
            Vec3::Z,
            1.2,
            twist,
        )
    };
    let all = |s: &SweepSurface, v, lo, hi| s.parameters_at_spine_point(v, Range::new(lo, hi)).collect::<Vec<f64>>();
    let three = surface(Twist::Turns { turns: 1, runs: 3 });
    assert_eq!(all(&three, 4.0, 0.0, 3.0 * TAU), vec![4.0, 4.0 + TAU, 4.0 + 2.0 * TAU]);
    assert_eq!(
        all(&three, 4.0 + TAU, 0.0, 3.0 * TAU),
        vec![4.0, 4.0 + TAU, 4.0 + 2.0 * TAU]
    );
    assert_eq!(all(&three, 4.0, 0.0, TAU), vec![4.0], "only those in the range");
    assert_eq!(
        all(&surface(Twist::Turns { turns: 2, runs: 1 }), 4.0, 0.0, TAU),
        vec![4.0]
    );
    assert_eq!(all(&surface(Twist::Rate(0.3)), 4.0, 0.0, 3.0 * TAU), vec![4.0]);
    for at in all(&three, 4.0, 0.0, 3.0 * TAU) {
        assert!(spine.eval(at).dist(spine.eval(4.0)) < 1e-12);
    }
}

/// Sweeps whose higher derivatives are bounded, each with a region about its profile: straight, bent along a circle, an
/// ellipse and within one piece of a NURBS spine, and twisted, with a ring and an oblique profile.
fn bounded() -> Vec<(&'static str, SweepSurface, Box2)> {
    let near = |at: f64| Box2::new(Vec2::new(1.0, at - 0.2), Vec2::new(1.6, at + 0.1));
    let ring = |spine: Curve, at: f64, twist: Twist| {
        SweepSurface::new(ring_about(&spine, Vec3::Z, at, 0.4), spine, Vec3::Z, at, twist)
    };
    let oblique =
        |spine: Curve, at: f64, twist: Twist| SweepSurface::new(oblique_about(&spine, at), spine, -Vec3::Z, at, twist);
    vec![
        ("straight", ring(line_spine(), 0.5, Twist::Rate(0.0)), near(0.5)),
        (
            "straight, twisted",
            oblique(line_spine(), 0.5, Twist::Rate(0.6)),
            near(0.5),
        ),
        ("bent", ring(circle_spine(), 0.7, Twist::Rate(0.0)), near(0.7)),
        (
            "bent, twisted",
            oblique(circle_spine(), 0.7, Twist::Rate(-1.3)),
            near(0.7),
        ),
        (
            "along an ellipse, twisted",
            oblique(ellipse_spine(), 1.2, Twist::Rate(0.6)),
            near(1.2),
        ),
        (
            "along a NURBS, twisted",
            ring(nurbs_spine(), 0.3, Twist::Rate(0.6)),
            Box2::new(Vec2::new(1.0, 0.2), Vec2::new(1.6, 0.4)),
        ),
    ]
}

#[test]
fn the_bounds_of_the_higher_derivatives_hold() {
    for (name, s, r) in bounded() {
        check_higher_derivative_bounds(&s, r);
        let b = s.higher_derivative_bounds(r).expect("bounds");
        assert!(b.fourth.iter().all(|x| x.is_finite()), "{name}: {b:?}");
        // Over a whole turn of the profile and a long range of v, along a NURBS spine within its piece: coarse, but
        // certified.
        let (v0, v1) = match s.spine() {
            Curve::Nurbs(_) => (0.0, 0.5),
            _ => (r.min.y - 1.0, r.max.y + 1.0),
        };
        check_higher_derivative_bounds(&s, Box2::new(Vec2::new(0.0, v0), Vec2::new(TAU, v1)));
    }
    // Across the join of the pieces of the NURBS spine its third derivative jumps: no bounds.
    let s = SweepSurface::new(
        ring_about(&nurbs_spine(), Vec3::Z, 0.3, 0.4),
        nurbs_spine(),
        Vec3::Z,
        0.3,
        Twist::Rate(0.0),
    );
    assert!(
        s.higher_derivative_bounds(Box2::new(Vec2::new(1.0, 0.4), Vec2::new(1.6, 0.6)))
            .is_none()
    );
}

#[test]
fn a_sweep_is_approximated_with_the_fourth_order() {
    for (name, s, r) in bounded() {
        let surface = Surface::Sweep(Arc::new(s));
        let ratios = shrinking(&surface, r, 3, 4);
        let millimetre = millimetre_region(&surface, r.center());
        let a = check_approximation(&surface, millimetre);
        println!(
            "{name}: over 1 mm × 1 mm the position within {:.2e} mm (sampled {:.2e} mm), the normal within {:.2e}; \
             per halving {ratios:.1?}",
            a.deviation.position.value(),
            sampled_deviation(&surface, &a),
            a.deviation.normal_angle.value()
        );
    }
}

/// The time of the bounds and of an approximation of sweeps, for the report of their cost; run with `--nocapture` to
/// see it. Nothing is asserted about the time, which depends on the machine.
#[test]
fn the_cost_of_the_bounds_of_a_sweep() {
    for (name, s, r) in bounded() {
        let count = 500;
        let shifted = |k: i32| {
            let shift = Vec2::new(0.0, 0.1 * f64::from(k) / f64::from(count));
            Box2::new(r.min + shift, r.max + shift)
        };
        let start = std::time::Instant::now();
        for k in 0..count {
            assert!(s.higher_derivative_bounds(shifted(k)).is_some());
        }
        let bounds = start.elapsed().as_secs_f64() / f64::from(count);
        let surface = Surface::Sweep(Arc::new(s));
        let start = std::time::Instant::now();
        for k in 0..count {
            assert!(surface.approximate(shifted(k)).is_some());
        }
        let approximation = start.elapsed().as_secs_f64() / f64::from(count);
        println!(
            "{name}: bounds {:.1} µs, approximation {:.1} µs",
            bounds * 1e6,
            approximation * 1e6
        );
    }
}

/// The knot of the NURBS spine of the tests, where its third derivative jumps.
const SPINE_KNOT: f64 = 0.5;

/// How far the regions beside the knot of the spine end before it or start after it.
const BESIDE_THE_KNOT: f64 = 0.01;

/// How far the regions about the knot of the spine reach from it: within its two spans.
const ABOUT_THE_KNOT: f64 = 0.2;

/// The range of u of the regions of the tests of the enclosures: within the profiles of the sweeps of the tests.
const PROFILE_RANGE: (f64, f64) = (0.5, 1.1);

/// How far the regions of the test of the shrinking enclosures reach in v from the place of each sweep: within the
/// spans of the NURBS spine, whose knot ([`SPINE_KNOT`]) a difference quotient must not straddle.
const ABOUT_THE_PLACE: f64 = 0.15;

#[test]
fn a_sweep_has_no_enclosures_across_a_jump_of_the_third_derivative_of_its_spine_and_has_them_beside_it() {
    // Every sweep along the NURBS spine: over a region across its knot, where the third derivative of the spine and
    // with it the third derivatives of the surface in v may jump, the enclosures are empty (the contract of
    // `derivative_enclosures`); over a region on either side of the knot they hold the derivatives.
    let spine = nurbs_spine();
    let along: Vec<SweepSurface> = sweeps()
        .into_iter()
        .map(|(s, _)| s)
        .filter(|s| *s.spine() == spine)
        .collect();
    assert_eq!(along.len(), 6, "a ring and an oblique profile, three twists each");
    for s in along {
        let (u0, u1) = PROFILE_RANGE;
        let across = Box2::new(
            Vec2::new(u0, SPINE_KNOT - ABOUT_THE_KNOT),
            Vec2::new(u1, SPINE_KNOT + ABOUT_THE_KNOT),
        );
        assert_eq!(s.derivative_enclosures(across), None, "{s}");
        for (v0, v1) in [
            (SPINE_KNOT - ABOUT_THE_KNOT, SPINE_KNOT - BESIDE_THE_KNOT),
            (SPINE_KNOT + BESIDE_THE_KNOT, SPINE_KNOT + ABOUT_THE_KNOT),
        ] {
            check_derivative_enclosures(&s, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)), 4);
        }
    }
}

/// The knot of the NURBS profile of the test of a sweep across a knot of its profile, where its third derivative
/// jumps.
const PROFILE_KNOT: f64 = 0.5;

/// The range of v of the regions of the test of a sweep across a knot of its profile: about the place of the profile.
const ALONG_THE_SPINE: (f64, f64) = (0.4, 0.6);

/// A cubic profile with a simple knot at [`PROFILE_KNOT`] in the normal plane of the line spine at `at`: an S whose
/// third derivative jumps there.
fn knotted_profile(at: f64) -> Curve {
    let spine = line_spine();
    let p = spine.eval(at);
    let across = spine
        .derivative(at)
        .cross(Vec3::Z)
        .normalized()
        .expect("the line spine is horizontal");
    let knots =
        KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, PROFILE_KNOT, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = [(0.0, 0.3), (0.2, 0.5), (0.4, -0.1), (0.6, 0.4), (0.8, 0.1)]
        .map(|(a, z)| p + across * a + Vec3::Z * z)
        .to_vec();
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ))
}

#[test]
fn a_sweep_has_no_enclosures_across_a_jump_of_the_third_derivative_of_its_profile_and_has_them_beside_it() {
    // The profile enters ∂uⁱ S through its derivatives: across its knot ∂u³ S may jump, so the enclosures are empty
    // (the contract of `derivative_enclosures`); on either side of the knot they hold the derivatives.
    let at = ALONG_THE_SPINE.0;
    let profile = knotted_profile(at);
    let (v0, v1) = ALONG_THE_SPINE;
    for twist in [Twist::Rate(0.0), Twist::Rate(0.6)] {
        let s = SweepSurface::new(profile.clone(), line_spine(), Vec3::Z, at, twist);
        let across = Box2::new(
            Vec2::new(PROFILE_KNOT - ABOUT_THE_KNOT, v0),
            Vec2::new(PROFILE_KNOT + ABOUT_THE_KNOT, v1),
        );
        assert_eq!(s.derivative_enclosures(across), None, "{s}");
        for (u0, u1) in [
            (PROFILE_KNOT - ABOUT_THE_KNOT, PROFILE_KNOT - BESIDE_THE_KNOT),
            (PROFILE_KNOT + BESIDE_THE_KNOT, PROFILE_KNOT + ABOUT_THE_KNOT),
        ] {
            check_derivative_enclosures(&s, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)), 4);
        }
    }
}

#[test]
fn the_enclosures_of_the_derivatives_hold_them_by_sign_and_shrink_with_the_region() {
    // Every sweep of the tests and the twisted ring: the enclosures hold the derivatives over a region and its
    // quarters, and those up to the third order shrink with the region (those of the fourth keep the width of the
    // bound of the fifth derivative of the spine, which nothing centres).
    let mut surfaces: Vec<(SweepSurface, f64)> = sweeps();
    surfaces.push((crate::approximation_tests::twisted_ring(), 1.0));
    let (u0, u1) = PROFILE_RANGE;
    for (s, at) in surfaces {
        let region = Box2::new(Vec2::new(u0, at - ABOUT_THE_PLACE), Vec2::new(u1, at + ABOUT_THE_PLACE));
        check_enclosures_shrink(&s, region, 3);
    }
}

#[test]
fn the_defined_region_of_a_sweep_is_that_of_its_profile_and_spine() {
    // A ring about a spline that continues beyond its knots: the profile one turn, the spine its domain within the
    // model, which is finite although the domain of the surface is not.
    let points = [Vec3::ZERO, Vec3::new(4.0, 1.0, 0.0), Vec3::new(8.0, -1.0, 0.0)];
    let nodes = crate::centripetal_nodes(&points);
    let spine = Curve::Nurbs(Arc::new(
        NurbsCurve::interpolating(&nodes, &points, crate::CubicEnds::Open([None, None])).expect("regular"),
    ));
    let profile = ring_about(&spine, Vec3::Z, 0.0, 0.5);
    let s = SweepSurface::new(profile.clone(), spine.clone(), Vec3::Z, 0.0, Twist::Rate(0.0));
    let region = s.defined_region().expect("a sweep has no inverse in closed form");
    assert!(region.is_finite(), "{region:?}");
    let ((u0, u1), (v0, v1)) = (profile.defined_range(profile.period_start()), spine.defined_range(0.0));
    assert_eq!(region, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)));
    assert_eq!(u1 - u0, TAU);
    // Along a closed spine one run from the place of the profile.
    let circle = circle_spine();
    let s = SweepSurface::new(
        ring_about(&circle, Vec3::Z, 0.7, 0.4),
        circle,
        Vec3::Z,
        0.7,
        Twist::Rate(1.0),
    );
    let region = s.defined_region().expect("a sweep has no inverse in closed form");
    assert_eq!((region.min.y, region.max.y), (0.7, 0.7 + TAU));
    // The general case, a plane with its inverse in closed form, has no defined region.
    assert_eq!(crate::Plane::new(plane_frame()).defined_region(), None);
}
