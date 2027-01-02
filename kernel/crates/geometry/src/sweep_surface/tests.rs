use std::f64::consts::{FRAC_PI_4, PI};

use pm_numerics::{SplitMix64, cos, part_bounds, sin};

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
fn a_sweep_of_a_rational_profile_has_its_fourth_derivatives_against_differences() {
    // A quarter circle as a rational quadratic: its fourth derivative by the quotient rule, so that the sweep has its
    // fourth partial derivatives in closed form, each the difference quotient of the third one below it.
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
    assert!(s.has_fourth_derivatives());
    for (u, v) in [(0.4, 0.7), (0.15, 1.3), (0.8, 0.2)] {
        check_fourth_derivatives(&s, u, v);
    }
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
        let normal = Vec3::Z.cross(m.c3);
        let x = r.dot(normal);
        let kappa = 1.0 / 3.0;
        let speed = spine.derivative(v).length();
        assert!((d.at(0, 1).dot(m.c3) - speed * (1.0 - kappa * x)).abs() < 1e-12);
        let c = d.at(1, 0);
        let expected = c.cross(m.c3) * (1.0 - kappa * x) + m.c3 * (rate * c.dot(r));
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
fn the_first_derivative_bounds_stay_near_the_derivatives_where_the_tangent_of_the_spine_turns_half_round() {
    // One cubic span whose tangent turns from +x to −x while it hardly rises: the box of P′ over it comes within a
    // fiftieth of its length to the origin, by which the rates of the turn of the frame are divided.
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(4.0, 0.0, 0.05),
        Vec3::new(4.0, 4.0, 0.1),
        Vec3::new(0.0, 4.0, 0.15),
    ];
    let spine = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ));
    let direction = Vec3::new(0.3, -0.2, 1.0).normalized().expect("not zero");
    let s = SweepSurface::new(
        ring_about(&spine, Vec3::Z, 0.0, 0.4),
        spine,
        direction,
        0.0,
        Twist::Rate(0.0),
    );
    let region = Box2::new(Vec2::ZERO, Vec2::new(TAU, 1.0));
    let bound = s.derivative_bounds(region).expect("a bound over the whole spine").y;
    let steps = |n: u8| (0..=n).map(move |i| f64::from(i) / f64::from(n));
    let fastest = steps(24)
        .flat_map(|u| steps(200).map(move |v| (u * TAU, v)))
        .map(|(u, v)| s.derivatives(u, v, 1).at(0, 1).length())
        .fold(0.0, f64::max);
    assert!(bound >= fastest, "the bound {bound} holds the speed {fastest}");
    assert!(bound < 3.0 * fastest, "the bound {bound} against the speed {fastest}");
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

/// A direction oblique to every axis, along which no tangent of [`space_spine`] runs.
fn oblique_direction() -> Vec3 {
    Vec3::new(0.2, 0.3, 1.0).normalized().expect("not zero")
}

/// A cubic Bézier curve that lies in no plane. Its derivative has x = 6 everywhere and |z| ≤ 3, so its tangent never
/// runs along [`oblique_direction`], along which z is five times x.
fn space_spine() -> Curve {
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(0.0, 0.0, 0.25),
        Vec3::new(2.0, 1.0, 1.25),
        Vec3::new(4.0, -1.0, 2.25),
        Vec3::new(6.0, 1.5, 0.75),
    ];
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ))
}

/// Sweeps whose frame turns with the tangent: along the space spine with the oblique direction, and along the plane
/// spines of the tests with directions that do not lie across them; with and without twist, with a ring and an
/// oblique profile.
fn space_sweeps() -> Vec<(SweepSurface, f64)> {
    let tilted = Vec3::new(0.3, -0.2, 1.0).normalized().expect("not zero");
    let leaning = Vec3::new(0.0, 0.5, 1.0).normalized().expect("not zero");
    let mut out = Vec::new();
    for (spine, direction, at) in [
        (space_spine(), oblique_direction(), 0.4),
        (circle_spine(), tilted, 0.7),
        (line_spine(), leaning, 0.5),
        (nurbs_spine(), tilted, 0.3),
    ] {
        for twist in [Twist::Rate(0.0), Twist::Rate(0.6), Twist::Rate(-1.3)] {
            for profile in [ring_about(&spine, Vec3::Z, at, 0.4), oblique_about(&spine, at)] {
                let s = SweepSurface::new(profile, spine.clone(), direction, at, twist);
                assert!(!s.motion().lies_across(), "{s}");
                out.push((s, at));
            }
        }
    }
    out
}

/// Regions about the place of the profile of each of [`space_sweeps`], within the knots of its spine.
fn space_regions(at: f64) -> [Box2; 3] {
    [
        Box2::new(Vec2::new(0.2, at - 0.2), Vec2::new(1.3, at + 0.15)),
        Box2::new(Vec2::new(0.0, at - 0.1), Vec2::new(TAU, at + 0.1)),
        Box2::new(Vec2::new(3.0, at + 0.05), Vec2::new(3.4, at + 0.1)),
    ]
}

#[test]
fn a_space_sweep_lies_where_its_profile_is_given_and_its_derivatives_match_the_differences() {
    for (s, at) in space_sweeps() {
        for u in [0.0, 1.0, 2.5, 4.0] {
            assert!(s.eval(u, at).dist(s.profile().eval(u)) < 1e-12, "{s}");
        }
        for (u, dv) in [(0.3, 0.0), (2.0, 0.25), (5.0, -0.2)] {
            check_surface_derivatives(&s, u, at + dv);
            check_fourth_derivatives(&s, u, at + dv);
        }
    }
}

#[test]
fn a_space_motion_is_rigid_and_carries_the_profile_onto_the_u_lines() {
    for (s, at) in space_sweeps() {
        let points = [0.0, 1.0, 3.0].map(|u| s.profile().eval(u));
        for v in [at, at - 0.2, at + 0.25] {
            let m = s.motion().transform(v);
            assert!(!m.is_mirror(), "{s}");
            for (u, p) in [0.0, 1.0, 3.0].into_iter().zip(points) {
                assert!(m.apply_point(p).dist(s.eval(u, v)) < 1e-12, "{s} at v = {v}");
            }
            for (a, b) in [(0, 1), (1, 2), (0, 2)] {
                let moved = m.apply_point(points[a]).dist(m.apply_point(points[b]));
                assert!((moved - points[a].dist(points[b])).abs() < 1e-12, "{s} at v = {v}");
            }
        }
        let start = s.motion().transform(at);
        for p in points {
            assert!(start.apply_point(p).dist(p) < 1e-12, "{s}: the motion starts at `at`");
        }
    }
}

#[test]
fn the_box_the_cone_and_the_derivative_bounds_of_a_space_sweep_hold_and_shrink() {
    for (s, at) in space_sweeps() {
        for region in space_regions(at) {
            check_surface_bounds(&s, region);
        }
        // Over a range of v short enough that the tangent of the S-shaped spine turns little: the rates of the turn of
        // the frame by interval arithmetic over a box of P′ that turns far are wide.
        let short = Box2::new(Vec2::new(0.2, at - 0.05), Vec2::new(1.3, at + 0.05));
        check_surface_derivative_bounds(&s, short, Vec2::new(3.0, 3.0));
        let region = Box2::new(Vec2::new(0.5, at - 0.2), Vec2::new(1.5, at + 0.2));
        let mut b = s.bounding_box(region).diagonal();
        let mut cone = s.normal_cone(region).half_angle();
        let mut r = region;
        for _ in 0..8 {
            r = r.quarters()[1];
            let (nb, nc) = (s.bounding_box(r).diagonal(), s.normal_cone(r).half_angle());
            assert!(nb < b * 0.75, "{s}: the box of a quarter, {nb}, against {b}");
            assert!(nc <= cone, "{s}: the cone of a quarter, {nc}, against {cone}");
            check_surface_bounds(&s, r);
            (b, cone) = (nb, nc);
        }
        // The cone keeps the spread of the normals of the oblique profile where it runs nearly along the spine; the
        // part by which the frame turns over the region shrinks with it.
        let turn = s.motion().axes_over(r.min.y, r.max.y).spread;
        assert!(
            turn < 0.01,
            "{s}: the frame turns little over a small region, got {turn}"
        );
    }
}

#[test]
fn the_higher_derivative_bounds_and_the_enclosures_of_a_space_sweep_hold() {
    for (s, at) in space_sweeps() {
        let region = Box2::new(Vec2::new(1.0, at - 0.1), Vec2::new(1.6, at + 0.1));
        check_higher_derivative_bounds(&s, region);
        let b = s.higher_derivative_bounds(region).expect("bounds");
        assert!(b.fourth.iter().all(|x| x.is_finite()), "{s}: {b:?}");
        let (u0, u1) = PROFILE_RANGE;
        let near = Box2::new(Vec2::new(u0, at - ABOUT_THE_PLACE), Vec2::new(u1, at + ABOUT_THE_PLACE));
        check_enclosures_shrink(&s, near, 3);
    }
}

#[test]
fn a_space_sweep_keeps_its_parametrization_under_a_motion_and_a_mirror() {
    for (s, at) in space_sweeps() {
        check_surface_transform(&s, &motion(), 0.4, at - 0.2);
        check_surface_transform(&s, &reflection(), 2.0, at + 0.3);
        let Some(Surface::Sweep(image)) = s.similar(&reflection()) else {
            panic!("the image of a sweep is a sweep")
        };
        assert!(
            !image.motion().lies_across(),
            "{s}: the image keeps how its frame takes its binormal"
        );
    }
}

/// The angle of the rotation that carries the frame (c1, c2, T) of `a` onto that of `b`: arccos((tr R − 1) / 2) with
/// R = Fb · Faᵀ, whose trace is the sum of the products of their axes.
fn turn_between(a: &Moving, b: &Moving) -> f64 {
    let trace = a.c1.dot(b.c1) + a.c2.dot(b.c2) + a.c3.dot(b.c3);
    pm_numerics::acos(((trace - 1.0) / 2.0).clamp(-1.0, 1.0))
}

#[test]
fn the_spans_in_v_of_a_space_sweep_bound_the_turn_of_the_frame() {
    for twist in [Twist::Rate(0.0), Twist::Rate(2.5)] {
        let spine = space_spine();
        let s = SweepSurface::new(
            ring_about(&spine, Vec3::Z, 0.4, 0.3),
            spine,
            oblique_direction(),
            0.4,
            twist,
        );
        let (_, vs) = s.spans(Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)));
        if !s.motion().untwisted() {
            assert!(vs.len() > 2, "{s}: the twist turns the frame by several span angles");
        }
        for w in vs.windows(2) {
            let (a, b) = (s.motion().moving(w[0], 0), s.motion().moving(w[1], 0));
            assert!(turn_between(&a, &b) <= SWEEP_SPAN_ANGLE + 1e-12, "{s}: over {w:?}");
            let mid = (w[0] + w[1]) / 2.0;
            assert!((s.span_widths(0.5, mid).y - (w[1] - w[0])).abs() < 1e-12);
        }
    }
}

/// The spine of bug report 2026-12-01-130316: a cubic in space whose legs run along y, x and z up to the rounding of
/// the solver, so that the box of its derivative over its one span passes within 10⁻⁹ of the origin.
fn axis_legs_spine() -> Curve {
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(-13.142756131197327, 17.696871522557334, 46.726489449125516),
        Vec3::new(-13.142756131197327, 49.93922449421731, 46.726489449125516),
        Vec3::new(-43.812151318607796, 49.939224495153844, 46.726489449125516),
        Vec3::new(-43.81215132402451, 49.939224496072164, 0.0),
    ];
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ))
}

#[test]
fn a_span_whose_bound_is_loose_over_the_whole_is_halved_until_each_piece_bounds_the_turn() {
    let spine = axis_legs_spine();
    let motion = SweepMotion::minimizing(spine.clone(), (0.0, 1.0), 1.0, Twist::Rate(0.0)).expect("no cusp");
    // Over the whole span the bound says nothing; over its halves the box of P′ stays off the origin.
    let (whole, lower, upper) = (
        motion.turn_bound(0.0, 1.0),
        motion.turn_bound(0.0, 0.5),
        motion.turn_bound(0.5, 1.0),
    );
    assert!(whole > 1e30, "{whole}");
    assert!(
        lower < whole && upper < whole && lower.is_finite() && upper.is_finite(),
        "{lower}, {upper}"
    );
    let (_, binormal) = motion.axes(1.0, spine.derivative(1.0).normalized().expect("a tangent"));
    let s = SweepSurface::along(ring_about(&spine, binormal, 1.0, 2.0), motion);
    let (_, vs) = s.spans(Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)));
    // The tangent turns by half a turn: a few spans, where the equal parts of the bound over the span were 10⁴³.
    assert!(vs.len() <= 17, "{vs:?}");
    for w in vs.windows(2) {
        let (a, b) = (s.motion().moving(w[0], 0), s.motion().moving(w[1], 0));
        assert!(turn_between(&a, &b) <= SWEEP_SPAN_ANGLE + 1e-12, "over {w:?}");
        let mid = (w[0] + w[1]) / 2.0;
        assert!((s.span_widths(0.5, mid).y - (w[1] - w[0])).abs() < 1e-12);
    }
}

/// The velocity per arc length of the spine of the point with the local coordinates `local` carried by `m` at v, in
/// the frame (N, B, T) without the twist: from the derivatives of the frame, S_v = P′ + ω × r.
fn carried_velocity(m: &SweepMotion, local: Vec3, v: f64) -> Vec3 {
    let f = m.moving(v, 1);
    let r = f.fixed(local);
    let g = (f.point[1] + f.omega[0].cross(r)) * (1.0 / f.point[1].length());
    let (normal, binormal) = m.axes(v, f.c3);
    Vec3::new(g.dot(normal), g.dot(binormal), g.dot(f.c3))
}

#[test]
fn the_velocity_and_the_normal_speed_of_carried_points_lie_in_their_ranges() {
    let all: Vec<(SweepSurface, f64)> = sweeps().into_iter().chain(space_sweeps()).collect();
    let normal = Vec3::new(0.3, -0.4, 0.8).normalized().expect("not zero");
    for (s, at) in all {
        let m = s.motion();
        for local in [Vec3::new(0.3, -0.2, 0.1), Vec3::new(-0.5, 0.4, 0.0)] {
            let point = Box3::new(local, local);
            let (v0, v1) = (at - 0.15, at + 0.1);
            let velocity = m.velocity(&point, v0, v1).expect("ranges");
            let speed = m.normal_speed(&point, normal, v0, v1).expect("a range");
            for k in 0..=8 {
                let v = v0 + (v1 - v0) * f64::from(k) / 8.0;
                let g = carried_velocity(m, local, v);
                for (c, range) in [g.x, g.y, g.z].into_iter().zip(velocity) {
                    assert!(
                        range.lo() - 1e-12 <= c && c <= range.hi() + 1e-12,
                        "{s}: {c} outside {range:?}"
                    );
                }
                // The normal turns with the frame and the twist: in space c1·n_x + c2·n_y + T·n_z.
                let f = m.moving(v, 0);
                let n = f.fixed(normal);
                let (normal_axis, binormal_axis) = m.axes(v, f.c3);
                let along = g.x * n.dot(normal_axis) + g.y * n.dot(binormal_axis) + g.z * n.dot(f.c3);
                assert!(
                    speed.lo() - 1e-12 <= along && along <= speed.hi() + 1e-12,
                    "{s}: {along} outside {speed:?}"
                );
            }
        }
    }
}

/// How far the frame, its angular velocity and the derivatives of a sweep by the formulas of a spine across its
/// direction may lie from those by the general formulas, relative to their size: both are exact, so they differ by the
/// rounding of their terms, a few units in the last place.
const SAME_FORMULAS: f64 = 1e-11;

#[test]
fn the_formulas_of_a_spine_across_its_direction_are_the_general_ones() {
    for (s, at) in sweeps() {
        let fixed = s.motion();
        assert!(fixed.lies_across(), "{s}");
        let general = SweepMotion::with_binormal(
            fixed.spine().clone(),
            Reference::Whole(fixed.direction()),
            (Binormal::Turning, Range::ALL),
            at,
            fixed.twist(),
        );
        for v in [at, at - 0.2, at + 0.15] {
            let (a, b) = (
                fixed.moving(v, MAX_DERIVATIVE_ORDER),
                general.moving(v, MAX_DERIVATIVE_ORDER),
            );
            for (x, y) in [(a.c1, b.c1), (a.c2, b.c2), (a.c3, b.c3)] {
                assert!(x.dist(y) < SAME_FORMULAS, "{s} at {v}: {x:?} against {y:?}");
            }
            for (x, y) in a.omega.iter().zip(&b.omega) {
                assert!(
                    x.dist(*y) < SAME_FORMULAS * (1.0 + x.length()),
                    "{s} at {v}: {x:?} against {y:?}"
                );
            }
            let (x, _) = fixed.turning_to_third(v).expect("a spine with a fifth derivative");
            let (y, _) = general.turning_to_third(v).expect("a spine with a fifth derivative");
            for (x, y) in x.iter().zip(&y) {
                assert!(
                    x.dist(*y) < SAME_FORMULAS * (1.0 + x.length()),
                    "{s} at {v}: {x:?} against {y:?}"
                );
            }
        }
        // The surface by the general formulas: the same derivatives, and its bounds by the general frame hold.
        let local = s.profile().transformed(&general.start().to_world().inverse());
        let by_general = SweepSurface {
            profile: s.profile().clone(),
            motion: general,
            local,
            memo: PieceMemo::default(),
        };
        for (u, v) in [(0.3, at), (2.0, at + 0.15), (5.0, at - 0.2)] {
            let a = s.derivatives(u, v, MAX_DERIVATIVE_ORDER);
            let b = by_general.derivatives(u, v, MAX_DERIVATIVE_ORDER);
            for i in 0..=MAX_DERIVATIVE_ORDER {
                for j in 0..=MAX_DERIVATIVE_ORDER - i {
                    let (x, y) = (a.at(i, j), b.at(i, j));
                    assert!(
                        x.dist(y) < SAME_FORMULAS * (1.0 + x.length()),
                        "{s} ({i}, {j}) at ({u}, {v})"
                    );
                }
            }
        }
        check_surface_bounds(
            &by_general,
            Box2::new(Vec2::new(0.2, at - 0.2), Vec2::new(1.3, at + 0.15)),
        );
    }
}

#[test]
fn a_spine_in_its_plane_within_the_linear_resolution_has_the_axes_of_the_general_frame() {
    // The S of `nurbs_spine` with its second control point a tenth of the linear resolution above the others: the
    // spine lies in their plane within the linear resolution, so its binormal is fixed, but its tangent at the start
    // leans on that plane by about 5·10⁻⁸, far beyond the angular resolution. The frame where the motion starts takes
    // the axes of the general formula, the same as along the spine.
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(0.0, 0.0, 0.25),
        Vec3::new(2.0, 1.0, 0.25 + LINEAR_RESOLUTION / 10.0),
        Vec3::new(4.0, -1.0, 0.25),
        Vec3::new(6.0, 1.5, 0.25),
        Vec3::new(8.0, 0.0, 0.25),
    ];
    let spine = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ));
    let at = 0.0;
    let fixed = SweepMotion::new(spine.clone(), Vec3::Z, at, Twist::Rate(0.0));
    assert!(fixed.lies_across());
    let tangent = spine.derivative(at).normalized().expect("a tangent");
    assert!(
        tangent.dot(Vec3::Z).abs() > ANGULAR_RESOLUTION,
        "the tangent leans on the plane"
    );
    let general = SweepMotion::with_binormal(
        spine,
        Reference::Whole(Vec3::Z),
        (Binormal::Turning, Range::ALL),
        at,
        Twist::Rate(0.0),
    );
    let (a, b) = (fixed.start(), general.start());
    assert_eq!((a.x(), a.y(), a.z()), (b.x(), b.y(), b.z()));
    assert_eq!(a.z(), tangent);
    for v in [at, 0.3, 0.8] {
        let p = Vec3::new(0.3, -0.2, 0.1);
        let (x, y) = (fixed.transform(v).apply_point(p), general.transform(v).apply_point(p));
        assert!(x.dist(y) < SAME_FORMULAS, "at {v}: {x:?} against {y:?}");
    }
}

#[test]
fn the_binormal_is_fixed_only_along_a_spine_in_a_plane_across_the_direction() {
    let tilted = Vec3::new(0.3, -0.2, 1.0).normalized().expect("not zero");
    let fixed = |spine: &Curve, d: Vec3, at: f64| Binormal::of(spine, d, at) == Binormal::Fixed;
    assert!(fixed(&circle_spine(), Vec3::Z, 0.0) && fixed(&circle_spine(), -Vec3::Z, 0.0));
    assert!(!fixed(&circle_spine(), tilted, 0.0));
    assert!(fixed(&ellipse_spine(), Vec3::Z, 0.0) && fixed(&nurbs_spine(), Vec3::Z, 0.3));
    assert!(!fixed(&nurbs_spine(), tilted, 0.3));
    assert!(!fixed(&space_spine(), Vec3::Z, 0.4) && !fixed(&space_spine(), oblique_direction(), 0.4));
    // A line lies in the plane across every direction perpendicular to it.
    assert!(fixed(&line_spine(), Vec3::Z, 0.0) && fixed(&line_spine(), Vec3::new(0.8, -0.6, 0.0), 0.0));
    assert!(!fixed(&line_spine(), Vec3::new(0.0, 0.6, 0.8), 0.0));
    // Within the angular resolution a direction is across, beyond it not.
    let off = |angle: f64| (Vec3::Z + Vec3::X * angle).normalized().expect("not zero");
    assert!(fixed(&circle_spine(), off(ANGULAR_RESOLUTION / 2.0), 0.0));
    assert!(!fixed(&circle_spine(), off(ANGULAR_RESOLUTION * 10.0), 0.0));
}

/// The radius of the helix of the test of the screw motion.
const HELIX_RADIUS: f64 = 2.0;

/// The rise of that helix per radian.
const HELIX_RISE: f64 = 0.5;

/// The turns of that helix.
const HELIX_TURNS: f64 = 1.5;

/// The nodes per radian at which a cubic interpolant stands for that helix: 0.1 rad apart, so that its tangent
/// deviates from that of the helix by about h³ · |P⁗| / 24 ≈ 10⁻⁴ and its second derivative by about h² · |P⁗| / 12
/// ≈ 2·10⁻³.
const HELIX_NODES_PER_RADIAN: f64 = 10.0;

/// How far the axes and the angular velocity of the frame along the interpolant may lie from those of the helix: a few
/// times the deviations of its derivatives (see [`HELIX_NODES_PER_RADIAN`]).
const HELIX_TOLERANCE: f64 = 1e-2;

#[test]
fn along_a_helix_about_the_direction_the_frame_points_at_the_axis_and_turns_about_it() {
    // P(t) = (r cos t, r sin t, c t) interpolated at nodes t with its derivatives at the ends: the parameter is the
    // angle, as in the check by hand, where ω = z and N = −(cos t, sin t, 0).
    let end = HELIX_TURNS * TAU;
    let count = (end * HELIX_NODES_PER_RADIAN).ceil() as usize;
    let nodes: Vec<f64> = (0..=count).map(|k| end * k as f64 / count as f64).collect();
    let helix = |t: f64| {
        let (sin, cos) = sin_cos(t);
        Vec3::new(HELIX_RADIUS * cos, HELIX_RADIUS * sin, HELIX_RISE * t)
    };
    let slope = |t: f64| {
        let (sin, cos) = sin_cos(t);
        Vec3::new(-HELIX_RADIUS * sin, HELIX_RADIUS * cos, HELIX_RISE)
    };
    let points: Vec<Vec3> = nodes.iter().map(|&t| helix(t)).collect();
    let ends = crate::CubicEnds::Open([Some(slope(0.0)), Some(slope(end))]);
    let spine = Curve::Nurbs(Arc::new(
        NurbsCurve::interpolating(&nodes, &points, ends).expect("regular"),
    ));
    let m = SweepMotion::new(spine.clone(), Vec3::Z, 1.0, Twist::Rate(0.0));
    assert!(!m.lies_across());
    for t in [1.0, 2.3, 4.0, 7.5] {
        let f = m.moving(t, 1);
        let (normal, binormal) = m.axes(t, f.c3);
        let (sin, cos) = sin_cos(t);
        let inward = Vec3::new(-cos, -sin, 0.0);
        assert!(
            normal.dist(inward) < HELIX_TOLERANCE,
            "N at {t}: {normal:?} against {inward:?}"
        );
        assert!(binormal.cross(f.c3).dist(normal) < 1e-12, "N = B × T");
        assert!(f.omega[0].dist(Vec3::Z) < HELIX_TOLERANCE, "ω at {t}: {:?}", f.omega[0]);
    }
    // The screw motion: the profile keeps its place against the axis. A point on the radius through the spine at the
    // start stays on the radius through the spine, at the same distance from the axis.
    let start = m.start();
    let inside = HELIX_RADIUS / 3.0;
    let p = start.origin() + start.x() * inside;
    for v in [2.0, 5.5] {
        let q = m.transform(v).apply_point(p);
        let radial = Vec2::new(q.x, q.y).length();
        assert!(
            (radial - (HELIX_RADIUS - inside)).abs() < HELIX_TOLERANCE,
            "at {v}: {radial}"
        );
        assert!((q.z - spine.eval(v).z).abs() < HELIX_TOLERANCE, "at {v}: {q:?}");
    }
}

/// The radius, height and turns of the exact helices of the tests, about z through the origin: slow enough over the
/// parameter [0, 1] (a speed of about 4) that the differences of the third derivatives keep within the tolerances of
/// the checks, which scale with the lower ones.
const EXACT_HELIX: (f64, f64, f64) = (1.5, 1.0, 0.4);

/// Sweeps along exact helices about z with the direction z: right- and left-handed on a cylinder, widening and
/// narrowing on a cone, with and without twist, with a ring and an oblique profile; each with the place of its profile.
fn helix_sweeps() -> Vec<(SweepSurface, f64)> {
    let (radius, height, turns) = EXACT_HELIX;
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let at = 0.3;
    let mut out = Vec::new();
    for (left, taper) in [(false, 0.0), (true, 0.0), (false, 0.25), (true, -0.2)] {
        let spine = Curve::Surface(Arc::new(SurfaceCurve::helix(
            &frame, radius, height, turns, left, taper,
        )));
        assert!(spine.has_higher_derivatives(), "{spine}");
        for twist in [Twist::Rate(0.0), Twist::Rate(0.6)] {
            for profile in [ring_about(&spine, Vec3::Z, at, 0.4), oblique_about(&spine, at)] {
                let s = SweepSurface::new(profile, spine.clone(), Vec3::Z, at, twist);
                assert!(!s.motion().lies_across(), "{s}");
                out.push((s, at));
            }
        }
    }
    out
}

#[test]
fn a_sweep_along_a_helix_lies_where_its_profile_is_given_and_its_derivatives_match_the_differences() {
    for (s, at) in helix_sweeps() {
        for u in [0.0, 1.0, 2.5, 4.0] {
            assert!(s.eval(u, at).dist(s.profile().eval(u)) < 1e-12, "{s}");
        }
        for (u, dv) in [(0.3, 0.0), (2.0, 0.25), (5.0, -0.2)] {
            check_surface_derivatives(&s, u, at + dv);
            check_fourth_derivatives(&s, u, at + dv);
        }
    }
}

#[test]
fn along_a_helix_on_a_cylinder_the_motion_is_the_screw_about_its_axis() {
    let (radius, height, turns) = EXACT_HELIX;
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let at = 0.3;
    // The angle of the helix turns by 2π · turns over its parameter, about +z for a right-handed one, −z for a left.
    for (left, hand) in [(false, 1.0), (true, -1.0)] {
        let spine = Curve::Surface(Arc::new(SurfaceCurve::helix(&frame, radius, height, turns, left, 0.0)));
        let m = SweepMotion::new(spine, Vec3::Z, at, Twist::Rate(0.0));
        let p = Vec3::new(1.0, 0.5, 0.7);
        for v in [0.0, at, 0.55, 1.0] {
            let f = m.moving(v, 1);
            assert!(
                f.omega[0].dist(Vec3::Z * (TAU * turns * hand)) < 1e-9,
                "left {left}: ω at {v}: {:?}",
                f.omega[0]
            );
            // The screw: what lies at `at` turned about z by the angle of the helix from there and lifted by its rise.
            let (sine, cosine) = sin_cos(TAU * turns * hand * (v - at));
            let screwed = Vec3::new(
                p.x * cosine - p.y * sine,
                p.x * sine + p.y * cosine,
                p.z + height * (v - at),
            );
            let carried = m.transform(v).apply_point(p);
            assert!(
                carried.dist(screwed) < 1e-9,
                "left {left} at {v}: {carried:?} against {screwed:?}"
            );
        }
        let Curve::Surface(helix) = m.spine() else {
            panic!("a helix is a curve on a surface");
        };
        assert_eq!(m.screw(), helix.winding(), "left {left}");
    }
}

#[test]
fn only_the_frame_by_the_axis_of_a_helix_on_a_cylinder_without_twist_is_a_screw() {
    let (radius, height, turns) = EXACT_HELIX;
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let at = 0.3;
    let helix = Curve::Surface(Arc::new(SurfaceCurve::helix(&frame, radius, height, turns, false, 0.0)));
    assert!(
        SweepMotion::new(helix.clone(), Vec3::Z, at, Twist::Rate(0.0))
            .screw()
            .is_some()
    );
    assert!(
        SweepMotion::new(helix.clone(), -Vec3::Z, at, Twist::Rate(0.0))
            .screw()
            .is_some(),
        "either way along"
    );
    assert_eq!(
        SweepMotion::new(helix.clone(), Vec3::Z, at, Twist::Rate(0.6)).screw(),
        None,
        "twisted"
    );
    assert_eq!(
        SweepMotion::new(helix.clone(), Vec3::X, at, Twist::Rate(0.0)).screw(),
        None,
        "across the axis"
    );
    // Over a range of the helix whose tangents keep within a right angle of their middle.
    let minimizing = SweepMotion::minimizing(helix, (at - 0.05, at + 0.05), at, Twist::Rate(0.0)).expect("no cusp");
    assert_eq!(minimizing.screw(), None, "rotation-minimizing");
    let cone = Curve::Surface(Arc::new(SurfaceCurve::helix(
        &frame, radius, height, turns, false, 0.25,
    )));
    assert_eq!(
        SweepMotion::new(cone, Vec3::Z, at, Twist::Rate(0.0)).screw(),
        None,
        "on a cone"
    );
    assert_eq!(
        SweepMotion::new(circle_spine(), Vec3::Z, 0.0, Twist::Rate(0.0)).screw(),
        None,
        "a circle"
    );
}

#[test]
fn every_point_of_a_screw_sweep_within_a_distance_lies_in_its_near_range() {
    let (u0, u1) = PROFILE_RANGE;
    let points = [
        Vec3::new(1.0, 0.5, 0.7),
        Vec3::new(-2.0, 0.3, 0.1),
        Vec3::new(0.2, -1.6, 1.4),
    ];
    for (s, at) in helix_sweeps() {
        let ranges = points.map(|p| s.near_range(p, 0.8, (u0, u1)));
        if s.motion().screw().is_none() {
            assert_eq!(ranges, [None; 3], "{s}");
            continue;
        }
        for (p, range) in points.iter().zip(ranges) {
            let (lo, hi) = range.expect("a screw sweep has a near range");
            assert!(lo <= hi, "{s}");
            for i in 0..=20 {
                for j in 0..=80 {
                    let u = u0 + (u1 - u0) * f64::from(i) / 20.0;
                    let v = at - 2.0 + 4.0 * f64::from(j) / 80.0;
                    if s.eval(u, v).dist(*p) <= 0.8 {
                        assert!(
                            lo - 1e-12 <= v && v <= hi + 1e-12,
                            "{s}: ({u}, {v}) beside [{lo}, {hi}]"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn the_bounds_of_a_sweep_along_a_helix_hold() {
    for (s, at) in helix_sweeps() {
        let region = Box2::new(Vec2::new(0.2, at - 0.1), Vec2::new(1.3, at + 0.1));
        check_surface_bounds(&s, region);
        check_higher_derivative_bounds(&s, region);
        let (u0, u1) = PROFILE_RANGE;
        let near = Box2::new(Vec2::new(u0, at - ABOUT_THE_PLACE), Vec2::new(u1, at + ABOUT_THE_PLACE));
        check_enclosures_shrink(&s, near, 3);
    }
}

/// A cubic in space with two knot intervals, the S of the plane spine lifted out of its plane; its tangents stay
/// within a right angle of +x.
fn two_span_space_spine() -> Curve {
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(0.0, 0.0, 0.25),
        Vec3::new(2.0, 1.0, 1.25),
        Vec3::new(4.0, -1.0, 0.25),
        Vec3::new(6.0, 1.5, 1.75),
        Vec3::new(8.0, 0.0, 0.5),
    ];
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ))
}

/// Sweeps with a rotation-minimizing frame along the space spines, with and without twist, with a ring and an oblique
/// profile, each with the place of its profile: on the spine of two spans, where the regions about it stay within the
/// first.
fn minimizing_sweeps() -> Vec<(SweepSurface, f64)> {
    let mut out = Vec::new();
    for (twist, spine, at) in [
        (Twist::Rate(0.0), space_spine(), 0.4),
        (Twist::Rate(0.6), space_spine(), 0.4),
        (Twist::Rate(0.3), two_span_space_spine(), 0.25),
    ] {
        let motion = || SweepMotion::minimizing(spine.clone(), (0.0, 1.0), at, twist).expect("no cusp");
        let probe = motion();
        let (_, binormal) = probe.axes(at, spine.derivative(at).normalized().expect("a tangent"));
        for profile in [ring_about(&spine, binormal, at, 0.4), oblique_about(&spine, at)] {
            out.push((SweepSurface::along(profile, motion()), at));
        }
    }
    out
}

#[test]
fn along_a_spine_in_a_plane_the_minimizing_frame_is_the_frame_of_the_plane() {
    // The frame of a plane does not turn about the tangent: the general frame of the plane case and the minimizing one
    // carry every point alike.
    for (spine, normal) in [(circle_spine(), Vec3::Z), (nurbs_spine(), Vec3::Z)] {
        let plane = SweepMotion::new(spine.clone(), normal, 0.3, Twist::Rate(0.0));
        assert_eq!(
            SweepMotion::minimizing(spine.clone(), (0.1, 0.7), 0.3, Twist::Rate(0.0)).expect("no cusp"),
            plane,
            "in a plane the minimizing motion is made as the frame of the plane"
        );
        // The general frame, by a reference across the tangents, integrated.
        let reference = spine.tangent_cone(0.1, 0.7).axis().any_perpendicular();
        let minimizing = SweepMotion::with_binormal(
            spine.clone(),
            Reference::Whole(reference),
            (Binormal::Minimizing, Range::ALL),
            0.3,
            Twist::Rate(0.0),
        );
        for v in [0.1, 0.3, 0.55, 0.7] {
            let p = Vec3::new(0.3, -0.2, 0.4);
            let (a, b) = (
                plane.transform(v).apply_point(p),
                minimizing.transform(v).apply_point(p),
            );
            assert!(a.dist(b) < 1e-9, "at {v}: {a:?} against {b:?}");
        }
    }
}

#[test]
fn the_minimizing_frame_does_not_turn_about_the_tangent_and_matches_double_reflection() {
    for spine in [space_spine(), two_span_space_spine()] {
        minimizing_frame_against_double_reflection(&spine, (0.0, 1.0));
    }
}

/// The minimizing motion along `spine` over the range [t0, t1] against the frame carried by double reflection.
fn minimizing_frame_against_double_reflection(spine: &Curve, (t0, t1): (f64, f64)) {
    let m = SweepMotion::minimizing(spine.clone(), (t0, t1), t0, Twist::Rate(0.0)).expect("no cusp");
    assert!(!m.lies_across(), "a spine in space");
    for v in [0.2, 0.5, 0.9].map(|part| t0 + (t1 - t0) * part) {
        let f = m.moving(v, 1);
        assert!(f.omega[0].dot(f.c3).abs() < 1e-12, "no turn about T at {v}");
        let p1 = spine.derivative(v);
        let expected = p1.cross(spine.derivatives(v, 2).at(2)) * (1.0 / p1.dot(p1));
        assert!(f.omega[0].dist(expected) < 1e-12, "ω = T × T′ at {v}");
    }
    // The frame carried by double reflection on 4000 steps per unit, against the motion at the end.
    let steps = (4000.0 * (t1 - t0)) as usize;
    let start = m.start();
    let mut normal = start.x();
    let (mut x, mut tangent) = (spine.eval(t0), start.z());
    for k in 1..=steps {
        let t = t0 + (t1 - t0) * k as f64 / steps as f64;
        let (x1, tangent1) = (spine.eval(t), spine.derivative(t).normalized().expect("a tangent"));
        let v1 = x1 - x;
        let c1 = v1.dot(v1);
        let reflected = normal - v1 * (2.0 / c1 * v1.dot(normal));
        let reflected_tangent = tangent - v1 * (2.0 / c1 * v1.dot(tangent));
        let v2 = tangent1 - reflected_tangent;
        let c2 = v2.dot(v2);
        normal = reflected - v2 * (2.0 / c2 * v2.dot(reflected));
        (x, tangent) = (x1, tangent1);
    }
    let end = m.transform(t1).apply_vector(start.x());
    assert!(end.dist(normal) < 1e-6, "{end:?} against {normal:?}");
}

#[test]
fn a_minimizing_sweep_lies_where_its_profile_is_given_and_its_derivatives_match_the_differences() {
    for (s, at) in minimizing_sweeps() {
        for u in [0.0, 1.0, 2.5, 4.0] {
            assert!(s.eval(u, at).dist(s.profile().eval(u)) < 1e-12, "{s}");
        }
        for (u, dv) in [(0.3, 0.0), (2.0, 0.15), (5.0, -0.2)] {
            check_surface_derivatives(&s, u, at + dv);
            check_fourth_derivatives(&s, u, at + dv);
        }
    }
}

#[test]
fn the_minimizing_frame_is_continuous_across_a_knot_of_its_spine() {
    // ψ is kept per span: on both sides of the knot at 0.5 the motion carries a point to the same place, and its turn
    // about the tangent matches the frame carried over the knot.
    let m = SweepMotion::minimizing(two_span_space_spine(), (0.0, 1.0), 0.25, Twist::Rate(0.3)).expect("no cusp");
    let p = Vec3::new(0.4, -0.3, 0.2);
    let step = 1e-9;
    let (before, after) = (m.transform(0.5 - step), m.transform(0.5 + step));
    assert!(before.apply_point(p).dist(after.apply_point(p)) < 1e-7);
    let behind = SweepMotion::minimizing(two_span_space_spine(), (0.0, 1.0), 0.75, Twist::Rate(0.3)).expect("no cusp");
    let (before, after) = (behind.transform(0.5 - step), behind.transform(0.5 + step));
    assert!(
        before.apply_point(p).dist(after.apply_point(p)) < 1e-7,
        "from the second span back"
    );
}

/// A closed curve of one span that runs out of its plane: over a half of it the tangents stay narrower than a right
/// angle, and over the other half they run back through every direction across the first.
fn closed_space_spine() -> Curve {
    let circle = |t: f64| Vec3::new(10.0 * cos(TAU * t), 10.0 * sin(TAU * t), 2.0 * sin(2.0 * TAU * t));
    let count = 8;
    let knots = KnotVector::new(3, (0..=count).map(|k| k as f64 / count as f64).collect(), true).expect("valid knots");
    let points = (0..count).map(|k| circle(k as f64 / count as f64)).collect();
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ))
}

#[test]
fn a_minimizing_motion_ends_where_its_reference_would_lie_along_a_tangent() {
    let spine = closed_space_spine();
    let (t0, t1) = (0.0, 0.25);
    let motion = SweepMotion::minimizing(spine.clone(), (t0, t1), t0, Twist::Rate(0.0)).expect("no cusp");
    let (lo, hi) = motion.reach().ends();
    // The reach holds the range, goes on beyond it, and keeps the angle of the reference to the tangents.
    assert!(lo < t0 && hi > t1 && hi - lo < 1.0, "[{lo}, {hi}]");
    let lean = |t: f64| {
        spine
            .derivative(t)
            .normalized()
            .expect("a tangent")
            .dot(motion.direction())
            .abs()
    };
    for t in part_bounds(lo, hi, 200) {
        assert!(lean(t) < sin(REFERENCE_CONE) + 1e-12, "{t}");
    }
    // Around the whole curve some tangent lies along the reference, near enough for its turn to have no bound.
    assert!(
        part_bounds(0.0, 1.0, 2000).any(|t| lean(t) > 0.99),
        "the spine turns through the reference"
    );
    // The motion is defined over all of the reach, continuous and without a turn about the tangent.
    for t in part_bounds(lo, hi, 20) {
        let f = motion.moving(t, 1);
        assert!(f.omega[0].dot(f.c3).abs() < 1e-9, "no turn about T at {t}");
    }
    let p = Vec3::new(10.5, 0.0, 0.4);
    for t in part_bounds(lo, hi, 400).collect::<Vec<_>>().windows(2) {
        let step = motion
            .transform(t[0])
            .apply_point(p)
            .dist(motion.transform(t[1]).apply_point(p));
        assert!(step < 100.0 * (t[1] - t[0]), "{t:?}");
    }
    // The surface ends there with the reason, and has no period along a part of its spine.
    let binormal = motion.axes(t0, spine.derivative(t0).normalized().expect("a tangent")).1;
    let surface = SweepSurface::along(ring_about(&spine, binormal, t0, 0.4), motion);
    let domain = surface.domain(Box2::new(Vec2::new(0.0, -1.0), Vec2::new(1.0, 1.0)));
    assert_eq!((domain.range.min.y, domain.range.max.y), (lo, hi));
    assert_eq!(domain.limit(SurfaceSide::VMin), Some(DomainLimit::Singular));
    assert_eq!(domain.limit(SurfaceSide::VMax), Some(DomainLimit::Singular));
    assert_eq!(surface.periods().1, None);
    // Within the reach the request ends the domain.
    let inside = surface.domain(Box2::new(Vec2::new(0.0, t0), Vec2::new(1.0, t1)));
    assert_eq!((inside.range.min.y, inside.range.max.y), (t0, t1));
    assert_eq!(inside.limits, [None; 4]);
}

#[test]
fn the_bounds_of_a_minimizing_sweep_hold() {
    for (s, at) in minimizing_sweeps() {
        for region in space_regions(at) {
            check_surface_bounds(&s, region);
        }
        let region = Box2::new(Vec2::new(1.0, at - 0.1), Vec2::new(1.6, at + 0.1));
        check_higher_derivative_bounds(&s, region);
        let (u0, u1) = PROFILE_RANGE;
        let near = Box2::new(Vec2::new(u0, at - ABOUT_THE_PLACE), Vec2::new(u1, at + ABOUT_THE_PLACE));
        check_enclosures_shrink(&s, near, 3);
        check_surface_transform(&s, &motion(), 0.4, at - 0.2);
        check_surface_transform(&s, &reflection(), 2.0, at + 0.3);
    }
}

/// A spline through ten places on a rising spiral of radius 10, which winds a turn and three quarters: its tangents
/// have no direction across all of them.
fn winding_spine() -> Curve {
    let nodes: Vec<f64> = (0..10).map(f64::from).collect();
    let points: Vec<Vec3> = nodes
        .iter()
        .map(|&t| Vec3::new(10.0 * cos(1.2 * t), 10.0 * sin(1.2 * t), t + 0.4 * sin(2.0 * t)))
        .collect();
    let ends = crate::CubicEnds::Open([None, None]);
    Curve::Nurbs(Arc::new(
        NurbsCurve::interpolating(&nodes, &points, ends).expect("regular"),
    ))
}

/// Sweeps with a minimizing frame whose reference changes along the spine: along the winding spine with and without
/// twist, from its start and from its middle, and around the closed one.
fn long_sweeps() -> Vec<(SweepSurface, f64)> {
    [
        (winding_spine(), (0.0, 9.0), 0.0, Twist::Rate(0.0)),
        (winding_spine(), (0.0, 9.0), 4.3, Twist::Rate(0.05)),
        (
            closed_space_spine(),
            (0.0, 1.0),
            0.0,
            Twist::Turns { turns: 0, runs: 1 },
        ),
        (
            closed_space_spine(),
            (0.3, 1.3),
            0.3,
            Twist::Turns { turns: 1, runs: 2 },
        ),
    ]
    .into_iter()
    .map(|(spine, range, at, twist)| {
        let motion = SweepMotion::minimizing(spine.clone(), range, at, twist).expect("no cusp");
        assert!(
            matches!(motion.reference, Reference::Sections(_)),
            "the tangents turn too far"
        );
        let binormal = motion.start().y();
        (SweepSurface::along(ring_about(&spine, binormal, at, 0.8), motion), at)
    })
    .collect()
}

#[test]
fn a_reference_that_changes_carries_the_minimizing_frame() {
    minimizing_frame_against_double_reflection(&winding_spine(), (0.0, 9.0));
    minimizing_frame_against_double_reflection(&closed_space_spine(), (0.0, 1.0));
}

#[test]
fn a_spine_that_is_a_cusp_but_for_the_resolution_has_no_minimizing_frame() {
    // The curve in the plane has a cusp in its middle, which its height opens to a turn.
    let motion = |height: f64| {
        let points = vec![
            Vec3::ZERO,
            Vec3::new(100.0, 100.0, height),
            Vec3::new(0.0, 100.0, -height),
            Vec3::new(100.0, 0.0, 0.0),
        ];
        let spine = Curve::Nurbs(Arc::new(NurbsCurve::bezier(points).expect("regular")));
        SweepMotion::minimizing(spine, (0.0, 1.0), 0.0, Twist::Rate(0.0))
    };
    assert!(motion(1.0).is_some());
    assert!(motion(0.01).is_some());
    assert!(
        motion(1e-5).is_none(),
        "half a turn within a ten-millionth of the range"
    );
}

#[test]
fn a_straight_spine_has_a_minimizing_frame_unless_it_runs_back_on_itself() {
    let motion = |places: &[f64], range: (f64, f64)| {
        // As far beside the line as the linear resolution does not tell.
        let points = places.iter().enumerate();
        let points = points.map(|(k, &x)| Vec3::new(x, 1e-9 * k as f64, 0.0));
        let spine = Curve::Nurbs(Arc::new(NurbsCurve::bezier(points.collect()).expect("regular")));
        SweepMotion::minimizing(spine, range, range.0, Twist::Rate(0.0))
    };
    // The control points go to and fro, the curve does not.
    let there = motion(&[0.0, 10.0, 5.0, 15.0], (0.0, 1.0)).expect("one way");
    let moved = there.transform(1.0).apply_point(Vec3::new(0.0, 2.0, 1.0));
    assert!(moved.dist(Vec3::new(15.0, 2.0, 1.0)) < 1e-6);
    // Ten on and forty back: it turns at a fifth of its range.
    let back = [0.0, 10.0, -30.0];
    assert!(motion(&back, (0.0, 1.0)).is_none(), "there and back");
    assert!(motion(&back, (0.0, 0.19)).is_some(), "there");
}

#[test]
fn the_frame_by_the_reference_is_the_same_on_both_sides_of_a_change() {
    for (s, _) in long_sweeps() {
        let m = s.motion();
        let sections = m.reference.sections_over(Range::new(-1.5, 6.0));
        assert!(sections.len() > 3, "{} sections", sections.len());
        for pair in sections.windows(2) {
            assert_eq!(pair[0].range.hi(), pair[1].range.lo(), "the sections follow each other");
            let v = pair[1].range.lo();
            let tangent = m.spine().derivative(v).normalized().expect("a tangent");
            let [before, after] = [pair[0], pair[1]].map(|section| normal_by(section.direction, tangent));
            let turn = after.angle_about(before, tangent);
            let expected = if pair[1].round > pair[0].round {
                m.reference.round().expect("a closed spine").turn
            } else {
                0.0
            };
            assert!((turn - expected).abs() < 1e-12, "at {v}: {turn} against {expected}");
        }
        // Every tangent of a section keeps the angle to its direction.
        for section in &sections {
            let part = section
                .range
                .meet_exact(Range::new(-1.5, 6.0))
                .expect("a section that meets the range");
            for v in part_bounds(part.lo(), part.hi(), 20) {
                let lean = m
                    .spine()
                    .derivative(v)
                    .normalized()
                    .expect("a tangent")
                    .dot(section.direction);
                assert!(lean.abs() < sin(SECTION_CONE) + 1e-9, "{lean} at {v}");
            }
        }
    }
}

#[test]
fn a_sweep_whose_reference_changes_is_smooth_there() {
    for (s, at) in long_sweeps() {
        for u in [0.0, 1.0, 2.5, 4.0] {
            assert!(s.eval(u, at).dist(s.profile().eval(u)) < 1e-12, "{s}");
        }
        let (lo, hi) = (at - 0.1, at + 0.95);
        let changes = s.motion().reference.changes(Range::new(lo, hi));
        for v in changes.iter().copied().chain([at + 0.35, at + 0.8]) {
            let (before, after) = (s.eval(1.3, v - 1e-9), s.eval(1.3, v + 1e-9));
            assert!(before.dist(after) < 1e-6, "{s} at {v}");
            // At a knot of the spine its third derivative jumps, and the differences across it say nothing.
            if s.spine().span_at(v).0.to_bits() != s.spine().span_at(v - 1e-3).0.to_bits() {
                continue;
            }
            check_surface_derivatives(&s, 1.3, v);
            check_fourth_derivatives(&s, 1.3, v);
        }
    }
}

#[test]
fn the_bounds_of_a_sweep_hold_across_the_changes_of_its_reference() {
    for (s, at) in long_sweeps() {
        // The closed spine turns its tangent once around per unit, the winding one by about a radian.
        let scale = if s.spine().period().is_some() { 1.0 / TAU } else { 1.0 };
        let range = Range::new(at - 0.2 * scale, at + 5.0 * scale);
        for v in s.motion().reference.changes(range) {
            for reach in [0.3, 0.05, 0.004].map(|reach| reach * scale) {
                let region = Box2::new(Vec2::new(0.2, v - 0.7 * reach), Vec2::new(1.1, v + reach));
                check_surface_bounds(&s, region);
            }
            let region = Box2::new(Vec2::new(0.2, v - 0.01 * scale), Vec2::new(0.6, v + 0.02 * scale));
            // Across a knot of the spine its third derivative jumps, and the higher ones have no bound.
            if s.spine().spans(region.min.y, region.max.y).len() == 2 {
                check_higher_derivative_bounds(&s, region);
            }
        }
        check_surface_transform(&s, &motion(), 0.4, at + 4.0 * scale);
        check_surface_transform(&s, &reflection(), 2.0, at + 1.9 * scale);
        // A range over many changes has a box that holds the surface over it.
        let long = Box2::new(Vec2::new(0.0, at), Vec2::new(TAU, at + 6.0 * scale));
        let hull = s.bounding_box(long);
        for (u, v) in
            part_bounds(0.0, TAU, 12).flat_map(|u| part_bounds(long.min.y, long.max.y, 40).map(move |v| (u, v)))
        {
            assert!(hull.contains(s.eval(u, v)), "{s} at ({u}, {v})");
        }
    }
}

#[test]
fn a_minimizing_sweep_around_a_closed_spine_closes() {
    for (s, at) in long_sweeps() {
        let (Twist::Turns { runs, .. }, Some(period)) = (s.twist(), s.spine().period()) else {
            assert_eq!(s.periods().1, None, "{s}");
            continue;
        };
        let round = f64::from(runs) * period;
        assert_eq!(s.periods().1, Some(round));
        assert!(s.motion().reach().is_all() && !s.motion().untwisted());
        for (u, dv) in [(0.0, 0.0), (1.0, 0.4), (2.5, 0.999_999), (4.0, -0.3)] {
            for k in [-2.0, 1.0, 3.0] {
                let (a, b) = (s.eval(u, at + dv), s.eval(u, at + dv + k * round));
                assert!(a.dist(b) < 1e-9, "{s}: {a:?} against {b:?}");
            }
        }
        // By the image under a reflection the profile turns the other way.
        let image = s.motion().similar(&reflection()).expect("a spline has an image");
        assert!((image.rate() + s.motion().rate()).abs() < 1e-12);
    }
}

#[test]
fn motions_along_parts_of_one_spine_move_alike() {
    let along = |range: (f64, f64), at: f64, rate: f64| {
        SweepMotion::minimizing(winding_spine(), range, at, Twist::Rate(rate)).expect("no cusp")
    };
    let (whole, part) = (along((0.0, 9.0), 0.0, 0.1), along((4.0, 5.0), 4.5, 0.1));
    assert!(whole.moves_as(&part) && whole != part);
    assert!(!whole.moves_as(&along((0.0, 9.0), 0.0, 0.2)), "another twist");
    let p = Vec3::new(3.0, -2.0, 1.0);
    let carried = |m: &SweepMotion| m.transform(4.9).apply_point(m.transform(4.1).inverse().apply_point(p));
    assert!(carried(&whole).dist(carried(&part)) < 1e-9);
    let by_direction = SweepMotion::new(space_spine(), Vec3::Z, 0.0, Twist::Rate(0.0));
    assert!(
        !by_direction
            .moves_as(&SweepMotion::minimizing(space_spine(), (0.0, 1.0), 0.0, Twist::Rate(0.0)).expect("no cusp"))
    );
}

#[test]
fn a_minimizing_motion_over_a_long_part_of_a_closed_spine_ends_beyond_it() {
    // Three quarters of the closed spine: no whole period, so the motion has ends, and a reach beyond them.
    let motion = SweepMotion::minimizing(closed_space_spine(), (0.1, 0.85), 0.1, Twist::Rate(0.0)).expect("no cusp");
    let (lo, hi) = motion.reach().ends();
    assert!(
        lo < 0.1 && hi > 0.85 && lo.is_finite() && hi.is_finite(),
        "[{lo}, {hi}]"
    );
    let whole = SweepMotion::minimizing(closed_space_spine(), (0.1, 1.1), 0.1, Twist::Rate(0.0)).expect("no cusp");
    let p = Vec3::new(10.0, 1.0, 0.0);
    for v in part_bounds(lo, hi, 50) {
        let (a, b) = (motion.transform(v).apply_point(p), whole.transform(v).apply_point(p));
        assert!(a.dist(b) < 1e-9, "at {v}: {a:?} against {b:?}");
    }
}

/// A segment along x from `from` to `to` in the plane y = 0, as the curve of a profile.
fn segment_along_x(from: f64, to: f64) -> [CarriedCurve; 1] {
    let line = Curve::Line(Line::new(Vec3::new(from, 0.0, 0.0), Vec3::X));
    [CarriedCurve {
        curve: line,
        t0: 0.0,
        t1: to - from,
        analytic: false,
    }]
}

/// The motion along the circle of radius 2 about the origin in z = 0 from (2, 0, 0) along +y, whose centre of curvature
/// is the origin, 2 from the start along the principal normal, −x.
fn round_motion() -> SweepMotion {
    let spine = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        2.0,
    ));
    SweepMotion::new(spine, Vec3::Z, 0.0, Twist::Rate(0.0))
}

#[test]
fn a_profile_short_of_the_centre_of_curvature_moves_forward_one_beyond_it_backward_and_one_that_reaches_it_folds() {
    let motion = round_motion();
    let side = |from: f64, to: f64, run: (f64, f64)| {
        motion.plane_crossing(&segment_along_x(from, to), Vec3::Y, run, None, LINEAR_RESOLUTION)
    };
    // The point at x of the plane y = 0 lies 2 − x from the start along the principal normal, so it moves per length of
    // the path by 1 − (2 − x) / 2 = x / 2 along the tangent: forward for x above 0 (the centre), backward below it.
    assert_eq!(side(0.5, 1.5, (1.0, 1.0)), PlaneCrossing::Forward);
    assert_eq!(
        side(1.0, 3.0, (1.0, 1.0)),
        PlaneCrossing::Forward,
        "outside the circle, faster"
    );
    assert_eq!(side(-2.0, -1.0, (1.0, 1.0)), PlaneCrossing::Backward);
    assert_eq!(
        side(-1.0, 1.0, (1.0, 1.0)),
        PlaneCrossing::Folds,
        "the segment passes the centre"
    );
    assert_eq!(
        side(0.0, 1.0, (1.0, 1.0)),
        PlaneCrossing::Folds,
        "the segment ends at the centre"
    );
    // Run against the parameter of the spine the points move the other way through the plane.
    assert_eq!(side(0.5, 1.5, (-1.0, -1.0)), PlaneCrossing::Backward);
    assert_eq!(side(-1.0, 1.0, (-1.0, -1.0)), PlaneCrossing::Folds);
}

#[test]
fn a_profile_that_moves_only_along_its_plane_is_along_and_one_carried_along_itself_folds() {
    // A segment in the plane z = 0 of the circle moves along that plane, across itself: a flat ribbon.
    let motion = round_motion();
    let ribbon = motion.plane_crossing(&segment_along_x(0.5, 1.5), Vec3::Z, (1.0, 1.0), None, LINEAR_RESOLUTION);
    assert_eq!(ribbon, PlaneCrossing::Along);
    // Translated along z, a segment in the plane z = 0 leaves it forward; a segment along z is carried along itself and
    // sweeps nothing: its points move, but not across it.
    let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    let translation = SweepMotion::new(spine, Vec3::Y, 0.0, Twist::Rate(0.0));
    let leaves = translation.plane_crossing(&segment_along_x(0.5, 1.5), Vec3::Z, (2.0, 1.0), None, LINEAR_RESOLUTION);
    assert_eq!(leaves, PlaneCrossing::Forward);
    let tangent = [CarriedCurve {
        curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)),
        t0: 0.0,
        t1: 1.0,
        analytic: false,
    }];
    let along_itself = translation.plane_crossing(&tangent, Vec3::X, (2.0, 1.0), None, LINEAR_RESOLUTION);
    assert_eq!(along_itself, PlaneCrossing::Folds);
}

#[test]
fn a_line_of_the_profile_is_decided_by_its_ends_as_a_spline_along_it_is_by_its_boxes() {
    /// The speed, per length of the spine, from which on the side counts as told by the samples.
    const TOLD: f64 = 0.01;
    /// The most parts of the spine between two samples.
    const PARTS: usize = 400;
    let mut random = SplitMix64::new(9);
    let mut told = Vec::new();
    for case in 0..90 {
        let twist = Twist::Rate([0.0, 0.05][case % 2]);
        let motion = SweepMotion::minimizing(winding_spine(), (0.0, 3.0), 0.0, twist).expect("no cusp");
        // In a plane that leans against that across the path by up to a few tenths.
        let start = motion.start();
        let lean = |random: &mut SplitMix64| random.between(-0.3, 0.3);
        let normal = (Vec3::Z + Vec3::X * lean(&mut random) + Vec3::Y * lean(&mut random))
            .normalized()
            .expect("a normal");
        let ends = [(); 2].map(|()| {
            let (x, y) = (random.between(-16.0, 16.0), random.between(-16.0, 16.0));
            Vec3::new(x, y, -(x * normal.x + y * normal.y) / normal.z)
        });
        let speeds: Vec<f64> = part_bounds(0.0, 3.0, PARTS)
            .flat_map(|v| ends.map(|end| motion.normal_speed(&Box3::from_point(end), normal, v, v)))
            .map(|speed| speed.expect("a place").middle())
            .collect();
        let (least, most) = speeds
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &s| (a.min(s), b.max(s)));

        let [a, b] = ends.map(|end| start.to_world().apply_point(end));
        let decided = |curve: Curve, t1: f64| {
            let curves = [CarriedCurve {
                curve,
                t0: 0.0,
                t1,
                analytic: false,
            }];
            let normal = start.to_world().apply_vector(normal);
            motion.plane_crossing(&curves, normal, (3.0, 1.0), None, LINEAR_RESOLUTION)
        };
        let along = (b - a).normalized().expect("two points");
        let line = decided(Curve::Line(Line::new(a, along)), a.dist(b));
        let spline = NurbsCurve::bezier(vec![a, b]).expect("regular");
        let general = decided(Curve::Nurbs(Arc::new(spline)), 1.0);
        assert!(
            line == general || general == PlaneCrossing::Folds,
            "case {case}: {line:?} by the ends, {general:?} by the boxes, speeds from {least} to {most}"
        );
        let expected = if least > TOLD {
            PlaneCrossing::Forward
        } else if most < -TOLD {
            PlaneCrossing::Backward
        } else if least < -TOLD && most > TOLD {
            PlaneCrossing::Folds
        } else {
            continue;
        };
        assert_eq!(line, expected, "case {case}: speeds from {least} to {most}");
        told.push(expected);
    }
    let count = |side: PlaneCrossing| told.iter().filter(|&&known| known == side).count();
    let [forward, folds] = [PlaneCrossing::Forward, PlaneCrossing::Folds].map(count);
    assert!(forward > 10 && folds > 10, "{forward} forward and {folds} folded");
}

/// The sweep of the line through (2, 0, 0) along −x, in the normal plane of the circle of radius 2 about the origin in
/// z = 0 at its start: its point at the parameter u lies 2 − u from the axis of the circle.
fn across_a_circle() -> SweepSurface {
    let spine = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        2.0,
    ));
    let across = Curve::Line(Line::new(Vec3::new(2.0, 0.0, 0.0), -Vec3::X));
    SweepSurface::new(across, spine, Vec3::Z, 0.0, Twist::Rate(0.0))
}

/// The region [u0, u1] × [v0, v1].
fn region_of(u: (f64, f64), v: (f64, f64)) -> Box2 {
    Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1))
}

#[test]
fn the_forward_normal_is_that_of_the_plane_of_the_profile_to_the_side_of_the_path() {
    let sweep = |profile| SweepSurface::new(profile, line_spine(), Vec3::Z, 0.0, Twist::Rate(0.0));
    let along = Vec3::new(0.6, 0.8, 0.0);
    // A circle in the plane across x, its own normal with the path or against it.
    for side in [1.0, -1.0] {
        let frame = Frame::new(Vec3::ZERO, Vec3::X * side, Vec3::Z).expect("not parallel");
        let normal = sweep(Curve::Circle(Circle::new(frame, 0.5))).forward_normal(0.0);
        assert!(normal.expect("a plane across the path").dist(Vec3::X) < 1e-12);
    }
    // A line lies in many planes: the one taken is turned as little as can be from the one across the path.
    let line = |direction| sweep(Curve::Line(Line::new(Vec3::ZERO, direction))).forward_normal(0.0);
    assert!(line(Vec3::Z).expect("across the path").dist(along) < 1e-12);
    assert!(line(Vec3::Y).expect("across the path in part").dist(Vec3::X) < 1e-12);
    // Along the path, a plane that holds the path, and a profile in no plane.
    assert_eq!(line(along), None);
    let flat = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    assert_eq!(sweep(Curve::Circle(Circle::new(flat, 0.5))).forward_normal(0.0), None);
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots of one span");
    let points = vec![Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::new(1.0, 1.0, 1.0)];
    let twisted = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular");
    assert_eq!(sweep(Curve::Nurbs(Arc::new(twisted))).forward_normal(0.0), None);
}

#[test]
fn a_sweep_runs_forward_short_of_the_centre_of_curvature_and_not_through_or_beyond_it() {
    let sweep = across_a_circle();
    assert!(sweep.runs_forward_over(region_of((0.0, 1.5), (-1.0, 1.0))));
    // On both sides of the spine, also where the region lies wholly after or before the start of the motion.
    assert!(sweep.runs_forward_over(region_of((-3.0, 1.5), (1.0, 2.0))));
    assert!(sweep.runs_forward_over(region_of((-3.0, 1.5), (-2.0, -1.0))));
    // Through the centre it folds; wholly beyond it the surface is regular but turned over against its spine.
    assert!(!sweep.runs_forward_over(region_of((0.0, 3.0), (-1.0, 1.0))));
    assert!(!sweep.runs_forward_over(region_of((2.5, 3.5), (-1.0, 1.0))));
    // Against the general proof: beyond the centre the motion carries the profile backward through its plane.
    let curves = [CarriedCurve {
        curve: sweep.profile().clone(),
        t0: 2.5,
        t1: 3.5,
        analytic: false,
    }];
    let beyond = sweep
        .motion()
        .plane_crossing(&curves, Vec3::Y, (1.0, 1.0), None, LINEAR_RESOLUTION);
    assert_eq!(beyond, PlaneCrossing::Backward);
}

#[test]
fn a_sweep_runs_forward_only_with_a_profile_in_a_plane_the_spine_crosses() {
    // A ring about a straight spine lies in its normal plane: the cylinder.
    let spine = line_spine();
    let ring = ring_about(&spine, Vec3::Z, 0.0, 0.4);
    let tube = SweepSurface::new(ring, spine.clone(), Vec3::Z, 0.0, Twist::Rate(0.0));
    assert!(tube.runs_forward_over(region_of((0.0, 6.0), (-1.0, 3.0))));
    // A ring whose plane holds the tangent of the spine moves along its plane.
    let tangent = spine.derivative(0.0).normalized().expect("a tangent");
    let along = Frame::new(spine.eval(0.0), Vec3::Z, tangent).expect("not parallel");
    let flat = SweepSurface::new(
        Curve::Circle(Circle::new(along, 0.4)),
        spine.clone(),
        Vec3::Z,
        0.0,
        Twist::Rate(0.0),
    );
    assert!(!flat.runs_forward_over(region_of((0.0, 6.0), (-1.0, 3.0))));
    // A profile in no plane.
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let p = spine.eval(0.0);
    let points = vec![
        p + Vec3::new(0.0, 0.0, 0.5),
        p + Vec3::new(0.3, 0.0, 0.8),
        p + Vec3::new(0.0, 0.4, 1.1),
        p + Vec3::new(0.2, 0.3, 1.5),
    ];
    let spatial = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ));
    let twisted = SweepSurface::new(spatial, spine, Vec3::Z, 0.0, Twist::Rate(0.0));
    assert!(!twisted.runs_forward_over(region_of((0.0, 1.0), (-1.0, 3.0))));
}

#[test]
fn short_derivative_rows_match_the_full_motion() {
    for (surface, at) in sweeps()
        .into_iter()
        .chain(space_sweeps())
        .chain(helix_sweeps())
        .chain(minimizing_sweeps())
    {
        for (u, v) in [(0.25, at), (0.75, at + 0.125)] {
            let full = surface.derivatives(u, v, MAX_DERIVATIVE_ORDER);
            for order in 1..MAX_DERIVATIVE_ORDER {
                let short = surface.derivatives(u, v, order);
                for i in 0..=order {
                    for j in 0..=order - i {
                        assert_eq!(short.at(i, j), full.at(i, j));
                    }
                }
            }
        }
    }
}

/// A line through (17.5, 0, 0) that leans by `lean` from the axis of an ellipse of the half axes 17.5 and 10.5,
/// swept around it with `twist`.
fn wall_around_an_ellipse(lean: f64, twist: Twist) -> SweepSurface {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let (sine, cosine) = sin_cos(lean);
    let line = Line::new(Vec3::new(17.5, 0.0, 0.0), Vec3::new(-sine, 0.0, cosine));
    let ellipse = Curve::Ellipse(Ellipse::new(frame, 17.5, 10.5));
    SweepSurface::new(Curve::Line(line), ellipse, Vec3::Z, 0.0, twist)
}

#[test]
fn the_higher_bounds_of_a_wall_go_by_its_distance_from_the_axis_the_frame_turns_about() {
    let around = |low: f64, high: f64| Box2::new(Vec2::new(low, 0.2), Vec2::new(high, 0.5));
    // A wall along the axis lies on it: no point of the profile moves with the turn of the frame, at any height.
    let upright = wall_around_an_ellipse(0.0, Twist::Rate(0.0));
    let bounds = |s: &SweepSurface, region: Box2| s.higher_derivative_bounds(region).expect("bounds").third;
    assert_eq!(bounds(&upright, around(0.0, 1.0)), bounds(&upright, around(0.0, 1e4)));
    // One that leans leaves the axis by the sine of the lean over its height, and the part of the bound that the turn
    // adds to that of the spine grows with that distance.
    let leaning = wall_around_an_ellipse(0.1, Twist::Rate(0.0));
    let of_the_spine = bounds(&upright, around(0.0, 1.0))[0].value();
    let [low, high] = [1.0, 100.0].map(|height| bounds(&leaning, around(0.0, height))[0].value() - of_the_spine);
    assert!(low > 0.0 && (high / low - 100.0).abs() < 1e-6, "{low} and {high}");
    // A twist turns the frame about the tangent too, and every distance counts.
    let twisted = wall_around_an_ellipse(0.0, Twist::Rate(0.05));
    assert!(bounds(&twisted, around(0.0, 100.0))[0].value() > bounds(&twisted, around(0.0, 1.0))[0].value());
    for s in [&upright, &leaning, &twisted] {
        for region in [around(0.0, 1.0), around(20.0, 60.0)] {
            check_higher_derivative_bounds(s, region);
        }
    }
}

/// Sweeps along every type of spine by the motion that does not turn the profile, with a ring in the normal plane of
/// the spine and an oblique profile.
fn translational_sweeps() -> Vec<(SweepSurface, f64)> {
    [
        (space_spine(), 0.4),
        (circle_spine(), 0.7),
        (ellipse_spine(), 1.2),
        (line_spine(), 0.5),
        (nurbs_spine(), 0.3),
    ]
    .into_iter()
    .flat_map(|(spine, at)| {
        [ring_about(&spine, Vec3::Z, at, 0.4), oblique_about(&spine, at)].map(|profile| {
            (
                SweepSurface::along(profile, SweepMotion::translating(spine.clone(), at)),
                at,
            )
        })
    })
    .collect()
}

#[test]
fn a_motion_that_does_not_turn_the_profile_adds_the_way_of_the_spine_to_it() {
    for (s, at) in translational_sweeps() {
        let m = s.motion();
        assert!(!m.follows() && !m.lies_across() && m.screw().is_none(), "{s}");
        for v in [at, at - 0.2, at + 0.25] {
            let way = s.spine().eval(v) - s.spine().eval(at);
            let moved = m.transform(v);
            for u in [0.0, 1.0, 2.5, 4.0] {
                let point = s.profile().eval(u) + way;
                assert!(s.eval(u, v).dist(point) < 1e-14, "{s} at ({u}, {v})");
                assert!(moved.apply_point(s.profile().eval(u)).dist(point) < 1e-14, "{s}");
            }
            assert!(moved.apply_vector(Vec3::X).dist(Vec3::X) < 1e-15, "{s}");
        }
        for (u, dv) in [(0.3, 0.0), (2.0, 0.25), (5.0, -0.2)] {
            check_surface_derivatives(&s, u, at + dv);
            check_fourth_derivatives(&s, u, at + dv);
        }
        assert!(s.to_string().ends_with(", not turned"), "{s}");
    }
}

#[test]
fn the_bounds_of_a_translational_sweep_hold_and_its_mixed_derivatives_vanish() {
    for (s, at) in translational_sweeps() {
        for region in space_regions(at) {
            check_surface_bounds(&s, region);
        }
        let short = Box2::new(Vec2::new(0.2, at - 0.05), Vec2::new(1.3, at + 0.05));
        check_surface_derivative_bounds(&s, short, Vec2::new(3.0, 3.0));
        let region = Box2::new(Vec2::new(1.0, at - 0.1), Vec2::new(1.6, at + 0.1));
        check_higher_derivative_bounds(&s, region);
        let bounds = s.higher_derivative_bounds(region).expect("bounds");
        for mixed in [&bounds.third[1..3], &bounds.fourth[1..4]].concat() {
            assert_eq!(mixed.value(), 0.0, "{s}");
        }
        let (u0, u1) = PROFILE_RANGE;
        let near = Box2::new(Vec2::new(u0, at - ABOUT_THE_PLACE), Vec2::new(u1, at + ABOUT_THE_PLACE));
        check_enclosures_shrink(&s, near, 3);
    }
}

#[test]
fn the_velocity_of_a_profile_that_is_not_turned_is_the_tangent_of_its_spine() {
    let normal = Vec3::new(0.3, -0.4, 0.8).normalized().expect("not zero");
    for (s, at) in translational_sweeps() {
        let m = s.motion();
        let point = Box3::new(Vec3::new(0.3, -0.2, 0.1), Vec3::new(0.3, -0.2, 0.1));
        let (v0, v1) = (at - 0.15, at + 0.1);
        let velocity = m.velocity(&point, v0, v1).expect("ranges");
        let speed = m.normal_speed(&point, normal, v0, v1).expect("a range");
        for k in 0..=8 {
            let v = v0 + (v1 - v0) * f64::from(k) / 8.0;
            let tangent = s.spine().derivative(v).normalized().expect("a tangent");
            for (c, range) in [tangent.x, tangent.y, tangent.z].into_iter().zip(velocity) {
                assert!(
                    range.lo() - 1e-12 <= c && c <= range.hi() + 1e-12,
                    "{s}: {c} outside {range:?}"
                );
            }
            let along = tangent.dot(normal);
            assert!(
                speed.lo() - 1e-12 <= along && along <= speed.hi() + 1e-12,
                "{s}: {along} outside {speed:?}"
            );
        }
    }
}

#[test]
fn a_translational_sweep_keeps_its_parametrization_under_a_motion_and_a_mirror_and_its_lines_are_the_two_curves() {
    for (s, at) in translational_sweeps() {
        for (t, u, v) in [(motion(), 0.4, at - 0.2), (reflection(), 2.0, at + 0.3)] {
            check_surface_transform(&s, &t, u, v);
            let Some(Surface::Sweep(image)) = s.similar(&t) else {
                panic!("the image of a sweep is a sweep")
            };
            assert!(!image.motion().follows(), "{s}: the image is not turned either");
        }
        let line = s.parameter_line(ParameterAxis::V, 2.0).expect("a point moves");
        let same_kind = std::mem::discriminant(&line) == std::mem::discriminant(s.spine());
        assert!(same_kind, "{s}: the line of v is the spine, moved");
        for v in [at - 0.2, at + 0.25] {
            assert!(line.eval(v).dist(s.eval(2.0, v)) < 1e-13, "{s}");
        }
    }
    // Along a whole circle the surface closes.
    let ring = SweepSurface::along(line_spine(), SweepMotion::translating(circle_spine(), 0.0));
    assert_eq!(ring.periods().1, Some(TAU));
}
