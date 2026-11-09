//! The approximation of surfaces by polynomial patches with certified bounds ([`Surface::approximate`]) and the bounds
//! of the higher derivatives it rests on, per type: the bounds hold at dense samples, they shrink with the region with
//! the order the certificate promises, exact cases are exact, and nothing is given where nothing can be certified.

use std::f64::consts::TAU;
use std::sync::Arc;
use std::time::Instant;

use pm_numerics::{Box2, Vec2, Vec3};

use crate::test_support::{
    check_approximation, check_curve_bounds_to_fourth, check_higher_derivative_bounds, shrinking,
};
use crate::{
    Circle, Curve, CurveEval, Ellipse, ExtrusionSurface, Frame, KnotVector, Line, LoftBlend, LoftSection, LoftSurface,
    NurbsCurve, NurbsSurface, SectionMap, Sphere, Surface, SurfaceEval, SweepSurface, Torus, Twist,
};

fn region(u0: f64, u1: f64, v0: f64, v1: f64) -> Box2 {
    Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
}

/// A clamped knot vector of `degree` over [0, 1] with the inner knots `inner`.
fn clamped(degree: usize, inner: &[f64]) -> Arc<KnotVector> {
    let mut k = vec![0.0; degree + 1];
    k.extend_from_slice(inner);
    k.extend(std::iter::repeat_n(1.0, degree + 1));
    Arc::new(KnotVector::new(degree, k, false).expect("valid knots"))
}

fn circle(z: f64, radius: f64) -> Curve {
    Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("a frame"),
        radius,
    ))
}

/// A cubic curve in the plane z = 0 with two knot intervals, not rational.
fn cubic_profile() -> NurbsCurve {
    let points = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(1.0, 2.0, 0.0),
        Vec3::new(3.0, 2.5, 0.0),
        Vec3::new(4.0, 0.5, 0.0),
        Vec3::new(6.0, 1.0, 0.0),
    ];
    NurbsCurve::new(clamped(3, &[0.5]), points, Vec::new()).expect("a regular cubic")
}

/// A loft through a circle, an ellipse and a circle under a cubic map: 30 mm high, about 10 mm wide.
fn loft() -> LoftSurface {
    let whole = SectionMap::Affine {
        t_start: 0.0,
        t_end: TAU,
    };
    let ellipse = Curve::Ellipse(Ellipse::new(
        Frame::new(Vec3::new(0.5, 0.0, 12.0), Vec3::Z, Vec3::X).expect("a frame"),
        6.0,
        4.0,
    ));
    let bent = SectionMap::Hermite {
        t_start: 0.0,
        t_end: TAU,
        slope_start: 1.5 * TAU,
        slope_end: 0.75 * TAU,
    };
    LoftSurface::new(
        vec![
            LoftSection::new(circle(0.0, 5.0), whole),
            LoftSection::new(ellipse, whole),
            LoftSection::new(circle(30.0, 4.5), bent),
        ],
        LoftBlend::new(&[0.0, 1.0, 2.0]),
    )
}

/// A bicubic wave over [0, 1]² with two knot intervals in u and one in v.
fn wave() -> NurbsSurface {
    let mut points = Vec::new();
    for i in 0..5 {
        for j in 0..4 {
            points.push(Vec3::new(
                i as f64 * 2.0,
                j as f64 * 3.0,
                ((i * 7 + j * 3) % 5) as f64 - 2.0,
            ));
        }
    }
    NurbsSurface::new(clamped(3, &[0.5]), clamped(3, &[]), points, Vec::new()).expect("a regular wave")
}

/// A quarter of the cylinder of radius 2 about z with two knot intervals in v, rational in u.
fn rational_quarter() -> NurbsSurface {
    let arc = [
        Vec3::new(2.0, 0.0, 0.0),
        Vec3::new(2.0, 2.0, 0.0),
        Vec3::new(0.0, 2.0, 0.0),
    ];
    let (mut points, mut weights) = (Vec::new(), Vec::new());
    for (i, p) in arc.iter().enumerate() {
        for z in [0.0, 1.0, 2.0, 3.0, 4.0] {
            points.push(*p + Vec3::new(0.0, 0.0, z));
            weights.push(if i == 1 { std::f64::consts::FRAC_1_SQRT_2 } else { 1.0 });
        }
    }
    NurbsSurface::new(clamped(2, &[]), clamped(3, &[0.5]), points, weights).expect("a regular cylinder")
}

#[test]
fn the_bounds_of_the_curves_hold_their_derivatives_and_mark_a_join() {
    check_curve_bounds_to_fourth(&circle(1.0, 3.0), 0.2, 2.5);
    let ellipse = Ellipse::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 5.0, 2.0);
    check_curve_bounds_to_fourth(&ellipse, -1.0, 4.0);
    let line = Line::new(Vec3::ZERO, Vec3::X);
    assert_eq!(line.derivative_bounds_to_fourth(0.0, 5.0), Some([1.0, 0.0, 0.0, 0.0]));
    let cubic = cubic_profile();
    check_curve_bounds_to_fourth(&cubic, 0.05, 0.45);
    check_curve_bounds_to_fourth(&cubic, 0.1, 0.9);
    // Within one knot interval a cubic has no fourth derivative; across the knot its third may jump.
    assert_eq!(cubic.derivative_bounds_to_fourth(0.05, 0.45).expect("bounds")[3], 0.0);
    assert_eq!(
        cubic.derivative_bounds_to_fourth(0.1, 0.9).expect("bounds")[3],
        f64::INFINITY
    );
    // The extension, a transition and a ray, is bounded as well.
    check_curve_bounds_to_fourth(&cubic, 1.1, 3.0);
    // A rational cubic by the rule of Leibniz on its weights, within a piece, across the knot and up to its extension;
    // a circle of radius 2 as a rational quadratic, whose bounds hold its derivatives by the parameter.
    let points = cubic_profile().points().to_vec();
    let rational =
        NurbsCurve::new(clamped(3, &[0.5]), points, vec![1.0, 0.5, 2.0, 0.7, 1.0]).expect("a regular rational cubic");
    check_curve_bounds_to_fourth(&rational, 0.05, 0.45);
    check_curve_bounds_to_fourth(&rational, 0.1, 0.9);
    check_curve_bounds_to_fourth(&rational, 0.6, 1.4);
    assert_eq!(
        rational.derivative_bounds_to_fourth(0.1, 0.9).expect("bounds")[3],
        f64::INFINITY
    );
    let arc = NurbsCurve::new(
        clamped(2, &[]),
        vec![
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ],
        vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0],
    )
    .expect("a quarter circle");
    check_curve_bounds_to_fourth(&arc, 0.0, 1.0);
    check_curve_bounds_to_fourth(&arc, 0.4, 0.45);
}

#[test]
fn the_bounds_of_a_map_and_of_a_piece_hold_their_derivatives() {
    let map = SectionMap::Hermite {
        t_start: 0.0,
        t_end: 2.0,
        slope_start: 1.0,
        slope_end: 5.0,
    };
    for (u0, u1) in [(0.1, 0.8), (-0.6, -0.1), (1.2, 2.5), (0.5, 1.5)] {
        let b = map.derivative_bounds_to_fourth(u0, u1);
        for k in 0..=40 {
            let u = u0 + (u1 - u0) * k as f64 / 40.0;
            let d = map.derivatives(u);
            for order in 1..=3 {
                assert!(d[order].abs() <= b[order - 1] * (1.0 + 1e-12), "φ^({order}) at {u}");
            }
        }
    }
    assert_eq!(map.derivative_bounds_to_fourth(0.1, 0.8)[3], 0.0);
    assert_eq!(map.derivative_bounds_to_fourth(0.5, 1.5)[3], f64::INFINITY);
    let piece = LoftSection::new(circle(0.0, 3.0), map);
    let b = piece.derivative_bounds_to_fourth(0.1, 0.8).expect("bounds");
    for k in 0..=40 {
        let u = 0.1 + 0.7 * k as f64 / 40.0;
        let d = piece.derivatives(u, 3);
        for order in 1..=3 {
            assert!(d[order].length() <= b[order - 1] * (1.0 + 1e-12), "P^({order}) at {u}");
        }
    }
}

#[test]
fn the_higher_bounds_of_every_type_hold_their_derivatives() {
    let l = loft();
    check_higher_derivative_bounds(&l, region(0.1, 0.3, 0.2, 0.7));
    check_higher_derivative_bounds(&l, region(0.0, 1.0, 0.0, 2.0));
    check_higher_derivative_bounds(&l, region(0.6, 0.9, 1.2, 1.9));
    let extrusion = ExtrusionSurface::new(Curve::Nurbs(Arc::new(cubic_profile())), Vec3::Z);
    check_higher_derivative_bounds(&extrusion, region(0.1, 0.4, -2.0, 3.0));
    check_higher_derivative_bounds(&extrusion, region(0.1, 0.9, -2.0, 3.0));
    let w = wave();
    check_higher_derivative_bounds(&w, region(0.1, 0.4, 0.2, 0.9));
    check_higher_derivative_bounds(&w, region(0.1, 0.9, 0.2, 0.9));
}

#[test]
fn a_loft_is_approximated_within_its_bounds_with_the_promised_order() {
    let s = Surface::Loft(Arc::new(loft()));
    // Over the whole surface, across both nodes and the quarters of the circles: bounds of the third order, coarse.
    let whole = check_approximation(&s, region(0.0, 1.0, 0.0, 2.0));
    assert!(whole.deviation.position.is_finite());
    // Within one span in both directions the certificate has the fourth order: halving the region divides the bound
    // by 16; across a node by 8.
    let inside = region(0.05, 0.2, 0.2, 0.8);
    shrinking(&s, inside, 4, 4);
    let across = region(0.05, 0.2, 0.8, 1.2);
    shrinking(&s, across, 4, 3);
    // A region of 0.3 mm by 0.6 mm: within a few micrometres, and the normals within a hundredth of a degree.
    let small = check_approximation(&s, region(0.1, 0.11, 0.3, 0.32));
    assert!(small.deviation.position < 1e-5, "{:?}", small.deviation);
    assert!(small.deviation.normal_angle < 1e-4, "{:?}", small.deviation);
    assert!(small.least_normal > 0.0);
}

#[test]
fn an_extrusion_of_a_conic_is_approximated_and_one_of_a_piece_of_a_nurbs_is_exact() {
    let s = Surface::Extrusion(Arc::new(ExtrusionSurface::new(circle(0.0, 5.0), Vec3::Z)));
    shrinking(&s, region(0.2, 0.6, -1.0, 3.0), 3, 4);
    // In v the extrusion is linear: the bounds do not depend on the length of the region in v.
    let short = s
        .approximate(region(0.2, 0.6, 0.0, 1.0))
        .expect("an approximation")
        .deviation;
    let long = s
        .approximate(region(0.2, 0.6, -50.0, 50.0))
        .expect("an approximation")
        .deviation;
    assert_eq!(short.position, long.position);
    let line = Surface::Extrusion(Arc::new(ExtrusionSurface::new(
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
        Vec3::Z,
    )));
    assert_eq!(
        check_approximation(&line, region(-1.0, 2.0, 0.0, 1.0))
            .deviation
            .position,
        0.0
    );
    let nurbs = Surface::Extrusion(Arc::new(ExtrusionSurface::new(
        Curve::Nurbs(Arc::new(cubic_profile())),
        Vec3::new(0.0, 0.6, 0.8),
    )));
    let exact = check_approximation(&nurbs, region(0.1, 0.4, -2.0, 3.0));
    assert_eq!(exact.deviation, crate::DeviationBounds::EXACT);
    assert_eq!(exact.patch.degrees(), (3, 1));
    // Across the knot the cubic is no single polynomial: a Taylor patch of the third order.
    let across = check_approximation(&nurbs, region(0.3, 0.7, -2.0, 3.0));
    assert!(across.deviation.position > 0.0);
}

#[test]
fn a_nurbs_surface_is_its_own_piece_within_one_and_approximated_across() {
    let w = wave();
    let s = Surface::Nurbs(Arc::new(w.clone()));
    let r = region(0.1, 0.4, 0.2, 0.9);
    let piece = check_approximation(&s, r);
    assert_eq!(piece.deviation, crate::DeviationBounds::EXACT);
    for (u, v) in [(0.1, 0.2), (0.25, 0.5), (0.4, 0.9)] {
        let (p, ..) = piece.patch.derivatives_at(u, v);
        assert!(p.dist(w.eval(u, v)) < 1e-14);
    }
    shrinking(&s, region(0.3, 0.7, 0.2, 0.9), 3, 3);
    // Rational: exact within one piece, nothing across pieces, which has no bounds.
    let q = Surface::Nurbs(Arc::new(rational_quarter()));
    let exact = check_approximation(&q, region(0.2, 0.7, 0.1, 0.4));
    assert!(exact.patch.is_rational());
    assert_eq!(exact.second_derivatives, [f64::INFINITY; 3]);
    assert!(q.approximate(region(0.2, 0.7, 0.3, 0.7)).is_none());
}

#[test]
fn nothing_is_given_where_nothing_can_be_certified() {
    let sphere = Surface::Sphere(Sphere::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        2.0,
    ));
    assert!(sphere.approximate(region(0.1, 0.5, 0.1, 0.5)).is_none());
    // A sweep along a cubic across the join of its pieces, where its third derivative jumps.
    let spine = Curve::Nurbs(Arc::new(cubic_profile()));
    let profile = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::Z).expect("a frame"),
        0.2,
    ));
    let sweep = Surface::Sweep(Arc::new(SweepSurface::new(
        profile,
        spine,
        Vec3::Z,
        0.0,
        Twist::Rate(0.0),
    )));
    assert!(sweep.approximate(region(0.1, 0.5, 0.4, 0.6)).is_none());
    assert!(sweep.approximate(region(0.1, 0.5, 0.1, 0.3)).is_some());
    let s = Surface::Loft(Arc::new(loft()));
    assert!(s.approximate(region(0.2, 0.2, 0.1, 0.5)).is_none());
    assert!(s.approximate(region(0.2, f64::INFINITY, 0.1, 0.5)).is_none());
    // Beyond the fold of the extension of the cubic map at its end, outside the domain.
    let map = SectionMap::Hermite {
        t_start: 0.0,
        t_end: 1.0,
        slope_start: 0.1,
        slope_end: 0.1,
    };
    let fold = map.regular_range().hi();
    assert!(fold.is_finite());
    let folding = Surface::Loft(Arc::new(LoftSurface::new(
        vec![
            LoftSection::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), map),
            LoftSection::new(Curve::Line(Line::new(Vec3::Z, Vec3::X)), map),
        ],
        LoftBlend::new(&[0.0, 1.0]),
    )));
    assert!(folding.approximate(region(0.5, fold + 1.0, 0.0, 1.0)).is_none());
    assert!(folding.approximate(region(0.2, 0.8, 0.0, 1.0)).is_some());
}

#[test]
fn a_torus_is_approximated_with_the_cone_of_its_normals_in_closed_form() {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let ring = Surface::Torus(Torus::new(frame, 10.0, 2.0));
    check_higher_derivative_bounds(&ring, region(0.2, 0.9, -1.0, 0.5));
    let a = check_approximation(&ring, region(0.2, 0.5, -1.0, -0.7));
    assert_eq!(a.normal_cone, ring.normal_cone(region(0.2, 0.5, -1.0, -0.7)));
    shrinking(&ring, region(0.2, 0.6, 0.3, 0.9), 4, 4);
    // A lemon up to its pole: the patch holds the surface, and the cone of the torus its normals there.
    let lemon = Torus::new(frame, 1.0, 2.0);
    let end = lemon.spindle_end();
    let lemon = Surface::Torus(lemon);
    check_higher_derivative_bounds(&lemon, region(0.0, 1.0, end - 0.5, end));
    let pole = check_approximation(&lemon, region(0.0, 0.3, end - 0.2, end - 0.1));
    assert!(pole.deviation.position < 1e-3, "{:?}", pole.deviation);
}

#[test]
fn the_same_question_has_the_same_bits() {
    let s = Surface::Loft(Arc::new(loft()));
    let r = region(0.3, 0.45, 0.4, 1.3);
    let (a, b) = (
        s.approximate(r).expect("an approximation"),
        s.approximate(r).expect("an approximation"),
    );
    // Another question in between changes nothing.
    let _ = s.approximate(region(0.0, 1.0, 0.0, 2.0));
    let c = s.approximate(r).expect("an approximation");
    for i in 0..=3 {
        for j in 0..=3 {
            assert_eq!(a.patch.point(i, j).x.to_bits(), b.patch.point(i, j).x.to_bits());
            assert_eq!(a.patch.point(i, j).y.to_bits(), c.patch.point(i, j).y.to_bits());
        }
    }
    assert_eq!(a.deviation, c.deviation);
}

/// The time of an approximation of a loft of three sections and of a NURBS surface, for the report of its cost; run
/// with `--nocapture` to see it. Nothing is asserted about the time, which depends on the machine.
#[test]
fn the_cost_of_an_approximation_is_a_few_evaluations() {
    let s = Surface::Loft(Arc::new(loft()));
    let w = Surface::Nurbs(Arc::new(wave()));
    let count = 2000;
    let start = Instant::now();
    for k in 0..count {
        let u = 0.4 * k as f64 / count as f64;
        assert!(s.approximate(region(u, u + 0.05, 0.3, 0.4)).is_some());
    }
    let loft_time = start.elapsed().as_secs_f64() / count as f64;
    let start = Instant::now();
    for k in 0..count {
        let u = 0.4 * k as f64 / count as f64;
        assert!(w.approximate(region(u, u + 0.05, 0.3, 0.4)).is_some());
    }
    let nurbs_time = start.elapsed().as_secs_f64() / count as f64;
    println!(
        "approximation of a loft of three sections: {:.1} µs, of a bicubic NURBS: {:.1} µs",
        loft_time * 1e6,
        nurbs_time * 1e6
    );
}

#[test]
fn the_fifth_derivative_bound_holds_the_differences_of_the_fourth() {
    let ellipse = Curve::Ellipse(Ellipse::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
        2.0,
    ));
    let points: Vec<Vec3> = (0..7)
        .map(|k| Vec3::new(k as f64, ((k * 5) % 3) as f64, ((k * 2) % 5) as f64 * 0.5))
        .collect();
    let quintic = Curve::Nurbs(Arc::new(
        NurbsCurve::new(clamped(5, &[0.5]), points, Vec::new()).expect("a regular quintic"),
    ));
    let step = 1e-5;
    for (c, t0, t1) in [
        (circle(1.0, 3.0), 0.2, 2.5),
        (ellipse, 0.3, 2.0),
        (quintic.clone(), 0.1, 0.4),
        (quintic.clone(), 0.6, 0.9),
    ] {
        let bound = c.fifth_derivative_bound(t0, t1).expect("a bound");
        for k in 0..=40 {
            let t = t0 + step + (t1 - t0 - 2.0 * step) * k as f64 / 40.0;
            let fourth = |t: f64| c.fourth_derivative(t).expect("a closed form");
            let fifth = ((fourth(t + step) - fourth(t - step)) * (0.5 / step)).length();
            assert!(
                fifth <= bound * (1.0 + 1e-6) + 1e-6,
                "|C⁽⁵⁾| ≈ {fifth} exceeds {bound} at {t}"
            );
        }
    }
    assert_eq!(
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)).fifth_derivative_bound(0.0, 1.0),
        Some(0.0)
    );
    // Across the join of the pieces the fourth derivative of the quintic may jump.
    assert_eq!(quintic.fifth_derivative_bound(0.3, 0.7), Some(f64::INFINITY));
}

#[test]
fn the_ranges_of_a_function_hold_its_derivatives_and_mark_a_join() {
    let f = crate::Nurbs::function(clamped(3, &[0.4]), vec![0.0, 2.0, -1.0, 3.0, 1.0]).expect("five coefficients");
    for (t0, t1) in [(0.05, 0.35), (0.1, 0.9), (0.5, 0.7)] {
        let r = f.derivative_ranges::<5>(t0, t1).expect("not rational");
        for k in 0..=40 {
            let t = t0 + (t1 - t0) * k as f64 / 40.0;
            let d = f.derivatives_at(t, 3);
            for (order, x) in d.iter().enumerate() {
                assert!(
                    r[order].distance_to(*x) <= 1e-12 * (1.0 + x.abs()),
                    "f^({order}) = {x} outside {:?} at {t}",
                    r[order]
                );
            }
        }
        // A cubic has no fourth derivative within a piece; across the knot the third jumps.
        let across = t0 < 0.4 && t1 > 0.4;
        assert_eq!(r[4].hi().is_finite(), !across, "[{t0}, {t1}]");
    }
}

#[test]
fn the_relative_bounds_of_a_loft_hold_its_derivatives_less_the_carried_points() {
    let l = loft();
    let about = |j: usize| Vec3::new(1.0 + j as f64, -2.0, 4.0 * j as f64);
    for r in [region(0.1, 0.3, 0.2, 0.7), region(0.0, 1.0, 0.0, 2.0)] {
        let b = l.relative_derivative_bounds(r, about).expect("bounds");
        for i in 0..=24 {
            for j in 0..=24 {
                let u = r.min.x + (r.max.x - r.min.x) * i as f64 / 24.0;
                let v = r.min.y + (r.max.y - r.min.y) * j as f64 / 24.0;
                let d = l.derivatives(u, v, 3);
                let carried: [Vec3; 4] = l
                    .blend()
                    .weights()
                    .iter()
                    .enumerate()
                    .fold([Vec3::ZERO; 4], |sum, (k, w)| {
                        let dw = w.derivatives_at(v, 3);
                        std::array::from_fn(|m| sum[m] + about(k) * dw[m])
                    });
                for (a, row) in b.iter().enumerate().take(4) {
                    for (m, bound) in row.iter().enumerate().take(4 - a) {
                        let x = if a == 0 { d.at(0, m) - carried[m] } else { d.at(a, m) };
                        assert!(
                            x.length() <= bound * (1.0 + 1e-12) + 1e-12,
                            "|∂u^{a} ∂v^{m} (L − A)| = {} exceeds {bound} at ({u}, {v})",
                            x.length(),
                        );
                    }
                }
            }
        }
    }
}
