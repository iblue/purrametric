//! Tests of the NURBS surface: evaluation against independent shapes, the extension, poles, periodic directions,
//! boxes and cones over every kind of piece, the regular range and the checks of the constructor.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};
use std::sync::Arc;

use pm_numerics::{ANGULAR_RESOLUTION, Box2, Box3, LINEAR_RESOLUTION, Transform, Vec2, Vec3, sin_cos, sqrt};

use crate::test_support::{
    check_higher_derivative_bounds, check_surface_bounds, check_surface_derivative_bounds, check_surface_derivatives,
    check_surface_transform, motion, reflection,
};
use crate::{
    Curve, CurveEval, DomainLimit, Frame, KnotVector, MAX_DERIVATIVE_ORDER, NurbsCurve, NurbsError, NurbsSurface,
    ParameterAxis, Plane, RegularRange, Singularity, SingularityKind, Surface, SurfaceEval, SurfaceSide,
};

/// A clamped knot vector of `degree` over [0, 1] with the inner knots `inner`.
fn clamped(degree: usize, inner: &[f64]) -> Arc<KnotVector> {
    let mut k = vec![0.0; degree + 1];
    k.extend_from_slice(inner);
    k.extend(std::iter::repeat_n(1.0, degree + 1));
    Arc::new(KnotVector::new(degree, k, false).expect("valid knots"))
}

/// A bicubic wave over [0, 3] × [0, 2] with two spans in u and one in v.
pub(crate) fn wave() -> NurbsSurface {
    let (u, v) = (clamped(3, &[0.5]), clamped(3, &[]));
    let mut points = Vec::new();
    for i in 0..5 {
        for j in 0..4 {
            let (x, y) = (i as f64 * 0.75, j as f64 * 2.0 / 3.0);
            points.push(Vec3::new(x, y, 0.3 * ((i * 7 + j * 3) % 5) as f64 - 0.4));
        }
    }
    NurbsSurface::new(u, v, points, Vec::new()).expect("a regular wave")
}

/// A quarter of the cylinder of radius 2 about z, rational of degree 2 in u (the arc from x to y) and 1 in v (z from 0
/// to 3).
pub(crate) fn quarter_cylinder() -> NurbsSurface {
    let (u, v) = (clamped(2, &[]), clamped(1, &[]));
    let arc = [
        Vec3::new(2.0, 0.0, 0.0),
        Vec3::new(2.0, 2.0, 0.0),
        Vec3::new(0.0, 2.0, 0.0),
    ];
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for (i, p) in arc.iter().enumerate() {
        for z in [0.0, 3.0] {
            points.push(*p + Vec3::new(0.0, 0.0, z));
            weights.push(if i == 1 { FRAC_1_SQRT_2 } else { 1.0 });
        }
    }
    NurbsSurface::new(u, v, points, weights).expect("a regular cylinder")
}

/// A bicubic cap whose row at v = 0 is one point (a pole), like a cone towards its apex. The apex is one point with
/// zeros of one sign; 0 · sin of a negative angle would be −0.
pub(crate) fn cap() -> NurbsSurface {
    let (u, v) = (clamped(3, &[]), clamped(3, &[]));
    let mut points = Vec::new();
    for i in 0..4 {
        points.push(Vec3::new(0.0, 0.0, 2.0));
        for j in 1..4 {
            let r = j as f64;
            let (sin, cos) = sin_cos(i as f64 * 0.4 - 0.6);
            points.push(Vec3::new(r * cos, r * sin, 2.0 - 0.5 * r));
        }
    }
    NurbsSurface::new(u, v, points, Vec::new()).expect("a regular cap with a pole")
}

/// A tube periodic in u (four control points around) and open, cubic, in v.
pub(crate) fn tube() -> NurbsSurface {
    let u = Arc::new(KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0], true).expect("periodic"));
    let v = clamped(3, &[]);
    let ring = [(3.0, 0.0), (1.0, 2.5), (-2.0, 1.5), (-2.5, -1.5), (1.0, -3.0)];
    let mut points = Vec::new();
    for (x, y) in ring {
        for j in 0..4 {
            let z = j as f64;
            points.push(Vec3::new(x * (1.0 + 0.1 * z), y, z));
        }
    }
    NurbsSurface::new(u, v, points, Vec::new()).expect("a regular tube")
}

fn region(u0: f64, u1: f64, v0: f64, v1: f64) -> Box2 {
    Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
}

#[test]
fn a_rational_surface_of_degree_two_is_the_cylinder() {
    // The rational case against the analytic surface: every point lies at radius 2.
    let s = quarter_cylinder();
    for i in 0..=8 {
        for j in 0..=4 {
            let (u, v) = (i as f64 / 8.0, j as f64 / 4.0);
            let p = s.eval(u, v);
            assert!((sqrt(p.x * p.x + p.y * p.y) - 2.0).abs() < 1e-14, "at ({u}, {v})");
            assert!((p.z - 3.0 * v).abs() < 1e-14);
            let n = s.normal(u, v);
            assert!(
                (n - Vec3::new(p.x, p.y, 0.0) * 0.5).length() < 1e-12
                    || (n + Vec3::new(p.x, p.y, 0.0) * 0.5).length() < 1e-12
            );
        }
    }
    for (u, v) in [(0.3, 0.4), (0.71, 0.2)] {
        check_surface_derivatives(&s, u, v);
    }
}

/// A rational Bézier patch of the degree `degree` in both directions over [0, 1]²: a gently curved sheet over the unit
/// square, its weights rising evenly from 1 to 1.5 across it.
fn rational_patch(degree: usize) -> NurbsSurface {
    let n = degree + 1;
    let mut points = Vec::with_capacity(n * n);
    let mut weights = Vec::with_capacity(n * n);
    for i in 0..n {
        for j in 0..n {
            let (x, y) = (i as f64 / degree as f64, j as f64 / degree as f64);
            points.push(Vec3::new(x, y, 0.2 * x * (1.0 - y) + 0.1 * y * y));
            weights.push(1.0 + 0.25 * (x + y));
        }
    }
    NurbsSurface::new(clamped(degree, &[]), clamped(degree, &[]), points, weights).expect("a regular patch")
}

#[test]
fn the_extension_of_a_rational_surface_of_any_degree_has_its_regular_range_and_its_derivatives() {
    // Along a side, the transition of a rational surface of the degree q is a rational patch of the degree 3q, and its
    // normal has the numerator of the degree 9q − 1: up to 33 and 98 at the highest degree of a NURBS.
    for degree in [4, 6, crate::MAX_NURBS_DEGREE] {
        let s = rational_patch(degree);
        let range = s.regular_range();
        assert!(
            range.length.iter().all(|&reach| reach > 0.0),
            "degree {degree}: {range:?}"
        );
        // Near the patch, where its normal stays close to the one in its middle: half a width on every side.
        let near = RegularRange {
            length: range.length.map(|reach| reach.min(0.5)),
        };
        assert_regular_over(&format!("degree {degree}"), &s, near, 0.5);
        for (u, v) in [(0.4, 0.6), (1.05, 0.5), (0.5, -0.05), (-0.05, 1.05)] {
            check_surface_derivatives(&s, u, v);
        }
    }
}

#[test]
fn derivatives_match_differences_inside_and_in_the_extension() {
    let s = wave();
    for (u, v) in [
        (0.2, 0.3),
        (0.7, 0.9),
        (1.3, 0.5),
        (1.6, -0.4),
        (-0.3, 0.6),
        (-1.7, 0.2),
        (0.4, 1.4),
        (1.3, -0.8),
        (-0.4, 2.7),
    ] {
        check_surface_derivatives(&s, u, v);
    }
    let r = quarter_cylinder();
    for (u, v) in [(1.2, 0.5), (-0.3, 0.5), (0.5, 1.6), (1.4, -0.7)] {
        check_surface_derivatives(&r, u, v);
    }
}

#[test]
fn the_derivatives_up_to_an_order_are_those_of_the_highest_order() {
    // Only the derivatives asked are summed: the same values as among all of them, in the range, across a side and at a
    // corner, rational or not.
    for s in [wave(), quarter_cylinder(), cap(), tube()] {
        for (u, v) in [(0.2, 0.3), (0.7, 0.9), (1.4, 0.5), (-0.3, 0.6), (0.4, 1.4), (1.3, 1.7)] {
            if !s.domain(region(u, u, v, v)).range.contains(Vec2::new(u, v)) {
                continue;
            }
            let all = s.derivatives(u, v, MAX_DERIVATIVE_ORDER);
            for order in 0..MAX_DERIVATIVE_ORDER {
                let some = s.derivatives(u, v, order);
                for i in 0..=order {
                    for j in 0..=order - i {
                        assert_eq!(
                            some.at(i, j),
                            all.at(i, j),
                            "∂u^{i} ∂v^{j} at ({u}, {v}), order {order}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn the_extension_is_c2_at_the_sides_and_at_a_corner() {
    let s = wave();
    let h = 1e-8;
    for (u, v, du, dv) in [
        (1.0, 0.4, h, 0.0),
        (0.0, 0.4, -h, 0.0),
        (0.6, 1.0, 0.0, h),
        (1.0, 1.0, h, h),
    ] {
        let (a, b) = (s.derivatives(u, v, 2), s.derivatives(u + du, v + dv, 2));
        for k in 0..=2 {
            for i in 0..=k {
                let (x, y) = (a.at(i, k - i), b.at(i, k - i));
                assert!(
                    (x - y).length() < 1e-5 * (1.0 + x.length()),
                    "({i}, {}) at ({u}, {v})",
                    k - i
                );
            }
        }
    }
}

#[test]
fn boxes_and_cones_hold_every_kind_of_piece() {
    let s = wave();
    for r in [
        region(0.0, 1.0, 0.0, 1.0),
        region(0.2, 0.45, 0.1, 0.3),
        region(-2.5, 0.3, 0.2, 0.8),
        region(0.4, 3.0, -1.5, 0.5),
        region(-1.5, -0.2, 1.1, 2.6),
        region(0.9, 2.2, 0.9, 2.5),
    ] {
        check_surface_bounds(&s, r);
    }
    check_surface_bounds(&quarter_cylinder(), region(0.0, 1.0, 0.0, 1.0));
    check_surface_bounds(&quarter_cylinder(), region(-0.5, 1.5, -0.5, 0.2));
    check_surface_bounds(&cap(), region(0.0, 1.0, 0.0, 0.3));
    check_surface_bounds(&tube(), region(-1.0, 6.5, 0.2, 1.4));
    let unbounded = s.bounding_box(region(0.0, f64::INFINITY, 0.0, 1.0));
    assert!(!unbounded.is_finite());
    let cone = s.normal_cone(region(0.5, f64::INFINITY, 0.2, 0.4));
    for u in [0.5, 2.0, 10.0, 100.0] {
        assert!(
            cone.is_all() || cone.contains(s.normal(u, 0.3)),
            "the normal at u = {u}"
        );
    }
}

#[test]
fn the_fourth_derivatives_are_the_differences_of_the_third() {
    // ∂uⁱ ∂v⁴⁻ⁱ S against the central differences of the third derivatives, by u and by v: in the range of the knots,
    // in the transition of the extension and on its ray, for a polynomial, a rational and a periodic surface.
    let step = 1e-4;
    let check = |s: &NurbsSurface, u: f64, v: f64| {
        let fourth = s
            .fourth_derivatives(u, v)
            .expect("every piece is a polynomial or a quotient of two");
        let third = |u: f64, v: f64| s.derivatives(u, v, 3);
        for (i, exact) in fourth.into_iter().enumerate() {
            let by_u = (i >= 1).then(|| third(u + step, v).at(i - 1, 4 - i) - third(u - step, v).at(i - 1, 4 - i));
            let by_v = (i <= 3).then(|| third(u, v + step).at(i, 3 - i) - third(u, v - step).at(i, 3 - i));
            for difference in [by_u, by_v].into_iter().flatten() {
                let quotient = difference * (0.5 / step);
                let off = (exact - quotient).length();
                assert!(
                    off < 1e-5 * (1.0 + quotient.length()),
                    "∂u^{i} ∂v^{} at ({u}, {v}): {exact:?} against {quotient:?}",
                    4 - i
                );
            }
        }
    };
    let wave = wave();
    for (u, v) in [
        (0.3, 0.4),
        (0.7, 0.6),
        (1.02, 0.3),
        (-0.03, 1.04),
        (4.0, 0.5),
        (0.2, -3.0),
        (2.5, 2.5),
    ] {
        check(&wave, u, v);
    }
    let cylinder = quarter_cylinder();
    for (u, v) in [(0.3, 0.4), (0.8, 0.1), (1.05, 0.5), (-2.0, 0.5), (0.4, 1.5)] {
        check(&cylinder, u, v);
    }
    let tube = tube();
    for (u, v) in [(1.3, 0.4), (4.6, 0.7), (2.2, 1.03), (3.4, -2.0)] {
        check(&tube, u, v);
    }
    // A period on the same piece holds, and so the same derivatives.
    let (here, there) = (tube.fourth_derivatives(1.3, 0.4), tube.fourth_derivatives(6.3, 0.4));
    for (a, b) in here.into_iter().flatten().zip(there.into_iter().flatten()) {
        assert!((a - b).length() < 1e-9 * (1.0 + a.length()), "{a:?} {b:?}");
    }
    assert!(wave.has_fourth_derivatives());
}

#[test]
fn the_bounds_over_a_region_do_not_depend_on_what_was_asked_before() {
    // What a surface keeps for a pair of knot intervals (its piece in Bernstein form, and the values of the bounds
    // where a region holds it whole) and for a side of its extension along an interval is what every other region
    // computes from it anew: a surface asked about one region answers the next as one never asked does, for regions
    // that hold a piece whole, cut it, end at its knot, or reach into the extension across a side or a corner, also of
    // a rational surface.
    let all = |s: &NurbsSurface, r: Box2| {
        (
            s.bounding_box(r),
            s.normal_cone(r),
            s.derivative_bounds(r),
            s.higher_derivative_bounds(r),
            s.extents_along(r, &[Vec3::new(0.3, -0.5, 0.8)]),
        )
    };
    let waves = [
        region(0.0, 1.0, 0.0, 1.0),
        region(0.25, 1.0, 0.0, 1.0),
        region(0.5, 1.0, 0.0, 1.0),
        region(0.5, 1.0, 0.25, 0.75),
        region(-0.5, 0.25, 0.25, 0.75),
        region(0.25, 0.75, 0.5, 1.4),
        region(0.8, 1.3, 0.8, 1.3),
    ];
    let cylinders = [
        region(0.0, 1.0, 0.0, 1.0),
        region(0.25, 0.75, 0.0, 1.0),
        region(-0.3, 0.5, 0.2, 0.6),
        region(0.5, 1.2, 0.5, 1.5),
    ];
    // The tube is periodic in u over [0, 5]: a region a period on holds the same pieces.
    let tubes = [
        region(0.0, 5.0, 0.0, 1.0),
        region(1.0, 3.0, 0.0, 1.0),
        region(0.5, 3.5, 0.0, 1.0),
        region(6.0, 8.0, 0.0, 1.0),
        region(1.0, 3.0, 0.2, 0.9),
    ];
    let unasked = |make: fn() -> NurbsSurface, regions: &[Box2]| {
        for &first in regions {
            for &second in regions {
                let asked = make();
                let _ = all(&asked, first);
                assert_eq!(all(&asked, second), all(&make(), second), "{second:?} after {first:?}");
            }
        }
    };
    unasked(wave, &waves);
    unasked(quarter_cylinder, &cylinders);
    unasked(tube, &tubes);
}

#[test]
fn the_box_of_a_span_area_is_the_box_of_its_patch_however_often_it_is_asked() {
    // The box of the general case: the hull of the patch over the area, grown by the linear resolution. For surfaces
    // whose knot intervals the spans divide, also with only one direction divided, whose boxes are kept.
    let divided = |u: usize, v: usize| {
        let w = wave();
        NurbsSurface::new(
            Arc::new(w.u_knots().with_parts_per_interval(u)),
            Arc::new(w.v_knots().with_parts_per_interval(v)),
            w.points().to_vec(),
            Vec::new(),
        )
        .expect("the wave with its intervals divided")
    };
    for (u, v) in [(2, 3), (1, 2), (3, 1), (1, 1)] {
        let s = divided(u, v);
        let (us, vs) = s.spans(s.knot_range());
        assert_eq!((us.len(), vs.len()), (2 * u + 1, v + 1));
        let areas: Vec<Box2> = us
            .windows(2)
            .flat_map(|u| vs.windows(2).map(move |v| region(u[0], u[1], v[0], v[1])))
            .collect();
        let general: Vec<_> = areas
            .iter()
            .map(|&area| Box3::from_points(s.exact_patch(area).expect("one piece").hull()).expanded(LINEAR_RESOLUTION))
            .collect();
        for _ in 0..2 {
            assert_eq!(s.span_boxes(s.knot_range()), general, "divided into {u} and {v}");
            assert_eq!(areas.iter().map(|&a| s.bounding_box(a)).collect::<Vec<_>>(), general);
        }
    }
}

#[test]
fn the_higher_bounds_over_a_region_come_from_those_of_each_piece_and_of_its_part_in_it() {
    // The general case, piece by piece: of one piece the smaller of the bounds of the whole piece and of its part in
    // the region (one and the same where the region holds the piece whole); over several pieces the largest of the
    // third, the fourth ∞. For pieces of the range, of the transitions and of a corner, also of a rational surface.
    let of = |s: &NurbsSurface, r: Box2| s.exact_patch(r).expect("one piece").higher_derivative_bounds(true);
    let check = |s: &NurbsSurface, u: &[(f64, f64, f64, f64)], v: &[(f64, f64, f64, f64)]| {
        // Per direction the pieces, each as its whole range and the part of it in the region of all of them.
        let mut several: Option<crate::HigherDerivativeBounds> = None;
        for &(u0, u1, a, b) in u {
            for &(v0, v1, c, d) in v {
                let part = region(a, b, c, d);
                let alone = of(s, region(u0, u1, v0, v1)).smaller(of(s, part));
                assert_eq!(s.higher_derivative_bounds(part), Some(alone), "{part:?}");
                several = Some(several.map_or(alone, |all| all.larger(alone)));
            }
        }
        let union = region(u[0].2, u[u.len() - 1].3, v[0].2, v[v.len() - 1].3);
        let all = s.higher_derivative_bounds(union).expect("bounds");
        let several = several.expect("a piece");
        assert_eq!(all.third, several.third, "{union:?}");
        assert!(all.fourth.iter().all(|b| !b.is_finite()), "{union:?}");
    };
    // The wave: knots 0, 0.5, 1 in u with transitions of 0.5, one interval in v with transitions of 1.
    check(
        &wave(),
        &[(-0.5, 0.0, -0.2, 0.0), (0.0, 0.5, 0.0, 0.5), (0.5, 1.0, 0.5, 0.9)],
        &[(0.0, 1.0, 0.0, 1.0), (1.0, 2.0, 1.0, 1.3)],
    );
    check(
        &wave(),
        &[(0.0, 0.5, 0.1, 0.5), (0.5, 1.0, 0.5, 1.0), (1.0, 1.5, 1.0, 1.5)],
        &[(-1.0, 0.0, -0.4, 0.0), (0.0, 1.0, 0.0, 0.7)],
    );
    check(
        &quarter_cylinder(),
        &[(0.0, 1.0, 0.3, 1.0), (1.0, 2.0, 1.0, 1.2)],
        &[(0.0, 1.0, 0.0, 1.0), (1.0, 2.0, 1.0, 1.5)],
    );
}

#[test]
fn the_fourth_order_remainder_crosses_exactly_the_joins_with_continuous_third_derivatives() {
    // Quintics with the same break and different knot multiplicity, once in each direction.
    for multiplicity in 1..=3 {
        for along_u in [true, false] {
            let knots = clamped(5, &vec![0.5; multiplicity]);
            let line = clamped(1, &[]);
            let (u, v, rows, columns) = if along_u {
                (knots, line, 6 + multiplicity, 2)
            } else {
                (line, knots, 2, 6 + multiplicity)
            };
            let points =
                (0..rows).flat_map(|i| (0..columns).map(move |j| Vec3::new(i as f64, j as f64, ((i + j) % 3) as f64)));
            let s = NurbsSurface::new(u, v, points.collect(), Vec::new()).expect("regular graph");
            let bounds = |a, b| {
                let r = if along_u {
                    region(a, b, 0.0, 1.0)
                } else {
                    region(0.0, 1.0, a, b)
                };
                s.higher_derivative_bounds(r).expect("bounded patch")
            };
            let both = bounds(0.0, 0.5).larger(bounds(0.5, 1.0));
            assert!(both.fourth.iter().all(|b| b.is_finite()));
            let across = bounds(0.0, 1.0);
            assert_eq!(across.third, both.third);
            if multiplicity < 3 {
                assert_eq!(across.fourth, both.fourth);
            } else {
                assert!(across.fourth.iter().all(|b| !b.is_finite()));
            }
        }
    }
}

#[test]
fn the_fourth_order_remainder_counts_a_periodic_join_only_in_the_interior() {
    let s = tube();
    let bounds = |a, b| {
        s.higher_derivative_bounds(region(a, b, 0.0, 1.0))
            .expect("bounded patch")
    };
    for shift in [-5.0, 0.0, 5.0] {
        let both = bounds(shift - 1.0, shift).larger(bounds(shift, shift + 1.0));
        assert!(both.fourth.iter().all(|b| b.is_finite()));
        let across = bounds(shift - 1.0, shift + 1.0);
        assert_eq!(across.third, both.third);
        assert!(across.fourth.iter().all(|b| !b.is_finite()));
    }
}

#[test]
fn the_normals_along_a_line_of_the_parameter_plane_lie_in_a_narrow_cone() {
    // A line has no width in one direction: the cone over it holds the normals along it, and is not much wider than
    // they are spread. Lines along a knot, at the ends of the range and in the middle of an interval, of a bicubic
    // patch and of a rational one.
    let lines = [
        region(0.5, 0.5, 0.1, 0.3),
        region(0.0, 0.0, 0.0, 1.0),
        region(0.3, 0.3, 0.2, 0.25),
        region(1.0, 1.0, 0.1, 0.9),
        region(0.2, 0.7, 0.0, 0.0),
        region(0.2, 0.9, 1.0, 1.0),
        region(0.4, 0.45, 0.6, 0.6),
    ];
    for s in [wave(), quarter_cylinder()] {
        for line in lines {
            check_surface_bounds(&s, line);
            // The cone holds the sampled normals, and is no wider than twice the spread of them: a bound of the
            // normals along the line, not of the neighbourhood of the surface the box of the part is cut from.
            let cone = s.normal_cone(line);
            let spread = (0..=32)
                .map(|k| {
                    let t = k as f64 / 32.0;
                    let at = |a: f64, b: f64| a + t * (b - a);
                    cone.axis()
                        .angle(s.normal(at(line.min.x, line.max.x), at(line.min.y, line.max.y)))
                })
                .fold(0.0, f64::max);
            assert!(
                !cone.is_all() && cone.half_angle() <= 2.0 * spread + 1e-3,
                "over {line:?}: {} against the spread {spread}",
                cone.half_angle()
            );
        }
    }
}

#[test]
fn a_plane_as_nurbs_has_a_cone_of_the_angular_resolution() {
    let (u, v) = (clamped(3, &[0.4]), clamped(2, &[]));
    let mut points = Vec::new();
    for i in 0..5 {
        for j in 0..3 {
            points.push(Vec3::new(i as f64 + 0.1 * (j * j) as f64, j as f64, 1.0));
        }
    }
    let flat = NurbsSurface::new(u, v, points, Vec::new()).expect("a regular plane");
    let c = flat.normal_cone(region(0.0, 1.0, 0.0, 1.0));
    assert!(c.half_angle() < 1e-9, "{c:?}");
    assert!((c.axis() - Vec3::Z).length() < 1e-12);
}

#[test]
fn a_side_of_a_patch_that_is_one_point_is_a_pole_of_the_surface() {
    let s = Surface::Nurbs(Arc::new(cap()));
    assert_eq!(
        s.pole_axis(Vec2::new(0.5, 0.0), LINEAR_RESOLUTION),
        Some(ParameterAxis::U)
    );
    assert_eq!(
        s.pole_axis(Vec2::new(0.1, 0.0), LINEAR_RESOLUTION),
        Some(ParameterAxis::U)
    );
    assert_eq!(s.pole_axis(Vec2::new(0.5, 0.5), LINEAR_RESOLUTION), None);
    assert_eq!(
        s.pole_axis(Vec2::new(0.5, 1.0), LINEAR_RESOLUTION),
        None,
        "the other end is a line"
    );
    assert_eq!(
        s.pole_at(Vec2::new(0.1, 0.0), LINEAR_RESOLUTION),
        Some((0, ParameterAxis::U)),
        "the pole is the only one the patch names"
    );
}

#[test]
fn the_poles_of_a_sphere_are_told_apart_and_each_is_one_at_every_longitude() {
    let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
    let s = Surface::Sphere(crate::Sphere::new(frame, 2.0));
    let south = s.pole_at(Vec2::new(0.3, -FRAC_PI_2), LINEAR_RESOLUTION);
    let north = s.pole_at(Vec2::new(0.3, FRAC_PI_2), LINEAR_RESOLUTION);
    assert_eq!(
        (south, north),
        (Some((0, ParameterAxis::U)), Some((1, ParameterAxis::U)))
    );
    // Another longitude, a period on, is the same pole.
    assert_eq!(s.pole_at(Vec2::new(0.3 + 7.0, FRAC_PI_2), LINEAR_RESOLUTION), north);
    assert_eq!(s.pole_at(Vec2::new(0.3, 1.0), LINEAR_RESOLUTION), None);
    for uv in [Vec2::new(0.3, FRAC_PI_2), Vec2::new(2.0, 0.5)] {
        assert_eq!(
            s.pole_axis(uv, LINEAR_RESOLUTION),
            s.pole_at(uv, LINEAR_RESOLUTION).map(|(_, axis)| axis)
        );
    }
}

#[test]
fn a_range_is_cut_at_a_pole_and_nowhere_else() {
    let s = Surface::Nurbs(Arc::new(cap()));
    let b = Box2::new(Vec2::new(-1.0, -1e-12), Vec2::new(2.0, 2.0));
    let held = s.held_at_ends(b);
    assert_eq!(
        held.min,
        Vec2::new(-1.0, 0.0),
        "the pole at v = 0 ends it, the side at u = 0 not"
    );
    assert_eq!(held.max, b.max);
    let plane = Surface::Plane(Plane::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
    ));
    assert_eq!(plane.held_at_ends(b), b);
}

#[test]
fn a_foot_is_accurate_along_the_slow_direction_of_a_badly_scaled_patch() {
    // The quarter cylinder of radius 2, stretched along its axis: 2,000 mm per unit of v and about 3 mm per unit of u.
    let (u, v) = (clamped(2, &[]), clamped(1, &[]));
    let arc = [
        Vec3::new(2.0, 0.0, 0.0),
        Vec3::new(2.0, 2.0, 0.0),
        Vec3::new(0.0, 2.0, 0.0),
    ];
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for (i, p) in arc.iter().enumerate() {
        for z in [0.0, 2000.0] {
            points.push(*p + Vec3::new(0.0, 0.0, z));
            weights.push(if i == 1 { FRAC_1_SQRT_2 } else { 1.0 });
        }
    }
    let s = Surface::Nurbs(Arc::new(
        NurbsSurface::new(u, v, points, weights).expect("a regular cylinder"),
    ));
    let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    let accuracy = 1e-3;
    let target = s.eval(0.5, 0.5);
    let foot = s
        .foot(target, Vec2::new(0.3, 0.5), region, accuracy)
        .expect("a regular foot");
    assert!(
        s.eval(foot.x, foot.y).dist(target) <= accuracy,
        "the foot stopped at {foot:?}, {} away along the arc",
        s.eval(foot.x, foot.y).dist(target)
    );
}

#[test]
fn a_search_is_bound_at_a_pole_beyond_its_window_and_at_no_other_side() {
    // A cap refined in v, so that the window is short of its pole at v = 0.
    let interior = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9];
    let mut points = Vec::new();
    for i in 0..4 {
        points.push(Vec3::new(0.0, 0.0, 2.0));
        for j in 1..interior.len() + 4 {
            let (r, (sin, cos)) = (j as f64, sin_cos(i as f64 * 0.4 - 0.6));
            points.push(Vec3::new(r * cos, r * sin, 2.0 - 0.5 * r));
        }
    }
    let s = NurbsSurface::new(clamped(3, &[]), clamped(3, &interior), points, Vec::new()).expect("a cap with a pole");
    let s = Surface::Nurbs(Arc::new(s));
    let start = Vec2::new(0.5, 0.5);
    assert!(
        s.search_window(start).min.y > 0.0,
        "the pole at v = 0 lies beyond the window"
    );
    assert_eq!(
        s.domain_around(s.search_window(start)).bounds().min.y,
        f64::NEG_INFINITY
    );
    let bounds = s.search_bounds(start);
    assert_eq!(bounds.min.y, 0.0, "the pole binds wherever it lies");
    assert_eq!(bounds.min.x, f64::NEG_INFINITY, "the side at u = 0 is continued");
    assert_eq!(bounds.max, Vec2::new(f64::INFINITY, f64::INFINITY));
    assert_eq!(
        s.eval(0.5, bounds.min.y),
        Vec3::new(0.0, 0.0, 2.0),
        "the surface ends at its pole"
    );
}

#[test]
fn a_parameter_a_rounding_beyond_a_pole_is_the_pole() {
    let s = cap();
    assert_eq!(s.eval(0.5, -1e-13), s.eval(0.5, 0.0));
}

#[test]
fn a_pole_has_the_limit_normal_and_ends_the_domain() {
    let s = cap();
    let poles: Vec<Singularity> = s
        .singularities(s.knot_range())
        .into_iter()
        .filter(|l| l.kind == SingularityKind::Pole)
        .collect();
    assert_eq!(
        poles,
        vec![Singularity::new(ParameterAxis::U, 0.0, SingularityKind::Pole)]
    );
    let at_pole = s.normal(0.5, 0.0);
    let near = s.normal(0.5, 1e-6);
    assert!(at_pole.angle(near) < 1e-4, "{at_pole:?} against {near:?}");
    let d = s.domain(region(-1.0, 2.0, -1.0, 2.0));
    assert_eq!(d.limit(SurfaceSide::VMin), Some(DomainLimit::Pole));
    assert_eq!(d.range.min.y, 0.0);
    assert!(
        s.parameter_line(ParameterAxis::U, 0.0).is_none(),
        "the line along the pole is a point"
    );
    check_surface_derivatives(&s, 0.4, 0.3);
}

#[test]
fn a_periodic_direction_repeats_and_is_not_continued() {
    let s = tube();
    assert_eq!(s.periods(), (Some(5.0), None));
    for (u, v) in [(0.3, 0.2), (4.9, 0.7)] {
        assert!((s.eval(u, v) - s.eval(u + 5.0, v)).length() < 1e-12);
        check_surface_derivatives(&s, u, v);
    }
    let d = s.domain(region(-10.0, 10.0, -0.5, 1.5));
    assert_eq!((d.range.min.x, d.range.max.x), (-10.0, 10.0));
    assert_eq!(d.limits[0], None);
}

#[test]
fn a_surface_braking_hard_at_its_side_folds_in_its_extension() {
    // In u the profile x = 0, 1, 2, 2.1 of a cubic with one span: D = 0.3, E = −5.4 along x at u = 1; along v a line.
    // The derivative across the side D + φ′ · E reverses at φ′ = 1/18, s = 1 − √(1 − 1/9).
    let (u, v) = (clamped(3, &[]), clamped(1, &[]));
    let mut points = Vec::new();
    for x in [0.0, 1.0, 2.0, 2.1] {
        for y in [0.0, 1.0] {
            points.push(Vec3::new(x, y, 0.0));
        }
    }
    let s = NurbsSurface::new(u, v, points, Vec::new()).expect("regular in its range");
    let d = s.domain(region(-5.0, 5.0, -5.0, 5.0));
    let fold = 1.0 - sqrt(1.0 - 1.0 / 9.0);
    assert_eq!(d.limit(SurfaceSide::UMax), Some(DomainLimit::Folds));
    let end = d.range.max.x - 1.0;
    assert!(
        end <= fold && end > fold - 2e-3,
        "the side ends before the fold, close to it: {end} against {fold}"
    );
    assert_eq!(d.limit(SurfaceSide::UMin), None, "the other side runs straight on");
    assert!(
        d.range.max.y == 5.0 && d.range.min.y == -5.0,
        "a ruled direction never folds"
    );
}

#[test]
fn each_knot_row_agrees_with_its_individual_patches() {
    for s in [wave(), quarter_cylinder(), tube()] {
        for (_, a, b) in s.u_knots().intervals() {
            let pieces = s.patch_row(a).collect::<Vec<_>>();
            assert_eq!(pieces.len(), s.v_knots().intervals().count());
            for (p, (_, c, d)) in pieces.iter().zip(s.v_knots().intervals()) {
                let r = region(a, b, c, d);
                assert_eq!(p.region(), r);
                let q = s.exact_patch(r).unwrap();
                for u in [a, (a + b) / 2.0, b] {
                    for v in [c, (c + d) / 2.0, d] {
                        let at = p.derivatives_at(u, v).0;
                        assert!(at.dist(q.derivatives_at(u, v).0) < 1e-12);
                    }
                }
            }
        }
        let (a, b) = s.u_knots().range();
        let last = s.patch_row(b).next().unwrap().region();
        if s.u_knots().is_periodic() {
            assert_eq!(last.min.x, a);
        } else {
            assert_eq!(last.max.x, b);
        }
    }
}

#[test]
fn parameter_lines_are_curves_of_the_surface() {
    let s = wave();
    let (u, v) = (ParameterAxis::U, ParameterAxis::V);
    for (axis, at) in [(u, 0.3), (v, 0.6), (u, 1.4), (v, -0.5)] {
        let line = s.parameter_line(axis, at).expect("not a pole");
        if (0.0..=1.0).contains(&at) {
            assert!(matches!(line, Curve::Nurbs(_)), "a NURBS curve inside the range");
        } else {
            assert!(
                matches!(line, Curve::Surface(_)),
                "a curve on the surface in the extension"
            );
        }
        for t in [-0.5, 0.0, 0.37, 1.0, 1.8] {
            let p = match axis {
                ParameterAxis::U => s.eval(t, at),
                ParameterAxis::V => s.eval(at, t),
            };
            assert!(
                (line.eval(t) - p).length() < 1e-12,
                "line {axis:?} at {at}, parameter {t}"
            );
        }
    }
}

#[test]
fn spans_are_the_knot_intervals_and_the_pieces_of_the_extension() {
    let s = wave();
    let (us, vs) = s.spans(region(-2.0, 0.7, 0.0, 1.0));
    assert_eq!(us, vec![-2.0, -0.5, 0.0, 0.5, 0.7]);
    assert_eq!(vs, vec![0.0, 1.0]);
    assert_eq!(s.span_widths(0.2, 0.5), Vec2::new(0.5, 1.0));
    assert_eq!(s.span_widths(-3.0, 1.5), Vec2::new(f64::INFINITY, 1.0));
}

#[test]
fn a_moved_surface_is_the_image() {
    for t in [motion(), reflection()] {
        check_surface_transform(&wave(), &t, 0.3, 0.7);
        check_surface_transform(&quarter_cylinder(), &t, 0.6, 0.2);
        check_surface_transform(&wave(), &t, -0.6, 1.4);
    }
    let moved = Surface::Nurbs(Arc::new(wave())).transformed(&motion());
    assert!(matches!(moved, Surface::Nurbs(_)));
}

#[test]
fn the_constructor_names_what_is_wrong() {
    let (u, v) = (clamped(1, &[]), clamped(1, &[]));
    let square = vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::new(1.0, 1.0, 0.0)];
    assert_eq!(
        NurbsSurface::new(Arc::clone(&u), Arc::clone(&v), square[..3].to_vec(), Vec::new()),
        Err(NurbsError::PointCount(4, 3))
    );
    assert_eq!(
        NurbsSurface::new(Arc::clone(&u), Arc::clone(&v), square.clone(), vec![1.0]),
        Err(NurbsError::WeightCount(4, 1))
    );
    assert_eq!(
        NurbsSurface::new(Arc::clone(&u), Arc::clone(&v), square, vec![1.0, 1.0, 0.0, 1.0]),
        Err(NurbsError::Weight(2))
    );
    // A bilinear patch twisted through itself: its normal turns over and vanishes inside.
    let twisted = vec![Vec3::ZERO, Vec3::Y, Vec3::new(1.0, 1.0, 0.0), Vec3::X];
    assert!(matches!(
        NurbsSurface::new(u, v, twisted, Vec::new()),
        Err(NurbsError::Singular(_))
    ));
}

#[test]
fn the_quarter_cylinder_has_its_normal_cone() {
    let s = quarter_cylinder();
    let c = s.normal_cone(region(0.0, 1.0, 0.0, 1.0));
    assert!(
        c.half_angle() >= FRAC_PI_2 / 2.0 - 1e-9 && c.half_angle() < FRAC_PI_2,
        "{c:?}"
    );
    assert!(CurveEval::eval(&s.parameter_line(ParameterAxis::V, 0.5).expect("a line"), 0.5).z - 1.5 < 1e-12);
}

#[test]
fn a_range_a_rounding_beside_a_knot_has_no_sliver_piece() {
    // The tube with its knots moved by a rounding, as a file writes them: a range from 0 meets the period before the
    // knots in a sliver of 2.7e-17. Its box and cone are those of the range without the sliver, as on the knot.
    let shift = 2.7e-17;
    let knots = (0..6).map(|k| k as f64 + shift).collect();
    let u = Arc::new(KnotVector::new(3, knots, true).expect("periodic"));
    let original = tube();
    let moved = NurbsSurface::new(
        u,
        Arc::clone(original.v_knots()),
        original.points().to_vec(),
        Vec::new(),
    )
    .expect("a regular tube");
    let cone = moved.normal_cone(region(0.0, 0.05, 0.2, 0.3));
    let on_the_knot = moved.normal_cone(region(shift, 0.05, 0.2, 0.3));
    assert!(cone.half_angle() < FRAC_PI_2, "{cone:?}");
    assert!(
        (cone.half_angle() - on_the_knot.half_angle()).abs() < 1e-9,
        "{cone:?} against {on_the_knot:?}"
    );
    // A range as short as the sliver itself still has its piece.
    let b = moved.bounding_box(region(0.0, shift, 0.2, 0.3));
    assert!(b.contains(moved.eval(0.0, 0.25)), "{b:?}");
}

#[test]
fn verified_data_preserve_the_polynomials_and_limit_every_search() {
    let patch = wave();
    let data = region(0.125, 0.875, 0.25, 0.75);
    let limited = patch.clone().limited_to_data(data);
    assert_ne!(patch, limited);
    assert_eq!(limited.points(), patch.points());
    assert_eq!(limited.knot_range(), patch.knot_range());
    assert_eq!(
        limited.domain(Box2::unbounded()).limits,
        [Some(DomainLimit::EndOfData); 4]
    );
    let u = Arc::new(limited.u_knots().with_knot(0.3).unwrap());
    let refined = limited.refined(u, limited.v_knots().clone()).unwrap();
    let moved = limited.similar(&Transform::from_translation(Vec3::Y)).unwrap();
    for surface in [
        Surface::Nurbs(Arc::new(limited.clone())),
        Surface::Nurbs(Arc::new(refined)),
        moved,
    ] {
        assert_eq!(surface.defined_region(), Some(data));
        assert_eq!(surface.domain(Box2::unbounded()).range, data);
        let seed = Box2::from_point(data.center());
        assert_eq!(surface.bounds_within(seed), data);
        assert!(surface.domain(region(1.0, 2.0, 0.0, 1.0)).range.is_empty());
    }
    let cut = limited.restricted(ParameterAxis::V, 0.5, 1.0).unwrap();
    assert_eq!(cut.domain(Box2::unbounded()).range, region(0.125, 0.875, 0.5, 0.75));
    assert_eq!(
        limited.restricted(ParameterAxis::U, 0.0, 0.125).unwrap_err(),
        NurbsError::EmptyRange
    );
}

/// The sector (u, u v) over [0, 1]², one point at u = 0.
fn sector() -> NurbsSurface {
    let line = || Arc::new(KnotVector::clamped_uniform(1, 1).unwrap());
    let points = vec![Vec3::ZERO, Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y];
    NurbsSurface::new(line(), line(), points, Vec::new()).unwrap()
}

#[test]
fn a_pole_stays_the_end_of_the_surface_among_the_limits_of_its_data() {
    let limited = sector().limited_to_data(region(0.0, 0.75, 0.0, 1.0));
    let domain = limited.domain(Box2::unbounded());
    assert_eq!(domain.range, region(0.0, 0.75, 0.0, 1.0));
    let data = Some(DomainLimit::EndOfData);
    assert_eq!(domain.limits, [Some(DomainLimit::Pole), data, data, data]);
}

#[test]
#[should_panic(expected = "data of a Surface with a pole reach it")]
fn data_do_not_end_before_a_pole() {
    sector().limited_to_data(region(0.25, 0.75, 0.0, 1.0));
}

#[test]
fn limiting_a_periodic_fit_keeps_the_entire_turn() {
    let whole = tube();
    let part = whole.clone().limited_to_data(region(0.0, 5.0, 0.25, 0.75));
    let domain = part.domain(region(-10.0, 10.0, -0.5, 1.5));
    assert_eq!(domain.range, region(-10.0, 10.0, 0.25, 0.75));
    assert_eq!(
        domain.limits,
        [None, None, Some(DomainLimit::EndOfData), Some(DomainLimit::EndOfData)]
    );
    assert_eq!(part.eval(5.5, 0.5), whole.eval(5.5, 0.5));
    let across = part.restricted(ParameterAxis::U, 4.0, 6.0).unwrap();
    assert_eq!(across.domain(Box2::unbounded()).range, region(4.0, 6.0, 0.25, 0.75));
}

#[test]
#[should_panic(expected = "cover the whole period")]
fn a_cut_period_cannot_be_a_data_limit() {
    tube().limited_to_data(region(0.0, 4.0, 0.25, 0.75));
}

#[test]
fn the_knot_range_is_the_range_of_the_knots_one_period_where_periodic() {
    assert_eq!(wave().knot_range(), region(0.0, 1.0, 0.0, 1.0));
    // Periodic in u: one period of the knots. The extension in v reaches beyond the knots, the knot range does not.
    let tube = tube();
    assert_eq!(tube.knot_range(), region(0.0, 5.0, 0.0, 1.0));
    let d = tube.domain(region(-10.0, 10.0, -0.5, 1.5));
    assert!(d.range.max.y > tube.knot_range().max.y, "{d:?}");
}

/// The quality of the bounds of a NURBS surface against its sampled partial derivatives: the hull of the differences
/// of the control points of a patch overestimates the derivative by the bulge of their net, and a rational patch pays
/// the variation of its weights (see [`crate::bernstein`]). Measured at most 2.1 on the coarse patches of the tests;
/// three leaves a margin.
const PATCH_QUALITY: Vec2 = Vec2::new(3.0, 3.0);

/// The quality of the bounds over the extension of a rational surface across a side: the piece along the side is
/// rational over the cube of the weights of the surface, which vary here between 1 and (1/√2)³ ≈ 0.35, and the bound
/// pays that in its smallest weight and in the change of the weights (measured: 4.4 times the sampled |S_u| of the
/// quarter cylinder beyond v = 0).
const RATIONAL_EXTENSION_QUALITY: Vec2 = Vec2::new(5.0, 5.0);

#[test]
fn the_derivative_bounds_hold_every_kind_of_piece() {
    let s = wave();
    for r in [
        region(0.0, 1.0, 0.0, 1.0),
        region(0.2, 0.45, 0.1, 0.3),
        region(-2.5, 0.3, 0.2, 0.8),
        region(0.4, 3.0, -1.5, 0.5),
        region(0.9, 2.2, 0.9, 2.5),
    ] {
        check_surface_derivative_bounds(&s, r, PATCH_QUALITY);
    }
    check_surface_derivative_bounds(&quarter_cylinder(), region(0.0, 1.0, 0.0, 1.0), PATCH_QUALITY);
    check_surface_derivative_bounds(
        &quarter_cylinder(),
        region(-0.5, 1.5, -0.5, 0.2),
        RATIONAL_EXTENSION_QUALITY,
    );
    check_surface_derivative_bounds(&cap(), region(0.0, 1.0, 0.0, 0.3), PATCH_QUALITY);
    check_surface_derivative_bounds(&tube(), region(-1.0, 6.5, 0.2, 1.4), PATCH_QUALITY);
    // A ray to infinity in u: S_u is constant along it and bounded by a piece of it, S_v grows without bound.
    let ray = s
        .derivative_bounds(region(0.5, f64::INFINITY, 0.2, 0.4))
        .expect("bounds");
    assert!(ray.x.is_finite() && ray.y == f64::INFINITY, "{ray:?}");
    assert!(ray.x >= s.derivatives(100.0, 0.3, 1).at(1, 0).length());
}

#[test]
fn derivative_bounds_hold_on_points_lines_and_unresolved_parts_at_knots() {
    let delta = pm_numerics::parameter_resolution_at(1.0) / 2.0;
    for (s, knot) in [(wave(), 0.5), (quarter_cylinder(), 0.0), (tube(), 5.0)] {
        for piece in [
            region(knot, knot, 0.5, 0.5),
            region(knot - delta, knot + delta, 0.25, 0.75),
            region(knot, knot + 0.25, 0.5, 0.5 + delta),
        ] {
            let upper = s.derivative_bounds(piece).expect("a bounded region");
            assert!(upper.is_finite(), "{piece:?} yielded {upper:?}");
            for u in pm_numerics::part_bounds(piece.min.x, piece.max.x, 8) {
                for v in pm_numerics::part_bounds(piece.min.y, piece.max.y, 8) {
                    let jet = s.derivatives(u, v, 1);
                    assert!(jet.at(1, 0).length() <= upper.x + 1e-10, "{piece:?} at {u},{v}");
                    assert!(jet.at(0, 1).length() <= upper.y + 1e-10, "{piece:?} at {u},{v}");
                }
            }
        }
    }
}

#[test]
fn the_derivative_bounds_of_unit_weights_are_those_of_the_polynomial_surface() {
    // The rational form with all weights 1 is the special case of no weight changing: the same patches, the same bounds
    // within the accuracy of a measurement.
    let s = wave();
    let unit = NurbsSurface::new(
        Arc::clone(s.u_knots()),
        Arc::clone(s.v_knots()),
        s.points().to_vec(),
        vec![1.0; s.points().len()],
    )
    .expect("a regular wave");
    for r in [region(0.0, 1.0, 0.0, 1.0), region(0.3, 0.7, 0.2, 0.25)] {
        let (rational, polynomial) = (unit.derivative_bounds(r), s.derivative_bounds(r));
        let same = match (rational, polynomial) {
            (Some(a), Some(b)) => crate::test_support::same_vector2(a, b),
            (a, b) => a.is_none() && b.is_none(),
        };
        assert!(same, "over {r:?}: {rational:?} against {polynomial:?}");
    }
}

#[test]
fn a_row_of_points_at_the_axis_with_zeros_of_either_sign_is_a_pole() {
    // A patch about z through a profile from the axis, its rows r · (cos θ, sin θ) over angles to 2.4: at r = 0 the
    // coordinates are 0 and −0 where the cosine or the sine is negative, one point all the same.
    let profile = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.5), (3.0, 1.5)];
    let points: Vec<Vec3> = profile
        .iter()
        .flat_map(|&(r, z)| {
            (0..4).map(move |j| {
                let (s, c) = sin_cos(0.8 * j as f64);
                Vec3::new(r * c, r * s, z)
            })
        })
        .collect();
    assert!(
        points[..4].iter().any(|p| p.x.is_sign_negative()),
        "a −0 in the row of the pole"
    );
    let s = NurbsSurface::new(clamped(3, &[]), clamped(3, &[]), points, Vec::new()).expect("a patch with a pole");
    assert_eq!(
        s.poles(),
        vec![Singularity::new(ParameterAxis::V, 0.0, SingularityKind::Pole)]
    );
}

/// A planar patch whose rays across the side UMax converge: S(u, v) = (u, v · (1 − `a` · u), 0) over [0, 1]², bicubic
/// with equally spaced control points, so that it is exactly that map. The numerator of its normal is 1 − a · u in
/// every coefficient, which vanishes at u = 1/a: its extension is regular up to 1/a − 1 beyond the knots.
fn fan(a: f64) -> NurbsSurface {
    let mut points = Vec::new();
    for i in 0..4 {
        for j in 0..4 {
            let (x, y) = (i as f64 / 3.0, j as f64 / 3.0);
            points.push(Vec3::new(x, y * (1.0 - a * x), 0.0));
        }
    }
    NurbsSurface::new(clamped(3, &[]), clamped(3, &[]), points, Vec::new()).expect("a regular fan")
}

/// A planar patch whose rays run parallel: a bicubic grid of 5 × 4 control points at distances of 0.75 and 0.5.
fn rectangle() -> NurbsSurface {
    let points = (0..5)
        .flat_map(|i| (0..4).map(move |j| Vec3::new(0.75 * i as f64, 0.5 * j as f64, 0.0)))
        .collect();
    NurbsSurface::new(clamped(3, &[0.5]), clamped(3, &[]), points, Vec::new()).expect("a regular rectangle")
}

/// A biquintic patch of 7 × 6 control points on a smooth bump with a tilt, two spans in u.
fn biquintic() -> NurbsSurface {
    let points = (0..7)
        .flat_map(|i| {
            (0..6).map(move |j| {
                let (x, y) = (i as f64 / 6.0, j as f64 / 5.0);
                Vec3::new(
                    2.0 * x + 0.1 * y,
                    1.5 * y - 0.1 * x,
                    0.4 * x * (1.0 - x) + 0.3 * y * y - 0.2 * x * y,
                )
            })
        })
        .collect();
    NurbsSurface::new(clamped(5, &[0.5]), clamped(5, &[]), points, Vec::new()).expect("a regular biquintic")
}

/// A bicubic patch of 4 × 4 control points of a side of a body made from a cage: x and z follow a curve along u and y
/// shrinks along it, by 2.5 % at the row of the largest y and not at all at y = 0, so that its rays across UMax
/// converge slowly, with a fold far beyond the patch. The points are as the kernel produced them, with the rounding
/// of the construction of the cage, which leaves them off a plane and off a cylinder by a part in 10¹⁶.
fn side_of_a_cage_body() -> NurbsSurface {
    let points = [
        (-5.513333333333334, 1.545, -3.1111111111111107),
        (-5.513333333333334, 1.03, -3.1111111111111107),
        (-5.513333333333334, 0.515, -3.1111111111111107),
        (-5.513333333333334, 5.551115123125783e-17, -3.1111111111111107),
        (-5.09, 1.5225000000000004, -3.3055555555555554),
        (-5.09, 1.0150000000000003, -3.3055555555555554),
        (-5.09, 0.5075000000000002, -3.3055555555555554),
        (-5.09, 5.551115123125783e-17, -3.3055555555555554),
        (-4.545, 1.51125, -3.4027777777777777),
        (-4.545, 1.0075, -3.4027777777777777),
        (-4.545, 0.50375, -3.4027777777777777),
        (-4.545, 5.551115123125783e-17, -3.4027777777777777),
        (-3.939166666666667, 1.5056250000000002, -3.4513888888888884),
        (-3.9391666666666674, 1.0037500000000001, -3.451388888888889),
        (-3.939166666666667, 0.5018750000000001, -3.451388888888889),
        (-3.939166666666667, 5.551115123125783e-17, -3.451388888888889),
    ]
    .iter()
    .map(|&(x, y, z)| Vec3::new(x, y, z))
    .collect();
    NurbsSurface::new(clamped(3, &[]), clamped(3, &[]), points, Vec::new()).expect("a regular side")
}

/// A cell of the SubD pebble that no operation reaches across its smooth Edge by the order of the proof: a bicubic
/// patch whose control net is x = X(u) · (1 − v) with X from −2.36 to −2.1875, and y and z independent of v, so that
/// every ruling along v ends in the plane x = 0 at v = 1. Its normal, X(u) · (0, −z′(u), y′(u)) up to a factor,
/// vanishes where X does, 17 widths beyond u = 1, and nowhere near the patch.
fn cell_of_the_pebble() -> NurbsSurface {
    let rows = [
        (-2.36, -5.31, -1.166_666_666_666_667),
        (-2.3, -5.175, -1.555_555_555_555_556),
        (-2.24, -5.04, -1.944_444_444_444_444_6),
        (-2.1875, -4.859_375, -2.284_722_222_222_222_3),
    ];
    let points = rows
        .iter()
        .flat_map(|&(x, y, z)| (0..4).map(move |j| Vec3::new(x * (1.0 - j as f64 / 3.0), y, z)))
        .collect();
    NurbsSurface::new(clamped(3, &[]), clamped(3, &[]), points, Vec::new()).expect("a regular cell")
}

/// A bilinear patch over [0, 1]² whose Jacobian is 1 − (u + v) / c: S = (u − uv / c, v − uv / c, 0). Its rays are
/// straight and its extension is the polynomial itself, which folds along the line u + v = c, a line that crosses
/// the corner of every box that reaches farther than c / 2 − 1 widths, though each side alone reaches c − 2.
fn corner_fold(c: f64) -> NurbsSurface {
    let points = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(1.0 - 1.0 / c, 1.0 - 1.0 / c, 0.0),
    ];
    NurbsSurface::new(clamped(1, &[]), clamped(1, &[]), points, Vec::new()).expect("regular in its range")
}

/// The surface with its two directions swapped: u of the copy is v of `s`.
fn transposed(s: &NurbsSurface) -> NurbsSurface {
    let (nu, nv) = (s.u_knots().count(), s.v_knots().count());
    let swap = |values: &[f64]| -> Vec<f64> {
        if values.is_empty() {
            return Vec::new();
        }
        (0..nv).flat_map(|j| (0..nu).map(move |i| values[i * nv + j])).collect()
    };
    let points = (0..nv)
        .flat_map(|j| (0..nu).map(move |i| s.points()[i * nv + j]))
        .collect();
    NurbsSurface::new(
        Arc::clone(s.v_knots()),
        Arc::clone(s.u_knots()),
        points,
        swap(s.weights()),
    )
    .expect("the transposed surface is regular")
}

/// The normal numerator S_u × S_v at (u, v), by the surface itself.
fn numerator(s: &NurbsSurface, u: f64, v: f64) -> Vec3 {
    let d = s.derivatives(u, v, 1);
    d.at(1, 0).cross(d.at(0, 1))
}

/// Asserts that the extension of `s` is regular over the box of `range`: the numerator of the normal points to the
/// side of the normal in the middle of the range of the knots at every place of a grid of the box, the box taken a
/// millionth inside the end of a side that ends (there the numerator vanishes, in a fold). A side that reaches to
/// infinity is sampled out to `far` widths.
fn assert_regular_over(what: &str, s: &NurbsSurface, range: RegularRange, far: f64) {
    let m = s.normal(0.5, 0.5);
    let [lo_u, hi_u] = [0, 1].map(|k| {
        let (lo, hi) = (s.u_knots().range().0, s.u_knots().range().1);
        let reach = |side: usize| {
            if range.length[side].is_finite() {
                range.length[side] * (1.0 - 1e-6)
            } else {
                far
            }
        };
        if k == 0 { lo - reach(0) } else { hi + reach(1) }
    });
    let [lo_v, hi_v] = [0, 1].map(|k| {
        let (lo, hi) = (s.v_knots().range().0, s.v_knots().range().1);
        let reach = |side: usize| {
            if range.length[side].is_finite() {
                range.length[side] * (1.0 - 1e-6)
            } else {
                far
            }
        };
        if k == 0 { lo - reach(2) } else { hi + reach(3) }
    });
    let steps = 24;
    for i in 0..=steps {
        for j in 0..=steps {
            let (u, v) = (
                lo_u + (hi_u - lo_u) * i as f64 / steps as f64,
                lo_v + (hi_v - lo_v) * j as f64 / steps as f64,
            );
            let n = numerator(s, u, v);
            assert!(
                n.dot(m) > 0.0,
                "{what}: the normal numerator {n:?} at ({u}, {v}) of the box {range:?} points away from {m:?}"
            );
        }
    }
}

#[test]
fn a_corner_that_folds_limits_every_side_to_the_widest_box_that_is_regular() {
    // J = 1 − (u + v) / 20 vanishes on u + v = 20: the box that reaches r on every side holds the corner (1 + r, 1 + r)
    // with J = 1 − (2 + 2r) / 20 ≥ 0 up to r = 9, though each of the sides UMax and VMax alone reaches 18 and the
    // other two never fold. All four reach 9 widths, to the precision of the proof, a thousandth.
    let s = corner_fold(20.0);
    for t in motions().into_iter().chain([Transform::from_translation(Vec3::ZERO)]) {
        let range = moved_copy(&s, &t).regular_range();
        for (side, &reach) in range.length.iter().enumerate() {
            assert!(
                (9.0 * (1.0 - 2e-3)..=9.0 * (1.0 + 1e-9)).contains(&reach),
                "side {side}: {:?} against the reach 9 of the widest regular box",
                range.length
            );
        }
    }
    let range = s.regular_range();
    assert_regular_over("the widest box", &s, range, 0.0);
    // One more width on every side crosses the fold at the corner (11, 11), where J = −0.1: a wider box is none.
    let m = s.normal(0.5, 0.5);
    assert!(
        numerator(&s, 11.0, 11.0).dot(m) < 0.0,
        "J = {:?}",
        numerator(&s, 11.0, 11.0)
    );
}

#[test]
fn a_side_that_folds_keeps_its_fold_and_leaves_the_others_their_rays_where_the_box_is_regular() {
    // The rays of the fan across UMax meet at u = 1/a, a fold at 1/a − 1; the other three sides run on for ever:
    // the box [−∞, 1/a] × ℝ is regular up to a thousandth before the fold, and no side is given up for it.
    for a in [0.25, 1e-2, 1e-3] {
        let s = fan(a);
        let fold = 1.0 / a - 1.0;
        for t in motions() {
            let range = moved_copy(&s, &t).regular_range();
            assert!(
                (range.length[1] - fold).abs() <= 1e-5 * fold,
                "a = {a}: {:?}, the fold at {fold}",
                range.length
            );
            assert!(
                range.length[0].is_infinite() && range.length[2].is_infinite() && range.length[3].is_infinite(),
                "a = {a}: {:?}",
                range.length
            );
        }
    }
}

#[test]
fn a_surface_without_a_fold_keeps_its_rays_in_every_direction() {
    for (what, s) in [("a rectangle", rectangle()), ("a sheared strip", sheared_strip())] {
        for t in motions().into_iter().chain([far_translation()]) {
            let range = moved_copy(&s, &t).regular_range();
            assert!(
                range.length.iter().all(|l| l.is_infinite()),
                "{what}: {:?}",
                range.length
            );
        }
    }
}

/// A parallelogram over [0, 1]²: S = (u + v / 2, v, 0), constant Jacobian, so that its rays never meet.
fn sheared_strip() -> NurbsSurface {
    let points = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(0.5, 1.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(1.5, 1.0, 0.0),
    ];
    NurbsSurface::new(clamped(1, &[]), clamped(1, &[]), points, Vec::new()).expect("a regular parallelogram")
}

#[test]
fn the_cell_of_the_pebble_reaches_across_its_smooth_edge_though_its_extension_folds_far_away() {
    // The extension in u folds where X(u) = 0, 17.15 widths along u; the sides in v are regular along all of it up to
    // there, so that no side is limited but UMax, which keeps its fold. By the order of the proof (u first, then v along
    // the whole extension in u) the sides in v reached 0.
    let s = cell_of_the_pebble();
    for t in motions().into_iter().chain([Transform::from_translation(Vec3::ZERO)]) {
        let range = moved_copy(&s, &t).regular_range();
        assert!(
            range.length[0].is_infinite() && range.length[2].is_infinite() && range.length[3].is_infinite(),
            "{:?}",
            range.length
        );
        assert!((range.length[1] - 16.148148).abs() <= 1e-3, "{:?}", range.length);
    }
    assert_regular_over("the cell", &s, s.regular_range(), 40.0);
    // The domain is the box, and a point 0.01 beyond the side across the smooth edge lies in it.
    let d = s.domain(region(-1.0, 2.0, -1.0, 2.0));
    assert_eq!((d.range.min.y, d.range.max.y), (-1.0, 2.0));
}

#[test]
fn the_regular_range_of_a_surface_is_that_of_its_transposed_copy() {
    for (what, s) in shapes() {
        let range = s.regular_range();
        let swapped = transposed(&s).regular_range();
        let expected = RegularRange {
            length: [range.length[2], range.length[3], range.length[0], range.length[1]],
        };
        assert_same_range(what, expected, swapped);
    }
}

/// The patches whose regular range the rigid motions are checked on: parallel rays, converging rays, bicubic and
/// biquintic free forms, a rational one.
fn shapes() -> Vec<(&'static str, NurbsSurface)> {
    vec![
        ("a rectangle", rectangle()),
        ("a side of a body made from a cage", side_of_a_cage_body()),
        ("a fan", fan(0.25)),
        ("a fan with a distant apex", fan(1e-3)),
        ("a bicubic wave", wave()),
        ("a biquintic", biquintic()),
        ("a quarter cylinder", quarter_cylinder()),
        ("a cell of the pebble", cell_of_the_pebble()),
        ("a corner that folds", corner_fold(20.0)),
    ]
}

/// The rigid motions the regular range is checked against: translations by some and by a hundred times the size of
/// the patches, a rotation about an oblique axis alone and with a translation. Their rounding of the control points
/// (a few parts in 10¹⁴ of the patch) lies far below the angular resolution.
fn motions() -> Vec<Transform> {
    vec![
        Transform::from_translation(Vec3::new(3.0, 2.0, 1.0)),
        Transform::from_translation(Vec3::new(-150.0, 220.0, 70.0)),
        Transform::from_rotation(Vec3::new(1.0, -2.0, 0.5), 0.7),
        motion(),
    ]
}

/// A translation by a thousand times the size of the rectangle, by a vector of no round coordinates: each point is
/// rounded to the spacing of the numbers about 10³, so that the rays of the copy part by that over their distance,
/// a part in 10¹² below the angular resolution.
fn far_translation() -> Transform {
    Transform::from_translation(Vec3::new(-1500.3, 2200.7, 700.1))
}

/// A copy of `s` moved by `t`, whose regular range is not yet known: it is computed from the moved control points.
fn moved_copy(s: &NurbsSurface, t: &Transform) -> NurbsSurface {
    let fresh = NurbsSurface::new(
        Arc::clone(s.u_knots()),
        Arc::clone(s.v_knots()),
        s.points().to_vec(),
        s.weights().to_vec(),
    )
    .expect("the surface is regular");
    match fresh.similar(t) {
        Some(Surface::Nurbs(moved)) => (*moved).clone(),
        other => panic!("a NURBS surface is moved to a NURBS surface, got {other:?}"),
    }
}

/// Asserts that two regular ranges are one: each side infinite in both, or the same within a part in a million.
fn assert_same_range(what: &str, a: RegularRange, b: RegularRange) {
    for (side, (x, y)) in a.length.iter().zip(&b.length).enumerate() {
        let same = (x.is_infinite() && y.is_infinite()) || (x - y).abs() <= 1e-6 * (1.0 + x.abs());
        assert!(same, "{what}, side {side}: {:?} against {:?}", a.length, b.length);
    }
}

#[test]
fn the_regular_range_of_a_surface_is_that_of_its_moved_copies() {
    for (what, s) in shapes() {
        let range = moved_copy(&s, &Transform::from_translation(Vec3::ZERO)).regular_range();
        for t in motions() {
            assert_same_range(what, range, moved_copy(&s, &t).regular_range());
        }
    }
}

#[test]
fn rays_that_run_parallel_never_fold_however_the_rounding_of_the_points_leans() {
    // The rays of the rectangle run parallel in both directions, in the data exactly and in any copy within the
    // rounding of its points: no side is bounded, in any of them.
    let s = rectangle();
    for t in motions().into_iter().chain([far_translation()]) {
        let range = moved_copy(&s, &t).regular_range();
        assert!(range.length.iter().all(|l| l.is_infinite()), "{:?}", range.length);
    }
}

#[test]
fn rays_that_converge_fold_where_they_meet_and_the_rounding_of_a_move_does_not_hide_it() {
    // The rays of the fan across UMax meet at u = 1/a, a fold at 1/a − 1 beyond the knots. The fold is found to the
    // rounding of the numerators, a part in 10¹⁵ of their size, over the fall a per unit that it comes from.
    for a in [0.25, 1e-3, 1e-6] {
        let s = fan(a);
        let fold = 1.0 / a - 1.0;
        for t in motions() {
            let reach = moved_copy(&s, &t).regular_range().length[1];
            assert!(
                (reach - fold).abs() <= 1e-5 * fold,
                "a = {a}: {reach} against the fold at {fold}"
            );
        }
    }
}

#[test]
fn rays_that_part_by_less_than_the_angular_resolution_run_parallel() {
    // Per unit of the parameter, the rays of this fan part by a thousandth of the angular resolution: its fold lies
    // beyond what the resolution tells from parallel.
    let s = fan(1e-3 * ANGULAR_RESOLUTION);
    for t in motions() {
        assert!(moved_copy(&s, &t).regular_range().length[1].is_infinite());
    }
}

#[test]
fn a_planar_patch_has_a_regular_range_at_every_reach_of_its_rays() {
    // The fold of the fan across UMax lies from a few units to 10¹² units out; the sides along v are proven along the
    // range in u so continued, and ask for the normal of the surface at places that far out, where the normal of a
    // plane is still its normal.
    for a in [0.25, 1e-2, 1e-4, 1e-6, 1e-8, 1e-10, 1e-12] {
        let s = fan(a);
        let fold = 1.0 / a - 1.0;
        for t in motions() {
            let range = moved_copy(&s, &t).regular_range();
            let reach = range.length[1];
            assert!(
                reach.is_infinite() || (reach <= fold * (1.0 + 1e-5) && reach >= fold * 0.5),
                "a = {a}: {:?}",
                range.length
            );
            assert!(range.length.iter().all(|l| !l.is_nan()), "a = {a}: {:?}", range.length);
        }
    }
}

/// The largest distance between `a` and `b` at a grid of 7 × 7 parameters over `region`.
fn largest_difference(a: &NurbsSurface, b: &NurbsSurface, region: Box2) -> f64 {
    let mut largest: f64 = 0.0;
    for i in 0..=6 {
        for j in 0..=6 {
            let u = region.min.x + (region.max.x - region.min.x) * i as f64 / 6.0;
            let v = region.min.y + (region.max.y - region.min.y) * j as f64 / 6.0;
            largest = largest.max(a.eval(u, v).dist(b.eval(u, v)));
        }
    }
    largest
}

#[test]
fn a_restriction_is_the_same_surface_over_its_range_in_either_direction() {
    // The wave has an inner knot in u at 0.5: a restriction from within one span to within the other, and one in v.
    let wave = wave();
    let part = wave.restricted(ParameterAxis::U, 0.2, 0.8).expect("regular");
    assert!(part.u_knots().range() == (0.2, 0.8) && part.v_knots().range() == (0.0, 1.0));
    assert!(largest_difference(&part, &wave, region(0.2, 0.8, 0.0, 1.0)) < 1e-12);
    let part = wave.restricted(ParameterAxis::V, 0.25, 0.5).expect("regular");
    assert!(part.v_knots().range() == (0.25, 0.5) && part.u_knots().range() == (0.0, 1.0));
    assert!(largest_difference(&part, &wave, region(0.0, 1.0, 0.25, 0.5)) < 1e-12);
    // At a knot, and over the whole range, the same.
    let part = wave.restricted(ParameterAxis::U, 0.0, 0.5).expect("regular");
    assert!(largest_difference(&part, &wave, region(0.0, 0.5, 0.0, 1.0)) < 1e-12);
    let whole = wave.restricted(ParameterAxis::U, 0.0, 1.0).expect("regular");
    assert!(largest_difference(&whole, &wave, region(0.0, 1.0, 0.0, 1.0)) < 1e-12);
}

#[test]
fn the_restriction_of_a_rational_surface_keeps_its_weights() {
    // The quarter cylinder is rational in u: the half of its arc is the same arc, a circle of radius 2 still.
    let quarter = quarter_cylinder();
    let half = quarter.restricted(ParameterAxis::U, 0.0, 0.5).expect("regular");
    assert!(half.is_rational());
    assert!(largest_difference(&half, &quarter, region(0.0, 0.5, 0.0, 1.0)) < 1e-12);
    for (u, v) in [(0.1, 0.3), (0.5, 0.9)] {
        let p = half.eval(u, v);
        assert!((sqrt(p.x * p.x + p.y * p.y) - 2.0).abs() < 1e-12, "{p:?}");
    }
}

#[test]
fn the_restriction_across_a_periodic_direction_leaves_it_periodic() {
    // The tube is periodic in u and open in v: a restriction in v keeps u as it is, and one in u is open.
    let tube = tube();
    let band = tube.restricted(ParameterAxis::V, 0.3, 0.9).expect("regular");
    assert!(band.u_knots().is_periodic() && !band.v_knots().is_periodic());
    assert!(largest_difference(&band, &tube, region(0.0, 5.0, 0.3, 0.9)) < 1e-12);
    let arc = tube.restricted(ParameterAxis::U, 1.0, 3.0).expect("regular");
    assert!(!arc.u_knots().is_periodic() && arc.v_knots().range() == tube.v_knots().range());
    assert!(largest_difference(&arc, &tube, region(1.0, 3.0, 0.0, 1.0)) < 1e-12);
}

#[test]
fn the_two_halves_of_a_restriction_meet_in_the_same_line() {
    // Cut at u = 0.35 and restricted on each side, the surfaces share the line there: the halves of a face that is
    // written as two.
    let wave = wave();
    let low = wave.restricted(ParameterAxis::U, 0.0, 0.35).expect("regular");
    let high = wave.restricted(ParameterAxis::U, 0.35, 1.0).expect("regular");
    for v in [0.0, 0.3, 0.8, 1.0] {
        assert!(low.eval(0.35, v).dist(high.eval(0.35, v)) < 1e-12);
        assert!(low.eval(0.35, v).dist(wave.eval(0.35, v)) < 1e-12);
    }
}

#[test]
fn a_surface_made_over_a_region_is_its_data_restricted_there_both_ways() {
    // Over a region inside the wave's range the surface is the wave's restriction along u and then along v.
    let wave = wave();
    let over = region(0.2, 0.8, 0.25, 0.5);
    let part = NurbsSurface::new_over(
        Arc::clone(wave.u_knots()),
        Arc::clone(wave.v_knots()),
        wave.points().to_vec(),
        Vec::new(),
        over,
    )
    .expect("regular");
    assert!(part.u_knots().range() == (0.2, 0.8) && part.v_knots().range() == (0.25, 0.5));
    let twice = wave
        .restricted(ParameterAxis::U, 0.2, 0.8)
        .and_then(|s| s.restricted(ParameterAxis::V, 0.25, 0.5))
        .expect("regular");
    assert!(largest_difference(&part, &twice, over) < 1e-12);
    assert!(largest_difference(&part, &wave, over) < 1e-12);
}

#[test]
fn a_surface_made_over_a_region_keeps_a_periodic_direction_whole() {
    // The tube is periodic in u: over a region of all of u and a part of v it stays periodic, cut in v only.
    let tube = tube();
    let (u0, u1) = tube.u_knots().range();
    let over = region(u0, u1, 0.3, 0.9);
    let band = NurbsSurface::new_over(
        Arc::clone(tube.u_knots()),
        Arc::clone(tube.v_knots()),
        tube.points().to_vec(),
        Vec::new(),
        over,
    )
    .expect("regular");
    assert!(band.u_knots().is_periodic() && band.v_knots().range() == (0.3, 0.9));
    assert!(largest_difference(&band, &tube, over) < 1e-12);
}

#[test]
fn data_that_fold_beyond_a_region_make_a_regular_surface_over_it() {
    // Quadratic in u, linear in v over [0, 1]²: the rows x = 0 and x = 1 run along +y, the last one along −y, so that
    // y = v + u² (1 − 2v) and the normal (2 − 2u)(1 − 2u²) e_z vanishes along u = 1/√2. The whole is refused; the part
    // up to u = 0.6 is regular and the same surface there.
    let points = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
    ];
    let whole = NurbsSurface::new(clamped(2, &[]), clamped(1, &[]), points.clone(), Vec::new());
    assert!(matches!(whole, Err(NurbsError::Singular(_))), "{whole:?}");
    let over = region(0.0, 0.6, 0.0, 1.0);
    let part = NurbsSurface::new_over(clamped(2, &[]), clamped(1, &[]), points, Vec::new(), over).expect("regular");
    let exact = |u: f64, v: f64| Vec3::new(2.0 * u - u * u, v + u * u * (1.0 - 2.0 * v), 0.0);
    for (u, v) in [(0.25, 0.5), (0.6, 1.0), (0.0, 0.0), (0.4, 0.1)] {
        assert!(part.eval(u, v).dist(exact(u, v)) < 1e-12, "at ({u}, {v})");
    }
    assert!(part.u_knots().range() == (0.0, 0.6));
}

/// A bicubic net of 7 × 7 control points over four equal knot intervals in each direction: a gentle wave, regular, with
/// room for a moved control point to fold it.
fn net_of_seven() -> (Arc<KnotVector>, Vec<Vec3>) {
    let knots = clamped(3, &[0.25, 0.5, 0.75]);
    let points = (0..7 * 7)
        .map(|k| {
            let (i, j) = ((k / 7) as f64, (k % 7) as f64);
            Vec3::new(i, j, 0.3 * ((i * 1.7 + j * 0.9) % 2.0))
        })
        .collect();
    (knots, points)
}

#[test]
fn a_surface_made_from_a_previous_one_is_the_surface_made_without_it() {
    // Control points moved by up to a net's width: some edits fold the surface, the others do not. The result, and the
    // error where there is one, are those of the constructor without a previous surface.
    let (knots, net) = net_of_seven();
    let previous = NurbsSurface::new(knots.clone(), knots.clone(), net.clone(), Vec::new()).expect("regular");
    let mut random = pm_numerics::SplitMix64::new(7);
    let (mut regular, mut folded) = (0, 0);
    for _ in 0..200 {
        let mut points = net.clone();
        for _ in 0..1 + random.below(3) {
            let at = random.below(points.len() as u64) as usize;
            points[at] = points[at]
                + Vec3::new(
                    random.between(-4.0, 4.0),
                    random.between(-4.0, 4.0),
                    random.between(-4.0, 4.0),
                );
        }
        let fresh = NurbsSurface::new(knots.clone(), knots.clone(), points.clone(), Vec::new());
        let reused = NurbsSurface::new_from(&previous, knots.clone(), knots.clone(), points, Vec::new());
        match (fresh, reused) {
            (Ok(fresh), Ok(reused)) => {
                assert_eq!(fresh, reused);
                regular += 1;
            }
            (Err(fresh), Err(reused)) => {
                assert_eq!(fresh, reused);
                folded += 1;
            }
            (fresh, reused) => panic!("a previous surface changed the result: {fresh:?} against {reused:?}"),
        }
    }
    assert!(
        regular > 20 && folded > 20,
        "{regular} regular and {folded} folded edits"
    );
}

#[test]
fn a_surface_made_from_a_previous_one_of_other_knots_proves_everything() {
    // A previous surface of other knots proves nothing about the new one: a fold is found as without it.
    let (knots, mut net) = net_of_seven();
    let coarse = clamped(3, &[]);
    let coarse_net: Vec<Vec3> = (0..16)
        .map(|k| Vec3::new((k / 4) as f64, (k % 4) as f64, 0.0))
        .collect();
    let other = NurbsSurface::new(coarse.clone(), coarse, coarse_net, Vec::new()).expect("regular");
    // Two neighbouring control points swapped far apart turn the surface over between them.
    net.swap(3 * 7 + 3, 3 * 7 + 4);
    net[3 * 7 + 3] = net[3 * 7 + 3] + Vec3::new(0.0, 5.0, 0.0);
    let fresh = NurbsSurface::new(knots.clone(), knots.clone(), net.clone(), Vec::new());
    let reused = NurbsSurface::new_from(&other, knots.clone(), knots.clone(), net, Vec::new());
    assert!(fresh.is_err());
    assert_eq!(fresh, reused);
}

/// The largest distance between two surfaces at the same parameters over a grid of `range_u` × `range_v`.
fn apart(a: &NurbsSurface, b: &NurbsSurface, range_u: (f64, f64), range_v: (f64, f64)) -> f64 {
    let samples = 23;
    let at = |(lo, hi): (f64, f64), i: usize| lo + (hi - lo) * i as f64 / samples as f64;
    (0..=samples)
        .flat_map(|i| (0..=samples).map(move |j| (i, j)))
        .map(|(i, j)| {
            let (u, v) = (at(range_u, i), at(range_v, j));
            a.eval(u, v).dist(b.eval(u, v))
        })
        .fold(0.0, f64::max)
}

#[test]
fn a_surface_refined_in_both_directions_is_the_same_surface() {
    // A knot inserted in u, the degree raised in v: the control points grow by one row and one column.
    let surface = wave();
    let u = Arc::new(surface.u_knots().with_knot(0.3).expect("simple"));
    let v = Arc::new(surface.v_knots().elevated().expect("below the highest degree"));
    let refined = surface.refined(Arc::clone(&u), Arc::clone(&v)).expect("regular");
    assert_eq!((u.count(), v.count()), (6, 5));
    assert_eq!(refined.points().len(), u.count() * v.count());
    assert!(apart(&surface, &refined, (0.0, 1.0), (0.0, 1.0)) < 1e-12);
}

#[test]
fn a_surface_refined_in_a_periodic_direction_stays_closed_and_the_same() {
    let surface = tube();
    let u = surface.u_knots().with_knot(2.5).expect("simple");
    let u = Arc::new(u.elevated().expect("below the highest degree"));
    let v = Arc::new(surface.v_knots().with_knot(0.5).expect("simple"));
    let refined = surface.refined(u, v).expect("regular");
    assert!(refined.u_knots().is_periodic());
    assert!(apart(&surface, &refined, (0.0, 5.0), (0.0, 1.0)) < 1e-12);
}

#[test]
fn a_surface_refined_into_its_own_space_keeps_its_control_points() {
    // The space of the surface itself is the smallest larger one: every blossom is a control point.
    let surface = wave();
    let same = surface
        .refined(Arc::clone(surface.u_knots()), Arc::clone(surface.v_knots()))
        .expect("regular");
    for (a, b) in surface.points().iter().zip(same.points()) {
        assert!(a.dist(*b) < 1e-13);
    }
}

#[test]
fn the_controls_of_a_row_are_those_its_pieces_are_made_of() {
    // Periodic in u: the knot interval [1, 2] of the cubic tube is made of the control rows 1 − 3 to 1, around the
    // period 3, 4, 0 and 1, each with all four across.
    let tube = tube();
    let su = tube.u_knots().span(1.5);
    let rows: Vec<(Vec3, f64)> = tube.row_controls(su).collect();
    let points = tube.points();
    let expected: Vec<(Vec3, f64)> = [3, 4, 0, 1]
        .into_iter()
        .flat_map(|i| (0..4).map(move |j| (points[i * 4 + j], 1.0)))
        .collect();
    assert_eq!(rows, expected);
    // The general case: moving a control row outside them leaves the pieces of the row as they are, to the bit;
    // moving one of them changes them.
    let row = |surface: &NurbsSurface| -> Vec<Vec<Vec3>> {
        surface
            .patch_row(1.5)
            .map(|patch| {
                let (m, n) = patch.degrees();
                (0..=m)
                    .flat_map(|i| (0..=n).map(move |j| (i, j)))
                    .map(|(i, j)| patch.point(i, j))
                    .collect()
            })
            .collect()
    };
    let moved = |i: usize| {
        let mut points = tube.points().to_vec();
        for p in &mut points[i * 4..i * 4 + 4] {
            *p = *p + Vec3::Z * 0.25;
        }
        NurbsSurface::new(tube.u_knots().clone(), tube.v_knots().clone(), points, Vec::new()).unwrap()
    };
    assert_eq!(row(&moved(2)), row(&tube));
    assert_ne!(row(&moved(4)), row(&tube));
}

/// S(s,t) = (s, t s², s²), with the pole placed on each of the four sides in turn.
#[test]
fn the_normal_at_a_second_order_pole_follows_the_first_varying_row() {
    for swap in [false, true] {
        for reverse in [false, true] {
            let mut rows = [
                [Vec3::ZERO; 2],
                [Vec3::X * 0.5; 2],
                [Vec3::X + Vec3::Z, Vec3::new(1.0, 1.0, 1.0)],
            ];
            if reverse {
                rows.reverse();
            }
            let surface = if swap {
                let net = [0, 1].into_iter().flat_map(|j| rows.map(|row| row[j])).collect();
                NurbsSurface::new(clamped(1, &[]), clamped(2, &[]), net, vec![])
            } else {
                NurbsSurface::new(
                    clamped(2, &[]),
                    clamped(1, &[]),
                    rows.into_iter().flatten().collect(),
                    vec![],
                )
            }
            .expect("a regular surface up to the collapsed side");
            for s in [0.0, 0.125, 1.0] {
                let a = if reverse { 1.0 - s } else { s };
                let (u, v) = if swap { (0.5, a) } else { (a, 0.5) };
                let normal = Vec3::new(-2.0 * s, 0.0, 1.0).normalized().expect("unit z component");
                let expected = if swap == reverse { normal } else { -normal };
                assert!((surface.normal(u, v) - expected).length() < 1e-12);
            }
        }
    }
}

#[test]
fn a_pole_with_both_derivatives_zero_still_fails_the_regularity_proof() {
    let points = vec![Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, Vec3::X, Vec3::Y];
    let surface = NurbsSurface::new(clamped(2, &[]), clamped(1, &[]), points, vec![]);
    assert!(matches!(surface, Err(NurbsError::Singular(_))));
}

/// Across several spans the pieces are cut out of the net, which rounds their weights: that they change only along v is
/// known from the net, and the bounds hold for whole pieces, parts of them and all of the surface.
#[test]
fn the_higher_derivatives_of_a_surface_weighted_only_along_v_lie_within_their_bounds() {
    let (u, v) = (clamped(5, &[0.3, 0.3, 0.3, 0.7]), clamped(2, &[]));
    let (nu, nv) = (u.count(), v.count());
    for middle in [0.11, 0.3, 4.1, 9.0] {
        let points = (0..nu)
            .flat_map(|i| {
                (0..nv).map(move |j| {
                    let bump = f64::from(j == 1) * (0.4 + 0.1 * (i % 3) as f64);
                    Vec3::new(3.0 * i as f64, j as f64, bump + 0.05 * (i * i) as f64)
                })
            })
            .collect();
        let weights = [0.9, middle, 1.3].repeat(nu);
        let surface = NurbsSurface::new(u.clone(), v.clone(), points, weights).expect("a regular band");
        for (from, to) in [
            (Vec2::ZERO, Vec2::new(1.0, 1.0)),
            (Vec2::ZERO, Vec2::new(0.3, 1.0)),
            (Vec2::new(0.35, 0.2), Vec2::new(0.6, 0.45)),
            (Vec2::new(0.71, 0.5), Vec2::new(0.72, 0.51)),
        ] {
            check_higher_derivative_bounds(&surface, Box2::new(from, to));
        }
    }
}

#[test]
fn a_surface_closes_where_its_first_and_last_row_are_the_same_points_or_its_knots_repeat() {
    // Periodic in u, open in v.
    assert!(tube().closes(ParameterAxis::U));
    assert!(!tube().closes(ParameterAxis::V));
    // The rows of a quarter of a cylinder are apart in both directions.
    assert!(!quarter_cylinder().closes(ParameterAxis::U));
    assert!(!quarter_cylinder().closes(ParameterAxis::V));
    // A clamped band along a closed curve of degree 4 closes in u, the same band the other way round in v.
    let corners = [Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y, Vec3::X];
    let around = clamped(4, &[]);
    let rows = corners.iter().flat_map(|&p| [p, p + Vec3::Z]).collect();
    let band = NurbsSurface::new(Arc::clone(&around), clamped(1, &[]), rows, vec![]).expect("a regular band");
    assert!(band.closes(ParameterAxis::U) && !band.closes(ParameterAxis::V));
    let columns = [0.0, 1.0]
        .into_iter()
        .flat_map(|z| corners.map(|p| p + Vec3::Z * z))
        .collect();
    let band = NurbsSurface::new(clamped(1, &[]), around, columns, vec![]).expect("a regular band");
    assert!(!band.closes(ParameterAxis::U) && band.closes(ParameterAxis::V));
}

#[test]
fn a_seam_of_the_same_points_with_other_weights_is_still_two_rows() {
    let corners = [Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y, Vec3::X];
    let rows: Vec<Vec3> = corners.iter().flat_map(|&p| [p, p + Vec3::Z]).collect();
    let band = |last: f64| {
        let weights = vec![1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, last];
        NurbsSurface::new(clamped(4, &[]), clamped(1, &[]), rows.clone(), weights).expect("a regular band")
    };
    assert!(band(1.0).closes(ParameterAxis::U));
    // The weight 2 at one end of the seam moves the points between its ends.
    assert!(!band(2.0).closes(ParameterAxis::U));
}

#[test]
fn a_translational_surface_is_the_sum_of_its_curves_over_the_part_asked_for() {
    let profile_points = vec![
        Vec3::ZERO,
        Vec3::new(1.0, 0.5, 0.0),
        Vec3::new(2.0, -0.5, 0.0),
        Vec3::new(3.0, 0.0, 0.0),
        Vec3::new(4.0, 1.0, 0.0),
    ];
    let path_points = vec![
        Vec3::new(5.0, 0.0, 1.0),
        Vec3::new(5.0, 0.0, 2.0),
        Vec3::new(5.5, 1.0, 3.0),
        Vec3::new(6.0, 1.0, 5.0),
        Vec3::new(6.0, 0.5, 6.0),
    ];
    for (a, b) in [
        (Vec::new(), Vec::new()),
        (vec![1.0, 0.7, 1.2, 1.0, 0.9], Vec::new()),
        (vec![1.0, 0.7, 1.2, 1.0, 0.9], vec![1.0, 2.0, 0.6, 1.0, 1.0]),
    ] {
        let rational = !a.is_empty() || !b.is_empty();
        let profile = NurbsCurve::new(clamped(3, &[0.4]), profile_points.clone(), a).expect("regular");
        let path = NurbsCurve::new(clamped(3, &[0.6]), path_points.clone(), b).expect("regular");
        let region = Box2::new(Vec2::new(0.0, 0.2), Vec2::new(1.0, 0.9));
        let s = NurbsSurface::translational(&profile, &path, 0.2, region).expect("the tangents cross");
        assert_eq!(!s.weights().is_empty(), rational);
        // Whole in u, cut to the part in v, which keeps the one inner knot.
        assert_eq!(s.points().len(), 25);
        for (u, v) in [(0.0, 0.2), (0.3, 0.5), (0.8, 0.9), (1.0, 0.6)] {
            let sum = profile.eval(u) + path.eval(v) - path.eval(0.2);
            assert!(s.eval(u, v).dist(sum) < 1e-13, "at ({u}, {v})");
        }
    }
    // A path whose tangent runs along that of the profile gives no regular surface.
    let profile = NurbsCurve::new(clamped(3, &[0.4]), profile_points.clone(), Vec::new()).expect("regular");
    let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    assert!(NurbsSurface::translational(&profile, &profile, 0.0, region).is_none());
}
