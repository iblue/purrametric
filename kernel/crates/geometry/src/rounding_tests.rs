//! The bounds of the approximations and the cones of the normals where rounding matters most: beside a pole, where the
//! least length of the normal loses its digits (`the_normal_cone_holds_beside_a_pole`), and at the edge of the model
//! space, where the coordinates are large against the deviations (`bounds_hold_at_the_edge_of_the_model_space`).

use std::sync::Arc;

use pm_numerics::{Box2, Transform, Vec2, Vec3};

use crate::{
    Circle, Cone, Curve, Ellipse, ExtrusionSurface, Frame, KnotVector, LoftBlend, LoftSection, LoftSurface, NurbsCurve,
    NurbsSurface, SectionMap, Sphere, Surface, SurfaceEval,
};

/// The points per direction of a cell at which the normals are checked: 1000, a million points.
const CELL_SAMPLES: usize = 1000;

/// The samples per direction of a region at the edge of the model space.
const EDGE_SAMPLES: usize = 32;

/// The corner of the model space the surfaces are moved to: 4·10⁵ mm along every axis, near the edge of the model
/// space, where a unit in the last place of a coordinate is about 6·10⁻¹¹ mm.
const EDGE: f64 = 4.0e5;

/// The slack of a sampled deviation against its bound at the edge of the model space, in units of the spacing of the
/// numbers at the size of the point: the evaluation of the surface and of the patch round each operation, a few tens
/// of them along the way of a point (de Boor or de Casteljau over four control points per direction, a placement).
/// The bounds hold the exact surface; what this slack absorbs is the rounding of the two evaluations that the test
/// compares, which no bound can remove.
const EVALUATION_ULPS: f64 = 64.0;

fn region(u0: f64, u1: f64, v0: f64, v1: f64) -> Box2 {
    Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
}

fn clamped(degree: usize, inner: &[f64]) -> Arc<KnotVector> {
    let mut k = vec![0.0; degree + 1];
    k.extend_from_slice(inner);
    k.extend(std::iter::repeat_n(1.0, degree + 1));
    Arc::new(KnotVector::new(degree, k, false).expect("valid knots"))
}

/// The points of the grid of `samples` per direction over `r`, its corners and sides included.
fn grid(r: Box2, samples: usize) -> impl Iterator<Item = Vec2> {
    (0..=samples).flat_map(move |i| {
        (0..=samples).map(move |j| {
            Vec2::new(
                r.min.x + (r.max.x - r.min.x) * i as f64 / samples as f64,
                r.min.y + (r.max.y - r.min.y) * j as f64 / samples as f64,
            )
        })
    })
}

/// A cone over a cubic polynomial arc in u, its apex at v = 0 (a pole: every control point of the first row there),
/// in two pieces in u; linear in v.
fn nurbs_with_a_pole() -> NurbsSurface {
    let arc = [
        Vec3::new(4.0, 0.0, 3.0),
        Vec3::new(4.0, 2.0, 3.0),
        Vec3::new(2.5, 4.0, 3.5),
        Vec3::new(0.0, 4.5, 3.0),
        Vec3::new(-2.0, 4.0, 2.5),
    ];
    let apex = Vec3::new(0.0, 0.0, 0.0);
    let mut points = Vec::new();
    for p in arc {
        points.push(apex);
        points.push(p);
    }
    NurbsSurface::new(clamped(3, &[0.5]), clamped(1, &[]), points, Vec::new()).expect("a regular cone with a pole")
}

/// Checks the cone of the normals of `s` over `cell` at the million points of its grid that have a normal.
fn check_cone(s: &Surface, cone: crate::NormalCone, cell: Box2) {
    for p in grid(cell, CELL_SAMPLES) {
        let d = s.derivatives(p.x, p.y, 1);
        let Some(normal) = d.at(1, 0).cross(d.at(0, 1)).normalized() else {
            continue;
        };
        assert!(
            cone.contains(normal),
            "the normal {normal:?} at {p:?} lies outside {cone:?}"
        );
    }
}

#[test]
fn the_normal_cone_holds_beside_a_pole() {
    // A sphere: the cell touches its north pole.
    let frame = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.0, 0.6, 0.8), Vec3::X).expect("a frame");
    let sphere = Surface::Sphere(Sphere::new(frame, 3.0));
    let top = std::f64::consts::FRAC_PI_2;
    let cell = region(0.3, 0.9, top - 0.2, top);
    check_cone(&sphere, sphere.normal_cone(cell), cell);
    // A cone: the cell touches its apex.
    let cone = Surface::Cone(Cone::new(frame, 0.0, 0.4));
    let cell = region(1.0, 1.7, 0.0, 0.5);
    check_cone(&cone, cone.normal_cone(cell), cell);
    // The pole of a NURBS: within one piece the exact piece, whose cone knows the pole.
    let nurbs = Surface::Nurbs(Arc::new(nurbs_with_a_pole()));
    let cell = region(0.1, 0.4, 0.0, 0.3);
    let piece = nurbs.approximate(cell).expect("the exact piece");
    check_cone(&nurbs, piece.normal_cone, cell);
    // Across the pieces a Taylor patch, whose least normal vanishes at the pole (N ≤ Δ): its side on the pole gives the
    // cone of the second order, S_uv × S_v, which holds.
    let cell = region(0.45, 0.55, 0.0, 0.1);
    let across = nurbs.approximate(cell).expect("a Taylor patch");
    assert!(across.deviation.position.value() > 0.0, "{:?}", across.deviation);
    assert_eq!(across.least_normal, 0.0);
    assert!(!across.normal_cone.is_all(), "{:?}", across.normal_cone);
    check_cone(&nurbs, across.normal_cone, cell);
    // Over a wider cell the bound of S_uv × S_v does not exclude zero: no cone rather than a wrong one.
    let cell = region(0.3, 0.7, 0.0, 0.3);
    let wide = nurbs.approximate(cell).expect("a Taylor patch");
    assert_eq!(wide.least_normal, 0.0);
    assert!(wide.normal_cone.is_all(), "{:?}", wide.normal_cone);
    // Off the pole the same patch gives a cone, which holds.
    let cell = region(0.47, 0.53, 0.6, 0.7);
    let off = nurbs.approximate(cell).expect("a Taylor patch");
    assert!(!off.normal_cone.is_all(), "{:?}", off.normal_cone);
    check_cone(&nurbs, off.normal_cone, cell);
}

/// A bicubic polynomial patch of two pieces per direction.
fn polynomial() -> Surface {
    let mut points = Vec::new();
    for i in 0..5 {
        for j in 0..5 {
            let wave = ((i * 7 + j * 3) % 5) as f64 - 2.0;
            points.push(Vec3::new(i as f64 * 2.0, j as f64 * 3.0, wave));
        }
    }
    let s = NurbsSurface::new(clamped(3, &[0.5]), clamped(3, &[0.5]), points, Vec::new()).expect("a regular patch");
    Surface::Nurbs(Arc::new(s))
}

/// A quarter of a cylinder, rational in u, in two pieces along v.
fn rational() -> Surface {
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
    let s = NurbsSurface::new(clamped(2, &[]), clamped(3, &[0.5]), points, weights).expect("a regular cylinder");
    Surface::Nurbs(Arc::new(s))
}

/// The extrusion of a cubic NURBS curve of two pieces.
fn extrusion() -> Surface {
    let points = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(1.0, 2.0, 0.0),
        Vec3::new(3.0, 2.5, 0.0),
        Vec3::new(4.0, 0.5, 0.0),
        Vec3::new(6.0, 1.0, 0.0),
    ];
    let profile = NurbsCurve::new(clamped(3, &[0.5]), points, Vec::new()).expect("a regular cubic");
    Surface::Extrusion(Arc::new(ExtrusionSurface::new(
        Curve::Nurbs(Arc::new(profile)),
        Vec3::new(0.0, 0.6, 0.8),
    )))
}

/// A loft from a circle over an ellipse to a circle.
fn loft() -> Surface {
    let whole = SectionMap::Affine {
        t_start: 0.0,
        t_end: std::f64::consts::TAU,
    };
    let circle = |z: f64, radius: f64| {
        Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("a frame"),
            radius,
        ))
    };
    let ellipse = Curve::Ellipse(Ellipse::new(
        Frame::new(Vec3::new(0.5, 0.0, 12.0), Vec3::Z, Vec3::X).expect("a frame"),
        6.0,
        4.0,
    ));
    Surface::Loft(Arc::new(LoftSurface::new(
        vec![
            LoftSection::new(circle(0.0, 5.0), whole),
            LoftSection::new(ellipse, whole),
            LoftSection::new(circle(30.0, 4.5), whole),
        ],
        LoftBlend::new(&[0.0, 1.0, 2.0]),
    )))
}

/// Checks the bounds of the approximation of `s` over `r` at a grid of samples, with the slack of the rounding of the
/// two evaluations at the size of the coordinates ([`EVALUATION_ULPS`]); returns the approximation.
fn check_bounds(s: &Surface, r: Box2) -> crate::Approximation {
    let a = s.approximate(r).expect("an approximation");
    let bounds = a.deviation;
    let width = (r.max.x - r.min.x).min(r.max.y - r.min.y);
    for p in grid(r, EDGE_SAMPLES) {
        let (f, fu, fv) = a.patch.derivatives_at(p.x, p.y);
        let d = s.derivatives(p.x, p.y, 2);
        let (point, su, sv) = (d.at(0, 0), d.at(1, 0), d.at(0, 1));
        let unit = EVALUATION_ULPS * f64::EPSILON * point.length().max(1.0);
        assert!(
            point.dist(f) <= bounds.position.value() + unit,
            "|S − F| = {} > {bounds:?} at {p:?}",
            point.dist(f)
        );
        let rate = unit / width;
        assert!(
            su.dist(fu) <= bounds.u_derivative.value() + rate,
            "|S_u − F_u| = {} at {p:?}",
            su.dist(fu)
        );
        assert!(
            sv.dist(fv) <= bounds.v_derivative.value() + rate,
            "|S_v − F_v| = {} at {p:?}",
            sv.dist(fv)
        );
        let normal = su.cross(sv);
        let turn = rate * (su.length() + sv.length()) / normal.length();
        assert!(
            normal.angle(fu.cross(fv)) <= bounds.normal_angle.value() + turn,
            "the normals at {p:?}"
        );
        assert!(
            normal.length() >= a.least_normal - rate * (su.length() + sv.length()),
            "N at {p:?}"
        );
        let unit_normal = normal.normalized().expect("a regular point");
        let cone = a.normal_cone;
        assert!(
            cone.contains(unit_normal) || cone.axis().angle(unit_normal) <= cone.half_angle() + turn,
            "the normal {unit_normal:?} outside {cone:?} at {p:?}"
        );
        for (k, (i, j)) in [(2, 0), (1, 1), (0, 2)].into_iter().enumerate() {
            let x = d.at(i, j).length();
            assert!(
                x <= a.second_derivatives[k] + rate / width,
                "|∂u^{i} ∂v^{j} S| = {x} at {p:?}"
            );
        }
    }
    a
}

#[test]
fn bounds_hold_at_the_edge_of_the_model_space() {
    let moved = Transform::from_translation(Vec3::new(EDGE, EDGE, EDGE));
    let regions = [
        region(0.1, 0.4, 0.2, 0.45),
        region(0.3, 0.7, 0.3, 0.7),
        region(0.45, 0.55, 0.6, 0.65),
        region(0.0, 1.0, 0.0, 1.0),
    ];
    let loft_regions = [
        region(0.5, 1.5, 0.3, 0.6),
        region(0.2, 0.3, 1.0, 1.1),
        region(0.0, 6.0, 0.0, 2.0),
    ];
    let cases = [
        (polynomial(), &regions[..]),
        (rational(), &regions[..]),
        (extrusion(), &regions[..]),
        (loft(), &loft_regions[..]),
    ];
    for (surface, regions) in cases {
        let far = surface.transformed(&moved);
        for &r in regions {
            check_bounds(&surface, r);
            let edge = check_bounds(&far, r);
            let d = edge.deviation;
            assert!(d.normal_angle.is_finite() && d.position.is_finite(), "{d:?}");
        }
    }
}
