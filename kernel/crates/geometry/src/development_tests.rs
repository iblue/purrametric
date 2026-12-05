//! Tests of the development of a surface: the closed forms against the computation, and the rule that decides which
//! surfaces are developable.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_numerics::{Box2, LINEAR_RESOLUTION, Motion2, Vec2, Vec3, sqrt};

use crate::development::{Development, DevelopmentError};
use crate::{
    Circle, Circle2, Cone, Curve, Cylinder, ExtrusionSurface, Frame, Frame2, KnotVector, Line, Line2, LoftBlend,
    LoftSection, LoftSurface, NurbsCurve, NurbsSurface, OffsetSurface, PCurve, PCurveEval, Plane, SectionMap, Sphere,
    StraightSurface, Surface, SurfaceEval, SweepSurface, Twist,
};

fn frame() -> Frame {
    Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("a frame")
}

fn cylinder() -> Surface {
    Surface::Cylinder(Cylinder::new(frame(), 3.0))
}

fn cone() -> Surface {
    Surface::Cone(Cone::new(frame(), 2.0, 0.4))
}

/// The grid of parameters over `region`, `n` × `n` points.
fn samples(region: Box2, n: usize) -> Vec<Vec2> {
    let mut points = Vec::new();
    for i in 0..=n {
        for j in 0..=n {
            let s = i as f64 / n as f64;
            let t = j as f64 / n as f64;
            points.push(region.min + Vec2::new((region.max.x - region.min.x) * s, (region.max.y - region.min.y) * t));
        }
    }
    points
}

/// The bicubic Bézier patch over [0, 4]² with the heights `height(i, j)` of its control points.
fn patch(height: impl Fn(usize, usize) -> f64) -> Surface {
    let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
    let mut points = Vec::new();
    for i in 0..4 {
        for j in 0..4 {
            points.push(Vec3::new(4.0 * i as f64 / 3.0, 4.0 * j as f64 / 3.0, height(i, j)));
        }
    }
    Surface::Nurbs(Arc::new(
        NurbsSurface::new(knots.clone(), knots, points, Vec::new()).expect("a patch"),
    ))
}

/// Checks that `closed` and `computed` agree over `region` up to one motion of the plane: their points and their
/// derivatives.
fn agree_up_to_a_motion(closed: &Development, computed: &Development, region: Box2) {
    let places = samples(region, 6);
    let from: Vec<Vec2> = places.iter().map(|&uv| closed.point(uv)).collect();
    let to: Vec<Vec2> = places.iter().map(|&uv| computed.point(uv)).collect();
    let m = Motion2::fitted(&from, &to).expect("the samples span the plane");
    for (k, &uv) in places.iter().enumerate() {
        assert!(
            m.apply(from[k]).coincides(to[k], LINEAR_RESOLUTION),
            "{uv:?}: {:?} {:?}",
            m.apply(from[k]),
            to[k]
        );
        let [a, b] = closed.jacobian(uv);
        let [c, d] = computed.jacobian(uv);
        assert!(m.apply_vector(a).coincides(c, 1e-6), "{uv:?}: {a:?} {c:?}");
        assert!(m.apply_vector(b).coincides(d, 1e-6), "{uv:?}: {b:?} {d:?}");
    }
}

#[test]
fn the_closed_forms_are_what_the_computation_gives() {
    let region = Box2::new(Vec2::new(0.3, -1.0), Vec2::new(2.0, 2.5));
    for surface in [cylinder(), cone(), Surface::Plane(Plane::new(frame()))] {
        let closed = Development::of(&surface, region, |_| true).expect("developable");
        assert!(closed.is_closed_form());
        let computed = Development::computed(&surface, region).expect("computed");
        assert!(!computed.is_closed_form());
        agree_up_to_a_motion(&closed, &computed, region);
    }
}

#[test]
fn a_development_keeps_lengths_and_orientation() {
    // Along the parameter lines and across them, |J·d| = |S'·d|, and the determinant is positive.
    let region = Box2::new(Vec2::new(0.3, -1.0), Vec2::new(2.0, 2.5));
    for surface in [cylinder(), cone()] {
        let d = Development::of(&surface, region, |_| true).expect("developable");
        for uv in samples(region, 4) {
            let [ju, jv] = d.jacobian(uv);
            let s = surface.derivatives(uv.x, uv.y, 1);
            for dir in [Vec2::X, Vec2::Y, Vec2::new(0.6, -0.8)] {
                let flat = (ju * dir.x + jv * dir.y).length();
                let space = (s.at(1, 0) * dir.x + s.at(0, 1) * dir.y).length();
                assert!((flat - space).abs() < 1e-12, "{uv:?} {dir:?}: {flat} {space}");
            }
            assert!(ju.cross(jv) > 0.0);
        }
    }
}

#[test]
fn the_jacobian_is_the_derivative_of_the_point() {
    let region = Box2::new(Vec2::new(0.3, -1.0), Vec2::new(2.0, 2.5));
    let extruded = extrusion_of_an_oblique_circle();
    for (surface, tol) in [(cone(), 1e-7), (cylinder(), 1e-7), (extruded, 1e-5)] {
        let d = Development::of(&surface, region, |_| true).expect("developable");
        let h = 1e-6;
        for uv in samples(region, 3) {
            let [ju, jv] = d.jacobian(uv);
            let du = (d.point(uv + Vec2::new(h, 0.0)) - d.point(uv - Vec2::new(h, 0.0))) * (0.5 / h);
            let dv = (d.point(uv + Vec2::new(0.0, h)) - d.point(uv - Vec2::new(0.0, h))) * (0.5 / h);
            assert!(
                du.coincides(ju, tol) && dv.coincides(jv, tol),
                "{uv:?}: {du:?} {ju:?} {dv:?} {jv:?}"
            );
        }
    }
}

#[test]
fn the_second_derivatives_are_the_derivatives_of_the_jacobian() {
    // On the closed forms and on the computed development of an extrusion; on a plane they vanish.
    assert_eq!(
        Development::Plane.second_derivatives(Vec2::new(0.4, 0.2)),
        [Vec2::ZERO; 3]
    );
    let region = Box2::new(Vec2::new(0.3, -1.0), Vec2::new(2.0, 2.5));
    let extruded = extrusion_of_an_oblique_circle();
    for (surface, tol) in [(cone(), 1e-7), (cylinder(), 1e-7), (extruded, 1e-5)] {
        let d = Development::of(&surface, region, |_| true).expect("developable");
        let h = 1e-6;
        for uv in samples(region, 3) {
            let [uu, uv_, vv] = d.second_derivatives(uv);
            let by = |step: Vec2, k: usize| (d.jacobian(uv + step)[k] - d.jacobian(uv - step)[k]) * (0.5 / h);
            assert!(uu.coincides(by(Vec2::new(h, 0.0), 0), tol), "{uv:?}: {uu:?}");
            assert!(uv_.coincides(by(Vec2::new(0.0, h), 0), tol), "{uv:?}: {uv_:?}");
            assert!(vv.coincides(by(Vec2::new(0.0, h), 1), tol), "{uv:?}: {vv:?}");
        }
    }
}

#[test]
fn an_integrated_grid_ends_at_a_pole_and_is_widened_elsewhere() {
    // A cap of a sphere over its north pole: the grid reaches down beyond the cap by the margin, and up to the pole,
    // not over it, where the parameters run back over the sphere. A band below the pole is widened on both sides.
    let sphere = Surface::Sphere(Sphere::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        10.0,
    ));
    let cap = Development::integrated(&sphere, Box2::new(Vec2::new(0.0, 1.0), Vec2::new(TAU, FRAC_PI_2)))
        .expect("integrated up to the pole");
    let vs = cap.vs();
    assert!(vs[0] < 1.0, "below the cap: {}", vs[0]);
    assert_eq!(vs[vs.len() - 1], FRAC_PI_2, "up to the pole");
    let band =
        Development::integrated(&sphere, Box2::new(Vec2::new(0.0, 0.2), Vec2::new(TAU, 0.8))).expect("integrated");
    let vs = band.vs();
    assert!(vs[0] < 0.2 && vs[vs.len() - 1] > 0.8, "{vs:?}");
}

#[test]
fn a_development_reaches_a_side_that_is_one_point_along_either_parameter() {
    // A planar triangle as a bilinear patch whose side u = 0 is its corner at the origin, and the same with u and v
    // swapped: its development keeps the distances of its points, the side that is one point coming to one point.
    let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
    let (a, b) = (Vec3::new(1.0, -1.0, 0.0), Vec3::new(1.0, 1.0, 0.5));
    for (points, swapped) in [
        (vec![Vec3::ZERO, Vec3::ZERO, a, b], false),
        (vec![Vec3::ZERO, a, Vec3::ZERO, b], true),
    ] {
        let surface = Surface::Nurbs(Arc::new(
            NurbsSurface::new(linear.clone(), linear.clone(), points, Vec::new()).expect("a patch with a pole"),
        ));
        let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let d = Development::of(&surface, region, |_| true).expect("a plane is developable");
        let at = |u: f64, v: f64| if swapped { Vec2::new(v, u) } else { Vec2::new(u, v) };
        let pole = d.point(at(0.0, 0.2));
        assert!(
            d.point(at(0.0, 0.9)).coincides(pole, LINEAR_RESOLUTION),
            "swapped: {swapped}"
        );
        let places = [at(0.0, 0.5), at(1.0, 0.0), at(1.0, 1.0), at(0.5, 0.3), at(0.25, 0.8)];
        for p in &places {
            for q in &places {
                let (in_space, flat) = (
                    surface.eval(p.x, p.y).dist(surface.eval(q.x, q.y)),
                    (d.point(*p) - d.point(*q)).length(),
                );
                assert!(
                    (in_space - flat).abs() < LINEAR_RESOLUTION,
                    "{p:?} {q:?}: {in_space} {flat}"
                );
            }
        }
    }
}

#[test]
fn a_development_reaches_a_pole_whose_derivative_along_it_is_rounding() {
    // A planar triangle as a patch cubic in u with uneven knots and linear in v, whose side v = 0 is its corner c away
    // from the origin: along that side S_u is a sum of the basis derivatives times c that cancels only up to rounding,
    // as on a pole of a surface of revolution, so its direction says nothing there. The development keeps the
    // distances of the points of the triangle, the side v = 0 coming to one point.
    let cubic = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.37, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
    let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
    let on_plane = |x: f64, y: f64| Vec3::new(x, y, 0.1 * x + 0.2 * y);
    let (c, a, b) = (on_plane(0.3, 0.7), on_plane(2.1, -0.4), on_plane(1.7, 1.9));
    // Along u the far side runs from a to b, its control points at the Greville abscissae of the knots in u.
    let greville = [0.0, 0.37 / 3.0, 1.37 / 3.0, 2.37 / 3.0, 1.0];
    let points: Vec<Vec3> = greville.iter().flat_map(|&g| [c, a + (b - a) * g]).collect();
    let surface = Surface::Nurbs(Arc::new(
        NurbsSurface::new(cubic, linear, points, Vec::new()).expect("a patch with a pole"),
    ));
    assert!(
        surface.is_pole(Vec2::new(0.6, 0.0), LINEAR_RESOLUTION),
        "the side v = 0 is one point"
    );
    let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    let d = Development::of(&surface, region, |_| true).expect("a plane is developable");
    let pole = d.point(Vec2::new(0.1, 0.0));
    assert!(d.point(Vec2::new(0.8, 0.0)).coincides(pole, LINEAR_RESOLUTION));
    let places = [
        Vec2::new(0.5, 0.0),
        Vec2::new(0.0, 1.0),
        Vec2::new(1.0, 1.0),
        Vec2::new(0.3, 0.5),
        Vec2::new(0.8, 0.25),
    ];
    for p in &places {
        for q in &places {
            let (in_space, flat) = (
                surface.eval(p.x, p.y).dist(surface.eval(q.x, q.y)),
                (d.point(*p) - d.point(*q)).length(),
            );
            assert!(
                (in_space - flat).abs() < LINEAR_RESOLUTION,
                "{p:?} {q:?}: {in_space} {flat}"
            );
        }
    }
}

#[test]
fn the_parameters_of_a_point_are_found_back() {
    let region = Box2::new(Vec2::new(0.3, -1.0), Vec2::new(2.0, 2.5));
    let extruded = extrusion_of_an_oblique_circle();
    for surface in [cylinder(), cone(), Surface::Plane(Plane::new(frame())), extruded] {
        let d = Development::of(&surface, region, |_| true).expect("developable");
        for uv in samples(region, 5) {
            let p = d.point(uv);
            let back = d.parameters(p, uv + Vec2::new(0.05, -0.05)).expect("parameters");
            assert!(back.coincides(uv, 1e-7), "{uv:?}: {back:?}");
        }
    }
}

#[test]
fn the_parameters_on_a_cone_are_those_nearest_the_given_ones() {
    // A point of the development of a cone lies at the angles that differ by a full turn of the plane: 2π / sin α in
    // u. The one nearest the given parameters is taken.
    let d = Development::of(&cone(), Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)), |_| true).expect("a cone");
    let Development::Sector {
        rate: sin_half_angle, ..
    } = d
    else {
        panic!("a cone develops in closed form");
    };
    let uv = Vec2::new(0.5, 1.0);
    let p = d.point(uv);
    let far = uv + Vec2::new(TAU / sin_half_angle, 0.0);
    let back = d.parameters(p, far).expect("parameters");
    assert!(back.coincides(far, 1e-9), "{back:?}");
    assert_eq!(d.parameters(Vec2::ZERO, uv), None);
}

#[test]
fn going_around_a_cylinder_or_a_cone_moves_its_development() {
    let region = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(TAU, 1.0));
    for surface in [cylinder(), cone()] {
        let closed = Development::of(&surface, region, |_| true).expect("developable");
        let computed = Development::computed(&surface, region).expect("computed");
        let around = closed.period_motion(0, TAU).expect("closes in u");
        let computed_around = computed.period_motion(0, TAU).expect("the grid covers the period");
        for uv in samples(Box2::new(Vec2::new(0.0, -1.0), Vec2::new(1.0, 1.0)), 3) {
            let next = uv + Vec2::new(TAU, 0.0);
            assert!(around.apply(closed.point(uv)).coincides(closed.point(next), 1e-12));
            assert!(
                computed_around
                    .apply(computed.point(uv))
                    .coincides(computed.point(next), LINEAR_RESOLUTION)
            );
        }
        assert_eq!(closed.period_motion(1, TAU), None);
    }
    // Once around a cylinder of radius 3: a translation by 6π.
    let around = Development::of(&cylinder(), region, |_| true)
        .expect("a cylinder")
        .period_motion(0, TAU);
    assert!(
        around
            .expect("closes")
            .shift()
            .coincides(Vec2::new(6.0 * PI, 0.0), 1e-12)
    );
}

fn extrusion_of_an_oblique_circle() -> Surface {
    let circle = Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0);
    let direction = Vec3::new(0.3, 0.0, 1.0).normalized().expect("a direction");
    Surface::Extrusion(Arc::new(ExtrusionSurface::new(Curve::Circle(circle), direction)))
}

#[test]
fn an_extrusion_unrolls_with_its_true_lengths() {
    // An extrusion is developable: the computed development keeps the length of the profile's cross section and of
    // the direction. An extrusion of a circle along its axis is the cylinder.
    let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(FRAC_PI_2, 2.0));
    let surface = extrusion_of_an_oblique_circle();
    let d = Development::of(&surface, region, |_| true).expect("an extrusion is developable");
    assert!(!d.is_closed_form());
    // The distance in the plane between two points of one ruling is their distance in space.
    let (a, b) = (Vec2::new(0.4, 0.2), Vec2::new(0.4, 1.7));
    let flat = (d.point(a) - d.point(b)).length();
    let space = surface.eval(a.x, a.y).dist(surface.eval(b.x, b.y));
    assert!((flat - space).abs() < LINEAR_RESOLUTION, "{flat} {space}");
    let straight = Surface::Extrusion(Arc::new(ExtrusionSurface::new(
        Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            2.0,
        )),
        Vec3::Z,
    )));
    let along = Development::of(&straight, region, |_| true).expect("a cylinder");
    let cylinder = Development::cylinder(2.0);
    agree_up_to_a_motion(&cylinder, &along, region);
}

#[test]
fn a_bent_nurbs_patch_is_developable() {
    // Control points whose heights depend on one direction only: a general cylinder.
    let surface = patch(|i, _| [0.0, 1.5, -0.5, 0.8][i]);
    let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    let d = Development::of(&surface, region, |_| true).expect("a general cylinder is developable");
    assert!(!d.is_closed_form());
}

/// How near the cylinder of [`cylinder`] its NURBS of revolution lies in the test of many spans: its spline of the
/// circle then has spans of about 0.012, whose error in the derivative, about h³ / 24 times the radius, stays below the
/// 10⁻⁶ to which [`agree_up_to_a_motion`] compares Jacobians.
const MANY_SPANS_ACCURACY: f64 = 1e-9;

#[test]
fn a_surface_with_more_spans_than_the_finest_grid_has_cells_unrolls_as_its_closed_form() {
    // The cylinder of `cylinder` as a NURBS of revolution of its line at radius 3, u the angle within the accuracy and
    // v the height: its circle takes hundreds of spans, each narrower than the finest cell a smooth surface needs, so
    // the grid keeps them along u and is refined along v alone.
    let exact = cylinder();
    let line = crate::NurbsCurve::interpolating(
        &[-1.0, 2.5],
        &[exact.eval(0.0, -1.0), exact.eval(0.0, 2.5)],
        crate::CubicEnds::Open([None, None]),
    )
    .expect("a line");
    let surface = Surface::Nurbs(Arc::new(
        NurbsSurface::revolution(&line, &frame(), TAU, MANY_SPANS_ACCURACY).expect("a regular cylinder"),
    ));
    let region = Box2::new(Vec2::new(0.3, -1.0), Vec2::new(2.0, 2.5));
    for uv in samples(region, 6) {
        assert!(
            surface
                .eval(uv.x, uv.y)
                .coincides(exact.eval(uv.x, uv.y), MANY_SPANS_ACCURACY * 10.0),
            "{uv:?}"
        );
    }
    let spans = surface.spans(Box2::new(Vec2::ZERO, Vec2::new(TAU, 1.0))).0.len() - 1;
    assert!(spans > crate::DEVELOPMENT_MAX_CELLS, "{spans} spans around");
    let computed = Development::of(&surface, region, |_| true).expect("a cylinder is developable");
    assert!(!computed.is_closed_form());
    let closed = Development::of(&exact, region, |_| true).expect("a cylinder is developable");
    agree_up_to_a_motion(&closed, &computed, region);
}

#[test]
fn a_sphere_is_not_developable() {
    let sphere = Surface::Sphere(Sphere::new(frame(), 5.0));
    let region = Box2::new(Vec2::new(0.0, -0.5), Vec2::new(1.0, 0.5));
    match Development::of(&sphere, region, |_| true) {
        Err(DevelopmentError::NotDevelopable { deviation }) => assert!(deviation > LINEAR_RESOLUTION),
        other => panic!("a sphere is curved, got {other:?}"),
    }
}

#[test]
fn the_curvature_outside_the_piece_does_not_count() {
    // A patch flat over the first third of u and bumped beyond: developable over the flat part only.
    let surface = patch(|i, j| if i == 3 { [0.0, 0.4, 0.4, 0.0][j] } else { 0.0 });
    let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    assert!(matches!(
        Development::of(&surface, region, |_| true),
        Err(DevelopmentError::NotDevelopable { .. })
    ));
    // Bézier basis: the last row of control points acts as u³, below 10⁻⁵ of its height for u < 0.02. A Face over
    // that strip has it as its box, and the nodes beyond the strip do not count.
    let strip = Box2::new(Vec2::ZERO, Vec2::new(0.02, 1.0));
    let flat = Development::of(&surface, strip, |uv| uv.x <= 0.02);
    assert!(flat.is_ok(), "{flat:?}");
}

#[test]
fn the_rule_flips_at_the_linear_resolution() {
    // A bump of height ε has a Gaussian curvature of the order ε², and so a change of lengths of that order: the
    // heights that put it at half and at twice the linear resolution are found from one measurement at a large bump.
    let bump = |e: f64| patch(move |i, j| e * [0.0, 1.0, 1.0, 0.0][i] * [0.0, 1.0, 1.0, 0.0][j]);
    let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    let measured = |e: f64| match Development::of(&bump(e), region, |_| true) {
        Err(DevelopmentError::NotDevelopable { deviation }) => deviation,
        Ok(_) => 0.0,
        Err(e) => panic!("{e:?}"),
    };
    let e0 = 0.05;
    let d0 = measured(e0);
    assert!(d0 > LINEAR_RESOLUTION, "{d0}");
    let below = e0 * sqrt(0.5 * LINEAR_RESOLUTION / d0);
    let above = e0 * sqrt(2.0 * LINEAR_RESOLUTION / d0);
    assert!(Development::of(&bump(below), region, |_| true).is_ok());
    assert!(matches!(
        Development::of(&bump(above), region, |_| true),
        Err(DevelopmentError::NotDevelopable { .. })
    ));
}

/// Whether `surface` is developable over `region` by the one rule of [`Development::of`]: a development, or
/// [`DevelopmentError::NotDevelopable`]; any other error fails the test.
fn developable(surface: &Surface, region: Box2) -> bool {
    match Development::of(surface, region, |_| true) {
        Ok(_) => true,
        Err(DevelopmentError::NotDevelopable { deviation }) => {
            assert!(deviation > LINEAR_RESOLUTION, "{deviation}");
            false
        }
        Err(e) => panic!("{e:?}"),
    }
}

/// The circle of radius `radius` about z at the height `height`, starting on +x.
fn circle_at(height: f64, radius: f64) -> Curve {
    Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Z, Vec3::X).expect("a frame"),
        radius,
    ))
}

#[test]
fn an_offset_surface_is_developable_where_its_base_is() {
    // The offset of a circle extruded along z is a cylinder of the larger radius; the offset of a bumped patch is
    // curved as the patch is.
    let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(circle_at(0.0, 2.0), Vec3::Z)));
    let wider = Surface::Offset(Arc::new(
        OffsetSurface::on(extrusion, 0.5).expect("an extrusion carries an offset"),
    ));
    let region = Box2::new(Vec2::ZERO, Vec2::new(FRAC_PI_2, 2.0));
    assert!(developable(&wider, region));
    let bumped = patch(|i, j| 0.05 * [0.0, 1.0, 1.0, 0.0][i] * [0.0, 1.0, 1.0, 0.0][j]);
    let lifted = Surface::Offset(Arc::new(
        OffsetSurface::on(bumped, 0.1).expect("a patch carries an offset"),
    ));
    assert!(!developable(&lifted, Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))));
}

#[test]
fn a_straight_surface_is_developable_beside_a_developable_base() {
    // A parabola extruded along z, running straight on beyond u = 0.75 along its tangent planes: developable across
    // the end of its box. Beside a bumped patch, over the box, it is the patch, curved.
    let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
    let points = vec![
        Vec3::new(-1.0, 1.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
    ];
    let profile = Curve::Nurbs(Arc::new(NurbsCurve::new(knots, points, Vec::new()).expect("regular")));
    let base = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
    let over = Box2::new(Vec2::new(0.25, 0.0), Vec2::new(0.75, 1.0));
    let straight = Surface::Straight(Arc::new(
        StraightSurface::beside(base, over).expect("an extrusion runs on"),
    ));
    assert!(developable(
        &straight,
        Box2::new(Vec2::new(0.5, 0.0), Vec2::new(1.0, 1.0))
    ));
    let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    let bumped = patch(|i, j| 0.05 * [0.0, 1.0, 1.0, 0.0][i] * [0.0, 1.0, 1.0, 0.0][j]);
    let beside = Surface::Straight(Arc::new(
        StraightSurface::beside(bumped, unit).expect("a patch runs on"),
    ));
    assert!(!developable(&beside, unit));
}

#[test]
fn a_sweep_is_developable_without_twist_and_not_with_it() {
    // A segment swept up along z: without twist a plane strip, with a quarter turn per unit a helicoid.
    let profile = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    let region = Box2::new(Vec2::new(0.5, 0.0), Vec2::new(1.5, 1.0));
    let sweep = |rate: f64| {
        Surface::Sweep(Arc::new(SweepSurface::new(
            profile.clone(),
            spine.clone(),
            Vec3::Y,
            0.0,
            Twist::Rate(rate),
        )))
    };
    assert!(developable(&sweep(0.0), region));
    assert!(!developable(&sweep(FRAC_PI_2), region));
}

#[test]
fn a_loft_is_developable_between_two_circles_about_one_axis_and_not_between_skew_segments() {
    // Two circles about z, of radius 2 at the height 0 and 3 at the height 2, at equal angles: a frustum of a cone.
    // Two skew segments: a hyperbolic paraboloid.
    let map = SectionMap::Affine {
        t_start: 0.0,
        t_end: TAU,
    };
    let frustum = Surface::Loft(Arc::new(LoftSurface::new(
        vec![
            LoftSection::new(circle_at(0.0, 2.0), map),
            LoftSection::new(circle_at(2.0, 3.0), map),
        ],
        LoftBlend::new(&[0.0, 1.0]),
    )));
    assert!(developable(
        &frustum,
        Box2::new(Vec2::new(0.2, 0.0), Vec2::new(0.6, 1.0))
    ));
    let unit = SectionMap::Affine {
        t_start: 0.0,
        t_end: 1.0,
    };
    let saddle = Surface::Loft(Arc::new(LoftSurface::new(
        vec![
            LoftSection::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), unit),
            LoftSection::new(Curve::Line(Line::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Y)), unit),
        ],
        LoftBlend::new(&[0.0, 1.0]),
    )));
    assert!(!developable(&saddle, Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))));
}

/// Checks that `image` with (scale, shift) is the image of `curve` under `development`, at points of [t0, t1].
fn is_developed(development: &Development, curve: &PCurve, image: &(PCurve, f64, f64), t0: f64, t1: f64) {
    let (c, scale, shift) = image;
    assert!(*scale > 0.0);
    for i in 0..=20 {
        let t = t0 + (t1 - t0) * i as f64 / 20.0;
        let want = development.point(curve.eval(t));
        assert!((c.eval(scale * t + shift) - want).length() < 1e-12, "at {t}");
    }
}

#[test]
fn the_image_of_a_curve_is_exact_where_a_kind_represents_it() {
    let line = |o: Vec2, d: Vec2| PCurve::Line2(Line2::new(o, d));
    let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(0.5, 1.0), Vec2::X, Vec2::Y), 0.3));
    let cylinder = Development::cylinder(2.0);
    for curve in [
        line(Vec2::ZERO, Vec2::new(1.0, 0.0)),
        line(Vec2::new(0.2, 0.1), Vec2::new(0.4, 1.0)),
        circle.clone(),
    ] {
        let image = cylinder.image(&curve).expect("an affine development has every image");
        is_developed(&cylinder, &curve, &image, -1.0, 2.0);
    }
    assert!(matches!(
        cylinder.image(&circle).expect("an image").0,
        PCurve::Ellipse2(_)
    ));
    let plane = Development::Plane;
    assert!(matches!(plane.image(&circle).expect("an image").0, PCurve::Circle2(_)));
    // On a cone: a generator to a line through the apex, a parallel to an arc about it, either way round; an oblique
    // line has no exact image.
    let cone = Development::cone(1.0, 0.4);
    let generator = line(Vec2::new(0.7, 0.2), Vec2::new(0.0, 1.5));
    let image = cone.image(&generator).expect("a generator is a line");
    is_developed(&cone, &generator, &image, 0.0, 1.0);
    assert!(matches!(image.0, PCurve::Line2(_)));
    for d in [1.0, -2.0] {
        let parallel = line(Vec2::new(0.3, 0.5), Vec2::new(d, 0.0));
        let image = cone.image(&parallel).expect("a parallel is an arc");
        assert!(matches!(image.0, PCurve::Circle2(_)));
        is_developed(&cone, &parallel, &image, -1.0, 2.0);
    }
    assert!(cone.image(&line(Vec2::ZERO, Vec2::new(1.0, 1.0))).is_none());
    assert!(cone.image(&circle).is_none());
    // A parallel at the apex is a point.
    assert!(cone.image(&line(Vec2::new(0.0, -2.5), Vec2::X)).is_none());
    let computed =
        Development::computed(&cylinder_surface(), Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))).expect("computed");
    assert!(computed.image(&line(Vec2::ZERO, Vec2::X)).is_none());
}

/// Checks that `found` = (curve, scale, shift) is the preimage of `flat` under `development` at points of [t0, t1].
fn is_preimage(development: &Development, flat: &PCurve, found: &(PCurve, f64, f64), t0: f64, t1: f64) {
    let (uv, scale, shift) = found;
    for i in 0..=8 {
        let t = t0 + (t1 - t0) * f64::from(i) / 8.0;
        let image = development.point(uv.eval(scale * t + shift));
        assert!(
            image.coincides(flat.eval(t), 1e-12),
            "at {t}: {image:?} against {:?}",
            flat.eval(t)
        );
    }
}

#[test]
fn the_preimage_of_a_curve_of_the_flat_is_exact_where_a_kind_represents_it_and_undoes_the_image() {
    let line = |o: Vec2, d: Vec2| PCurve::Line2(Line2::new(o, d));
    let frame = Frame2::new(Vec2::new(0.5, 1.0), Vec2::new(0.6, 0.8), Vec2::new(-0.8, 0.6));
    let flat_circle = PCurve::Circle2(Circle2::new(frame, 0.3));
    // The plane and the cylinder invert every curve; the preimage of the image is the curve.
    for development in [Development::Plane, Development::cylinder(2.0)] {
        for curve in [line(Vec2::new(0.2, 0.1), Vec2::new(0.4, 1.0)), flat_circle.clone()] {
            let found = development.preimage(&curve, (-1.0, 2.0), Vec2::ZERO).expect("affine");
            is_preimage(&development, &curve, &found, -1.0, 2.0);
            let (image, scale, shift) = development.image(&found.0).expect("affine");
            for t in [-1.0, 0.5, 2.0] {
                let s = found.1 * t + found.2;
                assert!(image.eval(scale * s + shift).coincides(curve.eval(t), 1e-12));
            }
        }
    }
    // On a cone: a line through the apex is a generator on either side of it, running out or in; an arc about the
    // apex a parallel, either way round; the u of the middle is the one nearest `near`.
    let cone = Development::cone(1.0, 0.4);
    for (o, d) in [
        (Vec2::new(3.0, 1.0), Vec2::new(1.5, 0.5)),
        (Vec2::new(-3.0, 1.0), Vec2::new(1.5, -0.5)),
    ] {
        let ray = line(o, d);
        let found = cone.preimage(&ray, (0.0, 1.0), Vec2::ZERO).expect("a generator");
        is_preimage(&cone, &ray, &found, 0.0, 1.0);
        let PCurve::Line2(g) = &found.0 else { panic!("a line") };
        assert_eq!(g.direction().x, 0.0, "no step in u");
    }
    for y in [Vec2::Y, -Vec2::Y] {
        let arc = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, y), 3.0));
        for near in [Vec2::ZERO, Vec2::new(16.0, 0.0)] {
            let found = cone.preimage(&arc, (0.5, 2.0), near).expect("a parallel");
            is_preimage(&cone, &arc, &found, 0.5, 2.0);
            let u = found.0.eval(found.1 * 1.25 + found.2).x;
            assert!((u - near.x).abs() <= std::f64::consts::PI / 0.4, "{u} near {near:?}");
        }
    }
    // A line off the apex by more than the resolution, an arc about another point and a line through the apex over
    // its range have none; a line off it by less than the resolution is the generator within it.
    assert!(
        cone.preimage(&line(Vec2::new(3.0, 1.0), Vec2::new(0.0, 1.0)), (0.0, 1.0), Vec2::ZERO)
            .is_none()
    );
    assert!(cone.preimage(&flat_circle, (0.0, 1.0), Vec2::ZERO).is_none());
    assert!(
        cone.preimage(&line(Vec2::new(-1.0, 0.0), Vec2::X), (0.0, 2.0), Vec2::ZERO)
            .is_none()
    );
    let near_apex = line(Vec2::new(3.0, 1.0 + 1e-7), Vec2::new(3.0, 1.0));
    let found = cone
        .preimage(&near_apex, (0.0, 1.0), Vec2::ZERO)
        .expect("a generator within the resolution");
    for t in [0.0, 1.0] {
        let image = cone.point(found.0.eval(found.1 * t + found.2));
        assert!(image.coincides(near_apex.eval(t), LINEAR_RESOLUTION));
    }
    let computed =
        Development::computed(&cylinder_surface(), Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))).expect("computed");
    assert!(
        computed
            .preimage(&line(Vec2::ZERO, Vec2::X), (0.0, 1.0), Vec2::ZERO)
            .is_none()
    );
}

fn cylinder_surface() -> Surface {
    cylinder()
}

#[test]
fn a_development_covers_the_plane_and_the_cylinder_everywhere_a_cone_beyond_its_apex_and_a_computed_one_its_grid() {
    let far = Vec2::new(1e3, -1e3);
    assert!(Development::Plane.covers(far));
    assert!(Development::cylinder(3.0).covers(far));
    // The apex of a cone of radius 2 and sine 0.5 lies at v = −4: covered only beyond it, by more than the resolution.
    let cone = Development::cone(2.0, 0.5);
    assert!(cone.covers(Vec2::new(7.0, -4.0 + 10.0 * LINEAR_RESOLUTION)));
    assert!(
        !cone.covers(Vec2::new(7.0, -4.0 + 0.5 * LINEAR_RESOLUTION)),
        "within the resolution of the apex"
    );
    assert!(!cone.covers(Vec2::new(7.0, -5.0)), "past the apex");
    // A computed one covers its grid: over a region a period wide, around the cylinder in every copy, along its axis
    // only near the region; over a narrower one, near the region in both directions.
    let around = Development::computed(&cylinder(), Box2::new(Vec2::ZERO, Vec2::new(TAU, 1.0))).expect("computed");
    assert!(around.covers(Vec2::new(0.5, 0.5)));
    assert!(around.covers(Vec2::new(0.5 + 2.0 * TAU, 0.5)), "two turns on");
    assert!(
        !around.covers(Vec2::new(0.5, 30.0)),
        "far beyond the grid along the axis"
    );
    let patch = Development::computed(&cylinder(), Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))).expect("computed");
    assert!(patch.covers(Vec2::new(0.5, 0.5)));
    assert!(!patch.covers(Vec2::new(0.5 + 2.0 * TAU, 0.5)), "no copies of a patch");
}

/// The strip and the sectors of a torus: meridians of the length 3 per unit of v, about the parameters (0.4, −0.2), the
/// parallels straight, on circles with a positive rate and on circles with a negative one, whose distances are
/// negative.
fn torus_maps() -> [Development; 3] {
    let origin = Vec2::new(0.4, -0.2);
    [
        Development::Strip {
            radius: 5.0,
            scale: 3.0,
            origin,
            closes_v: true,
        },
        Development::Sector {
            distance: 9.0,
            rate: 0.6,
            scale: 3.0,
            origin,
        },
        Development::Sector {
            distance: -9.0,
            rate: -0.6,
            scale: 3.0,
            origin,
        },
    ]
}

/// The region of the tests of [`torus_maps`], on which every parallel of the sectors has a length.
fn torus_region() -> Box2 {
    Box2::new(Vec2::new(-0.5, -1.0), Vec2::new(1.2, 1.0))
}

#[test]
fn the_maps_by_meridians_have_the_lengths_and_derivatives_they_say_and_invert() {
    // At each of the three: a step along v is 3 long, a step along u as long as the parallel (the radius of the strip,
    // |distance + 3 (v − v₀)| · |rate| on a sector), the derivatives are those of the point, the orientation is kept,
    // and a point is found again.
    let h = 1e-6;
    for map in torus_maps() {
        for uv in samples(torus_region(), 4) {
            assert!(map.covers(uv));
            let [ju, jv] = map.jacobian(uv);
            assert!((jv.length() - 3.0).abs() < 1e-12, "{map:?} {uv:?}");
            let parallel = match &map {
                Development::Sector {
                    distance, rate, origin, ..
                } => ((distance + 3.0 * (uv.y - origin.y)) * rate).abs(),
                _ => 5.0,
            };
            assert!(
                (ju.length() - parallel).abs() < 1e-12,
                "{map:?} {uv:?}: {}",
                ju.length()
            );
            assert!(ju.cross(jv) > 0.0, "{map:?} {uv:?}");
            let du = (map.point(uv + Vec2::new(h, 0.0)) - map.point(uv - Vec2::new(h, 0.0))) * (0.5 / h);
            let dv = (map.point(uv + Vec2::new(0.0, h)) - map.point(uv - Vec2::new(0.0, h))) * (0.5 / h);
            assert!(du.coincides(ju, 1e-6) && dv.coincides(jv, 1e-6), "{map:?} {uv:?}");
            let [by_uu, by_uv, by_vv] = map.second_derivatives(uv);
            let along_u =
                (map.jacobian(uv + Vec2::new(h, 0.0))[0] - map.jacobian(uv - Vec2::new(h, 0.0))[0]) * (0.5 / h);
            let along_v =
                (map.jacobian(uv + Vec2::new(0.0, h))[0] - map.jacobian(uv - Vec2::new(0.0, h))[0]) * (0.5 / h);
            assert!(
                along_u.coincides(by_uu, 1e-5) && along_v.coincides(by_uv, 1e-5),
                "{map:?} {uv:?}"
            );
            assert_eq!(by_vv, Vec2::ZERO);
            let back = map
                .parameters(map.point(uv), uv + Vec2::new(0.1, -0.1))
                .expect("parameters");
            assert!(back.coincides(uv, 1e-9), "{map:?} {uv:?}: {back:?}");
        }
    }
}

#[test]
fn going_around_a_map_by_meridians_moves_it_along_u_and_along_v_where_a_strip_closes() {
    for map in torus_maps() {
        let around = map.period_motion(0, TAU).expect("a torus closes along u");
        for uv in samples(torus_region(), 3) {
            assert!(
                around
                    .apply(map.point(uv))
                    .coincides(map.point(uv + Vec2::new(TAU, 0.0)), 1e-9),
                "{map:?} {uv:?}"
            );
        }
        match map {
            Development::Strip { .. } => {
                let tube = map.period_motion(1, TAU).expect("a strip that closes along v");
                for uv in samples(torus_region(), 3) {
                    assert!(
                        tube.apply(map.point(uv))
                            .coincides(map.point(uv + Vec2::new(0.0, TAU)), 1e-9)
                    );
                }
            }
            _ => assert_eq!(map.period_motion(1, TAU), None),
        }
    }
    // A cylinder closes along u only.
    assert_eq!(Development::cylinder(2.0).period_motion(1, TAU), None);
}

#[test]
fn the_images_and_preimages_of_a_map_by_meridians_are_exact_as_on_a_cone() {
    let line = |o: Vec2, d: Vec2| PCurve::Line2(Line2::new(o, d));
    for map in torus_maps() {
        // A meridian goes to a line, a parallel to a line or an arc, either way round; the preimage of each image is the
        // curve again.
        for curve in [
            line(Vec2::new(0.7, -0.6), Vec2::new(0.0, 1.5)),
            line(Vec2::new(0.3, 0.5), Vec2::new(1.0, 0.0)),
            line(Vec2::new(0.9, -0.5), Vec2::new(-2.0, 0.0)),
        ] {
            let (image, scale, shift) = map.image(&curve).expect("exact");
            is_developed(&map, &curve, &(image.clone(), scale, shift), 0.0, 0.7);
            let range = (shift, 0.7 * scale + shift);
            let (back, rate, from) = map.preimage(&image, range, curve.eval(0.35)).expect("a preimage");
            for k in 0..=4 {
                let t = 0.7 * f64::from(k) / 4.0;
                let uv = back.eval(rate * (scale * t + shift) + from);
                assert!(uv.coincides(curve.eval(t), 1e-9), "{map:?} {curve:?} at {t}: {uv:?}");
            }
        }
    }
    // An oblique line has an exact image on the strip only.
    let oblique = line(Vec2::ZERO, Vec2::new(1.0, 1.0));
    let [strip, positive, negative] = torus_maps();
    assert!(strip.image(&oblique).is_some());
    assert!(positive.image(&oblique).is_none() && negative.image(&oblique).is_none());
}
