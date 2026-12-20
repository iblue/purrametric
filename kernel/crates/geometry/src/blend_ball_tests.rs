//! Tests of the ball that stands still: the collapse of an offset, the crossing of a half plane with a circle and the
//! edge in a half plane.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, PI, TAU};
use std::sync::Arc;

use pm_numerics::{Vec2, Vec3, cos, sin, sqrt};

use crate::approximation_tests::{circle, twisted_ring};
use crate::blend::ON_AXIS;
use crate::blend_ball::{
    StandingBall, Touch, angle_about, circle_across, crossed_once, edge_in_half_plane, meridian_crossing, touch_at_foot,
};
use crate::test_support::blend_fixtures::support;
use crate::test_support::plane;
use crate::{
    Circle, Cone, Curve, CurveEval, Cylinder, Ellipse, Frame, Line, NormalSide, Sphere, SupportFoot, Surface,
    SurfaceEval, Torus,
};

fn z_frame(origin: Vec3) -> Frame {
    Frame::new(origin, Vec3::Z, Vec3::X).expect("a frame")
}

#[test]
fn the_offset_of_a_cylinder_by_its_radius_collapses_to_its_axis_within_half_the_resolution() {
    let wall = Surface::Cylinder(Cylinder::new(z_frame(Vec3::new(1.0, 2.0, 0.0)), 7.5));
    let Some((Curve::Line(axis), along)) = wall.offset_spine(7.5) else {
        panic!("a cylinder collapses to its axis, got {:?}", wall.offset_spine(7.5))
    };
    assert_eq!(along, 1, "v runs along the axis");
    assert!(
        axis.eval(3.0).dist(Vec3::new(1.0, 2.0, 3.0)) < 1e-12,
        "the parameter of the axis is v"
    );
    // The centres of balls a little smaller go around the axis at the difference: a point while that circle is no
    // wider than the linear resolution.
    assert!(wall.offset_spine(7.5 - 0.9 * ON_AXIS).is_some());
    assert!(wall.offset_spine(7.5 + 0.9 * ON_AXIS).is_some());
    assert!(wall.offset_spine(7.5 - 1.1 * ON_AXIS).is_none());
    assert!(wall.offset_spine(7.5 + 1.1 * ON_AXIS).is_none());
}

#[test]
fn the_offset_of_a_torus_by_its_minor_radius_collapses_to_its_middle_circle() {
    let ring = Surface::Torus(Torus::new(z_frame(Vec3::ZERO), 30.0, 7.5));
    let Some((Curve::Circle(middle), along)) = ring.offset_spine(7.5) else {
        panic!(
            "a torus collapses to its middle circle, got {:?}",
            ring.offset_spine(7.5)
        )
    };
    assert_eq!(along, 0, "u runs about the axis");
    assert!(middle.radius() == 30.0);
    assert!(
        Curve::Circle(middle).eval(FRAC_PI_2).dist(Vec3::new(0.0, 30.0, 0.0)) < 1e-12,
        "at the u of the torus"
    );
    assert!(
        ring.offset_spine(30.0).is_none(),
        "the major radius is no radius of a ball on it"
    );
    // The tube of a lemon has its centres beyond the axis: at u the point of the circle of |R| at u + π.
    let lemon = Surface::Torus(Torus::new(z_frame(Vec3::ZERO), -2.0, 5.0));
    let Some((spine, 0)) = lemon.offset_spine(5.0) else {
        panic!("a lemon collapses to the circle of the centres of its tube")
    };
    assert!(spine.eval(FRAC_PI_2).dist(Vec3::new(0.0, -2.0, 0.0)) < 1e-12);
}

#[test]
fn the_offset_of_a_pipe_collapses_to_its_spine_and_that_of_another_sweep_does_not() {
    // The circle of radius 1 across the circle of radius 5 at its start, swept around it: a pipe, twisted or not.
    let pipe = Surface::Sweep(Arc::new(twisted_ring()));
    let Some((spine, along)) = pipe.offset_spine(1.0) else {
        panic!("a pipe collapses to its spine")
    };
    assert_eq!(along, 1, "v runs along the spine");
    assert!(spine.eval(FRAC_PI_2).dist(Vec3::new(0.0, 5.0, 0.0)) < 1e-12);
    assert!(pipe.offset_spine(1.1).is_none(), "another radius");
    // The same circle off the spine, or tilted against it, sweeps no pipe.
    let off = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(5.5, 0.0, 0.0), Vec3::Y, Vec3::X).expect("a frame"),
        1.0,
    ));
    let beside = crate::SweepSurface::new(off, circle(0.0, 5.0), Vec3::Z, 0.0, crate::Twist::Rate(0.0));
    assert!(Surface::Sweep(Arc::new(beside)).offset_spine(1.0).is_none());
    let tilted = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(5.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 1.0), Vec3::X).expect("a frame"),
        1.0,
    ));
    let oblique = crate::SweepSurface::new(tilted, circle(0.0, 5.0), Vec3::Z, 0.0, crate::Twist::Rate(0.0));
    assert!(Surface::Sweep(Arc::new(oblique)).offset_spine(1.0).is_none());
}

#[test]
fn the_offset_of_a_plane_or_a_sphere_collapses_to_no_curve() {
    assert!(plane(Vec3::ZERO, Vec3::Z).offset_spine(1.0).is_none());
    let ball = Surface::Sphere(Sphere::new(z_frame(Vec3::ZERO), 2.0));
    assert!(
        ball.offset_spine(2.0).is_none(),
        "the offset of a sphere by its radius is a point"
    );
}

#[test]
fn a_half_plane_about_the_axis_of_a_sphere_crosses_a_tilted_great_circle_on_it() {
    let (centre, radius) = (Vec3::new(1.0, -2.0, 3.0), 2.0);
    // The great circle across the direction tilted by 60° from the axis z.
    let normal = Vec3::new(sin(FRAC_PI_3), 0.0, cos(FRAC_PI_3));
    let tilted = Circle::new(Frame::new(centre, normal, Vec3::Y).expect("a frame"), radius);
    assert!(
        crossed_once(&tilted, centre, Vec3::Z, radius),
        "the poles lie on both sides of its plane"
    );
    for angle in [0.0, 1.0, 2.5, 4.0] {
        let radial = Vec3::new(cos(angle), sin(angle), 0.0);
        let p = meridian_crossing(&tilted, centre, Vec3::Z, radial, radius);
        assert!((p.dist(centre) - radius).abs() < 1e-12, "on the sphere at {angle}");
        assert!((p - centre).dot(normal).abs() < 1e-12, "on the circle at {angle}");
        let q = p - centre;
        assert!(
            q.dot(Vec3::Z.cross(radial)).abs() < 1e-12,
            "in the plane of the meridian at {angle}"
        );
        assert!(q.dot(radial) > 0.0, "in its half plane at {angle}");
    }
    // A circle about the axis is crossed by every meridian, at its own height.
    let about = Circle::new(z_frame(centre + Vec3::Z), sqrt(3.0));
    assert!(crossed_once(&about, centre, Vec3::Z, radius));
    let p = meridian_crossing(&about, centre, Vec3::Z, Vec3::Y, radius);
    assert!(p.dist(centre + Vec3::new(0.0, sqrt(3.0), 1.0)) < 1e-12);
    // A great circle through the poles is crossed by two meridians only, and a small circle that keeps off both poles,
    // 10° about the point at the latitude 45°, by none or by two.
    let through = Circle::new(Frame::new(centre, Vec3::Y, Vec3::X).expect("a frame"), radius);
    assert!(!crossed_once(&through, centre, Vec3::Z, radius));
    let d = Vec3::new(cos(PI / 4.0), 0.0, sin(PI / 4.0));
    let spread = PI / 18.0;
    let small = Circle::new(
        Frame::new(centre + d * (radius * cos(spread)), d, Vec3::Y).expect("a frame"),
        radius * sin(spread),
    );
    assert!(!crossed_once(&small, centre, Vec3::Z, radius));
}

#[test]
fn the_edge_in_a_half_plane_is_found_from_any_start_on_its_turn() {
    // An ellipse about (0.5, 0, 0), tilted out of the plane across z, winds once about z through the origin.
    let frame = Frame::new(Vec3::new(0.5, 0.0, 1.0), Vec3::new(0.0, -0.3, 1.0), Vec3::X).expect("a frame");
    let edge = Curve::Ellipse(Ellipse::new(frame, 4.0, 2.0));
    let axis = z_frame(Vec3::ZERO);
    for u in [0.0, 0.7, PI, 5.5] {
        for near in [0.0, 2.0, u] {
            let t = edge_in_half_plane(&edge, &axis, u, near);
            let off = angle_about(&axis, edge.eval(t)) - u;
            let off = off - TAU * (off / TAU).round();
            assert!(off.abs() < 1e-12, "at {u} from {near}: {off}");
        }
    }
}

#[test]
fn a_touch_has_a_point_only_where_it_is_one() {
    let p = Vec3::new(1.0, 2.0, 3.0);
    assert_eq!(Touch::Point(p).point(), Some(p));
    assert_eq!(Touch::Circle(Circle::new(z_frame(p), 1.0)).point(), None);
}

#[test]
fn the_circle_across_a_path_is_about_a_centre_on_it_within_half_the_resolution() {
    let axis = Curve::Line(Line::new(Vec3::new(1.0, 2.0, 0.0), Vec3::Z));
    let centre = Vec3::new(1.0, 2.0, 3.0);
    let circle = circle_across(&axis, 3.0, centre, 7.5).expect("the centre lies on the axis");
    assert!(circle.frame().origin().dist(centre) < 1e-15 && circle.frame().z().dist(Vec3::Z) < 1e-15);
    assert_eq!(circle.radius(), 7.5);
    // Every point of it is a foot of the centre on the cylinder whose offset collapses to the axis.
    let wall = Surface::Cylinder(Cylinder::new(z_frame(Vec3::new(1.0, 2.0, 0.0)), 7.5));
    for t in [0.0, 1.0, 2.5, 4.0] {
        let p = circle.eval(t);
        let uv = wall.uv_of(p, Vec2::ZERO).expect("on the cylinder");
        assert!(wall.eval(uv.x, uv.y).dist(p) < 1e-12 && wall.normal(uv.x, uv.y).cross(p - centre).length() < 1e-12);
    }
    let beside = |off: f64| circle_across(&axis, 3.0, centre + Vec3::X * off, 7.5);
    assert!(beside(0.9 * ON_AXIS).is_some() && beside(1.1 * ON_AXIS).is_none());
    // About the middle circle of a torus the axis of the circle is the tangent of that circle.
    let middle = Curve::Circle(Circle::new(z_frame(Vec3::ZERO), 30.0));
    let across = circle_across(&middle, FRAC_PI_2, Vec3::new(0.0, 30.0, 0.0), 7.5).expect("on the middle circle");
    assert!(across.frame().z().cross(Vec3::X).length() < 1e-15);
}

#[test]
fn a_cylinder_a_cone_and_a_torus_turn_about_their_axes_and_no_other_surface_has_one() {
    let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 0.6, 0.8), Vec3::X).expect("a frame");
    let surfaces = [
        Surface::Cylinder(Cylinder::new(frame, 5.0)),
        Surface::Cone(Cone::new(frame, 5.0, 0.4)),
        Surface::Torus(Torus::new(frame, 20.0, 5.0)),
    ];
    for surface in &surfaces {
        let axis = surface.revolution_axis().expect("an axis");
        assert!(axis.origin().dist(frame.origin()) < 1e-15 && axis.direction().dist(frame.z()) < 1e-15);
    }
    assert!(plane(Vec3::ZERO, Vec3::Z).revolution_axis().is_none());
    assert!(Surface::Sphere(Sphere::new(frame, 5.0)).revolution_axis().is_none());
}

/// The point `point` of `surface` as the foot of `centre`, with the unit direction towards the centre.
fn foot_at(surface: &Surface, point: Vec3, centre: Vec3) -> SupportFoot {
    SupportFoot {
        distance: centre.dist(point),
        towards_centre: (centre - point).normalized().expect("the centre lies off the surface"),
        point,
        uv: surface
            .uv_of(point, Vec2::ZERO)
            .expect("a point of an analytic surface"),
    }
}

/// The foot of `centre` on `surface`, sought from `near`.
fn foot_of(surface: &Surface, centre: Vec3, near: Vec2) -> SupportFoot {
    let region = surface.held_at_ends(pm_numerics::Box2::unbounded());
    let uv = surface.foot(centre, near, region, 1e-12).expect("a foot");
    foot_at(surface, surface.eval(uv.x, uv.y), centre)
}

#[test]
fn a_ball_touches_a_surface_of_revolution_about_an_axis_through_its_centre_in_a_circle() {
    // The ball of radius 10 in a cone of half angle 45° that opens downwards from its apex 10√2 above the centre.
    let centre = Vec3::new(0.0, 0.0, 60.0);
    let apex = centre + Vec3::Z * (10.0 * sqrt(2.0));
    let cone = Surface::Cone(Cone::new(
        Frame::new(apex, -Vec3::Z, Vec3::X).expect("a frame"),
        0.0,
        PI / 4.0,
    ));
    // Its foot on the generator over x, where the circle of latitude of radius 10 / √2 passes.
    let foot = foot_at(&cone, centre + Vec3::new(1.0, 0.0, 1.0) * (10.0 / sqrt(2.0)), centre);
    assert!((foot.distance - 10.0).abs() < 1e-12);
    let Some(Touch::Circle(circle)) = touch_at_foot(&cone, &foot, centre, 10.0) else {
        panic!("a circle, got {:?}", touch_at_foot(&cone, &foot, centre, 10.0))
    };
    // Against the general rule: every point of the circle is a foot of the centre, 10 away along the normal.
    assert!((circle.radius() - 10.0 / sqrt(2.0)).abs() < 1e-9);
    for t in [0.0, 1.0, 2.5, 4.0, 5.5] {
        let p = circle.eval(t);
        let uv = cone.uv_of(p, Vec2::new(t, 5.0)).expect("on the cone");
        assert!(cone.eval(uv.x, uv.y).dist(p) < 1e-9, "on the cone at {t}");
        assert!((p.dist(centre) - 10.0).abs() < 1e-9, "on the ball at {t}");
        assert!(
            cone.normal(uv.x, uv.y).cross(p - centre).length() < 1e-9,
            "along the normal at {t}"
        );
    }
    // Off the axis by more than half the resolution the foot is single, and the cone bends less than the ball there.
    let beside = centre + Vec3::X * 0.5;
    let foot = foot_of(&cone, beside, Vec2::new(0.0, 10.0));
    assert!(
        (foot.point - beside).dot(Vec3::X) > 0.0,
        "on the side of the generator over x"
    );
    assert_eq!(
        touch_at_foot(&cone, &foot, beside, foot.distance),
        Some(Touch::Point(foot.point))
    );
}

#[test]
fn a_ball_touches_a_surface_in_its_foot_alone_only_where_the_surface_bends_less_than_the_ball() {
    // A plane does not bend: the foot.
    let floor = plane(Vec3::ZERO, Vec3::Z);
    let centre = Vec3::new(1.0, 2.0, 5.0);
    let foot = foot_at(&floor, Vec3::new(1.0, 2.0, 0.0), centre);
    assert_eq!(
        touch_at_foot(&floor, &foot, centre, 5.0),
        Some(Touch::Point(foot.point))
    );
    // Inside a sphere of a larger radius, off its centre: the foot.
    let shell = Surface::Sphere(Sphere::new(z_frame(Vec3::ZERO), 20.0));
    let inside = Vec3::new(3.0, 0.0, 4.0);
    let foot = foot_at(&shell, Vec3::new(12.0, 0.0, 16.0), inside);
    assert_eq!(
        touch_at_foot(&shell, &foot, inside, 15.0),
        Some(Touch::Point(foot.point))
    );
    // About a point of the middle circle of a torus with its minor radius the ball touches along the cross circle,
    // which the foot does not tell; beyond the axis of a cylinder a ball larger than it crosses it.
    let ring = Surface::Torus(Torus::new(z_frame(Vec3::ZERO), 30.0, 7.5));
    let on_middle = Vec3::new(30.0, 0.0, 0.0);
    let foot = foot_at(&ring, Vec3::new(30.0, 0.0, 7.5), on_middle);
    assert_eq!(touch_at_foot(&ring, &foot, on_middle, 7.5), None);
    let wall = Surface::Cylinder(Cylinder::new(z_frame(Vec3::ZERO), 10.0));
    let beyond = Vec3::new(-2.0, 0.0, 5.0);
    let foot = foot_at(&wall, Vec3::new(10.0, 0.0, 5.0), beyond);
    assert_eq!(touch_at_foot(&wall, &foot, beyond, 12.0), None);
    // The special cases against the general rule: a ball smaller than the cylinder about the same point touches it
    // in the foot on the near side alone.
    let foot = foot_at(&wall, Vec3::new(-10.0, 0.0, 5.0), beyond);
    assert_eq!(touch_at_foot(&wall, &foot, beyond, 8.0), Some(Touch::Point(foot.point)));
}

#[test]
fn a_ball_off_the_axis_of_a_rod_stands_still_in_a_cone_tilted_about_the_point_where_their_axes_cross() {
    // A rod of radius 10 about z and a cone of half angle 45° whose axis leans 20° from z, through (0, 0, 60) on the
    // axis of the rod, with its apex 10√2 beyond: the ball of radius 10 about that point touches the rod in the
    // circle across its axis and the cone in the circle about its own axis, neither of them a point.
    let (lean, centre) = (20.0 * PI / 180.0, Vec3::new(0.0, 0.0, 60.0));
    let axis = Vec3::new(sin(lean), 0.0, cos(lean));
    let rod = Surface::Cylinder(Cylinder::new(z_frame(Vec3::ZERO), 10.0));
    let cone = Surface::Cone(Cone::new(
        Frame::new(centre + axis * (10.0 * sqrt(2.0)), -axis, Vec3::Y).expect("a frame"),
        0.0,
        PI / 4.0,
    ));
    let near_rim = Vec3::new(10.0, 0.0, 66.0);
    let seeds = [
        rod.uv_of(near_rim, Vec2::ZERO).expect("analytic"),
        cone.uv_of(near_rim, Vec2::ZERO).expect("analytic"),
    ];
    let ball = StandingBall::between(
        &support(&rod, NormalSide::Negative),
        &support(&cone, NormalSide::Negative),
        10.0,
        seeds,
    )
    .expect("the ball stands still");
    assert!(ball.centre.dist(centre) < 1e-9, "{:?}", ball.centre);
    let [Touch::Circle(on_rod), Touch::Circle(on_cone)] = ball.touches else {
        panic!("two circles, got {:?}", ball.touches)
    };
    assert!(on_rod.frame().origin().dist(centre) < 1e-9 && on_rod.frame().z().cross(Vec3::Z).length() < 1e-9);
    assert!(on_cone.frame().z().cross(axis).length() < 1e-12);
    assert!(on_cone.frame().origin().dist(centre + axis * (10.0 / sqrt(2.0))) < 1e-9);
    assert!((on_cone.radius() - 10.0 / sqrt(2.0)).abs() < 1e-9);
}
