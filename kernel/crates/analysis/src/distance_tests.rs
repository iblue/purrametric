//! Tests of the minimum distance against closed forms: a sphere and a plane, skew lines, a cylinder and a point,
//! parallel planes, a point beside a trimmed face, and pairs that touch.

use std::f64::consts::TAU;

use pm_geometry::{Circle, Curve, Cylinder, Frame, Line, Line2, PCurve, Plane, Sphere, Surface};
use pm_naming::{Name, Token};
use pm_numerics::{Vec2, Vec3, sqrt};
use pm_topology::{BodyKind, Direction, EdgeId, FaceId, Facing, LaneSpec, LoopSpec, VertexId, World};

use crate::prelude::*;
use crate::{DISTANCE_MAX_PAIRS, Distance, Element, Shape};

fn name(n: u32) -> Name {
    Name::numbered(None, Token::Extrude, n)
}

fn frame(origin: Vec3) -> Frame {
    Frame::new(origin, Vec3::Z, Vec3::X).expect("not parallel")
}

/// A square of side `s` from `(x0, y0)` in the plane z = `z`, a sheet of its own, facing up.
pub(crate) fn square(world: &mut World, x0: f64, y0: f64, z: f64, s: f64, n: u32) -> FaceId {
    let body = world.add_body(BodyKind::Sheet, name(n));
    let shell = world.add_shell(body);
    let corners = [
        Vec3::new(x0, y0, z),
        Vec3::new(x0 + s, y0, z),
        Vec3::new(x0 + s, y0 + s, z),
        Vec3::new(x0, y0 + s, z),
    ];
    let v: Vec<VertexId> = corners.iter().map(|&p| world.add_vertex(p, None, None)).collect();
    let mut lanes = Vec::new();
    for i in 0..4 {
        let (a, b) = (corners[i], corners[(i + 1) % 4]);
        let d = (b - a) * (1.0 / s);
        let edge = world.add_edge(
            Curve::Line(Line::new(a, d)),
            0.0,
            s,
            Some(v[i]),
            Some(v[(i + 1) % 4]),
            None,
            None,
        );
        lanes.push(LaneSpec {
            edge,
            direction: Direction::Along,
            pcurve: PCurve::Line2(Line2::new(Vec2::new(a.x, a.y), Vec2::new(d.x, d.y))),
        });
    }
    let plane = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, z))));
    world.add_face(
        shell,
        plane,
        Facing::Outward,
        name(n + 1),
        None,
        vec![LoopSpec { lanes }],
    )
}

/// A whole sphere of `radius` about `centre`, one face without loops.
pub(crate) fn sphere(world: &mut World, centre: Vec3, radius: f64) -> FaceId {
    let body = world.add_body(BodyKind::Solid, name(50));
    let shell = world.add_shell(body);
    let surface = Surface::Sphere(Sphere::new(frame(centre), radius));
    world.add_face(shell, surface, Facing::Outward, name(51), None, Vec::new())
}

/// The mantle of a cylinder of `radius` about the z axis from z = 0 to z = `height`, between two rings.
pub(crate) fn mantle(world: &mut World, radius: f64, height: f64) -> FaceId {
    let body = world.add_body(BodyKind::Sheet, name(60));
    let shell = world.add_shell(body);
    let ring = |world: &mut World, z: f64| {
        world.add_edge(
            Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, z)), radius)),
            0.0,
            TAU,
            None,
            None,
            None,
            None,
        )
    };
    let (low, high) = (ring(world, 0.0), ring(world, height));
    let rim = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)));
    let one = |edge, direction, pcurve| LoopSpec {
        lanes: vec![LaneSpec {
            edge,
            direction,
            pcurve,
        }],
    };
    let surface = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO), radius));
    world.add_face(
        shell,
        surface,
        Facing::Outward,
        name(61),
        None,
        vec![
            one(low, Direction::Along, rim(0.0)),
            one(high, Direction::Against, rim(height)),
        ],
    )
}

/// A straight edge from `a` to `b` with its vertices.
fn segment(world: &mut World, a: Vec3, b: Vec3) -> EdgeId {
    let (va, vb) = (world.add_vertex(a, None, None), world.add_vertex(b, None, None));
    let length = a.dist(b);
    let d = (b - a) * (1.0 / length);
    world.add_edge(
        Curve::Line(Line::new(a, d)),
        0.0,
        length,
        Some(va),
        Some(vb),
        None,
        None,
    )
}

/// Asserts the distance and the feet, and that the search reached its target.
fn assert_distance(found: Distance, distance: f64, feet: [Vec3; 2]) {
    assert!(
        (found.distance - distance).abs() < 1e-9,
        "{found:?} instead of {distance}"
    );
    assert!(
        found.feet[0].dist(feet[0]) < 1e-6 && found.feet[1].dist(feet[1]) < 1e-6,
        "{found:?}"
    );
    assert!(found.is_certified(), "{found:?}");
    assert!(found.lower <= found.distance);
}

#[test]
fn a_sphere_lies_its_height_less_its_radius_above_a_plane() {
    let mut world = World::new();
    let plane = square(&mut world, -5.0, -5.0, 0.0, 10.0, 1);
    let ball = sphere(&mut world, Vec3::new(0.3, 0.4, 3.0), 1.0);
    let found = world.distance(Element::Face(ball), Element::Face(plane));
    assert_distance(found, 2.0, [Vec3::new(0.3, 0.4, 2.0), Vec3::new(0.3, 0.4, 0.0)]);
    // The other way round, the feet swap.
    let back = world.distance(Element::Face(plane), Element::Face(ball));
    assert_distance(back, 2.0, [Vec3::new(0.3, 0.4, 0.0), Vec3::new(0.3, 0.4, 2.0)]);
}

#[test]
fn skew_lines_are_as_far_apart_as_their_common_normal_is_long() {
    let mut world = World::new();
    let a = segment(&mut world, Vec3::new(-4.0, 1.0, 0.0), Vec3::new(6.0, 1.0, 0.0));
    let b = segment(&mut world, Vec3::new(2.0, -3.0, 2.5), Vec3::new(2.0, 7.0, 2.5));
    let found = world.distance(Element::Edge(a), Element::Edge(b));
    assert_distance(found, 2.5, [Vec3::new(2.0, 1.0, 0.0), Vec3::new(2.0, 1.0, 2.5)]);
}

#[test]
fn segments_whose_lines_cross_beyond_them_meet_at_an_end() {
    // The lines cross at x = 8 beyond the end of the first segment at x = 6: the nearest points are its end and the
    // foot of it on the second line.
    let mut world = World::new();
    let a = segment(&mut world, Vec3::new(-4.0, 1.0, 0.0), Vec3::new(6.0, 1.0, 0.0));
    let b = segment(&mut world, Vec3::new(8.0, -3.0, 2.0), Vec3::new(8.0, 7.0, 2.0));
    let found = world.distance(Element::Edge(a), Element::Edge(b));
    assert_distance(found, sqrt(8.0), [Vec3::new(6.0, 1.0, 0.0), Vec3::new(8.0, 1.0, 2.0)]);
}

#[test]
fn a_point_lies_its_distance_from_the_axis_less_the_radius_off_a_cylinder() {
    let mut world = World::new();
    let cylinder = mantle(&mut world, 1.5, 4.0);
    let point = world.add_vertex(Vec3::new(3.0, 4.0, 1.0), None, None);
    let found = world.distance(Element::Vertex(point), Element::Face(cylinder));
    assert_distance(found, 3.5, [Vec3::new(3.0, 4.0, 1.0), Vec3::new(0.9, 1.2, 1.0)]);
    // Above the mantle the nearest point is on its top ring.
    let above = world.add_vertex(Vec3::new(3.0, 4.0, 7.0), None, None);
    let found = world.distance(Element::Vertex(above), Element::Face(cylinder));
    // The ring point (0.9, 1.2, 4) is 2.1, 2.8 and 3 away along the axes of the world.
    assert_distance(found, sqrt(21.25), [Vec3::new(3.0, 4.0, 7.0), Vec3::new(0.9, 1.2, 4.0)]);
}

#[test]
fn parallel_planes_are_their_offset_apart() {
    let mut world = World::new();
    let low = square(&mut world, 0.0, 0.0, 0.0, 10.0, 1);
    let high = square(&mut world, 3.0, 4.0, 5.0, 10.0, 3);
    let found = world.distance(Element::Face(low), Element::Face(high));
    assert!((found.distance - 5.0).abs() < 1e-12, "{found:?}");
    assert!(found.is_certified() && (found.lower - 5.0).abs() < 1e-6, "{found:?}");
    // The feet lie over each other where both squares are.
    let [a, b] = found.feet;
    assert!((b - a).dist(Vec3::new(0.0, 0.0, 5.0)) < 1e-9 && a.x >= 3.0 - 1e-9 && a.y >= 4.0 - 1e-9);
}

#[test]
fn a_point_beside_a_face_is_nearest_to_its_edge_not_to_its_surface() {
    // The foot of the point on the plane lies outside the square: the nearest point is on its edge x = 10.
    let mut world = World::new();
    let face = square(&mut world, 0.0, 0.0, 0.0, 10.0, 1);
    let point = world.add_vertex(Vec3::new(15.0, 5.0, 3.0), None, None);
    let found = world.distance(Element::Face(face), Element::Vertex(point));
    assert_distance(
        found,
        sqrt(34.0),
        [Vec3::new(10.0, 5.0, 0.0), Vec3::new(15.0, 5.0, 3.0)],
    );
}

#[test]
fn an_edge_of_a_face_is_no_distance_from_it_and_crossing_objects_neither() {
    let mut world = World::new();
    let face = square(&mut world, 0.0, 0.0, 0.0, 10.0, 1);
    let edge = world.face(face).edges().next().expect("a side").id();
    let found = world.distance(Element::Face(face), Element::Edge(edge));
    assert!(found.distance <= found.target && found.is_certified(), "{found:?}");
    // A segment through the square.
    let through = segment(&mut world, Vec3::new(2.0, 3.0, -1.0), Vec3::new(2.0, 3.0, 4.0));
    let found = world.distance(Element::Edge(through), Element::Face(face));
    assert!(found.distance <= found.target, "{found:?}");
    assert!(found.feet[0].dist(Vec3::new(2.0, 3.0, 0.0)) < 1e-6);
}

#[test]
fn a_vertex_to_a_vertex_is_their_distance() {
    // The distance of two points against the general search over every pair of cells of two faces: a corner of each
    // square is nearest.
    let mut world = World::new();
    let a = world.add_vertex(Vec3::new(1.0, 2.0, 3.0), None, None);
    let b = world.add_vertex(Vec3::new(4.0, 6.0, 3.0), None, None);
    let found = world.distance(Element::Vertex(a), Element::Vertex(b));
    assert_distance(found, 5.0, [Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 6.0, 3.0)]);
    let low = square(&mut world, 0.0, 0.0, 0.0, 1.0, 1);
    let high = square(&mut world, 4.0, 5.0, 0.0, 1.0, 3);
    let found = world.distance(Element::Face(low), Element::Face(high));
    assert_distance(found, 5.0, [Vec3::new(1.0, 1.0, 0.0), Vec3::new(4.0, 5.0, 0.0)]);
}

#[test]
fn a_cylinder_beside_a_plane_ends_with_a_proven_bound_near_the_distance() {
    // The mantle of radius 1 stands on its axis; a square in the plane x = 3 parallel to the axis: the nearest points
    // form a line, the case the search ends at its budget for, with a bound it proved.
    let mut world = World::new();
    let cylinder = mantle(&mut world, 1.0, 4.0);
    let body = world.add_body(BodyKind::Sheet, name(70));
    let shell = world.add_shell(body);
    let side = Frame::new(Vec3::new(3.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let corners = [
        Vec3::new(3.0, -2.0, 0.0),
        Vec3::new(3.0, 2.0, 0.0),
        Vec3::new(3.0, 2.0, 4.0),
        Vec3::new(3.0, -2.0, 4.0),
    ];
    let v: Vec<VertexId> = corners.iter().map(|&p| world.add_vertex(p, None, None)).collect();
    let lanes = (0..4)
        .map(|i| {
            let (a, b) = (corners[i], corners[(i + 1) % 4]);
            let length = a.dist(b);
            let d = (b - a) * (1.0 / length);
            let edge = world.add_edge(
                Curve::Line(Line::new(a, d)),
                0.0,
                length,
                Some(v[i]),
                Some(v[(i + 1) % 4]),
                None,
                None,
            );
            let (ua, ub) = (side.local(a), side.local(b));
            let du = (ub - ua) * (1.0 / length);
            LaneSpec {
                edge,
                direction: Direction::Along,
                pcurve: PCurve::Line2(Line2::new(Vec2::new(ua.x, ua.y), Vec2::new(du.x, du.y))),
            }
        })
        .collect();
    let plane = world.add_face(
        shell,
        Surface::Plane(Plane::new(side)),
        Facing::Outward,
        name(71),
        None,
        vec![LoopSpec { lanes }],
    );
    let found = world.distance(Element::Face(cylinder), Element::Face(plane));
    assert!((found.distance - 2.0).abs() < 1e-9, "{found:?}");
    assert!(found.lower <= found.distance && found.lower >= 2.0 - 1e-4, "{found:?}");
    let _ = DISTANCE_MAX_PAIRS;
}

#[test]
fn a_square_is_a_plane_with_its_normal_and_area_and_its_side_a_line_with_its_length() {
    let mut world = World::new();
    let face = square(&mut world, 0.0, 0.0, 2.0, 10.0, 1);
    let Shape::Plane { origin, normal } = world.shape(Element::Face(face)) else {
        panic!("a plane")
    };
    assert_eq!(normal, Vec3::Z);
    assert!((origin.z - 2.0).abs() < 1e-12);
    let area = world.face(face).area().expect("converges");
    assert!((area - 100.0).abs() < 1e-9, "{area}");
    let side = world.face(face).edges().next().expect("a side");
    let Shape::Line { direction, .. } = world.shape(Element::Edge(side.id())) else {
        panic!("a line")
    };
    assert!(direction.is_unit());
    assert_eq!(world.shape(Element::Face(face)).direction(), Some(Vec3::Z));
}

#[test]
fn a_mantle_is_a_cylinder_centred_on_its_axis_level_with_its_middle() {
    let mut world = World::new();
    let cylinder = mantle(&mut world, 1.5, 4.0);
    let shape = world.shape(Element::Face(cylinder));
    assert_eq!(shape.radius(), Some(1.5));
    assert_eq!(shape.axis(), Some(Vec3::Z));
    assert!(shape.centre().expect("a centre").dist(Vec3::new(0.0, 0.0, 2.0)) < 1e-12);
    assert_eq!(shape.direction(), None);
    let area = world.face(cylinder).area().expect("converges");
    assert!((area - TAU * 1.5 * 4.0).abs() < 1e-6, "{area}");
}

#[test]
fn the_centroid_of_a_square_is_its_middle_and_that_of_a_mantle_lies_on_its_axis() {
    let mut world = World::new();
    let face = square(&mut world, 3.0, -1.0, 2.0, 10.0, 1);
    let (area, centroid) = world.face(face).area_centroid().expect("converges");
    assert!(
        (area - world.face(face).area().expect("converges")).abs() < 1e-9,
        "{area}"
    );
    assert!(centroid.dist(Vec3::new(8.0, 4.0, 2.0)) < 1e-9, "{centroid:?}");
    // The middle of a whole mantle is no point of it: on the axis, level with its middle.
    let cylinder = mantle(&mut world, 1.5, 4.0);
    let (area, centroid) = world.face(cylinder).area_centroid().expect("converges");
    assert!((area - TAU * 1.5 * 4.0).abs() < 1e-6, "{area}");
    assert!(centroid.dist(Vec3::new(0.0, 0.0, 2.0)) < 1e-6, "{centroid:?}");
}

#[test]
fn two_parallel_planes_measure_their_normal_distance_and_no_angle() {
    let mut world = World::new();
    let low = square(&mut world, 0.0, 0.0, 0.0, 10.0, 1);
    let high = square(&mut world, 30.0, 4.0, 5.0, 10.0, 3);
    let measured = world.measure_pair(Element::Face(low), Element::Face(high));
    assert_eq!(measured.angle, Some(0.0));
    assert!((measured.normal_distance.expect("parallel") - 5.0).abs() < 1e-12);
    // Apart sideways, the minimum distance exceeds the normal one: the corners (10, y, 0) and (30, y, 5).
    assert!((measured.distance.distance - sqrt(425.0)).abs() < 1e-9, "{measured:?}");
    assert_eq!(measured.centre_distance, None);
}

#[test]
fn a_line_against_a_plane_measures_the_complement_of_its_angle_to_the_normal() {
    let mut world = World::new();
    let face = square(&mut world, 0.0, 0.0, 0.0, 10.0, 1);
    // A line climbing at 30° above the plane: 30° between them.
    let (s, c) = (0.5, sqrt(3.0) / 2.0);
    let climbing = segment(&mut world, Vec3::new(20.0, 0.0, 1.0), Vec3::new(20.0 + c, 0.0, 1.0 + s));
    let measured = world.measure_pair(Element::Edge(climbing), Element::Face(face));
    let angle = measured.angle.expect("a line and a plane");
    assert!((angle - std::f64::consts::FRAC_PI_6).abs() < 1e-12, "{angle}");
    assert_eq!(measured.normal_distance, None);
}

#[test]
fn centres_measure_between_parallel_axes_or_between_points() {
    // The ring of the mantle at its bottom and the mantle itself share their axis: 0 apart. A sphere has a centre
    // without an axis: the distance of the points.
    let mut world = World::new();
    let cylinder = mantle(&mut world, 1.5, 4.0);
    let ring = world.face(cylinder).edges().next().expect("a ring").id();
    let measured = world.measure_pair(Element::Edge(ring), Element::Face(cylinder));
    assert!(measured.centre_distance.expect("parallel axes").abs() < 1e-12);
    let ball = sphere(&mut world, Vec3::new(3.0, 4.0, 2.0), 0.5);
    let measured = world.measure_pair(Element::Face(ball), Element::Face(cylinder));
    assert!((measured.centre_distance.expect("a centre each") - 5.0).abs() < 1e-12);
    assert_eq!(measured.angle, None);
}

#[test]
fn elements_come_within_a_distance_where_their_minimum_does() {
    // The special case against the general one: two parallel squares 1.5 apart, one shifted, and a square against a
    // segment beside it, decided against distances below and above their minimum.
    let mut world = World::new();
    let low = square(&mut world, 0.0, 0.0, 0.0, 2.0, 1);
    let high = square(&mut world, 1.0, 1.0, 1.5, 2.0, 3);
    let beside = segment(&mut world, Vec3::new(5.0, 0.0, 0.0), Vec3::new(5.0, 2.0, 2.0));
    for (a, b) in [
        (Element::Face(low), Element::Face(high)),
        (Element::Face(low), Element::Edge(beside)),
    ] {
        let minimum = world.distance(a, b).distance;
        for tol in [0.5 * minimum, 0.99 * minimum, 1.01 * minimum, 2.0 * minimum] {
            assert_eq!(world.come_within(a, b, tol), minimum <= tol, "{tol} against {minimum}");
        }
    }
}

#[test]
fn faces_that_touch_along_a_line_come_within_any_distance_at_once() {
    // Two squares meeting along x = 2 in the plane z = 0: their nearest points form a line, which the minimum
    // searches longest; within a distance the first pair of points decides.
    let mut world = World::new();
    let a = square(&mut world, 0.0, 0.0, 0.0, 2.0, 1);
    let b = square(&mut world, 2.0, 0.0, 0.0, 2.0, 3);
    assert!(world.come_within(Element::Face(a), Element::Face(b), pm_numerics::LINEAR_RESOLUTION));
}

#[test]
fn a_negative_distance_to_come_within_is_a_bug() {
    let mut world = World::new();
    let a = square(&mut world, 0.0, 0.0, 0.0, 2.0, 1);
    let b = square(&mut world, 3.0, 0.0, 0.0, 2.0, 3);
    let result = std::panic::catch_unwind(|| world.come_within(Element::Face(a), Element::Face(b), -1.0));
    assert!(result.is_err());
}

#[test]
fn solids_touch_where_they_share_a_face_an_edge_or_a_point_or_volume() {
    use crate::tests::{solid_ball, solid_box};
    let mut world = World::new();
    let (cube, _) = solid_box(&mut world, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    let face = solid_box(&mut world, Vec3::new(10.0, 0.0, 0.0), Vec3::new(5.0, 5.0, 5.0)).0;
    let edge = solid_box(&mut world, Vec3::new(10.0, 10.0, 0.0), Vec3::new(5.0, 5.0, 5.0)).0;
    let corner = solid_box(&mut world, Vec3::new(10.0, 10.0, 10.0), Vec3::new(5.0, 5.0, 5.0)).0;
    let overlapping = solid_box(&mut world, Vec3::new(8.0, 2.0, 2.0), Vec3::new(5.0, 5.0, 5.0)).0;
    let inside = solid_box(&mut world, Vec3::new(2.0, 2.0, 2.0), Vec3::new(5.0, 5.0, 5.0)).0;
    let apart = solid_box(&mut world, Vec3::new(10.5, 10.5, 0.0), Vec3::new(5.0, 5.0, 5.0)).0;
    for (other, touches) in [
        (face, true),
        (edge, true),
        (corner, true),
        (overlapping, true),
        (inside, true),
        (apart, false),
    ] {
        assert_eq!(world.bodies_touch(cube, other), touches, "{other:?}");
        assert_eq!(world.bodies_touch(other, cube), touches, "{other:?} the other way");
    }
    // Balls touching in a point, and apart by a millimetre.
    let ball = solid_ball(&mut world, Vec3::new(30.0, 0.0, 0.0), 2.0);
    let touching = solid_ball(&mut world, Vec3::new(34.0, 0.0, 0.0), 2.0);
    let beyond = solid_ball(&mut world, Vec3::new(30.0, 5.0, 0.0), 2.0);
    assert!(world.bodies_touch(ball, touching));
    assert!(!world.bodies_touch(ball, beyond));
}

#[test]
fn only_solids_touch_by_sharing_volume() {
    let mut world = World::new();
    let (cube, _) = crate::tests::solid_box(&mut world, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    let sheet = square(&mut world, 0.0, 0.0, 20.0, 2.0, 1);
    let sheet = world.face(sheet).body().id();
    let result = std::panic::catch_unwind(|| world.bodies_touch(cube, sheet));
    assert!(result.is_err());
}
