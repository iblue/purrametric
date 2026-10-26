//! Tests of the tessellation on planes, cylinders and spheres built by hand, of the incremental update, the boxes,
//! the polylines and the full check.

use std::f64::consts::{FRAC_PI_4, TAU};
use std::sync::Arc;

use pm_geometry::{Circle, Curve, Cylinder, Frame, Line, Line2, PCurve, Plane, Sphere, Surface};
use pm_naming::{Name, Token};
use pm_numerics::{Transform, Vec2, Vec3};
use pm_topology::{BodyKind, CheckError, Direction, FaceId, Facing, LaneSpec, LoopSpec, ShellId, World};

use crate::prelude::*;
use crate::{DeepCheckError, FaceMesh, MeshQuality, Tessellation};

fn name(n: u32) -> Name {
    Name::numbered(None, Token::Extrude, n)
}

fn frame(z: f64) -> Frame {
    Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel")
}

/// Names every edge and vertex, as the feature layer does at the end of a feature.
fn name_all(world: &mut World) {
    let edges: Vec<_> = world.edges().iter().map(|(e, _)| e).collect();
    for (i, e) in edges.into_iter().enumerate() {
        world.edge_mut(e).set_name(name(1000 + i as u32));
    }
    let vertices: Vec<_> = world.vertices().iter().map(|(v, _)| v).collect();
    for (i, v) in vertices.into_iter().enumerate() {
        world.vertex_mut(v).set_name(name(2000 + i as u32));
    }
}

fn sheet(world: &mut World, n: u32) -> ShellId {
    let body = world.add_body(BodyKind::Sheet, name(n));
    world.add_shell(body)
}

/// A square of side `s` in the plane z = 0 as a sheet, its loop counterclockwise seen from +z; with `facing` Inward
/// the loop runs the other way, so that the face is the same square seen from below.
fn square(world: &mut World, s: f64, facing: Facing) -> FaceId {
    let shell = sheet(world, 1);
    let corners = [
        Vec3::ZERO,
        Vec3::new(s, 0.0, 0.0),
        Vec3::new(s, s, 0.0),
        Vec3::new(0.0, s, 0.0),
    ];
    let v: Vec<_> = corners.iter().map(|&p| world.add_vertex(p, None, None)).collect();
    let mut lanes = Vec::new();
    for i in 0..4 {
        let (a, b) = (corners[i], corners[(i + 1) % 4]);
        let d = (b - a) * (1.0 / s);
        let e = world.add_edge(
            Curve::Line(Line::new(a, d)),
            0.0,
            s,
            Some(v[i]),
            Some(v[(i + 1) % 4]),
            None,
            None,
        );
        lanes.push(LaneSpec {
            edge: e,
            direction: Direction::Along,
            pcurve: PCurve::Line2(Line2::new(Vec2::new(a.x, a.y), Vec2::new(d.x, d.y))),
        });
    }
    if facing == Facing::Inward {
        lanes.reverse();
        for l in &mut lanes {
            l.direction = l.direction.reversed();
        }
    }
    let plane = Surface::Plane(Plane::new(frame(0.0)));
    world.add_face(shell, plane, facing, name(10), None, vec![LoopSpec { lanes }])
}

/// The mantle of a cylinder of radius 2 from z = 0 to z = 3, `Outward`; the top ring starts at the angle `offset`.
fn mantle(world: &mut World, offset: f64) -> FaceId {
    let shell = sheet(world, 2);
    let low = world.add_edge(
        Curve::Circle(Circle::new(frame(0.0), 2.0)),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let turned = Frame::new(
        Vec3::new(0.0, 0.0, 3.0),
        Vec3::Z,
        Vec3::new(pm_numerics::cos(offset), pm_numerics::sin(offset), 0.0),
    )
    .expect("not parallel");
    let high = world.add_edge(
        Curve::Circle(Circle::new(turned, 2.0)),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let rim = |u: f64, v: f64| PCurve::Line2(Line2::new(Vec2::new(u, v), Vec2::new(1.0, 0.0)));
    let one = |edge, direction, pcurve| LoopSpec {
        lanes: vec![LaneSpec {
            edge,
            direction,
            pcurve,
        }],
    };
    let cylinder = Surface::Cylinder(Cylinder::new(frame(0.0), 2.0));
    world.add_face(
        shell,
        cylinder,
        Facing::Outward,
        name(11),
        None,
        vec![
            one(low, Direction::Along, rim(0.0, 0.0)),
            one(high, Direction::Against, rim(offset, 3.0)),
        ],
    )
}

fn quality() -> MeshQuality {
    MeshQuality::new(0.01, 0.2)
}

/// Every triangle is counterclockwise seen from the normals of its corners, and every index is valid.
fn check_orientation(mesh: &FaceMesh) {
    assert_eq!(mesh.side_normals.len(), mesh.triangles.len());
    assert_eq!(mesh.points.len(), mesh.normals.len());
    assert_eq!(mesh.points.len(), mesh.uvs.len());
    for t in mesh.triangles.chunks(3) {
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
        let n = (b - a).cross(c - a);
        if n.length() < 1e-12 {
            continue;
        }
        let normal = mesh.normals[t[0] as usize] + mesh.normals[t[1] as usize] + mesh.normals[t[2] as usize];
        assert!(n.dot(normal) > 0.0, "a triangle runs clockwise seen from outside");
    }
}

/// The largest distance of the centres of the triangles from the surface, measured as the distance from `radius`
/// around the axis z (for a cylinder) or the origin (for a sphere).
fn worst_centre(mesh: &FaceMesh, distance: impl Fn(Vec3) -> f64) -> f64 {
    mesh.triangles
        .chunks(3)
        .map(|t| {
            let c =
                (mesh.points[t[0] as usize] + mesh.points[t[1] as usize] + mesh.points[t[2] as usize]) * (1.0 / 3.0);
            distance(c)
        })
        .fold(0.0, f64::max)
}

#[test]
fn a_square_is_two_triangles_with_its_boundary() {
    let mut world = World::new();
    let face = square(&mut world, 1.0, Facing::Outward);
    name_all(&mut world);
    let t = Tessellation::new(&world, quality());
    let mesh = t.face(face).expect("a mesh");
    assert_eq!(mesh.points.len(), 4);
    assert_eq!(mesh.triangles.len(), 6);
    assert!(mesh.normals.iter().all(|&n| n == Vec3::Z));
    check_orientation(mesh);
    assert_eq!(mesh.edges.len(), 4);
    for e in &mesh.edges {
        assert_eq!(e.indices.len(), 2);
        assert_eq!(e.curvatures, vec![Vec3::ZERO; 2]);
        let d = mesh.points[e.indices[1] as usize] - mesh.points[e.indices[0] as usize];
        assert!(
            (d.normalized().expect("a segment") - e.tangents[0]).length() < 1e-12,
            "in the direction of travel"
        );
    }
    assert_eq!(mesh.vertices.len(), 4);
    assert_eq!(mesh.face, name(10));
}

#[test]
fn an_inward_square_is_seen_from_below() {
    let mut world = World::new();
    let face = square(&mut world, 1.0, Facing::Inward);
    name_all(&mut world);
    let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
    assert!(mesh.normals.iter().all(|&n| n == -Vec3::Z));
    check_orientation(&mesh);
    for e in &mesh.edges {
        let d = mesh.points[e.indices[1] as usize] - mesh.points[e.indices[0] as usize];
        assert!(d.dot(e.tangents[0]) > 0.0);
    }
}

#[test]
fn a_cylinder_mantle_closes_at_the_seam() {
    let mut world = World::new();
    let face = mantle(&mut world, 0.0);
    name_all(&mut world);
    let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
    check_orientation(&mesh);
    let radial = |p: Vec3| (pm_numerics::sqrt(p.x * p.x + p.y * p.y) - 2.0).abs();
    assert!(mesh.points.iter().all(|&p| radial(p) < 1e-12));
    assert!(worst_centre(&mesh, radial) <= quality().chord());
    for (n, p) in mesh.normals.iter().zip(&mesh.points) {
        assert!(n.dot(Vec3::new(p.x, p.y, 0.0)) > 0.0, "the normals point outwards");
    }
    assert_eq!(mesh.edges.len(), 2);
    for e in &mesh.edges {
        let (first, last) = (e.indices[0], *e.indices.last().expect("points"));
        assert_ne!(first, last, "the two copies of the point on the seam");
        assert!(mesh.points[first as usize].dist(mesh.points[last as usize]) < 1e-12);
        for (k, c) in e.curvatures.iter().enumerate() {
            let p = mesh.points[e.indices[k] as usize];
            assert!((c.length() - 0.5).abs() < 1e-12 && c.dot(Vec3::new(p.x, p.y, 0.0)) < 0.0);
        }
    }
    assert!(mesh.vertices.is_empty());
}

#[test]
fn a_ring_that_starts_off_the_seam_gets_a_point_on_it() {
    let mut world = World::new();
    let face = mantle(&mut world, 1.0);
    name_all(&mut world);
    let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
    check_orientation(&mesh);
    let radial = |p: Vec3| (pm_numerics::sqrt(p.x * p.x + p.y * p.y) - 2.0).abs();
    assert!(worst_centre(&mesh, radial) <= quality().chord());
    let top = &mesh.edges[1];
    let seam = top
        .indices
        .windows(2)
        .filter(|w| w[0] != w[1] && mesh.points[w[0] as usize].dist(mesh.points[w[1] as usize]) < 1e-12)
        .count();
    assert_eq!(seam, 1, "the top ring passes both copies of its point on the seam once");
    let area: f64 = mesh
        .triangles
        .chunks(3)
        .map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.uvs[i as usize]);
            (b - a).cross(c - a) / 2.0
        })
        .sum();
    assert!(
        (area - TAU * 3.0).abs() < 1e-9,
        "the strip covers one period, got {area}"
    );
}

#[test]
fn a_whole_sphere_and_a_cap() {
    let mut world = World::new();
    let shell = sheet(&mut world, 3);
    let sphere = Surface::Sphere(Sphere::new(frame(0.0), 1.0));
    let ball = world.add_face(shell, sphere.clone(), Facing::Outward, name(12), None, vec![]);
    let shell = sheet(&mut world, 4);
    let (r, z) = (pm_numerics::cos(FRAC_PI_4), pm_numerics::sin(FRAC_PI_4));
    let ring = world.add_edge(
        Curve::Circle(Circle::new(frame(z), r)),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let lanes = vec![LaneSpec {
        edge: ring,
        direction: Direction::Along,
        pcurve: PCurve::Line2(Line2::new(Vec2::new(0.0, FRAC_PI_4), Vec2::new(1.0, 0.0))),
    }];
    let cap = world.add_face(shell, sphere, Facing::Outward, name(13), None, vec![LoopSpec { lanes }]);
    name_all(&mut world);
    let t = Tessellation::new(&world, quality());
    let spherical = |p: Vec3| (p.length() - 1.0).abs();
    for (f, lowest) in [(ball, -1.0), (cap, z)] {
        let mesh = t.face(f).expect("a mesh");
        check_orientation(mesh);
        assert!(
            mesh.points
                .iter()
                .all(|&p| spherical(p) < 1e-12 && p.z >= lowest - 1e-12)
        );
        assert!(worst_centre(mesh, spherical) <= quality().chord());
        for (n, p) in mesh.normals.iter().zip(&mesh.points) {
            assert!(n.dot(*p) > 0.0);
        }
    }
    assert!(
        t.face(cap)
            .expect("a mesh")
            .points
            .iter()
            .any(|p| (p.z - 1.0).abs() < 1e-12),
        "up to the pole"
    );
}

#[test]
fn a_square_with_a_hole() {
    let mut world = World::new();
    let shell = sheet(&mut world, 5);
    let corners = [
        Vec3::ZERO,
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(4.0, 4.0, 0.0),
        Vec3::new(0.0, 4.0, 0.0),
    ];
    let v: Vec<_> = corners.iter().map(|&p| world.add_vertex(p, None, None)).collect();
    let mut outer = Vec::new();
    for i in 0..4 {
        let (a, b) = (corners[i], corners[(i + 1) % 4]);
        let d = (b - a) * 0.25;
        let e = world.add_edge(
            Curve::Line(Line::new(a, d)),
            0.0,
            4.0,
            Some(v[i]),
            Some(v[(i + 1) % 4]),
            None,
            None,
        );
        outer.push(LaneSpec {
            edge: e,
            direction: Direction::Along,
            pcurve: PCurve::Line2(Line2::new(Vec2::new(a.x, a.y), Vec2::new(d.x, d.y))),
        });
    }
    let centre = Frame::new(Vec3::new(2.0, 2.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    let hole = world.add_edge(
        Curve::Circle(Circle::new(centre, 1.0)),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let hole = vec![LaneSpec {
        edge: hole,
        direction: Direction::Against,
        pcurve: PCurve::Circle2(pm_geometry::Circle2::new(
            pm_geometry::Frame2::new(Vec2::new(2.0, 2.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)),
            1.0,
        )),
    }];
    let plane = Surface::Plane(Plane::new(frame(0.0)));
    let loops = vec![LoopSpec { lanes: outer }, LoopSpec { lanes: hole }];
    let face = world.add_face(shell, plane, Facing::Outward, name(14), None, loops);
    name_all(&mut world);
    let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
    check_orientation(&mesh);
    let area: f64 = mesh
        .triangles
        .chunks(3)
        .map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
            (b - a).cross(c - a).length() / 2.0
        })
        .sum();
    let expected = 16.0 - std::f64::consts::PI;
    assert!((area - expected).abs() < 0.05, "the hole is left out: {area}");
    assert!(
        mesh.points
            .iter()
            .all(|p| p.dist(Vec3::new(2.0, 2.0, 0.0)) >= 1.0 - 1e-9)
    );
    assert_eq!(mesh.edges.len(), 5);
}

#[test]
fn an_update_tessellates_only_what_changed() {
    let mut world = World::new();
    let a = square(&mut world, 1.0, Facing::Outward);
    let b = mantle(&mut world, 0.0);
    name_all(&mut world);
    let first = Tessellation::new(&world, quality());
    let mut next = world.clone();
    let edge = next.face(b).lanes().next().expect("a ring").edge().id();
    next.edge_mut(edge).set_name(name(77));
    let second = first.updated(&world, &next, quality());
    assert!(
        Arc::ptr_eq(first.face(a).expect("a"), second.face(a).expect("a")),
        "unchanged faces share their mesh"
    );
    assert!(!Arc::ptr_eq(first.face(b).expect("b"), second.face(b).expect("b")));
    assert_eq!(second.face(b).expect("b").edges[0].edge, name(77));
    let body = next.face(a).body().id();
    next.remove_body(body);
    let third = second.updated(&world, &next, quality());
    assert!(third.face(a).is_none());
    assert_eq!(third.len(), 1);
    let finer = third.updated(&next, &next, MeshQuality::new(0.001, 0.1));
    assert!(finer.face(b).expect("b").points.len() > third.face(b).expect("b").points.len());
}

#[test]
fn boxes_and_polylines() {
    let mut world = World::new();
    let face = mantle(&mut world, 0.0);
    let move_up = Transform::from_translation(Vec3::new(0.0, 0.0, 10.0));
    let b = world.face(face).bounding_box(&move_up);
    assert!(b.contains(Vec3::new(2.0, 0.0, 11.0)) && b.contains(Vec3::new(-2.0, 0.0, 13.0)));
    let body = world.face(face).body().bounding_box(&Transform::IDENTITY);
    assert!(body.contains(Vec3::new(0.0, -2.0, 1.5)));
    let edge = world.face(face).lanes().next().expect("a ring").edge();
    assert!(
        edge.bounding_box(&Transform::IDENTITY)
            .contains(Vec3::new(0.0, 2.0, 0.0))
    );
    let line = edge.polyline(0.01);
    assert!(line.len() > 8);
    assert!(line.windows(2).all(|w| {
        let mid = (w[0] + w[1]) * 0.5;
        2.0 - pm_numerics::sqrt(mid.x * mid.x + mid.y * mid.y) <= 0.01
    }));
    let v = world.add_vertex(Vec3::new(1.0, 2.0, 3.0), None, None);
    assert_eq!(
        world.vertex(v).bounding_box(&move_up),
        pm_numerics::Box3::from_point(Vec3::new(1.0, 2.0, 13.0))
    );
}

#[test]
fn the_full_check_finds_short_edges_and_vertices_off_their_curves() {
    let mut world = World::new();
    square(&mut world, 1.0, Facing::Outward);
    name_all(&mut world);
    assert_eq!(world.deep_check(None), vec![]);
    let mut tiny = World::new();
    square(&mut tiny, 5e-5, Facing::Outward);
    name_all(&mut tiny);
    let short = tiny.deep_check(None);
    assert_eq!(
        short
            .iter()
            .filter(|e| matches!(e, DeepCheckError::EdgeTooShort { .. }))
            .count(),
        4
    );
    let mut unnamed = World::new();
    square(&mut unnamed, 1.0, Facing::Outward);
    let errors = unnamed.deep_check(None);
    assert!(
        errors
            .iter()
            .all(|e| matches!(e, DeepCheckError::Topology(CheckError::Unnamed { .. })))
    );
    let mut moved = World::new();
    let shell = sheet(&mut moved, 6);
    let ring = moved.add_edge(
        Curve::Circle(Circle::new(frame(0.0), 1.0)),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let lanes = vec![LaneSpec {
        edge: ring,
        direction: Direction::Along,
        pcurve: PCurve::Line2(Line2::new(Vec2::new(0.0, 1e-3), Vec2::new(1.0, 0.0))),
    }];
    let cylinder = Surface::Cylinder(Cylinder::new(frame(0.0), 1.0));
    moved.add_face(
        shell,
        cylinder,
        Facing::Outward,
        name(15),
        None,
        vec![LoopSpec { lanes }],
    );
    name_all(&mut moved);
    let errors = moved.deep_check(None);
    assert!(
        errors
            .iter()
            .any(|e| matches!(e, DeepCheckError::EdgeOffTolerance { .. })),
        "{errors:?}"
    );
}
