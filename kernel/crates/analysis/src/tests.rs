//! Tests of the tessellation on planes, cylinders, spheres, tori and the round of an edge built by hand, of the
//! incremental update, the boxes, the polylines and the full check.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4, PI, SQRT_2, TAU};
use std::sync::Arc;

use pm_arena::Id;
use pm_geometric_algorithms::{GeometricAlgorithmsBlendSurface, GeometricAlgorithmsCurve};
use pm_geometry::test_support::{same_value, same_vector};
use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, Circle, Cone, Curve, CurveEval, Cylinder, Ellipse,
    ExtrusionSurface, Frame, KnotVector, Law, Line, Line2, NormalSide, NurbsCurve, NurbsCurve2, NurbsSurface,
    OffsetSurface, PCurve, ParameterAxis, Plane, Sphere, Surface, SurfaceCurve, SurfaceDerivatives, SurfaceEval, Torus,
};
use pm_naming::{Name, Token};
use pm_numerics::{
    Box2, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Quadrature, QuadratureTarget, SolveError, Transform,
    Vec2, Vec3, cos, sin,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, CheckError, Direction, EdgeId, FaceId, Facing, LaneSpec, LoopId, LoopSpec, ShellId, VertexId,
    World,
};
use pm_trace::{
    Counter, DrawnShape, RenderedValue, TopologyKind, Trace, TraceLevel, TraceShape, TraceValue, monotonic_clock,
};

use crate::check::CheckedObjects;
use crate::prelude::*;
use crate::{
    BoundaryMesh, DeepCheckError, FaceMesh, MassProperties, MeshQuality, Tessellation, TracedSurface,
    TracedTessellation, TracedWorld,
};

pub(crate) fn name(n: u32) -> Name {
    Name::numbered(None, Token::Extrude, n)
}

pub(crate) fn frame(z: f64) -> Frame {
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
pub(crate) fn mantle(world: &mut World, offset: f64) -> FaceId {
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

#[test]
fn a_checked_quality_is_the_one_of_new_and_none_unless_both_numbers_are_positive_and_finite() {
    assert_eq!(MeshQuality::checked(0.01, 0.2), Some(quality()));
    for (chord, angle) in [
        (0.0, 0.2),
        (-0.01, 0.2),
        (f64::NAN, 0.2),
        (f64::INFINITY, 0.2),
        (0.01, 0.0),
        (0.01, f64::NAN),
        (0.01, f64::INFINITY),
    ] {
        assert_eq!(MeshQuality::checked(chord, angle), None, "chord {chord}, angle {angle}");
    }
}

#[test]
#[should_panic(expected = "a mesh quality is positive and finite")]
fn a_quality_that_is_not_positive_is_a_bug() {
    MeshQuality::new(0.0, 0.2);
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
    assert_eq!(mesh.face, face);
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
fn a_cylinder_mantle_closes_around_its_period() {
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
        assert_ne!(first, last, "a ring ends at the copy of its first point one period on");
        assert!(mesh.points[first as usize].dist(mesh.points[last as usize]) < 1e-12);
        for (k, c) in e.curvatures.iter().enumerate() {
            let p = mesh.points[e.indices[k] as usize];
            assert!((c.length() - 0.5).abs() < 1e-12 && c.dot(Vec3::new(p.x, p.y, 0.0)) < 0.0);
        }
    }
    assert!(mesh.vertices.is_empty());
    // A strip from rim to rim: the lines along the axis are straight, so the triangles reach across the whole mantle
    // and every point lies on a rim; as many triangles as points on the two rims less their two copies one period on.
    let on_rims: std::collections::BTreeSet<u32> = mesh.edges.iter().flat_map(|e| e.indices.iter().copied()).collect();
    assert_eq!(on_rims.len(), mesh.points.len(), "no point inside the mantle");
    assert_eq!(mesh.triangles.len() / 3, mesh.points.len() - 2);
}

/// The mantle of a cylinder of radius 50 from z = 0 to z = 50, `Outward`, with a notch cut into its lower rim: from the
/// angle 0 to `NOTCH_WIDTH` and up to z = `NOTCH_DEPTH`, as a box added through the wall of a cup leaves it. Its lower
/// loop (rim, side, top of the notch, side) winds once around the axis.
fn notched_mantle(world: &mut World) -> FaceId {
    const RADIUS: f64 = 50.0;
    const HEIGHT: f64 = 50.0;
    const NOTCH_WIDTH: f64 = 0.9;
    const NOTCH_DEPTH: f64 = 20.0;
    let shell = sheet(world, 2);
    let at = |angle: f64, z: f64| Vec3::new(RADIUS * pm_numerics::cos(angle), RADIUS * pm_numerics::sin(angle), z);
    let [low_end, low_start, high_start, high_end] = [
        at(NOTCH_WIDTH, 0.0),
        at(0.0, 0.0),
        at(0.0, NOTCH_DEPTH),
        at(NOTCH_WIDTH, NOTCH_DEPTH),
    ]
    .map(|p| world.add_vertex(p, None, None));
    let circle = |z: f64| Curve::Circle(Circle::new(frame(z), RADIUS));
    let rim = world.add_edge(
        circle(0.0),
        NOTCH_WIDTH,
        TAU,
        Some(low_end),
        Some(low_start),
        None,
        None,
    );
    let side = |world: &mut World, angle: f64, from, to| {
        let line = Curve::Line(Line::new(at(angle, 0.0), Vec3::Z));
        world.add_edge(line, 0.0, NOTCH_DEPTH, Some(from), Some(to), None, None)
    };
    let first_side = side(world, 0.0, low_start, high_start);
    let notch = world.add_edge(
        circle(NOTCH_DEPTH),
        0.0,
        NOTCH_WIDTH,
        Some(high_start),
        Some(high_end),
        None,
        None,
    );
    let second_side = side(world, NOTCH_WIDTH, low_end, high_end);
    let top = world.add_edge(circle(HEIGHT), 0.0, TAU, None, None, None, None);
    let line2 = |u: f64, v: f64, du: f64, dv: f64| PCurve::Line2(Line2::new(Vec2::new(u, v), Vec2::new(du, dv)));
    let lane = |edge, direction, pcurve| LaneSpec {
        edge,
        direction,
        pcurve,
    };
    // Run so that the face lies left in (u, v): along the rim, up the side at 2π, along the top of the notch beyond
    // 2π, and down its other side.
    let lower = LoopSpec {
        lanes: vec![
            lane(rim, Direction::Along, line2(0.0, 0.0, 1.0, 0.0)),
            lane(first_side, Direction::Along, line2(TAU, 0.0, 0.0, 1.0)),
            lane(notch, Direction::Along, line2(TAU, NOTCH_DEPTH, 1.0, 0.0)),
            lane(second_side, Direction::Against, line2(TAU + NOTCH_WIDTH, 0.0, 0.0, 1.0)),
        ],
    };
    let upper = LoopSpec {
        lanes: vec![lane(top, Direction::Against, line2(0.0, HEIGHT, 1.0, 0.0))],
    };
    let cylinder = Surface::Cylinder(Cylinder::new(frame(0.0), RADIUS));
    world.add_face(shell, cylinder, Facing::Outward, name(11), None, vec![lower, upper])
}

#[test]
fn a_notched_cylinder_mantle_meshes_with_points_as_the_chord_needs_them() {
    // Around the axis the chord needs a point every h = √(8·chord·r) = 2 mm, and the triangles are as long along it.
    // Triangulated in the bare parameter plane, where a unit of the angle is 50 mm long, the notch started a
    // refinement that ended at a grid of 262 144 points; equilateral triangles of side h need a point per two of
    // them, so one point per such triangle bounds the mesh with room for the grading at the rims.
    let mut world = World::new();
    let face = notched_mantle(&mut world);
    name_all(&mut world);
    let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
    check_orientation(&mesh);
    let radial = |p: Vec3| (pm_numerics::sqrt(p.x * p.x + p.y * p.y) - 50.0).abs();
    assert!(mesh.points.iter().all(|&p| radial(p) < 1e-9));
    assert!(worst_centre(&mesh, radial) <= quality().chord());
    assert_eq!(mesh.edges.len(), 5);
    assert!(mesh.complete);
    let h = pm_numerics::sqrt(8.0 * quality().chord() * 50.0);
    let area = TAU * 50.0 * 50.0 - 0.9 * 50.0 * 20.0;
    let triangle = h * h * pm_numerics::sqrt(3.0) / 4.0;
    assert!(
        (mesh.points.len() as f64) < area / triangle,
        "{} points",
        mesh.points.len()
    );
}

#[test]
fn a_mesh_that_stops_at_the_most_points_says_so() {
    // A whole sphere of radius 1 at a chord of a micrometre needs points every 3 mrad, millions of them.
    let mut world = World::new();
    let shell = sheet(&mut world, 3);
    let sphere = Surface::Sphere(Sphere::new(frame(0.0), 1.0));
    let ball = world.add_face(shell, sphere, Facing::Outward, name(12), None, vec![]);
    let fine = world.face(ball).mesh(MeshQuality::new(1e-6, quality().angle()));
    assert!(!fine.complete);
    assert!(world.face(ball).mesh(quality()).complete);
}

#[test]
fn a_ring_passes_both_copies_of_one_point_where_the_mesh_of_its_face_is_unrolled() {
    // The top ring starts a radian around from the bottom one. The mesh has no point for the line where the period
    // begins: it holds one point of each ring once more, one period on, and the ring passes both.
    let mut world = World::new();
    let face = mantle(&mut world, 1.0);
    name_all(&mut world);
    let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
    check_orientation(&mesh);
    let radial = |p: Vec3| (pm_numerics::sqrt(p.x * p.x + p.y * p.y) - 2.0).abs();
    assert!(worst_centre(&mesh, radial) <= quality().chord());
    let top = &mesh.edges[1];
    let twice = top
        .indices
        .windows(2)
        .filter(|w| w[0] != w[1] && mesh.points[w[0] as usize].dist(mesh.points[w[1] as usize]) < 1e-12)
        .count();
    assert_eq!(twice, 1, "the top ring passes both copies of one point, once");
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

/// A face of the unit sphere about the origin bounded by a notch below its equator between the meridians u = 1 and
/// u = 2: two arcs of the meridians up from the south pole and the arc of the equator between them, with the
/// vertices at the pole and at the two ends of the arc. The notch itself (`rest` false), whose loop runs back along the
/// pole from u = 1 to u = 2 and is closed; or the rest of the sphere (`rest` true), whose loop runs on along the pole
/// from u = 2 to 1 + 2π, so that its lanes and that side wind once around the sphere.
fn notch_of_a_sphere(rest: bool) -> (World, FaceId) {
    let mut world = World::new();
    let shell = sheet(&mut world, 3);
    let (u0, u1) = (1.0, 2.0);
    let on_equator = |u: f64| Vec3::new(pm_numerics::cos(u), pm_numerics::sin(u), 0.0);
    let pole = world.add_vertex(-Vec3::Z, None, None);
    let [a, b] = [u0, u1].map(|u| world.add_vertex(on_equator(u), None, None));
    // The meridian at u up from the pole: the circle about the origin from −z at t = 0 to the equator at t = π/2.
    let meridian = |world: &mut World, u: f64, end: VertexId| {
        let axis = Vec3::new(pm_numerics::sin(u), -pm_numerics::cos(u), 0.0);
        let frame = Frame::new(Vec3::ZERO, axis, -Vec3::Z).expect("not parallel");
        let edge = world.add_edge(
            Curve::Circle(Circle::new(frame, 1.0)),
            0.0,
            FRAC_PI_2,
            Some(pole),
            Some(end),
            None,
            None,
        );
        (
            edge,
            PCurve::Line2(Line2::new(Vec2::new(u, -FRAC_PI_2), Vec2::new(0.0, 1.0))),
        )
    };
    let (up, up_curve) = meridian(&mut world, u0, a);
    let (down, down_curve) = meridian(&mut world, u1, b);
    let equator = world.add_edge(
        Curve::Circle(Circle::new(frame(0.0), 1.0)),
        u0,
        u1,
        Some(a),
        Some(b),
        None,
        None,
    );
    let equator_curve = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
    let lane = |edge: EdgeId, along: bool, pcurve: &PCurve| LaneSpec {
        edge,
        direction: if along { Direction::Along } else { Direction::Against },
        pcurve: pcurve.clone(),
    };
    // With the face on the left in the parameter plane: around the notch from the pole up at u = 2 or up at u = 1.
    let lanes = if rest {
        vec![
            lane(up, true, &up_curve),
            lane(equator, true, &equator_curve),
            lane(down, false, &down_curve),
        ]
    } else {
        vec![
            lane(down, true, &down_curve),
            lane(equator, false, &equator_curve),
            lane(up, false, &up_curve),
        ]
    };
    let sphere = Surface::Sphere(Sphere::new(frame(0.0), 1.0));
    let face = world.add_face(shell, sphere, Facing::Outward, name(12), None, vec![LoopSpec { lanes }]);
    name_all(&mut world);
    (world, face)
}

#[test]
fn a_loop_that_winds_and_closes_along_a_pole_bounds_the_rest_of_the_sphere() {
    // The notch has the area (u1 − u0) · (sin 0 − sin(−π/2)) = 1, the rest 4π − 1; the lanes of the rest cover a
    // sixth of the turn, and its side along the pole the other five.
    for (rest, area) in [(false, 1.0), (true, 4.0 * PI - 1.0)] {
        let (world, face) = notch_of_a_sphere(rest);
        let winding = world.face(face).loops().next().expect("a loop").uv_winding();
        assert_eq!(winding, (i32::from(rest), 0), "the rest winds once around the sphere");
        let measured = world.face(face).area().expect("the area converges");
        assert!((measured - area).abs() < 1e-9, "{measured} for {area}");
        let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
        assert!(mesh.complete);
        check_orientation(&mesh);
        let meshed: f64 = mesh
            .triangles
            .as_chunks::<3>()
            .0
            .iter()
            .map(|t| {
                let [p, q, r] = t.map(|i| mesh.points[i as usize]);
                (q - p).cross(r - p).length() / 2.0
            })
            .sum();
        // The flat triangles lie inside the sphere, short of its area by at most the share of their sag.
        assert!(
            meshed < area && meshed > area * (1.0 - 4.0 * quality().chord()),
            "{meshed} of {area}"
        );
    }
}

/// A torus about z with the major radius `major` and the minor radius `minor` as a sheet, without the patch
/// u ∈ [π, 2π], v ∈ [π, 2π] (the lower half of the tube on the side of −y), which its one loop bounds: two arcs of the
/// tube at u = π and u = 2π and two arcs of the equators. The face has no loop that bounds it from outside; it winds
/// around the surface in both directions.
fn torus_with_a_hole(world: &mut World, major: f64, minor: f64) -> FaceId {
    let shell = sheet(world, 6);
    let torus = Torus::new(frame(0.0), major, minor);
    let at = |u: f64, v: f64| torus.eval(u, v);
    let corners = [(PI, PI), (TAU, PI), (TAU, TAU), (PI, TAU)];
    let v: Vec<_> = corners
        .iter()
        .map(|&(u, w)| world.add_vertex(at(u, w), None, None))
        .collect();
    // The tube at u: a circle about the centre of the tube there, in the plane through the axis.
    let tube = |u: f64| {
        let radial = Vec3::new(pm_numerics::cos(u), pm_numerics::sin(u), 0.0);
        let normal = radial.cross(Vec3::Z);
        let around = Frame::new(radial * major, normal, radial).expect("not parallel");
        Curve::Circle(Circle::new(around, minor))
    };
    // The equator at v: a circle about the axis in the plane z = 0.
    let equator = |w: f64| Curve::Circle(Circle::new(frame(0.0), major + minor * pm_numerics::cos(w)));
    let mut edge =
        |curve, start: usize, end: usize| world.add_edge(curve, PI, TAU, Some(v[start]), Some(v[end]), None, None);
    let (west, east) = (edge(tube(PI), 0, 3), edge(tube(TAU), 1, 2));
    let (inner, outer) = (edge(equator(PI), 0, 1), edge(equator(TAU), 3, 2));
    let along_v = |u: f64| PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0)));
    let along_u = |w: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, w), Vec2::new(1.0, 0.0)));
    // Clockwise in (u, v), so that the face lies outside the patch.
    let lane = |edge, direction, pcurve| LaneSpec {
        edge,
        direction,
        pcurve,
    };
    let lanes = vec![
        lane(west, Direction::Along, along_v(PI)),
        lane(outer, Direction::Along, along_u(TAU)),
        lane(east, Direction::Against, along_v(TAU)),
        lane(inner, Direction::Against, along_u(PI)),
    ];
    let face = world.add_face(
        shell,
        Surface::Torus(torus),
        Facing::Outward,
        name(15),
        None,
        vec![LoopSpec { lanes }],
    );
    name_all(world);
    face
}

#[test]
fn a_torus_with_a_hole_meshes_completely_however_far_its_domain_wraps() {
    // The radii of the torus of the report this test comes from: a circle turned into a torus and cut by a box below
    // its equator.
    let (major, minor) = (72.9, 28.25);
    let mut world = World::new();
    let face = torus_with_a_hole(&mut world, major, minor);
    assert_eq!(world.deep_check(None), vec![]);
    let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
    assert!(mesh.complete, "the refinement converges");
    check_orientation(&mesh);
    let from_tube = |p: Vec3| {
        let around = pm_numerics::sqrt(p.x * p.x + p.y * p.y) - major;
        (pm_numerics::sqrt(around * around + p.z * p.z) - minor).abs()
    };
    assert!(worst_centre(&mesh, from_tube) <= quality().chord());
    let area: f64 = mesh
        .triangles
        .chunks(3)
        .map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
            (b - a).cross(c - a).length() / 2.0
        })
        .sum();
    // The torus has 4π²·R·r; the patch, a quarter of the turns in u and v, π²·R·r (the cosine of v cancels over
    // half a turn).
    let expected = 3.0 * PI * PI * major * minor;
    assert!((area - expected).abs() < 1e-3 * expected, "{area} against {expected}");
}

/// The band of the torus of `torus_with_a_hole` between the circles about its axis at v = `low` and v = `high`
/// (`high` < `low`: the band runs across v = 2π, from the bottom of the tube over the outside to its top), as a sheet:
/// the lower circle runs +u, the upper −u, each a ring edge without vertices.
fn band_across_two_pi(world: &mut World, major: f64, minor: f64, low: f64, high: f64) -> FaceId {
    let shell = sheet(world, 7);
    let torus = Torus::new(frame(0.0), major, minor);
    let ring = |world: &mut World, v: f64, direction| {
        let circle = Circle::new(frame(minor * pm_numerics::sin(v)), major + minor * pm_numerics::cos(v));
        let edge = world.add_edge(Curve::Circle(circle), 0.0, TAU, None, None, None, None);
        let pcurve = PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)));
        LoopSpec {
            lanes: vec![LaneSpec {
                edge,
                direction,
                pcurve,
            }],
        }
    };
    let loops = vec![
        ring(world, low, Direction::Along),
        ring(world, high, Direction::Against),
    ];
    let face = world.add_face(shell, Surface::Torus(torus), Facing::Outward, name(16), None, loops);
    name_all(world);
    face
}

#[test]
fn a_band_around_a_torus_across_two_pi_meshes_between_its_circles() {
    let (major, minor, low, high) = (3.0, 1.0, 5.5, 0.8);
    let mut world = World::new();
    let face = band_across_two_pi(&mut world, major, minor, low, high);
    assert_eq!(world.deep_check(None), vec![]);
    let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
    assert!(mesh.complete, "the refinement converges");
    check_orientation(&mesh);
    let area: f64 = mesh
        .triangles
        .chunks(3)
        .map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
            (b - a).cross(c - a).length() / 2.0
        })
        .sum();
    // The area element of the torus is r·(R + r·cos v) du dv, over a whole turn in u and v from `low` to `high` + 2π.
    let top = high + TAU;
    let sin = pm_numerics::sin;
    let expected = TAU * minor * (major * (top - low) + minor * (sin(top) - sin(low)));
    // Triangles whose sides lie within the chord of the surface miss its area by about the chord over the smallest
    // radius of curvature, that of the tube: short of it where they span it, beyond it where two fold into a valley
    // across the convex outside of the tube, as Delaunay may choose of two diagonals.
    let short = quality().chord() / minor;
    assert!((area - expected).abs() <= short * expected, "{area} against {expected}");
    // Every point lies in the band: from below the outside of the tube (v = low − 2π) over it up to v = high.
    for p in &mesh.points {
        let around = pm_numerics::sqrt(p.x * p.x + p.y * p.y) - major;
        let v = pm_numerics::atan2(p.z, around);
        assert!(v >= low - TAU - 1e-9 && v <= high + 1e-9, "{p:?} at v = {v}");
    }
}

#[test]
fn a_circle_along_the_bottom_of_a_thin_tube_is_sampled_where_the_feet_of_its_chords_turn() {
    // The bottom circle of a torus with R = 100 and r = 1 (a reported part had R = 309 and r = 3), sampled by its curve
    // alone at the angle of the quality: chords 0.48 inside the circle, within the chord of 1, but their feet lie half
    // a radian around the tube from the bottom. A triangle on such a chord stays too coarse however it is refined, and
    // the refinement ran until its exact predicates overflowed.
    let (major, minor) = (100.0, 1.0);
    let quality = MeshQuality::new(1.0, 0.2);
    let mut world = World::new();
    let face = band_across_two_pi(&mut world, major, minor, 3.0 * FRAC_PI_2, 0.5);
    assert_eq!(world.deep_check(None), vec![]);
    let bottom = world
        .edges()
        .iter()
        .map(|(e, _)| world.edge(e))
        .find(|e| e.curve().eval(0.0).z < -minor / 2.0)
        .expect("the bottom circle");
    let (chord, angle) = (quality.chord(), quality.angle());
    let by_curve = crate::tessellate::edge_samples(bottom, chord, angle, crate::tessellate::SpanSamples::AsNeeded);
    let t = Tessellation::new(&world, quality);
    let samples = t.samples(bottom.id()).expect("samples");
    assert!(
        samples.len() > by_curve.len(),
        "{} samples, {} by the curve alone",
        samples.len(),
        by_curve.len()
    );
    // Every chord at least the chord long has its middle's foot on the tube, around it from the bottom, within the
    // angle: the normal of the tube at the foot of a point at the distance ρ from the axis and the height z points
    // from the centre of the tube (R, 0) towards it.
    for w in samples.windows(2) {
        let (p, q) = (bottom.curve().eval(w[0]), bottom.curve().eval(w[1]));
        if p.dist(q) <= chord {
            continue;
        }
        let m = (p + q) * 0.5;
        let rho = pm_numerics::sqrt(m.x * m.x + m.y * m.y);
        let around = pm_numerics::atan2(m.z, rho - major) + FRAC_PI_2;
        assert!(
            around.abs() <= angle,
            "the foot of the middle of {w:?} lies {around} around the tube"
        );
    }
    let mesh = t.face(face).expect("a mesh");
    assert!(mesh.complete, "the refinement converges");
    assert_meshes_meet(&world, &t);
}

/// The band of a torus about z between its tube circles at u = 0 and u = `angle`, as a sweep along an arc leaves it:
/// the curves of both circles run over v from `from` on (−π/2 is the bottom of the tube, 0 its outside).
fn band_along_an_arc(world: &mut World, major: f64, minor: f64, angle: f64, from: f64) -> FaceId {
    let shell = sheet(world, 8);
    let torus = Torus::new(frame(0.0), major, minor);
    let ring = |world: &mut World, u: f64, direction| {
        let radial = Vec3::new(pm_numerics::cos(u), pm_numerics::sin(u), 0.0);
        // The circle of the tube at u, at its parameter t at v = t + `from`: it starts there.
        let start = radial * pm_numerics::cos(from) + Vec3::Z * pm_numerics::sin(from);
        let around = Frame::new(radial * major, radial.cross(Vec3::Z), start).expect("not parallel");
        let edge = world.add_edge(
            Curve::Circle(Circle::new(around, minor)),
            0.0,
            TAU,
            None,
            None,
            None,
            None,
        );
        let pcurve = PCurve::Line2(Line2::new(Vec2::new(u, from), Vec2::new(0.0, 1.0)));
        LoopSpec {
            lanes: vec![LaneSpec {
                edge,
                direction,
                pcurve,
            }],
        }
    };
    let loops = vec![
        ring(world, 0.0, Direction::Against),
        ring(world, angle, Direction::Along),
    ];
    let face = world.add_face(shell, Surface::Torus(torus), Facing::Outward, name(17), None, loops);
    name_all(world);
    face
}

#[test]
fn a_band_along_an_arc_around_the_tube_of_a_torus_meshes_outward() {
    // The torus of the report this test comes from (a circle of radius 45.73 swept along an arc of radius 75.41 by
    // 110.5°): over the whole turn of its tube from its bottom, the circles about the axis are curved most on its
    // inside, which a metric from the bottom, the top and the bottom again would not see.
    let (major, minor, angle) = (75.41067180484976, 45.73307265597374, 1.92934952817084);
    let mut world = World::new();
    let face = band_along_an_arc(&mut world, major, minor, angle, -FRAC_PI_2);
    assert_eq!(world.deep_check(None), vec![]);
    let quality = MeshQuality::new(0.05, 0.2);
    let mesh = Tessellation::new(&world, quality).face(face).expect("a mesh").clone();
    assert!(mesh.complete, "the refinement converges");
    check_orientation(&mesh);
    let area: f64 = mesh
        .triangles
        .chunks(3)
        .map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
            (b - a).cross(c - a).length() / 2.0
        })
        .sum();
    // By Pappus the band has the area 2π·r·R·θ; its triangles within the chord of the surface fall short of it by
    // about the chord over the smallest radius of curvature, that of the inside of the tube, R − r.
    let expected = TAU * minor * major * angle;
    let short = quality.chord() / (major - minor);
    assert!(
        area <= expected && area >= (1.0 - short) * expected,
        "{area} against {expected}"
    );
}

#[test]
fn a_band_along_an_arc_around_a_torus_meshes_into_triangles_well_shaped_in_space() {
    // The torus of the report this test comes from: a step in u is four times shorter on the inside of the tube than
    // on the outside, and triangles Delaunay in a plane with one scale per direction were fans of slivers there.
    let (major, minor, angle) = (75.41067180484976, 45.73307265597374, 1.92934952817084);
    let mut world = World::new();
    let face = band_along_an_arc(&mut world, major, minor, angle, -FRAC_PI_2);
    let mesh = Tessellation::new(&world, MeshQuality::new(0.05, 0.2))
        .face(face)
        .expect("a mesh")
        .clone();
    assert!(mesh.complete, "the refinement converges");
    // The smallest angle Delaunay refinement guarantees in the plane where it splits a triangle whose circumradius
    // exceeds √2 times its shortest side (Ruppert): arcsin(1 / (2√2)), about 20.7°. Triangles at the lanes, whose
    // points the refinement does not move, and where the surface bends the plane of the triangle may stay below it,
    // but not one in ten.
    let bound = pm_numerics::asin(1.0 / (2.0 * pm_numerics::sqrt(2.0)));
    let triangles = mesh.triangles.len() / 3;
    let thin = mesh
        .triangles
        .chunks(3)
        .filter(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
            let angle = |p: Vec3, q: Vec3, r: Vec3| (q - p).angle(r - p);
            angle(a, b, c).min(angle(b, c, a)).min(angle(c, a, b)) < bound
        })
        .count();
    assert!(
        thin * 10 < triangles,
        "{thin} of {triangles} triangles have an angle below {bound}"
    );
}

/// A square of side 4 in the plane z = 0 as a sheet, with a circular hole of radius 1 in its middle.
fn square_with_a_hole(world: &mut World) -> FaceId {
    square_with_a_hole_at(world, Vec2::new(2.0, 2.0))
}

/// The square [0, 4]² in the plane z = 0 as a sheet with a hole of radius 1 about `centre`.
fn square_with_a_hole_at(world: &mut World, centre: Vec2) -> FaceId {
    square_with_holes_at(world, &[centre])
}

/// The square [0, 4]² in the plane z = 0 as a sheet with a hole of radius 1 about each of `centres`, each a ring of
/// one edge without a vertex; its edges are the four sides from the corner (0, 0) counterclockwise, then the holes.
pub(crate) fn square_with_holes_at(world: &mut World, centres: &[Vec2]) -> FaceId {
    let rings = centres
        .iter()
        .map(|&centre| {
            let around = Frame::new(Vec3::new(centre.x, centre.y, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
            let pcurve = PCurve::Circle2(pm_geometry::Circle2::new(
                pm_geometry::Frame2::new(centre, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)),
                1.0,
            ));
            (Curve::Circle(Circle::new(around, 1.0)), pcurve, (0.0, TAU), false)
        })
        .collect();
    square_with_rings(world, rings)
}

/// The square [0, 4]² in the plane z = 0 as a sheet with a hole bounded by each of `rings`: one edge of its curve over
/// its range, its lane against it on its curve of the plane (x, y); without a vertex (a ring), or, where the flag is
/// set, closed at one vertex at the point of the curve at its start. Its edges are the four sides from the corner
/// (0, 0) counterclockwise, then the holes.
fn square_with_rings(world: &mut World, rings: Vec<(Curve, PCurve, (f64, f64), bool)>) -> FaceId {
    let shell = sheet(world, 5);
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
    let mut loops = vec![LoopSpec { lanes: outer }];
    for (curve, pcurve, (t0, t1), at_vertex) in rings {
        let vertex = at_vertex.then(|| world.add_vertex(curve.eval(t0), None, None));
        let hole = world.add_edge(curve, t0, t1, vertex, vertex, None, None);
        let lanes = vec![LaneSpec {
            edge: hole,
            direction: Direction::Against,
            pcurve,
        }];
        loops.push(LoopSpec { lanes });
    }
    let plane = Surface::Plane(Plane::new(frame(0.0)));
    let face = world.add_face(shell, plane, Facing::Outward, name(14), None, loops);
    name_all(world);
    face
}

#[test]
fn a_square_with_a_hole() {
    let mut world = World::new();
    let face = square_with_a_hole(&mut world);
    let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
    check_orientation(&mesh);
    let area = mesh_area(&mesh);
    let expected = 16.0 - std::f64::consts::PI;
    assert!((area - expected).abs() < 0.05, "the hole is left out: {area}");
    assert!(
        mesh.points
            .iter()
            .all(|p| p.dist(Vec3::new(2.0, 2.0, 0.0)) >= 1.0 - 1e-9)
    );
    assert_eq!(mesh.edges.len(), 5);
    // A plane is the triangulation of its rim: every point of its mesh is a point of one of its edges.
    let on_boundary: std::collections::BTreeSet<u32> =
        mesh.edges.iter().flat_map(|e| e.indices.iter().copied()).collect();
    assert_eq!(on_boundary.len(), mesh.points.len(), "no point inside the square");
}

#[test]
fn a_hole_whose_edge_crosses_itself_is_told_and_one_that_touches_itself_is_not() {
    // A cubic that starts and ends at (2, 1) and is mirrored at x = 2: an hourglass about (2, 2) whose sides are `gap`
    // apart at the waist.
    let hourglass = |gap: f64| {
        let right = [
            (1.0, 0.0),
            (1.2, 0.5),
            (0.3, 1.0),
            (-0.15, 1.5),
            (0.3, 2.0),
            (1.2, 2.5),
            (1.0, 3.0),
        ];
        let mut points = vec![Vec2::new(2.0, 0.5)];
        points.extend(right.iter().map(|&(x, y)| Vec2::new(2.0 + x + gap / 2.0, 0.5 + y)));
        points.extend(
            right
                .iter()
                .rev()
                .map(|&(x, y)| Vec2::new(2.0 - x - gap / 2.0, 0.5 + y)),
        );
        points.push(points[0]);
        let mut knots = vec![0.0; 4];
        knots.extend((1..13).map(f64::from));
        knots.extend([13.0; 4]);
        let knots = Arc::new(KnotVector::new(3, knots, false).expect("knots of 13 pieces"));
        let weights = vec![1.0; points.len()];
        let in_space = points.iter().map(|p| Vec3::new(p.x, p.y, 0.0)).collect();
        let curve = NurbsCurve::new(knots.clone(), in_space, weights.clone()).expect("regular");
        let pcurve = NurbsCurve2::new(knots, points, weights).expect("regular");
        (
            Curve::Nurbs(Arc::new(curve)),
            PCurve::Nurbs2(Arc::new(pcurve)),
            (0.0, 13.0),
            true,
        )
    };
    let found = |gap: f64| {
        let mut world = World::new();
        let face = square_with_rings(&mut world, vec![hourglass(gap)]);
        world.face(face).loop_crossings()
    };
    assert_eq!(found(0.5), vec![]);
    assert_eq!(found(0.0), vec![]);
    let crossed = found(-0.2);
    assert!(
        matches!(crossed[..], [DeepCheckError::EdgeCrossesItself { .. }]),
        "{crossed:?}"
    );
}

/// The area of the triangles of `mesh`.
fn mesh_area(mesh: &FaceMesh) -> f64 {
    mesh.triangles
        .chunks(3)
        .map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
            (b - a).cross(c - a).length() / 2.0
        })
        .sum()
}

#[test]
fn holes_that_touch_each_other_or_a_side_of_their_face_in_a_point_mesh() {
    // Two holes of radius 1 that touch each other in the middle of the square, at a point where neither has a sample of
    // its own, and at one where both have, a quadrant point; two that touch besides the sides x = 0 and x = 4, straight
    // lines without a sample inside.
    let between = |angle: f64| {
        let d = Vec2::new(cos(angle), sin(angle));
        [Vec2::new(2.0, 2.0) - d, Vec2::new(2.0, 2.0) + d]
    };
    for (centres, touches) in [
        (between(0.5), 1),
        (between(1.0), 1),
        (between(FRAC_PI_4), 1),
        ([Vec2::new(1.0, 2.0), Vec2::new(3.0, 2.0)], 3),
    ] {
        let mut world = World::new();
        let face = square_with_holes_at(&mut world, &centres);
        for quality in [quality(), MeshQuality::new(0.001, 0.1)] {
            let mesh = Tessellation::new(&world, quality).face(face).expect("a mesh").clone();
            check_orientation(&mesh);
            assert!(mesh.complete);
            let expected = 16.0 - TAU;
            assert!(
                (mesh_area(&mesh) - expected).abs() < 2.0 * TAU * quality.chord(),
                "both holes are left out for {centres:?}"
            );
            // Beside the four corners only the touches lie on two of the edges, and only where an edge has a sample
            // there: elsewhere the polygons of the holes, which lie inside their circles, do not reach the touch.
            let mut on: std::collections::BTreeMap<u32, usize> = std::collections::BTreeMap::new();
            for edge in &mesh.edges {
                let points: std::collections::BTreeSet<u32> = edge.indices.iter().copied().collect();
                points.into_iter().for_each(|i| *on.entry(i).or_default() += 1);
            }
            assert!(on.values().filter(|&&edges| edges > 1).count() <= 4 + touches);
        }
        let region = crate::tessellate::PlaneRegion::new(world.face(face), quality());
        let area: f64 = region.triangles().map(|[a, b, c]| (b - a).cross(c - a) / 2.0).sum();
        assert!((area - (16.0 - TAU)).abs() < 2.0 * TAU * quality().chord());
    }
}

#[test]
fn a_face_that_ends_in_a_cusp_meshes() {
    // Between y = x²/10 and y = x²/10 + 3x³/10 over [0, 1], which leave the corner at (0, 0) with one direction and one
    // curvature: beside it their polygons cross at every chord unless their samples match. The upper curve has spans of
    // a hundredth of its length there, whose boundaries are samples; the lower one is a single span.
    let mut world = World::new();
    let shell = sheet(&mut world, 5);
    let cubic = |c: f64, breaks: &[f64]| {
        let (lower, upper) = (vec![0.0; 4], vec![1.0; 4]);
        let knots: Vec<f64> = lower.into_iter().chain(breaks.iter().copied()).chain(upper).collect();
        // The blossom of x and of y = x²/10 + c x³ at three knots in a row.
        let points: Vec<Vec2> = knots[1..knots.len() - 1]
            .windows(3)
            .map(|k| {
                let (s, p, q) = (
                    k[0] + k[1] + k[2],
                    k[0] * k[1] + k[1] * k[2] + k[2] * k[0],
                    k[0] * k[1] * k[2],
                );
                Vec2::new(s / 3.0, p / 30.0 + c * q)
            })
            .collect();
        let lifted = points.iter().map(|p| Vec3::new(p.x, p.y, 0.0)).collect();
        let knots = Arc::new(KnotVector::new(3, knots, false).expect("knots of a cubic"));
        (
            Curve::Nurbs(Arc::new(
                NurbsCurve::new(knots.clone(), lifted, Vec::new()).expect("a cubic"),
            )),
            PCurve::Nurbs2(Arc::new(NurbsCurve2::new(knots, points, Vec::new()).expect("a cubic"))),
        )
    };
    let fine: Vec<f64> = (1..=20).map(|k| f64::from(k) / 100.0).collect();
    let (low, high) = (cubic(0.0, &[]), cubic(0.3, &fine));
    let v = [Vec3::ZERO, Vec3::new(1.0, 0.1, 0.0), Vec3::new(1.0, 0.4, 0.0)].map(|p| world.add_vertex(p, None, None));
    let lane =
        |world: &mut World, (curve, pcurve): (Curve, PCurve), to: f64, (a, b): (usize, usize), direction| LaneSpec {
            edge: world.add_edge(curve, 0.0, to, Some(v[a]), Some(v[b]), None, None),
            direction,
            pcurve,
        };
    let side = (
        Curve::Line(Line::new(Vec3::new(1.0, 0.1, 0.0), Vec3::Y)),
        PCurve::Line2(Line2::new(Vec2::new(1.0, 0.1), Vec2::new(0.0, 1.0))),
    );
    let lanes = vec![
        lane(&mut world, low, 1.0, (0, 1), Direction::Along),
        lane(&mut world, side, 0.3, (1, 2), Direction::Along),
        lane(&mut world, high, 1.0, (0, 2), Direction::Against),
    ];
    let plane = Surface::Plane(Plane::new(frame(0.0)));
    let face = world.add_face(shell, plane, Facing::Outward, name(14), None, vec![LoopSpec { lanes }]);
    name_all(&mut world);
    let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
    check_orientation(&mesh);
    assert!((mesh_area(&mesh) - 0.3 / 4.0).abs() < 2.0 * quality().chord());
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
    assert_eq!(second.face(b).expect("b").edges[0].edge, edge);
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

/// The round of radius 1.2 of the rim of an elliptic boss (wall the extrusion along z of the ellipse with the semi-axes
/// 10 along x and 4 along y, top z = 10), over [−0.3, 0.3] of the rim about its vertex on x, not folded. There the rim
/// bends with the radius b² / a = 1.6, the centre of the ball runs on its offset by the radius, bent with
/// 1 / (1.6 − 1.2) = 2.5, more tightly than the radius (r · κ = 3): the surface folds where its cross section faces the
/// centre of curvature of the rim, without collapsing to a point as on a rotation.
fn tight_rim_round() -> Surface {
    let ellipse = |z: f64| Curve::Ellipse(Ellipse::new(frame(z), 10.0, 4.0));
    let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(ellipse(0.0), Vec3::Z)));
    let top = Surface::Plane(Plane::new(frame(10.0)));
    let start = -0.3;
    let on_top = top.uv_of(ellipse(10.0).eval(start), Vec2::ZERO).expect("a plane");
    Surface::Blend(Arc::new(
        BlendSurface::new(
            BlendSupport::Surface(wall, NormalSide::Negative),
            BlendSupport::Surface(top, NormalSide::Negative),
            Arc::new(BlendSection::circular(Law::Constant(1.2))),
            ellipse(10.0),
            start,
            -start,
            BlendStart::Edge([Vec2::new(start, 10.0), on_top]),
        )
        .expect("a cross section everywhere"),
    ))
}

/// A sheet of the one face [u0, u1] × [v0, v1] of `surface`, bounded by its parameter lines, everything named.
pub(crate) fn rectangle_on(surface: Surface, (u0, u1): (f64, f64), (v0, v1): (f64, f64)) -> (World, FaceId) {
    let mut world = World::new();
    let shell = sheet(&mut world, 4);
    let line = |axis: ParameterAxis, at: f64| surface.parameter_line(axis, at).expect("a parameter line");
    let corner = |w: &mut World, u: f64, v: f64| w.add_vertex(surface.eval(u, v), None, None);
    let (a, b, c, d) = (
        corner(&mut world, u0, v0),
        corner(&mut world, u1, v0),
        corner(&mut world, u1, v1),
        corner(&mut world, u0, v1),
    );
    let bottom = world.add_edge(line(ParameterAxis::U, v0), u0, u1, Some(a), Some(b), None, None);
    let right = world.add_edge(line(ParameterAxis::V, u1), v0, v1, Some(b), Some(c), None, None);
    let top = world.add_edge(line(ParameterAxis::U, v1), u0, u1, Some(d), Some(c), None, None);
    let left = world.add_edge(line(ParameterAxis::V, u0), v0, v1, Some(a), Some(d), None, None);
    let along_u = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)));
    let along_v = |u: f64| PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0)));
    let lane = |edge, direction, pcurve| LaneSpec {
        edge,
        direction,
        pcurve,
    };
    let lanes = vec![
        lane(bottom, Direction::Along, along_u(v0)),
        lane(right, Direction::Along, along_v(u1)),
        lane(top, Direction::Against, along_u(v1)),
        lane(left, Direction::Against, along_v(u0)),
    ];
    let face = world.add_face(
        shell,
        surface,
        Facing::Outward,
        name(13),
        None,
        vec![LoopSpec { lanes }],
    );
    name_all(&mut world);
    (world, face)
}

#[test]
fn the_fold_check_finds_a_face_that_folds_its_surface_and_no_fold_beside_it() {
    let round = tight_rim_round();
    // At the vertex of the rim the normal S_u × S_v points along the radius vector of the cross section at the shoulder
    // (v = 0, the point nearest to the rim) and against it where the cross section faces the centre of curvature of the
    // rim (v = π), beyond the fold.
    let along_radius = |v: f64| {
        let d = round.derivatives(0.0, v, 1);
        let radius = d.at(0, 0) - (round.eval(0.0, v) + round.eval(0.0, v + PI)) * 0.5;
        d.at(1, 0).cross(d.at(0, 1)).dot(radius)
    };
    assert!(along_radius(0.0) > 0.0 && along_radius(PI) < 0.0 || along_radius(0.0) < 0.0 && along_radius(PI) > 0.0);
    let (world, face) = rectangle_on(round.clone(), (-0.2, 0.2), (-3.0, 3.0));
    assert_eq!(world.deep_check(None), vec![], "the full check does not look for folds");
    let folds = world.fold_check(None);
    assert!(
        matches!(folds[..], [DeepCheckError::FaceFolds { face: f, .. }] if f == face),
        "the band facing the centre of curvature folds: {folds:?}"
    );
    // The band about the shoulder lies before the fold.
    let (world, _) = rectangle_on(round, (-0.2, 0.2), (-0.5, 0.5));
    assert_eq!(world.fold_check(None), vec![]);
}

/// Whether the fold check finds the face [u0, u1] × [v0, v1] of the offset of `base` by `distance` folded.
fn offset_folds(base: &Surface, distance: f64, u: (f64, f64), v: (f64, f64)) -> bool {
    let offset = Surface::Offset(Arc::new(OffsetSurface::on(base.clone(), distance).expect("an offset")));
    let (world, face) = rectangle_on(offset, u, v);
    match world.fold_check(None)[..] {
        [] => false,
        [DeepCheckError::FaceFolds { face: folded, .. }] => folded == face,
        ref other => panic!("a fold of the one face at most: {other:?}"),
    }
}

/// `distance` along the normal of `surface` at (u, v) or against it, whichever leads towards `centre`.
fn towards(surface: &Surface, (u, v): (f64, f64), centre: Vec3, distance: f64) -> f64 {
    let ahead = (centre - surface.eval(u, v)).dot(surface.normal(u, v)) > 0.0;
    if ahead { distance } else { -distance }
}

#[test]
fn the_fold_check_finds_an_offset_past_the_axis_of_a_cylinder() {
    // The side of a circle of radius 5 as an extrusion. Its offset is turned over everywhere past the axis, and no two
    // of its normals point apart.
    let circle = Curve::Circle(Circle::new(frame(0.0), 5.0));
    let side = Surface::Extrusion(Arc::new(ExtrusionSurface::new(circle, Vec3::Z)));
    let folds = |distance: f64| {
        let inwards = towards(&side, (0.5, 0.0), Vec3::ZERO, distance);
        offset_folds(&side, inwards, (0.1, 1.4), (0.0, 3.0))
    };
    assert!(!folds(3.0) && !folds(4.99), "short of the axis");
    assert!(folds(5.0), "on the axis");
    assert!(folds(7.0), "past the axis");
    assert!(!folds(-7.0), "away from the axis");
}

#[test]
fn the_fold_check_finds_an_offset_of_a_torus_past_one_of_its_two_centres() {
    // A ring of radius 10 of a circle of radius 3, over its outer half (v around 0) and its inner half (v around π).
    let ring = Torus::new(frame(0.0), 10.0, 3.0);
    let fitted = |v: (f64, f64)| {
        let breaks = |(from, to): (f64, f64)| (0..=8).map(|k| from + (to - from) * f64::from(k) / 8.0).collect();
        let (surface, _) =
            NurbsSurface::fit(breaks((0.0, 1.0)), breaks(v), [false; 2], |u, v| Ok(ring.eval(u, v))).expect("fits");
        Surface::Nurbs(Arc::new(surface))
    };
    let circle_at = |u: f64| Vec3::new(10.0 * cos(u), 10.0 * sin(u), 0.0);
    let outer = fitted((-1.0, 1.0));
    let into = |distance: f64| {
        let inwards = towards(&outer, (0.5, 0.0), circle_at(0.5), distance);
        offset_folds(&outer, inwards, (0.1, 0.9), (-0.8, 0.8))
    };
    assert!(!into(2.0), "short of the centre of the circle");
    assert!(into(4.0), "past it, and short of the axis of the ring");
    let inner = fitted((PI - 1.0, PI + 1.0));
    let out = |distance: f64| {
        let outwards = -towards(&inner, (0.5, PI), circle_at(0.5), distance);
        offset_folds(&inner, outwards, (0.1, 0.9), (PI - 0.8, PI + 0.8))
    };
    assert!(!out(6.0), "short of the axis of the ring, 7 from its inner side");
    assert!(out(8.0), "past it");
}

#[test]
fn the_fold_check_finds_the_tight_place_of_a_fitted_surface_inside_the_face_and_none_just_beyond_it() {
    // The graph z = x² / 2 as a NURBS surface, bent along x by the radius (1 + x²) to the power of 1.5: by 2 at
    // |x| = 0.76642, more tightly between.
    let breaks = vec![-4.0, -2.0, 0.0, 2.0, 4.0];
    let (bowl, _) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| {
        Ok(Vec3::new(x, y, 0.5 * x * x))
    })
    .expect("fits");
    let bowl = Surface::Nurbs(Arc::new(bowl));
    let inwards = towards(&bowl, (0.0, 0.0), Vec3::Z, 2.0);
    let folds = |x: (f64, f64)| offset_folds(&bowl, inwards, x, (-1.0, 1.0));
    assert!(folds((-3.0, 3.0)), "the tight place in the middle of the face");
    assert!(folds((0.76, 3.0)), "its rim within the face");
    assert!(!folds((0.767, 3.0)), "its rim just beyond the face");
    assert!(!folds((-3.0, -0.767)), "on the other side");
    assert!(folds((-0.5, 0.5)), "wholly within the tight place");
    // The other way there is no centre of curvature.
    assert!(!offset_folds(&bowl, -inwards, (-3.0, 3.0), (-1.0, 1.0)));
}

#[test]
fn the_fold_check_of_some_faces_is_that_of_the_body_for_them() {
    let round = tight_rim_round();
    let (world, face) = rectangle_on(round, (-0.2, 0.2), (-3.0, 3.0));
    assert_eq!(world.fold_check_faces(&[face]), world.fold_check(None));
    assert_eq!(world.fold_check_faces(&[]), vec![]);
}

/// The ring of a cylinder of radius 1 in two half circles, the second one placed `shift` along u in the parameter
/// plane; the face and the loop of it.
fn ring_in_halves(world: &mut World, shift: f64) -> FaceId {
    let shell = sheet(world, 7);
    let circle = Curve::Circle(Circle::new(frame(0.0), 1.0));
    let start = world.add_vertex(Vec3::X, None, None);
    let opposite = world.add_vertex(-Vec3::X, None, None);
    let first = world.add_edge(circle.clone(), 0.0, PI, Some(start), Some(opposite), None, None);
    let second = world.add_edge(circle, PI, TAU, Some(opposite), Some(start), None, None);
    let along = |u: f64| PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::new(1.0, 0.0)));
    let lanes = vec![
        LaneSpec {
            edge: first,
            direction: Direction::Along,
            pcurve: along(0.0),
        },
        LaneSpec {
            edge: second,
            direction: Direction::Along,
            pcurve: along(shift),
        },
    ];
    let cylinder = Surface::Cylinder(Cylinder::new(frame(0.0), 1.0));
    world.add_face(
        shell,
        cylinder,
        Facing::Outward,
        name(16),
        None,
        vec![LoopSpec { lanes }],
    )
}

#[test]
fn a_lane_a_period_off_the_one_before_it_is_a_loop_that_is_not_chained() {
    let mut chained = World::new();
    ring_in_halves(&mut chained, 0.0);
    name_all(&mut chained);
    assert_eq!(chained.deep_check(None), vec![]);
    let mut shifted = World::new();
    let face = ring_in_halves(&mut shifted, TAU);
    name_all(&mut shifted);
    let r#loop = shifted.face(face).loops().next().expect("a loop").id();
    assert_eq!(
        shifted.deep_check(None),
        vec![DeepCheckError::LoopNotChained { r#loop }]
    );
}

#[test]
fn the_full_check_reports_a_loop_on_a_torus_whose_side_it_cannot_tell() {
    // A loop of winding (0, 0) out along a line of the parameter plane and back along the same line encloses no area:
    // nothing says whether it bounds its face from outside, and with that the genus of the shell stays open.
    let mut world = World::new();
    let body = world.add_body(BodyKind::Sheet, Name::numbered(None, Token::Body, 1));
    let shell = world.add_shell(body);
    let torus = Surface::Torus(Torus::new(frame(0.0), 3.0, 1.0));
    let line = PCurve::Line2(Line2::new(Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0)));
    let curve = Curve::Surface(Arc::new(SurfaceCurve::new(torus.clone(), line.clone())));
    let (a, b) = (
        world.add_vertex(curve.eval(0.0), None, None),
        world.add_vertex(curve.eval(1.0), None, None),
    );
    let out = world.add_edge(curve.clone(), 0.0, 1.0, Some(a), Some(b), None, None);
    let back = world.add_edge(curve, 0.0, 1.0, Some(a), Some(b), None, None);
    let lane = |edge, direction| LaneSpec {
        edge,
        direction,
        pcurve: line.clone(),
    };
    let lanes = vec![lane(out, Direction::Along), lane(back, Direction::Against)];
    let face = Name::numbered(None, Token::Face, 1);
    world.add_face(shell, torus, Facing::Outward, face, None, vec![LoopSpec { lanes }]);
    name_all(&mut world);
    let found = world.deep_check(None);
    assert!(
        found.iter().any(|e| matches!(e, DeepCheckError::LoopUndecided { .. })),
        "{found:?}"
    );
}

#[test]
fn the_check_of_single_faces_is_the_part_of_the_full_check_that_looks_at_them() {
    // A valid square: nothing, for its face as for the body. The unnamed edges of an operation are no matter of the
    // faces: the full check stops at them, the check of the faces does not ask.
    let mut world = World::new();
    square(&mut world, 1.0, Facing::Outward);
    let faces: Vec<FaceId> = world.faces().iter().map(|(f, _)| f).collect();
    assert_eq!(world.check_faces(&faces), vec![]);
    name_all(&mut world);
    assert_eq!(world.check_faces(&faces), world.deep_check(None));
    // A square of edges below the minimum size: the same four errors from both, and none for no face.
    let mut tiny = World::new();
    square(&mut tiny, 5e-5, Facing::Outward);
    name_all(&mut tiny);
    let faces: Vec<FaceId> = tiny.faces().iter().map(|(f, _)| f).collect();
    let short = tiny.check_faces(&faces);
    assert_eq!(short.len(), 4);
    assert_eq!(short, tiny.deep_check(None));
    assert_eq!(tiny.check_faces(&[]), vec![]);
    // A face named twice is checked once.
    assert_eq!(tiny.check_faces(&[faces[0], faces[0]]), short);
}

/// A sheet in the plane z = 0 of one face with a loop per polygon of `polygons`, each through its corners in their
/// order and back to the first, a line from corner to corner with a vertex at every corner; every lane along its edge.
/// The edges in the order of the polygons and their corners: from the corner i to the corner i + 1.
fn polygons(world: &mut World, polygons: &[&[Vec2]]) -> (FaceId, Vec<EdgeId>) {
    let shell = sheet(world, 6);
    let mut loops = Vec::new();
    let mut edges = Vec::new();
    for corners in polygons {
        let n = corners.len();
        let v: Vec<_> = corners
            .iter()
            .map(|p| world.add_vertex(Vec3::new(p.x, p.y, 0.0), None, None))
            .collect();
        let mut lanes = Vec::new();
        for i in 0..n {
            let (a, b) = (corners[i], corners[(i + 1) % n]);
            let length = (b - a).length();
            let d = (b - a) * (1.0 / length);
            let e = world.add_edge(
                Curve::Line(Line::new(Vec3::new(a.x, a.y, 0.0), Vec3::new(d.x, d.y, 0.0))),
                0.0,
                length,
                Some(v[i]),
                Some(v[(i + 1) % n]),
                None,
                None,
            );
            edges.push(e);
            lanes.push(LaneSpec {
                edge: e,
                direction: Direction::Along,
                pcurve: PCurve::Line2(Line2::new(a, d)),
            });
        }
        loops.push(LoopSpec { lanes });
    }
    let plane = Surface::Plane(Plane::new(frame(0.0)));
    let face = world.add_face(shell, plane, Facing::Outward, name(15), None, loops);
    name_all(world);
    (face, edges)
}

/// The square [0, `s`]² of [`square`] whose sides run past both of their corners by `past`, to which the vertices
/// there allow `tol`: the sides cross each other `past` from their ends.
fn square_past_its_corners(world: &mut World, s: f64, past: f64, tol: f64) -> FaceId {
    let shell = sheet(world, 7);
    let corners = [
        Vec2::new(0.0, 0.0),
        Vec2::new(s, 0.0),
        Vec2::new(s, s),
        Vec2::new(0.0, s),
    ];
    let v: Vec<_> = corners
        .iter()
        .map(|p| world.add_vertex(Vec3::new(p.x, p.y, 0.0), Some(tol), None))
        .collect();
    let mut lanes = Vec::new();
    for i in 0..4 {
        let d = (corners[(i + 1) % 4] - corners[i]) * (1.0 / s);
        let start = corners[i] - d * past;
        let e = world.add_edge(
            Curve::Line(Line::new(Vec3::new(start.x, start.y, 0.0), Vec3::new(d.x, d.y, 0.0))),
            0.0,
            s + 2.0 * past,
            Some(v[i]),
            Some(v[(i + 1) % 4]),
            None,
            None,
        );
        lanes.push(LaneSpec {
            edge: e,
            direction: Direction::Along,
            pcurve: PCurve::Line2(Line2::new(start, d)),
        });
    }
    let plane = Surface::Plane(Plane::new(frame(0.0)));
    let face = world.add_face(shell, plane, Facing::Outward, name(16), None, vec![LoopSpec { lanes }]);
    name_all(world);
    face
}

/// The findings of the full check of `world` that concern the loops of a face: that they lie on each other or cross.
fn loop_findings(world: &World) -> Vec<DeepCheckError> {
    world
        .deep_check(None)
        .into_iter()
        .filter(|e| {
            matches!(
                e,
                DeepCheckError::LoopsCoincide { .. }
                    | DeepCheckError::LoopsCross { .. }
                    | DeepCheckError::CrossingUndecided { .. }
            )
        })
        .collect()
}

#[test]
fn an_edge_that_runs_back_over_another_of_its_face_crosses_it() {
    // A rectangle of 10 × 8 with a notch in its right side between y = 4 and 6, whose upper corner is drawn down past
    // the notch to y = 2: the edge from (10, 6) to (10, 2) runs back over the notch and over the edge from (10, 0) to
    // (10, 4), from y = 4 to 2, where it ends inside that edge. The two share no vertex, and no point of either lies
    // across the other: the boundary of the face runs twice over one line.
    let at = |x: f64, y: f64| Vec2::new(x, y);
    let mut world = World::new();
    let (face, edges) = polygons(
        &mut world,
        &[&[
            at(0.0, 0.0),
            at(10.0, 0.0),
            at(10.0, 4.0),
            at(8.0, 4.0),
            at(8.0, 6.0),
            at(10.0, 6.0),
            at(10.0, 2.0),
            at(0.0, 2.0),
        ]],
    );
    let (up, back) = (edges[1], edges[5]);
    assert_eq!(
        world.face(face).loop_crossings(),
        vec![DeepCheckError::LoopsCross {
            face,
            edges: [up, back]
        }]
    );
    // With the corner left at (10, 8) the face is the rectangle with its notch: no edge runs over another.
    let mut whole = World::new();
    let (face, _) = polygons(
        &mut whole,
        &[&[
            at(0.0, 0.0),
            at(10.0, 0.0),
            at(10.0, 4.0),
            at(8.0, 4.0),
            at(8.0, 6.0),
            at(10.0, 6.0),
            at(10.0, 8.0),
            at(0.0, 8.0),
        ]],
    );
    assert_eq!(whole.face(face).loop_crossings(), vec![]);
}

#[test]
fn two_edges_that_leave_a_vertex_along_one_line_meet_at_that_vertex_alone() {
    // The right side of a square in two edges, split at its middle: the two lie on one line and meet at the vertex
    // between them, where the stretch they have within their tolerances belongs to the vertex.
    let at = |x: f64, y: f64| Vec2::new(x, y);
    let mut world = World::new();
    let (face, _) = polygons(
        &mut world,
        &[&[at(0.0, 0.0), at(4.0, 0.0), at(4.0, 2.0), at(4.0, 4.0), at(0.0, 4.0)]],
    );
    assert_eq!(world.face(face).loop_crossings(), vec![]);
    assert_eq!(world.deep_check(None), vec![]);
}

#[test]
fn a_hole_across_a_side_of_its_face_crosses_it() {
    // The hole of radius 1 about (0.5, 2) crosses the side x = 0 at y = 2 ± √0.75, inside both edges. The square is
    // found to cross wherever the hole lies across its boundary, and nowhere else.
    let mut world = World::new();
    let face = square_with_a_hole_at(&mut world, Vec2::new(0.5, 2.0));
    let edges: Vec<EdgeId> = world.edges().iter().map(|(e, _)| e).collect();
    let (left, hole) = (edges[3], edges[4]);
    assert_eq!(
        world.deep_check(None),
        vec![DeepCheckError::LoopsCross {
            face,
            edges: [hole, left]
        }]
    );
    let mut inside = World::new();
    square_with_a_hole_at(&mut inside, Vec2::new(2.0, 2.0));
    assert_eq!(inside.deep_check(None), vec![]);
}

#[test]
fn the_crossings_of_the_loops_of_a_face_are_those_the_full_check_finds_for_it() {
    // The square with a hole across its side, with one inside it, and with two holes that overlap: asked of the face
    // alone, the findings are those of the full check of the world, which has no other.
    for holes in [
        vec![Vec2::new(0.5, 2.0)],
        vec![Vec2::new(2.0, 2.0)],
        vec![Vec2::new(1.5, 2.0), Vec2::new(2.5, 2.0)],
        vec![Vec2::new(1.0, 2.0), Vec2::new(3.0, 2.0)],
    ] {
        let mut world = World::new();
        let face = square_with_holes_at(&mut world, &holes);
        assert_eq!(world.face(face).loop_crossings(), world.deep_check(None), "{holes:?}");
    }
    let mut crossing = World::new();
    let face = square_with_a_hole_at(&mut crossing, Vec2::new(0.5, 2.0));
    assert!(matches!(
        crossing.face(face).loop_crossings()[..],
        [DeepCheckError::LoopsCross { face: found, .. }] if found == face
    ));
}

#[test]
fn a_hole_that_touches_a_side_of_its_face_does_not_cross_it() {
    // The hole about (1, 2) touches the side x = 0 at (0, 2): a touch, no crossing. Two holes that touch each other at
    // (2, 2) neither; two that overlap cross where their rings do, which have no vertex.
    let mut world = World::new();
    square_with_a_hole_at(&mut world, Vec2::new(1.0, 2.0));
    assert_eq!(loop_findings(&world), vec![]);
    let mut touching = World::new();
    square_with_holes_at(&mut touching, &[Vec2::new(1.0, 2.0), Vec2::new(3.0, 2.0)]);
    assert_eq!(loop_findings(&touching), vec![]);
    let mut overlapping = World::new();
    let face = square_with_holes_at(&mut overlapping, &[Vec2::new(1.5, 2.0), Vec2::new(2.5, 2.0)]);
    let edges: Vec<EdgeId> = overlapping.edges().iter().map(|(e, _)| e).collect();
    assert_eq!(
        overlapping.deep_check(None),
        vec![DeepCheckError::LoopsCross {
            face,
            edges: [edges[4], edges[5]]
        }]
    );
}

#[test]
fn a_loop_that_crosses_itself_crosses() {
    // The bow tie (0, 0), (2, 0), (0, 2), (2, 2): its second and fourth edges cross at (1, 1), inside both. Its edges
    // that follow each other meet at their vertices only.
    let corners = [
        Vec2::new(0.0, 0.0),
        Vec2::new(2.0, 0.0),
        Vec2::new(0.0, 2.0),
        Vec2::new(2.0, 2.0),
    ];
    let mut world = World::new();
    let (face, edges) = polygons(&mut world, &[&corners]);
    let findings = loop_findings(&world);
    assert_eq!(findings.len(), 1, "{findings:?}");
    match findings[0] {
        DeepCheckError::LoopsCross { face: f, edges: [a, b] } => {
            assert_eq!(f, face);
            assert_eq!(
                std::collections::BTreeSet::from([a, b]),
                std::collections::BTreeSet::from([edges[1], edges[3]])
            );
        }
        ref other => panic!("a crossing, got {other:?}"),
    }
    let square = [
        Vec2::new(0.0, 0.0),
        Vec2::new(2.0, 0.0),
        Vec2::new(2.0, 2.0),
        Vec2::new(0.0, 2.0),
    ];
    let mut convex = World::new();
    polygons(&mut convex, &[&square]);
    assert_eq!(convex.deep_check(None), vec![]);
}

#[test]
fn a_vertex_of_one_loop_on_an_edge_of_another_is_no_crossing() {
    // The triangle (0, 2), (1, 1.5), (1, 2.5) inside the square [0, 4]² has its first vertex on the side x = 0: the
    // loops meet at a vertex of one of them, which this check does not decide. The same triangle with its corner at
    // (-0.5, 2) crosses that side twice, inside both edges.
    let outer = [
        Vec2::new(0.0, 0.0),
        Vec2::new(4.0, 0.0),
        Vec2::new(4.0, 4.0),
        Vec2::new(0.0, 4.0),
    ];
    let at = [Vec2::new(0.0, 2.0), Vec2::new(1.0, 1.5), Vec2::new(1.0, 2.5)];
    let mut world = World::new();
    polygons(&mut world, &[&outer, &at]);
    assert_eq!(loop_findings(&world), vec![]);
    let across = [Vec2::new(-0.5, 2.0), Vec2::new(1.0, 1.5), Vec2::new(1.0, 2.5)];
    let mut crossing = World::new();
    let (face, edges) = polygons(&mut crossing, &[&outer, &across]);
    match loop_findings(&crossing)[..] {
        [DeepCheckError::LoopsCross { face: f, edges: [a, b] }] => {
            assert_eq!(f, face);
            assert!(
                a == edges[3] || b == edges[3],
                "the side x = 0 crosses, got {a:?} and {b:?}"
            );
        }
        ref other => panic!("one crossing, got {other:?}"),
    }
}

#[test]
fn sides_that_cross_at_their_corner_meet_at_its_vertex_and_a_side_that_crosses_beside_it_crosses() {
    // Every side runs half the largest local tolerance past both of its corners, which allow that tolerance: the
    // sides cross at the corners, where they meet at the vertex, and the face is valid. Run past by ten times that
    // tolerance, they still cross at the vertex, which no longer holds the ends of its edges: the vertex fails, not the
    // loop.
    let mut world = World::new();
    square_past_its_corners(&mut world, 1.0, MAX_LOCAL_TOL / 2.0, MAX_LOCAL_TOL);
    assert_eq!(world.deep_check(None), vec![]);
    let mut beyond = World::new();
    square_past_its_corners(&mut beyond, 1.0, 10.0 * MAX_LOCAL_TOL, MAX_LOCAL_TOL);
    let found = beyond.deep_check(None);
    assert!(
        found
            .iter()
            .all(|e| matches!(e, DeepCheckError::VertexOffTolerance { .. })),
        "{found:?}"
    );
    assert!(!found.is_empty());
    // The side x = 0.01 of (0, 0), (1, 0), (0.01, 0.01), (0.01, -0.01) crosses the first side a hundredth beside the
    // vertex (0, 0), far beyond the tolerances of both.
    let beside = [
        Vec2::new(0.0, 0.0),
        Vec2::new(1.0, 0.0),
        Vec2::new(0.01, 0.01),
        Vec2::new(0.01, -0.01),
    ];
    let mut crossing = World::new();
    let (face, edges) = polygons(&mut crossing, &[&beside]);
    match loop_findings(&crossing)[..] {
        [DeepCheckError::LoopsCross { face: f, edges: [a, b] }] => {
            assert_eq!(f, face);
            assert_eq!(
                std::collections::BTreeSet::from([a, b]),
                std::collections::BTreeSet::from([edges[0], edges[2]])
            );
        }
        ref other => panic!("one crossing, got {other:?}"),
    }
}

#[test]
fn sides_that_leave_a_corner_apart_within_its_tolerance_and_cross_near_it_meet_at_its_vertex() {
    // The thin triangle (0, 0), (1, 0), (1, -h) whose third side ends half the linear resolution above the corner
    // (0, 0), within the tolerance of the vertex there: it crosses the first side about 5 · 10⁻⁶ / h from the corner,
    // farther than the tolerances of the vertex and the side, 2 · 10⁻⁵, but within the stretch over which the two sides
    // stay within the width of the meeting at the vertex by their angle, (2 · 10⁻⁵ + 2 · 10⁻⁵) / h: the crossing is the
    // meeting at the vertex, at the flat corner (h = 10⁻³, the crossing 5 · 10⁻³ mm from it) as at the steeper one
    // (h = 0.1, 5 · 10⁻⁵ mm). The same triangle with its third side ending at the corner has no crossing.
    for h in [1e-3, 0.1] {
        for lift in [LINEAR_RESOLUTION / 2.0, 0.0] {
            let mut world = World::new();
            let corners = [Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(1.0, -h)];
            let (_, edges) = polygons(&mut world, &[&corners]);
            let (from, to) = (Vec3::new(1.0, -h, 0.0), Vec3::new(0.0, lift, 0.0));
            let direction = (to - from).normalized().expect("apart");
            world
                .edge_mut(edges[2])
                .set_curve(Curve::Line(Line::new(from, direction)));
            assert_eq!(world.deep_check(None), vec![], "h = {h}, lift = {lift}");
            // The curves of the two sides cross there, away from the tolerances of the corner.
            let (first, third) = (world.edge(edges[0]), world.edge(edges[2]));
            let tol = first.tolerance() + third.tolerance();
            let met = first
                .curve()
                .intersect_curve(third.curve(), first.t0(), first.t1(), third.t0(), third.t1(), tol)
                .expect("lines intersect");
            let beside = met
                .points
                .iter()
                .any(|p| p.contact == pm_geometric_algorithms::Contact::Transversal && p.position.length() > tol);
            assert_eq!(beside, lift > 0.0, "h = {h}, lift = {lift}: {met:?}");
        }
    }
}

#[test]
fn edges_that_meet_in_space_where_their_surface_folds_meet_at_two_places_of_the_face_and_do_not_cross() {
    // The rectangle on the round of the tight rim folds: its sides at u = -0.2 and u = 0.2 cross in space where the
    // surface has folded over, at two places of the face, not one.
    let (world, face) = rectangle_on(tight_rim_round(), (-0.2, 0.2), (-3.0, 3.0));
    let edges: Vec<EdgeId> = world.edges().iter().map(|(e, _)| e).collect();
    let (right, left) = (world.edge(edges[1]), world.edge(edges[3]));
    let tol = right.tolerance() + left.tolerance();
    let met = right
        .curve()
        .intersect_curve(left.curve(), right.t0(), right.t1(), left.t0(), left.t1(), tol)
        .expect("lines of a surface intersect");
    assert!(
        met.points
            .iter()
            .any(|p| p.contact == pm_geometric_algorithms::Contact::Transversal),
        "the sides cross in space: {met:?}"
    );
    assert_eq!(world.face(face).loops().count(), 1);
    assert_eq!(loop_findings(&world), vec![]);
}

#[test]
fn an_edge_of_one_loop_on_an_edge_of_another_is_found_once_as_loops_on_each_other() {
    // The square (0, 1), (1, 1), (1, 3), (0, 3) inside [0, 4]² has its last edge, from (0, 3) to (0, 1), on the side
    // x = 0: the loops lie on each other there, which is no crossing. Its vertices on that side meet it at a vertex.
    let outer = [
        Vec2::new(0.0, 0.0),
        Vec2::new(4.0, 0.0),
        Vec2::new(4.0, 4.0),
        Vec2::new(0.0, 4.0),
    ];
    let inner = [
        Vec2::new(0.0, 1.0),
        Vec2::new(1.0, 1.0),
        Vec2::new(1.0, 3.0),
        Vec2::new(0.0, 3.0),
    ];
    let mut world = World::new();
    let (face, edges) = polygons(&mut world, &[&outer, &inner]);
    assert_eq!(
        loop_findings(&world),
        vec![DeepCheckError::LoopsCoincide {
            face,
            edges: [edges[3], edges[7]]
        }]
    );
}

/// The objects of the square of [`square`] in `world`, in the order of their IDs: its body, edges (from the
/// corner i to the corner i + 1), vertices (at the corners), loop and face.
fn square_objects(world: &World) -> (BodyId, Vec<EdgeId>, Vec<VertexId>, LoopId, FaceId) {
    let face = world.faces().iter().map(|(f, _)| f).next().expect("a face");
    (
        world.face(face).body().id(),
        world.edges().iter().map(|(e, _)| e).collect(),
        world.vertices().iter().map(|(v, _)| v).collect(),
        world.face(face).loops().next().expect("a loop").id(),
        face,
    )
}

/// The checked objects of these IDs.
fn checked(edges: &[EdgeId], vertices: &[VertexId], loops: &[LoopId], faces: &[FaceId]) -> CheckedObjects {
    CheckedObjects {
        edges: edges.iter().copied().collect(),
        vertices: vertices.iter().copied().collect(),
        loops: loops.iter().copied().collect(),
        faces: faces.iter().copied().collect(),
    }
}

/// The line from `a` along the unit direction `d`, lifted by `lift` in z.
fn lifted_line(a: Vec3, d: Vec3, lift: f64) -> Curve {
    Curve::Line(Line::new(a + Vec3::Z * lift, d))
}

#[test]
fn the_check_after_a_changed_edge_repeats_the_checks_that_read_the_edge_and_finds_its_violation() {
    let mut world = World::new();
    square(&mut world, 1.0, Facing::Outward);
    name_all(&mut world);
    let previous = world.clone();
    let (body, e, v, l, f) = square_objects(&world);
    assert_eq!(
        CheckedObjects::changed_since(&world, &previous, &[body]),
        CheckedObjects::default()
    );
    assert_eq!(world.deep_check_since(&previous, Some(body)), vec![]);
    // The first edge lifted off its lane by 0.01: its own check, those of its two vertices (which read the ends of
    // its curve), of its loop and of its face (which read the edge) are repeated, and no other.
    world.edge_mut(e[0]).set_curve(lifted_line(Vec3::ZERO, Vec3::X, 0.01));
    assert_eq!(
        CheckedObjects::changed_since(&world, &previous, &[body]),
        checked(&[e[0]], &[v[0], v[1]], &[l], &[f])
    );
    let found = world.deep_check_since(&previous, Some(body));
    assert_eq!(found, world.deep_check(Some(body)));
    assert!(matches!(
        found[..],
        [
            DeepCheckError::EdgeOffTolerance { edge, .. },
            DeepCheckError::VertexOffTolerance { vertex: a, .. },
            DeepCheckError::VertexOffTolerance { vertex: b, .. },
        ] if edge == e[0] && [a, b] == [v[0], v[1]]
    ));
}

#[test]
fn the_check_after_a_changed_vertex_repeats_its_own_its_edges_and_their_loops_and_faces() {
    // The face reads the tolerances of its vertices, which bound where two of its edges cross at one: its check is
    // repeated. The largest local tolerance makes both edges of the vertex, 0.005 long, shorter than their minimum
    // size, ten times that tolerance.
    let mut world = World::new();
    square(&mut world, 0.005, Facing::Outward);
    name_all(&mut world);
    let previous = world.clone();
    let (body, e, v, l, f) = square_objects(&world);
    world.vertex_mut(v[2]).set_tol(MAX_LOCAL_TOL);
    assert_eq!(
        CheckedObjects::changed_since(&world, &previous, &[body]),
        checked(&[e[1], e[2]], &[v[2]], &[l], &[f])
    );
    let found = world.deep_check_since(&previous, Some(body));
    assert_eq!(found, world.deep_check(Some(body)));
    assert!(matches!(
        found[..],
        [DeepCheckError::EdgeTooShort { edge: a, .. }, DeepCheckError::EdgeTooShort { edge: b, .. }]
            if [a, b] == [e[1], e[2]]
    ));
}

#[test]
fn the_check_after_a_changed_lane_repeats_those_of_its_edge_its_vertices_its_loop_and_its_face() {
    // The lane of the second edge moved by 0.01 in the parameter plane, off its edge.
    let mut world = World::new();
    square(&mut world, 1.0, Facing::Outward);
    name_all(&mut world);
    let previous = world.clone();
    let (body, e, v, l, f) = square_objects(&world);
    let lane = world.edge(e[1]).lanes().next().expect("a lane").id();
    let moved = PCurve::Line2(Line2::new(Vec2::new(1.01, 0.0), Vec2::new(0.0, 1.0)));
    world.lane_mut(lane).set_pcurve(moved);
    assert_eq!(
        CheckedObjects::changed_since(&world, &previous, &[body]),
        checked(&[e[1]], &[v[1], v[2]], &[l], &[f])
    );
    let found = world.deep_check_since(&previous, Some(body));
    assert_eq!(found, world.deep_check(Some(body)));
    assert!(
        matches!(found[0], DeepCheckError::EdgeOffTolerance { edge, .. } if edge == e[1]),
        "{found:?}"
    );
}

#[test]
fn the_check_after_a_changed_face_repeats_every_check_of_its_objects() {
    // The face moved to the plane z = 0.01, off its edges: every edge, vertex, loop and the face are checked again.
    let mut world = World::new();
    square(&mut world, 1.0, Facing::Outward);
    name_all(&mut world);
    let previous = world.clone();
    let (body, e, v, l, f) = square_objects(&world);
    world.face_mut(f).set_surface(Surface::Plane(Plane::new(frame(0.01))));
    assert_eq!(
        CheckedObjects::changed_since(&world, &previous, &[body]),
        checked(&e, &v, &[l], &[f])
    );
    let found = world.deep_check_since(&previous, Some(body));
    assert_eq!(found, world.deep_check(Some(body)));
    let off = found
        .iter()
        .filter(|x| matches!(x, DeepCheckError::EdgeOffTolerance { .. }))
        .count();
    assert_eq!(off, 4, "{found:?}");
}

#[test]
fn the_check_after_a_renamed_face_repeats_no_check_of_an_edge_whose_curves_and_surface_are_the_same() {
    // The name of the face changed: its loop, its vertices and the face read what changed, but the check of an edge
    // uses of its lanes and faces only the curve in the parameter plane and the surface, which are as before.
    let mut world = World::new();
    square(&mut world, 1.0, Facing::Outward);
    name_all(&mut world);
    let previous = world.clone();
    let (body, _, v, l, f) = square_objects(&world);
    world.face_mut(f).set_name(Name::numbered(None, Token::Face, 7));
    assert_eq!(
        CheckedObjects::changed_since(&world, &previous, &[body]),
        checked(&[], &v, &[l], &[f])
    );
    assert_eq!(world.deep_check_since(&previous, Some(body)), vec![]);
}

#[test]
fn a_body_new_to_the_world_is_checked_whole_and_another_body_not_at_all() {
    let mut world = World::new();
    square(&mut world, 1.0, Facing::Outward);
    let previous = world.clone();
    let face = square(&mut world, 2.0, Facing::Outward);
    let body = world.face(face).body().id();
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    assert_eq!(
        CheckedObjects::changed_since(&world, &previous, &[body]),
        CheckedObjects::of_faces(&world, &faces)
    );
    let other = world
        .bodies()
        .iter()
        .map(|(b, _)| b)
        .find(|&b| b != body)
        .expect("two bodies");
    assert_eq!(
        CheckedObjects::changed_since(&world, &previous, &[other]),
        CheckedObjects::default()
    );
}

#[test]
fn the_check_after_a_change_does_not_report_again_a_violation_of_an_object_it_did_not_change() {
    // The contract: the earlier version passed the check. Here it did not: its third edge lies 0.01 off its lane.
    // The change, a larger tolerance of the first edge, touches nothing the checks of that edge and its vertices
    // read, so only the full check reports them.
    let mut world = World::new();
    square(&mut world, 1.0, Facing::Outward);
    name_all(&mut world);
    let (body, e, v, ..) = square_objects(&world);
    world
        .edge_mut(e[2])
        .set_curve(lifted_line(Vec3::new(1.0, 1.0, 0.0), -Vec3::X, 0.01));
    let previous = world.clone();
    world.edge_mut(e[0]).set_tol(1e-4);
    assert_eq!(world.deep_check_since(&previous, Some(body)), vec![]);
    let full = world.deep_check(Some(body));
    assert!(matches!(
        full[..],
        [
            DeepCheckError::EdgeOffTolerance { edge, .. },
            DeepCheckError::VertexOffTolerance { vertex: a, .. },
            DeepCheckError::VertexOffTolerance { vertex: b, .. },
        ] if edge == e[2] && [a, b] == [v[2], v[3]]
    ));
}

#[test]
fn the_edges_about_the_minimum_size_are_measured_as_the_rule_says() {
    // The sides of squares against the minimum size of an edge at the floor of the tolerances: just below it every
    // side is short; above it none is, both where the chord alone cannot tell, within the linear resolution of the
    // minimum, and where it can.
    let minimum = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;
    for (side, short) in [
        (0.99 * minimum, 4),
        (minimum + LINEAR_RESOLUTION / 2.0, 0),
        (2.0 * minimum, 0),
    ] {
        let mut world = World::new();
        square(&mut world, side, Facing::Outward);
        name_all(&mut world);
        let found = world.deep_check(None);
        let lengths: Vec<f64> = found
            .iter()
            .filter_map(|e| match e {
                DeepCheckError::EdgeTooShort { length, .. } => Some(*length),
                _ => None,
            })
            .collect();
        assert_eq!(lengths.len(), short, "side {side}: {found:?}");
        assert!(lengths.iter().all(|&l| l == side), "side {side}: {lengths:?}");
    }
}

#[test]
fn an_edge_below_its_minimum_size_says_its_length_as_the_full_check_finds_it() {
    // Squares about the minimum size of an edge at the floor of the tolerances: an edge answers what the check finds.
    let minimum = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;
    for side in [0.99 * minimum, minimum + LINEAR_RESOLUTION / 2.0, 2.0 * minimum] {
        let mut world = World::new();
        square(&mut world, side, Facing::Outward);
        name_all(&mut world);
        let found: Vec<(EdgeId, f64)> = world
            .deep_check(None)
            .iter()
            .filter_map(|e| match e {
                DeepCheckError::EdgeTooShort { edge, length } => Some((*edge, *length)),
                _ => None,
            })
            .collect();
        let asked: Vec<(EdgeId, f64)> = world
            .edges()
            .iter()
            .filter_map(|(e, _)| world.edge(e).below_minimum_size().map(|length| (e, length)))
            .collect();
        assert_eq!(asked, found, "side {side}");
    }
    // The tolerance of a vertex counts: a side of 0.005 is long enough until one of its vertices carries the largest
    // local tolerance, whose minimum size is 0.01.
    let mut world = World::new();
    square(&mut world, 0.005, Facing::Outward);
    name_all(&mut world);
    let (_, e, v, ..) = square_objects(&world);
    assert_eq!(world.edge(e[1]).below_minimum_size(), None);
    world.vertex_mut(v[2]).set_tol(MAX_LOCAL_TOL);
    assert_eq!(world.edge(e[1]).below_minimum_size(), Some(0.005));
    assert_eq!(world.edge(e[2]).below_minimum_size(), Some(0.005));
    assert_eq!(world.edge(e[0]).below_minimum_size(), None);
}

#[test]
fn an_edge_bears_the_largest_tolerance_with_which_it_meets_its_minimum_size() {
    // Squares shorter and longer than the minimum size at the largest local tolerance, 0.01.
    let minimum = MIN_FEATURE_FACTOR * MAX_LOCAL_TOL;
    for (side, borne) in [
        (minimum / 4.0, MAX_LOCAL_TOL / 4.0),
        (minimum, MAX_LOCAL_TOL),
        (2.0 * minimum, MAX_LOCAL_TOL),
    ] {
        let mut world = World::new();
        square(&mut world, side, Facing::Outward);
        name_all(&mut world);
        let (_, e, v, ..) = square_objects(&world);
        let most = world.edge(e[1]).largest_tolerance_borne();
        assert!((most - borne).abs() < LINEAR_RESOLUTION * borne, "side {side}: {most}");
        // Half of it is borne, twice as much is not where the length decides; what the edge has does not count.
        world.vertex_mut(v[2]).set_tol(most / 2.0);
        assert_eq!(world.edge(e[1]).below_minimum_size(), None, "side {side}");
        if side < minimum {
            world.vertex_mut(v[2]).set_tol(2.0 * most);
            assert!(world.edge(e[1]).below_minimum_size().is_some(), "side {side}");
        }
        assert_eq!(world.edge(e[1]).largest_tolerance_borne(), most, "side {side}");
    }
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

#[test]
fn the_deviation_of_an_edge_is_the_largest_of_its_lanes_and_that_of_a_vertex_of_its_curve_ends() {
    let mut world = World::new();
    let body = solid_cylinder(&mut world, 2.0, 3.0);
    let edges: Vec<_> = world.body(body).edges().map(|e| e.id()).collect();
    for &e in &edges {
        assert!(world.edge(e).deviation() < 1e-12, "the exact cylinder has no deviation");
    }
    let mut lifted = World::new();
    let shell = sheet(&mut lifted, 6);
    let ring = lifted.add_edge(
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
    lifted.add_face(
        shell,
        cylinder,
        Facing::Outward,
        name(15),
        None,
        vec![LoopSpec { lanes }],
    );
    assert!((lifted.edge(ring).deviation() - 1e-3).abs() < 1e-12);
    let mut moved = World::new();
    let start = moved.add_vertex(Vec3::new(2e-4, 0.0, 0.0), None, None);
    let end = moved.add_vertex(Vec3::new(1.0, 0.0, 0.0), None, None);
    moved.add_edge(
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
        0.0,
        1.0,
        Some(start),
        Some(end),
        None,
        None,
    );
    assert!((moved.vertex(start).deviation() - 2e-4).abs() < 1e-15);
    assert_eq!(moved.vertex(end).deviation(), 0.0);
    let lonely = moved.add_vertex(Vec3::new(5.0, 0.0, 0.0), None, None);
    assert_eq!(moved.vertex(lonely).deviation(), 0.0);
}

/// The shapes a value draws at the quality of the tests.
fn drawn(value: &dyn TraceValue) -> Vec<DrawnShape> {
    RenderedValue::of(value, quality().chord(), quality().angle()).shapes
}

/// The triangles of a drawn shape.
fn triangles(shape: &DrawnShape) -> (&[f64], &[f64], &[u32]) {
    match &shape.shape {
        TraceShape::Triangles { xyz, normals, indices } => (xyz, normals, indices),
        other => panic!("expected triangles, got {other:?}"),
    }
}

#[test]
fn a_rectangle_of_a_plane_draws_as_the_square_face_on_it() {
    // The bare surface against the face over the same square: the same refinement, so the same mesh.
    let mut world = World::new();
    let face = square(&mut world, 1.0, Facing::Outward);
    let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
    let uv = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
    let value = TracedSurface::new(Surface::Plane(Plane::new(frame(0.0))), uv);
    assert_eq!(value.describe(), "plane over [0, 1] x [0, 1]");
    let shapes = drawn(&value);
    assert_eq!(shapes.len(), 1);
    assert_eq!(shapes[0].object, None);
    let (xyz, normals, indices) = triangles(&shapes[0]);
    assert_eq!(xyz.len(), mesh.points.len() * 3);
    assert_eq!(indices.len(), mesh.triangles.len());
    assert!(normals.chunks(3).all(|n| n == [0.0, 0.0, 1.0]));
}

#[test]
fn a_rectangle_of_a_cylinder_meets_the_chord() {
    let r = 2.0;
    let uv = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(TAU / 2.0, 1.0));
    let value = TracedSurface::new(Surface::Cylinder(Cylinder::new(frame(0.0), r)), uv);
    let shapes = drawn(&value);
    let (xyz, _, indices) = triangles(&shapes[0]);
    let point = |i: u32| {
        let k = 3 * i as usize;
        Vec3::new(xyz[k], xyz[k + 1], xyz[k + 2])
    };
    assert!(indices.len() / 3 > 2);
    for t in indices.chunks(3) {
        let centre = (point(t[0]) + point(t[1]) + point(t[2])) * (1.0 / 3.0);
        let sag = r - Vec3::new(centre.x, centre.y, 0.0).length();
        assert!(sag <= quality().chord() + 1e-12, "a triangle deviates by {sag}");
    }
}

#[test]
#[should_panic(expected = "finite rectangle with area")]
fn an_empty_rectangle_is_a_bug() {
    let uv = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0));
    TracedSurface::new(Surface::Plane(Plane::new(frame(0.0))), uv);
}

#[test]
fn a_world_draws_faces_edges_and_vertices_without_names() {
    // Edges and vertices without names, as in the middle of a feature.
    let mut world = World::new();
    let a = square(&mut world, 1.0, Facing::Outward);
    let b = mantle(&mut world, 0.0);
    let value = TracedWorld::new(world.clone());
    assert_eq!(value.describe(), "a world: 2 faces, 6 edges, 4 vertices");
    let shapes = drawn(&value);
    let kinds: Vec<TopologyKind> = shapes
        .iter()
        .map(|s| s.object.expect("every shape of a world draws an object").kind)
        .collect();
    let expected = [
        vec![TopologyKind::Face; 2],
        vec![TopologyKind::Edge; 6],
        vec![TopologyKind::Vertex; 4],
    ];
    assert_eq!(kinds, expected.concat());
    let faces: Vec<u32> = shapes[..2].iter().map(|s| s.object.expect("a face").index).collect();
    assert_eq!(faces, vec![a.index(), b.index()]);
    // The face is drawn as the model view tessellates it.
    name_all(&mut world);
    let mesh = Tessellation::new(&world, quality()).face(a).expect("a mesh").clone();
    let (xyz, _, indices) = triangles(&shapes[0]);
    assert_eq!(xyz.len(), mesh.points.len() * 3);
    assert_eq!(indices, mesh.triangles.as_slice());
}

#[test]
fn a_world_draws_the_edges_and_vertices_no_face_bounds_yet() {
    let mut world = World::new();
    let a = square(&mut world, 1.0, Facing::Outward);
    let start = world.add_vertex(Vec3::new(5.0, 0.0, 0.0), None, None);
    let end = world.add_vertex(Vec3::new(5.0, 0.0, 2.0), None, None);
    let line = Curve::Line(Line::new(Vec3::new(5.0, 0.0, 0.0), Vec3::Z));
    world.add_edge(line, 0.0, 2.0, Some(start), Some(end), None, None);
    world.add_vertex(Vec3::new(9.0, 0.0, 0.0), None, None);
    let whole = TracedWorld::new(world.clone());
    assert_eq!(whole.describe(), "a world: 1 faces, 5 edges, 7 vertices");
    assert_eq!(drawn(&whole).len(), 1 + 5 + 7);
    // The faces alone draw only what bounds them, as before.
    let some = TracedWorld::faces(world, vec![a]);
    assert_eq!(some.describe(), "of a world: 1 faces, 4 edges, 4 vertices");
}

#[test]
fn the_mesh_of_a_face_draws_its_triangles_every_side_once_and_its_points() {
    let mut world = World::new();
    let a = square(&mut world, 1.0, Facing::Outward);
    name_all(&mut world);
    let mesh = world.face(a).mesh(quality());
    let value = TracedTessellation::new(mesh.clone());
    assert_eq!(
        value.describe(),
        format!(
            "the mesh of {a:?}: {} points, {} triangles",
            mesh.points.len(),
            mesh.triangles.len() / 3
        )
    );
    let shapes = drawn(&value);
    assert_eq!(shapes.len(), 3);
    let (_, _, indices) = triangles(&shapes[0]);
    assert_eq!(indices, mesh.triangles.as_slice());
    // Euler for a disc of triangles: sides = points + triangles - 1.
    let TraceShape::Segments(xyz) = &shapes[1].shape else {
        panic!("the sides as segments");
    };
    assert_eq!(xyz.len() / 6, mesh.points.len() + mesh.triangles.len() / 3 - 1);
    let TraceShape::Points(xyz) = &shapes[2].shape else {
        panic!("the points");
    };
    assert_eq!(xyz.len() / 3, mesh.points.len());
    assert!(shapes.iter().all(|s| s.object.is_some_and(|o| o.index == a.index())));
}

#[test]
fn the_mesh_of_one_face_is_its_mesh_among_all_faces() {
    let mut world = World::new();
    let a = square(&mut world, 1.0, Facing::Outward);
    let b = mantle(&mut world, 0.0);
    name_all(&mut world);
    let all = Tessellation::new(&world, quality());
    for f in [a, b] {
        assert_eq!(&world.face(f).mesh(quality()), all.face(f).expect("a mesh").as_ref());
    }
}

#[test]
fn the_meshes_of_faces_of_several_bodies_are_their_meshes_among_all_faces() {
    // A cylinder, whose mantle shares a circle with each cap, and a box: some faces of both, in no order of their IDs,
    // each meshed as the tessellation of the whole world meshes it.
    let mut world = World::new();
    let cylinder = solid_cylinder(&mut world, 1.0, 2.0);
    let (block, _) = solid_box(&mut world, Vec3::new(3.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 3.0));
    name_all(&mut world);
    let mut faces: Vec<FaceId> = world.body(block).faces().map(|f| f.id()).take(2).collect();
    faces.extend(world.body(cylinder).faces().map(|f| f.id()));
    faces.reverse();
    let meshes = world.meshes(&faces, quality());
    let all = Tessellation::new(&world, quality());
    assert_eq!(meshes.len(), faces.len());
    for (f, mesh) in faces.iter().zip(&meshes) {
        assert_eq!(mesh, all.face(*f).expect("a mesh").as_ref(), "{f:?}");
    }
}

#[test]
fn the_boundary_mesh_of_a_face_covers_the_parameters_its_mesh_covers_and_asks_no_other_face() {
    // A mantle between its caps and a box: the triangles of the boundary alone cover in (u, v) what the mesh covers,
    // turned alike, and only with corners on the boundary.
    let mut world = World::new();
    let cylinder = solid_cylinder(&mut world, 1.0, 2.0);
    let (block, _) = solid_box(&mut world, Vec3::new(3.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 3.0));
    name_all(&mut world);
    let mut faces: Vec<FaceId> = world.body(cylinder).faces().map(|f| f.id()).collect();
    faces.extend(world.body(block).faces().map(|f| f.id()).take(1));
    faces.reverse();
    let area = |uvs: &[Vec2], triangles: &[u32]| -> f64 {
        triangles
            .chunks(3)
            .map(|t| {
                let [a, b, c] = [0, 1, 2].map(|k| uvs[t[k] as usize]);
                (b - a).cross(c - a) / 2.0
            })
            .sum()
    };
    let at_quality =
        |faces: &[FaceId]| -> Vec<(FaceId, f64)> { faces.iter().map(|&f| (f, quality().chord())).collect() };
    let boundaries = world.boundary_meshes(&at_quality(&faces), quality());
    assert_eq!(boundaries.len(), faces.len());
    for ((boundary, mesh), &f) in boundaries.iter().zip(world.meshes(&faces, quality())).zip(&faces) {
        let (found, expected) = (
            area(&boundary.uvs, &boundary.triangles),
            area(&mesh.uvs, &mesh.triangles),
        );
        assert!(
            (found - expected).abs() < 1e-9 * expected.abs(),
            "{f:?}: {found} against {expected}"
        );
        assert!(boundary.uvs.len() <= mesh.uvs.len());
    }
    // The faces beside a face cost nothing: one face of the box samples fewer edges than all of them, where the
    // meshes of its faces sample those of the whole box for either.
    let box_faces: Vec<FaceId> = world.body(block).faces().map(|f| f.id()).collect();
    let work = |faces: &[FaceId]| {
        let (_, record) = pm_trace::Trace::record(
            pm_trace::TraceLevel::Spans,
            "Test".to_string(),
            pm_trace::monotonic_clock,
            || world.boundary_meshes(&at_quality(faces), quality()),
        );
        record
            .expect("recorded")
            .counters
            .get(pm_trace::Counter::CurveEvaluations)
    };
    assert!(work(&box_faces[..1]) < work(&box_faces));
}

#[test]
fn a_face_asking_a_finer_chord_samples_its_boundary_finer_and_shares_the_samples_of_its_edges() {
    // The mantle and the top of a cylinder, the mantle asking from a quarter of the chord: the mantle has more corners
    // than at the chord, the top gets the finer samples of the rim it shares with the mantle, and both cover what they
    // cover at the chord.
    let mut world = World::new();
    let cylinder = solid_cylinder(&mut world, 1.0, 2.0);
    name_all(&mut world);
    let faces: Vec<FaceId> = world.body(cylinder).faces().map(|f| f.id()).collect();
    let mantle = faces
        .iter()
        .position(|&f| !matches!(world.face(f).surface(), pm_geometry::Surface::Plane(_)))
        .expect("a mantle");
    let top = (0..faces.len()).find(|&k| k != mantle).expect("a disc");
    let chord = quality().chord();
    let asked = |mantle_chord: f64| -> Vec<BoundaryMesh> {
        let chords: Vec<(FaceId, f64)> = faces
            .iter()
            .enumerate()
            .map(|(k, &f)| (f, if k == mantle { mantle_chord } else { chord }))
            .collect();
        world.boundary_meshes(&chords, quality())
    };
    let (coarse, fine) = (asked(chord), asked(chord / 4.0));
    assert!(fine[mantle].uvs.len() > coarse[mantle].uvs.len());
    assert!(fine[top].uvs.len() > coarse[top].uvs.len());
    let area = |b: &BoundaryMesh| -> f64 {
        b.triangles
            .chunks(3)
            .map(|t| {
                let [p, q, r] = [0, 1, 2].map(|k| b.uvs[t[k] as usize]);
                (q - p).cross(r - p) / 2.0
            })
            .sum()
    };
    for k in [mantle, top] {
        assert!(
            (area(&fine[k]) - area(&coarse[k])).abs() < chord * area(&coarse[k]).abs(),
            "face {k}"
        );
    }
}

#[test]
fn the_samples_of_an_edge_are_the_points_of_its_faces_meshes_on_it() {
    let mut world = World::new();
    let a = mantle(&mut world, 0.0);
    name_all(&mut world);
    let mesh = world.face(a).mesh(quality());
    for edge in &mesh.edges {
        let samples = world.edge(edge.edge).samples(quality());
        // A lane over the line where the mesh of the mantle closes passes both copies of the point there.
        let copy = usize::from(edge.indices.len() == samples.len() + 1);
        assert_eq!(edge.indices.len(), samples.len() + copy, "{:?}", edge.edge);
        assert!(samples.is_sorted());
        let e = world.edge(edge.edge);
        assert_eq!((samples[0], samples[samples.len() - 1]), (e.t0(), e.t1()));
    }
}

/// Asserts that every face at every edge meets the others there: the boundary of its mesh along the edge passes the
/// points of the curve at the samples the tessellation gives for the edge, all of them and no others, in one
/// direction or the other (the two copies of a point of a face that closes around a period count once; along a ring the
/// boundary may begin at any of them).
fn assert_meshes_meet(world: &World, t: &Tessellation) {
    let same = |p: Vec3, q: Vec3| p.dist(q) < 1e-9;
    for (f, _) in world.faces().iter() {
        let mesh = t.face(f).expect("a mesh per face");
        for boundary in &mesh.edges {
            let edge = world.edge(boundary.edge);
            let samples = t.samples(boundary.edge).expect("the samples of an edge of a face");
            let mut expected: Vec<Vec3> = samples.iter().map(|&s| edge.curve().eval(s)).collect();
            let mut points: Vec<Vec3> = Vec::new();
            for &i in &boundary.indices {
                let p = mesh.points[i as usize];
                if points.last().is_none_or(|&q| !same(p, q)) {
                    points.push(p);
                }
            }
            if edge.is_ring() {
                // A cycle: without its closing point, beginning where the curve does.
                expected.pop();
                points.pop();
                let k = points.iter().position(|&p| same(p, expected[0]));
                points.rotate_left(k.unwrap_or(0));
            }
            if points.first().is_some_and(|&p| !same(p, expected[0]))
                || points.get(1).is_some_and(|&p| !same(p, expected[1]))
            {
                points.reverse();
                if edge.is_ring() {
                    points.rotate_right(1);
                }
            }
            assert_eq!(points.len(), expected.len(), "{f:?} along {:?}", boundary.edge);
            for (p, q) in points.iter().zip(&expected) {
                assert!(same(*p, *q), "{f:?} along {:?}: {p:?} instead of {q:?}", boundary.edge);
            }
        }
    }
}

/// True if `s` is one of the samples `by_curve` of an edge or a halving among them: the middle of two neighbouring
/// samples, or of such a middle and a neighbour of it, and so on.
fn is_sample_or_halving(by_curve: &[f64], s: f64) -> bool {
    by_curve.windows(2).any(|w| {
        let share = (s - w[0]) / (w[1] - w[0]);
        (0.0..=1.0).contains(&share) && (share * 1024.0).fract() == 0.0
    })
}

#[test]
fn the_edges_of_a_face_on_a_periodic_surface_have_no_sample_where_its_period_begins() {
    let mut world = World::new();
    let offset = 1.0;
    turned_solid_cylinder(&mut world, 2.0, 3.0, offset);
    name_all(&mut world);
    let t = Tessellation::new(&world, quality());
    assert_meshes_meet(&world, &t);
    // The parameter plane of the mantle begins at u = 0, which the top circle crosses at its parameter 2π − 1. The
    // mantle closes around its period without a seam, so the circle has no sample there: its samples are those of
    // its curve and the halvings its faces asked for.
    let top = world
        .edges()
        .iter()
        .map(|(e, _)| world.edge(e))
        .find(|e| e.curve().eval(0.0).z > 1.0)
        .expect("the top circle");
    let start_of_period = TAU - offset;
    let samples = t.samples(top.id()).expect("samples");
    assert!(
        samples.iter().all(|&s| (s - start_of_period).abs() > 1e-3),
        "{samples:?}"
    );
    let by_curve = crate::tessellate::edge_samples(
        top,
        quality().chord(),
        quality().angle(),
        crate::tessellate::SpanSamples::Every,
    );
    assert!(
        by_curve.iter().all(|s| samples.contains(s)),
        "the samples of the curve stay"
    );
    assert!(
        samples.iter().all(|&s| is_sample_or_halving(&by_curve, s)),
        "{samples:?} beside {by_curve:?}"
    );
}

/// The step at which the sampling of a circle of radius about 1 at [`quality`] places its points: the turn of the
/// tangent of the quality, halved until it divides the circle. The samples of such circles lie at multiples of it.
const RING_STEP: f64 = TAU / 32.0;

/// The radius of the hole of [`ring_on_tube`]: so close to the outer circle that the outer chords of [`RING_STEP`]
/// reach it (cos(RING_STEP / 2) < 0.998), yet farther from it than the minimum size.
const HOLE_RADIUS: f64 = 0.998;

/// A sheet of two faces: a ring in the plane z = 0 between the circle of radius 1, which starts at the angle
/// RING_STEP / 2, and the circle of radius [`HOLE_RADIUS`], which starts at the angle 0; and a tube of the radius of
/// the hole below it, from z = −1 to 0. Sampled at [`quality`], the hole has a sample at the angle 0, half way
/// between two samples of the outer circle, where the outer chord passes inside the hole: the polygons of the ring
/// cross, until the ring samples finer. Returns the ring and the circle of the hole.
fn ring_on_tube(world: &mut World) -> (FaceId, pm_topology::EdgeId) {
    let shell = sheet(world, 5);
    let start = RING_STEP / 2.0;
    let circle = |world: &mut World, z: f64, angle: f64, r: f64| {
        world.add_edge(
            Curve::Circle(Circle::new(turned_frame(z, angle), r)),
            0.0,
            TAU,
            None,
            None,
            None,
            None,
        )
    };
    let outer = circle(world, 0.0, start, 1.0);
    let hole = circle(world, 0.0, 0.0, HOLE_RADIUS);
    let low = circle(world, -1.0, 0.0, HOLE_RADIUS);
    let plane = Surface::Plane(Plane::new(frame(0.0)));
    let loops = vec![
        one(outer, Direction::Along, turned_disk(1.0, start)),
        one(hole, Direction::Against, turned_disk(HOLE_RADIUS, 0.0)),
    ];
    let ring = world.add_face(shell, plane, Facing::Outward, name(40), None, loops);
    let rim = |u: f64, v: f64| PCurve::Line2(Line2::new(Vec2::new(u, v), Vec2::new(1.0, 0.0)));
    let tube = Surface::Cylinder(Cylinder::new(frame(-1.0), HOLE_RADIUS));
    let loops = vec![
        one(low, Direction::Along, rim(0.0, 0.0)),
        one(hole, Direction::Against, rim(0.0, 1.0)),
    ];
    world.add_face(shell, tube, Facing::Outward, name(41), None, loops);
    (ring, hole)
}

#[test]
fn a_face_whose_loops_cross_samples_its_edges_finer_and_the_face_beside_it_with_them() {
    let mut world = World::new();
    let (ring, hole) = ring_on_tube(&mut world);
    name_all(&mut world);
    let t = Tessellation::new(&world, quality());
    assert_meshes_meet(&world, &t);
    let by_curve = crate::tessellate::edge_samples(
        world.edge(hole),
        quality().chord(),
        quality().angle(),
        crate::tessellate::SpanSamples::Every,
    );
    assert!(
        t.samples(hole).expect("samples").len() > by_curve.len() + 1,
        "the hole is sampled finer"
    );
    // The finer samples join the ring and the tube into one group, and either of them alone is tessellated with it.
    let tube = world
        .faces()
        .iter()
        .map(|(f, _)| f)
        .find(|&f| f != ring)
        .expect("the tube");
    let mut both = [ring, tube];
    both.sort_unstable();
    assert_eq!(t.group(ring), Some(&both[..]));
    assert_eq!(t.group(tube), Some(&both[..]));
    assert_eq!(
        &world.face(ring).mesh(quality()),
        t.face(ring).expect("a mesh").as_ref()
    );
    assert_eq!(
        &world.face(tube).mesh(quality()),
        t.face(tube).expect("a mesh").as_ref()
    );
    assert_eq!(world.edge(hole).samples(quality()), t.samples(hole).expect("samples"));
}

#[test]
fn a_face_narrower_than_the_chord_has_the_points_of_its_lanes_and_no_triangle() {
    // At a chord of 0.05 both arcs of the cap are one straight side each, from corner to corner: no triangle lies
    // between them. At a chord of 0.001 the arcs have samples apart from each other, and the cap has triangles.
    let mut world = World::new();
    let (body, cap) = crescent_prism(&mut world, false);
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![]);
    let coarse = Tessellation::new(&world, MeshQuality::new(0.05, 0.2));
    assert_meshes_meet(&world, &coarse);
    let mesh = coarse.face(cap).expect("a mesh");
    assert!(mesh.triangles.is_empty() && mesh.complete);
    assert_eq!((mesh.points.len(), mesh.edges.len(), mesh.vertices.len()), (2, 2, 2));
    let fine = Tessellation::new(&world, MeshQuality::new(0.001, 0.2));
    assert_meshes_meet(&world, &fine);
    let mesh = fine.face(cap).expect("a mesh");
    assert!(!mesh.triangles.is_empty());
    check_orientation(mesh);
}

#[test]
fn a_face_whose_loop_turns_over_at_the_chord_samples_its_edges_finer() {
    // The nearer arc has a vertex at its middle, which lies beyond the one straight side of the farther arc at a chord
    // of 0.05: the triangle between them would lie on the wrong side of every lane. The face asks for a finer chord,
    // until the farther arc has a sample beyond that vertex.
    let mut world = World::new();
    let (_, cap) = crescent_prism(&mut world, true);
    name_all(&mut world);
    let t = Tessellation::new(&world, MeshQuality::new(0.05, 0.2));
    assert_meshes_meet(&world, &t);
    let mesh = t.face(cap).expect("a mesh");
    check_orientation(mesh);
    let area: f64 = mesh
        .triangles
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[a, b, c]| {
            let [a, b, c] = [a, b, c].map(|i| mesh.points[i as usize]);
            (b - a).cross(c - a).z / 2.0
        })
        .sum();
    // The polygon over the samples at the middles of both arcs: two triangles over the half width 1.
    assert!((area - (CRESCENT_BOWS[1] - CRESCENT_BOWS[0])).abs() < 1e-9, "{area}");
}

#[test]
fn an_update_meshes_as_a_tessellation_from_scratch() {
    let mut world = World::new();
    ring_on_tube(&mut world);
    let cylinder = turned_solid_cylinder(&mut world, 2.0, 3.0, 1.0);
    name_all(&mut world);
    let first = Tessellation::new(&world, quality());
    // A changed edge of each body: its faces ask anew, also the ring whose chord was lowered.
    let mut next = world.clone();
    let ring_edge = next.edges().iter().next().expect("an edge").0;
    let cylinder_edge = next.body(cylinder).edges().next().expect("an edge").id();
    for e in [ring_edge, cylinder_edge] {
        next.edge_mut(e).set_name(name(88));
    }
    let updated = first.updated(&world, &next, quality());
    let fresh = Tessellation::new(&next, quality());
    assert_meshes_meet(&next, &updated);
    for (f, _) in next.faces().iter() {
        assert_eq!(updated.face(f), fresh.face(f), "{f:?}");
    }
    for (e, _) in next.edges().iter() {
        assert_eq!(updated.samples(e), fresh.samples(e), "{e:?}");
    }
}

/// The radius and the height of [`quarter_mantle`].
const QUARTER_RADIUS: f64 = 2.0;
const QUARTER_HEIGHT: f64 = 3.0;

/// A quarter of the mantle of a cylinder of [`QUARTER_RADIUS`] about z from z = 0 to [`QUARTER_HEIGHT`] as a sheet,
/// between the angles 0 and π/2: two arcs and two lines between four vertices. Returns the face and its arc at z = 0,
/// which runs over [0, π/2] of its circle.
fn quarter_mantle(world: &mut World) -> (FaceId, pm_topology::EdgeId) {
    let shell = sheet(world, 6);
    let (r, h) = (QUARTER_RADIUS, QUARTER_HEIGHT);
    let at = |angle: f64, z: f64| Vec3::new(r * pm_numerics::cos(angle), r * pm_numerics::sin(angle), z);
    let v = [at(0.0, 0.0), at(FRAC_PI_2, 0.0), at(FRAC_PI_2, h), at(0.0, h)].map(|p| world.add_vertex(p, None, None));
    let arc = |world: &mut World, z: f64, from, to| {
        world.add_edge(
            Curve::Circle(Circle::new(frame(z), r)),
            0.0,
            FRAC_PI_2,
            Some(from),
            Some(to),
            None,
            None,
        )
    };
    let line = |world: &mut World, angle: f64, from, to| {
        world.add_edge(
            Curve::Line(Line::new(at(angle, 0.0), Vec3::Z)),
            0.0,
            h,
            Some(from),
            Some(to),
            None,
            None,
        )
    };
    let (low, high) = (arc(world, 0.0, v[0], v[1]), arc(world, h, v[3], v[2]));
    let (right, left) = (line(world, FRAC_PI_2, v[1], v[2]), line(world, 0.0, v[0], v[3]));
    let along_u = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)));
    let along_v = |u: f64| PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0)));
    let lane = |edge, direction, pcurve| LaneSpec {
        edge,
        direction,
        pcurve,
    };
    let lanes = vec![
        lane(low, Direction::Along, along_u(0.0)),
        lane(right, Direction::Along, along_v(FRAC_PI_2)),
        lane(high, Direction::Against, along_u(h)),
        lane(left, Direction::Against, along_v(0.0)),
    ];
    let cylinder = Surface::Cylinder(Cylinder::new(frame(0.0), r));
    let face = world.add_face(
        shell,
        cylinder,
        Facing::Outward,
        name(42),
        None,
        vec![LoopSpec { lanes }],
    );
    (face, low)
}

/// A second edge on the curve of `edge` over its range, between its vertices, without lanes.
fn second_edge_on(world: &mut World, edge: pm_topology::EdgeId) -> pm_topology::EdgeId {
    let e = world.edge(edge);
    let (curve, t0, t1) = (e.curve().clone(), e.t0(), e.t1());
    let (start, end) = (e.start().map(|v| v.id()), e.end().map(|v| v.id()));
    world.add_edge(curve, t0, t1, start, end, None, None)
}

#[test]
fn an_edge_keeps_its_samples_beside_a_second_edge_on_its_curve_that_bounds_no_face_with_it() {
    // The arc at the foot of a quarter of a mantle, and a second edge on its circle between its vertices that bounds
    // no face, as a step of an operation leaves one before its faces are built. The second edge lies under every
    // sample of the arc but is a side of no polygon the arc is a side of: the arc keeps the samples it has without
    // it, and the face meshes as without it. Before, the arc was left with its two ends, a side over a quarter turn,
    // on which the refinement of the face ran to the limit of its points.
    let mut world = World::new();
    let (face, low) = quarter_mantle(&mut world);
    let samples = |world: &World| {
        crate::tessellate::edge_samples(
            world.edge(low),
            quality().chord(),
            quality().angle(),
            crate::tessellate::SpanSamples::Every,
        )
    };
    let alone = samples(&world);
    assert!(alone.len() > 2, "the arc needs points inside it: {alone:?}");
    let mesh = world.face(face).mesh(quality());
    let second = second_edge_on(&mut world, low);
    assert_eq!(samples(&world), alone);
    assert_eq!(world.face(face).mesh(quality()), mesh);
    // The second edge in a face of its own, which the arc does not bound: still no polygon of both.
    let shell = sheet(&mut world, 7);
    let (start, end) = (
        world.edge(second).start().expect("a vertex").id(),
        world.edge(second).end().expect("a vertex").id(),
    );
    let chord = world.add_edge(
        Curve::Line(Line::new(
            Vec3::new(QUARTER_RADIUS, 0.0, 0.0),
            Vec3::new(-FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.0),
        )),
        0.0,
        QUARTER_RADIUS * SQRT_2,
        Some(start),
        Some(end),
        None,
        None,
    );
    let circle = PCurve::Circle2(pm_geometry::Circle2::new(
        pm_geometry::Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)),
        QUARTER_RADIUS,
    ));
    let across = PCurve::Line2(Line2::new(
        Vec2::new(QUARTER_RADIUS, 0.0),
        Vec2::new(-FRAC_1_SQRT_2, FRAC_1_SQRT_2),
    ));
    let lanes = vec![
        LaneSpec {
            edge: second,
            direction: Direction::Along,
            pcurve: circle,
        },
        LaneSpec {
            edge: chord,
            direction: Direction::Against,
            pcurve: across,
        },
    ];
    let plane = Surface::Plane(Plane::new(frame(0.0)));
    world.add_face(shell, plane, Facing::Outward, name(43), None, vec![LoopSpec { lanes }]);
    assert_eq!(samples(&world), alone);
}

#[test]
fn an_edge_loses_the_samples_that_lie_on_an_edge_it_bounds_a_face_with() {
    // The same arc and second edge, now the two sides of one face between them, which has no width: every inner
    // sample of the arc lies on the other side of that polygon, and the arc keeps its ends alone.
    let mut world = World::new();
    let (_, low) = quarter_mantle(&mut world);
    let second = second_edge_on(&mut world, low);
    let shell = sheet(&mut world, 7);
    let along_u = || PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
    let lanes = vec![
        LaneSpec {
            edge: low,
            direction: Direction::Against,
            pcurve: along_u(),
        },
        LaneSpec {
            edge: second,
            direction: Direction::Along,
            pcurve: along_u(),
        },
    ];
    let cylinder = Surface::Cylinder(Cylinder::new(frame(0.0), QUARTER_RADIUS));
    world.add_face(
        shell,
        cylinder,
        Facing::Outward,
        name(43),
        None,
        vec![LoopSpec { lanes }],
    );
    let left = crate::tessellate::edge_samples(
        world.edge(low),
        quality().chord(),
        quality().angle(),
        crate::tessellate::SpanSamples::Every,
    );
    assert_eq!(left, vec![0.0, FRAC_PI_2]);
}

/// A straight edge from the origin to (1, 0, 0) on a cubic with the parameter of its length and one inner knot at
/// `knot`, between new vertices of the tolerance `tol` at its ends.
fn straight_spline_edge(world: &mut World, knot: f64, tol: f64) -> pm_topology::EdgeId {
    let knots = vec![0.0, 0.0, 0.0, 0.0, knot, 1.0, 1.0, 1.0, 1.0];
    // Control points at the Greville abscissae: the curve at t is (t, 0, 0).
    let points = pm_geometry::greville_abscissae(3, &knots, false)
        .into_iter()
        .map(|x| Vec3::new(x, 0.0, 0.0))
        .collect();
    let knots = pm_geometry::KnotVector::new(3, knots, false).expect("a simple inner knot");
    let curve = pm_geometry::NurbsCurve::new(std::sync::Arc::new(knots), points, Vec::new()).expect("regular");
    let start = world.add_vertex(Vec3::ZERO, Some(tol), None);
    let end = world.add_vertex(Vec3::new(1.0, 0.0, 0.0), Some(tol), None);
    world.add_edge(
        Curve::Nurbs(std::sync::Arc::new(curve)),
        0.0,
        1.0,
        Some(start),
        Some(end),
        None,
        None,
    )
}

#[test]
fn an_edge_loses_the_samples_that_lie_at_its_vertex() {
    // A sample at the boundary of a span a tenth of the linear resolution before the end of the edge lies at its end
    // vertex: the vertex is that point of the polygon. The general case, the same knot in the middle, keeps it.
    let samples = |knot: f64, tol: f64| {
        let mut world = World::new();
        let edge = straight_spline_edge(&mut world, knot, tol);
        crate::tessellate::edge_samples(
            world.edge(edge),
            quality().chord(),
            quality().angle(),
            crate::tessellate::SpanSamples::Every,
        )
    };
    assert_eq!(samples(0.5, LINEAR_RESOLUTION), vec![0.0, 0.5, 1.0]);
    let near = 1.0 - LINEAR_RESOLUTION / 10.0;
    assert_eq!(samples(near, LINEAR_RESOLUTION), vec![0.0, 1.0]);
    assert_eq!(samples(1.0 - near, LINEAR_RESOLUTION), vec![0.0, 1.0]);
    // What lies at a vertex follows its tolerance: a sample 0.0005 before the end is a point of its own at the linear
    // resolution, and lies at a vertex of the largest local tolerance.
    let inside = 1.0 - MAX_LOCAL_TOL / 2.0;
    assert_eq!(samples(inside, LINEAR_RESOLUTION), vec![0.0, inside, 1.0]);
    assert_eq!(samples(inside, MAX_LOCAL_TOL), vec![0.0, 1.0]);
}

#[test]
fn the_samples_as_needed_are_those_at_every_span_where_every_span_asks_for_points() {
    // The circles of a cylinder at a chord of 0.01 and a fifth of a radian need points well inside every quarter, so
    // the runs of whole spans are single spans and both ways give the same samples (the special case against the
    // general one); at a coarse chord and an eighth of a turn a quarter is fine on its own, and two are not.
    let mut world = World::new();
    turned_solid_cylinder(&mut world, 2.0, 3.0, 1.0);
    for (e, _) in world.edges().iter() {
        let edge = world.edge(e);
        let (chord, angle) = (quality().chord(), quality().angle());
        assert_eq!(
            crate::tessellate::edge_samples(edge, chord, angle, crate::tessellate::SpanSamples::AsNeeded),
            crate::tessellate::edge_samples(edge, chord, angle, crate::tessellate::SpanSamples::Every),
            "{e:?}"
        );
        let coarse = crate::tessellate::edge_samples(edge, 10.0, FRAC_PI_4, crate::tessellate::SpanSamples::AsNeeded);
        assert_eq!(
            coarse,
            crate::tessellate::edge_samples(edge, 10.0, FRAC_PI_4, crate::tessellate::SpanSamples::Every)
        );
    }
}

#[test]
fn some_faces_of_a_world_draw_with_their_edges_and_vertices() {
    let mut world = World::new();
    let a = square(&mut world, 1.0, Facing::Outward);
    mantle(&mut world, 0.0);
    let value = TracedWorld::faces(world, vec![a]);
    assert_eq!(value.describe(), "of a world: 1 faces, 4 edges, 4 vertices");
    assert_eq!(drawn(&value).len(), 1 + 4 + 4);
}

/// The corners of the six faces of a box from its corners 0 to 7 (bit 0 for x, bit 1 for y, bit 2 for z),
/// counterclockwise seen from outside.
const BOX_FACES: [[usize; 4]; 6] = [
    [0, 2, 3, 1],
    [4, 5, 7, 6],
    [0, 1, 5, 4],
    [2, 6, 7, 3],
    [0, 4, 6, 2],
    [1, 3, 7, 5],
];

/// A box from `min` with the sides `size` as faces of `shell`, each on a plane whose normal points out of the box;
/// with `cavity` the faces are turned to the inside, a hole in a solid.
pub(crate) fn add_box(world: &mut World, shell: ShellId, min: Vec3, size: Vec3, cavity: bool) {
    let corner = |i: usize| {
        let pick = |bit: usize, side: f64| if i & bit == 0 { 0.0 } else { side };
        min + Vec3::new(pick(1, size.x), pick(2, size.y), pick(4, size.z))
    };
    let vertices: Vec<_> = (0..8).map(|i| world.add_vertex(corner(i), None, None)).collect();
    let mut edges = std::collections::BTreeMap::new();
    for (k, corners) in BOX_FACES.iter().enumerate() {
        let mut corners = *corners;
        if cavity {
            corners.reverse();
        }
        let o = corner(corners[0]);
        let (along, across) = (corner(corners[1]) - o, corner(corners[3]) - o);
        let frame = Frame::new(o, along.cross(across), along).expect("the sides of a face are not parallel");
        let uv = |p: Vec3| Vec2::new((p - o).dot(frame.x()), (p - o).dot(frame.y()));
        let mut lanes = Vec::new();
        for i in 0..4 {
            let (a, b) = (corners[i], corners[(i + 1) % 4]);
            let (s, e) = (a.min(b), a.max(b));
            let d = corner(e) - corner(s);
            let length = d.length();
            let edge = *edges.entry((s, e)).or_insert_with(|| {
                world.add_edge(
                    Curve::Line(Line::new(corner(s), d * (1.0 / length))),
                    0.0,
                    length,
                    Some(vertices[s]),
                    Some(vertices[e]),
                    None,
                    None,
                )
            });
            lanes.push(LaneSpec {
                edge,
                direction: if a == s { Direction::Along } else { Direction::Against },
                pcurve: PCurve::Line2(Line2::new(
                    uv(corner(s)),
                    (uv(corner(e)) - uv(corner(s))) * (1.0 / length),
                )),
            });
        }
        let plane = Surface::Plane(Plane::new(frame));
        world.add_face(
            shell,
            plane,
            Facing::Outward,
            name(20 + k as u32),
            None,
            vec![LoopSpec { lanes }],
        );
    }
}

/// A solid box from `min` with the sides `size`.
pub(crate) fn solid_box(world: &mut World, min: Vec3, size: Vec3) -> (BodyId, ShellId) {
    let body = world.add_body(BodyKind::Solid, name(6));
    let shell = world.add_shell(body);
    add_box(world, shell, min, size, false);
    (body, shell)
}

/// A solid cylinder of radius `r` from z = 0 to z = `h` about the z axis: a mantle with two rings, the bottom an
/// `Inward` face on the plane z = 0 (whose normal points up), the top an `Outward` one.
pub(crate) fn solid_cylinder(world: &mut World, r: f64, h: f64) -> BodyId {
    turned_solid_cylinder(world, r, h, 0.0)
}

/// The frame at height `z` with its x axis turned by `angle` about the z axis.
fn turned_frame(z: f64, angle: f64) -> Frame {
    let x = Vec3::new(pm_numerics::cos(angle), pm_numerics::sin(angle), 0.0);
    Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, x).expect("not parallel")
}

/// The circle of radius `r` in the plane frame(0) as a curve of its parameter plane, starting at the angle `angle`.
fn turned_disk(r: f64, angle: f64) -> PCurve {
    let (c, s) = (pm_numerics::cos(angle), pm_numerics::sin(angle));
    PCurve::Circle2(pm_geometry::Circle2::new(
        pm_geometry::Frame2::new(Vec2::ZERO, Vec2::new(c, s), Vec2::new(-s, c)),
        r,
    ))
}

/// A one-lane loop.
fn one(edge: pm_topology::EdgeId, direction: Direction, pcurve: PCurve) -> LoopSpec {
    LoopSpec {
        lanes: vec![LaneSpec {
            edge,
            direction,
            pcurve,
        }],
    }
}

/// A solid cylinder as [`solid_cylinder`] whose top circle starts at the angle `offset`, off the line where the mesh
/// of the mantle closes (u = 0, where the bottom circle starts).
fn turned_solid_cylinder(world: &mut World, r: f64, h: f64, offset: f64) -> BodyId {
    let body = world.add_body(BodyKind::Solid, name(7));
    let shell = world.add_shell(body);
    let ring = |world: &mut World, z: f64, angle: f64| {
        world.add_edge(
            Curve::Circle(Circle::new(turned_frame(z, angle), r)),
            0.0,
            TAU,
            None,
            None,
            None,
            None,
        )
    };
    let (bottom, top) = (ring(world, 0.0, 0.0), ring(world, h, offset));
    let rim = |u: f64, v: f64| PCurve::Line2(Line2::new(Vec2::new(u, v), Vec2::new(1.0, 0.0)));
    let disk = |angle: f64| turned_disk(r, angle);
    let mantle = Surface::Cylinder(Cylinder::new(frame(0.0), r));
    let loops = vec![
        one(bottom, Direction::Along, rim(0.0, 0.0)),
        one(top, Direction::Against, rim(offset, h)),
    ];
    world.add_face(shell, mantle, Facing::Outward, name(30), None, loops);
    let plane = |z: f64| Surface::Plane(Plane::new(frame(z)));
    let loops = vec![one(bottom, Direction::Against, disk(0.0))];
    world.add_face(shell, plane(0.0), Facing::Inward, name(31), None, loops);
    let loops = vec![one(top, Direction::Along, disk(offset))];
    world.add_face(shell, plane(h), Facing::Outward, name(32), None, loops);
    body
}

/// A solid ball: one face on a whole sphere, without loops.
pub(crate) fn solid_ball(world: &mut World, centre: Vec3, r: f64) -> BodyId {
    let body = world.add_body(BodyKind::Solid, name(8));
    let shell = world.add_shell(body);
    let frame = Frame::new(centre, Vec3::new(0.3, -0.2, 1.0), Vec3::X).expect("not parallel");
    let sphere = Surface::Sphere(Sphere::new(frame, r));
    world.add_face(shell, sphere, Facing::Outward, name(33), None, vec![]);
    body
}

/// The bow of the two arcs of [`crescent_prism`] over the line between their ends, the nearer one first.
const CRESCENT_BOWS: [f64; 2] = [0.010, 0.014];

/// A solid prism from z = 0 to z = 1 over the crescent between two arcs from (−1, 0) to (1, 0), which rise towards +y
/// by [`CRESCENT_BOWS`]: its caps are narrower than a chord at which both arcs are straight. With `split` the nearer
/// arc has a vertex at its middle, on both caps. Returns the body and its cap at z = 1.
pub(crate) fn crescent_prism(world: &mut World, split: bool) -> (BodyId, FaceId) {
    let body = world.add_body(BodyKind::Solid, name(9));
    let shell = world.add_shell(body);
    // Per arc its radius, the depth of its centre below the line of its ends, and the angle at which it starts, at
    // (1, 0): it runs from there to (−1, 0). The angles count from the diagonal between x and y, so that no quarter of
    // a circle, a boundary between two of its spans, lies on an arc.
    let arcs = CRESCENT_BOWS.map(|bow| {
        let radius = (1.0 + bow * bow) / (2.0 * bow);
        let depth = radius - bow;
        (radius, depth, pm_numerics::atan2(depth, 1.0) - FRAC_PI_4)
    });
    let at =
        |depth: f64, z: f64| Frame::new(Vec3::new(0.0, -depth, z), Vec3::Z, Vec3::X + Vec3::Y).expect("not parallel");
    let heights = [0.0, 1.0];
    let corners = heights.map(|z| [1.0, -1.0].map(|x| world.add_vertex(Vec3::new(x, 0.0, z), None, None)));
    // Per height the pieces of the two arcs, each with its range.
    let mut pieces: Vec<[Vec<(EdgeId, f64, f64)>; 2]> = Vec::new();
    for (level, z) in heights.into_iter().enumerate() {
        let [right, left] = corners[level];
        let middle = split.then(|| world.add_vertex(Vec3::new(0.0, CRESCENT_BOWS[0], z), None, None));
        let mut of_arc = |k: usize, from: f64, to: f64, start: VertexId, end: VertexId| {
            let (radius, depth, _) = arcs[k];
            let circle = Curve::Circle(Circle::new(at(depth, z), radius));
            (
                world.add_edge(circle, from, to, Some(start), Some(end), None, None),
                from,
                to,
            )
        };
        let [near, far] = arcs.map(|(_, _, from)| (from, FRAC_PI_2 - from));
        let near = match middle {
            Some(v) => vec![
                of_arc(0, near.0, FRAC_PI_4, right, v),
                of_arc(0, FRAC_PI_4, near.1, v, left),
            ],
            None => vec![of_arc(0, near.0, near.1, right, left)],
        };
        pieces.push([near, vec![of_arc(1, far.0, far.1, right, left)]]);
    }
    let upright = [0, 1].map(|side| {
        let foot = Vec3::new([1.0, -1.0][side], 0.0, 0.0);
        let (low, high) = (corners[0][side], corners[1][side]);
        world.add_edge(
            Curve::Line(Line::new(foot, Vec3::Z)),
            0.0,
            1.0,
            Some(low),
            Some(high),
            None,
            None,
        )
    });
    let line = |from: Vec2, d: Vec2| PCurve::Line2(Line2::new(from, d));
    let lane = |edge, direction, pcurve| LaneSpec {
        edge,
        direction,
        pcurve,
    };
    // A loop run the other way.
    let turned = |lanes: Vec<LaneSpec>| -> Vec<LaneSpec> {
        let back = |l: LaneSpec| LaneSpec {
            direction: l.direction.reversed(),
            ..l
        };
        lanes.into_iter().rev().map(back).collect()
    };
    // The caps: along the nearer arc from the left to the right, back along the farther one. The loop of the cap that
    // is seen from below runs the other way.
    let mut cap = None;
    for (level, facing) in [(0, Facing::Inward), (1, Facing::Outward)] {
        let on_plane = |k: usize| {
            let (radius, depth, _) = arcs[k];
            let (x, y) = (
                Vec2::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2),
                Vec2::new(-FRAC_1_SQRT_2, FRAC_1_SQRT_2),
            );
            let frame = pm_geometry::Frame2::new(Vec2::new(0.0, -depth), x, y);
            PCurve::Circle2(pm_geometry::Circle2::new(frame, radius))
        };
        let [near, far] = &pieces[level];
        let mut lanes: Vec<LaneSpec> = near
            .iter()
            .rev()
            .map(|p| lane(p.0, Direction::Against, on_plane(0)))
            .collect();
        lanes.extend(far.iter().map(|p| lane(p.0, Direction::Along, on_plane(1))));
        if facing == Facing::Inward {
            lanes = turned(lanes);
        }
        let plane = Surface::Plane(Plane::new(frame(heights[level])));
        let number = name(40 + level as u32);
        cap = Some(world.add_face(shell, plane, facing, number, None, vec![LoopSpec { lanes }]));
    }
    // The walls: the material lies outside the cylinder of the nearer arc and inside that of the farther one.
    for (k, facing) in [(0, Facing::Inward), (1, Facing::Outward)] {
        let (radius, depth, from) = arcs[k];
        let around = |v: f64| line(Vec2::new(0.0, v), Vec2::new(1.0, 0.0));
        let up = |u: f64| line(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0));
        let mut lanes: Vec<LaneSpec> = pieces[0][k]
            .iter()
            .map(|p| lane(p.0, Direction::Along, around(0.0)))
            .collect();
        lanes.push(lane(upright[1], Direction::Along, up(FRAC_PI_2 - from)));
        lanes.extend(
            pieces[1][k]
                .iter()
                .rev()
                .map(|p| lane(p.0, Direction::Against, around(1.0))),
        );
        lanes.push(lane(upright[0], Direction::Against, up(from)));
        if facing == Facing::Inward {
            lanes = turned(lanes);
        }
        let cylinder = Surface::Cylinder(Cylinder::new(at(depth, 0.0), radius));
        world.add_face(
            shell,
            cylinder,
            facing,
            name(42 + k as u32),
            None,
            vec![LoopSpec { lanes }],
        );
    }
    (body, cap.expect("two caps"))
}

/// The diagonal inertia tensor with these entries.
fn diagonal(xx: f64, yy: f64, zz: f64) -> pm_numerics::Mat3 {
    pm_numerics::Mat3::from_rows(
        Vec3::new(xx, 0.0, 0.0),
        Vec3::new(0.0, yy, 0.0),
        Vec3::new(0.0, 0.0, zz),
    )
}

/// Checks the mass properties of `body`, computed with the relative target `relative` of `volume`, against the
/// exact values: the volume within the target, the centroid and the inertia within the target scaled to them.
fn check_masses(world: &World, body: BodyId, volume: f64, centroid: Vec3, inertia: pm_numerics::Mat3) {
    let target = MASS_TARGET * volume;
    let m = world.body(body).mass_properties(target).expect("converges");
    assert!(
        (m.volume - volume).abs() <= target,
        "volume {} instead of {volume}",
        m.volume
    );
    let size = world.body(body).bounding_box(&Transform::IDENTITY).diagonal();
    assert!(
        m.centroid.dist(centroid) <= size * MASS_TARGET * 10.0,
        "centroid {:?} instead of {centroid:?}",
        m.centroid
    );
    let scale = inertia.values.iter().fold(0.0, |s: f64, x| s.max(x.abs()));
    for (got, want) in m.inertia.values.iter().zip(inertia.values) {
        assert!(
            (got - want).abs() <= scale * MASS_TARGET * 100.0,
            "inertia {:?} instead of {inertia:?}",
            m.inertia
        );
    }
}

/// The relative target of the tests of the mass properties, as the part tests use it.
const MASS_TARGET: f64 = 1e-9;

#[test]
fn a_box_has_the_volume_centroid_and_inertia_of_a_box() {
    let mut world = World::new();
    let (min, size) = (Vec3::new(1.0, -2.0, 3.0), Vec3::new(2.0, 3.0, 4.0));
    let (body, _) = solid_box(&mut world, min, size);
    let v = size.x * size.y * size.z;
    let (a, b, c) = (size.x * size.x, size.y * size.y, size.z * size.z);
    let inertia = diagonal(v * (b + c) / 12.0, v * (c + a) / 12.0, v * (a + b) / 12.0);
    check_masses(&world, body, v, min + size * 0.5, inertia);
    let area = world.body(body).area(1e-9).expect("converges");
    assert!((area - 2.0 * (6.0 + 12.0 + 8.0)).abs() <= 1e-9);
}

#[test]
fn the_area_of_a_plane_face_takes_the_columns_of_the_sides_that_have_any() {
    // Of the four sides of a rectangle two run along the columns and one lies on their base; the density along the
    // fourth is a constant, which the seven nodes of the first rule integrate, each with one node across.
    let mut world = World::new();
    let (cube, _) = solid_box(&mut world, Vec3::ZERO, Vec3::new(2.0, 3.0, 4.0));
    let (area, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
        world.body(cube).area(1e-9).expect("converges")
    });
    assert!((area - 52.0).abs() <= 1e-9);
    let evaluations = record.expect("recorded").counters.get(Counter::SurfaceEvaluations);
    assert_eq!(evaluations, 6 * 7);
}

/// A sheet of the one face of `surface` inside the circle of the radius `radius` about `centre` in its parameter plane.
fn disc_on(surface: Surface, centre: Vec2, radius: f64) -> (World, FaceId) {
    let mut world = World::new();
    let shell = sheet(&mut world, 4);
    let axes = pm_geometry::Frame2::new(centre, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
    let pcurve = PCurve::Circle2(pm_geometry::Circle2::new(axes, radius));
    let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), pcurve.clone())));
    let ring = world.add_edge(curve, 0.0, TAU, None, None, None, None);
    let lanes = vec![LaneSpec {
        edge: ring,
        direction: Direction::Along,
        pcurve,
    }];
    let loops = vec![LoopSpec { lanes }];
    let face = world.add_face(shell, surface, Facing::Outward, name(13), None, loops);
    name_all(&mut world);
    (world, face)
}

/// The integrals of [`by_triangles_and_columns`].
type Integrals = Result<[f64; 6], SolveError>;

/// The integrals over `face` of the area and of polynomials of the point and the area vector up to the highest degree
/// that the mass properties take, in units of the size of its box, by its triangles and by its columns, none if it has no
/// columns.
fn by_triangles_and_columns(face: pm_topology::FaceRef<'_>, target: f64) -> (Integrals, Option<Integrals>) {
    use crate::columns::Columns;
    use crate::mass::density_by_triangles;
    use crate::tessellate::PlaneRegion;

    const COARSE: f64 = 1e3;
    let target = QuadratureTarget::absolute(target);
    let unit = 1.0 / face.space_box().diagonal();
    let density = |d: &SurfaceDerivatives, area: f64| {
        let (p, n) = (d.at(0, 0) * unit, d.at(1, 0).cross(d.at(0, 1)) * (unit * unit));
        let (xx, yy, zz) = (p.x * p.x, p.y * p.y, p.z * p.z);
        let area = area * unit * unit;
        [area, p.dot(n), xx * n.x, xx * p.y * n.x, yy * p.y * n.y, zz * p.x * n.z]
    };
    let columns = Columns::new(face, COARSE, FRAC_PI_4).expect("the crossings are found");
    let by_columns = columns.map(|c| c.integral(3, target, &density));
    let region = PlaneRegion::new(face, MeshQuality::new(COARSE, FRAC_PI_4));
    let surface = face.surface();
    let by_triangles = density_by_triangles(face, &region, target, &|uv: Vec2| {
        let (d, area) = surface.derivatives_and_area_density(uv.x, uv.y);
        density(&d, area)
    });
    (by_triangles, by_columns)
}

#[test]
fn columns_give_what_the_triangles_give_on_every_kind_of_face() {
    let mut faces: Vec<(&str, World, FaceId)> = Vec::new();
    let mut add = |what, make: &dyn Fn(&mut World) -> FaceId| {
        let mut world = World::new();
        let face = make(&mut world);
        faces.push((what, world, face));
    };
    add("a square with a hole", &square_with_a_hole);
    add("a disc with a slit", &disc_with_a_slit);
    add("a ring", &|world| ring_on_tube(world).0);
    add("the notched mantle of a cylinder", &notched_mantle);
    add("a quarter of a mantle", &|world| quarter_mantle(world).0);
    add("a band around a torus", &|world| {
        band_across_two_pi(world, 5.0, 2.0, 1.5 * PI, 0.5 * PI)
    });
    add("a square facing down", &|world| square(world, 3.0, Facing::Inward));
    let tilted = |z: f64| Frame::new(Vec3::new(1.0, 2.0, z), Vec3::new(1.0, 1.0, 2.0), Vec3::X).expect("a frame");
    let spline = |points: [Vec3; 6]| {
        let knots =
            Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.5, 3.0, 3.0, 3.0, 3.0], false).expect("knots"));
        Curve::Nurbs(Arc::new(
            pm_geometry::NurbsCurve::new(knots, points.to_vec(), Vec::new()).expect("a spline"),
        ))
    };
    let profile = spline([0.0, 1.0, 2.0, 3.0, 4.0, 5.0].map(|x: f64| Vec3::new(x, x * (3.0 - x) * 0.3, 0.1 * x)));
    let winding = Surface::Nurbs(Arc::new(gently_winding_sheet()));
    let offset = pm_geometry::OffsetSurface::on(winding.clone(), 0.2).expect("a NURBS carries an offset");
    for (what, surface, centre, radius) in [
        (
            "a disc on a plane",
            Surface::Plane(Plane::new(tilted(3.0))),
            Vec2::new(4.0, -3.0),
            2.0,
        ),
        (
            "a disc on a cylinder",
            Surface::Cylinder(Cylinder::new(tilted(0.0), 2.0)),
            Vec2::new(6.0, 1.0),
            1.2,
        ),
        (
            "a disc on a cone",
            Surface::Cone(Cone::new(tilted(0.0), 2.0, 0.6)),
            Vec2::new(6.0, 1.0),
            1.5,
        ),
        (
            "a disc on a sphere",
            Surface::Sphere(Sphere::new(tilted(0.0), 3.0)),
            Vec2::new(6.0, 0.3),
            1.0,
        ),
        (
            "a disc on a torus",
            Surface::Torus(Torus::new(tilted(0.0), 4.0, 1.5)),
            Vec2::new(6.0, 3.0),
            1.4,
        ),
        (
            "a disc on an extrusion",
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z))),
            Vec2::new(1.4, 7.0),
            1.2,
        ),
        ("a disc on a spline surface", winding.clone(), Vec2::new(5.5, 2.5), 2.0),
        (
            "a disc on an offset",
            Surface::Offset(Arc::new(offset)),
            Vec2::new(5.5, 2.5),
            2.0,
        ),
        ("a disc on a round", box_round(), Vec2::new(5.0, 0.0), 0.7),
    ] {
        let (world, face) = disc_on(surface, centre, radius);
        faces.push((what, world, face));
    }
    for rest in [false, true] {
        let (world, face) = notch_of_a_sphere(rest);
        faces.push((
            if rest {
                "the sphere around a notch"
            } else {
                "a notch of a sphere"
            },
            world,
            face,
        ));
    }
    let (world, face) = rectangle_on(winding, (0.5, 6.5), (0.5, 4.5));
    faces.push(("a rectangle of a spline surface", world, face));
    let sphere = Surface::Sphere(Sphere::new(tilted(1.0), 2.0));
    let mut world = World::new();
    let shell = sheet(&mut world, 3);
    let ball = world.add_face(shell, sphere, Facing::Outward, name(12), None, vec![]);
    faces.push(("a ball", world, ball));
    for (what, world, face) in &faces {
        const TARGET: f64 = 1e-9;
        let (triangles, columns) = by_triangles_and_columns(world.face(*face), TARGET);
        let columns = columns.unwrap_or_else(|| panic!("{what} has columns"));
        let (Ok(triangles), Ok(columns)) = (triangles, columns) else {
            panic!("{what}: {triangles:?} by triangles, {columns:?} by columns");
        };
        for (k, (a, b)) in triangles.iter().zip(columns).enumerate() {
            assert!(
                (a - b).abs() <= 2.0 * TARGET,
                "{what}, integral {k}: {a} by triangles, {b} by columns"
            );
        }
    }
}

#[test]
fn a_face_that_closes_along_v_has_no_columns_and_is_measured_by_triangles() {
    let mut world = World::new();
    let faces = [
        (torus_with_a_hole(&mut world, 5.0, 2.0), None),
        // The band around the tube over an angle of the axis: r · 2π · R · angle.
        (band_along_an_arc(&mut world, 5.0, 2.0, 1.0, 0.0), Some(TAU * 2.0 * 5.0)),
    ];
    for (face, area) in faces {
        assert_eq!(by_triangles_and_columns(world.face(face), 1e-9).1, None);
        let measured = world.face(face).area().expect("the triangles converge");
        if let Some(area) = area {
            assert!((measured - area).abs() < 1e-6, "{measured} instead of {area}");
        }
    }
}

#[test]
fn the_areas_of_the_faces_are_per_face_and_add_up_to_the_area() {
    let mut world = World::new();
    let (cube, _) = solid_box(&mut world, Vec3::ZERO, Vec3::new(2.0, 3.0, 4.0));
    let body = world.body(cube);
    let areas = body.face_areas(1e-9).expect("the areas converge");
    let mut faces: Vec<FaceId> = body.faces().map(|f| f.id()).collect();
    faces.sort();
    assert_eq!(areas.iter().map(|a| a.0).collect::<Vec<_>>(), faces);
    let mut values: Vec<f64> = areas.iter().map(|a| a.1).collect();
    values.sort_by(f64::total_cmp);
    for (value, expected) in values.iter().zip([6.0, 6.0, 8.0, 8.0, 12.0, 12.0]) {
        assert!((value - expected).abs() < 1e-9, "{value} against {expected}");
    }
    assert_eq!(values.len(), 6);
    let sum: f64 = areas.iter().map(|a| a.1).sum();
    assert!((sum - body.area(1e-9).expect("the area converges")).abs() < 1e-12);
}

/// Whether two ways of computing the mass properties of one solid give the same: the same volume and every entry of the
/// inertia the same value ([`same_value`]), the same centroid ([`same_vector`]).
fn same_mass(a: &MassProperties, b: &MassProperties) -> bool {
    same_value(a.volume, b.volume)
        && same_vector(a.centroid, b.centroid)
        && a.inertia
            .values
            .iter()
            .zip(&b.inertia.values)
            .all(|(p, q)| same_value(*p, *q))
}

#[test]
fn the_area_and_the_mass_properties_together_are_those_apart() {
    // The special case (one triangulation per face for both) against the general one (each on its own), within the
    // accuracy of a measurement.
    let mut world = World::new();
    let (cube, _) = solid_box(&mut world, Vec3::new(1.0, -2.0, 3.0), Vec3::new(2.0, 3.0, 4.0));
    let cylinder = solid_cylinder(&mut world, 1.5, 2.0);
    let ball = solid_ball(&mut world, Vec3::new(5.0, 0.0, 0.0), 1.0);
    for body in [cube, cylinder, ball] {
        let b = world.body(body);
        let (area, mass) = b.area_and_mass_properties(1e-9, 1e-10).expect("converges");
        let (apart, mass_apart) = (
            b.area(1e-9).expect("converges"),
            b.mass_properties(1e-10).expect("converges"),
        );
        assert!(same_value(area, apart), "{area} against {apart}");
        assert!(same_mass(&mass, &mass_apart), "{mass:?} against {mass_apart:?}");
    }
}

#[test]
fn the_area_sensitivity_sums_the_curvature_of_the_faces_and_the_angles_at_the_edges() {
    // A box: only its twelve edges, each a right angle: 4·(a + b + c)·π/2. A cylinder: its mantle √2/r over 2πrh
    // (κ₁ = 1/r, κ₂ = 0) and its two rims, right angles along 2πr. A ball: 2/r over 4πr², the exact |2H|. A cavity
    // counts as the surface it is.
    let mut world = World::new();
    let size = Vec3::new(2.0, 3.0, 4.0);
    let (cube, _) = solid_box(&mut world, Vec3::new(1.0, -2.0, 3.0), size);
    let (r, h) = (1.5, 2.0);
    let cylinder = solid_cylinder(&mut world, r, h);
    let ball = solid_ball(&mut world, Vec3::new(5.0, 0.0, 0.0), r);
    let (hollow, _) = solid_box(&mut world, Vec3::ZERO, Vec3::new(4.0, 4.0, 4.0));
    let cavity = world.add_shell(hollow);
    add_box(
        &mut world,
        cavity,
        Vec3::new(1.0, 1.0, 1.0),
        Vec3::new(1.0, 2.0, 1.0),
        true,
    );
    let cases = [
        (cube, 2.0 * PI * (size.x + size.y + size.z)),
        (cylinder, std::f64::consts::SQRT_2 * TAU * h + 2.0 * TAU * r * FRAC_PI_2),
        (ball, 8.0 * PI * r),
        (hollow, 2.0 * PI * (12.0 + 4.0)),
    ];
    for (body, exact) in cases {
        let m = world
            .body(body)
            .area_sensitivity(QuadratureTarget::absolute(1e-9))
            .expect("converges");
        assert!((m - exact).abs() <= 1e-8, "{m} instead of {exact}");
    }
}

#[test]
fn the_area_sensitivity_converges_on_a_torus_whose_mean_curvature_changes_its_sign() {
    // A whole torus of major radius 2 and tube 1.5: on its inside H vanishes where R + 2r·cos v = 0, which a density
    // |2H| would kink. The density of the bound, √(2(κ₁² + κ₂²))·|S_u × S_v| = √2·√((R + r·cos v)² + (r·cos v)²) per
    // (u, v), summed over v by the midpoint rule and times 2π for u.
    let (major, minor) = (2.0, 1.5);
    let mut world = World::new();
    let body = world.add_body(BodyKind::Solid, name(8));
    let shell = world.add_shell(body);
    let torus = Surface::Torus(Torus::new(frame(0.0), major, minor));
    world.add_face(shell, torus, Facing::Outward, name(33), None, vec![]);
    let steps = 100_000;
    let exact: f64 = (0..steps)
        .map(|k| {
            let v = TAU * (k as f64 + 0.5) / steps as f64;
            let cos = pm_numerics::cos(v);
            let around = major + minor * cos;
            std::f64::consts::SQRT_2 * pm_numerics::sqrt(around * around + minor * minor * cos * cos)
        })
        .sum::<f64>()
        * (TAU / steps as f64)
        * TAU;
    let m = world
        .body(body)
        .area_sensitivity(QuadratureTarget::absolute(1e-6))
        .expect("converges");
    assert!((m - exact).abs() <= 1e-6, "{m} instead of {exact}");
}

/// The surface ruled along z with the height `height` over a cubic B-spline through `count` control points that
/// zigzag in y, over [0, `count` − 3] × [0, 1]: an inflection in nearly every span.
fn zigzag(count: usize, height: f64) -> NurbsSurface {
    let last = (count - 3) as f64;
    let u_knots: Vec<f64> = [0.0; 3]
        .into_iter()
        .chain((0..count - 2).map(|i| i as f64))
        .chain([last; 3])
        .collect();
    let u = Arc::new(KnotVector::new(3, u_knots, false).expect("clamped cubic knots"));
    let v = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("linear knots"));
    let mut points = Vec::new();
    for i in 0..count {
        let y = if i % 2 == 0 { 0.8 } else { -0.8 };
        for z in [0.0, height] {
            points.push(Vec3::new(i as f64, y, z));
        }
    }
    NurbsSurface::new(u, v, points, Vec::new()).expect("a regular ruled sheet")
}

#[test]
fn the_area_sensitivity_converges_on_a_ruled_sheet_whose_profile_winds_back_and_forth() {
    // Along the inflections both curvatures vanish and the density √2·|κ| has a kink along a whole line of the sheet.
    // Its S = √2 · h · ∫ |κ| ds = √2 · h · ∫ |C′ × C″| / |C′|² du over the profile C(u) = S(u, 0), summed by the
    // midpoint rule.
    let (count, height) = (24, 3.0);
    let surface = zigzag(count, height);
    let last = (count - 3) as f64;
    let (world, face) = rectangle_on(Surface::Nurbs(Arc::new(surface.clone())), (0.0, last), (0.0, 1.0));
    let body = world.face(face).body();
    let steps = 200_000;
    let turn: f64 = (0..steps)
        .map(|k| {
            let d = surface.derivatives(last * (k as f64 + 0.5) / steps as f64, 0.0, 2);
            let (first, second) = (d.at(1, 0), d.at(2, 0));
            first.cross(second).length() / first.dot(first)
        })
        .sum::<f64>()
        * (last / steps as f64);
    let exact = SQRT_2 * height * turn;
    let target = 1e-4;
    let absolute = body
        .area_sensitivity(QuadratureTarget::absolute(target))
        .expect("converges");
    assert!((absolute - exact).abs() <= target, "{absolute} instead of {exact}");
    // To a hundredth of S, as a tolerance needs it, and with an absolute bound far below that.
    let relative = body
        .area_sensitivity(QuadratureTarget::relative_or_absolute(1e-2, 1e-9))
        .expect("converges");
    assert!(
        (relative - exact).abs() <= 1e-2 * exact,
        "{relative} instead of {exact}"
    );
}

#[test]
fn a_cavity_is_left_out() {
    let mut world = World::new();
    let (body, _) = solid_box(&mut world, Vec3::ZERO, Vec3::new(4.0, 4.0, 4.0));
    let cavity = world.add_shell(body);
    let (min, size) = (Vec3::new(1.0, 1.0, 1.0), Vec3::new(1.0, 2.0, 1.0));
    add_box(&mut world, cavity, min, size, true);
    let (outer, inner) = (64.0, 2.0);
    let centroid = (Vec3::new(2.0, 2.0, 2.0) * outer - (min + size * 0.5) * inner) * (1.0 / (outer - inner));
    let m = world
        .body(body)
        .mass_properties(MASS_TARGET * outer)
        .expect("converges");
    assert!((m.volume - (outer - inner)).abs() <= MASS_TARGET * outer);
    assert!(m.centroid.dist(centroid) <= 1e-8);
    let area = world.body(body).area(1e-9).expect("converges");
    assert!((area - (96.0 + 10.0)).abs() <= 1e-9);
}

#[test]
fn a_cylinder_is_exact_despite_its_coarsely_sampled_circles() {
    let mut world = World::new();
    let (r, h) = (2.0, 3.0);
    let body = solid_cylinder(&mut world, r, h);
    let v = std::f64::consts::PI * r * r * h;
    let side = v * (3.0 * r * r + h * h) / 12.0;
    check_masses(
        &world,
        body,
        v,
        Vec3::new(0.0, 0.0, h / 2.0),
        diagonal(side, side, v * r * r / 2.0),
    );
    let area = world.body(body).area(1e-9).expect("converges");
    let exact = TAU * r * h + TAU * r * r;
    assert!((area - exact).abs() <= 1e-9, "area {area} instead of {exact}");
}

#[test]
fn a_ball_without_loops_is_the_whole_sphere() {
    let mut world = World::new();
    let (centre, r) = (Vec3::new(0.5, 1.0, -1.0), 1.5);
    let body = solid_ball(&mut world, centre, r);
    let v = 4.0 / 3.0 * std::f64::consts::PI * r * r * r;
    let i = 0.4 * v * r * r;
    check_masses(&world, body, v, centre, diagonal(i, i, i));
    let area = world.body(body).area(1e-9).expect("converges");
    assert!((area - 2.0 * TAU * r * r).abs() <= 1e-9);
}

/// A disc of radius 2 about the origin in the plane z = 0 as a sheet, its rim one edge from and to the vertex at
/// (0, 2) (the angle π/2, whose cosine rounds, so that the curve of the rim begins a rounding beside (0, 2) in the
/// parameter plane), and a slit from that vertex to the centre, its curve beginning exactly at (0, 2): the loop runs
/// round the rim, down the slit and back up.
fn disc_with_a_slit(world: &mut World) -> FaceId {
    let shell = sheet(world, 6);
    let (cos, sin) = (pm_numerics::cos(FRAC_PI_2), pm_numerics::sin(FRAC_PI_2));
    let top = world.add_vertex(Vec3::new(0.0, 2.0, 0.0), None, None);
    let centre = world.add_vertex(Vec3::ZERO, None, None);
    let start = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::new(cos, sin, 0.0)).expect("not parallel");
    let rim = world.add_edge(
        Curve::Circle(Circle::new(start, 2.0)),
        0.0,
        TAU,
        Some(top),
        Some(top),
        None,
        None,
    );
    let slit = world.add_edge(
        Curve::Line(Line::new(Vec3::new(0.0, 2.0, 0.0), -Vec3::Y)),
        0.0,
        2.0,
        Some(top),
        Some(centre),
        None,
        None,
    );
    let rim_uv = PCurve::Circle2(pm_geometry::Circle2::new(
        pm_geometry::Frame2::new(Vec2::ZERO, Vec2::new(cos, sin), Vec2::new(-sin, cos)),
        2.0,
    ));
    let slit_uv = PCurve::Line2(Line2::new(Vec2::new(0.0, 2.0), Vec2::new(0.0, -1.0)));
    let lane = |edge, direction, pcurve| LaneSpec {
        edge,
        direction,
        pcurve,
    };
    let lanes = vec![
        lane(rim, Direction::Along, rim_uv),
        lane(slit, Direction::Along, slit_uv.clone()),
        lane(slit, Direction::Against, slit_uv),
    ];
    let plane = Surface::Plane(Plane::new(frame(0.0)));
    let face = world.add_face(shell, plane, Facing::Outward, name(15), None, vec![LoopSpec { lanes }]);
    name_all(world);
    face
}

#[test]
fn a_slit_from_the_vertex_of_a_ring_bounds_nothing() {
    let mut world = World::new();
    let face = disc_with_a_slit(&mut world);
    let rim_start = world.face(face).lanes().next().expect("a lane").start_uv();
    assert_ne!(
        rim_start,
        Vec2::new(0.0, 2.0),
        "the rim begins a rounding beside the slit"
    );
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
    // The mesh is inscribed in the rim with a sagitta of at most the chord of the quality, 0.01, so it misses less
    // than 0.01 times the perimeter 4π.
    let disc = std::f64::consts::PI * 4.0;
    assert!(
        area <= disc && area > disc - 0.01 * 4.0 * std::f64::consts::PI,
        "the slit takes no area: {area}"
    );
    let body = world.face(face).body().id();
    let exact = world.body(body).area(1e-10).expect("converges");
    assert!((exact - disc).abs() <= 1e-10, "area {exact}");
}

#[test]
fn loops_that_cross_are_a_bug_of_the_face() {
    let mut world = World::new();
    let face = square_with_a_hole_at(&mut world, Vec2::new(3.7, 2.0));
    let bug = pm_errors::Bug::guard(|| Tessellation::new(&world, quality())).expect_err("the hole crosses the rim");
    assert_eq!(bug.kind, pm_errors::BugKind::Inconsistent);
    assert_eq!(bug.objects, vec![world.face(face).name().clone()]);
}

#[test]
fn the_area_of_sheets_with_holes_and_around_a_period() {
    let mut world = World::new();
    let face = square_with_a_hole(&mut world);
    let body = world.face(face).body().id();
    let area = world.body(body).area(1e-10).expect("converges");
    assert!((area - (16.0 - std::f64::consts::PI)).abs() <= 1e-10, "area {area}");
    let mut world = World::new();
    let face = mantle(&mut world, 1.0);
    let body = world.face(face).body().id();
    let area = world.body(body).area(1e-10).expect("converges");
    assert!((area - TAU * 2.0 * 3.0).abs() <= 1e-10, "area {area}");
}

/// The extrusion along z over v in [0, 5] of a cubic profile in the plane z = 0 that winds between y = ±0.3 at the
/// steps x = 0, 1, …, 11, its inner knots at u = 1 to 8: C2, so that the curvature of the profile is continuous and
/// its derivative jumps at each inner knot.
fn gently_winding_sheet() -> NurbsSurface {
    let count = 12;
    let last = (count - 3) as f64;
    let u_knots: Vec<f64> = [0.0; 3]
        .into_iter()
        .chain((0..count - 2).map(|i| i as f64))
        .chain([last; 3])
        .collect();
    let u = Arc::new(KnotVector::new(3, u_knots, false).expect("clamped cubic knots"));
    let v = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 5.0, 5.0], false).expect("linear knots"));
    let mut points = Vec::new();
    for i in 0..count {
        let y = if i % 2 == 0 { 0.3 } else { -0.3 };
        for z in [0.0, 5.0] {
            points.push(Vec3::new(i as f64, y, z));
        }
    }
    NurbsSurface::new(u, v, points, Vec::new()).expect("a regular ruled sheet")
}

#[test]
fn the_area_of_a_face_converges_where_the_regions_of_its_sides_cross_joints_of_its_surface() {
    // The offset of the winding sheet by d has the density |C′| · |1 − d κ| of its profile C: continuous, its derivative
    // jumping at the knots of u, joints of the second order of the offset. The face is the disc of radius r about
    // (c, 2.5) in the parameter plane: the regions between its chords and its circle cross the knots. As the
    // density depends on u alone, the area is ∫ ρ(u) · 2 √(r² − (u − c)²) du, with u = c + r sin θ the integral of
    // 2 r² cos² θ · ρ(c + r sin θ) over the pieces of θ between the knots, on each of which it is smooth.
    let (c, r, d) = (5.5, 2.0, 0.2);
    let base = Surface::Nurbs(Arc::new(gently_winding_sheet()));
    let offset = pm_geometry::OffsetSurface::on(base, d).expect("a NURBS carries an offset");
    let middle = Vec2::new(c, 2.5);
    let disc = Box2::new(middle - Vec2::new(r, r), middle + Vec2::new(r, r));
    assert!(offset.is_regular_over(disc), "the offset is regular over the disc");
    let surface = Surface::Offset(Arc::new(offset));
    let (world, face) = disc_on(surface.clone(), middle, r);
    let mut bounds = vec![-FRAC_PI_2];
    bounds.extend([4.0, 5.0, 6.0, 7.0].map(|knot: f64| pm_numerics::asin((knot - c) / r)));
    bounds.push(FRAC_PI_2);
    let exact: f64 = bounds
        .windows(2)
        .map(|w| {
            let density = |theta: f64| {
                let (sin, cos) = (pm_numerics::sin(theta), pm_numerics::cos(theta));
                2.0 * r * r * cos * cos * surface.area_density(c + r * sin, 0.0)
            };
            Quadrature::integrate(density, w[0], w[1], 1e-14).expect("smooth within a piece")
        })
        .sum();
    // Within a target far below the measurements of a body of that size, and at each within its target: the error
    // estimates hold where every piece is smooth.
    for target in [1e-9, 1e-11, 1e-13] {
        let area = world.face(face).body().area(target).expect("converges");
        assert!(
            (area - exact).abs() <= target,
            "area {area} instead of {exact} at the target {target}"
        );
    }
}

#[test]
fn measuring_a_body_gives_its_area_and_its_mass_properties_at_the_accuracy_of_its_box() {
    // The special case (one call at the accuracy of a measurement) against the general one (each integral with its
    // target), within the accuracy of a measurement; a sheet has an area only.
    let mut world = World::new();
    let (cube, _) = solid_box(&mut world, Vec3::new(1.0, -2.0, 3.0), Vec3::new(2.0, 3.0, 4.0));
    let cylinder = solid_cylinder(&mut world, 1.5, 2.0);
    for body in [cube, cylinder] {
        let b = world.body(body);
        let size = b.bounding_box(&Transform::IDENTITY).diagonal();
        let (area_target, mass_target) = (
            pm_numerics::MEASURE_ACCURACY * size * size,
            pm_numerics::MEASURE_ACCURACY * size * size * size,
        );
        let measured = b.measure().expect("converges");
        let (area, mass) = (
            b.area(area_target).expect("converges"),
            b.mass_properties(mass_target).expect("converges"),
        );
        assert!(same_value(measured.area, area), "{} against {area}", measured.area);
        let measured_mass = measured.mass.expect("a solid has mass properties");
        assert!(same_mass(&measured_mass, &mass), "{measured_mass:?} against {mass:?}");
    }
    let face = square(&mut world, 3.0, Facing::Outward);
    let sheet = world.face(face).body();
    let measured = sheet.measure().expect("converges");
    assert_eq!(measured.mass, None);
    let area = sheet.area(measured_target(sheet)).expect("converges");
    assert!(same_value(measured.area, area), "{} against {area}", measured.area);
}

/// The target of the area of a measurement of `body`.
fn measured_target(body: pm_topology::BodyRef<'_>) -> f64 {
    let size = body.bounding_box(&Transform::IDENTITY).diagonal();
    pm_numerics::MEASURE_ACCURACY * size * size
}

#[test]
fn the_inertia_about_a_point_adds_the_distance_of_the_centroid_by_the_parallel_axis_theorem() {
    // A box a × b × c with a corner at the origin: about its centre V · (b² + c²) / 12 about x, about the corner
    // V · (b² + c²) / 3, and the products V · a b / 4 negated beside the diagonal.
    let mut world = World::new();
    let (a, b, c) = (2.0, 3.0, 4.0);
    let (body, _) = solid_box(&mut world, Vec3::ZERO, Vec3::new(a, b, c));
    let mass = world.body(body).measure().expect("converges").mass.expect("a solid");
    let v = a * b * c;
    let about = mass.inertia_about(Vec3::ZERO);
    let expected = pm_numerics::Mat3::from_rows(
        Vec3::new(v * (b * b + c * c) / 3.0, -v * a * b / 4.0, -v * a * c / 4.0),
        Vec3::new(-v * a * b / 4.0, v * (a * a + c * c) / 3.0, -v * b * c / 4.0),
        Vec3::new(-v * a * c / 4.0, -v * b * c / 4.0, v * (a * a + b * b) / 3.0),
    );
    for (got, want) in about.values.iter().zip(expected.values) {
        assert!((got - want).abs() < 1e-6, "{about:?} instead of {expected:?}");
    }
    // About the centroid itself nothing is added.
    assert_eq!(mass.inertia_about(mass.centroid), mass.inertia);
}

#[test]
fn shifting_inertia_keeps_small_perpendicular_distances_beside_a_large_axial_distance() {
    let mass = MassProperties {
        volume: 1.0,
        centroid: Vec3::new(1e12, 1.0, 2.0),
        inertia: pm_numerics::Mat3::IDENTITY,
    };
    assert_eq!(mass.inertia_about(Vec3::ZERO).values[0], 6.0);
}

#[test]
fn combining_properties_does_not_form_overflowing_absolute_first_moments() {
    let mass = |x| MassProperties {
        volume: 1e300,
        centroid: Vec3::new(x, 0.0, 0.0),
        inertia: pm_numerics::Mat3::IDENTITY,
    };
    let together = MassProperties::combined(&[mass(1e12), mass(1e12 + 1.0)]).expect("two solids");
    assert_eq!(together.centroid, Vec3::new(1e12 + 0.5, 0.0, 0.0));
    assert!(together.inertia.values.iter().all(|entry| entry.is_finite()));
}

#[test]
fn the_principal_axes_of_a_box_are_its_edges_the_longest_first() {
    // The smallest moment is the one about the longest edge, here z: V · (a² + b²) / 12.
    let mut world = World::new();
    let (a, b, c) = (2.0, 3.0, 4.0);
    let (body, _) = solid_box(&mut world, Vec3::new(5.0, -1.0, 2.0), Vec3::new(a, b, c));
    let mass = world.body(body).measure().expect("converges").mass.expect("a solid");
    let (moments, axes) = mass.principal();
    let v = a * b * c;
    let expected = [
        v * (a * a + b * b) / 12.0,
        v * (a * a + c * c) / 12.0,
        v * (b * b + c * c) / 12.0,
    ];
    for (got, want) in moments.iter().zip(expected) {
        assert!((got - want).abs() < 1e-6, "{moments:?} instead of {expected:?}");
    }
    for (axis, along) in axes.iter().zip([Vec3::Z, Vec3::Y, Vec3::X]) {
        assert!(axis.cross(along).length() < 1e-9, "{axis:?} along {along:?}");
    }
    assert!(axes[0].cross(axes[1]).dist(axes[2]) < 1e-12, "right-handed");
}

#[test]
fn bodies_taken_together_have_the_mass_properties_of_the_body_they_form() {
    // The general case against the special one: two boxes side by side along x against the one box of both.
    let mut world = World::new();
    let (left, _) = solid_box(&mut world, Vec3::new(1.0, 2.0, 3.0), Vec3::new(2.0, 3.0, 4.0));
    let (right, _) = solid_box(&mut world, Vec3::new(3.0, 2.0, 3.0), Vec3::new(5.0, 3.0, 4.0));
    let (whole, _) = solid_box(&mut world, Vec3::new(1.0, 2.0, 3.0), Vec3::new(7.0, 3.0, 4.0));
    let mass = |body: BodyId| world.body(body).measure().expect("converges").mass.expect("a solid");
    let together = MassProperties::combined(&[mass(left), mass(right)]).expect("two solids");
    let one = mass(whole);
    assert!((together.volume - one.volume).abs() < 1e-7);
    assert!(together.centroid.dist(one.centroid) < 1e-9);
    for (got, want) in together.inertia.values.iter().zip(one.inertia.values) {
        assert!(
            (got - want).abs() < 1e-5,
            "{:?} instead of {:?}",
            together.inertia,
            one.inertia
        );
    }
    // One solid alone is itself, and none has no centroid.
    assert_eq!(MassProperties::combined(&[one]), Some(one));
    assert_eq!(MassProperties::combined(&[]), None);
}

#[test]
fn the_faces_of_a_solid_enclose_its_mass_properties() {
    // The special case (a body) against the general one (its faces as a region), for a box, a cylinder and a ball.
    let mut world = World::new();
    let (cube, _) = solid_box(&mut world, Vec3::new(1.0, -2.0, 3.0), Vec3::new(2.0, 3.0, 4.0));
    let cylinder = solid_cylinder(&mut world, 1.5, 2.0);
    let ball = solid_ball(&mut world, Vec3::new(5.0, 0.0, 0.0), 1.0);
    for body in [cube, cylinder, ball] {
        let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
        let region = world.enclosed_mass_properties(&faces, 1e-10).expect("converges");
        let solid = world.body(body).mass_properties(1e-10).expect("converges");
        assert!(same_mass(&region, &solid), "{region:?} against {solid:?}");
    }
}

#[test]
fn the_faces_of_two_solids_enclose_both_taken_together() {
    // Faces of two bodies as one region: the general case against the properties of both combined.
    let mut world = World::new();
    let (left, _) = solid_box(&mut world, Vec3::new(1.0, 2.0, 3.0), Vec3::new(2.0, 3.0, 4.0));
    let ball = solid_ball(&mut world, Vec3::new(9.0, 0.0, 0.0), 1.5);
    let faces: Vec<FaceId> = [left, ball]
        .iter()
        .flat_map(|&b| world.body(b).faces().map(|f| f.id()).collect::<Vec<_>>())
        .collect();
    let region = world.enclosed_mass_properties(&faces, 1e-9).expect("converges");
    let mass = |body: BodyId| world.body(body).mass_properties(1e-10).expect("converges");
    let together = MassProperties::combined(&[mass(left), mass(ball)]).expect("two solids");
    assert!((region.volume - together.volume).abs() < 1e-7);
    assert!(region.centroid.dist(together.centroid) < 1e-8);
}

#[test]
fn faces_turned_inside_out_are_a_bug_naming_their_body() {
    let mut world = World::new();
    let (body, shell) = solid_box(&mut world, Vec3::ZERO, Vec3::new(1.0, 2.0, 3.0));
    world.reverse_shell(shell);
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let payload = pm_errors::Bug::guard(|| world.enclosed_mass_properties(&faces, 1e-9)).expect_err("a bug");
    assert_eq!(payload.kind, pm_errors::BugKind::Inconsistent);
    assert_eq!(payload.objects, vec![world.body(body).name().clone()]);
}

#[test]
#[should_panic(expected = "enclosed by faces")]
fn no_faces_enclose_no_region() {
    let _ = World::new().enclosed_mass_properties(&[], 1e-9);
}

#[test]
fn mass_properties_carried_by_a_motion_are_those_of_the_moved_body() {
    // The properties carried by the motion against those measured on the body moved, for a turn with a shift and for
    // a reflection; the volume stays and the tensor turns.
    let motions = [
        Transform::from_rotation_about(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 2.0, 2.0) * (1.0 / 3.0), 0.7)
            .then(&Transform::from_translation(Vec3::new(-4.0, 9.0, 3.0))),
        Transform::from_reflection(Vec3::new(2.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.0) * FRAC_1_SQRT_2),
    ];
    for motion in motions {
        let mut world = World::new();
        let (body, _) = solid_box(&mut world, Vec3::new(1.0, 2.0, 3.0), Vec3::new(2.0, 3.0, 5.0));
        let before = world.body(body).measure().expect("converges").mass.expect("a solid");
        world
            .transform_body(body, &motion)
            .expect("a rigid motion has an image");
        let measured = world.body(body).measure().expect("converges").mass.expect("a solid");
        let carried = before.transformed(&motion);
        assert_eq!(carried.volume, before.volume);
        assert!((carried.volume - measured.volume).abs() < 1e-7);
        assert!(carried.centroid.dist(measured.centroid) < 1e-9);
        for (got, want) in carried.inertia.values.iter().zip(measured.inertia.values) {
            assert!(
                (got - want).abs() < 1e-5,
                "{:?} instead of {:?}",
                carried.inertia,
                measured.inertia
            );
        }
    }
}

#[test]
#[should_panic(expected = "only by a rigid motion")]
fn mass_properties_are_not_carried_by_a_scale() {
    let mass = MassProperties {
        volume: 1.0,
        centroid: Vec3::ZERO,
        inertia: pm_numerics::Mat3::IDENTITY,
    };
    let _ = mass.transformed(&Transform::from_scale(2.0));
}

#[test]
#[should_panic(expected = "is a sheet")]
fn a_sheet_has_no_mass_properties() {
    let mut world = World::new();
    let face = square(&mut world, 1.0, Facing::Outward);
    let body = world.face(face).body().id();
    let _ = world.body(body).mass_properties(1e-9);
}

#[test]
fn a_solid_turned_inside_out_has_no_mass_properties_but_a_bug_naming_it() {
    let mut world = World::new();
    let (body, shell) = solid_box(&mut world, Vec3::ZERO, Vec3::new(1.0, 2.0, 3.0));
    world.reverse_shell(shell);
    let payload = pm_errors::Bug::guard(|| world.body(body).mass_properties(1e-9)).expect_err("a bug");
    assert_eq!(payload.kind, pm_errors::BugKind::Inconsistent);
    assert_eq!(payload.objects, vec![world.body(body).name().clone()]);
    assert!(payload.detail.contains("positive volume"), "{}", payload.detail);
}

#[test]
fn a_face_that_bounds_no_region_is_a_bug_naming_it() {
    // A whole cylinder without loops: unbounded along its axis.
    let mut world = World::new();
    let shell = sheet(&mut world, 5);
    let cylinder = Surface::Cylinder(Cylinder::new(frame(0.0), 1.0));
    let face = world.add_face(shell, cylinder, Facing::Outward, name(50), None, vec![]);
    let payload = pm_errors::Bug::guard(|| world.face(face).mesh(quality())).expect_err("a bug");
    assert_eq!(payload.kind, pm_errors::BugKind::Inconsistent);
    assert_eq!(payload.objects, vec![name(50)]);
    assert!(payload.detail.contains("no bounding loop"), "{}", payload.detail);
}

#[test]
fn an_apple_meshes_completely_inside_its_domain() {
    // The apple of the report this test comes from: an arc about the origin of radius 131.09 turned about a chord at
    // 19.17 from its centre. Its poles are points where the surface meets the axis at an angle, like the apex of a
    // cone, where the curvature along u is rounding over rounding and must not set the metric of the mesh.
    let (major, minor) = (19.165241481290337, 131.08879114508335);
    let mut world = World::new();
    let shell = sheet(&mut world, 3);
    let torus = Torus::new(frame(0.0), major, minor);
    assert!(torus.is_spindle());
    let end = torus.spindle_end();
    let apple = world.add_face(shell, Surface::Torus(torus), Facing::Outward, name(12), None, vec![]);
    name_all(&mut world);
    let quality = MeshQuality::new(0.05, 0.2);
    let mesh = Tessellation::new(&world, quality).face(apple).expect("a mesh").clone();
    assert!(mesh.complete, "the refinement converges");
    assert!(
        mesh.uvs.iter().all(|uv| uv.y.abs() <= end),
        "on the apple, not across the axis into the lemon"
    );
    let volume: f64 = mesh
        .triangles
        .chunks(3)
        .map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
            a.dot(b.cross(c)) / 6.0
        })
        .sum();
    // The volume of the apple: π·∫ρ² dz over the arc v ∈ [−v_a, v_a], with ρ = R + r·cos v and z = r·sin v, in
    // closed form.
    let (sin, cos) = (pm_numerics::sin, pm_numerics::cos);
    let exact = PI
        * minor
        * (2.0 * major * major * sin(end)
            + 2.0 * major * minor * (end + sin(end) * cos(end))
            + minor * minor * 2.0 * (sin(end) - sin(end) * sin(end) * sin(end) / 3.0));
    // Facets inside a surface curved away from them fall short of its volume by about the chord over the smallest
    // radius of curvature, three times (one per direction of space).
    let short = 3.0 * quality.chord() / minor;
    assert!(
        volume <= exact && volume >= (1.0 - short) * exact,
        "{volume} against {exact}"
    );
}

#[test]
fn the_copies_of_a_band_around_a_torus_lie_one_period_on_at_the_same_place_across() {
    // A band around a torus between two circles about its axis closes around u. Its mesh has no line across the tube
    // where the period begins: the triangles that reach across the end of the period take copies of their corners one
    // period on, each at the v of its point.
    let mut world = World::new();
    let face = band_across_two_pi(&mut world, 3.0, 1.0, 5.5, 0.8);
    let mesh = Tessellation::new(&world, quality()).face(face).expect("a mesh").clone();
    assert!(mesh.complete);
    assert!(mesh.copies.len() > 2, "points inside the band have copies as well");
    for &(point, first) in &mesh.copies {
        let (copy, home) = (mesh.uvs[point as usize], mesh.uvs[first as usize]);
        assert!(
            (copy.x - home.x - TAU).abs() < 1e-12 && copy.y == home.y,
            "{copy:?} of {home:?}"
        );
        assert!(mesh.points[point as usize].dist(mesh.points[first as usize]) < 1e-12);
    }
    // Without the copies the points lie within one period of u.
    let copies: std::collections::BTreeSet<u32> = mesh.copies.iter().map(|&(point, _)| point).collect();
    let homes = || {
        (0..mesh.uvs.len() as u32)
            .filter(|k| !copies.contains(k))
            .map(|k| mesh.uvs[k as usize].x)
    };
    let (low, high) = (
        homes().fold(f64::INFINITY, f64::min),
        homes().fold(f64::NEG_INFINITY, f64::max),
    );
    assert!(high - low < TAU, "from {low} to {high}");
}

#[test]
fn a_sphere_is_not_crowded_at_its_poles() {
    // A sphere has the same curvature everywhere, and a mesh of it the same density, at the poles too.
    let radius = 50.0;
    let mut world = World::new();
    let shell = sheet(&mut world, 3);
    let ball = world.add_face(
        shell,
        Surface::Sphere(Sphere::new(frame(0.0), radius)),
        Facing::Outward,
        name(12),
        None,
        vec![],
    );
    name_all(&mut world);
    let q = MeshQuality::new(0.05, 0.2);
    let mesh = Tessellation::new(&world, q).face(ball).expect("a mesh").clone();
    assert!(mesh.complete);
    let h = pm_numerics::sqrt(8.0 * q.chord() * radius);
    let near = |p: &Vec3| p.z > 0.0 && pm_numerics::sqrt(p.x * p.x + p.y * p.y) < 3.0 * h;
    let count = mesh.points.iter().filter(|p| near(p)).count() as f64;
    // A mesh of one density has the share of the area of the cap within 3 steps of the axis among its points; a chart
    // that shrinks into the pole put rings of points there, ten times as many. Half as many more allows for the fan
    // at the pole and the grading of a refinement.
    let rho = 3.0 * h;
    let cap = TAU * radius * (radius - pm_numerics::sqrt(radius * radius - rho * rho));
    let share = cap / (2.0 * TAU * radius * radius);
    let total = mesh.points.len() as f64;
    assert!(count <= 1.5 * share * total, "{count} of {total} points near the pole");
}

/// The round of radius 2 of the edge x in [0, 10] of a box (front y = 0, top z = 10): a blend surface with the data
/// of its fit over [0, 10], the range of its edge.
pub(crate) fn box_round() -> Surface {
    let top = Surface::Plane(Plane::new(frame(10.0)));
    let front = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).expect("a frame")));
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let seeds = [&front, &top].map(|s| s.uv_of(corner, Vec2::ZERO).expect("a plane"));
    Surface::Blend(Arc::new(
        BlendSurface::new(
            BlendSupport::Surface(front, NormalSide::Negative),
            BlendSupport::Surface(top, NormalSide::Negative),
            Arc::new(BlendSection::circular(Law::Constant(2.0))),
            Curve::Line(Line::new(corner, Vec3::X)),
            0.0,
            10.0,
            BlendStart::Edge(seeds),
        )
        .expect("a cross section everywhere"),
    ))
}

/// The result of `f` and how many fits of blend surfaces it built, from the counter of the trace.
pub(crate) fn fits_of<T>(f: impl FnOnce() -> T) -> (T, u64) {
    let (result, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, f);
    (result, record.expect("recorded").counters.get(Counter::Fits))
}

#[test]
fn a_face_inside_its_loop_meshes_without_the_ends_of_its_surface() {
    // The face [2, 8] × [−0.5, 0.5] on the round of a box edge over [0, 10] lies inside its loop and closes around no
    // period: its mesh needs no end of the surface.
    let round = box_round();
    let line = |axis: ParameterAxis| {
        let round = round.clone();
        move |at: f64| round.parameter_line(axis, at).expect("a parameter line")
    };
    let (u0, u1, v0, v1) = (2.0, 8.0, -0.5, 0.5);
    let mut world = World::new();
    let shell = sheet(&mut world, 4);
    let corner = |w: &mut World, u: f64, v: f64| w.add_vertex(round.eval(u, v), None, None);
    let (a, b, c, d) = (
        corner(&mut world, u0, v0),
        corner(&mut world, u1, v0),
        corner(&mut world, u1, v1),
        corner(&mut world, u0, v1),
    );
    let (at_v, at_u) = (line(ParameterAxis::U), line(ParameterAxis::V));
    let bottom = world.add_edge(at_v(v0), u0, u1, Some(a), Some(b), None, None);
    let right = world.add_edge(at_u(u1), v0, v1, Some(b), Some(c), None, None);
    let top = world.add_edge(at_v(v1), u0, u1, Some(d), Some(c), None, None);
    let left = world.add_edge(at_u(u0), v0, v1, Some(a), Some(d), None, None);
    let along_u = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)));
    let along_v = |u: f64| PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0)));
    let lane = |edge, direction, pcurve| LaneSpec {
        edge,
        direction,
        pcurve,
    };
    let lanes = vec![
        lane(bottom, Direction::Along, along_u(v0)),
        lane(right, Direction::Along, along_v(u1)),
        lane(top, Direction::Against, along_u(v1)),
        lane(left, Direction::Against, along_v(u0)),
    ];
    let face = world.add_face(shell, round, Facing::Outward, name(13), None, vec![LoopSpec { lanes }]);
    name_all(&mut world);
    // The layout of the face, which the tessellation asks for its outer loop, may build the chunk next to the face; it
    // is cached on the surface. Asking the whole domain built all 40 chunks up to the extent of the model.
    let (outer, _) = fits_of(|| world.face(face).outer_loop());
    assert_eq!(outer, Some(0));
    let (tessellation, fits) = fits_of(|| Tessellation::new(&world, quality()));
    let mesh = tessellation.face(face).expect("a mesh");
    assert!(mesh.complete);
    check_orientation(mesh);
    assert_eq!(fits, 0, "no chunk beyond the edge");
}

/// Meshes the band of `band_along_an_arc` on a torus with R = 194.06 and r = 57.48 (the inside of a hollow torus) by
/// `angle` about its axis, whose rims begin at v = `from`, at `chord`, and checks that the mesh is complete, runs
/// counterclockwise everywhere, and has about as many points as the chord asks for: at most twice the
/// number of a mesh of equilateral triangles whose sides are the step the curvature of the tube allows (the larger of
/// the two, 1 / r), h = min(√(8·chord·r), angle·r), over the area of the band by Pappus, 2π·r·R·angle, half a point per
/// triangle.
fn check_band_on_a_hollow_torus(angle: f64, from: f64, chord: f64) {
    let (major, minor) = (194.06068638366833, 57.475402700565674);
    let mut world = World::new();
    let face = band_along_an_arc(&mut world, major, minor, angle, from);
    let quality = MeshQuality::new(chord, 0.2);
    let mesh = Tessellation::new(&world, quality).face(face).expect("a mesh").clone();
    assert!(mesh.complete, "the refinement converges");
    check_orientation(&mesh);
    let step = pm_numerics::sqrt(8.0 * chord * minor).min(quality.angle() * minor);
    let triangle = pm_numerics::sqrt(3.0) / 4.0 * step * step;
    let expected = TAU * minor * major * angle / triangle / 2.0;
    let points = mesh.points.len() as f64;
    assert!(points <= 2.0 * expected, "{points} points against about {expected}");
}

#[test]
fn a_band_over_a_wide_arc_of_a_torus_meshes_completely() {
    // A side over 1.5 rad about the axis on the outside of the tube is 316 mm long, and the middle of its chord lies
    // 7 mm from the far side of the tube: measured against that far side it seems finer than the sides beside it.
    // No side of the mesh spans that much: a side that spans more than a quarter of a period misses the quality.
    check_band_on_a_hollow_torus(1.5, 0.8706, 0.2);
}

#[test]
fn a_band_on_a_torus_meshes_with_the_points_its_chord_asks_for_wherever_its_rims_begin() {
    // The rims begin on the outside of the tube, where the mesh is densest: no points crowd the line they begin on.
    check_band_on_a_hollow_torus(2.4, 0.4, 0.05);
}

#[test]
fn a_side_normal_is_the_normal_of_the_face_at_the_middle_of_the_side_in_its_parameters() {
    // On the mantle of a solid cylinder of radius 2 about z the normal out of the material points away from the axis:
    // at the middle of a side it is the point there without its height, over the radius. Two triangles, the second
    // the first turned round, so every side is read in both directions.
    use pm_oriented_geometry::OrientedFaceRef;
    let radius = 2.0;
    let mut world = World::new();
    let body = solid_cylinder(&mut world, radius, 3.0);
    let face = world
        .body(body)
        .faces()
        .find(|f| !matches!(f.surface(), Surface::Plane(_)))
        .expect("a solid cylinder has a mantle");
    let uvs = [Vec2::new(0.2, 0.5), Vec2::new(1.4, 0.5), Vec2::new(0.8, 2.5)];
    let normals = face.side_normals(&uvs, &[0, 1, 2, 2, 1, 0]);
    assert_eq!(normals.len(), 6);
    for (k, (a, b)) in [(0, 1), (1, 2), (2, 0), (2, 1), (1, 0), (0, 2)].into_iter().enumerate() {
        let middle = OrientedFaceRef::point(face, (uvs[a] + uvs[b]) * 0.5);
        let away = Vec3::new(middle.x, middle.y, 0.0) * (1.0 / radius);
        assert!(
            same_vector(normals[k], away),
            "side {k}: {:?} against {away:?}",
            normals[k]
        );
    }
    assert!(face.side_normals(&uvs, &[]).is_empty());
}

#[test]
fn the_normal_at_the_middle_of_a_side_is_that_of_the_face_there_from_both_triangles() {
    // The special case (one normal per inner side, shared) against the general one (the normal at the middle of every
    // side of every triangle), exactly: the middle is the same from both triangles. On a torus band and on a notched
    // cylinder mantle, both with inner sides.
    let mut world = World::new();
    let band = band_across_two_pi(&mut world, 3.0, 1.0, 5.5, 0.8);
    let mut other = World::new();
    let notched = notched_mantle(&mut other);
    name_all(&mut other);
    for (world, face) in [(&world, band), (&other, notched)] {
        let mesh = Tessellation::new(world, quality()).face(face).expect("a mesh").clone();
        assert!(mesh.triangles.len() > 3 * 4);
        let general = world.face(face).side_normals(&mesh.uvs, &mesh.triangles);
        assert_eq!(general.len(), mesh.side_normals.len());
        for (k, (shared, direct)) in mesh.side_normals.iter().zip(&general).enumerate() {
            assert_eq!(shared, direct, "triangle {}, side {}", k / 3, k % 3);
        }
    }
}

#[test]
fn the_extent_of_a_body_is_the_box_of_its_points() {
    // A box and a cylinder by the points of their edges (a circle at its quarters), a ball without edges by its face:
    // each the box of the body, within the bounding box of its faces.
    let mut world = World::new();
    let (block, _) = solid_box(&mut world, Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 5.0, 6.0));
    let cylinder = solid_cylinder(&mut world, 2.0, 3.0);
    let ball = solid_ball(&mut world, Vec3::new(0.5, 1.0, -1.0), 1.5);
    let exact = [
        (
            block,
            pm_numerics::Box3::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(5.0, 7.0, 9.0)),
        ),
        (
            cylinder,
            pm_numerics::Box3::new(Vec3::new(-2.0, -2.0, 0.0), Vec3::new(2.0, 2.0, 3.0)),
        ),
        (
            ball,
            pm_numerics::Box3::new(Vec3::new(-1.0, -0.5, -2.5), Vec3::new(2.0, 2.5, 0.5)),
        ),
    ];
    for (body, expected) in exact {
        let e = crate::mass::extent(world.body(body));
        assert!(
            e.min.dist(expected.min) < 1e-12 && e.max.dist(expected.max) < 1e-12,
            "{e:?}"
        );
        let conservative = world.body(body).bounding_box(&Transform::IDENTITY);
        let held = conservative.expanded(1e-12);
        assert!(
            held.contains(e.min) && held.contains(e.max),
            "{e:?} beyond {conservative:?}"
        );
    }
}

/// The lengths of range and the periods the full check finds beyond the period ([`DeepCheckError::EdgeBeyondPeriod`])
/// in the square with one hole bounded by an edge of `curve` over `range` closed at one vertex, its lane on `pcurve`.
/// A ring over more than its period is a seamed ring, which the topology finds before the geometry is asked; and an
/// edge closed at one vertex closes only over a whole number of periods: the edges beyond the period here run twice
/// around.
fn beyond_period(curve: Curve, pcurve: PCurve, range: (f64, f64)) -> Vec<(f64, f64)> {
    let mut world = World::new();
    square_with_rings(&mut world, vec![(curve, pcurve, range, true)]);
    world
        .deep_check(None)
        .into_iter()
        .filter_map(|found| match found {
            DeepCheckError::EdgeBeyondPeriod { span, period, .. } => Some((span, period)),
            _ => None,
        })
        .collect()
}

/// The axes of the plane z = 0 about (2, 2), in space and in its parameter plane (x, y).
fn about_the_middle() -> (Frame, pm_geometry::Frame2) {
    (
        Frame::new(Vec3::new(2.0, 2.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
        pm_geometry::Frame2::new(Vec2::new(2.0, 2.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)),
    )
}

#[test]
fn an_edge_of_a_circle_closed_over_two_turns_is_beyond_its_period() {
    let (axes, axes2) = about_the_middle();
    let ring = |range| {
        let pcurve = PCurve::Circle2(pm_geometry::Circle2::new(axes2, 1.0));
        beyond_period(Curve::Circle(Circle::new(axes, 1.0)), pcurve, range)
    };
    assert_eq!(ring((0.0, TAU)), Vec::new());
    assert_eq!(ring((-1.0, TAU - 1.0)), Vec::new());
    assert_eq!(ring((0.0, 2.0 * TAU)), vec![(2.0 * TAU, TAU)]);
}

#[test]
fn an_edge_of_an_ellipse_closed_over_two_turns_is_beyond_its_period() {
    let (axes, axes2) = about_the_middle();
    let ring = |range| {
        let pcurve = PCurve::Ellipse2(pm_geometry::Ellipse2::new(axes2, 1.5, 1.0));
        beyond_period(Curve::Ellipse(Ellipse::new(axes, 1.5, 1.0)), pcurve, range)
    };
    assert_eq!(ring((0.0, TAU)), Vec::new());
    assert_eq!(ring((1.0, 1.0 + 2.0 * TAU)), vec![(2.0 * TAU, TAU)]);
}

#[test]
fn an_edge_of_a_periodic_nurbs_closed_over_twice_its_knots_is_beyond_its_period() {
    // A periodic cubic over the knots 0 to 4 around (2, 2): its period is 4.
    let knots = Arc::new(KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0], true).expect("valid knots"));
    let around = [(3.0, 2.0), (2.0, 3.0), (1.0, 2.0), (2.0, 1.0)];
    let curve = pm_geometry::NurbsCurve::new(
        Arc::clone(&knots),
        around.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect(),
        Vec::new(),
    )
    .expect("regular");
    let pcurve = pm_geometry::NurbsCurve2::new(
        knots,
        around.iter().map(|&(x, y)| Vec2::new(x, y)).collect(),
        Vec::new(),
    )
    .expect("regular");
    let ring = |range| {
        beyond_period(
            Curve::Nurbs(Arc::new(curve.clone())),
            PCurve::Nurbs2(Arc::new(pcurve.clone())),
            range,
        )
    };
    assert_eq!(ring((0.0, 4.0)), Vec::new());
    assert_eq!(ring((0.0, 8.0)), vec![(8.0, 4.0)]);
}

#[test]
fn an_edge_of_a_curve_on_a_surface_closed_over_two_turns_is_beyond_its_period() {
    // The circle of the plane as the curve of a surface: the period of its curve in the parameter plane.
    let (_, axes2) = about_the_middle();
    let pcurve = PCurve::Circle2(pm_geometry::Circle2::new(axes2, 1.0));
    let plane = Surface::Plane(Plane::new(frame(0.0)));
    let on = Curve::Surface(Arc::new(SurfaceCurve::new(plane, pcurve.clone())));
    assert_eq!(beyond_period(on.clone(), pcurve.clone(), (0.0, TAU)), Vec::new());
    assert_eq!(beyond_period(on, pcurve, (0.0, 2.0 * TAU)), vec![(2.0 * TAU, TAU)]);
}

/// The smallest angle of the triangle `p` in space.
fn smallest_angle(p: [Vec3; 3]) -> f64 {
    (0..3)
        .map(|i| (p[(i + 1) % 3] - p[i]).angle(p[(i + 2) % 3] - p[i]))
        .fold(f64::INFINITY, f64::min)
}

/// The triangles of a mesh in space, each begun at its smallest corner, in order, with their coordinates in
/// nanometres: what two meshes of one face have in common whatever the numbers and the (u, v) of their points.
fn triangles_in_space(mesh: &FaceMesh) -> Vec<[[i64; 3]; 3]> {
    let mut all: Vec<[[i64; 3]; 3]> = mesh
        .triangles
        .chunks(3)
        .map(|t| {
            let p = [0, 1, 2].map(|k| {
                let q = mesh.points[t[k] as usize];
                [q.x, q.y, q.z].map(|x| (x * 1e9).round() as i64)
            });
            let first = (0..3).min_by_key(|&k| p[k]).expect("three corners");
            [p[first], p[(first + 1) % 3], p[(first + 2) % 3]]
        })
        // The triangles along a pole have no area and depend on the (u, v) there alone.
        .filter(|p| p[0] != p[1] && p[1] != p[2] && p[2] != p[0])
        .collect();
    all.sort_unstable();
    all
}

/// The mantle of [`mantle`] on a cylinder whose parameter plane begins at the angle `turn`: the same face in space,
/// its edges where they are.
fn mantle_turned(world: &mut World, offset: f64, turn: f64) -> FaceId {
    let shell = sheet(world, 2);
    let ring = |world: &mut World, z: f64, angle: f64| {
        world.add_edge(
            Curve::Circle(Circle::new(turned_frame(z, angle), 2.0)),
            0.0,
            TAU,
            None,
            None,
            None,
            None,
        )
    };
    let (low, high) = (ring(world, 0.0, 0.0), ring(world, 3.0, offset));
    let rim = |u: f64, v: f64| PCurve::Line2(Line2::new(Vec2::new(u, v), Vec2::new(1.0, 0.0)));
    let cylinder = Surface::Cylinder(Cylinder::new(turned_frame(0.0, turn), 2.0));
    let face = world.add_face(
        shell,
        cylinder,
        Facing::Outward,
        name(11),
        None,
        vec![
            one(low, Direction::Along, rim(-turn, 0.0)),
            one(high, Direction::Against, rim(offset - turn, 3.0)),
        ],
    );
    name_all(world);
    face
}

#[test]
fn a_mantle_has_the_same_triangles_wherever_the_period_of_its_cylinder_begins() {
    // The top circle starts off the bottom one, so that no four points of the rims lie on one circle of the chart.
    let offset = 0.37;
    let meshes: Vec<FaceMesh> = [0.0, 1.0, 2.5, 4.0, 6.0]
        .iter()
        .map(|&turn| {
            let mut world = World::new();
            let face = mantle_turned(&mut world, offset, turn);
            let t = Tessellation::new(&world, quality());
            // Its edges have the samples of their curves: none for a seam.
            for lane in world.face(face).lanes() {
                let edge = lane.edge();
                let by_curve = crate::tessellate::edge_samples(
                    edge,
                    quality().chord(),
                    quality().angle(),
                    crate::tessellate::SpanSamples::Every,
                );
                assert_eq!(
                    t.samples(edge.id()).expect("samples"),
                    &by_curve[..],
                    "turned by {turn}"
                );
            }
            t.face(face).expect("a mesh").as_ref().clone()
        })
        .collect();
    let first = triangles_in_space(&meshes[0]);
    assert!(first.len() > 60);
    for (k, mesh) in meshes.iter().enumerate().skip(1) {
        check_orientation(mesh);
        assert_eq!(triangles_in_space(mesh), first, "the mesh {k} is another one");
    }
    // The seam is in the (u, v) alone: the copies are points of the mesh at the same place, one period apart.
    for mesh in &meshes {
        assert!(
            !mesh.copies.is_empty(),
            "a strip around a period has copies where its period ends"
        );
        for &(copy, of) in &mesh.copies {
            assert!(mesh.points[copy as usize].dist(mesh.points[of as usize]) < 1e-12);
            let apart = mesh.uvs[copy as usize] - mesh.uvs[of as usize];
            assert!((apart.x.abs() - TAU).abs() < 1e-9 && apart.y.abs() < 1e-12, "{apart:?}");
        }
    }
}

#[test]
fn the_points_on_the_apex_of_a_cone_come_as_close_as_its_normal_turns() {
    // The tip of a cone above a circle of radius 1: no loop closes the face at its apex, where the mesh has a ring of
    // sides along the pole.
    let mut world = World::new();
    let shell = sheet(&mut world, 4);
    let half_angle = 0.5;
    let cone = Cone::new(frame(0.0), 1.0, half_angle);
    let apex = cone.apex();
    let ring = world.add_edge(
        Curve::Circle(Circle::new(frame(0.0), 1.0)),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    // The tip lies below v = 0, to the left of the circle run backwards.
    let lanes = vec![LaneSpec {
        edge: ring,
        direction: Direction::Against,
        pcurve: PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0))),
    }];
    let face = world.add_face(
        shell,
        Surface::Cone(cone),
        Facing::Outward,
        name(13),
        None,
        vec![LoopSpec { lanes }],
    );
    name_all(&mut world);
    let t = Tessellation::new(&world, quality());
    let mesh = t.face(face).expect("a mesh");
    check_orientation(mesh);
    assert!(mesh.complete);
    // The points on the apex, each the apex seen from its angle about the axis, in the order of those angles.
    let mut on_apex: Vec<(f64, Vec3)> = (0..mesh.points.len())
        .filter(|&i| mesh.points[i].dist(apex) < 1e-9)
        .map(|i| (mesh.uvs[i].x, mesh.normals[i]))
        .collect();
    on_apex.sort_by(|a, b| a.0.total_cmp(&b.0));
    // Once around the apex the normal turns by 2π times the cosine of the half angle: the points lie at most the
    // angle of the quality of it apart, each with the normal of the cone at its own angle.
    let turn = TAU * pm_numerics::cos(half_angle);
    assert!(
        on_apex.len() as f64 >= turn / quality().angle(),
        "{} points on the apex",
        on_apex.len()
    );
    for pair in on_apex.windows(2) {
        let between = pair[0].1.angle(pair[1].1);
        assert!(
            between <= quality().angle() * (1.0 + 1e-9),
            "{between} between two points"
        );
    }
    for &(u, normal) in &on_apex {
        let expected = cone.normal(u, cone.apex_v() + 0.5);
        assert!(
            normal.angle(expected) < 1e-9 || normal.angle(-expected) < 1e-9,
            "at {u}"
        );
    }
    // On the pole of a sphere the normal is one, and the points on it stay as few as the rim of the mesh needs.
    let mut world = World::new();
    let cap = cap_turned(&mut world, 0.0);
    let t = Tessellation::new(&world, quality());
    let mesh = t.face(cap).expect("a mesh");
    let on_pole = mesh.points.iter().filter(|q| q.dist(Vec3::Z) < 1e-9).count();
    assert!(on_pole <= 8, "{on_pole} points on the pole of a sphere");
}

/// The cap of the unit sphere above the latitude π/4, on a sphere whose parameter plane begins at the angle `turn`.
fn cap_turned(world: &mut World, turn: f64) -> FaceId {
    let shell = sheet(world, 4);
    let sphere = Surface::Sphere(Sphere::new(turned_frame(0.0, turn), 1.0));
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
        pcurve: PCurve::Line2(Line2::new(Vec2::new(-turn, FRAC_PI_4), Vec2::new(1.0, 0.0))),
    }];
    let face = world.add_face(shell, sphere, Facing::Outward, name(13), None, vec![LoopSpec { lanes }]);
    name_all(world);
    face
}

#[test]
fn a_cap_of_a_sphere_has_the_same_points_wherever_the_period_of_its_sphere_begins() {
    let points_in_space = |mesh: &FaceMesh| {
        let mut all: Vec<[i64; 3]> = mesh
            .points
            .iter()
            .map(|q| [q.x, q.y, q.z].map(|x| (x * 1e9).round() as i64))
            .collect();
        all.sort_unstable();
        all.dedup();
        all
    };
    let meshes: Vec<FaceMesh> = [0.0, 0.7, 3.0, 5.5]
        .iter()
        .map(|&turn| {
            let mut world = World::new();
            let face = cap_turned(&mut world, turn);
            Tessellation::new(&world, quality())
                .face(face)
                .expect("a mesh")
                .as_ref()
                .clone()
        })
        .collect();
    let first = points_in_space(&meshes[0]);
    for (k, mesh) in meshes.iter().enumerate() {
        check_orientation(mesh);
        assert!(mesh.complete);
        assert_eq!(points_in_space(mesh), first, "the mesh {k} has other points");
        assert_eq!(triangles_in_space(mesh).len(), triangles_in_space(&meshes[0]).len());
        // Rings of triangles between those with sides of one length and those with a right angle over their base,
        // whose smallest angle is 41°: but for those at the rim and at the pole, no angle below 35°.
        let stretched = mesh
            .triangles
            .chunks(3)
            .map(|t| [0, 1, 2].map(|i| mesh.points[t[i] as usize]))
            .filter(|p| p[0].dist(p[1]) > 1e-9 && p[1].dist(p[2]) > 1e-9 && p[2].dist(p[0]) > 1e-9)
            .filter(|&p| smallest_angle(p) < 35.0_f64.to_radians())
            .count();
        assert!(
            stretched * 4 < mesh.triangles.len() / 3,
            "{stretched} of {} triangles are far from equilateral",
            mesh.triangles.len() / 3
        );
    }
}

#[test]
fn the_faces_of_a_box_are_groups_of_their_own() {
    let mut world = World::new();
    solid_box(&mut world, Vec3::ZERO, Vec3::new(2.0, 3.0, 4.0));
    name_all(&mut world);
    let t = Tessellation::new(&world, quality());
    assert_meshes_meet(&world, &t);
    for (f, _) in world.faces().iter() {
        assert_eq!(
            t.group(f),
            Some(&[f][..]),
            "no face of a box asks for a sample of an edge"
        );
    }
    assert_eq!(t.group(FaceId::from_index(999)), None);
}
