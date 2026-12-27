//! Tests of the world: building, removing, rearranging, copying, compacting and checking, on a cube, a cylinder and
//! a torus built by hand.

use std::f64::consts::{FRAC_PI_4, PI, TAU};
use std::sync::Arc;

use pm_errors::{Bug, BugKind};
use pm_geometry::{
    Circle, Circle2, Cone, Curve, CurveEval, Cylinder, ExtrusionSurface, Frame, Frame2, KnotVector, Line, Line2,
    NurbsCurve, NurbsCurve2, NurbsSurface, PCurve, PCurveEval, Plane, Sphere, Surface, SurfaceCurve, SurfaceEval,
    Torus,
};
use pm_naming::{Name, Token};
use pm_numerics::{
    Box3, LINEAR_RESOLUTION, MAX_IMPORT_TOL, MAX_LOCAL_TOL, Vec2, Vec3, largest_tolerance, parameter_resolution_at,
    same_parameter,
};
use pm_trace::TopologyKind;

use crate::*;

fn name(n: u32) -> Name {
    Name::numbered(None, Token::Extrude, n)
}

fn plane() -> Surface {
    Surface::Plane(Plane::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
    ))
}

fn pcurve() -> PCurve {
    PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)))
}

fn corner(i: usize) -> Vec3 {
    Vec3::new((i & 1) as f64, ((i >> 1) & 1) as f64, ((i >> 2) & 1) as f64)
}

/// The corners of the six faces of the unit cube, counterclockwise seen from outside.
const CUBE_FACES: [[usize; 4]; 6] = [
    [0, 2, 3, 1],
    [4, 5, 7, 6],
    [0, 1, 5, 4],
    [2, 6, 7, 3],
    [0, 4, 6, 2],
    [1, 3, 7, 5],
];

/// A cube in `world`: a solid with one shell, 6 faces, 12 edges and 8 vertices; edges and vertices unnamed.
fn cube(world: &mut World, n: u32) -> BodyId {
    cube_at(world, n, Vec3::ZERO)
}

/// The cube of [`cube`] moved by `offset`.
fn cube_at(world: &mut World, n: u32, offset: Vec3) -> BodyId {
    let corner = |i: usize| corner(i) + offset;
    let body = world.add_body(BodyKind::Solid, name(n));
    let shell = world.add_shell(body);
    let vertices: Vec<VertexId> = (0..8).map(|i| world.add_vertex(corner(i), None, None)).collect();
    let mut edges = Vec::new();
    for a in 0..8 {
        for bit in [1, 2, 4] {
            if a & bit == 0 {
                let b = a | bit;
                let d = corner(b) - corner(a);
                let curve = Curve::Line(Line::new(corner(a), d));
                edges.push((
                    a,
                    b,
                    world.add_edge(curve, 0.0, 1.0, Some(vertices[a]), Some(vertices[b]), None, None),
                ));
            }
        }
    }
    for (k, f) in CUBE_FACES.iter().enumerate() {
        let lanes = (0..4)
            .map(|i| {
                let (a, b) = (f[i], f[(i + 1) % 4]);
                let &(s, _, edge) = edges
                    .iter()
                    .find(|&&(s, e, _)| (s, e) == (a, b) || (s, e) == (b, a))
                    .expect("adjacent corners have an edge");
                let direction = if s == a { Direction::Along } else { Direction::Against };
                LaneSpec {
                    edge,
                    direction,
                    pcurve: pcurve(),
                }
            })
            .collect();
        world.add_face(
            shell,
            plane(),
            Facing::Outward,
            name(100 + k as u32),
            None,
            vec![LoopSpec { lanes }],
        );
    }
    body
}

/// A cylinder of radius 1 and height 1: a mantle with two rings, two caps, no vertices.
fn cylinder(world: &mut World) -> BodyId {
    let body = world.add_body(BodyKind::Solid, name(1));
    let shell = world.add_shell(body);
    let frame = |z: f64| Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    let bottom = world.add_edge(
        Curve::Circle(Circle::new(frame(0.0), 1.0)),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let top = world.add_edge(
        Curve::Circle(Circle::new(frame(1.0), 1.0)),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let rim = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)));
    let lane = |edge, direction, pcurve| LoopSpec {
        lanes: vec![LaneSpec {
            edge,
            direction,
            pcurve,
        }],
    };
    world.add_face(
        shell,
        Surface::Cylinder(Cylinder::new(frame(0.0), 1.0)),
        Facing::Outward,
        name(2),
        None,
        vec![
            lane(bottom, Direction::Along, rim(0.0)),
            lane(top, Direction::Against, rim(1.0)),
        ],
    );
    world.add_face(
        shell,
        plane(),
        Facing::Inward,
        name(3),
        None,
        vec![lane(bottom, Direction::Against, pcurve())],
    );
    world.add_face(
        shell,
        plane(),
        Facing::Outward,
        name(4),
        None,
        vec![lane(top, Direction::Along, pcurve())],
    );
    body
}

fn name_all(world: &mut World) {
    let edges: Vec<EdgeId> = world.edges().iter().map(|(e, _)| e).collect();
    for e in edges {
        world.edge_mut(e).set_name(name(1000 + e.index_value()));
    }
    let vertices: Vec<VertexId> = world.vertices().iter().map(|(v, _)| v).collect();
    for v in vertices {
        world.vertex_mut(v).set_name(name(2000 + v.index_value()));
    }
}

trait IndexValue {
    fn index_value(self) -> u32;
}

impl<I: pm_arena::Id> IndexValue for I {
    fn index_value(self) -> u32 {
        self.index()
    }
}

#[test]
fn a_world_is_the_same_version_as_its_unchanged_clone_only() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let clone = world.clone();
    assert!(world.same_version(&clone) && clone.same_version(&world));
    // A change of any one arena makes another version, even of the same family.
    let mut changed = world.clone();
    let vertex = changed.body(body).vertices().next().expect("a cube has vertices").id();
    changed.vertex_mut(vertex).set_tol(2.0 * LINEAR_RESOLUTION);
    assert!(!changed.same_version(&world));
    assert!(changed.faces().same_version(world.faces()), "only the vertices changed");
    // A world of another family is never the same version, though built alike.
    let mut other = World::new();
    cube(&mut other, 1);
    assert!(!other.same_version(&world));
}

#[test]
fn a_solid_that_loses_a_face_is_a_valid_sheet_once_its_kind_says_so() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let face = world.body(body).faces().next().expect("a cube has faces").id();
    world.remove_face(face);
    // An open shell is no solid: the check of the topology says so until the kind is that of a sheet.
    assert!(!world.check_topology(CheckScope::Operation).is_empty());
    world.body_mut(body).set_kind(BodyKind::Sheet);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let sheet = world.body(body);
    assert_eq!(
        (sheet.kind(), sheet.faces().count(), sheet.edges().count()),
        (BodyKind::Sheet, 5, 12)
    );
    assert_eq!(sheet.outer_shell().expect("a shell").closedness(), Closedness::Open);
}

#[test]
fn face_changes_include_boundary_changes_and_exclude_other_bodies() {
    let mut world = World::new();
    let first = cube(&mut world, 1);
    let other = cube_at(&mut world, 2, Vec3::new(3.0, 0.0, 0.0));
    let original = world.clone();
    assert!(world.changed_faces(&original).is_empty());
    let edge = world.body(first).edges().next().expect("cube edges").id();
    let incident = world.edge(edge).faces().map(|face| face.id()).collect();
    world.edge_mut(edge).set_name(name(3));
    assert_eq!(world.changed_faces(&original), incident);
    let before = world.clone();
    let vertex = world.body(first).vertices().next().expect("cube vertices").id();
    let incident = world.vertex(vertex).faces().map(|face| face.id()).collect();
    world.vertex_mut(vertex).set_tol(2.0 * LINEAR_RESOLUTION);
    assert_eq!(world.changed_faces(&before), incident);
    assert!(
        world
            .body(other)
            .faces()
            .all(|face| !world.changed_faces(&original).contains(&face.id()))
    );
    let before = world.clone();
    let added = cube_at(&mut world, 4, Vec3::new(6.0, 0.0, 0.0));
    assert_eq!(
        world.changed_faces(&before),
        world.body(added).faces().map(|face| face.id()).collect()
    );
    let before = world.clone();
    world.remove_body(added);
    assert!(
        world.changed_faces(&before).is_empty(),
        "removed faces have no surviving representation"
    );
}

#[test]
fn only_new_and_resurfaced_faces_are_on_new_surfaces() {
    let mut world = World::new();
    let first = cube(&mut world, 1);
    let original = world.clone();
    let face = world.body(first).faces().next().expect("cube faces").id();

    // A trimmed face: its boundary changes through an edge, its surface stays.
    let edge = world.face(face).lanes().next().expect("face lanes").edge().id();
    world.edge_mut(edge).set_name(name(3));
    assert!(!world.changed_faces(&original).is_empty());
    assert!(world.faces_on_new_surfaces(&original).is_empty());

    // Another surface and another facing are new geometry on the same face.
    let moved = Plane::new(Frame::new(Vec3::new(0.0, 0.0, 9.0), Vec3::Z, Vec3::X).expect("not parallel"));
    world.face_mut(face).set_surface(Surface::Plane(moved));
    assert_eq!(world.faces_on_new_surfaces(&original), [face].into_iter().collect());

    // A new body's faces are new, even where they coincide with those of another body.
    let before = world.clone();
    let added = cube(&mut world, 4);
    assert_eq!(
        world.faces_on_new_surfaces(&before),
        world.body(added).faces().map(|f| f.id()).collect()
    );
    let before = world.clone();
    world.remove_body(added);
    assert!(world.faces_on_new_surfaces(&before).is_empty());
}

#[test]
fn a_face_split_off_an_existing_face_is_not_on_a_new_surface() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let top = face_at_height(&world, body, 1.0);
    let (edge, _, _) = diagonal(&mut world, body);
    let at_start = lane_from(&world, top, corner(4));
    let at_end = lane_from(&world, top, corner(7));
    let path = vec![LaneSpec {
        edge,
        direction: Direction::Along,
        pcurve: pcurve(),
    }];
    let before = world.clone();
    let new = world.split_face(top, at_start, at_end, path, &[]);
    assert!(world.changed_faces(&before).contains(&new));
    assert!(world.faces_on_new_surfaces(&before).is_empty());
}

#[test]
fn a_body_changes_with_any_object_of_it() {
    let mut world = World::new();
    let (first, second) = (cube(&mut world, 1), cube_at(&mut world, 2, Vec3::new(5.0, 0.0, 0.0)));
    let original = world.clone();
    assert!(world.changed_bodies(&original).is_empty());
    let only = |body: BodyId| [body].into_iter().collect::<std::collections::BTreeSet<BodyId>>();

    // A vertex, a lane, an edge and a face each lead to the body they lie in, and to no other.
    let face = world.body(first).faces().next().expect("cube faces").id();
    let lane = world.face(face).lanes().next().expect("face lanes");
    let (lane, edge) = (lane.id(), lane.edge().id());
    let vertex = world.edge(edge).start().expect("an edge of a cube has vertices").id();
    world.vertex_mut(vertex).raise_tol(1e-3);
    assert_eq!(world.changed_bodies(&original), only(first));
    let mut by_lane = original.clone();
    let elsewhere = PCurve::Line2(Line2::new(Vec2::new(0.25, 0.5), Vec2::new(0.0, 1.0)));
    by_lane.lane_mut(lane).set_pcurve(elsewhere);
    assert_eq!(by_lane.changed_bodies(&original), only(first));
    let mut by_edge = original.clone();
    by_edge.edge_mut(edge).set_tol(1e-3);
    assert_eq!(by_edge.changed_bodies(&original), only(first));
    let mut by_face = original.clone();
    let moved = Plane::new(Frame::new(Vec3::new(0.0, 0.0, 9.0), Vec3::Z, Vec3::X).expect("not parallel"));
    by_face.face_mut(face).set_surface(Surface::Plane(moved));
    assert_eq!(by_face.changed_bodies(&original), only(first));

    // The body itself: its name.
    let mut renamed = original.clone();
    renamed.body_mut(second).set_name(name(99));
    assert_eq!(renamed.changed_bodies(&original), only(second));

    // A new body is changed, a removed one is absent.
    let mut grown = original.clone();
    let added = cube_at(&mut grown, 4, Vec3::new(10.0, 0.0, 0.0));
    assert_eq!(grown.changed_bodies(&original), only(added));
    let mut shrunk = original.clone();
    shrunk.remove_body(second);
    assert!(shrunk.changed_bodies(&original).is_empty());
}

#[test]
#[should_panic(expected = "same family")]
fn comparing_new_surfaces_across_families_is_a_bug() {
    World::new().faces_on_new_surfaces(&World::new());
}

#[test]
#[should_panic(expected = "same family")]
fn comparing_face_changes_across_families_is_a_bug() {
    World::new().changed_faces(&World::new());
}

#[test]
fn the_faces_of_many_bodies_in_one_pass_are_those_of_each_body() {
    // The special case (one pass for all bodies) against the general one (a pass per body).
    let mut world = World::new();
    let a = cube(&mut world, 1);
    let b = cube_at(&mut world, 2, Vec3::new(3.0, 0.0, 0.0));
    let c = cube_at(&mut world, 3, Vec3::new(6.0, 0.0, 0.0));
    let faces = world.faces_of_bodies(&[c, a]);
    let of = |body: BodyId| world.body(body).faces().map(|f| f.id()).collect::<Vec<FaceId>>();
    assert_eq!(faces, [of(c), of(a)]);
    assert_eq!(faces[0].len(), 6);
    assert!(!faces.concat().iter().any(|f| of(b).contains(f)));
    assert!(world.faces_of_bodies(&[]).is_empty());
}

#[test]
#[should_panic(expected = "the bodies are distinct")]
fn the_faces_of_a_body_named_twice_is_a_bug() {
    let mut world = World::new();
    let a = cube(&mut world, 1);
    world.faces_of_bodies(&[a, a]);
}

#[test]
fn the_closedness_of_faces_is_that_of_their_shell() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let shell = world.body(body).outer_shell().expect("one shell");
    assert_eq!(Closedness::of_faces(shell.faces()), shell.closedness());
    assert_eq!(Closedness::of_faces(shell.faces().skip(1)), Closedness::Closed);
    assert_eq!(Closedness::of_faces(world.body(body).faces()), Closedness::Closed);
    assert_eq!(Closedness::of_faces([]), Closedness::Closed);
}

#[test]
fn a_cube_is_valid_closed_and_of_genus_zero() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(world.faces().live(), 6);
    assert_eq!(world.lanes().live(), 24);
    assert_eq!(world.edges().live(), 12);
    let shell = world.body(body).outer_shell().expect("one shell");
    assert_eq!(shell.closedness(), Closedness::Closed);
    assert_eq!(shell.genus_by(no_loop_to_decide), Ok(0));
    assert_eq!(shell.faces().count(), 6);
    let errors = world.check_topology(CheckScope::Feature);
    assert_eq!(errors.len(), 20, "12 edges and 8 vertices without names");
    assert!(errors.iter().all(|e| matches!(e, CheckError::Unnamed { .. })));
    name_all(&mut world);
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
}

#[test]
fn a_body_knows_its_edges_and_vertices_once() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    assert_eq!(world.body(body).edges().count(), 12);
    assert_eq!(world.body(body).vertices().count(), 8);
    let ids: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    assert!(ids.windows(2).all(|w| w[0] < w[1]), "in the order of their IDs");
    let round = cylinder(&mut world);
    assert_eq!(world.body(round).edges().count(), 2);
    assert_eq!(world.body(round).vertices().count(), 0);
}

#[test]
fn the_middle_of_an_edge_lies_halfway_along_its_range() {
    let mut world = World::new();
    let line = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Y));
    let a = world.add_vertex(Vec3::new(1.0, 2.0, 0.0), None, None);
    let b = world.add_vertex(Vec3::new(1.0, 6.0, 0.0), None, None);
    let edge = world.add_edge(line, 2.0, 6.0, Some(a), Some(b), None, None);
    assert_eq!(world.edge(edge).middle(), Vec3::new(1.0, 4.0, 0.0));
    let round = cylinder(&mut world);
    for ring in world.body(round).edges() {
        assert_eq!(
            ring.middle(),
            ring.curve().eval(TAU / 2.0),
            "a ring over [0, 2π] is halved at π"
        );
    }
}

/// The length of the line of [`line_edge`], that of the edge of the loft where a corner of a round once flipped
/// between its vertex and a place 1.2 · 10⁻⁹ before it.
const LINE_LENGTH: f64 = 65.0;

/// A line edge along y over [0, [`LINE_LENGTH`]], parametrized by length, between two vertices with the tolerances
/// given (empty: the linear resolution); returns the edge and its vertices.
fn line_edge(world: &mut World, start_tol: Option<f64>, end_tol: Option<f64>) -> (EdgeId, VertexId, VertexId) {
    let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
    let a = world.add_vertex(Vec3::ZERO, start_tol, None);
    let b = world.add_vertex(Vec3::new(0.0, LINE_LENGTH, 0.0), end_tol, None);
    (
        world.add_edge(line, 0.0, LINE_LENGTH, Some(a), Some(b), None, None),
        a,
        b,
    )
}

#[test]
fn a_place_at_an_end_of_an_edge_within_the_resolution_of_its_parameter_is_its_vertex() {
    let mut world = World::new();
    let (edge, a, b) = line_edge(&mut world, None, None);
    let edge = world.edge(edge);
    assert_eq!(edge.vertex_at(0.0), Some(a));
    assert_eq!(edge.vertex_at(LINE_LENGTH), Some(b));
    let rounding = parameter_resolution_at(LINE_LENGTH) / 2.0;
    assert_eq!(
        edge.vertex_at(LINE_LENGTH + rounding),
        Some(b),
        "a rounding beyond the end"
    );
    assert_eq!(edge.vertex_at(LINE_LENGTH / 2.0), None, "the middle");
}

#[test]
fn a_place_within_the_tolerances_of_an_end_is_its_vertex_beyond_the_resolution_of_the_parameter() {
    let mut world = World::new();
    let (edge, _, b) = line_edge(&mut world, None, None);
    let edge = world.edge(edge);
    // Two measurements of one place that differ by far less than the tolerance: the one 1.2 · 10⁻⁹ before the end
    // lies beyond the resolution of the parameter there, and both are the vertex.
    let measured = 1.2e-9;
    assert!(!same_parameter(LINE_LENGTH - measured, LINE_LENGTH));
    assert_eq!(edge.vertex_at(LINE_LENGTH), Some(b));
    assert_eq!(edge.vertex_at(LINE_LENGTH - measured), Some(b));
    // The tolerances of edge and vertex together, the linear resolution each.
    let reach = 2.0 * LINEAR_RESOLUTION;
    assert_eq!(edge.vertex_at(LINE_LENGTH - 0.9 * reach), Some(b), "inside the sum");
    assert_eq!(edge.vertex_at(LINE_LENGTH - 1.1 * reach), None, "beyond the sum");
}

#[test]
fn the_ball_of_a_tolerant_vertex_holds_a_place_beyond_the_tolerance_of_its_edge() {
    let mut world = World::new();
    let ball = 10.0 * LINEAR_RESOLUTION;
    let (edge, a, _) = line_edge(&mut world, Some(ball), None);
    let edge = world.edge(edge);
    assert_eq!(
        edge.vertex_at(ball),
        Some(a),
        "inside the ball, beyond the tube of the edge"
    );
    assert_eq!(
        edge.vertex_at(ball + 2.0 * LINEAR_RESOLUTION),
        None,
        "beyond ball and tube"
    );
}

#[test]
fn a_place_at_either_end_of_a_closed_edge_is_its_one_vertex_and_an_edge_without_vertices_has_none() {
    let mut world = World::new();
    let circle = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        1.0,
    ));
    let v = world.add_vertex(Vec3::X, None, None);
    let closed = world.add_edge(circle.clone(), 0.0, TAU, Some(v), Some(v), None, None);
    let closed = world.edge(closed);
    // On the unit circle the parameter is the length.
    let measured = LINEAR_RESOLUTION / 2.0;
    assert_eq!(closed.vertex_at(measured), Some(v));
    assert_eq!(closed.vertex_at(TAU - measured), Some(v));
    assert_eq!(closed.vertex_at(PI), None);
    let ring = world.add_edge(circle, 0.0, TAU, None, None, None, None);
    assert_eq!(world.edge(ring).vertex_at(0.0), None);
}

#[test]
fn lanes_know_their_neighbours_partner_and_vertices() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let face = world.body(body).faces().next().expect("faces");
    let lanes: Vec<LaneRef<'_>> = face.lanes().collect();
    assert_eq!(lanes.len(), 4);
    for (i, lane) in lanes.iter().enumerate() {
        assert_eq!(lane.next().id(), lanes[(i + 1) % 4].id());
        assert_eq!(lane.previous().id(), lanes[(i + 3) % 4].id());
        assert_eq!(
            lane.end_vertex().map(|v| v.id()),
            lane.next().start_vertex().map(|v| v.id())
        );
        let partner = lane.partner().expect("a closed shell");
        assert_ne!(partner.face().id(), face.id());
        assert_ne!(partner.direction(), lane.direction());
        assert_eq!(partner.partner().map(|l| l.id()), Some(lane.id()));
        assert_eq!(lane.position(), i);
    }
    let v = lanes[0].start_vertex().expect("a vertex");
    assert_eq!(v.edges().count(), 3);
    assert_eq!(v.tolerance(), LINEAR_RESOLUTION);
}

#[test]
fn the_edges_and_vertices_of_faces_come_once_in_the_order_of_their_loops() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let (edges, vertices) = world.edges_and_vertices(&faces);
    assert_eq!((edges.len(), vertices.len()), (12, 8));
    let first = world.face(faces[0]);
    let (own_edges, own_vertices) = world.edges_and_vertices(&faces[..1]);
    let lane_edges: Vec<EdgeId> = first.edges().map(|e| e.id()).collect();
    assert_eq!(own_edges, lane_edges);
    assert_eq!(own_vertices.len(), 4);
    assert_eq!(edges[..4], own_edges[..]);
    assert_eq!(vertices[..4], own_vertices[..]);
    assert_eq!(world.edges_and_vertices(&[]), (Vec::new(), Vec::new()));
}

#[test]
fn edges_list_their_vertices_and_order_them_along_a_lane() {
    assert_eq!(Direction::Along.ordered(1, 2), (1, 2));
    assert_eq!(Direction::Against.ordered(1, 2), (2, 1));
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let lane = world
        .body(body)
        .faces()
        .next()
        .expect("faces")
        .lanes()
        .next()
        .expect("lanes");
    let edge = lane.edge().data();
    let (start, end) = (edge.start().expect("a vertex"), edge.end().expect("a vertex"));
    assert_eq!(edge.vertices().collect::<Vec<_>>(), vec![start, end]);
    let handles: Vec<VertexId> = lane.edge().vertices().map(|v| v.id()).collect();
    assert_eq!(handles, vec![start, end]);
    assert_eq!(edge.vertices_along(Direction::Along), (Some(start), Some(end)));
    assert_eq!(edge.vertices_along(Direction::Against), (Some(end), Some(start)));
    assert_eq!(
        lane.start_vertex().map(|v| v.id()),
        edge.vertices_along(lane.direction()).0
    );
    assert_eq!(lane.range(), lane.direction().ordered(edge.t0(), edge.t1()));
    let ring = cylinder(&mut world);
    let ring = world
        .body(ring)
        .faces()
        .next()
        .expect("the mantle")
        .lanes()
        .next()
        .expect("a lane");
    assert_eq!(ring.edge().data().vertices().count(), 0);
    assert_eq!(ring.edge().vertices().count(), 0);
    assert_eq!(ring.edge().data().vertices_along(ring.direction()), (None, None));
}

#[test]
fn a_cylinder_has_rings_windings_and_genus_zero() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let mantle = world.body(body).faces().next().expect("the mantle");
    let windings: Vec<(i32, i32)> = mantle.loops().map(|l| l.winding()).collect();
    assert_eq!(windings, vec![(1, 0), (-1, 0)]);
    assert_eq!(
        world
            .body(body)
            .outer_shell()
            .expect("a shell")
            .genus_by(no_loop_to_decide),
        Ok(0)
    );
    let ring = mantle.lanes().next().expect("a lane");
    assert!(ring.start_vertex().is_none());
    assert_eq!(ring.next().id(), ring.id());
}

#[test]
fn a_planned_loop_has_the_range_and_winding_of_the_created_one() {
    // The loops of the mantle as planned loops, their curves in the parameter plane once as created and once moved by
    // whole periods: the winding is the sum of the moves of the lanes, which no shift changes.
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = world.body(body).faces().next().expect("the mantle");
    for l in mantle.loops() {
        for shift in [Vec2::ZERO, Vec2::new(-2.0 * TAU, 0.0)] {
            let spec = LoopSpec {
                lanes: l
                    .lanes()
                    .map(|lane| LaneSpec {
                        edge: lane.edge().id(),
                        direction: lane.direction(),
                        pcurve: lane.pcurve().shifted(shift),
                    })
                    .collect(),
            };
            for (lane, planned) in l.lanes().zip(&spec.lanes) {
                assert_eq!(planned.range(&world), lane.range());
            }
            assert_eq!(spec.winding(&world, mantle.surface(), mantle.facing()), l.winding());
        }
    }
}

#[test]
fn a_planned_lane_has_the_vertices_of_the_created_one_and_runs_backwards_on_the_other_side() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let face = world.body(body).faces().next().expect("faces");
    let spec = LoopSpec {
        lanes: face.lanes().map(|lane| lane.spec()).collect(),
    };
    for (lane, planned) in face.lanes().zip(&spec.lanes) {
        assert_eq!(
            (planned.edge, planned.direction, &planned.pcurve),
            (lane.edge().id(), lane.direction(), lane.pcurve())
        );
        assert_eq!(planned.start_vertex(&world), lane.start_vertex().map(|v| v.id()));
        assert_eq!(planned.end_vertex(&world), lane.end_vertex().map(|v| v.id()));
        let back = planned.reversed();
        assert_eq!((back.edge, &back.pcurve), (planned.edge, &planned.pcurve));
        assert_eq!(back.direction, planned.direction.reversed());
        assert_eq!(back.start_vertex(&world), planned.end_vertex(&world));
        assert_eq!(back.reversed(), *planned);
    }
    // The loop backwards is a chain again: the reversed lanes in reverse order, each ending where the next begins.
    let back = spec.reversed();
    assert_eq!(back.lanes.len(), spec.lanes.len());
    for (b, s) in back.lanes.iter().zip(spec.lanes.iter().rev()) {
        assert_eq!(*b, s.reversed());
    }
    for (i, lane) in back.lanes.iter().enumerate() {
        let next = &back.lanes[(i + 1) % back.lanes.len()];
        assert_eq!(lane.end_vertex(&world), next.start_vertex(&world));
    }
    assert_eq!(back.reversed(), spec);
    let path: Vec<LaneSpec> = LaneSpec::backwards(&spec.lanes[..2]).collect();
    assert_eq!(path, vec![spec.lanes[1].reversed(), spec.lanes[0].reversed()]);
    assert_eq!(LaneSpec::backwards(&[]).count(), 0);
    // A ring edge has no vertices.
    let ring = cylinder(&mut world);
    let ring = world
        .body(ring)
        .faces()
        .next()
        .expect("the mantle")
        .lanes()
        .next()
        .expect("a lane");
    let planned = LaneSpec {
        edge: ring.edge().id(),
        direction: ring.direction(),
        pcurve: ring.pcurve().clone(),
    };
    assert_eq!((planned.start_vertex(&world), planned.end_vertex(&world)), (None, None));
}

#[test]
fn a_face_finds_a_lane_by_its_place_and_its_largest_edge_tolerance() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let face = world.body(body).faces().next().expect("faces");
    for (r#loop, l) in face.loops().enumerate() {
        for (index, lane) in l.lanes().enumerate() {
            assert_eq!(face.lane_at(LanePos { r#loop, index }).id(), lane.id());
        }
    }
    assert_eq!(face.largest_edge_tolerance(), LINEAR_RESOLUTION);
    let (face, edge) = (face.id(), face.lanes().nth(2).expect("a lane").edge().id());
    world.edge_mut(edge).set_tol(3.0 * LINEAR_RESOLUTION);
    assert_eq!(world.face(face).largest_edge_tolerance(), 3.0 * LINEAR_RESOLUTION);
}

#[test]
fn the_largest_tolerance_of_an_edge_covers_the_edge_and_its_vertices() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let edge = world.body(body).edges().next().expect("an edge");
    let (edge, end) = (edge.id(), edge.end().expect("a vertex").id());
    assert_eq!(world.edge(edge).largest_tolerance(), LINEAR_RESOLUTION);
    assert_eq!(world.edge(edge).largest_vertex_tolerance(), LINEAR_RESOLUTION);
    world.edge_mut(edge).set_tol(2.0 * LINEAR_RESOLUTION);
    assert_eq!(world.edge(edge).largest_tolerance(), 2.0 * LINEAR_RESOLUTION);
    assert_eq!(
        world.edge(edge).largest_vertex_tolerance(),
        LINEAR_RESOLUTION,
        "the edge is no vertex"
    );
    world.vertex_mut(end).set_tol(3.0 * LINEAR_RESOLUTION);
    assert_eq!(world.edge(edge).largest_tolerance(), 3.0 * LINEAR_RESOLUTION);
    assert_eq!(world.edge(edge).largest_vertex_tolerance(), 3.0 * LINEAR_RESOLUTION);
}

#[test]
fn the_largest_tolerance_of_a_body_is_that_of_its_most_tolerant_edge_or_vertex() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let other = cube_at(&mut world, 2, Vec3::new(3.0, 0.0, 0.0));
    assert_eq!(world.body(body).largest_tolerance(), LINEAR_RESOLUTION);
    // The edges and vertices of the body taken one by one, as a writer of files took them before.
    let one_by_one = |world: &World, body: BodyId| {
        let body = world.body(body);
        largest_tolerance(
            body.edges()
                .map(|e| e.tolerance())
                .chain(body.vertices().map(|v| v.tolerance())),
        )
    };
    let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    world.edge_mut(edges[3]).set_tol(2.0 * LINEAR_RESOLUTION);
    assert_eq!(world.body(body).largest_tolerance(), 2.0 * LINEAR_RESOLUTION);
    let vertex = world.body(body).vertices().nth(5).expect("a vertex").id();
    world.vertex_mut(vertex).set_tol(4.0 * LINEAR_RESOLUTION);
    assert_eq!(world.body(body).largest_tolerance(), 4.0 * LINEAR_RESOLUTION);
    assert_eq!(world.body(body).largest_tolerance(), one_by_one(&world, body));
    assert_eq!(world.body(other).largest_tolerance(), LINEAR_RESOLUTION, "another body");
    assert_eq!(world.body(other).largest_tolerance(), one_by_one(&world, other));
}

#[test]
fn the_largest_tolerance_of_a_ring_edge_is_that_of_the_edge_or_the_resolution() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let edge = world.body(body).edges().next().expect("a ring");
    assert!(edge.is_ring());
    let edge = edge.id();
    assert_eq!(world.edge(edge).largest_vertex_tolerance(), LINEAR_RESOLUTION);
    assert_eq!(world.edge(edge).largest_tolerance(), LINEAR_RESOLUTION);
    world.edge_mut(edge).set_tol(2.0 * LINEAR_RESOLUTION);
    assert_eq!(world.edge(edge).largest_vertex_tolerance(), LINEAR_RESOLUTION);
    assert_eq!(world.edge(edge).largest_tolerance(), 2.0 * LINEAR_RESOLUTION);
}

#[test]
fn the_faces_of_an_edge_are_those_of_its_lanes_and_those_of_a_vertex_each_once() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let body = world.body(body);
    for edge in body.edges() {
        let of_lanes: Vec<FaceId> = edge.lanes().map(|l| l.face().id()).collect();
        assert_eq!(edge.faces().map(|f| f.id()).collect::<Vec<_>>(), of_lanes);
        assert_eq!(of_lanes.len(), 2, "an edge of a cube bounds two faces");
    }
    for vertex in body.vertices() {
        let faces: Vec<FaceId> = vertex.faces().map(|f| f.id()).collect();
        assert_eq!(faces.len(), 3, "three faces meet at the corner of a cube");
        assert!(faces.windows(2).all(|w| w[0] < w[1]), "ascending, each once: {faces:?}");
        for face in &faces {
            assert!(vertex.edges().any(|e| e.lane_in(*face).is_some()));
        }
    }
    for face in body.faces() {
        let of_lanes: Vec<EdgeId> = face.lanes().map(|l| l.edge().id()).collect();
        assert_eq!(face.edges().map(|e| e.id()).collect::<Vec<_>>(), of_lanes);
        assert_eq!(of_lanes.len(), 4, "a lane per side of a face of a cube");
    }
}

#[test]
fn the_name_of_an_object_is_empty_if_it_is_gone_or_has_none_yet() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let (face, edge, vertex) = {
        let b = world.body(body);
        (
            b.faces().next().expect("faces"),
            b.edges().next().expect("edges"),
            b.vertices().next().expect("vertices"),
        )
    };
    let (face, edge, vertex) = (face.id(), edge.id(), vertex.id());
    assert_eq!(world.body_name(body), Some(name(1)));
    assert_eq!(world.face_name(face), Some(world.face(face).name().clone()));
    assert_eq!(world.edge_name(edge), world.edge(edge).name().cloned());
    assert_eq!(world.vertex_name(vertex), world.vertex(vertex).name().cloned());
    let fresh = world.add_vertex(Vec3::new(5.0, 5.0, 5.0), None, None);
    assert_eq!(world.vertex_name(fresh), None, "a vertex without a name yet");
    world.remove_face(face);
    assert_eq!(world.face_name(face), None, "a removed face");
}

#[test]
fn the_boxes_of_an_edge_and_of_a_lane_cover_the_curve_over_the_range_of_the_edge() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    for edge in world.body(body).edges() {
        let ends: Vec<Vec3> = edge.vertices().map(|v| v.point()).collect();
        let (a, b) = (ends[0], ends[1]);
        let expected = Box3::new(
            Vec3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z)),
            Vec3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z)),
        );
        assert_eq!(edge.space_box(), expected, "{:?}", edge.id());
    }
    for face in world.body(body).faces() {
        for lane in face.lanes() {
            let (t0, t1) = (lane.edge().t0(), lane.edge().t1());
            assert_eq!(lane.uv_box(), lane.pcurve().bounding_box(t0, t1));
            assert_eq!(
                lane.spec().uv_box(&world),
                lane.uv_box(),
                "a planned lane covers what the created one does"
            );
        }
    }
}

#[test]
fn an_edge_finds_its_lane_in_each_of_its_faces_and_none_in_another() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let lane = world.face(faces[0]).lanes().next().expect("a lane");
    let edge = world.edge(lane.edge().id());
    assert_eq!(edge.lane_in(faces[0]).map(|l| l.id()), Some(lane.id()));
    for &face in &faces[1..] {
        let bounds = edge.lanes().any(|l| l.face().id() == face);
        assert_eq!(edge.lane_in(face).map(|l| l.face().id()), bounds.then_some(face));
    }
    assert_eq!(
        faces.iter().filter(|&&f| edge.lane_in(f).is_some()).count(),
        2,
        "an edge of a cube bounds two faces"
    );
}

#[test]
fn a_torus_without_loops_has_genus_one() {
    let mut world = World::new();
    let body = world.add_body(BodyKind::Solid, name(1));
    let shell = world.add_shell(body);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    world.add_face(
        shell,
        Surface::Torus(Torus::new(frame, 3.0, 1.0)),
        Facing::Outward,
        name(2),
        None,
        vec![],
    );
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
    assert_eq!(world.shell(shell).genus_by(no_loop_to_decide), Ok(1));
}

#[test]
fn removing_a_face_cascades_and_leaves_an_open_shell() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let face = world.body(body).faces().next().expect("faces").id();
    world.remove_face(face);
    assert_eq!(world.faces().live(), 5);
    assert_eq!(world.lanes().live(), 20);
    assert_eq!(world.edges().live(), 12, "every edge keeps the lane of its other face");
    let errors = world.check_topology(CheckScope::Operation);
    assert!(matches!(errors.as_slice(), [CheckError::OpenShell { faces, .. }] if faces.len() == 4));
    world.body_mut(body).read().kind();
    world.remove_body(body);
    assert_eq!(world.bodies().live(), 0);
    assert_eq!(world.shells().live(), 0);
    assert_eq!(world.faces().live(), 0);
    assert_eq!(world.lanes().live(), 0);
    assert_eq!(world.edges().live(), 0);
    assert_eq!(world.vertices().live(), 0);
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
}

#[test]
fn an_edge_without_lanes_is_removed_with_its_bare_vertices() {
    let mut world = World::new();
    let a = world.add_vertex(Vec3::ZERO, None, None);
    let b = world.add_vertex(Vec3::X, None, None);
    let c = world.add_vertex(Vec3::Y, None, None);
    let line = |p: Vec3, d: Vec3| Curve::Line(Line::new(p, d));
    let ab = world.add_edge(line(Vec3::ZERO, Vec3::X), 0.0, 1.0, Some(a), Some(b), None, None);
    world.add_edge(line(Vec3::ZERO, Vec3::Y), 0.0, 1.0, Some(a), Some(c), None, None);
    let errors = world.check_topology(CheckScope::Operation);
    let bare = errors
        .iter()
        .filter(|e| matches!(e, CheckError::EdgeLanes { count: 0, .. }))
        .count();
    let unreachable = errors
        .iter()
        .filter(|e| matches!(e, CheckError::Unreachable { .. }))
        .count();
    assert_eq!(
        (bare, unreachable, errors.len()),
        (2, 3, 5),
        "two bare edges, three vertices no body reaches"
    );
    world.remove_edge(ab);
    assert_eq!(world.vertices().live(), 2, "b goes, a keeps its other edge");
    assert!(world.vertices().try_get(b).is_none());
}

#[test]
fn a_third_lane_is_a_bug() {
    let mut world = World::new();
    cube(&mut world, 1);
    let shell = world.shells().iter().next().expect("a shell").0;
    let edge = world.edges().iter().next().expect("an edge").0;
    let ring = world.add_edge(
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
        0.0,
        1.0,
        None,
        None,
        None,
        None,
    );
    let lanes = vec![LaneSpec {
        edge,
        direction: Direction::Along,
        pcurve: pcurve(),
    }];
    let payload = Bug::guard(move || {
        world.add_face(shell, plane(), Facing::Outward, name(9), None, vec![LoopSpec { lanes }]);
    })
    .expect_err("a third lane");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    let _ = ring;
}

#[test]
fn an_edge_joining_two_bodies_is_a_bug_naming_the_faces() {
    // A circle bounding a disc in one sheet and, from the other side, a disc in another.
    let mut world = World::new();
    let circle = world.add_edge(
        Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            1.0,
        )),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let disc = |direction| {
        let pcurve = PCurve::Circle2(pm_geometry::Circle2::new(
            pm_geometry::Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)),
            1.0,
        ));
        vec![LoopSpec {
            lanes: vec![LaneSpec {
                edge: circle,
                direction,
                pcurve,
            }],
        }]
    };
    let mut bodies = Vec::new();
    for (n, (facing, direction)) in [
        (Facing::Outward, Direction::Along),
        (Facing::Inward, Direction::Against),
    ]
    .into_iter()
    .enumerate()
    {
        let body = world.add_body(BodyKind::Sheet, name(20 + n as u32));
        let shell = world.add_shell(body);
        world.add_face(shell, plane(), facing, name(30 + n as u32), None, disc(direction));
        bodies.push(body);
    }
    let payload = Bug::guard(move || {
        world.regroup_shells(bodies[0]);
    })
    .expect_err("an edge between two bodies");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    assert_eq!(payload.objects, vec![name(30), name(31)]);
}

#[test]
fn a_sheet_gets_no_second_shell_by_adding_or_moving() {
    let mut world = World::new();
    let sheet = world.add_body(BodyKind::Sheet, name(1));
    world.add_shell(sheet);
    let solid = world.add_body(BodyKind::Solid, name(2));
    let other = world.add_shell(solid);
    let mut adding = world.clone();
    let payload = Bug::guard(move || adding.add_shell(sheet)).expect_err("a second shell");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    assert_eq!(payload.objects, vec![name(1)]);
    let payload = Bug::guard(move || world.move_shell(other, sheet)).expect_err("a second shell");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    assert!(payload.detail.starts_with("a sheet has exactly one shell"));
}

#[test]
fn a_loop_that_is_not_chained_is_a_bug() {
    let mut world = World::new();
    let body = world.add_body(BodyKind::Sheet, name(1));
    let shell = world.add_shell(body);
    let v: Vec<VertexId> = (0..4).map(|i| world.add_vertex(corner(i), None, None)).collect();
    let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let e01 = world.add_edge(line.clone(), 0.0, 1.0, Some(v[0]), Some(v[1]), None, None);
    let e23 = world.add_edge(line, 0.0, 1.0, Some(v[2]), Some(v[3]), None, None);
    let spec = |edge| LaneSpec {
        edge,
        direction: Direction::Along,
        pcurve: pcurve(),
    };
    let lanes = vec![spec(e01), spec(e23)];
    let payload = Bug::guard(move || {
        world.add_face(shell, plane(), Facing::Outward, name(2), None, vec![LoopSpec { lanes }]);
    })
    .expect_err("a gap");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
}

#[test]
fn preconditions_of_creation_are_bugs() {
    type Case = Box<dyn FnOnce(&mut World)>;
    let cases: Vec<Case> = vec![
        Box::new(|w| {
            w.add_edge(
                Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
                1.0,
                1.0,
                None,
                None,
                None,
                None,
            );
        }),
        Box::new(|w| {
            let a = w.add_vertex(Vec3::ZERO, None, None);
            w.add_edge(
                Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
                0.0,
                1.0,
                Some(a),
                None,
                None,
                None,
            );
        }),
        Box::new(|w| {
            w.add_vertex(Vec3::ZERO, Some(2.0 * MAX_LOCAL_TOL), None);
        }),
        Box::new(|w| {
            let body = w.add_body(BodyKind::Sheet, name(1));
            w.add_shell(body);
            w.add_shell(body);
        }),
    ];
    for case in cases {
        let mut world = World::new();
        let payload = Bug::guard(move || case(&mut world)).expect_err("a violated precondition");
        assert_eq!(payload.kind, BugKind::LocalInvariant);
    }
}

#[test]
fn tolerances_at_the_resolution_are_stored_empty() {
    let mut world = World::new();
    let v = world.add_vertex(Vec3::ZERO, Some(LINEAR_RESOLUTION), None);
    assert_eq!(world.vertex(v).tol(), None);
    world.vertex_mut(v).set_tol(MAX_LOCAL_TOL);
    assert_eq!(world.vertex(v).tol(), Some(MAX_LOCAL_TOL));
    assert_eq!(world.vertex(v).tolerance(), MAX_LOCAL_TOL);
    world.add_vertex(Vec3::X, None, None);
    let e = world.add_edge(
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
        0.0,
        1.0,
        None,
        None,
        Some(5e-4),
        None,
    );
    assert_eq!(world.edge(e).tol(), Some(5e-4));
    world.edge_mut(e).set_tol(LINEAR_RESOLUTION / 2.0);
    assert_eq!(world.edge(e).tolerance(), LINEAR_RESOLUTION);
    world.edge_mut(e).set_smooth(true);
    assert!(world.edge(e).is_smooth());
}

#[test]
fn the_scope_of_an_operation_is_shared_by_the_clones_of_the_world_until_it_ends() {
    use std::sync::atomic::{AtomicUsize, Ordering};

    #[derive(Default)]
    struct Kept(AtomicUsize);

    impl pm_cache::Slot for Kept {
        fn after(before: &Kept) -> Kept {
            Kept(AtomicUsize::new(before.0.load(Ordering::Relaxed)))
        }
    }

    let mut world = World::new();
    assert!(world.scope().is_none(), "a world has no scope outside an operation");
    world.begin_scope(None);
    let clone = world.clone();
    world
        .scope()
        .expect("begun")
        .slot::<Kept>()
        .0
        .fetch_add(2, Ordering::Relaxed);
    let seen = clone
        .scope()
        .expect("a clone shares the scope")
        .slot::<Kept>()
        .0
        .load(Ordering::Relaxed);
    assert_eq!(seen, 2);
    let ended = world.end_scope().expect("begun");
    assert!(world.scope().is_none() && world.end_scope().is_none());
    assert!(
        clone.scope().is_some(),
        "ending the scope of one world leaves the clones' own"
    );
    // A new scope starts empty, or with what the scope before it hands on.
    for (before, kept) in [(None, 0), (Some(&*ended), 2)] {
        world.begin_scope(before);
        assert_eq!(
            world.scope().expect("begun").slot::<Kept>().0.load(Ordering::Relaxed),
            kept
        );
    }
}

#[test]
fn a_world_holds_its_own_bound_of_the_tolerances() {
    assert_eq!(World::new().tolerance_bound(), MAX_LOCAL_TOL);
    let bound = 10.0 * MAX_LOCAL_TOL;
    let mut world = World::with_tolerance_bound(bound);
    assert_eq!(world.tolerance_bound(), bound);
    let v = world.add_vertex(Vec3::ZERO, Some(bound), None);
    assert_eq!(world.vertex(v).tolerance(), bound);
}

#[test]
#[should_panic(expected = "at least the bound of the model")]
fn a_bound_of_the_tolerances_is_not_finer_than_that_of_the_model() {
    let _ = World::with_tolerance_bound(MAX_LOCAL_TOL / 2.0);
}

#[test]
fn a_tolerance_is_only_raised() {
    let mut world = World::new();
    let v = world.add_vertex(Vec3::ZERO, None, None);
    let coarse = 4.0 * LINEAR_RESOLUTION;
    let coarser = 2.0 * coarse;
    world.vertex_mut(v).raise_tol(LINEAR_RESOLUTION / 2.0);
    assert_eq!(world.vertex(v).tol(), None, "below the resolution nothing is stored");
    world.vertex_mut(v).raise_tol(LINEAR_RESOLUTION);
    assert_eq!(
        world.vertex(v).tol(),
        None,
        "at the resolution, which an empty tolerance means, nothing changes"
    );
    world.vertex_mut(v).raise_tol(coarse);
    assert_eq!(world.vertex(v).tol(), Some(coarse), "an empty tolerance is raised");
    world.vertex_mut(v).raise_tol(coarse / 2.0);
    assert_eq!(world.vertex(v).tol(), Some(coarse), "a finer tolerance changes nothing");
    world.vertex_mut(v).raise_tol(coarse);
    assert_eq!(
        world.vertex(v).tol(),
        Some(coarse),
        "an equal tolerance changes nothing"
    );
    world.vertex_mut(v).raise_tol(coarser);
    assert_eq!(world.vertex(v).tol(), Some(coarser), "a coarser tolerance is taken");
}

#[test]
fn the_tolerance_of_an_edge_is_only_raised() {
    let mut world = World::new();
    let ends = [Vec3::ZERO, Vec3::X].map(|p| world.add_vertex(p, None, None));
    let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let edge = world.add_edge(line, 0.0, 1.0, Some(ends[0]), Some(ends[1]), None, None);
    let coarse = 4.0 * LINEAR_RESOLUTION;
    for (tol, stored) in [
        (LINEAR_RESOLUTION, None),
        (coarse, Some(coarse)),
        (coarse / 2.0, Some(coarse)),
        (2.0 * coarse, Some(2.0 * coarse)),
    ] {
        world.edge_mut(edge).raise_tol(tol);
        assert_eq!(world.edge(edge).tol(), stored);
    }
}

#[test]
fn setters_replace_names_surfaces_curves_and_blends() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let face = world.body(body).faces().next().expect("faces").id();
    world.face_mut(face).set_name(name(77));
    world.face_mut(face).set_blend(Some(BlendKind::Corner));
    let cyl = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        2.0,
    ));
    world.face_mut(face).set_surface(cyl.clone());
    assert_eq!(world.face(face).name(), &name(77));
    assert_eq!(world.face(face).blend(), Some(&BlendKind::Corner));
    assert_eq!(world.face(face).surface(), &cyl);
    let lane = world.face(face).lanes().next().expect("a lane").id();
    let other = PCurve::Line2(Line2::new(Vec2::new(3.0, 3.0), Vec2::new(0.0, 1.0)));
    world.lane_mut(lane).set_pcurve(other.clone());
    assert_eq!(world.lane(lane).pcurve(), &other);
    let edge = world.lane(lane).edge().id();
    let (t0, t1) = (world.edge(edge).t0(), world.edge(edge).t1());
    let line = Curve::Line(Line::new(Vec3::new(1.0, 2.0, 3.0), Vec3::X));
    world.edge_mut(edge).set_curve(line.clone());
    assert_eq!(world.edge(edge).curve(), &line);
    assert_eq!(
        (world.edge(edge).t0(), world.edge(edge).t1()),
        (t0, t1),
        "the range stays"
    );
    world.body_mut(body).set_name(name(78));
    assert_eq!(world.body(body).name(), &name(78));
}

#[test]
fn a_copy_shares_geometry_and_keeps_order_and_connections() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    name_all(&mut world);
    let edge = world.edges().iter().next().expect("an edge").0;
    world.edge_mut(edge).set_smooth(true);
    let copy = world.copy_body(body);
    assert_ne!(copy, body);
    assert_eq!(world.faces().live(), 12);
    assert_eq!(world.edges().live(), 24);
    assert_eq!(world.vertices().live(), 16);
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
    let names = |b: BodyId| -> Vec<Name> { world.body(b).faces().map(|f| f.name().clone()).collect() };
    assert_eq!(names(body), names(copy));
    assert_eq!(world.edges().iter().filter(|(_, e)| e.is_smooth()).count(), 2);
    let original = world.body(body).faces().next().expect("faces");
    let copied = world.body(copy).faces().next().expect("faces");
    assert_eq!(original.surface(), copied.surface());
    assert_eq!(world.body(copy).kind(), BodyKind::Solid);
}

#[test]
fn copying_a_face_to_a_sheet_keeps_its_loops_and_detaches_every_edge() {
    let mut world = World::new();
    let solid = cube(&mut world, 1);
    let tube = cylinder(&mut world);
    name_all(&mut world);
    for body in [solid, tube] {
        let id = world.body(body).faces().next().unwrap().id();
        let sheet = world.copy_face_sheet(id, name(3));
        assert_eq!(world.body(sheet).kind(), BodyKind::Sheet);
        assert_eq!(world.body(sheet).faces().count(), 1);
        let source = world.face(id);
        let copy = world.body(sheet).faces().next().unwrap();
        assert_eq!(copy.name(), source.name());
        assert_eq!(copy.surface(), source.surface());
        assert_eq!(copy.facing(), source.facing());
        assert_eq!(copy.loops().count(), source.loops().count());
        assert_eq!(copy.lanes().count(), source.lanes().count());
        for (old, new) in source.lanes().zip(copy.lanes()) {
            assert_ne!(old.edge().id(), new.edge().id());
            assert_eq!(old.direction(), new.direction());
            assert_eq!(old.edge().curve(), new.edge().curve());
            assert_eq!(old.edge().tolerance(), new.edge().tolerance());
            assert_eq!(old.edge().name(), new.edge().name());
            assert_eq!(old.edge().is_ring(), new.edge().is_ring());
            assert!(old.partner().is_some() && new.partner().is_none());
            assert!(!new.edge().is_smooth());
        }
        assert!(world.check_topology(CheckScope::Operation).is_empty());
        world.remove_body(sheet);
    }
}

#[test]
fn a_mapped_copy_pairs_every_face_with_its_copy() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    name_all(&mut world);
    let copy = world.copy_body_mapped(body);
    let originals: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let mut sorted = originals.clone();
    sorted.sort_unstable();
    assert_eq!(copy.faces.iter().map(|(old, _)| *old).collect::<Vec<_>>(), sorted);
    for &(old, new) in &copy.faces {
        assert_eq!(world.face(new).body().id(), copy.body);
        assert_eq!(world.face(old).name(), world.face(new).name());
        assert_eq!(world.face(old).surface(), world.face(new).surface());
        assert_eq!(world.face(old).facing(), world.face(new).facing());
    }
    assert_eq!(world.body(copy.body).faces().count(), originals.len());
}

#[test]
fn a_mapped_copy_pairs_every_edge_with_its_copy() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    name_all(&mut world);
    let copy = world.copy_body_mapped(body);
    let mut originals: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    originals.sort_unstable();
    let mut paired: Vec<EdgeId> = copy.edges.iter().map(|(old, _)| *old).collect();
    paired.sort_unstable();
    assert_eq!(paired, originals, "every edge once");
    for &(old, new) in &copy.edges {
        let (old, new) = (world.edge(old), world.edge(new));
        assert!(
            new.faces().all(|f| f.body().id() == copy.body),
            "the copy lies in the new body"
        );
        assert_eq!(old.name(), new.name());
        assert_eq!(old.curve(), new.curve());
        assert_eq!(old.middle(), new.middle());
    }
}

#[test]
fn a_copy_from_another_world_takes_over_the_body_and_nothing_else() {
    let mut source = World::new();
    let first = cube(&mut source, 1);
    let second = cube_at(&mut source, 2, Vec3::new(5.0, 0.0, 0.0));
    name_all(&mut source);
    let mut world = World::new();
    let copy = world.copy_body_from(&source, second);
    assert_eq!(world.bodies().iter().count(), 1);
    assert_eq!(
        (world.faces().live(), world.edges().live(), world.vertices().live()),
        (6, 12, 8)
    );
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
    for &(old, new) in &copy.faces {
        assert_eq!(world.face(new).body().id(), copy.body);
        assert_eq!(source.face(old).name(), world.face(new).name());
        assert_eq!(source.face(old).surface(), world.face(new).surface());
        assert_eq!(source.face(old).body().id(), second);
    }
    assert_eq!(world.body(copy.body).name(), source.body(second).name());
    assert_ne!(source.body(first).name(), world.body(copy.body).name());
    // The source is left as it was.
    assert_eq!(source.faces().live(), 12);
}

#[test]
fn a_copy_from_another_world_brings_the_tolerances_the_world_then_admits() {
    // A body with an edge and a vertex at the tolerance of a file, in a world that admits it.
    let mut source = World::new();
    let body = cube(&mut source, 1);
    source.raise_tolerance_bound(MAX_IMPORT_TOL);
    let edge = source.body(body).edges().next().expect("an edge").id();
    let vertex = source.edge(edge).start().expect("a vertex").id();
    source.edge_mut(edge).set_tol(MAX_IMPORT_TOL);
    source.vertex_mut(vertex).set_tol(MAX_IMPORT_TOL / 2.0);
    let mut world = World::new();
    assert_eq!(world.tolerance_bound(), MAX_LOCAL_TOL);
    let copy = world.copy_body_from(&source, body);
    assert_eq!(
        world.tolerance_bound(),
        MAX_IMPORT_TOL,
        "the largest tolerance of the copy"
    );
    let copied = copy
        .edges
        .iter()
        .find(|(old, _)| *old == edge)
        .expect("every edge has its copy")
        .1;
    assert_eq!(world.edge(copied).tolerance(), MAX_IMPORT_TOL);
    assert_eq!(
        world.edge(copied).start().expect("a vertex").tolerance(),
        MAX_IMPORT_TOL / 2.0
    );
    // A copy within the largest local tolerance leaves the bound as it was: the general case.
    let mut exact = World::new();
    let plain = cube(&mut exact, 1);
    let mut other = World::new();
    other.copy_body_from(&exact, plain);
    assert_eq!(other.tolerance_bound(), MAX_LOCAL_TOL);
    // Within one world nothing rises.
    let before = source.tolerance_bound();
    source.copy_body(body);
    assert_eq!(source.tolerance_bound(), before);
}

#[test]
fn reversing_a_shell_flips_facing_loops_and_directions() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let shell = world.body(body).outer_shell().expect("a shell").id();
    let face = world.body(body).faces().next().expect("faces").id();
    let before: Vec<(EdgeId, Direction)> = world
        .face(face)
        .lanes()
        .map(|l| (l.edge().id(), l.direction()))
        .collect();
    world.reverse_shell(shell);
    let after: Vec<(EdgeId, Direction)> = world
        .face(face)
        .lanes()
        .map(|l| (l.edge().id(), l.direction()))
        .collect();
    let expected: Vec<(EdgeId, Direction)> = before.iter().rev().map(|&(e, d)| (e, d.reversed())).collect();
    assert_eq!(after, expected);
    assert_eq!(world.face(face).facing(), Facing::Inward);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

/// A reversed edge runs the other way through the same points, and what is made of it stays: its lanes run through
/// their faces as before, for an edge between two vertices and for a ring.
#[test]
fn a_reversed_edge_runs_the_other_way_and_leaves_its_lanes_where_they_are() {
    let mut world = World::new();
    cube(&mut world, 1);
    cylinder(&mut world);
    let edges: Vec<EdgeId> = world.edges().iter().map(|(id, _)| id).collect();
    assert!(
        edges.iter().any(|&id| world.edge(id).is_ring()),
        "the rim of the cylinder"
    );
    for id in edges {
        // Per lane its loop and the points it runs through in its direction of travel.
        let travelled = |world: &World| -> Vec<(LoopId, Vec<Vec3>)> {
            let along = |lane: LaneRef<'_>| {
                let (from, to) = lane.range();
                (0..=8)
                    .map(|k| {
                        let uv = lane.pcurve().eval(from + (to - from) * f64::from(k) / 8.0);
                        lane.face().surface().eval(uv.x, uv.y)
                    })
                    .collect()
            };
            world
                .edge(id)
                .lanes()
                .map(|lane| (lane.r#loop().id(), along(lane)))
                .collect()
        };
        let (lanes, [start, end]) = (travelled(&world), world.edge(id).ends());
        let (before, range) = (
            world.edge(id).curve().clone(),
            (world.edge(id).t0(), world.edge(id).t1()),
        );
        world.reverse_edge(id);
        let edge = world.edge(id);
        assert_eq!((edge.t0(), edge.t1()), (-range.1, -range.0));
        for t in [range.0, (range.0 + range.1) / 2.0, range.1] {
            assert!(edge.curve().eval(-t).dist(before.eval(t)) < 1e-12, "{id:?} at {t}");
        }
        assert_eq!(edge.ends(), [end, start]);
        for ((r#loop, points), (was_in, were)) in travelled(&world).iter().zip(&lanes) {
            assert_eq!(r#loop, was_in);
            assert!(points.iter().zip(were).all(|(p, q)| p.dist(*q) < 1e-12), "{id:?}");
        }
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    }
}

#[test]
fn shells_move_between_bodies_and_the_outer_one_is_chosen() {
    let mut world = World::new();
    let a = cube(&mut world, 1);
    let b = cube(&mut world, 2);
    let moved = world.body(b).outer_shell().expect("a shell").id();
    world.move_shell(moved, a);
    assert_eq!(world.body(a).shells().count(), 2);
    assert_eq!(world.shell(moved).body().id(), a);
    let errors = world.check_topology(CheckScope::Operation);
    assert_eq!(errors, vec![CheckError::ShellCount { body: b, count: 0 }]);
    world.remove_body(b);
    world.set_outer_shell(moved);
    assert_eq!(world.body(a).outer_shell().map(|s| s.id()), Some(moved));
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn regrouping_splits_shells_by_connectivity_and_reuses_them() {
    let mut world = World::new();
    let a = cube(&mut world, 1);
    let b = cube(&mut world, 2);
    let first = world.body(a).outer_shell().expect("a shell").id();
    let second = world.body(b).outer_shell().expect("a shell").id();
    let faces: Vec<FaceId> = world.shell(second).faces().map(|f| f.id()).collect();
    for f in faces {
        world.move_face(f, first);
    }
    assert!(
        world
            .check_topology(CheckScope::Operation)
            .contains(&CheckError::EmptyShell { shell: second })
    );
    let shells = world.regroup_shells(a);
    assert_eq!(shells.len(), 2);
    assert_eq!(
        shells[0], first,
        "the component with the smallest face keeps the former shell"
    );
    assert_eq!(world.shell(shells[1]).faces().count(), 6);
    world.move_shell(second, a);
    world.regroup_shells(a);
    assert!(
        world.shells().try_get(second).is_none(),
        "an empty former shell is removed"
    );
    world.remove_body(b);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn gathering_takes_the_shells_of_sheets_and_solids_into_the_first_body() {
    for kind in [BodyKind::Solid, BodyKind::Sheet] {
        let mut world = World::new();
        let bodies = [1, 2, 3].map(|number| cube(&mut world, number));
        for body in bodies {
            world.body_mut(body).set_kind(kind);
        }
        let first = world.body(bodies[0]).outer_shell().expect("a shell").id();
        let shells = world.gather_shells(&bodies);
        assert_eq!(shells.len(), 3, "a sheet may have several until each has a body");
        assert_eq!(shells[0], first, "the component with the smallest face keeps the shell");
        assert!(shells.iter().all(|&shell| world.shell(shell).faces().count() == 6));
        assert!(shells.iter().all(|&shell| world.shell(shell).body().id() == bodies[0]));
        assert!(
            bodies[1..]
                .iter()
                .all(|&body| world.body(body).shells().next().is_none())
        );
        let alone = world.gather_shells(&bodies[..1]);
        assert_eq!((alone.len(), alone[0]), (3, first), "alone a body is regrouped");
    }
}

#[test]
fn compacting_renumbers_and_keeps_the_structure() {
    let mut world = World::new();
    let a = cube(&mut world, 1);
    cylinder(&mut world);
    world.remove_body(a);
    name_all(&mut world);
    let compact = world.clone().compact();
    assert_eq!(compact.check_topology(CheckScope::Feature), vec![]);
    assert_eq!(compact.faces().live(), 3);
    assert!(
        compact.faces().iter().all(|(f, _)| f.index_value() < 3),
        "the IDs begin at 0 again"
    );
    let names = |w: &World| -> Vec<Name> { w.faces().iter().map(|(_, f)| f.name().clone()).collect() };
    assert_eq!(names(&compact), names(&world));
}

#[test]
fn the_check_finds_broken_relations_and_unreachable_objects() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let face = world.body(body).faces().next().expect("faces").id();
    let shell = world.faces().get(face).shell();
    // Break the relation from the shell to its body directly in the arena.
    world.shells.get_mut(shell).body = world.add_body(BodyKind::Solid, name(5));
    let errors = world.check_topology(CheckScope::Operation);
    assert!(errors.contains(&CheckError::OneWay {
        kind: TopologyKind::Body,
        index: body.index_value(),
    }));
    assert!(errors.iter().any(|e| matches!(
        e,
        CheckError::Unreachable {
            kind: TopologyKind::Face,
            ..
        }
    )));
}

#[test]
fn the_check_finds_lanes_of_an_edge_in_the_same_direction_and_the_gap_in_their_loop() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let lane = world
        .body(body)
        .faces()
        .next()
        .expect("faces")
        .lanes()
        .next()
        .expect("lanes");
    let (lane, edge, r#loop) = (lane.id(), lane.edge().id(), lane.r#loop().id());
    // Turn one lane directly in the arena: both lanes of its edge run the same way, and its loop breaks there.
    let turned = world.lanes.get(lane).direction.reversed();
    world.lanes.get_mut(lane).direction = turned;
    let errors = world.check_topology(CheckScope::Operation);
    assert!(errors.contains(&CheckError::SameDirection { edge }), "{errors:?}");
    assert!(errors.contains(&CheckError::LoopGap { r#loop }), "{errors:?}");
}

#[test]
fn the_check_finds_a_vertex_without_edges() {
    let mut world = World::new();
    cube(&mut world, 1);
    let vertex = world.add_vertex(Vec3::new(5.0, 5.0, 5.0), None, None);
    let errors = world.check_topology(CheckScope::Operation);
    assert!(
        errors.contains(&CheckError::VertexWithoutEdges { vertex }),
        "{errors:?}"
    );
}

#[test]
fn the_check_finds_an_edge_between_two_shells() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let face = world.body(body).faces().next().expect("faces");
    let (face, edge) = (face.id(), face.lanes().next().expect("lanes").edge().id());
    let second = world.add_shell(body);
    world.faces.get_mut(face).shell = second;
    let errors = world.check_topology(CheckScope::Operation);
    assert!(errors.contains(&CheckError::CrossShell { edge }), "{errors:?}");
}

#[test]
fn the_check_finds_a_ring_edge_with_a_seam() {
    // A rim of the cylinder over a full turn of its circle repeats; over half a turn it would end at a seam.
    let mut world = World::new();
    let body = cylinder(&mut world);
    let ring = world.body(body).edges().next().expect("edges").id();
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    world.edges.get_mut(ring).t1 = TAU / 2.0;
    let errors = world.check_topology(CheckScope::Operation);
    assert!(errors.contains(&CheckError::SeamedRing { edge: ring }), "{errors:?}");
}

#[test]
fn the_check_finds_a_shell_against_the_formula_of_euler_and_poincare() {
    // A disc bounded by a ring edge added to the shell of the cube: one more face, its boundary a chain of its own,
    // and no vertex or edge with vertices, so the reduced characteristic rises from 2 to 4.
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let shell = world.body(body).outer_shell().expect("a shell").id();
    let ring = world.add_edge(
        Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            1.0,
        )),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let pcurve = PCurve::Circle2(pm_geometry::Circle2::new(
        pm_geometry::Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)),
        1.0,
    ));
    let lanes = vec![LaneSpec {
        edge: ring,
        direction: Direction::Along,
        pcurve,
    }];
    world.add_face(shell, plane(), Facing::Outward, name(9), None, vec![LoopSpec { lanes }]);
    let errors = world.check_topology(CheckScope::Operation);
    assert!(
        errors.contains(&CheckError::EulerPoincare {
            shell,
            characteristic: 4,
            doubly_periodic: 0,
        }),
        "{errors:?}"
    );
}

#[test]
fn a_sheet_with_a_boundary_satisfies_the_formula() {
    let mut world = World::new();
    let body = world.add_body(BodyKind::Sheet, name(1));
    let shell = world.add_shell(body);
    let v: Vec<VertexId> = (0..4).map(|i| world.add_vertex(corner(i), None, None)).collect();
    let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let order = [0, 1, 3, 2];
    let lanes = (0..4)
        .map(|i| {
            let e = world.add_edge(
                line.clone(),
                0.0,
                1.0,
                Some(v[order[i]]),
                Some(v[order[(i + 1) % 4]]),
                None,
                None,
            );
            LaneSpec {
                edge: e,
                direction: Direction::Along,
                pcurve: pcurve(),
            }
        })
        .collect();
    world.add_face(shell, plane(), Facing::Outward, name(2), None, vec![LoopSpec { lanes }]);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(world.shell(shell).closedness(), Closedness::Open);
    assert_eq!(world.shell(shell).genus_by(no_loop_to_decide), Ok(0));
}

#[test]
fn the_objects_stay_within_their_estimated_sizes() {
    use std::mem::size_of;
    assert!(size_of::<Face>() <= 192, "face {}", size_of::<Face>());
    assert!(size_of::<Loop>() <= 48, "loop {}", size_of::<Loop>());
    assert!(size_of::<Lane>() <= 88, "lane {}", size_of::<Lane>());
    assert!(size_of::<Edge>() <= 192, "edge {}", size_of::<Edge>());
    assert!(size_of::<Vertex>() <= 72, "vertex {}", size_of::<Vertex>());
    assert!(size_of::<Body>() <= 48, "body {}", size_of::<Body>());
}

/// The lane of the face whose start vertex has the point `p`.
fn lane_from(world: &World, face: FaceId, p: Vec3) -> LaneId {
    world
        .face(face)
        .lanes()
        .find(|l| l.start_vertex().is_some_and(|v| v.point() == p))
        .expect("a lane starts there")
        .id()
}

/// The face of the body all of whose lanes start at points with this z (the top or the bottom of a cube).
fn face_at_height(world: &World, body: BodyId, z: f64) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| f.lanes().all(|l| l.start_vertex().is_some_and(|v| v.point().z == z)))
        .expect("a face at that height")
        .id()
}

/// Asserts that the world is valid and every shell of the body closed and of genus `genus`, for a body without a loop
/// of winding (0, 0) on a surface periodic in both directions ([`no_loop_to_decide`]).
fn assert_valid(world: &World, body: BodyId, genus: usize) {
    assert_valid_by(world, body, genus, no_loop_to_decide);
}

/// [`assert_valid`] with the decision whether a loop of winding (0, 0) bounds its face from outside, as
/// [`ShellRef::genus_by`] asks it.
fn assert_valid_by(
    world: &World,
    body: BodyId,
    genus: usize,
    mut bounds_from_outside: impl FnMut(LoopRef<'_>) -> Option<bool>,
) {
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    for shell in world.body(body).shells() {
        assert_eq!(shell.closedness(), Closedness::Closed);
        assert_eq!(shell.genus_by(&mut bounds_from_outside), Ok(genus));
    }
}

/// The decision of [`ShellRef::genus_by`] for the shells of these tests that have no loop of winding (0, 0) on a
/// surface periodic in both directions: the formula never asks it, and a question is a failure of the test. The
/// decision itself is one of the geometry of the curves, made in the layers above.
fn no_loop_to_decide(l: LoopRef<'_>) -> Option<bool> {
    panic!(
        "no loop of winding (0, 0) on a surface periodic in both directions here, asked for {:?}",
        l.id()
    )
}

#[test]
fn splitting_an_edge_replaces_each_lane_by_two_in_order() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let edge = world.body(body).edges().next().expect("edges").id();
    let middle = world.add_vertex(Vec3::new(0.5, 0.0, 0.0), None, None);
    let piece = world.split_edge(edge, 0.5, middle).expect("an edge with vertices");
    assert_valid(&world, body, 0);
    assert_eq!(world.edges().live(), 13);
    assert_eq!(world.lanes().live(), 26);
    let (e, p) = (world.edge(edge), world.edge(piece));
    assert_eq!((e.t0(), e.t1(), p.t0(), p.t1()), (0.0, 0.5, 0.5, 1.0));
    assert_eq!(e.end().map(|v| v.id()), Some(middle));
    assert_eq!(p.start().map(|v| v.id()), Some(middle));
    assert_eq!(world.vertex(middle).edges().count(), 2);
    for lane in p.lanes() {
        let neighbour = match lane.direction() {
            Direction::Along => lane.previous(),
            Direction::Against => lane.next(),
        };
        assert_eq!(
            neighbour.edge().id(),
            edge,
            "the piece lies next to the edge in its loop"
        );
    }
}

#[test]
fn a_vertex_that_splits_an_edge_between_two_faces_carries_no_shape_and_a_corner_does() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let edge = world.body(body).edges().next().expect("edges").id();
    let corner = world.edge(edge).start().expect("a vertex").id();
    // A corner of the cube: three edges, three faces.
    assert!(!world.vertex(corner).carries_no_shape());
    let middle = world.add_vertex(Vec3::new(0.5, 0.0, 0.0), None, None);
    // A vertex without edges is no point of a run.
    assert!(!world.vertex(middle).carries_no_shape());
    world.split_edge(edge, 0.5, middle);
    // Two pieces of one edge between the same two faces.
    assert!(world.vertex(middle).carries_no_shape());
    assert!(!world.vertex(corner).carries_no_shape());
    // A ring split at a vertex is one closed edge there: the vertex is no point between two edges.
    let mut world = World::new();
    let body = cylinder(&mut world);
    let ring = world.body(body).edges().next().expect("edges").id();
    let v = world.add_vertex(Vec3::new(0.0, 1.0, 0.0), None, None);
    world.split_edge(ring, 1.0, v);
    assert!(!world.vertex(v).carries_no_shape());
}

#[test]
fn splitting_a_ring_edge_closes_it_at_the_vertex() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let ring = world.body(body).edges().next().expect("edges").id();
    let v = world.add_vertex(Vec3::new(0.0, 1.0, 0.0), None, None);
    assert_eq!(world.split_edge(ring, 1.0, v), None);
    let e = world.edge(ring);
    assert_eq!((e.t0(), e.t1()), (1.0, 1.0 + TAU));
    assert_eq!(e.start().map(|v| v.id()), Some(v));
    assert_eq!(e.end().map(|v| v.id()), Some(v));
    assert_eq!(world.vertex(v).edges().count(), 1, "a closed edge is listed once");
    assert_valid(&world, body, 0);
}

#[test]
fn an_edge_is_closed_where_it_starts_and_ends_at_one_vertex_and_a_ring_is_not() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let ring = world.body(body).edges().next().expect("edges").id();
    assert!(!world.edge(ring).is_closed(), "a ring has no vertex");
    let curve = world.edge(ring).curve().clone();
    let (a, b) = (
        world.add_vertex(Vec3::new(1.0, 0.0, 0.0), None, None),
        world.add_vertex(Vec3::new(-1.0, 0.0, 0.0), None, None),
    );
    let half = world.add_edge(curve, 0.0, TAU / 2.0, Some(a), Some(b), None, None);
    assert!(!world.edge(half).is_closed(), "two vertices");
    let v = world.add_vertex(Vec3::new(0.0, 1.0, 0.0), None, None);
    world.split_edge(ring, 1.0, v);
    assert!(world.edge(ring).is_closed(), "the ring split at a vertex");
}

#[test]
fn a_ring_on_a_circle_repeats_over_its_range_one_on_a_line_does_not() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let ring = world.body(body).edges().next().expect("edges").id();
    assert!(world.edge(ring).is_ring());
    assert!(world.edge(ring).repeats_over_range(), "a circle over a full turn");
    // The same circle over half a turn repeats after a full one, not after its range.
    let curve = world.edge(ring).curve().clone();
    let half = world.add_edge(curve, 0.0, TAU / 2.0, None, None, None, None);
    assert!(!world.edge(half).repeats_over_range());
    // A line does not repeat at all: a ring on it would have a seam.
    let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let open = world.add_edge(line, 0.0, 1.0, None, None, None, None);
    assert!(!world.edge(open).repeats_over_range());
}

#[test]
fn an_edge_is_analytic_where_its_curve_and_the_curves_of_all_its_lanes_are() {
    // An edge of a cube: a line with lines on two planes. A ring of a cylinder: a circle with its curves on the
    // cylinder and the cap.
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let side = world.body(body).edges().next().expect("edges").id();
    assert!(world.edge(side).is_analytic());
    let mut round = World::new();
    let cylinder_body = cylinder(&mut round);
    let ring = round.body(cylinder_body).edges().next().expect("edges").id();
    assert!(round.edge(ring).is_analytic());
    // The spline of the wall, a NURBS over a line in the parameter plane; the seam of the wall, a line in space and in
    // the parameter plane.
    let mut wall = World::new();
    let seam = wall_around_a_closed_spline(&mut wall);
    let spline = wall
        .edges()
        .iter()
        .map(|(e, _)| e)
        .find(|&e| e != seam && matches!(wall.edge(e).curve(), Curve::Nurbs(_)))
        .expect("a rim on the spline");
    assert!(!wall.edge(spline).is_analytic(), "its curve is a NURBS");
    assert!(wall.edge(seam).is_analytic());
    // The edge of the cube with the curve of one lane as a NURBS: the line is no longer all that is stored of it.
    let lane = world.edge(side).lanes().next().expect("a lane");
    let (id, (t0, t1)) = (lane.id(), (world.edge(side).t0(), world.edge(side).t1()));
    let ends = [lane.pcurve().eval(t0), lane.pcurve().eval(t1)];
    let knots = KnotVector::new(1, vec![t0, t0, t1, t1], false).expect("one span");
    let data = NurbsCurve2::new(Arc::new(knots), ends.to_vec(), Vec::new()).expect("a segment");
    world.lane_mut(id).set_pcurve(PCurve::Nurbs2(Arc::new(data)));
    assert!(!world.edge(side).is_analytic(), "the curve of a lane is a NURBS");
}

#[test]
fn a_split_at_an_end_or_at_its_own_vertex_is_a_bug() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let edge = world.body(body).edges().next().expect("edges").id();
    let start = world.edge(edge).start().expect("a vertex").id();
    let mut at_end = world.clone();
    let v = at_end.add_vertex(Vec3::X, None, None);
    let payload = Bug::guard(move || at_end.split_edge(edge, 1.0, v)).expect_err("t at the end");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    let payload = Bug::guard(move || world.split_edge(edge, 0.5, start)).expect_err("its own vertex");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
}

/// The diagonal of the top of a cube from corner 4 to corner 7, created without lanes.
fn diagonal(world: &mut World, body: BodyId) -> (EdgeId, VertexId, VertexId) {
    let at = |world: &World, p: Vec3| {
        world
            .body(body)
            .vertices()
            .find(|v| v.point() == p)
            .expect("a corner")
            .id()
    };
    let (a, b) = (at(world, corner(4)), at(world, corner(7)));
    let line = Curve::Line(Line::new(
        corner(4),
        (corner(7) - corner(4)).normalized().expect("not zero"),
    ));
    let length = corner(4).dist(corner(7));
    (world.add_edge(line, 0.0, length, Some(a), Some(b), None, None), a, b)
}

#[test]
fn all_uses_of_an_edge_can_move_together_without_losing_the_edge() {
    for reverse in [false, true] {
        let mut world = World::new();
        let body = cube(&mut world, 1);
        let top = face_at_height(&world, body, 1.0);
        let lanes: Vec<_> = world.face(top).lanes().collect();
        let edge = lanes[0].edge().id();
        let other = lanes[0].partner().expect("a closed cube");
        // The first run wraps. The second keeps the adjacent Lane on its
        // Edge. Both uses of the edge at position zero are given up at once.
        let mut runs = vec![
            LoopReroute {
                face: top,
                from: lanes[3].id(),
                to: lanes[0].id(),
                path: vec![lanes[3].spec(), lanes[0].spec()],
            },
            LoopReroute {
                face: top,
                from: lanes[1].id(),
                to: lanes[1].id(),
                path: vec![lanes[1].spec()],
            },
            LoopReroute {
                face: other.face().id(),
                from: other.id(),
                to: other.id(),
                path: vec![other.spec()],
            },
        ];
        let unchanged = lanes[2].id();
        let expected = [1, 2, 3, 0].map(|i| lanes[i].spec());
        if reverse {
            runs.reverse();
        }
        world
            .try_reroute_loops(runs, &Default::default())
            .expect("one use in each direction");
        assert_eq!(world.face(top).lanes().map(|l| l.spec()).collect::<Vec<_>>(), expected);
        assert_eq!(world.lane(unchanged).face().id(), top);
        assert_eq!(world.edge(edge).lanes().count(), 2);
        assert_valid(&world, body, 0);
    }
}

#[test]
fn a_rim_is_available_to_a_new_use_only_when_its_previous_use_goes() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let cap = world
        .body(body)
        .faces()
        .find(|f| f.name() == &name(4))
        .expect("the top cap");
    let l = cap.lanes().next().expect("a rim");
    let (cap, old, edge) = (cap.id(), l.id(), l.edge().id());
    let other = l.partner().expect("a shared rim");
    let (mantle, across) = (other.face().id(), other.id());
    let run = LoopReroute {
        face: cap,
        from: old,
        to: old,
        path: vec![l.spec().reversed()],
    };
    let remaining = LoopReroute {
        face: mantle,
        from: across,
        to: across,
        path: vec![other.spec()],
    };
    for plans in [vec![run.clone()], vec![remaining, run.clone()]] {
        assert_eq!(
            world.try_reroute_loops(plans, &Default::default()),
            Err(OccupiedLane { face: cap, edge })
        );
        assert_eq!(world.lane(old).partner().expect("unchanged").id(), across);
        assert_valid(&world, body, 0);
    }
    world
        .try_reroute_loops(vec![run], &[mantle].into())
        .expect("the other Face goes with its Lanes");
    assert!(world.faces().try_get(mantle).is_none());
    assert_eq!(world.edge(edge).lanes().count(), 1);
    assert_eq!(world.edge(edge).lanes().next().expect("a new rim").face().id(), cap);
}

#[test]
fn rerouting_a_loop_cuts_a_corner_off_and_back_on() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let top = face_at_height(&world, body, 1.0);
    let (diagonal, _, _) = diagonal(&mut world, body);
    let from = lane_from(&world, top, corner(4));
    let to = world.lane(from).next().id();
    let (e45, e57) = (world.lane(from).edge().id(), world.lane(to).edge().id());
    let spec = |edge, direction| LaneSpec {
        edge,
        direction,
        pcurve: pcurve(),
    };
    world.reroute_loop(top, from, to, vec![spec(diagonal, Direction::Along)]);
    let corners: Vec<Vec3> = world
        .face(top)
        .lanes()
        .map(|l| l.start_vertex().expect("a vertex").point())
        .collect();
    assert_eq!(corners, vec![corner(4), corner(7), corner(6)]);
    for edge in [e45, e57] {
        assert_eq!(
            world.edge(edge).lanes().count(),
            1,
            "the edges keep the lanes of their other faces"
        );
    }
    // Back: the diagonal loses its only lane and goes, its vertices stay with their other edges.
    let lane = lane_from(&world, top, corner(4));
    let along = |edge: EdgeId, from: Vec3| {
        let start = world.edge(edge).start().expect("a vertex").point();
        spec(
            edge,
            if start == from {
                Direction::Along
            } else {
                Direction::Against
            },
        )
    };
    let path = vec![along(e45, corner(4)), along(e57, corner(5))];
    world.reroute_loop(top, lane, lane, path);
    assert!(world.edges().try_get(diagonal).is_none());
    assert_valid(&world, body, 0);
}

#[test]
fn rerouting_puts_the_path_in_the_place_of_the_run() {
    // The run of the lanes at positions k and k + 1 of the top of a cube, replaced by the chord across their corner:
    // in the middle of the list the chord takes their place; over the end of the list it follows the kept lanes.
    for k in [1, 3] {
        let mut world = World::new();
        let body = cube(&mut world, 1);
        let top = face_at_height(&world, body, 1.0);
        let lanes: Vec<LaneId> = world.face(top).lanes().map(|l| l.id()).collect();
        let edges: Vec<EdgeId> = lanes.iter().map(|&l| world.lane(l).edge().id()).collect();
        let (from, to) = (lanes[k], lanes[(k + 1) % 4]);
        let start = world.lane(from).start_vertex().expect("a vertex");
        let end = world.lane(to).end_vertex().expect("a vertex");
        let (a, b, p, q) = (start.id(), end.id(), start.point(), end.point());
        let line = Curve::Line(Line::new(p, (q - p).normalized().expect("not zero")));
        let chord = world.add_edge(line, 0.0, p.dist(q), Some(a), Some(b), None, None);
        let path = vec![LaneSpec {
            edge: chord,
            direction: Direction::Along,
            pcurve: pcurve(),
        }];
        world.reroute_loop(top, from, to, path);
        let after: Vec<EdgeId> = world.face(top).edges().map(|e| e.id()).collect();
        let expected = if k == 1 {
            vec![edges[0], chord, edges[3]]
        } else {
            vec![edges[1], edges[2], chord]
        };
        assert_eq!(after, expected, "the run at {k}");
    }
}

#[test]
fn rerouting_a_whole_loop_replaces_it_by_a_closed_chain() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let cap = world
        .body(body)
        .faces()
        .find(|f| f.name() == &name(4))
        .expect("the top cap")
        .id();
    let lane = world.face(cap).lanes().next().expect("a lane");
    let (lane, rim) = (lane.id(), lane.edge().id());
    let frame = Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Z, Vec3::X).expect("not parallel");
    let smaller = world.add_edge(Curve::Circle(Circle::new(frame, 0.5)), 0.0, TAU, None, None, None, None);
    let ring = LaneSpec {
        edge: smaller,
        direction: Direction::Along,
        pcurve: pcurve(),
    };
    world.reroute_loop(cap, lane, lane, vec![ring.clone()]);
    assert_eq!(
        world.edge(rim).lanes().count(),
        1,
        "the rim keeps the lane of the mantle"
    );
    let lanes: Vec<EdgeId> = world.face(cap).edges().map(|e| e.id()).collect();
    assert_eq!(lanes, vec![smaller]);
    // A path that does not begin where the run does is a bug.
    let top = face_at_height_of_cube(&mut world);
    let from = world.face(top.0).lanes().next().expect("a lane").id();
    let payload = Bug::guard(move || {
        let mut world = world;
        world.reroute_loop(top.0, from, from, vec![ring]);
    })
    .expect_err("a ring for a run that is not the whole loop");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
}

/// The top of a new cube in `world`.
fn face_at_height_of_cube(world: &mut World) -> (FaceId, BodyId) {
    let body = cube_at(world, 7, Vec3::new(5.0, 0.0, 0.0));
    (face_at_height(world, body, 1.0), body)
}

#[test]
fn splitting_a_face_gives_the_new_face_the_side_left_of_the_path() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let top = face_at_height(&world, body, 1.0);
    let (edge, _, _) = diagonal(&mut world, body);
    let at_start = lane_from(&world, top, corner(4));
    let at_end = lane_from(&world, top, corner(7));
    let path = vec![LaneSpec {
        edge,
        direction: Direction::Along,
        pcurve: pcurve(),
    }];
    let new = world.split_face(top, at_start, at_end, path, &[]);
    assert_valid(&world, body, 0);
    assert_eq!(world.faces().live(), 7);
    let corners = |f: FaceId| -> Vec<Vec3> {
        world
            .face(f)
            .lanes()
            .map(|l| l.start_vertex().expect("a vertex").point())
            .collect()
    };
    // Corners 4, 5, 7, 6 counterclockwise from above: left of 4 → 7 lies corner 6.
    assert_eq!(corners(new), vec![corner(4), corner(7), corner(6)]);
    assert_eq!(corners(top), vec![corner(4), corner(5), corner(7)]);
    assert_eq!(world.face(new).name(), world.face(top).name());
    let e = world.edge(edge);
    assert_eq!(e.lanes().count(), 2);
}

/// A circle of radius 0.2 about the middle of the top of the cube, counterclockwise from above, as a ring edge.
fn ring_on_top(world: &mut World) -> EdgeId {
    let frame = Frame::new(Vec3::new(0.5, 0.5, 1.0), Vec3::Z, Vec3::X).expect("not parallel");
    world.add_edge(Curve::Circle(Circle::new(frame, 0.2)), 0.0, TAU, None, None, None, None)
}

#[test]
fn a_ring_cut_into_a_plane_separates_the_disk_left_of_it() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let top = face_at_height(&world, body, 1.0);
    let ring = ring_on_top(&mut world);
    let spec = LoopSpec {
        lanes: vec![LaneSpec {
            edge: ring,
            direction: Direction::Along,
            pcurve: pcurve(),
        }],
    };
    let disk = world.cut_ring(top, spec, &[]).expect("a ring in a plane separates");
    assert_valid(&world, body, 0);
    assert_eq!(world.face(disk).loops().count(), 1);
    assert_eq!(world.face(top).loops().count(), 2);
    let lanes: Vec<Direction> = world.edge(ring).lanes().map(|l| l.direction()).collect();
    assert_eq!(lanes, vec![Direction::Along, Direction::Against]);
    assert_eq!(world.edge(ring).lanes().next().map(|l| l.face().id()), Some(disk));
}

/// A whole torus (major radius 3, minor 1) as a solid of one face, with a meridian cut into it: one band whose two
/// loops are the meridian in both directions. Returns the body, the face and the meridian.
fn torus_with_meridian(world: &mut World) -> (BodyId, FaceId, EdgeId) {
    let body = world.add_body(BodyKind::Solid, name(1));
    let shell = world.add_shell(body);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let face = world.add_face(
        shell,
        Surface::Torus(Torus::new(frame, 3.0, 1.0)),
        Facing::Outward,
        name(2),
        None,
        vec![],
    );
    let meridian_frame = Frame::new(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
    let meridian = world.add_edge(
        Curve::Circle(Circle::new(meridian_frame, 1.0)),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let spec = LoopSpec {
        lanes: vec![LaneSpec {
            edge: meridian,
            direction: Direction::Along,
            pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(0.0, 1.0))),
        }],
    };
    assert_eq!(world.cut_ring(face, spec, &[]), None);
    (body, face, meridian)
}

#[test]
fn a_ring_closed_on_a_whole_torus_cuts_out_a_disc_of_genus_zero() {
    // A circle of radius 0.5 in the parameter plane about (1, 1): the face left of it is the disc, the rest the torus
    // with a hole; together the torus, of genus one.
    let mut world = World::new();
    let body = world.add_body(BodyKind::Solid, name(1));
    let shell = world.add_shell(body);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let torus = Surface::Torus(Torus::new(frame, 3.0, 1.0));
    let face = world.add_face(shell, torus.clone(), Facing::Outward, name(2), None, vec![]);
    let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, 1.0), Vec2::X, Vec2::Y), 0.5));
    let curve = Curve::Surface(Arc::new(SurfaceCurve::new(torus, circle.clone())));
    let ring = world.add_edge(curve, 0.0, TAU, None, None, None, None);
    let spec = LoopSpec {
        lanes: vec![LaneSpec {
            edge: ring,
            direction: Direction::Along,
            pcurve: circle,
        }],
    };
    let disc = world.cut_ring(face, spec, &[]).expect("a new face left of the ring");
    // Whether a loop bounds its face from outside is a decision of the geometry; here the construction gives it:
    // cut_ring puts the new face left of the ring, so the loop of the disc bounds it from outside, and the loop of the
    // rest, on the other side of the same ring, is a hole of the torus.
    assert_valid_by(&world, body, 1, |l| Some(l.face().id() == disc));
    // Left undecided, the genus is not decided either, at the first loop asked.
    let loops: Vec<LoopId> = [face, disc]
        .iter()
        .map(|&f| world.face(f).loops().next().expect("a loop").id())
        .collect();
    let shell = world.body(body).outer_shell().expect("a shell");
    assert!(
        matches!(shell.genus_by(|_| None), Err(GenusError::UndecidedLoop(l)) if loops.contains(&l)),
        "an undecided loop leaves the genus open"
    );
}

#[test]
fn a_winding_ring_on_a_whole_torus_leaves_one_band() {
    let mut world = World::new();
    let (body, face, _) = torus_with_meridian(&mut world);
    assert_eq!(world.face(face).loops().count(), 2);
    assert_valid(&world, body, 1);
}

/// The top of a cube with a hole cut into it (a ring of radius 0.2 about its middle, closed at its vertex at (0.3,
/// 0.5, 1)) and a bridge without lanes from corner 4 to that vertex. Returns the body, the top, the ring and the
/// bridge.
fn rim_and_hole(world: &mut World) -> (BodyId, FaceId, EdgeId, EdgeId) {
    let body = cube(world, 1);
    let top = face_at_height(world, body, 1.0);
    let ring = ring_on_top(world);
    let hole = world.add_vertex(Vec3::new(0.3, 0.5, 1.0), None, None);
    world.split_edge(ring, std::f64::consts::PI, hole);
    let spec = LoopSpec {
        lanes: vec![LaneSpec {
            edge: ring,
            direction: Direction::Against,
            pcurve: pcurve(),
        }],
    };
    assert_eq!(world.cut_ring(top, spec, &[]).map(|_| ()), Some(()));
    let rim = world
        .body(body)
        .vertices()
        .find(|v| v.point() == corner(4))
        .expect("a corner")
        .id();
    let line = Curve::Line(Line::new(
        corner(4),
        Vec3::new(0.3, -0.5, 0.0).normalized().expect("not zero"),
    ));
    let length = corner(4).dist(Vec3::new(0.3, 0.5, 1.0));
    let bridge = world.add_edge(line, 0.0, length, Some(rim), Some(hole), None, None);
    (body, top, ring, bridge)
}

/// Joins the rim of the top of [`rim_and_hole`] with its hole along the bridge.
fn join_rim_and_hole(world: &mut World, top: FaceId, ring: EdgeId, bridge: EdgeId) {
    // The ring ran clockwise into the top (against its curve), so the outside of the disk is the top's side.
    let at_start = lane_from(world, top, corner(4));
    let at_end = world
        .face(top)
        .lanes()
        .find(|l| l.edge().id() == ring)
        .expect("the hole")
        .id();
    world.join_loops(
        top,
        at_start,
        at_end,
        vec![LaneSpec {
            edge: bridge,
            direction: Direction::Along,
            pcurve: pcurve(),
        }],
    );
}

#[test]
fn a_face_finds_a_loop_by_its_index_in_the_order_of_its_loops() {
    let mut world = World::new();
    let (_, top, _, _) = rim_and_hole(&mut world);
    let face = world.face(top);
    assert_eq!(face.loops().count(), 2);
    for index in 0..2 {
        assert_eq!(face.loop_at(index).id(), face.loops().nth(index).expect("a loop").id());
    }
    let first = face.loop_at(0).lanes().count();
    assert_ne!(
        first,
        face.loop_at(1).lanes().count(),
        "the rim and the hole are not alike"
    );
}

#[test]
#[should_panic(expected = "index out of bounds")]
fn a_loop_beyond_the_loops_of_a_face_is_a_bug() {
    let mut world = World::new();
    let (_, top, _, _) = rim_and_hole(&mut world);
    world.face(top).loop_at(2);
}

#[test]
fn joining_the_rim_with_a_hole_makes_one_loop_with_a_slit() {
    let mut world = World::new();
    let (body, top, ring, bridge) = rim_and_hole(&mut world);
    assert_eq!(world.face(top).loops().count(), 2);
    assert!(world.face(top).has_simple_boundary());
    join_rim_and_hole(&mut world, top, ring, bridge);
    assert!(!world.face(top).has_simple_boundary());
    assert_eq!(world.face(top).loops().count(), 1);
    assert_eq!(
        world.face(top).lanes().count(),
        7,
        "four sides, the hole and the slit twice"
    );
    let sides: Vec<FaceId> = world.edge(bridge).faces().map(|f| f.id()).collect();
    assert_eq!(sides, vec![top, top]);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let shell = world.body(body).outer_shell().expect("a shell");
    assert_eq!(shell.genus_by(no_loop_to_decide), Ok(0));
}

/// The top of a cube and an edge without lanes from its corner 4 to the vertex at `end` on it.
fn chain_into_top(world: &mut World, body: BodyId, end: VertexId) -> (FaceId, EdgeId) {
    let top = face_at_height(world, body, 1.0);
    let rim = world
        .body(body)
        .vertices()
        .find(|v| v.point() == corner(4))
        .expect("a corner")
        .id();
    let to = world.vertex(end).point();
    let line = Curve::Line(Line::new(corner(4), (to - corner(4)).normalized().expect("not zero")));
    let edge = world.add_edge(line, 0.0, corner(4).dist(to), Some(rim), Some(end), None, None);
    (top, edge)
}

#[test]
fn a_chain_ending_inside_the_face_becomes_a_slit_in_its_loop() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let inside = world.add_vertex(Vec3::new(0.5, 0.5, 1.0), None, None);
    let (top, slit) = chain_into_top(&mut world, body, inside);
    let at_start = lane_from(&world, top, corner(4));
    let sides_before: Vec<(EdgeId, Direction)> = world
        .face(top)
        .lanes()
        .map(|l| (l.edge().id(), l.direction()))
        .collect();
    world.insert_slit(
        top,
        at_start,
        vec![LaneSpec {
            edge: slit,
            direction: Direction::Along,
            pcurve: pcurve(),
        }],
    );
    assert_eq!(world.face(top).loops().count(), 1);
    let mut lanes: Vec<(EdgeId, Direction)> = world
        .face(top)
        .lanes()
        .map(|l| (l.edge().id(), l.direction()))
        .collect();
    let first = world
        .face(top)
        .lanes()
        .position(|l| l.id() == at_start)
        .expect("the lane at the start stays");
    lanes.rotate_left(first);
    let start = sides_before.iter().position(|&(e, _)| e == lanes[0].0).expect("a side");
    let mut sides = sides_before.clone();
    sides.rotate_left(start);
    sides.extend([(slit, Direction::Along), (slit, Direction::Against)]);
    assert_eq!(
        lanes, sides,
        "the loop from the lane at the start round, then the slit out and back"
    );
    let faces: Vec<FaceId> = world.edge(slit).faces().map(|f| f.id()).collect();
    assert_eq!(faces, vec![top, top]);
    assert_eq!(
        world.face(top).edges().filter(|e| e.id() == slit).count(),
        2,
        "a slit is the edge of two lanes of its face"
    );
    assert_valid(&world, body, 0);
}

/// A chain of edges without lanes through `points` on the top of a cube, as the lanes of a path along it.
fn chain_on_top(world: &mut World, points: &[Vec3]) -> (Vec<EdgeId>, Vec<LaneSpec>) {
    let vertices: Vec<VertexId> = points.iter().map(|&p| world.add_vertex(p, None, None)).collect();
    let edges: Vec<EdgeId> = vertices
        .windows(2)
        .zip(points.windows(2))
        .map(|(v, p)| {
            let line = Curve::Line(Line::new(p[0], (p[1] - p[0]).normalized().expect("not zero")));
            world.add_edge(line, 0.0, p[0].dist(p[1]), Some(v[0]), Some(v[1]), None, None)
        })
        .collect();
    let path = edges
        .iter()
        .map(|&edge| LaneSpec {
            edge,
            direction: Direction::Along,
            pcurve: pcurve(),
        })
        .collect();
    (edges, path)
}

#[test]
fn a_chain_inside_the_face_that_meets_no_loop_becomes_a_slit_in_a_loop_of_its_own() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let top = face_at_height(&world, body, 1.0);
    let rim = cycles(&world, top);
    let points = [
        Vec3::new(0.25, 0.25, 1.0),
        Vec3::new(0.5, 0.5, 1.0),
        Vec3::new(0.75, 0.5, 1.0),
    ];
    let (edges, path) = chain_on_top(&mut world, &points);
    world.insert_free_slit(top, path);
    assert_eq!(world.face(top).loops().count(), 2, "the rim and the slit");
    let mut loops = cycles(&world, top);
    // Out along both edges and back, read from where the cycles begin: the way back along the first edge.
    let slit = vec![(edges[0], false), (edges[0], true), (edges[1], true), (edges[1], false)];
    assert!(loops.contains(&slit), "the chain out and back: {loops:?}");
    loops.retain(|l| *l != slit);
    assert_eq!(loops, rim, "the rim stays as it was");
    for &edge in &edges {
        let faces: Vec<FaceId> = world.edge(edge).faces().map(|f| f.id()).collect();
        assert_eq!(faces, vec![top, top]);
        assert!(world.edge(edge).is_slit());
    }
    assert_valid(&world, body, 0);
    // Removing its edges from either end removes the loop again, and the vertices with it.
    world.remove_slit(edges[0]);
    assert_eq!(
        world.face(top).loops().count(),
        2,
        "the rest of the slit keeps its loop"
    );
    assert_valid(&world, body, 0);
    world.remove_slit(edges[1]);
    assert_eq!(cycles(&world, top), rim);
    assert_eq!(world.body(body).vertices().count(), 8);
    assert_valid(&world, body, 0);
}

#[test]
fn a_free_slit_that_meets_a_loop_or_closes_is_a_bug() {
    let inside = [Vec3::new(0.25, 0.25, 1.0), Vec3::new(0.5, 0.5, 1.0)];
    // From a corner of the top: a slit of the rim, not a loop of its own.
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let end = world.add_vertex(inside[1], None, None);
    let (top, edge) = chain_into_top(&mut world, body, end);
    let path = vec![LaneSpec {
        edge,
        direction: Direction::Along,
        pcurve: pcurve(),
    }];
    let payload = Bug::guard(move || world.insert_free_slit(top, path)).expect_err("it begins on the rim");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    // Out and back to its start over three edges: a ring.
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let top = face_at_height(&world, body, 1.0);
    let third = Vec3::new(0.75, 0.25, 1.0);
    let (edges, mut path) = chain_on_top(&mut world, &[inside[0], inside[1], third]);
    let (from, to) = (
        world.edge(edges[1]).end().expect("an end").id(),
        world.edge(edges[0]).start().expect("a start").id(),
    );
    let line = Curve::Line(Line::new(third, (inside[0] - third).normalized().expect("not zero")));
    let closing = world.add_edge(line, 0.0, third.dist(inside[0]), Some(from), Some(to), None, None);
    path.push(LaneSpec {
        edge: closing,
        direction: Direction::Along,
        pcurve: pcurve(),
    });
    let payload = Bug::guard(move || world.insert_free_slit(top, path)).expect_err("it closes");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    // No edge at all.
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let top = face_at_height(&world, body, 1.0);
    let payload = Bug::guard(move || world.insert_free_slit(top, Vec::new())).expect_err("no chain");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
}

#[test]
fn a_slit_that_ends_on_its_loop_is_a_bug() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let corner_7 = world
        .body(body)
        .vertices()
        .find(|v| v.point() == corner(7))
        .expect("a corner")
        .id();
    let (top, diagonal) = chain_into_top(&mut world, body, corner_7);
    let at_start = lane_from(&world, top, corner(4));
    let path = vec![LaneSpec {
        edge: diagonal,
        direction: Direction::Along,
        pcurve: pcurve(),
    }];
    let payload = Bug::guard(move || world.insert_slit(top, at_start, path)).expect_err("a split, not a slit");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
}

/// The loops of the face as cycles of (edge, direction), each turned to begin at its smallest edge, ordered: equal
/// for two faces with the same boundaries, wherever their loops begin.
fn cycles(world: &World, face: FaceId) -> Vec<Vec<(EdgeId, bool)>> {
    let mut cycles: Vec<Vec<(EdgeId, bool)>> = world
        .face(face)
        .loops()
        .map(|l| {
            let mut lanes: Vec<(EdgeId, bool)> = l
                .lanes()
                .map(|l| (l.edge().id(), l.direction() == Direction::Along))
                .collect();
            let first = (0..lanes.len()).min_by_key(|&i| lanes[i]).expect("a loop has lanes");
            lanes.rotate_left(first);
            lanes
        })
        .collect();
    cycles.sort();
    cycles
}

/// Inserts a chain from corner 4 of the top of the cube through `points` (on the top, the last inside it) as a slit
/// and returns its edges in order.
fn slit_into_top(world: &mut World, body: BodyId, at: LaneId, from: VertexId, points: &[Vec3]) -> Vec<EdgeId> {
    let top = face_at_height(world, body, 1.0);
    let mut start = from;
    let mut edges = Vec::new();
    for &p in points {
        let end = world.add_vertex(p, None, None);
        let a = world.vertex(start).point();
        let line = Curve::Line(Line::new(a, (p - a).normalized().expect("not zero")));
        edges.push(world.add_edge(line, 0.0, a.dist(p), Some(start), Some(end), None, None));
        start = end;
    }
    let path = edges
        .iter()
        .map(|&edge| LaneSpec {
            edge,
            direction: Direction::Along,
            pcurve: pcurve(),
        })
        .collect();
    world.insert_slit(top, at, path);
    edges
}

#[test]
fn only_an_edge_with_both_lanes_in_one_loop_is_a_slit() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let side = world.body(body).edges().next().expect("edges").id();
    assert!(!world.edge(side).is_slit(), "an edge between two faces");
    let inside = world.add_vertex(Vec3::new(0.5, 0.5, 1.0), None, None);
    let (top, edge) = chain_into_top(&mut world, body, inside);
    assert!(!world.edge(edge).is_slit(), "an edge without lanes");
    let at_start = lane_from(&world, top, corner(4));
    world.insert_slit(
        top,
        at_start,
        vec![LaneSpec {
            edge,
            direction: Direction::Along,
            pcurve: pcurve(),
        }],
    );
    assert!(world.edge(edge).is_slit(), "a chain that ends inside the face");
    let mut joined = World::new();
    let (_, top, ring, bridge) = rim_and_hole(&mut joined);
    join_rim_and_hole(&mut joined, top, ring, bridge);
    assert!(joined.edge(bridge).is_slit(), "a bridge from the rim to a hole");
    assert!(!joined.edge(ring).is_slit(), "the hole");
    let mut band = World::new();
    let (_, _, meridian) = torus_with_meridian(&mut band);
    assert!(
        !band.edge(meridian).is_slit(),
        "a ring with its lanes in the two loops of a band"
    );
    let mut wall = World::new();
    let seam = wall_around_a_closed_spline(&mut wall);
    assert!(
        !wall.edge(seam).is_slit(),
        "an edge with its lanes in one loop at two places of a face that meets itself along it"
    );
}

#[test]
fn an_edge_lies_at_two_places_only_where_one_surface_meets_itself_along_it() {
    let mut wall = World::new();
    let seam = wall_around_a_closed_spline(&mut wall);
    assert!(
        wall.edge(seam).lies_at_two_places(),
        "the line where the closed spline meets itself"
    );
    let rims: Vec<EdgeId> = wall.edges().iter().map(|(e, _)| e).filter(|&e| e != seam).collect();
    assert!(
        rims.iter().all(|&e| !wall.edge(e).lies_at_two_places()),
        "an edge with one lane"
    );
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let side = world.body(body).edges().next().expect("edges").id();
    assert!(!world.edge(side).lies_at_two_places(), "an edge between two planes");
    let inside = world.add_vertex(Vec3::new(0.5, 0.5, 1.0), None, None);
    let (top, edge) = chain_into_top(&mut world, body, inside);
    let at_start = lane_from(&world, top, corner(4));
    world.insert_slit(
        top,
        at_start,
        vec![LaneSpec {
            edge,
            direction: Direction::Along,
            pcurve: pcurve(),
        }],
    );
    assert!(
        !world.edge(edge).lies_at_two_places(),
        "a slit, at one place on both sides"
    );
}

/// A sheet of one face on the extrusion by 1 along z of a closed cubic spline about the unit square that is not
/// periodic: its one loop runs along the spline at z = 0 (u from 0 to 2), up the line where the spline closes at
/// u = 2, back along the spline at z = 1 and down the same line at u = 0. Returns the line, whose two lanes lie in
/// one loop at two places of the face.
fn wall_around_a_closed_spline(world: &mut World) -> EdgeId {
    let corners = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y, Vec3::ZERO];
    let spline = |lift: f64| {
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false).expect("two spans");
        let points = corners.iter().map(|&p| p + Vec3::Z * lift).collect();
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ))
    };
    let body = world.add_body(BodyKind::Sheet, name(1));
    let shell = world.add_shell(body);
    let (low, high) = (
        world.add_vertex(Vec3::ZERO, None, None),
        world.add_vertex(Vec3::Z, None, None),
    );
    let bottom = world.add_edge(spline(0.0), 0.0, 2.0, Some(low), Some(low), None, None);
    let top = world.add_edge(spline(1.0), 0.0, 2.0, Some(high), Some(high), None, None);
    let up = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    let seam = world.add_edge(up, 0.0, 1.0, Some(low), Some(high), None, None);
    let line = |origin: Vec2, direction: Vec2| PCurve::Line2(Line2::new(origin, direction));
    let lane = |edge, direction, pcurve| LaneSpec {
        edge,
        direction,
        pcurve,
    };
    let surface = ExtrusionSurface::new(spline(0.0), Vec3::Z);
    world.add_face(
        shell,
        Surface::Extrusion(Arc::new(surface)),
        Facing::Outward,
        name(2),
        None,
        vec![LoopSpec {
            lanes: vec![
                lane(bottom, Direction::Along, line(Vec2::ZERO, Vec2::X)),
                lane(seam, Direction::Along, line(Vec2::new(2.0, 0.0), Vec2::Y)),
                lane(top, Direction::Against, line(Vec2::Y, Vec2::X)),
                lane(seam, Direction::Against, line(Vec2::ZERO, Vec2::Y)),
            ],
        }],
    );
    seam
}

#[test]
fn removing_a_slit_that_ends_inside_the_face_removes_its_tip() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let top = face_at_height(&world, body, 1.0);
    let before = cycles(&world, top);
    let rim = world
        .lane(lane_from(&world, top, corner(4)))
        .start_vertex()
        .expect("a corner")
        .id();
    let at = lane_from(&world, top, corner(4));
    let slit = slit_into_top(&mut world, body, at, rim, &[Vec3::new(0.5, 0.5, 1.0)]);
    let tip = world.edge(slit[0]).end().expect("a vertex").id();
    world.remove_slit(slit[0]);
    assert_valid(&world, body, 0);
    assert_eq!(cycles(&world, top), before);
    assert!(world.edges().try_get(slit[0]).is_none());
    assert!(world.vertices().try_get(tip).is_none(), "the tip goes with the slit");
    assert!(world.vertices().try_get(rim).is_some(), "the corner keeps its edges");
    assert_eq!(
        (world.edges().live(), world.vertices().live(), world.lanes().live()),
        (12, 8, 24)
    );
}

#[test]
fn removing_a_bridge_leaves_the_rim_and_the_hole() {
    let mut world = World::new();
    let (body, top, ring, bridge) = rim_and_hole(&mut world);
    let before = cycles(&world, top);
    join_rim_and_hole(&mut world, top, ring, bridge);
    let (rim, hole) = {
        let e = world.edge(bridge);
        (e.start().expect("a vertex").id(), e.end().expect("a vertex").id())
    };
    world.remove_slit(bridge);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(
        world
            .body(body)
            .outer_shell()
            .expect("a shell")
            .genus_by(no_loop_to_decide),
        Ok(0)
    );
    assert_eq!(cycles(&world, top), before, "two loops again, the rim and the hole");
    assert!(world.edges().try_get(bridge).is_none());
    assert!(
        world.vertices().try_get(rim).is_some() && world.vertices().try_get(hole).is_some(),
        "both ends lie on boundaries that stay"
    );
}

#[test]
fn a_tree_of_slits_is_removed_in_any_order_to_the_same_face() {
    // A chain from corner 4 to (0.3, 0.3) and on to (0.5, 0.5), and a branch from (0.3, 0.3) to (0.3, 0.6). Removed
    // tips first, every step is the special case of a slit ending inside the face; removed from the corner first,
    // the first step bridges the rim and the rest of the tree, which floats as a loop of its own and goes last as a
    // loop of one slit. Both give the top of the cube back.
    let build = || {
        let mut world = World::new();
        let body = cube(&mut world, 1);
        let top = face_at_height(&world, body, 1.0);
        let before = cycles(&world, top);
        let at = lane_from(&world, top, corner(4));
        let rim = world.lane(at).start_vertex().expect("a corner").id();
        let chain = slit_into_top(
            &mut world,
            body,
            at,
            rim,
            &[Vec3::new(0.3, 0.3, 1.0), Vec3::new(0.5, 0.5, 1.0)],
        );
        let fork = world.edge(chain[0]).end().expect("a vertex").id();
        let at_fork = world
            .face(top)
            .lanes()
            .find(|l| l.edge().id() == chain[1] && l.direction() == Direction::Along)
            .expect("the chain on")
            .id();
        let branch = slit_into_top(&mut world, body, at_fork, fork, &[Vec3::new(0.3, 0.6, 1.0)]);
        assert_valid(&world, body, 0);
        (world, body, top, before, [chain[0], chain[1], branch[0]])
    };
    for order in [[1, 2, 0], [2, 1, 0], [0, 1, 2], [0, 2, 1]] {
        let (mut world, body, top, before, edges) = build();
        for (step, i) in order.into_iter().enumerate() {
            assert!(world.edge(edges[i]).is_slit());
            world.remove_slit(edges[i]);
            assert_valid(&world, body, 0);
            if step == 0 {
                let floating = usize::from(i == 0);
                assert_eq!(
                    world.face(top).loops().count(),
                    1 + floating,
                    "a floating rest of the tree"
                );
            }
        }
        assert_eq!(cycles(&world, top), before, "removed in the order {order:?}");
        assert_eq!(
            (world.edges().live(), world.vertices().live(), world.loops().live()),
            (12, 8, 6)
        );
    }
}

#[test]
fn removing_an_edge_that_is_no_slit_is_a_bug() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let side = world.body(body).edges().next().expect("edges").id();
    let payload = Bug::guard(move || world.remove_slit(side)).expect_err("an edge between two faces");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    let mut band = World::new();
    let (_, _, meridian) = torus_with_meridian(&mut band);
    let payload = Bug::guard(move || band.remove_slit(meridian)).expect_err("a ring between two loops");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
}

/// Two unit cubes, the second moved along x by 1, joined along their common face into one body: the faces at x = 1
/// removed, the vertices and edges there merged, the faces of the second moved into the shell of the first. Returns
/// the first, which holds both.
fn joined_cubes(world: &mut World) -> BodyId {
    let a = cube(world, 1);
    let b = cube_at(world, 2, Vec3::X);
    let face_at = |world: &World, body: BodyId, x: f64| {
        world
            .body(body)
            .faces()
            .find(|f| f.lanes().all(|l| l.start_vertex().is_some_and(|v| v.point().x == x)))
            .expect("a face at that x")
            .id()
    };
    let (fa, fb) = (face_at(world, a, 1.0), face_at(world, b, 1.0));
    world.remove_face(fa);
    world.remove_face(fb);
    let vertices_at = |world: &World, body: BodyId| -> Vec<VertexId> {
        let mut v: Vec<(Vec3, VertexId)> = world
            .body(body)
            .vertices()
            .filter(|v| v.point().x == 1.0)
            .map(|v| (v.point(), v.id()))
            .collect();
        v.sort_by(|p, q| p.0.total_cmp(&q.0));
        v.into_iter().map(|(_, id)| id).collect()
    };
    let (va, vb) = (vertices_at(world, a), vertices_at(world, b));
    let edges_at = |world: &World, body: BodyId| -> Vec<EdgeId> {
        let mut e: Vec<(Vec3, Vec3, EdgeId)> = world
            .body(body)
            .edges()
            .filter(|e| e.vertices().all(|v| v.point().x == 1.0))
            .map(|e| (e.curve().eval(e.t0()), e.curve().eval(e.t1()), e.id()))
            .collect();
        e.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.total_cmp(&q.1)));
        e.into_iter().map(|(_, _, id)| id).collect()
    };
    let (ea, eb) = (edges_at(world, a), edges_at(world, b));
    assert_eq!((va.len(), ea.len()), (4, 4));
    for (&keep, &remove) in va.iter().zip(&vb) {
        world.merge_vertices(keep, remove, LINEAR_RESOLUTION);
    }
    for (&keep, &remove) in ea.iter().zip(&eb) {
        world.merge_edges(keep, remove, false, Vec::new(), LINEAR_RESOLUTION);
    }
    let shell = world.body(a).outer_shell().expect("a shell").id();
    let faces: Vec<FaceId> = world.body(b).faces().map(|f| f.id()).collect();
    for face in faces {
        world.move_face(face, shell);
    }
    world.remove_body(b);
    assert_eq!(world.regroup_shells(a), vec![shell]);
    a
}

#[test]
fn two_cubes_merged_along_a_common_face_become_one_closed_shell() {
    let mut world = World::new();
    let a = joined_cubes(&mut world);
    assert_valid(&world, a, 0);
    assert_eq!(
        (world.faces().live(), world.edges().live(), world.vertices().live()),
        (10, 20, 12)
    );
}

#[test]
fn merging_edges_with_different_ends_or_three_lanes_is_a_bug() {
    let mut world = World::new();
    let a = cube(&mut world, 1);
    let b = cube_at(&mut world, 2, Vec3::X);
    let edges: Vec<EdgeId> = world.body(a).edges().map(|e| e.id()).collect();
    let mut other = world.clone();
    let payload = Bug::guard(move || other.merge_edges(edges[0], edges[1], false, Vec::new(), LINEAR_RESOLUTION))
        .expect_err("different ends");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    // The edge of a along y at x = 1, z = 0 and the edge of b along y at its x = 0: both have two lanes.
    let along_y = |world: &World, body: BodyId| {
        world
            .body(body)
            .edges()
            .find(|e| e.vertices().all(|v| v.point().x == 1.0 && v.point().z == 0.0))
            .expect("the edge")
            .id()
    };
    let (ea, eb) = (along_y(&world, a), along_y(&world, b));
    let ends = |world: &World, e: EdgeId| {
        let e = world.edge(e);
        (e.start().expect("a vertex").id(), e.end().expect("a vertex").id())
    };
    let ((sa, ta), (sb, tb)) = (ends(&world, ea), ends(&world, eb));
    world.merge_vertices(sa, sb, LINEAR_RESOLUTION);
    world.merge_vertices(ta, tb, LINEAR_RESOLUTION);
    let payload =
        Bug::guard(move || world.merge_edges(ea, eb, false, Vec::new(), LINEAR_RESOLUTION)).expect_err("four lanes");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
}

#[test]
fn faces_around_a_vertex_form_one_fan_on_a_solid_and_two_where_cubes_touch_at_a_corner() {
    let mut world = World::new();
    let a = cube(&mut world, 1);
    let b = cube_at(&mut world, 2, Vec3::new(1.0, 1.0, 1.0));
    let tip = |world: &World, body: BodyId, at: Vec3| {
        world
            .body(body)
            .vertices()
            .find(|v| v.point() == at)
            .expect("a corner there")
            .id()
    };
    let shared = Vec3::new(1.0, 1.0, 1.0);
    let (va, vb) = (tip(&world, a, shared), tip(&world, b, shared));
    for v in world.body(a).vertices() {
        assert_eq!(v.fans(), 1, "every corner of a cube is a manifold vertex");
    }
    world.merge_vertices(va, vb, LINEAR_RESOLUTION);
    assert_eq!(world.vertex(va).fans(), 2, "two cubes touching at a corner");
    // Without a face the fan around a corner of it stays open, still one.
    let open = cube_at(&mut world, 3, Vec3::new(5.0, 0.0, 0.0));
    let face = world.body(open).faces().next().expect("faces").id();
    let corner = world
        .face(face)
        .lanes()
        .next()
        .expect("lanes")
        .start_vertex()
        .expect("vertex")
        .id();
    world.remove_face(face);
    assert_eq!(world.vertex(corner).fans(), 1);
}

#[test]
fn the_edges_at_a_vertex_fall_into_one_group_per_fan_in_the_order_of_their_ids() {
    let mut world = World::new();
    let a = cube(&mut world, 1);
    let b = cube_at(&mut world, 2, Vec3::new(1.0, 1.0, 1.0));
    let shared = Vec3::new(1.0, 1.0, 1.0);
    let (va, vb) = (vertex_at(&world, a, shared), vertex_at(&world, b, shared));
    let edges = |world: &World, v: VertexId| {
        let mut e: Vec<EdgeId> = world.vertex(v).edges().map(|e| e.id()).collect();
        e.sort_unstable();
        e
    };
    let (of_a, of_b) = (edges(&world, va), edges(&world, vb));
    assert_eq!(world.vertex(va).fan_edges(), vec![of_a.clone()]);
    world.merge_vertices(va, vb, LINEAR_RESOLUTION);
    assert_eq!(world.vertex(va).fan_edges(), vec![of_a, of_b]);
}

#[test]
fn separating_the_fans_of_two_cubes_touching_at_a_corner_gives_each_its_vertex_again() {
    let mut world = World::new();
    let a = cube(&mut world, 1);
    let b = cube_at(&mut world, 2, Vec3::new(1.0, 1.0, 1.0));
    let shared = Vec3::new(1.0, 1.0, 1.0);
    let (va, vb) = (vertex_at(&world, a, shared), vertex_at(&world, b, shared));
    let of_b: Vec<EdgeId> = world.vertex(vb).edges().map(|e| e.id()).collect();
    world.merge_vertices(va, vb, 2.0 * LINEAR_RESOLUTION);
    world.vertex_mut(va).set_name(name(7));
    let vertices = world.separate_fans(va);
    assert_eq!(vertices.len(), 2);
    assert_eq!(vertices[0], va, "the first fan keeps the vertex");
    let piece = world.vertex(vertices[1]);
    assert_eq!(piece.point(), shared);
    assert_eq!(piece.tol(), world.vertex(va).tol(), "the tolerance of the original");
    assert_eq!(piece.name(), Some(&name(7)), "a piece carries the name of the original");
    let mut moved: Vec<EdgeId> = piece.edges().map(|e| e.id()).collect();
    moved.sort_unstable();
    assert_eq!(moved, {
        let mut e = of_b.clone();
        e.sort_unstable();
        e
    });
    assert!(world.vertex(va).edges().all(|e| !of_b.contains(&e.id())));
    assert_valid(&world, a, 0);
    assert_valid(&world, b, 0);
    assert_eq!(world.vertices().live(), 16);
    // A manifold vertex keeps its edges.
    let corner = vertex_at(&world, a, Vec3::ZERO);
    assert_eq!(world.separate_fans(corner), vec![corner]);
    assert_eq!(world.vertex(corner).edges().count(), 3);
}

#[test]
fn a_detached_lane_gets_an_edge_of_its_own_and_merges_back() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let edge = world.body(body).edges().next().expect("edges").id();
    world.edge_mut(edge).set_name(name(5));
    world.edge_mut(edge).set_smooth(true);
    let lanes: Vec<LaneId> = world.edge(edge).lanes().map(|l| l.id()).collect();
    let pcurve = world.lane(lanes[1]).pcurve().clone();
    let position = world.lane(lanes[1]).position();
    let detached = world.detach_lane(lanes[1]);
    let (e, d) = (world.edge(edge), world.edge(detached));
    assert_eq!(e.lanes().map(|l| l.id()).collect::<Vec<_>>(), vec![lanes[0]]);
    assert_eq!(d.lanes().map(|l| l.id()).collect::<Vec<_>>(), vec![lanes[1]]);
    assert_eq!(
        (
            d.t0(),
            d.t1(),
            d.curve(),
            d.start().map(|v| v.id()),
            d.end().map(|v| v.id())
        ),
        (
            e.t0(),
            e.t1(),
            e.curve(),
            e.start().map(|v| v.id()),
            e.end().map(|v| v.id())
        )
    );
    assert_eq!((d.name(), d.is_smooth()), (Some(&name(5)), true));
    let lane = world.lane(lanes[1]);
    assert_eq!((lane.pcurve(), lane.position()), (&pcurve, position));
    assert!(e.vertices().all(|v| v.edges().any(|x| x.id() == detached)));
    assert_eq!(
        world.body(body).outer_shell().expect("a shell").closedness(),
        Closedness::Open
    );
    let mut other = world.clone();
    let payload = Bug::guard(move || other.detach_lane(lanes[0])).expect_err("an edge of one lane");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    world.merge_edges(edge, detached, false, Vec::new(), LINEAR_RESOLUTION);
    assert_valid(&world, body, 0);
    assert_eq!(world.edges().live(), 12);
}

#[test]
fn lanes_paired_across_two_cubes_touching_along_an_edge_join_them_and_paired_back_part_them() {
    // a and b touch along the line x = y = 1; their edges there run along z and are merged at both ends. Paired
    // across, each edge holds a face of a and a face of b: one shell, a sphere pinched along the line, with one fan at
    // each end. Paired back, the vertices at the ends have two fans each, and separated there the cubes part.
    let mut world = World::new();
    let a = cube(&mut world, 1);
    let b = cube_at(&mut world, 2, Vec3::new(1.0, 1.0, 0.0));
    let along_z = |world: &World, body: BodyId| {
        world
            .body(body)
            .edges()
            .find(|e| e.vertices().all(|v| v.point().x == 1.0 && v.point().y == 1.0))
            .expect("the edge")
            .id()
    };
    let (ea, eb) = (along_z(&world, a), along_z(&world, b));
    let ends = |world: &World, e: EdgeId| {
        let e = world.edge(e);
        (e.start().expect("a vertex").id(), e.end().expect("a vertex").id())
    };
    let ((sa, ta), (sb, tb)) = (ends(&world, ea), ends(&world, eb));
    world.merge_vertices(sa, sb, LINEAR_RESOLUTION);
    world.merge_vertices(ta, tb, LINEAR_RESOLUTION);
    let shell = world.body(a).outer_shell().expect("a shell").id();
    let faces: Vec<FaceId> = world.body(b).faces().map(|f| f.id()).collect();
    for face in faces {
        world.move_face(face, shell);
    }
    world.remove_body(b);
    // Pairs the first lane of `keep` with the lane of `other` that runs against it, and the rest with each other.
    let cross = |world: &mut World, keep: EdgeId, other: EdgeId| -> EdgeId {
        let lanes: Vec<LaneRef<'_>> = world.edge(keep).lanes().collect();
        let (first, second) = (lanes[0].direction(), lanes[1].id());
        let against = world
            .edge(other)
            .lanes()
            .find(|l| l.direction() != first)
            .expect("one lane each way")
            .id();
        let with = world
            .edge(other)
            .lanes()
            .map(|l| l.id())
            .find(|&l| l != against)
            .expect("two lanes");
        let kept_second = world.detach_lane(second);
        let other_second = world.detach_lane(with);
        world.merge_edges(keep, other, false, Vec::new(), LINEAR_RESOLUTION);
        world.merge_edges(kept_second, other_second, false, Vec::new(), LINEAR_RESOLUTION);
        kept_second
    };
    let eb = cross(&mut world, ea, eb);
    assert_eq!(world.regroup_shells(a).len(), 1, "joined across the line");
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!((world.vertex(sa).fans(), world.vertex(ta).fans()), (1, 1));
    let faces_of = |world: &World, e: EdgeId| -> Vec<FaceId> { world.edge(e).faces().map(|f| f.id()).collect() };
    let a_faces: Vec<FaceId> = faces_of(&world, ea);
    let eb = cross(&mut world, ea, eb);
    assert_eq!(faces_of(&world, ea)[0], a_faces[0]);
    assert_eq!((world.vertex(sa).fans(), world.vertex(ta).fans()), (2, 2));
    for v in [sa, ta] {
        assert_eq!(world.separate_fans(v).len(), 2);
    }
    let shells = world.regroup_shells(a);
    assert_eq!(shells.len(), 2, "parted");
    let b = world.add_body(BodyKind::Solid, name(2));
    world.move_shell(shells[1], b);
    assert_valid(&world, a, 0);
    assert_valid(&world, b, 0);
    assert_eq!(
        (world.vertices().live(), world.edges().live(), world.faces().live()),
        (16, 24, 12)
    );
    assert!(
        world
            .edge(ea)
            .vertices()
            .all(|v| !world.edge(eb).vertices().any(|w| w.id() == v.id()))
    );
}

/// The vertex of the body at `p`.
fn vertex_at(world: &World, body: BodyId, p: Vec3) -> VertexId {
    world
        .body(body)
        .vertices()
        .find(|v| v.point() == p)
        .expect("a vertex there")
        .id()
}

/// The top of a cube split along its diagonal from corner 4 to corner 7: returns the body, the top and the new face.
fn split_top(world: &mut World) -> (BodyId, FaceId, FaceId) {
    let body = cube(world, 1);
    let top = face_at_height(world, body, 1.0);
    let (edge, _, _) = diagonal(world, body);
    let at_start = lane_from(world, top, corner(4));
    let at_end = lane_from(world, top, corner(7));
    let path = vec![LaneSpec {
        edge,
        direction: Direction::Along,
        pcurve: pcurve(),
    }];
    let new = world.split_face(top, at_start, at_end, path, &[]);
    (body, top, new)
}

/// The top of a cube split into four triangles about its centre: the body, the centre, and the triangles in the
/// order of the top edges they stand on, from corner 4 to 5, 5 to 7, 7 to 6 and 6 to 4. Opposite ones touch only
/// at the centre.
fn fanned_top(world: &mut World) -> (BodyId, VertexId, [FaceId; 4]) {
    let (body, top, new) = split_top(world);
    let centre = (corner(4) + corner(7)) * 0.5;
    let middle = world.add_vertex(centre, None, None);
    let diagonal = world
        .face(top)
        .lanes()
        .map(|l| l.edge())
        .find(|e| e.faces().any(|f| f.id() == new))
        .expect("the two pieces share the diagonal")
        .id();
    world
        .split_edge(diagonal, corner(4).dist(centre), middle)
        .expect("an edge with vertices");
    let spoke = |world: &mut World, from: Vec3, to: Vec3| {
        let line = Curve::Line(Line::new(from, (to - from).normalized().expect("not zero")));
        let (a, b) = (vertex_at(world, body, from), vertex_at(world, body, to));
        LaneSpec {
            edge: world.add_edge(line, 0.0, from.dist(to), Some(a), Some(b), None, None),
            direction: Direction::Along,
            pcurve: pcurve(),
        }
    };
    let holds = |world: &World, face: FaceId, p: Vec3| {
        world
            .face(face)
            .lanes()
            .any(|l| l.start_vertex().is_some_and(|v| v.point() == p))
    };
    let (with_5, with_6) = if holds(world, top, corner(5)) {
        (top, new)
    } else {
        (new, top)
    };
    let path = vec![spoke(world, corner(5), centre)];
    let (from, to) = (lane_from(world, with_5, corner(5)), lane_from(world, with_5, centre));
    let beside_5 = world.split_face(with_5, from, to, path, &[]);
    let path = vec![spoke(world, centre, corner(6))];
    let (from, to) = (lane_from(world, with_6, centre), lane_from(world, with_6, corner(6)));
    let beside_6 = world.split_face(with_6, from, to, path, &[]);
    let on = |world: &World, a: Vec3, b: Vec3| {
        [with_5, beside_5, with_6, beside_6]
            .into_iter()
            .find(|&f| holds(world, f, a) && holds(world, f, b))
            .expect("a triangle on every edge of the top")
    };
    let triangles = [
        on(world, corner(4), corner(5)),
        on(world, corner(5), corner(7)),
        on(world, corner(7), corner(6)),
        on(world, corner(6), corner(4)),
    ];
    (body, middle, triangles)
}

#[test]
fn uniting_two_faces_at_a_vertex_splices_their_loops_and_cutting_the_pinch_away_leaves_one_face() {
    let mut world = World::new();
    let (body, middle, [front, right, back, left]) = fanned_top(&mut world);
    assert_valid(&world, body, 0);
    let centre = world.vertex(middle).point();
    assert!(world.face(front).has_simple_boundary());
    world.unite_faces_at(front, back, middle);
    assert!(!world.face(front).has_simple_boundary());
    // Two regions that meet in a point count as two faces: until the pinch is cut away the formula of the shell is
    // off by that one, and nothing else is.
    let findings = world.check_topology(CheckScope::Operation);
    assert!(
        matches!(
            findings.as_slice(),
            [CheckError::EulerPoincare { characteristic: 1, .. }]
        ),
        "{findings:?}"
    );
    assert!(world.faces().try_get(back).is_none());
    // One loop through the centre twice: the loop of the front triangle, with that of the back one where it passes
    // the centre.
    let corners = |world: &World| -> Vec<Vec3> {
        world
            .face(front)
            .lanes()
            .map(|l| l.start_vertex().expect("a vertex").point())
            .collect()
    };
    assert_eq!(world.face(front).loops().count(), 1);
    let around = corners(&world);
    let start = around.iter().position(|&p| p == corner(4)).expect("corner 4");
    let from_4: Vec<Vec3> = (0..around.len()).map(|i| around[(start + i) % around.len()]).collect();
    assert_eq!(from_4, vec![corner(4), corner(5), centre, corner(7), corner(6), centre]);
    // The triangle on the right goes, and the loop is rerouted past the centre along the top edge it stood on: one
    // connected face again, and the shell is closed.
    let edge = world
        .face(right)
        .lanes()
        .map(|l| l.edge())
        .find(|e| e.vertices().all(|v| v.id() != middle))
        .expect("the top edge of the triangle")
        .id();
    world.remove_face(right);
    let from = lane_from(&world, front, corner(5));
    let to = world.lane(from).next().id();
    let direction = if world.edge(edge).start().expect("a vertex").point() == corner(5) {
        Direction::Along
    } else {
        Direction::Against
    };
    let path = vec![LaneSpec {
        edge,
        direction,
        pcurve: pcurve(),
    }];
    world.reroute_loop(front, from, to, path);
    assert_valid(&world, body, 0);
    assert!(world.faces().try_get(left).is_some());
    assert_eq!(corners(&world).len(), 5);
}

#[test]
fn uniting_faces_that_share_an_edge_at_the_vertex_or_are_the_same_is_a_bug() {
    let mut world = World::new();
    let (_, middle, [front, right, _, _]) = fanned_top(&mut world);
    let mut same = world.clone();
    Bug::guard(move || same.unite_faces_at(front, front, middle)).expect_err("the same face");
    Bug::guard(move || world.unite_faces_at(front, right, middle)).expect_err("neighbours across an edge");
}

#[test]
fn merging_the_two_pieces_of_a_split_face_restores_it() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let before = cycles(&world, face_at_height(&world, body, 1.0));
    let mut world = World::new();
    let (body, top, new) = split_top(&mut world);
    let name = world.face(top).name().clone();
    let ends = world.merge_faces(top, new, Vec::new());
    assert_valid(&world, body, 0);
    assert!(world.faces().try_get(new).is_none());
    assert_eq!(
        (
            world.faces().live(),
            world.edges().live(),
            world.vertices().live(),
            world.lanes().live()
        ),
        (6, 12, 8, 24)
    );
    assert_eq!(cycles(&world, top).len(), 1);
    assert_eq!(cycles(&world, top)[0].len(), before[0].len());
    assert_eq!(world.face(top).name(), &name, "the pieces of one face keep its name");
    let mut corners = vec![vertex_at(&world, body, corner(4)), vertex_at(&world, body, corner(7))];
    corners.sort_unstable();
    assert_eq!(ends, corners, "the ends of the diagonal remain");
}

#[test]
fn merged_faces_get_the_merged_name_and_their_edges_keep_theirs() {
    let mut world = World::new();
    let (_, top, new) = split_top(&mut world);
    name_all(&mut world);
    world.face_mut(new).set_name(name(7));
    let rim: Vec<(EdgeId, Name)> = world
        .face(new)
        .lanes()
        .filter(|l| l.partner().is_some_and(|p| p.face().id() != top))
        .map(|l| (l.edge().id(), l.edge().name().expect("named").clone()))
        .collect();
    let merged = Name::merged(vec![world.face(top).name().clone(), name(7)]);
    world.merge_faces(top, new, Vec::new());
    assert_eq!(world.face(top).name(), &merged);
    for (edge, name) in rim {
        assert_eq!(world.edge(edge).name(), Some(&name));
    }
}

#[test]
fn merging_with_the_same_curves_given_equals_merging_without() {
    // The special case without curves in the parameter plane against the general case that gives every lane of the
    // removed face its own curve again.
    let mut special = World::new();
    let (body, top, new) = split_top(&mut special);
    let mut general = special.clone();
    let pcurves: Vec<PCurve> = general.face(new).lanes().map(|l| l.pcurve().clone()).collect();
    special.merge_faces(top, new, Vec::new());
    general.merge_faces(top, new, pcurves);
    assert_valid(&general, body, 0);
    assert_eq!(cycles(&special, top), cycles(&general, top));
    let curves = |world: &World| -> Vec<PCurve> { world.face(top).lanes().map(|l| l.pcurve().clone()).collect() };
    assert_eq!(curves(&special), curves(&general));
}

#[test]
fn merging_across_a_chain_of_two_edges_removes_the_vertex_between_them() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let top = face_at_height(&world, body, 1.0);
    let middle = world.add_vertex(Vec3::new(0.6, 0.4, 1.0), None, None);
    let (_, first) = chain_into_top(&mut world, body, middle);
    let seven = vertex_at(&world, body, corner(7));
    let line = Curve::Line(Line::new(
        Vec3::new(0.6, 0.4, 1.0),
        (corner(7) - Vec3::new(0.6, 0.4, 1.0)).normalized().expect("not zero"),
    ));
    let second = world.add_edge(
        line,
        0.0,
        corner(7).dist(Vec3::new(0.6, 0.4, 1.0)),
        Some(middle),
        Some(seven),
        None,
        None,
    );
    let at_start = lane_from(&world, top, corner(4));
    let at_end = lane_from(&world, top, corner(7));
    let path = [first, second]
        .into_iter()
        .map(|edge| LaneSpec {
            edge,
            direction: Direction::Along,
            pcurve: pcurve(),
        })
        .collect();
    let new = world.split_face(top, at_start, at_end, path, &[]);
    assert_valid(&world, body, 0);
    let ends = world.merge_faces(top, new, Vec::new());
    assert_valid(&world, body, 0);
    assert_eq!(
        (world.faces().live(), world.edges().live(), world.vertices().live()),
        (6, 12, 8)
    );
    assert!(world.vertices().try_get(middle).is_none(), "the tip of the slit goes");
    let mut corners = vec![vertex_at(&world, body, corner(4)), seven];
    corners.sort_unstable();
    assert_eq!(ends, corners);
}

#[test]
fn merging_two_halves_of_an_annulus_creates_the_hole() {
    // The top of the cube with a hole: a bridge from corner 4 to the hole joins the loops, a second from corner 7 to
    // the hole splits the top into two halves that share both bridges. Merging them joins the loops at the first
    // bridge and leaves the second as a slit from the rim to the hole, whose removal gives the rim and the hole back.
    let mut world = World::new();
    let (body, top, ring, bridge) = rim_and_hole(&mut world);
    let before = cycles(&world, top);
    join_rim_and_hole(&mut world, top, ring, bridge);
    let hole = world.edge(bridge).end().expect("a vertex").id();
    let seven = vertex_at(&world, body, corner(7));
    let to = world.vertex(hole).point();
    let line = Curve::Line(Line::new(corner(7), (to - corner(7)).normalized().expect("not zero")));
    let second = world.add_edge(line, 0.0, corner(7).dist(to), Some(seven), Some(hole), None, None);
    let at_start = lane_from(&world, top, corner(7));
    let at_end = world
        .face(top)
        .lanes()
        .find(|l| l.edge().id() == ring)
        .expect("the hole")
        .id();
    let path = vec![LaneSpec {
        edge: second,
        direction: Direction::Along,
        pcurve: pcurve(),
    }];
    let half = world.split_face(top, at_start, at_end, path, &[]);
    assert_valid(&world, body, 0);
    assert_eq!(world.face(top).loops().count() + world.face(half).loops().count(), 2);
    world.merge_faces(top, half, Vec::new());
    assert_valid(&world, body, 0);
    assert_eq!(cycles(&world, top), before, "the rim and the hole");
    assert!(world.edges().try_get(bridge).is_none() && world.edges().try_get(second).is_none());
    assert!(world.vertices().try_get(hole).is_some(), "the hole keeps its vertex");
}

#[test]
fn merging_two_bands_of_a_cylinder_across_a_ring_leaves_the_mantle() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("a mantle")
        .id();
    let before = cycles(&world, mantle);
    let frame = Frame::new(Vec3::new(0.0, 0.0, 0.5), Vec3::Z, Vec3::X).expect("not parallel");
    let ring = world.add_edge(Curve::Circle(Circle::new(frame, 1.0)), 0.0, TAU, None, None, None, None);
    let spec = LoopSpec {
        lanes: vec![LaneSpec {
            edge: ring,
            direction: Direction::Along,
            pcurve: PCurve::Line2(Line2::new(Vec2::new(0.0, 0.5), Vec2::new(1.0, 0.0))),
        }],
    };
    let bottom = world
        .face(mantle)
        .loops()
        .find(|l| l.lanes().any(|lane| lane.direction() == Direction::Along))
        .expect("the bottom ring")
        .id();
    let band = world
        .cut_ring(mantle, spec, &[bottom])
        .expect("a ring separates a cylinder");
    assert_valid(&world, body, 0);
    assert_eq!(world.merge_faces(mantle, band, Vec::new()), Vec::<VertexId>::new());
    assert_valid(&world, body, 0);
    assert_eq!(cycles(&world, mantle), before);
    assert_eq!((world.faces().live(), world.edges().live()), (3, 2));
}

#[test]
fn merging_two_halves_of_a_mantle_bridges_its_rims_and_their_arcs_merge_into_closed_edges() {
    // The mantle of the cylinder cut along two lines at u = 0 and u = π into two halves, its rings split there into
    // arcs. Merging joins the halves at the first line and removes the second as a bridge between the rims; at u = π
    // each rim is left with two arcs of one circle, which merge into a closed edge at u = 0.
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("a mantle")
        .id();
    let rings: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    let at = |world: &mut World, ring: EdgeId, z: f64| {
        let zero = world.add_vertex(Vec3::new(1.0, 0.0, z), None, None);
        let half = world.add_vertex(Vec3::new(-1.0, 0.0, z), None, None);
        assert_eq!(world.split_edge(ring, 0.0, zero), None);
        let arc = world
            .split_edge(ring, std::f64::consts::PI, half)
            .expect("a closed edge");
        (zero, half, arc)
    };
    let (b0, bh, bottom_arc) = at(&mut world, rings[0], 0.0);
    let (t0, th, _) = at(&mut world, rings[1], 1.0);
    let line = |world: &mut World, from: VertexId, to: VertexId| {
        let (a, b) = (world.vertex(from).point(), world.vertex(to).point());
        world.add_edge(
            Curve::Line(Line::new(a, Vec3::Z)),
            0.0,
            a.dist(b),
            Some(from),
            Some(to),
            None,
            None,
        )
    };
    let starting = |world: &World, v: VertexId| {
        world
            .face(mantle)
            .lanes()
            .find(|l| l.start_vertex().map(|x| x.id()) == Some(v) && l.edge().curve().period().is_some())
            .expect("an arc starts there")
            .id()
    };
    let first = line(&mut world, b0, t0);
    let (from, to) = (starting(&world, b0), starting(&world, t0));
    let spec = |edge| {
        vec![LaneSpec {
            edge,
            direction: Direction::Along,
            pcurve: pcurve(),
        }]
    };
    world.join_loops(mantle, from, to, spec(first));
    let second = line(&mut world, bh, th);
    let (from, to) = (starting(&world, bh), starting(&world, th));
    let half = world.split_face(mantle, from, to, spec(second), &[]);
    assert_valid(&world, body, 0);
    let ends = world.merge_faces(mantle, half, Vec::new());
    assert_valid(&world, body, 0);
    assert_eq!(world.face(mantle).loops().count(), 2, "both rims");
    let mut corners = vec![b0, bh, t0, th];
    corners.sort_unstable();
    assert_eq!(ends, corners);
    assert_eq!((world.edges().live(), world.vertices().live()), (4, 4));
    for v in [bh, th] {
        let keep = world
            .vertex(v)
            .edges()
            .find(|e| e.end().map(|x| x.id()) == Some(v))
            .expect("the arc ending there")
            .id();
        world.merge_edges_at(v, keep, TAU, Vec::new(), LINEAR_RESOLUTION);
    }
    assert_valid(&world, body, 0);
    assert_eq!((world.edges().live(), world.vertices().live()), (2, 2));
    let rim = world.edge(rings[0]);
    assert_eq!((rim.t0(), rim.t1()), (0.0, TAU));
    assert_eq!(rim.start().map(|v| v.id()), Some(b0));
    assert_eq!(rim.end().map(|v| v.id()), Some(b0), "a closed edge at u = 0");
    assert!(world.edges().try_get(bottom_arc).is_none());
    for ring in rings {
        world.make_ring(ring);
        assert!(world.edge(ring).is_ring());
    }
    assert_valid(&world, body, 0);
    assert_eq!((world.edges().live(), world.vertices().live()), (2, 0));
    assert!(world.vertices().try_get(b0).is_none() && world.vertices().try_get(t0).is_none());
}

#[test]
fn only_a_closed_edge_alone_at_its_vertex_becomes_a_ring() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let edge = world.body(body).edges().next().expect("edges").id();
    let mut open = world.clone();
    let payload = Bug::guard(move || open.make_ring(edge)).expect_err("an edge between two vertices");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    let mut joined = World::new();
    let (_, top, ring, bridge) = rim_and_hole(&mut joined);
    join_rim_and_hole(&mut joined, top, ring, bridge);
    let payload = Bug::guard(move || joined.make_ring(ring)).expect_err("a closed edge with a bridge at its vertex");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
}

#[test]
fn merging_two_tubes_of_a_torus_across_both_meridians_leaves_a_torus_without_loops() {
    let mut world = World::new();
    let (body, face, _) = torus_with_meridian(&mut world);
    let frame = Frame::new(Vec3::new(-3.0, 0.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
    let meridian = world.add_edge(Curve::Circle(Circle::new(frame, 1.0)), 0.0, TAU, None, None, None, None);
    let spec = LoopSpec {
        lanes: vec![LaneSpec {
            edge: meridian,
            direction: Direction::Along,
            pcurve: PCurve::Line2(Line2::new(Vec2::new(std::f64::consts::PI, 0.0), Vec2::new(0.0, 1.0))),
        }],
    };
    let one = world.face(face).loops().next().expect("a loop").id();
    let tube = world
        .cut_ring(face, spec, &[one])
        .expect("the second meridian separates");
    assert_valid(&world, body, 1);
    world.merge_faces(face, tube, Vec::new());
    assert_valid(&world, body, 1);
    assert_eq!(world.face(face).loops().count(), 0);
    assert_eq!(
        (world.faces().live(), world.edges().live(), world.loops().live()),
        (1, 0, 0)
    );
}

#[test]
fn two_joined_cubes_merge_into_a_box_of_six_faces() {
    // The general case of merging faces of different operands: after the cubes are joined, the top, bottom, front and
    // back of both lie next to each other across the edges at x = 1; merged, the vertices there keep two edges along
    // x each, which merge into the edges of the box.
    let mut world = World::new();
    let a = joined_cubes(&mut world);
    name_all(&mut world);
    let seam: Vec<EdgeId> = world
        .body(a)
        .edges()
        .filter(|e| e.vertices().all(|v| v.point().x == 1.0))
        .map(|e| e.id())
        .collect();
    let mut ends = Vec::new();
    for e in seam {
        let faces: Vec<FaceId> = world.edge(e).faces().map(|f| f.id()).collect();
        ends.extend(world.merge_faces(faces[0].min(faces[1]), faces[0].max(faces[1]), Vec::new()));
    }
    assert_valid(&world, a, 0);
    assert_eq!(
        (world.faces().live(), world.edges().live(), world.vertices().live()),
        (6, 16, 12)
    );
    ends.sort_unstable();
    ends.dedup();
    assert_eq!(ends.len(), 4);
    for v in ends {
        assert_eq!(world.vertex(v).edges().count(), 2);
        let keep = world
            .vertex(v)
            .edges()
            .find(|e| e.end().map(|x| x.id()) == Some(v))
            .expect("the edge of the first cube ends at x = 1")
            .id();
        let names: Vec<Name> = world
            .vertex(v)
            .edges()
            .map(|e| e.name().expect("named").clone())
            .collect();
        world.merge_edges_at(v, keep, 2.0, Vec::new(), LINEAR_RESOLUTION);
        assert_eq!(world.edge(keep).name(), Some(&Name::merged(names)));
        assert_eq!((world.edge(keep).t0(), world.edge(keep).t1()), (0.0, 2.0));
        assert_eq!(world.edge(keep).end().map(|v| v.point().x), Some(2.0));
    }
    assert_valid(&world, a, 0);
    assert_eq!(
        (world.faces().live(), world.edges().live(), world.vertices().live()),
        (6, 12, 8)
    );
}

#[test]
fn edges_merged_along_a_curve_that_reaches_the_grown_range_are_the_edges_merged_with_that_curve() {
    // The edges along x of the two joined cubes, merged at their vertex at x = 1 as in the general case
    // (`merge_edges_at`) and along a curve given for the grown range: the same edge, range, names, ends and tolerance,
    // with the curve given. The curve is the line of the kept edge over [0, 2] as a NURBS curve, as the data of an
    // intersection joined with their continuation are.
    let mut world = World::new();
    let a = joined_cubes(&mut world);
    name_all(&mut world);
    let seam: Vec<EdgeId> = world
        .body(a)
        .edges()
        .filter(|e| e.vertices().all(|v| v.point().x == 1.0))
        .map(|e| e.id())
        .collect();
    let mut ends = Vec::new();
    for e in seam {
        let faces: Vec<FaceId> = world.edge(e).faces().map(|f| f.id()).collect();
        ends.extend(world.merge_faces(faces[0].min(faces[1]), faces[0].max(faces[1]), Vec::new()));
    }
    ends.sort_unstable();
    ends.dedup();
    for v in ends {
        let keep = world
            .vertex(v)
            .edges()
            .find(|e| e.end().map(|x| x.id()) == Some(v))
            .expect("the edge of the first cube ends at x = 1")
            .id();
        let (start, end) = {
            let curve = world.edge(keep).curve();
            (curve.eval(0.0), curve.eval(2.0))
        };
        let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 2.0, 2.0], false).expect("a line"));
        let along = Curve::Nurbs(Arc::new(
            NurbsCurve::new(knots, vec![start, end], Vec::new()).expect("a regular line"),
        ));
        let mut general = world.clone();
        general.merge_edges_at(v, keep, 2.0, Vec::new(), LINEAR_RESOLUTION);
        world.merge_edges_at_along(v, keep, 2.0, along.clone(), Vec::new(), LINEAR_RESOLUTION);
        let (g, w) = (general.edge(keep), world.edge(keep));
        assert_eq!(w.curve(), &along);
        assert_ne!(g.curve(), &along, "the general case keeps the curve of the kept edge");
        assert_eq!((w.t0(), w.t1()), (g.t0(), g.t1()));
        assert_eq!(w.name(), g.name());
        assert_eq!(w.tolerance(), g.tolerance());
        assert_eq!(
            w.vertices().map(|x| x.id()).collect::<Vec<_>>(),
            g.vertices().map(|x| x.id()).collect::<Vec<_>>()
        );
        assert_eq!(w.start().map(|x| x.point()), Some(start));
        assert_eq!(w.end().map(|x| x.point()), Some(end));
    }
    assert_valid(&world, a, 0);
    assert_eq!(
        (world.faces().live(), world.edges().live(), world.vertices().live()),
        (6, 12, 8)
    );
}

#[test]
fn preconditions_of_merging_faces_and_edges_are_bugs() {
    let mut world = World::new();
    let (body, top, new) = split_top(&mut world);
    let bottom = face_at_height(&world, body, 0.0);
    let expect_bug = |world: &World, call: fn(&mut World, FaceId, FaceId, FaceId), why: &str| {
        let mut w = world.clone();
        let payload = Bug::guard(move || call(&mut w, top, new, bottom)).expect_err(why);
        assert_eq!(payload.kind, BugKind::LocalInvariant, "{why}");
    };
    expect_bug(
        &world,
        |w, top, _, _| drop(w.merge_faces(top, top, Vec::new())),
        "itself",
    );
    expect_bug(
        &world,
        |w, top, _, bottom| drop(w.merge_faces(top, bottom, Vec::new())),
        "no shared edge",
    );
    expect_bug(
        &world,
        |w, top, new, _| drop(w.merge_faces(top, new, vec![pcurve()])),
        "one curve for three lanes",
    );
    expect_bug(
        &world,
        |w, top, new, _| {
            let moved = Plane::new(Frame::new(Vec3::Z, Vec3::Z, Vec3::X).expect("not parallel"));
            w.face_mut(new).set_surface(Surface::Plane(moved));
            drop(w.merge_faces(top, new, Vec::new()));
        },
        "another surface without curves",
    );
    let mut other = World::new();
    let one = cube(&mut other, 1);
    let two = cube_at(&mut other, 2, Vec3::X);
    let (fa, fb) = (face_at_height(&other, one, 1.0), face_at_height(&other, two, 1.0));
    let payload = Bug::guard(move || other.merge_faces(fa, fb, Vec::new())).expect_err("two shells");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    let corner_vertex = vertex_at(&world, body, corner(0));
    let edge = world.vertex(corner_vertex).edges().next().expect("edges").id();
    let mut three = world.clone();
    let payload = Bug::guard(move || three.merge_edges_at(corner_vertex, edge, 2.0, Vec::new(), LINEAR_RESOLUTION))
        .expect_err("three edges at a corner");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
    let mut joined = World::new();
    let a = joined_cubes(&mut joined);
    let seam: Vec<EdgeId> = joined
        .body(a)
        .edges()
        .filter(|e| e.vertices().all(|v| v.point().x == 1.0))
        .map(|e| e.id())
        .collect();
    let mut ends = Vec::new();
    for e in seam {
        let faces: Vec<FaceId> = joined.edge(e).faces().map(|f| f.id()).collect();
        ends.extend(joined.merge_faces(faces[0].min(faces[1]), faces[0].max(faces[1]), Vec::new()));
    }
    let v = ends[0];
    let keep = joined
        .vertex(v)
        .edges()
        .find(|e| e.end().map(|x| x.id()) == Some(v))
        .expect("an edge ending there")
        .id();
    let payload = Bug::guard(move || joined.merge_edges_at(v, keep, 0.5, Vec::new(), LINEAR_RESOLUTION))
        .expect_err("a parameter inside the range");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
}

#[test]
fn an_edge_leaves_each_of_its_vertices_along_its_curve_away_from_it() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let edge = world.body(body).edges().next().expect("a cube has edges");
    let (start, end) = (edge.start().expect("a vertex").id(), edge.end().expect("a vertex").id());
    let (t, d) = edge.leaving(start);
    assert_eq!(t, edge.t0());
    assert_eq!(d, edge.curve().derivative(edge.t0()));
    let (t, d) = edge.leaving(end);
    assert_eq!(t, edge.t1());
    assert_eq!(d, -edge.curve().derivative(edge.t1()));
    // By its ends, the same.
    assert_eq!(edge.leaving_end(false), edge.leaving(start));
    assert_eq!(edge.leaving_end(true), edge.leaving(end));
    assert_eq!(edge.ends(), [Some(start), Some(end)]);
}

#[test]
fn a_closed_edge_with_one_vertex_leaves_it_along_its_curve_at_both_ends() {
    // A ring split at one place: a closed edge whose start and end are one vertex. By the vertex the start counts; by
    // its ends, each leaves the vertex away from itself, the end against the tangent at t1.
    let mut world = World::new();
    let rim = ring_on_top(&mut world);
    let edge = world.edge(rim);
    assert_eq!(edge.ends(), [None, None]);
    let t = (edge.t0() + edge.t1()) / 2.0;
    let v = world.add_vertex(edge.curve().eval(t), None, None);
    world.split_edge(rim, t, v);
    let edge = world.edge(rim);
    assert_eq!(edge.ends(), [Some(v), Some(v)]);
    assert_eq!(edge.leaving(v), edge.leaving_end(false));
    let (t1, d) = edge.leaving_end(true);
    assert_eq!(t1, edge.t1());
    assert_eq!(d, -edge.curve().derivative(edge.t1()));
    // The curve goes on through the vertex: the start leaves it against the end.
    assert!(edge.leaving_end(false).1.coincides(-d, 1e-12));
}

/// A cone (radius 1 at v = 0, half angle π/4) as a face with one loop: the arc of the circle at v = 0 from u = 0 to
/// π, the generator at u = π down to the apex, and the generator at u = 0 back up, so that the third lane begins half
/// a turn from where the second ends, at the apex. The loop runs clockwise in the parameter plane, so the face is the
/// triangle facing inwards (the apex passed back from π to 0) and the rest of the cone, around the apex, facing
/// outwards (the apex passed on from π to 2π). `shift` moves the curve of the second lane in the parameter plane.
/// Returns the face.
fn cone_triangle(world: &mut World, shift: Vec2, facing: Facing) -> FaceId {
    let body = world.add_body(BodyKind::Solid, name(1));
    let shell = world.add_shell(body);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let cone = Cone::new(frame, 1.0, FRAC_PI_4);
    let apex_v = cone.apex_v();
    let surface = Surface::Cone(cone);
    let (a, b, apex) = (surface.eval(0.0, 0.0), surface.eval(PI, 0.0), surface.eval(0.0, apex_v));
    let [va, vb, vapex] = [a, b, apex].map(|p| world.add_vertex(p, None, None));
    let arc = world.add_edge(
        Curve::Circle(Circle::new(frame, 1.0)),
        0.0,
        PI,
        Some(va),
        Some(vb),
        None,
        None,
    );
    let mut line = |from: Vec3, to: Vec3, s: VertexId, e: VertexId| {
        let direction = (to - from).normalized().expect("apart");
        world.add_edge(
            Curve::Line(Line::new(from, direction)),
            0.0,
            from.dist(to),
            Some(s),
            Some(e),
            None,
            None,
        )
    };
    let down = line(b, apex, vb, vapex);
    let up = line(apex, a, vapex, va);
    // Along a generator v changes as fast as the length of the line: from v = 0 down to the apex and back.
    let generator = |u: f64, from: f64, sign: f64| PCurve::Line2(Line2::new(Vec2::new(u, from), Vec2::new(0.0, sign)));
    let lanes = vec![
        LaneSpec {
            edge: arc,
            direction: Direction::Along,
            pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
        },
        LaneSpec {
            edge: down,
            direction: Direction::Along,
            pcurve: generator(PI + shift.x, shift.y, -1.0),
        },
        LaneSpec {
            edge: up,
            direction: Direction::Along,
            pcurve: generator(0.0, apex_v, 1.0),
        },
    ];
    world.add_face(shell, surface, facing, name(2), None, vec![LoopSpec { lanes }])
}

#[test]
fn a_loop_is_aligned_where_its_curves_form_a_chain_and_anywhere_along_a_pole() {
    let mut world = World::new();
    let triangle = cone_triangle(&mut world, Vec2::ZERO, Facing::Inward);
    let at_apex = world.face(triangle).loops().next().expect("a loop");
    assert!(at_apex.is_aligned(), "the jump of half a turn back lies at the apex");
    assert_eq!(at_apex.winding(), (0, 0));
    // The rest of the cone lies on the other side of the same curves: around the apex, the jump runs the other way.
    let rest = cone_triangle(&mut world, Vec2::ZERO, Facing::Outward);
    let around = world.face(rest).loops().next().expect("a loop");
    assert!(
        !around.is_aligned(),
        "the jump back at the apex leaves the rest of the cone on the right"
    );
    // The winding takes the move along the apex with the face on its side, on over the other half turn: once around.
    assert_eq!(
        around.winding(),
        (1, 0),
        "a band around the apex in the parameter plane"
    );
    world.check_aligned(triangle);
    let body = cube(&mut world, 3);
    let top = face_at_height(&world, body, 1.0);
    assert!(
        world.face(top).loops().all(|l| l.is_aligned()),
        "a plane has no periods"
    );
}

#[test]
fn a_loop_whose_lane_lies_a_period_off_is_not_aligned_and_a_bug_to_check() {
    let mut world = World::new();
    let triangle = cone_triangle(&mut world, Vec2::new(TAU, 0.0), Facing::Inward);
    let shifted = world.face(triangle).loops().next().expect("a loop");
    assert!(
        !shifted.is_aligned(),
        "the second lane begins a turn from where the first ends"
    );
    assert_eq!(
        shifted.winding(),
        (0, 0),
        "from the moves of its lanes and along the apex the loop does not show it"
    );
    let payload = Bug::guard(move || world.check_aligned(triangle)).expect_err("a lane a period off");
    assert_eq!(payload.kind, BugKind::LocalInvariant);
}

/// A sphere of radius 1 about the origin as a face with one loop of two meridians between its poles, as a cut through
/// its axis leaves it: up the meridian at u = `up` from the south pole to the north pole, then down the one at
/// u = `down`. Returns the face, facing `facing`.
fn sphere_between_meridians(world: &mut World, up: f64, down: f64, facing: Facing) -> FaceId {
    let body = world.add_body(BodyKind::Solid, name(1));
    let shell = world.add_shell(body);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let surface = Surface::Sphere(Sphere::new(frame, 1.0));
    let (south, north) = (surface.eval(0.0, -PI / 2.0), surface.eval(0.0, PI / 2.0));
    let [vs, vn] = [south, north].map(|p| world.add_vertex(p, None, None));
    let mut meridian = |u: f64| {
        let out = surface.eval(u, 0.0);
        let plane = Frame::new(Vec3::ZERO, out.cross(Vec3::Z), out).expect("not parallel");
        world.add_edge(
            Curve::Circle(Circle::new(plane, 1.0)),
            -PI / 2.0,
            PI / 2.0,
            Some(vs),
            Some(vn),
            None,
            None,
        )
    };
    let (a, b) = (meridian(up), meridian(down));
    let lanes = vec![
        LaneSpec {
            edge: a,
            direction: Direction::Along,
            pcurve: PCurve::Line2(Line2::new(Vec2::new(up, 0.0), Vec2::new(0.0, 1.0))),
        },
        LaneSpec {
            edge: b,
            direction: Direction::Against,
            pcurve: PCurve::Line2(Line2::new(Vec2::new(down, 0.0), Vec2::new(0.0, 1.0))),
        },
    ];
    world.add_face(shell, surface, facing, name(2), None, vec![LoopSpec { lanes }])
}

#[test]
fn a_vertex_lies_on_a_pole_where_a_lane_at_it_ends_at_a_pole_of_its_surface() {
    // The two meridians of a hemisphere meet at both poles of the sphere; a vertex that splits one of them at the
    // equator lies on no pole.
    let mut world = World::new();
    let face = sphere_between_meridians(&mut world, 1.5 * PI, 0.5 * PI, Facing::Outward);
    let meridian = world
        .face(face)
        .loops()
        .next()
        .expect("a loop")
        .lanes()
        .next()
        .expect("a lane")
        .edge()
        .id();
    let (south, north) = {
        let e = world.edge(meridian);
        (e.start().expect("a vertex").id(), e.end().expect("a vertex").id())
    };
    assert!(world.vertex(south).lies_on_a_pole() && world.vertex(north).lies_on_a_pole());
    let equator = world.add_vertex(Vec3::new(0.0, -1.0, 0.0), None, None);
    world.split_edge(meridian, 0.0, equator);
    assert!(!world.vertex(equator).lies_on_a_pole());
    assert!(world.vertex(south).lies_on_a_pole() && world.vertex(north).lies_on_a_pole());
}

#[test]
fn a_loop_runs_along_a_pole_with_its_face_on_its_side_and_so_does_not_wind_around_it() {
    // Two meridians half a turn apart bound a hemisphere. Facing outwards, the face lies left of the meridian up at
    // 3π/2, at u < 3π/2: the loop runs back along the north pole to the meridian down at π/2, aligned so, and
    // forward along the south pole back to the start, which closes the chain without a turn. The difference of the
    // ends of the chain was half a turn, which rounding made one. The same curves facing inwards bound the other
    // hemisphere and run along the poles the other way, down at 5π/2. Planned loops give the same windings.
    let up = 1.5 * PI;
    for (facing, aligned, other) in [(Facing::Outward, up - PI, up + PI), (Facing::Inward, up + PI, up - PI)] {
        let mut world = World::new();
        for (down, is_aligned) in [(aligned, true), (other, false), (aligned + 2.0 * TAU, false)] {
            let face = sphere_between_meridians(&mut world, up, down, facing);
            let l = world.face(face).loops().next().expect("a loop");
            assert_eq!(l.is_aligned(), is_aligned, "{facing:?} down at {down}");
            assert_eq!(l.winding(), (0, 0), "{facing:?} down at {down}");
            let spec = LoopSpec {
                lanes: l.lanes().map(|lane| lane.spec()).collect(),
            };
            assert_eq!(spec.winding(&world, world.face(face).surface(), facing), (0, 0));
        }
    }
}

#[test]
fn a_ring_whose_curve_on_a_face_does_not_repeat_has_a_seam() {
    // The rim of the cylinder over a full turn of its circle, its curve on the mantle the line along u: both repeat.
    // The same curve on the mantle as a clamped NURBS from u = 0 to 2π runs on along its tangent beyond its knots,
    // which a split of the ring across 2π would use: the ring has a seam at the start of its range.
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = world.body(body).faces().next().expect("the mantle");
    let lane = mantle.lanes().next().expect("a lane");
    let (lane, ring) = (lane.id(), lane.edge().id());
    assert!(world.edge(ring).repeats_over_range());
    let start = world.lane(lane).pcurve().eval(0.0);
    let knots = pm_geometry::KnotVector::new(1, vec![0.0, 0.0, TAU, TAU], false).expect("clamped knots");
    let clamped = pm_geometry::Nurbs::new(Arc::new(knots), vec![start, start + Vec2::new(TAU, 0.0)], Vec::new())
        .expect("a clamped line");
    world.lane_mut(lane).set_pcurve(PCurve::Nurbs2(Arc::new(clamped)));
    assert!(!world.edge(ring).repeats_over_range());
    let errors = world.check_topology(CheckScope::Operation);
    assert!(errors.contains(&CheckError::SeamedRing { edge: ring }), "{errors:?}");
}

#[test]
fn a_vertex_without_edges_can_be_removed() {
    let mut world = World::new();
    let v = world.add_vertex(Vec3::ZERO, None, None);
    world.remove_bare_vertex(v);
    assert!(world.vertices().try_get(v).is_none());
}

#[test]
fn edges_join_into_chains_at_their_vertices_in_the_order_given() {
    let mut world = World::new();
    let p = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (2.0, 1.0), (5.0, 5.0), (6.0, 5.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let v: Vec<VertexId> = p.iter().map(|&q| world.add_vertex(q, None, None)).collect();
    let segment = |world: &mut World, a: usize, b: usize, tol: Option<f64>| {
        let line = Curve::Line(Line::new(p[a], (p[b] - p[a]).normalized().expect("apart")));
        world.add_edge(line, 0.0, p[a].dist(p[b]), Some(v[a]), Some(v[b]), tol, None)
    };
    let first = segment(&mut world, 1, 0, None);
    let second = segment(&mut world, 1, 2, Some(1e-5));
    let third = segment(&mut world, 3, 2, None);
    let far = segment(&mut world, 4, 5, None);
    let ring = world.add_edge(
        Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            1.0,
        )),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let chains = world
        .edge_chains(&[first, far, second, third, ring])
        .expect("no branch");
    assert_eq!(chains.len(), 3);
    assert_eq!(chains[0].edges, vec![first, second, third]);
    let reversed: Vec<bool> = chains[0].chain.pieces().iter().map(|piece| piece.reversed).collect();
    assert_eq!(reversed, vec![true, false, true], "from the free end of the first edge");
    assert!(chains[0].chain.pieces()[0].start().dist(p[0]) < 1e-12);
    assert_eq!(chains[0].tol, 1e-5, "the largest tolerance of its edges");
    assert_eq!(chains[1].edges, vec![far]);
    assert_eq!(chains[1].tol, LINEAR_RESOLUTION);
    assert!(chains[2].chain.is_closed(), "a ring edge on its own");
    let branch = segment(&mut world, 1, 4, None);
    assert_eq!(
        world.edge_chains(&[first, second, branch]).map(|_| ()),
        Err(pm_geometry::ChainBranch { items: vec![0, 1, 2] })
    );
}

/// A cylinder of radius 1 and height 1 about z as a solid with the geometry of every face: the mantle between its two
/// rings, the bottom on the plane z = 0 seen from below and the top on the plane z = 1.
fn solid_cylinder(world: &mut World, n: u32) -> BodyId {
    let body = world.add_body(BodyKind::Solid, name(n));
    let shell = world.add_shell(body);
    let frame = |z: f64| Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    let ring = |world: &mut World, z: f64| {
        let circle = Curve::Circle(Circle::new(frame(z), 1.0));
        world.add_edge(circle, 0.0, TAU, None, None, None, None)
    };
    let (bottom, top) = (ring(world, 0.0), ring(world, 1.0));
    let rim = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)));
    let disc = || {
        PCurve::Circle2(Circle2::new(
            Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)),
            1.0,
        ))
    };
    let lane = |edge, direction, pcurve| LoopSpec {
        lanes: vec![LaneSpec {
            edge,
            direction,
            pcurve,
        }],
    };
    world.add_face(
        shell,
        Surface::Cylinder(Cylinder::new(frame(0.0), 1.0)),
        Facing::Outward,
        name(10 * n + 1),
        None,
        vec![
            lane(bottom, Direction::Along, rim(0.0)),
            lane(top, Direction::Against, rim(1.0)),
        ],
    );
    world.add_face(
        shell,
        Surface::Plane(Plane::new(frame(0.0))),
        Facing::Inward,
        name(10 * n + 2),
        None,
        vec![lane(bottom, Direction::Against, disc())],
    );
    world.add_face(
        shell,
        Surface::Plane(Plane::new(frame(1.0))),
        Facing::Outward,
        name(10 * n + 3),
        None,
        vec![lane(top, Direction::Along, disc())],
    );
    body
}

/// What a body is in space, read at fixed parameters: per face a point of its surface and its normal out of the
/// material where its first lane starts, per edge the point at its start, per vertex its point.
fn shape(world: &World, body: BodyId) -> (Vec<(Vec3, Vec3)>, Vec<Vec3>, Vec<Vec3>) {
    let faces = world
        .body(body)
        .faces()
        .map(|face| {
            let lane = face.lanes().next().expect("a lane");
            let uv = lane.pcurve().eval(lane.edge().t0());
            let outward = match face.facing() {
                Facing::Outward => 1.0,
                Facing::Inward => -1.0,
            };
            (
                face.surface().eval(uv.x, uv.y),
                face.surface().normal(uv.x, uv.y) * outward,
            )
        })
        .collect();
    let edges = world.body(body).edges().map(|e| e.curve().eval(e.t0())).collect();
    let vertices = world.body(body).vertices().map(|v| v.point()).collect();
    (faces, edges, vertices)
}

/// Asserts that `after` is the image of `before` under `t`: points as points, the normals out of the material as
/// directions.
fn assert_image(
    before: &(Vec<(Vec3, Vec3)>, Vec<Vec3>, Vec<Vec3>),
    after: &(Vec<(Vec3, Vec3)>, Vec<Vec3>, Vec<Vec3>),
    t: &pm_numerics::Transform,
) {
    let near = |a: Vec3, b: Vec3| a.dist(b) < 1e-12 * (1.0 + b.length());
    assert_eq!(before.0.len(), after.0.len());
    for ((p, n), (q, m)) in before.0.iter().zip(&after.0) {
        assert!(near(*q, t.apply_point(*p)), "a point of a face: {q:?} for {p:?}");
        assert!(
            near(*m, t.apply_direction(*n)),
            "the normal out of the material: {m:?} for {n:?}"
        );
    }
    for (points, images) in [(&before.1, &after.1), (&before.2, &after.2)] {
        assert_eq!(points.len(), images.len());
        for (p, q) in points.iter().zip(images) {
            assert!(
                near(*q, t.apply_point(*p)),
                "a point of an edge or a vertex: {q:?} for {p:?}"
            );
        }
    }
}

/// The edge and the direction of every lane of every loop of the faces of `body`, in their order.
fn lanes_of(world: &World, body: BodyId) -> Vec<Vec<(EdgeId, Direction)>> {
    world
        .body(body)
        .faces()
        .flat_map(|f| f.loops())
        .map(|l| l.lanes().map(|x| (x.edge().id(), x.direction())).collect())
        .collect()
}

#[test]
fn a_rotation_moves_a_body_and_keeps_its_orientation() {
    let mut world = World::new();
    let body = solid_cylinder(&mut world, 1);
    let other = solid_cylinder(&mut world, 2);
    name_all(&mut world);
    let untouched = shape(&world, other);
    let before = shape(&world, body);
    let (lanes, facing) = (lanes_of(&world, body), facings(&world, body));
    let names: Vec<Name> = world.body(body).faces().map(|f| f.name().clone()).collect();
    let t = pm_numerics::Transform::from_rotation(Vec3::new(1.0, -2.0, 0.5), 0.7)
        .then(&pm_numerics::Transform::from_translation(Vec3::new(3.0, -1.0, 2.0)));
    world
        .transform_body(body, &t)
        .expect("a rigid motion has an image of every body");
    assert_image(&before, &shape(&world, body), &t);
    assert_eq!(lanes_of(&world, body), lanes, "the loops run as before");
    assert_eq!(facings(&world, body), facing);
    assert_eq!(
        world.body(body).faces().map(|f| f.name().clone()).collect::<Vec<_>>(),
        names
    );
    assert_eq!(shape(&world, other), untouched, "another body stays where it is");
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
}

/// The facing of every face of `body`, in the order of their IDs.
fn facings(world: &World, body: BodyId) -> Vec<Facing> {
    world.body(body).faces().map(|f| f.facing()).collect()
}

#[test]
fn a_reflection_moves_a_body_and_reverses_every_face() {
    let mut world = World::new();
    let body = solid_cylinder(&mut world, 1);
    name_all(&mut world);
    let before = shape(&world, body);
    let (lanes, facing) = (lanes_of(&world, body), facings(&world, body));
    // A mirror plane in no special position: it cuts the cylinder at an angle.
    let t = pm_numerics::Transform::from_reflection(Vec3::new(0.2, 0.1, 0.4), Vec3::new(1.0, 2.0, -0.5));
    world
        .transform_body(body, &t)
        .expect("a rigid motion has an image of every body");
    // The points are the images and the normals still point out of the material, although every surface kept its
    // parametrization and with it turned its own normal around.
    assert_image(&before, &shape(&world, body), &t);
    let reversed: Vec<Vec<(EdgeId, Direction)>> = lanes
        .iter()
        .map(|l| l.iter().rev().map(|&(e, d)| (e, d.reversed())).collect())
        .collect();
    assert_eq!(lanes_of(&world, body), reversed);
    let flipped: Vec<Facing> = facing.iter().map(|f| f.reversed()).collect();
    assert_eq!(facings(&world, body), flipped);
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
    // Mirrored again, the body is back: the special case of the motion that is the identity.
    world
        .transform_body(body, &t)
        .expect("a rigid motion has an image of every body");
    assert_image(&before, &shape(&world, body), &pm_numerics::Transform::IDENTITY);
    assert_eq!(lanes_of(&world, body), lanes);
    assert_eq!(facings(&world, body), facing);
}

#[test]
fn a_reflection_exchanges_the_offsets_of_a_chamfer_and_the_faces_of_its_edge_and_keeps_a_round() {
    use pm_geometry::{BlendSection, Law};
    let mut world = World::new();
    let body = solid_cylinder(&mut world, 1);
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let chamfer = Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0)));
    let round = Arc::new(BlendSection::circular(Law::Constant(3.0)));
    world.face_mut(faces[0]).set_blend(Some(BlendKind::Section(
        chamfer.clone(),
        Some(Arc::new(BlendEdge::new(name(1), name(2), BlendCall::UNKNOWN))),
    )));
    world
        .face_mut(faces[1])
        .set_blend(Some(BlendKind::Section(round.clone(), None)));
    world.face_mut(faces[2]).set_blend(Some(BlendKind::Corner));
    let offsets = |world: &World, f: FaceId| match world.face(f).blend() {
        Some(BlendKind::Section(section, _)) => section.constant_offsets(),
        _ => None,
    };
    // The faces of its edge go with the sides.
    let left = |world: &World| match world.face(faces[0]).blend() {
        Some(BlendKind::Section(_, Some(edge))) => edge.face(BlendSide::Left).clone(),
        other => panic!("a record, got {other:?}"),
    };
    // A rotation keeps left and right.
    world
        .transform_body(body, &pm_numerics::Transform::from_rotation(Vec3::X, 1.0))
        .expect("a rigid motion has an image of every body");
    assert_eq!(offsets(&world, faces[0]), Some([1.0, 2.0]));
    assert_eq!(left(&world), name(1));
    world
        .transform_body(body, &pm_numerics::Transform::from_reflection(Vec3::ZERO, Vec3::X))
        .expect("a rigid motion has an image of every body");
    assert_eq!(offsets(&world, faces[0]), Some([2.0, 1.0]));
    assert_eq!(left(&world), name(2));
    let Some(BlendKind::Section(kept, _)) = world.face(faces[1]).blend() else {
        panic!("the round stays a round");
    };
    assert!(
        Arc::ptr_eq(kept, &round),
        "a circle has no sides: the shared section stays"
    );
    assert_eq!(world.face(faces[2]).blend(), Some(&BlendKind::Corner));
    // Mirrored again, the offsets are back.
    world
        .transform_body(body, &pm_numerics::Transform::from_reflection(Vec3::ZERO, Vec3::Y))
        .expect("a rigid motion has an image of every body");
    assert_eq!(offsets(&world, faces[0]), Some([1.0, 2.0]));
}

#[test]
fn a_reflection_of_a_body_is_its_rotation_mirrored_in_a_plane_of_the_axes() {
    // The general case against the special one: the reflection in an oblique plane through the origin is the
    // reflection in the plane x = 0 between a rotation that turns the normal onto x and that rotation back.
    let normal = Vec3::new(1.0, 1.0, 0.0);
    let turn = pm_numerics::Transform::from_rotation(Vec3::Z, -FRAC_PI_4);
    let direct = pm_numerics::Transform::from_reflection(Vec3::ZERO, normal);
    let mut world = World::new();
    let (a, b) = (solid_cylinder(&mut world, 1), solid_cylinder(&mut world, 2));
    world
        .transform_body(a, &direct)
        .expect("a rigid motion has an image of every body");
    world
        .transform_body(b, &turn)
        .expect("a rigid motion has an image of every body");
    world
        .transform_body(b, &pm_numerics::Transform::from_reflection(Vec3::ZERO, Vec3::X))
        .expect("a rigid motion has an image of every body");
    world
        .transform_body(b, &turn.inverse())
        .expect("a rigid motion has an image of every body");
    assert_image(&shape(&world, b), &shape(&world, a), &pm_numerics::Transform::IDENTITY);
    assert_eq!(facings(&world, a), facings(&world, b));
}

/// Per lane of `body`, in their order, the points of the curve in the parameter plane on the surface of its face at the
/// start, the middle and the end of its edge, with those parameters.
fn lane_points(world: &World, body: BodyId) -> Vec<(f64, Vec3)> {
    let mut out = Vec::new();
    for face in world.body(body).faces() {
        for lane in face.lanes() {
            let edge = lane.edge();
            for t in [edge.t0(), (edge.t0() + edge.t1()) / 2.0, edge.t1()] {
                out.push((t, lane.pcurve().eval_on(face.surface(), t)));
            }
        }
    }
    out
}

#[test]
fn a_scaling_scales_a_body_about_its_centre_and_its_inverse_brings_it_back() {
    let mut world = World::new();
    let (cylinder, block) = (solid_cylinder(&mut world, 1), cube(&mut world, 2));
    name_all(&mut world);
    let t = pm_numerics::Transform::from_scale_about(Vec3::new(0.5, -1.0, 2.0), 2.5)
        .then(&pm_numerics::Transform::from_rotation(Vec3::new(1.0, 2.0, 0.5), 0.4));
    for body in [cylinder, block] {
        let before = shape(&world, body);
        let lanes = lanes_of(&world, body);
        let lengths: Vec<f64> = world.body(body).edges().map(|e| e.t1() - e.t0()).collect();
        let on_faces = lane_points(&world, body);
        world
            .transform_body(body, &t)
            .expect("planes, a cylinder, lines and circles have images");
        assert_image(&before, &shape(&world, body), &t);
        assert_eq!(lanes_of(&world, body), lanes, "the loops run as before");
        // Every lane runs over the parameter of its edge, times its factor, onto the image of its old points.
        for ((at, p), (scaled_at, q)) in on_faces.iter().zip(lane_points(&world, body)) {
            let image = t.apply_point(*p);
            assert!(
                q.dist(image) < 1e-9 * (1.0 + image.length()),
                "{q:?} for {image:?} at {at} -> {scaled_at}"
            );
        }
        // A line's parameter is its length, which grows with the factor; a circle's is its angle, which stays.
        for (edge, before) in world.body(body).edges().zip(lengths) {
            let factor = if matches!(edge.curve(), Curve::Line(_)) {
                2.5
            } else {
                1.0
            };
            assert!(((edge.t1() - edge.t0()) - factor * before).abs() < 1e-12, "{before}");
        }
        assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
        world
            .transform_body(body, &t.inverse())
            .expect("planes, a cylinder, lines and circles have images");
        assert_image(&before, &shape(&world, body), &pm_numerics::Transform::IDENTITY);
    }
}

#[test]
fn a_scaling_scales_the_tolerances_and_fails_beyond_their_bound_with_the_body_unchanged() {
    let mut world = World::with_tolerance_bound(1e-3);
    let body = cube(&mut world, 1);
    name_all(&mut world);
    let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    world.edge_mut(edges[0]).set_tol(1e-4);
    world
        .transform_body(body, &pm_numerics::Transform::from_scale(4.0))
        .expect("a tolerance of 4e-4 stays within the bound");
    assert_eq!(world.edge(edges[0]).tol(), Some(4e-4));
    // An empty tolerance means the linear resolution, which a scaling by 4 makes four times as large.
    assert_eq!(world.edge(edges[1]).tol(), Some(4.0 * pm_numerics::LINEAR_RESOLUTION));
    let before = shape(&world, body);
    let error = world.transform_body(body, &pm_numerics::Transform::from_scale(4.0));
    assert_eq!(error, Err(ImageError::EdgeTolerance(edges[0])));
    assert_image(&before, &shape(&world, body), &pm_numerics::Transform::IDENTITY);
    // Scaled down, a tolerance at or below the resolution is empty again.
    world
        .transform_body(body, &pm_numerics::Transform::from_scale(0.25))
        .expect("tolerances shrink");
    assert_eq!(world.edge(edges[1]).tol(), None);
}

#[test]
fn a_cleared_name_leaves_an_edge_and_a_vertex_unnamed() {
    let mut world = World::new();
    let _ = cube(&mut world, 1);
    name_all(&mut world);
    let edge = world.edges().iter().next().expect("an edge").0;
    let vertex = world.vertices().iter().next().expect("a vertex").0;
    world.edge_mut(edge).clear_name();
    world.vertex_mut(vertex).clear_name();
    assert_eq!(world.edge(edge).name(), None);
    assert_eq!(world.vertex(vertex).name(), None);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(
        world.check_topology(CheckScope::Feature).len(),
        2,
        "both are reported unnamed"
    );
}

#[test]
fn stripping_a_face_keeps_its_edges_and_vertices_for_a_face_on_the_same_loops() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let face = world.body(body).faces().next().expect("faces").id();
    let edges: Vec<EdgeId> = world.face(face).edges().map(|e| e.id()).collect();
    let vertices: Vec<VertexId> = world
        .face(face)
        .lanes()
        .filter_map(|l| l.start_vertex().map(|v| v.id()))
        .collect();
    let (shell, surface, facing, name) = {
        let f = world.face(face);
        (f.shell().id(), f.surface().clone(), f.facing(), f.name().clone())
    };
    let loops: Vec<LoopSpec> = world
        .face(face)
        .loops()
        .map(|r#loop| LoopSpec {
            lanes: r#loop
                .lanes()
                .map(|l| LaneSpec {
                    edge: l.edge().id(),
                    direction: l.direction(),
                    pcurve: l.pcurve().clone(),
                })
                .collect(),
        })
        .collect();
    world.strip_face(face);
    assert!(world.faces().try_get(face).is_none(), "the face is gone");
    for &e in &edges {
        assert_eq!(
            world.edge(e).lanes().count(),
            1,
            "the edge {e:?} keeps the lane of its other face"
        );
    }
    for &v in &vertices {
        assert!(world.vertices().try_get(v).is_some(), "the vertex {v:?} stays");
    }
    // A face on the same loops takes its place, and the cube is whole again.
    world.add_face(shell, surface, facing, name, None, loops);
    assert_eq!(world.check_topology(CheckScope::Operation), Vec::new());
}

#[test]
fn a_copy_of_an_edge_is_the_same_edge_and_a_changed_one_is_not() {
    let mut world = World::new();
    let line = |from: Vec3| Curve::Line(Line::new(from, Vec3::X));
    let (a, b) = (Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0));
    let mut edge = |curve: Curve, t0: f64, t1: f64, ends: Option<(Vec3, Vec3)>| {
        let (start, end) = match ends {
            Some((p, q)) => (
                Some(world.add_vertex(p, None, None)),
                Some(world.add_vertex(q, None, None)),
            ),
            None => (None, None),
        };
        world.add_edge(curve, t0, t1, start, end, None, None)
    };
    let original = edge(line(a), 0.0, 2.0, Some((a, b)));
    let copy = edge(line(a), 0.0, 2.0, Some((a, b)));
    // The same points, but another curve (shifted parameter), a shorter range, an end elsewhere.
    let shifted = edge(line(a - Vec3::X), 1.0, 3.0, Some((a, b)));
    let shorter = edge(line(a), 0.0, 1.0, Some((a, Vec3::new(1.0, 0.0, 0.0))));
    let moved_end = edge(line(a), 0.0, 2.0, Some((a, b + Vec3::Y)));
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let ring = edge(Curve::Circle(Circle::new(frame, 1.0)), 0.0, TAU, None);
    let ring_copy = edge(Curve::Circle(Circle::new(frame, 1.0)), 0.0, TAU, None);
    let e = |id: EdgeId| world.edge(id);
    assert!(e(original).is_same_edge_as(e(copy)) && e(copy).is_same_edge_as(e(original)));
    assert!(e(ring).is_same_edge_as(e(ring_copy)));
    for other in [shifted, shorter, moved_end, ring] {
        assert!(!e(original).is_same_edge_as(e(other)), "{other:?}");
    }
}

#[test]
fn a_copy_of_a_nurbs_edge_within_the_tolerance_is_the_same_edge_and_one_beyond_it_is_not() {
    let mut world = World::new();
    // A cubic Bézier edge whose second control point is lifted by `nudge`.
    let (start, end) = (Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0));
    let (from, to) = (world.add_vertex(start, None, None), world.add_vertex(end, None, None));
    let mut edge = |nudge: f64, tol: Option<f64>| {
        let points = vec![start, Vec3::new(1.0, 2.0 + nudge, 0.0), Vec3::new(2.0, 2.0, 0.0), end];
        let curve = Curve::Nurbs(Arc::new(NurbsCurve::bezier(points).expect("regular")));
        world.add_edge(curve, 0.0, 1.0, Some(from), Some(to), tol, None)
    };
    // The tolerance of two edges is the sum of theirs: 2 · LINEAR_RESOLUTION without local ones.
    let original = edge(0.0, None);
    let within = edge(1.5 * LINEAR_RESOLUTION, None);
    let beyond = edge(2.5 * LINEAR_RESOLUTION, None);
    // Looser edges accept what tighter ones do not.
    let loose = edge(2.5 * LINEAR_RESOLUTION, Some(2.0 * LINEAR_RESOLUTION));
    let e = |id: EdgeId| world.edge(id);
    assert!(e(original).is_same_edge_as(e(within)) && e(within).is_same_edge_as(e(original)));
    assert!(!e(original).is_same_edge_as(e(beyond)) && !e(beyond).is_same_edge_as(e(original)));
    assert!(e(original).is_same_edge_as(e(loose)) && e(loose).is_same_edge_as(e(original)));
}

#[test]
fn faces_glued_along_every_edge_have_the_genus_of_their_shell_and_cut_edges_open_it() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let shell = world.body(body).outer_shell().expect("one shell");
    let genus =
        |faces: &[FaceId], cut: &[EdgeId]| world.genus_of_faces(faces, |e| !cut.contains(&e), no_loop_to_decide);
    // The whole cube, glued along all its edges: the closed shell itself.
    assert_eq!(
        genus(&faces, &[]),
        Ok((shell.genus_by(no_loop_to_decide).expect("a genus"), 0))
    );
    assert_eq!(genus(&faces, &[]), Ok((0, 0)));
    // Without its first face: a disc, one boundary.
    assert_eq!(genus(&faces[1..], &[]), Ok((0, 1)));
    // One edge cut: still a disc, its two sides one boundary through the two vertices at its ends.
    let first = world.face(faces[0]).lanes().next().expect("a lane");
    assert_eq!(genus(&faces, &[first.edge().id()]), Ok((0, 1)));
    // The three edges at one vertex cut: the vertex comes apart into three points, else the count would give no genus.
    let vertex = first.start_vertex().expect("a vertex").id();
    let at_vertex: Vec<EdgeId> = world
        .edges()
        .iter()
        .filter(|(_, e)| e.vertices().any(|v| v == vertex))
        .map(|(id, _)| id)
        .collect();
    assert_eq!(at_vertex.len(), 3);
    assert_eq!(genus(&faces, &at_vertex), Ok((0, 1)));
    // Three of the four edges around the first face cut: it hangs on the fourth, and the hole it leaves and its own
    // rim are one boundary.
    let ring: Vec<EdgeId> = world.face(faces[0]).edges().map(|e| e.id()).collect();
    assert_eq!(genus(&faces, &ring[..3]), Ok((0, 1)));
}

#[test]
fn the_mantle_of_a_cylinder_is_a_band_and_a_torus_without_loops_a_handle() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = world.body(body).faces().next().expect("the mantle").id();
    assert_eq!(world.genus_of_faces(&[mantle], |_| true, no_loop_to_decide), Ok((0, 2)));
    let mut world = World::new();
    let body = world.add_body(BodyKind::Solid, name(1));
    let shell = world.add_shell(body);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let torus = world.add_face(
        shell,
        Surface::Torus(Torus::new(frame, 3.0, 1.0)),
        Facing::Outward,
        name(2),
        None,
        vec![],
    );
    assert_eq!(world.genus_of_faces(&[torus], |_| true, no_loop_to_decide), Ok((1, 0)));
}

/// The cube with its face 0 a chamfer of offsets 1 and 2, the lane of that face on its first edge recording `Left`:
/// the body, the chamfer, that lane and the lane across it.
fn cube_with_a_recorded_side(world: &mut World) -> (BodyId, FaceId, LaneId, LaneId) {
    use pm_geometry::{BlendSection, Law};
    let body = cube(world, 1);
    let face = world.body(body).faces().next().expect("faces").id();
    let chamfer = Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0)));
    world.face_mut(face).set_blend(Some(BlendKind::Section(chamfer, None)));
    let lane = world.face(face).lanes().next().expect("lanes").id();
    let across = world.lane(lane).partner().expect("a closed cube").id();
    world.lane_mut(lane).set_blend_side(Some(BlendSide::Left));
    (body, face, lane, across)
}

/// The edge of `lane` split in the middle of its range: the piece after the middle and the vertex there.
fn split_in_the_middle(world: &mut World, lane: LaneId) -> (EdgeId, VertexId) {
    let edge = world.lane(lane).edge().id();
    let (t0, t1) = (world.edge(edge).t0(), world.edge(edge).t1());
    let middle = world.add_vertex(world.edge(edge).curve().eval((t0 + t1) / 2.0), None, None);
    let piece = world
        .split_edge(edge, (t0 + t1) / 2.0, middle)
        .expect("an edge with vertices");
    (piece, middle)
}

#[test]
fn a_split_edge_a_copy_and_a_face_replaced_by_its_pieces_keep_the_side_a_lane_records() {
    let mut world = World::new();
    let (body, face, lane, across) = cube_with_a_recorded_side(&mut world);
    assert_eq!(world.lane(across).blend_side(), None, "the lane across records nothing");
    let (piece, _) = split_in_the_middle(&mut world, lane);
    let on_piece = world.edge(piece).lane_in(face).expect("the piece in the face");
    assert_eq!(on_piece.blend_side(), Some(BlendSide::Left));
    assert_eq!(world.lane(lane).blend_side(), Some(BlendSide::Left));
    let sides = |world: &World, f: FaceId| world.face(f).lanes().map(|l| l.blend_side()).collect::<Vec<_>>();
    let before = sides(&world, face);
    let copy = world.copy_body_mapped(body);
    let (_, copied) = copy
        .faces
        .iter()
        .find(|(f, _)| *f == face)
        .copied()
        .expect("the face, copied");
    assert_eq!(sides(&world, copied), before, "a copy keeps every side in its place");
    // The face across stripped and added again on the same edges is the same support: the side stays.
    let other = world.lane(across).face().id();
    let (shell, surface, facing, name, loops) = {
        let f = world.face(other);
        let loops: Vec<LoopSpec> = f
            .loops()
            .map(|l| LoopSpec {
                lanes: l.lanes().map(|x| x.spec()).collect(),
            })
            .collect();
        (f.shell().id(), f.surface().clone(), f.facing(), f.name().clone(), loops)
    };
    world.strip_face(other);
    world.add_face(shell, surface, facing, name, None, loops);
    assert_eq!(world.lane(lane).blend_side(), Some(BlendSide::Left));
    assert_valid(&world, body, 0);
}

#[test]
fn a_removed_face_a_detached_lane_and_merged_edges_clear_the_side_across() {
    let mut world = World::new();
    let (_, _, lane, across) = cube_with_a_recorded_side(&mut world);
    let other = world.lane(across).face().id();
    world.remove_face(other);
    assert_eq!(world.lane(lane).blend_side(), None, "the support across is gone");

    let mut world = World::new();
    let (_, _, lane, across) = cube_with_a_recorded_side(&mut world);
    let edge = world.lane(lane).edge().id();
    let detached = world.detach_lane(across);
    assert_eq!(world.lane(lane).blend_side(), None, "nothing across any more");
    world.lane_mut(lane).set_blend_side(Some(BlendSide::Left));
    world.merge_edges(edge, detached, false, Vec::new(), LINEAR_RESOLUTION);
    assert_eq!(world.lane(lane).blend_side(), None, "merged edges join faces anew");
}

#[test]
fn a_reversal_exchanges_the_side_of_every_lane_with_the_offsets_of_a_chamfer() {
    let mut world = World::new();
    let (body, face, lane, _) = cube_with_a_recorded_side(&mut world);
    let offsets = |world: &World| match world.face(face).blend() {
        Some(BlendKind::Section(section, _)) => section.constant_offsets(),
        _ => None,
    };
    let shell = world.body(body).shells().next().expect("a shell").id();
    world.reverse_shell(shell);
    assert_eq!(offsets(&world), Some([2.0, 1.0]));
    assert_eq!(world.lane(lane).blend_side(), Some(BlendSide::Right));
    // A reflection reverses the shell: the offsets and the sides change places once.
    world
        .transform_body(body, &pm_numerics::Transform::from_reflection(Vec3::ZERO, Vec3::X))
        .expect("a rigid motion has an image of every body");
    assert_eq!(offsets(&world), Some([1.0, 2.0]));
    assert_eq!(world.lane(lane).blend_side(), Some(BlendSide::Left));
    // A rotation keeps both.
    world
        .transform_body(body, &pm_numerics::Transform::from_rotation(Vec3::X, 1.0))
        .expect("a rigid motion has an image of every body");
    assert_eq!(offsets(&world), Some([1.0, 2.0]));
    assert_eq!(world.lane(lane).blend_side(), Some(BlendSide::Left));
}

#[test]
fn two_pieces_of_an_edge_merged_at_a_vertex_keep_a_side_only_where_both_record_it() {
    for (second, merged) in [(Some(BlendSide::Left), Some(BlendSide::Left)), (None, None)] {
        let mut world = World::new();
        let (_, face, lane, _) = cube_with_a_recorded_side(&mut world);
        let edge = world.lane(lane).edge().id();
        let t1 = world.edge(edge).t1();
        let (piece, middle) = split_in_the_middle(&mut world, lane);
        let on_piece = world.edge(piece).lane_in(face).expect("the piece in the face").id();
        world.lane_mut(on_piece).set_blend_side(second);
        world.merge_edges_at(middle, edge, t1, Vec::new(), LINEAR_RESOLUTION);
        assert_eq!(world.lane(lane).blend_side(), merged);
    }
}

#[test]
fn the_sides_of_a_face_are_recorded_in_the_order_of_its_lanes_and_one_per_lane() {
    let mut world = World::new();
    let (_, face, lane, _) = cube_with_a_recorded_side(&mut world);
    let count = world.face(face).lanes().count();
    let mut sides = vec![None; count];
    sides[count - 1] = Some(BlendSide::Right);
    world.face_mut(face).set_blend_sides(&sides);
    let read: Vec<Option<BlendSide>> = world.face(face).lanes().map(|l| l.blend_side()).collect();
    assert_eq!(read, sides);
    assert_eq!(world.lane(lane).blend_side(), None);
    let short = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        world.face_mut(face).set_blend_sides(&sides[1..]);
    }));
    assert!(short.is_err(), "one side per lane");
}

#[test]
fn a_turned_face_and_a_moved_vertex_are_what_was_set_and_change_their_body_only() {
    let mut world = World::new();
    let (first, _) = (cube(&mut world, 1), cube_at(&mut world, 2, Vec3::new(5.0, 0.0, 0.0)));
    let original = world.clone();
    let only = |body: BodyId| [body].into_iter().collect::<std::collections::BTreeSet<BodyId>>();
    let face = world.body(first).faces().next().expect("cube faces").id();
    let turned = match world.face(face).facing() {
        Facing::Outward => Facing::Inward,
        Facing::Inward => Facing::Outward,
    };
    world.face_mut(face).set_facing(turned);
    assert_eq!(world.face(face).facing(), turned);
    assert_eq!(world.changed_bodies(&original), only(first));
    let mut moved = original.clone();
    let edge = moved.face(face).lanes().next().expect("face lanes").edge().id();
    let vertex = moved.edge(edge).start().expect("an edge of a cube has vertices").id();
    let point = moved.vertex(vertex).point() + Vec3::new(0.0, 0.0, 1e-7);
    moved.vertex_mut(vertex).set_point(point);
    assert_eq!(moved.vertex(vertex).point(), point);
    assert_eq!(moved.changed_bodies(&original), only(first));
}

#[test]
fn the_faces_of_the_edge_of_a_blend_are_renamed_with_the_faces_or_dropped() {
    // The call stays the same whatever becomes of the faces.
    let call = BlendCall {
        number: 3,
        corner: Some(CornerStyle::Mitre),
        ..BlendCall::UNKNOWN
    };
    let edge = BlendEdge::new(name(1), name(2), call);
    assert_eq!(edge.swapped(), BlendEdge::new(name(2), name(1), call));
    assert_eq!(edge.swapped().swapped(), edge);
    // Every name renamed: the record follows.
    let renamed = edge.renamed(|old| Some(if old == &name(1) { name(11) } else { name(12) }));
    assert_eq!(renamed, Some(BlendEdge::new(name(11), name(12), call)));
    // A face without one new name: the record cannot follow, the general case of a renaming per face.
    let pairs = [(name(1), name(11)), (name(2), name(12)), (name(2), name(13))];
    assert_eq!(edge.renamed(BlendEdge::renaming(&pairs)), None);
    assert_eq!(
        edge.renamed(BlendEdge::renaming(&pairs[..2])),
        Some(BlendEdge::new(name(11), name(12), call))
    );
}

#[test]
fn the_faces_of_a_body_by_name_hold_every_face_of_a_name() {
    // The six faces of a cube under one name each; two of them given one name stand together under it.
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    for (k, &face) in faces.iter().enumerate() {
        world.face_mut(face).set_name(name(10 + k as u32));
    }
    let named = world.body(body).faces_by_name();
    assert!(faces.iter().all(|&f| named.named(world.face(f).name()) == [f]));
    assert_eq!(named.named(&name(9)), &[]);
    world.face_mut(faces[1]).set_name(name(10));
    let named = world.body(body).faces_by_name();
    assert_eq!(named.named(&name(10)), &[faces[0], faces[1]]);
    assert_eq!(named.named(&name(11)), &[]);
}

#[test]
fn the_bound_of_the_tolerances_of_a_world_is_only_raised() {
    let mut world = World::new();
    world.raise_tolerance_bound(MAX_LOCAL_TOL / 2.0);
    assert_eq!(
        world.tolerance_bound(),
        MAX_LOCAL_TOL,
        "below the bound of the model nothing changes"
    );
    world.raise_tolerance_bound(MAX_IMPORT_TOL);
    assert_eq!(world.tolerance_bound(), MAX_IMPORT_TOL);
    world.raise_tolerance_bound(MAX_LOCAL_TOL);
    assert_eq!(world.tolerance_bound(), MAX_IMPORT_TOL, "the bound never falls");
    // What the world admits, a vertex holds; a clone has the bound of its world.
    let v = world.add_vertex(Vec3::ZERO, Some(MAX_IMPORT_TOL), None);
    assert_eq!(world.vertex(v).tolerance(), MAX_IMPORT_TOL);
    assert_eq!(world.clone().tolerance_bound(), MAX_IMPORT_TOL);
    assert_eq!(
        World::with_tolerance_bound(MAX_IMPORT_TOL).tolerance_bound(),
        MAX_IMPORT_TOL
    );
}

#[test]
fn contracting_an_edge_joins_its_vertices_and_shortens_the_loops_of_its_lanes() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let edge = world.body(body).edges().next().expect("an edge").id();
    let (start, end) = {
        let e = world.edge(edge);
        (e.start().expect("a vertex").id(), e.end().expect("a vertex").id())
    };
    let faces: Vec<FaceId> = world.edge(edge).faces().map(|f| f.id()).collect();
    let others = |world: &World, v: VertexId| -> Vec<EdgeId> {
        let mut edges: Vec<EdgeId> = world.vertex(v).edges().map(|e| e.id()).filter(|&e| e != edge).collect();
        edges.sort_unstable();
        edges
    };
    let mut expected = others(&world, start);
    expected.extend(others(&world, end));
    expected.sort_unstable();
    let tol = 2.0 * LINEAR_RESOLUTION;
    world.contract_edge(edge, tol);
    assert!(world.edges().try_get(edge).is_none(), "the edge goes");
    assert!(world.vertices().try_get(end).is_none(), "its end goes");
    assert_eq!(world.vertex(start).tolerance(), tol);
    assert_eq!(
        others(&world, start),
        expected,
        "the edges of both vertices end at the one that stays"
    );
    // The two faces of the edge are triangles now, closed over the joined vertex.
    assert_eq!(faces.len(), 2);
    for f in faces {
        assert_eq!(world.face(f).lanes().count(), 3);
    }
    // A vertex and an edge went, no loop and no face: Euler–Poincaré stays balanced, and the body valid.
    assert_eq!(
        (
            world.vertices().live(),
            world.edges().live(),
            world.loops().live(),
            world.faces().live()
        ),
        (7, 11, 6, 6)
    );
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let shell = world.body(body).outer_shell().expect("one shell");
    assert_eq!(shell.closedness(), Closedness::Closed);
    assert_eq!(shell.genus_by(no_loop_to_decide), Ok(0));
}

#[test]
fn contracting_an_edge_without_two_vertices_or_alone_in_a_loop_is_a_bug() {
    let contracted = |build: fn(&mut World) -> EdgeId| {
        let mut world = World::new();
        let edge = build(&mut world);
        Bug::guard(move || world.contract_edge(edge, LINEAR_RESOLUTION))
            .expect_err("the precondition")
            .kind
    };
    // A ring has no vertices.
    let ring = |world: &mut World| {
        let body = cylinder(world);
        world.body(body).edges().next().expect("a ring").id()
    };
    assert_eq!(contracted(ring), BugKind::LocalInvariant);
    // A closed edge has one.
    let closed = |world: &mut World| {
        let v = world.add_vertex(Vec3::new(1.0, 0.0, 0.0), None, None);
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            1.0,
        ));
        world.add_edge(circle, 0.0, TAU, Some(v), Some(v), None, None)
    };
    assert_eq!(contracted(closed), BugKind::LocalInvariant);
    // A loop of the edge alone, along it and back, would go with it.
    let alone = |world: &mut World| {
        let body = world.add_body(BodyKind::Sheet, name(1));
        let shell = world.add_shell(body);
        let (a, b) = (
            world.add_vertex(Vec3::ZERO, None, None),
            world.add_vertex(Vec3::new(1.0, 0.0, 0.0), None, None),
        );
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let edge = world.add_edge(line, 0.0, 1.0, Some(a), Some(b), None, None);
        let lane = |direction| LaneSpec {
            edge,
            direction,
            pcurve: pcurve(),
        };
        let lanes = vec![lane(Direction::Along), lane(Direction::Against)];
        world.add_face(shell, plane(), Facing::Outward, name(2), None, vec![LoopSpec { lanes }]);
        edge
    };
    assert_eq!(contracted(alone), BugKind::LocalInvariant);
}

/// The corners of a flat sheet whose second side is a sliver 3.4 · 10⁻⁴ long, as a fill leaves where it closes a gap.
const SLIVER_PENTAGON: [(f64, f64); 5] = [(0.0, 0.0), (1.0, 0.0), (1.00034, 0.00004), (1.0, 1.0), (0.0, 1.0)];

/// A flat sheet of one face in the plane z = 0 over the polygon `corners`, counterclockwise, its edges lines by length
/// and unnamed; the sheet and its edges in the order of the polygon.
fn flat_polygon(world: &mut World, corners: &[(f64, f64)]) -> (BodyId, Vec<EdgeId>) {
    let points: Vec<Vec3> = corners.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
    let body = world.add_body(BodyKind::Sheet, name(1));
    let shell = world.add_shell(body);
    let vertices: Vec<VertexId> = points.iter().map(|&p| world.add_vertex(p, None, None)).collect();
    let n = points.len();
    let mut edges = Vec::new();
    let mut lanes = Vec::new();
    for i in 0..n {
        let (p, q) = (points[i], points[(i + 1) % n]);
        let d = (q - p).normalized().expect("corners apart");
        let length = p.dist(q);
        let edge = world.add_edge(
            Curve::Line(Line::new(p, d)),
            0.0,
            length,
            Some(vertices[i]),
            Some(vertices[(i + 1) % n]),
            None,
            None,
        );
        edges.push(edge);
        lanes.push(LaneSpec {
            edge,
            direction: Direction::Along,
            pcurve: PCurve::Line2(Line2::new(Vec2::new(p.x, p.y), Vec2::new(d.x, d.y))),
        });
    }
    world.add_face(shell, plane(), Facing::Outward, name(2), None, vec![LoopSpec { lanes }]);
    (body, edges)
}

#[test]
fn a_collapsed_edge_leaves_its_loop_and_its_end_merges_into_its_start() {
    let mut world = World::new();
    let (body, edges) = flat_polygon(&mut world, &SLIVER_PENTAGON);
    let sliver = edges[1];
    let (start, end) = (
        world.edge(sliver).start().expect("a vertex").id(),
        world.edge(sliver).end().expect("a vertex").id(),
    );
    let gap = world.vertex(start).point().dist(world.vertex(end).point());
    world.collapse_edge(sliver, gap);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let face = world.body(body).faces().next().expect("a face");
    assert_eq!(face.lanes().count(), 4);
    assert_eq!(
        (world.body(body).edges().count(), world.body(body).vertices().count()),
        (4, 4)
    );
    assert!(world.edges().try_get(sliver).is_none() && world.vertices().try_get(end).is_none());
    let next = world.edge(edges[2]);
    assert_eq!(
        next.start().map(|v| v.id()),
        Some(start),
        "the next edge starts at the vertex kept"
    );
    assert_eq!(world.vertex(start).tolerance(), gap);
}

#[test]
fn preconditions_of_collapsing_an_edge_are_bugs() {
    let mut world = World::new();
    let (_, edges) = flat_polygon(&mut world, &SLIVER_PENTAGON);
    let expect_bug = |world: &World, call: fn(&mut World, EdgeId), edge: EdgeId, why: &str| {
        let mut w = world.clone();
        let payload = Bug::guard(move || call(&mut w, edge)).expect_err(why);
        assert_eq!(payload.kind, BugKind::LocalInvariant, "{why}");
    };
    // A ring edge has no lane and no vertices.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let ring = world.add_edge(Curve::Circle(Circle::new(frame, 1.0)), 0.0, TAU, None, None, None, None);
    expect_bug(
        &world,
        |w, e| w.collapse_edge(e, LINEAR_RESOLUTION),
        ring,
        "no lane, no vertices",
    );
    expect_bug(
        &world,
        |w, e| w.collapse_edge(e, MAX_LOCAL_TOL * 2.0),
        edges[1],
        "a tolerance above the bound",
    );
}

/// A face on the bilinear NURBS patch over [0, 1]² of the plane z = 0, bounded by the straight edges between
/// `corners` in the parameter plane, which are the points of the plane, counterclockwise.
fn face_on_a_patch(corners: &[Vec2], tol: Option<f64>) -> (World, FaceId) {
    let knots = Arc::new(KnotVector::clamped_uniform(1, 1).expect("valid knots"));
    let points = vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::X + Vec3::Y];
    let patch = NurbsSurface::new(Arc::clone(&knots), knots, points, Vec::new()).expect("a regular patch");
    let mut world = World::new();
    let body = world.add_body(BodyKind::Sheet, name(1));
    let shell = world.add_shell(body);
    let place = |p: Vec2| Vec3::new(p.x, p.y, 0.0);
    let vertices: Vec<VertexId> = corners
        .iter()
        .map(|&p| world.add_vertex(place(p), None, None))
        .collect();
    let lanes = (0..corners.len())
        .map(|i| {
            let k = (i + 1) % corners.len();
            let along = corners[k] - corners[i];
            let (length, along) = (along.length(), along.normalized().expect("corners apart"));
            let line = Curve::Line(Line::new(place(corners[i]), place(along)));
            LaneSpec {
                edge: world.add_edge(line, 0.0, length, Some(vertices[i]), Some(vertices[k]), tol, None),
                direction: Direction::Along,
                pcurve: PCurve::Line2(Line2::new(corners[i], along)),
            }
        })
        .collect();
    let surface = Surface::Nurbs(Arc::new(patch));
    let face = world.add_face(shell, surface, Facing::Outward, name(2), None, vec![LoopSpec { lanes }]);
    (world, face)
}

/// The corners of the rectangle [u0, u1] × [0, 1], counterclockwise.
fn rectangle(u0: f64, u1: f64) -> [Vec2; 4] {
    [(u0, 0.0), (u1, 0.0), (u1, 1.0), (u0, 1.0)].map(|(u, v)| Vec2::new(u, v))
}

#[test]
fn a_face_covers_the_whole_patch_a_part_of_it_or_reaches_beyond_it() {
    let cover = |corners: &[Vec2], tol: Option<f64>| {
        let (world, face) = face_on_a_patch(corners, tol);
        world.face(face).patch_cover()
    };
    assert_eq!(cover(&rectangle(0.0, 1.0), None), Some(PatchCover::Whole));
    assert_eq!(cover(&rectangle(0.0, 0.5), None), Some(PatchCover::Trimmed));
    assert_eq!(cover(&rectangle(-0.5, 1.0), None), Some(PatchCover::Beyond));
    // A corner cut off: four sides run along the patch, one across it.
    let mut cut = rectangle(0.0, 1.0).to_vec();
    cut.splice(2..3, [Vec2::new(1.0, 0.5), Vec2::new(0.5, 1.0)]);
    assert_eq!(cover(&cut, None), Some(PatchCover::Trimmed));
    // An edge that ends short of the patch by less than its tolerance lies on its side, with the resolution it does not.
    let short = 1.0 - 0.5 * MAX_LOCAL_TOL;
    assert_eq!(
        cover(&rectangle(0.0, short), Some(MAX_LOCAL_TOL)),
        Some(PatchCover::Whole)
    );
    assert_eq!(cover(&rectangle(0.0, short), None), Some(PatchCover::Trimmed));
}

#[test]
fn only_a_nurbs_surface_has_a_patch_to_cover() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    let face = world.body(body).faces().next().expect("a cube has faces");
    assert_eq!(face.patch_cover(), None);
}
