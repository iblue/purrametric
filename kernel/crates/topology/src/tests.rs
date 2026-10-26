//! Tests of the world: building, removing, rearranging, copying, compacting and checking, on a cube, a cylinder and
//! a torus built by hand.

use std::f64::consts::TAU;

use pm_errors::{Bug, BugKind};
use pm_geometry::{Circle, Curve, Cylinder, Frame, Line, Line2, PCurve, Plane, Surface, Torus};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec2, Vec3};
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
fn a_cube_is_valid_closed_and_of_genus_zero() {
    let mut world = World::new();
    let body = cube(&mut world, 1);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(world.faces().live(), 6);
    assert_eq!(world.lanes().live(), 24);
    assert_eq!(world.edges().live(), 12);
    let shell = world.body(body).outer_shell().expect("one shell");
    assert_eq!(shell.closedness(), Closedness::Closed);
    assert_eq!(shell.genus(), Ok(0));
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

/// The hash of the bits of a world.
fn bits(world: &World) -> u64 {
    use pm_numerics::BitHash;
    use std::hash::Hasher;
    let mut h = pm_arena::MapHasher::default();
    world.bit_hash(&mut h);
    h.finish()
}

#[test]
fn after_compact_the_hash_depends_only_on_the_result() {
    let mut once = World::new();
    cube(&mut once, 1);
    let mut detour = World::new();
    let first = cube(&mut detour, 1);
    cube(&mut detour, 1);
    detour.remove_body(first);
    assert_ne!(bits(&once), bits(&detour), "the IDs used up on the way differ");
    let (once, detour) = (once.compact(), detour.compact());
    assert_eq!(bits(&once), bits(&detour));
    let mut moved = once.clone();
    let v = moved.vertices().iter().next().map(|(v, _)| v).expect("a vertex");
    moved.vertex_mut(v).set_tol(MAX_LOCAL_TOL / 2.0);
    assert_ne!(bits(&once), bits(&moved), "a tolerance is part of the result");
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
    let lane_edges: Vec<EdgeId> = first.lanes().map(|l| l.edge().id()).collect();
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
    assert_eq!(world.body(body).outer_shell().expect("a shell").genus(), Ok(0));
    let ring = mantle.lanes().next().expect("a lane");
    assert!(ring.start_vertex().is_none());
    assert_eq!(ring.next().id(), ring.id());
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
    assert_eq!(world.shell(shell).genus(), Ok(1));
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
    assert_eq!(world.shell(shell).genus(), Ok(0));
}

#[test]
fn a_planned_face_is_read_through_its_handle() {
    let world = World::new();
    let spec = FaceSpec {
        surface: plane(),
        facing: Facing::Inward,
        loops: vec![],
    };
    let handle = world.face_spec(&spec);
    assert_eq!(handle.facing(), Facing::Inward);
    assert_eq!(handle.surface(), &plane());
    assert!(handle.loops().is_empty());
}

#[test]
fn the_objects_stay_within_their_estimated_sizes() {
    use std::mem::size_of;
    assert!(size_of::<Face>() <= 184, "face {}", size_of::<Face>());
    assert!(size_of::<Loop>() <= 48, "loop {}", size_of::<Loop>());
    assert!(size_of::<Lane>() <= 88, "lane {}", size_of::<Lane>());
    assert!(size_of::<Edge>() <= 192, "edge {}", size_of::<Edge>());
    assert!(size_of::<Vertex>() <= 72, "vertex {}", size_of::<Vertex>());
    assert!(size_of::<Body>() <= 48, "body {}", size_of::<Body>());
}
