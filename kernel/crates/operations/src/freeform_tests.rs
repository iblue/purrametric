//! Tests of the operation Freeform: the rows of the table of cases of the feature that the operation decides.

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::{EditEntry, EditFrame, NetSpace};
use pm_geometry::{Circle, Continuity, Curve, CurveEval, Cylinder, Frame, NurbsSurface, Plane, Surface, SurfaceEval};
use pm_naming::{Name, Token};
use pm_numerics::{MAX_LOCAL_TOL, Vec2, Vec3, asin, atan2, cos, sin, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, CheckScope, Direction, EdgeId, FaceId, Facing, VertexId, World};

use crate::boolean_tests::{block, extruded_from, name_all, tube};
use crate::freeform::ends_differ;
use crate::prelude::*;
use crate::tests::segment;
use crate::{
    EdgeJoint, FreeformEdgeChoice, FreeformError, FreeformSpec, JointTarget, NoChartReason, ProfileLoop,
    ProfileSegment, TargetPart, TargetReason,
};

fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

/// A Freeform of `faces` into nets of `degree` and `spans`, without direction, conditions or edits.
fn spec(faces: Vec<FaceId>, degree: [usize; 2], spans: [usize; 2]) -> FreeformSpec {
    FreeformSpec::new(faces, NetSpace { degree, spans })
}

/// An entry in `space` that moves `nodes` by `offset` in the axes of the World, without falloff.
fn entry(space: NetSpace, nodes: Vec<[usize; 2]>, offset: Vec3) -> EditEntry {
    EditEntry {
        space,
        nodes,
        frame: EditFrame::World,
        offset,
        radius: 0.0,
        mirror: None,
    }
}

/// Adds `entry` to the entries of `face`.
fn edit(asked: &mut FreeformSpec, face: FaceId, entry: EditEntry) {
    asked.edits.entry(face).or_default().entries.push(entry);
}

/// The Face of `body` whose normal at its inner point is `normal`.
fn facing(world: &World, body: BodyId, normal: Vec3) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| f.normal(f.inner_point()).coincides(normal, 1e-9))
        .map(|f| f.id())
        .expect("a face of that normal")
}

/// The net of a rebuilt Face.
fn net(world: &World, face: FaceId) -> Arc<NurbsSurface> {
    match world.face(face).surface() {
        Surface::Nurbs(net) => Arc::clone(net),
        other => panic!("a rebuilt face has a net, not {other:?}"),
    }
}

/// The topology and the geometry of `body` pass the full check, its new Edges and Vertices named as the feature
/// names them.
fn checked(world: &mut World, body: BodyId) {
    name_all(world);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check");
}

/// A block of 20 × 10 × 15 whose vertical edge at (20, 10) is rounded with a radius of 4: a quarter cylinder about
/// the axis through (16, 6), tangent to the planes x = 20 and y = 10.
fn rounded_block(world: &mut World) -> BodyId {
    let p = [(0.0, 0.0), (20.0, 0.0), (20.0, 6.0), (16.0, 10.0), (0.0, 10.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let arc = ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::new(16.0, 6.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
            4.0,
        )),
        t0: 0.0,
        t1: FRAC_PI_2,
        direction: Direction::Along,
        name: name(Token::Arc, 3),
    };
    let segments = vec![
        segment(p[0], p[1], 1),
        segment(p[1], p[2], 2),
        arc,
        segment(p[3], p[4], 4),
        segment(p[4], p[0], 5),
    ];
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    extruded_from(
        world,
        1,
        frame,
        &[ProfileLoop {
            segments,
            corners: p.to_vec(),
        }],
        15.0,
    )
}

/// The quarter cylinder of a body.
fn round_of(world: &World, body: BodyId) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .map(|f| f.id())
        .expect("the round")
}

/// The Edges of `face` whose curve is a circle, the one at z = 0 first.
fn arcs_of(world: &World, face: FaceId) -> [EdgeId; 2] {
    let mut arcs: Vec<(f64, EdgeId)> = world
        .face(face)
        .lanes()
        .map(|l| l.edge())
        .filter(|e| matches!(e.curve(), Curve::Circle(_)))
        .map(|e| (e.curve().eval(e.t0()).z, e.id()))
        .collect();
    arcs.sort_by(|a, b| a.0.total_cmp(&b.0));
    [arcs[0].1, arcs[1].1]
}

/// The sheet of the plane y = 10 and the round of [`rounded_block`], the rest of the block deleted: the Edge between
/// them shared and smooth, every other Edge open.
fn plane_and_round(world: &mut World) -> (BodyId, FaceId, FaceId, EdgeId) {
    let body = rounded_block(world);
    let (plane, round) = (facing(world, body, Vec3::Y), round_of(world, body));
    let gone: Vec<FaceId> = world
        .body(body)
        .faces()
        .map(|f| f.id())
        .filter(|&f| f != plane && f != round)
        .collect();
    assert_eq!(world.delete_faces(&gone), vec![body]);
    let shared = world
        .face(plane)
        .lanes()
        .map(|l| l.edge())
        .find(|e| e.lanes().count() == 2)
        .map(|e| e.id())
        .expect("the edge to the round");
    (body, plane, round, shared)
}

/// A flat sheet of one Face in the plane z = 0 over the polygon `corners` of its parameter plane (x, y).
fn flat(world: &mut World, corners: &[(f64, f64)]) -> (BodyId, FaceId) {
    let plane = Surface::Plane(Plane::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
    ));
    let corners: Vec<Vec2> = corners.iter().map(|&(x, y)| Vec2::new(x, y)).collect();
    let body = world
        .surface_sheet(
            plane,
            &[corners],
            Facing::Outward,
            name(Token::Face, 1),
            name(Token::Body, 1),
        )
        .expect("corners apart");
    let face = world.body(body).faces().next().expect("one face").id();
    (body, face)
}

#[test]
fn a_planar_face_is_rebuilt_in_its_plane_and_every_name_stays() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0));
    let (top, bottom) = (facing(&world, body, Vec3::Z), facing(&world, body, -Vec3::Z));
    let names: Vec<(FaceId, Name)> = world.body(body).faces().map(|f| (f.id(), f.name().clone())).collect();
    let edges = world.body(body).edges().count();
    let report = world
        .freeform(&spec(vec![top, bottom], [3, 3], [2, 2]))
        .expect("planes rebuilt");
    checked(&mut world, body);
    for (face, z) in [(top, 2.0), (bottom, 0.0)] {
        let surface = net(&world, face);
        for (s, t) in [(0.0, 0.0), (0.3, 0.7), (1.0, 0.5)] {
            assert!((surface.eval(s, t).z - z).abs() < 1e-12);
        }
        // The rebuilt Face faces as before.
        assert!(
            world
                .face(face)
                .normal(world.face(face).inner_point())
                .coincides(Vec3::Z * (z - 1.0), 1e-9)
        );
    }
    let now: Vec<(FaceId, Name)> = world.body(body).faces().map(|f| (f.id(), f.name().clone())).collect();
    assert_eq!(now, names);
    assert_eq!(world.body(body).edges().count(), edges);
    // Every Edge of a block is sharp: G0 by default, used as it is.
    for face in &report.faces {
        assert_eq!(face.edges.len(), 4);
        assert!(
            face.edges
                .iter()
                .all(|e| e.default == Some(Continuity::G0) && e.used == e.default)
        );
    }
    assert!(report.unused.is_empty());
    // Each Face on its own: the two together are what each gives alone.
    let mut alone = World::new();
    let other = block(&mut alone, 1, Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0));
    let top_alone = facing(&alone, other, Vec3::Z);
    alone
        .freeform(&spec(vec![top_alone], [3, 3], [2, 2]))
        .expect("a plane rebuilt");
    assert_eq!(net(&alone, top_alone).points(), net(&world, top).points());
}

#[test]
fn a_round_is_held_tangent_to_its_planes_and_to_its_ends_in_position() {
    let rebuilt = |degree: [usize; 2], spans: [usize; 2]| {
        let mut world = World::new();
        let body = rounded_block(&mut world);
        let round = round_of(&world, body);
        let [bottom, _] = arcs_of(&world, round);
        let mut asked = spec(vec![round], degree, spans);
        asked.direction = Some(bottom);
        let result = world.freeform(&asked);
        (world, body, round, result)
    };
    // A quintic in twelve spans along the arcs carries their end tangents closely enough for G1 to the planes.
    let (mut world, body, round, report) = rebuilt([5, 5], [12, 1]);
    let report = report.expect("a round rebuilt");
    checked(&mut world, body);
    let face = &report.faces[0];
    assert_eq!(face.direction, arcs_of(&world, round)[0]);
    for condition in &face.edges {
        let edge = world.edge(condition.edge);
        let expected = match edge.curve() {
            Curve::Circle(_) => Continuity::G0,
            _ => Continuity::G1,
        };
        assert_eq!(condition.default, Some(expected));
        assert!(edge.tolerance() < MAX_LOCAL_TOL);
        assert_eq!(edge.is_smooth(), expected == Continuity::G1);
    }
    let surface = net(&world, round);
    for (s, t) in [(0.1, 0.2), (0.5, 0.5), (0.9, 0.8)] {
        let p = surface.eval(s, t);
        let r = Vec2::new(p.x - 16.0, p.y - 6.0).length();
        assert!((r - 4.0).abs() < 1e-7, "{r}");
    }
    // In three spans the arcs lie within their tolerance, but the derivative across the lines at their ends is the
    // end tangent of the fitted arc, off by 10⁻⁵ rad: over the lever of the faces more than the tolerance of G1.
    let (world, _, round, result) = rebuilt([5, 5], [3, 1]);
    let missed: Vec<_> = result.expect("a round rebuilt").faces[0]
        .edges
        .iter()
        .filter_map(|e| e.missed.map(|missed| (e.edge, missed)))
        .collect();
    assert_eq!(missed.len(), 2);
    for (edge, (order, measured)) in missed {
        assert!(!arcs_of(&world, round).contains(&edge));
        assert_eq!(order, Continuity::G1);
        assert!(measured > 1e-6 && measured < 1e-4, "{measured}");
    }
    // A bilinear net cuts the arcs by their sagitta.
    let (world, _, round, result) = rebuilt([1, 1], [1, 1]);
    match result {
        Err(FreeformError::EdgeOff { edge, gap }) => {
            assert_eq!(edge, arcs_of(&world, round)[0]);
            assert!(gap > MAX_LOCAL_TOL);
        }
        other => panic!("an arc off its face, got {other:?}"),
    }
}

#[test]
fn an_order_the_net_cannot_carry_misses_the_continuity_and_one_it_can_holds() {
    // G2 from the plane to the round asks a curvature of 1/4 across: a bilinear net has none, a quintic one has.
    let mut world = World::new();
    let (_, plane, _, shared) = plane_and_round(&mut world);
    let mut asked = spec(vec![plane], [1, 1], [1, 1]);
    asked.conditions.insert(shared, Some(Continuity::G2));
    let report = world.freeform(&asked).expect("a miss is reported, not refused");
    let held = report.faces[0]
        .edges
        .iter()
        .find(|e| e.edge == shared)
        .expect("the shared edge");
    let (order, measured) = held.missed.expect("G2 missed");
    assert_eq!(order, Continuity::G2);
    assert!((measured - 0.25).abs() < 1e-6, "{measured}");
    assert_eq!(held.joint.expect("measured").curvature, measured);
    let mut world = World::new();
    let (body, plane, _, shared) = plane_and_round(&mut world);
    let mut asked = spec(vec![plane], [5, 5], [1, 1]);
    asked.conditions.insert(shared, Some(Continuity::G2));
    let pulled = EdgeJoint {
        tension: 1.5,
        fullness: 0.5,
        ..EdgeJoint::NONE
    };
    asked.joints.insert(shared, pulled);
    let report = world.freeform(&asked).expect("G2 held");
    assert!(report.faces[0].edges.iter().all(|e| e.missed.is_none()));
    checked(&mut world, body);
    assert_eq!(world.edge(shared).missed_continuity(Continuity::G2, 16), Ok(None));
    // The open Edges were free: they lie on the new Face exactly, with no tolerance.
    for condition in report.faces[0].edges.iter().filter(|e| e.edge != shared) {
        assert_eq!(condition.used, None);
        assert!(matches!(world.edge(condition.edge).curve(), Curve::Surface(_)));
        assert_eq!(world.edge(condition.edge).tol(), None);
    }
}

#[test]
fn two_rebuilt_faces_meet_on_the_mean_of_both_in_any_order() {
    let rebuilt = |order: [usize; 2]| {
        let mut world = World::new();
        let (body, plane, round, shared) = plane_and_round(&mut world);
        let faces = [plane, round];
        let mut asked = spec(order.map(|k| faces[k]).to_vec(), [5, 5], [3, 3]);
        asked.conditions.insert(shared, Some(Continuity::G1));
        world.freeform(&asked).expect("both rebuilt");
        checked(&mut world, body);
        assert!(world.edge(shared).is_smooth());
        (net(&world, plane), net(&world, round))
    };
    let (a, b) = (rebuilt([0, 1]), rebuilt([1, 0]));
    assert_eq!(a.0.points(), b.0.points());
    assert_eq!(a.1.points(), b.1.points());
}

#[test]
fn conditions_and_directions_are_checked_against_the_chosen_faces() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0));
    let (top, bottom) = (facing(&world, body, Vec3::Z), facing(&world, body, -Vec3::Z));
    let of = |face: FaceId| world.face(face).lanes().next().expect("a lane").edge().id();
    let (on_top, on_bottom) = (of(top), of(bottom));
    // A shared Edge cannot be free.
    let mut asked = spec(vec![top], [3, 3], [1, 1]);
    asked.conditions.insert(on_top, None);
    assert_eq!(
        world.clone().freeform(&asked).map(|_| ()),
        Err(FreeformError::FreeOnSharedEdge { edge: on_top })
    );
    // The direction must be an Edge of the Face; it is the first Edge of the first side.
    let mut asked = spec(vec![top], [3, 3], [1, 1]);
    asked.direction = Some(on_bottom);
    assert_eq!(
        world.clone().freeform(&asked).map(|_| ()),
        Err(FreeformError::DirectionNotOnFace { edge: on_bottom })
    );
    asked.direction = Some(on_top);
    asked.conditions.insert(on_bottom, Some(Continuity::G1));
    let report = world.freeform(&asked).expect("a plane rebuilt");
    assert_eq!(report.faces[0].direction, on_top);
    // A condition on an Edge of no chosen Face is not used.
    assert_eq!(report.unused, vec![on_bottom]);
}

#[test]
fn equal_pairs_of_sides_need_a_direction_or_the_same_space_both_ways() {
    // A square turned by 45° in the parameter plane: both pairs of sides change u alike.
    let diamond = [(1.0, 0.0), (2.0, 1.0), (1.0, 2.0), (0.0, 1.0)];
    let mut world = World::new();
    let (_, face) = flat(&mut world, &diamond);
    assert_eq!(
        world.clone().freeform(&spec(vec![face], [3, 2], [1, 1])).map(|_| ()),
        Err(FreeformError::DirectionAmbiguous { face })
    );
    let report = world
        .freeform(&spec(vec![face], [3, 3], [1, 1]))
        .expect("the first side");
    assert_eq!(report.faces[0].direction, report.faces[0].edges[0].edge);
}

#[test]
fn a_partial_side_of_a_trimmed_net_holds_the_position_and_the_first_derivative() {
    let mut world = World::new();
    let (_, face) = flat(
        &mut world,
        &[(1.0, 0.0), (3.0, 0.0), (4.0, 1.0), (4.0, 3.0), (0.0, 3.0), (0.0, 1.0)],
    );
    let bottom = world
        .face(face)
        .lanes()
        .find(|l| l.start_uv().y == 0.0 && l.end_uv().y == 0.0)
        .expect("the lower side")
        .edge()
        .id();
    let mut request = spec(vec![face], [3, 3], [1, 1]);
    request.conditions.insert(bottom, Some(Continuity::G1));
    let result = world
        .freeform(&request)
        .expect("hold the middle half, with a free interval at each end");
    let held = &result.faces[0];
    assert_eq!(held.bound.iter().filter(|&&b| b).count(), 8);
    assert_eq!(held.edges.iter().filter(|e| e.used.is_some()).count(), 1);
    let edge = world.edge(bottom);
    assert!(edge.deviation() < 1e-12);
    assert!(world.check_topology(CheckScope::Operation).is_empty());
}

#[test]
fn a_triangle_can_hold_a_box_side_but_an_interior_constraint_and_a_winding_tube_need_other_maps() {
    let mut world = World::new();
    let (_, triangle) = flat(&mut world, &[(0.0, 0.0), (4.0, 0.0), (0.0, 3.0)]);
    let mut request = spec(vec![triangle], [3, 3], [1, 1]);
    let edges: Vec<_> = world.face(triangle).lanes().map(|l| l.edge().id()).collect();
    for direction in std::iter::once(None).chain(edges.iter().copied().map(Some)) {
        let mut rebuilt = world.clone();
        request.direction = direction;
        let result = rebuilt.freeform(&request).expect("three trims in a box");
        assert!(result.faces[0].bound.iter().all(|&b| !b));
        assert_eq!(result.faces[0].direction, direction.unwrap_or(edges[0]));
        for &id in &edges {
            let e = world.edge(id);
            let image = rebuilt.edge(id);
            for t in [e.t0(), (e.t0() + e.t1()) / 2.0, e.t1()] {
                assert!(e.curve().eval(t).dist(image.curve().eval(t)) < 1e-12);
            }
        }
        assert!(rebuilt.check_topology(CheckScope::Operation).is_empty());
    }
    request.direction = None;
    request.conditions.insert(edges[0], Some(Continuity::G0));
    let mut rebuilt = world.clone();
    let result = rebuilt
        .freeform(&request)
        .expect("the bottom Edge occupies a whole side");
    assert_eq!(result.faces[0].bound.iter().filter(|&&b| b).count(), 4);
    assert!(rebuilt.check_topology(CheckScope::Operation).is_empty());
    request.conditions.clear();
    request.conditions.insert(edges[1], Some(Continuity::G0));
    assert_eq!(
        world.freeform(&request).map(|_| ()),
        Err(FreeformError::NoChart {
            face: triangle,
            reason: NoChartReason::BoxMap
        })
    );
    let mut world = World::new();
    let body = tube(&mut world, 1, 5.0, 0.0, 10.0);
    let mantle = world.body(body).faces().next().expect("the mantle").id();
    assert_eq!(
        world.freeform(&spec(vec![mantle], [3, 3], [1, 1])).map(|_| ()),
        Err(FreeformError::NoChart {
            face: mantle,
            reason: NoChartReason::Tube
        })
    );
}

#[test]
fn free_edges_and_their_corners_follow_an_edit_and_a_held_one_stays() {
    let mut world = World::new();
    let (body, face) = flat(&mut world, &[(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)]);
    let space = NetSpace {
        degree: [3, 3],
        spans: [1, 1],
    };
    // The first side runs along x from the origin: node (0, 0) is the corner at the origin.
    let first = world.face(face).lanes().map(|l| l.edge()).find(|e| {
        let (a, b) = (e.curve().eval(e.t0()), e.curve().eval(e.t1()));
        a.y.abs() < 1e-12 && b.y.abs() < 1e-12
    });
    let first = first.expect("the side along x").id();
    let held = world.face(face).lanes().map(|l| l.edge()).find(|e| {
        let (a, b) = (e.curve().eval(e.t0()), e.curve().eval(e.t1()));
        (a.y - 3.0).abs() < 1e-12 && (b.y - 3.0).abs() < 1e-12
    });
    let held = held.expect("the side at y = 3").id();
    let curve = world.edge(held).curve().clone();
    let mut asked = spec(vec![face], [3, 3], [1, 1]);
    asked.direction = Some(first);
    asked.conditions.insert(held, Some(Continuity::G0));
    edit(&mut asked, face, entry(space, vec![[0, 0]], Vec3::Z));
    let report = world.freeform(&asked).expect("an edited sheet");
    checked(&mut world, body);
    let surface = net(&world, face);
    assert!(surface.eval(0.0, 0.0).coincides(Vec3::Z, 1e-12));
    let corner = world
        .body(body)
        .vertices()
        .find(|v| v.point().coincides(Vec3::Z, 1e-12));
    assert!(corner.is_some(), "the corner moved with the net");
    assert_eq!(world.edge(held).curve(), &curve);
    assert_eq!(report.faces[0].entries[0].kept, Some(1.0));
    // The held side binds its row, the edit only the corner away from it.
    assert!(report.faces[0].bound.iter().filter(|&&b| b).count() == 4);
}

#[test]
fn an_edit_keeps_the_bound_control_points_and_reports_the_share_it_kept() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0));
    let top = facing(&world, body, Vec3::Z);
    let space = NetSpace {
        degree: [3, 3],
        spans: [1, 1],
    };
    let mut asked = spec(vec![top], [3, 3], [1, 1]);
    edit(&mut asked, top, entry(space, vec![[0, 0], [1, 1]], Vec3::Z * 0.5));
    let report = world.freeform(&asked).expect("an edited top");
    checked(&mut world, body);
    let face = &report.faces[0];
    let (bound, free) = (0, 4 + 1);
    assert!(face.bound[bound] && !face.bound[free]);
    let (base, now) = (face.base.points(), net(&world, top));
    assert_eq!(now.points()[bound], base[bound]);
    assert!(now.points()[free].coincides(base[free] + Vec3::Z * 0.5, 1e-12));
    let kept = face.entries[0].kept.expect("an entry that moves");
    assert!((kept - pm_numerics::sqrt(0.5)).abs() < 1e-12, "{kept}");
}

#[test]
fn an_edit_that_folds_the_net_or_drives_it_through_the_body_fails() {
    let mut world = World::new();
    let (_, face) = flat(&mut world, &[(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)]);
    let space = NetSpace {
        degree: [3, 3],
        spans: [1, 1],
    };
    let mut asked = spec(vec![face], [3, 3], [1, 1]);
    edit(&mut asked, face, entry(space, vec![[1, 1]], Vec3::X));
    edit(&mut asked, face, entry(space, vec![[1, 1]], Vec3::X * 20.0));
    assert_eq!(
        world.freeform(&asked).map(|_| ()),
        Err(FreeformError::Folds { face, entry: Some(1) })
    );
    // The middle of the top of a block pushed below its bottom.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0));
    let (top, bottom) = (facing(&world, body, Vec3::Z), facing(&world, body, -Vec3::Z));
    let space = NetSpace {
        degree: [3, 3],
        spans: [3, 3],
    };
    let mut asked = spec(vec![top], [3, 3], [3, 3]);
    let middle = (1..5).flat_map(|i| (1..5).map(move |j| [i, j])).collect();
    edit(&mut asked, top, entry(space, middle, -Vec3::Z * 6.0));
    match world.freeform(&asked) {
        Err(FreeformError::Crosses { face, other }) => {
            assert!([face, other] == [top, bottom] || [face, other] == [bottom, top])
        }
        other => panic!("the top through the bottom, got {other:?}"),
    }
}

/// The radius of the cylinder of [`beside`].
const BESIDE_RADIUS: f64 = 5.0;

/// The sheet [0, 4] × [0, 3] of z = 0 ([`flat`]) and beside it one of the cylinder of [`BESIDE_RADIUS`] about the line
/// x = 5, z = −4 along y, from its top line x = 5, z = 1 half a radian down towards +x and over `y`. Returns the flat
/// Face, its Edge at x = 4, that at y = 0, and the Edge of the cylinder on its top line.
fn beside(world: &mut World, y: (f64, f64), facing: Facing) -> (FaceId, EdgeId, EdgeId, EdgeId) {
    let (_, face) = flat(world, &[(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)]);
    let frame = Frame::new(Vec3::new(5.0, 0.0, -4.0), Vec3::Y, Vec3::Z).expect("not parallel");
    let corners = [(0.0, y.0), (0.5, y.0), (0.5, y.1), (0.0, y.1)].map(|(u, v)| Vec2::new(u, v));
    let body = world
        .surface_sheet(
            Surface::Cylinder(Cylinder::new(frame, BESIDE_RADIUS)),
            &[corners.to_vec()],
            facing,
            name(Token::Face, 2),
            name(Token::Body, 2),
        )
        .expect("corners apart");
    let other = world.body(body).faces().next().expect("one face").id();
    let at = |face: FaceId, holds: &dyn Fn(Vec3) -> bool| {
        let mut lanes = world.face(face).lanes().map(|l| l.edge());
        let found = lanes.find(|e| holds(e.curve().eval(e.t0())) && holds(e.curve().eval(e.t1())));
        found.expect("a side there").id()
    };
    let right = at(face, &|p| (p.x - 4.0).abs() < 1e-9);
    let front = at(face, &|p| p.y.abs() < 1e-9);
    let top = at(other, &|p| (p.x - 5.0).abs() < 1e-9);
    (face, right, front, top)
}

/// A joint to all or a part of `edge`.
fn to(edge: EdgeId, part: TargetPart) -> EdgeJoint {
    EdgeJoint {
        target: Some(JointTarget { edge, part: Some(part) }),
        ..EdgeJoint::NONE
    }
}

#[test]
fn an_open_edge_is_brought_to_a_face_beside_it_and_continues_it() {
    let cases = [
        (TargetPart::Whole, (0.0, 3.0), Facing::Outward, (0.0, 3.0)),
        (TargetPart::Whole, (-1.0, 5.0), Facing::Inward, (-1.0, 5.0)),
        (TargetPart::Beside, (-1.0, 5.0), Facing::Outward, (0.0, 3.0)),
    ];
    for (part, y, facing, expected) in cases {
        let mut world = World::new();
        let (face, right, front, top) = beside(&mut world, y, facing);
        let mut asked = spec(vec![face], [5, 3], [1, 1]);
        asked.direction = Some(front);
        asked.conditions.insert(right, Some(Continuity::G2));
        asked.joints.insert(right, to(top, part));
        let report = world.freeform(&asked).expect("brought to the cylinder");
        name_all(&mut world);
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        let found = report.faces[0]
            .edges
            .iter()
            .find(|e| e.edge == right)
            .expect("the edge");
        assert_eq!(
            (found.target, found.missed),
            (Some(top), None),
            "{part:?}, {facing:?}: {found:?}"
        );
        let joint = found.joint.expect("measured");
        assert!(
            joint.gap < 1e-9 && joint.angle < 1e-9 && joint.curvature < 1e-9,
            "{joint:?}"
        );
        let surface = net(&world, face);
        for (t, along) in [(0.0, expected.0), (1.0, expected.1)] {
            assert!(surface.eval(1.0, t).coincides(Vec3::new(5.0, along, 1.0), 1e-9));
        }
        // The Edge and its Vertices went along, and the opposite side stayed where it was.
        let edge = world.edge(right);
        assert!((edge.curve().eval(edge.t0()).x - 5.0).abs() < 1e-9 && edge.tol().is_none());
        assert!(edge.start().expect("a vertex").point().z > 0.9);
        assert!(surface.eval(0.0, 0.5).coincides(Vec3::new(0.0, 1.5, 0.0), 1e-12));
    }
}

#[test]
fn a_target_a_net_cannot_follow_is_measured_and_one_that_cannot_be_is_refused() {
    let mut world = World::new();
    let (face, right, front, top) = beside(&mut world, (0.0, 3.0), Facing::Outward);
    let mut asked = spec(vec![face], [1, 1], [1, 1]);
    asked.direction = Some(front);
    asked.conditions.insert(right, Some(Continuity::G2));
    asked.joints.insert(right, to(top, TargetPart::Whole));
    let report = world.clone().freeform(&asked).expect("reported");
    let found = report.faces[0]
        .edges
        .iter()
        .find(|e| e.edge == right)
        .expect("the edge");
    // The two rows of a bilinear net lie on the target and in its tangent plane; a third to bend by is not there.
    let curvature = 1.0 / BESIDE_RADIUS;
    assert!(
        matches!(found.missed, Some((Continuity::G2, missed)) if (missed - curvature).abs() < 1e-9),
        "{found:?}"
    );
    let refusal = |world: &World, asked: &FreeformSpec| match world.clone().freeform(asked) {
        Err(FreeformError::TargetRefused { reason, .. }) => reason,
        other => panic!("refused, got {other:?}"),
    };
    // An Edge of the Face itself, and one that lies all beyond the end.
    asked.joints.insert(right, to(front, TargetPart::Whole));
    assert_eq!(refusal(&world, &asked), TargetReason::OnRebuilt);
    let mut far = World::new();
    let (face, right, _, top) = beside(&mut far, (10.0, 12.0), Facing::Outward);
    let mut asked = spec(vec![face], [3, 3], [1, 1]);
    asked.joints.insert(right, to(top, TargetPart::Beside));
    assert_eq!(refusal(&far, &asked), TargetReason::NothingBeside);
    // An Edge of a solid has a neighbour it would come off.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0));
    let (upper, lower) = (facing(&world, body, Vec3::Z), facing(&world, body, -Vec3::Z));
    let of = |face: FaceId| world.face(face).lanes().next().expect("a lane").edge().id();
    let mut asked = spec(vec![upper], [3, 3], [1, 1]);
    asked.joints.insert(of(upper), to(of(lower), TargetPart::Whole));
    assert_eq!(refusal(&world, &asked), TargetReason::Shared);
}

#[test]
fn a_face_of_five_corners_is_shaped_over_four_picked_ones() {
    let mut world = World::new();
    let (body, face) = flat(
        &mut world,
        &[(0.0, 0.0), (4.0, 0.0), (5.0, 1.5), (4.0, 3.0), (0.0, 3.0)],
    );
    let at = |world: &World, x: f64, y: f64| -> VertexId {
        let mut vertices = world.body(body).vertices();
        let found = vertices.find(|v| v.point().coincides(Vec3::new(x, y, 0.0), 1e-9));
        found.expect("a corner there").id()
    };
    let corners = [(4.0, 3.0), (0.0, 0.0), (4.0, 0.0), (0.0, 3.0)].map(|(x, y)| at(&world, x, y));
    let mut asked = spec(vec![face], [3, 3], [1, 1]);
    asked.corners = Some(corners);
    let mut wrong = asked.clone();
    wrong.corners = Some([corners[0], corners[0], corners[1], corners[2]]);
    assert_eq!(
        world.clone().freeform(&wrong).map(|_| ()),
        Err(FreeformError::CornersNotOnFace { face })
    );
    let report = world.freeform(&asked).expect("four sides, one of two edges");
    assert_eq!(report.faces[0].edges.len(), 5);
    let surface = net(&world, face);
    let ends: Vec<Vec3> = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
        .map(|(s, t)| surface.eval(s, t))
        .to_vec();
    for corner in corners {
        let point = world.vertex(corner).point();
        assert!(
            ends.iter().any(|end| end.coincides(point, 1e-9)),
            "a corner of the net at {point:?}"
        );
    }
    assert!(report.faces[0].deviation().largest.distance < 1e-9);
}

#[test]
fn every_face_takes_its_own_edits_and_reports_how_far_it_went() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0));
    let (top, bottom) = (facing(&world, body, Vec3::Z), facing(&world, body, -Vec3::Z));
    let space = NetSpace {
        degree: [3, 3],
        spans: [1, 1],
    };
    let inner = vec![[1, 1], [1, 2], [2, 1], [2, 2]];
    let mut asked = spec(vec![top, bottom], [3, 3], [1, 1]);
    edit(&mut asked, top, entry(space, inner.clone(), Vec3::Z * 0.8));
    edit(&mut asked, bottom, entry(space, inner, -Vec3::Z * 0.4));
    let report = world.freeform(&asked).expect("both edited");
    checked(&mut world, body);
    // The four inner control points weigh 9/16 in the middle.
    for (face, height) in report.faces.iter().zip([0.8, 0.4]) {
        assert!(
            (face.deviation().largest.distance - height * 9.0 / 16.0).abs() < 1e-6,
            "{:?}",
            face.deviation().largest
        );
        assert_eq!((face.entries.len(), face.own), (1, None));
    }
    // Rebuilt once more, the Face has a net of its own, and that net is what it gives.
    let again = world.freeform(&spec(vec![top], [3, 3], [1, 1])).expect("rebuilt again");
    assert_eq!(again.faces[0].own, Some(space));
    assert!(again.faces[0].deviation().largest.distance < 1e-9);
}

#[test]
fn the_lightest_net_is_straight_where_the_face_is_and_no_lighter_one_holds_the_tolerance() {
    const TOLERANCE: f64 = 1e-3;
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let (round, plane) = (round_of(&world, body), facing(&world, body, Vec3::Y));
    let of = |face: FaceId, tolerance: f64| {
        let asked = spec(vec![face], [3, 3], [1, 1]);
        world
            .lightest_net(face, &asked, tolerance)
            .expect("a face of four sides")
    };
    let flat = of(plane, TOLERANCE).expect("a plane");
    assert_eq!((flat.space.degree, flat.space.spans), ([1, 1], [1, 1]));
    let found = of(round, TOLERANCE).expect("a quarter cylinder");
    assert!(found.deviation.distance <= TOLERANCE + 1e-5);
    // The direction along the arcs needs the points, the one along the axis two.
    let along_arcs = arcs_of(&world, round).contains(&found.direction);
    let [first, second] = found.space.counts();
    let (arc, axis) = if along_arcs { (first, second) } else { (second, first) };
    assert_eq!(axis, 2);
    assert!((4..=8).contains(&arc), "{:?}", found.space);
    let coarse = of(round, 0.1).expect("a quarter cylinder");
    assert!(coarse.space.counts().iter().product::<usize>() < arc * axis);
}

/// A trough of 200 mm: the sheet between two arcs about (0, 40) of the radii 40 and 43 in the plane x-y, closed at both
/// ends by a radial line between two rounds of radius 1 that are tangent to the line and to the arcs, extruded along z.
/// Returns the body and the face of radius 40.
fn trough(world: &mut World) -> (BodyId, FaceId) {
    let centre = Vec3::new(0.0, 40.0, 0.0);
    // The angle of the radial line from −y, and a point at the angle `a` from −y on the side `sign`.
    let line = atan2(30.503548936860213, 40.0 - 14.124654547786864);
    let polar = |r: f64, a: f64, sign: f64| centre + Vec3::new(sign * r * sin(a), -r * cos(a), 0.0);
    let [inner, outer] = [41.0, 42.0].map(|r| line - asin(1.0 / r));
    let corners = |sign: f64| {
        [
            polar(40.0, inner, sign),
            polar(sqrt(41.0 * 41.0 - 1.0), line, sign),
            polar(sqrt(42.0 * 42.0 - 1.0), line, sign),
            polar(43.0, outer, sign),
        ]
    };
    let ([a, b, c, d], [e, f, g, h]) = (corners(1.0), corners(-1.0));
    let arc = |from: Vec3, to: Vec3, about: Vec3, r: f64, turn: f64, n: u32| {
        let x = (from - about).normalized().expect("apart");
        let frame = Frame::new(about, Vec3::Z * turn, x).expect("not parallel");
        let to = (to - about) * (1.0 / r);
        let angle = atan2(to.dot(x.cross(Vec3::Z) * -turn), to.dot(x));
        ProfileSegment {
            curve: Curve::Circle(Circle::new(frame, r)),
            t0: 0.0,
            t1: angle,
            direction: Direction::Along,
            name: name(Token::Arc, n),
        }
    };
    let segments = vec![
        // Counterclockwise: the outer arc from left to right, the right end, the inner arc back, the left end.
        arc(h, d, centre, 43.0, 1.0, 1),
        arc(d, c, polar(42.0, outer, 1.0), 1.0, 1.0, 2),
        segment(c, b, 3),
        arc(b, a, polar(41.0, inner, 1.0), 1.0, 1.0, 4),
        arc(a, e, centre, 40.0, -1.0, 5),
        arc(e, f, polar(41.0, inner, -1.0), 1.0, 1.0, 6),
        segment(f, g, 7),
        arc(g, h, polar(42.0, outer, -1.0), 1.0, 1.0, 8),
    ];
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let profile = ProfileLoop {
        segments,
        corners: vec![h, d, c, b, a, e, f, g],
    };
    let body = extruded_from(world, 1, frame, &[profile], 200.0);
    let face = facing(world, body, Vec3::Y);
    (body, face)
}

/// The Edges of the trough's Face of radius 40 along z, beside the rounds.
fn beside_rounds(world: &World, face: FaceId) -> [EdgeId; 2] {
    let edges = world.face(face).lanes().map(|l| l.edge());
    let lines: Vec<EdgeId> = edges
        .filter(|e| !matches!(e.curve(), Curve::Circle(_)))
        .map(|e| e.id())
        .collect();
    lines.try_into().expect("two edges along the trough")
}

/// The Freeform of the trough's Face of radius 40 with `spans` quintic spans along the arc, `edges` held to `order`.
fn rebuilt_trough(world: &World, face: FaceId, spans: usize, edges: &[EdgeId], order: Continuity) -> FreeformSpec {
    let mut asked = spec(vec![face], [5, 3], [spans, 1]);
    asked.direction = Some(arcs_of(world, face)[0]);
    asked.conditions.extend(edges.iter().map(|&edge| (edge, Some(order))));
    asked
}

#[test]
fn a_net_that_folds_for_g2_beside_a_round_names_the_edge_and_that_its_ends_rule_it_out() {
    let mut world = World::new();
    let (_, face) = trough(&mut world);
    for edge in beside_rounds(&world, face) {
        let asked = rebuilt_trough(&world, face, 1, &[edge], Continuity::G2);
        assert_eq!(
            world.clone().freeform(&asked).expect_err("a net that folds"),
            FreeformError::EdgeFolds {
                face,
                edge,
                order: Continuity::G2,
                ends_differ: true,
            }
        );
        // What the error is for: with G1 for this Edge the net is there.
        let helped = rebuilt_trough(&world, face, 1, &[edge], Continuity::G1);
        world.clone().freeform(&helped).expect("a net with G1");
    }
}

#[test]
fn no_number_of_spans_gives_g2_where_a_kept_edge_bends_otherwise_than_the_round() {
    // The arcs of radius 40 at the ends stay: there the net bends by 1/40 towards the normal, the round by 1 away.
    let missed_at_ends = 1.0 + 1.0 / 40.0;
    for spans in [16, 50] {
        let mut world = World::new();
        let (_, face) = trough(&mut world);
        let edges = beside_rounds(&world, face);
        let asked = rebuilt_trough(&world, face, spans, &edges, Continuity::G2);
        let report = world.freeform(&asked).expect("enough spans for a regular net");
        for edge in edges {
            let of = report.faces[0].edges.iter().find(|e| e.edge == edge).expect("its edge");
            let (order, by) = of.missed.expect("G2 missed at the ends");
            assert_eq!(order, Continuity::G2);
            assert!((by - missed_at_ends).abs() < 1e-6, "{spans} spans miss G2 by {by}");
        }
    }
}

#[test]
fn the_ends_of_an_edge_agree_where_the_curves_run_on_with_the_same_curvature() {
    // A cylinder in two halves: the arcs at the ends of their common edges continue each other.
    let mut world = World::new();
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let circle = Curve::Circle(Circle::new(frame, 10.0));
    let half = |from: f64, n: u32| ProfileSegment {
        curve: circle.clone(),
        t0: from,
        t1: from + PI,
        direction: Direction::Along,
        name: name(Token::Arc, n),
    };
    let profile = ProfileLoop {
        segments: vec![half(0.0, 1), half(PI, 2)],
        corners: vec![Vec3::X * 10.0, Vec3::X * -10.0],
    };
    let body = extruded_from(&mut world, 1, frame, &[profile], 20.0);
    let seams = world.body(body).edges().filter(|e| matches!(e.curve(), Curve::Line(_)));
    let mut lanes = 0;
    for lane in seams.flat_map(|e| e.lanes()) {
        assert!(!ends_differ(lane, &spec(vec![lane.face().id()], [5, 3], [1, 1])));
        lanes += 1;
    }
    assert_eq!(lanes, 4);
    let (_, face) = trough(&mut world);
    let edge = beside_rounds(&world, face)[0];
    let mut lanes = world.edge(edge).lanes().filter(|l| l.face().id() == face);
    let lane = lanes.next().expect("its lane on the face");
    assert!(ends_differ(lane, &rebuilt_trough(&world, face, 1, &[], Continuity::G2)));
    // Not decided where the round is rebuilt too, and no matter of the curvature at the sharp edges of the ends.
    let round = world.edge(edge).lanes().map(|l| l.face().id()).find(|&f| f != face);
    let both = vec![face, round.expect("the round")];
    assert!(!ends_differ(lane, &spec(both, [5, 3], [1, 1])));
    let sharp = lane.next();
    assert!(!ends_differ(sharp, &spec(vec![face], [5, 3], [1, 1])));
}

#[test]
fn the_edges_of_a_freeform_are_known_with_their_conditions_whether_its_net_is_or_not() {
    let mut world = World::new();
    let (_, face) = trough(&mut world);
    let edges = beside_rounds(&world, face);
    // A net that is there: the edges of its report, in its order.
    let asked = rebuilt_trough(&world, face, 1, &edges[..1], Continuity::G1);
    let choices = world.freeform_edges(&asked);
    let report = world.clone().freeform(&asked).expect("a net with G1");
    let reported = report.faces[0].edges.iter().map(|e| FreeformEdgeChoice {
        edge: e.edge,
        default: e.default,
        used: e.used,
        side: e.side,
    });
    assert_eq!(choices, reported.collect::<Vec<_>>());

    // One that is not: the same edges, one with what is asked of it.
    let failing = rebuilt_trough(&world, face, 1, &edges[..1], Continuity::G2);
    world.clone().freeform(&failing).expect_err("a net that folds");
    let expected = choices.iter().map(|choice| FreeformEdgeChoice {
        used: if choice.edge == edges[0] {
            Some(Continuity::G2)
        } else {
            choice.used
        },
        ..*choice
    });
    assert_eq!(world.freeform_edges(&failing), expected.collect::<Vec<_>>());

    // Without the four sides of a net (a direction that is no edge of the face): every edge, on no side.
    let round = world.edge(edges[0]).lanes().map(|l| l.face()).find(|f| f.id() != face);
    let mut elsewhere = round.expect("the round").lanes().map(|l| l.edge().id());
    let mut astray = asked.clone();
    astray.direction = elsewhere.find(|e| world.face(face).lanes().all(|l| l.edge().id() != *e));
    let choices = world.freeform_edges(&astray);
    assert_eq!(choices.len(), 4);
    assert!(choices.iter().all(|choice| choice.side.is_none()));
}
