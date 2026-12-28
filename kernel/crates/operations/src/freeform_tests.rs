//! Tests of the operation Freeform: the rows of the table of cases of the feature that the operation decides.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, PI};
use std::sync::Arc;

use pm_analysis::MissedOrder;
use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::{EditEntry, EditFrame, NetSpace};
use pm_geometry::{
    Circle, Continuity, Curve, CurveEval, Cylinder, Frame, JOINT_LIMITS, KnotVector, Line2, NurbsCurve, NurbsSurface,
    PCurve, PCurveEval, Plane, Surface, SurfaceEval,
};
use pm_naming::{Name, Token};
use pm_numerics::{
    LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Vec2, Vec3, asin, atan2, cos, part_bounds, sin, sqrt,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, Direction, EdgeId, FaceId, Facing, LaneRef, VertexId, World};

use crate::boolean_tests::{block, extruded_from, name_all, tube};
use crate::freeform::ends_differ;
use crate::meownurbs_tests::{line, named};
use crate::prelude::*;
use crate::tests::segment;
use crate::{
    BoundaryCurve, EdgeJoint, EdgeMiss, FREEFORM_MAX_SPANS, FreeformEdge, FreeformEdgeChoice, FreeformError,
    FreeformFace, FreeformFaceEdits, FreeformReport, FreeformSpace, FreeformSpec, JointTarget, MeowPiece, MeowSource,
    NoChartReason, ProfileLoop, ProfileSegment, TargetPart, TargetReason,
};

fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

/// A Freeform of `faces` into nets of `degree` and `spans`, without direction, conditions or edits.
fn spec(faces: Vec<FaceId>, degree: [usize; 2], spans: [usize; 2]) -> FreeformSpec {
    FreeformSpec::new(faces, NetSpace { degree, spans })
}

/// A Freeform of `faces` into nets of `degree` within `tolerance`, without direction, conditions or edits.
fn spec_within(faces: Vec<FaceId>, degree: [usize; 2], tolerance: f64) -> FreeformSpec {
    FreeformSpec {
        space: FreeformSpace::Tolerance { degree, tolerance },
        ..spec(faces, degree, [1, 1])
    }
}

/// The spans of a net per direction.
fn spans_of(net: &NurbsSurface) -> [usize; 2] {
    [net.u_knots(), net.v_knots()].map(|knots| knots.intervals().count())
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
pub(crate) fn rounded_block(world: &mut World) -> BodyId {
    rounded_block_of(world, 15.0)
}

/// The block of [`rounded_block`] with the height `height`.
fn rounded_block_of(world: &mut World, height: f64) -> BodyId {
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
        height,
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
    // In fewer spans the arcs still lie within their tolerance, but the derivative across the lines at their ends is
    // the end tangent of the fitted arc. In three it is off by 10⁻⁵ rad, which parts the faces over their size by more
    // than the lines are off and by less than an edge may be: that becomes the tolerance of the lines, and they are
    // smooth.
    let (mut world, body, round, result) = rebuilt([5, 5], [3, 1]);
    let report = result.expect("within the limits");
    checked(&mut world, body);
    for condition in &report.faces[0].edges {
        let edge = world.edge(condition.edge);
        let is_line = !arcs_of(&world, round).contains(&condition.edge);
        assert_eq!(condition.missed, []);
        assert_eq!(edge.is_smooth(), is_line);
        if is_line {
            let (tolerance, gap) = (edge.tolerance(), edge.deviation());
            assert!(tolerance > 1e-4 && tolerance < MAX_LOCAL_TOL, "{tolerance}");
            assert!(gap < 1e-5, "{gap}");
        }
    }
    // In two it is off by 7 · 10⁻⁵ rad: more than an edge may hold and less than the limit of a rebuild. The lines are
    // accepted, not smooth, and the angle is told; their tolerance stays how far they are off.
    let (mut world, body, round, result) = rebuilt([5, 5], [2, 1]);
    let report = result.expect("within the limits");
    checked(&mut world, body);
    for condition in &report.faces[0].edges {
        assert!(!world.edge(condition.edge).is_smooth());
        if arcs_of(&world, round).contains(&condition.edge) {
            assert_eq!(condition.missed, []);
            continue;
        }
        let [MissedOrder { order, value, gap, .. }] = condition.missed[..] else {
            panic!("one order missed, got {:?}", condition.missed);
        };
        assert_eq!(order, Continuity::G1);
        assert!(value > 1e-5 && value < 1e-4 && gap > MAX_LOCAL_TOL, "{value}, {gap}");
        assert!(world.edge(condition.edge).tolerance() < 1e-4);
    }
}

/// The Faces, Edges and Vertices of `body`.
fn counts(world: &World, body: BodyId) -> [usize; 3] {
    let body = world.body(body);
    [body.faces().count(), body.edges().count(), body.vertices().count()]
}

/// Asserts that `face` of the report came off as the only Face of its Body: every Edge goes with the net and no control
/// point is bound. Returns the Edge the net leaves the farthest and its gap.
fn came_off(world: &World, face: &FreeformFace) -> EdgeMiss {
    let miss = face.off.expect("the Face came off");
    assert!(miss.gap > miss.most, "{miss:?}");
    let body = world.face(face.face).body();
    assert_eq!((body.kind(), body.faces().count()), (BodyKind::Sheet, 1));
    assert!(face.edges.iter().all(|edge| edge.follows));
    assert!(face.bound.iter().all(|bound| !bound));
    assert!(body.edges().all(|edge| edge.lanes().count() == 1));
    miss
}

/// The order and the value of the first order an Edge of the report misses.
fn first_missed(face: &FreeformFace, edge: EdgeId) -> Option<(Continuity, f64)> {
    let condition = face.edges.iter().find(|e| e.edge == edge).expect("an Edge of the Face");
    condition.missed.first().map(|missed| (missed.order, missed.value))
}

#[test]
fn a_face_of_a_solid_whose_net_misses_a_shared_edge_comes_off_as_an_unknit_takes_it_off() {
    // A straight row lies at least half the sagitta of an arc, 4 (1 − cos 45°), off it somewhere. The nearest one lies
    // between the arc and its chord, so its ends leave the Vertices, and with them the rows between the ends the lines.
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let round = round_of(&world, body);
    let arcs = arcs_of(&world, round);
    name_all(&mut world);
    let mut parted = world.clone();
    let taken = parted.unknit(&[round], false, Name::clone);
    let report = world.freeform(&spec(vec![round], [1, 1], [1, 1])).expect("a sheet");
    let face = &report.faces[0];
    let miss = came_off(&world, face);
    assert!(arcs.contains(&miss.edge));
    let sagitta = 4.0 * (1.0 - cos(FRAC_PI_2 / 2.0));
    for condition in &face.edges {
        let (order, gap) = first_missed(face, condition.edge).expect("the net leaves every Edge");
        assert_eq!(order, Continuity::G0);
        let least = if arcs.contains(&condition.edge) {
            sagitta / 2.0
        } else {
            MAX_LOCAL_TOL
        };
        assert!(gap > least && gap < sagitta, "{gap} against {sagitta}");
    }
    // The topology and the names are those of an unknit.
    let sheet = world.face(round).body().id();
    assert_eq!(report.sheets, [sheet]);
    assert_eq!(world.body(body).kind(), BodyKind::Sheet);
    assert_eq!(counts(&world, body), counts(&parted, body));
    assert_eq!(counts(&world, sheet), counts(&parted, taken[0]));
    let names = |world: &World, body: BodyId| {
        let mut names: Vec<_> = world.body(body).edges().map(|e| e.name().cloned()).collect();
        names.sort();
        names
    };
    assert_eq!(names(&world, sheet), names(&parted, taken[0]));
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    for body in [body, sheet] {
        assert_eq!(world.deep_check(Some(body)), vec![]);
    }
}

#[test]
fn an_open_edge_the_net_misses_goes_with_it_and_the_face_stays() {
    // The end of a barrel with the flat side opposite its arc: the arc is open, the line to the side shared and met.
    let mut world = World::new();
    let body = barrel(&mut world, 20.0, None);
    let (end, side) = (facing(&world, body, Vec3::Z), facing(&world, body, Vec3::Y));
    let others = world.body(body).faces().map(|f| f.id());
    let others: Vec<FaceId> = others.filter(|&f| f != end && f != side).collect();
    assert_eq!(world.delete_faces(&others), vec![body]);
    let edges: Vec<EdgeId> = world.face(end).lanes().map(|lane| lane.edge().id()).collect();
    let find = |is: &dyn Fn(EdgeId) -> bool| edges.iter().copied().find(|&edge| is(edge)).expect("one Edge");
    let arc = find(&|edge| matches!(world.edge(edge).curve(), Curve::Circle(_)));
    let shared = find(&|edge| world.edge(edge).lanes().count() == 2);
    let mut asked = spec(vec![end], [1, 1], [1, 1]);
    asked.conditions = [(arc, Some(Continuity::G0))].into();
    let mut alone = world.clone();
    let report = world.freeform(&asked).expect("the arc goes with the net");
    checked(&mut world, body);
    let face = &report.faces[0];
    assert!(face.off.is_none() && report.sheets.is_empty());
    assert_eq!(counts(&world, body)[0], 2);
    let of_edge = |edge: EdgeId| face.edges.iter().find(|e| e.edge == edge).expect("an Edge of the Face");
    assert!(of_edge(arc).follows && of_edge(arc).left.is_some_and(|gap| gap > 1.0));
    assert_eq!(first_missed(face, arc).map(|missed| missed.0), Some(Continuity::G0));
    assert!(!of_edge(shared).follows && of_edge(shared).left.is_none());
    // Its rows stay bound: the condition still says what the net aims at.
    assert!(face.bound.iter().all(|&bound| bound));
    // The only Face of its Body has nothing to come off from either.
    alone.delete_faces(&[side]);
    let report = alone.freeform(&asked).expect("the arc goes with the net");
    checked(&mut alone, body);
    assert!(report.faces[0].off.is_none() && report.sheets.is_empty());
    assert_eq!(alone.face(end).body().id(), body);
}

/// A block 20 wide whose sides y = 0 and y = 10 bulge outwards as arcs of the radii `below` and `above`; without
/// `above` that side is flat.
fn barrel(world: &mut World, below: f64, above: Option<f64>) -> BodyId {
    barrel_of(world, (below, above), 5.0, None)
}

/// The block of [`barrel`], `height` high; with `short` the arc of the side y = 0 is divided into three on one circle,
/// of which the middle one begins at the share `short.0` of the whole and is `short.1` long.
fn barrel_of(world: &mut World, (below, above): (f64, Option<f64>), height: f64, short: Option<(f64, f64)>) -> BodyId {
    let half = 10.0;
    let p = [(0.0, 0.0), (20.0, 0.0), (20.0, 10.0), (0.0, 10.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    // The parts of an arc between the shares `from` and `to`, with the point at its start.
    let arc = |radius: f64, chord: f64, side: f64, [from, to]: [f64; 2], n: u32| {
        let centre = Vec3::new(
            half,
            chord - side * pm_numerics::sqrt(radius * radius - half * half),
            0.0,
        );
        let (middle, opening) = (side * FRAC_PI_2, pm_numerics::asin(half / radius));
        let at = |share: f64| middle + opening * (2.0 * share - 1.0);
        let circle = Circle::new(Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel"), radius);
        let start = circle.eval(at(from));
        let segment = ProfileSegment {
            curve: Curve::Circle(circle),
            t0: at(from),
            t1: at(to),
            direction: Direction::Along,
            name: name(Token::Arc, n),
        };
        (segment, start)
    };
    let length = 2.0 * below * pm_numerics::asin(half / below);
    let parts = short.map_or(vec![[0.0, 1.0]], |(from, long)| {
        let to = from + long / length;
        vec![[0.0, from], [from, to], [to, 1.0]]
    });
    let (mut segments, mut corners): (Vec<ProfileSegment>, Vec<Vec3>) = parts
        .into_iter()
        .zip([1, 5, 6])
        .map(|(part, n)| arc(below, 0.0, -1.0, part, n))
        .unzip();
    segments.extend([
        segment(p[1], p[2], 2),
        above.map_or_else(
            || segment(p[2], p[3], 3),
            |above| arc(above, 10.0, 1.0, [0.0, 1.0], 3).0,
        ),
        segment(p[3], p[0], 4),
    ]);
    corners[0] = p[0];
    corners.extend([p[1], p[2], p[3]]);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    extruded_from(world, 1, frame, &[ProfileLoop { segments, corners }], height)
}

#[test]
fn of_several_edges_the_net_misses_the_one_farthest_off_is_named() {
    // A bilinear net cuts both arcs of the end by about their sagitta: 2.68 at the radius 20, 1.27 at 40.
    for (below, above) in [(20.0, 40.0), (40.0, 20.0)] {
        let mut world = World::new();
        let body = barrel(&mut world, below, Some(above));
        let end = facing(&world, body, Vec3::Z);
        let report = world.freeform(&spec(vec![end], [1, 1], [1, 1])).expect("a sheet");
        let EdgeMiss { edge, gap, .. } = came_off(&world, &report.faces[0]);
        // The Body that is left keeps the Edge and its arc.
        let Curve::Circle(circle) = world.edge(edge).curve() else {
            panic!("an arc, got {:?}", world.edge(edge).curve());
        };
        assert_eq!(circle.radius(), 20.0, "radii {below} and {above}");
        assert!(gap > 1.3 && gap < 2.7, "{gap}");
    }
}

/// The Face of `body` at z = 5 of [`barrel`], its flat side x = 20 and its round side at y = 0.
fn end_and_sides(world: &World, body: BodyId) -> [FaceId; 3] {
    let end = facing(world, body, Vec3::Z);
    let flat = facing(world, body, Vec3::X);
    let round = world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)) && f.space_box().min.y < -1.0);
    [end, flat, round.expect("the side that bulges below y = 0").id()]
}

#[test]
fn of_several_faces_those_come_off_whose_own_nets_miss_an_edge() {
    let of = |chosen: &dyn Fn([FaceId; 3]) -> Vec<FaceId>| {
        let mut world = World::new();
        let body = barrel(&mut world, 20.0, Some(40.0));
        let faces = end_and_sides(&world, body);
        let report = world.freeform(&spec(chosen(faces), [1, 1], [1, 1])).expect("rebuilt");
        name_all(&mut world);
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        assert_eq!(world.deep_check(None), vec![]);
        (world, body, faces, report)
    };
    // The flat side meets all its Edges, also the one to the end, which comes off beside it.
    for order in [[0, 1], [1, 0]] {
        let (world, body, [end, flat, _], report) = of(&|faces| order.map(|k| faces[k]).to_vec());
        let [of_end, of_flat] = [end, flat].map(|face| report.faces.iter().find(|f| f.face == face).expect("rebuilt"));
        came_off(&world, of_end);
        assert_eq!((of_flat.off, report.sheets.len()), (None, 1));
        assert_eq!(world.face(flat).body().id(), body);
        assert_eq!(counts(&world, body)[0], 5);
        assert!(of_flat.edges.iter().all(|edge| !edge.follows));
        // Only along the Edge that parted it misses anything: how far the end now lies from it.
        let missed = of_flat.edges.iter().filter(|edge| !edge.missed.is_empty());
        let missed: Vec<EdgeId> = missed.map(|edge| edge.edge).collect();
        assert_eq!(missed.len(), 1);
        assert!(of_end.edges.iter().any(|edge| edge.edge == missed[0]));
        assert!(of_flat.bound.iter().all(|&bound| bound));
    }
    // The end and the round side both miss the arc between them, and each is a sheet of its own.
    let (world, body, [end, _, round], report) = of(&|[end, _, round]| vec![end, round]);
    let bodies: BTreeSet<BodyId> = [end, round].map(|face| world.face(face).body().id()).into();
    assert_eq!((bodies.len(), report.sheets.len()), (2, 2));
    assert!(!bodies.contains(&body));
    assert_eq!(counts(&world, body)[0], 4);
    let arc = |face: &FreeformFace| face.edges.iter().map(|e| e.edge).collect::<BTreeSet<_>>();
    let shared = arc(&report.faces[0])
        .intersection(&arc(&report.faces[1]))
        .copied()
        .collect::<Vec<_>>();
    let [shared] = shared[..] else {
        panic!("one Edge between the two, got {shared:?}");
    };
    for face in &report.faces {
        came_off(&world, face);
        assert!(face.edges.iter().any(|e| e.edge == shared && e.joint.is_some()));
    }
}

#[test]
fn whether_a_face_comes_off_does_not_depend_on_its_edits_and_all_control_points_are_free_then() {
    let space = NetSpace {
        degree: [3, 3],
        spans: [1, 1],
    };
    let rebuilt = |radius: f64, moved: Vec<([usize; 2], Vec3)>| {
        let mut world = World::new();
        let body = barrel(&mut world, radius, Some(radius));
        let end = facing(&world, body, Vec3::Z);
        let mut asked = spec(vec![end], space.degree, space.spans);
        for (node, offset) in moved {
            edit(&mut asked, end, entry(space, vec![node], offset));
        }
        let report = world.freeform(&asked);
        (world, body, end, report)
    };
    // One cubic span misses the arcs of the radius 20.
    let (world, _, _, report) = rebuilt(20.0, Vec::new());
    let plain = came_off(&world, &report.expect("a sheet").faces[0]);
    for (node, offset) in [
        ([1, 1], Vec3::Z * 1e-6),
        ([1, 1], Vec3::Z * 2.0),
        ([0, 0], Vec3::Z * 2.0),
        ([0, 0], -Vec3::Z * 0.5),
    ] {
        let (mut world, body, end, report) = rebuilt(20.0, vec![(node, offset)]);
        let report = report.expect("a sheet");
        let face = &report.faces[0];
        assert_eq!(came_off(&world, face), plain);
        assert_eq!(face.entries[0].kept, Some(1.0));
        let at = node[0] * 4 + node[1];
        assert!(net(&world, end).points()[at].coincides(face.base.points()[at] + offset, 1e-12));
        name_all(&mut world);
        for body in [body, report.sheets[0]] {
            assert_eq!(world.deep_check(Some(body)), vec![]);
        }
    }
    // The arcs of the radius 2000 are met within the tolerance: the Face stays whatever moves, and its rim is bound.
    for offset in [Vec3::ZERO, Vec3::Z * 2.0] {
        let (mut world, body, _, report) = rebuilt(2000.0, vec![([0, 0], offset), ([1, 1], offset)]);
        let face = &report.expect("held").faces[0];
        assert!(face.off.is_none() && face.bound[0] && !face.bound[5]);
        checked(&mut world, body);
    }
    // A Face that came off is still held against the Body it came off.
    let through = [[1, 1], [1, 2], [2, 1], [2, 2]].map(|node| (node, -Vec3::Z * 20.0));
    match rebuilt(20.0, through.to_vec()).3 {
        Err(FreeformError::Crosses { .. }) => {}
        other => panic!("the end through the opposite one, got {other:?}"),
    }
}

/// The end of the block of [`barrel_of`] with a radius of 20 below and 40 above, `height` high, rebuilt in the space
/// `space`; the block passes the full check. The gap of the net of degree 4 with one span lies between 0.0003 and
/// 0.0005 where `short` begins at the share 0.4.
fn end_of_barrel_in(
    height: f64,
    short: (f64, f64),
    space: FreeformSpace,
) -> Result<(World, FreeformFace), FreeformError> {
    let mut world = World::new();
    let body = barrel_of(&mut world, (20.0, Some(40.0)), height, Some(short));
    let end = facing(&world, body, Vec3::Z);
    let report = world.freeform(&FreeformSpec {
        space,
        ..spec(vec![end], [1, 1], [1, 1])
    });
    checked(&mut world, body);
    report.map(|mut report| (world, report.faces.remove(0)))
}

#[test]
fn a_gap_that_a_short_edge_does_not_bear_gets_more_spans() {
    let degree = [4, 5];
    let one = FreeformSpace::Fixed(NetSpace { degree, spans: [1, 1] });
    let within = FreeformSpace::Tolerance {
        degree,
        tolerance: 0.01,
    };
    let share = 0.4;
    let short = 0.003;
    // Every Edge long: one span is enough.
    let (_, face) = end_of_barrel_in(5.0, (share, 1.0), within).expect("the end rebuilt");
    assert_eq!(spans_of(&face.base), [1, 1]);
    // The Edge of the end itself is short, or two Edges of the walls beside it that end in its Vertices.
    for (height, length) in [(5.0, short), (short, 1.0)] {
        // The one span the user asked for takes the Face off; a search takes more first.
        let (world, face) = end_of_barrel_in(height, (share, length), one).expect("a sheet");
        let EdgeMiss { edge, gap, most, .. } = came_off(&world, &face);
        assert!((most - short / MIN_FEATURE_FACTOR).abs() < 1e-9, "{most}");
        assert!(gap > most && gap < MAX_LOCAL_TOL, "{gap}");
        // The Edge misses its position, also where only an Edge at its Vertex does not bear the gap.
        let (order, value) = first_missed(&face, edge).expect("the Edge missed");
        assert_eq!(order, Continuity::G0);
        assert!((value - gap).abs() < gap / 100.0, "{value} against {gap}");
        let (world, face) = end_of_barrel_in(height, (share, length), within).expect("the end rebuilt");
        assert!(face.off.is_none());
        assert_eq!(spans_of(&face.base), [2, 1]);
        for edge in &face.edges {
            assert_eq!(world.edge(edge.edge).below_minimum_size(), None);
        }
    }
}

#[test]
fn a_short_edge_takes_no_tolerance_from_the_turn_that_it_does_not_bear() {
    // The round meets its planes in lines as long as the block is high. With seven spans the angle there parts the
    // Faces by 0.0001 on the higher block, which its lines bear, and by 0.0005 and 0.001 on the lower one, whose lines
    // bear 0.0002.
    let degree = [5, 5];
    let fixed = FreeformSpace::Fixed(NetSpace { degree, spans: [7, 1] });
    for (height, is_smooth) in [(0.02, true), (0.002, false)] {
        let (mut world, body, report) = tall_round_in(height, fixed);
        let face = report.expect("a round rebuilt").faces.remove(0);
        checked(&mut world, body);
        let lines: Vec<&FreeformEdge> = face.edges.iter().filter(|e| e.used == Some(Continuity::G1)).collect();
        assert_eq!(lines.len(), 2);
        for line in lines {
            assert_eq!(world.edge(line.edge).is_smooth(), is_smooth, "height {height}");
            // The angle is told where the Edge is not smooth, and lies far within the limit.
            assert_eq!(line.missed.is_empty(), is_smooth);
            assert!(line.missed.iter().all(|missed| missed.is_within(&JOINT_LIMITS)));
        }
    }
    // Within a tolerance the search finds the spans at which the short lines are smooth and bear it.
    let (mut world, body, report) = tall_round_in(
        0.002,
        FreeformSpace::Tolerance {
            degree,
            tolerance: 0.01,
        },
    );
    let face = report.expect("a round rebuilt").faces.remove(0);
    checked(&mut world, body);
    assert_eq!(missed_edges(&face), 0);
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
    let [missed] = held.missed[..] else {
        panic!("one order missed, got {:?}", held.missed);
    };
    assert_eq!(missed.order, Continuity::G2);
    assert!((missed.mismatch - 0.25).abs() < 1e-6, "{missed:?}");
    // The whole curvature is missing.
    assert!((missed.value - 1.0).abs() < 1e-6, "{missed:?}");
    assert_eq!(held.joint.expect("measured").curvature, missed.mismatch);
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
    assert!(report.faces[0].edges.iter().all(|e| e.missed.is_empty()));
    checked(&mut world, body);
    assert_eq!(world.edge(shared).missed_continuity(Continuity::G2, 16), Vec::new());
    // The open Edges were free: they lie on the new Face exactly, with no tolerance.
    for condition in report.faces[0].edges.iter().filter(|e| e.edge != shared) {
        assert_eq!(condition.used, None);
        assert!(matches!(world.edge(condition.edge).curve(), Curve::Surface(_)));
        assert_eq!(world.edge(condition.edge).tol(), None);
    }
}

#[test]
fn a_tangency_the_held_sides_contradict_at_a_corner_is_told_with_the_angle_there() {
    // The upper end of a block asked to be tangent to one wall: its other sides stay in the plane of the end, square to
    // that wall, whatever the spans.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0));
    let (upper, wall) = (facing(&world, body, Vec3::Z), facing(&world, body, -Vec3::Y));
    let edge = world
        .face(upper)
        .lanes()
        .map(|lane| lane.edge())
        .find(|edge| edge.lanes().any(|lane| lane.face().id() == wall))
        .expect("the Edge between them")
        .id();
    let tangent = |mut asked: FreeformSpec| {
        asked.conditions.insert(edge, Some(Continuity::G1));
        asked
    };
    // No spans to be sought would do.
    let sought = tangent(spec_within(vec![upper], [5, 5], 0.01));
    match world.clone().freeform(&sought) {
        Err(FreeformError::CornerOffTangent { edge: named, angle }) => {
            assert_eq!(named, edge);
            assert!((angle - FRAC_PI_2).abs() < 1e-9, "{angle}");
        }
        other => panic!("the corner refused, got {other:?}"),
    }
    // Given ones are taken, and the Edge says why more would not help.
    let given = tangent(spec(vec![upper], [5, 5], [2, 2]));
    let report = world.freeform(&given).expect("reported");
    for found in &report.faces[0].edges {
        let corner = found.corner.unwrap_or(0.0);
        let expected = if found.edge == edge { FRAC_PI_2 } else { 0.0 };
        assert!((corner - expected).abs() < 1e-9, "{found:?}");
    }
    let of_edge = report.faces[0].edges.iter().find(|e| e.edge == edge);
    let missed = &of_edge.expect("the Edge").missed;
    assert_eq!(missed.first().map(|m| m.order), Some(Continuity::G1), "{missed:?}");
}

/// A block with a round, held in position at its arcs and tangent at its lines, and what a net of `degree` (along the
/// arcs first) in `space` makes of the round.
fn round_in(space: FreeformSpace) -> (World, BodyId, Result<FreeformReport, FreeformError>) {
    tall_round_in(15.0, space)
}

/// The same as [`round_in`] on a block of the height `height`.
fn tall_round_in(height: f64, space: FreeformSpace) -> (World, BodyId, Result<FreeformReport, FreeformError>) {
    let mut world = World::new();
    let body = rounded_block_of(&mut world, height);
    let round = round_of(&world, body);
    let mut asked = spec(vec![round], [5, 5], [1, 1]);
    asked.direction = Some(arcs_of(&world, round)[0]);
    asked.space = space;
    let result = world.freeform(&asked);
    (world, body, result)
}

/// How many Edges of a rebuilt Face miss an order of their condition by the kernel's rule.
fn missed_edges(face: &FreeformFace) -> usize {
    face.edges.iter().filter(|edge| !edge.missed.is_empty()).count()
}

/// Whether an Edge of the Face misses its condition by more than a net found by a tolerance may.
fn misses_beyond_the_limits(face: &FreeformFace) -> bool {
    let missed = face.edges.iter().flat_map(|edge| &edge.missed);
    missed.into_iter().any(|missed| !missed.is_within(&JOINT_LIMITS))
}

#[test]
fn within_a_tolerance_a_held_round_takes_the_fewest_spans_that_are_accepted() {
    // The kernel's rule for smooth is the finer the longer the lines are: over a height of 100 it asks for 0.0006°. At
    // degree 3 seven spans along the arcs leave 0.006° at the lines, within the limit, and 14 are not smooth yet: with
    // 60 control points for the first that are accepted, smooth ones would be worth 90, which are twelve spans.
    let (height, degree) = (100.0, [3, 5]);
    let (mut world, body, report) = tall_round_in(
        height,
        FreeformSpace::Tolerance {
            degree,
            tolerance: 0.01,
        },
    );
    let face = report.expect("a round rebuilt").faces.remove(0);
    checked(&mut world, body);
    let [spans, 1] = spans_of(&face.base) else {
        panic!("one span between the lines, got {:?}", spans_of(&face.base));
    };
    assert!(face.base_deviation < 0.01, "{}", face.base_deviation);
    assert!(missed_edges(&face) > 0, "{:?}", face.edges);
    for edge in &face.edges {
        for missed in &edge.missed {
            assert_eq!(missed.order, Continuity::G1);
            assert!(missed.is_within(&JOINT_LIMITS), "{missed:?}");
        }
    }
    let fixed = |spans: usize| {
        let space = NetSpace {
            degree,
            spans: [spans, 1],
        };
        tall_round_in(height, FreeformSpace::Fixed(space)).2
    };
    // A net of fewer spans asked for by its numbers is built, and says that it misses more than the limits allow.
    let fewer = fixed(spans - 1).expect("reported").faces.remove(0);
    assert!(misses_beyond_the_limits(&fewer), "{:?}", fewer.edges);
    // The same space typed as numbers is the same net.
    let typed = fixed(spans).expect("the space found is accepted").faces.remove(0);
    assert_eq!(typed.base.points(), face.base.points());
    assert_eq!(typed.base_deviation, face.base_deviation);
    assert_eq!(typed.edges, face.edges);
}

#[test]
fn within_a_tolerance_the_spans_are_those_of_the_net_before_it_is_pulled_softened_or_moved() {
    let within = FreeformSpace::Tolerance {
        degree: [5, 5],
        tolerance: 0.001,
    };
    let (_, _, plain) = round_in(within);
    let plain = plain.expect("a round rebuilt").faces.remove(0);
    let spans = spans_of(&plain.base);
    assert!(spans != [1, 1], "{spans:?}");
    // The round of a block of its own, with what `change` adds to it.
    let changed = |change: &dyn Fn(&mut FreeformSpec, FaceId, EdgeId)| {
        let mut world = World::new();
        let body = rounded_block_of(&mut world, 15.0);
        let round = round_of(&world, body);
        let arcs = arcs_of(&world, round);
        let line = world
            .face(round)
            .lanes()
            .map(|lane| lane.edge().id())
            .find(|edge| !arcs.contains(edge))
            .expect("a line of the round");
        let mut asked = spec(vec![round], [5, 5], [1, 1]);
        asked.direction = Some(arcs[0]);
        asked.space = within;
        change(&mut asked, round, line);
        let face = world.freeform(&asked).expect("a round rebuilt").faces.remove(0);
        checked(&mut world, body);
        face
    };
    let pulled = changed(&|asked, _, line| {
        let joint = EdgeJoint {
            tension: 1.4,
            ..EdgeJoint::NONE
        };
        asked.joints.insert(line, joint);
    });
    let softened = changed(&|asked, _, _| asked.softness = 0.05);
    let moved = changed(&|asked, round, _| {
        let space = NetSpace { degree: [5, 5], spans };
        edit(asked, round, entry(space, vec![[3, 3]], Vec3::Z * 0.1));
    });
    for (what, face) in [("pulled", &pulled), ("softened", &softened), ("moved", &moved)] {
        assert_eq!(spans_of(&face.base), spans, "{what}");
        let differs = face
            .surface
            .points()
            .iter()
            .zip(plain.surface.points())
            .any(|(a, b)| a.dist(*b) > 1e-4);
        assert!(differs, "{what}: the round is another one");
    }
}

#[test]
fn within_a_tolerance_a_smooth_joint_is_worth_half_as_many_control_points_again() {
    // Per degree along the arcs the most spans that leave the lines beyond the limit, the most that are accepted
    // without being smooth, and the fewest that make both lines smooth. At degree 3 one line is smooth before the
    // other; along the lines one span is enough at every step.
    for (degree, beyond, not_smooth, smooth) in [([5, 5], 1, 2, 3), ([3, 5], 6, 9, 10)] {
        let fixed = |spans: usize| {
            let space = NetSpace {
                degree,
                spans: [spans, 1],
            };
            round_in(FreeformSpace::Fixed(space)).2
        };
        let missing = fixed(beyond).expect("reported").faces.remove(0);
        assert!(misses_beyond_the_limits(&missing), "{:?}", missing.edges);
        for spans in [beyond + 1, not_smooth] {
            let coarse = fixed(spans).expect("a net within the limits").faces.remove(0);
            assert!(!misses_beyond_the_limits(&coarse), "{:?}", coarse.edges);
            assert!(missed_edges(&coarse) > 0, "{degree:?}, {spans}: {:?}", coarse.edges);
        }
        let (mut world, body, report) = round_in(FreeformSpace::Tolerance {
            degree,
            tolerance: 0.01,
        });
        let face = report.expect("a round rebuilt").faces.remove(0);
        checked(&mut world, body);
        assert_eq!(spans_of(&face.base), [smooth, 1], "{degree:?}");
        assert_eq!(missed_edges(&face), 0, "{degree:?}: {:?}", face.edges);
    }
}

#[test]
fn a_tolerance_the_most_spans_miss_is_refused_with_the_distance_they_reach() {
    // At degree 1 a net has one span: it cuts the round by its sagitta, 4 (1 - cos 45°) = 1.17, at most.
    let mut world = World::new();
    let (_, plane, round, shared) = plane_and_round(&mut world);
    let mut asked = spec_within(vec![round], [1, 1], 0.01);
    asked.conditions.insert(shared, Some(Continuity::G0));
    asked.direction = Some(arcs_of(&world, round)[0]);
    match world.freeform(&asked) {
        Err(FreeformError::ToleranceNotReached { face, deviation }) => {
            assert_eq!(face, round);
            assert!(deviation > 0.3 && deviation < 1.5, "{deviation}");
        }
        other => panic!("a tolerance missed, got {other:?}"),
    }
    // A plane has nothing to miss.
    let report = world
        .freeform(&spec_within(vec![plane], [5, 5], 0.01))
        .expect("a plane rebuilt");
    assert_eq!(spans_of(&report.faces[0].base), [1, 1]);
    assert!(report.faces[0].base_deviation < 1e-9);
}

/// A prism of height 10 on a profile of four sides, one of which runs 120 along y = 0 and then through 60° of an arc
/// of radius 22 tangent to it: a side whose curvature jumps in its middle. With it the Edges of that line and that arc
/// at the upper end.
fn line_into_arc(world: &mut World) -> (BodyId, FaceId, [EdgeId; 2]) {
    line_into_arc_of(world, 22.0 * FRAC_PI_3, 20.0)
}

/// The prism of [`line_into_arc`] with an arc of the length `length` and the opposite side `width` away.
fn line_into_arc_of(world: &mut World, length: f64, width: f64) -> (BodyId, FaceId, [EdgeId; 2]) {
    let radius = 22.0;
    let turn = length / radius;
    let start = 120.0;
    let end = (start + radius * sin(turn), radius * (1.0 - cos(turn)));
    let p = [(0.0, -width), (155.0, -width), end, (start, 0.0), (0.0, 0.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let arc = ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::new(start, radius, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
            radius,
        )),
        t0: -FRAC_PI_2,
        t1: turn - FRAC_PI_2,
        direction: Direction::Against,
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
    let corners = p.to_vec();
    let body = extruded_from(world, 1, frame, &[ProfileLoop { segments, corners }], 10.0);
    let upper = facing(world, body, Vec3::Z);
    let of = |along: &dyn Fn(&Curve, f64) -> bool| {
        let edges = world.face(upper).lanes().map(|l| l.edge());
        let mut found = edges.filter(|e| along(e.curve(), (e.t0() + e.t1()) / 2.0));
        let edge = found.next().expect("the Edge").id();
        assert!(found.next().is_none(), "one such Edge");
        edge
    };
    let line = of(&|curve, t| matches!(curve, Curve::Line(_)) && curve.eval(t).y.abs() < MAX_LOCAL_TOL);
    let arc = of(&|curve, _| matches!(curve, Curve::Circle(_)));
    (body, upper, [line, arc])
}

#[test]
fn a_face_is_cut_where_a_side_runs_from_a_line_into_an_arc_and_its_pieces_are_tangent() {
    let mut world = World::new();
    let (body, upper, [line, arc]) = line_into_arc(&mut world);
    let before = world.clone();
    let faces = world.body(body).faces().count();
    let spec = FreeformSpec {
        split: true,
        ..spec_within(vec![upper], [5, 5], 0.01)
    };
    let report = world.freeform(&spec).expect("a net per piece");
    let [cut] = &report.cuts[..] else {
        panic!("one jump, one cut: {:?}", report.cuts);
    };
    // The cut starts where the line meets the arc, runs to a new Vertex of the opposite side and is tangent.
    let joint = world
        .edge(line)
        .vertices()
        .find(|v| world.edge(arc).vertices().any(|w| w.id() == v.id()));
    assert_eq!(cut.jumps, [joint.expect("a joint").id()]);
    assert_eq!(cut.face, upper);
    let edge = world.edge(cut.edge);
    // Within the limits of the acceptance, and stored as smooth only by the kernel's rule.
    assert_eq!(edge.is_smooth(), cut.missed.is_none());
    assert!(
        cut.missed.is_none_or(|missed| missed.is_within(&JOINT_LIMITS)),
        "{cut:?}"
    );
    let ends: Vec<f64> = edge.vertices().map(|v| v.point().y).collect();
    assert!(ends.contains(&0.0) && ends.contains(&-20.0), "{ends:?}");
    // Two pieces beside the cut, in the order along it, that together have the area of the Face.
    assert_eq!(world.body(body).faces().count(), faces + 1);
    assert_eq!(report.faces.len(), 2);
    let beside: BTreeSet<FaceId> = edge.lanes().map(|lane| lane.face().id()).collect();
    assert_eq!(beside, report.faces.iter().map(|face| face.face).collect());
    let area = |world: &World, face: FaceId| world.face(face).area().expect("an area");
    let whole = area(&before, upper);
    let parts: f64 = report.faces.iter().map(|face| area(&world, face.face)).sum();
    assert!((whole - parts).abs() < 1e-3 * whole, "{whole} {parts}");
    for face in &report.faces {
        let deviation = face.largest_deviation().distance;
        assert!(deviation <= 0.01, "{deviation}");
        assert!((face.surface.eval(0.3, 0.7).z - 10.0).abs() < 1e-6);
        // Both nets run alike: the first direction from the line to the arc or back.
        let along = face.surface.eval(1.0, 0.5) - face.surface.eval(0.0, 0.5);
        assert!(along.x.abs() > along.y.abs(), "{along:?}");
    }
    let runs = report
        .faces
        .iter()
        .map(|face| face.surface.eval(1.0, 0.5).x - face.surface.eval(0.0, 0.5).x);
    let signs: BTreeSet<bool> = runs.map(|run| run > 0.0).collect();
    assert_eq!(signs.len(), 1, "one sense");
    checked(&mut world, body);
}

#[test]
fn a_cut_starts_and_ends_on_its_sides_where_these_leave_a_gap_at_a_corner() {
    let mut world = World::new();
    let (body, upper, _) = line_into_arc(&mut world);
    // The side beside the end of the arc runs beside its Edge in the parameter plane, as far as its tolerance allows
    // and forty times that of the side in which the cut ends.
    let (gap, tol) = (4e-4, 5e-4);
    let is_beside = |lane: &LaneRef<'_>| lane.edge().vertices().all(|v| v.point().x > 130.0);
    let lane = world.face(upper).lanes().find(is_beside).map(|lane| lane.id());
    let lane = lane.expect("the side between the arc and the opposite side");
    let edge = world.lane(lane).edge().id();
    let vertices: Vec<VertexId> = world.edge(edge).vertices().map(|v| v.id()).collect();
    let PCurve::Line2(line) = world.lane(lane).pcurve() else {
        panic!("a line in a plane");
    };
    let moved = Line2::new(line.origin() + Vec2::new(gap, 0.0), line.direction());
    world.lane_mut(lane).set_pcurve(PCurve::Line2(moved));
    world.edge_mut(edge).set_tol(tol);
    for vertex in vertices {
        world.vertex_mut(vertex).set_tol(tol);
    }
    checked(&mut world, body);
    let spec = FreeformSpec {
        split: true,
        ..spec_within(vec![upper], [5, 5], 0.01)
    };
    let report = world.freeform(&spec).expect("a net per piece");
    let [cut] = &report.cuts[..] else {
        panic!("one jump, one cut: {:?}", report.cuts);
    };
    let edge = world.edge(cut.edge);
    for (t, vertex) in [(edge.t0(), edge.start()), (edge.t1(), edge.end())] {
        let vertex = vertex.expect("a cut has ends");
        assert!(edge.curve().eval(t).dist(vertex.point()) <= vertex.tolerance());
        assert!(vertex.tolerance() < 0.25 * gap, "{}", vertex.tolerance());
    }
    checked(&mut world, body);
}

/// A fill between two profiles 30 apart, each a line that runs into 60° of an arc tangent to it, of radius 22 below and
/// 24 above, with a line between their ends on either side: a Face bent along two opposite sides whose curvature jumps
/// from 0 to that of the arc.
fn fill_over_lines_and_arcs(world: &mut World) -> FaceId {
    let profile = |z: f64, start: f64, radius: f64, n: u32| {
        let joint = Vec3::new(start, 0.0, z);
        let frame = Frame::new(joint + Vec3::Y * radius, Vec3::Z, Vec3::X).expect("not parallel");
        let curve = Curve::Circle(Circle::new(frame, radius));
        let (t0, t1) = (-FRAC_PI_2, FRAC_PI_3 - FRAC_PI_2);
        let end = curve.eval(t1);
        let arc = MeowPiece {
            source: MeowSource::Curve(BoundaryCurve {
                curve,
                t0,
                t1,
                tol: LINEAR_RESOLUTION,
                source: name(Token::Arc, n),
            }),
            continuity: Continuity::G0,
        };
        let corner = Vec3::new(0.0, 0.0, z);
        (corner, end, [line(corner, joint, n + 1), arc])
    };
    let (low, low_end, below) = profile(0.0, 60.0, 22.0, 1);
    let (high, high_end, above) = profile(30.0, 56.0, 24.0, 3);
    let mut pieces = below.to_vec();
    pieces.extend([line(low_end, high_end, 5)]);
    pieces.extend(above.into_iter().rev());
    pieces.push(line(high, low, 6));
    let body = world.meow_fill(&pieces, &[], 0.0, named).expect("a fill").body;
    let mut faces = world.body(body).faces();
    faces.next().expect("a fill has a Face").id()
}

#[test]
fn a_cut_leaves_no_strip_narrower_than_a_twentieth_of_the_face() {
    // The sides across the line are 60 and 68 long, shorter than the ones along it, so a strip has to be wider than
    // 3.2 mm: the arc at the end of the line is the strip.
    for (length, is_cut) in [(3.3, true), (3.1, false)] {
        let mut world = World::new();
        let (_, upper, [line, arc]) = line_into_arc_of(&mut world, length, 60.0);
        let before = world.clone();
        let spec = FreeformSpec {
            split: true,
            ..spec_within(vec![upper], [5, 5], 0.01)
        };
        match world.freeform(&spec) {
            Ok(report) if is_cut => {
                assert_eq!((report.faces.len(), report.cuts.len()), (2, 1));
                let strip = report
                    .faces
                    .iter()
                    .find(|face| face.edges.iter().any(|edge| edge.edge == arc));
                assert_eq!(spans_of(&strip.expect("the strip along the arc").base), [1, 1]);
            }
            Ok(report) if !is_cut => {
                assert_eq!((report.faces.len(), report.cuts.len()), (1, 0));
                let EdgeMiss { edge, gap, .. } = came_off(&world, &report.faces[0]);
                assert!(edge == line || edge == arc, "{edge:?}");
                assert!(gap > MAX_LOCAL_TOL, "{gap}");
                assert_eq!(world.faces().iter().count(), before.faces().iter().count());
            }
            other => panic!("an arc of {length}: {other:?}"),
        }
    }
}

/// The upper Face of a prism on four sides, two of which meet in the corner (0, 0): each runs straight for 120 and then
/// through an arc of radius 22 and 60°, tangent to it; the two others are lines.
fn jumps_both_ways(world: &mut World) -> FaceId {
    let (radius, turn, start) = (22.0, FRAC_PI_3, 120.0);
    let (along, off) = (start + radius * sin(turn), radius * (1.0 - cos(turn)));
    // Both sides bend away from the Face: the one along x downward, the one along y to the left.
    let p = [
        (0.0, 0.0),
        (start, 0.0),
        (along, -off),
        (160.0, 160.0),
        (-off, along),
        (0.0, start),
    ];
    let p = p.map(|(x, y)| Vec3::new(x, y, 0.0));
    let arc = |center: Vec3, from: f64, n: u32| ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(center, Vec3::Z, Vec3::X).expect("not parallel"),
            radius,
        )),
        t0: from,
        t1: from + turn,
        direction: Direction::Along,
        name: name(Token::Arc, n),
    };
    let first = arc(Vec3::new(start, -radius, 0.0), FRAC_PI_2 - turn, 2);
    let second = arc(Vec3::new(-radius, start, 0.0), 0.0, 5);
    let segments = vec![
        segment(p[0], p[1], 1),
        ProfileSegment {
            direction: Direction::Against,
            ..first
        },
        segment(p[2], p[3], 3),
        segment(p[3], p[4], 4),
        ProfileSegment {
            direction: Direction::Against,
            ..second
        },
        segment(p[5], p[0], 6),
    ];
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let corners = p.to_vec();
    let body = extruded_from(world, 1, frame, &[ProfileLoop { segments, corners }], 10.0);
    facing(world, body, Vec3::Z)
}

#[test]
fn a_face_whose_sides_jump_both_ways_comes_off_whole_and_the_report_says_why() {
    let mut before = World::new();
    let upper = jumps_both_ways(&mut before);
    let [split, plain] = [true, false].map(|split| {
        let mut world = before.clone();
        let spec = FreeformSpec {
            split,
            ..spec_within(vec![upper], [5, 5], 0.01)
        };
        let report = world.freeform(&spec).expect("a sheet");
        assert_eq!((report.faces.len(), report.cuts.len()), (1, 0));
        assert_eq!(world.faces().iter().count(), before.faces().iter().count());
        came_off(&world, &report.faces[0])
    });
    // The same Edge and gap as without the option, where nothing is said about a cut.
    assert!(split.jumps_both_ways && !plain.jumps_both_ways);
    assert_eq!((split.edge, split.gap), (plain.edge, plain.gap));
}

/// The Edge of `face` along the line y = −20: the side of the prism of [`line_into_arc`] opposite its line and arc.
fn opposite_side(world: &World, face: FaceId) -> EdgeId {
    let is_opposite = |edge: &EdgeId| {
        let mut vertices = world.edge(*edge).vertices();
        vertices.all(|v| (v.point().y + 20.0).abs() < MAX_LOCAL_TOL)
    };
    let mut edges = world.face(face).lanes().map(|lane| lane.edge().id());
    edges.find(is_opposite).expect("the opposite side")
}

#[test]
fn a_net_comes_before_a_cut_and_a_cut_before_taking_off() {
    // The upper Face of a block, which one net follows: the option changes nothing.
    let mut plain = World::new();
    let body = block(&mut plain, 1, Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0));
    let upper = facing(&plain, body, Vec3::Z);
    let asked = FreeformSpec {
        split: true,
        ..spec_within(vec![upper], [5, 5], 0.01)
    };
    let report = plain.freeform(&asked).expect("one net");
    assert!(report.cuts.is_empty() && report.faces.len() == 1 && report.faces[0].off.is_none());
    checked(&mut plain, body);
    // A side whose curvature jumps: cut with the option, taken off without it.
    let mut world = World::new();
    let (body, upper, [line, arc]) = line_into_arc(&mut world);
    let of = |split: bool| FreeformSpec {
        split,
        ..spec_within(vec![upper], [5, 5], 0.01)
    };
    let mut cut = world.clone();
    let report = cut.freeform(&of(true)).expect("a net per piece");
    assert_eq!((report.cuts.len(), report.faces.len()), (1, 2));
    assert!(report.faces.iter().all(|face| face.off.is_none()));
    assert_eq!(cut.body(body).kind(), BodyKind::Solid);
    let mut off = world.clone();
    let report = off.freeform(&of(false)).expect("a sheet");
    assert_eq!((report.cuts.len(), report.faces.len()), (0, 1));
    let miss = came_off(&off, &report.faces[0]);
    assert!([line, arc].contains(&miss.edge) && !miss.jumps_both_ways, "{miss:?}");
}

#[test]
fn edits_on_a_face_that_is_cut_are_refused_and_move_it_where_it_comes_off() {
    let mut world = World::new();
    let (_, upper, _) = line_into_arc(&mut world);
    let space = NetSpace {
        degree: [5, 5],
        spans: [2, 1],
    };
    let of = |split: bool, edited: bool| {
        let mut asked = FreeformSpec {
            split,
            ..spec_within(vec![upper], [5, 5], 0.01)
        };
        if edited {
            edit(&mut asked, upper, entry(space, vec![[3, 3]], Vec3::Z * 0.5));
        }
        asked
    };
    let before = world.clone();
    let refused = world.freeform(&of(true, true)).map(|_| ());
    assert_eq!(refused, Err(FreeformError::EditsOnPieces { face: upper }));
    assert_eq!(world.faces().iter().count(), before.faces().iter().count());
    // Edits that hold nothing are none.
    let mut empty = of(true, false);
    empty.edits.insert(upper, FreeformFaceEdits::default());
    assert_eq!(world.clone().freeform(&empty).expect("a net per piece").cuts.len(), 1);
    let report = world.freeform(&of(false, true)).expect("a sheet");
    let [face] = &report.faces[..] else {
        panic!("one net: {:?}", report.faces.len());
    };
    came_off(&world, face);
    // The Surface rises from z = 10 by the share of the moved control point in it, less than the way of the point.
    let highest = face.surface.points().iter().map(|p| p.z).fold(0.0, f64::max);
    assert!(highest > 10.1 && highest < 10.5, "{highest}");
}

#[test]
fn a_face_whose_pieces_do_not_hold_their_edges_comes_off_whole() {
    // A parabola does not follow 60° of an arc, so the piece along the arc leaves it as the whole Face does.
    let mut before = World::new();
    let (_, upper, _) = line_into_arc(&mut before);
    let [split, plain] = [true, false].map(|split| {
        let mut world = before.clone();
        let asked = FreeformSpec {
            split,
            ..spec(vec![upper], [2, 2], [1, 1])
        };
        let report = world.freeform(&asked).expect("a sheet");
        assert_eq!((report.cuts.len(), report.faces.len()), (0, 1));
        assert_eq!(world.edges().iter().count(), before.edges().iter().count() + 5);
        came_off(&world, &report.faces[0])
    });
    assert!(!split.jumps_both_ways);
    assert_eq!((split.edge, split.gap), (plain.edge, plain.gap));
}

#[test]
fn a_face_with_an_edge_brought_to_a_target_is_not_cut() {
    let mut world = World::new();
    let face = fill_over_lines_and_arcs(&mut world);
    // A flat Face that ends where the straight side at x = 0 lies, which is brought to its Edge there.
    let corners = [(0.0, 0.0), (0.0, 30.0), (-20.0, 30.0), (-20.0, 0.0)].map(|(x, z)| Vec3::new(x, 0.0, z));
    let around = [(0, 1), (1, 2), (2, 3), (3, 0)].map(|(a, b)| line(corners[a], corners[b], 10 + a as u32));
    let beside = world.meow_fill(&around, &[], 0.0, named).expect("a flat fill").body;
    let at = |edges: Vec<EdgeId>, x: f64| {
        let mut found = edges.into_iter().filter(|&edge| {
            let mut vertices = world.edge(edge).vertices();
            vertices.all(|v| (v.point().x - x).abs() < MAX_LOCAL_TOL)
        });
        found.next().expect("an Edge there")
    };
    let side = at(world.face(face).lanes().map(|lane| lane.edge().id()).collect(), 0.0);
    let target = at(world.body(beside).edges().map(|edge| edge.id()).collect(), 0.0);
    let held = world
        .face(face)
        .lanes()
        .map(|lane| (lane.edge().id(), Some(Continuity::G0)));
    let mut asked = FreeformSpec {
        conditions: held.collect(),
        split: true,
        ..spec_within(vec![face], [5, 5], 0.01)
    };
    let cut = world.clone().freeform(&asked).expect("a net per piece");
    assert_eq!(cut.cuts.len(), 1);
    asked.joints.insert(side, to(target, TargetPart::Whole));
    let mut unsplit = world.clone();
    let report = world.freeform(&asked).expect("one net");
    assert_eq!((report.cuts.len(), report.faces.len()), (0, 1));
    let brought = report.faces[0].edges.iter().find(|edge| edge.edge == side);
    let brought = brought.expect("the side");
    assert!(
        brought.target == Some(target)
            && brought.missed.is_empty()
            && brought.joint.is_some_and(|joint| joint.gap < LINEAR_RESOLUTION),
        "{brought:?}"
    );
    // The net is the one the option does not change.
    asked.split = false;
    let plain = unsplit.freeform(&asked).expect("one net");
    assert_eq!(report.faces[0].surface, plain.faces[0].surface);
}

#[test]
fn a_face_is_cut_where_only_the_finished_net_of_many_spans_holds_its_sides() {
    // No count of spans meets the sides by a fit along them, and the net at the nearest count holds them all the same,
    // measured on the finished Face. The option asks for the pieces then, with far fewer control points.
    let mut world = World::new();
    let face = fill_over_lines_and_arcs(&mut world);
    let edges = world.face(face).lanes().map(|lane| lane.edge().id());
    let conditions: BTreeMap<EdgeId, Option<Continuity>> = edges.map(|edge| (edge, Some(Continuity::G0))).collect();
    let [cut, plain] = [true, false].map(|split| {
        let asked = FreeformSpec {
            conditions: conditions.clone(),
            split,
            ..spec_within(vec![face], [5, 5], 0.01)
        };
        world.clone().freeform(&asked).expect("nets that hold the Edges")
    });
    assert_eq!((cut.cuts.len(), cut.faces.len()), (1, 2));
    assert_eq!((plain.cuts.len(), plain.faces.len()), (0, 1));
    let held = |report: &FreeformReport| {
        let mut edges = report.faces.iter().flat_map(|face| &face.edges);
        report.faces.iter().all(|face| face.off.is_none()) && edges.all(|edge| edge.left.is_none())
    };
    assert!(held(&cut) && held(&plain));
    let points = |report: &FreeformReport| {
        report
            .faces
            .iter()
            .map(|face| face.surface.points().len())
            .sum::<usize>()
    };
    assert!(
        2 * points(&cut) < points(&plain),
        "{} and {}",
        points(&cut),
        points(&plain)
    );
}

#[test]
fn the_corners_picked_for_a_face_are_those_of_its_pieces() {
    let mut world = World::new();
    let (body, upper, [_, arc]) = line_into_arc(&mut world);
    let mut found = Vec::new();
    for picked in [false, true] {
        let mut world = world.clone();
        let is_joint = |x: f64, y: f64| (x - 120.0).abs() < MAX_LOCAL_TOL && y.abs() < MAX_LOCAL_TOL;
        let corners = world
            .face(upper)
            .lanes()
            .map(|lane| lane.start_vertex().expect("a corner"));
        let corners = corners.filter(|v| !is_joint(v.point().x, v.point().y));
        let corners: Vec<VertexId> = corners.map(|v| v.id()).collect();
        let corners: [VertexId; 4] = corners.try_into().expect("four corners beside the joint");
        let asked = FreeformSpec {
            split: true,
            corners: picked.then_some(corners),
            ..spec_within(vec![upper], [5, 5], 0.01)
        };
        let report = world.freeform(&asked).expect("a net per piece");
        let [cut] = &report.cuts[..] else {
            panic!("one cut: {:?}", report.cuts);
        };
        assert!(world.edge(arc).vertices().any(|v| v.id() == cut.jumps[0]));
        let mut ends: Vec<[i64; 2]> = world
            .edge(cut.edge)
            .vertices()
            .map(|v| [v.point().x, v.point().y].map(|c| (c * 1e6).round() as i64))
            .collect();
        ends.sort_unstable();
        found.push(ends);
        checked(&mut world, body);
    }
    assert_eq!(found[0], found[1]);
}

#[test]
fn a_condition_holds_on_both_parts_of_an_edge_a_cut_divides_and_its_miss_names_the_edge() {
    // As a sheet of its own the Face continues itself at the side opposite the jump, which the cut divides.
    let mut world = World::new();
    let (_, upper, _) = line_into_arc(&mut world);
    let opposite = opposite_side(&world, upper);
    let mut sheet = world.clone();
    let [body] = sheet.unknit(&[upper], false, Name::clone)[..] else {
        panic!("one sheet");
    };
    let of = |world: &World| {
        let edges = world.face(upper).lanes().map(|lane| lane.edge().id());
        let opposite = opposite_side(world, upper);
        let asked = FreeformSpec {
            conditions: edges
                .map(|edge| {
                    (
                        edge,
                        Some(if edge == opposite {
                            Continuity::G2
                        } else {
                            Continuity::G0
                        }),
                    )
                })
                .collect(),
            split: true,
            ..spec_within(vec![upper], [5, 5], 0.01)
        };
        (asked, opposite)
    };
    let (asked, own) = of(&sheet);
    let report = sheet.freeform(&asked).expect("a net per piece");
    let parts: Vec<&FreeformEdge> = report
        .faces
        .iter()
        .flat_map(|face| &face.edges)
        .filter(|edge| edge.whole == own)
        .collect();
    assert_eq!(parts.len(), 2);
    assert_ne!(parts[0].edge, parts[1].edge);
    assert!(
        parts
            .iter()
            .all(|edge| edge.used == Some(Continuity::G2) && edge.missed.is_empty())
    );
    assert!(report.faces.iter().all(|face| face.off.is_none()));
    checked(&mut sheet, body);
    // On the prism the Face beside it is upright, which no net of the flat Face meets there in its tangent: an order
    // that is not held is told of the Edge before the cuts, and takes nothing off.
    let (asked, own) = of(&world);
    assert_eq!(own, opposite);
    match world.freeform(&asked) {
        Err(
            FreeformError::ContinuityMissed { edge, .. }
            | FreeformError::EdgeFolds { edge, .. }
            | FreeformError::CornerOffTangent { edge, .. }
            | FreeformError::EndsDiffer { edge, .. }
            | FreeformError::NoCommonTangentPlane { edge, .. },
        ) => assert_eq!(edge, opposite),
        other => panic!("the order is told of its Edge, got {other:?}"),
    }
}

#[test]
fn the_curvature_jumps_across_a_cut_by_no_more_than_the_sides_do() {
    let mut world = World::new();
    let face = fill_over_lines_and_arcs(&mut world);
    let held = world
        .face(face)
        .lanes()
        .map(|lane| (lane.edge().id(), Some(Continuity::G0)));
    let spec = FreeformSpec {
        conditions: held.collect(),
        split: true,
        ..spec_within(vec![face], [5, 5], 0.01)
    };
    let report = world.freeform(&spec).expect("a net per piece");
    let [cut] = &report.cuts[..] else {
        panic!("both jumps share a cut: {:?}", report.cuts);
    };
    assert_eq!(cut.jumps.len(), 2);
    // Reflections may bend at the cut but not break: the nets are tangent.
    assert!(
        cut.missed.is_none_or(|missed| missed.is_within(&JOINT_LIMITS)),
        "{cut:?}"
    );
    let edge = world.edge(cut.edge);
    // The normal curvature of either net across the cut, for the normal of the first.
    let across = |t: f64| {
        let along = edge.curve().derivative(t).normalized().expect("regular");
        let mut normal = None;
        let nets = edge.lanes().map(|lane| {
            let uv = lane.pcurve().eval(t);
            let d = lane.face().surface().derivatives(uv.x, uv.y, 3);
            let own = d.normal().expect("regular");
            let n = *normal.get_or_insert(own);
            let n = if own.dot(n) < 0.0 { -own } else { own };
            d.normal_curvature_rate(n, n.cross(along)).expect("regular").0
        });
        nets.collect::<Vec<f64>>()
    };
    let jumps: Vec<f64> = part_bounds(edge.t0(), edge.t1(), 40)
        .map(|t| {
            let nets = across(t);
            (nets[0] - nets[1]).abs()
        })
        .collect();
    // At its ends the cut has the jump of the sides, from a line to the arc of radius 24 or 22.
    let mut ends = [jumps[0], jumps[jumps.len() - 1]];
    ends.sort_by(f64::total_cmp);
    for (end, radius) in ends.into_iter().zip([24.0, 22.0]) {
        assert!((end * radius - 1.0).abs() < 0.1, "{end} against 1/{radius}");
    }
    let largest = jumps.iter().copied().fold(0.0, f64::max);
    assert!(largest <= 1.1 * ends[1], "{largest} between {ends:?}: {jumps:?}");
    let body = world.face(cut.face).body().id();
    checked(&mut world, body);
}

#[test]
fn a_held_side_that_runs_from_a_line_into_an_arc_takes_the_face_off_at_any_number_of_spans() {
    // The net has a continuous curvature, the side has not: with the most spans it still misses it by more than the
    // largest tolerance of an Edge, by a tolerance and by numbers alike.
    let by_tolerance = |face| spec_within(vec![face], [5, 5], 0.01);
    let by_numbers = |face| spec(vec![face], [5, 5], [FREEFORM_MAX_SPANS; 2]);
    for asked in [&by_tolerance as &dyn Fn(FaceId) -> FreeformSpec, &by_numbers] {
        let mut world = World::new();
        let (body, upper, side) = line_into_arc(&mut world);
        let report = world.freeform(&asked(upper)).expect("a sheet");
        let EdgeMiss { edge, gap, .. } = came_off(&world, &report.faces[0]);
        assert!(side.contains(&edge), "{edge:?} of {side:?}");
        assert!(gap < 20.0 * MAX_LOCAL_TOL, "{gap}");
        name_all(&mut world);
        for body in [body, report.sheets[0]] {
            assert_eq!(world.deep_check(Some(body)), vec![]);
        }
    }
    // By a tolerance the Face that came off takes the spans it needs by itself, not the most that were tried for its
    // side; and the first edit, which keeps them, leaves it off.
    let mut world = World::new();
    let (_, upper, _) = line_into_arc(&mut world);
    let whole = world.clone();
    let mut asked = by_tolerance(upper);
    let report = world.freeform(&asked).expect("a sheet");
    let face = &report.faces[0];
    let spans = spans_of(&face.base);
    assert!(spans[0] * spans[1] < 100, "{spans:?}");
    assert!(face.base_deviation < 0.01 + 1e-6, "{}", face.base_deviation);
    let space = NetSpace { degree: [5, 5], spans };
    asked.kept.insert(upper, space);
    edit(&mut asked, upper, entry(space, vec![[0, 0]], Vec3::Z));
    let mut world = whole;
    let edited = world.freeform(&asked).expect("a sheet");
    assert_eq!(came_off(&world, &edited.faces[0]), face.off.expect("off"));
}

#[test]
fn between_held_sides_a_row_stays_free() {
    // An order of k on two opposite sides binds k + 1 rows at each; a quintic net of n spans has n + 5 rows.
    let rebuilt = |level: Continuity| {
        let mut world = World::new();
        let (_, face) = flat(&mut world, &[(0.0, 0.0), (20.0, 0.0), (20.0, 10.0), (0.0, 10.0)]);
        let mut asked = spec_within(vec![face], [5, 5], 0.01);
        let edges: Vec<EdgeId> = world.face(face).lanes().map(|l| l.edge().id()).collect();
        asked.direction = Some(edges[0]);
        asked.conditions = [edges[0], edges[2]].map(|edge| (edge, Some(level))).into();
        let report = world.freeform(&asked).expect("an open sheet held to itself");
        let face = &report.faces[0];
        (spans_of(&face.base), face.bound.iter().filter(|&&bound| !bound).count())
    };
    assert_eq!(rebuilt(Continuity::G0), ([1, 1], 24));
    assert_eq!(rebuilt(Continuity::G1), ([1, 1], 12));
    assert_eq!(rebuilt(Continuity::G2), ([1, 2], 6));
    assert_eq!(rebuilt(Continuity::G3), ([1, 4], 6));
}

#[test]
fn two_faces_rebuilt_within_a_tolerance_are_accepted_together() {
    let mut world = World::new();
    let (body, plane, round, shared) = plane_and_round(&mut world);
    let mut asked = spec_within(vec![plane, round], [5, 5], 0.001);
    asked.conditions.insert(shared, Some(Continuity::G1));
    let report = world.freeform(&asked).expect("both rebuilt");
    checked(&mut world, body);
    assert!(world.edge(shared).is_smooth());
    for face in &report.faces {
        assert!(face.base_deviation < 0.001 + 1e-6, "{}", face.base_deviation);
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
fn the_edges_of_a_freeform_are_known_where_one_is_refused_and_one_between_two_of_its_faces_once() {
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let round = round_of(&world, body);
    // A net that is there: the edges of its report, in its order.
    let asked = spec(vec![round], [5, 3], [3, 1]);
    let choices = world.freeform_edges(&asked);
    let report = world.clone().freeform(&asked).expect("a round rebuilt");
    let reported = report.faces[0].edges.iter().map(|e| FreeformEdgeChoice {
        edge: e.edge,
        default: e.default,
        used: e.used,
        side: e.side,
    });
    assert_eq!(choices, reported.collect::<Vec<_>>());
    let of = |order| choices.iter().filter(|choice| choice.default == Some(order)).count();
    assert_eq!((of(Continuity::G0), of(Continuity::G1)), (2, 2));

    // One that is not, as an edge between two faces cannot be free: the same edges, that one with what is asked of it.
    let shared = choices[0].edge;
    let mut refused = asked.clone();
    refused.conditions.insert(shared, None);
    let error = world.clone().freeform(&refused).expect_err("a free shared edge");
    assert_eq!(error, FreeformError::FreeOnSharedEdge { edge: shared });
    let mut expected = choices.clone();
    expected[0].used = None;
    assert_eq!(world.freeform_edges(&refused), expected);

    // Without the four sides of a net (a direction that is no edge of the face): every edge of the face.
    let on_round: BTreeSet<EdgeId> = choices.iter().map(|choice| choice.edge).collect();
    let mut astray = asked;
    astray.direction = world.body(body).edges().map(|e| e.id()).find(|e| !on_round.contains(e));
    let edges: BTreeSet<EdgeId> = world.freeform_edges(&astray).iter().map(|choice| choice.edge).collect();
    assert_eq!(edges, on_round);

    // An edge between two of the faces stands once.
    let beside = world
        .edge(arcs_of(&world, round)[0])
        .lanes()
        .map(|l| l.face().id())
        .find(|&f| f != round);
    let both = spec(vec![round, beside.expect("the end")], [5, 3], [3, 1]);
    let edges: Vec<EdgeId> = world.freeform_edges(&both).iter().map(|choice| choice.edge).collect();
    assert_eq!(edges.iter().collect::<BTreeSet<_>>().len(), edges.len());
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
            (found.target, found.missed.as_slice()),
            (Some(top), [].as_slice()),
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
    let [missed] = found.missed.as_slice() else {
        panic!("one level missed, got {found:?}")
    };
    assert_eq!(missed.order, Continuity::G2);
    assert!((missed.mismatch - curvature).abs() < 1e-9, "{missed:?}");
    // Beside a flat side the cylinder has all the curvature there is.
    assert!((missed.value - 1.0).abs() < 1e-9, "{missed:?}");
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
            FreeformError::EndsDiffer {
                face,
                edge,
                order: Continuity::G2,
            }
        );
        // What the error is for: with G1 for this Edge the net is there.
        let helped = rebuilt_trough(&world, face, 1, &[edge], Continuity::G1);
        world.clone().freeform(&helped).expect("a net with G1");
    }
}

#[test]
fn within_a_tolerance_the_edge_whose_ends_rule_its_order_out_is_named() {
    let mut world = World::new();
    let (_, face) = trough(&mut world);
    let edges = beside_rounds(&world, face);
    for degree in [[5, 3], [5, 5]] {
        for order in [Continuity::G2, Continuity::G3] {
            let within = |asked: Continuity| {
                let mut spec = rebuilt_trough(&world, face, 1, &edges[1..], asked);
                spec.space = FreeformSpace::Tolerance {
                    degree,
                    tolerance: 0.01,
                };
                world.clone().freeform(&spec)
            };
            assert_eq!(
                within(order).expect_err("no net has this order at the ends"),
                FreeformError::EndsDiffer {
                    face,
                    edge: edges[1],
                    order,
                },
                "{degree:?}"
            );
            within(Continuity::G1).expect("a net with G1");
        }
    }
}

#[test]
fn a_net_that_crosses_its_body_for_g2_names_the_edge_whose_ends_rule_it_out() {
    let mut world = World::new();
    let (_, face) = trough(&mut world);
    let edges = beside_rounds(&world, face);
    let asked = rebuilt_trough(&world, face, 1, &edges, Continuity::G2);
    let refused = world
        .clone()
        .freeform(&asked)
        .expect_err("a net through the other faces");
    assert_eq!(
        refused,
        FreeformError::EndsDiffer {
            face,
            edge: edges[0],
            order: Continuity::G2,
        }
    );
    // Crossing for an entry has nothing to do with the order.
    let mut entries = rebuilt_trough(&world, face, 1, &edges, Continuity::G1);
    let space = NetSpace {
        degree: [5, 3],
        spans: [1, 1],
    };
    edit(
        &mut entries,
        face,
        entry(space, vec![[2, 1], [3, 1], [2, 2], [3, 2]], Vec3::Y * -30.0),
    );
    let refused = world.freeform(&entries).expect_err("a net pushed through the body");
    assert!(matches!(refused, FreeformError::Crosses { .. }), "{refused:?}");
}

#[test]
fn an_order_no_net_is_ordered_with_between_free_ends_is_named_without_blaming_them() {
    // The trough as a sheet open at both ends: nothing is held there, so the ends rule nothing out.
    let mut world = World::new();
    let (body, _) = trough(&mut world);
    let ends = [Vec3::Z, -Vec3::Z].map(|normal| facing(&world, body, normal));
    world.delete_faces(&ends);
    let face = facing(&world, body, Vec3::Y);
    let edge = beside_rounds(&world, face)[0];
    let within = |tolerance: f64| {
        let mut spec = rebuilt_trough(&world, face, 1, &[edge], Continuity::G2);
        spec.space = FreeformSpace::Tolerance {
            degree: [5, 3],
            tolerance,
        };
        world
            .clone()
            .freeform(&spec)
            .expect_err("no net of up to the most spans")
    };
    assert_eq!(
        within(1.0),
        FreeformError::EdgeFolds {
            face,
            edge,
            order: Continuity::G2,
        }
    );
    // A tolerance out of reach is told as such, with the distance that is reached.
    assert!(matches!(within(0.01), FreeformError::ToleranceNotReached { .. }));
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
            let missed = of.missed.first().expect("G2 missed at the ends");
            assert_eq!(missed.order, Continuity::G2);
            let by = missed.mismatch;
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
fn ends_that_differ_by_no_more_than_a_joint_may_miss_rule_nothing_out() {
    // Two quarter cylinders that touch along (0, 10): of the radii 10 and `radius`, over the chord between their ends.
    let differ = |radius: f64| {
        let mut world = World::new();
        let quarter = |r: f64, from: f64, n: u32| {
            let frame = Frame::new(Vec3::Y * (10.0 - r), Vec3::Z, Vec3::X).expect("not parallel");
            ProfileSegment {
                curve: Curve::Circle(Circle::new(frame, r)),
                t0: from,
                t1: from + FRAC_PI_2,
                direction: Direction::Along,
                name: name(Token::Arc, n),
            }
        };
        let corners = vec![Vec3::X * 10.0, Vec3::Y * 10.0, Vec3::new(-radius, 10.0 - radius, 0.0)];
        let profile = ProfileLoop {
            segments: vec![
                quarter(10.0, 0.0, 1),
                quarter(radius, FRAC_PI_2, 2),
                segment(corners[2], corners[0], 3),
            ],
            corners,
        };
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let body = extruded_from(&mut world, 1, frame, &[profile], 20.0);
        let mut edges = world.body(body).edges();
        let touching = edges.find(|e| e.lanes().all(|l| matches!(l.face().surface(), Surface::Cylinder(_))));
        let lane = touching
            .and_then(|e| e.lanes().next())
            .expect("the edge between the cylinders");
        ends_differ(lane, &spec(vec![lane.face().id()], [5, 3], [1, 1]))
    };
    // The curvatures differ by 0.2 % and by 1 %; a joint may miss G2 by 0.5 %.
    assert!(!differ(10.02));
    assert!(differ(10.1));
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

#[test]
fn where_only_two_orders_together_fold_the_net_the_second_is_named() {
    let mut world = World::new();
    let (_, face) = trough(&mut world);
    let edges = beside_rounds(&world, face);
    let refused = |edges: &[EdgeId]| {
        let asked = rebuilt_trough(&world, face, 2, edges, Continuity::G2);
        world.clone().freeform(&asked).expect_err("too few spans for G2")
    };
    let named = |edge: EdgeId| FreeformError::EndsDiffer {
        face,
        edge,
        order: Continuity::G2,
    };
    // One order alone leaves a regular net, which runs through the Body: that is told of this Edge.
    for edge in edges {
        assert_eq!(refused(&[edge]), named(edge));
    }
    assert_eq!(refused(&edges), named(edges[1]));
}

#[test]
fn no_order_takes_a_face_off_that_stays_without_it() {
    // The position is fitted before every order, so what the net misses by it is the same with each.
    type Made = (World, FaceId);
    let round: fn() -> Made = || {
        let mut world = World::new();
        let body = rounded_block(&mut world);
        let face = round_of(&world, body);
        (world, face)
    };
    let upper: fn() -> Made = || {
        let mut world = World::new();
        let (_, face, _) = line_into_arc(&mut world);
        (world, face)
    };
    let inner: fn() -> Made = || {
        let mut world = World::new();
        let (_, face) = trough(&mut world);
        (world, face)
    };
    let (mut off, mut held) = (0, 0);
    for made in [round, upper, inner] {
        let (world, face) = made();
        let edges: Vec<EdgeId> = world.face(face).lanes().map(|l| l.edge().id()).collect();
        for space in [
            FreeformSpace::Tolerance {
                degree: [3, 3],
                tolerance: 1.0,
            },
            FreeformSpace::Tolerance {
                degree: [5, 5],
                tolerance: 0.1,
            },
            FreeformSpace::Fixed(NetSpace {
                degree: [3, 3],
                spans: [1, 1],
            }),
            FreeformSpace::Fixed(NetSpace {
                degree: [5, 5],
                spans: [8, 8],
            }),
        ] {
            let within = |orders: &dyn Fn(usize) -> Continuity| {
                let mut asked = spec(vec![face], [3, 3], [1, 1]);
                asked.space = space;
                asked.conditions = edges.iter().enumerate().map(|(k, &e)| (e, Some(orders(k)))).collect();
                world.clone().freeform(&asked).map(|report| report.faces[0].off)
            };
            let plain = within(&|_| Continuity::G0).expect("a net held in position");
            let raised = [Continuity::G1, Continuity::G2, Continuity::G3];
            for (order, side) in raised
                .into_iter()
                .flat_map(|order| (0..edges.len()).map(move |k| (order, k)))
            {
                let one = within(&|k| if k == side { order } else { Continuity::G0 });
                let Ok(miss) = one else { continue };
                assert_eq!(
                    miss.is_some(),
                    plain.is_some(),
                    "{order:?} at {side} in {space:?}: {miss:?}"
                );
                if let (Some(miss), Some(plain), FreeformSpace::Fixed(_)) = (miss, plain, space) {
                    assert_eq!(miss.edge, plain.edge);
                    assert!((miss.gap - plain.gap).abs() < 1e-9, "{miss:?} {plain:?}");
                }
                match miss {
                    Some(_) => off += 1,
                    None => held += 1,
                }
            }
        }
    }
    assert!(off > 0 && held > 0, "both occur: {off} off, {held} held");
}

/// A ring of 90 degrees about the y axis with the section of a drop: one curve that closes at a corner, so its one side
/// runs through the arc of the corner twice, the seam. The Body, the side and the seam; an open sheet without its caps.
fn drop_ring(world: &mut World, capped: bool) -> (BodyId, FaceId, EdgeId) {
    let corner = Vec3::X * 10.0;
    let points = [(16.0, -8.0), (22.0, 0.0), (16.0, 8.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let points = [&[corner], &points[..], &[corner]].concat();
    let knots = KnotVector::new(3, [&[0.0; 4][..], &[0.5], &[1.0; 4]].concat(), false).expect("two spans");
    let curve = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular");
    let drop = ProfileLoop {
        segments: vec![ProfileSegment {
            curve: Curve::Nurbs(Arc::new(curve)),
            t0: 0.0,
            t1: 1.0,
            direction: Direction::Along,
            name: name(Token::Arc, 1),
        }],
        corners: vec![corner],
    };
    let profile = crate::tests::sheet(world, &[drop]);
    let axis = crate::sweep_tests::y_axis();
    let body = world
        .revolve(
            profile,
            &axis,
            FRAC_PI_2,
            name(Token::Body, 2),
            crate::sweep_tests::by_cell,
        )
        .expect("a ring");
    world.remove_body(profile);
    let is_side = |f: &pm_topology::FaceRef<'_>| !matches!(f.surface(), Surface::Plane(_));
    let side = world.body(body).faces().find(is_side).expect("the side").id();
    if !capped {
        let caps: Vec<FaceId> = world
            .body(body)
            .faces()
            .map(|f| f.id())
            .filter(|&f| f != side)
            .collect();
        world.delete_faces(&caps);
    }
    let twice = |e: &pm_topology::EdgeRef<'_>| e.lanes().filter(|l| l.face().id() == side).count() == 2;
    let seam = world.body(body).edges().find(twice).expect("the seam").id();
    (body, side, seam)
}

#[test]
fn a_seam_too_far_from_the_net_fails_with_its_edge() {
    let mut world = World::new();
    let (_, side, seam) = drop_ring(&mut world, false);
    // A cubic of one span does not reach the section of two. Its other Edges are open and only go with the net.
    let mut asked = spec(vec![side], [3, 3], [1, 1]);
    asked.direction = Some(seam);
    let error = world.freeform(&asked).expect_err("the seam cannot be held");
    assert!(
        matches!(error, FreeformError::EdgeOff { edge, gap, most } if edge == seam && gap > most && most == MAX_LOCAL_TOL),
        "{error:?}"
    );
}

#[test]
fn a_face_that_comes_off_stays_closed_at_its_seam_whatever_the_edits_do() {
    let mut world = World::new();
    let (body, side, seam) = drop_ring(&mut world, true);
    let space = NetSpace {
        degree: [3, 3],
        spans: [1, 1],
    };
    let mut asked = spec(vec![side], space.degree, space.spans);
    asked.direction = Some(seam);
    // A control point on one side of the seam, one on the arc towards a cap, and one inside.
    let (at_seam, at_cap, inside) = ([1, 0], [0, 1], [1, 1]);
    edit(&mut asked, side, entry(space, vec![at_seam, at_cap, inside], Vec3::Y));
    let report = world.freeform(&asked).expect("the side comes off its caps");
    let face = &report.faces[0];
    assert!(face.off.is_some() && report.sheets.len() == 1);
    let points = [&face.base, &face.surface].map(|net| net.points().to_vec());
    let rows = face.base.v_knots().count();
    let moved = |[i, j]: [usize; 2]| points[1][i * rows + j] - points[0][i * rows + j];
    assert_eq!([at_seam, at_cap, inside].map(moved), [Vec3::ZERO, Vec3::Y, Vec3::Y]);
    assert_eq!(
        [at_seam, at_cap, inside].map(|[i, j]| face.bound[i * rows + j]),
        [true, false, false]
    );
    name_all(&mut world);
    for body in [body, report.sheets[0]] {
        assert_eq!(world.deep_check(Some(body)), []);
    }
    let edge = world.edge(seam);
    assert!(edge.lanes().count() == 2 && edge.deviation() < LINEAR_RESOLUTION);
}
