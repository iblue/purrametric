//! Tests of the operation Freeform: the rows of the table of cases of the feature that the operation decides.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3};
use std::sync::Arc;

use pm_analysis::MissedOrder;
use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::{EditEntry, EditFrame, NetSpace};
use pm_geometry::{
    Circle, Continuity, Curve, CurveEval, Frame, JOINT_LIMITS, Line2, NurbsSurface, PCurve, PCurveEval, Plane, Surface,
    SurfaceEval,
};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Vec2, Vec3, cos, part_bounds, sin};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, CheckScope, Direction, EdgeId, FaceId, Facing, LaneRef, VertexId, World};

use crate::boolean_tests::{block, extruded_from, name_all, tube};
use crate::meownurbs_tests::{line, named};
use crate::prelude::*;
use crate::tests::segment;
use crate::{
    BoundaryCurve, FREEFORM_MAX_SPANS, FreeformEdge, FreeformEdgeChoice, FreeformError, FreeformFace, FreeformReport,
    FreeformSpace, FreeformSpec, MeowPiece, MeowSource, NoChartReason, ProfileLoop, ProfileSegment,
};

fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

/// A Freeform of `faces` into nets of `degree` and `spans`, without direction, conditions or edits.
fn spec(faces: Vec<FaceId>, degree: [usize; 2], spans: [usize; 2]) -> FreeformSpec {
    FreeformSpec {
        faces,
        space: FreeformSpace::Fixed(NetSpace { degree, spans }),
        direction: None,
        conditions: BTreeMap::new(),
        edits: Vec::new(),
        split: false,
    }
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
    // A bilinear net cuts the arcs by their sagitta.
    let (world, _, round, result) = rebuilt([1, 1], [1, 1]);
    match result {
        Err(FreeformError::EdgeOff { edge, gap, .. }) => {
            assert_eq!(edge, arcs_of(&world, round)[0]);
            assert!(gap > MAX_LOCAL_TOL);
        }
        other => panic!("an arc off its face, got {other:?}"),
    }
}

/// A block 20 wide whose sides y = 0 and y = 10 bulge outwards as arcs of the radii `below` and `above`.
fn barrel(world: &mut World, below: f64, above: f64) -> BodyId {
    barrel_of(world, [below, above], 5.0, None)
}

/// The block of [`barrel`], `height` high; with `short` the arc of the side y = 0 is divided into three on one circle,
/// of which the middle one begins at the share `short.0` of the whole and is `short.1` long.
fn barrel_of(world: &mut World, [below, above]: [f64; 2], height: f64, short: Option<(f64, f64)>) -> BodyId {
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
        arc(above, 10.0, 1.0, [0.0, 1.0], 3).0,
        segment(p[3], p[0], 4),
    ]);
    corners[0] = p[0];
    corners.extend([p[1], p[2], p[3]]);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    extruded_from(world, 1, frame, &[ProfileLoop { segments, corners }], height)
}

#[test]
fn of_several_edges_the_net_cannot_reach_the_one_farthest_off_is_named() {
    // A bilinear net cuts both arcs of the end by about their sagitta: 2.68 at the radius 20, 1.27 at 40.
    for (below, above) in [(20.0, 40.0), (40.0, 20.0)] {
        let mut world = World::new();
        let body = barrel(&mut world, below, above);
        let end = facing(&world, body, Vec3::Z);
        match world.freeform(&spec(vec![end], [1, 1], [1, 1])) {
            Err(FreeformError::EdgeOff { edge, gap, .. }) => {
                let Curve::Circle(circle) = world.edge(edge).curve() else {
                    panic!("an arc, got {:?}", world.edge(edge).curve());
                };
                assert_eq!(circle.radius(), 20.0, "radii {below} and {above}");
                assert!(gap > 1.3 && gap < 2.7, "{gap}");
            }
            other => panic!("the arcs missed, got {other:?}"),
        }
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
    let body = barrel_of(&mut world, [20.0, 40.0], height, Some(short));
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
        match end_of_barrel_in(height, (share, length), one).map(|(_, face)| face.deviation) {
            Err(FreeformError::EdgeOff { gap, most, .. }) => {
                assert!((most - short / MIN_FEATURE_FACTOR).abs() < 1e-9, "{most}");
                assert!(gap > most && gap < MAX_LOCAL_TOL, "{gap}");
            }
            other => panic!("a gap the short Edge does not bear, got {other:?}"),
        }
        let (world, face) = end_of_barrel_in(height, (share, length), within).expect("the end rebuilt");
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
    match world.freeform(&asked) {
        Err(FreeformError::ContinuityMissed { edge, order, measured }) => {
            assert_eq!((edge, order), (shared, Continuity::G2));
            // The whole curvature is missing.
            assert!((measured - 1.0).abs() < 1e-6, "{measured}");
        }
        other => panic!("G2 missed, got {other:?}"),
    }
    let mut world = World::new();
    let (body, plane, _, shared) = plane_and_round(&mut world);
    let mut asked = spec(vec![plane], [5, 5], [1, 1]);
    asked.conditions.insert(shared, Some(Continuity::G2));
    let report = world.freeform(&asked).expect("G2 held");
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
fn a_tangency_the_held_sides_contradict_at_a_corner_is_refused_with_the_angle_there() {
    // The upper end of a block asked to be tangent to one wall: its other sides stay in the plane of the end, square to
    // that wall, whatever the spans.
    let by_tolerance = |face| spec_within(vec![face], [5, 5], 0.01);
    let by_numbers = |face| spec(vec![face], [5, 5], [2, 2]);
    for asked in [&by_tolerance as &dyn Fn(FaceId) -> FreeformSpec, &by_numbers] {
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
        let mut asked = asked(upper);
        asked.conditions.insert(edge, Some(Continuity::G1));
        match world.freeform(&asked) {
            Err(FreeformError::CornerOffTangent { edge: named, angle }) => {
                assert_eq!(named, edge);
                assert!((angle - FRAC_PI_2).abs() < 1e-9, "{angle}");
            }
            other => panic!("the corner refused, got {other:?}"),
        }
    }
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
    assert!(face.deviation < 0.01, "{}", face.deviation);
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
    let fewer = fixed(spans - 1);
    assert!(
        matches!(fewer, Err(FreeformError::ContinuityMissed { .. })),
        "{fewer:?}"
    );
    // The same space typed as numbers is the same net.
    let typed = fixed(spans).expect("the space found is accepted").faces.remove(0);
    assert_eq!(typed.base.points(), face.base.points());
    assert_eq!(typed.deviation, face.deviation);
    assert_eq!(typed.edges, face.edges);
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
        let refused = fixed(beyond);
        assert!(
            matches!(refused, Err(FreeformError::ContinuityMissed { .. })),
            "{refused:?}"
        );
        for spans in [beyond + 1, not_smooth] {
            let coarse = fixed(spans).expect("a net within the limits").faces.remove(0);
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
    assert!(report.faces[0].deviation < 1e-9);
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
        assert!(face.deviation <= 0.01, "{}", face.deviation);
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
            Err(FreeformError::EdgeOff { edge, gap, .. }) if !is_cut => {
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
fn a_face_whose_sides_jump_both_ways_stays_whole_and_the_refusal_says_so() {
    let mut world = World::new();
    let upper = jumps_both_ways(&mut world);
    let faces = world.faces().iter().count();
    let asked = |split| FreeformSpec {
        split,
        ..spec_within(vec![upper], [5, 5], 0.01)
    };
    let told = world.freeform(&asked(true));
    let Err(FreeformError::EdgeOffBothWays { edge, gap, .. }) = told else {
        panic!("no net and no cut: {told:?}");
    };
    // The same Edge and gap as without the option, where nothing is said about a cut.
    let plain = world.freeform(&asked(false));
    assert!(
        matches!(plain, Err(FreeformError::EdgeOff { edge: same, gap: also, .. }) if (same, also) == (edge, gap)),
        "{plain:?}"
    );
    assert_eq!(world.faces().iter().count(), faces);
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
fn a_held_side_that_runs_from_a_line_into_an_arc_is_refused_with_the_edge_and_its_gap() {
    // The net has a continuous curvature, the side has not: with the most spans it still misses it by more than the
    // largest tolerance of an Edge, by a tolerance and by numbers alike.
    let by_tolerance = |face| spec_within(vec![face], [5, 5], 0.01);
    let by_numbers = |face| spec(vec![face], [5, 5], [FREEFORM_MAX_SPANS; 2]);
    for asked in [&by_tolerance as &dyn Fn(FaceId) -> FreeformSpec, &by_numbers] {
        let mut world = World::new();
        let (_, upper, side) = line_into_arc(&mut world);
        match world.freeform(&asked(upper)) {
            Err(FreeformError::EdgeOff { edge, gap, .. }) => {
                assert!(side.contains(&edge), "{edge:?} of {side:?}");
                assert!(gap > MAX_LOCAL_TOL && gap < 10.0 * MAX_LOCAL_TOL, "{gap}");
            }
            other => panic!("the side missed, got {other:?}"),
        }
    }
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
        assert!(face.deviation < 0.001 + 1e-6, "{}", face.deviation);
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
fn the_edges_of_a_freeform_are_known_with_their_conditions_whether_its_net_is_or_not() {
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
    asked.edits.push(entry(space, vec![[0, 0]], Vec3::Z));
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
    asked.edits.push(entry(space, vec![[0, 0], [1, 1]], Vec3::Z * 0.5));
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
    asked.edits.push(entry(space, vec![[1, 1]], Vec3::X));
    asked.edits.push(entry(space, vec![[1, 1]], Vec3::X * 20.0));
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
    asked.edits.push(entry(space, middle, -Vec3::Z * 6.0));
    match world.freeform(&asked) {
        Err(FreeformError::Crosses { face, other }) => {
            assert!([face, other] == [top, bottom] || [face, other] == [bottom, top])
        }
        other => panic!("the top through the bottom, got {other:?}"),
    }
}
