//! Tests of the question whether Faces of the Body end a band around the Vertex at which its chain ends, on bodies
//! whose walls are planes and cylinders, so that it is known by hand where both contacts come to.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{BlendSection, Circle, Curve, Frame, KnotVector, Law, NurbsCurve, Sample, Surface};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, sin_cos, sqrt, tan};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, Direction, EdgeId, FaceId, FaceRef, VertexRef, World};

use super::{ChainEnd, Stance, stance};
use crate::blend::definition::{Chain, chains_of_whole_edges};
use crate::blend::trace::{Continuations, Tracing, trace};
use crate::blend_tests::{blend_sections, edge_between};
use crate::boolean_tests::{block, column, extruded, extruded_along, extruded_from, name_all, prism_at};
use crate::prelude::*;
use crate::tests::segment;
use crate::{
    BlendChainSpec, BlendError, BlendOptions, BoolOp, ProfileLoop, ProfileSegment, Propagation, SectionCourses,
};

/// The block of the tests, from the origin.
const BLOCK: Vec3 = Vec3::new(40.0, 10.0, 10.0);

/// Where the Edge of the block along x, at y = 0 and z = 10, ends in these tests.
const END: Vec3 = Vec3::new(10.0, 0.0, 10.0);

/// The size of the blends: the contact on the top runs at y = 2, the one on the front at z = 8.
const SIZE: f64 = 2.0;

/// The volume of a body, to this relative accuracy.
const VOLUME_TARGET: f64 = 1e-9;

/// A chamfer and a round of [`SIZE`].
fn sections() -> [BlendSection; 2] {
    let size = Law::Constant(SIZE);
    [
        BlendSection::Chamfer(size.clone(), size.clone()),
        BlendSection::circular(size),
    ]
}

/// The blend of the Edges named and no others.
fn options() -> BlendOptions {
    BlendOptions {
        propagation: Propagation::None,
        ..BlendOptions::default()
    }
}

/// The chain of `edge` alone, and its band in `section` with its ends as the kernel closes them.
fn band_on(
    world: &World,
    (body, edge): (BodyId, EdgeId),
    section: &BlendSection,
) -> (Vec<Chain>, Result<Tracing, BlendError>) {
    let spec = BlendChainSpec {
        edges: vec![edge],
        section: Arc::new(section.clone()),
        skip_unblendable: false,
        courses: SectionCourses::default(),
    };
    let options = options();
    let chains = chains_of_whole_edges(world, body, &[spec], (|_| false, options.propagation.kink()))
        .expect("the Edge can be blended");
    let traced = trace(world, &chains, &[], &options, &Continuations::new());
    (chains, traced)
}

/// The Face that ends the blend of `edge` in `section` around its end at `p`, whether the kernel closes it there with
/// Faces of the Body or lays out a flat Face in front of them; none where a flat Face may stand there.
fn wall_at(world: &World, (body, edge): (BodyId, EdgeId), section: &BlendSection, p: Vec3) -> Option<FaceId> {
    let (chains, traced) = band_on(world, (body, edge), section);
    let end = world
        .edge(edge)
        .vertices()
        .find(|v| v.point().coincides(p, LINEAR_RESOLUTION))
        .expect("an end of the Edge")
        .id();
    match traced {
        Ok(Tracing::Traced(traced)) => {
            let k = usize::from(world.edge(edge).end().is_some_and(|v| v.id() == end));
            let holds = |p: &super::TracedPiece| {
                let at = [world.edge(edge).t0(), world.edge(edge).t1()][k];
                p.range.0 <= at && at <= p.range.1
            };
            let i = traced.pieces.iter().position(holds).expect("a piece at the end");
            let asked = ChainEnd::of(world, &traced.pieces, &chains[0], (i, k), end).wall(&chains[0]);
            asked.unwrap_or_else(|_| panic!("the question at {p:?} has an answer"))
        }
        Ok(Tracing::Overlap(..)) => panic!("one blend overlaps nothing"),
        Err(other) => panic!("{section:?}: {other:?}"),
    }
}

/// The Face of `body` whose plane or side holds the point `p` inside its boundary.
fn face_at(world: &World, body: BodyId, p: Vec3) -> FaceId {
    let holds = |f: &FaceRef<'_>| {
        f.distance_below(p, LINEAR_RESOLUTION)
            .is_some_and(|d| d < LINEAR_RESOLUTION)
    };
    let mut faces = world.body(body).faces().filter(holds);
    let face = faces.next().expect("a Face at the point").id();
    assert!(faces.next().is_none(), "{p:?} lies inside one Face");
    face
}

/// The Edge from (0, 0, 10) to [`END`].
fn edge_to_end(world: &World, body: BodyId) -> EdgeId {
    edge_between(world, body, Vec3::new(0.0, 0.0, BLOCK.z), END)
}

/// `body` without what lies beyond the plane through [`END`] on the side of `normal`.
fn cut_beyond(world: &mut World, n: u32, body: BodyId, normal: Vec3) -> BodyId {
    const HALF: f64 = 200.0;
    let across = if normal.cross(Vec3::X).length() > 0.5 {
        Vec3::X
    } else {
        Vec3::Y
    };
    let frame = Frame::new(END, normal, across).expect("not parallel");
    let corners =
        [(-HALF, -HALF), (HALF, -HALF), (HALF, HALF), (-HALF, HALF)].map(|(x, y)| END + frame.x() * x + frame.y() * y);
    let loops = [ProfileLoop {
        segments: (0..4)
            .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners: corners.to_vec(),
    }];
    let tool = extruded_from(world, n, frame, &loops, HALF);
    let done = world.boolean(body, &[tool], BoolOp::Subtract).expect("a cut body");
    let [body] = done.bodies[..] else {
        panic!("one solid, got {:?}", done.bodies);
    };
    body
}

#[test]
fn the_side_across_an_edge_ends_its_blend_at_both_ends() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, BLOCK);
    name_all(&mut world);
    let far = Vec3::new(BLOCK.x, 0.0, BLOCK.z);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, BLOCK.z), far);
    for section in &sections() {
        for (p, inside) in [
            (Vec3::new(0.0, 0.0, BLOCK.z), Vec3::new(0.0, 5.0, 5.0)),
            (far, Vec3::new(BLOCK.x, 5.0, 5.0)),
        ] {
            let wall = face_at(&world, body, inside);
            assert_eq!(wall_at(&world, (body, edge), section, p), Some(wall), "{section:?}");
        }
    }
}

#[test]
fn a_wall_carried_on_ends_a_blend_before_its_vertex_up_to_the_middle_of_the_edge() {
    // The front turns outwards at the Vertex. The contact on the front ends there; the one on the top lies inside it,
    // and the plane beyond the corner, carried on into the block, has cut it SIZE / tan before the Vertex: 4.3 at 25°,
    // and beyond the middle of the Edge at 20°.
    for (turn, reaches) in [(25.0, true), (20.0, false)] {
        let (sin, cos) = sin_cos(f64::to_radians(turn));
        let far = (END.x + 20.0 * cos, -20.0 * sin);
        let mut world = World::new();
        let corners = [(0.0, 0.0), (END.x, 0.0), far, (far.0, BLOCK.y), (0.0, BLOCK.y)];
        let body = prism_at(&mut world, 1, &corners, 0.0, BLOCK.z);
        name_all(&mut world);
        let edge = edge_to_end(&world, body);
        let beyond = face_at(&world, body, Vec3::new(END.x + 10.0 * cos, -10.0 * sin, 5.0));
        for section in &sections() {
            let wall = wall_at(&world, (body, edge), section, END);
            assert_eq!(wall, reaches.then_some(beyond), "{turn}°, {section:?}");
        }
    }
}

/// The block with a groove along z in its front from [`END`] on, 1 deep and 6 wide. With the Edge up to [`END`].
fn groove_in_the_front(world: &mut World) -> (BodyId, EdgeId) {
    const HALF_WIDTH: f64 = 3.0;
    let plate = block(world, 1, Vec3::ZERO, BLOCK);
    let groove = column(world, 2, END.x + HALF_WIDTH, -4.0, 5.0, -1.0, 12.0);
    let done = world.boolean(plate, &[groove], BoolOp::Subtract).expect("a groove");
    name_all(world);
    let body = done.bodies[0];
    (body, edge_to_end(world, body))
}

#[test]
fn a_wall_that_both_contacts_pass_by_ends_nothing() {
    // The contact on the front ends at the rim of the groove, the one on the top passes behind it, 2 from the Edge.
    // Beyond the groove the front goes on, and with it the line of the Edge: the end of the block ends that part, not
    // the one before the groove.
    let mut world = World::new();
    let (body, edge) = groove_in_the_front(&mut world);
    for section in &sections() {
        assert_eq!(wall_at(&world, (body, edge), section, END), None, "{section:?}");
    }
}

#[test]
fn a_step_that_leaves_a_narrower_ridge_ends_nothing() {
    // At the Vertex the front steps back by 1, half as far as the contact on the top lies from the Edge. The step leans
    // away from the section there, and its plane comes to that contact 1 beyond the Vertex, where the step itself has
    // ended and the narrower ridge goes on behind it. It is the same where the step lies in that section, and where it
    // leans back from it, so that its plane comes to that contact 0.2 before the Vertex.
    for lean in [0.5, 0.0, -0.1] {
        let mut world = World::new();
        let corners = [
            (0.0, 0.0),
            (END.x, 0.0),
            (END.x + lean, 1.0),
            (BLOCK.x, 1.0),
            (BLOCK.x, BLOCK.y),
            (0.0, BLOCK.y),
        ];
        let body = prism_at(&mut world, 1, &corners, 0.0, BLOCK.z);
        name_all(&mut world);
        let edge = edge_to_end(&world, body);
        for section in &sections() {
            assert_eq!(wall_at(&world, (body, edge), section, END), None, "{lean}, {section:?}");
        }
    }
}

#[test]
fn a_step_square_to_the_edge_ends_a_blend_only_as_far_as_it_goes_itself() {
    // The step lies in the section through the Vertex, so that both contacts come to its plane at the Vertex, whether
    // it goes on that far or not. The contact on the top, SIZE from the Edge, just reaches it or just passes it.
    for (past, ends) in [(0.01, true), (-0.01, false)] {
        let mut world = World::new();
        let depth = SIZE + past;
        let corners = [
            (0.0, 0.0),
            (END.x, 0.0),
            (END.x, depth),
            (BLOCK.x, depth),
            (BLOCK.x, BLOCK.y),
            (0.0, BLOCK.y),
        ];
        let body = prism_at(&mut world, 1, &corners, 0.0, BLOCK.z);
        name_all(&mut world);
        let edge = edge_to_end(&world, body);
        let step = face_at(&world, body, Vec3::new(END.x, 1.0, 5.0));
        for section in &sections() {
            let wall = wall_at(&world, (body, edge), section, END);
            assert_eq!(wall, ends.then_some(step), "{depth} deep, {section:?}");
        }
    }
}

#[test]
fn a_block_around_the_edge_ends_a_blend_where_the_contacts_come_to_it() {
    // From the Vertex on a block stands around the Edge, its end Face in the section there or turned out of it by 5°.
    // Where it reaches less far from the Edge than the contacts, both pass it by, and the end of the blend is a Face of
    // its own around it. Where it reaches farther, the blend ends on it.
    for (half, ends) in [(SIZE / 2.0, false), (SIZE + 0.5, true)] {
        for lean in [-5.0, 0.0, 5.0] {
            let mut world = World::new();
            let plate = block(&mut world, 1, Vec3::ZERO, BLOCK);
            let back = half * tan(f64::to_radians(lean));
            let far = END.x + 6.0;
            let corners = [(END.x + back, -half), (far, -half), (far, half), (END.x - back, half)];
            let around = prism_at(&mut world, 2, &corners, BLOCK.z - half, 2.0 * half);
            let done = world.boolean(plate, &[around], BoolOp::Unite).expect("one solid");
            name_all(&mut world);
            let body = done.bodies[0];
            let edge = edge_to_end(&world, body);
            let end = face_at(&world, body, END + Vec3::new(back / 2.0, -half / 2.0, half / 2.0));
            for section in &sections() {
                let wall = wall_at(&world, (body, edge), section, END);
                assert_eq!(wall, ends.then_some(end), "{half} around, {lean}°, {section:?}");
            }
        }
    }
}

#[test]
fn a_face_stands_to_the_way_on_by_its_normal_for_both_convexities() {
    // The side across the Edge of a block, asked along x and against it, and the front, which holds the way on.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, BLOCK);
    name_all(&mut world);
    let far = Vec3::new(BLOCK.x, 0.0, BLOCK.z);
    let foot = world.edge(edge_between(&world, body, far, Vec3::new(BLOCK.x, 0.0, 0.0)));
    let side = face_at(&world, body, Vec3::new(BLOCK.x, 5.0, 5.0));
    let front = face_at(&world, body, Vec3::new(20.0, 0.0, 5.0));
    let ask = |face: FaceId, out: Vec3, convex: bool| {
        let lane = foot.lanes().find(|lane| lane.face().id() == face);
        stance(lane.expect("a Lane on the Face"), foot.t0(), (out, convex))
    };
    assert_eq!(ask(side, Vec3::X, true), Stance::FallsOff);
    assert_eq!(ask(side, Vec3::X, false), Stance::Rises);
    assert_eq!(ask(side, -Vec3::X, true), Stance::Rises);
    assert_eq!(ask(front, Vec3::X, true), Stance::RunsAlong);
    assert_eq!(ask(front, Vec3::X, false), Stance::RunsAlong);
    // A sine of a thousandth lies below what a Vertex can hold, one of a tenth above.
    let turned = |sine: f64| Vec3::new(sqrt(1.0 - sine * sine), -sine, 0.0);
    assert_eq!(ask(front, turned(1e-3), true), Stance::RunsAlong);
    assert_eq!(ask(front, turned(0.1), true), Stance::FallsOff);
    assert_eq!(ask(front, turned(-0.1), true), Stance::Rises);
}

#[test]
fn a_contact_that_runs_around_the_body_comes_to_no_wall() {
    // The same groove in the mantle of a shaft: the contact on its end passes behind the groove and runs around.
    let mut world = World::new();
    let shaft = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
    let groove = column(&mut world, 2, 12.0, 0.0, 3.0, -1.0, 12.0);
    let done = world.boolean(shaft, &[groove], BoolOp::Subtract).expect("a groove");
    name_all(&mut world);
    let body = done.bodies[0];
    // Both circles meet at x² + y² = 100 and (x − 12)² + y² = 9.
    let x = (100.0 - 9.0 + 144.0) / 24.0;
    let y = sqrt(100.0 - x * x);
    let ends = [Vec3::new(x, y, 10.0), Vec3::new(x, -y, 10.0)];
    let rim = world
        .body(body)
        .edges()
        .find(|e| {
            let on = |p: Vec3| e.vertices().any(|v| v.point().coincides(p, LINEAR_RESOLUTION));
            ends.into_iter().all(on) && e.middle().coincides(Vec3::new(-10.0, 0.0, 10.0), LINEAR_RESOLUTION)
        })
        .expect("the rest of the rim")
        .id();
    for section in &sections() {
        for p in ends {
            assert_eq!(wall_at(&world, (body, rim), section, p), None, "{section:?} at {p:?}");
        }
    }
}

#[test]
fn a_chain_that_goes_on_ends_by_the_choice_of_its_edges() {
    // The front turns by an angle at the Vertex, inwards, so that the plane beyond comes to the contact on the top
    // SIZE / tan beyond it, on a block long enough for that. Up to the wide kink of the propagation the next Edge
    // continues the chain, also without any turn; beyond, that plane is a wall.
    for (turn, ends) in [(0.0, false), (1.0, false), (4.9, false), (6.0, true)] {
        let (sin, cos) = sin_cos(f64::to_radians(turn));
        let far = (END.x + 150.0 * cos, 150.0 * sin);
        let mut world = World::new();
        let corners = [(0.0, 0.0), (END.x, 0.0), far, (far.0, 20.0), (0.0, 20.0)];
        let body = prism_at(&mut world, 1, &corners, 0.0, BLOCK.z);
        name_all(&mut world);
        let edge = edge_to_end(&world, body);
        let beyond = face_at(&world, body, Vec3::new(END.x + 5.0 * cos, 5.0 * sin, 5.0));
        for section in &sections() {
            let wall = wall_at(&world, (body, edge), section, END);
            assert_eq!(wall, ends.then_some(beyond), "{turn}°, {section:?}");
        }
    }
}

/// The block whose top is parted by a line from [`END`] that leans back from the section there by `lean` on the way
/// across, and whose front turns inwards by 30° at [`END`]. With the Edge up to there and the front beyond it.
fn turned_front_below_a_parted_top(world: &mut World, lean: f64) -> (BodyId, EdgeId, FaceId) {
    let (sin, cos) = sin_cos(f64::to_radians(30.0));
    let behind = (END.x - 20.0 * lean, 20.0);
    let near = [(0.0, 0.0), (END.x, 0.0), behind, (0.0, 20.0)];
    let near = prism_at(world, 1, &near, 0.0, BLOCK.z);
    let far = (END.x + 30.0 * cos, 30.0 * sin);
    let beyond = [(END.x, 0.0), far, (far.0, 20.0), behind];
    let beyond = prism_at(world, 2, &beyond, 0.0, BLOCK.z);
    let done = world.boolean(near, &[beyond], BoolOp::Unite).expect("one block");
    name_all(world);
    let body = done.bodies[0];
    let tops = [5.0, 20.0].map(|x| face_at(world, body, Vec3::new(x, 15.0, BLOCK.z)));
    assert_ne!(tops[0], tops[1], "two Faces in one plane");
    let wall = face_at(world, body, Vec3::new(END.x + 10.0 * cos, 10.0 * sin, 5.0));
    (body, edge_to_end(world, body), wall)
}

#[test]
fn a_wall_beyond_a_face_that_continues_a_support_has_its_rim_on_both() {
    // The line between both Faces of the top stands in the section through the Vertex, or the contact on the top
    // crosses it 0.02 before: it goes on on the farther Face, on which the wall has its rim.
    for lean in [0.0, 0.01] {
        let mut world = World::new();
        let (body, edge, wall) = turned_front_below_a_parted_top(&mut world, lean);
        for section in &sections() {
            assert_eq!(
                wall_at(&world, (body, edge), section, END),
                Some(wall),
                "{lean}, {section:?}"
            );
        }
    }
}

/// A pin of radius 10 along z up to z = 10 that stands in a bore of the same radius, 1.04 beside it along x, of a plate
/// from z = 5 on. With the arc of its rim that lies free in the bore, and the ends of that arc.
fn pin_in_a_wide_bore(world: &mut World) -> (BodyId, EdgeId, [Vec3; 2]) {
    let pin = column(world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
    let plate = block(world, 2, Vec3::new(-20.0, -20.0, 5.0), Vec3::new(20.0, 20.0, 20.0));
    let bore = column(world, 3, 1.04, 0.0, 10.0, 0.0, 30.0);
    let bored = world.boolean(plate, &[bore], BoolOp::Subtract).expect("a bore");
    let done = world.boolean(pin, &bored.bodies, BoolOp::Unite).expect("a pin in it");
    name_all(world);
    let body = done.bodies[0];
    let x: f64 = 0.52;
    let y = sqrt(100.0 - x * x);
    let ends = [Vec3::new(x, -y, 10.0), Vec3::new(x, y, 10.0)];
    (body, edge_between(world, body, ends[0], ends[1]), ends)
}

#[test]
fn a_flat_end_face_keeps_the_wall_beyond_it() {
    // The band of the round is laid out with its flat end Faces, and each of them names the bore: only a finished Body
    // that holds one is refused. In front of a groove that both contacts pass by it names none.
    let mut world = World::new();
    let (body, arc, ends) = pin_in_a_wide_bore(&mut world);
    let bore = face_at(&world, body, Vec3::new(11.04, 0.0, 8.0));
    let round = BlendSection::circular(Law::Constant(1.0));
    let Ok(Tracing::Traced(traced)) = band_on(&world, (body, arc), &round).1 else {
        panic!("the band has a section at both ends");
    };
    assert_eq!(traced.end_faces.len(), 2);
    for end in &traced.end_faces {
        let (v, wall) = end.wall_beyond.expect("the bore ends the band");
        assert_eq!(wall, bore);
        let p = world.vertex(v).point();
        assert!(ends.iter().any(|x| x.coincides(p, LINEAR_RESOLUTION)), "{p:?}");
        assert_eq!(end.refusal(), Some(BlendError::WallBeyondEnd(v, bore)));
    }
    assert_eq!(traced.known_failure(), traced.end_faces[0].refusal());

    let mut world = World::new();
    let (body, edge) = groove_in_the_front(&mut world);
    for section in &sections() {
        let Ok(Tracing::Traced(traced)) = band_on(&world, (body, edge), section).1 else {
            panic!("the band has a section at its end");
        };
        assert_eq!(traced.end_faces.len(), 1, "{section:?}");
        assert_eq!(traced.end_faces[0].refusal(), None, "{section:?}");
        assert_eq!(traced.known_failure(), None, "{section:?}");
    }
}

#[test]
fn a_blend_is_refused_in_front_of_a_wall_far_beyond_its_vertex() {
    // Beyond the Vertex the bore runs into the pin, by 1.04 over a quarter turn: the contact on the side of the pin
    // leaves it at the Vertex, the one on its end 13 farther along the rim, across the rim of the bore.
    let mut world = World::new();
    let (body, arc, ends) = pin_in_a_wide_bore(&mut world);
    let bore = face_at(&world, body, Vec3::new(11.04, 0.0, 8.0));
    let round = BlendSection::circular(Law::Constant(1.0));
    let before = world
        .body(body)
        .mass_properties(VOLUME_TARGET)
        .expect("converges")
        .volume;
    let refused = blend_sections(&mut world, body, &[(vec![arc], Arc::new(round.clone()))], options());
    let Err(BlendError::WallBeyondEnd(v, wall)) = refused else {
        panic!("a flat end would stand in front of the bore: {refused:?}");
    };
    assert_eq!(wall, bore);
    assert!(
        ends.iter()
            .any(|p| world.vertex(v).point().coincides(*p, LINEAR_RESOLUTION))
    );
    let after = world
        .body(body)
        .mass_properties(VOLUME_TARGET)
        .expect("converges")
        .volume;
    assert_eq!(before, after, "a failure leaves the body");
}

/// The block with a wall along z behind its front, from [`END`] on: a cubic spline from there through its control
/// points `outline`, each given by its way along the Edge and its depth behind the front. With the Edge up to [`END`],
/// and the wall.
fn wall_along_a_spline(world: &mut World, outline: [(f64, f64); 6]) -> (BodyId, EdgeId, FaceId) {
    const BEFORE: f64 = -5.0;
    let full = block(world, 1, Vec3::ZERO, BLOCK);
    let below = |(x, y): (f64, f64)| Vec3::new(END.x + x, y, -1.0);
    let poles = [(0.0, 0.0)].into_iter().chain(outline).map(below).collect();
    let knots = vec![0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0];
    let knots = KnotVector::new(3, knots, false).expect("valid knots");
    let spline = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), poles, Vec::new()).expect("regular"),
    ));
    let [.., last] = outline;
    let corners = [(0.0, 0.0), (0.0, BEFORE), (last.0, BEFORE), last].map(below);
    let mut segments: Vec<ProfileSegment> = (0..3)
        .map(|i| segment(corners[i], corners[i + 1], i as u32 + 1))
        .collect();
    segments.push(ProfileSegment {
        curve: spline,
        t0: 0.0,
        t1: 1.0,
        direction: Direction::Against,
        name: segment(corners[3], corners[0], 4).name,
    });
    let loops = [ProfileLoop {
        segments,
        corners: corners.to_vec(),
    }];
    let before = extruded(world, 2, -1.0, &loops, BLOCK.z + 2.0);
    let done = world.boolean(full, &[before], BoolOp::Subtract).expect("a wall");
    name_all(world);
    let body = done.bodies[0];
    let edge = edge_to_end(world, body);
    let bent = |f: &FaceRef<'_>| !matches!(f.surface(), Surface::Plane(_));
    let wall = world.body(body).faces().find(bent).expect("the wall").id();
    (body, edge, wall)
}

#[test]
fn a_wall_that_turns_away_from_the_band_for_a_while_ends_it() {
    // The contact on the front leaves it at the Vertex. 2.2 beyond, the wall has taken nine tenths of the band, and
    // from there on it turns away for more than two widths. Then it runs through the band to the contact on the top,
    // 10.3 beyond the Vertex, or on to the front, and the band goes on behind it.
    let turns_away = [(1.0, 2.4), (4.0, 1.4), (7.0, -0.4)];
    let through = [(10.0, 1.6), (12.0, 3.5), (14.0, 5.0)];
    let back = [(9.0, -0.8), (11.0, -1.2), (13.0, -2.0)];
    for (rest, ends) in [(through, true), (back, false)] {
        let [a, b, c] = turns_away;
        let [d, e, f] = rest;
        let mut world = World::new();
        let (body, edge, wall) = wall_along_a_spline(&mut world, [a, b, c, d, e, f]);
        for section in &sections() {
            let found = wall_at(&world, (body, edge), section, END);
            assert_eq!(found, ends.then_some(wall), "{section:?}");
        }
    }
}

#[test]
fn a_wall_ends_a_round_whose_size_changes_along_the_edge_by_its_size_at_the_vertex() {
    // The end Face falls back from the Vertex by a quarter: the contact on the top, 2 beside the Edge there, comes to
    // it 8 beyond the Vertex. The smooth course of the sizes from 3 to 2, carried on beyond the Vertex, grows again and
    // keeps the contact away from that Face.
    let mut world = World::new();
    let corners = [(0.0, 0.0), (END.x, 0.0), (END.x + 40.0, BLOCK.y), (0.0, BLOCK.y)];
    let body = prism_at(&mut world, 1, &corners, 0.0, BLOCK.z);
    name_all(&mut world);
    let edge = edge_to_end(&world, body);
    let wall = face_at(&world, body, Vec3::new(END.x + 20.0, BLOCK.y / 2.0, 5.0));
    let ends_there = |v: VertexRef<'_>| v.point().coincides(END, LINEAR_RESOLUTION);
    let sizes = if world.edge(edge).end().is_some_and(ends_there) {
        [3.0, SIZE]
    } else {
        [SIZE, 3.0]
    };
    let [first, last] = [0, 1].map(|k| Sample {
        at: k as f64,
        value: sizes[k],
    });
    for law in [Law::Constant(SIZE), Law::smooth(first, last)] {
        let section = BlendSection::circular(law);
        assert_eq!(wall_at(&world, (body, edge), &section, END), Some(wall), "{section:?}");
    }
}

/// The block with its Edge along x cut down beyond [`END`] by two planes that fall by `fall` along it, one from the top
/// and one from the front, whose rims there lean from the section by `leans` on the way across.
fn falling_ridge(world: &mut World, fall: f64, leans: [f64; 2]) -> (BodyId, EdgeId) {
    let body = block(world, 1, Vec3::ZERO, BLOCK);
    let normal = |across: Vec3, out: Vec3, lean: f64| (Vec3::X * fall - across * (fall * lean) + out).normalized();
    let above = normal(Vec3::Y, Vec3::Z, leans[0]).expect("a normal");
    let before = normal(-Vec3::Z, -Vec3::Y, leans[1]).expect("a normal");
    let body = cut_beyond(world, 2, body, above);
    let body = cut_beyond(world, 3, body, before);
    name_all(world);
    (body, edge_to_end(world, body))
}

#[test]
fn two_faces_end_a_blend_that_leaves_its_supports_over_both() {
    // Beyond the Vertex the ridge falls by a half between two planes. Their rims stand in the section, so that both
    // contacts leave in it and go through a plane each; or the rim on the top leans by half the way across, and the
    // contact there leaves 1 farther on than the one on the front.
    for leans in [[0.0, 0.0], [0.5, 0.0], [0.0, 0.5]] {
        let mut world = World::new();
        let (body, edge) = falling_ridge(&mut world, 0.5, leans);
        for section in &sections() {
            let wall = wall_at(&world, (body, edge), section, END).expect("both planes end the band");
            let normal = world.face(wall).normal(world.face(wall).inner_point());
            assert!(
                normal.x > 0.1 && (normal.z > 0.5 || normal.y < -0.5),
                "one of both planes: {normal:?}"
            );
        }
    }
}

#[test]
fn a_band_that_a_flat_end_has_cut_off_before_the_middle_of_its_edge_is_asked_at_the_vertex() {
    // A flat Face that leans back over the Edge leaves a part of the band, here a quarter of it, and nothing on the half
    // near the Vertex. The end wall of the block closes the band at the Vertex all the same.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, BLOCK);
    name_all(&mut world);
    let far = Vec3::new(BLOCK.x, 0.0, BLOCK.z);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, BLOCK.z), far);
    let (t0, t1) = (world.edge(edge).t0(), world.edge(edge).t1());
    for section in &sections() {
        let (chains, traced) = band_on(&world, (body, edge), section);
        let Ok(Tracing::Traced(mut traced)) = traced else {
            panic!("{section:?}: the end walls close the band");
        };
        assert_eq!(traced.pieces.len(), 1, "one piece on the Edge");
        for (k, x) in [(0, 0.0), (1, BLOCK.x)] {
            let wall = face_at(&world, body, Vec3::new(x, 5.0, 5.0));
            let end = [world.edge(edge).start(), world.edge(edge).end()][k]
                .expect("an open Edge")
                .id();
            traced.pieces[0].range = [(t1 - (t1 - t0) / 4.0, t1), (t0, t0 + (t1 - t0) / 4.0)][k];
            let asked = ChainEnd::of(&world, &traced.pieces, &chains[0], (0, k), end).wall(&chains[0]);
            assert!(matches!(asked, Ok(Some(found)) if found == wall), "{section:?} at {x}");
        }
    }
}

/// The block as far as `length` beyond [`END`], and there only what lies above the plane that falls back at 45° from
/// the line of the Edge: the line goes on as the rim of an overhang over a ledge, which slopes back by 12° along the
/// front and out by 12° across it. With the Edge up to [`END`].
fn overhang(world: &mut World, length: f64) -> (BodyId, EdgeId) {
    let slope = tan(f64::to_radians(12.0));
    let full = block(world, 1, Vec3::ZERO, Vec3::new(END.x + length, BLOCK.y, BLOCK.z));
    let on_the_ledge = |y: f64, z: f64| Vec3::new(END.x - slope * (END.z - z) + slope * y, y, z);
    let corners = [
        on_the_ledge(-10.0, 20.0),
        on_the_ledge(-10.0, -10.0),
        on_the_ledge(20.0, -10.0),
    ];
    let loops = [ProfileLoop {
        segments: (0..3)
            .map(|i| segment(corners[i], corners[(i + 1) % 3], i as u32 + 1))
            .collect(),
        corners: corners.to_vec(),
    }];
    let ledge = Frame::new(END, Vec3::new(1.0, -slope, -slope), Vec3::Y).expect("not parallel");
    let below = extruded_along(world, 2, ledge, &loops, Vec3::X * 100.0);
    let done = world.boolean(full, &[below], BoolOp::Subtract).expect("an overhang");
    name_all(world);
    let body = done.bodies[0];
    (body, edge_to_end(world, body))
}

#[test]
fn a_face_that_runs_along_the_band_does_not_end_it() {
    // The contact on the front leaves it at the ledge, the one on the top at the end of the block. Between them the
    // Face below the overhang cuts every section in its middle, and what is left of the band goes on along it: over 10
    // beyond the Vertex, 3.5 times its width, that is a ridge of its own; over 2 the end of the block still ends the
    // band.
    for (length, ends) in [(10.0, false), (2.0, true)] {
        let mut world = World::new();
        let (body, edge) = overhang(&mut world, length);
        for section in &sections() {
            let wall = wall_at(&world, (body, edge), section, END);
            assert_eq!(wall.is_some(), ends, "{length}, {section:?}: {wall:?}");
        }
    }
}

/// The block as far as `length` beyond [`END`], with a step on it from there on whose wall leans over the Edge: its rim
/// on the top leaves the Vertex at 45° to the Edge, and below the top its plane goes away from the end. With the Edge
/// up to [`END`].
fn step_on_the_top(world: &mut World, length: f64) -> (BodyId, EdgeId) {
    const HIGH: f64 = 20.0;
    const LEAN: f64 = 0.3;
    let full = block(world, 1, Vec3::ZERO, Vec3::new(END.x + length, BLOCK.y, HIGH));
    let on_the_wall = |y: f64, z: f64| Vec3::new(END.x + y - LEAN * (z - END.z), y, z);
    let corners = [
        on_the_wall(-10.0, END.z),
        on_the_wall(-10.0, 30.0),
        on_the_wall(20.0, 30.0),
        on_the_wall(20.0, END.z),
    ];
    let loops = [ProfileLoop {
        segments: (0..4)
            .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners: corners.to_vec(),
    }];
    let wall = Frame::new(END, Vec3::new(-1.0, 1.0, -LEAN), Vec3::Z).expect("not parallel");
    let before = extruded_along(world, 2, wall, &loops, Vec3::X * -100.0);
    let done = world.boolean(full, &[before], BoolOp::Subtract).expect("a step");
    name_all(world);
    let body = done.bodies[0];
    (body, edge_to_end(world, body))
}

#[test]
fn a_contact_that_goes_in_under_a_rising_face_leaves_the_band_open() {
    // The contact on the top comes to the step 2 beyond the Vertex and goes on inside the material below it, the one on
    // the front leaves at the end of the block, 1.5 farther on, half a width of the band. In between no Face bounds the
    // band below the step, and the end of the block closes nothing there.
    let mut world = World::new();
    let (body, edge) = step_on_the_top(&mut world, 3.5);
    for section in &sections() {
        assert_eq!(wall_at(&world, (body, edge), section, END), None, "{section:?}");
    }
    let hollow = hollow_of(&mut world, body);
    let edge = edge_to_end(&world, hollow);
    for section in &sections() {
        assert_eq!(wall_at(&world, (hollow, edge), section, END), None, "{section:?}");
    }
}

/// `body`, which lies in [`BLOCK`], as the hollow of a block around it: every Edge opens the other way there, between
/// the same Faces.
fn hollow_of(world: &mut World, body: BodyId) -> BodyId {
    const WALL: Vec3 = Vec3::new(20.0, 20.0, 20.0);
    let around = block(world, 9, -WALL, BLOCK + WALL);
    let done = world.boolean(around, &[body], BoolOp::Subtract).expect("a hollow");
    name_all(world);
    done.bodies[0]
}

#[test]
fn a_concave_blend_ends_where_the_convex_one_between_the_same_faces_does() {
    // In the hollow of a body the ball rolls on the same Faces as around it, in the air instead of the material.
    let assert_ends = |world: &mut World, body: BodyId, ends: bool| {
        let hollow = hollow_of(world, body);
        let edge = edge_to_end(world, hollow);
        for section in &sections() {
            let wall = wall_at(world, (hollow, edge), section, END);
            assert_eq!(wall.is_some(), ends, "{section:?}: {wall:?}");
        }
    };
    let mut world = World::new();
    let (ridge, _) = falling_ridge(&mut world, 0.5, [0.5, 0.0]);
    assert_ends(&mut world, ridge, true);
    for (length, ends) in [(10.0, false), (2.0, true)] {
        let mut world = World::new();
        let (ledge, _) = overhang(&mut world, length);
        assert_ends(&mut world, ledge, ends);
    }
}

#[test]
fn a_wall_that_falls_off_along_the_edge_ends_the_blend_beyond_its_vertex() {
    // Beyond the Vertex a round of radius 60 about an axis across the Edge falls off from its line, tangent to it and
    // so without a width at the Vertex. It comes to both contacts 13 beyond, 4.6 widths of the band.
    const RADIUS: f64 = 60.0;
    const BEYOND: f64 = 80.0;
    let outwards = Vec3::new(0.0, -1.0, 1.0) * sqrt(0.5);
    let across = outwards.cross(Vec3::X);
    let on_the_line = |x: f64, out: f64| END + Vec3::X * x + outwards * out;
    let at = |x: f64, out: f64| on_the_line(x, out) - across * BEYOND;
    let corners = [
        at(0.0, 0.0),
        at(RADIUS, -RADIUS),
        at(RADIUS, -BEYOND),
        at(-BEYOND, -BEYOND),
        at(-BEYOND, BEYOND),
        at(0.0, BEYOND),
    ];
    let axis = Frame::new(at(0.0, -RADIUS), across, outwards).expect("not parallel");
    let mut segments = vec![ProfileSegment {
        curve: Curve::Circle(Circle::new(axis, RADIUS)),
        t0: 0.0,
        t1: std::f64::consts::FRAC_PI_2,
        direction: Direction::Along,
        name: segment(corners[0], corners[1], 1).name,
    }];
    segments.extend((1..6).map(|i| segment(corners[i], corners[(i + 1) % 6], i as u32 + 1)));
    let loops = [ProfileLoop {
        segments,
        corners: corners.to_vec(),
    }];
    let mut world = World::new();
    let full = block(&mut world, 1, Vec3::ZERO, BLOCK);
    let side = Frame::new(corners[0], across, Vec3::X).expect("not parallel");
    let kept = extruded_from(&mut world, 2, side, &loops, 2.0 * BEYOND);
    let done = world
        .boolean(full, &[kept], BoolOp::Intersect)
        .expect("a block that falls off");
    name_all(&mut world);
    let body = done.bodies[0];
    let edge = edge_to_end(&world, body);
    let (sin, cos) = sin_cos(0.3);
    let wall = face_at(&world, body, on_the_line(RADIUS * sin, -RADIUS * (1.0 - cos)));
    for section in &sections() {
        assert_eq!(wall_at(&world, (body, edge), section, END), Some(wall), "{section:?}");
    }
}

#[test]
fn a_ball_that_does_not_fit_a_round_of_its_support_goes_no_farther() {
    // Behind the groove the top goes over into a wall in a round of radius 1, narrower than the ball: its contact comes
    // to the smooth Edge there and would run back on the round.
    let mut world = World::new();
    let plate = block(&mut world, 1, Vec3::ZERO, BLOCK);
    let groove = column(&mut world, 2, END.x + 3.0, -4.0, 5.0, -1.0, 12.0);
    let (from, to) = (Vec3::new(29.0, 0.0, 10.0), Vec3::new(30.0, 0.0, 11.0));
    let corners = [
        from,
        to,
        Vec3::new(30.0, 0.0, 20.0),
        Vec3::new(40.0, 0.0, 20.0),
        Vec3::new(40.0, 0.0, 10.0),
    ];
    let axis = Frame::new(Vec3::new(29.0, 0.0, 11.0), -Vec3::Y, -Vec3::Z).expect("not parallel");
    let mut segments = vec![ProfileSegment {
        curve: Curve::Circle(Circle::new(axis, 1.0)),
        t0: 0.0,
        t1: std::f64::consts::FRAC_PI_2,
        direction: Direction::Along,
        name: segment(from, to, 1).name,
    }];
    segments.extend((1..5).map(|i| segment(corners[i], corners[(i + 1) % 5], i as u32 + 1)));
    let loops = [ProfileLoop {
        segments,
        corners: corners.to_vec(),
    }];
    let side = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("not parallel");
    let riser = extruded_from(&mut world, 3, side, &loops, BLOCK.y);
    let grooved = world.boolean(plate, &[groove], BoolOp::Subtract).expect("a groove");
    let done = world
        .boolean(grooved.bodies[0], &[riser], BoolOp::Unite)
        .expect("a wall on the block");
    world.merge_faces_along(&done.edges);
    name_all(&mut world);
    let body = done.bodies[0];
    let edge = edge_to_end(&world, body);
    for section in &sections() {
        assert_eq!(wall_at(&world, (body, edge), section, END), None, "{section:?}");
    }
}
