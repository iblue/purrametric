//! Tests of the rule of two vertices that meet and are gone ([`super::gap`]): the wedge of three faces where the rim of
//! a column crosses a ball, one of its faces moved until the two vertices of the wedge pass each other, each against
//! the solid built with the face moved.

use std::collections::BTreeMap;
use std::f64::consts::SQRT_2;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{Frame, Surface};
use pm_numerics::{Vec3, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, EdgeId, FaceId, VertexId, World};

use super::SkinError;
use super::corner::has_tangent_faces;
use super::gap::Gaps;
use super::image::FaceImage;
use super::loops::is_lens_between;
use super::shells::solid_skin;
use crate::BoolOp;
use crate::boolean_tests::{ball, block, column, column_on, name_all};
use crate::freeform_tests::rounded_block;
use crate::local_sweep_tests::{Case, Layout, Outcome, Part, keep, run};
use crate::prelude::*;

/// The ball of radius 20 about the origin and the column of radius 5 along z about the axis through (10, 0), from
/// `start` up by `length`. A column from 0 up by 16 starts inside the ball, and its end leaves the ball where the
/// rim crosses the sphere: what lies outside the ball beside the end is a wedge of three faces, the end, the side and
/// the sphere, with three edges between two vertices.
fn layout(start: f64, length: f64) -> Layout {
    Layout {
        centre: Vec3::ZERO,
        radius: 20.0,
        start: Vec3::new(10.0, 0.0, start),
        along: Vec3::Z,
        seam: Vec3::X,
        width: 5.0,
        length,
    }
}

/// The layout whose end makes the wedge ([`layout`]).
fn end_wedge() -> Layout {
    layout(0.0, 16.0)
}

/// Asserts that moving `part` of `layout` by `distance` gives the solids of the solid built with it moved, and that the
/// skin of the solid gives `skin` for it: none where it builds the result by itself, the failure where the solid is
/// taken by its pieces.
fn as_general(layout: Layout, part: Part, distance: f64, skin: Option<SkinError>) {
    let outcome = run(&Case {
        layout,
        rounds: Vec::new(),
        radius: 0.0,
        part,
        distance,
    });
    assert!(
        matches!(outcome, Outcome::Same),
        "{part:?} {distance}: {} {}",
        outcome.kind(),
        outcome.detail()
    );
    let mut world = World::new();
    let body = layout.united(&mut world).expect("the ball and the column unite")[0];
    let chosen = layout.faces(&world, body, part);
    let image = |face: FaceId| {
        if chosen.contains(&face) {
            FaceImage::offset(distance)
        } else {
            FaceImage::identity()
        }
    };
    let got = solid_skin(&mut world, body, image, keep);
    assert_eq!(
        got.as_ref().err().copied(),
        skin,
        "{part:?} {distance}: the skin gives {got:?}"
    );
}

#[test]
fn the_wedge_beside_the_end_of_a_column_in_a_ball_vanishes_or_becomes_a_stub_as_its_vertices_pass() {
    // The end moved in by 4 lies inside the ball: nothing of the wedge is left, and the sphere closes over its hole
    // (the lens faces keep no region, the sphere around the hole drops both rings).
    as_general(end_wedge(), Part::End, -4.0, None);
    // Moved out by 3.6 the rim lies outside the small circle in which the end cuts the sphere: the stub. The ring of
    // the end on the sphere bounds neither the end nor the sphere, and goes.
    as_general(end_wedge(), Part::End, 3.6, None);
    // Moved out by 5 the end no longer cuts the sphere: that ring is empty, and the stub is the same.
    as_general(end_wedge(), Part::End, 5.0, None);
    // The sphere shrunk by 3.5 lies inside the rim of the end: the stub again, the sphere moved.
    as_general(end_wedge(), Part::Sphere, -3.5, None);
}

#[test]
fn a_loop_between_two_vertices_that_met_that_winds_around_its_surface_is_not_read() {
    // The column from 16 up by 24 meets the ball with its start, a wedge of the start, the side and the sphere. The
    // start moved out of the material by 4 lies inside the ball and the two vertices meet; the loop of the side
    // between them winds around the cylinder, between the wedge and the rim of the end: neither a lens nor a hole. The
    // skin fails with the side, and the solid taken by its pieces is the solid built with the start moved.
    let start = layout(16.0, 24.0);
    let mut world = World::new();
    let body = start.united(&mut world).expect("the ball and the column unite")[0];
    let side = start.faces(&world, body, Part::Side)[0];
    as_general(start, Part::Start, 4.0, Some(SkinError::LoopsPass(side)));
}

/// The wedge as a solid of its own, the column of [`end_wedge`] less the ball: the end, the side and a cap on the
/// sphere, three lenses between two vertices. Its end face.
fn wedge(world: &mut World, length: f64) -> (BodyId, FaceId) {
    let body = column(world, 1, 10.0, 0.0, 5.0, 0.0, length);
    let tool = ball(world, 2, Vec3::ZERO, 20.0);
    world
        .boolean(body, &[tool], BoolOp::Subtract)
        .expect("the column less the ball");
    name_all(world);
    let end = world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Plane(_)) && f.normal(f.inner_point()).z > 0.5)
        .expect("the end")
        .id();
    (body, end)
}

#[test]
fn the_wedge_of_three_lenses_with_its_end_moved_in_is_nothing_and_moved_out_the_stub() {
    let mut world = World::new();
    let (body, end) = wedge(&mut world, 16.0);
    assert_eq!(world.body(body).faces().count(), 3);
    assert_eq!(world.body(body).vertices().count(), 2);
    let moved = |distance: f64| {
        move |face: FaceId| {
            if face == end {
                FaceImage::offset(distance)
            } else {
                FaceImage::identity()
            }
        }
    };
    // Moved in by 4: each lens keeps no region, and nothing is left.
    let nothing = solid_skin(&mut world, body, moved(-4.0), keep).expect("the skin holds");
    assert!(nothing.is_none(), "nothing is left of the wedge");
    // Moved out by 3.6 and by 5: the stub, the column up to 19.6 and 21 less the ball.
    for distance in [3.6, 5.0] {
        let mut world = World::new();
        let (body, end) = wedge(&mut world, 16.0);
        let image = |face: FaceId| {
            if face == end {
                FaceImage::offset(distance)
            } else {
                FaceImage::identity()
            }
        };
        let skin = solid_skin(&mut world, body, image, keep)
            .expect("the skin holds")
            .expect("the stub is left");
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(skin.body)), vec![]);
        let stub = world.body(skin.body);
        assert_eq!(
            (stub.faces().count(), stub.edges().count(), stub.vertices().count()),
            (3, 2, 0)
        );
        let got = stub.mass_properties(1e-9).expect("converges").volume;
        let mut general = World::new();
        let (expected, _) = wedge(&mut general, 16.0 + distance);
        let expected = general.body(expected).mass_properties(1e-9).expect("converges").volume;
        assert!(
            (got - expected).abs() < 1e-6 * expected,
            "{distance}: {got} against {expected}"
        );
    }
}

#[test]
fn a_loop_between_two_vertices_that_met_is_a_loop_per_ring() {
    let mut world = World::new();
    let body = end_wedge().united(&mut world).expect("the ball and the column unite")[0];
    let vertices: Vec<VertexId> = world.body(body).vertices().map(|v| v.id()).collect();
    let [v, w] = vertices[..] else {
        panic!("two vertices, got {vertices:?}");
    };
    let none = Gaps::default();
    let gaps = none.with_met(v, w);
    assert!(gaps.is_met(v) && gaps.is_met(w) && !none.is_met(v));
    let index: BTreeMap<FaceId, usize> = world.body(body).faces().enumerate().map(|(k, f)| (f.id(), k)).collect();
    for &face in index.keys() {
        let face = world.face(face);
        // Before, one loop of two lanes; after, two loops of one ring each, the two a pair.
        assert_eq!(none.loops_of(face).iter().map(Vec::len).collect::<Vec<_>>(), vec![2]);
        assert_eq!(gaps.loops_of(face).iter().map(Vec::len).collect::<Vec<_>>(), vec![1, 1]);
        assert!(none.met_loops(face).is_empty());
        let [pair] = gaps.met_loops(face)[..] else {
            panic!("one pair of rings");
        };
        for lane in pair {
            let edge = lane.edge();
            assert!(gaps.is_met_ring(edge) && !none.is_met_ring(edge));
            assert!(matches!(gaps.ends(edge), [None, None]));
            assert!(matches!(none.ends(edge), [Some(_), Some(_)]));
            assert_eq!(gaps.met_cause(edge), Some(SkinError::VertexSplits(v.min(w))));
        }
        // A dropped ring leaves the loops: its pair is no pair any more.
        let dropped = gaps.with_dropped(&world, &[pair[0].edge().id()]);
        assert!(dropped.closes(pair[0].edge().id()) && dropped.holds_edge(pair[0].edge().id()));
        assert!(dropped.met_loops(face).is_empty());
    }
}

/// The half of the width of the blocks that cut the solids of the tests below out of space: beyond all of them.
const FAR: f64 = 60.0;

/// The radius of the leaning column ([`leaning`]) and the height of its axis over the plane z = 0 in the plane x = 0.
const LEANING: (f64, f64) = (10.0, 13.5);

/// A column of radius `radius` whose axis leaves (0, 0, 13.5) downwards at 45°, along x, between the planes x = `start`
/// and x = 10 and above z = `bottom`: the side, two ends and a bottom that meets the side along two edges, from end to
/// end. The start and the bottom meet in a line where the column is lower than `bottom` in the plane of the start. Both
/// its vertices have the start, the bottom and the side.
fn leaning(world: &mut World, radius: f64, start: f64, bottom: f64) -> BodyId {
    let along = Vec3::new(1.0, 0.0, -1.0) * (1.0 / SQRT_2);
    let from = Vec3::new(0.0, 0.0, LEANING.1) - along * FAR;
    let frame = Frame::new(from, along, Vec3::Y).expect("not parallel");
    let body = column_on(world, 1, frame, radius, 2.0 * FAR);
    let kept = block(world, 2, Vec3::new(start, -FAR, bottom), Vec3::new(10.0, FAR, FAR));
    let made = world
        .boolean(body, &[kept], BoolOp::Intersect)
        .expect("the column within the block");
    name_all(world);
    made.bodies[0]
}

/// The thickness from which on the walls of the leaning column leave the start and the bottom no line: r√2 − h, how far
/// the column reaches below the bottom at the start, shrinks by √2 − 1 per distance.
fn leaning_limit() -> f64 {
    (LEANING.0 * SQRT_2 - LEANING.1) / (SQRT_2 - 1.0)
}

/// The images of a solid whose faces keep their place where they are planes across x, and move by `ends` where they are
/// such planes facing −x, by `side` on any other surface than a plane, and by `rest` on any other plane.
fn images(world: &World, body: BodyId, ends: f64, side: f64, rest: f64) -> BTreeMap<FaceId, FaceImage> {
    let distance = |face: pm_topology::FaceRef<'_>| {
        if !matches!(face.surface(), Surface::Plane(_)) {
            return side;
        }
        match face.normal(face.inner_point()).x {
            x if x < -0.5 => ends,
            x if x > 0.5 => 0.0,
            _ => rest,
        }
    };
    let faces = world.body(body).faces();
    faces
        .map(|face| (face.id(), FaceImage::offset(distance(face))))
        .collect()
}

/// The skin of `body` under `images`: its faces, edges and vertices and its volume.
fn skinned(
    world: &mut World,
    body: BodyId,
    images: &BTreeMap<FaceId, FaceImage>,
) -> Result<([usize; 3], f64), SkinError> {
    let skin = solid_skin(world, body, |face| images[&face].clone(), keep)?.expect("a solid is left");
    name_all(world);
    assert_eq!(world.deep_check(Some(skin.body)), vec![]);
    let made = world.body(skin.body);
    let counts = [made.faces().count(), made.edges().count(), made.vertices().count()];
    Ok((counts, made.mass_properties(1e-9).expect("converges").volume))
}

/// The volume of the solid `body`.
fn volume_of(world: &World, body: BodyId) -> f64 {
    world.body(body).mass_properties(1e-9).expect("converges").volume
}

/// Asserts that `got` is `expected`, relative to the size of a solid.
fn assert_volume(got: f64, expected: f64, what: &str) {
    assert!(
        (got - expected).abs() < 1e-6 * expected,
        "{what}: {got} against {expected}"
    );
}

#[test]
fn a_line_whose_vertices_meet_goes_and_the_edges_beyond_them_run_on_into_each_other() {
    // The walls of the leaning column, its ends open. Below the limit the line is there, beyond it the rim of the start
    // is a ring and the two edges of the bottom and the side are one: two edges and two vertices less.
    for (wall, counts) in [
        (1.0, [4, 6, 4]),
        (1.5, [4, 6, 4]),
        (1.6, [4, 4, 2]),
        (2.0, [4, 4, 2]),
        (4.0, [4, 4, 2]),
    ] {
        let mut world = World::new();
        let body = leaning(&mut world, LEANING.0, 0.0, 0.0);
        let moved = images(&world, body, 0.0, -wall, -wall);
        let (got, volume) = skinned(&mut world, body, &moved).unwrap_or_else(|e| panic!("walls of {wall}: {e:?}"));
        assert_eq!(got, counts, "walls of {wall}");
        let mut general = World::new();
        let expected = leaning(&mut general, LEANING.0 - wall, 0.0, wall);
        assert_volume(volume, volume_of(&general, expected), &format!("walls of {wall}"));
    }
}

#[test]
fn at_the_limit_a_line_is_there_or_gone_or_the_skin_names_its_vertex() {
    let limit = leaning_limit();
    for off in [1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8, 0.0] {
        for wall in [limit - off, limit + off] {
            let mut world = World::new();
            let body = leaning(&mut world, LEANING.0, 0.0, 0.0);
            let moved = images(&world, body, 0.0, -wall, -wall);
            match skinned(&mut world, body, &moved) {
                Ok((counts, volume)) => {
                    assert!(counts == [4, 6, 4] || counts == [4, 4, 2], "{off}: {counts:?}");
                    let mut general = World::new();
                    let expected = leaning(&mut general, LEANING.0 - wall, 0.0, wall - 1e-9);
                    assert_volume(volume, volume_of(&general, expected), &format!("{off} from the limit"));
                }
                Err(SkinError::VertexSplits(_)) => assert!(off < 1e-3, "{off} from the limit is told"),
                Err(SkinError::VertexEnds { at, .. }) => {
                    // The way of a vertex is followed in steps down to a 1024th of it.
                    assert!(off < 1e-3, "{off} from the limit is told");
                    assert!((at - limit).abs() < 1e-3 * limit, "{at} against {limit}");
                }
                Err(other) => panic!("{off} from the limit: {other:?}"),
            }
        }
    }
}

#[test]
fn a_corner_is_followed_only_where_no_two_of_its_faces_are_tangent() {
    // Every corner of the leaning column has three normals of its own. In the rounded block those at the ends of
    // the edges along which a side runs into the round have two: no size is told there, whatever the way.
    let tangent = |world: &World, body: BodyId| -> Vec<(bool, bool)> {
        let body = world.body(body);
        let index: BTreeMap<FaceId, usize> = body.faces().enumerate().map(|(k, face)| (face.id(), k)).collect();
        let told = |vertex| has_tangent_faces(vertex, &index);
        body.vertices()
            .map(|vertex| (vertex.edges().any(|edge| edge.is_smooth()), told(vertex)))
            .collect()
    };
    let mut world = World::new();
    let body = leaning(&mut world, LEANING.0, 0.0, 0.0);
    let corners = tangent(&world, body);
    assert!(
        !corners.is_empty() && corners.iter().all(|&found| found == (false, false)),
        "{corners:?}"
    );
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let corners = tangent(&world, body);
    assert!(
        corners.contains(&(true, true)) && corners.contains(&(false, false)),
        "{corners:?}"
    );
    assert!(corners.iter().all(|(smooth, told)| smooth == told), "{corners:?}");
}

#[test]
fn a_line_goes_where_one_of_its_faces_alone_moves() {
    // The start moved out by 1, where the column lies above the plane of the bottom.
    let mut world = World::new();
    let body = leaning(&mut world, LEANING.0, 0.0, 0.0);
    let moved = images(&world, body, 1.0, 0.0, 0.0);
    let (counts, volume) = skinned(&mut world, body, &moved).expect("the skin holds");
    assert_eq!(counts, [4, 4, 2]);
    let mut general = World::new();
    let expected = leaning(&mut general, LEANING.0, -1.0, 0.0);
    assert_volume(volume, volume_of(&general, expected), "the start moved out by 1");
}

/// The cap above z = 12 of a ball of radius `radius` about the origin, between the planes x = `start` and x = 5.
fn cap(world: &mut World, radius: f64, start: f64) -> BodyId {
    let body = ball(world, 1, Vec3::ZERO, radius);
    let kept = block(world, 2, Vec3::new(start, -FAR, 12.0), Vec3::new(5.0, FAR, FAR));
    let made = world
        .boolean(body, &[kept], BoolOp::Intersect)
        .expect("the ball within the block");
    name_all(world);
    made.bodies[0]
}

#[test]
fn a_face_between_two_edges_that_both_go_with_their_vertices_keeps_no_region() {
    // The rim of the cap has the radius 16 for a ball of radius 20, beyond the side at -15, and 14.87 for one of radius
    // 19, short of it: the cap goes on around the side, which is gone.
    let mut world = World::new();
    let body = cap(&mut world, 20.0, -15.0);
    let moved: BTreeMap<FaceId, FaceImage> = world
        .body(body)
        .faces()
        .map(|face| {
            let of_ball = matches!(face.surface(), Surface::Sphere(_));
            (face.id(), FaceImage::offset(if of_ball { -1.0 } else { 0.0 }))
        })
        .collect();
    let (counts, volume) = skinned(&mut world, body, &moved).expect("the skin holds");
    assert_eq!(counts, [3, 3, 2]);
    let mut general = World::new();
    let expected = cap(&mut general, 19.0, -FAR);
    assert_volume(volume, volume_of(&general, expected), "the ball less by 1");
}

#[test]
fn a_face_that_alone_moves_out_past_its_two_neighbours_is_refused_at_its_vertex() {
    // The side at -15 moved out to -17 passes the rim of the cap at -16, and the faces beside it stay: how far they
    // reach beyond themselves is told by how far they move, which is nothing.
    let mut world = World::new();
    let body = cap(&mut world, 20.0, -15.0);
    let moved = images(&world, body, 2.0, 0.0, 0.0);
    let refused = skinned(&mut world, body, &moved).expect_err("the faces beside the side do not reach past it");
    // The error names the way on which the rim goes: the side has moved by 1 when it touches the rim.
    let SkinError::VertexEnds { at, .. } = refused else {
        panic!("{refused:?}");
    };
    assert!((at - 1.0).abs() < 1e-2, "{at}");
}

#[test]
fn a_loop_of_two_edges_is_a_lens_of_its_face_or_a_hole_in_it() {
    // Two columns of radius 5 whose axes lie 6 apart have a lens in common: the end of what they share, and the hole it
    // leaves in the top of a block.
    let shared = |world: &mut World| {
        let first = column(world, 1, 0.0, -3.0, 5.0, -1.0, 12.0);
        let second = column(world, 2, 0.0, 3.0, 5.0, -1.0, 12.0);
        world
            .boolean(first, &[second], BoolOp::Intersect)
            .expect("the columns overlap")
            .bodies[0]
    };
    let of_two = |world: &World, body: BodyId| {
        world
            .body(body)
            .faces()
            .filter(|face| matches!(face.surface(), Surface::Plane(_)))
            .find_map(|face| {
                let lane_loop = face.loops().find(|of| of.lanes().count() == 2)?;
                let edges: Vec<EdgeId> = lane_loop.lanes().map(|lane| lane.edge().id()).collect();
                Some((face.id(), [edges[0], edges[1]]))
            })
            .expect("a plane face with a loop of two edges")
    };
    let mut world = World::new();
    let lens = shared(&mut world);
    let (end, edges) = of_two(&world, lens);
    assert_eq!(is_lens_between(world.face(end), edges), Some(true));
    // One edge twice bounds no loop of two.
    assert_eq!(is_lens_between(world.face(end), [edges[0], edges[0]]), None);
    let around = block(&mut world, 3, Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 10.0));
    let holed = world
        .boolean(around, &[lens], BoolOp::Subtract)
        .expect("the hole through the block")
        .bodies[0];
    let (top, edges) = of_two(&world, holed);
    assert_eq!(is_lens_between(world.face(top), edges), Some(false));
}

#[test]
fn a_line_goes_alone_where_both_other_pairs_of_edges_run_on() {
    // A ball of radius r about (8, 0, 8) above z = 0 and beyond x = 0, whose line x = z = 0 it holds between y = ±4 for
    // r = 12 and not at all for r = 11. A notch across the far end of each of its two circles parts them, so that no
    // other edge runs between the ends of the line.
    let notched = |world: &mut World, radius: f64| {
        let body = ball(world, 1, Vec3::new(8.0, 0.0, 8.0), radius);
        let kept = block(world, 2, Vec3::new(0.0, -FAR, 0.0), Vec3::new(FAR, FAR, FAR));
        let made = world
            .boolean(body, &[kept], BoolOp::Intersect)
            .expect("the ball within the block");
        let reach = 8.0 + sqrt(11.0 * 11.0 - 8.0 * 8.0) - 1.0;
        let above = block(world, 3, Vec3::new(-1.0, -2.0, reach), Vec3::new(2.0, 2.0, FAR));
        let beside = block(world, 4, Vec3::new(reach, -2.0, -1.0), Vec3::new(FAR, 2.0, 2.0));
        let made = world
            .boolean(made.bodies[0], &[above, beside], BoolOp::Subtract)
            .expect("the two notches");
        name_all(world);
        made.bodies[0]
    };
    let mut world = World::new();
    let body = notched(&mut world, 12.0);
    let moved: BTreeMap<FaceId, FaceImage> = world
        .body(body)
        .faces()
        .map(|face| {
            let distance = if matches!(face.surface(), Surface::Sphere(_)) {
                -1.0
            } else {
                0.0
            };
            (face.id(), FaceImage::offset(distance))
        })
        .collect();
    let before = {
        let of = world.body(body);
        [of.faces().count(), of.edges().count(), of.vertices().count()]
    };
    let (counts, volume) = skinned(&mut world, body, &moved).expect("the skin holds");
    // The line goes, and two pairs of edges are one each.
    assert_eq!(counts, [before[0], before[1] - 3, before[2] - 2]);
    let mut general = World::new();
    let expected = notched(&mut general, 11.0);
    assert_volume(volume, volume_of(&general, expected), "the ball less by 1");
}
