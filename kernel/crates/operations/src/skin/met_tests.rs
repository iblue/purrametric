//! Tests of the rule of two vertices that meet and are gone ([`super::gap`]): the wedge of three faces where the rim of
//! a column crosses a ball, one of its faces moved until the two vertices of the wedge pass each other, each against
//! the solid built with the face moved.

use std::collections::BTreeMap;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::Surface;
use pm_numerics::Vec3;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, FaceId, VertexId, World};

use super::gap::Gaps;
use super::{FaceImage, LoopsAsked, SkinError, solid_skin};
use crate::BoolOp;
use crate::boolean_tests::{ball, column, name_all};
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
    let got = solid_skin(&mut world, body, image, keep, LoopsAsked::None);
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
    let nothing = solid_skin(&mut world, body, moved(-4.0), keep, LoopsAsked::None).expect("the skin holds");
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
        let skin = solid_skin(&mut world, body, image, keep, LoopsAsked::None)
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
