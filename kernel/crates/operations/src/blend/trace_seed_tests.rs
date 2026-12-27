//! Tests of the seed of a blend from its neighbour at a joint, asked of the steps of phase B directly.

use crate::SectionCourses;
use std::sync::Arc;

use pm_geometry::{BlendSection, Law};
use pm_numerics::Vec3;
use pm_topology::{BodyId, EdgeId, FaceId, World};

use super::*;
use crate::blend::NARROW_KINK;
use crate::blend::definition::chains_as_told;
use crate::blend_tests::edge_between;
use crate::boolean_tests::{block, name_all};
use crate::prelude::*;
use crate::{BlendChainSpec, BoolOp};

/// The width of the strip of the top beside the rounded edge in [`strip_beside_a_split_wall`], narrower than the
/// radius of the round, so that the ball touches the top beyond it.
const STRIP: f64 = 0.3;

/// A cube of 10, from three blocks united and not merged: the strip of width [`STRIP`] along the wall x = 0 in two
/// halves split at y = 5, and the rest. The tops of both halves are merged into one face, the strip of the top; the
/// wall stays two faces with a smooth edge between them at y = 5. The body, the two halves of the top edge of the wall
/// (y from 0 to 5 and from 5 to 10), the faces of the walls of both halves and the top beyond the strip.
fn strip_beside_a_split_wall(world: &mut World) -> (BodyId, [EdgeId; 2], [FaceId; 2], FaceId) {
    let first = block(world, 1, Vec3::new(0.0, 0.0, 0.0), Vec3::new(STRIP, 5.0, 10.0));
    let second = block(world, 2, Vec3::new(0.0, 5.0, 0.0), Vec3::new(STRIP, 10.0, 10.0));
    let rest = block(world, 3, Vec3::new(STRIP, 0.0, 0.0), Vec3::new(10.0, 10.0, 10.0));
    world
        .boolean(first, &[second, rest], BoolOp::Unite)
        .expect("blocks side by side");
    let between_the_tops = edge_between(world, first, Vec3::new(0.0, 5.0, 10.0), Vec3::new(STRIP, 5.0, 10.0));
    world.merge_faces_along(&[between_the_tops]);
    name_all(world);
    super::super::flag_smooth_edges(world, first);
    let halves = [
        edge_between(world, first, Vec3::new(0.0, 0.0, 10.0), Vec3::new(0.0, 5.0, 10.0)),
        edge_between(world, first, Vec3::new(0.0, 5.0, 10.0), Vec3::new(0.0, 10.0, 10.0)),
    ];
    let wall = |e: EdgeId| {
        world
            .edge(e)
            .faces()
            .find(|f| f.space_box().max.x < STRIP / 2.0)
            .expect("a wall at x = 0")
            .id()
    };
    let beyond = world
        .body(first)
        .faces()
        .find(|f| f.space_box().min.z > 10.0 - 1e-9 && f.space_box().min.x > STRIP / 2.0)
        .expect("the top beyond the strip")
        .id();
    (first, halves, halves.map(wall), beyond)
}

#[test]
fn a_blend_seeded_by_its_neighbour_stands_on_the_face_its_contact_point_lies_on() {
    // The round of r = 1 of the top edge of the wall x = 0 has its contact line on the top at x = 1, beyond the strip
    // of width 0.3 at its edge, and on the wall at z = 9. The first half of the edge, seeded by the cross section of
    // the second half at their joint, stands on the wall of the first half (the contact point at the joint lies on the
    // edge between both walls) and on the top beyond the strip, which it passes. On planes the blend on the faces of
    // the edge is the same blend: the general case.
    let r = 1.0;
    let mut world = World::new();
    let (body, [first, second], walls, beyond) = strip_beside_a_split_wall(&mut world);
    let specs = [BlendChainSpec {
        edges: vec![first, second],
        section: Arc::new(BlendSection::circular(Law::Constant(r))),
        skip_unblendable: false,
        courses: SectionCourses::default(),
    }];
    let found =
        chains_as_told(&mut world, body, &specs, (|_| false, NARROW_KINK), &mut Vec::new()).expect("both halves");
    assert_eq!(found.len(), 1, "one chain of both halves");
    let chain = &found[0];
    let along = Continuations::new();
    let neighbour = blend_of_edge(&world, second, chain, &along).expect("the blend of the second half");
    let seeded = seeded_blend_of_edge(
        &world,
        &BlendOptions::default(),
        (first, chain),
        (&[(0, second)], &[neighbour]),
        &along,
    )
    .expect("no failure")
    .expect("a seed from the second half");
    let own = blend_of_edge(&world, first, chain, &along).expect("the blend on the faces of the edge");
    let top = seeded
        .faces
        .iter()
        .position(|&f| f != walls[0])
        .expect("the side of the top");
    let wall = 1 - top;
    assert_eq!(seeded.supports[wall], walls[0], "the wall of the first half");
    assert_eq!(seeded.supports[top], beyond, "the top beyond the strip");
    assert_eq!(
        seeded.passed[top],
        vec![seeded.faces[top]],
        "the strip of the top is passed"
    );
    assert!(seeded.passed[wall].is_empty(), "the wall is the face of the edge");
    let sides = [SupportSide::Left, SupportSide::Right];
    let e = world.edge(first);
    for t in part_bounds(e.t0(), e.t1(), 4) {
        let y = e.curve().eval(t).y;
        let expected = [(wall, Vec3::new(0.0, y, 10.0 - r)), (top, Vec3::new(r, y, 10.0))];
        for (side, point) in expected {
            let found = seeded.blended.contact_at(sides[side], t).expect("a cross section");
            let general = own.blended.contact_at(sides[side], t).expect("a cross section");
            assert!(found.dist(point) < 1e-9, "at t = {t}: {found:?} against {point:?}");
            assert!(found.dist(general) < 1e-9, "at t = {t}: {found:?} against {general:?}");
        }
    }
}

#[test]
fn a_blend_without_a_neighbour_that_has_a_blend_is_not_seeded() {
    // The same edge, its second half without a blend (not among those that roll): nothing seeds the first.
    let r = 1.0;
    let mut world = World::new();
    let (body, [first, second], _, _) = strip_beside_a_split_wall(&mut world);
    let specs = [BlendChainSpec {
        edges: vec![first, second],
        section: Arc::new(BlendSection::circular(Law::Constant(r))),
        skip_unblendable: false,
        courses: SectionCourses::default(),
    }];
    let found =
        chains_as_told(&mut world, body, &specs, (|_| false, NARROW_KINK), &mut Vec::new()).expect("both halves");
    let seeded = seeded_blend_of_edge(
        &world,
        &BlendOptions::default(),
        (first, &found[0]),
        (&[], &[]),
        &Continuations::new(),
    )
    .expect("no failure");
    assert!(seeded.is_none());
}
