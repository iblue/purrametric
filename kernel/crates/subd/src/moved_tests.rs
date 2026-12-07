//! Tests of a cage moved as a whole: the positions, the faces under a reflection, and the symmetries carried along.

use std::f64::consts::FRAC_PI_3;

use pm_numerics::{Transform, Vec3};

use crate::symmetry_tests::{centred_box, mirrored, tube, turned};
use crate::test_support::grid;
use crate::{Cage, Element};

/// A motion of every kind in one: a turn about a slanted axis and a shift.
fn rigid() -> Transform {
    Transform::from_rotation(Vec3::new(1.0, 2.0, 3.0).normalized().expect("an axis"), FRAC_PI_3)
        .then(&Transform::from_translation(Vec3::new(4.0, -5.0, 6.0)))
}

/// The positions of the expansion of a cage by the number of the element and its image.
fn expanded_positions(cage: &Cage) -> Vec<(u32, u32, Vec3)> {
    let expansion = cage.expansion().expect("expands");
    let mut positions: Vec<(u32, u32, Vec3)> = expansion
        .cage()
        .vertices()
        .map(|(id, vertex)| {
            let (source, image) = expansion.source(Element::Vertex(id));
            let Element::Vertex(source) = source else {
                panic!("the source of a vertex is a vertex")
            };
            (cage.vertex(source).number(), image, vertex.position())
        })
        .collect();
    positions.sort_by_key(|&(number, image, _)| (number, image));
    positions
}

fn assert_moved(cage: &Cage, motion: &Transform) {
    let moved = cage.moved(motion);
    assert_eq!(moved.check(), Ok(()));
    assert_eq!(moved.content().next, cage.content().next, "the numbers stay");
    let (before, after) = (expanded_positions(cage), expanded_positions(&moved));
    assert_eq!(before.len(), after.len());
    for ((number, image, p), (number_after, image_after, q)) in before.iter().zip(&after) {
        assert_eq!((number, image), (number_after, image_after), "the same elements");
        assert!(
            motion.apply_point(*p).coincides(*q, 1e-9),
            "vertex {number} image {image}: {p:?} moved is {q:?}"
        );
    }
}

#[test]
fn a_cage_without_symmetry_has_every_position_moved_and_a_reflection_turns_its_faces() {
    let cage = grid(2, 2, |i, j| 0.1 * (i + j) as f64);
    assert_moved(&cage, &rigid());
    let mirror = Transform::from_reflection(Vec3::new(1.0, 0.0, 0.0), Vec3::X);
    let moved = cage.moved(&mirror);
    assert_eq!(moved.check(), Ok(()));
    // The faces run the other way round.
    let (first, _) = cage.faces().next().expect("a face");
    let before: Vec<u32> = cage
        .face(first)
        .corners()
        .iter()
        .map(|&c| cage.vertex(c).number())
        .collect();
    let after: Vec<u32> = moved
        .face(first)
        .corners()
        .iter()
        .map(|&c| moved.vertex(c).number())
        .collect();
    assert_eq!(after, before.iter().rev().copied().collect::<Vec<_>>());
}

#[test]
fn the_planes_of_a_mirror_symmetry_move_with_the_cage_in_every_kind_of_motion() {
    let cage = mirrored(&centred_box([2.0, 2.0, 2.0], [2, 2, 2]), 2);
    assert_eq!(cage.symmetries().len(), 1);
    for motion in [
        Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)),
        rigid(),
        Transform::from_reflection(
            Vec3::new(0.5, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0).normalized().expect("normal"),
        ),
    ] {
        assert_moved(&cage, &motion);
    }
}

#[test]
fn the_axis_of_a_radial_symmetry_moves_with_the_cage_and_the_seam_stays_exact() {
    let cage = turned(&tube(12, 2), 3);
    assert_eq!(cage.symmetries().len(), 1);
    for motion in [
        Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)),
        rigid(),
        Transform::from_reflection(Vec3::new(0.5, 0.0, 0.0), Vec3::X),
        Transform::from_reflection(Vec3::ZERO, Vec3::new(1.0, 2.0, 3.0).normalized().expect("normal")),
    ] {
        assert_moved(&cage, &motion);
    }
}
