//! The update of a complex after vertices moved: the same complex as a conversion from scratch, sharing what the move did
//! not reach.

use std::sync::Arc;

use pm_numerics::{LINEAR_RESOLUTION, SplitMix64, Vec3};

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::complex::{Complex, SubdFaces};
use crate::sharpness::Sharpness;
use crate::subd_error::SubdError;
use crate::surface_support::{jittered, lattice_torus, prism, sphere, torus, tube};
use crate::test_support::{cube, grid, tagged};
use crate::{CageOp, NoGeometry};

/// Both complexes are the same, bit by bit: the same control points and knots in every face, the same curves of the edges,
/// the same vertices. The points are sums of the same terms in the same order, so no rounding differs.
fn assert_same(update: &Complex, scratch: &Complex, what: &str) {
    assert_eq!(update.faces().len(), scratch.faces().len(), "{what}");
    for (k, (a, b)) in update.faces().iter().zip(scratch.faces()).enumerate() {
        assert_eq!(a.surface, b.surface, "{what}: the surface of face {k}");
        assert_eq!(
            (a.key, a.kind, a.reversed),
            (b.key, b.kind, b.reversed),
            "{what}: face {k}"
        );
        assert_eq!(a.sides, b.sides, "{what}: the sides of face {k}");
    }
    assert_eq!(update.edges().len(), scratch.edges().len(), "{what}");
    for (k, (a, b)) in update.edges().iter().zip(scratch.edges()).enumerate() {
        assert_eq!(a.curve, b.curve, "{what}: the curve of edge {k}");
        assert_eq!(
            (a.range, a.ends, a.sharp),
            (b.range, b.ends, b.sharp),
            "{what}: edge {k}"
        );
    }
    assert_eq!(update.vertices(), scratch.vertices(), "{what}: the vertices");
}

/// Moves a random part of the vertices by random offsets and checks the update against the conversion from scratch, then
/// moves some more from the result: a chain of updates.
fn check_updates(name: &str, cage: &Cage, share: usize) {
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let mut positions = cage.positions();
    let mut current = layout.surface(&positions).expect("a surface");
    let mut random = SplitMix64::new(77);
    for round in 0..4 {
        let count = (1 + random.below(share as u64) as usize).min(positions.len());
        let mut moved: Vec<usize> = (0..count)
            .map(|_| random.below(positions.len() as u64) as usize)
            .collect();
        moved.sort_unstable();
        moved.dedup();
        for &v in &moved {
            positions[v] = positions[v]
                + Vec3::new(
                    random.between(-0.03, 0.03),
                    random.between(-0.03, 0.03),
                    random.between(-0.03, 0.03),
                );
        }
        let scratch = layout.surface(&positions).expect("a surface");
        let update = layout.update(&current, &positions, &moved).expect("an update");
        assert_same(&update, &scratch, &format!("{name} round {round}"));
        if moved.len() * 8 < positions.len() && current.faces().len() > 4 {
            let shared = update
                .faces()
                .iter()
                .zip(current.faces())
                .filter(|(a, b)| Arc::ptr_eq(a, b))
                .count();
            assert!(
                shared > 0,
                "{name} round {round}: a move of {} vertices shares no face",
                moved.len()
            );
        }
        current = update;
    }
}

#[test]
fn an_update_is_the_conversion_from_scratch_for_random_moves() {
    check_updates("sphere", &jittered(&sphere(8, 6, 2.0), 0.05, 1), 6);
    check_updates("prism", &jittered(&prism(5, 1.0, 1.0), 0.05, 2), 4);
    check_updates("cube", &jittered(&cube(), 0.05, 3), 3);
    check_updates("tube", &jittered(&tube(8, 4, 1.0, 3.0), 0.03, 4), 5);
    check_updates("torus", &jittered(&torus(8, 6, 3.0, 1.0), 0.03, 5), 8);
    // The one face of a torus with a shift has both ring sides in one edge; a corner tag is a ring of frames.
    check_updates(
        "torus with a shift",
        &jittered(&lattice_torus((8, 0), (3, 6), 0, 3.0, 1.0), 0.03, 10),
        8,
    );
    let corner = cube();
    let vertex = corner.vertices().next().expect("a vertex").0;
    let mut builder = CageBuilder::new(&corner);
    builder.set_corner(vertex, true);
    check_updates("cube with a corner", &jittered(&builder.finish().cage, 0.05, 11), 3);
    let flat = jittered(&grid(8, 8, |i, j| 0.1 * ((i + j) % 3) as f64), 0.03, 6);
    let creased = tagged(
        &flat,
        8,
        &(0..8).map(|i| ((i, 4), (i + 1, 4))).collect::<Vec<_>>(),
        Sharpness::Crease,
    );
    check_updates("creased grid", &creased, 6);
    let semi = tagged(
        &flat,
        8,
        &(0..8).map(|i| ((i, 3), (i + 1, 3))).collect::<Vec<_>>(),
        Sharpness::Semi(2.5),
    );
    check_updates("semi-sharp grid", &semi, 6);
    let op = CageOp::Box(crate::test_support::box_parameters([2.0, 2.0, 2.0], [4, 4, 4]));
    check_updates(
        "box",
        &jittered(&Cage::new().apply(&op, &NoGeometry).expect("a box").cage, 0.03, 7),
        8,
    );
}

#[test]
fn an_update_that_turns_a_closed_component_inside_out_reverses_its_faces() {
    let cage = cube();
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let mut positions = cage.positions();
    let before = layout.surface(&positions).expect("a surface");
    assert!(before.faces().iter().all(|face| !face.reversed));
    // Every vertex through the origin: the cube turned inside out, the same set of faces with the opposite volume.
    let moved: Vec<usize> = (0..positions.len()).collect();
    for p in &mut positions {
        *p = *p * -1.0;
    }
    // The point reflection of a cube is a cube with the same orientation of its faces... the volume of a reflection
    // through a point in three dimensions is negative.
    let scratch = layout.surface(&positions).expect("a surface");
    let update = layout.update(&before, &positions, &moved).expect("an update");
    assert!(update.faces().iter().all(|face| face.reversed));
    assert_same(&update, &scratch, "inside out");
}

#[test]
fn an_update_without_a_move_shares_everything() {
    let cage = jittered(&sphere(6, 4, 1.0), 0.02, 9);
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let positions = cage.positions();
    let before = layout.surface(&positions).expect("a surface");
    let after = layout.update(&before, &positions, &[]).expect("an update");
    assert!(before.faces().iter().zip(after.faces()).all(|(a, b)| Arc::ptr_eq(a, b)));
    assert!(before.edges().iter().zip(after.edges()).all(|(a, b)| Arc::ptr_eq(a, b)));
}

#[test]
fn an_update_that_degenerates_a_face_is_refused() {
    let cage = cube();
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let mut positions = cage.positions();
    let before = layout.surface(&positions).expect("a surface");
    positions[1] = positions[0];
    assert!(layout.update(&before, &positions, &[1]).is_err());
    let _ = CageBuilder::new(&cage);
}

/// Three cubes of side 2, apart on the x axis: three closed components, the vertices of the k-th cube the dense indices
/// 8k to 8k + 7.
fn three_cubes() -> Cage {
    let one = cube();
    let mut builder = CageBuilder::new(&Cage::new());
    for k in 0..3 {
        builder.add_copy(&one, Vec3::new(5.0 * k as f64, 0.0, 0.0));
    }
    let cage = builder.finish().cage;
    let positions = cage.positions();
    for k in 0..3 {
        assert!(
            positions[8 * k..8 * k + 8]
                .iter()
                .all(|p| (p.x - 5.0 * k as f64).abs() <= 1.0),
            "the vertices of cube {k} are numbered together"
        );
    }
    cage
}

#[test]
fn an_update_reverses_the_component_that_turned_over_and_shares_the_others() {
    let cage = three_cubes();
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let mut positions = cage.positions();
    let before = layout.surface(&positions).expect("a surface");
    assert!(before.faces().iter().all(|face| !face.reversed));
    // The middle cube through its centre: the volume of a reflection through a point is negative.
    let moved: Vec<usize> = (8..16).collect();
    for &v in &moved {
        positions[v] = Vec3::new(5.0, 0.0, 0.0) * 2.0 - positions[v];
    }
    let scratch = layout.surface(&positions).expect("a surface");
    let update = layout.update(&before, &positions, &moved).expect("an update");
    assert_same(&update, &scratch, "the middle cube inside out");
    let reversed: Vec<bool> = update.faces().iter().map(|face| face.reversed).collect();
    let (turned, kept): (Vec<_>, Vec<_>) = update
        .faces()
        .iter()
        .zip(before.faces())
        .partition(|(after, _)| after.reversed);
    assert!(!turned.is_empty() && reversed.iter().any(|&r| !r));
    // Every face of the other cubes is the face before; every face of the turned cube is made again.
    assert!(kept.iter().all(|(after, before)| Arc::ptr_eq(after, before)));
    assert!(turned.iter().all(|(after, before)| !Arc::ptr_eq(after, before)));
    // The cube turned back: the faces are reversed no more and equal those of the first complex.
    positions = cage.positions();
    let back = layout.update(&update, &positions, &moved).expect("an update");
    assert_same(&back, &before, "the middle cube turned back");
}

#[test]
fn an_update_that_degenerates_faces_names_the_same_faces_as_a_conversion_from_scratch() {
    let cage = three_cubes();
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let mut positions = cage.positions();
    let before = layout.surface(&positions).expect("a surface");
    // One vertex of the second cube and one of the third onto a neighbour in a face: the faces at them degenerate.
    positions[9] = positions[8];
    positions[17] = positions[16];
    let moved = [9, 17];
    let scratch = layout.surface(&positions).expect_err("degenerate faces");
    let update = layout
        .update(&before, &positions, &moved)
        .expect_err("degenerate faces");
    assert_eq!(update, scratch);
    let SubdError::Degenerate { faces } = update else {
        panic!("{update:?} is not a degenerate face");
    };
    assert!(faces.len() >= 2, "faces at both vertices: {faces:?}");
}

#[test]
fn an_update_that_flattens_a_component_names_the_same_face_as_a_conversion_from_scratch() {
    let cage = three_cubes();
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let mut positions = cage.positions();
    let before = layout.surface(&positions).expect("a surface");
    // The last cube pressed to a thickness of one and a half of the linear resolution: no two corners of a face
    // coincide, and its volume, six times that resolution, is below the resolution of a volume of its size.
    let thickness = 1.5 * LINEAR_RESOLUTION;
    let moved: Vec<usize> = (16..24).collect();
    for &v in &moved {
        positions[v].z *= thickness / 2.0;
    }
    let scratch = layout.surface(&positions).expect_err("no volume");
    let update = layout.update(&before, &positions, &moved).expect_err("no volume");
    assert_eq!(update, scratch);
    assert!(matches!(update, SubdError::ZeroVolume { .. }), "{update:?}");
}
