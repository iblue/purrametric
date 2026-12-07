//! Tests of the findings of Check: the structure of a cage, what its conversion refuses, and the counts.

use pm_numerics::Vec3;

use crate::test_support::{cube, grid, grid_edge, grid_vertex, tagged};
use crate::{Cage, CageBuilder, CornerFrame, Sharpness, SubdError, SubdFaces};

#[test]
fn a_regular_grid_has_no_irregular_vertex_and_one_boundary_loop() {
    let cage = grid(3, 3, |_, _| 0.0);
    let findings = cage.findings(SubdFaces::Merged);
    assert!(findings.irregular_vertices.is_empty());
    assert!(findings.non_quad_faces.is_empty());
    assert_eq!(findings.boundary_loops.len(), 1);
    assert_eq!(findings.boundary_loops[0].len(), 12);
    // The four corners of the grid are automatic corners: its boundary turns around a single face there.
    assert_eq!(findings.automatic_corners.len(), 4);
    assert!(findings.corner_frames.is_empty());
    assert_eq!(findings.conversion, None);
    let counts = findings.counts();
    assert_eq!(
        (counts.irregular_vertices, counts.highest_valence, counts.refused),
        (0, 0, false)
    );
}

#[test]
fn the_vertices_of_a_cube_are_irregular_with_valence_three() {
    let findings = cube().findings(SubdFaces::Merged);
    assert_eq!(findings.irregular_vertices.len(), 8);
    assert!(findings.irregular_vertices.iter().all(|v| v.valence == 3));
    assert!(findings.boundary_loops.is_empty());
    assert_eq!(findings.counts().highest_valence, 3);
}

#[test]
fn a_triangle_is_a_face_that_is_no_quad_and_its_corners_turn_automatically() {
    let mut builder = CageBuilder::new(&Cage::new());
    let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    let face = builder.add_face(&corners);
    let cage = builder.finish().cage;
    let findings = cage.structure_findings();
    assert_eq!(findings.non_quad_faces, vec![face]);
    // The boundary of a lone triangle turns around a single face at each of its vertices.
    assert_eq!(findings.automatic_corners, corners.to_vec());
    assert_eq!(findings.boundary_loops.len(), 1);
}

#[test]
fn a_crease_that_ends_makes_a_dart_and_a_corner_with_two_faces_is_a_frame() {
    // A 2 × 2 grid with one interior edge creased: the crease ends at the middle vertex, a dart.
    let cage = grid(2, 2, |_, _| 0.0);
    let middle = grid_vertex(&cage, 2, 1, 1);
    let creased = tagged(&cage, 2, &[((1, 1), (2, 1))], Sharpness::Crease);
    assert!(grid_edge(&creased, 2, (1, 1), (2, 1)) == grid_edge(&cage, 2, (1, 1), (2, 1)));
    let findings = creased.structure_findings();
    assert!(findings.irregular_vertices.iter().any(|v| v.vertex == middle));
    assert!(findings.corner_frames.is_empty());

    // A corner tag on a boundary vertex with two faces: its sector of two faces has no cap and is not regular.
    let vertex = grid_vertex(&cage, 2, 1, 0);
    let mut builder = CageBuilder::new(&cage);
    builder.set_corner(vertex, true);
    let findings = builder.finish().cage.structure_findings();
    assert_eq!(findings.corner_frames, vec![CornerFrame { vertex, faces: 2 }]);
    assert_eq!(findings.counts().corner_frames, 1);
}

#[test]
fn what_the_conversion_refuses_is_a_finding_with_its_elements() {
    // Two corners of a face on one spot: the cell has no extent.
    let cage = grid(2, 2, |_, _| 0.0);
    let (a, b) = (grid_vertex(&cage, 2, 0, 0), grid_vertex(&cage, 2, 1, 0));
    let position = cage.vertex(a).position();
    let mut builder = CageBuilder::new(&cage);
    builder.set_position(b, position);
    let cage = builder.finish().cage;
    let findings = cage.findings(SubdFaces::Merged);
    let Some(SubdError::Degenerate { faces }) = &findings.conversion else {
        panic!("a degenerate cell, got {:?}", findings.conversion)
    };
    assert!(!faces.is_empty());
    assert!(findings.counts().refused);
    assert_eq!(cage.conversion_error(SubdFaces::Merged), findings.conversion);
}

#[test]
fn a_cage_without_a_face_has_no_findings_and_converts() {
    let findings = Cage::new().findings(SubdFaces::Merged);
    assert_eq!(findings.counts().irregular_vertices, 0);
    assert_eq!(findings.conversion, None);
}
