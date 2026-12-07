//! The surface of a cage: the cases of the table, and the checks every complex must pass.

use crate::apply::CageOp;
use crate::cage::Cage;
use crate::complex::{Complex, SubdFaces};
use crate::sharpness::Sharpness;
use crate::source::NoGeometry;
use crate::surface_support::{
    EDGE_TOLERANCE, cage_characteristic, jittered, kinds, prism, sphere, torus, tube, two_cubes, worst_curvature_jump,
    worst_edge_gap, worst_smooth_edge_turn, worst_vertex_gap,
};
use crate::test_support::{box_parameters, cube, grid, tagged};

/// The complex of a cage, after the checks every complex passes: the edges lie on the sides of their faces, the vertices
/// are the corners of the faces, the characteristic is that of the cage, and smooth edges are G1.
pub(crate) fn checked(name: &str, cage: &Cage, option: SubdFaces) -> Complex {
    cage.check().expect("the cage is valid");
    let layout = cage.layout(option).unwrap_or_else(|error| panic!("{name}: {error:?}"));
    let complex = layout
        .surface(&cage.positions())
        .unwrap_or_else(|error| panic!("{name}: {error:?}"));
    let gap = worst_edge_gap(&complex, 17);
    assert!(
        gap < EDGE_TOLERANCE,
        "{name}: an edge lies {gap:e} from the side of a face"
    );
    let gap = worst_vertex_gap(&complex);
    assert!(
        gap < EDGE_TOLERANCE,
        "{name}: a vertex lies {gap:e} from the corner of a face"
    );
    assert_eq!(
        complex.euler_characteristic(),
        cage_characteristic(cage),
        "{name}: the characteristic of the complex is that of the cage"
    );
    let turn = worst_smooth_edge_turn(&complex, 9);
    assert!(
        turn < 1e-6,
        "{name}: the normals of two faces turn by {turn:e} along a smooth edge"
    );
    let (rectangles, caps, frames) = kinds(&complex);
    println!(
        "{name}: {} faces ({rectangles} rectangles, {caps} caps, {frames} frames), {} edges, {} vertices, gap {gap:e}, turn {turn:e}",
        complex.faces().len(),
        complex.edges().len(),
        complex.vertices().len()
    );
    complex
}

#[test]
fn a_regular_grid_is_one_rectangle_with_a_boundary_of_four_edges() {
    let cage = grid(4, 3, |i, j| 0.2 * ((i * 7 + j * 3) % 5) as f64);
    let complex = checked("grid", &cage, SubdFaces::Merged);
    assert_eq!(complex.faces().len(), 1);
    assert_eq!(complex.vertices().len(), 4);
    assert_eq!(complex.edges().len(), 4);
    assert!(
        complex.edges().iter().all(|edge| edge.sharp),
        "the boundary of a grid is sharp"
    );
}

#[test]
fn a_tube_is_one_periodic_face_with_two_ring_edges() {
    let cage = tube(6, 3, 1.0, 2.0);
    let complex = checked("tube", &cage, SubdFaces::Merged);
    assert_eq!(complex.faces().len(), 1);
    assert_eq!(complex.edges().len(), 2);
    assert!(complex.edges().iter().all(|edge| edge.ends.is_none()));
    assert!(complex.faces()[0].surface.u_knots().is_periodic());
}

#[test]
fn a_torus_is_one_face_periodic_in_both_directions_without_edges() {
    let cage = torus(8, 6, 3.0, 1.0);
    let complex = checked("torus", &cage, SubdFaces::Merged);
    assert_eq!(complex.faces().len(), 1);
    assert!(complex.edges().is_empty());
    let surface = &complex.faces()[0].surface;
    assert!(surface.u_knots().is_periodic() && surface.v_knots().is_periodic());
}

#[test]
fn a_cube_is_twenty_four_caps_in_eight_fans() {
    let complex = checked("cube", &cube(), SubdFaces::Merged);
    assert_eq!(kinds(&complex), (0, 24, 0));
    assert_eq!(complex.faces().len(), 24);
    assert!(!complex.faces()[0].reversed);
}

#[test]
fn a_box_of_three_by_three_by_three_faces_has_eight_caps_and_rectangles_between_them() {
    let op = CageOp::Box(box_parameters([1.0, 1.0, 1.0], [3, 3, 3]));
    let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    let complex = checked("box 3 3 3", &cage, SubdFaces::Merged);
    let (rectangles, caps, _) = kinds(&complex);
    assert_eq!(caps, 24, "eight caps of three cells");
    assert!(rectangles > 0);
}

#[test]
fn a_sphere_with_poles_has_caps_of_the_pole_and_of_the_triangles() {
    let cage = sphere(12, 6, 2.0);
    let complex = checked("sphere", &cage, SubdFaces::Merged);
    let (_, caps, _) = kinds(&complex);
    // Per pole one cap of 12 cells, and 12 caps of 3 cells for the face points of the triangles.
    assert_eq!(caps, 2 * (12 + 12 * 3));
}

#[test]
fn a_prism_has_caps_at_its_corners_and_at_the_face_points_of_its_ends() {
    let cage = prism(5, 1.0, 1.0);
    let complex = checked("prism 5", &cage, SubdFaces::Merged);
    let (_, caps, _) = kinds(&complex);
    // The ten corners of valence 3 have a cap of 3 cells each, the face points of the two pentagons one of 5 cells each.
    assert_eq!(caps, 10 * 3 + 2 * 5);
}

#[test]
fn two_components_are_converted_independently() {
    let cage = two_cubes(3.0);
    let complex = checked("two cubes", &cage, SubdFaces::Merged);
    assert_eq!(complex.components().len(), 2);
    assert!(complex.components().iter().all(|c| c.closed && c.faces.len() == 24));
}

#[test]
fn a_creased_loop_on_a_grid_is_a_chain_of_sharp_edges() {
    let cage = grid(6, 6, |i, j| 0.1 * ((i + 2 * j) % 3) as f64);
    let loop_edges: Vec<((usize, usize), (usize, usize))> = (0..6).map(|i| ((i, 3), (i + 1, 3))).collect();
    let cage = tagged(&cage, 6, &loop_edges, Sharpness::Crease);
    let complex = checked("creased loop", &cage, SubdFaces::Merged);
    assert_eq!(complex.faces().len(), 2, "one rectangle on each side of the crease");
}

#[test]
fn a_crease_that_ends_inside_a_grid_is_a_dart_with_a_cap_of_four_cells() {
    let cage = grid(4, 4, |i, j| 0.1 * ((i * j) % 3) as f64);
    let edges: Vec<((usize, usize), (usize, usize))> = vec![((0, 2), (1, 2)), ((1, 2), (2, 2))];
    let cage = tagged(&cage, 4, &edges, Sharpness::Crease);
    let complex = checked("dart", &cage, SubdFaces::Merged);
    let (_, caps, _) = kinds(&complex);
    assert_eq!(caps, 4);
}

#[test]
fn a_semi_sharp_loop_is_smooth_after_its_steps() {
    let cage = grid(6, 6, |i, j| 0.1 * ((i + 2 * j) % 3) as f64);
    let loop_edges: Vec<((usize, usize), (usize, usize))> = (0..6).map(|i| ((i, 3), (i + 1, 3))).collect();
    let cage = tagged(&cage, 6, &loop_edges, Sharpness::Semi(2.0));
    let layout = cage.layout(SubdFaces::Merged).expect("a grid has a layout");
    assert_eq!(
        layout.levels.iter().copied().max(),
        Some(2),
        "the sharpness 2 is gone after two steps"
    );
    let complex = checked("semi-sharp loop", &cage, SubdFaces::Merged);
    // The surface has no cap and, beside the boundary of the grid, no sharp edge: the loop is smooth.
    assert_eq!(kinds(&complex).1, 0);
    assert!(complex.edges().iter().any(|edge| !edge.sharp));
    for edge in complex.edges().iter().filter(|edge| edge.sharp) {
        for k in 0..=8 {
            let t = edge.range.lo() + (edge.range.hi() - edge.range.lo()) * (k as f64 / 8.0);
            let p = edge.curve.eval(t);
            let on_boundary = [p.x, p.y]
                .iter()
                .any(|&c| c.abs() < EDGE_TOLERANCE || (c - 6.0).abs() < EDGE_TOLERANCE);
            assert!(on_boundary, "a sharp edge leaves the boundary of the grid at {p:?}");
        }
    }
}

#[test]
fn per_cage_face_gives_every_face_of_the_cage_a_face_of_the_surface() {
    let cage = grid(3, 3, |i, j| 0.1 * ((i * j) % 2) as f64);
    let complex = checked("grid per cage face", &cage, SubdFaces::PerCageFace);
    assert_eq!(complex.faces().len(), cage.face_count());
    assert_eq!(kinds(&complex), (9, 0, 0));
}

#[test]
fn rectangles_beside_a_smooth_edge_are_c2_across_it() {
    // With every face of the cage its own rectangle, the edges between them are smooth edges between rectangles.
    for (name, cage) in [
        (
            "grid",
            jittered(&grid(5, 5, |i, j| 0.2 * ((i * j) % 3) as f64), 0.05, 3),
        ),
        ("torus", jittered(&torus(6, 5, 3.0, 1.0), 0.05, 4)),
        ("tube", jittered(&tube(6, 4, 1.0, 2.0), 0.05, 5)),
    ] {
        let complex = checked(name, &cage, SubdFaces::PerCageFace);
        let jump = worst_curvature_jump(&complex, 9);
        assert!(
            jump < 1e-8,
            "{name}: the normal curvature jumps by {jump:e} across a smooth edge"
        );
    }
}
