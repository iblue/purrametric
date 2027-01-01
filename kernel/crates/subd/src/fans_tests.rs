//! The cells and their levels: the rows of the tables of the cases.

use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::complex::{CapVertex, Complex, FaceKind, SubdFaces};
use crate::fan::FanShape;
use crate::fans::Fans;
use crate::ids::{EdgeIndex, HalfEdgeIndex, VertexIndex};
use crate::kinds::VertexKind;
use crate::layout::Layout;
use crate::refine::Mesh;
use crate::sharpness::{SHARPNESS_MAX, Sharpness};
use crate::surface_support::{cage_of, kinds, planar_fan, polygon, prism, sphere};
use crate::test_support::{cube, grid, tagged};

/// The layout and the complex of a cage with the faces merged.
fn converted(cage: &Cage) -> (std::sync::Arc<Layout>, Complex) {
    let layout = cage.layout(SubdFaces::Merged).expect("the cage has a layout");
    let complex = layout.surface(&cage.positions()).expect("the cage has a surface");
    (layout, complex)
}

/// How many cells of level 1 of the cage have each level, as (level, count) pairs ascending.
fn level_counts(layout: &Layout) -> Vec<(usize, usize)> {
    let mut counts: Vec<(usize, usize)> = Vec::new();
    for cell in 0..layout.levels.len() {
        let level = layout.cell_level(cell);
        match counts.iter_mut().find(|(l, _)| *l == level) {
            Some((_, count)) => *count += 1,
            None => counts.push((level, 1)),
        }
    }
    counts.sort_unstable();
    counts
}

#[test]
fn a_quad_whose_four_vertices_are_regular_is_four_regular_cells_of_level_one() {
    let cage = grid(4, 4, |i, j| 0.1 * ((i + j) % 3) as f64);
    let (layout, complex) = converted(&cage);
    assert_eq!(level_counts(&layout), vec![(1, 4 * 16)]);
    assert_eq!(kinds(&complex), (1, 0, 0));
}

#[test]
fn a_quad_at_a_smooth_vertex_of_valence_five_is_one_cap_cell_and_three_regular_cells() {
    // The pole of a sphere with five triangles around it has valence five after one refinement, and then every face is
    // a quad.
    let source = sphere(5, 4, 1.0);
    let refined = Mesh::from_cage(&source, |id, _| source.vertex(id).position())
        .refine()
        .mesh;
    let cage = cage_of(&refined);
    let (layout, complex) = converted(&cage);
    let (_, caps, frames) = kinds(&complex);
    // Five cells at each of the two poles, and the three cells at each of the ten face points of the triangles.
    assert_eq!(caps, 2 * 5 + 10 * 3);
    assert_eq!(frames, 0);
    assert!(complex.faces().iter().all(|face| matches!(
        face.kind,
        FaceKind::Rectangle
            | FaceKind::Cap {
                vertex: CapVertex::Vertex(_)
            }
    )));
    assert_eq!(layout.cell_level(0), 1);
}

#[test]
fn a_triangle_is_three_cap_cells_of_its_face_point() {
    let cage = polygon(3);
    let (layout, complex) = converted(&cage);
    assert_eq!(level_counts(&layout), vec![(1, 3)]);
    assert_eq!(kinds(&complex), (0, 3, 0));
    assert!(complex.faces().iter().all(|face| matches!(
        face.kind,
        FaceKind::Cap {
            vertex: CapVertex::FacePoint(_)
        }
    )));
}

#[test]
fn a_triangle_of_the_fan_at_the_pole_of_a_sphere_is_refined_to_level_two_with_its_pole_and_its_face_point() {
    let cage = sphere(12, 6, 1.0);
    let (layout, complex) = converted(&cage);
    // The 12 triangles of each pole have 3 cells each, all of level 2, and every other cell is of level 1.
    let counts = level_counts(&layout);
    assert_eq!(counts[0].0, 1);
    assert_eq!(counts[1], (2, 2 * 12 * 3));
    // Per pole one cap of 12 cells and 12 caps of 3 cells: the cells of level 2 are caps at their corners with the pole
    // and the face point, and regular cells elsewhere.
    let caps = complex
        .faces()
        .iter()
        .filter(|face| matches!(face.kind, FaceKind::Cap { .. }))
        .count();
    assert_eq!(caps, 2 * (12 + 12 * 3));
}

#[test]
fn a_quad_at_a_dart_is_a_cap_cell_of_level_one() {
    let cage = grid(4, 4, |i, j| 0.1 * ((i * j) % 3) as f64);
    let cage = tagged(&cage, 4, &[((0, 2), (1, 2)), ((1, 2), (2, 2))], Sharpness::Crease);
    let (layout, complex) = converted(&cage);
    assert_eq!(level_counts(&layout), vec![(1, 4 * 16)]);
    assert_eq!(kinds(&complex).1, 4, "a cap of four cells at the dart");
}

#[test]
fn a_cell_at_a_semi_sharp_edge_is_refined_until_its_sharpness_is_gone() {
    // The edge of the sharpness 2.5 has the sharpness 1.5 after the first step, 0.5 after the second and none after the
    // third: the two cells of every face at the two ends of the edge are cut to the level 3.
    let cage = grid(4, 4, |_, _| 0.0);
    let cage = tagged(&cage, 4, &[((1, 2), (2, 2))], Sharpness::Semi(2.5));
    let (layout, complex) = converted(&cage);
    let counts = level_counts(&layout);
    // The cells at the two end vertices of the edge, one per face of the vertex: 4 faces at each end.
    assert_eq!(counts, vec![(1, 4 * 16 - 8), (3, 8)]);
    assert_eq!(kinds(&complex).1, 0);
}

#[test]
fn a_semi_sharp_tag_on_a_boundary_edge_refines_no_cell_and_leaves_the_surface_as_it_is_without_the_tag() {
    // A boundary edge is sharp whatever its tag: the surface ends there. The general case is the cage without the tags,
    // a curved grid and the fan of three faces at a boundary vertex, whose cells are a cap.
    for cage in [
        grid(4, 4, |i, j| 0.1 * ((i * j) % 3) as f64),
        planar_fan(FanShape::new(VertexKind::Crease, 3)),
    ] {
        let mut builder = CageBuilder::new(&cage);
        let topology = cage.topology();
        for edge in (0..topology.edge_count()).map(EdgeIndex::from_at) {
            if topology.is_boundary_edge(edge) {
                builder.set_sharpness(topology.edge_id(edge), Sharpness::Semi(SHARPNESS_MAX));
            }
        }
        let tagged = builder.finish().cage;
        let ((layout, complex), (bare_layout, bare)) = (converted(&tagged), converted(&cage));
        assert_eq!(level_counts(&layout), level_counts(&bare_layout));
        assert_eq!(level_counts(&layout), vec![(1, layout.levels.len())]);
        assert_eq!(complex.faces().len(), bare.faces().len());
        for (face, bare) in complex.faces().iter().zip(bare.faces()) {
            assert_eq!(face.surface.points(), bare.surface.points());
        }
    }
}

#[test]
fn an_edge_loop_of_sharpness_two_is_cut_to_level_two_beside_the_loop() {
    let cage = grid(6, 6, |i, j| 0.1 * ((i + 2 * j) % 3) as f64);
    let edges: Vec<((usize, usize), (usize, usize))> = (0..6).map(|i| ((i, 3), (i + 1, 3))).collect();
    let cage = tagged(&cage, 6, &edges, Sharpness::Semi(2.0));
    let (layout, complex) = converted(&cage);
    let counts = level_counts(&layout);
    // The cells at the 5 inner vertices of the loop (4 faces each) and at its two ends (2 faces each).
    assert_eq!(counts, vec![(1, 4 * 36 - 24), (2, 24)]);
    assert!(complex.edges().iter().all(|edge| !edge.sharp || edge.ends.is_some()));
}

#[test]
fn a_creased_rectangle_of_edges_has_automatic_corners_with_a_cap_of_three_cells_outside() {
    let cage = grid(6, 6, |_, _| 0.0);
    let mut edges: Vec<((usize, usize), (usize, usize))> = Vec::new();
    for i in 2..4 {
        edges.push(((i, 2), (i + 1, 2)));
        edges.push(((i, 4), (i + 1, 4)));
        edges.push(((2, i), (2, i + 1)));
        edges.push(((4, i), (4, i + 1)));
    }
    let cage = tagged(&cage, 6, &edges, Sharpness::Crease);
    let (_, complex) = converted(&cage);
    let (_, caps, frames) = kinds(&complex);
    assert_eq!(
        (caps, frames),
        (4 * 3, 0),
        "a cap of three cells at each turn, none inside"
    );
}

#[test]
fn a_boundary_vertex_with_three_faces_is_a_cap_of_three_cells() {
    let cage = planar_fan(FanShape::new(VertexKind::Crease, 3));
    let (_, complex) = converted(&cage);
    assert_eq!(kinds(&complex).1, 3);
}

#[test]
fn a_corner_tag_on_a_boundary_vertex_with_two_faces_is_two_corner_frames_with_a_sharp_spoke_between_them() {
    let cage = planar_fan(FanShape::new(VertexKind::Corner, 2));
    let (_, complex) = converted(&cage);
    let (_, caps, frames) = kinds(&complex);
    assert_eq!((caps, frames), (0, 2));
    // The edge between the two frames is a spoke of the corner: it is sharp.
    let frames: Vec<_> = complex
        .faces()
        .iter()
        .filter(|face| matches!(face.kind, FaceKind::CornerFrame { .. }))
        .collect();
    let shared = frames[0]
        .sides
        .iter()
        .flatten()
        .find(|use_of| frames[1].sides.iter().flatten().any(|other| other.edge == use_of.edge))
        .expect("the two frames share an edge");
    assert!(complex.edges()[shared.edge].sharp);
}

#[test]
fn a_corner_tag_on_a_vertex_without_a_sharp_edge_is_one_closed_fan_of_frames_whatever_the_valence() {
    // The faces of the vertex run all the way around it: a ring of k frames with k spokes, and no cap even for k = 3,
    // where a sector between two sharp edges has one.
    for k in [3, 4, 5, 6] {
        let ring = FanShape::corner_ring(k).expect("a corner ring");
        let (layout, complex) = converted(&planar_fan(ring));
        assert_eq!(layout.fans.iter().map(|fan| fan.shape).collect::<Vec<_>>(), vec![ring]);
        let (_, caps, frames) = kinds(&complex);
        assert_eq!((caps, frames), (0, k), "valence {k}");
    }
    // The same faces with the edge to the first neighbour sharp are a sector that starts and ends at that edge.
    let ring = FanShape::corner_ring(4).expect("a corner ring");
    let cage = planar_fan(ring);
    let mut builder = CageBuilder::new(&cage);
    let (centre, end) = (cage.vertex_by_number(1), cage.vertex_by_number(2));
    let edge = builder
        .edge_between(centre.expect("the centre"), end.expect("the first end"))
        .expect("a spoke is an edge");
    builder.set_sharpness(edge, Sharpness::Crease);
    let (layout, complex) = converted(&builder.finish().cage);
    assert_eq!(layout.fans[0].shape, FanShape::new(VertexKind::Corner, 4));
    let (_, caps, frames) = kinds(&complex);
    assert_eq!((caps, frames), (0, 4));
}

#[test]
fn a_face_of_five_sides_has_a_cap_of_five_cells_at_its_face_point() {
    let cage = polygon(5);
    let (layout, complex) = converted(&cage);
    assert_eq!(level_counts(&layout), vec![(1, 5)]);
    assert_eq!(kinds(&complex), (0, 5, 0));
    assert!(complex.faces().iter().all(|face| matches!(
        face.kind,
        FaceKind::Cap {
            vertex: CapVertex::FacePoint(_)
        }
    )));
}

#[test]
fn a_cell_with_two_irregular_corners_is_refined_once_more() {
    // The vertices of a prism have valence three and its end faces five sides: the cells there have two irregular
    // corners.
    let (layout, _) = converted(&prism(5, 1.0, 1.0));
    let counts = level_counts(&layout);
    assert!(counts.iter().any(|&(level, _)| level == 2), "{counts:?}");
}

#[test]
fn the_six_quads_of_a_cube_are_cap_cells_only() {
    let (layout, complex) = converted(&cube());
    assert_eq!(level_counts(&layout), vec![(1, 24)]);
    assert_eq!(kinds(&complex), (0, 24, 0));
}

#[test]
fn a_smooth_vertex_of_valence_two_cannot_be_converted() {
    // Two quads on the same four vertices, one on each side: every vertex has valence 2.
    let mut builder = CageBuilder::new(&Cage::new());
    let v = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y].map(|p| builder.add_vertex(p));
    builder.add_face(&[v[0], v[1], v[2], v[3]]);
    builder.add_face(&[v[3], v[2], v[1], v[0]]);
    let cage = builder.finish().cage;
    assert!(cage.check().is_ok());
    for layout in [cage.layout(SubdFaces::Merged), cage.compact_layout()] {
        assert!(matches!(
            layout,
            Err(crate::subd_error::SubdError::FanUnsupported { .. })
        ));
    }
}

#[test]
fn the_summary_of_the_sectors_of_a_vertex_is_what_the_cage_says_of_them() {
    let creased = tagged(
        &grid(4, 4, |i, j| 0.1 * ((i * j) % 3) as f64),
        4,
        &[((0, 2), (1, 2)), ((1, 2), (2, 2)), ((2, 2), (2, 3)), ((2, 3), (2, 4))],
        Sharpness::Crease,
    );
    for (name, cage) in [
        ("cube", cube()),
        ("prism", prism(5, 1.0, 1.0)),
        ("sphere", sphere(8, 6, 1.0)),
        ("open grid", grid(3, 3, |_, _| 0.0)),
        ("creased grid", creased),
    ] {
        let fans = Fans::new(&cage).expect("fans");
        let topology = cage.topology();
        assert_eq!(fans.vertices.len(), topology.vertex_count(), "{name}");
        for v in 0..topology.vertex_count() {
            let vertex = VertexIndex::from_at(v);
            let sectors = cage.sectors(vertex);
            let summary = fans.vertices[v];
            assert_eq!(summary.kind, cage.vertex_kind(vertex), "{name}: the kind of vertex {v}");
            assert_eq!(
                summary.count as usize,
                sectors.len(),
                "{name}: the sectors of vertex {v}"
            );
            assert_eq!(
                summary.first_faces as usize,
                sectors[0].faces.len(),
                "{name}: vertex {v}"
            );
            // The cell of the first face of the first sector is the half-edge that leaves the vertex in that face.
            let cell = HalfEdgeIndex::from_at(summary.first_cell as usize);
            assert_eq!(topology.origin(cell), vertex, "{name}: vertex {v}");
            assert_eq!(topology.face(cell), sectors[0].faces[0], "{name}: vertex {v}");
        }
    }
}
