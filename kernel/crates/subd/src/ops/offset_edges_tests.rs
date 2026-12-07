//! Tests of the tool Offset Edges.

use pm_arena::Id;
use pm_numerics::Vec3;

use crate::test_support::{box_parameters, grid, grid_with};
use crate::topology_test_support::{
    apply, assert_untouched_kept, corners, counts, edge_between, euler, face, fingerprint, tag_between,
};
use crate::{
    Cage, CageBuilder, CageEdgeId, CageError, CageFaceId, CageOp, Element, NoGeometry, OffsetEdgesParameters,
    OffsetSide, Parameter, Sharpness,
};

fn offset(edges: &[CageEdgeId], ratio: f64, side: OffsetSide) -> CageOp {
    CageOp::OffsetEdges(OffsetEdgesParameters {
        edges: edges.to_vec(),
        ratio,
        side,
    })
}

fn near(a: Vec3, b: Vec3) -> bool {
    (a - b).length() < 1e-12
}

fn created_positions(applied: &crate::Applied) -> Vec<Vec3> {
    let mut positions: Vec<Vec3> = applied
        .created
        .vertices
        .iter()
        .map(|&v| applied.cage.vertex(v).position())
        .collect();
    positions.sort_by(|a, b| a.total_cmp(b));
    positions
}

/// The numbers of the faces that have this many corners.
fn faces_with(cage: &Cage, count: usize) -> Vec<u32> {
    let mut numbers: Vec<u32> = cage
        .faces()
        .filter(|(_, f)| f.corners().len() == count)
        .map(|(_, f)| f.number())
        .collect();
    numbers.sort_unstable();
    numbers
}

#[test]
fn one_side_of_one_edge_gets_a_strip_and_the_faces_beside_it_a_corner() {
    let sheet = grid(3, 3, |_, _| 0.0);
    // The edge between (1, 1) and (2, 1), and the face below it.
    let edge = edge_between(&sheet, 6, 7).expect("an edge");
    let below = face(&sheet, 2);
    let out = apply(&sheet, &offset(&[edge], 0.5, OffsetSide::Faces(vec![below]))).expect("offset");
    let cage = &out.cage;
    assert_eq!(counts(cage), (18, 27, 10));
    assert_eq!(euler(cage), 1);
    assert_eq!(
        created_positions(&out),
        vec![Vec3::new(1.0, 0.5, 0.0), Vec3::new(2.0, 0.5, 0.0)]
    );
    assert_eq!(out.created.faces.len(), 1);
    assert_eq!(out.selection.edges.len(), 1);
    let new = out.selection.edges[0];
    assert!(cage.edge(new).vertices().iter().all(|&v| cage.vertex(v).number() > 16));
    assert_eq!(cage.edge(new).sharpness(), Sharpness::Smooth);
    // The face keeps what is left of it, the strip is new; the faces to its left and right have five corners; the face
    // above is as it was.
    assert_eq!(corners(cage, 2).len(), 4);
    assert_eq!(faces_with(cage, 5), vec![1, 3]);
    assert_eq!(faces_with(cage, 4).len(), 8);
    assert_untouched_kept(&sheet, cage, &[]);
    // The strip is next to the edge: its area is half the face.
    let strip = out.created.faces[0];
    let area = cage
        .face_area_vector(cage.topology().face_index(strip).expect("a face"))
        .z;
    assert!((area - 0.5).abs() < 1e-12);
}

#[test]
fn both_sides_of_an_edge_are_offset_and_a_boundary_edge_has_one() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let edge = edge_between(&sheet, 6, 7).expect("an edge");
    let out = apply(&sheet, &offset(&[edge], 0.25, OffsetSide::Both)).expect("offset");
    assert_eq!(counts(&out.cage), (20, 30, 11));
    assert_eq!(euler(&out.cage), 1);
    let want = [(1.0, 0.75), (2.0, 0.75), (1.0, 1.25), (2.0, 1.25)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let positions = created_positions(&out);
    for point in want {
        assert!(positions.iter().any(|&p| near(p, point)), "{point:?}");
    }
    assert_eq!(faces_with(&out.cage, 5), vec![1, 3, 4, 6]);
    // A boundary edge has one side only.
    let boundary = edge_between(&sheet, 1, 2).expect("an edge");
    let out = apply(&sheet, &offset(&[boundary], 0.5, OffsetSide::Both)).expect("offset");
    assert_eq!(counts(&out.cage), (18, 27, 10));
}

#[test]
fn a_chain_of_edges_has_one_new_vertex_on_the_side_two_faces_share_and_ends_with_a_face_of_five_sides() {
    let sheet = grid(3, 3, |_, _| 0.0);
    // The two edges along y = 1 on the left, offset into the two faces below them.
    let edges = [
        edge_between(&sheet, 5, 6).expect("an edge"),
        edge_between(&sheet, 6, 7).expect("an edge"),
    ];
    let below = [face(&sheet, 1), face(&sheet, 2)];
    let out = apply(&sheet, &offset(&edges, 0.25, OffsetSide::Faces(below.to_vec()))).expect("offset");
    let cage = &out.cage;
    // Three new vertices: one on the side the two faces share, one on the boundary at the left end, one at the right end.
    assert_eq!(
        created_positions(&out),
        vec![
            Vec3::new(0.0, 0.75, 0.0),
            Vec3::new(1.0, 0.75, 0.0),
            Vec3::new(2.0, 0.75, 0.0)
        ]
    );
    assert_eq!(counts(cage), (19, 29, 11));
    assert_eq!(euler(cage), 1);
    assert_eq!(out.selection.edges.len(), 2, "the new edges join");
    // The face beyond the end of the chain has five corners; the faces of the chain are split.
    assert_eq!(faces_with(cage, 5), vec![3]);
    assert!(out.cage.topology().boundary_chains()[0].edges.len() == 13);
}

#[test]
fn a_chain_that_turns_a_corner_of_a_face_meets_at_the_crossing_of_its_new_edges() {
    let sheet = grid(3, 3, |_, _| 0.0);
    // The bottom and the right side of the middle face, offset into it.
    let edges = [
        edge_between(&sheet, 6, 7).expect("an edge"),
        edge_between(&sheet, 7, 11).expect("an edge"),
    ];
    let middle = face(&sheet, 5);
    let out = apply(&sheet, &offset(&edges, 0.25, OffsetSide::Faces(vec![middle]))).expect("offset");
    let cage = &out.cage;
    assert_eq!(counts(cage), (19, 28, 10));
    assert_eq!(euler(cage), 1);
    let positions = created_positions(&out);
    for point in [(1.0, 1.25), (1.75, 1.25), (1.75, 2.0)].map(|(x, y)| Vec3::new(x, y, 0.0)) {
        assert!(positions.iter().any(|&p| near(p, point)), "{point:?}");
    }
    // The strip is an L of six corners, what is left of the face is a quad, and the faces beside the ends have five.
    assert_eq!(corners(cage, 5).len(), 4);
    assert_eq!(faces_with(cage, 6).len(), 1);
    assert_eq!(faces_with(cage, 5), vec![4, 8]);
    assert_eq!(out.selection.edges.len(), 2);
    // The areas add up to the face: the remainder is 0.75 × 0.75.
    let remainder = cage
        .face_area_vector(cage.topology().face_index(middle).expect("a face"))
        .z;
    assert!((remainder - 0.5625).abs() < 1e-12);
}

#[test]
fn chosen_sides_that_are_not_in_a_row_are_offset_one_run_each() {
    let sheet = grid(3, 3, |_, _| 0.0);
    // The bottom and the top of the middle face.
    let edges = [
        edge_between(&sheet, 6, 7).expect("an edge"),
        edge_between(&sheet, 10, 11).expect("an edge"),
    ];
    let middle = face(&sheet, 5);
    let out = apply(&sheet, &offset(&edges, 0.25, OffsetSide::Faces(vec![middle]))).expect("offset");
    let cage = &out.cage;
    assert_eq!(counts(cage), (20, 30, 11));
    assert_eq!(euler(cage), 1);
    // The face is a strip at the bottom, a strip at the top and what lies between; the two faces beside it have six.
    assert_eq!(faces_with(cage, 6), vec![4, 6]);
    let remainder = cage
        .face_area_vector(cage.topology().face_index(middle).expect("a face"))
        .z;
    assert!((remainder - 0.5).abs() < 1e-12);
    // At a half the two new edges would be one.
    assert!(matches!(
        apply(&sheet, &offset(&edges, 0.5, OffsetSide::Faces(vec![middle]))).err(),
        Some(CageError::OffsetTooLarge(_))
    ));
    assert!(matches!(
        apply(&sheet, &offset(&edges, 0.75, OffsetSide::Faces(vec![middle]))).err(),
        Some(CageError::OffsetTooLarge(_))
    ));
    assert!(apply(&sheet, &offset(&edges, 0.49, OffsetSide::Faces(vec![middle]))).is_ok());
}

#[test]
fn the_pieces_of_a_side_keep_its_tag_and_the_chosen_edge_is_not_changed() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let mut builder = CageBuilder::new(&sheet);
    builder.set_sharpness(edge_between(&sheet, 2, 6).expect("an edge"), Sharpness::Crease);
    builder.set_sharpness(edge_between(&sheet, 6, 7).expect("an edge"), Sharpness::Semi(2.0));
    let tagged = builder.finish().cage;
    let edge = edge_between(&tagged, 6, 7).expect("an edge");
    let out = apply(
        &tagged,
        &offset(&[edge], 0.5, OffsetSide::Faces(vec![face(&tagged, 2)])),
    )
    .expect("offset");
    let cage = &out.cage;
    let number_at = |x: f64| {
        out.created
            .vertices
            .iter()
            .map(|&v| cage.vertex(v))
            .find(|v| near(v.position(), Vec3::new(x, 0.5, 0.0)))
            .expect("a new vertex")
            .number()
    };
    let at_one = number_at(1.0);
    assert_eq!(tag_between(cage, 2, at_one), Sharpness::Crease);
    assert_eq!(tag_between(cage, at_one, 6), Sharpness::Crease);
    assert_eq!(tag_between(cage, 6, 7), Sharpness::Semi(2.0));
    assert_eq!(cage.edge(out.selection.edges[0]).sharpness(), Sharpness::Smooth);
}

#[test]
fn a_closed_cage_stays_closed_with_its_volume() {
    let cube = Cage::new()
        .apply(&CageOp::Box(box_parameters([2.0, 2.0, 2.0], [1, 1, 1])), &NoGeometry)
        .expect("a box")
        .cage;
    let edge = cube.edges().next().expect("an edge").0;
    let out = apply(&cube, &offset(&[edge], 0.3, OffsetSide::Both)).expect("offset");
    assert!(out.cage.topology().is_component_closed(0));
    assert_eq!(euler(&out.cage), 2);
    assert!((out.cage.signed_volume() - cube.signed_volume()).abs() < 1e-12);
}

#[test]
fn a_face_with_every_side_chosen_or_new_edges_that_run_parallel_have_no_offset() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let middle = face(&sheet, 5);
    let all = [(6, 7), (7, 11), (11, 10), (10, 6)].map(|(a, b)| edge_between(&sheet, a, b).expect("an edge"));
    assert_eq!(
        apply(&sheet, &offset(&all, 0.25, OffsetSide::Faces(vec![middle]))).err(),
        Some(CageError::OffsetFace(middle))
    );
    // Two sides of a face in a row with three corners on a line, and a ratio so small that the new edges are one line.
    let flat = grid_with(1, 1, |i, j| match (i, j) {
        (0, 0) => Vec3::ZERO,
        (1, 0) => Vec3::new(1.0, 0.0, 0.0),
        (1, 1) => Vec3::new(2.0, 0.0, 0.0),
        _ => Vec3::new(1.0, 1.0, 0.0),
    });
    let sides = [
        edge_between(&flat, 1, 2).expect("an edge"),
        edge_between(&flat, 2, 4).expect("an edge"),
    ];
    let only = face(&flat, 1);
    assert_eq!(
        apply(&flat, &offset(&sides, 1e-7, OffsetSide::Faces(vec![only]))).err(),
        Some(CageError::OffsetFace(only))
    );
}

#[test]
fn the_parameters_are_checked() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let edge = edge_between(&sheet, 6, 7).expect("an edge");
    assert_eq!(
        apply(&sheet, &offset(&[], 0.5, OffsetSide::Both)).err(),
        Some(CageError::EmptySelection)
    );
    for ratio in [0.0, 1.0, -0.5, 1.5] {
        assert_eq!(
            apply(&sheet, &offset(&[edge], ratio, OffsetSide::Both)).err(),
            Some(CageError::RatioOutOfRange(Parameter::Ratio)),
            "{ratio}"
        );
    }
    assert_eq!(
        apply(&sheet, &offset(&[edge], f64::NAN, OffsetSide::Both)).err(),
        Some(CageError::NotFinite(Parameter::Ratio))
    );
    let (stranger_edge, stranger_face) = (CageEdgeId::from_index(900), CageFaceId::from_index(900));
    assert_eq!(
        apply(&sheet, &offset(&[stranger_edge], 0.5, OffsetSide::Both)).err(),
        Some(CageError::UnknownElement(Element::Edge(stranger_edge)))
    );
    assert_eq!(
        apply(&sheet, &offset(&[edge], 0.5, OffsetSide::Faces(vec![stranger_face]))).err(),
        Some(CageError::UnknownElement(Element::Face(stranger_face)))
    );
    // A face that is not beside the edge.
    assert_eq!(
        apply(&sheet, &offset(&[edge], 0.5, OffsetSide::Faces(vec![face(&sheet, 9)]))).err(),
        Some(CageError::NoFaceBeside(edge))
    );
    // A face with the most corners cannot take a vertex.
    let mut builder = CageBuilder::new(&Cage::new());
    let ring: Vec<_> = (0..32)
        .map(|k| {
            let angle = f64::from(k) * std::f64::consts::TAU / 32.0;
            builder.add_vertex(Vec3::new(
                10.0 * pm_numerics::cos(angle),
                10.0 * pm_numerics::sin(angle),
                0.0,
            ))
        })
        .collect();
    let polygon = builder.add_face(&ring);
    let outer = [ring[1], ring[0]].map(|v| {
        let p = builder.cage().vertex(v).position();
        builder.add_vertex(p * 1.5)
    });
    let quad = builder.add_face(&[ring[1], ring[0], outer[1], outer[0]]);
    // A side of the quad next to the face of the most corners: the new edge ends on the side they share.
    let rail = builder.edge_between(ring[0], outer[1]).expect("an edge");
    let cage = builder.finish().cage;
    assert_eq!(
        apply(&cage, &offset(&[rail], 0.5, OffsetSide::Faces(vec![quad]))).err(),
        Some(CageError::FaceTooManyCorners(polygon))
    );
}

#[test]
fn the_same_offset_gives_the_same_cage_and_the_input_stays() {
    let sheet = grid(3, 3, |i, j| (i + j) as f64 * 0.1);
    let before = fingerprint(&sheet);
    let edges = [
        edge_between(&sheet, 5, 6).expect("an edge"),
        edge_between(&sheet, 6, 7).expect("an edge"),
    ];
    let op = offset(&edges, 0.3, OffsetSide::Both);
    let (a, b) = (apply(&sheet, &op).expect("offset"), apply(&sheet, &op).expect("offset"));
    assert_eq!(fingerprint(&a.cage), fingerprint(&b.cage));
    assert_eq!(fingerprint(&sheet), before);
}
