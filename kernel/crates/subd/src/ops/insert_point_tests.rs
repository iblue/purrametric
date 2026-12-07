//! Tests of the tool Insert Point.

use pm_arena::Id;
use pm_numerics::{Vec3, cos, sin};

use crate::test_support::{box_parameters, grid};
use crate::topology_test_support::{
    apply, assert_untouched_kept, corners, counts, edge_between, euler, fingerprint, position, tag_between, vertex,
};
use crate::{
    Cage, CageBuilder, CageEdgeId, CageError, CageOp, CagePoint, CageVertexId, Element, InsertPointParameters,
    Parameter, Sharpness,
};

fn insert_points(points: Vec<CagePoint>) -> CageOp {
    CageOp::InsertPoint(InsertPointParameters { points })
}

fn on_edge(cage: &Cage, a: u32, b: u32, ratio: f64) -> CagePoint {
    CagePoint::OnEdge {
        edge: edge_between(cage, a, b).expect("an edge"),
        ratio,
    }
}

fn at(cage: &Cage, number: u32) -> CagePoint {
    CagePoint::Vertex(vertex(cage, number))
}

fn near(a: Vec3, b: Vec3) -> bool {
    (a - b).length() < 1e-12
}

#[test]
fn two_corners_of_a_quad_are_joined_by_a_diagonal() {
    let sheet = grid(1, 1, |_, _| 0.0);
    let out = apply(&sheet, &insert_points(vec![at(&sheet, 1), at(&sheet, 4)])).expect("a diagonal");
    assert_eq!(counts(&out.cage), (4, 5, 2));
    assert_eq!(euler(&out.cage), 1);
    assert_eq!(
        (
            out.created.vertices.len(),
            out.created.edges.len(),
            out.created.faces.len()
        ),
        (0, 1, 1)
    );
    assert_eq!(out.selection.edges.len(), 1);
    let diagonal = out.selection.edges[0];
    let ends = out.cage.edge(diagonal).vertices().map(|v| out.cage.vertex(v).number());
    assert!(ends == [1, 4] || ends == [4, 1]);
    assert_eq!(out.cage.edge(diagonal).sharpness(), Sharpness::Smooth);
    // The face keeps its number for the part with its first corner.
    assert_eq!(corners(&out.cage, 1).len(), 3);
    assert_eq!(corners(&out.cage, 2).len(), 3);
    assert_untouched_kept(&sheet, &out.cage, &[]);
    // Both parts face up.
    for (id, _) in out.cage.faces() {
        let normal = out
            .cage
            .face_normal(out.cage.topology().face_index(id).expect("a face"))
            .expect("a normal");
        assert!(near(normal, Vec3::Z));
    }
}

#[test]
fn points_on_two_edges_become_vertices_and_the_faces_beside_get_them_as_corners() {
    let sheet = grid(2, 1, |_, _| 0.0);
    // The corner (0, 0) and the middle of the side the two faces share.
    let out = apply(&sheet, &insert_points(vec![at(&sheet, 1), on_edge(&sheet, 2, 5, 0.5)])).expect("a cut");
    let cage = &out.cage;
    assert_eq!(counts(cage), (7, 9, 3));
    assert_eq!(euler(cage), 1);
    assert_eq!(out.created.vertices.len(), 1);
    assert!(near(position(cage, 7), Vec3::new(1.0, 0.5, 0.0)));
    // The cut leaves a triangle and a quad of the first face, and the second face is a pentagon.
    let sizes: Vec<usize> = (1..=3).map(|n| corners(cage, n).len()).collect();
    assert!(sizes == vec![4, 5, 3] || sizes == vec![3, 5, 4], "{sizes:?}");
    assert_eq!(corners(cage, 2).len(), 5);

    // Both on edges: the segment across a quad.
    // The edge 5 – 4 runs from 5, so its ratio counts from the right.
    let across = apply(
        &sheet,
        &insert_points(vec![on_edge(&sheet, 1, 2, 0.25), on_edge(&sheet, 4, 5, 0.75)]),
    )
    .expect("a cut");
    assert_eq!(counts(&across.cage), (8, 10, 3));
    assert!(near(position(&across.cage, 7), Vec3::new(0.25, 0.0, 0.0)));
    assert!(near(position(&across.cage, 8), Vec3::new(0.25, 1.0, 0.0)));
    assert_eq!(euler(&across.cage), 1);
}

#[test]
fn the_ratio_is_counted_from_the_first_vertex_of_the_edge() {
    let sheet = grid(1, 1, |_, _| 0.0);
    // The edge between the vertices 3 and 1 was made from 3 to 1: its first vertex is 3, at the top.
    let edge = edge_between(&sheet, 3, 1).expect("an edge");
    assert_eq!(sheet.vertex(sheet.edge(edge).vertices()[0]).number(), 3);
    let out = apply(
        &sheet,
        &insert_points(vec![CagePoint::OnEdge { edge, ratio: 0.25 }, at(&sheet, 2)]),
    )
    .expect("a cut");
    assert!(near(position(&out.cage, 5), Vec3::new(0.0, 0.75, 0.0)));
}

#[test]
fn a_polyline_of_points_cuts_a_face_more_than_once() {
    let sheet = grid(1, 1, |_, _| 0.0);
    let points = vec![on_edge(&sheet, 1, 2, 0.5), on_edge(&sheet, 2, 4, 0.5), at(&sheet, 3)];
    let out = apply(&sheet, &insert_points(points)).expect("two cuts");
    // Two vertices, two splits and two cuts: the corner at (1, 0) is cut off, and the rest is cut again.
    assert_eq!(counts(&out.cage), (6, 8, 3));
    assert_eq!(out.selection.edges.len(), 2);
    assert_eq!(euler(&out.cage), 1);
    let mut sizes: Vec<usize> = (1..=3).map(|n| corners(&out.cage, n).len()).collect();
    sizes.sort_unstable();
    assert_eq!(sizes, vec![3, 3, 4]);
    // The area is what it was.
    let area: f64 = out
        .cage
        .topology()
        .face_ids()
        .iter()
        .enumerate()
        .map(|(rank, _)| out.cage.face_area_vector(crate::FaceIndex::from_at(rank)).z)
        .sum();
    assert!((area - 1.0).abs() < 1e-12);
}

#[test]
fn a_closed_cage_stays_closed_and_the_halves_of_a_split_edge_keep_the_tag() {
    let cube = Cage::new()
        .apply(
            &CageOp::Box(box_parameters([1.0, 1.0, 1.0], [1, 1, 1])),
            &crate::NoGeometry,
        )
        .expect("a box")
        .cage;
    let top = cube
        .faces()
        .find(|(_, f)| f.corners().iter().all(|&v| cube.vertex(v).position().z == 1.0))
        .expect("a face")
        .0;
    let corners: Vec<_> = cube.face(top).corners().to_vec();
    let mut builder = CageBuilder::new(&cube);
    let tagged_edge = builder.edge_between(corners[0], corners[1]).expect("an edge");
    builder.set_sharpness(tagged_edge, Sharpness::Crease);
    let cube = builder.finish().cage;
    let out = apply(
        &cube,
        &insert_points(vec![
            CagePoint::OnEdge {
                edge: tagged_edge,
                ratio: 0.5,
            },
            CagePoint::Vertex(corners[2]),
        ]),
    )
    .expect("a cut across the top");
    assert!(out.cage.topology().is_component_closed(0));
    assert_eq!(euler(&out.cage), 2);
    assert!((out.cage.signed_volume() - cube.signed_volume()).abs() < 1e-12);
    let middle = out.created.vertices[0];
    let number = out.cage.vertex(middle).number();
    let (a, b) = (
        out.cage.vertex(corners[0]).number(),
        out.cage.vertex(corners[1]).number(),
    );
    assert_eq!(tag_between(&out.cage, a, number), Sharpness::Crease);
    assert_eq!(tag_between(&out.cage, number, b), Sharpness::Crease);
    assert_eq!(out.cage.edge(out.selection.edges[0]).sharpness(), Sharpness::Smooth);
}

#[test]
fn points_that_share_no_face_or_lie_on_one_edge_are_refused() {
    let sheet = grid(3, 1, |_, _| 0.0);
    let (first, last) = (at(&sheet, 1), at(&sheet, 8));
    assert_eq!(
        apply(&sheet, &insert_points(vec![first, last])).err(),
        Some(CageError::NoCommonFace([
            Element::Vertex(vertex(&sheet, 1)),
            Element::Vertex(vertex(&sheet, 8))
        ]))
    );
    // Two vertices an edge joins, two points on one edge, a vertex and the edge it ends.
    let side = edge_between(&sheet, 1, 2).expect("an edge");
    assert_eq!(
        apply(&sheet, &insert_points(vec![at(&sheet, 1), at(&sheet, 2)])).err(),
        Some(CageError::SameEdge(side))
    );
    assert_eq!(
        apply(
            &sheet,
            &insert_points(vec![
                CagePoint::OnEdge {
                    edge: side,
                    ratio: 0.25
                },
                CagePoint::OnEdge {
                    edge: side,
                    ratio: 0.75
                }
            ])
        )
        .err(),
        Some(CageError::SameEdge(side))
    );
    assert_eq!(
        apply(
            &sheet,
            &insert_points(vec![at(&sheet, 2), CagePoint::OnEdge { edge: side, ratio: 0.5 }])
        )
        .err(),
        Some(CageError::SameEdge(side))
    );
    assert_eq!(
        apply(
            &sheet,
            &insert_points(vec![CagePoint::OnEdge { edge: side, ratio: 0.5 }, at(&sheet, 1)])
        )
        .err(),
        Some(CageError::SameEdge(side))
    );
    // The same vertex twice.
    assert_eq!(
        apply(&sheet, &insert_points(vec![at(&sheet, 1), at(&sheet, 1)])).err(),
        Some(CageError::RepeatedPoint(Element::Vertex(vertex(&sheet, 1))))
    );
    // A cut that was made cannot be made again: the corners are neighbours now.
    let quad = grid(1, 1, |_, _| 0.0);
    let again = apply(&quad, &insert_points(vec![at(&quad, 1), at(&quad, 4), at(&quad, 1)])).err();
    assert!(matches!(again, Some(CageError::NoCommonFace(_))), "{again:?}");
}

#[test]
fn the_points_are_checked() {
    let sheet = grid(2, 1, |_, _| 0.0);
    assert_eq!(
        apply(&sheet, &insert_points(vec![at(&sheet, 1)])).err(),
        Some(CageError::CountOutOfRange(Parameter::Points))
    );
    assert_eq!(
        apply(&sheet, &insert_points(vec![])).err(),
        Some(CageError::CountOutOfRange(Parameter::Points))
    );
    let many = vec![at(&sheet, 1); crate::FACES_PER_DIRECTION_MAX as usize + 1];
    assert_eq!(
        apply(&sheet, &insert_points(many)).err(),
        Some(CageError::CountOutOfRange(Parameter::Points))
    );
    for ratio in [0.0, 1.0, -1.0, 2.0] {
        assert_eq!(
            apply(
                &sheet,
                &insert_points(vec![on_edge(&sheet, 1, 2, ratio), at(&sheet, 4)])
            )
            .err(),
            Some(CageError::RatioOutOfRange(Parameter::Ratio)),
            "{ratio}"
        );
    }
    assert_eq!(
        apply(
            &sheet,
            &insert_points(vec![on_edge(&sheet, 1, 2, f64::NAN), at(&sheet, 4)])
        )
        .err(),
        Some(CageError::NotFinite(Parameter::Ratio))
    );
    let (stranger_vertex, stranger_edge) = (CageVertexId::from_index(900), CageEdgeId::from_index(900));
    assert_eq!(
        apply(
            &sheet,
            &insert_points(vec![CagePoint::Vertex(stranger_vertex), at(&sheet, 4)])
        )
        .err(),
        Some(CageError::UnknownElement(Element::Vertex(stranger_vertex)))
    );
    assert_eq!(
        apply(
            &sheet,
            &insert_points(vec![
                CagePoint::OnEdge {
                    edge: stranger_edge,
                    ratio: 0.5
                },
                at(&sheet, 4)
            ])
        )
        .err(),
        Some(CageError::UnknownElement(Element::Edge(stranger_edge)))
    );
}

#[test]
fn a_face_that_would_get_too_many_corners_is_refused() {
    let mut builder = CageBuilder::new(&Cage::new());
    let ring: Vec<_> = (0..32)
        .map(|k| {
            let angle = f64::from(k) * std::f64::consts::TAU / 32.0;
            builder.add_vertex(Vec3::new(10.0 * cos(angle), 10.0 * sin(angle), 0.0))
        })
        .collect();
    let polygon = builder.add_face(&ring);
    let outer = [ring[1], ring[0]].map(|v| {
        let p = builder.cage().vertex(v).position();
        builder.add_vertex(p * 1.5)
    });
    builder.add_face(&[ring[1], ring[0], outer[1], outer[0]]);
    let shared = builder.edge_between(ring[0], ring[1]).expect("an edge");
    let cage = builder.finish().cage;
    let error = apply(
        &cage,
        &insert_points(vec![
            CagePoint::OnEdge {
                edge: shared,
                ratio: 0.5,
            },
            CagePoint::Vertex(outer[0]),
        ]),
    )
    .err();
    assert_eq!(error, Some(CageError::FaceTooManyCorners(polygon)));
}

#[test]
fn the_same_points_give_the_same_cage_and_the_input_stays() {
    let sheet = grid(2, 2, |i, j| (i + j) as f64 * 0.1);
    let before = fingerprint(&sheet);
    let op = insert_points(vec![
        on_edge(&sheet, 1, 2, 0.4),
        at(&sheet, 5),
        on_edge(&sheet, 6, 9, 0.5),
    ]);
    let (a, b) = (apply(&sheet, &op).expect("cuts"), apply(&sheet, &op).expect("cuts"));
    assert_eq!(fingerprint(&a.cage), fingerprint(&b.cage));
    assert_eq!(fingerprint(&sheet), before);
}
