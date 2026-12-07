//! Tests of the tool Face.

use pm_arena::Id;
use pm_numerics::Vec3;

use crate::test_support::{cube, grid};
use crate::topology_test_support::{apply, assert_untouched_kept, corners, counts, fingerprint, vertex};
use crate::{Cage, CageBuilder, CageError, CageOp, CageVertexId, Element, FaceParameters, FacePoint, Parameter};

fn face_op(points: Vec<FacePoint>) -> CageOp {
    CageOp::Face(FaceParameters { points })
}

fn positions(points: &[Vec3]) -> Vec<FacePoint> {
    points.iter().map(|&p| FacePoint::Position(p)).collect()
}

#[test]
fn a_face_through_three_points_is_a_triangle_with_new_vertices() {
    let applied = apply(&Cage::new(), &face_op(positions(&[Vec3::ZERO, Vec3::X, Vec3::Y]))).expect("a triangle");
    assert_eq!(counts(&applied.cage), (3, 3, 1));
    assert_eq!(applied.created.vertices.len(), 3);
    assert_eq!(applied.created.edges.len(), 3);
    assert_eq!(applied.created.faces.len(), 1);
    assert_eq!(applied.selection.faces, applied.created.faces);
    assert_eq!(
        corners(&applied.cage, 1),
        vec![1, 2, 3],
        "the vertices are numbered in the order of the points"
    );
}

#[test]
fn a_face_is_appended_to_the_vertices_and_edges_it_shares() {
    let sheet = grid(1, 1, |_, _| 0.0);
    // The side 2 → 3 of the square runs the other way in the new face.
    let (v2, v3) = (vertex(&sheet, 2), vertex(&sheet, 4));
    let applied = apply(
        &sheet,
        &face_op(vec![
            FacePoint::Vertex(v3),
            FacePoint::Vertex(v2),
            FacePoint::Position(Vec3::new(2.0, 0.0, 0.0)),
            FacePoint::Position(Vec3::new(2.0, 1.0, 0.0)),
        ]),
    )
    .expect("a face beside the square");
    let cage = applied.cage;
    // Two vertices, three edges and one face more: the shared side is not new.
    assert_eq!(counts(&cage), (6, 7, 2));
    assert_eq!(applied.created.edges.len(), 3);
    assert_eq!(applied.created.vertices.len(), 2);
    assert_untouched_kept(&sheet, &cage, &[]);
    assert_eq!(cage.topology().component_count(), 1);
}

#[test]
fn a_face_that_closes_a_hole_keeps_the_orientation_and_the_volume() {
    let cube = cube();
    let top = cube
        .faces()
        .find(|(_, f)| f.corners().iter().all(|&v| cube.vertex(v).position().z == 1.0))
        .expect("the top face")
        .0;
    let loop_: Vec<CageVertexId> = cube.face(top).corners().to_vec();
    let mut builder = CageBuilder::new(&cube);
    builder.remove_face(top);
    let open = builder.finish().cage;
    assert_eq!(open.vertex_count(), 8);
    // The face as it was closes the cage; a face that runs the other way runs against its neighbours.
    let applied =
        apply(&open, &face_op(loop_.iter().map(|&v| FacePoint::Vertex(v)).collect())).expect("the original face again");
    assert!(applied.cage.topology().is_component_closed(0));
    assert!((applied.cage.signed_volume() - cube.signed_volume()).abs() < 1e-12);
    let reversed: Vec<_> = loop_.iter().rev().map(|&v| FacePoint::Vertex(v)).collect();
    let error = apply(&open, &face_op(reversed)).err();
    assert!(matches!(error, Some(CageError::Orientation(_))), "{error:?}");
}

#[test]
fn a_third_face_on_an_edge_and_a_second_fan_at_a_vertex_are_not_manifold() {
    let sheet = grid(2, 2, |_, _| 0.0);
    let (a, b) = (vertex(&sheet, 5), vertex(&sheet, 6));
    let third = apply(
        &sheet,
        &face_op(vec![
            FacePoint::Vertex(a),
            FacePoint::Vertex(b),
            FacePoint::Position(Vec3::new(1.0, 1.0, 1.0)),
        ]),
    )
    .err();
    let Some(CageError::NotManifold(Element::Edge(edge))) = third else {
        panic!("{third:?}");
    };
    assert_eq!(
        sheet
            .edge(edge)
            .vertices()
            .map(|v| sheet.vertex(v).number())
            .iter()
            .copied()
            .min(),
        Some(5)
    );
    // A face that touches the middle vertex only, which is inside the surface.
    let pinch = apply(
        &sheet,
        &face_op(vec![
            FacePoint::Vertex(a),
            FacePoint::Position(Vec3::new(1.0, 1.0, 1.0)),
            FacePoint::Position(Vec3::new(2.0, 1.0, 1.0)),
        ]),
    )
    .err();
    assert_eq!(pinch, Some(CageError::NotManifold(Element::Vertex(a))));
}

#[test]
fn the_points_of_a_face_are_checked() {
    let sheet = grid(1, 1, |_, _| 0.0);
    let (a, b) = (vertex(&sheet, 1), vertex(&sheet, 2));
    let few = apply(&sheet, &face_op(positions(&[Vec3::X, Vec3::Y]))).err();
    assert_eq!(few, Some(CageError::CountOutOfRange(Parameter::Points)));
    let many: Vec<Vec3> = (0..=32).map(|k| Vec3::new(f64::from(k), 0.0, 0.0)).collect();
    assert_eq!(
        apply(&Cage::new(), &face_op(positions(&many))).err(),
        Some(CageError::CountOutOfRange(Parameter::Points))
    );
    let twice = apply(
        &sheet,
        &face_op(vec![FacePoint::Vertex(a), FacePoint::Vertex(b), FacePoint::Vertex(a)]),
    )
    .err();
    assert_eq!(twice, Some(CageError::RepeatedPoint(Element::Vertex(a))));
    let stranger = CageVertexId::from_index(5000);
    let unknown = apply(
        &sheet,
        &face_op(vec![
            FacePoint::Vertex(stranger),
            FacePoint::Vertex(a),
            FacePoint::Vertex(b),
        ]),
    )
    .err();
    assert_eq!(unknown, Some(CageError::UnknownElement(Element::Vertex(stranger))));
    let nan = apply(
        &Cage::new(),
        &face_op(positions(&[Vec3::X, Vec3::Y, Vec3::new(f64::NAN, 0.0, 0.0)])),
    )
    .err();
    assert_eq!(nan, Some(CageError::NotFinite(Parameter::Points)));
    let far = apply(
        &Cage::new(),
        &face_op(positions(&[Vec3::X, Vec3::Y, Vec3::new(1e9, 0.0, 0.0)])),
    )
    .err();
    assert!(matches!(far, Some(CageError::PositionOutsideModel(_))), "{far:?}");
    // The largest face is accepted.
    let ring: Vec<Vec3> = (0..32)
        .map(|k| Vec3::new(pm_numerics::cos(f64::from(k)), pm_numerics::sin(f64::from(k)), 0.0))
        .collect();
    assert!(apply(&Cage::new(), &face_op(positions(&ring))).is_ok());
}

#[test]
fn the_same_points_give_the_same_cage_and_the_input_stays() {
    let sheet = grid(1, 1, |_, _| 0.0);
    let before = fingerprint(&sheet);
    let op = face_op(vec![
        FacePoint::Vertex(vertex(&sheet, 4)),
        FacePoint::Vertex(vertex(&sheet, 2)),
        FacePoint::Position(Vec3::new(2.0, 0.5, 0.0)),
    ]);
    let (first, second) = (apply(&sheet, &op).expect("a face"), apply(&sheet, &op).expect("a face"));
    assert_eq!(fingerprint(&first.cage), fingerprint(&second.cage));
    assert_eq!(fingerprint(&sheet), before);
}
