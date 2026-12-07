//! Tests of the tool Inset.

use pm_arena::Id;
use pm_numerics::Vec3;

use crate::test_support::{cube, grid, grid_with};
use crate::topology_test_support::{
    apply, assert_untouched_kept, corners, counts, edge_between, euler, face, fingerprint, position, tag_between,
    vertex,
};
use crate::{
    Cage, CageBuilder, CageError, CageFaceId, CageOp, Element, Grouping, InsetAmount, InsetParameters, Parameter,
    Sharpness,
};

fn inset(faces: &[CageFaceId], grouping: Grouping, amount: InsetAmount) -> CageOp {
    CageOp::Inset(InsetParameters {
        faces: faces.to_vec(),
        grouping,
        amount,
    })
}

fn near(a: Vec3, b: Vec3) -> bool {
    (a - b).length() < 1e-12
}

#[test]
fn a_face_inset_by_a_distance_has_a_ring_of_quads_round_it() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let middle = face(&sheet, 5);
    let out = apply(&sheet, &inset(&[middle], Grouping::Region, InsetAmount::Distance(0.25))).expect("inset");
    let cage = &out.cage;
    assert_eq!(counts(cage), (20, 32, 13));
    assert_eq!(euler(cage), 1);
    assert_eq!(out.selection.faces, vec![middle], "the inner face stays selected");
    assert_eq!(corners(cage, 5), vec![17, 18, 20, 19]);
    for (copy, at) in [
        (17, (1.25, 1.25)),
        (18, (1.75, 1.25)),
        (19, (1.25, 1.75)),
        (20, (1.75, 1.75)),
    ] {
        assert!(near(position(cage, copy), Vec3::new(at.0, at.1, 0.0)), "{copy}");
    }
    assert_untouched_kept(&sheet, cage, &[]);
    // Every face of the ring and the face inside still face up.
    for (id, _) in cage.faces() {
        let normal = cage
            .face_normal(cage.topology().face_index(id).expect("a face"))
            .expect("a normal");
        assert!(near(normal, Vec3::Z));
    }
}

#[test]
fn a_ratio_is_a_multiple_of_the_distance_at_which_the_first_side_vanishes() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let middle = face(&sheet, 5);
    // The sides of the unit square vanish at an inset of one half: a ratio of one half is a distance of a quarter.
    let by_ratio = apply(&sheet, &inset(&[middle], Grouping::Region, InsetAmount::Ratio(0.5))).expect("inset");
    let by_distance = apply(&sheet, &inset(&[middle], Grouping::Region, InsetAmount::Distance(0.25))).expect("inset");
    assert_eq!(fingerprint(&by_ratio.cage), fingerprint(&by_distance.cage));
    // A ratio of one is the vanishing itself.
    assert_eq!(
        apply(&sheet, &inset(&[middle], Grouping::Region, InsetAmount::Ratio(1.0))).err(),
        Some(CageError::InsetTooLarge(middle))
    );
    // Each face of a pair has its own distance when they are inset alone.
    let wide = grid_with(2, 1, |i, j| Vec3::new(3.0 * i as f64, j as f64, 0.0));
    let both = [face(&wide, 1), face(&wide, 2)];
    let alone = apply(&wide, &inset(&both, Grouping::PerFace, InsetAmount::Ratio(0.5))).expect("inset");
    // The faces are 3 × 1: the short sides vanish at 0.5, so each moves by 0.25 whatever its place.
    assert!(near(position(&alone.cage, 7), Vec3::new(0.25, 0.25, 0.0)));
}

#[test]
fn a_region_is_inset_from_its_boundary_and_leaves_its_inner_vertices_in_place() {
    let sheet = grid(4, 4, |_, _| 0.0);
    let block: Vec<_> = [6, 7, 10, 11].iter().map(|&n| face(&sheet, n)).collect();
    let out = apply(&sheet, &inset(&block, Grouping::Region, InsetAmount::Distance(0.25))).expect("inset");
    let cage = &out.cage;
    assert_eq!(counts(cage), (33, 56, 24));
    assert_eq!(euler(cage), 1);
    // The corner (1, 1) moves along the diagonal, the middle of a side straight in, the vertex inside not at all.
    let moved: Vec<Vec3> = out
        .created
        .vertices
        .iter()
        .map(|&v| cage.vertex(v).position())
        .collect();
    assert!(moved.iter().any(|&p| near(p, Vec3::new(1.25, 1.25, 0.0))));
    assert!(moved.iter().any(|&p| near(p, Vec3::new(2.0, 1.25, 0.0))));
    assert_eq!(position(cage, 13), position(&sheet, 13));
    assert_untouched_kept(&sheet, cage, &[]);
}

#[test]
fn faces_inset_alone_each_have_their_own_ring() {
    let sheet = grid(2, 1, |_, _| 0.0);
    let both = [face(&sheet, 1), face(&sheet, 2)];
    let out = apply(&sheet, &inset(&both, Grouping::PerFace, InsetAmount::Distance(0.1))).expect("inset");
    assert_eq!(counts(&out.cage), (6 + 8, 23, 2 + 8));
    assert_eq!(euler(&out.cage), 1);
    let joined = apply(&sheet, &inset(&both, Grouping::Region, InsetAmount::Distance(0.1))).expect("inset");
    // As one region the common side is not a boundary: six copies.
    assert_eq!(counts(&joined.cage).0, 6 + 6);
}

#[test]
fn an_open_sheet_and_a_closed_cage_are_inset_at_their_boundary_and_keep_their_volume() {
    let sheet = grid(1, 1, |_, _| 0.0);
    let out = apply(
        &sheet,
        &inset(&[face(&sheet, 1)], Grouping::Region, InsetAmount::Distance(0.2)),
    )
    .expect("inset");
    assert_eq!(counts(&out.cage), (8, 12, 5));
    assert_eq!(out.cage.topology().boundary_chains().len(), 1);

    let cube = cube();
    let top = cube
        .faces()
        .find(|(_, f)| f.corners().iter().all(|&v| cube.vertex(v).position().z == 1.0))
        .expect("a face")
        .0;
    let out = apply(&cube, &inset(&[top], Grouping::Region, InsetAmount::Distance(0.5))).expect("inset");
    assert_eq!(counts(&out.cage), (12, 20, 10));
    assert!((out.cage.signed_volume() - cube.signed_volume()).abs() < 1e-12);
    assert!(out.cage.topology().is_component_closed(0));
}

#[test]
fn the_image_of_a_side_keeps_its_tag() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let mut builder = CageBuilder::new(&sheet);
    builder.set_sharpness(edge_between(&sheet, 6, 7).expect("an edge"), Sharpness::Crease);
    let tagged = builder.finish().cage;
    let out = apply(
        &tagged,
        &inset(&[face(&tagged, 5)], Grouping::Region, InsetAmount::Distance(0.1)),
    )
    .expect("inset");
    assert_eq!(tag_between(&out.cage, 17, 18), Sharpness::Crease);
    assert_eq!(tag_between(&out.cage, 6, 7), Sharpness::Crease);
    assert_eq!(tag_between(&out.cage, 6, 17), Sharpness::Smooth);
}

#[test]
fn a_frozen_vertex_on_the_boundary_stays_and_its_copy_moves() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let mut builder = CageBuilder::new(&sheet);
    builder.set_frozen(vertex(&sheet, 6), true);
    let frozen = builder.finish().cage;
    let out = apply(
        &frozen,
        &inset(&[face(&frozen, 5)], Grouping::Region, InsetAmount::Distance(0.25)),
    )
    .expect("inset");
    assert_eq!(position(&out.cage, 6), position(&sheet, 6));
    assert!(near(position(&out.cage, 17), Vec3::new(1.25, 1.25, 0.0)));
}

#[test]
fn an_inset_that_would_turn_a_face_over_is_too_large() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let middle = face(&sheet, 5);
    for distance in [0.5, 0.75, 3.0] {
        assert_eq!(
            apply(
                &sheet,
                &inset(&[middle], Grouping::Region, InsetAmount::Distance(distance))
            )
            .err(),
            Some(CageError::InsetTooLarge(middle)),
            "{distance}"
        );
    }
    assert!(
        apply(
            &sheet,
            &inset(&[middle], Grouping::Region, InsetAmount::Distance(0.499))
        )
        .is_ok()
    );
    // A region of two faces side by side can go in by less than the half of the shorter side of its boundary.
    let pair = [face(&sheet, 4), face(&sheet, 5)];
    assert!(apply(&sheet, &inset(&pair, Grouping::Region, InsetAmount::Distance(0.49))).is_ok());
    assert!(matches!(
        apply(&sheet, &inset(&pair, Grouping::Region, InsetAmount::Distance(0.6))).err(),
        Some(CageError::InsetTooLarge(_))
    ));
}

#[test]
fn a_boundary_that_turns_back_on_itself_has_no_inset() {
    // A triangle with a corner of a ten-millionth of a radian: the moved sides never meet.
    let mut builder = CageBuilder::new(&Cage::new());
    let corners = [Vec3::ZERO, Vec3::new(1e4, 0.0, 0.0), Vec3::new(1e4, 1e-3, 0.0)].map(|p| builder.add_vertex(p));
    let triangle = builder.add_face(&corners);
    let spike = builder.finish().cage;
    assert_eq!(
        apply(
            &spike,
            &inset(&[triangle], Grouping::Region, InsetAmount::Distance(0.0001))
        )
        .err(),
        Some(CageError::InsetTooLarge(triangle))
    );
}

#[test]
fn a_ratio_needs_a_side_that_shrinks() {
    // The five sides of a cube without its top: the boundary is the rim of the top, whose sides keep their length when
    // it moves down the faces beside it.
    let cube = cube();
    let top = cube
        .faces()
        .find(|(_, f)| f.corners().iter().all(|&v| cube.vertex(v).position().z == 1.0))
        .expect("a face")
        .0;
    let rest: Vec<_> = cube.faces().map(|(id, _)| id).filter(|&id| id != top).collect();
    let error = apply(&cube, &inset(&rest, Grouping::Region, InsetAmount::Ratio(0.5))).err();
    assert_eq!(error, Some(CageError::RatioOutOfRange(Parameter::Ratio)));
    // By a distance it goes: the rim moves down by one.
    let out = apply(&cube, &inset(&rest, Grouping::Region, InsetAmount::Distance(1.0))).expect("inset");
    assert_eq!(out.cage.vertex_count(), 12);
    assert!(matches!(
        apply(&cube, &inset(&rest, Grouping::Region, InsetAmount::Distance(2.5))).err(),
        Some(CageError::InsetTooLarge(_))
    ));
}

#[test]
fn the_parameters_of_an_inset_are_checked() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let middle = face(&sheet, 5);
    assert_eq!(
        apply(&sheet, &inset(&[], Grouping::Region, InsetAmount::Distance(0.1))).err(),
        Some(CageError::EmptySelection)
    );
    let stranger = CageFaceId::from_index(900);
    assert_eq!(
        apply(
            &sheet,
            &inset(&[stranger], Grouping::Region, InsetAmount::Distance(0.1))
        )
        .err(),
        Some(CageError::UnknownElement(Element::Face(stranger)))
    );
    for distance in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert_eq!(
            apply(
                &sheet,
                &inset(&[middle], Grouping::Region, InsetAmount::Distance(distance))
            )
            .err(),
            Some(CageError::SizeNotPositive(Parameter::Distance)),
            "{distance}"
        );
    }
    assert_eq!(
        apply(&sheet, &inset(&[middle], Grouping::Region, InsetAmount::Ratio(0.0))).err(),
        Some(CageError::SizeNotPositive(Parameter::Ratio))
    );
    // A whole closed component has no boundary to inset from.
    let cube = cube();
    let all: Vec<_> = cube.faces().map(|(id, _)| id).collect();
    assert_eq!(
        apply(&cube, &inset(&all, Grouping::Region, InsetAmount::Distance(0.1))).err(),
        Some(CageError::NoBoundary)
    );
    // A face of no area has no direction into it.
    let flat = grid_with(1, 1, |i, j| Vec3::new(i as f64 + j as f64, 0.0, 0.0));
    let only = face(&flat, 1);
    assert_eq!(
        apply(&flat, &inset(&[only], Grouping::Region, InsetAmount::Distance(0.1))).err(),
        Some(CageError::FaceWithoutNormal(only))
    );
    // A region that touches itself at a vertex pinches.
    let big = grid(4, 4, |_, _| 0.0);
    let around: Vec<_> = [6, 5, 9, 13, 14, 15, 11].iter().map(|&n| face(&big, n)).collect();
    assert_eq!(
        apply(&big, &inset(&around, Grouping::Region, InsetAmount::Distance(0.01))).err(),
        Some(CageError::NotManifold(Element::Vertex(vertex(&big, 13))))
    );
}

#[test]
fn the_same_inset_gives_the_same_cage_and_the_input_stays() {
    let sheet = grid(3, 3, |i, j| (i + j) as f64 * 0.05);
    let before = fingerprint(&sheet);
    let op = inset(
        &[face(&sheet, 5), face(&sheet, 6)],
        Grouping::Region,
        InsetAmount::Distance(0.2),
    );
    let (a, b) = (apply(&sheet, &op).expect("inset"), apply(&sheet, &op).expect("inset"));
    assert_eq!(fingerprint(&a.cage), fingerprint(&b.cage));
    assert_eq!(fingerprint(&sheet), before);
}
