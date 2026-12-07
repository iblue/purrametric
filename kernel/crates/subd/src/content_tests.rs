//! Tests of the content of a cage as lists by number.

use pm_numerics::Vec3;

use crate::test_support::{box_parameters, grid, grid_edge};
use crate::{
    Cage, CageBuilder, CageContent, CageError, CageOp, ContentError, Element, ElementKind, NoGeometry, Sharpness,
};

#[test]
fn the_content_of_a_cage_gives_the_cage_back_with_every_number_tag_and_counter() {
    let mut cage = grid(3, 2, |i, j| 0.1 * (i * j) as f64);
    let edge = grid_edge(&cage, 3, (1, 1), (2, 1));
    let corner = cage.vertex_by_number(6).expect("a vertex");
    let mut builder = CageBuilder::new(&cage);
    builder.set_sharpness(edge, Sharpness::Semi(2.5));
    builder.set_corner(corner, true);
    cage = builder.finish().cage;
    let content = cage.content();
    let read = Cage::from_content(&content).expect("resolves");
    assert_eq!(read.check(), Ok(()));
    assert_eq!(read.content(), content);
    assert_eq!(read.positions(), cage.positions());
}

#[test]
fn numbers_used_up_by_removed_elements_stay_used_up() {
    // A face removed from a box leaves its number behind; the counter keeps the number from being given again, also
    // after a file.
    let cage = Cage::new()
        .apply(&CageOp::Box(box_parameters([1.0, 1.0, 1.0], [2, 1, 1])), &NoGeometry)
        .expect("a box")
        .cage;
    let mut builder = CageBuilder::new(&cage);
    let removed = cage.face_by_number(3).expect("a face");
    builder.remove_face(removed);
    let holed = builder.finish().cage;
    let next = holed.next_number(ElementKind::Face);
    let read = Cage::from_content(&holed.content()).expect("resolves");
    assert_eq!(read.next_number(ElementKind::Face), next);
    assert!(read.face_by_number(3).is_none());
}

#[test]
fn a_number_twice_a_number_not_below_the_next_and_a_missing_vertex_are_refused() {
    let cage = grid(1, 1, |_, _| 0.0);
    let content = cage.content();
    let mut twice = content.clone();
    twice.vertices[1].number = twice.vertices[0].number;
    assert_eq!(
        Cage::from_content(&twice).expect_err("a number twice"),
        ContentError::DuplicateNumber {
            kind: ElementKind::Vertex,
            number: twice.vertices[0].number
        }
    );
    let mut beyond = content.clone();
    beyond.next[2] = 1;
    assert_eq!(
        Cage::from_content(&beyond).expect_err("a number beyond"),
        ContentError::NumberNotBelowNext {
            kind: ElementKind::Face,
            number: 1
        }
    );
    let mut missing: CageContent = content;
    missing.faces[0].vertices[2] = 99;
    assert_eq!(
        Cage::from_content(&missing).expect_err("a vertex that does not exist"),
        ContentError::VertexMissing {
            kind: ElementKind::Face,
            number: 1,
            vertex: 99
        }
    );
}

#[test]
fn an_invariant_violation_names_its_element() {
    let mut builder = CageBuilder::new(&Cage::new());
    let a = builder.add_vertex(Vec3::new(f64::NAN, 0.0, 0.0));
    let b = builder.add_vertex(Vec3::X);
    let c = builder.add_vertex(Vec3::Y);
    builder.add_face(&[a, b, c]);
    let cage = builder.finish().cage;
    let error = cage.check().expect_err("a position that is not finite");
    assert_eq!(error, CageError::PositionNotFinite(a));
    assert_eq!(error.element(), Some(Element::Vertex(a)));
    assert_eq!(CageError::EmptySelection.element(), None);
}

#[test]
fn the_symmetries_of_a_cage_survive_its_content_and_a_broken_one_is_named_by_check() {
    use crate::symmetry_tests::{centred_box, mirrored};
    use crate::{Symmetry, SymmetryKind};
    use pm_geometry::Frame;

    let whole = centred_box([2.0, 2.0, 2.0], [2, 2, 2]);
    let cage = mirrored(&whole, 2);
    assert_eq!(cage.symmetries().len(), 1);
    let content = cage.content();
    assert_eq!(content.symmetries, cage.symmetries());
    let read = Cage::from_content(&content).expect("resolves");
    assert_eq!(read.check(), Ok(()));
    assert_eq!(read.content(), content);
    assert_eq!(read.symmetries(), cage.symmetries());
    // The expansion of the cage read back has as many faces as the expansion of the cage that was written.
    let expanded = read.expansion().expect("expandable");
    assert_eq!(
        expanded.cage().face_count(),
        cage.expansion().expect("expandable").cage().face_count()
    );

    // A symmetry whose anchor is no face of the cage is read, and Check refuses it.
    let mut anchorless = content.clone();
    anchorless.symmetries = vec![Symmetry::new(
        999,
        SymmetryKind::radial(Frame::WORLD, 3).expect("three sectors"),
    )];
    let broken = Cage::from_content(&anchorless).expect("the numbers resolve");
    assert_eq!(broken.check(), Err(CageError::SymmetryAnchorMissing(999)));

    // A vertex of the domain that lies outside it is named by its element.
    let mut outside = content.clone();
    let vertex = outside
        .vertices
        .iter_mut()
        .find(|v| v.position.x > 0.5)
        .expect("a vertex of the domain");
    vertex.position.x = -0.7;
    let broken = Cage::from_content(&outside).expect("the numbers resolve");
    let error = broken.check().expect_err("the vertex lies outside the domain");
    assert!(matches!(error, CageError::SymmetryVertexOutside(_)), "{error:?}");
    assert!(error.element().is_some());
}
