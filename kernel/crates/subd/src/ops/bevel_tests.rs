//! Tests of the tool Bevel.

use pm_arena::Id;
use pm_numerics::Vec3;

use crate::test_support::{cube, grid};
use crate::topology_test_support::{apply, counts, edge_between, euler, fingerprint, tag_between, vertex};
use crate::{BevelParameters, Cage, CageBuilder, CageEdgeId, CageError, CageOp, Element, Parameter, Sharpness};

fn bevel(edges: &[CageEdgeId], width: f64, segments: u32) -> CageOp {
    CageOp::Bevel(BevelParameters {
        edges: edges.to_vec(),
        width,
        segments,
    })
}

fn near(a: Vec3, b: Vec3) -> bool {
    (a - b).length() < 1e-12
}

/// The edge of a cage between the vertices at two positions.
fn edge_at(cage: &Cage, a: Vec3, b: Vec3) -> CageEdgeId {
    let number_at = |p: Vec3| {
        cage.vertices()
            .find(|(_, v)| near(v.position(), p))
            .map(|(_, v)| v.number())
            .expect("a vertex at the position")
    };
    edge_between(cage, number_at(a), number_at(b)).expect("an edge between them")
}

fn has_vertex_at(cage: &Cage, p: Vec3) -> bool {
    cage.vertices().any(|(_, v)| near(v.position(), p))
}

fn faces_with(cage: &Cage, count: usize) -> usize {
    cage.faces().filter(|(_, f)| f.corners().len() == count).count()
}

#[test]
fn one_edge_of_a_cube_becomes_a_strip_that_cuts_off_a_prism() {
    let cube = cube();
    let edge = edge_at(&cube, Vec3::new(-1.0, -1.0, 1.0), Vec3::new(1.0, -1.0, 1.0));
    let out = apply(&cube, &bevel(&[edge], 0.5, 1)).expect("a bevel");
    let cage = &out.cage;
    // The two ends of the edge go; four vertices come, two at each end, on the edges of the faces beside it.
    assert_eq!(counts(cage), (10, 15, 7));
    assert_eq!(euler(cage), 2);
    assert!(cage.topology().is_component_closed(0));
    for x in [-1.0, 1.0] {
        assert!(has_vertex_at(cage, Vec3::new(x, -0.5, 1.0)), "on the top face's edge");
        assert!(has_vertex_at(cage, Vec3::new(x, -1.0, 0.5)), "on the front face's edge");
        assert!(!has_vertex_at(cage, Vec3::new(x, -1.0, 1.0)), "the old end is gone");
    }
    // A prism of a triangle of 0.5 and 0.5 in section and of length 2 is cut off.
    assert!((cage.signed_volume() - (8.0 - 0.25)).abs() < 1e-12);
    assert_eq!(out.created.faces.len(), 1);
    assert_eq!(out.selection.faces, out.created.faces);
    assert_eq!(out.created.vertices.len(), 4);
    // The faces beside the edge have a side moved and are still quads; the faces at the ends have a corner replaced by
    // the two new vertices on its sides, so they have five.
    assert_eq!(faces_with(cage, 4), 5);
    assert_eq!(faces_with(cage, 5), 2);
}

#[test]
fn every_edge_of_a_cube_makes_strips_and_a_triangle_at_every_corner() {
    let cube = cube();
    let all: Vec<_> = cube.edges().map(|(id, _)| id).collect();
    let out = apply(&cube, &bevel(&all, 0.25, 1)).expect("a bevel");
    let cage = &out.cage;
    assert_eq!(counts(cage), (24, 48, 26));
    assert_eq!(euler(cage), 2);
    assert_eq!(
        faces_with(cage, 4),
        6 + 12,
        "the faces of the cube, each with a vertex at each corner, and the strips"
    );
    assert_eq!(faces_with(cage, 3), 8, "the corners");
    assert_eq!(out.created.faces.len(), 12 + 8);
    // Every vertex has one coordinate at 1 and the others at 1 − 0.25.
    for (_, v) in cage.vertices() {
        let p = v.position();
        let mut sorted = [p.x.abs(), p.y.abs(), p.z.abs()];
        sorted.sort_by(|a, b| a.total_cmp(b));
        assert!(
            (sorted[0] - 0.75).abs() < 1e-12 && (sorted[1] - 0.75).abs() < 1e-12 && (sorted[2] - 1.0).abs() < 1e-12
        );
    }
    assert!(cage.signed_volume() > 0.0 && cage.signed_volume() < 8.0);
}

#[test]
fn two_chosen_edges_at_a_corner_meet_in_a_mitre() {
    let cube = cube();
    let corner = Vec3::new(1.0, 1.0, 1.0);
    let edges = [
        edge_at(&cube, corner, Vec3::new(-1.0, 1.0, 1.0)),
        edge_at(&cube, corner, Vec3::new(1.0, -1.0, 1.0)),
    ];
    let out = apply(&cube, &bevel(&edges, 0.5, 1)).expect("a bevel");
    assert_eq!(euler(&out.cage), 2);
    assert!(out.cage.topology().is_component_closed(0));
    // The corner between the two edges is on the bisector of the top face, at the width from both sides.
    assert!(has_vertex_at(&out.cage, Vec3::new(0.5, 0.5, 1.0)));
    // Two strips, and no face over the corner: it has two new vertices.
    assert_eq!(out.created.faces.len(), 2);
}

#[test]
fn a_strip_is_cut_across_into_equal_rows() {
    let cube = cube();
    let edge = edge_at(&cube, Vec3::new(-1.0, -1.0, 1.0), Vec3::new(1.0, -1.0, 1.0));
    let out = apply(&cube, &bevel(&[edge], 0.5, 3)).expect("a bevel");
    let cage = &out.cage;
    assert_eq!(counts(cage), (14, 21, 9));
    assert_eq!(euler(cage), 2);
    assert!(
        (cage.signed_volume() - 7.75).abs() < 1e-12,
        "a straight section: the chamfer"
    );
    // Between the points of the top and the front face at each end: thirds.
    for x in [-1.0, 1.0] {
        assert!(has_vertex_at(cage, Vec3::new(x, -0.5 - 0.5 / 3.0, 1.0 - 0.5 / 3.0)));
        assert!(has_vertex_at(cage, Vec3::new(x, -0.5 - 1.0 / 3.0, 1.0 - 1.0 / 3.0)));
    }
    assert_eq!(out.created.faces.len(), 3);
    // The faces at the ends carry the vertices across the end of the strip: seven corners.
    assert_eq!(faces_with(cage, 7), 2);
}

#[test]
fn at_a_vertex_of_four_edges_in_a_flat_sheet_the_vertex_stays_with_a_face_over_it() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let edge = edge_between(&sheet, 6, 7).expect("an edge");
    let out = apply(&sheet, &bevel(&[edge], 0.25, 1)).expect("a bevel");
    let cage = &out.cage;
    assert_eq!(counts(cage), (20, 31, 12));
    assert_eq!(euler(cage), 1);
    // Both ends stay: their west and east edges are not shortened; two triangles of no area cover them.
    assert!(has_vertex_at(cage, Vec3::new(1.0, 1.0, 0.0)) && has_vertex_at(cage, Vec3::new(2.0, 1.0, 0.0)));
    assert_eq!(faces_with(cage, 3), 2);
    let area: f64 = (0..cage.face_count())
        .map(|k| cage.face_area_vector(crate::FaceIndex::from_at(k)).z)
        .sum();
    assert!((area - 9.0).abs() < 1e-12);
}

#[test]
fn an_end_of_the_edge_on_the_boundary_closes_with_the_boundary() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let edge = edge_between(&sheet, 2, 6).expect("an edge");
    let out = apply(&sheet, &bevel(&[edge], 0.25, 2)).expect("a bevel");
    assert_eq!(euler(&out.cage), 1);
    assert_eq!(out.cage.topology().boundary_chains().len(), 1);
    let area: f64 = (0..out.cage.face_count())
        .map(|k| out.cage.face_area_vector(crate::FaceIndex::from_at(k)).z)
        .sum();
    assert!((area - 9.0).abs() < 1e-12);
}

#[test]
fn the_pieces_of_a_shortened_edge_keep_its_tag_and_the_edges_of_the_strip_are_smooth() {
    let cube = cube();
    let (a, b) = (Vec3::new(-1.0, -1.0, 1.0), Vec3::new(1.0, -1.0, 1.0));
    let edge = edge_at(&cube, a, b);
    let shortened = edge_at(&cube, a, Vec3::new(-1.0, 1.0, 1.0));
    let mut builder = CageBuilder::new(&cube);
    builder.set_sharpness(shortened, Sharpness::Crease);
    builder.set_sharpness(edge, Sharpness::Crease);
    let tagged = builder.finish().cage;
    let out = apply(&tagged, &bevel(&[edge], 0.5, 1)).expect("a bevel");
    let cage = &out.cage;
    let number = |p: Vec3| {
        cage.vertices()
            .find(|(_, v)| near(v.position(), p))
            .map(|(_, v)| v.number())
            .expect("a vertex")
    };
    let (p, far) = (number(Vec3::new(-1.0, -0.5, 1.0)), number(Vec3::new(-1.0, 1.0, 1.0)));
    assert_eq!(tag_between(cage, p, far), Sharpness::Crease);
    // The new edges that join new vertices have no tag.
    let new_vertices: std::collections::BTreeSet<_> = out.created.vertices.iter().copied().collect();
    let between_new: Vec<_> = out
        .created
        .edges
        .iter()
        .filter(|&&e| cage.edge(e).vertices().iter().all(|v| new_vertices.contains(v)))
        .collect();
    assert!(!between_new.is_empty());
    for &&created in &between_new {
        assert_eq!(cage.edge(created).sharpness(), Sharpness::Smooth);
    }
}

#[test]
fn a_bevel_that_does_not_fit_is_refused() {
    let cube = cube();
    let edge = edge_at(&cube, Vec3::new(-1.0, -1.0, 1.0), Vec3::new(1.0, -1.0, 1.0));
    // As wide as the edges of the faces beside it are long.
    for width in [2.0, 2.5] {
        assert_eq!(
            apply(&cube, &bevel(&[edge], width, 1)).err(),
            Some(CageError::BevelTooLarge(edge)),
            "{width}"
        );
    }
    assert!(apply(&cube, &bevel(&[edge], 1.9, 1)).is_ok());
    // Two edges at the two ends of one edge: their points on it meet at a width of one.
    let (bottom, top) = (
        edge_at(&cube, Vec3::new(-1.0, -1.0, -1.0), Vec3::new(1.0, -1.0, -1.0)),
        edge_at(&cube, Vec3::new(-1.0, -1.0, 1.0), Vec3::new(1.0, -1.0, 1.0)),
    );
    assert!(matches!(
        apply(&cube, &bevel(&[bottom, top], 1.0, 1)).err(),
        Some(CageError::BevelTooLarge(_))
    ));
    assert!(apply(&cube, &bevel(&[bottom, top], 0.9, 1)).is_ok());
}

#[test]
fn only_edges_between_two_faces_are_beveled_and_the_parameters_are_checked() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let boundary = edge_between(&sheet, 1, 2).expect("an edge");
    assert_eq!(
        apply(&sheet, &bevel(&[boundary], 0.1, 1)).err(),
        Some(CageError::BevelBoundary(boundary))
    );
    let cube = cube();
    let edge = cube.edges().next().expect("an edge").0;
    assert_eq!(apply(&cube, &bevel(&[], 0.1, 1)).err(), Some(CageError::EmptySelection));
    for width in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert_eq!(
            apply(&cube, &bevel(&[edge], width, 1)).err(),
            Some(CageError::SizeNotPositive(Parameter::BevelWidth)),
            "{width}"
        );
    }
    for segments in [0, crate::FACES_PER_DIRECTION_MAX + 1] {
        assert_eq!(
            apply(&cube, &bevel(&[edge], 0.1, segments)).err(),
            Some(CageError::CountOutOfRange(Parameter::Segments))
        );
    }
    let stranger = CageEdgeId::from_index(900);
    assert_eq!(
        apply(&cube, &bevel(&[stranger], 0.1, 1)).err(),
        Some(CageError::UnknownElement(Element::Edge(stranger)))
    );
}

#[test]
fn a_frozen_vertex_that_the_bevel_removes_makes_it_fail() {
    let cube = cube();
    let corner = Vec3::new(1.0, -1.0, 1.0);
    let edge = edge_at(&cube, Vec3::new(-1.0, -1.0, 1.0), corner);
    let frozen = cube
        .vertices()
        .find(|(_, v)| near(v.position(), corner))
        .map(|(id, _)| id)
        .expect("a vertex");
    let mut builder = CageBuilder::new(&cube);
    builder.set_frozen(frozen, true);
    let cage = builder.finish().cage;
    assert_eq!(
        apply(&cage, &bevel(&[edge], 0.5, 1)).err(),
        Some(CageError::Frozen(frozen))
    );
    // A vertex the bevel keeps may be frozen.
    let sheet = grid(3, 3, |_, _| 0.0);
    let mut builder = CageBuilder::new(&sheet);
    builder.set_frozen(vertex(&sheet, 6), true);
    let frozen_sheet = builder.finish().cage;
    let edge = edge_between(&frozen_sheet, 6, 7).expect("an edge");
    assert!(apply(&frozen_sheet, &bevel(&[edge], 0.25, 1)).is_ok());
}

#[test]
fn the_same_bevel_gives_the_same_cage_and_the_input_stays() {
    let cube = cube();
    let before = fingerprint(&cube);
    let edges: Vec<_> = cube.edges().map(|(id, _)| id).take(5).collect();
    let op = bevel(&edges, 0.3, 2);
    let (a, b) = (apply(&cube, &op), apply(&cube, &op));
    assert_eq!(
        fingerprint(&a.expect("a bevel").cage),
        fingerprint(&b.expect("a bevel").cage)
    );
    assert_eq!(fingerprint(&cube), before);
}
