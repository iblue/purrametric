//! Tests of the tool Insert Loop.

use pm_arena::Id;
use pm_numerics::{Vec3, cos, sin};

use crate::test_support::{box_parameters, grid};
use crate::topology_test_support::{
    apply, assert_untouched_kept, counts, edge_between, euler, fingerprint, tag_between, vertex,
};
use crate::{
    Cage, CageBuilder, CageEdgeId, CageError, CageOp, Element, InsertLoopParameters, LoopSpacing, Parameter, Sharpness,
};

fn insert_loop(edge: CageEdgeId, count: u32, spacing: LoopSpacing) -> CageOp {
    CageOp::InsertLoop(InsertLoopParameters { edge, count, spacing })
}

fn near(a: Vec3, b: Vec3) -> bool {
    (a - b).length() < 1e-12
}

/// The positions of the vertices an operation created, sorted.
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

#[test]
fn a_loop_across_a_strip_of_quads_splits_each_quad_in_two() {
    let sheet = grid(3, 3, |_, _| 0.0);
    // The vertical edge between the vertices (1, 0) and (1, 1): its ring is the row of three quads along the bottom.
    let edge = edge_between(&sheet, 2, 6).expect("an edge");
    let out = apply(&sheet, &insert_loop(edge, 1, LoopSpacing::Equal)).expect("a loop");
    let cage = &out.cage;
    assert_eq!(counts(cage), (20, 31, 12));
    assert_eq!(euler(cage), 1);
    let expected: Vec<Vec3> = (0..4).map(|i| Vec3::new(f64::from(i), 0.5, 0.0)).collect();
    assert_eq!(created_positions(&out), expected);
    assert_eq!(
        (
            out.created.vertices.len(),
            out.created.faces.len(),
            out.created.edges.len()
        ),
        (4, 3, 11)
    );
    // The new edges across the ring are the selection; they join new vertices and are smooth.
    assert_eq!(out.selection.edges.len(), 3);
    for &across in &out.selection.edges {
        let ends = cage.edge(across).vertices().map(|v| cage.vertex(v).number());
        assert!(ends.iter().all(|&n| n > 16), "{ends:?}");
        assert_eq!(cage.edge(across).sharpness(), Sharpness::Smooth);
    }
    assert_untouched_kept(&sheet, cage, &[]);
    // The faces keep the numbers they had, the new ones follow the last, and all of them face up.
    for number in 1..=9 {
        assert!(cage.face_by_number(number).is_some());
    }
    for (id, _) in cage.faces() {
        let normal = cage
            .face_normal(cage.topology().face_index(id).expect("a face"))
            .expect("a normal");
        assert!(near(normal, Vec3::Z));
    }
}

#[test]
fn several_loops_divide_the_edges_equally_and_a_ratio_counts_from_the_first_vertex_of_the_edge() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let lower_first = edge_between(&sheet, 2, 6).expect("an edge");
    assert_eq!(sheet.vertex(sheet.edge(lower_first).vertices()[0]).number(), 2);
    let two = apply(&sheet, &insert_loop(lower_first, 2, LoopSpacing::Equal)).expect("loops");
    assert_eq!(two.created.vertices.len(), 8);
    assert_eq!(counts(&two.cage).2, 9 + 6);
    let mut heights: Vec<f64> = created_positions(&two).iter().map(|p| p.y).collect();
    heights.sort_by(|a, b| a.total_cmp(b));
    for (found, want) in heights.iter().zip([
        1.0 / 3.0,
        1.0 / 3.0,
        1.0 / 3.0,
        1.0 / 3.0,
        2.0 / 3.0,
        2.0 / 3.0,
        2.0 / 3.0,
        2.0 / 3.0,
    ]) {
        assert!((found - want).abs() < 1e-12);
    }
    // The ratio is counted from the lower end of this edge.
    let quarter = apply(&sheet, &insert_loop(lower_first, 1, LoopSpacing::Around(0.25))).expect("a loop");
    assert!(created_positions(&quarter).iter().all(|p| (p.y - 0.25).abs() < 1e-12));
    // The edge on the left of the strip was created from its upper end: the same ratio is then counted from above, on
    // every edge of the ring.
    let upper_first = edge_between(&sheet, 5, 1).expect("an edge");
    assert_eq!(sheet.vertex(sheet.edge(upper_first).vertices()[0]).number(), 5);
    let from_above = apply(&sheet, &insert_loop(upper_first, 1, LoopSpacing::Around(0.25))).expect("a loop");
    assert!(
        created_positions(&from_above)
            .iter()
            .all(|p| (p.y - 0.75).abs() < 1e-12)
    );
    // Two loops about a quarter divide the stretch from the end to the middle in three.
    let about = apply(&sheet, &insert_loop(lower_first, 2, LoopSpacing::Around(0.25))).expect("loops");
    let heights: BTreeSet64 = created_positions(&about)
        .iter()
        .map(|p| (p.y * 1e6).round() as i64)
        .collect();
    assert_eq!(heights.len(), 2);
    assert!(heights.contains(&((1.0 / 6.0 * 1e6_f64).round() as i64)));
    assert!(heights.contains(&((1.0 / 3.0 * 1e6_f64).round() as i64)));
}

type BTreeSet64 = std::collections::BTreeSet<i64>;

#[test]
fn a_ring_around_a_box_closes_and_keeps_the_volume() {
    let cube = Cage::new()
        .apply(
            &CageOp::Box(box_parameters([1.0, 1.0, 1.0], [1, 1, 1])),
            &crate::NoGeometry,
        )
        .expect("a box")
        .cage;
    let vertical = cube
        .edges()
        .find(|(_, e)| {
            let [a, b] = e.vertices().map(|v| cube.vertex(v).position());
            a.x == b.x && a.y == b.y
        })
        .expect("a vertical edge")
        .0;
    let one = apply(&cube, &insert_loop(vertical, 1, LoopSpacing::Equal)).expect("a loop");
    assert_eq!(counts(&one.cage), (12, 20, 10));
    assert_eq!(euler(&one.cage), 2);
    assert!(one.cage.topology().is_component_closed(0));
    assert!((one.cage.signed_volume() - cube.signed_volume()).abs() < 1e-12);
    assert!(created_positions(&one).iter().all(|p| (p.z - 0.5).abs() < 1e-12));
    assert_eq!(one.selection.edges.len(), 4);
    let three = apply(&cube, &insert_loop(vertical, 3, LoopSpacing::Equal)).expect("loops");
    assert_eq!(counts(&three.cage), (20, 36, 18));
    assert!((three.cage.signed_volume() - cube.signed_volume()).abs() < 1e-12);
    assert_eq!(three.selection.edges.len(), 12);
}

#[test]
fn a_ring_that_ends_at_a_face_that_is_not_a_quad_gives_it_a_corner() {
    let mut builder = CageBuilder::new(&Cage::new());
    let v: Vec<_> = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (0.0, 1.0), (1.0, 1.0)]
        .iter()
        .map(|&(x, y)| builder.add_vertex(Vec3::new(x, y, 0.0)))
        .collect();
    builder.add_face(&[v[0], v[1], v[4], v[3]]);
    let triangle = builder.add_face(&[v[4], v[1], v[2]]);
    let edge = builder.edge_between(v[0], v[3]).expect("an edge");
    let cage = builder.finish().cage;
    let out = apply(&cage, &insert_loop(edge, 1, LoopSpacing::Equal)).expect("a loop");
    assert_eq!(counts(&out.cage), (7, 9, 3));
    assert_eq!(
        out.cage.face(triangle).corners().len(),
        4,
        "the triangle has the new vertex on its side"
    );
    assert!(
        created_positions(&out)
            .iter()
            .any(|&p| near(p, Vec3::new(1.0, 0.5, 0.0)))
    );
    assert_eq!(euler(&out.cage), 1);
}

#[test]
fn a_ring_that_ends_at_the_boundary_lengthens_it() {
    let sheet = grid(3, 1, |_, _| 0.0);
    let edge = edge_between(&sheet, 2, 6).expect("an edge");
    let out = apply(&sheet, &insert_loop(edge, 1, LoopSpacing::Equal)).expect("a loop");
    assert_eq!(counts(&out.cage), (12, 17, 6));
    assert_eq!(out.cage.topology().boundary_chains()[0].edges.len(), 8 + 2);
    assert_eq!(euler(&out.cage), 1);
}

#[test]
fn the_halves_of_a_split_edge_keep_its_tag_and_the_new_edges_are_smooth() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let mut builder = CageBuilder::new(&sheet);
    builder.set_sharpness(edge_between(&sheet, 2, 6).expect("an edge"), Sharpness::Crease);
    builder.set_sharpness(edge_between(&sheet, 3, 7).expect("an edge"), Sharpness::Semi(1.5));
    builder.set_sharpness(edge_between(&sheet, 1, 2).expect("an edge"), Sharpness::Crease);
    let tagged = builder.finish().cage;
    let edge = edge_between(&tagged, 2, 6).expect("an edge");
    let out = apply(&tagged, &insert_loop(edge, 1, LoopSpacing::Equal)).expect("a loop");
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
    let (at1, at2) = (number_at(1.0), number_at(2.0));
    assert_eq!(tag_between(cage, 2, at1), Sharpness::Crease);
    assert_eq!(tag_between(cage, at1, 6), Sharpness::Crease);
    assert_eq!(tag_between(cage, 3, at2), Sharpness::Semi(1.5));
    assert_eq!(tag_between(cage, at2, 7), Sharpness::Semi(1.5));
    assert_eq!(tag_between(cage, at1, at2), Sharpness::Smooth);
    assert_eq!(
        tag_between(cage, 1, 2),
        Sharpness::Crease,
        "the edges along the ring are not split"
    );
}

#[test]
fn an_edge_without_a_quad_beside_it_has_no_ring_and_the_parameters_are_checked() {
    let mut builder = CageBuilder::new(&Cage::new());
    let [a, b, c, d] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::new(1.0, 1.0, 0.0)].map(|p| builder.add_vertex(p));
    builder.add_face(&[a, b, c]);
    builder.add_face(&[c, b, d]);
    let shared = builder.edge_between(b, c).expect("an edge");
    let triangles = builder.finish().cage;
    assert_eq!(
        apply(&triangles, &insert_loop(shared, 1, LoopSpacing::Equal)).err(),
        Some(CageError::NoRing(shared))
    );

    let sheet = grid(2, 2, |_, _| 0.0);
    let edge = edge_between(&sheet, 2, 5).expect("an edge");
    for (count, error) in [
        (0, CageError::CountOutOfRange(Parameter::Loops)),
        (
            crate::FACES_PER_DIRECTION_MAX + 1,
            CageError::CountOutOfRange(Parameter::Loops),
        ),
    ] {
        assert_eq!(
            apply(&sheet, &insert_loop(edge, count, LoopSpacing::Equal)).err(),
            Some(error)
        );
    }
    for ratio in [0.0, 1.0, -0.5, 1.5] {
        assert_eq!(
            apply(&sheet, &insert_loop(edge, 1, LoopSpacing::Around(ratio))).err(),
            Some(CageError::RatioOutOfRange(Parameter::Ratio)),
            "{ratio}"
        );
    }
    assert_eq!(
        apply(&sheet, &insert_loop(edge, 1, LoopSpacing::Around(f64::NAN))).err(),
        Some(CageError::NotFinite(Parameter::Ratio))
    );
    let stranger = CageEdgeId::from_index(900);
    assert_eq!(
        apply(&sheet, &insert_loop(stranger, 1, LoopSpacing::Equal)).err(),
        Some(CageError::UnknownElement(Element::Edge(stranger)))
    );
    // The most loops there can be are accepted.
    assert!(
        apply(
            &sheet,
            &insert_loop(edge, crate::FACES_PER_DIRECTION_MAX, LoopSpacing::Equal)
        )
        .is_ok()
    );
}

#[test]
fn a_face_that_would_get_too_many_corners_is_refused() {
    // A face of the most corners, with a quad on one of its sides: the ring through the quad ends at the face.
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
    let far_side = builder.edge_between(outer[0], outer[1]).expect("an edge");
    let cage = builder.finish().cage;
    assert_eq!(
        apply(&cage, &insert_loop(far_side, 1, LoopSpacing::Equal)).err(),
        Some(CageError::FaceTooManyCorners(polygon))
    );
}

#[test]
fn a_frozen_vertex_on_the_ring_stays() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let mut builder = CageBuilder::new(&sheet);
    builder.set_frozen(vertex(&sheet, 2), true);
    let frozen = builder.finish().cage;
    let edge = edge_between(&frozen, 2, 6).expect("an edge");
    let out = apply(&frozen, &insert_loop(edge, 1, LoopSpacing::Equal)).expect("a loop");
    assert!(out.cage.vertex(vertex(&frozen, 2)).is_frozen());
    assert_untouched_kept(&frozen, &out.cage, &[]);
}

#[test]
fn the_same_loop_gives_the_same_cage_and_the_input_stays() {
    let sheet = grid(3, 3, |i, j| (i * j) as f64 * 0.1);
    let before = fingerprint(&sheet);
    let op = insert_loop(
        edge_between(&sheet, 6, 10).expect("an edge"),
        2,
        LoopSpacing::Around(0.3),
    );
    let (a, b) = (apply(&sheet, &op).expect("a loop"), apply(&sheet, &op).expect("a loop"));
    assert_eq!(fingerprint(&a.cage), fingerprint(&b.cage));
    assert_eq!(fingerprint(&sheet), before);
}
