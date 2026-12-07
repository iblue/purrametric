//! Tests of the topological rules of the builder: splitting a vertex into its fans, merging vertices with the removal of
//! the leftovers, and removing a vertex with two edges inside the surface.

use std::collections::BTreeMap;

use pm_numerics::Vec3;

use crate::ops_test_support::{apply, at, counts, edge_between, insert_vertex_on_edge, sheet, snapshot, tetrahedron};
use crate::test_support::box_parameters;
use crate::test_support::grid;
use crate::{Cage, CageBuilder, CageOp, CageVertexId, Sharpness};

/// Two triangles that meet at one vertex only (a bow tie), as a cage that violates its invariants.
fn bow_tie() -> (CageBuilder, [CageVertexId; 5]) {
    let mut builder = CageBuilder::new(&Cage::new());
    let ids = [Vec3::ZERO, Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y].map(|p| builder.add_vertex(p));
    builder.add_face(&[ids[0], ids[1], ids[2]]);
    builder.add_face(&[ids[0], ids[3], ids[4]]);
    (builder, ids)
}

#[test]
fn a_vertex_with_one_fan_is_not_split() {
    let cage = grid(3, 3, |_, _| 0.0);
    let interior = at(&cage, 1, 1);
    let boundary = at(&cage, 0, 2);
    let mut builder = CageBuilder::new(&cage);
    assert!(builder.split_vertices(&[interior, boundary], &[]).is_empty());
    assert_eq!(snapshot(&builder.finish().cage), snapshot(&cage));
}

#[test]
fn the_fans_of_a_pinched_vertex_get_a_vertex_each_and_the_one_with_the_smallest_face_keeps_it() {
    let (mut builder, [m, ..]) = bow_tie();
    builder.set_corner(m, true);
    builder.set_frozen(m, true);
    let split = builder.split_vertices(&[m, m], &[]);
    assert_eq!(split.len(), 1, "a vertex is examined once, however often it is named");
    let cage = builder.finish().cage;
    assert_eq!(cage.check(), Ok(()));
    assert_eq!(counts(&cage), (6, 6, 2));
    let (old, new) = split[0];
    assert_eq!(old, m);
    // The fan of the first face keeps the vertex, the other gets the copy at the same position with the same tags.
    assert_eq!(cage.vertex(new).position(), cage.vertex(m).position());
    assert!(cage.vertex(new).is_corner() && cage.vertex(new).is_frozen());
    assert_eq!(cage.vertex(new).number(), 6);
    let faces: Vec<_> = cage.faces().map(|(_, f)| f.corners().contains(&m)).collect();
    assert_eq!(faces, vec![true, false]);
}

#[test]
fn a_cut_splits_the_fans_it_separates_and_the_edges_of_a_moved_fan_keep_the_tag_of_the_edge_they_replace() {
    let cage = grid(2, 2, |_, _| 0.0);
    let (bottom, centre, top) = (at(&cage, 1, 0), at(&cage, 1, 1), at(&cage, 1, 2));
    let (lower, upper) = (edge_between(&cage, bottom, centre), edge_between(&cage, centre, top));
    let mut builder = CageBuilder::new(&cage);
    builder.set_sharpness(lower, Sharpness::Crease);
    builder.set_sharpness(upper, Sharpness::Semi(2.0));
    let tagged = builder.finish().cage;
    let mut builder = CageBuilder::new(&tagged);
    let split = builder.split_vertices(&[bottom, centre, top], &[lower, upper]);
    assert_eq!(split.len(), 3);
    let cut = builder.finish().cage;
    assert_eq!(cut.check(), Ok(()));
    // Three vertices more, the two edges of the cut twice: two components.
    assert_eq!(counts(&cut), (12, 14, 4));
    assert_eq!(cut.topology().component_count(), 2);
    let creases = cut.edges().filter(|(_, e)| e.sharpness() == Sharpness::Crease).count();
    let semis = cut
        .edges()
        .filter(|(_, e)| e.sharpness() == Sharpness::Semi(2.0))
        .count();
    assert_eq!((creases, semis), (2, 2));
}

#[test]
fn an_edge_all_of_whose_faces_move_with_a_fan_keeps_its_handle_and_number() {
    let cage = grid(2, 2, |_, _| 0.0);
    let (bottom, centre, top) = (at(&cage, 1, 0), at(&cage, 1, 1), at(&cage, 1, 2));
    let right_of_bottom = edge_between(&cage, bottom, at(&cage, 2, 0));
    let cut = [edge_between(&cage, bottom, centre), edge_between(&cage, centre, top)];
    let mut builder = CageBuilder::new(&cage);
    let split = builder.split_vertices(&[bottom, centre, top], &cut);
    let after = builder.finish().cage;
    // The right half has the copies; its edge from the copy of the bottom vertex to the corner is the old edge.
    let copy = split
        .iter()
        .find(|(old, _)| *old == bottom)
        .map(|(_, new)| *new)
        .expect("a copy of the vertex");
    let moved = after.edge(right_of_bottom);
    assert_eq!(moved.number(), cage.edge(right_of_bottom).number());
    assert!(moved.vertices().contains(&copy) && moved.vertices().contains(&at(&cage, 2, 0)));
    // The cut edges stay on the half that keeps the vertices, and the copies' edges beside them are new.
    assert!(after.edge(cut[0]).vertices().contains(&bottom));
    assert!(
        after
            .edge_by_number(cage.next_number(crate::ElementKind::Edge))
            .is_some()
    );
}

#[test]
fn merging_vertices_replaces_the_corners_and_removes_the_faces_and_edges_that_collapse() {
    // The tetrahedron with the vertex x welded into o: the faces o x z and o y x lose a side and go.
    let cage = tetrahedron();
    let [o, x] = [1, 2].map(|n| cage.vertex_by_number(n).expect("a vertex"));
    let mut builder = CageBuilder::new(&cage);
    builder.merge_vertices(&BTreeMap::from([(x, o)]));
    let merged = builder.finish().cage;
    assert_eq!(merged.check(), Ok(()));
    // Three vertices, and the two faces that remain are the front and back of one triangle.
    assert_eq!(counts(&merged), (3, 3, 2));
    assert!(merged.try_vertex(x).is_none());
    assert!(
        merged.face_by_number(1).is_none(),
        "the face o y x has fewer than three vertices left"
    );
}

#[test]
fn two_edges_that_become_one_keep_the_smaller_number_and_the_sharper_tag() {
    let cage = tetrahedron();
    let [o, x, y] = [1, 2, 3].map(|n| cage.vertex_by_number(n).expect("a vertex"));
    let (oy, xy) = (edge_between(&cage, o, y), edge_between(&cage, x, y));
    let mut builder = CageBuilder::new(&cage);
    builder.set_sharpness(oy, Sharpness::Semi(1.5));
    builder.set_sharpness(xy, Sharpness::Crease);
    let tagged = builder.finish().cage;
    let mut builder = CageBuilder::new(&tagged);
    builder.merge_vertices(&BTreeMap::from([(x, o)]));
    let merged = builder.finish().cage;
    // The edges o y and x y are one edge now: the one with the smaller number, with the tag of the sharper.
    let (smaller, larger) = if tagged.edge(oy).number() < tagged.edge(xy).number() {
        (oy, xy)
    } else {
        (xy, oy)
    };
    assert!(merged.try_edge(larger).is_none());
    assert_eq!(merged.edge(smaller).sharpness(), Sharpness::Crease);
    assert_eq!(merged.edge(smaller).number(), tagged.edge(smaller).number());
}

#[test]
#[should_panic(expected = "is itself welded")]
fn a_weld_of_an_image_into_itself_is_a_precondition_violation() {
    let cage = sheet(1.0, 1.0, [1, 1]);
    let [a, b, c] = [1, 2, 3].map(|n| cage.vertex_by_number(n).expect("a vertex"));
    let mut builder = CageBuilder::new(&cage);
    builder.merge_vertices(&BTreeMap::from([(a, b), (b, c)]));
}

#[test]
fn a_vertex_with_two_edges_inside_the_surface_goes_and_its_edges_become_one() {
    let cube = apply(&Cage::new(), CageOp::Box(box_parameters([1.0, 1.0, 1.0], [1, 1, 1]))).cage;
    let (edge, _) = cube.edges().next().expect("an edge");
    let [a, b] = cube.edge(edge).vertices();
    let (cut, m) = insert_vertex_on_edge(&cube, edge);
    assert_eq!(counts(&cut), (9, 13, 6));
    let (am, mb) = (edge_between(&cut, a, m), edge_between(&cut, m, b));
    // The edge with the smaller number stays; both are tagged and the sharper tag stays on it.
    let mut builder = CageBuilder::new(&cut);
    builder.set_sharpness(am, Sharpness::Semi(1.0));
    builder.set_sharpness(mb, Sharpness::Crease);
    let tagged = builder.finish().cage;
    let mut builder = CageBuilder::new(&tagged);
    assert_eq!(builder.remove_two_valent_vertices(), vec![m]);
    let cage = builder.finish().cage;
    assert_eq!(cage.check(), Ok(()));
    assert_eq!(counts(&cage), (8, 12, 6));
    let kept = if tagged.edge(am).number() < tagged.edge(mb).number() {
        am
    } else {
        mb
    };
    assert_eq!(cage.edge(kept).sharpness(), Sharpness::Crease);
    assert_eq!(cage.edge(kept).number(), tagged.edge(kept).number());
    let mut ends = cage.edge(kept).vertices();
    ends.sort();
    let mut expected = [a, b];
    expected.sort();
    assert_eq!(ends, expected);
    assert!(
        cage.faces().all(|(_, f)| f.corners().len() == 4),
        "the pentagons are quads again"
    );
}

#[test]
fn neighbouring_two_edged_vertices_go_one_round_after_the_other() {
    let cube = apply(&Cage::new(), CageOp::Box(box_parameters([1.0, 2.0, 3.0], [1, 1, 1]))).cage;
    let (edge, _) = cube.edges().next().expect("an edge");
    let (once, first) = insert_vertex_on_edge(&cube, edge);
    let new_edge = once
        .edges()
        .map(|(id, _)| id)
        .find(|&id| once.edge(id).vertices().contains(&first))
        .expect("an edge at the new vertex");
    let (twice, second) = insert_vertex_on_edge(&once, new_edge);
    assert_eq!(counts(&twice), (10, 14, 6));
    let mut builder = CageBuilder::new(&twice);
    assert_eq!(builder.remove_two_valent_vertices(), vec![first, second]);
    let cage = builder.finish().cage;
    assert_eq!(cage.check(), Ok(()));
    assert_eq!(counts(&cage), (8, 12, 6));
}

#[test]
fn a_vertex_on_the_boundary_or_with_more_edges_stays() {
    for cage in [grid(2, 2, |_, _| 0.0), tetrahedron()] {
        let mut builder = CageBuilder::new(&cage);
        assert!(builder.remove_two_valent_vertices().is_empty());
        assert_eq!(snapshot(&builder.finish().cage), snapshot(&cage));
    }
}
