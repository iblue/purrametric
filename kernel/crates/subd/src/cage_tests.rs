//! Tests of the cage: the builder, the numbers and names, the index, the kinds of vertices and the check.

use std::sync::Arc;

use pm_arena::SmallList;
use pm_naming::{Name, Token};
use pm_numerics::Vec3;

use crate::test_support::{cube, grid, grid_edge, grid_vertex, tagged};
use crate::{
    Cage, CageBuilder, CageError, CageVertexId, EdgeIndex, Element, ElementKind, FACE_SIDES_MAX, FaceIndex, Invariant,
    Sharpness, VALENCE_MAX, VertexIndex, VertexKind,
};

/// A triangle with the vertices at (0,0,0), (1,0,0), (0,1,0).
fn triangle() -> (Cage, [CageVertexId; 3]) {
    let mut builder = CageBuilder::new(&Cage::new());
    let ids = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    builder.add_face(&ids);
    (builder.finish().cage, ids)
}

#[test]
fn the_builder_gives_numbers_in_the_order_of_creation_and_keeps_them() {
    let (cage, [a, b, c]) = triangle();
    assert_eq!(
        [a, b, c].map(|v| cage.vertex(v).number()),
        [1, 2, 3],
        "numbers start at the first number of the names"
    );
    // The edges are created in the order of the sides: a to b, b to c, c to a.
    let edges: Vec<_> = cage.edges().map(|(_, e)| (e.number(), e.vertices())).collect();
    assert_eq!(edges, vec![(1, [a, b]), (2, [b, c]), (3, [c, a])]);
    assert_eq!(cage.faces().map(|(_, f)| f.number()).collect::<Vec<_>>(), vec![1]);
    assert_eq!(cage.vertex_by_number(2), Some(b));
    assert_eq!(cage.vertex_by_number(4), None);
    assert_eq!(cage.edge_by_number(3).map(|e| cage.edge(e).vertices()), Some([c, a]));
    assert_eq!(
        cage.face_by_number(1).map(|f| cage.face(f).corners().to_vec()),
        Some(vec![a, b, c])
    );
    assert_eq!(
        [ElementKind::Vertex, ElementKind::Edge, ElementKind::Face].map(|k| cage.next_number(k)),
        [4, 4, 2]
    );
}

#[test]
fn a_removed_number_is_never_given_again() {
    let (cage, [a, b, c]) = triangle();
    let face = cage.face_by_number(1).expect("the face");
    let mut builder = CageBuilder::new(&cage);
    builder.remove_face(face);
    let built = builder.finish();
    // The face went, and with it the edges and vertices that were left without one.
    assert_eq!(
        (
            built.cage.vertex_count(),
            built.cage.edge_count(),
            built.cage.face_count()
        ),
        (0, 0, 0)
    );
    assert!(built.cage.is_empty());
    assert_eq!(built.cage.vertex_by_number(1), None);
    assert_eq!(built.cage.face_by_number(1), None);
    let mut builder = CageBuilder::new(&built.cage);
    let d = builder.add_vertex(Vec3::ZERO);
    assert_eq!(
        builder.cage().vertex(d).number(),
        4,
        "the numbers of a, b and c are used up"
    );
    // The input cage is untouched.
    assert_eq!(cage.vertex(a).number(), 1);
    assert_eq!(cage.vertex(b).number(), 2);
    assert_eq!(cage.vertex(c).number(), 3);
}

#[test]
fn faces_that_share_a_side_share_its_edge() {
    let cage = grid(2, 1, |_, _| 0.0);
    // 6 vertices, 7 edges: the shared side is one edge.
    assert_eq!((cage.vertex_count(), cage.edge_count(), cage.face_count()), (6, 7, 2));
    assert!(cage.check().is_ok());
}

#[test]
fn the_edges_and_vertices_a_removed_face_leaves_go_with_it_and_the_shared_ones_stay() {
    let cage = grid(2, 1, |_, _| 0.0);
    let face = cage.face_by_number(1).expect("the first face");
    let mut builder = CageBuilder::new(&cage);
    builder.remove_face(face);
    let cage = builder.finish().cage;
    assert_eq!((cage.vertex_count(), cage.edge_count(), cage.face_count()), (4, 4, 1));
    assert!(cage.check().is_ok());
    // The vertices and edges of the removed face that the other face does not use are gone for good.
    assert_eq!(cage.vertex_by_number(1), None);
    assert!(cage.vertex_by_number(2).is_some());
}

#[test]
fn a_replaced_face_keeps_its_number_and_handle() {
    let cage = grid(2, 1, |_, _| 0.0);
    let nx = 2;
    let face = cage.face_by_number(1).expect("the first face");
    let [a, b, c, d] = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(i, j)| grid_vertex(&cage, nx, i, j));
    let mut builder = CageBuilder::new(&cage);
    // The face loses the corner (0, 1), which is left without an edge.
    builder.replace_face(face, &[a, b, c]);
    let built = builder.finish();
    assert_eq!(built.cage.face(face).number(), 1);
    assert_eq!(built.cage.face(face).corners(), &[a, b, c]);
    assert_eq!(built.cage.try_vertex(d), None);
    // The side from c to a is new, the side from c to d is gone with d.
    assert_eq!(built.created.edges.len(), 1);
    assert!(built.cage.check().is_ok());
}

#[test]
fn the_builder_reports_what_it_created_and_not_what_it_removed_again() {
    let cage = grid(2, 1, |_, _| 0.0);
    let mut builder = CageBuilder::new(&cage);
    let new = builder.add_vertex(Vec3::new(5.0, 5.0, 5.0));
    let other = builder.add_vertex(Vec3::new(6.0, 5.0, 5.0));
    let third = builder.add_vertex(Vec3::new(5.0, 6.0, 5.0));
    let face = builder.add_face(&[new, other, third]);
    builder.remove_face(face);
    let built = builder.finish();
    assert!(
        built.created.is_empty(),
        "everything the builder made was removed again"
    );
    assert_eq!(built.cage.vertex_count(), cage.vertex_count());
}

#[test]
fn a_copy_is_a_component_of_its_own_with_the_tags_and_the_shift_of_its_source() {
    let plain = grid(2, 2, |_, _| 0.0);
    let creased = tagged(&plain, 2, &[((0, 0), (1, 0))], Sharpness::Crease);
    let creased = tagged(&creased, 2, &[((1, 1), (2, 1))], Sharpness::Semi(1.5));
    let mut builder = CageBuilder::new(&creased);
    builder.set_corner(grid_vertex(&creased, 2, 1, 1), true);
    builder.set_frozen(grid_vertex(&creased, 2, 0, 0), true);
    let source = builder.finish().cage;
    let offset = Vec3::new(10.0, 0.0, 0.0);
    let mut builder = CageBuilder::new(&source);
    let copies = builder.add_copy(&source, offset);
    let cage = builder.finish().cage;
    assert!(cage.check().is_ok());
    assert_eq!(cage.vertex_count(), 2 * source.vertex_count());
    assert_eq!(cage.edge_count(), 2 * source.edge_count());
    assert_eq!(cage.face_count(), 2 * source.face_count());
    assert_eq!(cage.topology().component_count(), 2, "no vertex is shared");
    assert_eq!(copies.len(), source.vertex_count());
    for ((_, vertex), &copy) in source.vertices().zip(&copies) {
        let copied = cage.vertex(copy);
        assert_eq!(copied.position(), vertex.position() + offset);
        assert_eq!(
            (copied.is_corner(), copied.is_frozen()),
            (vertex.is_corner(), vertex.is_frozen())
        );
    }
    // Every edge of the source has its copy between the copies of its ends, with the same sharpness.
    let index: std::collections::BTreeMap<_, _> = source
        .vertices()
        .map(|(id, _)| id)
        .zip(copies.iter().copied())
        .collect();
    let mut builder = CageBuilder::new(&cage);
    for (_, edge) in source.edges() {
        let [a, b] = edge.vertices();
        let copy = builder.edge_between(index[&a], index[&b]).expect("a copy of the edge");
        assert_eq!(cage.edge(copy).sharpness(), edge.sharpness());
    }
}

#[test]
fn edge_between_finds_an_edge_in_either_order() {
    let (cage, [a, b, c]) = triangle();
    let mut builder = CageBuilder::new(&cage);
    let ab = builder.edge_between(a, b).expect("the side a b");
    assert_eq!(builder.edge_between(b, a), Some(ab));
    assert_eq!(builder.edge_between(a, c).map(|e| cage.edge(e).number()), Some(3));
    let d = builder.add_vertex(Vec3::Z);
    assert_eq!(builder.edge_between(a, d), None);
}

#[test]
fn tags_change_without_touching_the_topology() {
    let cage = grid(2, 2, |_, _| 0.0);
    let topology = Arc::clone(cage.topology());
    let nx = 2;
    let vertex = grid_vertex(&cage, nx, 1, 1);
    let edge = grid_edge(&cage, nx, (1, 1), (2, 1));
    let mut builder = CageBuilder::new(&cage);
    builder.set_position(vertex, Vec3::new(1.0, 1.0, 3.0));
    builder.set_corner(vertex, true);
    builder.set_frozen(vertex, true);
    builder.set_sharpness(edge, Sharpness::Semi(1.5));
    let changed = builder.finish().cage;
    assert_eq!(changed.vertex(vertex).position(), Vec3::new(1.0, 1.0, 3.0));
    assert!(changed.vertex(vertex).is_corner() && changed.vertex(vertex).is_frozen());
    assert_eq!(changed.edge(edge).sharpness(), Sharpness::Semi(1.5));
    // The cage that was changed keeps its tags: the builder worked on a copy.
    assert!(!cage.vertex(vertex).is_corner());
    assert_eq!(cage.edge(edge).sharpness(), Sharpness::Smooth);
    // The index of the topology is the same one, not a rebuilt equal one.
    assert!(Arc::ptr_eq(&topology, changed.topology()));
}

#[test]
fn a_change_of_the_elements_builds_a_new_index() {
    let cage = grid(1, 1, |_, _| 0.0);
    let topology = Arc::clone(cage.topology());
    let mut builder = CageBuilder::new(&cage);
    let corners: Vec<_> = (0..3)
        .map(|k| builder.add_vertex(Vec3::new(3.0 + f64::from(k), 0.0, 0.0)))
        .collect();
    builder.add_face(&corners);
    let bigger = builder.finish().cage;
    assert!(!Arc::ptr_eq(&topology, bigger.topology()));
    assert_eq!(bigger.topology().face_count(), 2);
}

#[test]
#[should_panic(expected = "the sharpness")]
fn a_tag_outside_its_range_is_refused_by_the_builder() {
    let cage = grid(1, 1, |_, _| 0.0);
    let edge = grid_edge(&cage, 1, (0, 0), (1, 0));
    CageBuilder::new(&cage).set_sharpness(edge, Sharpness::Semi(9.0));
}

#[test]
#[should_panic(expected = "a face has 3 to")]
fn a_face_of_two_corners_is_refused_by_the_builder() {
    let (cage, [a, b, _]) = triangle();
    CageBuilder::new(&cage).add_face(&[a, b]);
}

#[test]
fn the_name_of_an_element_is_numbered_inside_its_feature() {
    let (cage, [a, ..]) = triangle();
    let feature = Name::numbered(None, Token::Subd, 4);
    let edge = cage.edge_by_number(2).expect("the second edge");
    let face = cage.face_by_number(1).expect("the face");
    assert_eq!(
        cage.name_of(&feature, Element::Vertex(a)),
        Name::numbered(Some(feature.clone()), Token::CageVertex, 1)
    );
    assert_eq!(
        cage.name_of(&feature, Element::Edge(edge)),
        Name::numbered(Some(feature.clone()), Token::CageEdge, 2)
    );
    assert_eq!(
        cage.name_of(&feature, Element::Face(face)),
        Name::numbered(Some(feature.clone()), Token::CageFace, 1)
    );
    assert_eq!(Element::Face(face).kind(), ElementKind::Face);
}

#[test]
fn a_cube_has_the_counts_of_a_cube_and_one_closed_component() {
    let cage = cube();
    let topology = cage.topology();
    assert_eq!(
        (topology.vertex_count(), topology.edge_count(), topology.face_count()),
        (8, 12, 6)
    );
    assert_eq!(topology.half_edge_count(), 24);
    assert_eq!((topology.component_count(), topology.is_component_closed(0)), (1, true));
    for v in 0..8 {
        let v = VertexIndex::from_at(v);
        assert_eq!(topology.valence(v), 3);
        assert!(!topology.is_boundary_vertex(v));
        assert_eq!(topology.fan(v).count(), 3);
    }
    for e in 0..12 {
        assert!(!topology.is_boundary_edge(EdgeIndex::from_at(e)));
    }
}

#[test]
fn the_half_edges_of_the_index_are_consistent() {
    for cage in [cube(), grid(3, 2, |i, j| (i * j) as f64)] {
        let t = cage.topology();
        for h in (0..t.half_edge_count()).map(crate::HalfEdgeIndex::from_at) {
            assert_eq!(t.prev(t.next(h)), h);
            assert_eq!(t.face(t.next(h)), t.face(h));
            assert_eq!(t.origin(t.next(h)), t.target(h));
            if let Some(twin) = t.twin(h) {
                assert_eq!(t.twin(twin), Some(h));
                assert_eq!((t.origin(twin), t.target(twin)), (t.target(h), t.origin(h)));
                assert_eq!(t.edge(twin), t.edge(h));
                assert_ne!(t.face(twin), t.face(h));
            }
        }
        for f in (0..t.face_count()).map(FaceIndex::from_at) {
            let corners: Vec<_> = t.face_vertices(f).collect();
            assert_eq!(corners.len(), t.face_sides(f));
            assert_eq!(corners.len(), t.face_half_edges(f).len());
            let id = t.face_id(f);
            let expected: Vec<_> = cage.face(id).corners().iter().map(|&c| t.vertex_index(c)).collect();
            assert_eq!(corners.iter().map(|&c| Some(c)).collect::<Vec<_>>(), expected);
        }
        for e in (0..t.edge_count()).map(EdgeIndex::from_at) {
            let [a, b] = t.edge_ends(e);
            let stored = cage.edge(t.edge_id(e)).vertices();
            let mut ends = [t.vertex_id(a), t.vertex_id(b)];
            ends.sort();
            let mut expected = stored;
            expected.sort();
            assert_eq!(ends, expected);
            assert_eq!(t.edge_index(t.edge_id(e)), Some(e));
        }
        // Every vertex sees all its faces exactly once.
        let sides: usize = (0..t.face_count()).map(|f| t.face_sides(FaceIndex::from_at(f))).sum();
        let seen: usize = (0..t.vertex_count())
            .map(|v| t.fan(VertexIndex::from_at(v)).count())
            .sum();
        assert_eq!(sides, seen);
    }
}

#[test]
fn a_grid_has_an_open_fan_at_its_boundary() {
    let cage = grid(2, 2, |_, _| 0.0);
    let t = cage.topology();
    let at = |i, j| t.vertex_index(grid_vertex(&cage, 2, i, j)).expect("a vertex");
    assert!(!t.is_boundary_vertex(at(1, 1)));
    assert_eq!((t.fan(at(1, 1)).count(), t.valence(at(1, 1))), (4, 4));
    // The middle of a side: two faces, three edges. The corner: one face, two edges.
    assert!(t.is_boundary_vertex(at(1, 0)));
    assert_eq!((t.fan(at(1, 0)).count(), t.valence(at(1, 0))), (2, 3));
    assert!(t.is_boundary_vertex(at(0, 0)));
    assert_eq!((t.fan(at(0, 0)).count(), t.valence(at(0, 0))), (1, 2));
    // The open fan starts at the half-edge without twin.
    assert_eq!(t.twin(t.outgoing(at(1, 0))), None);
    let inner = t.edge_index(grid_edge(&cage, 2, (1, 0), (1, 1))).expect("an edge");
    assert!(t.edge_faces(inner).1.is_some());
}

#[test]
fn the_index_numbers_the_components_by_their_first_face() {
    let mut cage = grid(1, 1, |_, _| 0.0);
    let second = cube();
    // The second component: the cube's faces added as faces of the grid cage.
    let mut builder = CageBuilder::new(&cage);
    let ids: Vec<_> = second
        .vertices()
        .map(|(_, v)| builder.add_vertex(v.position()))
        .collect();
    for (_, face) in second.faces() {
        let corners: Vec<_> = face
            .corners()
            .iter()
            .map(|&c| ids[second.topology().vertex_index(c).expect("a vertex").at()])
            .collect();
        builder.add_face(&corners);
    }
    cage = builder.finish().cage;
    assert!(cage.check().is_ok());
    let t = cage.topology();
    assert_eq!(t.component_count(), 2);
    assert!(!t.is_component_closed(0));
    assert!(t.is_component_closed(1));
    assert_eq!(t.component_of(FaceIndex::from_at(0)), 0);
    assert_eq!(t.component_of(FaceIndex::from_at(6)), 1);
}

// The rows of the table of the kinds of vertices.

fn kind(cage: &Cage, nx: usize, i: usize, j: usize) -> VertexKind {
    let index = cage
        .topology()
        .vertex_index(grid_vertex(cage, nx, i, j))
        .expect("a vertex");
    cage.vertex_kind(index)
}

#[test]
fn a_vertex_without_sharp_edges_is_smooth() {
    let cage = grid(2, 2, |_, _| 0.0);
    assert_eq!(kind(&cage, 2, 1, 1), VertexKind::Smooth);
    // A semi-sharp edge is not sharp for the kind.
    let semi = tagged(&cage, 2, &[((1, 1), (2, 1))], Sharpness::Semi(2.0));
    assert_eq!(kind(&semi, 2, 1, 1), VertexKind::Smooth);
}

#[test]
fn one_sharp_edge_makes_a_dart() {
    let cage = tagged(&grid(2, 2, |_, _| 0.0), 2, &[((1, 1), (2, 1))], Sharpness::Crease);
    assert_eq!(kind(&cage, 2, 1, 1), VertexKind::Dart);
    // The far end of the edge lies on the boundary, where two boundary edges and the crease meet.
    assert_eq!(kind(&cage, 2, 2, 1), VertexKind::Corner);
}

#[test]
fn two_sharp_edges_in_a_line_make_a_crease() {
    let cage = tagged(
        &grid(2, 2, |_, _| 0.0),
        2,
        &[((0, 1), (1, 1)), ((1, 1), (2, 1))],
        Sharpness::Crease,
    );
    assert_eq!(kind(&cage, 2, 1, 1), VertexKind::Crease);
    let sectors = cage.sectors(
        cage.topology()
            .vertex_index(grid_vertex(&cage, 2, 1, 1))
            .expect("a vertex"),
    );
    assert_eq!(
        sectors.iter().map(|s| (s.faces.len(), s.closed)).collect::<Vec<_>>(),
        vec![(2, false), (2, false)]
    );
    assert!(sectors.iter().all(|s| s.spokes.len() == 3));
}

#[test]
fn two_sharp_edges_around_a_single_face_make_an_automatic_corner() {
    // The crease turns at the vertex with a sector of one face and one of three.
    let cage = tagged(
        &grid(2, 2, |_, _| 0.0),
        2,
        &[((1, 1), (2, 1)), ((1, 1), (1, 2))],
        Sharpness::Crease,
    );
    assert_eq!(kind(&cage, 2, 1, 1), VertexKind::AutomaticCorner);
    assert!(VertexKind::AutomaticCorner.is_corner());
    let sectors = cage.sectors(
        cage.topology()
            .vertex_index(grid_vertex(&cage, 2, 1, 1))
            .expect("a vertex"),
    );
    let mut counts: Vec<_> = sectors.iter().map(|s| s.faces.len()).collect();
    counts.sort();
    assert_eq!(counts, vec![1, 3]);
}

#[test]
fn three_sharp_edges_make_a_corner() {
    let cage = tagged(
        &grid(2, 2, |_, _| 0.0),
        2,
        &[((1, 1), (2, 1)), ((1, 1), (1, 2)), ((1, 1), (0, 1))],
        Sharpness::Crease,
    );
    assert_eq!(kind(&cage, 2, 1, 1), VertexKind::Corner);
    assert!(!VertexKind::Crease.is_corner());
}

#[test]
fn a_corner_tag_makes_a_corner_whatever_the_edges() {
    let cage = grid(2, 2, |_, _| 0.0);
    let mut builder = CageBuilder::new(&cage);
    builder.set_corner(grid_vertex(&cage, 2, 1, 1), true);
    builder.set_corner(grid_vertex(&cage, 2, 1, 0), true);
    let cage = builder.finish().cage;
    assert_eq!(kind(&cage, 2, 1, 1), VertexKind::Corner);
    assert_eq!(kind(&cage, 2, 1, 0), VertexKind::Corner);
    // With one sharp edge beside the tag the kind is a corner as well.
    let with_edge = tagged(&cage, 2, &[((1, 1), (2, 1))], Sharpness::Crease);
    assert_eq!(kind(&with_edge, 2, 1, 1), VertexKind::Corner);
}

#[test]
fn a_boundary_vertex_is_a_crease_vertex_or_a_corner_by_the_number_of_its_faces() {
    let cage = grid(2, 2, |_, _| 0.0);
    // Two faces: the boundary runs through smoothly.
    assert_eq!(kind(&cage, 2, 1, 0), VertexKind::Crease);
    // One face: the boundary turns around a single face.
    assert_eq!(kind(&cage, 2, 0, 0), VertexKind::AutomaticCorner);
    assert_eq!(kind(&cage, 2, 2, 2), VertexKind::AutomaticCorner);
    let sectors = cage.sectors(
        cage.topology()
            .vertex_index(grid_vertex(&cage, 2, 1, 0))
            .expect("a vertex"),
    );
    assert_eq!(sectors.len(), 1, "the outside is no sector");
    assert_eq!(
        (sectors[0].faces.len(), sectors[0].spokes.len(), sectors[0].closed),
        (2, 3, false)
    );
}

#[test]
fn the_sectors_of_a_vertex_with_at_most_one_sharp_edge_are_all_its_faces() {
    let cage = tagged(&grid(2, 2, |_, _| 0.0), 2, &[((1, 1), (2, 1))], Sharpness::Crease);
    let vertex = cage
        .topology()
        .vertex_index(grid_vertex(&cage, 2, 1, 1))
        .expect("a vertex");
    let sectors = cage.sectors(vertex);
    assert_eq!(sectors.len(), 1);
    assert!(sectors[0].closed);
    assert_eq!(sectors[0].faces.len(), 4);
    // The sector of a dart starts at its sharp edge.
    let sharp = cage
        .topology()
        .edge_index(grid_edge(&cage, 2, (1, 1), (2, 1)))
        .expect("an edge");
    assert_eq!(sectors[0].spokes[0], sharp);
    assert!(cage.is_sharp_edge(sharp));
    let smooth = cage
        .topology()
        .edge_index(grid_edge(&cage, 2, (1, 1), (0, 1)))
        .expect("an edge");
    assert!(!cage.is_sharp_edge(smooth));
    // The faces of a sector are in the order around the vertex, each between two spokes.
    let t = cage.topology();
    for k in 0..4 {
        let face = sectors[0].faces[k];
        let (a, b) = (sectors[0].spokes[k], sectors[0].spokes[(k + 1) % 4]);
        let around: Vec<_> = t.face_half_edges(face).map(|h| t.edge(h)).collect();
        assert!(around.contains(&a) && around.contains(&b));
    }
}

#[test]
fn four_sharp_edges_cut_the_faces_around_a_vertex_into_four_sectors() {
    let cage = tagged(
        &grid(2, 2, |_, _| 0.0),
        2,
        &[((1, 1), (2, 1)), ((1, 1), (1, 2)), ((1, 1), (0, 1)), ((1, 1), (1, 0))],
        Sharpness::Crease,
    );
    let vertex = cage
        .topology()
        .vertex_index(grid_vertex(&cage, 2, 1, 1))
        .expect("a vertex");
    let sectors = cage.sectors(vertex);
    assert_eq!(
        sectors.iter().map(|s| s.faces.len()).collect::<Vec<_>>(),
        vec![1, 1, 1, 1]
    );
    assert_eq!(kind(&cage, 2, 1, 1), VertexKind::Corner);
}

// The check of every invariant.

/// A cage with one triangle and the ids of what it holds.
fn single() -> (Cage, [CageVertexId; 3]) {
    triangle()
}

#[test]
fn a_valid_cage_passes_the_check() {
    for cage in [Cage::new(), single().0, cube(), grid(3, 3, |i, j| (i + j) as f64)] {
        assert_eq!(cage.check(), Ok(()));
    }
}

#[test]
fn a_face_of_two_corners_is_found() {
    let (mut cage, [a, b, _]) = single();
    let face = cage.face_by_number(1).expect("the face");
    cage.faces.get_mut(face).corners = SmallList::from_slice(&[a, b]);
    cage.invalidate_topology();
    assert_eq!(cage.check(), Err(CageError::FaceTooFewCorners(face)));
}

#[test]
fn a_face_of_too_many_corners_is_found() {
    let (mut cage, [a, ..]) = single();
    let face = cage.face_by_number(1).expect("the face");
    cage.faces.get_mut(face).corners = SmallList::from_slice(&[a; FACE_SIDES_MAX + 1]);
    cage.invalidate_topology();
    assert_eq!(cage.check(), Err(CageError::FaceTooManyCorners(face)));
}

#[test]
fn a_face_that_visits_a_vertex_twice_is_found() {
    let (mut cage, [a, b, _]) = single();
    let face = cage.face_by_number(1).expect("the face");
    cage.faces.get_mut(face).corners = SmallList::from_slice(&[a, b, a]);
    cage.invalidate_topology();
    assert_eq!(cage.check(), Err(CageError::FaceRepeatsVertex { face, vertex: a }));
}

#[test]
fn a_corner_that_is_no_vertex_is_found() {
    let (mut cage, [a, b, _]) = single();
    let face = cage.face_by_number(1).expect("the face");
    let mut builder = CageBuilder::new(&cage);
    let gone = builder.add_vertex(Vec3::Z);
    cage = builder.finish().cage;
    cage.vertices.remove(gone);
    cage.faces.get_mut(face).corners = SmallList::from_slice(&[a, b, gone]);
    cage.invalidate_topology();
    assert_eq!(cage.check(), Err(CageError::FaceVertexMissing { face, vertex: gone }));
}

#[test]
fn a_side_without_an_edge_is_found() {
    let (mut cage, [a, b, c]) = single();
    let face = cage.face_by_number(1).expect("the face");
    let ca = CageBuilder::new(&cage).edge_between(c, a).expect("the side c a");
    cage.edges.remove(ca);
    cage.invalidate_topology();
    assert_eq!(cage.check(), Err(CageError::FaceSideWithoutEdge { face, side: 2 }));
    let _ = b;
}

#[test]
fn an_edge_with_one_end_twice_is_found() {
    let (mut cage, [a, ..]) = single();
    let edge = cage.edge_by_number(1).expect("an edge");
    cage.edges.get_mut(edge).vertices = [a, a];
    cage.invalidate_topology();
    assert_eq!(cage.check(), Err(CageError::EdgeEndsEqual(edge)));
}

#[test]
fn an_edge_to_a_missing_vertex_is_found() {
    let (mut cage, [_, b, _]) = single();
    let edge = cage.edge_by_number(1).expect("an edge");
    cage.vertices.remove(b);
    cage.invalidate_topology();
    assert_eq!(cage.check(), Err(CageError::EdgeVertexMissing { edge, vertex: b }));
}

#[test]
fn two_edges_between_the_same_vertices_are_found() {
    let (mut cage, [a, b, _]) = single();
    let first = cage.edge_by_number(1).expect("the edge a b");
    let number = cage.numbers.counters.next(Token::CageEdge);
    let second = cage.edges.insert(crate::CageEdge {
        number,
        vertices: [b, a],
        sharpness: Sharpness::Smooth,
    });
    cage.invalidate_topology();
    assert_eq!(
        cage.check(),
        Err(CageError::DuplicateEdge {
            edge: second,
            other: first
        })
    );
}

#[test]
fn an_edge_without_a_face_is_found() {
    let cage = grid(1, 1, |_, _| 0.0);
    let mut builder = CageBuilder::new(&cage);
    let [a, _, c, _] = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(i, j)| grid_vertex(&cage, 1, i, j));
    // A diagonal that no face has as a side: a face through it is added and removed again, leaving the edge.
    let extra = builder.add_vertex(Vec3::new(2.0, 2.0, 0.0));
    let face = builder.add_face(&[a, c, extra]);
    let mut broken = builder.finish().cage;
    broken.faces.remove(face);
    broken.invalidate_topology();
    let diagonal = CageBuilder::new(&broken).edge_between(a, c).expect("the diagonal");
    assert_eq!(broken.check(), Err(CageError::EdgeWithoutFaces(diagonal)));
}

#[test]
fn an_edge_with_three_faces_is_found() {
    let (cage, [a, b, c]) = single();
    let mut builder = CageBuilder::new(&cage);
    let d = builder.add_vertex(Vec3::Z);
    let e = builder.add_vertex(Vec3::new(0.0, 0.0, 2.0));
    builder.add_face(&[b, a, d]);
    builder.add_face(&[b, a, e]);
    let cage = builder.finish().cage;
    let edge = CageBuilder::new(&cage).edge_between(a, b).expect("the shared edge");
    assert_eq!(cage.check(), Err(CageError::EdgeTooManyFaces(edge)));
    let _ = c;
}

#[test]
fn two_faces_that_run_through_an_edge_the_same_way_are_found() {
    let (cage, [a, b, c]) = single();
    let mut builder = CageBuilder::new(&cage);
    let d = builder.add_vertex(Vec3::Z);
    builder.add_face(&[a, b, d]);
    let cage = builder.finish().cage;
    let edge = CageBuilder::new(&cage).edge_between(a, b).expect("the shared edge");
    assert_eq!(cage.check(), Err(CageError::EdgeNotOriented(edge)));
    let _ = c;
}

#[test]
fn a_vertex_without_an_edge_is_found() {
    let (cage, _) = single();
    let mut builder = CageBuilder::new(&cage);
    let lonely = builder.add_vertex(Vec3::new(9.0, 9.0, 9.0));
    let cage = builder.finish().cage;
    assert_eq!(cage.check(), Err(CageError::VertexIsolated(lonely)));
}

#[test]
fn a_vertex_whose_faces_are_not_one_fan_is_found() {
    // Two triangles that meet at a single vertex, a bow tie.
    let (cage, [a, ..]) = single();
    let mut builder = CageBuilder::new(&cage);
    let p = builder.add_vertex(Vec3::new(-1.0, 0.0, 0.0));
    let q = builder.add_vertex(Vec3::new(-1.0, -1.0, 0.0));
    builder.add_face(&[a, p, q]);
    let cage = builder.finish().cage;
    assert_eq!(cage.check(), Err(CageError::VertexNotAFan(a)));
}

#[test]
fn a_closed_fan_and_an_open_one_at_one_vertex_are_not_one_fan() {
    // The centre of a wheel of three triangles (closed) with a fourth face that also has the centre.
    let mut builder = CageBuilder::new(&Cage::new());
    let centre = builder.add_vertex(Vec3::ZERO);
    let rim: Vec<_> = [(1.0, 0.0), (-0.5, 0.8), (-0.5, -0.8)]
        .map(|(x, y)| builder.add_vertex(Vec3::new(x, y, 0.0)))
        .to_vec();
    for k in 0..3 {
        builder.add_face(&[centre, rim[k], rim[(k + 1) % 3]]);
    }
    let p = builder.add_vertex(Vec3::new(0.0, 0.0, 5.0));
    let q = builder.add_vertex(Vec3::new(1.0, 0.0, 5.0));
    builder.add_face(&[centre, p, q]);
    let cage = builder.finish().cage;
    assert_eq!(cage.check(), Err(CageError::VertexNotAFan(centre)));
}

#[test]
fn a_vertex_with_too_many_edges_is_found() {
    let mut builder = CageBuilder::new(&Cage::new());
    let centre = builder.add_vertex(Vec3::ZERO);
    let n = VALENCE_MAX + 1;
    let rim: Vec<_> = (0..n)
        .map(|k| {
            let angle = std::f64::consts::TAU * k as f64 / n as f64;
            builder.add_vertex(Vec3::new(pm_numerics::cos(angle), pm_numerics::sin(angle), 0.0))
        })
        .collect();
    for k in 0..n {
        builder.add_face(&[centre, rim[k], rim[(k + 1) % n]]);
    }
    let cage = builder.finish().cage;
    assert_eq!(cage.check(), Err(CageError::ValenceTooHigh(centre)));
    // One edge fewer is fine.
    let mut builder = CageBuilder::new(&Cage::new());
    let centre = builder.add_vertex(Vec3::ZERO);
    let n = VALENCE_MAX;
    let rim: Vec<_> = (0..n)
        .map(|k| {
            let angle = std::f64::consts::TAU * k as f64 / n as f64;
            builder.add_vertex(Vec3::new(pm_numerics::cos(angle), pm_numerics::sin(angle), 0.0))
        })
        .collect();
    for k in 0..n {
        builder.add_face(&[centre, rim[k], rim[(k + 1) % n]]);
    }
    assert_eq!(builder.finish().cage.check(), Ok(()));
}

#[test]
fn a_position_that_is_not_finite_or_outside_the_model_is_found() {
    let (cage, [a, b, _]) = single();
    for (position, error) in [
        (Vec3::new(f64::NAN, 0.0, 0.0), CageError::PositionNotFinite(a)),
        (Vec3::new(0.0, f64::INFINITY, 0.0), CageError::PositionNotFinite(a)),
        (Vec3::new(0.0, 0.0, 1e9), CageError::PositionOutsideModel(a)),
    ] {
        let mut builder = CageBuilder::new(&cage);
        builder.set_position(a, position);
        assert_eq!(builder.finish().cage.check(), Err(error));
    }
    // The edge of the model space is inside it.
    let mut builder = CageBuilder::new(&cage);
    builder.set_position(b, Vec3::new(pm_numerics::MODEL_EXTENT, 0.0, 0.0));
    assert_eq!(builder.finish().cage.check(), Ok(()));
}

#[test]
fn a_semi_sharp_tag_outside_its_range_is_found() {
    let (mut cage, _) = single();
    let edge = cage.edge_by_number(2).expect("an edge");
    cage.edges.get_mut(edge).sharpness = Sharpness::Semi(5.0);
    assert_eq!(cage.check(), Err(CageError::SharpnessOutOfRange(edge)));
}

#[test]
fn every_violation_names_its_invariant() {
    let (cage, [a, ..]) = single();
    let face = cage.face_by_number(1).expect("the face");
    let edge = cage.edge_by_number(1).expect("an edge");
    let expected = [
        (CageError::FaceTooFewCorners(face), Some(Invariant::Shape)),
        (CageError::FaceTooManyCorners(face), Some(Invariant::Shape)),
        (CageError::FaceRepeatsVertex { face, vertex: a }, Some(Invariant::Shape)),
        (CageError::FaceVertexMissing { face, vertex: a }, Some(Invariant::Shape)),
        (CageError::FaceSideWithoutEdge { face, side: 0 }, Some(Invariant::Shape)),
        (CageError::EdgeEndsEqual(edge), Some(Invariant::Shape)),
        (CageError::EdgeVertexMissing { edge, vertex: a }, Some(Invariant::Shape)),
        (CageError::DuplicateEdge { edge, other: edge }, Some(Invariant::Shape)),
        (CageError::EdgeWithoutFaces(edge), Some(Invariant::Manifold)),
        (CageError::EdgeTooManyFaces(edge), Some(Invariant::Manifold)),
        (CageError::VertexIsolated(a), Some(Invariant::Manifold)),
        (CageError::VertexNotAFan(a), Some(Invariant::Manifold)),
        (CageError::EdgeNotOriented(edge), Some(Invariant::Oriented)),
        (CageError::ValenceTooHigh(a), Some(Invariant::Valence)),
        (CageError::PositionNotFinite(a), Some(Invariant::Position)),
        (CageError::PositionOutsideModel(a), Some(Invariant::Position)),
        (CageError::SharpnessOutOfRange(edge), Some(Invariant::Tags)),
        (CageError::Frozen(a), None),
        (CageError::SizeNotPositive(crate::Parameter::Length), None),
        (CageError::CountOutOfRange(crate::Parameter::LengthFaces), None),
    ];
    for (error, invariant) in expected {
        assert_eq!(error.invariant(), invariant, "{error:?}");
    }
}

#[test]
fn a_valid_cage_has_its_index_built_by_the_check() {
    let cage = grid(2, 2, |_, _| 0.0);
    assert!(cage.check().is_ok());
    let first = Arc::clone(cage.try_topology().expect("a valid cage"));
    assert!(Arc::ptr_eq(&first, cage.topology()));
}

#[test]
fn the_signed_volume_of_a_closed_cage_is_positive_when_the_faces_point_outward() {
    let cube = cube();
    assert!((cube.signed_volume() - 8.0).abs() < 1e-12);
    // Reversing every face turns the volume negative.
    let mut builder = CageBuilder::new(&Cage::new());
    let ids: Vec<_> = cube.vertices().map(|(_, v)| builder.add_vertex(v.position())).collect();
    for (_, face) in cube.faces() {
        let mut corners: Vec<_> = face
            .corners()
            .iter()
            .map(|&c| ids[cube.topology().vertex_index(c).expect("a vertex").at()])
            .collect();
        corners.reverse();
        builder.add_face(&corners);
    }
    let inside_out = builder.finish().cage;
    assert!(inside_out.check().is_ok());
    assert!((inside_out.signed_volume() + 8.0).abs() < 1e-12);
}

#[test]
fn the_spokes_of_a_vertex_are_its_edges_in_the_order_of_its_faces() {
    for (name, cage) in [("open grid", grid(3, 2, |_, _| 0.0)), ("cube", cube())] {
        let topology = cage.topology();
        for v in 0..topology.vertex_count() {
            let vertex = VertexIndex::from_at(v);
            let spokes: Vec<EdgeIndex> = topology.spokes(vertex).collect();
            let faces: Vec<FaceIndex> = topology.fan(vertex).map(|h| topology.face(h)).collect();
            let open = topology.is_boundary_vertex(vertex);
            // An open fan has one edge more than faces: the boundary edge that closes it.
            assert_eq!(spokes.len(), faces.len() + usize::from(open), "{name}: vertex {v}");
            for (k, &edge) in spokes.iter().enumerate() {
                assert!(
                    topology.edge_ends(edge).contains(&vertex),
                    "{name}: spoke {k} of vertex {v}"
                );
                assert_eq!(
                    spokes.iter().filter(|&&other| other == edge).count(),
                    1,
                    "{name}: vertex {v}"
                );
            }
            // Face k lies between the spokes k and k + 1, the spoke after the last being the first one in a closed fan.
            for (k, &face) in faces.iter().enumerate() {
                let edges_of_face: Vec<EdgeIndex> = topology.face_half_edges(face).map(|h| topology.edge(h)).collect();
                for spoke in [spokes[k], spokes[(k + 1) % spokes.len()]] {
                    assert!(edges_of_face.contains(&spoke), "{name}: face {k} of vertex {v}");
                }
            }
            assert_eq!(topology.ring(vertex).spokes, spokes, "{name}: vertex {v}");
        }
    }
}

#[test]
fn a_closed_ring_with_one_sharp_edge_is_one_sector_that_starts_at_it() {
    // A dart: the crease ends at the vertex, so its sector runs all the way around and starts at the crease edge.
    let cage = tagged(&grid(2, 2, |_, _| 0.0), 2, &[((0, 1), (1, 1))], Sharpness::Crease);
    let vertex = cage
        .topology()
        .vertex_index(grid_vertex(&cage, 2, 1, 1))
        .expect("a vertex");
    let sectors = cage.sectors(vertex);
    assert_eq!(sectors.len(), 1);
    let ring = cage.topology().ring(vertex);
    assert!(sectors[0].closed);
    assert_eq!(sectors[0].faces.len(), ring.faces.len());
    let sharp: Vec<EdgeIndex> = ring.spokes.iter().copied().filter(|&e| cage.is_sharp_edge(e)).collect();
    assert_eq!(sharp.len(), 1);
    assert_eq!(sectors[0].spokes[0], sharp[0]);
    // The faces and the spokes are those of the ring, turned to start there.
    let start = ring.spokes.iter().position(|&e| e == sharp[0]).expect("a spoke");
    for k in 0..ring.faces.len() {
        assert_eq!(sectors[0].faces[k], ring.faces[(start + k) % ring.faces.len()]);
        assert_eq!(sectors[0].spokes[k], ring.spokes[(start + k) % ring.spokes.len()]);
    }
}
