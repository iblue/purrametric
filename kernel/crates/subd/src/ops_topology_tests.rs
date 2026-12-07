//! Tests of the operations on the topology: Weld, Weld by distance, Stitch, Unweld, Delete, Dissolve, Collapse, Spin
//! Edge, Duplicate, Detach, Flip and Mirror.

use pm_numerics::Vec3;

use crate::ops_test_support::{
    apply, counts, edge_between, fails, numbers_of, plane_op, plane_through, sheet, snapshot, tetrahedron, vertex_at,
};
use crate::test_support::{box_parameters, grid};
use crate::{
    Cage, CageBuilder, CageEdgeId, CageError, CageFaceId, CageOp, CageVertexId, CollapseParameters, CreaseParameters,
    DeleteParameters, DetachParameters, DissolveParameters, DuplicateParameters, Element, Elements, FlipParameters,
    FreezeParameters, MirrorParameters, Motion, SpinEdgeParameters, StitchParameters, StitchPosition, UnweldParameters,
    WeldByDistanceParameters, WeldParameters, WeldTarget,
};

fn vertex(cage: &Cage, number: u32) -> CageVertexId {
    cage.vertex_by_number(number).expect("a vertex with this number")
}

fn face(cage: &Cage, number: u32) -> CageFaceId {
    cage.face_by_number(number).expect("a face with this number")
}

fn edge(cage: &Cage, a: u32, b: u32) -> CageEdgeId {
    edge_between(cage, vertex(cage, a), vertex(cage, b))
}

fn weld(vertices: Vec<CageVertexId>, target: WeldTarget) -> CageOp {
    CageOp::Weld(WeldParameters { vertices, target })
}

fn box_cage(size: [f64; 3], faces: [u32; 3]) -> Cage {
    apply(&Cage::new(), CageOp::Box(box_parameters(size, faces))).cage
}

/// The faces of a cage as cycles of the numbers of their vertices, each rotated to start at its smallest number and
/// the list sorted: the faces as sets of corners in order, without their numbers.
fn cycles(cage: &Cage) -> Vec<Vec<u32>> {
    let mut cycles: Vec<Vec<u32>> = cage
        .faces()
        .map(|(_, f)| {
            let numbers: Vec<u32> = f.corners().iter().map(|&c| cage.vertex(c).number()).collect();
            let at = (0..numbers.len()).min_by_key(|&k| numbers[k]).expect("a corner");
            numbers[at..].iter().chain(&numbers[..at]).copied().collect()
        })
        .collect();
    cycles.sort();
    cycles
}

/// The elements of two snapshots that are not named in `touched` are the same: the numbers of vertices and faces.
fn assert_untouched(before: &Cage, after: &Cage, vertices: &[u32], faces: &[u32]) {
    let (before, after) = (snapshot(before), snapshot(after));
    for entry in &before.vertices {
        if !vertices.contains(&entry.0) {
            assert!(after.vertices.contains(entry), "the vertex {} changed", entry.0);
        }
    }
    for entry in &before.faces {
        if !faces.contains(&entry.0) {
            assert!(after.faces.contains(entry), "the face {} changed", entry.0);
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// Weld

#[test]
fn a_weld_puts_the_vertex_that_remains_at_the_first_the_last_or_the_centre() {
    let cage = grid(2, 1, |_, _| 0.0);
    let (a, b) = (vertex(&cage, 1), vertex(&cage, 2));
    for (target, survivor, position) in [
        (WeldTarget::First, a, Vec3::ZERO),
        (WeldTarget::Last, b, Vec3::X),
        (WeldTarget::Centre, a, Vec3::new(0.5, 0.0, 0.0)),
    ] {
        let applied = apply(&cage, weld(vec![a, b], target));
        let welded = &applied.cage;
        // The edge a b collapses, the left quad becomes a triangle and the right one keeps its four corners.
        assert_eq!(counts(welded), (5, 6, 2), "{target:?}");
        assert!(welded.try_vertex(if survivor == a { b } else { a }).is_none());
        assert_eq!(welded.vertex(survivor).position(), position);
        assert_eq!(applied.selection.vertices, vec![survivor]);
        let sizes: Vec<usize> = welded.faces().map(|(_, f)| f.corners().len()).collect();
        assert_eq!(sizes, vec![3, 4]);
        assert_untouched(&cage, welded, &[1, 2], &[1, 2]);
    }
}

#[test]
fn a_weld_keeps_the_order_of_the_list_and_counts_repeats_once() {
    let cage = grid(2, 1, |_, _| 0.0);
    let (a, b) = (vertex(&cage, 1), vertex(&cage, 2));
    let reversed = apply(&cage, weld(vec![b, a, b], WeldTarget::First)).cage;
    assert!(reversed.try_vertex(b).is_some() && reversed.try_vertex(a).is_none());
    assert_eq!(reversed.vertex(b).position(), Vec3::X);
}

#[test]
fn the_vertex_a_weld_leaves_is_a_corner_if_any_of_the_welded_vertices_was() {
    let cage = grid(2, 1, |_, _| 0.0);
    let (a, b) = (vertex(&cage, 1), vertex(&cage, 2));
    let marked = apply(
        &cage,
        CageOp::Crease(CreaseParameters {
            vertices: vec![b],
            ..CreaseParameters::default()
        }),
    )
    .cage;
    assert!(
        apply(&marked, weld(vec![a, b], WeldTarget::First))
            .cage
            .vertex(a)
            .is_corner()
    );
    assert!(
        !apply(&cage, weld(vec![a, b], WeldTarget::First))
            .cage
            .vertex(a)
            .is_corner()
    );
}

#[test]
fn a_weld_that_is_no_manifold_fails_and_names_the_element() {
    let cage = grid(2, 1, |_, _| 0.0);
    // Two corners on opposite ends of the strip: the faces around the vertex would be two fans.
    let opposite = fails(&cage, weld(vec![vertex(&cage, 1), vertex(&cage, 6)], WeldTarget::First));
    assert!(
        matches!(opposite, CageError::NotManifold(Element::Vertex(_))),
        "{opposite:?}"
    );
    // The two ends of the diagonal of a face: the face would visit the vertex twice.
    let diagonal = fails(&cage, weld(vec![vertex(&cage, 1), vertex(&cage, 5)], WeldTarget::First));
    assert!(
        matches!(diagonal, CageError::NotManifold(Element::Face(_))),
        "{diagonal:?}"
    );
    // Two vertices on both sides of the middle one of a grid of two by two faces: the edges to it become one edge of
    // four faces.
    let grid = grid(2, 2, |_, _| 0.0);
    let sides = fails(&grid, weld(vec![vertex(&grid, 4), vertex(&grid, 6)], WeldTarget::First));
    assert!(matches!(sides, CageError::NotManifold(Element::Edge(_))), "{sides:?}");
}

#[test]
fn a_weld_of_fewer_than_two_vertices_is_refused() {
    let cage = grid(1, 1, |_, _| 0.0);
    let a = vertex(&cage, 1);
    for list in [vec![], vec![a], vec![a, a]] {
        assert_eq!(
            fails(&cage, weld(list, WeldTarget::First)),
            CageError::TooFewElements { needed: 2 }
        );
    }
}

#[test]
fn a_weld_removes_the_vertices_it_leaves_with_two_edges_inside_the_surface_and_with_them_a_double_face() {
    // On a cube the weld of the two ends of an edge leaves the faces beside the edge as triangles.
    let cube = box_cage([1.0, 1.0, 1.0], [1, 1, 1]);
    let (e, _) = cube.edges().next().expect("an edge");
    let [a, b] = cube.edge(e).vertices();
    let welded = apply(&cube, weld(vec![a, b], WeldTarget::Centre)).cage;
    assert_eq!(counts(&welded), (7, 11, 6));
    // On a tetrahedron it leaves two triangles on the same three vertices, each with two edges inside the surface:
    // nothing is left of the component.
    let tetra = tetrahedron();
    let gone = apply(
        &tetra,
        weld(vec![vertex(&tetra, 1), vertex(&tetra, 2)], WeldTarget::Centre),
    )
    .cage;
    assert!(gone.is_empty());
    assert_eq!(counts(&gone), (0, 0, 0));
}

#[test]
fn a_frozen_vertex_is_not_moved_by_a_weld_and_not_removed() {
    let cage = grid(2, 1, |_, _| 0.0);
    let (a, b) = (vertex(&cage, 1), vertex(&cage, 2));
    let frozen = |v: CageVertexId| apply(&cage, CageOp::Freeze(FreezeParameters { vertices: vec![v] })).cage;
    // The frozen vertex remains and stays where it is, though the centre is elsewhere.
    let kept = frozen(a);
    let welded = apply(&kept, weld(vec![a, b], WeldTarget::Centre)).cage;
    assert_eq!(welded.vertex(a).position(), Vec3::ZERO);
    assert!(welded.vertex(a).is_frozen());
    // The frozen vertex would be removed.
    let removed = frozen(b);
    assert_eq!(
        fails(&removed, weld(vec![a, b], WeldTarget::First)),
        CageError::Frozen(b)
    );
}

// ---------------------------------------------------------------------------------------------------------------------
// Weld by distance

/// Two strips of two quads side by side, the second shifted by `shift` along y; they touch along the seam x = 2.
fn two_strips(shift: f64) -> Cage {
    let first = apply(&Cage::new(), plane_op(Vec3::ZERO, 2.0, 1.0, [2, 1])).cage;
    apply(&first, plane_op(Vec3::new(2.0, shift, 0.0), 2.0, 1.0, [2, 1])).cage
}

#[test]
fn the_vertices_of_a_seam_closer_than_the_distance_are_welded_and_the_seam_closes() {
    let cage = two_strips(0.0);
    let all: Vec<CageVertexId> = cage.vertices().map(|(id, _)| id).collect();
    let applied = apply(
        &cage,
        CageOp::WeldByDistance(WeldByDistanceParameters {
            vertices: all,
            distance: 1e-3,
        }),
    );
    // The two seam vertices of the first strip remain; the seam edge exists once.
    assert_eq!(counts(&applied.cage), (10, 13, 4));
    assert_eq!(applied.cage.topology().component_count(), 1);
    assert_eq!(applied.selection.vertices, vec![vertex(&cage, 3), vertex(&cage, 6)]);
    assert_untouched(&cage, &applied.cage, &[3, 6, 7, 10], &[3]);
}

#[test]
fn the_vertices_of_a_group_are_welded_at_their_centre_whatever_the_order() {
    let cage = two_strips(0.06);
    let all: Vec<CageVertexId> = cage.vertices().map(|(id, _)| id).collect();
    let mut backwards = all.clone();
    backwards.reverse();
    let by = |vertices: Vec<CageVertexId>| {
        apply(
            &cage,
            CageOp::WeldByDistance(WeldByDistanceParameters {
                vertices,
                distance: 0.1,
            }),
        )
    };
    let (forward, reverse) = (by(all), by(backwards));
    // Seam vertices lie 0.06 apart: a group of two at the middle between them. The survivor depends on the list.
    let middle = forward.cage.vertex(vertex(&cage, 3)).position();
    assert!(middle.dist(Vec3::new(2.0, 0.03, 0.0)) < 1e-12, "{middle:?}");
    let other = reverse.cage.vertex(vertex(&cage, 7)).position();
    assert!(other.dist(Vec3::new(2.0, 0.03, 0.0)) < 1e-12, "{other:?}");
    assert_eq!(counts(&forward.cage), counts(&reverse.cage));
}

#[test]
fn the_groups_of_vertices_within_the_distance_are_transitive() {
    // A strip 0.3 long with quads 0.1 wide: its bottom row has four vertices 0.1 apart.
    let cage = sheet(0.3, 1.0, [3, 1]);
    let row: Vec<CageVertexId> = (1..=4).map(|n| vertex(&cage, n)).collect();
    let near = |distance: f64| {
        CageOp::WeldByDistance(WeldByDistanceParameters {
            vertices: row.clone(),
            distance,
        })
    };
    // Within 0.15 each vertex has its neighbours, so all four are one group though the ends are 0.3 apart.
    let applied = apply(&cage, near(0.15));
    assert_eq!(counts(&applied.cage), (5, 7, 3));
    let survivor = applied.cage.vertex(vertex(&cage, 1)).position();
    assert!(survivor.dist(Vec3::new(0.15, 0.0, 0.0)) < 1e-12);
    // Within 0.05 no two vertices are close: nothing happens, and nothing is reported.
    let nothing = apply(&cage, near(0.05));
    assert_eq!(snapshot(&nothing.cage), snapshot(&cage));
    assert!(nothing.created.is_empty() && nothing.selection.is_empty());
}

#[test]
fn a_weld_by_distance_of_one_vertex_of_a_seam_pair_fails_and_the_distance_must_be_positive() {
    let cage = two_strips(0.0);
    let pair = vec![vertex(&cage, 3), vertex(&cage, 7)];
    let one_pair = fails(
        &cage,
        CageOp::WeldByDistance(WeldByDistanceParameters {
            vertices: pair.clone(),
            distance: 0.1,
        }),
    );
    assert!(
        matches!(one_pair, CageError::NotManifold(Element::Vertex(_))),
        "{one_pair:?}"
    );
    for distance in [0.0, -1.0, f64::NAN, 1e-9] {
        assert_eq!(
            fails(
                &cage,
                CageOp::WeldByDistance(WeldByDistanceParameters {
                    vertices: pair.clone(),
                    distance
                })
            ),
            CageError::SizeNotPositive(crate::Parameter::Distance),
            "{distance}"
        );
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// Stitch

fn stitch(first: Vec<CageVertexId>, second: Vec<CageVertexId>, position: StitchPosition) -> CageOp {
    CageOp::Stitch(StitchParameters {
        first,
        second,
        position,
    })
}

#[test]
fn two_chains_are_paired_against_each_other_and_welded_where_the_option_says() {
    let cage = two_strips(0.2);
    // The right side of the first strip runs up, the left side of the second down: listed in their own directions.
    let first = vec![vertex(&cage, 3), vertex(&cage, 6)];
    let second = vec![vertex(&cage, 10), vertex(&cage, 7)];
    for (position, survivors, expected) in [
        (
            StitchPosition::First,
            [3, 6],
            [Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 0.0)],
        ),
        (
            StitchPosition::Second,
            [7, 10],
            [Vec3::new(2.0, 0.2, 0.0), Vec3::new(2.0, 1.2, 0.0)],
        ),
        (
            StitchPosition::Middle,
            [3, 6],
            [Vec3::new(2.0, 0.1, 0.0), Vec3::new(2.0, 1.1, 0.0)],
        ),
    ] {
        let applied = apply(&cage, stitch(first.clone(), second.clone(), position));
        assert_eq!(counts(&applied.cage), (10, 13, 4), "{position:?}");
        assert_eq!(applied.cage.topology().component_count(), 1);
        for (number, position) in survivors.iter().zip(expected) {
            let at = applied.cage.vertex(vertex(&cage, *number)).position();
            assert!(at.dist(position) < 1e-12, "{number} {at:?}");
        }
        assert_eq!(applied.selection.vertices.len(), 2);
    }
}

#[test]
fn stitching_the_two_sides_of_one_strip_makes_a_tube() {
    let cage = sheet(3.0, 1.0, [3, 1]);
    // Its left side runs down (the face on its left), its right side up.
    let left = vec![vertex(&cage, 5), vertex(&cage, 1)];
    let right = vec![vertex(&cage, 4), vertex(&cage, 8)];
    let tube = apply(&cage, stitch(left, right, StitchPosition::First)).cage;
    assert_eq!(counts(&tube), (6, 9, 3));
    assert_eq!(tube.topology().component_count(), 1);
    // A tube has two boundary loops and no end: Euler characteristic 0.
    assert_eq!(6 + 3, 9);
}

#[test]
fn stitching_two_rings_joins_two_tubes_into_one() {
    let sheet = sheet(3.0, 1.0, [3, 1]);
    let left = vec![vertex(&sheet, 5), vertex(&sheet, 1)];
    let right = vec![vertex(&sheet, 4), vertex(&sheet, 8)];
    let tube = apply(&sheet, stitch(left, right, StitchPosition::First)).cage;
    // A second tube on top of the first, copied and moved up by the width: its bottom ring lies on the top ring of the
    // first. The rings run opposite ways along the seam, each in the direction of its own faces.
    let faces: Vec<CageFaceId> = tube.faces().map(|(id, _)| id).collect();
    let up = Motion::Translation {
        offset: Vec3::new(0.0, 1.0, 0.0),
    };
    let two = apply(&tube, duplicate(faces, up)).cage;
    let top_of_first = [7, 6, 5].map(|n| vertex(&two, n)).to_vec();
    let bottom_of_second = [9, 10, 11].map(|n| vertex(&two, n)).to_vec();
    let joined = apply(&two, stitch(top_of_first, bottom_of_second, StitchPosition::First)).cage;
    // Nine vertices; the three edges of the ring are one each; a tube has the Euler characteristic 0.
    assert_eq!(counts(&joined), (9, 15, 6));
    assert_eq!(joined.topology().component_count(), 1);
}

#[test]
fn stitching_the_chains_a_slit_made_gives_the_cage_back() {
    let cage = grid(2, 2, |_, _| 0.0);
    let (bottom, centre, top) = (vertex(&cage, 2), vertex(&cage, 5), vertex(&cage, 8));
    let cut = apply(
        &cage,
        CageOp::Unweld(UnweldParameters {
            edges: vec![edge(&cage, 2, 5), edge(&cage, 5, 8)],
        }),
    );
    assert_eq!(counts(&cut.cage), (12, 14, 4));
    assert_eq!(cut.cage.topology().component_count(), 2);
    assert_eq!(cut.selection.edges.len(), 4);
    // The copies are the vertices 10 to 12: bottom, centre, top; the right half runs down along the cut.
    let right = vec![vertex(&cut.cage, 12), vertex(&cut.cage, 11), vertex(&cut.cage, 10)];
    let back = apply(
        &cut.cage,
        stitch(vec![bottom, centre, top], right, StitchPosition::First),
    );
    assert_eq!(snapshot(&back.cage), snapshot(&cage));
}

#[test]
fn stitching_the_chains_a_detach_made_gives_the_cage_back() {
    let cage = grid(2, 2, |_, _| 0.0);
    let detached = apply(
        &cage,
        CageOp::Detach(DetachParameters {
            faces: vec![face(&cage, 4)],
        }),
    );
    // The region (the corner face) took the new vertices 10 to 12 at the cut; its cut side runs 12, 10, 11, and the
    // side of the rest 6, 5, 8.
    let region = vec![
        vertex(&detached.cage, 12),
        vertex(&detached.cage, 10),
        vertex(&detached.cage, 11),
    ];
    let rest = vec![
        vertex(&detached.cage, 6),
        vertex(&detached.cage, 5),
        vertex(&detached.cage, 8),
    ];
    let back = apply(&detached.cage, stitch(region, rest, StitchPosition::Second));
    assert_eq!(snapshot(&back.cage), snapshot(&cage));
}

#[test]
fn a_stitch_of_chains_that_are_no_boundary_chains_fails_and_names_what_is_wrong() {
    let cage = sheet(2.0, 1.0, [2, 1]);
    let v = |n: u32| vertex(&cage, n);
    assert_eq!(
        fails(&cage, stitch(vec![v(1), v(2)], vec![v(3)], StitchPosition::First)),
        CageError::StitchCounts { first: 2, second: 1 }
    );
    assert_eq!(
        fails(&cage, stitch(vec![], vec![], StitchPosition::First)),
        CageError::TooFewElements { needed: 1 }
    );
    assert_eq!(
        fails(&cage, stitch(vec![v(1), v(3)], vec![v(4), v(6)], StitchPosition::First)),
        CageError::NotAChain { from: v(1), to: v(3) }
    );
    // The edge from 2 to 5 lies between the two faces.
    assert_eq!(
        fails(&cage, stitch(vec![v(2), v(5)], vec![v(1), v(4)], StitchPosition::First)),
        CageError::NotBoundary(edge(&cage, 2, 5))
    );
    assert_eq!(
        fails(&cage, stitch(vec![v(1), v(1)], vec![v(2), v(3)], StitchPosition::First)),
        CageError::RepeatedVertex(v(1))
    );
    // The vertex 2 is in two pairs.
    assert_eq!(
        fails(&cage, stitch(vec![v(1), v(2)], vec![v(3), v(2)], StitchPosition::First)),
        CageError::RepeatedVertex(v(2))
    );
}

#[test]
fn a_stitch_of_chains_that_pair_each_vertex_with_itself_changes_nothing() {
    let cage = sheet(2.0, 1.0, [2, 1]);
    let (a, b) = (vertex(&cage, 1), vertex(&cage, 2));
    let same = apply(&cage, stitch(vec![a, b], vec![b, a], StitchPosition::Middle));
    assert_eq!(snapshot(&same.cage), snapshot(&cage));
}

#[test]
fn a_stitch_of_chains_that_face_the_same_way_runs_two_faces_through_an_edge_the_same_way() {
    // Two strips on top of each other, both facing up: their seams run the same way.
    let cage = apply(&sheet(1.0, 1.0, [1, 1]), plane_op(Vec3::ZERO, 1.0, 1.0, [1, 1])).cage;
    let (a, b, c, d) = (vertex(&cage, 1), vertex(&cage, 2), vertex(&cage, 5), vertex(&cage, 6));
    let error = fails(&cage, stitch(vec![a, b], vec![d, c], StitchPosition::First));
    assert!(matches!(error, CageError::Orientation(_)), "{error:?}");
}

// ---------------------------------------------------------------------------------------------------------------------
// Unweld and Detach

#[test]
fn an_unweld_along_a_line_of_edges_splits_the_cage_into_two_components() {
    let cage = grid(2, 2, |_, _| 0.0);
    let cut = vec![edge(&cage, 2, 5), edge(&cage, 5, 8)];
    let applied = apply(&cage, CageOp::Unweld(UnweldParameters { edges: cut.clone() }));
    let cage_after = &applied.cage;
    assert_eq!(counts(cage_after), (12, 14, 4));
    assert_eq!(cage_after.topology().component_count(), 2);
    // The vertices keep their positions; the faces of the right half have the copies.
    for (new, old) in [(10, 2), (11, 5), (12, 8)] {
        assert_eq!(
            cage_after.vertex(vertex(cage_after, new)).position(),
            cage.vertex(vertex(&cage, old)).position()
        );
    }
    let numbers: Vec<Vec<u32>> = cycles(cage_after);
    assert!(numbers.contains(&vec![3, 6, 11, 10]) || numbers.iter().any(|c| c.contains(&10) && c.contains(&3)));
    // The two lips of each cut are boundary edges and selected: four edges, none inner.
    assert_eq!(applied.selection.edges.len(), 4);
    for &lip in &applied.selection.edges {
        let topology = cage_after.topology();
        assert!(topology.is_boundary_edge(topology.edge_index(lip).expect("an edge")));
    }
    assert_untouched(&cage, cage_after, &[], &[2, 4]);
}

#[test]
fn an_unweld_leaves_the_vertex_at_which_the_cut_ends_inside_the_surface_whole() {
    // On a grid of 4 by 4 faces, a cut of two edges from the middle of the left side into the surface ends at an inner
    // vertex: that vertex is not split.
    let cage = grid(4, 4, |_, _| 0.0);
    let cut = vec![edge(&cage, 11, 12), edge(&cage, 12, 13)];
    let applied = apply(&cage, CageOp::Unweld(UnweldParameters { edges: cut }));
    // The vertex 11 on the boundary and 12 in the middle of the cut split; 13, where the cut ends inside, stays.
    assert_eq!(counts(&applied.cage), (25 + 2, 40 + 2, 16));
    assert_eq!(applied.cage.topology().component_count(), 1);
}

#[test]
fn an_unweld_refuses_an_edge_it_cannot_separate_and_a_boundary_edge() {
    let cage = grid(4, 4, |_, _| 0.0);
    // The inner edge between two inner vertices: the two lips would join the same vertices.
    let lone = edge(&cage, 12, 13);
    assert_eq!(
        fails(&cage, CageOp::Unweld(UnweldParameters { edges: vec![lone] })),
        CageError::NotSeparated(lone)
    );
    let boundary = edge(&cage, 1, 2);
    assert_eq!(
        fails(&cage, CageOp::Unweld(UnweldParameters { edges: vec![boundary] })),
        CageError::NotInner(boundary)
    );
    assert_eq!(
        fails(&cage, CageOp::Unweld(UnweldParameters { edges: vec![] })),
        CageError::TooFewElements { needed: 1 }
    );
}

#[test]
fn a_crease_stays_a_crease_on_both_lips_of_an_unweld() {
    let cage = grid(2, 2, |_, _| 0.0);
    let creased = apply(
        &cage,
        CageOp::Crease(CreaseParameters {
            edges: vec![edge(&cage, 2, 5)],
            ..CreaseParameters::default()
        }),
    )
    .cage;
    let cut = apply(
        &creased,
        CageOp::Unweld(UnweldParameters {
            edges: vec![edge(&cage, 2, 5), edge(&cage, 5, 8)],
        }),
    );
    let creases = cut
        .cage
        .edges()
        .filter(|(_, e)| e.sharpness() == crate::Sharpness::Crease)
        .count();
    assert_eq!(creases, 2);
}

#[test]
fn a_detach_makes_the_faces_a_component_of_their_own() {
    let cage = grid(2, 2, |_, _| 0.0);
    let applied = apply(
        &cage,
        CageOp::Detach(DetachParameters {
            faces: vec![face(&cage, 4)],
        }),
    );
    let after = &applied.cage;
    assert_eq!(counts(after), (12, 14, 4));
    assert_eq!(after.topology().component_count(), 2);
    // The face has new vertices at the cut and its own at the corner of the grid.
    let corners: Vec<u32> = after
        .face(face(after, 4))
        .corners()
        .iter()
        .map(|&c| after.vertex(c).number())
        .collect();
    assert_eq!(corners, vec![10, 11, 9, 12]);
    // The edges that bound the detached face along the cut are selected.
    assert_eq!(applied.selection.edges.len(), 2);
    assert_untouched(&cage, after, &[5, 6, 8], &[4]);
}

#[test]
fn a_detach_of_a_whole_component_or_the_whole_cage_changes_nothing() {
    let cage = apply(
        &sheet(1.0, 1.0, [1, 1]),
        plane_op(Vec3::new(5.0, 0.0, 0.0), 1.0, 1.0, [2, 1]),
    )
    .cage;
    let first = face(&cage, 1);
    let applied = apply(&cage, CageOp::Detach(DetachParameters { faces: vec![first] }));
    assert_eq!(snapshot(&applied.cage), snapshot(&cage));
    assert_eq!(
        fails(&cage, CageOp::Detach(DetachParameters { faces: vec![] })),
        CageError::TooFewElements { needed: 1 }
    );
}

// ---------------------------------------------------------------------------------------------------------------------
// Delete

fn delete(elements: Elements) -> CageOp {
    CageOp::Delete(DeleteParameters { elements })
}

#[test]
fn deleting_a_face_removes_its_edges_and_vertices_that_no_other_face_needs() {
    let cage = grid(2, 2, |_, _| 0.0);
    let applied = apply(
        &cage,
        delete(Elements {
            faces: vec![face(&cage, 4)],
            ..Elements::default()
        }),
    );
    // The corner vertex 9 and its two edges go.
    assert_eq!(counts(&applied.cage), (8, 10, 3));
    assert!(applied.cage.vertex_by_number(9).is_none());
    assert!(applied.selection.is_empty());
    assert_untouched(&cage, &applied.cage, &[9], &[4]);
}

#[test]
fn deleting_an_edge_or_a_vertex_deletes_the_faces_around_it() {
    let cage = grid(2, 2, |_, _| 0.0);
    let by_edge = apply(
        &cage,
        delete(Elements {
            edges: vec![edge(&cage, 2, 5)],
            ..Elements::default()
        }),
    );
    // The faces 1 and 2 go: two faces and the vertices 1, 2 and 3 with them.
    assert_eq!(by_edge.cage.face_count(), 2);
    assert!(by_edge.cage.face_by_number(1).is_none() && by_edge.cage.face_by_number(2).is_none());
    let by_vertex = apply(
        &cage,
        delete(Elements {
            vertices: vec![vertex(&cage, 1)],
            ..Elements::default()
        }),
    );
    assert_eq!(counts(&by_vertex.cage), (8, 10, 3));
    let all = apply(
        &cage,
        delete(Elements {
            vertices: vec![vertex(&cage, 5)],
            ..Elements::default()
        }),
    );
    assert!(all.cage.is_empty() && all.cage.vertex_count() == 0);
}

#[test]
fn a_vertex_whose_faces_fall_into_two_fans_after_a_delete_is_split() {
    let cage = grid(2, 2, |_, _| 0.0);
    let applied = apply(
        &cage,
        delete(Elements {
            faces: vec![face(&cage, 1), face(&cage, 4)],
            ..Elements::default()
        }),
    );
    // The two faces that remain meet at the vertex 5 only: it is two vertices, and the cage two quads.
    assert_eq!(counts(&applied.cage), (8, 8, 2));
    assert_eq!(applied.cage.topology().component_count(), 2);
    assert!(applied.cage.vertex_by_number(10).is_some());
}

#[test]
fn a_delete_of_nothing_is_refused_and_a_frozen_vertex_is_kept_or_protected() {
    let cage = grid(2, 2, |_, _| 0.0);
    assert_eq!(
        fails(&cage, delete(Elements::default())),
        CageError::TooFewElements { needed: 1 }
    );
    let frozen = |number: u32| {
        apply(
            &cage,
            CageOp::Freeze(FreezeParameters {
                vertices: vec![vertex(&cage, number)],
            }),
        )
        .cage
    };
    // The vertex 9 would lose its only face.
    assert_eq!(
        fails(
            &frozen(9),
            delete(Elements {
                faces: vec![face(&cage, 4)],
                ..Elements::default()
            })
        ),
        CageError::Frozen(vertex(&cage, 9))
    );
    // The vertex 5 stays with its other faces.
    let kept = apply(
        &frozen(5),
        delete(Elements {
            faces: vec![face(&cage, 4)],
            ..Elements::default()
        }),
    );
    assert!(kept.cage.vertex(vertex(&cage, 5)).is_frozen());
}

// ---------------------------------------------------------------------------------------------------------------------
// Dissolve

fn dissolve(edges: Vec<CageEdgeId>, vertices: Vec<CageVertexId>) -> CageOp {
    CageOp::Dissolve(DissolveParameters { edges, vertices })
}

#[test]
fn dissolving_an_edge_joins_its_two_faces_into_one_with_the_smaller_number() {
    let cage = grid(2, 1, |_, _| 0.0);
    let applied = apply(&cage, dissolve(vec![edge(&cage, 2, 5)], vec![]));
    assert_eq!(counts(&applied.cage), (6, 6, 1));
    let (_, joined) = applied.cage.faces().next().expect("a face");
    assert_eq!(joined.number(), 1);
    let corners: Vec<u32> = joined
        .corners()
        .iter()
        .map(|&c| applied.cage.vertex(c).number())
        .collect();
    assert_eq!(corners, vec![1, 2, 3, 6, 5, 4]);
    assert_eq!(applied.selection.faces.len(), 1);
}

#[test]
fn dissolving_the_edges_of_a_row_joins_the_whole_row() {
    let cage = grid(3, 1, |_, _| 0.0);
    let applied = apply(&cage, dissolve(vec![edge(&cage, 2, 6), edge(&cage, 3, 7)], vec![]));
    assert_eq!(counts(&applied.cage), (8, 8, 1));
}

#[test]
fn dissolving_an_edge_of_a_cube_leaves_a_prism_because_the_vertices_with_two_edges_go() {
    let cube = box_cage([1.0, 2.0, 3.0], [1, 1, 1]);
    let (e, _) = cube.edges().next().expect("an edge");
    let applied = apply(&cube, dissolve(vec![e], vec![]));
    // The two ends of the edge have two edges left inside the surface and go with them: a triangular prism.
    assert_eq!(counts(&applied.cage), (6, 9, 5));
    let sizes: Vec<usize> = {
        let mut sizes: Vec<usize> = applied.cage.faces().map(|(_, f)| f.corners().len()).collect();
        sizes.sort();
        sizes
    };
    assert_eq!(sizes, vec![3, 3, 4, 4, 4]);
    assert!(applied.cage.signed_volume() > 0.0);
    assert!(applied.cage.topology().is_component_closed(0));
}

#[test]
fn dissolving_a_vertex_joins_all_the_faces_around_it_and_a_boundary_vertex_leaves_the_boundary() {
    let cage = grid(2, 2, |_, _| 0.0);
    let inner = apply(&cage, dissolve(vec![], vec![vertex(&cage, 5)]));
    assert_eq!(counts(&inner.cage), (8, 8, 1));
    assert!(inner.cage.vertex_by_number(5).is_none());
    let strip = grid(2, 1, |_, _| 0.0);
    let corner = apply(&strip, dissolve(vec![], vec![vertex(&strip, 1)]));
    // The quad loses its corner and is a triangle; the two boundary edges at the corner are one edge.
    assert_eq!(counts(&corner.cage), (5, 6, 2));
    let sizes: Vec<usize> = corner.cage.faces().map(|(_, f)| f.corners().len()).collect();
    assert_eq!(sizes, vec![3, 4]);
    // A vertex on the boundary between two faces: both join and lose it.
    let between = apply(&strip, dissolve(vec![], vec![vertex(&strip, 2)]));
    assert_eq!(between.cage.face_count(), 1);
    assert_eq!(
        between
            .cage
            .face(between.cage.faces().next().expect("a face").0)
            .corners()
            .len(),
        5
    );
}

#[test]
fn a_dissolve_that_would_pinch_or_leave_no_face_is_refused() {
    // The ring of the eight faces around the middle face of a grid has a hole.
    let cage = grid(3, 3, |_, _| 0.0);
    let ring: Vec<CageEdgeId> = [(2, 6), (3, 7), (7, 8), (11, 12), (11, 15), (10, 14), (9, 10), (5, 6)]
        .into_iter()
        .map(|(a, b): (u32, u32)| edge(&cage, a, b))
        .collect();
    assert!(matches!(fails(&cage, dissolve(ring, vec![])), CageError::WouldPinch(_)));
    // Two faces on the same four vertices have no boundary.
    let mut builder = CageBuilder::new(&Cage::new());
    let ids = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y].map(|p| builder.add_vertex(p));
    builder.add_face(&ids);
    builder.add_face(&[ids[3], ids[2], ids[1], ids[0]]);
    let pillow = builder.finish().cage;
    let inner = edge_between(&pillow, ids[0], ids[1]);
    assert!(matches!(
        fails(&pillow, dissolve(vec![inner], vec![])),
        CageError::WouldPinch(_)
    ));
    // A triangle with a corner dissolved has two vertices left.
    let triangle = {
        let mut builder = CageBuilder::new(&Cage::new());
        let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
        builder.add_face(&corners);
        builder.finish().cage
    };
    assert!(matches!(
        fails(&triangle, dissolve(vec![], vec![vertex(&triangle, 1)])),
        CageError::WouldPinch(_)
    ));
}

#[test]
fn a_dissolve_names_the_edge_of_one_face_and_the_empty_selection_and_the_largest_face() {
    let cage = grid(2, 1, |_, _| 0.0);
    let boundary = edge(&cage, 1, 2);
    assert_eq!(
        fails(&cage, dissolve(vec![boundary], vec![])),
        CageError::NotInner(boundary)
    );
    assert_eq!(
        fails(&cage, dissolve(vec![], vec![])),
        CageError::TooFewElements { needed: 1 }
    );
    // A row of 17 faces joined has 36 corners: more than a face may have.
    let row = grid(17, 1, |_, _| 0.0);
    let inner: Vec<CageEdgeId> = (1..17).map(|i| edge(&row, i + 1, i + 19)).collect();
    assert!(matches!(
        fails(&row, dissolve(inner, vec![])),
        CageError::FaceTooManyCorners(_)
    ));
}

#[test]
fn a_frozen_vertex_cannot_be_dissolved() {
    let cage = grid(2, 2, |_, _| 0.0);
    let centre = vertex(&cage, 5);
    let frozen = apply(&cage, CageOp::Freeze(FreezeParameters { vertices: vec![centre] })).cage;
    assert_eq!(
        fails(&frozen, dissolve(vec![], vec![centre])),
        CageError::Frozen(centre)
    );
}

// ---------------------------------------------------------------------------------------------------------------------
// Collapse

fn collapse(edges: Vec<CageEdgeId>) -> CageOp {
    CageOp::Collapse(CollapseParameters { edges })
}

#[test]
fn collapsing_an_edge_welds_its_ends_at_the_middle_and_the_two_faces_beside_it_lose_a_corner() {
    let cage = grid(3, 3, |_, _| 0.0);
    let applied = apply(&cage, collapse(vec![edge(&cage, 6, 7)]));
    assert_eq!(counts(&applied.cage), (15, 23, 9));
    assert_eq!(
        applied.cage.vertex(vertex(&cage, 6)).position(),
        Vec3::new(1.5, 1.0, 0.0)
    );
    let triangles = applied.cage.faces().filter(|(_, f)| f.corners().len() == 3).count();
    assert_eq!(triangles, 2);
    assert_eq!(applied.selection.vertices, vec![vertex(&cage, 6)]);
}

#[test]
fn collapsing_edges_that_follow_one_another_welds_all_their_vertices_at_the_centroid() {
    let cage = grid(3, 3, |_, _| 0.0);
    let applied = apply(&cage, collapse(vec![edge(&cage, 7, 8), edge(&cage, 6, 7)]));
    assert_eq!(applied.cage.vertex_count(), 14);
    assert_eq!(
        applied.cage.vertex(vertex(&cage, 6)).position(),
        Vec3::new(2.0, 1.0, 0.0),
        "the centroid of the three vertices 1, 2 and 3 of the row, the survivor having the smallest handle"
    );
}

#[test]
fn collapsing_an_edge_of_a_cube_leaves_two_triangles_and_of_a_tetrahedron_nothing() {
    let cube = box_cage([1.0, 1.0, 1.0], [1, 1, 1]);
    let (e, _) = cube.edges().next().expect("an edge");
    let applied = apply(&cube, collapse(vec![e]));
    assert_eq!(counts(&applied.cage), (7, 11, 6));
    let triangles = applied.cage.faces().filter(|(_, f)| f.corners().len() == 3).count();
    assert_eq!(triangles, 2);
    // The two faces that are left of a tetrahedron are two triangles on the same vertices: no surface.
    let tetra = tetrahedron();
    assert!(apply(&tetra, collapse(vec![edge(&tetra, 1, 2)])).cage.is_empty());
}

#[test]
fn collapsing_an_edge_between_two_boundary_vertices_through_the_surface_pinches_it() {
    let cage = grid(2, 1, |_, _| 0.0);
    assert!(matches!(
        fails(&cage, collapse(vec![edge(&cage, 2, 5)])),
        CageError::NotManifold(Element::Vertex(_))
    ));
    assert_eq!(fails(&cage, collapse(vec![])), CageError::TooFewElements { needed: 1 });
    // A boundary edge collapses.
    assert_eq!(counts(&apply(&cage, collapse(vec![edge(&cage, 1, 2)])).cage), (5, 6, 2));
}

// ---------------------------------------------------------------------------------------------------------------------
// Spin Edge

fn spin(edge: CageEdgeId) -> CageOp {
    CageOp::SpinEdge(SpinEdgeParameters { edge })
}

#[test]
fn spinning_an_edge_between_two_quads_turns_it_to_the_next_pair_of_vertices() {
    let cage = grid(2, 1, |_, _| 0.0);
    let applied = apply(&cage, spin(edge(&cage, 2, 5)));
    assert_eq!(counts(&applied.cage), (6, 7, 2));
    // The new edge joins 4 and 3, the vertices after 2 and 5 around the two faces; both faces keep their numbers.
    assert_eq!(
        applied.selection.edges,
        vec![edge_between(&applied.cage, vertex(&cage, 4), vertex(&cage, 3))]
    );
    assert_eq!(cycles(&applied.cage), vec![vec![1, 2, 3, 4], vec![3, 6, 5, 4]]);
    assert!(applied.cage.try_face(face(&cage, 1)).is_some() && applied.cage.try_face(face(&cage, 2)).is_some());
    assert_untouched(&cage, &applied.cage, &[], &[1, 2]);
}

/// Two triangles on the edge from a to b, the first on the left of it, and the other on the other side.
fn two_triangles() -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let [a, b, c, d] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::new(0.5, -1.0, 0.0)].map(|p| builder.add_vertex(p));
    builder.add_face(&[a, b, c]);
    builder.add_face(&[b, a, d]);
    builder.finish().cage
}

#[test]
fn spinning_the_new_edge_of_two_triangles_gives_the_old_pair_of_vertices_back() {
    let cage = two_triangles();
    let once = apply(&cage, spin(edge(&cage, 1, 2)));
    assert_eq!(cycles(&once.cage), vec![vec![1, 4, 3], vec![2, 3, 4]]);
    let new_edge = once.selection.edges[0];
    let ends: Vec<u32> = once
        .cage
        .edge(new_edge)
        .vertices()
        .iter()
        .map(|&v| once.cage.vertex(v).number())
        .collect();
    assert!(ends.contains(&3) && ends.contains(&4));
    let twice = apply(&once.cage, spin(new_edge));
    let back = twice.selection.edges[0];
    let ends: Vec<u32> = twice
        .cage
        .edge(back)
        .vertices()
        .iter()
        .map(|&v| twice.cage.vertex(v).number())
        .collect();
    assert!(ends.contains(&1) && ends.contains(&2));
    assert_eq!(cycles(&twice.cage), cycles(&cage));
}

#[test]
fn a_spin_removes_the_vertices_it_leaves_with_two_edges_inside_the_surface() {
    let cube = box_cage([1.0, 1.0, 1.0], [1, 1, 1]);
    let (e, _) = cube.edges().next().expect("an edge");
    let applied = apply(&cube, spin(e));
    // Each end of the edge had three edges and has two now: both go, and the other faces at them become triangles.
    assert_eq!(counts(&applied.cage), (6, 10, 6));
    assert!(applied.cage.topology().is_component_closed(0));
}

#[test]
fn a_spin_of_a_boundary_edge_or_onto_an_edge_that_exists_is_refused() {
    let cage = grid(2, 1, |_, _| 0.0);
    let boundary = edge(&cage, 1, 2);
    assert_eq!(fails(&cage, spin(boundary)), CageError::NotInner(boundary));
    // In a tetrahedron with the face x y z split by a vertex in its middle, the vertices after the ends of the edge o x
    // are y and z, which an edge joins already: the new edge would have four faces.
    let tetra = tetrahedron();
    let (x, y, z) = (vertex(&tetra, 2), vertex(&tetra, 3), vertex(&tetra, 4));
    let mut builder = CageBuilder::new(&tetra);
    let m = builder.add_vertex(Vec3::new(0.3, 0.3, 0.3));
    builder.replace_face(face(&tetra, 4), &[x, y, m]);
    builder.add_face(&[y, z, m]);
    builder.add_face(&[z, x, m]);
    let stellated = builder.finish().cage;
    assert_eq!(stellated.check(), Ok(()));
    assert!(matches!(
        fails(&stellated, spin(edge(&stellated, 1, 2))),
        CageError::NotManifold(Element::Edge(_))
    ));
}

// ---------------------------------------------------------------------------------------------------------------------
// Duplicate

fn duplicate(faces: Vec<CageFaceId>, motion: Motion) -> CageOp {
    CageOp::Duplicate(DuplicateParameters { faces, motion })
}

#[test]
fn a_duplicate_is_a_new_component_moved_by_the_motion() {
    let cage = grid(2, 2, |_, _| 0.0);
    let up = Motion::Translation {
        offset: Vec3::new(0.0, 0.0, 1.0),
    };
    let applied = apply(&cage, duplicate(vec![face(&cage, 1)], up));
    assert_eq!(counts(&applied.cage), (13, 16, 5));
    assert_eq!(applied.cage.topology().component_count(), 2);
    assert_eq!(applied.created.vertices.len(), 4);
    assert_eq!(applied.selection.faces, applied.created.faces);
    let copy = applied.cage.face(applied.selection.faces[0]);
    let positions: Vec<Vec3> = copy
        .corners()
        .iter()
        .map(|&c| applied.cage.vertex(c).position())
        .collect();
    assert_eq!(
        positions,
        vec![
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 1.0),
            Vec3::new(1.0, 1.0, 1.0),
            Vec3::new(0.0, 1.0, 1.0)
        ]
    );
    // The original is untouched.
    assert_untouched(&cage, &applied.cage, &[], &[]);
    assert_eq!(snapshot(&cage).vertices.len(), 9);
}

#[test]
fn a_duplicate_of_adjacent_faces_shares_the_copied_vertices_and_keeps_the_tags_but_not_the_freeze() {
    let cage = grid(2, 2, |_, _| 0.0);
    let shared = edge(&cage, 2, 5);
    let tagged = apply(
        &cage,
        CageOp::Crease(CreaseParameters {
            edges: vec![shared],
            vertices: vec![vertex(&cage, 2)],
        }),
    )
    .cage;
    let frozen = apply(
        &tagged,
        CageOp::Freeze(FreezeParameters {
            vertices: vec![vertex(&cage, 2)],
        }),
    )
    .cage;
    let applied = apply(
        &frozen,
        duplicate(
            vec![face(&cage, 1), face(&cage, 2)],
            Motion::Translation {
                offset: Vec3::new(0.0, 0.0, 2.0),
            },
        ),
    );
    // Six vertices and seven edges: the strip of two faces, copied once.
    assert_eq!(counts(&applied.cage), (15, 19, 6));
    let copies: Vec<_> = applied
        .created
        .vertices
        .iter()
        .map(|&v| applied.cage.vertex(v))
        .filter(|v| v.is_corner())
        .collect();
    assert_eq!(copies.len(), 1);
    assert!(!copies[0].is_frozen());
    let creased = applied
        .created
        .edges
        .iter()
        .filter(|&&e| applied.cage.edge(e).sharpness() == crate::Sharpness::Crease)
        .count();
    assert_eq!(creased, 1);
}

#[test]
fn a_duplicate_turned_by_a_rotation_has_its_vertices_at_the_images() {
    let cage = sheet(1.0, 1.0, [1, 1]);
    let turn = Motion::Rotation {
        pivot: Vec3::ZERO,
        axis: Vec3::Z,
        angle: std::f64::consts::FRAC_PI_2,
    };
    let applied = apply(&cage, duplicate(vec![face(&cage, 1)], turn));
    vertex_at(&applied.cage, Vec3::new(-1.0, 0.0, 0.0));
    vertex_at(&applied.cage, Vec3::new(-1.0, 1.0, 0.0));
}

#[test]
fn a_duplicate_without_faces_or_with_an_unusable_motion_fails() {
    let cage = sheet(1.0, 1.0, [1, 1]);
    let nowhere = Motion::Translation { offset: Vec3::ZERO };
    assert_eq!(
        fails(&cage, duplicate(vec![], nowhere)),
        CageError::TooFewElements { needed: 1 }
    );
    let bad = Motion::Translation {
        offset: Vec3::new(f64::NAN, 0.0, 0.0),
    };
    assert_eq!(
        fails(&cage, duplicate(vec![face(&cage, 1)], bad)),
        CageError::ValueOutOfRange(crate::Parameter::Motion)
    );
    let far = Motion::Translation {
        offset: Vec3::new(1e30, 0.0, 0.0),
    };
    assert!(matches!(
        fails(&cage, duplicate(vec![face(&cage, 1)], far)),
        CageError::PositionOutsideModel(_)
    ));
}

// ---------------------------------------------------------------------------------------------------------------------
// Flip and Mirror

#[test]
fn a_flip_reverses_the_faces_of_the_component_and_twice_gives_the_cage_back() {
    let cage = apply(
        &box_cage([1.0, 1.0, 1.0], [1, 1, 1]),
        plane_op(Vec3::new(5.0, 0.0, 0.0), 1.0, 1.0, [1, 1]),
    )
    .cage;
    let first = face(&cage, 1);
    let flipped = apply(
        &cage,
        CageOp::Flip(FlipParameters {
            faces: vec![first, first],
        }),
    );
    // The box is inside out; the plane beside it is as it was.
    assert!(flipped.cage.signed_volume() < 0.0);
    assert_eq!(flipped.selection.faces.len(), 6);
    let plane_face = face(&cage, 7);
    assert_eq!(flipped.cage.face(plane_face), cage.face(plane_face));
    // The same vertices, edges and tags; the faces the other way round.
    assert_eq!(counts(&flipped.cage), counts(&cage));
    for (id, original) in cage.faces().filter(|(_, f)| f.number() <= 6) {
        let mut reversed = original.corners().to_vec();
        reversed.reverse();
        assert_eq!(flipped.cage.face(id).corners(), reversed.as_slice());
    }
    let back = apply(&flipped.cage, CageOp::Flip(FlipParameters { faces: vec![first] }));
    assert_eq!(snapshot(&back.cage), snapshot(&cage));
    assert_eq!(
        fails(&cage, CageOp::Flip(FlipParameters { faces: vec![] })),
        CageError::TooFewElements { needed: 1 }
    );
}

#[test]
fn a_mirror_reflects_the_component_in_place_and_keeps_its_faces_outward() {
    let cage = box_cage([2.0, 1.0, 1.0], [2, 1, 1]);
    let plane = plane_through(Vec3::new(-1.0, 0.0, 0.0), Vec3::X);
    let first = face(&cage, 1);
    let mirrored = apply(
        &cage,
        CageOp::Mirror(MirrorParameters {
            faces: vec![first],
            plane,
        }),
    );
    // x becomes −2 − x; the volume stays positive because the faces are reversed.
    let extent = |cage: &Cage| {
        let xs: Vec<f64> = cage.vertices().map(|(_, v)| v.position().x).collect();
        (
            xs.iter().copied().fold(f64::INFINITY, f64::min),
            xs.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        )
    };
    assert_eq!(extent(&cage), (0.0, 2.0));
    assert_eq!(extent(&mirrored.cage), (-4.0, -2.0));
    assert!((mirrored.cage.signed_volume() - 2.0).abs() < 1e-12);
    assert_eq!(counts(&mirrored.cage), counts(&cage));
    // Twice gives the cage back, up to the rounding of the reflections.
    let back = apply(
        &mirrored.cage,
        CageOp::Mirror(MirrorParameters {
            faces: vec![first],
            plane,
        }),
    )
    .cage;
    let (before, after) = (snapshot(&cage), snapshot(&back));
    assert_eq!(before.faces, after.faces);
    assert_eq!(before.edges, after.edges);
    for (a, b) in before.vertices.iter().zip(&after.vertices) {
        assert!(a.1.dist(b.1) < 1e-12);
    }
    assert_eq!(
        fails(&cage, CageOp::Mirror(MirrorParameters { faces: vec![], plane })),
        CageError::TooFewElements { needed: 1 }
    );
}

#[test]
fn a_frozen_vertex_stays_when_its_component_is_mirrored() {
    let cage = box_cage([1.0, 1.0, 1.0], [1, 1, 1]);
    let pinned = vertex(&cage, 1);
    let frozen = apply(&cage, CageOp::Freeze(FreezeParameters { vertices: vec![pinned] })).cage;
    let plane = plane_through(Vec3::new(-1.0, 0.0, 0.0), Vec3::X);
    let mirrored = apply(
        &frozen,
        CageOp::Mirror(MirrorParameters {
            faces: vec![face(&cage, 1)],
            plane,
        }),
    );
    assert_eq!(mirrored.cage.vertex(pinned).position(), cage.vertex(pinned).position());
}

// ---------------------------------------------------------------------------------------------------------------------
// Every operation

#[test]
fn every_operation_gives_the_same_cage_when_it_is_run_again() {
    let cage = grid(3, 3, |i, j| 0.1 * (i * j) as f64);
    let v = |n: u32| vertex(&cage, n);
    let ops = [
        weld(vec![v(1), v(2)], WeldTarget::Centre),
        CageOp::Unweld(UnweldParameters {
            edges: vec![edge(&cage, 6, 10), edge(&cage, 10, 14)],
        }),
        delete(Elements {
            faces: vec![face(&cage, 5)],
            ..Elements::default()
        }),
        dissolve(vec![edge(&cage, 6, 7)], vec![]),
        collapse(vec![edge(&cage, 6, 7)]),
        spin(edge(&cage, 6, 10)),
        duplicate(
            vec![face(&cage, 5)],
            Motion::Translation {
                offset: Vec3::new(0.0, 0.0, 1.0),
            },
        ),
        CageOp::Detach(DetachParameters {
            faces: vec![face(&cage, 5)],
        }),
        CageOp::Flip(FlipParameters {
            faces: vec![face(&cage, 1)],
        }),
    ];
    for op in ops {
        let first = apply(&cage, op.clone());
        let second = apply(&cage, op.clone());
        assert_eq!(snapshot(&first.cage), snapshot(&second.cage), "{op:?}");
        assert_eq!(
            numbers_of(&first.cage, &first.created),
            numbers_of(&second.cage, &second.created),
            "{op:?}"
        );
        assert_eq!(
            numbers_of(&first.cage, &first.selection),
            numbers_of(&second.cage, &second.selection),
            "{op:?}"
        );
    }
}

#[test]
fn the_elements_an_operation_leaves_are_those_of_the_cage_it_returns() {
    let cage = grid(2, 2, |_, _| 0.0);
    let ops = [
        weld(vec![vertex(&cage, 1), vertex(&cage, 2)], WeldTarget::First),
        collapse(vec![edge(&cage, 5, 6)]),
        dissolve(vec![edge(&cage, 5, 6)], vec![]),
        spin(edge(&cage, 5, 6)),
        CageOp::Detach(DetachParameters {
            faces: vec![face(&cage, 4)],
        }),
    ];
    for op in ops {
        let applied = apply(&cage, op.clone());
        for &v in &applied.selection.vertices {
            assert!(applied.cage.try_vertex(v).is_some(), "{op:?}");
        }
        for &e in &applied.selection.edges {
            assert!(applied.cage.try_edge(e).is_some(), "{op:?}");
        }
        for &f in &applied.selection.faces {
            assert!(applied.cage.try_face(f).is_some(), "{op:?}");
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// Random sequences

/// The errors an operation reports for what the user asked for. A violated invariant of the result is none of them:
/// the operations name it as [`CageError::NotManifold`], and a cage that violates one is a bug.
fn is_a_failure_of_the_operation(error: &CageError) -> bool {
    !matches!(
        error,
        CageError::FaceTooFewCorners(_)
            | CageError::FaceRepeatsVertex { .. }
            | CageError::FaceVertexMissing { .. }
            | CageError::FaceSideWithoutEdge { .. }
            | CageError::EdgeEndsEqual(_)
            | CageError::EdgeVertexMissing { .. }
            | CageError::DuplicateEdge { .. }
            | CageError::EdgeWithoutFaces(_)
            | CageError::EdgeTooManyFaces(_)
            | CageError::VertexIsolated(_)
            | CageError::VertexNotAFan(_)
            | CageError::EdgeNotOriented(_)
    )
}

#[test]
fn random_sequences_of_operations_leave_a_valid_cage_or_fail_with_an_error_of_the_operation() {
    let mut succeeded = [0_usize; 10];
    for seed in 0..RANDOM_RUNS {
        random_run(seed, &mut succeeded);
    }
    assert!(
        succeeded.iter().all(|&n| n > 0),
        "every kind of operation succeeded at least once: {succeeded:?}"
    );
}

/// The number of random runs of operations: each starts from a box and applies [`RANDOM_STEPS`] operations.
const RANDOM_RUNS: u64 = 40;

/// The number of operations of a random run.
const RANDOM_STEPS: usize = 400;

/// One random run of operations on a cage, counting in `succeeded` how often each kind of operation gave a cage.
fn random_run(seed: u64, succeeded: &mut [usize; 10]) {
    let mut random = pm_numerics::SplitMix64::new(0x5eed_0000 + seed);
    let mut cage = Cage::new();
    for step in 0..RANDOM_STEPS {
        if cage.face_count() < 3 {
            cage = apply(&Cage::new(), CageOp::Box(box_parameters([2.0, 2.0, 2.0], [3, 3, 3]))).cage;
        }
        let vertices: Vec<CageVertexId> = cage.vertices().map(|(id, _)| id).collect();
        let edges: Vec<CageEdgeId> = cage.edges().map(|(id, _)| id).collect();
        let faces: Vec<CageFaceId> = cage.faces().map(|(id, _)| id).collect();
        let mut pick = |n: usize| random.below(n as u64) as usize;
        let kind = pick(10);
        let op = match kind {
            0 => {
                let [a, b] = cage.edge(edges[pick(edges.len())]).vertices();
                weld(vec![a, b], WeldTarget::Centre)
            }
            1 => collapse(vec![edges[pick(edges.len())]]),
            2 => dissolve(vec![edges[pick(edges.len())]], vec![]),
            3 => spin(edges[pick(edges.len())]),
            4 => delete(Elements {
                faces: vec![faces[pick(faces.len())]],
                ..Elements::default()
            }),
            5 => CageOp::Detach(DetachParameters {
                faces: vec![faces[pick(faces.len())]],
            }),
            6 => CageOp::Unweld(UnweldParameters {
                edges: (0..1 + pick(3)).map(|_| edges[pick(edges.len())]).collect(),
            }),
            7 => duplicate(
                vec![faces[pick(faces.len())]],
                Motion::Translation {
                    offset: Vec3::new(0.01, 0.0, 0.0),
                },
            ),
            8 => dissolve(vec![], vec![vertices[pick(vertices.len())]]),
            _ => {
                // A face detached and welded again by the distance: the vertices the detach doubled are one again.
                let detach = CageOp::Detach(DetachParameters {
                    faces: vec![faces[pick(faces.len())]],
                });
                if let Ok(detached) = cage.apply(&detach, &crate::NoGeometry) {
                    cage = detached.cage;
                }
                CageOp::WeldByDistance(WeldByDistanceParameters {
                    vertices: cage.vertices().map(|(id, _)| id).collect(),
                    distance: 1e-3,
                })
            }
        };
        match cage.apply(&op, &crate::NoGeometry) {
            Ok(applied) => {
                assert_eq!(applied.cage.check(), Ok(()), "seed {seed} step {step}: {op:?}");
                succeeded[kind] += 1;
                cage = applied.cage;
            }
            Err(error) => assert!(
                is_a_failure_of_the_operation(&error),
                "seed {seed} step {step}: {op:?} gave {error:?}"
            ),
        }
    }
}
