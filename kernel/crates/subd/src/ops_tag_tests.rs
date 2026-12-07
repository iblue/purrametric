//! Tests of the tags: Crease, Uncrease, Sharpness, Freeze and Unfreeze.

use std::sync::Arc;

use crate::ops_test_support::{apply, counts, edge_between, fails, snapshot};
use crate::test_support::grid;
use crate::{
    CageError, CageOp, CreaseParameters, FreezeParameters, Parameter, SHARPNESS_MAX, Sharpness, SharpnessParameters,
};

fn crease(edges: Vec<crate::CageEdgeId>, vertices: Vec<crate::CageVertexId>) -> CageOp {
    CageOp::Crease(CreaseParameters { edges, vertices })
}

fn uncrease(edges: Vec<crate::CageEdgeId>, vertices: Vec<crate::CageVertexId>) -> CageOp {
    CageOp::Uncrease(CreaseParameters { edges, vertices })
}

fn sharpness(edges: Vec<crate::CageEdgeId>, steps: f32) -> CageOp {
    CageOp::Sharpness(SharpnessParameters { edges, steps })
}

#[test]
fn a_crease_makes_edges_sharp_and_vertices_corners_and_selects_them() {
    let cage = grid(2, 2, |_, _| 0.0);
    let [a, b] = [(1, 2), (2, 3)].map(|(x, y)| {
        edge_between(
            &cage,
            cage.vertex_by_number(x).expect("a vertex"),
            cage.vertex_by_number(y).expect("a vertex"),
        )
    });
    let corner = cage.vertex_by_number(5).expect("a vertex");
    let applied = apply(&cage, crease(vec![a, b, a], vec![corner]));
    assert_eq!(applied.cage.edge(a).sharpness(), Sharpness::Crease);
    assert_eq!(applied.cage.edge(b).sharpness(), Sharpness::Crease);
    assert!(applied.cage.vertex(corner).is_corner());
    assert_eq!(applied.selection.edges, vec![a, b]);
    assert_eq!(applied.selection.vertices, vec![corner]);
    // Nothing else changed: the numbers of the elements are those they were.
    assert_eq!(counts(&applied.cage), counts(&cage));
    let others = snapshot(&applied.cage)
        .edges
        .iter()
        .filter(|e| e.2 == Sharpness::Smooth)
        .count();
    assert_eq!(others, cage.edge_count() - 2);
}

#[test]
fn an_uncrease_clears_every_kind_of_sharpness_and_the_corner_tag_and_undoes_a_crease() {
    let cage = grid(2, 2, |_, _| 0.0);
    let edge = edge_between(
        &cage,
        cage.vertex_by_number(4).expect("a vertex"),
        cage.vertex_by_number(5).expect("a vertex"),
    );
    let corner = cage.vertex_by_number(5).expect("a vertex");
    let creased = apply(&cage, crease(vec![edge], vec![corner])).cage;
    let smooth = apply(&creased, uncrease(vec![edge], vec![corner])).cage;
    assert_eq!(snapshot(&smooth), snapshot(&cage));
    // A semi-sharp edge is cleared as well, and an edge that is smooth stays so.
    let semi = apply(&cage, sharpness(vec![edge], 2.0)).cage;
    assert_eq!(semi.edge(edge).sharpness(), Sharpness::Semi(2.0));
    assert_eq!(
        apply(&semi, uncrease(vec![edge], vec![])).cage.edge(edge).sharpness(),
        Sharpness::Smooth
    );
    assert_eq!(
        snapshot(&apply(&cage, uncrease(vec![edge], vec![])).cage),
        snapshot(&cage)
    );
}

#[test]
fn a_semi_sharp_edge_has_the_steps_given_and_zero_makes_it_smooth() {
    let cage = grid(1, 1, |_, _| 0.0);
    let (edge, _) = cage.edges().next().expect("an edge");
    for steps in [0.25, 1.0, 2.5, SHARPNESS_MAX] {
        assert_eq!(
            apply(&cage, sharpness(vec![edge], steps)).cage.edge(edge).sharpness(),
            Sharpness::Semi(steps)
        );
    }
    let semi = apply(&cage, sharpness(vec![edge], 3.0)).cage;
    assert_eq!(
        apply(&semi, sharpness(vec![edge], 0.0)).cage.edge(edge).sharpness(),
        Sharpness::Smooth
    );
    assert_eq!(
        apply(&semi, sharpness(vec![edge], -0.0)).cage.edge(edge).sharpness(),
        Sharpness::Smooth
    );
    // A crease is replaced by the semi-sharp tag.
    let creased = apply(&cage, crease(vec![edge], vec![])).cage;
    assert_eq!(
        apply(&creased, sharpness(vec![edge], 1.5)).cage.edge(edge).sharpness(),
        Sharpness::Semi(1.5)
    );
}

#[test]
fn a_sharpness_outside_its_range_is_refused() {
    let cage = grid(1, 1, |_, _| 0.0);
    let (edge, _) = cage.edges().next().expect("an edge");
    for steps in [-0.5, SHARPNESS_MAX + 0.5, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert_eq!(
            fails(&cage, sharpness(vec![edge], steps)),
            CageError::ValueOutOfRange(Parameter::Sharpness),
            "{steps}"
        );
    }
}

#[test]
fn freezing_sets_the_flag_and_unfreezing_clears_it_and_both_leave_the_rest_alone() {
    let cage = grid(2, 1, |_, _| 0.0);
    let vertices = vec![
        cage.vertex_by_number(2).expect("a vertex"),
        cage.vertex_by_number(5).expect("a vertex"),
    ];
    let frozen = apply(
        &cage,
        CageOp::Freeze(FreezeParameters {
            vertices: vertices.clone(),
        }),
    );
    for &v in &vertices {
        assert!(frozen.cage.vertex(v).is_frozen());
    }
    assert_eq!(frozen.selection.vertices, vertices);
    assert_eq!(frozen.cage.vertices().filter(|(_, v)| v.is_frozen()).count(), 2);
    // Twice is once.
    assert_eq!(
        snapshot(
            &apply(
                &frozen.cage,
                CageOp::Freeze(FreezeParameters {
                    vertices: vertices.clone()
                })
            )
            .cage
        ),
        snapshot(&frozen.cage)
    );
    let thawed = apply(&frozen.cage, CageOp::Unfreeze(FreezeParameters { vertices }));
    assert_eq!(snapshot(&thawed.cage), snapshot(&cage));
}

#[test]
fn a_tag_leaves_the_index_of_the_topology_as_it_is() {
    let cage = grid(2, 2, |_, _| 0.0);
    let before = Arc::clone(cage.topology());
    let (edge, _) = cage.edges().next().expect("an edge");
    let vertex = cage.vertex_by_number(5).expect("a vertex");
    let ops = [
        crease(vec![edge], vec![vertex]),
        sharpness(vec![edge], 1.0),
        CageOp::Freeze(FreezeParameters { vertices: vec![vertex] }),
    ];
    for op in ops {
        let after = apply(&cage, op.clone()).cage;
        assert!(Arc::ptr_eq(&before, after.topology()), "{op:?}");
    }
}

#[test]
fn a_tool_without_elements_is_refused() {
    let cage = grid(1, 1, |_, _| 0.0);
    let empty = CageError::TooFewElements { needed: 1 };
    assert_eq!(fails(&cage, crease(vec![], vec![])), empty);
    assert_eq!(fails(&cage, uncrease(vec![], vec![])), empty);
    assert_eq!(fails(&cage, sharpness(vec![], 1.0)), empty);
    assert_eq!(
        fails(&cage, CageOp::Freeze(FreezeParameters { vertices: vec![] })),
        empty
    );
    assert_eq!(
        fails(&cage, CageOp::Unfreeze(FreezeParameters { vertices: vec![] })),
        empty
    );
}
