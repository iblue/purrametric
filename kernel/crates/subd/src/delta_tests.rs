//! Tests of the difference between two versions of a cage.

use pm_arena::ArenaChange;
use pm_numerics::Vec3;

use crate::ops_test_support::apply;
use crate::test_support::{box_parameters, grid, grid_vertex};
use crate::{Cage, CageOp, Elements, Motion, TransformParameters, TransformSpace};

#[test]
fn a_move_changes_the_moved_vertices_and_nothing_else() {
    let before = grid(3, 3, |_, _| 0.0);
    let moved = [grid_vertex(&before, 3, 1, 1), grid_vertex(&before, 3, 2, 2)];
    let op = CageOp::Transform(TransformParameters {
        elements: Elements {
            vertices: moved.to_vec(),
            ..Elements::default()
        },
        motion: Motion::Translation { offset: Vec3::Z },
        soft: None,
        space: TransformSpace::World,
    });
    let after = apply(&before, op).cage;
    let changes = after.changes_since(&before).expect("versions of one cage");
    let mut expected: Vec<_> = moved.iter().map(|&v| ArenaChange::Changed(v)).collect();
    expected.sort_by_key(|change| match change {
        ArenaChange::Added(id) | ArenaChange::Removed(id) | ArenaChange::Changed(id) => *id,
    });
    assert_eq!(changes.vertices, expected);
    assert!(changes.edges.is_empty() && changes.faces.is_empty());
    assert!(after.changes_since(&after).expect("itself").is_empty());
}

#[test]
fn a_new_component_adds_elements_and_the_reverse_removes_them_again() {
    let before = grid(1, 1, |_, _| 0.0);
    let after = apply(&before, CageOp::Box(box_parameters([1.0, 1.0, 1.0], [1, 1, 1]))).cage;
    let added = after.changes_since(&before).expect("versions of one cage");
    assert_eq!((added.vertices.len(), added.edges.len(), added.faces.len()), (8, 12, 6));
    assert!(added.vertices.iter().all(|c| matches!(c, ArenaChange::Added(_))));
    let removed = before.changes_since(&after).expect("versions of one cage");
    assert!(removed.faces.iter().all(|c| matches!(c, ArenaChange::Removed(_))));
    assert_eq!(removed.faces.len(), 6);
}

#[test]
fn cages_of_different_families_have_no_known_difference() {
    let one = grid(1, 1, |_, _| 0.0);
    let other = grid(1, 1, |_, _| 0.0);
    assert!(one.changes_since(&other).is_none());
    let rebuilt = Cage::from_content(&one.content()).expect("resolves");
    assert!(rebuilt.changes_since(&one).is_none());
}
