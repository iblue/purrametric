//! Tests of the steps `Cage::apply` takes around an operation: the frozen vertices.

use pm_numerics::Vec3;

use crate::test_support::cube;
use crate::{Cage, CageBuilder, CageError};

/// The cube with its first vertex frozen, and that vertex.
fn frozen_cube() -> (Cage, crate::CageVertexId) {
    let cage = cube();
    let (id, _) = cage.vertices().next().expect("a vertex");
    let mut builder = CageBuilder::new(&cage);
    builder.set_frozen(id, true);
    (builder.finish().cage, id)
}

#[test]
fn a_frozen_vertex_an_operation_moved_gets_its_position_back() {
    let (cage, frozen) = frozen_cube();
    let (free, _) = cage.vertices().nth(1).expect("a vertex");
    let mut builder = CageBuilder::new(&cage);
    builder.set_position(frozen, Vec3::new(5.0, 5.0, 5.0));
    builder.set_position(free, Vec3::new(6.0, 6.0, 6.0));
    let moved = builder.finish().cage;
    let restored = cage.restore_frozen(moved).expect("no vertex was removed");
    assert_eq!(restored.vertex(frozen).position(), cage.vertex(frozen).position());
    assert_eq!(
        restored.vertex(free).position(),
        Vec3::new(6.0, 6.0, 6.0),
        "a free vertex keeps its move"
    );
    assert!(restored.vertex(frozen).is_frozen());
}

#[test]
fn a_cage_without_a_moved_frozen_vertex_is_returned_as_it_is() {
    let (cage, _) = frozen_cube();
    let restored = cage.restore_frozen(cage.clone()).expect("nothing was removed");
    assert!(restored.vertices.same_version(&cage.vertices));
}

#[test]
fn an_operation_that_removed_a_frozen_vertex_fails() {
    let (cage, frozen) = frozen_cube();
    let mut after = cage.clone();
    after.vertices.remove(frozen);
    assert_eq!(cage.restore_frozen(after).err(), Some(CageError::Frozen(frozen)));
}

#[test]
fn a_vertex_that_is_not_frozen_may_go() {
    let cage = cube();
    let (id, _) = cage.vertices().next().expect("a vertex");
    let mut after = cage.clone();
    after.vertices.remove(id);
    assert!(cage.restore_frozen(after).is_ok());
}
