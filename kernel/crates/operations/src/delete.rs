//! Deleting faces of bodies ([`crate::OperationsWorld::delete_faces`]): a body without one of its faces bounds no
//! material, so what remains of it are sheets, one per connected piece of its faces.

use pm_topology::{BodyId, BodyKind, FaceId, World};

use crate::product::sheet_bodies;

/// See [`crate::OperationsWorld::delete_faces`].
pub(crate) fn delete_faces(world: &mut World, faces: &[FaceId]) -> Vec<BodyId> {
    let mut bodies: Vec<BodyId> = faces.iter().map(|&f| world.face(f).body().id()).collect();
    bodies.sort_unstable();
    bodies.dedup();
    for &face in faces {
        world.remove_face(face);
    }
    let mut remaining = Vec::new();
    for body in bodies {
        if world.body(body).faces().next().is_none() {
            world.remove_body(body);
            continue;
        }
        world.body_mut(body).set_kind(BodyKind::Sheet);
        remaining.extend(sheet_bodies(world, body));
    }
    remaining
}
