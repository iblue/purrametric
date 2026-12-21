//! Deleting faces of bodies ([`crate::OperationsWorld::delete_faces`]): a body without one of its faces bounds no
//! material, so what remains of it are sheets, one per connected piece of its faces. An edge between a deleted face
//! and one that stays is a boundary edge of its sheet from then on, and joins no two faces tangentially.

use std::collections::BTreeSet;

use pm_topology::{BodyId, BodyKind, EdgeId, FaceId, VertexId, World};

use crate::product::sheet_bodies;

/// See [`crate::OperationsWorld::delete_faces`].
pub(crate) fn delete_faces(world: &mut World, faces: &[FaceId]) -> Vec<BodyId> {
    let mut bodies: Vec<BodyId> = faces.iter().map(|&f| world.face(f).body().id()).collect();
    bodies.sort_unstable();
    bodies.dedup();
    // The edges that keep a face: those of a deleted face whose other lane lies in a face that stays.
    let removed: BTreeSet<FaceId> = faces.iter().copied().collect();
    let kept: Vec<EdgeId> = faces
        .iter()
        .flat_map(|&face| world.face(face).lanes())
        .filter(|lane| {
            lane.partner()
                .is_some_and(|other| !removed.contains(&other.face().id()))
        })
        .map(|lane| lane.edge().id())
        .collect();
    for &face in faces {
        world.remove_face(face);
    }
    let mut boundary = BTreeSet::<VertexId>::new();
    for edge in kept {
        world.edge_mut(edge).set_smooth(false);
        boundary.extend(world.edge(edge).vertices().map(|v| v.id()));
    }
    // Two gaps can meet only at a Vertex. Each surviving fan needs its own boundary corner,
    // even when its Faces are still connected to the other fan elsewhere on the sheet.
    for vertex in boundary {
        world.separate_fans(vertex);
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
