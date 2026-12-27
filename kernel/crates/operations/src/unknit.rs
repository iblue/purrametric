//! Taking Faces off their Bodies as sheets of their own ([`crate::OperationsWorld::unknit`]), the inverse of
//! [`crate::OperationsWorld::knit`]. No geometry changes: an Edge between two Faces that come apart becomes two on the
//! same Curve, one for each, and so does a Vertex, so that knitting the sheets joins them by identity.

use std::collections::BTreeSet;

use pm_naming::Name;
use pm_topology::{BodyId, BodyKind, FaceId, LaneId, World};

use crate::delete::remaining_sheets;
use crate::product::sheet_bodies;

/// See [`crate::OperationsWorld::unknit`].
pub(crate) fn unknit(world: &mut World, faces: &[FaceId], together: bool, name: impl Fn(&Name) -> Name) -> Vec<BodyId> {
    let chosen: BTreeSet<FaceId> = faces.iter().copied().collect();
    let mut bodies: Vec<BodyId> = faces.iter().map(|&f| world.face(f).body().id()).collect();
    bodies.sort_unstable();
    bodies.dedup();
    let mut sheets = Vec::new();
    let mut opened = Vec::new();
    for body in bodies {
        let mine: Vec<FaceId> = world
            .body(body)
            .faces()
            .map(|f| f.id())
            .filter(|f| chosen.contains(f))
            .collect();
        let parting = parting_lanes(world, &mine, together);
        // A sheet is connected, so that one without a parting Lane comes off whole: it is what is asked for already.
        if parting.is_empty() && world.body(body).kind() == BodyKind::Sheet {
            continue;
        }
        for lane in parting {
            part_at(world, lane);
        }
        let off = world.add_body(BodyKind::Sheet, name(world.body(body).name()));
        let shell = world.add_shell(off);
        for face in mine {
            world.move_face(face, shell);
        }
        sheets.extend(sheet_bodies(world, off));
        opened.push(body);
    }
    remaining_sheets(world, opened);
    sheets
}

/// The Lanes of `faces` along which they come apart: those whose partner lies in another Face, unless the Faces of both
/// are chosen and stay `together`. A seam, both Lanes of which lie in one Face, never parts.
///
/// # Preconditions
/// `faces` are all the chosen Faces of one Body.
///
/// # Cost
/// O(Lanes of the Faces · log(Faces)).
fn parting_lanes(world: &World, faces: &[FaceId], together: bool) -> Vec<LaneId> {
    let chosen: BTreeSet<FaceId> = faces.iter().copied().collect();
    faces
        .iter()
        .flat_map(|&face| world.face(face).lanes().map(move |lane| (face, lane)))
        .filter(|(face, lane)| {
            lane.partner().is_some_and(|partner| {
                let across = partner.face().id();
                across != *face && !(together && chosen.contains(&across))
            })
        })
        .map(|(_, lane)| lane.id())
        .collect()
}

/// Gives `lane` an Edge of its own, so that both Edges are boundary Edges, across which nothing is tangent. Does nothing
/// where the Lane is alone on its Edge already, because its partner came off before it.
fn part_at(world: &mut World, lane: LaneId) {
    if world.lane(lane).partner().is_none() {
        return;
    }
    let stays = world.lane(lane).edge().id();
    let off = world.detach_lane(lane);
    for edge in [stays, off] {
        world.edge_mut(edge).set_smooth(false);
    }
}
