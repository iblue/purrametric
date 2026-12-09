//! The smooth closure of faces ([`crate::OrientedWorld::smooth_closure`]): the faces joined to given faces through
//! chains of edges along which their faces meet smoothly, in the order they are reached.

use std::collections::{BTreeSet, VecDeque};

use pm_numerics::Box3;
use pm_topology::{FaceId, ShellId, World};

use crate::{OrientedLaneRef, OrientedShellRef};

/// The faces joined to a set of faces through chains of edges along which their faces meet smoothly.
///
/// Invariant: no face of the set is among them, and none twice; `adjacent` is the start of `reachable`. Established by
/// [`crate::OrientedWorld::smooth_closure`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SmoothNeighbours {
    /// The faces joined to a face of the set along a smooth edge, in the order of the set and of the lanes of each face.
    pub adjacent: Vec<FaceId>,
    /// Every face joined to the set through a chain of smooth edges, nearest first: `adjacent`, then the faces one edge
    /// farther, and so on.
    pub reachable: Vec<FaceId>,
}

/// See [`crate::OrientedWorld::smooth_closure`].
pub(crate) fn smooth_closure(world: &World, faces: &[FaceId]) -> SmoothNeighbours {
    let shells: BTreeSet<ShellId> = faces.iter().map(|&f| world.face(f).shell().id()).collect();
    let lever = shells
        .iter()
        .fold(Box3::empty(), |b, &s| b.union(&world.shell(s).space_box()))
        .diagonal();
    let mut seen: BTreeSet<FaceId> = faces.iter().copied().collect();
    let mut queue: VecDeque<FaceId> = faces.iter().copied().collect();
    let mut neighbours = SmoothNeighbours::default();
    // The set comes first in the queue: what its faces reach is adjacent.
    let mut from_set = faces.len();
    while let Some(face) = queue.pop_front() {
        for lane in world.face(face).lanes() {
            let Some(partner) = lane.partner() else { continue };
            let other = partner.face().id();
            if !seen.contains(&other) && lane.meets_smoothly(partner, lever) {
                seen.insert(other);
                if from_set > 0 {
                    neighbours.adjacent.push(other);
                }
                neighbours.reachable.push(other);
                queue.push_back(other);
            }
        }
        from_set = from_set.saturating_sub(1);
    }
    neighbours
}
