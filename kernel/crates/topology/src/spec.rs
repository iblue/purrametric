//! Loops, lanes and faces before they are created: the values `World::add_face` takes, and the planned face of
//! operations that split and classify a face before it is decided whether it is created.

use pm_geometry::{PCurve, Surface};

use crate::ids::EdgeId;
use crate::objects::{Direction, Facing};

/// A lane before it exists: its edge, direction and curve in the parameter plane. Holds no IDs of loops and lanes,
/// because those exist only after `World::add_face`.
///
/// # Cost
/// About 80 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct LaneSpec {
    /// The edge the lane runs through.
    pub edge: EdgeId,
    /// Whether the lane runs along the edge or against it.
    pub direction: Direction,
    /// The edge in the parameter plane of the surface, in the direction of the edge and with its parameter.
    pub pcurve: PCurve,
}

/// A loop before it exists.
///
/// Invariant (checked by `World::add_face`): each lane ends at the vertex at which the next begins; a loop of one
/// lane has a ring edge or a closed edge.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct LoopSpec {
    /// The lanes in the direction of travel, like `Loop::lanes`.
    pub lanes: Vec<LaneSpec>,
}

/// The place of a lane in the loops of a face or a planned face: `loops[loop].lanes[index]`. Valid as long as the
/// face is unchanged.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct LanePos {
    /// The index of the loop.
    pub r#loop: usize,
    /// The index of the lane in the loop.
    pub index: usize,
}

/// A face before it is created: what `World::add_face` takes besides shell, name and blend.
///
/// Invariant as for a created face: in every loop each lane ends at the vertex at which the next begins; a loop of
/// one lane has a ring edge or a closed edge. Established by the caller that builds it. The methods that split a
/// planned face (as the methods of the world split a created one) join with the operations that need them.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceSpec {
    /// The surface.
    pub surface: Surface,
    /// Whether the normal of the surface points out of the material.
    pub facing: Facing,
    /// The loops.
    pub loops: Vec<LoopSpec>,
}
