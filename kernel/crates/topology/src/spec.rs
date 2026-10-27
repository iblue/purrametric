//! Loops and lanes before they are created: the values `World::add_face` takes, and the loops planned for a created
//! face that operations split and classify before it is decided whether they are created.
//!
//! Deviation: no planned face of its own (a surface, a facing and loops, with a reading handle), because every
//! operation so far plans loops on the surface of a created face, which the face algorithms read as that face with
//! the planned loops. A planned face on a surface of its own joins with the blend, the first operation that
//! classifies faces before it creates their surfaces; until then it would be a second representation of a planned
//! face without a user.

use pm_geometry::PCurve;

use crate::ids::EdgeId;
use crate::objects::Direction;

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
