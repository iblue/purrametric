//! Oriented geometry of a face before its loops are inserted into the world.

use pm_geometry::Surface;
use pm_numerics::{Box2, Vec2};
use pm_topology::{Facing, LaneSpec, LoopSpec, World};

/// A borrowed surface, facing and planned loops over edges that already exist in a world.
///
/// Invariants: the edges belong to `world`, their curves agree with the lane curves on `surface`, and each loop is
/// an aligned chain with its intended face on the left. The operation planning the face establishes these
/// invariants; borrowing keeps all inputs unchanged. Loops may overlap before trimming is finished, so a plan is no
/// certificate of a valid face. No face, shell or name is required before the topology is committed.
///
/// # Cost
/// References to the world and surface, a loop slice and a facing; no allocation or ownership of geometry.
#[derive(Clone, Copy)]
pub struct PlannedFace<'w> {
    world: &'w World,
    surface: &'w Surface,
    facing: Facing,
    loops: &'w [LoopSpec],
}

impl<'w> PlannedFace<'w> {
    /// Borrows a face's geometry and planned boundary.
    ///
    /// # Preconditions
    /// The edges exist in `world`; their lane curves lie on `surface`; each loop is an aligned chain, running with
    /// the face on its left for `facing`. Without loops the face covers the surface.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn new(world: &'w World, surface: &'w Surface, facing: Facing, loops: &'w [LoopSpec]) -> Self {
        Self {
            world,
            surface,
            facing,
            loops,
        }
    }

    /// The world containing the boundary edges, unchanged while the plan is borrowed.
    ///
    /// # Preconditions
    /// None beyond the plan invariants.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn world(self) -> &'w World {
        self.world
    }

    /// The surface of the planned face.
    ///
    /// # Preconditions
    /// None beyond the plan invariants.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn surface(self) -> &'w Surface {
        self.surface
    }

    /// The facing against the surface normal.
    ///
    /// # Preconditions
    /// None beyond the plan invariants.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn facing(self) -> Facing {
        self.facing
    }

    /// The planned loops in their supplied order.
    ///
    /// # Preconditions
    /// None beyond the plan invariants.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn loops(self) -> &'w [LoopSpec] {
        self.loops
    }

    /// The range of all lane curves, or the principal region of the surface without loops.
    ///
    /// # Preconditions
    /// None beyond the plan invariants.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// O(lanes), a bounding box of each lane curve over its edge range.
    pub fn uv_box(self) -> Box2 {
        super::spec_uv_box(self.world, self.surface, self.loops)
    }

    /// The lane tangent in the parameter plane, with the face to its left, as for a created lane.
    ///
    /// # Preconditions
    /// `lane` is a lane of this plan and `t` belongs to its edge range.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// One derivative evaluation.
    pub fn uv_tangent(self, lane: &LaneSpec, t: f64) -> Vec2 {
        super::face_uv_tangent(&lane.pcurve, self.facing, lane.direction, t)
    }

    /// The signed curvature in the direction of the oriented lane tangent; empty for a vanishing tangent.
    ///
    /// # Preconditions
    /// `lane` is a lane of this plan and `t` belongs to its edge range.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// One evaluation of the first two derivatives.
    pub fn uv_curvature(self, lane: &LaneSpec, t: f64) -> Option<f64> {
        super::face_uv_curvature(&lane.pcurve, self.facing, lane.direction, t)
    }
}
