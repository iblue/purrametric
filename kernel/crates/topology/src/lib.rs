//! Topology: how the parts of a model hang together, not their shape; the shape is the geometry the objects refer
//! to.
//!
//! ```text
//! World
//!  └─ Body
//!      └─ Shell
//!          └─ Face ─────────── Surface
//!              └─ Loop
//!                  └─ Lane ─── PCurve
//!                      └─ Edge ─── Curve
//!                          └─ Vertex ─── point
//! ```
//!
//! # Rules
//!
//! - **Only manifold solids and sheets.** An edge has at most two lanes; there are no wire bodies. A solid's shells
//!   are closed; a sheet has one shell, open or closed.
//! - **No seam edges on periodic surfaces.** Edges without vertices (ring edges), faces without loops and faces with
//!   several loops that are not "outer boundary and holes" are allowed; the cases of periodic surfaces are handled
//!   once, in the geometry and the algorithms, not in every operation.
//! - **Topological decisions are combinatorial**: comparing IDs, counting lanes, following references, never numbers
//!   with a tolerance. The first shell of a body is the outer one; whoever creates or moves a shell decides that.
//! - **Stored without pointers**: all objects live in arenas in the [`World`], one per kind, and refer to each other
//!   by typed IDs. References downwards are short ordered lists inside the object ([`pm_arena::SmallList`]), upwards
//!   single IDs. Every relation is stored in both directions, except shell → faces (see [`Shell`]), and changed only by
//!   the methods of the world, which keep both directions together and remove in cascade.
//! - **Versions are immutable**: a feature clones the world (O(1)) and its operations write into the clone.
//! - **Names** sit at bodies, faces, edges and vertices. The topology copies them and never derives them from the
//!   surroundings; bodies and faces get theirs on creation, edges and vertices at the end of the feature.
//!
//! # Bugs
//!
//! A violated local invariant is a bug: the method raises [`pm_errors::BugKind::LocalInvariant`] with the names of
//! the objects concerned, and the boundary at the feature catches it, as an access to a removed ID
//! ([`pm_errors::BugKind::InvalidId`] from the arena).

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod chains;
mod check;
mod copy;
mod handles;
mod ids;
mod merge;
mod model_face;
mod objects;
mod remove;
mod spec;
mod split;
mod structure;
mod transform;
mod world;

pub use chains::EdgeChain;
pub use check::{CheckError, CheckScope};
pub use copy::BodyCopy;
pub use handles::{
    BodyMut, BodyRef, EdgeMut, EdgeRef, FaceMut, FaceRef, FacesByName, GenusError, LaneMut, LaneRef, LoopRef,
    PatchCover, ShellRef, VertexMut, VertexRef,
};
pub use ids::{BodyId, EdgeId, FaceId, LaneId, LoopId, ShellId, VertexId};
pub use model_face::ModelFace;
pub use objects::{
    BlendCall, BlendEdge, BlendKind, BlendSide, Body, BodyKind, Closedness, CornerStyle, Direction, Edge, Face, Facing,
    Lane, Loop, MixedOrder, OverflowPolicy, Shell, TangentEnds, Vertex,
};
pub use spec::{LanePos, LaneSpec, LoopSpec};
pub use split::{LoopReroute, OccupiedLane};
pub use transform::ImageError;
pub use world::World;

/// Loops inside a face without heap. On average 1.2 loops per face: an outer one, rarely a hole. With two slots the
/// list costs 24 bytes, as much as a heap array. Estimated on typical mechanical parts.
pub const FACE_LOOPS_INLINE: usize = 2;

/// Lanes inside a loop without heap. On average 4 to 5 lanes per loop; 8 covers a rectangle with four fillets. Costs
/// 40 instead of 24 bytes; with 4 the loop would stay smaller, but every pentagonal face would live on the heap.
pub const LOOP_LANES_INLINE: usize = 8;

/// Edges inside a vertex without heap. At almost every vertex three edges meet. Four slots cost 24 bytes, as much as a
/// heap array.
pub const VERTEX_EDGES_INLINE: usize = 4;

/// Shells inside a body without heap: one outer shell, rarely a cavity.
pub const BODY_SHELLS_INLINE: usize = 2;

#[cfg(test)]
mod tests;
