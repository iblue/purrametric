//! The IDs of the objects of the topology: one type per kind, so that e.g. a face ID cannot be used as a shell ID.
//!
//! Every ID stores `index + 1` in a `NonZeroU32`, so `Option<Id>` needs no tag of its own (4 instead of 8 bytes, e.g.
//! `start` and `end` of an edge). IDs are valid only in their world, there across all bodies.

pm_arena::define_id! {
    /// A body of a world.
    pub struct BodyId;
}

pm_arena::define_id! {
    /// A shell of a world.
    pub struct ShellId;
}

pm_arena::define_id! {
    /// A face of a world.
    pub struct FaceId;
}

pm_arena::define_id! {
    /// A loop of a world.
    pub struct LoopId;
}

pm_arena::define_id! {
    /// A lane of a world.
    pub struct LaneId;
}

pm_arena::define_id! {
    /// An edge of a world.
    pub struct EdgeId;
}

pm_arena::define_id! {
    /// A vertex of a world.
    pub struct VertexId;
}
