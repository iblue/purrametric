//! The IDs of the objects of the topology: one type per kind, so that e.g. a face ID cannot be used as a shell ID.
//!
//! Every ID stores `index + 1` in a `NonZeroU32`, so `Option<Id>` needs no tag of its own (4 instead of 8 bytes, e.g.
//! `start` and `end` of an edge). IDs are valid only in their world, there across all bodies.
//!
//! An ID names its object in the trace by kind and index ([`TraceObject`]); the conversions below are the one place
//! where that happens.

use pm_arena::Id;
use pm_trace::{TopologyKind, TraceObject};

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

/// `From<ID> for TraceObject` for every kind of ID, with the kind of the trace it names.
macro_rules! traced {
    ($($id:ident => $kind:ident),* $(,)?) => {
        $(
            impl From<$id> for TraceObject {
                fn from(id: $id) -> TraceObject {
                    TraceObject::new(TopologyKind::$kind, id.index())
                }
            }
        )*
    };
}

traced!(
    BodyId => Body,
    ShellId => Shell,
    FaceId => Face,
    LoopId => Loop,
    LaneId => Lane,
    EdgeId => Edge,
    VertexId => Vertex,
);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_id_names_its_object_in_the_trace() {
        assert_eq!(
            TraceObject::from(FaceId::from_index(7)),
            TraceObject::new(TopologyKind::Face, 7)
        );
        assert_eq!(
            TraceObject::from(EdgeId::from_index(0)),
            TraceObject::new(TopologyKind::Edge, 0)
        );
        assert_eq!(TraceObject::from(VertexId::from_index(3)).kind, TopologyKind::Vertex);
        assert_eq!(TraceObject::from(BodyId::from_index(1)).kind, TopologyKind::Body);
        assert_eq!(TraceObject::from(ShellId::from_index(1)).kind, TopologyKind::Shell);
        assert_eq!(TraceObject::from(LoopId::from_index(1)).kind, TopologyKind::Loop);
        assert_eq!(TraceObject::from(LaneId::from_index(1)).kind, TopologyKind::Lane);
    }
}
