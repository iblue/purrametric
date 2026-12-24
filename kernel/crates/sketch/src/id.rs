//! The IDs of the objects of a sketch and what a name of the sketch denotes.
//!
//! IDs are internal: they address the arenas of one sketch and its versions. To the outside every object has a name,
//! and the index of the sketch translates names into IDs.

pm_arena::define_id! {
    /// A point of a sketch.
    pub struct SketchPointId;
}

pm_arena::define_id! {
    /// An entity of a sketch: a line, a circle, an arc or a single point.
    pub struct EntityId;
}

pm_arena::define_id! {
    /// A constraint of a sketch, geometric or a dimension.
    pub struct ConstraintId;
}

pm_arena::define_id! {
    /// A derivation of a sketch: geometry taken from outside the sketch.
    pub struct DerivationId;
}

pm_arena::define_id! {
    /// A pattern of a sketch: entities repeated along a step or about a point.
    pub struct PatternId;
}

/// What a name of a sketch denotes, for the index name → ID.
///
/// # Cost
/// 8 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum SketchObject {
    /// A point.
    Point(SketchPointId),
    /// An entity.
    Entity(EntityId),
    /// A constraint.
    Constraint(ConstraintId),
    /// A derivation.
    Derivation(DerivationId),
    /// A pattern.
    Pattern(PatternId),
}
