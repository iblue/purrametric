//! References as data: the kind of an object and the name it had when it was chosen. Features store them as
//! parameters, and a sketch stores them in its derivations from the model; resolving them against a state is the
//! business of the features, which know states.
//!
//! The data lie here, below sketch and features, so that a sketch can hold references without knowing the layers
//! that resolve them.

use crate::name::Name;

/// The kind of object a reference points at.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum EntityKind {
    /// A body.
    Body,
    /// A face.
    Face,
    /// An edge.
    Edge,
    /// A vertex.
    Vertex,
    /// A sketch.
    Sketch,
    /// An entity of a sketch.
    SketchEntity,
    /// A point of a sketch.
    SketchPoint,
    /// A region of a sketch.
    Region,
    /// A construction plane.
    Plane,
    /// A construction point.
    Point,
    /// A construction curve: the curve of a curve feature (a Helix, a Project Curve).
    Curve,
    /// A piece of a curve of a sketch: the curve between two neighbouring places where something that lies on it cuts it.
    SketchPiece,
    /// A piece of an edge: the edge between two neighbouring points that sketches put on it.
    EdgePiece,
    /// A point of a construction curve: its start, a joint between two of its pieces, or the end of an open one.
    CurvePoint,
}

/// A pointer at an object of a state: its kind and its name when it was chosen, or at its last refresh.
///
/// Invariant: `kind` is the kind of the object `name` named when the reference was made. Established by whoever
/// makes it from a state (the features), and by files that stored such a reference.
///
/// # Cost
/// The kind and a shared name, about 16 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct Reference {
    kind: EntityKind,
    name: Name,
}

impl Reference {
    /// The reference of kind `kind` to the object that was named `name` when the reference was made. Making a
    /// reference from a state, which checks that the object exists and can be found again, belongs to the features.
    ///
    /// # Preconditions
    /// `kind` and `name` are those of a reference made from a state (e.g. written to a file before, or the current
    /// name of the object the reference resolved to).
    pub fn restore(kind: EntityKind, name: Name) -> Reference {
        Reference { kind, name }
    }

    /// The kind of the referenced object.
    pub fn kind(&self) -> EntityKind {
        self.kind
    }

    /// The name of the object when the reference was made, or at its last refresh.
    pub fn name(&self) -> &Name {
        &self.name
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Token;

    #[test]
    fn a_restored_reference_keeps_its_kind_and_name() {
        let edge = Name::numbered(None, Token::Sketch, 2);
        let reference = Reference::restore(EntityKind::Edge, edge.clone());
        assert_eq!(reference.kind(), EntityKind::Edge);
        assert_eq!(reference.name(), &edge);
    }
}
