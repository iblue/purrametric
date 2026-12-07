//! The errors of the cage: the invariants a cage can violate and the failures of an operation on it.

use crate::ids::{CageEdgeId, CageFaceId, CageVertexId};

/// One of the invariants of a cage, numbered as the list that defines them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Invariant {
    /// Every face has at least 3 and at most [`FACE_SIDES_MAX`](crate::FACE_SIDES_MAX) distinct vertices; every edge
    /// has two distinct vertices; between two vertices there is at most one edge; every side of a face is an edge.
    Shape,
    /// Every edge has one or two faces. The faces around every vertex form one fan: a closed cycle, or one open run
    /// between two boundary edges. No isolated vertices or edges.
    Manifold,
    /// The two faces of an edge run through it in opposite directions.
    Oriented,
    /// Every vertex has at most [`VALENCE_MAX`](crate::VALENCE_MAX) edges.
    Valence,
    /// Every position is finite and inside the model space.
    Position,
    /// Every semi-sharp tag has a sharpness in (0, [`SHARPNESS_MAX`](crate::SHARPNESS_MAX)].
    Tags,
}

/// Which parameter of an operation an error is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Parameter {
    /// The length of a primitive, along the first axis of its frame.
    Length,
    /// The width of a primitive, along the second axis of its frame.
    Width,
    /// The height of a primitive, along the third axis of its frame.
    Height,
    /// The number of faces along the length.
    LengthFaces,
    /// The number of faces along the width.
    WidthFaces,
    /// The number of faces along the height.
    HeightFaces,
}

/// Why a cage violates an invariant or an operation on a cage fails. Every variant carries the handles of the elements
/// it concerns and no text: the user interface makes the text from the variant.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CageError {
    /// [`Invariant::Shape`]: the face has fewer than 3 corners.
    FaceTooFewCorners(CageFaceId),
    /// [`Invariant::Shape`]: the face has more than [`FACE_SIDES_MAX`](crate::FACE_SIDES_MAX) corners.
    FaceTooManyCorners(CageFaceId),
    /// [`Invariant::Shape`]: the face has the vertex twice among its corners.
    FaceRepeatsVertex {
        /// The face.
        face: CageFaceId,
        /// The vertex it visits twice.
        vertex: CageVertexId,
    },
    /// [`Invariant::Shape`]: a corner of the face is no vertex of the cage.
    FaceVertexMissing {
        /// The face.
        face: CageFaceId,
        /// The corner that is not a vertex of the cage.
        vertex: CageVertexId,
    },
    /// [`Invariant::Shape`]: the side of the face from its corner `side` to the next has no edge.
    FaceSideWithoutEdge {
        /// The face.
        face: CageFaceId,
        /// The position of the corner the side starts at.
        side: usize,
    },
    /// [`Invariant::Shape`]: the two ends of the edge are the same vertex.
    EdgeEndsEqual(CageEdgeId),
    /// [`Invariant::Shape`]: an end of the edge is no vertex of the cage.
    EdgeVertexMissing {
        /// The edge.
        edge: CageEdgeId,
        /// The end that is not a vertex of the cage.
        vertex: CageVertexId,
    },
    /// [`Invariant::Shape`]: two edges join the same two vertices.
    DuplicateEdge {
        /// The edge that comes later.
        edge: CageEdgeId,
        /// The edge before it.
        other: CageEdgeId,
    },
    /// [`Invariant::Manifold`]: no face has the edge as a side.
    EdgeWithoutFaces(CageEdgeId),
    /// [`Invariant::Manifold`]: more than two faces have the edge as a side.
    EdgeTooManyFaces(CageEdgeId),
    /// [`Invariant::Manifold`]: the vertex has no edge.
    VertexIsolated(CageVertexId),
    /// [`Invariant::Manifold`]: the faces around the vertex are not one fan (a closed cycle or one open run).
    VertexNotAFan(CageVertexId),
    /// [`Invariant::Oriented`]: the two faces of the edge run through it in the same direction.
    EdgeNotOriented(CageEdgeId),
    /// [`Invariant::Valence`]: the vertex has more than [`VALENCE_MAX`](crate::VALENCE_MAX) edges.
    ValenceTooHigh(CageVertexId),
    /// [`Invariant::Position`]: a coordinate of the vertex is not finite.
    PositionNotFinite(CageVertexId),
    /// [`Invariant::Position`]: the vertex lies outside the model space.
    PositionOutsideModel(CageVertexId),
    /// [`Invariant::Tags`]: the semi-sharp tag of the edge is outside (0, [`SHARPNESS_MAX`](crate::SHARPNESS_MAX)].
    SharpnessOutOfRange(CageEdgeId),
    /// An operation removed a frozen vertex.
    Frozen(CageVertexId),
    /// A length of a primitive is not a positive finite number.
    SizeNotPositive(Parameter),
    /// A number of faces of a primitive is zero or above [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX).
    CountOutOfRange(Parameter),
}

impl CageError {
    /// The invariant the error reports a violation of; empty for the failures of an operation.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{CageError, Invariant, Parameter};
    ///
    /// assert_eq!(CageError::SizeNotPositive(Parameter::Length).invariant(), None);
    /// ```
    pub fn invariant(&self) -> Option<Invariant> {
        match self {
            CageError::FaceTooFewCorners(_)
            | CageError::FaceTooManyCorners(_)
            | CageError::FaceRepeatsVertex { .. }
            | CageError::FaceVertexMissing { .. }
            | CageError::FaceSideWithoutEdge { .. }
            | CageError::EdgeEndsEqual(_)
            | CageError::EdgeVertexMissing { .. }
            | CageError::DuplicateEdge { .. } => Some(Invariant::Shape),
            CageError::EdgeWithoutFaces(_)
            | CageError::EdgeTooManyFaces(_)
            | CageError::VertexIsolated(_)
            | CageError::VertexNotAFan(_) => Some(Invariant::Manifold),
            CageError::EdgeNotOriented(_) => Some(Invariant::Oriented),
            CageError::ValenceTooHigh(_) => Some(Invariant::Valence),
            CageError::PositionNotFinite(_) | CageError::PositionOutsideModel(_) => Some(Invariant::Position),
            CageError::SharpnessOutOfRange(_) => Some(Invariant::Tags),
            CageError::Frozen(_) | CageError::SizeNotPositive(_) | CageError::CountOutOfRange(_) => None,
        }
    }
}
