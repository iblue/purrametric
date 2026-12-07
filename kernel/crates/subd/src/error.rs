//! The errors of the cage: the invariants a cage can violate and the failures of an operation on it.

use crate::cage::Element;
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
    // The parameters of the tools that edit the topology (Face, Extrude, Inset, Insert Loop, Offset Edges, Insert
    // Point, Subdivide, Bevel, Bridge, Fill Hole).
    /// A distance an operation moves things by, in millimetres.
    Distance,
    /// The width of a bevel, in millimetres.
    BevelWidth,
    /// A direction an operation moves along.
    Direction,
    /// A ratio along an edge or a face.
    Ratio,
    /// The number of segments of a bevel or a bridge.
    Segments,
    /// The number of loops an Insert Loop inserts.
    Loops,
    /// The number of points of a Face or an Insert Point.
    Points,
    /// The twist of a Bridge, in vertices.
    Twist,
    /// The number of vertices of the loop a hole is filled over: a face has at most
    /// [`FACE_SIDES_MAX`](crate::FACE_SIDES_MAX) corners and a vertex at most [`VALENCE_MAX`](crate::VALENCE_MAX) edges.
    LoopLength,
    /// The side `a` of a grid that fills a hole, in faces.
    GridSide,
    /// The corner of a hole at which a grid starts: a position in the loop.
    Corner,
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
    // The failures of the tools that edit the topology: Face, Extrude, Inset, Insert Loop, Offset Edges, Insert Point,
    // Subdivide, Bevel, Bridge and Fill Hole.
    /// An element the operation names is not in the cage.
    UnknownElement(Element),
    /// The operation needs at least one element and was given none.
    EmptySelection,
    /// A number the operation takes (a distance, a width, a ratio) is not finite.
    NotFinite(Parameter),
    /// A ratio the operation takes is outside the open interval of the ratios its tool accepts.
    RatioOutOfRange(Parameter),
    /// A direction the operation takes has length zero.
    ZeroDirection,
    /// The faces at the vertex that the operation moves along their mean normal have normals that cancel: there is no
    /// direction to move along.
    NoNormal(CageVertexId),
    /// The face has no normal: its area is zero within the linear resolution.
    FaceWithoutNormal(CageFaceId),
    /// The result would give an edge a third face, leave a face without its edge or make the faces around a vertex
    /// more than one fan; the element is where it first shows.
    NotManifold(Element),
    /// The result would make a face run through the edge in the same direction as the face beside it.
    Orientation(CageEdgeId),
    /// An edge of an Extrude of edges has two faces: only boundary edges are extruded.
    NotBoundary(CageEdgeId),
    /// The region the operation works on has no boundary edge: it is a whole closed component.
    NoBoundary,
    /// An inset would turn the face over (or an edge of its boundary round): its copies would cross.
    InsetTooLarge(CageFaceId),
    /// The edge has no quad beside it: no ring goes through it.
    NoRing(CageEdgeId),
    /// The ring through the edge passes the face twice, through both pairs of its opposite sides.
    RingCrossesItself(CageFaceId),
    /// The chosen side of the edge has no face: the edge is a boundary edge and the side is the empty one.
    NoFaceBeside(CageEdgeId),
    /// The chosen edges beside the face are not one run of consecutive sides that leaves two sides, or the offset of the
    /// face cannot be made.
    OffsetFace(CageFaceId),
    /// The splits Offset Edges makes on the edge, from its two ends, would meet or cross.
    OffsetTooLarge(CageEdgeId),
    /// The two points of a segment of an Insert Point have no face with both of them as corners (and not as
    /// neighbours).
    NoCommonFace([Element; 2]),
    /// Two points of Insert Point lie on one edge: the cut would run along the edge.
    SameEdge(CageEdgeId),
    /// An Insert Point names the same point twice in a row.
    RepeatedPoint(Element),
    /// An exact Subdivide was asked for faces that are not whole components: the component of the face has faces that
    /// are not chosen.
    ExactNeedsComponent(CageFaceId),
    /// A bevel is wider than the faces beside the edge allow.
    BevelTooLarge(CageEdgeId),
    /// A chosen edge of a Bevel has one face: a bevel is made between two faces.
    BevelBoundary(CageEdgeId),
    /// The two sides of a Bridge have different numbers of vertices.
    BridgeCounts {
        /// The number of vertices of the first side.
        first: usize,
        /// The number of vertices of the second side.
        second: usize,
    },
    /// The two sides of a Bridge are not of one kind: a loop and an open chain, or a set of faces whose boundary is not
    /// one loop, or a list of vertices that is no chain of boundary edges.
    BridgeKinds([Element; 2]),
    /// The edges given to Fill Hole are not one closed loop of boundary edges.
    NotALoop(CageEdgeId),
    /// The loop of a Fill Hole as a grid has a number of vertices that is not 2 (a + b) with a and b at least 1.
    GridCount(CageEdgeId),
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
            CageError::UnknownElement(_)
            | CageError::EmptySelection
            | CageError::NotFinite(_)
            | CageError::RatioOutOfRange(_)
            | CageError::ZeroDirection
            | CageError::NoNormal(_)
            | CageError::FaceWithoutNormal(_)
            | CageError::NotManifold(_)
            | CageError::Orientation(_)
            | CageError::NotBoundary(_)
            | CageError::NoBoundary
            | CageError::InsetTooLarge(_)
            | CageError::NoRing(_)
            | CageError::RingCrossesItself(_)
            | CageError::NoFaceBeside(_)
            | CageError::OffsetFace(_)
            | CageError::OffsetTooLarge(_)
            | CageError::NoCommonFace(_)
            | CageError::SameEdge(_)
            | CageError::RepeatedPoint(_)
            | CageError::ExactNeedsComponent(_)
            | CageError::BevelTooLarge(_)
            | CageError::BevelBoundary(_)
            | CageError::BridgeCounts { .. }
            | CageError::BridgeKinds(_)
            | CageError::NotALoop(_)
            | CageError::GridCount(_) => None,
        }
    }
}
