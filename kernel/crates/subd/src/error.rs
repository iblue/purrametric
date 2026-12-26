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
    /// The symmetry of a component, if any, holds: its anchor face exists, the domain lies inside its fundamental
    /// domain, the vertices on a bounding plane or on the axis lie exactly on it, a vertex on the second half-plane of
    /// a radial symmetry is the exact turn of its partner on the first, and the expanded cage is a valid cage.
    Symmetry,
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
    /// The distance within which vertices count as one.
    Distance,
    /// The reach of a soft selection: a length, or a number of rings.
    Reach,
    /// A ratio along an edge.
    Ratio,
    /// The strength of a smoothing step.
    Strength,
    /// The number of smoothing steps.
    Steps,
    /// The sharpness of an edge.
    Sharpness,
    /// The motion of a transform: a number of it is not finite, or its axis is zero.
    Motion,
    /// The radius of a circle.
    Radius,
    /// The value a coordinate is set to.
    Coordinate,
    // The parameters of the tools that edit the topology (Face, Extrude, Inset, Insert Loop, Offset Edges, Insert
    // Point, Subdivide, Bevel, Bridge, Fill Hole).
    /// The width of a bevel, in millimetres.
    BevelWidth,
    /// A direction an operation moves along.
    Direction,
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
    // The parameters of the tools that need the surface of the cage or round shapes: Disc, Cylinder, Cone, Sphere,
    // Quadball, Torus, Thicken, Pull.
    /// The radius of the hole of a disc, in millimetres.
    InnerRadius,
    /// The radius of the end of a cone at its height, in millimetres.
    TopRadius,
    /// The radius of the tube of a torus, in millimetres.
    MinorRadius,
    /// The number of faces around the axis of a round shape.
    FacesAround,
    /// The number of faces along the axis of a round shape, or between its poles.
    FacesAlong,
    /// The number of rings of quads of a disc.
    Rings,
    /// The distance a vertex is moved off its target by Pull, or the thickness of Thicken, in millimetres.
    Offset,
    // The parameters of Slice and of the symmetry tools.
    /// A plane: the plane of a Slice, a mirror plane, a plane an operation is carried to.
    Plane,
    /// The list of mirror planes of a Mirror Symmetry: one to three.
    Planes,
    /// The axis of a Radial Symmetry.
    Axis,
    /// The number of sectors of a Radial Symmetry.
    Count,
    // The parameters of the tools that take Curves and Surfaces of other features.
    /// The chains of curves an Extrude Curves, a Revolve or a Sweep takes as profiles.
    Profiles,
    /// The path of a Sweep or a Pipe.
    Path,
    /// The second rail of a Sweep.
    Rail,
    /// The sections of a Loft.
    Sections,
    /// The target chain of curves of a Match.
    Target,
    /// The boundary chain of vertices a Match places.
    Chain,
    /// The sides of a Face a From Faces takes.
    Sides,
    /// The angle a Revolve turns by, in radians.
    Angle,
    /// The marked point of a profile swept along two rails.
    Mark,
    /// The distance an extrusion runs, in millimetres.
    Extent,
    /// The number of faces between the sections of a Loft.
    FacesBetween,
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
    /// A number of a parameter lies outside its range or is not finite.
    ValueOutOfRange(Parameter),
    /// The operation needs at least this many distinct elements of the kind it was given.
    TooFewElements {
        /// The least number of distinct elements the operation takes.
        needed: usize,
    },
    /// The result would not be a manifold surface with consistently oriented faces at the element: an edge would get
    /// three faces or two faces against each other, the faces around a vertex would fall into several fans, or a face
    /// would visit a vertex twice.
    NotManifold(Element),
    /// The two chains of a stitch have different numbers of vertices.
    StitchCounts {
        /// The number of vertices of the first chain.
        first: usize,
        /// The number of vertices of the second chain.
        second: usize,
    },
    /// The vertex occurs more than once where the operation needs distinct vertices.
    RepeatedVertex(CageVertexId),
    /// The two consecutive vertices of a chain are not joined by an edge.
    NotAChain {
        /// The vertex the step starts at.
        from: CageVertexId,
        /// The vertex the step should arrive at.
        to: CageVertexId,
    },
    /// The edge of a chain that has to lie on the boundary has two faces.
    NotBoundary(CageEdgeId),
    /// The edge has one face, but the operation needs an edge between two faces.
    NotInner(CageEdgeId),
    /// The cut of an unweld ends inside the surface at both ends of the edge, so that the edge keeps both of its
    /// faces: the cut needs a second chosen edge at one of its ends, or a boundary there.
    NotSeparated(CageEdgeId),
    /// The faces a dissolve joins would make a face whose boundary touches itself at the vertex, surrounds a hole
    /// through it, or has fewer than three vertices.
    WouldPinch(CageVertexId),
    /// The face beside the chain on the side the ratio asks for does not exist: the vertex lies on the boundary there.
    NoCrossingEdge(CageVertexId),
    /// The vertex is no end of the edge it is to slide along.
    VertexNotOnEdge {
        /// The vertex.
        vertex: CageVertexId,
        /// The edge.
        edge: CageEdgeId,
    },
    /// The points to fit have no best-fit plane, line or circle that the fit decides: they coincide, are collinear for
    /// a plane, or spread equally in the directions a line is to be chosen from.
    DegenerateFit,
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
    /// The result would make a face run through the edge in the same direction as the face beside it.
    Orientation(CageEdgeId),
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
    // The failures of the tools that need the surface of the cage: Interpolate, Pull, Thicken, and the round shapes.
    /// The cage has no surface at the element, so a tool that asks for limit points or normals cannot run: the
    /// conversion of the cage fails there (a vertex whose fan has no cap, faces whose cells close with a shift, a
    /// surface that folds or has no extent).
    NoSurface(Element),
    /// The targets cannot be reached with the vertices that are placed: after the least-squares solve the limit point of
    /// the vertex lies farthest from its target, farther than the linear resolution.
    Unreachable(CageVertexId),
    /// The targets of Pull in limit mode, the nearest points to the limit points, did not settle within the allowed rounds:
    /// the vertex whose target moved the most in the last round.
    PullDiverged(CageVertexId),
    /// The targets have no answer for the vertex: there is nothing to pull it to.
    NoTarget(CageVertexId),
    // The violations of the symmetry invariant and the failures of the symmetry tools.
    /// [`Invariant::Symmetry`]: no face has this number, so the symmetry has no component.
    SymmetryAnchorMissing(u32),
    /// [`Invariant::Symmetry`]: the face lies in a component that has another symmetry already.
    SymmetryOverlap(CageFaceId),
    /// [`Invariant::Symmetry`]: the vertex of a symmetric component lies outside its fundamental domain.
    SymmetryVertexOutside(CageVertexId),
    /// [`Invariant::Symmetry`]: the vertex lies within the linear resolution of a bounding plane or of the axis but
    /// not exactly on it.
    SymmetryVertexOffPlane(CageVertexId),
    /// [`Invariant::Symmetry`]: every corner of the face lies on one bounding plane, so the face would coincide with
    /// its own image.
    SymmetryFaceInPlane(CageFaceId),
    /// [`Invariant::Symmetry`], and the failure of Radial Symmetry: the vertex on a half-plane of a radial symmetry has
    /// no partner on the other half-plane, or is not the exact turn of its partner.
    SymmetryBroken(CageVertexId),
    /// [`Invariant::Symmetry`]: the expanded cage would not be a valid cage at this element of the domain: an edge
    /// on a bounding plane with two faces of the domain, faces that run against their images, a valence above the
    /// limit.
    SymmetryNotExpandable(Element),
    /// The planes of a Mirror Symmetry are not mutually perpendicular.
    PlanesNotPerpendicular,
    /// The operation joined components that have different symmetries; the face lies in the joined component.
    SymmetryConflict(CageFaceId),
    /// Nothing of the component is left in its fundamental domain: the component lies wholly beyond a bounding plane.
    NothingKept(CageFaceId),
    /// The component of the face has no symmetry.
    NoSymmetry(CageFaceId),
    /// The element names an image that its component does not have: an image other than the first of an element that
    /// is not in a symmetric component, or one beyond the size of the group.
    NoSuchImage(Element),
    /// A parameter of the operation cannot be carried into the frame of the source of the element it names: the
    /// group element turns the world axes of a coordinate into no axis, or reverses the sense of a grid.
    NotMappable(Parameter),
    /// The operation moves a whole component in place (Mirror) and the face lies in a component with a symmetry: the
    /// domain would leave its fundamental domain. Clear the symmetry first.
    SymmetricComponent(CageFaceId),
    // The failures of the tools that take Curves and Surfaces of other features.
    /// The length of the curves of the parameter did not converge, so it cannot be divided into equal parts.
    CurveNotMeasurable(Parameter),
    /// A face of the chain of curves of the parameter would be no longer than the linear resolution: the chain is too
    /// short for its count of faces.
    CurveTooShort(Parameter),
    /// The section of a Loft (its position in the list) is open where the first is closed or closed where it is open, or
    /// has another number of pieces between its kinks.
    SectionMismatch(usize),
    /// The points where a Loft passes through the sections coincide in some column, so no curve runs through them: the
    /// position of the first section of the pair.
    SectionsTouch(usize),
    /// A profile of a Revolve crosses the axis, or touches it other than at an end.
    CrossesAxis,
    /// The path of the parameter has no frame that carries a profile along it: a curve that is no curve of the sweeps of
    /// the kernel (a rational NURBS curve, a curve on a surface that is no helix), a closed path whose frame does not
    /// come back to the start with its tangent, or one whose frame comes back turned about it but that no twist about
    /// the tangent of the path closes (a corner that the frame does not turn at).
    PathUnsupported(Parameter),
    /// The motion of the rows (the frame that carries a profile along the path, the twist that closes a closed path, the
    /// scale and turn to a second rail) carries a point of the profile backwards through its plane, or to rest, or one
    /// piece forward in one place and backward in another, so the surface it sweeps folds over itself: a part of the
    /// profile reaches the centre of the motion (the centre of curvature of the path, the axis of a turn).
    SweepFolds,
    /// The marked point of a profile lies on the path, or the rail passes through the path: the profile cannot be scaled
    /// and turned to keep the point on the rail.
    RailDegenerate,
    /// The closed result encloses no volume beyond the linear resolution of its area, so it has no outside.
    ZeroVolume,
    /// The sides of a Face of From Faces (its position in the list) make no closed ring: one of them has no extent, or
    /// does not begin where the one before it ends.
    FaceNotClosed(usize),
    /// A side of a Face of From Faces (its position in the list) comes to rest in a point of its Surface, a pole, so it
    /// has no direction there.
    SideCollapses(usize),
    /// The four corners of a Face of From Faces (its position in the list) lie on one line of the parameter plane, so
    /// no grid spans the Face.
    CornersInLine(usize),
    /// No band runs between the two rims of a Face of From Faces (its position in the list) without folding over
    /// itself.
    RimsFold(usize),
    /// The vertex has more than one edge into the surface besides the chain, so it has no row of quads beside the
    /// boundary: a Match with continuity cannot place the row inward of it.
    NotARow(CageVertexId),
    /// The target of a Match has no extent between the points nearest to the two ends of the chain: they coincide on an
    /// open target.
    TargetEmpty,
    /// The surface beside the target gives no tangent plane at a point of the fitted chain.
    NoTangentPlane(CageVertexId),
    /// A Match of a whole boundary loop needs a target that is a closed loop without kinks, and has none.
    TargetMismatch,
    /// A place the shape of a tool is to pass through lies outside the model space or is not finite: the shape is too
    /// large or too far out.
    ShapeOutsideModel,
}

impl CageError {
    /// The elements the error names, in the order of the fields of the variant: what a message says the error is about.
    ///
    /// # Returns
    /// The elements of the cage the failed operation ran on (or that was checked); none for an error about a
    /// parameter or about the cage as a whole.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageError, CageOp, Element, NoGeometry, Placement};
    /// use pm_geometry::Frame;
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0, width: 1.0, height: 1.0, faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let vertex = cage.vertices().next().expect("a vertex").0;
    /// assert_eq!(CageError::Frozen(vertex).elements(), vec![Element::Vertex(vertex)]);
    /// assert!(CageError::EmptySelection.elements().is_empty());
    /// ```
    pub fn elements(&self) -> Vec<Element> {
        let (v, e, f) = (Element::Vertex, Element::Edge, Element::Face);
        match *self {
            CageError::FaceTooFewCorners(face)
            | CageError::FaceTooManyCorners(face)
            | CageError::FaceSideWithoutEdge { face, .. }
            | CageError::FaceWithoutNormal(face)
            | CageError::InsetTooLarge(face)
            | CageError::RingCrossesItself(face)
            | CageError::OffsetFace(face)
            | CageError::ExactNeedsComponent(face)
            | CageError::SymmetryOverlap(face)
            | CageError::SymmetryFaceInPlane(face)
            | CageError::SymmetryConflict(face)
            | CageError::NothingKept(face)
            | CageError::NoSymmetry(face)
            | CageError::SymmetricComponent(face) => vec![f(face)],
            CageError::FaceRepeatsVertex { face, vertex } | CageError::FaceVertexMissing { face, vertex } => {
                vec![f(face), v(vertex)]
            }
            CageError::EdgeEndsEqual(edge)
            | CageError::EdgeWithoutFaces(edge)
            | CageError::EdgeTooManyFaces(edge)
            | CageError::EdgeNotOriented(edge)
            | CageError::SharpnessOutOfRange(edge)
            | CageError::NotBoundary(edge)
            | CageError::NotInner(edge)
            | CageError::NotSeparated(edge)
            | CageError::Orientation(edge)
            | CageError::NoRing(edge)
            | CageError::NoFaceBeside(edge)
            | CageError::OffsetTooLarge(edge)
            | CageError::SameEdge(edge)
            | CageError::BevelTooLarge(edge)
            | CageError::BevelBoundary(edge)
            | CageError::NotALoop(edge)
            | CageError::GridCount(edge) => vec![e(edge)],
            CageError::EdgeVertexMissing { edge, vertex } => vec![e(edge), v(vertex)],
            CageError::VertexNotOnEdge { vertex, edge } => vec![v(vertex), e(edge)],
            CageError::DuplicateEdge { edge, other } => vec![e(edge), e(other)],
            CageError::VertexIsolated(vertex)
            | CageError::VertexNotAFan(vertex)
            | CageError::ValenceTooHigh(vertex)
            | CageError::PositionNotFinite(vertex)
            | CageError::PositionOutsideModel(vertex)
            | CageError::Frozen(vertex)
            | CageError::RepeatedVertex(vertex)
            | CageError::WouldPinch(vertex)
            | CageError::NoCrossingEdge(vertex)
            | CageError::NoNormal(vertex)
            | CageError::Unreachable(vertex)
            | CageError::PullDiverged(vertex)
            | CageError::NoTarget(vertex)
            | CageError::SymmetryVertexOutside(vertex)
            | CageError::SymmetryVertexOffPlane(vertex)
            | CageError::SymmetryBroken(vertex)
            | CageError::NotARow(vertex)
            | CageError::NoTangentPlane(vertex) => vec![v(vertex)],
            CageError::NotAChain { from, to } => vec![v(from), v(to)],
            CageError::NotManifold(element)
            | CageError::UnknownElement(element)
            | CageError::RepeatedPoint(element)
            | CageError::NoSurface(element)
            | CageError::SymmetryNotExpandable(element)
            | CageError::NoSuchImage(element) => vec![element],
            CageError::NoCommonFace(pair) | CageError::BridgeKinds(pair) => pair.to_vec(),
            CageError::SizeNotPositive(_)
            | CageError::CountOutOfRange(_)
            | CageError::ValueOutOfRange(_)
            | CageError::TooFewElements { .. }
            | CageError::StitchCounts { .. }
            | CageError::DegenerateFit
            | CageError::EmptySelection
            | CageError::NotFinite(_)
            | CageError::RatioOutOfRange(_)
            | CageError::ZeroDirection
            | CageError::NoBoundary
            | CageError::BridgeCounts { .. }
            | CageError::SymmetryAnchorMissing(_)
            | CageError::PlanesNotPerpendicular
            | CageError::NotMappable(_)
            | CageError::CurveNotMeasurable(_)
            | CageError::CurveTooShort(_)
            | CageError::SectionMismatch(_)
            | CageError::SectionsTouch(_)
            | CageError::CrossesAxis
            | CageError::PathUnsupported(_)
            | CageError::SweepFolds
            | CageError::RailDegenerate
            | CageError::ZeroVolume
            | CageError::FaceNotClosed(_)
            | CageError::SideCollapses(_)
            | CageError::CornersInLine(_)
            | CageError::RimsFold(_)
            | CageError::TargetEmpty
            | CageError::TargetMismatch
            | CageError::ShapeOutsideModel => Vec::new(),
        }
    }

    /// The numbers the error carries, in the order of the fields of the variant: counts, the number of a face. The
    /// position in a list is [`CageError::position`].
    ///
    /// # Examples
    /// ```
    /// use pm_subd::CageError;
    ///
    /// assert_eq!(CageError::StitchCounts { first: 3, second: 4 }.numbers(), vec![3.0, 4.0]);
    /// assert!(CageError::ZeroDirection.numbers().is_empty());
    /// ```
    pub fn numbers(&self) -> Vec<f64> {
        match *self {
            CageError::FaceSideWithoutEdge { side, .. } => vec![side as f64],
            CageError::TooFewElements { needed } => vec![needed as f64],
            CageError::StitchCounts { first, second } | CageError::BridgeCounts { first, second } => {
                vec![first as f64, second as f64]
            }
            CageError::SymmetryAnchorMissing(number) => vec![f64::from(number)],
            _ => Vec::new(),
        }
    }

    /// The position, from 0, of what the error is about in the list of the geometry the operation takes: a section of a
    /// Loft, a Face of From Faces. Whoever built the operation knows which object of the model it is.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::CageError;
    ///
    /// assert_eq!(CageError::RimsFold(2).position(), Some(2));
    /// assert_eq!(CageError::ZeroVolume.position(), None);
    /// ```
    pub fn position(&self) -> Option<usize> {
        match *self {
            CageError::SectionMismatch(at)
            | CageError::SectionsTouch(at)
            | CageError::FaceNotClosed(at)
            | CageError::SideCollapses(at)
            | CageError::CornersInLine(at)
            | CageError::RimsFold(at) => Some(at),
            _ => None,
        }
    }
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
            CageError::SymmetryAnchorMissing(_)
            | CageError::SymmetryOverlap(_)
            | CageError::SymmetryVertexOutside(_)
            | CageError::SymmetryVertexOffPlane(_)
            | CageError::SymmetryFaceInPlane(_)
            | CageError::SymmetryBroken(_)
            | CageError::SymmetryNotExpandable(_) => Some(Invariant::Symmetry),
            CageError::Frozen(_)
            | CageError::SizeNotPositive(_)
            | CageError::CountOutOfRange(_)
            | CageError::ValueOutOfRange(_)
            | CageError::TooFewElements { .. }
            | CageError::NotManifold(_)
            | CageError::StitchCounts { .. }
            | CageError::RepeatedVertex(_)
            | CageError::NotAChain { .. }
            | CageError::NotBoundary(_)
            | CageError::NotInner(_)
            | CageError::NotSeparated(_)
            | CageError::WouldPinch(_)
            | CageError::NoCrossingEdge(_)
            | CageError::VertexNotOnEdge { .. }
            | CageError::DegenerateFit
            | CageError::UnknownElement(_)
            | CageError::EmptySelection
            | CageError::NotFinite(_)
            | CageError::RatioOutOfRange(_)
            | CageError::ZeroDirection
            | CageError::NoNormal(_)
            | CageError::FaceWithoutNormal(_)
            | CageError::Orientation(_)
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
            | CageError::GridCount(_)
            | CageError::NoSurface(_)
            | CageError::Unreachable(_)
            | CageError::PullDiverged(_)
            | CageError::NoTarget(_)
            | CageError::PlanesNotPerpendicular
            | CageError::SymmetryConflict(_)
            | CageError::NothingKept(_)
            | CageError::NoSymmetry(_)
            | CageError::NoSuchImage(_)
            | CageError::NotMappable(_)
            | CageError::SymmetricComponent(_)
            | CageError::CurveNotMeasurable(_)
            | CageError::CurveTooShort(_)
            | CageError::SectionMismatch(_)
            | CageError::SectionsTouch(_)
            | CageError::CrossesAxis
            | CageError::PathUnsupported(_)
            | CageError::SweepFolds
            | CageError::RailDegenerate
            | CageError::ZeroVolume
            | CageError::FaceNotClosed(_)
            | CageError::SideCollapses(_)
            | CageError::CornersInLine(_)
            | CageError::RimsFold(_)
            | CageError::NotARow(_)
            | CageError::TargetEmpty
            | CageError::NoTangentPlane(_)
            | CageError::ShapeOutsideModel
            | CageError::TargetMismatch => None,
        }
    }
}

impl CageError {
    /// The failure of an operation that a violated invariant of its result stands for.
    ///
    /// An operation on the topology can produce what the user caused and the invariants forbid: the faces around a
    /// merged vertex fall into several fans, an edge gets a third face. Such a violation is an error of the operation
    /// that names the element, not a bug: the manifold and shape violations a tool can cause become
    /// [`CageError::NotManifold`], two faces that run through an edge in the same direction
    /// [`CageError::Orientation`]; every other error, the limits of the valence, of the sides of a face and of the model
    /// space included, is its own failure and stays as it is.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{CageBuilder, Cage, CageError};
    /// use pm_numerics::Vec3;
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let [a, b, c, d] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z].map(|p| builder.add_vertex(p));
    /// builder.add_face(&[a, b, c]);
    /// builder.add_face(&[a, b, d]);
    /// // Two faces through the side a b in the same direction.
    /// let violation = builder.finish().cage.check().expect_err("the faces run through the edge the same way");
    /// assert!(matches!(violation.into_failure(), CageError::Orientation(_)));
    /// ```
    pub fn into_failure(self) -> CageError {
        match self {
            CageError::EdgeTooManyFaces(edge)
            | CageError::EdgeWithoutFaces(edge)
            | CageError::DuplicateEdge { edge, .. } => CageError::NotManifold(Element::Edge(edge)),
            CageError::EdgeNotOriented(edge) => CageError::Orientation(edge),
            CageError::VertexNotAFan(vertex) => CageError::NotManifold(Element::Vertex(vertex)),
            CageError::FaceRepeatsVertex { face, .. } => CageError::NotManifold(Element::Face(face)),
            other => other,
        }
    }
}
