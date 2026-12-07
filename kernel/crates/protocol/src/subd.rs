//! The open cage of a SubD feature on the wire: the elements of a cage, the operations of its tools, the selection
//! queries, and the view the UI gets.
//!
//! A cage is edited in a mode, as a sketch is. The UI opens the cage of a `Subd` feature, sends operations in batches
//! and receives a [`SubdView`]: the cage in typed buffers and the meshes of the faces of its surface, each time as a
//! difference against what the UI holds.
//!
//! Rules of the format:
//! - **Elements of the cage are no names.** A vertex, an edge or a face of the cage is a [`SubdElement`]: its kind, its
//!   persistent number (the number its name is made of) and its image (the element of the symmetry group of its
//!   component that maps the element of the fundamental domain to it; 0 for the domain itself and for a cage without
//!   symmetry). No id of the kernel crosses the wire. A name node per element would cost about a hundred bytes and a
//!   JSON object for each of up to 10⁵ elements of an answer; a [`crate::NameId`] is made only for what is referred to
//!   outside the mode, such as the targets of a Pull.
//! - **Geometry is plain numbers** in world coordinates: points and vectors as `[f64; 3]`, planes, axes and frames as a
//!   [`FrameView`] (a plane is the plane z = 0 of its frame, its normal the z axis).
//! - **An answer is a difference.** [`SubdView`] lists the elements that are new or changed and those that are gone;
//!   `reset` says that the UI drops everything it holds of the cage first.
//! - **Errors are codes with data** ([`SubdErrorView`]): the path of the variant, the elements it names and the
//!   numbers it carries. The kernel sends no text.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::envelope::{F32Buffer, U32Buffer};
use crate::name::NameId;
use crate::sketch::FrameView;

/// The kind of an element of a cage.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SubdKind {
    /// A vertex.
    Vertex,
    /// An edge.
    Edge,
    /// A face.
    Face,
}

/// An element of the cage shown, by the number that names it and its image under the symmetry of its component.
///
/// Invariant: `number` is the persistent number of an element of the fundamental domain of the cage (the number the
/// name of the element is made of), `image` is below the size of the symmetry group of its component (0 without
/// symmetry). The element a request names must be one the last view listed; the kernel refuses another with
/// `Request.UnknownElement`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdElement {
    /// Whether it is a vertex, an edge or a face.
    pub kind: SubdKind,
    /// Its number.
    pub number: u32,
    /// Its image: the element of the symmetry group that maps its source in the fundamental domain to it. Where several
    /// group elements give one element (a vertex on a mirror plane is its own image under the reflection at it) the
    /// image is the smallest.
    pub image: u16,
}

/// Where the origin of the frame of a primitive lies on it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SubdAnchor {
    /// The frame's origin is the centre of the primitive's footprint in the frame's plane.
    Centre,
    /// The frame's origin is a corner of the footprint.
    Corner,
}

/// Where and how a primitive stands: the frame of its footprint and the anchor on it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdPlacement {
    /// The frame: the primitive lies in its x and y directions and rises along its z axis.
    pub frame: FrameView,
    /// Where the frame's origin lies on the footprint.
    pub anchor: SubdAnchor,
}

/// A motion of the vertices of a tool.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdMotion {
    /// A translation.
    Translation {
        /// The offset, in mm.
        offset: [f64; 3],
    },
    /// A rotation about an axis.
    Rotation {
        /// A point of the axis, in mm.
        pivot: [f64; 3],
        /// The direction of the axis; not zero.
        axis: [f64; 3],
        /// The angle, in rad, counter-clockwise looking against the axis.
        angle: f64,
    },
    /// A scaling along the axes of a frame about its origin.
    Scaling {
        /// The frame whose origin is the centre and whose axes are the directions of the factors.
        frame: FrameView,
        /// The factors along its x, y and z axes.
        factors: [f64; 3],
    },
}

/// How the weight of a soft selection falls with the distance from the selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SubdFalloff {
    /// 1 − d.
    Linear,
    /// 1 − 3 d² + 2 d³.
    Smooth,
    /// √(1 − d²).
    Bulge,
}

/// How far a soft selection reaches.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdReach {
    /// A length along the edges of the cage, in mm.
    Length {
        /// The length.
        value: f64,
    },
    /// A number of rings of vertices around the selection.
    Rings {
        /// The number.
        count: u32,
    },
}

/// The vertices that follow a transformed selection by a weight.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdSoftSelection {
    /// How far the selection reaches.
    pub reach: SubdReach,
    /// How the weight falls.
    pub falloff: SubdFalloff,
}

/// A line in space.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdLine {
    /// A point of the line, in mm.
    pub origin: [f64; 3],
    /// Its direction; not zero.
    pub direction: [f64; 3],
}

/// A coordinate that Set Position sets.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdCoordinate {
    /// A value, in mm.
    Value {
        /// The value.
        value: f64,
    },
    /// The mean of the selected vertices.
    Mean,
}

/// Where along an edge or from where the target of a Slide lies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdSlideTarget {
    /// The vertices of a chain of edges, each sliding along the edge that crosses the chain there.
    Chain {
        /// The vertices of the chain in order.
        vertices: Vec<SubdElement>,
    },
    /// One vertex, along a named edge.
    Vertex {
        /// The vertex.
        vertex: SubdElement,
        /// The edge, one of whose ends it is.
        edge: SubdElement,
    },
}

/// Where the vertices of a Weld meet.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SubdWeldTarget {
    /// At the first vertex listed.
    First,
    /// At the last vertex listed.
    Last,
    /// At the centre of the vertices.
    Centre,
}

/// Where the paired vertices of a Stitch meet.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SubdStitchPosition {
    /// At the vertex of the first chain.
    First,
    /// At the vertex of the second chain.
    Second,
    /// Midway.
    Middle,
}

/// Whether the faces chosen are one region or each alone.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SubdGrouping {
    /// The connected faces are one region.
    Region,
    /// Every face is its own region.
    PerFace,
}

/// The direction an Extrude of faces pushes along.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdExtrudeDirection {
    /// Along the mean normal of the faces at each vertex.
    Normal,
    /// Along one direction.
    Fixed {
        /// The direction; not zero.
        direction: [f64; 3],
    },
}

/// The direction an Extrude of boundary edges pushes along.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdEdgeDirection {
    /// Out of the surface, along the normal of the face beside the edge.
    Outward,
    /// Along one direction.
    Fixed {
        /// The direction; not zero.
        direction: [f64; 3],
    },
}

/// A corner of the face a Face tool makes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdFacePoint {
    /// A vertex of the cage.
    Vertex {
        /// The vertex.
        vertex: SubdElement,
    },
    /// A new vertex at a position.
    Position {
        /// The position, in mm.
        position: [f64; 3],
    },
}

/// How far an Inset reaches in.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdInsetAmount {
    /// A distance measured in the face from the edge, in mm.
    Distance {
        /// The distance.
        value: f64,
    },
    /// A ratio of the way to the middle of the face.
    Ratio {
        /// The ratio.
        value: f64,
    },
}

/// How the loops of an Insert Loop are spaced.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdLoopSpacing {
    /// At equal fractions of the ring edges.
    Equal,
    /// Centred on a ratio, at even distances from it.
    Around {
        /// The ratio of the first end of the picked edge, 0 to 1.
        ratio: f64,
    },
}

/// A point of an Insert Point.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdCagePoint {
    /// A vertex of the cage.
    Vertex {
        /// The vertex.
        vertex: SubdElement,
    },
    /// A point on an edge.
    OnEdge {
        /// The edge.
        edge: SubdElement,
        /// The ratio from its first end, 0 to 1.
        ratio: f64,
    },
}

/// Which refinement step a Subdivide does.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SubdSubdivideKind {
    /// The cage vertices stay; the surface changes.
    Simple,
    /// The cage vertices move as the refinement moves them; the surface stays.
    Exact,
}

/// How a Fill Hole fills the loop.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdHoleFill {
    /// As one face.
    Face,
    /// As a fan of triangles around a new vertex.
    Fan,
    /// As a grid of quads.
    Grid {
        /// The number of faces along the first side of the grid.
        a: u32,
        /// The position in the loop of the corner the grid starts at.
        corner: u32,
    },
}

/// One side of a Bridge.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdBridgeSide {
    /// A chain of boundary vertices.
    Chain {
        /// The vertices in order.
        vertices: Vec<SubdElement>,
    },
    /// A set of faces, which are removed; their boundary loop is the side.
    Faces {
        /// The faces.
        faces: Vec<SubdElement>,
    },
}

/// The sides an Offset Edges works on.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdOffsetSide {
    /// Both faces beside each edge.
    Both,
    /// The faces named.
    Faces {
        /// The faces.
        faces: Vec<SubdElement>,
    },
}

/// Which side of the plane a Slice keeps.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SubdSliceKeep {
    /// Both sides.
    Both,
    /// The side the normal of the plane points to.
    Front,
    /// The other side.
    Back,
}

/// An operation on the open cage: the wire form of one tool, with the parameters of the tool. A batch of operations
/// is applied in order, all or none.
///
/// Elements are the elements the last view listed; lists of elements name a kind each, and an element of another kind
/// is refused with `Request.WrongKind`. Every number is finite, else the request is refused with
/// `Request.NotFinite`; lengths are in mm, angles in rad, ratios from 0 to 1.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdOp {
    /// A closed box of quads, added as a component.
    Box {
        /// Where it stands.
        placement: SubdPlacement,
        /// Its size along the x axis of the frame.
        length: f64,
        /// Its size along the y axis.
        width: f64,
        /// Its size along the z axis.
        height: f64,
        /// The faces along each axis.
        faces: [u32; 3],
    },
    /// An open rectangle of quads, added as a component.
    Plane {
        /// Where it lies.
        placement: SubdPlacement,
        /// Its size along the x axis of the frame.
        length: f64,
        /// Its size along the y axis.
        width: f64,
        /// The faces along each axis.
        faces: [u32; 2],
    },
    /// The vertices become one.
    Weld {
        /// The vertices.
        vertices: Vec<SubdElement>,
        /// Where they meet.
        target: SubdWeldTarget,
    },
    /// The vertices that are closer than a distance become one, group by group.
    WeldByDistance {
        /// The vertices.
        vertices: Vec<SubdElement>,
        /// The distance, in mm.
        distance: f64,
    },
    /// Two boundary chains become one.
    Stitch {
        /// The vertices of the first chain.
        first: Vec<SubdElement>,
        /// The vertices of the second chain.
        second: Vec<SubdElement>,
        /// Where the paired vertices meet.
        position: SubdStitchPosition,
    },
    /// Inner edges are cut open into two boundary edges each.
    Unweld {
        /// The edges.
        edges: Vec<SubdElement>,
    },
    /// Faces are removed; an edge or a vertex removes the faces around it.
    Delete {
        /// The elements, of any kind.
        elements: Vec<SubdElement>,
    },
    /// Edges and vertices are removed and the faces around them joined.
    Dissolve {
        /// The edges.
        edges: Vec<SubdElement>,
        /// The vertices.
        vertices: Vec<SubdElement>,
    },
    /// Edges shrink to their middle.
    Collapse {
        /// The edges.
        edges: Vec<SubdElement>,
    },
    /// An edge between two faces is turned to the next pair of vertices.
    SpinEdge {
        /// The edge.
        edge: SubdElement,
    },
    /// A copy of faces as a new component, moved by a motion.
    Duplicate {
        /// The faces.
        faces: Vec<SubdElement>,
        /// The motion of the copy.
        motion: SubdMotion,
    },
    /// Faces become a component of their own.
    Detach {
        /// The faces.
        faces: Vec<SubdElement>,
    },
    /// The orientation of the components of the faces is reversed.
    Flip {
        /// The faces.
        faces: Vec<SubdElement>,
    },
    /// The components of the faces are reflected at a plane, in place.
    Mirror {
        /// The faces.
        faces: Vec<SubdElement>,
        /// The plane.
        plane: FrameView,
    },
    /// Edges become sharp and vertices corners.
    Crease {
        /// The edges.
        edges: Vec<SubdElement>,
        /// The vertices.
        vertices: Vec<SubdElement>,
    },
    /// Edges become smooth and vertices lose their corner tag.
    Uncrease {
        /// The edges.
        edges: Vec<SubdElement>,
        /// The vertices.
        vertices: Vec<SubdElement>,
    },
    /// Edges get a semi-sharp crease.
    Sharpness {
        /// The edges.
        edges: Vec<SubdElement>,
        /// The sharpness in refinement steps, above 0 and at most 4; 0 makes the edges smooth.
        steps: f32,
    },
    /// Vertices are locked against every operation.
    Freeze {
        /// The vertices.
        vertices: Vec<SubdElement>,
    },
    /// Vertices are unlocked.
    Unfreeze {
        /// The vertices.
        vertices: Vec<SubdElement>,
    },
    /// Elements are moved, turned and scaled by a motion.
    Transform {
        /// The elements: the vertices of the selection are moved.
        elements: Vec<SubdElement>,
        /// The motion.
        motion: SubdMotion,
        /// The vertices that follow softly, if any.
        soft: Option<SubdSoftSelection>,
    },
    /// Vertices move along the edges beside them.
    Slide {
        /// What slides.
        target: SubdSlideTarget,
        /// The ratio of the edge it moves by, negative for the other side.
        ratio: f64,
    },
    /// Vertices move toward the average of their neighbours.
    Smooth {
        /// The vertices.
        vertices: Vec<SubdElement>,
        /// The part of the way to the average they move per step, 0 to 1.
        strength: f64,
        /// The number of steps.
        steps: u32,
    },
    /// Vertices are projected onto a plane.
    Flatten {
        /// The vertices.
        vertices: Vec<SubdElement>,
        /// The plane; none for the plane that fits the vertices best.
        plane: Option<FrameView>,
    },
    /// Vertices are projected onto a line.
    Straighten {
        /// The vertices.
        vertices: Vec<SubdElement>,
        /// The line; none for the line that fits the vertices best.
        line: Option<SubdLine>,
    },
    /// The vertices of a loop are placed on their best-fit circle at equal angles.
    Circularize {
        /// The vertices of the loop in order.
        loop_vertices: Vec<SubdElement>,
        /// The radius, in mm; none for the mean radius.
        radius: Option<f64>,
    },
    /// Chosen coordinates of vertices are set to a value or their mean.
    SetPosition {
        /// The vertices.
        vertices: Vec<SubdElement>,
        /// The coordinates along x, y and z: none leaves the coordinate as it is.
        coordinates: [Option<SubdCoordinate>; 3],
    },
    /// One face through given vertices and new points.
    Face {
        /// The corners in order.
        points: Vec<SubdFacePoint>,
    },
    /// Faces pushed out, with new faces around them.
    ExtrudeFaces {
        /// The faces.
        faces: Vec<SubdElement>,
        /// Whether they are one region or each alone.
        grouping: SubdGrouping,
        /// The direction.
        direction: SubdExtrudeDirection,
        /// The distance, in mm.
        distance: f64,
    },
    /// Boundary edges pushed out, with a quad per edge.
    ExtrudeEdges {
        /// The edges.
        edges: Vec<SubdElement>,
        /// The direction.
        direction: SubdEdgeDirection,
        /// The distance, in mm.
        distance: f64,
    },
    /// A ring of faces inside the faces.
    Inset {
        /// The faces.
        faces: Vec<SubdElement>,
        /// Whether they are one region or each alone.
        grouping: SubdGrouping,
        /// How far the ring reaches in.
        amount: SubdInsetAmount,
    },
    /// New edge loops across a ring of edges.
    InsertLoop {
        /// The edge that names the ring.
        edge: SubdElement,
        /// The number of loops.
        count: u32,
        /// Their spacing.
        spacing: SubdLoopSpacing,
    },
    /// An edge between two points on the boundary of one face.
    InsertPoint {
        /// The points in order.
        points: Vec<SubdCagePoint>,
    },
    /// Faces split as one refinement step splits them.
    Subdivide {
        /// The faces.
        faces: Vec<SubdElement>,
        /// Whether the cage or the surface is kept.
        kind: SubdSubdivideKind,
    },
    /// Faces that close a boundary loop.
    FillHole {
        /// A boundary edge of the loop.
        edge: SubdElement,
        /// How the hole is filled.
        fill: SubdHoleFill,
    },
    /// Faces between two boundary chains or two sets of faces.
    Bridge {
        /// The first side.
        first: SubdBridgeSide,
        /// The second side.
        second: SubdBridgeSide,
        /// The number of segments between the sides.
        segments: u32,
        /// The shift of the pairing of the vertices, in vertices.
        twist: i32,
    },
    /// New edges beside selected edges.
    OffsetEdges {
        /// The edges.
        edges: Vec<SubdElement>,
        /// The ratio of the faces beside, 0 to 1.
        ratio: f64,
        /// The sides.
        side: SubdOffsetSide,
    },
    /// Selected edges replaced by a strip of faces.
    Bevel {
        /// The edges.
        edges: Vec<SubdElement>,
        /// The width, in mm.
        width: f64,
        /// The number of segments.
        segments: u32,
    },
    /// Every face a plane crosses is cut along it.
    Slice {
        /// The plane.
        plane: FrameView,
        /// Which side is kept.
        keep: SubdSliceKeep,
    },
    /// The components of the faces become symmetric at up to three planes.
    MirrorSymmetry {
        /// The faces.
        faces: Vec<SubdElement>,
        /// The planes, each normal pointing to the side that is kept.
        planes: Vec<FrameView>,
    },
    /// The components of the faces become symmetric about an axis.
    RadialSymmetry {
        /// The faces.
        faces: Vec<SubdElement>,
        /// The axis: its z axis is the axis, its x axis points along the first bounding half-plane.
        axis: FrameView,
        /// The number of sectors.
        count: u32,
    },
    /// The images of the symmetric components of the faces become cage of their own.
    ClearSymmetry {
        /// The faces.
        faces: Vec<SubdElement>,
    },
    /// The faces of an OBJ file are added as components.
    ImportMesh {
        /// The text of the file.
        text: String,
        /// Whether edges whose faces share no vertex index in the file become creases.
        creases_at_unwelded_edges: bool,
    },
}

/// The kinds of element a selection query reaches.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdKinds {
    /// Whether vertices are selected.
    pub vertices: bool,
    /// Whether edges are selected.
    pub edges: bool,
    /// Whether faces are selected.
    pub faces: bool,
}

/// A set of elements that Select Similar finds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SubdSimilar {
    /// Edges with a crease.
    CreasedEdges,
    /// Edges with a semi-sharp crease.
    SemiSharpEdges,
    /// Edges with one face.
    BoundaryEdges,
    /// Vertices where the surface is not a regular spline.
    IrregularVertices,
    /// Faces that are no quads.
    NonQuadFaces,
}

/// A query on the shown cage that answers with a set of elements: the loops, rings and growth of the selection tools.
/// The UI never walks the cage.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SubdSelectQuery {
    /// The edge loop through an edge.
    Loop {
        /// The edge.
        edge: SubdElement,
    },
    /// The edge ring through an edge.
    Ring {
        /// The edge.
        edge: SubdElement,
    },
    /// The face loop through two adjacent faces.
    FaceLoop {
        /// The first face.
        first: SubdElement,
        /// The second face.
        second: SubdElement,
    },
    /// The selection widened by one ring.
    Grow {
        /// The selection.
        elements: Vec<SubdElement>,
    },
    /// The selection narrowed by one ring.
    Shrink {
        /// The selection.
        elements: Vec<SubdElement>,
    },
    /// The shortest chain of elements between two elements.
    Between {
        /// The first element.
        first: SubdElement,
        /// The second element.
        second: SubdElement,
    },
    /// The components of the selection.
    Linked {
        /// The selection.
        elements: Vec<SubdElement>,
    },
    /// Every element of a similar kind.
    Similar {
        /// What is similar.
        kind: SubdSimilar,
    },
    /// Every element of the kinds.
    All {
        /// The kinds.
        kinds: SubdKinds,
    },
    /// The elements of the kinds that are not in the selection.
    Invert {
        /// The selection.
        elements: Vec<SubdElement>,
        /// The kinds.
        kinds: SubdKinds,
    },
}

/// What a request for an export of the open cage exports.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SubdExport {
    /// The cage, with its numbers and tags in comments.
    Cage,
    /// The mesh of the surface as shown, at the density of the view.
    Surface,
}

/// The bits of the flags of a vertex of the view ([`SubdVertices::flags`]).
pub mod vertex_flags {
    /// The vertex is tagged as a corner.
    pub const CORNER: u32 = 1;
    /// No operation moves or removes the vertex.
    pub const FROZEN: u32 = 2;
    /// The vertex lies on a bounding plane or on the axis of the symmetry of its component.
    pub const ON_SYMMETRY: u32 = 4;
    /// The bit where the kind of the vertex starts; the kind is the value of the bits from here on.
    pub const KIND_SHIFT: u32 = 3;
    /// The surface is smooth through the vertex.
    pub const KIND_SMOOTH: u32 = 0;
    /// A crease ends at the vertex.
    pub const KIND_DART: u32 = 1;
    /// A crease runs through the vertex smoothly.
    pub const KIND_CREASE: u32 = 2;
    /// The vertex is a sharp point by its tag or its edges.
    pub const KIND_CORNER: u32 = 3;
    /// The vertex is a sharp point because a crease turns around a single face there.
    pub const KIND_AUTOMATIC_CORNER: u32 = 4;
}

/// The bits of the flags of an edge of the view ([`SubdEdges::flags`]).
pub mod edge_flags {
    /// The edge is tagged as a crease.
    pub const CREASE: u32 = 1;
    /// The edge has one face.
    pub const BOUNDARY: u32 = 2;
}

/// The vertices of a view, one entry per vertex in every buffer. The buffers are columns of one table: entry k of each
/// describes the same vertex.
///
/// Invariant: all buffers have the same number of entries (`positions` three times as many numbers).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdVertices {
    /// The numbers.
    pub numbers: U32Buffer,
    /// The images.
    pub images: U32Buffer,
    /// The positions: `x, y, z` per vertex, in world coordinates.
    pub positions: F32Buffer,
    /// The flags: the bits of [`vertex_flags`].
    pub flags: U32Buffer,
}

/// The edges of a view, one entry per edge in every buffer, except `vertices` and `vertex_images`, which have two.
///
/// Invariant: as for [`SubdVertices`]. An edge names its two vertices by number and image, not by place in a buffer:
/// a difference lists only some of the elements.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdEdges {
    /// The numbers.
    pub numbers: U32Buffer,
    /// The images.
    pub images: U32Buffer,
    /// The numbers of the two vertices of each edge.
    pub vertices: U32Buffer,
    /// The images of the two vertices of each edge.
    pub vertex_images: U32Buffer,
    /// The sharpness of each edge in refinement steps: 0 for a smooth edge and for a crease (its flag), above 0 and
    /// at most 4 for a semi-sharp edge.
    pub sharpness: F32Buffer,
    /// The flags: the bits of [`edge_flags`].
    pub flags: U32Buffer,
}

/// The faces of a view, one entry per face in `numbers` and `images`; the corners of face k are the entries
/// `offsets[k]` to `offsets[k + 1]` of `corners` and `corner_images`.
///
/// Invariant: `offsets` has one entry more than there are faces, starts at 0 and does not decrease; `corners` and
/// `corner_images` have `offsets[last]` entries.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdCageFaces {
    /// The numbers.
    pub numbers: U32Buffer,
    /// The images.
    pub images: U32Buffer,
    /// Where the corners of each face start in `corners`, and where the last one ends.
    pub offsets: U32Buffer,
    /// The numbers of the vertices of the faces, in the order of the boundary of each face.
    pub corners: U32Buffer,
    /// The images of those vertices.
    pub corner_images: U32Buffer,
}

/// What a face of the surface lies on: the cells of the cage it is made of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SubdFaceKind {
    /// A rectangle of cells of the regular spline.
    Rectangle,
    /// A cell of the cap of an irregular vertex of the cage.
    VertexCap,
    /// A cell of the cap of the centre of a face of the cage that is no quad.
    FaceCap,
    /// A cell at a vertex of the cage that is a frame: the sector has no cap and is not smooth across its spokes.
    VertexFrame,
    /// A cell at the centre of a face of the cage that is no quad, as a frame.
    FaceFrame,
}

/// The mesh of a face of the surface of the cage: triangles for shading, and for every triangle the face of the cage it
/// lies in, so that a click on the surface picks a face of the cage.
///
/// Invariant: `positions` and `normals` have the same length; every index of `triangles` is a point; `cage_faces` and
/// `cage_face_images` have one entry per triangle. The triangles run counter-clockwise seen from the side the normals
/// point to.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdSurfaceMesh {
    /// The identity of the face among the faces of the surface the UI holds: it identifies the mesh in a difference. A
    /// face keeps its id for as long as the surface has a face of the same cell and kind (`key` and `kind`), also
    /// across changes of the topology and of the tags; a new face has an id no face has had before in this session of
    /// the cage.
    pub id: u32,
    /// The numbers of the face of the cage and the vertex whose cell is the smallest of the face: the key Show Patches
    /// colours by, and what the face is named after.
    pub key: [u32; 2],
    /// What the face lies on.
    pub kind: SubdFaceKind,
    /// The points: `x, y, z` per point.
    pub positions: F32Buffer,
    /// The unit normal at each point: `x, y, z` per point.
    pub normals: F32Buffer,
    /// Indices into the points, three per triangle.
    pub triangles: U32Buffer,
    /// For every triangle the number of the face of the cage it lies in.
    pub cage_faces: U32Buffer,
    /// For every triangle the image of that face.
    pub cage_face_images: U32Buffer,
}

/// The numbers of what Check finds, which travel with every view of the open cage.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdCounts {
    /// The vertices where the surface is not a regular spline.
    pub irregular_vertices: u32,
    /// The highest valence among them, 0 if there is none.
    pub highest_valence: u32,
    /// The faces that are no quads.
    pub non_quad_faces: u32,
    /// The boundary loops.
    pub boundary_loops: u32,
    /// The vertices where a crease turns around a single face.
    pub automatic_corners: u32,
    /// The sectors at a corner that are frames.
    pub corner_frames: u32,
    /// Whether the cage cannot be converted into a surface.
    pub refused: bool,
}

/// Why a request on the open cage failed, or why its cage cannot be converted: the code of the variant, the elements it
/// names and the numbers it carries. The UI chooses the text by the code.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdErrorView {
    /// The path of the variant, outer to inner, joined by dots: the first segment is the enum (`Cage` for an operation or
    /// an invariant, `Surface` for the conversion, `Obj` for an OBJ file, `Request` for a request that names
    /// something the cage does not have), the others the variant and the parameter it names, e.g.
    /// `Cage.SizeNotPositive.Length`.
    pub code: String,
    /// The elements the error names, in the order of the fields of the variant.
    pub elements: Vec<SubdElement>,
    /// The numbers the variant carries (counts, lines of a file), in the order of its fields.
    pub numbers: Vec<f64>,
}

/// The cage as the UI shows it, and what the last change of it was: the answer to every request that changes the open
/// cage or the way it is shown.
///
/// A view is a difference against what the UI holds, in this order: if `reset`, drop every element of the cage; remove
/// the elements of `removed`; set the elements of `vertices`, `edges` and `faces` (replacing the element of the same
/// kind, number and image, adding it if there is none); drop the faces of the surface with the ids of `removed_surface`,
/// set the meshes of `surface` by id. Applying the views in order gives the view of the final state. The surface is a
/// difference by id of its own, never reset: a view lists every face whose mesh differs from the one the UI holds.
///
/// When the cage cannot be converted, `error` names why and the surface is not changed: the last surface that could be
/// made stays, and the UI shows it dimmed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdView {
    /// The `Subd` feature whose cage this is.
    pub feature: NameId,
    /// Whether the UI drops every element of the cage it holds before applying the difference: the first view, a cage of
    /// symmetric components (whose images are numbered anew with every expansion) and a cage the kernel cannot compare
    /// with the one the UI holds. The surface is not reset.
    pub reset: bool,
    /// The vertices that are new or changed.
    pub vertices: SubdVertices,
    /// The edges that are new or changed: also those whose vertex flags or boundary changed with the faces around them.
    pub edges: SubdEdges,
    /// The faces that are new or changed.
    pub faces: SubdCageFaces,
    /// The elements that are gone.
    pub removed: Vec<SubdElement>,
    /// The meshes of the faces of the surface that are new or changed.
    pub surface: Vec<SubdSurfaceMesh>,
    /// The ids of the faces of the surface that are gone.
    pub removed_surface: Vec<u32>,
    /// The density of the meshes: the segments along the side of a cell of level 1, a power of two. It is chosen when the
    /// cage opens and after every change that is kept, and stays while a change is only previewed.
    pub density: u32,
    /// Whether a step of the history of the open cage can be undone.
    pub can_undo: bool,
    /// Whether a step of the history can be redone.
    pub can_redo: bool,
    /// Whether the view shows a preview, which `EndSubdPreview` drops.
    pub previewing: bool,
    /// What Check finds, in numbers.
    pub findings: SubdCounts,
    /// Why the cage cannot be converted into a surface; none if it can.
    pub error: Option<SubdErrorView>,
}

/// A vertex of the cage where the surface is not a regular spline.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdIrregularVertex {
    /// The vertex.
    pub vertex: SubdElement,
    /// The number of its edges.
    pub valence: u32,
}

/// A sector at a corner that is a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdCornerFrame {
    /// The corner.
    pub vertex: SubdElement,
    /// The number of faces of the sector.
    pub faces: u32,
}

/// What Check finds in the shown cage, with the elements.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SubdFindingsView {
    /// The numbers, as every view carries them.
    pub counts: SubdCounts,
    /// The vertices where the surface is not a regular spline, with their valences.
    pub irregular_vertices: Vec<SubdIrregularVertex>,
    /// The faces that are no quads.
    pub non_quad_faces: Vec<SubdElement>,
    /// The boundary loops, each as its edges in order.
    pub boundary_loops: Vec<Vec<SubdElement>>,
    /// The vertices where a crease turns around a single face.
    pub automatic_corners: Vec<SubdElement>,
    /// The sectors at a corner that are frames.
    pub corner_frames: Vec<SubdCornerFrame>,
    /// What the conversion refuses, with the elements; none if the cage converts.
    pub error: Option<SubdErrorView>,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Writes `value` as JSON, reads it back and returns the JSON.
    fn round_trip<T>(value: &T) -> String
    where
        T: Serialize + for<'a> Deserialize<'a> + PartialEq + std::fmt::Debug,
    {
        let json = serde_json::to_string(value).expect("serializes");
        assert_eq!(&serde_json::from_str::<T>(&json).expect("parses"), value);
        json
    }

    fn element(kind: SubdKind, number: u32, image: u16) -> SubdElement {
        SubdElement { kind, number, image }
    }

    #[test]
    fn an_element_is_its_kind_its_number_and_its_image() {
        let json = round_trip(&element(SubdKind::Face, 12, 3));
        assert_eq!(json, r#"{"kind":"face","number":12,"image":3}"#);
    }

    #[test]
    fn an_operation_is_tagged_by_its_type_and_names_its_elements_in_the_fields_of_its_tool() {
        let op = SubdOp::InsertLoop {
            edge: element(SubdKind::Edge, 7, 0),
            count: 2,
            spacing: SubdLoopSpacing::Around { ratio: 0.25 },
        };
        let json = round_trip(&op);
        assert_eq!(
            json,
            concat!(
                r#"{"type":"insertLoop","edge":{"kind":"edge","number":7,"image":0},"count":2,"#,
                r#""spacing":{"type":"around","ratio":0.25}}"#
            )
        );
    }

    #[test]
    fn geometry_is_plain_numbers_and_an_absent_choice_is_null() {
        let op = SubdOp::Flatten {
            vertices: vec![element(SubdKind::Vertex, 1, 0)],
            plane: None,
        };
        assert_eq!(
            round_trip(&op),
            r#"{"type":"flatten","vertices":[{"kind":"vertex","number":1,"image":0}],"plane":null}"#
        );
        let motion = SubdMotion::Rotation {
            pivot: [1.0, 2.0, 3.0],
            axis: [0.0, 0.0, 1.0],
            angle: 0.5,
        };
        assert_eq!(
            round_trip(&motion),
            r#"{"type":"rotation","pivot":[1.0,2.0,3.0],"axis":[0.0,0.0,1.0],"angle":0.5}"#
        );
        let coordinates = SubdOp::SetPosition {
            vertices: Vec::new(),
            coordinates: [
                Some(SubdCoordinate::Value { value: 2.0 }),
                None,
                Some(SubdCoordinate::Mean),
            ],
        };
        assert_eq!(
            round_trip(&coordinates),
            r#"{"type":"setPosition","vertices":[],"coordinates":[{"type":"value","value":2.0},null,{"type":"mean"}]}"#
        );
    }

    #[test]
    fn a_query_and_an_export_are_tagged_like_an_operation() {
        let query = SubdSelectQuery::Invert {
            elements: vec![element(SubdKind::Face, 1, 0)],
            kinds: SubdKinds {
                vertices: false,
                edges: false,
                faces: true,
            },
        };
        assert_eq!(
            round_trip(&query),
            concat!(
                r#"{"type":"invert","elements":[{"kind":"face","number":1,"image":0}],"#,
                r#""kinds":{"vertices":false,"edges":false,"faces":true}}"#
            )
        );
        assert_eq!(round_trip(&SubdExport::Surface), r#""surface""#);
    }

    #[test]
    fn an_error_is_a_code_with_elements_and_numbers() {
        let error = SubdErrorView {
            code: "Surface.Fold".to_string(),
            elements: vec![element(SubdKind::Face, 4, 1)],
            numbers: vec![2.0],
        };
        assert_eq!(
            round_trip(&error),
            r#"{"code":"Surface.Fold","elements":[{"kind":"face","number":4,"image":1}],"numbers":[2.0]}"#
        );
    }

    #[test]
    fn the_flags_of_a_vertex_hold_its_kind_above_the_bits_of_its_tags() {
        use vertex_flags::*;
        assert_eq!(CORNER | FROZEN | ON_SYMMETRY, (1 << KIND_SHIFT) - 1);
        let flags = CORNER | (KIND_AUTOMATIC_CORNER << KIND_SHIFT);
        assert_eq!(flags >> KIND_SHIFT, KIND_AUTOMATIC_CORNER);
        assert_eq!(flags & ((1 << KIND_SHIFT) - 1), CORNER);
    }
}
