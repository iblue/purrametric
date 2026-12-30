//! What the kernel holds about one face, edge or vertex, as data for the X-Ray of the UI: the geometry in the form the
//! kernel holds it, with the numbers that define it, the control points of a NURBS, the neighbours with the joints to
//! them, the tolerances and the mesh. Nothing is converted into another form for it: a surface without control points is
//! described by its kind and has none here.
//!
//! Lengths are millimetres, angles radians, points and vectors in world coordinates, directions unit vectors.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::debug::DebugShape;
use crate::envelope::F64Buffer;
use crate::measure::SurfaceKind;
use crate::name::NameId;

/// What the kernel holds about an object, the answer to [`crate::RequestBody::Xray`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct XrayView {
    /// The object.
    pub object: NameId,
    /// What it is.
    pub detail: XrayDetail,
    /// The control points of a face on a NURBS surface or an edge on a NURBS curve; none for every other geometry.
    pub net: Option<ControlPointsView>,
    /// The mesh the display shows of a face or an edge; none for a vertex.
    pub mesh: Option<XrayMeshView>,
    /// The mesh drawn, where the request asked for it, otherwise empty: a face as its triangles, their sides and
    /// points, an edge as the polyline through its samples, a vertex as its point.
    pub shapes: Vec<DebugShape>,
}

/// What is known about an object, by its kind.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum XrayDetail {
    /// A face.
    Face {
        /// Its surface.
        surface: XraySurface,
        /// How much of the patch of a NURBS surface it covers; none for another surface.
        cover: Option<PatchCoverView>,
        /// Whether the outer side of the face is the one the normal S_u × S_v of the surface points to.
        along_normal: bool,
        /// The body it belongs to.
        body: NameId,
        /// Whether the body is a solid; otherwise a sheet.
        solid: bool,
        /// Its loops, in the order of the kernel.
        loops: Vec<XrayLoop>,
        /// The largest tolerance of its edges.
        tolerance: f64,
    },
    /// An edge.
    Edge {
        /// Its curve.
        curve: XrayCurve,
        /// The parameters of its start and its end on the curve.
        range: [f64; 2],
        /// Its length; none where the integral does not converge.
        length: Option<f64>,
        /// How exactly its faces meet in it.
        tolerance: XrayTolerance,
        /// How its faces join.
        joint: EdgeJoint,
        /// The faces beside it: two, one at an open edge.
        faces: Vec<NameId>,
        /// Its vertices, start and end; a closed edge has one, a ring none.
        vertices: Vec<NameId>,
    },
    /// A vertex.
    Vertex {
        /// Its point.
        point: [f64; 3],
        /// How exactly its edges meet in it.
        tolerance: XrayTolerance,
        /// Its edges.
        edges: Vec<NameId>,
        /// The faces around it.
        faces: Vec<NameId>,
    },
}

/// How much of the patch of its NURBS surface, the rectangle of the knots, a face covers.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum PatchCoverView {
    /// The whole patch.
    Whole,
    /// A part trimmed out of it.
    Trimmed,
    /// It reaches beyond the patch, onto the extension of the surface.
    Beyond,
}

/// A loop of a face: its edges in their order.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct XrayLoop {
    /// The edges, in the order the loop runs through them.
    pub edges: Vec<XrayLoopEdge>,
}

/// An edge of a loop.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct XrayLoopEdge {
    /// The edge.
    pub edge: NameId,
    /// The face on its other side; none at an open edge. The face itself at a seam.
    pub neighbour: Option<NameId>,
    /// How the faces join there.
    pub joint: EdgeJoint,
}

/// How the faces beside an edge join, as the kernel holds it without measuring it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum EdgeJoint {
    /// There is one face only.
    Open,
    /// The faces meet at an angle.
    Sharp,
    /// The faces are tangent along the whole edge.
    Smooth,
}

/// A tolerance of an edge or a vertex.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct XrayTolerance {
    /// Its value.
    pub value: f64,
    /// Whether the object has a tolerance of its own, e.g. from an import or an intersection that was fitted; otherwise
    /// the value is the linear resolution of the kernel.
    pub own: bool,
}

/// A surface with the numbers that define it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum XraySurface {
    /// A native subdivision Surface.
    Subd {
        /// Number of control vertices.
        vertices: u32,
        /// Number of cage polygons.
        polygons: u32,
        /// Number of parameter charts before trimming.
        charts: u32,
    },
    /// A plane.
    Plane {
        /// Its origin.
        origin: [f64; 3],
        /// Its normal.
        normal: [f64; 3],
    },
    /// A circular cylinder.
    Cylinder {
        /// The origin of its axis.
        origin: [f64; 3],
        /// The direction of its axis.
        axis: [f64; 3],
        /// Its radius.
        radius: f64,
    },
    /// A circular cone.
    Cone {
        /// Its apex.
        apex: [f64; 3],
        /// The origin of its axis.
        origin: [f64; 3],
        /// The direction of its axis, in which the radius grows.
        axis: [f64; 3],
        /// The angle between the axis and the surface.
        half_angle: f64,
        /// The radius at the origin.
        radius: f64,
    },
    /// A sphere.
    Sphere {
        /// Its centre.
        center: [f64; 3],
        /// Its radius.
        radius: f64,
    },
    /// A torus.
    Torus {
        /// Its centre.
        center: [f64; 3],
        /// The direction of its axis.
        axis: [f64; 3],
        /// The radius of the circle the tube runs along.
        major: f64,
        /// The radius of the tube.
        minor: f64,
    },
    /// A NURBS surface.
    Nurbs {
        /// The direction U.
        u: SplineDirection,
        /// The direction V.
        v: SplineDirection,
        /// Whether it has weights.
        rational: bool,
    },
    /// A profile moved along a straight direction.
    Extrusion {
        /// The direction.
        direction: [f64; 3],
        /// The profile.
        profile: Box<XrayCurve>,
    },
    /// The band of a fillet or a chamfer.
    Blend {
        /// Its cross section.
        section: XraySection,
    },
    /// A profile moved along a path.
    Sweep {
        /// The profile.
        profile: Box<XrayCurve>,
        /// The path.
        path: Box<XrayCurve>,
        /// How the profile turns about the path.
        twist: XrayTwist,
    },
    /// A surface through sections.
    Loft {
        /// The number of sections.
        sections: u32,
    },
    /// A surface through sections along guides.
    GuidedLoft {
        /// The number of sections.
        sections: u32,
        /// The number of guides.
        guides: u32,
    },
    /// The surface a distance from another along its normal.
    Offset {
        /// The distance; negative against the normal of the base.
        distance: f64,
        /// The surface it is offset from.
        base: Box<XraySurface>,
    },
}

/// A curve with the numbers that define it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum XrayCurve {
    /// A straight line.
    Line {
        /// Its origin.
        origin: [f64; 3],
        /// Its direction.
        direction: [f64; 3],
    },
    /// A circle.
    Circle {
        /// Its centre.
        center: [f64; 3],
        /// The normal of its plane.
        axis: [f64; 3],
        /// Its radius.
        radius: f64,
    },
    /// An ellipse.
    Ellipse {
        /// Its centre.
        center: [f64; 3],
        /// The normal of its plane.
        axis: [f64; 3],
        /// The direction of its major axis.
        direction: [f64; 3],
        /// Half its major axis.
        major: f64,
        /// Half its minor axis.
        minor: f64,
    },
    /// A NURBS curve.
    Nurbs {
        /// Its one direction.
        t: SplineDirection,
        /// Whether it has weights.
        rational: bool,
    },
    /// A curve on a surface, given in the parameter plane of it.
    OnSurface {
        /// The kind of the surface.
        surface: SurfaceKind,
    },
}

/// One direction of a NURBS surface, or a NURBS curve.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SplineDirection {
    /// The degree.
    pub degree: u32,
    /// The number of spans, the knot intervals of positive width: one for a Bézier patch.
    pub spans: u32,
    /// The number of control points.
    pub count: u32,
    /// Whether and how it comes back to its start.
    pub closure: SplineClosure,
    /// The parameters at its start and its end; for a periodic one a period.
    pub range: [f64; 2],
    /// The different knots, ascending; of a periodic direction those of a period, without its end.
    pub knots: Vec<KnotView>,
}

/// How a direction of a spline ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SplineClosure {
    /// It has two ends.
    Open,
    /// Its ends are the same points.
    Closed,
    /// Its knots repeat, so that it has no ends.
    Periodic,
}

/// A knot.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct KnotView {
    /// The parameter.
    pub value: f64,
    /// How often it occurs.
    pub multiplicity: u32,
    /// The order n of the continuity C^n of the B-splines there, the degree less the multiplicity: the spline has it at
    /// least. None at an end of a direction that is not periodic, and at a knot the spline breaks at.
    pub continuity: Option<u32>,
}

/// A size that may vary along an edge.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SizeRange {
    /// Its smallest value.
    pub min: f64,
    /// Its largest value; the smallest one where it is constant.
    pub max: f64,
}

/// The cross section of the band of a fillet or a chamfer.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum XraySection {
    /// The arc of a ball rolling along the edge.
    Arc {
        /// The size.
        size: BandSize,
    },
    /// A conic between the contact points of the ball.
    Conic {
        /// The size.
        size: BandSize,
        /// Where the shoulder lies between the middle of the contact points (0) and the apex (1).
        rho: SizeRange,
    },
    /// A curve that takes on the curvature of both faces.
    Curvature {
        /// The size.
        size: BandSize,
        /// The share of the turn that the transitions take.
        shape: f64,
        /// Whether the rate of the curvature is continuous too.
        g3: bool,
    },
    /// The chord of a chamfer, by the offsets of its two faces.
    Chamfer {
        /// The offset of the left face.
        left: SizeRange,
        /// The offset of the right face.
        right: SizeRange,
    },
    /// The chord of a chamfer, by the distances of both contact points from the edge.
    ChamferLengths {
        /// The distance on the left face.
        left: f64,
        /// The distance on the right face.
        right: f64,
    },
    /// The chord of a chamfer, by one distance from the edge and the angle there.
    ChamferAngle {
        /// The distance.
        length: f64,
        /// The angle.
        angle: f64,
    },
}

/// What fixes the size of the band of a fillet.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum BandSize {
    /// The radius of the ball.
    Radius {
        /// The radius.
        radius: SizeRange,
    },
    /// The distance of the contact points.
    Width {
        /// The width.
        width: SizeRange,
    },
}

/// How the profile of a sweep turns about its path.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum XrayTwist {
    /// Evenly with the length of the path.
    Rate {
        /// Radians per millimetre; 0 without a twist.
        rate: f64,
    },
    /// By whole turns over a closed path.
    Turns {
        /// The turns.
        turns: i32,
        /// How often the surface runs around the path until it closes.
        runs: u32,
    },
}

/// The control points of a NURBS surface or a NURBS curve.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ControlPointsView {
    /// The number of points along U and along V; for a curve the number of its points and 1.
    pub counts: [u32; 2],
    /// Whether the last point is followed by the first one, along U and along V: in a periodic direction.
    pub periodic: [bool; 2],
    /// The points: `x, y, z` per point, that with the indices i along U and j along V at the place i · n + j with n points
    /// along V.
    pub points: F64Buffer,
    /// The weight of every point, in the same order; none without weights.
    pub weights: Option<F64Buffer>,
}

/// The mesh of a face or an edge.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct XrayMeshView {
    /// The largest distance from the geometry it was made for.
    pub chord: f64,
    /// The largest angle between neighbouring pieces it was made for.
    pub angle: f64,
    /// Whether it is the mesh the display holds; otherwise the display holds none and it was made at the default
    /// quality.
    pub held: bool,
    /// Its size.
    pub size: XrayMeshSize,
}

/// The size of a mesh.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum XrayMeshSize {
    /// The mesh of a face.
    Face {
        /// All points.
        points: u32,
        /// The points on its boundary.
        boundary: u32,
        /// The triangles.
        triangles: u32,
        /// Whether it meets the quality; otherwise its refinement stopped at the most points a mesh may have.
        complete: bool,
    },
    /// The mesh of an edge.
    Edge {
        /// The samples of the curve it is drawn through.
        samples: u32,
    },
}
