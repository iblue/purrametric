//! What the debug tools of the UI draw of values of the kernel: curves, surfaces and worlds as the trace draws them,
//! e.g. a variable a debugger holds while the kernel is stopped in the middle of a feature.
//!
//! Deviations from the rules of the format, both for developers only and never part of what a user sees:
//! - Objects are named by their kind and the index of their ID ([`DebugObject`]), not by [`crate::NameId`]s: in the
//!   middle of a feature new edges and vertices have no names yet, and a developer looks for the IDs the code uses.
//! - A value carries a description for developers ([`DebugValue::description`]), shown as it is, e.g.
//!   `torus R=20 r=2`, the same text the log of the trace writes.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::envelope::{F32Buffer, U32Buffer};
use crate::sketch::FrameView;

/// The values a debug tool asked for, drawn, as the header of an envelope.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DebugView {
    /// The drawn values, in the order they were asked for.
    pub values: Vec<DebugValue>,
}

/// One drawn value.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DebugValue {
    /// What the value is, for developers, e.g. `circle r=5 over [0, 3.14]`.
    pub description: String,
    /// The shapes it is drawn with, in the order they were drawn.
    pub shapes: Vec<DebugShape>,
    /// The names of the objects drawn, as far as they have one, for developers: shown where the pointer rests on an
    /// object.
    pub names: Vec<DebugObjectName>,
}

/// What the kernel knows about an object of the model, for the inspectors of the UI (X-Ray, the debug tools): its fields
/// as the kernel writes them, with its tessellation, and the object drawn as the model view tessellates it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DebugInspection {
    /// The object, by kind and index of its ID in the world of the state shown.
    pub object: DebugObject,
    /// What the kernel knows about it, in the order the kernel lists it.
    pub fields: Vec<DebugField>,
    /// The object drawn: a face as the triangles of its mesh, their sides and their points, an edge as the polyline
    /// through the samples its faces mesh it with and those samples, a vertex as its point.
    pub drawing: DebugValue,
}

/// One field of an inspection, as the kernel writes it, e.g. `surface`: `cylinder r=2`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DebugField {
    /// What the field is, e.g. `surface`.
    pub label: String,
    /// Its value.
    pub value: String,
}

/// The name of an object of a drawn value, as text for developers, the text the logs write.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DebugObjectName {
    /// The object.
    pub object: DebugObject,
    /// The text of its name.
    pub name: String,
}

/// A shape of a drawn value, with the object of the world it draws, if any.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DebugShape {
    /// The object it draws, none for geometry without topology (a curve, a surface, points).
    pub object: Option<DebugObject>,
    /// The shape.
    pub geometry: DebugGeometry,
}

/// An object of the world a drawn value belongs to, by kind and the index of its ID.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DebugObject {
    /// The kind of object.
    pub kind: DebugObjectKind,
    /// The index of its ID, as the kernel's code shows it.
    pub index: u32,
}

/// A kind of object of the topology.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum DebugObjectKind {
    /// A body.
    Body,
    /// A shell of a body.
    Shell,
    /// A face.
    Face,
    /// A loop of a face.
    Loop,
    /// A lane: one side of an edge in a loop.
    Lane,
    /// An edge.
    Edge,
    /// A vertex.
    Vertex,
}

/// A drawn shape, in world coordinates, millimetres.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum DebugGeometry {
    /// Single points: `x, y, z` per point.
    Points {
        /// The points.
        positions: F32Buffer,
    },
    /// A polyline through the points: `x, y, z` per point.
    Polyline {
        /// The points.
        positions: F32Buffer,
    },
    /// Separate line segments, e.g. the sides of the triangles of a tessellation: `x, y, z` per point, two points per
    /// segment.
    Segments {
        /// The points.
        positions: F32Buffer,
    },
    /// A triangle mesh.
    Triangles {
        /// The points: `x, y, z` per point.
        positions: F32Buffer,
        /// A unit normal per point: `x, y, z` per point.
        normals: F32Buffer,
        /// Indices into the points, three per triangle, counterclockwise seen from the side the normals point to.
        triangles: U32Buffer,
    },
    /// A coordinate system, e.g. of a sketch.
    Frame {
        /// Origin and axes.
        frame: FrameView,
    },
    /// An arrow, e.g. a vector: a line from the start to the tip, with a head at the tip.
    Arrow {
        /// Where it starts.
        start: [f64; 3],
        /// Where its head points to.
        tip: [f64; 3],
    },
}
