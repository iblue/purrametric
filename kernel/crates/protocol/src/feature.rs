//! The parameters of features, as the UI sets them.
//!
//! References to the model are [`NameId`]s of objects the UI received in a model view (a picked face, a region of a
//! sketch). The session turns each into a reference of the kernel when the feature is applied.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::name::NameId;

/// The parameters of a feature.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum FeatureSpec {
    /// A sketch in a plane. Its content is edited separately (see the sketch requests); applying the spec to an
    /// existing sketch feature keeps its content.
    Sketch {
        /// Where the sketch lies.
        placement: SketchPlacement,
        /// Turn the normal: the sketch looks at its plane from the other side.
        flip: bool,
    },
    /// Regions of a planar sketch extruded perpendicular to its plane.
    Extrude {
        /// The regions, all of one sketch.
        regions: Vec<NameId>,
        /// How far.
        extent: ExtrudeExtent,
        /// Extrude against the sketch's normal instead of along it.
        flip: bool,
        /// What happens to the extruded bodies.
        operation: ExtrudeOperation,
    },
    /// Bodies united, subtracted or intersected.
    Boolean {
        /// What happens to which bodies.
        operation: BooleanOperation,
    },
    /// Rounded edges.
    Fillet {
        /// The sets of edges with their radius; at least one.
        sets: Vec<FilletSet>,
        /// Take along edges that continue a chosen edge tangentially.
        propagate: bool,
    },
}

/// Where a sketch lies.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SketchPlacement {
    /// One of the three base planes through the origin.
    Base {
        /// Which plane.
        plane: BasePlane,
    },
    /// A planar face.
    OnFace {
        /// The face.
        face: NameId,
    },
}

/// The base planes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum BasePlane {
    /// Normal Z, x = X, y = Y.
    Top,
    /// Normal −Y, x = X, y = Z.
    Front,
    /// Normal X, x = Y, y = Z.
    Right,
}

/// How far an extrusion goes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ExtrudeExtent {
    /// From the sketch in the direction of extrusion.
    OneSide {
        /// Where it ends.
        end: EndCondition,
    },
    /// `first` in the direction of extrusion, `second` against it.
    TwoSides {
        /// The end in the direction of extrusion.
        first: EndCondition,
        /// The end against it.
        second: EndCondition,
    },
    /// Half of `length` on each side of the sketch.
    Symmetric {
        /// The total length in millimetres, greater than 0.
        length: f64,
    },
}

/// Where one side of an extrusion ends.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum EndCondition {
    /// At a distance from the sketch.
    Blind {
        /// The distance in millimetres, greater than 0.
        length: f64,
    },
    /// At the plane through a vertex, parallel to the sketch.
    UpToVertex {
        /// The vertex.
        vertex: NameId,
    },
}

/// What happens to the bodies an extrusion makes.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ExtrudeOperation {
    /// Each becomes a body of its own.
    NewBody,
    /// They are united with the bodies of the scope.
    Add {
        /// The bodies.
        scope: Vec<NameId>,
    },
    /// They are subtracted from the bodies of the scope (a cut).
    Remove {
        /// The bodies.
        scope: Vec<NameId>,
    },
    /// Of the bodies of the scope, what lies in them remains.
    Intersect {
        /// The bodies.
        scope: Vec<NameId>,
    },
}

/// What a boolean feature does with which bodies.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum BooleanOperation {
    /// All bodies united; at least two.
    Unite {
        /// The bodies.
        bodies: Vec<NameId>,
    },
    /// The tools subtracted from every target.
    Subtract {
        /// The bodies material is removed from.
        targets: Vec<NameId>,
        /// The bodies removed from every target.
        tools: Vec<NameId>,
        /// The tools stay as bodies.
        keep_tools: bool,
    },
    /// What lies in all bodies; at least two.
    Intersect {
        /// The bodies.
        bodies: Vec<NameId>,
    },
}

/// Edges rounded with one radius.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FilletSet {
    /// Edges, or faces whose edges are rounded.
    pub targets: Vec<NameId>,
    /// The radius in millimetres, greater than 0.
    pub radius: f64,
}
