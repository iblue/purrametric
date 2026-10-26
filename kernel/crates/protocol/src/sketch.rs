//! Editing a sketch.
//!
//! The session holds at most one open sketch: the UI opens the sketch of a sketch feature, applies operations, and
//! finishes (the feature takes the edited sketch and the part regenerates) or cancels. Every operation returns the
//! whole [`SketchView`], because a solve can move every point.
//!
//! Points, entities and constraints are named by [`NameId`]s of the sketch's names. Positions are in the sketch's
//! own coordinates (its plane is z = 0).

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::envelope::{F32Buffer, U32Buffer};
use crate::name::NameId;

/// An operation on the open sketch, one per editing method of the kernel's sketch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SketchOp {
    /// A new point.
    AddPoint {
        /// Where.
        position: [f64; 3],
    },
    /// A new entity on existing points.
    AddEntity {
        /// What kind, on which points.
        geometry: EntitySpec,
        /// Construction geometry: solved, but part of no region.
        construction: bool,
    },
    /// A new constraint.
    AddConstraint {
        /// Which.
        constraint: ConstraintSpec,
    },
    /// Delete a constraint.
    RemoveConstraint {
        /// Which.
        constraint: NameId,
    },
    /// Delete an entity and the constraints that use it.
    RemoveEntity {
        /// Which.
        entity: NameId,
    },
    /// Replace `remove` by `keep` everywhere and delete `remove`.
    MergePoints {
        /// The point that stays.
        keep: NameId,
        /// The point that goes.
        remove: NameId,
    },
    /// Split an entity at a point on it into two pieces.
    Split {
        /// The entity.
        entity: NameId,
        /// The point.
        at: NameId,
    },
    /// Split an entity at all its intersections and delete the piece nearest to `pick`.
    Trim {
        /// The entity.
        entity: NameId,
        /// Where the user clicked, in the sketch's coordinates.
        pick: [f64; 3],
    },
    /// Extend an entity at one end up to `target`.
    Extend {
        /// The entity.
        entity: NameId,
        /// The end point of the entity that moves.
        end: NameId,
        /// The entity it extends to.
        target: NameId,
    },
    /// Pull a point towards `target` and solve, without analysis (many times per second while dragging).
    Drag {
        /// The point.
        point: NameId,
        /// Where the pointer is, in the sketch's coordinates.
        target: [f64; 3],
    },
}

/// The geometry of an entity, on the names of its points. The kinds the UI can draw so far; the kernel's ellipses
/// and splines are added here together with their tools in the UI.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum EntitySpec {
    /// A point that means something on its own.
    Point {
        /// The point.
        point: NameId,
    },
    /// A line segment.
    Line {
        /// Start point.
        start: NameId,
        /// End point.
        end: NameId,
    },
    /// A full circle.
    Circle {
        /// Centre point.
        center: NameId,
        /// Initial radius in millimetres.
        radius: f64,
    },
    /// A circular arc from `start` over `mid` to `end`.
    Arc {
        /// Centre point.
        center: NameId,
        /// Start point.
        start: NameId,
        /// A point on the arc, equally far from `start` and `end`.
        mid: NameId,
        /// End point.
        end: NameId,
    },
}

/// A constraint on the names of points and entities, one variant per constraint of the kernel's sketch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ConstraintSpec {
    /// A line parallel to the sketch's x axis.
    HorizontalLine {
        /// The line.
        line: NameId,
    },
    /// Two points on a line parallel to the x axis.
    HorizontalPoints {
        /// The first point.
        a: NameId,
        /// The second point.
        b: NameId,
    },
    /// A line parallel to the sketch's y axis.
    VerticalLine {
        /// The line.
        line: NameId,
    },
    /// Two points on a line parallel to the y axis.
    VerticalPoints {
        /// The first point.
        a: NameId,
        /// The second point.
        b: NameId,
    },
    /// Two parallel lines.
    Parallel {
        /// The first line.
        line_a: NameId,
        /// The second line.
        line_b: NameId,
    },
    /// Two perpendicular lines.
    Perpendicular {
        /// The first line.
        line_a: NameId,
        /// The second line.
        line_b: NameId,
    },
    /// Two lines on the same straight line.
    Collinear {
        /// The first line.
        line_a: NameId,
        /// The second line.
        line_b: NameId,
    },
    /// Two curves tangent at their common point or anywhere.
    Tangent {
        /// The first curve.
        curve_a: NameId,
        /// The second curve.
        curve_b: NameId,
    },
    /// Circles or arcs with the same centre.
    Concentric {
        /// The first circle or arc.
        a: NameId,
        /// The second circle or arc.
        b: NameId,
    },
    /// Two lines of equal length.
    EqualLength {
        /// The first line.
        line_a: NameId,
        /// The second line.
        line_b: NameId,
    },
    /// Circles or arcs of equal radius.
    EqualRadius {
        /// The first circle or arc.
        a: NameId,
        /// The second circle or arc.
        b: NameId,
    },
    /// A point in the middle of a line.
    Midpoint {
        /// The point.
        point: NameId,
        /// The line.
        line: NameId,
    },
    /// Two points mirrored at a line.
    Symmetric {
        /// The first point.
        a: NameId,
        /// The second point.
        b: NameId,
        /// The line.
        line: NameId,
    },
    /// A point on a curve.
    PointOnCurve {
        /// The point.
        point: NameId,
        /// The curve.
        curve: NameId,
    },
    /// A point that stays where it is.
    Fix {
        /// The point.
        point: NameId,
    },
    /// The distance between two points.
    PointPointDistance {
        /// The first point.
        a: NameId,
        /// The second point.
        b: NameId,
        /// The distance in millimetres.
        value: f64,
    },
    /// The distance of a point from a line.
    PointLineDistance {
        /// The point.
        point: NameId,
        /// The line.
        line: NameId,
        /// The distance in millimetres.
        value: f64,
    },
    /// The distance between two parallel lines.
    LineLineDistance {
        /// The first line.
        line_a: NameId,
        /// The second line.
        line_b: NameId,
        /// The distance in millimetres.
        value: f64,
    },
    /// The distance in x.
    HorizontalDistance {
        /// The first point.
        a: NameId,
        /// The second point.
        b: NameId,
        /// The distance in millimetres.
        value: f64,
    },
    /// The distance in y.
    VerticalDistance {
        /// The first point.
        a: NameId,
        /// The second point.
        b: NameId,
        /// The distance in millimetres.
        value: f64,
    },
    /// The angle between two lines, in radians.
    Angle {
        /// The first line.
        line_a: NameId,
        /// The second line.
        line_b: NameId,
        /// The angle in radians.
        value: f64,
    },
    /// The radius of a circle or arc.
    Radius {
        /// The circle or arc.
        circle: NameId,
        /// The radius in millimetres.
        value: f64,
    },
    /// The diameter of a circle or arc.
    Diameter {
        /// The circle or arc.
        circle: NameId,
        /// The diameter in millimetres.
        value: f64,
    },
    /// The opening angle of an arc, in radians, from 0 to 2π.
    ArcAngle {
        /// The arc.
        arc: NameId,
        /// The opening angle in radians.
        value: f64,
    },
}

/// The open sketch as the UI draws it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchView {
    /// The sketch feature being edited.
    pub feature: NameId,
    /// The sketch's coordinate system in world coordinates.
    pub frame: FrameView,
    /// All points, solved.
    pub points: Vec<SketchPointView>,
    /// All entities.
    pub entities: Vec<SketchEntityView>,
    /// All constraints.
    pub constraints: Vec<SketchConstraintView>,
    /// The regions of the solved sketch, for showing which areas a feature could use.
    pub regions: Vec<RegionView>,
    /// The names the last operation created, in the order of creation (e.g. a new point, or the pieces of a split).
    pub created: Vec<NameId>,
    /// The constraints that contradict each other, if the last structural operation found any.
    pub conflicting: Vec<NameId>,
    /// Whether the open sketch has a state to go back to.
    pub can_undo: bool,
    /// Whether the open sketch has a state to go forward to.
    pub can_redo: bool,
}

/// A coordinate system: origin and unit axes, in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FrameView {
    /// The origin.
    pub origin: [f64; 3],
    /// The x axis.
    pub x: [f64; 3],
    /// The y axis.
    pub y: [f64; 3],
    /// The z axis, the normal of the sketch's plane.
    pub z: [f64; 3],
}

/// A point of the open sketch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchPointView {
    /// Its name.
    pub name: NameId,
    /// Where it is, in the sketch's coordinates.
    pub position: [f64; 3],
    /// Whether the constraints determine it completely.
    pub defined: bool,
}

/// An entity of the open sketch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchEntityView {
    /// Its name.
    pub name: NameId,
    /// What it is, on which points; the radius of a circle is the solved one.
    pub geometry: EntitySpec,
    /// Construction geometry.
    pub construction: bool,
    /// Whether the constraints determine it completely.
    pub defined: bool,
    /// Points along the solved curve, `x, y, z` in the sketch's coordinates, dense enough for drawing.
    pub polyline: F32Buffer,
}

/// A constraint of the open sketch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchConstraintView {
    /// Its name.
    pub name: NameId,
    /// What it constrains.
    pub constraint: ConstraintSpec,
}

/// A region of a sketch: an area bounded by its entities.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct RegionView {
    /// Its name, the name a feature refers to it by.
    pub name: NameId,
    /// The area as triangles, for drawing and picking: `x, y, z` per corner, in world coordinates in a model view
    /// and in the sketch's coordinates in a sketch view.
    pub positions: F32Buffer,
    /// Indices into `positions`, three per triangle.
    pub triangles: U32Buffer,
}
