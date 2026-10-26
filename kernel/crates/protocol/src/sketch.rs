//! Editing a sketch.
//!
//! The session holds at most one open sketch: the UI opens the sketch of a sketch feature, applies batches of
//! operations, and finishes (the feature takes the edited sketch and the part regenerates) or cancels. A batch is one
//! step of the sketch's history and applies completely or not at all; later operations of a batch can refer to what
//! earlier ones create (a rectangle is one batch of points, lines and constraints). Every request returns the whole
//! [`SketchView`], because a solve can move every point.
//!
//! Points, entities and constraints are named by [`NameId`]s of the sketch's names. Positions are in the sketch's
//! own coordinates (its plane is z = 0).

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::envelope::{F32Buffer, U32Buffer};
use crate::name::NameId;

/// An operation on the open sketch, one per structural editing method of the kernel's sketch. Dragging is not an
/// operation: it has its own requests, because it runs many times per second and only its end enters the history.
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
        geometry: EntitySpec<SketchRef>,
        /// Construction geometry: solved, but part of no region.
        construction: bool,
    },
    /// A new constraint.
    AddConstraint {
        /// Which.
        constraint: ConstraintSpec<SketchRef>,
    },
    /// Delete a constraint.
    RemoveConstraint {
        /// Which.
        constraint: SketchRef,
    },
    /// Delete an entity and the constraints that use it.
    RemoveEntity {
        /// Which.
        entity: SketchRef,
    },
    /// Replace `remove` by `keep` everywhere and delete `remove`.
    MergePoints {
        /// The point that stays.
        keep: SketchRef,
        /// The point that goes.
        remove: SketchRef,
    },
    /// Split an entity at a point on it into two pieces.
    Split {
        /// The entity.
        entity: SketchRef,
        /// The point.
        at: SketchRef,
    },
    /// Split an entity at all its intersections and delete the piece nearest to `pick`.
    Trim {
        /// The entity.
        entity: SketchRef,
        /// Where the user clicked, in the sketch's coordinates.
        pick: [f64; 3],
    },
    /// Extend an entity at one end up to `target`.
    Extend {
        /// The entity.
        entity: SketchRef,
        /// The end point of the entity that moves.
        end: SketchRef,
        /// The entity it extends to.
        target: SketchRef,
    },
    /// Change the value of a dimension; the constraint keeps its name.
    SetValue {
        /// The value constraint.
        constraint: SketchRef,
        /// Its new value, in millimetres or radians as the constraint measures.
        value: f64,
    },
}

/// A reference to an object of the open sketch in an operation: an existing name, or an object an earlier operation
/// of the same batch creates.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SketchRef {
    /// An object that exists before the batch.
    Name {
        /// Its name.
        name: NameId,
    },
    /// The `index`-th object that operation `op` of the batch creates, both counted from 0. The operation must come
    /// earlier in the batch.
    Created {
        /// The operation in the batch.
        op: u32,
        /// The object among those the operation creates.
        index: u32,
    },
}

/// The geometry of an entity, on references `R` to its points: names in views, [`SketchRef`]s in operations. The kinds the UI can draw so far; the kernel's ellipses
/// and splines are added here together with their tools in the UI.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum EntitySpec<R> {
    /// A point that means something on its own.
    Point {
        /// The point.
        point: R,
    },
    /// A line segment.
    Line {
        /// Start point.
        start: R,
        /// End point.
        end: R,
    },
    /// A full circle.
    Circle {
        /// Centre point.
        center: R,
        /// Initial radius in millimetres.
        radius: f64,
    },
    /// A circular arc from `start` over `mid` to `end`.
    Arc {
        /// Centre point.
        center: R,
        /// Start point.
        start: R,
        /// A point on the arc, equally far from `start` and `end`.
        mid: R,
        /// End point.
        end: R,
    },
}

/// A constraint on references `R` to points and entities (names in views, [`SketchRef`]s in operations), one variant
/// per constraint of the kernel's sketch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ConstraintSpec<R> {
    /// A line parallel to the sketch's x axis.
    HorizontalLine {
        /// The line.
        line: R,
    },
    /// Two points on a line parallel to the x axis.
    HorizontalPoints {
        /// The first point.
        a: R,
        /// The second point.
        b: R,
    },
    /// A line parallel to the sketch's y axis.
    VerticalLine {
        /// The line.
        line: R,
    },
    /// Two points on a line parallel to the y axis.
    VerticalPoints {
        /// The first point.
        a: R,
        /// The second point.
        b: R,
    },
    /// Two parallel lines.
    Parallel {
        /// The first line.
        line_a: R,
        /// The second line.
        line_b: R,
    },
    /// Two perpendicular lines.
    Perpendicular {
        /// The first line.
        line_a: R,
        /// The second line.
        line_b: R,
    },
    /// Two lines on the same straight line.
    Collinear {
        /// The first line.
        line_a: R,
        /// The second line.
        line_b: R,
    },
    /// Two curves tangent at their common point or anywhere.
    Tangent {
        /// The first curve.
        curve_a: R,
        /// The second curve.
        curve_b: R,
    },
    /// Circles or arcs with the same centre.
    Concentric {
        /// The first circle or arc.
        a: R,
        /// The second circle or arc.
        b: R,
    },
    /// Two lines of equal length.
    EqualLength {
        /// The first line.
        line_a: R,
        /// The second line.
        line_b: R,
    },
    /// Circles or arcs of equal radius.
    EqualRadius {
        /// The first circle or arc.
        a: R,
        /// The second circle or arc.
        b: R,
    },
    /// A point in the middle of a line.
    Midpoint {
        /// The point.
        point: R,
        /// The line.
        line: R,
    },
    /// Two points mirrored at a line.
    Symmetric {
        /// The first point.
        a: R,
        /// The second point.
        b: R,
        /// The line.
        line: R,
    },
    /// A point on a curve.
    PointOnCurve {
        /// The point.
        point: R,
        /// The curve.
        curve: R,
    },
    /// A point that stays where it is.
    Fix {
        /// The point.
        point: R,
    },
    /// The distance between two points.
    PointPointDistance {
        /// The first point.
        a: R,
        /// The second point.
        b: R,
        /// The distance in millimetres.
        value: f64,
    },
    /// The distance of a point from a line.
    PointLineDistance {
        /// The point.
        point: R,
        /// The line.
        line: R,
        /// The distance in millimetres.
        value: f64,
    },
    /// The distance between two parallel lines.
    LineLineDistance {
        /// The first line.
        line_a: R,
        /// The second line.
        line_b: R,
        /// The distance in millimetres.
        value: f64,
    },
    /// The distance in x.
    HorizontalDistance {
        /// The first point.
        a: R,
        /// The second point.
        b: R,
        /// The distance in millimetres.
        value: f64,
    },
    /// The distance in y.
    VerticalDistance {
        /// The first point.
        a: R,
        /// The second point.
        b: R,
        /// The distance in millimetres.
        value: f64,
    },
    /// The angle between two lines, in radians.
    Angle {
        /// The first line.
        line_a: R,
        /// The second line.
        line_b: R,
        /// The angle in radians.
        value: f64,
    },
    /// The radius of a circle or arc.
    Radius {
        /// The circle or arc.
        circle: R,
        /// The radius in millimetres.
        value: f64,
    },
    /// The diameter of a circle or arc.
    Diameter {
        /// The circle or arc.
        circle: R,
        /// The diameter in millimetres.
        value: f64,
    },
    /// The opening angle of an arc, in radians, from 0 to 2π.
    ArcAngle {
        /// The arc.
        arc: R,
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
    /// The names the last request created, per operation of its batch and in the order of creation within each
    /// (e.g. a new point, or the pieces of a split). [`SketchRef::Created`] counts in the same way.
    pub created: Vec<Vec<NameId>>,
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
    pub geometry: EntitySpec<NameId>,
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
    pub constraint: ConstraintSpec<NameId>,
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
