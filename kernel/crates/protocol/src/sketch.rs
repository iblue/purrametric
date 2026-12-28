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
//!
//! Geometry from outside the sketch enters through derivations: [`SketchOp::Derive`] takes faces, edges and vertices
//! of the model before the sketch, or entities of earlier sketches, into it as fixed points and entities. An operation
//! may also name such an object directly where it needs a point or an entity of the sketch (e.g. a dimension to an
//! edge of the model): it stands for the reference geometry the sketch takes from it, an implicit derivation as
//! construction geometry that the kernel adds once per object and reuses. A curve has two images in the plane: its
//! projection, which its name stands for, and the points where it pierces the plane ([`SketchRef::Pierce`]).

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::envelope::{F32Buffer, U32Buffer};
use crate::error::ErrorView;
use crate::feature::InstanceIndex;
use crate::measure::ContinuityLevel;
use crate::name::NameId;
use crate::sketch_pattern::{InstanceOfView, SketchPatternExpressions, SketchPatternSpec, SketchPatternView};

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
    /// What one gesture draws: new entities with their points and constraints, which the kernel constructs. Creates its
    /// entities, then its new points, then its constraints.
    AddShape {
        /// What, from which points and positions.
        shape: ShapeSpec<SketchRef>,
        /// Construction geometry: solved, but part of no region. The diagonals of a centred rectangle always are.
        construction: bool,
    },
    /// A new constraint. Creates the constraint; a tangency or a perpendicularity that names a spline through points
    /// creates one per end of the spline that lies on the other curve, then what the kernel made to hold them (the
    /// point of the end on the curve, its handle, its leg).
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
    /// Delete a point of the user with the constraints on it and the entities that need it; a spline that has other fit
    /// points enough goes on through them.
    RemovePoint {
        /// Which.
        point: SketchRef,
    },
    /// Replace `remove` by `keep` everywhere and delete `remove`.
    MergePoints {
        /// The point that stays.
        keep: SketchRef,
        /// The point that goes.
        remove: SketchRef,
    },
    /// Split a curve with two ends into two pieces. A curve of an offset is made one of the user first, by this and by
    /// every other edit of its extent or its shape: the parallel of a freeform curve becomes a spline by control
    /// points, whose points and legs are not among what the edit reports, but for `ConvertSpline`. Creates the pieces
    /// in the order along it, then its new points, the one between the pieces first if it is new, then its new
    /// constraints.
    Split {
        /// The entity.
        entity: SketchRef,
        /// Where.
        at: SplitPlaceSpec<SketchRef>,
    },
    /// Split an entity at all its intersections and delete the piece nearest to `pick`.
    Trim {
        /// The entity.
        entity: SketchRef,
        /// Where the user clicked, in the sketch's coordinates.
        pick: [f64; 3],
    },
    /// Extend a line, an arc or an open spline at one end up to `target`. A spline keeps its shape and its old end and
    /// goes on to a new one: creates its new points and the legs of its new handles. Then creates the constraint that
    /// keeps the end on the target, if the target takes one; then, for an arc whose middle is held or used by something
    /// else, a new middle and, if the old one stays, the constraint that holds it on the circle.
    Extend {
        /// The entity.
        entity: SketchRef,
        /// The end point of the entity to go on from; that of a line or an arc moves.
        end: SketchRef,
        /// The entity it extends to.
        target: SketchRef,
    },
    /// Round the corner of two Lines, Arcs or conics with a tangent Arc. The corner stays on both supporting curves.
    /// Creates the Arc, its centre, start, middle and end, then two tangencies, two constraints of the
    /// corner on the curves and the radius. Each shortened Arc with a referenced midpoint adds its new
    /// midpoint and a constraint of the old one on its circle. An equal length and a point held in the middle of a
    /// segment stay those of the segment up to the sharp corner; the latter adds a constraint of the point on the
    /// curve. A shortened conic adds its new apex and its new shoulder; its fullness (`rho`) goes.
    Fillet {
        /// The corner point.
        corner: SketchRef,
        /// The radius of the arc, in mm.
        radius: f64,
    },
    /// Cut the corner of two lines straight. The corner stays on both supporting lines, and the ends of the chamfer are
    /// held at their distances from it. Creates the line, its end on `first` and its end on the other line, then two
    /// constraints of the corner on the lines, the first distance, and what holds the second end: that it is as far
    /// from the corner, the second distance, or the angle. An equal length and a point held in the middle of a line
    /// stay as for `Fillet`.
    Chamfer {
        /// The corner point.
        corner: SketchRef,
        /// The line the first distance lies on.
        first: SketchRef,
        /// How the chamfer is measured.
        size: SketchChamferSpec,
    },
    /// Mirror entities of the sketch at a line. Each gets an image of its kind that follows it by constraints (its
    /// points symmetric about the line, the radius of a circle equal) and is an entity of its own otherwise. A point on
    /// the line belongs to the source and to the image and is held on the line; what is its own image or has one already
    /// gets no other. Creates the images, each followed by the legs of a spline, then the new points, then the
    /// constraints. An object of the model before the sketch is no source: it is converted first.
    Mirror {
        /// The entities, at least one.
        entities: Vec<SketchRef>,
        /// The line: one of the sketch, or a straight edge or a line outside it, whose reference geometry the sketch
        /// takes.
        line: SketchRef,
    },
    /// Offset curves of the sketch, in the plane of a planar sketch or in the flat of a Surface Sketch: chains and
    /// areas move as wholes, by the rules of the offset of [`SketchOp::Derive`]. The offset is a derivation of the
    /// sketch from its own entities ([`SketchDerivationView::own_sources`]): it follows them, what is asked of it moves
    /// them, and an edit of one of its entities makes this one an entity of the user. Creates the derivation, then its
    /// entities, then its points. An object of the model before the sketch is no source: [`SketchOp::Derive`] offsets
    /// it.
    OffsetEntities {
        /// The entities, at least one; one given twice counts once, and a copy on another turn of a Surface Sketch
        /// stands for its original.
        entities: Vec<SketchRef>,
        /// The distance in mm, as for [`DerivationKindSpec::Offset`].
        distance: f64,
        /// Whether its entities are construction geometry.
        construction: bool,
    },
    /// Repeat entities of the sketch along one or two directions or about a point. The pattern owns its instances:
    /// points and entities of the sketch that follow their originals. A conic brings its legs. Creates the pattern,
    /// then per direction its step, a construction line or arc, with its new points (its end; of an arc its middle and
    /// its end), its direction and its dimension (of an arc the dimension alone). An object of the model before the
    /// sketch is no seed: it is converted first.
    AddPattern {
        /// The entities, at least one.
        seeds: Vec<SketchRef>,
        /// Where the instances lie; every step is new.
        layout: SketchPatternSpec,
        /// The expressions of its numbers; missing for none.
        #[serde(default)]
        expressions: SketchPatternExpressions,
        /// The instances not to make.
        skipped: Vec<InstanceIndex>,
    },
    /// Change what a pattern repeats, where its instances lie and which it leaves out; its kind stays. The
    /// spacing is the value of the dimension of its step. Creates what its new steps create, as `AddPattern` does.
    SetPattern {
        /// The pattern.
        pattern: SketchRef,
        /// The entities it repeats from now on, at least one; a conic it does not repeat yet brings its legs.
        seeds: Vec<SketchRef>,
        /// Where the instances lie from now on, with the steps it keeps and new ones.
        layout: SketchPatternSpec,
        /// The expressions of its numbers from now on; missing for none, also where it followed one.
        #[serde(default)]
        expressions: SketchPatternExpressions,
        /// The instances not to make from now on.
        skipped: Vec<InstanceIndex>,
    },
    /// Delete a pattern with its instances and its steps; what it repeats stays, and a point of an instance on which an
    /// entity of the user ends becomes a point of the user.
    RemovePattern {
        /// The pattern.
        pattern: SketchRef,
    },
    /// Dissolve a pattern: its instances become entities of the user where they are, under their names and with
    /// everything on them, and the pattern goes with its steps, but for a step another pattern repeats or turns about.
    /// Creates the relations every instance gets, those the repeated entities have among each other; their dimensions
    /// stay theirs alone.
    DissolvePattern {
        /// The pattern.
        pattern: SketchRef,
    },
    /// Show the handle of an open spline at one of its ends: a point where the derivative there puts it and its leg, a
    /// construction line from the end to it; the spline keeps its shape. Creates the point, then the leg; nothing where
    /// the end has a handle already.
    ShowHandle {
        /// The spline.
        entity: SketchRef,
        /// Its end point.
        end: SketchRef,
    },
    /// Insert a point into a spline at the point of its curve nearest to `position`: a fit point there, or a control
    /// point more by a knot there, the curve kept (of a spline through points whose nodes follow its points nearly
    /// kept). Creates the new points of the spline, then its new legs.
    InsertSplinePoint {
        /// The spline.
        entity: SketchRef,
        /// Where the user pointed, in the sketch's coordinates.
        position: [f64; 3],
    },
    /// Raise the degree of a spline by control points by one, its curve kept. Creates its new points, then its new
    /// legs.
    RaiseSplineDegree {
        /// The spline.
        entity: SketchRef,
    },
    /// Make a spline through points one by control points of the same curve, or a cubic one by control points whose
    /// inner knots are simple one through points; the parallel of a freeform curve in an offset one by control points
    /// of the user. Creates its new points, then its new legs.
    ConvertSpline {
        /// The spline.
        entity: SketchRef,
    },
    /// Join two ends of curves by a bridge: a spline by control points of the degree k₀ + k₁ + 1 for the continuities
    /// Gk₀ and Gk₁ at its ends, which continues the curves there and is held to them by constraints (per end of G1 or
    /// more that of its continuity and its tension). Creates the spline, its new points, its legs and its constraints.
    Bridge {
        /// The two ends.
        ends: [BridgeEndSpec; 2],
    },
    /// Change the value of a dimension; the constraint keeps its name. A dimension that follows an expression stops
    /// following it.
    SetValue {
        /// The value constraint.
        constraint: SketchRef,
        /// Its new value, in millimetres or radians or without a unit, as the constraint measures.
        value: f64,
    },
    /// Set the value of a dimension to the value of an expression of the variables of the part; the dimension follows
    /// the expression afterwards if it names a variable ([`DimensionView::expression`]), and stops following one if it
    /// names none.
    SetExpression {
        /// The value constraint.
        constraint: SketchRef,
        /// The expression as typed, with or without a leading `=`.
        expression: String,
    },
    /// Change the string and the font of a text; it keeps its name and its points.
    SetText {
        /// The text.
        entity: SketchRef,
        /// The string, `\n` between its lines.
        text: String,
        /// The name of the font.
        font: String,
    },
    /// Place the label of a dimension; the geometry does not change.
    SetLabel {
        /// The dimension.
        constraint: SketchRef,
        /// The offset of the label from the anchor of the dimension (see [`DimensionView::anchor`]), in the sketch's
        /// coordinates (z = 0 in a planar sketch).
        label: [f64; 3],
    },
    /// Take geometry from outside the sketch into it: faces (their edges), edges and vertices of the model before the
    /// sketch, entities and points of earlier sketches; while the part is edited in the context of an assembly also
    /// faces, edges and vertices of another component, by the names the sketch knows them by
    /// ([`crate::part::RequestBody::SketchSurroundings`]). All sources are of one part. Creates the derivation, then
    /// its entities, then its points.
    Derive {
        /// What the derivation does with its sources.
        kind: DerivationKindSpec,
        /// The objects, at least one.
        sources: Vec<NameId>,
        /// Whether its entities are construction geometry (reference geometry, part of no region).
        construction: bool,
    },
    /// Delete a derivation with its entities and the constraints on them; a point of it that the sketch still uses
    /// becomes a point of the sketch.
    RemoveDerivation {
        /// The derivation.
        derivation: SketchRef,
    },
    /// Break the link of a derivation: it no longer follows its sources, and everything it yields stays where it is,
    /// fixed ([`SketchDerivationView::held`]); what an offset of entities of the sketch yields becomes geometry of the
    /// user, and the offset goes. What it shared with another derivation is of each its own from then on.
    /// Refused for the boundary of a Surface Sketch, for a derivation that is held already, and for a link to another
    /// component that was made while the part was edited from another occurrence ([`SketchLinkView::from`]).
    HoldDerivation {
        /// The derivation, by its name: one the sketch has.
        derivation: SketchRef,
    },
    /// Change what a derivation does within its kind, e.g. the distance of an offset; it keeps its name, and what it
    /// still yields keeps its names and the constraints on it.
    SetDerivationKind {
        /// The derivation, by its name: one the sketch has.
        derivation: SketchRef,
        /// What it does now, of the same kind as before.
        kind: DerivationKindSpec,
    },
}

/// How a chamfer of a sketch is measured from the sharp corner. The first distance is that on the first line.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SketchChamferSpec {
    /// The same distance on both lines.
    Equal {
        /// The distance in mm.
        distance: f64,
    },
    /// A distance on each line.
    Distances {
        /// The distance on the first line in mm.
        first: f64,
        /// The distance on the second line in mm.
        second: f64,
    },
    /// A distance on the first line and the angle between it and the chamfer.
    DistanceAngle {
        /// The distance in mm.
        distance: f64,
        /// The angle in radians, inside the triangle that is cut off.
        angle: f64,
    },
}

/// What a derivation does with its sources.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum DerivationKindSpec {
    /// The orthogonal projection into the plane of the sketch (Convert Entities).
    Convert,
    /// The projection moved sideways (Offset Entities): for a positive distance outward of a closed chain, and an open
    /// one away from the first of the faces and regions among the sources that lies on one side of it.
    Offset {
        /// The distance in millimetres with the side as its sign, not zero.
        distance: f64,
    },
    /// The points where the curves cross the plane of the sketch.
    Intersection,
    /// The outline of curved faces seen along the normal of the sketch (Silhouette Entities).
    Silhouette,
    /// The planes of construction planes and planar faces in a 3D sketch, which points and lines are put on.
    Plane,
    /// The boundary of the Faces of a Surface Sketch laid flat, which the sketch has with itself: a request cannot add
    /// or remove it.
    Boundary,
}

/// A reference to an object of the open sketch in an operation: an existing name, or an object an earlier operation
/// of the same batch creates.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SketchRef {
    /// An object that exists before the batch: an object of the sketch, or a vertex or an edge of the model before the
    /// sketch or an entity or a point of an earlier sketch, which stands for the reference geometry the sketch takes
    /// from it (see the module).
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
    /// A point a curve is built on: a point of a circle or an arc of the sketch, or of the reference geometry the
    /// sketch takes from an object outside it (see the module).
    PointOf {
        /// The curve, as in [`SketchRef::Name`].
        curve: NameId,
        /// Which of its points.
        role: CurvePoint,
    },
    /// The point where a curve outside the sketch pierces its plane, where there are several the one nearest to a place:
    /// a point of the reference geometry the sketch takes from the curve (see the module). Merging a point of the sketch
    /// into it puts the point on the curve in space.
    Pierce {
        /// The curve: an edge of the model, or an entity of an earlier sketch.
        curve: NameId,
        /// The place that tells which of its points is meant.
        near: PierceNear,
    },
    /// A point or an entity on another turn of a Surface Sketch whose Faces go around: its copy `turn` turns on, as
    /// the sketch shows it in its shadows, made where it does not exist yet. The copy follows the original.
    OnTurn {
        /// The point or the entity.
        of: TurnedRef,
        /// The turn, counted from the object: negative against the direction of the turns, 0 the object itself.
        turn: i32,
    },
}

/// The place that tells which of the points where a curve pierces the plane [`SketchRef::Pierce`] refers to.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum PierceNear {
    /// A point of the sketch as it lies before the batch.
    Point {
        /// Its name.
        name: NameId,
    },
    /// A place in the coordinates of the sketch, as that of a point to snap to ([`SnapKindView::Pierce`]).
    Place {
        /// The place, in mm.
        at: [f64; 3],
    },
}

/// The point or the entity of the sketch whose copy on another turn [`SketchRef::OnTurn`] refers to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum TurnedRef {
    /// One that exists before the batch, as in [`SketchRef::Name`].
    Name {
        /// Its name.
        name: NameId,
    },
    /// One that an earlier operation of the batch creates, as in [`SketchRef::Created`].
    Created {
        /// The operation in the batch.
        op: u32,
        /// The object among those the operation creates.
        index: u32,
    },
    /// A point a curve is built on, as in [`SketchRef::PointOf`].
    PointOf {
        /// The curve.
        curve: NameId,
        /// Which of its points.
        role: CurvePoint,
    },
}

/// A point a curve is built on, for [`SketchRef::PointOf`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum CurvePoint {
    /// The centre of a circle or an arc.
    Center,
    /// The point in the middle of an arc.
    Mid,
    /// The end of the segment a curve outside the sketch covers seen edge-on that lies nearer to the image of its start
    /// (see [`SnapKindView::Outermost`]).
    Start,
    /// The other end of that segment.
    End,
}

/// The axis through the centre of a circle that a quadrant lies on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SnapAxisView {
    /// The x axis of the sketch: the quadrant has the y of the centre.
    Horizontal,
    /// The y axis of the sketch: the quadrant has the x of the centre.
    Vertical,
}

/// An end of the segment a curve covers seen edge-on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SegmentEndView {
    /// The end nearer to the image of the start of the curve.
    Start,
    /// The other end.
    End,
}

/// What a point to snap to is: the curves it lies on tell the UI which relations a snap to it makes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SnapKindView {
    /// Where two curves cross or touch.
    Intersection {
        /// The first curve.
        curve_a: NameId,
        /// The second curve.
        curve_b: NameId,
        /// The turn of the flat of a Surface Sketch on which the second curve passes the point, counted from the turn
        /// of the first; 0 where both meet on one turn, as in every other sketch.
        turn: i32,
    },
    /// An outermost point of a circle or an arc along an axis of the sketch.
    Quadrant {
        /// The circle or arc.
        curve: NameId,
        /// The axis through its centre.
        axis: SnapAxisView,
    },
    /// Where a line from the anchor touches a circle or an arc.
    Tangent {
        /// The circle or arc.
        curve: NameId,
    },
    /// Where a line from the anchor stands perpendicular on a curve.
    Foot {
        /// The curve.
        curve: NameId,
        /// Whether the curve is a circle or an arc, which the line then runs through the centre of; else a line.
        round: bool,
    },
    /// The middle of a straight curve outside the sketch.
    Midpoint {
        /// The curve.
        curve: NameId,
    },
    /// The middle of an arc outside the sketch.
    ArcMiddle {
        /// The arc.
        curve: NameId,
    },
    /// The centre of a circle, an ellipse or an arc of either outside the sketch.
    Center {
        /// The curve, as it lies in space: its image in the sketch may be another kind.
        curve: NameId,
    },
    /// An outermost point of a curve outside the sketch that is no line and that the sketch sees edge-on, e.g. the top
    /// of a circle seen from its side: an end of the segment the curve covers.
    Outermost {
        /// The curve, as it lies in space.
        curve: NameId,
        /// Which end, by which an operation names it ([`CurvePoint::Start`], [`CurvePoint::End`]).
        end: SegmentEndView,
    },
    /// Where a curve outside the sketch pierces its plane or touches it: a point of the curve in space, unlike the other
    /// points of its image. An operation names it by the curve and the place ([`SketchRef::Pierce`],
    /// [`PierceNear::Place`]).
    Pierce {
        /// The curve.
        curve: NameId,
    },
}

/// What a curve outside the open sketch, an edge of the model or a curve of an earlier sketch, becomes in the sketch,
/// where a relation to it holds: of a curve with several images the first, which a relation names.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CurveImageView {
    /// The curve.
    pub curve: NameId,
    /// What it becomes.
    pub image: CurveImageKind,
}

/// The kinds of curves a sketch takes from outside.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum CurveImageKind {
    /// A line: the image of a line, and of any other curve seen edge-on.
    Line {
        /// Its unit direction, in the sketch's coordinates.
        direction: [f64; 3],
    },
    /// A circle or an arc of one.
    Round {
        /// Its centre, in the sketch's coordinates.
        center: [f64; 3],
    },
    /// An ellipse or an arc of one, e.g. the image of a circle in a tilted plane.
    Ellipse,
    /// The curve as it is, or its image as it is.
    FixedCurve,
}

/// A point to snap to that is no point of the sketch (see [`crate::part::RequestBody::SnapPoints`]).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SnapPointView {
    /// Where, in the sketch's coordinates.
    pub position: [f64; 3],
    /// Where the pointer finds it, in the sketch's coordinates: `position`, but for the middle, the centre and the
    /// outermost points of a curve outside the plane of the sketch where that curve has them, off the plane.
    pub seen: [f64; 3],
    /// What it is.
    pub kind: SnapKindView,
    /// The turn of the flat of a Surface Sketch it is offered on, from those the last view of the sketch showed: the
    /// curves it names are seen on this turn (the second curve of a crossing on this turn plus the turn of the
    /// crossing). 0 in every other sketch.
    pub turn: i32,
}

/// The geometry of an entity, on references `R` to its points: names in views, [`SketchRef`]s in operations. Every
/// kind of the kernel's sketch; the UI draws the kinds it has tools for, and shows every kind (an ellipse taken from
/// the model, for example).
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
    /// A full ellipse, given by the ends of its perpendicular semi-axes.
    Ellipse {
        /// Centre point.
        center: R,
        /// The end of one semi-axis.
        major: R,
        /// The end of the other semi-axis.
        minor: R,
    },
    /// An arc of an ellipse from `start` over `mid` to `end`.
    EllipticalArc {
        /// Centre point.
        center: R,
        /// The end of one semi-axis.
        major: R,
        /// The end of the other semi-axis.
        minor: R,
        /// Start point.
        start: R,
        /// A point on the arc between `start` and `end`.
        mid: R,
        /// End point.
        end: R,
    },
    /// An arc of an ellipse, a parabola or a hyperbola from `start` to `end` whose tangents there meet in `apex` and
    /// which passes `shoulder`, a point on the way from the middle of the chord to the apex. How far along it lies, as
    /// a fraction, is how full the arc is ([`ConstraintSpec::Rho`]). Adding one adds its legs, a construction line from
    /// each end to the apex.
    Conic {
        /// Start point.
        start: R,
        /// End point.
        end: R,
        /// Where the tangents at the ends meet.
        apex: R,
        /// The point of the arc on the way from the middle of the chord to the apex.
        shoulder: R,
    },
    /// A spline through fit points: the cubic B-spline through `points` in their order, its parameter running from 0
    /// at the first point to 1 at the last by the square roots of the distances between consecutive points, or by
    /// `nodes`.
    InterpolatingSpline {
        /// The fit points in their order along the spline, at least two (three for a closed one), none twice.
        points: Vec<R>,
        /// How the ends are fixed.
        ends: SplineEndsSpec<R>,
        /// The parameters at the fit points of a spline that has its own, e.g. a piece of another spline: one per point,
        /// ascending from 0, to 1 at the last point of an open spline; a closed one has one more, 1, for its return to
        /// the first point.
        nodes: Option<Vec<f64>>,
    },
    /// A spline by control points: the B-spline of `degree` over `points`, clamped from the first point to the last
    /// (open) or periodic (closed), its parameter over [0, 1], over the uniform knots or `knots`. Adding one adds its
    /// control polygon, a construction line between each two neighbouring control points.
    ControlPointSpline {
        /// The control points in their order, at least degree + 1, none twice.
        points: Vec<R>,
        /// The degree, from 1 to the highest degree of a curve of the kernel (11); 3 or more for a closed spline, and
        /// a spline of degree 1 or 2 has degree + 1 points (one span), as every curve of the kernel is C2.
        degree: u32,
        /// True for a periodic spline, which closes on itself.
        closed: bool,
        /// The knots of a spline that has its own (from an edit that kept its shape): of an open one the n + degree + 1
        /// of its clamped knot vector from 0 to 1, of a closed one the n + 1 of one period from 0 to 1, for n points;
        /// none for the uniform ones.
        knots: Option<Vec<f64>>,
    },
    /// A text set in a font: its curves are the pieces of the outlines of its glyphs. `origin` lies on the baseline of
    /// the first line at the start of the first character, `top` above it by the height of the text, perpendicular to
    /// the baseline; the em of the font is 1 / 0.72 of the height.
    Text {
        /// The start of the baseline of the first line.
        origin: R,
        /// The point above `origin` by the height.
        top: R,
        /// The string, `\n` between its lines.
        text: String,
        /// The name of the font, e.g. `OpenSans-Regular.ttf`, one the kernel's fonts have.
        font: String,
    },
    /// A curve taken from the model as it is, which its points do not define (e.g. a B-spline edge, or a closed
    /// circle in a 3D sketch); its shape is in the polylines of its view. Only views carry it: a derivation takes it
    /// from the model, and an operation that adds one is refused.
    FixedCurve {
        /// The points at its start and its end; none for a closed curve.
        ends: Option<[R; 2]>,
    },
    /// A plane of a 3D sketch, which points and lines are put on: one of the planes of its frame, which are the base
    /// planes of the part, or one taken from a construction plane or a planar face. Only views carry it: the sketch
    /// has the planes of its frame, a derivation takes the others, and an operation that adds one is refused.
    FixedPlane {
        /// A point of the plane, in the coordinates of the sketch.
        origin: [f64; 3],
        /// Its unit normal, in the coordinates of the sketch.
        normal: [f64; 3],
        /// The base plane it is, for a plane of the frame; none for one taken from the model.
        base: Option<crate::feature::BasePlane>,
    },
}

/// How the ends of a spline through fit points are fixed.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SplineEndsSpec<R> {
    /// An open spline from its first point to its last. At each end its handle where it has one, a point H off the
    /// curve: the derivative by the parameter of the spline is 3·(H − P₀) at the start and 3·(Pₙ − H) at the end;
    /// otherwise a natural end, without a second derivative.
    Open {
        /// The handle at the first point.
        start: Option<R>,
        /// The handle at the last point.
        end: Option<R>,
    },
    /// A closed spline: it returns from its last point to its first, smooth there as everywhere.
    Closed,
}

/// Where an entity is split, on references `R` to points.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SplitPlaceSpec<R> {
    /// At a point that lies on the entity.
    At {
        /// The point.
        point: R,
    },
    /// At a new point: the point of the entity nearest to a position.
    Nearest {
        /// Where the user clicked, in the sketch's coordinates.
        position: [f64; 3],
    },
}

/// What one gesture draws, on references `R` to points; one variant per shape of the kernel's sketch. Positions are in
/// the sketch's coordinates. Clicks that determine no shape are refused.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ShapeSpec<R> {
    /// The circular arc from `start` to `end` through a position, with a new centre and a new point in its middle.
    ArcThrough {
        /// Start point.
        start: R,
        /// End point.
        end: R,
        /// A position on the arc, which sets its bulge.
        through: [f64; 3],
    },
    /// The circular arc around `center` from `start` up to a direction, with a new point in its middle.
    CenterArc {
        /// Centre point.
        center: R,
        /// Start point; the radius is its distance from the centre.
        start: R,
        /// A position in the direction of the end, seen from the centre.
        towards: [f64; 3],
        /// The end point, if the arc ends on one; else a new point on the circle.
        end: Option<R>,
        /// Whether the arc runs counterclockwise from `start`, else clockwise, seen from where `normal` points to.
        counterclockwise: bool,
        /// The direction across the plane the arc is drawn in, in a 3D sketch the work plane; a planar sketch has its
        /// own plane and does not ask.
        normal: [f64; 3],
    },
    /// The circular arc from `start` to `end` that leaves `start` in a direction, with a new centre and a new point in
    /// its middle.
    TangentArc {
        /// Start point.
        start: R,
        /// End point.
        end: R,
        /// The direction the arc leaves its start in.
        tangent: [f64; 3],
    },
    /// A straight slot around the centres of its ends: two lines and two half circles, tangent, of equal radius.
    Slot {
        /// The centre of the arc at the start of the axis.
        first: R,
        /// The centre of the arc at the end of the axis.
        second: R,
        /// A position whose distance from the axis is the radius.
        width: [f64; 3],
    },
    /// A rectangle along the axes from two opposite corners, its sides horizontal and vertical by constraints.
    Rectangle {
        /// A corner.
        first: R,
        /// The corner opposite to it.
        opposite: R,
    },
    /// A rectangle along the axes from its centre and a corner, with its diagonals as construction lines.
    CenterRectangle {
        /// Centre point.
        center: R,
        /// A corner.
        corner: R,
    },
    /// A regular polygon around `center` with a corner at `corner`, on a construction circle through its corners.
    Polygon {
        /// Centre point.
        center: R,
        /// A corner.
        corner: R,
        /// The number of sides.
        sides: u32,
    },
    /// A text that stands upright from `origin` on, with a new point above it by the height.
    Text {
        /// The start of the baseline of the first line.
        origin: R,
        /// The height.
        height: f64,
        /// The string, with `\n` between its lines.
        text: String,
        /// The name of the font it is set in.
        font: String,
    },
    /// A circle around `center` through a position.
    Circle {
        /// Centre point.
        center: R,
        /// A position on the circle, which sets its radius.
        on: [f64; 3],
    },
    /// An ellipse around `center` with a semi-axis to `major`, the other one across it, with a new point at its end.
    Ellipse {
        /// Centre point.
        center: R,
        /// The end of one semi-axis.
        major: R,
        /// A position whose distance from the line of that semi-axis is the length of the other.
        width: [f64; 3],
    },
    /// The conic from `start` to `end` whose tangents there meet in `apex`, with its shoulder at a new point: the foot
    /// of a position on the way from the middle of the chord to the apex. It gets a construction line from each end to
    /// the apex where there is none.
    Conic {
        /// Start point.
        start: R,
        /// End point.
        end: R,
        /// Where the tangents at the ends meet.
        apex: R,
        /// A position beside the shoulder, which sets how full the conic is.
        shoulder: [f64; 3],
    },
}

/// A constraint on references `R` to points and entities (names in views, [`SketchRef`]s in operations, indices of names
/// in a file), one variant per constraint of the kernel's sketch. What files written before a field existed leave out has
/// a default.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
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
    /// A line parallel to the sketch's z axis, in a spatial sketch.
    DepthLine {
        /// The line.
        line: R,
    },
    /// Two points on a line parallel to the z axis, in a spatial sketch.
    DepthPoints {
        /// The first point.
        a: R,
        /// The second point.
        b: R,
    },
    /// A point on a plane of a 3D sketch (an entity [`EntitySpec::FixedPlane`]).
    PointOnPlane {
        /// The point.
        point: R,
        /// The plane.
        plane: R,
    },
    /// A line on a plane of a 3D sketch: both of its ends on it.
    LineOnPlane {
        /// The line.
        line: R,
        /// The plane.
        plane: R,
    },
    /// Two parallel lines.
    Parallel {
        /// The first line.
        line_a: R,
        /// The second line.
        line_b: R,
    },
    /// Two curves at a right angle, at least one of them a line: two lines wherever they lie; a line and a circle or an
    /// arc, whose centre the straight line then runs through, in a 3D sketch across the tangent of the arc at an end
    /// they share; a line and a curve the sketch takes from the model as it is (a fixed curve), at a point the sketch
    /// puts on both, a conic, at an end of it on the line, or a spline by control points, at an end they share. An
    /// operation may name an open spline through points for a curve: it stands for the leg of its end that lies on the
    /// other curve (the line from the end to its handle, which the kernel shows), and the sketch then holds the
    /// constraint on that leg.
    Perpendicular {
        /// The first curve; read also as `lineA`, its name in files written while the relation was one of two lines.
        #[serde(alias = "lineA")]
        curve_a: R,
        /// The second curve; read also as `lineB`.
        #[serde(alias = "lineB")]
        curve_b: R,
    },
    /// Two lines on the same straight line.
    Collinear {
        /// The first line.
        line_a: R,
        /// The second line.
        line_b: R,
    },
    /// Two curves tangent at their common point or anywhere; a curve the sketch takes from the model as it is (a fixed
    /// curve) only at a point the sketch puts on both (an end they share, or a point held on a curve), a conic only at
    /// such a point that is an end of it, a spline by control points only at an end they share. An operation may name
    /// an open spline through points for a curve: it stands for the leg of its end that lies on the other curve (the
    /// line from the end to its handle, which the kernel shows), and the sketch then holds the constraint on that leg.
    Tangent {
        /// The first curve.
        curve_a: R,
        /// The second curve.
        curve_b: R,
    },
    /// Two curves curvature continuous (G2) at their common end point, which holds their tangency: any two of arcs,
    /// conics, curves of the model and splines by control points but two curves of the model, and a line with another
    /// line or with a spline by control points, as nothing else can be straight at its end.
    CurvatureContinuous {
        /// The first curve.
        curve_a: R,
        /// The second curve.
        curve_b: R,
    },
    /// Two curves G3 continuous at their common end point (their curvature also changes alike there), which holds G2:
    /// of the same pairs as `CurvatureContinuous`.
    G3 {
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
    /// Two pairs of points of the same distance: `b` as far from `a` as `d` from `c`.
    EqualDistance {
        /// The start of the first distance.
        a: R,
        /// The end of the first distance.
        b: R,
        /// The start of the second distance.
        c: R,
        /// The end of the second distance.
        d: R,
    },
    /// Circles or arcs of equal radius.
    EqualRadius {
        /// The first circle or arc.
        a: R,
        /// The second circle or arc.
        b: R,
    },
    /// A point in the middle of a curve with two ends, where the curve halves its length: of a line, an arc, or a
    /// curve the sketch takes from the model as it is (a fixed curve).
    Midpoint {
        /// The point.
        point: R,
        /// The curve; read also as `line`, its name in files written while the middle was that of a line only.
        #[serde(alias = "line")]
        curve: R,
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
    /// The distance in z, in a spatial sketch.
    DepthDistance {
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
        /// Whether it is the angle to the reverse direction of `line_b`: the other pair of sectors between the lines.
        #[serde(default)]
        supplementary: bool,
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
    /// The fullness of a conic: how far its shoulder lies from the middle of its chord towards its apex, as a fraction
    /// of that way. Its dimension lies from the middle of the chord to the shoulder.
    Rho {
        /// The conic.
        conic: R,
        /// The fraction, above 0 and below 1.
        value: f64,
    },
    /// The distance from `a` to `b` as a multiple of a `parts`-th of the distance from `c` to `d`, e.g. the tension
    /// of an end of a bridge: its first leg over the chord between its ends divided by its degree. Its dimension lies
    /// along the measured distance.
    DistanceRatio {
        /// The start of the measured distance.
        a: R,
        /// The end of the measured distance.
        b: R,
        /// The start of the reference distance.
        c: R,
        /// The end of the reference distance.
        d: R,
        /// The number of equal parts of the reference distance the value counts in, at least 1.
        parts: u32,
        /// The ratio, above 0.
        value: f64,
    },
    /// The point on the curve at the fraction `value` of its range, by its parameter: the contact of a bridge inside a
    /// curve. A line, an arc, a spline by control points or a curve taken from the model with ends. Its dimension lies
    /// from the start of the curve to the point.
    CurveFraction {
        /// The point.
        point: R,
        /// The curve.
        curve: R,
        /// The fraction, above 0 and below 1.
        value: f64,
    },
}

/// The space a sketch lies in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SketchSpaceView {
    /// The plane z = 0 of its frame: its points have z = 0.
    Planar,
    /// The space of its frame: its points have three coordinates.
    Spatial,
}

/// The open sketch as the UI draws it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchView {
    /// The sketch feature being edited.
    pub feature: NameId,
    /// Whether the sketch lies in the plane z = 0 of its frame or in the space of it (a 3D sketch).
    pub space: SketchSpaceView,
    /// The sketch's coordinate system in world coordinates.
    pub frame: FrameView,
    /// All points, solved, the origin among them.
    pub points: Vec<SketchPointView>,
    /// The origin: the point (0, 0) of the sketch, fixed there. The UI draws it as the origin, not as a point, and
    /// offers no drag or deletion of it; it snaps to it and constrains it as any point.
    pub origin: NameId,
    /// All entities.
    pub entities: Vec<SketchEntityView>,
    /// All constraints.
    pub constraints: Vec<SketchConstraintView>,
    /// The regions of the solved sketch, for showing which areas a feature could use.
    pub regions: Vec<RegionView>,
    /// The names the last request created, per operation of its batch and in the order of creation within each
    /// (e.g. a new point, or the pieces of a split). [`SketchRef::Created`] counts in the same way.
    pub created: Vec<Vec<NameId>>,
    /// The objects of this view that the history of the sketch does not hold: the points, entities, constraints,
    /// derivations and patterns a preview adds to it, those its operations create (`created`) and those the kernel
    /// makes for them, e.g. the reference geometry of an object outside the sketch that an operation names. Empty
    /// unless this is a preview. They are no objects of the sketch: the UI offers none of them to the pointer, and an
    /// operation that names one is refused.
    pub previewed: Vec<NameId>,
    /// The derivations: geometry taken from outside the sketch.
    pub derivations: Vec<SketchDerivationView>,
    /// The patterns: entities repeated along a direction or about a point.
    pub patterns: Vec<SketchPatternView>,
    /// Whether the open sketch has a state to go back to.
    pub can_undo: bool,
    /// Whether the open sketch has a state to go forward to.
    pub can_redo: bool,
    /// A number that changes whenever the state of the sketch's history does, and only then: not with a preview or a
    /// drag. What the UI asked about the sketch stays valid while it stays the same.
    pub revision: u32,
    /// What a Surface Sketch adds: its Faces laid into the flat and its turns; none for a sketch in a plane or in
    /// space.
    pub surface: Option<SurfaceSketchView>,
}

/// What the view of a Surface Sketch adds: its Faces laid into the flat, the turns of the flat that are shown, and what
/// the flat does to lengths. Points of the flat are in the sketch's coordinates, where its sketch lies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SurfaceSketchView {
    /// The Faces laid into the flat, sent with the reply that opens the sketch and only then: they do not change while
    /// it is open, and the UI keeps them until it closes.
    pub laid: Option<LaidFacesView>,
    /// The turns shown, in increasing order, the main turn 0 among them: as far as the sketch reaches and one more on
    /// each side, or with turns about a point up to the cut.
    pub turns: Vec<TurnView>,
    /// With turns about a point, the cut beyond which the flat does not reach, drawn as a line: from the centre to as
    /// far as the turns are drawn.
    pub cut: Option<[[f64; 2]; 2]>,
    /// The number of Faces of the sketch.
    pub face_count: u32,
    /// The largest relative change of a length from the Faces to the flat; none where every length is true by
    /// construction (every Face is unrolled).
    pub largest_strain: Option<f64>,
    /// The largest change of the angle between two directions from the Faces to the flat, in radians; none where every
    /// Face is unrolled, which keeps every angle.
    pub largest_angle_change: Option<f64>,
    /// Whether the flat goes around: the Faces form a band, and the flat repeats in turns.
    pub goes_around: bool,
}

/// The Faces of a Surface Sketch laid into the flat on its main turn.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct LaidFacesView {
    /// The Faces, each laid into the flat on the main turn.
    pub faces: Vec<LaidFaceView>,
    /// The Edges between two Faces that lie on each other inside the main turn, drawn solid: `x, y` per point of the
    /// flat.
    pub joins: Vec<F32Buffer>,
    /// Where the main turn ends and the next one begins, drawn dashed: `x, y` per point of the flat.
    pub ends: Vec<F32Buffer>,
}

/// A Face of a Surface Sketch laid into the flat on the main turn: its mesh, with the point in the flat and the point on
/// the Face of every corner.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct LaidFaceView {
    /// The Face.
    pub face: NameId,
    /// `x, y` per corner: its point in the flat.
    pub flat: F32Buffer,
    /// `x, y, z` per corner: its point on the Face, in world coordinates.
    pub positions: F32Buffer,
    /// `x, y, z` per corner: the normal of the Face there, out of the material.
    pub normals: F32Buffer,
    /// The normal of the Face at the middle of each side of each triangle, as [`FaceMesh::side_normals`] has it, so
    /// that the laid mesh shades on the Faces as their own meshes do: `x, y, z` per side, three per triangle in the
    /// order of its sides (corner 0 to 1, 1 to 2, 2 to 0).
    ///
    /// [`FaceMesh::side_normals`]: crate::FaceMesh::side_normals
    pub side_normals: F32Buffer,
    /// Indices into the corners, three per triangle, counterclockwise seen from outside the Face.
    pub triangles: U32Buffer,
    /// The outline of the triangles in the flat: closed chains of indices into the corners, to be filled even-odd.
    pub outline: Vec<U32Buffer>,
    /// `length, angle` per corner: how much the flat changes the Face there, the relative change of a length and the
    /// change of the angle between two directions in radians, at most (0, 0 on a Face that is unrolled): what the strain
    /// tint shows.
    pub changes: F32Buffer,
}

/// The Faces of a Surface Sketch at a stage of the movement between the Faces and its flat: where Unwrap and Wrap show
/// them at that stage. Where every Face unrolls in closed form they bend through shapes that keep their lengths;
/// otherwise every corner moves straight from its point on the Faces to its point in the flat.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct UnwrapStageView {
    /// The stage, from 0 (on the Faces) to 1 (in the flat, in the plane of the sketch).
    pub stage: f64,
    /// The turns other than the main one on which the corners of the Faces are given, in increasing order: those the
    /// view of the sketch shows.
    pub turns: Vec<i32>,
    /// The Faces, in the order of [`LaidFacesView::faces`].
    pub faces: Vec<StagedFaceView>,
}

/// A Face of a Surface Sketch laid into the flat at a stage of the movement between the Faces and the flat, with the
/// corners and triangles of [`LaidFaceView`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct StagedFaceView {
    /// `x, y, z` per corner: its point at this stage, in world coordinates.
    pub positions: F32Buffer,
    /// `x, y, z` per corner: the normal there, out of the material.
    pub normals: F32Buffer,
    /// The normal at the middle of each side of each triangle, as [`LaidFaceView::side_normals`].
    pub side_normals: F32Buffer,
    /// Per turn of [`UnwrapStageView::turns`], `x, y, z` per corner: its point on that turn at this stage, on which
    /// the curves of the sketch on that turn are drawn.
    pub on_turns: Vec<F32Buffer>,
}

/// A turn of the flat of a Surface Sketch that the view shows.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct TurnView {
    /// Its number: 0 for the main turn, k for the turn the motion R carries the main turn onto k times.
    pub turn: i32,
    /// Rᵏ, which carries the main turn onto this one, as `[c, s, x, y]`: (px, py) goes to
    /// (c·px − s·py + x, s·px + c·py + y).
    pub motion: [f64; 4],
    /// Where its label is drawn; none for the main turn, which is not labelled.
    pub label: Option<[f64; 2]>,
    /// The part of the flat the turn is drawn in, as a polygon; none where it is drawn in the whole plane.
    pub clip: Option<Vec<[f64; 2]>>,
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
    /// The separate end that lies on this one and forms an unbranched corner of two segments with it. A tool that cuts
    /// the corner (Sketch Fillet, Sketch Chamfer) merges the two.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[ts(optional)]
    pub corner_partner: Option<NameId>,
    /// The curves the constraints hold it on, but for those that are built on it: a relation of the point with one of
    /// them says nothing new, and where the point is dragged, they lie under the pointer.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    #[ts(optional, as = "Option<Vec<NameId>>")]
    pub held_on: Vec<NameId>,
    /// The point that stands for those that have the same x as this one wherever the sketch goes, itself among them:
    /// two points of a planar sketch keep the same x where this is the same. A relation that says so says nothing new.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[ts(optional)]
    pub same_x: Option<NameId>,
    /// The same for y.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[ts(optional)]
    pub same_y: Option<NameId>,
    /// The derivation it belongs to, if it is taken from outside the sketch or is of an offset of entities of the
    /// sketch ([`SketchDerivationView::own_sources`]): it follows what it is taken from.
    pub derivation: Option<NameId>,
    /// The point it is the copy of on another turn of a Surface Sketch: it follows its original.
    pub copy: Option<TurnCopyView>,
    /// What it repeats in an instance of a pattern: it follows its original.
    pub instance: Option<InstanceOfView>,
}

/// The original of a copy on another turn of a Surface Sketch, which the copy follows, and the turn.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct TurnCopyView {
    /// The original: a point or an entity that is no copy.
    pub of: NameId,
    /// The turn of the copy, counted from the original; never 0.
    pub turn: i32,
}

/// A derivation of the open sketch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchDerivationView {
    /// Its name.
    pub name: NameId,
    /// What it does.
    pub kind: DerivationKindSpec,
    /// The objects outside the sketch it takes geometry from; none for the boundary of a Surface Sketch, a held
    /// derivation and an offset of entities of the sketch.
    pub sources: Vec<NameId>,
    /// The entities of the sketch itself an offset is taken from ([`SketchOp::OffsetEntities`]), which it follows; none
    /// for every other derivation.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    #[ts(optional, as = "Option<Vec<NameId>>")]
    pub own_sources: Vec<NameId>,
    /// Whether its entities are construction geometry.
    pub construction: bool,
    /// Whether it is held: a copy of a sketch could not take its sources over, or its link was broken or lies in an
    /// assembly, so it keeps what it yields where it is and does not follow the model.
    pub held: bool,
    /// Its link to another component of the assembly the part is edited in, if it takes its geometry from one.
    pub link: Option<SketchLinkView>,
    /// How far what a `Convert` of a planar sketch takes lies beside the plane of the sketch, in millimetres: the
    /// nearest and the farthest distance over the ranges of its curves. Absent where it lies in the plane, for every
    /// other kind, in a sketch in space or on Faces and for a held derivation, which has no source to measure.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[ts(optional)]
    pub beside: Option<[f64; 2]>,
}

/// The link of a derivation of the open sketch to another component of the assembly around: the sketch follows it when
/// the in-context values of the part are updated ([`crate::assembly::AssemblyRequest::UpdateInContext`]).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchLinkView {
    /// The component, from the root of the assembly down.
    pub component: Vec<NameId>,
    /// The occurrence the part was edited from when the link was made, where it is another one than now: the
    /// derivation is held here, as its geometry lies where the component lies as seen from there. None for a link made
    /// from the occurrence edited now.
    pub from: Option<Vec<NameId>>,
}

/// An object of another component as the open sketch knows it, for the operations on the sketch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SurroundingObjectView {
    /// The object in the meshes of the component's definition.
    pub object: NameId,
    /// The name the sketch knows it by.
    pub known: NameId,
}

/// What a copy of a sketch does not keep of its source as it is, by the names of the source, for the user to confirm
/// before the copy is made.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum CopyLossView {
    /// A derivation is held: the copy keeps what it yields now, fixed where it lies, and no longer follows its sources.
    Held {
        /// The derivation.
        derivation: NameId,
        /// What it does.
        kind: DerivationKindSpec,
        /// The objects outside the sketch it takes its geometry from.
        sources: Vec<NameId>,
    },
    /// The boundary of the Faces of a Surface Sketch is left out, with the constraints on it.
    Boundary {
        /// The derivation of the boundary.
        derivation: NameId,
        /// The constraints left out with it.
        constraints: Vec<NameId>,
    },
    /// The points and entities on other turns of a Surface Sketch no longer follow their originals: a point stays as a
    /// point of its own, an entity is left out with the constraints on it.
    Turns {
        /// The copy points that stay as points of their own.
        points: Vec<NameId>,
        /// The copy entities left out.
        entities: Vec<NameId>,
        /// The constraints left out with them.
        constraints: Vec<NameId>,
    },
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
    /// Points along the solved curves, `x, y, z` in the sketch's coordinates, dense enough for drawing: one polyline
    /// per connected piece (the curve of most entities, each contour of a text); for a point entity and an entity
    /// without a valid curve at its solved position its points.
    pub polylines: Vec<F32Buffer>,
    /// The derivation it belongs to, if it is taken from outside the sketch or is of an offset of entities of the
    /// sketch ([`SketchDerivationView::own_sources`]): it follows what it is taken from.
    pub derivation: Option<NameId>,
    /// The entity it is the copy of on another turn of a Surface Sketch: construction that follows its original, the
    /// shadow of the original there that relations name.
    pub copy: Option<TurnCopyView>,
    /// What it repeats in an instance of a pattern: it follows its seed.
    pub instance: Option<InstanceOfView>,
    /// How full a conic is ([`ConstraintSpec::Rho`]), whether a dimension holds it or not; absent for every other kind.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[ts(optional)]
    pub fullness: Option<f64>,
    /// The characters of a text its font has no glyph for, each once, in the order in which they first appear: a box
    /// stands in the place of each. Absent for a text the font has all characters of and for every other kind.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[ts(optional)]
    pub missing_characters: Option<String>,
}

/// One end of a bridge.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct BridgeEndSpec {
    /// The curve the bridge continues: a line, an arc, a conic, a curve taken from the model or a spline by control
    /// points (of G0 any curve with ends).
    pub curve: SketchRef,
    /// Where the bridge touches the curve.
    pub contact: BridgeContactSpec,
    /// The continuity with the curve there.
    pub continuity: ContinuityLevel,
    /// The tension of an end of G1 or more, above 0: its first leg over the chord between the ends of the bridge,
    /// times its degree, so that 1 spreads the control points of a straight bridge evenly; a G0 end takes none.
    pub tension: f64,
}

/// Where a bridge touches a curve.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum BridgeContactSpec {
    /// At an end point of the curve.
    End {
        /// The end point.
        point: SketchRef,
    },
    /// Inside the curve, at its point nearest to `position`, which a `CurveFraction` holds there (a place within the
    /// linear resolution of an end is that end); the bridge leaves towards the other contact, against it if `flip`.
    Near {
        /// Where the user pointed, in the sketch's coordinates.
        position: [f64; 3],
        /// Whether the bridge leaves against the other contact.
        flip: bool,
    },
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
    /// What it measures and where it lies, if it is a dimension.
    pub dimension: Option<DimensionView>,
}

/// A dimension as the solved sketch has it, in the sketch's coordinates: what the UI draws it from, without computing
/// geometry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DimensionView {
    /// The value of its quantity now, in millimetres or radians: its value once solved.
    pub value: f64,
    /// Where it lies.
    pub geometry: DimensionGeometryView,
    /// The point its label is placed relative to: the middle of a distance, the centre of a circle, the vertex of an
    /// angle.
    pub anchor: [f64; 3],
    /// Where the user put its label, as the offset from `anchor`; none until placed.
    pub label: Option<[f64; 3]>,
    /// The expression of variables of the part it follows, whose value `value` is once solved; none if it follows
    /// none.
    pub expression: Option<String>,
}

/// Where a dimension lies, in the sketch's coordinates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum DimensionGeometryView {
    /// A distance between `a` and `b`: along `axis` (the unit x, y or z axis) for a distance in x, y or z, along a to
    /// b without one. For a distance from a line, `b` is the foot of `a` on it.
    Linear {
        /// The first point.
        a: [f64; 3],
        /// The second point.
        b: [f64; 3],
        /// The axis, if not along a to b.
        axis: Option<[f64; 3]>,
    },
    /// The radius or diameter of a circle or an arc, in the plane across `normal`.
    Radial {
        /// The centre.
        center: [f64; 3],
        /// The radius.
        radius: f64,
        /// Whether it is the diameter.
        diameter: bool,
        /// The unit normal of its plane: +z in a planar sketch.
        normal: [f64; 3],
    },
    /// An angle at `vertex` from the unit direction `from`, turning about `normal` by `sweep` (counterclockwise seen
    /// from the normal if positive); the opposite sector, from the reverse of `from`, has the same angle. In a planar
    /// sketch the normal is +z and the sweep signed, in space the sweep is positive.
    Angular {
        /// The vertex.
        vertex: [f64; 3],
        /// The direction the sector starts at.
        from: [f64; 3],
        /// The signed angle of the sector, in radians.
        sweep: f64,
        /// The unit normal the sector turns about.
        normal: [f64; 3],
    },
}

/// An object picked for a dimension (see [`crate::part::RequestBody::DimensionCandidates`]), as found on a turn of the
/// flat of a Surface Sketch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DimensionPick {
    /// A point or an entity of the sketch, or an object of the model before it, as in [`SketchRef::Name`].
    pub name: NameId,
    /// The turn it was picked on: 0 for the object itself, as in every other sketch; otherwise its copy there, as
    /// [`SketchRef::OnTurn`] refers to it.
    pub turn: i32,
}

/// A dimension a selection allows (see [`crate::part::RequestBody::DimensionCandidates`]): the constraint with the
/// value it measures now, so that adding it changes no geometry, and where it lies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DimensionCandidate {
    /// The dimension, on the references an operation adds it with: an object picked on another turn as its copy there.
    pub constraint: ConstraintSpec<SketchRef>,
    /// What it measures and where it lies.
    pub dimension: DimensionView,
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
    /// Whether the region belongs to the profile of the sketch as a whole, which a feature takes when no region is
    /// chosen: by the even-odd rule, a contour inside another one is a hole of it, and one inside that hole is solid.
    pub in_sketch_profile: bool,
    /// In a model view, whether a feature that goes along the normal of the region is made reversed (`flip`) when it is
    /// made of this region, so that it goes the way a user expects: only for a region of a 3D sketch, whose normal its
    /// contour gives and no one chose, and which then goes up, or for an upright region to the side a sketch on the
    /// nearest base plane faces. It counts once, when the feature is made. False in a sketch view.
    pub starts_reversed: bool,
    /// For a region of an open Surface Sketch, where its corners lie on the Faces laid into the flat
    /// ([`LaidFacesView`]), so that it is drawn on their triangles wherever the view shows them: on the Faces, in the
    /// flat and on the way between; `positions` are then its points in the flat, on the main turn. None otherwise.
    pub laid: Option<LaidRegionView>,
}

/// Why curves of a 3D sketch bound no regions.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum RegionGapView {
    /// No curves of the sketch close a contour.
    NotClosed,
    /// Curves close contours that lie in no plane.
    NotFlat {
        /// The curves.
        entities: Vec<NameId>,
        /// How far they leave the plane they come nearest to, in mm.
        deviation: f64,
    },
    /// The regions of these curves cannot be formed.
    Failed {
        /// The curves.
        entities: Vec<NameId>,
        /// Why.
        error: ErrorView,
    },
}

/// Where the corners of a region of an open Surface Sketch lie on its Faces laid into the flat: each in a triangle of
/// a laid Face, so that its point wherever the laid Faces are shown is the sum of the points of the corners of that
/// triangle there, each times its weight.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct LaidRegionView {
    /// Per corner the laid Face it lies on, by its index among [`LaidFacesView::faces`], and the triangle of that Face
    /// it lies in, by its index among the triangles of the Face: two per corner.
    pub triangles: U32Buffer,
    /// Per corner its weights at the three corners of that triangle, in their order: three per corner.
    pub weights: F32Buffer,
}
