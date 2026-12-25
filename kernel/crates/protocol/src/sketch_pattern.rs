//! Patterns of a sketch: entities repeated along one or two directions, about a point, in a 3D sketch about a line, or
//! along a curve.
//!
//! A pattern is an object of the sketch that owns its instances: points and entities of the sketch like any other, each
//! marked with what it repeats ([`InstanceOfView`]). Its step is geometry of the sketch, a construction line or arc,
//! whose dimension is the spacing: it is edited there like every dimension. A pattern along a curve has none and keeps
//! its distance itself. An operation gives the whole pattern anew
//! ([`SketchPatternSpec`]); a change of one keeps the steps it has.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::feature::{InstanceIndex, InstanceMarkerView};
use crate::name::NameId;
use crate::sketch::SketchRef;

/// What the length or the opening of a step spans.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SketchSpacing {
    /// From one instance to the next.
    Step,
    /// From the first instance to the last: the whole row, divided equally.
    Whole,
}

/// The step of a direction of a linear pattern.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SketchLinearStepSpec {
    /// The one the pattern has already, with what drives it: only in a change of a pattern.
    Kept,
    /// A new construction line with the dimension of its length.
    New {
        /// The line it is parallel to, in the direction from its start to its end: one of the sketch, or a straight
        /// edge or a line outside it, whose reference geometry the sketch takes. None for horizontal in the first
        /// direction and vertical in the second.
        along: Option<SketchRef>,
        /// The other way.
        reverse: bool,
        /// Its length, in mm: above 0.
        distance: f64,
    },
}

/// The step of a circular pattern that is no full turn.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SketchAngularStepSpec {
    /// The one the pattern has already, with what drives it: only in a change of a pattern.
    Kept,
    /// A new construction arc about the centre, or across the line, with the dimension of its opening.
    New {
        /// Clockwise instead of counterclockwise; about a line left-handed about the direction from its start to its
        /// end instead of right-handed.
        reverse: bool,
        /// Its opening, in radians: in (0, 2π).
        angle: f64,
    },
}

/// One direction of a linear pattern.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchDirectionSpec {
    /// Its step.
    pub step: SketchLinearStepSpec,
    /// What the step spans.
    pub spacing: SketchSpacing,
    /// The number of instances along it, the seed included: at least 1.
    pub count: u32,
}

/// The step of a circular pattern with what it spans.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchTurnSpec {
    /// The step.
    pub step: SketchAngularStepSpec,
    /// What it spans.
    pub spacing: SketchSpacing,
}

/// How far apart the instances of a pattern lie along a curve.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SketchCurveSpacing {
    /// Evenly over the whole curve: on an open one the last instance lies at its end, around a closed one the way from
    /// the last to the first is as long as every other.
    Even,
    /// By a length along the curve; beyond the end of an open one on along its tangent there, around a closed one on
    /// around.
    Distance {
        /// The length from one instance to the next, in mm: above 0.
        distance: f64,
    },
}

/// Where the instances of a pattern are to lie.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SketchPatternSpec {
    /// Along one direction or, in a grid, two.
    Linear {
        /// The first direction.
        first: SketchDirectionSpec,
        /// The second direction, if there is one.
        second: Option<SketchDirectionSpec>,
    },
    /// About a point.
    Circular {
        /// The point: one of the sketch, or a vertex or a point outside it, whose reference geometry the sketch takes.
        /// A change of a pattern that keeps its step keeps its centre.
        center: SketchRef,
        /// The number of instances, the seed included: at least 1.
        count: u32,
        /// The step; none divides the full turn.
        turn: Option<SketchTurnSpec>,
    },
    /// About a line, in a 3D sketch.
    CircularAboutLine {
        /// The line: one of the sketch, or a straight edge or a line outside it, whose reference geometry the sketch
        /// takes. A change of a pattern that keeps its step keeps its line.
        axis: SketchRef,
        /// The number of instances, the seed included: at least 1.
        count: u32,
        /// The step; none divides the full turn.
        turn: Option<SketchTurnSpec>,
    },
    /// Along a curve: what lies where the pattern begins on it is carried along it.
    AlongCurve {
        /// The curve: a line, an arc or a spline of the sketch, or an edge or a curve outside it, whose reference
        /// geometry the sketch takes.
        path: SketchRef,
        /// The number of instances, the seed included: at least 1.
        count: u32,
        /// How far apart they lie.
        spacing: SketchCurveSpacing,
        /// From the end of the curve towards its start.
        reverse: bool,
        /// The instances turn with the tangent of the curve; else they are shifted.
        turned: bool,
    },
}

/// The expressions of variables of the part that the numbers of a pattern follow. In an operation the
/// kernel evaluates them, and each number is the value of its expression, not the one the layout gives; one that names
/// no variable leaves only its value. The kernel reports those the numbers follow afterwards.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchPatternExpressions {
    /// That of the number along the first direction, about the point or the line, or along the curve; none if it
    /// follows none.
    pub first: Option<String>,
    /// That of the number along the second direction; none if it follows none or there is no second direction.
    pub second: Option<String>,
    /// That of the distance along a curve; none if it follows none or the layout has no distance.
    #[serde(default)]
    pub distance: Option<String>,
}

/// What a point or an entity of an instance repeats: it follows it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct InstanceOfView {
    /// The pattern the instance belongs to.
    pub pattern: NameId,
    /// The original: a point or an entity of no instance of this pattern.
    pub of: NameId,
    /// The instance. Of a point where a chain of instances ends it may lie one beyond the number.
    pub index: InstanceIndex,
}

/// The step of a pattern as the sketch has it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchStepView {
    /// The construction line or arc.
    pub entity: NameId,
    /// The dimension that holds its length or its opening; none if the user removed it.
    pub dimension: Option<NameId>,
    /// What it spans.
    pub spacing: SketchSpacing,
}

/// One direction of a linear pattern as the sketch has it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchDirectionView {
    /// Its step.
    pub step: SketchStepView,
    /// The number of instances along it, the seed included.
    pub count: u32,
}

/// Where the instances of a pattern lie, as the sketch has it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum SketchPatternLayoutView {
    /// Along one direction or two.
    Linear {
        /// The first direction.
        first: SketchDirectionView,
        /// The second direction, if there is one.
        second: Option<SketchDirectionView>,
    },
    /// About a point.
    Circular {
        /// The point.
        center: NameId,
        /// The number of instances, the seed included.
        count: u32,
        /// The step; none where the pattern divides the full turn.
        turn: Option<SketchStepView>,
    },
    /// About a line, in a 3D sketch.
    CircularAboutLine {
        /// The line.
        axis: NameId,
        /// The number of instances, the seed included.
        count: u32,
        /// The step; none where the pattern divides the full turn.
        turn: Option<SketchStepView>,
    },
    /// Along a curve.
    AlongCurve {
        /// The curve.
        path: NameId,
        /// The number of instances, the seed included.
        count: u32,
        /// How far apart they lie.
        spacing: SketchCurveSpacing,
        /// From the end of the curve towards its start.
        reverse: bool,
        /// The instances turn with the tangent of the curve; else they are shifted.
        turned: bool,
    },
}

/// A pattern of the open sketch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchPatternView {
    /// The name of the pattern.
    pub name: NameId,
    /// The entities it repeats.
    pub seeds: Vec<NameId>,
    /// Where its instances lie.
    pub layout: SketchPatternLayoutView,
    /// The expressions the numbers of the layout follow.
    pub expressions: SketchPatternExpressions,
    /// The instances it leaves out; one beyond its number acts again when the number grows.
    pub skipped: Vec<InstanceIndex>,
    /// Every instance within its number but the seed, skipped ones included, for the user to pick as one to skip or to
    /// bring back: where the point of the seed lies in it that the step starts at.
    pub instances: Vec<InstanceMarkerView>,
}
