//! The patterns of a sketch in the file: what each repeats, where, and what it leaves out, and what every point and
//! entity of an instance repeats. The instances are stored like all geometry, not made again from the seeds: objects of
//! the user made later lie between them in the order the solver works in.
//!
//! Added without a new version of the format: a file without patterns reads as before, and an older kernel refuses one
//! with them as an unknown field. So it does a pattern about a line or along a curve, as an unknown kind of layout, and
//! one of whose numbers follows an expression, as an unknown field.

use pm_expression::Expression;
use pm_naming::Name;
use pm_protocol::sketch_pattern::SketchSpacing;
use pm_sketch::{
    AngularDirection, ContentInstance, ContentPattern, CurveDirection, CurveSpacing, LinearDirection, PatternAxis,
    PatternExpressions, PatternLayout, Steps,
};
use serde::{Deserialize, Serialize};

use super::{NameIndex, expression};
use crate::errors::Refusal;
use crate::sketch_pattern::{spacing_of, spacing_view};

/// What a point or an entity of an instance repeats.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub(super) struct InstanceFile {
    /// The pattern.
    pattern: NameIndex,
    /// The original.
    of: NameIndex,
    /// The index of the instance along both directions, from 1.
    at: [u32; 2],
}

/// A pattern of a sketch.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub(super) struct PatternFile {
    pub(super) name: NameIndex,
    /// The entities it repeats.
    seeds: Vec<NameIndex>,
    layout: LayoutFile,
    /// The expressions the numbers follow; missing where they follow none. The instances are those of the
    /// last edit then, which need not be those of the numbers.
    #[serde(default, skip_serializing_if = "PatternExpressionsFile::is_empty")]
    expressions: PatternExpressionsFile,
    /// The indices of the instances that are not made.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    skipped: Vec<[u32; 2]>,
    /// The entities of instances the user took over, by their seeds.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    taken: Vec<TakenFile>,
}

/// The expressions of variables of the part that the numbers of a pattern follow, as their texts.
#[derive(Debug, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct PatternExpressionsFile {
    /// That of the number along the first direction, about the axis or along the curve.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    first: Option<String>,
    /// That of the number along the second direction.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    second: Option<String>,
    /// That of the distance along a curve.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    distance: Option<String>,
}

impl PatternExpressionsFile {
    /// Whether no number follows an expression.
    fn is_empty(&self) -> bool {
        self.first.is_none() && self.second.is_none() && self.distance.is_none()
    }
}

/// An entity of an instance that the pattern does not make, as one of the user stands in its place.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct TakenFile {
    seed: NameIndex,
    at: [u32; 2],
}

/// Where the instances of a pattern lie.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum LayoutFile {
    Linear {
        first: DirectionFile,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        second: Option<DirectionFile>,
    },
    Circular {
        center: NameIndex,
        count: u32,
        /// The step; missing where the pattern divides the full turn.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        turn: Option<TurnFile>,
    },
    /// About a line of a 3D sketch.
    CircularAboutLine {
        axis: NameIndex,
        count: u32,
        /// The step; missing where the pattern divides the full turn.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        turn: Option<TurnFile>,
    },
    AlongCurve {
        path: NameIndex,
        count: u32,
        /// The length along the curve from one instance to the next, in mm; missing where they lie evenly over it.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        distance: Option<f64>,
        /// From the end of the curve towards its start.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        reverse: bool,
        /// Whether the instances turn with the tangent.
        turned: bool,
    },
}

/// One direction of a linear pattern.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct DirectionFile {
    /// The construction line of the step.
    step: NameIndex,
    spacing: SketchSpacing,
    count: u32,
}

/// The step of a circular pattern.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct TurnFile {
    /// The construction arc of the step.
    step: NameIndex,
    spacing: SketchSpacing,
}

/// The index of an instance as the file keeps it.
fn index_of(steps: Steps) -> [u32; 2] {
    let (first, second) = steps.index();
    [first, second]
}

/// The steps to an instance of the file.
///
/// # Errors
/// [`Refusal::BadRequest`] for an index of 0: instances are counted from 1.
fn steps_of([first, second]: [u32; 2]) -> Result<Steps, Refusal> {
    if first == 0 || second == 0 {
        return Err(Refusal::BadRequest(format!("an instance at ({first}, {second})")));
    }
    Ok(Steps::to((first, second)))
}

impl InstanceFile {
    /// The file form of what an object repeats, with `name` the number of a name in the table of names.
    pub(super) fn of(instance: &ContentInstance, mut name: impl FnMut(&Name) -> NameIndex) -> InstanceFile {
        InstanceFile {
            pattern: name(&instance.pattern),
            of: name(&instance.of),
            at: index_of(instance.steps),
        }
    }

    /// What the object repeats, with `name` the name of a number.
    ///
    /// # Errors
    /// Those of [`steps_of`] and of `name`.
    pub(super) fn content(
        &self,
        name: impl Fn(NameIndex) -> Result<Name, Refusal>,
    ) -> Result<ContentInstance, Refusal> {
        Ok(ContentInstance {
            pattern: name(self.pattern)?,
            of: name(self.of)?,
            steps: steps_of(self.at)?,
        })
    }
}

impl PatternFile {
    /// The file form of a pattern, with `name` the number of a name in the table of names.
    pub(super) fn of(pattern: &ContentPattern, mut name: impl FnMut(&Name) -> NameIndex) -> PatternFile {
        let own = name(&pattern.name);
        let text_of = |expression: &Option<Expression>| expression.as_ref().map(|e| e.text().to_string());
        let seeds = pattern.seeds.iter().map(&mut name).collect();
        let mut direction = |d: &LinearDirection<Name>| DirectionFile {
            step: name(&d.step),
            spacing: spacing_view(d.spacing),
            count: d.count,
        };
        let layout = match &pattern.layout {
            PatternLayout::Linear { first, second } => LayoutFile::Linear {
                first: direction(first),
                second: second.as_ref().map(direction),
            },
            PatternLayout::Circular { axis, count, turn } => {
                let count = *count;
                let turn = |name: &mut dyn FnMut(&Name) -> NameIndex| {
                    turn.as_ref().map(|t| TurnFile {
                        step: name(&t.step),
                        spacing: spacing_view(t.spacing),
                    })
                };
                match axis {
                    PatternAxis::Center(center) => LayoutFile::Circular {
                        center: name(center),
                        count,
                        turn: turn(&mut name),
                    },
                    PatternAxis::Line(line) => LayoutFile::CircularAboutLine {
                        axis: name(line),
                        count,
                        turn: turn(&mut name),
                    },
                }
            }
            PatternLayout::Along(along) => LayoutFile::AlongCurve {
                path: name(&along.path),
                count: along.count,
                distance: match along.spacing {
                    CurveSpacing::Distance(distance) => Some(distance),
                    CurveSpacing::Even => None,
                },
                reverse: along.reverse,
                turned: along.turned,
            },
        };
        PatternFile {
            name: own,
            seeds,
            layout,
            expressions: PatternExpressionsFile {
                first: text_of(&pattern.expressions.first),
                second: text_of(&pattern.expressions.second),
                distance: text_of(&pattern.expressions.distance),
            },
            skipped: pattern.skipped.iter().map(|&steps| index_of(steps)).collect(),
            taken: pattern
                .taken
                .iter()
                .map(|(seed, steps)| TakenFile {
                    seed: name(seed),
                    at: index_of(*steps),
                })
                .collect(),
        }
    }

    /// The pattern named `own`, with `name` the name of a number. Whether its objects are of the kinds a pattern needs
    /// and its numbers in their limits, the sketch checks when it is built.
    ///
    /// # Errors
    /// Those of [`steps_of`], of [`expression`] and of `name`.
    pub(super) fn content(
        &self,
        own: Name,
        name: impl Fn(NameIndex) -> Result<Name, Refusal>,
    ) -> Result<ContentPattern, Refusal> {
        let direction = |d: &DirectionFile| {
            Ok::<_, Refusal>(LinearDirection {
                step: name(d.step)?,
                spacing: spacing_of(d.spacing),
                count: d.count,
            })
        };
        let angle = |t: &TurnFile| {
            Ok::<_, Refusal>(AngularDirection {
                step: name(t.step)?,
                spacing: spacing_of(t.spacing),
            })
        };
        Ok(ContentPattern {
            name: own,
            seeds: self.seeds.iter().map(|&seed| name(seed)).collect::<Result<_, _>>()?,
            layout: match &self.layout {
                LayoutFile::Linear { first, second } => PatternLayout::Linear {
                    first: direction(first)?,
                    second: second.as_ref().map(direction).transpose()?,
                },
                LayoutFile::Circular { center, count, turn } => PatternLayout::Circular {
                    axis: PatternAxis::Center(name(*center)?),
                    count: *count,
                    turn: turn.as_ref().map(angle).transpose()?,
                },
                LayoutFile::CircularAboutLine { axis, count, turn } => PatternLayout::Circular {
                    axis: PatternAxis::Line(name(*axis)?),
                    count: *count,
                    turn: turn.as_ref().map(angle).transpose()?,
                },
                LayoutFile::AlongCurve {
                    path,
                    count,
                    distance,
                    reverse,
                    turned,
                } => PatternLayout::Along(CurveDirection {
                    path: name(*path)?,
                    count: *count,
                    spacing: distance.map_or(CurveSpacing::Even, CurveSpacing::Distance),
                    reverse: *reverse,
                    turned: *turned,
                }),
            },
            expressions: PatternExpressions {
                first: self.expressions.first.as_deref().map(expression).transpose()?,
                second: self.expressions.second.as_deref().map(expression).transpose()?,
                distance: self.expressions.distance.as_deref().map(expression).transpose()?,
            },
            skipped: self.skipped.iter().map(|&at| steps_of(at)).collect::<Result<_, _>>()?,
            taken: self
                .taken
                .iter()
                .map(|taken| Ok((name(taken.seed)?, steps_of(taken.at)?)))
                .collect::<Result<_, Refusal>>()?,
        })
    }
}
