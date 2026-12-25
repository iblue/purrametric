//! The patterns of a sketch between the protocol and the kernel: the layout an operation gives, and what the view
//! shows.

use pm_expression::{Expression, VariableValues};
use pm_protocol::feature::{InstanceIndex, InstanceMarkerView};
use pm_protocol::sketch::SketchRef as WireRef;
use pm_protocol::sketch_pattern::{
    InstanceOfView, SketchAngularStepSpec, SketchCountExpressions, SketchDirectionSpec, SketchDirectionView,
    SketchLinearStepSpec, SketchPatternLayoutView, SketchPatternSpec, SketchPatternView, SketchSpacing, SketchStepView,
    SketchTurnSpec,
};
use pm_sketch::{
    AngularStep, CountExpressions, EntityId, InstanceOf, LinearDirection, LinearStep, PatternAngle, PatternAxis,
    PatternDirection, PatternId, PatternLayout, PatternSpec, Sketch, SketchRef, Spacing, StepSpec,
};

use crate::errors::Refusal;
use crate::names::NameTable;
use crate::variables::count_expression;

/// What a pattern of an operation refers to: the lines its directions run along, and its centre or the line it lies
/// about. Its seeds are entities of the sketch.
pub(crate) fn outside_of(layout: &SketchPatternSpec) -> Vec<WireRef> {
    let along = |direction: &SketchDirectionSpec| match direction.step {
        SketchLinearStepSpec::Kept => None,
        SketchLinearStepSpec::New { along, .. } => along,
    };
    match layout {
        SketchPatternSpec::Linear { first, second } => along(first)
            .into_iter()
            .chain(second.as_ref().and_then(along))
            .collect(),
        SketchPatternSpec::Circular { center: axis, .. } | SketchPatternSpec::CircularAboutLine { axis, .. } => {
            vec![*axis]
        }
    }
}

/// The layout of an operation with its references as `reference` gives them.
///
/// # Parameters
/// - `new`: whether the pattern is made: it has no step to keep.
///
/// # Errors
/// [`Refusal::BadRequest`] for a kept step of a new pattern and for a number that is not finite; those of `reference`.
pub(crate) fn pattern_of(
    layout: &SketchPatternSpec,
    new: bool,
    reference: impl Fn(&WireRef) -> Result<SketchRef, Refusal>,
) -> Result<PatternSpec<SketchRef, SketchRef>, Refusal> {
    let kept = || {
        if new {
            return Err(Refusal::BadRequest("a new pattern has no step to keep".to_string()));
        }
        Ok(())
    };
    let finite = |value: f64| {
        if value.is_finite() {
            Ok(value)
        } else {
            Err(Refusal::BadRequest(format!("a step of {value}")))
        }
    };
    let direction = |d: &SketchDirectionSpec| {
        Ok::<_, Refusal>(PatternDirection {
            step: match &d.step {
                SketchLinearStepSpec::Kept => {
                    kept()?;
                    StepSpec::Kept
                }
                SketchLinearStepSpec::New {
                    along,
                    reverse,
                    distance,
                } => StepSpec::New(LinearStep {
                    along: along.as_ref().map(&reference).transpose()?,
                    reverse: *reverse,
                    distance: finite(*distance)?,
                }),
            },
            spacing: spacing_of(d.spacing),
            count: d.count,
        })
    };
    let angle = |SketchTurnSpec { step, spacing }: &SketchTurnSpec| {
        Ok::<_, Refusal>(PatternAngle {
            step: match *step {
                SketchAngularStepSpec::Kept => {
                    kept()?;
                    StepSpec::Kept
                }
                SketchAngularStepSpec::New { reverse, angle } => StepSpec::New(AngularStep {
                    reverse,
                    angle: finite(angle)?,
                }),
            },
            spacing: spacing_of(*spacing),
        })
    };
    Ok(match layout {
        SketchPatternSpec::Linear { first, second } => PatternSpec::Linear {
            first: direction(first)?,
            second: second.as_ref().map(direction).transpose()?,
        },
        SketchPatternSpec::Circular { center, count, turn } => PatternSpec::Circular {
            axis: PatternAxis::Center(reference(center)?),
            count: *count,
            turn: turn.as_ref().map(angle).transpose()?,
        },
        SketchPatternSpec::CircularAboutLine { axis, count, turn } => PatternSpec::Circular {
            axis: PatternAxis::Line(reference(axis)?),
            count: *count,
            turn: turn.as_ref().map(angle).transpose()?,
        },
    })
}

/// The numbers of instances `layout` gets from the expressions of an operation, under `values`, and what they follow
/// afterwards: an expression that names a variable, none where it names none and only its value counts.
///
/// # Parameters
/// - `layout`: the layout of the operation; a number with an expression takes its value.
/// - `texts`: the expressions as typed.
///
/// # Errors
/// [`Refusal::BadRequest`] for an expression of a number the layout does not have; those of [`count_expression`].
///
/// # Cost
/// A parse and an evaluation per expression.
pub(crate) fn counts_of(
    layout: &mut PatternSpec<SketchRef, SketchRef>,
    texts: &SketchCountExpressions,
    values: &VariableValues,
) -> Result<CountExpressions, Refusal> {
    let (first, second) = match layout {
        PatternSpec::Linear { first, second } => (&mut first.count, second.as_mut().map(|d| &mut d.count)),
        PatternSpec::Circular { count, .. } => (count, None),
    };
    let follow = |count: &mut u32, text: &Option<String>| {
        let Some(text) = text else {
            return Ok::<_, Refusal>(None);
        };
        let (expression, value) = count_expression(text, values)?;
        *count = value;
        Ok(expression)
    };
    Ok(CountExpressions {
        first: follow(first, &texts.first)?,
        second: match second {
            Some(second) => follow(second, &texts.second)?,
            None if texts.second.is_some() => {
                return Err(Refusal::BadRequest(
                    "an expression for the number along a second direction the pattern does not have".to_string(),
                ));
            }
            None => None,
        },
    })
}

/// The indices of skipped instances as the kernel takes them.
///
/// # Errors
/// [`Refusal::BadRequest`] for an index of 0: instances are counted from 1.
pub(crate) fn skipped_of(skipped: &[InstanceIndex]) -> Result<Vec<(u32, u32)>, Refusal> {
    skipped
        .iter()
        .map(|&InstanceIndex { first, second }| {
            if first == 0 || second == 0 {
                return Err(Refusal::BadRequest(format!("an instance at ({first}, {second})")));
            }
            Ok((first, second))
        })
        .collect()
}

/// What a step spans, of the wire.
pub(crate) fn spacing_of(spacing: SketchSpacing) -> Spacing {
    match spacing {
        SketchSpacing::Step => Spacing::Step,
        SketchSpacing::Whole => Spacing::Whole,
    }
}

/// The wire form of what a step spans.
pub(crate) fn spacing_view(spacing: Spacing) -> SketchSpacing {
    match spacing {
        Spacing::Step => SketchSpacing::Step,
        Spacing::Whole => SketchSpacing::Whole,
    }
}

/// The wire form of an index.
fn index_view((first, second): (u32, u32)) -> InstanceIndex {
    InstanceIndex { first, second }
}

/// The wire form of what an object of an instance repeats; `name` gives the name of the original.
pub(crate) fn instance_view<'a, T>(
    sketch: &'a Sketch,
    instance: InstanceOf<T>,
    name: impl FnOnce(&'a Sketch, T) -> &'a pm_naming::Name,
    names: &mut NameTable,
) -> InstanceOfView {
    InstanceOfView {
        pattern: names.id(&sketch.pattern(instance.pattern).name),
        of: names.id(name(sketch, instance.of)),
        index: index_view(instance.steps.index()),
    }
}

/// The wire form of the patterns of a sketch.
///
/// # Cost
/// O(instances), and O(constraints) per step.
pub(crate) fn pattern_views(sketch: &Sketch, names: &mut NameTable) -> Vec<SketchPatternView> {
    let ids: Vec<PatternId> = sketch.patterns().map(|(id, _)| id).collect();
    ids.into_iter().map(|id| pattern_view(sketch, id, names)).collect()
}

/// The wire form of one pattern.
fn pattern_view(sketch: &Sketch, id: PatternId, names: &mut NameTable) -> SketchPatternView {
    let text_of = |expression: &Option<Expression>| expression.as_ref().map(|e| e.text().to_string());
    let pattern = sketch.pattern(id);
    let mut step = |entity: EntityId, spacing: Spacing| SketchStepView {
        entity: names.id(&sketch.entity(entity).name),
        dimension: sketch
            .step_dimension(entity)
            .map(|c| names.id(&sketch.constraint(c).name)),
        spacing: spacing_view(spacing),
    };
    let mut direction = |d: &LinearDirection<EntityId>| SketchDirectionView {
        step: step(d.step, d.spacing),
        count: d.count,
    };
    let layout = match &pattern.layout {
        PatternLayout::Linear { first, second } => SketchPatternLayoutView::Linear {
            first: direction(first),
            second: second.as_ref().map(direction),
        },
        &PatternLayout::Circular { axis, count, turn } => {
            let turn = turn.map(|t| step(t.step, t.spacing));
            match axis {
                PatternAxis::Center(center) => SketchPatternLayoutView::Circular {
                    center: names.id(&sketch.point(center).name),
                    count,
                    turn,
                },
                PatternAxis::Line(line) => SketchPatternLayoutView::CircularAboutLine {
                    axis: names.id(&sketch.entity(line).name),
                    count,
                    turn,
                },
            }
        }
    };
    SketchPatternView {
        name: names.id(&pattern.name),
        seeds: pattern
            .seeds
            .iter()
            .map(|&seed| names.id(&sketch.entity(seed).name))
            .collect(),
        layout,
        expressions: SketchCountExpressions {
            first: text_of(&pattern.expressions.first),
            second: text_of(&pattern.expressions.second),
        },
        skipped: pattern.skipped.iter().map(|steps| index_view(steps.index())).collect(),
        // The seed comes first and is none to pick.
        instances: sketch
            .pattern_places(id)
            .iter()
            .skip(1)
            .map(|place| InstanceMarkerView {
                index: index_view(place.index),
                position: place.position.into(),
            })
            .collect(),
    }
}
