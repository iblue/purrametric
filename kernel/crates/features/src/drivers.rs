//! The drivers of the numbers of a feature: the expressions of variables of the part whose values the numbers hold,
//! and how a feature takes the values of its drivers and of the expressions its sketch has for its dimensions and for
//! the numbers of instances of its patterns.
//!
//! Applying values sets numbers and nothing else: it computes no geometry, solves no sketch and reads no state, so it
//! does the same to every feature, computed or not, suppressed or behind the rollback marker.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_expression::{Expression, ExpressionError, Number, NumberKind, VariableError, VariableValues};
use pm_naming::Name;
use pm_numerics::compare_exact;
use pm_sketch::{PatternExpressions, PatternNumbers, Sketch, SketchError, SketchPattern, ValueRange};

use crate::feature::Feature;
use crate::parameter::FeatureParameter;

/// Why a feature cannot take the values of its drivers or of the expressions of its sketch under a table of variables:
/// the value is no value of its number.
#[derive(Clone, Debug, PartialEq)]
pub enum DriverRefusal {
    /// A driver names a number the feature does not have as it is.
    Missing {
        /// The number.
        number: FeatureParameter,
    },
    /// The expression of a driver has no value of its number: it names no variable of the table, its quantities do
    /// not combine or do not fit the number, an operation has no value, or a count is not whole.
    Number {
        /// The number.
        number: FeatureParameter,
        /// Why, with places in the text of the expression.
        error: ExpressionError,
    },
    /// The expression of a dimension of the sketch a feature edits ([`Feature::edited_sketch`]) has no value of the
    /// dimension.
    Dimension {
        /// The dimension.
        dimension: Name,
        /// Why, with places in the text of the expression.
        error: ExpressionError,
    },
    /// The value of the expression of a dimension, or of how far apart the instances of a pattern lie along a curve,
    /// lies outside its range.
    OutOfRange {
        /// The dimension or the pattern.
        object: Name,
        /// The range it leaves.
        range: ValueRange,
    },
    /// The expression of a number of a pattern of the sketch has no value of it, e.g. as a number of instances is not
    /// whole.
    Pattern {
        /// The pattern.
        pattern: Name,
        /// Why, with places in the text of the expression.
        error: ExpressionError,
    },
    /// The values of the expressions of the numbers of instances of a pattern of the sketch give none or too many
    /// instances.
    InstanceCount {
        /// The pattern.
        pattern: Name,
        /// How many instances they give in all.
        count: u64,
        /// The most a pattern has.
        limit: u32,
    },
}

/// Why the variables of a part cannot be changed as asked. The part is left as it was.
#[derive(Clone, Debug, PartialEq)]
pub enum VariableRefusal {
    /// The table has errors, every one, sorted by row ([`pm_expression::VariableTable::evaluate`]).
    Table(Vec<VariableError>),
    /// A variable missing from the new table is named by drivers or dimensions.
    InUse {
        /// Its row in the table before.
        row: usize,
        /// The features whose drivers or dimensions name it, in their order.
        users: Vec<Name>,
    },
    /// A feature cannot take the new values of its drivers or dimensions.
    Feature {
        /// The feature.
        feature: Name,
        /// Why.
        refusal: DriverRefusal,
    },
}

impl Feature {
    /// The drivers of the numbers of the feature: per number the expression whose value it holds, sorted by the number.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Expression, Number, Variable, VariableTable};
    /// use pm_features::{EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureParameter, ProfileResult,
    ///     ToolOperation};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// # let region = Reference::restore(EntityKind::Region, Name::numbered(None, Token::Region, 1));
    /// # let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    /// # let result = ProfileResult::Solid(ToolOperation::NewBody);
    /// # let name = Name::numbered(None, Token::Extrude, 1);
    /// let mut extrusion = Feature::Extrude(ExtrudeFeature::new(name, vec![region], blind, false, result));
    /// let depth = Expression::parse("=h + 1").expect("an expression");
    /// extrusion.set_drivers(vec![(FeatureParameter::Extent, depth.clone())]);
    /// assert_eq!(extrusion.drivers(), [(FeatureParameter::Extent, depth)]);
    /// ```
    pub fn drivers(&self) -> &[(FeatureParameter, Expression)] {
        self.header().drivers()
    }

    /// Sets the drivers of the numbers of the feature; their values are set by [`Feature::driven`].
    ///
    /// # Parameters
    /// - `drivers`: per number the expression it follows, at most one per number; any order.
    ///
    /// # Preconditions
    /// Every number at most once.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Expression, Number, Variable, VariableTable};
    /// use pm_features::{EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureParameter, ProfileResult,
    ///     ToolOperation};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// # let region = Reference::restore(EntityKind::Region, Name::numbered(None, Token::Region, 1));
    /// # let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    /// # let result = ProfileResult::Solid(ToolOperation::NewBody);
    /// # let name = Name::numbered(None, Token::Extrude, 1);
    /// let mut extrusion = Feature::Extrude(ExtrudeFeature::new(name, vec![region], blind, false, result));
    /// let depth = Expression::parse("=h + 1").expect("an expression");
    /// extrusion.set_drivers(vec![(FeatureParameter::Extent, depth.clone())]);
    /// // The value is set by the values of the variables, not by the driver alone.
    /// assert_eq!(extrusion.number(FeatureParameter::Extent), Some(Number::Real(5.0)));
    /// ```
    pub fn set_drivers(&mut self, mut drivers: Vec<(FeatureParameter, Expression)>) {
        drivers.sort_by_key(|(number, _)| *number);
        assert!(
            drivers.windows(2).all(|pair| pair[0].0 != pair[1].0),
            "a number of {} follows one expression",
            self.name().to_text()
        );
        self.header_mut().set_drivers(drivers);
    }

    /// The names of the variables the drivers of the feature and the expressions of its sketch name, those of its
    /// dimensions and of the numbers of its patterns, sorted and unique.
    ///
    /// # Cost
    /// O(drivers + constraints and patterns of its sketch), one allocation per name.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Expression, Number, Variable, VariableTable};
    /// use pm_features::{EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureParameter, ProfileResult,
    ///     ToolOperation};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// # let region = Reference::restore(EntityKind::Region, Name::numbered(None, Token::Region, 1));
    /// # let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    /// # let result = ProfileResult::Solid(ToolOperation::NewBody);
    /// # let name = Name::numbered(None, Token::Extrude, 1);
    /// let mut extrusion = Feature::Extrude(ExtrudeFeature::new(name, vec![region], blind, false, result));
    /// let depth = Expression::parse("=h + 1").expect("an expression");
    /// extrusion.set_drivers(vec![(FeatureParameter::Extent, depth.clone())]);
    /// assert_eq!(extrusion.variables_named(), ["h"]);
    /// ```
    pub fn variables_named(&self) -> Vec<&str> {
        let mut names: Vec<&str> = self
            .drivers()
            .iter()
            .flat_map(|(_, e)| e.names())
            .map(String::as_str)
            .collect();
        if let Some(sketch) = self.edited_sketch() {
            let of_dimensions = sketch.constraints().filter_map(|(_, c)| c.expression.as_ref());
            let of_counts = sketch.patterns().flat_map(|(_, p)| p.expressions.iter());
            names.extend(
                of_dimensions
                    .chain(of_counts)
                    .flat_map(|e| e.names())
                    .map(String::as_str),
            );
        }
        names.sort_unstable();
        names.dedup();
        names
    }

    /// The feature with the values of its drivers and of the expressions of its sketch under `values`, where any
    /// differs from the number it drives: each driven number is set to the value of its expression as its kind accepts
    /// it ([`NumberKind::accept`]), each driven dimension of the sketch it edits to the value of its expression
    /// ([`Sketch::with_values`], which solves nothing), and each driven number of a pattern of it
    /// ([`Sketch::with_pattern_numbers`], which makes no instance). Nothing else changes, and nothing is computed. A
    /// number differs if it is not the same number exactly, since the stored one came from the same deterministic
    /// evaluation of the same expression under the table it was set with.
    ///
    /// # Parameters
    /// - `values`: the values of the variables of the part.
    ///
    /// # Returns
    /// The feature with the new values; none if every driven number holds the value of its expression already.
    ///
    /// # Errors
    /// [`DriverRefusal::Missing`] for a driver of a number the feature does not have; [`DriverRefusal::Number`],
    /// [`DriverRefusal::Dimension`] and [`DriverRefusal::Pattern`] for an expression without a value of its number
    /// ([`pm_expression::Expression::evaluate`], [`NumberKind::accept`]); [`DriverRefusal::OutOfRange`] for a value
    /// outside the range of its dimension or of a distance; [`DriverRefusal::InstanceCount`] for a pattern with no or
    /// too many instances.
    ///
    /// # Cost
    /// One evaluation per driver, per driven dimension and per driven number of a pattern, a clone of the feature where
    /// a number changes and of the sketch per changed dimension and pattern (O(1) each).
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Expression, Number, Variable, VariableTable};
    /// use pm_features::{EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureParameter, ProfileResult,
    ///     ToolOperation};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// # let region = Reference::restore(EntityKind::Region, Name::numbered(None, Token::Region, 1));
    /// # let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    /// # let result = ProfileResult::Solid(ToolOperation::NewBody);
    /// # let name = Name::numbered(None, Token::Extrude, 1);
    /// let mut extrusion = Feature::Extrude(ExtrudeFeature::new(name, vec![region], blind, false, result));
    /// let depth = Expression::parse("=h + 1").expect("an expression");
    /// extrusion.set_drivers(vec![(FeatureParameter::Extent, depth.clone())]);
    /// let table = VariableTable::new(vec![Variable { name: "h".into(), expression: "7".into() }]);
    /// let values = table.evaluate().expect("a valid table");
    /// // h + 1 = 8 differs from the 5 the extrusion holds.
    /// let driven = extrusion.driven(&values)?.expect("a new value");
    /// assert_eq!(driven.number(FeatureParameter::Extent), Some(Number::Real(8.0)));
    /// // The driven feature holds its value already.
    /// assert!(driven.driven(&values)?.is_none());
    /// # Ok::<(), pm_features::DriverRefusal>(())
    /// ```
    pub fn driven(&self, values: &VariableValues) -> Result<Option<Feature>, DriverRefusal> {
        let mut changed: Vec<(FeatureParameter, Number)> = Vec::new();
        if !self.drivers().is_empty() {
            let parameters = self.parameters();
            for (number, expression) in self.drivers() {
                let (_, kind, current) = parameters
                    .iter()
                    .find(|(p, _, _)| p == number)
                    .ok_or(DriverRefusal::Missing { number: *number })?;
                let new = accepted(expression, *kind, values)
                    .map_err(|error| DriverRefusal::Number { number: *number, error })?;
                if differs(new, *current) {
                    changed.push((*number, new));
                }
            }
        }
        let mut feature = (!changed.is_empty()).then(|| {
            changed.iter().fold(self.clone(), |feature, (number, new)| {
                feature.with_number(*number, *new)
            })
        });
        if let Some(stored) = self.edited_sketch() {
            let mut sketch = stored.clone();
            let mut is_new = false;
            for (_, constraint) in stored.constraints() {
                let (Some(expression), Some(kind), Some(current)) = (
                    &constraint.expression,
                    constraint.constraint.number_kind(),
                    constraint.constraint.value(),
                ) else {
                    continue;
                };
                let dimension = || constraint.name.clone();
                let new = match accepted(expression, kind, values) {
                    Ok(Number::Real(value)) => value,
                    Ok(Number::Count(_)) => unreachable!("a dimension is no count"),
                    Err(error) => {
                        return Err(DriverRefusal::Dimension {
                            dimension: dimension(),
                            error,
                        });
                    }
                };
                if differs(Number::Real(new), Number::Real(current)) {
                    sketch = sketch.with_values(&[(dimension(), new)]).map_err(|e| match e {
                        SketchError::OutOfRange(range) => DriverRefusal::OutOfRange {
                            object: dimension(),
                            range,
                        },
                        other => unreachable!("the name of a dimension of the sketch: {other:?}"),
                    })?;
                    is_new = true;
                }
            }
            for (_, pattern) in stored.patterns() {
                let numbers = numbers_under(pattern, values)?;
                if has_other_numbers(numbers, pattern.layout.numbers()) {
                    sketch = with_numbers(&sketch, &pattern.name, numbers)?;
                    is_new = true;
                }
            }
            if is_new {
                let mut with = feature.unwrap_or_else(|| self.clone());
                with.set_edited_sketch(Arc::new(sketch));
                feature = Some(with);
            }
        }
        Ok(feature)
    }
}

impl Feature {
    /// The feature with the variables renamed at once in its drivers and in the expressions of its sketch
    /// ([`Expression::renamed`]); none if it names none of them. No value changes.
    ///
    /// # Preconditions
    /// Every new name is a variable name and not reserved.
    ///
    /// # Cost
    /// A clone of the feature and a parse per renamed expression, where one changes.
    pub(crate) fn renamed(&self, renames: &[(&str, &str)]) -> Option<Feature> {
        let names = self.variables_named();
        if !names.iter().any(|n| renames.iter().any(|(old, _)| old == n)) {
            return None;
        }
        let mut feature = self.clone();
        let drivers = self
            .drivers()
            .iter()
            .map(|(number, e)| (*number, e.renamed(renames)))
            .collect();
        feature.header_mut().set_drivers(drivers);
        if let Some(sketch) = feature.edited_sketch().and_then(|stored| renamed_in(stored, renames)) {
            feature.set_edited_sketch(Arc::new(sketch));
        }
        Some(feature)
    }
}

/// `sketch` with the variables renamed at once in the expressions of its dimensions and of the numbers of its patterns;
/// none if they name none of them. No value changes.
///
/// # Cost
/// O(constraints + patterns); a parse per expression, where one changes.
pub(crate) fn renamed_in(sketch: &Sketch, renames: &[(&str, &str)]) -> Option<Sketch> {
    let is_renamed = |e: &Expression| e.names().iter().any(|n| renames.iter().any(|(old, _)| old == n));
    let of_dimensions: Vec<(Name, Option<Expression>)> = sketch
        .constraints()
        .filter_map(|(_, c)| {
            let expression = c.expression.as_ref().filter(|e| is_renamed(e))?;
            Some((c.name.clone(), Some(expression.renamed(renames))))
        })
        .collect();
    let of_patterns: Vec<(Name, PatternExpressions)> = sketch
        .patterns()
        .filter(|(_, p)| p.expressions.iter().any(is_renamed))
        .map(|(_, p)| (p.name.clone(), p.expressions.map(|e| e.renamed(renames))))
        .collect();
    (!of_dimensions.is_empty() || !of_patterns.is_empty()).then(|| {
        sketch
            .with_expressions(&of_dimensions)
            .and_then(|sketch| sketch.with_pattern_expressions(&of_patterns))
            .expect("the driven dimensions and patterns of a sketch take expressions")
    })
}

/// The numbers of `pattern` under `values`: those of its expressions, and as they are where they follow none.
///
/// # Errors
/// [`DriverRefusal::Pattern`] for an expression without a value of its number, e.g. for instances that are no count.
fn numbers_under(pattern: &SketchPattern, values: &VariableValues) -> Result<PatternNumbers, DriverRefusal> {
    let refused = |error| DriverRefusal::Pattern {
        pattern: pattern.name.clone(),
        error,
    };
    let count = |expression: &Option<Expression>, current: u32| {
        let Some(expression) = expression else {
            return Ok(current);
        };
        match accepted(expression, NumberKind::Count, values).map_err(refused)? {
            Number::Count(count) => Ok(count),
            Number::Real(_) => unreachable!("a count is accepted as a count"),
        }
    };
    let length = |expression: &Option<Expression>, current: f64| {
        let Some(expression) = expression else {
            return Ok(current);
        };
        match accepted(expression, NumberKind::Length, values).map_err(refused)? {
            Number::Real(length) => Ok(length),
            Number::Count(_) => unreachable!("a length is no count"),
        }
    };
    let PatternExpressions {
        first,
        second,
        distance,
    } = &pattern.expressions;
    let now = pattern.layout.numbers();
    Ok(PatternNumbers {
        counts: (count(first, now.counts.0)?, count(second, now.counts.1)?),
        distance: now.distance.map(|current| length(distance, current)).transpose()?,
    })
}

/// Whether one of the numbers is another one, exactly, as for the numbers of a feature.
fn has_other_numbers(new: PatternNumbers, current: PatternNumbers) -> bool {
    let is_other_distance = match (new.distance, current.distance) {
        (Some(new), Some(current)) => differs(Number::Real(new), Number::Real(current)),
        (None, None) => false,
        (Some(_), None) | (None, Some(_)) => unreachable!("other values give no pattern a distance or take it"),
    };
    new.counts != current.counts || is_other_distance
}

/// `sketch` with these numbers of its pattern named `pattern`.
///
/// # Errors
/// [`DriverRefusal::InstanceCount`] for no or too many instances; [`DriverRefusal::OutOfRange`] for a distance that is
/// not above 0.
fn with_numbers(sketch: &Sketch, pattern: &Name, numbers: PatternNumbers) -> Result<Sketch, DriverRefusal> {
    sketch
        .with_pattern_numbers(&[(pattern.clone(), numbers)])
        .map_err(|e| match e {
            SketchError::InstanceCount { count, limit } => DriverRefusal::InstanceCount {
                pattern: pattern.clone(),
                count,
                limit,
            },
            SketchError::OutOfRange(range) => DriverRefusal::OutOfRange {
                object: pattern.clone(),
                range,
            },
            other => unreachable!("the name of a pattern of the sketch: {other:?}"),
        })
}

/// The value of `expression` under `values` as a number of `kind`.
fn accepted(expression: &Expression, kind: NumberKind, values: &VariableValues) -> Result<Number, ExpressionError> {
    kind.accept(expression.evaluate(values)?)
}

/// True if `new` is not exactly `current`.
fn differs(new: Number, current: Number) -> bool {
    match (new, current) {
        (Number::Real(a), Number::Real(b)) => {
            compare_exact(
                a,
                b,
                "a number and the value of its expression, both from the same deterministic evaluation",
            ) != Ordering::Equal
        }
        (Number::Count(a), Number::Count(b)) => a != b,
        (Number::Real(_), Number::Count(_)) | (Number::Count(_), Number::Real(_)) => {
            unreachable!("a number keeps its kind")
        }
    }
}
