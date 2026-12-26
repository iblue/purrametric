//! The variables of a part and the expressions of its numbers between the protocol and the kernel: the table and its
//! values, the drivers of a feature, the expressions typed into an edit, and the evaluations the UI asks for while the
//! user types. The one place where a text of the wire becomes an [`Expression`] and a value of the kernel a value of
//! the wire.

use pm_expression::{Expression, Number, NumberKind, Quantity, Value, Variable, VariableTable, VariableValues};
use pm_features::{Feature, Part};
use pm_protocol::ReplyBody;
use pm_protocol::variables::{
    DriverView, EvaluationView, NumberKindView, QuantityView, VariableValueView, VariableView,
};

use crate::errors::{Refusal, error_view};
use crate::form::{kernel_parameter, wire_parameter};
use crate::names::NameTable;

/// The kernel's kind of a number from the wire.
pub fn number_kind(kind: NumberKindView) -> NumberKind {
    match kind {
        NumberKindView::Length => NumberKind::Length,
        NumberKindView::Angle => NumberKind::Angle,
        NumberKindView::Percent => NumberKind::Percent,
        NumberKindView::Plain => NumberKind::Plain,
        NumberKindView::Count => NumberKind::Count,
    }
}

/// The wire form of a kind of a number.
pub fn number_kind_view(kind: NumberKind) -> NumberKindView {
    match kind {
        NumberKind::Length => NumberKindView::Length,
        NumberKind::Angle => NumberKindView::Angle,
        NumberKind::Percent => NumberKindView::Percent,
        NumberKind::Plain => NumberKindView::Plain,
        NumberKind::Count => NumberKindView::Count,
    }
}

/// The wire form of a quantity.
fn quantity_view(quantity: Quantity) -> QuantityView {
    match quantity {
        Quantity::Plain => QuantityView::Plain,
        Quantity::Length => QuantityView::Length,
        Quantity::Angle => QuantityView::Angle,
    }
}

/// The table of the rows of the wire, in their order.
pub fn variable_table(variables: &[VariableView]) -> VariableTable {
    VariableTable::new(
        variables
            .iter()
            .map(|v| Variable {
                name: v.name.clone(),
                expression: v.expression.clone(),
            })
            .collect(),
    )
}

/// The rows of the table of the wire.
pub fn variable_views(table: &VariableTable) -> Vec<VariableView> {
    table
        .rows()
        .iter()
        .map(|v| VariableView {
            name: v.name.clone(),
            expression: v.expression.clone(),
        })
        .collect()
}

/// The variables of `part` with their values, in the order of its table, as the equations dialog shows them.
///
/// # Cost
/// O(variables · log variables) for the lookups of their values.
pub fn variable_value_views(part: &Part) -> Vec<VariableValueView> {
    part.variables()
        .rows()
        .iter()
        .map(|v| {
            let value = part
                .variable_values()
                .get(&v.name)
                .expect("a part holds a valid table, whose every row has its value");
            VariableValueView {
                name: v.name.clone(),
                expression: v.expression.clone(),
                value: value.value,
                quantity: quantity_view(value.quantity),
            }
        })
        .collect()
}

/// The drivers of `feature` on the wire, sorted by the number.
pub fn driver_views(feature: &Feature) -> Vec<DriverView> {
    feature
        .drivers()
        .iter()
        .map(|(number, expression)| DriverView {
            number: wire_parameter(*number),
            expression: expression.text().to_string(),
        })
        .collect()
}

/// `feature` with the expressions typed for its numbers: each sets its number to its value under `values` as the kind
/// of the number takes it; one that names a variable is kept as the driver of the number, one that names none leaves
/// no driver. The drivers are those of `expressions` alone: a number typed as a plain value follows nothing.
///
/// # Parameters
/// - `feature`: the feature built from the spec of an edit, without drivers.
/// - `expressions`: the expressions typed for its numbers.
/// - `values`: the values of the variables of the part.
///
/// # Returns
/// The feature with the values and drivers of the expressions.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the feature does not have or one given twice; [`Refusal::Expression`] for an
/// expression without a value of its number.
///
/// # Cost
/// A parse and an evaluation per expression; a clone of the feature per expression.
pub fn with_expressions(
    feature: Feature,
    expressions: &[DriverView],
    values: &VariableValues,
) -> Result<Feature, Refusal> {
    let parameters = feature.parameters();
    let mut feature = feature;
    let mut drivers = Vec::new();
    for (i, typed) in expressions.iter().enumerate() {
        let number = kernel_parameter(typed.number);
        if expressions[..i].iter().any(|e| e.number == typed.number) {
            return Err(Refusal::BadRequest(format!(
                "an expression for {number:?} is given twice"
            )));
        }
        let (_, kind, _) = parameters.iter().find(|(p, _, _)| *p == number).ok_or_else(|| {
            Refusal::BadRequest(format!(
                "{} has no number {number:?} for an expression",
                feature.name().to_text()
            ))
        })?;
        let refused = |error| Refusal::Expression {
            number: Some(number),
            error,
        };
        let expression = Expression::parse(&typed.expression).map_err(refused)?;
        let value = expression
            .evaluate(values)
            .and_then(|value| kind.accept(value))
            .map_err(refused)?;
        feature = feature.with_number(number, value);
        if !expression.is_constant() {
            drivers.push((number, expression));
        }
    }
    feature.set_drivers(drivers);
    Ok(feature)
}

/// The expression typed for a dimension of the open sketch and its value under `values`: the expression where it
/// names a variable, none where it names none, for [`pm_sketch::SketchEdit::SetExpression`].
///
/// # Errors
/// [`Refusal::Expression`] for a text that does not parse or an expression without a value.
///
/// # Cost
/// A parse and an evaluation.
pub fn dimension_expression(text: &str, values: &VariableValues) -> Result<(Option<Expression>, Value), Refusal> {
    let refused = |error| Refusal::Expression { number: None, error };
    let expression = Expression::parse(text).map_err(refused)?;
    let value = expression.evaluate(values).map_err(refused)?;
    Ok(((!expression.is_constant()).then_some(expression), value))
}

/// The expression typed for a number of instances of the open sketch and its value under `values`: the expression where
/// it names a variable, none where it names none, for [`pm_sketch::PatternExpressions`].
///
/// # Errors
/// [`Refusal::Expression`] for a text that does not parse, an expression without a value, and one whose value is no
/// count, e.g. not whole.
///
/// # Cost
/// A parse and an evaluation.
pub fn count_expression(text: &str, values: &VariableValues) -> Result<(Option<Expression>, u32), Refusal> {
    let (expression, value) = dimension_expression(text, values)?;
    match NumberKind::Count.accept(value) {
        Ok(Number::Count(count)) => Ok((expression, count)),
        Ok(Number::Real(_)) => unreachable!("a count is accepted as a count"),
        Err(error) => Err(Refusal::Expression { number: None, error }),
    }
}

/// The expression typed for a length of a pattern of the open sketch and its value under `values`, in mm, as
/// [`count_expression`] gives them for a number of instances.
///
/// # Errors
/// [`Refusal::Expression`] for a text that does not parse, an expression without a value, and one whose value is no
/// length.
///
/// # Cost
/// A parse and an evaluation.
pub fn length_expression(text: &str, values: &VariableValues) -> Result<(Option<Expression>, f64), Refusal> {
    let (expression, value) = dimension_expression(text, values)?;
    match NumberKind::Length.accept(value) {
        Ok(Number::Real(length)) => Ok((expression, length)),
        Ok(Number::Count(_)) => unreachable!("a length is no count"),
        Err(error) => Err(Refusal::Expression { number: None, error }),
    }
}

/// The answer to an evaluation of `text` as a number of `kind` under `values`: the value as the number stores it, or
/// the error; and whether the text names a variable.
///
/// # Cost
/// A parse and an evaluation.
pub fn evaluated(text: &str, kind: NumberKindView, values: &VariableValues, names: &mut NameTable) -> ReplyBody {
    let expression = Expression::parse(text);
    let names_variable = expression.as_ref().is_ok_and(|e| !e.is_constant());
    let result = expression.and_then(|e| {
        let value = e.evaluate(values)?;
        Ok((number_kind(kind).accept(value)?, value.quantity))
    });
    ReplyBody::Evaluated {
        result: match result {
            Ok((number, quantity)) => EvaluationView::Value {
                value: match number {
                    Number::Real(value) => value,
                    Number::Count(count) => f64::from(count),
                },
                quantity: quantity_view(quantity),
            },
            Err(error) => EvaluationView::Error {
                error: error_view(&error, names),
            },
        },
        names_variable,
    }
}

/// The answer to an evaluation of a table of the equations dialog: the table with its expressions rewritten for the
/// renames ([`VariableTable::renamed`]), then per row its value or its error ([`VariableTable::evaluate_rows`]).
///
/// # Cost
/// That of the rename and of the evaluation of the table.
pub fn variables_evaluated(variables: &[VariableView], renames: &[[String; 2]], names: &mut NameTable) -> ReplyBody {
    let pairs: Vec<(&str, &str)> = renames.iter().map(|[old, new]| (old.as_str(), new.as_str())).collect();
    let table = variable_table(variables).renamed(&pairs);
    let rows = table
        .evaluate_rows()
        .into_iter()
        .map(|row| match row {
            Ok(value) => EvaluationView::Value {
                value: value.value,
                quantity: quantity_view(value.quantity),
            },
            Err(error) => EvaluationView::Error {
                error: error_view(&error, names),
            },
        })
        .collect();
    ReplyBody::VariablesEvaluated {
        rows,
        expressions: table.rows().iter().map(|v| v.expression.clone()).collect(),
    }
}

/// Replaces the table of variables of `part` by `variables` with the renames from its table
/// ([`Part::set_variables`]).
///
/// # Errors
/// [`Refusal::BadRequest`] for a rename whose old name is no variable of the table of the part or whose new name is no
/// row of `variables`, and for a name renamed twice or two names renamed to one; [`Refusal::Variables`] for the
/// refusals of [`Part::set_variables`]. The part is left as it was.
///
/// # Cost
/// That of [`Part::set_variables`].
pub fn set_variables(part: &mut Part, variables: &[VariableView], renames: &[[String; 2]]) -> Result<(), Refusal> {
    for (i, [old, new]) in renames.iter().enumerate() {
        if !part.variables().rows().iter().any(|v| v.name == *old) || !variables.iter().any(|v| v.name == *new) {
            return Err(Refusal::BadRequest(format!(
                "the rename of {old} to {new} names no variable of the part or of the new table"
            )));
        }
        if renames[..i].iter().any(|[o, n]| o == old || n == new) {
            return Err(Refusal::BadRequest(format!("{old} or {new} is renamed twice")));
        }
    }
    let renames: Vec<(String, String)> = renames.iter().map(|[old, new]| (old.clone(), new.clone())).collect();
    part.set_variables(variable_table(variables), &renames)
        .map_err(Refusal::Variables)
}
