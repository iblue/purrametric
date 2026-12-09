//! Tests of the mapping of variables and expressions between the protocol and the kernel, function by function: the
//! kinds and the rows on the wire, the drivers of a feature, the expressions typed for the numbers of a feature and
//! for a dimension, the evaluations the UI asks for, and the table of a part with its values and renames.

use pm_expression::{Expression, ExpressionError, Number, NumberKind, Quantity, VariableTable};
use pm_features::{
    EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureParameter as KernelParameter, Part, ProfileResult,
    ToolOperation,
};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::ANGULAR_RESOLUTION;
use pm_protocol::feature::FeatureParameter;
use pm_protocol::variables::{DriverView, EvaluationView, NumberKindView, QuantityView, VariableView};

use super::*;
use crate::errors::Refusal;
use crate::names::NameTable;
use crate::variables::{
    dimension_expression, driver_views, evaluated, number_kind, number_kind_view, set_variables, variable_table,
    variable_value_views, variable_views, variables_evaluated, with_expressions,
};

/// The row `name = expression` of a table on the wire.
fn row(name: &str, expression: &str) -> VariableView {
    VariableView {
        name: name.to_string(),
        expression: expression.to_string(),
    }
}

/// The expression `text` typed for the number `number`.
fn typed(number: FeatureParameter, text: &str) -> DriverView {
    DriverView {
        number,
        expression: text.to_string(),
    }
}

/// A one-sided blind extrusion of a region by 5 mm, without drivers.
fn extrusion() -> Feature {
    let region = Reference::restore(EntityKind::Region, Name::numbered(None, Token::Region, 1));
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    let result = ProfileResult::Solid(ToolOperation::NewBody);
    let name = Name::numbered(None, Token::Extrude, 1);
    Feature::Extrude(ExtrudeFeature::new(name, vec![region], blind, false, result))
}

/// The values of the table `w = 40`, `a = 30 deg`.
fn values() -> pm_expression::VariableValues {
    variable_table(&[row("w", "40"), row("a", "30 deg")])
        .evaluate()
        .expect("a valid table")
}

#[test]
fn the_kinds_of_numbers_go_to_the_wire_and_back() {
    for kind in [
        NumberKind::Length,
        NumberKind::Angle,
        NumberKind::Percent,
        NumberKind::Plain,
        NumberKind::Count,
    ] {
        assert_eq!(number_kind(number_kind_view(kind)), kind);
    }
    assert_eq!(number_kind(NumberKindView::Angle), NumberKind::Angle);
}

#[test]
fn the_rows_of_a_table_go_to_the_wire_and_back_in_their_order() {
    let rows = vec![row("h", "w/2"), row("w", "40")];
    let table = variable_table(&rows);
    assert_eq!(table.rows().len(), 2);
    assert_eq!(variable_views(&table), rows);
    assert_eq!(variable_views(&VariableTable::default()), Vec::<VariableView>::new());
}

#[test]
fn an_expression_that_names_a_variable_drives_its_number_and_one_that_names_none_leaves_its_value() {
    let driven = with_expressions(extrusion(), &[typed(FeatureParameter::Extent, "=w/2")], &values())
        .expect("a length of the extrusion");
    assert_eq!(driven.number(KernelParameter::Extent), Some(Number::Real(20.0)));
    assert_eq!(driver_views(&driven), [typed(FeatureParameter::Extent, "w/2")]);
    let constant = with_expressions(extrusion(), &[typed(FeatureParameter::Extent, "1 in + 2")], &values())
        .expect("a length of the extrusion");
    assert_eq!(constant.number(KernelParameter::Extent), Some(Number::Real(27.4)));
    assert!(constant.drivers().is_empty());
    assert!(driver_views(&extrusion()).is_empty());
}

#[test]
fn an_expression_of_a_number_the_feature_lacks_or_given_twice_is_a_bad_request() {
    let lacking = with_expressions(extrusion(), &[typed(FeatureParameter::Second, "w")], &values());
    assert!(matches!(lacking, Err(Refusal::BadRequest(_))), "{lacking:?}");
    let twice = [
        typed(FeatureParameter::Extent, "w"),
        typed(FeatureParameter::Extent, "2"),
    ];
    let twice = with_expressions(extrusion(), &twice, &values());
    assert!(matches!(twice, Err(Refusal::BadRequest(_))), "{twice:?}");
}

#[test]
fn an_expression_without_a_value_of_its_number_refuses_the_edit_at_that_number() {
    // An angle is no length.
    let refused = with_expressions(extrusion(), &[typed(FeatureParameter::Extent, "a")], &values());
    assert!(
        matches!(
            refused,
            Err(Refusal::Expression {
                number: Some(KernelParameter::Extent),
                error: ExpressionError::WrongQuantity { found: Quantity::Angle }
            })
        ),
        "{refused:?}"
    );
    let unknown = with_expressions(extrusion(), &[typed(FeatureParameter::Extent, "=x+1")], &values());
    assert!(
        matches!(
            unknown,
            Err(Refusal::Expression {
                error: ExpressionError::UnknownName { at: 1, len: 1 },
                ..
            })
        ),
        "{unknown:?}"
    );
}

#[test]
fn a_dimension_keeps_an_expression_that_names_a_variable_and_takes_the_value_of_one_that_names_none() {
    let (kept, value) = dimension_expression("=w/4", &values()).expect("a value");
    assert_eq!(kept.as_ref().map(Expression::text), Some("w/4"));
    assert_eq!((value.value, value.quantity), (10.0, Quantity::Plain));
    let (none, angle) = dimension_expression("45 deg", &values()).expect("a value");
    assert!(none.is_none());
    assert_eq!((angle.value, angle.quantity), (45.0, Quantity::Angle));
    let refused = dimension_expression("1/0", &values());
    assert!(
        matches!(refused, Err(Refusal::Expression { number: None, .. })),
        "{refused:?}"
    );
}

#[test]
fn an_evaluation_answers_the_stored_number_or_the_error_and_whether_a_variable_is_named() {
    let mut names = NameTable::new();
    let ReplyBody::Evaluated { result, names_variable } =
        evaluated("=a*2", NumberKindView::Angle, &values(), &mut names)
    else {
        panic!("an evaluation is answered by its value");
    };
    assert!(names_variable);
    let EvaluationView::Value { value, quantity } = result else {
        panic!("a value of an angle");
    };
    // An angle is stored in radians.
    assert!(
        (value - std::f64::consts::FRAC_PI_3).abs() < ANGULAR_RESOLUTION,
        "{value}"
    );
    assert_eq!(quantity, QuantityView::Angle);
    let ReplyBody::Evaluated { result, names_variable } = evaluated("3", NumberKindView::Count, &values(), &mut names)
    else {
        panic!("an evaluation is answered by its value");
    };
    assert!(!names_variable);
    assert!(matches!(result, EvaluationView::Value { value, .. } if value == 3.0));
    let ReplyBody::Evaluated { result, .. } = evaluated("2.5", NumberKindView::Count, &values(), &mut names) else {
        panic!("an evaluation is answered by its error");
    };
    assert!(
        matches!(&result, EvaluationView::Error { error } if error.code == "Expression.NotACount"),
        "{result:?}"
    );
}

#[test]
fn an_evaluation_of_a_table_answers_per_row_and_with_the_renames_applied() {
    let mut names = NameTable::new();
    let rows = [row("width", "40"), row("h", "w/2"), row("bad", "h*")];
    let renames = [["w".to_string(), "width".to_string()]];
    let ReplyBody::VariablesEvaluated { rows, expressions } = variables_evaluated(&rows, &renames, &mut names) else {
        panic!("an evaluation of a table is answered per row");
    };
    assert_eq!(expressions, ["40", "width/2", "h*"]);
    assert!(
        matches!(rows[1], EvaluationView::Value { value, .. } if value == 20.0),
        "{rows:?}"
    );
    assert!(
        matches!(&rows[2], EvaluationView::Error { error } if error.code == "Variable.Expression.Syntax"),
        "{rows:?}"
    );
}

#[test]
fn the_table_of_a_part_is_set_with_its_renames_and_shown_with_its_values() {
    let mut part = Part::new(Arc::new(Count::default()));
    set_variables(&mut part, &[row("w", "40 mm"), row("a", "w/(4 mm) * 1 deg")], &[]).expect("a valid table");
    let shown = variable_value_views(&part);
    assert_eq!(shown.iter().map(|v| v.name.as_str()).collect::<Vec<_>>(), ["w", "a"]);
    assert_eq!((shown[0].value, shown[0].quantity), (40.0, QuantityView::Length));
    // An angle is shown in degrees, as the dialog shows it.
    assert_eq!((shown[1].value, shown[1].quantity), (10.0, QuantityView::Angle));
    let renamed = [["w".to_string(), "width".to_string()]];
    let table = [row("width", "40 mm"), row("a", "width/(4 mm) * 1 deg")];
    set_variables(&mut part, &table, &renamed).expect("a rename");
    assert_eq!(variable_value_views(&part)[0].name, "width");
}

#[test]
fn a_rename_of_no_variable_or_of_one_twice_is_a_bad_request() {
    let mut part = Part::new(Arc::new(Count::default()));
    set_variables(&mut part, &[row("w", "40"), row("h", "2")], &[]).expect("a valid table");
    let unknown = [["x".to_string(), "y".to_string()]];
    let refused = set_variables(&mut part, &[row("y", "40"), row("h", "2")], &unknown);
    assert!(matches!(refused, Err(Refusal::BadRequest(_))), "{refused:?}");
    let twice = [["w".to_string(), "a".to_string()], ["w".to_string(), "b".to_string()]];
    let refused = set_variables(&mut part, &[row("a", "40"), row("b", "2")], &twice);
    assert!(matches!(refused, Err(Refusal::BadRequest(_))), "{refused:?}");
    assert_eq!(variable_views(part.variables()), [row("w", "40"), row("h", "2")]);
}
