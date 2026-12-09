//! The language case by case, the rules of the quantities, the operations without a value, and the variable table.

use crate::{
    Expression, ExpressionError, MAX_NESTING, Operation, Quantity, Value, Variable, VariableError, VariableTable,
    VariableValues,
};

/// The value of `text` without variables.
fn value(text: &str) -> Result<Value, ExpressionError> {
    Expression::parse(text)?.evaluate(&VariableValues::default())
}

fn plain(text: &str) -> f64 {
    let v = value(text).unwrap_or_else(|e| panic!("{text}: {e:?}"));
    assert_eq!(v.quantity, Quantity::Plain, "{text}");
    v.value
}

fn of(text: &str, quantity: Quantity) -> f64 {
    let v = value(text).unwrap_or_else(|e| panic!("{text}: {e:?}"));
    assert_eq!(v.quantity, quantity, "{text}");
    v.value
}

fn syntax(text: &str) -> usize {
    match Expression::parse(text) {
        Err(ExpressionError::Syntax { at }) => at,
        other => panic!("{text}: a syntax error, got {other:?}"),
    }
}

fn quantities(text: &str) -> usize {
    match value(text) {
        Err(ExpressionError::Quantities { at }) => at,
        other => panic!("{text}: quantities that do not combine, got {other:?}"),
    }
}

fn no_value(text: &str) -> (Operation, usize) {
    match value(text) {
        Err(ExpressionError::NoValue { operation, at }) => (operation, at),
        other => panic!("{text}: no value, got {other:?}"),
    }
}

fn row(name: &str, expression: &str) -> Variable {
    Variable {
        name: name.to_string(),
        expression: expression.to_string(),
    }
}

#[test]
fn signs_bind_looser_than_powers_and_powers_associate_to_the_right() {
    assert_eq!(plain("-2^2"), -4.0);
    assert_eq!(plain("2^-2"), 0.25);
    assert_eq!(plain("2^3^2"), 512.0);
    assert_eq!(plain("2^-2^2"), 1.0 / 16.0);
    assert!((plain("sin(30)^2") - 0.25).abs() < 1e-15);
    assert_eq!(plain("1 + 2 * 3 - 4 / 2"), 5.0);
    assert_eq!(plain("+3"), 3.0);
    assert_eq!(plain("--3"), 3.0);
}

#[test]
fn numbers_take_a_point_or_a_comma_and_an_exponent_only_with_digits() {
    assert_eq!(plain("1,5"), 1.5);
    assert_eq!(plain(".5"), 0.5);
    assert_eq!(plain("5."), 5.0);
    assert_eq!(plain("2e3"), 2000.0);
    assert_eq!(plain("2E-1"), 0.2);
    assert_eq!(syntax("2e"), 1);
    assert_eq!(syntax("2e+"), 1);
    assert_eq!(syntax("."), 0);
    assert_eq!(syntax("1.2.3"), 3);
}

#[test]
fn units_follow_a_number_and_ignore_case() {
    assert_eq!(of("2 MM", Quantity::Length), 2.0);
    assert_eq!(of("2cm", Quantity::Length), 20.0);
    assert_eq!(of("2 m", Quantity::Length), 2000.0);
    assert_eq!(of("2 In", Quantity::Length), 50.8);
    assert_eq!(of("30 deg", Quantity::Angle), 30.0);
    assert_eq!(of("30°", Quantity::Angle), 30.0);
    assert_eq!(syntax("2 inch"), 2);
    assert_eq!(syntax("2m2"), 1);
    assert_eq!(syntax("(2+3) mm"), 6);
    assert_eq!(syntax("mm"), 0);
    assert_eq!(syntax("2pi"), 1);
    assert_eq!(syntax("2 x"), 2);
    assert_eq!(syntax("2(3)"), 1);
    assert!((plain("PI") - std::f64::consts::PI).abs() < 1e-15);
    assert_eq!(plain("SQRT(9)"), 3.0);
}

#[test]
fn a_leading_equals_sign_and_outer_whitespace_are_not_kept_but_count_in_places() {
    // The end of the text lies after the kept text.
    let e = Expression::parse("  = 1 +  ").err();
    assert_eq!(e, Some(ExpressionError::Syntax { at: 7 }));
    let e = Expression::parse(" =w + 1 ").expect("an expression");
    assert_eq!(e.text(), "w + 1");
    assert_eq!(
        e.evaluate(&VariableValues::default()),
        Err(ExpressionError::UnknownName { at: 2, len: 1 })
    );
    assert_eq!(no_value("= 1/0"), (Operation::Divide, 3));
    assert_eq!(syntax(""), 0);
    assert_eq!(syntax("=="), 1);
    assert_eq!(syntax("1 # 2"), 2);
}

#[test]
fn nesting_stops_at_its_limit() {
    let nested = |depth: usize| format!("{}1{}", "(".repeat(depth), ")".repeat(depth));
    assert_eq!(plain(&nested(MAX_NESTING)), 1.0);
    assert_eq!(syntax(&nested(MAX_NESTING + 1)), MAX_NESTING);
    let signs = |depth: usize| format!("{}1", "-".repeat(depth));
    assert_eq!(plain(&signs(MAX_NESTING)), 1.0);
    assert_eq!(syntax(&signs(MAX_NESTING + 1)), MAX_NESTING);
    let calls = |depth: usize| format!("{}1{}", "abs(".repeat(depth), ")".repeat(depth));
    assert_eq!(plain(&calls(MAX_NESTING)), 1.0);
    assert_eq!(syntax(&calls(MAX_NESTING + 1)), 4 * MAX_NESTING);
    // A chain of powers is no nesting.
    let powers = format!("1{}", "^1".repeat(10 * MAX_NESTING));
    assert_eq!(plain(&powers), 1.0);
}

#[test]
fn sums_take_the_same_quantity_or_a_plain_one() {
    assert_eq!(of("1 mm + 2", Quantity::Length), 3.0);
    assert_eq!(of("2 - 1 in", Quantity::Length), 2.0 - 25.4);
    assert_eq!(of("2 deg - 1 deg", Quantity::Angle), 1.0);
    assert_eq!(quantities("1 mm + 30 deg"), 5);
    assert_eq!(quantities("30 deg - 1 cm"), 7);
}

#[test]
fn products_take_at_most_one_quantity() {
    assert_eq!(of("2 * 3 mm", Quantity::Length), 6.0);
    assert_eq!(of("2 deg * 3", Quantity::Angle), 6.0);
    assert_eq!(quantities("2 mm * 3 mm"), 5);
    assert_eq!(quantities("2 deg * 3 mm"), 6);
}

#[test]
fn quotients_take_a_plain_divisor_or_two_of_the_same_quantity() {
    assert_eq!(of("6 mm / 2", Quantity::Length), 3.0);
    assert_eq!(plain("6 mm / 2 mm"), 3.0);
    assert_eq!(plain("90 deg / 45 deg"), 2.0);
    assert_eq!(quantities("6 / 2 mm"), 2);
    assert_eq!(quantities("6 mm / 2 deg"), 5);
}

#[test]
fn powers_and_roots_take_plain_values_only() {
    assert_eq!(plain("2^3"), 8.0);
    assert_eq!(plain("sqrt(16)"), 4.0);
    assert_eq!(quantities("(2 mm)^2"), 6);
    assert_eq!(quantities("2^(1 mm)"), 1);
    assert_eq!(quantities("sqrt(4 mm)"), 0);
}

#[test]
fn magnitudes_and_signs_keep_any_quantity() {
    assert_eq!(of("abs(-2 mm)", Quantity::Length), 2.0);
    assert_eq!(of("-(3 deg)", Quantity::Angle), -3.0);
    assert_eq!(plain("abs(-2)"), 2.0);
}

#[test]
fn trigonometry_takes_an_angle_or_a_plain_value_as_degrees() {
    assert!((plain("sin(30 deg)") - 0.5).abs() < 1e-15);
    assert_eq!(plain("sin(30)"), plain("sin(30 deg)"));
    assert_eq!(plain("cos(90)"), 0.0);
    assert_eq!(plain("tan(180)"), 0.0);
    assert_eq!(quantities("cos(1 mm)"), 0);
    assert_eq!(quantities("1 + tan(1 cm)"), 4);
}

#[test]
fn every_operation_without_a_finite_value_is_named_at_its_place() {
    assert_eq!(no_value("1/0"), (Operation::Divide, 1));
    assert_eq!(no_value("1/(1-1)"), (Operation::Divide, 1));
    assert_eq!(no_value("(-8)^(1/3)"), (Operation::Power, 4));
    assert_eq!(no_value("0^-1"), (Operation::Power, 1));
    assert_eq!(no_value("10^400"), (Operation::Power, 2));
    assert_eq!(no_value("sqrt(-1)"), (Operation::Root, 0));
    assert_eq!(no_value("tan(90)"), (Operation::Tangent, 0));
    assert_eq!(no_value("2 * tan(-270 deg)"), (Operation::Tangent, 4));
    assert_eq!(no_value("1e308 * 10"), (Operation::Overflow, 6));
    assert_eq!(no_value("1e308 + 1e308"), (Operation::Overflow, 6));
    assert_eq!(no_value("1e300 / 1e-300"), (Operation::Overflow, 6));
    assert_eq!(
        Expression::parse("1e400").err(),
        Some(ExpressionError::NoValue {
            operation: Operation::Overflow,
            at: 0
        })
    );
    assert_eq!(
        Expression::parse("1e306 m").err(),
        Some(ExpressionError::NoValue {
            operation: Operation::Overflow,
            at: 0
        })
    );
}

#[test]
fn names_are_case_sensitive_and_a_rename_keeps_the_rest_of_the_text() {
    let e = Expression::parse("W*w +  W").expect("an expression");
    assert_eq!(e.names(), ["W", "w"]);
    let renamed = e.renamed(&[("W", "width")]);
    assert_eq!(renamed.text(), "width*w +  width");
    assert_eq!(e.renamed(&[("x", "y")]), e);
}

#[test]
fn the_values_of_a_table_do_not_depend_on_the_order_of_its_rows() {
    let rows = [
        row("a2", "m2*(zp2+zg2)/2"),
        row("m2", "1.25"),
        row("zp2", "12"),
        row("zg2", "36"),
        row("tip", "a2 + m2 * 1 mm"),
    ];
    let expected = VariableTable::new(rows.to_vec()).evaluate().expect("a valid table");
    assert_eq!(
        expected.get("tip"),
        Some(Value {
            value: 31.25,
            quantity: Quantity::Length
        })
    );
    // Every permutation, by Heap's algorithm.
    let mut order: Vec<usize> = (0..rows.len()).collect();
    let mut counters = vec![0; rows.len()];
    let mut seen = 1;
    let mut i = 0;
    while i < rows.len() {
        if counters[i] < i {
            let swap = if i % 2 == 0 { 0 } else { counters[i] };
            order.swap(swap, i);
            let table = VariableTable::new(order.iter().map(|&r| rows[r].clone()).collect());
            assert_eq!(table.evaluate().as_ref(), Ok(&expected), "{order:?}");
            seen += 1;
            counters[i] += 1;
            i = 0;
        } else {
            counters[i] = 0;
            i += 1;
        }
    }
    assert_eq!(seen, 120);
}

#[test]
fn a_cycle_of_one_or_of_three_is_an_error_of_every_row_on_it() {
    let one = VariableTable::new(vec![row("a", "a + 1"), row("b", "2")]);
    assert_eq!(one.evaluate().err(), Some(vec![VariableError::Cycle { row: 0 }]));
    let three = VariableTable::new(vec![
        row("x", "1"),
        row("a", "b + x"),
        row("b", "c"),
        row("c", "a * 2"),
        row("d", "c + 1"),
    ]);
    assert_eq!(
        three.evaluate().err(),
        Some(vec![
            VariableError::Cycle { row: 1 },
            VariableError::Cycle { row: 2 },
            VariableError::Cycle { row: 3 },
            VariableError::Upstream { row: 4, on: 3 },
        ])
    );
}

#[test]
fn a_row_that_names_a_row_with_an_error_has_an_upstream_error() {
    let table = VariableTable::new(vec![row("b", "a + 1"), row("a", "1/0"), row("c", "b"), row("d", "q")]);
    assert_eq!(
        table.evaluate().err(),
        Some(vec![
            VariableError::Upstream { row: 0, on: 1 },
            VariableError::Expression {
                row: 1,
                error: ExpressionError::NoValue {
                    operation: Operation::Divide,
                    at: 1
                },
            },
            VariableError::Upstream { row: 2, on: 0 },
            VariableError::Expression {
                row: 3,
                error: ExpressionError::UnknownName { at: 0, len: 1 }
            },
        ])
    );
}

#[test]
fn names_are_checked_for_their_form_their_reservation_and_their_uniqueness() {
    let table = VariableTable::new(vec![
        row("a", "1"),
        row("Pi", "2"),
        row("SIN", "3"),
        row("mM", "4"),
        row("2a", "5"),
        row("a", "6"),
        row("A", "a + 1"),
        row("b", "2 ("),
    ]);
    assert_eq!(
        table.evaluate().err(),
        Some(vec![
            VariableError::Reserved { row: 1 },
            VariableError::Reserved { row: 2 },
            VariableError::Reserved { row: 3 },
            VariableError::BadName { row: 4 },
            VariableError::Duplicate { row: 5 },
            VariableError::Expression {
                row: 7,
                error: ExpressionError::Syntax { at: 2 }
            },
        ])
    );
    let fixed = VariableTable::new(vec![row("a", "1"), row("A", "a + 1")]);
    assert_eq!(
        fixed.evaluate().expect("a valid table").get("A").map(|v| v.value),
        Some(2.0)
    );
}

#[test]
fn a_rename_of_the_table_rewrites_its_expressions_at_once() {
    // The first two rows were a and b and have swapped their names.
    let table = VariableTable::new(vec![row("b", "1"), row("a", "2"), row("c", "=a - b"), row("d", "2 (")]);
    let swapped = table.renamed(&[("a", "b"), ("b", "a")]);
    assert_eq!(
        swapped.rows(),
        [row("b", "1"), row("a", "2"), row("c", "b - a"), row("d", "2 (")]
    );
    assert_eq!(
        swapped.evaluate().err(),
        Some(vec![VariableError::Expression {
            row: 3,
            error: ExpressionError::Syntax { at: 2 }
        }])
    );
    let values = |t: &VariableTable| {
        VariableTable::new(t.rows()[..3].to_vec())
            .evaluate()
            .expect("a valid table")
    };
    assert_eq!(values(&swapped).get("c").map(|v| v.value), Some(-1.0));
    assert_eq!(values(&table).get("c").map(|v| v.value), Some(1.0));

    // A new name that is no variable name, reserved, or the name of two rows rewrites nothing.
    for name in ["2x", "Sin", "c"] {
        let table = VariableTable::new(vec![row(name, "1"), row("c", "a + 1")]);
        assert_eq!(table.renamed(&[("a", name)]), table, "{name}");
    }
}

#[test]
fn every_expression_of_the_earlier_application_has_the_value_its_file_stores() {
    let mut table: Vec<Variable> = Vec::new();
    let mut part = "";
    let mut checked = 0;
    let mut values = VariableValues::default();
    for line in include_str!("corpus_expressions.txt").lines() {
        let (kind, rest) = line.split_once(' ').expect("a kind and its data");
        match kind {
            "part" => {
                part = rest;
                table.clear();
            }
            "variable" => {
                let (name, expression) = rest.split_once(' ').expect("a name and an expression");
                table.push(row(name, expression));
                values = VariableTable::new(table.clone())
                    .evaluate()
                    .unwrap_or_else(|e| panic!("{part}: the table is valid, {e:?}"));
            }
            "dimension" | "feature" => {
                let (stored, text) = if kind == "dimension" {
                    let (stored, text) = rest.split_once(' ').expect("a value and an expression");
                    (Some(stored.parse::<f64>().expect("a stored value")), text)
                } else {
                    (None, rest)
                };
                let e = Expression::parse(text).unwrap_or_else(|e| panic!("{part}: {text}: {e:?}"));
                let v = e.evaluate(&values).unwrap_or_else(|e| panic!("{part}: {text}: {e:?}"));
                assert_eq!(v.quantity, Quantity::Plain, "{part}: {text}");
                if let Some(stored) = stored {
                    let resolution = 1e-12 * (1.0 + stored.abs());
                    assert!(
                        (v.value - stored).abs() <= resolution,
                        "{part}: {text} = {}, stored {stored}",
                        v.value
                    );
                }
                checked += 1;
            }
            other => panic!("an unknown line {other}"),
        }
    }
    assert_eq!(checked, 190, "168 dimensions and 22 feature numbers");
}
