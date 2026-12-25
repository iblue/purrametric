//! Tests of the variables of a part on the block of the part tests (a 20 × 10 rectangle on Top, extruded by 5) with
//! its width driven by `w` and its length by `h`: what a change of the table replaces and regenerates, what it
//! refuses, that it computes nothing and does the same to features that are not computed, renames, deletions, the
//! independence of the way, and a part restored with its table; and the numbers and drivers of a feature.

use std::sync::Arc;

use pm_expression::{Expression, ExpressionError, Number, NumberKind, Variable, VariableError, VariableTable};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_sketch::{
    Constraint, EntityGeometry, GeometricConstraint, LineEntity, Sketch, SketchEdit, SketchError, SketchObject,
    ValueConstraint, ValueRange,
};

use crate::tests::{Block, block, body_reference, created, rectangle, right, sketch_feature, solved_sketch, top};
use crate::{
    AxisChoice, BaseAxis, DriverRefusal, Feature, FeatureError, FeatureParameter, LinearDirection, OfTwo,
    ParameterError, Part, PatternFeature, PatternLayout, Seed, VariableRefusal,
};

/// A table of the rows (name, expression), in their order.
fn table(rows: &[(&str, &str)]) -> VariableTable {
    VariableTable::new(
        rows.iter()
            .map(|(name, expression)| Variable {
                name: (*name).into(),
                expression: (*expression).into(),
            })
            .collect(),
    )
}

fn expression(text: &str) -> Expression {
    Expression::parse(text).expect("an expression")
}

/// `feature`, a sketch feature, with the expressions of the named dimensions set.
fn with_expressions(feature: &Feature, expressions: &[(&Name, &str)]) -> Feature {
    let mut feature = feature.clone();
    let Feature::Sketch(f) = &mut feature else {
        panic!("a sketch feature");
    };
    let expressions: Vec<_> = expressions
        .iter()
        .map(|(name, text)| ((*name).clone(), Some(expression(text))))
        .collect();
    let sketch = f.sketch().with_expressions(&expressions).expect("dimensions");
    f.set_sketch(Arc::new(sketch));
    feature
}

/// `feature` with the drivers (number, expression).
fn with_drivers(feature: &Feature, drivers: &[(FeatureParameter, &str)]) -> Feature {
    let mut feature = feature.clone();
    feature.set_drivers(drivers.iter().map(|(p, text)| (*p, expression(text))).collect());
    feature
}

/// The value and the expression of the dimension `name` of the sketch feature at `at`, as the feature stores it.
fn dimension(part: &Part, at: usize, name: &Name) -> (f64, Option<String>) {
    let Feature::Sketch(f) = &part.features()[at] else {
        panic!("a sketch feature");
    };
    let SketchObject::Constraint(c) = f.sketch().object(name).expect("the dimension") else {
        panic!("a constraint");
    };
    let constraint = f.sketch().constraint(c);
    let value = constraint.constraint.value().expect("a dimension");
    (value, constraint.expression.as_ref().map(|e| e.text().to_owned()))
}

/// The block with the table `w = 20`, `h = 5`, its width driven by `w` and its length by `h`, regenerated.
fn driven_block() -> Block {
    let mut block = block();
    block
        .part
        .set_variables(table(&[("w", "20"), ("h", "5")]), &[])
        .expect("a valid table");
    let sketch = with_expressions(&block.part.features()[0], &[(&block.width, "=w")]);
    block.part.replace(0, sketch);
    let extrusion = with_drivers(&block.part.features()[1], &[(FeatureParameter::Extent, "h")]);
    block.part.replace(1, extrusion);
    block.part.regenerate(0).expect("regenerates");
    block
}

/// The positions of the vertices of the current state, sorted, to compare two parts bit by bit.
fn vertices(part: &Part) -> Vec<[u64; 3]> {
    let mut points: Vec<[u64; 3]> = part
        .current()
        .world()
        .vertices()
        .iter()
        .map(|(_, v)| {
            let p = v.point();
            [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]
        })
        .collect();
    points.sort_unstable();
    points
}

/// The largest x of the points of `sketch`.
fn rightmost(sketch: &Sketch) -> f64 {
    sketch.points().map(|(_, p)| p.position.x).fold(f64::MIN, f64::max)
}

#[test]
fn a_driven_block_holds_the_values_of_its_expressions() {
    let block = driven_block();
    assert_eq!(dimension(&block.part, 0, &block.width), (20.0, Some("w".into())));
    assert_eq!(
        block.part.features()[1].drivers(),
        [(FeatureParameter::Extent, expression("h"))]
    );
    assert!((top(block.part.current()) - 5.0).abs() <= LINEAR_RESOLUTION);
    assert_eq!(block.part.features()[0].variables_named(), ["w"]);
    assert_eq!(block.part.features()[1].variables_named(), ["h"]);
}

#[test]
fn a_table_that_changes_no_value_keeps_every_state() {
    let mut block = driven_block();
    let revision = block.part.revision();
    // Another row, and the same values written otherwise.
    let same = table(&[("w", "10*2"), ("h", "5 mm"), ("x", "3")]);
    block.part.set_variables(same, &[]).expect("a valid table");
    assert_eq!(block.part.first_uncomputed(), None, "no state is dropped");
    assert_eq!(block.part.variables().rows().len(), 3);
    assert_eq!(block.part.revision(), revision + 1, "the table is a change of the part");
}

#[test]
fn a_changed_value_drops_the_states_from_the_first_changed_feature() {
    let mut block = driven_block();
    block
        .part
        .set_variables(table(&[("w", "20"), ("h", "8")]), &[])
        .expect("a valid table");
    assert!(block.part.state_after(0).is_some(), "the sketch did not change");
    assert!(block.part.state_after(1).is_none());
    assert_eq!(
        block.part.features()[1].number(FeatureParameter::Extent),
        Some(Number::Real(8.0))
    );
    block.part.regenerate(1).expect("regenerates");
    assert!((top(block.part.current()) - 8.0).abs() <= LINEAR_RESOLUTION);

    block
        .part
        .set_variables(table(&[("w", "30"), ("h", "8")]), &[])
        .expect("a valid table");
    assert_eq!(block.part.first_uncomputed(), Some(0));
    assert_eq!(dimension(&block.part, 0, &block.width).0, 30.0);
    block.part.regenerate(0).expect("regenerates");
    assert!((right(block.part.current()) - 30.0).abs() <= LINEAR_RESOLUTION);
}

#[test]
fn a_count_that_is_not_whole_is_refused_and_leaves_the_part() {
    let mut block = driven_block();
    let n = table(&[("w", "20"), ("h", "5"), ("n", "3")]);
    block.part.set_variables(n.clone(), &[]).expect("a valid table");
    let body = body_reference(&block.part, 1);
    let layout = PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::X),
            flip: false,
            spacing: 30.0,
            count: 3,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    };
    let name = block.part.new_feature_name(layout.kind());
    let pattern = Feature::Pattern(PatternFeature::new(
        name.clone(),
        layout,
        Seed::bodies(vec![body]),
        Vec::new(),
        false,
    ));
    let at = block
        .part
        .insert(with_drivers(&pattern, &[(FeatureParameter::Count(OfTwo::First), "n")]));
    block.part.regenerate(at).expect("patterns");
    let revision = block.part.revision();

    let refusal = block
        .part
        .set_variables(table(&[("w", "20"), ("h", "5"), ("n", "3.5")]), &[])
        .expect_err("not a count");
    assert_eq!(
        refusal,
        VariableRefusal::Feature {
            feature: name,
            refusal: DriverRefusal::Number {
                number: FeatureParameter::Count(OfTwo::First),
                error: ExpressionError::NotACount { value: 3.5 },
            },
        }
    );
    assert_eq!(block.part.variables(), &n);
    assert_eq!(block.part.revision(), revision);
    assert_eq!(block.part.first_uncomputed(), None);

    // A whole count is taken.
    block
        .part
        .set_variables(table(&[("w", "20"), ("h", "5"), ("n", "2*2")]), &[])
        .expect("a count");
    assert_eq!(
        block.part.features()[at].number(FeatureParameter::Count(OfTwo::First)),
        Some(Number::Count(4))
    );
}

#[test]
fn a_dimension_out_of_its_range_is_refused_and_leaves_the_part() {
    let mut block = driven_block();
    let revision = block.part.revision();
    let refusal = block
        .part
        .set_variables(table(&[("w", "-5"), ("h", "5")]), &[])
        .expect_err("a negative distance");
    assert_eq!(
        refusal,
        VariableRefusal::Feature {
            feature: block.part.features()[0].name().clone(),
            refusal: DriverRefusal::OutOfRange {
                dimension: block.width.clone(),
                range: ValueRange::NonNegative,
            },
        }
    );
    assert_eq!(block.part.variables(), &table(&[("w", "20"), ("h", "5")]));
    assert_eq!(dimension(&block.part, 0, &block.width).0, 20.0);
    assert_eq!(block.part.revision(), revision);
    assert_eq!(block.part.first_uncomputed(), None);
}

/// The edits of a triangle with its first corner fixed at the origin, its first side horizontal, and its three sides
/// dimensioned 10 (edits 8, 9 and 10).
fn triangle() -> Vec<SketchEdit> {
    let corners = [(0.0, 0.0), (10.0, 0.0), (5.0, 8.66)];
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for i in 0..3 {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created((i + 1) % 3),
            }),
            construction: false,
        });
    }
    edits.push(SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(GeometricConstraint::Fix { point: created(0) }),
    });
    edits.push(SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(GeometricConstraint::HorizontalLine { line: created(3) }),
    });
    for i in 0..3 {
        edits.push(SketchEdit::AddConstraint {
            constraint: Constraint::Value(ValueConstraint::PointPointDistance {
                a: created(i),
                b: created((i + 1) % 3),
                value: 10.0,
            }),
        });
    }
    edits
}

#[test]
fn a_sketch_that_does_not_solve_with_its_values_fails_at_regeneration_and_comes_back_with_them() {
    let mut part = Part::new(Arc::new(crate::tests::Collect::default()));
    part.set_variables(table(&[("a", "10"), ("b", "10"), ("c", "10")]), &[])
        .expect("a valid table");
    let (feature, _, names) = sketch_feature(&mut part, &triangle());
    let sides: Vec<&Name> = (8..11).map(|i| &names[i][0]).collect();
    let feature = with_expressions(&feature, &[(sides[0], "a"), (sides[1], "b"), (sides[2], "c")]);
    part.insert(feature);
    part.regenerate(0).expect("an equilateral triangle");
    let before = solved_sketch(&part, 0);

    // The triangle inequality does not hold: the change is accepted, and the sketch fails at regeneration.
    part.set_variables(table(&[("a", "10"), ("b", "10"), ("c", "100")]), &[])
        .expect("the value is a value of its dimension");
    assert_eq!(dimension(&part, 0, sides[2]).0, 100.0);
    let failure = part.regenerate(0).expect_err("the sketch does not solve");
    assert_eq!(failure.feature, 0);
    assert!(
        matches!(
            failure.error,
            FeatureError::Sketch(SketchError::NotConverged(_) | SketchError::Overconstrained(_))
        ),
        "the error of the solve, got {:?}",
        failure.error
    );

    // Back to the values before: the sketch solves from its stored state as before.
    part.set_variables(table(&[("a", "10"), ("b", "10"), ("c", "10")]), &[])
        .expect("a valid table");
    part.regenerate(0).expect("an equilateral triangle");
    let after = solved_sketch(&part, 0);
    for ((_, p), (_, q)) in before.points().zip(after.points()) {
        assert_eq!(p.position, q.position);
    }
}

#[test]
fn applying_a_table_computes_nothing() {
    let block = driven_block();
    let mut computed = block.part.clone();
    let mut restored = Part::restore(
        block.sink.clone(),
        block.part.features().to_vec(),
        2,
        block.part.counters().clone(),
        block.part.variables().clone(),
    )
    .expect("the table of the block");
    let new = table(&[("w", "30"), ("h", "8")]);
    restored.set_variables(new.clone(), &[]).expect("a valid table");
    computed.set_variables(new, &[]).expect("a valid table");
    assert_eq!(restored.first_uncomputed(), Some(0));
    assert!(
        (0..2).all(|at| restored.state_after(at).is_none()),
        "nothing is computed"
    );
    for at in 0..2 {
        assert_eq!(
            restored.features()[at].parameters(),
            computed.features()[at].parameters()
        );
    }
    assert_eq!(
        dimension(&restored, 0, &block.width),
        dimension(&computed, 0, &block.width)
    );
}

#[test]
fn a_driven_sketch_that_is_not_computed_gets_its_values_and_solves_with_them() {
    let wider = table(&[("w", "30"), ("h", "5")]);

    // Suppressed.
    let mut block = driven_block();
    block.part.suppress(0, true);
    block.part.set_variables(wider.clone(), &[]).expect("a valid table");
    assert_eq!(dimension(&block.part, 0, &block.width).0, 30.0);
    block.part.suppress(0, false);
    block.part.regenerate(0).expect("regenerates");
    assert!((right(block.part.current()) - 30.0).abs() <= LINEAR_RESOLUTION);

    // Behind the rollback marker.
    let mut block = driven_block();
    block.part.set_rollback(0);
    block.part.set_variables(wider.clone(), &[]).expect("a valid table");
    assert_eq!(dimension(&block.part, 0, &block.width).0, 30.0);
    block.part.set_rollback(2);
    block.part.regenerate(0).expect("regenerates");
    assert!((right(block.part.current()) - 30.0).abs() <= LINEAR_RESOLUTION);

    // Behind a failed feature: a second sketch, driven by `v`, behind the extrusion, which fails with a length of 0.
    let mut block = driven_block();
    block
        .part
        .set_variables(table(&[("w", "20"), ("h", "5"), ("v", "6")]), &[])
        .expect("a valid table");
    let (second, _, names) = sketch_feature(&mut block.part, &rectangle(40.0, 0.0, 6.0, 4.0));
    let second = with_expressions(&second, &[(&names[13][0], "v")]);
    let at = block.part.insert(second);
    block.part.regenerate(at).expect("regenerates");
    block
        .part
        .set_variables(table(&[("w", "20"), ("h", "0"), ("v", "6")]), &[])
        .expect("a length of 0 is a value of the length");
    assert_eq!(block.part.regenerate(0).expect_err("a length of 0").feature, 1);
    assert!(block.part.state_after(at).is_none());
    block
        .part
        .set_variables(table(&[("w", "20"), ("h", "0"), ("v", "9")]), &[])
        .expect("a valid table");
    assert_eq!(dimension(&block.part, at, &names[13][0]).0, 9.0);
    block
        .part
        .set_variables(table(&[("w", "20"), ("h", "5"), ("v", "9")]), &[])
        .expect("a valid table");
    block.part.regenerate(0).expect("regenerates");
    // The rectangle starts at x = 40.
    assert!((rightmost(&solved_sketch(&block.part, at)) - 49.0).abs() <= LINEAR_RESOLUTION);
}

#[test]
fn the_part_does_not_depend_on_the_way_its_table_went() {
    let mut direct = driven_block().part;
    let mut detour = direct.clone();
    direct
        .set_variables(table(&[("w", "30"), ("h", "5")]), &[])
        .expect("a valid table");
    direct.regenerate(0).expect("regenerates");
    detour
        .set_variables(table(&[("w", "5"), ("h", "2")]), &[])
        .expect("a valid table");
    detour.regenerate(0).expect("regenerates");
    detour
        .set_variables(table(&[("w", "30"), ("h", "5")]), &[])
        .expect("a valid table");
    detour.regenerate(0).expect("regenerates");
    for at in 0..2 {
        assert_eq!(direct.features()[at].parameters(), detour.features()[at].parameters());
    }
    let (Feature::Sketch(a), Feature::Sketch(b)) = (&direct.features()[0], &detour.features()[0]) else {
        panic!("sketch features");
    };
    for ((_, p), (_, q)) in a.sketch().points().zip(b.sketch().points()) {
        assert_eq!(p.position, q.position, "the stored sketch stays as it was edited");
    }
    assert_eq!(vertices(&direct), vertices(&detour));
}

#[test]
fn a_driven_value_the_feature_cannot_build_with_is_accepted_and_the_feature_fails() {
    let mut block = driven_block();
    block
        .part
        .set_variables(table(&[("w", "20"), ("h", "0")]), &[])
        .expect("a length of 0 is a value of the length");
    let failure = block.part.regenerate(0).expect_err("a length of 0");
    assert_eq!(failure.feature, 1);
    assert!(matches!(
        failure.error,
        FeatureError::Parameter(ParameterError::LengthNotPositive { length }) if length == 0.0
    ));
}

#[test]
fn a_rename_rewrites_the_expressions_and_keeps_every_state() {
    let mut block = driven_block();
    block
        .part
        .set_variables(table(&[("width", "20"), ("h", "5")]), &[("w".into(), "width".into())])
        .expect("a rename");
    assert_eq!(block.part.first_uncomputed(), None, "a rename changes no value");
    assert_eq!(dimension(&block.part, 0, &block.width), (20.0, Some("width".into())));

    // Two names swapped at once.
    block
        .part
        .set_variables(
            table(&[("h", "20"), ("width", "5")]),
            &[("width".into(), "h".into()), ("h".into(), "width".into())],
        )
        .expect("a swap");
    assert_eq!(block.part.first_uncomputed(), None);
    assert_eq!(dimension(&block.part, 0, &block.width), (20.0, Some("h".into())));
    assert_eq!(
        block.part.features()[1].drivers(),
        [(FeatureParameter::Extent, expression("width"))]
    );
}

#[test]
fn a_rename_reaches_the_sketches_of_every_state_which_go_on_sharing_them() {
    let mut block = driven_block();
    let name = block.part.features()[0].name().clone();
    let in_states = |part: &Part| -> Vec<Option<String>> {
        (0..2)
            .map(|at| {
                let state = part.state_after(at).expect("a computed state");
                let sketch = &state.sketch(&name).expect("the sketch").sketch;
                let SketchObject::Constraint(c) = sketch.object(&block.width).expect("the width") else {
                    panic!("a constraint");
                };
                sketch.constraint(c).expression.as_ref().map(|e| e.text().to_owned())
            })
            .collect()
    };
    let shares = |part: &Part| {
        let entry = |at: usize| part.state_after(at).and_then(|s| s.sketch(&name)).expect("the sketch");
        std::ptr::eq(entry(0), entry(1))
    };
    assert!(shares(&block.part));
    let before = block.part.clone();
    let positions = vertices(&block.part);
    block
        .part
        .set_variables(table(&[("width", "20"), ("h", "5")]), &[("w".into(), "width".into())])
        .expect("a rename");
    assert_eq!(in_states(&block.part), vec![Some("width".to_owned()); 2]);
    assert!(shares(&block.part));
    assert_eq!(vertices(&block.part), positions);
    // The clone from before, a step of the history, keeps the old name.
    assert_eq!(in_states(&before), vec![Some("w".to_owned()); 2]);
}

#[test]
fn a_rename_to_a_reserved_name_is_refused_and_leaves_the_part() {
    let mut block = driven_block();
    let refusal = block
        .part
        .set_variables(table(&[("mm", "20"), ("h", "5")]), &[("w".into(), "mm".into())])
        .expect_err("a unit is no name");
    assert_eq!(
        refusal,
        VariableRefusal::Table(vec![VariableError::Reserved { row: 0 }])
    );
    assert_eq!(dimension(&block.part, 0, &block.width), (20.0, Some("w".into())));
}

#[test]
fn a_variable_in_use_is_not_deleted() {
    let mut block = driven_block();
    let refusal = block
        .part
        .set_variables(table(&[("h", "5")]), &[])
        .expect_err("w is in use");
    assert_eq!(
        refusal,
        VariableRefusal::InUse {
            row: 0,
            users: vec![block.part.features()[0].name().clone()],
        }
    );
    assert_eq!(block.part.variables(), &table(&[("w", "20"), ("h", "5")]));

    // One no expression names goes.
    block
        .part
        .set_variables(table(&[("w", "20"), ("h", "5"), ("x", "1")]), &[])
        .expect("a valid table");
    block
        .part
        .set_variables(table(&[("w", "20"), ("h", "5")]), &[])
        .expect("x is in no use");
}

#[test]
fn a_table_with_errors_is_refused_with_all_of_them() {
    let mut block = driven_block();
    let refusal = block
        .part
        .set_variables(table(&[("w", "20"), ("h", "h+1"), ("pi", "3")]), &[])
        .expect_err("a cycle and a reserved name");
    assert_eq!(
        refusal,
        VariableRefusal::Table(vec![
            VariableError::Cycle { row: 1 },
            VariableError::Reserved { row: 2 }
        ])
    );
    assert_eq!(block.part.variables(), &table(&[("w", "20"), ("h", "5")]));
}

#[test]
fn a_restored_part_has_the_values_of_a_part_built_by_edits() {
    let block = driven_block();
    let new = table(&[("w", "30"), ("h", "8")]);
    let mut edited = block.part.clone();
    edited.set_variables(new.clone(), &[]).expect("a valid table");
    // The features with the values of the old table, as a file written by another kernel could hold them.
    let mut restored = Part::restore(
        block.sink.clone(),
        block.part.features().to_vec(),
        2,
        block.part.counters().clone(),
        new,
    )
    .expect("the table applies");
    for at in 0..2 {
        assert_eq!(restored.features()[at].parameters(), edited.features()[at].parameters());
    }
    assert_eq!(
        dimension(&restored, 0, &block.width),
        dimension(&edited, 0, &block.width)
    );
    edited.regenerate(0).expect("regenerates");
    restored.regenerate(0).expect("regenerates");
    assert_eq!(vertices(&restored), vertices(&edited));

    // A table with an error, and a value that is no value of its number, are refused.
    let restore = |variables| {
        Part::restore(
            block.sink.clone(),
            block.part.features().to_vec(),
            2,
            block.part.counters().clone(),
            variables,
        )
        .map(|_| ())
    };
    assert!(matches!(
        restore(table(&[("w", "w"), ("h", "5")])),
        Err(VariableRefusal::Table(_))
    ));
    assert!(matches!(
        restore(table(&[("w", "-1"), ("h", "5")])),
        Err(VariableRefusal::Feature {
            refusal: DriverRefusal::OutOfRange { .. },
            ..
        })
    ));
}

#[test]
fn a_feature_takes_the_values_of_its_drivers_only_where_they_differ() {
    let block = driven_block();
    let extrusion = &block.part.features()[1];
    let values = |w: &str, h: &str| table(&[("w", w), ("h", h)]).evaluate().expect("valid");
    assert!(extrusion.driven(&values("20", "5")).expect("values").is_none());
    let driven = extrusion.driven(&values("20", "7")).expect("values").expect("a change");
    assert_eq!(driven.number(FeatureParameter::Extent), Some(Number::Real(7.0)));
    assert_eq!(driven.drivers(), extrusion.drivers(), "the drivers stay");

    // A driver of a number the feature lacks, a quantity the number does not take, a name of no variable.
    let second = with_drivers(extrusion, &[(FeatureParameter::Second, "h")]);
    assert_eq!(
        second.driven(&values("20", "5")).map(|_| ()),
        Err(DriverRefusal::Missing {
            number: FeatureParameter::Second
        })
    );
    let angle = with_drivers(extrusion, &[(FeatureParameter::Extent, "h * 1 deg")]);
    assert_eq!(
        angle.driven(&values("20", "5")).map(|_| ()),
        Err(DriverRefusal::Number {
            number: FeatureParameter::Extent,
            error: ExpressionError::WrongQuantity {
                found: pm_expression::Quantity::Angle
            },
        })
    );
    let unknown = with_drivers(extrusion, &[(FeatureParameter::Extent, "depth")]);
    assert!(matches!(
        unknown.driven(&values("20", "5")),
        Err(DriverRefusal::Number {
            error: ExpressionError::UnknownName { at: 0, len: 5 },
            ..
        })
    ));
}

#[test]
#[should_panic(expected = "follows one expression")]
fn a_number_has_one_driver() {
    let block = block();
    with_drivers(
        &block.part.features()[1],
        &[(FeatureParameter::Extent, "1"), (FeatureParameter::Extent, "2")],
    );
}

#[test]
#[should_panic(expected = "hold the values of their expressions")]
fn an_edit_keeps_the_values_of_the_drivers() {
    let mut block = driven_block();
    let stale = block.part.features()[1].with_number(FeatureParameter::Extent, Number::Real(9.0));
    block.part.replace(1, stale);
}

#[test]
fn the_numbers_of_a_feature_are_read_and_written_by_their_kind() {
    let block = block();
    let extrusion = &block.part.features()[1];
    assert_eq!(
        extrusion.parameters(),
        [(FeatureParameter::Extent, NumberKind::Length, Number::Real(5.0))]
    );
    assert_eq!(extrusion.number(FeatureParameter::Second), None);
    let longer = extrusion.with_number(FeatureParameter::Extent, Number::Real(8.0));
    assert_eq!(longer.number(FeatureParameter::Extent), Some(Number::Real(8.0)));
    assert!(
        block.part.features()[0].parameters().is_empty(),
        "a sketch has dimensions, not numbers"
    );
    assert!(extrusion.drivers().is_empty());
    assert!(extrusion.variables_named().is_empty());
}

#[test]
#[should_panic(expected = "has the number")]
fn a_number_the_feature_lacks_is_not_written() {
    let block = block();
    block.part.features()[1].with_number(FeatureParameter::Second, Number::Real(1.0));
}

#[test]
#[should_panic(expected = "count")]
fn a_count_is_written_as_a_count() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let layout = PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::X),
            flip: false,
            spacing: 30.0,
            count: 3,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    };
    let name = block.part.new_feature_name(Token::LinearPattern);
    let pattern = Feature::Pattern(PatternFeature::new(
        name,
        layout,
        Seed::bodies(vec![body]),
        Vec::new(),
        false,
    ));
    pattern.with_number(FeatureParameter::Count(OfTwo::First), Number::Real(3.0));
}
