//! Tests of the variables of a part over the session: the table, the expressions of the numbers of features and of
//! the dimensions of sketches, their evaluation for the UI, the history and the part file.

use pm_protocol::feature::FeatureParameter;
use pm_protocol::variables::{DriverView, EvaluationView, NumberKindView, QuantityView, VariableView};

use super::*;

/// The row `name = expression` of a table.
fn row(name: &str, expression: &str) -> VariableView {
    VariableView {
        name: name.to_string(),
        expression: expression.to_string(),
    }
}

/// The request that replaces the table of the part by `rows`, without renames.
fn set_variables(rows: Vec<VariableView>) -> RequestBody {
    RequestBody::Edit {
        edit: FeatureEdit::SetVariables {
            variables: rows,
            renames: Vec::new(),
        },
        quality: None,
    }
}

/// The expression `text` typed for the number `number`.
fn typed(number: FeatureParameter, text: &str) -> Vec<DriverView> {
    vec![DriverView {
        number,
        expression: text.to_string(),
    }]
}

/// Asserts that the box of the bodies of the main view of `views` has the size `size`.
fn assert_size(views: &[ModelView], size: [f64; 3]) {
    let bounds = views
        .iter()
        .find(|v| v.kind == ViewKind::Main)
        .and_then(|v| v.bounds)
        .expect("a main view with a body");
    for axis in 0..3 {
        let got = bounds.max[axis] - bounds.min[axis];
        assert!(
            (got - size[axis]).abs() < 1e-9,
            "{bounds:?} is not of the size {size:?}"
        );
    }
}

/// A part of the table w = 20, h = 10, d = 25: a rectangle on Top whose bottom follows `=w` and whose diagonal follows
/// `=d` (so it is 15 high), extruded by `=h`. Returns the part, the views, the region and the two dimensions.
fn driven_block(ui: &mut Ui) -> (PartView, Vec<ModelView>, NameId, [NameId; 2]) {
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    part(ui.send(set_variables(vec![row("w", "20"), row("h", "10"), row("d", "25")])));
    let (sketched, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    sketch(ui.send(RequestBody::OpenSketch {
        feature: sketched.features[0].name,
        quality: None,
    }));
    let mut ops = rectangle(20.0, 10.0);
    let distance = |a: u32, b: u32, value: f64| SketchOp::AddConstraint {
        constraint: ConstraintSpec::PointPointDistance {
            a: created(a),
            b: created(b),
            value,
        },
    };
    let first = u32::try_from(ops.len()).expect("a short batch");
    ops.push(distance(0, 1, 20.0));
    ops.push(distance(0, 2, 22.0));
    for (op, text) in [(first, "=w"), (first + 1, "=d")] {
        ops.push(SketchOp::SetExpression {
            constraint: created(op),
            expression: text.to_string(),
        });
    }
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    let first = usize::try_from(first).expect("a short batch");
    let dimensions = [drawn.created[first][0], drawn.created[first + 1][0]];
    let (_, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let region = views[0].sketches[0].regions[0].name;
    let (block, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 1.0),
            expressions: typed(FeatureParameter::Extent, "=h"),
        },
        quality: None,
    }));
    (block, views, region, dimensions)
}

/// The expressions of the dimensions of the sketch `feature`, opened and closed again, by their names.
fn dimension_expressions(ui: &mut Ui, feature: NameId) -> Vec<(NameId, Option<String>)> {
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    ui.send(RequestBody::FinishSketch { quality: None });
    opened
        .constraints
        .iter()
        .filter_map(|c| c.dimension.as_ref().map(|d| (c.name, d.expression.clone())))
        .collect()
}

#[test]
fn the_table_drives_the_numbers_of_features_and_the_dimensions_of_sketches() {
    let mut ui = Ui::new();
    let (block, views, _, [bottom, diagonal]) = driven_block(&mut ui);
    assert_eq!(block.features[1].status, FeatureStatus::Ok);
    let values: Vec<(&str, f64)> = block.variables.iter().map(|v| (v.name.as_str(), v.value)).collect();
    assert_eq!(values, [("w", 20.0), ("h", 10.0), ("d", 25.0)]);
    assert!(block.variables.iter().all(|v| v.quantity == QuantityView::Plain));
    // The kernel keeps the expression without its `=`, and the value it gives.
    assert_eq!(block.features[1].drivers, typed(FeatureParameter::Extent, "h"));
    assert_size(&views, [20.0, 15.0, 10.0]);
    let sketch_feature = block.features[0].name;
    assert_eq!(
        dimension_expressions(&mut ui, sketch_feature),
        [(bottom, Some("w".to_string())), (diagonal, Some("d".to_string()))]
    );
    // A change of the table changes every number that follows it.
    let (changed, views) = part(ui.send(set_variables(vec![row("w", "30"), row("h", "5"), row("d", "50")])));
    assert!(changed.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert_size(&views, [30.0, 40.0, 5.0]);
}

#[test]
fn a_part_file_keeps_the_table_the_drivers_and_the_expressions_of_dimensions() {
    let mut ui = Ui::new();
    let (block, _, _, _) = driven_block(&mut ui);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let json: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    assert_eq!(
        json["variables"],
        serde_json::json!([
            {"name": "w", "expression": "20"}, {"name": "h", "expression": "10"}, {"name": "d", "expression": "25"}
        ])
    );
    let mut opened = Ui::new();
    opened.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (read, views) = part(opened.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert_eq!(read.variables, block.variables);
    assert_eq!(read.features[1].drivers, block.features[1].drivers);
    assert_size(&views, [20.0, 15.0, 10.0]);
    let expressions: Vec<Option<String>> = dimension_expressions(&mut opened, read.features[0].name)
        .into_iter()
        .map(|(_, e)| e)
        .collect();
    assert_eq!(expressions, [Some("w".to_string()), Some("d".to_string())]);
    // Written again, the file is the same.
    let ReplyBody::PartFile { content: again } = opened.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(again, content);
}

#[test]
fn the_distance_of_a_moved_face_follows_the_table_and_survives_the_file() {
    // The lid of the driven block, 20 × 15 × 10, moved out of the material by `h/5`: the block is 12 high. With
    // h = 20 it is extruded by 20 and its lid moved by 4: 24 high.
    let mut ui = Ui::new();
    let (_, views, _, _) = driven_block(&mut ui);
    let lid = face_named(&ui, &views[0], "· End(");
    let (moved, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::MoveFace {
                faces: vec![lid],
                distance: 1.0,
                flip: false,
                motion: FaceMotion::NEUTRAL,
            },
            expressions: typed(FeatureParameter::Distance, "=h/5"),
        },
        quality: None,
    }));
    assert_eq!(moved.features[2].status, FeatureStatus::Ok);
    assert_eq!(moved.features[2].drivers, typed(FeatureParameter::Distance, "h/5"));
    assert_eq!(
        moved.features[2].spec,
        FeatureSpec::MoveFace {
            faces: vec![lid],
            distance: 2.0,
            flip: false,
            motion: FaceMotion::NEUTRAL,
        }
    );
    assert_size(&views, [20.0, 15.0, 12.0]);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let json: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    assert_eq!(
        json["features"][2]["drivers"],
        serde_json::json!([{"number": {"type": "distance"}, "expression": "h/5"}])
    );
    let mut opened = Ui::new();
    opened.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (read, views) = part(opened.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(read.features[2].drivers, moved.features[2].drivers);
    assert_size(&views, [20.0, 15.0, 12.0]);

    let (changed, views) = part(opened.send(set_variables(vec![row("w", "20"), row("h", "20"), row("d", "25")])));
    assert!(changed.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert_size(&views, [20.0, 15.0, 24.0]);
}

#[test]
fn the_angle_of_a_draft_follows_the_table_and_survives_the_file() {
    // The four sides of the driven block, 20 × 15 × 10 on Top, drafted by `a` about Top with the pull reversed (down):
    // they widen upward, so the lid is 2 · 10 · tan a longer and wider. With a = 5°, then 10°.
    let mut ui = Ui::new();
    let (_, views, _, _) = driven_block(&mut ui);
    let table = |a: &str| set_variables(vec![row("w", "20"), row("h", "10"), row("d", "25"), row("a", a)]);
    part(ui.send(table("5")));
    let sides: Vec<NameId> = views[0].bodies[0]
        .faces
        .iter()
        .copied()
        .filter(|&f| ui.text(f).contains("· Side("))
        .collect();
    assert_eq!(sides.len(), 4);
    let drafted = |angle: f64| FeatureSpec::Draft {
        neutral: PlaneChoice::Base { plane: BasePlane::Top },
        faces: sides.clone(),
        angle,
        flip: true,
        propagate: false,
    };
    let widened = |degrees: f64| {
        let grown = 2.0 * 10.0 * pm_numerics::tan(degrees.to_radians());
        [20.0 + grown, 15.0 + grown, 10.0]
    };
    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: drafted(1f64.to_radians()),
            expressions: typed(FeatureParameter::Draft, "=a"),
        },
        quality: None,
    }));
    assert_eq!(built.features[2].status, FeatureStatus::Ok);
    assert_eq!(built.features[2].drivers, typed(FeatureParameter::Draft, "a"));
    assert_eq!(built.features[2].spec, drafted(5f64.to_radians()));
    assert_size(&views, widened(5.0));

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let json: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    assert_eq!(
        json["features"][2]["drivers"],
        serde_json::json!([{"number": {"type": "draft"}, "expression": "a"}])
    );
    let mut opened = Ui::new();
    opened.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (read, views) = part(opened.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(read.features[2].drivers, built.features[2].drivers);
    assert_size(&views, widened(5.0));

    let (changed, views) = part(opened.send(table("10")));
    assert!(changed.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert_size(&views, widened(10.0));
}

#[test]
fn the_values_and_places_of_the_controls_of_a_fillet_follow_the_table_and_a_value_it_cannot_build_with_fails_it() {
    // An edge of the lid of the driven block, from 0.5 at one end to 0.5 at the other, through a control inside it
    // whose radius follows `=h/10` and whose place follows `=w/h*25` (a share in percent): with h = 10 the radius 1 at
    // 50 %, with h = 20 the radius 2 at 25 %, also after the file. A radius that follows `=r` with r = -1 mm is taken,
    // and the fillet fails at its regeneration as it does with -1 typed.
    let mut ui = Ui::new();
    let (_, views, _, _) = driven_block(&mut ui);
    let (edge, ends) = lid_edge_and_its_ends(&ui, &views[0]);
    let control = |place: ControlPlace, size: f64| FilletControl {
        place,
        size: Some(size),
        rho: None,
    };
    let fillet = |size: f64, fraction: f64| FeatureSpec::Fillet {
        sets: vec![FilletSet {
            targets: vec![edge],
            size: 1.0,
            controls: vec![
                control(ControlPlace::Vertex { vertex: ends[0] }, 0.5),
                control(
                    ControlPlace::Along {
                        edge,
                        from: Some(ends[0]),
                        fraction,
                    },
                    size,
                ),
                control(ControlPlace::Vertex { vertex: ends[1] }, 0.5),
            ],
        }],
        size_kind: FilletSizeKind::Radius,
        propagate: true,
        propagates_over: PropagatesOver::BodyAsRounded,
        overflow: Overflow::ByConvexity,
        cross_section: FilletCrossSection::Circular,
        transition: FilletTransition::Straight,
    };
    let size = FeatureParameter::ControlSize { set: 0, control: 1 };
    let fraction = FeatureParameter::ControlFraction { set: 0, control: 1 };
    let drivers = |size_text: &str, fraction_text: &str| {
        let mut both = typed(size, size_text);
        both.extend(typed(fraction, fraction_text));
        both
    };
    let (rounded, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: fillet(1.5, 0.3),
            expressions: drivers("=h/10", "=w/h*25"),
        },
        quality: None,
    }));
    assert_eq!(rounded.features[2].status, FeatureStatus::Ok);
    assert_eq!(rounded.features[2].spec, fillet(1.0, 0.5));
    assert_eq!(rounded.features[2].drivers, drivers("h/10", "w/h*25"));

    let (changed, _) = part(ui.send(set_variables(vec![row("w", "20"), row("h", "20"), row("d", "25")])));
    assert!(changed.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert_eq!(changed.features[2].spec, fillet(2.0, 0.25));
    // The file keeps the drivers of the control under its set and its index.
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut opened = Ui::new();
    opened.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (read, _) = part(opened.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(read.features[2].status, FeatureStatus::Ok);
    assert_eq!(read.features[2].drivers, drivers("h/10", "w/h*25"));

    // A radius below 0: typed, and driven, the fillet fails at its regeneration with the same error.
    let name = changed.features[2].name;
    let (typed_below, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: name,
            spec: fillet(-1.0, 0.25),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error: typed_error } = &typed_below.features[2].status else {
        panic!(
            "a radius below 0 fails the fillet: {:?}",
            typed_below.features[2].status
        )
    };
    part(ui.send(set_variables(vec![
        row("w", "20"),
        row("h", "20"),
        row("d", "25"),
        row("r", "1 mm"),
    ])));
    let (driven, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: name,
            spec: fillet(1.0, 0.25),
            expressions: typed(size, "=r"),
        },
        quality: None,
    }));
    assert_eq!(driven.features[2].status, FeatureStatus::Ok);
    let (driven_below, _) = part(ui.send(set_variables(vec![
        row("w", "20"),
        row("h", "20"),
        row("d", "25"),
        row("r", "-1 mm"),
    ])));
    assert_eq!(driven_below.features[2].spec, fillet(-1.0, 0.25));
    assert_eq!(
        driven_below.features[2].status,
        FeatureStatus::Failed {
            error: typed_error.clone()
        }
    );
}

#[test]
fn a_file_with_a_bad_expression_or_a_table_with_an_error_is_refused() {
    let mut ui = Ui::new();
    driven_block(&mut ui);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let json: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    let refused = |json: &serde_json::Value| {
        let mut opened = Ui::new();
        opened.send(RequestBody::Hello {
            version: PROTOCOL_VERSION,
        });
        opened.refused(RequestBody::OpenPart {
            content: json.to_string(),
            quality: None,
        })
    };
    let mut bad = json.clone();
    bad["features"][1]["drivers"][0]["expression"] = serde_json::json!("h+");
    assert!(matches!(refused(&bad), RequestError::BadRequest { .. }));
    let mut cycle = json.clone();
    cycle["variables"][0]["expression"] = serde_json::json!("w");
    assert!(matches!(refused(&cycle), RequestError::BadRequest { .. }));
    // A driver of a number the feature lacks.
    let mut missing = json;
    missing["features"][1]["drivers"][0]["number"] = serde_json::json!({"type": "distance"});
    assert!(matches!(refused(&missing), RequestError::BadRequest { .. }));
}

#[test]
fn a_driven_sketch_that_does_not_solve_is_saved_and_opened_with_the_same_failure() {
    let mut ui = Ui::new();
    driven_block(&mut ui);
    // A diagonal shorter than the bottom: the values are set, the sketch fails when it solves.
    let (failed, _) = part(ui.send(set_variables(vec![row("w", "20"), row("h", "10"), row("d", "10")])));
    let FeatureStatus::Failed { error } = &failed.features[0].status else {
        panic!("the sketch fails: {:?}", failed.features[0].status)
    };
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut opened = Ui::new();
    opened.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (read, _) = part(opened.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(read.variables, failed.variables);
    let FeatureStatus::Failed { error: again } = &read.features[0].status else {
        panic!("the sketch fails again: {:?}", read.features[0].status)
    };
    assert_eq!(again.code, error.code);
    // Undoing the change brings the part back.
    let (back, views) = part(ui.send(RequestBody::Undo { quality: None }));
    assert!(back.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert_size(&views, [20.0, 15.0, 10.0]);
}

#[test]
fn evaluate_and_evaluate_variables_answer_with_the_values_and_the_errors_of_the_kernel() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    part(ui.send(set_variables(vec![row("a", "2")])));
    let mut evaluate = |text: &str, kind: NumberKindView| match ui.send(RequestBody::Evaluate {
        text: text.to_string(),
        kind,
    }) {
        ReplyBody::Evaluated { result, names_variable } => (result, names_variable),
        other => panic!("an evaluation: {other:?}"),
    };
    let value = |value: f64, quantity: QuantityView| EvaluationView::Value { value, quantity };
    // The value as the number stores it: millimetres, radians, the share, the count.
    assert_eq!(
        evaluate("=a*3", NumberKindView::Length),
        (value(6.0, QuantityView::Plain), true)
    );
    assert_eq!(
        evaluate("=2 cm", NumberKindView::Length),
        (value(20.0, QuantityView::Length), false)
    );
    assert_eq!(
        evaluate("90", NumberKindView::Angle),
        (value(std::f64::consts::FRAC_PI_2, QuantityView::Plain), false)
    );
    assert_eq!(
        evaluate("=25", NumberKindView::Percent),
        (value(0.25, QuantityView::Plain), false)
    );
    assert_eq!(
        evaluate("=a+1", NumberKindView::Count),
        (value(3.0, QuantityView::Plain), true)
    );
    let code = |(result, _): (EvaluationView, bool)| match result {
        EvaluationView::Error { error } => (error.code, error.numbers),
        EvaluationView::Value { .. } => panic!("an error"),
    };
    assert_eq!(
        code(evaluate("=a+b", NumberKindView::Length)),
        ("Expression.UnknownName".to_string(), vec![3.0, 1.0])
    );
    assert_eq!(
        code(evaluate("=a/4", NumberKindView::Count)),
        ("Expression.NotACount".to_string(), vec![0.5])
    );
    assert_eq!(
        code(evaluate("=2 mm", NumberKindView::Angle)),
        ("Expression.WrongQuantity.Length".to_string(), vec![])
    );
    // The table of the dialog: per row its value or its error, the expressions rewritten for the renames.
    let ReplyBody::VariablesEvaluated { rows, expressions } = ui.send(RequestBody::EvaluateVariables {
        variables: vec![row("u", "2"), row("y", "a+1"), row("z", "q")],
        renames: vec![["a".to_string(), "u".to_string()]],
    }) else {
        panic!("an evaluation of a table")
    };
    assert_eq!(expressions, ["2", "u+1", "q"]);
    assert_eq!(
        rows[..2],
        [value(2.0, QuantityView::Plain), value(3.0, QuantityView::Plain)]
    );
    let EvaluationView::Error { error } = &rows[2] else {
        panic!("an error")
    };
    assert_eq!(error.code, "Variable.Expression.UnknownName");
}

#[test]
fn an_edit_keeps_an_expression_that_names_a_variable_and_only_the_value_of_one_that_names_none() {
    let mut ui = Ui::new();
    let (block, _, region, _) = driven_block(&mut ui);
    let extrusion = block.features[1].name;
    let replace = |length: f64, expressions: Vec<DriverView>| RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: extrusion,
            spec: blind(vec![region], length),
            expressions,
        },
        quality: None,
    };
    let (constant, views) = part(ui.send(replace(1.0, typed(FeatureParameter::Extent, "=2*3"))));
    assert!(constant.features[1].drivers.is_empty());
    assert_size(&views, [20.0, 15.0, 6.0]);
    let (doubled, views) = part(ui.send(replace(1.0, typed(FeatureParameter::Extent, "=h*2"))));
    assert_eq!(doubled.features[1].drivers, typed(FeatureParameter::Extent, "h*2"));
    assert_size(&views, [20.0, 15.0, 20.0]);
    // A value typed as a number follows nothing.
    let (plain, views) = part(ui.send(replace(7.0, Vec::new())));
    assert!(plain.features[1].drivers.is_empty());
    assert_size(&views, [20.0, 15.0, 7.0]);
    // An error is refused with its number and its place in the text as typed.
    let RequestError::Expression { number, error } = ui.refused(replace(1.0, typed(FeatureParameter::Extent, "=h+")))
    else {
        panic!("an expression error")
    };
    assert_eq!(number, Some(FeatureParameter::Extent));
    assert_eq!(
        (error.code.as_str(), error.numbers.as_slice()),
        ("Expression.Syntax", &[3.0][..])
    );
    // A number the feature lacks is no request of the UI.
    assert!(matches!(
        ui.refused(replace(1.0, typed(FeatureParameter::Distance, "=h"))),
        RequestError::BadRequest { .. }
    ));
}

#[test]
fn a_change_of_the_table_is_one_step_of_the_history_and_waits_for_the_open_sketch() {
    let mut ui = Ui::new();
    let (block, _, _, _) = driven_block(&mut ui);
    let (lower, views) = part(ui.send(set_variables(vec![row("w", "20"), row("h", "4"), row("d", "25")])));
    assert_size(&views, [20.0, 15.0, 4.0]);
    let (back, views) = part(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(back.variables, block.variables);
    assert_size(&views, [20.0, 15.0, 10.0]);
    let (again, _) = part(ui.send(RequestBody::Redo { quality: None }));
    assert_eq!(again.variables, lower.variables);
    // A variable a number follows is not deleted.
    let RequestError::Refused { error } = ui.refused(set_variables(vec![row("w", "20"), row("d", "25")])) else {
        panic!("a refusal")
    };
    assert_eq!(error.code, "Variable.InUse");
    // A rename keeps what follows it.
    let (renamed, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::SetVariables {
            variables: vec![row("w", "20"), row("height", "4"), row("d", "25")],
            renames: vec![["h".to_string(), "height".to_string()]],
        },
        quality: None,
    }));
    assert_eq!(renamed.features[1].drivers, typed(FeatureParameter::Extent, "height"));
    // Neither do the dimensions of a sketch lose it, though no value changed: the sketch opens with the new name, and
    // closes with it.
    let sketch_feature = renamed.features[0].name;
    let named = |expressions: Vec<(NameId, Option<String>)>| -> Vec<String> {
        expressions
            .into_iter()
            .filter_map(|(_, expression)| expression)
            .collect()
    };
    let before = named(dimension_expressions(&mut ui, sketch_feature));
    part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::SetVariables {
            variables: vec![row("width", "20"), row("height", "4"), row("d", "25")],
            renames: vec![["w".to_string(), "width".to_string()]],
        },
        quality: None,
    }));
    let after: Vec<String> = before.iter().map(|e| e.replace('w', "width")).collect();
    assert_ne!(before, after);
    for _ in 0..2 {
        assert_eq!(named(dimension_expressions(&mut ui, sketch_feature)), after);
    }
    // While a sketch is open the table waits.
    sketch(ui.send(RequestBody::OpenSketch {
        feature: renamed.features[0].name,
        quality: None,
    }));
    assert!(matches!(
        ui.refused(set_variables(vec![
            row("width", "20"),
            row("height", "5"),
            row("d", "25")
        ])),
        RequestError::WrongState { .. }
    ));
}

/// Draws the line from `a` to `b` in a new sketch on Top and closes the sketch: the name of the line.
fn line_on_top(ui: &mut Ui, a: [f64; 2], b: [f64; 2]) -> NameId {
    let (sketched, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = sketched.features.last().expect("the sketch").name;
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [a[0], a[1], 0.0],
            },
            SketchOp::AddPoint {
                position: [b[0], b[1], 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: created(0),
                    end: created(1),
                },
                construction: false,
            },
        ],
    }));
    let (closed, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert!(closed.features.iter().all(|f| f.status == FeatureStatus::Ok));
    drawn.entities[0].name
}

#[test]
fn the_thickness_of_a_rib_follows_the_table_and_survives_the_file() {
    // A frame around the 20 × 10 rectangle on Top, a wall of 1 outside it, 10 high symmetric about Top, and a line
    // across it at y = 5 from wall to wall: the rib below the line, 20 × 5, as thick as t.
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    part(ui.send(set_variables(vec![row("t", "2")])));
    let frame = FeatureSpec::Extrude {
        profile: vec![region],
        extent: ExtrudeExtent::Symmetric { length: 10.0 },
        flip: false,
        start: ExtrudeStart::Sketch,
        draft: None,
        second_draft: None,
        direction: None,
        result: ProfileResult::Thin {
            operation: ToolOperation::NewBody,
            wall: ThinWallSpec::Front { thickness: 1.0 },
        },
    };
    let (framed, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: frame,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(framed.features[1].status, FeatureStatus::Ok);
    let body = views[0].bodies[0].name;
    let line = line_on_top(&mut ui, [0.0, 5.0], [20.0, 5.0]);
    let rib = |thickness: f64| FeatureSpec::Rib {
        profile: vec![line],
        wall: ThinWallSpec::Symmetric { thickness },
        flip: false,
        scope: vec![body],
    };
    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: rib(1.0),
            expressions: typed(FeatureParameter::Thickness, "=t"),
        },
        quality: None,
    }));
    assert_eq!(built.features[3].status, FeatureStatus::Ok);
    assert_eq!(built.features[3].drivers, typed(FeatureParameter::Thickness, "t"));
    assert_eq!(built.features[3].spec, rib(2.0));
    assert_eq!(views[0].bodies.len(), 1, "the rib is added to the frame");
    assert_size(&views, [22.0, 12.0, 10.0]);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let json: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    assert_eq!(
        json["features"][3]["spec"]["wall"],
        serde_json::json!({"type": "symmetric", "thickness": 2.0})
    );
    assert_eq!(json["features"][3]["spec"]["flip"], false);
    assert_eq!(
        json["features"][3]["drivers"],
        serde_json::json!([{"number": {"type": "thickness"}, "expression": "t"}])
    );
    let mut opened = Ui::new();
    opened.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (read, _) = part(opened.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(read.features[3].status, FeatureStatus::Ok);
    assert_eq!(read.features[3].drivers, built.features[3].drivers);
    assert!(matches!(
        read.features[3].spec,
        FeatureSpec::Rib {
            wall: ThinWallSpec::Symmetric { thickness },
            flip: false,
            ..
        } if thickness == 2.0
    ));
}
