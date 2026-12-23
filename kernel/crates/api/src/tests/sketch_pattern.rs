//! The patterns of the sketcher through the session: previewed, made, changed, edited on a seed and on an instance, taken
//! back by undo, refused, saved and opened.

use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_protocol::feature::InstanceIndex;
use pm_protocol::sketch::SketchChamferSpec;
use pm_protocol::sketch_pattern::{
    SketchAngularStepSpec, SketchDirectionSpec, SketchLinearStepSpec, SketchPatternLayoutView, SketchPatternSpec,
    SketchPatternView, SketchSpacing, SketchTurnSpec,
};

use super::*;

/// A direction with a new step of `distance`, along `along` or horizontal.
fn direction(along: Option<NameId>, distance: f64, count: u32) -> SketchDirectionSpec {
    SketchDirectionSpec {
        step: SketchLinearStepSpec::New {
            along: along.map(|name| SketchRef::Name { name }),
            reverse: false,
            distance,
        },
        spacing: SketchSpacing::Step,
        count,
    }
}

/// A direction with the step the pattern has.
fn kept(count: u32) -> SketchPatternSpec {
    SketchPatternSpec::Linear {
        first: SketchDirectionSpec {
            step: SketchLinearStepSpec::Kept,
            spacing: SketchSpacing::Step,
            count,
        },
        second: None,
    }
}

fn index(first: u32, second: u32) -> InstanceIndex {
    InstanceIndex { first, second }
}

fn by_name(name: NameId) -> SketchRef {
    SketchRef::Name { name }
}

/// The operation that repeats `seeds`.
fn repeat(seeds: &[NameId], layout: SketchPatternSpec) -> SketchOp {
    SketchOp::AddPattern {
        seeds: seeds.iter().map(|&name| by_name(name)).collect(),
        layout,
        skipped: Vec::new(),
    }
}

/// The operation that changes the only pattern of the view.
fn change(view: &SketchView, layout: SketchPatternSpec, skipped: &[InstanceIndex]) -> SketchOp {
    let pattern = &view.patterns[0];
    SketchOp::SetPattern {
        pattern: by_name(pattern.name),
        seeds: pattern.seeds.iter().map(|&name| by_name(name)).collect(),
        layout,
        skipped: skipped.to_vec(),
    }
}

/// The operations of a line from (30, 2) to (35, 7).
fn slanted_line() -> Vec<SketchOp> {
    let at = |x: f64, y: f64| SketchOp::AddPoint { position: [x, y, 0.0] };
    let line = SketchOp::AddEntity {
        geometry: EntitySpec::Line {
            start: created(0),
            end: created(1),
        },
        construction: false,
    };
    vec![at(30.0, 2.0), at(35.0, 7.0), line]
}

/// The name of the entity that repeats `seed` in the instance (`k`, 1).
fn instance(view: &SketchView, seed: NameId, k: u32) -> Option<NameId> {
    view.entities
        .iter()
        .find(|e| e.instance.is_some_and(|i| i.of == seed && i.index == index(k, 1)))
        .map(|e| e.name)
}

/// The first of the two ends of a line.
fn start_of(view: &SketchView, line: NameId) -> Vec3 {
    let entity = view.entities.iter().find(|e| e.name == line).expect("the line");
    let EntitySpec::Line { start, .. } = entity.geometry else {
        panic!("a line, got {:?}", entity.geometry);
    };
    let point = view.points.iter().find(|p| p.name == start).expect("its start");
    Vec3::from(point.position)
}

/// Applies the operation and returns the view.
fn apply(ui: &mut Ui, op: SketchOp) -> SketchView {
    sketch(ui.send(RequestBody::EditSketch { ops: vec![op] })).0
}

#[test]
fn a_line_is_repeated_along_an_edge_of_the_model_as_previewed_changed_saved_and_opened() {
    let mut ui = Ui::new();
    let (opened, end) = sketch_beside_a_block(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: slanted_line() }));
    let seed = drawn.created[2][0];
    let layout = SketchPatternSpec::Linear {
        first: direction(Some(end.edges[0].edge), 8.0, 4),
        second: None,
    };
    let (preview, _) = sketch(ui.send(RequestBody::PreviewSketch {
        ops: vec![repeat(&[seed], layout)],
    }));
    let made = apply(&mut ui, repeat(&[seed], layout));
    let (pattern, before) = (&made.patterns[0], &preview.patterns[0]);
    assert_eq!(pattern.instances.len(), 3);
    assert_eq!((pattern.seeds.clone(), pattern.skipped.len()), (vec![seed], 0));
    let places = |view: &SketchPatternView| view.instances.iter().map(|i| i.position).collect::<Vec<_>>();
    assert_eq!(places(pattern), places(before));
    assert!(
        preview.previewed.contains(&before.name),
        "the pattern is no object of the sketch yet"
    );
    let SketchPatternLayoutView::Linear { first, second: None } = pattern.layout else {
        panic!("one direction");
    };
    // The pattern, its step with the end of it, the direction along the edge and the length.
    let created = &made.created[0];
    assert_eq!(
        (created[0], created[1], created.len()),
        (pattern.name, first.step.entity, 5)
    );
    assert_eq!(first.step.dimension, Some(created[4]));
    let marker = Vec3::from(pattern.instances[1].position);
    let third = instance(&made, seed, 3).expect("the third");
    assert!(start_of(&made, third).coincides(marker, LINEAR_RESOLUTION));
    assert!((marker.dist(Vec3::new(30.0, 2.0, 0.0)) - 16.0).abs() < LINEAR_RESOLUTION);
    // More, one of them skipped; undone and done again.
    let more = apply(&mut ui, change(&made, kept(6), &[index(2, 1)]));
    assert_eq!(
        (more.patterns[0].instances.len(), more.patterns[0].skipped.clone()),
        (5, vec![index(2, 1)])
    );
    assert_eq!(
        (instance(&more, seed, 2), instance(&more, seed, 3)),
        (None, Some(third))
    );
    let (undone, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert_eq!((&undone.entities, &undone.patterns), (&made.entities, &made.patterns));
    let (redone, _) = sketch(ui.send(RequestBody::RedoSketch));
    assert_eq!((&redone.entities, &redone.patterns), (&more.entities, &more.patterns));
    // Saved and opened, the instances are there, and an edit of the seed still reaches them.
    let feature = opened.feature;
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file");
    };
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features[2].status, FeatureStatus::Ok);
    let (again, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let counts = |view: &SketchView| (view.points.len(), view.entities.len(), view.constraints.len());
    assert_eq!(counts(&again), counts(&more));
    assert_eq!(again.patterns[0].skipped, more.patterns[0].skipped);
    let seed = again.patterns[0].seeds[0];
    let split = SketchOp::Split {
        entity: by_name(seed),
        at: SplitPlaceSpec::Nearest {
            position: [32.5, 4.5, 0.0],
        },
    };
    let split = apply(&mut ui, split);
    assert_eq!(split.patterns[0].seeds.len(), 2);
    let repeated = split.entities.iter().filter(|e| e.instance.is_some()).count();
    assert_eq!(repeated, 2 * 4, "two pieces in four instances");
}

/// The operations of two lines from (0, 30) over the corner (10, 30) to (10, 40), then of the user's line across the
/// first of them two instances 20 further, and of one above the second of them there.
fn corner_and_cutters() -> Vec<SketchOp> {
    let at = |x: f64, y: f64| SketchOp::AddPoint { position: [x, y, 0.0] };
    let line = |a: u32, b: u32| SketchOp::AddEntity {
        geometry: EntitySpec::Line {
            start: created(a),
            end: created(b),
        },
        construction: false,
    };
    vec![
        at(0.0, 30.0),
        at(10.0, 30.0),
        at(10.0, 40.0),
        line(0, 1),
        line(1, 2),
        at(45.0, 25.0),
        at(45.0, 35.0),
        line(5, 6),
        at(40.0, 50.0),
        at(60.0, 50.0),
        line(8, 9),
    ]
}

#[test]
fn every_edit_of_an_instance_leaves_the_others_and_is_undone_whole() {
    let mut ui = Ui::new();
    let feature = rectangle_on_top(&mut ui).1.feature;
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: corner_and_cutters(),
    }));
    let [flat, upright, roof] = [3, 4, 10].map(|op: usize| drawn.created[op][0]);
    let layout = SketchPatternSpec::Linear {
        first: direction(None, 20.0, 4),
        second: None,
    };
    let made = apply(&mut ui, repeat(&[flat, upright], layout));
    let [third, wall] = [flat, upright].map(|seed| instance(&made, seed, 3).expect("the third"));
    let ends = |line: NameId| match made.entities.iter().find(|e| e.name == line).expect("it").geometry {
        EntitySpec::Line { start, end } => [start, end],
        ref other => panic!("a line, got {other:?}"),
    };
    let ([tail, corner], [_, tip]) = (ends(third), ends(wall));
    let nearest = |x: f64, y: f64| SplitPlaceSpec::Nearest { position: [x, y, 0.0] };
    // Six entities of instances; a cut or an extension takes one of them over, an edit of the corner both.
    let edits = [
        (
            SketchOp::Trim {
                entity: by_name(third),
                pick: [42.0, 30.0, 0.0],
            },
            5,
        ),
        (
            SketchOp::Split {
                entity: by_name(third),
                at: nearest(47.0, 30.0),
            },
            5,
        ),
        (
            SketchOp::Extend {
                entity: by_name(wall),
                end: by_name(tip),
                target: by_name(roof),
            },
            5,
        ),
        (
            SketchOp::Fillet {
                corner: by_name(corner),
                radius: 2.0,
            },
            4,
        ),
        (
            SketchOp::Chamfer {
                corner: by_name(corner),
                first: by_name(third),
                size: SketchChamferSpec::Equal { distance: 2.0 },
            },
            4,
        ),
        // What is deleted of an instance skips it.
        (SketchOp::RemoveEntity { entity: by_name(third) }, 4),
        (SketchOp::RemovePoint { point: by_name(tip) }, 4),
        // What only holds an instance leaves it one.
        (
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::HorizontalLine { line: by_name(third) },
            },
            6,
        ),
        (
            SketchOp::MergePoints {
                keep: by_name(tail),
                remove: by_name(drawn.created[5][0]),
            },
            6,
        ),
    ];
    for (op, left) in edits {
        let what = format!("{op:?}");
        let after = apply(&mut ui, op);
        let repeated = after.entities.iter().filter(|e| e.instance.is_some()).count();
        assert_eq!(repeated, left, "{what}");
        assert_eq!(after.patterns.len(), 1, "{what}");
        for (seed, k) in [(flat, 2), (flat, 4), (upright, 2), (upright, 4)] {
            let (before, now) = (instance(&made, seed, k), instance(&after, seed, k));
            assert_eq!(before, now, "{what}: the instance {k} keeps its name");
            let place = |view: &SketchView, line: Option<NameId>| start_of(view, line.expect("the instance"));
            assert!(
                place(&made, before).coincides(place(&after, now), LINEAR_RESOLUTION),
                "{what}: the instance {k} stays"
            );
        }
        let (undone, _) = sketch(ui.send(RequestBody::UndoSketch));
        assert_eq!(
            (&undone.points, &undone.entities, &undone.constraints, &undone.patterns),
            (&made.points, &made.entities, &made.constraints, &made.patterns),
            "{what}"
        );
    }
    // An extension that meets nothing is refused and leaves the instance as it was.
    let refused = ui.refused(RequestBody::EditSketch {
        ops: vec![SketchOp::Extend {
            entity: by_name(third),
            end: by_name(tail),
            target: by_name(roof),
        }],
    });
    assert!(matches!(refused, RequestError::Sketch { .. }), "{refused:?}");
    let (still, _) = sketch(ui.send(RequestBody::EndSketchPreview));
    assert_eq!(still.entities, made.entities);
    // The pattern removed, the seeds stay.
    let without = apply(
        &mut ui,
        SketchOp::RemovePattern {
            pattern: by_name(made.patterns[0].name),
        },
    );
    assert_eq!(without.patterns.len(), 0);
    assert_eq!(
        (&without.entities, &without.constraints),
        (&drawn.entities, &drawn.constraints)
    );
}

#[test]
fn a_file_that_names_two_objects_of_a_sketch_alike_is_refused() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: slanted_line() }));
    let layout = SketchPatternSpec::Linear {
        first: direction(Some(end.edges[0].edge), 8.0, 4),
        second: None,
    };
    apply(&mut ui, repeat(&[drawn.created[2][0]], layout));
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file");
    };
    let mut json: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    let sketch = &mut json["features"][2]["content"]["sketch"];
    let first = sketch["entities"][0]["name"].clone();
    assert!(first.is_number(), "an entity has the index of its name, got {sketch}");
    sketch["patterns"][0]["name"] = first;
    let refused = ui.refused(RequestBody::OpenPart {
        content: json.to_string(),
        quality: None,
    });
    assert!(
        format!("{refused:?}").contains("occurs twice in its sketch"),
        "{refused:?}"
    );
}

#[test]
fn a_ring_about_a_point_of_the_model_is_made_and_turned_into_a_range() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: slanted_line() }));
    let seed = drawn.created[2][0];
    let corner = by_name(end.vertices[0].vertex);
    let about = |count, turn| SketchPatternSpec::Circular {
        center: corner,
        count,
        turn,
    };
    let ring = apply(&mut ui, repeat(&[seed], about(5, None)));
    let SketchPatternLayoutView::Circular {
        center,
        count: 5,
        turn: None,
    } = ring.patterns[0].layout
    else {
        panic!("a full turn, got {:?}", ring.patterns[0].layout);
    };
    let at = |view: &SketchView, name: NameId| {
        let point = view.points.iter().find(|p| p.name == name).expect("the point");
        assert!(
            point.derivation.is_some(),
            "the corner is taken in as reference geometry"
        );
        Vec3::from(point.position)
    };
    let radius = start_of(&ring, seed).dist(at(&ring, center));
    for k in 2..=5 {
        let copy = instance(&ring, seed, k).expect("an instance");
        assert!((start_of(&ring, copy).dist(at(&ring, center)) - radius).abs() < LINEAR_RESOLUTION);
    }
    let turn = SketchTurnSpec {
        step: SketchAngularStepSpec::New {
            reverse: true,
            angle: 1.0,
        },
        spacing: SketchSpacing::Whole,
    };
    let center = by_name(center);
    let range = SketchPatternSpec::Circular {
        center,
        count: 3,
        turn: Some(turn),
    };
    let range = apply(&mut ui, change(&ring, range, &[]));
    let last = start_of(&range, instance(&range, seed, 3).expect("the last"));
    let chord = 2.0 * radius * pm_numerics::sin_cos(0.5).0;
    assert!((last.dist(start_of(&range, seed)) - chord).abs() < LINEAR_RESOLUTION);
}

#[test]
fn what_cannot_be_repeated_is_refused_with_its_code() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: slanted_line() }));
    let seed = drawn.created[2][0];
    let row = |count| SketchPatternSpec::Linear {
        first: direction(None, 8.0, count),
        second: None,
    };
    let code = |error: RequestError| match error {
        RequestError::Sketch { error } => (error.code, error.numbers, error.objects),
        other => panic!("an error of the sketch, got {other:?}"),
    };
    let mut refused = |op: SketchOp| ui.refused(RequestBody::EditSketch { ops: vec![op] });
    let edge = end.edges[0].edge;
    assert_eq!(
        code(refused(repeat(&[seed, edge], row(3)))),
        ("Sketch.SourceOutside".to_string(), vec![], vec![edge])
    );
    assert_eq!(
        code(refused(repeat(&[seed], row(2000)))),
        ("Sketch.InstanceCount".to_string(), vec![2000.0, 1000.0], vec![])
    );
    let skip = |skipped| SketchOp::AddPattern {
        seeds: vec![by_name(seed)],
        layout: row(3),
        skipped: vec![skipped],
    };
    assert_eq!(code(refused(skip(index(1, 1)))).0, "Sketch.SkipSeed");
    // What only the application can get wrong.
    for op in [
        repeat(&[], row(3)),
        repeat(&[seed], kept(3)),
        skip(index(0, 1)),
        repeat(
            &[seed],
            SketchPatternSpec::Linear {
                first: direction(None, f64::NAN, 3),
                second: None,
            },
        ),
    ] {
        let refused = refused(op);
        assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    }
    let made = apply(&mut ui, repeat(&[seed], row(3)));
    let second = instance(&made, seed, 2).expect("the second");
    let mut refused = |op: SketchOp| code(ui.refused(RequestBody::EditSketch { ops: vec![op] }));
    let SketchPatternLayoutView::Linear { first, .. } = made.patterns[0].layout else {
        panic!("a row");
    };
    let split = |entity| SketchOp::Split {
        entity: by_name(entity),
        at: SplitPlaceSpec::Nearest {
            position: [34.0, 2.0, 0.0],
        },
    };
    let (step, _, of) = refused(split(first.step.entity));
    assert_eq!((step.as_str(), of), ("Sketch.StepOfPattern", vec![first.step.entity]));
    let raise = SketchOp::ConvertSpline {
        entity: by_name(second),
    };
    let (follows, _, of) = refused(raise);
    assert_eq!((follows.as_str(), of), ("Sketch.FollowsSeed", vec![second]));
    let itself = SketchOp::SetPattern {
        pattern: by_name(made.patterns[0].name),
        seeds: vec![by_name(second)],
        layout: kept(3),
        skipped: Vec::new(),
    };
    assert_eq!(refused(itself).0, "Sketch.PatternOfItself");
}
