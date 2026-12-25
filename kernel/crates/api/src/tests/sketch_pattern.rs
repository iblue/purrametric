//! The patterns of the sketcher through the session: previewed, made, changed, edited on a seed and on an instance,
//! taken back by undo, refused, saved and opened.

use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_protocol::feature::InstanceIndex;
use pm_protocol::sketch::SketchChamferSpec;
use pm_protocol::sketch_pattern::{
    SketchAngularStepSpec, SketchCurveSpacing, SketchDirectionSpec, SketchLinearStepSpec, SketchPatternExpressions,
    SketchPatternLayoutView, SketchPatternSpec, SketchPatternView, SketchSpacing, SketchTurnSpec,
};

use pm_protocol::variables::VariableView;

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
        expressions: Default::default(),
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
        expressions: Default::default(),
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

/// The ends of a line.
fn ends_of(view: &SketchView, line: NameId) -> [Vec3; 2] {
    let entity = view.entities.iter().find(|e| e.name == line).expect("the line");
    let EntitySpec::Line { start, end } = entity.geometry else {
        panic!("a line, got {:?}", entity.geometry);
    };
    let place = |name: NameId| view.points.iter().find(|p| p.name == name).expect("an end").position;
    [start, end].map(|end| Vec3::from(place(end)))
}

/// The places of the markers of the first pattern.
fn places(view: &SketchView) -> Vec<[f64; 3]> {
    view.patterns[0].instances.iter().map(|i| i.position).collect()
}

/// The first of the two ends of a line.
fn start_of(view: &SketchView, line: NameId) -> Vec3 {
    ends_of(view, line)[0]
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
fn a_dissolved_pattern_leaves_its_instances_in_one_step_with_what_stands_on_them() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let (view, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = view.features[0].name;
    ui.send(RequestBody::OpenSketch { feature, quality: None });
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: rectangle(20.0, 10.0),
    }));
    let sides: Vec<NameId> = drawn.created[4..8].iter().map(|names| names[0]).collect();
    let layout = SketchPatternSpec::Linear {
        first: direction(None, 30.0, 3),
        second: None,
    };
    let made = apply(&mut ui, repeat(&sides, layout));
    // The region of an instance, which an extrusion takes.
    assert_eq!(made.regions.len(), 3);
    let mut of_instances = made
        .regions
        .iter()
        .filter(|region| region.name != drawn.regions[0].name);
    let region = of_instances.next().expect("the rectangle of an instance").name;
    ui.send(RequestBody::FinishSketch { quality: None });
    let (_, before) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 5.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    ui.send(RequestBody::OpenSketch { feature, quality: None });
    let dissolve = SketchOp::DissolvePattern {
        pattern: by_name(made.patterns[0].name),
    };
    let after = apply(&mut ui, dissolve);
    assert_eq!(after.patterns.len(), 0);
    assert!(after.entities.iter().all(|e| e.instance.is_none()));
    // The step went, every other entity is where it was, with its name.
    assert_eq!(after.entities.len() + 1, made.entities.len());
    for line in &after.entities {
        for (was, is) in ends_of(&made, line.name).into_iter().zip(ends_of(&after, line.name)) {
            assert!(was.coincides(is, LINEAR_RESOLUTION));
        }
    }
    // Two horizontal and two vertical lines in each of the two instances.
    assert_eq!(after.created[0].len(), 8);
    let (undone, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert_eq!(
        (&undone.points, &undone.entities, &undone.constraints, &undone.patterns),
        (&made.points, &made.entities, &made.constraints, &made.patterns)
    );
    let (redone, _) = sketch(ui.send(RequestBody::RedoSketch));
    assert_eq!(
        (&redone.entities, &redone.constraints),
        (&after.entities, &after.constraints)
    );
    // The extrusion of the instance is the same, also after the file.
    let (finished, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert!(finished.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let faces = |views: &[ModelView]| views[0].bodies.iter().map(|b| b.faces.len()).collect::<Vec<_>>();
    assert_eq!(faces(&views), faces(&before));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file");
    };
    let (reopened, views) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert_eq!(faces(&views), faces(&before));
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

/// The 3D sketch after a block of 20 × 10 × 10, and the upright edges of the block.
fn spatial_sketch_beside_a_block(ui: &mut Ui) -> (SketchView, Vec<NameId>) {
    let (_, _, views) = block(ui, 10.0);
    ui.send(RequestBody::EndPreview);
    let mut upright: Vec<NameId> = Vec::new();
    for edge in views[0].faces.iter().flat_map(|face| face.edges.iter()) {
        // Halfway up only the middles of the upright ones lie.
        if (edge.middle[2] - 5.0).abs() < LINEAR_RESOLUTION && !upright.contains(&edge.edge) {
            upright.push(edge.edge);
        }
    }
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::SpatialSketch,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: inserted.features[2].name,
        quality: None,
    }));
    (opened, upright)
}

#[test]
fn a_ring_about_an_edge_of_the_model_in_a_3d_sketch_is_previewed_made_changed_saved_and_opened() {
    let mut ui = Ui::new();
    let (opened, upright) = spatial_sketch_beside_a_block(&mut ui);
    assert_eq!(upright.len(), 4);
    let mut drawing = slanted_line();
    drawing[1] = SketchOp::AddPoint {
        position: [35.0, 7.0, 4.0],
    };
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: drawing }));
    let seed = drawn.created[2][0];
    let about = |axis: NameId, count, turn| SketchPatternSpec::CircularAboutLine {
        axis: by_name(axis),
        count,
        turn,
    };
    let ring = repeat(&[seed], about(upright[0], 4, None));
    let (preview, _) = sketch(ui.send(RequestBody::PreviewSketch {
        ops: vec![ring.clone()],
    }));
    let made = apply(&mut ui, ring);
    assert_eq!(places(&made), places(&preview));
    let SketchPatternLayoutView::CircularAboutLine {
        axis,
        count: 4,
        turn: None,
    } = made.patterns[0].layout
    else {
        panic!("a full turn about a line, got {:?}", made.patterns[0].layout);
    };
    // The edge is taken along as reference geometry; across from the seed lies the third of four.
    let line = made.entities.iter().find(|e| e.name == axis).expect("the axis");
    assert!(line.derivation.is_some());
    let foot = ends_of(&made, axis)[0];
    let across = |view: &SketchView, k: u32| {
        let copy = instance(view, seed, k).expect("an instance");
        [seed, copy].map(|line| {
            let way = start_of(view, line) - foot;
            Vec3::new(way.x, way.y, 0.0)
        })
    };
    let [from, to] = across(&made, 3);
    assert!((from + to).length() < LINEAR_RESOLUTION, "{from:?} and {to:?}");
    // An angle over the whole range, right-handed about the way of the edge.
    let turn = |step| {
        Some(SketchTurnSpec {
            step,
            spacing: SketchSpacing::Whole,
        })
    };
    let quarter = SketchAngularStepSpec::New {
        reverse: false,
        angle: std::f64::consts::FRAC_PI_2,
    };
    let range = apply(&mut ui, change(&made, about(axis, 3, turn(quarter)), &[]));
    let [from, to] = across(&range, 3);
    let [a, b] = ends_of(&range, axis);
    let way = (b - a).normalized().expect("a direction");
    assert!(
        way.cross(from).dist(to) < LINEAR_RESOLUTION,
        "{from:?} turned to {to:?}"
    );
    // The step it has stays with another number and only with the same axis.
    let more = apply(
        &mut ui,
        change(
            &range,
            about(axis, 5, turn(SketchAngularStepSpec::Kept)),
            &[index(2, 1)],
        ),
    );
    assert_eq!(
        (more.patterns[0].instances.len(), more.patterns[0].skipped.clone()),
        (4, vec![index(2, 1)])
    );
    let other = change(&more, about(upright[1], 5, turn(SketchAngularStepSpec::Kept)), &[]);
    let refused = ui.refused(RequestBody::EditSketch { ops: vec![other] });
    assert!(
        matches!(refused, RequestError::Sketch { ref error } if error.code == "Sketch.WrongEntityKind"),
        "{refused:?}"
    );
    let (undone, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert_eq!((&undone.entities, &undone.patterns), (&range.entities, &range.patterns));
    // Saved and opened, everything lies where it lay.
    let feature = opened.feature;
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file");
    };
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features[2].status, FeatureStatus::Ok);
    let (again, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    assert_eq!(places(&again), places(&range));
    assert!(matches!(
        again.patterns[0].layout,
        SketchPatternLayoutView::CircularAboutLine {
            count: 3,
            turn: Some(_),
            ..
        }
    ));
}

#[test]
fn a_pattern_lies_about_a_point_in_a_plane_and_about_a_line_in_space() {
    let mut ui = Ui::new();
    let (_, upright) = spatial_sketch_beside_a_block(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: slanted_line() }));
    let (seed, point) = (drawn.created[2][0], drawn.created[0][0]);
    let code = |error: RequestError| match error {
        RequestError::Sketch { error } => error.code,
        other => panic!("an error of the sketch, got {other:?}"),
    };
    let center = SketchPatternSpec::Circular {
        center: by_name(point),
        count: 3,
        turn: None,
    };
    let refused = ui.refused(RequestBody::EditSketch {
        ops: vec![repeat(&[seed], center)],
    });
    assert_eq!(code(refused), "Sketch.PlanarOnly");
    let about = |axis| SketchPatternSpec::CircularAboutLine {
        axis: by_name(axis),
        count: 3,
        turn: None,
    };
    apply(&mut ui, repeat(&[seed], about(upright[0])));
    let mut ui = Ui::new();
    sketch_beside_a_block(&mut ui);
    let mut drawing = slanted_line();
    drawing.extend([
        SketchOp::AddPoint {
            position: [0.0, 30.0, 0.0],
        },
        SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: created(0),
                end: created(3),
            },
            construction: true,
        },
    ]);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: drawing }));
    let (seed, line) = (drawn.created[2][0], drawn.created[4][0]);
    let refused = ui.refused(RequestBody::EditSketch {
        ops: vec![repeat(&[seed], about(line))],
    });
    assert_eq!(code(refused), "Sketch.SpatialOnly");
}

#[test]
fn a_pattern_along_an_edge_of_the_model_is_previewed_made_changed_saved_and_opened() {
    let mut ui = Ui::new();
    let (opened, upright) = spatial_sketch_beside_a_block(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: slanted_line() }));
    let seed = drawn.created[2][0];
    let along = |path: NameId, count, spacing, reverse| SketchPatternSpec::AlongCurve {
        path: by_name(path),
        count,
        spacing,
        reverse,
        turned: true,
    };
    let add = repeat(&[seed], along(upright[0], 3, SketchCurveSpacing::Even, false));
    let (preview, _) = sketch(ui.send(RequestBody::PreviewSketch { ops: vec![add.clone()] }));
    let made = apply(&mut ui, add);
    assert_eq!(places(&preview), places(&made));
    let layout = made.patterns[0].layout;
    let SketchPatternLayoutView::AlongCurve { path, .. } = layout else {
        panic!("a pattern along a curve, got {layout:?}");
    };
    // The edge is taken along as reference geometry; the last of three lies its whole way on.
    let line = made.entities.iter().find(|e| e.name == path).expect("the curve");
    assert!(line.derivation.is_some());
    let [from, to] = ends_of(&made, path);
    let shifted = |view: &SketchView, k: u32| {
        let copy = instance(view, seed, k).expect("an instance");
        start_of(view, copy) - start_of(view, seed)
    };
    assert!(shifted(&made, 3).coincides(to - from, LINEAR_RESOLUTION));
    // By a distance from its other end.
    let distance = SketchCurveSpacing::Distance { distance: 1.5 };
    let changed = apply(&mut ui, change(&made, along(path, 5, distance, true), &[index(2, 1)]));
    assert_eq!(
        changed.patterns[0].layout,
        SketchPatternLayoutView::AlongCurve {
            path,
            count: 5,
            spacing: distance,
            reverse: true,
            turned: true,
        }
    );
    let back = (from - to).normalized().expect("a direction");
    assert!(shifted(&changed, 5).coincides(back * 6.0, LINEAR_RESOLUTION));
    assert_eq!(instance(&changed, seed, 2), None);
    let (undone, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert_eq!((&undone.entities, &undone.patterns), (&made.entities, &made.patterns));
    sketch(ui.send(RequestBody::RedoSketch));
    // Saved and opened, everything lies where it lay, and the file is written the same again.
    let feature = opened.feature;
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file");
    };
    let (reopened, _) = part(ui.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert_eq!(reopened.features[2].status, FeatureStatus::Ok);
    let ReplyBody::PartFile { content: again } = ui.send(RequestBody::SavePart) else {
        panic!("a file");
    };
    assert_eq!(content, again);
    let (view, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    assert_eq!(places(&view), places(&changed));
    assert_eq!(view.patterns[0].layout, changed.patterns[0].layout);
}

#[test]
fn a_distance_along_a_curve_follows_the_table() {
    let mut ui = Ui::new();
    let (feature, seed, made) = driven_row(&mut ui);
    // Along the seed of the row itself.
    let along = |spacing| SketchPatternSpec::AlongCurve {
        path: by_name(seed),
        count: 3,
        spacing,
        reverse: false,
        turned: false,
    };
    let by = |text: &str| SketchPatternExpressions {
        first: None,
        second: None,
        distance: Some(text.to_string()),
    };
    let distance = SketchCurveSpacing::Distance { distance: 1.0 };
    let row = named_pattern(&made);
    let mut refused = |op: SketchOp| ui.refused(RequestBody::EditSketch { ops: vec![op] });
    for text in ["=-n", "=n-4"] {
        let error = refused(following(repeat(&[seed], along(distance)), by(text)));
        assert!(
            matches!(error, RequestError::Sketch { ref error } if error.code == "Sketch.OutOfRange.Positive"),
            "{text}: {error:?}"
        );
    }
    let evenly = refused(following(repeat(&[seed], along(SketchCurveSpacing::Even)), by("=n")));
    assert!(matches!(evenly, RequestError::BadRequest { .. }), "{evenly:?}");
    let made = apply(&mut ui, following(repeat(&[seed], along(distance)), by("=n/2")));
    let curved = |view: &SketchView| {
        let pattern = view
            .patterns
            .iter()
            .find(|p| p.name != row)
            .expect("the pattern along the curve");
        let SketchPatternLayoutView::AlongCurve {
            spacing: SketchCurveSpacing::Distance { distance },
            ..
        } = pattern.layout
        else {
            panic!("a distance, got {:?}", pattern.layout);
        };
        let far = Vec3::from(pattern.instances[1].position) - start_of(view, seed);
        assert!((far.length() - 2.0 * distance).abs() < LINEAR_RESOLUTION, "{far:?}");
        (distance, pattern.expressions.distance.clone())
    };
    assert_eq!(curved(&made), (2.0, Some("n/2".to_string())));
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    part(ui.send(variable("n", "5", &[])));
    assert_eq!(curved(&looked_at(&mut ui, feature)), (2.5, Some("n/2".to_string())));
    part(ui.send(variable("k", "6", &[["n", "k"]])));
    assert_eq!(curved(&looked_at(&mut ui, feature)), (3.0, Some("k/2".to_string())));
}

/// The name of the only pattern.
fn named_pattern(view: &SketchView) -> NameId {
    let [pattern] = &view.patterns[..] else {
        panic!("one pattern, got {:?}", view.patterns);
    };
    pattern.name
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
        expressions: Default::default(),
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
        expressions: Default::default(),
        skipped: Vec::new(),
    };
    assert_eq!(refused(itself).0, "Sketch.PatternOfItself");
}

/// The request that gives the part the table of the one variable `name = expression`, renamed as `renames` say.
fn variable(name: &str, expression: &str, renames: &[[&str; 2]]) -> RequestBody {
    RequestBody::Edit {
        edit: FeatureEdit::SetVariables {
            variables: vec![VariableView {
                name: name.to_string(),
                expression: expression.to_string(),
            }],
            renames: renames.iter().map(|pair| pair.map(str::to_string)).collect(),
        },
        quality: None,
    }
}

/// The number of instances of the only pattern of the view, a row, and the expression it follows.
fn count_of(view: &SketchView) -> (u32, Option<&str>) {
    let pattern = &view.patterns[0];
    let SketchPatternLayoutView::Linear { first, .. } = pattern.layout else {
        panic!("a row, got {:?}", pattern.layout);
    };
    (first.count, pattern.expressions.first.as_deref())
}

/// A sketch on Top of a part with the variable `n = 4`: a line repeated `n` times along a row, and a dimension to the
/// start of the fourth. Returns the feature, the line and the sketch.
fn driven_row(ui: &mut Ui) -> (NameId, NameId, SketchView) {
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    part(ui.send(variable("n", "4", &[])));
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
    let feature = sketched.features[0].name;
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: slanted_line() }));
    let seed = drawn.created[2][0];
    let made = apply(ui, follow(repeat(&[seed], row_of(1)), Some("=n"), None));
    let fourth = instance(&made, seed, 4).expect("the fourth");
    let start = start_name(&made, fourth);
    let made = apply(
        ui,
        SketchOp::AddConstraint {
            constraint: ConstraintSpec::PointPointDistance {
                a: by_name(opened.origin),
                b: by_name(start),
                value: start_of(&made, fourth).dist(Vec3::ZERO),
            },
        },
    );
    (feature, seed, made)
}

/// A row of so many instances, 8 mm from one to the next.
fn row_of(count: u32) -> SketchPatternSpec {
    SketchPatternSpec::Linear {
        first: direction(None, 8.0, count),
        second: None,
    }
}

/// The operation with these expressions for the numbers of the pattern.
fn follow(op: SketchOp, first: Option<&str>, second: Option<&str>) -> SketchOp {
    following(
        op,
        SketchPatternExpressions {
            first: first.map(str::to_string),
            second: second.map(str::to_string),
            distance: None,
        },
    )
}

/// The operation with these expressions for the numbers of the pattern.
fn following(op: SketchOp, given: SketchPatternExpressions) -> SketchOp {
    match op {
        SketchOp::AddPattern {
            seeds, layout, skipped, ..
        } => SketchOp::AddPattern {
            seeds,
            layout,
            expressions: given,
            skipped,
        },
        SketchOp::SetPattern {
            pattern,
            seeds,
            layout,
            skipped,
            ..
        } => SketchOp::SetPattern {
            pattern,
            seeds,
            layout,
            expressions: given,
            skipped,
        },
        other => panic!("an operation of a pattern, got {other:?}"),
    }
}

/// The name of the start of a line.
fn start_name(view: &SketchView, line: NameId) -> NameId {
    let entity = view.entities.iter().find(|e| e.name == line).expect("the line");
    match entity.geometry {
        EntitySpec::Line { start, .. } => start,
        ref other => panic!("a line, got {other:?}"),
    }
}

/// The sketch of `feature` opened and left again without a change.
fn looked_at(ui: &mut Ui, feature: NameId) -> SketchView {
    let (view, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    ui.send(RequestBody::CancelSketch);
    view
}

#[test]
fn the_number_of_instances_follows_the_table_and_what_stands_on_one_comes_back_with_it() {
    let mut ui = Ui::new();
    let (feature, seed, made) = driven_row(&mut ui);
    // The number of the operation is that of its expression, whatever the layout says.
    assert_eq!(count_of(&made), (4, Some("n")));
    let constraints = made.constraints.len();
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    for (value, count, dimensioned) in [("6", 6, true), ("2", 2, false), ("5 - 1", 4, true)] {
        let (changed, _) = part(ui.send(variable("n", value, &[])));
        assert_eq!(changed.features[0].status, FeatureStatus::Ok);
        let view = looked_at(&mut ui, feature);
        assert_eq!(count_of(&view), (count, Some("n")), "n = {value}");
        let last = instance(&view, seed, count).expect("the last instance");
        let expected = start_of(&view, seed) + Vec3::new(8.0 * f64::from(count - 1), 0.0, 0.0);
        assert!(start_of(&view, last).coincides(expected, LINEAR_RESOLUTION));
        assert_eq!(instance(&view, seed, count + 1), None);
        assert_eq!(view.constraints.len() == constraints, dimensioned, "n = {value}");
    }
    // A renamed variable is renamed in the expression, and the number stays.
    part(ui.send(variable("teeth", "4", &[["n", "teeth"]])));
    assert_eq!(count_of(&looked_at(&mut ui, feature)), (4, Some("teeth")));
}

#[test]
fn a_part_file_keeps_the_expression_of_a_number_and_what_stands_beyond_it() {
    let mut ui = Ui::new();
    let (feature, _, made) = driven_row(&mut ui);
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    part(ui.send(variable("n", "2", &[])));
    let saved = |ui: &mut Ui| match ui.send(RequestBody::SavePart) {
        ReplyBody::PartFile { content } => content,
        other => panic!("a file, got {other:?}"),
    };
    let content = saved(&mut ui);
    let mut opened = Ui::new();
    opened.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (read, _) = part(opened.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert_eq!(read.features[0].status, FeatureStatus::Ok);
    let text = ui.text(feature).to_string();
    let feature = read.features[0].name;
    assert_eq!(opened.text(feature), text);
    assert_eq!(count_of(&looked_at(&mut opened, feature)), (2, Some("n")));
    assert_eq!(saved(&mut opened), content);
    // The dimension on the fourth is in the file, for when there is a fourth again.
    part(opened.send(variable("n", "4", &[])));
    let view = looked_at(&mut opened, feature);
    assert_eq!(count_of(&view), (4, Some("n")));
    assert_eq!(view.constraints.len(), made.constraints.len());
    // A pattern whose number follows nothing is written as before.
    let mut plain = Ui::new();
    let (_, seed, made) = driven_row(&mut plain);
    let typed = apply(&mut plain, change(&made, kept(3), &[]));
    assert_eq!(count_of(&typed), (3, None));
    assert!(instance(&typed, seed, 4).is_none());
    part(plain.send(RequestBody::FinishSketch { quality: None }));
    let json: serde_json::Value = serde_json::from_str(&saved(&mut plain)).expect("JSON");
    let pattern = json["features"][0]
        .as_object()
        .and_then(|feature| {
            feature
                .values()
                .find_map(|value| value.get("patterns").or_else(|| value.get("sketch")?.get("patterns")))
        })
        .map(|patterns| patterns[0].clone())
        .expect("the pattern of the file");
    assert!(pattern.get("expressions").is_none(), "{pattern}");
}

#[test]
fn an_expression_that_gives_no_number_of_instances_is_refused_with_the_reason() {
    let mut ui = Ui::new();
    let (feature, seed, made) = driven_row(&mut ui);
    let pattern = made.patterns[0].name;
    // In the open sketch, with the expression as typed.
    let mut refused = |op: SketchOp| ui.refused(RequestBody::EditSketch { ops: vec![op] });
    let mut code = |text: &str| match refused(follow(change(&made, kept(4), &[]), Some(text), None)) {
        RequestError::Expression { number: None, error } => (error.code, error.numbers),
        RequestError::Sketch { error } => (error.code, error.numbers),
        other => panic!("an error of the expression or of the sketch, got {other:?}"),
    };
    assert_eq!(code("=n/8"), ("Expression.NotACount".to_string(), vec![0.5]));
    assert_eq!(code("=n-5").0, "Expression.NotACount");
    assert_eq!(code("=n-4"), ("Sketch.InstanceCount".to_string(), vec![0.0, 1000.0]));
    assert_eq!(
        code("=n*500"),
        ("Sketch.InstanceCount".to_string(), vec![2000.0, 1000.0])
    );
    assert_eq!(code("=k").0, "Expression.UnknownName");
    let second = refused(follow(change(&made, kept(4), &[]), None, Some("=n")));
    assert!(matches!(second, RequestError::BadRequest { .. }), "{second:?}");
    // One that names no variable gives its value and is gone.
    let typed = apply(&mut ui, follow(change(&made, kept(4), &[]), Some("=2*3"), None));
    assert_eq!(count_of(&typed), (6, None));
    assert!(instance(&typed, seed, 6).is_some());
    sketch(ui.send(RequestBody::UndoSketch));
    part(ui.send(RequestBody::FinishSketch { quality: None }));

    // In the table, with the sketch and the pattern, and the part as it was.
    let mut refused = |body: RequestBody| match ui.refused(body) {
        RequestError::Refused { error } => (error.code, error.numbers, error.objects),
        other => panic!("the table is refused, got {other:?}"),
    };
    let at = vec![feature, pattern];
    assert_eq!(
        refused(variable("n", "2.5", &[])),
        ("Expression.NotACount".to_string(), vec![2.5], at.clone())
    );
    assert_eq!(
        refused(variable("n", "0", &[])),
        ("Sketch.InstanceCount".to_string(), vec![0.0, 1000.0], at.clone())
    );
    assert_eq!(
        refused(variable("n", "1001", &[])),
        ("Sketch.InstanceCount".to_string(), vec![1001.0, 1000.0], at)
    );
    let (in_use, _, users) = refused(variable("k", "4", &[]));
    assert_eq!((in_use.as_str(), users), ("Variable.InUse", vec![feature]));
    assert_eq!(count_of(&looked_at(&mut ui, feature)), (4, Some("n")));
}
