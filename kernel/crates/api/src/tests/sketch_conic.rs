//! A conic over the session: previewed from the third click on, drawn, its fullness dimensioned and driven by a
//! variable, what it is refused for, undone, saved and opened, and written to a STEP file as the solid it bounds.

use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_protocol::variables::VariableView;

use super::*;

/// A part whose variable `full` is 0.3, with an open sketch on Top.
fn open_sketch(ui: &mut Ui) -> NameId {
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    set_full(ui, "0.3");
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
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    feature
}

/// The three points (0, 0), (20, 0), (6, 12) and the conic on them whose shoulder is aimed at `shoulder`, as the tool
/// draws it.
fn drawn_conic(shoulder: [f64; 3]) -> Vec<SketchOp> {
    let mut ops: Vec<SketchOp> = [[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [6.0, 12.0, 0.0]]
        .into_iter()
        .map(|position| SketchOp::AddPoint { position })
        .collect();
    ops.push(SketchOp::AddShape {
        shape: ShapeSpec::Conic {
            start: created(0),
            end: created(1),
            apex: created(2),
            shoulder,
        },
        construction: false,
    });
    ops
}

/// The places of the start, the end, the apex and the shoulder of the only conic of the sketch, and its name.
fn conic_of(drawn: &SketchView) -> (NameId, [Vec3; 4]) {
    let mut conics = drawn.entities.iter().filter_map(|e| match e.geometry {
        EntitySpec::Conic {
            start,
            end,
            apex,
            shoulder,
        } => Some((e.name, [start, end, apex, shoulder])),
        _ => None,
    });
    let (name, points) = conics.next().expect("a conic");
    assert!(conics.next().is_none(), "one conic");
    let at = |name| {
        let point = drawn.points.iter().find(|p| p.name == name).expect("its point");
        Vec3::from(point.position)
    };
    (name, points.map(at))
}

/// How full the conic on these points is: the way of its shoulder from the middle of the chord over that of its apex.
fn fullness([start, end, apex, shoulder]: [Vec3; 4]) -> f64 {
    let middle = (start + end) * 0.5;
    shoulder.dist(middle) / apex.dist(middle)
}

/// The place at the parameter `t` in [0, 1] of the rational quadratic of these points.
fn place([start, end, apex, shoulder]: [Vec3; 4], t: f64) -> Vec3 {
    let rho = fullness([start, end, apex, shoulder]);
    let w = rho / (1.0 - rho);
    let (a, b, c) = ((1.0 - t) * (1.0 - t), 2.0 * w * t * (1.0 - t), t * t);
    (start * a + apex * b + end * c) * (1.0 / (a + b + c))
}

/// The dimension of the fullness of `conic`.
fn rho(conic: NameId, value: f64) -> SketchOp {
    SketchOp::AddConstraint {
        constraint: ConstraintSpec::Rho {
            conic: SketchRef::Name { name: conic },
            value,
        },
    }
}

/// The code and the objects of an error of the sketch.
fn code_of(error: RequestError) -> (String, Vec<NameId>) {
    match error {
        RequestError::Sketch { error } => (error.code, error.objects),
        other => panic!("an error of the sketch, got {other:?}"),
    }
}

#[test]
fn a_conic_is_previewed_drawn_undone_and_comes_back() {
    let mut ui = Ui::new();
    open_sketch(&mut ui);
    // The pointer beside the way from the middle of the chord (10, 0) to the apex: the shoulder is its foot there.
    let aimed = [9.0, 7.0, 0.0];
    let (preview, _) = sketch(ui.send(RequestBody::PreviewSketch {
        ops: drawn_conic(aimed),
    }));
    let (_, [start, end, apex, shoulder]) = conic_of(&preview);
    let middle = (start + end) * 0.5;
    let along = apex - middle;
    let foot = middle + along * ((Vec3::from(aimed) - middle).dot(along) / along.dot(along));
    assert!(shoulder.coincides(foot, LINEAR_RESOLUTION), "{shoulder:?} {foot:?}");
    // Where the pointer gives no curve, there is nothing to show: over the chord, below it and beyond the apex.
    for nowhere in [[10.0, 0.0, 0.0], [10.0, -3.0, 0.0], [5.0, 15.0, 0.0]] {
        for body in [
            RequestBody::PreviewSketch {
                ops: drawn_conic(nowhere),
            },
            RequestBody::EditSketch {
                ops: drawn_conic(nowhere),
            },
        ] {
            assert_eq!(code_of(ui.refused(body)).0, "Sketch.NoShape", "{nowhere:?}");
        }
    }
    let (reply, header, envelope) = ui.send_raw(RequestBody::EditSketch {
        ops: drawn_conic(aimed),
    });
    let ReplyResult::Ok { body } = reply.result else {
        panic!("it is drawn")
    };
    let (made, _) = sketch(body);
    assert_eq!(conic_of(&made).1, conic_of(&preview).1, "drawn as previewed");
    // The conic, its shoulder and its two legs.
    let [conic, shoulder, first, second] = made.created[3][..] else {
        panic!("what a conic creates, got {:?}", made.created[3]);
    };
    assert_eq!(conic, conic_of(&made).0);
    assert!(made.points.iter().any(|p| p.name == shoulder));
    let shown = |name| made.entities.iter().find(|e| e.name == name).expect("an entity");
    assert!([first, second].into_iter().all(|leg| shown(leg).construction));
    let curve = shown(conic);
    assert!(!curve.construction && !curve.defined);
    // The view says how full it is, of a conic alone, and draws it along the rational quadratic of its points.
    let points = conic_of(&made).1;
    assert!((curve.fullness.expect("of a conic") - fullness(points)).abs() < 1e-12);
    assert!(made.entities.iter().all(|e| e.name == conic || e.fullness.is_none()));
    assert_eq!(curve.polylines.len(), 1, "one curve");
    let line = sketch_polyline(&envelope, &header, conic);
    let truth: Vec<Vec3> = (0..=4000).map(|k| place(points, f64::from(k) / 4000.0)).collect();
    assert!(line.len() > 8, "a curve of many pieces: {}", line.len());
    for p in &line {
        let off = truth.iter().map(|q| p.dist(*q)).fold(f64::INFINITY, f64::min);
        assert!(off < 1e-2, "{p:?} lies {off} off");
    }
    assert!(line[0].dist(points[0]) < 1e-5 && line[line.len() - 1].dist(points[1]) < 1e-5);
    let (undone, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert!(undone.entities.is_empty());
    let (redone, _) = sketch(ui.send(RequestBody::RedoSketch));
    assert_eq!(
        (&redone.entities, &redone.points),
        (&made.entities, &made.points),
        "as it was drawn"
    );
}

#[test]
fn the_fullness_is_a_dimension_that_is_offered_edited_driven_saved_and_opened() {
    let mut ui = Ui::new();
    open_sketch(&mut ui);
    let (made, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: drawn_conic([8.0, 5.0, 0.0]),
    }));
    let (conic, points) = conic_of(&made);
    // Offered with the value it has, from the middle of the chord to the shoulder.
    let ReplyBody::DimensionCandidates { candidates } = ui.send(RequestBody::DimensionCandidates {
        picks: vec![DimensionPick { name: conic, turn: 0 }],
    }) else {
        panic!("candidates")
    };
    let [candidate] = &candidates[..] else {
        panic!("one, got {candidates:?}")
    };
    let ConstraintSpec::Rho { value, .. } = candidate.constraint else {
        panic!("the fullness, got {:?}", candidate.constraint)
    };
    assert!((value - fullness(points)).abs() < 1e-12);
    let (held, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![rho(conic, value)],
    }));
    let dimension = held.created[0][0];
    let to = |ui: &mut Ui, expression: &str| {
        ui.send_raw(RequestBody::EditSketch {
            ops: vec![SketchOp::SetExpression {
                constraint: SketchRef::Name { name: dimension },
                expression: expression.to_string(),
            }],
        })
        .0
        .result
    };
    for (expression, expected) in [("0.75", 0.75), ("1 / 3", 1.0 / 3.0), ("full", 0.3), ("full * 2", 0.6)] {
        let ReplyResult::Ok { body } = to(&mut ui, expression) else {
            panic!("{expression} is a fullness")
        };
        let (edited, _) = sketch(body);
        let is = fullness(conic_of(&edited).1);
        assert!((is - expected).abs() < 1e-9, "{expression}: {is}");
        let shown = edited
            .constraints
            .iter()
            .find(|c| c.name == dimension)
            .expect("it stays");
        let view = shown.dimension.as_ref().expect("a dimension");
        assert_eq!(view.expression.is_some(), expression.contains("full"), "{expression}");
        // Another fullness leaves the ends and the apex, while the shoulder moves by some 8 mm.
        for (was, is) in points.iter().zip(conic_of(&edited).1).take(3) {
            assert!(was.dist(is) < LINEAR_RESOLUTION, "{expression}: {was:?} {is:?}");
        }
    }
    // Neither end of the way gives a conic, and a length is no fullness.
    for refused in ["0", "1", "1.5", "-0.2", "0.3 mm", "20 deg"] {
        assert!(
            matches!(to(&mut ui, refused), ReplyResult::Failed { .. }),
            "{refused} is no fullness"
        );
    }
    let (before, _) = sketch(ui.send(RequestBody::EndSketchPreview));
    assert!(
        (fullness(conic_of(&before).1) - 0.6).abs() < 1e-9,
        "what was refused left it"
    );
    // Saved and opened it is the same, and the variable still drives it.
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file");
    };
    let mut fresh = Ui::new();
    fresh.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (reopened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert_eq!(reopened.features[0].status, FeatureStatus::Ok);
    let ReplyBody::PartFile { content: again } = fresh.send(RequestBody::SavePart) else {
        panic!("a file");
    };
    assert_eq!(again, content, "written again as it was read");
    set_full(&mut fresh, "0.45");
    let (opened, _) = sketch(fresh.send(RequestBody::OpenSketch {
        feature: reopened.features[0].name,
        quality: None,
    }));
    let is = fullness(conic_of(&opened).1);
    assert!((is - 0.9).abs() < 1e-9, "{is}");
    assert_eq!(opened.entities.len(), 3);
    assert_eq!(opened.constraints.len(), 1);
}

#[test]
fn a_conic_is_defined_once_its_corners_are_held_and_its_fullness_has_its_dimension() {
    let mut ui = Ui::new();
    open_sketch(&mut ui);
    let mut ops = drawn_conic([8.0, 5.0, 0.0]);
    for corner in 0..3 {
        ops.push(SketchOp::AddConstraint {
            constraint: ConstraintSpec::Fix { point: created(corner) },
        });
    }
    let (made, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    let (conic, points) = conic_of(&made);
    let defined = |view: &SketchView| view.entities.iter().map(|e| e.defined).collect::<Vec<_>>();
    assert_eq!(defined(&made), [false, true, true], "the legs are");
    let (held, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![rho(conic, 0.7)],
    }));
    assert_eq!(defined(&held), [true; 3]);
    let now = conic_of(&held).1;
    for (was, is) in points.iter().zip(now).take(3) {
        assert!(was.coincides(is, LINEAR_RESOLUTION), "the corners stay: {was:?} {is:?}");
    }
    assert!((fullness(now) - 0.7).abs() < 1e-9);
    // Held again at another value it contradicts itself: the new dimension is refused, against the one that holds.
    let (code, objects) = code_of(ui.refused(RequestBody::EditSketch {
        ops: vec![rho(conic, 0.4)],
    }));
    assert_eq!(code, "Sketch.Overconstrained");
    let (new, against) = objects.split_first().expect("the dimensions at fault");
    assert_eq!(against, held.created[0]);
    assert!(!against.contains(new));
}

#[test]
fn a_solid_on_a_conic_is_the_same_out_of_a_step_file() {
    let mut ui = Ui::new();
    let feature = open_sketch(&mut ui);
    let mut ops = drawn_conic([8.0, 5.0, 0.0]);
    ops.push(SketchOp::AddEntity {
        geometry: EntitySpec::Line {
            start: created(0),
            end: created(1),
        },
        construction: false,
    });
    let (made, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    let (_, points) = conic_of(&made);
    let (_, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let shown = views[0]
        .sketches
        .iter()
        .find(|s| s.feature == feature)
        .expect("the sketch");
    let region = shown.regions[0].name;
    let (extruded, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 5.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(extruded.features[1].status, FeatureStatus::Ok);
    let body = NamedBody {
        body: views[0].bodies[0].name,
        name: "Arch".to_string(),
    };
    // The area between the conic and its chord, by chords whose error falls with the square of their number.
    let area = |pieces: u32| {
        let at = |k: u32| place(points, f64::from(k) / f64::from(pieces)) - points[0];
        (0..pieces).map(|k| at(k).cross(at(k + 1)).length() * 0.5).sum::<f64>()
    };
    let (coarse, fine) = (area(2000), area(4000));
    let volume = 5.0 * (fine + (fine - coarse) / 3.0);
    let measured = |ui: &mut Ui| {
        let solids = mass_properties(ui, Vec::new(), 1.0).solids.expect("a solid");
        solids.volume
    };
    assert_numbers(&[measured(&mut ui)], &[volume]);
    let ReplyBody::StepFile { content } = ui.send(export_step(vec![body])) else {
        panic!("a STEP file");
    };
    assert!(
        content.contains("RATIONAL_B_SPLINE_CURVE"),
        "the conic is written exactly"
    );
    let mut other = Ui::new();
    let (inserted, views) = part(other.send(insert_import(Some(&content))));
    assert_eq!(inserted.features[0].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies[0].faces.len(), 4);
    assert_numbers(&[measured(&mut other)], &[volume]);
}

/// Gives the part the variable `full` of the value `value`.
fn set_full(ui: &mut Ui, value: &str) {
    ui.send(RequestBody::Edit {
        edit: FeatureEdit::SetVariables {
            variables: vec![VariableView {
                name: "full".to_string(),
                expression: value.to_string(),
            }],
            renames: Vec::new(),
        },
        quality: None,
    });
}
