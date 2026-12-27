//! A line perpendicular to a circle or an arc over the session: from the end of an arc of the sketch, to a circle outside
//! it, saved and opened, and the relation of two lines from a file that names them as lines.

use super::*;

/// A sketch on the plane Right of a new part.
fn open_sketch(ui: &mut Ui) {
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    on_right(ui);
}

/// A new sketch on the plane Right.
fn on_right(ui: &mut Ui) {
    let plane = BasePlane::Right;
    opened_on(ui, PlaneChoice::Base { plane });
}

fn point(x: f64, y: f64) -> SketchOp {
    SketchOp::AddPoint { position: [x, y, 0.0] }
}

fn line(start: SketchRef, end: SketchRef) -> SketchOp {
    SketchOp::AddEntity {
        geometry: EntitySpec::Line { start, end },
        construction: false,
    }
}

fn perpendicular(curve_a: SketchRef, curve_b: SketchRef) -> SketchOp {
    SketchOp::AddConstraint {
        constraint: ConstraintSpec::Perpendicular { curve_a, curve_b },
    }
}

/// The part saved to a file, changed by `change` and opened, with the last sketch open.
fn reopened(ui: &mut Ui, change: impl FnOnce(&mut serde_json::Value)) -> SketchView {
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    change(&mut file);
    let (part, _) = part(ui.send(RequestBody::OpenPart {
        content: file.to_string(),
        quality: None,
    }));
    assert!(part.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let feature = part.features.last().expect("a sketch").name;
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None })).0
}

/// How far the straight line of the entity `line` passes the place `at`, in mm.
fn passes(view: &SketchView, line: NameId, at: [f64; 3]) -> f64 {
    let entity = view.entities.iter().find(|e| e.name == line).expect("the line");
    let EntitySpec::Line { start, end } = entity.geometry else {
        panic!("a line, got {:?}", entity.geometry)
    };
    let [a, b] = [start, end].map(|end| position(view, end));
    let ([dx, dy], [qx, qy]) = ([b[0] - a[0], b[1] - a[1]], [at[0] - a[0], at[1] - a[1]]);
    (qx * dy - qy * dx).abs() / pm_numerics::sqrt(dx * dx + dy * dy)
}

#[test]
fn a_line_from_the_end_of_an_arc_is_made_perpendicular_to_it_and_kept_by_the_file() {
    let mut ui = Ui::new();
    open_sketch(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            point(0.0, 80.0),
            point(-48.0, 16.0),
            point(0.0, 0.0),
            point(48.0, 16.0),
            SketchOp::AddEntity {
                geometry: EntitySpec::Arc {
                    center: created(0),
                    start: created(1),
                    mid: created(2),
                    end: created(3),
                },
                construction: false,
            },
            point(-61.0, -1.0),
            line(created(1), created(5)),
        ],
    }));
    let [center, arc, leaving] = [0, 4, 6].map(|k| drawn.created[k][0]);
    let named = |name| SketchRef::Name { name };
    let ops = vec![perpendicular(named(leaving), named(arc))];
    let (preview, _) = sketch(ui.send(RequestBody::PreviewSketch { ops: ops.clone() }));
    assert!(passes(&preview, leaving, position(&preview, center)) < 1e-6);
    let (made, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    assert!(passes(&made, leaving, position(&made, center)) < 1e-6);
    let relation = ConstraintSpec::Perpendicular {
        curve_a: leaving,
        curve_b: arc,
    };
    assert!(made.constraints.iter().any(|c| c.constraint == relation));
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let again = reopened(&mut ui, |_| {});
    let [held] = &again.constraints[..] else {
        panic!("one relation, got {:?}", again.constraints)
    };
    let ConstraintSpec::Perpendicular { curve_a, curve_b } = held.constraint else {
        panic!("a right angle, got {:?}", held.constraint)
    };
    let round = again.entities.iter().find(|e| e.name == curve_b).expect("the arc");
    let EntitySpec::Arc { center, .. } = round.geometry else {
        panic!("an arc, got {:?}", round.geometry)
    };
    assert!(passes(&again, curve_a, position(&again, center)) < 1e-6);
}

#[test]
fn a_line_is_made_perpendicular_to_a_circle_of_an_earlier_sketch() {
    let mut ui = Ui::new();
    open_sketch(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            point(4.0, 3.0),
            SketchOp::AddEntity {
                geometry: EntitySpec::Circle {
                    center: created(0),
                    radius: 8.0,
                },
                construction: false,
            },
        ],
    }));
    let circle = drawn.created[1][0];
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    on_right(&mut ui);
    let (across, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            point(20.0, 5.0),
            point(31.0, 2.0),
            line(created(0), created(1)),
            perpendicular(SketchRef::Name { name: circle }, created(2)),
        ],
    }));
    assert!(passes(&across, across.created[2][0], [4.0, 3.0, 0.0]) < 1e-6);
    assert_eq!(across.derivations.len(), 1, "the circle is taken in once");
}

#[test]
fn a_part_file_that_names_perpendicular_curves_as_lines_opens_with_the_relation() {
    let mut ui = Ui::new();
    open_sketch(&mut ui);
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            point(2.0, 1.0),
            point(12.0, 2.0),
            point(3.0, 9.0),
            line(created(0), created(1)),
            line(created(0), created(2)),
            perpendicular(created(3), created(4)),
        ],
    }));
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    // As a kernel wrote the relation while it was one of two lines.
    let again = reopened(&mut ui, |file| {
        let stored = file["features"][0]["content"]["sketch"]["constraints"][0]["condition"]
            .as_object_mut()
            .expect("the relation of the sketch");
        assert_eq!(stored["type"], "perpendicular");
        for (now, earlier) in [("curveA", "lineA"), ("curveB", "lineB")] {
            let curve = stored.remove(now).expect("a curve of the relation");
            stored.insert(earlier.to_string(), curve);
        }
    });
    let [held] = &again.constraints[..] else {
        panic!("one relation, got {:?}", again.constraints)
    };
    let ConstraintSpec::Perpendicular { curve_a, curve_b } = held.constraint else {
        panic!("a right angle, got {:?}", held.constraint)
    };
    let direction = |name: NameId| {
        let entity = again.entities.iter().find(|e| e.name == name).expect("a line");
        let EntitySpec::Line { start, end } = entity.geometry else {
            panic!("a line, got {:?}", entity.geometry)
        };
        let (a, b) = (position(&again, start), position(&again, end));
        [b[0] - a[0], b[1] - a[1]]
    };
    let (a, b) = (direction(curve_a), direction(curve_b));
    assert!((a[0] * b[0] + a[1] * b[1]).abs() < 1e-6, "{a:?} across {b:?}");
}
