//! An offset of what the open sketch holds over the session: previewed, made, dragged along, changed in its distance,
//! refused, undone, saved and opened.

use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_protocol::sketch::DerivationKindSpec;

use super::*;

/// The control points of the cubic the tests draw.
const CONTROL: [[f64; 3]; 4] = [
    [-80.0, 0.0, 0.0],
    [-45.0, 60.0, 0.0],
    [45.0, 60.0, 0.0],
    [80.0, 0.0, 0.0],
];

/// How far a drawn place of an offset may lie from the parallel: the fit, and the chords the curve is drawn by.
const DRAWN: f64 = 0.2;

/// A sketch on Top with the cubic of [`CONTROL`], and the names of its control points and of it.
fn drawn_cubic(ui: &mut Ui) -> (Vec<NameId>, NameId) {
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    opened_on(ui, PlaneChoice::Base { plane: BasePlane::Top });
    let mut ops: Vec<SketchOp> = CONTROL.map(|position| SketchOp::AddPoint { position }).to_vec();
    ops.push(SketchOp::AddEntity {
        geometry: EntitySpec::ControlPointSpline {
            points: (0..4).map(created).collect(),
            degree: 3,
            closed: false,
            knots: None,
        },
        construction: false,
    });
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    (
        drawn.created[..4].iter().map(|names| names[0]).collect(),
        drawn.created[4][0],
    )
}

fn offset(distance: f64, source: NameId) -> SketchOp {
    SketchOp::Derive {
        kind: DerivationKindSpec::Offset { distance },
        sources: vec![source],
        construction: false,
    }
}

/// The place of the cubic of `p` at `t` and its unit normal to the left.
fn cubic(p: [Vec3; 4], t: f64) -> (Vec3, Vec3) {
    let u = 1.0 - t;
    let place = p[0] * (u * u * u) + p[1] * (3.0 * u * u * t) + p[2] * (3.0 * u * t * t) + p[3] * (t * t * t);
    let rate = (p[1] - p[0]) * (u * u) + (p[2] - p[1]) * (2.0 * u * t) + (p[3] - p[2]) * (t * t);
    (place, Vec3::new(-rate.y, rate.x, 0.0) * (1.0 / rate.length()))
}

/// Sends `body` and checks that the only offset of the sketch in the reply is that of its cubic `spline` at `distance`:
/// its two ends exactly, and what is drawn of it to a chord. The view of the sketch.
fn assert_offset(ui: &mut Ui, body: RequestBody, spline: NameId, distance: f64) -> SketchView {
    let (reply, header, envelope) = ui.send_raw(body);
    let ReplyResult::Ok { body } = reply.result else {
        panic!("refused: {:?}", reply.result)
    };
    let (view, _) = sketch(body);
    let at = |name: NameId| {
        let point = view.points.iter().find(|p| p.name == name).expect("its point");
        Vec3::from(point.position)
    };
    let entity = |name| view.entities.iter().find(|e| e.name == name).expect("it is there");
    let EntitySpec::ControlPointSpline { points, .. } = &entity(spline).geometry else {
        panic!("a spline by control points")
    };
    let control: [Vec3; 4] = std::array::from_fn(|k| at(points[k]));
    let [derivation] = &view.derivations[..] else {
        panic!("one offset")
    };
    assert_eq!(derivation.sources, [spline]);
    assert_eq!(derivation.kind, DerivationKindSpec::Offset { distance });
    let images: Vec<_> = view
        .entities
        .iter()
        .filter(|e| e.derivation == Some(derivation.name))
        .collect();
    let [image] = &images[..] else { panic!("one curve") };
    let EntitySpec::FixedCurve { ends: Some(ends) } = &image.geometry else {
        panic!("the parallel of a spline is a curve of its own")
    };
    for (end, t) in ends.iter().zip([0.0, 1.0]) {
        let (place, normal) = cubic(control, t);
        assert!(at(*end).coincides(place + normal * distance, 2.0 * LINEAR_RESOLUTION));
    }
    let wanted: Vec<Vec3> = (0..=2000)
        .map(|k| cubic(control, f64::from(k) / 2000.0))
        .map(|(place, normal)| place + normal * distance)
        .collect();
    let line = sketch_polyline(&envelope, &header, image.name);
    assert!(line.len() > 8, "a curve of many pieces: {}", line.len());
    for place in line {
        let off = wanted.iter().map(|w| w.dist(place)).fold(f64::MAX, f64::min);
        assert!(off <= DRAWN, "{place:?} is {off} off the parallel");
    }
    view
}

#[test]
fn the_offset_of_a_spline_of_the_sketch_is_previewed_made_dragged_changed_and_kept() {
    let mut ui = Ui::new();
    let (control, spline) = drawn_cubic(&mut ui);
    let ops = vec![offset(5.0, spline)];
    assert_offset(&mut ui, RequestBody::PreviewSketch { ops: ops.clone() }, spline, 5.0);
    let made = assert_offset(&mut ui, RequestBody::EditSketch { ops }, spline, 5.0);
    let drag = RequestBody::DragSketch {
        point: control[1],
        target: [-60.0, 75.0, 0.0],
        sight: None,
    };
    assert_offset(&mut ui, drag, spline, 5.0);
    let change = RequestBody::EditSketch {
        ops: vec![SketchOp::SetDerivationKind {
            derivation: SketchRef::Name {
                name: made.derivations[0].name,
            },
            kind: DerivationKindSpec::Offset { distance: -7.0 },
        }],
    };
    let changed = assert_offset(&mut ui, change, spline, -7.0);
    assert_eq!(changed.derivations[0].name, made.derivations[0].name);
    let (finished, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert_eq!(finished.features[0].status, FeatureStatus::Ok);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (opened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    let feature = opened.features[0].name;
    let (again, _) = sketch(fresh.send(RequestBody::OpenSketch { feature, quality: None }));
    let source = again.derivations[0].sources[0];
    fresh.send(RequestBody::CancelSketch);
    let open = RequestBody::OpenSketch { feature, quality: None };
    assert_offset(&mut fresh, open, source, -7.0);
    fresh.send(RequestBody::CancelSketch);
    let ReplyBody::PartFile { content: saved } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(saved, content);
}

#[test]
fn an_offset_that_folds_and_one_of_the_sketch_and_the_model_are_refused() {
    let mut ui = Ui::new();
    let (_, spline) = drawn_cubic(&mut ui);
    let refused = ui.refused(RequestBody::EditSketch {
        ops: vec![offset(-500.0, spline)],
    });
    assert!(
        matches!(refused, RequestError::Sketch { ref error } if error.code == "Sketch.NotOffsettable"),
        "{refused:?}"
    );

    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: rectangle(10.0, 5.0),
    }));
    let both = SketchOp::Derive {
        kind: DerivationKindSpec::Offset { distance: 1.0 },
        sources: vec![drawn.created[4][0], end.face],
        construction: false,
    };
    let refused = ui.refused(RequestBody::EditSketch { ops: vec![both] });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
}

#[test]
fn a_line_of_the_offset_that_is_trimmed_stays_the_users_after_the_part_is_opened_again() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    opened_on(&mut ui, PlaneChoice::Base { plane: BasePlane::Top });
    let mut ops = rectangle(20.0, 8.0);
    let first = ops.len() as u32;
    ops.extend([
        SketchOp::AddPoint {
            position: [10.0, -5.0, 0.0],
        },
        SketchOp::AddPoint {
            position: [10.0, 30.0, 0.0],
        },
        SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: created(first),
                end: created(first + 1),
            },
            construction: false,
        },
    ]);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    let sides: Vec<NameId> = drawn.created[4..8].iter().map(|names| names[0]).collect();
    let make = SketchOp::Derive {
        kind: DerivationKindSpec::Offset { distance: -2.0 },
        sources: sides,
        construction: false,
    };
    let (made, _) = sketch(ui.send(RequestBody::EditSketch { ops: vec![make] }));
    let trim = SketchOp::Trim {
        entity: SketchRef::Name {
            name: made.created[0][3],
        },
        pick: [15.0, 6.0, 0.0],
    };
    let (trimmed, _) = sketch(ui.send(RequestBody::EditSketch { ops: vec![trim] }));
    let count = |view: &SketchView| {
        let offset = view.derivations[0].name;
        let of_it = view.entities.iter().filter(|e| e.derivation == Some(offset)).count();
        (view.entities.len(), of_it)
    };
    assert_eq!(count(&trimmed), (9, 3));
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains("\"released\"") && content.contains("\"own\""));

    let mut fresh = Ui::new();
    let (opened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    let feature = opened.features[0].name;
    let ReplyBody::PartFile { content: saved } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(saved, content);
    let (opened, _) = sketch(fresh.send(RequestBody::OpenSketch { feature, quality: None }));
    let further = SketchOp::SetDerivationKind {
        derivation: SketchRef::Name {
            name: opened.derivations[0].name,
        },
        kind: DerivationKindSpec::Offset { distance: -3.0 },
    };
    let (changed, _) = sketch(fresh.send(RequestBody::EditSketch { ops: vec![further] }));
    assert_eq!(count(&changed), (9, 3), "nothing comes back");
    let has = |x: f64, y: f64| {
        let wanted = Vec3::new(x, y, 0.0);
        let mut places = changed.points.iter().map(|p| Vec3::from(p.position));
        places.any(|at| at.coincides(wanted, LINEAR_RESOLUTION))
    };
    assert!(
        [(3.0, 3.0), (17.0, 3.0), (17.0, 5.0), (3.0, 5.0)]
            .iter()
            .all(|&(x, y)| has(x, y))
    );
}
