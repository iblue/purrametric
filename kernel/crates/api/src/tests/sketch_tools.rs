//! The tools of the sketcher that make geometry from what is drawn, through the session: previewed, made, refused,
//! saved and opened.

use pm_numerics::{LINEAR_RESOLUTION, Vec3};

use super::*;

/// The ends of the line `name` of an open sketch.
fn ends_of_line(drawn: &SketchView, name: NameId) -> [[f64; 3]; 2] {
    let entity = drawn.entities.iter().find(|e| e.name == name).expect("the line");
    let EntitySpec::Line { start, end } = entity.geometry else {
        panic!("a line, got {:?}", entity.geometry);
    };
    [start, end].map(|end| drawn.points.iter().find(|p| p.name == end).expect("its end").position)
}

/// The operation that mirrors `entities` at `line`.
fn mirror(entities: &[NameId], line: NameId) -> SketchOp {
    SketchOp::Mirror {
        entities: entities.iter().map(|&name| SketchRef::Name { name }).collect(),
        line: SketchRef::Name { name: line },
    }
}

#[test]
fn a_line_is_mirrored_at_an_edge_of_the_model_as_previewed_and_saved() {
    let mut ui = Ui::new();
    let (opened, end) = sketch_beside_a_block(&mut ui);
    let feature = opened.feature;
    let line = SketchOp::AddEntity {
        geometry: EntitySpec::Line {
            start: created(0),
            end: created(1),
        },
        construction: false,
    };
    let at = |x: f64, y: f64| SketchOp::AddPoint { position: [x, y, 0.0] };
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![at(30.0, 2.0), at(35.0, 7.0), line],
    }));
    let source = drawn.created[2][0];
    // Every edge of the end face of the block (20 × 10 from the origin) in turn, each tried as a preview first.
    let mut images: Vec<[[f64; 3]; 2]> = Vec::new();
    for edge in &end.edges {
        let ops = vec![mirror(&[source], edge.edge)];
        let (preview, _) = sketch(ui.send(RequestBody::PreviewSketch { ops: ops.clone() }));
        let (made, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
        assert_eq!(made.derivations.len(), 1, "the edge is taken in as reference geometry");
        // The image, its two points and their two relations, without the implicit derivation.
        let [image, ..] = made.created[0][..] else {
            panic!("an image");
        };
        assert_eq!(made.created[0].len(), 5);
        assert_eq!(
            ends_of_line(&made, image),
            ends_of_line(&preview, preview.created[0][0])
        );
        images.push(ends_of_line(&made, image));
        if images.len() < end.edges.len() {
            sketch(ui.send(RequestBody::UndoSketch));
        }
    }
    let near = |a: [f64; 3], b: [f64; 3]| Vec3::from(a).coincides(Vec3::from(b), LINEAR_RESOLUTION);
    for expected in [
        [[30.0, -2.0, 0.0], [35.0, -7.0, 0.0]],
        [[30.0, 18.0, 0.0], [35.0, 13.0, 0.0]],
        [[-30.0, 2.0, 0.0], [-35.0, 7.0, 0.0]],
        [[10.0, 2.0, 0.0], [5.0, 7.0, 0.0]],
    ] {
        let found = images
            .iter()
            .any(|i| near(i[0], expected[0]) && near(i[1], expected[1]));
        assert!(found, "{expected:?} among {images:?}");
    }
    // Mirrored once more there is nothing to make: refused with the line, and undo takes back the mirror before.
    let last = end.edges.last().expect("an edge").edge;
    let again = SketchOp::Mirror {
        entities: vec![SketchRef::Name { name: source }],
        line: SketchRef::Name { name: last },
    };
    let (before, _) = sketch(ui.send(RequestBody::EndSketchPreview));
    let error = ui.refused(RequestBody::EditSketch { ops: vec![again] });
    let RequestError::Sketch { error } = error else {
        panic!("an error of the sketch, got {error:?}");
    };
    let taken = before
        .entities
        .iter()
        .find(|e| e.derivation.is_some())
        .expect("the edge");
    assert_eq!(
        (error.code.as_str(), &error.objects[..]),
        ("Sketch.AlreadyMirrored", &[taken.name][..])
    );
    let (undone, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert_eq!(undone.entities.len(), 1, "the source alone");
    let (redone, _) = sketch(ui.send(RequestBody::RedoSketch));
    assert_eq!(
        (&redone.entities, &redone.constraints, redone.can_redo),
        (&before.entities, &before.constraints, false),
        "the refused mirror took no step"
    );
    // Saved and opened, the image is there with its relations.
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file");
    };
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features[2].status, FeatureStatus::Ok);
    let (again, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    assert_eq!(again.entities.len(), 3);
    let relations: Vec<bool> = again
        .constraints
        .iter()
        .map(|c| matches!(c.constraint, ConstraintSpec::Symmetric { .. }))
        .collect();
    assert_eq!(relations, [true, true]);
}

#[test]
fn what_cannot_be_mirrored_is_refused_with_its_name() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let circle = SketchOp::AddShape {
        shape: ShapeSpec::Circle {
            center: created(0),
            on: [33.0, 0.0, 0.0],
        },
        construction: false,
    };
    let center = SketchOp::AddPoint {
        position: [30.0, 0.0, 0.0],
    };
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![center, circle],
    }));
    let (point, circle) = (drawn.created[0][0], drawn.created[1][0]);
    let edges = [end.edges[0].edge, end.edges[1].edge];
    let mut refused = |op: SketchOp| {
        let before = ui.send(RequestBody::EndSketchPreview);
        let error = ui.refused(RequestBody::EditSketch { ops: vec![op] });
        let after = ui.send(RequestBody::EndSketchPreview);
        assert_eq!(sketch(before).0, sketch(after).0, "the sketch stays as it was");
        error
    };
    let sketch_error = |error: RequestError| match error {
        RequestError::Sketch { error } => (error.code, error.objects),
        other => panic!("an error of the sketch, got {other:?}"),
    };
    // An edge is no source, not even as a line of the sketch that would be taken from it: the user converts it first.
    let error = sketch_error(refused(mirror(&[circle, edges[0]], edges[1])));
    assert_eq!(error, ("Sketch.SourceOutside".to_string(), vec![edges[0]]));
    let error = sketch_error(refused(mirror(&[circle], circle)));
    assert_eq!(error, ("Sketch.WrongEntityKind".to_string(), vec![circle]));
    let error = sketch_error(refused(mirror(&[point], edges[1])));
    assert_eq!(error, ("Sketch.WrongEntityKind".to_string(), vec![point]));
    // Nothing to mirror, and a point where an entity is meant, are errors of the application.
    let nothing = refused(mirror(&[], edges[1]));
    assert!(matches!(nothing, RequestError::BadRequest { .. }), "{nothing:?}");
    let centre = SketchOp::Mirror {
        entities: vec![SketchRef::PointOf {
            curve: circle,
            role: CurvePoint::Center,
        }],
        line: SketchRef::Name { name: edges[1] },
    };
    let centre = refused(centre);
    assert!(matches!(centre, RequestError::BadRequest { .. }), "{centre:?}");
}

#[test]
fn a_corner_is_chamfered_as_previewed_edited_saved_and_opened() {
    let sizes = [
        SketchChamferSpec::Equal { distance: 2.0 },
        SketchChamferSpec::Distances {
            first: 2.0,
            second: 3.0,
        },
        SketchChamferSpec::DistanceAngle {
            distance: 2.0,
            angle: std::f64::consts::FRAC_PI_4,
        },
    ];
    // The area cut off the rectangle of 20 × 10 at a right-angled corner.
    for (size, cut) in sizes.into_iter().zip([2.0, 3.0, 2.0]) {
        let mut ui = Ui::new();
        let (_, drawn) = rectangle_on_top(&mut ui);
        let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
            feature: drawn.feature,
            quality: None,
        }));
        let corner = opened
            .points
            .iter()
            .find(|p| p.position == [20.0, 10.0, 0.0])
            .expect("the corner opposite the origin")
            .name;
        let first = opened
            .entities
            .iter()
            .find(|e| matches!(e.geometry, EntitySpec::Line { start, end } if start == corner || end == corner))
            .expect("a side at the corner")
            .name;
        let ops = vec![SketchOp::Chamfer {
            corner: SketchRef::Name { name: corner },
            first: SketchRef::Name { name: first },
            size,
        }];
        let (preview, _) = sketch(ui.send(RequestBody::PreviewSketch { ops: ops.clone() }));
        let (made, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
        assert_eq!(made.created[0].len(), CHAMFER_CREATES);
        let chamfer = made.created[0][0];
        assert_eq!(
            ends_of_line(&made, chamfer),
            ends_of_line(&preview, preview.created[0][0])
        );
        assert_eq!(made.regions.len(), 1);
        let [a, b] = ends_of_line(&made, chamfer).map(Vec3::from);
        let legs = (a - Vec3::new(20.0, 10.0, 0.0)).length() * (b - Vec3::new(20.0, 10.0, 0.0)).length();
        assert!(
            (legs / 2.0 - cut).abs() < LINEAR_RESOLUTION,
            "{size:?} cuts off {}",
            legs / 2.0
        );
        // The first distance is a dimension like any other: named last but one.
        let distance = made.created[0][CHAMFER_CREATES - 2];
        let (edited, _) = sketch(ui.send(RequestBody::EditSketch {
            ops: vec![SketchOp::SetExpression {
                constraint: SketchRef::Name { name: distance },
                expression: "2 * 2".to_string(),
            }],
        }));
        let [a, _] = ends_of_line(&edited, chamfer).map(Vec3::from);
        // The rectangle is free, so its corner may have moved as well.
        let sharp = edited
            .points
            .iter()
            .find(|p| p.name == corner)
            .expect("the corner stays");
        assert!((a.dist(Vec3::from(sharp.position)) - 4.0).abs() < LINEAR_RESOLUTION);
        part(ui.send(RequestBody::FinishSketch { quality: None }));
        let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
            panic!("a file");
        };
        let mut fresh = Ui::new();
        fresh.send(RequestBody::Hello {
            version: PROTOCOL_VERSION,
        });
        let (reopened, _) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
        assert_eq!(reopened.features[0].status, FeatureStatus::Ok);
        let (again, _) = sketch(fresh.send(RequestBody::OpenSketch {
            feature: reopened.features[0].name,
            quality: None,
        }));
        assert_eq!(again.constraints.len(), edited.constraints.len());
        let equal = again
            .constraints
            .iter()
            .any(|c| matches!(c.constraint, ConstraintSpec::EqualDistance { .. }));
        assert_eq!(equal, matches!(size, SketchChamferSpec::Equal { .. }));
    }
}
