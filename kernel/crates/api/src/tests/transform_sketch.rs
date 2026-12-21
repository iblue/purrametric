//! Tests of Transform Sketch over the session: a move, a copy and a linked copy inserted as the UI asks for them, the
//! manipulator of their preview, the sketcher on a copy, what a copy would not keep, the part file, the variables that
//! drive the dimensions of a copy, and what is refused.

use pm_protocol::feature::{Coordinate, FeatureParameter, MotionAxes, SketchMotion, SketchResult, TransformPlacement};
use pm_protocol::sketch::{CopyLossView, DerivationKindSpec};
use pm_protocol::variables::{DriverView, VariableView};

use super::*;

/// The request that inserts `spec` at the marker.
fn insert(spec: FeatureSpec) -> RequestBody {
    RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec,
            expressions: Vec::new(),
        },
        quality: None,
    }
}

/// The Transform Sketch of `source` making `result` on `placement`, about the origin of the sketch along its axes, by
/// `motion`.
fn transform(source: NameId, result: SketchResult, placement: TransformPlacement, motion: SketchMotion) -> FeatureSpec {
    FeatureSpec::TransformSketch {
        source,
        result,
        placement,
        origin: None,
        axes: MotionAxes::Sketch,
        motion,
    }
}

/// Front, not flipped, as the placement of a copy.
fn front() -> TransformPlacement {
    TransformPlacement::Plane {
        placement: PlaneChoice::Base {
            plane: BasePlane::Front,
        },
        flip: false,
    }
}

/// The shift by `shift`.
fn shift(shift: [f64; 3]) -> SketchMotion {
    SketchMotion {
        shift,
        ..SketchMotion::NEUTRAL
    }
}

/// The sketch the main view shows for `feature`.
fn shown(views: &[ModelView], feature: NameId) -> &pm_protocol::model::SketchDisplay {
    views[0]
        .sketches
        .iter()
        .find(|s| s.feature == feature)
        .expect("the sketch is shown")
}

/// The positions of the points the main view shows for the sketch of `feature`.
fn positions(views: &[ModelView], feature: NameId) -> Vec<[f64; 3]> {
    shown(views, feature).points.iter().map(|p| p.position).collect()
}

/// A session with a 20 × 10 rectangle on Top: the sketch feature.
fn rectangle_part(ui: &mut Ui) -> NameId {
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let (feature, _) = rectangle_sketch(ui, 20.0, 10.0);
    feature
}

#[test]
fn a_move_moves_the_sketch_shows_nothing_of_its_own_and_its_handles_stand_at_the_shift() {
    let mut ui = Ui::new();
    let sketch = rectangle_part(&mut ui);
    let spec = transform(
        sketch,
        SketchResult::Move,
        TransformPlacement::Source,
        shift([0.0, 0.0, 10.0]),
    );
    let mut preview = |spec: &FeatureSpec| {
        let ReplyBody::Previewed {
            manipulator,
            changed_objects,
            views,
            ..
        } = ui.send(RequestBody::Preview {
            edit: FeatureEdit::Insert {
                spec: spec.clone(),
                expressions: Vec::new(),
            },
            quality: None,
        })
        else {
            panic!("a preview")
        };
        let frame = *manipulator.expect("a Transform Sketch has a manipulator");
        (frame.origin, changed_objects, views)
    };
    // The preview names the moved sketch as what the feature changes, where it will lie; a move that moves nothing
    // changes nothing; a copy is what is new.
    let (origin, changed, views) = preview(&spec);
    assert_eq!(origin, [0.0, 0.0, 10.0]);
    assert_eq!(changed, [sketch]);
    assert_eq!(shown(&views, sketch).frame.origin, [0.0, 0.0, 10.0]);
    let still = transform(
        sketch,
        SketchResult::Move,
        TransformPlacement::Source,
        SketchMotion::NEUTRAL,
    );
    assert_eq!(preview(&still).1, []);
    let (_, changed, views) = preview(&transform(sketch, SketchResult::Copy, front(), SketchMotion::NEUTRAL));
    assert_eq!(changed.len(), 1);
    assert_ne!(changed[0], sketch);
    assert_eq!(
        shown(&views, changed[0]).points.len(),
        shown(&views, sketch).points.len()
    );
    ui.send(RequestBody::EndPreview);
    let (moved, views) = part(ui.send(insert(spec.clone())));
    let feature = &moved.features[1];
    assert_eq!(ui.text(feature.name), "TransformSketch 1");
    assert_eq!((&feature.spec, &feature.status), (&spec, &FeatureStatus::Ok));
    assert_eq!(shown(&views, sketch).frame.origin, [0.0, 0.0, 10.0]);
    assert!(views[0].sketches.iter().all(|s| s.feature != feature.name));
    // A move is not hidden and not opened in the sketcher.
    let refused = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Hide {
            feature: feature.name,
            hidden: true,
        },
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    let refused = ui.refused(RequestBody::OpenSketch {
        feature: feature.name,
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    // A move lies where its sketch lies.
    let refused = ui.refused(insert(transform(
        sketch,
        SketchResult::Move,
        front(),
        SketchMotion::NEUTRAL,
    )));
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
}

#[test]
fn a_copy_is_a_sketch_of_its_own_with_the_geometry_of_its_source_and_keeps_its_edits() {
    let mut ui = Ui::new();
    let source = rectangle_part(&mut ui);
    let spec = transform(source, SketchResult::Copy, front(), SketchMotion::NEUTRAL);
    let (copied, views) = part(ui.send(insert(spec.clone())));
    let copy = copied.features[1].name;
    assert_eq!(copied.features[1].status, FeatureStatus::Ok);
    assert_eq!(copied.features[1].spec, spec);
    // The same points in its own frame: on Top (x, y) is (x, y, 0), on Front (x, 0, y).
    let turned: Vec<[f64; 3]> = positions(&views, source).iter().map(|p| [p[0], 0.0, p[1]]).collect();
    assert_eq!(positions(&views, copy), turned);
    // It opens in the sketcher with the dimensions of its source, under its own name, and keeps a new point.
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: copy,
        quality: None,
    }));
    assert_eq!(opened.constraints.len(), 4);
    assert!(ui.text(opened.constraints[0].name).starts_with("TransformSketch 1 / "));
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [40.0, 3.0, 0.0],
        }],
    }));
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    // Moved along the normal of Front, it keeps that point: the copy stays as the sketcher left it.
    let (moved, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: copy,
            spec: transform(source, SketchResult::Copy, front(), shift([0.0, 0.0, 5.0])),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(moved.features[1].status, FeatureStatus::Ok);
    let normal = shown(&views, copy).frame.z;
    let origin = shown(&views, copy).frame.origin;
    for (o, n) in origin.iter().zip(normal) {
        assert!((o - 5.0 * n).abs() < 1e-12, "{origin:?}");
    }
    assert_eq!(shown(&views, copy).points.len(), positions(&views, source).len() + 1);
}

#[test]
fn a_copy_outlives_its_source_and_is_moved_and_placed_without_it() {
    let mut ui = Ui::new();
    let source = rectangle_part(&mut ui);
    let copy_on = |placement, motion| transform(source, SketchResult::Copy, placement, motion);
    let (_, views) = part(ui.send(insert(copy_on(front(), SketchMotion::NEUTRAL))));
    let on_front = positions(&views, views[0].sketches[1].feature);
    let (made, _) = part(ui.send(insert(copy_on(TransformPlacement::Source, SketchMotion::NEUTRAL))));
    let [own, beside] = [made.features[1].name, made.features[2].name];
    let (left, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Remove { feature: source },
        quality: None,
    }));
    assert_eq!(left.features[0].status, FeatureStatus::Ok);
    assert_eq!(positions(&views, own), on_front);
    // The copy that lay where its source lay has no place anymore.
    assert!(
        matches!(&left.features[1].status, FeatureStatus::Failed { error } if error.code == "Reference.Lost"),
        "{:?}",
        left.features[1].status
    );
    // Both are changed on their page as before: moved, and placed on a plane, where the second keeps its sketch.
    let replace = |feature, spec| RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature,
            spec,
            expressions: Vec::new(),
        },
        quality: None,
    };
    let (_, views) = part(ui.send(replace(own, copy_on(front(), shift([5.0, 0.0, 0.0])))));
    let shifted: Vec<[f64; 3]> = on_front.iter().map(|p| [p[0] + 5.0, p[1], p[2]]).collect();
    assert_eq!(positions(&views, own), shifted);
    let (repaired, views) = part(ui.send(replace(beside, copy_on(front(), SketchMotion::NEUTRAL))));
    assert_eq!(repaired.features[1].status, FeatureStatus::Ok);
    assert_eq!(positions(&views, beside), on_front);
    // A linked copy takes its geometry of its source: the part has none anymore.
    let linked = transform(source, SketchResult::Link, front(), SketchMotion::NEUTRAL);
    let refused = ui.refused(replace(beside, linked));
    assert!(
        matches!(refused, RequestError::Refused { ref error } if error.code == "Reference.NotInInput"),
        "{refused:?}"
    );
}

#[test]
fn a_linked_copy_follows_its_source_and_is_not_edited() {
    let mut ui = Ui::new();
    let source = rectangle_part(&mut ui);
    let spec = transform(source, SketchResult::Link, front(), SketchMotion::NEUTRAL);
    let (linked, _) = part(ui.send(insert(spec.clone())));
    let link = linked.features[1].name;
    assert_eq!(linked.features[1].spec, spec);
    // A change of the source reaches the link: a point drawn in the source appears in the link.
    sketch(ui.send(RequestBody::OpenSketch {
        feature: source,
        quality: None,
    }));
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [40.0, 3.0, 0.0],
        }],
    }));
    let (_, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let turned: Vec<[f64; 3]> = positions(&views, source).iter().map(|p| [p[0], 0.0, p[1]]).collect();
    assert_eq!(positions(&views, link), turned);
    assert!(positions(&views, link).contains(&[40.0, 0.0, 3.0]));
    // A linked copy is not opened in the sketcher.
    let refused = ui.refused(RequestBody::OpenSketch {
        feature: link,
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    // Made a copy, it takes the source as it is now and opens in the sketcher.
    let (copied, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: link,
            spec: transform(source, SketchResult::Copy, front(), SketchMotion::NEUTRAL),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(copied.features[1].status, FeatureStatus::Ok);
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: link,
        quality: None,
    }));
    assert_eq!(opened.points.len(), positions(&views, source).len());
    ui.send(RequestBody::CancelSketch);
}

#[test]
fn a_copy_tells_what_it_would_not_keep_and_holds_it() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let (converted, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::Derive {
            kind: DerivationKindSpec::Convert,
            sources: vec![end.face],
            construction: false,
        }],
    }));
    let (finished, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let source = finished.features[2].name;
    let ReplyBody::SketchCopyLosses { losses } = ui.send(RequestBody::SketchCopyLosses { source, link: false }) else {
        panic!("the losses");
    };
    assert_eq!(
        losses,
        vec![CopyLossView::Held {
            derivation: converted.derivations[0].name,
            kind: DerivationKindSpec::Convert,
            sources: vec![end.face],
        }]
    );
    // A linked copy keeps what the source derives.
    let ReplyBody::SketchCopyLosses { losses } = ui.send(RequestBody::SketchCopyLosses { source, link: true }) else {
        panic!("the losses");
    };
    assert!(losses.is_empty());
    // The copy holds the conversion: it has no sources, and its sketch says so.
    let (copied, _) = part(ui.send(insert(transform(
        source,
        SketchResult::Copy,
        front(),
        SketchMotion::NEUTRAL,
    ))));
    let copy = copied.features[3].name;
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: copy,
        quality: None,
    }));
    assert!(opened.derivations[0].held && opened.derivations[0].sources.is_empty());
    assert_eq!(opened.regions.len(), 1, "the held sides still bound the region");
    ui.send(RequestBody::CancelSketch);
}

#[test]
fn moves_copies_links_and_held_derivations_survive_the_file() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::Derive {
            kind: DerivationKindSpec::Convert,
            sources: vec![end.face],
            construction: false,
        }],
    }));
    let (finished, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let source = finished.features[2].name;
    part(ui.send(insert(transform(
        source,
        SketchResult::Copy,
        front(),
        SketchMotion::NEUTRAL,
    ))));
    let turn = SketchMotion {
        shift: [1.0, 2.0, 3.0],
        axis: Coordinate::X,
        angle: 0.5,
    };
    part(ui.send(insert(FeatureSpec::TransformSketch {
        source,
        result: SketchResult::Link,
        placement: TransformPlacement::Source,
        origin: Some(PointChoice::Origin),
        axes: MotionAxes::World,
        motion: turn,
    })));
    let (before, views) = part(ui.send(insert(transform(
        source,
        SketchResult::Move,
        TransformPlacement::Source,
        shift([0.0, 0.0, 2.0]),
    ))));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (opened, opened_views) = part(ui.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert_eq!(opened.features, before.features);
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    // The same sketches where they lay, with the same points; the buffers of their curves lie elsewhere in the reply.
    let placed = |views: &[ModelView]| {
        views[0]
            .sketches
            .iter()
            .map(|s| (s.feature, s.frame, s.points.clone()))
            .collect::<Vec<_>>()
    };
    assert_eq!(placed(&opened_views), placed(&views));
    let ReplyBody::PartFile { content: again } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(again, content);
}

#[test]
fn a_transform_of_a_sketch_behind_the_marker_or_of_no_sketch_is_refused() {
    let mut ui = Ui::new();
    let source = rectangle_part(&mut ui);
    let (_, region) = rectangle_sketch(&mut ui, 5.0, 5.0);
    // Of a region, which is no sketch.
    let refused = ui.refused(insert(transform(
        region,
        SketchResult::Link,
        front(),
        SketchMotion::NEUTRAL,
    )));
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    // Of a sketch behind the marker, which the input of the feature does not have.
    part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::SetRollback { position: 0 },
        quality: None,
    }));
    let refused = ui.refused(insert(transform(
        source,
        SketchResult::Copy,
        front(),
        SketchMotion::NEUTRAL,
    )));
    assert!(
        matches!(refused, RequestError::Refused { ref error } if error.code == "Reference.NotInInput"),
        "{refused:?}"
    );
    let refused = ui.refused(RequestBody::SketchCopyLosses { source, link: false });
    assert!(
        matches!(refused, RequestError::Refused { ref error } if error.code == "Reference.NotInInput"),
        "{refused:?}"
    );
}

#[test]
fn variables_drive_the_motion_and_the_dimensions_of_a_copy() {
    let mut ui = Ui::new();
    let source = rectangle_part(&mut ui);
    let row = |name: &str, expression: &str| VariableView {
        name: name.to_string(),
        expression: expression.to_string(),
    };
    part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::SetVariables {
            variables: vec![row("h", "4")],
            renames: Vec::new(),
        },
        quality: None,
    }));
    let height = FeatureParameter::Vector { axis: Coordinate::Z };
    let (copied, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: transform(
                source,
                SketchResult::Copy,
                TransformPlacement::Source,
                SketchMotion::NEUTRAL,
            ),
            expressions: vec![DriverView {
                number: height,
                expression: "=h".to_string(),
            }],
        },
        quality: None,
    }));
    let copy = &copied.features[1];
    assert_eq!(
        copy.spec,
        transform(
            source,
            SketchResult::Copy,
            TransformPlacement::Source,
            shift([0.0, 0.0, 4.0])
        )
    );
    assert_eq!(shown(&views, copy.name).frame.origin, [0.0, 0.0, 4.0]);
    // A dimension of the copy driven by h follows it, as one of a sketch does.
    let copy = copy.name;
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: copy,
        quality: None,
    }));
    let corner = |x: f64, y: f64| {
        opened
            .points
            .iter()
            .find(|p| p.position == [x, y, 0.0])
            .expect("a corner of the rectangle")
            .name
    };
    let side = (corner(20.0, 0.0), corner(20.0, 10.0));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::PointPointDistance {
                    a: SketchRef::Name { name: side.0 },
                    b: SketchRef::Name { name: side.1 },
                    value: 10.0,
                },
            },
            SketchOp::SetExpression {
                constraint: created(0),
                expression: "=h * 2".to_string(),
            },
        ],
    }));
    let width = drawn.created[0][0];
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::SetVariables {
            variables: vec![row("h", "6")],
            renames: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(shown(&views, copy).frame.origin, [0.0, 0.0, 6.0]);
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: copy,
        quality: None,
    }));
    let dimension = opened
        .constraints
        .iter()
        .find(|c| c.name == width)
        .and_then(|c| c.dimension.as_ref())
        .expect("the width");
    assert!((dimension.value - 12.0).abs() < 1e-9, "{}", dimension.value);
    ui.send(RequestBody::CancelSketch);
}
