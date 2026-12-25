//! The references a feature holds when its page changes it: the model before it may have moved on since they were made,
//! so that no object there goes by the name of one any more although it still finds what it means.

use super::*;

/// The size of the first fillet, in mm: well below half of the slot and of the block.
const RADIUS: f64 = 1.0;

/// A fillet of `target` with `radius`.
fn fillet(target: NameId, radius: f64) -> FeatureSpec {
    FeatureSpec::Fillet {
        sets: vec![FilletSet {
            targets: vec![target],
            size: radius,
            controls: Vec::new(),
        }],
        size_kind: FilletSizeKind::Radius,
        propagate: true,
        propagates_over: PropagatesOver::BodyAsRounded,
        overflow: Overflow::ByConvexity,
        cross_section: FilletCrossSection::Circular,
        transition: FilletTransition::Straight,
    }
}

/// Applies `edit` and returns the part and its views.
fn edited(ui: &mut Ui, edit: FeatureEdit) -> (PartView, Vec<ModelView>) {
    part(ui.send(RequestBody::Edit { edit, quality: None }))
}

/// The edit that gives `feature` the parameters `spec`.
fn replacing(feature: NameId, spec: FeatureSpec) -> FeatureEdit {
    FeatureEdit::Replace {
        feature,
        spec,
        expressions: Vec::new(),
    }
}

/// How many blends `view` shows.
fn blends(ui: &Ui, view: &ModelView) -> usize {
    let is_blend = |face: &&NameId| ui.text(**face).contains("· Blend(");
    view.bodies[0].faces.iter().filter(is_blend).count()
}

#[test]
fn a_fillet_changes_its_size_although_a_slot_before_it_has_split_its_edge_since() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    let lid = views[0].faces.iter().find(|f| f.face == lid).expect("the lid");
    // The Edge of the lid along y = 0, from x = 0 to 20.
    let along = |middle: [f64; 3]| close(middle, [10.0, 0.0, 10.0]);
    let edge = lid.edges.iter().find(|e| along(e.middle)).expect("the long edge").edge;
    let insert = |spec| FeatureEdit::Insert {
        spec,
        expressions: Vec::new(),
    };
    let (rounded, views) = edited(&mut ui, insert(fillet(edge, RADIUS)));
    let round = rounded.features[2].name;
    assert_eq!(blends(&ui, &views[0]), 1);
    // A slot across the edge, before the fillet: x from 8 to 12, y from 0 to 4, through the block.
    edited(&mut ui, FeatureEdit::SetRollback { position: 2 });
    let (slot, _) = edited(
        &mut ui,
        insert(FeatureSpec::Sketch {
            placement: PlaneChoice::Base { plane: BasePlane::Top },
            flip: false,
        }),
    );
    let feature = slot.features[2].name;
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let ops = rectangle(4.0, 4.0).into_iter().map(|op| match op {
        SketchOp::AddPoint { position: [x, y, z] } => SketchOp::AddPoint {
            position: [x + 8.0, y, z],
        },
        other => other,
    });
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: ops.collect() }));
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let mut cut = blind(vec![drawn.regions[0].name], 10.0);
    let FeatureSpec::Extrude { result, .. } = &mut cut else {
        panic!("an extrusion")
    };
    *result = ProfileResult::Solid {
        operation: ToolOperation::Remove {
            scope: views[0].bodies.iter().map(|b| b.name).collect(),
        },
    };
    edited(&mut ui, insert(cut));
    let (split, views) = edited(&mut ui, FeatureEdit::SetRollback { position: 5 });
    assert_eq!(split.features[4].status, FeatureStatus::Ok);
    assert_eq!(blends(&ui, &views[0]), 2, "one on either side of the slot");
    // The page sends the parameters of the fillet as the part shows them, with another radius.
    let FeatureSpec::Fillet { sets, .. } = &split.features[4].spec else {
        panic!("a fillet")
    };
    let held = sets[0].targets[0];
    let shown = views[0].faces.iter().flat_map(|f| &f.edges).any(|e| e.edge == held);
    assert!(!shown, "the edge as it was is gone");
    let larger = replacing(round, fillet(held, 1.5 * RADIUS));
    previewed(ui.send(RequestBody::Preview {
        edit: larger.clone(),
        quality: None,
    }));
    ui.send(RequestBody::EndPreview);
    let (changed, views) = edited(&mut ui, larger);
    assert_eq!(changed.features[4].status, FeatureStatus::Ok);
    assert_eq!(blends(&ui, &views[0]), 2);
    // Only the feature that holds the reference takes the name of what is gone.
    let refused = ui.refused(RequestBody::Edit {
        edit: insert(fillet(held, RADIUS)),
        quality: None,
    });
    assert!(
        matches!(refused, RequestError::Refused { ref error } if error.code == "Reference.Lost"),
        "{refused:?}"
    );
}
