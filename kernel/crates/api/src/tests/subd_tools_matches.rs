//! The associative Match: recorded in the open cage, kept in the feature, applied again when the part regenerates, listed
//! in the view, removed by its own request, written to the file and read back.

use pm_numerics::Vec3;
use pm_protocol::part::FeatureStatus;
use pm_protocol::subd::{SubdKind, SubdMatchContinuity, SubdOp};

use super::subd_session::{finish, vertex};
use super::subd_tools::{Model, plane_at};
use super::*;

/// The sketch line (30, 0) to (40, 5) as the match of a plane of 4 × 2 faces placed beside it.
fn associative(model: &mut Model) -> pm_protocol::subd::SubdView {
    model.cage.edit(vec![plane_at([30.0, 0.0, 3.0], 10.0, 4.0, [4, 2])]);
    let line = model.line;
    model
        .cage
        .edit(vec![SubdOp::Match {
            chain: (1..=5).map(vertex).collect(),
            target: vec![line],
            continuity: SubdMatchContinuity::G0,
            associative: true,
        }])
        .view
}

/// The corners of the body of the Subd feature in the part of the session, as the file of the session gives them.
fn corners(ui: &mut Ui) -> Vec<Vec3> {
    let state = super::subd_session::state_of(ui);
    let state = state.current();
    let world = state.world();
    let body = state
        .bodies()
        .iter()
        .copied()
        .find(|&b| world.body(b).name().to_text().contains("Subd"))
        .expect("the body of the cage");
    world.body(body).vertices().map(|v| v.point()).collect()
}

/// The distance of `point` from the segment of the line (30, 0) to (40, 5) moved up by `up`, in the plane z = 0.
fn distance_from_line(point: Vec3, up: f64) -> f64 {
    let (a, b) = (Vec3::new(30.0, up, 0.0), Vec3::new(40.0, 5.0 + up, 0.0));
    let along = (b - a).normalized().expect("a direction");
    let off = point - a;
    (off - along * off.dot(along)).length()
}

#[test]
fn an_associative_match_is_recorded_listed_undone_and_removed_as_steps_of_the_history() {
    let mut model = Model::build();
    let line = model.line;
    let view = associative(&mut model);
    assert_eq!(view.matches.len(), 1);
    assert_eq!(view.matches[0].chain, vec![1, 2, 3, 4, 5]);
    assert_eq!(view.matches[0].target, vec![line]);
    assert_eq!(view.matches[0].continuity, SubdMatchContinuity::G0);
    // Undo takes the match back with the cage of the edit, redo returns both.
    assert!(
        model
            .cage
            .apply(RequestBody::UndoSubd { quality: None })
            .view
            .matches
            .is_empty()
    );
    assert_eq!(
        model
            .cage
            .apply(RequestBody::RedoSubd { quality: None })
            .view
            .matches
            .len(),
        1
    );
    // A request removes it, as a step of the history, and the cage stays as the match made it.
    let before = model.cage.held.vertices.clone();
    let removed = model.cage.apply(RequestBody::RemoveSubdMatch {
        index: 0,
        quality: None,
    });
    assert!(removed.view.matches.is_empty());
    assert_eq!(model.cage.held.vertices, before);
    assert_eq!(
        model
            .cage
            .apply(RequestBody::UndoSubd { quality: None })
            .view
            .matches
            .len(),
        1,
        "undone"
    );
    let error = model.cage.refused(RequestBody::RemoveSubdMatch {
        index: 1,
        quality: None,
    });
    assert!(matches!(error, RequestError::BadRequest { .. }), "{error:?}");
    // A preview does not record, and a Match that is not flagged does not either.
    let previewed = model.cage.preview(vec![SubdOp::Match {
        chain: (1..=5).map(vertex).collect(),
        target: vec![line],
        continuity: SubdMatchContinuity::G0,
        associative: false,
    }]);
    assert_eq!(previewed.view.matches.len(), 1, "the one the state holds");
}

#[test]
fn a_cage_finished_with_a_match_follows_its_target_when_the_sketch_changes() {
    let mut model = Model::build();
    let (sketch_feature, line) = (model.curves_sketch, model.line);
    associative(&mut model);
    finish(&mut model.cage.ui);
    let ui = &mut model.cage.ui;
    // The two ends of the matched chain are corners of the body, on the line of the sketch.
    let before = corners(ui);
    let on_line: Vec<&Vec3> = before.iter().filter(|c| distance_from_line(**c, 0.0) < 1e-6).collect();
    assert_eq!(on_line.len(), 2, "{before:?}");
    // The line is moved up by 10 in its sketch.
    sketch(ui.send(RequestBody::OpenSketch {
        feature: sketch_feature,
        quality: None,
    }));
    for target in [[35.0, 7.5, 0.0], [35.0, 12.5, 0.0]] {
        sketch(ui.send(RequestBody::DragSketchEntity {
            entity: line,
            grab: [35.0, 2.5, 0.0],
            target,
            sight: None,
        }));
    }
    sketch(ui.send(RequestBody::EndDrag { ops: Vec::new() }));
    let (closed, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert!(
        closed.features.iter().all(|f| f.status == FeatureStatus::Ok),
        "the part regenerates: {:?}",
        closed.features.iter().map(|f| &f.status).collect::<Vec<_>>()
    );
    let after = corners(ui);
    let followed: Vec<&Vec3> = after.iter().filter(|c| distance_from_line(**c, 10.0) < 1e-6).collect();
    assert_eq!(
        followed.len(),
        2,
        "the corners of the chain lie on the moved line: {after:?}"
    );
    assert!(
        after.iter().all(|c| distance_from_line(*c, 0.0) > 1e-3),
        "the old place is left: {after:?}"
    );
}

#[test]
fn the_matches_survive_the_file_and_a_broken_one_is_refused() {
    let mut model = Model::build();
    associative(&mut model);
    finish(&mut model.cage.ui);
    let ReplyBody::PartFile { content } = model.cage.ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains("\"matches\""), "{content}");
    let mut ui = Ui::new();
    let (opened, _) = part(ui.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    let feature = opened.features.last().expect("the cage").name;
    let ReplyBody::Subd { subd, .. } = ui.send(RequestBody::OpenSubd {
        feature,
        thickness: None,
        quality: None,
    }) else {
        panic!("the cage")
    };
    assert_eq!(subd.matches.len(), 1);
    assert_eq!(subd.matches[0].chain, vec![1, 2, 3, 4, 5]);
    // A match whose chain has a single vertex is no match.
    let broken = content.replacen("\"chain\":[1,2,3,4,5]", "\"chain\":[1]", 1);
    assert_ne!(broken, content, "the chain is written as numbers");
    let error = Ui::new().refused(RequestBody::OpenPart {
        content: broken,
        quality: None,
    });
    assert!(matches!(error, RequestError::BadRequest { .. }), "{error:?}");
    // A continuity the kernel does not have.
    let broken = content.replacen("\"continuity\":\"g0\"", "\"continuity\":\"g2\"", 1);
    assert_ne!(broken, content, "the continuity is written as its name");
    let error = Ui::new().refused(RequestBody::OpenPart {
        content: broken,
        quality: None,
    });
    assert!(matches!(error, RequestError::BadRequest { .. }), "{error:?}");
}

#[test]
fn a_chain_whose_vertices_are_gone_fails_the_feature_with_its_code_and_a_feature_cannot_move_before_its_target() {
    let mut model = Model::build();
    let (sketch_feature, subd_feature) = (model.curves_sketch, model.cage.feature);
    associative(&mut model);
    finish(&mut model.cage.ui);
    // The cage is opened again and its faces deleted: the vertices of the chain are gone.
    model.cage.open_again();
    let faces: Vec<_> = model
        .cage
        .held
        .numbers(SubdKind::Face)
        .into_iter()
        .map(super::subd_session::face)
        .collect();
    model.cage.edit(vec![SubdOp::Delete { elements: faces }]);
    model.cage.edit(vec![plane_at([0.0, 0.0, 0.0], 2.0, 2.0, [1, 1])]);
    let (part_after, _) = finish(&mut model.cage.ui);
    let status = &part_after.features.last().expect("the cage").status;
    let FeatureStatus::Failed { error } = status else {
        panic!("the feature fails, not {status:?}")
    };
    assert_eq!(error.code, "Subd.MatchChainGone");
    assert_eq!(error.numbers, vec![0.0], "the first match");
    assert_eq!(error.objects.len(), 5, "the vertices of the chain, as they were named");
    // A feature behind the sketch of its target stays there.
    let refused = model.cage.ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Move {
            feature: subd_feature,
            to: 0,
        },
        quality: None,
    });
    let RequestError::Refused { error } = &refused else {
        panic!("a refused move, got {refused:?}")
    };
    assert_eq!(error.code, "Reorder.DependsOn");
    assert!(error.objects.contains(&sketch_feature));
}

#[test]
fn a_cage_without_matches_writes_an_empty_list() {
    let mut model = Model::build();
    model.cage.edit(vec![plane_at([30.0, 0.0, 3.0], 10.0, 4.0, [4, 2])]);
    finish(&mut model.cage.ui);
    let ReplyBody::PartFile { content } = model.cage.ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains("\"matches\":[]"));
}
