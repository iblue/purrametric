//! Tests of the translation of an old `pipeCut`: along an edge, along the edges of a face, and what it does not read.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_features::Feature;
use pm_topology::BodyKind;
use serde_json::{Value, json};

use crate::TranslationError;
use crate::tests::{Translated, block, top_located, translate};

/// The block with an old pipe cut of `fields` after it, translated.
fn with(fields: Value) -> Result<Translated, TranslationError> {
    let mut features = block();
    let mut cut = json!({"id": "F3", "type": "pipeCut", "num": 1});
    for (key, value) in fields.as_object().expect("fields").iter() {
        cut[key] = value.clone();
    }
    features.push(cut);
    translate(features)
}

/// The total area of the bodies of the last state of `translation`, and whether they are all sheets.
fn sheet_area(translation: &Translated) -> (f64, bool) {
    let state = translation.part.current();
    let world = state.world();
    let mut total = 0.0;
    let mut sheets = true;
    for &b in state.bodies() {
        let body = world.body(b);
        sheets &= body.kind() == BodyKind::Sheet;
        total += body.faces().map(|f| f.area().expect("converges")).sum::<f64>();
    }
    (total, sheets)
}

#[test]
fn an_old_pipe_cut_along_an_edge_of_the_block_is_a_pipe_cut_of_its_radius() {
    // The top and the side at the edge lose a strip of 20 × 2 each, both ends a quarter disc of radius 2.
    let translation = with(json!({
        "radius": 2,
        "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}],
        "faces": []
    }))
    .expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let Feature::PipeCut(cut) = &translation.part.features()[2] else {
        panic!("a pipe cut");
    };
    assert_eq!((cut.edges().len(), cut.faces().len(), cut.radius()), (1, 0, 2.0));
    let (area, sheets) = sheet_area(&translation);
    assert!(sheets);
    assert!((area - (620.0 - 2.0 * PI)).abs() < 1e-6, "{area}");
}

#[test]
fn an_old_pipe_cut_of_a_face_cuts_along_every_edge_of_the_face() {
    // The top keeps 16 × 6; each side loses the strip of height 2 along its top edge.
    let translation =
        with(json!({"radius": 2, "edges": [], "faces": ["F2.C1"], "located": top_located()})).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let (area, _) = sheet_area(&translation);
    let expected = 16.0 * 6.0 + 200.0 + 2.0 * 20.0 * 3.0 + 2.0 * 10.0 * 3.0;
    assert!((area - expected).abs() < 1e-6, "{area}");
}

#[test]
fn an_expression_as_the_radius_and_a_field_it_does_not_read_are_unsupported() {
    let edge = json!([{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]);
    for fields in [
        json!({"radius": "=2", "edges": edge.clone()}),
        json!({"radius": 2, "edges": edge, "taper": 1}),
    ] {
        assert!(matches!(with(fields), Err(TranslationError::Unsupported(_))));
    }
}
