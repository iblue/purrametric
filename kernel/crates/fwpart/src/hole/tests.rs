//! Tests of the translation of the old hole: small old parts on the block of 20 × 10 × 5, each against the volume the
//! earlier kernel builds of it.

use std::f64::consts::PI;

use pm_features::{Feature, FeatureParameter, HoleEnd, HoleFeature, HoleHead, STANDARD_DRILL_POINT_ANGLE};
use serde_json::{Value, json};

use crate::TranslationError;
use crate::tests::{assert_volumes, block, drivers, top_located, translate, translate_with};

/// The old sketch `F3` of point entities at `points` on the top of the block, and a point of construction geometry at
/// (1, 1), which the old holes did not stand at.
fn points_on_top(points: &[[f64; 2]]) -> Value {
    let mut located = top_located();
    located["frame"] = json!({"origin": [0, 0, 5], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]});
    points_sketch(json!({"kind": "face", "id": "F2.C1"}), points, located)
}

/// The old sketch `F3` of point entities at `points` and a point of construction geometry on `plane`.
fn points_sketch(plane: Value, points: &[[f64; 2]], located: Value) -> Value {
    let mut olds: Vec<Value> = points
        .iter()
        .enumerate()
        .map(|(i, [x, y])| json!({"id": format!("q{i}"), "x": x, "y": y}))
        .collect();
    olds.push(json!({"id": "c", "x": 1, "y": 1}));
    let mut entities: Vec<Value> = (0..points.len())
        .map(|i| json!({"id": format!("h{i}"), "type": "point", "p": format!("q{i}")}))
        .collect();
    entities.push(json!({"id": "hc", "type": "point", "p": "c", "construction": true}));
    json!({
        "id": "F3", "type": "sketch", "plane": plane, "points": olds, "entities": entities, "constraints": [],
        "located": located
    })
}

/// The block, the sketch `sketch` and the old hole `hole` (`F4`, of the sketch `F3`).
fn drilled(sketch: Value, mut hole: Value) -> Vec<Value> {
    hole["id"] = json!("F4");
    hole["type"] = json!("hole");
    hole["sketch"] = json!("F3");
    let mut features = block();
    features.push(sketch);
    features.push(hole);
    features
}

/// The Hole of the kernel at the end of a translation.
fn hole_of(features: &[Feature]) -> &HoleFeature {
    match features.last() {
        Some(Feature::Hole(hole)) => hole,
        other => panic!("no hole at the end: {other:?}"),
    }
}

#[test]
fn a_standard_hole_drills_the_diameter_of_the_old_table_and_ignores_the_measures_of_a_custom_one() {
    let features = drilled(
        points_on_top(&[[5.0, 5.0]]),
        json!({"standard": "iso", "size": "M5", "kind": "simple", "fit": "normal", "end": "blind", "depth": 3,
               "diameter": 1, "cboreDiameter": 9}),
    );
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let hole = hole_of(translation.part.features());
    assert_eq!(hole.shape().diameter, 5.5);
    assert_eq!(hole.shape().head, HoleHead::Plain);
    assert_eq!(hole.shape().tip_angle, STANDARD_DRILL_POINT_ANGLE);
    assert_eq!(hole.end(), HoleEnd::Blind(3.0));
    assert_eq!(hole.locations().len(), 1);
    assert_volumes(&translation, &[915.6393117912521]);
}

#[test]
fn a_hole_without_a_tip_has_a_flat_bottom_at_every_point_that_is_no_construction_geometry() {
    let features = drilled(
        points_on_top(&[[5.0, 5.0], [15.0, 5.0]]),
        json!({"kind": "simple", "diameter": 2, "end": "blind", "depth": 3, "tip": false}),
    );
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let hole = hole_of(translation.part.features());
    assert_eq!(hole.shape().tip_angle, PI);
    assert_eq!(hole.locations().len(), 2);
    assert_volumes(&translation, &[981.1504440784615]);
}

#[test]
fn a_standard_counterbore_takes_the_normal_fit_for_a_fit_it_does_not_take_and_goes_through() {
    let features = drilled(
        points_on_top(&[[10.0, 5.0]]),
        json!({"standard": "iso", "size": "M3", "kind": "cbore", "fit": "tap", "end": "through", "depth": 1}),
    );
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let hole = hole_of(translation.part.features());
    assert_eq!(hole.shape().diameter, 3.4);
    assert_eq!(
        hole.shape().head,
        HoleHead::Counterbore {
            diameter: 6.5,
            depth: 3.4
        }
    );
    assert_eq!(hole.end(), HoleEnd::ThroughAll);
    assert_volumes(&translation, &[872.6508293977578]);
}

#[test]
fn a_custom_countersink_takes_its_diameter_and_angle_and_passes_the_size_and_fit_of_a_standard() {
    // The size and the fit of a standard the user chose before, which the old regeneration did not read.
    let features = drilled(
        points_on_top(&[[10.0, 5.0]]),
        json!({"kind": "csk", "diameter": 3, "cskDiameter": 6, "cskAngle": 90, "end": "blind", "depth": 4,
               "size": "M8", "fit": "close"}),
    );
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_volumes(&translation, &[955.4648824566489]);
}

#[test]
fn a_flipped_hole_runs_along_the_normal_of_its_sketch() {
    // On the old front plane under the block, the hole runs up into it only with `flip`.
    let located = json!({"frame": {"origin": [0, 0, 0], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}});
    let features = drilled(
        points_sketch(json!({"kind": "std", "id": "front"}), &[[10.0, 5.0]], located),
        json!({"kind": "cbore", "diameter": 3, "cboreDiameter": 6, "cboreDepth": 2, "end": "blind", "depth": 4,
               "flip": true}),
    );
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_volumes(&translation, &[927.1905485743407]);
}

#[test]
fn the_depth_of_a_blind_hole_follows_its_expression() {
    let features = drilled(
        points_on_top(&[[10.0, 5.0]]),
        json!({"standard": "iso", "size": "M6", "kind": "simple", "fit": "tap", "end": "blind", "depth": "=d-1",
               "tip": false}),
    );
    let translation = translate_with(json!([{"name": "d", "expr": "4"}]), features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(hole_of(translation.part.features()).shape().diameter, 5.0);
    let at = translation.part.features().len() - 1;
    assert_eq!(
        drivers(&translation, at),
        [(FeatureParameter::HoleDepth, "d-1".to_string())]
    );
    assert_volumes(&translation, &[941.0951377451918]);
}

#[test]
fn a_hole_the_old_format_does_not_describe_is_not_translated() {
    let refused = |hole: Value| translate(drilled(points_on_top(&[[10.0, 5.0]]), hole)).err();
    let base = json!({"kind": "simple", "diameter": 2, "end": "blind", "depth": 3});
    let with = |key: &str, value: Value| {
        let mut hole = base.clone();
        hole[key] = value;
        hole
    };
    for hole in [
        with("kind", json!("tapped")),
        with("end", json!("upToNext")),
        with("standard", json!("ansi")),
        with("standard", json!("iso")),
    ] {
        assert!(
            matches!(refused(hole.clone()), Some(TranslationError::Unsupported(_))),
            "{hole}"
        );
    }
    match refused(with("taper", json!(1))) {
        Some(TranslationError::Unsupported(text)) => assert!(text.contains("taper = 1"), "{text}"),
        other => panic!("a field the translation does not read: {other:?}"),
    }
    let without_points = drilled(points_on_top(&[]), base);
    assert!(matches!(
        translate(without_points).err(),
        Some(TranslationError::Unresolved(_))
    ));
}
