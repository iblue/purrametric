//! Tests of the translation of old fills by their fairing: the thin plate of the old default as the fairing thin plate
//! of the kernel (the dome over walls, the height field over a lean face, the band of profiles between two rims), the
//! guides it does not take, and the continuity `auto`. The old parts are located as the earlier code base located them,
//! and the volumes are those the earlier kernel built of them.

use pm_features::{Fairing, Feature};
use pm_geometry::Continuity;
use serde_json::{Value, json};

use crate::TranslationError;
use crate::tests::{kinds, translate, volumes};

/// The old cylinder of radius 10 about the old y axis, 17 high: the circle `F1` on the old top plane extruded, `F2`.
fn cylinder() -> Vec<Value> {
    vec![
        json!({
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "top"},
            "points": [{"id": "O", "x": 0, "y": 0, "fixed": true}],
            "entities": [{"id": "e1", "type": "circle", "c": "O", "r": 10}], "constraints": [], "seq": 2,
            "located": null
        }),
        json!({"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": 17, "flip": false, "sketch": "F1"}),
    ]
}

/// The old Delete Face of the mode fill of the face `face` of the cylinder at `at` with the normal `normal`, held at
/// `continuity`, with the fields `extra`.
fn delete_and_fill(face: &str, at: [f64; 3], normal: [f64; 3], continuity: &str, extra: Value) -> Value {
    let mut feature = json!({
        "id": "F3", "type": "deleteFace", "faces": [face], "mode": "fill", "continuity": continuity, "edges": [],
        "located": {"faces": {face: [{"name": face, "at": at, "normal": normal}]}}
    });
    if let (Some(fields), Some(more)) = (feature.as_object_mut(), extra.as_object()) {
        fields.extend(more.clone());
    }
    feature
}

/// The top of the cylinder, deleted and filled.
fn top(continuity: &str, extra: Value) -> Value {
    delete_and_fill(
        "F2.C1",
        [-3.5851174709942715, 17.0, -0.1260447157479252],
        [0.0, 1.0, 0.0],
        continuity,
        extra,
    )
}

/// The side of the cylinder, deleted and filled: the band between its caps.
fn side(continuity: &str) -> Value {
    delete_and_fill(
        "F2.S.e1",
        [9.258149102054569, 8.045258785593132, 3.7797718455121294],
        [0.9258149102054569, 0.0, 0.37797718455121293],
        continuity,
        json!({}),
    )
}

/// The fairing of the fill of the translation, its fourth feature.
fn fairing(features: &[Feature]) -> Fairing {
    let Feature::MeowNurbs(fill) = &features[3] else {
        panic!("a fill");
    };
    fill.fairing()
}

/// Asserts the one volume of the translation against the earlier kernel's within the share `within`.
fn assert_volume(features: Vec<Value>, expected: f64, within: f64) -> Vec<Feature> {
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let got = volumes(&translation);
    assert_eq!(got.len(), 1, "{got:?}");
    assert!(
        (got[0] - expected).abs() < within * expected,
        "{} instead of {expected}",
        got[0]
    );
    translation.part.features().to_vec()
}

#[test]
fn the_tangent_fill_of_a_cylinders_top_is_the_dome_of_the_thin_plate() {
    // The earlier kernel: 7500.188672; the plate's dome over a disc, π R² H + 11/16 π R³, is 7500.66.
    let features = assert_volume(
        [cylinder(), vec![top("G1", json!({}))]].concat(),
        7500.188672057637,
        2e-4,
    );
    assert_eq!(fairing(&features), Fairing::ThinPlate);
}

#[test]
fn the_fill_by_meownurbs_stays_meownurbs() {
    let translation =
        translate([cylinder(), vec![top("G1", json!({"fairing": "meowNURBS"}))]].concat()).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(fairing(translation.part.features()), Fairing::MeowNurbs);
}

#[test]
fn the_band_between_two_caps_tangent_to_them_is_the_old_band_of_profiles() {
    // The profiles leave both rims horizontally at a quarter of the chord: the earlier kernel's volumes, the band's
    // closed forms to 10⁻¹¹.
    let features = assert_volume([cylinder(), vec![side("G2")]].concat(), 6598.876628528763, 1e-6);
    assert_eq!(fairing(&features), Fairing::ThinPlate);
    assert_volume([cylinder(), vec![side("G1")]].concat(), 6289.970586272853, 1e-6);
    // held in position only: ruled, the cylinder again
    assert_volume([cylinder(), vec![side("G0")]].concat(), 5340.707511102649, 1e-6);
}

#[test]
fn the_tangent_fill_of_a_cones_top_is_the_height_field_of_the_thin_plate() {
    // The frustum from 10 to 6 over 8, revolved about the old y axis; its top deleted and filled tangent to the cone,
    // which leans on the plane: the earlier kernel 1979.027622.
    let features = vec![
        json!({
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
            "points": [
                {"id": "p0", "x": 0, "y": 0}, {"id": "p1", "x": 10, "y": 0},
                {"id": "p2", "x": 6, "y": 8}, {"id": "p3", "x": 0, "y": 8}
            ],
            "entities": [
                {"id": "e0", "type": "line", "p1": "p0", "p2": "p1"}, {"id": "e1", "type": "line", "p1": "p1", "p2": "p2"},
                {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"}, {"id": "e3", "type": "line", "p1": "p3", "p2": "p0"}
            ],
            "constraints": [], "seq": 9, "located": null
        }),
        json!({
            "id": "F2", "type": "revolve", "op": "add", "end": "blind", "angle": 360, "flip": false, "sketch": "F1",
            "axis": "e3"
        }),
        delete_and_fill(
            "F2.S.e2",
            [-2.151070482596564, 8.0, 0.07562682944875476],
            [0.0, 1.0, 0.0],
            "G1",
            json!({}),
        ),
    ];
    assert_volume(features, 1979.0276217247474, 2e-3);
}

#[test]
fn guides_of_a_fill_by_the_thin_plate_change_nothing() {
    // The old fill drew only meowNURBS toward its guides: of the thin plate they are read and left out.
    let guided = top(
        "G1",
        json!({"guides": [{"kind": "sketchCurve", "sketch": "F1", "entity": "e1"}], "guideStrength": 0.8}),
    );
    let translation = translate([cylinder(), vec![guided]].concat()).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let Feature::MeowNurbs(fill) = &translation.part.features()[3] else {
        panic!("a fill: {:?}", kinds(&translation));
    };
    assert!(fill.guides().is_empty());
    assert_eq!(fill.fairing(), Fairing::ThinPlate);
}

#[test]
fn the_continuity_auto_is_g0_and_an_unknown_fairing_is_not_translated() {
    let translation = translate([cylinder(), vec![top("auto", json!({}))]].concat()).expect("translated");
    let Feature::MeowNurbs(fill) = &translation.part.features()[3] else {
        panic!("a fill: {:?}", kinds(&translation));
    };
    assert!(fill.boundary().iter().all(|piece| piece.continuity == Continuity::G0));
    let unknown = translate([cylinder(), vec![top("G1", json!({"fairing": "spline"}))]].concat());
    assert!(
        matches!(unknown, Err(TranslationError::Unsupported(_))),
        "{:?}",
        unknown.err()
    );
}
