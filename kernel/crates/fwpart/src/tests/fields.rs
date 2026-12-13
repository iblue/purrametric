//! Tests of the rule that a feature is translated with every field it has or not at all: a field its translation does
//! not read makes it unsupported, and each translation judges the fields of its type by what the old feature read.

use serde_json::{Value, json};

use super::{Translated, assert_volumes, block, kinds, top_located, translate, volumes};
use crate::TranslationError;
use pm_features::Feature;

/// The block with `feature` after it, translated.
fn with(feature: Value) -> Result<Translated, TranslationError> {
    let mut features = block();
    features.push(feature);
    translate(features)
}

/// The sum of the volumes of the bodies of the last state of `translation`.
fn total(translation: &Translated) -> f64 {
    volumes(translation).iter().sum()
}

/// The text of an unsupported translation, which names what it does not translate.
fn unsupported(result: Result<Translated, TranslationError>) -> String {
    match result {
        Err(TranslationError::Unsupported(text)) => text,
        Err(other) => panic!("unsupported, not {other:?}"),
        Ok(_) => panic!("unsupported, not translated"),
    }
}

/// The translation of `result`, which built every feature.
fn built(result: Result<Translated, TranslationError>) -> Translated {
    let translation = result.expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    translation
}

#[test]
fn a_field_with_a_value_its_translation_does_not_read_makes_the_feature_unsupported() {
    let mut features = block();
    features[1]["taper"] = json!(3);
    let text = unsupported(translate(features));
    assert!(text.contains("taper = 3"), "{text}");
    // Without a value the field says nothing.
    let mut features = block();
    features[1]["taper"] = Value::Null;
    assert_volumes(&built(translate(features)), &[1000.0]);
    // In an object read field by field, the field is named by its path.
    let mut features = block();
    features[1]["end"] = json!("blind");
    features[1]["dir2"] = json!({"end": "blind", "depth": 2, "taper": 1});
    let text = unsupported(translate(features));
    assert!(text.contains("dir2.taper = 1"), "{text}");
}

#[test]
fn the_fields_outside_the_build_need_no_translation() {
    let mut features = block();
    for (key, value) in [("num", json!(2)), ("name", json!("Body")), ("visible", json!(false))] {
        features[1][key] = value;
    }
    features[1]["userHidden"] = json!(true);
    features[0]["seq"] = json!(9);
    assert_volumes(&built(translate(features)), &[1000.0]);
}

#[test]
fn an_extrude_passes_the_fields_of_an_end_of_another_kind() {
    let point = json!({"kind": "vertex", "at": [0, 0, 0]});
    // A blind end with the point of an end up to a point the user chose before.
    let mut features = block();
    features[1]["point"] = point.clone();
    assert_volumes(&built(translate(features)), &[1000.0]);
    // A symmetric extrusion with a second side and a point: of 5 symmetric, as without them.
    let mut features = block();
    features[1]["end"] = json!("mid");
    features[1]["dir2"] = json!({"end": "blind", "depth": 3});
    features[1]["point"] = point;
    assert_volumes(&built(translate(features)), &[1000.0]);
    // A start at the plane of the sketch with the offset of a start chosen before.
    let mut features = block();
    features[1]["from"] = json!({"kind": "sketchPlane", "offset": 4, "flip": true});
    assert_volumes(&built(translate(features)), &[1000.0]);
}

#[test]
fn a_chamfer_passes_what_its_type_does_not_read_and_takes_its_propagation() {
    let chamfer = |extra: Value| {
        let mut f = json!({
            "id": "F3", "type": "chamfer", "distance": 1, "chamferType": "equal",
            "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]
        });
        for (key, value) in extra.as_object().expect("fields") {
            f[key] = value.clone();
        }
        built(with(f))
    };
    let plain = chamfer(json!({}));
    let others = chamfer(json!({"distance2": 2, "angle": 45, "flip": false, "radius": 5}));
    // The chamfer of 1 × 1 along the edge of 20.
    assert_volumes(&plain, &[1000.0 - 10.0]);
    assert_volumes(&others, &[1000.0 - 10.0]);
    let propagate = |translation: &Translated| {
        let Feature::Chamfer(chamfer) = &translation.part.features()[2] else {
            panic!("a chamfer");
        };
        chamfer.propagate()
    };
    assert!(propagate(&plain));
    assert!(!propagate(&chamfer(json!({"propagate": false}))));
}

#[test]
fn a_fillet_passes_the_fields_of_another_type_and_profile() {
    let fillet = json!({
        "id": "F3", "type": "fillet", "radius": 1, "radii": [1, 2], "side1": "F2.S.e1", "shape": 0.5,
        "chamferType": "equal", "distance": 1, "distance2": 2, "angle": 45, "flip": false,
        "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]
    });
    let removed = (1.0 - std::f64::consts::FRAC_PI_4) * 20.0;
    assert_volumes(&built(with(fillet)), &[1000.0 - removed]);
}

#[test]
fn a_plane_passes_the_fields_of_the_other_modes() {
    let plane = json!({
        "id": "F3", "type": "plane", "mode": "offset", "base": {"kind": "std", "id": "front"}, "offset": 2,
        "flip": false, "angle": 45, "curves": [], "path": "F1"
    });
    assert_eq!(kinds(&built(with(plane))), ["Sketch", "Extrude", "Plane"]);
}

#[test]
fn a_delete_face_that_deletes_passes_how_it_would_have_filled() {
    let delete = json!({
        "id": "F3", "type": "deleteFace", "faces": ["F2.C1"], "mode": "delete", "continuity": "G1",
        "edges": [{"faces": ["F2.S.e1"], "at": [10, 0, 5], "continuity": "G2"}], "fairing": "variation", "tension": 1,
        "located": top_located()
    });
    assert_eq!(kinds(&built(with(delete))), ["Sketch", "Extrude", "DeleteFace"]);
}

#[test]
fn a_fill_of_every_fairing_is_translated_as_meow_nurbs() {
    let fill = |fairing: Option<&str>| {
        let mut f = json!({
            "id": "F3", "type": "deleteFace", "faces": ["F2.C1"], "mode": "fill", "continuity": "G0", "edges": [],
            "tension": 0.5, "located": top_located()
        });
        if let Some(fairing) = fairing {
            f["fairing"] = json!(fairing);
        }
        with(f)
    };
    let meow = built(fill(Some("meowNURBS")));
    assert_eq!(kinds(&meow), ["Sketch", "Extrude", "DeleteFace", "MeowNurbs", "Knit"]);
    assert_volumes(&meow, &[1000.0]);
    // The hole is planar, where every fairing fills the plane: the minimum variation with its tension, the minimum
    // curvature and the thin plate, which a fill that names no fairing was.
    for fairing in [Some("variation"), Some("curvature"), Some("plate"), None] {
        let other = built(fill(fairing));
        assert_eq!(kinds(&other), kinds(&meow), "{fairing:?}");
        assert_volumes(&other, &[1000.0]);
    }
}

#[test]
fn a_mirror_of_features_passes_its_merge() {
    let mirror = json!({
        "id": "F3", "type": "mirror", "seeds": ["F2"], "plane": {"kind": "std", "id": "right"}, "body": false,
        "merge": false, "bodies": []
    });
    let total = total(&built(with(mirror)));
    assert!((total - 2000.0).abs() < 1e-6 * 2000.0, "{total}");
}

#[test]
fn a_pattern_of_bodies_is_unsupported_and_an_empty_list_of_bodies_passes() {
    let pattern = |bodies: Value| {
        with(json!({
            "id": "F3", "type": "lpattern", "seeds": ["F2"], "dir": {"kind": "axis", "axis": "x"}, "spacing": 30,
            "count": 2, "reverse": false, "bodies": bodies
        }))
    };
    let total = total(&built(pattern(json!([]))));
    assert!((total - 2000.0).abs() < 1e-6 * 2000.0, "{total}");
    let text = unsupported(pattern(json!([{"face": "F2.C1", "at": [10, 5, 5]}])));
    assert!(text.contains("bodies"), "{text}");
}

#[test]
fn a_sweep_along_guides_and_a_loft_with_connectors_or_an_end_condition_are_unsupported() {
    let guides = json!([{"kind": "sketchCurve", "sketch": "F1", "entity": "e1"}]);
    let sweep = json!({
        "id": "F3", "type": "sweep", "op": "add", "sketch": "F1", "path": {"kind": "sketch", "id": "F1"},
        "guides": guides, "guideMode": "stretch"
    });
    assert!(unsupported(with(sweep)).contains("guides"));
    let loft = |key: &str, value: Value| {
        let mut f = json!({"id": "F3", "type": "loft", "op": "add", "sketches": ["F1", "F1"]});
        f[key] = value;
        with(f)
    };
    assert!(unsupported(loft("connectors", json!([null, 0.85]))).contains("connectors"));
    assert!(unsupported(loft("startNormal", json!(1))).contains("startNormal"));
    // Guides of curves, which are objects, are guides as well.
    assert!(unsupported(loft("guides", guides)).contains("guides"));
}
