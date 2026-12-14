//! Tests of the keys of old sheets: a Delete Face that leaves several sheets numbers them `<id>`, `<id>.2`, …, and
//! the features that name the keys tell the sheets apart by the faces their block `located` gives. The parts are
//! located as the earlier code base located them, and the expected measures are those the earlier kernel built.

use pm_topology::BodyKind;
use serde_json::{Value, json};

use super::{Translated, rectangle_between, sheet_areas, translate};

/// The located faces of the sides and the bottom of an old box from `x0` to `x1` (y from 0 to 10, z from 0 to 5),
/// whose faces the feature `id` made, as the earlier code base locates them: the point of the bottom at
/// (`inside`, `deep`), those of the sides at their depth.
fn open_box(id: &str, x0: f64, x1: f64, inside: f64, deep: f64) -> Value {
    json!([
        {"name": format!("{id}.C0"), "at": [inside, deep, 0], "normal": [0, 0, -1]},
        {"name": format!("{id}.S.e1"), "at": [inside, 0, 3.066563145999495], "normal": [0, -1, 0]},
        {"name": format!("{id}.S.e2"), "at": [x1, 3.183098861837907, 2.36625258399798], "normal": [1, 0, 0]},
        {"name": format!("{id}.S.e3"), "at": [x0 + x1 - inside, 10, 3.066563145999495], "normal": [0, 1, 0]},
        {"name": format!("{id}.S.e4"), "at": [x0, 6.816901138162093, 2.36625258399798], "normal": [-1, 0, 0]}
    ])
}

/// Two old boxes apart, F2 of 20 by 10 by 5 and F4 of 30 by 10 by 5, both tops deleted by `F5`, which leaves two
/// sheets: `F5`, the box F2 open (500 mm²), and `F5.2`, the box F4 open (700 mm²), in the earlier kernel. Then
/// `later`.
fn two_open_boxes(later: Vec<Value>) -> Vec<Value> {
    let front = json!({"kind": "std", "id": "front"});
    let mut features = vec![
        rectangle_between("F1", front.clone(), [0.0, 0.0], [20.0, 10.0], Value::Null),
        json!({"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": 5, "sketch": "F1"}),
        rectangle_between("F3", front, [40.0, 0.0], [70.0, 10.0], Value::Null),
        json!({"id": "F4", "type": "extrude", "op": "add", "end": "blind", "depth": 5, "sketch": "F3"}),
        json!({
            "id": "F5", "type": "deleteFace", "faces": ["F2.C1", "F4.C1"], "mode": "delete",
            "located": {"faces": {
                "F2.C1": [{"name": "F2.C1", "at": [6.366197723675814, 4.73250516799596, 5], "normal": [0, 0, 1]}],
                "F4.C1": [{"name": "F4.C1", "at": [49.54929658551372, 4.1975155039878755, 5], "normal": [0, 0, 1]}]
            }}
        }),
    ];
    features.extend(later);
    features
}

/// The corners of the box around the vertices of the sheets of the last state of `translation`: the lowest x and z,
/// the highest x and z.
fn extent(translation: &Translated) -> [f64; 4] {
    let state = translation.part.current();
    let mut extent = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for &b in state.bodies() {
        let body = state.world().body(b);
        assert_eq!(body.kind(), BodyKind::Sheet);
        for v in body.vertices() {
            let p = v.point();
            extent = [
                extent[0].min(p.x),
                extent[1].min(p.z),
                extent[2].max(p.x),
                extent[3].max(p.z),
            ];
        }
    }
    extent
}

#[test]
fn the_sheets_a_delete_face_leaves_are_each_the_key_the_old_one_gave_it() {
    // The earlier kernel moved F5 up by 20 and deleted F5.2: one sheet of 500 mm² from z = 20 to 25.
    let later = vec![
        json!({
            "id": "F6", "type": "moveBody", "bodies": [{"surface": "F5"}], "dx": 0, "dy": 0, "dz": 20,
            "located": {"sheets": {"F5": open_box("F2", 0.0, 20.0, 6.366197723675814, 4.73250516799596)}}
        }),
        json!({
            "id": "F7", "type": "deleteBody", "bodies": [{"surface": "F5.2"}],
            "located": {"sheets": {"F5.2": open_box("F4", 40.0, 70.0, 49.54929658551372, 4.1975155039878755)}}
        }),
    ];
    let translation = translate(two_open_boxes(later)).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let areas = sheet_areas(&translation);
    assert_eq!(areas.len(), 1, "{areas:?}");
    assert!((areas[0] - 500.0).abs() < 1e-9, "{areas:?}");
    let extent = extent(&translation);
    let expected = [0.0, 20.0, 20.0, 25.0];
    assert!(
        extent.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-9),
        "{extent:?}"
    );
}

#[test]
fn a_key_of_several_sheets_is_told_by_its_faces_and_names_none_where_the_old_part_had_no_such_sheet() {
    // The faces of F5.2 alone tell it: deleting it leaves F5, both sheets as they were before.
    let delete_second = json!({
        "id": "F6", "type": "deleteBody", "bodies": [{"surface": "F5.2"}],
        "located": {"sheets": {"F5.2": open_box("F4", 40.0, 70.0, 49.54929658551372, 4.1975155039878755)}}
    });
    let translation = translate(two_open_boxes(vec![delete_second])).expect("translated");
    let areas = sheet_areas(&translation);
    assert_eq!(areas.len(), 1, "{areas:?}");
    assert!((areas[0] - 500.0).abs() < 1e-9, "{areas:?}");
    // Without a later feature both keys stand for both sheets.
    let translation = translate(two_open_boxes(Vec::new())).expect("translated");
    assert_eq!(sheet_areas(&translation).len(), 2);
    // A key the old part had no sheet of (no faces located) names none.
    let none = json!({
        "id": "F6", "type": "deleteBody", "bodies": [{"surface": "F5.2"}], "located": {"sheets": {"F5.2": []}}
    });
    assert!(matches!(
        translate(two_open_boxes(vec![none])),
        Err(crate::TranslationError::Unresolved(_))
    ));
}
