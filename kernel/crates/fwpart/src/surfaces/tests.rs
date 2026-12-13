//! Tests of the translation of old trims and cuts at sheets: the side each keeps by the old normal and its flags, the
//! tool a trim deletes, the mutual trim as five features of the kernel, and the cut of the solid at a sheet.

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_naming::Token;
use pm_oriented_geometry::prelude::*;
use pm_topology::BodyKind;
use serde_json::{Value, json};

use crate::tests::{block, translate};

/// The old sketch `id` on the standard plane `plane` with the line from `from` to `to`.
fn line(id: &str, plane: &str, from: [f64; 2], to: [f64; 2]) -> Value {
    json!({
        "id": id, "type": "sketch", "plane": {"kind": "std", "id": plane},
        "points": [{"id": "p1", "x": from[0], "y": from[1]}, {"id": "p2", "x": to[0], "y": to[1]}],
        "entities": [{"id": "e1", "type": "line", "p1": "p1", "p2": "p2"}],
        "constraints": [], "located": null
    })
}

/// The old surface extrude `id` of the sketch `sketch`, `depth` deep centred on its plane.
fn sheet(id: &str, sketch: &str, depth: f64) -> Value {
    json!({"id": id, "type": "surfaceExtrude", "sketch": sketch, "end": "mid", "depth": depth})
}

/// The wall: the old sheet `F4` in the plane y = 0 over x from 0 to 20 and z from −5 to 5, 200 mm².
fn wall() -> Vec<Value> {
    vec![line("F3", "front", [0.0, 0.0], [20.0, 0.0]), sheet("F4", "F3", 10.0)]
}

/// The across: the old sheet `F6` in the plane x = 8 over y from −5 to 5 and z from −10 to 10, beyond the wall.
fn across() -> Vec<Value> {
    vec![line("F5", "front", [8.0, -5.0], [8.0, 5.0]), sheet("F6", "F5", 20.0)]
}

/// The located entry of the old sheet `key`: its normal `normal` at `at`.
fn located(key: &str, at: [f64; 3], normal: [f64; 3]) -> Value {
    json!({"sheets": {key: [{"at": at, "normal": normal}]}})
}

/// The kinds of the bodies of the last state of `translation` with their volumes (of a solid) or areas (of a sheet),
/// in the order of the state.
fn measures(translation: &crate::tests::Translated) -> Vec<(BodyKind, f64)> {
    let state = translation.part.current();
    state
        .bodies()
        .iter()
        .map(|&b| {
            let body = state.world().body(b);
            let measured = body.measure().expect("measurable");
            match body.kind() {
                BodyKind::Solid => (BodyKind::Solid, measured.mass.expect("a solid has a mass").volume),
                BodyKind::Sheet => (BodyKind::Sheet, body.area(1e-9).expect("converges")),
            }
        })
        .collect()
}

/// Whether `a` and `b` agree to a millionth of `b`.
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6 * b
}

#[test]
fn a_trim_keeps_the_side_the_old_tool_faces_and_turns_it_by_its_flip() {
    // The old across faces +x, or −x; kept is the wall beyond x = 8 (120 mm²) or before it (80 mm²).
    for (normal, flip, area) in [
        (1.0, false, 120.0),
        (1.0, true, 80.0),
        (-1.0, false, 80.0),
        (-1.0, true, 120.0),
    ] {
        let mut features = [wall(), across()].concat();
        features.push(json!({
            "id": "F7", "type": "trimSurface", "surfaces": ["F4"], "toolSurface": "F6", "flip": flip,
            "located": located("F6", [8.0, 2.0, 0.0], [normal, 0.0, 0.0])
        }));
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result);
        let got = measures(&translation);
        assert_eq!(got.len(), 2, "the tool stays: {got:?}");
        assert!(
            got.iter().any(|&(kind, a)| kind == BodyKind::Sheet && near(a, area)),
            "{normal} {flip}: {got:?}"
        );
    }
}

#[test]
fn a_trim_that_deletes_its_tool_sheet_leaves_the_trimmed_sheet_alone() {
    let mut features = [wall(), across()].concat();
    features.push(json!({
        "id": "F7", "type": "trimSurface", "surfaces": ["F4"], "toolSurface": "F6", "deleteTool": true,
        "located": located("F6", [8.0, 2.0, 0.0], [1.0, 0.0, 0.0])
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let got = measures(&translation);
    let [(BodyKind::Sheet, area)] = got[..] else {
        panic!("one sheet: {got:?}");
    };
    assert!(near(area, 120.0), "{area}");
    let kinds: Vec<Token> = translation.part.features().iter().map(|f| f.kind()).collect();
    assert_eq!(kinds.last(), Some(&Token::DeleteBody), "{kinds:?}");
}

#[test]
fn a_trim_at_a_plane_ignores_that_it_deletes_its_tool() {
    // A plane offset from the old plane `right` by 10 cuts the wall in halves; a plane is no body to delete.
    let mut features = wall();
    features.push(json!({
        "id": "F5", "type": "plane", "mode": "offset", "base": {"kind": "std", "id": "right"}, "offset": 10
    }));
    features.push(json!({
        "id": "F6", "type": "trimSurface", "surfaces": ["F4"], "plane": {"kind": "feature", "id": "F5"},
        "deleteTool": true
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let got = measures(&translation);
    let [(BodyKind::Sheet, area)] = got[..] else {
        panic!("one sheet: {got:?}");
    };
    assert!(near(area, 100.0), "{area}");
    let kinds: Vec<Token> = translation.part.features().iter().map(|f| f.kind()).collect();
    assert!(!kinds.contains(&Token::DeleteBody), "{kinds:?}");
}

/// The tube: the old sheet `F6` of a circle of radius 5 about the y axis, from y = −10 to 10; its outside faces away.
fn tube() -> Vec<Value> {
    vec![
        json!({
            "id": "F5", "type": "sketch", "plane": {"kind": "std", "id": "top"},
            "points": [{"id": "c", "x": 0, "y": 0}], "entities": [{"id": "e1", "type": "circle", "c": "c", "r": 5}],
            "constraints": [], "located": null
        }),
        sheet("F6", "F5", 20.0),
    ]
}

/// The plate: the old sheet `F4` in the plane y = 0 over x from −15 to 15 and z from −10 to 10, 600 mm².
fn plate() -> Vec<Value> {
    vec![line("F3", "front", [-15.0, 0.0], [15.0, 0.0]), sheet("F4", "F3", 20.0)]
}

#[test]
fn a_mutual_trim_keeps_of_each_sheet_the_side_of_the_other_its_flag_names_and_joins_them() {
    // The tube divides the plate in a circle, the plate the tube in two halves. Unflipped, the plate keeps the side
    // the tube faces, outside it (600 − 25 π mm²), and the tube the side the plate faces, y > 0 (100 π mm²). With
    // `flip` the plate keeps the disk inside the tube (25 π mm²), with `flipTool` the tube keeps the half y < 0.
    use std::f64::consts::PI;
    for (flip, flip_tool, area) in [
        (false, false, 600.0 - 25.0 * PI + 100.0 * PI),
        (true, false, 25.0 * PI + 100.0 * PI),
        (false, true, 600.0 - 25.0 * PI + 100.0 * PI),
    ] {
        let mut features = [plate(), tube()].concat();
        let mut sheets = located("F4", [10.0, 0.0, 5.0], [0.0, 1.0, 0.0]);
        sheets["sheets"]["F6"] = json!([{"at": [5.0, 5.0, 0.0], "normal": [1.0, 0.0, 0.0]}]);
        features.push(json!({
            "id": "F7", "type": "trimSurface", "surfaces": ["F4"], "toolSurface": "F6", "mutual": true,
            "flip": flip, "flipTool": flip_tool, "located": sheets
        }));
        let translation = translate(features).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{flip} {flip_tool}: {:?}",
            translation.result
        );
        let got = measures(&translation);
        let [(BodyKind::Sheet, joined)] = got[..] else {
            panic!("one sheet: {got:?}");
        };
        assert!(near(joined, area), "{flip} {flip_tool}: {joined} instead of {area}");
        // The half of the tube that remains lies at y > 0, or at y < 0 with `flipTool`; the plate lies at y = 0.
        let state = translation.part.current();
        let body = state.world().body(state.bodies()[0]);
        let reach = body
            .faces()
            .map(|f| f.point(f.inner_point()).y)
            .fold(0.0, |far: f64, y| if y.abs() > far.abs() { y } else { far });
        assert_eq!(reach < 0.0, flip_tool, "{flip} {flip_tool}: {reach}");
        let kinds: Vec<Token> = translation.part.features().iter().map(|f| f.kind()).collect();
        assert_eq!(
            kinds[kinds.len() - 5..],
            [
                Token::Transform,
                Token::TrimSurface,
                Token::TrimSurface,
                Token::DeleteBody,
                Token::Knit
            ],
            "{kinds:?}"
        );
    }
}

#[test]
fn a_cut_with_surface_removes_the_side_the_old_sheet_faces_and_keeps_the_sheet() {
    // The old box over (0, 0, 0) to (20, 10, 5) and a sheet across it at x = 8: the old cut removed the side the sheet
    // faces (the other with `flip`), leaving x < 8 (400 mm³) or x > 8 (600 mm³).
    for (normal, flip, volume) in [
        (1.0, false, 400.0),
        (1.0, true, 600.0),
        (-1.0, false, 600.0),
        (-1.0, true, 400.0),
    ] {
        let mut features = block();
        features.extend([line("F5", "front", [8.0, -5.0], [8.0, 15.0]), sheet("F6", "F5", 20.0)]);
        features.push(json!({
            "id": "F7", "type": "cutWithSurface", "surface": "F6", "flip": flip,
            "located": located("F6", [8.0, 2.0, 2.5], [normal, 0.0, 0.0])
        }));
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{normal} {flip}: {:?}", translation.result);
        let got = measures(&translation);
        assert_eq!(got.len(), 2, "the sheet stays: {got:?}");
        assert!(
            got.iter().any(|&(kind, v)| kind == BodyKind::Solid && near(v, volume)),
            "{normal} {flip}: {got:?}"
        );
    }
}

#[test]
fn a_cut_with_surface_without_a_solid_is_not_translated() {
    let mut features = across();
    features.push(json!({
        "id": "F7", "type": "cutWithSurface", "surface": "F6",
        "located": located("F6", [8.0, 2.0, 2.5], [1.0, 0.0, 0.0])
    }));
    assert!(matches!(
        translate(features),
        Err(crate::TranslationError::Unresolved(_))
    ));
}
