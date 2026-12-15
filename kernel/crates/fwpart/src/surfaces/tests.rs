//! Tests of the translation of old sheet features: the side a trim or a cut keeps by the old normal and its flags,
//! the tool a trim deletes, the mutual trim as five features of the kernel, the cut of the solid at a sheet, the knits
//! of the sheets that meet and not of those that cross, the mirror of a sheet onto its own image, planar surfaces, the
//! rest of an old sheet a Delete Face leaves and the offset by 0. Where a test names what the earlier kernel built of
//! its old part, the part is located as the earlier code base located it.

use std::cmp::Ordering;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_naming::Token;
use pm_oriented_geometry::prelude::*;
use pm_topology::BodyKind;
use serde_json::{Value, json};

use crate::tests::{Translated, block, bounds, kinds, translate};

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
fn measures(translation: &Translated) -> Vec<(BodyKind, f64)> {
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

// The knits, the mirror onto its own image, planar surfaces and the offset: the earlier kernel's areas are those of
// its display mesh, which for planar faces bounded by lines are the areas of the sheets.

/// The number of sheets of the last state of a translation and their area together.
fn sheets(translation: &Translated) -> (usize, f64) {
    let areas: Vec<f64> = measures(translation)
        .into_iter()
        .filter(|&(kind, _)| kind == BodyKind::Sheet)
        .map(|(_, area)| area)
        .collect();
    (areas.len(), areas.iter().sum())
}

/// Asserts that `got` is `expected` to a millionth of it.
fn assert_area(got: f64, expected: f64) {
    assert!(near(got, expected), "{got} instead of {expected}");
}

/// The old sketch `id` on the old front plane (the x-y plane) of one line from `from` to `to`, located there.
fn line_on_front(id: &str, from: [f64; 2], to: [f64; 2]) -> Value {
    let mut sketch = line(id, "front", from, to);
    sketch["located"] = json!({
        "frame": {"origin": [0, 0, 0], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]},
        "points": {"p1": from, "p2": to}
    });
    sketch
}

/// The old surface extrude `id` of the sketch `sketch` along +z by `depth`, located.
fn extruded(id: &str, sketch: &str, depth: f64) -> Value {
    json!({
        "id": id, "type": "surfaceExtrude", "sketch": sketch, "end": "blind", "depth": depth,
        "located": {"direction": [0, 0, 1]}
    })
}

/// The old strip from `from` to `to` on the front plane, 5 high, mirrored at the old right plane (the plane x = 0) and
/// merged with its image, as the earlier code base located it.
fn mirrored_strip(from: [f64; 2], to: [f64; 2]) -> Vec<Value> {
    vec![
        line_on_front("F1", from, to),
        extruded("F2", "F1", 5.0),
        json!({
            "id": "F3", "type": "mirror", "seeds": ["F2"], "plane": {"kind": "std", "id": "right"},
            "located": {"onImage": []}
        }),
    ]
}

#[test]
fn a_merged_mirror_knits_a_sheet_to_its_image_where_they_meet_and_keeps_them_apart_where_not() {
    // The earlier kernel: one sheet F3 of two faces, 100 in both cases.
    let meeting = translate(mirrored_strip([0.0, 0.0], [10.0, 0.0])).expect("translated");
    assert!(meeting.result.is_ok(), "{:?}", meeting.result);
    assert_eq!(kinds(&meeting), ["Sketch", "Extrude", "Mirror", "Knit"]);
    let (count, area) = sheets(&meeting);
    assert_eq!(count, 1);
    assert_area(area, 100.0);
    // Apart, the general case gives each group of one sheet: no knit, the sheet and its image beside each other.
    let apart = translate(mirrored_strip([10.0, 0.0], [20.0, 0.0])).expect("translated");
    assert!(apart.result.is_ok(), "{:?}", apart.result);
    assert_eq!(kinds(&apart), ["Sketch", "Extrude", "Mirror"]);
    let (count, area) = sheets(&apart);
    assert_eq!(count, 2);
    assert_area(area, 100.0);
}

#[test]
fn a_merged_mirror_keeps_a_sheet_apart_from_an_image_that_lies_on_it() {
    // A strip from x = −5 to 10 mirrored at x = 0: its image lies on it from −5 to 5, and their rims share that
    // stretch. The earlier kernel knit them into one sheet of two faces lying on each other, 150; no body of this
    // kernel crosses itself, so the strip and its image stay two sheets.
    let translation = translate(mirrored_strip([-5.0, 0.0], [10.0, 0.0])).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(kinds(&translation), ["Sketch", "Extrude", "Mirror"]);
    let (count, area) = sheets(&translation);
    assert_eq!(count, 2);
    assert_area(area, 150.0);
}

#[test]
fn a_delete_face_leaves_the_rest_of_every_old_sheet_it_deletes_from() {
    // The strip from x = 10 to 20 and its image apart: one old sheet F3 of two faces, two sheets here. Deleting the
    // face of the strip leaves the image as the old sheet F4, which a knit of F4 alone takes as it is. The earlier
    // kernel: one sheet F5 of one face, 50.
    let mut features = mirrored_strip([10.0, 0.0], [20.0, 0.0]);
    features.push(json!({
        "id": "F4", "type": "deleteFace", "faces": ["F2.S.e1"], "mode": "delete",
        "located": {"faces": {"F2.S.e1": [{"name": "F2.S.e1", "at": [15, 0, 2.5], "normal": [0, -1, 0]}]}}
    }));
    features.push(json!({"id": "F5", "type": "knit", "surfaces": ["F4"], "solid": false}));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let (count, area) = sheets(&translation);
    assert_eq!(count, 1);
    assert_area(area, 50.0);
    let all = bounds(&translation);
    assert!(
        (all.min.x + 20.0).abs() < 1e-9 && (all.max.x + 10.0).abs() < 1e-9,
        "{all:?}"
    );
}

#[test]
fn an_old_knit_joins_the_sheets_that_meet_and_keeps_a_sheet_that_meets_none_beside_them() {
    // An L of two strips and a strip far from it, one old sheet; a strip on the open end of the L, another; knit. The
    // earlier kernel: one sheet F5 of four faces, 200.
    let mut features = vec![json!({
        "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
        "points": [
            {"id": "p1", "x": 0, "y": 0}, {"id": "p2", "x": 10, "y": 0}, {"id": "p3", "x": 10, "y": 10},
            {"id": "p4", "x": 30, "y": 0}, {"id": "p5", "x": 40, "y": 0}
        ],
        "entities": [
            {"id": "e1", "type": "line", "p1": "p1", "p2": "p2"}, {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"},
            {"id": "e3", "type": "line", "p1": "p4", "p2": "p5"}
        ],
        "constraints": [],
        "located": {
            "frame": {"origin": [0, 0, 0], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]},
            "points": {"p1": [0, 0], "p2": [10, 0], "p3": [10, 10], "p4": [30, 0], "p5": [40, 0]}
        }
    })];
    features.push(extruded("F2", "F1", 5.0));
    features.push(line_on_front("F3", [10.0, 10.0], [0.0, 10.0]));
    features.push(extruded("F4", "F3", 5.0));
    features.push(json!({"id": "F5", "type": "knit", "surfaces": ["F2", "F4"], "solid": false}));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(
        kinds(&translation).iter().filter(|k| k.as_str() == "Knit").count(),
        1,
        "one knit of the sheets that meet: {:?}",
        kinds(&translation)
    );
    let (count, area) = sheets(&translation);
    assert_eq!(count, 2);
    assert_area(area, 200.0);
}

/// The old strip from x = −10 to 10 on the front plane, 10 high, trimmed at the plane x = 5 by an extruded sheet that is
/// deleted, the part beyond it cut off, as the earlier code base located it: F5 is a sheet of 150 from x = −10 to 5.
fn trimmed_strip() -> Vec<Value> {
    vec![
        line_on_front("F1", [-10.0, 0.0], [10.0, 0.0]),
        extruded("F2", "F1", 10.0),
        json!({
            "id": "F3", "type": "sketch", "plane": {"kind": "std", "id": "top"},
            "points": [{"id": "p1", "x": 5, "y": -20}, {"id": "p2", "x": 5, "y": 20}],
            "entities": [{"id": "e1", "type": "line", "p1": "p1", "p2": "p2"}], "constraints": [],
            "located": {
                "frame": {"origin": [0, 0, 0], "x": [1, 0, 0], "y": [0, 0, -1], "z": [0, 1, 0]},
                "points": {"p1": [5, -20], "p2": [5, 20]}
            }
        }),
        json!({
            "id": "F4", "type": "surfaceExtrude", "sketch": "F3", "end": "mid", "depth": 20,
            "located": {"direction": [0, 1, 0]}
        }),
        json!({
            "id": "F5", "type": "trimSurface", "surfaces": ["F2"], "toolSurface": "F4", "flip": true,
            "deleteTool": true,
            "located": {"sheets": {
                "F2": [{"name": "F2.S.e1", "at": [-3.633802276324186, 0, 4.73250516799596], "normal": [0, -1, 0]}],
                "F4": [{"name": "F4.S.e1", "at": [5, -0.53498966400808, 7.267604552648372], "normal": [1, 0, 0]}]
            }}
        }),
    ]
}

#[test]
fn a_mirror_of_a_sheet_on_its_own_image_trims_it_again_with_the_image_of_the_tool() {
    // The trimmed strip mirrored at x = 0, where its image lies on it. The earlier kernel trims it again at x = −5: one
    // sheet of 100.
    let mut features = trimmed_strip();
    features.push(json!({
        "id": "F6", "type": "mirror", "seeds": ["F5"], "plane": {"kind": "std", "id": "right"},
        "located": {
            "sheets": {
                "F5": [{"name": "F2.S.e1", "at": [-5.2253517072431395, 0, 4.73250516799596], "normal": [0, -1, 0]}]
            },
            "onImage": ["F5"]
        }
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(
        kinds(&translation),
        [
            "Sketch",
            "Extrude",
            "Sketch",
            "Extrude",
            "TrimSurface",
            "DeleteBody",
            "Mirror",
            "DeleteBody"
        ]
    );
    let (count, area) = sheets(&translation);
    assert_eq!(count, 1, "the image of the tool is deleted");
    assert_area(area, 100.0);
    let all = bounds(&translation);
    assert!(
        (all.min.x + 5.0).abs() < 1e-6 && (all.max.x - 5.0).abs() < 1e-6,
        "{all:?}"
    );
}

/// The trimmed strip patterned along x, `count` instances `spacing` apart.
fn patterned_trim(spacing: f64, count: u32) -> Translated {
    let mut features = trimmed_strip();
    features.push(json!({
        "id": "F6", "type": "lpattern", "seeds": ["F5"], "dir": {"kind": "axis", "axis": "x"}, "spacing": spacing,
        "count": count
    }));
    translate(features).expect("translated")
}

#[test]
fn a_pattern_of_a_sheet_a_trim_made_trims_it_again_with_the_moved_tool_where_it_cuts() {
    // The tool of the trim moved to x = −3 and to x = −11: the first cuts the strip again, the second lies beside it.
    // The earlier kernel: one sheet of 70 from x = −10 to −3.
    let translation = patterned_trim(-8.0, 3);
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(
        kinds(&translation),
        [
            "Sketch",
            "Extrude",
            "Sketch",
            "Extrude",
            "TrimSurface",
            "DeleteBody",
            "LinearPattern",
            "DeleteBody"
        ]
    );
    let (count, area) = sheets(&translation);
    assert_eq!(count, 1, "the copy of the tool is deleted");
    assert_area(area, 70.0);
    let all = bounds(&translation);
    assert!(
        (all.min.x + 10.0).abs() < 1e-6 && (all.max.x + 3.0).abs() < 1e-6,
        "{all:?}"
    );
}

#[test]
fn a_pattern_of_a_trimmed_sheet_whose_moved_tools_cut_it_nowhere_copies_it() {
    // The tool of the trim moved to x = 15, beside the strip: the earlier kernel copies the strip, two sheets of 150.
    let translation = patterned_trim(10.0, 2);
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(
        kinds(&translation),
        [
            "Sketch",
            "Extrude",
            "Sketch",
            "Extrude",
            "TrimSurface",
            "DeleteBody",
            "LinearPattern"
        ]
    );
    let (count, area) = sheets(&translation);
    assert_eq!(count, 2);
    assert_area(area, 300.0);
}

#[test]
fn a_mirror_of_a_sheet_on_its_image_that_no_trim_at_a_sheet_made_is_unsupported() {
    // A strip symmetric to the plane x = 0, mirrored there: the old regeneration failed it (a mirror onto itself).
    let mut features = mirrored_strip([-10.0, 0.0], [10.0, 0.0]);
    features[2]["located"]["onImage"] = json!(["F2"]);
    let Err(crate::TranslationError::Unsupported(what)) = translate(features).map(|_| ()) else {
        panic!("unsupported");
    };
    assert!(what.contains("no trim at a sheet"), "{what}");
}

#[test]
fn an_old_planar_surface_fills_each_region_of_its_sketch_with_a_face_of_its_own() {
    // A circle of radius 10 and a line across it beyond its rim: the line divides the disc, its ends dangle. The
    // earlier kernel fills the disc with a face per half, its display mesh 313.52 of the 314.16 of the disc. One
    // Planar Surface of both halves would unite them into one face, whose rim is the whole circle.
    let features = vec![
        json!({
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}, {"id": "p1", "x": -15, "y": 0}, {"id": "p2", "x": 15, "y": 0}],
            "entities": [
                {"id": "e1", "type": "circle", "c": "c", "r": 10}, {"id": "e2", "type": "line", "p1": "p1", "p2": "p2"}
            ],
            "constraints": [],
            "located": {
                "frame": {"origin": [0, 0, 0], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]},
                "points": {"c": [0, 0], "p1": [-15, 0], "p2": [15, 0]}
            }
        }),
        json!({"id": "F2", "type": "surfacePlanar", "sketch": "F1"}),
    ];
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(kinds(&translation), ["Sketch", "PlanarSurface", "PlanarSurface"]);
    let (count, area) = sheets(&translation);
    assert_eq!(count, 2);
    assert_area(area, std::f64::consts::PI * 100.0);
}

#[test]
fn an_old_offset_by_0_is_a_copy_and_one_by_a_negative_distance_lies_on_the_other_side() {
    // A strip 10 × 5 in the plane y = 0 whose old normal points to −y, offset by −2 and by 0. The earlier kernel: three
    // sheets of 50, the one by −2 behind the strip, in y = 2.
    let located = json!({"faces": {"F2.S.e1": [
        {"name": "F2.S.e1", "at": [3.183098861837907, 0, 2.36625258399798], "normal": [0, -1, 0]}
    ]}});
    let offset = |id: &str, distance: f64| {
        json!({
            "id": id, "type": "surfaceOffset", "faces": ["F2.S.e1"], "distance": distance, "flip": false,
            "located": located.clone()
        })
    };
    let features = vec![
        line_on_front("F1", [0.0, 0.0], [10.0, 0.0]),
        extruded("F2", "F1", 5.0),
        offset("F3", -2.0),
        offset("F4", 0.0),
    ];
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(
        kinds(&translation),
        ["Sketch", "Extrude", "OffsetSurface", "OffsetSurface"]
    );
    let (count, area) = sheets(&translation);
    assert_eq!(count, 3);
    assert_area(area, 150.0);
    let all = bounds(&translation);
    assert!(all.min.y.abs() < 1e-9 && (all.max.y - 2.0).abs() < 1e-9, "{all:?}");
}

#[test]
fn an_old_planar_surface_closes_the_gaps_its_profile_closed() {
    // A rectangle of 20 × 10 whose last line ends at (0.0003, 0.0002), a third of a micron beside the start of the
    // first, and a line on its top that ends nowhere. The old profile laid the start of the first line, a free end of a
    // line within its gap, onto the end of the last one: the earlier kernel fills 199.9965, the rectangle less the two
    // slivers that cut off.
    let at = [
        [0.0, 0.0],
        [20.0, 0.0],
        [20.0, 10.0],
        [0.0, 10.0],
        [0.0003, 0.0002],
        [5.0, 10.0],
        [15.0004, 10.0],
    ];
    let ids = ["p1", "p2", "p3", "p4", "p5", "p6", "p7"];
    let points: Vec<Value> = ids
        .iter()
        .zip(at)
        .map(|(id, [x, y])| json!({"id": id, "x": x, "y": y}))
        .collect();
    let located: serde_json::Map<String, Value> =
        ids.iter().zip(at).map(|(id, xy)| (id.to_string(), json!(xy))).collect();
    let lines = [
        ("e1", "p1", "p2"),
        ("e2", "p2", "p3"),
        ("e3", "p3", "p4"),
        ("e4", "p4", "p5"),
        ("e5", "p6", "p7"),
    ];
    let entities: Vec<Value> = lines
        .iter()
        .map(|(id, p1, p2)| json!({"id": id, "type": "line", "p1": p1, "p2": p2}))
        .collect();
    let features = vec![
        json!({
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
            "points": points, "entities": entities, "constraints": [],
            "located": {
                "frame": {"origin": [0, 0, 0], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]},
                "points": located
            }
        }),
        json!({"id": "F2", "type": "surfacePlanar", "sketch": "F1"}),
    ];
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let (count, area) = sheets(&translation);
    assert_eq!(count, 1);
    assert_area(area, 199.9965);
}

#[test]
fn a_delete_face_whose_faces_a_later_one_names_again_takes_one_sheet_at_a_time() {
    // The old part from before kept one sheet's faces per Delete Face where a later Delete Face names some of them
    // again: the later one names a shorter list, all of whose names the earlier one has.
    let delete = |id: &str, faces: &[&str]| json!({"id": id, "type": "deleteFace", "faces": faces, "mode": "delete"});
    let features = vec![
        json!({"id": "F1", "type": "sketch"}),
        delete("F2", &["F9.P", "F8.P"]),
        delete("F3", &["F8.P"]),
        delete("F4", &["F7.P", "F6.P"]),
        delete("F5", &["F7.P", "F6.P"]),
    ];
    assert_eq!(super::one_body(&features), vec![1]);
    // The keys of sheets in the order the old part made them: by the feature, then its sheets.
    for (a, b) in [("F9", "F10"), ("F10", "F10.2"), ("F10.2", "F10.3"), ("F9.3", "F10")] {
        assert_eq!(super::creation_order(a, b), Ordering::Less, "{a} {b}");
    }
}

/// The old sketch `id` on the old front plane (the x-y plane) of a circle `e1` of radius 2 about the origin.
fn disc_on_front(id: &str) -> Value {
    json!({
        "id": id, "type": "sketch", "plane": {"kind": "std", "id": "front"},
        "points": [{"id": "c", "x": 0, "y": 0}], "entities": [{"id": "e1", "type": "circle", "c": "c", "r": 2}],
        "constraints": [], "located": null
    })
}

/// The old extrude `id` of the sketch `sketch` up to the old face `face`, located at (0, 0, 5) with the normal +z.
fn up_to(id: &str, sketch: &str, face: &str) -> Value {
    json!({
        "id": id, "type": "extrude", "op": "add", "sketch": sketch, "end": "upToFace", "flip": false,
        "face": {"kind": "face", "id": face},
        "located": {"faces": {face: [{"name": face, "at": [0, 0, 5], "normal": [0, 0, 1]}]}}
    })
}

/// The old delete face `id` of the old face `face`, located at (0, 0, 5) with the normal +z.
fn delete_at_the_cap(id: &str, face: &str) -> Value {
    json!({
        "id": id, "type": "deleteFace", "faces": [face], "mode": "delete",
        "located": {"faces": {face: [{"name": face, "at": [0, 0, 5], "normal": [0, 0, 1]}]}}
    })
}

#[test]
fn an_old_face_name_names_the_cap_an_extrusion_ended_with_at_it_where_the_face_is_curved() {
    use std::f64::consts::PI;
    // A disc of radius 2 extruded from z = 0 up to the face of the tube (x² + z² = 25) and that face deleted at the
    // middle of the cap. The earlier code base cut the prism with a copy of the curved face, so the cap carries its
    // name, and its Delete Face took the faces of the solid first: it deleted the cap and kept the tube (200 π), the
    // solid opened to a sheet beside it.
    let mut features = tube();
    features.extend([
        disc_on_front("F7"),
        up_to("F8", "F7", "F6.S.e1"),
        delete_at_the_cap("F9", "F6.S.e1"),
    ]);
    let curved = translate(features).expect("translated");
    assert!(curved.result.is_ok(), "{:?}", curved.result);
    let got = measures(&curved);
    assert_eq!(got.len(), 2, "{got:?}");
    assert!(got.iter().all(|&(kind, _)| kind == BodyKind::Sheet), "{got:?}");
    assert!(got.iter().any(|&(_, area)| near(area, 200.0 * PI)), "{got:?}");
    // At a plane (z = 5) the old cut took a new sheet, whose name the cap carries: the name names the planar sheet
    // alone, and the Delete Face deletes it, leaving the prism (20 π).
    let planar = translate(vec![
        json!({"id": "F3", "type": "plane", "mode": "offset", "base": {"kind": "std", "id": "front"}, "offset": 5}),
        crate::tests::rectangle_between(
            "F4",
            json!({"kind": "feature", "id": "F3"}),
            [-10.0, -10.0],
            [10.0, 10.0],
            json!({"frame": {"origin": [0, 0, 5], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}}),
        ),
        json!({"id": "F5", "type": "surfacePlanar", "sketch": "F4"}),
        disc_on_front("F6"),
        up_to("F7", "F6", "F5.P"),
        delete_at_the_cap("F8", "F5.P"),
    ])
    .expect("translated");
    assert!(planar.result.is_ok(), "{:?}", planar.result);
    let got = measures(&planar);
    assert_eq!(got.len(), 1, "{got:?}");
    assert!(got[0].0 == BodyKind::Solid && near(got[0].1, 20.0 * PI), "{got:?}");
}
