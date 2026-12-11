//! A side Face swept from a stretch two entities of a sketch share is named after both, merged: a part saved while it
//! was named after one of them keeps its reference to that name when the other is drawn onto it, and a reference to
//! the merged Face holds when the other is deleted again. For a planar sketch and for a region on the Faces of a
//! Surface Sketch alike.

use super::*;

/// The relative accuracy of a volume of the mass properties against the exact one.
const VOLUME_ACCURACY: f64 = 1e-9;

/// Asserts that every feature of `part` is regenerated without failure.
fn all_ok(part: &PartView) {
    assert!(
        part.features.iter().all(|f| f.status == FeatureStatus::Ok),
        "{:?}",
        part.features
    );
}

/// Asserts that the one body of the views has the volume `exact`.
fn assert_volume(ui: &mut Ui, views: &[ModelView], exact: f64) {
    let body = views[0].bodies[0].name;
    let volume = mass_properties(ui, vec![body], 1.0).solids.expect("a solid").volume;
    assert!(
        (volume - exact).abs() <= VOLUME_ACCURACY * exact,
        "{volume} against {exact}"
    );
}

/// Edits the sketch `feature` by `ops` and closes it: the part, the views and the names the ops created.
fn sketched(ui: &mut Ui, feature: NameId, ops: Vec<SketchOp>) -> (PartView, Vec<ModelView>, Vec<Vec<NameId>>) {
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let (edited, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    let (part, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    (part, views, edited.created)
}

/// The line from `from` to `to` of a sketch, with its two points, as one batch: the points (0, 1), the line (2).
fn line(from: [f64; 2], to: [f64; 2]) -> Vec<SketchOp> {
    vec![
        SketchOp::AddPoint {
            position: [from[0], from[1], 0.0],
        },
        SketchOp::AddPoint {
            position: [to[0], to[1], 0.0],
        },
        SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: created(0),
                end: created(1),
            },
            construction: false,
        },
    ]
}

/// The steps of the tests on the part file `content`, saved before the side Faces of a shared stretch were merged,
/// whose last feature moves the side of the Line 1 of the sketch at `at` out:
///
/// 1. the line b drawn onto the stretch of Line 1 from `from` to `to` gives the same body, of the volume `before`;
/// 2. the merged side, of Line 1 and of b, moved 1 more out gives the volume `after`;
/// 3. b deleted, the reference to the merged side holds: the volume `after` again.
fn shared_and_parted(content: &str, at: usize, (from, to): ([f64; 2], [f64; 2]), (before, after): (f64, f64)) {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (opened, views) = part(ui.send(RequestBody::OpenPart {
        content: content.to_string(),
        quality: None,
    }));
    all_ok(&opened);
    assert_volume(&mut ui, &views, before);
    let feature = opened.features[at].name;
    let (drawn, views, created) = sketched(&mut ui, feature, line(from, to));
    all_ok(&drawn);
    assert_volume(&mut ui, &views, before);
    let b = created[2][0];
    let shared = |ui: &Ui, face: NameId| ui.text(face).contains(&ui.text(b)) && ui.text(face).contains("Line 1)");
    let merged = views[0].bodies[0]
        .faces
        .iter()
        .copied()
        .find(|&f| shared(&ui, f))
        .unwrap_or_else(|| panic!("a side named after Line 1 and {}", ui.text(b)));
    let (moved, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::MoveFace {
                faces: vec![merged],
                distance: 1.0,
                flip: false,
                motion: FaceMotion::NEUTRAL,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    all_ok(&moved);
    assert_volume(&mut ui, &views, after);
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::RemoveEntity {
            entity: SketchRef::Name { name: b },
        }],
    }));
    let (parted, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    all_ok(&parted);
    assert_volume(&mut ui, &views, after);
}

#[test]
fn a_side_of_a_planar_sketch_saved_by_the_name_of_its_line_keeps_it_when_another_is_drawn_onto_it() {
    // The block 20 × 10 × 10 with the side of Line 1, y = 0, moved 2 out: 20 · 12 · 10. b from x = 5 to 15 on it; the
    // merged side 1 more out: 20 · 13 · 10.
    shared_and_parted(
        include_str!("../../../../parts/move-face/a-side-of-a-block-moved-by-the-name-of-its-line.part.json"),
        0,
        ([5.0, 0.0], [15.0, 0.0]),
        (2400.0, 2600.0),
    );
}

#[test]
fn a_side_of_a_region_on_a_face_saved_by_the_name_of_its_line_keeps_it_when_another_is_drawn_onto_it() {
    // The block 20 × 10 × 10 with a boss 4 × 2 × 3 on its lid, the side of Line 1 of the Surface Sketch moved 1 out:
    // 2000 + 4 · 3 · 3. b from 1 to 3 along Line 1; the merged side 1 more out: 2000 + 4 · 4 · 3.
    shared_and_parted(
        include_str!("../../../../parts/move-face/a-side-of-a-boss-on-a-face-moved-by-the-name-of-its-line.part.json"),
        2,
        ([1.0, 0.0], [3.0, 0.0]),
        (2036.0, 2048.0),
    );
}
