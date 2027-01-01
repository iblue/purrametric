//! The regions of a 3D sketch through the session: in the view of the open sketch and of the model, with whether a
//! feature made of one starts reversed, and why a contour has none.

use pm_protocol::sketch::RegionGapView;

use super::*;

/// The views of a 3D sketch with the closed polygon through `corners`.
struct Drawn {
    /// The open sketch.
    open: SketchView,
    /// The positions of the corners of its regions.
    open_positions: Vec<f32>,
    /// The main view after the sketch was left.
    main: ModelView,
    /// The positions of the corners of the regions there.
    main_positions: Vec<f32>,
}

/// The positions of the regions `regions` of a header, in `envelope`.
fn positions(envelope: &[u8], regions: &serde_json::Value) -> Vec<f32> {
    let regions = regions.as_array().expect("regions").iter();
    regions.flat_map(|r| f32s(envelope, &r["positions"])).collect()
}

/// Draws the closed polygon through `corners` in a new 3D sketch and leaves it.
fn drawn(corners: &[[f64; 3]]) -> Drawn {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::SpatialSketch,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = inserted.features[0].name;
    ui.send(RequestBody::OpenSketch { feature, quality: None });
    let count = u32::try_from(corners.len()).expect("a few corners");
    let points = corners.iter().map(|&position| SketchOp::AddPoint { position });
    let lines = (0..count).map(|i| SketchOp::AddEntity {
        geometry: EntitySpec::Line {
            start: created(i),
            end: created((i + 1) % count),
        },
        construction: false,
    });
    let ops = points.chain(lines).collect();
    let body = |reply: Reply| match reply.result {
        ReplyResult::Ok { body } => body,
        ReplyResult::Failed { error } => panic!("refused: {error:?}"),
    };
    let (reply, header, envelope) = ui.send_raw(RequestBody::EditSketch { ops });
    let (open, _) = sketch(body(reply));
    let open_positions = positions(&envelope, &header["result"]["body"]["sketch"]["regions"]);
    let (reply, header, envelope) = ui.send_raw(RequestBody::FinishSketch { quality: None });
    let (_, views) = part(body(reply));
    let at = views
        .iter()
        .position(|v| v.kind == ViewKind::Main)
        .expect("the main view");
    Drawn {
        open,
        open_positions,
        main: views[at].clone(),
        main_positions: positions(
            &envelope,
            &header["result"]["body"]["views"][at]["sketches"][0]["regions"],
        ),
    }
}

#[test]
fn a_flat_contour_of_a_3d_sketch_has_a_region_where_it_lies_in_both_views() {
    // Clockwise seen from above: the normal of the contour points down.
    let corners = [[0.0, 0.0, 7.0], [0.0, 3.0, 7.0], [4.0, 3.0, 7.0], [4.0, 0.0, 7.0]];
    let down = drawn(&corners);
    let (open, shown) = (&down.open.regions, &down.main.sketches[0]);
    assert_eq!((open.len(), shown.regions.len()), (1, 1));
    for positions in [&down.open_positions, &down.main_positions] {
        assert_eq!(positions.len(), 12);
        let at = positions.as_chunks::<3>().0;
        assert!(
            at.iter().all(|p| (p[2] - 7.0).abs() < 1e-6 && p[1] >= 0.0),
            "{positions:?}"
        );
    }
    assert!(open[0].in_sketch_profile && shown.regions[0].in_sketch_profile);
    assert!(!open[0].starts_reversed && shown.regions[0].starts_reversed);
    assert!(shown.region_gaps.is_empty());
    let up = drawn(&[corners[3], corners[2], corners[1], corners[0]]);
    assert!(!up.main.sketches[0].regions[0].starts_reversed);
}

#[test]
fn a_contour_that_is_not_flat_is_told() {
    let bent = [[0.0, 0.0, 0.0], [3.0, 0.0, 0.0], [3.0, 3.0, 0.4], [0.0, 3.0, 0.0]];
    let shown = &drawn(&bent).main.sketches[0];
    let [RegionGapView::NotFlat { entities, deviation }] = &shown.region_gaps[..] else {
        panic!("not flat: {:?}", shown.region_gaps);
    };
    assert_eq!(entities.len(), 4);
    assert!((deviation - 0.1).abs() < 0.01);
    assert!(shown.regions.is_empty());
}
