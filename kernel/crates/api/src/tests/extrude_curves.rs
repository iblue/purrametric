//! A surface Extrude of curves in space through the protocol: a band of the upper Edges of a block, the code of a
//! profile without a side, and the code of a contour that crosses itself with its two Edges.

use super::*;

/// The heights of the block of [`block_with_its_top_edges`] and of the band above it.
const BLOCK_HEIGHT: f64 = 10.0;
const BAND_HEIGHT: f64 = 5.0;

/// A session with the rectangle of 20 × 10 on Top extruded by [`BLOCK_HEIGHT`], and the Edges of its top Face with
/// their middles.
fn block_with_its_top_edges(ui: &mut Ui) -> Vec<(NameId, [f64; 3])> {
    let (region, _) = rectangle_on_top(ui);
    let (extruded, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], BLOCK_HEIGHT),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(extruded.features[1].status, FeatureStatus::Ok);
    views[0]
        .faces
        .iter()
        .find(|face| face.planar && face.edges.iter().all(|e| (e.middle[2] - BLOCK_HEIGHT).abs() < 1e-9))
        .expect("the top of the block")
        .edges
        .iter()
        .map(|e| (e.edge, e.middle))
        .collect()
}

#[test]
fn the_upper_edges_of_a_block_extrude_into_a_band_and_two_opposite_ones_have_no_side() {
    let mut ui = Ui::new();
    let top = block_with_its_top_edges(&mut ui);
    let edges: Vec<NameId> = top.iter().map(|&(edge, _)| edge).collect();
    assert_eq!(edges.len(), 4);
    // Two opposite Edges, the long sides at y = 0 and y = 10, enclose no area closed by their chords.
    let opposite: Vec<NameId> = top
        .iter()
        .filter(|(_, middle)| (middle[0] - 10.0).abs() < 1e-9)
        .map(|&(edge, _)| edge)
        .collect();
    assert_eq!(opposite.len(), 2);
    let (preview, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: surface(opposite, BAND_HEIGHT),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &preview.features[2].status else {
        panic!("no side: {:?}", preview.features[2].status);
    };
    assert_eq!(error.code, "Parameter.ProfileWithoutSide");
    // The four: one closed band of four Faces beside the block, above it along the sense of the loop.
    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: surface(edges.clone(), BAND_HEIGHT),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[2].status, FeatureStatus::Ok);
    assert_eq!(built.features[2].spec, surface(edges, BAND_HEIGHT));
    assert_eq!(views[0].bodies.len(), 2);
    let band = views[0].bodies.iter().find(|b| !b.solid).expect("the band, a sheet");
    assert_eq!(band.faces.len(), 4);
}

#[test]
fn a_chain_of_a_sketch_that_crosses_itself_fails_with_its_two_edges() {
    // A bow tie 10 above Top: the first and the third line cross at (5, 5).
    let corners = [[0.0, 0.0, 0.0], [10.0, 10.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]];
    let mut ops: Vec<SketchOp> = corners
        .iter()
        .map(|&position| SketchOp::AddPoint { position })
        .collect();
    for i in 0..4 {
        ops.push(SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: created(i),
                end: created((i + 1) % 4),
            },
            construction: false,
        });
    }
    let mut ui = Ui::new();
    let (_, _, drawn) = two_sketches(&mut ui, ops);
    let lines: Vec<NameId> = drawn.entities.iter().map(|e| e.name).collect();
    assert_eq!(lines.len(), 4);
    let (extruded, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: surface(lines, BAND_HEIGHT),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &extruded.features[3].status else {
        panic!("the bow tie crosses itself: {:?}", extruded.features[3].status);
    };
    assert_eq!(error.code, "Operation.Sweep.CrossesItself");
    assert_eq!(error.objects.len(), 2, "the two Edges that cross");
}
