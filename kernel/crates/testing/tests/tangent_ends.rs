//! Which way a round closes where its Faces become tangent ([`TangentEnds`]) follows from the part alone: the same
//! Fillet gives the same Faces, Edges and Vertices in a part just read and after an edit there and back.

use std::sync::Arc;

use pm_features::{Feature, Part};
use pm_geometry::CurveEval;
use pm_testing::{BugFiles, repository_parts};
use pm_topology::{BlendKind, TangentEnds};

/// The part, below `parts/`. Its last feature is a Fillet of the foot of a fill that starts tangent to its wall.
const PART: &str = "bugs/round-r6-of-the-foot-of-a-fill-that-starts-tangent-to-its-wall";

/// Two radii of that Fillet and the way its rounds close: at the smaller one the cross sections beside the tangent end
/// are so narrow that the two Faces do not tell them.
const SIZES: [(f64, TangentEnds); 2] = [(6.0, TangentEnds::Closed), (16.0, TangentEnds::Told)];

/// The part as read from its file, with the radius `size` for its last feature, computed.
fn read(size: f64) -> Part {
    let file = repository_parts().join(format!("{PART}.part.json"));
    let content = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-tangent-ends-test"),
        "tangent-ends".to_string(),
    ));
    let opened = pm_api::file::read_part(&content, &pm_font::NoFonts).expect("the part reads");
    let mut part = Part::restore(
        sink,
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables of the part apply");
    resize(&mut part, size);
    part
}

/// Gives the last feature of `part`, a Fillet, the radius `size` and computes what that leaves uncomputed.
fn resize(part: &mut Part, size: f64) {
    let last = part.features().len() - 1;
    let Feature::Fillet(fillet) = &part.features()[last] else {
        panic!("the last feature of {PART} is a Fillet");
    };
    let changed = Feature::Fillet(fillet.with_size(size));
    part.replace(last, changed);
    part.update()
        .unwrap_or_else(|failure| panic!("{PART} builds with the radius {size}: {failure:?}"));
}

/// The Faces, Edges and Vertices of `part` by their names, the Edges with their middles and the Vertices with their
/// Points to the last bit, in an order that depends on nothing else.
fn cells(part: &Part) -> Vec<String> {
    let state = part.current();
    let mut cells = Vec::new();
    for &body in state.bodies() {
        let body = state.world().body(body);
        cells.extend(body.faces().map(|f| format!("Face {}", f.name().to_text())));
        cells.extend(body.edges().map(|e| {
            let middle = e.curve().eval((e.t0() + e.t1()) / 2.0);
            format!("Edge {:?} through {middle:?}", e.name().map(|n| n.to_text()))
        }));
        cells.extend(
            body.vertices()
                .map(|v| format!("Vertex {:?} at {:?}", v.name().map(|n| n.to_text()), v.point())),
        );
    }
    cells.sort();
    cells
}

/// The ways recorded for the rounds of the last call of `part`, each once.
fn ways(part: &Part) -> Vec<TangentEnds> {
    let state = part.current();
    let bodies = state.bodies().iter().map(|&body| state.world().body(body));
    let calls: Vec<_> = bodies
        .flat_map(|body| body.faces())
        .filter_map(|face| face.blend().and_then(BlendKind::call))
        .collect();
    let last = calls.iter().map(|call| call.number).max();
    let mut ways: Vec<_> = calls
        .iter()
        .filter(|call| Some(call.number) == last)
        .map(|call| call.tangent_ends)
        .collect();
    ways.dedup();
    ways
}

#[test]
fn a_round_closes_the_same_way_in_a_part_just_read_and_after_an_edit_there_and_back() {
    let fresh = SIZES.map(|(size, _)| read(size));
    for (part, (size, way)) in fresh.iter().zip(SIZES) {
        assert_eq!(ways(part), [way], "the radius {size}");
    }
    let expected = [cells(&fresh[0]), cells(&fresh[1])];
    for (first, mut part) in fresh.into_iter().enumerate() {
        for size in [1 - first, first] {
            resize(&mut part, SIZES[size].0);
            assert_eq!(
                cells(&part),
                expected[size],
                "the radius {} after {}",
                SIZES[size].0,
                SIZES[1 - size].0
            );
        }
    }
}
