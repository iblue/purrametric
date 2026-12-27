//! Which way a round closes where its Faces become tangent ([`TangentEnds`]) follows from the part alone: the same
//! Fillet gives the same Faces, Edges and Vertices in a part just read and after an edit there and back. And a round
//! beside a fill that its Edge does not follow exactly builds at every radius.

use std::sync::Arc;

use pm_analysis::AnalysisWorld as _;
use pm_features::{Feature, Part};
use pm_geometry::CurveEval;
use pm_numerics::MIN_FEATURE_FACTOR;
use pm_oriented_geometry::OrientedEdgeRef as _;
use pm_testing::{BugFiles, repository_parts};
use pm_topology::{BlendKind, TangentEnds};

/// The part, below `parts/`. Its last feature is a Fillet of the foot of a fill that starts tangent to its wall.
const PART: &str = "bugs/round-r6-of-the-foot-of-a-fill-that-starts-tangent-to-its-wall";

/// Two radii of that Fillet and the way its rounds close: at the larger one the two Faces do not tell the tangent end.
const SIZES: [(f64, TangentEnds); 2] = [(6.0, TangentEnds::Closed), (1.0, TangentEnds::Told)];

/// The part `name`, below `parts/`, as read from its file, with the radius `size` for its last feature, computed.
fn read(name: &str, size: f64) -> Part {
    let file = repository_parts().join(format!("{name}.part.json"));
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
        panic!("the last feature is a Fillet");
    };
    let changed = Feature::Fillet(fillet.with_size(size));
    part.replace(last, changed);
    part.update()
        .unwrap_or_else(|failure| panic!("the radius {size}: {failure:?}"));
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
    let fresh = SIZES.map(|(size, _)| read(PART, size));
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

/// Parts, below `parts/`, whose last feature is a Fillet of Edges below a fill, with the number of Edges it leaves. One
/// of these Edges ends where its Faces become tangent, and leaves their intersection before that within its tolerance.
const PARTS_BELOW_A_FILL: [(&str, usize); 2] = [
    (
        "bugs/round-r1-between-a-fill-and-a-flat-face-it-leaves-with-its-curvature",
        37,
    ),
    (
        "bugs/round-r2-between-a-fill-and-a-flat-face-it-leaves-tangentially",
        36,
    ),
];

/// Radii of those Fillets. How wide the band is where a contact Curve crosses the Edge depends on them: a Vertex holds
/// it at some, and at others it is too wide for a Vertex and too short for an Edge.
const SIZES_BELOW_A_FILL: [f64; 13] = [0.2, 0.5, 0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.5, 2.0, 2.5, 3.0];

#[test]
fn a_round_below_a_fill_builds_at_every_radius_without_a_short_edge() {
    for (name, edges) in PARTS_BELOW_A_FILL {
        let mut part = read(name, SIZES_BELOW_A_FILL[0]);
        for size in SIZES_BELOW_A_FILL {
            resize(&mut part, size);
            let state = part.current();
            let world = state.world();
            let &[body] = state.bodies() else {
                panic!("{name}, the radius {size}: {} bodies", state.bodies().len());
            };
            assert_eq!(world.deep_check(Some(body)), vec![], "{name}, the radius {size}");
            let body = world.body(body);
            for e in body.edges() {
                let least = MIN_FEATURE_FACTOR * e.largest_tolerance();
                assert!(
                    e.length() > least,
                    "{name}, the radius {size}: {} of {least}",
                    e.length()
                );
            }
            let cells = (body.faces().count(), body.edges().count());
            assert_eq!(cells, (15, edges), "{name}, the radius {size}");
        }
    }
}
