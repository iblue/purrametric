//! Extends the sheets of the part tests of the repository at every boundary edge: each edge alone, by a short and by
//! a longer distance, as a feature after the last one of its part. Every extension gives a sheet that passes the
//! check at the end of a feature, or is refused with the failure of the feature; none ends in a bug.

use std::sync::Arc;

use pm_api::file::read_part;
use pm_features::{ExtendSurfaceFeature, Feature, FeatureError, OperationError, Part};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_operations::ExtendError;
use pm_testing::{BugFiles, PartSource, PartTest, repository_parts};
use pm_topology::BodyKind;

/// The distances every boundary edge is extended by, in mm: one well below the size of the faces of the part tests,
/// which are tens of millimetres, and one of that order, at which sides meet and surfaces end.
const DISTANCES: [f64; 2] = [1.0, 5.0];

/// What marks a part file that may hold a sheet: the result of a feature that builds one, or a feature that leaves
/// or changes one.
const SHEET_MARKS: [&str; 4] = ["\"surface\"", "deleteFace", "trimSurface", "extendSurface"];

/// The fewest boundary edges the part tests of the repository offer: the sheets of the tests of the surface features
/// alone have more than a hundred. Below it the test would pass without having tried what it is for.
const MIN_EDGES: usize = 100;

#[test]
fn every_boundary_edge_of_every_sheet_extends_to_a_valid_sheet_or_is_refused() {
    let parts = repository_parts();
    let tests = PartTest::discover(&parts).expect("the tests of the repository can be read");
    let (mut edges, mut extended, mut bugs) = (0, 0, Vec::new());
    for test in &tests {
        let PartSource::File(file) = &test.source;
        let content = std::fs::read_to_string(file).expect("the part file reads");
        if !SHEET_MARKS.iter().any(|mark| content.contains(mark)) {
            continue;
        }
        let opened = read_part(&content, &pm_font::NoFonts).expect("the part reads");
        let sink = Arc::new(BugFiles::new(
            std::env::temp_dir().join("pm-extend-test"),
            "test".to_string(),
        ));
        let mut part = Part::restore(sink, opened.features, opened.rollback, opened.counters);
        // A part that is expected to fail still has the sheets of its features before the failure: the failing feature
        // and what follows it are taken away, so that an extension can follow the last feature that builds.
        if let Err(failure) = part.regenerate(0) {
            for index in (failure.feature..part.features().len()).rev() {
                part.remove(index);
            }
        }
        let boundary: Vec<Name> = {
            let state = part.current();
            let world = state.world();
            state
                .bodies()
                .iter()
                .filter(|&&body| world.body(body).kind() == BodyKind::Sheet)
                .flat_map(|&body| world.body(body).edges())
                .filter(|edge| edge.lanes().count() == 1)
                .filter_map(|edge| edge.name().cloned())
                .collect()
        };
        for edge in &boundary {
            edges += 1;
            for distance in DISTANCES {
                let name = part.new_feature_name(Token::ExtendSurface);
                let reference = Reference::restore(EntityKind::Edge, edge.clone());
                let at = part.insert(Feature::ExtendSurface(ExtendSurfaceFeature::new(
                    name,
                    vec![reference],
                    distance,
                )));
                match part.regenerate(at) {
                    Ok(()) => extended += 1,
                    Err(failure) => {
                        if let FeatureError::Internal(report) = &failure.error {
                            bugs.push(format!("{}: {} by {distance}: {report:?}", test.name, edge.to_text()));
                        }
                    }
                }
                part.remove(at);
            }
        }
    }
    assert!(bugs.is_empty(), "extensions that end in a bug:\n{}", bugs.join("\n"));
    assert!(
        edges >= MIN_EDGES && extended >= MIN_EDGES,
        "{edges} boundary edges tried, {extended} extensions built"
    );
}

/// The failure of extending the boundary edge of a part test whose name starts with `edge` by `distance`, as a
/// feature after the last one of the part; none if the extension builds.
fn extension(test: &str, edge: &str, distance: f64) -> Option<FeatureError> {
    let file = repository_parts().join(format!("{test}.part.json"));
    let content = std::fs::read_to_string(file).expect("the part file reads");
    let opened = read_part(&content, &pm_font::NoFonts).expect("the part reads");
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-extend-test"),
        "test".to_string(),
    ));
    let mut part = Part::restore(sink, opened.features, opened.rollback, opened.counters);
    part.regenerate(0).expect("the part builds");
    let name = {
        let state = part.current();
        let world = state.world();
        state
            .bodies()
            .iter()
            .flat_map(|&body| world.body(body).edges())
            .filter(|e| e.lanes().count() == 1)
            .filter_map(|e| e.name().cloned())
            .find(|name| name.to_text().starts_with(edge))
            .expect("the boundary edge of that name")
    };
    let feature = part.new_feature_name(Token::ExtendSurface);
    let reference = Reference::restore(EntityKind::Edge, name);
    let at = part.insert(Feature::ExtendSurface(ExtendSurfaceFeature::new(
        feature,
        vec![reference],
        distance,
    )));
    part.regenerate(at).err().map(|failure| failure.error)
}

#[test]
fn a_moved_edge_that_would_run_over_itself_around_a_closed_round_is_refused() {
    // A round around a closed edge, cut across: the rest of its contact curve with the side is a boundary edge, and
    // its neighbour, the cut, runs beside it around the round. By 1 the cut reaches the distance nearby. By 5 it
    // reaches it only three turns further around the closed contact curve: the moved edge would run over itself, and
    // the extension is refused as crossing itself, at the corners, before any curve is fitted.
    let test = "bugs/report-184355-extend-the-cut-across-a-round";
    let edge = "Edge(Extrude 3 · Side(Sketch 4 / Circle 1), Fillet 1 · Blend(";
    assert!(extension(test, edge, 1.0).is_none());
    let Some(FeatureError::Operation(failure)) = extension(test, edge, 5.0) else {
        panic!("the extension by 5 is refused by the operation");
    };
    assert!(
        matches!(failure.error, OperationError::Extend(ExtendError::CrossesItself(_))),
        "{:?}",
        failure.error
    );
}
