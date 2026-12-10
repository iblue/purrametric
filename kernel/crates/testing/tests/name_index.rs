//! The index of names against its general case: the part tests whose files hold what changes the names an index is
//! asked for (merged names, pieces of split objects, patterns, mirrors, transforms and Booleans) regenerated with the
//! check of the index on, on every processor of the machine. Every lookup of a face, an edge or a vertex is compared
//! with relating the reference to every object of that kind; an object the index left out fails its feature as a bug,
//! and so the test, which otherwise passes as in the plain run.

use pm_protocol::testing::Verdict;
use pm_testing::{PartSource, PartTest, TestRunner, Timing, processors, repository_parts};

/// What a part file holds, with the spaces of its JSON removed, that makes its test one of the run: a merged name, a
/// link of a piece, a pattern, a mirror, a transform, a Boolean feature.
const MARKERS: [&str; 6] = [
    "\"type\":\"merged\"",
    "\"kind\":\"Piece\"",
    "\"type\":\"pattern\"",
    "\"type\":\"mirror\"",
    "\"type\":\"transform\"",
    "\"type\":\"boolean\"",
];

/// True if the part file of `test` holds one of the [`MARKERS`].
fn meets_the_index(test: &PartTest) -> bool {
    let PartSource::File(path) = &test.source;
    let content = std::fs::read_to_string(path).expect("the part file of a discovered test reads");
    let compact: String = content.chars().filter(|c| !c.is_whitespace()).collect();
    MARKERS.iter().any(|marker| compact.contains(marker))
}

#[test]
fn the_index_offers_every_object_a_reference_of_a_part_test_relates_to() {
    let parts = repository_parts();
    let tests: Vec<PartTest> = PartTest::discover(&parts)
        .expect("the tests of the repository can be read")
        .into_iter()
        .filter(meets_the_index)
        .collect();
    assert!(!tests.is_empty(), "the repository has part tests that meet the index");
    let report = TestRunner::new(parts, Timing::Reported)
        .with_jobs(processors())
        .with_index_check()
        .run_all(&tests, &[], &[]);
    let failed: Vec<String> = report
        .tests
        .iter()
        .filter(|t| t.verdict == Verdict::Failed)
        .flat_map(|t| t.failures.iter().map(move |f| format!("{}: {}", t.test, f.reason)))
        .collect();
    println!("{} part tests regenerated with the check of the index", tests.len());
    assert!(
        failed.is_empty(),
        "part tests that fail with the check of the index:\n{}",
        failed.join("\n")
    );
}
