//! Runs every part test of the repository: none may fail. Changed tests pass and are listed; `pm-testing approve`
//! writes their snapshots.

use pm_protocol::testing::Verdict;
use pm_testing::{PartTest, TestRunner, repository_parts};

#[test]
fn every_part_test_of_the_repository_passes() {
    let parts = repository_parts();
    let tests = PartTest::discover(&parts).expect("the tests of the repository can be read");
    assert!(
        !tests.is_empty(),
        "the repository has part tests in {}",
        parts.display()
    );
    let report = TestRunner::new(parts).run_all(&tests, &[]);
    for t in &report.tests {
        for c in &t.changes {
            println!("{}: changed: {c}", t.test);
        }
    }
    let failed: Vec<String> = report
        .tests
        .iter()
        .filter(|t| t.verdict == Verdict::Failed)
        .flat_map(|t| t.failures.iter().map(move |f| format!("{}: {}", t.test, f.reason)))
        .collect();
    assert!(failed.is_empty(), "failed part tests:\n{}", failed.join("\n"));
}
