//! The round trip of every part test that builds through STEP: its solids written, read back by the reader of the
//! kernel and compared with what they were ([`pm_testing::step_round_trip`]).
//!
//! The sweep takes minutes over all part tests and is not part of the gate before every commit; it runs before a push
//! or after a change to the writer, the reader or the import, in a release build:
//! `cargo test --release -p pm-testing --test step -- --ignored`, or as `cargo run --release -p pm-testing -- step`,
//! which prints the same report and keeps the files with `--out <directory>`. It fails while a body does not come back:
//! every such body is a finding about the writer, the reader or the import, listed with its differences and the kinds
//! of its surfaces.

use pm_testing::{
    TestRunner, Timing, repository_parts, step_round_trip_report, step_round_trips, step_round_trips_agree,
};

#[test]
#[ignore = "minutes over every part test, run before a push"]
fn every_part_test_that_builds_comes_back_from_step() {
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let results = step_round_trips(&runner, &[], None).expect("the tests of the repository can be read");
    let report = step_round_trip_report(&results);
    println!("{report}");
    assert!(step_round_trips_agree(&results), "{report}");
}

#[test]
fn a_plate_and_a_loft_come_back_from_step() {
    // Two part tests, the plate with its hole exact and the loft fitted: the sweep in small, in the gate, so that it
    // cannot rot.
    let runner = TestRunner::new(repository_parts(), Timing::Reported);
    let filters = [
        "extrude/blind/plate-with-hole".to_string(),
        "loft/circle-against-a-crescent".to_string(),
    ];
    let results = step_round_trips(&runner, &filters, None).expect("the tests exist");
    let report = step_round_trip_report(&results);
    assert!(step_round_trips_agree(&results), "{report}");
}
