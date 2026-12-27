//! Every Body of every part test that builds, taken apart into its Faces and knit again: it has to come back
//! ([`pm_testing::unknit_round_trip`]).
//!
//! The sweep takes minutes over all part tests and is not part of the gate before every commit; it runs after a change
//! to the unknit or the knit, in a release build: `cargo test --release -p pm-testing --test unknit -- --ignored`, or as
//! `cargo run --release -p pm-testing -- unknit`, which prints the same report. It fails while a Body does not come
//! back: every such Body is a finding about one of the two operations, listed with its differences.

use pm_testing::{
    TestRunner, Timing, processors, repository_parts, unknit_round_trip_report, unknit_round_trips,
    unknit_round_trips_agree,
};

/// Fails with the report unless every Body of the tests `filters` match comes back.
fn assert_come_back(filters: &[String]) {
    let runner = TestRunner::new(repository_parts(), Timing::Reported).with_jobs(processors());
    let results = unknit_round_trips(&runner, filters).expect("the tests exist and can be read");
    let report = unknit_round_trip_report(&results);
    println!("{report}");
    assert!(unknit_round_trips_agree(&results), "{report}");
}

#[test]
#[ignore = "minutes over every part test, run after a change to the unknit or the knit"]
fn every_body_of_every_part_test_comes_back_from_an_unknit() {
    assert_come_back(&[]);
}

#[test]
fn a_plate_a_loft_an_apple_a_rounded_corner_and_bodies_of_cages_come_back_from_an_unknit() {
    // The sweep in small, in the gate, so that it cannot rot: a plate, whose hole meets its planes in rings; a loft; an
    // apple, a single Face with poles; the round of the corner of a cube, tangent to its walls; a Body of a cage; and
    // one whose patches, tangent to each other, meet at corners across which their Surfaces cannot be intersected.
    assert_come_back(&[
        "extrude/blind/plate-with-hole".to_string(),
        "loft/circle-against-a-crescent".to_string(),
        "bugs/apple-from-an-arc-ending-on-its-axis".to_string(),
        "fillet/corner-of-a-cube".to_string(),
        "subd/box-3x3x3".to_string(),
        "subd/interop/thicken/saddle-sheet".to_string(),
    ]);
}
