//! The export of every part test that builds as STL: its solids written, read back as a reader sees the file and
//! judged ([`pm_testing::stl_export`]).
//!
//! The sweep takes minutes over all part tests and is not part of the gate before every commit; it runs before a push
//! or after a change to the tessellation or the writer, in a release build:
//! `cargo test --release -p pm-testing --test stl -- --ignored`, or as `cargo run --release -p pm-testing -- stl`,
//! which prints the same report and keeps the files with `--out <directory>`. It fails while a solid is not written as
//! promised: every such solid is a finding about the tessellation or the writer, listed with what is wrong and the
//! kinds of its surfaces.

use pm_testing::{TestRunner, Timing, processors, repository_parts, stl_export_report, stl_exports, stl_exports_agree};

#[test]
#[ignore = "minutes over every part test, run before a push"]
fn every_part_test_that_builds_is_written_as_a_closed_stl_file() {
    let runner = TestRunner::new(repository_parts(), Timing::Reported).with_jobs(processors());
    let results = stl_exports(&runner, &[], None).expect("the tests of the repository can be read");
    let report = stl_export_report(&results);
    println!("{report}");
    assert!(stl_exports_agree(&results), "{report}");
}

#[test]
fn a_plate_a_loft_an_apple_a_groove_across_a_seam_a_blend_a_cage_and_raised_circles_are_written_as_closed_stl_files() {
    // The sweep in small, in the gate, so that it cannot rot: the plate with its hole, whose rings meet the planes; a
    // loft; an apple, whose poles are points of one face; a groove cut across the seam of a cup; the round of the
    // corner of a cube; a body of a cage; and circles raised on a doubly curved face, whose rings have curves in the
    // parameter plane that are fitted and no vertex.
    let runner = TestRunner::new(repository_parts(), Timing::Reported).with_jobs(processors());
    let filters = [
        "extrude/blind/plate-with-hole".to_string(),
        "loft/circle-against-a-crescent".to_string(),
        "bugs/apple-from-an-arc-ending-on-its-axis".to_string(),
        "bugs/cup-with-a-groove-across-its-bottom".to_string(),
        "fillet/corner-of-a-cube".to_string(),
        "subd/box-3x3x3".to_string(),
        "bugs/a-circle-of-a-surface-sketch-raised-on-a-lofted-belly".to_string(),
        "bugs/a-raised-circle-on-a-lofted-belly-exported-as-stl".to_string(),
    ];
    let results = stl_exports(&runner, &filters, None).expect("the tests exist");
    let report = stl_export_report(&results);
    assert!(stl_exports_agree(&results), "{report}");
}
