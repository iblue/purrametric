//! The part tests: parts of the directory `kernel/parts` with expectations, built by the kernel, checked and compared
//! with their approved snapshots. A module above the kernel that uses its public interface (the file format, the
//! features, the analysis) and, for reproduction files and counters, the trace and the sink of bugs.
//!
//! - [`PartTest`] and its [`Expectation`]s: one test per file of expectations, its part beside it.
//! - [`TestRunner`]: runs a test (validity, determinism, expectations, snapshot, comparison) and approves changes.
//! - The binary `pm-testing` runs and approves from the command line and writes the report as JSON for the debug
//!   tools of the UI; the integration test of this crate runs every test with `cargo test`.
//!
//! The verdicts follow the levels of the comparison with a snapshot: `Unchanged` (hash and counters the same),
//! `Changed` (every check holds, but something differs: to be approved), `Failed` (a check fails; never approved).

mod runner;
mod test;

use std::path::PathBuf;

pub use runner::{AREA_TOLERANCE, COUNTER_TOLERANCE, MASS_TARGET, SHAPE_DISTANCE, TestRunner};
pub use test::{DiscoveryError, Expectation, PART_EXTENSION, PartSource, PartTest, SNAPSHOT_EXTENSION, TEST_EXTENSION};

/// The directory of the parts of the repository, `kernel/parts`, as this crate was compiled from it.
pub fn repository_parts() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("parts")
}
