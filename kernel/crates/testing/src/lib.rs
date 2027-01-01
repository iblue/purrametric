//! The part tests and the library. The part tests: parts of the directory `kernel/parts` with expectations, built by
//! the kernel, checked and compared with their approved snapshots. The library: real parts, translated from their
//! programs and compared with the shape another kernel built. A module above the kernel that uses its public interface
//! (the file format, the features, the sketch, the analysis, the exchange) and, for reproduction files and counters,
//! the trace and the sink of bugs.
//!
//! - [`PartTest`] and its [`Expectation`]s: one test per file of expectations, its part beside it.
//! - [`IntersectionTest`]: the intersection of two faces of sheets in isolation, measured by its counters and its time.
//! - [`Budget`]: the bounds of the counters and the times of a test, written in its file.
//! - [`TestRunner`]: runs a test (validity, the same result with and without the trace, expectations, snapshot,
//!   comparison) and approves changes.
//! - [`IntersectionCall`] and [`CallSummary`]: the time and the counters of every call of an intersection in a run.
//! - [`open_parts`]: the time each part takes to open, from the request of the UI to its reply.
//! - [`Phases`] and [`PhaseReport`]: where the time of the features of a run goes, as a tree of the spans of their
//!   phases, per kind of feature.
//! - [`robust`]: the robust run of the intersection of two faces, random pairs from a seed checked against what
//!   holds for every pair.
//! - [`FeatureScriptTranslator`]: a FeatureScript program of the library as a part ([`read_program`] reads it).
//! - [`Library`] with its [`LibraryManifest`]: the archives of the library; [`build`] builds and judges one part.
//! - [`step_round_trip`]: the solids of a part test written as STEP and read back, compared with what they were.
//! - [`unknit_round_trip`]: the Bodies of a part test taken apart into their Faces and knit again, compared with what
//!   they were.
//! - [`stl_export`]: the solids of a part test written as STL and judged as a reader sees the file.
//! - [`in_parallel`]: the tests of a run spread over threads, each test on one of them.
//! - The binary `pm-testing` runs and approves from the command line and writes the report as JSON for the debug
//!   tools of the UI; the integration test of this crate runs every test with `cargo test`.
//!
//! The verdicts follow the levels of the comparison with a snapshot: `Unchanged` (everything within the tolerances of
//! a test), `Changed` (every check holds, but something differs beyond them: to be approved), `Failed` (a check
//! fails, or a counter left its tolerance; approved only when named).
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod audit;
mod budget;
mod build;
mod calls;
mod certify;
mod directions;
mod fairness;
mod featurescript;
mod intersection;
mod library;
mod open;
mod parallel;
mod phases;
pub mod robust;
mod runner;
mod sketch_sources;
mod step_round_trip;
mod stl_export;
mod subd_interop;
mod subd_parts;
mod test;
mod translator;
mod unknit_round_trip;

use std::path::PathBuf;

pub use audit::{AUDIT_DISTANCE, DirectedDistance, LibraryAudit, ShapeAudit, SurfaceKind, audit, audit_report};
pub use budget::{Budget, PERF_MIN_TIME, PERF_RUNS, PERF_TOLERANCE, RELEASE, Timing, median, median_times};
pub use build::{BuildReport, Built, build_parts, build_report};
pub use calls::{CURVE_SURFACE_TARGET, CallKind, CallSummary, DEFAULT_WORST, IntersectionCall, SURFACE_SURFACE_TARGET};
pub use certify::{CERTIFY_PLACES, Certification, CertificationVerdict, MEASUREMENT_ULPS};
pub use fairness::{COUNTED_SWING, CURVATURE_LINES, CURVATURE_PLACES, curvature_swings, most_curvature_swings};
pub use featurescript::{Call, Expr, ProgramError, read_program};
pub use intersection::{INTERSECT, INTERSECTION_EXTENSION, IntersectionTest, PIECE_SAMPLES};
pub use library::{
    BuildStage, FEATURE_TIMEOUT_SECONDS, Library, LibraryFile, LibraryManifest, LibraryOutcome, LibraryResult,
    MANIFEST_FILE, ReferenceMetrics, build, chunk, measure_reference, panic_text, report, repository_library,
};
pub use open::{DEFAULT_OPEN_RUNS, OPEN_ANGLE, OPEN_CHORD, Opening, open_parts, open_report};
pub use parallel::{in_parallel, processors};
pub use phases::{PathTime, PhaseReport, PhaseRow, Phases, feature_kind};
pub use runner::{
    AREA_TOLERANCE, BugFiles, COUNTER_SLACK, COUNTER_TOLERANCE, MASS_TARGET, PLACE_TOLERANCE, SHAPE_DISTANCE,
    SweepPoint, TestRunner, VOLUME_TOLERANCE,
};
pub use sketch_sources::SketchSources;
pub use step_round_trip::{
    BodyRoundTrip, FaceDifference, TestRoundTrip, step_round_trip, step_round_trip_report, step_round_trips,
    step_round_trips_agree,
};
pub use stl_export::{
    BodyStl, STL_STANDARD_ANGLE, STL_STANDARD_FRACTION, TestStl, stl_export, stl_export_report, stl_exports,
    stl_exports_agree,
};
pub use subd_interop::{barrel_cage, interop_cases, interop_part_file, pebble_cage, saddle_cage};
pub use subd_parts::{
    MeshMeasure, SUBD_CASES, SUBD_PERF_CASES, SUBD_REFUSED, dome_cage, mesh_measures, mesh_triangles, subd_case,
    subd_part_file,
};
pub use test::{
    CountedKind, DiscoveryError, Expectation, PART_EXTENSION, PartSource, PartTest, SNAPSHOT_EXTENSION, TEST_EXTENSION,
    unmatched_filters,
};
pub use translator::{FeatureScriptTranslator, Translation, TranslationError};
pub use unknit_round_trip::{
    BodyUnknit, TestUnknit, unknit_round_trip, unknit_round_trip_report, unknit_round_trips, unknit_round_trips_agree,
};

/// The allocator of every program of this crate, the command line, its tools and the integration tests: the kernel
/// allocates many small blocks, on every thread of the pool, and one heap per thread without locks serves that faster
/// than the allocator of the system.
#[global_allocator]
static ALLOCATOR: mimalloc::MiMalloc = mimalloc::MiMalloc;

/// The directory of the parts of the repository, `kernel/parts`, as this crate was compiled from it.
pub fn repository_parts() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("parts")
}
