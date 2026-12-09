//! What the tests of the interoperation parts share: a case regenerated from the file the generator writes, the figures
//! of its bodies, and the comparison against an estimate.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_features::{Part, State};
use pm_numerics::LINEAR_RESOLUTION;
use pm_testing::{BugFiles, interop_part_file};

/// The part of the case `name` (`interop/<feature>/<what is done>`) as the kernel regenerates it from the file the
/// generator writes.
///
/// # Preconditions
/// The case builds.
pub fn regenerated(name: &str) -> Part {
    let file = interop_part_file(name).unwrap_or_else(|| panic!("{name} is a case"));
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-subd-interop-test"),
        "subd-interop".to_string(),
    ));
    let opened = pm_api::file::read_part(&file, &pm_font::NoFonts).expect("the part reads");
    let mut part = Part::restore(
        sink,
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables of the part apply");
    part.regenerate(0)
        .unwrap_or_else(|failure| panic!("{name} builds: {failure:?}"));
    part
}

/// The state after the last feature.
pub fn last(part: &Part) -> &State {
    part.state_after(part.features().len() - 1).expect("computed")
}

/// The volume of the body number `body` of the last state.
pub fn volume(part: &Part, body: usize) -> f64 {
    let state = last(part);
    state
        .world()
        .body(state.bodies()[body])
        .mass_properties(LINEAR_RESOLUTION)
        .expect("converges")
        .volume
}

/// The area of the body number `body` of the last state.
#[allow(dead_code)]
pub fn area(part: &Part, body: usize) -> f64 {
    let state = last(part);
    state
        .world()
        .body(state.bodies()[body])
        .area(LINEAR_RESOLUTION)
        .expect("converges")
}

/// Asserts that `found` lies within `tolerance` of `expected` relative to `expected`.
pub fn assert_near(what: &str, found: f64, expected: f64, tolerance: f64) {
    assert!(
        (found - expected).abs() <= tolerance * expected.abs(),
        "{what}: {found} against the estimate {expected}"
    );
}
