//! The time it takes to build the parts of a set of tests: read the file and regenerate every feature, on `jobs`
//! threads, parts side by side. The measure of the speed of the kernel on the parts of the repository, without the
//! checks and the tessellation that other commands add to a build.
//!
//! The parts are taken largest file first, a cost known before building, so that the largest do not start last. The
//! parts are the outer items of the pool of the kernel; the parallel phases inside a part (the questions of the
//! arrangement table, the checks) are tasks of the same pool, so that threads that have no part left help the parts
//! that are still running. `RAYON_NUM_THREADS=1` runs all of it on one thread, which keeps a count of instructions
//! free of the threads of the pool looking for work.

use std::fs;
use std::sync::Arc;
use std::time::Instant;

use pm_api::file::read_part;
use pm_api::monotonic_clock;
use pm_features::Part;
use pm_geometric_algorithms::Flattening;
use serde::Serialize;

use crate::parallel::in_parallel;
use crate::runner::BugFiles;
use crate::test::{PartSource, PartTest};

/// What building one part took.
#[derive(Clone, Debug, Serialize)]
pub struct Built {
    /// The name of the test whose part was built.
    pub test: String,
    /// When reading the file began, in ns after the start of the run.
    pub start: u64,
    /// The time from reading the file to the last feature, in ns.
    pub time: u64,
    /// The number of the thread of the pool that built the part.
    pub thread: usize,
    /// Whether every feature regenerated; a part that fails on purpose does not.
    pub regenerated: bool,
}

/// The builds of a set of parts and the time they took together.
#[derive(Clone, Debug, Serialize)]
pub struct BuildReport {
    /// The threads the parts were spread over.
    pub jobs: usize,
    /// The time from the first part started to the last one done, in ns.
    pub wall: u64,
    /// The parts in the order of the tests given.
    pub parts: Vec<Built>,
}

/// Builds the parts of `tests` on `jobs` threads.
///
/// # Preconditions
/// `jobs` ≥ 1.
///
/// # Errors
/// A text for the developer naming the first test whose part cannot be read.
///
/// # Cost
/// The work of every part divided over the threads; the files are read before the clock starts.
pub fn build_parts(tests: &[&PartTest], jobs: usize) -> Result<BuildReport, String> {
    assert!(jobs >= 1, "a build needs a thread");
    let mut work: Vec<(usize, String, String)> = Vec::with_capacity(tests.len());
    for (i, test) in tests.iter().enumerate() {
        let PartSource::File(path) = &test.source;
        let content = fs::read_to_string(path).map_err(|e| format!("{}: cannot read the part: {e}", test.name))?;
        work.push((i, test.name.clone(), content));
    }
    // Largest first; a stable order for equal sizes.
    work.sort_by_key(|(i, _, content)| (std::cmp::Reverse(content.len()), *i));
    let start = Instant::now();
    let origin = monotonic_clock();
    let built = in_parallel(&work, jobs, |(_, name, content)| {
        let at = monotonic_clock();
        let thread = pm_trace::thread_index().unwrap_or(0);
        let sink = Arc::new(BugFiles::new(std::env::temp_dir().join("pm-build"), name.clone()));
        // What a part lays flat is kept for that part alone: no part profits from the work of another.
        let regenerated = Flattening::with_own_shared(|| match read_part(content, &pm_font::NoFonts) {
            Ok(opened) => {
                let mut part = Part::restore(sink, opened.features, opened.rollback, opened.counters);
                part.regenerate(0).is_ok()
            }
            Err(_) => false,
        });
        Built {
            test: name.clone(),
            start: at.saturating_sub(origin),
            time: monotonic_clock().saturating_sub(at),
            thread,
            regenerated,
        }
    });
    let wall = start.elapsed().as_nanos() as u64;
    let mut parts: Vec<(usize, Built)> = work.iter().map(|(i, _, _)| *i).zip(built).collect();
    parts.sort_by_key(|(i, _)| *i);
    Ok(BuildReport {
        jobs,
        wall,
        parts: parts.into_iter().map(|(_, b)| b).collect(),
    })
}

/// The report as text: the wall time, the sum of the times of the parts, and the slowest `worst` parts.
pub fn build_report(report: &BuildReport, worst: usize) -> String {
    let ms = |ns: u64| ns as f64 / 1e6;
    let sum: u64 = report.parts.iter().map(|p| p.time).sum();
    let mut slowest: Vec<&Built> = report.parts.iter().collect();
    slowest.sort_by_key(|p| std::cmp::Reverse(p.time));
    let mut out = format!(
        "{} parts built on {} threads: wall {:.0} ms, sum of the parts {:.0} ms\n",
        report.parts.len(),
        report.jobs,
        ms(report.wall),
        ms(sum)
    );
    for p in slowest.iter().take(worst) {
        out.push_str(&format!("  {:9.1} ms {}\n", ms(p.time), p.test));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::repository_parts;

    #[test]
    fn parts_are_built_in_the_order_of_the_tests_on_any_number_of_threads() {
        let all = PartTest::discover(&repository_parts()).expect("the tests of the repository read");
        let tests: Vec<&PartTest> = [
            "extrude/blind/box",
            "fillet/one-edge-of-a-block",
            "extrude/blind/plate-with-hole",
        ]
        .iter()
        .map(|n| all.iter().find(|t| t.name == *n).expect("a test of the repository"))
        .collect();
        for jobs in [1, 3] {
            let report = build_parts(&tests, jobs).expect("the parts build");
            let names: Vec<&str> = report.parts.iter().map(|p| p.test.as_str()).collect();
            assert_eq!(
                names,
                [
                    "extrude/blind/box",
                    "fillet/one-edge-of-a-block",
                    "extrude/blind/plate-with-hole"
                ]
            );
            assert!(report.parts.iter().all(|p| p.regenerated && p.time > 0));
            assert!(build_report(&report, 2).contains("3 parts built"));
        }
    }

    #[test]
    fn a_part_that_cannot_be_read_is_named() {
        let all = PartTest::discover(&repository_parts()).expect("the tests of the repository read");
        let mut test = all[0].clone();
        test.source = PartSource::File(repository_parts().join("no-such-part.part.json"));
        let error = build_parts(&[&test], 1).expect_err("the part is missing");
        assert!(error.contains("cannot read the part"), "{error}");
    }
}
