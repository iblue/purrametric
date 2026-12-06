//! The time it takes to build the parts of a set of tests: read the file and regenerate every feature, on `jobs`
//! threads, parts side by side. The measure of the speed of the kernel on the parts of the repository, without the
//! checks and the tessellation that other commands add to a build.
//!
//! The parts are taken in the order of two estimates of their cost known before building, the number of their features
//! and the size of their file ([`build_order`]), so that a part that takes long does not start when the others are
//! nearly done: a part that starts last and runs alone is what ends the build late. The parts are the outer items of the
//! pool of the kernel; the parallel phases inside a part (the questions of the arrangement table, the checks) are tasks
//! of the same pool, so that threads that have no part left help the parts that are still running.
//! `RAYON_NUM_THREADS=1` runs all of it on one thread, which keeps a count of instructions
//! free of the threads of the pool looking for work.

use std::collections::BTreeMap;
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
    let start = Instant::now();
    let origin = monotonic_clock();
    let estimates: Vec<(usize, usize)> =
        in_parallel(&work, jobs, |(_, _, content)| (feature_count(content), content.len()));
    let mut taken: Vec<Option<(usize, String, String)>> = work.into_iter().map(Some).collect();
    let work: Vec<(usize, String, String)> = build_order(&estimates)
        .into_iter()
        .map(|i| taken[i].take().expect("every part is taken once"))
        .collect();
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

/// The order in which the parts are built, given for each part its number of features and the size of its file in
/// bytes: the indices of the parts, the part that is estimated to take longest first. A part counts as early as the
/// earlier of its two ranks, by features (more first, then the larger file) and by size (larger first): a part with
/// many features, or a large file, may take long, and a part that ranks last by both does not. The parts that rank
/// the same by the earlier go by the sum of their ranks, then in the order given.
///
/// Why two: the number of features ranks the parts by the work every feature adds; the size of the file, which holds
/// the names the features make and the sketches, ranks those with few features that make much (a chamfer of a part
/// with many faces). Neither says what one feature costs in a given geometry, so the order is an estimate.
///
/// # Cost
/// O(n log n) for n parts.
fn build_order(estimates: &[(usize, usize)]) -> Vec<usize> {
    let ranked = |key: &dyn Fn(usize) -> (std::cmp::Reverse<usize>, std::cmp::Reverse<usize>)| -> Vec<usize> {
        let mut order: Vec<usize> = (0..estimates.len()).collect();
        order.sort_by_key(|&i| (key(i), i));
        let mut rank = vec![0; order.len()];
        for (r, &i) in order.iter().enumerate() {
            rank[i] = r;
        }
        rank
    };
    let by_features = ranked(&|i| (std::cmp::Reverse(estimates[i].0), std::cmp::Reverse(estimates[i].1)));
    let by_size = ranked(&|i| (std::cmp::Reverse(estimates[i].1), std::cmp::Reverse(0)));
    let mut order: Vec<usize> = (0..estimates.len()).collect();
    order.sort_by_key(|&i| (by_features[i].min(by_size[i]), by_features[i] + by_size[i], i));
    order
}

/// The number of features in the text of a part file, 0 where it has none or is no part file: the estimate of the
/// cost of building the part, one of the two estimates the order of the builds goes by ([`build_order`]). Every feature is regenerated in turn, so a part with
/// more of them takes longer; what one feature costs it does not say, so it ranks the parts only roughly.
///
/// # Cost
/// One pass over the text, which skips every value but the list.
fn feature_count(content: &str) -> usize {
    #[derive(serde::Deserialize)]
    struct Features {
        features: Vec<serde::de::IgnoredAny>,
    }
    serde_json::from_str::<Features>(content).map_or(0, |file| file.features.len())
}

impl BuildReport {
    /// How long after the mean of the ends of the threads the last thread ended, in ns: the time in which the other
    /// threads had no part to build, the tail of the run. Where every thread ends with the run it is 0; a part that
    /// starts last and runs alone makes it as long as that part runs on.
    ///
    /// # Cost
    /// O(parts).
    pub fn tail(&self) -> u64 {
        let mut ends: BTreeMap<usize, u64> = BTreeMap::new();
        for part in &self.parts {
            let end = ends.entry(part.thread).or_default();
            *end = (*end).max(part.start + part.time);
        }
        let Some(last) = ends.values().copied().max() else {
            return 0;
        };
        let mean = ends.values().sum::<u64>() / ends.len() as u64;
        last - mean
    }
}

/// The report as text: the wall time, the sum of the times of the parts, the tail of the run ([`BuildReport::tail`]),
/// and the slowest `worst` parts.
pub fn build_report(report: &BuildReport, worst: usize) -> String {
    let ms = |ns: u64| ns as f64 / 1e6;
    let sum: u64 = report.parts.iter().map(|p| p.time).sum();
    let mut slowest: Vec<&Built> = report.parts.iter().collect();
    slowest.sort_by_key(|p| std::cmp::Reverse(p.time));
    let mut out = format!(
        "{} parts built on {} threads: wall {:.0} ms, sum of the parts {:.0} ms, tail {:.0} ms\n",
        report.parts.len(),
        report.jobs,
        ms(report.wall),
        ms(sum),
        ms(report.tail())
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
    fn the_features_of_a_part_file_are_counted_without_reading_the_part() {
        assert_eq!(feature_count(r#"{"format":"x","features":[{},{"a":[1,2]},3]}"#), 3);
        assert_eq!(feature_count(r#"{"features":[]}"#), 0);
        assert_eq!(feature_count(r#"{"names":[]}"#), 0);
        assert_eq!(feature_count("not a part file"), 0);
        let all = PartTest::discover(&repository_parts()).expect("the tests of the repository read");
        for test in all.iter().take(20) {
            let PartSource::File(path) = &test.source;
            let content = fs::read_to_string(path).expect("the part file reads");
            let opened = read_part(&content, &pm_font::NoFonts).expect("the part reads");
            assert_eq!(feature_count(&content), opened.features.len(), "{}", test.name);
        }
    }

    #[test]
    fn a_part_with_many_features_or_a_large_file_is_built_before_one_with_neither() {
        // (features, bytes): the second has most features, the third the largest file, the first and the fourth
        // neither; of the last two the one with more features is the earlier.
        let estimates = [(2, 1_000), (30, 2_000), (3, 90_000), (2, 900), (4, 1_000)];
        let order = build_order(&estimates);
        assert_eq!(order.len(), estimates.len());
        let position = |part: usize| {
            order
                .iter()
                .position(|&i| i == part)
                .expect("every part is in the order")
        };
        assert!(position(1) < 2 && position(2) < 2, "{order:?}");
        assert!(position(4) < position(0) && position(0) < position(3), "{order:?}");
        // Every part once, whatever the estimates; no parts, no order.
        let mut sorted = order.clone();
        sorted.sort_unstable();
        assert_eq!(sorted, [0, 1, 2, 3, 4]);
        assert!(build_order(&[]).is_empty());
        // Equal estimates keep the order given.
        assert_eq!(build_order(&[(5, 100), (5, 100), (5, 100)]), [0, 1, 2]);
    }

    #[test]
    fn the_parts_are_started_in_the_order_of_the_estimates() {
        let all = PartTest::discover(&repository_parts()).expect("the tests of the repository read");
        let tests: Vec<&PartTest> = all.iter().rev().take(12).collect();
        let estimates: Vec<(usize, usize)> = tests
            .iter()
            .map(|t| {
                let PartSource::File(path) = &t.source;
                let content = fs::read_to_string(path).expect("the part file reads");
                (feature_count(&content), content.len())
            })
            .collect();
        // One thread takes the parts in the order of the estimates: the starts say it.
        let report = build_parts(&tests, 1).expect("the parts build");
        let mut started: Vec<(u64, usize)> = report.parts.iter().map(|p| p.start).zip(0..).collect();
        started.sort_unstable();
        let started: Vec<usize> = started.into_iter().map(|(_, i)| i).collect();
        assert_eq!(started, build_order(&estimates));
    }

    #[test]
    fn the_tail_is_the_time_the_last_thread_ends_after_the_mean_of_the_ends() {
        let built = |thread, start, time| Built {
            test: String::new(),
            start,
            time,
            thread,
            regenerated: true,
        };
        let report = |parts| BuildReport {
            jobs: 2,
            wall: 0,
            parts,
        };
        // Both threads end together: no tail. Two parts on the first thread count by their last end.
        assert_eq!(
            report(vec![built(0, 0, 40), built(0, 40, 60), built(1, 0, 100)]).tail(),
            0
        );
        // One thread ends 60 after the other: 30 after the mean.
        assert_eq!(report(vec![built(0, 0, 40), built(1, 0, 100)]).tail(), 30);
        assert_eq!(report(Vec::new()).tail(), 0);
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
