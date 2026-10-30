//! The budgets of the tests: upper bounds of the work and the time a test may take, written in its file, so that the
//! performance cannot go back unnoticed. A test without a budget is judged by its snapshot alone.
//!
//! ```text
//! [budget]
//! surface_evaluations = 20000     # a counter by its identifier in snake case: at most so much over the whole test
//! newton_solves = 4000
//! [budget.time_ms]                # a part test: the time of a feature by the text of its name, in ms
//! "Fillet 1" = 30
//! ```
//!
//! A test of an intersection writes `time_ms = 12.0` directly under `[budget]`: it has one time, that of the
//! intersection.
//!
//! **Counters** are checked everywhere, deterministically: a counter above its bound fails the test with both numbers.
//! The bound holds for the sum over the features of a test (a part test) or for the intersection (a test of an
//! intersection).
//!
//! **Times** are measured everywhere but checked only on request ([`Timing::Checked`], the option `--perf` of the
//! command line), and only in a release build, where they mean something: in a debug build every time is reported as
//! not checked. A checked time is that of the run with the trace `Off`, the median of [`PERF_RUNS`] runs where the
//! test has a time budget. It fails the test if it lies more than [`PERF_TOLERANCE`] above its budget; a time below
//! [`PERF_MIN_TIME`] is not checked, because there the scatter of the system is as large as the time. Without the
//! request ([`Timing::Reported`]) each time is measured once and judged the same way, but a time above its budget is
//! only reported as such ([`TimeCheck::Over`]) and fails nothing.
//!
//! Deviation: the reference of a time is the budget of the test, not the time of a snapshot on a reference machine,
//! which does not exist yet; the budget is written for the machine the tests are developed on and holds there.
//! Rejected: keeping the time in the snapshot, which would change with every run on any other machine.
//!
//! Deviation: a time is a gate only on request, not in every run of the suite. The run before a commit is a gate that
//! must not depend on the load of the machine, and the machine the tests are developed on is not quiet: with a build
//! running beside them, tests of intersections with a budget of 10 ms, which take 5 to 9 ms, took more than 11.5 ms
//! and failed, four in one run and none in the next. The counters are the deterministic gate of every run; the time
//! is checked where the machine is kept quiet for it, as the reference machine would be, and reported elsewhere, as
//! the documentation reports the times of every machine but the reference machine with a warning only. Rejected: a
//! larger tolerance, which would let a regression pass on a quiet machine and still fail by chance on a busy one;
//! checking times only above a larger shortest time, which would leave the short intersections unchecked everywhere.

use std::cmp::Ordering;

use pm_numerics::compare_exact;
use pm_protocol::testing::{CounterBudget, FeatureCounters, FeatureTime, TestFailure, TimeCheck};
use pm_trace::Counter;

use crate::runner::failure;

/// The allowed excess of a time over its budget, relative: about three times the scatter of the median of
/// [`PERF_RUNS`] runs on a quiet machine, so that a test fails by a regression and not by chance.
pub const PERF_TOLERANCE: f64 = 0.15;

/// The shortest time that is checked against its budget, in ms. Below it the scatter by scheduling and caches is of the
/// order of the time itself; such a test is judged by its counters only.
pub const PERF_MIN_TIME: f64 = 10.0;

/// The number of runs whose median is the time of a test that has a time budget. Odd for a unique median; the median
/// of 5 is insensitive to two outliers.
pub const PERF_RUNS: usize = 5;

/// True in a release build, the only one whose times are checked against their budgets.
pub const RELEASE: bool = !cfg!(debug_assertions);

/// Whether a run checks the times of its tests against their budgets or only reports them (see the module).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Timing {
    /// Each time is measured once and judged against its budget; a time above it is reported as
    /// [`TimeCheck::Over`] and fails nothing. The default of a run, whose verdict must not depend on the load of the
    /// machine.
    Reported,
    /// Each time with a budget is the median of [`PERF_RUNS`] runs in a release build and fails the test above its
    /// budget ([`TimeCheck::Exceeded`]): the option `--perf`, for a machine kept quiet for the measurement.
    Checked,
}

/// The key of the times in a budget.
const TIME_KEY: &str = "time_ms";

/// The budget of a test.
///
/// Invariant: every counter appears at most once, every feature at most once; the bounds are not negative. Established
/// by [`Budget::read`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Budget {
    /// The upper bound of each counter named, over the whole test.
    pub counters: Vec<(Counter, u64)>,
    /// The upper bound of the time of each feature named (of a test of an intersection: its one entry), in ms.
    pub times: Vec<(String, f64)>,
}

impl Budget {
    /// The budget written as `table`. `single` names the one time of a test that has one (a test of an
    /// intersection), written as a number; without it the times are a table by the names of the features.
    ///
    /// # Errors
    /// A text for the developer for a key that names no counter, a bound that is no whole number not below 0, or times
    /// in the other form.
    pub fn read(table: &toml::Table, single: Option<&str>) -> Result<Budget, String> {
        let mut budget = Budget::default();
        for (key, value) in table {
            if key == TIME_KEY {
                let time = |name: &str, v: &toml::Value| {
                    let ms = v
                        .as_float()
                        .or_else(|| v.as_integer().map(|i| i as f64))
                        .ok_or_else(|| format!("the time budget of {name} is a number of ms, got {v}"))?;
                    // TOML writes nan, which is no bound.
                    let not_negative = !ms.is_nan()
                        && compare_exact(
                            ms,
                            0.0,
                            "a budget as its file writes it, checked against its rule: a budget of 0 ms is one",
                        ) != Ordering::Less;
                    if not_negative {
                        Ok((name.to_string(), ms))
                    } else {
                        Err(format!("the time budget of {name} is not negative, got {ms}"))
                    }
                };
                match (single, value) {
                    (Some(name), v) if !v.is_table() => budget.times.push(time(name, v)?),
                    (None, toml::Value::Table(features)) => {
                        for (name, v) in features {
                            budget.times.push(time(name, v)?);
                        }
                    }
                    _ => return Err(format!("{TIME_KEY} has the wrong form: {value}")),
                }
                continue;
            }
            let counter = Counter::ALL
                .into_iter()
                .find(|c| snake_case(c.name()) == *key)
                .ok_or_else(|| format!("{key} names no counter"))?;
            let bound = value
                .as_integer()
                .and_then(|n| u64::try_from(n).ok())
                .ok_or_else(|| format!("the budget of {key} is a whole number not below 0, got {value}"))?;
            budget.counters.push((counter, bound));
        }
        Ok(budget)
    }

    /// True if the budget bounds a time, so that the time is worth measuring [`PERF_RUNS`] times.
    pub fn has_time(&self) -> bool {
        !self.times.is_empty()
    }

    /// How often a test with this budget measures its time in a run with `timing`: [`PERF_RUNS`] times in a release
    /// build if the run checks times and the budget bounds a time, otherwise once.
    pub fn runs(&self, timing: Timing) -> usize {
        if RELEASE && timing == Timing::Checked && self.has_time() {
            PERF_RUNS
        } else {
            1
        }
    }

    /// The counters of the test against their bounds, in the order of the budget, with a failure for every counter
    /// above its bound. `counters` are those of the features of the test, summed per counter.
    ///
    /// # Cost
    /// O(bounds · features).
    pub fn check_counters(&self, counters: &[FeatureCounters]) -> (Vec<CounterBudget>, Vec<TestFailure>) {
        let (mut lines, mut failures) = (Vec::new(), Vec::new());
        for &(counter, budget) in &self.counters {
            let count: u64 = counters.iter().filter_map(|f| f.counters.get(counter.name())).sum();
            if count > budget {
                failures.push(failure(format!(
                    "{}: {count}, more than its budget of {budget}",
                    counter.name()
                )));
            }
            lines.push(CounterBudget {
                counter: counter.name().to_string(),
                count,
                budget,
            });
        }
        (lines, failures)
    }

    /// The times with their budgets and how they were judged. A time above its budget by more than
    /// [`PERF_TOLERANCE`] fails the test where `timing` checks times ([`TimeCheck::Exceeded`]) and is only reported
    /// otherwise ([`TimeCheck::Over`]); a time budget of a feature that did not run fails either way, because the name
    /// in the budget is wrong. `release` is false in a debug build, where no time is judged.
    ///
    /// # Cost
    /// O(times · budgets).
    pub fn check_times(
        &self,
        times: &[FeatureTime],
        release: bool,
        timing: Timing,
    ) -> (Vec<FeatureTime>, Vec<TestFailure>) {
        let mut failures = Vec::new();
        let over = |time: f64, ms: f64| {
            compare_exact(
                time,
                ms * (1.0 + PERF_TOLERANCE),
                "a time against its budget and the tolerance of the budget: the budget is the decision, a time at it \
                 meets it",
            ) == Ordering::Greater
        };
        let judged = times
            .iter()
            .map(|t| {
                let budget = self.times.iter().find(|(f, _)| *f == t.feature).map(|&(_, ms)| ms);
                let check = match budget {
                    None => TimeCheck::Unbudgeted,
                    Some(_) if !release => TimeCheck::Debug,
                    Some(_)
                        if compare_exact(
                            t.time,
                            PERF_MIN_TIME,
                            "a time against the shortest time that is checked: the bound is the decision, a time at \
                             it is checked",
                        ) == Ordering::Less =>
                    {
                        TimeCheck::Short
                    }
                    Some(ms) if over(t.time, ms) && timing == Timing::Reported => TimeCheck::Over,
                    Some(ms) if over(t.time, ms) => {
                        failures.push(failure(format!(
                            "{}: {:.1} ms, more than {} % above its budget of {ms} ms",
                            t.feature,
                            t.time,
                            PERF_TOLERANCE * 100.0
                        )));
                        TimeCheck::Exceeded
                    }
                    Some(_) => TimeCheck::Within,
                };
                FeatureTime {
                    budget,
                    check,
                    ..t.clone()
                }
            })
            .collect();
        for (feature, _) in &self.times {
            if !times.iter().any(|t| t.feature == *feature) {
                failures.push(failure(format!("{feature} has a time budget but did not run")));
            }
        }
        (judged, failures)
    }
}

/// The median of `values`, the middle one of an odd number and the mean of the two middle ones of an even number.
///
/// # Preconditions
/// `values` is not empty.
pub fn median(mut values: Vec<f64>) -> f64 {
    assert!(!values.is_empty(), "a median needs values");
    values.sort_by(|a, b| {
        compare_exact(
            *a,
            *b,
            "measured times sorted for their median, exactly: an order with a tolerance would not be transitive",
        )
    });
    let n = values.len();
    if n % 2 == 1 {
        values[n / 2]
    } else {
        (values[n / 2 - 1] + values[n / 2]) / 2.0
    }
}

/// The time of every feature of the first run as the median of its times over `runs`, in the order of the first run.
/// A feature missing from a run (which the check of determinism reports) counts with the runs that have it.
///
/// # Preconditions
/// `runs` is not empty.
pub fn median_times(runs: Vec<Vec<FeatureTime>>) -> Vec<FeatureTime> {
    assert!(!runs.is_empty(), "the median of the times needs a run");
    runs[0]
        .iter()
        .map(|first| {
            let all = runs
                .iter()
                .filter_map(|r| r.iter().find(|t| t.feature == first.feature))
                .map(|t| t.time)
                .collect();
            FeatureTime {
                time: median(all),
                ..first.clone()
            }
        })
        .collect()
}

/// The identifier `name` in camel case in snake case, as the budgets write the counters: `SurfaceEvaluations` →
/// `surface_evaluations`.
fn snake_case(name: &str) -> String {
    let mut out = String::with_capacity(name.len() + 4);
    for (i, c) in name.chars().enumerate() {
        if c.is_ascii_uppercase() && i > 0 {
            out.push('_');
        }
        out.push(c.to_ascii_lowercase());
    }
    out
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use super::*;

    fn table(text: &str) -> toml::Table {
        toml::from_str(text).expect("valid TOML")
    }

    fn time(feature: &str, ms: f64) -> FeatureTime {
        FeatureTime {
            feature: feature.to_string(),
            time: ms,
            budget: None,
            check: TimeCheck::Unbudgeted,
        }
    }

    #[test]
    fn a_budget_names_counters_in_snake_case_and_times_per_feature_or_once() {
        let part = Budget::read(
            &table("surface_evaluations = 2000\nnewton_solves = 10\n[time_ms]\n\"Fillet 1\" = 30\n"),
            None,
        )
        .expect("valid");
        assert_eq!(
            part.counters,
            vec![(Counter::NewtonSolves, 10), (Counter::SurfaceEvaluations, 2000)]
        );
        assert_eq!(part.times, vec![("Fillet 1".to_string(), 30.0)]);
        assert!(part.has_time());
        let single = Budget::read(&table("time_ms = 12.5\n"), Some("Intersect")).expect("valid");
        assert_eq!(single.times, vec![("Intersect".to_string(), 12.5)]);
        assert!(
            !Budget::read(&table("projections = 1\n"), None)
                .expect("valid")
                .has_time()
        );
        for bad in [
            "surface_evaluation = 1",
            "surface_evaluations = -1",
            "surface_evaluations = 1.5",
            "time_ms = 3",
        ] {
            assert!(Budget::read(&table(bad), None).is_err(), "{bad}");
        }
        assert!(Budget::read(&table("[time_ms]\nIntersect = 3\n"), Some("Intersect")).is_err());
        assert_eq!(snake_case("CurveSurfaceIntersections"), "curve_surface_intersections");
        for c in Counter::ALL {
            let budget = Budget::read(&table(&format!("{} = 1", snake_case(c.name()))), None).expect("valid");
            assert_eq!(budget.counters, vec![(c, 1)], "every counter can be bounded");
        }
    }

    #[test]
    fn a_counter_above_its_bound_over_all_features_fails_with_both_numbers() {
        let budget = Budget {
            counters: vec![(Counter::SurfaceEvaluations, 100), (Counter::Projections, 5)],
            times: Vec::new(),
        };
        let feature = |name: &str, n: u64| FeatureCounters {
            feature: name.to_string(),
            counters: BTreeMap::from([("SurfaceEvaluations".to_string(), n)]),
        };
        let (lines, failures) = budget.check_counters(&[feature("Extrude 1", 60), feature("Fillet 1", 50)]);
        assert_eq!(lines[0].count, 110);
        assert_eq!((lines[1].count, lines[1].budget), (0, 5));
        assert_eq!(failures.len(), 1);
        assert_eq!(
            failures[0].reason,
            "SurfaceEvaluations: 110, more than its budget of 100"
        );
        assert!(
            !failures[0].counter,
            "a budget is changed in the file of the test, not approved"
        );
        let (_, failures) = budget.check_counters(&[feature("Extrude 1", 100)]);
        assert!(failures.is_empty(), "the bound itself is within");
    }

    #[test]
    fn a_time_is_checked_only_on_request_in_a_release_build_above_the_shortest_time() {
        let budget = Budget {
            counters: Vec::new(),
            times: vec![("Fillet 1".to_string(), 30.0)],
        };
        let within = 30.0 * (1.0 + 0.9 * PERF_TOLERANCE);
        let over = 30.0 * (1.0 + 1.1 * PERF_TOLERANCE);
        let judge = |ms: f64, release: bool, timing: Timing| {
            let (times, failures) =
                budget.check_times(&[time("Extrude 1", 1.0), time("Fillet 1", ms)], release, timing);
            assert_eq!(times[0].check, TimeCheck::Unbudgeted);
            assert_eq!(times[1].budget, Some(30.0));
            (times[1].check, failures.len())
        };
        assert_eq!(judge(within, true, Timing::Checked), (TimeCheck::Within, 0));
        assert_eq!(judge(over, true, Timing::Checked), (TimeCheck::Exceeded, 1));
        assert_eq!(judge(over, false, Timing::Checked), (TimeCheck::Debug, 0));
        let short = Budget {
            counters: Vec::new(),
            times: vec![("Fillet 1".to_string(), 1.0)],
        };
        let (times, failures) = short.check_times(&[time("Fillet 1", 0.9 * PERF_MIN_TIME)], true, Timing::Checked);
        assert_eq!((times[0].check, failures.len()), (TimeCheck::Short, 0));
        let (_, failures) = budget.check_times(&[time("Extrude 1", 1.0)], true, Timing::Checked);
        assert_eq!(failures[0].reason, "Fillet 1 has a time budget but did not run");
    }

    #[test]
    fn a_time_only_reported_is_judged_alike_but_fails_nothing() {
        let budget = Budget {
            counters: Vec::new(),
            times: vec![("Intersect".to_string(), 10.0)],
        };
        let over = 10.0 * (1.0 + 1.1 * PERF_TOLERANCE);
        for (ms, release) in [(over, true), (over, false), (10.0, true), (0.9 * PERF_MIN_TIME, true)] {
            let measured = [time("Intersect", ms)];
            let (reported, failures) = budget.check_times(&measured, release, Timing::Reported);
            assert!(failures.is_empty(), "{ms} ms: {failures:?}");
            let (checked, _) = budget.check_times(&measured, release, Timing::Checked);
            // The same judgement as the check, except that a time above its budget is reported, not failed.
            let expected = match checked[0].check {
                TimeCheck::Exceeded => TimeCheck::Over,
                other => other,
            };
            assert_eq!(reported[0].check, expected, "{ms} ms");
        }
        let (times, _) = budget.check_times(&[time("Intersect", over)], true, Timing::Reported);
        assert_eq!(times[0].check, TimeCheck::Over);
        let (_, failures) = budget.check_times(&[time("Extrude 1", 1.0)], true, Timing::Reported);
        assert_eq!(
            failures[0].reason, "Intersect has a time budget but did not run",
            "a wrong name in the budget fails in every run"
        );
    }

    #[test]
    fn the_median_is_the_middle_value() {
        assert_eq!(median(vec![5.0, 1.0, 3.0]), 3.0);
        assert_eq!(median(vec![4.0, 1.0, 3.0, 2.0]), 2.5);
        assert_eq!(median(vec![7.0]), 7.0);
        let runs = vec![
            vec![time("Extrude 1", 1.0), time("Fillet 1", 30.0)],
            vec![time("Extrude 1", 9.0), time("Fillet 1", 20.0)],
            vec![time("Extrude 1", 2.0), time("Fillet 1", 25.0)],
        ];
        let median = median_times(runs);
        assert_eq!((median[0].time, median[1].time), (2.0, 25.0));
        assert_eq!(median[1].feature, "Fillet 1");
    }

    #[test]
    fn a_time_is_measured_several_times_only_where_it_is_checked() {
        let timed = Budget {
            counters: Vec::new(),
            times: vec![("Intersect".to_string(), 10.0)],
        };
        assert_eq!(timed.runs(Timing::Checked), if RELEASE { PERF_RUNS } else { 1 });
        assert_eq!(timed.runs(Timing::Reported), 1);
        assert_eq!(Budget::default().runs(Timing::Checked), 1);
    }
}
