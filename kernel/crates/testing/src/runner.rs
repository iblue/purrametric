//! The runner: builds the part of a test, checks what always holds (validity, that a feature turns around none of the
//! edges it keeps, and that the trace changes nothing) and what the test expects, forms the snapshot, compares it with
//! the approved one and approves changes.
//!
//! A test runs its part three times: with the trace at `Spans` (its counters are the result's), at `Off` (its times
//! are the result's, measured per feature) and at `Full` with the check of the index of names ([`Part::set_index_check`]:
//! every lookup of a face, an edge or a vertex is compared with relating the reference to every object of that kind, and
//! an object the index left out fails the feature as a bug). All three must give the same shape behind every feature:
//! the same bodies with every vertex within [`SHAPE_DISTANCE`] of its counterpart, because neither the trace nor the check
//! may influence a result. Times are not kept in the snapshot, which would change with every run: they are judged against
//! the budget of the test, checked only where the run asks for it ([`Timing::Checked`]), and reported (see
//! [`crate::Budget`]).
//!
//! A run over many tests spreads them over threads ([`TestRunner::with_jobs`]), a test on one thread from its start
//! to its end. The verdicts do not depend on it; the times do, so a run that checks times runs one test at a time.
//!
//! **What several parts begin with.** The parts of many tests begin with the same features (a part of a report, and what
//! was tried on it). A regeneration is a function of the features, so what a feature gives after the same features is
//! the same in each of them, at every level of the trace: in a run over many tests one of them compares its three runs
//! ([`Covered`]). Every other test runs the feature once, for its counters, and goes on from there without the trace
//! and with all of it. So every feature of every part, on every state it is applied to, runs at all three levels and is
//! compared behind it. A test that budgets a time runs all its features itself.
//!
//! **Everything is compared within a tolerance.** Counts, names and outcomes are exact; every measured figure may
//! deviate:
//!
//! | Figure | Tolerance |
//! |---|---|
//! | volume | [`VOLUME_TOLERANCE`] of it |
//! | area | [`AREA_TOLERANCE`] of it |
//! | centroid, corners of the box | [`PLACE_TOLERANCE`] of the diagonal of the box |
//! | a counter of a feature | [`COUNTER_TOLERANCE`] of it to either side, at least [`COUNTER_SLACK`] counts |
//! | two runs of one part | [`SHAPE_DISTANCE`] per vertex |

use std::cmp::{Ordering, Reverse};
use std::collections::BTreeMap;
use std::collections::btree_map::Entry;
use std::fs;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, PoisonError};

use pm_analysis::MeasureError;
use pm_analysis::prelude::*;
use pm_api::errors::{error_view, warning_view};
use pm_api::file::{OpenedPart, read_part, write_bug, write_feature};
use pm_api::names::NameTable;
use pm_api::{BugFile, BugId, BugSink, TraceLevel, TraceRecord, TraceSink, monotonic_clock};
use pm_errors::Bug;
use pm_features::{Feature, FeatureError, FeatureFailure, Part, State};
use pm_geometric_algorithms::Flattening;
use pm_naming::{Link, Name, NameBody, Token};
use pm_numerics::{MAX_LOCAL_TOL, MEASURE_ACCURACY, Transform, Vec3, compare_exact};
use pm_operations::OperationsWorld;
use pm_oriented_geometry::prelude::*;
use pm_protocol::testing::{
    BodySnapshot, FeatureCounters, FeatureTime, PartTestReport, PartTestResult, Snapshot, TestFailure, TestOutcome,
    TimeCheck, Verdict,
};
use pm_topology::{BodyId, BodyKind, BodyRef, EdgeRef, FaceId, World};
use pm_trace::Counter;
use serde::Serialize;
use serde::de::DeserializeOwned;

use crate::budget::{Budget, RELEASE, Timing, median_times};
use crate::calls::IntersectionCall;
use crate::certify::Certification;
use crate::directions::turned_edges;
use crate::fairness::most_curvature_swings;
use crate::intersection::IntersectionTest;
use crate::library::panic_text;
use crate::parallel::in_parallel;
use crate::phases::Phases;
use crate::test::{
    Expectation, PART_EXTENSION, PartSource, PartTest, TEST_EXTENSION, proposed_expectations, unmatched_filters,
};

/// The largest distance of two shapes that should be the same: each may deviate from the ideal shape by up to the
/// upper bound of the local tolerances, in opposite directions together twice that. What two runs of one part may
/// differ by, e.g. with and without the trace.
pub const SHAPE_DISTANCE: f64 = 2.0 * MAX_LOCAL_TOL;

/// The accuracy of the mass properties and the area of a test, relative to the box of the body: that of every
/// measurement of the kernel ([`MEASURE_ACCURACY`]), a volume to `MASS_TARGET` · L³, an area to `MASS_TARGET` · L², L
/// the diagonal of the box. Far below the tolerances the figures are compared with.
pub const MASS_TARGET: f64 = MEASURE_ACCURACY;

/// The allowed relative deviation of a volume: 1 %. A feature that goes wrong changes a volume by more; another fit,
/// another order of the work or another tolerance of an edge changes it by far less.
pub const VOLUME_TOLERANCE: f64 = 0.01;

/// The allowed relative deviation of an area: 1 %, as for a volume.
pub const AREA_TOLERANCE: f64 = 0.01;

/// The allowed distance of a centroid or of a corner of the box of a body from where it should lie, relative to the
/// diagonal of the box: 1 %, the share of the size of the body that its volume and its area may deviate by.
pub const PLACE_TOLERANCE: f64 = 0.01;

/// The allowed relative deviation of a counter of a feature from the snapshot, to either side: 60 %. Counters measure
/// work, and every change of an algorithm moves them a little; a deviation of this size is a change of the work to
/// look at, whether it grew or fell.
pub const COUNTER_TOLERANCE: f64 = 0.6;

/// The deviation of a counter that is allowed whatever its share: 20 counts. Of a counter of a few dozen a single
/// step more or less is a large share and no change of the work.
pub const COUNTER_SLACK: u64 = 20;

/// Nanoseconds per millisecond, for the times of the report. A unit conversion.
pub(crate) const NANOS_PER_MILLI: f64 = 1e6;

/// The name of the directory of reproduction files of the tests in the temporary directory of the system.
const BUG_DIRECTORY: &str = "purrametric-test-bugs";

/// The runner of the part tests of one directory of parts.
///
/// Invariant: `jobs` ≥ 1, and one where the times are checked ([`Timing::Checked`]): a time is the time of a test
/// that runs alone. Established by [`TestRunner::new`] and [`TestRunner::with_jobs`].
pub struct TestRunner {
    parts: PathBuf,
    bugs: PathBuf,
    timing: Timing,
    jobs: usize,
}

/// The records of the trace of one regeneration.
#[derive(Default)]
struct Records(Vec<TraceRecord>);

impl TraceSink for Records {
    fn write(&mut self, record: TraceRecord) {
        self.0.push(record);
    }
}

/// Writes the reproduction file of a bug of a test into the directory of reproduction files, named after the test.
pub struct BugFiles {
    directory: PathBuf,
    test: String,
    written: Mutex<Vec<PathBuf>>,
}

impl BugFiles {
    /// The sink of the bugs of the test (or part of the library) `test`, writing into `directory`.
    pub fn new(directory: PathBuf, test: String) -> BugFiles {
        BugFiles {
            directory,
            test,
            written: Mutex::new(Vec::new()),
        }
    }
}

impl BugSink for BugFiles {
    /// Writes the file; a refusal of the file system is noted in the place of the path, because the test goes on.
    fn write(&self, file: BugFile) -> BugId {
        let mut written = self.written.lock().unwrap_or_else(PoisonError::into_inner);
        let number = written.len() as u64;
        let path = self
            .directory
            .join(format!("{}-{number}.json", self.test.replace('/', "-")));
        let stored = fs::create_dir_all(&self.directory).and_then(|()| fs::write(&path, write_bug(&file)));
        written.push(match stored {
            Ok(()) => path,
            Err(error) => PathBuf::from(format!("(not written: {error})")),
        });
        BugId { number }
    }
}

/// One regeneration of a part.
struct Regenerated {
    part: Part,
    result: Result<(), FeatureFailure>,
    records: Vec<TraceRecord>,
}

/// A regeneration with the time of every feature it computed.
type Timed = (Regenerated, Vec<FeatureTime>);

impl TestRunner {
    /// A runner of the tests below `parts` that judges their times by `timing` and runs one test at a time;
    /// reproduction files of bugs go to the temporary directory of the system.
    pub fn new(parts: PathBuf, timing: Timing) -> TestRunner {
        TestRunner {
            parts,
            bugs: std::env::temp_dir().join(BUG_DIRECTORY),
            timing,
            jobs: 1,
        }
    }

    /// The same runner with `jobs` tests at a time, each on a thread of its own ([`crate::in_parallel`]); the runs
    /// over many tests take them ([`TestRunner::run_all`], [`TestRunner::run_intersections`],
    /// [`crate::step_round_trips`]). The verdicts are those of one test at a time. The times are not: tests that run
    /// beside each other share the processors and the memory of the machine.
    ///
    /// # Preconditions
    /// `jobs` ≥ 1; one for a runner that checks times ([`Timing::Checked`]).
    ///
    /// # Examples
    /// ```
    /// use pm_testing::{TestRunner, Timing, processors, repository_parts};
    ///
    /// let runner = TestRunner::new(repository_parts(), Timing::Reported).with_jobs(processors());
    /// assert_eq!(runner.jobs(), processors());
    /// ```
    pub fn with_jobs(self, jobs: usize) -> TestRunner {
        assert!(jobs >= 1, "a run has at least one job");
        assert!(
            jobs == 1 || self.timing == Timing::Reported,
            "a run that checks times runs one test at a time"
        );
        TestRunner { jobs, ..self }
    }

    /// How many tests the runner runs at a time.
    pub fn jobs(&self) -> usize {
        self.jobs
    }

    /// How the runner judges the times of its tests.
    pub fn timing(&self) -> Timing {
        self.timing
    }

    /// The directory of the parts.
    pub fn parts(&self) -> &Path {
        &self.parts
    }

    /// Runs every part test and every test of an intersection that matches `filters` (see [`PartTest::matches`]),
    /// [`TestRunner::jobs`] of them at a time; the results of each kind in the order of their names. A feature that
    /// several of the parts begin with is compared at the three levels of the trace by one of the tests (see the
    /// module), which reports its time; where the run checks times, by each. The dearest tests start first
    /// ([`TestRunner::dearest_first`]).
    pub fn run_all(
        &self,
        tests: &[PartTest],
        intersections: &[IntersectionTest],
        filters: &[String],
    ) -> PartTestReport {
        let matching: Vec<&PartTest> = tests.iter().filter(|t| t.matches(filters)).collect();
        // The time of a feature is that of the test it belongs to: a run that checks times computes it in each.
        let covered = match self.timing {
            Timing::Reported => Some(Covered::default()),
            Timing::Checked => None,
        };
        let order = self.dearest_first(&matching);
        let mut results = in_parallel(&order, self.jobs, |&k| {
            (k, self.run_among(matching[k], covered.as_ref()))
        });
        results.sort_by_key(|&(k, _)| k);
        PartTestReport {
            tests: results.into_iter().map(|(_, result)| result).collect(),
            intersections: self.run_intersections(intersections, filters),
        }
    }

    /// The places of `tests` in the order in which a run starts them: the dearest first, so that no long test is left to
    /// run alone at the end, when the other threads have nothing to do any more. How dear a test is its approved snapshot
    /// tells, by the evaluations of surfaces and curves its features count; a test without one may be as dear as any and
    /// comes before them. As dear ones in the order given.
    ///
    /// # Cost
    /// Reading the snapshot of every test.
    fn dearest_first(&self, tests: &[&PartTest]) -> Vec<usize> {
        let evaluations = |test: &PartTest| -> u64 {
            let Ok(Some(snapshot)) = approved::<Snapshot>(&test.snapshot_path(&self.parts)) else {
                return u64::MAX;
            };
            let counted = [Counter::SurfaceEvaluations, Counter::CurveEvaluations].map(Counter::name);
            snapshot
                .counters
                .iter()
                .flat_map(|feature| counted.iter().filter_map(|&name| feature.counters.get(name)))
                .sum()
        };
        let mut order: Vec<(Reverse<u64>, usize)> = tests
            .iter()
            .enumerate()
            .map(|(k, test)| (Reverse(evaluations(test)), k))
            .collect();
        order.sort_unstable();
        order.into_iter().map(|(_, k)| k).collect()
    }

    /// Builds the part of the test, checks validity, that the trace changes nothing, that the index of names offers every
    /// object a reference relates to, the expectations and the budget, forms the snapshot and compares it with the
    /// approved one.
    ///
    /// # Cost
    /// Three regenerations of the part (the one without a trace [`crate::PERF_RUNS`] times in a release build where
    /// the run checks times and the test has a time budget), the full check and the mass properties of every body.
    pub fn run(&self, test: &PartTest) -> PartTestResult {
        self.run_among(test, None)
    }

    /// [`TestRunner::run`] for one of the tests of a run, which take the features their parts begin with from `covered`.
    fn run_among(&self, test: &PartTest, covered: Option<&Covered>) -> PartTestResult {
        let PartSource::File(path) = &test.source;
        let failed = |reason: String| PartTestResult {
            test: test.name.clone(),
            description: test.description.clone(),
            verdict: Verdict::Failed,
            failures: vec![failure(reason)],
            changes: vec![],
            times: vec![],
            counter_budgets: vec![],
            snapshot: None,
        };
        let content = match fs::read_to_string(path) {
            Ok(content) => content,
            Err(error) => return failed(format!("cannot read {}: {error}", path.display())),
        };
        let read = || -> Result<Part, String> {
            let opened =
                read_part(&content, &pm_font::NoFonts).map_err(|r| format!("the part file is refused: {r:?}"))?;
            self.restored(test, opened)
        };
        let part = match read() {
            Ok(part) => part,
            Err(reason) => return failed(reason),
        };
        // A time that is budgeted is that of the test itself.
        let covered = covered.filter(|_| !test.budget.has_time());
        let taken = covered.map_or(0, |covered| covered.take(&part.features()[..part.rollback()]));
        let main = self.regenerate(part, 0, TraceLevel::Spans, false);
        // The runs without the trace and with all of it: from the start, or from the first feature no other test
        // compares. None where another test compares every feature that is computed, the one that fails among them.
        let ends = main
            .result
            .as_ref()
            .map_or_else(|failure| failure.feature + 1, |()| main.part.rollback());
        let compared = || -> Result<(Vec<Timed>, Option<Regenerated>), String> {
            if taken > 0 && taken >= ends {
                return Ok((Vec::new(), None));
            }
            let from_there = || read().map(|part| taking_over(part, &main.part, taken));
            let quiet = (0..test.budget.runs(self.timing))
                .map(|_| from_there().map(|part| self.regenerate_timed(part, taken)))
                .collect::<Result<_, _>>()?;
            let full = self.regenerate(from_there()?, taken, TraceLevel::Full, true);
            Ok((quiet, Some(full)))
        };
        let (quiet, full) = match compared() {
            Ok(runs) => runs,
            Err(reason) => return failed(reason),
        };
        let mut failures = Vec::new();
        let outcome = outcome(&main.result);
        if let TestOutcome::Bug { name, kind, .. } = &outcome {
            failures.push(failure(format!("{name} aborts with the bug {kind}")));
        }
        let state = main.part.current();
        let checked = "the trace at Full and the check of the index of names";
        let others = quiet
            .iter()
            .map(|(q, _)| ("the trace off", q))
            .chain(full.iter().map(|full| (checked, full)));
        for (how, other) in others {
            match self::outcome(&other.result) {
                TestOutcome::Bug { name, kind, .. } if !matches!(outcome, TestOutcome::Bug { .. }) => {
                    failures.push(failure(format!("{name} aborts with the bug {kind} with {how}")));
                }
                found if found != outcome => failures.push(failure(format!("the outcome is another with {how}"))),
                _ => {
                    if let Some(at) = first_apart(&main.part, &other.part, taken) {
                        let name = main.part.features()[at].name().to_text();
                        failures.push(failure(format!("the bodies behind {name} are others with {how}")));
                    }
                }
            }
        }
        let (bodies, invalid) = checked_bodies(state);
        failures.extend(invalid);
        failures.extend(turned(&main.part));
        failures.extend(expectations(&test.expectations, &outcome, &bodies));
        failures.extend(unsaid(&test.expectations, &warnings_said(&main.part)));
        failures.extend(swinging(&test.expectations, state));
        let snapshot = Snapshot {
            test: test.name.clone(),
            outcome,
            bodies,
            counters: main.records.iter().map(counters).collect(),
        };
        let (times, time_failures) = test.budget.check_times(
            &median_times(quiet.into_iter().map(|(_, t)| t).collect()),
            RELEASE,
            self.timing,
        );
        let (counter_budgets, budget_failures) = test.budget.check_counters(&snapshot.counters);
        failures.extend(time_failures);
        failures.extend(budget_failures);
        let approved = match approved(&test.snapshot_path(&self.parts)) {
            Ok(approved) => approved,
            Err(reason) => {
                failures.push(failure(reason));
                None
            }
        };
        let (changes, counter_failures) = compare(&snapshot, approved.as_ref());
        failures.extend(counter_failures);
        PartTestResult {
            test: test.name.clone(),
            description: test.description.clone(),
            verdict: verdict(&failures, &changes),
            failures,
            changes,
            times,
            counter_budgets,
            snapshot: Some(snapshot),
        }
    }

    /// Creates the test `name` from a part file: writes the part and the expectations proposed from its result (see
    /// [`proposed_expectations`]) with `description`, and returns the result of the new test, which is changed
    /// (`new`) until it is approved.
    ///
    /// # Errors
    /// A text for the developer if the name is not valid (see [`PartTest::is_valid_name`]), the test exists, the part
    /// is refused or aborts with a bug, or a file cannot be written. Nothing is left behind then.
    pub fn create(&self, name: &str, description: &str, content: &str) -> Result<PartTestResult, String> {
        if !PartTest::is_valid_name(name) {
            return Err(format!(
                "{name} is no name of a test: a directory and a name, of lower-case letters, digits and -"
            ));
        }
        let base = self.parts.join(name).to_string_lossy().into_owned();
        let (part, expectations) = (
            PathBuf::from(format!("{base}{PART_EXTENSION}")),
            PathBuf::from(format!("{base}{TEST_EXTENSION}")),
        );
        if part.exists() || expectations.exists() {
            return Err(format!("the test {name} exists"));
        }
        read_part(content, &pm_font::NoFonts).map_err(|refusal| format!("the part file is refused: {refusal:?}"))?;
        let draft = PartTest {
            name: name.to_string(),
            description: description.to_string(),
            source: PartSource::File(part.clone()),
            expectations: vec![],
            budget: Budget::default(),
        };
        let io = |e: std::io::Error| format!("cannot write the test {name}: {e}");
        if let Some(directory) = part.parent() {
            fs::create_dir_all(directory).map_err(io)?;
        }
        fs::write(&part, content).map_err(io)?;
        let proposal = self
            .run(&draft)
            .snapshot
            .ok_or_else(|| format!("the part of {name} cannot be read"))
            .and_then(|snapshot| proposed_expectations(description, &snapshot))
            .and_then(|text| fs::write(&expectations, text).map_err(io));
        if let Err(reason) = proposal {
            // Nothing stays behind of a test that could not be created; a part that was just written can go.
            let _ = fs::remove_file(&part);
            return Err(reason);
        }
        let test = PartTest::discover(&self.parts)
            .map_err(|e| format!("cannot read the tests: {e:?}"))?
            .into_iter()
            .find(|t| t.name == name)
            .ok_or_else(|| format!("the test {name} was written but is not found"))?;
        Ok(self.run(&test))
    }

    /// Writes the snapshot of every result of the report, of both kinds, that changed and passed every check, and with
    /// `named` (the tests were named one by one) also of every result that failed only by counters above their
    /// tolerance: more work that its author approves as intended. A budget is never approved; it is changed in the
    /// file of the test. Otherwise a failed result is never
    /// approved: if a hard expectation is wrong, the test is changed, not the snapshot. Returns the number written.
    ///
    /// # Errors
    /// The error of the file system for the first snapshot that cannot be written.
    pub fn approve(&self, report: &PartTestReport, named: bool) -> std::io::Result<usize> {
        let mut written = 0;
        for r in &report.tests {
            written += self.keep(&r.test, r.verdict, &r.failures, r.snapshot.as_ref(), named)?;
        }
        for r in &report.intersections {
            written += self.keep(&r.test, r.verdict, &r.failures, r.snapshot.as_ref(), named)?;
        }
        Ok(written)
    }

    /// Writes the snapshot of the test `test` if [`TestRunner::approve`] approves it; returns 1 if written, 0 if not.
    ///
    /// # Errors
    /// The error of the file system.
    fn keep(
        &self,
        test: &str,
        verdict: Verdict,
        failures: &[TestFailure],
        snapshot: Option<&impl Serialize>,
        named: bool,
    ) -> std::io::Result<usize> {
        let approvable = match verdict {
            Verdict::Changed => true,
            Verdict::Failed => named && failures.iter().all(|f| f.counter),
            Verdict::Unchanged => false,
        };
        let (true, Some(snapshot)) = (approvable, snapshot) else {
            return Ok(0);
        };
        let path = self.parts.join(format!("{test}{}", crate::test::SNAPSHOT_EXTENSION));
        let text = serde_json::to_string_pretty(snapshot).expect("a snapshot serializes");
        fs::write(path, format!("{text}\n"))?;
        Ok(1)
    }

    /// Regenerates the part of `test` once per radius of `radii` with the radius of every set of its fillet `fillet`
    /// (its name as text, e.g. `Fillet 4`) replaced by it, and checks each result for what always holds (validity,
    /// see [`TestRunner::run`]): the sweep of a parameter, which shows that a feature builds over a range and how its
    /// result follows the parameter there. Neither expectations nor snapshots: the test that sweeps judges the
    /// figures.
    ///
    /// # Errors
    /// A text for the developer if the part cannot be read or is refused, or has no fillet named `fillet`.
    ///
    /// # Cost
    /// One regeneration of the features before the fillet; per radius one of the fillet and the features behind it, the
    /// full check and the mass properties of every body.
    pub fn sweep_fillet(&self, test: &PartTest, fillet: &str, radii: &[f64]) -> Result<Vec<SweepPoint>, String> {
        let PartSource::File(path) = &test.source;
        let content = fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let read = || {
            read_part(&content, &pm_font::NoFonts).map_err(|refusal| format!("the part file is refused: {refusal:?}"))
        };
        let at = read()?
            .features
            .iter()
            .position(|f| matches!(f, Feature::Fillet(_)) && f.name().to_text() == fillet)
            .ok_or_else(|| format!("{} has no fillet {fillet}", test.name))?;
        let common = self.computed_before(test, read()?, at)?;
        let mut points = Vec::with_capacity(radii.len());
        for &radius in radii {
            let mut opened = read()?;
            let old = &opened.features[at];
            let Feature::Fillet(f) = old else {
                unreachable!("the feature at {at} is the fillet found in the same file");
            };
            opened.features[at] = Feature::Fillet(f.with_size(radius));
            points.push(self.swept(test, opened, radius, (&common, at))?);
        }
        Ok(points)
    }

    /// Regenerates the part of `test` once per value of `values` with its file edited by `edit` (the file as JSON, and
    /// the value), and checks each result for what always holds (validity, see [`TestRunner::run`]): the sweep of any
    /// parameter the file holds, e.g. the distance of an offset in a sketch or the points of a sketch moved by an
    /// amount. Neither expectations nor snapshots: the test that sweeps judges the figures.
    ///
    /// # Errors
    /// A text for the developer if the part cannot be read or is no JSON, or if the reader refuses the file as `edit`
    /// left it.
    ///
    /// # Cost
    /// One regeneration of the features before the first that `edit` changes at any value; per value a copy of the file as
    /// JSON and its reading, one regeneration of the features from there on, the full check and the mass properties of
    /// every body.
    pub fn sweep_file(
        &self,
        test: &PartTest,
        values: &[f64],
        edit: impl Fn(&mut serde_json::Value, f64),
    ) -> Result<Vec<SweepPoint>, String> {
        let PartSource::File(path) = &test.source;
        let content = fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let file: serde_json::Value =
            serde_json::from_str(&content).map_err(|e| format!("{} is no JSON: {e}", path.display()))?;
        let edited: Vec<serde_json::Value> = values
            .iter()
            .map(|&value| {
                let mut edited = file.clone();
                edit(&mut edited, value);
                edited
            })
            .collect();
        let read = |file: &serde_json::Value, value: f64| {
            read_part(&file.to_string(), &pm_font::NoFonts)
                .map_err(|refusal| format!("the part file edited for {value} is refused: {refusal:?}"))
        };
        let (Some(first), Some(&value)) = (edited.first(), values.first()) else {
            return Ok(Vec::new());
        };
        let same = edited
            .iter()
            .map(|other| features_alike(first, other))
            .min()
            .unwrap_or_default();
        let common = self.computed_before(test, read(first, value)?, same)?;
        edited
            .iter()
            .zip(values)
            .map(|(file, &value)| self.swept(test, read(file, value)?, value, (&common, same)))
            .collect()
    }

    /// The part `opened` with its features before `at` computed, with the trace off, and nothing behind them: what the
    /// parts of a sweep have in common, whose first `at` features are the same. A feature before `at` that fails leaves
    /// the part computed up to it.
    ///
    /// # Errors
    /// A text for the developer if the variables of the file do not apply ([`TestRunner::restored`]).
    fn computed_before(&self, test: &PartTest, opened: OpenedPart, at: usize) -> Result<Part, String> {
        let mut part = self.restored(test, opened)?;
        part.set_rollback(at.min(part.rollback()));
        // A failure is that of every part of the sweep, and each finds it again where the computed features end.
        let _ = part.regenerate(0);
        Ok(part)
    }

    /// One point of a sweep: the part `opened`, the part of `test` with the parameter at `value`, regenerated with the
    /// trace off, its bodies checked for what always holds. Its first features, as many as the second of `common` says,
    /// are those of the first ([`TestRunner::computed_before`]) and are taken from there as they were computed, as an
    /// edit in the application takes the features before the one it changes; regenerating them gives the same again.
    ///
    /// # Errors
    /// A text for the developer if the variables of the file do not apply ([`TestRunner::restored`]).
    fn swept(
        &self,
        test: &PartTest,
        opened: OpenedPart,
        value: f64,
        common: (&Part, usize),
    ) -> Result<SweepPoint, String> {
        let mut part = taking_over(self.restored(test, opened)?, common.0, common.1);
        let result = part.first_uncomputed().map_or(Ok(()), |from| part.regenerate(from));
        let (bodies, failures) = checked_bodies(part.current());
        Ok(SweepPoint {
            value,
            outcome: outcome(&result),
            bodies,
            failures,
        })
    }

    /// Regenerates `part` from its feature `from` on with the trace off, one feature at a time by moving the rollback
    /// marker behind it, and returns it with the time of every feature computed, in the order of the part; a
    /// suppressed feature, which computes nothing and has no recording at the other levels, has no time.
    ///
    /// # Preconditions
    /// The feature before `from` is computed.
    ///
    /// # Cost
    /// One regeneration of the features from `from` on, two readings of the clock per feature.
    fn regenerate_timed(&self, part: Part, from: usize) -> Timed {
        // What a part lays flat is kept for that part alone: its counters and times are its own work, whatever other
        // tests ran before it in the process.
        Flattening::with_own_shared(|| regenerate_timed_alone(part, from))
    }

    /// The part of `opened`, nothing computed, writing the reproduction files of its bugs among those of `test`.
    ///
    /// # Errors
    /// A text for the developer if the variables of the file do not apply ([`Part::restore`]).
    fn restored(&self, test: &PartTest, opened: OpenedPart) -> Result<Part, String> {
        let sink = Arc::new(BugFiles::new(self.bugs.clone(), test.name.clone()));
        Part::restore(
            sink,
            opened.features,
            opened.rollback,
            opened.counters,
            opened.variables,
        )
        .map_err(|refusal| format!("the variables of the part file do not apply: {refusal:?}"))
    }

    /// Regenerates the part of `test` once with the trace at [`TraceLevel::Calls`] on the monotonic clock, and
    /// returns every call of an intersection in it with its time and counters (see [`crate::IntersectionCall`]), in
    /// the order of the features. Neither expectations nor snapshots are checked: the run of the test does that.
    ///
    /// # Errors
    /// A text for the developer if the part file cannot be read or is refused.
    ///
    /// # Cost
    /// One regeneration of the part at the cost of the trace at `Calls`: two readings of the clock per call of an
    /// intersection and one addition per count; the recording holds two entries per call until it is read.
    pub fn calls(&self, test: &PartTest) -> Result<Vec<IntersectionCall>, String> {
        let regenerated = self.regenerate_measured(test, TraceLevel::Calls)?;
        Ok(regenerated
            .records
            .iter()
            .flat_map(|record| IntersectionCall::of(&test.name, record))
            .collect())
    }

    /// Regenerates the part of `test` once with the trace at [`TraceLevel::Spans`] on the monotonic clock, and returns
    /// the phases of every feature computed in it (see [`crate::Phases`]) with the name of the feature, in the order of
    /// the features; a suppressed feature has no recording and no phases. Neither expectations nor snapshots are
    /// checked: the run of the test does that.
    ///
    /// # Errors
    /// A text for the developer if the part file cannot be read or is refused.
    ///
    /// # Cost
    /// One regeneration of the part at the cost of the trace at `Spans`: two readings of the clock per span and one
    /// addition per count; the recording of a feature holds two entries per span until it is read.
    pub fn phases(&self, test: &PartTest) -> Result<Vec<(String, Phases)>, String> {
        let regenerated = self.regenerate_measured(test, TraceLevel::Spans)?;
        Ok(regenerated
            .records
            .iter()
            .map(|record| (record.feature.clone(), Phases::of(record)))
            .collect())
    }

    /// Regenerates the part of `test` once without a trace and returns it, for a test that looks at its geometry (its
    /// states through [`Part::state_before`], the current one through [`Part::current`]). Neither expectations nor
    /// snapshots are checked: the run of the test does that.
    ///
    /// # Errors
    /// A text for the developer if the part file cannot be read or is refused.
    ///
    /// # Cost
    /// One regeneration of the part.
    pub fn regenerated(&self, test: &PartTest) -> Result<Part, String> {
        Ok(self.regenerate_measured(test, TraceLevel::Off)?.part)
    }

    /// The part of `test` for a sweep that looks at the Bodies of the parts that build ([`TestRunner::regenerated`]);
    /// none if a feature of it fails.
    ///
    /// # Errors
    /// A text for the developer if the part file cannot be read or is refused, or if the kernel meets a bug, which
    /// ends the part and not the sweep.
    ///
    /// # Cost
    /// One regeneration of the part.
    pub fn built(&self, test: &PartTest) -> Result<Option<Part>, String> {
        match catch_unwind(AssertUnwindSafe(|| self.regenerated(test))) {
            Ok(part) => part.map(|part| part.first_uncomputed().is_none().then_some(part)),
            Err(panic) => Err(format!("not built: {}", panic_text(&*panic))),
        }
    }

    /// `judge` of every part test whose name `filters` match (all without filters), each with its name, in the order of
    /// the names.
    ///
    /// # Errors
    /// A text for the developer if the tests cannot be read or a filter matches no test.
    ///
    /// # Cost
    /// One `judge` per test, [`TestRunner::jobs`] of them at a time.
    pub fn over_part_tests<R: Send>(
        &self,
        filters: &[String],
        judge: impl Fn(&PartTest) -> R + Sync,
    ) -> Result<Vec<(String, R)>, String> {
        let tests = PartTest::discover(self.parts()).map_err(|e| format!("the tests cannot be read: {e:?}"))?;
        let unmatched = unmatched_filters(filters, tests.iter().map(|t| t.name.as_str()));
        if !unmatched.is_empty() {
            return Err(format!("no test matches {unmatched:?}"));
        }
        let matching: Vec<&PartTest> = tests.iter().filter(|t| t.matches(filters)).collect();
        Ok(in_parallel(&matching, self.jobs(), |test| {
            (test.name.clone(), judge(test))
        }))
    }

    /// The proof of the data of the curves of intersections in the part of `test` (test case N2, see
    /// [`crate::certify`]): every edge of its bodies whose curve and lanes are data of a traced branch.
    ///
    /// # Errors
    /// A text for the developer if the part file cannot be read or is refused.
    ///
    /// # Cost
    /// One regeneration of the part and [`Certification::add_curve`] per lane of such an edge.
    pub fn certify(&self, test: &PartTest) -> Result<Certification, String> {
        Ok(Certification::of_state(self.regenerated(test)?.current()))
    }

    /// The proof of the data of the branches of the test of an intersection `test` (test case N2, see
    /// [`crate::certify`]).
    ///
    /// # Errors
    /// A text for the developer if the sheets cannot be built or the intersection aborts.
    pub fn certify_intersection(&self, test: &IntersectionTest) -> Result<Certification, String> {
        crate::intersection::certification(test)
    }

    /// Reads the part of `test` and regenerates it once with the trace at `level` on the monotonic clock.
    fn regenerate_measured(&self, test: &PartTest, level: TraceLevel) -> Result<Regenerated, String> {
        let PartSource::File(path) = &test.source;
        let content = fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let opened = read_part(&content, &pm_font::NoFonts)
            .map_err(|refusal| format!("the part file is refused: {refusal:?}"))?;
        Ok(self.regenerate(self.restored(test, opened)?, 0, level, false))
    }

    /// Regenerates `part` from its feature `from` on with the trace at `level` on the monotonic clock and, where
    /// `checks_index`, the check of the index of names ([`Part::set_index_check`]), which changes neither the models nor
    /// the counters. What the part lays flat is kept for that part alone ([`Flattening::with_own_shared`]): its counters
    /// are its own work, whatever other tests ran before it in the process.
    ///
    /// # Preconditions
    /// The feature before `from` is computed.
    fn regenerate(&self, part: Part, from: usize, level: TraceLevel, checks_index: bool) -> Regenerated {
        Flattening::with_own_shared(|| regenerate_alone(part, from, level, checks_index))
    }
}

/// [`TestRunner::regenerate`] with the flattenings of the calling thread as they are.
fn regenerate_alone(mut part: Part, from: usize, level: TraceLevel, checks_index: bool) -> Regenerated {
    if checks_index {
        part.set_index_check(from, true);
    }
    let records = Arc::new(Mutex::new(Records::default()));
    part.set_trace(level, Some(records.clone()), monotonic_clock);
    let result = part.regenerate(from);
    part.set_trace(TraceLevel::Off, None, monotonic_clock);
    let records = std::mem::take(&mut records.lock().unwrap_or_else(PoisonError::into_inner).0);
    Regenerated { part, result, records }
}

/// [`TestRunner::regenerate_timed`] with the flattenings of the calling thread as they are.
fn regenerate_timed_alone(mut part: Part, from: usize) -> Timed {
    let rollback = part.rollback();
    let (mut times, mut result) = (Vec::new(), Ok(()));
    for at in from..rollback {
        part.set_rollback(at + 1);
        let start = monotonic_clock();
        result = part.regenerate(at);
        let nanos = monotonic_clock().saturating_sub(start);
        let feature = &part.features()[at];
        if !feature.is_suppressed() {
            times.push(FeatureTime {
                feature: feature.name().to_text(),
                time: nanos as f64 / NANOS_PER_MILLI,
                budget: None,
                check: TimeCheck::Unbudgeted,
            });
        }
        if result.is_err() {
            break;
        }
    }
    let regenerated = Regenerated {
        part,
        result,
        records: Vec::new(),
    };
    (regenerated, times)
}

/// The part `part` with what `computed` has computed of its first `same` features, as an edit in the application takes
/// the features before the one it changes; regenerating them gives the same again. The part as it is where `same` is 0.
///
/// # Preconditions
/// The first `same` features of both are the same.
///
/// # Cost
/// O(features): the states are shared.
fn taking_over(part: Part, computed: &Part, same: usize) -> Part {
    if same == 0 {
        return part;
    }
    let mut taken = computed.clone();
    for at in (same..taken.features().len()).rev() {
        taken.remove(at);
    }
    for feature in &part.features()[same..] {
        taken.set_rollback(taken.features().len());
        taken.insert(feature.clone());
    }
    taken.set_rollback(part.rollback());
    taken
}

/// The features the parts of one run begin with, each after the features before it: one of the tests whose parts have
/// it compares it at the levels of the trace (see the module).
///
/// Invariant: `places` is a tree of lists of features. An entry leads from the place of the features before a feature
/// (0 where there are none) by the text of the feature ([`write_feature`]), which is the same for the same feature of
/// any part, to the place of the list with it. Established by [`Covered::take`].
///
/// # Cost
/// The text of every feature of the parts, each once per place: about the size of their files.
#[derive(Default)]
struct Covered {
    places: Mutex<BTreeMap<(usize, String), usize>>,
}

impl Covered {
    /// How many of `features`, from the first on, a test has taken before; the caller takes the others, and compares
    /// them.
    ///
    /// # Cost
    /// The text of every feature, and a lookup each.
    fn take(&self, features: &[Feature]) -> usize {
        let texts: Vec<String> = features.iter().map(write_feature).collect();
        let mut places = self.places.lock().unwrap_or_else(PoisonError::into_inner);
        let (mut place, mut taken) = (0, 0);
        for text in texts {
            let next = places.len() + 1;
            place = match places.entry((place, text)) {
                Entry::Occupied(known) => {
                    taken += 1;
                    *known.get()
                }
                Entry::Vacant(new) => *new.insert(next),
            };
        }
        taken
    }
}

/// How many features at the start of the part files `a` and `b`, as JSON, are the same and mean the same in both: none
/// where the files differ in anything a feature may refer to, as the names, the groups of a selection and the variables;
/// the marker and the looks are nothing a feature refers to.
fn features_alike(a: &serde_json::Value, b: &serde_json::Value) -> usize {
    /// The keys of a part file besides those a feature may refer to.
    const APART: [&str; 3] = ["features", "rollback", "appearance"];
    let (Some(a), Some(b)) = (a.as_object(), b.as_object()) else {
        return 0;
    };
    let referred = |(key, _): &(&String, &serde_json::Value)| !APART.contains(&key.as_str());
    let lists = [a, b].map(|file| file.get("features").and_then(serde_json::Value::as_array));
    match lists {
        [Some(x), Some(y)] if a.iter().filter(referred).eq(b.iter().filter(referred)) => {
            x.iter().zip(y).take_while(|(x, y)| x == y).count()
        }
        _ => 0,
    }
}

/// A failure per computed feature of `part` that turned Edges around which it keeps ([`turned_edges`]), with their
/// number and the first of them.
///
/// # Cost
/// That of [`turned_edges`] per feature that changed the bodies.
fn turned(part: &Part) -> Vec<TestFailure> {
    let computed = part.first_uncomputed().unwrap_or(part.rollback());
    (0..computed)
        .filter_map(|at| {
            let (before, after) = (part.state_before(at)?, part.state_before(at + 1)?);
            if before.world().same_version(after.world()) {
                return None;
            }
            let [old, new] = [before, after].map(|state| {
                let bodies = state.bodies().iter().map(|&b| state.world().body(b));
                bodies.flat_map(BodyRef::edges)
            });
            let found = turned_edges(old, new);
            let first = found.first()?;
            Some(failure(format!(
                "{} turns around {} of the Edges it keeps, first {}",
                part.features()[at].name().to_text(),
                found.len(),
                first.to_text()
            )))
        })
        .collect()
}

/// One result of a sweep (see [`TestRunner::sweep_fillet`] and [`TestRunner::sweep_file`]).
#[derive(Clone, Debug)]
pub struct SweepPoint {
    /// The value of the parameter.
    pub value: f64,
    /// How the regeneration ended.
    pub outcome: TestOutcome,
    /// The figures of every body of the result, also where a feature failed (the state before it).
    pub bodies: Vec<BodySnapshot>,
    /// What always holds and does not (see [`checked_bodies`]).
    pub failures: Vec<TestFailure>,
}

/// The figures of every body of `state` with the failures of what always holds for them: the full check, no face that
/// folds its surface, no slit left, no two faces side by side on one surface (except across the edges of a Split Line),
/// and mass properties and area that converge. The checks run after the features, outside their boundary, so that a
/// body on which one of them aborts is caught here: it is one failed test among the others, not the end of the run.
fn checked_bodies(state: &State) -> (Vec<BodySnapshot>, Vec<TestFailure>) {
    let (mut bodies, mut failures) = (Vec::new(), Vec::new());
    for &b in state.bodies() {
        let body = state.world().body(b);
        match Bug::guard(|| checked_body(state, b)) {
            Ok((figures, found)) => {
                bodies.extend(figures);
                failures.extend(found);
            }
            Err(payload) => {
                let place = payload.detail.lines().next().unwrap_or_default();
                failures.push(failure(format!(
                    "{}: checking it aborts with the bug {}: {place}",
                    body.name().to_text(),
                    payload.kind.name()
                )));
            }
        }
    }
    (bodies, failures)
}

/// The figures of the body `b` of `state`, if it can be measured, with the failures of what always holds for it (see
/// [`checked_bodies`]).
fn checked_body(state: &State, b: BodyId) -> (Option<BodySnapshot>, Vec<TestFailure>) {
    let world = state.world();
    let body = world.body(b);
    let mut failures = Vec::new();
    for error in world.deep_check(Some(b)).into_iter().chain(world.fold_check(Some(b))) {
        failures.push(failure(format!("{}: {error:?}", body.name().to_text())));
    }
    for edge in body.edges().filter(|e| e.is_slit()) {
        failures.push(failure(format!(
            "{}: the slit {:?} remains in the result",
            body.name().to_text(),
            edge.id()
        )));
    }
    for [a, b] in side_by_side_on_one_surface(world, body) {
        failures.push(failure(format!(
            "{}: the faces {a:?} and {b:?} lie side by side on one surface",
            body.name().to_text()
        )));
    }
    match figures(body) {
        Ok(figures) => (Some(figures), failures),
        Err(f) => {
            failures.push(f);
            (None, failures)
        }
    }
}

/// The pairs of different faces of the body across one of its edges that merging after a boolean would have made one
/// ([`OperationsWorld::merges_faces`]), each once, in the order of their IDs. An edge that a Split Line made is none of
/// them, nor is one between the images of the pieces it made: the feature splits faces on purpose and leaves the pieces
/// side by side on one surface, and what is made from them later stays as divided.
fn side_by_side_on_one_surface(world: &World, body: BodyRef<'_>) -> Vec<[FaceId; 2]> {
    let mut pairs: Vec<[FaceId; 2]> = body
        .edges()
        .filter(|e| !is_split_line(*e))
        .filter_map(|e| {
            let mut faces = e.faces();
            let (a, b) = (faces.next()?, faces.next()?);
            (a.id() != b.id() && !are_split_apart(a.name(), b.name()) && world.merges_faces(a.id(), b.id())).then(
                || {
                    let (a, b) = (a.id().min(b.id()), a.id().max(b.id()));
                    [a, b]
                },
            )
        })
        .collect();
    pairs.sort_unstable();
    pairs.dedup();
    pairs
}

/// True if a Split Line made the edge: its name, without the links later features gave it, is created in the role
/// `SplitLine`, after the curve of the Surface Sketch that cut the face or after the face cut along a line of its
/// surface.
fn is_split_line(edge: EdgeRef<'_>) -> bool {
    edge.name().is_some_and(|name| {
        matches!(
            name.stem().body(),
            NameBody::Created {
                role: Token::SplitLine,
                ..
            }
        )
    })
}

/// True if a Split Line divided the face from which the faces of these names come, and they come from different pieces:
/// the names are the same without their links, and one holds a link of a Split Line that the other does not. Pieces that
/// another feature made of one piece hold the same links of the Split Line.
fn are_split_apart(a: &Name, b: &Name) -> bool {
    let split = |name: &Name| -> Vec<Link> {
        name.links_within()
            .into_iter()
            .filter(|link| {
                matches!(
                    link.feature().body(),
                    NameBody::Numbered {
                        kind: Token::SplitLine,
                        ..
                    }
                )
            })
            .cloned()
            .collect()
    };
    let (of_a, of_b) = (split(a), split(b));
    let differ = of_a.iter().any(|link| !of_b.contains(link)) || of_b.iter().any(|link| !of_a.contains(link));
    differ && a.root() == b.root()
}

/// The approved snapshot at `path`, none if the test has none yet.
///
/// # Errors
/// A text for the developer if the file exists but cannot be read.
pub(crate) fn approved<S: DeserializeOwned>(path: &Path) -> Result<Option<S>, String> {
    match fs::read_to_string(path) {
        Ok(text) => serde_json::from_str(&text)
            .map(Some)
            .map_err(|e| format!("cannot read the snapshot {}: {e}", path.display())),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(error) => Err(format!("cannot read the snapshot {}: {error}", path.display())),
    }
}

/// The verdict of a result with these failures and changes against its snapshot.
pub(crate) fn verdict(failures: &[TestFailure], changes: &[String]) -> Verdict {
    if !failures.is_empty() {
        Verdict::Failed
    } else if !changes.is_empty() {
        Verdict::Changed
    } else {
        Verdict::Unchanged
    }
}

/// A failure without a place.
pub(crate) fn failure(reason: String) -> TestFailure {
    TestFailure {
        reason,
        position: None,
        counter: false,
    }
}

/// A failed feature as the part tests and the library report it: a bug of the kernel or a failure, each with the index
/// of the feature, the text of its name and the full code of its error.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FailedFeature {
    /// The index of the feature in the list of the part.
    pub feature: u32,
    /// The text of its name, e.g. `Extrude 2`.
    pub name: String,
    /// The code of the error as the UI receives it, e.g. `Parameter.LengthNotPositive` or `Internal.InvalidId`.
    pub code: String,
    /// True for a bug of the kernel (`FeatureError::Internal`), false for any other failure.
    pub bug: bool,
}

impl FailedFeature {
    /// The report of `failure`.
    pub(crate) fn of(failure: &FeatureFailure) -> FailedFeature {
        FailedFeature {
            feature: failure.feature as u32,
            name: failure.feature_name.to_text(),
            code: error_view(&failure.error, &mut NameTable::new()).code,
            bug: matches!(failure.error, FeatureError::Internal(_)),
        }
    }
}

/// How the regeneration ended.
fn outcome(result: &Result<(), FeatureFailure>) -> TestOutcome {
    let Err(failure) = result else {
        return TestOutcome::Built;
    };
    let FailedFeature {
        feature,
        name,
        code,
        bug,
    } = FailedFeature::of(failure);
    if bug {
        TestOutcome::Bug {
            feature,
            name,
            kind: code,
        }
    } else {
        TestOutcome::FeatureFailed {
            feature,
            name,
            error: code,
        }
    }
}

/// The outline of a state: per body its name and the points of its vertices, in the order of the state. What two runs
/// of one part are compared by ([`same_outline`]) without measuring them.
///
/// # Cost
/// O(vertices), an allocation per body.
fn outline(state: &State) -> Vec<(String, Vec<Vec3>)> {
    let world = state.world();
    state
        .bodies()
        .iter()
        .map(|&b| {
            let body = world.body(b);
            (body.name().to_text(), body.vertices().map(|v| v.point()).collect())
        })
        .collect()
}

/// The first feature from `from` on behind which two runs of one part do not have the same shape ([`same_outline`]);
/// none where they have it behind every feature they computed.
///
/// # Preconditions
/// Both parts have the same features.
///
/// # Cost
/// Two outlines per feature.
fn first_apart(one: &Part, other: &Part, from: usize) -> Option<usize> {
    (from..one.rollback()).find(|&at| match (one.state_after(at), other.state_after(at)) {
        (Some(a), Some(b)) => !same_outline(&outline(a), &outline(b)),
        (None, None) => false,
        (Some(_), None) | (None, Some(_)) => true,
    })
}

/// Whether two outlines are those of the same shape: the same bodies in the same order, each with as many vertices,
/// every vertex within [`SHAPE_DISTANCE`] of its counterpart.
fn same_outline(a: &[(String, Vec<Vec3>)], b: &[(String, Vec<Vec3>)]) -> bool {
    a.len() == b.len()
        && a.iter().zip(b).all(|((name, points), (other, others))| {
            name == other
                && points.len() == others.len()
                && points.iter().zip(others).all(|(p, q)| p.coincides(*q, SHAPE_DISTANCE))
        })
}

/// The figures of a body.
///
/// # Errors
/// A failure if its mass properties or its area do not converge.
pub(crate) fn figures(body: BodyRef<'_>) -> Result<BodySnapshot, TestFailure> {
    let name = body.name().to_text();
    let bounds = body.bounding_box(&Transform::IDENTITY);
    let solid = body.kind() == BodyKind::Solid;
    let measured = body.measure().map_err(|error| {
        let what = match error {
            MeasureError::Area => "area",
            MeasureError::MassProperties => "mass properties",
        };
        failure(format!("{name}: the {what} does not converge"))
    })?;
    // A sheet has no volume; its place is the centre of its box.
    let (area, volume, centroid) = match measured.mass {
        Some(mass) => (measured.area, mass.volume, mass.centroid),
        None => (measured.area, 0.0, bounds.center()),
    };
    let mut genus = 0;
    for shell in body.shells() {
        genus += shell
            .genus()
            .map_err(|e| failure(format!("{name}: a shell has no genus: {e:?}")))?;
    }
    let mut face_names: Vec<String> = body.faces().map(|f| f.name().to_text()).collect();
    face_names.sort();
    Ok(BodySnapshot {
        name,
        solid,
        shells: body.shells().count() as u32,
        faces: body.faces().count() as u32,
        edges: body.edges().count() as u32,
        vertices: body.vertices().count() as u32,
        genus: genus as u32,
        volume,
        area,
        centroid: centroid.into(),
        min: bounds.min.into(),
        max: bounds.max.into(),
        face_names,
    })
}

/// The counters of a feature above 0.
pub(crate) fn counters(record: &TraceRecord) -> FeatureCounters {
    let counters = Counter::ALL
        .iter()
        .map(|&c| (c.name().to_string(), record.counters.get(c)))
        .filter(|&(_, n)| n > 0)
        .collect();
    FeatureCounters {
        feature: record.feature.clone(),
        counters,
    }
}

/// The warnings of the features of a computed part, in the order of the features: the text of the name of the feature
/// and the code of the warning as the UI receives it.
fn warnings_said(part: &Part) -> Vec<(String, String)> {
    let said = |at: usize| {
        let name = part.features()[at].name().to_text();
        let warnings = part.warnings(at).iter();
        warnings.map(move |w| (name.clone(), warning_view(w, &mut NameTable::new()).code))
    };
    (0..part.rollback()).flat_map(said).collect()
}

/// A failure for every expected warning that is not among `said` ([`warnings_said`]).
fn unsaid(expectations: &[Expectation], said: &[(String, String)]) -> Vec<TestFailure> {
    let missing = |e: &Expectation| match e {
        Expectation::Warns { feature, warning } if !said.iter().any(|(f, w)| f == feature && w == warning) => {
            Some(failure(format!("{feature} should warn with {warning}, but does not")))
        }
        _ => None,
    };
    expectations.iter().filter_map(missing).collect()
}

/// The failures of the expectations of the outcome and the bodies: an expected failure that did not occur, a failure that was not expected, and
/// every expectation of a body that does not hold or names a body that does not exist.
fn expectations(expectations: &[Expectation], outcome: &TestOutcome, bodies: &[BodySnapshot]) -> Vec<TestFailure> {
    let mut failures = Vec::new();
    let expected = expectations.iter().find_map(|e| match e {
        Expectation::Fails { feature, error } => Some((feature, error)),
        _ => None,
    });
    match (expected, outcome) {
        (Some((feature, error)), TestOutcome::FeatureFailed { name, error: got, .. }) => {
            if name != feature || got != error {
                failures.push(failure(format!(
                    "{feature} should fail with {error}, but {name} fails with {got}"
                )));
            }
        }
        (Some((feature, error)), _) => {
            failures.push(failure(format!("{feature} should fail with {error}, but does not")));
        }
        (None, TestOutcome::FeatureFailed { name, error, .. }) => {
            failures.push(failure(format!("{name} fails with {error}")));
        }
        (None, _) => {}
    }
    for e in expectations {
        let body_name = match e {
            Expectation::Fails { .. } | Expectation::Warns { .. } => continue,
            Expectation::Count { body, .. }
            | Expectation::Genus { body, .. }
            | Expectation::FaceNames { body, .. }
            | Expectation::Volume { body, .. }
            | Expectation::Area { body, .. }
            | Expectation::Centroid { body, .. }
            | Expectation::CurvatureSwings { body, .. } => body,
        };
        let Some(b) = bodies.iter().find(|b| &b.name == body_name) else {
            failures.push(failure(format!("there is no body {body_name}")));
            continue;
        };
        if let Some(reason) = violation(e, b) {
            failures.push(TestFailure {
                reason: format!("{body_name}: {reason}"),
                position: match e {
                    Expectation::Centroid { .. } => Some(b.centroid),
                    _ => None,
                },
                counter: false,
            });
        }
    }
    failures
}

/// The failures of the expected fairness: the faces of the bodies of `state` whose mean curvature swings more often
/// along one of the lines of their parameters than [`Expectation::CurvatureSwings`] allows. A body that does not exist
/// fails among the other expectations.
///
/// # Cost
/// That of [`most_curvature_swings`] per expectation and face.
fn swinging(expectations: &[Expectation], state: &State) -> Vec<TestFailure> {
    let bodies = || state.bodies().iter().map(|&b| state.world().body(b));
    let mut failures = Vec::new();
    for expectation in expectations {
        let Expectation::CurvatureSwings {
            body: name,
            along,
            most,
        } = expectation
        else {
            continue;
        };
        for face in bodies()
            .filter(|b| &b.name().to_text() == name)
            .flat_map(BodyRef::faces)
        {
            let (swings, share) = most_curvature_swings(face, *along);
            if swings > *most {
                failures.push(failure(format!(
                    "{name}: the curvature of {} swings {swings} times along {along:?} at {share} of the other \
                     parameter, at most {most} expected",
                    face.name().to_text()
                )));
            }
        }
    }
    failures
}

/// Whether `value` lies within the share `tolerance` of `expected`: |value − expected| ≤ tolerance · |expected|.
fn within_share(value: f64, expected: f64, tolerance: f64) -> bool {
    compare_exact(
        (value - expected).abs(),
        tolerance * expected.abs(),
        "a deviation against the tolerance of a test: the tolerance is the decision, a deviation at it meets it",
    ) != Ordering::Greater
}

/// Whether the point `p` lies within the share `tolerance` of the length `size` of `q`.
pub(crate) fn within_reach(p: [f64; 3], q: [f64; 3], size: f64, tolerance: f64) -> bool {
    compare_exact(
        Vec3::from(p).dist(Vec3::from(q)),
        tolerance * size,
        "a distance against the tolerance of a test: the tolerance is the decision, a distance at it meets it",
    ) != Ordering::Greater
}

/// Why the expectation does not hold for the body, or none if it holds.
///
/// Counts, the genus and the names of the faces are exact. A volume and an area may deviate by their share
/// ([`VOLUME_TOLERANCE`], [`AREA_TOLERANCE`]), a centroid by [`PLACE_TOLERANCE`] of the diagonal of the box of the
/// body.
pub(crate) fn violation(expectation: &Expectation, b: &BodySnapshot) -> Option<String> {
    let diagonal = Vec3::from(b.max).dist(Vec3::from(b.min));
    match expectation {
        // (the fairness is that of the surfaces and not of the figures of a body, [`swinging`])
        Expectation::Fails { .. } | Expectation::Warns { .. } | Expectation::CurvatureSwings { .. } => None,
        Expectation::Count { kind, count, .. } => {
            let got = kind.count(b);
            (got != *count).then(|| format!("{got} {} instead of {count}", kind.plural()))
        }
        Expectation::Genus { genus, .. } => {
            (b.genus != *genus).then(|| format!("genus {} instead of {genus}", b.genus))
        }
        Expectation::FaceNames { faces, .. } => {
            let mut expected = faces.clone();
            expected.sort();
            (expected != b.face_names).then(|| format!("faces {:?} instead of {expected:?}", b.face_names))
        }
        Expectation::Volume { volume, .. } => (!within_share(b.volume, *volume, VOLUME_TOLERANCE)).then(|| {
            format!(
                "volume {} instead of {volume} (tolerance {} %)",
                b.volume,
                VOLUME_TOLERANCE * PERCENT
            )
        }),
        Expectation::Area { area, .. } => (!within_share(b.area, *area, AREA_TOLERANCE)).then(|| {
            format!(
                "area {} instead of {area} (tolerance {} %)",
                b.area,
                AREA_TOLERANCE * PERCENT
            )
        }),
        Expectation::Centroid { centroid, .. } => {
            (!b.solid || !within_reach(b.centroid, *centroid, diagonal, PLACE_TOLERANCE)).then(|| {
                format!(
                    "centroid {:?} instead of {centroid:?} (tolerance {} % of the diagonal {diagonal})",
                    b.centroid,
                    PLACE_TOLERANCE * PERCENT
                )
            })
        }
    }
}

/// What differs between the new snapshot and the approved one beyond the tolerances of a test, and the counters that
/// left their tolerance. Counts and names are exact; a volume, an area, a centroid and a box differ only beyond
/// their tolerances ([`VOLUME_TOLERANCE`], [`AREA_TOLERANCE`], [`PLACE_TOLERANCE`]). Without an approved snapshot the
/// only change is `new`.
fn compare(new: &Snapshot, approved: Option<&Snapshot>) -> (Vec<String>, Vec<TestFailure>) {
    let Some(old) = approved else {
        return (vec!["new".to_string()], vec![]);
    };
    let mut changes = Vec::new();
    if new.outcome != old.outcome {
        changes.push(format!("outcome {:?} → {:?}", old.outcome, new.outcome));
    }
    for b in &old.bodies {
        if !new.bodies.iter().any(|n| n.name == b.name) {
            changes.push(format!("{}: gone", b.name));
        }
    }
    for b in &new.bodies {
        let Some(o) = old.bodies.iter().find(|o| o.name == b.name) else {
            changes.push(format!("{}: new", b.name));
            continue;
        };
        let mut field = |what: &str, same: bool, old: String, new: String| {
            if !same {
                changes.push(format!("{}: {what} {old} → {new}", b.name));
            }
        };
        field("solid", o.solid == b.solid, o.solid.to_string(), b.solid.to_string());
        field(
            "shells",
            o.shells == b.shells,
            o.shells.to_string(),
            b.shells.to_string(),
        );
        field("faces", o.faces == b.faces, o.faces.to_string(), b.faces.to_string());
        field("edges", o.edges == b.edges, o.edges.to_string(), b.edges.to_string());
        field(
            "vertices",
            o.vertices == b.vertices,
            o.vertices.to_string(),
            b.vertices.to_string(),
        );
        field("genus", o.genus == b.genus, o.genus.to_string(), b.genus.to_string());
        field(
            "volume",
            within_share(b.volume, o.volume, VOLUME_TOLERANCE),
            o.volume.to_string(),
            b.volume.to_string(),
        );
        field(
            "area",
            within_share(b.area, o.area, AREA_TOLERANCE),
            o.area.to_string(),
            b.area.to_string(),
        );
        let diagonal = Vec3::from(o.max).dist(Vec3::from(o.min));
        field(
            "centroid",
            within_reach(b.centroid, o.centroid, diagonal, PLACE_TOLERANCE),
            format!("{:?}", o.centroid),
            format!("{:?}", b.centroid),
        );
        field(
            "box",
            within_reach(b.min, o.min, diagonal, PLACE_TOLERANCE)
                && within_reach(b.max, o.max, diagonal, PLACE_TOLERANCE),
            format!("{:?}–{:?}", o.min, o.max),
            format!("{:?}–{:?}", b.min, b.max),
        );
        field(
            "face names",
            o.face_names == b.face_names,
            format!("{:?}", o.face_names),
            format!("{:?}", b.face_names),
        );
    }
    let (counter_changes, failures) = compare_counters(&new.counters, &old.counters);
    changes.extend(counter_changes);
    (changes, failures)
}

/// The counters of a test that left the tolerance of the approved ones, per feature, as failures: a counter may
/// deviate from the snapshot by [`COUNTER_TOLERANCE`] of it to either side, and by [`COUNTER_SLACK`] counts whatever
/// its size. A counter within that is no change. The first list, the changes that are no failures, is always empty:
/// a counter is the same within its tolerance or has left it.
pub(crate) fn compare_counters(new: &[FeatureCounters], old: &[FeatureCounters]) -> (Vec<String>, Vec<TestFailure>) {
    let mut failures = Vec::new();
    let empty = BTreeMap::new();
    for f in new {
        let before = old
            .iter()
            .find(|o| o.feature == f.feature)
            .map_or(&empty, |o| &o.counters);
        let names: std::collections::BTreeSet<&String> = f.counters.keys().chain(before.keys()).collect();
        for name in names {
            let (was, is) = (
                before.get(name).copied().unwrap_or(0),
                f.counters.get(name).copied().unwrap_or(0),
            );
            let off = was.abs_diff(is);
            if off <= COUNTER_SLACK {
                continue;
            }
            let left = compare_exact(
                off as f64,
                was as f64 * COUNTER_TOLERANCE,
                "the deviation of a counter against the tolerance the snapshot gives: the tolerance is the decision, \
                 a deviation at it meets it",
            ) == Ordering::Greater;
            if left {
                let side = if is > was { "above" } else { "below" };
                failures.push(TestFailure {
                    counter: true,
                    ..failure(format!(
                        "{}: {name} {was} → {is}, more than {} % {side} the snapshot",
                        f.feature,
                        COUNTER_TOLERANCE * PERCENT
                    ))
                });
            }
        }
    }
    (Vec::new(), failures)
}

/// Hundredths per whole, for the tolerances of the reports. A unit conversion.
const PERCENT: f64 = 100.0;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test::CountedKind;

    fn body() -> BodySnapshot {
        BodySnapshot {
            name: "B".to_string(),
            solid: true,
            shells: 1,
            faces: 6,
            edges: 12,
            vertices: 8,
            genus: 0,
            volume: 8000.0,
            area: 2800.0,
            centroid: [20.0, 10.0, 5.0],
            min: [0.0; 3],
            max: [40.0, 20.0, 10.0],
            face_names: vec!["F1".to_string(), "F2".to_string()],
        }
    }

    /// The report of the part tests `tests` alone.
    fn report(tests: Vec<PartTestResult>) -> PartTestReport {
        PartTestReport {
            tests,
            intersections: Vec::new(),
        }
    }

    fn snapshot() -> Snapshot {
        Snapshot {
            test: "t".to_string(),
            outcome: TestOutcome::Built,
            bodies: vec![body()],
            counters: vec![FeatureCounters {
                feature: "Extrude 1".to_string(),
                counters: BTreeMap::from([("NewtonSteps".to_string(), 100)]),
            }],
        }
    }

    #[test]
    fn an_edge_that_a_split_line_made_may_lie_between_faces_on_one_surface_with_the_links_later_features_gave_it() {
        use pm_geometry::{Curve, Line};
        use pm_naming::{Evidence, Key, Link, LinkKind, Name};
        let feature = |token, n| Name::numbered(None, token, n);
        let line = Name::numbered(Some(feature(Token::SurfaceSketch, 1)), Token::Line, 1);
        let split = Name::created(feature(Token::SplitLine, 1), Token::SplitLine, vec![line.clone()]);
        let side = Name::created(feature(Token::Extrude, 1), Token::Side, vec![line]);
        let key = Key {
            evidence: Evidence::around(Vec::new()),
            rank: 1,
            ambiguous: false,
        };
        let piece = Link::new(LinkKind::Piece, feature(Token::SplitLine, 2), key, None);
        let names = [
            (split.clone(), true),
            (Name::linked(split, piece.clone()), true),
            (side.clone(), false),
            (Name::linked(side, piece), false),
        ];
        let mut world = World::new();
        for (name, made_by_a_split_line) in names {
            let edge = world.add_edge(
                Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
                0.0,
                1.0,
                None,
                None,
                None,
                Some(name.clone()),
            );
            assert_eq!(
                is_split_line(world.edge(edge)),
                made_by_a_split_line,
                "{}",
                name.to_text()
            );
        }
        let unnamed = world.add_edge(
            Curve::Line(Line::new(Vec3::ZERO, Vec3::Y)),
            0.0,
            1.0,
            None,
            None,
            None,
            None,
        );
        assert!(!is_split_line(world.edge(unnamed)));
    }

    #[test]
    fn images_of_the_pieces_of_a_split_line_may_lie_side_by_side_but_not_pieces_of_one_of_them() {
        use pm_naming::{Evidence, Key, LinkKind};
        let feature = |token, n| Name::numbered(None, token, n);
        let piece = |name: &Name, by: Name, rank| {
            let key = Key {
                evidence: Evidence::around(Vec::new()),
                rank,
                ambiguous: false,
            };
            Name::linked(name.clone(), Link::new(LinkKind::Piece, by, key, None))
        };
        let image = |name: Name| Name::created(feature(Token::Thicken, 1), Token::Back, vec![name]);
        let side = Name::created(feature(Token::Extrude, 1), Token::Side, vec![]);
        let end = Name::created(feature(Token::Extrude, 1), Token::End, vec![]);
        let split = |name: &Name, rank| piece(name, feature(Token::SplitLine, 1), rank);
        let cut = |name: &Name, rank| piece(name, feature(Token::Extrude, 2), rank);
        // One piece may keep the name of the whole.
        assert!(are_split_apart(&image(side.clone()), &image(split(&side, 1))));
        assert!(are_split_apart(&image(split(&side, 1)), &image(split(&side, 2))));
        assert!(are_split_apart(&split(&side, 1), &split(&side, 2)));
        // Pieces another feature made, of the whole or of one piece of the Split Line.
        assert!(!are_split_apart(&image(cut(&side, 1)), &image(cut(&side, 2))));
        assert!(!are_split_apart(&cut(&split(&side, 1), 1), &cut(&split(&side, 1), 2)));
        // Another face.
        assert!(!are_split_apart(&image(end), &image(split(&side, 1))));
    }

    #[test]
    fn a_failed_feature_is_a_bug_exactly_for_an_internal_error_and_carries_its_full_code() {
        use pm_errors::{BugId, BugKind};
        use pm_features::{BugReport, ParameterError};
        use pm_naming::{Name, Token};
        let extrude = Name::numbered(None, Token::Extrude, 2);
        let failure = |error| FeatureFailure {
            feature: 1,
            feature_name: extrude.clone(),
            error,
        };
        let parameter = failure(FeatureError::Parameter(ParameterError::LengthNotPositive {
            length: 0.0,
        }));
        assert_eq!(
            FailedFeature::of(&parameter),
            FailedFeature {
                feature: 1,
                name: "Extrude 2".to_string(),
                code: "Parameter.LengthNotPositive".to_string(),
                bug: false,
            }
        );
        assert_eq!(
            outcome(&Err(parameter)),
            TestOutcome::FeatureFailed {
                feature: 1,
                name: "Extrude 2".to_string(),
                error: "Parameter.LengthNotPositive".to_string(),
            }
        );
        let bug = failure(FeatureError::Internal(BugReport {
            id: BugId { number: 1 },
            version: String::new(),
            kind: BugKind::InvalidId,
            module: None,
            feature: 1,
            operation: None,
            objects: Vec::new(),
        }));
        assert!(FailedFeature::of(&bug).bug);
        assert_eq!(
            outcome(&Err(bug)),
            TestOutcome::Bug {
                feature: 1,
                name: "Extrude 2".to_string(),
                kind: "Internal.InvalidId".to_string(),
            }
        );
        assert_eq!(outcome(&Ok(())), TestOutcome::Built);
    }

    #[test]
    fn a_test_failed_only_by_its_counters_is_approved_when_named() {
        let parts = std::env::temp_dir().join(format!("pm-testing-counters-{}", std::process::id()));
        let _ = fs::remove_dir_all(&parts);
        fs::create_dir_all(&parts).expect("a temporary directory");
        let runner = TestRunner::new(parts.clone(), Timing::Reported);
        let counter = TestFailure {
            counter: true,
            ..failure("Extrude 1: RootSteps 100 → 200, more than 60 % above the snapshot".to_string())
        };
        let result = |failures: Vec<TestFailure>| PartTestResult {
            test: "t".to_string(),
            description: String::new(),
            verdict: Verdict::Failed,
            failures,
            changes: Vec::new(),
            times: Vec::new(),
            counter_budgets: Vec::new(),
            snapshot: Some(snapshot()),
        };
        let more_work = result(vec![counter.clone()]);
        assert_eq!(
            runner.approve(&report(vec![more_work.clone()]), false).expect("writes"),
            0,
            "not named"
        );
        let broken = result(vec![counter, failure("the body is not valid".to_string())]);
        assert_eq!(
            runner.approve(&report(vec![broken]), true).expect("writes"),
            0,
            "another check fails"
        );
        assert!(!parts.join(format!("t{}", crate::test::SNAPSHOT_EXTENSION)).exists());
        assert_eq!(runner.approve(&report(vec![more_work]), true).expect("writes"), 1);
        assert!(parts.join(format!("t{}", crate::test::SNAPSHOT_EXTENSION)).is_file());
        fs::remove_dir_all(&parts).expect("removed");
    }

    /// The part test `name` of the repository.
    fn repository_test(name: &str) -> PartTest {
        PartTest::discover(&crate::repository_parts())
            .expect("the tests of the repository can be read")
            .into_iter()
            .find(|t| t.name == name)
            .expect("the test exists")
    }

    #[test]
    fn the_points_of_a_sweep_are_those_of_their_parts_regenerated_from_the_start() {
        // The special case, the features before the one swept computed once, against the general one: a sweep of one
        // value, whose part is regenerated as a whole. Everything a point says is the same, to the last bit; a radius
        // the cube has no room for fails alike.
        let runner = TestRunner::new(crate::repository_parts(), Timing::Reported);
        let test = repository_test("fillet/corner-of-a-cube");
        let radii = [1.0, 2.5, 4.0, 1000.0];
        let radius = |file: &mut serde_json::Value, radius: f64| {
            let last = file["features"].as_array_mut().expect("features").last_mut();
            last.expect("the fillet")["sets"][0]["radius"] = radius.into();
        };
        let whole: Vec<String> = radii
            .iter()
            .map(|&r| runner.sweep_file(&test, &[r], radius).expect("the part reads"))
            .map(|points| format!("{points:?}"))
            .collect();
        assert!(whole[3].contains("FeatureFailed"), "{}", whole[3]);
        let one_by_one = |points: Vec<SweepPoint>| -> Vec<String> {
            points.into_iter().map(|point| format!("{:?}", vec![point])).collect()
        };
        assert_eq!(
            one_by_one(runner.sweep_file(&test, &radii, radius).expect("reads")),
            whole
        );
        let swept = runner.sweep_fillet(&test, "Fillet 1", &radii).expect("a fillet");
        assert_eq!(one_by_one(swept), whole);
        assert!(runner.sweep_file(&test, &[], radius).expect("reads").is_empty());
    }

    /// The part of the repository test `name`, nothing computed.
    fn repository_part(name: &str) -> Part {
        let test = repository_test(name);
        let PartSource::File(path) = &test.source;
        let content = fs::read_to_string(path).expect("the part file reads");
        let opened = read_part(&content, &pm_font::NoFonts).expect("the part reads");
        let runner = TestRunner::new(crate::repository_parts(), Timing::Reported);
        runner.restored(&test, opened).expect("the variables apply")
    }

    #[test]
    fn the_dearest_tests_start_first() {
        let tests = [
            "chamfer/too-big",
            "bugs/hollow-the-grip-before-drafting",
            "fillet/corner-of-a-cube",
        ]
        .map(repository_test);
        let tests: Vec<&PartTest> = tests.iter().collect();
        let runner = TestRunner::new(crate::repository_parts(), Timing::Reported);
        let order = runner.dearest_first(&tests);
        assert_eq!(order[0], 1, "the grip before a cube and a chamfer: {order:?}");
        assert_eq!(runner.dearest_first(&[]), Vec::<usize>::new());
        // Where no test has a snapshot, each may be the dearest: they keep their order.
        let elsewhere = TestRunner::new(std::env::temp_dir().join("pm-no-parts-here"), Timing::Reported);
        assert_eq!(elsewhere.dearest_first(&tests), vec![0, 1, 2]);
    }

    #[test]
    fn a_feature_is_taken_once_after_the_same_features() {
        let part = repository_part("fillet/corner-of-a-cube");
        let features = part.features();
        let count = features.len();
        assert!(count >= 3, "a sketch, an extrusion and a fillet");
        let covered = Covered::default();
        assert_eq!(covered.take(&features[..2]), 0, "nothing is taken yet");
        assert_eq!(covered.take(features), 2, "the first two are, the others not");
        assert_eq!(covered.take(features), count);
        assert_eq!(covered.take(&[]), 0);
        // The same features after others are applied to another state.
        assert_eq!(covered.take(&features[1..]), 0);
        // Another part with other features first, and one that differs in its last feature only.
        let other = repository_part("boolean-feature/subtract-keeping-the-tool");
        assert_eq!(covered.take(&other.features()[..other.rollback()]), 0);
        let mut changed = features.to_vec();
        changed[count - 1] = other.features()[0].clone();
        assert_eq!(covered.take(&changed), count - 1);
        assert_eq!(covered.take(&changed), count);
    }

    #[test]
    fn tests_that_begin_alike_give_in_one_run_what_each_gives_alone() {
        let runner = TestRunner::new(crate::repository_parts(), Timing::Reported);
        // A part that builds, one with a feature that fails and one whose budget bounds a time, each twice in the run: the
        // second of the same tests has every feature of the first.
        const NAMES: [&str; 3] = ["chamfer/edge-of-a-cube", "chamfer/too-big", "fillet/corner-of-a-cube"];
        let alone = NAMES.map(|name| runner.run(&repository_test(name)));
        assert!(matches!(
            alone[1].snapshot.as_ref().map(|s| &s.outcome),
            Some(TestOutcome::FeatureFailed { .. })
        ));
        let tests: Vec<PartTest> = NAMES.iter().chain(&NAMES).map(|name| repository_test(name)).collect();
        let together = runner.run_all(&tests, &[], &[]).tests;
        for (found, alone) in together.iter().zip(alone.iter().chain(&alone)) {
            assert_eq!(found.test, alone.test);
            assert_eq!(found.verdict, alone.verdict, "{}", found.test);
            assert_eq!(found.failures, alone.failures, "{}", found.test);
            assert_eq!(found.changes, alone.changes, "{}", found.test);
            assert_eq!(found.snapshot, alone.snapshot, "{}", found.test);
        }
        // One of the same tests times its features and the other computes none of them again; a test with a budget of a
        // time takes its features from nobody.
        let timed = |results: &[PartTestResult], k: usize| {
            let mut of_both = [results[k].times.len(), results[k + NAMES.len()].times.len()];
            of_both.sort_unstable();
            of_both
        };
        let features = |k: usize| alone[k].times.len();
        assert_eq!(timed(&together, 0), [0, features(0)]);
        assert_eq!(timed(&together, 1), [0, features(1)]);
        assert_eq!(timed(&together, 2), [features(2); 2]);
        // Where the run checks times, each test computes its own.
        let checked = TestRunner::new(crate::repository_parts(), Timing::Checked).run_all(&tests, &[], &[]);
        for k in 0..NAMES.len() {
            assert_eq!(timed(&checked.tests, k), [features(k); 2]);
        }
    }

    #[test]
    fn a_part_goes_on_behind_the_features_it_takes_over() {
        let part = || repository_part("fillet/corner-of-a-cube");
        let count = part().features().len();
        let whole = regenerate_alone(part(), 0, TraceLevel::Spans, false);
        assert!(whole.result.is_ok());
        for same in 0..=count {
            let taken = taking_over(part(), &whole.part, same);
            assert_eq!(taken.first_uncomputed(), (same < count).then_some(same));
            let found = regenerate_alone(taken, same, TraceLevel::Full, true);
            assert!(found.result.is_ok());
            assert_eq!(found.records.len(), count - same, "only the features behind them run");
            assert!(same_outline(
                &outline(whole.part.current()),
                &outline(found.part.current())
            ));
        }
    }

    #[test]
    fn files_share_the_features_before_the_first_that_differs_or_refers_to_what_differs() {
        let file = |features: &[u32], names: &str, rollback: u32| serde_json::json!({ "features": features, "names": [names], "rollback": rollback });
        let a = file(&[1, 2, 3], "a", 3);
        assert_eq!(features_alike(&a, &a), 3);
        assert_eq!(features_alike(&a, &file(&[1, 2, 4], "a", 2)), 2, "the marker is apart");
        assert_eq!(features_alike(&a, &file(&[1, 3, 2], "a", 3)), 1);
        assert_eq!(features_alike(&a, &file(&[1, 2], "a", 2)), 2);
        assert_eq!(
            features_alike(&a, &file(&[1, 2, 3], "b", 3)),
            0,
            "a name may mean another object"
        );
        assert_eq!(features_alike(&a, &serde_json::json!({ "features": true })), 0);
        assert_eq!(features_alike(&a, &serde_json::json!(null)), 0);
    }

    #[test]
    fn a_part_test_reports_the_time_of_every_feature_and_fails_on_a_counter_above_its_budget() {
        let parts = std::env::temp_dir().join(format!("pm-testing-runner-budget-{}", std::process::id()));
        let _ = fs::remove_dir_all(&parts);
        fs::create_dir_all(parts.join("extrude")).expect("a temporary directory");
        let content =
            fs::read_to_string(crate::repository_parts().join("extrude/blind/box.part.json")).expect("a part");
        fs::write(parts.join("extrude/box.part.json"), content).expect("writes");
        let budget = |bound: u64| {
            format!(
                "description = \"x\"\n[budget]\ncurve_evaluations = {bound}\n[budget.time_ms]\n\"Extrude 1\" = 1000\n"
            )
        };
        fs::write(parts.join("extrude/box.test.toml"), budget(u64::MAX >> 1)).expect("writes");
        let runner = TestRunner::new(parts.clone(), Timing::Reported);
        let test = &PartTest::discover(&parts).expect("reads")[0];
        let result = runner.run(test);
        assert_eq!(result.verdict, Verdict::Changed, "{:?}", result.failures);
        let features: Vec<&str> = result.times.iter().map(|t| t.feature.as_str()).collect();
        let counted: Vec<&str> = result
            .snapshot
            .iter()
            .flat_map(|s| s.counters.iter().map(|c| c.feature.as_str()))
            .collect();
        assert_eq!(features, counted, "a time per feature, as the counters");
        let extrude = result.times.iter().find(|t| t.feature == "Extrude 1").expect("timed");
        assert_eq!(extrude.budget, Some(1000.0));
        let expected = if RELEASE { TimeCheck::Short } else { TimeCheck::Debug };
        assert_eq!(
            extrude.check, expected,
            "a box extrudes in well below the shortest time checked"
        );
        let count = result.counter_budgets[0].count;
        assert!(count > 0);
        fs::write(parts.join("extrude/box.test.toml"), budget(count - 1)).expect("writes");
        let test = &PartTest::discover(&parts).expect("reads")[0];
        let result = runner.run(test);
        assert_eq!(result.verdict, Verdict::Failed);
        assert_eq!(
            result.failures[0].reason,
            format!("CurveEvaluations: {count}, more than its budget of {}", count - 1)
        );
        fs::remove_dir_all(&parts).expect("removes");
    }

    #[test]
    fn a_test_is_created_from_a_part_with_the_proposed_expectations() {
        let parts = std::env::temp_dir().join(format!("pm-testing-create-{}", std::process::id()));
        let _ = fs::remove_dir_all(&parts);
        fs::create_dir_all(&parts).expect("a temporary directory");
        let content =
            fs::read_to_string(crate::repository_parts().join("extrude/blind/box.part.json")).expect("a part");
        let runner = TestRunner::new(parts.clone(), Timing::Reported);
        let result = runner
            .create("extrude/copy", "the box again", &content)
            .expect("created");
        assert_eq!(result.verdict, Verdict::Changed);
        assert_eq!(result.changes, vec!["new".to_string()]);
        assert!(parts.join("extrude/copy.test.toml").is_file());
        let test = &PartTest::discover(&parts).expect("reads")[0];
        assert!(test.expectations.contains(&Expectation::Count {
            body: "Extrude 1 · Body()".to_string(),
            kind: CountedKind::Face,
            count: 6
        }));
        assert!(runner.create("extrude/copy", "", &content).is_err(), "exists");
        assert!(runner.create("copy", "", &content).is_err(), "no directory");
        assert!(runner.create("extrude/broken", "", "{}").is_err(), "refused");
        assert!(!parts.join("extrude/broken.part.json").exists());
        assert_eq!(runner.approve(&report(vec![result]), false).expect("writes"), 1);
        assert_eq!(runner.run(test).verdict, Verdict::Unchanged);
        fs::remove_dir_all(&parts).expect("removes");
    }

    #[test]
    fn a_volume_an_area_and_a_centroid_hold_within_their_tolerances() {
        // The body: 40 × 20 × 10, 8000 of volume, 2800 of area, its centroid at (20, 10, 5).
        let b = body();
        let volume = |volume: f64| Expectation::Volume {
            body: "B".to_string(),
            volume,
        };
        assert_eq!(violation(&volume(8000.0 / (1.0 + 0.9 * VOLUME_TOLERANCE)), &b), None);
        assert_eq!(violation(&volume(8000.0 / (1.0 - 0.9 * VOLUME_TOLERANCE)), &b), None);
        assert!(violation(&volume(8000.0 / (1.0 + 1.1 * VOLUME_TOLERANCE)), &b).is_some());
        assert!(violation(&volume(8000.0 / (1.0 - 1.1 * VOLUME_TOLERANCE)), &b).is_some());
        let area = |area: f64| Expectation::Area {
            body: "B".to_string(),
            area,
        };
        assert_eq!(violation(&area(2800.0 / (1.0 + 0.9 * AREA_TOLERANCE)), &b), None);
        assert!(violation(&area(2800.0 / (1.0 + 1.1 * AREA_TOLERANCE)), &b).is_some());
        let centroid = |x: f64| Expectation::Centroid {
            body: "B".to_string(),
            centroid: [x, 10.0, 5.0],
        };
        let tolerance = PLACE_TOLERANCE * Vec3::new(40.0, 20.0, 10.0).length();
        assert_eq!(violation(&centroid(20.0 + 0.9 * tolerance), &b), None);
        assert!(violation(&centroid(20.0 + 1.1 * tolerance), &b).is_some());
    }

    #[test]
    fn counts_genus_and_names_are_exact() {
        let b = body();
        let count = |kind, count| Expectation::Count {
            body: "B".to_string(),
            kind,
            count,
        };
        assert_eq!(violation(&count(CountedKind::Face, 6), &b), None);
        assert_eq!(
            violation(&count(CountedKind::Edge, 11), &b).as_deref(),
            Some("12 edges instead of 11")
        );
        for kind in CountedKind::ALL {
            let got = kind.count(&b);
            assert_eq!(violation(&count(kind, got), &b), None, "{kind:?}");
            assert_eq!(
                violation(&count(kind, got + 1), &b),
                Some(format!("{got} {} instead of {}", kind.plural(), got + 1))
            );
        }
        assert_eq!(
            CountedKind::ALL.map(|k| k.count(&b)),
            [b.shells, b.faces, b.edges, b.vertices]
        );
        let genus = Expectation::Genus {
            body: "B".to_string(),
            genus: 1,
        };
        assert!(violation(&genus, &b).is_some());
        let names = |faces: &[&str]| Expectation::FaceNames {
            body: "B".to_string(),
            faces: faces.iter().map(|f| f.to_string()).collect(),
        };
        assert_eq!(violation(&names(&["F2", "F1"]), &b), None, "in any order");
        assert!(violation(&names(&["F1"]), &b).is_some());
    }

    #[test]
    fn an_expected_failure_must_occur_and_no_other() {
        let fails = vec![Expectation::Fails {
            feature: "Extrude 1".to_string(),
            error: "Parameter.LengthNotPositive".to_string(),
        }];
        let failed = |name: &str, error: &str| TestOutcome::FeatureFailed {
            feature: 1,
            name: name.to_string(),
            error: error.to_string(),
        };
        assert!(expectations(&fails, &failed("Extrude 1", "Parameter.LengthNotPositive"), &[]).is_empty());
        assert_eq!(
            expectations(&fails, &failed("Extrude 1", "Sketch.Overconstrained"), &[]).len(),
            1
        );
        assert_eq!(
            expectations(&fails, &failed("Extrude 2", "Parameter.LengthNotPositive"), &[]).len(),
            1
        );
        assert_eq!(expectations(&fails, &TestOutcome::Built, &[]).len(), 1);
        assert_eq!(expectations(&[], &failed("Extrude 1", "X"), &[]).len(), 1, "unexpected");
        let missing = vec![Expectation::Genus {
            body: "C".to_string(),
            genus: 0,
        }];
        assert_eq!(
            expectations(&missing, &TestOutcome::Built, &[body()])[0].reason,
            "there is no body C"
        );
    }

    #[test]
    fn an_expected_warning_must_be_said_by_its_feature() {
        let warns = [Expectation::Warns {
            feature: "MeowNURBS 1".to_string(),
            warning: "Meow.GapClosedByLine".to_string(),
        }];
        let said = |feature: &str, code: &str| [(feature.to_string(), code.to_string())];
        assert!(unsaid(&warns, &said("MeowNURBS 1", "Meow.GapClosedByLine")).is_empty());
        assert_eq!(unsaid(&warns, &said("MeowNURBS 2", "Meow.GapClosedByLine")).len(), 1);
        assert_eq!(unsaid(&warns, &said("MeowNURBS 1", "Meow.GapClosedAlongRim")).len(), 1);
        assert_eq!(unsaid(&warns, &[]).len(), 1);
        assert!(unsaid(&[], &said("MeowNURBS 1", "X")).is_empty(), "not looked at");
    }

    #[test]
    fn the_comparison_lists_what_left_its_tolerance_and_fails_on_counters_that_did() {
        let old = snapshot();
        assert_eq!(compare(&old, None), (vec!["new".to_string()], vec![]));
        assert_eq!(compare(&old, Some(&old)), (vec![], vec![]));
        // Within the tolerances nothing changed: a volume half a percent larger, a centroid moved a little, a
        // counter half as large again.
        let mut new = snapshot();
        new.bodies[0].volume *= 1.0 + 0.5 * VOLUME_TOLERANCE;
        new.bodies[0].area *= 1.0 - 0.5 * AREA_TOLERANCE;
        new.bodies[0].centroid[0] += 0.1;
        new.counters[0].counters.insert("NewtonSteps".to_string(), 150);
        assert_eq!(compare(&new, Some(&old)), (vec![], vec![]));
        // Counts are exact, and a volume beyond its tolerance is a change.
        new.bodies[0].faces = 7;
        new.bodies[0].volume = 8000.0 * (1.0 + 2.0 * VOLUME_TOLERANCE);
        let (changes, failures) = compare(&new, Some(&old));
        assert_eq!(
            changes,
            vec!["B: faces 6 → 7".to_string(), "B: volume 8000 → 8160".to_string()]
        );
        assert!(failures.is_empty());
        // A counter that leaves its tolerance to either side fails; a small one may move by a few counts.
        for (count, side) in [(170, "above"), (30, "below")] {
            new.counters[0].counters.insert("NewtonSteps".to_string(), count);
            let (_, failures) = compare(&new, Some(&old));
            assert_eq!(failures.len(), 1, "{count}");
            assert_eq!(
                failures[0].reason,
                format!("Extrude 1: NewtonSteps 100 → {count}, more than 60 % {side} the snapshot")
            );
            assert!(failures[0].counter);
        }
        new.counters[0].counters.insert("NewtonSteps".to_string(), 100);
        new.counters[0].counters.insert("Fits".to_string(), COUNTER_SLACK);
        assert!(compare(&new, Some(&old)).1.is_empty(), "a new counter of a few counts");
        new.counters[0].counters.insert("Fits".to_string(), COUNTER_SLACK + 1);
        assert_eq!(compare(&new, Some(&old)).1.len(), 1, "a new counter of more");
    }

    #[test]
    fn the_phases_of_every_feature_sum_to_its_time_and_show_the_phases_of_a_blend() {
        let parts = crate::repository_parts();
        let runner = TestRunner::new(parts.clone(), Timing::Reported);
        let test = PartTest::discover(&parts)
            .expect("reads")
            .into_iter()
            .find(|t| t.name == "fillet/corner-of-a-cube")
            .expect("the test of a rounded corner");
        let phases = runner.phases(&test).expect("the part regenerates");
        let names: Vec<&str> = phases.iter().map(|(feature, _)| feature.as_str()).collect();
        assert!(names.contains(&"Fillet 1"), "{names:?}");
        for (feature, p) in &phases {
            let exclusive: i64 = p.paths.values().map(|t| t.exclusive).sum();
            let feature_span = p.paths[&["Feature"][..]].inclusive;
            assert_eq!(exclusive, i64::try_from(feature_span).expect("fits"), "{feature}");
            assert_eq!(
                p.time(),
                feature_span,
                "{feature}: the feature is the only outermost span"
            );
        }
        let (_, fillet) = phases.iter().find(|(f, _)| f == "Fillet 1").expect("the fillet");
        for path in [
            &["Feature", "Blend", "BlendGeometry", "Slot", "BlendOfEdge"][..],
            &["Feature", "Blend", "BlendGeometry", "Slot", "BlendPiece"],
            &["Feature", "Blend", "BlendGeometry", "BlendChangeSupports"],
            &["Feature", "FeatureCheck"],
        ] {
            assert!(fillet.paths.contains_key(path), "{path:?} in {:?}", fillet.paths.keys());
        }
    }
}
