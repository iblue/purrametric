//! The runner: builds the part of a test, checks what always holds (validity, and that the trace changes nothing) and
//! what the test expects, forms the snapshot, compares it with the approved one and approves changes.
//!
//! A test runs its part three times: with the trace at `Spans` (its counters are the result's), at `Off` (its times
//! are the result's, measured per feature) and at `Full`. All three must give the same shape: the same bodies with
//! every vertex within [`SHAPE_DISTANCE`] of its counterpart, because the trace must not influence a result. Times
//! are not kept in the snapshot, which would change with every run: they are judged against the budget of the test,
//! checked only where the run asks for it ([`Timing::Checked`]), and reported (see [`crate::Budget`]).
//!
//! A run over many tests spreads them over threads ([`TestRunner::with_jobs`]), a test on one thread from its start
//! to its end. The verdicts do not depend on it; the times do, so a run that checks times runs one test at a time.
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

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, PoisonError};

use pm_analysis::MeasureError;
use pm_analysis::prelude::*;
use pm_api::errors::error_view;
use pm_api::file::{OpenedPart, read_part, write_bug};
use pm_api::names::NameTable;
use pm_api::{BugFile, BugId, BugSink, Clock, TraceLevel, TraceRecord, TraceSink, monotonic_clock};
use pm_errors::Bug;
use pm_features::{Feature, FeatureError, FeatureFailure, Part, State};
use pm_geometric_algorithms::Flattening;
use pm_naming::{NameBody, Token};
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
use crate::intersection::IntersectionTest;
use crate::parallel::in_parallel;
use crate::phases::Phases;
use crate::test::{Expectation, PART_EXTENSION, PartSource, PartTest, TEST_EXTENSION, proposed_expectations};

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
    /// Whether every part regenerates with the check of the index of names ([`TestRunner::with_index_check`]).
    checks_index: bool,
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

impl TestRunner {
    /// A runner of the tests below `parts` that judges their times by `timing` and runs one test at a time;
    /// reproduction files of bugs go to the temporary directory of the system.
    pub fn new(parts: PathBuf, timing: Timing) -> TestRunner {
        TestRunner {
            parts,
            bugs: std::env::temp_dir().join(BUG_DIRECTORY),
            timing,
            jobs: 1,
            checks_index: false,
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

    /// The same runner, regenerating every part with the check of the index of names ([`Part::set_index_check`]):
    /// every lookup of a face, an edge or a vertex is compared with relating the reference to every object of that
    /// kind, and an object the index left out fails the feature as a bug (`Internal.Inconsistent`). The models and the
    /// counters are those of the plain run; it costs a relation per object and lookup.
    pub fn with_index_check(self) -> TestRunner {
        TestRunner {
            checks_index: true,
            ..self
        }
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
    /// [`TestRunner::jobs`] of them at a time; the results of each kind in the order of their names.
    pub fn run_all(
        &self,
        tests: &[PartTest],
        intersections: &[IntersectionTest],
        filters: &[String],
    ) -> PartTestReport {
        let matching: Vec<&PartTest> = tests.iter().filter(|t| t.matches(filters)).collect();
        PartTestReport {
            tests: in_parallel(&matching, self.jobs, |test| self.run(test)),
            intersections: self.run_intersections(intersections, filters),
        }
    }

    /// Builds the part of the test, checks validity, that the trace changes nothing, the expectations and the budget,
    /// forms the snapshot and compares it with the approved one.
    ///
    /// # Cost
    /// Three regenerations of the part (the one without a trace [`crate::PERF_RUNS`] times in a release build where
    /// the run checks times and the test has a time budget), the full check and the mass properties of every body.
    pub fn run(&self, test: &PartTest) -> PartTestResult {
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
        let traced = |level| self.regenerate(test, &content, level);
        let timed = || -> Result<Vec<(Regenerated, Vec<FeatureTime>)>, String> {
            (0..test.budget.runs(self.timing))
                .map(|_| {
                    let opened = read_part(&content, &pm_font::NoFonts)
                        .map_err(|r| format!("the part file is refused: {r:?}"))?;
                    self.regenerate_timed(test, opened)
                })
                .collect()
        };
        let (main, quiet, full) = match (traced(TraceLevel::Spans), timed(), traced(TraceLevel::Full)) {
            (Ok(main), Ok(quiet), Ok(full)) => (main, quiet, full),
            (Err(reason), ..) | (_, Err(reason), _) | (.., Err(reason)) => return failed(reason),
        };
        let mut failures = Vec::new();
        let outcome = outcome(&main.result);
        if let TestOutcome::Bug { name, kind, .. } = &outcome {
            failures.push(failure(format!("{name} aborts with the bug {kind}")));
        }
        let state = main.part.current();
        let shape = outline(state);
        let others = quiet.iter().map(|(q, _)| ("Off", q)).chain([("Full", &full)]);
        for (level, other) in others {
            if !same_outline(&shape, &outline(other.part.current())) || outcome != self::outcome(&other.result) {
                failures.push(failure(format!("the trace at {level} changes the result")));
            }
        }
        let (bodies, invalid) = checked_bodies(state);
        failures.extend(invalid);
        failures.extend(expectations(&test.expectations, &outcome, &bodies));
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
    /// Per radius one regeneration of the part, the full check and the mass properties of every body.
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
        let mut points = Vec::with_capacity(radii.len());
        for &radius in radii {
            let mut opened = read()?;
            let old = &opened.features[at];
            let Feature::Fillet(f) = old else {
                unreachable!("the feature at {at} is the fillet found in the same file");
            };
            opened.features[at] = Feature::Fillet(f.with_size(radius));
            points.push(self.swept(test, opened, radius)?);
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
    /// Per value a copy of the file as JSON and its reading, one regeneration of the part, the full check and the mass
    /// properties of every body.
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
        let mut points = Vec::with_capacity(values.len());
        for &value in values {
            let mut edited = file.clone();
            edit(&mut edited, value);
            let opened = read_part(&edited.to_string(), &pm_font::NoFonts)
                .map_err(|refusal| format!("the part file edited for {value} is refused: {refusal:?}"))?;
            points.push(self.swept(test, opened, value)?);
        }
        Ok(points)
    }

    /// One point of a sweep: the part `opened`, the part of `test` with the parameter at `value`, regenerated from the
    /// start with the trace off, its bodies checked for what always holds.
    ///
    /// # Errors
    /// A text for the developer if the variables of the file do not apply ([`TestRunner::restored`]).
    fn swept(&self, test: &PartTest, opened: OpenedPart, value: f64) -> Result<SweepPoint, String> {
        let regenerated = self.regenerate_opened(test, opened, TraceLevel::Off, monotonic_clock)?;
        let (bodies, failures) = checked_bodies(regenerated.part.current());
        Ok(SweepPoint {
            value,
            outcome: outcome(&regenerated.result),
            bodies,
            failures,
        })
    }

    /// Regenerates the part of `content` from the start with the trace at `level`.
    ///
    /// # Errors
    /// A text for the developer if the file is refused.
    fn regenerate(&self, test: &PartTest, content: &str, level: TraceLevel) -> Result<Regenerated, String> {
        let opened = read_part(content, &pm_font::NoFonts)
            .map_err(|refusal| format!("the part file is refused: {refusal:?}"))?;
        self.regenerate_opened(test, opened, level, monotonic_clock)
    }

    /// Regenerates the part `opened` from the start with the trace off, one feature at a time by moving the rollback
    /// marker behind it, and returns it with the time of every feature computed, in the order of the part; a
    /// suppressed feature, which computes nothing and has no recording at the other levels, has no time.
    ///
    /// # Errors
    /// A text for the developer if the variables of the file do not apply ([`TestRunner::restored`]).
    ///
    /// # Cost
    /// One regeneration of the part, two readings of the clock per feature.
    fn regenerate_timed(&self, test: &PartTest, opened: OpenedPart) -> Result<(Regenerated, Vec<FeatureTime>), String> {
        // What a part lays flat is kept for that part alone: its counters and times are its own work, whatever other
        // tests ran before it in the process.
        Flattening::with_own_shared(|| self.regenerate_timed_alone(test, opened))
    }

    /// [`TestRunner::regenerate_timed`] with the flattenings of the calling thread as they are.
    fn regenerate_timed_alone(
        &self,
        test: &PartTest,
        opened: OpenedPart,
    ) -> Result<(Regenerated, Vec<FeatureTime>), String> {
        let rollback = opened.rollback;
        let mut part = self.restored(test, opened)?;
        let (mut times, mut result) = (Vec::new(), Ok(()));
        for at in 0..rollback {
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
        Ok((regenerated, times))
    }

    /// The part of `opened`, nothing computed, writing the reproduction files of its bugs among those of `test`.
    ///
    /// # Errors
    /// A text for the developer if the variables of the file do not apply ([`Part::restore`]).
    fn restored(&self, test: &PartTest, opened: OpenedPart) -> Result<Part, String> {
        let sink = Arc::new(BugFiles::new(self.bugs.clone(), test.name.clone()));
        let mut part = Part::restore(
            sink,
            opened.features,
            opened.rollback,
            opened.counters,
            opened.variables,
        )
        .map_err(|refusal| format!("the variables of the part file do not apply: {refusal:?}"))?;
        if self.checks_index {
            part.set_index_check(true);
        }
        Ok(part)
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
        self.regenerate_opened(test, opened, level, monotonic_clock)
    }

    /// Regenerates the part `opened` from the start with the trace at `level` on the clock `clock`. What the part lays
    /// flat is kept for that part alone ([`Flattening::with_own_shared`]): its counters are its own work, whatever
    /// other tests ran before it in the process.
    ///
    /// # Errors
    /// A text for the developer if the variables of the file do not apply ([`TestRunner::restored`]).
    fn regenerate_opened(
        &self,
        test: &PartTest,
        opened: OpenedPart,
        level: TraceLevel,
        clock: Clock,
    ) -> Result<Regenerated, String> {
        Flattening::with_own_shared(|| self.regenerate_opened_alone(test, opened, level, clock))
    }

    /// [`TestRunner::regenerate_opened`] with the flattenings of the calling thread as they are.
    fn regenerate_opened_alone(
        &self,
        test: &PartTest,
        opened: OpenedPart,
        level: TraceLevel,
        clock: Clock,
    ) -> Result<Regenerated, String> {
        let mut part = self.restored(test, opened)?;
        let records = Arc::new(Mutex::new(Records::default()));
        part.set_trace(level, Some(records.clone()), clock);
        let result = part.regenerate(0);
        part.set_trace(TraceLevel::Off, None, monotonic_clock);
        let records = std::mem::take(&mut records.lock().unwrap_or_else(PoisonError::into_inner).0);
        Ok(Regenerated { part, result, records })
    }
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
/// them: the feature splits faces on purpose and leaves the pieces side by side on one surface.
fn side_by_side_on_one_surface(world: &World, body: BodyRef<'_>) -> Vec<[FaceId; 2]> {
    let mut pairs: Vec<[FaceId; 2]> = body
        .edges()
        .filter(|e| !is_split_line(*e))
        .filter_map(|e| {
            let mut faces = e.faces();
            let (a, b) = (faces.next()?, faces.next()?);
            (a.id() != b.id() && world.merges_faces(a.id(), b.id())).then(|| {
                let (a, b) = (a.id().min(b.id()), a.id().max(b.id()));
                [a, b]
            })
        })
        .collect();
    pairs.sort_unstable();
    pairs.dedup();
    pairs
}

/// True if a Split Line made the edge: its name, without the links later features gave it, is created in the role
/// `SplitLine`, after the curve of the Surface Sketch that cut the face.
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

/// The failures of the expectations: an expected failure that did not occur, a failure that was not expected, and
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
            Expectation::Fails { .. } => continue,
            Expectation::Count { body, .. }
            | Expectation::Genus { body, .. }
            | Expectation::FaceNames { body, .. }
            | Expectation::Volume { body, .. }
            | Expectation::Area { body, .. }
            | Expectation::Centroid { body, .. } => body,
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
        Expectation::Fails { .. } => None,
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
            &["Feature", "Blend", "BlendGeometry", "BlendOfEdge"][..],
            &["Feature", "Blend", "BlendGeometry", "BlendPiece"],
            &["Feature", "Blend", "BlendGeometry", "BlendChangeSupports"],
            &["Feature", "FeatureCheck"],
        ] {
            assert!(fillet.paths.contains_key(path), "{path:?} in {:?}", fillet.paths.keys());
        }
    }
}
