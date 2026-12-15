//! The command line of the part tests:
//!
//! ```text
//! pm-testing [run] [--json] [--perf] [--check-index] [--jobs <n>] [--parts <dir>] [<test>…]
//!                                                                 run the tests named or below the directories named
//! pm-testing approve [--jobs <n>] [--parts <directory>] [<test>…]
//!                                                                 run them and write the snapshots that changed
//! pm-testing list [--parts <directory>] [<test>…]               the names of the tests
//! pm-testing calls [--json] [--worst <n>] [--parts <dir>] [<test>…]
//!                                                                 time and counters of every call of an intersection
//! pm-testing phases [--json] [--parts <dir>] [<test>…]          where the time of the features goes, by phase
//! pm-testing open [--json] [--runs <n>] [--parts <dir>] [<test>…] the time every part takes to open, and the reply
//! pm-testing build [--json] [--jobs <n>] [--parts <dir>] [<test>…] the time all parts take to build, side by side
//! pm-testing certify [--parts <dir>] [<test>…]                 the proof of the data of every intersection curve
//! pm-testing step [--jobs <n>] [--out <dir>] [<test>…]           the solids of every part test that builds written as
//!                                                               STEP (kept in <dir>), read back and compared
//! pm-testing stl [--jobs <n>] [--out <dir>] [<test>…]            the solids of every part test that builds written as
//!                                                               STL (kept in <dir>), read back and judged
//! pm-testing new <name> --description <text> [--parts <dir>]    a new test from the part file on standard input
//! pm-testing translate [--sketches <source.json>]              the part file of the FeatureScript program on standard
//!                                                             input, on standard output, preserving source directions
//! pm-testing subd <case>                                        the part file of the cage of a SubD part test on standard
//!                                                             output
//! pm-testing translate-fwpart [--measure] <file.fwpart>         the file of a located part or assembly file of the
//!                                                             earlier application on standard output, where its
//!                                                             translation stopped on standard error, with
//!                                                             `--measure` also what the bodies of the part or
//!                                                             of the assembly measure
//! pm-testing robust [--seed <n>] [--pairs <n>] [--threads <n>] [--grid <n>] [--placements <n>] [--corner <n>]
//!                   [--pair <k> [--toml]] [--json]               the robust run of the intersection of two faces
//! pm-testing robust --report <file.json>                        the text of the report of an earlier run
//!
//! pm-testing library fetch --data <directory>                    download the archives of the library and check them
//! pm-testing library verify --data <directory>                   check the archives of the library
//! pm-testing library run --data <directory> [--limit <n> | --unlimited] [--jobs <n>] [--out <directory>]
//!                         [--manifest <file>] [--ids <file>] [<id>…]
//!                                                                 build parts of the library and write the results
//! pm-testing library audit --data <directory> [--limit <n> | --unlimited] [--jobs <n>] [--out <directory>]
//!                         [--manifest <file>] [--ids <file>] [<id>…]
//!                                                                 also audit the shapes, write `<out>/audit.json`
//! ```
//!
//! The tests are the part tests and the tests of intersections below the directory of the parts; every command but
//! `new` takes both. A filter `<test>` is the whole name of a test or a directory of tests (`extrude` or `extrude/`
//! for every test below it), never the beginning of a name; without one every test counts. A filter that names no
//! test the command takes is a mistake on the command line, e.g. a misspelt name: the command ends with [`NOT_RUN`]
//! and names it, instead of reporting a run without tests.
//!
//! `new` writes the part and the expectations proposed from its result, which the author checks; the new test is
//! changed until it is approved. `approve` with filters also writes the snapshots of the tests they name that failed
//! only by counters above their tolerance, more work that the author approves as intended. `translate` builds the part
//! of a program as the library does, to start a test with `new` from a program written by hand; a feature that fails
//! ends the part, and the failure goes to standard error. `translate-fwpart` does the same for a file of the earlier
//! application that the earlier code base located (see [`pm_api::translation::translated`]): the part as far as the
//! translation went and the old feature it stopped at with the reason, or the assembly with a stop per part of it and
//! of the assembly itself; with `--measure` a line `measure` with the number, volume, area and centroid of the solids
//! of the part (of an assembly: of every occurrence that is not suppressed, at its placement) and the number and area
//! of its sheets as JSON, to compare the document with what the earlier kernel builds of the file. `run` writes one
//! line per test with its verdict, name and time, and below it every time and counter the test has a budget for, with
//! the budget, what failed and what changed; with `--json` it writes the report as JSON instead, for the development
//! server of the UI.
//! Counters above their budget fail a test in every run; times fail it only with `--perf`, on a machine kept quiet
//! for the measurement (see [`Timing`]): without it each time is measured once and a time above its budget is only
//! reported, so that a run before a commit does not depend on the load of the machine. The last line of `run` sums the
//! times of the features of the part tests, the measure of a whole run.
//! `run`, `approve`, `step` and `stl` run `--jobs` tests at a time, by default one per processor of the machine; the verdicts
//! do not depend on it. The times do, because tests that run beside each other share the machine: `--perf` runs one
//! test at a time and takes no other `--jobs`, and two sums of times compare only between runs with `--jobs 1`; the
//! last line names the number of tests at a time where it is more than one.
//! It ends with status 1 if a test failed, and with [`NOT_RUN`] if a command cannot run. Without `--parts` the tests
//! are those of the repository.
//!
//! Built with the feature `verify-special-cases`, `run` is the comparison run of the special cases: where an
//! operation, or the check at the end of a feature, takes a special case that has a check, it also computes the
//! general case, and a contradiction of the two fails the feature as a bug (`Internal.Inconsistent`). The models are
//! those of the plain run and the checks count into no counter of a feature, so that every test is expected
//! unchanged; a counter can come out lower where a check filled a cache the feature reads afterwards. The run is
//! slower than the plain one and no part of the gate. It also checks the index of names, as `--check-index` does.
//!
//! With `--check-index`, `run` and `approve` regenerate every part with the check of the index of names
//! ([`TestRunner::with_index_check`]): every lookup of a face, an edge or a vertex is compared with relating the
//! reference to every object of that kind of the state, and an object the index left out that the reference relates to
//! fails the feature as a bug (`Internal.Inconsistent`). The models and counters are those of the plain run.
//!
//! `calls` regenerates the part of every part test once with the trace at `Calls` (see [`IntersectionCall`]) and
//! writes, per kind (two surfaces, a curve and a surface), the number of calls, their total, median, 95th percentile
//! and longest time, the calls above the target of one call of the kind ([`SURFACE_SURFACE_TARGET`],
//! [`CURVE_SURFACE_TARGET`]) grouped by the kinds of the objects and the way, and the `--worst` slowest (by default
//! [`DEFAULT_WORST`]) with test, feature and counters; with `--json` every call as JSON instead, to compare two runs.
//! It judges nothing: it ends with status 0 once every part was read, [`NOT_RUN`] otherwise. The tests of
//! intersections are not part of it; they have times of their own, and a filter that names only such tests names none
//! for `calls`.
//!
//! `phases` regenerates the part of every part test once with the trace at `Spans` (see [`Phases`]) and writes, over
//! all features and per kind of feature (its name without its number, e.g. `Fillet`; [`feature_kind`]), the phases as
//! a tree of the paths of their spans: per path how often it was entered, its inclusive time, its exclusive time (the
//! inclusive time minus that of the spans directly inside it) and the share of the exclusive time in the time of the
//! features; the exclusive times sum to the time of the features. With `--json` the report as JSON instead, every path
//! per kind ([`PhaseReport`]). Like `calls` it judges nothing, ends with status 0 once every part was read and
//! [`NOT_RUN`] otherwise, and takes only the part tests.
//!
//! `open` opens the part of every part test as the UI does (see [`open_parts`]): one request per part, in a session of
//! its own, one part after the other, `--runs` times each (by default [`DEFAULT_OPEN_RUNS`]), with the meshes at
//! [`OPEN_CHORD`] and [`OPEN_ANGLE`]. It writes per part the median of the times, the beginning of the checksum of the
//! reply and the name, then the sum over all parts, their median, percentiles and largest, and the sum of every run;
//! with `--json` every part with all its times and the whole checksum. It measures the kernel as a whole and judges
//! nothing: status 0 once every part was opened with the same reply in every run, [`NOT_RUN`] otherwise. Release
//! builds only are meaningful, on a machine on which nothing else runs.
//!
//! `build` builds the part of every part test (reading the file and regenerating every feature, without checks or
//! tessellation) on `--jobs` threads (by default one per processor), parts side by side, the largest file first (see
//! [`build_parts`]). It writes the wall time, the sum of the times of the parts and the slowest parts; with `--json`
//! every part with its time. Status 0 once every part was read, [`NOT_RUN`] otherwise. Release builds only, on a
//! machine on which nothing else runs, are meaningful for the time; instructions counted with `perf stat` are not.
//! Counted on `--jobs 1` they include the idle threads of the pool of the kernel looking for work whenever a parallel
//! phase of a part wakes them; `RAYON_NUM_THREADS=1` runs the whole kernel on one thread and counts the work alone.
//!
//! `certify` proves the data of the curves of intersections in every part test (each edge whose curve is data of a
//! traced branch) and in every test of an intersection (each branch), knot interval by knot interval on each surface,
//! and measures them (test case N2, see [`pm_testing::Certification`]). It writes one line per test with its verdict
//! ([`pm_testing::CertificationVerdict`]: `FAILED` where an interval is measured above its proof, `no result` where the
//! intersection of the test fails, `no data` where the test has no interval of data, `unproven` where none of its intervals is
//! proven, `certified` otherwise), the counts, the intervals without a proof by reason, those above their tolerance
//! and the sides without data, and below it every interval measured above its proof; the last line sums them and
//! counts the tests per verdict. It ends with status 1 if an interval is measured above its proof, also where a test
//! could not be read, and the output names both; with [`NOT_RUN`] if a test cannot be read and nothing is measured
//! above its proof. It judges no snapshot: until the proof decides the refinement of tracing, the tolerance is only
//! reported.
//!
//! `robust` intersects random pairs of faces drawn from the seed and checks every result against what holds for every
//! pair (see [`pm_testing::robust`]): `--pairs` of them (by default [`robust::DEFAULT_PAIRS`]) on `--threads` (by
//! default one per processor), or with `--pair` the one pair of that index, whose file of a test of an intersection
//! `--toml` writes instead, to reproduce a finding. It writes the report as text, or with `--json` every pair as JSON,
//! and ends with status 1 if a pair has a finding. It runs outside the gate: the default run takes many minutes.
//! `--report` writes the text of a report an earlier run wrote with `--json`, e.g. the one a nightly run keeps.
//!
//! `library` works on the archives of the library in the directory `--data` (the directory of the data set, as the
//! manifest of the repository names its files). `fetch` downloads the files of the manifest that are not there yet
//! with the command line tool `hf` of Hugging Face and then checks them like `verify`. `run` builds the given parts,
//! or at most `--limit` of them spread evenly (by default [`library_run::DEFAULT_LIMIT`]), or with `--unlimited` all,
//! which takes very long; in `--jobs` worker processes (by default one per processor), merges the results into the
//! files of their chunks in `--out` (by default beside the selected manifest) and writes and prints the report. The
//! worker is the hidden command `library worker`. `--manifest` selects a different input/reference pair and defaults
//! its results to that manifest's directory, keeping original-model audits separate from processed-program audits.
//! `--ids` adds the ids in a file, separated by white space. `audit` selects parts like `run`, builds them in the same
//! workers (the hidden command `library audit-worker`) and audits their shapes (see [`pm_testing::audit`]): it writes
//! one object from id to audit into `audit.json` in `--out` and prints a report.
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

use std::collections::BTreeMap;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use pm_analysis::{AnalysisBodyRef, MassProperties};
use pm_protocol::testing::{PartTestReport, TimeCheck, Verdict};
use pm_testing::robust::{self, RobustOptions};
use pm_testing::{
    BugFiles, CallKind, CallSummary, Certification, CertificationVerdict, DEFAULT_OPEN_RUNS, DEFAULT_WORST,
    FeatureScriptTranslator, IntersectionCall, IntersectionTest, Library, LibraryAudit, LibraryManifest, LibraryResult,
    MANIFEST_FILE, PERF_MIN_TIME, PartTest, PhaseReport, SUBD_CASES, SUBD_PERF_CASES, SUBD_REFUSED, SketchSources,
    TestRunner, Timing, audit_report, build_parts, build_report, interop_cases, interop_part_file, open_parts,
    open_report, processors, repository_library, repository_parts, step_round_trip_report, step_round_trips,
    step_round_trips_agree, stl_export_report, stl_exports, stl_exports_agree, subd_case, subd_part_file,
    unmatched_filters,
};
#[cfg(doc)]
use pm_testing::{CURVE_SURFACE_TARGET, OPEN_ANGLE, OPEN_CHORD, SURFACE_SURFACE_TARGET};
#[cfg(doc)]
use pm_testing::{Phases, feature_kind};

mod library_run;

/// The allocator of the command line: the kernel allocates many small blocks, on every thread of the pool, and one
/// heap per thread without locks serves that faster than the allocator of the system.
#[global_allocator]
static ALLOCATOR: mimalloc::MiMalloc = mimalloc::MiMalloc;

/// The exit status of a command that could not run: a wrong command line, or tests, a part or archives that cannot be
/// read. Two, as tools such as `grep` and `diff` use it for trouble, so that a script tells it from the status 1 of a
/// run in which a test or a part failed.
const NOT_RUN: u8 = 2;

/// What the command line asks for.
enum Command {
    Run,
    Approve,
    List,
    New,
    Calls,
    Phases,
    Certify,
    Open,
    Build,
}

/// The command line.
struct Options {
    command: Command,
    json: bool,
    timing: Timing,
    parts: PathBuf,
    filters: Vec<String>,
    description: String,
    /// How many of the slowest calls `calls` lists per kind.
    worst: usize,
    /// How many tests `run` and `approve` run at a time.
    jobs: usize,
    /// How often `open` opens every part.
    runs: usize,
    /// Whether `run` and `approve` regenerate every part with the check of the index of names.
    checks_index: bool,
}

/// The number of jobs the option `--jobs` names with `value`.
///
/// # Errors
/// A text for the developer if the value is missing or no number of at least one.
fn jobs_of(value: Option<String>) -> Result<usize, String> {
    value
        .and_then(|n| n.parse().ok())
        .filter(|&jobs| jobs >= 1)
        .ok_or("--jobs needs a number of at least 1".to_string())
}

/// A sweep that writes the solids of the part tests as files of another system and judges them (`step`, `stl`): reads
/// `--jobs`, `--out` and the filters from `args`, runs `sweep` and prints its report.
///
/// # Returns
/// Success if every solid came out as promised, failure if one did not, [`NOT_RUN`] if the command line is wrong or the
/// tests cannot be read.
fn file_sweep(
    mut args: impl Iterator<Item = String>,
    sweep: impl FnOnce(&TestRunner, &[String], Option<&Path>) -> Result<(String, bool), String>,
) -> ExitCode {
    let (mut filters, mut out, mut jobs) = (Vec::new(), None, processors());
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--jobs" => match jobs_of(args.next()) {
                Ok(n) => jobs = n,
                Err(message) => {
                    eprintln!("{message}");
                    return ExitCode::from(NOT_RUN);
                }
            },
            "--out" => match args.next() {
                Some(directory) => out = Some(PathBuf::from(directory)),
                None => {
                    eprintln!("--out needs a directory");
                    return ExitCode::from(NOT_RUN);
                }
            },
            _ => filters.push(arg),
        }
    }
    // A bug while writing or reading is reported for its test; the hook would print it as well.
    std::panic::set_hook(Box::new(|_| {}));
    let runner = TestRunner::new(repository_parts(), Timing::Reported).with_jobs(jobs);
    match sweep(&runner, &filters, out.as_deref()) {
        Ok((report, agree)) => {
            print!("{report}");
            if agree { ExitCode::SUCCESS } else { ExitCode::FAILURE }
        }
        Err(message) => {
            eprintln!("{message}");
            ExitCode::from(NOT_RUN)
        }
    }
}

/// Reads the command line.
///
/// # Errors
/// A text for the developer if an option is unknown or its value missing.
fn options() -> Result<Options, String> {
    let mut options = Options {
        command: Command::Run,
        json: false,
        timing: Timing::Reported,
        parts: repository_parts(),
        filters: Vec::new(),
        description: String::new(),
        worst: DEFAULT_WORST,
        jobs: processors(),
        runs: DEFAULT_OPEN_RUNS,
        checks_index: false,
    };
    let mut jobs = None;
    let mut args = std::env::args().skip(1).peekable();
    match args.peek().map(String::as_str) {
        Some("run") => {
            args.next();
        }
        Some("approve") => {
            options.command = Command::Approve;
            args.next();
        }
        Some("list") => {
            options.command = Command::List;
            args.next();
        }
        Some("new") => {
            options.command = Command::New;
            args.next();
        }
        Some("certify") => {
            options.command = Command::Certify;
            args.next();
        }
        Some("calls") => {
            options.command = Command::Calls;
            args.next();
        }
        Some("phases") => {
            options.command = Command::Phases;
            args.next();
        }
        Some("open") => {
            options.command = Command::Open;
            args.next();
        }
        Some("build") => {
            options.command = Command::Build;
            args.next();
        }
        _ => {}
    }
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--json" => options.json = true,
            "--perf" => options.timing = Timing::Checked,
            "--check-index" => options.checks_index = true,
            "--jobs" => jobs = Some(jobs_of(args.next())?),
            "--parts" => options.parts = PathBuf::from(args.next().ok_or("--parts needs a directory")?),
            "--description" => options.description = args.next().ok_or("--description needs a text")?,
            "--runs" => {
                options.runs = args
                    .next()
                    .and_then(|n| n.parse().ok())
                    .filter(|&n| n >= 1)
                    .ok_or("--runs needs a number of at least 1")?;
            }
            "--worst" => {
                options.worst = args
                    .next()
                    .and_then(|n| n.parse().ok())
                    .ok_or("--worst needs a number")?;
            }
            other if other.starts_with("--") => {
                return Err(format!(
                    "unknown option {other}; usage: pm-testing [run|approve|list|new|calls|phases|certify|open|build] \
                     [--json] [--perf] [--check-index] [--jobs <n>] [--parts <directory>] [--description <text>] \
                     [--worst <n>] [--runs <n>] [<test or directory>…]"
                ));
            }
            _ => options.filters.push(arg),
        }
    }
    // A time is that of a test that runs alone: a run that checks times runs one test at a time.
    options.jobs = match (options.timing, jobs) {
        (Timing::Checked, None | Some(1)) => 1,
        (Timing::Checked, Some(_)) => return Err("--perf runs one test at a time: it takes no --jobs above 1".into()),
        (Timing::Reported, jobs) => jobs.unwrap_or(options.jobs),
    };
    Ok(options)
}

/// The text of a report of a run with `jobs` tests at a time: one line per test with its verdict, name and time, and
/// below it every time and counter with a budget, what failed and what changed; the part tests first. The last line
/// sums the times of the features and says how many tests ran at a time where it was more than one, because such
/// times are those of tests that shared the machine.
fn text(report: &PartTestReport, jobs: usize) -> String {
    let mut out = String::new();
    let lines = report
        .tests
        .iter()
        .map(|t| {
            (
                &t.test,
                t.verdict,
                &t.times,
                &t.counter_budgets,
                &t.failures,
                &t.changes,
            )
        })
        .chain(report.intersections.iter().map(|t| {
            (
                &t.test,
                t.verdict,
                &t.times,
                &t.counter_budgets,
                &t.failures,
                &t.changes,
            )
        }));
    let mut counts = [0usize; 3];
    for (test, verdict, times, counter_budgets, failures, changes) in lines {
        let (label, slot) = match verdict {
            Verdict::Unchanged => ("unchanged", 0),
            Verdict::Changed => ("changed  ", 1),
            Verdict::Failed => ("FAILED   ", 2),
        };
        counts[slot] += 1;
        let time: f64 = times.iter().map(|f| f.time).sum();
        out.push_str(&format!("{label} {test} ({time:.1} ms)\n"));
        for t in times {
            if let Some(budget) = t.budget {
                let check = match t.check {
                    TimeCheck::Unbudgeted => "no budget".to_string(),
                    TimeCheck::Debug => "not checked (debug)".to_string(),
                    TimeCheck::Short => format!("not checked (below {PERF_MIN_TIME} ms)"),
                    TimeCheck::Within => "within".to_string(),
                    TimeCheck::Over => "over budget (not checked without --perf)".to_string(),
                    TimeCheck::Exceeded => "EXCEEDED".to_string(),
                };
                out.push_str(&format!(
                    "    time: {} {:.1} ms, budget {budget} ms: {check}\n",
                    t.feature, t.time
                ));
            }
        }
        for c in counter_budgets {
            out.push_str(&format!("    budget: {} {} of {}\n", c.counter, c.count, c.budget));
        }
        for f in failures {
            out.push_str(&format!("    failed: {}\n", f.reason));
        }
        for c in changes {
            out.push_str(&format!("    changed: {c}\n"));
        }
    }
    let features: f64 = report.tests.iter().flat_map(|t| &t.times).map(|f| f.time).sum();
    let beside = if jobs > 1 {
        format!(", {jobs} tests at a time")
    } else {
        String::new()
    };
    out.push_str(&format!(
        "{} tests: {} unchanged, {} changed, {} failed; features of the part tests {features:.1} ms{beside}\n",
        counts.iter().sum::<usize>(),
        counts[0],
        counts[1],
        counts[2]
    ));
    out
}

/// Proves the data of the curves of intersections in the tests that match `filters` and writes one line per test with
/// its verdict, its violations below it, and a summary (see the module). Status 1 if an interval is measured above its
/// proof, whether or not every test was read; otherwise [`NOT_RUN`] if a test cannot be read.
fn certify(
    runner: &TestRunner,
    tests: &[PartTest],
    intersections: &[IntersectionTest],
    filters: &[String],
) -> ExitCode {
    let start = std::time::Instant::now();
    let parts = tests
        .iter()
        .filter(|t| t.matches(filters))
        .map(|t| (t.name.as_str(), runner.certify(t)));
    let ssi = intersections
        .iter()
        .filter(|t| t.matches(filters))
        .map(|t| (t.name.as_str(), runner.certify_intersection(t)));
    let mut all = Certification::default();
    let mut counts: BTreeMap<CertificationVerdict, usize> = BTreeMap::new();
    let mut unread = 0;
    for (name, result) in parts.chain(ssi) {
        match result {
            Ok(c) => {
                let verdict = c.verdict();
                let label = match verdict {
                    CertificationVerdict::Failed => "FAILED   ",
                    CertificationVerdict::IntersectionFails => "no result",
                    CertificationVerdict::NoData => "no data  ",
                    CertificationVerdict::Unproven => "unproven ",
                    CertificationVerdict::Certified => "certified",
                };
                *counts.entry(verdict).or_insert(0) += 1;
                println!("{label} {name}: {}", c.text());
                for v in &c.violations {
                    println!("    measured above the proof: {v}");
                }
                all.merge(c);
            }
            Err(reason) => {
                println!("NOT RUN   {name}: {reason}");
                unread += 1;
            }
        }
    }
    let count = |verdict: CertificationVerdict| counts.get(&verdict).copied().unwrap_or(0);
    println!(
        "all tests: {} ({:.1} s)\ntests: {} failed, {} whose intersection fails, {} without data, {} unproven, {} \
         certified, {} not run",
        all.text(),
        start.elapsed().as_secs_f64(),
        count(CertificationVerdict::Failed),
        count(CertificationVerdict::IntersectionFails),
        count(CertificationVerdict::NoData),
        count(CertificationVerdict::Unproven),
        count(CertificationVerdict::Certified),
        unread
    );
    // A violation is the finding of the check, and goes before a test that could not be read; the output names both.
    if !all.violations.is_empty() {
        ExitCode::FAILURE
    } else if unread > 0 {
        ExitCode::from(NOT_RUN)
    } else {
        ExitCode::SUCCESS
    }
}

/// Measures every call of an intersection in the part tests that match `filters` (see [`TestRunner::calls`]) and
/// writes the summary per kind, or with `json` every call as JSON.
///
/// # Errors
/// A text for the developer naming the first test whose part cannot be read.
fn calls(runner: &TestRunner, tests: &[PartTest], filters: &[String], json: bool, worst: usize) -> Result<(), String> {
    let mut calls: Vec<IntersectionCall> = Vec::new();
    for test in tests.iter().filter(|t| t.matches(filters)) {
        let measured = runner
            .calls(test)
            .map_err(|reason| format!("{}: {reason}", test.name))?;
        calls.extend(measured);
    }
    if json {
        println!("{}", serde_json::to_string(&calls).expect("the calls serialize"));
    } else {
        for kind in [CallKind::SurfaceSurface, CallKind::CurveSurface] {
            print!("{}", CallSummary::of(&calls, kind, worst).text());
        }
    }
    Ok(())
}

/// Measures the phases of every feature in the part tests that match `filters` (see [`TestRunner::phases`]) and
/// writes the tables over all features and per kind of feature, or with `json` the report as JSON.
///
/// # Errors
/// A text for the developer naming the first test whose part cannot be read.
fn phases(runner: &TestRunner, tests: &[PartTest], filters: &[String], json: bool) -> Result<(), String> {
    let mut report = PhaseReport::default();
    for test in tests.iter().filter(|t| t.matches(filters)) {
        let measured = runner
            .phases(test)
            .map_err(|reason| format!("{}: {reason}", test.name))?;
        for (feature, phases) in &measured {
            report.add(feature, phases);
        }
    }
    if json {
        println!("{}", serde_json::to_string(&report).expect("the phases serialize"));
    } else {
        print!("{}", report.text());
    }
    Ok(())
}

/// Opens the part of every part test that matches `filters` `runs` times (see [`open_parts`]) and writes the report,
/// or with `json` every part with all its times as JSON.
///
/// # Errors
/// A text for the developer naming the first test whose part cannot be read or opened, or whose reply differs between
/// two runs.
fn open(tests: &[PartTest], filters: &[String], runs: usize, json: bool) -> Result<(), String> {
    let matching: Vec<&PartTest> = tests.iter().filter(|t| t.matches(filters)).collect();
    let openings = open_parts(&matching, runs)?;
    if json {
        println!("{}", serde_json::to_string(&openings).expect("the openings serialize"));
    } else {
        print!("{}", open_report(&openings));
    }
    Ok(())
}

/// Builds the part of every part test that matches `filters` on `jobs` threads (see [`build_parts`]) and writes the
/// report with the `worst` slowest parts, or with `json` every part as JSON.
///
/// # Errors
/// A text for the developer naming the first test whose part cannot be read.
fn build(tests: &[PartTest], filters: &[String], jobs: usize, json: bool, worst: usize) -> Result<(), String> {
    let matching: Vec<&PartTest> = tests.iter().filter(|t| t.matches(filters)).collect();
    let report = build_parts(&matching, jobs)?;
    if json {
        println!("{}", serde_json::to_string(&report).expect("the report serializes"));
    } else {
        print!("{}", build_report(&report, worst));
    }
    Ok(())
}

/// The commands of the library, after `library`.
fn library(mut args: impl Iterator<Item = String>) -> Result<(), String> {
    let usage = "usage: pm-testing library fetch|verify|run|audit --data <directory> [--limit <n> | --unlimited] \
                 [--jobs <n>] [--out <directory>] [--manifest <file>] [--fonts <directory>] [--ids <file>] [<id>…]";
    let command = args.next().ok_or(usage)?;
    let (mut data, mut limit, mut unlimited, mut jobs) = (None, None, false, None);
    let (mut out, mut ids, mut fonts) = (None, Vec::new(), None);
    let mut manifest_path = repository_library().join(MANIFEST_FILE);
    while let Some(arg) = args.next() {
        let mut value = |what: &str| args.next().ok_or(format!("{arg} needs {what}"));
        match arg.as_str() {
            "--data" => data = Some(PathBuf::from(value("a directory")?)),
            "--out" => out = Some(PathBuf::from(value("a directory")?)),
            "--fonts" => fonts = Some(PathBuf::from(value("a directory")?)),
            "--manifest" => manifest_path = PathBuf::from(value("a file")?),
            "--limit" => limit = Some(value("a number")?.parse().map_err(|_| "--limit needs a number")?),
            "--ids" => {
                let path = value("a file")?;
                let text = std::fs::read_to_string(&path).map_err(|e| format!("cannot read {path}: {e}"))?;
                ids.extend(text.split_whitespace().map(str::to_string));
            }
            "--unlimited" => unlimited = true,
            "--jobs" => jobs = Some(value("a number")?.parse().map_err(|_| "--jobs needs a number")?),
            other if other.starts_with("--") => return Err(format!("unknown option {other}; {usage}")),
            _ => ids.push(arg),
        }
    }
    let data = data.ok_or(usage)?;
    // The fonts of texts are input data like the parts: by default the directory `fonts` beside the data.
    let fonts = fonts.unwrap_or_else(|| data.join("..").join(FONT_DIRECTORY));
    let manifest = LibraryManifest::read(&manifest_path)?;
    let out = out.unwrap_or_else(|| {
        manifest_path
            .parent()
            .unwrap_or_else(|| std::path::Path::new("."))
            .to_path_buf()
    });
    match command.as_str() {
        "fetch" => {
            let status = manifest
                .download(&data)
                .status()
                .map_err(|e| format!("cannot start hf, the downloader of Hugging Face: {e}"))?;
            if !status.success() {
                return Err(format!("the download ended with {status}"));
            }
            manifest.verify(&data)?;
            eprintln!("the archives in {} match the manifest", data.display());
            Ok(())
        }
        "verify" => {
            manifest.verify(&data)?;
            eprintln!("the archives in {} match the manifest", data.display());
            Ok(())
        }
        "worker" => library_run::worker(library_run::Job::Build, &manifest, &data, &fonts),
        "audit-worker" => library_run::worker(library_run::Job::Audit, &manifest, &data, &fonts),
        "run" | "audit" => {
            let all = Library::open(&manifest, &data)?.ids().to_vec();
            if unlimited && limit.is_some() {
                return Err(format!("--limit and --unlimited exclude each other; {usage}"));
            }
            let limit = (!unlimited).then(|| limit.unwrap_or(library_run::DEFAULT_LIMIT));
            if limit.is_none() && ids.is_empty() {
                eprintln!(
                    "WARNING: --unlimited builds all {} parts of the library. This takes very, very long: well over \
                     an hour even on many cores. Stop it with Ctrl+C; the results are written only at the end.",
                    all.len()
                );
            }
            let selected = library_run::select(&all, &ids, limit);
            let jobs = jobs.unwrap_or_else(|| std::thread::available_parallelism().map_or(1, |n| n.get()));
            let exe = std::env::current_exe().map_err(|e| format!("cannot find this program: {e}"))?;
            if command == "run" {
                let results: Vec<LibraryResult> = library_run::run(
                    library_run::Job::Build,
                    &exe,
                    &data,
                    &manifest_path,
                    &fonts,
                    selected,
                    jobs,
                );
                print!("{}", library_run::write(&out, &results)?);
            } else {
                let audits: Vec<LibraryAudit> = library_run::run(
                    library_run::Job::Audit,
                    &exe,
                    &data,
                    &manifest_path,
                    &fonts,
                    selected,
                    jobs,
                );
                let path = library_run::write_audits(&out, &audits)?;
                print!("{}", audit_report(&audits));
                eprintln!("the audits are in {}", path.display());
            }
            Ok(())
        }
        _ => Err(usage.to_string()),
    }
}

/// The command `robust`, after its name: runs the pairs and writes the report, or the file of one pair, as drawn or
/// under one of the rigid motions of its check R3.
///
/// # Errors
/// A text for the developer if an option is unknown, its value missing or the file of a pair cannot be written.
fn robust_run(mut args: impl Iterator<Item = String>) -> Result<bool, String> {
    let usage = "usage: pm-testing robust [--seed <n>] [--pairs <n>] [--threads <n>] [--grid <n>] [--placements <n>] \
                 [--corner <n>] [--pair <k> [--toml [--motion <j>]]] [--json] | --report <file.json>";
    let mut options = RobustOptions::default();
    let (mut json, mut toml) = (false, false);
    let mut motion = None;
    while let Some(arg) = args.next() {
        let mut number = || -> Result<usize, String> {
            args.next()
                .and_then(|n| n.parse().ok())
                .ok_or(format!("{arg} needs a number; {usage}"))
        };
        match arg.as_str() {
            "--seed" => options.seed = number()? as u64,
            "--pairs" => options.pairs = number()?,
            "--threads" => options.threads = number()?,
            "--grid" => options.grid = number()?,
            "--placements" => options.placements = number()?,
            "--corner" => options.corner = number()?,
            "--pair" => options.only = Some(number()?),
            "--json" => json = true,
            "--toml" => toml = true,
            "--motion" => motion = Some(number()?),
            "--report" => {
                let path = args.next().ok_or(format!("--report needs a file; {usage}"))?;
                let json = std::fs::read_to_string(&path).map_err(|e| format!("cannot read {path}: {e}"))?;
                let report: robust::RobustReport =
                    serde_json::from_str(&json).map_err(|e| format!("{path} is no report of a run: {e}"))?;
                print!("{}", robust::text(&report));
                return Ok(report.pairs.iter().all(|p| p.findings.is_empty()));
            }
            _ => return Err(format!("unknown option {arg}; {usage}")),
        }
    }
    if options.grid < 2 {
        return Err(format!("--grid needs at least 2 points; {usage}"));
    }
    if toml {
        let index = options
            .only
            .ok_or(format!("--toml writes the file of one pair, named by --pair; {usage}"))?;
        let test = match motion {
            Some(motion) => robust::moved_pair_test(options.seed, index, motion),
            None => robust::pair_test(options.seed, index),
        };
        print!("{}", test.text()?);
        return Ok(true);
    }
    if motion.is_some() {
        return Err(format!(
            "--motion names the motion of the file that --toml writes; {usage}"
        ));
    }
    // A bug of a pair is a finding of the report; the messages of the aborts would only drown it.
    std::panic::set_hook(Box::new(|_| {}));
    let report = robust::run(&options);
    if json {
        println!("{}", serde_json::to_string(&report).expect("a report serializes"));
    } else {
        print!("{}", robust::text(&report));
    }
    Ok(report.pairs.iter().all(|p| p.findings.is_empty()))
}

/// The directory in the temporary directory where `translate` writes the reproduction files of bugs.
const TRANSLATE_BUG_DIRECTORY: &str = "purrametric-translate-bugs";

/// The directory of the fonts of texts beside the data of the library, unless `--fonts` names another.
const FONT_DIRECTORY: &str = "fonts";

/// The part file of the program on standard input, up to and with the feature that fails, and how that feature failed.
///
/// # Errors
/// A text for the developer if the program cannot be read or translated.
fn translate() -> Result<(String, Option<String>), String> {
    let usage = "usage: pm-testing translate [--sketches <file>] [--fonts <directory>]";
    let mut args = std::env::args().skip(2);
    let (mut sketches, mut fonts) = (None, None);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--sketches" => {
                let path = args
                    .next()
                    .ok_or("translate --sketches requires a sketch-info JSON file")?;
                let json = std::fs::read_to_string(&path).map_err(|e| format!("cannot read {path}: {e}"))?;
                sketches = Some(SketchSources::read(&json)?);
            }
            "--fonts" => {
                fonts = Some(PathBuf::from(
                    args.next().ok_or("translate --fonts requires a directory")?,
                ))
            }
            _ => return Err(usage.to_string()),
        }
    }
    // Without a directory of fonts a text is unsupported, as its font is missing.
    let fonts: Box<dyn pm_font::FontSource> = match fonts {
        Some(directory) => Box::new(pm_font::FontDirectory::new(directory)),
        None => Box::new(pm_font::NoFonts),
    };
    let mut program = String::new();
    std::io::stdin()
        .read_to_string(&mut program)
        .map_err(|e| format!("cannot read the program from standard input: {e}"))?;
    let bugs = std::env::temp_dir().join(TRANSLATE_BUG_DIRECTORY);
    let sink = std::sync::Arc::new(BugFiles::new(bugs, "translate".to_string()));
    let translation = FeatureScriptTranslator { fonts: fonts.as_ref() }
        // Translating a program by hand needs no timeout, so the start of each feature is not reported.
        .translate_with_sketches(&program, sketches.as_ref(), sink, &mut |_| {})
        .map_err(|e| format!("the program cannot be translated: {e:?}"))?;
    Ok(written(translation))
}

/// The part file of a translation, and how the feature that ended it failed.
fn written(translation: pm_testing::Translation) -> (String, Option<String>) {
    let failure = translation
        .result
        .err()
        .map(|failure| format!("{} fails: {:?}", failure.feature_name.to_text(), failure.error));
    (pm_api::file::write_part(&translation.part), failure)
}

/// What bodies measure: the mass properties and the area of the solids, the number and the area of the sheets.
#[derive(Clone, Debug, Default)]
struct Measured {
    /// The mass properties of each solid.
    solids: Vec<MassProperties>,
    /// The area of the faces of the solids, in mm².
    solid_area: f64,
    /// The number of sheets.
    sheets: usize,
    /// The area of the faces of the sheets, in mm².
    sheet_area: f64,
}

impl Measured {
    /// What the bodies of `state` measure.
    ///
    /// # Errors
    /// The body whose integrals do not converge, as a text for the developer.
    ///
    /// # Cost
    /// That of [`AnalysisBodyRef::measure`] per body.
    fn of(state: &pm_features::State) -> Result<Measured, String> {
        let world = state.world();
        let mut measured = Measured::default();
        for &id in state.bodies() {
            let body = world.body(id);
            let measure = body
                .measure()
                .map_err(|error| format!("{} does not measure: {error:?}", body.name().to_text()))?;
            match measure.mass {
                Some(mass) => {
                    measured.solids.push(mass);
                    measured.solid_area += measure.area;
                }
                None => {
                    measured.sheets += 1;
                    measured.sheet_area += measure.area;
                }
            }
        }
        Ok(measured)
    }

    /// Adds what `other` measures, its solids carried by `motion`.
    fn add(&mut self, other: &Measured, motion: &pm_numerics::Transform) {
        self.solids
            .extend(other.solids.iter().map(|mass| mass.transformed(motion)));
        self.solid_area += other.solid_area;
        self.sheets += other.sheets;
        self.sheet_area += other.sheet_area;
    }

    /// As one JSON object: of the solids their number, their volume in mm³, the area of their faces in mm² and their
    /// common centroid; of the sheets their number and the area of their faces. The volume and the centroid are `null`
    /// where there is no solid.
    fn json(&self) -> serde_json::Value {
        let combined = MassProperties::combined(&self.solids);
        serde_json::json!({
            "solids": {
                "count": self.solids.len(),
                "volume": combined.map(|mass| mass.volume),
                "area": self.solid_area,
                "centroid": combined.map(|mass| [mass.centroid.x, mass.centroid.y, mass.centroid.z]),
            },
            "sheets": {"count": self.sheets, "area": self.sheet_area},
        })
    }
}

/// What the bodies of every occurrence of `document` that is not suppressed measure ([`Measured`]), each part
/// definition measured once and its solids carried by the pose of each occurrence: the sum of the volumes of the
/// components at their placements, and their common centroid.
///
/// # Preconditions
/// The document is regenerated.
///
/// # Errors
/// As [`Measured::of`].
///
/// # Cost
/// That of [`Measured::of`] per part definition, a transform per solid per occurrence.
fn measured_assembly(document: &pm_assembly::AssemblyDocument) -> Result<Measured, String> {
    let mut definitions: BTreeMap<pm_assembly::DefinitionId, Measured> = BTreeMap::new();
    let mut all = Measured::default();
    for occurrence in document.occurrences().list.iter().filter(|o| !o.suppressed) {
        let definition = occurrence.member.definition;
        let Some(state) = document.state(definition) else {
            continue;
        };
        let measured = match definitions.entry(definition) {
            std::collections::btree_map::Entry::Occupied(found) => found.into_mut(),
            std::collections::btree_map::Entry::Vacant(slot) => slot.insert(Measured::of(state)?),
        };
        all.add(measured, occurrence.pose.motion());
    }
    Ok(all)
}

/// The file of the located part or assembly file of the earlier application named on the command line: the part as
/// far as its translation went, or the assembly with every part as far as it went, and per translation that stopped
/// the old feature it stopped at with the reason (of a part of an assembly after its label); the notes of the
/// translation go to standard error, and with `--measure` before the file a line `measure` with what the bodies of the
/// part or of the occurrences of the assembly measure ([`Measured`], [`measured_assembly`]), or `measure failed` with
/// the reason, also where the kernel stops with a bug while it measures.
///
/// # Errors
/// A text for the developer if the file cannot be read or is refused as a whole.
fn translate_fwpart() -> Result<(String, Option<String>), String> {
    let usage = "usage: pm-testing translate-fwpart [--measure] <file.fwpart>";
    let mut args = std::env::args().skip(2).peekable();
    let measure = args.next_if(|arg| arg == "--measure").is_some();
    let (Some(path), None) = (args.next(), args.next()) else {
        return Err(usage.to_string());
    };
    let text = std::fs::read_to_string(&path).map_err(|e| format!("cannot read {path}: {e}"))?;
    let bugs = std::env::temp_dir().join(TRANSLATE_BUG_DIRECTORY);
    let sink = std::sync::Arc::new(BugFiles::new(bugs, "translate-fwpart".to_string()));
    let (document, report) =
        pm_api::translation::translated(&text, sink).map_err(|e| format!("the file cannot be translated: {e:?}"))?;
    for note in &report.notes {
        eprintln!("{note}");
    }
    let stops: Vec<String> = report
        .stops
        .iter()
        .map(|(part, stop)| {
            let cause = match &stop.cause {
                pm_fwpart::Cause::NotTranslated(error) => format!("not translated: {error:?}"),
                pm_fwpart::Cause::Failed(failure) => {
                    format!("{} fails: {:?}", failure.feature_name.to_text(), failure.error)
                }
            };
            let of_part = part
                .as_ref()
                .map_or(String::new(), |label| format!("the part {label} "));
            format!(
                "{of_part}stops at feature {} of {} ({}): {cause}",
                stop.position + 1,
                stop.position + 1 + stop.left,
                stop.id
            )
        })
        .collect();
    // A bug of the kernel in measuring must not hide where the translation stopped.
    let report_measure = |measuring: &dyn Fn() -> Result<Measured, String>| match std::panic::catch_unwind(
        std::panic::AssertUnwindSafe(measuring),
    ) {
        Ok(Ok(measured)) => eprintln!("measure {}", measured.json()),
        Ok(Err(reason)) => eprintln!("measure failed: {reason}"),
        Err(abort) => eprintln!(
            "measure failed: the kernel stopped with a bug while it measured: {}",
            described_abort(abort.as_ref())
        ),
    };
    let file = match document {
        pm_api::translation::TranslatedDocument::Part(part) => {
            if measure {
                report_measure(&|| Measured::of(part.current()));
            }
            pm_api::file::write_part(&part)
        }
        pm_api::translation::TranslatedDocument::Assembly(document) => {
            if measure {
                report_measure(&|| measured_assembly(&document));
            }
            pm_api::file::assembly::write_assembly(&document)
        }
    };
    Ok((file, (!stops.is_empty()).then(|| stops.join("\n"))))
}

/// What an abort of the kernel says, for a line of a report: of a raised bug its kind, its module, the objects it
/// names and the first line of its detail; of an abort of the language its message.
fn described_abort(abort: &(dyn std::any::Any + Send)) -> String {
    match abort.downcast_ref::<pm_errors::BugPayload>() {
        Some(bug) => format!(
            "{:?} in {:?} at {:?}: {}",
            bug.kind,
            bug.module,
            bug.objects,
            bug.detail.lines().next().unwrap_or_default()
        ),
        None => pm_errors::Bug::message(abort)
            .unwrap_or("an abort without a message")
            .to_string(),
    }
}

/// Writes the part file of a SubD part test on standard output: `pm-testing subd <case>` with a case of [`SUBD_CASES`],
/// [`SUBD_PERF_CASES`] or [`SUBD_REFUSED`] (the cage of a Subd feature alone) or of [`interop_cases`] (a part in which a
/// Body of a cage meets other features), to start a test with `new`.
fn report_subd() -> ExitCode {
    let mut args = std::env::args().skip(2);
    let case = match (args.next(), args.next()) {
        (Some(case), None) => case,
        _ => {
            eprintln!("usage: pm-testing subd <case>");
            return ExitCode::from(NOT_RUN);
        }
    };
    if let Some(file) = interop_part_file(&case) {
        print!("{file}");
        return ExitCode::SUCCESS;
    }
    match subd_case(&case) {
        Some((cage, faces)) => {
            print!("{}", subd_part_file(&cage, faces));
            ExitCode::SUCCESS
        }
        None => {
            let names: Vec<&str> = SUBD_CASES
                .iter()
                .copied()
                .chain(SUBD_PERF_CASES)
                .chain(SUBD_REFUSED.iter().map(|(name, _)| *name))
                .chain(interop_cases())
                .collect();
            eprintln!("{case} is no case; the cases are {}", names.join(", "));
            ExitCode::from(NOT_RUN)
        }
    }
}

/// Writes the part of a translation on standard output and its failure on standard error.
fn report_translation(result: Result<(String, Option<String>), String>) -> ExitCode {
    match result {
        Ok((part, failure)) => {
            print!("{part}");
            match failure {
                Some(message) => {
                    eprintln!("{message}");
                    ExitCode::FAILURE
                }
                None => ExitCode::SUCCESS,
            }
        }
        Err(message) => {
            eprintln!("{message}");
            ExitCode::FAILURE
        }
    }
}

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1).peekable();
    if args.peek().map(String::as_str) == Some("translate") {
        return report_translation(translate());
    }
    if args.peek().map(String::as_str) == Some("translate-fwpart") {
        return report_translation(translate_fwpart());
    }
    if args.peek().map(String::as_str) == Some("subd") {
        return report_subd();
    }
    if args.peek().map(String::as_str) == Some("step") {
        args.next();
        return file_sweep(args, |runner, filters, out| {
            step_round_trips(runner, filters, out)
                .map(|results| (step_round_trip_report(&results), step_round_trips_agree(&results)))
        });
    }
    if args.peek().map(String::as_str) == Some("stl") {
        args.next();
        return file_sweep(args, |runner, filters, out| {
            stl_exports(runner, filters, out).map(|results| (stl_export_report(&results), stl_exports_agree(&results)))
        });
    }
    if args.peek().map(String::as_str) == Some("robust") {
        args.next();
        return match robust_run(args) {
            Ok(true) => ExitCode::SUCCESS,
            Ok(false) => ExitCode::FAILURE,
            Err(message) => {
                eprintln!("{message}");
                ExitCode::from(NOT_RUN)
            }
        };
    }
    if args.peek().map(String::as_str) == Some("library") {
        args.next();
        return match library(args) {
            Ok(()) => ExitCode::SUCCESS,
            Err(message) => {
                eprintln!("{message}");
                ExitCode::from(NOT_RUN)
            }
        };
    }
    let options = match options() {
        Ok(options) => options,
        Err(message) => {
            eprintln!("{message}");
            return ExitCode::from(NOT_RUN);
        }
    };
    if let Command::New = options.command {
        let [name] = options.filters.as_slice() else {
            eprintln!("new needs the name of the test");
            return ExitCode::from(NOT_RUN);
        };
        let mut content = String::new();
        if let Err(error) = std::io::stdin().read_to_string(&mut content) {
            eprintln!("cannot read the part from standard input: {error}");
            return ExitCode::from(NOT_RUN);
        }
        return match TestRunner::new(options.parts.clone(), options.timing).create(name, &options.description, &content)
        {
            Ok(result) => {
                let report = PartTestReport {
                    tests: vec![result],
                    intersections: Vec::new(),
                };
                print!("{}", text(&report, 1));
                ExitCode::SUCCESS
            }
            Err(reason) => {
                eprintln!("{reason}");
                ExitCode::FAILURE
            }
        };
    }
    let (tests, intersections) = match (
        PartTest::discover(&options.parts),
        IntersectionTest::discover(&options.parts),
    ) {
        (Ok(tests), Ok(intersections)) => (tests, intersections),
        (Err(error), _) | (_, Err(error)) => {
            eprintln!("cannot read the tests in {}: {error:?}", options.parts.display());
            return ExitCode::from(NOT_RUN);
        }
    };
    // `calls`, `phases` and `open` measure only the part tests; every other command takes the tests of intersections
    // too.
    let names = tests.iter().map(|t| t.name.as_str());
    let unmatched = match options.command {
        Command::Calls | Command::Phases | Command::Open | Command::Build => unmatched_filters(&options.filters, names),
        Command::Run | Command::Approve | Command::List | Command::New | Command::Certify => unmatched_filters(
            &options.filters,
            names.chain(intersections.iter().map(|t| t.name.as_str())),
        ),
    };
    if !unmatched.is_empty() {
        eprintln!(
            "no test in {} is named or lies below: {}",
            options.parts.display(),
            unmatched.join(", ")
        );
        return ExitCode::from(NOT_RUN);
    }
    if let Command::List = options.command {
        for t in tests.iter().filter(|t| t.matches(&options.filters)) {
            println!("{}", t.name);
        }
        for t in intersections.iter().filter(|t| t.matches(&options.filters)) {
            println!("{}", t.name);
        }
        return ExitCode::SUCCESS;
    }
    let runner = TestRunner::new(options.parts.clone(), options.timing);
    let runner = if options.checks_index {
        runner.with_index_check()
    } else {
        runner
    };
    if let Command::Calls = options.command {
        return match calls(&runner, &tests, &options.filters, options.json, options.worst) {
            Ok(()) => ExitCode::SUCCESS,
            Err(message) => {
                eprintln!("{message}");
                ExitCode::from(NOT_RUN)
            }
        };
    }
    if let Command::Phases = options.command {
        return match phases(&runner, &tests, &options.filters, options.json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(message) => {
                eprintln!("{message}");
                ExitCode::from(NOT_RUN)
            }
        };
    }
    if let Command::Certify = options.command {
        return certify(&runner, &tests, &intersections, &options.filters);
    }
    if let Command::Build = options.command {
        return match build(&tests, &options.filters, options.jobs, options.json, options.worst) {
            Ok(()) => ExitCode::SUCCESS,
            Err(message) => {
                eprintln!("{message}");
                ExitCode::from(NOT_RUN)
            }
        };
    }
    if let Command::Open = options.command {
        return match open(&tests, &options.filters, options.runs, options.json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(message) => {
                eprintln!("{message}");
                ExitCode::from(NOT_RUN)
            }
        };
    }
    let runner = runner.with_jobs(options.jobs);
    let report = runner.run_all(&tests, &intersections, &options.filters);
    if options.json {
        println!("{}", serde_json::to_string(&report).expect("a report serializes"));
    } else {
        print!("{}", text(&report, runner.jobs()));
    }
    if let Command::Approve = options.command {
        match runner.approve(&report, !options.filters.is_empty()) {
            Ok(n) => eprintln!("{n} snapshots written"),
            Err(error) => {
                eprintln!("cannot write a snapshot: {error}");
                return ExitCode::FAILURE;
            }
        }
    }
    let failed = report.tests.iter().map(|t| t.verdict);
    if failed
        .chain(report.intersections.iter().map(|t| t.verdict))
        .any(|v| v == Verdict::Failed)
    {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}
