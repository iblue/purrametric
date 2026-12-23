//! The bench of the checks and the solves of an assembly: opens an assembly file and times what a user waits for on it,
//! with the work it took and a checksum of the result, by which two builds compare.
//!
//! ```text
//! assembly_bench interference <assembly file> [contacts]
//! assembly_bench move <assembly file> <label of a component> <degrees>
//! ```
//!
//! `interference` checks every occurrence with a new cache per run, then once more from the cache; with `contacts` the
//! pairs that only touch are listed too. `move` turns the first component of the root whose definition has the label
//! about the z axis of the root by the angle per step, each step from the last, and solves the mates as a request that
//! moves a component does. `RUNS` sets the number of runs or steps, `PM_THREADS` the threads of the kernel (1 is how a
//! page without threads runs it), and with `LIST` set every pair or pose is printed.
//!
//! The times depend on the machine and its load. The work does not: the pairs the boolean classified, the steps of
//! Gauss-Newton and the evaluations of surfaces. The checksum is over the text of every pair or pose, whose numbers
//! are written so that different bits give different texts.
#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "a tool for measuring: it reports runs and decides nothing of the kernel"
    )
)]

use std::fs;
use std::sync::Arc;
use std::time::{Duration, Instant};

use pm_api::file::assembly::read_assembly;
use pm_assembly::{AssemblyDocument, InterferenceOptions, Pose};
use pm_numerics::{Transform, Vec3};
use pm_operations::InterferenceCache;
use pm_testing::BugFiles;
use pm_trace::{Counter, Span, Trace, TraceItem, TraceLevel, TraceRecord, monotonic_clock};
use sha2::{Digest, Sha256};

/// The runs without `RUNS`: an odd number, so that the median is one of them.
const DEFAULT_RUNS: usize = 5;

/// The bytes of the checksum that are printed: enough that two results that differ show it.
const CHECKSUM_BYTES: usize = 8;

/// The assembly in the file `path`, regenerated.
fn opened(path: &str) -> AssemblyDocument {
    let content = fs::read_to_string(path).expect("the assembly file reads");
    let bugs = std::env::temp_dir().join("pm-assembly-bench");
    let sink = Arc::new(BugFiles::new(bugs, "bench".to_string()));
    let mut document = read_assembly(&content, &pm_font::NoFonts, sink).expect("an assembly file");
    document.regenerate();
    document
}

/// Prints `lines` where `LIST` is set, and the beginning of the checksum over them.
fn report(lines: &[String]) {
    let mut hash = Sha256::new();
    for line in lines {
        if std::env::var_os("LIST").is_some() {
            println!("{line}");
        }
        hash.update(line.as_bytes());
        hash.update(b"\n");
    }
    let digits: String = hash.finalize()[..CHECKSUM_BYTES]
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    println!("checksum {digits} over {} lines", lines.len());
}

/// Prints the median and the largest of `times`.
fn summary(what: &str, mut times: Vec<Duration>) {
    times.sort_unstable();
    let largest = times.last().expect("a run");
    println!("{what}: median {:?}, largest {largest:?}", times[times.len() / 2]);
}

/// The recording of `body` at the level at which the work is counted.
fn counted(body: impl FnOnce()) -> TraceRecord {
    let ((), record) = Trace::record(TraceLevel::Spans, "bench".to_string(), monotonic_clock, body);
    record.expect("recorded")
}

/// Times the check of every occurrence of `document`.
fn check(document: &AssemblyDocument, contacts: bool, runs: usize) {
    let options = InterferenceOptions {
        contacts,
        ..InterferenceOptions::default()
    };
    let checked = |cache: &mut InterferenceCache| {
        document
            .interference(&[], options, cache)
            .expect("an empty scope names no lost path")
    };
    let mut cache = InterferenceCache::default();
    let times = (0..runs)
        .map(|_| {
            cache = InterferenceCache::default();
            let start = Instant::now();
            checked(&mut cache);
            start.elapsed()
        })
        .collect();
    summary("a new cache", times);
    let start = Instant::now();
    let found = checked(&mut cache);
    println!("from the cache: {:?}", start.elapsed());
    let record = counted(|| {
        checked(&mut InterferenceCache::default());
    });
    let classified = record
        .entries
        .iter()
        .filter(|entry| matches!(entry.item, TraceItem::Begin(Span::SharedRegion)))
        .count();
    println!(
        "{} solids, {} pairs listed, {classified} classified by the boolean, {} evaluations of surfaces",
        found.solids.len(),
        found.pairs.len(),
        record.counters.get(Counter::SurfaceEvaluations)
    );
    report(&found.pairs.iter().map(|pair| format!("{pair:?}")).collect::<Vec<_>>());
}

/// Times `steps` steps of the turn of the component labelled `label` by `degrees` each.
fn turn(mut document: AssemblyDocument, label: &str, degrees: f64, steps: usize) {
    let name = document
        .root_assembly()
        .components()
        .iter()
        .find(|c| document.definition(c.definition).label == label)
        .unwrap_or_else(|| panic!("a component of the root is labelled {label:?}"))
        .name
        .clone();
    let turn = Pose::new(Transform::from_rotation(Vec3::Z, degrees.to_radians()));
    let step = |document: &mut AssemblyDocument| {
        let pose = document.component(&name).expect("found above").pose;
        document
            .move_by_mates(&name, pose.then(&turn))
            .expect("a pose in the model space");
        document.regenerate();
    };
    let record = counted(|| step(&mut document.clone()));
    let mut times = Vec::with_capacity(steps);
    for _ in 0..steps {
        let start = Instant::now();
        step(&mut document);
        times.push(start.elapsed());
    }
    summary("a step", times);
    println!(
        "{} steps of Gauss-Newton in the first",
        record.counters.get(Counter::GaussNewtonSteps)
    );
    let poses = document.occurrences().list;
    report(
        &poses
            .iter()
            .map(|o| format!("{:?}", o.pose.motion()))
            .collect::<Vec<_>>(),
    );
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let runs = std::env::var("RUNS")
        .ok()
        .and_then(|runs| runs.parse().ok())
        .filter(|&runs| runs > 0)
        .unwrap_or(DEFAULT_RUNS);
    match args.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        ["interference", file] => check(&opened(file), false, runs),
        ["interference", file, "contacts"] => check(&opened(file), true, runs),
        ["move", file, label, degrees] => {
            let degrees = degrees.parse().expect("the angle of a step in degrees");
            turn(opened(file), label, degrees, runs);
        }
        _ => panic!("interference <assembly file> [contacts], or move <assembly file> <label> <degrees>"),
    }
}
