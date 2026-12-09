//! The bench of the fits of blend surfaces: regenerates every part with a fillet and reports per part the time of the
//! regeneration (the median of several runs with the trace off), the Newton solves and fits counted in a run with the
//! trace at `Spans`, and the spans of the fits of the procedural blend surfaces of the result over their edges, with
//! the sums over all parts. Times depend on the machine and its load; the ratios within one run and the counters are
//! what compares.
//!
//! ```text
//! fit_bench <directory of the parts> [filter]
//! ```
//!
//! Only parts whose name holds `filter` run, if it is given. The environment variable `RUNS` sets the number of timed
//! runs per part.
#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "a tool for measuring: it reports runs and decides nothing of the kernel"
    )
)]

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Instant;

use pm_api::file::read_part;
use pm_api::{TraceLevel, TraceRecord, TraceSink, monotonic_clock};
use pm_features::Part;
use pm_geometry::{Surface, SurfaceEval};
use pm_numerics::{Box2, Vec2};
use pm_testing::BugFiles;
use pm_trace::Counter;

/// The timed runs per part without `RUNS`: an odd number, so that the median is one of them.
const DEFAULT_RUNS: usize = 5;

/// The records of the trace of one regeneration.
#[derive(Default)]
struct Records(Vec<TraceRecord>);

impl TraceSink for Records {
    fn write(&mut self, record: TraceRecord) {
        self.0.push(record);
    }
}

/// The parts below `dir`, recursively.
fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = fs::read_dir(dir) else { return };
    for e in entries.flatten() {
        let p = e.path();
        if p.is_dir() {
            walk(&p, out);
        } else if p.to_string_lossy().ends_with(".part.json") {
            out.push(p);
        }
    }
}

/// The part of `content`, restored and ready to regenerate.
fn restored(content: &str) -> Part {
    let opened = read_part(content, &pm_font::NoFonts).expect("a part of the tests reads");
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-fit-bench"),
        "bench".to_string(),
    ));
    Part::restore(
        sink,
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables of the part apply")
}

/// What one part measures.
struct Measured {
    millis: f64,
    newton: u64,
    fits: u64,
    spans: usize,
    blends: usize,
    built: bool,
}

/// The measurement of one part: `runs` regenerations with the trace off, timed, then one at `Spans` for the counters
/// and the spans of the procedural blends of the result.
fn measure(content: &str, runs: usize) -> Measured {
    let mut times: Vec<f64> = (0..runs)
        .map(|_| {
            let mut part = restored(content);
            let start = Instant::now();
            let _ = part.regenerate(0);
            start.elapsed().as_secs_f64() * 1e3
        })
        .collect();
    times.sort_by(f64::total_cmp);
    let mut part = restored(content);
    let records = Arc::new(Mutex::new(Records::default()));
    part.set_trace(TraceLevel::Spans, Some(records.clone()), monotonic_clock);
    let built = part.regenerate(0).is_ok();
    part.set_trace(TraceLevel::Off, None, monotonic_clock);
    let records = std::mem::take(&mut records.lock().unwrap_or_else(PoisonError::into_inner).0);
    let count = |c: Counter| records.iter().map(|r| r.counters.get(c)).sum::<u64>();
    let (mut spans, mut blends) = (0, 0);
    let state = part.current();
    for &b in state.bodies() {
        for face in state.world().body(b).faces() {
            if let Surface::Blend(blend) = face.surface() {
                let (t0, t1) = blend.range();
                let (us, _) = blend.spans(Box2::new(Vec2::new(t0, 0.0), Vec2::new(t1, 0.0)));
                spans += us.len() - 1;
                blends += 1;
            }
        }
    }
    Measured {
        millis: times[times.len() / 2],
        newton: count(Counter::NewtonSolves),
        fits: count(Counter::Fits),
        spans,
        blends,
        built,
    }
}

fn main() {
    let mut args = std::env::args().skip(1);
    let parts = PathBuf::from(args.next().expect("the directory of the parts"));
    let filter = args.next();
    let runs = std::env::var("RUNS")
        .ok()
        .and_then(|r| r.parse().ok())
        .unwrap_or(DEFAULT_RUNS);
    let mut files = Vec::new();
    walk(&parts, &mut files);
    files.sort();
    let files: Vec<(String, String)> = files
        .into_iter()
        .filter_map(|f| {
            let content = fs::read_to_string(&f).ok()?;
            let name = f
                .strip_prefix(&parts)
                .unwrap_or(&f)
                .to_string_lossy()
                .replace(".part.json", "");
            let wanted = filter.as_ref().is_none_or(|w| name.contains(w.as_str()));
            (wanted && content.contains("\"fillet\"")).then_some((name, content))
        })
        .collect();
    println!("part\tms\tnewton\tfits\tspans\tblends\tbuilt");
    let (mut ms, mut newton, mut fits, mut spans, mut blends) = (0.0, 0, 0, 0, 0);
    for (name, content) in &files {
        let m = measure(content, runs);
        println!(
            "{name}\t{:.1}\t{}\t{}\t{}\t{}\t{}",
            m.millis, m.newton, m.fits, m.spans, m.blends, m.built
        );
        ms += m.millis;
        newton += m.newton;
        fits += m.fits;
        spans += m.spans;
        blends += m.blends;
    }
    println!(
        "sum ({} parts)\t{ms:.1}\t{newton}\t{fits}\t{spans}\t{blends}\t",
        files.len()
    );
}
