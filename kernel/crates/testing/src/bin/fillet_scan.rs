//! The failure scan: runs every part with a fillet over a range of radii and writes the outcome of each run, to find
//! failures nobody looked for. An outcome `Internal.*` is a bug of the kernel, every other failure a candidate for a
//! case of the catalog.
//!
//! ```text
//! fillet_scan <directory of the parts> <output file>
//! ```
//!
//! The environment variable `MIXED` gives every edge of a set a radius of its own.
#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "a tool for the documentation: it sizes drawings and reports runs, and decides nothing of the kernel"
    )
)]

use std::fs;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use pm_api::errors::error_view;
use pm_api::file::read_part;
use pm_api::names::NameTable;
use pm_features::{Feature, FilletFeature, FilletSet, Part};
use pm_testing::BugFiles;

/// The factors on the radius of a part: from next to nothing over the radius itself to far beyond what fits, closer
/// together around 1, where most limits lie.
const MULTIPLIERS: [f64; 16] = [
    1e-6, 0.02, 0.1, 0.25, 0.5, 0.75, 0.9, 1.0, 1.1, 1.25, 1.5, 2.0, 3.0, 5.0, 10.0, 30.0,
];

/// The factors on the radii of the edges of a set with `MIXED`: different enough to give steps between neighbours.
const MIXED_FACTORS: [f64; 5] = [0.6, 1.0, 1.5, 0.8, 1.25];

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

fn run(content: &str, radius_of: impl Fn(f64) -> f64) -> Option<(f64, String)> {
    let mut opened = read_part(content).ok()?;
    let at = opened.features.iter().rposition(|f| matches!(f, Feature::Fillet(_)))?;
    let old = opened.features[at].clone();
    let Feature::Fillet(f) = &old else { return None };
    let first = f.sets().first()?.radius;
    let mixed = std::env::var("MIXED").is_ok();
    let sets: Vec<FilletSet> = if mixed {
        let mut k = 0usize;
        f.sets()
            .iter()
            .flat_map(|s| {
                s.targets
                    .iter()
                    .map(|t| {
                        k += 1;
                        FilletSet {
                            targets: vec![t.clone()],
                            radius: radius_of(s.radius) * MIXED_FACTORS[k % MIXED_FACTORS.len()],
                        }
                    })
                    .collect::<Vec<_>>()
            })
            .collect()
    } else {
        f.sets()
            .iter()
            .map(|s| FilletSet {
                radius: radius_of(s.radius),
                ..s.clone()
            })
            .collect()
    };
    let mut changed = Feature::Fillet(FilletFeature::new(f.header().name().clone(), sets, f.propagate()));
    changed.adopt_settings(&old);
    opened.features[at] = changed;
    opened.rollback = at + 1;
    let sink = Arc::new(BugFiles::new(std::env::temp_dir().join("pm-scan"), "scan".to_string()));
    let mut part = Part::restore(sink, opened.features, opened.rollback, opened.counters);
    let result = catch_unwind(AssertUnwindSafe(|| part.regenerate(0)));
    let code = match result {
        Ok(Ok(())) => "Built".to_string(),
        Ok(Err(failure)) => {
            let code = error_view(&failure.error, &mut NameTable::new()).code;
            if failure.feature == at {
                code
            } else {
                format!("before:{code}")
            }
        }
        Err(_) => "Panic".to_string(),
    };
    Some((radius_of(first), code))
}

fn main() {
    std::panic::set_hook(Box::new(|_| {}));
    let mut args = std::env::args().skip(1);
    let parts = PathBuf::from(args.next().expect("parts"));
    let out_path = args.next().expect("output");
    let mut files = Vec::new();
    walk(&parts, &mut files);
    files.sort();
    files.retain(|f| !f.to_string_lossy().contains("/perf/"));
    let files: Vec<(PathBuf, String)> = files
        .into_iter()
        .filter_map(|f| {
            let c = fs::read_to_string(&f).ok()?;
            c.contains("\"fillet\"").then_some((f, c))
        })
        .collect();
    eprintln!("{} parts", files.len());
    let next = AtomicUsize::new(0);
    let lines = Mutex::new(Vec::new());
    std::thread::scope(|s| {
        for _ in 0..12 {
            s.spawn(|| {
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some((path, content)) = files.get(i) else { break };
                    let name = path
                        .strip_prefix(&parts)
                        .unwrap_or(path)
                        .to_string_lossy()
                        .replace(".part.json", "");
                    for m in MULTIPLIERS {
                        let start = Instant::now();
                        if let Some((r, code)) = run(content, |x| x * m) {
                            let ms = start.elapsed().as_secs_f64() * 1e3;
                            lines
                                .lock()
                                .expect("lock")
                                .push(format!("{code}\t{name}\t{m}\t{r}\t{ms:.0}"));
                            if ms > 20000.0 {
                                break;
                            }
                        }
                    }
                }
            });
        }
    });
    let mut lines = lines.into_inner().expect("lock");
    lines.sort();
    fs::write(out_path, lines.join("\n")).expect("write");
}
