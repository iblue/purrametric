//! The text of a report of the robust run: what the run was asked and how long it took, then per check of the module
//! [`crate::robust`] its counts, then every finding and every change of R4 with its pair. Counts are shares of the
//! pairs of the run; nothing depends on the order in which the threads finished, since the pairs are sorted by index.

use std::collections::BTreeMap;
use std::fmt::Write;

use super::{Check, Class, Family, Outcome, PENDING, PairResult, RUN_TARGET_SECONDS, RobustReport, TIME_FACTOR};

/// Nanoseconds per millisecond, for the times of the text.
const NANOS_PER_MILLI: f64 = 1e6;

/// Per cent of a share.
const PERCENT: f64 = 100.0;

/// `n` of `of` with its share in per cent.
fn share(n: usize, of: usize) -> String {
    let percent = if of == 0 { 0.0 } else { PERCENT * n as f64 / of as f64 };
    format!("{n} ({percent:.1} %)")
}

/// The counts of `keys`, in their order.
fn counts<K: Ord>(keys: impl IntoIterator<Item = K>) -> BTreeMap<K, usize> {
    let mut counts = BTreeMap::new();
    for k in keys {
        *counts.entry(k).or_insert(0) += 1;
    }
    counts
}

/// The counts of `counts` as `key n (x %)` of `of`, separated by commas; `none` without any.
fn listed<K: std::fmt::Display>(counts: &BTreeMap<K, usize>, of: usize) -> String {
    if counts.is_empty() {
        return "none".to_string();
    }
    counts
        .iter()
        .map(|(k, n)| format!("{k} {}", share(*n, of)))
        .collect::<Vec<_>>()
        .join(", ")
}

/// The name of an outcome for the counts: `intersected`, `no common region`, or the kind of its error or bug.
fn outcome_name(o: &Outcome) -> String {
    match o {
        Outcome::NotAsked => "not asked".to_string(),
        Outcome::Intersected(_) => "intersected".to_string(),
        Outcome::Failed(kind) => kind.clone(),
        Outcome::Bug(kind) => format!("bug {kind}"),
    }
}

/// The reasons of the undecided regions of an outcome.
fn reasons(o: &Outcome) -> &[String] {
    match o {
        Outcome::Intersected(reasons) => reasons,
        Outcome::NotAsked | Outcome::Failed(_) | Outcome::Bug(_) => &[],
    }
}

/// The pair `p` in a few words: its index and families.
fn named(p: &PairResult) -> String {
    format!("pair {} ({:?} × {:?})", p.index, p.families[0], p.families[1])
}

/// The text of the report `report`.
pub fn text(report: &RobustReport) -> String {
    let mut out = String::new();
    let pairs = &report.pairs;
    let n = pairs.len();
    let o = &report.options;
    let _ = writeln!(
        out,
        "robust run of {n} pairs, seed {}, {} threads, grid {} × {}, {} rigid motions, R5 on the first {} pairs: {:.1} s \
         (the target of 10 000 pairs is {RUN_TARGET_SECONDS} s on 16 threads)",
        o.seed, o.threads, o.grid, o.grid, o.placements, o.corner, report.seconds
    );

    let _ = writeln!(out, "\nR1");
    let _ = writeln!(
        out,
        "  families: {}",
        listed(
            &counts(pairs.iter().flat_map(|p| p.families.map(|f| format!("{f:?}")))),
            2 * n
        )
    );
    let _ = writeln!(
        out,
        "  faces: {}",
        listed(&counts(pairs.iter().map(|p| outcome_name(&p.faces))), n)
    );
    let _ = writeln!(
        out,
        "  surfaces: {}",
        listed(&counts(pairs.iter().map(|p| outcome_name(&p.surfaces))), n)
    );
    let with_region = |p: &PairResult| !reasons(&p.surfaces).is_empty();
    let _ = writeln!(
        out,
        "  pairs with an undecided region of the surfaces: {}; by reason: {}",
        share(pairs.iter().filter(|p| with_region(p)).count(), n),
        listed(&counts(pairs.iter().flat_map(|p| reasons(&p.surfaces).to_vec())), n)
    );
    let _ = writeln!(
        out,
        "  pairs whose faces drop a region beside them: {}",
        share(pairs.iter().filter(|p| !reasons(&p.faces).is_empty()).count(), n)
    );
    for family in Family::ALL {
        let of: Vec<&PairResult> = pairs.iter().filter(|p| p.families.contains(&family)).collect();
        let _ = writeln!(
            out,
            "  {family:?}: {} pairs, with a region {}; by reason: {}; faces: {}",
            of.len(),
            share(of.iter().filter(|p| with_region(p)).count(), of.len()),
            listed(&counts(of.iter().flat_map(|p| reasons(&p.surfaces).to_vec())), of.len()),
            listed(&counts(of.iter().map(|p| outcome_name(&p.faces))), of.len())
        );
    }

    let violated = |check: Check| {
        pairs
            .iter()
            .filter(|p| p.findings.iter().any(|f| f.check == check))
            .count()
    };
    let checked = |test: &dyn Fn(&PairResult) -> bool| pairs.iter().filter(|p| test(p)).count();
    let _ = writeln!(out, "\nchecks: pairs checked, pairs violating");
    let lines: [(&str, usize, Check); 7] = [
        ("S13 symmetry", checked(&|p| p.checked.symmetry), Check::Symmetry),
        ("reflection", checked(&|p| p.checked.reflection), Check::Reflection),
        (
            "S14 divisibility",
            checked(&|p| p.checked.divisibility),
            Check::Divisibility,
        ),
        ("R2 sampling", checked(&|p| p.checked.sampling), Check::Sampling),
        ("R3 rigid motions", checked(&|p| p.checked.motions > 0), Check::Motion),
        ("R5 corner", checked(&|p| p.checked.corner), Check::Corner),
        ("R1 error instead of a region", n, Check::Error),
    ];
    for (name, checked, check) in lines {
        let _ = writeln!(out, "  {name}: {checked}, {}", share(violated(check), checked));
    }
    for check in [Check::Bug, Check::Sheets, Check::Aborted] {
        let _ = writeln!(out, "  {check:?}: {}", share(violated(check), n));
    }
    for (name, waits) in PENDING {
        let _ = writeln!(out, "  {name}: not checked, waits for {waits}");
    }
    let disturbed = checked(&|p| p.checked.disturbances > 0);
    let _ = writeln!(
        out,
        "  R4 disturbances (reported, not judged): {disturbed} pairs, changed {}; by disturbance: {}",
        share(pairs.iter().filter(|p| !p.changes.is_empty()).count(), disturbed),
        listed(
            &counts(
                pairs
                    .iter()
                    .flat_map(|p| p.changes.iter().map(|c| format!("{:?}", c.disturbance)))
            ),
            disturbed
        )
    );

    let _ = writeln!(
        out,
        "\nR6 time of the faces per class (under the load of the run on {} threads)",
        o.threads
    );
    for class in Class::ALL {
        let mut times: Vec<u64> = pairs.iter().filter(|p| p.class == class).map(|p| p.nanos).collect();
        times.sort_unstable();
        let limit = TIME_FACTOR * class.target();
        let over: Vec<&PairResult> = pairs.iter().filter(|p| p.class == class && p.nanos > limit).collect();
        let ms = |t: Option<&u64>| t.map_or(0.0, |&t| t as f64 / NANOS_PER_MILLI);
        let _ = writeln!(
            out,
            "  {class:?}: {} pairs, median {:.2} ms, max {:.2} ms, over {TIME_FACTOR} × the target of {:.1} ms: {}{}",
            times.len(),
            ms(times.get(times.len() / 2)),
            ms(times.last()),
            class.target() as f64 / NANOS_PER_MILLI,
            share(over.len(), times.len()),
            if over.is_empty() {
                String::new()
            } else {
                let mut slowest = over.clone();
                slowest.sort_by_key(|p| std::cmp::Reverse(p.nanos));
                let worst: Vec<String> = slowest
                    .iter()
                    .take(SLOWEST)
                    .map(|p| format!("{} {:.1} ms", p.index, p.nanos as f64 / NANOS_PER_MILLI))
                    .collect();
                format!(" (slowest pairs: {})", worst.join(", "))
            }
        );
    }

    let findings: usize = pairs.iter().map(|p| p.findings.len()).sum();
    let _ = writeln!(out, "\nfindings: {findings}");
    for p in pairs {
        for f in &p.findings {
            let _ = writeln!(out, "  {} {:?}: {}", named(p), f.check, f.detail);
        }
    }
    let changes: usize = pairs.iter().map(|p| p.changes.len()).sum();
    let _ = writeln!(out, "\nchanges under disturbances (R4): {changes}");
    for p in pairs {
        for c in &p.changes {
            let _ = writeln!(out, "  {} {:?}: {} → {}", named(p), c.disturbance, c.from, c.to);
        }
    }
    let _ = writeln!(out, "\n{n} pairs, {findings} findings, seed {}", o.seed);
    out
}

/// How many of the slowest pairs of a class above three times its target the text names.
const SLOWEST: usize = 10;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::robust::{Change, Checked, Disturbance, Finding, RobustOptions};

    /// A pair of the families `families` with the time `nanos`, the surfaces `surfaces` and the findings `findings`.
    fn pair(index: usize, families: [Family; 2], nanos: u64, surfaces: Outcome, findings: Vec<Finding>) -> PairResult {
        PairResult {
            index,
            families,
            class: Class::of(families),
            nanos,
            outcome: "pieces: 1 open; points: 2 on a rim".to_string(),
            faces: Outcome::Intersected(Vec::new()),
            surfaces,
            checked: Checked {
                symmetry: true,
                ..Checked::default()
            },
            findings,
            changes: Vec::new(),
        }
    }

    #[test]
    fn the_text_counts_regions_findings_and_slow_pairs_by_their_pairs() {
        let region = Outcome::Intersected(vec!["MinimumSize".to_string(), "Tracing".to_string()]);
        let symmetry = Finding {
            check: Check::Symmetry,
            detail: "b with a differs".to_string(),
        };
        let mut changed = pair(2, [Family::Nurbs, Family::Plane], 1_000, Outcome::NotAsked, Vec::new());
        changed.checked.disturbances = 4;
        changed.changes.push(Change {
            disturbance: Disturbance::UlpUp,
            from: "nothing".to_string(),
            to: "points: 1 touching".to_string(),
        });
        let report = RobustReport {
            options: RobustOptions {
                pairs: 3,
                ..RobustOptions::default()
            },
            seconds: 1.0,
            pairs: vec![
                pair(0, [Family::Plane, Family::Sphere], 1_000_000, region, Vec::new()),
                pair(
                    1,
                    [Family::Blend, Family::Nurbs],
                    1_000,
                    Outcome::Failed("Tangential".to_string()),
                    vec![symmetry],
                ),
                changed,
            ],
        };
        let text = text(&report);
        let has = |part: &str| assert!(text.contains(part), "no `{part}` in\n{text}");
        has("pairs with an undecided region of the surfaces: 1 (33.3 %); by reason: MinimumSize 1");
        has("surfaces: Tangential 1 (33.3 %), intersected 1 (33.3 %), not asked 1 (33.3 %)");
        has("S13 symmetry: 3, 1 (33.3 %)");
        has("pair 1 (Blend × Nurbs) Symmetry: b with a differs");
        // 1 ms against three times 0.2 ms.
        has("ClosedForm: 1 pairs, median 1.00 ms, max 1.00 ms");
        has("(slowest pairs: 0 1.0 ms)");
        has("pair 2 (Nurbs × Plane) UlpUp: nothing → points: 1 touching");
        has("changed 1 (100.0 %)");
    }
}
