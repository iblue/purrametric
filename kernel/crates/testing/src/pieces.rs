//! The measure of how often the search of an intersection approximates a piece of a surface that an earlier call of
//! an intersection already approximated: the share of repeated patches of each feature, which tells what a cache of
//! the patches of a surface over the calls would save.
//!
//! The kernel brackets each approximation of a surface by a patch in a span of the trace from
//! [`TraceLevel::Pieces`], with the kind of the surface, the hash of its bits and the region
//! ([`Span::SurfaceApproximation`]), inside the spans of the calls of intersections ([`TraceLevel::Calls`]). A
//! regeneration at that level with the clock of [`thread_cpu_clock`] gives the patches of every feature
//! ([`PieceRepetition::of`]); [`RepetitionSummary`] sums them up over the features.
//!
//! A patch is *repeated* if its region on the same surface was covered by the regions of patches that other calls
//! built before it: the union of their rectangles holds its rectangle. The call of a patch is the innermost call of an
//! intersection around it, so that a curve against a surface inside the search of two surfaces is a call of its own;
//! a patch outside every call is a call of its own. Decision: the same surface is the same value, told by the hash of
//! its bits, not the same object. A patch is a function of the value of the surface and the region alone, so this is
//! the most any cache could reuse; one held by the object of the surface reuses at most as much (a face that is copied
//! or rebuilt holds an equal value in another object). Rejected: the address of the object, which the allocator hands
//! to the next surface once the first is dropped, and which would mistake a new surface for an old one.
//!
//! Decision: covered by the union of earlier rectangles of any size, as the measure of the plan of the intersections
//! asks for. A cache of fixed cells would hit where an earlier search had come down to the cell of the patch or below;
//! the union counts as well a patch under a coarser earlier one, which such a cache would build anew, and misses a
//! patch only partly covered by finer earlier ones, which such a cache would find. Both differences lie at the rims of
//! the covered regions and in the depth of the trees, not in the share of the region the calls revisit.
//!
//! The time of a patch is the CPU time of its thread, with the cost of the recording at this level: the hash of the
//! surface lies outside the span, the readings of the clock inside it. A patch in a slot of a parallel phase on another
//! thread than the feature's has no time (see the module of the calls) and counts only in the numbers.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_numerics::total_order_key;
use pm_trace::{Span, TraceEntry, TraceItem, TraceRecord};
use serde::Serialize;

#[cfg(doc)]
use crate::calls::thread_cpu_clock;
#[cfg(doc)]
use pm_trace::TraceLevel;

/// Nanoseconds per millisecond, for the times of the report. A unit conversion.
const NANOS_PER_MILLI: u64 = 1_000_000;

/// The share of the features at most which the lower quartile of a summary lies, in percent.
const LOWER_QUARTILE: u64 = 25;

/// The share of the features at most which the median of a summary lies, in percent.
const MEDIAN: u64 = 50;

/// The share of the features at most which the upper quartile of a summary lies, in percent.
const UPPER_QUARTILE: u64 = 75;

/// Percent of a whole. A unit conversion.
const PERCENT: u64 = 100;

/// One patch of a recording: its surface, its region as keys in the order of the numbers ([`total_order_key`]), its
/// call and its time.
#[derive(Clone, Copy, Debug)]
struct Piece {
    kind: &'static str,
    surface: u64,
    /// u min, v min, u max, v max.
    region: [i64; 4],
    call: usize,
    time: Option<u64>,
}

impl Piece {
    /// True if the rectangles of both overlap in an area.
    fn overlaps(&self, other: &Piece) -> bool {
        let [a0, b0, a1, b1] = self.region;
        let [c0, d0, c1, d1] = other.region;
        a0 < c1 && c0 < a1 && b0 < d1 && d0 < b1
    }
}

/// The patches of one feature, by kind of surface: the kind, the number of patches, of the repeated ones, and the
/// times of both in ns.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct KindRepetition {
    /// The kind of the surface, the identifier of its variant.
    pub kind: &'static str,
    /// The number of patches.
    pub pieces: u64,
    /// The number of repeated patches.
    pub repeated: u64,
    /// The time of the timed patches, in ns.
    pub time: u64,
    /// The time of the timed repeated patches, in ns.
    pub repeated_time: u64,
}

impl KindRepetition {
    /// Adds a patch.
    fn add(&mut self, time: Option<u64>, repeated: bool) {
        self.pieces += 1;
        self.time += time.unwrap_or(0);
        if repeated {
            self.repeated += 1;
            self.repeated_time += time.unwrap_or(0);
        }
    }

    /// Adds the figures of `other`, of the same kind.
    fn merge(&mut self, other: &KindRepetition) {
        self.pieces += other.pieces;
        self.repeated += other.repeated;
        self.time += other.time;
        self.repeated_time += other.repeated_time;
    }
}

/// The repetition of the patches of one feature.
///
/// Invariant: `total` sums `by_kind`, which is sorted by kind; `repeated ≤ pieces` and `repeated_time ≤ time` in
/// each. Established by [`PieceRepetition::of`].
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PieceRepetition {
    /// The test, e.g. `fillet/edge-of-a-box`.
    pub test: String,
    /// The feature, as text for developers (e.g. `Fillet 1`).
    pub feature: String,
    /// The patches of all kinds.
    pub total: KindRepetition,
    /// The patches by kind of surface.
    pub by_kind: Vec<KindRepetition>,
    /// The number of patches without a time.
    pub untimed: u64,
    /// The number of calls of intersections.
    pub calls: u64,
    /// The time of the feature in ns, with the cost of the recording; 0 if the recording has no span of the feature.
    pub feature_time: u64,
}

/// An open span while the entries of a recording are read: its begin, and for a call its number.
struct Open {
    time: u64,
    thread: u32,
    call: Option<usize>,
}

impl PieceRepetition {
    /// The repetition of the patches in the recording of one feature of the test `test` (see the module).
    ///
    /// # Preconditions
    /// The entries form properly nested spans (the invariant of [`TraceRecord`]).
    ///
    /// # Cost
    /// O(entries) to read the patches; per surface with n patches O(n log n) to sort them and, per patch, a scan of
    /// those that begin before it ends in u and the union of the k earlier ones that overlap it, O(k² log k). The
    /// patches of one feature are some ten thousand, of one surface up to some thousand.
    pub fn of(test: &str, record: &TraceRecord) -> PieceRepetition {
        let mut open: Vec<Open> = Vec::new();
        let mut pieces: Vec<Piece> = Vec::new();
        let mut calls = 0;
        let mut feature_time = 0;
        for TraceEntry { time, thread, item, .. } in &record.entries {
            match item {
                TraceItem::Begin(span) => {
                    let call =
                        matches!(span, Span::SurfaceIntersection(..) | Span::CurveSurfaceIntersection(..)).then(|| {
                            calls += 1;
                            calls - 1
                        });
                    open.push(Open {
                        time: *time,
                        thread: *thread,
                        call,
                    });
                }
                TraceItem::End(span, _) => {
                    let begun = open
                        .pop()
                        .expect("every end of a span has its begin, an invariant of the record");
                    let duration = (begun.thread == 0 && *thread == 0).then(|| time.saturating_sub(begun.time));
                    match *span {
                        Span::SurfaceApproximation { kind, surface, region } => {
                            let call = open.iter().rev().find_map(|o| o.call).unwrap_or_else(|| {
                                // Outside every call: a call of its own.
                                calls += 1;
                                calls - 1
                            });
                            pieces.push(Piece {
                                kind,
                                surface,
                                region: region.map(|bits| total_order_key(f64::from_bits(bits))),
                                call,
                                time: duration,
                            });
                        }
                        Span::Feature => feature_time = duration.unwrap_or(0),
                        _ => {}
                    }
                }
                TraceItem::Event(_) => {}
            }
        }
        let repeated = repeated(&pieces);
        let mut by_kind: BTreeMap<&'static str, KindRepetition> = BTreeMap::new();
        let mut total = KindRepetition::default();
        for (piece, &repeated) in pieces.iter().zip(&repeated) {
            by_kind
                .entry(piece.kind)
                .or_insert_with(|| KindRepetition {
                    kind: piece.kind,
                    ..KindRepetition::default()
                })
                .add(piece.time, repeated);
            total.add(piece.time, repeated);
        }
        PieceRepetition {
            test: test.to_string(),
            feature: record.feature.clone(),
            total,
            by_kind: by_kind.into_values().collect(),
            untimed: pieces.iter().filter(|p| p.time.is_none()).count() as u64,
            calls: calls as u64,
            feature_time,
        }
    }

    /// The share of repeated patches as a fraction: repeated, all.
    fn share(&self) -> (u64, u64) {
        (self.total.repeated, self.total.pieces)
    }
}

/// Per patch in the order of `pieces`, the order in which they were built, whether it is repeated (see the module).
fn repeated(pieces: &[Piece]) -> Vec<bool> {
    let mut by_surface: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
    for (i, p) in pieces.iter().enumerate() {
        by_surface.entry(p.surface).or_default().push(i);
    }
    let mut repeated = vec![false; pieces.len()];
    for indices in by_surface.values() {
        // By the lower end in u, so that the patches that may overlap one end the scan at its upper end.
        let mut by_start = indices.clone();
        by_start.sort_by_key(|&i| (pieces[i].region[0], i));
        for &i in indices {
            let piece = &pieces[i];
            let end = by_start.partition_point(|&j| pieces[j].region[0] < piece.region[2]);
            let earlier: Vec<[i64; 4]> = by_start[..end]
                .iter()
                .map(|&j| (j, &pieces[j]))
                .filter(|&(j, other)| j < i && other.call != piece.call && other.overlaps(piece))
                .map(|(_, other)| other.region)
                .collect();
            repeated[i] = covered(piece.region, &earlier);
        }
    }
    repeated
}

/// True if the union of `others` holds the rectangle `region`; all as u min, v min, u max, v max, each overlapping
/// `region`.
///
/// Per strip of u between two consecutive ends of the rectangles, the intervals in v of those that span the strip,
/// sorted, must leave no gap in that of `region`.
fn covered(region: [i64; 4], others: &[[i64; 4]]) -> bool {
    let [u0, v0, u1, v1] = region;
    let mut cuts: Vec<i64> = others
        .iter()
        .flat_map(|o| [o[0], o[2]])
        .filter(|&u| u0 < u && u < u1)
        .chain([u0, u1])
        .collect();
    cuts.sort_unstable();
    cuts.dedup();
    let mut spans: Vec<(i64, i64)> = Vec::new();
    cuts.windows(2).all(|strip| {
        spans.clear();
        spans.extend(
            others
                .iter()
                .filter(|o| o[0] <= strip[0] && strip[1] <= o[2])
                .map(|o| (o[1], o[3])),
        );
        spans.sort_unstable();
        let mut reached = v0;
        for &(lo, hi) in &spans {
            if lo > reached {
                break;
            }
            reached = reached.max(hi);
        }
        reached >= v1
    })
}

/// The shares of repeated patches over many features.
///
/// Invariant: `features` holds the features with at least one patch, sorted by rising share of repeated patches,
/// ties in the order of the run; `total` and `by_kind` sum them, `by_kind` sorted by kind. Established by
/// [`RepetitionSummary::of`].
#[derive(Clone, Debug, PartialEq)]
pub struct RepetitionSummary<'r> {
    /// The features with patches.
    pub features: Vec<&'r PieceRepetition>,
    /// The number of features without a patch.
    pub without: usize,
    /// The patches of all features.
    pub total: KindRepetition,
    /// The patches of all features by kind of surface.
    pub by_kind: Vec<KindRepetition>,
    /// The sum of the times of the features with patches, in ns.
    pub feature_time: u64,
}

/// The order of the shares `a.0 / a.1` and `b.0 / b.1` of two fractions with positive denominators, exact.
fn share_order(a: (u64, u64), b: (u64, u64)) -> Ordering {
    (u128::from(a.0) * u128::from(b.1)).cmp(&(u128::from(b.0) * u128::from(a.1)))
}

/// `part` of `whole` in percent, 0 for an empty whole.
fn percent(part: u64, whole: u64) -> f64 {
    match whole {
        0 => 0.0,
        _ => (part as f64) * (PERCENT as f64) / (whole as f64),
    }
}

impl<'r> RepetitionSummary<'r> {
    /// The summary of `features`.
    ///
    /// # Cost
    /// O(n log n) for n features, one allocation for their order.
    pub fn of(features: &'r [PieceRepetition]) -> RepetitionSummary<'r> {
        let mut with: Vec<&PieceRepetition> = features.iter().filter(|f| f.total.pieces > 0).collect();
        // Stable: features of the same share stay in the order of the run.
        with.sort_by(|a, b| share_order(a.share(), b.share()));
        let mut by_kind: BTreeMap<&'static str, KindRepetition> = BTreeMap::new();
        let mut total = KindRepetition::default();
        for feature in &with {
            total.merge(&feature.total);
            for kind in &feature.by_kind {
                by_kind
                    .entry(kind.kind)
                    .or_insert_with(|| KindRepetition {
                        kind: kind.kind,
                        ..KindRepetition::default()
                    })
                    .merge(kind);
            }
        }
        RepetitionSummary {
            without: features.len() - with.len(),
            feature_time: with.iter().map(|f| f.feature_time).sum(),
            features: with,
            total,
            by_kind: by_kind.into_values().collect(),
        }
    }

    /// The feature at the `percent` percentile of the shares (nearest rank), `None` without a feature with patches.
    pub fn percentile(&self, percent: u64) -> Option<&'r PieceRepetition> {
        let n = self.features.len() as u64;
        let rank = (n * percent).div_ceil(PERCENT).max(1);
        self.features.get(usize::try_from(rank - 1).ok()?).copied()
    }

    /// The text of the summary: the quartiles of the share over the features, the shares of all patches in number and
    /// time, by kind, and the `worst` features by share and by repeated time.
    pub fn text(&self, worst: usize) -> String {
        let ms = |ns: u64| ns as f64 / NANOS_PER_MILLI as f64;
        let share = |p: Option<&PieceRepetition>| p.map_or(0.0, |p| percent(p.total.repeated, p.total.pieces));
        let mut out = format!(
            "{} features with patches ({} without): repeated patches per feature, quartiles {:.1} % / median {:.1} % / \
             {:.1} %, max {:.1} %\n",
            self.features.len(),
            self.without,
            share(self.percentile(LOWER_QUARTILE)),
            share(self.percentile(MEDIAN)),
            share(self.percentile(UPPER_QUARTILE)),
            share(self.features.last().copied()),
        );
        let line = |out: &mut String, label: &str, k: &KindRepetition| {
            out.push_str(&format!(
                "    {label:<12} {:8} patches, {:8} repeated ({:5.1} %); time {:9.1} ms, repeated {:9.1} ms ({:5.1} %)\n",
                k.pieces,
                k.repeated,
                percent(k.repeated, k.pieces),
                ms(k.time),
                ms(k.repeated_time),
                percent(k.repeated_time, k.time),
            ));
        };
        line(&mut out, "all", &self.total);
        for kind in &self.by_kind {
            line(&mut out, kind.kind, kind);
        }
        out.push_str(&format!(
            "    the patches take {:.1} % of the time of their features ({:.1} of {:.1} ms), the repeated {:.1} %\n",
            percent(self.total.time, self.feature_time),
            ms(self.total.time),
            ms(self.feature_time),
            percent(self.total.repeated_time, self.feature_time),
        ));
        let row = |out: &mut String, f: &PieceRepetition| {
            out.push_str(&format!(
                "    {:5.1} %  {:6} of {:6} patches, {:8.1} of {:8.1} ms, feature {:8.1} ms, {:5} calls  {}  {}\n",
                percent(f.total.repeated, f.total.pieces),
                f.total.repeated,
                f.total.pieces,
                ms(f.total.repeated_time),
                ms(f.total.time),
                ms(f.feature_time),
                f.calls,
                f.test,
                f.feature,
            ));
        };
        out.push_str("  highest shares:\n");
        for f in self.features.iter().rev().take(worst) {
            row(&mut out, f);
        }
        let mut by_time = self.features.clone();
        // Stable: features of the same time stay in the order of the shares.
        by_time.sort_by_key(|f| std::cmp::Reverse(f.total.repeated_time));
        out.push_str("  most repeated time:\n");
        for f in by_time.iter().take(worst) {
            row(&mut out, f);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pm_trace::{CounterSet, Module, TraceLevel};

    /// The time between two entries of a recording, in ns.
    const STEP: u64 = 10;

    /// The builder of a recording: entries at consecutive times, `STEP` apart.
    struct Recorder {
        entries: Vec<TraceEntry>,
        time: u64,
    }

    impl Recorder {
        fn new() -> Recorder {
            Recorder {
                entries: Vec::new(),
                time: 0,
            }
        }

        fn push(&mut self, thread: u32, item: TraceItem) {
            self.time += STEP;
            self.entries.push(TraceEntry {
                time: self.time,
                thread,
                module: Module::Geometry,
                item,
            });
        }

        fn begin(&mut self, span: Span) {
            self.push(0, TraceItem::Begin(span));
        }

        fn end(&mut self, span: Span) {
            self.push(0, TraceItem::End(span, CounterSet::default()));
        }

        /// A patch of the surface `surface` (0 a blend, else a guided loft) over [u0, u1] × [v0, v1] on `thread`.
        fn piece_on(&mut self, thread: u32, surface: u64, [u0, v0, u1, v1]: [f64; 4]) {
            let span = Span::SurfaceApproximation {
                kind: if surface == 0 { "Blend" } else { "GuidedLoft" },
                surface,
                region: [u0, v0, u1, v1].map(f64::to_bits),
            };
            self.push(thread, TraceItem::Begin(span));
            self.push(thread, TraceItem::End(span, CounterSet::default()));
        }

        fn piece(&mut self, surface: u64, region: [f64; 4]) {
            self.piece_on(0, surface, region);
        }

        /// The patches `pieces` of surface 1 in one call of an intersection of two surfaces.
        fn call(&mut self, pieces: &[[f64; 4]]) {
            let call = Span::SurfaceIntersection("Blend", "GuidedLoft");
            self.begin(call);
            for &region in pieces {
                self.piece(1, region);
            }
            self.end(call);
        }

        fn repetition(self) -> PieceRepetition {
            let record = TraceRecord {
                feature: "Fillet 1".to_string(),
                level: TraceLevel::Pieces,
                entries: self.entries,
                counters: CounterSet::default(),
                aborted: false,
            };
            PieceRepetition::of("fillet/t", &record)
        }
    }

    const QUARTERS: [[f64; 4]; 4] = [
        [0.0, 0.0, 0.5, 0.5],
        [0.5, 0.0, 1.0, 0.5],
        [0.0, 0.5, 0.5, 1.0],
        [0.5, 0.5, 1.0, 1.0],
    ];

    #[test]
    fn a_patch_whose_region_earlier_calls_covered_together_is_repeated() {
        let mut r = Recorder::new();
        r.call(&QUARTERS[..2]);
        r.call(&QUARTERS[2..]);
        // The whole square: covered by the quarters of two earlier calls together; beside it nothing.
        r.call(&[[0.0, 0.0, 1.0, 1.0], [1.0, 0.0, 2.0, 1.0]]);
        let f = r.repetition();
        assert_eq!((f.total.pieces, f.total.repeated, f.calls), (6, 1, 3));
    }

    #[test]
    fn a_patch_under_a_coarser_earlier_one_is_repeated_and_one_partly_covered_is_not() {
        let mut r = Recorder::new();
        r.call(&[[0.0, 0.0, 1.0, 1.0]]);
        r.call(&[QUARTERS[3], [0.5, 0.5, 1.5, 1.0], [0.25, 0.25, 0.75, 0.75]]);
        let f = r.repetition();
        assert_eq!((f.total.pieces, f.total.repeated), (4, 2));
    }

    #[test]
    fn neither_the_same_call_nor_another_surface_nor_a_later_call_repeats_a_patch() {
        let mut r = Recorder::new();
        // The same call: the parent and its quarter.
        r.call(&[[0.0, 0.0, 1.0, 1.0], QUARTERS[0]]);
        // The region of a later patch of the first surface, on another surface before it.
        let call = Span::SurfaceIntersection("Blend", "GuidedLoft");
        r.begin(call);
        r.piece(0, [2.0, 0.0, 3.0, 1.0]);
        r.end(call);
        r.call(&[[2.0, 0.0, 3.0, 1.0]]);
        let f = r.repetition();
        assert_eq!((f.total.pieces, f.total.repeated), (4, 0));
        let kinds: Vec<(&str, u64)> = f.by_kind.iter().map(|k| (k.kind, k.pieces)).collect();
        assert_eq!(kinds, vec![("Blend", 1), ("GuidedLoft", 3)]);
    }

    #[test]
    fn a_patch_counts_for_the_innermost_call_and_outside_every_call_for_a_call_of_its_own() {
        let mut r = Recorder::new();
        let outer = Span::SurfaceIntersection("Blend", "GuidedLoft");
        let inner = Span::CurveSurfaceIntersection("Line", "GuidedLoft");
        let whole = [0.0, 0.0, 1.0, 1.0];
        r.begin(outer);
        r.piece(1, whole);
        r.begin(inner);
        r.piece(1, whole);
        r.end(inner);
        r.piece(1, whole);
        r.end(outer);
        r.piece(1, whole);
        r.piece(1, whole);
        let f = r.repetition();
        // The inner call repeats the outer, the outer after it the inner, each patch outside the patches before it.
        assert_eq!((f.total.pieces, f.total.repeated, f.calls), (5, 4, 4));
    }

    #[test]
    fn the_times_are_those_of_the_patches_on_the_thread_of_the_feature() {
        let mut r = Recorder::new();
        r.begin(Span::Feature);
        r.call(&[[0.0, 0.0, 1.0, 1.0]]);
        let call = Span::SurfaceIntersection("Blend", "GuidedLoft");
        r.begin(call);
        r.piece(1, [0.0, 0.0, 1.0, 1.0]);
        r.piece_on(2, 1, [0.0, 0.0, 0.5, 0.5]);
        r.end(call);
        r.end(Span::Feature);
        let f = r.repetition();
        assert_eq!((f.total.pieces, f.total.repeated, f.untimed), (3, 2, 1));
        // Each patch takes one step; the feature eleven, from its begin to its end.
        assert_eq!((f.total.time, f.total.repeated_time), (2 * STEP, STEP));
        assert_eq!(f.feature_time, 11 * STEP);
    }

    #[test]
    fn a_region_is_covered_only_without_a_gap() {
        let unit = [0, 0, 4, 4];
        assert!(covered(unit, &[[0, 0, 2, 4], [2, 0, 4, 4]]));
        assert!(covered(unit, &[[-1, -1, 5, 5]]));
        assert!(!covered(unit, &[[0, 0, 2, 4], [3, 0, 4, 4]]), "a gap across");
        assert!(!covered(unit, &[[0, 0, 4, 2], [0, 3, 4, 4]]), "a gap along");
        assert!(
            !covered(unit, &[[0, 0, 2, 2], [2, 0, 4, 4], [0, 3, 2, 4]]),
            "a gap at a side"
        );
        assert!(!covered(unit, &[]));
    }

    fn feature(name: &str, repeated: u64, pieces: u64) -> PieceRepetition {
        let kind = KindRepetition {
            kind: "GuidedLoft",
            pieces,
            repeated,
            time: pieces * STEP,
            repeated_time: repeated * STEP,
        };
        PieceRepetition {
            test: "fillet/t".to_string(),
            feature: name.to_string(),
            total: kind.clone(),
            by_kind: if pieces > 0 { vec![kind] } else { vec![] },
            untimed: 0,
            calls: 1,
            feature_time: 100 * STEP,
        }
    }

    #[test]
    fn the_summary_orders_the_features_by_share_and_sums_their_patches() {
        let features = vec![
            feature("a", 3, 4),
            feature("b", 0, 0),
            feature("c", 1, 4),
            feature("d", 2, 4),
            feature("e", 1, 1),
            feature("f", 1, 3),
        ];
        let s = RepetitionSummary::of(&features);
        let names: Vec<&str> = s.features.iter().map(|f| f.feature.as_str()).collect();
        assert_eq!(names, vec!["c", "f", "d", "a", "e"]);
        assert_eq!(s.without, 1);
        // Five features: the quartiles by nearest rank are the 2nd, 3rd and 4th.
        let at = |p| s.percentile(p).map(|f| f.feature.as_str());
        assert_eq!(
            (at(LOWER_QUARTILE), at(MEDIAN), at(UPPER_QUARTILE)),
            (Some("f"), Some("d"), Some("a"))
        );
        assert_eq!((s.total.pieces, s.total.repeated), (16, 8));
        assert_eq!(
            (s.total.time, s.total.repeated_time, s.feature_time),
            (16 * STEP, 8 * STEP, 500 * STEP)
        );
        assert_eq!(s.by_kind.len(), 1);
        let text = s.text(2);
        assert!(text.starts_with("5 features with patches (1 without)"), "{text}");
        assert!(text.contains("median 50.0 %"), "{text}");
        assert!(text.contains("100.0 %       1 of      1 patches"), "{text}");
    }

    #[test]
    fn a_summary_without_patches_is_empty() {
        let features = vec![feature("a", 0, 0)];
        let s = RepetitionSummary::of(&features);
        assert!(s.features.is_empty() && s.percentile(MEDIAN).is_none());
        assert!(s.text(1).starts_with("0 features with patches (1 without)"));
    }
}
