//! Where the time of the features goes over a run of part tests: the spans of their phases as a tree of paths, with
//! per path how often it was entered, its inclusive time, its exclusive time and the share of that in the time of the
//! features, per kind of feature and over all features.
//!
//! The kernel brackets every phase in a span of the trace from [`pm_trace::TraceLevel::Spans`]
//! ([`Span::recorded_from`]) and nests them as the work nests. A path is the names of the spans open at a place,
//! outermost first, e.g. `Feature / Blend / BlendGeometry / BlendPiece`; the same span under two different parents
//! gives two paths. The data of a span is not part of its name ([`Span::name`]), so every slot of a parallel phase has
//! the path `… / Slot`.
//!
//! The inclusive time of a path is the time between the begin and the end of its spans, summed over every time it was
//! entered; its exclusive time is the inclusive time minus that of the spans directly inside it. Summed over all paths
//! the exclusive times telescope to the inclusive time of the outermost spans, for a recording of the kernel the time
//! of its `Feature` span, the time of the features. The slots of a parallel phase record on the clock of the feature,
//! whichever thread runs them; where they ran side by side, their times sum to more than the phase took, and the
//! exclusive time of the span that holds them is negative by the time running them side by side saved; the sum holds
//! all the same.
//!
//! The times are those of a regeneration at `Spans`: every span reads the clock at its begin and its end, and every
//! count adds into the open span, a little more than the run at `Off` the times of a test come from.

use std::cmp::Reverse;
use std::collections::BTreeMap;
use std::ops::Bound;

use pm_trace::{Span, TraceEntry, TraceItem, TraceRecord};
use serde::{Serialize, Serializer};

/// Nanoseconds per millisecond, for the times of the text. A unit conversion.
const NANOS_PER_MILLI: f64 = 1e6;

/// Percent per unit, for the shares of the text. A unit conversion.
const PERCENT: f64 = 100.0;

/// How far the name of a span is indented per level of nesting below the outermost in the text.
const INDENT: usize = 2;

/// The times of one path of spans, summed over the features of a [`Phases`].
///
/// Invariant: `inclusive` is the sum of the times of the spans of the path, `exclusive` that sum minus the times of
/// the spans directly inside them. Established by [`Phases::of`] and kept by [`Phases::add`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PathTime {
    /// How often a span of the path was entered.
    pub entered: u64,
    /// The time inside the spans of the path, in ns, including the spans inside them.
    pub inclusive: u64,
    /// The time inside the spans of the path but outside the spans directly inside them, in ns; negative where slots
    /// of a parallel phase directly inside it ran side by side (see the module).
    pub exclusive: i64,
}

/// The phases of one or more features: per path of spans (the names of the spans open there, outermost first) its
/// times.
///
/// Invariant: every path is non-empty, and every prefix of a path is a path too (the spans open around it); the
/// exclusive times of all paths sum to [`Phases::time`]. Established by [`Phases::of`] and kept by [`Phases::add`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Phases {
    /// The number of features.
    pub features: usize,
    /// The times per path.
    pub paths: BTreeMap<Vec<&'static str>, PathTime>,
}

/// One row of the table of a [`Phases`]: a path with its times and the share of its exclusive time.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PhaseRow {
    /// The names of the spans, outermost first.
    pub path: Vec<&'static str>,
    /// How often a span of the path was entered.
    pub entered: u64,
    /// The inclusive time, in ns.
    pub inclusive: u64,
    /// The exclusive time, in ns.
    pub exclusive: i64,
    /// The exclusive time divided by the time of the features, 0 where that is 0.
    pub share: f64,
}

/// The form of a [`Phases`] as JSON: the number of features, their time and the rows of the table.
#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct PhaseTable {
    features: usize,
    time: u64,
    paths: Vec<PhaseRow>,
}

/// An open span while the entries of a recording are read.
struct Open {
    span: Span,
    time: u64,
    /// The sum of the inclusive times of the spans directly inside it that have ended.
    inside: u64,
}

/// A time in ns as a signed number.
fn signed(ns: u64) -> i64 {
    i64::try_from(ns).expect("a time in ns fits in i64, which holds 292 years")
}

impl Phases {
    /// The phases of the recording of one feature.
    ///
    /// # Preconditions
    /// The entries form properly nested spans (the invariant of [`TraceRecord`]).
    ///
    /// # Cost
    /// O(entries · depth of the spans) for the lookups of the paths; one allocation per path.
    pub fn of(record: &TraceRecord) -> Phases {
        let mut paths: BTreeMap<Vec<&'static str>, PathTime> = BTreeMap::new();
        let mut open: Vec<Open> = Vec::new();
        let mut path: Vec<&'static str> = Vec::new();
        for TraceEntry { time, item, .. } in &record.entries {
            match item {
                TraceItem::Begin(span) => {
                    open.push(Open {
                        span: *span,
                        time: *time,
                        inside: 0,
                    });
                    path.push(span.name());
                }
                TraceItem::End(span, _) => {
                    let begun = open
                        .pop()
                        .expect("every end of a span has its begin, an invariant of the record");
                    assert_eq!(begun.span, *span, "the spans of a record are properly nested");
                    let inclusive = time.saturating_sub(begun.time);
                    let at = match paths.get_mut(path.as_slice()) {
                        Some(at) => at,
                        None => paths.entry(path.clone()).or_default(),
                    };
                    at.entered += 1;
                    at.inclusive += inclusive;
                    at.exclusive += signed(inclusive) - signed(begun.inside);
                    path.pop();
                    if let Some(parent) = open.last_mut() {
                        parent.inside += inclusive;
                    }
                }
                TraceItem::Event(_) => {}
            }
        }
        Phases { features: 1, paths }
    }

    /// Adds the features of `other`: their number and, path by path, their times.
    ///
    /// # Cost
    /// O(paths of `other` · log paths), one allocation per path new to `self`.
    pub fn add(&mut self, other: &Phases) {
        self.features += other.features;
        for (path, time) in &other.paths {
            let at = self.paths.entry(path.clone()).or_default();
            at.entered += time.entered;
            at.inclusive += time.inclusive;
            at.exclusive += time.exclusive;
        }
    }

    /// The time of the features, in ns: the inclusive time of the outermost spans, for the recordings of the kernel
    /// that of the spans `Feature`.
    pub fn time(&self) -> u64 {
        self.paths
            .iter()
            .filter(|(path, _)| path.len() == 1)
            .map(|(_, t)| t.inclusive)
            .sum()
    }

    /// The rows of the table in the order of the tree: every path followed by the paths directly inside it, those by
    /// falling inclusive time, ties by name.
    ///
    /// # Cost
    /// O(paths · depth) to walk the tree, plus sorting the children of every path; one allocation per row.
    pub fn rows(&self) -> Vec<PhaseRow> {
        let time = self.time();
        let mut rows = Vec::with_capacity(self.paths.len());
        self.rows_below(&[], time, &mut rows);
        rows
    }

    /// Appends the rows of the paths below `prefix` to `rows`, in the order of [`Phases::rows`].
    fn rows_below(&self, prefix: &[&'static str], time: u64, rows: &mut Vec<PhaseRow>) {
        // The paths below a prefix follow it without a gap in the order of the map.
        let mut children: Vec<(&Vec<&'static str>, &PathTime)> = self
            .paths
            .range::<[&'static str], _>((Bound::Included(prefix), Bound::Unbounded))
            .take_while(|(path, _)| path.starts_with(prefix))
            .filter(|(path, _)| path.len() == prefix.len() + 1)
            .collect();
        children.sort_by_key(|(_, t)| Reverse(t.inclusive));
        for (path, t) in children {
            let share = if time == 0 {
                0.0
            } else {
                t.exclusive as f64 / time as f64
            };
            rows.push(PhaseRow {
                path: path.clone(),
                entered: t.entered,
                inclusive: t.inclusive,
                exclusive: t.exclusive,
                share,
            });
            self.rows_below(path, time, rows);
        }
    }

    /// The text of the table under the title `title`: a line with the number and the time of the features, then one
    /// line per row with how often its path was entered, its inclusive and exclusive time in ms, the share of the
    /// exclusive time in percent and the name of its innermost span, indented by its depth.
    pub fn text(&self, title: &str) -> String {
        let mut out = format!(
            "{title}: {} features, {:.1} ms\n{:>10} {:>14} {:>14} {:>8}  phase\n",
            self.features,
            self.time() as f64 / NANOS_PER_MILLI,
            "entered",
            "inclusive ms",
            "exclusive ms",
            "share"
        );
        for row in self.rows() {
            let depth = row.path.len() - 1;
            let name = row.path[depth];
            out.push_str(&format!(
                "{:>10} {:>14.3} {:>14.3} {:>7.2}%  {:indent$}{name}\n",
                row.entered,
                row.inclusive as f64 / NANOS_PER_MILLI,
                row.exclusive as f64 / NANOS_PER_MILLI,
                row.share * PERCENT,
                "",
                indent = depth * INDENT
            ));
        }
        out
    }
}

impl Serialize for Phases {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        PhaseTable {
            features: self.features,
            time: self.time(),
            paths: self.rows(),
        }
        .serialize(serializer)
    }
}

/// The kind of a feature from its name as the trace records it (`"Fillet 3"`): the name without the number after its
/// last space; a name without such a number is its own kind.
///
/// # Examples
/// ```
/// use pm_testing::feature_kind;
///
/// assert_eq!(feature_kind("Fillet 12"), "Fillet");
/// assert_eq!(feature_kind("Base"), "Base");
/// ```
pub fn feature_kind(feature: &str) -> &str {
    match feature.rsplit_once(' ') {
        Some((kind, number)) if !number.is_empty() && number.bytes().all(|b| b.is_ascii_digit()) => kind,
        _ => feature,
    }
}

/// The phases of the features of a run: over all features and per kind of feature ([`feature_kind`]).
///
/// Invariant: `all` is the sum of the phases of every kind. Established by [`PhaseReport::add`].
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PhaseReport {
    /// The phases of all features.
    pub all: Phases,
    /// The phases per kind of feature.
    pub kinds: BTreeMap<String, Phases>,
}

impl PhaseReport {
    /// Adds the phases of the feature `feature` (its name as the trace records it) to the whole and to its kind.
    ///
    /// # Cost
    /// Twice [`Phases::add`].
    pub fn add(&mut self, feature: &str, phases: &Phases) {
        self.all.add(phases);
        self.kinds
            .entry(feature_kind(feature).to_string())
            .or_default()
            .add(phases);
    }

    /// The text of the report: the table over all features, then that of every kind by falling time of its
    /// features, ties by name.
    pub fn text(&self) -> String {
        let mut kinds: Vec<(&String, &Phases)> = self.kinds.iter().collect();
        kinds.sort_by_key(|(_, phases)| Reverse(phases.time()));
        let mut out = self.all.text("all features");
        for (kind, phases) in kinds {
            out.push('\n');
            out.push_str(&phases.text(kind));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pm_trace::{CounterSet, Module, TraceLevel};

    fn entry(time: u64, thread: u32, item: TraceItem) -> TraceEntry {
        TraceEntry {
            time,
            thread,
            module: Module::Operations,
            item,
        }
    }

    fn begin(time: u64, span: Span) -> TraceEntry {
        entry(time, 0, TraceItem::Begin(span))
    }

    fn end(time: u64, span: Span) -> TraceEntry {
        entry(time, 0, TraceItem::End(span, CounterSet::default()))
    }

    fn record(feature: &str, entries: Vec<TraceEntry>) -> TraceRecord {
        TraceRecord {
            feature: feature.to_string(),
            level: TraceLevel::Spans,
            entries,
            counters: CounterSet::default(),
            aborted: false,
        }
    }

    /// The sum of the exclusive times of all paths.
    fn exclusive_sum(phases: &Phases) -> i64 {
        phases.paths.values().map(|t| t.exclusive).sum()
    }

    /// A fillet of 100 ns: a blend with its geometry entered twice and its sewing, and the naming.
    fn fillet() -> TraceRecord {
        record(
            "Fillet 1",
            vec![
                begin(0, Span::Feature),
                begin(5, Span::Blend),
                begin(10, Span::BlendGeometry),
                begin(12, Span::BlendPiece),
                end(20, Span::BlendPiece),
                end(30, Span::BlendGeometry),
                begin(32, Span::BlendGeometry),
                end(40, Span::BlendGeometry),
                begin(45, Span::BlendSew),
                end(75, Span::BlendSew),
                end(80, Span::Blend),
                begin(85, Span::Naming),
                end(95, Span::Naming),
                end(100, Span::Feature),
            ],
        )
    }

    #[test]
    fn a_path_sums_its_spans_and_its_exclusive_time_leaves_out_the_spans_directly_inside() {
        let phases = Phases::of(&fillet());
        let at = |path: &[&'static str]| phases.paths[path];
        assert_eq!(
            at(&["Feature"]),
            PathTime {
                entered: 1,
                inclusive: 100,
                exclusive: 100 - 75 - 10
            }
        );
        assert_eq!(
            at(&["Feature", "Blend"]),
            PathTime {
                entered: 1,
                inclusive: 75,
                exclusive: 75 - 20 - 8 - 30
            }
        );
        // Entered twice: the times of both spans, the piece inside the first one only.
        assert_eq!(
            at(&["Feature", "Blend", "BlendGeometry"]),
            PathTime {
                entered: 2,
                inclusive: 28,
                exclusive: 28 - 8
            }
        );
        assert_eq!(at(&["Feature", "Blend", "BlendGeometry", "BlendPiece"]).exclusive, 8);
        assert_eq!(phases.paths.len(), 6);
        assert_eq!(phases.time(), 100);
        assert_eq!(
            exclusive_sum(&phases),
            100,
            "the exclusive times sum to the time of the feature"
        );
    }

    #[test]
    fn slots_side_by_side_leave_a_negative_exclusive_time_and_keep_the_sum() {
        // Two slots of 35 and 36 ns ran side by side on two threads inside a phase of 40 ns; their entries follow in
        // the order of the slots, on the clock of the feature.
        let record = record(
            "Extrude 2",
            vec![
                begin(0, Span::Feature),
                begin(10, Span::MassProperties),
                begin(10, Span::Slot(0)),
                end(45, Span::Slot(0)),
                entry(12, 1, TraceItem::Begin(Span::Slot(1))),
                entry(48, 1, TraceItem::End(Span::Slot(1), CounterSet::default())),
                end(50, Span::MassProperties),
                end(60, Span::Feature),
            ],
        );
        let phases = Phases::of(&record);
        let slot = phases.paths[&["Feature", "MassProperties", "Slot"][..]];
        assert_eq!((slot.entered, slot.inclusive, slot.exclusive), (2, 71, 71));
        assert_eq!(phases.paths[&["Feature", "MassProperties"][..]].exclusive, 40 - 71);
        assert_eq!(
            exclusive_sum(&phases),
            60,
            "the exclusive times sum to the time of the feature"
        );
    }

    #[test]
    fn a_record_without_spans_has_no_phases() {
        let phases = Phases::of(&record("Sketch 1", Vec::new()));
        assert!(phases.paths.is_empty());
        assert_eq!((phases.features, phases.time()), (1, 0));
        assert!(phases.rows().is_empty());
    }

    #[test]
    fn the_rows_follow_the_tree_with_the_children_by_falling_inclusive_time() {
        let phases = Phases::of(&fillet());
        let rows = phases.rows();
        let paths: Vec<String> = rows.iter().map(|r| r.path.join("/")).collect();
        assert_eq!(
            paths,
            vec![
                "Feature",
                "Feature/Blend",
                "Feature/Blend/BlendSew",
                "Feature/Blend/BlendGeometry",
                "Feature/Blend/BlendGeometry/BlendPiece",
                "Feature/Naming",
            ]
        );
        let shares: i64 = rows.iter().map(|r| r.exclusive).sum();
        assert_eq!(shares, 100);
        assert_eq!(rows[2].share, 0.3, "30 of 100 ns");
        let text = phases.text("Fillet");
        assert!(text.starts_with("Fillet: 1 features, 0.0 ms\n"), "{text}");
        let sew = text.lines().nth(4).expect("the line of the sewing");
        assert!(sew.ends_with("  30.00%      BlendSew"), "{sew}");
    }

    #[test]
    fn the_phases_of_features_add_up_path_by_path() {
        let one = Phases::of(&fillet());
        let mut two = one.clone();
        two.add(&one);
        assert_eq!(two.features, 2);
        assert_eq!(two.time(), 200);
        assert_eq!(two.paths[&["Feature", "Blend", "BlendGeometry"][..]].entered, 4);
        assert_eq!(exclusive_sum(&two), 200);
        let mut empty = Phases::default();
        empty.add(&one);
        assert_eq!(empty, one);
    }

    #[test]
    fn the_kind_of_a_feature_is_its_name_without_its_number() {
        assert_eq!(feature_kind("Fillet 12"), "Fillet");
        assert_eq!(feature_kind("ExtendSurface 3"), "ExtendSurface");
        assert_eq!(feature_kind("Base"), "Base");
        assert_eq!(feature_kind("Body 2a"), "Body 2a");
        assert_eq!(feature_kind("Trailing "), "Trailing ");
    }

    #[test]
    fn the_report_holds_every_feature_in_the_whole_and_in_its_kind() {
        let mut report = PhaseReport::default();
        let fillet = Phases::of(&fillet());
        let extrude = Phases::of(&record(
            "Extrude 1",
            vec![begin(0, Span::Feature), end(7, Span::Feature)],
        ));
        report.add("Fillet 1", &fillet);
        report.add("Fillet 2", &fillet);
        report.add("Extrude 1", &extrude);
        assert_eq!((report.all.features, report.all.time()), (3, 207));
        assert_eq!(exclusive_sum(&report.all), 207);
        let kinds: Vec<(&str, usize)> = report.kinds.iter().map(|(k, p)| (k.as_str(), p.features)).collect();
        assert_eq!(kinds, vec![("Extrude", 1), ("Fillet", 2)]);
        let text = report.text();
        let titles: Vec<&str> = text.lines().filter(|l| l.contains(" features, ")).collect();
        assert_eq!(
            titles,
            vec![
                "all features: 3 features, 0.0 ms",
                "Fillet: 2 features, 0.0 ms",
                "Extrude: 1 features, 0.0 ms"
            ]
        );
        let json = serde_json::to_value(&report).expect("the report serializes");
        assert_eq!(json["kinds"]["Fillet"]["time"], 200);
        assert_eq!(json["all"]["paths"][0]["path"], serde_json::json!(["Feature"]));
        assert_eq!(json["kinds"]["Extrude"]["paths"][0]["exclusive"], 7);
    }
}
