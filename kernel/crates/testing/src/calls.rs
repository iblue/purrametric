//! The measurement of every call of an intersection over a run of part tests: the time and the counters of each
//! intersection of two surfaces and of a curve and a surface, with its test, feature, kinds and way, and the summary
//! against the target of one call of each kind.
//!
//! The kernel brackets each such call in a span of the trace from [`pm_trace::TraceLevel::Calls`] (the kinds of its
//! objects)
//! and the way of a call without a closed form in a span inside it. A regeneration at that level with the clock of
//! [`thread_cpu_clock`] gives the calls of every feature ([`IntersectionCall::of`]); [`CallSummary`] judges them.
//! Below that level a call costs one comparison more, nothing in an inner loop, and the trace never decides a result,
//! so the measured regeneration builds the same bits as every other.
//!
//! Decision: the time of a call is the CPU time of its thread, not the time on the wall. The machine the tests are
//! developed on is shared with builds and other runs: a thread that waits for a core is charged nothing, so the
//! times scatter far less with the load (the caches and the clock of the cores still do), and a call of an
//! intersection runs on one thread and waits for nothing. Rejected: the monotonic clock of the other runs, which
//! charges a call with every time the system takes its core away; the CPU time of the process, which also counts the
//! threads of parallel phases. A call in a slot of a parallel phase on another thread than the feature's has no time
//! then: the clock of each thread starts on its own, and the recording measures the times of a slot from the start of
//! the feature. Such a call keeps its counters and is counted as not timed.
//!
//! Decision: the counters are those of the same regeneration, at the cost of counting (one addition per count,
//! as in the run at `Spans` of every test) inside the time of the calls. Rejected: a second regeneration without
//! counters for the times, whose calls would have to be matched with those of the first.
//!
//! The time of a call includes the calls inside it: a curve against a surface inside the search of two surfaces
//! counts in both.

use pm_trace::{Counter, CounterSet, Span, TraceEntry, TraceItem, TraceRecord};
use serde::Serialize;
use serde::ser::{SerializeMap, Serializer};

/// The kinds of calls that are measured.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub enum CallKind {
    /// An intersection of two surfaces.
    SurfaceSurface,
    /// An intersection of a curve and a surface.
    CurveSurface,
}

/// Nanoseconds per millisecond, for the times of the report. A unit conversion.
const NANOS_PER_MILLI: u64 = 1_000_000;

/// The target of one intersection of two surfaces in CPU time, in ns: 20 ms, the target of the most general class of
/// pairs (two surfaces without a closed form, each subdivided), so that no call of a part exceeds the slowest class.
pub const SURFACE_SURFACE_TARGET: u64 = 20 * NANOS_PER_MILLI;

/// The target of one intersection of a curve and a surface in CPU time, in ns: 5 ms for every kind of pair, the time
/// all calls of the part tests stayed below once the search ran on the pieces of the surfaces.
pub const CURVE_SURFACE_TARGET: u64 = 5 * NANOS_PER_MILLI;

/// The number of the slowest calls of each kind the text of a summary lists by default.
pub const DEFAULT_WORST: usize = 10;

/// The share of the calls whose time is at most the percentile the summary reports, in percent.
const PERCENTILE: usize = 95;

/// The counters the list of the slowest calls shows: the work of the search for start points and of tracing, the
/// evaluations of the exact surfaces and the solvers, the measures of the targets of a call.
const SHOWN_COUNTERS: [Counter; 5] = [
    Counter::SubdivisionPairs,
    Counter::MarchingSteps,
    Counter::SurfaceEvaluations,
    Counter::CurveEvaluations,
    Counter::NewtonSolves,
];

impl CallKind {
    /// The target of one call of this kind, in ns of CPU time.
    pub fn target(self) -> u64 {
        match self {
            CallKind::SurfaceSurface => SURFACE_SURFACE_TARGET,
            CallKind::CurveSurface => CURVE_SURFACE_TARGET,
        }
    }

    /// The name of the kind for the report.
    pub fn name(self) -> &'static str {
        match self {
            CallKind::SurfaceSurface => "surface x surface",
            CallKind::CurveSurface => "curve x surface",
        }
    }

    /// The kind of the call a span brackets, `None` for any other span.
    fn of(span: Span) -> Option<(CallKind, [&'static str; 2])> {
        match span {
            Span::SurfaceIntersection(a, b) => Some((CallKind::SurfaceSurface, [a, b])),
            Span::CurveSurfaceIntersection(a, b) => Some((CallKind::CurveSurface, [a, b])),
            _ => None,
        }
    }
}

/// One call of an intersection in a regeneration.
///
/// Invariant: `objects` and `way` are the identifiers the kernel recorded; `time` is present exactly if the call ran
/// on the thread of its feature. Established by [`IntersectionCall::of`].
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct IntersectionCall {
    /// The test, e.g. `fillet/edge-of-a-box`.
    pub test: String,
    /// The feature, as text for developers (e.g. `Fillet 1`).
    pub feature: String,
    /// What was intersected.
    pub kind: CallKind,
    /// The kinds of both objects, as the variants in the source: the surfaces, or the curve and the surface.
    pub objects: [&'static str; 2],
    /// The way of a call without a closed form (e.g. `Implicit`), `None` for a closed form.
    pub way: Option<&'static str>,
    /// The CPU time of the call in ns, including the calls inside it; `None` for a call on another thread than its
    /// feature's (see the module).
    pub time: Option<u64>,
    /// The counters of the call, including those of the calls inside it.
    #[serde(serialize_with = "nonzero_counters")]
    pub counters: CounterSet,
}

/// Writes the counters that are not zero as an object by their identifiers.
fn nonzero_counters<S: Serializer>(counters: &CounterSet, serializer: S) -> Result<S::Ok, S::Error> {
    let mut map = serializer.serialize_map(None)?;
    for (counter, value) in counters.nonzero() {
        map.serialize_entry(counter.name(), &value)?;
    }
    map.end()
}

/// An open span while the entries of a recording are read.
struct Open {
    span: Span,
    time: u64,
    thread: u32,
    way: Option<&'static str>,
}

impl IntersectionCall {
    /// The calls of intersections in the recording of one feature of the test `test`, in the order they ended.
    ///
    /// # Preconditions
    /// The entries form properly nested spans (the invariant of [`TraceRecord`]).
    ///
    /// # Cost
    /// O(entries), one allocation per call for the names.
    pub fn of(test: &str, record: &TraceRecord) -> Vec<IntersectionCall> {
        let mut open: Vec<Open> = Vec::new();
        let mut calls = Vec::new();
        for TraceEntry { time, thread, item, .. } in &record.entries {
            match item {
                TraceItem::Begin(span) => {
                    if let (Span::IntersectionWay(way), Some(parent)) = (span, open.last_mut())
                        && CallKind::of(parent.span).is_some()
                        && parent.way.is_none()
                    {
                        parent.way = Some(way);
                    }
                    open.push(Open {
                        span: *span,
                        time: *time,
                        thread: *thread,
                        way: None,
                    });
                }
                TraceItem::End(span, counters) => {
                    let begun = open
                        .pop()
                        .expect("every end of a span has its begin, an invariant of the record");
                    assert_eq!(begun.span, *span, "the spans of a record are properly nested");
                    if let Some((kind, objects)) = CallKind::of(*span) {
                        calls.push(IntersectionCall {
                            test: test.to_string(),
                            feature: record.feature.clone(),
                            kind,
                            objects,
                            way: begun.way,
                            time: (begun.thread == 0 && *thread == 0).then(|| time.saturating_sub(begun.time)),
                            counters: *counters,
                        });
                    }
                }
                TraceItem::Event(_) => {}
            }
        }
        calls
    }
}

/// The summary of the calls of one kind.
///
/// Invariant: the times are those of the timed calls of the kind; `worst` is sorted by falling time, ties in the order
/// of the calls. Established by [`CallSummary::of`].
#[derive(Clone, Debug, PartialEq)]
pub struct CallSummary<'c> {
    /// The kind of the calls.
    pub kind: CallKind,
    /// The number of calls.
    pub calls: usize,
    /// The number of calls without a time (see [`IntersectionCall::time`]).
    pub untimed: usize,
    /// The sum of the times, in ns.
    pub total: u64,
    /// The median of the times, in ns; 0 without a timed call.
    pub median: u64,
    /// The time at most which [`PERCENTILE`] percent of the calls take (nearest rank), in ns; 0 without a timed call.
    pub percentile: u64,
    /// The longest time, in ns; 0 without a timed call.
    pub max: u64,
    /// The calls above the target of the kind.
    pub over: usize,
    /// The sum of the times of the calls above the target, in ns.
    pub over_total: u64,
    /// The calls above the target grouped by the kinds of their objects and their way: the group, the number of calls,
    /// the longest time and the sum, by falling sum.
    pub over_by_pair: Vec<(String, usize, u64, u64)>,
    /// The slowest calls, at most as many as asked for.
    pub worst: Vec<&'c IntersectionCall>,
}

impl<'c> CallSummary<'c> {
    /// The summary of the calls of `kind` among `calls`, with the `worst` slowest.
    ///
    /// # Cost
    /// O(n log n) for the n calls of the kind; one allocation for their times and one for the order.
    pub fn of(calls: &'c [IntersectionCall], kind: CallKind, worst: usize) -> CallSummary<'c> {
        let of_kind: Vec<&IntersectionCall> = calls.iter().filter(|c| c.kind == kind).collect();
        let mut timed: Vec<&IntersectionCall> = of_kind.iter().copied().filter(|c| c.time.is_some()).collect();
        // Stable: calls of the same time stay in the order of the run.
        timed.sort_by_key(|c| std::cmp::Reverse(c.time));
        let times: Vec<u64> = timed.iter().rev().filter_map(|c| c.time).collect();
        let rank = |percent: usize| match times.len() {
            0 => 0,
            n => times[(n * percent).div_ceil(100).max(1) - 1],
        };
        let target = kind.target();
        let over: Vec<&IntersectionCall> = timed.iter().copied().filter(|c| c.time > Some(target)).collect();
        let mut groups: Vec<(String, usize, u64, u64)> = Vec::new();
        for call in &over {
            let key = format!(
                "{} x {} {}",
                call.objects[0],
                call.objects[1],
                call.way.unwrap_or("closed form")
            );
            let time = call.time.unwrap_or(0);
            match groups.iter_mut().find(|g| g.0 == key) {
                Some(g) => {
                    g.1 += 1;
                    g.2 = g.2.max(time);
                    g.3 += time;
                }
                None => groups.push((key, 1, time, time)),
            }
        }
        groups.sort_by_key(|g| std::cmp::Reverse(g.3));
        CallSummary {
            kind,
            calls: of_kind.len(),
            untimed: of_kind.len() - timed.len(),
            total: times.iter().sum(),
            median: rank(50),
            percentile: rank(PERCENTILE),
            max: times.last().copied().unwrap_or(0),
            over: over.len(),
            over_total: over.iter().filter_map(|c| c.time).sum(),
            over_by_pair: groups,
            worst: timed.into_iter().take(worst).collect(),
        }
    }

    /// The text of the summary: one line of figures, the groups above the target, the slowest calls with their test,
    /// feature, kinds, way and counters.
    pub fn text(&self) -> String {
        let ms = |ns: u64| ns as f64 / NANOS_PER_MILLI as f64;
        let mut out = format!(
            "{}: {} calls ({} not timed), total {:.1} ms, median {:.3} ms, p{PERCENTILE} {:.3} ms, max {:.2} ms; {} over \
             {} ms, together {:.1} ms\n",
            self.kind.name(),
            self.calls,
            self.untimed,
            ms(self.total),
            ms(self.median),
            ms(self.percentile),
            ms(self.max),
            self.over,
            self.kind.target() / NANOS_PER_MILLI,
            ms(self.over_total),
        );
        for (pair, n, max, sum) in &self.over_by_pair {
            out.push_str(&format!(
                "    over: {pair:<40} {n:5} calls, max {:8.2} ms, sum {:9.1} ms\n",
                ms(*max),
                ms(*sum)
            ));
        }
        for call in &self.worst {
            let counters: Vec<String> = SHOWN_COUNTERS
                .iter()
                .map(|&c| (c, call.counters.get(c)))
                .filter(|&(_, v)| v != 0)
                .map(|(c, v)| format!("{} {v}", c.name()))
                .collect();
            out.push_str(&format!(
                "    {:8.2} ms  {}  {}  {} x {}  {}  {}\n",
                ms(call.time.unwrap_or(0)),
                call.test,
                call.feature,
                call.objects[0],
                call.objects[1],
                call.way.unwrap_or("closed form"),
                counters.join(" ")
            ));
        }
        out
    }
}

/// The CPU time of the calling thread in ns, the clock of the measurement of calls (see the module). Where the
/// platform has no such clock, the monotonic clock of the trace.
///
/// # Cost
/// One call of the system.
#[cfg(unix)]
pub fn thread_cpu_clock() -> u64 {
    let mut now = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: `clock_gettime` writes one `timespec` through a pointer to a live one, and nothing else.
    #[allow(unsafe_code, reason = "the call of the clock of the system, see its comment")]
    let status = unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut now) };
    assert_eq!(status, 0, "the CPU time of the thread is readable on every unix system");
    let seconds = u64::try_from(now.tv_sec).expect("the CPU time of a thread is not negative");
    let nanos = u64::try_from(now.tv_nsec).expect("the fraction of a second is not negative");
    seconds * NANOS_PER_SECOND + nanos
}

/// Nanoseconds per second. A unit conversion.
#[cfg(unix)]
const NANOS_PER_SECOND: u64 = 1_000_000_000;

/// See the unix version; elsewhere the monotonic clock of the trace.
#[cfg(not(unix))]
pub fn thread_cpu_clock() -> u64 {
    pm_trace::monotonic_clock()
}

#[cfg(test)]
mod tests {
    use super::*;
    use pm_trace::{Module, TraceLevel};

    fn entry(time: u64, thread: u32, item: TraceItem) -> TraceEntry {
        TraceEntry {
            time,
            thread,
            module: Module::GeometricAlgorithms,
            item,
        }
    }

    fn counted(n: u64) -> CounterSet {
        let mut c = CounterSet::default();
        c.count(Counter::SubdivisionPairs, n);
        c
    }

    fn record(entries: Vec<TraceEntry>) -> TraceRecord {
        TraceRecord {
            feature: "Fillet 1".to_string(),
            level: TraceLevel::Calls,
            entries,
            counters: CounterSet::default(),
            aborted: false,
        }
    }

    fn call(kind: CallKind, objects: [&'static str; 2], way: Option<&'static str>, ms: u64) -> IntersectionCall {
        IntersectionCall {
            test: "fillet/t".to_string(),
            feature: "Fillet 1".to_string(),
            kind,
            objects,
            way,
            time: Some(ms * NANOS_PER_MILLI),
            counters: CounterSet::default(),
        }
    }

    #[test]
    fn the_calls_of_a_record_carry_their_kinds_way_time_and_counters() {
        let ssi = Span::SurfaceIntersection("Plane", "Blend");
        let csi = Span::CurveSurfaceIntersection("Line", "Blend");
        let way = Span::IntersectionWay("Implicit");
        let general = Span::IntersectionWay("General");
        let record = record(vec![
            entry(0, 0, TraceItem::Begin(Span::Blend)),
            entry(10, 0, TraceItem::Begin(ssi)),
            entry(12, 0, TraceItem::Begin(way)),
            entry(13, 0, TraceItem::Begin(csi)),
            entry(15, 0, TraceItem::Begin(general)),
            entry(17, 0, TraceItem::End(general, counted(1))),
            entry(20, 0, TraceItem::End(csi, counted(1))),
            entry(30, 0, TraceItem::End(way, counted(3))),
            entry(40, 0, TraceItem::End(ssi, counted(3))),
            entry(50, 0, TraceItem::Begin(csi)),
            entry(51, 0, TraceItem::End(csi, CounterSet::default())),
            entry(60, 2, TraceItem::Begin(Span::Slot(0))),
            entry(61, 2, TraceItem::Begin(ssi)),
            entry(62, 2, TraceItem::End(ssi, CounterSet::default())),
            entry(63, 2, TraceItem::End(Span::Slot(0), CounterSet::default())),
            entry(70, 0, TraceItem::End(Span::Blend, counted(3))),
        ]);
        let calls = IntersectionCall::of("fillet/t", &record);
        let summary: Vec<_> = calls.iter().map(|c| (c.kind, c.objects, c.way, c.time)).collect();
        assert_eq!(
            summary,
            vec![
                (CallKind::CurveSurface, ["Line", "Blend"], Some("General"), Some(7)),
                (CallKind::SurfaceSurface, ["Plane", "Blend"], Some("Implicit"), Some(30)),
                (CallKind::CurveSurface, ["Line", "Blend"], None, Some(1)),
                (CallKind::SurfaceSurface, ["Plane", "Blend"], None, None),
            ]
        );
        assert_eq!(calls[1].counters.get(Counter::SubdivisionPairs), 3);
        assert_eq!(
            (calls[1].test.as_str(), calls[1].feature.as_str()),
            ("fillet/t", "Fillet 1")
        );
    }

    #[test]
    fn a_record_without_calls_has_none() {
        let record = record(vec![
            entry(0, 0, TraceItem::Begin(Span::Extrude)),
            entry(5, 0, TraceItem::End(Span::Extrude, CounterSet::default())),
        ]);
        assert!(IntersectionCall::of("extrude/t", &record).is_empty());
    }

    #[test]
    fn the_summary_counts_the_calls_over_the_target_and_lists_the_slowest() {
        let ssi = CallKind::SurfaceSurface;
        let mut calls: Vec<IntersectionCall> = (1..=20).map(|ms| call(ssi, ["Plane", "Cylinder"], None, ms)).collect();
        calls.push(call(ssi, ["Blend", "Sweep"], Some("General"), 159));
        calls.push(call(ssi, ["Blend", "Sweep"], Some("General"), 30));
        calls.push(call(ssi, ["Blend", "Torus"], Some("Sections"), 25));
        calls.push(call(CallKind::CurveSurface, ["Line", "Sweep"], Some("General"), 9));
        let mut untimed = call(ssi, ["Plane", "Plane"], None, 0);
        untimed.time = None;
        calls.push(untimed);
        let s = CallSummary::of(&calls, ssi, 2);
        assert_eq!((s.calls, s.untimed), (24, 1));
        assert_eq!(s.max, 159 * NANOS_PER_MILLI);
        assert_eq!(s.total, (210 + 159 + 30 + 25) * NANOS_PER_MILLI);
        // 23 timed calls: the median is the 12th (12 ms), the 95th percentile the 22nd (30 ms).
        assert_eq!(s.median, 12 * NANOS_PER_MILLI);
        assert_eq!(s.percentile, 30 * NANOS_PER_MILLI);
        assert_eq!((s.over, s.over_total), (3, (159 + 30 + 25) * NANOS_PER_MILLI));
        assert_eq!(
            s.over_by_pair,
            vec![
                (
                    "Blend x Sweep General".to_string(),
                    2,
                    159 * NANOS_PER_MILLI,
                    189 * NANOS_PER_MILLI
                ),
                (
                    "Blend x Torus Sections".to_string(),
                    1,
                    25 * NANOS_PER_MILLI,
                    25 * NANOS_PER_MILLI
                ),
            ]
        );
        let worst: Vec<Option<u64>> = s.worst.iter().map(|c| c.time).collect();
        assert_eq!(worst, vec![Some(159 * NANOS_PER_MILLI), Some(30 * NANOS_PER_MILLI)]);
        let text = s.text();
        assert!(text.starts_with("surface x surface: 24 calls (1 not timed)"), "{text}");
        assert!(text.contains("3 over 20 ms"), "{text}");
        let curves = CallSummary::of(&calls, CallKind::CurveSurface, 2);
        assert_eq!((curves.calls, curves.over), (1, 1));
    }

    #[test]
    fn a_summary_without_calls_is_empty() {
        let s = CallSummary::of(&[], CallKind::CurveSurface, DEFAULT_WORST);
        assert_eq!((s.calls, s.max, s.percentile, s.median, s.over), (0, 0, 0, 0, 0));
        assert!(s.worst.is_empty());
    }

    #[test]
    fn the_cpu_time_of_the_thread_grows_with_work() {
        let start = thread_cpu_clock();
        let mut x = 0u64;
        // Busy work the optimizer cannot remove, long enough for any resolution of the clock.
        for i in 0..2_000_000u64 {
            x = std::hint::black_box(x.wrapping_mul(31).wrapping_add(i));
        }
        assert!(thread_cpu_clock() > start, "{x}");
    }
}
