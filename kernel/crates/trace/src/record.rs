//! The recording of one feature, its text form, its comparison and its drawing.

use std::fmt::Write as _;

use crate::counter::CounterSet;
use crate::event::{DrawnShape, ObjectName, TraceCanvas, TraceEvent, TraceObject, TraceValue};
use crate::module::Module;
use crate::span::Span;

/// How much is recorded. The level holds for a whole feature.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum TraceLevel {
    /// Nothing. Costs one comparison per call site. The default.
    #[default]
    Off,
    /// Begin and end of every span with their times, and the counters. Costs one reading of the clock per begin and
    /// end and one addition per count; cheap enough for release builds.
    Spans,
    /// In addition a span for every call of an intersection of two surfaces or of a curve and a surface, with the
    /// kinds of both and the way of the search ([`Span::recorded_from`]). Costs two readings of the clock and two
    /// entries per call: a feature may make tens of thousands of such calls, too many for the recording of every test,
    /// so they are recorded only where the time and the counters of each call are measured.
    Calls,
    /// In addition a span for every approximation of a surface by a patch over a region, with the kind of the
    /// surface, the hash of its bits and the bits of the region ([`Span::SurfaceApproximation`]). Costs the hash of
    /// the surface, two readings of the clock and two entries per patch: a feature builds up to some hundred thousand
    /// patches, so they are recorded only where it is measured how often a patch repeats one of an earlier call.
    Pieces,
    /// In addition the key and the time of every step of an algorithm, without its text and values. Costs one reading
    /// of the clock and one entry per step, so that the time between two steps is that of the work between them and
    /// not that of copying a world for its picture. For measuring a walkthrough.
    Steps,
    /// In addition events with geometry and text. Costs what the events cost; for debugging.
    Full,
}

/// One entry of a recording.
#[derive(Debug)]
pub struct TraceEntry {
    /// Nanoseconds since the start of the feature, on a monotonic clock. Not deterministic.
    pub time: u64,
    /// Number of the thread, 0 for the thread of the feature. Not deterministic.
    pub thread: u32,
    /// The layer that recorded the entry.
    pub module: Module,
    /// What was recorded.
    pub item: TraceItem,
}

/// What an entry records.
#[derive(Debug)]
pub enum TraceItem {
    /// A span begins.
    Begin(Span),
    /// A span ends, with the counters that occurred in it, including its inner spans.
    End(Span, CounterSet),
    /// An event.
    Event(TraceEvent),
}

/// The recording of one feature.
///
/// Invariant: the entries form properly nested spans (every `Begin` has a later matching `End`), and parallel phases
/// appear in the order of their slots. Established by [`crate::Trace`], which closes spans left open by an abort.
#[derive(Debug)]
pub struct TraceRecord {
    /// The feature, as text for developers (e.g. `"Blend 1"`).
    pub feature: String,
    /// The level the feature was recorded at, any but [`TraceLevel::Off`].
    pub level: TraceLevel,
    /// The entries in deterministic order.
    pub entries: Vec<TraceEntry>,
    /// The sum of all counters of the feature.
    pub counters: CounterSet,
    /// The feature aborted with a bug; spans left open were closed at the time of the abort.
    pub aborted: bool,
}

/// Nanoseconds per millisecond, to show times in ms. A unit conversion.
const NANOS_PER_MILLI: f64 = 1e6;

/// Width of the column of the module in the log: the longest module name, `GeometricAlgorithms`, plus one space.
const MODULE_COLUMN: usize = 20;

/// Accuracy of the drawing with which [`TraceRecord::first_difference`] compares values, in mm. Two values that are
/// the same are bit-identical at any accuracy, because the kernel computes deterministically; the accuracy only
/// decides how many samples are compared. A tenth of a micrometre shows every difference a user could see while
/// keeping the drawings of large values small.
const COMPARE_CHORD: f64 = 1e-4;

/// Angular accuracy of the drawing with which [`TraceRecord::first_difference`] compares values, in rad. About 6°,
/// chosen for the same reason as [`COMPARE_CHORD`].
const COMPARE_ANGLE: f64 = 0.1;

impl TraceRecord {
    /// The time of the feature from its start to its last entry (the end of its outermost span), in ns; 0 without
    /// entries. Not deterministic.
    pub fn duration(&self) -> u64 {
        self.entries.last().map_or(0, |e| e.time)
    }

    /// The text form, one line per entry: time since the start of the feature in ms, thread, module, indentation by
    /// span, text. The end of a span shows its duration and the counters that are not zero.
    ///
    /// ```text
    ///      0.000 ms  T0  Features            ┬ Feature Blend 1
    ///      0.012 ms  T0  Operations          │┬ Blend
    ///      0.214 ms  T0  Operations          │┴ Blend  0.202 ms  NewtonSteps 112
    /// ```
    ///
    /// # Cost
    /// O(entries), plus what describing the values of events costs.
    pub fn log(&self) -> String {
        let mut out = String::new();
        let mut begins: Vec<u64> = Vec::new();
        for entry in &self.entries {
            let depth = match entry.item {
                TraceItem::End(..) => begins.len().saturating_sub(1),
                _ => begins.len(),
            };
            let _ = write!(
                out,
                "{:>10.3} ms  T{:<2} {:<width$}{}",
                entry.time as f64 / NANOS_PER_MILLI,
                entry.thread,
                entry.module.name(),
                "│".repeat(depth),
                width = MODULE_COLUMN
            );
            match &entry.item {
                TraceItem::Begin(span) => {
                    begins.push(entry.time);
                    let _ = write!(out, "┬ {}", self.span_text(*span));
                }
                TraceItem::End(span, counters) => {
                    let begin = begins.pop().unwrap_or(entry.time);
                    let duration = entry.time.saturating_sub(begin) as f64 / NANOS_PER_MILLI;
                    let _ = write!(out, "┴ {}  {duration:.3} ms", self.span_text(*span));
                    for (counter, value) in counters.nonzero() {
                        let _ = write!(out, "  {} {value}", counter.name());
                    }
                }
                TraceItem::Event(event) => {
                    let _ = write!(out, "  {}", event.text);
                    if !event.values.is_empty() {
                        let values: Vec<String> = event.values.iter().map(|v| v.describe()).collect();
                        let _ = write!(out, "  [{}]", values.join("; "));
                    }
                }
            }
            out.push('\n');
        }
        out
    }

    fn span_text(&self, span: Span) -> String {
        match span {
            Span::Feature => format!("Feature {}", self.feature),
            Span::Slot(index) => format!("Slot {index}"),
            Span::SurfaceIntersection(a, b) | Span::CurveSurfaceIntersection(a, b) => {
                format!("{} {a} x {b}", span.name())
            }
            Span::IntersectionWay(way) => format!("{} {way}", span.name()),
            other => other.name().to_string(),
        }
    }

    /// Index of the first entry in which `self` and `other` differ, ignoring `time` and `thread`. Values of events are
    /// compared by their description and their drawing. If one recording is a prefix of the other, the index is the
    /// length of the shorter one. Empty if both are equal.
    ///
    /// # Cost
    /// O(entries) plus drawing the values of the compared events.
    pub fn first_difference(&self, other: &TraceRecord) -> Option<usize> {
        let common = self.entries.len().min(other.entries.len());
        for i in 0..common {
            if !same_entry(&self.entries[i], &other.entries[i]) {
                return Some(i);
            }
        }
        if self.entries.len() == other.entries.len() {
            None
        } else {
            Some(common)
        }
    }

    /// Draws all values of all events with this accuracy and returns the recording without references to objects of
    /// the kernel, e.g. to write it to a file or send it to a visualizer.
    ///
    /// # Preconditions
    /// `chord` > 0 (in mm) and `angle` > 0 (in rad).
    ///
    /// # Cost
    /// O(entries) plus drawing every value.
    pub fn render(&self, chord: f64, angle: f64) -> RenderedTrace {
        let entries = self
            .entries
            .iter()
            .map(|e| RenderedEntry {
                time: e.time,
                thread: e.thread,
                module: e.module,
                item: match &e.item {
                    TraceItem::Begin(span) => RenderedItem::Begin(*span),
                    TraceItem::End(span, counters) => RenderedItem::End(*span, *counters),
                    TraceItem::Event(event) => RenderedItem::Event(render_event(event, chord, angle)),
                },
            })
            .collect();
        RenderedTrace {
            feature: self.feature.clone(),
            level: self.level,
            entries,
            counters: self.counters,
            aborted: self.aborted,
        }
    }
}

fn render_event(event: &TraceEvent, chord: f64, angle: f64) -> RenderedEvent {
    let values = event
        .values
        .iter()
        .map(|v| RenderedValue::of(v.as_ref(), chord, angle))
        .collect();
    RenderedEvent {
        text: event.text.clone(),
        objects: event.objects.clone(),
        values,
    }
}

fn same_entry(a: &TraceEntry, b: &TraceEntry) -> bool {
    if a.module != b.module {
        return false;
    }
    match (&a.item, &b.item) {
        (TraceItem::Begin(x), TraceItem::Begin(y)) => x == y,
        (TraceItem::End(x, cx), TraceItem::End(y, cy)) => x == y && cx == cy,
        (TraceItem::Event(x), TraceItem::Event(y)) => {
            render_event(x, COMPARE_CHORD, COMPARE_ANGLE).same_as(&render_event(y, COMPARE_CHORD, COMPARE_ANGLE))
        }
        _ => false,
    }
}

/// A recording with every value drawn, without references to objects of the kernel.
#[derive(Clone, Debug)]
pub struct RenderedTrace {
    /// The feature, as text for developers.
    pub feature: String,
    /// The level the feature was recorded at.
    pub level: TraceLevel,
    /// The entries in the order of the recording.
    pub entries: Vec<RenderedEntry>,
    /// The sum of all counters of the feature.
    pub counters: CounterSet,
    /// The feature aborted with a bug.
    pub aborted: bool,
}

/// One drawn entry, as [`TraceEntry`].
#[derive(Clone, Debug)]
pub struct RenderedEntry {
    /// Nanoseconds since the start of the feature.
    pub time: u64,
    /// Number of the thread, 0 for the thread of the feature.
    pub thread: u32,
    /// The layer that recorded the entry.
    pub module: Module,
    /// What was recorded.
    pub item: RenderedItem,
}

/// What a drawn entry records, as [`TraceItem`].
#[derive(Clone, Debug)]
pub enum RenderedItem {
    /// A span begins.
    Begin(Span),
    /// A span ends, with its counters.
    End(Span, CounterSet),
    /// A drawn event.
    Event(RenderedEvent),
}

/// A drawn event.
#[derive(Clone, Debug)]
pub struct RenderedEvent {
    /// For developers.
    pub text: String,
    /// Objects of the world the event concerns.
    pub objects: Vec<TraceObject>,
    /// The drawn values, in the order of the event.
    pub values: Vec<RenderedValue>,
}

impl RenderedEvent {
    /// True if text, objects and every value are the same, the shapes bit for bit.
    ///
    /// # Cost
    /// O(numbers of all shapes), no allocation.
    pub fn same_as(&self, other: &RenderedEvent) -> bool {
        self.text == other.text
            && self.objects == other.objects
            && self.values.len() == other.values.len()
            && self.values.iter().zip(&other.values).all(|(a, b)| a.same_as(b))
    }
}

/// A drawn value.
#[derive(Clone, Debug)]
pub struct RenderedValue {
    /// The description of the value for the log.
    pub description: String,
    /// The shapes it drew, in order.
    pub shapes: Vec<DrawnShape>,
    /// The names of the objects it drew, as far as it gave them.
    pub names: Vec<ObjectName>,
}

impl RenderedValue {
    /// Draws one value with this accuracy, e.g. a value a debugger shows outside of any recording.
    ///
    /// # Preconditions
    /// `chord` > 0 (in mm) and `angle` > 0 (in rad).
    ///
    /// # Cost
    /// What drawing the value costs.
    pub fn of(value: &dyn TraceValue, chord: f64, angle: f64) -> RenderedValue {
        let mut canvas = TraceCanvas::new(chord, angle);
        value.render(&mut canvas);
        let names = canvas.names().to_vec();
        RenderedValue {
            description: value.describe(),
            shapes: canvas.into_shapes(),
            names,
        }
    }

    /// True if the description, every shape and the names are the same, the shapes bit for bit.
    ///
    /// # Cost
    /// O(numbers of all shapes), no allocation.
    pub fn same_as(&self, other: &RenderedValue) -> bool {
        self.description == other.description
            && self.shapes.len() == other.shapes.len()
            && self.shapes.iter().zip(&other.shapes).all(|(a, b)| a.same_as(b))
            && self.names == other.names
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::counter::Counter;
    use crate::event::TraceShape;
    use crate::module::TopologyKind;

    struct Points(Vec<f64>);

    impl TraceValue for Points {
        fn describe(&self) -> String {
            format!("{} points", self.0.len() / 3)
        }

        fn render(&self, canvas: &mut TraceCanvas) {
            canvas.points(&self.0);
        }
    }

    fn entry(time: u64, module: Module, item: TraceItem) -> TraceEntry {
        TraceEntry {
            time,
            thread: 0,
            module,
            item,
        }
    }

    fn event(x: f64) -> TraceItem {
        TraceItem::Event(TraceEvent::new(
            "intersection".to_string(),
            vec![TraceObject::new(TopologyKind::Face, 12)],
            vec![Arc::new(Points(vec![x, 0.0, 0.0]))],
        ))
    }

    fn record(x: f64, time: u64) -> TraceRecord {
        let mut counters = CounterSet::default();
        counters.count(Counter::NewtonSteps, 112);
        TraceRecord {
            feature: "Blend 1".to_string(),
            level: TraceLevel::Full,
            entries: vec![
                entry(0, Module::Features, TraceItem::Begin(Span::Feature)),
                entry(time, Module::Operations, TraceItem::Begin(Span::Blend)),
                entry(time + 1, Module::Geometry, event(x)),
                entry(
                    time + 2_000_000,
                    Module::Operations,
                    TraceItem::End(Span::Blend, counters),
                ),
                entry(
                    time + 3_000_000,
                    Module::Features,
                    TraceItem::End(Span::Feature, counters),
                ),
            ],
            counters,
            aborted: false,
        }
    }

    #[test]
    fn log_has_one_line_per_entry_with_indentation_and_counters() {
        let log = record(1.0, 12_000).log();
        let lines: Vec<&str> = log.lines().collect();
        assert_eq!(lines.len(), 5);
        assert!(lines[0].contains("0.000 ms  T0  Features") && lines[0].ends_with("┬ Feature Blend 1"));
        assert!(lines[1].ends_with("│┬ Blend"));
        assert!(lines[2].contains("││  intersection  [1 points]"));
        assert!(lines[3].contains("│┴ Blend  2.000 ms  NewtonSteps 112"));
        assert!(lines[4].contains("┴ Feature Blend 1  3.012 ms"));
    }

    #[test]
    fn the_duration_is_the_time_of_the_last_entry() {
        assert_eq!(record(1.0, 12_000).duration(), 3_012_000);
        let empty = TraceRecord {
            entries: vec![],
            ..record(1.0, 0)
        };
        assert_eq!(empty.duration(), 0);
    }

    #[test]
    fn first_difference_ignores_time_and_thread() {
        let a = record(1.0, 12_000);
        let mut b = record(1.0, 99_000);
        b.entries[1].thread = 5;
        assert_eq!(a.first_difference(&b), None);
    }

    #[test]
    fn first_difference_finds_a_different_value() {
        assert_eq!(record(1.0, 0).first_difference(&record(1.5, 0)), Some(2));
    }

    #[test]
    fn first_difference_of_a_prefix_is_its_length() {
        let a = record(1.0, 0);
        let mut b = record(1.0, 0);
        b.entries.truncate(3);
        assert_eq!(a.first_difference(&b), Some(3));
        assert_eq!(b.first_difference(&a), Some(3));
    }

    #[test]
    fn render_draws_every_value() {
        let rendered = record(2.0, 0).render(0.01, 0.1);
        assert_eq!(rendered.entries.len(), 5);
        match &rendered.entries[2].item {
            RenderedItem::Event(e) => {
                assert_eq!(e.values[0].description, "1 points");
                assert!(
                    e.values[0].shapes[0]
                        .shape
                        .same_as(&TraceShape::Points(vec![2.0, 0.0, 0.0]))
                );
            }
            other => panic!("expected an event, got {other:?}"),
        }
        assert_eq!(rendered.counters.get(Counter::NewtonSteps), 112);
    }

    #[test]
    fn a_value_renders_as_in_an_event() {
        let value = Points(vec![1.0, 2.0, 3.0]);
        let alone = RenderedValue::of(&value, 0.01, 0.1);
        let in_event = render_event(
            &TraceEvent::new(String::new(), Vec::new(), vec![Arc::new(Points(vec![1.0, 2.0, 3.0]))]),
            0.01,
            0.1,
        );
        assert!(alone.same_as(&in_event.values[0]));
        assert_eq!(alone.description, "1 points");
    }
}
