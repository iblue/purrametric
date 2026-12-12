//! Recording on the current thread: [`Trace`] and the parallel phases [`TraceFork`].
//!
//! The recording of the running feature lives in a thread local, installed by [`Trace::record`] for the duration of
//! its body. Next to it a second thread local holds only the level, so that the check at every call site is one read
//! of a thread local and one comparison.

use std::cell::{Cell, RefCell};
use std::sync::OnceLock;
use std::sync::atomic::{AtomicU32, Ordering};
use std::thread::{self, ThreadId};
use std::time::Instant;

use crate::counter::{Counter, CounterSet};
use crate::event::TraceEvent;
use crate::module::Module;
use crate::record::{TraceEntry, TraceItem, TraceLevel, TraceRecord};
use crate::span::Span;
use crate::stop;

/// A monotonic clock in nanoseconds since an arbitrary origin.
///
/// The application chooses the clock, as it chooses the sink: the kernel is a library and does not know where it
/// runs. Natively this is [`monotonic_clock`]. WebAssembly without a host (`wasm32-unknown-unknown`) has no clock in
/// the standard library, so the transport there passes a clock of its host, e.g. one based on `performance.now()`.
/// A plain function, not a trait object: it is called twice per span and must be shareable with the threads of a
/// parallel phase.
pub type Clock = fn() -> u64;

/// Nanoseconds since the first call in this process, on [`Instant`].
///
/// The origin is a process-wide value set once; it only shifts every reading by the same amount and is never used to
/// decide anything. Not available on `wasm32-unknown-unknown`, where `Instant` aborts.
///
/// # Cost
/// One reading of the system clock.
pub fn monotonic_clock() -> u64 {
    static ORIGIN: OnceLock<Instant> = OnceLock::new();
    let origin = *ORIGIN.get_or_init(Instant::now);
    u64::try_from(origin.elapsed().as_nanos()).unwrap_or(u64::MAX)
}

/// Whether this build records steps. The kernel as WebAssembly does not: walkthroughs run on the native kernel, and the
/// branch that is never taken takes the texts and closures of the steps out of the module, which ships to every user
/// (0.5% larger than without steps instead of 3.4%).
const RECORDS_STEPS: bool = !cfg!(target_arch = "wasm32");

thread_local! {
    /// The level of the recording on this thread, `Off` without one. Mirrors [`RECORDING`] for the fast check.
    static LEVEL: Cell<TraceLevel> = const { Cell::new(TraceLevel::Off) };
    /// The recording on this thread, if any.
    static RECORDING: RefCell<Option<Recording>> = const { RefCell::new(None) };
    /// The number of this thread in logs, 0 until assigned.
    static THREAD_NUMBER: Cell<u32> = const { Cell::new(0) };
    /// True inside [`Trace::detail`]: the solvers record their iterations.
    static DETAIL: Cell<bool> = const { Cell::new(false) };
}

/// The next number for a thread that records a slot. Starts after 0, the number of the thread of a feature. Only for
/// display; never used to decide anything.
static NEXT_THREAD_NUMBER: AtomicU32 = AtomicU32::new(1);

fn thread_number() -> u32 {
    THREAD_NUMBER.with(|n| {
        if n.get() == 0 {
            n.set(NEXT_THREAD_NUMBER.fetch_add(1, Ordering::Relaxed));
        }
        n.get()
    })
}

/// A span that is open in a recording.
struct Open {
    span: Span,
    module: Module,
    counters: CounterSet,
}

/// The state of a recording on one thread.
///
/// Invariant: `open` holds the spans begun and not yet ended, innermost last; their `Begin` entries are in `entries`.
struct Recording {
    level: TraceLevel,
    clock: Clock,
    origin: u64,
    thread: u32,
    entries: Vec<TraceEntry>,
    open: Vec<Open>,
    /// Counters that occurred outside every span, and the sums of closed outermost spans.
    outside: CounterSet,
    aborted: bool,
}

impl Recording {
    fn new(level: TraceLevel, clock: Clock, origin: u64, thread: u32) -> Recording {
        Recording {
            level,
            clock,
            origin,
            thread,
            entries: Vec::new(),
            open: Vec::new(),
            outside: CounterSet::default(),
            aborted: false,
        }
    }

    /// The time of the recording: since its start.
    fn now(&self) -> u64 {
        (self.clock)().saturating_sub(self.origin)
    }

    fn push(&mut self, module: Module, item: TraceItem) {
        self.push_at(self.now(), module, item);
    }

    fn push_at(&mut self, time: u64, module: Module, item: TraceItem) {
        self.entries.push(TraceEntry {
            time,
            thread: self.thread,
            module,
            item,
        });
    }

    fn begin(&mut self, span: Span, module: Module) -> usize {
        self.push(module, TraceItem::Begin(span));
        self.open.push(Open {
            span,
            module,
            counters: CounterSet::default(),
        });
        self.open.len() - 1
    }

    /// Ends the span at `depth` and every span above it, which an abort left open.
    fn end(&mut self, depth: usize, aborting: bool) {
        if aborting || self.open.len() > depth + 1 {
            self.aborted = true;
        }
        while self.open.len() > depth {
            self.close_innermost();
        }
    }

    fn close_innermost(&mut self) {
        if let Some(open) = self.open.pop() {
            self.push(open.module, TraceItem::End(open.span, open.counters));
            *self.counters_mut() += open.counters;
        }
    }

    fn counters_mut(&mut self) -> &mut CounterSet {
        match self.open.last_mut() {
            Some(open) => &mut open.counters,
            None => &mut self.outside,
        }
    }

    /// Closes what is still open and returns entries and counters.
    fn finish(mut self) -> (Vec<TraceEntry>, CounterSet, bool) {
        if !self.open.is_empty() {
            self.aborted = true;
            while !self.open.is_empty() {
                self.close_innermost();
            }
        }
        (self.entries, self.outside, self.aborted)
    }
}

/// Replaces the recording of this thread and returns the previous one.
fn swap(recording: Option<Recording>) -> Option<Recording> {
    let level = recording.as_ref().map_or(TraceLevel::Off, |r| r.level);
    let previous = RECORDING.with(|r| r.replace(recording));
    LEVEL.set(level);
    previous
}

/// Runs `f` on the recording of this thread, if there is one and it is not borrowed.
fn with_recording(f: impl FnOnce(&mut Recording)) {
    RECORDING.with(|r| {
        if let Ok(mut r) = r.try_borrow_mut()
            && let Some(r) = r.as_mut()
        {
            f(r);
        }
    });
}

/// [`Trace::count`] with a recording: apart, so that the check of the level is all that is inlined at a call.
#[inline(never)]
fn count_recorded(counter: Counter, n: u64) {
    with_recording(|r| r.counters_mut().count(counter, n));
}

/// A recording installed on this thread for the duration of a body. Dropping it, also while unwinding, restores the
/// recording that was there before.
struct Scope {
    previous: Option<Option<Recording>>,
}

impl Scope {
    fn enter(recording: Option<Recording>) -> Scope {
        Scope {
            previous: Some(swap(recording)),
        }
    }

    /// Restores the previous recording and returns the one this scope installed.
    fn leave(mut self) -> Option<Recording> {
        match self.previous.take() {
            Some(previous) => swap(previous),
            None => None,
        }
    }
}

impl Drop for Scope {
    fn drop(&mut self) {
        if let Some(previous) = self.previous.take() {
            swap(previous);
        }
    }
}

/// Restores the flag of [`Trace::detail`] when dropped, also while unwinding.
struct DetailGuard {
    before: bool,
}

impl Drop for DetailGuard {
    fn drop(&mut self) {
        DETAIL.set(self.before);
    }
}

/// Ends a span when dropped, also while unwinding; then the recording is marked as aborted.
struct SpanGuard {
    depth: usize,
}

impl Drop for SpanGuard {
    fn drop(&mut self) {
        let aborting = thread::panicking();
        let depth = self.depth;
        with_recording(|r| r.end(depth, aborting));
    }
}

/// Entry point of every layer into the trace. Has no state the caller passes: the recording of the running feature
/// hangs on the thread.
pub enum Trace {}

impl Trace {
    /// Runs `body` and brackets it with `Begin` and `End` from the level the span is recorded from
    /// ([`Span::recorded_from`]); below it only `body` runs.
    ///
    /// If `body` unwinds, the span still ends, at the time of the abort, and the recording is marked as aborted.
    ///
    /// The entry of a span is a check of the stop token ([`crate::Stop`]): it unwinds with [`crate::Stopped`] if the
    /// request of this thread was stopped.
    ///
    /// # Cost
    /// Below the level of the span one comparison and the check of a stop. Otherwise two readings of the clock and two
    /// entries; not for inner loops.
    pub fn span<T>(span: Span, module: Module, body: impl FnOnce() -> T) -> T {
        stop::check();
        if LEVEL.get() < span.recorded_from() {
            return body();
        }
        let mut depth = None;
        with_recording(|r| depth = Some(r.begin(span, module)));
        let _guard = depth.map(|depth| SpanGuard { depth });
        body()
    }

    /// Adds `n` to the counter in the innermost open span. At `Off` nothing.
    ///
    /// A count is a check of the stop token ([`crate::Stop`]): it unwinds with [`crate::Stopped`] if the request of
    /// this thread was stopped. The counters sit in the inner loops of the kernel, so they are where a stop takes
    /// effect; a loop that is to be stoppable counts its rounds.
    ///
    /// # Cost
    /// At `Off` one comparison and the check of a stop (one relaxed atomic read while no stop is pending), inline at
    /// the call. Otherwise also one addition into the buffer of the thread.
    #[inline]
    pub fn count(counter: Counter, n: u64) {
        stop::check();
        if LEVEL.get() == TraceLevel::Off {
            return;
        }
        count_recorded(counter, n);
    }

    /// At `Full`, calls `build` and appends the event. Otherwise `build` is not called, so nothing is computed or
    /// copied. Whatever only the trace needs (a text, a clone of a world) is therefore computed inside `build`.
    ///
    /// # Cost
    /// Below `Full` one comparison. At `Full` what `build` costs plus one entry.
    pub fn event(module: Module, build: impl FnOnce() -> TraceEvent) {
        if LEVEL.get() != TraceLevel::Full {
            return;
        }
        let event = build();
        with_recording(|r| r.push(module, TraceItem::Event(event)));
    }

    /// Records a step of an algorithm: from [`TraceLevel::Steps`] its key, the line that recorded it and the time, and
    /// at `Full` also its text and values, the result of `build`.
    ///
    /// # Parameters
    /// - `module`: the module the step belongs to.
    /// - `step`: the key of the step, e.g. `"blend.B1"`.
    /// - `build`: makes the text and the values; called only at `Full`.
    ///
    /// # Cost
    /// Below `Steps` one comparison. At `Steps` one reading of the clock and one entry. At `Full` also what `build`
    /// costs.
    #[track_caller]
    pub fn step(
        module: Module,
        step: &'static str,
        build: impl FnOnce() -> (String, Vec<std::sync::Arc<dyn crate::event::TraceValue>>),
    ) {
        if !Self::records_steps() {
            return;
        }
        let event = Self::step_event(step, std::panic::Location::caller(), build);
        with_recording(|r| r.push(module, TraceItem::Event(event)));
    }

    /// As [`Trace::step`], for a step that is recorded after its work, with the time the work ended: the levels of a
    /// subdivision, which is only known to have been a level when the next one starts.
    ///
    /// # Parameters
    /// - `time`: when the work of the step ended, from [`Trace::now`]; `None` records the current time.
    /// - `module`: the module the step belongs to.
    /// - `step`: the key of the step.
    /// - `build`: makes the text and the values; called only at `Full`.
    ///
    /// # Cost
    /// As [`Trace::step`], without a reading of the clock where `time` is given.
    #[track_caller]
    pub fn step_at(
        time: Option<u64>,
        module: Module,
        step: &'static str,
        build: impl FnOnce() -> (String, Vec<std::sync::Arc<dyn crate::event::TraceValue>>),
    ) {
        if !Self::records_steps() {
            return;
        }
        let event = Self::step_event(step, std::panic::Location::caller(), build);
        with_recording(|r| {
            let at = time.unwrap_or_else(|| r.now());
            r.push_at(at, module, TraceItem::Event(event));
        });
    }

    /// The event of a step: its text and values only at `Full`.
    fn step_event(
        step: &'static str,
        caller: &'static std::panic::Location<'static>,
        build: impl FnOnce() -> (String, Vec<std::sync::Arc<dyn crate::event::TraceValue>>),
    ) -> TraceEvent {
        let (text, values) = if LEVEL.get() == TraceLevel::Full {
            build()
        } else {
            (String::new(), Vec::new())
        };
        let mut event = TraceEvent::new(text, Vec::new(), values);
        event.step = step;
        event.location = (caller.file(), caller.line());
        event
    }

    /// The time of the running recording since its start, `None` without one. Only to pass to [`Trace::step_at`].
    pub fn now() -> Option<u64> {
        let mut now = None;
        with_recording(|r| now = Some(r.now()));
        now
    }

    /// True where steps are recorded. Only to decide whether to keep what a later step needs.
    pub fn records_steps() -> bool {
        RECORDS_STEPS && LEVEL.get() >= TraceLevel::Steps
    }

    /// Runs `body` with the solvers below recording their iterations, from [`TraceLevel::Steps`]: they run far too
    /// often to record everywhere, so the step that explains a solver asks for it around the one call it shows.
    ///
    /// The flag is restored also when `body` unwinds.
    ///
    /// # Cost
    /// Two writes of a thread local.
    pub fn detail<T>(body: impl FnOnce() -> T) -> T {
        let _restore = DetailGuard {
            before: DETAIL.replace(Self::records_steps()),
        };
        body()
    }

    /// True inside [`Trace::detail`] from [`TraceLevel::Steps`]. Only to decide whether to record.
    pub fn in_detail() -> bool {
        DETAIL.get()
    }

    /// The level of the running recording, `Off` without one (e.g. in a unit test).
    ///
    /// Only to decide whether to record, never to decide a result.
    pub fn level() -> TraceLevel {
        LEVEL.get()
    }

    /// Installs a recording for `body` on this thread, with time 0 at the call, and returns it afterwards. Empty at
    /// `Off`, and then nothing inside `body` records, even if the thread already had a recording. A recording that was
    /// installed before is restored afterwards, also if `body` unwinds.
    ///
    /// `feature` names the feature for developers (e.g. `"Blend 1"`); the trace knows no names of features. `clock`
    /// is read for every span and event. Only for the boundary at the feature and for tests.
    ///
    /// # Cost
    /// One allocation for the entries, growing with them.
    pub fn record<T>(
        level: TraceLevel,
        feature: String,
        clock: Clock,
        body: impl FnOnce() -> T,
    ) -> (T, Option<TraceRecord>) {
        let recording = (level != TraceLevel::Off).then(|| Recording::new(level, clock, clock(), 0));
        let scope = Scope::enter(recording);
        let result = body();
        let record = scope.leave().map(|r| {
            let level = r.level;
            let (entries, counters, aborted) = r.finish();
            TraceRecord {
                feature,
                level,
                entries,
                counters,
                aborted,
            }
        });
        (result, record)
    }

    /// Runs `body` with no recording on this thread: nothing inside it is recorded or counted, as at `Off`, and the
    /// recording that was installed before is restored afterwards, also if `body` unwinds. For work that is no part
    /// of what the feature does: a check of a result against a second way to compute it, which leaves the record and
    /// the counters of the feature as they are without the check; and the build of a process-wide table that depends
    /// only on constants, which is work of the process, so that the counters of a feature do not depend on which
    /// feature asked for the table first. A stop ([`crate::Stop`]) still reaches `body`.
    ///
    /// # Cost
    /// Two swaps of the recording of the thread.
    pub fn unrecorded<T>(body: impl FnOnce() -> T) -> T {
        let _scope = Scope::enter(None);
        body()
    }

    /// Prepares a parallel phase with `slots` slots inside the innermost open span. `module` is the layer that runs
    /// the phase; the slot spans are recorded under it.
    ///
    /// Parallel phases follow one pattern: a list of fixed length, every result in its slot, then one thread that
    /// processes the slots in index order. The trace follows it: `fork` before the phase, every slot in
    /// [`TraceFork::run_slot`] on whatever thread, then [`TraceFork::join`] on this thread. Only the place in the
    /// kernel that implements the pattern calls these, never single algorithms.
    ///
    /// # Preconditions
    /// `slots` fits in `u32`.
    pub fn fork(module: Module, slots: usize) -> TraceFork {
        assert!(
            u32::try_from(slots).is_ok(),
            "a parallel phase has at most u32::MAX slots, got {slots}"
        );
        let mut timing = None;
        let mut level = TraceLevel::Off;
        RECORDING.with_borrow(|r| {
            if let Some(r) = r {
                timing = Some((r.clock, r.origin));
                level = r.level;
            }
        });
        TraceFork {
            level,
            timing,
            module,
            slots,
            owner: thread::current().id(),
        }
    }
}

/// The preparation of a parallel phase, shared by the threads that run its slots.
///
/// Invariant: `timing` is present exactly if `level` is not `Off`, taken from the recording that forked.
#[derive(Clone, Copy, Debug)]
pub struct TraceFork {
    level: TraceLevel,
    timing: Option<(Clock, u64)>,
    module: Module,
    slots: usize,
    owner: ThreadId,
}

impl TraceFork {
    /// On the thread that processes slot `index`: records `body` into a buffer of its own, bracketed by the span
    /// `Slot(index)`, without a lock. At `Off` only `body` runs, unrecorded, and the buffer is empty.
    ///
    /// # Preconditions
    /// `index` < the number of slots.
    ///
    /// # Cost
    /// Two readings of the clock and the entries of `body`, into a buffer of its own.
    pub fn run_slot<T>(&self, index: usize, body: impl FnOnce() -> T) -> (T, TraceBuffer) {
        assert!(index < self.slots, "slot {index} of a phase with {} slots", self.slots);
        let Some((clock, origin)) = self.timing else {
            // Nothing is recorded, also not into the recording of the thread that runs the slot: a thread that waits
            // for its own slots takes the slots of other phases meanwhile.
            return (Trace::unrecorded(body), TraceBuffer::default());
        };
        let thread = if thread::current().id() == self.owner {
            0
        } else {
            thread_number()
        };
        let slot = u32::try_from(index).expect("the number of slots fits in u32, checked by Trace::fork");
        let scope = Scope::enter(Some(Recording::new(self.level, clock, origin, thread)));
        let result = Trace::span(Span::Slot(slot), self.module, body);
        let buffer = scope.leave().map_or_else(TraceBuffer::default, |r| {
            let (entries, counters, _) = r.finish();
            TraceBuffer { entries, counters }
        });
        (result, buffer)
    }

    /// On the thread that forked, after all slots ran: appends the buffers in the order of the slots and adds their
    /// counters to the innermost open span. `buffers[i]` belongs to slot `i`. The order of the entries is thereby a
    /// function of the input, whichever thread ran which slot when.
    ///
    /// # Preconditions
    /// One buffer per slot; called on the thread that forked.
    ///
    /// # Cost
    /// O(entries of the buffers), moves them.
    pub fn join(self, buffers: Vec<TraceBuffer>) {
        assert_eq!(buffers.len(), self.slots, "one buffer per slot");
        assert_eq!(
            thread::current().id(),
            self.owner,
            "a parallel phase is joined on the thread that forked it"
        );
        if self.timing.is_none() {
            return;
        }
        with_recording(|r| {
            for buffer in buffers {
                r.entries.extend(buffer.entries);
                *r.counters_mut() += buffer.counters;
            }
        });
    }
}

/// Entries and counters of one slot of a parallel phase, until [`TraceFork::join`] takes them over.
#[derive(Debug, Default)]
pub struct TraceBuffer {
    /// The entries of the slot, beginning with its `Slot` span.
    pub entries: Vec<TraceEntry>,
    /// The sum of the counters of the slot.
    pub counters: CounterSet,
}

#[cfg(test)]
mod tests {
    use std::panic::{AssertUnwindSafe, catch_unwind};
    use std::sync::atomic::AtomicU64;

    use super::*;

    /// A clock that advances by one microsecond per reading, so that tests see distinct, predictable times.
    fn ticking_clock() -> u64 {
        const TICK: u64 = 1_000;
        static NOW: AtomicU64 = AtomicU64::new(0);
        NOW.fetch_add(TICK, Ordering::Relaxed)
    }

    fn items(record: &TraceRecord) -> Vec<String> {
        record
            .entries
            .iter()
            .map(|e| match &e.item {
                TraceItem::Begin(s) => format!("+{:?}", s),
                TraceItem::End(s, c) => format!("-{:?}:{}", s, c.get(Counter::NewtonSteps)),
                TraceItem::Event(ev) => format!("!{}", ev.text),
            })
            .collect()
    }

    fn record<T>(level: TraceLevel, body: impl FnOnce() -> T) -> (T, Option<TraceRecord>) {
        Trace::record(level, "Test 1".to_string(), ticking_clock, body)
    }

    #[test]
    fn off_records_nothing_and_builds_no_event() {
        let (value, record) = record(TraceLevel::Off, || {
            assert_eq!(Trace::level(), TraceLevel::Off);
            Trace::event(Module::Numerics, || panic!("build must not run at Off"));
            Trace::count(Counter::NewtonSteps, 1);
            Trace::span(Span::SketchSolve, Module::Sketch, || 42)
        });
        assert_eq!(value, 42);
        assert!(record.is_none());
    }

    #[test]
    fn what_runs_unrecorded_leaves_the_record_and_its_counters_as_they_are() {
        let (value, first) = record(TraceLevel::Full, || {
            Trace::span(Span::SketchSolve, Module::Sketch, || {
                Trace::count(Counter::NewtonSteps, 1);
                let inside = Trace::unrecorded(|| {
                    assert_eq!(Trace::level(), TraceLevel::Off);
                    Trace::count(Counter::NewtonSteps, 5);
                    Trace::event(Module::Numerics, || panic!("build must not run unrecorded"));
                    Trace::span(Span::SketchSolve, Module::Sketch, || 7)
                });
                assert_eq!(Trace::level(), TraceLevel::Full, "the recording is back");
                Trace::count(Counter::NewtonSteps, 2);
                inside
            })
        });
        assert_eq!(value, 7);
        let first = first.expect("recorded at Full");
        assert_eq!(items(&first), vec!["+SketchSolve", "-SketchSolve:3"]);
        assert_eq!(first.counters.get(Counter::NewtonSteps), 3);
        assert!(!first.aborted);
        // The recording comes back when the body unwinds too.
        let (_, second) = record(TraceLevel::Full, || {
            let unwound = catch_unwind(AssertUnwindSafe(|| Trace::unrecorded(|| panic!("inside"))));
            assert!(unwound.is_err());
            Trace::count(Counter::NewtonSteps, 4);
        });
        assert_eq!(second.expect("recorded at Full").counters.get(Counter::NewtonSteps), 4);
        // Without a recording it runs the body and installs none.
        assert_eq!(Trace::unrecorded(|| 3), 3);
        assert_eq!(Trace::level(), TraceLevel::Off);
    }

    /// The keys of the steps of a recording with their texts.
    fn steps(record: &TraceRecord) -> Vec<(&'static str, String)> {
        record
            .entries
            .iter()
            .filter_map(|e| match &e.item {
                TraceItem::Event(event) if !event.step.is_empty() => Some((event.step, event.text.clone())),
                _ => None,
            })
            .collect()
    }

    /// A step that names its text.
    fn step() {
        Trace::step(Module::Numerics, "num.test", || ("text".to_string(), Vec::new()));
    }

    #[test]
    fn a_step_is_recorded_from_the_level_of_steps_and_built_only_at_full() {
        let (_, spans) = record(TraceLevel::Spans, || {
            Trace::step(Module::Numerics, "num.test", || panic!("build must not run at Spans"));
        });
        assert_eq!(steps(&spans.expect("recorded")), vec![]);
        let (_, keys) = record(TraceLevel::Steps, || {
            Trace::step(Module::Numerics, "num.test", || panic!("build must not run at Steps"));
        });
        assert_eq!(steps(&keys.expect("recorded")), vec![("num.test", String::new())]);
        let (_, full) = record(TraceLevel::Full, step);
        assert_eq!(steps(&full.expect("recorded")), vec![("num.test", "text".to_string())]);
    }

    #[test]
    fn a_step_knows_the_line_that_recorded_it() {
        let (_, full) = record(TraceLevel::Full, step);
        let full = full.expect("recorded");
        let located = full.entries.iter().find_map(|e| match &e.item {
            TraceItem::Event(event) => Some(event.location),
            _ => None,
        });
        assert!(located.expect("a step").0.ends_with("recorder.rs"));
    }

    #[test]
    fn a_step_at_a_time_keeps_it() {
        let (_, record) = record(TraceLevel::Steps, || {
            let time = Trace::now();
            assert!(time.is_some());
            step();
            Trace::step_at(time, Module::Numerics, "num.earlier", || (String::new(), Vec::new()));
        });
        let record = record.expect("recorded");
        assert!(record.entries[1].time <= record.entries[0].time);
    }

    #[test]
    fn without_a_recording_there_is_no_time_and_no_step() {
        assert_eq!(Trace::now(), None);
        assert!(!Trace::records_steps());
    }

    #[test]
    fn detail_holds_inside_its_body_from_the_level_of_steps() {
        let inside = |level| {
            record(level, || {
                assert!(!Trace::in_detail());
                let held = Trace::detail(Trace::in_detail);
                assert!(!Trace::in_detail());
                held
            })
            .0
        };
        assert!(!inside(TraceLevel::Spans));
        assert!(inside(TraceLevel::Steps));
        assert!(inside(TraceLevel::Full));
    }

    #[test]
    fn without_recording_the_level_is_off() {
        assert_eq!(Trace::level(), TraceLevel::Off);
        assert_eq!(Trace::span(Span::Naming, Module::Features, || 1), 1);
    }

    #[test]
    fn spans_nest_and_sum_their_counters() {
        let (_, record) = record(TraceLevel::Spans, || {
            Trace::span(Span::Feature, Module::Features, || {
                Trace::count(Counter::NewtonSteps, 2);
                Trace::span(Span::Blend, Module::Operations, || {
                    Trace::count(Counter::NewtonSteps, 3)
                });
                Trace::event(Module::Geometry, || panic!("build must not run at Spans"));
            })
        });
        let record = record.expect("recorded at Spans");
        assert_eq!(items(&record), vec!["+Feature", "+Blend", "-Blend:3", "-Feature:5"]);
        assert_eq!(record.counters.get(Counter::NewtonSteps), 5);
        assert_eq!(record.feature, "Test 1");
        assert!(!record.aborted);
        assert!(record.entries.windows(2).all(|w| w[0].time < w[1].time));
    }

    #[test]
    fn the_calls_of_intersections_are_recorded_from_their_level() {
        let call = || {
            Trace::span(Span::Blend, Module::Operations, || {
                Trace::span(
                    Span::SurfaceIntersection("Plane", "Blend"),
                    Module::GeometricAlgorithms,
                    || {
                        Trace::span(Span::IntersectionWay("Implicit"), Module::GeometricAlgorithms, || {
                            Trace::count(Counter::NewtonSteps, 4)
                        })
                    },
                )
            })
        };
        let (_, spans) = record(TraceLevel::Spans, call);
        assert_eq!(items(&spans.expect("recorded")), vec!["+Blend", "-Blend:4"]);
        let (_, calls) = record(TraceLevel::Calls, call);
        let calls = calls.expect("recorded");
        assert_eq!(
            items(&calls),
            vec![
                "+Blend",
                "+SurfaceIntersection(\"Plane\", \"Blend\")",
                "+IntersectionWay(\"Implicit\")",
                "-IntersectionWay(\"Implicit\"):4",
                "-SurfaceIntersection(\"Plane\", \"Blend\"):4",
                "-Blend:4"
            ]
        );
        assert!(calls.log().contains("SurfaceIntersection Plane x Blend"));
        let (_, off) = record(TraceLevel::Off, call);
        assert!(off.is_none());
    }

    #[test]
    fn full_records_events() {
        let (_, record) = record(TraceLevel::Full, || {
            Trace::span(Span::Feature, Module::Features, || {
                Trace::event(Module::Geometry, || {
                    TraceEvent::new("surface".to_string(), vec![], vec![])
                });
            })
        });
        assert_eq!(
            items(&record.expect("recorded")),
            vec!["+Feature", "!surface", "-Feature:0"]
        );
    }

    #[test]
    fn counts_outside_every_span_go_to_the_record() {
        let (_, record) = record(TraceLevel::Spans, || Trace::count(Counter::RootSteps, 7));
        let record = record.expect("recorded");
        assert!(record.entries.is_empty());
        assert_eq!(record.counters.get(Counter::RootSteps), 7);
    }

    #[test]
    fn an_abort_closes_open_spans_and_marks_the_record() {
        let (_, record) = record(TraceLevel::Spans, || {
            Trace::span(Span::Feature, Module::Features, || {
                let caught = catch_unwind(AssertUnwindSafe(|| {
                    Trace::span(Span::Boolean, Module::Operations, || {
                        Trace::span(Span::BooleanClassify, Module::Operations, || {
                            Trace::count(Counter::NewtonSteps, 4);
                            panic!("a bug inside a phase");
                        })
                    })
                }));
                assert!(caught.is_err());
            })
        });
        let record = record.expect("recorded");
        assert!(record.aborted);
        assert_eq!(
            items(&record),
            vec![
                "+Feature",
                "+Boolean",
                "+BooleanClassify",
                "-BooleanClassify:4",
                "-Boolean:4",
                "-Feature:4"
            ]
        );
    }

    #[test]
    fn a_nested_record_restores_the_outer_one() {
        let (_, outer) = record(TraceLevel::Spans, || {
            Trace::span(Span::Feature, Module::Features, || {
                let (_, inner) = record(TraceLevel::Off, || {
                    assert_eq!(Trace::level(), TraceLevel::Off);
                    Trace::count(Counter::NewtonSteps, 100);
                });
                assert!(inner.is_none());
                assert_eq!(Trace::level(), TraceLevel::Spans);
                Trace::count(Counter::NewtonSteps, 1);
            })
        });
        assert_eq!(outer.expect("recorded").counters.get(Counter::NewtonSteps), 1);
        assert_eq!(Trace::level(), TraceLevel::Off);
    }

    /// Runs a parallel phase with `slots` slots on threads that take the slots in reverse order.
    fn parallel_phase(slots: usize) -> TraceRecord {
        let (_, record) = record(TraceLevel::Full, || {
            Trace::span(Span::Feature, Module::Features, || {
                let fork = Trace::fork(Module::FaceAlgorithms, slots);
                let mut buffers: Vec<Option<TraceBuffer>> = (0..slots).map(|_| None).collect();
                thread::scope(|s| {
                    let handles: Vec<_> = (0..slots)
                        .rev()
                        .map(|i| {
                            s.spawn(move || {
                                fork.run_slot(i, || {
                                    Trace::count(Counter::NewtonSteps, i as u64 + 1);
                                    Trace::event(Module::FaceAlgorithms, || {
                                        TraceEvent::new(format!("slot {i}"), vec![], vec![])
                                    });
                                })
                            })
                        })
                        .collect();
                    for (handle, i) in handles.into_iter().zip((0..slots).rev()) {
                        let ((), buffer) = handle.join().expect("slot ran");
                        buffers[i] = Some(buffer);
                    }
                });
                fork.join(buffers.into_iter().map(|b| b.expect("every slot ran")).collect());
            })
        });
        record.expect("recorded")
    }

    #[test]
    fn parallel_slots_join_in_slot_order() {
        let record = parallel_phase(3);
        assert_eq!(
            items(&record),
            vec![
                "+Feature",
                "+Slot(0)",
                "!slot 0",
                "-Slot(0):1",
                "+Slot(1)",
                "!slot 1",
                "-Slot(1):2",
                "+Slot(2)",
                "!slot 2",
                "-Slot(2):3",
                "-Feature:6"
            ]
        );
        assert!(record.entries[1..10].iter().all(|e| e.thread != 0));
        assert_eq!(record.counters.get(Counter::NewtonSteps), 6);
    }

    #[test]
    fn parallel_phases_are_deterministic_without_time_and_thread() {
        assert_eq!(parallel_phase(4).first_difference(&parallel_phase(4)), None);
    }

    #[test]
    fn a_slot_on_the_forking_thread_is_thread_zero() {
        let (_, record) = record(TraceLevel::Spans, || {
            let fork = Trace::fork(Module::Analysis, 1);
            let ((), buffer) = fork.run_slot(0, || ());
            assert_eq!(buffer.entries[0].thread, 0);
            fork.join(vec![buffer]);
        });
        assert_eq!(record.expect("recorded").entries.len(), 2);
    }

    #[test]
    fn slots_at_off_run_without_buffer() {
        let fork = Trace::fork(Module::Analysis, 2);
        let (v, buffer) = fork.run_slot(1, || 5);
        assert_eq!(v, 5);
        assert!(buffer.entries.is_empty());
        fork.join(vec![TraceBuffer::default(), buffer]);
    }

    #[test]
    fn a_slot_of_a_phase_without_recording_counts_into_no_recording_of_the_thread_that_runs_it() {
        // A thread that waits for its own slots takes those of other phases meanwhile: here the phase is forked
        // where nothing is recorded, and its slot runs on a thread with a recording of its own.
        let fork = Trace::fork(Module::Analysis, 1);
        let (_, record) = record(TraceLevel::Spans, || {
            Trace::count(Counter::NewtonSteps, 1);
            let (_, buffer) = fork.run_slot(0, || {
                assert_eq!(Trace::level(), TraceLevel::Off);
                Trace::count(Counter::NewtonSteps, 100);
            });
            assert!(buffer.entries.is_empty());
        });
        let record = record.expect("a recording at Spans");
        assert_eq!(record.counters.get(Counter::NewtonSteps), 1);
    }

    #[test]
    #[should_panic(expected = "one buffer per slot")]
    fn joining_too_few_buffers_is_a_bug() {
        Trace::fork(Module::Analysis, 2).join(vec![TraceBuffer::default()]);
    }

    #[test]
    fn monotonic_clock_does_not_go_back() {
        let a = monotonic_clock();
        let b = monotonic_clock();
        assert!(b >= a);
    }
}
