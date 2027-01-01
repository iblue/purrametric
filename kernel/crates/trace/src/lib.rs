//! The trace: a recording of what the kernel does during a feature.
//!
//! One recording serves three purposes: the detailed log in debug mode ([`TraceRecord::log`]), the step-by-step view
//! of a visualizer ([`TraceRecord::render`]) and the times and counters of the performance tests. A recording is a
//! sequence of entries per feature:
//!
//! - **Spans** bracket a section of work (a feature, an operation, a phase) and form a tree with the duration of every
//!   node. Spans belong to phases, never to inner loops: a span costs two readings of the clock.
//! - **Counters** count work inside a span, e.g. the steps of a solver. They belong to inner loops. The end of a span
//!   carries the sum of the counters that occurred in it, including its inner spans.
//! - **Events** hold what the kernel just computed, with geometry. Only at [`TraceLevel::Full`].
//!
//! Rules every layer follows:
//!
//! - **The kernel never reads the trace to decide anything.** No code branches on a counter, a time or the level,
//!   except to decide whether to record. Otherwise a result would depend on whether someone watches. A part builds
//!   the same with and without a trace.
//! - **What only the trace needs is computed in the `build` closure of [`Trace::event`]**, so that it costs nothing
//!   below [`TraceLevel::Full`].
//! - **Entries of parallel phases are recorded only through [`TraceFork::run_slot`]** and joined in the order of the
//!   slots, so that the trace without times and threads is a function of the input.
//!
//! The recording hangs on the thread (a thread local), not on a parameter: every layer down to numerics records, and a
//! parameter would appear in every signature of every layer, callbacks included. The thread local breaks no rule on
//! global state, because the kernel never reads it to decide anything and it exists only inside [`Trace::record`].
//!
//! The same thread local carries the token that stops a request from outside ([`Stop`]): the counters and the spans,
//! which every long computation passes often, check it and unwind once it is set. A stop never changes a result; it
//! discards it.
//!
//! This crate is the lowest of the kernel. It knows no curves, surfaces or topology: values of events are the trait
//! [`TraceValue`], implemented by the layer each value belongs to.

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod counter;
mod event;
mod module;
mod parallel;
mod pool;
mod record;
mod recorder;
mod sink;
mod span;
mod stop;
mod team;

pub use counter::{BOUND_MARGIN_PERCENT, COUNTER_COUNT, Counter, CounterSet, counter_bound};
pub use event::{
    ARROW_LEN, DrawnShape, FRAME_LEN, ObjectName, Tagged, TraceCanvas, TraceEvent, TraceObject, TraceShape, TraceValue,
};
pub use module::{Module, TopologyKind};
pub use parallel::{Refined, map_parallel, map_parallel_until, map_slots, map_slots_until, refine_slots};
pub use pool::{on_pool, thread_number, threads};
pub use record::{
    RenderedEntry, RenderedEvent, RenderedItem, RenderedTrace, RenderedValue, TraceEntry, TraceItem, TraceLevel,
    TraceRecord,
};
pub use recorder::{Clock, Trace, TraceBuffer, TraceFork, monotonic_clock};
pub use sink::TraceSink;
pub use span::Span;
pub use stop::{Stop, StopToken, Stopped};
pub use team::{Marks, Member, team};
