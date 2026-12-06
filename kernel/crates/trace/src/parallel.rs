//! The pattern of every parallel phase: a list of fixed length, each item computed on whatever thread into its own
//! slot, the results and the trace of the slots joined in the order of the list. The result is therefore a function
//! of the input, whichever thread computes which slot when.
//!
//! The threads are those of the pool of the process ([`crate::pool`]), which every phase at every level shares; where
//! it has one thread (WebAssembly without threads reports no parallelism), the slots run one after the other on the
//! calling thread, with the same result. An abort in a slot (a bug) is passed on to the caller unchanged when the
//! slots are joined, so the boundary at the feature sees it; when several slots abort, the one with the lowest index.

use std::any::Any;
use std::panic::{self, AssertUnwindSafe};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, PoisonError};

use crate::pool;
use crate::{Module, Trace};

/// The outcome of one item: its result, or the payload of the abort it ended with.
type Outcome<R> = Result<R, Box<dyn Any + Send>>;

/// `f(index, item)` of every item, in the order of `items`: each item computed once, on one of `participants` threads
/// of the pool at a time (fewer where there are fewer items), which take the items in index order as they get free.
/// The calling thread works too and waits for the others. Every item runs, also after an abort of another; the
/// abort of the lowest index is then passed on to the caller unchanged.
///
/// # Preconditions
/// `participants` ≥ 1. `f` must not wait for an item of its own phase (the participants may be one thread), nor hold a
/// lock or a `OnceLock` build while it starts a phase of its own: a thread that waits takes tasks of other phases
/// meanwhile, which may want that lock.
///
/// # Cost
/// The work of the items divided over the threads; per item one claim of an index and one lock of its own slot, per
/// participant one task of the pool; one allocation for the slots.
pub fn map_parallel<T: Sync, R: Send>(items: &[T], participants: usize, f: impl Fn(usize, &T) -> R + Sync) -> Vec<R> {
    assert!(participants >= 1, "work runs on at least one thread");
    let slots: Vec<Mutex<Option<Outcome<R>>>> = items.iter().map(|_| Mutex::new(None)).collect();
    let next = AtomicUsize::new(0);
    let work = || {
        loop {
            // Relaxed: the counter only hands out indices; every slot has its own lock.
            let i = next.fetch_add(1, Ordering::Relaxed);
            let Some(item) = items.get(i) else {
                break;
            };
            let outcome = panic::catch_unwind(AssertUnwindSafe(|| f(i, item)));
            *slots[i].lock().unwrap_or_else(PoisonError::into_inner) = Some(outcome);
        }
    };
    pool::together(participants.min(items.len()).max(1), work);
    let mut results = Vec::with_capacity(items.len());
    let mut abort = None;
    for slot in slots {
        match slot
            .into_inner()
            .unwrap_or_else(PoisonError::into_inner)
            .expect("every item is computed")
        {
            Ok(result) => results.push(result),
            Err(payload) => {
                abort.get_or_insert(payload);
            }
        }
    }
    if let Some(payload) = abort {
        panic::resume_unwind(payload);
    }
    results
}

/// `f` of every item, in the order of `items`, computed in parallel slots recorded under `module`: on the threads of
/// the pool, the calling thread among them.
///
/// # Preconditions
/// As for [`map_parallel`].
///
/// # Cost
/// As for [`map_parallel`], plus the trace buffers of the slots.
pub fn map_slots<T: Sync, R: Send>(module: Module, items: &[T], f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let fork = Trace::fork(module, items.len());
    let slots = map_parallel(items, pool::threads(), |i, item| fork.run_slot(i, || f(item)));
    let (results, buffers) = slots.into_iter().unzip();
    fork.join(buffers);
    results
}

#[cfg(test)]
mod tests {
    use std::thread::{self, ThreadId};

    use super::*;
    use crate::{Counter, Span, TraceItem, TraceLevel, monotonic_clock};

    #[test]
    fn results_come_in_the_order_of_the_items() {
        let items: Vec<u64> = (0..1000).collect();
        let squares = map_slots(Module::Analysis, &items, |&x| x * x);
        assert_eq!(squares, items.iter().map(|x| x * x).collect::<Vec<_>>());
        assert!(map_slots(Module::Analysis, &Vec::<u8>::new(), |&x| x).is_empty());
    }

    #[test]
    fn one_participant_runs_on_the_calling_thread_and_gives_the_same_results() {
        // The special case (no other thread) against the general one.
        let caller = thread::current().id();
        let items: Vec<u64> = (0..100).collect();
        let alone = map_parallel(&items, 1, |i, _| (i, thread::current().id()));
        assert!(alone.iter().all(|&(_, t)| t == caller));
        let shared = map_parallel(&items, 7, |i, &x| (i, x * 3));
        assert_eq!(
            alone.iter().map(|&(i, _)| (i, items[i] * 3)).collect::<Vec<_>>(),
            shared
        );
        // One item has nobody to share with, however many participants are asked for.
        let one = map_parallel(&items[..1], 16, |_, _| thread::current().id());
        assert_eq!(one, [caller]);
    }

    #[test]
    fn participants_share_the_items() {
        // Every item waits until a second thread has taken an item, so one thread alone would never end.
        let participants = pool::threads().min(4);
        if participants < 2 {
            return;
        }
        let items: Vec<usize> = (0..64).collect();
        let threads = Mutex::new(Vec::<ThreadId>::new());
        let seen = map_parallel(&items, participants, |_, &item| {
            {
                let mut threads = threads.lock().expect("no abort");
                if !threads.contains(&thread::current().id()) {
                    threads.push(thread::current().id());
                }
            }
            while threads.lock().expect("no abort").len() < 2 {
                thread::yield_now();
            }
            item
        });
        assert_eq!(seen, items);
    }

    #[test]
    fn phases_inside_phases_give_the_same_results_as_alone() {
        // More outer items than threads, each with an inner phase: the nesting starts no thread of its own and ends.
        let outer: Vec<u64> = (0..64).collect();
        let nested = map_slots(Module::Analysis, &outer, |&x| {
            let inner: Vec<u64> = (0..50).collect();
            map_slots(Module::Analysis, &inner, |&y| x * 1000 + y)
        });
        for (x, row) in nested.iter().enumerate() {
            let expected: Vec<u64> = (0..50).map(|y| x as u64 * 1000 + y).collect();
            assert_eq!(*row, expected);
        }
    }

    #[test]
    fn an_abort_in_a_slot_reaches_the_caller_after_the_other_items_ran() {
        let items: Vec<u32> = (0..64).collect();
        let ran = AtomicUsize::new(0);
        let abort = panic::catch_unwind(AssertUnwindSafe(|| {
            map_slots(Module::Analysis, &items, |&x| {
                assert!(x != 40 && x != 50, "slot {x}");
                ran.fetch_add(1, Ordering::Relaxed);
            })
        }));
        let payload = abort.expect_err("the abort is passed on");
        let text = payload.downcast_ref::<String>().expect("the message of the assertion");
        assert!(text.contains("slot 40"), "the abort of the lowest index: {text}");
        assert_eq!(ran.load(Ordering::Relaxed), 62);
    }

    #[test]
    fn the_trace_of_the_slots_is_in_the_order_of_the_items_on_any_thread() {
        let items: Vec<u32> = (0..40).collect();
        let (_, record) = Trace::record(TraceLevel::Spans, "Test 1".to_string(), monotonic_clock, || {
            Trace::span(Span::SketchSolve, Module::Sketch, || {
                map_slots(Module::Analysis, &items, |&x| {
                    Trace::count(Counter::NewtonSteps, u64::from(x))
                })
            })
        });
        let record = record.expect("a recording at Spans");
        let slots: Vec<u32> = record
            .entries
            .iter()
            .filter_map(|e| match e.item {
                TraceItem::Begin(Span::Slot(i)) => Some(i),
                _ => None,
            })
            .collect();
        assert_eq!(slots, items);
        assert_eq!(record.counters.get(Counter::NewtonSteps), (0..40).sum::<u64>());
    }
}
