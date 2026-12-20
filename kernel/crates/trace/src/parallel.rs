//! The pattern of every parallel phase: a list of fixed length, each item computed on whatever thread into its own
//! slot, the results and the trace of the slots joined in the order of the list. The result is therefore a function
//! of the input, whichever thread computes which slot when.
//!
//! The threads are those of the pool of the process ([`crate::pool`]), which every phase at every level shares; where
//! it has one thread (WebAssembly without threads reports no parallelism), the slots run one after the other on the
//! calling thread, with the same result. An abort in a slot (a bug) is passed on to the caller unchanged when the
//! slots are joined, so the boundary at the feature sees it; when several slots abort, the one with the lowest index.
//! A stop ([`crate::Stop`]) is such an abort.
//!
//! An item records into a recording of its own or into none, never into the recording of the thread that happens to
//! run it: a thread that waits for the items of its phase takes the items of other phases meanwhile, and whatever such
//! an item counts is no work of the phase the thread waits for.

use std::any::Any;
use std::panic::{self, AssertUnwindSafe};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, PoisonError};

use crate::{Module, Trace, TraceBuffer, pool, stop};

/// The outcome of one item: its result, or the payload of the abort it ended with.
type Outcome<R> = Result<R, Box<dyn Any + Send>>;

/// `f(index, item)` of every item, in the order of `items`: each item computed once, on one of `participants` threads
/// of the pool at a time (fewer where there are fewer items), which take the items in index order as they get free.
/// The calling thread works too and waits for the others. Every item runs, also after an abort of another; the
/// abort of the lowest index is then passed on to the caller unchanged. Each item first checks the stop token of the
/// request ([`crate::Stop`]), so that a stopped phase starts no further work. An item runs unrecorded
/// ([`Trace::unrecorded`]): what it counts and records goes into no recording of the thread that runs it, only into
/// those it starts itself (the slots of [`map_slots`] do).
///
/// # Preconditions
/// `participants` ≥ 1. `f` must not wait for an item of its own phase (the participants may be one thread), nor hold a
/// lock or build a `OnceLock` while it starts a phase of its own outside [`crate::alone`]: a thread that waits takes
/// tasks of other phases meanwhile, which may want that lock.
///
/// # Cost
/// The work of the items divided over the threads; per item one claim of an index, one lock of its own slot and two
/// swaps of the recording of the thread, per participant one task of the pool; one allocation for the slots.
pub fn map_parallel<T: Sync, R: Send>(items: &[T], participants: usize, f: impl Fn(usize, &T) -> R + Sync) -> Vec<R> {
    map_parallel_until(items, participants, f, |_| false)
}

/// As [`map_parallel`], but only up to the first item whose result `ends` the list: the results of the items up to
/// and including it, which are those of the items one after the other until one ends them. The items behind it are
/// not started once an item that ends the list is done (those already running finish and are dropped), so that a
/// caller that stops at the first failure does not pay for the items behind it. An abort counts only in the items
/// that are returned.
///
/// # Preconditions
/// As for [`map_parallel`].
///
/// # Cost
/// As for [`map_parallel`], less the items behind the first that ends the list that were not started yet.
pub fn map_parallel_until<T: Sync, R: Send>(
    items: &[T],
    participants: usize,
    f: impl Fn(usize, &T) -> R + Sync,
    ends: impl Fn(&R) -> bool + Sync,
) -> Vec<R> {
    assert!(participants >= 1, "work runs on at least one thread");
    let slots: Vec<Mutex<Option<Outcome<R>>>> = items.iter().map(|_| Mutex::new(None)).collect();
    let next = AtomicUsize::new(0);
    // The lowest index of an item known to end the list, the length of the list while there is none. Relaxed: the
    // counter only hands out indices, `first_end` only lets items behind it be skipped, and every slot has its own lock.
    let first_end = AtomicUsize::new(items.len());
    let work = || {
        loop {
            let i = next.fetch_add(1, Ordering::Relaxed);
            let Some(item) = items.get(i) else {
                break;
            };
            // Indices are handed out in ascending order: every item that follows is behind it as well.
            if i > first_end.load(Ordering::Relaxed) {
                break;
            }
            let outcome = panic::catch_unwind(AssertUnwindSafe(|| {
                stop::check();
                Trace::unrecorded(|| f(i, item))
            }));
            if outcome.as_ref().is_ok_and(&ends) {
                first_end.fetch_min(i, Ordering::Relaxed);
            }
            *slots[i].lock().unwrap_or_else(PoisonError::into_inner) = Some(outcome);
        }
    };
    pool::together(participants.min(items.len()).max(1), work);
    // Every item up to the first that ends the list was started: one is skipped only behind an item that ended it.
    let kept = first_end.load(Ordering::Relaxed).saturating_add(1).min(items.len());
    let mut results = Vec::with_capacity(kept);
    let mut abort = None;
    for slot in slots.into_iter().take(kept) {
        match slot
            .into_inner()
            .unwrap_or_else(PoisonError::into_inner)
            .expect("every item up to the first that ends the list is computed")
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
    map_slots_until(module, items, f, |_| false)
}

/// As [`map_slots`], but only up to the first item whose result `ends` the list ([`map_parallel_until`]); the slots
/// behind it are empty in the trace.
///
/// # Preconditions
/// As for [`map_parallel`].
///
/// # Cost
/// As for [`map_parallel_until`], plus the trace buffers of the slots.
pub fn map_slots_until<T: Sync, R: Send>(
    module: Module,
    items: &[T],
    f: impl Fn(&T) -> R + Sync,
    ends: impl Fn(&R) -> bool + Sync,
) -> Vec<R> {
    let fork = Trace::fork(module, items.len());
    let slots = map_parallel_until(
        items,
        pool::threads(),
        |i, item| fork.run_slot(i, || f(item)),
        |(result, _)| ends(result),
    );
    let (results, mut buffers): (Vec<R>, Vec<TraceBuffer>) = slots.into_iter().unzip();
    buffers.resize_with(items.len(), TraceBuffer::default);
    fork.join(buffers);
    results
}

#[cfg(test)]
mod tests {
    use std::thread::{self, ThreadId};
    use std::time::Duration;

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
    fn alone_every_phase_runs_on_the_calling_thread_and_gives_the_same_results() {
        // The special case (one thread) against the general one (the pool).
        let caller = thread::current().id();
        let items: Vec<u64> = (0..200).collect();
        let shared = map_slots(Module::Analysis, &items, |&x| x * 3);
        let alone = crate::alone(|| crate::alone(|| map_parallel(&items, 7, |_, &x| (x * 3, thread::current().id()))));
        assert!(alone.iter().all(|&(_, t)| t == caller));
        assert_eq!(alone.iter().map(|&(x, _)| x).collect::<Vec<_>>(), shared);
        // The scopes end with the outer one, also where the work inside aborts.
        assert!(!pool::is_alone());
        let aborted = panic::catch_unwind(|| crate::alone(|| crate::alone(|| panic!("an abort inside"))));
        assert!(aborted.is_err() && !pool::is_alone());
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
    fn a_list_that_ends_gives_the_results_up_to_the_first_item_that_ends_it() {
        // The general case (nothing ends it) against the special one: the prefix is that of the items one by one.
        let items: Vec<u64> = (0..500).collect();
        let square = |&x: &u64| x * x;
        for end in [0, 1, 7, 250, 499] {
            let until = map_slots_until(Module::Analysis, &items, square, |&r| r == end * end);
            let all = map_slots(Module::Analysis, &items, square);
            assert_eq!(until, all[..=end as usize], "ends at {end}");
        }
        let never = map_slots_until(Module::Analysis, &items, square, |_| false);
        assert_eq!(never, map_slots(Module::Analysis, &items, square));
        // Two items end it: the first counts, whichever is computed first.
        let two = map_parallel_until(&items, 8, |_, &x| x, |&x| x == 100 || x == 300);
        assert_eq!(two, (0..=100).collect::<Vec<_>>());
    }

    #[test]
    fn the_items_behind_the_one_that_ends_the_list_are_not_started() {
        // One participant: the items run in order, so that none behind the ending one starts.
        let items: Vec<u32> = (0..100).collect();
        let started = AtomicUsize::new(0);
        let kept = map_parallel_until(
            &items,
            1,
            |_, &x| {
                started.fetch_add(1, Ordering::Relaxed);
                x
            },
            |&x| x == 9,
        );
        assert_eq!(kept.len(), 10);
        assert_eq!(started.load(Ordering::Relaxed), 10);
    }

    #[test]
    fn an_item_counts_into_no_recording_of_the_thread_that_runs_it() {
        // The items run on the calling thread among others (one participant: all of them), inside its recording.
        let items: Vec<u32> = (0..64).collect();
        let (_, record) = Trace::record(TraceLevel::Spans, "Test 2".to_string(), monotonic_clock, || {
            Trace::span(Span::SketchSolve, Module::Sketch, || {
                map_parallel(&items, 4, |_, _| Trace::count(Counter::NewtonSteps, 1));
                map_parallel(&items, 1, |_, _| Trace::count(Counter::NewtonSteps, 1));
                Trace::count(Counter::NewtonSteps, 5);
            })
        });
        let record = record.expect("a recording at Spans");
        assert_eq!(record.counters.get(Counter::NewtonSteps), 5);
    }

    #[test]
    fn a_thread_that_waits_for_its_phase_counts_the_items_of_other_phases_nowhere() {
        // Every item records its own phase, and counts some work of its own outside of that recording, as a job that
        // sets up and checks around the recorded work does. More items than threads, each waiting a little in its
        // phase, so that threads that wait take the items that are left, inside their recording.
        const OUTSIDE: u64 = 1_000_000;
        let items: Vec<u32> = (0..4 * pool::threads().max(2) as u32).collect();
        let slots: Vec<u64> = (1..=8).collect();
        let counted = map_parallel(&items, items.len(), |_, _| {
            Trace::count(Counter::NewtonSteps, OUTSIDE);
            let (_, record) = Trace::record(TraceLevel::Spans, "Test 3".to_string(), monotonic_clock, || {
                map_slots(Module::Analysis, &slots, |&x| {
                    thread::sleep(Duration::from_micros(200));
                    Trace::count(Counter::NewtonSteps, x);
                })
            });
            record.expect("a recording at Spans").counters.get(Counter::NewtonSteps)
        });
        assert!(counted.iter().all(|&n| n == slots.iter().sum::<u64>()), "{counted:?}");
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
