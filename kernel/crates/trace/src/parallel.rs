//! The pattern of every parallel phase: a list of fixed length, each item computed on whatever thread into its own
//! slot, the results and the trace of the slots joined in the order of the list. The result is therefore a function
//! of the input, whichever thread computes which slot when. A tree refined from its first leaf on ([`refine_slots`])
//! is a sequence of such phases.
//!
//! The threads are those of the pool of the process ([`crate::pool`]), which every phase at every level shares. A phase
//! of the kernel ([`map_slots`], [`map_slots_until`], [`refine_slots`]) takes as many of them as its work is worth
//! ([`pool::as_worth`]): a small one runs on the calling thread. Whoever spreads work it knows to be large names the
//! number itself ([`map_parallel`], [`map_parallel_until`]). Where the pool has one thread (WebAssembly without threads
//! reports no parallelism), the slots run one after the other on the calling thread, with the same result. An abort in a slot (a bug) is passed on to the caller unchanged when the
//! slots are joined, so the boundary at the feature sees it; when several slots abort, the one with the lowest index.
//! A stop ([`crate::Stop`]) is such an abort.
//!
//! An item records into a recording of its own or into none, never into the recording of the thread that happens to
//! run it: the thread that starts a phase has one and the threads that help it have none, and what is recorded must not
//! depend on which of them took an item.

use std::any::Any;
use std::panic::{self, AssertUnwindSafe, Location};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, PoisonError};

use crate::{Module, Trace, TraceBuffer, TraceFork, pool, stop};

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
/// `participants` ≥ 1. `f` must not wait for an item of its own phase: the participants may be one thread.
///
/// # Cost
/// The work of the items divided over the threads; per item one claim of an index, one lock of its own slot and two
/// swaps of the recording of the thread, per participant beyond the first a thread started; one allocation for the slots.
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
    let participants = participants.min(items.len()).max(1);
    results_until(items, f, ends, |step| pool::together(participants, step))
}

/// The results of [`map_parallel_until`], the items computed by whatever threads `share` puts to work: it is given the
/// step of the phase, which computes the next item into its slot ([`pool::Step`]), and returns once that has returned
/// none on every thread that runs it.
fn results_until<T: Sync, R: Send>(
    items: &[T],
    f: impl Fn(usize, &T) -> R + Sync,
    ends: impl Fn(&R) -> bool + Sync,
    share: impl FnOnce(pool::Step<'_>),
) -> Vec<R> {
    let slots: Vec<Mutex<Option<Outcome<R>>>> = items.iter().map(|_| Mutex::new(None)).collect();
    let next = AtomicUsize::new(0);
    // The lowest index of an item known to end the list, the length of the list while there is none. Relaxed: the
    // counter only hands out indices, `first_end` only lets items behind it be skipped, and every slot has its own lock.
    let first_end = AtomicUsize::new(items.len());
    share(&|| {
        let i = next.fetch_add(1, Ordering::Relaxed);
        let item = items.get(i)?;
        // Indices are handed out in ascending order: every item that follows is behind it as well.
        if i > first_end.load(Ordering::Relaxed) {
            return None;
        }
        let outcome = panic::catch_unwind(AssertUnwindSafe(|| {
            stop::check();
            Trace::unrecorded(|| f(i, item))
        }));
        if outcome.as_ref().is_ok_and(&ends) {
            first_end.fetch_min(i, Ordering::Relaxed);
        }
        *slots[i].lock().unwrap_or_else(PoisonError::into_inner) = Some(outcome);
        Some(items.len() - i - 1)
    });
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

/// `f` of every item, in the order of `items`, computed in parallel slots recorded under `module`: on the calling thread
/// and on as many threads of the pool beside it as the work is worth ([`pool::as_worth`]), by what the items of the
/// phases started at the same place of the code took before and by what those of this phase take.
///
/// # Preconditions
/// As for [`map_parallel`]: above all, no item waits for another of its phase, which may run on the same thread.
///
/// # Cost
/// As for [`map_parallel`], plus the trace buffers of the slots and a reading of the clock per item; a phase of little
/// work wakes no thread.
#[track_caller]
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
/// As for [`map_slots`], less the items behind the first that ends the list that were not started yet.
#[track_caller]
pub fn map_slots_until<T: Sync, R: Send>(
    module: Module,
    items: &[T],
    f: impl Fn(&T) -> R + Sync,
    ends: impl Fn(&R) -> bool + Sync,
) -> Vec<R> {
    let place = Location::caller();
    let fork = Trace::fork(module, items.len());
    let slots = results_until(
        items,
        |i, item| fork.run_slot(i, || f(item)),
        |(result, _)| ends(result),
        |step| pool::as_worth(place, items.len(), step),
    );
    let (results, mut buffers): (Vec<R>, Vec<TraceBuffer>) = slots.into_iter().unzip();
    buffers.resize_with(items.len(), TraceBuffer::default);
    fork.join(buffers);
    results
}

/// What refining one node of a tree gives ([`refine_slots`]).
#[derive(Debug)]
pub enum Refined<T, R, E> {
    /// The node is done, with its result.
    Done(R),
    /// The node is replaced by its children, in their order.
    Split(Vec<T>),
    /// The node fails, and with it the tree.
    Fails(E),
}

/// A node of a refined tree: its item and its path, the indices of the children from the root to it.
/// The depth-first order of the nodes is the order of their paths, a parent before its children.
struct Node<T> {
    item: T,
    path: Vec<u32>,
}

/// The most nodes of a tree that [`refine_slots`] refines side by side. A tree that fails wastes at most so many nodes
/// per level of the way to its first failure, a tree that succeeds lets at most so many threads work at a time. The
/// trees of the kernel stand side by side themselves (one per row of a fitted band), so that a machine with more
/// threads finds work in several of them. A constant, so that the phases in the trace do not depend on the machine.
const REFINED_TOGETHER: usize = 8;

/// The results of the nodes that are done in the tree grown from `root` by `refine`, in depth-first order, or the
/// failure of the first node that fails in that order: what refining the nodes one after the other gives, the children
/// of a node before its later siblings, up to the first failure. The result of a node depends only on its item, so the
/// tree is the same in any order of refinement. The nodes are refined side by side on the threads of the pool, always
/// the first [`REFINED_TOGETHER`] of those that wait in depth-first order, each such group a parallel phase recorded
/// under `module`. So the way to the first leaf goes on in every phase, and a tree whose first leaf fails is given up
/// after as many phases as it is deep, however many nodes it has. As [`map_slots`], a phase takes as many threads as
/// its work is worth.
///
/// A node that a refinement one after the other would not reach, one behind the first failure known in depth-first
/// order, is not started any more ([`map_parallel_until`] within a phase). Nodes behind a failure that ran before it
/// was known are dropped: their slots are empty in the trace, which therefore records and counts exactly the nodes
/// refined one after the other would. The slots are joined phase by phase when the tree is done.
///
/// # Preconditions
/// The tree is finite: `refine` splits no path without end. As for [`map_parallel`].
///
/// # Cost
/// The work of the nodes up to the first failure, plus that of the nodes behind it that ran before it was known, fewer
/// than [`REFINED_TOGETHER`] per phase. Per phase the cost of [`map_parallel`]; per node its path, O(depth), and its
/// trace buffer until the end.
#[track_caller]
pub fn refine_slots<T: Send + Sync, R: Send, E: Send>(
    module: Module,
    root: T,
    refine: impl Fn(&T) -> Refined<T, R, E> + Sync,
) -> Result<Vec<R>, E> {
    let place = Location::caller();
    // The nodes that wait, the first in depth-first order at the end.
    let mut waiting = vec![Node {
        item: root,
        path: Vec::new(),
    }];
    let mut done: Vec<(Vec<u32>, R)> = Vec::new();
    let mut failure: Option<(Vec<u32>, E)> = None;
    // The phases with the buffers of their slots and the paths of their nodes, joined at the end.
    let mut phases: Vec<(TraceFork, Vec<TraceBuffer>, Vec<Vec<u32>>)> = Vec::new();
    while !waiting.is_empty() {
        let mut group = waiting.split_off(waiting.len().saturating_sub(REFINED_TOGETHER));
        group.reverse();
        let fork = Trace::fork(module, group.len());
        let slots = results_until(
            &group,
            |i, node| fork.run_slot(i, || refine(&node.item)),
            |(refined, _)| matches!(refined, Refined::Fails(_)),
            |step| pool::as_worth(place, group.len(), step),
        );
        let paths: Vec<Vec<u32>> = group.iter().map(|node| node.path.clone()).collect();
        let mut buffers = Vec::with_capacity(group.len());
        let mut next = Vec::new();
        for ((refined, buffer), node) in slots.into_iter().zip(group) {
            buffers.push(buffer);
            match refined {
                Refined::Done(result) => done.push((node.path, result)),
                Refined::Split(children) => next.extend(children.into_iter().enumerate().map(|(k, item)| {
                    let mut path = node.path.clone();
                    path.push(u32::try_from(k).expect("a node has at most u32::MAX children"));
                    Node { item, path }
                })),
                // Every node that waits lies before every failure known, and those of the group before the others.
                Refined::Fails(error) => {
                    failure = Some((node.path, error));
                    waiting.clear();
                }
            }
        }
        buffers.resize_with(paths.len(), TraceBuffer::default);
        phases.push((fork, buffers, paths));
        waiting.extend(next.into_iter().rev());
    }
    let behind = |path: &Vec<u32>| failure.as_ref().is_some_and(|(at, _)| path > at);
    for (fork, mut buffers, paths) in phases {
        for (buffer, path) in buffers.iter_mut().zip(&paths) {
            if behind(path) {
                *buffer = TraceBuffer::default();
            }
        }
        fork.join(buffers);
    }
    match failure {
        Some((_, error)) => Err(error),
        None => {
            done.sort_by(|a, b| a.0.cmp(&b.0));
            Ok(done.into_iter().map(|(_, result)| result).collect())
        }
    }
}

#[cfg(test)]
mod tests {
    use std::thread::{self, ThreadId};
    use std::time::Duration;

    use super::*;
    use crate::{Counter, Span, TraceItem, TraceLevel, monotonic_clock};

    /// The results and the failure of refining the tree from `root` one node after the other, depth first, and the
    /// number of nodes refined: the general case of [`refine_slots`].
    fn depth_first<T, R, E>(root: T, refine: impl Fn(&T) -> Refined<T, R, E>) -> (Result<Vec<R>, E>, u64) {
        let (mut stack, mut results, mut refined) = (vec![root], Vec::new(), 0);
        while let Some(item) = stack.pop() {
            refined += 1;
            match refine(&item) {
                Refined::Done(result) => results.push(result),
                Refined::Split(children) => stack.extend(children.into_iter().rev()),
                Refined::Fails(error) => return (Err(error), refined),
            }
        }
        (Ok(results), refined)
    }

    /// A tree of pseudo-random shape for `seed`: a node `(id, depth)` is done, fails (one in `fails_in` where that is
    /// not zero) or splits into one to three children, and is done at the depth `deepest`. Its result and its failure
    /// are its id; it counts one Newton step.
    fn random_tree(seed: u64, fails_in: u64) -> impl Fn(&(u64, u32)) -> Refined<(u64, u32), u64, u64> + Sync {
        const DEEPEST: u32 = 7;
        const KINDS: u64 = 16;
        const DONE_KINDS: u64 = 5;
        const MOST_CHILDREN: u64 = 3;
        move |&(id, depth)| {
            Trace::count(Counter::NewtonSteps, 1);
            // A step of a 64-bit mixing generator, so that neighbouring ids give unrelated shapes.
            let mut v = id ^ seed.wrapping_mul(0x9E37_79B9_7F4A_7C15);
            v = (v ^ (v >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            v = (v ^ (v >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            v ^= v >> 31;
            if fails_in != 0 && v.is_multiple_of(fails_in * KINDS) {
                Refined::Fails(id)
            } else if depth == DEEPEST || v % KINDS < DONE_KINDS {
                Refined::Done(id)
            } else {
                let children = (v >> 8) % MOST_CHILDREN + 1;
                Refined::Split(
                    (0..children)
                        .map(|k| (id * (MOST_CHILDREN + 1) + k + 1, depth + 1))
                        .collect(),
                )
            }
        }
    }

    /// The outcome of `refine` from the root `(0, 0)` and the Newton steps the recording counts.
    fn refined_and_counted(
        refine: impl Fn(&(u64, u32)) -> Refined<(u64, u32), u64, u64> + Sync,
    ) -> (Result<Vec<u64>, u64>, u64) {
        let (outcome, record) = Trace::record(TraceLevel::Spans, "Test 4".to_string(), monotonic_clock, || {
            Trace::span(Span::SketchSolve, Module::Sketch, || {
                refine_slots(Module::Analysis, (0, 0), refine)
            })
        });
        let counted = record.expect("a recording at Spans").counters.get(Counter::NewtonSteps);
        (outcome, counted)
    }

    #[test]
    fn a_tree_refined_side_by_side_is_the_tree_refined_depth_first_one_node_after_the_other() {
        // The special case against the general one, on trees that end without a failure and trees that fail, among
        // them failures in a later phase before one known earlier: the results, the failure and the work
        // counted are those of the depth-first refinement.
        const SEEDS: u64 = 200;
        const FAILS_IN: [u64; 3] = [0, 3, 12];
        let mut failed = 0;
        for fails_in in FAILS_IN {
            for seed in 0..SEEDS {
                let (expected, refined) = depth_first((0, 0), random_tree(seed, fails_in));
                let (outcome, counted) = refined_and_counted(random_tree(seed, fails_in));
                assert_eq!(outcome, expected, "seed {seed}, one in {fails_in} fails");
                assert_eq!(counted, refined, "seed {seed}, one in {fails_in} fails");
                failed += usize::from(expected.is_err());
            }
        }
        assert!(failed > 0, "some trees fail");
    }

    #[test]
    fn a_failure_found_later_before_one_found_earlier_is_the_failure() {
        // The root splits in two; the second child fails at once, the first only three generations deeper. Refined
        // depth first, the second child is never reached, and neither are the siblings behind the deep failure.
        let refine = |&(id, depth): &(u64, u32)| -> Refined<(u64, u32), u64, u64> {
            Trace::count(Counter::NewtonSteps, 1);
            match (id, depth) {
                (0, 0) => Refined::Split(vec![(1, 1), (2, 1)]),
                (2, 1) => Refined::Fails(2),
                (_, 4) => Refined::Fails(id),
                _ => Refined::Split(vec![(id * 10, depth + 1), (id * 10 + 1, depth + 1)]),
            }
        };
        let (outcome, counted) = refined_and_counted(refine);
        assert_eq!(outcome, Err(1000));
        let (expected, refined) = depth_first((0, 0), refine);
        assert_eq!(outcome, expected);
        assert_eq!(counted, refined);
        assert_eq!(refined, 5, "the root, and one node per level down to the failure");
    }

    #[test]
    fn a_tree_that_fails_everywhere_is_given_up_on_the_way_to_its_first_leaf() {
        const DEEPEST: u32 = 12;
        let ran = AtomicUsize::new(0);
        let outcome: Result<Vec<()>, u64> = refine_slots(Module::Analysis, (1u64, 0), |&(id, depth)| {
            ran.fetch_add(1, Ordering::Relaxed);
            if depth == DEEPEST {
                Refined::Fails(id)
            } else {
                Refined::Split(vec![(2 * id, depth + 1), (2 * id + 1, depth + 1)])
            }
        });
        assert_eq!(outcome, Err(1 << DEEPEST), "the first leaf");
        let ran = ran.into_inner();
        assert!(ran > DEEPEST as usize, "every node of the way: {ran}");
        assert!(ran <= (DEEPEST as usize + 1) * REFINED_TOGETHER, "of 8191 nodes {ran}");
    }

    #[test]
    fn a_root_that_is_done_at_once_is_the_whole_tree() {
        let one: Result<Vec<u8>, ()> = refine_slots(Module::Analysis, 7u8, |&x| Refined::Done(x));
        assert_eq!(one, Ok(vec![7]));
    }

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

    /// The threads that computed the items of a phase of `items` items, each computed by `f`, started at one place for
    /// every call.
    fn threads_of_a_phase(items: usize, f: impl Fn() + Sync) -> Vec<ThreadId> {
        let mut threads = map_slots(Module::Analysis, &vec![(); items], |()| {
            f();
            thread::current().id()
        });
        threads.sort_unstable_by_key(|id| format!("{id:?}"));
        threads.dedup();
        threads
    }

    #[test]
    fn a_phase_of_little_work_stays_on_the_calling_thread() {
        // The items take well below a microsecond. A phase the system interrupts may take long enough for a thread to
        // be called, so not every one of them has to be alone.
        const PHASES: usize = 400;
        let caller = thread::current().id();
        let alone = (0..PHASES)
            .filter(|_| threads_of_a_phase(16, || {}) == [caller])
            .count();
        assert!(
            alone > PHASES / 2,
            "{alone} of {PHASES} phases on the calling thread alone"
        );
    }

    #[test]
    fn a_phase_that_turns_out_long_is_shared_and_so_is_the_next_one_there() {
        // First phases of nothing, by which an item of this place costs nothing; then items of 2 ms, 100 ms for one
        // thread alone. The first phase of them calls helpers after its first item, the next one before it.
        if pool::threads() < 2 {
            return;
        }
        for _ in 0..8 {
            threads_of_a_phase(16, || {});
        }
        for phase in 0..2 {
            let threads = threads_of_a_phase(50, || thread::sleep(Duration::from_millis(2)));
            assert!(threads.len() > 1, "phase {phase} of long items on {threads:?}");
        }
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
    fn the_phases_of_items_side_by_side_count_each_into_their_own_recording() {
        // Every item records its own phase, and counts some work of its own outside of that recording, as a job that
        // sets up and checks around the recorded work does. More items than threads, each waiting a little in its phase.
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
