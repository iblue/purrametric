//! The pattern of every parallel phase: a list of fixed length, each item computed on whatever thread into its own
//! slot, the results and the trace of the slots joined in the order of the list. The result is therefore a function
//! of the input, whichever thread computes which slot when.
//!
//! The threads are those the platform offers; where it offers none (WebAssembly without threads reports no
//! parallelism), the slots run one after the other on the calling thread, with the same result. An abort in a slot
//! (a bug) is passed on to the caller unchanged when the threads are joined, so the boundary at the feature sees it.

use std::panic;
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;

use pm_trace::{Module, Trace, TraceBuffer};

/// The fewest items per thread for which a parallel phase starts a thread. Starting a thread costs about 35 µs
/// (measured with 2,000 mappings in the process, Release build, WSL2: 16 threads in a scope 0.57 ms, started one
/// after the other by the calling thread), about as much as integrating a simple face or sampling a few edges, the
/// cheapest items of the phases. With fewer items per thread the starts cost more than they save: a body of six
/// faces waited for sixteen starts per integral. Four items keep such a body on two threads and one of hundreds on
/// all. Depends on the cost of starting a thread on the platform and on the cheapest item of a phase.
const MIN_ITEMS_PER_THREAD: usize = 4;

/// `f` of every item, in the order of `items`, computed in parallel slots recorded under `module`: on at most one
/// thread per [`MIN_ITEMS_PER_THREAD`] items, the calling thread among them.
///
/// # Cost
/// The work of the items spread over the threads, plus one thread start per thread besides the calling one and the
/// results moved once; allocations for the results and the trace buffers.
pub(crate) fn map_slots<T: Sync, R: Send>(module: Module, items: &[T], f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let fork = Trace::fork(module, items.len());
    let threads = thread::available_parallelism()
        .map_or(1, |n| n.get())
        .min(items.len().div_ceil(MIN_ITEMS_PER_THREAD));
    let mut slots: Vec<Option<(R, TraceBuffer)>> = (0..items.len()).map(|_| None).collect();
    if threads <= 1 {
        for (i, item) in items.iter().enumerate() {
            slots[i] = Some(fork.run_slot(i, || f(item)));
        }
    } else {
        let next = AtomicUsize::new(0);
        let done = Mutex::new(Vec::with_capacity(items.len()));
        let work = || {
            loop {
                // Relaxed: the counter only hands out indices; the results travel through the mutex.
                let i = next.fetch_add(1, Ordering::Relaxed);
                if i >= items.len() {
                    break;
                }
                let result = fork.run_slot(i, || f(&items[i]));
                done.lock()
                    .expect("no thread panics while holding the lock")
                    .push((i, result));
            }
        };
        thread::scope(|scope| {
            let handles: Vec<_> = (1..threads).map(|_| scope.spawn(work)).collect();
            // The calling thread works too; an abort here unwinds through the scope, which joins the others first.
            work();
            for handle in handles {
                if let Err(abort) = handle.join() {
                    panic::resume_unwind(abort);
                }
            }
        });
        for (i, result) in done.into_inner().expect("no thread panics while holding the lock") {
            slots[i] = Some(result);
        }
    }
    let mut results = Vec::with_capacity(items.len());
    let mut buffers = Vec::with_capacity(items.len());
    for slot in slots {
        let (r, b) = slot.expect("every slot is computed");
        results.push(r);
        buffers.push(b);
    }
    fork.join(buffers);
    results
}

#[cfg(test)]
mod tests {
    use pm_errors::{Bug, BugKind};

    use super::*;

    #[test]
    fn results_come_in_the_order_of_the_items() {
        let items: Vec<u64> = (0..1000).collect();
        let squares = map_slots(Module::Analysis, &items, |&x| x * x);
        assert_eq!(squares, items.iter().map(|x| x * x).collect::<Vec<_>>());
        assert!(map_slots(Module::Analysis, &Vec::<u8>::new(), |&x| x).is_empty());
    }

    #[test]
    fn few_items_run_on_the_calling_thread_and_give_the_same_results() {
        // The special case (below the items of a second thread, no thread started) against the general one.
        let caller = thread::current().id();
        let items: Vec<u64> = (0..MIN_ITEMS_PER_THREAD as u64).collect();
        let threads = map_slots(Module::Analysis, &items, |_| thread::current().id());
        assert!(threads.iter().all(|&t| t == caller));
        let many: Vec<u64> = (0..1000).collect();
        let few = map_slots(Module::Analysis, &items, |&x| x * 3);
        assert_eq!(few, map_slots(Module::Analysis, &many, |&x| x * 3)[..items.len()]);
    }

    #[test]
    fn an_abort_in_a_slot_reaches_the_caller() {
        let items: Vec<u32> = (0..64).collect();
        let abort = panic::catch_unwind(|| map_slots(Module::Analysis, &items, |&x| assert!(x != 40, "slot 40")));
        assert!(abort.is_err());
    }

    #[test]
    fn a_bug_in_a_slot_reaches_the_boundary_with_its_payload() {
        // The payload of a bug raised on another thread is no message of the language: it arrives as it was raised.
        let items: Vec<u32> = (0..64).collect();
        let payload = Bug::guard(|| {
            map_slots(Module::Analysis, &items, |&x| {
                if x == 40 {
                    Bug::raise(
                        BugKind::Inconsistent,
                        Module::Analysis,
                        Vec::new(),
                        "slot 40".to_string(),
                    );
                }
            })
        })
        .expect_err("the bug of the slot");
        assert_eq!(payload.kind, BugKind::Inconsistent);
        assert!(payload.detail.starts_with("slot 40"));
    }
}
