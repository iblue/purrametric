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

/// `f` of every item, in the order of `items`, computed in parallel slots recorded under `module`.
///
/// # Cost
/// The work of the items spread over the available threads, plus one thread start per thread and the results moved
/// once; allocations for the results and the trace buffers.
pub(crate) fn map_slots<T: Sync, R: Send>(module: Module, items: &[T], f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let fork = Trace::fork(module, items.len());
    let threads = thread::available_parallelism().map_or(1, |n| n.get()).min(items.len());
    let mut slots: Vec<Option<(R, TraceBuffer)>> = (0..items.len()).map(|_| None).collect();
    if threads <= 1 {
        for (i, item) in items.iter().enumerate() {
            slots[i] = Some(fork.run_slot(i, || f(item)));
        }
    } else {
        let next = AtomicUsize::new(0);
        let done = Mutex::new(Vec::with_capacity(items.len()));
        thread::scope(|scope| {
            let handles: Vec<_> = (0..threads)
                .map(|_| {
                    scope.spawn(|| {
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
                    })
                })
                .collect();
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
    use super::*;

    #[test]
    fn results_come_in_the_order_of_the_items() {
        let items: Vec<u64> = (0..1000).collect();
        let squares = map_slots(Module::Analysis, &items, |&x| x * x);
        assert_eq!(squares, items.iter().map(|x| x * x).collect::<Vec<_>>());
        assert!(map_slots(Module::Analysis, &Vec::<u8>::new(), |&x| x).is_empty());
    }

    #[test]
    fn an_abort_in_a_slot_reaches_the_caller() {
        let items: Vec<u32> = (0..64).collect();
        let abort = panic::catch_unwind(|| map_slots(Module::Analysis, &items, |&x| assert!(x != 40, "slot 40")));
        assert!(abort.is_err());
    }
}
