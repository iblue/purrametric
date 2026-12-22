//! Independent items of work spread over threads: a list of fixed length, each item computed once on whatever thread,
//! the results in the order of the list. The runs over many tests use it, one test per item. What a test gives does
//! not depend on which thread runs it when: the kernel keeps what it records and counts per thread, and every test
//! builds its part in a world of its own.

use std::thread;

/// How many threads the machine offers: one per processor it reports, one where it reports none.
pub fn processors() -> usize {
    thread::available_parallelism().map_or(1, |n| n.get())
}

/// `f` of every item, in the order of `items`: each item computed once, on one of `jobs` threads of the pool of the
/// kernel at a time (fewer where there are fewer items), which take the items in their order as they get free. The
/// calling thread waits for them. The kernel's own parallel phases inside `f` share the pool, so that where threads run
/// out of items, others help the items still running. An abort of `f` is passed on to the caller unchanged once every
/// item has run; of several, the one of the first item.
///
/// # Preconditions
/// `jobs` ≥ 1.
///
/// # Cost
/// The work of the items divided over the threads, a thread started per job, and the results moved once.
///
/// # Examples
/// ```
/// let squares = pm_testing::in_parallel(&[1, 2, 3, 4, 5], 3, |&x| x * x);
/// assert_eq!(squares, vec![1, 4, 9, 16, 25]);
/// ```
pub fn in_parallel<T: Sync, R: Send>(items: &[T], jobs: usize, f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    assert!(jobs >= 1, "work runs on at least one thread");
    pm_trace::on_pool(|| pm_trace::map_parallel(items, jobs, |_, item| f(item)))
}

#[cfg(test)]
mod tests {
    use std::panic;
    use std::sync::Mutex;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::thread;

    use super::*;

    #[test]
    fn the_results_come_in_the_order_of_the_items_on_any_number_of_threads() {
        let items: Vec<u64> = (0..1000).collect();
        let expected: Vec<u64> = items.iter().map(|x| x * x).collect();
        for jobs in [1, 2, 7, 64] {
            assert_eq!(in_parallel(&items, jobs, |&x| x * x), expected, "{jobs} jobs");
        }
        // More threads than items, and no item at all.
        assert_eq!(in_parallel(&items[..3], 64, |&x| x + 1), vec![1, 2, 3]);
        assert_eq!(in_parallel(&items[..0], 4, |&x| x), Vec::<u64>::new());
    }

    #[test]
    fn every_item_is_computed_once_and_several_threads_share_the_work() {
        // Every item waits until a second thread has taken an item, so one thread alone would never end.
        if pm_trace::threads() < 2 {
            return;
        }
        let items: Vec<usize> = (0..64).collect();
        let seen = Mutex::new(Vec::new());
        let threads = Mutex::new(Vec::new());
        in_parallel(&items, 4, |&item| {
            seen.lock().expect("no abort").push(item);
            {
                let mut threads = threads.lock().expect("no abort");
                if !threads.contains(&thread::current().id()) {
                    threads.push(thread::current().id());
                }
            }
            while threads.lock().expect("no abort").len() < 2 {
                thread::yield_now();
            }
        });
        let mut seen = seen.into_inner().expect("no abort");
        seen.sort_unstable();
        assert_eq!(seen, items);
        assert!(threads.into_inner().expect("no abort").len() >= 2);
    }

    #[test]
    fn an_abort_of_an_item_reaches_the_caller_after_the_other_items_ran() {
        let items: Vec<usize> = (0..32).collect();
        let ran = AtomicUsize::new(0);
        let aborted = panic::catch_unwind(panic::AssertUnwindSafe(|| {
            in_parallel(&items, 4, |&item| {
                assert!(item != 5, "item {item} aborts");
                ran.fetch_add(1, Ordering::Relaxed);
            })
        }));
        let message = aborted.expect_err("the abort is passed on");
        let text = message.downcast_ref::<String>().expect("the message of the assertion");
        assert!(text.contains("item 5 aborts"), "{text}");
        assert_eq!(ran.load(Ordering::Relaxed), 31);
    }
}
