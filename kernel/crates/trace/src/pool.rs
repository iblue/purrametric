//! The threads the kernel computes on: one pool per process, shared by every parallel phase at every level, started
//! on first use. Where the platform offers no threads (WebAssembly without threads) there is no pool and everything
//! runs on the calling thread.
//!
//! The pool schedules by work stealing: a thread that waits for the tasks it started takes other tasks meanwhile, so
//! that parallel phases may nest (the parts of a run side by side, the faces of a check inside each part) without
//! starting threads of their own, and a thread that has no work of its own helps whoever has.
//!
//! A task carries the stop token of the request that handed it over ([`crate::Stop`]) and restores the token of the
//! thread afterwards: a thread that waits may run a task of another request meanwhile.
//!
//! A thread that must not wait for the pool, because it builds a value others may wait for (the build of a `OnceLock`),
//! runs the phases it starts alone ([`alone`]): on itself, one item after the other, with the same results.
//!
//! The number of threads is one per hardware thread, or the value of the environment variable `RAYON_NUM_THREADS` if
//! it is set (1 runs everything on the calling thread, which keeps a measurement by instructions free of the
//! scheduling of the threads).

use std::cell::Cell;

#[cfg(not(target_arch = "wasm32"))]
mod platform {
    use std::sync::OnceLock;

    use crate::stop;

    use rayon_core::{ThreadPool, ThreadPoolBuilder};

    /// The stack of a thread of the pool: 16 MiB, twice the stack of the main thread of the platforms, which the
    /// kernel runs on elsewhere. A thread of the pool runs whole parts besides the items of a phase. Only the part
    /// of the stack that is used is committed.
    const STACK: usize = 16 << 20;

    /// The pool; none if the platform cannot start its threads, which leaves the kernel serial.
    fn pool() -> Option<&'static ThreadPool> {
        static POOL: OnceLock<Option<ThreadPool>> = OnceLock::new();
        POOL.get_or_init(|| {
            ThreadPoolBuilder::new()
                .stack_size(STACK)
                .thread_name(|i| format!("pm-pool-{i}"))
                .build()
                .ok()
        })
        .as_ref()
    }

    pub(super) fn threads() -> usize {
        pool().map_or(1, ThreadPool::current_num_threads)
    }

    pub(super) fn together(participants: usize, work: impl Fn() + Sync) {
        match pool() {
            Some(pool) if participants > 1 => {
                let token = stop::current();
                let (token, work) = (&token, &work);
                pool.in_place_scope(|scope| {
                    for _ in 1..participants {
                        scope.spawn(move |_| stop::within(token.clone(), work));
                    }
                    work();
                });
            }
            _ => work(),
        }
    }

    pub(super) fn on_pool<R: Send>(op: impl FnOnce() -> R + Send) -> R {
        match pool() {
            Some(pool) => {
                let token = stop::current();
                pool.install(move || stop::within(token, op))
            }
            None => op(),
        }
    }

    pub(super) fn thread_index() -> Option<usize> {
        pool().and_then(ThreadPool::current_thread_index)
    }
}

#[cfg(target_arch = "wasm32")]
mod platform {
    pub(super) fn threads() -> usize {
        1
    }

    pub(super) fn together(_participants: usize, work: impl Fn() + Sync) {
        work();
    }

    pub(super) fn on_pool<R: Send>(op: impl FnOnce() -> R + Send) -> R {
        op()
    }

    pub(super) fn thread_index() -> Option<usize> {
        None
    }
}

/// How many threads the pool has: 1 where the kernel computes serially.
///
/// # Cost
/// One atomic read; the first call starts the pool.
pub fn threads() -> usize {
    platform::threads()
}

/// Runs `work` on `participants` threads of the pool at the same time, the calling thread among them, and returns
/// when all have returned. Every participant works for the request of the calling thread: it checks its stop token
/// ([`crate::Stop`]). The participants beyond the threads the pool has free start when a thread frees up; `work`
/// therefore must take its share from a shared counter, and one that comes late finds nothing left. With a single
/// participant, without a pool, or [`alone`], `work` runs once on the calling thread.
///
/// # Preconditions
/// `participants` ≥ 1.
pub(crate) fn together(participants: usize, work: impl Fn() + Sync) {
    assert!(participants >= 1, "work runs on at least one thread");
    platform::together(if is_alone() { 1 } else { participants }, work);
}

thread_local! {
    /// How many scopes of [`alone`] the thread is in.
    static ALONE: Cell<usize> = const { Cell::new(0) };
}

/// Runs `f` with every parallel phase it starts on the calling thread alone ([`crate::map_parallel`]), one item after
/// the other: for work during which the thread must not wait for the pool, the build of a `OnceLock` above all. A
/// thread that waits for the pool takes tasks of other phases meanwhile, and one of them may want the value the thread
/// is building: the thread would wait for itself. The phases give the same results as on the pool. Scopes nest; the
/// thread leaves a scope also where `f` aborts.
///
/// # Cost
/// Two accesses to a counter of the thread; the phases inside on one thread.
pub fn alone<R>(f: impl FnOnce() -> R) -> R {
    /// Leaves the scope when dropped, also on an abort.
    struct Leave;
    impl Drop for Leave {
        fn drop(&mut self) {
            ALONE.with(|depth| depth.set(depth.get() - 1));
        }
    }
    ALONE.with(|depth| depth.set(depth.get() + 1));
    let _leave = Leave;
    f()
}

/// Whether the calling thread is in a scope of [`alone`].
pub(crate) fn is_alone() -> bool {
    ALONE.with(|depth| depth.get() > 0)
}

/// Runs `op` on a thread of the pool, and on the calling thread if that is one already or there is no pool; the
/// calling thread waits for it. For work that needs the larger stack of the pool. `op` works for the request of the
/// calling thread: it checks its stop token ([`crate::Stop`]).
pub fn on_pool<R: Send>(op: impl FnOnce() -> R + Send) -> R {
    platform::on_pool(op)
}

/// The number of the calling thread among the threads of the pool, `None` on any other thread.
pub fn thread_index() -> Option<usize> {
    platform::thread_index()
}
