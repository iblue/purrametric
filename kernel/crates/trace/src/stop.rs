//! Stopping a request from outside: a token that whoever runs the request sets, possibly from another thread; a check at
//! the points every long computation passes (the counters and the spans of the trace) that unwinds with the payload
//! [`Stopped`] once the token is set; and [`Stop::run`], the only place that catches that unwind.
//!
//! The token hangs on the thread, as the recording does: every layer down to numerics passes a check, and a parameter
//! would appear in every signature of every layer. It is installed by [`Stop::run`] and handed to the threads of the
//! pool by the pool itself, with each task, so that a task always checks the token of the request it belongs to.
//!
//! Whoever calls [`Stop::run`] discards what a stopped body computed, so the code between a check and that call needs
//! no more unwind safety than a bug already requires of it: a lock a check can run under takes the lock past its
//! poisoning, and no `Drop` reaches a check.
//!
//! In WebAssembly a panic aborts the instance, so a check never raises there: it compiles to nothing.

use std::any::Any;
use std::cell::Cell;
use std::panic::{self, AssertUnwindSafe};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

/// The number of tokens in the process that are set and still alive. A check reads the token of its thread only while
/// this is above 0, so that a check costs one read of it while no stop is pending. Relaxed throughout: it only lets a
/// stop become visible, it hands over no data.
static PENDING: AtomicUsize = AtomicUsize::new(0);

thread_local! {
    /// The token of the request this thread works for, if any.
    static TOKEN: Cell<Option<StopToken>> = const { Cell::new(None) };
}

/// The flag behind a token.
///
/// Invariant: [`PENDING`] counts the flag from the moment `stopped` is set until the flag is dropped. Established by
/// [`StopToken::stop`], which counts it only when it sets it from false, and by its `Drop`.
struct Flag {
    stopped: AtomicBool,
}

impl Drop for Flag {
    fn drop(&mut self) {
        if *self.stopped.get_mut() {
            PENDING.fetch_sub(1, Ordering::Relaxed);
        }
    }
}

/// The stop token of one request: once set, every check on a thread that works for the request unwinds.
///
/// Invariant: a token, once set, stays set; its clones share the flag. A token lives as long as its request, so that
/// a set token does not keep the checks of other requests on their slow path.
///
/// # Cost
/// One allocation per token; a clone is an atomic increment.
#[derive(Clone)]
pub struct StopToken(Arc<Flag>);

impl Default for StopToken {
    fn default() -> StopToken {
        StopToken::new()
    }
}

impl StopToken {
    /// A token that is not set.
    pub fn new() -> StopToken {
        StopToken(Arc::new(Flag {
            stopped: AtomicBool::new(false),
        }))
    }

    /// Sets the token: every later check on a thread that works for its request unwinds. From any thread; setting it
    /// again changes nothing.
    ///
    /// # Cost
    /// Two atomic operations.
    pub fn stop(&self) {
        if !self.0.stopped.swap(true, Ordering::Relaxed) {
            PENDING.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// True once [`StopToken::stop`] was called on the token or a clone of it.
    pub fn is_stopped(&self) -> bool {
        self.0.stopped.load(Ordering::Relaxed)
    }
}

/// The payload of the unwind of a stop. It never reaches the panic hook: a check raises it with `resume_unwind`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stopped;

/// The boundary of a request that can be stopped.
pub enum Stop {}

impl Stop {
    /// Runs `body` with `token` as the token of this thread and of the tasks it hands to the pool, and restores the
    /// token that was installed before afterwards, also when `body` unwinds.
    ///
    /// `body` need not be unwind safe: the caller discards what it changed when it was stopped, as the boundary of a
    /// request discards its clone of the session.
    ///
    /// # Errors
    /// [`Stopped`] if a check inside `body` found the token set. Any other abort of `body` is passed on unchanged.
    ///
    /// # Cost
    /// A clone of the token and two writes of a thread local, besides `body`.
    pub fn run<T>(token: &StopToken, body: impl FnOnce() -> T) -> Result<T, Stopped> {
        let _installed = Installed::enter(Some(token.clone()));
        match panic::catch_unwind(AssertUnwindSafe(body)) {
            Ok(value) => Ok(value),
            Err(abort) if Stop::is_stop(abort.as_ref()) => Err(Stopped),
            Err(abort) => panic::resume_unwind(abort),
        }
    }

    /// True if `abort`, the payload of an unwind, is a stop. For whoever catches unwinds for another reason and must
    /// pass a stop on, or report it as one.
    pub fn is_stop(abort: &(dyn Any + Send)) -> bool {
        abort.is::<Stopped>()
    }
}

/// Unwinds with [`Stopped`] if the token of this thread is set, unless the thread is unwinding already (a second
/// unwind would abort the process). The check of the counters and the spans.
///
/// # Cost
/// One relaxed atomic read and one comparison while no stop is pending in the process; nothing in WebAssembly.
#[inline]
pub(crate) fn check() {
    #[cfg(not(target_arch = "wasm32"))]
    if PENDING.load(Ordering::Relaxed) != 0 {
        check_token();
    }
}

/// [`check`] while a stop is pending somewhere in the process: apart, so that only the read of the count is inlined.
#[cfg(not(target_arch = "wasm32"))]
#[cold]
#[inline(never)]
fn check_token() {
    let stopped = TOKEN.with(|token| {
        let installed = token.take();
        let stopped = installed.as_ref().is_some_and(StopToken::is_stopped);
        token.set(installed);
        stopped
    });
    if stopped && !std::thread::panicking() {
        panic::resume_unwind(Box::new(Stopped));
    }
}

/// The token of this thread, to hand to the tasks it gives the pool. Not in WebAssembly, which has no pool.
///
/// # Cost
/// A clone of the token, if there is one.
#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn current() -> Option<StopToken> {
    TOKEN.with(|token| {
        let installed = token.take();
        let copy = installed.clone();
        token.set(installed);
        copy
    })
}

/// Runs `body` with `token` as the token of this thread and restores the one before afterwards, also when `body`
/// unwinds. For the pool, which runs a task for the request that handed it over; not in WebAssembly, which has none.
#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn within<T>(token: Option<StopToken>, body: impl FnOnce() -> T) -> T {
    let _installed = Installed::enter(token);
    body()
}

/// A token installed on this thread for the duration of a body. Dropping it, also while unwinding, restores the token
/// that was there before.
struct Installed {
    previous: Option<StopToken>,
}

impl Installed {
    fn enter(token: Option<StopToken>) -> Installed {
        Installed {
            previous: TOKEN.replace(token),
        }
    }
}

impl Drop for Installed {
    fn drop(&mut self) {
        TOKEN.set(self.previous.take());
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Barrier;
    use std::thread;

    use super::*;
    use crate::{Counter, Trace};

    /// Counts until the token stops it, as an inner loop of the kernel does; a bound keeps a failing test finite.
    fn count_until_stopped() -> u64 {
        const BOUND: u64 = 1 << 32;
        let mut rounds = 0;
        while rounds < BOUND {
            Trace::count(Counter::NewtonSteps, 1);
            rounds += 1;
        }
        rounds
    }

    #[test]
    fn a_body_without_a_stop_returns_its_value() {
        let token = StopToken::new();
        assert_eq!(Stop::run(&token, || 7), Ok(7));
        assert!(!token.is_stopped());
    }

    #[test]
    fn a_set_token_ends_the_body_at_its_first_check() {
        let token = StopToken::new();
        token.stop();
        let mut after = false;
        let outcome = Stop::run(&token, || {
            Trace::count(Counter::NewtonSteps, 1);
            after = true;
        });
        assert_eq!(outcome, Err(Stopped));
        assert!(!after, "the counter is a check");
    }

    #[test]
    fn a_span_is_a_check() {
        let token = StopToken::new();
        token.stop();
        let outcome = Stop::run(&token, || {
            Trace::span(crate::Span::Feature, crate::Module::Features, || 1)
        });
        assert_eq!(outcome, Err(Stopped));
    }

    #[test]
    fn a_body_without_a_check_ends_normally_with_its_token_set() {
        let token = StopToken::new();
        token.stop();
        assert_eq!(Stop::run(&token, || 3), Ok(3));
    }

    #[test]
    fn a_stop_from_another_thread_ends_a_running_body() {
        let token = StopToken::new();
        let started = Barrier::new(2);
        let outcome = thread::scope(|scope| {
            let running = scope.spawn(|| {
                Stop::run(&token, || {
                    started.wait();
                    count_until_stopped()
                })
            });
            started.wait();
            token.stop();
            running.join().expect("a stop is no panic of the thread")
        });
        assert_eq!(outcome, Err(Stopped));
    }

    #[test]
    fn a_stop_reaches_the_items_of_a_parallel_phase() {
        let items: Vec<u32> = (0..64).collect();
        let token = StopToken::new();
        token.stop();
        let outcome = Stop::run(&token, || {
            crate::map_parallel(&items, crate::threads(), |_, &item| item)
        });
        assert_eq!(outcome, Err(Stopped), "each item checks before it starts");
    }

    #[test]
    fn every_task_of_the_pool_carries_the_token_of_its_request() {
        let items: Vec<u32> = (0..256).collect();
        let token = StopToken::new();
        let shares = |installed: Option<StopToken>| installed.is_some_and(|t| Arc::ptr_eq(&t.0, &token.0));
        let seen = Stop::run(&token, || {
            let items = crate::map_parallel(&items, crate::threads(), |_, _| shares(current()));
            (items, crate::on_pool(|| shares(current())))
        })
        .expect("not stopped");
        assert!(seen.0.iter().all(|&shared| shared), "every item, on whichever thread");
        assert!(seen.1, "the work given to the pool");
    }

    #[test]
    fn a_stop_set_during_a_parallel_phase_reaches_the_threads_of_the_pool() {
        let items: Vec<u32> = (0..8).collect();
        let token = StopToken::new();
        let outcome = thread::scope(|scope| {
            let running = scope.spawn(|| {
                Stop::run(&token, || {
                    crate::map_parallel(&items, crate::threads(), |_, _| count_until_stopped())
                })
            });
            // The items count until stopped, so the phase ends only by the stop, whenever it comes.
            token.stop();
            running.join().expect("a stop is no panic of the thread")
        });
        assert_eq!(outcome, Err(Stopped));
    }

    #[test]
    fn the_token_of_one_request_does_not_stop_another() {
        let stopped = StopToken::new();
        stopped.stop();
        let other = StopToken::new();
        assert_eq!(Stop::run(&other, || count_bounded(1000)), Ok(1000));
        assert_eq!(Stop::run(&stopped, || count_bounded(1000)), Err(Stopped));
    }

    /// Counts `rounds` times.
    fn count_bounded(rounds: u64) -> u64 {
        for _ in 0..rounds {
            Trace::count(Counter::NewtonSteps, 1);
        }
        rounds
    }

    #[test]
    fn the_token_before_is_restored_after_a_stop() {
        let outer = StopToken::new();
        let inner = StopToken::new();
        inner.stop();
        let outcome = Stop::run(&outer, || {
            assert_eq!(Stop::run(&inner, || count_bounded(1)), Err(Stopped));
            count_bounded(1)
        });
        assert_eq!(outcome, Ok(1), "the outer token is installed again and not set");
        assert!(current().is_none(), "nothing is installed outside a run");
    }

    #[test]
    fn another_abort_is_passed_on_unchanged() {
        let token = StopToken::new();
        let abort = panic::catch_unwind(|| Stop::run(&token, || panic::panic_any(5_u8))).expect_err("passed on");
        assert_eq!(abort.downcast_ref::<u8>(), Some(&5));
    }

    #[test]
    fn a_check_while_unwinding_does_not_raise() {
        /// Counts when dropped, as a `Drop` that reached a check would.
        struct CountsOnDrop;
        impl Drop for CountsOnDrop {
            fn drop(&mut self) {
                Trace::count(Counter::NewtonSteps, 1);
            }
        }
        let token = StopToken::new();
        token.stop();
        let abort = panic::catch_unwind(|| {
            Stop::run(&token, || {
                let _counts = CountsOnDrop;
                panic::panic_any(9_u8)
            })
        })
        .expect_err("passed on");
        assert_eq!(
            abort.downcast_ref::<u8>(),
            Some(&9),
            "the first abort, not a stop on top of it"
        );
    }

    #[test]
    fn is_stop_tells_a_stop_from_other_aborts() {
        assert!(Stop::is_stop(&Stopped));
        assert!(!Stop::is_stop(&"a message"));
    }
}
