//! The threads the kernel computes on, one pool of them per process, which every parallel phase at every level shares:
//! the thread that starts a phase computes its items, and beside it helpers it calls from the pool, which end with the
//! phase.
//!
//! The pool is a number of threads, not threads that wait for work: a helper is a new thread of the standard library,
//! called for the work of one phase. That costs a fraction of a millisecond of processor time ([`WORTH_A_THREAD`]) and
//! nothing between the phases. So a small phase runs on the thread that starts it, and only a phase with enough work
//! calls helpers, as many as its work is worth ([`as_worth`]).
//!
//! The helpers of all phases of the process together are as many as there are processors for them ([`COMPUTING`]).
//! Phases nest (the parts of a run side by side, the faces of a check inside each part): where the outer one has taken
//! every processor, the inner ones run on the threads that start them, and as those of the outer one end, the inner
//! ones that still run call helpers in their place.
//!
//! A thread that has no item of its phase left waits for the helpers of the phase, and for nothing else: it takes no
//! work of another phase meanwhile. So a thread that builds a value others wait for (the build of a `OnceLock`) may
//! start phases: none of the threads it waits for wants the value.
//!
//! The thread that called a helper joins it once it has no item left itself. None is left to end on its own: a thread whose
//! handle is dropped is detached, and the C library of Linux still reads the memory of the thread after it has detached
//! it, which the thread gives back when it ends at that moment.
//! A helper works for the request of the thread that called it: it checks its stop token ([`crate::Stop`]).
//!
//! The number of threads is one per processor the process may use, or the value of the environment variable
//! `PM_THREADS` (1 runs everything on the calling thread, which keeps a measurement by instructions free of the
//! scheduling of the threads). Where the platform reports no parallelism (WebAssembly without threads) it is 1.

use std::cell::Cell;
use std::num::NonZero;
use std::panic::{self, Location};
use std::sync::atomic::{AtomicIsize, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Mutex, OnceLock, PoisonError};
use std::thread::{self, Builder, Scope, ScopedJoinHandle};

use crate::{StopToken, monotonic_clock, stop};

/// The environment variable that names the number of threads ([`threads`]).
const THREADS_VARIABLE: &str = "PM_THREADS";

/// The stack of a helper: 16 MiB, twice the stack of the main thread of the platforms, which the kernel runs on
/// elsewhere. A helper runs whole parts besides the items of a phase. Only the part of the stack that is used is
/// committed.
const STACK: usize = 16 << 20;

/// The work a helper is called for, in nanoseconds: 2 ms. A call takes some 40 µs of processor time on an idle machine
/// and up to 0.4 ms on one whose processors are all taken (measured on eight cores: starting the thread, ending it, and
/// what the change of threads does to the caches), so that it costs next to nothing where it helps, and at most about a
/// fifth of the work where it comes too late to help. Depends on the system, not on the phases.
const WORTH_A_THREAD: u64 = 2_000_000;

/// The work from which on a phase calls helpers, in nanoseconds: that of two threads. Below it a helper would start when
/// much of the work is done.
const SHARED_FROM: u64 = 2 * WORTH_A_THREAD;

/// The threads that compute besides the one that started the outermost phase: one more per helper called, one less while
/// a thread waits for its helpers. A phase that takes the helpers its work is worth calls none while these are as many
/// as the other processors. Below zero while more threads wait than help, above the processors where a phase names the
/// number of its threads ([`together`]) or several threads start phases of their own. Relaxed: it hands over no data and
/// decides only how many helpers are called.
static COMPUTING: AtomicIsize = AtomicIsize::new(0);

thread_local! {
    /// The number of the thread among those of its phase ([`thread_number`]).
    static NUMBER: Cell<usize> = const { Cell::new(0) };
    /// Whether the thread has a stack of [`STACK`].
    static DEEP: Cell<bool> = const { Cell::new(false) };
}

/// How many threads the process computes on: 1 where it computes serially.
///
/// # Cost
/// One atomic read; the first call asks the environment and the system.
pub fn threads() -> usize {
    static THREADS: OnceLock<usize> = OnceLock::new();
    *THREADS.get_or_init(|| {
        std::env::var(THREADS_VARIABLE)
            .ok()
            .and_then(|named| named.parse().ok())
            .filter(|&named| named > 0)
            .unwrap_or_else(|| thread::available_parallelism().map_or(1, NonZero::get))
    })
}

/// The number of the calling thread among those of its phase: 0 for a thread that is no helper, as the one that starts
/// the phase, from 1 on for its helpers in the order they were called.
pub fn thread_number() -> usize {
    NUMBER.get()
}

/// Runs `op` on a thread with the stack of the threads of the pool, on the calling thread if it is one or the process
/// computes serially; the calling thread waits for it. For work that needs more stack than the thread of a test or of a
/// request has. `op` works for the request of the calling thread: it checks its stop token ([`crate::Stop`]). An abort of
/// `op` is passed on to the caller unchanged.
///
/// # Cost
/// Starting a thread, unless the calling one has the stack. Where the system starts none, `op` runs on the calling
/// thread.
pub fn on_pool<R: Send>(op: impl FnOnce() -> R + Send) -> R {
    if DEEP.get() || threads() == 1 {
        return op();
    }
    // Taken by the thread that runs it.
    let op = Mutex::new(Some(op));
    let run = || {
        let op = op.lock().unwrap_or_else(PoisonError::into_inner).take();
        op.expect("the work runs once, on the thread started or, where none starts, on the calling one")()
    };
    let token = stop::current();
    thread::scope(|scope| {
        let started = Builder::new().stack_size(STACK).spawn_scoped(scope, || {
            DEEP.set(true);
            stop::within(token, run)
        });
        match started {
            Ok(thread) => thread.join().unwrap_or_else(|abort| panic::resume_unwind(abort)),
            Err(_) => run(),
        }
    })
}

/// The helpers a thread called for a phase, which it joins when it has no item of the phase left.
type Called<'scope> = Vec<ScopedJoinHandle<'scope, ()>>;

/// Waits for the threads `called` to end. An abort of one is passed on to the caller.
fn join(called: Called<'_>) {
    for helper in called {
        helper.join().unwrap_or_else(|abort| panic::resume_unwind(abort));
    }
}

/// The helpers of one phase.
struct Helpers {
    /// The stop token of the request of the phase.
    token: Option<StopToken>,
    /// How many were called so far.
    called: AtomicUsize,
}

impl Helpers {
    /// None yet, for a phase of the calling thread.
    fn none() -> Helpers {
        Helpers {
            token: stop::current(),
            called: AtomicUsize::new(0),
        }
    }

    /// Calls a helper that runs `work`, whether or not a processor is free for it, and then joins the helpers `work` called
    /// in turn. Nothing if the system starts no thread; the phase then goes on without.
    ///
    /// # Returns
    /// The helper, for the calling thread to join.
    ///
    /// # Preconditions
    /// `work` does not unwind.
    fn call<'scope, 'env>(
        &self,
        scope: &'scope Scope<'scope, 'env>,
        work: impl FnOnce() -> Called<'scope> + Send + 'scope,
    ) -> Option<ScopedJoinHandle<'scope, ()>> {
        let number = self.called.fetch_add(1, Ordering::Relaxed) + 1;
        let token = self.token.clone();
        COMPUTING.fetch_add(1, Ordering::Relaxed);
        let started = Builder::new()
            .name(format!("pm-helper-{number}"))
            .stack_size(STACK)
            .spawn_scoped(scope, move || {
                NUMBER.set(number);
                DEEP.set(true);
                let called = stop::within(token, work);
                COMPUTING.fetch_sub(1, Ordering::Relaxed);
                join(called);
            });
        if started.is_err() {
            COMPUTING.fetch_sub(1, Ordering::Relaxed);
        }
        started.ok()
    }

    /// Runs `body`, which may call helpers in the scope it is given, and joins those it returns. While the calling thread
    /// waits, its processor is free for a helper of another phase.
    ///
    /// # Preconditions
    /// `body` does not unwind.
    fn during<'env>(&self, body: impl for<'scope> FnOnce(&'scope Scope<'scope, 'env>) -> Called<'scope>) {
        let mut waits = false;
        thread::scope(|scope| {
            let called = body(scope);
            waits = !called.is_empty();
            if waits {
                COMPUTING.fetch_sub(1, Ordering::Relaxed);
            }
            join(called);
        });
        if waits {
            COMPUTING.fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// The step of a phase: takes the next item of what its threads share, computes it and returns how many items are left
/// to take; none once there was no item to take. It gives the same results on any thread, and does not unwind.
pub(crate) type Step<'s> = &'s (dyn Fn() -> Option<usize> + Sync);

/// A phase that calls the helpers its work is worth ([`as_worth`]).
struct Phase<'s> {
    step: Step<'s>,
    /// The average cost of an item at the place that started the phase.
    cost: Cost,
    helpers: Helpers,
}

impl Phase<'_> {
    /// Calls the helpers that `left` items are worth where one takes `each` nanoseconds, less those called already, as
    /// far as there are processors for them, and adds them to those the calling thread `called`. The calling thread takes one
    /// of the items itself.
    fn call_as_worth<'scope, 'env>(
        &'env self,
        scope: &'scope Scope<'scope, 'env>,
        each: u64,
        left: usize,
        called: &mut Called<'scope>,
    ) {
        let work = each.saturating_mul(left as u64);
        if work < SHARED_FROM {
            return;
        }
        let others = left.saturating_sub(1).min(threads() - 1);
        let worth = usize::try_from(work / WORTH_A_THREAD).map_or(others, |worth| worth.min(others));
        while self.helpers.called.load(Ordering::Relaxed) < worth
            && COMPUTING.load(Ordering::Relaxed) < threads() as isize - 1
        {
            match self.helpers.call(scope, || self.take_part(scope, Vec::new())) {
                Some(helper) => called.push(helper),
                None => break,
            }
        }
    }

    /// Computes items of the phase on the calling thread until none is left to take, calls after each the helpers that
    /// the rest is worth by what the items of this thread took, and takes that in for the phases to come.
    ///
    /// # Returns
    /// The helpers the calling thread has to join: those it had `called` before, and those it called meanwhile.
    fn take_part<'scope, 'env>(
        &'env self,
        scope: &'scope Scope<'scope, 'env>,
        mut called: Called<'scope>,
    ) -> Called<'scope> {
        let start = monotonic_clock();
        let (mut done, mut each) = (0u64, 0);
        while let Some(left) = (self.step)() {
            done += 1;
            each = monotonic_clock().saturating_sub(start) / done;
            self.call_as_worth(scope, each, left, &mut called);
        }
        if done > 0 {
            self.cost.learn(each);
        }
        called
    }
}

/// Works through a phase on `participants` threads, the calling one among them and never more than [`threads`], from the
/// start: for work that whoever starts it knows to be large. Returns when `step` has returned none on every thread. With
/// a single participant `step` runs on the calling thread alone.
///
/// # Preconditions
/// `participants` ≥ 1; `step` is as [`Step`] says.
///
/// # Cost
/// A thread started per further participant.
pub(crate) fn together(participants: usize, step: Step<'_>) {
    assert!(participants >= 1, "work runs on at least one thread");
    let work = || while step().is_some() {};
    let others = participants.min(threads()) - 1;
    if others == 0 {
        return work();
    }
    let helpers = Helpers::none();
    helpers.during(|scope| {
        let calls = (0..others).map_while(|_| {
            helpers.call(scope, move || {
                work();
                Vec::new()
            })
        });
        let called = calls.collect();
        work();
        called
    });
}

/// Runs `helper` on up to `others` further threads while `caller` runs on the calling one, for work whose threads wait
/// for one another ([`crate::team`]). No more helpers are called than there are processors free for them. `caller` is
/// given their number once all are called. Returns when all of them are done.
///
/// # Preconditions
/// Neither `helper` nor `caller` unwinds, and none of them waits for more helpers than `caller` was given.
///
/// # Cost
/// A thread started per helper.
pub(crate) fn alongside(others: usize, helper: &(dyn Fn() + Sync), caller: impl FnOnce(usize)) {
    let taken = usize::try_from(COMPUTING.load(Ordering::Relaxed)).unwrap_or(0);
    let others = others.min((threads() - 1).saturating_sub(taken));
    if others == 0 {
        return caller(0);
    }
    let helpers = Helpers::none();
    helpers.during(|scope| {
        let calls = (0..others).map_while(|_| {
            helpers.call(scope, move || {
                helper();
                Vec::new()
            })
        });
        let called: Called<'_> = calls.collect();
        caller(called.len());
        called
    });
}

/// Works through a phase of `items` items started at `place` of the code: on the calling thread, and beside it on as many
/// helpers as the work of the phase is worth and as there are processors for. Returns when `step` has returned none on
/// every thread.
///
/// What an item costs is known only once it ran. The phases started at one place are alike, so the calling thread
/// expects of an item what those at `place` took before, as an average ([`Cost`]), and nothing where none ran yet. After
/// each item a thread expects of the rest what its own items of this phase took, and calls the helpers they are worth by
/// that. So a small phase stays on the calling thread, a large one has its helpers from the start, one that turns out
/// large has them after the first item that shows it, and one that began while every processor was taken has them once
/// some are free. How many threads help, and which, follows from the clock and from what runs beside the phase; the
/// results do not depend on it.
///
/// # Preconditions
/// `step` is as [`Step`] says.
///
/// # Cost
/// A reading of the clock per item, a thread started per helper. Where a phase turns out large only by its first item,
/// the items behind that one start as much later.
pub(crate) fn as_worth(place: &'static Location<'static>, items: usize, step: Step<'_>) {
    if threads() == 1 {
        while step().is_some() {}
        return;
    }
    let phase = Phase {
        step,
        cost: Cost::at(place),
        helpers: Helpers::none(),
    };
    phase.helpers.during(|scope| {
        let mut called = Vec::new();
        phase.call_as_worth(scope, phase.cost.expected(), items, &mut called);
        phase.take_part(scope, called)
    });
}

/// The average cost of an item of the phases started at a place of the code, in nanoseconds; 0 where none ran yet. It
/// decides only how many helpers are called, never a result, so places that fall on the same average may share it, and
/// the reads and writes of several threads need no order.
struct Cost(&'static AtomicU64);

/// How much of the average cost of an item the last phase makes up: one part in 4, so that a place whose items become
/// cheap or dear is known as such after a few phases, and a single phase does not decide.
const MEMORY: u64 = 4;

/// The number of averages kept for the places phases start at: several times the places of the kernel (about thirty),
/// and a prime, so that places that lie at regular distances in memory fall on different ones.
const PLACES: usize = 251;

impl Cost {
    /// The average of the phases started at `place`.
    fn at(place: &'static Location<'static>) -> Cost {
        static COSTS: [AtomicU64; PLACES] = [const { AtomicU64::new(0) }; PLACES];
        let number = std::ptr::from_ref(place).addr() / align_of::<Location<'static>>();
        Cost(&COSTS[number % PLACES])
    }

    /// What an item is expected to take.
    fn expected(&self) -> u64 {
        self.0.load(Ordering::Relaxed)
    }

    /// Takes in that the items of a phase took `each` on average on a thread, of which as much counts as is worth a
    /// helper on every processor: more decides nothing and would only be remembered longer.
    fn learn(&self, each: u64) {
        let each = each.min(WORTH_A_THREAD.saturating_mul(threads() as u64));
        let after = match self.expected() {
            0 => each,
            before => before - before / MEMORY + each / MEMORY,
        };
        self.0.store(after, Ordering::Relaxed);
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use super::*;

    /// The average of a place no phase starts at.
    fn cost_of_no_phase() -> Cost {
        static COST: AtomicU64 = AtomicU64::new(0);
        COST.store(0, Ordering::Relaxed);
        Cost(&COST)
    }

    #[test]
    fn the_cost_of_an_item_follows_the_phases_and_forgets_a_single_one() {
        let cost = cost_of_no_phase();
        assert_eq!(cost.expected(), 0, "nothing is known at the start");
        cost.learn(8_000);
        assert_eq!(cost.expected(), 8_000, "the first phase alone");
        cost.learn(4_000);
        assert_eq!(cost.expected(), 7_000, "three parts of what was known, one of the new");
        // An item of a second counts as one that is worth a helper on every processor, and is forgotten after a few
        // phases of small items: 0.75²⁰ = 0.3 %.
        cost.learn(1_000_000_000);
        let most = WORTH_A_THREAD * threads() as u64;
        assert!(cost.expected() <= 7_000 + most / MEMORY, "{}", cost.expected());
        for _ in 0..20 {
            cost.learn(4_000);
        }
        assert!(cost.expected() < 4_000 + most / 250, "{}", cost.expected());
    }

    #[test]
    fn work_on_the_pool_has_its_stack_and_gives_its_result_and_passes_an_abort_on() {
        /// Uses `frames` stack frames of a kilobyte each: with 8192 of them more than the 2 MiB of the thread of a test.
        fn deep(frames: usize) -> usize {
            let kilobyte = std::hint::black_box([frames; 128]);
            if frames == 0 {
                0
            } else {
                deep(frames - 1) + kilobyte[frames % 128] / frames
            }
        }
        if threads() > 1 {
            assert_eq!(on_pool(|| deep(8192)), 8192);
            assert_eq!(on_pool(|| on_pool(|| deep(8192))), 8192, "one stack for both");
        }
        let abort = panic::catch_unwind(|| on_pool(|| panic!("an abort inside")));
        let abort = abort.expect_err("the abort is passed on");
        assert_eq!(abort.downcast_ref::<&str>(), Some(&"an abort inside"));
    }

    #[test]
    fn a_thread_that_is_no_helper_has_the_number_0_and_the_helpers_of_a_phase_theirs() {
        assert_eq!(thread_number(), 0);
        // Every thread takes items until each participant has taken one, so that all of them have to run.
        let participants = threads().min(3);
        let seen = Mutex::new(BTreeSet::new());
        let taken = AtomicUsize::new(0);
        together(participants, &|| {
            if taken.fetch_add(1, Ordering::Relaxed) >= participants {
                return None;
            }
            seen.lock().expect("no abort").insert(thread_number());
            while seen.lock().expect("no abort").len() < participants {
                thread::yield_now();
            }
            Some(1)
        });
        let seen = seen.into_inner().expect("no abort");
        assert_eq!(
            seen.into_iter().collect::<Vec<_>>(),
            (0..participants).collect::<Vec<_>>()
        );
        assert_eq!(thread_number(), 0);
    }
}
