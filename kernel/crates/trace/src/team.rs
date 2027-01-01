//! A team: threads that work through a sequence of small steps together. Every member runs the same program. A step
//! hands its items to whichever member is free, and no member goes on before the step is complete, so the next step
//! sees all that this one wrote.
//!
//! A phase of [`crate::map_parallel`] starts its threads anew, which a step of some microseconds is not worth. A team
//! starts them once for the whole computation, e.g. for all rounds of an iterative solver. A member that waits for the
//! others looks for the end of their work for some microseconds, longer than most steps last, and then sleeps until one
//! of them wakes it, so that it leaves its processor to other threads and processes.
//!
//! The members come from the pool of the process and count among its threads ([`crate::pool`]): a team that starts
//! while the processors are taken has fewer members, down to the calling thread alone. Which member computes an item
//! and how many there are must not show in the result. It does not if the items of a step write to different places
//! and none reads what another one of the step writes.

use std::any::Any;
use std::ops::Range;
use std::panic::{self, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering, fence};
use std::sync::{Condvar, Mutex, PoisonError};

use crate::{Trace, pool, stop};

/// How often a waiting member looks for what it waits for before it sleeps: some ten microseconds, longer than most steps
/// last and about what it takes to put a thread to sleep and to wake it.
const SPINS: usize = 4096;

/// What the members of a team share.
struct Shared {
    /// The number of members, 0 until all are called.
    members: AtomicUsize,
    /// The next item of the present step.
    next: AtomicUsize,
    /// The members that have completed the present step.
    arrived: AtomicUsize,
    /// The number of completed steps.
    step: AtomicUsize,
    /// Whether a member has aborted, so that no step can be completed any more.
    aborted: AtomicBool,
    /// The payload of the first abort.
    payload: Mutex<Option<Box<dyn Any + Send>>>,
    /// The members that sleep or are about to. Changed only under `bed`.
    sleepers: AtomicUsize,
    /// Held by a member from before its last look at what it waits for until it sleeps.
    bed: Mutex<()>,
    /// Wakes all members that sleep.
    alarm: Condvar,
}

/// The payload with which a member leaves because another one has aborted.
struct Left;

impl Shared {
    /// Waits until `ready`, or leaves the team if a member has aborted. Whoever makes it ready calls [`Self::wake`]
    /// afterwards.
    fn wait(&self, ready: impl Fn() -> bool) {
        if ready() {
            return;
        }
        let over = || ready() || self.aborted.load(Ordering::Relaxed);
        let soon = (0..SPINS).any(|_| {
            std::hint::spin_loop();
            over()
        });
        if !soon {
            let mut bed = self.bed.lock().unwrap_or_else(PoisonError::into_inner);
            self.sleepers.fetch_add(1, Ordering::Relaxed);
            // Either this member sees here what another one has written, or that one sees in `wake` that it sleeps.
            fence(Ordering::SeqCst);
            while !over() {
                bed = self.alarm.wait(bed).unwrap_or_else(PoisonError::into_inner);
            }
            self.sleepers.fetch_sub(1, Ordering::Relaxed);
        }
        if !ready() {
            panic::resume_unwind(Box::new(Left));
        }
    }

    /// Wakes the members that sleep, so that they look again for what they wait for. The caller has written before what
    /// one of them may wait for.
    fn wake(&self) {
        fence(Ordering::SeqCst);
        if self.sleepers.load(Ordering::Relaxed) > 0 {
            // A member that has looked in vain holds the lock until it sleeps, so the alarm reaches it.
            drop(self.bed.lock().unwrap_or_else(PoisonError::into_inner));
            self.alarm.notify_all();
        }
    }

    /// Ends step number `step` for one member once all have arrived. The last one runs `last` before the others go on.
    fn complete(&self, step: usize, last: impl FnOnce()) {
        // The last member to arrive has seen what all others wrote and hands it on with the number of the step.
        let members = self.members.load(Ordering::Relaxed);
        if self.arrived.fetch_add(1, Ordering::AcqRel) + 1 == members {
            last();
            self.arrived.store(0, Ordering::Relaxed);
            self.next.store(0, Ordering::Relaxed);
            self.step.store(step + 1, Ordering::Release);
            self.wake();
        } else {
            self.wait(|| self.step.load(Ordering::Acquire) != step);
        }
    }

    /// Runs the program of one member and keeps the payload of the first abort.
    fn run<R>(&self, program: impl FnOnce() -> R) -> Option<R> {
        match panic::catch_unwind(AssertUnwindSafe(|| Trace::unrecorded(program))) {
            Ok(result) => Some(result),
            Err(payload) => {
                self.aborted.store(true, Ordering::Relaxed);
                if !payload.is::<Left>() {
                    let mut first = self.payload.lock().unwrap_or_else(PoisonError::into_inner);
                    first.get_or_insert(payload);
                }
                self.wake();
                None
            }
        }
    }
}

/// Which items of a step in a given order are done ([`Member::ordered`]). The same marks serve any number of such steps,
/// one after the other.
///
/// Invariant: between two steps no mark exceeds the number of completed ones. Established by [`Member::ordered`], unless
/// a member aborts within the step.
#[derive(Debug)]
pub struct Marks {
    /// The number of completed steps.
    passes: AtomicUsize,
    /// The step that completed each item last, counted from 1.
    done: Vec<AtomicUsize>,
}

impl Marks {
    /// The marks of `items` items, none of them done.
    ///
    /// # Examples
    /// ```
    /// assert_eq!(pm_trace::Marks::new(3).len(), 3);
    /// ```
    pub fn new(items: usize) -> Self {
        Self {
            passes: AtomicUsize::new(0),
            done: (0..items).map(|_| AtomicUsize::new(0)).collect(),
        }
    }

    /// The number of items.
    pub fn len(&self) -> usize {
        self.done.len()
    }

    /// Whether there are no items.
    pub fn is_empty(&self) -> bool {
        self.done.is_empty()
    }
}

/// One thread of a team ([`team`]) or a thread that works alone ([`Member::alone`]).
///
/// Invariant: all members of a team take the same steps in the same order. Established by the program, which every
/// member runs and which decides only by values that are equal on all members.
pub struct Member<'t> {
    /// None for a thread that works alone.
    shared: Option<&'t Shared>,
}

impl Member<'_> {
    /// The calling thread without a team: its steps run in the order of their items.
    pub fn alone() -> Member<'static> {
        Member { shared: None }
    }

    /// One step: runs `work` on consecutive ranges of at most `grain` items that together cover `0..items`, each on
    /// one member, and returns once all of them are done. What they wrote, also with relaxed atomics, is visible to
    /// every member afterwards. A member that reads it outside of a step has to do so before its next step: from then
    /// on others may write it again.
    ///
    /// # Parameters
    /// - `items`: the number of items, equal on all members.
    /// - `grain`: the most items a member takes at a time, equal on all members.
    /// - `work`: computes the items of a range. It runs unrecorded.
    ///
    /// # Preconditions
    /// `grain` ≥ 1. `work` takes no step itself. The result of a range does not depend on another range of the step.
    ///
    /// # Cost
    /// An atomic addition per range and one per member, no allocation. The members that finish first wait for the others,
    /// beyond some microseconds asleep.
    ///
    /// # Examples
    /// ```
    /// use std::sync::atomic::{AtomicU64, Ordering};
    ///
    /// let squares: Vec<AtomicU64> = (0..100).map(|_| AtomicU64::new(0)).collect();
    /// pm_trace::team(4, |member| {
    ///     member.each(squares.len(), 8, |range| {
    ///         for i in range {
    ///             squares[i].store((i * i) as u64, Ordering::Relaxed);
    ///         }
    ///     });
    /// });
    /// assert_eq!(squares[9].load(Ordering::Relaxed), 81);
    /// ```
    pub fn each(&self, items: usize, grain: usize, work: impl Fn(Range<usize>)) {
        assert!(grain >= 1, "a range holds at least one item");
        stop::check();
        let Some(shared) = self.shared else {
            for start in (0..items).step_by(grain) {
                work(start..(start + grain).min(items));
            }
            return;
        };
        let step = shared.step.load(Ordering::Relaxed);
        loop {
            let start = shared.next.fetch_add(grain, Ordering::Relaxed);
            if start >= items {
                break;
            }
            work(start..(start + grain).min(items));
        }
        shared.complete(step, || {});
    }

    /// Whether the thread works without others, so that its steps need no order but its own.
    pub fn is_alone(&self) -> bool {
        self.shared.is_none()
    }

    /// One step whose items depend on one another: runs `work` on every item of `order`, each on one member and only
    /// after the items it waits for are done. An item sees all that those wrote, also with relaxed atomics, and all
    /// that they saw. Returns once all items are done.
    ///
    /// # Parameters
    /// - `marks`: the marks of the items, used by no other step at the same time.
    /// - `order`: every item once, equal on all members. The members take the items in this order.
    /// - `waits`: the items that an item waits for.
    /// - `work`: computes one item. It runs unrecorded.
    ///
    /// # Preconditions
    /// Each item stands in `order` after all items it waits for. `marks` has a mark for each item and was in no step that
    /// a member aborted. `work` takes no step itself.
    ///
    /// # Cost
    /// An atomic addition and a memory fence per item and a look at the mark of each item it waits for, no allocation. A
    /// member whose item is not ready waits, beyond some microseconds asleep. So neighbors in `order` should not depend on one another.
    ///
    /// # Examples
    /// ```
    /// use std::sync::atomic::{AtomicU64, Ordering};
    ///
    /// // Each item adds the two before it.
    /// let values: Vec<AtomicU64> = (0..10).map(|_| AtomicU64::new(1)).collect();
    /// let waits: Vec<Vec<u32>> = (0..10).map(|k: u32| (k.saturating_sub(2)..k).collect()).collect();
    /// let order: Vec<u32> = (0..10).collect();
    /// let marks = pm_trace::Marks::new(10);
    /// pm_trace::team(3, |member| {
    ///     member.ordered(&marks, &order, |k| &waits[k], |k| {
    ///         if k >= 2 {
    ///             let sum = values[k - 1].load(Ordering::Relaxed) + values[k - 2].load(Ordering::Relaxed);
    ///             values[k].store(sum, Ordering::Relaxed);
    ///         }
    ///     });
    /// });
    /// assert_eq!(values[9].load(Ordering::Relaxed), 55);
    /// ```
    pub fn ordered<'w>(&self, marks: &Marks, order: &[u32], waits: impl Fn(usize) -> &'w [u32], work: impl Fn(usize)) {
        assert_eq!(marks.len(), order.len(), "one mark per item");
        stop::check();
        let Some(shared) = self.shared else {
            return order.iter().for_each(|&item| work(item as usize));
        };
        let step = shared.step.load(Ordering::Relaxed);
        let pass = marks.passes.load(Ordering::Relaxed) + 1;
        // The items are taken in an order in which none waits for a later one, so the first that is not done can run.
        while let Some(&item) = order.get(shared.next.fetch_add(1, Ordering::Relaxed)) {
            let item = item as usize;
            for &earlier in waits(item) {
                shared.wait(|| marks.done[earlier as usize].load(Ordering::Acquire) == pass);
            }
            work(item);
            marks.done[item].store(pass, Ordering::Release);
            shared.wake();
        }
        shared.complete(step, || marks.passes.store(pass, Ordering::Relaxed));
    }

    /// One step with a single item: `work` runs on one member while the others wait.
    ///
    /// # Preconditions
    /// As for [`Self::each`].
    ///
    /// # Cost
    /// As for [`Self::each`].
    pub fn once(&self, work: impl Fn()) {
        self.each(1, 1, |_| work());
    }
}

/// Runs `program` on up to `participants` threads at the same time, the calling one among them, and returns the result
/// of the calling thread. An abort of a member ends the program of all others at their next step and is passed on to
/// the caller unchanged. Every step checks the stop token of the request ([`crate::Stop`]).
///
/// # Parameters
/// - `participants`: the most threads that are worth it.
/// - `program`: what every member runs. It works unrecorded ([`Trace::unrecorded`]).
///
/// # Returns
/// What `program` returned on the calling thread.
///
/// # Preconditions
/// `participants` ≥ 1. All members take the same steps in the same order ([`Member`]).
///
/// # Cost
/// A thread started per member beyond the first. No more members than there are processors free in the pool.
///
/// # Examples
/// ```
/// use std::sync::atomic::{AtomicU32, Ordering};
///
/// let values: Vec<AtomicU32> = (0..8).map(AtomicU32::new).collect();
/// let rounds = pm_trace::team(2, |member| {
///     for _ in 0..3 {
///         member.each(values.len(), 1, |range| {
///             values[range.start].fetch_add(1, Ordering::Relaxed);
///         });
///     }
///     3
/// });
/// assert_eq!((rounds, values[7].load(Ordering::Relaxed)), (3, 10));
/// ```
pub fn team<R>(participants: usize, program: impl Fn(&Member<'_>) -> R + Sync) -> R {
    assert!(participants >= 1, "work runs on at least one thread");
    let shared = Shared {
        members: AtomicUsize::new(0),
        next: AtomicUsize::new(0),
        arrived: AtomicUsize::new(0),
        step: AtomicUsize::new(0),
        aborted: AtomicBool::new(false),
        payload: Mutex::new(None),
        sleepers: AtomicUsize::new(0),
        bed: Mutex::new(()),
        alarm: Condvar::new(),
    };
    let mut result = None;
    pool::alongside(
        participants - 1,
        &|| {
            shared.run(|| {
                shared.wait(|| shared.members.load(Ordering::Acquire) != 0);
                program(&Member { shared: Some(&shared) });
            });
        },
        |helpers| {
            result = shared.run(|| {
                if helpers == 0 {
                    return program(&Member::alone());
                }
                shared.members.store(helpers + 1, Ordering::Release);
                shared.wake();
                program(&Member { shared: Some(&shared) })
            });
        },
    );
    if let Some(payload) = shared.payload.into_inner().unwrap_or_else(PoisonError::into_inner) {
        panic::resume_unwind(payload);
    }
    result.expect("a program without an abort returns")
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::AtomicU64;

    use super::*;
    use crate::{Stop, StopToken, Stopped};

    /// Prefix sums by doubling: every step reads all that the one before wrote.
    fn prefix_sums(participants: usize, grain: usize) -> Vec<u64> {
        let n = 1000;
        let new = || (0..n).map(|_| AtomicU64::new(0)).collect::<Vec<_>>();
        let (front, back) = (new(), new());
        team(participants, |member| {
            member.each(n, grain, |range| {
                for i in range {
                    front[i].store(i as u64, Ordering::Relaxed);
                }
            });
            let (mut from, mut to) = (&front, &back);
            let mut reach = 1;
            while reach < n {
                member.each(n, grain, |range| {
                    for i in range {
                        let earlier = if i < reach {
                            0
                        } else {
                            from[i - reach].load(Ordering::Relaxed)
                        };
                        to[i].store(from[i].load(Ordering::Relaxed) + earlier, Ordering::Relaxed);
                    }
                });
                (from, to) = (to, from);
                reach *= 2;
            }
            from.iter().map(|v| v.load(Ordering::Relaxed)).collect()
        })
    }

    #[test]
    fn every_step_sees_what_the_one_before_wrote_on_any_number_of_members() {
        let expected: Vec<u64> = (0..1000).map(|i| i * (i + 1) / 2).collect();
        for participants in [1, 2, 3, 8, 64] {
            for grain in [1, 7, 2000] {
                assert_eq!(prefix_sums(participants, grain), expected, "{participants} {grain}");
            }
        }
    }

    #[test]
    fn an_item_runs_once_and_a_single_one_on_one_member() {
        let (items, single) = (AtomicU64::new(0), AtomicU64::new(0));
        team(4, |member| {
            for _ in 0..100 {
                member.each(10, 3, |range| {
                    items.fetch_add(range.len() as u64, Ordering::Relaxed);
                });
                member.each(0, 1, |_| panic!("a step without items runs nothing"));
                member.once(|| {
                    single.fetch_add(1, Ordering::Relaxed);
                });
            }
        });
        assert_eq!((items.into_inner(), single.into_inner()), (1000, 100));
    }

    #[test]
    fn an_item_starts_after_all_it_waits_for_in_every_pass() {
        // A triangle of binomials: each item adds the two above it, in the order of the rows.
        let rows = 40;
        let index = |row: usize, k: usize| (row * (row + 1) / 2 + k) as u32;
        let mut waits = Vec::new();
        for row in 0..rows {
            for k in 0..=row {
                let above = [
                    (k > 0).then(|| index(row - 1, k - 1)),
                    (k < row).then(|| index(row - 1, k)),
                ];
                waits.push(above.into_iter().flatten().collect::<Vec<u32>>());
            }
        }
        let order: Vec<u32> = (0..waits.len() as u32).collect();
        for participants in [1, 2, 7, 32] {
            let values: Vec<AtomicU64> = waits.iter().map(|_| AtomicU64::new(0)).collect();
            let marks = Marks::new(waits.len());
            assert!(!marks.is_empty());
            team(participants, |member| {
                assert!(participants > 1 || member.is_alone());
                for pass in 1..=50 {
                    member.ordered(
                        &marks,
                        &order,
                        |k| &waits[k],
                        |k| {
                            let sum: u64 = waits[k]
                                .iter()
                                .map(|&j| values[j as usize].load(Ordering::Relaxed))
                                .sum();
                            values[k].store(if waits[k].is_empty() { pass } else { sum }, Ordering::Relaxed);
                        },
                    );
                    member.once(|| {
                        let last = values[values.len() - rows..].iter();
                        let sum: u64 = last.map(|v| v.load(Ordering::Relaxed)).sum();
                        assert_eq!(sum, pass << (rows - 1), "{participants}");
                    });
                }
            });
        }
    }

    #[test]
    fn an_abort_reaches_a_member_that_waits_for_the_aborted_item() {
        let marks = Marks::new(2);
        let abort = panic::catch_unwind(AssertUnwindSafe(|| {
            team(2, |member| {
                member.ordered(
                    &marks,
                    &[0, 1],
                    |k| if k == 0 { &[] } else { &[0] },
                    |k| {
                        assert_eq!(k, 0, "the second item never starts");
                        panic::resume_unwind(Box::new("the first item"));
                    },
                );
            });
        }));
        let payload = abort.expect_err("the abort is passed on");
        assert_eq!(payload.downcast_ref::<&str>(), Some(&"the first item"));
    }

    /// An item that takes much longer than a waiting member stays awake.
    fn long_item() {
        std::thread::sleep(std::time::Duration::from_millis(5));
    }

    #[test]
    fn members_that_sleep_wake_for_the_end_of_a_step_and_for_an_item() {
        let items = 6;
        let waits: Vec<Vec<u32>> = (0..items as u32).map(|k| (0..k).collect()).collect();
        let order: Vec<u32> = (0..items as u32).collect();
        let (marks, done) = (Marks::new(items), AtomicU64::new(0));
        team(4, |member| {
            for round in 1..=3 {
                member.once(|| {
                    long_item();
                    done.store(0, Ordering::Relaxed);
                });
                member.ordered(
                    &marks,
                    &order,
                    |k| &waits[k],
                    |k| {
                        long_item();
                        assert_eq!(done.fetch_add(1, Ordering::Relaxed), k as u64, "round {round}");
                    },
                );
                assert_eq!(done.load(Ordering::Relaxed), items as u64, "round {round}");
                member.each(0, 1, |_| {});
            }
        });
    }

    #[test]
    fn an_abort_wakes_the_members_that_sleep() {
        let abort = panic::catch_unwind(|| {
            team(4, |member| {
                member.once(|| {
                    long_item();
                    panic::resume_unwind(Box::new("the long item"));
                });
            });
        });
        let payload = abort.expect_err("the abort is passed on");
        assert_eq!(payload.downcast_ref::<&str>(), Some(&"the long item"));
    }

    #[test]
    fn an_abort_ends_all_members_and_reaches_the_caller_unchanged() {
        for participants in [1, 4] {
            let abort = panic::catch_unwind(|| {
                team(participants, |member| {
                    for step in 0..10 {
                        member.each(4, 1, |range| {
                            if step == 5 && range.start == 2 {
                                panic::resume_unwind(Box::new("the third item"));
                            }
                        });
                    }
                })
            });
            let payload = abort.expect_err("the abort is passed on");
            assert_eq!(payload.downcast_ref::<&str>(), Some(&"the third item"));
        }
    }

    #[test]
    fn a_stop_ends_a_team() {
        let token = StopToken::new();
        let outcome = Stop::run(&token, || {
            team(4, |member| {
                loop {
                    member.once(|| token.stop());
                }
            })
        });
        assert_eq!(outcome, Err::<(), _>(Stopped));
    }

    #[test]
    fn a_team_inside_an_item_of_a_phase_completes() {
        let sums = crate::map_parallel(&[1u64, 2, 3, 4], crate::threads(), |_, &factor| {
            prefix_sums(3, 16)[999] * factor
        });
        assert_eq!(sums, [499_500, 999_000, 1_498_500, 1_998_000]);
    }
}
