//! Work budget for the two continuations. Compliance stabilizes on the coarse
//! layout before the projection sharpens and finer meshes follow the interface.
//!
//! The budget is given in seconds of a reference processor. The time used is computed from
//! the leaves and solver rounds of each step and never read from a clock, so the same study
//! takes the same steps on the same meshes on every machine and under any load.

use std::cmp::Ordering;

use pm_numerics::{
    Comparison, EQUILIBRIUM_RESIDUAL, MEASURE_ACCURACY, TENTH, clamp_exact, compare_exact, compare_with_tolerance,
    larger_exact, pow, smaller_exact, sqrt,
};

/// At most two fifths of the density budget is dedicated to finding load paths.
const LAYOUT: f64 = 0.4;
/// Reach cubic stiffness within the first three fifths of the layout period.
const PENALTY_RAMP: f64 = 0.6 * LAYOUT;
/// The final exponent penalizes intermediate densities cubically.
const PENALTY: f64 = 3.0;
/// Cover the full four doublings in the first 62% of sharpening time.
const PROJECTION_RAMP: f64 = 0.62;
const DOUBLINGS: usize = 4;
pub(super) const SHARP: f64 = (1 << DOUBLINGS) as f64;
/// Each ramp takes at least twenty-four updates, twelve per unit of exponent
/// and six per doubling of the projection slope.
const RAMP_STEPS: usize = 24;
/// One update can change a design variable by a fifth. Beyond a slope of
/// six, reduce this to twelve percent as a single step can change phase.
const MOVE: f64 = 0.2;
const SHARP_MOVE: f64 = 0.12;
const SHORTEN_AT: f64 = 6.0;
/// During the last doubling the force error is reduced by a factor of 10
/// relative to layout. The intermediate stage uses the search residual.
const TIGHTEN_AT: f64 = SHARP / 2.0;
const LAYOUT_FACTOR: f64 = 3.0;
/// Six successive work changes smaller than four parts in a thousand
/// permit an early transition to the sharp phase.
const SETTLED: usize = 6;
const WORK_FACTOR: f64 = 4.0;
/// Reference seconds per leaf for the assembly, the filters, the projection and the design
/// update of one step, on a single thread of a desktop processor.
const LEAF_COST: f64 = 3.0e-6;
/// Reference seconds per leaf for one conjugate gradient round with its V-cycle.
const ROUND_COST: f64 = 4.1e-7;
/// Reference seconds per step for its preview, the transfer to the viewer and the drawing. On a
/// small mesh they take as long as the step itself.
const STEP_COST: f64 = 0.03;
/// Reference seconds per leaf of the new mesh for its tree, interpolation and hierarchy.
const REFIT_COST: f64 = 3.0e-6;
/// Rounds of a typical step, for the forecast before the first equilibrium.
const TYPICAL_ROUNDS: f64 = 22.0;
/// Forecast of about twelve microseconds per leaf until the rounds of a step are known.
/// Use two fifths of each new step to follow changing costs.
const INITIAL_COST: f64 = LEAF_COST + TYPICAL_ROUNDS * ROUND_COST;
const UPDATE_WEIGHT: f64 = 0.4;
/// Reserve one fifth of the latest step cost for work fluctuations.
const RESERVE: f64 = 1.2;
/// Refit the mesh every ten coarse or seven sharp steps. Keep the final tenth
/// of the budget on a fixed mesh to avoid spending it on a single transfer.
const COARSE_INTERVAL: usize = 10;
const FINE_INTERVAL: usize = 7;
const LAST_ADAPT: f64 = 0.9;
/// At a coarse refit spread the layout time over the full exponent ramp
/// and one validation step. Near the transition reserve 2% of total time.
const COARSE_FORECAST: f64 = (RAMP_STEPS + 1) as f64;
/// The supports of a print and the ties of a section let a load path move by about one cell
/// per step. Its run takes at least five ramps of steps, even beyond the requested time, and
/// the mesh of its layout leaves room for as many.
const TIED_STEPS: usize = 5 * RAMP_STEPS;
const TIED_FORECAST: f64 = (TIED_STEPS + 1) as f64;
/// The remaining steps of a prolonged run cost up to three times the present one, because
/// the border of the sharp phase needs about three times the leaves of the layout.
const TIED_GROWTH: f64 = 3.0;
const MIN_SHARE: f64 = 0.02;
/// Allow thirty-four steps at the start of sharpening and at least twelve
/// after a late transfer so the field can adjust to the new mesh.
pub(super) const FINE_FORECAST: f64 = 34.0;
pub(super) const MIN_FORECAST: f64 = 12.0;
/// At most two million leaves, about four gigabytes for the matrices of all levels.
/// Even at a high cost per leaf permit a little growth from the initial four thousand.
const CAP: usize = 2_000_000;
const MIN_CAP: usize = 4_500;
/// The layout has at least one subdivision beyond the initial level and another one if its
/// share of the time suffices. Its density is still blurred, so that finer leaves would
/// fill whole regions instead of a thin border.
pub(super) const LAYOUT_LEVEL: usize = 3;

/// One step's mechanical and material parameters. The time fraction is
/// sampled before the equilibrium solve and also controls the next refit.
#[derive(Clone, Copy)]
pub(super) struct Step {
    pub(super) p: f64,
    pub(super) beta: f64,
    pub(super) residual: f64,
    pub(super) movement: f64,
    fraction: f64,
}

/// Upper bounds for the next tree. Balance can require extra leaves.
#[derive(Debug)]
pub(super) struct Budget {
    /// Deepest admissible level in the current phase, `usize::MAX` for no bound.
    pub(super) level: usize,
    pub(super) leaves: f64,
    /// Whether the projection separates solid and void, so that the border is thin.
    pub(super) sharp: bool,
    /// Whether the border has one size of leaves throughout. Design variables on the leaves
    /// need that. Variables on lattice cells do not, and the most important leaves split first.
    pub(super) even: bool,
}

/// The beginning of the second phase in both clocks of the continuation.
#[derive(Clone, Copy, Debug)]
struct Start {
    at: f64,
    step: usize,
}

/// Time is the reference time of the steps and refits since the first equilibrium. Work
/// changes are counted only at the full exponent, with a new rate after each refit.
#[derive(Clone, Debug)]
pub(super) struct Schedule {
    /// The time asked for and the time that the minimum number of steps needs beyond it.
    requested: f64,
    seconds: f64,
    /// Elapsed part of the time, which never falls when the run gets longer.
    fraction: f64,
    /// Whether every leaf is a design variable, as in a free volume.
    free: bool,
    /// Reference time used so far.
    elapsed: f64,
    steps: usize,
    sharp: Option<Start>,
    last_adapt: usize,
    settled: usize,
    work: f64,
    rate: f64,
}

impl Schedule {
    /// Forecast of the leaves that a mesh of the sharp phase can have in a run of the given length.
    pub(super) fn capacity(seconds: f64) -> f64 {
        smaller_exact(
            CAP as f64,
            (1.0 - LAYOUT) * seconds / (FINE_FORECAST * INITIAL_COST),
            "leaf count within the mesh budget",
        )
    }

    /// Start a run of the given length in reference seconds. In a free volume every leaf of the
    /// mesh is a design variable.
    pub(super) fn new(seconds: f64, free: bool) -> Self {
        Self {
            requested: seconds,
            seconds,
            fraction: 0.0,
            free,
            elapsed: 0.0,
            steps: 0,
            sharp: None,
            last_adapt: 0,
            settled: 0,
            work: 0.0,
            rate: INITIAL_COST,
        }
    }

    /// The slower of the time and iteration ramps sets each continuation.
    pub(super) fn begin(&mut self) -> Step {
        let fraction = clamp_exact(
            self.elapsed / self.seconds,
            self.fraction,
            1.0,
            "elapsed fraction of the budget",
        );
        self.fraction = fraction;
        let residual = sqrt(EQUILIBRIUM_RESIDUAL);
        let Some(sharp) = self.sharp else {
            let time = smaller_exact(fraction / PENALTY_RAMP, 1.0, "completed exponent fraction");
            let progress = smaller_exact(time, self.steps as f64 / RAMP_STEPS as f64, "slower exponent ramp");
            return Step {
                p: 1.0 + (PENALTY - 1.0) * progress,
                beta: 1.0,
                residual: LAYOUT_FACTOR * residual,
                movement: MOVE,
                fraction,
            };
        };
        let time = (fraction - sharp.at) / (PROJECTION_RAMP * (1.0 - sharp.at));
        let steps = (self.steps - sharp.step) as f64 / RAMP_STEPS as f64;
        let progress = clamp_exact(
            smaller_exact(time, steps, "slower projection ramp"),
            0.0,
            1.0,
            "projection fraction",
        );
        let beta = pow(2.0, DOUBLINGS as f64 * progress);
        let past = |level| compare_exact(beta, level, "scheduled projection slope") == Ordering::Greater;
        Step {
            p: PENALTY,
            beta,
            residual: if past(TIGHTEN_AT) {
                LAYOUT_FACTOR * residual / TENTH
            } else {
                residual
            },
            movement: if past(SHORTEN_AT) { SHARP_MOVE } else { MOVE },
            fraction,
        }
    }

    /// Reference time used by the steps and refits so far.
    pub(super) fn elapsed(&self) -> f64 {
        self.elapsed
    }

    /// Account for a new mesh with the given number of leaves.
    pub(super) fn refit(&mut self, leaves: usize) {
        self.elapsed += REFIT_COST * leaves as f64;
    }

    /// Complete one step of the given compliance and solver rounds and estimate how many
    /// more fit, with zero signalling that the last design update should be projected for
    /// cage construction.
    pub(super) fn finish(&mut self, step: Step, work: f64, leaves: usize, rounds: usize) -> (usize, Option<Budget>) {
        let cost = LEAF_COST + ROUND_COST * rounds as f64;
        let dt = cost * leaves as f64;
        self.elapsed += dt + STEP_COST;
        self.rate = if self.steps != 0 && self.steps == self.last_adapt {
            cost
        } else {
            (1.0 - UPDATE_WEIGHT) * self.rate + UPDATE_WEIGHT * cost
        };
        self.steps += 1;
        if self.sharp.is_none() && compare_exact(step.p, PENALTY, "end of exponent ramp") == Ordering::Equal {
            let bound = WORK_FACTOR * sqrt(EQUILIBRIUM_RESIDUAL) * work;
            let tolerance = MEASURE_ACCURACY * work;
            self.settled = match compare_with_tolerance((self.work - work).abs(), bound, tolerance) {
                Comparison::Less => self.settled + 1,
                Comparison::Within | Comparison::Greater => 0,
            };
        }
        self.work = work;
        let elapsed = self.elapsed;
        let per_step = self.rate * leaves as f64 + STEP_COST;
        let missing = if self.free {
            0
        } else {
            TIED_STEPS.saturating_sub(self.steps)
        };
        self.seconds = larger_exact(
            self.requested,
            elapsed + TIED_GROWTH * missing as f64 * per_step,
            "time of the run",
        );
        let left = self.seconds - elapsed;
        let expired = compare_exact(left, RESERVE * (dt + STEP_COST), "remaining budget for a complete step")
            == Ordering::Less
            || !super::positive(left);
        if expired && missing == 0 {
            return (0, None);
        }
        let u = step.fraction;
        if self.sharp.is_none()
            && (compare_exact(u, LAYOUT, "scheduled end of coarse phase") != Ordering::Less || self.settled >= SETTLED)
        {
            self.sharp = Some(Start {
                at: smaller_exact(elapsed / self.seconds, LAST_ADAPT, "start within the time of the run"),
                step: self.steps,
            });
        }
        let interval = if self.sharp.is_some() {
            FINE_INTERVAL
        } else {
            COARSE_INTERVAL
        };
        let adapt = self.steps - self.last_adapt >= interval
            && compare_exact(u, LAST_ADAPT, "time reserved for the last mesh") == Ordering::Less;
        let budget = adapt.then(|| {
            self.last_adapt = self.steps;
            self.budget(step, left)
        });
        let forecast = if super::positive(per_step) {
            (left / per_step).ceil() as usize
        } else {
            interval
        };
        (forecast.max(1), budget)
    }

    /// Match the next mesh to the reference time per leaf on this one.
    fn budget(&self, step: Step, left: f64) -> Budget {
        let seconds = if let Some(sharp) = self.sharp {
            let fraction = 1.0 - (step.fraction - sharp.at) / (1.0 - sharp.at);
            left / larger_exact(MIN_FORECAST, FINE_FORECAST * fraction, "minimum sharp iterations")
        } else {
            let forecast = if self.free { COARSE_FORECAST } else { TIED_FORECAST };
            larger_exact(MIN_SHARE, LAYOUT - step.fraction, "minimum coarse time") * self.seconds / forecast
        };
        let room = smaller_exact(
            CAP as f64,
            (seconds - STEP_COST) / self.rate,
            "leaf count within the mesh budget",
        );
        let level = if self.sharp.is_none() {
            LAYOUT_LEVEL + 1
        } else {
            usize::MAX
        };
        Budget {
            level,
            leaves: larger_exact(MIN_CAP as f64, room, "minimum mesh capacity"),
            sharp: self.sharp.is_some(),
            even: self.free,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_iteration_and_time_ramps_each_bound_the_exponent() {
        let mut schedule = Schedule::new(100.0, true);
        let first = schedule.begin();
        assert_eq!((first.p, first.beta, first.movement), (1.0, 1.0, 0.2));
        let at = |schedule: &mut Schedule, elapsed: f64| {
            schedule.elapsed = elapsed;
            schedule.begin()
        };
        schedule.steps = 12;
        assert_eq!(at(&mut schedule, 6.0).p, 1.5);
        assert_eq!(at(&mut schedule, 24.0).p, 2.0);
        schedule.steps = 24;
        let coarse = at(&mut schedule, 40.0);
        assert_eq!(coarse.p, 3.0);
        let (_, budget) = schedule.finish(coarse, 1.0, 4096, TYPICAL_ROUNDS as usize);
        assert_eq!(budget.unwrap().level, usize::MAX);
        assert_eq!(schedule.begin().beta, 1.0);
        schedule.steps += 12;
        assert_eq!(at(&mut schedule, 90.0).beta, 4.0);
        schedule.steps += 12;
        let sharp = at(&mut schedule, 90.0);
        assert_eq!(sharp.beta, 16.0);
        assert_eq!(sharp.movement, 0.12);
        assert!((sharp.residual - 0.0003).abs() < 1e-15);
        // A step of six seconds leaves less than its own time and the reserve.
        let leaves = (6.0 / INITIAL_COST) as usize;
        assert!(matches!(
            schedule.finish(sharp, 1.0, leaves, TYPICAL_ROUNDS as usize),
            (0, None)
        ));
    }

    #[test]
    fn six_quiet_full_penalty_steps_start_sharpening_early() {
        let mut schedule = Schedule::new(100.0, true);
        for i in 0..31 {
            schedule.elapsed = f64::from(i);
            let step = schedule.begin();
            let (left, adapt) = schedule.finish(step, 10.0, 4096, TYPICAL_ROUNDS as usize);
            assert!(left > 0);
            assert_eq!(schedule.sharp.is_some(), i >= 29);
            assert_eq!(adapt.is_some(), (i + 1) % 10 == 0);
            assert!(adapt.is_none_or(|budget| budget.level == if i >= 29 { usize::MAX } else { 4 }));
        }
    }

    #[test]
    fn the_last_tenth_of_the_budget_allows_no_more_refinement() {
        let mut schedule = Schedule::new(100.0, true);
        schedule.steps = 9;
        schedule.elapsed = 90.0;
        let phase = schedule.begin();
        let (remaining, adapt) = schedule.finish(phase, 1.0, 4096, TYPICAL_ROUNDS as usize);
        assert!(adapt.is_none() && remaining > 0);
    }

    #[test]
    fn a_constrained_layout_has_room_for_more_steps_on_fewer_leaves() {
        let [free, tied] = [true, false].map(|free| {
            let mut schedule = Schedule::new(100.0, free);
            let step = schedule.begin();
            schedule.budget(step, 100.0)
        });
        assert!(free.even && !tied.even);
        let period = |budget: &Budget, steps: f64| (budget.leaves * INITIAL_COST + STEP_COST) * steps;
        assert!((period(&free, COARSE_FORECAST) - period(&tied, TIED_FORECAST)).abs() < 1e-9);
    }

    #[test]
    fn a_constrained_run_takes_its_minimum_of_steps_beyond_the_time() {
        for (free, steps) in [(true, 1), (false, TIED_STEPS)] {
            let mut schedule = Schedule::new(1.0, free);
            let leaves = (1.0 / INITIAL_COST) as usize;
            let mut count = 0;
            let last = loop {
                let step = schedule.begin();
                count += 1;
                if schedule.finish(step, count as f64, leaves, TYPICAL_ROUNDS as usize).0 == 0 {
                    break step.beta;
                }
            };
            assert_eq!(count, steps);
            assert_eq!(last, if free { 1.0 } else { SHARP });
        }
    }

    #[test]
    fn the_time_of_a_run_grows_with_its_leaves_rounds_and_refits() {
        let mut schedule = Schedule::new(100.0, true);
        let step = schedule.begin();
        schedule.finish(step, 1.0, 1_000_000, 10);
        assert!((schedule.elapsed() - 7.13).abs() < 1e-9);
        schedule.refit(200_000);
        assert!((schedule.elapsed() - 7.73).abs() < 1e-9);
        assert!(
            (schedule.begin().p - (1.0 + 2.0 / 24.0)).abs() < 1e-12,
            "one of the ramp's steps"
        );
    }
}
