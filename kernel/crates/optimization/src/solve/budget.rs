//! Continuation in the allowable mass. Two equilibria at a common
//! allowance measure redistribution independently of the volume change.

use super::INTERVAL;
use crate::{Failure, level_set::SWEEP};
use pm_numerics::{
    Comparison, EQUILIBRIUM_RESIDUAL, MEASURE_ACCURACY, classify, larger_exact, ln, smaller_exact, sqrt,
};

/// Limit a change to one coefficient move spread over a settling interval.
/// The first decrease is half that size. Slow equilibration can halve it again.
const FAST: f64 = 1.0 / (SWEEP * INTERVAL) as f64;
const SLOW: f64 = FAST / INTERVAL as f64;
/// One hundred traversals of a free control's unit range guard against
/// repeated nonconvergence even on very light parts.
pub(super) const MAX_STEPS: usize = 100 * SWEEP;

/// Changes in the integrated field and in work, relative to the latest mass
/// and previous work respectively. The caller compares like load cases.
#[derive(Clone, Copy, Debug)]
pub(super) struct Change {
    pub(super) transfer: f64,
    pub(super) work: f64,
    pub(super) refined: bool,
}

impl Change {
    fn small(delta: f64, accuracy: f64) -> bool {
        match classify(delta.abs(), accuracy) {
            Comparison::Within => true,
            Comparison::Less | Comparison::Greater => false,
        }
    }

    /// During continuation allow larger changes than at the final level.
    /// Both must be smaller than the geometric mean of the final work
    /// accuracy and an order-one change.
    pub(super) fn ready(self) -> bool {
        let accuracy = sqrt(sqrt(EQUILIBRIUM_RESIDUAL));
        Self::small(self.work, accuracy) && Self::small(self.transfer, accuracy)
    }

    /// Resolve stiffness to the accuracy of one relaxed equilibrium.
    /// Bound the transfer over a complete sweep of the free controls.
    pub(super) fn settled(self) -> bool {
        let accuracy = sqrt(EQUILIBRIUM_RESIDUAL);
        !self.refined && Self::small(self.work, accuracy) && Self::small(self.transfer, accuracy * SWEEP as f64)
    }
}

/// A decreasing sequence bounded below by the requested mass. Every
/// reduction uses the measured speed on the previous plateau.
#[derive(Clone, Debug)]
pub(super) struct Budget {
    pub(super) mass: f64,
    target: f64,
    rate: f64,
    count: usize,
    held: usize,
    /// The preceding equal-mass change met both continuation criteria.
    stable: bool,
}

impl Budget {
    pub(super) fn new(mass: f64, target: f64) -> Self {
        Self {
            mass,
            target,
            rate: 0.5 * FAST,
            count: 0,
            held: 0,
            stable: false,
        }
    }

    pub(super) fn active(&self) -> bool {
        match classify(self.mass - self.target, MEASURE_ACCURACY * self.target) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        }
    }

    /// End continuation at the current allowance when a mechanical
    /// constraint becomes active. Sharp candidates will bracket the limit.
    pub(super) fn hold(&mut self) {
        self.target = self.mass;
    }

    /// At the start of a new plateau, compare the remaining reduction
    /// with one control sweep of drops at the present absolute rate.
    pub(super) fn within_sweep(&self) -> bool {
        let span = self.rate * SWEEP as f64 * self.mass;
        self.count != 0
            && self.held == 0
            && match classify(self.mass - self.target - span, MEASURE_ACCURACY * self.mass) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            }
    }

    /// Forecast two solves per remaining mass level at the current rate.
    pub(super) fn estimate(&self) -> usize {
        if !self.active() {
            return 0;
        }
        let levels = (ln(self.target / self.mass) / ln(1.0 - self.rate)).ceil() as usize;
        (2 * levels).min(MAX_STEPS - self.count)
    }

    /// The initial solid has no space for an exchange. After the first drop
    /// always take another step at equal allowance before testing progress.
    pub(super) fn advance(&mut self, change: Option<Change>) -> Result<(), Failure> {
        if self.count >= MAX_STEPS {
            return Err(Failure::Convergence);
        }
        self.count += 1;
        if let Some(change) = change {
            self.held += 1;
            // Newly released nodes can change compliance at unchanged
            // density. Require a second small change on a growing space.
            let previous = self.stable;
            self.stable = self.held > 1 && change.ready();
            if !self.stable || (change.refined && !previous) {
                return Ok(());
            }
            let rate = self.rate * sqrt(3.0 / self.held as f64);
            self.rate = smaller_exact(
                FAST,
                larger_exact(SLOW, rate, "minimum reduction at equilibrium"),
                "maximum mass reduction after a fast equilibrium",
            );
        }
        self.stable = false;
        self.mass = larger_exact(
            self.target,
            self.mass * (1.0 - self.rate),
            "last drop stops at the requested limit",
        );
        self.held = 0;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn refinement_waits_for_a_new_plateau_within_a_sweep_at_the_measured_rate() {
        let mut budget = Budget::new(1.0, 0.81);
        let quiet = Some(Change {
            transfer: 0.0,
            work: 0.0,
            refined: false,
        });
        assert!(!budget.within_sweep());
        budget.advance(None).unwrap();
        assert!(!budget.within_sweep());
        budget.advance(quiet).unwrap();
        assert!(!budget.within_sweep());
        budget.advance(quiet).unwrap();
        assert!(budget.within_sweep());
        budget.advance(quiet).unwrap();
        assert!(!budget.within_sweep());
        // Several large exchanges slow the next decrease enough to
        // put the target beyond a sweep despite reducing the mass.
        for _ in 0..SWEEP {
            budget
                .advance(Some(Change {
                    work: 0.0,
                    transfer: 0.1,
                    refined: false,
                }))
                .unwrap();
        }
        budget.advance(quiet).unwrap();
        assert!(!budget.within_sweep());
    }

    #[test]
    fn one_load_path_can_delay_the_next_decrease_even_at_constant_mass_and_work() {
        let mut b = Budget::new(1.0, 0.12);
        b.advance(None).unwrap();
        let first = b.mass;
        assert!((0.95..1.0).contains(&first));
        let quiet = Change {
            work: 0.0,
            transfer: 0.0,
            refined: false,
        };
        b.advance(Some(quiet)).unwrap();
        for change in [Change { transfer: 0.1, ..quiet }, Change { work: -0.1, ..quiet }] {
            b.advance(Some(change)).unwrap();
        }
        assert_eq!(b.mass, first);
        let mut quick = Budget::new(1.0, 0.12);
        quick.advance(None).unwrap();
        quick.advance(Some(quiet)).unwrap();
        quick.advance(Some(quiet)).unwrap();
        b.advance(Some(quiet)).unwrap();
        assert!(b.mass > quick.mass && b.mass < first);
        while b.active() {
            let previous = b.mass;
            b.advance(Some(quiet)).unwrap();
            assert!(b.mass >= previous * (1.0 - FAST) && b.mass <= previous);
        }
        assert_eq!(b.mass, 0.12);
    }

    #[test]
    fn expanding_the_local_basis_requires_two_quiet_changes_and_cannot_settle_the_final_field() {
        let mut b = Budget::new(1.0, 0.12);
        b.advance(None).unwrap();
        let mass = b.mass;
        let change = Change {
            transfer: 0.0,
            work: 0.0,
            refined: true,
        };
        assert!(!change.settled());
        b.advance(Some(change)).unwrap();
        b.advance(Some(change)).unwrap();
        assert_eq!(b.mass, mass);
        b.advance(Some(change)).unwrap();
        assert!(b.mass < mass);
    }

    #[test]
    fn a_moving_boundary_never_counts_as_convergence() {
        let mut b = Budget::new(1.0, 0.12);
        b.advance(None).unwrap();
        let movement = Some(Change {
            transfer: 0.2,
            refined: false,
            work: 0.0,
        });
        for _ in 1..MAX_STEPS {
            b.advance(movement).unwrap();
        }
        assert_eq!(b.advance(movement), Err(Failure::Convergence));
        assert!(b.active());
    }
}
