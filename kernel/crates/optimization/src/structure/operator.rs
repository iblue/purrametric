//! The constrained elastic operator and its independently verified solution.
//! The rows and columns belonging to a fixed node vanish in the free subspace.

use super::packing::Packing;
use super::{Cell, Failure, Grid, MAX_ROUNDS, multigrid::Cycle, sweep::Sections};
use crate::element::Stiffness;
use crate::positive;
use pm_numerics::{Comparison, ConjugateGradient, EQUILIBRIUM_RESIDUAL, compare_with_tolerance, sqrt};

/// All cell references are into this matrix table. The assembled loads
/// vanish at fixed nodes and at nodes without any active cell.
pub(super) struct Operator<'a> {
    pub(super) grid: &'a Grid,
    /// Original plane numbers when the displacement space selects only some of them.
    pub(super) lines: Option<&'a [Vec<usize>; 3]>,
    pub(super) cells: &'a [Cell],
    pub(super) matrices: &'a [&'a Stiffness],
    pub(super) load: &'a [f64],
    pub(super) fixed: &'a [usize],
}

/// Verified displacement components and work on the chosen analysis space.
pub(super) struct Equilibrium {
    pub(super) motion: Vec<f64>,
    pub(super) rounds: usize,
    pub(super) compliance: f64,
}

impl Operator<'_> {
    /// Matrix product on the free subspace. Empty cells contribute no
    /// stiffness and the product allocates no storage.
    pub(super) fn apply(&self, x: &[f64], out: &mut [f64]) {
        out.fill(0.0);
        for cell in self.cells {
            let force = self.matrices[cell.template].product(&cell.gather(x));
            cell.scatter(&force, out);
        }
        for &node in self.fixed {
            out[3 * node..3 * node + 3].fill(0.0);
        }
    }

    /// The multigrid hierarchy is built from the same weighted local
    /// matrices as the full residual, with zero interpolation at fixtures.
    pub(super) fn solve(&self) -> Result<Equilibrium, Failure> {
        self.iterate(&[], EQUILIBRIUM_RESIDUAL)
    }

    /// Resolve a borderline measurement from the previous converged
    /// displacement. Match the relative accuracy of a solid measurement.
    pub(super) fn refine(&self, previous: &[f64]) -> Result<Equilibrium, Failure> {
        self.iterate(previous, pm_numerics::MEASURE_ACCURACY)
    }

    /// The energy error of the displacement solve is quadratic in the
    /// residual. During a density update resolve the residual to the square
    /// root of the tolerance of the independent final solve.
    pub(super) fn search(&self, previous: &[f64]) -> Result<Equilibrium, Failure> {
        self.iterate(previous, sqrt(EQUILIBRIUM_RESIDUAL))
    }

    fn iterate(&self, previous: &[f64], relative: f64) -> Result<Equilibrium, Failure> {
        let solution = match Packing::new(self.grid, self.cells) {
            Some(packed) => packed.solve(self, previous, relative)?,
            None => self.conjugate(previous, relative, Sections::natural(self.grid))?,
        };
        let compliance = self.check(&solution.x, &mut vec![0.0; self.load.len()], relative)?;
        Ok(Equilibrium {
            motion: solution.x,
            rounds: solution.rounds,
            compliance,
        })
    }

    /// Conjugate-gradient iteration on the supplied displacement ordering.
    ///
    /// # Preconditions
    /// Sections refer to the current numbering. The full grid still
    /// identifies elements and the physical planes used by the hierarchy.
    ///
    /// # Errors
    /// Returns `Failure::Equilibrium` on breakdown or unmet tolerance.
    pub(super) fn conjugate(
        &self,
        previous: &[f64],
        relative: f64,
        sections: Sections<'_>,
    ) -> Result<pm_numerics::CgSolution, Failure> {
        let mut fixed = vec![false; self.load.len() / 3];
        for &i in self.fixed {
            fixed[i] = true;
        }
        let mut cycle = Cycle::new(self.grid, self.cells, self.matrices, &fixed, self.lines, sections);
        let matrix = match &cycle {
            Cycle::Smooth(s, _) => Some(s.matrix.clone()),
            _ => None,
        };
        Self::iterate_with(
            self.load,
            previous,
            relative,
            |x, out| {
                if let Some(matrix) = &matrix {
                    matrix.product(x, out, self.fixed);
                } else {
                    self.apply(x, out);
                }
            },
            |r, z| cycle.apply(r, z),
        )
    }

    /// Apply preconditioned CG on a displacement space with a symmetric
    /// stiffness and a positive definite preconditioner on the free rows.
    /// A warm start uses the same load-relative target as a cold solve.
    pub(super) fn iterate_with(
        load: &[f64],
        previous: &[f64],
        relative: f64,
        mut apply: impl FnMut(&[f64], &mut [f64]),
        inverse: impl FnMut(&[f64], &mut [f64]),
    ) -> Result<pm_numerics::CgSolution, Failure> {
        let mut work = vec![0.0; load.len()];
        let has_start = previous.len() == load.len();
        let tolerance = if has_start {
            apply(previous, &mut work);
            let mut norm = 0.0;
            let mut error = 0.0;
            for (&b, &v) in load.iter().zip(&work) {
                norm += b * b;
                error += (b - v) * (b - v);
            }
            if positive(error) {
                relative * sqrt(norm / error)
            } else {
                relative
            }
        } else {
            relative
        };
        let solution = ConjugateGradient::solve_with(
            apply,
            load,
            if has_start { previous } else { &work },
            tolerance,
            inverse,
            MAX_ROUNDS,
        )
        .map_err(|_| Failure::Equilibrium)?;
        if !solution.settled {
            return Err(Failure::Equilibrium);
        }
        Ok(solution)
    }

    /// The applied work is positive and the true residual must be at most
    /// twice the iterative tolerance in the norm of the load vector.
    pub(super) fn verify(&self, u: &[f64], applied: &mut [f64]) -> Result<f64, Failure> {
        self.check(u, applied, EQUILIBRIUM_RESIDUAL)
    }

    fn check(&self, u: &[f64], applied: &mut [f64], relative: f64) -> Result<f64, Failure> {
        self.apply(u, applied);
        Self::work(self.load, u, applied, relative)
    }

    /// Check the true residual against the applied load and return the
    /// compliance. The supplied reaction omits fixture rows.
    pub(super) fn work(loads: &[f64], u: &[f64], applied: &[f64], relative: f64) -> Result<f64, Failure> {
        let mut residual = 0.0;
        let mut load = 0.0;
        let mut compliance = 0.0;
        for ((&f, &reaction), &d) in loads.iter().zip(applied.iter()).zip(u) {
            residual += (f - reaction) * (f - reaction);
            load += f * f;
            compliance += f * d;
        }
        if !positive(compliance) || !residual.is_finite() {
            return Err(Failure::Equilibrium);
        }
        let tolerance = 2.0 * relative * sqrt(load);
        match compare_with_tolerance(sqrt(residual), 0.0, tolerance) {
            Comparison::Within => Ok(compliance),
            Comparison::Less | Comparison::Greater => Err(Failure::Equilibrium),
        }
    }
}
