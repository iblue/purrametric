//! Least squares under linear inequalities: min ½ ‖A x − b‖² subject to g_j · x + h_j ≥ 0, a convex quadratic program, for
//! an operator A that is given as a function.
//!
//! **The method.** The method of multipliers (augmented Lagrangian). For multipliers λ ≥ 0 and the weight ρ of the penalty
//! it minimizes the objective ½ ‖A x − b‖² + Σ_j (max (0, λ_j − ρ c_j)² − λ_j²) / (2 ρ), with c_j = g_j · x + h_j; that
//! objective is convex, piecewise quadratic and continuously differentiable, so Newton's method with the generalized second
//! derivative Aᵀ A + ρ Σ_active g_j g_jᵀ ends after the few steps in which the set of active constraints settles; each
//! step is a linear system solved by the method of conjugate gradients ([`ConjugateGradient`]), the line search of Armijo
//! guards the steps. The multipliers are then replaced by max (0, λ_j − ρ c_j), until every constraint holds within the
//! slack and no multiplier changes by more than the slack. For a convex program with a point that satisfies the
//! constraints the multipliers converge to those of the minimum, linearly, whatever the weight; a larger weight needs
//! fewer rounds and makes each system worse conditioned.
//!
//! **What it returns where nothing is active.** With every constraint satisfied at the minimum of the least squares
//! alone the multipliers stay 0 and the result is that minimum: the solve started at it takes no step.

use crate::conjugate::ConjugateGradient;
use crate::linalg::max_abs;
use crate::math::sqrt;

/// The weight ρ of the penalty of the method of multipliers. The residual and the constraints are taken to be of the same
/// unit (lengths of a model). It changes how fast the method settles, not what it settles at: a smaller weight needs more
/// rounds of multipliers (below 30 some programs of the kernel do not settle within the rounds allowed), a larger one makes
/// each linear system worse conditioned (the cost grows beyond 100 and more than tenfold at 1000); 50 is the balance.
const PENALTY: f64 = 50.0;

/// The most rounds of multipliers.
const ROUNDS_MAX: usize = 100;

/// The most Newton steps in a round.
const STEPS_MAX: usize = 50;

/// The factor by which a step is shortened while it does not lower the objective enough: a half.
const SHRINK: f64 = 0.5;

/// The most times a step is shortened: a step of 2⁻⁴⁰ of the full one moves nothing a position can show.
const SHRINKS_MAX: usize = 40;

/// The share of the decrease promised by the slope that a step must reach (the condition of Armijo): a ten-thousandth, the
/// usual weak requirement that only keeps the iterates from rising.
const SUFFICIENT_DECREASE: f64 = 1e-4;

/// A linear inequality: the value Σ coefficient · x_index + offset is at least 0.
///
/// Invariant: the indices are below the number of unknowns of the program it is used in; each at most once. Kept by the
/// caller.
#[derive(Clone, Debug, PartialEq)]
pub struct LinearInequality {
    /// The unknowns the inequality involves, with their coefficients.
    pub terms: Vec<(usize, f64)>,
    /// The part of the value that does not depend on the unknowns.
    pub offset: f64,
}

impl LinearInequality {
    /// The value of the inequality at `x`: at least 0 where it holds.
    pub fn value(&self, x: &[f64]) -> f64 {
        self.terms.iter().map(|&(i, c)| c * x[i]).sum::<f64>() + self.offset
    }
}

/// The result of [`ConstrainedLeastSquares::solve`].
///
/// Invariant: `x` has the length of the start.
#[derive(Clone, Debug, PartialEq)]
pub struct ConstrainedSolution {
    /// The last iterate: the minimum where `settled`.
    pub x: Vec<f64>,
    /// Whether every inequality holds within the slack and no multiplier changes by more than the slack.
    pub settled: bool,
    /// The number of rounds of multipliers taken: 0 where the start met the inequalities and is the minimum of the least
    /// squares.
    pub rounds: usize,
}

/// How exactly [`ConstrainedLeastSquares::solve`] works.
///
/// Invariant: both are finite and above 0. Kept by the caller.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConstrainedAccuracy {
    /// How far an inequality may be violated, and how far a multiplier may be from settled, at the end, in the unit of the
    /// residual.
    pub slack: f64,
    /// The fall of the residual of each linear system of the method of conjugate gradients, relative to its start.
    pub relative_tolerance: f64,
}

/// Least squares under linear inequalities ([`ConstrainedLeastSquares::solve`]).
#[derive(Clone, Copy, Debug)]
pub struct ConstrainedLeastSquares;

struct Program<'a, A, T> {
    apply: A,
    apply_transposed: T,
    target: &'a [f64],
    constraints: &'a [LinearInequality],
    normal_diagonal: &'a [f64],
}

/// max (0, multiplier − PENALTY · value): the multiplier of a constraint after a round.
fn updated(multiplier: f64, value: f64) -> f64 {
    let after = multiplier - PENALTY * value;
    if after > 0.0 { after } else { 0.0 }
}

impl<A, T> Program<'_, A, T>
where
    A: FnMut(&[f64], &mut [f64]),
    T: FnMut(&[f64], &mut [f64]),
{
    /// The residual A x − b.
    fn residual(&mut self, x: &[f64]) -> Vec<f64> {
        let mut out = vec![0.0; self.target.len()];
        (self.apply)(x, &mut out);
        for (o, b) in out.iter_mut().zip(self.target) {
            *o -= b;
        }
        out
    }

    /// The objective for the multipliers `lambda`.
    fn objective(&mut self, x: &[f64], lambda: &[f64]) -> f64 {
        let residual = self.residual(x);
        let mut value = 0.5 * residual.iter().map(|r| r * r).sum::<f64>();
        for (constraint, &multiplier) in self.constraints.iter().zip(lambda) {
            let after = updated(multiplier, constraint.value(x));
            value += (after * after - multiplier * multiplier) / (2.0 * PENALTY);
        }
        value
    }

    /// The gradient of the objective and the constraints that carry a multiplier (those with a positive updated one), with
    /// the multiplier.
    fn gradient(&mut self, x: &[f64], lambda: &[f64]) -> (Vec<f64>, Vec<usize>) {
        let residual = self.residual(x);
        let mut gradient = vec![0.0; x.len()];
        (self.apply_transposed)(&residual, &mut gradient);
        let mut active = Vec::new();
        for (j, (constraint, &multiplier)) in self.constraints.iter().zip(lambda).enumerate() {
            let after = updated(multiplier, constraint.value(x));
            if after > 0.0 {
                for &(i, c) in &constraint.terms {
                    gradient[i] -= after * c;
                }
                active.push(j);
            }
        }
        (gradient, active)
    }

    /// The minimum of the objective for the multipliers `lambda`, from `x`.
    fn minimized(&mut self, mut x: Vec<f64>, lambda: &[f64], stop: f64, relative_tolerance: f64) -> Vec<f64> {
        let n = x.len();
        for _ in 0..STEPS_MAX {
            let (gradient, active) = self.gradient(&x, lambda);
            let rhs: Vec<f64> = gradient.iter().map(|g| -g).collect();
            let mut scratch = vec![0.0; self.target.len()];
            let constraints = self.constraints;
            let apply = &mut self.apply;
            let apply_transposed = &mut self.apply_transposed;
            let operator = |v: &[f64], out: &mut [f64]| {
                apply(v, &mut scratch);
                apply_transposed(&scratch, out);
                for &j in &active {
                    let along: f64 = constraints[j].terms.iter().map(|&(i, c)| c * v[i]).sum();
                    for &(i, c) in &constraints[j].terms {
                        out[i] += PENALTY * along * c;
                    }
                }
            };
            let mut diagonal = self.normal_diagonal.to_vec();
            for &j in &active {
                for &(i, c) in &constraints[j].terms {
                    diagonal[i] += PENALTY * c * c;
                }
            }
            let inverse: Vec<f64> = diagonal.iter().map(|d| if *d > 0.0 { 1.0 / d } else { 1.0 }).collect();
            let solved =
                ConjugateGradient::solve_preconditioned(operator, &rhs, &vec![0.0; n], relative_tolerance, &inverse)
                    .expect("the operator is a sum of positive semidefinite terms");
            let d = solved.x;
            let slope: f64 = gradient.iter().zip(&d).map(|(g, d)| g * d).sum();
            if slope.is_nan() || slope >= 0.0 {
                break;
            }
            let here = self.objective(&x, lambda);
            let mut alpha = 1.0;
            let mut next = None;
            for _ in 0..=SHRINKS_MAX {
                let candidate: Vec<f64> = x.iter().zip(&d).map(|(x, d)| x + alpha * d).collect();
                let there = self.objective(&candidate, lambda);
                if there.is_finite() && there <= here + SUFFICIENT_DECREASE * alpha * slope {
                    next = Some(candidate);
                    break;
                }
                alpha *= SHRINK;
            }
            let Some(next) = next else { break };
            x = next;
            if max_abs(&d) * alpha <= stop {
                break;
            }
        }
        x
    }
}

impl ConstrainedLeastSquares {
    /// Minimizes ½ ‖A x − b‖² subject to the inequalities, from `start`.
    ///
    /// # Parameters
    /// - `apply`: A: called with `x` (the unknowns) and `out` (one entry per equation), it writes A x into `out`.
    /// - `apply_transposed`: Aᵀ: called with `y` (one entry per equation) and `out` (one entry per unknown), it writes Aᵀ y
    ///   into `out`.
    /// - `normal_diagonal`: the diagonal of Aᵀ A, one entry per unknown, which preconditions the linear systems (an estimate
    ///   serves; entries of 0 are treated as 1).
    /// - `target`: b.
    /// - `constraints`: the inequalities.
    /// - `start`: where the iteration starts; the minimum is the one nearest to it where A has a null space.
    /// - `accuracy`: the slack and the tolerance of the linear systems.
    ///
    /// # Returns
    /// The positions and whether they settled ([`ConstrainedSolution`]). Where `start` meets every inequality within the
    /// slack and the gradient of the least squares is below the slack there, it is returned unchanged with no round.
    ///
    /// # Preconditions
    /// A and Aᵀ are consistent and linear; the inequalities are consistent (some point meets them all; otherwise the
    /// iteration does not settle); `slack` > 0; everything is finite.
    ///
    /// # Cost
    /// At most 100 rounds of at most 50 Newton steps, each a conjugate-gradient solve (one application of A and Aᵀ per
    /// round of it, one pass over the terms of the active inequalities); a few rounds of a few steps in practice.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{ConstrainedAccuracy, ConstrainedLeastSquares, LinearInequality};
    ///
    /// // The point nearest to (2, 2) with x + y ≤ 2: the inequality 2 − x − y ≥ 0.
    /// let identity = |v: &[f64], out: &mut [f64]| out.copy_from_slice(v);
    /// let inequality = LinearInequality { terms: vec![(0, -1.0), (1, -1.0)], offset: 2.0 };
    /// let solution = ConstrainedLeastSquares::solve(
    ///     identity,
    ///     identity,
    ///     &[1.0, 1.0],
    ///     &[2.0, 2.0],
    ///     &[inequality],
    ///     &[0.0, 0.0],
    ///     ConstrainedAccuracy { slack: 1e-9, relative_tolerance: 1e-12 },
    /// );
    /// assert!(solution.settled);
    /// assert!((solution.x[0] - 1.0).abs() < 1e-6 && (solution.x[1] - 1.0).abs() < 1e-6);
    /// ```
    pub fn solve(
        apply: impl FnMut(&[f64], &mut [f64]),
        apply_transposed: impl FnMut(&[f64], &mut [f64]),
        normal_diagonal: &[f64],
        target: &[f64],
        constraints: &[LinearInequality],
        start: &[f64],
        accuracy: ConstrainedAccuracy,
    ) -> ConstrainedSolution {
        let ConstrainedAccuracy {
            slack,
            relative_tolerance,
        } = accuracy;
        assert!(slack > 0.0 && slack.is_finite(), "the slack is a finite length above 0");
        let mut program = Program {
            apply,
            apply_transposed,
            target,
            constraints,
            normal_diagonal,
        };
        let mut lambda = vec![0.0; constraints.len()];
        let mut x = start.to_vec();
        let feasible = |x: &[f64]| constraints.iter().all(|c| c.value(x) >= -slack);
        let mut rounds = 0;
        let mut settled = false;
        while rounds < ROUNDS_MAX {
            let (gradient, _) = program.gradient(&x, &lambda);
            if rounds == 0 && feasible(&x) && sqrt(gradient.iter().map(|g| g * g).sum()) <= slack {
                return ConstrainedSolution {
                    x,
                    settled: true,
                    rounds: 0,
                };
            }
            rounds += 1;
            x = program.minimized(x, &lambda, slack, relative_tolerance);
            settled = true;
            for (constraint, multiplier) in constraints.iter().zip(lambda.iter_mut()) {
                let after = updated(*multiplier, constraint.value(&x));
                let moved = (after - *multiplier).abs() / PENALTY;
                if moved > slack {
                    settled = false;
                }
                *multiplier = after;
            }
            if settled {
                break;
            }
        }
        ConstrainedSolution {
            x: x.clone(),
            settled: settled && feasible(&x),
            rounds,
        }
    }
}

#[cfg(test)]
#[path = "constrained_tests.rs"]
mod tests;
