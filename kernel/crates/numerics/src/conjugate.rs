//! The method of conjugate gradients for a symmetric positive semidefinite operator that is given as a function.
//!
//! The operator is never formed: the caller says how it multiplies a vector, so a sparse operator costs what its entries
//! cost per round. Every sum is accumulated in index order, so that the bits do not depend on the platform.

use pm_trace::{Counter, Trace};

use crate::linalg::SINGULAR_PIVOT;
use crate::math::sqrt;
use crate::solve::SolveError;

/// How many rounds, per unknown, [`ConjugateGradient::solve`] may take.
///
/// In exact arithmetic the method ends within as many rounds as there are unknowns (the directions are conjugate, so
/// each round removes the error along one of them). In floating point the directions lose their conjugacy as the rounds
/// go on, which delays the end, more so the larger the ratio of the largest to the smallest eigenvalue of the operator
/// on the space the iterates move in. Twice as many rounds leave room for that loss: the operators of the kernel (the
/// normal equations of masks of a mesh, with ratios up to 10⁴) end within a small fraction of the unknowns, so the margin
/// is never needed there, and only an operator that does not settle at all (an inconsistent system) runs to the bound.
const ROUNDS_PER_UNKNOWN: usize = 2;

/// The result of [`ConjugateGradient::solve`].
///
/// Invariant: `x` has the length of the system.
#[derive(Clone, Debug, PartialEq)]
pub struct CgSolution {
    /// The last iterate: the solution where `settled`; otherwise the best the rounds reached.
    pub x: Vec<f64>,
    /// The number of rounds that changed `x`: 0 if the start was the solution.
    pub rounds: usize,
    /// Whether the residual fell to the relative tolerance within the rounds allowed.
    pub settled: bool,
}

/// The method of conjugate gradients for A x = b with a symmetric positive semidefinite A.
///
/// A singular A is handled where b lies in its range (a consistent system, as the normal equations of any least-squares
/// problem are): the iterates stay in the start plus the range, so the solution is the one nearest to the start among
/// all solutions, and the part of the start along the null space is kept. For a b that does not lie in the range no x
/// matches it: the residual keeps its part along the null space, the solve does not settle, and the iterate means
/// nothing.
///
/// # Cost
/// One application of the operator per round and a few passes over the vectors; four vectors of the length of the system.
#[derive(Clone, Copy, Debug)]
pub struct ConjugateGradient;

impl ConjugateGradient {
    /// The most rounds a system of `unknowns` unknowns is given: [`ROUNDS_PER_UNKNOWN`] (2) per unknown.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::ConjugateGradient;
    ///
    /// // In exact arithmetic n rounds end the method; floating point is given twice that.
    /// assert_eq!(ConjugateGradient::rounds_max(10), 20);
    /// ```
    pub fn rounds_max(unknowns: usize) -> usize {
        ROUNDS_PER_UNKNOWN * unknowns
    }

    /// Solves A x = b for a symmetric positive semidefinite A, starting at `start`.
    ///
    /// # Parameters
    /// - `apply`: the operator: called with a vector `v` and a vector `out` of the same length, it writes A v into `out`
    ///   (overwriting it). It must be linear, symmetric and positive semidefinite.
    /// - `b`: the right side.
    /// - `start`: where the iteration starts, of the length of `b`; the solution is the one nearest to it.
    /// - `relative_tolerance`: the iteration ends when the norm of the residual b − A x has fallen to this fraction of its
    ///   value at the start. Rounding keeps the residual from falling below a few units of the rounding of `f64` times the
    ///   norms of A, x and b, so a tolerance far below that only costs rounds up to the bound.
    ///
    /// # Returns
    /// The iterate, the rounds taken and whether the residual reached the tolerance. At most
    /// [`ConjugateGradient::rounds_max`] rounds are taken.
    ///
    /// # Preconditions
    /// `b` and `start` have the same length, all entries finite; `relative_tolerance` ≥ 0 and finite.
    ///
    /// # Errors
    /// [`SolveError::Singular`] if the operator is not positive semidefinite: a direction of the iteration with negative
    /// curvature, beyond the rounding of `f64`.
    ///
    /// # Cost
    /// At most `rounds_max` applications of the operator; a start that solves the system takes none.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::ConjugateGradient;
    ///
    /// // [[4, 1], [1, 3]] x = (1, 2) has the solution (1/11, 7/11).
    /// let apply = |v: &[f64], out: &mut [f64]| {
    ///     out[0] = 4.0 * v[0] + v[1];
    ///     out[1] = v[0] + 3.0 * v[1];
    /// };
    /// let solution = ConjugateGradient::solve(apply, &[1.0, 2.0], &[0.0, 0.0], 1e-12).expect("positive definite");
    /// assert!(solution.settled && solution.rounds <= 2);
    /// assert!((solution.x[0] - 1.0 / 11.0).abs() < 1e-12 && (solution.x[1] - 7.0 / 11.0).abs() < 1e-12);
    /// ```
    pub fn solve(
        apply: impl FnMut(&[f64], &mut [f64]),
        b: &[f64],
        start: &[f64],
        relative_tolerance: f64,
    ) -> Result<CgSolution, SolveError> {
        Self::solve_with(
            apply,
            b,
            start,
            relative_tolerance,
            |r, z| z.copy_from_slice(r),
            Self::rounds_max(b.len()),
        )
    }

    /// Solves A x = b as [`ConjugateGradient::solve`] does, with the diagonal preconditioner D: the iteration works on D A x
    /// = D b through the scalar product of D, which for a diagonal D with entries near the diagonal of A lowers the number
    /// of rounds where the diagonal of A varies much from unknown to unknown (a few unknowns with a stiff term). The
    /// residual that ends the iteration is that of the system itself, as for `solve`.
    ///
    /// # Parameters
    /// As for `solve`, and
    /// - `inverse_diagonal`: the diagonal of D, one entry per unknown, each finite and above 0 (the reciprocal of the
    ///   diagonal of A, or of an estimate of it).
    ///
    /// # Preconditions
    /// As for `solve`; the entries of `inverse_diagonal` are finite and above 0.
    ///
    /// # Errors
    /// [`SolveError::Singular`] as for `solve`.
    ///
    /// # Cost
    /// As for `solve`, and one more vector of the length of the system.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::ConjugateGradient;
    ///
    /// // diag(1, 1000) x = (1, 1000): one round with the preconditioner of its diagonal.
    /// let apply = |v: &[f64], out: &mut [f64]| {
    ///     out[0] = v[0];
    ///     out[1] = 1000.0 * v[1];
    /// };
    /// let solution = ConjugateGradient::solve_preconditioned(
    ///     apply, &[1.0, 1000.0], &[0.0, 0.0], 1e-12, &[1.0, 0.001],
    /// ).expect("positive definite");
    /// assert!(solution.settled && solution.rounds <= 1);
    /// assert!((solution.x[0] - 1.0).abs() < 1e-12 && (solution.x[1] - 1.0).abs() < 1e-12);
    /// ```
    pub fn solve_preconditioned(
        apply: impl FnMut(&[f64], &mut [f64]),
        b: &[f64],
        start: &[f64],
        relative_tolerance: f64,
        inverse_diagonal: &[f64],
    ) -> Result<CgSolution, SolveError> {
        Self::solve_bounded(
            apply,
            b,
            start,
            relative_tolerance,
            inverse_diagonal,
            Self::rounds_max(b.len()),
        )
    }

    /// Solves a diagonally preconditioned system with a work budget.
    ///
    /// # Parameters
    /// - `apply`, `b`, `start`, `relative_tolerance`, `inverse_diagonal` as in [`Self::solve_preconditioned`].
    /// - `budget` is the maximum number of rounds, including zero to check just the initial iterate.
    ///
    /// # Returns
    /// The last iterate and whether it reached the requested residual.
    ///
    /// # Preconditions
    /// As for [`Self::solve_preconditioned`].
    ///
    /// # Errors
    /// [`SolveError::Singular`] for negative curvature.
    ///
    /// # Cost
    /// One product at the start and one per round up to the smaller of `budget` and [`Self::rounds_max`].
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::ConjugateGradient;
    /// let result = ConjugateGradient::solve_bounded(
    ///     |x, y| y.copy_from_slice(x), &[2.0], &[0.0], 1e-8, &[1.0], 1,
    /// ).expect("identity");
    /// assert!(result.settled);
    /// ```
    pub fn solve_bounded(
        apply: impl FnMut(&[f64], &mut [f64]),
        b: &[f64],
        start: &[f64],
        relative_tolerance: f64,
        inverse_diagonal: &[f64],
        budget: usize,
    ) -> Result<CgSolution, SolveError> {
        assert_eq!(
            inverse_diagonal.len(),
            b.len(),
            "the preconditioner has the length of the system"
        );
        Self::solve_with(
            apply,
            b,
            start,
            relative_tolerance,
            |r, z| {
                for ((z, r), d) in z.iter_mut().zip(r).zip(inverse_diagonal) {
                    *z = r * d;
                }
            },
            budget,
        )
    }

    /// Solves a system by conjugate gradients with a fixed linear preconditioner.
    ///
    /// # Parameters
    /// - `apply`, `b`, `start` and `relative_tolerance` as in [`Self::solve`].
    /// - `scale` writes the preconditioned residual into its second argument.
    /// - `budget` bounds the number of rounds, including zero to check only the initial residual.
    ///
    /// # Returns
    /// The last iterate and whether it reached the requested residual in the original system.
    ///
    /// # Preconditions
    /// As for [`Self::solve`]. The preconditioner is symmetric positive definite on the active
    /// subspace and maps it to itself. For a singular problem it must preserve the range of A
    /// to retain the null-space component of the start.
    ///
    /// # Errors
    /// [`SolveError::Singular`] for negative curvature.
    ///
    /// # Cost
    /// One product at the start, then a product, a preconditioning and O(n) per round.
    /// Five n-vectors including the answer. No allocation inside the loop by this method.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::ConjugateGradient;
    /// let solution = ConjugateGradient::solve_with(
    ///     |x,y| { y[0]=2.0*x[0]+x[1]; y[1]=x[0]+2.0*x[1]; },
    ///     &[3.0,3.0], &[0.0,0.0], 1e-8,
    ///     |r,z| { z[0]=2.0*r[0]-r[1]; z[1]=2.0*r[1]-r[0]; }, 1,
    /// ).expect("positive definite");
    /// assert_eq!(solution.x, [1.0,1.0]);
    /// ```
    pub fn solve_with(
        mut apply: impl FnMut(&[f64], &mut [f64]),
        b: &[f64],
        start: &[f64],
        relative_tolerance: f64,
        mut scale: impl FnMut(&[f64], &mut [f64]),
        budget: usize,
    ) -> Result<CgSolution, SolveError> {
        let n = b.len();
        assert_eq!(start.len(), n, "the start has the length of the system");
        assert!(
            relative_tolerance >= 0.0 && relative_tolerance.is_finite(),
            "the tolerance is a finite fraction"
        );
        let mut x = start.to_vec();
        let mut applied = vec![0.0; n];
        apply(&x, &mut applied);
        let mut r: Vec<f64> = b.iter().zip(&applied).map(|(b, a)| b - a).collect();
        let start_norm = sqrt(dot(&r, &r));
        let target = relative_tolerance * start_norm;
        if start_norm <= target {
            return Ok(CgSolution {
                x,
                rounds: 0,
                settled: true,
            });
        }
        let mut z = vec![0.0; n];
        scale(&r, &mut z);
        let mut p = z.clone();
        let mut rs = dot(&r, &z);
        let mut rounds = 0;
        while rounds < budget.min(Self::rounds_max(n)) {
            Trace::count(Counter::ConjugateGradientRounds, 1);
            apply(&p, &mut applied);
            let curvature = dot(&p, &applied);
            // The curvature along p against the product of the sizes of p and A p: a direction of the null space has none.
            let reach = sqrt(dot(&p, &p)) * sqrt(dot(&applied, &applied));
            if curvature < -SINGULAR_PIVOT * reach {
                return Err(SolveError::Singular);
            }
            if curvature <= SINGULAR_PIVOT * reach {
                break;
            }
            let step = rs / curvature;
            for i in 0..n {
                x[i] += step * p[i];
                r[i] -= step * applied[i];
            }
            rounds += 1;
            if sqrt(dot(&r, &r)) <= target {
                return Ok(CgSolution {
                    x,
                    rounds,
                    settled: true,
                });
            }
            scale(&r, &mut z);
            let next = dot(&r, &z);
            let mix = next / rs;
            for i in 0..n {
                p[i] = z[i] + mix * p[i];
            }
            rs = next;
        }
        Ok(CgSolution {
            x,
            rounds,
            settled: false,
        })
    }
}

/// The scalar product, summed in index order.
fn dot(a: &[f64], b: &[f64]) -> f64 {
    let mut sum = 0.0;
    for (x, y) in a.iter().zip(b) {
        sum += x * y;
    }
    sum
}

#[cfg(test)]
mod tests {
    use pm_trace::{TraceLevel, monotonic_clock};

    use super::*;
    use crate::hasher::SplitMix64;
    use crate::linalg::{Matrix, Vector};

    /// The operator v ↦ M v of a dense symmetric matrix.
    fn dense(matrix: &Matrix) -> impl FnMut(&[f64], &mut [f64]) + '_ {
        move |v, out| {
            let product = matrix.mul_vector(&Vector::from_values(v.to_vec()));
            out.copy_from_slice(product.values());
        }
    }

    /// MᵀM + shift · I for a random M of `rows` rows and `n` columns: symmetric, positive definite for a positive shift.
    fn random_gram(n: usize, rows: usize, shift: f64, seed: u64) -> Matrix {
        let mut random = SplitMix64::new(seed);
        let values: Vec<f64> = (0..rows * n).map(|_| random.between(-1.0, 1.0)).collect();
        let m = Matrix::from_rows(rows, n, values);
        let mut gram = m.transposed().times(&m);
        for i in 0..n {
            gram[(i, i)] += shift;
        }
        gram
    }

    #[test]
    fn a_positive_definite_system_has_the_solution_of_its_cholesky_factor() {
        for (n, seed) in [(1, 1), (5, 2), (20, 3), (40, 4)] {
            let a = random_gram(n, n + 3, 1.0, seed);
            let mut random = SplitMix64::new(seed + 100);
            let b: Vec<f64> = (0..n).map(|_| random.between(-2.0, 2.0)).collect();
            let expected = a
                .cholesky()
                .expect("positive definite")
                .solve(&Vector::from_values(b.clone()));
            let solution = ConjugateGradient::solve(dense(&a), &b, &vec![0.0; n], 1e-14).expect("positive definite");
            assert!(solution.settled, "{n}");
            assert!(
                solution.rounds <= ConjugateGradient::rounds_max(n),
                "{} rounds for {n} unknowns",
                solution.rounds
            );
            for (x, e) in solution.x.iter().zip(expected.values()) {
                assert!((x - e).abs() < 1e-10, "{n}: {x} {e}");
            }
        }
    }

    #[test]
    fn a_budget_stops_after_the_requested_number_of_products() {
        let a = random_gram(6, 8, 1.0, 5);
        let solve = |budget| {
            ConjugateGradient::solve_bounded(dense(&a), &[1.0; 6], &[0.0; 6], 1e-10, &[1.0; 6], budget).unwrap()
        };
        for budget in [0, 1, 2] {
            let limited = solve(budget);
            assert!(!limited.settled);
            assert_eq!(limited.rounds, budget);
        }
        let full = ConjugateGradient::solve(dense(&a), &[1.0; 6], &[0.0; 6], 1e-10).unwrap();
        assert_eq!(solve(usize::MAX), full);
        assert!(full.settled);
    }

    #[test]
    fn every_round_is_counted() {
        let a = random_gram(12, 15, 1.0, 9);
        let b: Vec<f64> = (0..12).map(|k| k as f64).collect();
        let (solution, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            ConjugateGradient::solve(dense(&a), &b, &[0.0; 12], 1e-12).expect("positive definite")
        });
        let counted = record.expect("recorded").counters.get(Counter::ConjugateGradientRounds);
        assert!(solution.rounds > 0);
        assert_eq!(counted, solution.rounds as u64);
    }

    #[test]
    fn a_start_that_solves_the_system_takes_no_round() {
        let a = random_gram(6, 8, 1.0, 5);
        let x: Vec<f64> = (0..6).map(|k| k as f64 - 2.0).collect();
        let b = a.mul_vector(&Vector::from_values(x.clone()));
        let solution = ConjugateGradient::solve(dense(&a), b.values(), &x, 1e-12).expect("positive definite");
        assert_eq!((solution.rounds, solution.settled), (0, true));
        assert_eq!(solution.x, x);
    }

    #[test]
    fn a_singular_consistent_system_is_solved_and_the_start_keeps_its_part_along_the_null_space() {
        // MᵀM for M of 3 rows and 6 columns has a null space of dimension 3.
        let a = random_gram(6, 3, 0.0, 6);
        let null = a.orthonormal_null_space();
        assert_eq!(null.columns(), 3);
        let mut random = SplitMix64::new(7);
        let wanted: Vec<f64> = (0..6).map(|_| random.between(-1.0, 1.0)).collect();
        let b = a.mul_vector(&Vector::from_values(wanted));
        let start: Vec<f64> = (0..6).map(|_| random.between(-1.0, 1.0)).collect();
        let solution = ConjugateGradient::solve(dense(&a), b.values(), &start, 1e-13).expect("semidefinite");
        assert!(solution.settled);
        let residual = a.mul_vector(&Vector::from_values(solution.x.clone()));
        for (r, b) in residual.values().iter().zip(b.values()) {
            assert!((r - b).abs() < 1e-10);
        }
        // The change of the start lies in the range: it is orthogonal to every null vector, so the nearest solution.
        for k in 0..null.columns() {
            let along: f64 = (0..6)
                .map(|i| (solution.x[i] - start[i]) * null.values()[i * null.columns() + k])
                .sum();
            assert!(along.abs() < 1e-10, "the change has {along} along the null vector {k}");
        }
    }

    #[test]
    fn an_inconsistent_system_does_not_settle() {
        // diag(1, 0) x = (1, 1): the second equation cannot be met, the residual keeps its part along the null space.
        let apply = |v: &[f64], out: &mut [f64]| {
            out[0] = v[0];
            out[1] = 0.0;
        };
        let solution = ConjugateGradient::solve(apply, &[1.0, 1.0], &[0.0, 0.0], 1e-12).expect("semidefinite");
        assert!(!solution.settled);
        assert!(solution.rounds <= ConjugateGradient::rounds_max(2));
    }

    #[test]
    fn an_operator_with_negative_curvature_is_refused() {
        // diag(1, −1): the direction (1/2, 1) has the curvature 1/4 − 1.
        let apply = |v: &[f64], out: &mut [f64]| {
            out[0] = v[0];
            out[1] = -v[1];
        };
        assert_eq!(
            ConjugateGradient::solve(apply, &[0.5, 1.0], &[0.0, 0.0], 1e-12),
            Err(SolveError::Singular)
        );
    }

    #[test]
    fn a_diagonal_preconditioner_gives_the_same_solution_in_fewer_rounds_where_the_diagonal_varies_much() {
        // MᵀM + D with a few very stiff unknowns: the plain method needs many rounds, the preconditioned one few.
        let mut a = random_gram(30, 40, 0.5, 21);
        for i in (0..30).step_by(7) {
            a[(i, i)] += 1.0e4;
        }
        let b: Vec<f64> = (0..30).map(|k| crate::math::cos(k as f64)).collect();
        let plain = ConjugateGradient::solve(dense(&a), &b, &[0.0; 30], 1e-10).expect("positive definite");
        let inverse: Vec<f64> = (0..30).map(|i| 1.0 / a[(i, i)]).collect();
        let preconditioned = ConjugateGradient::solve_preconditioned(dense(&a), &b, &[0.0; 30], 1e-10, &inverse)
            .expect("positive definite");
        assert!(plain.settled && preconditioned.settled);
        assert!(
            preconditioned.rounds < plain.rounds,
            "{} against {}",
            preconditioned.rounds,
            plain.rounds
        );
        for (x, y) in plain.x.iter().zip(&preconditioned.x) {
            assert!((x - y).abs() < 1e-8, "{x} {y}");
        }
    }

    #[test]
    fn the_solve_is_deterministic() {
        let a = random_gram(15, 20, 0.5, 9);
        let b: Vec<f64> = (0..15).map(|k| crate::math::sin(k as f64)).collect();
        let first = ConjugateGradient::solve(dense(&a), &b, &[0.0; 15], 1e-13).expect("positive definite");
        let second = ConjugateGradient::solve(dense(&a), &b, &[0.0; 15], 1e-13).expect("positive definite");
        assert_eq!(first, second);
    }
}

#[cfg(test)]
mod operator_tests {
    use super::*;

    #[test]
    fn one_block_is_the_inverse_up_to_a_scalar_and_a_zero_budget_checks_only_the_start() {
        let product = |p: &[f64], q: &mut [f64]| {
            q[0] = p[0] + p[1];
            q[1] = p[0] + 3.0 * p[1];
        };
        let inverse = |r: &[f64], z: &mut [f64]| {
            z[0] = 3.0 * r[0] - r[1];
            z[1] = r[1] - r[0];
        };
        let result = |start: &[f64], budget| {
            ConjugateGradient::solve_with(product, &[4.0, 6.0], start, 1e-10, inverse, budget).unwrap()
        };
        let solution = result(&[0.0; 2], 1);
        assert!(solution.settled);
        assert_eq!(solution.rounds, 1);
        assert_eq!(solution.x, [3.0, 1.0]);
        assert!(!result(&[0.0; 2], 0).settled);
        assert!(result(&solution.x, 0).settled);
        assert!(
            ConjugateGradient::solve_with(
                |p, q| q[0] = -p[0],
                &[1.0],
                &[0.0],
                1e-10,
                |r, z| z.copy_from_slice(r),
                1
            )
            .is_err()
        );
    }
}
