//! Solvers for systems of equations: Newton for small square systems, Gauss-Newton with minimal norm for over- and
//! underdetermined systems of many equations, and linear least squares.
//!
//! No solver uses threads, and every reduction runs in index order, so that the iterates are the same bits on every
//! platform.

use pm_trace::{Counter, Trace};

use crate::linalg::{Matrix, SINGULAR_PIVOT, Vector, max_abs};

/// How a solver failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SolveError {
    /// The maximal number of steps was reached, or no step improved any more.
    NotConverged,
    /// The Jacobian or the system of equations is singular.
    Singular,
}

/// Most steps of Gauss-Newton.
pub const GN_MAX_STEPS: usize = 60;

/// Damping λ of Gauss-Newton relative to the largest diagonal entry of J·W⁻¹·Jᵀ. Without it the matrix would be
/// singular for redundant but consistent equations. Small, so that it does not shift the solution noticeably.
pub const GN_DAMPING: f64 = 1e-10;

/// Factor by which a step shrinks when it does not make the largest residual smaller. Used by Newton too.
pub const GN_SHRINK: f64 = 0.5;

/// Most shrinkings of one step. After them (0.5³⁰ ≈ 10⁻⁹) the step changes practically nothing. Used by Newton too.
pub const GN_MAX_SHRINKS: usize = 30;

/// Most steps of Newton. Near the solution Newton doubles the number of correct digits per step, so from a start
/// with one correct digit about 6 steps reach the full precision of `f64`. The limit is five times that, to allow for
/// shortened and shrunk steps from poor starts; beyond it the start was outside the basin of convergence.
pub const NEWTON_MAX_STEPS: usize = 30;

/// Most unknowns of a system that [`Newton`] solves without the heap. 4 is the point of an intersection curve and the
/// cross section of a blend (two unknowns on each of two surfaces), the largest frequent systems.
pub const SMALL_SYSTEM: usize = 4;

/// Newton's method for small square systems that are solved very often: the projection of a point onto a curve (1
/// unknown) or a surface (2), a point of an intersection curve (4), the intersection of a curve and a surface (3).
///
/// Generic over the number of unknowns N ≤ [`SMALL_SYSTEM`], with values, Jacobian and iterates in arrays on the
/// stack: these systems lie in inner loops, where the heap is not allowed. This fills a gap of the plain signature
/// with heap vectors, which could not avoid the heap.
pub enum Newton {}

impl Newton {
    /// Seeks x with f(x) = 0. `f` returns the value and the Jacobian (`jacobian[i][j]` = ∂fᵢ/∂xⱼ).
    ///
    /// A step that leaves the box [`lower`, `upper`] is shortened to its boundary, keeping its direction (e.g. the
    /// parameter range of a surface). A step that does not make the largest |fᵢ| smaller is shrunk by [`GN_SHRINK`],
    /// at most [`GN_MAX_SHRINKS`] times. Done as soon as the largest |fᵢ| is below `target`.
    ///
    /// # Preconditions
    /// 1 ≤ N ≤ [`SMALL_SYSTEM`]; `lower` ≤ `start` ≤ `upper` componentwise; `target` > 0.
    ///
    /// # Errors
    /// [`SolveError::Singular`] if the Jacobian is singular at an iterate; [`SolveError::NotConverged`] after
    /// [`NEWTON_MAX_STEPS`] steps or when no shrunk step improves.
    ///
    /// # Cost
    /// One evaluation of `f` per step and per shrinking, O(N³) per step, no allocation.
    pub fn solve<const N: usize>(
        mut f: impl FnMut(&[f64; N]) -> ([f64; N], [[f64; N]; N]),
        start: [f64; N],
        lower: [f64; N],
        upper: [f64; N],
        target: f64,
    ) -> Result<[f64; N], SolveError> {
        const {
            assert!(
                N >= 1 && N <= SMALL_SYSTEM,
                "Newton solves systems of 1 to SMALL_SYSTEM unknowns"
            )
        };
        assert!(target > 0.0, "the target of Newton is positive, got {target}");
        assert!(
            (0..N).all(|i| lower[i] <= start[i] && start[i] <= upper[i]),
            "the start of Newton lies in its bounds"
        );
        Trace::count(Counter::NewtonSolves, 1);
        let mut x = start;
        let (mut value, mut jacobian) = f(&x);
        let mut norm = max_abs(&value);
        for _ in 0..NEWTON_MAX_STEPS {
            if norm < target {
                return Ok(x);
            }
            Trace::count(Counter::NewtonSteps, 1);
            let mut step = solve_small(jacobian, value.map(|v| -v)).ok_or(SolveError::Singular)?;
            let mut fraction: f64 = 1.0;
            for i in 0..N {
                let end = x[i] + step[i];
                if end > upper[i] {
                    fraction = fraction.min((upper[i] - x[i]) / step[i]);
                } else if end < lower[i] {
                    fraction = fraction.min((lower[i] - x[i]) / step[i]);
                }
            }
            step = step.map(|s| s * fraction);
            let mut improved = false;
            for _ in 0..=GN_MAX_SHRINKS {
                let mut candidate = x;
                for i in 0..N {
                    candidate[i] = (x[i] + step[i]).clamp(lower[i], upper[i]);
                }
                let (v, j) = f(&candidate);
                let n = max_abs(&v);
                if n < norm {
                    (x, value, jacobian, norm) = (candidate, v, j, n);
                    improved = true;
                    break;
                }
                step = step.map(|s| s * GN_SHRINK);
            }
            if !improved {
                break;
            }
        }
        if norm < target {
            return Ok(x);
        }
        Trace::count(Counter::NotConverged, 1);
        Err(SolveError::NotConverged)
    }
}

/// Solves the small system a·x = b by Gaussian elimination with partial pivoting, on the stack. Empty if a pivot is
/// at most [`SINGULAR_PIVOT`] times the largest entry of `a`, or if `a` contains a NaN.
fn solve_small<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    let largest = max_abs(a.as_flattened());
    for k in 0..N {
        let mut pivot = k;
        for i in k + 1..N {
            if a[i][k].abs() > a[pivot][k].abs() {
                pivot = i;
            }
        }
        // A NaN anywhere in the matrix makes `largest` NaN and counts as singular, like a NaN pivot.
        if largest.is_nan() || a[pivot][k].is_nan() || a[pivot][k].abs() <= SINGULAR_PIVOT * largest {
            return None;
        }
        a.swap(k, pivot);
        b.swap(k, pivot);
        for i in k + 1..N {
            let factor = a[i][k] / a[k][k];
            for j in k..N {
                a[i][j] -= factor * a[k][j];
            }
            b[i] -= factor * b[k];
        }
    }
    let mut x = [0.0; N];
    for i in (0..N).rev() {
        let mut s = b[i];
        for j in i + 1..N {
            s -= a[i][j] * x[j];
        }
        x[i] = s / a[i][i];
    }
    Some(x)
}

/// The result of [`GaussNewton::solve`].
#[derive(Clone, Debug)]
pub struct GaussNewtonResult {
    /// The solution.
    pub x: Vector,
    /// J at the solution, for the analysis (rank, null space, dependent rows).
    pub jacobian: Matrix,
}

/// Gauss-Newton with minimal norm, for over- and underdetermined systems of many equations, e.g. a sketch.
///
/// Deviation: every system is solved densely, also above the size from which a sparse decomposition would pay off;
/// there is no sparse matrix yet. A sketch with 2,000 unknowns therefore costs O(m³) per step and m² entries of
/// memory instead of the cost of a sparse decomposition.
pub enum GaussNewton {}

impl GaussNewton {
    /// Iterates dx = −W⁻¹·Jᵀ·(J·W⁻¹·Jᵀ + λ·I)⁻¹·r with W = diag(`weights`) and λ = [`GN_DAMPING`] times the largest
    /// diagonal entry of J·W⁻¹·Jᵀ: among all steps that solve the linearized equations, the one of smallest weighted
    /// norm. `residuals` returns the residuals r and the Jacobian J at x.
    ///
    /// A step that does not make the largest residual smaller is shrunk by [`GN_SHRINK`], at most
    /// [`GN_MAX_SHRINKS`] times. Stops when the largest residual is below `target`, after [`GN_MAX_STEPS`] steps, or
    /// when no step improves any more.
    ///
    /// # Preconditions
    /// `weights` has the length of `start` and only positive entries; `residuals` returns as many residuals as J has
    /// rows and J has one column per unknown; 0 < `target` ≤ `accepted`.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the largest residual is then above `accepted`; [`SolveError::Singular`] if
    /// J·W⁻¹·Jᵀ is zero (J vanishes while residuals remain).
    ///
    /// # Cost
    /// Per step one evaluation of `residuals` per shrinking, O(m²·n + m³) for m equations and n unknowns, and O(m²)
    /// memory.
    pub fn solve(
        mut residuals: impl FnMut(&Vector) -> (Vector, Matrix),
        start: Vector,
        weights: &Vector,
        target: f64,
        accepted: f64,
    ) -> Result<GaussNewtonResult, SolveError> {
        let n = start.len();
        assert_eq!(weights.len(), n, "one weight per unknown");
        assert!(weights.values().iter().all(|&w| w > 0.0), "weights are positive");
        assert!(
            target > 0.0 && target <= accepted,
            "0 < target <= accepted, got {target} and {accepted}"
        );
        let inverse_weights: Vec<f64> = weights.values().iter().map(|w| 1.0 / w).collect();
        let mut x = start;
        let (mut r, mut jacobian) = evaluate(&mut residuals, &x);
        let mut norm = r.max_abs();
        for _ in 0..GN_MAX_STEPS {
            if norm < target {
                break;
            }
            Trace::count(Counter::GaussNewtonSteps, 1);
            let mut step = minimal_norm_step(&jacobian, &inverse_weights, &r)?;
            let mut improved = false;
            for _ in 0..=GN_MAX_SHRINKS {
                let candidate = Vector::from_values((0..n).map(|i| x[i] + step[i]).collect());
                let (rc, jc) = evaluate(&mut residuals, &candidate);
                let nc = rc.max_abs();
                if nc < norm {
                    (x, r, jacobian, norm) = (candidate, rc, jc, nc);
                    improved = true;
                    break;
                }
                for s in step.values_mut() {
                    *s *= GN_SHRINK;
                }
            }
            if !improved {
                break;
            }
        }
        if norm <= accepted {
            return Ok(GaussNewtonResult { x, jacobian });
        }
        Trace::count(Counter::NotConverged, 1);
        Err(SolveError::NotConverged)
    }
}

/// Calls `residuals` and checks the shapes it returns.
fn evaluate(residuals: &mut impl FnMut(&Vector) -> (Vector, Matrix), x: &Vector) -> (Vector, Matrix) {
    let (r, j) = residuals(x);
    assert!(
        j.rows() == r.len() && j.columns() == x.len(),
        "the Jacobian has one row per residual and one column per unknown"
    );
    (r, j)
}

/// The damped step of minimal weighted norm, −W⁻¹·Jᵀ·(J·W⁻¹·Jᵀ + λ·I)⁻¹·r.
fn minimal_norm_step(j: &Matrix, inverse_weights: &[f64], r: &Vector) -> Result<Vector, SolveError> {
    let (m, n) = (j.rows(), j.columns());
    let mut gram = Matrix::zeros(m, m);
    for a in 0..m {
        for b in 0..=a {
            let (ra, rb) = (j.row(a), j.row(b));
            let s = (0..n).fold(0.0, |s, k| s + ra[k] * inverse_weights[k] * rb[k]);
            gram[(a, b)] = s;
            gram[(b, a)] = s;
        }
    }
    let largest = (0..m).fold(0.0, |l: f64, a| l.max(gram[(a, a)]));
    let damping = GN_DAMPING * largest;
    for a in 0..m {
        gram[(a, a)] += damping;
    }
    let y = gram.cholesky()?.solve(r);
    let mut step = Vector::zeros(n);
    for k in 0..n {
        let s = (0..m).fold(0.0, |s, a| s + j[(a, k)] * y[a]);
        step[k] = -inverse_weights[k] * s;
    }
    Ok(step)
}

/// Linear least squares.
pub enum LeastSquares {}

impl LeastSquares {
    /// x with minimal |a·x − b|, by the QR decomposition, e.g. for fits.
    ///
    /// # Preconditions
    /// `b.len()` is the number of rows of `a`.
    ///
    /// # Errors
    /// [`SolveError::Singular`] if the columns of `a` are linearly dependent within [`SINGULAR_PIVOT`] (relative to
    /// the largest pivot), so that the minimum is not unique.
    ///
    /// # Cost
    /// O(m · n²) for m rows and n columns.
    pub fn solve(a: &Matrix, b: &Vector) -> Result<Vector, SolveError> {
        let qr = a.qr();
        if qr.rank(SINGULAR_PIVOT * qr.largest_pivot()) < a.columns() {
            return Err(SolveError::Singular);
        }
        Ok(qr.solve(b))
    }
}

#[cfg(test)]
mod tests {
    use pm_trace::{TraceLevel, monotonic_clock};

    use super::*;
    use crate::math::{cos, sin, sqrt};

    #[test]
    fn newton_finds_a_square_root() {
        let x = Newton::solve(
            |x: &[f64; 1]| ([x[0] * x[0] - 2.0], [[2.0 * x[0]]]),
            [1.0],
            [0.0],
            [10.0],
            1e-14,
        )
        .expect("converges");
        assert!((x[0] - sqrt(2.0)).abs() <= 1e-14);
    }

    #[test]
    fn newton_solves_a_coupled_system() {
        // The intersection of the unit circle with the line y = x/2 in the first quadrant.
        let f = |x: &[f64; 2]| {
            (
                [x[0] * x[0] + x[1] * x[1] - 1.0, x[1] - 0.5 * x[0]],
                [[2.0 * x[0], 2.0 * x[1]], [-0.5, 1.0]],
            )
        };
        let x = Newton::solve(f, [1.0, 1.0], [0.0, 0.0], [2.0, 2.0], 1e-13).expect("converges");
        assert!((x[0] - 2.0 / sqrt(5.0)).abs() <= 1e-12 && (x[1] - 1.0 / sqrt(5.0)).abs() <= 1e-12);
    }

    #[test]
    fn newton_shortens_steps_to_the_bounds() {
        // The root 3 lies outside [0, 2]: the iterates stay in the box, and the solver does not converge.
        let mut seen = Vec::new();
        let result = Newton::solve(
            |x: &[f64; 1]| {
                seen.push(x[0]);
                ([x[0] - 3.0], [[1.0]])
            },
            [1.0],
            [0.0],
            [2.0],
            1e-12,
        );
        assert_eq!(result, Err(SolveError::NotConverged));
        assert!(seen.iter().all(|&x| (0.0..=2.0).contains(&x)));
        assert!(seen.contains(&2.0));
    }

    #[test]
    fn newton_reports_a_singular_jacobian() {
        let result = Newton::solve(
            |x: &[f64; 1]| ([x[0] * x[0] + 1.0], [[0.0]]),
            [0.0],
            [-1.0],
            [1.0],
            1e-12,
        );
        assert_eq!(result, Err(SolveError::Singular));
    }

    #[test]
    fn newton_counts_its_steps() {
        let (_, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            Newton::solve(|x: &[f64; 1]| ([x[0] - 1.0], [[1.0]]), [0.0], [-5.0], [5.0], 1e-12)
        });
        let counters = record.expect("recorded").counters;
        assert_eq!(counters.get(Counter::NewtonSolves), 1);
        assert_eq!(counters.get(Counter::NewtonSteps), 1);
    }

    #[test]
    fn small_solve_pivots() {
        let x = solve_small([[0.0, 1.0], [1.0, 0.0]], [2.0, 3.0]).expect("regular");
        assert_eq!(x, [3.0, 2.0]);
        assert_eq!(solve_small([[1.0, 2.0], [2.0, 4.0]], [1.0, 1.0]), None);
    }

    #[test]
    fn small_solve_treats_nan_as_singular() {
        assert_eq!(solve_small([[f64::NAN, 0.0], [0.0, 1.0]], [1.0, 1.0]), None);
        assert_eq!(solve_small([[1.0, 0.0], [0.0, f64::NAN]], [1.0, 1.0]), None);
    }

    #[test]
    fn gauss_newton_solves_an_underdetermined_system_with_minimal_norm() {
        // One equation x + y = 2 in two unknowns: the minimal-norm solution from 0 is (1, 1).
        let residuals = |x: &Vector| {
            (
                Vector::from_values(vec![x[0] + x[1] - 2.0]),
                Matrix::from_rows(1, 2, vec![1.0, 1.0]),
            )
        };
        let weights = Vector::from_values(vec![1.0, 1.0]);
        let result = GaussNewton::solve(residuals, Vector::zeros(2), &weights, 1e-12, 1e-10).expect("converges");
        assert!((result.x[0] - 1.0).abs() <= 1e-9 && (result.x[1] - 1.0).abs() <= 1e-9);
        assert_eq!(result.jacobian.rows(), 1);
    }

    #[test]
    fn gauss_newton_moves_heavy_unknowns_less() {
        // The same equation, with the second unknown ten times as heavy: it moves a tenth as far.
        let residuals = |x: &Vector| {
            (
                Vector::from_values(vec![x[0] + x[1] - 2.0]),
                Matrix::from_rows(1, 2, vec![1.0, 1.0]),
            )
        };
        let weights = Vector::from_values(vec![1.0, 10.0]);
        let result = GaussNewton::solve(residuals, Vector::zeros(2), &weights, 1e-12, 1e-10).expect("converges");
        assert!((result.x[0] / result.x[1] - 10.0).abs() <= 1e-6);
    }

    #[test]
    fn gauss_newton_solves_a_nonlinear_system_with_redundant_equations() {
        // A point on the unit circle at angle 0.6, with the equation for x given twice.
        let target = (cos(0.6), sin(0.6));
        let residuals = |x: &Vector| {
            let r = vec![x[0] - target.0, x[0] - target.0, x[0] * x[0] + x[1] * x[1] - 1.0];
            let j = vec![1.0, 0.0, 1.0, 0.0, 2.0 * x[0], 2.0 * x[1]];
            (Vector::from_values(r), Matrix::from_rows(3, 2, j))
        };
        let start = Vector::from_values(vec![1.0, 0.5]);
        let weights = Vector::from_values(vec![1.0, 1.0]);
        let result = GaussNewton::solve(residuals, start, &weights, 1e-13, 1e-11).expect("converges");
        assert!((result.x[0] - target.0).abs() <= 1e-11 && (result.x[1] - target.1).abs() <= 1e-11);
    }

    #[test]
    fn gauss_newton_reports_contradictions() {
        let residuals = |x: &Vector| {
            (
                Vector::from_values(vec![x[0] - 1.0, x[0] - 2.0]),
                Matrix::from_rows(2, 1, vec![1.0, 1.0]),
            )
        };
        let weights = Vector::from_values(vec![1.0]);
        let result = GaussNewton::solve(residuals, Vector::zeros(1), &weights, 1e-12, 1e-10);
        assert_eq!(result.err(), Some(SolveError::NotConverged));
    }

    #[test]
    fn gauss_newton_with_a_vanishing_jacobian_is_singular() {
        let residuals = |_: &Vector| (Vector::from_values(vec![1.0]), Matrix::zeros(1, 1));
        let weights = Vector::from_values(vec![1.0]);
        let result = GaussNewton::solve(residuals, Vector::zeros(1), &weights, 1e-12, 1e-10);
        assert_eq!(result.err(), Some(SolveError::Singular));
    }

    #[test]
    fn least_squares_fits_a_line() {
        let a = Matrix::from_rows(3, 2, vec![1.0, 0.0, 1.0, 1.0, 1.0, 2.0]);
        let b = Vector::from_values(vec![1.0, 3.0, 5.0]);
        let x = LeastSquares::solve(&a, &b).expect("full rank");
        assert!((x[0] - 1.0).abs() <= 1e-14 && (x[1] - 2.0).abs() <= 1e-14);
    }

    #[test]
    fn least_squares_rejects_dependent_columns() {
        let a = Matrix::from_rows(3, 2, vec![1.0, 2.0, 1.0, 2.0, 1.0, 2.0]);
        let b = Vector::from_values(vec![1.0, 2.0, 3.0]);
        assert_eq!(LeastSquares::solve(&a, &b).err(), Some(SolveError::Singular));
    }
}
