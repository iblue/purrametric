//! The objective of the projection that makes a cap: the squared norm of the second derivatives of the difference
//! between a patch and its raised frame, and its minimization under the constraints of the cap.
//!
//! A cap is the family of patches nearest to the frames of its fan in curvature among those that meet the constraints
//! (the outer layers of control points, the limit point at V, the common quartic spokes, the G1 identity). With P the
//! patch of a cell and T its raised frame, the objective is the sum over the cells of
//!
//! ∫∫ |δ_uu|² + 2 |δ_uv|² + |δ_vv|²,   δ = P − T,
//!
//! over the unit square: the squared norm of the Hessian of the difference, which is zero where the cap and its frames
//! differ by a function that is affine in the parameters. For the control points of a patch of degree 5 × 5 it is the
//! quadratic form δᵀ (G₂ ⊗ G₀ + 2 G₁ ⊗ G₁ + G₀ ⊗ G₂) δ, with Gᵢ the Gram matrix of the i-th derivatives of the Bernstein
//! basis ([`bernstein_derivative_gram`]) and ⊗ the product with the index j · 6 + l of the control point (j along u, l
//! along v).
//!
//! The control points of all cells are an affine function r = A z + B t of the free unknowns z (the coordinates in the
//! null space of the constraints) and of the entries t of the frames; the raised frames are T t. The objective is
//! minimized over z by the reduced normal equations (Aᵀ Q A) z = − Aᵀ Q (B − T) t. Their matrix is positive definite:
//! a free direction along which the form vanishes would be a patch with vanishing second derivatives (affine in u and v)
//! whose outer layers are zero, and that patch is zero.

use pm_numerics::{Matrix, bernstein_derivative_gram, binomial};

use crate::frame::{CAP_DEGREE, CAP_ORDER, PATCH_POINTS};

/// The order of the derivatives whose squared norm a cap minimizes: the second, the curvature of a patch.
pub(crate) const CURVATURE_ORDER: usize = 2;

/// The product of two Gram matrices of one variable as a form on the control points of a patch: entry
/// ((j, l), (j′, l′)) is `along_u`(j, j′) · `along_v`(l, l′), the control point (j, l) at the index j · 6 + l. It is the
/// integral of the products of the two functions of u and v that the matrices belong to.
///
/// # Preconditions
/// Both matrices are square of order [`CAP_ORDER`].
///
/// # Cost
/// O(36²).
pub(crate) fn product_form(along_u: &Matrix, along_v: &Matrix) -> Matrix {
    let mut form = Matrix::zeros(PATCH_POINTS, PATCH_POINTS);
    for j in 0..CAP_ORDER {
        for l in 0..CAP_ORDER {
            for j2 in 0..CAP_ORDER {
                for l2 in 0..CAP_ORDER {
                    form[(j * CAP_ORDER + l, j2 * CAP_ORDER + l2)] = along_u[(j, j2)] * along_v[(l, l2)];
                }
            }
        }
    }
    form
}

/// The form of the squared norm of the derivatives of order `order` of a patch: Σᵢ binom(a, i) G_{a−i} ⊗ Gᵢ for
/// a = `order`, the integral of Σᵢ binom(a, i) |∂ᵤᵃ⁻ⁱ ∂ᵥⁱ δ|² over the unit square for the control points δ.
///
/// # Preconditions
/// `order` ≤ [`CAP_DEGREE`].
///
/// # Cost
/// O(36²) per order after the derivative Gram matrices of degree 5, which take O(5³) each.
pub(crate) fn derivative_form(order: usize) -> Matrix {
    let gram: Vec<Matrix> = (0..=order).map(|i| bernstein_derivative_gram(CAP_DEGREE, i)).collect();
    let mut form = Matrix::zeros(PATCH_POINTS, PATCH_POINTS);
    for i in 0..=order {
        form = form.plus(&product_form(&gram[order - i], &gram[i]), binomial(order, i));
    }
    form
}

/// The form of the objective of a cap: the squared norm of the second derivatives of the difference of a patch from its
/// raised frame, ∫∫ |δ_uu|² + 2 |δ_uv|² + |δ_vv|².
///
/// # Cost
/// As for [`derivative_form`].
pub(crate) fn curvature_form() -> Matrix {
    derivative_form(CURVATURE_ORDER)
}

/// The blocks of 36 rows of `stacked`, each replaced by `form` times it.
///
/// # Preconditions
/// `form` is of order 36; `stacked` has a multiple of 36 rows.
pub(crate) fn weigh_by_cells(form: &Matrix, stacked: &Matrix) -> Matrix {
    let mut weighted = Matrix::zeros(stacked.rows(), stacked.columns());
    for first in (0..stacked.rows()).step_by(PATCH_POINTS) {
        for p in 0..PATCH_POINTS {
            for q in 0..PATCH_POINTS {
                let weight = form[(p, q)];
                for c in 0..stacked.columns() {
                    weighted[(first + p, c)] += weight * stacked[(first + q, c)];
                }
            }
        }
    }
    weighted
}

/// The reduced normal equations of the minimization of Σ over the cells of rᵀ Q r for the control points r = A z + d t of
/// all cells: the matrix Aᵀ Q A and the right side Aᵀ Q d, so that the minimizer solves (Aᵀ Q A) z = − (Aᵀ Q d) t.
///
/// # Parameters
/// - `form`: Q, the form of one patch.
/// - `free`: A, the control points of every cell stacked (36 rows per cell), per unit of each free unknown.
/// - `data`: d, the control points of every cell at z = 0, one column per entry of the frames.
///
/// # Preconditions
/// `free` and `data` have the same number of rows, a multiple of 36.
///
/// # Cost
/// O(points · unknowns²).
pub(crate) fn normal_equations(form: &Matrix, free: &Matrix, data: &Matrix) -> (Matrix, Matrix) {
    let free_transposed = free.transposed();
    let normal = free_transposed.times(&weigh_by_cells(form, free));
    let right = free_transposed.times(&weigh_by_cells(form, data));
    (normal, right)
}

/// The solution z of (Aᵀ Q A) z = − (Aᵀ Q d) t for every column of t: the coefficients of the free unknowns in the
/// entries of the frames.
///
/// # Parameters
/// - `normal`: the matrix of the equations, symmetric and positive definite.
/// - `right`: the right side, one column per entry of the frames.
///
/// # Preconditions
/// `normal` is positive definite: the form is a norm on the free directions, which the construction of a cap establishes.
///
/// # Cost
/// O(unknowns³) for the factorization and O(unknowns² · entries) for the solves.
pub(crate) fn solve_normal(normal: &Matrix, right: &Matrix) -> Matrix {
    let cholesky = normal
        .cholesky()
        .expect("the reduced normal equations are positive definite: the form is a norm on the free directions");
    let mut solution = Matrix::zeros(normal.rows(), right.columns());
    for column in 0..right.columns() {
        let mut y: Vec<f64> = (0..normal.rows()).map(|row| -right[(row, column)]).collect();
        cholesky.solve_in_place(&mut y);
        for (row, value) in y.into_iter().enumerate() {
            solution[(row, column)] = value;
        }
    }
    solution
}

/// The coefficients of the free unknowns of the cap in the entries of the frames: the minimizer of the objective of a cap.
///
/// # Parameters
/// - `free`: A, the control points of every cell stacked (36 rows per cell), per unit of each free unknown.
/// - `given`: the control points of every cell at z = 0, one column per entry of the frames.
/// - `raised`: the control points of the raised frames, of the size of `given`.
///
/// # Returns
/// The matrix Z with z = Z t: one row per free unknown, one column per entry of the frames.
///
/// # Preconditions
/// As for [`normal_equations`] and [`solve_normal`].
///
/// # Cost
/// O(points · unknowns²) for the products and O(unknowns³) for the decomposition.
pub(crate) fn minimize(free: &Matrix, given: &Matrix, raised: &Matrix) -> Matrix {
    let (normal, right) = normal_equations(&curvature_form(), free, &given.plus(raised, -1.0));
    solve_normal(&normal, &right)
}
