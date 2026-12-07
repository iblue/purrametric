//! The objectives of the projection that makes a cap: quadratic criteria on the control points of a patch, and the
//! minimization of one criterion, or of several in turn, under the constraints of the cap.
//!
//! A cap is the family of patches nearest to the frames of its fan among those that meet the constraints (the outer
//! layers of control points, the limit point at V, the common quartic spokes, the G1 identity). What "nearest" means is
//! the objective: a sum over the cells of one quadratic form of the 36 control points of the patch of the cell. Every
//! form here is a norm of derivatives. The integral over the unit square of the squared partial derivatives of order a
//! of a polynomial surface δ of degree 5 × 5 is
//!
//! Σᵢ binom(a, i) ∫∫ |∂ᵤᵃ⁻ⁱ ∂ᵥⁱ δ|² = δᵀ (Σᵢ binom(a, i) G_{a−i} ⊗ Gᵢ) δ,
//!
//! Gᵢ the Gram matrix of the i-th derivatives of the Bernstein basis ([`bernstein_derivative_gram`]) and ⊗ the product
//! with the index j · 6 + l of the control point (j along u, l along v). The form acts on the difference δ = P − T of the
//! patch P from its raised frame T, or on P itself.
//!
//! The control points of all cells are an affine function r = A z + B t of the free unknowns z (the coordinates in the
//! null space of the constraints) and of the entries t of the frames. A criterion Q minimizes rᵀ Q r over z, which gives
//! the reduced normal equations (Aᵀ Q A) z = − Aᵀ Q B t. If the matrix Aᵀ Q A of the equations is singular, the
//! criterion has more than one minimizer, an affine space of them, and the next criterion is minimized over that space.

use pm_numerics::{Matrix, bernstein_derivative_gram, binomial};

use crate::frame::{CAP_DEGREE, CAP_ORDER, PATCH_POINTS};

/// The highest order of the derivatives of a criterion: the third, the jerk of a patch.
pub(crate) const DERIVATIVE_ORDER_MAX: usize = 3;

/// One quadratic criterion on the 36 control points of a cap patch: the form δᵀ Q δ of the difference δ of the patch from
/// its raised frame, or the form Pᵀ Q P of the patch.
///
/// Invariants: `form` is symmetric positive semidefinite of order 36, with the control point (j, l) at the index
/// j · 6 + l. Established by the constructors.
///
/// # Cost
/// 36 × 36 entries.
#[derive(Clone, Debug)]
pub(crate) struct Criterion {
    form: Matrix,
    on_difference: bool,
}

impl Criterion {
    /// The norm of the derivatives of order `order` of the difference of the patch from its raised frame, or of the
    /// patch: Σᵢ binom(a, i) G_{a−i} ⊗ Gᵢ for a = `order`. Order 0 is the squared distance.
    ///
    /// # Parameters
    /// - `order`: a, the order of the derivatives.
    /// - `on_difference`: whether the form acts on the difference from the raised frame (a distance from the frame in
    ///   the norm of the derivatives) or on the patch (its energy).
    ///
    /// # Preconditions
    /// `order` ≤ [`DERIVATIVE_ORDER_MAX`].
    ///
    /// # Cost
    /// O(36²) per order after the derivative Gram matrices of degree 5, which take O(5³) each.
    pub(crate) fn derivatives(order: usize, on_difference: bool) -> Criterion {
        assert!(
            order <= DERIVATIVE_ORDER_MAX,
            "the criterion of the derivatives of order {order}: at most {DERIVATIVE_ORDER_MAX}"
        );
        let gram: Vec<Matrix> = (0..=order).map(|i| bernstein_derivative_gram(CAP_DEGREE, i)).collect();
        let mut form = Matrix::zeros(PATCH_POINTS, PATCH_POINTS);
        for i in 0..=order {
            Criterion::add_product(&mut form, binomial(order, i), &gram[order - i], &gram[i]);
        }
        Criterion { form, on_difference }
    }

    /// The squared distance of the patch from its raised frame, ∫∫ |P − T|²: the objective of a cap.
    ///
    /// # Cost
    /// As for [`Criterion::derivatives`].
    pub(crate) fn squared_distance() -> Criterion {
        Criterion::derivatives(0, true)
    }

    /// The form of the criterion: Q of δᵀ Q δ or Pᵀ Q P, with the control point (j, l) at the index j · 6 + l.
    pub(crate) fn form(&self) -> &Matrix {
        &self.form
    }

    /// Whether the criterion acts on the difference of the patch from its raised frame (true) or on the patch.
    pub(crate) fn on_difference(&self) -> bool {
        self.on_difference
    }

    /// Adds `weight` times the product of `along_u` and `along_v` to `form`: entry ((j, l), (j′, l′)) gets
    /// `weight` · `along_u`(j, j′) · `along_v`(l, l′).
    fn add_product(form: &mut Matrix, weight: f64, along_u: &Matrix, along_v: &Matrix) {
        for j in 0..CAP_ORDER {
            for l in 0..CAP_ORDER {
                for j2 in 0..CAP_ORDER {
                    for l2 in 0..CAP_ORDER {
                        form[(j * CAP_ORDER + l, j2 * CAP_ORDER + l2)] += weight * along_u[(j, j2)] * along_v[(l, l2)];
                    }
                }
            }
        }
    }
}

/// The result of a minimization: the free unknowns as a linear function of the entries of the frames, and what tells
/// whether the minimizer is unique.
#[derive(Clone, Debug)]
pub(crate) struct Minimum {
    /// One row per free unknown, one column per entry of the frames: z = `coefficients` · t.
    pub(crate) coefficients: Matrix,
    /// The matrix Aᵀ Q A of the reduced normal equations of the last criterion that was minimized, over the freedom the
    /// criteria before it left. It is positive definite where the minimizer is unique.
    #[cfg_attr(
        not(test),
        expect(dead_code, reason = "read by the survey of the objectives, which runs in tests")
    )]
    pub(crate) hessian: Matrix,
    /// The dimension of the freedom the first criterion leaves to the second; `None` for an objective of one criterion.
    #[cfg_attr(
        not(test),
        expect(dead_code, reason = "read by the survey of the objectives, which runs in tests")
    )]
    pub(crate) freedom_after_first: Option<usize>,
}

/// The blocks of 36 rows of `stacked`, each replaced by `form` times it.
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

/// The coefficients of the minimizer of the criteria in turn.
///
/// The control points of all cells are r = A z + B t, with `free` for A and, for B, `given` (the control points as a
/// function of the frames at z = 0) for a criterion on the patch and `given` − `raised` for a criterion on the
/// difference from the raised frames. The first criterion is minimized over all z; where its matrix Aᵀ Q A is singular,
/// the minimizers are an affine space z = z₁ + K y, K an orthonormal basis of the null space of the matrix, and the next
/// criterion is minimized over y, and so on. The last criterion has to have a unique minimizer over what is left.
///
/// # Parameters
/// - `criteria`: the criteria, in the order they are minimized; not empty.
/// - `free`: A, the control points of every cell stacked (36 rows per cell), per unit of each free unknown.
/// - `given`: the control points of every cell at z = 0, one column per entry of the frames.
/// - `raised`: the control points of the raised frames, of the size of `given`.
///
/// # Returns
/// The coefficients of z in the entries of the frames, the matrix of the last stage, and the freedom after the first.
///
/// # Preconditions
/// `free` has as many rows as `given` and `raised`, a multiple of 36; the matrix of the last criterion is positive
/// definite on the freedom that is left (the criterion is a norm there), which the construction of a cap establishes.
///
/// # Cost
/// O(points · unknowns²) for the products and O(unknowns³) per criterion for the decompositions.
pub(crate) fn minimize(criteria: &[Criterion], free: &Matrix, given: &Matrix, raised: &Matrix) -> Minimum {
    assert!(!criteria.is_empty(), "an objective has at least one criterion");
    let entries = given.columns();
    let difference = given.plus(raised, -1.0);
    // The freedom left by the criteria so far, as the columns of `basis` in the coordinates z (None: all of them), and
    // the minimizer found so far.
    let mut basis: Option<Matrix> = None;
    let mut found = Matrix::zeros(free.columns(), entries);
    let mut freedom_after_first = None;
    for (index, criterion) in criteria.iter().enumerate() {
        let stage_free = match &basis {
            Some(basis) => free.times(basis),
            None => free.clone(),
        };
        let data = if criterion.on_difference() { &difference } else { given };
        let stage_given = data.plus(&free.times(&found), 1.0);
        let stage_free_transposed = stage_free.transposed();
        let normal = stage_free_transposed.times(&weigh_by_cells(criterion.form(), &stage_free));
        let right = stage_free_transposed.times(&weigh_by_cells(criterion.form(), &stage_given));
        let last = index + 1 == criteria.len();
        let null_space = normal.orthonormal_null_space();
        assert!(
            !last || null_space.columns() == 0,
            "the last criterion has {} directions of the freedom that it does not decide: its minimizer is not unique",
            null_space.columns()
        );
        // The matrix of the equations plus the projector on its null space is positive definite. For a right side in
        // the range of the matrix, which the normal equations of a least squares problem have, its solution has no
        // component in the null space, so it solves the equations themselves.
        let definite = if null_space.columns() > 0 {
            normal.plus(&null_space.times(&null_space.transposed()), 1.0)
        } else {
            normal.clone()
        };
        let cholesky = definite
            .cholesky()
            .expect("a semidefinite matrix plus the projector on its null space is positive definite");
        let mut solution = Matrix::zeros(normal.rows(), entries);
        for column in 0..entries {
            let mut y: Vec<f64> = (0..normal.rows()).map(|row| -right[(row, column)]).collect();
            cholesky.solve_in_place(&mut y);
            for (row, value) in y.into_iter().enumerate() {
                solution[(row, column)] = value;
            }
        }
        found = match &basis {
            Some(basis) => found.plus(&basis.times(&solution), 1.0),
            None => found.plus(&solution, 1.0),
        };
        if last || null_space.columns() == 0 {
            if !last {
                freedom_after_first.get_or_insert(0);
            }
            return Minimum {
                coefficients: found,
                hessian: normal,
                freedom_after_first,
            };
        }
        freedom_after_first.get_or_insert(null_space.columns());
        basis = Some(match basis {
            Some(basis) => basis.times(&null_space),
            None => null_space,
        });
    }
    unreachable!("the loop returns at its last criterion")
}

#[cfg(test)]
pub(crate) use survey::{OBJECTIVES, Objective};

/// The objectives that the survey of the objectives measures beside the objective of a cap.
#[cfg(test)]
mod survey {
    use super::*;
    use crate::frame::OUTER_LAYERS;

    /// The index, in both directions, of the layer of control points beside the outer layers: the layer on which the
    /// second derivative across an outer side depends besides the outer layers.
    const SECOND_DERIVATIVE_LAYER: usize = CAP_ORDER - OUTER_LAYERS - 1;

    impl Criterion {
        /// The squared distance from the raised frame in the norm with the Gram matrix `gram` of one direction in both:
        /// δᵀ (G ⊗ G) δ. With the Gram matrix of the Bernstein basis it is [`Criterion::squared_distance`].
        ///
        /// # Preconditions
        /// `gram` is symmetric and positive definite of order [`CAP_ORDER`].
        pub(crate) fn weighted_distance(gram: &Matrix) -> Criterion {
            let mut form = Matrix::zeros(PATCH_POINTS, PATCH_POINTS);
            Criterion::add_product(&mut form, 1.0, gram, gram);
            Criterion {
                form,
                on_difference: true,
            }
        }

        /// The squared distance of the control points of the layer beside the outer layers, in both directions, from
        /// those of the raised frame: the sum of the squares of the lengths of the differences of the points (j, l)
        /// with j or l equal to the index of that layer. A point with both indices equal to it counts once.
        pub(crate) fn second_derivative_layer() -> Criterion {
            let mut form = Matrix::zeros(PATCH_POINTS, PATCH_POINTS);
            for j in 0..CAP_ORDER {
                for l in 0..CAP_ORDER {
                    if j == SECOND_DERIVATIVE_LAYER || l == SECOND_DERIVATIVE_LAYER {
                        let at = j * CAP_ORDER + l;
                        form[(at, at)] = 1.0;
                    }
                }
            }
            Criterion {
                form,
                on_difference: true,
            }
        }
    }

    /// An objective of the projection: the criteria that are minimized one after the other.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(crate) enum Objective {
        /// The norm of the derivatives of order a of the difference of the patch from its raised frame: the squared
        /// distance (a = 0, the objective of a cap), the slope (1), the curvature (2) or the jerk (3).
        Difference(usize),
        /// The energy of the patch itself: the norm of its derivatives of order a (2 or 3). The frames enter only
        /// through the constraints.
        Energy(usize),
        /// First the squared distance of the layer beside the outer layers from that of the raised frame, then, among
        /// the patches that minimize it, the energy of the third derivatives.
        Layered,
    }

    /// The objectives of the survey, in the order of its tables: the squared distance (the objective of a cap), the norms of
    /// the derivatives of the difference of orders 1 to 3, the energies of orders 2 and 3, and the layered objective.
    pub(crate) const OBJECTIVES: [Objective; 7] = [
        Objective::Difference(0),
        Objective::Difference(1),
        Objective::Difference(2),
        Objective::Difference(3),
        Objective::Energy(2),
        Objective::Energy(3),
        Objective::Layered,
    ];

    impl Objective {
        /// The criteria of the objective, in the order they are minimized.
        ///
        /// # Preconditions
        /// The order of a derivative is at most [`DERIVATIVE_ORDER_MAX`].
        pub(crate) fn criteria(self) -> Vec<Criterion> {
            match self {
                Objective::Difference(order) => vec![Criterion::derivatives(order, true)],
                Objective::Energy(order) => vec![Criterion::derivatives(order, false)],
                Objective::Layered => vec![
                    Criterion::second_derivative_layer(),
                    Criterion::derivatives(DERIVATIVE_ORDER_MAX, false),
                ],
            }
        }
    }
}
