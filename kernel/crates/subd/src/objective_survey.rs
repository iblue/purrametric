//! The objectives of the projection of a cap that the survey of the objectives compares: test code, not part of the
//! kernel. The objective of a cap is [`Objective::Difference`] of order 2; the others are alternatives that the survey
//! measures against it.
//!
//! An objective is a list of criteria that are minimized one after the other: the first over all caps that meet the
//! constraints, and, where its minimizers are more than one (an affine space), the next over those, and so on. A
//! criterion is a quadratic form on the control points of a patch that acts on the difference δ = P − T of the patch P
//! from its raised frame T, or on the patch itself.

use pm_numerics::Matrix;

use crate::cap::{CapTable, Projection};
use crate::frame::{CAP_ORDER, OUTER_LAYERS, PATCH_POINTS};
use crate::objective::{derivative_form, normal_equations, product_form, solve_normal};

/// The highest order of the derivatives of a criterion: the third, the jerk of a patch.
pub(crate) const DERIVATIVE_ORDER_MAX: usize = 3;

/// The index, in both directions, of the layer of control points beside the outer layers: the layer on which the second
/// derivative across an outer side depends besides the outer layers.
const SECOND_DERIVATIVE_LAYER: usize = CAP_ORDER - OUTER_LAYERS - 1;

/// One quadratic criterion on the 36 control points of a cap patch: the form δᵀ Q δ of the difference δ of the patch from
/// its raised frame, or the form Pᵀ Q P of the patch.
///
/// Invariants: `form` is symmetric positive semidefinite of order 36, with the control point (j, l) at the index
/// j · 6 + l. Established by the constructors.
#[derive(Clone, Debug)]
pub(crate) struct Criterion {
    form: Matrix,
    on_difference: bool,
}

impl Criterion {
    /// The squared norm of the derivatives of order `order` of the difference of the patch from its raised frame, or of
    /// the patch: [`derivative_form`]. Order 0 is the squared distance.
    ///
    /// # Preconditions
    /// `order` ≤ [`DERIVATIVE_ORDER_MAX`].
    pub(crate) fn derivatives(order: usize, on_difference: bool) -> Criterion {
        assert!(
            order <= DERIVATIVE_ORDER_MAX,
            "the criterion of the derivatives of order {order}: at most {DERIVATIVE_ORDER_MAX}"
        );
        Criterion {
            form: derivative_form(order),
            on_difference,
        }
    }

    /// The squared distance from the raised frame in the norm with the Gram matrix `gram` of one direction in both:
    /// δᵀ (G ⊗ G) δ. With the Gram matrix of the Bernstein basis it is the criterion of order 0.
    ///
    /// # Preconditions
    /// `gram` is symmetric and positive definite of order [`CAP_ORDER`].
    pub(crate) fn weighted_distance(gram: &Matrix) -> Criterion {
        Criterion {
            form: product_form(gram, gram),
            on_difference: true,
        }
    }

    /// The squared distance of the control points of the layer beside the outer layers, in both directions, from those
    /// of the raised frame: the sum of the squares of the lengths of the differences of the points (j, l) with j or l
    /// equal to the index of that layer. A point with both indices equal to it counts once.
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

    /// The form of the criterion: Q of δᵀ Q δ or Pᵀ Q P.
    pub(crate) fn form(&self) -> &Matrix {
        &self.form
    }

    /// Whether the criterion acts on the difference of the patch from its raised frame (true) or on the patch.
    pub(crate) fn on_difference(&self) -> bool {
        self.on_difference
    }
}

/// An objective of the projection: the criteria that are minimized one after the other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Objective {
    /// The squared norm of the derivatives of order a of the difference of the patch from its raised frame: the squared
    /// distance (a = 0), the slope (1), the curvature (2, the objective of a cap) or the jerk (3).
    Difference(usize),
    /// The energy of the patch itself: the squared norm of its derivatives of order a (2 or 3). The frames enter only
    /// through the constraints.
    Energy(usize),
    /// First the squared distance of the layer beside the outer layers from that of the raised frame, then, among the
    /// patches that minimize it, the energy of the third derivatives.
    Layered,
}

/// The objectives of the survey, in the order of its tables: the norms of the derivatives of the difference of orders 0
/// to 3, the energies of orders 2 and 3, and the layered objective.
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

/// The result of a minimization: the free unknowns as a linear function of the entries of the frames, and what tells
/// whether the minimizer is unique.
#[derive(Clone, Debug)]
pub(crate) struct Minimum {
    /// One row per free unknown, one column per entry of the frames: z = `coefficients` · t.
    pub(crate) coefficients: Matrix,
    /// The matrix Aᵀ Q A of the reduced normal equations of the last criterion that was minimized, over the freedom the
    /// criteria before it left. It is positive definite where the minimizer is unique.
    pub(crate) hessian: Matrix,
    /// The dimension of the freedom the first criterion leaves to the second; `None` for an objective of one criterion.
    pub(crate) freedom_after_first: Option<usize>,
}

/// The coefficients of the minimizer of the criteria in turn.
///
/// The first criterion is minimized over all free unknowns z; where its matrix Aᵀ Q A is singular, the minimizers are an
/// affine space z = z₁ + K y, K an orthonormal basis of the null space of the matrix, and the next criterion is
/// minimized over y, and so on. The last criterion has to have a unique minimizer over what is left.
///
/// # Parameters
/// - `criteria`: the criteria, in the order they are minimized; not empty.
/// - `free`: A, the control points of every cell stacked (36 rows per cell), per unit of each free unknown.
/// - `given`: the control points of every cell at z = 0, one column per entry of the frames.
/// - `raised`: the control points of the raised frames, of the size of `given`; a criterion on the difference reads
///   `given` − `raised`, one on the patch reads `given`.
///
/// # Preconditions
/// The matrix of the last criterion is positive definite on the freedom that is left.
pub(crate) fn minimize_in_turn(criteria: &[Criterion], free: &Matrix, given: &Matrix, raised: &Matrix) -> Minimum {
    assert!(!criteria.is_empty(), "an objective has at least one criterion");
    let difference = given.plus(raised, -1.0);
    // The freedom left by the criteria so far, as the columns of `basis` in the coordinates z (None: all of them), and
    // the minimizer found so far.
    let mut basis: Option<Matrix> = None;
    let mut found = Matrix::zeros(free.columns(), given.columns());
    let mut freedom_after_first = None;
    for (index, criterion) in criteria.iter().enumerate() {
        let stage_free = match &basis {
            Some(basis) => free.times(basis),
            None => free.clone(),
        };
        let data = if criterion.on_difference() { &difference } else { given };
        let (normal, right) = normal_equations(criterion.form(), &stage_free, &data.plus(&free.times(&found), 1.0));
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
        let solution = solve_normal(&definite, &right);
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

/// The table of the cap of `projection` for `objective`, and what the minimization found.
pub(crate) fn table(projection: &Projection, objective: Objective) -> (CapTable, Minimum) {
    let minimum = minimize_in_turn(
        &objective.criteria(),
        projection.free(),
        projection.given(),
        projection.raised(),
    );
    (projection.table_of(&minimum.coefficients), minimum)
}
