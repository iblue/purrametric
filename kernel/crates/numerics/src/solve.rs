//! Solvers for systems of equations: Newton for small square systems, Gauss-Newton with minimal norm for over- and
//! underdetermined systems of many equations, and linear least squares.
//!
//! No solver uses threads, and every reduction runs in index order, so that the iterates are the same on every
//! platform.
//!
//! Comparisons with operators: residuals and steps against the targets of the solver and values against its bounds.
//! This is the arithmetic of the iteration; its result carries the accuracy reached, and the caller decides with that.

use pm_trace::{Counter, Trace};

use crate::linalg::{Cholesky, Matrix, SINGULAR_PIVOT, SymmetricEnvelope, Vector, max_abs};
use crate::{LowerBound, Range, UpperBound};

/// How a solver failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SolveError {
    /// The maximal number of steps was reached, or no step improved any more.
    NotConverged,
    /// The Jacobian or the system of equations is singular.
    Singular,
    /// The start is not a point the caller holds ([`Newton::solve_held`]): no iterate is taken from it.
    Unheld,
    /// The minimum sought by [`Newton::minimize`] lies beyond its bounds: at the last iterate some unknown lies on a
    /// bound with the gradient pointing out of the box across it beyond the target, and the gradient of every other
    /// unknown is below the target. No failure to converge: the iterate is the minimum within the bounds (the
    /// condition of a minimum on a bound to first order), e.g. the foot of a point on the rim of a region whose nearest
    /// point of the surface lies beyond it. Only for a system that is the gradient of a function to minimize; the
    /// solves of general equations ([`Newton::solve`] and its kin) end held on a bound with
    /// [`SolveError::NotConverged`], as their equations say nothing about which side of a bound is lower.
    Beyond,
}

/// Where the minimum of a function within a box that Newton found lies ([`Newton::minimum_from`]), with the point
/// `P` there.
///
/// Invariant: a point that is [`Minimum::OnBounds`] lies on a bound in some unknown. Established by the solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Minimum<P> {
    /// A stationary point: every component of the gradient below the target, also of an unknown on a bound.
    Stationary(P),
    /// The minimum within the bounds, on them: some unknown on a bound with the gradient pointing out of the box across
    /// it beyond the target, the function falling further beyond, and the gradient of every other unknown below the
    /// target ([`SolveError::Beyond`] where only a stationary point is asked for).
    OnBounds(P),
}

impl<P> Minimum<P> {
    /// The point, wherever it lies.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Minimum;
    ///
    /// assert_eq!(Minimum::OnBounds(2.0).point(), 2.0);
    /// assert_eq!(Minimum::Stationary(1.0).point(), 1.0);
    /// ```
    pub fn point(self) -> P {
        match self {
            Minimum::Stationary(p) | Minimum::OnBounds(p) => p,
        }
    }

    /// The point of a stationary minimum.
    ///
    /// # Errors
    /// [`SolveError::Beyond`] where the minimum lies on the bounds.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Minimum, SolveError};
    ///
    /// assert_eq!(Minimum::Stationary(1.0).or_beyond(), Ok(1.0));
    /// assert_eq!(Minimum::OnBounds(2.0).or_beyond(), Err(SolveError::Beyond));
    /// ```
    pub fn or_beyond(self) -> Result<P, SolveError> {
        match self {
            Minimum::Stationary(p) => Ok(p),
            Minimum::OnBounds(_) => Err(SolveError::Beyond),
        }
    }

    /// The same place with the point mapped by `f`, e.g. from the unknowns of a solve to a place in a plane.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Minimum;
    ///
    /// assert_eq!(Minimum::OnBounds([2.0, 1.0]).map(|[x, y]| x + y), Minimum::OnBounds(3.0));
    /// ```
    pub fn map<Q>(self, f: impl FnOnce(P) -> Q) -> Minimum<Q> {
        match self {
            Minimum::Stationary(p) => Minimum::Stationary(f(p)),
            Minimum::OnBounds(p) => Minimum::OnBounds(f(p)),
        }
    }
}

/// Most steps of each phase of Gauss-Newton: of restoring, and of sliding towards the anchor.
///
/// The slides converge linearly, and every kept full slide at least halves the remaining way to the closest solution
/// ([`GN_SLIDE_RATIO`]); one that has to be shorter lets the next begin at twice its length, so they come back to full
/// ones. From the farthest an anchor can lie, across the model space ([`crate::MODEL_EXTENT`], about 2¹⁹ mm), down to
/// the target of a sketch ([`crate::CONSTRAINT_TARGET`], about 2⁻²⁷ mm) that takes at most log₂(`MODEL_EXTENT` /
/// `CONSTRAINT_TARGET`) ≈ 46 halvings; 60 leaves room for slides that had to be shrunk. Restoring converges
/// quadratically near a solution, like Newton ([`NEWTON_MAX_STEPS`]), and needs far fewer steps; it shares the limit,
/// so that one constant bounds the work per phase. Depends on the model space and the constraint target: a larger ratio
/// of the two needs more steps.
pub const GN_MAX_STEPS: usize = 60;

/// Damping λ of Gauss-Newton relative to the largest diagonal entry of J·W⁻¹·Jᵀ, once every equation whose gradient is
/// longer than 1 in the weighted norm is divided by that length.
///
/// Residuals and unknowns share a unit, so 1 is what the residual of an equation changes by where an unknown moves by
/// as much. It is far more where a lever acts, e.g. thousands for the distance of a point from the extension of a short
/// line. Damping relative to such an equation would hold back what others say nearly alike, step after step. A shorter
/// gradient stays: an equation that changes nothing at first order, as at a maximum, has one of rounding alone, whose
/// direction means nothing.
///
/// Without damping the matrix is singular for redundant but consistent equations (e.g. a sketch constrained twice the
/// same way), and its Cholesky decomposition fails when a pivot is at most [`SINGULAR_PIVOT`] (about 1.4·10⁻¹⁴) times
/// the largest. The damping raises every pivot to at least λ: four orders of magnitude above `SINGULAR_PIVOT`, so that
/// the decomposition succeeds even where rounding makes the undamped matrix slightly indefinite. Upwards it is bounded
/// by how much it shifts a step: along a direction whose eigenvalue σ is near the largest, the damped step leaves the
/// share λ / (σ + λ) ≈ 10⁻¹⁰ of the residual, so that one step from a residual of 100 mm (a large drag in a sketch)
/// lands at 10⁻⁸ mm, the order of [`crate::CONSTRAINT_TARGET`]; the next step removes the rest. Directions with an
/// eigenvalue below λ count as redundant and are hardly moved: equations whose gradients differ by an angle of less
/// than about 10⁻⁵. Depends on `SINGULAR_PIVOT` (the lower bound) and on the ratio of the constraint target to the
/// largest residual (the upper bound).
pub const GN_DAMPING: f64 = 1e-10;

/// Weight of what a drag pulls in a solve of constraints with [`GaussNewton::solve`] (the coordinates of a dragged
/// point of a sketch, the grab point of a dragged component of an assembly); every other unknown has the weight 1.
///
/// The solver seeks the solution closest to the anchors in the weighted norm, what is dragged at its target and every
/// other unknown where it is, so a heavy unknown stays near its target and the rest follows it instead of holding it
/// back. 10⁴ leaves the dragged unknown behind its target by about 10⁻⁴ of how far an unknown that follows it moves,
/// below what a user sees, while the system stays well conditioned (the weights enter the matrix of the step as their
/// inverses, so 10⁴ costs four of the sixteen digits of `f64`).
pub const DRAG_WEIGHT: f64 = 1e4;

/// Factor by which a step shrinks when it does not make the largest residual smaller (and a slide when it is not
/// kept). Used by Newton too.
///
/// Halving is the usual backtracking: a smaller factor would give up more of a step that was only somewhat too long,
/// a larger one would need more evaluations to shorten a step that was far too long. A multiplication by 1/2 is exact
/// in binary floating point, so the shrunk steps are the same on every platform without adding rounding.
/// Together with [`GN_MAX_SHRINKS`] it fixes the shortest step tried.
pub const GN_SHRINK: f64 = 0.5;

/// Most shrinkings of one step. After them ([`GN_SHRINK`]³⁰ ≈ 10⁻⁹) the step changes practically nothing. Used by
/// Newton too.
pub const GN_MAX_SHRINKS: usize = 30;

/// The largest part of the residuals at the start that [`GaussNewton::follow`] takes back at once.
///
/// Every part ends where the solution it started from moves least to, and what moves least over a long way is not what
/// moves least in every moment: a segment turned by an angle w at once gives up the share w² / (1 + w²) of its length,
/// turned in n parts w² / n. A sixteenth keeps a segment turned by a right angle within about a sixth of its length and
/// one turned by 30° within two hundredths. Smaller parts keep it better, at one restoring phase each. A power of two,
/// so that the shares add up exactly.
pub const GN_PART: f64 = 1.0 / 16.0;

/// The smallest part of the residuals [`GaussNewton::follow`] tries before it gives up: a part that small fails only
/// where the solutions end, as for contradicting equations. A power of two as [`GN_PART`], of which it is the sixth
/// half: that many failures in a row, of at most [`GN_PART_STEPS`] steps each, cost less than one restoring phase that
/// fails.
pub const GN_LEAST_PART: f64 = GN_PART / 64.0;

/// Most steps in which a part of [`GaussNewton::follow`] has to be restored, and those a slide of
/// [`GaussNewton::solve`] has before it has to show progress ([`GN_SLIDE_FALL`]). From a start close enough
/// Gauss-Newton converges quadratically: a residual of 1 mm falls to about 10⁻², 10⁻⁴ and 10⁻⁸ mm in three steps, and
/// as many again leave room for first steps that are slower. A part that needs more did not start close to its
/// solution, and what it reaches may be another one.
pub const GN_PART_STEPS: usize = 6;

/// What a step that restores a slide of [`GaussNewton::solve`] leaves at most of the largest residual, from the one
/// after [`GN_PART_STEPS`] on. A slide that ends beside its solutions over a long lever, e.g. the end of a line of
/// metres held along one of half a millimetre, comes back by a share per step before it converges quadratically, and
/// slides short enough to come back at once would be hundreds. Where a step gains less than a half no solution is
/// near, and a shorter slide costs less. With a half per step a residual comes from the size of the model space
/// ([`crate::MODEL_EXTENT`]) to the target of a sketch ([`crate::CONSTRAINT_TARGET`]) within [`GN_MAX_STEPS`].
pub const GN_SLIDE_FALL: f64 = 0.5;

/// Most shrinkings of a step that restores a slide of [`GaussNewton::solve`]. Close to the solutions a step needs none;
/// two, down to a quarter, leave room for a first one that overshoots. A slide whose steps have to be shorter ended too
/// far from the solutions, and a shorter slide costs less than the search for a way back: up to [`GN_MAX_SHRINKS`]
/// evaluations per step.
pub const GN_SLIDE_SHRINKS: usize = 2;

/// Least share of its decrease on flat solutions that a slide of Gauss-Newton must achieve in the squared weighted
/// distance to the anchor. A slide t from x lowers that distance by (2s − s²)·|t|² at scale s if the solutions are
/// flat; on curved solutions Gauss-Newton, which neglects the curvature, overshoots or falls short. A slide with less
/// than half the flat decrease went more than half again too far, and is shrunk. One half is the usual threshold of
/// such a ratio test: every kept full slide at least halves the remaining way to the closest solution.
pub const GN_SLIDE_RATIO: f64 = 0.5;

/// The share of its way towards the anchor below which a slide of [`GaussNewton::solve`] would creep, if it is as short
/// as [`GN_CREEP_REACH`] tells, too, and is not tried: all of the [`GN_MAX_STEPS`] slides together would go less than a
/// tenth of the way. An anchor far beyond solutions that bend makes the share as small without that: a point on a circle
/// that is pulled from far away goes a small share of the way to the anchor, but far on the circle.
pub const GN_CREEP_SHARE: f64 = 1.0 / 1024.0;

/// The largest move of an unknown by a slide that would creep ([`GN_CREEP_SHARE`]), in targets of the solve: for a
/// sketch ([`crate::CONSTRAINT_TARGET`]) 10⁻³ mm, so that all slides together would move it by less than a tenth of a
/// millimetre. No longer slide comes back to solutions that turn within less than that, as where a point at the end of a
/// long arm turns about a sharp bend, and each try costs many evaluations.
pub const GN_CREEP_REACH: f64 = 1e5;

/// The residual a step shows for an exact zero, which has no logarithm: below the smallest normal numbers an iteration
/// reaches, so that it stands for "nothing left" on the axis of the plot.
const RESIDUAL_FLOOR: f64 = 1e-300;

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
/// stack: these systems lie in inner loops, where the heap is not allowed. A signature with vectors of any length
/// would have to allocate per call; the size as a parameter of the type avoids that.
pub enum Newton {}

/// What the system of [`Newton`] is, which decides how a solve that ends held on its bounds failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum System {
    /// General equations: an end held on a bound is a failure to converge.
    Equations,
    /// The gradient of a function to minimize, equation i the derivative by unknown i (each row possibly scaled by a
    /// positive factor), the Jacobian its Hessian: an end held on a bound may be the minimum within the bounds
    /// ([`SolveError::Beyond`]).
    Gradient,
}

impl Newton {
    /// Certify a unique zero near each given approximation using one
    /// preconditioned fixed point map for the entire family.
    ///
    /// For an approximate inverse A of the middle Jacobian, x ↦ x − A f(x)
    /// has derivative I − A J. In row i let b be a bound on |(A f)ᵢ| at the
    /// approximation and q the sum of the absolute derivative bounds weighted
    /// by the radii. If q < rᵢ and b / (rᵢ − q) ≤ s < 1 in every row, the
    /// map contracts on the original box and preserves the box scaled by s.
    /// The contraction also proves A nonsingular, so the fixed point solves f = 0.
    ///
    /// # Parameters
    /// - `residual` encloses f at the approximations.
    /// - `jacobian` encloses ∂fᵢ/∂xⱼ throughout the boxes about them, row i first.
    /// - `radii` gives the half widths rᵢ of those boxes, in the units of the unknowns.
    ///
    /// # Returns
    /// Absolute error bounds for the coordinates of the unique zero in each
    /// box. None if the bounds do not prove existence and uniqueness.
    ///
    /// # Preconditions
    /// One or more unknowns, finite positive radii and a continuously
    /// differentiable system on each closed box.
    ///
    /// # Cost
    /// N solves of size N for the rows of A and O(N³) interval operations.
    /// O(N²) stack space and no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Newton, Range};
    ///
    /// // x² − 2 about x = 1.5, with derivative in [2, 4] on [1, 2].
    /// let error = Newton::certified_error([Range::point(0.25)], [[Range::new(2.0, 4.0)]], [0.5])
    ///     .expect("a contraction");
    /// assert!(error[0].value() < 0.13);
    /// ```
    pub fn certified_error<const N: usize>(
        residual: [Range; N],
        jacobian: [[Range; N]; N],
        radii: [f64; N],
    ) -> Option<[UpperBound; N]> {
        assert!(
            N != 0 && radii.iter().all(|&r| r.is_finite() && r > 0.0),
            "certifying a zero needs a finite positive radius for each unknown"
        );
        if !jacobian.as_flattened().iter().all(|x| (x.lo() + x.hi()).is_finite()) {
            return None;
        }
        let transpose: [[f64; N]; N] = std::array::from_fn(|j| std::array::from_fn(|i| jacobian[i][j].middle()));
        let mut scale = UpperBound::ZERO;
        for i in 0..N {
            let row = solve_small(transpose, std::array::from_fn(|j| f64::from(i == j)))?;
            if !row.iter().all(|x| x.is_finite()) {
                return None;
            }
            let product =
                |column: [Range; N]| (0..N).fold(Range::point(0.0), |sum, j| sum.plus(column[j].scaled(row[j])));
            let b = UpperBound::new(product(residual).largest_magnitude());
            let mut q = UpperBound::ZERO;
            for j in 0..N {
                let aj = product(std::array::from_fn(|k| jacobian[k][j]));
                let difference = Range::point(f64::from(i == j)).minus(aj);
                q = q + UpperBound::new(difference.largest_magnitude()).scaled(radii[j]);
            }
            scale = scale.larger(b.over(LowerBound::new(radii[i]).minus(q)));
        }
        LowerBound::new(1.0)
            .exceeds(scale)
            .then(|| radii.map(|r| scale.scaled(r)))
    }

    /// Seeks x with f(x) = 0. `f` returns the value and the Jacobian (`jacobian[i][j]` = ∂fᵢ/∂xⱼ).
    ///
    /// A step that leaves the box [`lower`, `upper`] is shortened to its boundary, keeping its direction (e.g. the
    /// parameter range of a surface); an unknown that lies on a bound already and would leave the box across it stays
    /// there, and the step goes on in the others. Where every unknown is held (the root lies beyond the box across
    /// each bound the iterate is on), the step is zero and the solve stops at once. A step that does not make the
    /// largest |fᵢ| smaller is shrunk by [`GN_SHRINK`], at most [`GN_MAX_SHRINKS`] times. Done as soon as the largest
    /// |fᵢ| is below `target`.
    ///
    /// # Parameters
    /// - `f`: the system; returns the values and the Jacobian at an iterate, with `jacobian[i][j]` = ∂fᵢ/∂xⱼ.
    /// - `start`: the first iterate. Newton converges only from near a solution, so the caller picks it.
    /// - `lower`: the lower bounds of the box, per unknown, e.g. a parameter range. May be −∞.
    /// - `upper`: the upper bounds of the box, per unknown. May be +∞.
    /// - `target`: the size of the largest |fᵢ| that counts as zero, in the unit of the values.
    ///
    /// # Returns
    /// An iterate inside the box with every |fᵢ| below `target`.
    ///
    /// # Preconditions
    /// 1 ≤ N ≤ [`SMALL_SYSTEM`]; `lower` ≤ `start` ≤ `upper` componentwise; `target` > 0.
    ///
    /// # Errors
    /// [`SolveError::Singular`] if the Jacobian is singular at an iterate; [`SolveError::NotConverged`] after
    /// [`NEWTON_MAX_STEPS`] steps or when no shrunk step improves, also where the solve ends held on a bound beyond
    /// which a root lies (for the minimum of a function within bounds see [`Newton::minimize`]).
    ///
    /// # Cost
    /// One evaluation of `f` per step and per shrinking, O(N³) per step, no allocation; none beyond the iterate where
    /// every unknown is held.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Newton;
    ///
    /// // Where the line x = y meets the circle x² + y² = 4 in the first quadrant: x = y = √2.
    /// let f = |x: &[f64; 2]| {
    ///     let values = [x[0] * x[0] + x[1] * x[1] - 4.0, x[0] - x[1]];
    ///     let jacobian = [[2.0 * x[0], 2.0 * x[1]], [1.0, -1.0]];
    ///     (values, jacobian)
    /// };
    /// let x = Newton::solve(f, [1.0, 1.5], [0.0, 0.0], [4.0, 4.0], 1e-12).expect("the Jacobian is regular here");
    /// assert!((x[0] - 1.414_213_562).abs() < 1e-8 && (x[1] - 1.414_213_562).abs() < 1e-8);
    /// ```
    pub fn solve<const N: usize>(
        mut f: impl FnMut(&[f64; N]) -> ([f64; N], [[f64; N]; N]),
        start: [f64; N],
        lower: [f64; N],
        upper: [f64; N],
        target: f64,
    ) -> Result<[f64; N], SolveError> {
        Self::solve_traced(
            |x: &[f64; N]| {
                let (v, j) = f(x);
                (v, j, true)
            },
            None,
            start,
            (lower, upper),
            target,
            (NEWTON_MAX_STEPS, GN_MAX_SHRINKS),
            System::Equations,
        )
        .map(solution)
    }

    /// [`Newton::solve`] with at most `steps` steps instead of [`NEWTON_MAX_STEPS`], each shrunk at most `shrinks`
    /// times instead of [`GN_MAX_SHRINKS`] (`budget`): for a caller with a fallback of its own where Newton does not
    /// converge quickly, e.g. the march of an intersection curve, which halves a step its corrector refuses. From a
    /// start in the basin of convergence Newton takes full steps and needs a few; a solve that is not done after them,
    /// or whose step must be shrunk more often, started outside it, and the fallback decides more cheaply than the
    /// remaining steps.
    ///
    /// # Preconditions
    /// As for [`Newton::solve`]; 1 ≤ steps ≤ [`NEWTON_MAX_STEPS`]; shrinks ≤ [`GN_MAX_SHRINKS`].
    ///
    /// # Errors
    /// As for [`Newton::solve`], [`SolveError::NotConverged`] after `steps` steps or where `shrinks` shrinkings of a
    /// step do not improve.
    ///
    /// # Cost
    /// As for [`Newton::solve`], at most steps · (shrinks + 1) evaluations of `f` besides the first.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Newton, SolveError};
    ///
    /// // x² + 1 has no real root: the full budget ends without one, and so does a short one, sooner.
    /// let f = |x: &[f64; 1]| ([x[0] * x[0] + 1.0], [[2.0 * x[0]]]);
    /// let lower = [f64::NEG_INFINITY];
    /// let upper = [f64::INFINITY];
    /// assert_eq!(Newton::solve_within(f, [0.5], (lower, upper), 1e-12, (3, 2)), Err(SolveError::NotConverged));
    /// // x² − 2 from 1.5 converges within three steps.
    /// let g = |x: &[f64; 1]| ([x[0] * x[0] - 2.0], [[2.0 * x[0]]]);
    /// let x = Newton::solve_within(g, [1.5], ([0.0], [4.0]), 1e-9, (3, 2)).expect("quadratic convergence");
    /// assert!((x[0] - 1.414_213_562).abs() < 1e-8);
    /// ```
    pub fn solve_within<const N: usize>(
        mut f: impl FnMut(&[f64; N]) -> ([f64; N], [[f64; N]; N]),
        start: [f64; N],
        (lower, upper): ([f64; N], [f64; N]),
        target: f64,
        budget: (usize, usize),
    ) -> Result<[f64; N], SolveError> {
        let (steps, shrinks) = budget;
        assert!(
            (1..=NEWTON_MAX_STEPS).contains(&steps) && shrinks <= GN_MAX_SHRINKS,
            "Newton takes 1 to NEWTON_MAX_STEPS steps and at most GN_MAX_SHRINKS shrinkings, got {budget:?}"
        );
        Self::solve_traced(
            |x: &[f64; N]| {
                let (v, j) = f(x);
                (v, j, true)
            },
            None,
            start,
            (lower, upper),
            target,
            budget,
            System::Equations,
        )
        .map(solution)
    }

    /// [`Newton::solve_within`] where every iterate must be held by the caller: `f` gives with the value and the
    /// Jacobian whether the point is one the caller holds (e.g. on the sheet of a surface where its start lies, see the
    /// corrector of an intersection), and a step to a point it does not hold is shrunk like one that does not improve.
    ///
    /// # Preconditions
    /// As for [`Newton::solve_within`].
    ///
    /// # Errors
    /// As for [`Newton::solve_within`]; [`SolveError::NotConverged`] also where no held step improves;
    /// [`SolveError::Unheld`] where the start is not held.
    ///
    /// # Cost
    /// As for [`Newton::solve_within`].
    pub fn solve_held<const N: usize>(
        f: impl FnMut(&[f64; N]) -> ([f64; N], [[f64; N]; N], bool),
        start: [f64; N],
        (lower, upper): ([f64; N], [f64; N]),
        target: f64,
        budget: (usize, usize),
    ) -> Result<[f64; N], SolveError> {
        let (steps, shrinks) = budget;
        assert!(
            (1..=NEWTON_MAX_STEPS).contains(&steps) && shrinks <= GN_MAX_SHRINKS,
            "Newton takes 1 to NEWTON_MAX_STEPS steps and at most GN_MAX_SHRINKS shrinkings, got {budget:?}"
        );
        Self::solve_traced(f, None, start, (lower, upper), target, budget, System::Equations).map(solution)
    }

    /// [`Newton::solve`] for a caller that already holds the system at `start`, because it needed the same evaluation
    /// for something else (e.g. the scale of the target): the same iterates, one call of `f` fewer.
    ///
    /// # Parameters
    /// - `f`: the system, as for [`Newton::solve`]. It is not called at `start`.
    /// - `first`: what `f` returns at `start`.
    /// - `start`: the first iterate, as for [`Newton::solve`].
    /// - `lower`: the lower bounds of the box, per unknown. May be −∞.
    /// - `upper`: the upper bounds of the box, per unknown. May be +∞.
    /// - `target`: the size of the largest |fᵢ| that counts as zero, in the unit of the values.
    ///
    /// # Returns
    /// As for [`Newton::solve`].
    ///
    /// # Preconditions
    /// As for [`Newton::solve`]; `first` is the value and the Jacobian of `f` at `start`.
    ///
    /// # Errors
    /// As for [`Newton::solve`].
    ///
    /// # Cost
    /// As for [`Newton::solve`], without the evaluation at `start`.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Newton;
    ///
    /// // The root of x² − 2 from x = 2, whose value and slope are known: f is called only at the later iterates.
    /// let f = |x: &[f64; 1]| ([x[0] * x[0] - 2.0], [[2.0 * x[0]]]);
    /// let x = Newton::solve_from(f, ([2.0], [[4.0]]), [2.0], [0.0], [4.0], 1e-12).expect("the slope is positive");
    /// assert!((x[0] - 1.414_213_562).abs() < 1e-8);
    /// ```
    pub fn solve_from<const N: usize>(
        mut f: impl FnMut(&[f64; N]) -> ([f64; N], [[f64; N]; N]),
        first: ([f64; N], [[f64; N]; N]),
        start: [f64; N],
        lower: [f64; N],
        upper: [f64; N],
        target: f64,
    ) -> Result<[f64; N], SolveError> {
        Self::solve_traced(
            |x: &[f64; N]| {
                let (v, j) = f(x);
                (v, j, true)
            },
            Some(first),
            start,
            (lower, upper),
            target,
            (NEWTON_MAX_STEPS, GN_MAX_SHRINKS),
            System::Equations,
        )
        .map(solution)
    }

    /// The minimum of a function φ within the box [`lower`, `upper`] by Newton on its gradient: `f` returns the
    /// gradient (`gradient[i]` = ∂φ/∂xᵢ, each row possibly scaled by a positive factor of its own) and its Jacobian,
    /// the Hessian scaled likewise.
    ///
    /// Each component of the gradient at an unknown on a bound is judged three-valued against `target`: the unknown is
    /// held on `upper` where its component lies below −`target`, on `lower` where it lies above `target`, as φ falls
    /// further beyond the bound; within the target the point on the bound is stationary in that unknown. A held
    /// unknown stays where it is, and the step is the Newton step of the others alone, with the Hessian restricted to
    /// them: the step of φ restricted to the face of the box the iterate is held on. It is shortened to the box and
    /// shrunk as in [`Newton::solve`], and it improves where it lowers the largest component of the gradient over the
    /// unknowns not held, the gradient of φ on that face. Done as soon as that lies below `target`: with no unknown
    /// held a stationary point (`Ok`); with some held the minimum within the bounds to first order, reported as
    /// [`SolveError::Beyond`] without counting a failure to converge ([`Newton::minimum_from`] gives that point). A
    /// component pointing into the box beyond the target means that φ falls into the box, so that the minimum lies
    /// inside, and an end held there is a failure to converge.
    ///
    /// # Parameters
    /// - `f`: the gradient and the Hessian of the function at an iterate, with `hessian[i][j]` = ∂²f/∂xᵢ∂xⱼ.
    /// - `start`: the first iterate. Newton converges only from near a minimum, so the caller picks it.
    /// - `lower`: the lower bounds of the box, per unknown, e.g. a parameter range. May be −∞.
    /// - `upper`: the upper bounds of the box, per unknown. May be +∞.
    /// - `target`: the size of the largest component of the gradient that counts as zero, in its unit.
    ///
    /// # Returns
    /// A stationary point inside the box, every component of the gradient below `target`.
    ///
    /// # Preconditions
    /// As for [`Newton::solve`]; equation i of `f` is ∂φ/∂xᵢ of one function φ up to a positive factor per row, and
    /// its Jacobian the Hessian of φ with the rows scaled alike.
    ///
    /// # Errors
    /// [`SolveError::Beyond`] where the minimum lies on the bounds as above; [`SolveError::Singular`] if the Hessian
    /// restricted to the unknowns not held is singular at an iterate; [`SolveError::NotConverged`] after
    /// [`NEWTON_MAX_STEPS`] steps or when no shrunk step improves.
    ///
    /// # Cost
    /// As for [`Newton::solve`].
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Newton, SolveError};
    ///
    /// // φ = (x − 3)² over [0, 2]: the gradient 2·(x − 3) is negative at the bound 2, beyond which φ falls further.
    /// let gradient = |x: &[f64; 1]| ([2.0 * (x[0] - 3.0)], [[2.0]]);
    /// assert_eq!(Newton::minimize(gradient, [1.0], [0.0], [2.0], 1e-12), Err(SolveError::Beyond));
    /// // The same over [0, 4] has its minimum inside.
    /// let x = Newton::minimize(gradient, [1.0], [0.0], [4.0], 1e-12).expect("a minimum inside");
    /// assert!((x[0] - 3.0).abs() < 1e-12);
    /// // φ = (x − 3)² + (y − 1)² + (x − 3)·(y − 1) over x ≤ 2: held on x = 2, the minimum in y is at 1.5.
    /// let coupled = |x: &[f64; 2]| {
    ///     let (a, b) = (x[0] - 3.0, x[1] - 1.0);
    ///     ([2.0 * a + b, 2.0 * b + a], [[2.0, 1.0], [1.0, 2.0]])
    /// };
    /// let bounds = ([0.0, -10.0], [2.0, 10.0]);
    /// assert_eq!(Newton::minimize(coupled, [1.0, 5.0], bounds.0, bounds.1, 1e-12), Err(SolveError::Beyond));
    /// ```
    pub fn minimize<const N: usize>(
        mut f: impl FnMut(&[f64; N]) -> ([f64; N], [[f64; N]; N]),
        start: [f64; N],
        lower: [f64; N],
        upper: [f64; N],
        target: f64,
    ) -> Result<[f64; N], SolveError> {
        Self::solve_traced(
            |x: &[f64; N]| {
                let (v, j) = f(x);
                (v, j, true)
            },
            None,
            start,
            (lower, upper),
            target,
            (NEWTON_MAX_STEPS, GN_MAX_SHRINKS),
            System::Gradient,
        )
        .and_then(Minimum::or_beyond)
    }

    /// [`Newton::minimize`] for a caller that already holds the gradient and the Hessian at `start`, as
    /// [`Newton::solve_from`] is to [`Newton::solve`]: the same iterates, one call of `f` fewer.
    ///
    /// # Parameters
    /// - `f`: the gradient and the Hessian, as for [`Newton::minimize`]. It is not called at `start`.
    /// - `first`: what `f` returns at `start`.
    /// - `start`: the first iterate, as for [`Newton::minimize`].
    /// - `lower`: the lower bounds of the box, per unknown. May be −∞.
    /// - `upper`: the upper bounds of the box, per unknown. May be +∞.
    /// - `target`: the size of the largest component of the gradient that counts as zero, in its unit.
    ///
    /// # Returns
    /// As for [`Newton::minimize`].
    ///
    /// # Preconditions
    /// As for [`Newton::minimize`]; `first` is what `f` returns at `start`.
    ///
    /// # Errors
    /// As for [`Newton::minimize`].
    ///
    /// # Cost
    /// As for [`Newton::minimize`], without the evaluation at `start`.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Newton;
    ///
    /// // φ = (x − 1)² from x = 2, whose gradient and Hessian are known: f is called only at the later iterates.
    /// let gradient = |x: &[f64; 1]| ([2.0 * (x[0] - 1.0)], [[2.0]]);
    /// let x = Newton::minimize_from(gradient, ([2.0], [[2.0]]), [2.0], [0.0], [4.0], 1e-12).expect("inside");
    /// assert!((x[0] - 1.0).abs() < 1e-12);
    /// ```
    pub fn minimize_from<const N: usize>(
        f: impl FnMut(&[f64; N]) -> ([f64; N], [[f64; N]; N]),
        first: ([f64; N], [[f64; N]; N]),
        start: [f64; N],
        lower: [f64; N],
        upper: [f64; N],
        target: f64,
    ) -> Result<[f64; N], SolveError> {
        Self::minimum_from(f, first, start, lower, upper, target).and_then(Minimum::or_beyond)
    }

    /// [`Newton::minimize_from`] with the point where the minimum lies on the bounds: for a caller that takes the
    /// minimum within the box wherever it lies, e.g. the nearest point of a surface within its domain to a point
    /// beside a side that the surface does not continue.
    ///
    /// # Parameters
    /// As for [`Newton::minimize_from`].
    ///
    /// # Returns
    /// [`Minimum::Stationary`] where [`Newton::minimize_from`] gives a point, [`Minimum::OnBounds`] with the iterate
    /// where it reports [`SolveError::Beyond`].
    ///
    /// # Preconditions
    /// As for [`Newton::minimize_from`].
    ///
    /// # Errors
    /// Those of [`Newton::minimize_from`] but [`SolveError::Beyond`].
    ///
    /// # Cost
    /// As for [`Newton::minimize_from`].
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Minimum, Newton};
    ///
    /// // φ = (x − 3)² + (y − 1)² over [0, 2] × [0, 2]: the minimum within the box is (2, 1), on the bound x = 2.
    /// let gradient = |x: &[f64; 2]| ([2.0 * (x[0] - 3.0), 2.0 * (x[1] - 1.0)], [[2.0, 0.0], [0.0, 2.0]]);
    /// let first = gradient(&[0.5, 0.0]);
    /// let found = Newton::minimum_from(gradient, first, [0.5, 0.0], [0.0, 0.0], [2.0, 2.0], 1e-12);
    /// assert_eq!(found, Ok(Minimum::OnBounds([2.0, 1.0])));
    /// ```
    pub fn minimum_from<const N: usize>(
        mut f: impl FnMut(&[f64; N]) -> ([f64; N], [[f64; N]; N]),
        first: ([f64; N], [[f64; N]; N]),
        start: [f64; N],
        lower: [f64; N],
        upper: [f64; N],
        target: f64,
    ) -> Result<Minimum<[f64; N]>, SolveError> {
        Self::solve_traced(
            |x: &[f64; N]| {
                let (v, j) = f(x);
                (v, j, true)
            },
            Some(first),
            start,
            (lower, upper),
            target,
            (NEWTON_MAX_STEPS, GN_MAX_SHRINKS),
            System::Gradient,
        )
    }

    /// The iteration with the step of the trace around it, from the system at `start` if it is known, with at most
    /// `budget` = (steps, shrinkings per step), on a system of the kind `system`.
    fn solve_traced<const N: usize>(
        mut f: impl FnMut(&[f64; N]) -> ([f64; N], [[f64; N]; N], bool),
        first: Option<([f64; N], [[f64; N]; N])>,
        start: [f64; N],
        (lower, upper): ([f64; N], [f64; N]),
        target: f64,
        budget: (usize, usize),
        system: System,
    ) -> Result<Minimum<[f64; N]>, SolveError> {
        if !Trace::in_detail() {
            return Self::solve_quietly(f, first, start, (lower, upper), target, budget, system);
        }
        // The residual the iteration judges, over the unknowns not held on a bound.
        let bounds = (&lower, &upper);
        let mut log: Vec<f64> = first
            .iter()
            .map(|given| system.left(&start, &given.0, bounds, target).1)
            .collect();
        let result = Self::solve_quietly(
            |x| {
                let r = f(x);
                log.push(system.left(x, &r.0, bounds, target).1);
                r
            },
            first,
            start,
            (lower, upper),
            target,
            budget,
            system,
        );
        Trace::step(pm_trace::Module::Numerics, "num.newton", || {
            let steps: Vec<String> = log
                .iter()
                .enumerate()
                .map(|(k, r)| format!("{k}: |r| = {r:.3e}"))
                .collect();
            let points = log
                .iter()
                .enumerate()
                .map(|(k, r)| crate::Vec3::new(k as f64, crate::log10(r.max(RESIDUAL_FLOOR)), 0.0))
                .collect();
            (
                format!("{} unknowns, target {target:.2e}\n{}", N, steps.join("\n")),
                vec![pm_trace::Tagged::value(
                    "plot.residual",
                    crate::TracedPoints::new(points),
                )],
            )
        });
        result
    }

    /// [`Newton::solve_traced`] without a step of the trace.
    fn solve_quietly<const N: usize>(
        mut f: impl FnMut(&[f64; N]) -> ([f64; N], [[f64; N]; N], bool),
        first: Option<([f64; N], [[f64; N]; N])>,
        start: [f64; N],
        (lower, upper): ([f64; N], [f64; N]),
        target: f64,
        (steps, shrinks): (usize, usize),
        system: System,
    ) -> Result<Minimum<[f64; N]>, SolveError> {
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
        let (mut value, mut jacobian) = match first {
            Some(given) => given,
            None => {
                let (v, j, holds) = f(&x);
                if !holds {
                    return Err(SolveError::Unheld);
                }
                (v, j)
            }
        };
        let found = |x: [f64; N], pinned: [bool; N]| {
            if pinned.contains(&true) {
                Minimum::OnBounds(x)
            } else {
                Minimum::Stationary(x)
            }
        };
        let left = |x: &[f64; N], value: &[f64; N]| system.left(x, value, (&lower, &upper), target);
        let (mut pinned, mut norm) = left(&x, &value);
        for _ in 0..steps {
            if norm < target {
                return Ok(found(x, pinned));
            }
            Trace::count(Counter::NewtonSteps, 1);
            let mut step =
                solve_small_over(jacobian, value.map(|v| -v), pinned.map(|p| !p)).ok_or(SolveError::Singular)?;
            let mut fraction: f64 = 1.0;
            for i in 0..N {
                let end = x[i] + step[i];
                if (x[i] == upper[i] && end > upper[i]) || (x[i] == lower[i] && end < lower[i]) {
                    step[i] = 0.0;
                } else if end > upper[i] {
                    fraction = fraction.min((upper[i] - x[i]) / step[i]);
                } else if end < lower[i] {
                    fraction = fraction.min((lower[i] - x[i]) / step[i]);
                }
            }
            if step.iter().all(|&s| s == 0.0) {
                break;
            }
            step = step.map(|s| s * fraction);
            let mut improved = false;
            for _ in 0..=shrinks {
                let mut candidate = x;
                for i in 0..N {
                    candidate[i] = (x[i] + step[i]).clamp(lower[i], upper[i]);
                }
                let (v, j, holds) = f(&candidate);
                let (p, n) = left(&candidate, &v);
                // A candidate the caller does not hold (e.g. on another sheet of a surface) is refused like one that
                // does not improve: the step is shrunk.
                if holds && n < norm {
                    (x, value, jacobian, pinned, norm) = (candidate, v, j, p, n);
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
            return Ok(found(x, pinned));
        }
        Trace::count(Counter::NotConverged, 1);
        Err(SolveError::NotConverged)
    }
}

impl System {
    /// What is left to solve at the iterate `x` with the values `value` there: the unknowns those values hold on a
    /// bound of the box (`lower`, `upper`), and the largest |value| over the others, the residual the iteration
    /// judges. For a gradient, an unknown is held on `upper` with its component below −`target` and on `lower` with it
    /// above `target`, as the function falls further beyond the bound ([`Newton::minimize`]); within the target a
    /// component on a bound is solved, not held. For equations none, as their values say nothing about which side of
    /// a bound is lower. A NaN value is never held and makes the residual NaN ([`max_abs`]).
    ///
    /// # Cost
    /// O(N), no evaluation, no allocation.
    fn left<const N: usize>(
        self,
        x: &[f64; N],
        value: &[f64; N],
        (lower, upper): (&[f64; N], &[f64; N]),
        target: f64,
    ) -> ([bool; N], f64) {
        let pinned = match self {
            System::Equations => [false; N],
            System::Gradient => std::array::from_fn(|i| {
                (x[i] == upper[i] && value[i] < -target) || (x[i] == lower[i] && value[i] > target)
            }),
        };
        let free: [f64; N] = std::array::from_fn(|i| if pinned[i] { 0.0 } else { value[i] });
        (pinned, max_abs(&free))
    }
}

/// The point of a solve of equations, which holds no unknown on a bound by its values ([`System::left`]).
fn solution<const N: usize>(found: Minimum<[f64; N]>) -> [f64; N] {
    match found {
        Minimum::Stationary(x) => x,
        Minimum::OnBounds(_) => unreachable!("a solve of equations holds no unknown on a bound by its values"),
    }
}

/// Solves the small system a·x = b by Gaussian elimination with partial pivoting, on the stack. Empty if a pivot is
/// at most [`SINGULAR_PIVOT`] times the largest entry of `a`, or if `a` contains a NaN. E.g. the step of [`Newton`],
/// or the derivative of the solution of a system by a parameter from its Jacobian (implicit function theorem).
///
/// # Cost
/// O(N³), no allocation.
pub fn solve_small<const N: usize>(a: [[f64; N]; N], b: [f64; N]) -> Option<[f64; N]> {
    solve_small_over(a, b, [true; N])
}

/// [`solve_small`] over the unknowns marked in `free`: the equations and the unknowns of the others are left out, the
/// system of the rest solved as by [`solve_small`], and the entries of x of the others are 0. E.g. the step of
/// [`Newton::minimize`] with some unknowns held on their bounds. Empty if a pivot is at most [`SINGULAR_PIVOT`] times
/// the largest entry of `a` among the rows and columns of the free unknowns, or if they contain a NaN; with no free
/// unknown, x = 0.
///
/// # Cost
/// O(N³), no allocation.
///
/// # Examples
/// ```
/// use pm_numerics::solve_small_over;
///
/// // 2x + y = 4, x + 2y = 5 with y left out: 2x = 4.
/// let a = [[2.0, 1.0], [1.0, 2.0]];
/// assert_eq!(solve_small_over(a, [4.0, 5.0], [true, false]), Some([2.0, 0.0]));
/// ```
pub fn solve_small_over<const N: usize>(a: [[f64; N]; N], b: [f64; N], free: [bool; N]) -> Option<[f64; N]> {
    // Every unknown free, the usual case: the system itself, with its loops over the constant N, which the compiler
    // unrolls.
    if free.iter().all(|&f| f) {
        let identity: [usize; N] = std::array::from_fn(|i| i);
        return eliminate(a, b, N, identity);
    }
    // The free unknowns first, in their order: the system of the first m rows and columns.
    let mut index = [0; N];
    let mut m = 0;
    for (i, _) in free.iter().enumerate().filter(|&(_, &f)| f) {
        index[m] = i;
        m += 1;
    }
    let mut c = [[0.0; N]; N];
    let mut d = [0.0; N];
    for r in 0..m {
        d[r] = b[index[r]];
        for k in 0..m {
            c[r][k] = a[index[r]][index[k]];
        }
    }
    eliminate(c, d, m, index)
}

/// Gaussian elimination with partial pivoting of the system of the first `m` rows and columns of `c`, with the right
/// side `d`, and the back substitution into x at the places `index` names; the entries of the others are 0. The
/// one algorithm of [`solve_small_over`]; inlined, so that it is compiled for `m` = N where every unknown is free.
///
/// # Preconditions
/// `m` ≤ N; the entries of `c` beyond the first `m` rows and columns are 0, as they are in the maximum the pivots are
/// measured against.
#[inline(always)]
fn eliminate<const N: usize>(mut c: [[f64; N]; N], mut d: [f64; N], m: usize, index: [usize; N]) -> Option<[f64; N]> {
    let largest = max_abs(c.as_flattened());
    for k in 0..m {
        let mut pivot = k;
        for i in k + 1..m {
            if c[i][k].abs() > c[pivot][k].abs() {
                pivot = i;
            }
        }
        // A NaN anywhere in the matrix makes `largest` NaN and counts as singular, like a NaN pivot.
        if largest.is_nan() || c[pivot][k].is_nan() || c[pivot][k].abs() <= SINGULAR_PIVOT * largest {
            return None;
        }
        c.swap(k, pivot);
        d.swap(k, pivot);
        for i in k + 1..m {
            let factor = c[i][k] / c[k][k];
            for j in k..m {
                c[i][j] -= factor * c[k][j];
            }
            d[i] -= factor * d[k];
        }
    }
    let mut x = [0.0; N];
    for i in (0..m).rev() {
        let mut s = d[i];
        for j in i + 1..m {
            s -= c[i][j] * x[index[j]];
        }
        x[index[i]] = s / c[i][i];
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
    /// The largest absolute residual at the solution: below the target of the solve, or up to the accepted one where no
    /// step came closer.
    pub residual: f64,
}

/// Gauss-Newton with minimal norm, for over- and underdetermined systems of many equations, e.g. a sketch.
///
/// The products take only the entries of J that are not zero, and the matrix of the step is decomposed within its
/// envelope, in the order of the equations. J and that matrix are stored densely, and no order is sought that makes the
/// envelope narrow: a sketch with 2,000 unknowns costs up to O(m³) per step and m² entries of memory instead of the
/// cost of a sparse decomposition.
pub enum GaussNewton {}

impl GaussNewton {
    /// Seeks the solution of r(x) = 0 closest to `anchor` in the norm weighted by W = diag(`weights`), from `start`:
    /// the one at which the unknowns are least far from where `anchor` wants them, heavy ones closer than light ones.
    /// `residuals` returns the residuals r and the Jacobian J at x. With `anchor` = `start`, the unknowns move least.
    ///
    /// Two phases:
    ///
    /// 1. **Restoring** from `start`: iterates dx = −W⁻¹·Jᵀ·(J·W⁻¹·Jᵀ + λ·D²)⁻¹·r with λ from [`GN_DAMPING`] and the
    ///    lengths D of the gradients, at least 1: among all steps that solve the linearized equations, the one of
    ///    smallest weighted norm. A step that does not make the largest residual smaller is shrunk by [`GN_SHRINK`], at
    ///    most [`GN_MAX_SHRINKS`] times. Stops when the largest residual is below `target`, after [`GN_MAX_STEPS`]
    ///    steps, or when no step improves any more.
    /// 2. **Sliding** from the solution towards `anchor` within the solutions: the step t = Pᵏ·d with d = `anchor` − x
    ///    and P = I − W⁻¹·Jᵀ·(J·W⁻¹·Jᵀ + λ·D²)⁻¹·J (the part of d that the linearized equations leave free; k times,
    ///    until the last changes less than `target`, as the damping keeps back a share of the part they hold, which
    ///    would lead off the solutions), followed by restoring as long as it makes progress: each step shrunk at most
    ///    [`GN_SLIDE_SHRINKS`] times, and those after the first [`GN_PART_STEPS`] each leaving at most
    ///    [`GN_SLIDE_FALL`] of the largest residual. A slide is kept if the restored point is solved at least as well
    ///    (below `target`, or not worse than before) and brings it closer to `anchor` by at least [`GN_SLIDE_RATIO`] of
    ///    what the slide would on flat solutions; otherwise it is shrunk by [`GN_SHRINK`], at most [`GN_MAX_SHRINKS`]
    ///    times. The first slide is tried whole, every further one at twice the share of t that was kept last, at most
    ///    whole: how far the solutions are flat changes little from one slide to the next. Stops when the largest entry
    ///    of what is tried of t is below `target`, after [`GN_MAX_STEPS`] slides, or when no slide is kept. One that
    ///    would creep, below [`GN_CREEP_SHARE`] of t and [`GN_CREEP_REACH`] targets, is not tried.
    ///
    /// The minimal norm of every single step does not make the solution the closest one, which the slides add. The
    /// first steps linearize the equations far from the solution, and the part of their move that the equations leave
    /// free stays. A solve that starts from a distorted state, such as a sketch with a dragged point already at its
    /// target, ends with an arbitrary move of the light unknowns, and a drag that repeats such solves accumulates it.
    /// The slides undo that part, and a separate `anchor` lets them start from a solution instead of a distorted state:
    /// a drag starts from the sketch as it was and anchors the dragged point at its target. Each slide is the
    /// projection of a Gauss-Newton step for the least distance under the equations (their curvature neglected), so the
    /// slides converge linearly, the faster the closer `anchor` lies to the solutions. They find the closest solution
    /// up to about √(`target` · distance to `anchor`): solved points scatter across the solutions by up to `target`,
    /// which changes the distance to `anchor` by more than a shorter slide gains. For a start that is solved and equal
    /// to `anchor`, nothing moves.
    ///
    /// # Preconditions
    /// `anchor` and `weights` have the length of `start`, and `weights` only positive entries; `residuals` returns as
    /// many residuals as J has rows and J has one column per unknown; 0 < `target` ≤ `accepted`. `target` bounds
    /// residuals and moves of the unknowns alike, so both share a unit (e.g. mm in a sketch).
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the largest residual is then above `accepted`; [`SolveError::Singular`] if
    /// J·W⁻¹·Jᵀ is zero (J vanishes while residuals remain).
    ///
    /// # Cost
    /// Per step of either phase one evaluation of `residuals` per shrinking, O(m·n + m²·z + m³) for m equations in n
    /// unknowns with z entries of J that are not zero each, and O(m²) memory. The slides are tried about twice each at
    /// most, but for [`GN_MAX_SHRINKS`] more in all: a shrinking is made up for by a slide that was doubled.
    pub fn solve(
        mut residuals: impl FnMut(&Vector) -> (Vector, Matrix),
        start: Vector,
        anchor: &Vector,
        weights: &Vector,
        target: f64,
        accepted: f64,
    ) -> Result<GaussNewtonResult, SolveError> {
        let n = start.len();
        assert_eq!(anchor.len(), n, "one anchor per unknown");
        assert_eq!(weights.len(), n, "one weight per unknown");
        assert!(weights.values().iter().all(|&w| w > 0.0), "weights are positive");
        assert!(
            target > 0.0 && target <= accepted,
            "0 < target <= accepted, got {target} and {accepted}"
        );
        let inverse_weights: Vec<f64> = weights.values().iter().map(|w| 1.0 / w).collect();
        // How much closer to the anchor y is than x in the squared weighted distance, from the differences without
        // cancellation: |x − a|² − |y − a|² = Σ wᵢ·(xᵢ − yᵢ)·(xᵢ + yᵢ − 2aᵢ).
        let closer = |x: &Vector, y: &Vector| {
            (0..n).fold(0.0, |s, i| {
                s + weights[i] * (x[i] - y[i]) * (x[i] + y[i] - 2.0 * anchor[i])
            })
        };
        let mut current = restore(&mut residuals, start, &inverse_weights, target, Budget::FULL)?;
        if current.norm <= accepted {
            let mut scale = 1.0;
            for _ in 0..GN_MAX_STEPS {
                let d = Vector::from_values((0..n).map(|i| anchor[i] - current.x[i]).collect());
                if d.max_abs() < target {
                    break;
                }
                // A solution at which J·W⁻¹·Jᵀ vanishes has no direction to slide in; it stays.
                let Ok(equations) = DampedEquations::new(&current.jacobian, &inverse_weights) else {
                    break;
                };
                let slide = equations.free_part(&d, target);
                let longest = slide.max_abs();
                let length = (0..n).fold(0.0, |s, i| s + weights[i] * slide[i] * slide[i]);
                let mut kept = None;
                for _ in 0..=GN_MAX_SHRINKS {
                    let far = scale * longest;
                    if far < target || (scale < GN_CREEP_SHARE && far < GN_CREEP_REACH * target) {
                        break;
                    }
                    Trace::count(Counter::GaussNewtonSteps, 1);
                    let candidate = Vector::from_values((0..n).map(|i| current.x[i] + scale * slide[i]).collect());
                    let flat = (2.0 * scale - scale * scale) * length;
                    if let Ok(next) = restore(&mut residuals, candidate, &inverse_weights, target, Budget::SLIDE)
                        && (next.norm < target || next.norm <= current.norm)
                        && closer(&current.x, &next.x) >= GN_SLIDE_RATIO * flat
                    {
                        kept = Some(next);
                        break;
                    }
                    scale *= GN_SHRINK;
                }
                let Some(next) = kept else {
                    break;
                };
                current = next;
                scale = f64::min(scale / GN_SHRINK, 1.0);
            }
        }
        if current.norm <= accepted {
            return Ok(GaussNewtonResult {
                x: current.x,
                jacobian: current.jacobian,
                residual: current.norm,
            });
        }
        Trace::count(Counter::NotConverged, 1);
        Err(SolveError::NotConverged)
    }

    /// Follows a solution from `start` to r(x) = 0: takes the residuals r₀ at the start back in parts, solving
    /// r(x) = (1 − λ) · r₀ for shares λ that grow from 0 to 1, each from the solution of the share before it with the
    /// steps of minimal weighted norm of the restoring phase of [`GaussNewton::solve`]. A part begins as
    /// [`GN_PART`]; one that is not restored to `target` within [`GN_PART_STEPS`] steps is halved, down to
    /// [`GN_LEAST_PART`], and doubled again after one that is. The last part may end up to `accepted`; from there the
    /// restoring goes on as in [`GaussNewton::solve`]: where equations depend on each other at the solution, or meet it
    /// as a double root, the steps come closer by a share of the residual only, and more of them are needed.
    ///
    /// Where the solution lies far from the start, the direct steps of [`GaussNewton::solve`] linearize the equations
    /// where they are far from linear, and end where no step improves the residuals although there is a solution, or in
    /// a degenerate one. The parts lead there along a path of solutions on which what holds at the start holds all the
    /// way. The end of the path is a solution near the start, not the closest one: every part moves the unknowns least,
    /// so what is free keeps its shape as far as the path allows.
    ///
    /// Where the residuals do not change at first order in the direction the path would have to take, as at a maximum,
    /// it cannot leave the start. `from`, a place beside the start, tells the side on which it leaves: the first part
    /// is restored from there. Elsewhere `from` is the start itself.
    ///
    /// # Preconditions
    /// Those of [`GaussNewton::solve`], but for an anchor; `from` has the length of `start`.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the path ends before it reaches r(x) = 0, as for equations that contradict
    /// each other; [`SolveError::Singular`] if J·W⁻¹·Jᵀ is zero there.
    ///
    /// # Cost
    /// 1 / [`GN_PART`] parts of a few steps each, as those of [`GaussNewton::solve`], where every part succeeds; at
    /// most that many times 1 / [`GN_LEAST_PART`] parts where they have to be small. Up to [`GN_MAX_STEPS`] steps more
    /// where the last part ends above `target`.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{CONSTRAINT_RESOLUTION, CONSTRAINT_TARGET, GaussNewton, Matrix, Vector};
    ///
    /// // The tip (x, y) of a hand of length 1 turned from the x axis to the angle 3: solved for x² + y² = 1 and the
    /// // angle, followed around the circle.
    /// let hand = |v: &Vector| {
    ///     let (x, y) = (v[0], v[1]);
    ///     let q = x * x + y * y;
    ///     let angle = pm_numerics::atan2(y, x);
    ///     (
    ///         Vector::from_values(vec![q - 1.0, angle - 3.0]),
    ///         Matrix::from_rows(2, 2, vec![2.0 * x, 2.0 * y, -y / q, x / q]),
    ///     )
    /// };
    /// let (start, weights) = (Vector::from_values(vec![1.0, 0.0]), Vector::from_values(vec![1.0, 1.0]));
    /// let found = GaussNewton::follow(hand, &start, &start, &weights, CONSTRAINT_TARGET, CONSTRAINT_RESOLUTION);
    /// let found = found.expect("a way around the circle");
    /// assert!((found.x[0] - pm_numerics::cos(3.0)).abs() < 1e-7);
    /// assert!((found.x[1] - pm_numerics::sin(3.0)).abs() < 1e-7);
    /// ```
    pub fn follow(
        mut residuals: impl FnMut(&Vector) -> (Vector, Matrix),
        start: &Vector,
        from: &Vector,
        weights: &Vector,
        target: f64,
        accepted: f64,
    ) -> Result<GaussNewtonResult, SolveError> {
        assert_eq!(weights.len(), start.len(), "one weight per unknown");
        assert_eq!(from.len(), start.len(), "a place beside the start has its unknowns");
        assert!(weights.values().iter().all(|&w| w > 0.0), "weights are positive");
        assert!(
            target > 0.0 && target <= accepted,
            "0 < target <= accepted, got {target} and {accepted}"
        );
        let inverse_weights: Vec<f64> = weights.values().iter().map(|w| 1.0 / w).collect();
        let (left, jacobian) = evaluate(&mut residuals, start);
        let mut current = Iterate {
            norm: left.max_abs(),
            x: from.clone(),
            jacobian,
        };
        let (mut share, mut part) = (0.0, GN_PART);
        while share < 1.0 {
            let next = f64::min(share + part, 1.0);
            // The residuals less the share of those at the start that this part leaves.
            let mut remaining = |x: &Vector| {
                let (r, j) = residuals(x);
                let less = (0..r.len()).map(|i| r[i] - (1.0 - next) * left[i]).collect();
                (Vector::from_values(less), j)
            };
            let restored = restore(
                &mut remaining,
                current.x.clone(),
                &inverse_weights,
                target,
                Budget::PART,
            )?;
            // The last part may leave what a solve accepts.
            if restored.norm < target || (next == 1.0 && restored.norm <= accepted) {
                (current, share) = (restored, next);
                part = f64::min(2.0 * part, GN_PART);
            } else {
                part *= GN_SHRINK;
                if part < GN_LEAST_PART {
                    Trace::count(Counter::NotConverged, 1);
                    return Err(SolveError::NotConverged);
                }
            }
        }
        if current.norm >= target {
            current = restore(&mut residuals, current.x, &inverse_weights, target, Budget::FULL)?;
        }
        Ok(GaussNewtonResult {
            x: current.x,
            jacobian: current.jacobian,
            residual: current.norm,
        })
    }

    /// The parts of `moves` that the linearized equations J · dx = 0 leave free: of each the move of least norm it
    /// differs by from one they hold. So a quantity whose gradient has no free part is determined by the equations at
    /// first order, and an equation whose gradient the others leave no part of cannot change without them.
    ///
    /// # Preconditions
    /// Every move has one entry per column of `jacobian`; `target` > 0.
    ///
    /// # Returns
    /// One part per move, found to about `target`.
    ///
    /// # Cost
    /// One decomposition as in a step of [`GaussNewton::solve`], and a few products per move.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{GaussNewton, Matrix, Vector};
    ///
    /// // x + y = c holds the sum and leaves the difference free.
    /// let sum = Matrix::from_rows(1, 2, vec![1.0, 1.0]);
    /// let moves = [vec![1.0, 1.0], vec![1.0, 0.0]].map(Vector::from_values);
    /// let free = GaussNewton::free_parts(&sum, &moves, 1e-9);
    /// assert!(free[0].max_abs() < 1e-9);
    /// assert!((free[1][0] - 0.5).abs() < 1e-9 && (free[1][1] + 0.5).abs() < 1e-9);
    /// ```
    pub fn free_parts(jacobian: &Matrix, moves: &[Vector], target: f64) -> Vec<Vector> {
        assert!(target > 0.0, "the target is positive, got {target}");
        assert!(
            moves.iter().all(|d| d.len() == jacobian.columns()),
            "a move has an entry per unknown"
        );
        // Equations that depend on nothing hold nothing.
        let alike = vec![1.0; jacobian.columns()];
        let Ok(equations) = DampedEquations::new(jacobian, &alike) else {
            return moves.to_vec();
        };
        moves.iter().map(|d| equations.free_part(d, target)).collect()
    }

    /// Takes `x`, a solution of r(x) = 0 at the target of its solve, to `floor`: steps of minimal weighted norm from
    /// `x`, the restoring phase of [`GaussNewton::solve`], until the largest residual is below `floor` or no step makes
    /// it smaller. Near a solution at which J has full row rank the steps converge quadratically: one or two steps
    /// take a residual at a target to the rounding of the residuals. A start below `floor` is returned as it is.
    ///
    /// # Preconditions
    /// `weights` has the length of `x` and only positive entries; `residuals` returns as many residuals as J has rows
    /// and J has one column per unknown; `floor` > 0.
    ///
    /// # Errors
    /// [`SolveError::Singular`] if J·W⁻¹·Jᵀ is zero (J vanishes while residuals above `floor` remain).
    ///
    /// # Cost
    /// One evaluation of `residuals` and, per step, one per shrinking, O(m²·n + m³) for m equations and n unknowns:
    /// where rounding keeps the residual above `floor`, the last step tries all [`GN_MAX_SHRINKS`] shrinkings.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{GaussNewton, Matrix, Vector};
    ///
    /// // x² = 2 from a solution at the target 10⁻³: refined to the rounding of the residual.
    /// let square = |x: &Vector| {
    ///     (Vector::from_values(vec![x[0] * x[0] - 2.0]), Matrix::from_rows(1, 1, vec![2.0 * x[0]]))
    /// };
    /// let near = Vector::from_values(vec![1.4143]);
    /// let refined = GaussNewton::refine(square, near, &Vector::from_values(vec![1.0]), 1e-14).expect("refined");
    /// assert!((refined.x[0] - 2.0_f64.sqrt()).abs() < 1e-14);
    /// ```
    pub fn refine(
        mut residuals: impl FnMut(&Vector) -> (Vector, Matrix),
        x: Vector,
        weights: &Vector,
        floor: f64,
    ) -> Result<GaussNewtonResult, SolveError> {
        assert_eq!(weights.len(), x.len(), "one weight per unknown");
        assert!(weights.values().iter().all(|&w| w > 0.0), "weights are positive");
        assert!(floor > 0.0, "the floor is positive, got {floor}");
        let inverse_weights: Vec<f64> = weights.values().iter().map(|w| 1.0 / w).collect();
        let refined = restore(&mut residuals, x, &inverse_weights, floor, Budget::FULL)?;
        Ok(GaussNewtonResult {
            x: refined.x,
            jacobian: refined.jacobian,
            residual: refined.norm,
        })
    }
}

/// An iterate of Gauss-Newton with its residuals' largest absolute value and its Jacobian.
struct Iterate {
    x: Vector,
    norm: f64,
    jacobian: Matrix,
}

/// How long [`restore`] goes on.
#[derive(Clone, Copy, Debug)]
struct Budget {
    /// Most steps.
    steps: usize,
    /// Most shrinkings of a step.
    shrinks: usize,
    /// The steps after which each further one has to leave at most a share of the largest residual, and that share.
    progress: Option<(usize, f64)>,
}

impl Budget {
    /// Of the restoring phase of [`GaussNewton::solve`].
    const FULL: Budget = Budget {
        steps: GN_MAX_STEPS,
        shrinks: GN_MAX_SHRINKS,
        progress: None,
    };
    /// Of a part of [`GaussNewton::follow`].
    const PART: Budget = Budget {
        steps: GN_PART_STEPS,
        shrinks: GN_MAX_SHRINKS,
        progress: None,
    };
    /// Of a slide of [`GaussNewton::solve`].
    const SLIDE: Budget = Budget {
        steps: GN_MAX_STEPS,
        shrinks: GN_SLIDE_SHRINKS,
        progress: Some((GN_PART_STEPS, GN_SLIDE_FALL)),
    };

    /// Whether a restoring that has taken `taken` steps goes on after the last one took the largest residual from
    /// `before` to `now`.
    fn goes_on(&self, taken: usize, before: f64, now: f64) -> bool {
        self.progress
            .is_none_or(|(free, share)| taken <= free || now <= share * before)
    }
}

/// Phase 1 of [`GaussNewton::solve`]: steps of minimal weighted norm from `x` within `budget`, until the largest
/// residual is below `target` or no step improves any more; returns the last accepted iterate, solved or not.
fn restore(
    residuals: &mut impl FnMut(&Vector) -> (Vector, Matrix),
    x: Vector,
    inverse_weights: &[f64],
    target: f64,
    budget: Budget,
) -> Result<Iterate, SolveError> {
    let n = x.len();
    let (mut r, jacobian) = evaluate(residuals, &x);
    let mut current = Iterate {
        norm: r.max_abs(),
        x,
        jacobian,
    };
    for taken in 1..=budget.steps {
        if current.norm < target {
            break;
        }
        let before = current.norm;
        Trace::count(Counter::GaussNewtonSteps, 1);
        let mut step = DampedEquations::new(&current.jacobian, inverse_weights)?.correction(&r);
        let mut improved = false;
        for _ in 0..=budget.shrinks {
            let candidate = Vector::from_values((0..n).map(|i| current.x[i] - step[i]).collect());
            let (rc, jc) = evaluate(residuals, &candidate);
            let nc = rc.max_abs();
            if nc < current.norm {
                (current, r) = (
                    Iterate {
                        x: candidate,
                        norm: nc,
                        jacobian: jc,
                    },
                    rc,
                );
                improved = true;
                break;
            }
            for s in step.values_mut() {
                *s *= GN_SHRINK;
            }
        }
        if !improved || !budget.goes_on(taken, before, current.norm) {
            break;
        }
    }
    Ok(current)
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

/// The equations linearized at an iterate, ready to be solved for moves of minimal weighted norm: the damped matrix
/// J·W⁻¹·Jᵀ + λ·D², decomposed once for all right sides as D·(D⁻¹·J·W⁻¹·Jᵀ·D⁻¹ + λ·I)·D. D holds the lengths of the
/// rows of J in the weighted norm, those shorter than 1 as 1, and λ is [`GN_DAMPING`] times the largest diagonal entry
/// of the first term: so a long gradient of one equation does not damp the others.
///
/// An equation of a system of constraints depends on the few unknowns of what it relates, so every product takes only
/// the entries of J that are not zero ([`SparseRows`]). Each sum is, bit for bit, that over all entries in the order of
/// the unknowns: it begins at +0.0, and the terms left out are products with zero, ±0, which change no such sum.
///
/// Invariant: `lengths` are those of the `rows` of J in the norm of the weights, at least 1, and `decomposed` is the
/// decomposition of the matrix divided by them. Established by [`DampedEquations::new`].
///
/// # Cost
/// The entries of J that are not zero and the envelope of the decomposition, at most m² / 2 numbers for m equations.
struct DampedEquations<'w> {
    rows: SparseRows,
    inverse_weights: &'w [f64],
    lengths: Vec<f64>,
    decomposed: Cholesky,
}

impl<'w> DampedEquations<'w> {
    /// The equations with the Jacobian `j` and the inverses of the weights of the unknowns.
    ///
    /// # Preconditions
    /// The entries of J are finite.
    ///
    /// # Errors
    /// [`SolveError::Singular`] if J·W⁻¹·Jᵀ is zero.
    ///
    /// # Cost
    /// O(m · n) for the entries that are not zero, and for z of them per equation and the envelope of J·W⁻¹·Jᵀ (row a
    /// from the first equation that shares an unknown with a) O(z) per entry of the envelope and its decomposition
    /// ([`SymmetricEnvelope::cholesky_raised`]), at most O(m² · z + m³); the envelope and 2 n numbers, freed at the
    /// end.
    fn new(j: &Matrix, inverse_weights: &'w [f64]) -> Result<DampedEquations<'w>, SolveError> {
        let (m, n) = (j.rows(), j.columns());
        let rows = SparseRows::of(j);
        // Per unknown the first equation that holds it.
        let mut first_with = vec![m; n];
        let first: Vec<usize> = (0..m)
            .map(|a| {
                rows.row(a).fold(a, |first, (k, _)| {
                    first_with[k] = first_with[k].min(a);
                    first.min(first_with[k])
                })
            })
            .collect();
        let mut gram = SymmetricEnvelope::zeros(first);
        // Row a of J·W⁻¹, zero but at the entries of the row at hand.
        let mut weighted = vec![0.0; n];
        for a in 0..m {
            for (k, value) in rows.row(a) {
                weighted[k] = value * inverse_weights[k];
            }
            for b in gram.first(a)..=a {
                gram.add(a, b, rows.row(b).fold(0.0, |s, (k, value)| s + weighted[k] * value));
            }
            for (k, _) in rows.row(a) {
                weighted[k] = 0.0;
            }
        }
        let lengths: Vec<f64> = (0..m).map(|a| f64::max(crate::sqrt(gram.at(a, a)), 1.0)).collect();
        gram.scale_down(&lengths);
        let largest = (0..m).fold(0.0, |l: f64, a| l.max(gram.at(a, a)));
        Ok(DampedEquations {
            rows,
            inverse_weights,
            lengths,
            decomposed: gram.cholesky_raised(GN_DAMPING * largest)?,
        })
    }

    /// The damped move of minimal weighted norm that changes the linearized residuals by `v`,
    /// W⁻¹·Jᵀ·(J·W⁻¹·Jᵀ + λ·D²)⁻¹·v: with `v` = r the negated step of restoring.
    ///
    /// # Cost
    /// O(m²) for the decomposition within its envelope and O(m · z) for the products.
    fn correction(&self, v: &Vector) -> Vector {
        let shortened = v.values().iter().zip(&self.lengths).map(|(v, length)| v / length);
        let y = self.decomposed.solve(&Vector::from_values(shortened.collect()));
        let mut correction = Vector::zeros(self.inverse_weights.len());
        for a in 0..v.len() {
            for (k, value) in self.rows.row(a) {
                correction[k] += value * y[a] / self.lengths[a];
            }
        }
        for (c, w) in correction.values_mut().iter_mut().zip(self.inverse_weights) {
            *c *= w;
        }
        correction
    }

    /// J·`x`: how the move `x` changes the linearized residuals.
    ///
    /// # Cost
    /// O(m · z).
    fn change(&self, x: &Vector) -> Vector {
        let sum = |a: usize| self.rows.row(a).fold(0.0, |s, (k, value)| s + value * x[k]);
        Vector::from_values((0..self.rows.count()).map(sum).collect())
    }

    /// The part of the move `d` that the linearized equations leave free: d less its damped part that they hold, taken
    /// off again and again until that is shorter than `target`.
    ///
    /// The damping keeps back the share λ / (σ + λ) of what the equations hold along a direction with the eigenvalue σ
    /// of the damped matrix. λ is relative to the largest eigenvalue, and an equation of heavy unknowns alone has one
    /// smaller by their weight: at [`DRAG_WEIGHT`] the share is 10⁻⁶ and more, and of a move of millimetres more is
    /// kept back than the solver aims at. Such a rest leads off the solutions, not along them, however short it is.
    /// Every pass takes the share of what the last one left, so the third is usually the last. A direction the damping
    /// holds back by more than half (an equation all but redundant) ends the passes: [`GN_SHRINK`] bounds how a pass
    /// has to shrink from the last.
    ///
    /// # Preconditions
    /// `target` > 0.
    ///
    /// # Cost
    /// Per pass a correction and a product with J.
    fn free_part(&self, d: &Vector, target: f64) -> Vector {
        let mut free = d.clone();
        let mut last = f64::INFINITY;
        loop {
            let held = self.correction(&self.change(&free));
            for (x, h) in free.values_mut().iter_mut().zip(held.values()) {
                *x -= h;
            }
            let taken = held.max_abs();
            let shrinks = taken <= GN_SHRINK * last;
            if taken < target || !shrinks {
                return free;
            }
            last = taken;
        }
    }
}

/// The entries of a matrix that are not zero, row by row.
///
/// Invariant: `start` has one entry per row and one at the end, ascending; the entries of row i are those from
/// `start[i]` to `start[i + 1]`, (column, value) with the columns ascending. Established by [`SparseRows::of`].
///
/// # Cost
/// 16 bytes per entry that is not zero and 8 per row.
struct SparseRows {
    start: Vec<usize>,
    entries: Vec<(usize, f64)>,
}

impl SparseRows {
    /// The entries of `matrix` that are not zero.
    ///
    /// # Cost
    /// O(m · n) for reading the matrix.
    fn of(matrix: &Matrix) -> SparseRows {
        let mut start = Vec::with_capacity(matrix.rows() + 1);
        let mut entries = Vec::new();
        start.push(0);
        for i in 0..matrix.rows() {
            entries.extend(
                matrix
                    .row(i)
                    .iter()
                    .copied()
                    .enumerate()
                    .filter(|&(_, value)| value != 0.0),
            );
            start.push(entries.len());
        }
        SparseRows { start, entries }
    }

    /// The number of rows of the matrix.
    fn count(&self) -> usize {
        self.start.len() - 1
    }

    /// The entries of row `i` that are not zero, (column, value), the columns ascending.
    fn row(&self, i: usize) -> impl Iterator<Item = (usize, f64)> + '_ {
        self.entries[self.start[i]..self.start[i + 1]].iter().copied()
    }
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

    /// The share of its size, and of 1 below it, by which a root may differ between two ways of finding it and still
    /// be the same root: the accuracy of a measurement, far above the rounding of either way and far below what a
    /// wrong root differs by.
    const SAME_ROOT: f64 = crate::MEASURE_ACCURACY;

    #[test]
    fn a_fixed_point_check_covers_a_family_of_coupled_solutions() {
        // x² + y = a, y − x = 0 for 1.99 ≤ a ≤ 2.01. The positive
        // root lies near (1, 1). The other root is outside the box.
        let residual = [Range::new(-0.01, 0.01), Range::point(0.0)];
        let jacobian = [
            [Range::new(1.5, 2.5), Range::point(1.0)],
            [Range::point(-1.0), Range::point(1.0)],
        ];
        let bounds = Newton::certified_error(residual, jacobian, [0.25, 0.5]).expect("the positive root");
        for a in [1.99, 2.0, 2.01] {
            let error = ((crate::sqrt(1.0 + 4.0 * a) - 1.0) / 2.0 - 1.0).abs();
            assert!(bounds.iter().all(|b| error <= b.value() && b.value() < 0.01));
        }
        assert!(Newton::certified_error(residual, jacobian, [0.001; 2]).is_none());
    }

    #[test]
    fn a_small_residual_alone_cannot_certify_a_zero() {
        let residual = [Range::point(0.0)];
        for slope in [Range::ALL, Range::point(0.0), Range::new(-1.0, 2.0)] {
            assert!(Newton::certified_error(residual, [[slope]], [1.0]).is_none());
        }
        assert!(Newton::certified_error(residual, [[Range::new(1.0, 2.0)]], [1.0]).is_some());
    }

    #[test]
    fn a_held_newton_stays_where_the_caller_holds_it() {
        // x³ − 4x from 1: the first full step lands on the root −2 (the general case, free). Held to x > 0 every
        // candidate below 0 is refused and its step shrunk: the iterates approach the root 0 from above, halving per
        // step (the full step lands just below 0 each time), and do not reach the target within the steps: Newton
        // fails instead of taking a root the caller does not hold.
        let f = |x: &[f64; 1]| ([x[0] * x[0] * x[0] - 4.0 * x[0]], [[3.0 * x[0] * x[0] - 4.0]]);
        let bounds = ([-10.0], [10.0]);
        let budget = (NEWTON_MAX_STEPS, GN_MAX_SHRINKS);
        let free = Newton::solve_within(f, [1.0], bounds, 1e-12, budget).expect("a root");
        assert!((free[0] + 2.0).abs() < 1e-9, "{free:?}");
        let mut asked = Vec::new();
        let held = Newton::solve_held(
            |x: &[f64; 1]| {
                asked.push(x[0]);
                let (v, j) = f(x);
                (v, j, x[0] > 0.0)
            },
            [1.0],
            bounds,
            1e-12,
            budget,
        );
        assert_eq!(held, Err(SolveError::NotConverged));
        assert!(
            asked.contains(&-2.0),
            "the full first step was asked and refused: {asked:?}"
        );
        // The special case: held everywhere, the same root as free within the accuracy of a measurement.
        let everywhere = Newton::solve_held(
            |x: &[f64; 1]| {
                let (v, j) = f(x);
                (v, j, true)
            },
            [1.0],
            bounds,
            1e-12,
            budget,
        );
        let everywhere = everywhere.expect("a root");
        assert!(
            (everywhere[0] - free[0]).abs() <= SAME_ROOT * free[0].abs().max(1.0),
            "{everywhere:?} against {free:?}"
        );
        // From a start it does not hold, here the root −2 itself, no iterate is taken: the caller starts elsewhere.
        let unheld = Newton::solve_held(
            |x: &[f64; 1]| {
                let (v, j) = f(x);
                (v, j, x[0] > 0.0)
            },
            [-2.0],
            bounds,
            1e-12,
            budget,
        );
        assert_eq!(unheld, Err(SolveError::Unheld));
    }
    use crate::accuracy::{CONSTRAINT_TARGET, MODEL_EXTENT};
    use crate::math::{cos, log2, sin, sqrt};

    #[test]
    fn the_constants_of_gauss_newton_keep_their_relations() {
        // The slides from across the model space down to the constraint target fit into the steps.
        assert!(log2(MODEL_EXTENT / CONSTRAINT_TARGET) < GN_MAX_STEPS as f64);
        // The damping lies orders of magnitude above the pivot that counts as zero, and leaves of a residual of
        // 100 mm no more than the order of the constraint target after one step.
        const { assert!(GN_DAMPING >= 1e3 * SINGULAR_PIVOT) };
        const { assert!(GN_DAMPING * 100.0 <= 10.0 * CONSTRAINT_TARGET) };
        // The shortest step tried changes practically nothing.
        let shortest = (0..GN_MAX_SHRINKS).fold(1.0, |f, _| f * GN_SHRINK);
        assert!(shortest < 1e-8);
        // The parts of a followed solution are powers of two, so that their sums are exact.
        const { assert!(GN_LEAST_PART * 1024.0 == 1.0 && GN_PART * 16.0 == 1.0) };
        const { assert!(GN_PART_STEPS < GN_MAX_STEPS) };
        // A slide that falls by the least share comes back from across the model space within the steps.
        assert!(log2(MODEL_EXTENT / CONSTRAINT_TARGET) / -log2(GN_SLIDE_FALL) < (GN_MAX_STEPS - GN_PART_STEPS) as f64);
    }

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
        // The root 3 lies outside [0, 2]: the iterates stay in the box, and the solve ends held on the bound 2. As the
        // gradient of ½·(x − 3)² that is the minimum within the bounds; as an equation, a failure to converge.
        let mut seen = Vec::new();
        let result = Newton::minimize(
            |x: &[f64; 1]| {
                seen.push(x[0]);
                ([x[0] - 3.0], [[1.0]])
            },
            [1.0],
            [0.0],
            [2.0],
            1e-12,
        );
        assert_eq!(result, Err(SolveError::Beyond));
        assert!(seen.iter().all(|&x| (0.0..=2.0).contains(&x)));
        assert!(seen.contains(&2.0));
        let equation = Newton::solve(|x: &[f64; 1]| ([x[0] - 3.0], [[1.0]]), [1.0], [0.0], [2.0], 1e-12);
        assert_eq!(equation, Err(SolveError::NotConverged));
    }

    #[test]
    fn newton_holds_an_unknown_on_its_bound_and_steps_on_in_the_others() {
        // The root lies a rounding beyond the bound y ≥ 0, from a start on the bound: the step across it would be
        // shortened to nothing; held there, x goes its way, and the residual at the bound is within the target.
        let result = Newton::solve(
            |x: &[f64; 2]| ([x[0] - 1.0, x[1] + 1e-14], [[1.0, 0.0], [0.0, 1.0]]),
            [0.0, 0.0],
            [-2.0, 0.0],
            [2.0, 2.0],
            1e-12,
        );
        assert_eq!(result, Ok([1.0, 0.0]));
        // Pointing inside from the bound, the unknown leaves it as before.
        let inside = Newton::solve(
            |x: &[f64; 2]| ([x[0] - 1.0, x[1] - 0.5], [[1.0, 0.0], [0.0, 1.0]]),
            [0.0, 0.0],
            [-2.0, 0.0],
            [2.0, 2.0],
            1e-12,
        );
        assert_eq!(inside, Ok([1.0, 0.5]));
    }

    #[test]
    fn newton_held_on_its_bounds_in_every_unknown_stops_at_once_with_the_same_error() {
        // The root 3 lies beyond the bound 2, the start on it: the step points across the bound and is held. The
        // general case, a start inside the box, ends on the bound with the same error after its shrinks; held from
        // the start, the solve evaluates f once. The minimum of ½·(x − 3)² within the bounds is no failure; the same
        // system solved as an equation is.
        let solve = |start: f64, minimum: bool| {
            let mut evaluations = 0;
            let f = |x: &[f64; 1]| {
                evaluations += 1;
                ([x[0] - 3.0], [[1.0]])
            };
            let result = if minimum {
                Newton::minimize(f, [start], [0.0], [2.0], 1e-12)
            } else {
                Newton::solve(f, [start], [0.0], [2.0], 1e-12)
            };
            (result, evaluations)
        };
        let (general, _) = solve(1.0, true);
        let (held, evaluations) = solve(2.0, true);
        assert_eq!((general, held), (Err(SolveError::Beyond), Err(SolveError::Beyond)));
        assert_eq!(evaluations, 1);
        let (general, _) = solve(1.0, false);
        let (held, evaluations) = solve(2.0, false);
        assert_eq!(
            (general, held),
            (Err(SolveError::NotConverged), Err(SolveError::NotConverged))
        );
        assert_eq!(evaluations, 1);
        // Held in one unknown only, the other still moves, and the solve runs on as before: its step does not lower the
        // largest residual, that of the held unknown, and the solve ends without the other equation solved, a failure.
        let partly = Newton::solve(
            |x: &[f64; 2]| ([x[0] - 3.0, x[1] - 1.0], [[1.0, 0.0], [0.0, 1.0]]),
            [2.0, 0.0],
            [0.0, 0.0],
            [2.0, 2.0],
            1e-12,
        );
        assert_eq!(partly, Err(SolveError::NotConverged));
    }

    #[test]
    fn newton_beyond_its_bounds_is_no_failure_to_converge_and_is_counted_as_none() {
        // The gradient of (x − 3)² + (y − 1)² over [0, 2]²: the nearest point within the box is (2, 1), held in x. From
        // a start with y solved, and from one with y off, whose step in y is that of the function on the bound x = 2,
        // the solve ends there beyond the bounds and counts no NotConverged.
        // Solved as equations, the end held on the bound is a failure to converge, counted.
        let gradient = |x: &[f64; 2]| ([2.0 * (x[0] - 3.0), 2.0 * (x[1] - 1.0)], [[2.0, 0.0], [0.0, 2.0]]);
        let solve = |start: [f64; 2], minimum: bool| {
            let (result, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
                if minimum {
                    Newton::minimize(gradient, start, [0.0, 0.0], [2.0, 2.0], 1e-12)
                } else {
                    Newton::solve(gradient, start, [0.0, 0.0], [2.0, 2.0], 1e-12)
                }
            });
            (result, record.expect("recorded").counters.get(Counter::NotConverged))
        };
        assert_eq!(solve([0.5, 1.0], true), (Err(SolveError::Beyond), 0));
        assert_eq!(solve([0.5, 0.0], true), (Err(SolveError::Beyond), 0));
        assert_eq!(solve([0.5, 1.0], false), (Err(SolveError::NotConverged), 1));
        let first = gradient(&[0.5, 0.0]);
        assert_eq!(
            Newton::minimum_from(gradient, first, [0.5, 0.0], [0.0, 0.0], [2.0, 2.0], 1e-12),
            Ok(Minimum::OnBounds([2.0, 1.0]))
        );
    }

    #[test]
    fn a_minimum_on_a_bound_is_the_minimum_of_the_function_restricted_to_it() {
        // φ = (x − 3)² + (y − 1)² + c·(x − 3)·(y − 1) over [0, 2] × [−10, 10], c = 1: its minimum 3, 1 lies beyond x =
        // 2. Held on x = 2, the others step by the Hessian restricted to them: the minimum within the box is that of
        // φ(2, y), the general case, a solve of one unknown, at y = 1 + c / 2. From every start, also those whose full
        // step would move x and so mislead the step of y.
        let c = 1.0;
        let gradient = |x: &[f64; 2]| {
            let (a, b) = (x[0] - 3.0, x[1] - 1.0);
            ([2.0 * a + c * b, 2.0 * b + c * a], [[2.0, c], [c, 2.0]])
        };
        let on_bound = |y: &[f64; 1]| ([2.0 * (y[0] - 1.0) + c * (2.0 - 3.0)], [[2.0]]);
        let restricted = Newton::minimize(on_bound, [5.0], [-10.0], [10.0], 1e-12).expect("a minimum inside");
        for start in [[2.0, 5.0], [1.0, 5.0], [1.9, -3.0], [0.0, 10.0]] {
            let (result, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
                Newton::minimum_from(gradient, gradient(&start), start, [0.0, -10.0], [2.0, 10.0], 1e-12)
            });
            let Ok(Minimum::OnBounds([x, y])) = result else {
                panic!("held on x = 2 from {start:?}, got {result:?}")
            };
            assert_eq!(x, 2.0, "{start:?}");
            assert!(
                (y - restricted[0]).abs() < 1e-12,
                "{start:?}: {y} against {restricted:?}"
            );
            assert_eq!(record.expect("recorded").counters.get(Counter::NotConverged), 0);
        }
        // The minimum inside a larger box is stationary, and the same as without bounds.
        let inside = Newton::minimum_from(
            gradient,
            gradient(&[1.0, 5.0]),
            [1.0, 5.0],
            [0.0, -10.0],
            [4.0, 10.0],
            1e-12,
        );
        let Ok(Minimum::Stationary([x, y])) = inside else {
            panic!("a minimum inside, got {inside:?}")
        };
        assert!((x - 3.0).abs() < 1e-12 && (y - 1.0).abs() < 1e-12, "{x}, {y}");
    }

    #[test]
    fn a_minimum_held_on_a_bound_by_a_step_towards_a_maximum_is_a_failure_to_converge() {
        // The gradient g = 4 − x² over [0, 1] from 0.5: the Hessian −2·x is negative, and the Newton step g / (2·x)
        // points beyond the bound 1, where the iterate ends held. The gradient there, 3, points into the box: the
        // function falls into it, and its minimum within the bounds is not the bound. A failure to converge, counted;
        // judged by the side of the step, as before, it was the minimum beyond the bound.
        let gradient = |x: &[f64; 1]| ([4.0 - x[0] * x[0]], [[-2.0 * x[0]]]);
        let (result, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            Newton::minimize(gradient, [0.5], [0.0], [1.0], 1e-12)
        });
        assert_eq!(result, Err(SolveError::NotConverged));
        assert_eq!(record.expect("recorded").counters.get(Counter::NotConverged), 1);
        // On the lower bound the sides turn: g = x² − 4 over [−1, 0] from −0.5 ends held on −1 with g = −3 < 0.
        let mirrored = |x: &[f64; 1]| ([x[0] * x[0] - 4.0], [[2.0 * x[0]]]);
        assert_eq!(
            Newton::minimize(mirrored, [-0.5], [-1.0], [0.0], 1e-12),
            Err(SolveError::NotConverged)
        );
    }

    #[test]
    fn a_gradient_within_the_target_on_a_bound_is_a_minimum_there_and_no_minimum_beyond_it() {
        // ½·(x − 2 − 10⁻¹⁴)² over [0, 2] from the bound 2: the minimum lies a rounding beyond it, and the gradient
        // there, −10⁻¹⁴, lies within the target. The point on the bound is stationary within it, and the solve
        // converges there; from inside it converges to the bound within the target. With the minimum 10⁻⁶ beyond the
        // bound the gradient there lies beyond the target, pointing out of the box: `Beyond`.
        let gradient = |x: &[f64; 1]| ([x[0] - 2.0 - 1e-14], [[1.0]]);
        assert_eq!(Newton::minimize(gradient, [2.0], [0.0], [2.0], 1e-12), Ok([2.0]));
        let inside = Newton::minimize(gradient, [1.0], [0.0], [2.0], 1e-12).expect("stationary within the target");
        assert!((inside[0] - 2.0).abs() <= 1e-12, "{inside:?}");
        let farther = |x: &[f64; 1]| ([x[0] - 2.0 - 1e-6], [[1.0]]);
        assert_eq!(
            Newton::minimize(farther, [2.0], [0.0], [2.0], 1e-12),
            Err(SolveError::Beyond)
        );
        // Two unknowns, one held beyond the target and the other within it on its bound: the minimum within the
        // bounds, held in the first.
        let two = |x: &[f64; 2]| ([x[0] - 3.0, x[1] + 1e-14], [[1.0, 0.0], [0.0, 1.0]]);
        assert_eq!(
            Newton::minimize(two, [1.0, 0.0], [0.0, 0.0], [2.0, 2.0], 1e-12),
            Err(SolveError::Beyond)
        );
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
    fn newton_within_a_budget_runs_as_the_full_one_until_it_ends_and_stays_within_its_evaluations() {
        // The special case against the general one: where Newton converges within the budget, the same iterates.
        let system = |x: &[f64; 2]| {
            let values = [x[0] * x[0] + x[1] * x[1] - 4.0, x[0] - x[1]];
            (values, [[2.0 * x[0], 2.0 * x[1]], [1.0, -1.0]])
        };
        let (start, bounds) = ([1.0, 1.5], ([0.0, 0.0], [4.0, 4.0]));
        let (mut general, mut special) = (Vec::new(), Vec::new());
        let plain = Newton::solve(
            |x: &[f64; 2]| {
                general.push(*x);
                system(x)
            },
            start,
            bounds.0,
            bounds.1,
            1e-12,
        );
        let within = Newton::solve_within(
            |x: &[f64; 2]| {
                special.push(*x);
                system(x)
            },
            start,
            bounds,
            1e-12,
            (8, 4),
        );
        assert_eq!(plain, within);
        assert_eq!(general, special);
        // Without a root (x² + 1, a parabola above zero) the full budget runs its steps and shrinkings, a small one
        // ends after at most steps · (shrinks + 1) evaluations besides the first.
        let mut calls = 0;
        let none = Newton::solve_within(
            |x: &[f64; 1]| {
                calls += 1;
                ([x[0] * x[0] + 1.0], [[2.0 * x[0]]])
            },
            [0.3],
            ([-10.0], [10.0]),
            1e-12,
            (3, 2),
        );
        assert_eq!(none, Err(SolveError::NotConverged));
        assert!(calls <= 1 + 3 * 3, "{calls} evaluations");
        let mut full_calls = 0;
        let full = Newton::solve(
            |x: &[f64; 1]| {
                full_calls += 1;
                ([x[0] * x[0] + 1.0], [[2.0 * x[0]]])
            },
            [0.3],
            [-10.0],
            [10.0],
            1e-12,
        );
        assert_eq!(full, Err(SolveError::NotConverged));
        assert!(full_calls > calls, "{full_calls} against {calls}");
    }

    #[test]
    fn newton_from_a_known_start_runs_as_from_the_start_with_one_call_fewer() {
        let system = |x: &[f64; 2]| {
            let values = [x[0] * x[0] + x[1] * x[1] - 4.0, x[0] - x[1]];
            (values, [[2.0 * x[0], 2.0 * x[1]], [1.0, -1.0]])
        };
        let start = [1.0, 1.5];
        let (lower, upper) = ([0.0, 0.0], [4.0, 4.0]);
        let (mut general, mut special) = (Vec::new(), Vec::new());
        let plain = Newton::solve(
            |x: &[f64; 2]| {
                general.push(*x);
                system(x)
            },
            start,
            lower,
            upper,
            1e-12,
        );
        let given = Newton::solve_from(
            |x: &[f64; 2]| {
                special.push(*x);
                system(x)
            },
            system(&start),
            start,
            lower,
            upper,
            1e-12,
        );
        assert_eq!(plain, given);
        assert_eq!(general[0], start);
        assert_eq!(
            general[1..],
            special[..],
            "the same iterates, without the call at the start"
        );
    }

    #[test]
    fn newton_from_a_start_that_is_a_solution_never_calls_the_system() {
        let x = Newton::solve_from(
            |_: &[f64; 1]| -> ([f64; 1], [[f64; 1]; 1]) { panic!("the start is converged") },
            ([0.0], [[1.0]]),
            [3.0],
            [0.0],
            [4.0],
            1e-12,
        );
        assert_eq!(x, Ok([3.0]));
    }

    #[test]
    fn small_solve_pivots() {
        let x = solve_small([[0.0, 1.0], [1.0, 0.0]], [2.0, 3.0]).expect("regular");
        assert_eq!(x, [3.0, 2.0]);
        assert_eq!(solve_small([[1.0, 2.0], [2.0, 4.0]], [1.0, 1.0]), None);
    }

    #[test]
    fn a_small_solve_over_some_unknowns_leaves_out_the_others() {
        // Over every unknown it is the general solve; over some, the solve of their rows and columns alone, the others
        // 0.
        let a = [[4.0, 1.0, 2.0], [1.0, 3.0, 0.5], [2.0, 0.5, 5.0]];
        let b = [1.0, 2.0, 3.0];
        assert_eq!(solve_small_over(a, b, [true; 3]), solve_small(a, b));
        let x = solve_small_over(a, b, [true, false, true]).expect("regular");
        let general = solve_small([[4.0, 2.0], [2.0, 5.0]], [1.0, 3.0]).expect("regular");
        assert_eq!(x, [general[0], 0.0, general[1]]);
        assert_eq!(solve_small_over(a, b, [false; 3]), Some([0.0; 3]));
        // Singular as a whole and regular over a part, and the other way round.
        let singular = [[1.0, 2.0], [2.0, 4.0]];
        assert_eq!(solve_small_over(singular, [1.0, 1.0], [true, true]), None);
        assert_eq!(solve_small_over(singular, [1.0, 1.0], [false, true]), Some([0.0, 0.25]));
        let zero_corner = [[0.0, 1.0], [1.0, 0.0]];
        assert!(solve_small_over(zero_corner, [1.0, 1.0], [true, true]).is_some());
        assert_eq!(solve_small_over(zero_corner, [1.0, 1.0], [true, false]), None);
        // A NaN outside the free rows and columns is left out with them.
        assert_eq!(
            solve_small_over([[1.0, f64::NAN], [f64::NAN, 1.0]], [2.0, 1.0], [true, false]),
            Some([2.0, 0.0])
        );
    }

    #[test]
    fn a_minimum_gives_its_point_wherever_it_lies() {
        assert_eq!(Minimum::Stationary([1.0]).point(), [1.0]);
        assert_eq!(Minimum::OnBounds([2.0]).point(), [2.0]);
        assert_eq!(Minimum::Stationary(1.0).or_beyond(), Ok(1.0));
        assert_eq!(Minimum::OnBounds(2.0).or_beyond(), Err(SolveError::Beyond));
        assert_eq!(Minimum::Stationary(1.0).map(|x| x * 2.0), Minimum::Stationary(2.0));
        assert_eq!(Minimum::OnBounds(1.0).map(|x| x * 2.0), Minimum::OnBounds(2.0));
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
        let result = GaussNewton::solve(residuals, Vector::zeros(2), &Vector::zeros(2), &weights, 1e-12, 1e-10)
            .expect("converges");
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
        let result = GaussNewton::solve(residuals, Vector::zeros(2), &Vector::zeros(2), &weights, 1e-12, 1e-10)
            .expect("converges");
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
        let result = GaussNewton::solve(residuals, start.clone(), &start, &weights, 1e-13, 1e-11).expect("converges");
        assert!((result.x[0] - target.0).abs() <= 1e-11 && (result.x[1] - target.1).abs() <= 1e-11);
    }

    #[test]
    fn an_equation_with_a_long_gradient_does_not_hold_back_what_others_say_nearly_alike() {
        // 2400 · x = 2400 beside two equations in y and z whose gradients differ by an angle of about 0.005, and one
        // that depends on nothing: linear, so solved in the first step but for what the damping keeps back.
        let evaluations = std::cell::Cell::new(0);
        let residuals = |v: &Vector| {
            evaluations.set(evaluations.get() + 1);
            let r = vec![2400.0 * (v[0] - 1.0), v[1] + v[2] - 1.0, v[1] + 1.01 * v[2] - 2.0, 0.0];
            let j = vec![2400.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 1.0, 1.01, 0.0, 0.0, 0.0];
            (Vector::from_values(r), Matrix::from_rows(4, 3, j))
        };
        let (start, weights) = (Vector::zeros(3), Vector::from_values(vec![1.0; 3]));
        let found = GaussNewton::solve(residuals, start.clone(), &start, &weights, 1e-9, 1e-7).expect("converges");
        for (value, expected) in found.x.values().iter().zip([1.0, -99.0, 100.0]) {
            assert!((value - expected).abs() < 1e-6, "{value} for {expected}");
        }
        // The start and three steps, each of which leaves about 10⁻⁵ of the last.
        assert!(evaluations.get() <= 4, "{} evaluations", evaluations.get());
    }

    #[test]
    fn an_equation_that_changes_nothing_at_first_order_moves_nothing() {
        // x = 1 beside an equation at a maximum: it is as good as holds, and its gradient by y is rounding alone.
        let residuals = |v: &Vector| {
            (
                Vector::from_values(vec![v[0] - 1.0, 5e-8]),
                Matrix::from_rows(2, 2, vec![1.0, 0.0, 0.0, 2e-14]),
            )
        };
        let (start, weights) = (Vector::zeros(2), Vector::from_values(vec![1.0; 2]));
        let found = GaussNewton::solve(residuals, start.clone(), &start, &weights, 1e-9, 1e-7).expect("converges");
        assert!(
            (found.x[0] - 1.0).abs() < 1e-9 && found.x[1].abs() < 1e-9,
            "{:?}",
            found.x
        );
    }

    #[test]
    fn a_slide_beside_the_solutions_over_a_long_lever_comes_back_to_them() {
        // Two points 10 and 20 m out on the line through the origin and a point half a millimetre beside it, the
        // farther one pulled 3 m across: the short end turns by an angle that the slide, which is straight, misses by
        // hundreds of millimetres out there.
        let distance = |s: [f64; 2], p: [f64; 2]| {
            let length = sqrt(s[0] * s[0] + s[1] * s[1]);
            let u = [s[0] / length, s[1] / length];
            let (across, along) = (u[0] * p[1] - u[1] * p[0], u[0] * p[0] + u[1] * p[1]);
            // The unit vector turns by the part of a move of s across it.
            let by_s = [u[1] * along / length, -u[0] * along / length];
            (across, by_s, [-u[1], u[0]])
        };
        let residuals = |v: &Vector| {
            let short = [v[0], v[1]];
            let (near, near_by_s, near_by_p) = distance(short, [v[2], v[3]]);
            let (far, far_by_s, far_by_p) = distance(short, [v[4], v[5]]);
            let [a, b] = near_by_s;
            let [c, d] = far_by_s;
            let j = vec![
                a,
                b,
                near_by_p[0],
                near_by_p[1],
                0.0,
                0.0, //
                c,
                d,
                0.0,
                0.0,
                far_by_p[0],
                far_by_p[1],
            ];
            (Vector::from_values(vec![near, far]), Matrix::from_rows(2, 6, j))
        };
        let start = Vector::from_values(vec![0.5, 0.0, 10_000.0, 0.0, 20_000.0, 0.0]);
        let weights = Vector::from_values(vec![1.0, 1.0, 1.0, 1.0, DRAG_WEIGHT, DRAG_WEIGHT]);
        for (x, y) in [
            (3e3, 3e3),
            (0.0, 3e3),
            (-3e3, 3e3),
            (-3e3, -1e3),
            (1e3, -2e3),
            (0.0, 1e3),
        ] {
            let mut anchor = start.clone();
            (anchor[4], anchor[5]) = (20_000.0 + x, y);
            let found = GaussNewton::solve(residuals, start.clone(), &anchor, &weights, 1e-9, 1e-7).expect("converges");
            let [dx, dy] = [4, 5].map(|k| found.x[k] - anchor[k]);
            let off = sqrt(dx * dx + dy * dy);
            assert!(off < 1.0, "{off} from where it is pulled, by ({x}, {y})");
        }
    }

    #[test]
    fn slides_along_solutions_that_are_flat_only_nearby_stay_short() {
        // A point on the unit circle by an equation that bends away from linear within a hundredth of it, pulled from
        // (1, 0) towards a place far beyond (-1, 0.1): the way around takes many slides, all of them short.
        let evaluations = std::cell::Cell::new(0);
        let residuals = |v: &Vector| {
            evaluations.set(evaluations.get() + 1);
            let u = 100.0 * (v[0] * v[0] + v[1] * v[1] - 1.0);
            let by_u = 100.0 / (1.0 + u * u);
            let j = vec![2.0 * v[0] * by_u, 2.0 * v[1] * by_u];
            (Vector::from_values(vec![crate::atan(u)]), Matrix::from_rows(1, 2, j))
        };
        let (start, weights) = (Vector::from_values(vec![1.0, 0.0]), Vector::from_values(vec![1.0; 2]));
        let anchor = Vector::from_values(vec![-50.0, 5.0]);
        let found = GaussNewton::solve(residuals, start, &anchor, &weights, 1e-9, 1e-7).expect("converges");
        let length = sqrt(anchor.values().iter().map(|a| a * a).sum::<f64>());
        for (value, wanted) in found.x.values().iter().zip(anchor.values()) {
            assert!(
                (value - wanted / length).abs() < 1e-3,
                "{value} for {}",
                wanted / length
            );
        }
        assert!(evaluations.get() <= 400, "{} evaluations", evaluations.get());
    }

    #[test]
    fn slides_beside_a_sharp_bend_are_given_up_soon() {
        // A point at the end of an arm that turns by the angle `turn` where the unknown it turns with goes 1 far, pulled
        // off its circle, and an unknown that is free and pulled as far. The two equations of the point have gradients
        // as long as arm times `turn`, whose difference of length 1 holds the point on the circle.
        const ARM: f64 = 100.0;
        const PULL: f64 = 10.0;
        // Up to a gradient of 10⁵ the equations are told apart; beyond it no slide comes back, and the solve ends soon.
        for (turn, is_free, most) in [(1e2, true, 5), (1e3, true, 5), (3e4, false, 150), (1e6, false, 150)] {
            let evaluations = std::cell::Cell::new(0);
            let residuals = |v: &Vector| {
                evaluations.set(evaluations.get() + 1);
                let (sin, cos) = crate::sin_cos(turn * v[0]);
                let r = vec![v[1] - ARM * cos, v[2] - ARM * sin];
                let j = vec![ARM * turn * sin, 1.0, 0.0, 0.0, -ARM * turn * cos, 0.0, 1.0, 0.0];
                (Vector::from_values(r), Matrix::from_rows(2, 4, j))
            };
            let half = ARM * sqrt(0.5);
            let start = Vector::from_values(vec![std::f64::consts::FRAC_PI_4 / turn, half, half, 0.0]);
            let anchor = Vector::from_values(vec![start[0], half + PULL, half + PULL, PULL]);
            let weights = Vector::from_values(vec![1.0; 4]);
            let found = GaussNewton::solve(residuals, start, &anchor, &weights, 1e-8, 1e-6).expect("a solution");
            assert!(found.residual <= 1e-6, "{turn}");
            assert!(
                (found.x[1] - half).abs() < 1e-6 && (found.x[2] - half).abs() < 1e-6,
                "{turn}"
            );
            assert!(!is_free || (found.x[3] - PULL).abs() < 1e-6, "{turn}: {:?}", found.x);
            assert!(evaluations.get() <= most, "{turn}: {} evaluations", evaluations.get());
        }
    }

    #[test]
    fn a_point_on_a_circle_pulled_from_far_away_goes_all_the_way_around_to_it() {
        // Each slide is a small share of the way to the anchor, but far on the circle.
        /// Slides shorter than a thousandth are not tried that far from the anchor ([`GN_CREEP_REACH`]); as much again
        /// is left where the last one was shrunk to half.
        const NEAR: f64 = 2e-3;
        for far in [1e2, 1e4, 1e6] {
            let residuals = |v: &Vector| {
                let r = sqrt(v[0] * v[0] + v[1] * v[1]);
                let j = vec![v[0] / r, v[1] / r];
                (Vector::from_values(vec![r - 1.0]), Matrix::from_rows(1, 2, j))
            };
            let start = Vector::from_values(vec![1.0, 0.0]);
            let (anchor, weights) = (
                Vector::from_values(vec![-far, 0.1 * far]),
                Vector::from_values(vec![1.0; 2]),
            );
            let found = GaussNewton::solve(residuals, start, &anchor, &weights, 1e-8, 1e-6).expect("a solution");
            let along = 1.0 / sqrt(1.01);
            assert!((found.x[0] + along).abs() < NEAR, "{far}: {:?}", found.x);
            assert!((found.x[1] - 0.1 * along).abs() < NEAR, "{far}: {:?}", found.x);
        }
    }

    /// The equations of a chain of `bodies` bodies with six unknowns each, as mates relate them: per neighbouring pair
    /// `rows` equations, each in the twelve unknowns of the pair, some of whose entries are zero as well.
    fn chain(bodies: usize, rows: usize) -> Matrix {
        const UNKNOWNS: usize = 6;
        let mut j = Matrix::zeros((bodies - 1) * rows, bodies * UNKNOWNS);
        for pair in 0..bodies - 1 {
            for r in 0..rows {
                let row = pair * rows + r;
                for k in 0..2 * UNKNOWNS {
                    let entry = ((row * 31 + k * 17) % 23) as f64 / 7.0 - 1.0;
                    j[(row, pair * UNKNOWNS + k)] = if (row + k).is_multiple_of(5) { 0.0 } else { entry };
                }
            }
        }
        j
    }

    /// [`DampedEquations::correction`] by its definition, every product over all entries of J.
    fn dense_correction(j: &Matrix, inverse_weights: &[f64], v: &Vector) -> Result<Vector, SolveError> {
        let (m, n) = (j.rows(), j.columns());
        let mut gram = Matrix::zeros(m, m);
        for a in 0..m {
            for b in 0..m {
                gram[(a, b)] = (0..n).fold(0.0, |s, k| s + j[(a.max(b), k)] * inverse_weights[k] * j[(a.min(b), k)]);
            }
        }
        let lengths: Vec<f64> = (0..m).map(|a| f64::max(sqrt(gram[(a, a)]), 1.0)).collect();
        for a in 0..m {
            for b in 0..m {
                gram[(a, b)] /= lengths[a] * lengths[b];
            }
        }
        let largest = (0..m).fold(0.0, |l: f64, a| l.max(gram[(a, a)]));
        for a in 0..m {
            gram[(a, a)] += GN_DAMPING * largest;
        }
        let shortened = (0..m).map(|a| v[a] / lengths[a]).collect();
        let y = gram.cholesky()?.solve(&Vector::from_values(shortened));
        Ok(Vector::from_values(
            (0..n)
                .map(|k| inverse_weights[k] * (0..m).fold(0.0, |s, a| s + j[(a, k)] * y[a] / lengths[a]))
                .collect(),
        ))
    }

    #[test]
    fn a_correction_from_the_entries_that_are_not_zero_is_in_every_bit_the_one_from_all() {
        let bits = |x: Vector| x.values().iter().map(|x| x.to_bits()).collect::<Vec<u64>>();
        let full = Matrix::from_rows(2, 3, vec![1.0, -2.0, 0.5, 3.0, 0.25, -1.0]);
        // More equations than unknowns are redundant, as those of a mechanism with a redundant mate.
        for j in [chain(2, 1), chain(3, 5), chain(12, 5), chain(4, 9), full] {
            let weights: Vec<f64> = (0..j.columns()).map(|k| if k % 7 == 3 { 1e-4 } else { 1.0 }).collect();
            let v = Vector::from_values((0..j.rows()).map(|i| ((i * 13) % 11) as f64 - 4.0).collect());
            let equations = DampedEquations::new(&j, &weights).expect("damped");
            let sparse = equations.correction(&v);
            let dense = dense_correction(&j, &weights, &v).expect("damped");
            assert_eq!(bits(sparse), bits(dense), "{} equations", j.rows());
            let x = Vector::from_values((0..j.columns()).map(|k| ((k * 5) % 13) as f64 - 6.0).collect());
            assert_eq!(
                bits(equations.change(&x)),
                bits(j.mul_vector(&x)),
                "{} equations",
                j.rows()
            );
        }
        // No equation depends on any unknown: singular either way.
        let zero = Matrix::zeros(2, 3);
        let v = Vector::from_values(vec![1.0, 1.0]);
        assert_eq!(DampedEquations::new(&zero, &[1.0; 3]).err(), Some(SolveError::Singular));
        assert_eq!(dense_correction(&zero, &[1.0; 3], &v), Err(SolveError::Singular));
    }

    #[test]
    fn a_solve_with_a_heavy_unknown_slides_along_the_solutions_and_ends() {
        // A train of wheels, each turning with the first by its ratio, and the first held at its place by an equation
        // of its own, all heavy unknowns: x₁ = xₖ · ratio, y = 0. The first is anchored 10 away with the weight of a
        // drag. The solution follows by one step and nothing is left to slide: a slide that kept a share of what the
        // equations hold would run off them and be restored again and again.
        let ratios = [2.0, -5.0, 0.5];
        let train = |x: &Vector| {
            let mut j = Matrix::zeros(ratios.len() + 1, ratios.len() + 2);
            let mut r = Vector::zeros(ratios.len() + 1);
            for (i, ratio) in ratios.iter().enumerate() {
                r[i] = x[0] - ratio * x[i + 2];
                j[(i, 0)] = 1.0;
                j[(i, i + 2)] = -ratio;
            }
            r[ratios.len()] = x[1];
            j[(ratios.len(), 1)] = 1.0;
            (r, j)
        };
        let n = ratios.len() + 2;
        let mut anchor = Vector::zeros(n);
        (anchor[0], anchor[1]) = (10.0, 3.0);
        let mut weights = Vector::from_values(vec![1.0; n]);
        (weights[0], weights[1]) = (DRAG_WEIGHT, DRAG_WEIGHT);
        let (result, record) = Trace::record(TraceLevel::Spans, "Test 1".to_string(), monotonic_clock, || {
            GaussNewton::solve(train, anchor.clone(), &anchor, &weights, 1e-9, 1e-7).expect("converges")
        });
        // The least of 10⁴·(x₁ − 10)² + Σ (x₁ / ratio)².
        let pull: f64 = ratios.iter().map(|r| 1.0 / (r * r)).sum();
        let first = DRAG_WEIGHT * 10.0 / (DRAG_WEIGHT + pull);
        assert!((result.x[0] - first).abs() < 1e-9, "{} against {first}", result.x[0]);
        assert!(result.x[1].abs() < 1e-9, "{}", result.x[1]);
        let steps = record.expect("recorded").counters.get(Counter::GaussNewtonSteps);
        assert!(steps <= 4, "{steps} steps for linear equations");
    }

    #[test]
    fn the_products_of_a_correction_read_only_the_entries_of_the_bodies_an_equation_relates() {
        // Ten times the bodies: an equation still has the entries of two of them, although it has ten times the
        // unknowns.
        for bodies in [5, 50] {
            let j = chain(bodies, 5);
            let rows = SparseRows::of(&j);
            for i in 0..j.rows() {
                let entries: Vec<(usize, f64)> = rows.row(i).collect();
                assert!(entries.len() <= 12, "{} entries", entries.len());
                assert!(entries.windows(2).all(|w| w[0].0 < w[1].0), "ascending columns");
                let kept = (0..j.columns()).filter(|&k| j[(i, k)] != 0.0).map(|k| (k, j[(i, k)]));
                assert_eq!(entries, kept.collect::<Vec<_>>());
            }
        }
    }

    /// y = x²: residual and Jacobian.
    fn parabola(x: &Vector) -> (Vector, Matrix) {
        (
            Vector::from_values(vec![x[1] - x[0] * x[0]]),
            Matrix::from_rows(1, 2, vec![-2.0 * x[0], 1.0]),
        )
    }

    #[test]
    fn gauss_newton_finds_the_solution_closest_to_the_start() {
        // From (1, 0) the steps of minimal norm alone end near x = 0.52; the closest point of the parabola is where
        // x − anchor is normal to it: (x − 1) + 2x·y = 0.
        let start = Vector::from_values(vec![1.0, 0.0]);
        let weights = Vector::from_values(vec![1.0, 1.0]);
        let result = GaussNewton::solve(parabola, start.clone(), &start, &weights, 1e-12, 1e-10).expect("converges");
        let (x, y) = (result.x[0], result.x[1]);
        assert!((y - x * x).abs() <= 1e-12);
        // Up to √(target · distance) ≈ 10⁻⁶, where the scatter of the solved points hides the gain of a slide.
        assert!((x - 1.0 + 2.0 * x * y).abs() <= 1e-6, "x = {x}, y = {y}");
    }

    #[test]
    fn gauss_newton_slides_from_a_solved_start_to_the_anchor() {
        // On the unit circle from (1, 0) towards (0, 2): the closest point is (0, 1).
        let circle = |x: &Vector| {
            (
                Vector::from_values(vec![x[0] * x[0] + x[1] * x[1] - 1.0]),
                Matrix::from_rows(1, 2, vec![2.0 * x[0], 2.0 * x[1]]),
            )
        };
        let start = Vector::from_values(vec![1.0, 0.0]);
        let anchor = Vector::from_values(vec![0.0, 2.0]);
        let weights = Vector::from_values(vec![1.0, 1.0]);
        let result = GaussNewton::solve(circle, start, &anchor, &weights, 1e-12, 1e-10).expect("converges");
        assert!(
            result.x[0].abs() <= 1e-9 && (result.x[1] - 1.0).abs() <= 1e-9,
            "{:?}",
            result.x
        );
    }

    #[test]
    fn gauss_newton_keeps_a_solved_start_at_the_anchor() {
        let start = Vector::from_values(vec![0.5, 0.25]);
        let weights = Vector::from_values(vec![1.0, 1.0]);
        let (result, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            GaussNewton::solve(parabola, start.clone(), &start, &weights, 1e-12, 1e-10)
        });
        assert_eq!(result.expect("solved").x, start);
        assert_eq!(record.expect("recorded").counters.get(Counter::GaussNewtonSteps), 0);
    }

    #[test]
    fn gauss_newton_keeps_heavy_unknowns_near_the_anchor() {
        // x + y = 2 from (0, 0) with the anchor (3, 0) and x heavy: x stays near 3, y takes up the rest.
        let line = |x: &Vector| {
            (
                Vector::from_values(vec![x[0] + x[1] - 2.0]),
                Matrix::from_rows(1, 2, vec![1.0, 1.0]),
            )
        };
        let anchor = Vector::from_values(vec![3.0, 0.0]);
        let weights = Vector::from_values(vec![1e4, 1.0]);
        let result = GaussNewton::solve(line, Vector::zeros(2), &anchor, &weights, 1e-12, 1e-10).expect("converges");
        // The weighted closest point: x = 3 − 1/(1 + 10⁴), y = 2 − x.
        let x = 3.0 - 1.0 / (1.0 + 1e4);
        assert!(
            (result.x[0] - x).abs() <= 1e-9 && (result.x[1] - (2.0 - x)).abs() <= 1e-9,
            "{:?}",
            result.x
        );
    }

    /// The residual of a hand from the origin to (x, y) at the angle `angle`, as a length: |v| · (the angle of v −
    /// `angle`), which a hand of no length satisfies as well.
    fn hand_at(angle: f64) -> impl Fn(&Vector) -> (Vector, Matrix) {
        move |v| {
            let (x, y) = (v[0], v[1]);
            let (length, turn) = (sqrt(x * x + y * y), crate::math::atan2(y, x) - angle);
            let entries = vec![(x * turn - y) / length, (y * turn + x) / length];
            (
                Vector::from_values(vec![length * turn]),
                Matrix::from_rows(1, 2, entries),
            )
        }
    }

    #[test]
    fn following_a_solution_turns_a_hand_that_the_direct_solve_shrinks_to_nothing() {
        let (start, weights) = (Vector::from_values(vec![10.0, 0.0]), Vector::from_values(vec![1.0; 2]));
        let length = |x: &Vector| sqrt(x[0] * x[0] + x[1] * x[1]);
        for angle in [0.5, 1.0, 1.5, -1.2] {
            let followed = GaussNewton::follow(hand_at(angle), &start, &start, &weights, 1e-8, 1e-7).expect("a way");
            let turned = crate::math::atan2(followed.x[1], followed.x[0]);
            assert!((turned - angle).abs() < 1e-7, "{turned} instead of {angle}");
            // The length is a factor of the residual, so every part takes its share of the way from it too: the
            // logarithm of the length falls by half the square of the angle.
            let expected = 10.0 * crate::math::exp(-0.5 * angle * angle);
            assert!((length(&followed.x) - expected).abs() < 0.1 * expected, "at {angle}");
        }
        // The closest hand at more than a right angle is the one of no length.
        let direct = GaussNewton::solve(hand_at(1.8), start.clone(), &start, &weights, 1e-8, 1e-7).expect("solved");
        assert!(length(&direct.x) < 0.1, "{}", length(&direct.x));
    }

    #[test]
    fn following_a_solution_keeps_a_solved_start_and_heavy_unknowns_and_ends_at_a_contradiction() {
        let sum = |x: &Vector| {
            (
                Vector::from_values(vec![x[0] + x[1] - 4.0]),
                Matrix::from_rows(1, 2, vec![1.0, 1.0]),
            )
        };
        let (ones, solved) = (Vector::from_values(vec![1.0; 2]), Vector::from_values(vec![1.0, 3.0]));
        let kept = GaussNewton::follow(sum, &solved, &solved, &ones, 1e-8, 1e-7).expect("solved already");
        assert_eq!(kept.x.values(), solved.values());
        let heavy = Vector::from_values(vec![1e4, 1.0]);
        let zero = Vector::from_values(vec![0.0; 2]);
        let moved = GaussNewton::follow(sum, &zero, &zero, &heavy, 1e-8, 1e-7).expect("a way");
        assert!(moved.x[0].abs() < 1e-3 && (moved.x[1] - 4.0).abs() < 1e-3);
        let contradiction = |x: &Vector| {
            (
                Vector::from_values(vec![x[0], x[0] - 1.0]),
                Matrix::from_rows(2, 1, vec![1.0, 1.0]),
            )
        };
        let (start, one) = (Vector::from_values(vec![0.0]), Vector::from_values(vec![1.0]));
        assert_eq!(
            GaussNewton::follow(contradiction, &start, &start, &one, 1e-8, 1e-7).err(),
            Some(SolveError::NotConverged)
        );
    }

    #[test]
    fn a_way_to_a_double_root_ends_at_the_target_and_not_where_it_is_accepted() {
        // x² = 0 from x = 1: every step halves x, so that a part ends within what is accepted before it is solved.
        let parabola = |x: &Vector| {
            (
                Vector::from_values(vec![x[0] * x[0]]),
                Matrix::from_rows(1, 1, vec![2.0 * x[0]]),
            )
        };
        let one = Vector::from_values(vec![1.0]);
        let found = GaussNewton::follow(parabola, &one, &one, &one, 1e-8, 1e-6).expect("a way");
        assert!(found.residual < 1e-8, "{}", found.residual);
        assert!(found.x[0].abs() < 1e-4, "{}", found.x[0]);
    }

    #[test]
    fn a_way_leaves_a_maximum_on_the_side_it_is_told() {
        // cos x = 0 from x = 0, where the cosine does not change at first order.
        let cosine = |x: &Vector| {
            (
                Vector::from_values(vec![cos(x[0])]),
                Matrix::from_rows(1, 1, vec![-sin(x[0])]),
            )
        };
        let (start, one) = (Vector::from_values(vec![0.0]), Vector::from_values(vec![1.0]));
        assert!(GaussNewton::follow(cosine, &start, &start, &one, 1e-8, 1e-7).is_err());
        for side in [0.05, -0.05] {
            let beside = Vector::from_values(vec![side]);
            let found = GaussNewton::follow(cosine, &start, &beside, &one, 1e-8, 1e-7).expect("a way");
            let quarter = std::f64::consts::FRAC_PI_2;
            assert!((found.x[0].abs() - quarter).abs() < 1e-7 && found.x[0] * side > 0.0);
        }
    }

    #[test]
    fn gauss_newton_refines_a_solution_at_its_target_to_the_floor_and_keeps_one_below() {
        // The parabola from the solve's start, solved to a coarse target: refined, it holds to the floor, and the
        // refinement moves it by no more than about the coarse residual it removes.
        let start = Vector::from_values(vec![1.0, 0.0]);
        let weights = Vector::from_values(vec![1.0, 1.0]);
        let coarse = GaussNewton::solve(parabola, start.clone(), &start, &weights, 1e-4, 1e-3).expect("converges");
        let left = parabola(&coarse.x).0.max_abs();
        let refined = GaussNewton::refine(parabola, coarse.x.clone(), &weights, 1e-15).expect("refined");
        let (x, y) = (refined.x[0], refined.x[1]);
        assert!((y - x * x).abs() <= 1e-15, "{}", y - x * x);
        assert!((x - coarse.x[0]).abs() <= 2.0 * left && (y - coarse.x[1]).abs() <= 2.0 * left);
        // Below the floor already: no step, the same point, where the general case would refine it no further.
        let (kept, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            GaussNewton::refine(parabola, refined.x.clone(), &weights, 1e-12)
        });
        assert_eq!(kept.expect("refined").x, refined.x);
        assert_eq!(record.expect("recorded").counters.get(Counter::GaussNewtonSteps), 0);
    }

    #[test]
    fn gauss_newton_keeps_a_solution_at_which_the_jacobian_vanishes() {
        // x² = 0 is solved at 0, where its derivative vanishes; the anchor at 1 cannot be slid towards.
        let square = |x: &Vector| {
            (
                Vector::from_values(vec![x[0] * x[0]]),
                Matrix::from_rows(1, 1, vec![2.0 * x[0]]),
            )
        };
        let weights = Vector::from_values(vec![1.0]);
        let anchor = Vector::from_values(vec![1.0]);
        let result = GaussNewton::solve(square, Vector::zeros(1), &anchor, &weights, 1e-12, 1e-10).expect("solved");
        assert_eq!(result.x, Vector::zeros(1));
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
        let result = GaussNewton::solve(residuals, Vector::zeros(1), &Vector::zeros(1), &weights, 1e-12, 1e-10);
        assert_eq!(result.err(), Some(SolveError::NotConverged));
    }

    #[test]
    fn gauss_newton_with_a_vanishing_jacobian_is_singular() {
        let residuals = |_: &Vector| (Vector::from_values(vec![1.0]), Matrix::zeros(1, 1));
        let weights = Vector::from_values(vec![1.0]);
        let result = GaussNewton::solve(residuals, Vector::zeros(1), &Vector::zeros(1), &weights, 1e-12, 1e-10);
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
