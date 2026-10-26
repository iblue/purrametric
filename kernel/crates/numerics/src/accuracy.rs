//! The global accuracy of the kernel and the bounds of local tolerances: fixed constants, not settings.
//!
//! All lengths are millimetres and all angles radians. Other units are converted at the boundary of the kernel
//! (import, export, API), and coordinates outside the model space are shifted there; were the unit selectable inside
//! the kernel, a body would build differently per unit, because floating-point numbers are not scale invariant. A
//! selectable accuracy would be global state, and an empty tolerance would not mean the same everywhere.
//!
//! Every threshold in the kernel is derived from these constants or from a local tolerance, never written as an
//! absolute number, so that it is clear what it depends on.

/// Every coordinate of every body lies in [−`MODEL_EXTENT`, `MODEL_EXTENT`], in mm.
///
/// Enough for objects up to a few hundred metres. Together with [`LINEAR_RESOLUTION`] it keeps a margin of about 10⁵
/// between the resolution and the spacing of `f64` numbers at the edge of the model space (about 10⁻¹⁰ mm), which
/// absorbs accumulated rounding errors; a larger model space would shrink that margin.
pub const MODEL_EXTENT: f64 = 5e5;

/// Two points closer than this are the same point, in mm. The lower bound of every tolerance; an empty tolerance at a
/// vertex or an edge means this value.
///
/// Fine enough for structures from about 1 µm; about 10⁵ times the spacing of `f64` numbers at the edge of the model
/// space ([`MODEL_EXTENT`]), so rounding errors stay far below it.
pub const LINEAR_RESOLUTION: f64 = 1e-5;

/// Divisor between [`LINEAR_RESOLUTION`] and the accuracies derived from it one order of magnitude finer.
pub const TENTH: f64 = 10.0;

/// Divisor between an accuracy and the target of an iteration that has to meet it: two orders of magnitude, so that
/// the iteration does not stop right at the edge of the accuracy and leaves room for the residuals of later steps.
pub const TARGET_DIVISOR: f64 = 100.0;

/// A sketch counts as solved when every residual is at most this, in mm.
///
/// A tenth of [`LINEAR_RESOLUTION`], so that solved sketches lie safely within the linear resolution.
pub const SKETCH_RESOLUTION: f64 = LINEAR_RESOLUTION / TENTH;

/// The solver of a sketch stops as soon as every residual is below this, in mm.
///
/// [`SKETCH_RESOLUTION`] divided by [`TARGET_DIVISOR`], so that the solver does not stop right at the edge of
/// "solved"; the two orders of magnitude leave room for the residuals of a later regeneration.
pub const SKETCH_TARGET: f64 = SKETCH_RESOLUTION / TARGET_DIVISOR;

/// Angles below this count as 0, in rad.
///
/// The lower bound for deciding that two directions are equal; above it a direction is compared by the deviation it
/// causes over the extent that matters (angle times length at most a tolerance).
pub const ANGULAR_RESOLUTION: f64 = 1e-11;

/// Two parameters a and b are equal if |a − b| ≤ `PARAMETER_RESOLUTION` · (1 + max(|a|, |b|)). Relative, because
/// parameters have no unit.
pub const PARAMETER_RESOLUTION: f64 = 1e-12;

/// Upper bound of every local tolerance at a vertex or an edge, in mm: 100 times [`LINEAR_RESOLUTION`], 10⁻³ mm.
///
/// Large enough that rounding, fits and imports from systems with a coarser resolution stay below it; above it,
/// tolerances arise only from errors in the model, not from the computation. An operation whose union of points would
/// need more fails instead of softening the model.
pub const MAX_LOCAL_TOL: f64 = MAX_LOCAL_TOL_FACTOR * LINEAR_RESOLUTION;

/// Factor of [`MAX_LOCAL_TOL`] over [`LINEAR_RESOLUTION`].
const MAX_LOCAL_TOL_FACTOR: f64 = 100.0;

/// Factor of the minimum size of an edge, a face or a distance over its tolerance (at least over
/// [`LINEAR_RESOLUTION`]).
///
/// An edge shorter than four times its tolerance cannot be split without the new piece lying in a vertex sphere (two
/// spheres at the ends, one in the middle, plus spacing). Ten times leaves room for a second split and for growing
/// tolerances. At the full [`MAX_LOCAL_TOL`] the minimum size is 10⁻² mm, well below the smallest manufactured detail
/// of mechanical parts.
pub const MIN_FEATURE_FACTOR: f64 = 10.0;

/// True if the parameters `a` and `b` are equal within [`PARAMETER_RESOLUTION`]: |a − b| ≤ `PARAMETER_RESOLUTION` ·
/// (1 + max(|a|, |b|)).
///
/// # Cost
/// O(1).
pub fn same_parameter(a: f64, b: f64) -> bool {
    (a - b).abs() <= PARAMETER_RESOLUTION * (1.0 + a.abs().max(b.abs()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn derived_constants_follow_the_linear_resolution() {
        assert!((SKETCH_RESOLUTION - 1e-6).abs() <= 1e-6 * f64::EPSILON);
        const { assert!(SKETCH_TARGET < SKETCH_RESOLUTION) };
        assert_eq!(MAX_LOCAL_TOL, 1e-3);
        assert_eq!(MIN_FEATURE_FACTOR * MAX_LOCAL_TOL, 1e-2);
    }

    #[test]
    fn the_resolution_is_far_above_the_spacing_of_f64_at_the_edge() {
        let spacing = MODEL_EXTENT * f64::EPSILON;
        assert!(LINEAR_RESOLUTION / spacing > 1e4);
    }

    #[test]
    fn same_parameter_is_relative() {
        assert!(same_parameter(1.0, 1.0 + 1e-13));
        assert!(!same_parameter(1.0, 1.0 + 1e-11));
        assert!(same_parameter(1e6, 1e6 + 1e-7));
        assert!(!same_parameter(0.0, 1e-11));
        assert!(same_parameter(0.0, 1e-12));
    }
}
