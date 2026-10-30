//! The global accuracy of the kernel and the bounds of local tolerances: fixed constants, not settings.
//!
//! All lengths are millimetres and all angles radians. Other units are converted at the boundary of the kernel
//! (import, export, API), and coordinates outside the model space are shifted there; were the unit selectable inside
//! the kernel, a body would build differently per unit, because floating-point numbers are not scale invariant. A
//! selectable accuracy would be global state, and an empty tolerance would not mean the same everywhere.
//!
//! Every threshold in the kernel is derived from these constants or from a local tolerance, never written as an
//! absolute number, so that it is clear what it depends on.

use crate::math::sqrt;

/// Every coordinate of every body lies in [−`MODEL_EXTENT`, `MODEL_EXTENT`], in mm.
///
/// Enough for objects up to a few hundred metres. Together with [`LINEAR_RESOLUTION`] it keeps a margin of about 10⁵
/// between the resolution and the spacing of `f64` numbers at the edge of the model space (about 10⁻¹⁰ mm), which
/// absorbs accumulated rounding errors; a larger model space would shrink that margin.
pub const MODEL_EXTENT: f64 = 5e5;

/// The spacing of `f64` numbers at the edge of the model space ([`MODEL_EXTENT`] · ε), about 1.1 · 10⁻¹⁰ mm: no
/// coordinate is known more finely everywhere in the model, and so neither is a length or a distance computed from
/// coordinates. The floor of absolute targets that would otherwise fall below the rounding of the points they are
/// computed from, e.g. the length of a curve a micrometre long far from the origin.
pub const MODEL_SPACING: f64 = MODEL_EXTENT * f64::EPSILON;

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

/// The parameter resolution at parameters of the magnitude `magnitude`: `PARAMETER_RESOLUTION` · (1 + |magnitude|).
/// Absolute near 0, relative above 1, because parameters have no unit and the spacing of `f64` grows with their
/// magnitude. The one place of this rule, e.g. for the slack of a range [lo, hi] at max(|lo|, |hi|) or the width of a
/// box of parameters at its largest coordinate.
///
/// # Cost
/// O(1).
#[inline]
pub fn parameter_resolution_at(magnitude: f64) -> f64 {
    PARAMETER_RESOLUTION * (1.0 + magnitude.abs())
}

/// True if the parameters `a` and `b` are equal within the parameter resolution at the larger of them: |a − b| ≤
/// [`parameter_resolution_at`]\(max(|a|, |b|)).
///
/// # Cost
/// O(1).
pub fn same_parameter(a: f64, b: f64) -> bool {
    (a - b).abs() <= parameter_resolution_at(a.abs().max(b.abs()))
}

/// True if the piece [lo, hi] of a range is a sliver: not longer than the parameter resolution ([`same_parameter`]),
/// so no span of its own unless the range is that short itself. Where a boundary of the spans of a curve or a surface
/// (a knot, a quarter of an angle) lies a rounding beside an end of the range, the piece between them is a sliver and
/// that boundary none: the points of the sliver lie within the resolution of the span beside it, and as a span of its
/// own it carries no derivative (its coefficients are rounding over rounding, its bound of the speed degree / width
/// times their differences, ∞ over a width below the resolution, its normal cone the whole sphere). The one place of
/// this rule, for every type that divides a range into spans.
///
/// # Cost
/// O(1).
pub fn is_sliver(lo: f64, hi: f64) -> bool {
    same_parameter(lo, hi)
}

/// The key of a parameter whose order as an integer is that of [`f64::total_cmp`]: ordered maps of parameters (e.g.
/// the cross sections a march has found, by their parameter) find the neighbours of a parameter by it. Its bits
/// themselves order the negative numbers backwards and after the positive ones.
///
/// # Cost
/// O(1).
pub fn total_order_key(x: f64) -> i64 {
    let bits = x.to_bits() as i64;
    bits ^ ((((bits >> 63) as u64) >> 1) as i64)
}

/// True if two curves that leave a common point at the angle `angle` to each other, with curvatures (in the plane
/// they lie in, signed alike) that differ by `curvature_difference`, leave along the same tangent within the tolerance
/// `tol`. Two directions are equal in the tolerance model if they part by at most the tolerance over the length that
/// matters; at a common point that is the distance d = √(2·tol / |Δκ|) at which their curvatures part them by the
/// tolerance. Tangent if |angle| · d ≤ tol, i.e. |angle| ≤ √(|Δκ| · tol / 2), at least the [`ANGULAR_RESOLUTION`].
///
/// Within it, which side of the other a curve takes near the point is decided by the curvatures, not by the angle:
/// curves that cross there cross back within d and lie within a quarter of the tolerance of each other in between
/// (e.g. a straight path leaving a sharply bent curve almost along it), and the angle of a fitted curve at its end is
/// good to a fraction of what this leaves open.
///
/// # Preconditions
/// `tol` ≥ 0, `angle` and `curvature_difference` finite.
///
/// # Cost
/// O(1).
pub fn is_tangent_within(angle: f64, curvature_difference: f64, tol: f64) -> bool {
    assert!(tol >= 0.0, "a tolerance is not negative, got {tol}");
    let open = sqrt(curvature_difference.abs() * tol / 2.0);
    angle.abs() <= open.max(ANGULAR_RESOLUTION)
}

/// How far from a point where two curves or surfaces touch they stay within the tolerance `tol` of each other by
/// their second order along a direction in which their curvatures differ by `curvature_difference` (for surfaces an
/// eigenvalue of the difference of their second fundamental forms): the distance d = √(2 · tol / |Δκ|) at which
/// ½ · |Δκ| · d² reaches the tolerance. The width of the zone of a touch; infinite where the curvatures do not
/// differ.
///
/// # Preconditions
/// `tol` ≥ 0, `curvature_difference` not NaN.
///
/// # Cost
/// O(1), one square root.
pub fn second_order_reach(curvature_difference: f64, tol: f64) -> f64 {
    assert!(tol >= 0.0, "a tolerance is not negative, got {tol}");
    assert!(!curvature_difference.is_nan(), "a curvature is a number");
    if curvature_difference == 0.0 {
        return f64::INFINITY;
    }
    sqrt(2.0 * tol / curvature_difference.abs())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_order_of_the_keys_is_the_total_order_of_the_numbers() {
        let xs = [
            f64::NEG_INFINITY,
            -3.5,
            -1e-300,
            -0.0,
            0.0,
            1e-300,
            2.0,
            7.25,
            f64::INFINITY,
        ];
        for x in xs {
            for y in xs {
                assert_eq!(
                    total_order_key(x).cmp(&total_order_key(y)),
                    x.total_cmp(&y),
                    "{x} against {y}"
                );
            }
        }
    }

    #[test]
    fn curves_are_tangent_within_the_angle_their_curvatures_leave_open() {
        // Straight lines part at once: only the angular resolution is open.
        assert!(is_tangent_within(ANGULAR_RESOLUTION, 0.0, LINEAR_RESOLUTION));
        assert!(!is_tangent_within(2.0 * ANGULAR_RESOLUTION, 0.0, LINEAR_RESOLUTION));
        // A curvature difference of 20 parts them by the tolerance 10⁻⁵ after 10⁻³, where 0.01 rad parts them by as
        // much.
        let (dk, tol) = (20.0, 1e-5);
        let open = 1e-2;
        assert!(is_tangent_within(0.99 * open, dk, tol));
        assert!(is_tangent_within(-0.99 * open, -dk, tol), "the signs do not matter");
        assert!(!is_tangent_within(1.01 * open, dk, tol));
        // The distance at which the curvatures part them by tol, times the open angle, is tol.
        let d = second_order_reach(dk, tol);
        assert!((d * open - tol).abs() <= tol * 1e-12);
    }

    #[test]
    fn the_second_order_parts_a_touch_by_the_tolerance_at_its_reach() {
        // A circle of radius 60 on its tangent: 0.035 from the point of touch it lies 10⁻⁵ off.
        let (r, tol) = (60.0, 1e-5);
        let d = second_order_reach(1.0 / r, tol);
        assert!((d - sqrt(1.2e-3)).abs() <= 1e-15, "{d}");
        assert!(
            ((r - sqrt(r * r - d * d)) - tol).abs() <= tol * 1e-6,
            "the exact circle, to its fourth order"
        );
        assert_eq!(second_order_reach(-1.0 / r, tol), d, "the sign does not matter");
        assert_eq!(
            second_order_reach(0.0, tol),
            f64::INFINITY,
            "equal curvatures never part by their second order"
        );
        assert_eq!(second_order_reach(1.0, 0.0), 0.0);
    }

    #[test]
    fn derived_constants_follow_the_linear_resolution() {
        assert!((SKETCH_RESOLUTION - 1e-6).abs() <= 1e-6 * f64::EPSILON);
        const { assert!(SKETCH_TARGET < SKETCH_RESOLUTION) };
        assert_eq!(MAX_LOCAL_TOL, 1e-3);
        assert_eq!(MIN_FEATURE_FACTOR * MAX_LOCAL_TOL, 1e-2);
    }

    #[test]
    fn the_resolution_is_far_above_the_spacing_of_f64_at_the_edge() {
        const { assert!(LINEAR_RESOLUTION / MODEL_SPACING > 1e4) };
    }

    #[test]
    fn the_parameter_resolution_is_absolute_near_zero_and_relative_above_one() {
        assert_eq!(parameter_resolution_at(0.0), PARAMETER_RESOLUTION);
        assert_eq!(parameter_resolution_at(-3.0), parameter_resolution_at(3.0));
        assert_eq!(parameter_resolution_at(1e6), PARAMETER_RESOLUTION * (1.0 + 1e6));
        // same_parameter is the resolution at the larger magnitude: just inside and just outside it.
        let (a, step) = (-50.0, parameter_resolution_at(50.0));
        assert!(same_parameter(a, a + 0.5 * step) && !same_parameter(a, a + 2.0 * step));
    }

    #[test]
    fn a_sliver_is_a_piece_not_longer_than_the_parameter_resolution() {
        // A piece a rounding long at 17 (the end of a range beside a knot) against one just longer than the resolution.
        let (k, step) = (17.144_656_888_967_273, parameter_resolution_at(17.2));
        assert!(is_sliver(k, k + 1.8e-11) && is_sliver(k - 0.5 * step, k));
        assert!(!is_sliver(k, k + 2.0 * step));
        assert_eq!(is_sliver(k, k + step), same_parameter(k, k + step));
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
