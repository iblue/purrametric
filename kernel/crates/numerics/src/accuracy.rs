//! The global accuracy of the kernel and the bounds of local tolerances: fixed constants, not settings.
//!
//! All lengths are millimetres and all angles radians. Other units are converted at the boundary of the kernel
//! (import, export, API), and coordinates outside the model space are shifted there; were the unit selectable inside
//! the kernel, a body would build differently per unit, because floating-point numbers are not scale invariant. A
//! selectable accuracy would be global state, and an empty tolerance would not mean the same everywhere.
//!
//! Every threshold in the kernel is derived from these constants or from a local tolerance, never written as an
//! absolute number, so that it is clear what it depends on.
//!
//! Comparisons with operators: the rules of the tolerance model themselves, written out once each, with their
//! preconditions.

use std::cmp::Ordering;

use crate::compare::{Comparison, classify, compare_exact, compare_with_tolerance, larger_exact};
use crate::math::{asin, pow, sqrt};
use crate::{LowerBound, UpperBound};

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

/// A system of constraints (a sketch, the mates of an assembly) counts as solved when every residual is at most this,
/// in mm: a positional residual directly, a directional or turning one as its angle times its lever.
///
/// A tenth of [`LINEAR_RESOLUTION`], so that solved positions lie safely within the linear resolution.
pub const CONSTRAINT_RESOLUTION: f64 = LINEAR_RESOLUTION / TENTH;

/// The usual target for the residuals of the solver of a system of constraints,
/// in mm. Integrated lengths use [`SKETCH_METRIC_TARGET`].
///
/// [`CONSTRAINT_RESOLUTION`] divided by [`TARGET_DIVISOR`] leaves two
/// orders of magnitude for the residuals of a later regeneration.
pub const CONSTRAINT_TARGET: f64 = CONSTRAINT_RESOLUTION / TARGET_DIVISOR;

/// The error the integration of a length in the metric of a sketch may leave, in mm: the length of a segment, a circle
/// or an arc that a dimension of a Surface Sketch holds on its Faces.
///
/// A tenth of [`CONSTRAINT_RESOLUTION`]. The integration can change its pieces
/// between visits to nearby iterates. Two independently integrated lengths enter
/// a constraint of equal length.
pub const SKETCH_LENGTH_ACCURACY: f64 = CONSTRAINT_RESOLUTION / TENTH;

/// Target for a system with integrated lengths, in mm. The sum of two
/// integration accuracies covers the uncertainty of a difference of lengths
/// while leaving a factor of five to [`CONSTRAINT_RESOLUTION`].
pub const SKETCH_METRIC_TARGET: f64 = 2.0 * SKETCH_LENGTH_ACCURACY;

/// The largest deviation of a fit or of the pieces of a traced curve from the exact geometry at their places of
/// measurement, in mm. It enters the tolerance of an edge and therefore lies a tenth below the [`LINEAR_RESOLUTION`],
/// like the resolution of the sketch: no tolerance falls below the linear resolution, so a fit does not raise the
/// tolerance of an edge.
pub const FIT_ACCURACY: f64 = LINEAR_RESOLUTION / TENTH;

/// Maximum positional contribution of the transverse fit to a fitted section.
/// Half the fit allowance leaves an equal share for interpolation along the strip.
pub const TRANSVERSE_FIT_ACCURACY: f64 = FIT_ACCURACY / 2.0;

/// The target of the corrector that pulls a point onto two surfaces (a node of a traced intersection, an exact point
/// it is measured against, a cross section of a blend), in mm: Newton stops when every residual is below it.
/// [`FIT_ACCURACY`] divided by [`TARGET_DIVISOR`], three orders below the linear resolution, so that the exact points a
/// piece is measured against are accurate enough; two above the spacing of `f64` numbers at the edge of the model space
/// ([`MODEL_SPACING`], about 10⁻¹⁰ mm), so that Newton reaches it.
pub const CORRECTOR_TARGET: f64 = FIT_ACCURACY / TARGET_DIVISOR;

/// The accuracy of a measured volume or area relative to the box of what is measured: a volume is integrated to
/// `MEASURE_ACCURACY` · L³ and an area to `MEASURE_ACCURACY` · L², L the diagonal of the box.
///
/// Nine digits of a body the size of its box: more than a user reads and than a manufactured part keeps, and small
/// against the area times the largest local tolerance, the volume that the tolerances of the model leave open, so
/// that the quadrature uses up hardly any of it. Relative to the diagonal and not to the volume of the box, so that
/// a flat sheet, whose box has no volume, has a target too. Finer, and the quadrature of a curved face nears the
/// rounding of its coordinates and stops converging; coarser, and the last digits a measurement shows would be those
/// of the quadrature.
pub const MEASURE_ACCURACY: f64 = 1e-9;

/// Relative force residual of a static finite element solve. Six digits leave the equilibrium error
/// below the discretization error of first order elements even for a load spread over thousands of nodes.
pub const EQUILIBRIUM_RESIDUAL: f64 = 1e-6;

/// Angles below this count as 0, in rad.
///
/// The lower bound for deciding that two directions are equal; above it a direction is compared by the deviation it
/// causes over the extent that matters (angle times length at most a tolerance).
pub const ANGULAR_RESOLUTION: f64 = 1e-11;

/// Two principal curvatures of a surface closer than this, relative to the larger of their magnitudes, are equal: the
/// point is umbilic and every direction in it is principal.
///
/// The principal directions are the eigenvectors of the shape operator, which turn by about δ / (2 Δκ) under a
/// perturbation δ of its entries. The entries round to a few units of 10⁻¹⁶ of their size, so above this the directions
/// hold to some 10⁻⁷ rad, below anything a direction is drawn or compared with; below it the direction would be the
/// choice of the rounding. Relative, because a curvature has the unit 1/mm and the threshold scales with it.
pub const UMBILIC_RESOLUTION: f64 = 1e-8;

/// How far a unit normal of a surface, computed from its first derivatives, may lie from the exact one by rounding, in
/// rad: four units of the spacing of `f64` numbers at 1. Each component of S_u × S_v is a difference of two products,
/// each rounding by half a unit of its size, and the normalization rounds by about one more; four units hold that with
/// a margin. A direction derived from two normals turns by this over the sine of their angle, e.g. the tangent n_a × n_b
/// of an intersection, whose rounding grows without bound where the surfaces touch.
pub const NORMAL_ROUNDING: f64 = 4.0 * f64::EPSILON;

/// Two parameters a and b are equal if |a − b| ≤ `PARAMETER_RESOLUTION` · (1 + max(|a|, |b|)). Relative, because
/// parameters have no unit.
pub const PARAMETER_RESOLUTION: f64 = 1e-12;

/// Upper bound of every local tolerance at a vertex or an edge, in mm: 100 times [`LINEAR_RESOLUTION`], 10⁻³ mm.
///
/// Large enough that rounding, fits and imports from systems with a coarser resolution stay below it; above it,
/// tolerances arise only from errors in the model, not from the computation. An operation whose union of points would
/// need more fails instead of softening the model.
pub const MAX_LOCAL_TOL: f64 = MAX_LOCAL_TOL_FACTOR * LINEAR_RESOLUTION;

/// The smallest sine of the angle at which two objects cut each other in a place that a vertex can hold: an error of
/// the linear resolution in either moves the cut by it divided by the sine, and no local tolerance exceeds
/// [`MAX_LOCAL_TOL`]. So the sine must reach the linear resolution over the largest local tolerance, a hundredth: an
/// angle of about 0.57°. Depends on both.
pub const MIN_CUT_SINE: f64 = LINEAR_RESOLUTION / MAX_LOCAL_TOL;

/// Upper bound of the local tolerance of an edge or a vertex of a body read from a file, in mm: the minimum size of a
/// feature at the largest local tolerance, [`MIN_FEATURE_FACTOR`] · [`MAX_LOCAL_TOL`] = 10⁻² mm.
///
/// A file of another system joins its faces as that system computed them: a curve fitted to the accuracy of its
/// exporter, two surfaces that touch along an edge with a gap between them. What a file joins closer than the smallest
/// feature the model can hold at its largest tolerance is joined, and the edge or the vertex there carries the distance
/// as its tolerance; farther apart, the file would describe a detail of its own. The operations keep what they create
/// within [`MAX_LOCAL_TOL`]; only a world that holds such a body admits more
/// (`pm_topology::World::tolerance_bound`). Depends on [`MAX_LOCAL_TOL`] and [`MIN_FEATURE_FACTOR`].
pub const MAX_IMPORT_TOL: f64 = MIN_FEATURE_FACTOR * MAX_LOCAL_TOL;

/// Factor of [`MAX_LOCAL_TOL`] over [`LINEAR_RESOLUTION`]: local operations allow tolerant edges up to a hundred times
/// the resolution.
const MAX_LOCAL_TOL_FACTOR: f64 = 100.0;

/// Factor of the minimum size of an edge, a face or a distance over its tolerance (at least over
/// [`LINEAR_RESOLUTION`]).
///
/// An edge shorter than four times its tolerance cannot be split without the new piece lying in a vertex sphere (two
/// spheres at the ends, one in the middle, plus spacing). Ten times leaves room for a second split and for growing
/// tolerances. At the full [`MAX_LOCAL_TOL`] the minimum size is 10⁻² mm, well below the smallest manufactured detail
/// of mechanical parts.
pub const MIN_FEATURE_FACTOR: f64 = 10.0;

/// The larger of the tolerances `a` and `b`: the tolerance that bounds both. For two stored tolerances, or a tolerance
/// and a deviation that a result has to carry. Exact, because a stored tolerance is a value, not a measurement, and
/// the larger one holds wherever the smaller one does.
///
/// # Preconditions
/// `a` and `b` are not NaN.
///
/// # Cost
/// O(1).
#[inline]
pub fn larger_tolerance(a: f64, b: f64) -> f64 {
    larger_exact(
        a,
        b,
        "stored tolerances, of which the largest bounds all; a tie changes nothing",
    )
}

/// Whether a measured deviation exceeds a stored tolerance by more than [`MODEL_SPACING`].
/// The coordinates used to measure a distance again can differ by one spacing at the edge
/// of the model space.
///
/// # Preconditions
/// Both values are finite nonnegative lengths.
///
/// # Cost
/// O(1).
#[inline]
pub fn exceeds_stored_tolerance(deviation: f64, tol: f64) -> bool {
    match compare_with_tolerance(deviation, tol, MODEL_SPACING) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    }
}

/// True if the tolerance `tol` lies above [`MAX_LOCAL_TOL`], the bound of a stored tolerance: a vertex or an edge would
/// take it as a bug. A tolerance at the bound is kept.
///
/// # Preconditions
/// `tol` is not NaN.
///
/// # Cost
/// O(1).
#[inline]
pub fn exceeds_local_tolerance(tol: f64) -> bool {
    compare_exact(
        tol,
        MAX_LOCAL_TOL,
        "a tolerance against the bound of the model: the bound is the contract, a tolerance at it is kept",
    ) == Ordering::Greater
}

/// `tol`, at most [`MAX_LOCAL_TOL`], the bound of a stored tolerance: what a vertex or an edge can hold of a reach.
/// Two places within a reach of each other are one place only as far as a tolerance holds their distance, e.g. where
/// a curve pierces a surface at a small angle and its place is known along it far worse than the curve.
///
/// # Preconditions
/// `tol` is not NaN.
///
/// # Cost
/// O(1).
#[inline]
pub fn capped_tolerance(tol: f64) -> f64 {
    match compare_exact(
        tol,
        MAX_LOCAL_TOL,
        "a tolerance against the bound of the model: the bound is the contract, a tolerance at it is kept",
    ) {
        Ordering::Greater => MAX_LOCAL_TOL,
        Ordering::Less | Ordering::Equal => tol,
    }
}

/// `tol`, at least [`LINEAR_RESOLUTION`], the lower bound of every tolerance: an empty tolerance means this value. Only
/// for tolerances; a measured deviation reported as such keeps its value.
///
/// # Preconditions
/// `tol` is not NaN.
///
/// # Cost
/// O(1).
#[inline]
pub fn floored_tolerance(tol: f64) -> f64 {
    larger_tolerance(tol, LINEAR_RESOLUTION)
}

/// The largest of `tols`, at least [`LINEAR_RESOLUTION`]: the tolerance that bounds them all, which is the lower bound
/// without any. [`larger_tolerance`] over all of them; only for tolerances, like [`floored_tolerance`].
///
/// # Preconditions
/// No tolerance is NaN.
///
/// # Cost
/// O(n) for n tolerances, without allocation.
#[inline]
pub fn largest_tolerance(tols: impl IntoIterator<Item = f64>) -> f64 {
    tols.into_iter().fold(LINEAR_RESOLUTION, larger_tolerance)
}

/// The most a point moves when each of its coordinates is rounded to the nearest `f32`, for a point within `extent` of
/// the origin (every coordinate of magnitude at most `extent`), in mm: √3 · m · ε₃₂ / 2, m the larger of `extent` and
/// the smallest normal `f32` ([`f32::MIN_POSITIVE`]) and ε₃₂ the spacing of `f32` numbers at 1 ([`f32::EPSILON`]). A
/// normal number below 2^(k+1) in magnitude has neighbours in `f32` at most 2^(k−23) apart, so rounding it to the
/// nearest moves it by at most half of that, at most |x| · ε₃₂ / 2; below the smallest normal number the spacing no
/// longer shrinks with the magnitude, and a number there moves by at most [`f32::MIN_POSITIVE`] · ε₃₂ / 2; √3 for the
/// three coordinates. E.g. the rounding of the corners of the triangles of a file that stores them as `f32`. The one
/// place of this rule.
///
/// # Preconditions
/// 0 ≤ `extent` ≤ the largest `f32`.
///
/// # Cost
/// O(1).
pub fn single_precision_rounding(extent: f64) -> f64 {
    assert!(
        (0.0..=f64::from(f32::MAX)).contains(&extent),
        "the extent of the coordinates rounded to f32 lies from 0 to the largest f32, got {extent}"
    );
    let normal = if extent < f64::from(f32::MIN_POSITIVE) {
        f64::from(f32::MIN_POSITIVE)
    } else {
        extent
    };
    sqrt(3.0) * normal * f64::from(f32::EPSILON) / 2.0
}

/// The residual a solve reaches at least, in units of the spacing of `f64` numbers at the size of its coordinates: the
/// sums of the residual round each by about one unit in the last place, and a few of them add up.
pub const RESIDUAL_ROUNDING: f64 = 16.0;

/// The residual below which no solve of equations in coordinates of the magnitude `magnitude` (mm) falls:
/// [`RESIDUAL_ROUNDING`] units of the spacing of `f64` numbers at 1 + |magnitude|. A residual reached by Newton is known
/// no better than this, whatever it evaluates to; the floor of a target and of what a residual reached tells. The one
/// place of this rule.
///
/// # Cost
/// O(1).
#[inline]
pub fn residual_rounding_at(magnitude: f64) -> f64 {
    RESIDUAL_ROUNDING * f64::EPSILON * (1.0 + magnitude.abs())
}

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

/// The change of a parameter that covers `length` where the point moves at `speed`, the length of the derivative
/// there: `length` / `speed`, 0 for a length of 0 at every speed. Empty for a length above 0 at a standstill (speed 0),
/// where no change of the parameter covers it; what that means is up to the caller: at a pole of a surface every
/// change stays within the length, on a curve that stands still a step must stay finite all the same. The one place
/// of this rule.
///
/// # Preconditions
/// `length` ≥ 0 and `speed` ≥ 0.
///
/// # Cost
/// O(1).
#[inline]
pub fn parameter_step(length: f64, speed: f64) -> Option<f64> {
    let length_side = compare_exact(length, 0.0, "a length, whose sign is a precondition checked as given");
    let speed_side = compare_exact(speed, 0.0, "a speed, whose sign is a precondition checked as given");
    assert!(
        length_side != Ordering::Less && speed_side != Ordering::Less,
        "a step covers a length at a speed, neither negative, got {length} at {speed}"
    );
    match (length_side, speed_side) {
        (Ordering::Equal, _) => Some(0.0),
        (_, Ordering::Greater) => Some(length / speed),
        (_, Ordering::Less | Ordering::Equal) => None,
    }
}

/// Compares the parameters `a` and `b` with the parameter resolution at the larger of them:
/// [`compare_with_tolerance`]\(a, b, [`parameter_resolution_at`]\(max(|a|, |b|))). `Within` exactly where
/// [`same_parameter`] holds; otherwise the side on which `a` lies. An infinite parameter (the open end of an unbounded
/// range) is equal only to itself: its resolution would be infinite.
///
/// # Preconditions
/// `a` and `b` are not NaN.
///
/// # Cost
/// O(1).
#[inline]
pub fn compare_parameters(a: f64, b: f64) -> Comparison {
    let magnitude = a.abs().max(b.abs());
    if magnitude.is_infinite() {
        return compare_with_tolerance(a, b, 0.0);
    }
    compare_with_tolerance(a, b, parameter_resolution_at(magnitude))
}

/// True if the parameters `a` and `b` are equal within the parameter resolution at the larger of them: |a − b| ≤
/// [`parameter_resolution_at`]\(max(|a|, |b|)), i.e. [`compare_parameters`] is `Within`.
///
/// # Preconditions
/// `a` and `b` are not NaN.
///
/// # Cost
/// O(1).
#[inline]
pub fn same_parameter(a: f64, b: f64) -> bool {
    compare_parameters(a, b) == Comparison::Within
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

/// The half angle under which a ball of the radius `radius` appears from a point at the distance `distance` from its
/// centre: asin(radius / distance). Empty where the ball reaches the point within the linear resolution: the directions
/// to its points then take every angle, and no angle is the answer that holds either way.
///
/// # Preconditions
/// `radius` ≥ 0, `distance` ≥ 0.
///
/// # Cost
/// O(1).
pub fn ball_half_angle(radius: f64, distance: f64) -> Option<f64> {
    match compare_with_tolerance(radius, distance, LINEAR_RESOLUTION) {
        Comparison::Less => Some(asin(radius / distance)),
        Comparison::Within | Comparison::Greater => None,
    }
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
    classify(angle, open.max(ANGULAR_RESOLUTION)) == Comparison::Within
}

/// How far from a curve along which two surfaces cross at an angle α, whose sine is `sine`, they stay within the
/// tolerance `tol` of each other by their first order: across the curve they part by d · sin α at the distance d, which
/// reaches the tolerance at d = tol / sin α. The half width of the zone of the crossing; infinite where the surfaces
/// do not part (sin α = 0), and never below `tol`. A curve within that distance of the crossing, along it, is the
/// crossing to what the surfaces are tolerated.
///
/// # Preconditions
/// `tol` ≥ 0, `sine` not NaN.
///
/// # Cost
/// O(1).
pub fn first_order_reach(sine: f64, tol: f64) -> f64 {
    assert!(tol >= 0.0, "a tolerance is not negative, got {tol}");
    assert!(!sine.is_nan(), "a sine is a number");
    if sine == 0.0 {
        return f64::INFINITY;
    }
    tol / sine.abs().min(1.0)
}

/// How far a parameter may change before a quantity can reach zero that lies `gap` from it, changes at `rate` per
/// parameter (negative: towards zero) and whose rate changes by at most `curvature` per parameter: the positive root
/// s of gap + rate · s − ½ · curvature · s², up to which that lower bound of the quantity stays above zero. Infinite
/// where the bound never reaches zero: without curvature, at a rate not towards zero. Without curvature and towards
/// zero it is the step of Newton, gap / |rate|; at a rate of 0 the reach of the second order
/// ([`second_order_reach`]) of the gap. E.g. the step of a walk along a curve towards a surface it nears at a grazing
/// angle, where the distance alone (a step of gap over the speed) allows a small part of the way only.
///
/// # Preconditions
/// `gap` ≥ 0 and `curvature` ≥ 0, `rate` not NaN.
///
/// # Cost
/// O(1), one square root.
///
/// # Examples
/// ```
/// use pm_numerics::{second_order_reach, second_order_step};
///
/// // 8 away, nearing at the rate 2 while the rate may change by 1 per parameter: 8 − 2 s − s² / 2 = 0 at s = 2.472.
/// assert!((second_order_step(8.0, -2.0, 1.0) - (20.0f64.sqrt() - 2.0)).abs() < 1e-12);
/// // Without curvature the step of Newton, and no bound where the quantity does not near zero.
/// assert_eq!(second_order_step(8.0, -2.0, 0.0), 4.0);
/// assert_eq!(second_order_step(8.0, 2.0, 0.0), f64::INFINITY);
/// // At rest it is the reach of the second order.
/// assert!((second_order_step(1e-6, 0.0, 0.5) - second_order_reach(0.5, 1e-6)).abs() < 1e-15);
/// ```
pub fn second_order_step(gap: f64, rate: f64, curvature: f64) -> f64 {
    assert!(gap >= 0.0, "a gap is not negative, got {gap}");
    assert!(
        curvature >= 0.0,
        "a bound of a curvature is not negative, got {curvature}"
    );
    assert!(!rate.is_nan(), "a rate is a number");
    let root = sqrt(rate * rate + 2.0 * curvature * gap);
    if rate <= 0.0 {
        // The form without cancellation: 2 · gap / (root + |rate|).
        let below = root - rate;
        return match (gap == 0.0, below == 0.0) {
            (true, _) => 0.0,
            (false, true) => f64::INFINITY,
            (false, false) => 2.0 * gap / below,
        };
    }
    if curvature == 0.0 {
        return f64::INFINITY;
    }
    (rate + root) / curvature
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

/// How far from a point where two curves touch to the order n − 1 they stay within the tolerance `tol` of each other:
/// the distance d = (n! · tol / |Δ|)^(1/n) at which |Δ| · dⁿ / n! reaches the tolerance, Δ the difference of the n-th
/// derivatives of their offsets from the common tangent by the arc length, the first that differs. For n = 2 that is
/// the difference of their curvatures ([`second_order_reach`], which is this rule at n = 2); for n = 3 that of the
/// rates of their curvatures, where they share the curvature (a section that meets its support curvature continuous).
/// The width of the zone of the touch; infinite where the derivatives do not differ.
///
/// # Preconditions
/// `order` ≥ 1; `tol` ≥ 0; `difference` not NaN.
///
/// # Cost
/// O(order), one power.
///
/// # Examples
/// ```
/// use pm_numerics::{nth_order_reach, second_order_reach};
///
/// // Curvatures that differ by 1/2 part by 10⁻⁴ at the distance √(2 · 10⁻⁴ · 2) = 0.02.
/// assert!((nth_order_reach(2, 0.5, 1e-4) - second_order_reach(0.5, 1e-4)).abs() < 1e-15);
/// // Rates of curvature that differ by 6 part by 10⁻⁶ at the distance 0.01.
/// assert!((nth_order_reach(3, 6.0, 1e-6) - 0.01).abs() < 1e-15);
/// ```
pub fn nth_order_reach(order: u32, difference: f64, tol: f64) -> f64 {
    assert!(order >= 1, "a touch has an order of at least 1, got {order}");
    assert!(tol >= 0.0, "a tolerance is not negative, got {tol}");
    assert!(!difference.is_nan(), "a derivative is a number");
    if difference == 0.0 {
        return f64::INFINITY;
    }
    let factorial: f64 = (2..=order).map(f64::from).product();
    pow(factorial * tol / difference.abs(), 1.0 / f64::from(order))
}

/// How far two surfaces may differ in their normals and in their curvatures and still be one surface moved by at
/// most the tolerance ([`is_same_normal_within`], [`is_same_curvature_within`]), as a multiple of what such a move
/// changes of them: 2.
///
/// A surface moved by d along its normals keeps them and has the curvatures κ / (1 − d κ) ≈ κ + d κ²; moved by d in
/// another direction, its gap along the normal is d · cos θ, whose slope is at most d κ and whose curvature about
/// d κ². Measured over the pairs of the matrix of touches: a bicubic graph against its copy moved by 0.9 tolerances
/// reaches 1.34 τ κ², every pair that touches along a curve at least 9,700 τ κ². For a shaft in a bore this multiple is
/// the clearance in tolerances. Depends on nothing else.
pub const DISPLACEMENT_FACTOR: f64 = 2.0;

/// True if a surface with the largest principal curvature `curvature` is regular at the scale of the tolerance `tol`:
/// its radius of curvature is at least the least size of a feature, [`MIN_FEATURE_FACTOR`] tolerances. Below that (a
/// fold, the neighbourhood of a pole) a move by the tolerance changes its normals and its curvatures by any amount,
/// and nothing is the same within what such a move changes.
///
/// # Preconditions
/// `tol` ≥ 0, `curvature` not NaN.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use pm_numerics::{LINEAR_RESOLUTION, is_regular_within};
///
/// // A round of radius 1 mm is regular at the linear resolution; a fold of radius 10⁻⁵ mm is not.
/// assert!(is_regular_within(1.0, LINEAR_RESOLUTION));
/// assert!(!is_regular_within(1e5, LINEAR_RESOLUTION));
/// ```
pub fn is_regular_within(curvature: f64, tol: f64) -> bool {
    assert!(tol >= 0.0, "a tolerance is not negative, got {tol}");
    assert!(!curvature.is_nan(), "a curvature is a number");
    curvature.abs() * (MIN_FEATURE_FACTOR * tol) <= 1.0
}

/// True if two surfaces whose normals at a point are turned against each other by `angle` (in rad) have the same
/// normal there within the tolerance `tol`, by either of two rules:
///
/// - the rule for directions: the angle parts them by at most the tolerance over the extent `size` that matters,
///   angle · size ≤ tol, at least the [`ANGULAR_RESOLUTION`];
/// - what one surface moved by the tolerance turns its own normals: the angle is at most τ κ for the largest principal
///   curvature `curvature` of both, times [`DISPLACEMENT_FACTOR`].
///
/// The first order of two surfaces lying on each other; the second is [`is_same_curvature_within`]. The first rule
/// alone refuses a curved surface against its copy moved within the tolerance, whose normals differ by up to τ κ
/// whatever the extent; the second alone refuses two flat surfaces whose normals differ by their rounding.
///
/// # Preconditions
/// `tol` ≥ 0, `size` ≥ 0; `angle` and `curvature` not NaN.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use pm_numerics::{LINEAR_RESOLUTION, is_same_normal_within};
///
/// // On a cylinder of radius 10 a move by the resolution turns the normals by up to 10⁻⁶ rad, over any extent.
/// assert!(is_same_normal_within(1.5e-6, 0.1, 100.0, LINEAR_RESOLUTION));
/// assert!(!is_same_normal_within(1e-3, 0.1, 100.0, LINEAR_RESOLUTION));
/// // Two planes at 10⁻⁸ rad part by 10⁻⁶ over an extent of 100, within the resolution; at 10⁻⁶ rad they cross.
/// assert!(is_same_normal_within(1e-8, 0.0, 100.0, LINEAR_RESOLUTION));
/// assert!(!is_same_normal_within(1e-6, 0.0, 100.0, LINEAR_RESOLUTION));
/// ```
pub fn is_same_normal_within(angle: f64, curvature: f64, size: f64, tol: f64) -> bool {
    assert!(
        tol >= 0.0 && size >= 0.0,
        "a tolerance and an extent are not negative, got {tol} and {size}"
    );
    assert!(
        !angle.is_nan() && !curvature.is_nan(),
        "an angle and a curvature are numbers"
    );
    let angle = angle.abs();
    angle <= ANGULAR_RESOLUTION || angle * size <= tol || angle <= DISPLACEMENT_FACTOR * tol * curvature.abs()
}

/// True if two surfaces whose curvatures at a point differ by `curvature_difference` (the largest curvature of their
/// gap there, in 1/mm) have the same curvatures within the tolerance `tol`, by either of two rules:
///
/// - the second order over the extent: the difference parts them by at most the tolerance over the extent `size`
///   that matters, ½ · |Δκ| · size² ≤ tol (the zone of the difference, [`second_order_reach`], covers the extent);
/// - what one surface moved by the tolerance changes of its own curvatures: the difference is at most τ κ² for the
///   largest principal curvature `curvature` of both, times [`DISPLACEMENT_FACTOR`].
///
/// The second order of two surfaces lying on each other: where their curvatures differ by more, they touch (along a
/// curve or in a point) however wide the zone is in which they stay within the tolerance. The first rule alone
/// refuses a curved surface against its copy moved within the tolerance over a large extent; the second alone
/// refuses two flat surfaces, which no move changes, by the rounding of their second derivatives.
///
/// # Preconditions
/// `tol` ≥ 0, `size` ≥ 0; `curvature_difference` and `curvature` not NaN.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use pm_numerics::{LINEAR_RESOLUTION, is_same_curvature_within};
///
/// // A shaft of radius 20 in a bore, over an extent of 60: the curvatures differ by the clearance over the squared
/// // radius, so they are the same up to a clearance of two tolerances.
/// let difference = |clearance: f64| 1.0 / 20.0 - 1.0 / (20.0 + clearance);
/// assert!(is_same_curvature_within(difference(1.5 * LINEAR_RESOLUTION), 1.0 / 20.0, 60.0, LINEAR_RESOLUTION));
/// assert!(!is_same_curvature_within(difference(3.0 * LINEAR_RESOLUTION), 1.0 / 20.0, 60.0, LINEAR_RESOLUTION));
/// // A cylinder of radius 10 lying on a plane differs from it by its own curvature.
/// assert!(!is_same_curvature_within(0.1, 0.1, 60.0, LINEAR_RESOLUTION));
/// // Two flat patches differ by the rounding of their second derivatives.
/// assert!(is_same_curvature_within(1e-16, 0.0, 60.0, LINEAR_RESOLUTION));
/// ```
pub fn is_same_curvature_within(curvature_difference: f64, curvature: f64, size: f64, tol: f64) -> bool {
    assert!(
        tol >= 0.0 && size >= 0.0,
        "a tolerance and an extent are not negative, got {tol} and {size}"
    );
    assert!(
        !curvature_difference.is_nan() && !curvature.is_nan(),
        "curvatures are numbers"
    );
    let difference = curvature_difference.abs();
    difference * size * size / 2.0 <= tol || difference <= DISPLACEMENT_FACTOR * tol * curvature * curvature
}

/// The angle at which two curves or surfaces that touch part at the edge of the zone of the touch: their curvatures,
/// differing by `curvature_difference`, turn them by |Δκ| · d = √(2 · |Δκ| · tol) over its width d
/// ([`second_order_reach`]). At a smaller angle a direction may still lie in the zone. Zero where the curvatures do not
/// differ, as the width is infinite only because they never part.
///
/// # Preconditions
/// `tol` ≥ 0, `curvature_difference` not NaN.
///
/// # Cost
/// O(1).
pub fn second_order_angle(curvature_difference: f64, tol: f64) -> f64 {
    assert!(tol >= 0.0, "a tolerance is not negative, got {tol}");
    assert!(!curvature_difference.is_nan(), "a curvature is a number");
    sqrt(2.0 * curvature_difference.abs() * tol)
}

/// Where the offset `gap` from the middle of a zone that reaches `reach` to either side lies against it:
/// [`classify`]\(gap, reach), and everywhere `Within` where the zone has no bound. Such a zone has a crossing or a touch
/// of two curves or surfaces that do not part ([`first_order_reach`], [`second_order_reach`], [`nth_order_reach`]).
///
/// # Preconditions
/// `gap` is not NaN; `reach` ≥ 0, which may be infinite.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use pm_numerics::{Comparison, first_order_reach, zone_side};
///
/// // Two planes that cross at 30° stay within 0.01 of each other up to 0.02 beside their line.
/// let reach = first_order_reach(0.5, 0.01);
/// assert_eq!(zone_side(0.019, reach), Comparison::Within);
/// assert_eq!(zone_side(0.021, reach), Comparison::Greater);
/// // Parallel planes on each other part nowhere.
/// assert_eq!(zone_side(1000.0, first_order_reach(0.0, 0.01)), Comparison::Within);
/// ```
pub fn zone_side(gap: f64, reach: f64) -> Comparison {
    if reach == f64::INFINITY {
        assert!(!gap.is_nan(), "an offset from the middle of a zone is a number");
        return Comparison::Within;
    }
    classify(gap, reach)
}

/// Where the offset `gap` from a point at which two curves or surfaces touch lies against the zone of the touch, along
/// a direction in which their curvatures differ by `curvature_difference`: [`zone_side`]\(gap, d) with the width
/// d = √(2 · tol / |Δκ|) of the zone ([`second_order_reach`]). `Within` where |gap| ≤ d, there the two stay within
/// the tolerance `tol` of each other by their second order and the measurement does not part them; otherwise the side
/// of the point on which `gap` lies (`Greater` for a distance beyond the zone). Everywhere `Within` where the
/// curvatures do not differ.
///
/// # Preconditions
/// `gap` and `curvature_difference` are not NaN; `tol` ≥ 0 and finite.
///
/// # Cost
/// O(1), one square root.
pub fn touch_zone(gap: f64, curvature_difference: f64, tol: f64) -> Comparison {
    assert!(tol.is_finite(), "a tolerance is finite, got {tol}");
    zone_side(gap, second_order_reach(curvature_difference, tol))
}

/// Where the offset `gap` from a curve along which two surfaces cross lies against the zone of the crossing, across the
/// curve: [`zone_side`]\(gap, d) with the width d of the zone. At the distance x from the curve the surfaces lie at most
/// x · |sin α| + ½ · |Δκ| · x² apart, `sine` the sine of the angle α between them there and `curvature_difference` the
/// difference Δκ of their normal curvatures across it, or a bound of that; d is where this reaches the tolerance `tol`
/// ([`second_order_step`]). At a large angle it is the zone of the first order, tol / |sin α| ([`first_order_reach`]);
/// where the surfaces touch it is that of the touch, √(2 · tol / |Δκ|) ([`touch_zone`]). Everywhere `Within` where they
/// neither part nor bend apart, as two planes on each other.
///
/// # Preconditions
/// `gap`, `sine` and `curvature_difference` are not NaN; `tol` ≥ 0 and finite.
///
/// # Cost
/// O(1), one square root.
pub fn crossing_zone(gap: f64, sine: f64, curvature_difference: f64, tol: f64) -> Comparison {
    assert!(tol.is_finite(), "a tolerance is finite, got {tol}");
    zone_side(gap, second_order_step(tol, -sine.abs(), curvature_difference.abs()))
}

/// True if two surfaces that meet along an edge agree to the order `order` within the tolerance `tol` over the lever
/// `lever`: the kernel's one rule of continuity for every order. The mismatch Δ of that order parts the two surfaces by
/// |Δ| · leverⁿ / n! over the lever (the first term of their difference that does not vanish), and that gap is at most
/// the tolerance. The mismatch of order 1 is the sine of the angle between the normals, so that the rule is that of
/// [`crate::Vec3::is_parallel_within`] with the lever as the size (the tangency rule of the kernel); of order 2 the
/// difference of the normal curvatures across the edge, in 1/mm; of order 3 that of their rates, in 1/mm². Order 0, the
/// position, is a gap itself and is not judged here.
///
/// # Parameters
/// - `order`: the order of the mismatch, 1 to 3.
/// - `mismatch`: the mismatch of that order, of either sign.
/// - `lever`: the extent over which the mismatch parts the surfaces, in mm (the diagonal of the box of the faces).
/// - `tol`: the tolerance of the edge, in mm.
///
/// # Returns
/// True where the gap the mismatch makes over the lever is at most the tolerance.
///
/// # Preconditions
/// `order` is 1, 2 or 3; `lever` and `tol` are finite and not negative; `mismatch` is not NaN.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use pm_numerics::{LINEAR_RESOLUTION, agrees_to_order_within};
///
/// // Normals 10⁻⁸ rad apart over a lever of 100 mm part the faces by 10⁻⁶ mm: tangent within the resolution.
/// assert!(agrees_to_order_within(1, 1e-8, 100.0, LINEAR_RESOLUTION));
/// assert!(!agrees_to_order_within(1, 1e-6, 100.0, LINEAR_RESOLUTION));
/// // Curvatures 10⁻⁹ / mm apart part them by 5 · 10⁻⁶ mm over 100 mm, 10⁻⁸ / mm by 5 · 10⁻⁵ mm.
/// assert!(agrees_to_order_within(2, 1e-9, 100.0, LINEAR_RESOLUTION));
/// assert!(!agrees_to_order_within(2, 1e-8, 100.0, LINEAR_RESOLUTION));
/// ```
pub fn agrees_to_order_within(order: u32, mismatch: f64, lever: f64, tol: f64) -> bool {
    assert!(
        tol >= 0.0 && tol.is_finite(),
        "a tolerance is finite and not negative, got {tol}"
    );
    gap_of_order(order, mismatch, lever) <= tol
}

/// How far two surfaces that meet along an edge part over the lever `lever` by their mismatch Δ of the order `order`,
/// in mm: |Δ| · leverⁿ / n!, the first term of their difference that does not vanish. It is what
/// [`agrees_to_order_within`] holds against a tolerance, which describes the mismatch of each order: the least tolerance
/// within which the surfaces agree to that order.
///
/// # Parameters
/// - `order`: the order of the mismatch, 1 to 3.
/// - `mismatch`: the mismatch of that order, of either sign; infinite where there is none to measure.
/// - `lever`: the extent over which the mismatch parts the surfaces, in mm.
///
/// # Preconditions
/// `order` is 1, 2 or 3; `lever` is finite and not negative; `mismatch` is not NaN.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use pm_numerics::{agrees_to_order_within, gap_of_order};
///
/// // Normals 10⁻⁵ rad apart part the faces by 10⁻³ mm over 100 mm, curvatures 10⁻⁶ / mm apart by 5 · 10⁻³ mm.
/// assert!((gap_of_order(1, 1e-5, 100.0) - 1e-3).abs() < 1e-15);
/// assert!((gap_of_order(2, -1e-6, 100.0) - 5e-3).abs() < 1e-15);
/// assert!(agrees_to_order_within(1, 1e-5, 100.0, gap_of_order(1, 1e-5, 100.0)));
/// ```
pub fn gap_of_order(order: u32, mismatch: f64, lever: f64) -> f64 {
    assert!(
        (1..=3).contains(&order),
        "a continuity is judged at the orders 1 to 3, got {order}"
    );
    assert!(
        lever >= 0.0 && lever.is_finite(),
        "a lever is finite and not negative, got {lever}"
    );
    assert!(!mismatch.is_nan(), "a mismatch is a number");
    let (power, factorial) = order_scale(order, lever, 1.0, std::ops::Mul::mul);
    mismatch.abs() * power / factorial
}

/// Numerator and denominator of the Taylor factor for an ordinary length
/// or an outward-rounded bound. The factorial is exact through order three.
fn order_scale<T: Copy>(order: u32, lever: T, one: T, product: impl Fn(T, T) -> T) -> (T, f64) {
    (1..=order).fold((one, 1.0), |(power, factorial), k| {
        (product(power, lever), factorial * f64::from(k))
    })
}

/// Equal length allowances for the position, normal and second fundamental
/// form of a contact. Constructed by [`ContactBudget::over`]. The lever is a
/// bound for the shorter of the two resolved lengths in the tangent plane.
/// Subdivision to prove the bounds keeps that same lever.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactBudget {
    lever: UpperBound,
    share: f64,
    curvature: bool,
}

impl ContactBudget {
    /// Splits `tolerance` into three shares, rounded down, and takes the
    /// shorter of the two length bounds. Their minimum bounds the local
    /// minimum even where the order changes within the interval.
    ///
    /// # Parameters
    /// - `lengths` bounds the two tangent travels in length units.
    /// - `tolerance` is the available length tolerance for the contact.
    ///
    /// # Returns
    /// A second-order budget if the shorter travel bound supplies a finite, resolved lever.
    ///
    /// # Preconditions
    /// The tolerance is finite and nonnegative. The lengths bound travel
    /// in two independent tangent directions over the interval being fitted.
    ///
    /// # Errors
    /// Returns `None` if the lever is unbounded or cannot exceed the tolerance.
    /// A finite upper bound alone does not establish a regular tangent basis.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{ContactBudget, LINEAR_RESOLUTION, UpperBound};
    ///
    /// let lengths = [2.0, 5.0].map(UpperBound::new);
    /// let budget = ContactBudget::over(lengths, LINEAR_RESOLUTION).expect("two resolved lengths");
    /// // A collapsed direction cannot establish a tangent comparison.
    /// assert!(ContactBudget::over([lengths[0], UpperBound::ZERO], LINEAR_RESOLUTION).is_none());
    /// assert!(budget.accepts(UpperBound::ZERO, UpperBound::ZERO));
    /// ```
    pub fn over(lengths: [UpperBound; 2], tolerance: f64) -> Option<Self> {
        assert!(
            tolerance.is_finite() && tolerance >= 0.0,
            "a length tolerance is finite and nonnegative"
        );
        let lever = lengths[0].smaller(lengths[1]);
        if !lever.is_finite() || lever.value() <= tolerance {
            return None;
        }
        let share = crate::bound::quotient_down(tolerance, 3.0).max(0.0);
        Some(Self {
            lever,
            share,
            curvature: true,
        })
    }

    /// Restrict this contact to position and oriented normal agreement.
    /// The lever and their two allowances stay unchanged. The curvature
    /// share is unused, even for an unbounded curvature residual.
    ///
    /// # Returns
    /// The same budget with the second-order check disabled.
    ///
    /// # Preconditions
    /// None beyond a constructed budget.
    ///
    /// # Examples
    /// ```
    /// # use pm_numerics::{ContactBudget, LINEAR_RESOLUTION, UpperBound};
    /// # let lengths = [2.0, 5.0].map(UpperBound::new);
    /// # let budget = ContactBudget::over(lengths, LINEAR_RESOLUTION).expect("two resolved lengths");
    /// let tangent = budget.first_order();
    /// // Parallel normals suffice here even when curvature is unknown.
    /// assert!(tangent.accepts(UpperBound::ZERO, UpperBound::INFINITY));
    /// assert!(!budget.accepts(UpperBound::ZERO, UpperBound::INFINITY));
    /// ```
    pub fn first_order(self) -> Self {
        Self {
            curvature: false,
            ..self
        }
    }

    /// The positional tolerance. A separate bound of the position difference
    /// must meet this allowance at corresponding parameters.
    ///
    /// # Returns
    /// The share reserved for position, in length units.
    ///
    /// # Preconditions
    /// None beyond a constructed budget.
    ///
    /// # Examples
    /// ```
    /// # use pm_numerics::{ContactBudget, LINEAR_RESOLUTION, UpperBound};
    /// # let lengths = [2.0, 5.0].map(UpperBound::new);
    /// # let budget = ContactBudget::over(lengths, LINEAR_RESOLUTION).expect("two resolved lengths");
    /// // Rounding down keeps all three shares within the original tolerance.
    /// assert!(budget.position() > 0.0);
    /// assert!(3.0 * budget.position() <= LINEAR_RESOLUTION);
    /// ```
    pub fn position(self) -> f64 {
        self.share
    }

    /// Whether the normal difference and second form difference meet
    /// their required length allowances under [`agrees_to_order_within`].
    /// The Taylor terms round upwards. An unbounded required term cannot
    /// certify contact. [`Self::first_order`] requires only the normal here.
    ///
    /// # Parameters
    /// - `normal` is the upper bound on the normal difference.
    /// - `curvature` is the upper bound on the curvature difference in inverse length units.
    ///
    /// # Returns
    /// Whether the upper bounds certify every required differential order.
    ///
    /// # Preconditions
    /// `normal` bounds the difference of the oriented unit normals, `curvature`
    /// the operator norm of the difference of the forms on a common basis.
    ///
    /// # Cost
    /// Constant work and storage.
    ///
    /// # Examples
    /// ```
    /// # use pm_numerics::{ContactBudget, LINEAR_RESOLUTION, UpperBound};
    /// # let lengths = [2.0, 5.0].map(UpperBound::new);
    /// # let budget = ContactBudget::over(lengths, LINEAR_RESOLUTION).expect("two resolved lengths");
    /// // A 2 mm lever turns both errors into at most one half of a share.
    /// let error = UpperBound::new(budget.position() / 4.0);
    /// assert!(budget.accepts(error, error));
    /// ```
    pub fn accepts(self, normal: UpperBound, curvature: UpperBound) -> bool {
        self.length_of(1, normal).value() <= self.share
            && (!self.curvature || self.length_of(2, curvature).value() <= self.share)
    }

    /// The part of the allowances that the two differences take, the larger of the two parts: 1 where one takes all of
    /// its own. It ranks differences the budget is far from or near to; whether it accepts them,
    /// [`Self::accepts`] says.
    ///
    /// # Parameters
    /// As for [`Self::accepts`].
    ///
    /// # Returns
    /// A nonnegative number, infinite for an unbounded difference the budget asks for.
    ///
    /// # Preconditions
    /// Those of [`Self::accepts`]. The tolerance of the budget is positive.
    ///
    /// # Cost
    /// Constant work and storage.
    ///
    /// # Examples
    /// ```
    /// # use pm_numerics::{ContactBudget, LINEAR_RESOLUTION, UpperBound};
    /// # let lengths = [2.0, 5.0].map(UpperBound::new);
    /// # let budget = ContactBudget::over(lengths, LINEAR_RESOLUTION).expect("two resolved lengths");
    /// let error = UpperBound::new(budget.position() / 4.0);
    /// // The 2 mm lever turns a quarter of a share into half of one.
    /// assert!((budget.part_taken(error, error) - 0.5).abs() < 1e-12);
    /// assert!((budget.part_taken(error, UpperBound::ZERO) - 0.5).abs() < 1e-12);
    /// ```
    pub fn part_taken(self, normal: UpperBound, curvature: UpperBound) -> f64 {
        assert!(self.share > 0.0, "a budget without an allowance has no parts");
        let normal = self.length_of(1, normal);
        let taken = if self.curvature {
            normal.larger(self.length_of(2, curvature))
        } else {
            normal
        };
        taken.value() / self.share
    }

    /// The length that a difference of the given order, 1 for the normals and 2 for the second forms, makes at the
    /// lever: its Taylor term, rounded up.
    fn length_of(self, order: u32, difference: UpperBound) -> UpperBound {
        let (power, factorial) = order_scale(order, self.lever, UpperBound::new(1.0), std::ops::Mul::mul);
        (difference * power).over(LowerBound::new(factorial))
    }

    /// Whether a mismatch is proved to exceed its allowance at the chosen
    /// lever. A negative answer need not mean that the upper bounds fit.
    ///
    /// # Parameters
    /// - `normal` is the lower bound on the normal difference.
    /// - `curvature` is the lower bound on the curvature difference in inverse length units.
    ///
    /// # Returns
    /// Whether at least one required order provably exceeds its share.
    ///
    /// # Preconditions
    /// Both arguments bound the same quantities as [`ContactBudget::accepts`]
    /// from below over the interval being checked.
    ///
    /// # Cost
    /// Constant work and storage.
    ///
    /// # Examples
    /// ```
    /// # use pm_numerics::{ContactBudget, LINEAR_RESOLUTION, LowerBound, UpperBound};
    /// # let lengths = [2.0, 5.0].map(UpperBound::new);
    /// # let budget = ContactBudget::over(lengths, LINEAR_RESOLUTION).expect("two resolved lengths");
    /// // Even with identical normals, the second-order displacement exceeds a share.
    /// let curvature = LowerBound::new(budget.position());
    /// assert!(budget.excludes(LowerBound::ZERO, curvature));
    /// assert!(!budget.first_order().excludes(LowerBound::ZERO, curvature));
    /// ```
    pub fn excludes(self, normal: LowerBound, curvature: LowerBound) -> bool {
        let exceeds = |order, difference: LowerBound| {
            let lever = LowerBound::new(self.lever.value());
            let (power, factorial) = order_scale(order, lever, LowerBound::new(1.0), LowerBound::times);
            difference
                .times(power)
                .exceeds(UpperBound::new(self.share).scaled(factorial))
        };
        exceeds(1, normal) || self.curvature && exceeds(2, curvature)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{SplitMix64, Vec3};

    #[test]
    fn a_contact_uses_the_shorter_direction_for_both_orders_and_keeps_a_share_for_position() {
        let length = UpperBound::new;
        let tol = LINEAR_RESOLUTION;
        let lever = 4.0;
        for pair in [[lever, 2.0 * lever], [2.0 * lever, lever]] {
            let budget = ContactBudget::over(pair.map(length), tol).unwrap();
            let share = budget.position();
            assert!(3.0 * share <= tol && 3.0 * share >= tol.next_down().next_down());
            let normal = share / lever;
            let curvature = 2.0 * share / (lever * lever);
            for (n, c) in [(0.99, 0.99), (1.01, 0.0), (0.0, 1.01)] {
                let too_large = budget.excludes(LowerBound::new(n * normal), LowerBound::new(c * curvature));
                assert_eq!(too_large, n > 1.0 || c > 1.0);
                let tangent = budget.first_order();
                assert_eq!(tangent.position(), share);
                assert_eq!(
                    tangent.accepts(length(n * normal), UpperBound::INFINITY),
                    budget.accepts(length(n * normal), UpperBound::ZERO)
                );
                assert_eq!(
                    tangent.excludes(LowerBound::new(n * normal), LowerBound::new(c * curvature)),
                    budget.excludes(LowerBound::new(n * normal), LowerBound::ZERO)
                );
                assert_eq!(
                    budget.accepts(length(n * normal), length(c * curvature)),
                    agrees_to_order_within(1, n * normal, lever, share)
                        && agrees_to_order_within(2, c * curvature, lever, share)
                );
            }
            assert!(!budget.excludes(LowerBound::new(normal), LowerBound::new(curvature)));
            assert!(!budget.accepts(UpperBound::ZERO, UpperBound::INFINITY));
        }
        assert!(ContactBudget::over([length(tol), length(lever)], tol).is_none());
        assert!(ContactBudget::over([UpperBound::INFINITY; 2], tol).is_none());
        let exact = ContactBudget::over([length(lever); 2], 0.0).unwrap();
        assert!(exact.accepts(UpperBound::ZERO, UpperBound::ZERO));
    }

    #[test]
    fn the_part_a_contact_takes_is_the_larger_one_of_its_two_orders_and_one_where_the_budget_ends() {
        let length = UpperBound::new;
        let lever = 4.0;
        let budget = ContactBudget::over([length(lever); 2], LINEAR_RESOLUTION).unwrap();
        let share = budget.position();
        let (normal, curvature) = (share / lever, 2.0 * share / (lever * lever));
        for (n, c) in [
            (0.0, 0.0),
            (0.25, 0.5),
            (0.5, 0.25),
            (0.99, 0.0),
            (0.0, 1.01),
            (3.0, 0.5),
        ] {
            let [normals, forms] = [length(n * normal), length(c * curvature)];
            let part = budget.part_taken(normals, forms);
            assert!((part - n.max(c)).abs() < 1e-12, "{n} and {c}: {part}");
            assert_eq!(part <= 1.0, budget.accepts(normals, forms));
            // Without the second order the normals alone count, however far the second forms lie apart.
            let tangent = budget.first_order().part_taken(normals, UpperBound::INFINITY);
            assert!((tangent - n).abs() < 1e-12, "{n}: {tangent}");
        }
        assert_eq!(budget.part_taken(UpperBound::ZERO, UpperBound::INFINITY), f64::INFINITY);
    }

    #[test]
    #[should_panic(expected = "a budget without an allowance has no parts")]
    fn a_budget_without_an_allowance_has_no_parts() {
        let exact = ContactBudget::over([UpperBound::new(4.0); 2], 0.0).unwrap();
        exact.part_taken(UpperBound::ZERO, UpperBound::ZERO);
    }

    #[test]
    fn the_rule_of_continuity_at_order_one_is_the_tangency_rule_of_directions() {
        // Two normals at an angle: the rule of order 1 on its sine decides as the parallel test over the lever does.
        let lever = 80.0;
        for angle in [0.0, 1e-9, 1.2e-7, 1.3e-7, 1e-3] {
            let a = Vec3::new(0.0, 0.0, 1.0);
            let b = Vec3::new(crate::sin(angle), 0.0, crate::cos(angle));
            assert_eq!(
                agrees_to_order_within(1, a.cross(b).length(), lever, LINEAR_RESOLUTION),
                a.is_parallel_within(b, lever, LINEAR_RESOLUTION),
                "at {angle}"
            );
        }
    }

    #[test]
    fn the_rule_of_continuity_weighs_an_order_by_the_power_of_the_lever_over_its_factorial() {
        // At the bound the gap equals the tolerance: Δ = n! · tol / leverⁿ holds, a tenth more does not.
        let (lever, tol) = (40.0, 1e-5);
        for (order, factorial) in [(1, 1.0), (2, 2.0), (3, 6.0)] {
            let bound = factorial * tol / (1..=order).fold(1.0, |p, _| p * lever);
            assert!(
                (gap_of_order(order, -bound, lever) - tol).abs() < 1e-9 * tol,
                "order {order}"
            );
            assert_eq!(gap_of_order(order, f64::INFINITY, lever), f64::INFINITY);
            assert!(agrees_to_order_within(order, 0.99 * bound, lever, tol), "order {order}");
            assert!(
                agrees_to_order_within(order, -0.99 * bound, lever, tol),
                "order {order}"
            );
            assert!(!agrees_to_order_within(order, 1.1 * bound, lever, tol), "order {order}");
        }
    }

    #[test]
    fn a_point_rounded_to_f32_moves_by_at_most_the_bound_of_its_extent() {
        let mut random = SplitMix64::new(21);
        // Extents that are f32 numbers themselves, so that the halfway case below lies within them; the first two
        // below the smallest normal f32, where the spacing is fixed.
        let subnormal = f64::from(f32::MIN_POSITIVE) / 8.0;
        for extent in [
            subnormal,
            f64::from(f32::MIN_POSITIVE),
            0.0009765625,
            0.75,
            1.0,
            3.0,
            255.875,
            1024.0,
            4e5,
        ] {
            let bound = single_precision_rounding(extent);
            for _ in 0..1000 {
                let p = Vec3::new(
                    random.between(-extent, extent),
                    random.between(-extent, extent),
                    random.between(-extent, extent),
                );
                let rounded = Vec3::new(f64::from(p.x as f32), f64::from(p.y as f32), f64::from(p.z as f32));
                assert!(p.dist(rounded) <= bound, "{p:?} moves by {} > {bound}", p.dist(rounded));
            }
            // A coordinate halfway between two neighbours in f32 just below the extent moves by half their spacing.
            let below = extent as f32;
            let next = f32::from_bits(below.to_bits() - 1);
            let middle = (f64::from(below) + f64::from(next)) / 2.0;
            assert!((middle - f64::from(middle as f32)).abs() * sqrt(3.0) <= bound);
        }
    }

    /// 2 to the power `e`, from its bits: a normal f64 with the mantissa 1 and the exponent `e` (bias 1023).
    fn power_of_two(e: i32) -> f64 {
        f64::from_bits(u64::try_from(1023 + e).expect("a normal exponent") << 52)
    }

    #[test]
    fn the_rounding_to_f32_of_the_unit_cube_and_below_the_least_normal() {
        assert_eq!(single_precision_rounding(1.0), sqrt(3.0) * power_of_two(-24));
        // Below the smallest normal f32 the bound is that of the smallest normal: half the spacing of the subnormals.
        let least = single_precision_rounding(f64::from(f32::MIN_POSITIVE));
        assert_eq!(least, sqrt(3.0) * power_of_two(-150));
        for extent in [0.0, 1e-300, f64::from(f32::MIN_POSITIVE) / 2.0] {
            assert_eq!(single_precision_rounding(extent), least);
        }
    }

    #[test]
    #[should_panic(expected = "lies from 0 to the largest f32")]
    fn the_rounding_to_f32_of_a_negative_extent_is_a_bug() {
        single_precision_rounding(-1.0);
    }

    #[test]
    fn remeasuring_a_stored_tolerance_allows_one_model_spacing() {
        let tol = LINEAR_RESOLUTION;
        assert!(!exceeds_stored_tolerance(0.0, tol));
        assert!(!exceeds_stored_tolerance(tol, tol));
        assert!(!exceeds_stored_tolerance(MODEL_SPACING, 0.0));
        assert!(exceeds_stored_tolerance(tol + 2.0 * MODEL_SPACING, tol));
    }

    #[test]
    fn a_tolerance_at_the_bound_is_kept_and_one_above_exceeds_it() {
        assert!(!exceeds_local_tolerance(MAX_LOCAL_TOL));
        assert!(!exceeds_local_tolerance(LINEAR_RESOLUTION));
        assert!(exceeds_local_tolerance(MAX_LOCAL_TOL * (1.0 + f64::EPSILON)));
    }

    #[test]
    fn a_tolerance_holds_a_reach_up_to_the_bound() {
        assert_eq!(capped_tolerance(LINEAR_RESOLUTION), LINEAR_RESOLUTION);
        assert_eq!(capped_tolerance(MAX_LOCAL_TOL), MAX_LOCAL_TOL);
        // A reach beyond the bound, as the place where a curve grazes a surface has it: the bound.
        assert_eq!(capped_tolerance(MAX_LOCAL_TOL * 2.5), MAX_LOCAL_TOL);
        assert_eq!(capped_tolerance(f64::INFINITY), MAX_LOCAL_TOL);
    }

    #[test]
    fn the_zone_of_a_crossing_is_the_tolerance_over_the_sine_of_its_angle() {
        // At 30° the surfaces part by half the distance: the zone reaches twice the tolerance.
        assert!((first_order_reach(0.5, 1e-5) - 2e-5).abs() < 1e-20);
        assert!(
            (first_order_reach(-0.5, 1e-5) - 2e-5).abs() < 1e-20,
            "the side of the angle does not matter"
        );
        // Perpendicular, the zone is the tolerance itself, and a rounded sine above 1 does not shrink it.
        assert_eq!(first_order_reach(1.0, 1e-5), 1e-5);
        assert_eq!(first_order_reach(1.0 + f64::EPSILON, 1e-5), 1e-5);
        assert_eq!(first_order_reach(0.0, 1e-5), f64::INFINITY);
    }

    #[test]
    fn the_angle_of_a_touch_is_the_curvature_over_the_width_of_its_zone() {
        // Δκ = 0.5 and tol = 1e-4: the width √(2e-4 / 0.5) = 0.02, the angle 0.5 · 0.02 = 0.01, whichever way Δκ is
        // taken.
        assert!((second_order_angle(0.5, 1e-4) - 0.01).abs() < 1e-15);
        assert!((second_order_angle(-0.5, 1e-4) - 0.5 * second_order_reach(0.5, 1e-4)).abs() < 1e-15);
        assert_eq!(second_order_angle(0.0, 1e-4), 0.0);
    }

    #[test]
    fn a_ball_appears_under_the_arcsine_until_it_reaches_the_point() {
        assert_eq!(ball_half_angle(1.0, 2.0), Some(asin(0.5)));
        assert_eq!(ball_half_angle(0.0, 2.0), Some(0.0));
        assert_eq!(ball_half_angle(2.0, 2.0), None);
        assert_eq!(ball_half_angle(2.0, 2.0 + LINEAR_RESOLUTION / 2.0), None);
        assert_eq!(ball_half_angle(3.0, 2.0), None);
    }

    #[test]
    fn the_larger_tolerance_bounds_both_on_either_side() {
        assert_eq!(larger_tolerance(1e-4, 1e-3), 1e-3);
        assert_eq!(larger_tolerance(1e-3, 1e-4), 1e-3);
        assert_eq!(larger_tolerance(1e-4, 1e-4), 1e-4);
    }

    #[test]
    fn a_larger_tolerance_has_no_floor() {
        assert_eq!(
            larger_tolerance(0.0, LINEAR_RESOLUTION / TENTH),
            LINEAR_RESOLUTION / TENTH
        );
    }

    #[test]
    fn a_floored_tolerance_is_at_least_the_resolution() {
        assert_eq!(
            floored_tolerance(0.0),
            LINEAR_RESOLUTION,
            "an empty tolerance means the resolution"
        );
        assert_eq!(floored_tolerance(LINEAR_RESOLUTION / TENTH), LINEAR_RESOLUTION);
        assert_eq!(floored_tolerance(LINEAR_RESOLUTION), LINEAR_RESOLUTION);
        assert_eq!(floored_tolerance(MAX_LOCAL_TOL), MAX_LOCAL_TOL);
    }

    #[test]
    fn the_largest_tolerance_bounds_all_and_keeps_the_floor() {
        assert_eq!(
            largest_tolerance([]),
            LINEAR_RESOLUTION,
            "without tolerances, the lower bound"
        );
        assert_eq!(largest_tolerance([0.0, LINEAR_RESOLUTION / TENTH]), LINEAR_RESOLUTION);
        assert_eq!(largest_tolerance([1e-4, MAX_LOCAL_TOL, 2e-5]), MAX_LOCAL_TOL);
    }

    #[test]
    fn the_largest_of_one_tolerance_is_that_tolerance_floored() {
        for tol in [0.0, LINEAR_RESOLUTION / TENTH, LINEAR_RESOLUTION, 1e-4, MAX_LOCAL_TOL] {
            assert_eq!(largest_tolerance([tol]), floored_tolerance(tol), "{tol}");
        }
    }

    #[test]
    #[should_panic(expected = "exactly comparable quantities are numbers")]
    fn a_tolerance_of_nan_is_a_bug() {
        let _ = largest_tolerance([1e-4, f64::NAN]);
    }

    #[test]
    fn a_step_is_the_length_over_the_speed() {
        assert_eq!(parameter_step(3.0, 2.0), Some(1.5));
        assert_eq!(parameter_step(3.0, f64::INFINITY), Some(0.0));
    }

    #[test]
    fn no_length_is_no_step_at_every_speed() {
        assert_eq!(parameter_step(0.0, 2.0), Some(0.0));
        assert_eq!(parameter_step(0.0, 0.0), Some(0.0));
    }

    #[test]
    fn no_step_covers_a_length_at_a_standstill() {
        assert_eq!(parameter_step(3.0, 0.0), None);
    }

    #[test]
    #[should_panic(expected = "neither negative")]
    fn a_negative_length_is_a_bug() {
        parameter_step(-1.0, 2.0);
    }

    #[test]
    #[should_panic(expected = "neither negative")]
    fn a_negative_speed_is_a_bug() {
        parameter_step(1.0, -2.0);
    }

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

    /// The rules of two surfaces lying on each other at a point, at their bounds: a surface is regular down to a
    /// radius of curvature of the least size of a feature; the normals and the curvatures are the same where they
    /// part the surfaces by at most the tolerance over the extent, or differ by at most twice what a move by the
    /// tolerance changes of them.
    #[test]
    fn surfaces_agree_at_a_point_over_an_extent_or_as_far_as_a_move_by_the_tolerance_changes_them() {
        let tol = LINEAR_RESOLUTION;
        // Regular: κ · 10 τ ≤ 1.
        let least = 1.0 / (MIN_FEATURE_FACTOR * tol);
        assert!(is_regular_within(least, tol) && is_regular_within(-least, tol) && is_regular_within(0.0, tol));
        assert!(!is_regular_within(1.01 * least, tol));
        // The normals over a large extent: only the move counts, 2 τ κ.
        let (kappa, far) = (0.25, 1e4);
        let turn = DISPLACEMENT_FACTOR * tol * kappa;
        assert!(is_same_normal_within(turn, kappa, far, tol) && is_same_normal_within(-turn, -kappa, far, tol));
        assert!(!is_same_normal_within(1.01 * turn, kappa, far, tol));
        // Flat surfaces: only the extent counts, angle · size ≤ τ, and the angular resolution.
        let size = 50.0;
        assert!(is_same_normal_within(tol / size, 0.0, size, tol));
        assert!(!is_same_normal_within(1.01 * tol / size, 0.0, size, tol));
        assert!(is_same_normal_within(ANGULAR_RESOLUTION, 0.0, 1e9, tol));
        // The curvatures over a large extent: only the move counts, 2 τ κ².
        let change = DISPLACEMENT_FACTOR * tol * kappa * kappa;
        assert!(is_same_curvature_within(change, kappa, far, tol));
        assert!(is_same_curvature_within(-change, -kappa, far, tol));
        assert!(!is_same_curvature_within(1.01 * change, kappa, far, tol));
        // Flat surfaces: only the extent counts, ½ Δκ size² ≤ τ: the zone of the difference covers the extent.
        let over = 2.0 * tol / (size * size);
        assert!(is_same_curvature_within(over, 0.0, size, tol));
        assert!(!is_same_curvature_within(1.01 * over, 0.0, size, tol));
        assert!(second_order_reach(over, tol) >= size * (1.0 - 1e-12));
        // A surface moved along its normals by the tolerance, the case the rule is made for: κ becomes κ / (1 − τ κ).
        let moved = kappa / (1.0 - tol * kappa);
        assert!(is_same_curvature_within(moved - kappa, kappa, far, tol));
        // The measures of the pairs of the matrix of touches: a copy moved by 0.9 tolerances and the least touch.
        assert!(is_same_curvature_within(1.34 * tol * kappa * kappa, kappa, far, tol));
        assert!(!is_same_curvature_within(
            9_700.0 * tol * kappa * kappa,
            kappa,
            far,
            tol
        ));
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
    fn the_second_order_step_ends_where_the_lower_bound_of_the_quantity_reaches_zero() {
        // The general case: the bound gap + rate · s − curvature · s² / 2 is zero at the step, for a rate towards
        // zero, away from it and at rest.
        for (gap, rate, curvature) in [
            (8.0, -2.0, 1.0),
            (8.0, 2.0, 1.0),
            (1e-6, -1e-3, 2.9e-4),
            (3.0, 0.0, 0.25),
            (1e-9, 0.5, 4.0),
        ] {
            let step = second_order_step(gap, rate, curvature);
            let bound = gap + rate * step - curvature * step * step / 2.0;
            assert!(
                step > 0.0 && bound.abs() < 1e-9 * gap.max(1.0),
                "{gap} {rate} {curvature}: {step} {bound}"
            );
        }
        // The special cases against it: without curvature the step of Newton, the limit of ever less curvature; at
        // rest the reach of the second order.
        assert_eq!(second_order_step(8.0, -2.0, 0.0), 4.0);
        assert!((second_order_step(8.0, -2.0, 1e-12) - 4.0).abs() < 1e-9);
        assert!((second_order_step(3.0, 0.0, 0.25) - second_order_reach(0.25, 3.0)).abs() < 1e-12);
        // No bound where the quantity cannot reach zero, and no step where it is there and does not leave.
        assert_eq!(second_order_step(8.0, 2.0, 0.0), f64::INFINITY);
        assert_eq!(second_order_step(8.0, 0.0, 0.0), f64::INFINITY);
        assert_eq!(second_order_step(0.0, -1.0, 3.0), 0.0);
        assert_eq!(second_order_step(0.0, 0.0, 0.0), 0.0);
        assert_eq!(second_order_step(0.0, 1.0, 4.0), 0.5);
        // A touch of the second order, gap = c · d² at the rate −2 c d with the curvature 2 c doubled as a margin:
        // the step covers (√3 − 1) / 2 of the way d to the touch, whatever c and d.
        for (c, d) in [(2.9e-4, 80.0), (0.5, 1e-3), (7.0, 1e-7)] {
            let step = second_order_step(c * d * d, -2.0 * c * d, 2.0 * 2.0 * c);
            assert!((step / d - (sqrt(3.0) - 1.0) / 2.0).abs() < 1e-9, "{c} {d}: {step}");
        }
    }

    #[test]
    #[should_panic(expected = "a gap is not negative")]
    fn the_second_order_step_refuses_a_negative_gap() {
        second_order_step(-1.0, 0.0, 1.0);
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
    fn the_reach_of_a_touch_of_any_order_is_where_its_first_differing_term_reaches_the_tolerance() {
        let tol = 1e-6;
        for order in 1..=5u32 {
            let difference = -3.0;
            let d = nth_order_reach(order, difference, tol);
            let factorial: f64 = (2..=order).map(f64::from).product();
            assert!(
                (difference.abs() * pow(d, f64::from(order)) / factorial - tol).abs() < 1e-12 * tol,
                "{order}"
            );
        }
        // The second order is the touch of two curvatures.
        assert!((nth_order_reach(2, 0.25, tol) - second_order_reach(0.25, tol)).abs() < 1e-15);
        assert_eq!(
            nth_order_reach(3, 0.0, tol),
            f64::INFINITY,
            "derivatives that do not differ do not part"
        );
        assert_eq!(nth_order_reach(3, 1.0, 0.0), 0.0);
    }

    #[test]
    fn derived_constants_follow_the_linear_resolution() {
        assert!((CONSTRAINT_RESOLUTION - 1e-6).abs() <= 1e-6 * f64::EPSILON);
        const { assert!(CONSTRAINT_TARGET < CONSTRAINT_RESOLUTION) };
        const { assert!(SKETCH_LENGTH_ACCURACY < CONSTRAINT_RESOLUTION) };
        const { assert!(CONSTRAINT_TARGET < SKETCH_METRIC_TARGET) };
        const { assert!(SKETCH_METRIC_TARGET + 2.0 * SKETCH_LENGTH_ACCURACY < CONSTRAINT_RESOLUTION) };
        assert_eq!(MAX_LOCAL_TOL, 1e-3);
        assert_eq!(MIN_FEATURE_FACTOR * MAX_LOCAL_TOL, 1e-2);
    }

    #[test]
    fn the_resolution_is_far_above_the_spacing_of_f64_at_the_edge() {
        const { assert!(LINEAR_RESOLUTION / MODEL_SPACING > 1e4) };
    }

    #[test]
    fn the_residual_rounding_grows_with_the_magnitude_of_the_coordinates() {
        assert_eq!(residual_rounding_at(0.0), RESIDUAL_ROUNDING * f64::EPSILON);
        assert_eq!(residual_rounding_at(-7.0), residual_rounding_at(7.0));
        assert_eq!(residual_rounding_at(1e3), RESIDUAL_ROUNDING * f64::EPSILON * 1001.0);
        // At the edge of the model space it is a few units of the spacing there, far below the resolution.
        assert!(residual_rounding_at(MODEL_EXTENT) < 20.0 * MODEL_SPACING);
        assert!(residual_rounding_at(MODEL_EXTENT) < LINEAR_RESOLUTION / 1e3);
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
    fn parameters_compare_with_the_resolution_at_the_larger_one() {
        let (a, step) = (-50.0, parameter_resolution_at(50.0));
        assert_eq!(compare_parameters(a, a + 0.5 * step), Comparison::Within);
        assert_eq!(compare_parameters(a, a + 2.0 * step), Comparison::Less);
        assert_eq!(compare_parameters(a + 2.0 * step, a), Comparison::Greater);
        // At the bound: the resolution at the larger parameter itself is within, the next number beyond it not.
        let bound = parameter_resolution_at(PARAMETER_RESOLUTION);
        assert_eq!(compare_parameters(0.0, bound), Comparison::Within);
        assert_eq!(compare_parameters(0.0, 2.0 * bound), Comparison::Less);
        // The special case (same_parameter) against the general one.
        for (x, y) in [
            (1.0, 1.0 + 1e-13),
            (1.0, 1.0 + 1e-11),
            (0.0, 1e-12),
            (0.0, 1e-11),
            (-7.0, 7.0),
            (3.0, 3.0),
        ] {
            assert_eq!(
                same_parameter(x, y),
                compare_parameters(x, y) == Comparison::Within,
                "{x} and {y}"
            );
            assert_eq!(
                compare_parameters(y, x),
                compare_parameters(x, y).reverse(),
                "{x} and {y}"
            );
        }
        // The open ends of an unbounded range are equal only to themselves.
        let inf = f64::INFINITY;
        assert_eq!(compare_parameters(inf, inf), Comparison::Within);
        assert_eq!(compare_parameters(-inf, inf), Comparison::Less);
        assert_eq!(compare_parameters(1e300, inf), Comparison::Less);
    }

    #[test]
    fn a_gap_within_the_reach_of_the_second_order_is_in_the_zone_of_the_touch() {
        let (dk, tol) = (1.0 / 60.0, 1e-5);
        let reach = second_order_reach(dk, tol);
        assert_eq!(touch_zone(0.5 * reach, dk, tol), Comparison::Within);
        assert_eq!(touch_zone(reach, dk, tol), Comparison::Within, "the bound is within");
        assert_eq!(touch_zone(reach.next_up(), dk, tol), Comparison::Greater);
        assert_eq!(
            touch_zone(-2.0 * reach, -dk, tol),
            Comparison::Less,
            "the sign of the curvature does not matter"
        );
        for gap in [-1.0, -reach, 0.0, 0.01, reach, 0.1] {
            assert_eq!(touch_zone(gap, dk, tol), classify(gap, reach), "{gap}");
        }
        assert_eq!(
            touch_zone(1e6, 0.0, tol),
            Comparison::Within,
            "equal curvatures never part"
        );
    }

    #[test]
    fn a_zone_without_a_bound_holds_every_gap() {
        for gap in [-3.0, -1.0, -0.5, 0.0, 0.5, 1.0, 3.0] {
            assert_eq!(zone_side(gap, 1.0), classify(gap, 1.0), "{gap}");
            assert_eq!(zone_side(gap, f64::INFINITY), Comparison::Within, "{gap}");
        }
        assert_eq!(zone_side(f64::INFINITY, f64::INFINITY), Comparison::Within);
        assert_eq!(
            zone_side(1e-300, 0.0),
            Comparison::Greater,
            "a zone of no width holds its middle only"
        );
    }

    #[test]
    #[should_panic(expected = "a number")]
    fn a_gap_that_is_no_number_lies_in_no_zone() {
        zone_side(f64::NAN, f64::INFINITY);
    }

    #[test]
    fn a_crossing_has_a_zone_also_where_the_surfaces_touch() {
        let tol = 1e-5;
        // At a large angle the zone of the first order: 1e-5 / 0.5 = 2e-5, which the bend changes by 4e-11 only.
        assert_eq!(crossing_zone(1.99e-5, 0.5, 0.1, tol), Comparison::Within);
        assert_eq!(crossing_zone(2.01e-5, 0.5, 0.1, tol), Comparison::Greater);
        assert_eq!(
            crossing_zone(-2.01e-5, -0.5, -0.1, tol),
            Comparison::Less,
            "the side of the angle and of the bend does not matter, that of the gap is told"
        );
        // Where they touch, the zone of the second order: √(2 · 1e-5 / 0.2) = 0.01.
        assert_eq!(crossing_zone(0.0099, 0.0, 0.2, tol), Comparison::Within);
        assert_eq!(crossing_zone(0.0101, 0.0, 0.2, tol), Comparison::Greater);
        for gap in [0.001, 0.0099, 0.0101, 1.0] {
            assert_eq!(crossing_zone(gap, 0.0, 0.2, tol), touch_zone(gap, 0.2, tol), "{gap}");
        }
        // Between, the root of 1e-5 − 1e-3 · x − 0.1 · x² = 0: x = 2 · 1e-5 / (√(1e-6 + 4e-6) + 1e-3) = 0.00618.
        let x = 2.0 * tol / (sqrt(1e-6 + 4e-6) + 1e-3);
        assert!((x - 0.00618).abs() < 1e-5, "{x}");
        assert_eq!(crossing_zone(0.99 * x, 1e-3, 0.2, tol), Comparison::Within);
        assert_eq!(crossing_zone(1.01 * x, 1e-3, 0.2, tol), Comparison::Greater);
        // Neither parting nor bending apart, they lie on each other within the tolerance there.
        assert_eq!(crossing_zone(1.0, 0.0, 0.0, tol), Comparison::Within);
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
