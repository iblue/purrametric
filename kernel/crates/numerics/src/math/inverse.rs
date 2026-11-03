//! Arctangent, the angle of a point, arcsine and arccosine, from Taylor expansions at nodes derived at compile time
//! ([`super::constants`]).
//!
//! The arctangent of t in [0, 1] is the expansion at the nearest of the nodes j/16 at u = t − c (exact), |u| ≤ 1/32; the
//! sum a₀ + a₁ u carries its rounding. A larger argument takes
//! π/2 minus the arctangent of its reciprocal, the angle of a point that of the smaller coordinate over the larger, both
//! with the quotient's rounding error carried into u. The arcsine of x in [0, 1/2] is its expansion at the nearest of
//! the nodes j/32; beyond, arcsin x = π/2 − 2 arcsin √((1 − x)/2), the root with its rounding error carried. The
//! arccosine is π/2 minus the arcsine, or twice the arcsine of that root.
//!
//! Decision: expansions at nodes, against the reduction to an eighth by (t − c)/(1 + t c) and the angle of the point
//! (√(1 − x²), x) for the arcsine: no division for an arctangent up to 1 and an arcsine up to 1/2, no square root for
//! the latter, and one division for the angle of a point. Twice as fast as the reductions, and as fast as a library
//! that evaluates rational approximations. Rejected: rational approximations, whose division the expansions avoid.

use std::f64::consts::{FRAC_PI_2, PI};

use super::constants::{ASIN_LAST_NODE, ASIN_NODES, ASIN_TAYLOR, ATAN_NODES, ATAN_TAYLOR, HALF_PI, Taylor};
use super::{add_double, polynomial};
use crate::exact::{two_product, two_sum};

/// Below this magnitude arctan x and arcsin x round to x: x³/3 and x³/6 lie below half a unit in the last place of x.
/// 2⁻²⁷. Follows from the format.
const TINY: f64 = 1.0 / 134_217_728.0;

/// Beyond this magnitude arctan x rounds to π/2: 1/x lies below half a unit in the last place of π/2. 2⁶⁰. Follows
/// from the format.
const HUGE: f64 = 1_152_921_504_606_846_976.0;

/// π as a double-double.
const PI_DOUBLE: (f64, f64) = (2.0 * HALF_PI.0, 2.0 * HALF_PI.1);

/// The expansion `taylor` at c + u + u_lo, as a double-double (hi, lo), not normalized: a₀ + a₁ u with the rounding of
/// the sum carried, the rest rounded.
#[inline(always)]
fn expand(taylor: &Taylor, u: f64, u_lo: f64) -> (f64, f64) {
    // a₁ u rounds by half a unit of itself; measured against the platform it moves no result by more than a unit.
    let p = taylor.slope.0 * u;
    let (s, se) = two_sum(taylor.value.0, p);
    let rest = u * u * polynomial(u, &taylor.higher);
    let small = taylor.value.1 + (taylor.slope.1 * u + taylor.slope.0 * u_lo);
    (s, se + (small + rest))
}

/// The nearest node of `nodes` per unit to t ≥ 0, at most `last`: its index and t − c, exact (t lies within half a
/// spacing of c, so within a factor 2 of it unless c = 0, Sterbenz).
#[inline(always)]
fn nearest_node(t: f64, nodes: usize, last: usize) -> (usize, f64) {
    let (_, j) = super::round_to_integer(t * nodes as f64);
    let j = (j as usize).min(last);
    (j, t - j as f64 / nodes as f64)
}

/// arctan(t + t_lo) for t in [0, 1], as a double-double, not normalized.
#[inline(always)]
fn atan_unit(t: f64, t_lo: f64) -> (f64, f64) {
    let (j, u) = nearest_node(t, ATAN_NODES, ATAN_NODES);
    expand(&ATAN_TAYLOR[j], u, t_lo)
}

/// arctan(num / den) for finite 0 ≤ num ≤ den, den > 0, as a double-double, not normalized: of the quotient rounded
/// once. Its rounding, half a unit of t, reaches the result through the derivative 1/(1 + t²) ≤ 1, so by half a unit at
/// most, and less where the octant adds π/2 or π.
#[inline(always)]
fn atan_ratio(num: f64, den: f64) -> (f64, f64) {
    let t = num / den;
    if t < TINY {
        return (t, 0.0);
    }
    atan_unit(t, 0.0)
}

/// The angle of the direction (`den`, `num`) turned into its octant: the arctangent `first` of the ratio of the smaller
/// coordinate over the larger, taken from π/2 if the direction is `steep` (|y| > |x|), and mirrored to the west half if
/// it points `west` (x < 0): offset ± first with the offset 0, π/2 or π, in one addition of double-doubles.
#[inline(always)]
fn toward(first: (f64, f64), steep: bool, west: bool) -> (f64, f64) {
    let (offset, negate) = match (steep, west) {
        (false, false) => return first,
        (true, false) => (HALF_PI, true),
        (true, true) => (HALF_PI, false),
        (false, true) => (PI_DOUBLE, true),
    };
    let first = if negate { (-first.0, -first.1) } else { first };
    add_double(offset, first)
}

/// Arctangent in [−π/2, π/2].
///
/// # Cost
/// A polynomial of degree 11; beyond 1 a division more.
#[inline]
pub fn atan(x: f64) -> f64 {
    if x.is_nan() {
        return x;
    }
    let a = x.abs();
    if a < TINY {
        return x;
    }
    if a >= HUGE {
        return FRAC_PI_2.copysign(x);
    }
    let (hi, lo) = if a <= 1.0 {
        atan_unit(a, 0.0)
    } else {
        // The arctangent of the reciprocal, taken from π/2.
        toward(atan_ratio(1.0, a), true, false)
    };
    (hi + lo).copysign(x)
}

/// The angle of the point (x, y) in [−π, π], with the quadrant from the signs of both, as IEEE 754 defines it: ±0
/// and ±π on the axis of x by the signs of zero, ±π/2 on the axis of y, the diagonals of the infinities. NaN if either
/// is NaN.
///
/// # Cost
/// A division and a polynomial of degree 11.
#[inline]
pub fn atan2(y: f64, x: f64) -> f64 {
    if x.is_nan() || y.is_nan() {
        return x + y;
    }
    let (ay, ax) = (y.abs(), x.abs());
    let west = x.is_sign_negative();
    let angle = if ay == 0.0 {
        if west { PI } else { 0.0 }
    } else if ax == 0.0 || (ay.is_infinite() && ax.is_finite()) {
        FRAC_PI_2
    } else if ax.is_infinite() {
        match (ay.is_infinite(), west) {
            (true, false) => FRAC_PI_2 / 2.0,
            (true, true) => {
                let (hi, lo) = toward((HALF_PI.0 / 2.0, HALF_PI.1 / 2.0), false, true);
                hi + lo
            }
            (false, false) => 0.0,
            (false, true) => PI,
        }
    } else {
        let steep = ay > ax;
        let (num, den) = if steep { (ax, ay) } else { (ay, ax) };
        let (hi, lo) = toward(atan_ratio(num, den), steep, west);
        hi + lo
    };
    angle.copysign(y)
}

/// arcsin(a) for a in [0, 1] as a double-double: the expansion up to 1/2, beyond π/2 − 2 arcsin √((1 − a)/2) (see the
/// module). Also returns the arcsine r of the root and whether it was taken, for the arccosine.
#[inline(always)]
fn asin_parts(a: f64) -> ((f64, f64), bool) {
    let half = ASIN_LAST_NODE as f64 / ASIN_NODES as f64;
    if a <= half {
        let (j, u) = nearest_node(a, ASIN_NODES, ASIN_LAST_NODE);
        return (expand(&ASIN_TAYLOR[j], u, 0.0), false);
    }
    // (1 − a)/2 is exact (Sterbenz, and a halving); its root with the residual as a double-double.
    let v = (1.0 - a) * 0.5;
    let y = super::sqrt(v);
    let (s, se) = two_product(y, y);
    // At a = 1 the root is 0 and exact.
    let y_lo = if y > 0.0 { ((v - s) - se) / (2.0 * y) } else { 0.0 };
    let (j, u) = nearest_node(y, ASIN_NODES, ASIN_LAST_NODE);
    (expand(&ASIN_TAYLOR[j], u, y_lo), true)
}

/// Arcsine in [−π/2, π/2]. NaN outside [−1, 1].
///
/// # Cost
/// Up to 1/2 an exact product and a polynomial of degree 11; beyond, a square root and a division more.
#[inline]
pub fn asin(x: f64) -> f64 {
    let a = x.abs();
    // NaN and beyond 1.
    if a.is_nan() || a > 1.0 {
        return f64::NAN;
    }
    if a < TINY {
        return x;
    }
    let (r, of_root) = asin_parts(a);
    let (hi, lo) = if of_root {
        add_double(HALF_PI, (-2.0 * r.0, -2.0 * r.1))
    } else {
        r
    };
    (hi + lo).copysign(x)
}

/// Arccosine in [0, π]: π/2 − arcsin x up to |x| = 1/2, beyond 2 arcsin √((1 − |x|)/2), from π for a negative x. NaN
/// outside [−1, 1].
///
/// # Cost
/// As [`asin`].
#[inline]
pub fn acos(x: f64) -> f64 {
    let a = x.abs();
    // NaN and beyond 1.
    if a.is_nan() || a > 1.0 {
        return f64::NAN;
    }
    let (r, of_root) = asin_parts(a);
    let negative = x < 0.0;
    let (hi, lo) = match (of_root, negative) {
        (false, false) => add_double(HALF_PI, (-r.0, -r.1)),
        (false, true) => add_double(HALF_PI, r),
        (true, false) => (2.0 * r.0, 2.0 * r.1),
        (true, true) => add_double(PI_DOUBLE, (-2.0 * r.0, -2.0 * r.1)),
    };
    hi + lo
}
