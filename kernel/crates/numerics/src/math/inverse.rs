//! Arctangent, the angle of a point, arcsine and arccosine.
//!
//! The arctangent of t in [0, 1] is the Taylor expansion at the nearest of the nodes j/16 at u = t − c (exact), |u| ≤
//! 1/32, derived at compile time ([`super::constants`]); the sum a₀ + a₁ u carries its rounding. A larger argument
//! takes π/2 minus the arctangent of its reciprocal, the angle of a point that of the smaller coordinate over the
//! larger, from the quotient rounded once. The arcsine of x in [−1/2, 1/2] is x + x z G(z), z = x², with G a rational
//! function fitted at compile time ([`rational`]); beyond, arcsin x = π/2 − 2 arcsin √((1 − |x|)/2) from the same G.
//! The arccosine is π/2 minus the arcsine, or twice the arcsine of that root (from π for a negative x).
//!
//! Decision: expansions at nodes for the arctangent, against the reduction to an eighth by (t − c)/(1 + t c): no
//! division up to 1, one division for the angle of a point. A rational function for the arcsine, against expansions at
//! nodes, which needed a lookup and double-doubles, and against a polynomial, which needs 13 terms near the
//! singularity of the arcsine at 1: ten coefficients and a division, faster than a library's own rational function.

use std::f64::consts::{FRAC_PI_2, PI};

use super::constants::{ATAN_NODES, ATAN_TAYLOR, HALF_PI, Taylor};
use super::economize::rational;
use super::{POLYNOMIAL_ACCURACY, add_double, mul_double, polynomial};
use crate::exact::two_sum;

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

/// A bound of the error of [`atan2`] in units in the last place of the exact angle: 3, for every pair of numbers (the
/// special cases of the axes and of the infinities are constants rounded once). Derived from the implementation, term
/// by term, in units of the exact result r:
///
/// - The quotient t of the smaller coordinate over the larger rounds once, by at most u · t relative (u = 2⁻⁵³), and
///   reaches the angle through the derivative 1/(1 + t²): by at most u · t / (1 + t²) ≤ u · arctan t, so below one
///   unit of arctan t (a unit of a number x is at least u · |x|). A subnormal quotient is returned as it is, within
///   half its spacing, which is that of the result.
/// - The expansion at the node c = j/16 ([`expand`]): u = t − c is exact (Sterbenz); the product a₁ u rounds by half
///   a unit of itself, and |a₁ u| ≤ 1/32 · 1/(1 + c²) lies below the result arctan t ≥ arctan(1/32) for j ≥ 1, so in
///   its binade or below: at most half a unit of the result; for j = 0, a₁ = 1 and the product is exact.
/// - The economized rest of the series is within [`POLYNOMIAL_ACCURACY`] = 2⁻⁵⁶, an eighth of a unit, checked at
///   compile time, and the Taylor terms beyond the thirteenth add below 2⁻⁷⁰ (|aₖ| ≤ 1/k, |u| ≤ 1/32). Its
///   evaluation, at most ten roundings each relative to its terms, whose sum Σ |aₖ| |u|ᵏ ≤ 2⁻¹⁰ lies ten binades below
///   the result for j ≥ 1 (and t² / 3 below it for j = 0), adds below a quarter of a unit.
/// - The double-double sums (the value and slope at the node, the octant offset π/2 or π of [`toward`]) round in their
///   low parts only, far below a unit; the octant offset puts the result above π/4 ≥ arctan t, so the errors of the
///   arctangent count in units of the result as well.
/// - The final sum of the head and the tail rounds by half a unit.
///
/// Together at most 1/2 + 1 + 1/2 + 1/8 + 1/4 and the low parts, below 2.5 units: 3. The tests against an exact
/// reference measure at most 1.5.
pub const ATAN2_ERROR_ULPS: u32 = 3;

/// The largest argument of the series of the arcsine, z = x² for |x| ≤ 1/2 and v = (1 − |x|)/2 beyond: 1/4 either way,
/// the threshold 1/2 balancing both. Depends on nothing else.
const ASIN_SERIES_RADIUS: f64 = 0.25;

/// The terms of the series of G(z) = (arcsin(√z)/√z − 1)/z = Σₙ Cₙ zⁿ⁻¹/(2n + 1), Cₙ = (2n)!/(4ⁿ (n!)²), that the
/// approximation is fitted to: 45, their rest below 2⁻⁹⁰ over [0, 1/4].
const ASIN_SERIES_TERMS: usize = 45;

/// The series of G as double-doubles.
const ASIN_TAYLOR: [(f64, f64); ASIN_SERIES_TERMS] = {
    let mut series = [(0.0, 0.0); ASIN_SERIES_TERMS];
    let mut c = (1.0, 0.0);
    let mut n = 1;
    while n <= ASIN_SERIES_TERMS {
        c = super::divide_double(mul_double(c, ((2 * n - 1) as f64, 0.0)), (2 * n) as f64);
        series[n - 1] = super::divide_double(c, (2 * n + 1) as f64);
        n += 1;
    }
    series
};

/// The numerator and the denominator of the rational function that approximates G over [0, [`ASIN_SERIES_RADIUS`]]
/// ([`rational`]): degrees 5 and 4, within [`POLYNOMIAL_ACCURACY`] of arcsin(√z)/√z once multiplied by z.
///
/// Decision: a rational function, against the polynomial of 13 terms that economization needs for this function, whose
/// singularity at z = 1 lies close to the interval: ten coefficients and a division do with fewer operations what the
/// polynomial did, which made the arcsine above 1/2 and the arccosine slower than a library with such a function.
const ASIN_RATIONAL: ([f64; 6], [f64; 5]) = {
    let (p, q, worst) = rational::<ASIN_SERIES_TERMS, 6, 5>(&ASIN_TAYLOR, ASIN_SERIES_RADIUS);
    assert!(
        worst * ASIN_SERIES_RADIUS <= POLYNOMIAL_ACCURACY,
        "the arcsine's accuracy"
    );
    (p, q)
};

/// A bound of the condition of the numerator of [`ASIN_RATIONAL`] over [0, [`ASIN_SERIES_RADIUS`]]
/// ([`super::condition`]), checked where the error bounds count on it.
const ASIN_NUMERATOR_CONDITION: f64 = 3.7;

/// The same for the denominator.
const ASIN_DENOMINATOR_CONDITION: f64 = 6.7;

/// A bound of the relative error of the evaluation of G = P / Q ([`asin_series`]) in units u = 2⁻⁵³, to the first
/// order: [`super::ESTRIN_ROUNDINGS`] times the condition of each polynomial and one rounding of the quotient,
/// 8 · 3.7 + 8 · 6.7 + 1 = 84.2. Checked against the conditions where the error bounds count on it.
const ASIN_SERIES_ROUNDING: f64 = 85.0;

/// A bound of the error of [`asin`] in units in the last place of the exact value: 6, for every argument in [−1, 1].
/// Derived from the implementation, with u = 2⁻⁵³ and G evaluated within [`ASIN_SERIES_ROUNDING`] u relative to it
/// (checked) and within [`POLYNOMIAL_ACCURACY`] of the series once multiplied by its argument (sampled at compile time
/// on a grid fine enough that the error of the fit, which moves smoothly, exceeds the sampled one by a few percent at
/// most; counted here at twice the accuracy):
///
/// - |x| ≤ 1/2: arcsin x = x + rest with rest = x z G(z), z = x², |rest| ≤ 0.045 |y| for the exact value y (G ≤
///   0.19). The rest errs by the evaluation of G and the roundings of z, x z and the product, below 89u relative to
///   it, so 4.0u |y|, and by the fit, 2 · 2⁻⁵⁶ |x|: 0.25u |y|. The final sum rounds by half a unit in the last place.
///   As u |y| is less than a unit in the last place of y: below 4.8 units.
/// - |x| > 1/2: π/2 − 2 (y + w) with v = (1 − |x|)/2 exact, y = √v rounded once and w = y v G(v) ≤ 0.024; the
///   result lies in [π/6, π/2], where a unit in the last place is at least u. The root errs by half a unit of y < 1/2,
///   at most u/4, and reaches the result through 2 (1 + v G) ≤ 2.1: 0.53u. The rest w errs by 87u relative to it: 2 ·
///   87u · 0.0236 = 4.11u; the fit by 2 · 2 · 2⁻⁵⁶ y: 0.25u. The head of π/2 less twice the head of y is exact, the
///   sums of the rests round below 0.02u, and the final sum by half a unit in the last place: below 5.5 units.
///
/// The conditions are bounded crudely (the least value of a polynomial as its constant less the other terms at the end
/// of the interval); measured, they are 2.7 and 3.4, which would give 4. The tests against an exact reference measure
/// at most 1.3.
pub const ASIN_ERROR_ULPS: u32 = {
    assert!(
        super::condition(&ASIN_RATIONAL.0, ASIN_SERIES_RADIUS) <= ASIN_NUMERATOR_CONDITION,
        "the condition of the numerator of the arcsine the error bound counts on"
    );
    assert!(
        super::condition(&ASIN_RATIONAL.1, ASIN_SERIES_RADIUS) <= ASIN_DENOMINATOR_CONDITION,
        "the condition of the denominator of the arcsine the error bound counts on"
    );
    assert!(
        super::ESTRIN_ROUNDINGS * (ASIN_NUMERATOR_CONDITION + ASIN_DENOMINATOR_CONDITION) + 1.0 <= ASIN_SERIES_ROUNDING,
        "the rounding of the series of the arcsine the error bounds count on"
    );
    6
};

/// A bound of the error of [`acos`] in units in the last place of the exact value: 6, for every argument in [−1, 1].
/// Derived from the implementation as [`ASIN_ERROR_ULPS`], with the same rest w (or rest) and its errors, whose
/// conditions are checked there:
///
/// - |x| ≤ 1/2: π/2 − (x + rest) in [π/3, 2π/3], where a unit in the last place is at least 2u. The rest errs by
///   89u · 0.024 + 2⁻⁵⁵ |x| ≤ 2.2u; the inner sums round by at most u/2 (x less the rest of π/2 less the rest, below
///   0.55) and a few hundredths; the final difference by half a unit, u or 2u. Below 3.8u + half a unit: 2.4 units.
/// - x > 1/2: 2 (y + w), the sum rounded once and doubled exactly. Relative to s = y + w ≥ y: the root errs by half a
///   unit of y, at most half a unit of s, through 1 + v G ≤ 1.05: 0.53 units of s; w by 87u · 0.045 s = 3.9u s, the fit
///   by 0.13u s, and the sum by half a unit of s. Doubling keeps the units: below 5.1 units.
/// - x < −1/2: π − 2 (y + w) in [2π/3, π], where a unit is at least 4u: the errors of 2 (y + w) as above, below 2 ·
///   (0.53u + 2.1u + 0.06u), the inner difference with the rest of π below u and the final one half a unit: below 2.6
///   units.
///
/// The tests against an exact reference measure at most 1.2.
pub const ACOS_ERROR_ULPS: u32 = 6;

/// G(z) for z in [0, 1/4].
#[inline(always)]
fn asin_series(z: f64) -> f64 {
    polynomial(z, &ASIN_RATIONAL.0) / polynomial(z, &ASIN_RATIONAL.1)
}

/// The bits of a square root kept in its head: 26, so that twice the head is a multiple of the unit of π/2 at its
/// size (Dekker's split).
const ROOT_HEAD_MASK: u64 = !((1 << 27) - 1);

/// arcsin x for |x| ≤ 1/2 as x and its rest x z G(z), z = x², signed as x: arcsin x = x + rest.
#[inline(always)]
fn asin_near_zero(x: f64) -> f64 {
    let z = x * x;
    x * z * asin_series(z)
}

/// arcsin a for a in (1/2, 1] as π/2 − 2 (y + w): v = (1 − a)/2 exact (Sterbenz, and a halving), y = √v rounded and w
/// = y v G(v), its root's arcsine less the root.
///
/// Decision: one rational function over [0, 1/4] for both ranges of the arcsine, against Taylor expansions at nodes:
/// no lookup of an expansion, no double-double where the argument is at most 1/2, and twice as fast. The root rounded
/// once, its error at most half a unit of y, a quarter of a unit of the result π/2 − 2y ≥ π/6; measured, no result
/// more than one unit off the platform, against the rounding of the root carried as (v − r²)/(y + r), a division that
/// made the arcsine above 1/2 a third slower. Rejected: a polynomial per half of [0, 1/4], two terms fewer, whose
/// coefficients loaded by an index cost more than the terms.
#[inline(always)]
fn asin_by_root(a: f64) -> (f64, f64) {
    let v = (1.0 - a) * 0.5;
    let y = super::sqrt(v);
    (y, y * v * asin_series(v))
}

/// π/2 − 2 (y + w) for the parts of [`asin_by_root`], rounded once: y cut to its head r of 26 bits, so that π/2 − 2r is
/// exact (both lie on the grid of the units of π/2), and the rest added to the rest of π/2.
#[inline(always)]
fn half_pi_less_twice(y: f64, w: f64) -> f64 {
    let r = f64::from_bits(y.to_bits() & ROOT_HEAD_MASK);
    (HALF_PI.0 - 2.0 * r) + (HALF_PI.1 - 2.0 * ((y - r) + w))
}

/// The constants of the arccosine beyond |x| = 1/2 by the sign bit of x: offset (as a double-double) and the factor of
/// y + w, 0 − (−2)(y + w) for a positive x and π − 2 (y + w) for a negative one.
const ACOS_BY_SIGN: [(f64, f64, f64); 2] = [(0.0, 0.0, -2.0), (PI_DOUBLE.0, PI_DOUBLE.1, 2.0)];

/// True if `a` ≥ 0 is beyond 1 or NaN: the bits of every such number lie above those of 1, so that one comparison of
/// integers tells them.
#[inline(always)]
fn beyond_one(a: f64) -> bool {
    a.to_bits() > 1.0f64.to_bits()
}

/// Arcsine in [−π/2, π/2]. NaN outside [−1, 1].
///
/// # Cost
/// Up to 1/2 a polynomial of degree 12; beyond, a square root, a division and the same polynomial.
#[inline]
pub fn asin(x: f64) -> f64 {
    let a = x.abs();
    if beyond_one(a) {
        return f64::NAN;
    }
    if a <= 0.5 {
        return x + asin_near_zero(x);
    }
    let (y, w) = asin_by_root(a);
    half_pi_less_twice(y, w).copysign(x)
}

/// Arccosine in [0, π]: π/2 − arcsin x up to |x| = 1/2, beyond 2 arcsin √((1 − |x|)/2), from π for a negative x. NaN
/// outside [−1, 1].
///
/// # Cost
/// As [`asin`].
#[inline]
pub fn acos(x: f64) -> f64 {
    let a = x.abs();
    if beyond_one(a) {
        return f64::NAN;
    }
    if a <= 0.5 {
        // π/2 − (x + rest): the inner sum rounds by at most 2⁻⁵⁴ against a result above 1, a quarter of its unit.
        return HALF_PI.0 - (x - (HALF_PI.1 - asin_near_zero(x)));
    }
    let (y, w) = asin_by_root(a);
    // 2 (y + w) east, π − 2 (y + w) west, the inner sum rounding by a quarter of the unit of the result at most: one
    // formula whose constants the sign bit looks up, so that no branch depends on the sign, which a random argument
    // would mispredict.
    let (offset, offset_lo, scale) = ACOS_BY_SIGN[(x.to_bits() >> 63) as usize];
    offset - (scale * (y + w) - offset_lo)
}
