//! Sine, cosine and tangent: the angle reduced to r = x − k · π/2 with |r| ≤ π/4 as a double-double, then the Taylor
//! series of sine and cosine at r, chosen and signed by k mod 4.
//!
//! The reduction subtracts π/2 in three pieces for an angle below 2²⁰ (Cody and Waite), and for a larger one, or one so
//! near a multiple of π/2 that the pieces leave too few bits, multiplies the angle exactly by the bits of 2/π that
//! matter (Payne and Hanek). Both from the constants derived at compile time ([`super::constants`]), read as literals
//! ([`super::tables`]).

use std::f64::consts::FRAC_PI_4;

use super::economize::economized;
use super::tables::{COSINE, HALF_PI, HALF_PI_PIECES, HALF_PI_TAIL, SINE, TWO_OVER_PI};
use super::{
    EXPONENT_BIAS, EXPONENT_MASK, FRACTION_BITS, FRACTION_MASK, POLYNOMIAL_ACCURACY,
    alternating_inverse_factorials_double, polynomial, power_of_two, round_to_integer,
};
use crate::exact::{fast_two_sum, two_product, two_sum};
use crate::jet::JetScalar;

/// The largest magnitude reduced in pieces (Cody and Waite): its multiple k of π/2 stays below 2²⁰, so that k times a
/// piece of 33 bits is exact. Depends on the pieces of [`HALF_PI_PIECES`].
const MEDIUM_ANGLE: f64 = 1_048_576.0;

/// The smallest remainder the quick reduction by two pieces leaves as it is: k · tail rounds by 2⁻⁸⁶ · k ≤ 2⁻⁶⁶, below
/// 2⁻⁶⁰ of a remainder from 2⁻⁶ on; a smaller one takes the four pieces. Depends on [`MEDIUM_ANGLE`].
const QUICK_REMAINDER: f64 = 1.0 / 64.0;

/// The smallest remainder the reduction in pieces leaves as it is: the last piece of π/2 is off by 2⁻¹⁵² and its
/// product with k rounds by 2⁻¹³² at most, so a remainder above 2⁻⁷⁰ keeps more than 60 correct bits; a smaller one, an
/// angle within 2⁻⁷⁰ of a multiple of π/2 (closer than any `f64` below 2²⁰ comes, so in fact never), is reduced exactly
/// instead. The multiples of π/2 as `f64`, frequent angles, lie about 2⁻⁵⁴ off and stay in the pieces.
const SMALL_REMAINDER: f64 = power_of_two(-70);

/// The bits of the window of 2/π the exact reduction multiplies by: three words. Their product with the 53 bits of the
/// angle holds the two bits of k mod 4 and 128 bits of the fraction, with 2⁻¹³⁷ left out at most.
const WINDOW_WORDS: usize = 3;

/// The bits of the fraction of x · 2/π the exact reduction keeps: 128, an `i128`; a remainder within 2⁻⁶² of a
/// multiple of π/2 (about the nearest an `f64` comes to one) still keeps 66 of them.
const FRACTION_WINDOW_BITS: i32 = 128;

/// 2/π, rounded: the multiple k of π/2 nearest to x is that of x · 2/π, up to a remainder slightly beyond π/4 where
/// the rounding moves it, which the kernels take as well.
const INVERSE_HALF_PI: f64 = 1.0 / (HALF_PI.0 + HALF_PI.1);

/// The largest remainder the kernels take: π/4, and the 2⁻¹⁰ more by which a multiple of π/2 rounded from x · 2/π may
/// leave it (in fact 2⁻³², the rounding of x · 2/π below 2²⁰). Depends on the reduction.
const KERNEL_RADIUS: f64 = FRAC_PI_4 * (1.0 + 1.0 / 1024.0);

/// The terms of the Taylor series the polynomials of the kernels are economized from: twelve, far beyond the accuracy.
const KERNEL_SERIES_TERMS: usize = 12;

/// (sin r / r − 1) / r² in z = r² over [0, [`KERNEL_RADIUS`]²], economized from the series −1/3! + z/5! − …: six terms,
/// within [`POLYNOMIAL_ACCURACY`] of sin r / r once multiplied by z.
const SINE_SERIES: ([f64; 6], f64) = economized(
    &alternating_inverse_factorials_double::<KERNEL_SERIES_TERMS>(3),
    0.0,
    KERNEL_RADIUS * KERNEL_RADIUS,
);

/// The coefficients of [`SINE_SERIES`], within its accuracy; the kernel reads them as the literal [`SINE`].
pub(super) const SINE_DERIVED: [f64; 6] = {
    assert!(
        SINE_SERIES.1 * KERNEL_RADIUS * KERNEL_RADIUS <= POLYNOMIAL_ACCURACY,
        "the sine kernel's accuracy"
    );
    SINE_SERIES.0
};

/// (cos r − 1 + r²/2) / r⁴ in z = r² over [0, [`KERNEL_RADIUS`]²], economized from the series 1/4! − z/6! + …: six
/// terms, within [`POLYNOMIAL_ACCURACY`] of cos r ≥ 0.7 once multiplied by z².
const COSINE_SERIES: ([f64; 6], f64) = economized(
    &alternating_inverse_factorials_double::<KERNEL_SERIES_TERMS>(4),
    0.0,
    KERNEL_RADIUS * KERNEL_RADIUS,
);

/// The coefficients of [`COSINE_SERIES`], within its accuracy; the kernel reads them as the literal [`COSINE`].
pub(super) const COSINE_DERIVED: [f64; 6] = {
    let z = KERNEL_RADIUS * KERNEL_RADIUS;
    assert!(
        COSINE_SERIES.1 * z * z <= POLYNOMIAL_ACCURACY / 2.0,
        "the cosine kernel's accuracy"
    );
    COSINE_SERIES.0
};

/// A bound of the condition of the polynomial of the sine kernel over its interval ([`super::condition`]): the sum of
/// the magnitudes of its terms over the magnitude of its value, at most this. Checked where the kernel's error bound
/// counts on it ([`SIN_COS_ERROR_ULPS`]).
const SINE_CONDITION: f64 = 1.07;

/// The same for the polynomial of the cosine kernel.
const COSINE_CONDITION: f64 = 1.05;

/// A bound of the error of [`sin`], [`cos`] and [`sin_cos`] (the same values) in units in the last place of the exact
/// value: 3, for every finite argument. Derived from the implementation, in units of u · |y| with u = 2⁻⁵³ and y the
/// exact value, each of which is less than a unit in the last place of y (a unit of a number in [2ᵉ, 2ᵉ⁺¹) is 2u · 2ᵉ):
///
/// - The reduction keeps more than 60 correct bits of the remainder r = hi + lo relative to it, also by the exact
///   reduction (see the module of the reduction); that moves the result by at most 2⁻⁶⁰ |r| |y′| / |y| ≤ 2⁻⁷ / 0.9
///   units (|sin r| ≥ 0.9 |r| and |cos r| ≥ 0.7 on the interval of the kernels). An angle up to π/4 is taken exactly.
/// - The sine kernel hi + (rest + lo (1 − z/2)) with rest = z · hi · P(z), z = hi²: P is within the economized
///   accuracy of the series, so hi z P within [`POLYNOMIAL_ACCURACY`] |hi| of sin hi − hi, below 2⁻⁵⁶ / 0.9 = 0.14
///   units. Its evaluation: [`super::ESTRIN_ROUNDINGS`] times the condition of P ([`SINE_CONDITION`], checked) for P, and the
///   roundings of z, z · hi and the product, below 11u relative to rest; |rest| ≤ |hi|³/6 ≤ 0.115 |y| on the
///   interval, so below 1.27 units. The first-order term of lo replaces cos hi by 1 − z/2 and drops lo²/2: both
///   below |lo| z²/24 + lo², hundredths of a unit (|lo| ≤ u |hi|). The inner sum rounds by at most u (0.115 |y| +
///   |lo|): 0.12 units. The final sum rounds by half a unit in the last place. Together below 1.55 units and half
///   a unit in the last place: 2.05 units in the last place.
/// - The cosine kernel w + (((1 − w) − h) + rest), h = z/2, w = 1 − h, rest = z² C(z) − hi lo: 1 − w and its
///   difference with h are exact (Sterbenz), so the sum carries the rounding of w. The rounding of z = hi² enters
///   through h: at most u z / 2 ≤ 0.31u, below 0.44 units against |y| ≥ 0.7. C is within half the economized
///   accuracy once multiplied by z² (checked at compile time): 0.09 units. Its evaluation with the condition
///   [`COSINE_CONDITION`] and the roundings of z² and the product: below 12u relative to |rest| ≤ z²/24 + |hi lo|,
///   below 0.023 |y|: 0.28 units. The term − hi lo for −lo sin hi: hundredths of a unit. The inner sums: 0.03 units.
///   The final sum: half a unit in the last place. Together below 1.4 units in the last place.
/// - The quadrant chooses and signs a kernel by factors 0 and ±1: exact.
///
/// So at most 2.05 units of the sine kernel and 1.4 of the cosine kernel: 3. The tests against an exact reference
/// measure at most 1.
pub const SIN_COS_ERROR_ULPS: u32 = {
    assert!(
        super::condition(&SINE, KERNEL_RADIUS * KERNEL_RADIUS) <= SINE_CONDITION,
        "the condition of the sine kernel the error bound counts on"
    );
    assert!(
        super::condition(&COSINE, KERNEL_RADIUS * KERNEL_RADIUS) <= COSINE_CONDITION,
        "the condition of the cosine kernel the error bound counts on"
    );
    3
};

/// An angle reduced by π/2: the quadrant k mod 4 and x − k · π/2 as a double-double, |hi| ≤ π/4 (up to rounding).
struct Reduced {
    quadrant: u64,
    hi: f64,
    lo: f64,
}

/// The reduction of a finite `x` beyond π/4 (see the module); the callers take a smaller angle as it is.
#[inline(always)]
fn reduce(x: f64) -> Reduced {
    if x.abs() < MEDIUM_ANGLE {
        let (k, quadrant) = round_to_integer(x * INVERSE_HALF_PI);
        let [p1, p2, p3, p4] = HALF_PI_PIECES;
        // The quick reduction by two pieces, the second rounded: x − k · p1 is exact, both lying within a factor 2 of
        // each other (Sterbenz), and the subtraction of k · tail carries its rounding (|t| ≥ |w|).
        let t = x - k * p1;
        let w = k * HALF_PI_TAIL;
        let hi = t - w;
        if hi.abs() >= QUICK_REMAINDER {
            return Reduced {
                quadrant: (quadrant & 3) as u64,
                hi,
                lo: (t - hi) - w,
            };
        }
        // k · p2 and k · p3 are exact as well; the further pieces are subtracted with their roundings carried.
        let (y, e) = two_sum(t, -(k * p2));
        let (y, e2) = two_sum(y, -(k * p3));
        let (hi, lo) = fast_two_sum(y, (e + e2) - k * p4);
        if hi.abs() > SMALL_REMAINDER {
            return Reduced {
                quadrant: (quadrant & 3) as u64,
                hi,
                lo,
            };
        }
    }
    reduce_exactly(x)
}

/// 64 bits of 2/π from bit `start` on (bit j has the weight 2⁻ʲ, j ≥ 1), the first in the highest place; bits before
/// the binary point (j ≤ 0) and beyond the table are zero.
#[inline]
fn two_over_pi_bits(start: i64) -> u64 {
    let word = |k: i64| -> u64 {
        if k < 0 {
            0
        } else {
            TWO_OVER_PI.get(k as usize).copied().unwrap_or(0)
        }
    };
    if start >= 1 {
        let (k, offset) = ((start - 1) / 64, ((start - 1) % 64) as u32);
        let high = word(k).checked_shl(offset).unwrap_or(0);
        let low = if offset == 0 { 0 } else { word(k + 1) >> (64 - offset) };
        high | low
    } else {
        // The bits from 1 on, moved down by the places before the binary point.
        two_over_pi_bits(1).checked_shr((1 - start) as u32).unwrap_or(0)
    }
}

/// The reduction of a finite `x`, |x| > π/4, by the exact product with the bits of 2/π (Payne and Hanek).
///
/// |x| = m · 2^e with m an integer of 53 bits. Bits of 2/π before bit e − 1 contribute multiples of 4 to x · 2/π, which
/// change neither the quadrant nor the remainder; the window of [`WINDOW_WORDS`] words from bit e − 1 on gives x · 2/π
/// mod 4 = m · W · 2⁻¹⁹⁰ mod 4, with W the window as an integer of 192 bits: the quadrant in bits 190 and 191 of the
/// product, the fraction below them.
///
/// `#[inline]` although rare: a function the caller only sees declared is an effect to the optimizer, and with it every
/// function that may call it (see the module of the functions).
#[cold]
#[inline]
fn reduce_exactly(x: f64) -> Reduced {
    let bits = x.abs().to_bits();
    let m = (bits & FRACTION_MASK) | (1 << FRACTION_BITS);
    let e = ((bits >> FRACTION_BITS) & EXPONENT_MASK) as i64 - EXPONENT_BIAS as i64 - FRACTION_BITS as i64;
    let start = e - 1;
    let window: [u128; WINDOW_WORDS] = std::array::from_fn(|i| two_over_pi_bits(start + 64 * i as i64) as u128);
    let m = m as u128;
    // m · W in four words, the lowest first.
    let p2 = m * window[2];
    let t1 = m * window[1] + (p2 >> 64);
    let t0 = m * window[0] + (t1 >> 64);
    let (r1, r0) = (t1 as u64, p2 as u64);
    let r2 = t0 as u64;
    let quadrant = (r2 >> 62) & 3;
    // The 128 bits of the fraction below bit 190: bits 189 … 62 of the product.
    let fraction = (((r2 & ((1 << 62) - 1)) as u128) << 66) | ((r1 as u128) << 2) | ((r0 >> 62) as u128);
    // A fraction of a half or more belongs to the next quadrant, as a negative remainder.
    let quadrant = (quadrant + (fraction >> 127) as u64) & 3;
    let signed = fraction as i128;
    let hi = signed as f64;
    let lo = signed.wrapping_sub(hi as i128) as f64;
    let unit = power_of_two(-FRACTION_WINDOW_BITS);
    let (hi, lo) = (hi * unit, lo * unit);
    // The fraction times π/2.
    let (p, pe) = two_product(hi, HALF_PI.0);
    let (hi, lo) = fast_two_sum(p, pe + (hi * HALF_PI.1 + lo * HALF_PI.0));
    if x < 0.0 {
        Reduced {
            quadrant: (4 - quadrant) & 3,
            hi: -hi,
            lo: -lo,
        }
    } else {
        Reduced { quadrant, hi, lo }
    }
}

/// sin(hi + lo) for |hi| ≤ π/4: hi + hi³ · S(hi²), with the first-order term of lo where `CARRY`; without it for an
/// angle that needed no reduction, so that the compiler drops the terms of lo (a product with 0 it may not drop itself).
#[inline(always)]
fn sine_kernel<const CARRY: bool>(hi: f64, lo: f64) -> f64 {
    let z = hi * hi;
    let rest = z * hi * polynomial(z, &SINE);
    if CARRY {
        hi + (rest + lo * (1.0 - 0.5 * z))
    } else {
        hi + rest
    }
}

/// cos(hi + lo) for |hi| ≤ π/4: 1 − hi²/2 + hi⁴ · C(hi²), the rounding of 1 − hi²/2 carried exactly (both 1 − w and the
/// difference with hi²/2 are exact, the numbers lying within a factor 2), with the first-order term of lo where `CARRY`.
#[inline(always)]
fn cosine_kernel<const CARRY: bool>(hi: f64, lo: f64) -> f64 {
    let z = hi * hi;
    let half = 0.5 * z;
    let w = 1.0 - half;
    let rest = z * z * polynomial(z, &COSINE);
    let rest = if CARRY { rest - hi * lo } else { rest };
    w + (((1.0 - w) - half) + rest)
}

/// sin x for |x| ≤ π/4, with the sign of x: sin x has it there, so that the sign of zero survives (x + 0 rounds −0 to
/// +0) without a branch for tiny angles, whose sine the kernel gives as x anyway (x³/6 below half a unit of x).
#[inline(always)]
fn small_sine(x: f64) -> f64 {
    sine_kernel::<false>(x, 0.0).copysign(x)
}

/// The factors of the sine s and the cosine c of the remainder per quadrant: sin x = s · f₀ + c · f₁ and cos x = s · f₂
/// + c · f₃, each factor 0 or ±1, so that the products and sums are exact and no branch depends on the quadrant.
const QUADRANT_FACTORS: [[f64; 4]; 4] = [
    [1.0, 0.0, 0.0, 1.0],
    [0.0, 1.0, -1.0, 0.0],
    [-1.0, 0.0, 0.0, -1.0],
    [0.0, -1.0, 1.0, 0.0],
];

/// sin x for a finite x beyond π/4 from its reduction: the kernel the parity of the quadrant chooses, signed by its
/// second bit.
#[inline(always)]
fn sine_beyond(x: f64) -> f64 {
    let Reduced { quadrant, hi, lo } = reduce(x);
    let value = if quadrant % 2 == 0 {
        sine_kernel::<true>(hi, lo)
    } else {
        cosine_kernel::<true>(hi, lo)
    };
    if quadrant >= 2 { -value } else { value }
}

/// Sine of an angle in radians. NaN for ±∞ and NaN.
///
/// # Cost
/// Up to π/4 one polynomial of degree 5 in x²; beyond, a reduction in pieces first, and for an angle beyond 2²⁰ the
/// exact reduction, a few products of 128 bits.
#[inline]
pub fn sin(x: f64) -> f64 {
    if x.abs() <= FRAC_PI_4 {
        return small_sine(x);
    }
    if !x.is_finite() {
        return f64::NAN;
    }
    sine_beyond(x)
}

/// Cosine of an angle in radians. NaN for ±∞ and NaN.
///
/// # Cost
/// As [`sin`].
#[inline]
pub fn cos(x: f64) -> f64 {
    if x.abs() <= FRAC_PI_4 {
        return cosine_kernel::<false>(x, 0.0);
    }
    if !x.is_finite() {
        return f64::NAN;
    }
    // cos x = sin(x + π/2): the quadrant one further.
    let Reduced { quadrant, hi, lo } = reduce(x);
    let value = if quadrant % 2 == 0 {
        cosine_kernel::<true>(hi, lo)
    } else {
        sine_kernel::<true>(hi, lo)
    };
    if (quadrant + 1) % 4 >= 2 { -value } else { value }
}

/// sin x / x, and 1 at x = 0, where it is continuous: e.g. the chord of an arc of radius r that turns by x is
/// r · x · sinc(x / 2), which stays finite as the radius grows without bound and the angle shrinks. NaN for ±∞ and NaN.
///
/// # Cost
/// As [`sin`], and a division.
#[inline]
pub fn sinc(x: f64) -> f64 {
    // Only the exact zero divides by zero; near it the sine is x to the last bits and the quotient 1.
    if x == 0.0 { 1.0 } else { sin(x) / x }
}

/// Sine and cosine of an angle in radians, in one reduction; the same values as [`sin`] and [`cos`].
///
/// # Cost
/// As [`sin`], both polynomials.
#[inline]
pub fn sin_cos(x: f64) -> (f64, f64) {
    if x.abs() <= FRAC_PI_4 {
        return (small_sine(x), cosine_kernel::<false>(x, 0.0));
    }
    if !x.is_finite() {
        return (f64::NAN, f64::NAN);
    }
    let Reduced { quadrant, hi, lo } = reduce(x);
    let (s, c) = (sine_kernel::<true>(hi, lo), cosine_kernel::<true>(hi, lo));
    let f = QUADRANT_FACTORS[(quadrant & 3) as usize];
    (s * f[0] + c * f[1], s * f[2] + c * f[3])
}

/// The k-th derivatives of cosine and sine at `x`: (cos⁽ᵏ⁾ x, sin⁽ᵏ⁾ x), repeating every four orders: (cos, sin),
/// (−sin, cos), (−cos, −sin), (sin, −cos). E.g. the derivatives of a point on a circle or an ellipse by its angle.
/// Inlined where the compiler finds it worth, so that the derivatives of several orders at one angle call [`sin_cos`]
/// with the same argument, which it then merges into one call.
#[inline]
pub fn cos_sin_derivative(x: f64, k: usize) -> (f64, f64) {
    cos_sin_derivative_of(sin_cos(x), k)
}

/// The k-th derivatives of cosine and sine at an angle whose sine and cosine are `(s, c)` ([`sin_cos`]): what
/// [`cos_sin_derivative`] gives at that angle, for a caller that asks several orders at one angle and takes the sine
/// and the cosine once. Over every arithmetic of [`JetScalar`], the signs changed exactly (`scaled(-1.0)`): over
/// ranges of the sine and the cosine over an interval of angles ranges of their derivatives over it; and for any pair
/// that repeats as the cosine and the sine do, as a value and its derivative turned by a quarter turn
/// (r⁽ᵏ⁾ = r(t + kπ/2), with r in the place of the cosine and −r′ in that of the sine). The one place of these signs.
///
/// # Cost
/// O(1), no evaluation of a sine.
///
/// # Examples
/// ```
/// use pm_numerics::{Range, cos_sin_derivative_of};
///
/// assert_eq!(cos_sin_derivative_of((0.5, 0.8), 1), (-0.5, 0.8));
/// let (c, s) = cos_sin_derivative_of((Range::new(0.1, 0.2), Range::new(0.9, 1.0)), 2);
/// assert_eq!((c, s), (Range::new(-1.0, -0.9), Range::new(-0.2, -0.1)));
/// ```
#[inline]
pub fn cos_sin_derivative_of<T: JetScalar>((s, c): (T, T), k: usize) -> (T, T) {
    let minus = |x: T| x.scaled(-1.0);
    match k % QUARTER_TURNS {
        0 => (c, s),
        1 => (minus(s), c),
        2 => (minus(c), minus(s)),
        _ => (s, minus(c)),
    }
}

/// The orders after which the derivatives of the cosine and the sine repeat: four quarter turns. Follows from the
/// mathematics.
const QUARTER_TURNS: usize = 4;

/// Tangent of an angle in radians: the quotient of the sine and the cosine of one reduction. NaN for ±∞ and NaN.
///
/// # Cost
/// As [`sin_cos`], and a division.
#[inline]
pub fn tan(x: f64) -> f64 {
    if x.abs() <= FRAC_PI_4 {
        return small_sine(x) / cosine_kernel::<false>(x, 0.0);
    }
    if !x.is_finite() {
        return f64::NAN;
    }
    let Reduced { quadrant, hi, lo } = reduce(x);
    let (s, c) = (sine_kernel::<true>(hi, lo), cosine_kernel::<true>(hi, lo));
    if quadrant % 2 == 0 { s / c } else { -c / s }
}

/// The degrees of a full turn: the definition of the degree.
const DEGREES_PER_TURN: f64 = 360.0;

/// The degrees of a quarter turn, the step by which an angle in degrees is reduced: a quarter of [`DEGREES_PER_TURN`].
const DEGREES_PER_QUARTER: f64 = 90.0;

/// The radians of one degree, π / 180.
const RADIANS_PER_DEGREE: f64 = std::f64::consts::PI / 180.0;

/// An angle in degrees reduced exactly: its whole quarter turns k mod 4 and the rest within half a quarter turn of
/// them, in radians. The remainder modulo a full turn is exact, and so is the subtraction of the nearest multiple of
/// a quarter turn from it (the two lie within a factor of two of each other); only the conversion of the rest to
/// radians rounds. A whole number of quarter turns leaves exactly 0. NaN for ±∞ and NaN, with the quadrant 0.
#[inline]
fn reduce_degrees(degrees: f64) -> (usize, f64) {
    let turn = degrees % DEGREES_PER_TURN;
    let quarters = (turn / DEGREES_PER_QUARTER).round();
    let rest = turn - quarters * DEGREES_PER_QUARTER;
    // `quarters` is a whole number from −4 to 4 for a finite angle; NaN casts to 0.
    let quadrant = (quarters as i64).rem_euclid(QUARTER_TURNS as i64) as usize;
    (quadrant, rest * RADIANS_PER_DEGREE)
}

/// Sine and cosine of an angle in degrees, reduced in degrees exactly before it is converted to radians: whole quarter
/// turns give exactly 0 and ±1, e.g. sin 180° = 0 and cos 90° = 0, which the conversion of the whole angle to radians
/// misses by its rounding (cos(π/2) ≈ 6 · 10⁻¹⁷). Elsewhere the values of [`sin_cos`] of the reduced angle, within
/// [`SIN_COS_ERROR_ULPS`] and the rounding of the conversion. NaN for ±∞ and NaN.
///
/// # Parameters
/// - `degrees`: the angle, in degrees, of any size.
///
/// # Returns
/// (sin, cos) of the angle.
///
/// # Cost
/// A remainder, a rounding and the polynomials of [`sin_cos`] within a quarter turn.
///
/// # Examples
/// ```
/// use pm_numerics::sin_cos_degrees;
///
/// // A whole number of quarter turns is exact, of any size and sign.
/// assert_eq!(sin_cos_degrees(90.0), (1.0, 0.0));
/// assert_eq!(sin_cos_degrees(-540.0).1, -1.0);
/// let (s, _) = sin_cos_degrees(30.0);
/// assert!((s - 0.5).abs() < 1e-15);
/// ```
#[inline]
pub fn sin_cos_degrees(degrees: f64) -> (f64, f64) {
    let (quadrant, rest) = reduce_degrees(degrees);
    let (s, c) = sin_cos(rest);
    // sin(r + k · 90°) and cos(r + k · 90°) by k mod 4.
    match quadrant {
        0 => (s, c),
        1 => (c, -s),
        2 => (-s, -c),
        _ => (-c, s),
    }
}

/// Tangent of an angle in degrees, reduced as [`sin_cos_degrees`] reduces it: exactly 0 at a whole number of half
/// turns, and none at an odd number of quarter turns, where the tangent has no value. NaN for ±∞ and NaN.
///
/// # Parameters
/// - `degrees`: the angle, in degrees, of any size.
///
/// # Returns
/// The tangent; none exactly at an odd number of quarter turns (90°, 270°, −90°, …).
///
/// # Cost
/// As [`sin_cos_degrees`], and a division.
///
/// # Examples
/// ```
/// use pm_numerics::tan_degrees;
///
/// assert_eq!(tan_degrees(180.0), Some(-0.0));
/// assert_eq!(tan_degrees(90.0), None);
/// assert_eq!(tan_degrees(-270.0), None);
/// assert!((tan_degrees(45.0).expect("off a quarter turn") - 1.0).abs() < 1e-15);
/// ```
#[inline]
pub fn tan_degrees(degrees: f64) -> Option<f64> {
    let (quadrant, rest) = reduce_degrees(degrees);
    let (s, c) = sin_cos(rest);
    if quadrant % 2 == 0 {
        Some(s / c)
    } else if rest == 0.0 {
        // The reduction is exact, so an odd number of whole quarter turns leaves exactly 0.
        None
    } else {
        Some(-c / s)
    }
}
