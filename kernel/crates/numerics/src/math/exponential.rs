//! Exponentials and logarithms, from tables derived at compile time ([`super::constants`]), read as literals
//! ([`super::tables`]).
//!
//! e^x = 2^m · 2^(j/128) · e^r with m · 128 + j the multiple k of ln 2 / 128 nearest x and r = x − k · ln 2 / 128
//! (|r| ≤ ln 2 / 256) as a double-double, from ln 2 in pieces whose multiples are exact; e^r − 1 from its Taylor series
//! of degree 6. ln x = e · ln 2 + ln cᵢ + ln(1 + z) for x = 2^e · m, m in [1, 2), cᵢ the middle of the 128th of [1, 2)
//! that holds m, and z = (m − cᵢ) · (1/cᵢ) with the difference exact (|z| ≤ 2⁻⁸); ln(1 + z) from its Taylor series of
//! degree 7. Near 1, where the rounding of z would reach a small result, the Taylor series of ln(1 + f) at f = x − 1
//! directly, up to degree 13. `pow` multiplies the logarithm as a double-double by the exponent and takes e^ of the
//! product; an integer exponent up to [`INTEGER_POWER_LIMIT`] multiplies out exactly instead.

use super::constants::{EXP_TABLE_BITS, EXP_TABLE_SIZE, LOG_TABLE_BITS, LOG_TABLE_SIZE, LogBase};
use super::economize::economized;
use super::tables::{
    BINARY, DECIMAL, EXPONENTIAL, INVERSE_LN_2, LN_2_DOUBLE, LN_2_PIECES, LOG_MIDDLES, LOGARITHM, LOGARITHM_NEAR_ONE,
    NATURAL, TWO_TO_FRACTIONS,
};
use super::{
    EXPONENT_BIAS, EXPONENT_MASK, FRACTION_BITS, FRACTION_MASK, POLYNOMIAL_ACCURACY, add_double, exponent_of,
    mul_double, polynomial, round_to_integer, scale,
};
use crate::exact::{fast_two_sum, two_product, two_sum};

/// Beyond this magnitude of the exponent e^x and 2^x are ∞ or 0: e^1100 > 2¹⁵⁸⁶ overflows and e^−1100 lies below half
/// the smallest subnormal, 2⁻¹⁰⁷⁵. Below it the multiple k of ln 2 / 128 stays within 2¹⁸, which the pieces of ln 2 of
/// 32 bits multiply exactly. Depends on the format of `f64`.
const EXPONENT_LIMIT: f64 = 1100.0;

/// The largest remainder of the reduction of the exponential: ln 2 / 256, and the 1 % more by which the rounded multiple
/// may leave it. Depends on [`EXP_TABLE_BITS`].
const EXP_RADIUS: f64 = LN_2_DOUBLE.0 / (2 * EXP_TABLE_SIZE) as f64 * 1.01;

/// The Taylor coefficients of (e^r − 1 − r) / r², 1/2!, 1/3!, …, as double-doubles, ten of them, far beyond the
/// accuracy.
const EXPONENTIAL_TAYLOR: [(f64, f64); 10] = {
    let mut out = [(0.0, 0.0); 10];
    let mut inverse = (1.0, 0.0);
    let mut k = 0;
    while k < 10 {
        inverse = super::divide_double(inverse, (k + 2) as f64);
        out[k] = inverse;
        k += 1;
    }
    out
};

/// (e^r − 1 − r) / r² over [−[`EXP_RADIUS`], [`EXP_RADIUS`]], economized to four terms, within
/// [`POLYNOMIAL_ACCURACY`] of e^r ≥ 1/2 once multiplied by r².
pub(super) const EXPONENTIAL_DERIVED: [f64; 4] = {
    let (c, bound) = economized::<10, 4>(&EXPONENTIAL_TAYLOR, -EXP_RADIUS, EXP_RADIUS);
    assert!(
        bound * EXP_RADIUS * EXP_RADIUS <= POLYNOMIAL_ACCURACY / 2.0,
        "the exponential's accuracy"
    );
    c
};

/// The Taylor coefficients of (ln(1 + z) − z + z²/2) / z³ in z: 1/3, −1/4, 1/5, …
const fn logarithm_coefficients<const N: usize>() -> [f64; N] {
    let mut out = [0.0; N];
    let mut k = 0;
    while k < N {
        let n = (k + 3) as f64;
        out[k] = if k % 2 == 0 { 1.0 / n } else { -1.0 / n };
        k += 1;
    }
    out
}

/// The coefficients of the logarithm after the reduction by the table, up to z⁷: the next term is below 2⁻⁶⁴ for |z| ≤
/// 2⁻⁸.
pub(super) const LOGARITHM_DERIVED: [f64; 5] = logarithm_coefficients();

/// The radius of the series of the logarithm near 1: 2⁻⁵ (see [`NEAR_ONE_INTERVALS`]).
const NEAR_ONE_RADIUS: f64 = 1.0 / 32.0;

/// The coefficients of the logarithm near 1: the series 1/3 − f/4 + … to f¹⁵, economized over [−2⁻⁵, 2⁻⁵] to eight
/// terms, within [`POLYNOMIAL_ACCURACY`] of ln(1 + f) once multiplied by f³.
pub(super) const LOGARITHM_NEAR_ONE_DERIVED: [f64; 8] = {
    let series: [f64; 16] = logarithm_coefficients();
    let mut doubles = [(0.0, 0.0); 16];
    let mut k = 0;
    while k < 16 {
        doubles[k] = (series[k], 0.0);
        k += 1;
    }
    let (c, bound) = economized::<16, 8>(&doubles, -NEAR_ONE_RADIUS, NEAR_ONE_RADIUS);
    // ln(1 + f) ≥ 0.98 |f| here.
    assert!(
        bound * NEAR_ONE_RADIUS * NEAR_ONE_RADIUS <= POLYNOMIAL_ACCURACY * 0.98,
        "the logarithm near 1"
    );
    c
};

/// The intervals of the table at each end of [1, 2) that the logarithm leaves to the series near 1: 4 of 128, so that
/// it takes |x − 1| < 2⁻⁵, and every result of the table is above ln(1 + 2⁻⁵) > 2⁻⁶, against which the rounding of z
/// (2⁻⁶⁰ at most) stays a quarter of a unit in the last place. Depends on [`LOG_TABLE_BITS`].
const NEAR_ONE_INTERVALS: usize = 4;

/// The steps of ln 2 per entry of the table of the exponential, in the pieces of [`LN_2_PIECES`]: exact divisions by a
/// power of two.
const LN_2_STEP_PIECES: [f64; 2] = [
    LN_2_PIECES[0] / EXP_TABLE_SIZE as f64,
    LN_2_PIECES[1] / EXP_TABLE_SIZE as f64,
];

/// 128 / ln 2, rounded: the step k nearest x is that of x · 128 / ln 2, up to a remainder slightly beyond ln 2 / 256
/// where the rounding moves it, which the polynomial takes as well.
const STEPS_PER_UNIT: f64 = (INVERSE_LN_2.0 + INVERSE_LN_2.1) * EXP_TABLE_SIZE as f64;

/// e^(r + r_lo) · 2^(k/128) for |r| ≤ ln 2 / 256 (up to rounding): the entry of the table times 1 + q, q = e^r − 1 with
/// r_lo in its first order, the leading part added last.
#[inline(always)]
fn exp_from_table(r: f64, r_lo: f64, k: i32) -> f64 {
    let q = r + (r_lo + r * r * polynomial(r, &EXPONENTIAL));
    let (hi, lo) = TWO_TO_FRACTIONS[(k & (EXP_TABLE_SIZE as i32 - 1)) as usize];
    scale(hi + (lo + hi * q), k >> EXP_TABLE_BITS)
}

/// e^(hi + lo) for a double-double whose hi lies within [`EXPONENT_LIMIT`].
#[inline(always)]
fn exp_double(hi: f64, lo: f64) -> f64 {
    let (k, steps) = round_to_integer(hi * STEPS_PER_UNIT);
    let [l1, l2] = LN_2_STEP_PIECES;
    // k · l1 is exact, and so is hi − k · l1, the two lying within a factor 2 of each other (Sterbenz).
    let t = hi - k * l1;
    let (y, e) = two_sum(t, -(k * l2));
    let (r, r_lo) = fast_two_sum(y, e + lo);
    exp_from_table(r, r_lo, steps)
}

/// e to the power x.
///
/// # Cost
/// A reduction, a polynomial of degree 4 and a lookup.
#[inline]
pub fn exp(x: f64) -> f64 {
    if x.is_nan() {
        return x;
    }
    if x > EXPONENT_LIMIT {
        return f64::INFINITY;
    }
    if x < -EXPONENT_LIMIT {
        return 0.0;
    }
    exp_double(x, 0.0)
}

/// 2 to the power x; exact for an integer x whose power is an `f64`.
///
/// # Cost
/// As [`exp`].
#[inline]
pub fn exp2(x: f64) -> f64 {
    if x.is_nan() {
        return x;
    }
    if x > EXPONENT_LIMIT {
        return f64::INFINITY;
    }
    if x < -EXPONENT_LIMIT {
        return 0.0;
    }
    let steps = EXP_TABLE_SIZE as f64;
    let (k, step) = round_to_integer(x * steps);
    // x − k/128 is exact (|x − k/128| ≤ 1/256, within a factor 2 of x unless k = 0).
    let f = x - k / steps;
    // f · ln 2 rounds by 2⁻⁶¹ at most, against a result of at least 1/2 before the scaling.
    exp_from_table(f * LN_2_DOUBLE.0, f * LN_2_DOUBLE.1, step)
}

/// ln(1 + f) for |f| ≤ 2⁻⁵ as a double-double: f − f²/2 exact as double-doubles, f³ P(f) rounded.
#[inline(always)]
fn ln_near_one(f: f64) -> (f64, f64) {
    let (square, square_lo) = two_product(f, f);
    let (half, half_lo) = (0.5 * square, 0.5 * square_lo);
    let (h, e) = two_sum(f, -half);
    fast_two_sum(h, (e - half_lo) + f * square * polynomial(f, &LOGARITHM_NEAR_ONE))
}

/// The logarithm to `base` of a positive normal x as a double-double, not normalized (see the module).
///
/// x = 2^e · m, m in [1, 2), cᵢ the middle of the 128th of [1, 2) that holds m: log_B x = e · log_B 2 + log_B cᵢ +
/// log_B(1 + z), z = (m − cᵢ) / cᵢ. The high parts of e · log_B 2 and log_B cᵢ add exactly ([`LogBase`]), and z with
/// the factor 1/ln B onto them by one exact sum, the larger first: everything else is small against the result and
/// rounds far below its unit.
#[inline(always)]
fn log_double(x: f64, base: &LogBase) -> (f64, f64) {
    let bits = x.to_bits();
    if bits.wrapping_sub(NEAR_ONE_BITS.0) < NEAR_ONE_BITS.1 {
        // x in [1 − 2⁻⁶, 1 + 2⁻⁵): x − 1 is exact (Sterbenz).
        let near = ln_near_one(x - 1.0);
        return if base.natural {
            near
        } else {
            mul_double(near, base.factor)
        };
    }
    let e = ((bits >> FRACTION_BITS) & EXPONENT_MASK) as i32 - EXPONENT_BIAS;
    let i = ((bits >> (FRACTION_BITS - LOG_TABLE_BITS)) & ((1 << LOG_TABLE_BITS) - 1)) as usize;
    let m = f64::from_bits((bits & FRACTION_MASK) | ((EXPONENT_BIAS as u64) << FRACTION_BITS));
    let (middle, reciprocal) = LOG_MIDDLES[i];
    let (high, low) = base.table[i];
    // m − cᵢ is exact, m lying within 2⁻⁸ of cᵢ; z ≈ m / cᵢ − 1 within 2⁻⁶⁰.
    let z = (m - middle) * reciprocal;
    let e = e as f64;
    let t = e * base.two[0] + high;
    let zf = if base.natural { z } else { z * base.factor.0 };
    // |t| exceeds |zf|: away from 1 the table's logarithm is at least that of 1 + 2⁻⁵, and z at most 2⁻⁸ (fast two-sum).
    let hi = t + zf;
    let lo = (t - hi) + zf;
    let series = z * z * (-0.5 + z * polynomial(z, &LOGARITHM));
    let series = if base.natural { series } else { series * base.factor.0 };
    let z_lo = if base.natural { 0.0 } else { z * base.factor.1 };
    (hi, lo + ((series + z_lo) + (low + e * base.two[1])))
}

/// The positive normal numbers as a range of their bits: from that of the smallest on, as many as below ∞. One
/// unsigned comparison of the bits less the first tells them from every other argument of a logarithm.
const NORMAL_BITS: (u64, u64) = (0x0010_0000_0000_0000, 0x7FE0_0000_0000_0000);

/// The arguments the logarithm takes from the series near 1, [1 − 2⁻⁶, 1 + 2⁻⁵), as a range of their bits: the four
/// intervals of the table at each side of 1 ([`NEAR_ONE_INTERVALS`] at 2⁻⁷ above 1 and at 2⁻⁸ below).
const NEAR_ONE_BITS: (u64, u64) = {
    let below = 1.0 - NEAR_ONE_INTERVALS as f64 / (2 * LOG_TABLE_SIZE) as f64;
    let above = 1.0 + NEAR_ONE_INTERVALS as f64 / LOG_TABLE_SIZE as f64;
    (below.to_bits(), above.to_bits() - below.to_bits())
};

/// The logarithm to `base` of a finite positive x as a double-double: of a subnormal one that of x · 2²⁰⁰ less 200 ·
/// log_B 2.
#[inline(always)]
fn log_double_of_positive(x: f64, base: &LogBase) -> (f64, f64) {
    if x.to_bits() < NORMAL_BITS.0 {
        let (hi, lo) = log_double(x * super::RESCALE, base);
        let shift = -(super::RESCALE_EXPONENT as f64);
        return add_double(fast_two_sum(hi, lo), (shift * base.two[0], shift * base.two[1]));
    }
    log_double(x, base)
}

/// The logarithm to `base` of any x: NaN below 0 and for NaN, −∞ at ±0, ∞ at ∞, and otherwise rounded from
/// [`log_double`]; the positive normal numbers, the usual arguments, tested first by one comparison.
#[inline(always)]
fn logarithm(x: f64, base: &LogBase) -> f64 {
    if x.to_bits().wrapping_sub(NORMAL_BITS.0) >= NORMAL_BITS.1 {
        if x.is_nan() || x < 0.0 {
            return f64::NAN;
        } else if x == 0.0 {
            return f64::NEG_INFINITY;
        } else if x.is_infinite() {
            return f64::INFINITY;
        }
        let (hi, lo) = log_double_of_positive(x, base);
        return hi + lo;
    }
    let (hi, lo) = log_double(x, base);
    hi + lo
}

/// Natural logarithm. NaN for negative arguments, −∞ at 0.
///
/// # Cost
/// A lookup, a polynomial of degree 6 and a few additions.
#[inline]
pub fn ln(x: f64) -> f64 {
    logarithm(x, &NATURAL)
}

/// Logarithm to base 2; exact for a power of two.
///
/// # Cost
/// As [`ln`], and three products by 1/ln 2.
#[inline]
pub fn log2(x: f64) -> f64 {
    logarithm(x, &BINARY)
}

/// Logarithm to base 10.
///
/// # Cost
/// As [`log2`].
#[inline]
pub fn log10(x: f64) -> f64 {
    logarithm(x, &DECIMAL)
}

/// Below this magnitude the inverse hyperbolic sine is its argument: asinh x = x − x³/6 + …, and x³/6 lies below half
/// a unit in the last place of x where x² < 2⁻⁵², so from 2⁻²⁶ down. Depends on the precision of `f64`.
const ASINH_LINEAR: f64 = 1.0 / (1u64 << 26) as f64;

/// From this magnitude on √(x² + 1) is |x| within its rounding (x² > 2⁵⁶), and asinh x = ln(2|x|) = ln|x| + ln 2, taken
/// so before x² overflows. Depends on the precision of `f64`.
const ASINH_LOGARITHMIC: f64 = (1u64 << 28) as f64;

/// The largest z the inverse hyperbolic sine takes as ln(1 + z) from the series of the logarithm near 1 itself
/// ([`ln_near_one`]), without rounding 1 + z: the bound of that series. Depends on it.
const ASINH_NEAR_ONE: f64 = 1.0 / 32.0;

/// Inverse hyperbolic sine, odd: asinh x = ln(|x| + √(x² + 1)) with the sign of x; NaN for NaN, ±∞ at ±∞.
///
/// With a = |x|: a itself below [`ASINH_LINEAR`]; ln a + ln 2 from [`ASINH_LOGARITHMIC`] on; between, ln(1 + z) with
/// z = a + a² / (1 + √(1 + a²)), the same number written without the difference that cancels for a small a: from the
/// series of the logarithm near 1 up to [`ASINH_NEAR_ONE`], beyond as ln(u) · z / (u − 1) with u = 1 + z rounded, which
/// takes the rounding of u back. Measured against the math library of the platform within two units in the last place.
///
/// # Cost
/// A square root, a division and a logarithm.
///
/// # Examples
/// ```
/// use pm_numerics::asinh;
///
/// // asinh(sinh 1) = 1, sinh 1 = (e − 1/e) / 2.
/// let sinh_one = (std::f64::consts::E - 1.0 / std::f64::consts::E) / 2.0;
/// assert!((asinh(sinh_one) - 1.0).abs() < 4.0 * f64::EPSILON);
/// assert_eq!(asinh(-0.0).to_bits(), (-0.0f64).to_bits());
/// ```
#[inline]
pub fn asinh(x: f64) -> f64 {
    let a = x.abs();
    if a.is_nan() || a.is_infinite() {
        return x;
    }
    if a < ASINH_LINEAR {
        return x;
    }
    if a >= ASINH_LOGARITHMIC {
        return (ln(a) + LN_2_DOUBLE.0).copysign(x);
    }
    let z = a + a * a / (1.0 + super::sqrt(1.0 + a * a));
    let r = if z <= ASINH_NEAR_ONE {
        let (hi, lo) = ln_near_one(z);
        hi + lo
    } else {
        let u = 1.0 + z;
        ln(u) * (z / (u - 1.0))
    };
    r.copysign(x)
}

/// The largest integer exponent `pow` multiplies out instead of taking the exponential of the logarithm: 64, six
/// squarings, which keep the double-double of a power of 10 up to 10²² exact. Depends on nothing else.
const INTEGER_POWER_LIMIT: f64 = 64.0;

/// The bits of [`INTEGER_POWER_LIMIT`]: the squarings of the base.
const INTEGER_POWER_BITS: u32 = 7;

/// The largest magnitude of the binary exponent of a base `pow` multiplies out: 14, so that its 64th power lies within
/// 2^±960, where the exact products of double-doubles neither overflow nor underflow. Depends on
/// [`INTEGER_POWER_LIMIT`].
const INTEGER_POWER_EXPONENT: i32 = 14;

/// `a`^`n` for a positive normal `a` with |exponent| ≤ [`INTEGER_POWER_EXPONENT`] and 1 ≤ n ≤
/// [`INTEGER_POWER_LIMIT`], as a double-double by binary powering: exact while the power has at most 106 bits.
#[inline]
fn integer_power(a: f64, n: u32) -> (f64, f64) {
    let (mut power, mut base, mut n) = ((1.0, 0.0), (a, 0.0), n);
    for _ in 0..INTEGER_POWER_BITS {
        if n & 1 == 1 {
            power = mul_double(power, base);
        }
        base = mul_double(base, base);
        n >>= 1;
    }
    power
}

/// `x` to the power `y`, with the special cases of IEEE 754: 1 for y = ±0 or x = 1 (also NaN for the other); ±0 and ±∞
/// for x = ±0 and x = ±∞ by the signs and the parity of an odd integer y; 1 for x = −1 and y = ±∞; NaN for a negative
/// x and a y that is not an integer. An integer y up to 64 in magnitude multiplies out, exact where the result
/// is, e.g. 10³ = 1000.
///
/// # Cost
/// As [`ln`] and [`exp`], a few exact products more.
#[inline]
pub fn pow(x: f64, y: f64) -> f64 {
    if y == 0.0 || x == 1.0 {
        return 1.0;
    }
    if x.is_nan() || y.is_nan() {
        return x + y;
    }
    let integer = y == y.trunc();
    // An f64 of 2⁵³ or more is even.
    let odd = integer && y.abs() < 2.0 * (1u64 << FRACTION_BITS) as f64 && (y as i64) % 2 != 0;
    let ax = x.abs();
    if y.is_infinite() {
        return if ax == 1.0 {
            1.0
        } else if (ax < 1.0) == (y > 0.0) {
            0.0
        } else {
            f64::INFINITY
        };
    }
    let negative = x.is_sign_negative() && odd;
    let signed = |v: f64| if negative { -v } else { v };
    if ax == 0.0 {
        return signed(if y < 0.0 { f64::INFINITY } else { 0.0 });
    }
    if ax.is_infinite() {
        return signed(if y < 0.0 { 0.0 } else { f64::INFINITY });
    }
    if x < 0.0 && !integer {
        return f64::NAN;
    }
    if integer && y.abs() <= INTEGER_POWER_LIMIT && ax >= f64::MIN_POSITIVE {
        let e = exponent_of(ax);
        if (-INTEGER_POWER_EXPONENT..=INTEGER_POWER_EXPONENT).contains(&e) {
            let (hi, lo) = integer_power(ax, y.abs() as u32);
            let value = if y > 0.0 {
                hi + lo
            } else {
                // 1 / (hi + lo), the quotient corrected by its residual.
                let q = 1.0 / hi;
                let (p, pe) = two_product(hi, q);
                q + q * (((1.0 - p) - pe) - lo * q)
            };
            return signed(value);
        }
    }
    let (hi, lo) = log_double_of_positive(ax, &NATURAL);
    let (hi, lo) = fast_two_sum(hi, lo);
    let product = y * hi;
    if product > EXPONENT_LIMIT {
        return signed(f64::INFINITY);
    }
    if product < -EXPONENT_LIMIT {
        return signed(0.0);
    }
    let (p, pe) = two_product(y, hi);
    let (a, b) = fast_two_sum(p, pe + y * lo);
    signed(exp_double(a, b))
}
