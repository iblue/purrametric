//! Square root and cube root.

use super::economize::economized;
use super::{
    EXPONENT_BIAS, EXPONENT_MASK, FRACTION_BITS, FRACTION_MASK, POLYNOMIAL_ACCURACY, mul_double, polynomial,
    power_of_two,
};
use crate::exact::fast_two_sum;

/// Square root, correctly rounded. NaN for negative arguments, −0 at −0.
///
/// Decision: the square root of the language, which is the operation of IEEE 754 and correctly rounded on every
/// platform (an instruction on x86-64, AArch64 and WebAssembly), so the same bits everywhere; the compiler knows it to
/// be pure. Here, so that the lint that forbids it elsewhere has one place where it is allowed.
///
/// # Cost
/// One instruction.
#[inline]
#[allow(
    clippy::disallowed_methods,
    reason = "the one place of the correctly rounded square root of IEEE 754"
)]
pub fn sqrt(x: f64) -> f64 {
    x.sqrt()
}

/// The bits of the intervals of the table of the cube root: 64 intervals of [1, 2), so that the remainder d = m / mᵢ − 1
/// lies within 2⁻⁷ and (1 + d)^(1/3) needs a polynomial of few terms. Depends on nothing else.
const CBRT_TABLE_BITS: u32 = 6;

/// The intervals of the table of the cube root. Depends on [`CBRT_TABLE_BITS`].
const CBRT_TABLE_SIZE: usize = 1 << CBRT_TABLE_BITS;

/// Newton steps of the cube root at compile time, from 1 for an argument in [1, 8): enough to reach the fixed point of
/// the rounding.
const CUBE_ROOT_STEPS: usize = 64;

/// ∛v as a double-double for v in [1, 8), at compile time: Newton's method in `f64`, then one step with the residual y³ −
/// v as a double-double.
const fn cube_root_double(v: f64) -> (f64, f64) {
    let mut y = 1.0;
    let mut k = 0;
    while k < CUBE_ROOT_STEPS {
        y -= (y * y * y - v) / (3.0 * y * y);
        k += 1;
    }
    let cube = mul_double(mul_double((y, 0.0), (y, 0.0)), (y, 0.0));
    let residual = (cube.0 - v) + cube.1;
    fast_two_sum(y, -residual / (3.0 * y * y))
}

/// Per interval i of [1, 2): its middle mᵢ = 1 + (2i + 1)/128 and the reciprocal 1/mᵢ rounded.
const CBRT_MIDDLES: [(f64, f64); CBRT_TABLE_SIZE] = {
    let mut out = [(0.0, 0.0); CBRT_TABLE_SIZE];
    let mut i = 0;
    while i < CBRT_TABLE_SIZE {
        let middle = 1.0 + (2 * i + 1) as f64 / (2 * CBRT_TABLE_SIZE) as f64;
        out[i] = (middle, 1.0 / middle);
        i += 1;
    }
    out
};

/// ∛(2^r · mᵢ) for r = 0, 1, 2 and the middles of [`CBRT_MIDDLES`], as double-doubles.
const CBRT_TABLE: [[(f64, f64); CBRT_TABLE_SIZE]; 3] = {
    let mut out = [[(0.0, 0.0); CBRT_TABLE_SIZE]; 3];
    let mut r = 0;
    while r < 3 {
        let mut i = 0;
        while i < CBRT_TABLE_SIZE {
            out[r][i] = cube_root_double(CBRT_MIDDLES[i].0 * (1u64 << r) as f64);
            i += 1;
        }
        r += 1;
    }
    out
};

/// The largest remainder d of the cube root: 1/128 over the middle, and 1 % more for the rounding. Depends on
/// [`CBRT_TABLE_BITS`].
const CBRT_RADIUS: f64 = 1.01 / (2 * CBRT_TABLE_SIZE) as f64;

/// ((1 + d)^(1/3) − 1) / d over [−[`CBRT_RADIUS`], [`CBRT_RADIUS`]]: the binomial series 1/3 − d/9 + 5d²/81 − …, ten
/// terms, economized to six, within [`POLYNOMIAL_ACCURACY`] of the root once multiplied by d.
const CUBE_ROOT: [f64; 6] = {
    let mut series = [(0.0, 0.0); 10];
    // The coefficients C(1/3, k + 1) of the binomial series.
    let mut c = 1.0 / 3.0;
    let mut k = 0;
    while k < 10 {
        series[k] = (c, 0.0);
        let n = (k + 1) as f64;
        c = c * (1.0 / 3.0 - n) / (n + 1.0);
        k += 1;
    }
    let (coefficients, bound) = economized::<10, 6>(&series, -CBRT_RADIUS, CBRT_RADIUS);
    assert!(bound * CBRT_RADIUS <= POLYNOMIAL_ACCURACY, "the cube root's accuracy");
    coefficients
};

/// The exponents a cube root divides by 3: biased by 1026 = 3 · 342, so that every exponent of an `f64` (and of a
/// subnormal one scaled by 2⁵⁴) becomes a non-negative number, divided by 3 as ⌊n · 21846 / 2¹⁶⌋, exact for n below
/// 2¹⁵. Follows from the format.
const CBRT_EXPONENT_BIAS: i32 = 1026;

/// 21846 / 2¹⁶, slightly above 1/3: the division by 3 of a non-negative integer below 2¹⁵ by a product and a shift.
const DIVIDE_BY_THREE: (u32, u32) = (21846, 16);

/// 2⁵⁴: the factor that makes a subnormal number normal before its cube root, a multiple of 3 in the exponent so that
/// the root is that of the product divided by 2¹⁸.
const SUBNORMAL_SCALE: f64 = 18_014_398_509_481_984.0;

/// The cube root of [`SUBNORMAL_SCALE`].
const SUBNORMAL_SCALE_ROOT: f64 = 262_144.0;

/// Cube root, sign included: ±0, ±∞ and NaN as they are.
///
/// |x| = 2^(3q + r) · m with r in {0, 1, 2} and m in [1, 2), mᵢ the middle of the 64th of [1, 2) that holds m: ∛|x| =
/// 2^q · ∛(2^r mᵢ) · (1 + d)^(1/3) with d = (m − mᵢ) / mᵢ (the difference exact), the root of the table as a
/// double-double, so that one product and one sum round.
///
/// Decision: a table and a polynomial, against an iteration for the inverse cube root from a polynomial guess: no
/// chain of dependent steps, half the latency. The exponent divided by 3 by a product and a shift, not an integer
/// division, a slow instruction.
///
/// # Cost
/// A lookup, a polynomial of degree 6 and a few products; 3 · 64 · 16 bytes of table.
#[inline]
pub fn cbrt(x: f64) -> f64 {
    let exponent_field = (x.to_bits() >> FRACTION_BITS) & EXPONENT_MASK;
    if exponent_field == 0 || exponent_field == EXPONENT_MASK {
        if x == 0.0 || !x.is_finite() {
            return x + x;
        }
        // A subnormal number: the root of it scaled to a normal one.
        return cbrt(x * SUBNORMAL_SCALE) / SUBNORMAL_SCALE_ROOT;
    }
    let bits = x.to_bits();
    let n = (exponent_field as i32 - EXPONENT_BIAS + CBRT_EXPONENT_BIAS) as u32;
    let third = (n * DIVIDE_BY_THREE.0) >> DIVIDE_BY_THREE.1;
    let r = (n - 3 * third) as usize;
    let q = third as i32 - CBRT_EXPONENT_BIAS / 3;
    let i = ((bits >> (FRACTION_BITS - CBRT_TABLE_BITS)) & (CBRT_TABLE_SIZE as u64 - 1)) as usize;
    let m = f64::from_bits((bits & FRACTION_MASK) | ((EXPONENT_BIAS as u64) << FRACTION_BITS));
    let (middle, reciprocal) = CBRT_MIDDLES[i];
    let d = (m - middle) * reciprocal;
    let (hi, lo) = CBRT_TABLE[r.min(2)][i];
    let root = hi + (lo + hi * (d * polynomial(d, &CUBE_ROOT)));
    (root * power_of_two(q)).copysign(x)
}
