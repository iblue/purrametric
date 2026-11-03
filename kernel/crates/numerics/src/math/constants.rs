//! The constants of the elementary functions, derived at compile time from series ([`super::big`]): π/2 in the pieces
//! the reduction of an angle subtracts, the bits of 2/π for the reduction of a large angle, ln 2 in the pieces the
//! reduction of an exponent subtracts, the reciprocals of ln 2 and ln 10, and the arctangents of the eighths.

use super::big::{Big, double_double, inverse_series, piece, power_of_two_over, rational_series};
use super::economize::economized;
use super::{POLYNOMIAL_ACCURACY, add_double, mul_double};

use crate::exact::{fast_two_sum, two_product};

/// The bits after the binary point of π held while deriving its constants: 64 more than the bits of 2/π
/// ([`TWO_OVER_PI_BITS`]), as guard bits against the rounding of the series and the division. Depends on
/// [`TWO_OVER_PI_BITS`].
const PI_SCALE: usize = TWO_OVER_PI_BITS + 64;

/// The words of π · 2^[`PI_SCALE`] and of the long division by it: π < 4 adds two bits, the factor 16 of Machin's formula
/// four, a word is left for the remainder of the division. Depends on [`PI_SCALE`].
const PI_WORDS: usize = PI_SCALE / 64 + 2;

/// π · 2^[`PI_SCALE`], from Machin's formula π = 16 arctan(1/5) − 4 arctan(1/239), below the exact value by fewer than a
/// thousand units (one per term of the series).
const PI: Big<PI_WORDS> = inverse_series::<PI_WORDS>(5, PI_SCALE, true)
    .mul_small(16)
    .sub(&inverse_series::<PI_WORDS>(239, PI_SCALE, true).mul_small(4));

/// The bits of 2/π after the binary point that the reduction of a large angle reads: x = m · 2^e with m an integer of
/// 53 bits and e at most 971 (the largest finite `f64`) needs the bits from e − 1 on for 192 bits
/// ([`super::trigonometric`]), so up to bit 1162; rounded up to whole words. Depends on the format of `f64`.
pub(super) const TWO_OVER_PI_BITS: usize = 1280;

/// The words of [`TWO_OVER_PI`]. Depends on [`TWO_OVER_PI_BITS`].
pub(super) const TWO_OVER_PI_WORDS: usize = TWO_OVER_PI_BITS / 64;

/// The bits of 2/π after the binary point, 64 per word, the first word holding the bits of 2⁻¹ to 2⁻⁶⁴: ⌊2/π ·
/// 2^1280⌋ = ⌊2^(PI_SCALE + 1281) / (π · 2^PI_SCALE)⌋, exact to well below its last bit.
pub(super) const TWO_OVER_PI: [u64; TWO_OVER_PI_WORDS] = {
    let q = power_of_two_over(PI_SCALE + TWO_OVER_PI_BITS + 1, &PI);
    let mut words = [0; TWO_OVER_PI_WORDS];
    let mut k = 0;
    while k < TWO_OVER_PI_WORDS {
        words[k] = q.word(TWO_OVER_PI_WORDS - 1 - k);
        k += 1;
    }
    words
};

/// π/2 as a double-double: within 2⁻¹⁰⁶ relatively. Its parts sum to the `f64` nearest π/2.
pub(super) const HALF_PI: (f64, f64) = double_double(&PI, PI_SCALE + 1);

/// The bits of each of the first three pieces of π/2 in [`HALF_PI_PIECES`]: 33, so that k · piece is exact for every
/// multiple k below 2²⁰ the reduction of a medium angle takes (20 + 33 = 53). Depends on the format of `f64` and on
/// [`super::trigonometric`].
const HALF_PI_PIECE_BITS: usize = 33;

/// π/2 in four pieces for the reduction of a medium angle (Cody and Waite): three of [`HALF_PI_PIECE_BITS`] bits whose
/// multiples are exact, and the rest to 53 bits; their sum is within 2⁻¹⁵² of π/2.
pub(super) const HALF_PI_PIECES: [f64; 4] = {
    // π/2 = PI · 2^−(PI_SCALE + 1); its leading bit, 2⁰, is bit PI_SCALE + 1 of PI.
    let top = PI_SCALE + 1;
    let n = HALF_PI_PIECE_BITS;
    [
        piece(&PI, PI_SCALE + 1, top, n),
        piece(&PI, PI_SCALE + 1, top - n, n),
        piece(&PI, PI_SCALE + 1, top - 2 * n, n),
        piece(&PI, PI_SCALE + 1, top - 3 * n, f64::MANTISSA_DIGITS as usize),
    ]
};

/// π/2 less its first piece of [`HALF_PI_PIECES`], to 53 bits: with that piece the two pieces of the quick reduction of
/// a medium angle, within 2⁻⁸⁶ of π/2.
pub(super) const HALF_PI_TAIL: f64 = piece(
    &PI,
    PI_SCALE + 1,
    PI_SCALE + 1 - HALF_PI_PIECE_BITS,
    f64::MANTISSA_DIGITS as usize,
);

/// The bits after the binary point of the logarithms while deriving their constants: twice the 106 bits of a
/// double-double, so that the series and the divisions round far below its last bit.
const LOG_SCALE: usize = 256;

/// The words of the logarithms and of the divisions by them: 2^LOG_SCALE · ln 10 < 2^(LOG_SCALE + 2), and the long
/// division by them reaches 2^(2 · LOG_SCALE). Depends on [`LOG_SCALE`].
const LOG_WORDS: usize = 2 * LOG_SCALE / 64 + 1;

/// ln 2 · 2^[`LOG_SCALE`] = 2 artanh(1/3) · 2^LOG_SCALE.
const LN_2: Big<LOG_WORDS> = inverse_series::<LOG_WORDS>(3, LOG_SCALE, false).mul_small(2);

/// ln 10 · 2^[`LOG_SCALE`] = (3 ln 2 + ln(5/4)) · 2^LOG_SCALE, with ln(5/4) = 2 artanh(1/9).
const LN_10: Big<LOG_WORDS> = LN_2
    .mul_small(3)
    .add(&inverse_series::<LOG_WORDS>(9, LOG_SCALE, false).mul_small(2));

/// ln 2 as a double-double.
pub(super) const LN_2_DOUBLE: (f64, f64) = double_double(&LN_2, LOG_SCALE);

/// The bits of the first piece of ln 2 in [`LN_2_PIECES`]: 32, so that k · piece is exact for every multiple k below 2²¹
/// (the exponents of `f64` and the reductions of exp, 21 + 32 = 53). Depends on the format of `f64`.
const LN_2_PIECE_BITS: usize = 32;

/// ln 2 in two pieces for the reduction of an exponent: [`LN_2_PIECE_BITS`] bits whose multiples are exact, and the next
/// 53 bits; their sum is within 2⁻⁸⁵ of ln 2.
pub(super) const LN_2_PIECES: [f64; 2] = {
    // ln 2 lies in [1/2, 1): its leading bit is bit LOG_SCALE − 1.
    let top = LOG_SCALE - 1;
    [
        piece(&LN_2, LOG_SCALE, top, LN_2_PIECE_BITS),
        piece(&LN_2, LOG_SCALE, top - LN_2_PIECE_BITS, f64::MANTISSA_DIGITS as usize),
    ]
};

/// 1 / ln 2 as a double-double: ⌊2^(2 · LOG_SCALE) / (ln 2 · 2^LOG_SCALE)⌋ · 2^−LOG_SCALE.
pub(super) const INVERSE_LN_2: (f64, f64) = double_double(&power_of_two_over(2 * LOG_SCALE, &LN_2), LOG_SCALE);

/// 1 / ln 10 as a double-double, as [`INVERSE_LN_2`].
pub(super) const INVERSE_LN_10: (f64, f64) = double_double(&power_of_two_over(2 * LOG_SCALE, &LN_10), LOG_SCALE);

/// The bits of the steps of the table of the exponential: 2^(j/128), j = 0 … 127, so that the remainder of the
/// reduction lies within ln 2 / 256 and its exponential needs a polynomial of degree 6. Depends on nothing else.
pub(super) const EXP_TABLE_BITS: u32 = 7;

/// The entries of the table of the exponential. Depends on [`EXP_TABLE_BITS`].
pub(super) const EXP_TABLE_SIZE: usize = 1 << EXP_TABLE_BITS;

/// Terms of the Taylor series of e^y, |y| < ln 2, while deriving [`TWO_TO_FRACTIONS`]: y³⁰/30! < 2⁻¹¹⁰, below the last
/// bit of a double-double.
const EXP_SERIES_TERMS: u32 = 30;

/// e^y for a double-double y, |y| < 1, by its Taylor series in double-double arithmetic: within 2⁻¹⁰⁰ relatively.
const fn exp_of_double(y: (f64, f64)) -> (f64, f64) {
    let (mut sum, mut term) = ((1.0, 0.0), (1.0, 0.0));
    let mut n = 1;
    while n <= EXP_SERIES_TERMS {
        // term · y / n, the quotient corrected by its residual.
        let t = mul_double(term, y);
        let d = n as f64;
        let q = t.0 / d;
        let (p, pe) = two_product(q, d);
        term = fast_two_sum(q, (((t.0 - p) - pe) + t.1) / d);
        sum = add_double(sum, term);
        n += 1;
    }
    sum
}

/// 2^(j/128) for j = 0 … 127 as double-doubles: e^(j · ln 2 / 128), from ln 2 as a double-double.
pub(super) const TWO_TO_FRACTIONS: [(f64, f64); EXP_TABLE_SIZE] = {
    let mut out = [(0.0, 0.0); EXP_TABLE_SIZE];
    let mut j = 0;
    while j < EXP_TABLE_SIZE {
        let y = mul_double((j as f64, 0.0), LN_2_DOUBLE);
        let step = 1.0 / EXP_TABLE_SIZE as f64;
        out[j] = exp_of_double((y.0 * step, y.1 * step));
        j += 1;
    }
    out
};

/// The bits of the steps of the table of the logarithm: 128 intervals of [1, 2), so that the remainder z of the
/// reduction lies within 2⁻⁸ and ln(1 + z) needs a polynomial of degree 7. Depends on nothing else.
pub(super) const LOG_TABLE_BITS: u32 = 7;

/// The entries of the table of the logarithm. Depends on [`LOG_TABLE_BITS`].
pub(super) const LOG_TABLE_SIZE: usize = 1 << LOG_TABLE_BITS;

/// Per interval i of [1, 2) of width 1/128: its middle cᵢ = 1 + (2i + 1)/256 (exact), the reciprocal 1/cᵢ rounded, and
/// ln cᵢ as a double-double, from ln cᵢ = 2 artanh((cᵢ − 1)/(cᵢ + 1)) = 2 artanh((2i + 1)/(512 + 2i + 1)).
pub(super) const LOG_TABLE: [(f64, f64, (f64, f64)); LOG_TABLE_SIZE] = {
    let mut out = [(0.0, 0.0, (0.0, 0.0)); LOG_TABLE_SIZE];
    let denominator = 2 * LOG_TABLE_SIZE as u64;
    let mut i = 0;
    while i < LOG_TABLE_SIZE {
        let odd = 2 * i as u64 + 1;
        let middle = 1.0 + odd as f64 / denominator as f64;
        let log = rational_series::<LOG_WORDS>(odd, 2 * denominator + odd, LOG_SCALE, false).mul_small(2);
        out[i] = (middle, 1.0 / middle, double_double(&log, LOG_SCALE));
        i += 1;
    }
    out
};

/// A Taylor expansion of a function at a node: its value and its first derivative as double-doubles, then the
/// polynomial P(u) of the rest f(c + u) − f(c) − f′(c) u = u² P(u), economized over the interval of the node.
#[derive(Clone, Copy, Debug)]
pub(super) struct Taylor {
    pub(super) value: (f64, f64),
    pub(super) slope: (f64, f64),
    pub(super) higher: [f64; TAYLOR_ECONOMIZED],
}

/// The coefficients of the Taylor series of the rest from the second on that a node is derived from: a₂ … a₁₃. With
/// nodes 1/16 apart the arctangent's next term is below 2⁻⁶⁵ (its derivatives grow like 1/√(1 + c²)^k, |u| ≤ 1/32);
/// with nodes 1/32 apart on [0, 1/2] the arcsine's is below 2⁻⁶⁴ (they grow like 1/(1 − c)^k ≤ 2^k, |u| ≤ 1/64).
/// Depends on the spacings [`ATAN_NODES`] and [`ASIN_NODES`].
const TAYLOR_HIGHER: usize = 12;

/// The coefficients of the rest of a [`Taylor`] expansion after economizing it over the interval of its node: eight,
/// within [`POLYNOMIAL_ACCURACY`] of the result at every node, checked at compile time.
pub(super) const TAYLOR_ECONOMIZED: usize = 8;

/// The expansion with the rest's Taylor coefficients `series` economized over [−h, h], checked against
/// [`POLYNOMIAL_ACCURACY`] relative to the smallest result in the interval: about `smallest`, or u itself at the node 0
/// of an odd function, where the result is u and the rest u² P(u) is compared with it.
const fn economized_taylor(
    value: (f64, f64),
    slope: (f64, f64),
    series: [f64; TAYLOR_HIGHER],
    h: f64,
    smallest: f64,
) -> Taylor {
    let mut doubles = [(0.0, 0.0); TAYLOR_HIGHER];
    let mut k = 0;
    while k < TAYLOR_HIGHER {
        doubles[k] = (series[k], 0.0);
        k += 1;
    }
    let (higher, bound) = economized::<TAYLOR_HIGHER, TAYLOR_ECONOMIZED>(&doubles, -h, h);
    let error = if smallest == 0.0 {
        bound * h
    } else {
        bound * h * h / smallest
    };
    assert!(
        error <= POLYNOMIAL_ACCURACY,
        "an expansion at a node within the accuracy of the polynomials"
    );
    Taylor { value, slope, higher }
}

/// The nodes of the arctangent per unit: j/16 for j = 0 … 16 on [0, 1].
pub(super) const ATAN_NODES: usize = 16;

/// The nodes of the arcsine per unit: j/32 for j = 0 … 16 on [0, 1/2].
pub(super) const ASIN_NODES: usize = 32;

/// The arguments the arcsine takes from its table: up to 1/2, beyond which it is taken of √((1 − x)/2).
pub(super) const ASIN_LAST_NODE: usize = ASIN_NODES / 2;

/// 1/d as a double-double for d > 0 exact: the quotient corrected by its residual.
const fn reciprocal_double(d: f64) -> (f64, f64) {
    let q = 1.0 / d;
    let (p, pe) = two_product(q, d);
    fast_two_sum(q, ((1.0 - p) - pe) / d)
}

/// Newton steps of the inverse square root at compile time, from 1 for an argument in [3/4, 1]: enough to reach the
/// fixed point of the rounding.
const INVERSE_SQRT_STEPS: usize = 64;

/// 1/√v as a double-double for v in [3/4, 1], at compile time: Newton's method in `f64`, then one step with the residual
/// 1 − v y² as a double-double.
const fn inverse_sqrt_double(v: f64) -> (f64, f64) {
    let mut y = 1.0;
    let mut k = 0;
    while k < INVERSE_SQRT_STEPS {
        y = y * (1.5 - 0.5 * v * y * y);
        k += 1;
    }
    let square = two_product(y, y);
    let (p, pe) = mul_double(square, (v, 0.0));
    fast_two_sum(y, y * (((1.0 - p) - pe) * 0.5))
}

/// arcsin(p/q) · 2^`bits` = Σₙ (2n)! / (4ⁿ (n!)² (2n + 1)) · (p/q)^(2n+1) · 2^bits, each term rounded down.
const fn asin_series<const W: usize>(p: u64, q: u64, bits: usize) -> Big<W> {
    let mut power = Big::<W>::power_of_two(bits).mul_small(p).div_small(q);
    let mut sum = power;
    let mut n = 0u64;
    loop {
        // (2n)!/(4ⁿ (n!)²) grows by (2n + 1)/(2n + 2) per step.
        power = power.mul_small((2 * n + 1) * p * p).div_small((2 * n + 2) * q * q);
        if power.is_zero() {
            return sum;
        }
        sum = sum.add(&power.div_small(2 * n + 3));
        n += 1;
    }
}

/// The expansions of the arctangent at j/16, j = 0 … 16: the values from the series of arctan(j/16) (π/4 at 1), the
/// derivative g = 1/(1 + x²) as a double-double, and the higher coefficients from (1 + x²) g = 1, which gives
/// (1 + c²) gₖ = −2c gₖ₋₁ − gₖ₋₂ for the Taylor coefficients gₖ of g at c, and aₖ₊₁ = gₖ / (k + 1).
pub(super) const ATAN_TAYLOR: [Taylor; ATAN_NODES + 1] = {
    let empty = Taylor {
        value: (0.0, 0.0),
        slope: (0.0, 0.0),
        higher: [0.0; TAYLOR_ECONOMIZED],
    };
    let mut out = [empty; ATAN_NODES + 1];
    let mut j = 0;
    while j <= ATAN_NODES {
        let c = j as f64 / ATAN_NODES as f64;
        let value = if j == 0 {
            (0.0, 0.0)
        } else if j == ATAN_NODES {
            (HALF_PI.0 / 2.0, HALF_PI.1 / 2.0)
        } else {
            double_double(
                &rational_series::<LOG_WORDS>(j as u64, ATAN_NODES as u64, LOG_SCALE, true),
                LOG_SCALE,
            )
        };
        let d = 1.0 + c * c;
        let slope = reciprocal_double(d);
        let mut higher = [0.0; TAYLOR_HIGHER];
        let (mut previous, mut current) = (0.0, slope.0);
        let mut k = 1;
        while k <= TAYLOR_HIGHER {
            let next = -(2.0 * c * current + previous) / d;
            higher[k - 1] = next / (k + 1) as f64;
            previous = current;
            current = next;
            k += 1;
        }
        let h = 0.5 / ATAN_NODES as f64;
        // arctan x ≥ x − x³/3 at x = c − h.
        let lowest = c - h;
        let smallest = if j == 0 {
            0.0
        } else {
            lowest - lowest * lowest * lowest / 3.0
        };
        out[j] = economized_taylor(value, slope, higher, h, smallest);
        j += 1;
    }
    out
};

/// The expansions of the arcsine at j/32, j = 0 … 16: the values from the series of arcsin(j/32), the derivative g =
/// 1/√(1 − x²) as a double-double, and the higher coefficients from (1 − x²) g′ = x g, which gives (1 − c²)(k + 1)
/// gₖ₊₁ = (2k + 1) c gₖ + k gₖ₋₁ for the Taylor coefficients gₖ of g at c, and aₖ₊₁ = gₖ / (k + 1).
pub(super) const ASIN_TAYLOR: [Taylor; ASIN_LAST_NODE + 1] = {
    let empty = Taylor {
        value: (0.0, 0.0),
        slope: (0.0, 0.0),
        higher: [0.0; TAYLOR_ECONOMIZED],
    };
    let mut out = [empty; ASIN_LAST_NODE + 1];
    let mut j = 0;
    while j <= ASIN_LAST_NODE {
        let c = j as f64 / ASIN_NODES as f64;
        let value = if j == 0 {
            (0.0, 0.0)
        } else {
            double_double(
                &asin_series::<LOG_WORDS>(j as u64, ASIN_NODES as u64, LOG_SCALE),
                LOG_SCALE,
            )
        };
        let v = 1.0 - c * c;
        let slope = inverse_sqrt_double(v);
        let mut higher = [0.0; TAYLOR_HIGHER];
        let (mut previous, mut current) = (0.0, slope.0);
        let mut k = 0;
        while k < TAYLOR_HIGHER {
            let kf = k as f64;
            let next = ((2.0 * kf + 1.0) * c * current + kf * previous) / (v * (kf + 1.0));
            higher[k] = next / (kf + 2.0);
            previous = current;
            current = next;
            k += 1;
        }
        let h = 0.5 / ASIN_NODES as f64;
        // arcsin(c − h) ≥ c − h.
        let smallest = if j == 0 { 0.0 } else { c - h };
        out[j] = economized_taylor(value, slope, higher, h, smallest);
        j += 1;
    }
    out
};

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_2_PI, FRAC_PI_2, LN_2, LOG2_E, LOG10_E};

    use super::*;

    #[test]
    fn the_constants_are_those_of_the_platform_and_their_pieces_sum_to_them() {
        // The f64 constants of the language are correctly rounded: independent references.
        assert_eq!(HALF_PI.0 + HALF_PI.1, FRAC_PI_2);
        let [a, b, c, d] = HALF_PI_PIECES;
        assert_eq!(a + b + c + d, FRAC_PI_2);
        assert!(d > 0.0 && d < c / (1u64 << 31) as f64);
        // The first two pieces are the leading 66 bits of the double-double, exactly.
        assert_eq!(a + b, HALF_PI.0 - (HALF_PI.0 - a - b));
        assert_eq!(a + HALF_PI_TAIL, FRAC_PI_2);
        // The third piece lies below the last of the 33 bits of the second.
        assert!(c > 0.0 && c < b / (1u64 << 31) as f64);
        assert_eq!(
            a.to_bits() & ((1 << (53 - HALF_PI_PIECE_BITS)) - 1),
            0,
            "the first piece has 33 bits"
        );
        assert_eq!(LN_2_DOUBLE.0 + LN_2_DOUBLE.1, LN_2);
        assert_eq!(LN_2_PIECES[0] + LN_2_PIECES[1], LN_2);
        assert_eq!(INVERSE_LN_2.0 + INVERSE_LN_2.1, LOG2_E);
        assert_eq!(INVERSE_LN_10.0 + INVERSE_LN_10.1, LOG10_E);
        // The leading bits of 2/π: 0.A2F9836E4E441529FC2757D1F534DDC0DB629599…₁₆.
        assert_eq!(TWO_OVER_PI[0], 0xA2F9_836E_4E44_1529);
        assert_eq!(TWO_OVER_PI[1], 0xFC27_57D1_F534_DDC0);
        assert_eq!(
            (((TWO_OVER_PI[0] >> 10) + 1) >> 1) as f64 / (1u64 << 53) as f64,
            FRAC_2_PI,
            "rounded to 53 bits"
        );
    }

    #[test]
    #[allow(
        clippy::disallowed_methods,
        reason = "the functions of the platform as an independent reference"
    )]
    fn the_tables_of_the_exponential_and_the_logarithm_are_those_of_the_platform() {
        for (j, &(hi, lo)) in TWO_TO_FRACTIONS.iter().enumerate() {
            let reference = (j as f64 / EXP_TABLE_SIZE as f64).exp2();
            assert!((hi + lo - reference).abs() <= f64::EPSILON * reference, "2^({j}/128)");
            assert!(lo.abs() <= f64::EPSILON * hi, "{j}");
        }
        assert_eq!(TWO_TO_FRACTIONS[0], (1.0, 0.0));
        for (i, &(middle, reciprocal, (hi, lo))) in LOG_TABLE.iter().enumerate() {
            assert_eq!(middle, 1.0 + (2 * i + 1) as f64 / (2 * LOG_TABLE_SIZE) as f64);
            assert_eq!(reciprocal, 1.0 / middle);
            assert!((hi + lo - middle.ln()).abs() <= f64::EPSILON * hi, "{i}");
        }
    }

    #[test]
    #[allow(
        clippy::disallowed_methods,
        reason = "the functions of the platform as an independent reference"
    )]
    fn the_expansions_of_the_arctangent_and_the_arcsine_are_those_of_the_platform() {
        // Each expansion against the platform at its node and within its interval, where its terms must reach.
        let check = |t: &Taylor, c: f64, h: f64, f: fn(f64) -> f64| {
            assert!(
                (t.value.0 + t.value.1 - f(c)).abs() <= f64::EPSILON * f(c),
                "value at {c}"
            );
            for k in -4..=4 {
                let u = h * k as f64 / 4.0;
                let mut sum = 0.0;
                let mut power = u * u;
                for a in t.higher {
                    sum += a * power;
                    power *= u;
                }
                let value = t.value.0 + (t.slope.0 * u + (t.value.1 + t.slope.1 * u + sum));
                assert!(
                    (value - f(c + u)).abs() <= 2.0 * f64::EPSILON * f(c + u).abs().max(1e-300),
                    "{c} + {u}"
                );
            }
        };
        for (j, t) in ATAN_TAYLOR.iter().enumerate() {
            check(t, j as f64 / ATAN_NODES as f64, 0.5 / ATAN_NODES as f64, f64::atan);
        }
        for (j, t) in ASIN_TAYLOR.iter().enumerate() {
            check(t, j as f64 / ASIN_NODES as f64, 0.5 / ASIN_NODES as f64, f64::asin);
        }
    }
}
