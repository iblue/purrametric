//! Non-negative integers of many words, for deriving the constants of the elementary functions at compile time from
//! series: π from Machin's formula, ln 2 and ln 10 from series of the inverse hyperbolic tangent, arctangents of
//! rationals from their own series, and reciprocals by long division. Every constant of the elementary functions is a
//! number of such an integer scaled by a power of two, so that no digits are typed in.
//!
//! `const fn` throughout: the derivation runs in the compiler, and the functions at run time only read its results.
//! Slow on purpose: simple loops over the words, a bit per step of the long division; it runs once per build.

use super::power_of_two;

/// A non-negative integer of `W` words of 64 bits, the least significant first.
///
/// Invariant: none beyond the words; an operation that would leave the range is a precondition of the operation.
#[derive(Clone, Copy, Debug)]
pub(super) struct Big<const W: usize>([u64; W]);

/// Bits per word.
const WORD_BITS: usize = 64;

impl<const W: usize> Big<W> {
    /// Zero.
    pub(super) const ZERO: Big<W> = Big([0; W]);

    /// 2^`bit`.
    ///
    /// # Preconditions
    /// `bit` < 64 · W.
    pub(super) const fn power_of_two(bit: usize) -> Big<W> {
        Big::ZERO.with_bit(bit)
    }

    /// The word `i`, the least significant being 0.
    ///
    /// # Preconditions
    /// `i` < W.
    pub(super) const fn word(&self, i: usize) -> u64 {
        self.0[i]
    }

    /// True if it is zero.
    pub(super) const fn is_zero(&self) -> bool {
        let mut i = 0;
        while i < W {
            if self.0[i] != 0 {
                return false;
            }
            i += 1;
        }
        true
    }

    /// The sum.
    ///
    /// # Preconditions
    /// The sum lies below 2^(64 · W).
    pub(super) const fn add(&self, other: &Big<W>) -> Big<W> {
        let mut out = [0; W];
        let mut carry = 0u128;
        let mut i = 0;
        while i < W {
            let s = self.0[i] as u128 + other.0[i] as u128 + carry;
            out[i] = s as u64;
            carry = s >> WORD_BITS;
            i += 1;
        }
        Big(out)
    }

    /// The difference.
    ///
    /// # Preconditions
    /// `self` ≥ `other`.
    pub(super) const fn sub(&self, other: &Big<W>) -> Big<W> {
        let mut out = [0; W];
        let mut borrow = 0u64;
        let mut i = 0;
        while i < W {
            let (d, b1) = self.0[i].overflowing_sub(other.0[i]);
            let (d, b2) = d.overflowing_sub(borrow);
            out[i] = d;
            borrow = (b1 | b2) as u64;
            i += 1;
        }
        Big(out)
    }

    /// The product with `m`.
    ///
    /// # Preconditions
    /// The product lies below 2^(64 · W).
    pub(super) const fn mul_small(&self, m: u64) -> Big<W> {
        let mut out = [0; W];
        let mut carry = 0u128;
        let mut i = 0;
        while i < W {
            let p = self.0[i] as u128 * m as u128 + carry;
            out[i] = p as u64;
            carry = p >> WORD_BITS;
            i += 1;
        }
        Big(out)
    }

    /// The quotient by `d`, rounded down.
    ///
    /// # Preconditions
    /// `d` > 0.
    pub(super) const fn div_small(&self, d: u64) -> Big<W> {
        let mut out = [0; W];
        let mut rest = 0u128;
        let mut i = W;
        while i > 0 {
            i -= 1;
            let n = (rest << WORD_BITS) | self.0[i] as u128;
            out[i] = (n / d as u128) as u64;
            rest = n % d as u128;
        }
        Big(out)
    }

    /// True if `self` ≥ `other`.
    pub(super) const fn at_least(&self, other: &Big<W>) -> bool {
        let mut i = W;
        while i > 0 {
            i -= 1;
            if self.0[i] != other.0[i] {
                return self.0[i] > other.0[i];
            }
        }
        true
    }

    /// Twice the number.
    ///
    /// # Preconditions
    /// It lies below 2^(64 · W − 1).
    const fn doubled(&self) -> Big<W> {
        let mut out = [0; W];
        let mut carry = 0u64;
        let mut i = 0;
        while i < W {
            out[i] = (self.0[i] << 1) | carry;
            carry = self.0[i] >> (WORD_BITS - 1);
            i += 1;
        }
        Big(out)
    }

    /// Bit `i`.
    ///
    /// # Preconditions
    /// `i` < 64 · W.
    const fn bit(&self, i: usize) -> bool {
        (self.0[i / WORD_BITS] >> (i % WORD_BITS)) & 1 == 1
    }

    /// The number with bit `i` set.
    ///
    /// # Preconditions
    /// `i` < 64 · W.
    const fn with_bit(mut self, i: usize) -> Big<W> {
        self.0[i / WORD_BITS] |= 1 << (i % WORD_BITS);
        self
    }

    /// The index of the highest bit that is set.
    ///
    /// # Preconditions
    /// Not zero.
    const fn leading_bit(&self) -> usize {
        let mut i = W;
        while i > 0 {
            i -= 1;
            if self.0[i] != 0 {
                return i * WORD_BITS + (WORD_BITS - 1 - self.0[i].leading_zeros() as usize);
            }
        }
        panic!("zero has no leading bit")
    }

    /// The `count` bits from bit `top` down, as an integer whose highest bit is bit `top`; bits below 0 count as 0.
    ///
    /// # Preconditions
    /// `count` ≤ 64; `top` < 64 · W.
    const fn bits(&self, top: usize, count: usize) -> u64 {
        let mut out = 0u64;
        let mut k = 0;
        while k < count {
            out <<= 1;
            if top >= k && self.bit(top - k) {
                out |= 1;
            }
            k += 1;
        }
        out
    }
}

/// The `count` bits of `value` · 2^−`scale` from its bit `top` down, as an `f64` (exact for `count` ≤ 53): one piece
/// of a constant split into parts.
///
/// # Preconditions
/// As for the bits; the piece is a normal number.
pub(super) const fn piece<const W: usize>(value: &Big<W>, scale: usize, top: usize, count: usize) -> f64 {
    let bits = value.bits(top, count) as f64;
    bits * power_of_two(top as i32 + 1 - count as i32 - scale as i32)
}

/// The number `value` · 2^−`scale` as a double-double: its leading 53 bits and the next 53, both cut off. Within 2⁻¹⁰⁶
/// of the number, relatively.
///
/// # Preconditions
/// Not zero; both parts are normal numbers.
pub(super) const fn double_double<const W: usize>(value: &Big<W>, scale: usize) -> (f64, f64) {
    let top = value.leading_bit();
    (
        piece(value, scale, top, f64::MANTISSA_DIGITS as usize),
        piece(
            value,
            scale,
            top - f64::MANTISSA_DIGITS as usize,
            f64::MANTISSA_DIGITS as usize,
        ),
    )
}

/// Σₖ (±1)ᵏ · 2^`bits` / ((2k + 1) · n^(2k+1)), k = 0, 1, …: arctan(1/n) · 2^`bits` if `alternating`, artanh(1/n) ·
/// 2^`bits` otherwise; each term rounded down, so below the exact value by at most one unit per term.
///
/// # Preconditions
/// `n` ≥ 2; 2^`bits` lies below 2^(64 · W).
pub(super) const fn inverse_series<const W: usize>(n: u64, bits: usize, alternating: bool) -> Big<W> {
    rational_series(1, n, bits, alternating)
}

/// Σₖ (±1)ᵏ · 2^`bits` · (p/q)^(2k+1) / (2k + 1), k = 0, 1, …: arctan(p/q) · 2^`bits` if `alternating`, artanh(p/q) ·
/// 2^`bits` otherwise; each term rounded down.
///
/// # Preconditions
/// 0 < `p` < `q`, p² and q² fit a word; 2^`bits` · p lies below 2^(64 · W).
pub(super) const fn rational_series<const W: usize>(p: u64, q: u64, bits: usize, alternating: bool) -> Big<W> {
    let mut power = Big::<W>::power_of_two(bits).mul_small(p).div_small(q);
    let mut sum = power;
    let mut k = 1u64;
    loop {
        power = power.mul_small(p * p).div_small(q * q);
        if power.is_zero() {
            return sum;
        }
        let term = power.div_small(2 * k + 1);
        sum = if alternating && k % 2 == 1 {
            sum.sub(&term)
        } else {
            sum.add(&term)
        };
        k += 1;
    }
}

/// ⌊2^`k` / `d`⌋, by long division a bit at a time.
///
/// # Preconditions
/// `d` > 0; the quotient and 2 · `d` lie below 2^(64 · W).
pub(super) const fn power_of_two_over<const W: usize>(k: usize, d: &Big<W>) -> Big<W> {
    let mut rest = Big::<W>::ZERO;
    let mut quotient = Big::<W>::ZERO;
    let mut i = k + 1;
    while i > 0 {
        i -= 1;
        rest = rest.doubled();
        if i == k {
            rest = rest.with_bit(0);
        }
        if rest.at_least(d) {
            rest = rest.sub(d);
            quotient = quotient.with_bit(i);
        }
    }
    quotient
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_arithmetic_of_many_words_is_that_of_integers() {
        let a = Big::<3>::power_of_two(100).add(&Big::power_of_two(3));
        assert_eq!(a.word(1), 1 << 36);
        assert_eq!(a.word(0), 8);
        assert_eq!(a.sub(&Big::power_of_two(3)).word(0), 0);
        assert_eq!(a.mul_small(3).div_small(3).word(1), a.word(1));
        assert!(a.at_least(&Big::power_of_two(100)) && !Big::power_of_two(100).at_least(&a));
        assert_eq!(a.leading_bit(), 100);
        assert_eq!(a.bits(100, 4), 0b1000);
        assert_eq!(a.bits(3, 5), 0b10000);
        // ⌊2^130 / 3⌋ = (2^130 − 1) / 3: the pattern 0101… below bit 128.
        let third = power_of_two_over::<3>(130, &Big::power_of_two(0).mul_small(3));
        assert_eq!(third.word(0), 0x5555_5555_5555_5555);
        assert_eq!(third.word(2), 1);
    }

    #[test]
    #[allow(
        clippy::disallowed_methods,
        reason = "the functions of the platform as an independent reference"
    )]
    fn a_series_of_a_rational_gives_its_arctangent_and_its_inverse_hyperbolic_tangent() {
        // arctan(1/2), artanh(1/2) and arctan(3/8) against the platform, within its unit in the last place.
        let close = |(hi, lo): (f64, f64), reference: f64| (hi + lo - reference).abs() <= f64::EPSILON * reference;
        assert!(close(
            double_double(&inverse_series::<3>(2, 128, true), 128),
            0.5f64.atan()
        ));
        assert!(close(
            double_double(&inverse_series::<3>(2, 128, false), 128),
            0.5f64.atanh()
        ));
        assert!(close(
            double_double(&rational_series::<3>(3, 8, 128, true), 128),
            (3.0f64 / 8.0).atan()
        ));
    }
}
