//! Error-free transformations of `f64`: a sum or a product as its rounded value and the exact error of the rounding,
//! from basic operations of IEEE 754 alone (Dekker, Knuth). The exact predicates build their expansions from them, the
//! elementary functions their double-double intermediates.
//!
//! Exact without a fused multiply-add, which the kernel never uses (it rounds once instead of twice and is not on every
//! platform), so the same values everywhere. `const`, so that constants are derived from them at compile time as well.

/// Splits an `f64` into two halves of 26 bits for the exact product without fused multiply-add: 2²⁷ + 1, with 27 =
/// ⌈53 / 2⌉. Follows from the format.
const SPLITTER: f64 = 134_217_729.0;

/// a + b as a rounded sum and its exact error (Knuth's two-sum).
///
/// # Preconditions
/// The sum does not overflow.
#[inline]
pub(crate) const fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    let bv = x - a;
    let av = x - bv;
    (x, (a - av) + (b - bv))
}

/// a + b as a rounded sum and its exact error, where |a| ≥ |b| or a is zero (Dekker's fast two-sum).
///
/// # Preconditions
/// |a| ≥ |b| or a = 0; the sum does not overflow.
#[inline]
pub(crate) const fn fast_two_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    let bv = x - a;
    (x, b - bv)
}

/// The halves of `a` for the exact product: hi with 26 significant bits, lo = a − hi.
///
/// # Preconditions
/// |a| < 2⁹⁹⁶, so that 2²⁷ · a does not overflow.
#[inline]
const fn split(a: f64) -> (f64, f64) {
    let c = SPLITTER * a;
    let big = c - a;
    let hi = c - big;
    (hi, a - hi)
}

/// a · b as a rounded product and its exact error (Dekker's two-product).
///
/// # Preconditions
/// |a|, |b| < 2⁹⁹⁶; the product neither overflows nor falls below 2⁻⁹⁶⁹, where its error would be subnormal.
#[inline]
pub(crate) const fn two_product(a: f64, b: f64) -> (f64, f64) {
    let x = a * b;
    let (ahi, alo) = split(a);
    let (bhi, blo) = split(b);
    let err = x - ahi * bhi - alo * bhi - ahi * blo;
    (x, alo * blo - err)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Half the spacing of `f64` numbers at 1.
    const EPSILON: f64 = f64::EPSILON / 2.0;

    #[test]
    fn a_sum_and_a_product_are_their_rounded_value_and_its_error() {
        assert_eq!(two_sum(1.0, 1e-20), (1.0, 1e-20));
        assert_eq!(two_sum(1e-20, 1.0), (1.0, 1e-20));
        assert_eq!(fast_two_sum(1.0, 1e-20), (1.0, 1e-20));
        let (p, e) = two_product(1.0 + EPSILON * 2.0, 1.0 + EPSILON * 2.0);
        assert_eq!(p, 1.0 + 4.0 * EPSILON);
        assert_eq!(e, 4.0 * EPSILON * EPSILON);
        // 0.1 · 3 rounds; value and error sum to the exact product of the two numbers.
        let (p, e) = two_product(0.1, 3.0);
        assert_eq!(p, 0.1 * 3.0);
        assert!(e != 0.0 && e.abs() < p * EPSILON);
    }
}
