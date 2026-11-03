//! Square root and cube root.

use super::{EXPONENT_BIAS, EXPONENT_MASK, FRACTION_BITS, FRACTION_MASK, RESCALE, RESCALE_EXPONENT, power_of_two};
use crate::exact::two_product;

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

/// The steps of the iteration for the inverse cube root ([`cbrt`]): the first guess is within 2⁻⁹ of it, and each
/// step squares the relative error and doubles it (2⁻⁹ → 2⁻¹⁷ → 2⁻³³ → 2⁻⁶⁵), before the product with the residual
/// taken exactly.
const INVERSE_CUBE_ROOT_STEPS: usize = 3;

/// The cube root of `v` > 0, by Newton's method from 1 until it no longer changes, at compile time.
const fn cube_root_at_compile_time(v: f64) -> f64 {
    let mut y = 1.0;
    let mut k = 0;
    while k < 100 {
        y -= (y * y * y - v) / (3.0 * y * y);
        k += 1;
    }
    y
}

/// The nodes of the first guess of m^(−1/3) on [1, 2): the ends and the thirds, where the cubic through them is within
/// 2⁻⁹ of the function.
const GUESS_NODES: [f64; 4] = [1.0, 4.0 / 3.0, 5.0 / 3.0, 2.0];

/// The cubic through m^(−1/3) at [`GUESS_NODES`], in Newton's form: the divided differences.
const GUESS: [f64; 4] = {
    let mut d = [0.0; 4];
    let mut i = 0;
    while i < 4 {
        d[i] = 1.0 / cube_root_at_compile_time(GUESS_NODES[i]);
        i += 1;
    }
    let mut level = 1;
    while level < 4 {
        let mut i = 3;
        while i >= level {
            d[i] = (d[i] - d[i - 1]) / (GUESS_NODES[i] - GUESS_NODES[i - level]);
            i -= 1;
        }
        level += 1;
    }
    d
};

/// 2^(−r/3) for r = 0, 1, 2: the inverse cube roots of the powers of two a remainder of the exponent leaves.
const INVERSE_CUBE_ROOTS_OF_TWO: [f64; 3] = [
    1.0,
    1.0 / cube_root_at_compile_time(2.0),
    1.0 / cube_root_at_compile_time(4.0),
];

/// Cube root, sign included: ±0, ±∞ and NaN as they are.
///
/// x = 2^(3q + r) · m with r in {0, 1, 2} and m in [1, 2): the inverse cube root g of a = 2^r · m from a cubic guess for
/// m^(−1/3) times 2^(−r/3), refined by g ← g + g (1 − a g³) / 3 without a division; then y = a g², corrected by the
/// residual a − y³ taken exactly, and times 2^q.
///
/// # Cost
/// About twenty multiplications, no division.
#[inline]
pub fn cbrt(x: f64) -> f64 {
    if x == 0.0 || !x.is_finite() {
        return x;
    }
    let (ax, shift) = if x.abs() < f64::MIN_POSITIVE {
        (x.abs() * RESCALE, RESCALE_EXPONENT)
    } else {
        (x.abs(), 0)
    };
    let bits = ax.to_bits();
    let e = ((bits >> FRACTION_BITS) & EXPONENT_MASK) as i32 - EXPONENT_BIAS - shift;
    let (q, r) = (e.div_euclid(3), e.rem_euclid(3));
    let m = f64::from_bits((bits & FRACTION_MASK) | ((EXPONENT_BIAS as u64) << FRACTION_BITS));
    let [n0, n1, n2, _] = GUESS_NODES;
    let [d0, d1, d2, d3] = GUESS;
    let guess = d0 + (m - n0) * (d1 + (m - n1) * (d2 + (m - n2) * d3));
    let a = m * power_of_two(r);
    let mut g = guess * INVERSE_CUBE_ROOTS_OF_TWO[r.clamp(0, 2) as usize];
    for _ in 0..INVERSE_CUBE_ROOT_STEPS {
        g += g * (1.0 - a * (g * g * g)) * (1.0 / 3.0);
    }
    let y = a * (g * g);
    let (square, square_lo) = two_product(y, y);
    let (cube, cube_lo) = two_product(square, y);
    let residual = (a - cube) - (cube_lo + square_lo * y);
    let y = y + residual * (g * g) * (1.0 / 3.0);
    (y * power_of_two(q)).copysign(x)
}
