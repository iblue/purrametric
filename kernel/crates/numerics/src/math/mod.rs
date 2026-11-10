//! Square root and the elementary functions, implemented here from their mathematics: the same bits on every platform,
//! and pure in the sense the compiler can prove.
//!
//! IEEE 754 does not prescribe correctly rounded `sin`, `cos`, `atan2`, `exp`, `ln` or `pow`, and the math libraries
//! of the platforms deliver different last bits. These functions consist of basic operations of IEEE 754 alone (each
//! correctly rounded and the same everywhere), without a fused multiply-add, so they compute the same bits natively and
//! in WebAssembly. `sqrt` is the operation of IEEE 754 itself, which every platform rounds correctly.
//!
//! The functions reduce their argument exactly or with the rounding carried as a double-double (sine and cosine by π/2
//! in pieces, exactly by the bits of 2/π for a large angle; the exponential and the logarithm by tables of 128 entries;
//! the cube root by a table of 192 roots; the arctangent by Taylor expansions at nodes) and evaluate polynomials that
//! Chebyshev economization derives from the Taylor series at compile time, or for the arcsine a rational function
//! fitted to the series there ([`economize`]), each within [`POLYNOMIAL_ACCURACY`]. Every constant and table
//! is derived at compile time from series ([`constants`]), none typed in. Measured against the math library of the
//! platform over millions of arguments (`tests` and the bench of the elementary functions): within one unit in the last
//! place everywhere, the tangent within two; on average a few hundredths of a unit.
//!
//! Every function is pure in the sense of the optimizer as well: no panic, no volatile access, no global state, every
//! loop bounded by a constant. The compiler infers that a call has no effect but its result (`memory(none)`,
//! `nounwind`, `willreturn` in LLVM) wherever it sees the body, which `#[inline]` puts into every crate that calls
//! them; even the rare reduction of a large angle is `#[inline]` (and `#[cold]`, so that it stays out of line), because
//! a function seen only as a declaration is an effect and makes its callers one. Two calls with the same argument in one
//! function are then one; the derivatives of a cylinder, which evaluated the sine of one angle three times, evaluate it
//! once. Which calls meet in one function is the compiler's decision of inlining, not a guarantee of the source.
//!
//! Decision: implemented here, not taken from a library. A portable library that rounds the same everywhere signals
//! the exceptions of IEEE 754 (underflow, inexact) the way C asks for, by volatile reads that make every call an effect
//! the compiler keeps, and indexes tables with bounds checks that may panic; so two sines of one angle were always two
//! calls. The kernel reads no exception flags. Rejected: the intrinsics of the compiler, which it knows to be pure, but
//! which call the math library of the platform and round differently on each; a cache of the last arguments, global
//! state the compiler cannot see through; Taylor polynomials as they are, whose terms beyond those of an economized
//! polynomial made the kernels of small angles half as fast again.
//!
//! The methods of `f64` for these functions, and for every other transcendental function of `f64` (e.g. `sinh`,
//! `exp_m1`), are forbidden in the kernel by a lint; use these instead, and add a function that is missing here.

mod big;
mod constants;
mod economize;
mod exponential;
mod inverse;
mod root;
mod trigonometric;

pub use exponential::{exp, exp2, ln, log2, log10, pow};
pub use inverse::{ACOS_ERROR_ULPS, ASIN_ERROR_ULPS, ATAN2_ERROR_ULPS, acos, asin, atan, atan2};
pub use root::{cbrt, sqrt};
pub use trigonometric::{SIN_COS_ERROR_ULPS, cos, cos_sin_derivative, cos_sin_derivative_of, sin, sin_cos, tan};

/// The exponent of the smallest normal `f64`.
const MIN_EXPONENT: i32 = f64::MIN_EXP - 1;

/// The exponent of the largest finite `f64`.
const MAX_EXPONENT: i32 = f64::MAX_EXP - 1;

/// The bias of the exponent field of an `f64`.
const EXPONENT_BIAS: i32 = MAX_EXPONENT;

/// The bits of the fraction of an `f64` (without its hidden bit).
const FRACTION_BITS: u32 = f64::MANTISSA_DIGITS - 1;

/// The mask of the fraction of an `f64`.
const FRACTION_MASK: u64 = (1 << FRACTION_BITS) - 1;

/// The mask of the exponent field of an `f64`, shifted down.
const EXPONENT_MASK: u64 = (1 << (64 - 1 - FRACTION_BITS)) - 1;

/// 2^`e` as an `f64`, for `e` clamped to the exponents of normal numbers [−1022, 1023]: total, so that the functions
/// that scale by it cannot panic. Exact.
#[inline]
pub(crate) const fn power_of_two(e: i32) -> f64 {
    let e = if e < MIN_EXPONENT {
        MIN_EXPONENT
    } else if e > MAX_EXPONENT {
        MAX_EXPONENT
    } else {
        e
    };
    f64::from_bits(((e + EXPONENT_BIAS) as u64) << FRACTION_BITS)
}

/// The exponent e of a normal `x` with |x| in [2^e, 2^(e+1)).
#[inline]
const fn exponent_of(x: f64) -> i32 {
    ((x.to_bits() >> FRACTION_BITS) & EXPONENT_MASK) as i32 - EXPONENT_BIAS
}

/// 2²⁰⁰: a factor that brings a subnormal or very large argument into the range where its exponent can be read and the
/// exact products of its halves neither overflow nor underflow, and back. Any power of two between the 53 bits of a
/// subnormal and the margin of 2⁹⁹⁶ to the largest `f64` would do.
const RESCALE: f64 = power_of_two(200);

/// The exponent of [`RESCALE`].
const RESCALE_EXPONENT: i32 = 200;

/// `v` · 2^`k` with one rounding: for any `v` in [1/2, 4) and any `k`, also where the result is subnormal (scaled to
/// the range above 2⁻¹⁰²² first, so that the second multiplication is the only rounding) or overflows to ∞.
#[inline]
fn scale(v: f64, k: i32) -> f64 {
    if k > MAX_EXPONENT {
        v * power_of_two(MAX_EXPONENT) * power_of_two(k - MAX_EXPONENT)
    } else if k < MIN_EXPONENT {
        v * power_of_two(k + RESCALE_EXPONENT) * power_of_two(-RESCALE_EXPONENT)
    } else {
        v * power_of_two(k)
    }
}

/// 1.5 · 2⁵²: added to and subtracted from a number below 2⁵¹ in magnitude, it rounds the number to the nearest integer
/// (ties to even) by the rounding of the addition itself, whose spacing of numbers at 2⁵² is 1. Follows from the
/// format.
const ROUND_TO_INTEGER: f64 = 6_755_399_441_055_744.0;

/// `x` rounded to the nearest integer, ties to even, as an `f64` and as an `i32`: the integer stands in the low bits
/// of x + 1.5 · 2⁵², in two's complement for a negative one, so that it needs no conversion.
///
/// # Preconditions
/// |x| < 2³¹ (not checked: no panic); otherwise the integer is cut to its low 32 bits.
#[inline(always)]
fn round_to_integer(x: f64) -> (f64, i32) {
    let shifted = x + ROUND_TO_INTEGER;
    (shifted - ROUND_TO_INTEGER, shifted.to_bits() as u32 as i32)
}

/// The polynomial Σ cᵢ zⁱ by Estrin's scheme: pairs cᵢ + cᵢ₊₁ z, then pairs of those in z², and so on, so that the
/// chain of dependent operations has the depth log₂ N instead of the N steps of Horner's scheme; the operations of one
/// level are independent and run in parallel.
///
/// Decision: Estrin, against Horner's scheme, whose rounding is a little smaller but whose latency in a polynomial of
/// degree 7 was most of the arctangent. The terms decrease so fast that the order of the additions changes the result by
/// a fraction of a unit in the last place.
#[inline(always)]
fn polynomial<const N: usize>(z: f64, coefficients: &[f64; N]) -> f64 {
    let mut v = *coefficients;
    let mut n = N;
    let mut power = z;
    while n > 1 {
        let half = n.div_ceil(2);
        for j in 0..half {
            v[j] = if 2 * j + 1 < n {
                v[2 * j] + v[2 * j + 1] * power
            } else {
                v[2 * j]
            };
        }
        n = half;
        power *= power;
    }
    v[0]
}

/// The accuracy every polynomial of the elementary functions keeps relative to the result it enters: 2⁻⁵⁶, an eighth
/// of a unit in the last place, below the rounding of the evaluation itself. The polynomials are economized to it
/// ([`economize`]), each checked at compile time.
const POLYNOMIAL_ACCURACY: f64 = 1.0 / 72_057_594_037_927_936.0;

/// The roundings a term cₖ zᵏ of a polynomial of six coefficients passes through in [`polynomial`] (Estrin's scheme),
/// at most, with the rounding of the coefficient itself: the last, c₅ z, is a product, a sum with c₄, a product with
/// z⁴ (itself rounded three times: z², then its square), and two more sums; one more for the half unit of the stored
/// coefficient. So the evaluation errs by at most this many units u = 2⁻⁵³ times Σ |cₖ zᵏ|, to the first order in u.
/// Follows from the scheme; a polynomial of five coefficients passes through fewer.
const ESTRIN_ROUNDINGS: f64 = 8.0;

/// A bound of the condition of the polynomial Σ cₖ zᵏ over z ∈ [0, `reach`]: Σ |cₖ| reachᵏ, which bounds Σ |cₖ zᵏ|,
/// over |c₀| − Σₖ₌₁ |cₖ| reachᵏ, which bounds |Σ cₖ zᵏ| from below; ∞ where that is not positive. The error of an
/// evaluation relative to the value is at most [`ESTRIN_ROUNDINGS`] units times it. For the derivations of the error
/// bounds of the functions, checked where their polynomials are defined.
const fn condition<const N: usize>(coefficients: &[f64; N], reach: f64) -> f64 {
    let mut rest = 0.0;
    let mut power = 1.0;
    let mut k = 1;
    while k < N {
        power *= reach;
        rest += coefficients[k].abs() * power;
        k += 1;
    }
    let least = coefficients[0].abs() - rest;
    if least <= 0.0 {
        f64::INFINITY
    } else {
        (coefficients[0].abs() + rest) / least
    }
}

/// The product of two double-doubles as a double-double, normalized.
///
/// # Preconditions
/// As for the exact product of the leading parts.
#[inline]
const fn mul_double(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let (p, e) = crate::exact::two_product(a.0, b.0);
    crate::exact::fast_two_sum(p, e + (a.0 * b.1 + a.1 * b.0))
}

/// A double-double divided by a positive `f64` d, as a double-double: the quotient corrected by its residual.
const fn divide_double(a: (f64, f64), d: f64) -> (f64, f64) {
    let q = a.0 / d;
    let (p, pe) = crate::exact::two_product(q, d);
    crate::exact::fast_two_sum(q, (((a.0 - p) - pe) + a.1) / d)
}

/// The coefficients sₖ (−1)^(⌊n/2⌋) / n! for n = `first`, `first` + 2, … as double-doubles, with sₖ the sign of
/// order n: those of the Taylor series of sine (`first` odd) or cosine (`first` even) from that order on.
const fn alternating_inverse_factorials_double<const N: usize>(first: u64) -> [(f64, f64); N] {
    let mut out = [(0.0, 0.0); N];
    let mut inverse = (1.0, 0.0);
    let mut n = 1;
    while n < first {
        n += 1;
        inverse = divide_double(inverse, n as f64);
    }
    let mut i = 0;
    while i < N {
        let order = first + 2 * i as u64;
        while n < order {
            n += 1;
            inverse = divide_double(inverse, n as f64);
        }
        out[i] = if (order / 2).is_multiple_of(2) {
            inverse
        } else {
            (-inverse.0, -inverse.1)
        };
        i += 1;
    }
    out
}

/// The sum of two double-doubles as a double-double, normalized.
#[inline]
const fn add_double(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let (s, e) = crate::exact::two_sum(a.0, b.0);
    crate::exact::fast_two_sum(s, e + (a.1 + b.1))
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod bound_tests;
