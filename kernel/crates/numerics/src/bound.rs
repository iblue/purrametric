//! Rounding outward: the one place where the arithmetic of enclosures and bounds is rounded away from the exact
//! result, so that what a computed bound claims holds for the exact quantity, not only in exact arithmetic.
//!
//! A basic operation of IEEE 754 rounds to the nearest number, so the exact result lies within half a spacing of the
//! numbers of the rounded one, and in particular between its neighbours below and above: [`f64::next_down`] of the
//! rounded result is a lower bound of the exact one, [`f64::next_up`] an upper bound. That is all this module does: the
//! rounded result moved one step outward where it may differ from the exact one. A sum knows whether and which way it
//! rounded (its error from the two-sum of [`crate::exact`], six operations): an exact sum stays as it is, so that a
//! constant 0 stays 0 through every formula that adds it and the difference of two nearby numbers, exact by the lemma
//! of Sterbenz and frequent in geometry (a box about a point on a plane of the model), does not reach beyond the plane.
//! A product or a quotient steps unless it is exact by a case it knows (a factor 0, a factor a power of two such as ±1
//! or a half with a normal product, a quotient of 0 or by an infinite divisor). Overflow is covered as well: a sum that
//! rounds to ∞ has its lower bound at the largest finite number. The steps are the bits of the number counted up or
//! down: deterministic like the basic operations, with no change of the rounding mode, which WebAssembly does not have.
//!
//! The functions here are the primitives of [`crate::Range`] (both ends) and of the two bound types: [`UpperBound`]
//! for quantities bounded from above (bounds of derivatives, of deviations, Lipschitz constants), [`LowerBound`] for
//! quantities bounded from below (the least length of a normal). Each operation of the types rounds in the direction
//! that keeps its claim: a sum of upper bounds up, an upper bound subtracted from a lower bound down.
//!
//! Comparisons with operators: the cases of exact operations, against 0 and ∞, each exactly.

use std::ops::{Add, Mul};

use crate::exact::two_sum;
use crate::range::{Range, dot_of_ranges};
use crate::vector::Vec3;

/// a + b rounded toward −∞: at most the exact sum. The rounding of the sum, from the two-sum, says whether and which
/// way it rounded: an exact sum (a summand 0, the difference of nearby numbers) stays as it is, one rounded down as
/// well, one rounded up goes a step down. A sum with an infinite operand or one that overflows steps down.
///
/// # Preconditions
/// No infinite operands of opposite sign.
///
/// # Cost
/// The six operations of the two-sum and some five on bits ([`round_sums`]).
#[inline]
pub(crate) fn sum_down(a: f64, b: f64) -> f64 {
    match round_sums([a], [b]) {
        Some(([down], _)) => down,
        None => (a + b).next_down(),
    }
}

/// a + b rounded toward +∞: at least the exact sum, as [`sum_down`] the other way.
///
/// # Preconditions
/// No infinite operands of opposite sign.
///
/// # Cost
/// As [`sum_down`].
#[inline]
pub(crate) fn sum_up(a: f64, b: f64) -> f64 {
    match round_sums([a], [b]) {
        Some((_, [up])) => up,
        None => (a + b).next_up(),
    }
}

/// (a + b rounded toward −∞, c + d rounded toward +∞), the ends of a sum of two ranges [a, c] and [b, d]: [`sum_down`]
/// and [`sum_up`] at once, in the lanes of one vector.
///
/// # Preconditions
/// No infinite operands of opposite sign in a sum.
///
/// # Cost
/// As one [`sum_down`] where the platform has vectors of two numbers.
#[inline]
pub(crate) fn sums_outward([a, c]: [f64; 2], [b, d]: [f64; 2]) -> (f64, f64) {
    match round_sums([a, c], [b, d]) {
        Some((down, up)) => (down[0], up[1]),
        None => (sum_down(a, b), sum_up(c, d)),
    }
}

/// a + b and c + d, both rounded toward +∞: [`sum_up`] twice at once, in the lanes of one vector.
///
/// # Preconditions
/// No infinite operands of opposite sign in a sum.
///
/// # Cost
/// As one [`sum_up`] where the platform has vectors of two numbers.
#[inline]
pub(crate) fn sums_up([a, c]: [f64; 2], [b, d]: [f64; 2]) -> [f64; 2] {
    match round_sums([a, c], [b, d]) {
        Some((_, up)) => up,
        None => [sum_up(a, b), sum_up(c, d)],
    }
}

/// The sums `a[i]` + `b[i]` rounded toward −∞ and toward +∞, as [`sum_down`] and [`sum_up`] say. Nothing where one of them
/// is infinite: its rounding leaves no error to tell by.
///
/// # Preconditions
/// No infinite operands of opposite sign in a sum.
///
/// # Cost
/// L two-sums and some five operations on bits for each, side by side in the lanes of a vector where the platform has
/// them. The only branch is that to nothing: which way a sum rounds is as good as random, so it is an operand.
#[inline]
fn round_sums<const L: usize>(a: [f64; L], b: [f64; L]) -> Option<([f64; L], [f64; L])> {
    let sums: [(f64, f64); L] = std::array::from_fn(|i| two_sum(a[i], b[i]));
    if sums.iter().fold(0.0, |all, (_, error)| all + error).is_nan() {
        return None;
    }
    // A sum that rounded is a normal number, the only kind the step is for.
    let bits = sums.map(|(sum, _)| sum.to_bits());
    Some((
        std::array::from_fn(|i| f64::from_bits(bits[i].wrapping_sub(outward_step(bits[i], sign(sums[i].1 + 0.0))))),
        std::array::from_fn(|i| f64::from_bits(bits[i].wrapping_add(outward_step(bits[i], sign(0.0 - sums[i].1))))),
    ))
}

/// a · b rounded outward, as (toward −∞, toward +∞): 0 where a factor is 0, also against an infinite one, and the
/// product itself where a factor is a power of two (±1 among them) and the product a normal number; otherwise the rounded product a step down and a step up. One product and one test of
/// exactness for both ends.
///
/// # Preconditions
/// Neither is NaN.
///
/// # Cost
/// A product and some ten operations on bits ([`round_products`]).
#[inline]
pub(crate) fn product_outward(a: f64, b: f64) -> (f64, f64) {
    match round_products([a], [b]) {
        Some(([down], [up])) => (down, up),
        None => product_outward_at_the_limits(a, b),
    }
}

/// [`product_outward`] of factors whose product is no normal number: it underflows, overflows or has an infinite factor,
/// and is not taken as exact unless a factor is 0.
#[cold]
#[inline(never)]
fn product_outward_at_the_limits(a: f64, b: f64) -> (f64, f64) {
    if a == 0.0 || b == 0.0 {
        return (0.0, 0.0);
    }
    let product = a * b;
    (product.next_down(), product.next_up())
}

/// (a · b rounded toward −∞, c · d rounded toward +∞), the ends of a product of two ranges whose corners are known: each
/// as [`product_outward`] rounds it, both at once in the lanes of one vector.
///
/// # Preconditions
/// No factor is NaN.
///
/// # Cost
/// As one [`product_outward`] where the platform has vectors of two numbers.
#[inline]
pub(crate) fn products_outward([a, c]: [f64; 2], [b, d]: [f64; 2]) -> (f64, f64) {
    match round_products([a, c], [b, d]) {
        Some((down, up)) => (down[0], up[1]),
        None => (product_outward(a, b).0, product_outward(c, d).1),
    }
}

/// The least of the products `a · factor` and `b · factor` rounded toward −∞ and the greatest rounded toward +∞, each as
/// [`product_outward`] rounds it.
///
/// # Preconditions
/// No factor is NaN.
///
/// # Cost
/// As [`products_outward`], and two comparisons.
#[inline]
pub(crate) fn hull_of_scaled(ends: [f64; 2], factor: f64) -> (f64, f64) {
    let (down, up) = round_products(ends, [factor; 2]).unwrap_or_else(|| {
        let [a, b] = ends.map(|end| product_outward(end, factor));
        ([a.0, b.0], [a.1, b.1])
    });
    (
        if down[1] < down[0] { down[1] } else { down[0] },
        if up[1] > up[0] { up[1] } else { up[0] },
    )
}

/// The products `a[i]` · `b[i]` rounded toward −∞ and toward +∞ as [`product_outward`] rounds them. Nothing where one of
/// them is no normal number though neither of its factors is 0: it underflows, overflows or has an infinite factor.
///
/// # Preconditions
/// No factor is NaN.
///
/// # Cost
/// L products and some ten operations on bits for each, side by side in the lanes of a vector where the platform has
/// them. The only branch is that to nothing: zeros, signs and exact products, which change from call to call, are
/// operands.
#[inline]
fn round_products<const L: usize>(a: [f64; L], b: [f64; L]) -> Option<([f64; L], [f64; L])> {
    let products: [f64; L] = std::array::from_fn(|i| a[i] * b[i]);
    let mut limits = false;
    for i in 0..L {
        let magnitude = products[i].abs();
        // Not finite: infinite, or NaN of 0 and an infinite factor.
        limits |= !magnitude.is_finite() | ((magnitude < f64::MIN_POSITIVE) & (a[i] != 0.0) & (b[i] != 0.0));
    }
    if limits {
        return None;
    }
    // A factor without a fraction is a power of two or 0, as none is infinite and a subnormal number has a fraction: its
    // product is exact.
    let bits = products.map(f64::to_bits);
    let steps: [u64; L] = std::array::from_fn(|i| outward_step(bits[i], has_fraction(a[i]) & has_fraction(b[i])));
    // The sum with 0 makes a −0 a 0 and leaves every other number.
    Some((
        std::array::from_fn(|i| f64::from_bits(bits[i].wrapping_sub(steps[i])) + 0.0),
        std::array::from_fn(|i| f64::from_bits(bits[i].wrapping_add(steps[i])) + 0.0),
    ))
}

/// What the bits of a normal number go up by for `count` steps to the numbers above it, and down by for the steps below:
/// `count` for a positive number and −`count` for a negative one, whose bits count its magnitude.
///
/// # Preconditions
/// `count` is 0 or 1.
#[inline]
fn outward_step(bits: u64, count: u64) -> u64 {
    let negative = bits >> SIGN_PLACE;
    count.wrapping_sub((count & negative) << 1)
}

/// 1 where the sign of `x` is set, 0 where it is not: whether x < 0, for a number that is not −0, as an operand. A choice
/// that changes from call to call costs a branch guessed wrong more than the operation it chooses.
#[inline]
fn sign(x: f64) -> u64 {
    x.to_bits() >> SIGN_PLACE
}

/// 1 where the significand of `x` has bits besides its leading one, 0 where it has none (a power of two, 0, ∞), as an
/// operand like [`sign`]: the carry of the fraction plus the largest fraction.
#[inline]
fn has_fraction(x: f64) -> u64 {
    ((x.to_bits() & FRACTION_BITS) + FRACTION_BITS) >> (f64::MANTISSA_DIGITS - 1)
}

/// The place of the sign in the bits of an `f64`, the highest of them. Follows from the format.
const SIGN_PLACE: u32 = u64::BITS - 1;

/// a · b rounded toward +∞ ([`product_outward`]).
///
/// # Preconditions
/// Neither is NaN.
#[inline]
pub(crate) fn product_up(a: f64, b: f64) -> f64 {
    product_outward(a, b).1
}

/// a · b rounded toward −∞ ([`product_outward`]).
///
/// # Preconditions
/// Neither is NaN.
#[inline]
pub(crate) fn product_down(a: f64, b: f64) -> f64 {
    product_outward(a, b).0
}

/// The bits of the fraction of an `f64`, without its hidden bit. Follows from the format.
const FRACTION_BITS: u64 = (1 << (f64::MANTISSA_DIGITS - 1)) - 1;

/// a / b rounded outward, as (toward −∞, toward +∞); exactly 0 for a = 0 or an infinite divisor of a finite a. NaN
/// for two infinite operands, which have no quotient.
///
/// # Preconditions
/// b ≠ 0; neither is NaN.
#[inline]
pub(crate) fn quotient_outward(a: f64, b: f64) -> (f64, f64) {
    let quotient = a / b;
    if a == 0.0 || (b.is_infinite() && a.is_finite()) {
        (quotient, quotient)
    } else {
        (quotient.next_down(), quotient.next_up())
    }
}

/// a / b rounded toward −∞ ([`quotient_outward`]).
///
/// # Preconditions
/// b ≠ 0; not both infinite; neither is NaN.
#[inline]
pub(crate) fn quotient_down(a: f64, b: f64) -> f64 {
    quotient_outward(a, b).0
}

/// a / b rounded toward +∞ ([`quotient_outward`]).
///
/// # Preconditions
/// b ≠ 0; not both infinite; neither is NaN.
#[inline]
pub(crate) fn quotient_up(a: f64, b: f64) -> f64 {
    quotient_outward(a, b).1
}

/// True if `root` is the exact square root of `a`: 0 and ∞, and a root whose square is `a` without a rounding (the
/// square of a perfect square, e.g. the length 1 of a unit vector along an axis). The exact product of the root with
/// itself by its two-product, its error 0 and its value `a`, where the two-product is exact: for a within
/// [[`EXACT_SQUARE_MIN`], [`EXACT_SQUARE_MAX`]]; beyond, no root is taken as exact.
#[inline]
fn exact_root(a: f64, root: f64) -> bool {
    if a == 0.0 || a.is_infinite() {
        return true;
    }
    if !(EXACT_SQUARE_MIN..=EXACT_SQUARE_MAX).contains(&a) {
        return false;
    }
    let (square, error) = crate::exact::two_product(root, root);
    square == a && error == 0.0
}

/// The least square whose exactness [`exact_root`] reads from a two-product: 2⁻⁹⁶⁰, above the 2⁻⁹⁶⁹ below which the
/// error of a product falls among the subnormal numbers. Follows from the precondition of the two-product.
const EXACT_SQUARE_MIN: f64 = crate::math::power_of_two(-960);

/// The largest such square: 2⁹⁹⁰, its root below the 2⁹⁹⁶ of the precondition of the two-product. Follows from it.
const EXACT_SQUARE_MAX: f64 = crate::math::power_of_two(990);

/// √a rounded toward −∞, exact where the root is ([`exact_root`]).
///
/// # Preconditions
/// a ≥ 0.
#[inline]
pub(crate) fn root_down(a: f64) -> f64 {
    let root = crate::math::sqrt(a);
    if exact_root(a, root) { root } else { root.next_down() }
}

/// √a rounded toward +∞, exact where the root is ([`exact_root`]).
///
/// # Preconditions
/// a ≥ 0.
#[inline]
pub(crate) fn root_up(a: f64) -> f64 {
    let root = crate::math::sqrt(a);
    if exact_root(a, root) { root } else { root.next_up() }
}

/// The number above π: the `f64` nearest π lies below it. An upper bound of every angle.
const PI_ABOVE: f64 = std::f64::consts::PI.next_up();

/// The number above π/2: the `f64` nearest π/2 lies below it.
const HALF_PI_ABOVE: f64 = std::f64::consts::FRAC_PI_2.next_up();

/// `x` stepped `steps` numbers toward −∞ (0 steps: `x` itself); −∞ stays.
#[inline]
pub(crate) fn stepped_down(x: f64, steps: u32) -> f64 {
    (0..steps).fold(x, |y, _| y.next_down())
}

/// `x` stepped `steps` numbers toward +∞ (0 steps: `x` itself); +∞ stays.
#[inline]
pub(crate) fn stepped_up(x: f64, steps: u32) -> f64 {
    (0..steps).fold(x, |y, _| y.next_up())
}

/// The range of the exact values within `ulps` units in the last place of themselves from the computed `value` of a
/// function with that error bound ([`crate::SIN_COS_ERROR_ULPS`] and its kin): `value` stepped 2 · `ulps` numbers each
/// way. Twice, because the bound counts in units of the exact value, which lie at most one binade above the computed
/// one (a unit at most twice that of `value`); every step toward the exact value is at least half a unit of it.
///
/// # Preconditions
/// `value` is not NaN.
///
/// # Cost
/// 4 · `ulps` steps.
#[inline]
pub(crate) fn within_ulps(value: f64, ulps: u32) -> (f64, f64) {
    (stepped_down(value, 2 * ulps), stepped_up(value, 2 * ulps))
}

/// An upper bound of a quantity that is not negative, computed with every operation rounded up, so that it bounds the
/// exact quantity the formula stands for, not only its value in exact arithmetic: e.g. a bound of a higher derivative,
/// the deviation of an approximation, a Lipschitz constant.
///
/// # Invariants
/// The value is not negative and not NaN; ∞ where nothing bounds the quantity. Established by [`UpperBound::new`],
/// which asserts it, and kept by every operation, each of which rounds its result up.
///
/// # Cost
/// 8 bytes, `Copy`; an operation is the operation of `f64` and a step to the next number.
///
/// # Examples
/// ```
/// use pm_numerics::UpperBound;
///
/// // 0.1 · 3 rounds down; the bound lies a step above it, above the exact product of the numbers as stored.
/// let product = UpperBound::new(0.1) * UpperBound::new(3.0);
/// assert!(product.value() > 0.1 * 3.0);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UpperBound(f64);

impl UpperBound {
    /// The bound 0: the quantity vanishes.
    pub const ZERO: UpperBound = UpperBound(0.0);

    /// No bound.
    pub const INFINITY: UpperBound = UpperBound(f64::INFINITY);

    /// π rounded up: a bound of every angle between two directions, which the `f64` nearest π is not.
    pub const HALF_TURN: UpperBound = UpperBound(PI_ABOVE);

    /// The number `value` as an upper bound, exactly as it stands: a bound that needed no rounding (a stored bound, the
    /// magnitude of an end of a range, a constant).
    ///
    /// # Preconditions
    /// `value` ≥ 0 and not NaN.
    #[inline]
    pub fn new(value: f64) -> UpperBound {
        assert!(
            value >= 0.0,
            "an upper bound of a magnitude is not negative, got {value}"
        );
        UpperBound(value)
    }

    /// The bound as a number.
    #[inline]
    pub fn value(self) -> f64 {
        self.0
    }

    /// The bound times a number that is not negative, as it stands, rounded up; 0 where either is 0.
    ///
    /// # Preconditions
    /// `factor` ≥ 0 and not NaN.
    #[inline]
    pub fn scaled(self, factor: f64) -> UpperBound {
        self * UpperBound::new(factor)
    }

    /// The bound over a lower bound of the divisor, rounded up: ∞ where the divisor is not proven positive.
    ///
    /// # Cost
    /// One division and a step.
    #[inline]
    pub fn over(self, divisor: LowerBound) -> UpperBound {
        if divisor.0 <= 0.0 {
            return UpperBound::INFINITY;
        }
        if self.0.is_infinite() && divisor.0.is_infinite() {
            return UpperBound::INFINITY;
        }
        UpperBound(quotient_up(self.0, divisor.0))
    }

    /// The square root, rounded up.
    #[inline]
    pub fn root(self) -> UpperBound {
        UpperBound(root_up(self.0))
    }

    /// The bound raised to the power `n`, by `n` − 1 products rounded up; 1 for n = 0.
    #[inline]
    pub fn power(self, n: usize) -> UpperBound {
        (0..n).fold(UpperBound(1.0), |p, _| p * self)
    }

    /// An upper bound of the angle atan2(y, x) ∈ [0, π] of a point whose height y ≥ 0 is at most `opposite` and whose
    /// abscissa x is at least `adjacent`: the angle grows with y and falls with x where x ≥ 0, so it is at most that of
    /// (`adjacent`, `opposite`), computed by [`crate::atan2`] and stepped up by twice its error bound
    /// ([`crate::ATAN2_ERROR_ULPS`], in units of the exact angle, whose unit is at most twice that of the computed one
    /// within a few units of it); π where `adjacent` is negative, where the angle may reach π.
    ///
    /// # Cost
    /// An arctangent and a few steps.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{LowerBound, UpperBound};
    ///
    /// let angle = UpperBound::angle(UpperBound::new(1.0), LowerBound::new(1.0));
    /// assert!(angle.value() >= std::f64::consts::FRAC_PI_4);
    /// ```
    pub fn angle(opposite: UpperBound, adjacent: LowerBound) -> UpperBound {
        if adjacent.0 < 0.0 {
            return UpperBound(PI_ABOVE);
        }
        let angle = crate::math::atan2(opposite.0, adjacent.0);
        UpperBound(within_ulps(angle, crate::math::ATAN2_ERROR_ULPS).1)
    }

    /// An upper bound of arcsin x ∈ [0, π/2] for every x ≥ 0 up to the bound `sine`: the arcsine grows with x, so it
    /// is at most that of the bound, computed by [`crate::asin`] and stepped up by its error bound
    /// ([`crate::ASIN_ERROR_ULPS`], as in [`UpperBound::angle`]); π/2 where the bound reaches 1. E.g. the half angle
    /// of the cone of the chords of a circle of a given length.
    ///
    /// # Cost
    /// An arcsine and a few steps.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::UpperBound;
    ///
    /// assert!(UpperBound::arcsine(UpperBound::new(0.5)).value() >= std::f64::consts::FRAC_PI_6);
    /// assert!(UpperBound::arcsine(UpperBound::new(2.0)).value() > std::f64::consts::FRAC_PI_2);
    /// ```
    pub fn arcsine(sine: UpperBound) -> UpperBound {
        if sine.0 >= 1.0 {
            return UpperBound(HALF_PI_ABOVE);
        }
        UpperBound(within_ulps(crate::math::asin(sine.0), crate::math::ASIN_ERROR_ULPS).1)
    }

    /// True if the bound is a number, not ∞: the quantity is bounded.
    #[inline]
    pub fn is_finite(self) -> bool {
        self.0.is_finite()
    }

    /// The larger of two bounds: both quantities, or the larger one, lie below it. Exact.
    #[inline]
    pub fn larger(self, other: UpperBound) -> UpperBound {
        if other.0 > self.0 { other } else { self }
    }

    /// The smaller of two bounds of the same quantity: both hold, so the smaller does. Exact.
    #[inline]
    pub fn smaller(self, other: UpperBound) -> UpperBound {
        if other.0 < self.0 { other } else { self }
    }

    /// An upper bound of the length |v| of the vector `v` as it stands: [`UpperBound::length_over`] its coordinates,
    /// exactly 0 for the zero vector.
    ///
    /// # Preconditions
    /// No coordinate is NaN.
    ///
    /// # Cost
    /// Three products, two sums, a square root and six steps.
    #[inline]
    pub fn length(v: Vec3) -> UpperBound {
        UpperBound::length_over(Range::coordinates_of(v))
    }

    /// An upper bound of the magnitude |a − b| of the difference of the numbers `a` and `b` as they stand: the
    /// difference rounded to the nearest lies within half a spacing of the exact one, so its magnitude one step up
    /// bounds it; a difference that rounds to 0 is exactly 0.
    ///
    /// # Preconditions
    /// Neither is NaN; not a difference of infinities of the same sign.
    ///
    /// # Cost
    /// A subtraction and a step, no branch on the data but the test for 0.
    #[inline]
    pub fn apart(a: f64, b: f64) -> UpperBound {
        let d = (a - b).abs();
        UpperBound(if d == 0.0 { 0.0 } else { d.next_up() })
    }

    /// An upper bound of the distance |a − b| of the points `a` and `b` as they stand: each difference as
    /// [`UpperBound::apart`], then as [`UpperBound::length`].
    ///
    /// # Preconditions
    /// No coordinate is NaN; no difference of opposite infinities.
    #[inline]
    pub fn distance(a: Vec3, b: Vec3) -> UpperBound {
        let difference = |x: f64, y: f64| UpperBound::apart(x, y).value();
        UpperBound::length(Vec3::new(
            difference(a.x, b.x),
            difference(a.y, b.y),
            difference(a.z, b.z),
        ))
    }

    /// An upper bound of |v| for every vector v of D coordinates that lie in `ranges`: the largest magnitudes of the
    /// coordinates, squared, summed and rooted, each rounded up by a step (the terms are not negative, so no step is
    /// lost to a sign); exactly the magnitude where at most one coordinate is not 0 (a vector along an axis), and 0
    /// where every range is the point 0. E.g. a vector of space (D = 3), or the pair of the axes of a circle (D = 6).
    ///
    /// # Cost
    /// D products, D − 1 sums, a square root and 2D steps.
    #[inline]
    pub fn length_over<const D: usize>(ranges: [Range; D]) -> UpperBound {
        UpperBound::longest_over([ranges])
    }

    /// The largest of the bounds [`UpperBound::length_over`] of `vectors`, 0 without any: the same number, bit for bit,
    /// with a single square root, as the largest square has the largest root.
    ///
    /// # Cost
    /// Per vector D products, D sums and 2D steps, without a branch on the coordinates; one square root.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Range, UpperBound};
    ///
    /// let vector = |x: f64, y: f64| [Range::point(x), Range::point(y)];
    /// let vectors = [vector(3.0, 4.0), vector(0.0, 6.0), vector(1.0, 1.0)];
    /// assert_eq!(UpperBound::longest_over(vectors).value(), 6.0);
    /// ```
    #[inline]
    pub fn longest_over<const D: usize>(vectors: impl IntoIterator<Item = [Range; D]>) -> UpperBound {
        // The next number above one that is not negative and not NaN, `steps` of 0 or 1 up; an infinite one stays.
        let up = |x: f64, steps: u64| f64::from_bits(x.to_bits() + (steps & u64::from(x < f64::INFINITY)));
        // The largest magnitude of a vector along an axis, exact, and the largest sum of squares of the others.
        let (mut along, mut square) = (0.0, 0.0);
        for ranges in vectors {
            let (mut sum, mut largest, mut coordinates) = (0.0, 0.0, 0);
            for r in ranges {
                let (a, b) = (r.lo().abs(), r.hi().abs());
                let m = if b > a { b } else { a };
                // A coordinate 0 adds nothing and rounds nothing.
                let present = u64::from(m != 0.0);
                sum = up(sum + up(m * m, present), present);
                largest = if m > largest { m } else { largest };
                coordinates += present;
            }
            if coordinates > 1 {
                square = if sum > square { sum } else { square };
            } else {
                along = if largest > along { largest } else { along };
            }
        }
        if square == 0.0 {
            return UpperBound(along);
        }
        let root = crate::math::sqrt(square).next_up();
        UpperBound(if along > root { along } else { root })
    }

    /// An upper bound of the operator norm of every 3 × 3 matrix M whose columns lie in `columns` (`columns[j][i]`
    /// holds the entry in row i of column j): a b with |M x| ≤ b · |x| for every x. The square root of a bound of the
    /// largest eigenvalue of the Gram matrix G = Mᵀ M, whose entries are the dot products of the columns over ranges:
    /// the smaller of the bound of Gershgorin, the largest of G_ii + Σⱼ≠ᵢ |G_ij|, and the trace of G, the square of the
    /// Frobenius norm. For a rotation times a scale s, whose columns are orthogonal, the Gram matrix is s² I and the
    /// bound s, where the Frobenius norm is √3 · s; never above the trace, so never above the Frobenius norm of the
    /// ranges but for the rounding of the two (each rounded up, in its own order of operations).
    ///
    /// # Cost
    /// Six dot products of ranges (G is symmetric), some twenty operations rounded up and a square root.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Range, UpperBound};
    ///
    /// // A rotation by a quarter turn about z, scaled by 2: the norm 2, not the Frobenius norm 2√3.
    /// let p = |x: f64| Range::point(x);
    /// let columns = [[p(0.0), p(2.0), p(0.0)], [p(-2.0), p(0.0), p(0.0)], [p(0.0), p(0.0), p(2.0)]];
    /// let b = UpperBound::matrix_norm_over(columns).value();
    /// assert!(b >= 2.0 && b < 2.0 + 1e-12);
    /// ```
    pub fn matrix_norm_over(columns: [[Range; 3]; 3]) -> UpperBound {
        // The upper triangle with the diagonal, mirrored: G_ij = G_ji.
        let mut gram = [[Range::point(0.0); 3]; 3];
        for i in 0..3 {
            for j in i..3 {
                let entry = dot_of_ranges(columns[i], columns[j]);
                gram[i][j] = entry;
                gram[j][i] = entry;
            }
        }
        Self::matrix_norm_from_gram(gram)
    }

    /// Bound the operator norm of a matrix from ranges of the entries
    /// of its Gram matrix. In a family of matrices the dot products
    /// can vary much less than the coordinates of the columns.
    /// The square of the norm is at most the trace and also at most
    /// the largest absolute row sum. Keep the smaller upper bound.
    ///
    /// # Parameters
    /// - `gram` encloses all pairwise dot products of the N columns.
    ///
    /// # Returns
    /// An upper bound on the largest singular value of the original matrix.
    ///
    /// # Preconditions
    /// Each entry encloses that dot product of the columns of the
    /// same matrix. The Gram matrix itself is positive semidefinite.
    ///
    /// # Cost
    /// O(N²) operations and no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Range, UpperBound};
    ///
    /// let gram = [[4.0, 0.0], [0.0, 9.0]].map(|row| row.map(Range::point));
    /// let norm = UpperBound::matrix_norm_from_gram(gram);
    /// // Orthogonal columns of lengths two and three stretch any unit vector by at most three.
    /// assert!(norm.value() >= 3.0 && norm.value() < 4.0);
    /// ```
    pub fn matrix_norm_from_gram<const N: usize>(gram: [[Range; N]; N]) -> UpperBound {
        // The diagonal of G is a sum of squares, so its upper ends are not negative.
        let diagonal = |i: usize| UpperBound(gram[i][i].hi().max(0.0));
        let gershgorin = (0..N)
            .map(|i| {
                (0..N)
                    .filter(|&j| j != i)
                    .fold(diagonal(i), |sum, j| sum + UpperBound(gram[i][j].largest_magnitude()))
            })
            .fold(UpperBound::ZERO, UpperBound::larger);
        let trace = (0..N).map(diagonal).fold(UpperBound::ZERO, std::ops::Add::add);
        gershgorin.smaller(trace).root()
    }
}

impl Add for UpperBound {
    type Output = UpperBound;

    /// The sum, rounded up.
    #[inline]
    fn add(self, other: UpperBound) -> UpperBound {
        UpperBound(sum_up(self.0, other.0))
    }
}

impl Mul for UpperBound {
    type Output = UpperBound;

    /// The product, rounded up; 0 where either is 0, also against ∞ (a quantity that vanishes adds nothing, however
    /// large its factor may be).
    #[inline]
    fn mul(self, other: UpperBound) -> UpperBound {
        UpperBound(product_up(self.0, other.0))
    }
}

impl std::iter::Sum for UpperBound {
    /// The sum in the order of the iterator, each partial sum rounded up; 0 without a term.
    fn sum<I: Iterator<Item = UpperBound>>(terms: I) -> UpperBound {
        terms.fold(UpperBound::ZERO, |sum, term| sum + term)
    }
}

/// A lower bound of a quantity that is not negative, computed with every operation rounded down, so that the exact
/// quantity lies above it, not only its value in exact arithmetic: e.g. the least length of the normal of a surface
/// over a region, which at a pole loses its digits by cancellation. A lower bound of 0 or less says nothing.
///
/// # Invariants
/// The value is not NaN and not +∞. Established by [`LowerBound::new`], which asserts it, and kept by every operation,
/// each of which rounds its result down.
///
/// # Cost
/// 8 bytes, `Copy`; an operation is the operation of `f64` and a step to the next number.
///
/// # Examples
/// ```
/// use pm_numerics::{LowerBound, UpperBound};
///
/// // A length of at least 1 less a change of at most 0.25.
/// let least = LowerBound::new(1.0).minus(UpperBound::new(0.25));
/// assert!(least.value() <= 0.75);
/// assert!(least.exceeds(UpperBound::new(0.5)));
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LowerBound(f64);

impl LowerBound {
    /// The bound 0, which says nothing about a quantity that is not negative.
    pub const ZERO: LowerBound = LowerBound(0.0);

    /// The number `value` as a lower bound, exactly as it stands.
    ///
    /// # Preconditions
    /// `value` is not NaN and not +∞.
    #[inline]
    pub fn new(value: f64) -> LowerBound {
        assert!(value < f64::INFINITY, "a lower bound is a number below +∞, got {value}");
        LowerBound(value)
    }

    /// The bound as a number.
    #[inline]
    pub fn value(self) -> f64 {
        self.0
    }

    /// The smaller lower bound holds for both quantities, including
    /// the minimum over two adjoining intervals. Selection is exact.
    ///
    /// # Cost
    /// One comparison.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::LowerBound;
    /// let a = LowerBound::new(-1.0);
    /// assert_eq!(a.smaller(LowerBound::ZERO), a);
    /// ```
    #[inline]
    pub fn smaller(self, other: LowerBound) -> LowerBound {
        if other.0 < self.0 { other } else { self }
    }

    /// The bound less an upper bound of what is subtracted, rounded down: a lower bound of the difference.
    #[inline]
    pub fn minus(self, other: UpperBound) -> LowerBound {
        if other.0.is_infinite() {
            return LowerBound(f64::NEG_INFINITY);
        }
        LowerBound(sum_down(self.0, -other.0))
    }

    /// The product of two lower bounds of quantities that are not negative, rounded down; 0 where either says
    /// nothing (is not positive).
    #[inline]
    pub fn times(self, other: LowerBound) -> LowerBound {
        if self.0 <= 0.0 || other.0 <= 0.0 {
            return LowerBound::ZERO;
        }
        LowerBound(product_down(self.0, other.0))
    }

    /// The square root, rounded down; 0 where the bound says nothing.
    #[inline]
    pub fn root(self) -> LowerBound {
        if self.0 <= 0.0 {
            return LowerBound::ZERO;
        }
        LowerBound(root_down(self.0))
    }

    /// True if the bound lies strictly above the upper bound `other`: the quantity bounded from below surely exceeds the
    /// one bounded from above. A tie decides nothing.
    #[inline]
    pub fn exceeds(self, other: UpperBound) -> bool {
        self.0 > other.0
    }

    /// A lower bound of |v| for every vector v of D coordinates that lie in `ranges`: per coordinate its least
    /// magnitude (0 where the range holds 0), squared, summed and rooted, each rounded down.
    ///
    /// # Cost
    /// D products, D − 1 sums, a square root and 2D steps.
    #[inline]
    pub fn length_over<const D: usize>(ranges: [Range; D]) -> LowerBound {
        let sum = ranges.iter().fold(0.0, |sum, r| {
            let least = r.distance_to(0.0);
            sum_down(sum, product_down(least, least))
        });
        LowerBound(root_down(sum.max(0.0)))
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// [`product_outward`] by its definition with branches: 0 where a factor is 0, the product where it is exact,
    /// else a step down and a step up.
    pub(crate) fn product_outward_by_branches(a: f64, b: f64) -> (f64, f64) {
        if a == 0.0 || b == 0.0 {
            return (0.0, 0.0);
        }
        let product = a * b;
        let power_of_two = |x: f64| x.is_normal() && x.to_bits() & FRACTION_BITS == 0;
        if product.is_normal() && (power_of_two(a) || power_of_two(b)) {
            (product, product)
        } else {
            (product.next_down(), product.next_up())
        }
    }

    /// Numbers of every kind for the comparisons bit for bit: zeros of both signs, the extremes of the normal and the
    /// subnormal numbers, powers of two, infinities and NaN, and pseudo-random ones of every exponent.
    pub(crate) fn special_and_random(count: usize) -> Vec<f64> {
        let mut out = vec![
            0.0,
            -0.0,
            1.0,
            -1.0,
            2.0,
            0.5,
            -0.25,
            f64::MIN_POSITIVE,
            -f64::MIN_POSITIVE,
            f64::MIN_POSITIVE / 4.0,
            -f64::MIN_POSITIVE / 8.0,
            f64::from_bits(1),
            -f64::from_bits(1),
            f64::MAX,
            -f64::MAX,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NAN,
            0.1,
            -3.0,
            1e300,
            -1e-300,
        ];
        let mut state: u64 = 0x9e37_79b9_7f4a_7c15;
        for _ in 0..count {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            out.push(f64::from_bits(state));
            out.push((state % 2001) as f64 / 1000.0 - 1.0);
        }
        out
    }

    #[test]
    fn the_bound_of_a_difference_holds_the_exact_one() {
        let pairs = [
            (0.1, 0.3),
            (1.0, 1.0 - f64::EPSILON / 2.0),
            (1e300, -1e300),
            (f64::MIN_POSITIVE, 3.0 * f64::MIN_POSITIVE),
            (1e-310, -2e-310),
            (2.5, 2.5),
            (-0.0, 0.0),
            (1.0 / 3.0, -2.0 / 3.0),
        ];
        for (a, b) in pairs {
            let bound = UpperBound::apart(a, b).value();
            assert_eq!(bound, UpperBound::apart(b, a).value(), "symmetric");
            // The exact difference is the rounded one plus its rounding error (two-sum), which the step covers.
            let (rounded, error) = crate::exact::two_sum(a, -b);
            assert!(
                rounded.abs() <= bound && error.abs() <= bound - rounded.abs(),
                "{a} − {b}"
            );
        }
        assert_eq!(UpperBound::apart(2.5, 2.5), UpperBound::ZERO);
        assert_eq!(UpperBound::apart(1.0, 0.5).value(), 0.5f64.next_up());
    }

    /// a + b rounded outward by the definition with branches: the rounded sum, a step down where it was rounded up and a
    /// step up where it was rounded down; both steps where an infinite sum leaves no error to tell.
    fn sum_outward_by_branches(a: f64, b: f64) -> (f64, f64) {
        let (sum, error) = two_sum(a, b);
        let unknown = error.is_nan();
        (
            if unknown || error < 0.0 { sum.next_down() } else { sum },
            if unknown || error > 0.0 { sum.next_up() } else { sum },
        )
    }

    /// [`UpperBound::length_over`] by its definition with branches.
    fn length_by_branches(ranges: [Range; 3]) -> f64 {
        let magnitudes = ranges.map(|r| r.largest_magnitude());
        let present: Vec<f64> = magnitudes.into_iter().filter(|&m| m != 0.0).collect();
        match present[..] {
            [] => 0.0,
            [single] => single,
            _ => {
                let sum = present
                    .iter()
                    .fold(0.0, |sum: f64, m| (sum + (m * m).next_up()).next_up());
                crate::math::sqrt(sum).next_up()
            }
        }
    }

    #[test]
    fn the_longest_of_vectors_is_the_largest_of_their_lengths_by_branches_bit_for_bit() {
        let numbers: Vec<f64> = special_and_random(300).into_iter().filter(|x| !x.is_nan()).collect();
        let range = |k: usize| {
            let (a, b) = (numbers[k % numbers.len()], numbers[(7 * k + 3) % numbers.len()]);
            if k.is_multiple_of(3) {
                Range::point(0.0)
            } else if k.is_multiple_of(4) {
                Range::point(a)
            } else {
                Range::new(a.min(b), a.max(b))
            }
        };
        let vectors: Vec<[Range; 3]> = (0..4000)
            .map(|k| [range(k), range(5 * k + 1), range(11 * k + 2)])
            .collect();
        for vector in &vectors {
            let (length, reference) = (UpperBound::length_over(*vector).value(), length_by_branches(*vector));
            assert_eq!(length.to_bits(), reference.to_bits(), "{vector:?}");
        }
        // Finite ones too, whose largest is not ∞.
        for some in vectors.chunks(5) {
            let longest = UpperBound::longest_over(some.iter().copied()).value();
            let reference = some.iter().map(|v| length_by_branches(*v)).fold(0.0, f64::max);
            assert_eq!(longest.to_bits(), reference.to_bits());
        }
        assert_eq!(UpperBound::longest_over::<3>([]), UpperBound::ZERO);
    }

    #[test]
    fn sums_and_products_without_choices_are_those_by_branches_bit_for_bit() {
        let numbers = special_and_random(600);
        let bits = |(down, up): (f64, f64)| (down.to_bits(), up.to_bits());
        for &a in &numbers {
            if a.is_normal() {
                let step = outward_step(a.to_bits(), 1);
                assert_eq!(outward_step(a.to_bits(), 0), 0);
                assert_eq!(a.to_bits().wrapping_add(step), a.next_up().to_bits(), "up from {a:e}");
                assert_eq!(
                    a.to_bits().wrapping_sub(step),
                    a.next_down().to_bits(),
                    "down from {a:e}"
                );
            }
            for &b in &numbers {
                if a.is_nan() || b.is_nan() {
                    continue;
                }
                assert_eq!(
                    bits(product_outward(a, b)),
                    bits(product_outward_by_branches(a, b)),
                    "{a:e} · {b:e}"
                );
                if !(a.is_infinite() && b == -a) {
                    assert_eq!(
                        bits((sum_down(a, b), sum_up(a, b))),
                        bits(sum_outward_by_branches(a, b)),
                        "{a:e} + {b:e}"
                    );
                    // Two sums at once, the other one with an infinite operand or rounded.
                    for (c, d) in [(f64::INFINITY, 1.0), (0.1, 0.2)] {
                        let (down, up) = (sum_outward_by_branches(a, b), sum_outward_by_branches(c, d));
                        assert_eq!(bits(sums_outward([a, c], [b, d])), bits((down.0, up.1)));
                        assert_eq!(bits(sums_outward([c, a], [d, b])), bits((up.0, down.1)));
                        let both = sums_up([a, c], [b, d]);
                        assert_eq!(bits((both[0], both[1])), bits((down.1, up.1)));
                    }
                }
            }
        }
    }

    /// How far the entries of the scaled rotation are widened about their values.
    const ENTRY_WIDENING: f64 = 1e-12;

    /// How far above its scale the bound of the widened rotation may lie: the widening of nine entries, summed into
    /// the Gram matrix and rooted, some 10⁻¹¹, with room.
    const NEAR_THE_SCALE: f64 = 1e-9;

    /// The relative rounding allowed in |M x| ≤ b · |x| as computed in plain floating point.
    const PLAIN_ROUNDING: f64 = 1e-12;

    /// The number of entries of a 3 × 3 matrix: each takes one end of its range in a corner of the box of matrices.
    const ENTRIES: usize = 9;

    #[test]
    fn a_gram_bound_accepts_motion_of_the_coordinate_frame() {
        let c = Range::point;
        let zero = [c(0.0); 3];
        let bound = UpperBound::matrix_norm_from_gram([[c(4.0), c(0.0)], [c(0.0), c(4.0)]]);
        for x in [zero, [c(2.0), c(0.0), c(0.0)], [c(1.2), c(1.6), c(0.0)]] {
            let y = [x[1].scaled(-1.0), x[0], x[2]];
            let gram = [
                [dot_of_ranges(x, x), dot_of_ranges(x, y)],
                [dot_of_ranges(y, x), dot_of_ranges(y, y)],
            ];
            let local = UpperBound::matrix_norm_from_gram(gram);
            let fixed = UpperBound::matrix_norm_over([x, y, zero]);
            assert!((local.value() - fixed.value()).abs() < 1e-12);
            assert!(local.value() <= bound.value() + 1e-12);
        }
        let shear =
            UpperBound::matrix_norm_from_gram([[c(1.0), Range::new(-1.0, 1.0)], [Range::new(-1.0, 1.0), c(1.0)]]);
        assert!(shear.value() >= crate::sqrt(2.0));
        assert!(bound.value() >= 2.0 && bound.value() < 2.0 + 1e-12);
    }

    #[test]
    fn the_norm_of_a_matrix_over_ranges_bounds_every_matrix_of_them_and_a_rotation_by_its_scale() {
        // A rotation about a tilted axis times 3, its entries widened: the bound near 3.
        let (c, s) = (0.6, 0.8);
        let rotation = [[c, s, 0.0], [-s * 0.6, c * 0.6, 0.8], [s * 0.8, -c * 0.8, 0.6]];
        let columns = rotation.map(|col| col.map(|x| Range::around(3.0 * x, ENTRY_WIDENING)));
        let b = UpperBound::matrix_norm_over(columns).value();
        assert!((3.0..3.0 + NEAR_THE_SCALE).contains(&b), "{b}");
        // The matrices at the corners of the ranges, every entry at either end: the bound holds |M x| ≤ b |x| for
        // them and some x, and lies below the Frobenius norm.
        let ranges = [
            [Range::new(1.0, 1.5), Range::new(-0.2, 0.3), Range::new(0.0, 2.0)],
            [Range::new(-1.0, 0.5), Range::new(2.0, 2.5), Range::new(-0.1, 0.1)],
            [Range::new(0.3, 0.4), Range::new(-3.0, -2.0), Range::new(1.0, 1.0)],
        ];
        let b = UpperBound::matrix_norm_over(ranges).value();
        let frobenius = UpperBound::length_over::<9>(std::array::from_fn(|k| ranges[k / 3][k % 3])).value();
        assert!(b <= frobenius, "{b} {frobenius}");
        for k in 0..1_usize << ENTRIES {
            let pick = |r: Range, bit: usize| if (k >> bit) & 1 == 0 { r.lo() } else { r.hi() };
            let m: [[f64; 3]; 3] = std::array::from_fn(|j| std::array::from_fn(|i| pick(ranges[j][i], 3 * j + i)));
            for x in [
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [0.6, -0.48, 0.64],
                [-0.3, 0.9, 0.3],
            ] {
                let y: [f64; 3] = std::array::from_fn(|i| (0..3).map(|j| m[j][i] * x[j]).sum());
                let (ly, lx) = (
                    crate::math::sqrt(y.iter().map(|v| v * v).sum::<f64>()),
                    crate::math::sqrt(x.iter().map(|v| v * v).sum::<f64>()),
                );
                assert!(ly <= b * lx * (1.0 + PLAIN_ROUNDING), "{ly} > {b} · {lx}");
            }
        }
    }

    #[test]
    fn a_step_outward_encloses_the_exact_sum_and_product() {
        // 0.1 + 0.2 and 0.1 · 3 round; the exact values lie between the bounds, the sum on the side its error says.
        let (sum, error) = two_sum(0.1, 0.2);
        assert!(error < 0.0, "0.1 + 0.2 rounds up");
        assert!(sum_down(0.1, 0.2) < sum && sum_up(0.1, 0.2) == sum);
        assert!(product_down(0.1, 3.0) < 0.1 * 3.0 && 0.1 * 3.0 < product_up(0.1, 3.0));
        let (below, above) = quotient_outward(1.0, 3.0);
        assert!(below < 1.0 / 3.0 && 1.0 / 3.0 < above);
        assert!(root_down(2.0) < crate::math::sqrt(2.0) && crate::math::sqrt(2.0) < root_up(2.0));
    }

    #[test]
    fn exact_cases_are_not_widened() {
        assert_eq!(sum_up(0.0, 1.5), 1.5);
        assert_eq!(sum_down(-2.5, 0.0), -2.5);
        // Exact by Sterbenz: the difference of nearby numbers, and a cancellation to 0.
        assert_eq!(sum_down(5.0, -4.75), 0.25);
        assert_eq!(sum_up(0.1, -0.1), 0.0);
        assert_eq!(sum_down(0.1, -0.1), 0.0);
        assert_eq!(product_up(0.0, f64::INFINITY), 0.0);
        assert_eq!(product_down(f64::NEG_INFINITY, 0.0), 0.0);
        assert_eq!(product_up(-1.0, 0.1), -0.1);
        assert_eq!(product_down(0.1, 1.0), 0.1);
        assert_eq!(product_up(0.1, 0.5), 0.05, "a power of two moves the exponent only");
        assert!(
            product_down(f64::MIN_POSITIVE, 0.5) < f64::MIN_POSITIVE * 0.5,
            "unless the product is subnormal"
        );
        assert_eq!(quotient_up(0.0, 3.0), 0.0);
        assert_eq!(quotient_outward(5.0, f64::INFINITY), (0.0, 0.0));
        assert!(quotient_outward(f64::INFINITY, f64::INFINITY).0.is_nan());
        assert_eq!(root_up(0.0), 0.0);
        assert_eq!(root_down(f64::INFINITY), f64::INFINITY);
        assert_eq!(
            (root_down(2.25), root_up(2.25)),
            (1.5, 1.5),
            "the root of a perfect square is exact"
        );
        assert_eq!(root_up(1.0), 1.0);
    }

    #[test]
    fn an_overflow_keeps_its_bounds() {
        // The exact sum is finite above the largest number: rounded to ∞, its lower bound is the largest number.
        assert_eq!(sum_up(f64::MAX, f64::MAX), f64::INFINITY);
        assert_eq!(sum_down(f64::MAX, f64::MAX), f64::MAX);
        assert_eq!(product_down(-f64::MAX, 2.0), f64::NEG_INFINITY);
        assert_eq!(product_up(-f64::MAX, 2.0), -f64::MAX);
        // Infinite operands stay infinite.
        assert_eq!(sum_down(f64::NEG_INFINITY, 1.0), f64::NEG_INFINITY);
        assert_eq!(sum_up(f64::INFINITY, 1.0), f64::INFINITY);
    }

    #[test]
    fn an_underflow_keeps_its_bounds() {
        let tiny = f64::MIN_POSITIVE * f64::EPSILON;
        // The exact product is positive below the smallest number: it rounds to 0, its bounds lie on both sides.
        assert_eq!(tiny * 0.25, 0.0);
        assert!(product_down(tiny, 0.25) < 0.0 && product_up(tiny, 0.25) > 0.0);
    }

    #[test]
    fn the_common_lower_bound_includes_ties_and_unbounded_intervals() {
        for low in [f64::NEG_INFINITY, -1.0, 0.0, 1.0] {
            let a = LowerBound::new(low);
            let b = LowerBound::new(1.0);
            assert_eq!(a.smaller(b), a);
            assert_eq!(b.smaller(a), a);
        }
    }

    #[test]
    fn upper_bounds_round_up_and_lower_bounds_down() {
        let third = UpperBound::new(1.0).over(LowerBound::new(3.0));
        assert!(third.value() > 1.0 / 3.0);
        assert_eq!(UpperBound::new(1.0).over(LowerBound::ZERO), UpperBound::INFINITY);
        assert_eq!(UpperBound::new(1.0).over(LowerBound::new(-1.0)), UpperBound::INFINITY);
        assert_eq!(UpperBound::ZERO * UpperBound::INFINITY, UpperBound::ZERO);
        assert!((UpperBound::new(0.1) * UpperBound::new(3.0)).value() > 0.1 * 3.0);
        assert!(UpperBound::new(2.0).root().value() > crate::math::sqrt(2.0));
        assert_eq!(UpperBound::new(3.0).power(0), UpperBound::new(1.0));
        assert!(UpperBound::new(3.0).power(2).value() >= 9.0);
        assert_eq!(UpperBound::new(1.0).larger(UpperBound::new(2.0)), UpperBound::new(2.0));
        assert_eq!(UpperBound::new(1.0).smaller(UpperBound::new(2.0)), UpperBound::new(1.0));
        assert!(UpperBound::new(1.0).is_finite() && !UpperBound::INFINITY.is_finite());
        assert!(UpperBound::HALF_TURN.value() > std::f64::consts::PI);
        let sum: UpperBound = [0.1, 0.2, 0.3].into_iter().map(UpperBound::new).sum();
        assert!(sum.value() > 0.6);
        let least = LowerBound::new(0.3).minus(UpperBound::new(0.1));
        assert!(least.value() <= 0.3 - 0.1);
        assert_eq!(
            LowerBound::new(1.0).minus(UpperBound::INFINITY).value(),
            f64::NEG_INFINITY
        );
        assert!(LowerBound::new(2.0).root().value() < crate::math::sqrt(2.0));
        assert_eq!(LowerBound::new(-1.0).root(), LowerBound::ZERO);
        assert!(LowerBound::new(0.1).times(LowerBound::new(3.0)).value() < 0.1 * 3.0);
        assert_eq!(LowerBound::new(-0.1).times(LowerBound::new(3.0)), LowerBound::ZERO);
        assert!(
            !LowerBound::new(1.0).exceeds(UpperBound::new(1.0)),
            "a tie decides nothing"
        );
        let angle = UpperBound::angle(UpperBound::new(1.0), LowerBound::new(3.0));
        assert!(angle.value() > crate::math::atan2(1.0, 3.0));
        assert!(angle.value() <= crate::math::atan2(1.0, 3.0) + 8.0 * f64::EPSILON);
        assert!(UpperBound::angle(UpperBound::new(1.0), LowerBound::new(-1.0)).value() > std::f64::consts::PI);
        assert!(UpperBound::angle(UpperBound::ZERO, LowerBound::new(1.0)).value() > 0.0);
    }

    #[test]
    fn lengths_are_bounded_from_both_sides() {
        let v = Vec3::new(1.0, 2.0, 2.0);
        assert!(UpperBound::length(v).value() >= 3.0);
        assert!(UpperBound::distance(v, Vec3::new(0.1, 0.0, 0.0)).value() > (v - Vec3::new(0.1, 0.0, 0.0)).length());
        assert_eq!(UpperBound::distance(v, v), UpperBound::ZERO);
        let points = [1.0, 2.0, 2.0].map(Range::point);
        assert!(LowerBound::length_over(points).value() <= 3.0);
        assert!(UpperBound::length_over(points).value() >= 3.0);
        // A box about the origin has no least length but 0.
        let around = [Range::new(-1.0, 1.0), Range::new(2.0, 3.0), Range::new(-0.5, 0.5)];
        assert!(LowerBound::length_over(around).value() <= 2.0);
        assert!(LowerBound::length_over(around).value() > 1.99);
        assert!(UpperBound::length_over(around).value() >= crate::math::sqrt(1.0 + 9.0 + 0.25));
    }

    #[test]
    #[should_panic(expected = "an upper bound of a magnitude is not negative")]
    fn a_negative_upper_bound_is_a_bug() {
        let _ = UpperBound::new(-1.0);
    }
}
