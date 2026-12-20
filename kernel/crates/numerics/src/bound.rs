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
#[inline]
pub(crate) fn sum_down(a: f64, b: f64) -> f64 {
    let (sum, error) = two_sum(a, b);
    if error < 0.0 || error.is_nan() {
        sum.next_down()
    } else {
        sum
    }
}

/// a + b rounded toward +∞: at least the exact sum, as [`sum_down`] the other way.
///
/// # Preconditions
/// No infinite operands of opposite sign.
#[inline]
pub(crate) fn sum_up(a: f64, b: f64) -> f64 {
    let (sum, error) = two_sum(a, b);
    if error > 0.0 || error.is_nan() {
        sum.next_up()
    } else {
        sum
    }
}

/// a · b rounded outward, as (toward −∞, toward +∞): 0 where a factor is 0, also against an infinite one
/// ([`crate::product_of_bounds`]), and the product itself where a factor is a power of two (±1 among them) and the
/// product a normal number; otherwise the rounded product a step down and a step up. One product and one test of
/// exactness for both ends.
///
/// # Preconditions
/// Neither is NaN.
///
/// Each choice is a select on the bits, without a branch that depends on the data: [`step_up`] and [`step_down`] in
/// place of `next_up` and `next_down`, the same numbers.
#[inline]
pub(crate) fn product_outward(a: f64, b: f64) -> (f64, f64) {
    let zero = (a == 0.0) | (b == 0.0);
    let product = a * b;
    let bits = product.to_bits();
    let power_of_two = |x: u64| is_normal_bits(x) & (x & FRACTION_BITS == 0);
    let exact = is_normal_bits(bits) & (power_of_two(a.to_bits()) | power_of_two(b.to_bits()));
    let down = if exact { bits } else { step_down(bits) };
    let up = if exact { bits } else { step_up(bits) };
    (
        f64::from_bits(if zero { 0 } else { down }),
        f64::from_bits(if zero { 0 } else { up }),
    )
}

/// The bits of the next number above the number of `bits`, as `f64::next_up`: ±0 go to the least positive number, a
/// negative number toward 0, +∞ and NaN stay. A select on the bits.
#[inline]
fn step_up(bits: u64) -> u64 {
    let magnitude = bits & !SIGN_BIT;
    let stays = (magnitude > INFINITY_BITS) | (bits == INFINITY_BITS);
    let stepped = if magnitude == 0 {
        1
    } else if bits == magnitude {
        bits + 1
    } else {
        bits - 1
    };
    if stays { bits } else { stepped }
}

/// The bits of the next number below the number of `bits`, as `f64::next_down`: ±0 go to the least negative number, a
/// positive number toward 0, −∞ and NaN stay. A select on the bits.
#[inline]
fn step_down(bits: u64) -> u64 {
    let magnitude = bits & !SIGN_BIT;
    let stays = (magnitude > INFINITY_BITS) | (bits == (INFINITY_BITS | SIGN_BIT));
    let stepped = if magnitude == 0 {
        SIGN_BIT | 1
    } else if bits == magnitude {
        bits - 1
    } else {
        bits + 1
    };
    if stays { bits } else { stepped }
}

/// True where `bits` are those of a normal number: its exponent neither 0 (zero, subnormal) nor all ones (infinite,
/// NaN), as `f64::is_normal`.
#[inline]
fn is_normal_bits(bits: u64) -> bool {
    let exponent = (bits & INFINITY_BITS) >> (f64::MANTISSA_DIGITS - 1);
    (exponent != 0) & (exponent != INFINITY_BITS >> (f64::MANTISSA_DIGITS - 1))
}

/// The sign bit of an `f64`. Follows from the format.
const SIGN_BIT: u64 = 1 << 63;

/// The bits of +∞, all of the exponent: a magnitude above them is NaN. Follows from the format.
const INFINITY_BITS: u64 = 0x7ff0_0000_0000_0000;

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
        let mut sum = 0.0;
        let (mut nonzero, mut single) = (0, 0.0);
        for r in &ranges {
            let m = r.largest_magnitude();
            if m != 0.0 {
                nonzero += 1;
                single = m;
                sum = (sum + (m * m).next_up()).next_up();
            }
        }
        match nonzero {
            0 => UpperBound::ZERO,
            1 => UpperBound(single),
            _ => UpperBound(crate::math::sqrt(sum).next_up()),
        }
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

    #[test]
    fn the_steps_and_the_product_by_selects_are_those_by_branches_bit_for_bit() {
        let numbers = special_and_random(600);
        for &a in &numbers {
            assert_eq!(
                f64::from_bits(step_up(a.to_bits())).to_bits(),
                a.next_up().to_bits(),
                "up from {a:e}"
            );
            assert_eq!(
                f64::from_bits(step_down(a.to_bits())).to_bits(),
                a.next_down().to_bits(),
                "down from {a:e}"
            );
            assert_eq!(is_normal_bits(a.to_bits()), a.is_normal());
            for &b in &numbers {
                if a.is_nan() || b.is_nan() {
                    continue;
                }
                let (x, y) = (product_outward(a, b), product_outward_by_branches(a, b));
                assert_eq!(
                    (x.0.to_bits(), x.1.to_bits()),
                    (y.0.to_bits(), y.1.to_bits()),
                    "{a:e} · {b:e}"
                );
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
