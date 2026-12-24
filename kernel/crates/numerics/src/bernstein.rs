//! Polynomials in Bernstein form over [0, 1] with coefficients in a vector space: the binomial coefficients, de
//! Casteljau's algorithm for the value and for splitting, the conversion from and to the power basis, the value and
//! the derivatives in the power basis, and the product with a scalar polynomial. A polynomial of degree n is the slice
//! of its n + 1 coefficients b_0 … b_n, p(x) = Σ binom(n, i) · (1 − x)^(n−i) · x^i · b_i. Every function works in
//! place, on a slice given to it or on the stack, without allocation, so that it can run in the inner loops of
//! subdivisions and root searches.
//!
//! Comparisons with operators: the sign of a product, which is what the angle of two real values is defined by.

use std::f64::consts::PI;
use std::ops::{Add, Mul, Sub};

use crate::jet::{Bounded, JetScalar};
use crate::linalg::Matrix;
use crate::places::with_places;
use crate::range::Range;
use crate::vector::{Vec2, Vec3};

/// A vector space over `f64`: what a coefficient of a polynomial in Bernstein form needs, e.g. a point in the plane
/// or in space, a scalar, or several of them combined.
pub trait VectorSpace: Copy + Add<Output = Self> + Sub<Output = Self> + Mul<f64, Output = Self> {
    /// The zero vector.
    const ZERO: Self;
}

/// A vector space with a scalar product: what reading the hull and the cone of directions of a polynomial off its
/// coefficients needs.
pub trait InnerProductSpace: VectorSpace {
    /// The scalar product.
    fn dot(self, other: Self) -> f64;

    /// The angle between the directions of `self` and `other`, in [0, π]; 0 if one of them is zero. Computed without
    /// the arccosine of the normalized scalar product, which loses half the digits for small angles.
    fn angle(self, other: Self) -> f64;
}

impl VectorSpace for f64 {
    const ZERO: f64 = 0.0;
}

/// The reals as a space of dimension one: the weights of a rational polynomial and scalar coefficients.
impl InnerProductSpace for f64 {
    fn dot(self, other: f64) -> f64 {
        self * other
    }

    /// π for opposite signs, otherwise 0.
    fn angle(self, other: f64) -> f64 {
        if self * other < 0.0 { PI } else { 0.0 }
    }
}

impl VectorSpace for Vec2 {
    const ZERO: Vec2 = Vec2::ZERO;
}

impl InnerProductSpace for Vec2 {
    fn dot(self, other: Vec2) -> f64 {
        Vec2::dot(self, other)
    }

    /// The unsigned [`Vec2::angle`].
    fn angle(self, other: Vec2) -> f64 {
        Vec2::angle(self, other).abs()
    }
}

impl VectorSpace for Vec3 {
    const ZERO: Vec3 = Vec3::ZERO;
}

impl InnerProductSpace for Vec3 {
    fn dot(self, other: Vec3) -> f64 {
        Vec3::dot(self, other)
    }

    fn angle(self, other: Vec3) -> f64 {
        Vec3::angle(self, other)
    }
}

/// The most coefficients of a polynomial whose value [`bernstein_value_and_slope`] computes on the stack. The kernel
/// builds Bernstein forms up to the degree 33 (the product of three factors along the side of a rational NURBS
/// surface of the highest degree, 11), the intersections in closed form up to the degree 4 (a line and a torus); 64
/// covers them with room, and a buffer of 64 coefficients of seven coordinates is 3.5 KB on the stack. Whoever builds
/// longer forms asserts against it.
pub const BERNSTEIN_CAPACITY: usize = 64;

/// The most pairs of coefficients of two rows of a product of polynomials in two variables
/// ([`bernstein_product_over`]): two rows of fv and gv coefficients make a row of fv + gv − 1, at most
/// [`BERNSTEIN_CAPACITY`], so fv · gv is at most ⌊(capacity + 1) / 2⌋ · ⌈(capacity + 1) / 2⌉.
const PRODUCT_TERMS: usize = BERNSTEIN_CAPACITY.div_ceil(2) * (BERNSTEIN_CAPACITY / 2 + 1);

/// The size of the table of binomial coefficients: n up to 51, as far as the product of [`binomial_product`] is exact
/// (every intermediate binom(n, i) · (n − i) below 2⁵³). Covers every degree the kernel builds (up to 33, see
/// [`BERNSTEIN_CAPACITY`]).
const BINOMIAL_TABLE_SIZE: usize = 52;

/// binom(n, k) for n < [`BINOMIAL_TABLE_SIZE`] (0 for k > n), by Pascal's triangle in integers: every value is below
/// 2⁵³ and so exact as `f64`, the value [`binomial_product`] rounds to.
static BINOMIAL_TABLE: [[f64; BINOMIAL_TABLE_SIZE]; BINOMIAL_TABLE_SIZE] = {
    let mut ints = [[0u64; BINOMIAL_TABLE_SIZE]; BINOMIAL_TABLE_SIZE];
    let mut table = [[0.0; BINOMIAL_TABLE_SIZE]; BINOMIAL_TABLE_SIZE];
    let mut n = 0;
    while n < BINOMIAL_TABLE_SIZE {
        ints[n][0] = 1;
        let mut k = 1;
        while k <= n {
            ints[n][k] = ints[n - 1][k - 1] + ints[n - 1][k];
            k += 1;
        }
        let mut k = 0;
        while k <= n {
            table[n][k] = ints[n][k] as f64;
            k += 1;
        }
        n += 1;
    }
    table
};

/// The binomial coefficient n over k as `f64`, 0 for k > n. Exact while every intermediate product
/// binom(n, i) · (n − i) stays below 2⁵³, so up to n = 51; the polynomials of the kernel stay far below.
///
/// From a table up to n = 51, the rounded product beyond. The subdivision of an
/// intersection calls it in the inner loops of the coefficients of the normal of a patch (about a thousand calls per
/// patch), where the product with its rounding took a third of the time of the normal.
///
/// # Cost
/// O(1) up to n = 51, O(min(k, n − k)) beyond. Inlined across crates: the rule of Leibniz on jets
/// ([`crate::Jet::times`]) asks for it per product with n and k known at compile time, where the lookup folds to a
/// constant; called, it took 6 % of the evaluation of a guided loft.
#[inline]
pub const fn binomial(n: usize, k: usize) -> f64 {
    if n < BINOMIAL_TABLE_SIZE {
        return if k > n { 0.0 } else { BINOMIAL_TABLE[n][k] };
    }
    binomial_product(n, k)
}

/// The binomial coefficient n over k as the rounded product Π (n − i) / (i + 1), 0 for k > n: the general case of
/// [`binomial`].
const fn binomial_product(n: usize, k: usize) -> f64 {
    if k > n {
        return 0.0;
    }
    let k = if k < n - k { k } else { n - k };
    let mut b = 1.0;
    let mut i = 0;
    while i < k {
        b = b * (n - i) as f64 / (i + 1) as f64;
        i += 1;
    }
    b.round()
}

/// The weight with which coefficient i of a Bernstein polynomial of degree p times coefficient j of one of degree q goes
/// into coefficient i + j of the product, for `(p, i)` and `(q, j)`: binom(p, i) binom(q, j) / binom(p + q, i + j).
///
/// # Preconditions
/// i ≤ p and j ≤ q.
///
/// # Cost
/// Three lookups of binomials and a division; nothing where it is asked for in a constant.
///
/// # Examples
/// ```
/// use pm_numerics::bernstein_pair_weight;
///
/// // (1 − x) · x is half of the middle polynomial 2 (1 − x) x of degree 2.
/// assert_eq!(bernstein_pair_weight((1, 0), (1, 1)), 0.5);
/// ```
#[inline]
pub const fn bernstein_pair_weight((p, i): (usize, usize), (q, j): (usize, usize)) -> f64 {
    binomial(p, i) * binomial(q, j) / binomial(p + q, i + j)
}

/// The value at x and the derivative with respect to x of the polynomial with the Bernstein coefficients `c`, by de
/// Casteljau's algorithm: the last level is the value, n times the difference of the two points of the level before
/// it the derivative. Outside [0, 1] the same polynomial, extrapolated.
///
/// # Preconditions
/// `c` has 1 to [`BERNSTEIN_CAPACITY`] coefficients.
///
/// # Cost
/// O(n²) operations on the coefficients, a buffer of them on the stack ([`with_places`]), no allocation.
pub fn bernstein_value_and_slope<P: VectorSpace>(c: &[P], x: f64) -> (P, P) {
    assert!(
        !c.is_empty() && c.len() <= BERNSTEIN_CAPACITY,
        "a polynomial in Bernstein form has 1 to {BERNSTEIN_CAPACITY} coefficients, got {}",
        c.len()
    );
    // A cubic and a quintic, nearly every polynomial there is: the same function with its length as a constant, for which
    // the compiler unrolls the loops.
    match c.len() {
        4 => value_and_slope(4, c, x, &mut [P::ZERO; 4]),
        6 => value_and_slope(6, c, x, &mut [P::ZERO; 6]),
        length => with_places::<BERNSTEIN_CAPACITY, _, _>(length, P::ZERO, |work| value_and_slope(length, c, x, work)),
    }
}

/// [`bernstein_value_and_slope`] of `length` coefficients in as many places `work`. Inlined at every call, for the calls
/// whose length is a constant.
#[inline(always)]
fn value_and_slope<P: VectorSpace>(length: usize, c: &[P], x: f64, work: &mut [P]) -> (P, P) {
    let n = length - 1;
    let work = &mut work[..length];
    work.copy_from_slice(&c[..length]);
    let mut slope = P::ZERO;
    for level in 1..=n {
        if level == n {
            slope = (work[1] - work[0]) * n as f64;
        }
        for i in 0..=n - level {
            work[i] = work[i] * (1.0 - x) + work[i + 1] * x;
        }
    }
    (work[0], slope)
}

/// Replaces the Bernstein coefficients `c` over [0, 1] by those of the part [0, x], by de Casteljau's algorithm in
/// place: level k leaves the point b_0^k at index k, and the points above it move up a level.
///
/// # Preconditions
/// `c` is not empty.
///
/// # Cost
/// O(n²) operations, no allocation.
pub fn bernstein_split_left<P: VectorSpace>(c: &mut [P], x: f64) {
    left_part(c, 1, |a, b| a * (1.0 - x) + b * x);
}

/// [`bernstein_split_left`] of `across` polynomials at once, coefficient i of polynomial j at i · `across` + j: the rows
/// of a patch along its columns.
///
/// # Preconditions
/// `across` ≥ 1; `c` is not empty and holds whole rows.
///
/// # Cost
/// O(n² · `across`) operations, no allocation; a step runs along a row, side by side in the lanes of a vector where the
/// platform has them.
#[inline(always)]
pub fn bernstein_split_rows_left<P: VectorSpace>(c: &mut [P], across: usize, x: f64) {
    left_part(c, across, |a, b| a * (1.0 - x) + b * x);
}

/// Left coefficients by the given affine interpolation on each level, of `across` polynomials side by side.
#[inline(always)]
fn left_part<P: Copy>(c: &mut [P], across: usize, interpolate: impl Fn(P, P) -> P) {
    let n = degree_of_rows(c, across);
    for level in 1..=n {
        for i in (level..=n).rev() {
            for k in i * across..(i + 1) * across {
                c[k] = interpolate(c[k - across], c[k]);
            }
        }
    }
}

/// The degree of the polynomials whose coefficients stand in `c` in rows of `across`.
#[inline(always)]
fn degree_of_rows<P>(c: &[P], across: usize) -> usize {
    assert!(!c.is_empty(), "a polynomial in Bernstein form has a coefficient");
    assert!(
        c.len().is_multiple_of(across),
        "{} coefficients in rows of {across}",
        c.len()
    );
    c.len() / across - 1
}

/// Replaces the Bernstein coefficients `c` over [0, 1] by those of the part [x, 1], by de Casteljau's algorithm in
/// place: after level k the point b_i^k stands at index i, so the last point of every level stays at its index as
/// the coefficient of the right part.
///
/// # Preconditions
/// `c` is not empty.
///
/// # Cost
/// O(n²) operations, no allocation.
pub fn bernstein_split_right<P: VectorSpace>(c: &mut [P], x: f64) {
    right_part(c, 1, |a, b| a * (1.0 - x) + b * x);
}

/// [`bernstein_split_right`] of `across` polynomials at once, as [`bernstein_split_rows_left`] splits them.
///
/// # Preconditions
/// `across` ≥ 1; `c` is not empty and holds whole rows.
///
/// # Cost
/// As [`bernstein_split_rows_left`].
#[inline(always)]
pub fn bernstein_split_rows_right<P: VectorSpace>(c: &mut [P], across: usize, x: f64) {
    right_part(c, across, |a, b| a * (1.0 - x) + b * x);
}

/// Right coefficients by the given affine interpolation on each level, of `across` polynomials side by side.
#[inline(always)]
fn right_part<P: Copy>(c: &mut [P], across: usize, interpolate: impl Fn(P, P) -> P) {
    let n = degree_of_rows(c, across);
    for level in 1..=n {
        for i in 0..=n - level {
            for k in i * across..(i + 1) * across {
                c[k] = interpolate(c[k], c[k + across]);
            }
        }
    }
}

/// Writes the Bernstein coefficients of the polynomial `c` raised to the degree of `out`: the same polynomial as one of
/// a higher degree. A rise by one degree maps the n + 1 coefficients to n + 2 by c′ᵢ = i / (n + 1) · cᵢ₋₁ +
/// (1 − i / (n + 1)) · cᵢ, with the ends kept; a rise by several degrees is that step repeated, each step in place.
///
/// # Parameters
/// - `c`: the coefficients of the polynomial, n + 1 of them.
/// - `out`: receives the coefficients of the raised polynomial; its length is the degree after the rise plus one.
///
/// # Preconditions
/// `c` is not empty, and `out` has at least as many places as `c` has coefficients (a degree is raised, never
/// lowered).
///
/// # Cost
/// O(n · (m − n)) operations for the rise from the degree n to m, no allocation.
///
/// # Examples
/// ```
/// use pm_numerics::bernstein_elevate;
///
/// // The line from 1 to 3 raised to degree 2: the control polygon of the same line, 1, 2, 3.
/// let mut raised = [0.0; 3];
/// bernstein_elevate(&[1.0, 3.0], &mut raised);
/// assert_eq!(raised, [1.0, 2.0, 3.0]);
/// ```
pub fn bernstein_elevate<P: VectorSpace>(c: &[P], out: &mut [P]) {
    assert!(
        !c.is_empty() && out.len() >= c.len(),
        "a polynomial of {} coefficients is not raised to {} coefficients",
        c.len(),
        out.len()
    );
    out[..c.len()].copy_from_slice(c);
    for len in c.len()..out.len() {
        // The step from `len` coefficients to `len + 1`, from the top so that every coefficient is read before it
        // is replaced.
        out[len] = out[len - 1];
        for i in (1..len).rev() {
            let a = i as f64 / len as f64;
            out[i] = out[i - 1] * a + out[i] * (1.0 - a);
        }
    }
}

/// The matrix of the rise from the degree `from` to the degree `to`: entry (j, i) is the weight of the coefficient i
/// of the lower degree in the coefficient j of the higher, so that `matrix · c` is [`bernstein_elevate`] of `c`. A
/// linear map of the coefficients of a polynomial of several variables (a net of control points) is the Kronecker
/// product of these matrices, one per variable.
///
/// # Parameters
/// - `from`: the degree before the rise.
/// - `to`: the degree after the rise.
///
/// # Returns
/// A matrix of `to + 1` rows and `from + 1` columns; every row sums to 1 (the rise keeps the polynomial 1).
///
/// # Preconditions
/// `from` ≤ `to`.
///
/// # Cost
/// O(from · to · (to − from)), one allocation of the matrix.
///
/// # Examples
/// ```
/// use pm_numerics::bernstein_elevation_matrix;
///
/// // A line raised to a quadratic: the middle coefficient is the mean of the two ends.
/// let rise = bernstein_elevation_matrix(1, 2);
/// assert_eq!((rise[(1, 0)], rise[(1, 1)]), (0.5, 0.5));
/// ```
pub fn bernstein_elevation_matrix(from: usize, to: usize) -> Matrix {
    assert!(from <= to, "a degree is raised, not lowered: {from} to {to}");
    let mut matrix = Matrix::zeros(to + 1, from + 1);
    let mut unit = vec![0.0; from + 1];
    let mut raised = vec![0.0; to + 1];
    for i in 0..=from {
        unit[i] = 1.0;
        bernstein_elevate(&unit, &mut raised);
        for (j, &weight) in raised.iter().enumerate() {
            matrix[(j, i)] = weight;
        }
        unit[i] = 0.0;
    }
    matrix
}

/// The Gram matrix of the Bernstein basis of the degree n over [0, 1]: entry (i, j) is the integral of Bᵢ · Bⱼ,
/// binom(n, i) · binom(n, j) / ((2n + 1) · binom(2n, i + j)). The squared L² norm of a polynomial with the coefficient
/// vector b is bᵀ G b, so `G` weighs differences of control points by how much they change the polynomial.
///
/// # Parameters
/// - `degree`: n, the degree of the basis.
///
/// # Returns
/// The symmetric positive definite matrix of n + 1 rows and columns; its entries sum to 1 (the integral of 1).
///
/// # Preconditions
/// `degree` ≤ 25, so that binom(2n, ·) is in the table of [`binomial`] and exact.
///
/// # Cost
/// O(n²), one allocation of the matrix.
///
/// # Examples
/// ```
/// use pm_numerics::bernstein_gram;
///
/// // Degree 1: the integrals of (1 − x)², (1 − x) x and x² are 1/3, 1/6 and 1/3.
/// let g = bernstein_gram(1);
/// assert!((g[(0, 0)] - 1.0 / 3.0).abs() < 1e-15);
/// assert!((g[(0, 1)] - 1.0 / 6.0).abs() < 1e-15);
/// ```
pub fn bernstein_gram(degree: usize) -> Matrix {
    assert!(
        2 * degree < BINOMIAL_TABLE_SIZE,
        "the Gram matrix of degree {degree} needs binom(2n, k) in the table of binomials"
    );
    let n = degree;
    let mut gram = Matrix::zeros(n + 1, n + 1);
    for i in 0..=n {
        for j in 0..=n {
            gram[(i, j)] = binomial(n, i) * binomial(n, j) / ((2 * n + 1) as f64 * binomial(2 * n, i + j));
        }
    }
    gram
}

/// The Gram matrix of the derivatives of order `order` of the Bernstein basis of the degree n over [0, 1]: entry (i, j) is
/// the integral of Bᵢ⁽ᵃ⁾ · Bⱼ⁽ᵃ⁾, a = `order`. The squared L² norm of the a-th derivative of a polynomial with the
/// coefficient vector b is bᵀ G b, so `G` weighs differences of control points by how much they change the slope
/// (a = 1), the curvature (a = 2) or the jerk (a = 3) of the polynomial; for a = 0 it is [`bernstein_gram`]. A norm of a
/// polynomial of two variables with derivatives in u and v is a sum of Kronecker products of these matrices, one factor
/// per variable.
///
/// The derivative of the polynomial with the coefficients b is the polynomial of degree n − a with the coefficients
/// n! / (n − a)! · Δᵃ b, Δ the forward difference, so G = (n! / (n − a)!)² · (Δᵃ)ᵀ G′ Δᵃ with the Gram matrix G′ of
/// degree n − a.
///
/// # Parameters
/// - `degree`: n, the degree of the basis.
/// - `order`: a, the order of the derivative.
///
/// # Returns
/// The symmetric positive semidefinite matrix of n + 1 rows and columns; its null space is that of the a-th difference
/// (the coefficients of the polynomials of degree below a).
///
/// # Preconditions
/// `order` ≤ `degree` ≤ 25, so that the Gram matrix of the degree n − a is that of [`bernstein_gram`].
///
/// # Cost
/// O(n³), one allocation of a few matrices of n + 1 rows.
///
/// # Examples
/// ```
/// use pm_numerics::bernstein_derivative_gram;
///
/// // The derivatives of the two functions 1 − x and x of degree 1 are −1 and 1: the integrals of their products
/// // are 1, −1, −1 and 1.
/// let g = bernstein_derivative_gram(1, 1);
/// assert_eq!([g[(0, 0)], g[(0, 1)], g[(1, 0)], g[(1, 1)]], [1.0, -1.0, -1.0, 1.0]);
/// ```
pub fn bernstein_derivative_gram(degree: usize, order: usize) -> Matrix {
    assert!(
        order <= degree,
        "the derivative of order {order} of a polynomial of degree {degree} is zero"
    );
    let (n, a) = (degree, order);
    // The a-th forward difference as a matrix of n − a + 1 rows: row j holds (−1)^(a−i) binom(a, i) at column j + i.
    let mut difference = Matrix::zeros(n - a + 1, n + 1);
    for j in 0..=n - a {
        for i in 0..=a {
            let sign = if (a - i).is_multiple_of(2) { 1.0 } else { -1.0 };
            difference[(j, j + i)] = sign * binomial(a, i);
        }
    }
    // n! / (n − a)!, the factor of the derivative of a polynomial of degree n.
    let factor = (0..a).fold(1.0, |product, i| product * (n - i) as f64);
    let lower = bernstein_gram(n - a);
    let mut gram = difference.transposed().times(&lower.times(&difference));
    for i in 0..=n {
        for j in 0..=n {
            gram[(i, j)] *= factor * factor;
        }
    }
    gram
}

/// Writes the Bernstein coefficients of the polynomial with the coefficients `power` in the power basis (`power[j]`
/// belongs to x^j) to `bernstein`: b_i = Σ_{j ≤ i} binom(i, j) / binom(n, j) · c_j.
///
/// # Preconditions
/// Both slices have the same length, at least 1.
///
/// # Cost
/// O(n²) operations, no allocation.
pub fn power_to_bernstein<P: VectorSpace>(power: &[P], bernstein: &mut [P]) {
    assert!(
        !power.is_empty() && power.len() == bernstein.len(),
        "a conversion of {} coefficients into {}",
        power.len(),
        bernstein.len()
    );
    let n = power.len() - 1;
    for (i, b) in bernstein.iter_mut().enumerate() {
        let mut sum = P::ZERO;
        for (j, &c) in power.iter().enumerate().take(i + 1) {
            sum = sum + c * (binomial(i, j) / binomial(n, j));
        }
        *b = sum;
    }
}

/// Writes the coefficients in the power basis (`power[j]` belongs to x^j) of the polynomial with the Bernstein
/// coefficients `bernstein` to `power`: c_j = binom(n, j) · Δ^j b_0, the j-th forward difference of the coefficients,
/// formed in place.
///
/// # Preconditions
/// Both slices have the same length, at least 1.
///
/// # Cost
/// O(n²) operations, no allocation.
pub fn bernstein_to_power<P: VectorSpace>(bernstein: &[P], power: &mut [P]) {
    assert!(
        !bernstein.is_empty() && bernstein.len() == power.len(),
        "a conversion of {} coefficients into {}",
        bernstein.len(),
        power.len()
    );
    let n = bernstein.len() - 1;
    power.copy_from_slice(bernstein);
    // After level j, index i ≥ j holds Δ^j b_{i−j}; so index j keeps Δ^j b_0.
    for level in 1..=n {
        for i in (level..=n).rev() {
            power[i] = power[i] - power[i - 1];
        }
    }
    for (j, c) in power.iter_mut().enumerate() {
        *c = *c * binomial(n, j);
    }
}

/// The product of two polynomials in Bernstein form over the same interval, the one algorithm of
/// [`bernstein_product`] and [`bernstein_product_of`]: `out[..m + n + 1]` set to `zero`, then for every pair (i, j)
/// `out[i + j]` replaced by `term(out[i + j], f_i, g_j, numerator, denominator)`, with the weight of f_i · g_j in the
/// coefficient k = i + j as the numerator binom(m, i) · binom(n, j) and the denominator binom(m + n, k), both exact
/// numbers; `term` adds f_i · g_j times the weight in the arithmetic of the caller.
///
/// # Preconditions
/// `f` and `g` are not empty; `out` has at least m + n + 1 places.
fn product_into<F: Copy, G: Copy, O: Copy>(
    f: &[F],
    g: &[G],
    out: &mut [O],
    zero: O,
    term: impl Fn(O, F, G, f64, f64) -> O,
) {
    assert!(
        !f.is_empty() && !g.is_empty(),
        "a product of polynomials in Bernstein form has factors"
    );
    let (m, n) = (f.len() - 1, g.len() - 1);
    assert!(
        out.len() > m + n,
        "the product of degree {} needs {} places, got {}",
        m + n,
        m + n + 1,
        out.len()
    );
    for slot in out.iter_mut().take(m + n + 1) {
        *slot = zero;
    }
    product_weights(m, n, |i, j, numerator, denominator| {
        out[i + j] = term(out[i + j], f[i], g[j], numerator, denominator);
    });
}

/// Calls `visit(i, j, numerator, denominator)` for every pair of a coefficient i ≤ m of a polynomial in Bernstein form
/// of the degree m and a coefficient j ≤ n of one of the degree n, i first, then j, each ascending: the weight of the
/// product of the two in the coefficient i + j of the product of the polynomials, as the numerator binom(m, i) ·
/// binom(n, j) and the denominator binom(m + n, i + j), both exact numbers. The one place of the weights of a product.
///
/// # Cost
/// (m + 1)(n + 1) calls, two products and three lookups of binomials each; no allocation.
#[inline]
fn product_weights(m: usize, n: usize, mut visit: impl FnMut(usize, usize, f64, f64)) {
    for i in 0..=m {
        for j in 0..=n {
            visit(i, j, binomial(m, i) * binomial(n, j), binomial(m + n, i + j));
        }
    }
}

/// Writes the Bernstein coefficients of the product of the scalar polynomial `f` and the polynomial `g`, both in
/// Bernstein form over the same interval, of the degrees m = len(f) − 1 and n = len(g) − 1, to `out[..m + n + 1]`:
/// (f · g)_k = Σ_{i+j=k} binom(m, i) · binom(n, j) / binom(m + n, k) · f_i · g_j.
///
/// # Preconditions
/// `f` and `g` are not empty; `out` has at least m + n + 1 places.
///
/// # Cost
/// O(m · n) operations, no allocation.
pub fn bernstein_product<P: VectorSpace>(f: &[f64], g: &[P], out: &mut [P]) {
    product_into(f, g, out, P::ZERO, |sum, fi, gj, numerator, denominator| {
        sum + gj * (fi * (numerator / denominator))
    });
}

/// [`bernstein_product`] of two scalar polynomials over any arithmetic of [`JetScalar`]: numbers, with the
/// values of [`bernstein_product`], or ranges, whose products and quotients round outward, so that the coefficients
/// over ranges hold those of the exact product (the quotient of the binomials is taken in the arithmetic).
///
/// # Preconditions
/// As for [`bernstein_product`].
///
/// # Cost
/// O(m · n) operations of the arithmetic, no allocation.
///
/// # Examples
/// ```
/// use pm_numerics::{Range, bernstein_product_of};
///
/// // (1 − s + s) · (1 − s + s) over ranges: the coefficients of 1, each a range that holds 1.
/// let one = [Range::point(1.0), Range::point(1.0)];
/// let mut out = [Range::point(0.0); 3];
/// bernstein_product_of(&one, &one, &mut out);
/// assert!(out.iter().all(|c| c.lo() <= 1.0 && 1.0 <= c.hi()));
/// ```
pub fn bernstein_product_of<S: JetScalar>(f: &[S], g: &[S], out: &mut [S]) {
    S::bernstein_product(f, g, out);
}

/// [`bernstein_product_of`] term by term in the arithmetic: each product and the quotient of the binomials taken in it,
/// so that over ranges every coefficient holds the exact one, rounded outward at every step. The product of
/// [`JetScalar::bernstein_product`] where the arithmetic has no other.
///
/// # Preconditions
/// As for [`bernstein_product`].
///
/// # Cost
/// O(m · n) operations of the arithmetic, no allocation.
pub(crate) fn bernstein_product_by_terms<S: JetScalar>(f: &[S], g: &[S], out: &mut [S]) {
    product_into(f, g, out, S::constant(0.0), |sum, fi, gj, numerator, denominator| {
        sum.plus(gj.times(fi.times(S::constant(numerator).over(S::constant(denominator)))))
    });
}

/// The roundings of one term of a coefficient of [`bernstein_product`] on numbers: the quotient of the binomials (both
/// exact integers), its product with fᵢ and that with gⱼ. Follows from the formula.
const PRODUCT_TERM_ROUNDINGS: usize = 3;

/// [`bernstein_product_of`] over finite ranges on their middles and radii: the product of the middles on numbers
/// ([`bernstein_product`]) and per coefficient a bound of what the radii of the factors and the roundings add. With
/// fᵢ = aᵢ ± rᵢ and gⱼ = bⱼ ± sⱼ and the weights wᵢⱼ of a coefficient (not negative, summing to 1), the coefficient of the
/// product of the ranges lies within Σ wᵢⱼ (|aᵢ| sⱼ + rᵢ |bⱼ| + rᵢ sⱼ) = Aₖ − Bₖ of that of the middles, A the product
/// of the polynomials |a| + r and |b| + s and B that of |a| and |b|, both of numbers that are not negative. Each of the
/// three products on numbers errs by at most γₖ times the product of the magnitudes (Bₖ for the middles, Aₖ and Bₖ for
/// themselves), k = [`PRODUCT_TERM_ROUNDINGS`] + T − 1 for the T terms of a coefficient (the first sum is exact),
/// γₖ = k u / (1 − k u) ≤ (k + 1) u; and below the normal numbers by less than the least normal number in all, every
/// one of the at most 4T operations of a coefficient erring by half a step of the subnormal numbers there. So the
/// coefficient lies within Aₖ − Bₖ + γ (Aₖ + 2 Bₖ) of that of the middles, every bound rounded up ([`UpperBound`]).
/// Where a range is not finite or a factor is longer than [`BERNSTEIN_CAPACITY`], the product term by term.
///
/// # Preconditions
/// As for [`bernstein_product`].
///
/// # Cost
/// Three products of O(m · n) operations on numbers, O(m + n) on bounds, no allocation; six arrays of
/// [`BERNSTEIN_CAPACITY`] numbers and three of twice that on the stack.
pub(crate) fn bernstein_product_around(f: &[Range], g: &[Range], out: &mut [Range]) {
    use crate::bound::UpperBound;
    // Finite ends whose sum is finite, so that the middle is a number.
    let finite = |r: &[Range]| r.iter().all(|c| (c.lo() + c.hi()).is_finite());
    if f.len() > BERNSTEIN_CAPACITY || g.len() > BERNSTEIN_CAPACITY || !finite(f) || !finite(g) {
        bernstein_product_by_terms(f, g, out);
        return;
    }
    let (m, n) = (f.len() - 1, g.len() - 1);
    // Per coefficient of a factor its middle, its magnitude and the magnitude grown by its radius about the middle.
    let parts = |ranges: &[Range]| {
        let mut middles = [0.0; BERNSTEIN_CAPACITY];
        let mut sizes = [0.0; BERNSTEIN_CAPACITY];
        let mut grown = [0.0; BERNSTEIN_CAPACITY];
        for (k, r) in ranges.iter().enumerate() {
            let middle = r.middle();
            middles[k] = middle;
            sizes[k] = middle.abs();
            grown[k] = (UpperBound::new(middle.abs()) + r.reach_from(middle)).value();
        }
        (middles, sizes, grown)
    };
    let (f_middles, f_sizes, f_grown) = parts(f);
    let (g_middles, g_sizes, g_grown) = parts(g);
    let (mut middle, mut sizes, mut grown) = (
        [0.0; 2 * BERNSTEIN_CAPACITY],
        [0.0; 2 * BERNSTEIN_CAPACITY],
        [0.0; 2 * BERNSTEIN_CAPACITY],
    );
    bernstein_product(&f_middles[..=m], &g_middles[..=n], &mut middle[..=m + n]);
    bernstein_product(&f_sizes[..=m], &g_sizes[..=n], &mut sizes[..=m + n]);
    bernstein_product(&f_grown[..=m], &g_grown[..=n], &mut grown[..=m + n]);
    let terms = m.min(n) + 1;
    let gamma = UpperBound::new((PRODUCT_TERM_ROUNDINGS + terms) as f64 * (f64::EPSILON / 2.0));
    for k in 0..=m + n {
        let (a, b) = (UpperBound::new(grown[k]), UpperBound::new(sizes[k]));
        // Aₖ − Bₖ rounded up: A ≥ B holds for the exact products, the bound for the computed ones.
        let spread = UpperBound::new(crate::compare::larger_exact(
            crate::bound::sum_up(grown[k], -sizes[k]),
            0.0,
            "a difference rounded up, of which no part below 0 is a radius; a tie changes nothing",
        ));
        let radius = spread + gamma * (a + b + b) + UpperBound::new(f64::MIN_POSITIVE);
        out[k] = Range::around(middle[k], radius.value());
    }
}

/// [`bernstein_product_of`] in two variables: the Bernstein coefficients of the product of two polynomials in
/// Bernstein form over the same rectangle, each with its coefficients row by row, `fv` and `gv` of them in a row
/// (`f[i · fv + j]` belongs to Bᵢ(u) · Bⱼ(v)), written to `out` row by row with fv + gv − 1 in a row. With the degrees
/// (m, n) of f and (m′, n′) of g,
/// (f · g)ₖₗ = Σ_{i+i′=k} binom(m, i) · binom(m′, i′) / binom(m + m′, k) · (fᵢ · gᵢ′)ₗ, the product of the rows i of f
/// and i′ of g term by term, as [`bernstein_product_of`] takes them where the arithmetic has no other product. Over
/// ranges each coefficient holds that of the exact product.
///
/// A polynomial of one variable is one of one row, or of one coefficient in every row.
///
/// # Preconditions
/// `fv` and `gv` are positive and divide the lengths of `f` and `g`, which are not empty; `out` has at least
/// (rows of f + rows of g − 1) · (fv + gv − 1) places, and a row of it at most [`BERNSTEIN_CAPACITY`].
///
/// # Cost
/// Two operations of the arithmetic per pair of coefficients of f and g, and per row of f two per pair of a coefficient
/// of the row with one of a row of g, for their weights, which serve every row of g; no allocation, a table of
/// ⌊(capacity + 1) / 2⌋ · ⌈(capacity + 1) / 2⌉ numbers of the arithmetic on the stack.
///
/// # Examples
/// ```
/// use pm_numerics::bernstein_product_over;
///
/// // u · v over the unit square, each factor bilinear: u = (0, 0; 1, 1) row by row, v = (0, 1; 0, 1).
/// let (u, v) = ([0.0, 0.0, 1.0, 1.0], [0.0, 1.0, 0.0, 1.0]);
/// let mut out = [0.0; 9];
/// bernstein_product_over(&u, 2, &v, 2, &mut out);
/// // Biquadratic, with the value at the corner (1, 1) in its last coefficient and at the others zero.
/// assert_eq!((out[0], out[2], out[6], out[8]), (0.0, 0.0, 0.0, 1.0));
/// // The middle coefficient of u · v: a quarter, the value of the bilinear u · v there.
/// assert!((out[4] - 0.25).abs() < 1e-15);
/// ```
pub fn bernstein_product_over<S: JetScalar>(f: &[S], fv: usize, g: &[S], gv: usize, out: &mut [S]) {
    assert!(
        fv > 0 && gv > 0 && !f.is_empty() && !g.is_empty() && f.len().is_multiple_of(fv) && g.len().is_multiple_of(gv),
        "a product of polynomials in two variables has factors of whole rows, got {} in rows of {fv} and {} in rows \
         of {gv}",
        f.len(),
        g.len()
    );
    let (fu, gu) = (f.len() / fv, g.len() / gv);
    let width = fv + gv - 1;
    assert!(
        width <= BERNSTEIN_CAPACITY && out.len() >= (fu + gu - 1) * width,
        "the product needs {} rows of {width} places, a row at most {BERNSTEIN_CAPACITY}, got {} places",
        fu + gu - 1,
        out.len()
    );
    let zero = S::constant(0.0);
    for slot in out.iter_mut().take((fu + gu - 1) * width) {
        *slot = zero;
    }
    let (m, n) = (fu - 1, gu - 1);
    let (mv, nv) = (fv - 1, gv - 1);
    let mut row = [zero; BERNSTEIN_CAPACITY];
    let mut weighed = [zero; PRODUCT_TERMS];
    for (i, of_f) in f.chunks_exact(fv).enumerate() {
        // The coefficients of the row i of f times the weights of their terms in a product of rows, as
        // [`bernstein_product_of`] weighs them: the same for the product with every row of g.
        product_weights(mv, nv, |j, l, numerator, denominator| {
            weighed[j * gv + l] = of_f[j].times(S::constant(numerator).over(S::constant(denominator)));
        });
        for (k, of_g) in g.chunks_exact(gv).enumerate() {
            // The product of the rows i of f and k of g, the terms summed as [`bernstein_product_of`] sums them.
            for slot in &mut row[..width] {
                *slot = zero;
            }
            for (j, weighed) in weighed.chunks_exact(gv).take(fv).enumerate() {
                for (l, (&g_l, &f_j)) in of_g.iter().zip(weighed).enumerate() {
                    row[j + l] = row[j + l].plus(g_l.times(f_j));
                }
            }
            let weight = S::constant(binomial(m, i) * binomial(n, k)).over(S::constant(binomial(m + n, i + k)));
            let at = (i + k) * width;
            for (slot, &term) in out[at..at + width].iter_mut().zip(&row[..width]) {
                *slot = slot.plus(term.times(weight));
            }
        }
    }
}

/// The k-th derivative at `x` of the polynomial with the coefficients `power` in the power basis (`power[i]` belongs to
/// xⁱ), the value for k = 0: Horner's scheme on the derivative. Each coefficient of the derivative is formed where
/// Horner's scheme takes it, c_{j+k} · (j + k) · … · (j + 1) multiplied in the order of k differentiations of the
/// coefficients, so that the result has the bits of differentiating a copy k times.
///
/// # Preconditions
/// k < N: a derivative above the degree is zero, which the caller knows without asking.
///
/// # Cost
/// O((N − k) · (k + 1)) operations on `P`, no allocation.
///
/// # Examples
/// ```
/// use pm_numerics::power_derivative;
///
/// // 1 + 2x + 3x² and its first derivative 2 + 6x, at 2.
/// assert_eq!(power_derivative(&[1.0, 2.0, 3.0], 2.0, 0), 17.0);
/// assert_eq!(power_derivative(&[1.0, 2.0, 3.0], 2.0, 1), 14.0);
/// ```
#[inline]
pub fn power_derivative<P: VectorSpace, const N: usize>(power: &[P; N], x: f64, k: usize) -> P {
    assert!(k < N, "the derivative {k} of a polynomial with {N} coefficients");
    // The k-th derivative has degree n = N − 1 − k and the coefficients c_{j+k} · (j + k) · … · (j + 1).
    let n = N - 1 - k;
    let coefficient = |j: usize| (j + 1..=j + k).rev().fold(power[j + k], |c, m| c * m as f64);
    let mut value = coefficient(n);
    for j in (0..n).rev() {
        value = value * x + coefficient(j);
    }
    value
}

/// The value at `x` of the polynomial with the coefficients `power` in the power basis (`power[i]` belongs to xⁱ) and
/// its derivatives in x up to `order`: place k of the result is the k-th derivative; those above `order`, or above the
/// degree, are zero, and the result ends after M places. One pass of Horner's scheme per order ([`power_derivative`]).
///
/// # Preconditions
/// N > 0.
///
/// # Cost
/// O(N · order) operations on `P`, no allocation.
pub fn power_derivatives<P: VectorSpace, const N: usize, const M: usize>(
    power: &[P; N],
    x: f64,
    order: usize,
) -> [P; M] {
    assert!(N > 0, "a polynomial has a coefficient");
    std::array::from_fn(|k| {
        if k <= order.min(N - 1) {
            power_derivative(power, x, k)
        } else {
            P::ZERO
        }
    })
}

/// The most coefficients of a polynomial that [`bernstein_within`] bounds: the squared distance of a point from a NURBS
/// curve of the highest degree, 11, has the degree 22. The halves live on the stack, including the enclosures of the
/// rounding.
pub const BERNSTEIN_BOUND_CAPACITY: usize = 2 * 11 + 1;

/// The most halvings of [`bernstein_within`] down one way: 52, after which a part of [0, 1] is 2⁻⁵² wide, the spacing
/// of `f64` at 1, and has no width left to halve near 1. A maximum that touches the bound within the rounding is
/// undecided there.
pub const BERNSTEIN_BOUND_HALVINGS: usize = 52;

/// Whether a polynomial in Bernstein form stays at or below a bound, see [`bernstein_within`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BernsteinBound {
    /// Proven: every value over [0, 1] is at most the bound, by the hulls of the coefficients of parts of the range.
    Within,
    /// The value at x, an end of a part (computed by de Casteljau), lies above the bound.
    Beyond(f64),
    /// Neither proven after [`BERNSTEIN_BOUND_HALVINGS`] halvings about x: the largest value lies within the rounding
    /// of the bound.
    Undecided(f64),
}

/// Whether the polynomial with the Bernstein coefficients `c` over [0, 1] stays at or below `bound` (e.g. a coordinate
/// of a curve in a parameter plane against the end of the domain of its surface, the bound given with the resolution
/// it may reach beyond): every coefficient at most the bound proves it at once (the polynomial lies in the hull of
/// its coefficients); otherwise the parts whose hull reaches beyond are halved (de Casteljau) until each lies within,
/// or a value at an end of a part lies beyond. A hull that reaches beyond while the polynomial does not shrinks by the
/// square of the width of the part, so a touch of the bound from below takes about a dozen halvings near the touch.
///
/// Comparisons with operators: the coefficients against the bound, as given by the caller, who chooses on which side
/// a value at the bound lies.
///
/// # Preconditions
/// `c` has 1 to [`BERNSTEIN_BOUND_CAPACITY`] coefficients, all finite; `bound` is finite.
///
/// # Cost
/// O(n) where the hull lies within; otherwise O(n²) per part halved, the parts depth first on the stack (two of n
/// enclosed coefficients per halving on the way down, at most [`BERNSTEIN_BOUND_HALVINGS`] of them), no allocation.
///
/// # Examples
/// ```
/// use pm_numerics::{BernsteinBound, bernstein_within};
///
/// // 2 (1 − x) x has its largest value 0.5 at the middle, though its middle coefficient is 1.
/// assert_eq!(bernstein_within(&[0.0, 1.0, 0.0], 0.6), BernsteinBound::Within);
/// assert_eq!(bernstein_within(&[0.0, 1.0, 0.0], 0.4), BernsteinBound::Beyond(0.5));
/// ```
pub fn bernstein_within(c: &[f64], bound: f64) -> BernsteinBound {
    assert!(
        !c.is_empty() && c.len() <= BERNSTEIN_BOUND_CAPACITY,
        "a bounded polynomial has 1 to {BERNSTEIN_BOUND_CAPACITY} coefficients, got {}",
        c.len()
    );
    assert!(
        c.iter().all(|x| x.is_finite()) && bound.is_finite(),
        "a polynomial is bounded with finite coefficients against a finite bound, got {c:?} against {bound}"
    );
    with_places::<BERNSTEIN_BOUND_CAPACITY, _, _>(c.len(), Range::point(0.0), |ranges| {
        for (slot, &value) in ranges.iter_mut().zip(c) {
            *slot = Range::point(value);
        }
        bernstein_within_of(ranges, bound)
    })
}

/// [`bernstein_within`] in the arithmetic of the coefficients ([`Bounded`]): over ranges, which hold the rounding of the
/// cuts, the proof of [`bernstein_within`] for every polynomial with coefficients in them; over numbers for a caller
/// whose `bound` carries the rounding of its coefficients, to which every halving adds at most half a unit of the last
/// place of the largest coefficient per degree, for a fraction of the operations.
///
/// # Preconditions
/// `c` has 1 to [`BERNSTEIN_BOUND_CAPACITY`] coefficients, none of them NaN; `bound` is finite.
///
/// # Cost
/// As for [`bernstein_within`].
///
/// # Examples
/// ```
/// use pm_numerics::{BernsteinBound, Range, bernstein_within_of};
///
/// assert_eq!(bernstein_within_of(&[0.0, 1.0, 0.0], 0.4), BernsteinBound::Beyond(0.5));
/// // Coefficients known up to 0.1: none of the polynomials reaches beyond 0.65.
/// let c = [0.0, 1.0, 0.0].map(|x| Range::new(x - 0.1, x + 0.1));
/// assert_eq!(bernstein_within_of(&c, 0.65), BernsteinBound::Within);
/// ```
pub fn bernstein_within_of<S: Bounded>(c: &[S], bound: f64) -> BernsteinBound {
    assert!(
        !c.is_empty() && c.len() <= BERNSTEIN_BOUND_CAPACITY,
        "a bounded polynomial has 1 to {BERNSTEIN_BOUND_CAPACITY} coefficients, got {}",
        c.len()
    );
    part_within(c, bound, (0.0, 1.0), 0)
}

/// [`bernstein_within_of`] of the part (a, b) of [0, 1] with the coefficients `part`, after `depth` halvings. The half
/// towards 0 is decided first.
fn part_within<S: Bounded>(part: &[S], bound: f64, (a, b): (f64, f64), depth: usize) -> BernsteinBound {
    let n = part.len();
    if part.iter().all(|c| c.greatest() <= bound) {
        return BernsteinBound::Within;
    }
    if part[0].least() > bound {
        return BernsteinBound::Beyond(a);
    }
    if part[n - 1].least() > bound {
        return BernsteinBound::Beyond(b);
    }
    let middle = (a + b) / 2.0;
    if depth == BERNSTEIN_BOUND_HALVINGS {
        return BernsteinBound::Undecided(middle);
    }
    let half = |a: S, b: S| a.scaled(0.5).plus(b.scaled(0.5));
    with_places::<BERNSTEIN_BOUND_CAPACITY, _, _>(n, part[0], |cut| {
        cut.copy_from_slice(part);
        left_part(cut, 1, half);
        match part_within(cut, bound, (a, middle), depth + 1) {
            BernsteinBound::Within => {
                cut.copy_from_slice(part);
                right_part(cut, 1, half);
                part_within(cut, bound, (middle, b), depth + 1)
            }
            decided @ (BernsteinBound::Beyond(_) | BernsteinBound::Undecided(_)) => decided,
        }
    })
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use super::*;

    /// The polynomial in the power basis at x, by Horner's scheme.
    fn horner<const N: usize>(power: &[f64; N], x: f64) -> f64 {
        let [value] = power_derivatives(power, x, 0);
        value
    }

    /// 1 − 2x + 0.5x² + 3x³.
    const CUBIC: [f64; 4] = [1.0, -2.0, 0.5, 3.0];

    fn cubic_bernstein() -> [f64; 4] {
        let mut b = [0.0; 4];
        power_to_bernstein(&CUBIC, &mut b);
        b
    }

    #[test]
    fn a_polynomial_raised_in_degree_has_the_same_values() {
        let c = cubic_bernstein();
        let mut raised = [0.0; 6];
        bernstein_elevate(&c, &mut raised);
        // The ends stay; every value of the polynomial stays.
        assert_eq!((raised[0], raised[5]), (c[0], c[3]));
        for k in 0..=8 {
            let x = k as f64 / 8.0;
            let (before, slope_before) = bernstein_value_and_slope(&c, x);
            let (after, slope_after) = bernstein_value_and_slope(&raised, x);
            assert!((before - after).abs() < 1e-14, "value at {x}");
            assert!((slope_before - slope_after).abs() < 1e-13, "slope at {x}");
        }
    }

    #[test]
    fn a_rise_by_two_degrees_is_two_rises_by_one() {
        let c = cubic_bernstein();
        let (mut once, mut twice, mut quartic) = ([0.0; 6], [0.0; 6], [0.0; 5]);
        bernstein_elevate(&c, &mut once);
        bernstein_elevate(&c, &mut quartic);
        bernstein_elevate(&quartic, &mut twice);
        for (a, b) in once.iter().zip(&twice) {
            assert_eq!(a.to_bits(), b.to_bits());
        }
        // The same degree is a copy.
        let mut same = [0.0; 4];
        bernstein_elevate(&c, &mut same);
        assert_eq!(same, c);
    }

    #[test]
    fn the_elevation_of_points_is_that_of_each_coordinate() {
        let c = [
            Vec3::new(0.0, 1.0, 2.0),
            Vec3::new(3.0, -1.0, 0.5),
            Vec3::new(-2.0, 4.0, 1.0),
        ];
        let mut raised = [Vec3::ZERO; 4];
        bernstein_elevate(&c, &mut raised);
        for axis in 0..3 {
            let (mut coordinate, mut expected) = ([0.0; 3], [0.0; 4]);
            for i in 0..3 {
                coordinate[i] = [c[i].x, c[i].y, c[i].z][axis];
            }
            bernstein_elevate(&coordinate, &mut expected);
            for i in 0..4 {
                assert_eq!(
                    [raised[i].x, raised[i].y, raised[i].z][axis].to_bits(),
                    expected[i].to_bits()
                );
            }
        }
    }

    #[test]
    #[should_panic(expected = "not raised")]
    fn a_degree_is_not_lowered_by_elevation() {
        bernstein_elevate(&[1.0, 2.0, 3.0], &mut [0.0; 2]);
    }

    #[test]
    fn the_elevation_matrix_is_the_elevation() {
        let (from, to) = (3, 5);
        let matrix = bernstein_elevation_matrix(from, to);
        assert_eq!((matrix.rows(), matrix.columns()), (to + 1, from + 1));
        let c = cubic_bernstein();
        let mut raised = [0.0; 6];
        bernstein_elevate(&c, &mut raised);
        let by_matrix = matrix.mul_vector(&crate::Vector::from_values(c.to_vec()));
        for (a, b) in raised.iter().zip(by_matrix.values()) {
            assert!((a - b).abs() < 1e-15);
        }
        // Every row sums to 1: the constant 1 stays 1.
        for j in 0..=to {
            assert!((matrix.row(j).iter().sum::<f64>() - 1.0).abs() < 1e-15, "row {j}");
        }
        // No rise is the identity.
        assert_eq!(bernstein_elevation_matrix(2, 2), Matrix::identity(3));
    }

    #[test]
    fn the_gram_matrix_holds_the_integrals_of_the_products_of_the_basis() {
        for n in 0..=6 {
            let gram = bernstein_gram(n);
            for i in 0..=n {
                for j in 0..=n {
                    // The product of two basis functions has the coefficients of the product; a Bernstein
                    // basis function of degree m integrates to 1 / (m + 1), so the integral is their sum over 2n + 1.
                    let (mut f, mut g) = (vec![0.0; n + 1], vec![0.0; n + 1]);
                    f[i] = 1.0;
                    g[j] = 1.0;
                    let mut product = vec![0.0; 2 * n + 1];
                    bernstein_product(&f, &g, &mut product);
                    let integral = product.iter().sum::<f64>() / (2 * n + 1) as f64;
                    assert!((gram[(i, j)] - integral).abs() < 1e-15, "degree {n} entry ({i}, {j})");
                }
            }
            // The partition of unity: the integral of 1 · 1 is the sum of all entries.
            let total: f64 = gram.values().iter().sum();
            assert!((total - 1.0).abs() < 1e-14, "degree {n}");
        }
    }

    #[test]
    fn the_derivative_gram_matrix_holds_the_integrals_of_the_products_of_the_derivatives_of_the_basis() {
        for n in 1..=6 {
            for a in 0..=n {
                let gram = bernstein_derivative_gram(n, a);
                // The derivative of the basis function i as a polynomial of degree n − a: n! / (n − a)! · Δᵃ e_i,
                // formed by the repeated difference n · Δ, which differentiates once.
                let derivative = |i: usize| {
                    let mut c = vec![0.0; n + 1];
                    c[i] = 1.0;
                    for step in 0..a {
                        let degree = (n - step) as f64;
                        c = (0..c.len() - 1).map(|j| (c[j + 1] - c[j]) * degree).collect();
                    }
                    c
                };
                for i in 0..=n {
                    for j in 0..=n {
                        let (f, g) = (derivative(i), derivative(j));
                        let mut product = vec![0.0; f.len() + g.len() - 1];
                        bernstein_product(&f, &g, &mut product);
                        let integral = product.iter().sum::<f64>() / product.len() as f64;
                        assert!(
                            (gram[(i, j)] - integral).abs() < 1e-12 * (1.0 + integral.abs()),
                            "degree {n} order {a} entry ({i}, {j}): {} against {integral}",
                            gram[(i, j)]
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn the_derivative_gram_matrix_of_order_zero_is_the_gram_matrix() {
        for n in 0..=8 {
            assert_eq!(bernstein_derivative_gram(n, 0), bernstein_gram(n));
        }
    }

    #[test]
    fn the_null_space_of_a_derivative_gram_matrix_is_the_polynomials_below_the_order() {
        // The coefficients of a polynomial of degree below a are in the null space of the a-th difference: the points
        // of an affine function for a = 2, of a parabola for a = 3.
        let n = 5;
        let affine: Vec<f64> = (0..=n).map(|i| 2.0 + 3.0 * i as f64).collect();
        let parabola: Vec<f64> = (0..=n).map(|i| 1.0 + (i * i) as f64).collect();
        let norm = |g: &Matrix, c: &[f64]| {
            let v = crate::Vector::from_values(c.to_vec());
            g.mul_vector(&v).values().iter().zip(c).map(|(a, b)| a * b).sum::<f64>()
        };
        assert!(norm(&bernstein_derivative_gram(n, 2), &affine).abs() < 1e-8);
        assert!(norm(&bernstein_derivative_gram(n, 3), &affine).abs() < 1e-8);
        assert!(norm(&bernstein_derivative_gram(n, 3), &parabola).abs() < 1e-8);
        assert!(norm(&bernstein_derivative_gram(n, 2), &parabola) > 1.0);
    }

    #[test]
    #[should_panic(expected = "is zero")]
    fn a_derivative_beyond_the_degree_is_a_bug() {
        bernstein_derivative_gram(3, 4);
    }

    #[test]
    fn the_gram_matrix_is_positive_definite() {
        // Its Cholesky decomposition exists: a polynomial that is not zero has a squared norm above zero.
        for n in 1..=8 {
            assert!(bernstein_gram(n).cholesky().is_ok(), "degree {n}");
        }
    }

    #[test]
    #[should_panic(expected = "Gram matrix")]
    fn the_gram_matrix_of_a_degree_beyond_the_table_is_a_bug() {
        bernstein_gram(26);
    }

    #[test]
    fn the_table_of_binomials_is_the_rounded_product() {
        for n in 0..BINOMIAL_TABLE_SIZE + 2 {
            for k in 0..=n + 1 {
                assert_eq!(
                    binomial(n, k).to_bits(),
                    binomial_product(n, k).to_bits(),
                    "binom({n}, {k})"
                );
            }
        }
    }

    #[test]
    fn rows_split_at_once_are_the_polynomials_split_alone_bit_for_bit() {
        let bits = |c: &[f64]| c.iter().map(|x| x.to_bits()).collect::<Vec<u64>>();
        for (rows, across) in [(1, 1), (4, 1), (4, 4), (6, 6), (3, 5), (10, 2)] {
            let c: Vec<f64> = (0..rows * across).map(|k| crate::math::sin(1.7 * k as f64)).collect();
            for x in [0.0, 0.3, 1.0] {
                let (mut left, mut right) = (c.clone(), c.clone());
                bernstein_split_rows_left(&mut left, across, x);
                bernstein_split_rows_right(&mut right, across, x);
                for j in 0..across {
                    let of = |c: &[f64]| -> Vec<f64> { (0..rows).map(|i| c[i * across + j]).collect() };
                    let (mut alone_left, mut alone_right) = (of(&c), of(&c));
                    bernstein_split_left(&mut alone_left, x);
                    bernstein_split_right(&mut alone_right, x);
                    assert_eq!(bits(&of(&left)), bits(&alone_left), "{rows} × {across} at {x}");
                    assert_eq!(bits(&of(&right)), bits(&alone_right), "{rows} × {across} at {x}");
                }
            }
        }
    }

    #[test]
    #[should_panic(expected = "5 coefficients in rows of 2")]
    fn a_part_of_a_row_is_a_bug() {
        bernstein_split_rows_left(&mut [0.0; 5], 2, 0.5);
    }

    #[test]
    fn binomials_are_exact() {
        assert_eq!(binomial(5, 2), 10.0);
        assert_eq!(binomial(32, 16), 601_080_390.0);
        assert_eq!(binomial(50, 25), 126_410_606_437_752.0);
        assert_eq!(binomial(3, 0), 1.0);
        assert_eq!(binomial(3, 4), 0.0);
    }

    #[test]
    fn the_value_and_slope_are_those_of_the_power_form() {
        let b = cubic_bernstein();
        for x in [0.0, 0.3, 0.5, 1.0, -0.4, 1.7] {
            let (value, slope) = bernstein_value_and_slope(&b, x);
            assert!((value - horner(&CUBIC, x)).abs() < 1e-13, "value at {x}");
            let derivative = -2.0 + x + 9.0 * x * x;
            assert!((slope - derivative).abs() < 1e-13, "slope at {x}");
        }
        assert_eq!(bernstein_value_and_slope(&[2.5], 0.3), (2.5, 0.0));
        assert_eq!(bernstein_value_and_slope(&b, 0.0).0, b[0]);
        assert_eq!(bernstein_value_and_slope(&b, 1.0).0, b[3]);
    }

    #[test]
    fn the_value_of_points_is_that_of_each_coordinate() {
        let points = [Vec2::new(0.0, 1.0), Vec2::new(2.0, -1.0), Vec2::new(3.0, 4.0)];
        let (value, slope) = bernstein_value_and_slope(&points, 0.25);
        let (x, dx) = bernstein_value_and_slope(&points.map(|p| p.x), 0.25);
        let (y, dy) = bernstein_value_and_slope(&points.map(|p| p.y), 0.25);
        assert_eq!(value, Vec2::new(x, y));
        assert_eq!(slope, Vec2::new(dx, dy));
    }

    #[test]
    #[should_panic(expected = "coefficients")]
    fn a_polynomial_beyond_the_capacity_is_a_bug() {
        bernstein_value_and_slope(&[0.0; BERNSTEIN_CAPACITY + 1], 0.5);
    }

    #[test]
    fn the_parts_of_a_split_are_the_same_polynomial() {
        let b = cubic_bernstein();
        for x in [0.5, 0.2, 0.9] {
            let (mut left, mut right) = (b, b);
            bernstein_split_left(&mut left, x);
            bernstein_split_right(&mut right, x);
            for k in 0..=10 {
                let s = k as f64 / 10.0;
                let on_left = bernstein_value_and_slope(&left, s).0;
                let on_right = bernstein_value_and_slope(&right, s).0;
                assert!((on_left - horner(&CUBIC, x * s)).abs() < 1e-13, "left at {s}");
                assert!(
                    (on_right - horner(&CUBIC, x + (1.0 - x) * s)).abs() < 1e-13,
                    "right at {s}"
                );
            }
            // Both parts meet at the point of the split.
            assert_eq!(left[3], right[0]);
        }
        let mut constant = [4.0];
        bernstein_split_left(&mut constant, 0.3);
        bernstein_split_right(&mut constant, 0.3);
        assert_eq!(constant, [4.0]);
    }

    /// The generalized scheme of Horner, every order in one pass over the coefficients: another way to the same numbers.
    fn derivatives_in_one_pass<const M: usize>(power: &[Vec3], x: f64) -> [Vec3; M] {
        let mut out = [Vec3::ZERO; M];
        for &coefficient in power.iter().rev() {
            for k in (1..M).rev() {
                out[k] = out[k] * x + out[k - 1];
            }
            out[0] = out[0] * x + coefficient;
        }
        let mut factorial = 1.0;
        for (k, slot) in out.iter_mut().enumerate().skip(1) {
            factorial *= k as f64;
            *slot = *slot * factorial;
        }
        out
    }

    #[test]
    fn the_derivatives_in_the_power_basis_agree_with_one_pass_over_the_coefficients() {
        let power = [
            Vec3::new(1.0, -2.0, 0.5),
            Vec3::new(0.0, 3.0, 1.0),
            Vec3::new(-1.5, 0.0, 2.0),
            Vec3::new(4.0, 1.0, -1.0),
            Vec3::new(0.5, -0.5, 3.0),
        ];
        for x in [-1.25, 0.0, 0.3, 2.0] {
            let by_order: [Vec3; 4] = power_derivatives(&power, x, 3);
            let in_one_pass: [Vec3; 4] = derivatives_in_one_pass(&power, x);
            for k in 0..4 {
                assert!(by_order[k].dist(in_one_pass[k]) < 1e-11, "order {k} at {x}");
            }
        }
    }

    #[test]
    fn the_derivative_in_the_power_basis_is_the_limit_of_the_differences() {
        let power = [2.0, -1.0, 0.5, 3.0];
        let (x, h) = (0.7, 1e-6);
        let [value, slope] = power_derivatives(&power, x, 1);
        assert_eq!(value, horner(&power, x));
        let difference = (horner(&power, x + h) - horner(&power, x - h)) / (2.0 * h);
        assert!((slope - difference).abs() < 1e-8, "{slope} {difference}");
    }

    #[test]
    fn the_derivatives_above_the_degree_vanish() {
        assert_eq!(power_derivatives(&[1.0, 2.0, 3.0], 2.0, 4), [17.0, 14.0, 6.0, 0.0, 0.0]);
    }

    #[test]
    fn the_derivatives_above_the_order_are_left_out() {
        assert_eq!(power_derivatives(&[1.0, 2.0, 3.0], 2.0, 1), [17.0, 14.0, 0.0]);
    }

    #[test]
    fn one_derivative_is_the_place_of_all_derivatives() {
        let power = [0.5, -1.25, 3.0, 0.75, -2.0, 0.125];
        let all: [f64; 6] = power_derivatives(&power, 1.5, 5);
        for (k, &value) in all.iter().enumerate() {
            assert_eq!(power_derivative(&power, 1.5, k).to_bits(), value.to_bits(), "{k}");
        }
    }

    #[test]
    #[should_panic(expected = "the derivative 3 of a polynomial with 3 coefficients")]
    fn a_derivative_beyond_the_coefficients_is_a_bug() {
        let _: f64 = power_derivative(&[1.0, 2.0, 3.0], 0.0, 3);
    }

    #[test]
    #[should_panic(expected = "has a coefficient")]
    fn a_polynomial_without_coefficients_is_a_bug() {
        let [_]: [f64; 1] = power_derivatives(&[], 0.0, 0);
    }

    #[test]
    fn the_bases_convert_back_and_forth() {
        let b = cubic_bernstein();
        let mut power = [0.0; 4];
        bernstein_to_power(&b, &mut power);
        for (c, expected) in power.iter().zip(CUBIC) {
            assert!((c - expected).abs() < 1e-14, "{power:?}");
        }
        // A line in the power basis has its values at 0 and 1 as Bernstein coefficients.
        let mut line = [0.0; 2];
        power_to_bernstein(&[-1.0, 4.0], &mut line);
        assert_eq!(line, [-1.0, 3.0]);
    }

    #[test]
    fn a_product_in_bernstein_form_is_the_product_of_the_values() {
        let f = [1.0, 3.0, 2.0];
        let g = [Vec2::new(1.0, 0.0), Vec2::new(-1.0, 2.0)];
        let mut out = [Vec2::ZERO; 4];
        bernstein_product(&f, &g, &mut out);
        for k in 0..=10 {
            let x = k as f64 / 10.0;
            let product = bernstein_value_and_slope(&g, x).0 * bernstein_value_and_slope(&f, x).0;
            assert!((bernstein_value_and_slope(&out, x).0 - product).length() < 1e-14);
        }
    }

    #[test]
    fn a_product_over_ranges_holds_the_product_over_numbers_and_over_numbers_is_the_same() {
        use crate::range::Range;
        let f = [1.0, 3.0, 2.0];
        let g = [0.1, -1.0 / 3.0];
        let mut numbers = [0.0; 4];
        bernstein_product(&f, &g, &mut numbers);
        let mut same = [0.0; 4];
        bernstein_product_of(&f, &g, &mut same);
        assert_eq!(numbers, same);
        // Over ranges of single numbers, on the middles and by terms: both hold the product, each within a few
        // roundings of the magnitudes of its terms (at most 3 · 3 here, γ of five roundings on each side).
        let mut ranges = [Range::point(0.0); 4];
        bernstein_product_of(&f.map(Range::point), &g.map(Range::point), &mut ranges);
        let mut by_terms = [Range::point(0.0); 4];
        bernstein_product_by_terms(&f.map(Range::point), &g.map(Range::point), &mut by_terms);
        for ((r, t), x) in ranges.iter().zip(by_terms).zip(numbers) {
            assert!(r.lo() <= x && x <= r.hi() && r.hi() - r.lo() <= 1e-14, "{r:?} {x}");
            assert!(t.lo() <= x && x <= t.hi() && t.hi() - t.lo() <= 1e-15, "{t:?} {x}");
        }
    }

    /// x · d ≤ n exactly, for an integer d and an integer n that are numbers: by the rounded product and its error.
    fn at_most_exactly(x: f64, d: f64, n: f64) -> bool {
        let (p, e) = crate::exact::two_product(x, d);
        p < n || (p == n && e <= 0.0)
    }

    #[test]
    fn a_product_on_the_middles_holds_the_exact_product_and_meets_the_product_by_terms() {
        use crate::range::Range;
        // Ranges with integer ends and integer places in them: the exact coefficient of the product of two places is
        // the integer Σ binom(m, i) · binom(n, j) · fᵢ · gⱼ over binom(m + n, k), compared exactly.
        let mut state: u64 = 0x2545_f491_4f6c_dd1d;
        let mut next = |count: u64| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state % count) as f64
        };
        for (m, n) in [(0, 0), (1, 3), (3, 3), (5, 2), (5, 5), (8, 4)] {
            for _ in 0..40 {
                let width = [0.0, 1.0, 7.0][next(3) as usize];
                let mut range = || {
                    let lo = next(201) - 100.0;
                    Range::new(lo, lo + width)
                };
                let f: Vec<Range> = (0..=m).map(|_| range()).collect();
                let g: Vec<Range> = (0..=n).map(|_| range()).collect();
                let mut around = vec![Range::point(0.0); m + n + 1];
                bernstein_product_around(&f, &g, &mut around);
                let mut by_terms = vec![Range::point(0.0); m + n + 1];
                bernstein_product_by_terms(&f, &g, &mut by_terms);
                for _ in 0..8 {
                    let mut place = |r: &Range| r.lo() + next(width as u64 + 1);
                    let (fp, gp): (Vec<f64>, Vec<f64>) =
                        (f.iter().map(&mut place).collect(), g.iter().map(&mut place).collect());
                    for k in 0..=m + n {
                        let numerator: f64 = (0..=m)
                            .filter(|&i| k >= i && k - i <= n)
                            .map(|i| binomial(m, i) * binomial(n, k - i) * fp[i] * gp[k - i])
                            .sum();
                        let d = binomial(m + n, k);
                        let r = around[k];
                        assert!(at_most_exactly(r.lo(), d, numerator) && at_most_exactly(-r.hi(), d, -numerator));
                    }
                }
                for (a, b) in around.iter().zip(&by_terms) {
                    assert!(a.meet_exact(*b).is_some(), "{a:?} meets {b:?}");
                    assert!(
                        a.hi() - a.lo() <= (b.hi() - b.lo()) * 4.0 + 1e-10,
                        "{a:?} against {b:?}"
                    );
                }
            }
        }
        // Not finite: the product by terms.
        let f = [Range::new(f64::NEG_INFINITY, 1.0), Range::point(2.0)];
        let g = [Range::point(1.0)];
        let (mut a, mut b) = ([Range::point(0.0); 2], [Range::point(0.0); 2]);
        bernstein_product_around(&f, &g, &mut a);
        bernstein_product_by_terms(&f, &g, &mut b);
        assert_eq!(a, b);
    }

    /// The value at (u, v) of a polynomial in Bernstein form in two variables with `per_row` coefficients in a row:
    /// each row at v, then the values of the rows at u.
    fn value_over(coefficients: &[f64], per_row: usize, u: f64, v: f64) -> f64 {
        let rows: Vec<f64> = coefficients
            .chunks_exact(per_row)
            .map(|row| bernstein_value_and_slope(row, v).0)
            .collect();
        bernstein_value_and_slope(&rows, u).0
    }

    #[test]
    fn a_product_in_two_variables_is_the_product_of_the_values() {
        // Degrees (2, 1) and (1, 3): the product has the degrees (3, 4), twenty coefficients.
        let f = [1.0, 3.0, -2.0, 0.5, 4.0, 1.5];
        let g = [0.25, -1.0, 2.0, 1.0, 3.0, 0.0, -0.5, 1.0];
        let mut out = [0.0; 20];
        bernstein_product_over(&f, 2, &g, 4, &mut out);
        for i in 0..=4 {
            for j in 0..=4 {
                let (u, v) = (f64::from(i) / 4.0, f64::from(j) / 4.0);
                let product = value_over(&f, 2, u, v) * value_over(&g, 4, u, v);
                assert!((value_over(&out, 5, u, v) - product).abs() < 1e-13, "at ({u}, {v})");
            }
        }
    }

    #[test]
    fn a_product_in_two_variables_of_polynomials_of_one_is_the_product_in_one() {
        // One coefficient in every row (polynomials of u) and one row (polynomials of v): the special cases against
        // the product in one variable.
        let (f, g) = ([1.0, 3.0, 2.0], [0.1, -1.0 / 3.0]);
        let mut one = [0.0; 4];
        bernstein_product_of(&f, &g, &mut one);
        let (mut along_u, mut along_v) = ([0.0; 4], [0.0; 4]);
        bernstein_product_over(&f, 1, &g, 1, &mut along_u);
        bernstein_product_over(&f, 3, &g, 2, &mut along_v);
        for k in 0..4 {
            assert!(
                (along_u[k] - one[k]).abs() < 1e-15 && along_v[k] == one[k],
                "coefficient {k}"
            );
        }
    }

    #[test]
    fn a_product_in_two_variables_sums_the_products_of_its_rows_to_the_bit() {
        // The general case of the definition: every pair of rows multiplied by the product in one variable and weighed
        // into its row of the result, over ranges, whose ends round outward at every operation.
        use crate::range::Range;
        let f = [1.0, 1.0 / 3.0, -2.0, 0.5, 0.7, -1.0 / 7.0].map(Range::point);
        let g = [0.1, -1.0 / 7.0, 2.0, 1.0, 3.0, 0.3].map(Range::point);
        let (fv, gv) = (2, 3);
        let mut product = [Range::point(0.0); 16];
        bernstein_product_over(&f, fv, &g, gv, &mut product);
        let mut expected = [Range::point(0.0); 16];
        for (i, of_f) in f.chunks_exact(fv).enumerate() {
            for (k, of_g) in g.chunks_exact(gv).enumerate() {
                let mut row = [Range::point(0.0); 4];
                bernstein_product_by_terms(of_f, of_g, &mut row);
                let weight = Range::point(binomial(2, i) * binomial(1, k)).over(Range::point(binomial(3, i + k)));
                for (slot, term) in expected[(i + k) * 4..(i + k + 1) * 4].iter_mut().zip(row) {
                    *slot = slot.plus(term.times(weight));
                }
            }
        }
        assert_eq!(product, expected);
    }

    #[test]
    fn a_product_in_two_variables_over_ranges_holds_the_product_over_numbers() {
        use crate::range::Range;
        let f = [1.0, 1.0 / 3.0, -2.0, 0.5];
        let g = [0.1, -1.0 / 7.0, 2.0, 1.0, 3.0, 0.3];
        let mut numbers = [0.0; 12];
        bernstein_product_over(&f, 2, &g, 3, &mut numbers);
        let mut ranges = [Range::point(0.0); 12];
        bernstein_product_over(&f.map(Range::point), 2, &g.map(Range::point), 3, &mut ranges);
        for (r, x) in ranges.iter().zip(numbers) {
            assert!(r.lo() <= x && x <= r.hi() && r.hi() - r.lo() <= 1e-14, "{r:?} {x}");
        }
    }

    #[test]
    fn angles_are_unsigned_in_every_space() {
        assert_eq!(InnerProductSpace::angle(2.0, 3.0), 0.0);
        assert_eq!(InnerProductSpace::angle(2.0, -3.0), PI);
        assert_eq!(InnerProductSpace::angle(0.0, -3.0), 0.0);
        let (x, y) = (Vec2::new(1.0, 0.0), Vec2::new(0.0, -2.0));
        assert_eq!(InnerProductSpace::angle(x, y), FRAC_PI_2);
        assert_eq!(InnerProductSpace::angle(y, x), FRAC_PI_2);
        assert_eq!(
            InnerProductSpace::angle(Vec3::X, Vec3::Y * -1.0),
            Vec3::X.angle(-Vec3::Y)
        );
        assert_eq!(InnerProductSpace::dot(Vec3::X, Vec3::X), 1.0);
    }

    /// The maximum is between coefficients at the centre. Its rounding
    /// interval at the bound cannot prove a strict violation.
    #[test]
    fn a_tangent_polynomial_is_enclosed_through_subdivision() {
        let c = [0.0, 2.0, 0.0];
        let mut raised = [0.0; BERNSTEIN_BOUND_CAPACITY];
        bernstein_elevate(&c, &mut raised);
        for values in [&c[..], &raised[..]] {
            assert_eq!(bernstein_within(values, 1.0 + BOUND_RESOLUTION), BernsteinBound::Within);
            assert!(matches!(
                bernstein_within(values, 1.0 - BOUND_RESOLUTION),
                BernsteinBound::Beyond(_)
            ));
        }
        assert!(!matches!(bernstein_within(&c, 1.0), BernsteinBound::Beyond(_)));
    }

    /// The resolution a bound is given with in the tests of [`bernstein_within`]: the parameter resolution at 1.
    const BOUND_RESOLUTION: f64 = 1e-12;

    /// 4x(1 − x) as a quintic in Bernstein form (degree elevated from 0, 2, 0): its largest value 1 at x = 1/2, its
    /// largest coefficient 1.2.
    fn arch() -> [f64; 6] {
        let mut b = [0.0; 6];
        power_to_bernstein(&[0.0, 4.0, -4.0, 0.0, 0.0, 0.0], &mut b);
        b
    }

    #[test]
    fn a_polynomial_that_touches_its_bound_from_below_stays_within_it_though_its_hull_does_not() {
        let b = arch();
        assert!(
            b.iter().any(|&x| x > 1.0 + BOUND_RESOLUTION),
            "the hull reaches beyond: {b:?}"
        );
        assert_eq!(bernstein_within(&b, 1.0 + BOUND_RESOLUTION), BernsteinBound::Within);
    }

    #[test]
    fn a_polynomial_beyond_its_bound_by_a_multiple_of_the_resolution_is_beyond_it_at_a_place() {
        let b = arch();
        let bound = 1.0 - 4.0 * BOUND_RESOLUTION;
        let BernsteinBound::Beyond(x) = bernstein_within(&b, bound) else {
            panic!("beyond");
        };
        let (value, _) = bernstein_value_and_slope(&b, x);
        assert!(value > bound, "{value} at {x}");
        assert!((x - 0.5).abs() < 1e-3, "near the top: {x}");
    }

    #[test]
    fn a_polynomial_whose_hull_lies_within_its_bound_is_within_it_at_once() {
        assert_eq!(bernstein_within(&[0.0, 0.3, 0.5, 0.2], 0.5), BernsteinBound::Within);
        assert_eq!(bernstein_within(&[0.7], 0.5), BernsteinBound::Beyond(0.0));
    }

    /// Places at which the special cases of [`bernstein_within`] are tested against the values of the polynomial.
    const DENSE_PLACES: usize = 4096;

    #[test]
    fn the_bound_agrees_with_the_values_at_dense_places() {
        // The arch and a wave, against bounds below, at and above their largest values: within means every sampled
        // value within; beyond means a value beyond at the place it names, and no sampled value proves less.
        let mut wave = [0.0; 6];
        power_to_bernstein(&[0.1, 2.0, -9.0, 14.0, -6.0, 0.5], &mut wave);
        for c in [arch(), wave] {
            let largest = (0..=DENSE_PLACES)
                .map(|k| bernstein_value_and_slope(&c, k as f64 / DENSE_PLACES as f64).0)
                .fold(f64::NEG_INFINITY, f64::max);
            for offset in [-1e-3, -1e-9, 1e-12, 1e-9, 1e-3] {
                let bound = largest + offset;
                match bernstein_within(&c, bound) {
                    BernsteinBound::Within => assert!(largest <= bound, "{c:?} against {bound}"),
                    BernsteinBound::Beyond(x) => assert!(bernstein_value_and_slope(&c, x).0 > bound),
                    BernsteinBound::Undecided(x) => {
                        let (value, _) = bernstein_value_and_slope(&c, x);
                        assert!(
                            (value - bound).abs() < 1e-12,
                            "undecided only at the rounding: {value} at {x}"
                        );
                    }
                }
            }
        }
    }
}
