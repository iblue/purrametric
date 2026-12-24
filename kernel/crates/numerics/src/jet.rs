//! Jets: the value of a function of one variable with its derivatives up to a fixed order at one place, and the
//! arithmetic on them by the rules of differentiation: the rule of Leibniz for a product, the recurrences of the
//! reciprocal and of the square root, the rule of Faà di Bruno for a composition. Over `f64` a jet holds the
//! derivatives at a point; over [`Range`] it holds enclosures of them over an interval, and every operation, the same
//! rule applied by interval arithmetic rounded outward, encloses the exact result over that interval. A formula written once on jets so gives
//! both the derivatives of what it defines and the boxes of those derivatives, e.g. for a surface moved by a
//! similarity that depends on its parameter.

use std::cmp::Ordering;

use crate::bernstein::{VectorSpace, binomial};
use crate::compare::compare_exact;
use crate::math::{sin_cos, sqrt};
use crate::range::Range;
use crate::vector::Vec3;

/// The numbers a [`Jet`] computes with: `f64` for the derivatives at a point, [`Range`] for enclosures of them over an
/// interval, each operation of which rounds outward and so holds the exact result of the operation on its ranges.
pub trait JetScalar: Copy {
    /// The number `value`.
    fn constant(value: f64) -> Self;

    /// The sum.
    fn plus(self, other: Self) -> Self;

    /// The difference.
    fn minus(self, other: Self) -> Self;

    /// The product.
    fn times(self, other: Self) -> Self;

    /// The product with the number `factor`: the same as the product with the constant `factor`, for less work over
    /// ranges (two products instead of four and their hull).
    fn scaled(self, factor: f64) -> Self;

    /// The quotient. Over ranges every number where the range of the divisor holds 0.
    fn over(self, other: Self) -> Self;

    /// The square root of a number that is not negative. Over ranges the part below 0, which only rounding and the
    /// overestimation of interval arithmetic reach for a quantity that is not negative, is dropped.
    fn root(self) -> Self;

    /// The Bernstein coefficients of the product of two scalar polynomials in Bernstein form over the same interval in
    /// this arithmetic ([`crate::bernstein_product_of`]): by default term by term, each product and the quotient of the
    /// binomials taken in the arithmetic.
    ///
    /// # Preconditions
    /// As for [`crate::bernstein_product`].
    fn bernstein_product(f: &[Self], g: &[Self], out: &mut [Self]) {
        crate::bernstein::bernstein_product_by_terms(f, g, out);
    }
}

/// An arithmetic of enclosures: [`JetScalar`] with the least and the greatest value a scalar stands for (the number
/// itself, the ends of a range), for the choices that must hold for every value of a range, and the constants a formula
/// needs in the same arithmetic, so that over ranges they hold the exact values.
pub trait Bounded: JetScalar {
    /// The least value the scalar stands for.
    fn least(self) -> f64;

    /// The greatest value the scalar stands for.
    fn greatest(self) -> f64;

    /// The sine and the cosine of `angle`: over numbers as [`crate::sin_cos`] computes them, over ranges ranges that
    /// hold the exact values ([`Range::sine_cosine`]).
    fn sine_cosine(angle: f64) -> (Self, Self);
}

impl Bounded for f64 {
    /// The number itself.
    #[inline]
    fn least(self) -> f64 {
        self
    }

    /// The number itself.
    #[inline]
    fn greatest(self) -> f64 {
        self
    }

    #[inline]
    fn sine_cosine(angle: f64) -> (f64, f64) {
        sin_cos(angle)
    }
}

impl Bounded for Range {
    /// The lower end.
    #[inline]
    fn least(self) -> f64 {
        self.lo()
    }

    /// The upper end.
    #[inline]
    fn greatest(self) -> f64 {
        self.hi()
    }

    #[inline]
    fn sine_cosine(angle: f64) -> (Range, Range) {
        Range::sine_cosine(angle)
    }
}

impl JetScalar for f64 {
    #[inline]
    fn constant(value: f64) -> f64 {
        value
    }

    #[inline]
    fn plus(self, other: f64) -> f64 {
        self + other
    }

    #[inline]
    fn minus(self, other: f64) -> f64 {
        self - other
    }

    #[inline]
    fn times(self, other: f64) -> f64 {
        self * other
    }

    #[inline]
    fn scaled(self, factor: f64) -> f64 {
        self * factor
    }

    #[inline]
    fn over(self, other: f64) -> f64 {
        self / other
    }

    #[inline]
    fn root(self) -> f64 {
        sqrt(self)
    }
}

impl JetScalar for Range {
    /// On the middles with one radius over finite ranges, which holds the exact product as the product term by term
    /// does at a fraction of its operations.
    fn bernstein_product(f: &[Range], g: &[Range], out: &mut [Range]) {
        crate::bernstein::bernstein_product_around(f, g, out);
    }

    #[inline]
    fn constant(value: f64) -> Range {
        Range::point(value)
    }

    #[inline]
    fn plus(self, other: Range) -> Range {
        Range::plus(self, other)
    }

    #[inline]
    fn minus(self, other: Range) -> Range {
        Range::minus(self, other)
    }

    #[inline]
    fn times(self, other: Range) -> Range {
        Range::times(self, other)
    }

    /// {factor · s} ([`Range::scaled`]), the same ends as the product with the range of the one point `factor`.
    #[inline]
    fn scaled(self, factor: f64) -> Range {
        Range::scaled(self, factor)
    }

    #[inline]
    fn over(self, other: Range) -> Range {
        Range::over(self, other)
    }

    #[inline]
    fn root(self) -> Range {
        Range::root(self)
    }
}

/// A function of one variable at one place: its value and its derivatives up to the order N − 1, place k holding the
/// k-th derivative (not the coefficient of the Taylor series, which is that over k!).
///
/// Invariant: N ≥ 1. Established by the constructors, which assert it.
///
/// # Cost
/// N numbers, `Copy`; a product or a quotient O(N²) operations.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Jet<T, const N: usize> {
    derivatives: [T; N],
}

impl<T: JetScalar, const N: usize> Jet<T, N> {
    /// The jet with these derivatives.
    ///
    /// # Parameters
    /// - `derivatives`: place k holds the k-th derivative.
    ///
    /// # Preconditions
    /// N ≥ 1.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Jet;
    ///
    /// // x² at x = 3: the value 9, the slope 6, the second derivative 2.
    /// let square = Jet::new([9.0, 6.0, 2.0]);
    /// assert_eq!(square.value(), 9.0);
    /// ```
    pub fn new(derivatives: [T; N]) -> Jet<T, N> {
        assert!(N >= 1, "a jet holds at least the value");
        Jet { derivatives }
    }

    /// The jet of a constant: the value, every derivative 0.
    ///
    /// # Preconditions
    /// N ≥ 1.
    pub fn constant(value: T) -> Jet<T, N> {
        let mut derivatives = [T::constant(0.0); N];
        derivatives[0] = value;
        Jet::new(derivatives)
    }

    /// The independent variable with the given value, unit slope and
    /// vanishing higher derivatives.
    ///
    /// # Preconditions
    /// N ≥ 1. With only one entry the jet holds the value alone.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Jet;
    ///
    /// assert_eq!(Jet::<_, 3>::variable(4.0).derivatives(), [4.0, 1.0, 0.0]);
    /// ```
    pub fn variable(value: T) -> Self {
        let mut jet = Self::constant(value);
        if N > 1 {
            jet.derivatives[1] = T::constant(1.0);
        }
        jet
    }

    /// The value.
    pub fn value(&self) -> T {
        self.derivatives[0]
    }

    /// The k-th derivative.
    ///
    /// # Preconditions
    /// k < N.
    pub fn derivative(&self, k: usize) -> T {
        self.derivatives[k]
    }

    /// All derivatives, place k holding the k-th.
    pub fn derivatives(&self) -> [T; N] {
        self.derivatives
    }

    /// The jet of the sum.
    pub fn plus(self, other: Jet<T, N>) -> Jet<T, N> {
        Jet::new(std::array::from_fn(|k| self.derivatives[k].plus(other.derivatives[k])))
    }

    /// The jet of the difference.
    pub fn minus(self, other: Jet<T, N>) -> Jet<T, N> {
        Jet::new(std::array::from_fn(|k| self.derivatives[k].minus(other.derivatives[k])))
    }

    /// The jet of the product, by the rule of Leibniz: (fg)⁽ⁿ⁾ = Σₖ C(n, k) f⁽ᵏ⁾ g⁽ⁿ⁻ᵏ⁾.
    ///
    /// # Cost
    /// O(N²).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Jet;
    ///
    /// // x² · x³ = x⁵ at x = 1: 1, 5, 20.
    /// let product = Jet::new([1.0, 2.0, 2.0]).times(Jet::new([1.0, 3.0, 6.0]));
    /// assert_eq!(product.derivatives(), [1.0, 5.0, 20.0]);
    /// ```
    pub fn times(self, other: Jet<T, N>) -> Jet<T, N> {
        // Loops, not a closure per place and term: such closures stay calls of their own, and this is the inner operation
        // of every bound of a moving surface.
        let mut derivatives = [T::constant(0.0); N];
        for (n, derivative) in derivatives.iter_mut().enumerate() {
            for k in 0..=n {
                let term = self.derivatives[k].times(other.derivatives[n - k]);
                *derivative = derivative.plus(term.scaled(binomial(n, k)));
            }
        }
        Jet::new(derivatives)
    }

    /// Prepare a repeated affine interpolation between two moving vectors.
    /// The weight is the scalar function represented by this jet. Its value
    /// can lie outside [0, 1]. Each result includes the motion of the weight.
    ///
    /// # Returns
    /// A function of two vector jets P and Q giving (1 − t) P + t Q.
    /// For each derivative of t of positive order it multiplies the
    /// corresponding derivative of Q − P just once. The common motion
    /// of the two ends then cancels before multiplication.
    ///
    /// # Preconditions
    /// All input jets have the same independent variable and evaluation
    /// domain. As for [`Jet::times`], all needed binomials must be exact.
    ///
    /// # Cost
    /// O(N²) time to prepare and N² + 2 scalars of storage. Each
    /// interpolation takes O(N²) operations with no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Jet, Jet3, Vec3};
    ///
    /// let at = Jet::new([0.5, 1.0]).vector_interpolator();
    /// let p = Jet3::of([Vec3::ZERO, Vec3::X]);
    /// let q = Jet3::of([Vec3::Y, Vec3::X]);
    /// assert_eq!(at(p, q).at(1), Vec3::X + Vec3::Y);
    /// ```
    pub fn vector_interpolator(self) -> impl Fn(Jet3<T, N>, Jet3<T, N>) -> Jet3<T, N> {
        let t = self.value();
        let other = T::constant(1.0).minus(t);
        // Row n, column j multiplies Q⁽ʲ⁾ − P⁽ʲ⁾. The term j = n
        // uses the two values separately to preserve exact endpoints.
        let mut weights = [[T::constant(0.0); N]; N];
        for (n, row) in weights.iter_mut().enumerate() {
            for (j, weight) in row[..n].iter_mut().enumerate() {
                *weight = self.derivative(n - j).scaled(binomial(n, j));
            }
        }
        move |p, q| {
            let change = q.minus(p);
            Jet3::new(std::array::from_fn(|i| {
                let (a, b, delta) = (p.coordinate(i), q.coordinate(i), change.coordinate(i));
                Jet::new(std::array::from_fn(|n| {
                    let direct = a.derivative(n).times(other).plus(b.derivative(n).times(t));
                    weights[n][..n]
                        .iter()
                        .enumerate()
                        .fold(direct, |value, (j, &w)| value.plus(delta.derivative(j).times(w)))
                }))
            }))
        }
    }

    /// The jet of the product with the number `factor`.
    pub fn scaled(self, factor: f64) -> Jet<T, N> {
        Jet::new(self.derivatives.map(|d| d.scaled(factor)))
    }

    /// Differentiate the sine and cosine of a varying angle by the identities
    /// s′ = c a′ and c′ = −s a′, where a is this jet.
    ///
    /// # Parameters
    /// - `values` gives the sine and cosine of the value of the angle, in that order.
    ///
    /// # Returns
    /// The sine and cosine jets with the given values and derivatives through order N − 1.
    ///
    /// # Preconditions
    /// The values must enclose the sine and cosine over the entire input.
    /// The binomial coefficients through row N − 2 must be exactly representable.
    ///
    /// # Cost
    /// O(N²) scalar operations and two arrays of N scalars on the stack.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Jet;
    ///
    /// // The angle x² at x = 0.
    /// let angle = Jet::new([0.0, 0.0, 2.0]);
    /// let (s, c) = angle.sin_cos_from((0.0, 1.0));
    /// assert_eq!(s.derivative(2), 2.0);
    /// assert_eq!(c.derivative(2), 0.0);
    /// ```
    pub fn sin_cos_from(self, values: (T, T)) -> (Self, Self) {
        let (mut s, mut c) = (Self::constant(values.0), Self::constant(values.1));
        for n in 1..N {
            for k in 0..n {
                let rate = self.derivatives[n - k].scaled(binomial(n - 1, k));
                s.derivatives[n] = s.derivatives[n].plus(c.derivatives[k].times(rate));
                c.derivatives[n] = c.derivatives[n].minus(s.derivatives[k].times(rate));
            }
        }
        (s, c)
    }

    /// The jet of the reciprocal: from r · g = 1, r⁽ⁿ⁾ = −Σₖ₍ₖ<ₙ₎ C(n, k) r⁽ᵏ⁾ g⁽ⁿ⁻ᵏ⁾ / g.
    ///
    /// # Preconditions
    /// The value is not 0 (over `f64`).
    ///
    /// # Cost
    /// O(N²).
    pub fn reciprocal(self) -> Jet<T, N> {
        let g = self.derivatives;
        let mut r = [T::constant(0.0); N];
        r[0] = T::constant(1.0).over(g[0]);
        for n in 1..N {
            let sum = (0..n).fold(T::constant(0.0), |sum, k| {
                sum.plus(r[k].times(g[n - k]).scaled(binomial(n, k)))
            });
            r[n] = T::constant(0.0).minus(sum).over(g[0]);
        }
        Jet::new(r)
    }

    /// The jet of the quotient, the product with the reciprocal of `other`.
    ///
    /// # Preconditions
    /// The value of `other` is not 0 (over `f64`).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Jet;
    ///
    /// // 1 / x at x = 2: 1/2, −1/4, 1/4.
    /// let quotient = Jet::constant(1.0).over(Jet::new([2.0, 1.0, 0.0]));
    /// assert_eq!(quotient.derivatives(), [0.5, -0.25, 0.25]);
    /// ```
    pub fn over(self, other: Jet<T, N>) -> Jet<T, N> {
        self.times(other.reciprocal())
    }

    /// The jet of the square root: from s² = f, s⁽ⁿ⁾ = (f⁽ⁿ⁾ − Σₖ₍₀<ₖ<ₙ₎ C(n, k) s⁽ᵏ⁾ s⁽ⁿ⁻ᵏ⁾) / 2s.
    ///
    /// # Preconditions
    /// The value is not negative, and positive where N > 1 (over `f64`).
    ///
    /// # Cost
    /// O(N²) and a square root.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Jet;
    ///
    /// // √x at x = 4: 2, 1/4, −1/32.
    /// let root = Jet::new([4.0, 1.0, 0.0]).root();
    /// assert_eq!(root.derivatives(), [2.0, 0.25, -0.03125]);
    /// ```
    pub fn root(self) -> Jet<T, N> {
        let f = self.derivatives;
        let mut s = [T::constant(0.0); N];
        s[0] = f[0].root();
        let twice = s[0].plus(s[0]);
        for n in 1..N {
            let sum = (1..n).fold(T::constant(0.0), |sum, k| {
                sum.plus(s[k].times(s[n - k]).scaled(binomial(n, k)))
            });
            s[n] = f[n].minus(sum).over(twice);
        }
        Jet::new(s)
    }

    /// Evaluate Taylor's formula about the station of this jet.
    /// Use the derivative of order N − 1 over the whole interval in the
    /// remainder. Subtracting jets before evaluation preserves cancellation.
    ///
    /// # Parameters
    /// - `offset` gives the signed displacement from the station.
    /// - `over` supplies the highest derivative in the remainder.
    ///
    /// # Returns
    /// The polynomial in `offset`, with the last coefficient taken from `over`.
    /// With M = 1 this is the given value from `over`. With interval
    /// coefficients it encloses the function if the remainder encloses
    /// the highest derivative over the whole interval. A jet argument
    /// differentiates the polynomial with those coefficients held fixed.
    /// `over` has M ≤ N + 1 orders: the polynomial of degree M − 2 reads
    /// the first M − 1 of this jet and the remainder the last of `over`,
    /// so a jet at the station one order shorter than that over the
    /// interval gives the same bound as one of the same length.
    ///
    /// # Preconditions
    /// 1 ≤ M ≤ N + 1. For a Taylor enclosure the jets describe the same
    /// function, differentiable through order M − 1 on the interval
    /// including the station.
    ///
    /// # Cost
    /// O(N) scalar operations, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Jet, Range};
    ///
    /// // A stationary function vanishing at zero with |f″| ≤ 2.
    /// let centre = Jet::new([Range::point(0.0); 3]);
    /// let over = Jet::new([Range::ALL, Range::ALL, Range::new(-2.0, 2.0)]);
    /// let bound = centre.taylor_over(Range::new(-0.1, 0.1), over);
    /// assert!(bound.largest_magnitude() < 0.011);
    /// ```
    pub fn taylor_over<const M: usize>(self, offset: T, over: Jet<T, M>) -> T {
        assert!(
            (1..=N + 1).contains(&M),
            "a remainder of order {M} over a jet of {N} orders at the station"
        );
        let mut sum = over.derivatives[M - 1];
        for i in (1..M).rev() {
            sum = self.derivatives[i - 1].plus(sum.times(offset).over(T::constant(i as f64)));
        }
        sum
    }

    /// The jet of the first M orders, the derivatives above them left out.
    ///
    /// # Preconditions
    /// 1 ≤ M ≤ N.
    ///
    /// # Cost
    /// O(M), no allocation.
    pub fn lower<const M: usize>(self) -> Jet<T, M> {
        assert!((1..=N).contains(&M), "a jet of {N} orders has no {M} first ones");
        Jet::new(std::array::from_fn(|i| self.derivatives[i]))
    }
}

/// A jet as the number of another arithmetic: a formula written over [`JetScalar`] and evaluated on jets gives the
/// derivatives of what it defines along the variable of the jet, e.g. the level of an implicit surface along a piece
/// with its derivatives across the piece. A constant is the jet of a constant.
impl<T: JetScalar, const N: usize> JetScalar for Jet<T, N> {
    #[inline]
    fn constant(value: f64) -> Jet<T, N> {
        Jet::constant(T::constant(value))
    }

    #[inline]
    fn plus(self, other: Jet<T, N>) -> Jet<T, N> {
        Jet::plus(self, other)
    }

    #[inline]
    fn minus(self, other: Jet<T, N>) -> Jet<T, N> {
        Jet::minus(self, other)
    }

    #[inline]
    fn times(self, other: Jet<T, N>) -> Jet<T, N> {
        Jet::times(self, other)
    }

    #[inline]
    fn scaled(self, factor: f64) -> Jet<T, N> {
        Jet::scaled(self, factor)
    }

    #[inline]
    fn over(self, other: Jet<T, N>) -> Jet<T, N> {
        Jet::over(self, other)
    }

    #[inline]
    fn root(self) -> Jet<T, N> {
        Jet::root(self)
    }
}

/// The least and the greatest value of a jet are those of its value, the function itself: the choices a formula takes
/// on it (a radius that must be positive) concern the function, not its derivatives. Its constants are jets of
/// constants.
impl<T: Bounded, const N: usize> Bounded for Jet<T, N> {
    #[inline]
    fn least(self) -> f64 {
        self.value().least()
    }

    #[inline]
    fn greatest(self) -> f64 {
        self.value().greatest()
    }

    #[inline]
    fn sine_cosine(angle: f64) -> (Jet<T, N>, Jet<T, N>) {
        let (sine, cosine) = T::sine_cosine(angle);
        (Jet::constant(sine), Jet::constant(cosine))
    }
}

/// A vector of space as a function of one variable at one place: a [`Jet`] per coordinate.
///
/// Invariant: those of its jets. Established by the constructors.
///
/// # Cost
/// 3N numbers, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Jet3<T, const N: usize> {
    coordinates: [Jet<T, N>; 3],
}

impl<T: JetScalar, const N: usize> Jet3<T, N> {
    /// The vector with these coordinates.
    pub fn new(coordinates: [Jet<T, N>; 3]) -> Jet3<T, N> {
        Jet3 { coordinates }
    }

    /// The jet of a constant vector given by its coordinates.
    ///
    /// # Preconditions
    /// N ≥ 1.
    pub fn constant(coordinates: [T; 3]) -> Jet3<T, N> {
        Jet3::new(coordinates.map(Jet::constant))
    }

    /// The jet of the unit vector along the axis `axis` (0, 1, 2).
    ///
    /// # Preconditions
    /// `axis` < 3; N ≥ 1.
    fn unit(axis: usize) -> Jet3<T, N> {
        Jet3::constant(std::array::from_fn(|i| T::constant(if i == axis { 1.0 } else { 0.0 })))
    }

    /// The jet of the first M orders of every coordinate ([`Jet::lower`]).
    ///
    /// # Preconditions
    /// 1 ≤ M ≤ N.
    pub fn lower<const M: usize>(self) -> Jet3<T, M> {
        Jet3::new(std::array::from_fn(|k| self.coordinate(k).lower()))
    }

    /// The jet of coordinate `k`.
    ///
    /// # Preconditions
    /// k < 3.
    pub fn coordinate(&self, k: usize) -> Jet<T, N> {
        self.coordinates[k]
    }

    /// Compose this vector function with a scalar function, retaining
    /// signed derivatives through order N − 1 as in [`composed`].
    ///
    /// # Preconditions
    /// 1 ≤ N ≤ 5. This jet is evaluated at the value of `inner` or
    /// encloses the derivatives over its entire value range.
    ///
    /// # Cost
    /// A fixed number of products and sums per component, without allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Jet, Jet3, Vec3};
    ///
    /// // A line with direction Y along a parameter with speed −2.
    /// let line = Jet3::of([Vec3::X, Vec3::Y]);
    /// let along = line.composed(Jet::new([0.0, -2.0]));
    /// assert_eq!(along.at(1), Vec3::Y * -2.0);
    /// ```
    pub fn composed(self, inner: Jet<T, N>) -> Self {
        let outer = std::array::from_fn(|k| self.coordinates.map(|c| c.derivative(k)));
        let result = chain_rule(
            outer,
            inner.derivatives(),
            |x, f| x.map(|p| p.times(f)),
            |x, y| std::array::from_fn(|i| x[i].plus(y[i])),
        );
        Self::new(std::array::from_fn(|i| Jet::new(result.map(|v| v[i]))))
    }

    /// The jet of the sum.
    pub fn plus(self, other: Jet3<T, N>) -> Jet3<T, N> {
        Jet3::new(std::array::from_fn(|k| self.coordinates[k].plus(other.coordinates[k])))
    }

    /// The jet of the difference.
    pub fn minus(self, other: Jet3<T, N>) -> Jet3<T, N> {
        Jet3::new(std::array::from_fn(|k| self.coordinates[k].minus(other.coordinates[k])))
    }

    /// The jet of the vector times the function `factor`.
    pub fn times(self, factor: Jet<T, N>) -> Jet3<T, N> {
        Jet3::new(self.coordinates.map(|c| c.times(factor)))
    }

    /// The jet of the scalar product.
    pub fn dot(self, other: Jet3<T, N>) -> Jet<T, N> {
        let [a, b, c] = self.coordinates;
        let [x, y, z] = other.coordinates;
        a.times(x).plus(b.times(y)).plus(c.times(z))
    }

    /// The jet of the cross product.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Jet, Jet3};
    ///
    /// // (t, 0, 0) × (0, 1, 0) = (0, 0, t) at t = 2.
    /// let a: Jet3<f64, 2> = Jet3::new([Jet::new([2.0, 1.0]), Jet::constant(0.0), Jet::constant(0.0)]);
    /// let b = Jet3::constant([0.0, 1.0, 0.0]);
    /// assert_eq!(a.cross(b).coordinate(2).derivatives(), [2.0, 1.0]);
    /// ```
    pub fn cross(self, other: Jet3<T, N>) -> Jet3<T, N> {
        let [a, b, c] = self.coordinates;
        let [x, y, z] = other.coordinates;
        Jet3::new([
            b.times(z).minus(c.times(y)),
            c.times(x).minus(a.times(z)),
            a.times(y).minus(b.times(x)),
        ])
    }

    /// The jet of the linear map with the columns `columns` applied to the vector: Σⱼ columnⱼ · xⱼ, where both depend on
    /// the variable.
    pub fn mapped(self, columns: &[Jet3<T, N>; 3]) -> Jet3<T, N> {
        columns[0]
            .times(self.coordinates[0])
            .plus(columns[1].times(self.coordinates[1]))
            .plus(columns[2].times(self.coordinates[2]))
    }
}

/// Whether the least value of a divisor lies above 0: its quotient is bounded where it does (an exact 0 stays 0
/// against an unbounded quotient, so that the ranges of the quotient do not tell it alone).
fn positive<T: Bounded, const N: usize>(divisor: Jet<T, N>) -> bool {
    compare_exact(
        divisor.least(),
        0.0,
        "the least value of a divisor against 0: its quotient is bounded where that lies above",
    ) == Ordering::Greater
}

/// The columns with no bound in any place: infinite over numbers, the whole line over ranges, as the quotient by 0.
fn unbounded<T: JetScalar, const N: usize>() -> [Jet3<T, N>; 3] {
    [Jet3::new([Jet::new([T::constant(1.0).over(T::constant(0.0)); N]); 3]); 3]
}

impl<T: Bounded, const N: usize> Jet3<T, N> {
    /// The jet of the reciprocal of the Euclidean length. Over ranges,
    /// encloses the same derivatives at every represented point.
    ///
    /// # Returns
    /// The scalar jet of the inverse length through the same derivative order, when resolved.
    ///
    /// # Preconditions
    /// The jet has at least one entry. Its components are finite.
    ///
    /// # Errors
    /// Returns `None` if the squared length cannot be separated from zero.
    ///
    /// # Cost
    /// O(N²) arithmetic, O(N) space on the stack.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Jet3, Vec3};
    ///
    /// // The length of (2 + t, 0, 0) near zero is 2 + t.
    /// let vector = Jet3::<f64, 2>::of([Vec3::X * 2.0, Vec3::X]);
    /// let inverse = vector.reciprocal_length().expect("nonzero length");
    /// assert_eq!(inverse.derivatives(), [0.5, -0.25]);
    /// ```
    pub fn reciprocal_length(self) -> Option<Jet<T, N>> {
        let square = self.dot(self);
        positive(square).then(|| square.root().reciprocal())
    }

    /// The columns of the similarity M that turns this vector d into the vector `to` = e, as jets, column i the image of
    /// the axis i: the rotation by the smallest angle that takes the direction of d to that of e, times the scale
    /// |e| / |d|, so that M d = e. A formula written once on jets: over numbers M and its derivatives, over ranges their
    /// enclosures. The rotation is computed in one of two ways, which give the same M and the same derivatives where
    /// both are defined:
    ///
    /// - **The turn about a fixed axis** n, where d and e and their derivatives all lie in the plane across n: the
    ///   smallest rotation is the turn about n by the signed angle α with cos α = d · e / (|d| |e|) and sin α =
    ///   n · (d × e) / (|d| |e|), so M x = [(d · e) (x − (n · x) n) + n · (d × e) (n × x) + |d| |e| (n · x) n] / |d|².
    ///   It divides by |d|² alone: the angle passes a half turn smoothly, cos α and sin α with it, so that M and its
    ///   derivatives, and their enclosures over a range that holds a half turn, are bounded.
    /// - **The rotation in space**, without an axis: M x = [(d · e) x + k × x + (k · x) k / (|d| |e| + d · e)] / |d|²
    ///   with k = d × e. With unit vectors u = d / |d|, v = e / |e|, c = u × v and the cosine g = u · v it is |e| / |d| ·
    ///   (g x + c × x + (c · x) c / (1 + g)), the rotation of Rodrigues about c, and |d| |e| + d · e = |d| |e| (1 + g).
    ///   It divides by 1 + g: where e lies against d the axis c is undefined and the rotation, in space, jumps, so that
    ///   the enclosure over a range that holds that is unbounded.
    ///
    /// Where the chosen way has no bound (|d|² may be 0, or without an axis |d| |e| + d · e may be), every entry of every
    /// column is unbounded in every place: infinite over numbers, the whole line over ranges. It is not left to the
    /// quotients to say so, since an exact 0 times an unbounded range is 0 in interval arithmetic.
    ///
    /// # Parameters
    /// - `to`: the vector e that M takes d to.
    /// - `about`: the unit vector n of the axis about which d and e turn, or none for the rotation in space. Whoever
    ///   passes it knows, from what d and e are made of, that d, e and their derivatives lie in the plane across n
    ///   (within the tolerance that plane is known to). The ranges of d and e do not tell it: their boxes have width
    ///   across every plane that no coordinate axis lies across, and the box of a tangent over a part of a curve leaves
    ///   its plane by the angle of the part.
    ///
    /// # Returns
    /// The three columns of M, each a vector of jets.
    ///
    /// # Preconditions
    /// `about` is a unit vector, and d, e and their derivatives lie in the plane across it: a part of them out of it,
    /// within a tolerance, turns M away from the rotation in space by that tolerance over |d| and over |e|, in angle.
    ///
    /// # Cost
    /// Some three hundred operations on jets for N = 2; the turn about an axis about two thirds of that.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Jet3, Vec3};
    ///
    /// // The turn from x to y, scaled by 3: x goes to 3 y and y to −3 x.
    /// let d: Jet3<f64, 1> = Jet3::constant([1.0, 0.0, 0.0]);
    /// let e = Jet3::constant([0.0, 3.0, 0.0]);
    /// let [x, y, z] = d.similarity_onto(e, None);
    /// assert_eq!((x.at(0).y, y.at(0).x, z.at(0).z), (3.0, -3.0, 3.0));
    /// // A vector against d, in the plane across z, turns by a half turn about z; in space it has no smallest rotation.
    /// let against = Jet3::constant([-2.0, 0.0, 0.0]);
    /// let [x, y, z] = d.similarity_onto(against, Some(Vec3::Z));
    /// assert_eq!((x.at(0).x, y.at(0).y, z.at(0).z), (-2.0, -2.0, 2.0));
    /// assert!(d.similarity_onto(against, None)[0].at(0).x.is_infinite());
    /// ```
    pub fn similarity_onto(self, to: Jet3<T, N>, about: Option<Vec3>) -> [Jet3<T, N>; 3] {
        if !positive(self.dot(self)) {
            return unbounded();
        }
        match about {
            Some(axis) => self.turn_about(to, axis),
            None => self.rotation_in_space(to),
        }
    }

    /// The columns of M as the turn about the fixed axis `axis`, for d and e in the plane across it (the first way of
    /// [`Jet3::similarity_onto`]).
    ///
    /// # Preconditions
    /// `axis` is a unit vector; |d|² lies above 0.
    fn turn_about(self, to: Jet3<T, N>, axis: Vec3) -> [Jet3<T, N>; 3] {
        let d = self;
        let (dd, de) = (d.dot(d), d.dot(to));
        let n = Jet3::constant([axis.x, axis.y, axis.z].map(T::constant));
        let triple = n.dot(d.cross(to));
        let lengths = dd.times(to.dot(to)).root();
        let per = Jet::constant(T::constant(1.0)).over(dd);
        std::array::from_fn(|i| {
            let along = n.coordinate(i);
            Jet3::unit(i)
                .minus(n.times(along))
                .times(de)
                .plus(n.cross(Jet3::unit(i)).times(triple))
                .plus(n.times(along.times(lengths)))
                .times(per)
        })
    }

    /// The columns of M as the rotation about d × e, unbounded where |d| |e| + d · e may be 0 (the second way of
    /// [`Jet3::similarity_onto`]).
    ///
    /// # Preconditions
    /// |d|² lies above 0.
    fn rotation_in_space(self, to: Jet3<T, N>) -> [Jet3<T, N>; 3] {
        let d = self;
        let (dd, de) = (d.dot(d), d.dot(to));
        let w = dd.times(to.dot(to)).root().plus(de);
        if !positive(w) {
            return unbounded();
        }
        let k = d.cross(to);
        let one = Jet::constant(T::constant(1.0));
        let (scale, per_w) = (one.over(dd), one.over(w));
        std::array::from_fn(|i| {
            Jet3::unit(i)
                .times(de)
                .plus(k.cross(Jet3::unit(i)))
                .plus(k.times(k.coordinate(i).times(per_w)))
                .times(scale)
        })
    }
}

impl<const N: usize> Jet3<f64, N> {
    /// The jet of a vector given by its derivatives, place k holding the k-th.
    pub fn of(derivatives: [Vec3; N]) -> Jet3<f64, N> {
        Jet3::new(std::array::from_fn(|k| Jet::new(derivatives.map(|d| d.component(k)))))
    }

    /// The k-th derivative as a vector.
    ///
    /// # Preconditions
    /// k < N.
    pub fn at(&self, k: usize) -> Vec3 {
        Vec3::new(
            self.coordinates[0].derivative(k),
            self.coordinates[1].derivative(k),
            self.coordinates[2].derivative(k),
        )
    }
}

impl<const N: usize> Jet3<Range, N> {
    /// The jet of enclosures given per derivative by the ranges of the coordinates, place k holding the k-th.
    pub fn of_ranges(derivatives: [[Range; 3]; N]) -> Jet3<Range, N> {
        Jet3::new(std::array::from_fn(|k| Jet::new(derivatives.map(|d| d[k]))))
    }

    /// The ranges of the coordinates of the k-th derivative.
    ///
    /// # Preconditions
    /// k < N.
    pub fn ranges(&self, k: usize) -> [Range; 3] {
        self.coordinates.map(|c| c.derivative(k))
    }
}

/// The derivatives of g ∘ f at a point up to the order 4, from those of g at f(x) (`outer`) and those of f at x
/// (`inner`), by the rule of Faà di Bruno: (g ∘ f)′ = g′ f′, (g ∘ f)″ = g″ f′² + g′ f″, (g ∘ f)‴ = g‴ f′³ +
/// 3 g″ f′ f″ + g′ f‴, (g ∘ f)⁗ = g⁗ f′⁴ + 6 g‴ f′² f″ + g″ (3 f″² + 4 f′ f‴) + g′ f⁗. Place k of each holds the k-th
/// derivative; places above the order of either are taken as given (0 for a derivative not computed gives 0 where it
/// enters).
///
/// # Parameters
/// - `outer`: the derivatives of g at f(x).
/// - `inner`: the derivatives of f at x.
///
/// # Returns
/// The derivatives of g ∘ f at x; place 0 is g(f(x)) as given.
///
/// # Preconditions
/// 1 ≤ N ≤ 5.
///
/// # Cost
/// O(1), about twenty operations on `P` up to the order 3, thirty up to 4.
///
/// # Examples
/// ```
/// use pm_numerics::composed;
///
/// // (2x)² at x = 1 from g(y) = y² at y = 2 and f(x) = 2x: 4, 8, 8, 0.
/// assert_eq!(composed([4.0, 4.0, 2.0, 0.0], [2.0, 2.0, 0.0, 0.0]), [4.0, 8.0, 8.0, 0.0]);
/// ```
pub fn composed<P: VectorSpace, const N: usize>(outer: [P; N], inner: [f64; N]) -> [P; N] {
    chain_rule(outer, inner, |x, f| x * f, |x, y| x + y)
}

/// Faà di Bruno with the same grouping for values and enclosures.
/// Each term scales one outer derivative by a scalar polynomial
/// in the inner derivatives.
fn chain_rule<P: Copy, T: JetScalar, const N: usize>(
    outer: [P; N],
    f: [T; N],
    scale: impl Fn(P, T) -> P,
    add: impl Fn(P, P) -> P,
) -> [P; N] {
    assert!(
        (1..=5).contains(&N),
        "the chain rule takes one to five entries, got {N}"
    );
    let mut d = outer;
    if N > 1 {
        d[1] = scale(outer[1], f[1]);
    }
    if N > 2 {
        let square = f[1].times(f[1]);
        d[2] = add(scale(outer[2], square), scale(outer[1], f[2]));
        if N > 3 {
            let third = scale(outer[3], square.times(f[1]));
            let second = scale(outer[2], f[1].scaled(3.0).times(f[2]));
            d[3] = add(add(third, second), scale(outer[1], f[3]));
        }
        if N > 4 {
            let fourth = scale(outer[4], square.times(square));
            let third = scale(outer[3], square.scaled(6.0).times(f[2]));
            let weight = f[2].scaled(3.0).times(f[2]).plus(f[1].scaled(4.0).times(f[3]));
            d[4] = add(add(add(fourth, third), scale(outer[2], weight)), scale(outer[1], f[4]));
        }
    }
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_rotating_direction_differentiates_with_the_speed_of_the_turn() {
        let angle = Jet::new([0.0, 2.0, 2.0, 0.0, 0.0]);
        let (s, c) = angle.sin_cos_from((0.0, 1.0));
        assert_eq!(s.derivatives(), [0.0, 2.0, 2.0, -8.0, -48.0]);
        assert_eq!(c.derivatives(), [1.0, 0.0, -4.0, -12.0, 4.0]);
        let interval = Range::new(-1.0, 1.0);
        let all = Jet::new([
            interval,
            Range::point(2.0),
            Range::point(2.0),
            Range::point(0.0),
            Range::point(0.0),
        ]);
        let (sin, cos) = all.sin_cos_from((interval, interval));
        for a in [-0.5, 0.0, 1.0] {
            let at = Jet::new([a, 2.0, 2.0, 0.0, 0.0]);
            let (s, c) = at.sin_cos_from(sin_cos(a));
            for (bound, point) in [(sin, s), (cos, c)] {
                for (b, p) in bound.derivatives().into_iter().zip(point.derivatives()) {
                    assert!(b.lo() <= p && p <= b.hi());
                }
            }
        }
        let fixed = Jet::new([0.0]);
        assert_eq!(fixed.sin_cos_from((0.0, 1.0)), (fixed, Jet::new([1.0])));
    }

    #[test]
    fn an_independent_variable_has_unit_rate_in_every_order_that_includes_it() {
        let v = Range::new(0.1, 0.3);
        assert_eq!(Jet::<_, 1>::variable(v).derivatives(), [v]);
        assert_eq!(
            Jet::<_, 3>::variable(v).derivatives(),
            [v, Range::point(1.0), Range::point(0.0)]
        );
    }

    #[test]
    fn a_taylor_polynomial_on_a_jet_differentiates_with_fixed_coefficients() {
        let quadratic = Jet::new([2.0, 3.0, 4.0]);
        let at = Jet::variable(2.0);
        let lifted = Jet::new(quadratic.derivatives().map(Jet::<f64, 3>::constant));
        let result = lifted.taylor_over(at, lifted);
        assert_eq!(result.derivatives(), [16.0, 11.0, 4.0]);
        assert_eq!(result.value(), quadratic.taylor_over(at.value(), quadratic));
    }

    #[test]
    fn the_taylor_remainder_uses_the_derivative_over_the_whole_interval() {
        let cube = |r| {
            let x = Jet::new([r, Range::point(1.0), Range::point(0.0)]);
            x.times(x).times(x)
        };
        let centre = cube(Range::point(0.0));
        let offset = Range::new(-0.25, 0.5);
        let over = cube(offset);
        let bound = centre.taylor_over(offset, over);
        assert!(bound.lo() <= -0.015625 && bound.hi() >= 0.125);
        assert!(bound.largest_magnitude() < 0.38);
        assert_eq!(
            Jet::<_, 1>::constant(Range::point(0.0)).taylor_over(offset, Jet::<_, 1>::new([over.value()])),
            over.value()
        );
        // The special case against the general one: a jet at the station one order shorter than that over the
        // interval gives the bound of one of the same length, bit for bit; it reads the same derivatives.
        let shorter: Jet<Range, 2> = centre.lower();
        assert_eq!(shorter.derivatives(), [centre.value(), centre.derivative(1)]);
        assert_eq!(shorter.taylor_over(offset, over), bound);
        let lifted = Jet3::new([centre, over, centre]);
        assert_eq!(lifted.lower::<2>().coordinate(1), over.lower::<2>());
    }

    /// The jet of xᵖ at x, up to the third derivative.
    fn power(p: i32, x: f64) -> Jet<f64, 4> {
        let pf = f64::from(p);
        let to = |e: i32| {
            let m = (0..e.abs()).fold(1.0, |m, _| m * x);
            if e < 0 { 1.0 / m } else { m }
        };
        let term = |k: i32| {
            let falling = (0..k).fold(1.0, |f, i| f * (pf - f64::from(i)));
            if falling == 0.0 { 0.0 } else { falling * to(p - k) }
        };
        Jet::new([term(0), term(1), term(2), term(3)])
    }

    fn close(a: [f64; 4], b: [f64; 4]) -> bool {
        a.iter().zip(&b).all(|(x, y)| (x - y).abs() <= 1e-12 * (1.0 + y.abs()))
    }

    #[test]
    fn a_product_is_differentiated_by_the_rule_of_leibniz() {
        let x = 1.7;
        assert!(close(
            power(2, x).times(power(3, x)).derivatives(),
            power(5, x).derivatives()
        ));
    }

    #[test]
    fn a_quotient_is_the_product_with_the_reciprocal() {
        let x = 1.3;
        assert!(close(
            power(1, x).reciprocal().derivatives(),
            power(-1, x).derivatives()
        ));
        assert!(close(
            power(5, x).over(power(2, x)).derivatives(),
            power(3, x).derivatives()
        ));
    }

    #[test]
    fn the_root_of_a_square_is_the_function() {
        let x = 2.4;
        assert!(close(power(4, x).root().derivatives(), power(2, x).derivatives()));
    }

    #[test]
    fn a_constant_has_no_derivative_and_scales_a_jet() {
        let c: Jet<f64, 3> = Jet::constant(5.0);
        assert_eq!(c.derivatives(), [5.0, 0.0, 0.0]);
        assert_eq!(Jet::new([1.0, 2.0, 3.0]).scaled(2.0).derivatives(), [2.0, 4.0, 6.0]);
        assert_eq!(
            Jet::new([1.0, 2.0]).minus(Jet::new([0.5, 3.0])).derivatives(),
            [0.5, -1.0]
        );
    }

    #[test]
    fn jets_of_ranges_enclose_the_jets_at_every_point_of_their_interval() {
        // f(x) = x² + 1 and g(x) = x over [1, 2]: the enclosures of f / g, √f and f · g hold the jets at sampled x.
        let f = Jet::new([Range::new(2.0, 5.0), Range::new(2.0, 4.0)]);
        let g = Jet::new([Range::new(1.0, 2.0), Range::point(1.0)]);
        let quotient = f.over(g);
        let root = f.root();
        let product = f.times(g);
        for i in 0..=10 {
            let x = 1.0 + f64::from(i) / 10.0;
            let fx = Jet::new([x * x + 1.0, 2.0 * x]);
            let gx = Jet::new([x, 1.0]);
            for (enclosure, point) in [(quotient, fx.over(gx)), (root, fx.root()), (product, fx.times(gx))] {
                for k in 0..2 {
                    let (lo, hi) = enclosure.derivative(k).ends();
                    let value = point.derivative(k);
                    assert!(lo <= value && value <= hi, "{value} in [{lo}, {hi}]");
                }
            }
        }
    }

    #[test]
    fn scaling_is_the_product_with_the_constant() {
        for factor in [2.5, -3.0, 0.0, 1.0] {
            for r in [
                Range::new(-1.0, 2.0),
                Range::new(0.5, 4.0),
                Range::new(-3.0, -1.0),
                Range::ALL,
            ] {
                assert_eq!(JetScalar::scaled(r, factor), JetScalar::times(r, Range::point(factor)));
            }
            assert_eq!(JetScalar::scaled(1.5, factor), 1.5 * factor);
        }
    }

    #[test]
    fn a_range_divided_by_one_holding_zero_is_unbounded_and_a_root_drops_the_negative_part() {
        assert_eq!(Range::point(1.0).over(Range::new(-1.0, 2.0)), Range::ALL);
        // Each a step outward of the ends rounded to the nearest, which here are exact.
        let outward = |lo: f64, hi: f64| Range::new(lo.next_down(), hi.next_up());
        assert_eq!(Range::point(1.0).over(Range::new(-4.0, -2.0)), outward(-0.5, -0.25));
        // The root of 4 is exact, that of 0 as well.
        assert_eq!(JetScalar::root(Range::new(-1.0, 4.0)), Range::new(0.0, 2.0));
        assert_eq!(
            JetScalar::minus(Range::new(1.0, 2.0), Range::new(0.5, 3.0)),
            Range::new(-2.0, 1.5),
            "an exact difference"
        );
    }

    #[test]
    fn reciprocal_length_requires_a_resolved_direction() {
        let v = Jet3::<f64, 2>::of([Vec3::X * 2.0, Vec3::X]);
        assert_eq!(v.reciprocal_length().expect("nonzero").derivatives(), [0.5, -0.25]);
        let ranges = |x: Range| {
            Jet3::<Range, 2>::of_ranges([
                [x, Range::point(0.0), Range::point(0.0)],
                Range::coordinates_of(Vec3::X),
            ])
        };
        assert!(ranges(Range::new(-1.0, 2.0)).reciprocal_length().is_none());
        let inverse = ranges(Range::new(1.0, 2.0)).reciprocal_length().expect("positive");
        for x in [1.0, 1.5, 2.0] {
            let jet = Jet3::<f64, 2>::of([Vec3::X * x, Vec3::X])
                .reciprocal_length()
                .expect("nonzero");
            for k in 0..2 {
                let bound = inverse.derivative(k);
                assert!(bound.lo() <= jet.derivative(k) && jet.derivative(k) <= bound.hi());
            }
        }
    }

    #[test]
    fn a_moving_weight_interpolates_all_derivatives_of_both_ends() {
        let p = Jet3::of([Vec3::Z, Vec3::X, Vec3::Y, Vec3::Y, Vec3::ZERO]);
        let q = Jet3::of([Vec3::X * 2.0, Vec3::Y, Vec3::Y, Vec3::Z, Vec3::X]);
        for w in [-1.0, 0.0, 0.25, 1.0, 2.0] {
            let at = Jet::new([w, 0.5, 1.5, 0.0, -1.0]);
            let expected = p.plus(q.minus(p).times(at));
            let interpolate = at.vector_interpolator();
            assert_eq!(interpolate(p, q), expected);
            assert_eq!(interpolate(q, q), q);
        }
        let at = Jet::new([0.75]).vector_interpolator();
        assert_eq!(at(Jet3::of([Vec3::ZERO]), Jet3::of([Vec3::X])).at(0), Vec3::X * 0.75);
    }

    #[test]
    fn the_rate_of_a_weight_multiplies_only_relative_motion() {
        let a = Vec3::new(0.1, 0.25, 3.0);
        let b = Vec3::new(0.6, -0.75, 4.0);
        let at = Jet::new([Range::point(0.5), Range::new(-1.0, 1.0), Range::point(0.0)]);
        let apply = at.vector_interpolator();
        let lift = |p| Jet3::of_ranges([p, Vec3::Z, Vec3::X].map(Range::coordinates_of));
        let result = apply(lift(a), lift(b));
        let general = lift(a)
            .times(Jet::constant(Range::point(1.0)).minus(at))
            .plus(lift(b).times(at));
        assert!(result.ranges(1)[2].lo() > general.ranges(1)[2].lo());
        for v in [-1.0, 0.0, 1.0] {
            let point = |p| Jet3::of([p, Vec3::Z, Vec3::X]);
            let expected = point(a).plus(point(b).minus(point(a)).times(Jet::new([0.5, v, 0.0])));
            for n in 0..3 {
                for (i, r) in result.ranges(n).into_iter().enumerate() {
                    let x = expected.at(n).component(i);
                    assert!(r.lo() <= x && x <= r.hi());
                }
            }
        }
    }

    #[test]
    fn vectors_of_jets_have_the_derivatives_of_their_products() {
        // a(t) = (t, t², 1), b(t) = (1, t, t) at t = 2: a · b = t + t³ + t, a × b = (t³ − t, 1 − t², 0).
        let t = 2.0;
        let a = Jet3::of([
            Vec3::new(t, t * t, 1.0),
            Vec3::new(1.0, 2.0 * t, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ]);
        let b = Jet3::of([Vec3::new(1.0, t, t), Vec3::new(0.0, 1.0, 1.0), Vec3::ZERO]);
        assert_eq!(
            a.dot(b).derivatives(),
            [2.0 * t + t * t * t, 2.0 + 3.0 * t * t, 6.0 * t]
        );
        let c = a.cross(b);
        assert_eq!(c.at(0), Vec3::new(t * t * t - t, 1.0 - t * t, 0.0));
        assert_eq!(c.at(1), Vec3::new(3.0 * t * t - 1.0, -2.0 * t, 0.0));
        assert_eq!(c.at(2), Vec3::new(6.0 * t, -2.0, 0.0));
        // The map with the columns of the identity times t is the vector times t.
        let columns = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| Jet3::of([e * t, e, Vec3::ZERO]));
        assert_eq!(a.mapped(&columns).at(1), a.at(1) * t + a.at(0));
    }

    /// The vector with the coordinates `a` at the variable t of a straight line: a + t · b, as a jet of the order N − 1.
    fn line_of<T: JetScalar, const N: usize>(a: Vec3, b: Vec3, t: T) -> Jet3<T, N> {
        let at = |k: usize| {
            let mut derivatives = [T::constant(0.0); N];
            derivatives[0] = T::constant(a.component(k)).plus(t.scaled(b.component(k)));
            if N > 1 {
                derivatives[1] = T::constant(b.component(k));
            }
            Jet::new(derivatives)
        };
        Jet3::new([at(0), at(1), at(2)])
    }

    #[test]
    fn the_similarity_onto_a_vector_is_the_smallest_turn_scaled() {
        let (d, e) = (Vec3::new(1.0, 2.0, -0.5), Vec3::new(-0.3, 0.7, 2.0));
        let m = line_of::<f64, 1>(d, Vec3::ZERO, 0.0).similarity_onto(line_of::<f64, 1>(e, Vec3::ZERO, 0.0), None);
        let columns = m.map(|c| c.at(0));
        let apply = |x: Vec3| columns[0] * x.x + columns[1] * x.y + columns[2] * x.z;
        let scale = e.length() / d.length();
        // M d = e, and M is the scale times a rotation: its columns are orthogonal of the length of the scale, right-handed.
        assert!(apply(d).dist(e) < 1e-12);
        for (i, c) in columns.iter().enumerate() {
            assert!((c.length() - scale).abs() < 1e-12, "column {i}");
            assert!(c.dot(columns[(i + 1) % 3]).abs() < 1e-12);
        }
        assert!((columns[0].cross(columns[1]).dot(columns[2]) - scale * scale * scale).abs() < 1e-12);
        // It turns about d × e, which it leaves along itself, by the angle between d and e: the trace of a rotation is
        // 1 + 2 cos of its angle.
        let axis = d.cross(e);
        assert!(apply(axis).dist(axis * scale) < 1e-12);
        let trace = columns[0].x + columns[1].y + columns[2].z;
        assert!((trace / scale - (1.0 + 2.0 * crate::cos(d.angle(e)))).abs() < 1e-12);
    }

    #[test]
    fn the_derivative_of_a_similarity_is_that_of_its_columns_and_its_enclosure_holds_every_sample() {
        // d(t) = d0 + t a and e(t) = e0 + t b at t = 0.3: the columns of the jet against central differences of the
        // columns at points.
        let (d0, a) = (Vec3::new(1.0, 2.0, -0.5), Vec3::new(0.2, -0.4, 0.3));
        let (e0, b) = (Vec3::new(-0.3, 0.7, 2.0), Vec3::new(0.5, 0.1, -0.2));
        let columns_at = |t: f64| {
            line_of::<f64, 1>(d0, a, t)
                .similarity_onto(line_of::<f64, 1>(e0, b, t), None)
                .map(|c| c.at(0))
        };
        let t = 0.3;
        let jet = line_of::<f64, 2>(d0, a, t).similarity_onto(line_of::<f64, 2>(e0, b, t), None);
        let h = 1e-6;
        let (before, after) = (columns_at(t - h), columns_at(t + h));
        for i in 0..3 {
            let slope = (after[i] - before[i]) * (0.5 / h);
            assert!(jet[i].at(1).dist(slope) < 1e-7, "column {i}");
        }
        // Over t in [0.2, 0.4] the enclosure of the jet holds the value and the slope at every sample.
        let range = Range::new(0.2, 0.4);
        let boxed = line_of::<Range, 2>(d0, a, range).similarity_onto(line_of::<Range, 2>(e0, b, range), None);
        for step in 0..=10 {
            let t = 0.2 + 0.02 * f64::from(step);
            let point = line_of::<f64, 2>(d0, a, t).similarity_onto(line_of::<f64, 2>(e0, b, t), None);
            for i in 0..3 {
                for derivative in 0..2 {
                    let (value, ranges) = (point[i].at(derivative), boxed[i].ranges(derivative));
                    for (k, r) in ranges.iter().enumerate() {
                        let (lo, hi) = r.ends();
                        let x = value.component(k);
                        assert!(
                            lo <= x && x <= hi,
                            "column {i}, derivative {derivative}, coordinate {k}"
                        );
                    }
                }
            }
        }
        // Where the target may lie against the vector there is no smallest turn: the enclosure is unbounded.
        let spread = |x: f64| [Range::point(x), Range::new(-1e-3, 1e-3), Range::new(-1e-3, 1e-3)];
        let along: Jet3<Range, 2> = Jet3::constant(spread(1.0));
        let against: Jet3<Range, 2> = Jet3::constant(spread(-2.0));
        let [x, ..] = along.similarity_onto(against, None);
        assert_eq!(x.coordinate(0).value(), Range::ALL);
    }

    /// The vector a + t · b in the plane spanned by the vectors `basis` (coordinates `a` and `b` in them), as a jet of
    /// the order N − 1.
    fn in_plane<T: JetScalar, const N: usize>(basis: [Vec3; 2], a: [f64; 2], b: [f64; 2], t: T) -> Jet3<T, N> {
        let at = |k: usize| {
            let mut derivatives = [T::constant(0.0); N];
            let (u, v) = (basis[0].component(k), basis[1].component(k));
            derivatives[0] = T::constant(a[0] * u + a[1] * v).plus(t.scaled(b[0] * u + b[1] * v));
            if N > 1 {
                derivatives[1] = T::constant(b[0] * u + b[1] * v);
            }
            Jet::new(derivatives)
        };
        Jet3::new([at(0), at(1), at(2)])
    }

    /// The unit vector across a plane that no coordinate axis lies across, and an orthonormal basis of the plane.
    fn tilted_plane() -> (Vec3, [Vec3; 2]) {
        let n = Vec3::new(1.0, 2.0, 2.0).normalized().expect("not zero");
        let u = n.any_perpendicular().cross(n).normalized().expect("across n");
        (n, [u, n.cross(u)])
    }

    /// Whether every sample of the exact columns lies in the ranges of `columns`, in every place.
    fn encloses_samples(columns: &[Jet3<Range, 2>; 3], samples: &[[Jet3<f64, 2>; 3]]) -> bool {
        samples.iter().all(|exact| {
            (0..3).all(|i| {
                (0..2).all(|k| {
                    columns[i]
                        .ranges(k)
                        .iter()
                        .enumerate()
                        .all(|(j, r)| r.lo() <= exact[i].at(k).component(j) && exact[i].at(k).component(j) <= r.hi())
                })
            })
        })
    }

    #[test]
    fn the_turn_about_the_axis_of_a_plane_is_the_smallest_rotation_where_both_are_defined() {
        // d(t) and e(t) in a tilted plane, e at about 70° from d, away from a half turn.
        let (n, basis) = tilted_plane();
        let (a, b) = ([1.0, 0.3], [0.1, -0.2]);
        let (c, w) = ([0.3, 1.1], [-0.4, 0.2]);
        let t = 0.3;
        let (d, e) = (in_plane::<f64, 2>(basis, a, b, t), in_plane::<f64, 2>(basis, c, w, t));
        let (about, general) = (d.similarity_onto(e, Some(n)), d.similarity_onto(e, None));
        for i in 0..3 {
            for k in 0..2 {
                assert!(
                    about[i].at(k).dist(general[i].at(k)) < 1e-12,
                    "column {i}, derivative {k}"
                );
            }
        }
        // Over ranges: both enclose every sample of the exact columns, in a plane across a coordinate axis, where the
        // turn lies within the rotation in space, and in the tilted plane, where the boxes have width across the axis.
        let range = Range::new(0.2, 0.4);
        let samples = |basis: [Vec3; 2]| -> Vec<[Jet3<f64, 2>; 3]> {
            (0..=10)
                .map(|step| {
                    let t = 0.2 + 0.02 * f64::from(step);
                    in_plane::<f64, 2>(basis, a, b, t).similarity_onto(in_plane::<f64, 2>(basis, c, w, t), None)
                })
                .collect()
        };
        for (axis, basis) in [(Vec3::Z, [Vec3::X, Vec3::Y]), (n, basis)] {
            let (d, e) = (
                in_plane::<Range, 2>(basis, a, b, range),
                in_plane::<Range, 2>(basis, c, w, range),
            );
            let (about, general) = (d.similarity_onto(e, Some(axis)), d.similarity_onto(e, None));
            let exact = samples(basis);
            assert!(encloses_samples(&about, &exact), "about {axis:?}");
            assert!(encloses_samples(&general, &exact), "general, axis {axis:?}");
        }
        // The plane is known to a tolerance: a part ε out of it moves the turn by ε over the length of d, in angle.
        let epsilon = 1e-6;
        let lifted = |jet: Jet3<f64, 2>| {
            let z = Jet::new([epsilon, 0.0]);
            Jet3::new([jet.coordinate(0), jet.coordinate(1), z])
        };
        let xy = [Vec3::X, Vec3::Y];
        let (d, e) = (in_plane::<f64, 2>(xy, a, b, t), in_plane::<f64, 2>(xy, c, w, t));
        let (about, general) = (
            d.similarity_onto(e, Some(Vec3::Z)),
            lifted(d).similarity_onto(lifted(e), None),
        );
        let size = d.at(0).length();
        for i in 0..3 {
            assert!(
                about[i].at(0).dist(general[i].at(0)) < 10.0 * epsilon / size * about[i].at(0).length(),
                "{i}"
            );
        }
    }

    #[test]
    fn a_turn_about_the_axis_of_a_plane_passes_a_half_turn_where_the_rotation_in_space_has_no_bound() {
        // d = (1, 0, 0) and e(t) = (−2, t, 0) in the plane z = 0: e lies against d at t = 0 and the angle passes π.
        // The columns of M are (−2, t, 0), (−t, −2, 0) and (0, 0, |e|), smooth in t.
        let xy = [Vec3::X, Vec3::Y];
        let (d, e) = (
            |t: f64| in_plane::<f64, 2>(xy, [1.0, 0.0], [0.0, 0.0], t),
            |t: f64| in_plane::<f64, 2>(xy, [-2.0, 0.0], [0.0, 1.0], t),
        );
        for t in [-1e-3, 0.0, 1e-3, 0.2] {
            let [x, y, z] = d(t).similarity_onto(e(t), Some(Vec3::Z));
            let length = crate::sqrt(4.0 + t * t);
            assert!(
                x.at(0).dist(Vec3::new(-2.0, t, 0.0)) < 1e-12 && x.at(1).dist(Vec3::Y) < 1e-12,
                "x at {t}"
            );
            assert!(
                y.at(0).dist(Vec3::new(-t, -2.0, 0.0)) < 1e-12 && y.at(1).dist(-Vec3::X) < 1e-12,
                "y at {t}"
            );
            assert!(z.at(0).dist(Vec3::new(0.0, 0.0, length)) < 1e-12, "z at {t}");
            assert!(z.at(1).dist(Vec3::new(0.0, 0.0, t / length)) < 1e-12, "z at {t}");
        }
        // Over a range that holds the half turn the enclosure is bounded and holds the exact columns, where the
        // rotation in space has none.
        let range = Range::new(-0.5, 0.5);
        let (dr, er) = (
            in_plane::<Range, 2>(xy, [1.0, 0.0], [0.0, 0.0], range),
            in_plane::<Range, 2>(xy, [-2.0, 0.0], [0.0, 1.0], range),
        );
        let unbounded = dr.similarity_onto(er, None);
        assert!(unbounded.iter().all(|c| c.ranges(0).iter().all(|r| *r == Range::ALL)));
        let columns = dr.similarity_onto(er, Some(Vec3::Z));
        assert!((0..3).all(|i| (0..2).all(|k| {
            columns[i]
                .ranges(k)
                .iter()
                .all(|r| r.lo().is_finite() && r.hi().is_finite())
        })));
        let exact: Vec<_> = (0..=10)
            .map(|step| {
                let t = -0.5 + 0.1 * f64::from(step);
                d(t).similarity_onto(e(t), Some(Vec3::Z))
            })
            .collect();
        assert!(encloses_samples(&columns, &exact));
    }

    #[test]
    fn a_similarity_has_no_bound_where_the_vector_may_be_zero_or_the_axis_of_the_rotation_is_not_fixed() {
        let unbounded = |columns: [Jet3<Range, 2>; 3]| {
            columns
                .iter()
                .all(|c| (0..2).all(|k| c.ranges(k).iter().all(|r| *r == Range::ALL)))
        };
        // The vector exactly 0 (not 0 as the exact 0 times an unbounded quotient is), or holding 0, with or without an
        // axis.
        let zero: Jet3<Range, 2> = Jet3::constant([Range::point(0.0); 3]);
        let e = Jet3::constant([Range::point(1.0), Range::point(0.0), Range::point(0.0)]);
        let holds_zero = Jet3::constant([Range::new(-1.0, 1.0), Range::point(0.0), Range::point(0.0)]);
        for about in [None, Some(Vec3::Z)] {
            assert!(unbounded(zero.similarity_onto(e, about)));
            assert!(unbounded(holds_zero.similarity_onto(e, about)));
        }
        // A pair exactly against each other, without an axis, over ranges and at a point.
        let against = Jet3::constant([Range::point(-2.0), Range::point(0.0), Range::point(0.0)]);
        assert!(unbounded(e.similarity_onto(against, None)));
        let at_a_point: [Jet3<f64, 1>; 3] =
            Jet3::constant([1.0, 0.0, 0.0]).similarity_onto(Jet3::constant([-2.0, 0.0, 0.0]), None);
        assert!(at_a_point.iter().all(|c| c.at(0).x.is_infinite()));
        // Against each other within a box that spreads in space: the axis of the rotation swings.
        let spread = |x: f64| [Range::point(x), Range::new(-1e-3, 1e-3), Range::new(-1e-3, 1e-3)];
        let (along, against): (Jet3<Range, 2>, Jet3<Range, 2>) =
            (Jet3::constant(spread(1.0)), Jet3::constant(spread(-2.0)));
        assert!(unbounded(along.similarity_onto(against, None)));
    }

    #[test]
    fn a_composition_follows_the_rule_of_faa_di_bruno() {
        // g(y) = y³ at y = f(x) = x² with x = 1.5: (g ∘ f)(x) = x⁶.
        let x = 1.5;
        let y = x * x;
        let outer = [y * y * y, 3.0 * y * y, 6.0 * y, 6.0];
        let inner = [y, 2.0 * x, 2.0, 0.0];
        assert!(close(composed(outer, inner), power(6, x).derivatives()));
        assert_eq!(composed([1.0, 2.0], [3.0, 4.0]), [1.0, 8.0]);
        // The order 4 on (x³)² = x⁶ at x = 2, g(y) = y² at y = 8: 6 · 5 · 4 · 3 · x².
        let cube = [8.0, 12.0, 12.0, 6.0, 0.0];
        assert_eq!(
            composed([64.0, 16.0, 2.0, 0.0, 0.0], cube),
            [64.0, 192.0, 480.0, 960.0, 1440.0]
        );
        // Every term of it: g(y) = y⁴ + y³ at y = 2, f with the derivatives 3, 5, 7, 11.
        let outer = [24.0, 44.0, 60.0, 54.0, 24.0];
        assert_eq!(
            composed(outer, [2.0, 3.0, 5.0, 7.0, 11.0])[4],
            24.0 * 81.0 + 54.0 * 270.0 + 60.0 * (75.0 + 84.0) + 44.0 * 11.0
        );
    }

    #[test]
    fn a_vector_composition_encloses_every_order_including_a_reversed_map() {
        let outer = [Vec3::Y, Vec3::X, -Vec3::Z, Vec3::Y, -Vec3::X];
        let field = Jet3::of_ranges(outer.map(Range::coordinates_of));
        let inner = [2.0, -3.0, 5.0, -7.0, 11.0];
        let mut ranges = inner.map(Range::point);
        ranges[1] = Range::new(-3.0, -2.0);
        let bounds = field.composed(Jet::new(ranges));
        for speed in [-3.0, -2.5, -2.0] {
            let mut f = inner;
            f[1] = speed;
            let exact = composed(outer, f);
            let vector = Jet3::of(outer).composed(Jet::new(f));
            for (k, p) in exact.iter().enumerate() {
                assert_eq!(vector.at(k), *p);
                for (i, range) in bounds.ranges(k).into_iter().enumerate() {
                    assert!(range.lo() <= p.component(i) && p.component(i) <= range.hi());
                }
            }
        }
        assert!(bounds.ranges(1)[0].hi() < 0.0);
        assert_eq!(Jet3::of([Vec3::Z]).composed(Jet::new([2.0])).at(0), Vec3::Z);
    }

    /// (a · b − c) / a, written once over any arithmetic.
    fn formula<S: Bounded>(a: S, b: S, c: S) -> S {
        a.times(b).minus(c).over(a).plus(S::constant(1.0)).scaled(2.0)
    }

    #[test]
    fn a_formula_over_the_arithmetic_of_jets_gives_the_derivatives_of_the_formula_over_numbers() {
        // With a = x², b = x³ and c = x: 2 · ((x⁵ − x) / x² + 1) = 2 · (x³ − 1 / x + 1).
        let x = 1.6;
        let jets = formula(power(2, x), power(3, x), power(1, x));
        let expected = power(3, x).minus(power(-1, x)).plus(Jet::constant(1.0)).scaled(2.0);
        assert!(close(jets.derivatives(), expected.derivatives()));
        // The value is that of the formula on the numbers (a quotient of jets is a product with the reciprocal, so
        // within the rounding), and the least value that of the value.
        assert!((jets.value() - formula(x * x, x * x * x, x)).abs() <= 1e-12);
        assert_eq!(Bounded::least(jets), jets.value());
        let (sine, cosine): (Jet<f64, 3>, Jet<f64, 3>) = Bounded::sine_cosine(0.5);
        assert_eq!(sine.derivatives(), [sin_cos(0.5).0, 0.0, 0.0]);
        assert_eq!(cosine.derivatives(), [sin_cos(0.5).1, 0.0, 0.0]);
    }

    #[test]
    fn a_formula_over_jets_of_ranges_encloses_its_derivatives_over_the_interval() {
        // x ∈ [1.5, 1.7]: the jets of the powers over the interval hold those at every point of it.
        let over = |p: i32| -> Jet<Range, 4> {
            let (lo, hi) = (power(p, 1.5).derivatives(), power(p, 1.7).derivatives());
            // Every derivative of these powers is monotone over the interval.
            Jet::new(std::array::from_fn(|k| Range::spanning(lo[k], hi[k])))
        };
        let enclosed = formula(over(2), over(3), over(1));
        for x in [1.5, 1.55, 1.6, 1.65, 1.7] {
            let at = formula(power(2, x), power(3, x), power(1, x)).derivatives();
            for (k, value) in at.into_iter().enumerate() {
                let range = enclosed.derivative(k);
                assert!(range.lo() <= value && value <= range.hi(), "derivative {k} at {x}");
            }
        }
        assert_eq!(Bounded::least(enclosed), enclosed.value().lo());
    }
}
