//! Jets: the value of a function of one variable with its derivatives up to a fixed order at one place, and the
//! arithmetic on them by the rules of differentiation: the rule of Leibniz for a product, the recurrences of the
//! reciprocal and of the square root, the rule of Faà di Bruno for a composition. Over `f64` a jet holds the
//! derivatives at a point; over [`Range`] it holds enclosures of them over an interval, and every operation, the same
//! rule applied by interval arithmetic rounded outward, encloses the exact result over that interval. A formula written once on jets so gives
//! both the derivatives of what it defines and the boxes of those derivatives, e.g. for a surface moved by a
//! similarity that depends on its parameter.

use crate::bernstein::{VectorSpace, binomial};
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
}

/// An arithmetic of enclosures: [`JetScalar`] with the least value a scalar stands for (the number itself, the lower
/// end of a range), for the choices that must hold for every value of a range, and the constants a formula needs in
/// the same arithmetic, so that over ranges they hold the exact values.
pub trait Bounded: JetScalar {
    /// The least value the scalar stands for.
    fn least(self) -> f64;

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
        Jet::new(std::array::from_fn(|n| {
            (0..=n).fold(T::constant(0.0), |sum, k| {
                sum.plus(
                    self.derivatives[k]
                        .times(other.derivatives[n - k])
                        .scaled(binomial(n, k)),
                )
            })
        }))
    }

    /// The jet of the product with the number `factor`.
    pub fn scaled(self, factor: f64) -> Jet<T, N> {
        Jet::new(self.derivatives.map(|d| d.scaled(factor)))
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

/// The least value of a jet is that of its value, the function itself: the choices a formula takes on it (a radius
/// that must be positive) concern the function, not its derivatives. Its constants are jets of constants.
impl<T: Bounded, const N: usize> Bounded for Jet<T, N> {
    #[inline]
    fn least(self) -> f64 {
        self.value().least()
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

    /// The jet of coordinate `k`.
    ///
    /// # Preconditions
    /// k < 3.
    pub fn coordinate(&self, k: usize) -> Jet<T, N> {
        self.coordinates[k]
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
    assert!(
        (1..=5).contains(&N),
        "the chain rule is written out up to the order 4, asked for {}",
        N - 1
    );
    let mut d = [P::ZERO; N];
    d[0] = outer[0];
    if N > 1 {
        d[1] = outer[1] * inner[1];
    }
    if N > 2 {
        d[2] = outer[2] * (inner[1] * inner[1]) + outer[1] * inner[2];
    }
    if N > 3 {
        d[3] =
            outer[3] * (inner[1] * inner[1] * inner[1]) + outer[2] * (3.0 * inner[1] * inner[2]) + outer[1] * inner[3];
    }
    if N > 4 {
        let square = inner[1] * inner[1];
        d[4] = outer[4] * (square * square)
            + outer[3] * (6.0 * square * inner[2])
            + outer[2] * (3.0 * inner[2] * inner[2] + 4.0 * inner[1] * inner[3])
            + outer[1] * inner[4];
    }
    d
}

#[cfg(test)]
mod tests {
    use super::*;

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
