//! Adaptive numerical integration over intervals, rectangles and triangles, of a number or of several numbers at once
//! ([`Integrand`]).
//!
//! Every rule estimates its own error. While the estimates of all pieces of an integration sum to more than its
//! target, the piece with the largest estimate is refined; the target bounds the sum, so that the pieces are spent
//! where the integrand is rough, not spread by size. Ties are broken by the order in which the pieces were made, and
//! the results are summed in that order, so that the sum is the same on every platform.
//!
//! A piece is integrated by nested rules in two stages: first by the 7-point Gauss rule (on a cell its tensor
//! product, 49 nodes), whose error is estimated by its difference to the lower rule on five of its nodes; refined, it
//! is taken on by the 15-point Kronrod rule (225 nodes on a cell), which evaluates only the nodes the Gauss rule did
//! not, its error estimated by its difference to the Gauss rule. Only a piece at the second stage is subdivided. Each
//! stage returns the higher of its two rules and estimates the error of the lower one, so that a piece nearly
//! polynomial over its extent (a plane, a small cell of a smooth surface) is done with the Gauss nodes alone.
//!
//! Comparisons with operators: the error estimates of the pieces against each other and their sum against the target.
//! They decide where to refine, and the result carries the target it reached.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use pm_trace::{Counter, Trace};

use crate::boxes::Box2;
use crate::linalg::max_abs;
use crate::math::cos;
use crate::range::Range;
use crate::solve::SolveError;
use crate::vector::Vec2;

/// Most pieces (subintervals or cells) one adaptive integration makes by subdividing, per piece it starts with (one,
/// or one per part of a triangle cut at the lines of a grid). Smooth integrands reach targets near the rounding of
/// `f64` in a few dozen pieces; a thousand allows kinks and nearly singular integrands while bounding the cost of the
/// subdivision to 15,000 evaluations per interval and 225,000 per rectangle or triangle it starts with.
pub const QUADRATURE_MAX_INTERVALS: usize = 1000;

/// Nodes of the 15-point Gauss-Kronrod rule on [−1, 1], the non-negative half, largest first; the negative nodes are
/// their mirror images. The odd entries (index 1, 3, 5, 7) are the nodes of the embedded 7-point Gauss rule. Values
/// from the mathematics of the rule (as tabulated in QUADPACK), rounded to `f64`.
const KRONROD_NODES: [f64; 8] = [
    0.9914553711208126,
    0.9491079123427585,
    0.8648644233597691,
    0.7415311855993945,
    0.5860872354676911,
    0.4058451513773972,
    0.20778495500789848,
    0.0,
];

/// Weights of the 15-point Kronrod rule at [`KRONROD_NODES`].
const KRONROD_WEIGHTS: [f64; 8] = [
    0.022935322010529224,
    0.06309209262997856,
    0.10479001032225019,
    0.14065325971552592,
    0.1690047266392679,
    0.19035057806478542,
    0.20443294007529889,
    0.20948214108472782,
];

/// Weights of the 7-point Gauss rule at the odd entries of [`KRONROD_NODES`].
const GAUSS_WEIGHTS: [f64; 4] = [
    0.1294849661688697,
    0.27970539148927664,
    0.3818300505051189,
    0.4179591836734694,
];

/// Number of nodes of the Kronrod rule.
const KRONROD_POINTS: usize = 2 * KRONROD_NODES.len() - 1;

/// The most columns, and the most nodes of a column, in one block of [`Quadrature::integrate_columns`]: those of the
/// Kronrod rule.
pub const BLOCK_NODES: usize = KRONROD_POINTS;

/// The entries of [`KRONROD_NODES`] that, with their mirror images, are the nodes of the lower rule that estimates the
/// error of the Gauss rule ([`LOWER_WEIGHTS`]): 0, ±0.7415 and ±0.9491, five of the seven Gauss nodes.
const LOWER_ENTRIES: [usize; 3] = [1, 3, 7];

/// Weights of the lower rule at the entries [`LOWER_ENTRIES`] of [`KRONROD_NODES`]: the interpolatory rule on five
/// of the seven Gauss nodes, exact for polynomials of degree up to 5, for its difference to the Gauss rule as the
/// estimate of the error of the Gauss rule (a null rule of degree 5 on the Gauss nodes). Of the three symmetric
/// subsets of five Gauss nodes, those without ±0.4058 are the one whose weights are all positive. With a² and b² the
/// squares of the outer nodes, from ∫ 1, ∫ x² and ∫ x⁴ over [−1, 1].
const LOWER_WEIGHTS: [f64; 3] = {
    let (a, b) = (KRONROD_NODES[LOWER_ENTRIES[1]], KRONROD_NODES[LOWER_ENTRIES[0]]);
    let (a2, b2) = (a * a, b * b);
    let inner = (b2 / 3.0 - 1.0 / 5.0) / (a2 * (b2 - a2));
    let outer = (1.0 / 5.0 - a2 / 3.0) / (b2 * (b2 - a2));
    [outer, inner, 2.0 - 2.0 * inner - 2.0 * outer]
};

/// A node of the nested rules on [−1, 1] with its weight in each of them, 0 in a rule it is no node of.
#[derive(Clone, Copy, Debug)]
struct Node {
    /// The place on [−1, 1].
    x: f64,
    /// The weight in the 15-point Kronrod rule.
    kronrod: f64,
    /// The weight in the 7-point Gauss rule.
    gauss: f64,
    /// The weight in the lower rule of five points ([`LOWER_WEIGHTS`]).
    lower: f64,
    /// The stage at which the node is evaluated: that of the Gauss rule for its nodes, else that of the Kronrod rule.
    stage: Stage,
}

/// The stage of a piece of an adaptive integration: which of the nested rules it has been evaluated by.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stage {
    /// The nodes of the Gauss rule: the integral by the Gauss rule, its error estimated against the lower rule.
    Gauss,
    /// All nodes of the Kronrod rule: the integral by the Kronrod rule, its error estimated against the Gauss rule.
    Kronrod,
}

/// The sums of the values of an integrand at the nodes of a piece evaluated so far, each times its weight in one of
/// the nested rules and the measure of the piece.
#[derive(Clone, Copy, Debug)]
struct Sums<T> {
    lower: T,
    gauss: T,
    kronrod: T,
}

impl<T: Integrand> Sums<T> {
    const ZERO: Sums<T> = Sums {
        lower: T::ZERO,
        gauss: T::ZERO,
        kronrod: T::ZERO,
    };

    /// Adds `value` with the weights `weights` (lower, Gauss, Kronrod).
    fn add(&mut self, value: T, weights: (f64, f64, f64)) {
        self.lower = self.lower.plus(value.times(weights.0));
        self.gauss = self.gauss.plus(value.times(weights.1));
        self.kronrod = self.kronrod.plus(value.times(weights.2));
    }

    /// The sums of `self` and `other`, each times `factor` (the measure of a piece).
    fn plus_scaled(self, other: Sums<T>, factor: f64) -> Sums<T> {
        Sums {
            lower: self.lower.plus(other.lower.times(factor)),
            gauss: self.gauss.plus(other.gauss.times(factor)),
            kronrod: self.kronrod.plus(other.kronrod.times(factor)),
        }
    }

    /// The integral of a piece evaluated through `stage` and the estimate of its error: the higher rule of the stage,
    /// and the magnitude of its difference to the lower one.
    fn result(&self, stage: Stage) -> (T, f64) {
        let (higher, lower) = match stage {
            Stage::Gauss => (self.gauss, self.lower),
            Stage::Kronrod => (self.kronrod, self.gauss),
        };
        (higher, minus(higher, lower).magnitude())
    }
}

/// The nodes of the nested rules on [−1, 1] in ascending order.
const NESTED_RULE: [Node; KRONROD_POINTS] = {
    let last = KRONROD_NODES.len() - 1;
    let mut nodes = [Node {
        x: 0.0,
        kronrod: 0.0,
        gauss: 0.0,
        lower: 0.0,
        stage: Stage::Kronrod,
    }; KRONROD_POINTS];
    let mut p = 0;
    while p < KRONROD_POINTS {
        let (k, sign) = if p <= last {
            (p, -1.0)
        } else {
            (KRONROD_POINTS - 1 - p, 1.0)
        };
        let gauss = k % 2 == 1;
        let mut lower = 0.0;
        let mut e = 0;
        while e < LOWER_ENTRIES.len() {
            if LOWER_ENTRIES[e] == k {
                lower = LOWER_WEIGHTS[e];
            }
            e += 1;
        }
        nodes[p] = Node {
            x: sign * KRONROD_NODES[k],
            kronrod: KRONROD_WEIGHTS[k],
            gauss: if gauss { GAUSS_WEIGHTS[k / 2] } else { 0.0 },
            lower,
            stage: if gauss { Stage::Gauss } else { Stage::Kronrod },
        };
        p += 1;
    }
    nodes
};

/// The highest degree of a polynomial the 15-point Kronrod rule integrates exactly ([`Quadrature::kronrod`]): 3n + 1
/// for the Kronrod extension of the n-point Gauss rule with n = 7 odd, from the mathematics of the rule.
pub const KRONROD_EXACT_DEGREE: usize = 3 * (KRONROD_NODES.len() - 1) + 1;

/// A value an adaptive quadrature integrates: a number, or a fixed array of numbers integrated together over the same
/// pieces, so that one subdivision and one evaluation per node serve all of them (e.g. the volume, the moments and the
/// products of inertia of a body). The error of a piece is that of its worst component, so every component meets the
/// target.
pub trait Integrand: Copy {
    /// The value 0.
    const ZERO: Self;

    /// The sum, component by component.
    fn plus(self, other: Self) -> Self;

    /// The value times `factor`, component by component.
    fn times(self, factor: f64) -> Self;

    /// The largest absolute value of a component; NaN if a component is NaN, so that a NaN error estimate never
    /// accepts a piece.
    fn magnitude(self) -> f64;
}

impl Integrand for f64 {
    const ZERO: f64 = 0.0;

    fn plus(self, other: f64) -> f64 {
        self + other
    }

    fn times(self, factor: f64) -> f64 {
        self * factor
    }

    fn magnitude(self) -> f64 {
        self.abs()
    }
}

impl<const N: usize> Integrand for [f64; N] {
    const ZERO: [f64; N] = [0.0; N];

    fn plus(self, other: [f64; N]) -> [f64; N] {
        std::array::from_fn(|i| self[i] + other[i])
    }

    fn times(self, factor: f64) -> [f64; N] {
        self.map(|x| x * factor)
    }

    fn magnitude(self) -> f64 {
        max_abs(&self)
    }
}

/// The difference a − b of two integrands.
fn minus<T: Integrand>(a: T, b: T) -> T {
    a.plus(b.times(-1.0))
}

/// What an adaptive integration has to reach: the error estimates of its pieces sum to at most the larger of an
/// absolute bound and a share (`relative`) of the magnitude of the integral ([`Integrand::magnitude`]). A plain number
/// is the absolute bound alone.
///
/// The relative share is for a quantity that is needed to a number of digits whatever its size (a bound that only
/// scales a tolerance); the absolute bound then keeps an integral of nearly 0 from chasing the rounding of its
/// integrand.
///
/// Invariant: `absolute` > 0 and finite, 0 ≤ `relative` < 1. Established by the constructors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QuadratureTarget {
    absolute: f64,
    relative: f64,
}

impl QuadratureTarget {
    /// The target `absolute`, in the units of the integral.
    ///
    /// # Preconditions
    /// `absolute` > 0 and finite.
    pub fn absolute(absolute: f64) -> QuadratureTarget {
        QuadratureTarget::relative_or_absolute(0.0, absolute)
    }

    /// The target of `relative` times the magnitude of the integral, or `absolute` where that is larger.
    ///
    /// # Preconditions
    /// `absolute` > 0 and finite; 0 ≤ `relative` < 1.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Quadrature, QuadratureTarget};
    ///
    /// // 1000 x² over [0, 3]: 9000, to two digits: the target is 90, not the absolute 1e-9.
    /// let target = QuadratureTarget::relative_or_absolute(1e-2, 1e-9);
    /// let integral = Quadrature::integrate(|x: f64| 1000.0 * x * x, 0.0, 3.0, target).expect("converges");
    /// assert!((integral - 9000.0).abs() <= 90.0);
    /// ```
    pub fn relative_or_absolute(relative: f64, absolute: f64) -> QuadratureTarget {
        assert!(
            absolute > 0.0 && absolute.is_finite(),
            "the absolute target of an integration is positive and finite, got {absolute}"
        );
        assert!(
            (0.0..1.0).contains(&relative),
            "the relative target of an integration is in [0, 1), got {relative}"
        );
        QuadratureTarget { absolute, relative }
    }

    /// The target of a part that has `fraction` of the absolute bound and the same relative share. Parts each within
    /// their targets, whose fractions sum to 1, are together within the target of the whole when their integrals have
    /// one sign (e.g. of a density that is nowhere negative); else within the absolute bound plus the relative share
    /// of the sum of their magnitudes.
    ///
    /// # Preconditions
    /// 0 < `fraction` ≤ 1.
    pub fn share(self, fraction: f64) -> QuadratureTarget {
        assert!(
            fraction > 0.0 && fraction <= 1.0,
            "a share of a target is in (0, 1], got {fraction}"
        );
        QuadratureTarget::relative_or_absolute(self.relative, self.absolute * fraction)
    }

    /// The bound of the sum of the error estimates for the integral `integral`.
    fn bound<T: Integrand>(self, integral: T) -> f64 {
        self.absolute.max(self.relative * integral.magnitude())
    }
}

impl From<f64> for QuadratureTarget {
    /// [`QuadratureTarget::absolute`].
    fn from(absolute: f64) -> QuadratureTarget {
        QuadratureTarget::absolute(absolute)
    }
}

/// Adaptive integration.
pub enum Quadrature {}

impl Quadrature {
    /// The integral of `f` over [a, b], adaptive with the nested rules of Gauss and Kronrod (5/7/15 points): while the
    /// error estimates (of the worst component) of the subintervals sum to more than `target` allows, the subinterval
    /// with the largest estimate is refined: from the 7-point Gauss rule, estimated against the lower rule on five of
    /// its nodes, to the 15-point Kronrod rule, estimated as |K15 − G7|; at the Kronrod rule it is halved.
    ///
    /// # Preconditions
    /// a ≤ b, both finite.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`QUADRATURE_MAX_INTERVALS`] subintervals would be needed, or if an
    /// error estimate is NaN.
    ///
    /// # Cost
    /// 7 evaluations of `f` per subinterval, 8 more for one taken on by the Kronrod rule; a queue of the subintervals.
    pub fn integrate<T: Integrand>(
        mut f: impl FnMut(f64) -> T,
        a: f64,
        b: f64,
        target: impl Into<QuadratureTarget>,
    ) -> Result<T, SolveError> {
        assert!(
            a <= b && a.is_finite() && b.is_finite(),
            "integration over a finite interval a <= b"
        );
        adapt(
            [(a, b)],
            target.into(),
            QUADRATURE_MAX_INTERVALS,
            |&(lo, hi), stage, sums| {
                let (half, mid) = ((hi - lo) * 0.5, lo + (hi - lo) * 0.5);
                let mut added = Sums::ZERO;
                for node in NESTED_RULE.iter().filter(|node| node.stage == stage) {
                    added.add(f(mid + half * node.x), (node.lower, node.gauss, node.kronrod));
                }
                *sums = sums.plus_scaled(added, half);
            },
            |&(lo, hi)| {
                let mid = lo + (hi - lo) * 0.5;
                [(lo, mid), (mid, hi)]
            },
        )
    }

    /// The 15-point Kronrod rule over [a, b] once, without an estimate of its error and without subdivision: exact for
    /// a polynomial of degree up to [`KRONROD_EXACT_DEGREE`], up to rounding, e.g. ½ C × C′ over a span of a B-spline
    /// curve without weights, whose degree is 2p − 1 for the degree p of the curve.
    ///
    /// # Parameters
    /// - `f`: the integrand, called at the 15 nodes of the rule on [a, b].
    /// - `a`: the lower end of the interval.
    /// - `b`: the upper end.
    ///
    /// # Returns
    /// The integral of `f` over [a, b] by the rule; for a polynomial of at most [`KRONROD_EXACT_DEGREE`] its exact
    /// value up to rounding.
    ///
    /// # Preconditions
    /// a ≤ b, both finite.
    ///
    /// # Cost
    /// 15 evaluations of `f`, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Quadrature;
    ///
    /// // x⁹ over [0, 2]: 2¹⁰ / 10, exactly, as the degree 9 lies within the exactness of the rule.
    /// let integral = Quadrature::kronrod(|x: f64| x * x * x * x * x * x * x * x * x, 0.0, 2.0);
    /// assert!((integral - 102.4).abs() < 1e-12);
    /// ```
    pub fn kronrod<T: Integrand>(mut f: impl FnMut(f64) -> T, a: f64, b: f64) -> T {
        assert!(
            a <= b && a.is_finite() && b.is_finite(),
            "integration over a finite interval a <= b"
        );
        let (half, mid) = ((b - a) * 0.5, a + (b - a) * 0.5);
        let mut sum = T::ZERO;
        for node in &NESTED_RULE {
            sum = sum.plus(f(mid + half * node.x).times(node.kronrod));
        }
        sum.times(half)
    }

    /// The integral of `f` over [bounds[0], bounds[last]] for an `f` that is a polynomial of degree at most `degree`
    /// between every two consecutive bounds, e.g. over the spans of a B-spline: exact up to rounding, by the
    /// Gauss–Legendre rule with the fewest points exact for it ([`gauss_legendre`]), ⌊degree / 2⌋ + 1, on each of them,
    /// without an estimate of an error. E.g. u v′ over the spans of a curve of degree p in a parameter plane, of degree
    /// 2p − 1, with p points per span where the 15 of [`Quadrature::kronrod`] would evaluate the curve several times as
    /// often.
    ///
    /// # Preconditions
    /// The bounds ascend and are finite.
    ///
    /// # Cost
    /// ⌊degree / 2⌋ + 1 evaluations of `f` per pair of consecutive bounds; the rule once, O(degree²) arithmetic with a
    /// cosine per two points and two allocations, none without such a pair.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Quadrature;
    ///
    /// // x⁵ for x < 1 and 1 beyond, over [0, 2] by three points each: 1 / 6 + 1.
    /// let f = |x: f64| if x < 1.0 { x * x * x * x * x } else { 1.0 };
    /// let integral = Quadrature::polynomial(f, &[0.0, 1.0, 2.0], 5);
    /// assert!((integral - 7.0 / 6.0).abs() < 1e-14);
    /// ```
    pub fn polynomial<T: Integrand>(mut f: impl FnMut(f64) -> T, bounds: &[f64], degree: usize) -> T {
        assert!(
            bounds.is_sorted() && bounds.iter().all(|b| b.is_finite()),
            "integration over finite, ascending bounds, got {bounds:?}"
        );
        if bounds.len() < 2 {
            return T::ZERO;
        }
        let (nodes, weights) = gauss_legendre(degree / 2 + 1);
        bounds.windows(2).fold(T::ZERO, |integral, w| {
            let (half, mid) = ((w[1] - w[0]) * 0.5, w[0] + (w[1] - w[0]) * 0.5);
            let sum = nodes
                .iter()
                .zip(&weights)
                .fold(T::ZERO, |sum, (&x, &weight)| sum.plus(f(mid + half * x).times(weight)));
            integral.plus(sum.times(half))
        })
    }

    /// The integral of `f` over a rectangle, with the tensor products of the nested rules of Gauss and Kronrod: while
    /// the error estimates (of the worst component) of the cells sum to more than `target` allows, the cell with the
    /// largest estimate is refined, from the tensor product of the Gauss rule to that of the Kronrod rule, and at
    /// that split into four.
    ///
    /// # Preconditions
    /// `region` is non-empty and finite.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`QUADRATURE_MAX_INTERVALS`] cells would be needed, or if an error
    /// estimate is NaN.
    ///
    /// # Cost
    /// 49 evaluations of `f` per cell, 176 more for one taken on by the Kronrod rule; a queue of the cells.
    pub fn integrate_2d<T: Integrand>(
        mut f: impl FnMut(f64, f64) -> T,
        region: Box2,
        target: impl Into<QuadratureTarget>,
    ) -> Result<T, SolveError> {
        Quadrature::integrate_columns(
            |_, xs, ys, values| point_by_point(&mut f, xs, ys, values),
            &[region],
            None,
            QUADRATURE_MAX_INTERVALS,
            target,
        )
    }

    /// The sum of the integrals over the rectangles `cells`, each of an integrand of its own, evaluated by blocks of
    /// columns: the nodes of a rule on a rectangle lie on lines of one x, and an integrand that does part of its work
    /// per x (a surface at one u) does it once per line. The rectangles are integrated together with the nested rules
    /// of [`Quadrature::integrate_2d`]: refined until the error estimates of all of them sum to at most what `target`
    /// allows. E.g. the integral over a face, whose cells are the columns below the pieces of its boundary.
    ///
    /// # Parameters
    /// - `block`: `block(k, xs, ys, values)` writes the value of the integrand of `cells[k]` at (`xs[i]`, `ys[j]`) to
    ///   `values[i · ys.len() + j]`. At most [`BLOCK_NODES`] xs and as many ys at a time.
    /// - `cells`: the rectangles.
    /// - `degree`: where every integrand is a polynomial in y, a bound of its degree: the columns are then integrated by
    ///   the Gauss–Legendre rule with the fewest nodes exact for it, and only the xs are refined.
    /// - `most`: the most cells made by subdividing, per rectangle.
    /// - `target`: what the integral has to reach.
    ///
    /// # Returns
    /// The integral; 0 without a rectangle.
    ///
    /// # Preconditions
    /// Every rectangle is non-empty and finite; `degree` is at most [`COLUMN_EXACT_DEGREE`].
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more cells would be needed than `most` allows, or if an error estimate is NaN.
    ///
    /// # Cost
    /// Per cell a block of 7 columns of 7 nodes, two more of together 176 nodes for one taken on by the Kronrod rule;
    /// with a `degree` d 7 columns of ⌊d / 2⌋ + 1 nodes, and 8 more. A queue of the cells; with a `degree` the rule once
    /// ([`gauss_legendre`]).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Box2, Quadrature, Vec2};
    ///
    /// // sin x · y² over [0, 1] × [0, 1] and over [1, 2] × [0, 1], the sine once per column: (1 − cos 2) / 3.
    /// let cells = [0.0, 1.0].map(|x| Box2::new(Vec2::new(x, 0.0), Vec2::new(x + 1.0, 1.0)));
    /// let block = |_: usize, xs: &[f64], ys: &[f64], values: &mut [f64]| {
    ///     for (row, x) in values.chunks_mut(ys.len()).zip(xs) {
    ///         let sine = pm_numerics::sin(*x);
    ///         row.iter_mut().zip(ys).for_each(|(value, y)| *value = sine * y * y);
    ///     }
    /// };
    /// let exact = (1.0 - pm_numerics::cos(2.0)) / 3.0;
    /// for degree in [None, Some(2)] {
    ///     let integral = Quadrature::integrate_columns(block, &cells, degree, 100, 1e-12).expect("converges");
    ///     assert!((integral - exact).abs() < 1e-12);
    /// }
    /// ```
    pub fn integrate_columns<T: Integrand>(
        mut block: impl FnMut(usize, &[f64], &[f64], &mut [T]),
        cells: &[Box2],
        degree: Option<usize>,
        most: usize,
        target: impl Into<QuadratureTarget>,
    ) -> Result<T, SolveError> {
        assert!(
            cells.iter().all(|cell| !cell.is_empty() && cell.is_finite()),
            "integration over non-empty, finite rectangles"
        );
        let mut rule = match degree {
            None => TensorRule::nested(),
            Some(degree) => TensorRule::exact_across(degree),
        };
        let first = cells.iter().copied().enumerate();
        let add = |&(k, cell): &(usize, Box2), stage: Stage, sums: &mut Sums<T>| {
            rule.add(&mut |xs, ys, values| block(k, xs, ys, values), &cell, stage, sums);
        };
        match degree {
            None => adapt(first, target.into(), most, add, |&(k, cell)| {
                cell.quarters().map(|quarter| (k, quarter))
            }),
            Some(_) => adapt(first, target.into(), most, add, |&(k, cell)| {
                let middle = cell.center().x;
                [
                    (k, Box2::new(cell.min, Vec2::new(middle, cell.max.y))),
                    (k, Box2::new(Vec2::new(middle, cell.min.y), cell.max)),
                ]
            }),
        }
    }

    /// The integral of `f` over the triangle a, b, c, with the sign of its orientation: negative if a, b, c run
    /// clockwise. The unit square is mapped onto the triangle (Duffy), (ξ, η) ↦ a + ξ (b − a) + ξ η (c − b), with
    /// Jacobian 2 · area · ξ (signed), and integrated as [`Quadrature::integrate_2d`] does. The side ξ = 0 collapses
    /// into the corner a; the integrand stays smooth there, because the Jacobian vanishes with it. For example the mass
    /// properties over the triangulation of a face in its parameter space.
    ///
    /// Signed, so that the triangles of a triangulation sum to the integral over its region whatever their shape:
    /// every inner side is run once each way. A triangulation made in another plane and taken over by its corners (a
    /// face triangulated in a chart of its surface, whose sides are straight in the chart but not in the parameter
    /// plane) can have a thin triangle that runs the other way round there; its integral then cancels the overlap of
    /// its neighbours.
    ///
    /// # Preconditions
    /// The corners are finite. A degenerate triangle has the integral 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`QUADRATURE_MAX_INTERVALS`] cells would be needed, or if an error
    /// estimate is NaN.
    ///
    /// # Cost
    /// 49 evaluations of `f` per cell of the square, 176 more for one taken on by the Kronrod rule, as for
    /// [`Quadrature::integrate_2d`].
    pub fn integrate_triangle<T: Integrand>(
        f: impl FnMut(f64, f64) -> T,
        a: Vec2,
        b: Vec2,
        c: Vec2,
        target: impl Into<QuadratureTarget>,
    ) -> Result<T, SolveError> {
        assert!(
            [a, b, c].iter().all(|p| p.is_finite()),
            "integration over a finite triangle"
        );
        integrate_triangles(f, &[[a, b, c]], target.into())
    }

    /// The integral of `f` over the triangle a, b, c, with the sign of its orientation, for an `f` that is smooth
    /// only within the cells of a grid: the triangle is cut by the lines x = `xs[i]` and y = `ys[j]` into its parts
    /// in the cells, each fanned into triangles, and the triangles are integrated together as
    /// [`Quadrature::integrate_triangle`] integrates one: the cells of all of them share `target`. E.g. the mass
    /// properties over a face on a fitted surface, whose derivatives jump at the knots: across a knot the rule
    /// converges slowly, within a cell in a few pieces.
    ///
    /// Lines that do not cross the interior of the triangle cut nothing; without such lines the result is that of
    /// [`Quadrature::integrate_triangle`], the same values.
    ///
    /// # Preconditions
    /// The corners are finite; `xs` and `ys` ascend. A degenerate triangle has the integral 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the parts together would need more than [`QUADRATURE_MAX_INTERVALS`] cells per
    /// part, or if an error estimate is NaN.
    ///
    /// # Cost
    /// As for [`Quadrature::integrate_triangle`] per cell, at least one cell per part; a part per cell of the grid
    /// the triangle meets, and per triangle the polygons of its parts.
    pub fn integrate_triangle_in_cells<T: Integrand>(
        f: impl FnMut(f64, f64) -> T,
        a: Vec2,
        b: Vec2,
        c: Vec2,
        xs: &[f64],
        ys: &[f64],
        target: impl Into<QuadratureTarget>,
    ) -> Result<T, SolveError> {
        assert!(
            xs.is_sorted() && ys.is_sorted(),
            "the lines of the cells of an integration ascend"
        );
        assert!(
            [a, b, c].iter().all(|p| p.is_finite()),
            "integration over a finite triangle"
        );
        let mut parts = Vec::new();
        if Vec2::double_area(a, b, c) != 0.0 {
            for strip in cut_at(vec![a, b, c], xs, |p| p.x) {
                for part in cut_at(strip, ys, |p| p.y) {
                    for k in 1..part.len() - 1 {
                        parts.push([part[0], part[k], part[k + 1]]);
                    }
                }
            }
        }
        integrate_triangles(f, &parts, target.into())
    }
}

/// The integral of `f` over the triangles `triangles`, each with the sign of its orientation, each mapped from the
/// unit square as [`Quadrature::integrate_triangle`] describes; the cells of all of them refined together until
/// their error estimates sum to at most `target`. Degenerate triangles add nothing and take no cell.
fn integrate_triangles<T: Integrand>(
    mut f: impl FnMut(f64, f64) -> T,
    triangles: &[[Vec2; 3]],
    target: QuadratureTarget,
) -> Result<T, SolveError> {
    let square = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    let solid: Vec<usize> = (0..triangles.len())
        .filter(|&k| {
            let [a, b, c] = triangles[k];
            Vec2::double_area(a, b, c) != 0.0
        })
        .collect();
    let mut rule = TensorRule::nested();
    adapt(
        solid.iter().map(|&k| (k, square)),
        target,
        QUADRATURE_MAX_INTERVALS,
        |&(k, cell), stage, sums| {
            let [a, b, c] = triangles[k];
            let (ab, bc, double_area) = (b - a, c - b, Vec2::double_area(a, b, c));
            let mut mapped = |xi: f64, eta: f64| {
                let p = a + (ab + bc * eta) * xi;
                f(p.x, p.y).times(double_area * xi)
            };
            rule.add(
                &mut |xs, ys, values| point_by_point(&mut mapped, xs, ys, values),
                &cell,
                stage,
                sums,
            );
        },
        |&(k, cell)| cell.quarters().map(|quarter| (k, quarter)),
    )
}

/// Writes the value of `f` at (`xs[i]`, `ys[j]`) to `values[i · ys.len() + j]`: a block of
/// [`Quadrature::integrate_columns`] for an integrand that shares nothing between its nodes.
fn point_by_point<T>(f: &mut impl FnMut(f64, f64) -> T, xs: &[f64], ys: &[f64], values: &mut [T]) {
    for (row, &x) in values.chunks_mut(ys.len()).zip(xs) {
        for (value, &y) in row.iter_mut().zip(ys) {
            *value = f(x, y);
        }
    }
}

/// The highest degree of a polynomial in y for which [`Quadrature::integrate_columns`] takes an exact rule across: that
/// of the Gauss–Legendre rule with [`BLOCK_NODES`] nodes.
pub const COLUMN_EXACT_DEGREE: usize = 2 * BLOCK_NODES - 1;

/// The tensor product of the nested rules in x with a rule in y, evaluated by blocks of columns
/// ([`Quadrature::integrate_columns`]).
///
/// Invariant: `across` holds the nodes of the rule in y, at most [`KRONROD_POINTS`]; `values` has room for a block of
/// that many rows. Established by [`TensorRule::nested`] and [`TensorRule::exact_across`].
struct TensorRule<T> {
    across: Vec<Node>,
    values: Vec<T>,
}

impl<T: Integrand> TensorRule<T> {
    /// The nested rules in both directions.
    fn nested() -> TensorRule<T> {
        TensorRule::new(NESTED_RULE.to_vec())
    }

    /// In y the Gauss–Legendre rule exact for polynomials of degree `degree`. Its nodes are those of nested rules that
    /// agree: each has its weight in all three, so that no error is estimated across, and all are evaluated at the
    /// first stage.
    ///
    /// # Preconditions
    /// `degree` ≤ [`COLUMN_EXACT_DEGREE`].
    fn exact_across(degree: usize) -> TensorRule<T> {
        assert!(
            degree <= COLUMN_EXACT_DEGREE,
            "an exact rule across is known up to the degree {COLUMN_EXACT_DEGREE}, asked for {degree}"
        );
        let (nodes, weights) = gauss_legendre(degree / 2 + 1);
        let node = |(x, weight): (f64, f64)| Node {
            x,
            kronrod: weight,
            gauss: weight,
            lower: weight,
            stage: Stage::Gauss,
        };
        TensorRule::new(nodes.into_iter().zip(weights).map(node).collect())
    }

    fn new(across: Vec<Node>) -> TensorRule<T> {
        let values = vec![T::ZERO; KRONROD_POINTS * across.len()];
        TensorRule { across, values }
    }

    /// Adds to `sums` the values at the nodes over `cell` that `stage` evaluates and no earlier stage did. With the
    /// nested rules in both directions these are, at the stage of the Gauss rule, the 49 nodes on which both coordinates
    /// are Gauss nodes, and at that of the Kronrod rule the 176 others: the new nodes of the columns of the Gauss rule,
    /// and the new columns.
    fn add(&mut self, block: &mut impl FnMut(&[f64], &[f64], &mut [T]), cell: &Box2, stage: Stage, sums: &mut Sums<T>) {
        let mut added = Sums::ZERO;
        match stage {
            Stage::Gauss => self.add_block(block, cell, Stage::Gauss, Some(Stage::Gauss), &mut added),
            Stage::Kronrod => {
                self.add_block(block, cell, Stage::Gauss, Some(Stage::Kronrod), &mut added);
                self.add_block(block, cell, Stage::Kronrod, None, &mut added);
            }
        }
        let half = (cell.max - cell.min) * 0.5;
        *sums = sums.plus_scaled(added, half.x * half.y);
    }

    /// Adds to `added` the weighted values at the nodes over `cell` in the columns of the stage `columns` and the rows of
    /// the stage `rows`, or all rows; nothing where the rule in y has no such row.
    fn add_block(
        &mut self,
        block: &mut impl FnMut(&[f64], &[f64], &mut [T]),
        cell: &Box2,
        columns: Stage,
        rows: Option<Stage>,
        added: &mut Sums<T>,
    ) {
        let (half, mid) = ((cell.max - cell.min) * 0.5, cell.center());
        let of_columns = |node: &&Node| node.stage == columns;
        let of_rows = |node: &&Node| rows.is_none_or(|stage| node.stage == stage);
        let (mut xs, mut ys) = ([0.0; KRONROD_POINTS], [0.0; KRONROD_POINTS]);
        let (mut n, mut m) = (0, 0);
        for node in NESTED_RULE.iter().filter(of_columns) {
            xs[n] = mid.x + half.x * node.x;
            n += 1;
        }
        for node in self.across.iter().filter(of_rows) {
            ys[m] = mid.y + half.y * node.x;
            m += 1;
        }
        if m == 0 {
            return;
        }
        let values = &mut self.values[..n * m];
        block(&xs[..n], &ys[..m], values);
        for (nx, row) in NESTED_RULE.iter().filter(of_columns).zip(values.chunks(m)) {
            for (ny, &value) in self.across.iter().filter(of_rows).zip(row) {
                added.add(
                    value,
                    (nx.lower * ny.lower, nx.gauss * ny.gauss, nx.kronrod * ny.kronrod),
                );
            }
        }
    }
}

/// A piece of an adaptive integration at its stage of the nested rules, with the sums of its nodes so far, the
/// integral and the estimate of its error at that stage, and the number in the order in which the pieces were made.
///
/// Ordered by the estimate, the larger first, then by the number, the earlier first: the order in which [`adapt`]
/// refines pieces, total also for equal estimates.
struct Estimate<P, T> {
    piece: P,
    stage: Stage,
    sums: Sums<T>,
    integral: T,
    error: f64,
    made: usize,
}

impl<P, T> PartialEq for Estimate<P, T> {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}

impl<P, T> Eq for Estimate<P, T> {}

impl<P, T> PartialOrd for Estimate<P, T> {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl<P, T> Ord for Estimate<P, T> {
    fn cmp(&self, other: &Self) -> Ordering {
        self.error
            .total_cmp(&other.error)
            .then_with(|| other.made.cmp(&self.made))
    }
}

/// The adaptive scheme of every integration of this module, over the pieces `first` (intervals, cells, cells of
/// triangles): `add` adds to the sums of a piece the values at the nodes of the nested rules that a stage evaluates and
/// no earlier one did. A new piece is evaluated at the stage of the Gauss rule. While the estimates of all pieces sum
/// to more than `target` allows for their integral, the piece with the largest estimate is refined: taken on by the
/// Kronrod rule if it is still at the Gauss rule, else replaced by its parts from `split`. The result is the sum of the
/// integrals of the final pieces in the order in which they were made, the same on every platform.
///
/// The target bounds the sum of the estimates, not each piece against a share of it: where the integrand is rough
/// only on a small part of the region (a kink along a line, a nearly singular corner) the pieces there are refined
/// until their estimates are small against the target, not against its share by their size, which would take pieces
/// in inverse proportion to the target instead of to its square root along a line.
///
/// # Errors
/// [`SolveError::NotConverged`] if more than `most` pieces per piece of `first` would be made by subdividing, or if an
/// error estimate is NaN.
///
/// # Cost
/// One `add` per piece and stage; a queue of the pieces. The sums of the estimates and of the integrals are kept as
/// pieces come and go, and summed anew before they end the subdivision, which keeps the decision free of the rounding
/// of the running subtractions.
fn adapt<P, T: Integrand, S: IntoIterator<Item = P>>(
    first: impl IntoIterator<Item = P>,
    target: QuadratureTarget,
    most: usize,
    mut add: impl FnMut(&P, Stage, &mut Sums<T>),
    split: impl Fn(&P) -> S,
) -> Result<T, SolveError> {
    let mut queue: BinaryHeap<Estimate<P, T>> = BinaryHeap::new();
    // The piece evaluated at `stage`, from the sums of its earlier stages.
    let mut evaluate = |piece: P, stage: Stage, mut sums: Sums<T>, made: usize| {
        add(&piece, stage, &mut sums);
        let (integral, error) = sums.result(stage);
        if error.is_nan() {
            Trace::count(Counter::NotConverged, 1);
            return Err(SolveError::NotConverged);
        }
        Ok(Estimate {
            piece,
            stage,
            sums,
            integral,
            error,
            made,
        })
    };
    // A new piece, at the first stage.
    let mut made = 0;
    let mut fresh = || {
        Trace::count(Counter::QuadratureIntervals, 1);
        made += 1;
        made
    };
    let sums = |queue: &BinaryHeap<Estimate<P, T>>| {
        queue.iter().fold((0.0, T::ZERO), |(error, integral), e| {
            (error + e.error, integral.plus(e.integral))
        })
    };
    for piece in first {
        queue.push(evaluate(piece, Stage::Gauss, Sums::ZERO, fresh())?);
    }
    let budget = most * queue.len();
    let (mut error, mut integral) = sums(&queue);
    let mut subdivided = 0;
    loop {
        if error <= target.bound(integral) {
            (error, integral) = sums(&queue);
            if error <= target.bound(integral) {
                break;
            }
        }
        let worst = queue
            .pop()
            .expect("estimates above a positive target come from a piece");
        error -= worst.error;
        integral = minus(integral, worst.integral);
        if worst.stage == Stage::Gauss {
            let e = evaluate(worst.piece, Stage::Kronrod, worst.sums, worst.made)?;
            error += e.error;
            integral = integral.plus(e.integral);
            queue.push(e);
            continue;
        }
        for part in split(&worst.piece) {
            if subdivided == budget {
                Trace::count(Counter::NotConverged, 1);
                return Err(SolveError::NotConverged);
            }
            subdivided += 1;
            let e = evaluate(part, Stage::Gauss, Sums::ZERO, fresh())?;
            error += e.error;
            integral = integral.plus(e.integral);
            queue.push(e);
        }
    }
    let mut pieces = queue.into_vec();
    pieces.sort_by_key(|e| e.made);
    Ok(pieces.iter().fold(T::ZERO, |sum, e| sum.plus(e.integral)))
}

/// The parts of the convex polygon `polygon` between the lines `coordinate(p) = k` for the ascending `lines`, in the
/// order of the lines, each convex and in the orientation of the polygon; a line that does not cross the interior cuts
/// nothing. E.g. a triangle cut into its parts in the strips between the knots of a spline.
fn cut_at(polygon: Vec<Vec2>, lines: &[f64], coordinate: impl Fn(Vec2) -> f64) -> Vec<Vec<Vec2>> {
    let mut parts = Vec::new();
    let mut rest = polygon;
    for &k in lines {
        let (lo, hi) = Range::hull(rest.iter().map(|&p| coordinate(p)))
            .expect("every part keeps a corner of the polygon, or a crossing")
            .ends();
        if k <= lo || k >= hi {
            continue;
        }
        let mut below = Vec::with_capacity(rest.len() + 1);
        let mut above = Vec::with_capacity(rest.len() + 1);
        for (i, &p) in rest.iter().enumerate() {
            let q = rest[(i + 1) % rest.len()];
            let (cp, cq) = (coordinate(p), coordinate(q));
            if cp <= k {
                below.push(p);
            }
            if cp >= k {
                above.push(p);
            }
            if (cp < k && cq > k) || (cp > k && cq < k) {
                let crossing = p + (q - p) * ((k - cp) / (cq - cp));
                below.push(crossing);
                above.push(crossing);
            }
        }
        parts.push(below);
        rest = above;
    }
    parts.push(rest);
    parts
}

/// Newton on a node of a Gauss–Legendre rule stops once a step is below this: the spacing of `f64` near 1.
const LEGENDRE_NEWTON_STEP: f64 = 1e-16;
/// Newton steps on a node of a Gauss–Legendre rule at most; it converges in a handful from the classical start.
const LEGENDRE_NEWTON_ROUNDS: usize = 100;

/// The nodes and weights of the Gauss–Legendre rule of `n` points on [−1, 1], ascending: exact for polynomials of degree
/// 2n − 1. The nodes are the roots of the Legendre polynomial of degree n, found by Newton from the classical start
/// cos(π (i + 3/4) / (n + 1/2)).
///
/// # Preconditions
/// n > 0.
///
/// # Cost
/// O(n²) per Newton step, a few steps per node, and two allocations.
///
/// # Examples
/// ```
/// use pm_numerics::gauss_legendre;
///
/// // Three points: ±√(3/5) and 0 with the weights 5/9, 8/9, 5/9; exact for x⁴.
/// let (x, w) = gauss_legendre(3);
/// assert!((x[2] - (0.6f64).sqrt()).abs() < 1e-15 && (w[1] - 8.0 / 9.0).abs() < 1e-15);
/// let integral: f64 = x.iter().zip(&w).map(|(x, w)| w * x.powi(4)).sum();
/// assert!((integral - 0.4).abs() < 1e-15);
/// ```
pub fn gauss_legendre(n: usize) -> (Vec<f64>, Vec<f64>) {
    assert!(n > 0, "a rule has a point");
    let mut x = vec![0.0; n];
    let mut w = vec![0.0; n];
    let m = n.div_ceil(2);
    for i in 0..m {
        let mut z = cos(std::f64::consts::PI * (i as f64 + 0.75) / (n as f64 + 0.5));
        let mut dp = 0.0;
        for _ in 0..LEGENDRE_NEWTON_ROUNDS {
            let (mut p1, mut p2) = (1.0, 0.0);
            for j in 0..n {
                let p3 = p2;
                p2 = p1;
                p1 = ((2 * j + 1) as f64 * z * p2 - j as f64 * p3) / (j + 1) as f64;
            }
            dp = n as f64 * (z * p1 - p2) / (z * z - 1.0);
            let z1 = z;
            z = z1 - p1 / dp;
            if (z - z1).abs() < LEGENDRE_NEWTON_STEP {
                break;
            }
        }
        x[i] = -z;
        x[n - 1 - i] = z;
        let wi = 2.0 / ((1.0 - z * z) * dp * dp);
        w[i] = wi;
        w[n - 1 - i] = wi;
    }
    (x, w)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_trace::{TraceLevel, monotonic_clock};

    use super::*;
    use crate::math::{exp, sin, sqrt};

    /// Number of nodes of the Gauss rule, the odd entries of [`KRONROD_NODES`] and their mirror images.
    const GAUSS_POINTS: usize = KRONROD_NODES.len() - 1;

    /// The result of `integrate` and the number of pieces (intervals or cells) its integrations made.
    fn cells_of<R>(integrate: impl FnOnce() -> R) -> (R, usize) {
        let (result, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, integrate);
        let pieces = record.expect("recorded").counters.get(Counter::QuadratureIntervals);
        (result, usize::try_from(pieces).expect("a count of pieces fits"))
    }

    /// The share of its size, and of 1 below it, by which an integral may differ between two ways of computing it and
    /// still be the same integral: the accuracy of a measurement, far above the rounding of either way and far below
    /// what a wrong integral differs by.
    const SAME_INTEGRAL: f64 = crate::MEASURE_ACCURACY;

    #[test]
    fn the_rule_is_exact_for_polynomials() {
        let x = Quadrature::integrate(|x| 3.0 * x * x + 2.0 * x + 1.0, 0.0, 2.0, 1e-12).expect("converges");
        assert!((x - 14.0).abs() <= 1e-13);
        let weights: f64 = NESTED_RULE.iter().map(|n| n.kronrod).sum();
        let gauss: f64 = NESTED_RULE.iter().map(|n| n.gauss).sum();
        assert!((weights - 2.0).abs() <= 1e-15 && (gauss - 2.0).abs() <= 1e-15);
    }

    /// The weight of a node in one of the nested rules.
    type Weight = fn(&Node) -> f64;

    #[test]
    fn the_nested_rules_hold_their_degrees_on_their_nodes() {
        // xⁿ over [−1, 1]: 2 / (n + 1) for even n, 0 for odd n.
        let exact = |n: usize| if n.is_multiple_of(2) { 2.0 / (n + 1) as f64 } else { 0.0 };
        let power = |x: f64, n: usize| (0..n).fold(1.0, |p, _| p * x);
        let rule = |n: usize, weight: Weight| NESTED_RULE.iter().map(|node| weight(node) * power(node.x, n)).sum();
        let degrees: [(Weight, usize); 3] = [(|n| n.lower, 5), (|n| n.gauss, 13), (|n| n.kronrod, 23)];
        for (weight, degree) in degrees {
            for n in 0..=degree {
                let got: f64 = rule(n, weight);
                assert!((got - exact(n)).abs() <= 1e-14, "x^{n} up to degree {degree}: {got}");
            }
            // The first degree beyond: the error of the Kronrod rule for x²⁴ is about 6e-9.
            let beyond: f64 = rule(degree + 1, weight);
            assert!(
                (beyond - exact(degree + 1)).abs() > 1e-9,
                "degree {degree} is the highest"
            );
        }
        // Each rule's nodes are evaluated no later than the stage that needs them: the lower rule and the Gauss rule
        // on the Gauss nodes alone, every weight of the lower rule positive.
        for node in &NESTED_RULE {
            if node.stage == Stage::Kronrod {
                assert!(node.gauss == 0.0 && node.lower == 0.0);
            }
            assert!(node.lower >= 0.0);
        }
        let count = |stage| NESTED_RULE.iter().filter(|n| n.stage == stage).count();
        assert_eq!(
            (count(Stage::Gauss), count(Stage::Kronrod)),
            (GAUSS_POINTS, KRONROD_POINTS - GAUSS_POINTS)
        );
        assert_eq!(
            NESTED_RULE.iter().filter(|n| n.lower > 0.0).count(),
            2 * LOWER_ENTRIES.len() - 1
        );
    }

    #[test]
    fn a_piece_nearly_polynomial_is_done_at_the_gauss_rule_and_a_rough_one_by_the_kronrod_rule() {
        // A polynomial of degree 5 is integrated exactly by the lower rule: the Gauss nodes alone, one stage.
        let mut evaluations = 0;
        let quintic = Quadrature::integrate(
            |x: f64| {
                evaluations += 1;
                x * x * x * x * x - 2.0 * x * x + 1.0
            },
            0.0,
            2.0,
            1e-12,
        )
        .expect("converges");
        assert!((quintic - (64.0 / 6.0 - 16.0 / 3.0 + 2.0)).abs() <= 1e-13);
        assert_eq!(evaluations, GAUSS_POINTS);
        // The special case against the general one: the Kronrod rule over the same interval, the same integral.
        let kronrod = Quadrature::kronrod(|x: f64| x * x * x * x * x - 2.0 * x * x + 1.0, 0.0, 2.0);
        assert!((quintic - kronrod).abs() <= 1e-13);
        // sin over [0, 1/2] to the rounding: beyond the lower rule, within the Kronrod rule, so both stages and one
        // interval, the same as the fixed Kronrod rule.
        evaluations = 0;
        let smooth = Quadrature::integrate(
            |x: f64| {
                evaluations += 1;
                sin(x)
            },
            0.0,
            0.5,
            1e-14,
        )
        .expect("converges");
        assert_eq!(evaluations, KRONROD_POINTS);
        assert!((smooth - Quadrature::kronrod(sin, 0.0, 0.5)).abs() <= 1e-16);
        // On a cell a plane's moment, of degree 4 and 3 in the coordinates of the square, takes the 49 Gauss nodes.
        let mut cells = 0;
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.5), Vec2::new(0.5, 1.5));
        let moment = Quadrature::integrate_triangle(
            |x: f64, y: f64| {
                cells += 1;
                x * x * x + x * y
            },
            a,
            b,
            c,
            1e-12,
        )
        .expect("converges");
        assert_eq!(cells, GAUSS_POINTS * GAUSS_POINTS);
        let kronrod =
            Quadrature::integrate_triangle(|x, y| [x * x * x + x * y, exp(x) * y], a, b, c, 1e-12).expect("converges");
        assert!((moment - kronrod[0]).abs() <= 1e-14);
    }

    #[test]
    fn the_fixed_rule_is_exact_up_to_its_degree_and_agrees_with_the_adaptive_one() {
        // x^22 over [−1, 2]: (2²³ + 1) / 23, the highest degree the rule integrates exactly.
        let power = |x: f64| (0..KRONROD_EXACT_DEGREE).fold(1.0, |p, _| p * x);
        let exact = (8_388_608.0 + 1.0) / 23.0;
        assert!((Quadrature::kronrod(power, -1.0, 2.0) - exact).abs() <= 1e-9 * exact);
        // A smooth integrand that is no polynomial: the fixed rule is the first estimate of the adaptive one.
        let adaptive = Quadrature::integrate(sin, 0.0, 0.5, 1e-14).expect("converges");
        assert!((Quadrature::kronrod(sin, 0.0, 0.5) - adaptive).abs() <= 1e-14);
        assert_eq!(Quadrature::kronrod(|x: f64| x, 1.0, 1.0), 0.0);
    }

    #[test]
    fn the_rule_of_the_fewest_points_integrates_a_polynomial_of_its_degree() {
        // xⁿ over [−1, 2]: (2ⁿ⁺¹ − (−1)ⁿ⁺¹) / (n + 1), for every degree up to the highest of two NURBS factors, over
        // one piece and over three.
        for n in 0..=21 {
            let power = |x: f64| (0..n).fold(1.0, |p, _| p * x);
            let end = |x: f64| (0..=n).fold(1.0, |p, _| p * x);
            let exact = (end(2.0) - end(-1.0)) / (n + 1) as f64;
            for bounds in [&[-1.0, 2.0][..], &[-1.0, -0.25, 0.5, 2.0]] {
                let rule = Quadrature::polynomial(power, bounds, n);
                assert!(
                    (rule - exact).abs() <= 1e-12 * exact.abs().max(1.0),
                    "degree {n} over {bounds:?}: {rule} for {exact}"
                );
            }
        }
        assert_eq!(Quadrature::polynomial(|x: f64| x, &[1.0, 1.0], 1), 0.0);
        assert_eq!(Quadrature::polynomial(|x: f64| x, &[1.0], 1), 0.0);
    }

    #[test]
    fn smooth_integrands_meet_the_target() {
        let s = Quadrature::integrate(sin, 0.0, PI, 1e-12).expect("converges");
        assert!((s - 2.0).abs() <= 1e-12);
        let e = Quadrature::integrate(exp, -1.0, 1.0, 1e-12).expect("converges");
        assert!((e - (exp(1.0) - exp(-1.0))).abs() <= 1e-12);
    }

    #[test]
    fn kinks_are_subdivided() {
        let s = Quadrature::integrate(|x: f64| x.abs(), -1.0, 2.0, 1e-10).expect("converges");
        assert!((s - 2.5).abs() <= 1e-10);
        let r = Quadrature::integrate(sqrt, 0.0, 1.0, 1e-9).expect("converges");
        assert!((r - 2.0 / 3.0).abs() <= 1e-9);
    }

    #[test]
    fn an_empty_interval_integrates_to_zero() {
        assert_eq!(Quadrature::integrate(|_| 1.0, 1.0, 1.0, 1e-9), Ok(0.0));
    }

    #[test]
    fn a_nan_component_does_not_converge() {
        let r = Quadrature::integrate(|x| [x, f64::NAN], 0.0, 1.0, 1e-9);
        assert_eq!(r, Err(SolveError::NotConverged));
        assert_eq!(
            Quadrature::integrate(|_| f64::NAN, 0.0, 1.0, 1e-9),
            Err(SolveError::NotConverged)
        );
    }

    #[test]
    fn a_singularity_does_not_converge() {
        let r = Quadrature::integrate(|x: f64| 1.0 / x, 0.0, 1.0, 1e-9);
        assert_eq!(r, Err(SolveError::NotConverged));
    }

    /// The value of `f` at every node of a block, and how many columns and nodes were asked for, added to `asked`.
    fn block_of<'a>(
        f: impl Fn(f64, f64) -> f64 + 'a,
        asked: &'a std::cell::Cell<(usize, usize)>,
    ) -> impl FnMut(usize, &[f64], &[f64], &mut [f64]) + 'a {
        move |_, xs, ys, values| {
            assert_eq!(values.len(), xs.len() * ys.len());
            asked.set((asked.get().0 + xs.len(), asked.get().1 + values.len()));
            for (row, &x) in values.chunks_mut(ys.len()).zip(xs) {
                row.iter_mut().zip(ys).for_each(|(value, &y)| *value = f(x, y));
            }
        }
    }

    #[test]
    fn columns_give_what_the_rectangles_give_one_by_one() {
        let asked = std::cell::Cell::new((0, 0));
        let cells = [
            Box2::new(Vec2::ZERO, Vec2::new(1.0, 2.0)),
            Box2::new(Vec2::new(1.0, -1.0), Vec2::new(1.5, 0.0)),
        ];
        let f = |x: f64, y: f64| exp(x) * sin(3.0 * y);
        let one_by_one: f64 = cells
            .iter()
            .map(|&cell| Quadrature::integrate_2d(f, cell, 1e-13).expect("converges"))
            .sum();
        let together = |degree| {
            asked.set((0, 0));
            Quadrature::integrate_columns(block_of(f, &asked), &cells, degree, 100, 1e-12).expect("converges")
        };
        assert!((together(None) - one_by_one).abs() < 1e-12);
        // No polynomial, but a rule across of enough nodes gives it too.
        assert!((together(Some(COLUMN_EXACT_DEGREE)) - one_by_one).abs() < 1e-12);
        assert_eq!(asked.get().1, asked.get().0 * KRONROD_POINTS);
        // Every rectangle has an integrand of its own.
        let numbered = |k: usize, _: &[f64], _: &[f64], values: &mut [f64]| values.fill(k as f64);
        let weighted = Quadrature::integrate_columns(numbered, &cells, Some(0), 1, 1e-12).expect("constant");
        assert!((weighted - 0.5).abs() < 1e-15);
        assert_eq!(Quadrature::integrate_columns(numbered, &[], None, 1, 1e-12), Ok(0.0));
    }

    #[test]
    fn a_polynomial_across_takes_the_fewest_nodes_per_column() {
        let asked = std::cell::Cell::new((0, 0));
        let square = [Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))];
        for (degree, nodes) in [(0, 1), (1, 1), (2, 2), (3, 2), (4, 3), (29, 15)] {
            // x y^d over the unit square: 1 / (2 (d + 1)).
            let f = |x: f64, y: f64| x * (0..degree).fold(1.0, |power, _| power * y);
            asked.set((0, 0));
            let integral = Quadrature::integrate_columns(block_of(f, &asked), &square, Some(degree), 1, 1e-14);
            assert!(
                (integral.expect("exact") - 0.5 / (degree + 1) as f64).abs() < 1e-15,
                "degree {degree}"
            );
            assert_eq!(asked.get(), (7, 7 * nodes), "degree {degree}");
        }
        // The nested rules take 7 nodes across, and a rough integrand along x halves the cells along x alone.
        asked.set((0, 0));
        Quadrature::integrate_columns(block_of(|x, y| x * y, &asked), &square, None, 1, 1e-14).expect("exact");
        assert_eq!(asked.get(), (7, 49));
        let kink = |x: f64, _: f64| (x - 0.3).abs();
        asked.set((0, 0));
        let integral = Quadrature::integrate_columns(block_of(kink, &asked), &square, Some(0), 100, 1e-9);
        assert!((integral.expect("converges") - 0.29).abs() <= 1e-9);
        assert_eq!(asked.get().0, asked.get().1);
    }

    #[test]
    fn columns_stop_at_the_most_cells_asked_for() {
        let asked = std::cell::Cell::new((0, 0));
        let square = [Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))];
        let kink = |x: f64, y: f64| (x + y - 0.7).abs();
        let given_up = Quadrature::integrate_columns(block_of(kink, &asked), &square, None, 8, 1e-12);
        assert_eq!(given_up, Err(SolveError::NotConverged));
        // The first cell and eight more, each of at most 15 × 15 nodes.
        assert!(asked.get().1 <= 9 * KRONROD_POINTS * KRONROD_POINTS);
        let nan = Quadrature::integrate_columns(block_of(|_, _| f64::NAN, &asked), &square, None, 8, 1e-12);
        assert_eq!(nan, Err(SolveError::NotConverged));
    }

    #[test]
    fn integrate_2d_over_a_rectangle() {
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 1.0));
        let r = Quadrature::integrate_2d(|x, y| x * y, region, 1e-12).expect("converges");
        assert!((r - 1.0).abs() <= 1e-13);
        let square = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0));
        let e = Quadrature::integrate_2d(|x, y| exp(x + y), square, 1e-12).expect("converges");
        let side = exp(1.0) - exp(-1.0);
        assert!((e - side * side).abs() <= 1e-12);
    }

    #[test]
    fn integrate_triangle_is_exact_for_low_degree() {
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let area = Quadrature::integrate_triangle(|_, _| 1.0, a, b, c, 1e-12).expect("converges");
        assert!((area - 0.5).abs() <= 1e-15);
        let moment = Quadrature::integrate_triangle(|x, y| x * x * y, a, b, c, 1e-12).expect("converges");
        assert!((moment - 1.0 / 60.0).abs() <= 1e-15);
    }

    #[test]
    fn a_clockwise_triangle_has_the_negated_integral() {
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.5), Vec2::new(0.5, 1.5));
        let f = |x: f64, y: f64| exp(x) * y + 1.0;
        let counterclockwise = Quadrature::integrate_triangle(f, a, b, c, 1e-12).expect("converges");
        let clockwise = Quadrature::integrate_triangle(f, a, c, b, 1e-12).expect("converges");
        assert!(counterclockwise > 0.0);
        assert!((clockwise + counterclockwise).abs() <= 1e-12);
    }

    #[test]
    fn the_triangles_of_a_quad_sum_to_its_integral_also_where_one_is_folded() {
        // The rectangle a, b, c, d split along a–c, and fanned from a over a point e outside it: (b, c, e) runs
        // clockwise and cancels the triangle (b, e, c) that the fan covers outside the rectangle.
        let (a, b, c, d) = (
            Vec2::new(0.0, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(2.0, 1.0),
            Vec2::new(0.0, 1.0),
        );
        let e = Vec2::new(3.0, 0.5);
        let f = |x: f64, y: f64| exp(x) * y + x * x;
        let integral = |p, q, r| Quadrature::integrate_triangle(f, p, q, r, 1e-13).expect("converges");
        let split = integral(a, b, c) + integral(a, c, d);
        let fanned = integral(a, b, e) + integral(a, e, c) + integral(a, c, d) + integral(b, c, e);
        let exact = Quadrature::integrate_2d(f, Box2::new(a, c), 1e-13).expect("converges");
        assert!((split - exact).abs() <= 1e-12);
        assert!((fanned - exact).abs() <= 1e-12);
    }

    #[test]
    fn integrate_triangle_subdivides_for_rough_integrands() {
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(0.0, 2.0));
        let r = Quadrature::integrate_triangle(|x, y| sin(5.0 * x) * y, a, b, c, 1e-7).expect("converges");
        let reference = Quadrature::integrate(
            |x| {
                let h = 2.0 - x;
                sin(5.0 * x) * h * h * 0.5
            },
            0.0,
            2.0,
            1e-13,
        )
        .expect("converges");
        assert!((r - reference).abs() <= 1e-7);
    }

    #[test]
    fn several_components_integrate_together_as_each_alone() {
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(0.0, 2.0));
        let f = |x: f64, y: f64| sin(5.0 * x) * y;
        let g = |x: f64, y: f64| exp(x) * y * y;
        let both = Quadrature::integrate_triangle(|x, y| [f(x, y), g(x, y)], a, b, c, 1e-6).expect("converges");
        for (k, alone) in [
            Quadrature::integrate_triangle(f, a, b, c, 1e-6),
            Quadrature::integrate_triangle(g, a, b, c, 1e-6),
        ]
        .into_iter()
        .enumerate()
        {
            assert!((both[k] - alone.expect("converges")).abs() <= 2e-6);
        }
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0));
        let r = Quadrature::integrate_2d(|x, y| [x * y, 1.0], region, 1e-12).expect("converges");
        assert!((r[0] - 1.0).abs() <= 1e-13 && (r[1] - 2.0).abs() <= 1e-13);
        let i = Quadrature::integrate(|x| [x, x * x], 0.0, 3.0, 1e-12).expect("converges");
        assert!((i[0] - 4.5).abs() <= 1e-13 && (i[1] - 9.0).abs() <= 1e-12);
    }

    #[test]
    fn the_worst_component_decides_the_subdivision() {
        assert_eq!([1.0, -3.0, 2.0].magnitude(), 3.0);
        assert_eq!((-2.5f64).magnitude(), 2.5);
        assert!([1.0, f64::NAN].magnitude().is_nan() && f64::NAN.magnitude().is_nan());
        assert_eq!([1.0, 2.0].plus([3.0, 4.0]).times(0.5), [2.0, 3.0]);
        assert_eq!(<[f64; 2]>::ZERO, [0.0, 0.0]);
    }

    /// |x − 1|³ + |y − 1/2|³: smooth but for the third derivative, which jumps on the lines x = 1 and y = 1/2.
    fn kinked(x: f64, y: f64) -> f64 {
        let (dx, dy) = ((x - 1.0).abs(), (y - 0.5).abs());
        dx * dx * dx + dy * dy * dy
    }

    #[test]
    fn a_triangle_in_cells_converges_where_its_integrand_has_kinks_on_the_lines() {
        // Over the triangle (0, 0), (2, 0), (0, 2): ∫ |x − 1|³ (2 − x) dx = 1/2 and ∫ |y − 1/2|³ (2 − y) dy = 131/320.
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(0.0, 2.0));
        let exact = 0.5 + 131.0 / 320.0;
        let target = 1e-13;
        let cells =
            Quadrature::integrate_triangle_in_cells(kinked, a, b, c, &[1.0], &[0.5], target).expect("converges");
        assert!((cells - exact).abs() <= target);
        assert_eq!(
            Quadrature::integrate_triangle(kinked, a, b, c, target),
            Err(SolveError::NotConverged),
            "across the kinks the rule does not reach the target"
        );
        let clockwise =
            Quadrature::integrate_triangle_in_cells(kinked, a, c, b, &[1.0], &[0.5], target).expect("converges");
        assert!((clockwise + exact).abs() <= target);
    }

    #[test]
    fn the_parts_of_a_triangle_in_cells_sum_to_the_triangle() {
        // A smooth integrand, cut by many lines in both directions, some through corners and some outside: the same
        // integral as the triangle in one piece, and the parts cover it exactly once.
        let (a, b, c) = (Vec2::new(0.2, 0.1), Vec2::new(2.3, 0.7), Vec2::new(0.9, 1.9));
        let f = |x: f64, y: f64| exp(x) * y + x * x;
        let xs = [-1.0, 0.2, 0.5, 0.9, 1.0, 1.7, 2.0, 3.0];
        let ys = [0.0, 0.4, 0.7, 1.0, 1.25, 1.9];
        let whole = Quadrature::integrate_triangle(f, a, b, c, 1e-12).expect("converges");
        let cells = Quadrature::integrate_triangle_in_cells(f, a, b, c, &xs, &ys, 1e-12).expect("converges");
        assert!((cells - whole).abs() <= 2e-12);
        let area = Quadrature::integrate_triangle_in_cells(|_, _| 1.0, a, b, c, &xs, &ys, 1e-12).expect("converges");
        assert!((area - 0.5 * Vec2::double_area(a, b, c)).abs() <= 1e-14);
    }

    #[test]
    fn a_triangle_without_lines_inside_is_integrated_in_one_piece() {
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.5), Vec2::new(0.5, 1.5));
        let f = |x: f64, y: f64| exp(x) * y + 1.0;
        // The special case against the general one: the same integral within the accuracy of a measurement.
        let whole = Quadrature::integrate_triangle(f, a, b, c, 1e-12).expect("converges");
        let same = |x: f64| (x - whole).abs() <= SAME_INTEGRAL * whole.abs().max(1.0);
        let outside = Quadrature::integrate_triangle_in_cells(f, a, b, c, &[-1.0, 0.0, 2.0], &[0.0, 1.5, 4.0], 1e-12)
            .expect("converges");
        assert!(same(outside), "{outside} against {whole}");
        let none = Quadrature::integrate_triangle_in_cells(f, a, b, c, &[], &[], 1e-12).expect("converges");
        assert!(same(none), "{none} against {whole}");
        let p = Vec2::new(1.0, 1.0);
        assert_eq!(
            Quadrature::integrate_triangle_in_cells(|_, _| 1.0, p, p, Vec2::new(2.0, 2.0), &[1.5], &[1.5], 1e-9),
            Ok(0.0)
        );
    }

    #[test]
    fn a_degenerate_triangle_integrates_to_zero() {
        let p = Vec2::new(1.0, 1.0);
        assert_eq!(
            Quadrature::integrate_triangle(|_, _| 1.0, p, p, Vec2::new(2.0, 2.0), 1e-9),
            Ok(0.0)
        );
    }
    #[test]
    fn a_kink_along_a_line_is_refined_where_it_runs() {
        // |x − 1/3| over the unit square: 1/18 + 4/18. The cells along the kink take the target together; a share of
        // it by their area would ask each for an error a million times below its size.
        let square = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let target = 1e-6;
        let (r, cells) = cells_of(|| Quadrature::integrate_2d(|x: f64, _| (x - 1.0 / 3.0).abs(), square, target));
        let r = r.expect("converges");
        assert!((r - 5.0 / 18.0).abs() <= target, "{r}");
        assert!(cells < QUADRATURE_MAX_INTERVALS);
    }

    #[test]
    fn a_relative_target_is_a_share_of_the_integral() {
        // 10⁶ · |x − 1/3| over the unit square: 10⁶ · 5/18. Absolute to 10⁻⁶ the kink needs too many cells; to a
        // millionth of the integral it does not.
        let square = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let f = |x: f64, _| 1e6 * (x - 1.0 / 3.0).abs();
        let exact = 1e6 * 5.0 / 18.0;
        assert_eq!(Quadrature::integrate_2d(f, square, 1e-6), Err(SolveError::NotConverged));
        let target = QuadratureTarget::relative_or_absolute(1e-6, 1e-6);
        let r = Quadrature::integrate_2d(f, square, target).expect("converges");
        assert!((r - exact).abs() <= 1e-6 * exact, "{r}");
    }

    #[test]
    fn a_number_is_an_absolute_target_and_a_share_keeps_the_relative_part() {
        assert_eq!(QuadratureTarget::from(1e-3), QuadratureTarget::absolute(1e-3));
        assert_eq!(
            QuadratureTarget::absolute(1e-3),
            QuadratureTarget::relative_or_absolute(0.0, 1e-3)
        );
        assert_eq!(
            QuadratureTarget::relative_or_absolute(1e-2, 2.0).share(0.25),
            QuadratureTarget::relative_or_absolute(1e-2, 0.5)
        );
        // The bound is the larger of the two.
        let target = QuadratureTarget::relative_or_absolute(1e-2, 2.0);
        assert_eq!(target.bound(100.0), 2.0);
        assert_eq!(target.bound([-1000.0, 3.0]), 10.0);
    }

    #[test]
    fn the_parts_of_a_triangle_have_a_budget_of_cells_each() {
        // A sawtooth of period 1/5, |frac(5x) − 1/2|, over the triangle (0, 0), (2, 0), (0, 2), cut at lines between
        // its kinks: every one of the eleven parts holds a kink, and they take more cells together than one
        // integration may for one piece. Symmetric in each period, the sawtooth (mean 1/4) times the height 2 − x
        // integrates to 1/4 · ∫ (2 − x) dx = 1/2.
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(0.0, 2.0));
        let periods = 5.0;
        let xs: Vec<f64> = (0..10).map(|j| (j as f64 + 0.25) / periods).collect();
        let target = 1e-6;
        let (r, cells) = cells_of(|| {
            Quadrature::integrate_triangle_in_cells(
                |x: f64, _| {
                    let t = x * periods;
                    (t - t.floor() - 0.5).abs()
                },
                a,
                b,
                c,
                &xs,
                &[],
                target,
            )
        });
        let r = r.expect("converges");
        assert!((r - 0.5).abs() <= target, "{r}");
        assert!(cells > QUADRATURE_MAX_INTERVALS);
    }

    #[test]
    fn a_nan_estimate_fails_at_once() {
        let mut evaluations = 0;
        let r = Quadrature::integrate(
            |_| {
                evaluations += 1;
                f64::NAN
            },
            0.0,
            1.0,
            1e-9,
        );
        assert_eq!(r, Err(SolveError::NotConverged));
        assert_eq!(evaluations, GAUSS_POINTS);
    }
}
