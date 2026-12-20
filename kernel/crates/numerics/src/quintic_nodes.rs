//! Enclosures of a smooth function over an interval from its values at fixed places ([`QuinticNodes`]). A polynomial
//! of degree five cannot rise far between twelve nodes of Chebyshev, and what a function has beyond such a polynomial
//! is bounded by its sixth derivative. Only the sixth derivative has to be enclosed over the whole interval, and its
//! overestimation counts by a share of 1/23,040 of the sixth power of the half width.

use crate::{Range, UpperBound};

/// The largest degree of the polynomials the nodes hold down: that of the pieces of a fit that takes the value and the
/// first two derivatives at both ends.
const DEGREE: usize = 5;

/// The first derivative that vanishes on those polynomials.
const REMAINDER_ORDER: usize = DEGREE + 1;

/// The share of |f⁽⁶⁾| · h⁶ by which a function differs at most from its interpolant at the six nodes of Chebyshev over
/// an interval of the half width h: 2⁵ · 6! in the denominator, the largest value of the monic polynomial of Chebyshev
/// of degree six, 2⁻⁵, over the factorial of the remainder. Follows from the degree.
const REMAINDER_DIVISOR: f64 = 23040.0;

/// How far a polynomial of degree five over an interval rises at most above its largest magnitude at the nodes:
/// 1 / cos(5π / 24) = 1.260472…, rounded up. After Ehlich and Zeller (1964): in the angle t of x = cos t it is a
/// trigonometric polynomial of degree n = 5, which stays above max · cos(n d) at the distance d ≤ π / (2n) from the
/// place of its maximum, and no angle lies farther than π / 24 from that of a node. The last digit rounded up leaves
/// room for nodes off their angle by 10⁻⁶ of a turn, far more than the rounding of a place of an interval that has a
/// middle.
const RISE: f64 = 1.2605;

/// Twelve fixed places of an interval, the nodes of Chebyshev cos((2k + 1) π / 24) in decreasing order, and the bounds
/// that values there give for the whole interval.
///
/// # Examples
/// ```
/// use pm_numerics::{QuinticNodes, Range};
///
/// // eˣ over [0, 0.5]: its sixth derivative lies in [1, 2].
/// let part = Range::new(0.0, 0.5);
/// let values = QuinticNodes::over(part).map(|x| Range::point(pm_numerics::exp(x)));
/// let range = QuinticNodes::enclosed(values, Range::new(1.0, 2.0), part);
/// assert!(range.lo() <= 1.0 && range.hi() >= 1.6488);
/// assert!(range.lo() >= 0.9 && range.hi() <= 1.75);
/// ```
pub struct QuinticNodes;

impl QuinticNodes {
    /// The number of nodes. Twelve leave a rise of 26 % between them; ten would leave 41 %, sixteen 13 %.
    pub const COUNT: usize = 12;

    /// The places over [−1, 1], symmetric about 0.
    const UNIT: [f64; Self::COUNT] = [
        0.9914448613738104,
        0.9238795325112867,
        0.7933533402912352,
        0.6087614290087207,
        0.38268343236508984,
        0.1305261922200517,
        -0.1305261922200517,
        -0.38268343236508984,
        -0.6087614290087207,
        -0.7933533402912352,
        -0.9238795325112867,
        -0.9914448613738104,
    ];

    /// The nodes of `part`, inside it.
    ///
    /// # Preconditions
    /// `part` is finite and has a middle distinct from its ends ([`Range::resolved_middle`]).
    ///
    /// # Cost
    /// A product and a sum per node.
    pub fn over(part: Range) -> [f64; Self::COUNT] {
        let middle = part.middle();
        let half = (part.hi() - part.lo()) / 2.0;
        Self::UNIT.map(|x| middle + half * x)
    }

    /// How far a function over `part` differs at most from some polynomial of degree five, for a bound `sixth` of the
    /// magnitude of its sixth derivative there.
    ///
    /// # Preconditions
    /// As for [`Self::over`]; the function has a continuous fifth derivative whose rate `sixth` bounds. For the
    /// components of a vector `sixth` bounds the length of the derivative and the result that of the difference.
    ///
    /// # Cost
    /// Six products.
    pub fn remainder(sixth: UpperBound, part: Range) -> UpperBound {
        let half = part.reach_from(part.middle());
        (sixth * half.power(REMAINDER_ORDER)).over(crate::LowerBound::new(REMAINDER_DIVISOR))
    }

    /// An upper bound of a magnitude over the whole interval from the `largest` one at the nodes and the
    /// [`Self::remainder`] ρ: the polynomial is at most `largest` + ρ at the nodes, [`RISE`] times that between them,
    /// and the function within ρ of it. Holds for the length of a vector, whose component along any direction is such a
    /// function.
    ///
    /// # Cost
    /// O(1).
    pub fn bound(largest: UpperBound, remainder: UpperBound) -> UpperBound {
        (largest + remainder).scaled(RISE) + remainder
    }

    /// A range that holds the function over `part` from ranges of its `values` at the nodes, in the order of
    /// [`Self::over`], and the range `sixth` of its sixth derivative: about the middle of the values by the bound of
    /// the distance from it.
    ///
    /// # Preconditions
    /// As for [`Self::over`]. The values are finite; every number where one is not.
    ///
    /// # Cost
    /// O(1), a comparison per node.
    pub fn enclosed(values: [Range; Self::COUNT], sixth: Range, part: Range) -> Range {
        let hull = values[1..].iter().fold(values[0], |a, &b| a.union(b));
        if !(hull.lo().is_finite() && hull.hi().is_finite()) {
            return Range::ALL;
        }
        let middle = hull.middle();
        let remainder = Self::remainder(UpperBound::new(sixth.largest_magnitude()), part);
        Range::around(middle, Self::bound(hull.reach_from(middle), remainder).value())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{cos, sin};

    /// Places over [a, b], both ends among them.
    fn dense(part: Range) -> impl Iterator<Item = f64> {
        const PARTS: usize = 2000;
        (0..=PARTS).map(move |i| part.lo() + (part.hi() - part.lo()) * i as f64 / PARTS as f64)
    }

    #[test]
    fn the_nodes_are_those_of_chebyshev_and_the_constants_follow_from_the_degree() {
        for (k, x) in QuinticNodes::UNIT.into_iter().enumerate() {
            let angle = (2 * k + 1) as f64 * std::f64::consts::PI / (2 * QuinticNodes::COUNT) as f64;
            assert!((cos(angle) - x).abs() < 1e-15, "{k}");
        }
        let rise = 1.0 / cos(DEGREE as f64 * std::f64::consts::PI / (2 * QuinticNodes::COUNT) as f64);
        assert!(RISE > rise && RISE < rise + 1e-4);
        let factorial: f64 = (1..=REMAINDER_ORDER).map(|k| k as f64).product();
        assert_eq!(REMAINDER_DIVISOR, factorial * (1u32 << DEGREE) as f64);
    }

    /// The polynomials that rise most between the nodes: combinations of those of Chebyshev with varied signs.
    #[test]
    fn no_quintic_rises_above_the_bound_between_the_nodes() {
        let part = Range::new(2.0, 3.5);
        let mut worst: f64 = 0.0;
        for mask in 0..1u32 << (2 * (DEGREE + 1)) {
            let weight = |i: usize| f64::from((mask >> (2 * i)) & 3) - 1.5;
            let value = |x: f64| {
                let x = (x - 2.75) / 0.75;
                let (mut a, mut b, mut sum) = (1.0, x, 0.0);
                for i in 0..=DEGREE {
                    sum += weight(i) * a;
                    (a, b) = (b, 2.0 * x * b - a);
                }
                sum
            };
            let largest = QuinticNodes::over(part)
                .map(|x| value(x).abs())
                .into_iter()
                .fold(0.0, f64::max);
            let bound = QuinticNodes::bound(UpperBound::new(largest), UpperBound::ZERO).value();
            for i in 0..=40 {
                let x = 2.0 + 1.5 * f64::from(i) / 40.0;
                assert!(value(x).abs() <= bound * (1.0 + 1e-12), "{mask} at {x}");
                worst = worst.max(value(x).abs() / bound);
            }
        }
        // The bound is met closely by some of them, so no smaller factor would do by much.
        assert!(worst > 0.8, "{worst}");
    }

    #[test]
    fn the_enclosure_holds_a_function_that_is_no_polynomial() {
        for (a, b) in [(0.0, 0.5), (0.3, 2.1), (-4.0, -1.0), (100.0, 100.01)] {
            let part = Range::new(a, b);
            let values = QuinticNodes::over(part).map(|x| Range::point(sin(x)));
            // The sixth derivative of the sine is minus the sine.
            let range = QuinticNodes::enclosed(values, Range::new(-1.0, 1.0), part);
            let held = dense(part)
                .map(sin)
                .fold(Range::point(sin(a)), |r, y| r.union(Range::point(y)));
            assert!(range.lo() <= held.lo() && held.hi() <= range.hi());
            assert!(range.hi() - range.lo() <= 1.4 * (held.hi() - held.lo()) + 0.01);
        }
    }

    /// x⁶ leaves the nodes unable to see 2⁻⁵ of its leading term: without the remainder the bound would fail.
    #[test]
    fn the_remainder_covers_what_the_nodes_do_not_see() {
        // The monic polynomial of Chebyshev of degree twelve vanishes at every node; its sixth derivative does not.
        let part = Range::new(-1.0, 1.0);
        let value = |x: f64| cos(12.0 * crate::acos(x));
        let largest = QuinticNodes::over(part)
            .map(|x| value(x).abs())
            .into_iter()
            .fold(0.0, f64::max);
        assert!(largest < 1e-12);
        // T₁₂⁽⁶⁾(1) = Π (144 − k²) / (2k + 1) for k < 6 bounds the sixth derivative over the interval.
        let sixth: f64 = (0..6)
            .map(|k| (144.0 - f64::from(k * k)) / f64::from(2 * k + 1))
            .product();
        let remainder = QuinticNodes::remainder(UpperBound::new(sixth), part);
        assert!(QuinticNodes::bound(UpperBound::new(largest), remainder).value() >= 1.0);
    }

    #[test]
    fn an_unbounded_value_or_derivative_encloses_nothing() {
        let part = Range::new(0.0, 1.0);
        let zero = [Range::point(0.0); QuinticNodes::COUNT];
        let open = QuinticNodes::enclosed(zero, Range::ALL, part);
        assert!(open.lo().is_infinite() && open.hi().is_infinite());
        let mut values = zero;
        values[3] = Range::ALL;
        assert_eq!(QuinticNodes::enclosed(values, Range::point(0.0), part), Range::ALL);
    }
}
