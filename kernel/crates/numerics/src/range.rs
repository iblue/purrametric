//! Closed ranges of numbers: of the parameters of a curve, an edge or a span, and of a coordinate in the box of an
//! analytic type. The one place of the ends of such a range, their order and the arithmetic on them (an infinite end
//! included; interval arithmetic rounded outward, so that a range computed from ranges holds the exact result of the
//! operation on them, see [`crate::bound`]), of the rule where a parameter lies against a range: before it, within it (its ends included, with the
//! parameter resolution), or beyond it, and of the pieces a range falls into between stops on it.

use std::cmp::Ordering;

use crate::accuracy::{compare_parameters, same_parameter};
use crate::bound::{
    UpperBound, hull_of_scaled, products_outward, quotient_down, quotient_outward, quotient_up, root_down, root_up,
    sums_outward, sums_up, within_ulps,
};
use crate::compare::{Comparison, compare_exact, larger_exact, smaller_exact};
use crate::vector::Vec3;

/// How two ranges of one parameter meet: the answer of [`Range::meet`].
///
/// # Cost
/// 24 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Meeting {
    /// They overlap by more than the parameter resolution, over this range.
    Overlap(Range),
    /// They meet within the parameter resolution, in this range around the point between their inner ends: those ends
    /// may lie a rounding past each other, the range has them in order. Whether that counts as a meeting is for the
    /// caller to say; a touch of a rim is a point, a sliver of an overlap no range.
    Touch(Range),
    /// They lie apart by more than the parameter resolution.
    Apart,
}

/// Where a parameter lies against a [`Range`].
///
/// # Cost
/// One byte, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Placement {
    /// Before the start of the range by more than the parameter resolution.
    Before,
    /// In the range, its ends included within the parameter resolution: the measurement does not put it outside.
    Within,
    /// Beyond the end of the range by more than the parameter resolution.
    Beyond,
}

/// The pieces between consecutive `stops`, each a parameter with what stands there, as the stops at both ends of the
/// piece; with a `period` also the piece from the last stop to the first one a period on, which closes the round of a
/// closed curve. An open range gets its pieces before the first and after the last stop by stops at its ends.
///
/// # Preconditions
/// The parameters ascend; `period`, if given, is positive.
///
/// # Cost
/// O(stops), one allocation.
pub fn consecutive_stops<T: Copy>(stops: &[(f64, T)], period: Option<f64>) -> Vec<[(f64, T); 2]> {
    let around = period
        .zip(stops.first().zip(stops.last()))
        .map(|(period, (&(t, first), &last))| [last, (t + period, first)]);
    stops.windows(2).map(|w| [w[0], w[1]]).chain(around).collect()
}

/// A closed range [lo, hi] of numbers, e.g. of the parameters of an edge on its curve or of one coordinate of a box.
///
/// # Invariants
/// lo ≤ hi, neither is NaN (an end may be infinite, the open end of an unbounded range); established by [`Range::new`]
/// and kept by every other way to a range, so a range is never empty.
///
/// # Cost
/// 16 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Range {
    lo: f64,
    hi: f64,
}

impl Range {
    /// The range of every number.
    pub const ALL: Range = Range {
        lo: f64::NEG_INFINITY,
        hi: f64::INFINITY,
    };

    /// The range [lo, hi].
    ///
    /// # Preconditions
    /// `lo` and `hi` are not NaN; lo ≤ hi.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn new(lo: f64, hi: f64) -> Range {
        // One comparison for both preconditions: it does not hold for NaN either.
        if lo <= hi {
            return Range { lo, hi };
        }
        no_range(lo, hi)
    }

    /// The range [lo, hi], or nothing where the ends lie past each other (lo > hi): for two ends that may turn out to be
    /// no range, e.g. what is left of a request between two cuts. A tie is a range of one point.
    ///
    /// # Preconditions
    /// `lo` and `hi` are not NaN.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn checked(lo: f64, hi: f64) -> Option<Range> {
        match compare_exact(
            lo,
            hi,
            "two ends as taken: past each other they hold nothing, and a tie is a point",
        ) {
            Ordering::Less | Ordering::Equal => Some(Range { lo, hi }),
            Ordering::Greater => None,
        }
    }

    /// The range containing exactly `value`.
    ///
    /// # Preconditions
    /// `value` is not NaN.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn point(value: f64) -> Range {
        Range::new(value, value)
    }

    /// Whether this is the range of every number, [`Range::ALL`]: open at both ends. E.g. how far a motion is defined
    /// along its path, asked before a period of the path is used.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    ///
    /// assert!(Range::ALL.is_all());
    /// assert!(!Range::new(0.0, f64::INFINITY).is_all());
    /// ```
    #[inline]
    pub fn is_all(self) -> bool {
        self == Range::ALL
    }

    /// The range between `a` and `b`, given in either order.
    ///
    /// # Preconditions
    /// `a` and `b` are not NaN.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn spanning(a: f64, b: f64) -> Range {
        match compare_exact(a, b, "ends of a range in either order, ordered; a tie changes nothing") {
            Ordering::Less | Ordering::Equal => Range { lo: a, hi: b },
            Ordering::Greater => Range { lo: b, hi: a },
        }
    }

    /// The numbers within `radius` of `middle`, rounded outward: [middle − radius, middle + radius] with the lower end
    /// rounded down and the upper up. E.g. a number known as a midpoint and a radius, as a range.
    ///
    /// # Preconditions
    /// `radius` ≥ 0; neither is NaN.
    ///
    /// # Cost
    /// O(1), two sums.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    ///
    /// let r = Range::around(0.1, 0.2);
    /// assert!(r.lo() <= 0.1 - 0.2 && 0.1 + 0.2 <= r.hi());
    /// assert_eq!(Range::around(1.5, 0.0), Range::point(1.5));
    /// ```
    #[inline]
    pub fn around(middle: f64, radius: f64) -> Range {
        assert!(radius >= 0.0, "a radius is not negative, got {radius}");
        let (lo, hi) = sums_outward([middle, middle], [-radius, radius]);
        Range::new(lo, hi)
    }

    /// The smallest range containing `values`, nothing without a value.
    ///
    /// # Preconditions
    /// No value is NaN.
    ///
    /// # Cost
    /// O(n), two comparisons per value.
    #[inline]
    pub fn hull(values: impl IntoIterator<Item = f64>) -> Option<Range> {
        values
            .into_iter()
            .map(Range::point)
            .reduce(|hull, point| hull.union(point))
    }

    /// The coordinates of the vector `v` as ranges of one point each: the box of `v`, for arithmetic on ranges with it.
    ///
    /// # Preconditions
    /// No coordinate is NaN.
    #[inline]
    pub fn coordinates_of(v: Vec3) -> [Range; 3] {
        [Range::point(v.x), Range::point(v.y), Range::point(v.z)]
    }

    /// Ranges of the coordinates of a derivative f⁽ᵏ⁾ of a vector function over a range of its parameter, in the
    /// centred form: its value `value` at a point of the range within `next`, a bound of |f⁽ᵏ⁺¹⁾| over the range, times
    /// `reach`, how far the range reaches from that point (the mean value theorem), met with the range symmetric about
    /// 0 from `own`, a bound of |f⁽ᵏ⁾| over the range. Symmetric about 0 from `own` alone where the value is missing
    /// (no closed form at the point) or the spread is not finite (no bound of the next order); the whole line where
    /// `own` is not finite either. The one place of this form, for the derivatives of the curves and of the curves
    /// composed into the surfaces built on them (the sections of a loft, the guides of a guided loft, the spine of a
    /// sweep in its angular velocity), where each type has its own bounds of the orders.
    ///
    /// # Parameters
    /// - `value`: f⁽ᵏ⁾ at the point, taken as exact: the error of its evaluation, some units in the last place, is the
    ///   caller's to state.
    /// - `own`: a bound of |f⁽ᵏ⁾| over the range.
    /// - `next`: a bound of |f⁽ᵏ⁺¹⁾| over the range.
    /// - `reach`: an upper bound of the distance of every parameter of the range from the point
    ///   ([`Range::reach_from`]).
    ///
    /// # Returns
    /// The three ranges, each rounded outward.
    ///
    /// # Preconditions
    /// `value`, where given, is finite (asserted).
    ///
    /// # Cost
    /// O(1): a product and six sums rounded outward, three meets.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Range, UpperBound, Vec3};
    ///
    /// let (own, next, reach) = (UpperBound::new(1.1), UpperBound::new(2.0), UpperBound::new(0.1));
    /// // The value 1 in x with |f⁽ᵏ⁺¹⁾| ≤ 2 over a range 0.1 about the point: x within 1 ± 0.2, cut at |f⁽ᵏ⁾| ≤ 1.1.
    /// let r = Range::centred_coordinates(Some(Vec3::X), own, next, reach);
    /// assert!(r[0].lo() <= 0.8 && 0.8 - 1e-12 <= r[0].lo() && r[0].hi() == 1.1);
    /// assert!(r[1].lo() <= -0.2 && r[1].hi() >= 0.2 && r[1].hi() <= 0.2 + 1e-12);
    /// // Without a bound of the next order: symmetric from its own bound.
    /// let unbounded = UpperBound::new(f64::INFINITY);
    /// assert_eq!(Range::centred_coordinates(Some(Vec3::X), own, unbounded, reach), [Range::new(-1.1, 1.1); 3]);
    /// ```
    pub fn centred_coordinates(
        value: Option<Vec3>,
        own: UpperBound,
        next: UpperBound,
        reach: UpperBound,
    ) -> [Range; 3] {
        if let Some(value) = value {
            assert!(
                value.is_finite(),
                "the value of a derivative at a point is finite, got {value:?}"
            );
        }
        Self::centred_enclosure(value.map(Self::coordinates_of), own, next, reach)
    }

    /// Encloses a vector derivative over an interval as in [`Range::centred_coordinates`],
    /// allowing a box for the value at the centre, e.g. after a chain rule calculation.
    /// Without a value or a finite spread only the derivative's own bound applies.
    ///
    /// # Parameters
    /// - `value` encloses the coordinates at the centre, if known.
    /// - `own` bounds the length of the vector.
    /// - `next` bounds the length of its parameter derivative.
    /// - `reach` bounds the parameter distance from the centre.
    ///
    /// # Returns
    /// A coordinate box enclosing the vector throughout the interval.
    ///
    /// # Preconditions
    /// The box, if supplied, contains the derivative at the centre. The magnitudes
    /// of that derivative and the next are bounded by `own` and `next` within `reach`.
    ///
    /// # Cost
    /// Constant work and storage, three interval sums and intersections.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Range, UpperBound};
    ///
    /// let centre = [1.0, 0.0, 0.0].map(Range::point);
    /// let [own, next, reach] = [2.0, 1.0, 0.25].map(UpperBound::new);
    /// let [x, y, _] = Range::centred_enclosure(Some(centre), own, next, reach);
    /// // Over a quarter unit of travel each component changes by at most a quarter.
    /// assert!(x.lo() > 0.0 && x.lo() <= 0.75 && x.hi() >= 1.25);
    /// assert!(y.lo() <= -0.25 && y.hi() >= 0.25 && y.hi() < 1.0);
    /// ```
    pub fn centred_enclosure(
        value: Option<[Range; 3]>,
        own: UpperBound,
        next: UpperBound,
        reach: UpperBound,
    ) -> [Range; 3] {
        let symmetric = Range::new(-own.value(), own.value());
        let spread = next * reach;
        match value {
            Some(value) if spread.is_finite() => value.map(|component| {
                let centred = component.plus(Range::new(-spread.value(), spread.value()));
                centred.meet_exact(symmetric).unwrap_or(centred)
            }),
            _ => [symmetric; 3],
        }
    }

    /// A range that holds Σₖ dₖ · xᵏ / k! for every x in [−1, 1] and every choice of the dₖ in `derivatives` (place k
    /// the k-th derivative at 0, up to the third): the hull of the Bernstein coefficients of the cubic over [−1, 1],
    /// each a combination of the coefficients of the powers with the Bernstein coefficients of 1, x, x² and x³ there,
    /// (1, 1, 1, 1), (−1, −⅓, ⅓, 1), (1, −⅓, −⅓, 1) and (−1, 1, −1, 1), rounded outward. Exact at both ends of the
    /// interval, and within the curvature of the polynomial over it elsewhere.
    ///
    /// For the range of a Taylor polynomial over the reach it is used on, e.g. of a function along a piece of a curve
    /// about its middle, whose remainder the caller adds.
    ///
    /// # Cost
    /// Some thirty operations on ranges.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    ///
    /// // 1 + x²: value 1, slope 0, second derivative 2. Over [−1, 1] it lies in [1, 2].
    /// let range = Range::of_cubic_over_unit([1.0, 0.0, 2.0, 0.0].map(Range::point));
    /// assert!(range.lo() <= 1.0 && range.hi() >= 2.0 && range.lo() >= 1.0 / 3.0 && range.hi() <= 2.0 + 1e-12);
    /// ```
    pub fn of_cubic_over_unit(derivatives: [Range; 4]) -> Range {
        let [c0, c1, c2, c3] = [
            derivatives[0],
            derivatives[1],
            derivatives[2].scaled(0.5),
            derivatives[3].over(Range::point(6.0)),
        ];
        let third = |r: Range| r.over(Range::point(3.0));
        let ends = c0.plus(c2);
        let odd = c1.plus(c3);
        let inner = c0.minus(third(c2));
        let inner_odd = third(c1).minus(c3);
        ends.minus(odd)
            .union(inner.minus(inner_odd))
            .union(inner.plus(inner_odd))
            .union(ends.plus(odd))
    }

    /// The ranges that hold sin t and cos t of the number `t` as it stands: the computed values ([`crate::sin_cos`])
    /// widened by their error bound ([`crate::SIN_COS_ERROR_ULPS`]), cut to [−1, 1]. E.g. the value of c + p cos t +
    /// q sin t at an end of a range of t, by interval arithmetic.
    ///
    /// # Preconditions
    /// `t` is finite.
    ///
    /// # Cost
    /// One sine and cosine and some twenty steps.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    ///
    /// let (sine, cosine) = Range::sine_cosine(std::f64::consts::FRAC_PI_6);
    /// assert!(sine.lo() <= 0.5 && 0.5 <= sine.hi());
    /// assert!(cosine.hi() <= 1.0);
    /// ```
    pub fn sine_cosine(t: f64) -> (Range, Range) {
        assert!(t.is_finite(), "a sine of a finite angle, got {t}");
        let (s, c) = crate::math::sin_cos(t);
        Range::of_sine_cosine(s, c)
    }

    /// The ranges that hold the exact sine and cosine of an angle whose sine and cosine [`crate::sin_cos`] computed as
    /// `sine` and `cosine`: each widened by the error bound ([`crate::SIN_COS_ERROR_ULPS`]), cut to [−1, 1]. For a
    /// caller that needs the computed values as well, e.g. a value at an end of a range that is the one an
    /// evaluation there gives, and its enclosure.
    ///
    /// # Preconditions
    /// `sine` and `cosine` are the values of [`crate::sin_cos`] of one finite angle.
    ///
    /// # Cost
    /// Some twenty steps.
    pub fn of_sine_cosine(sine: f64, cosine: f64) -> (Range, Range) {
        let held = |value: f64| {
            let (lo, hi) = within_ulps(value, crate::math::SIN_COS_ERROR_ULPS);
            Range::new(lo.max(-1.0), hi.min(1.0))
        };
        (held(sine), held(cosine))
    }

    /// The start of the range.
    #[inline]
    pub fn lo(self) -> f64 {
        self.lo
    }

    /// The end of the range.
    #[inline]
    pub fn hi(self) -> f64 {
        self.hi
    }

    /// The ends (lo, hi), for what takes them apart.
    #[inline]
    pub fn ends(self) -> (f64, f64) {
        (self.lo, self.hi)
    }

    /// Replace measured intervals of one parameter by their connected
    /// components in increasing order. An isolated point is a component.
    /// A gap within parameter resolution counts as a touch.
    ///
    /// # Preconditions
    /// All intervals use the same coordinate, unrolled across any seam.
    ///
    /// # Cost
    /// O(n log n) for the in-place sort and O(n) for the union. No
    /// additional allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    /// let mut spans = vec![Range::new(1.0, 3.0), Range::point(5.0), Range::new(0.0, 1.0)];
    /// Range::coalesce_parameters(&mut spans);
    /// assert_eq!(spans, [Range::new(0.0, 3.0), Range::point(5.0)]);
    /// ```
    pub fn coalesce_parameters(spans: &mut Vec<Range>) {
        spans.sort_unstable_by_key(|r| crate::total_order_key(r.lo));
        spans.dedup_by(|next, current| match current.meet(*next) {
            Meeting::Apart => false,
            Meeting::Touch(_) | Meeting::Overlap(_) => {
                *current = current.union(*next);
                true
            }
        });
    }

    /// The smallest range containing both.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn union(self, other: Range) -> Range {
        Range {
            lo: smaller_exact(
                self.lo,
                other.lo,
                "lower bounds of two ranges, the lower of which bounds the union; a tie changes nothing",
            ),
            hi: larger_exact(
                self.hi,
                other.hi,
                "upper bounds of two ranges, the higher of which bounds the union; a tie changes nothing",
            ),
        }
    }

    /// The distance of `value` from the range: how far it lies before lo or beyond hi, 0 within it (its ends
    /// included), as [`crate::Box3::distance_to`] measures a point against a box. A lower bound of |value − s| for every
    /// s in the range.
    ///
    /// # Preconditions
    /// `value` is not NaN.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn distance_to(self, value: f64) -> f64 {
        larger_exact(
            larger_exact(
                self.lo - value,
                value - self.hi,
                "the excess of a value over both ends of a range, the larger of which is its distance; a tie changes \
                 nothing",
            ),
            0.0,
            "a distance is not negative: within the range it is 0; a tie changes nothing",
        )
    }

    /// The Minkowski sum, {a + b}, rounded outward: each end one step beyond its rounded sum ([`crate::bound`]), so
    /// that it holds the exact sum of every pair of numbers of the two ranges.
    ///
    /// # Preconditions
    /// No infinite ends of opposite sign meet: ∞ + (−∞) has no value.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn plus(self, other: Range) -> Range {
        let (low, high) = sums_outward([self.lo, self.hi], [other.lo, other.hi]);
        Range::new(low, high)
    }

    /// The differences {a − b} for a in the range and b in `other`, rounded outward like [`Range::plus`].
    ///
    /// # Preconditions
    /// No infinite ends of equal sign meet: ∞ − ∞ has no value.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn minus(self, other: Range) -> Range {
        let (low, high) = sums_outward([self.lo, self.hi], [-other.hi, -other.lo]);
        Range::new(low, high)
    }

    /// The values of `factor · s` for s in the range, rounded outward. A zero factor gives exactly 0, also on an
    /// unbounded range, and a zero end stays 0 against an infinite factor.
    ///
    /// # Preconditions
    /// `factor` is not NaN.
    ///
    /// # Cost
    /// O(1), two products side by side ([`hull_of_scaled`]). Inlined at every call: it is the inner operation of the
    /// differences of Bernstein coefficients.
    #[inline(always)]
    pub fn scaled(self, factor: f64) -> Range {
        let (low, high) = hull_of_scaled([self.lo, self.hi], factor);
        Range::new(low, high)
    }

    /// The values of t² for t in the range, rounded outward: not negative, unlike the product of the range with itself
    /// where it holds 0.
    ///
    /// # Cost
    /// O(1), one product of ranges and two comparisons.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    ///
    /// assert_eq!(Range::new(-0.5, 1.0).squared().lo(), 0.0);
    /// assert!(Range::new(0.5, 1.0).squared().lo() > 0.2);
    /// ```
    pub fn squared(self) -> Range {
        let product = self.times(self);
        match (
            compare_exact(
                self.lo,
                0.0,
                "the lower end of a range against zero, the sign of its values",
            ),
            compare_exact(
                self.hi,
                0.0,
                "the upper end of a range against zero, the sign of its values",
            ),
        ) {
            (Ordering::Less, Ordering::Greater) => Range::new(0.0, product.hi()),
            _ => product,
        }
    }

    /// The values of `a · b` for a in the range and b in `other`: the hull of the four products of the ends, each
    /// rounded outward and a zero end 0 against an infinite one. The interval product of
    /// interval arithmetic, for bounds assembled from bounded factors, e.g. a coordinate of a rotating frame times a
    /// coordinate of a point in it.
    ///
    /// Where the signs of the ends say which corners hold the least and the greatest product (a range not below 0 or
    /// not above 0 says it), only those two products are made; two ranges that hold both signs make the four. The
    /// hull is that of the four products, bit for bit, unless a product underflows to a subnormal number or to 0, where
    /// the four may reach one step further outward.
    ///
    /// # Parameters
    /// - `other`: the range of the second factor.
    ///
    /// # Returns
    /// A range that holds every exact product, at most one step of the numbers beyond the smallest such range at each
    /// end.
    ///
    /// # Cost
    /// O(1), two products side by side where a sign decides the corners, else four. The signs are branches: those of the
    /// ranges of one bound recur from call to call. What does not recur, how a product rounds, is none
    /// ([`products_outward`]).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    ///
    /// // The products of [−1, 2] and [3, 4] range from −1 · 4 to 2 · 4, both exact (a factor a power of two).
    /// assert_eq!(Range::new(-1.0, 2.0).times(Range::new(3.0, 4.0)), Range::new(-4.0, 8.0));
    /// // 0.1 · 3 rounds: a step outward on either side.
    /// let p = Range::point(0.1).times(Range::point(3.0));
    /// assert!(p.lo() < 0.1 * 3.0 && 0.1 * 3.0 < p.hi());
    /// ```
    #[inline]
    pub fn times(self, other: Range) -> Range {
        let (a, b) = (self, other);
        // Whether a range holds negative and whether it holds positive numbers. The corners of the least and of the
        // greatest product, each as (end of a, end of b); a range of zeros counts as not negative.
        let signs = |r: Range| (r.lo < 0.0, r.hi > 0.0);
        let (least, greatest) = match (signs(a), signs(b)) {
            ((true, true), (true, true)) => {
                // Of the four products two are negative and two positive.
                let (low, high) = products_outward([a.lo, a.lo], [b.hi, b.lo]);
                let (other_low, other_high) = products_outward([a.hi, a.hi], [b.lo, b.hi]);
                return Range::new(low.min(other_low), high.max(other_high));
            }
            ((false, _), (false, _)) => ((a.lo, b.lo), (a.hi, b.hi)),
            ((false, _), (true, false)) => ((a.hi, b.lo), (a.lo, b.hi)),
            ((false, _), (true, true)) => ((a.hi, b.lo), (a.hi, b.hi)),
            ((true, false), (false, _)) => ((a.lo, b.hi), (a.hi, b.lo)),
            ((true, false), (true, false)) => ((a.hi, b.hi), (a.lo, b.lo)),
            ((true, false), (true, true)) => ((a.lo, b.hi), (a.lo, b.lo)),
            ((true, true), (false, _)) => ((a.lo, b.hi), (a.hi, b.hi)),
            ((true, true), (true, false)) => ((a.hi, b.lo), (a.lo, b.lo)),
        };
        let (low, high) = products_outward([least.0, greatest.0], [least.1, greatest.1]);
        Range::new(low, high)
    }

    /// True where both ends are the same number, bit for bit (a range [−0, 0] is not one).
    #[inline]
    fn is_point(self) -> bool {
        self.lo.to_bits() == self.hi.to_bits()
    }

    /// The values of `a / b` for a in the range and b in `other`, rounded outward: every number where `other` holds 0
    /// (a pole of the quotient), otherwise the hull of the quotients of the ends, of which those of two infinite ends,
    /// which have no value, are left out: the others bound the quotient, which is monotone in both over the box.
    ///
    /// # Cost
    /// O(1), four divisions.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    ///
    /// assert_eq!(Range::point(1.0).over(Range::new(-1.0, 2.0)), Range::ALL);
    /// let q = Range::new(1.0, 2.0).over(Range::new(4.0, 8.0));
    /// assert!(q.lo() <= 0.125 && 0.5 <= q.hi());
    /// ```
    #[inline]
    pub fn over(self, other: Range) -> Range {
        if other.lo <= 0.0 && 0.0 <= other.hi {
            return Range::ALL;
        }
        Range::quotient_by_signs(self, other)
            .unwrap_or_else(|| Range::corners(self, other, quotient_outward).unwrap_or(Range::ALL))
    }

    /// The hull of the four quotients of the ends ([`Range::over`]) by the signs of the dividend and of the divisor,
    /// which holds no 0: the quotient is monotone in each, so the least and the greatest are two quotients of ends,
    /// each rounded the way it goes. Empty where one of the two is no number (an infinite end over an infinite end),
    /// which the hull of the four leaves out.
    ///
    /// Comparisons with operators: the signs of the ends of the factors, numbers, not NaN.
    #[inline]
    fn quotient_by_signs(a: Range, b: Range) -> Option<Range> {
        let (lo, hi) = if b.lo > 0.0 {
            // A positive divisor: the least quotient is over the largest divisor where the dividend is not negative.
            (
                quotient_down(a.lo, if a.lo >= 0.0 { b.hi } else { b.lo }),
                quotient_up(a.hi, if a.hi >= 0.0 { b.lo } else { b.hi }),
            )
        } else {
            // A negative divisor: the signs of the quotients are reversed.
            (
                quotient_down(a.hi, if a.hi >= 0.0 { b.hi } else { b.lo }),
                quotient_up(a.lo, if a.lo >= 0.0 { b.lo } else { b.hi }),
            )
        };
        (!lo.is_nan() && !hi.is_nan()).then_some(Range { lo, hi })
    }

    /// The square roots of the numbers of a range of a quantity that is not negative, rounded outward; the part below
    /// 0, which only rounding and the overestimation of interval arithmetic reach for such a quantity, is dropped.
    ///
    /// # Cost
    /// O(1), two square roots.
    #[inline]
    pub fn root(self) -> Range {
        let at_least_zero = |x: f64| {
            larger_exact(
                x,
                0.0,
                "a bound of a quantity that is not negative, below 0 only by rounding or overestimation; a tie changes \
                 nothing",
            )
        };
        Range::new(root_down(at_least_zero(self.lo)), root_up(at_least_zero(self.hi)))
    }

    /// The middle of a parameter range if both halves have distinct ends
    /// at parameter resolution. A range at or below that resolution has
    /// no such middle.
    ///
    /// # Returns
    /// The midpoint if it separates both ends, otherwise `None`.
    ///
    /// # Preconditions
    /// As for [`Range::middle`].
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    ///
    /// assert_eq!(Range::new(1.0, 3.0).resolved_middle(), Some(2.0));
    /// // A single station cannot be subdivided.
    /// assert_eq!(Range::point(2.0).resolved_middle(), None);
    /// ```
    pub fn resolved_middle(self) -> Option<f64> {
        let m = self.middle();
        (!same_parameter(self.lo, m) && !same_parameter(m, self.hi)).then_some(m)
    }

    /// The middle of the range as computed, (lo + hi) / 2 rounded to nearest: the one number that stands for the range
    /// where a computation takes a value. It lies within the range (the rounding is monotone); how far the range
    /// reaches from it is [`Range::reach_from`].
    ///
    /// # Preconditions
    /// Both ends are finite and their sum does not overflow.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    ///
    /// assert_eq!(Range::new(1.0, 2.0).middle(), 1.5);
    /// assert_eq!(Range::point(0.1).middle(), 0.1);
    /// ```
    #[inline]
    pub fn middle(self) -> f64 {
        let m = (self.lo + self.hi) / 2.0;
        assert!(
            m.is_finite(),
            "the middle of a range with finite ends, got [{}, {}]",
            self.lo,
            self.hi
        );
        m
    }

    /// The middles ([`Range::middle`]) of the coordinates of `vectors`, written to `middles`, for a computation on them
    /// with one radius per coordinate.
    ///
    /// # Returns
    /// Per coordinate how far the farthest of its ranges reaches from its middle ([`Range::reach_from`]), and the
    /// largest magnitude of a middle; 0 without a vector.
    ///
    /// # Preconditions
    /// As many `middles` as `vectors`; every range as for [`Range::middle`].
    ///
    /// # Cost
    /// Three sums per range, without a branch on the numbers.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    ///
    /// let mut middles = [[0.0; 2]; 2];
    /// let vectors = [[Range::new(1.0, 2.0), Range::point(-4.0)], [Range::new(0.0, 4.0), Range::point(3.0)]];
    /// let (reaches, sizes) = Range::middles_of(&vectors, &mut middles);
    /// assert_eq!(middles, [[1.5, -4.0], [2.0, 3.0]]);
    /// assert_eq!((reaches.map(|r| r.value()), sizes), ([2.0, 0.0], [2.0, 4.0]));
    /// ```
    #[inline]
    pub fn middles_of<const D: usize>(vectors: &[[Range; D]], middles: &mut [[f64; D]]) -> ([UpperBound; D], [f64; D]) {
        assert_eq!(vectors.len(), middles.len(), "a middle per vector");
        let greater = |x: f64, y: f64| if y > x { y } else { x };
        let (mut reaches, mut sizes) = ([0.0; D], [0.0; D]);
        for (vector, middles) in vectors.iter().zip(middles) {
            for d in 0..D {
                let range = vector[d];
                let middle = range.middle();
                let [below, above] = sums_up([middle, range.hi], [-range.lo, -middle]);
                middles[d] = middle;
                reaches[d] = greater(reaches[d], greater(below, above));
                sizes[d] = greater(sizes[d], middle.abs());
            }
        }
        (reaches.map(UpperBound::new), sizes)
    }

    /// The number at the fraction `at` of the range: lo at 0, hi at 1, affine between and beyond, e.g. the parameter of
    /// a point that names its place on a curve by the fraction of its range, which follows the curve as it moves or
    /// grows where a parameter would not.
    ///
    /// # Preconditions
    /// The ends are finite.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    ///
    /// let range = Range::new(2.0, 6.0);
    /// assert_eq!((range.at_fraction(0.0), range.at_fraction(0.25), range.at_fraction(1.5)), (2.0, 3.0, 8.0));
    /// assert_eq!(range.fraction_of(range.at_fraction(0.25)), 0.25);
    /// ```
    #[inline]
    pub fn at_fraction(self, at: f64) -> f64 {
        self.lo + at * (self.hi - self.lo)
    }

    /// The fraction of the range at `value`, the inverse of [`Range::at_fraction`]: 0 at lo, 1 at hi, below 0 and
    /// beyond 1 outside the range, e.g. a parameter whole periods beyond the range of a closed curve gives a fraction
    /// as many whole units beyond [0, 1].
    ///
    /// # Preconditions
    /// The ends are finite and lo < hi.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn fraction_of(self, value: f64) -> f64 {
        (value - self.lo) / (self.hi - self.lo)
    }

    /// An upper bound of how far a point whose coordinates lie in `ranges` lies from `point`, rounded up: the length
    /// of the reaches of the coordinates from those of `point` ([`Range::reach_from`], [`UpperBound::length_over`]),
    /// e.g. how far a point computed on ranges lies from their middles ([`Range::middle`]), the number taken for it.
    ///
    /// # Preconditions
    /// The coordinates of `point` are finite.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Range, Vec3};
    ///
    /// let ranges = [Range::new(0.0, 2.0), Range::new(-1.0, 1.0), Range::point(5.0)];
    /// let reach = Range::reach_of_coordinates(ranges, Vec3::new(1.0, 0.0, 5.0));
    /// assert!(reach.value() >= 2.0_f64.sqrt());
    /// ```
    #[inline]
    pub fn reach_of_coordinates(ranges: [Range; 3], point: Vec3) -> UpperBound {
        UpperBound::length_over::<3>(std::array::from_fn(|k| {
            Range::point(ranges[k].reach_from(point.component(k)).value())
        }))
    }

    /// An upper bound of |s − `centre`| for every s in the range, rounded up: the larger distance of the ends from the
    /// centre, e.g. the half width of a region about its middle as computed.
    ///
    /// # Preconditions
    /// `centre` is finite and not NaN.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn reach_from(self, centre: f64) -> UpperBound {
        let [below, above] = sums_up([centre, self.hi], [-self.lo, -centre]);
        let below = larger_exact(
            below,
            0.0,
            "the excess of a centre over the start of a range, 0 where it lies before; a tie changes nothing",
        );
        let above = larger_exact(
            above,
            0.0,
            "the excess of the end of a range over a centre, 0 where it lies beyond; a tie changes nothing",
        );
        UpperBound::new(below).larger(UpperBound::new(above))
    }

    /// The hull of the pairs of ends of `a` and `b` under `outward` (an operation rounded outward, as its lower and
    /// its upper bound), a pair that gives NaN (two infinite ends of a quotient, which have no value) left out;
    /// nothing where every pair does. A range of one number has one end: two ranges give four pairs, a range and a
    /// number two, two numbers one, the same hull as the four pairs of the ends. Generic, so that the operation is
    /// inlined.
    ///
    /// Comparisons with operators: the ends of the corners, numbers after the NaN is left out, in the hull of
    /// [`Range::union`] without its checks.
    #[inline]
    fn corners(a: Range, b: Range, outward: impl Fn(f64, f64) -> (f64, f64)) -> Option<Range> {
        let (a_ends, b_ends) = ([a.lo, a.hi], [b.lo, b.hi]);
        let (a_count, b_count) = (if a.is_point() { 1 } else { 2 }, if b.is_point() { 1 } else { 2 });
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for &x in &a_ends[..a_count] {
            for &y in &b_ends[..b_count] {
                let (down, up) = outward(x, y);
                if down.is_nan() {
                    continue;
                }
                if down < lo {
                    lo = down;
                }
                if up > hi {
                    hi = up;
                }
            }
        }
        Range::checked(lo, hi)
    }

    /// The inner ends of two ranges of one parameter: the later start and the earlier end. They may lie past each other,
    /// the order says whether and how the ranges meet; [`Range::meet`] and [`Range::meet_exact`] are the two ways to read
    /// it.
    ///
    /// # Preconditions
    /// Both ranges belong to one parameter, whose ends are exactly comparable.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn inner_ends(self, other: Range) -> (f64, f64) {
        (
            larger_exact(
                self.lo,
                other.lo,
                "starts of ranges of one parameter, the later of which starts their meet; a tie changes nothing",
            ),
            smaller_exact(
                self.hi,
                other.hi,
                "ends of ranges of one parameter, the earlier of which ends their meet; a tie changes nothing",
            ),
        )
    }

    /// The part common to two ranges of one parameter, taken exactly, for ranges that are divided without a gap: empty
    /// where they lie past each other, and a touch is a range of no width. No tolerance: it would open a gap between
    /// neighbouring pieces, or make a piece overlap the next.
    ///
    /// # Preconditions
    /// As [`Range::inner_ends`].
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn meet_exact(self, other: Range) -> Option<Range> {
        let (lo, hi) = self.inner_ends(other);
        Range::checked(lo, hi)
    }

    /// How two ranges of measured parameters meet, by [`compare_parameters`] of their inner ends: `Overlap` over them,
    /// `Touch` where they lie within the parameter resolution of each other, in either order, `Apart` beyond it. The
    /// measurement does not decide a touch; [`Range::overlap`] reads it as nothing, and a caller that reads it as a
    /// point takes the range of [`Meeting::Touch`].
    ///
    /// # Preconditions
    /// As [`Range::inner_ends`].
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn meet(self, other: Range) -> Meeting {
        let (lo, hi) = self.inner_ends(other);
        match compare_parameters(lo, hi) {
            Comparison::Less => Meeting::Overlap(Range { lo, hi }),
            Comparison::Within => Meeting::Touch(Range::spanning(lo, hi)),
            Comparison::Greater => Meeting::Apart,
        }
    }

    /// The overlap of two ranges of measured parameters, where it is longer than the parameter resolution: [`Range::meet`]
    /// with a touch read as nothing, because a sliver is no range.
    ///
    /// # Preconditions
    /// As [`Range::inner_ends`].
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn overlap(self, other: Range) -> Option<Range> {
        match self.meet(other) {
            Meeting::Overlap(range) => Some(range),
            Meeting::Touch(_) | Meeting::Apart => None,
        }
    }

    /// The largest absolute value of the numbers in the range: max(|lo|, |hi|), e.g. the bound of a factor whose values
    /// range over it.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn largest_magnitude(self) -> f64 {
        larger_exact(
            self.lo.abs(),
            self.hi.abs(),
            "magnitudes of the ends of one range, the larger of which bounds it; a tie changes nothing",
        )
    }

    /// Where the parameter `t` lies against the range: `Before` where it lies before lo by more than the parameter
    /// resolution ([`compare_parameters`] is `Less`), `Beyond` where it lies beyond hi alike, `Within` otherwise (the
    /// interior and both ends within their resolution). On a range shorter than the resolution a parameter may be
    /// within one end and outside the other; it is `Within`. The resolution makes this a question about parameters, not
    /// about a range of coordinates.
    ///
    /// # Preconditions
    /// `t` is not NaN.
    ///
    /// # Cost
    /// O(1), two comparisons of parameters.
    #[inline]
    pub fn holds(self, t: f64) -> Placement {
        match (compare_parameters(t, self.lo), compare_parameters(t, self.hi)) {
            (Comparison::Less, _) => Placement::Before,
            (_, Comparison::Greater) => Placement::Beyond,
            (Comparison::Within | Comparison::Greater, Comparison::Less | Comparison::Within) => Placement::Within,
        }
    }

    /// Whether the ranges `pieces`, in their order, cover the range without a gap: the first starts at lo, each
    /// starts where the one before it ends and the last ends at hi, each within the parameter resolution
    /// ([`same_parameter`]). E.g. whether the pieces of the image of a curve hold the whole curve. No pieces cover
    /// nothing.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Range;
    ///
    /// let range = Range::new(0.0, 3.0);
    /// assert!(range.covered_by([(0.0, 1.0), (1.0, 3.0)]));
    /// assert!(!range.covered_by([(0.0, 1.0), (1.5, 3.0)]));
    /// assert!(!range.covered_by([]));
    /// ```
    ///
    /// # Cost
    /// O(pieces), two comparisons of parameters per piece.
    pub fn covered_by(self, pieces: impl IntoIterator<Item = (f64, f64)>) -> bool {
        let mut reached = None;
        for (start, end) in pieces {
            if !same_parameter(start, reached.unwrap_or(self.lo)) {
                return false;
            }
            reached = Some(end);
        }
        reached.is_some_and(|end| same_parameter(end, self.hi))
    }
}

/// The dot product of two vectors given by their coordinate ranges, rounded outward.
///
/// # Parameters
/// - `a`: the ranges of the first vector in x, y and z.
/// - `b`: the ranges of the second vector in x, y and z.
///
/// # Returns
/// An interval containing a·b for every pair of vectors in the two boxes.
///
/// # Preconditions
/// The ranges satisfy the invariants of [`Range`].
///
/// # Cost
/// Three interval products and two interval sums.
///
/// # Examples
/// ```
/// use pm_numerics::{Range, Vec3, dot_of_ranges};
///
/// let bounds = [Range::new(-1.0, 1.0), Range::new(2.0, 3.0), Range::point(0.0)];
/// assert_eq!(dot_of_ranges(bounds, Range::coordinates_of(Vec3::Y)), bounds[1]);
/// ```
pub fn dot_of_ranges(a: [Range; 3], b: [Range; 3]) -> Range {
    a[0].times(b[0]).plus(a[1].times(b[1])).plus(a[2].times(b[2]))
}

/// The coordinate ranges of the cross product a × b of two vectors whose coordinates range over `a` and `b`, by
/// interval arithmetic per coordinate: a_y · b_z − a_z · b_y and its kin ([`Range::times`], [`Range::minus`]). E.g. the
/// normals S_u × S_v of a surface over a region from the boxes of its first derivatives there.
///
/// # Parameters
/// - `a`: the ranges of the coordinates x, y, z of the first factor.
/// - `b`: the ranges of the coordinates of the second factor.
///
/// # Returns
/// The ranges of the coordinates of the product, rounded outward: they hold the exact a × b for every pair of vectors
/// of the two boxes; wider than that set, because each coordinate is bounded on its own.
///
/// # Preconditions
/// No end of a range is NaN.
///
/// # Cost
/// O(1): six interval products.
///
/// # Examples
/// ```
/// use pm_numerics::{Range, cross_of_ranges};
///
/// // x × y = z exactly (factors 0 and 1 are exact); a box of the second factor about y gives a box about z.
/// let x = [Range::point(1.0), Range::point(0.0), Range::point(0.0)];
/// let y = [Range::point(0.0), Range::new(0.5, 1.0), Range::point(0.0)];
/// assert_eq!(cross_of_ranges(x, y), [Range::point(0.0), Range::point(0.0), Range::new(0.5, 1.0)]);
/// ```
pub fn cross_of_ranges(a: [Range; 3], b: [Range; 3]) -> [Range; 3] {
    let coordinate = |i: usize, j: usize| a[i].times(b[j]).minus(a[j].times(b[i]));
    [coordinate(1, 2), coordinate(2, 0), coordinate(0, 1)]
}

/// Aborts on ends [lo, hi] that are no range: one of them NaN, or lo > hi. Out of line, in a cold function, like the violated preconditions of the
/// comparisons: [`Range::new`] is inlined into every caller, and an `assert!` with its message in place would keep the
/// ends on the stack on the path of the check.
#[cold]
#[inline(never)]
#[track_caller]
fn no_range(lo: f64, hi: f64) -> ! {
    // Aborts where one of them is NaN.
    compare_exact(
        lo,
        hi,
        "the order of the ends is the invariant of the range, checked as given",
    );
    panic!("a range runs from its start to its end, got [{lo}, {hi}]")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bound::product_outward;

    #[test]
    fn only_the_range_open_at_both_ends_is_the_range_of_every_number() {
        assert!(Range::ALL.is_all());
        assert!(Range::new(f64::NEG_INFINITY, f64::INFINITY).is_all());
        for part in [
            Range::new(f64::NEG_INFINITY, 0.0),
            Range::new(0.0, f64::INFINITY),
            Range::new(f64::MIN, f64::MAX),
            Range::point(0.0),
        ] {
            assert!(!part.is_all(), "{part:?}");
        }
    }

    /// The signs of the numbers of a range, for the reference of [`Range::times`].
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Signs {
        NotNegative,
        NotPositive,
        Both,
    }

    fn signs(r: Range) -> Signs {
        if r.lo >= 0.0 {
            Signs::NotNegative
        } else if r.hi <= 0.0 {
            Signs::NotPositive
        } else {
            Signs::Both
        }
    }

    /// [`Range::times`] by the table of the signs with branches, its definition.
    fn times_by_branches(a: Range, b: Range) -> Range {
        let product = crate::bound::tests::product_outward_by_branches;
        let (least, greatest) = match (signs(a), signs(b)) {
            (Signs::NotNegative, Signs::NotNegative) => ((a.lo, b.lo), (a.hi, b.hi)),
            (Signs::NotNegative, Signs::NotPositive) => ((a.hi, b.lo), (a.lo, b.hi)),
            (Signs::NotNegative, Signs::Both) => ((a.hi, b.lo), (a.hi, b.hi)),
            (Signs::NotPositive, Signs::NotNegative) => ((a.lo, b.hi), (a.hi, b.lo)),
            (Signs::NotPositive, Signs::NotPositive) => ((a.hi, b.hi), (a.lo, b.lo)),
            (Signs::NotPositive, Signs::Both) => ((a.lo, b.hi), (a.lo, b.lo)),
            (Signs::Both, Signs::NotNegative) => ((a.lo, b.hi), (a.hi, b.hi)),
            (Signs::Both, Signs::NotPositive) => ((a.hi, b.lo), (a.lo, b.lo)),
            (Signs::Both, Signs::Both) => return Range::corners(a, b, product).expect("a number"),
        };
        Range::new(product(least.0, least.1).0, product(greatest.0, greatest.1).1)
    }

    #[test]
    #[should_panic(expected = "exactly comparable quantities are numbers")]
    fn the_reach_of_an_unbounded_range_from_infinity_is_a_bug() {
        let _ = Range::ALL.reach_from(f64::INFINITY);
    }

    #[test]
    fn the_middles_of_vectors_are_those_of_their_ranges_with_the_farthest_reach() {
        let numbers: Vec<f64> = crate::bound::tests::special_and_random(60)
            .into_iter()
            .filter(|x| x.abs() < 1e300)
            .collect();
        let range = |k: usize| {
            let (a, b) = (numbers[k % numbers.len()], numbers[(5 * k + 1) % numbers.len()]);
            Range::new(a.min(b), a.max(b))
        };
        for count in 0..6 {
            for start in 0..200 {
                let vectors: Vec<[Range; 3]> = (0..count)
                    .map(|i| [0, 1, 2].map(|d| range(start + 7 * i + 31 * d)))
                    .collect();
                let mut middles = vec![[0.0; 3]; count];
                let (reaches, sizes) = Range::middles_of(&vectors, &mut middles);
                for d in 0..3 {
                    let of = |f: &dyn Fn(Range) -> f64| vectors.iter().map(|v| f(v[d])).fold(0.0, f64::max);
                    assert_eq!(reaches[d].value(), of(&|r| r.reach_from(r.middle()).value()));
                    assert_eq!(sizes[d], of(&|r| r.middle().abs()));
                    assert!(vectors.iter().zip(&middles).all(|(v, m)| m[d] == v[d].middle()));
                }
            }
        }
    }

    #[test]
    fn the_product_rounded_side_by_side_is_the_one_by_branches_bit_for_bit() {
        let numbers: Vec<f64> = crate::bound::tests::special_and_random(80)
            .into_iter()
            .filter(|x| !x.is_nan())
            .collect();
        let ranges: Vec<Range> = numbers
            .iter()
            .flat_map(|&x| numbers.iter().filter(move |&&y| x <= y).map(move |&y| Range::new(x, y)))
            .step_by(7)
            .collect();
        for &a in &ranges {
            for &b in &ranges {
                let (x, y) = (a.times(b), times_by_branches(a, b));
                assert_eq!(
                    (x.lo.to_bits(), x.hi.to_bits()),
                    (y.lo.to_bits(), y.hi.to_bits()),
                    "{a:?} · {b:?}"
                );
            }
        }
    }

    #[test]
    fn measured_components_keep_isolated_points_and_both_limits_of_each_chain() {
        let mut spans = Vec::new();
        Range::coalesce_parameters(&mut spans);
        assert!(spans.is_empty());
        spans.extend([
            Range::point(4.0),
            Range::new(1.0_f64.next_up(), 2.0),
            Range::new(0.0, 1.0),
            Range::new(0.25, 0.5),
            Range::new(1.5, 3.0),
            Range::point(4.0),
            Range::point(1.0),
        ]);
        let mut reversed: Vec<_> = spans.iter().copied().rev().collect();
        Range::coalesce_parameters(&mut spans);
        Range::coalesce_parameters(&mut reversed);
        assert_eq!(spans, [Range::new(0.0, 3.0), Range::point(4.0)]);
        assert_eq!(spans, reversed);
        Range::coalesce_parameters(&mut spans);
        assert_eq!(spans, reversed);
    }

    #[test]
    fn pieces_cover_a_range_where_they_join_from_end_to_end() {
        let range = Range::new(2.0, 5.0);
        // One piece, several, and ends within the parameter resolution.
        assert!(range.covered_by([(2.0, 5.0)]));
        assert!(range.covered_by([(2.0, 3.0), (3.0, 4.5), (4.5, 5.0)]));
        let off = 5.0 * f64::EPSILON;
        assert!(range.covered_by([(2.0 + off, 3.0), (3.0 - off, 5.0 - off)]));
        // A late start, a gap, an early end, and none at all.
        assert!(!range.covered_by([(2.5, 5.0)]));
        assert!(!range.covered_by([(2.0, 3.0), (3.5, 5.0)]));
        assert!(!range.covered_by([(2.0, 3.0), (3.0, 4.0)]));
        assert!(!range.covered_by(std::iter::empty()));
    }

    #[test]
    fn the_range_of_a_cubic_over_the_unit_interval_holds_its_values_and_is_exact_at_the_ends() {
        // Derivatives in ranges: every polynomial with derivatives in them lies in the range at every x.
        let d = [
            Range::new(0.5, 0.6),
            Range::new(-2.0, -1.5),
            Range::new(3.0, 3.5),
            Range::new(-7.0, 9.0),
        ];
        let range = Range::of_cubic_over_unit(d);
        for corner in 0..16 {
            let pick = |k: usize| if corner >> k & 1 == 1 { d[k].hi() } else { d[k].lo() };
            for step in 0..=20 {
                let x = -1.0 + f64::from(step) / 10.0;
                let value = pick(0) + pick(1) * x + pick(2) * x * x / 2.0 + pick(3) * x * x * x / 6.0;
                assert!(
                    range.lo() <= value && value <= range.hi(),
                    "{value} at {x} in {range:?}"
                );
            }
        }
        // A line: its range over [−1, 1] is that of its ends.
        let line = Range::of_cubic_over_unit([2.0, 3.0, 0.0, 0.0].map(Range::point));
        assert!((line.lo() + 1.0).abs() < 1e-12 && (line.hi() - 5.0).abs() < 1e-12);
    }

    /// The range a step outward of [lo, hi]: what the arithmetic of ranges gives where the ends it rounds are exact.
    fn outward(lo: f64, hi: f64) -> Range {
        Range::new(lo.next_down(), hi.next_up())
    }

    #[test]
    fn a_centred_enclosure_keeps_the_uncertainty_of_the_middle_value() {
        let own = UpperBound::new(4.0);
        let next = UpperBound::new(2.0);
        let reach = UpperBound::new(0.5);
        let centre = [Range::new(1.0, 3.5); 3];
        let result = Range::centred_enclosure(Some(centre), own, next, reach);
        assert!(result.iter().all(|r| r.lo() <= 0.0 && r.hi() == own.value()));
        let full = [Range::new(-own.value(), own.value()); 3];
        assert_eq!(Range::centred_enclosure(None, own, next, reach), full);
        assert_eq!(
            Range::centred_enclosure(Some(centre), own, UpperBound::INFINITY, reach),
            full
        );
        let point = Range::coordinates_of(Vec3::Y);
        assert_eq!(
            Range::centred_enclosure(Some(point), own, next, reach),
            Range::centred_coordinates(Some(Vec3::Y), own, next, reach)
        );
    }

    #[test]
    fn the_centred_coordinates_hold_a_derivative_and_fall_back_to_its_own_bound() {
        // f(t) = (sin t, cos t, t²/2) over [0.2, 0.6] about 0.4: f′ = (cos t, −sin t, t) with |f′| ≤ √(1 + 0.36), its
        // derivative f″ = (−sin t, −cos t, 1) with |f″| ≤ √2.
        let (range, at) = (Range::new(0.2, 0.6), 0.4_f64);
        let reach = range.reach_from(at);
        let first = |t: f64| Vec3::new(crate::cos(t), -crate::sin(t), t);
        let (own, next) = (UpperBound::new(crate::sqrt(1.36)), UpperBound::new(crate::sqrt(2.0)));
        let r = Range::centred_coordinates(Some(first(at)), own, next, reach);
        for k in 0..=40 {
            let t = 0.2 + 0.4 * f64::from(k) / 40.0;
            for (c, x) in r.iter().zip([first(t).x, first(t).y, first(t).z]) {
                assert!(c.lo() <= x && x <= c.hi(), "{x} at {t} outside {c:?}");
            }
        }
        // Narrower than the symmetric range of the own bound, and within it.
        let symmetric = Range::new(-own.value(), own.value());
        assert!(r.iter().all(|c| c.hi() - c.lo() < symmetric.hi() - symmetric.lo()));
        assert!(r.iter().all(|c| symmetric.lo() <= c.lo() && c.hi() <= symmetric.hi()));
        // Over a range of one point the value itself, even without a finite bound of the next order.
        let infinite = UpperBound::new(f64::INFINITY);
        let point = Range::centred_coordinates(Some(first(at)), own, infinite, UpperBound::ZERO);
        assert_eq!(point, Range::coordinates_of(first(at)));
        // Without the value or a finite spread: symmetric from the own bound; without that too, the whole line.
        assert_eq!(Range::centred_coordinates(None, own, next, reach), [symmetric; 3]);
        assert_eq!(
            Range::centred_coordinates(Some(first(at)), own, infinite, reach),
            [symmetric; 3]
        );
        assert_eq!(Range::centred_coordinates(None, infinite, next, reach), [Range::ALL; 3]);
        // A centred range wider than the own bound is cut to it: the meet, not the union.
        let wide = Range::centred_coordinates(Some(Vec3::ZERO), UpperBound::new(0.1), UpperBound::new(10.0), reach);
        assert_eq!(wide, [Range::new(-0.1, 0.1); 3]);
    }

    #[test]
    #[should_panic(expected = "the value of a derivative at a point is finite")]
    fn the_centred_coordinates_of_a_value_that_is_not_finite_are_a_bug() {
        let bound = UpperBound::new(1.0);
        let _ = Range::centred_coordinates(Some(Vec3::new(f64::NAN, 0.0, 0.0)), bound, bound, bound);
    }

    #[test]
    fn both_halves_of_a_parameter_range_need_resolvable_ends() {
        for a in [0.0, 1.0, 1e5] {
            let resolution = crate::parameter_resolution_at(a);
            let wide = Range::new(a, a + 4.0 * resolution);
            assert_eq!(wide.resolved_middle(), Some(wide.middle()));
            assert!(Range::point(a).resolved_middle().is_none());
            assert!(Range::new(a, a + 1.5 * resolution).resolved_middle().is_none());
        }
    }

    #[test]
    fn the_middle_lies_within_the_range_and_is_the_rounded_mean() {
        assert_eq!(Range::new(-3.0, 5.0).middle(), 1.0);
        assert_eq!(Range::point(-0.7).middle(), -0.7);
        // Where the mean rounds, the middle still lies within the range: the two neighbours of 1.
        let tight = Range::new(1.0, 1.0_f64.next_up());
        let m = tight.middle();
        assert!(tight.lo() <= m && m <= tight.hi());
        // Ends of opposite sign and far apart.
        let wide = Range::new(-1e300, 1e-300);
        assert!(wide.lo() <= wide.middle() && wide.middle() <= wide.hi());
    }

    #[test]
    #[should_panic(expected = "finite ends")]
    fn a_range_without_finite_ends_has_no_middle() {
        let _ = Range::new(0.0, f64::INFINITY).middle();
    }

    #[test]
    fn the_reach_of_coordinates_holds_every_point_of_their_box() {
        let ranges = [Range::new(-1.0, 2.0), Range::new(0.5, 0.75), Range::new(-4.0, -3.0)];
        let point = Vec3::new(0.0, 0.6, -3.5);
        let reach = Range::reach_of_coordinates(ranges, point);
        // The farthest corner: (2, 0.75, −4) or (2, 0.75, −3), 2 + 0.15 + 0.5 apart per coordinate.
        let farthest = Vec3::new(2.0, 0.75, -4.0) - point;
        assert!(reach.value() >= farthest.length());
        assert!(reach.value() <= farthest.length() * (1.0 + 1e-15));
        // From a point within ranges of one point each: 0.
        assert_eq!(
            Range::reach_of_coordinates(Range::coordinates_of(point), point).value(),
            0.0
        );
    }

    #[test]
    fn the_product_of_two_ranges_holds_every_product_and_no_more() {
        let (a, b) = (Range::new(-1.5, 2.0), Range::new(-3.0, 0.5));
        let p = a.times(b);
        // A step beyond the one product that may round, exact at the end of a factor 2.
        assert_eq!(p, Range::new(-6.0, 4.5_f64.next_up()));
        assert_eq!(Range::new(-1.5, 3.0).times(Range::new(-3.0, 0.75)), outward(-9.0, 4.5));
        for i in 0..=10 {
            for j in 0..=10 {
                let x = -1.5 + 3.5 * f64::from(i) / 10.0;
                let y = -3.0 + 3.5 * f64::from(j) / 10.0;
                assert!(p.lo() <= x * y && x * y <= p.hi());
            }
        }
        // A zero factor gives 0 against an unbounded one, not NaN.
        assert_eq!(Range::point(0.0).times(Range::ALL), Range::point(0.0));
        assert_eq!(
            Range::new(1.5, 2.0).times(Range::new(0.0, f64::INFINITY)),
            Range::new(0.0, f64::INFINITY)
        );
    }

    #[test]
    fn the_quotient_by_the_signs_is_the_hull_of_the_four_quotients() {
        // The pairings of ends as for the product, a divisor that holds 0 apart (it divides to every number): the
        // quotient by signs is the hull of the four quotients of the ends rounded outward, where that has one.
        let ends = [
            f64::NEG_INFINITY,
            -7.3,
            -2.0,
            -0.1,
            -0.0,
            0.0,
            0.1,
            0.5,
            1.0,
            3.3,
            f64::INFINITY,
        ];
        let ranges: Vec<Range> = ends
            .iter()
            .flat_map(|&lo| {
                ends.iter()
                    .filter(move |&&hi| lo <= hi)
                    .map(move |&hi| Range::new(lo, hi))
            })
            .collect();
        for &a in &ranges {
            for &b in ranges.iter().filter(|b| !(b.lo() <= 0.0 && 0.0 <= b.hi())) {
                let hull = Range::corners(a, b, quotient_outward);
                let q = a.over(b);
                match hull {
                    // The same ends; a zero end may differ in its sign, which the hull of the four takes from the first
                    // of them.
                    Some(h) => assert!(
                        q.lo() == h.lo() && q.hi() == h.hi(),
                        "{a:?} over {b:?}: {q:?} against {h:?}"
                    ),
                    None => assert_eq!(q, Range::ALL, "{a:?} over {b:?}"),
                }
            }
        }
    }

    #[test]
    fn dot_products_enclose_both_signs_and_point_vectors() {
        let a = [Range::new(-2.0, 3.0), Range::new(1.0, 2.0), Range::point(-1.0)];
        let b = [Range::new(-1.0, 1.0), Range::new(-2.0, -1.0), Range::point(2.0)];
        let bound = dot_of_ranges(a, b);
        assert!(bound.lo() <= -9.0 && bound.hi() >= 0.0);
        for (x, y) in [
            ([3.0, 2.0, -1.0], [-1.0, -2.0, 2.0]),
            ([3.0, 1.0, -1.0], [1.0, -1.0, 2.0]),
        ] {
            let product = dot_of_ranges(x.map(Range::point), y.map(Range::point));
            assert!(bound.lo() <= product.lo() && product.hi() <= bound.hi());
        }
        let zero = [Range::point(0.0); 3];
        assert_eq!(dot_of_ranges(a, zero), Range::point(0.0));
    }

    #[test]
    fn the_cross_product_of_ranges_holds_every_cross_product_of_their_vectors() {
        let a = [Range::new(-0.5, 1.0), Range::new(2.0, 2.5), Range::new(-1.0, -0.25)];
        let b = [Range::new(0.25, 0.75), Range::new(-2.0, 1.0), Range::new(3.0, 3.5)];
        let c = cross_of_ranges(a, b);
        let at = |r: Range, k: usize| r.lo() + (r.hi() - r.lo()) * k as f64 / 3.0;
        for i in 0..64 {
            let (k, l) = (i % 4, i / 16);
            let x = [at(a[0], k), at(a[1], (i / 4) % 4), at(a[2], l)];
            let y = [at(b[0], l), at(b[1], k), at(b[2], (i / 4) % 4)];
            let p = [
                x[1] * y[2] - x[2] * y[1],
                x[2] * y[0] - x[0] * y[2],
                x[0] * y[1] - x[1] * y[0],
            ];
            for (r, v) in c.iter().zip(p) {
                assert!(r.lo() - 1e-12 <= v && v <= r.hi() + 1e-12, "{v} outside {r:?}");
            }
        }
        // Points give the cross product itself, within the steps outward of a product and a difference.
        let points = |v: [f64; 3]| v.map(Range::point);
        let c = cross_of_ranges(points([1.0, 2.0, 3.0]), points([-1.0, 0.5, 2.0]));
        for (r, v) in c.iter().zip([2.5, -5.0, 2.5]) {
            assert!(
                r.lo() <= v && v <= r.hi() && r.hi() - r.lo() < 8.0 * f64::EPSILON * v.abs(),
                "{r:?}"
            );
        }
    }

    #[test]
    fn the_distance_of_a_value_from_a_range_is_its_excess_over_the_nearer_end() {
        let r = Range::new(-1.0, 2.5);
        assert_eq!(r.distance_to(-3.0), 2.0);
        assert_eq!(r.distance_to(4.0), 1.5);
        assert_eq!(r.distance_to(-1.0), 0.0);
        assert_eq!(r.distance_to(2.5), 0.0);
        assert_eq!(r.distance_to(0.3), 0.0);
        assert_eq!(Range::point(1.0).distance_to(1.25), 0.25);
        assert_eq!(Range::ALL.distance_to(1e300), 0.0);
    }

    #[test]
    fn no_stops_give_no_pieces() {
        assert!(consecutive_stops::<u8>(&[], None).is_empty());
        assert!(consecutive_stops::<u8>(&[], Some(1.0)).is_empty());
    }

    #[test]
    fn one_stop_gives_a_piece_only_once_around_a_period() {
        assert!(consecutive_stops(&[(0.5, 'a')], None).is_empty());
        assert_eq!(consecutive_stops(&[(0.5, 'a')], Some(2.0)), [[(0.5, 'a'), (2.5, 'a')]]);
    }

    #[test]
    fn consecutive_stops_pair_up_and_a_period_closes_the_round() {
        let stops = [(0.0, 'a'), (1.0, 'b'), (3.0, 'c')];
        let open = [[(0.0, 'a'), (1.0, 'b')], [(1.0, 'b'), (3.0, 'c')]];
        assert_eq!(consecutive_stops(&stops, None), open);
        let closed = [open[0], open[1], [(3.0, 'c'), (4.0, 'a')]];
        assert_eq!(consecutive_stops(&stops, Some(4.0)), closed);
    }
    use crate::accuracy::parameter_resolution_at;

    #[test]
    fn a_parameter_lies_before_within_or_beyond_a_range() {
        let range = Range::new(-2.0, 5.0);
        assert_eq!(range.holds(-3.0), Placement::Before);
        assert_eq!(range.holds(1.0), Placement::Within);
        assert_eq!(range.holds(6.0), Placement::Beyond);
        // The ends are within, and so is a parameter a rounding beside them.
        for (end, step) in [
            (-2.0, parameter_resolution_at(2.0)),
            (5.0, parameter_resolution_at(5.0)),
        ] {
            assert_eq!(range.holds(end), Placement::Within, "{end}");
            assert_eq!(range.holds(end - 0.5 * step), Placement::Within, "{end}");
            assert_eq!(range.holds(end + 0.5 * step), Placement::Within, "{end}");
        }
        assert_eq!(
            range.holds(-2.0 - 2.0 * parameter_resolution_at(2.0)),
            Placement::Before
        );
        assert_eq!(range.holds(5.0 + 2.0 * parameter_resolution_at(5.0)), Placement::Beyond);
    }

    #[test]
    fn the_placement_is_that_of_the_comparisons_with_the_ends() {
        // The special case (one placement) against the general one (both comparisons of parameters).
        let range = Range::new(0.25, 0.25 + 1e-13);
        for t in [
            -1.0,
            0.25 - 1e-11,
            0.25 - 1e-13,
            0.25,
            0.25 + 5e-14,
            0.25 + 3e-13,
            0.25 + 1e-11,
            2.0,
        ] {
            let expected = if compare_parameters(t, range.lo()) == Comparison::Less {
                Placement::Before
            } else if compare_parameters(t, range.hi()) == Comparison::Greater {
                Placement::Beyond
            } else {
                Placement::Within
            };
            assert_eq!(range.holds(t), expected, "{t}");
        }
    }

    #[test]
    fn an_unbounded_range_holds_every_finite_parameter() {
        for t in [-1e300, 0.0, 1e300, f64::INFINITY] {
            assert_eq!(Range::ALL.holds(t), Placement::Within, "{t}");
        }
        assert_eq!(Range::new(0.0, f64::INFINITY).holds(-1.0), Placement::Before);
    }

    #[test]
    #[should_panic(expected = "a range runs from its start to its end, got [1, 0]")]
    fn a_range_backwards_is_a_bug() {
        let _ = Range::new(1.0, 0.0);
    }

    #[test]
    #[should_panic(expected = "exactly comparable quantities are numbers")]
    fn a_range_with_a_nan_end_is_a_bug() {
        let _ = Range::new(f64::NAN, 0.0);
    }

    #[test]
    fn a_range_spans_its_ends_in_either_order() {
        assert_eq!(Range::spanning(1.0, 2.0), Range::new(1.0, 2.0));
        assert_eq!(Range::spanning(2.0, 1.0), Range::new(1.0, 2.0));
        assert_eq!(Range::spanning(3.0, 3.0), Range::point(3.0));
        assert_eq!(
            Range::spanning(f64::INFINITY, f64::NEG_INFINITY),
            Range::ALL,
            "open ends in either order"
        );
    }

    #[test]
    fn the_hull_is_the_smallest_range_around_the_values() {
        assert_eq!(Range::hull([]), None);
        assert_eq!(Range::hull([2.0]), Some(Range::point(2.0)));
        assert_eq!(Range::hull([2.0, -1.0, 0.5]), Some(Range::new(-1.0, 2.0)));
        assert_eq!(Range::hull([0.5, f64::INFINITY]), Some(Range::new(0.5, f64::INFINITY)));
        // The general case: the union of the points, one at a time.
        let values = [0.3, -0.7, 0.3, 1.25];
        let union = values[1..]
            .iter()
            .fold(Range::point(values[0]), |r, &v| r.union(Range::point(v)));
        assert_eq!(Range::hull(values), Some(union));
    }

    #[test]
    fn the_union_contains_both_ranges() {
        assert_eq!(Range::new(0.0, 1.0).union(Range::new(3.0, 4.0)), Range::new(0.0, 4.0));
        assert_eq!(Range::new(0.0, 4.0).union(Range::new(1.0, 2.0)), Range::new(0.0, 4.0));
        assert_eq!(Range::new(0.0, 1.0).union(Range::ALL), Range::ALL);
    }

    #[test]
    fn the_minkowski_sum_adds_the_ends_also_infinite_ones() {
        let inf = f64::INFINITY;
        // Exact sums stay exact, rounded ones go a step outward.
        assert_eq!(Range::new(0.0, 1.0).plus(Range::new(3.0, 5.0)), Range::new(3.0, 6.0));
        assert_eq!(Range::new(0.5, 1.0).minus(Range::new(3.0, 5.0)), Range::new(-4.5, -2.0));
        let r = Range::point(0.1).plus(Range::point(0.2));
        assert!(r.lo() < r.hi() && r.hi() == 0.1 + 0.2, "{r:?}");
        assert_eq!(Range::new(-inf, 0.0).plus(Range::new(0.0, inf)), Range::ALL);
        assert_eq!(Range::point(2.0).plus(Range::new(0.0, inf)), Range::new(2.0, inf));
    }

    #[test]
    #[should_panic(expected = "exactly comparable quantities are numbers")]
    fn the_minkowski_sum_of_opposite_infinities_is_a_bug() {
        let _ = Range::point(f64::INFINITY).plus(Range::point(f64::NEG_INFINITY));
    }

    #[test]
    fn a_product_or_quotient_with_a_range_of_one_number_is_the_hull_of_the_four_pairs_of_ends() {
        // The special case of one operand without width (two pairs, or one for two) against the general case, the
        // hull of all four pairs, number for number: ranges of both signs, zeros, powers of two, numbers that round,
        // subnormal, huge and infinite ones.
        let ends = [
            0.0,
            -0.0,
            1.0,
            -1.0,
            3.0,
            -6.0,
            0.1,
            -0.7,
            1e-310,
            1e300,
            -1e300,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ];
        let mut ranges = Vec::new();
        for (k, &lo) in ends.iter().enumerate() {
            for &hi in &ends[k..] {
                if lo <= hi {
                    ranges.push(Range::new(lo, hi));
                }
            }
        }
        let hull = |a: Range, b: Range, outward: fn(f64, f64) -> (f64, f64)| {
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for x in [a.lo(), a.hi()] {
                for y in [b.lo(), b.hi()] {
                    let (down, up) = outward(x, y);
                    if !down.is_nan() {
                        lo = lo.min(down);
                        hi = hi.max(up);
                    }
                }
            }
            Range::checked(lo, hi).map(|r| (r.lo(), r.hi()))
        };
        for &a in &ranges {
            for &b in &ranges {
                if !(a.is_point() || b.is_point()) {
                    continue;
                }
                assert_same_hull(a.times(b), a, b);
                let zero_inside = b.lo() <= 0.0 && 0.0 <= b.hi();
                if !zero_inside {
                    let quotient = a.over(b);
                    let general = hull(a, b, quotient_outward).unwrap_or(Range::ALL.ends());
                    let reaches = |x: f64| x == 0.0 || x.is_normal() || x.is_infinite();
                    if reaches(general.0) && reaches(general.1) {
                        assert_eq!(quotient.ends(), general, "{a:?} over {b:?}");
                    } else {
                        assert!(
                            general.0 <= quotient.lo() && quotient.hi() <= general.1,
                            "{a:?} over {b:?}: {quotient:?} not within {general:?}"
                        );
                    }
                }
            }
        }
    }

    /// Asserts that `product`, the product of `a` and `b`, is the hull of the four products of their ends, bit for
    /// bit; where an end of that is subnormal (a product underflowed), `product` lies within it.
    fn assert_same_hull(product: Range, a: Range, b: Range) {
        let general = Range::corners(a, b, product_outward).expect("a product of two ends is a number");
        let reaches = |x: f64| x == 0.0 || x.is_normal() || x.is_infinite();
        if reaches(general.lo()) && reaches(general.hi()) {
            assert_eq!(
                (product.lo(), product.hi()),
                (general.lo(), general.hi()),
                "{a:?} times {b:?}"
            );
        } else {
            assert!(
                general.lo() <= product.lo() && product.hi() <= general.hi(),
                "{a:?} times {b:?}: {product:?} not within {general:?}"
            );
        }
    }

    /// The numbers the tests of the product take their ends from: the neighbours of the numbers that make a product
    /// exact or rounded alike, zeros of both signs, subnormal, huge and infinite ones.
    fn ends_of_products() -> Vec<f64> {
        let mut ends = vec![0.0, -0.0, 1e-310, 1e300, f64::INFINITY, f64::MIN_POSITIVE];
        for base in [1.0_f64, 2.0, 0.5, 3.0, 0.1, 1.5, 1e10] {
            ends.extend([base, base.next_up(), base.next_down(), base.next_up().next_up()]);
        }
        let negated: Vec<f64> = ends.iter().map(|x| -x).collect();
        ends.extend(negated);
        ends
    }

    #[test]
    fn the_product_of_two_ranges_is_the_hull_of_the_four_products_of_their_ends() {
        let ends = ends_of_products();
        let ranges: Vec<Range> = ends
            .iter()
            .flat_map(|&lo| {
                ends.iter()
                    .filter(move |&&hi| lo <= hi)
                    .map(move |&hi| Range::new(lo, hi))
            })
            .collect();
        for &a in &ranges {
            for &b in &ranges {
                assert_same_hull(a.times(b), a, b);
            }
        }
    }

    #[test]
    fn a_range_of_one_number_scaled_is_the_hull_of_the_products_of_its_ends() {
        // The special case of a range of one number against the general case, the hull of the products of both ends,
        // bit for bit: zeros of both signs, powers of two, numbers that round, subnormal, huge and infinite ones.
        let values = [
            0.0,
            -0.0,
            1.0,
            -1.0,
            2.0,
            3.0,
            -6.0,
            0.1,
            -0.1,
            1e-310,
            f64::MIN_POSITIVE,
            1e300,
            -1e300,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ];
        for x in values {
            for factor in values {
                let point = Range::point(x);
                let ((a, b), (c, d)) = (product_outward(point.lo(), factor), product_outward(point.hi(), factor));
                let general = (a.min(c).to_bits(), b.max(d).to_bits());
                let scaled = point.scaled(factor);
                assert_eq!(
                    (scaled.lo().to_bits(), scaled.hi().to_bits()),
                    general,
                    "{x} scaled by {factor}"
                );
            }
        }
    }

    #[test]
    fn scaled_ignores_a_zero_factor_on_an_unbounded_range() {
        assert_eq!(Range::ALL.scaled(0.0), Range::point(0.0));
        assert_eq!(Range::new(1.5, 3.0).scaled(-3.0), outward(-9.0, -4.5));
        assert_eq!(
            Range::new(1.5, 2.0).scaled(-3.0),
            Range::new(-6.0, (-4.5_f64).next_up())
        );
        assert_eq!(
            Range::new(1.5, 2.0).scaled(-1.0),
            Range::new(-2.0, -1.5),
            "a factor ±1 is exact"
        );
        assert_eq!(
            Range::new(0.0, f64::INFINITY).scaled(2.0),
            Range::new(0.0, f64::INFINITY)
        );
        assert_eq!(
            Range::new(0.0, f64::INFINITY).scaled(-2.0),
            Range::new(f64::NEG_INFINITY, 0.0)
        );
        assert_eq!(
            Range::new(0.0, 1.0).scaled(f64::INFINITY),
            Range::new(0.0, f64::INFINITY),
            "a zero end against an infinite factor"
        );
    }

    #[test]
    fn ends_past_each_other_are_no_range() {
        assert_eq!(Range::checked(1.0, 2.0), Some(Range::new(1.0, 2.0)));
        assert_eq!(Range::checked(1.0, 1.0), Some(Range::point(1.0)), "a tie is a point");
        assert_eq!(Range::checked(2.0, 1.0), None);
        assert_eq!(Range::checked(f64::INFINITY, f64::NEG_INFINITY), None);
        assert_eq!(Range::checked(f64::NEG_INFINITY, f64::INFINITY), Some(Range::ALL));
    }

    #[test]
    fn the_inner_ends_are_the_later_start_and_the_earlier_end() {
        assert_eq!(Range::new(0.0, 2.0).inner_ends(Range::new(1.0, 3.0)), (1.0, 2.0));
        assert_eq!(Range::new(1.0, 3.0).inner_ends(Range::new(0.0, 2.0)), (1.0, 2.0));
        assert_eq!(
            Range::new(0.0, 1.0).inner_ends(Range::new(2.0, 3.0)),
            (2.0, 1.0),
            "past each other"
        );
    }

    #[test]
    fn ranges_overlap_touch_or_lie_apart() {
        let range = Range::new(0.0, 1.0);
        let step = parameter_resolution_at(1.0);
        assert_eq!(range.meet(Range::new(0.5, 2.0)), Meeting::Overlap(Range::new(0.5, 1.0)));
        assert_eq!(range.meet(Range::new(1.0, 2.0)), Meeting::Touch(Range::point(1.0)));
        assert_eq!(range.meet(Range::new(2.0, 3.0)), Meeting::Apart);
        assert_eq!(range.meet(Range::new(1.0 + 2.0 * step, 2.0)), Meeting::Apart);
        assert_eq!(
            range.meet(Range::new(1.0 - 0.5 * step, 2.0)),
            Meeting::Touch(Range::new(1.0 - 0.5 * step, 1.0)),
            "a sliver of an overlap"
        );
    }

    #[test]
    fn a_touch_has_its_ends_in_order_also_a_rounding_past_each_other() {
        let start = 1.0 + 0.5 * parameter_resolution_at(1.0);
        assert_eq!(
            Range::new(0.0, 1.0).meet(Range::new(start, 2.0)),
            Meeting::Touch(Range::new(1.0, start))
        );
    }

    #[test]
    fn an_infinite_end_meets_like_a_finite_one() {
        let inf = f64::INFINITY;
        assert_eq!(Range::ALL.meet(Range::ALL), Meeting::Overlap(Range::ALL));
        assert_eq!(
            Range::new(-inf, 1.0).meet(Range::new(0.0, inf)),
            Meeting::Overlap(Range::new(0.0, 1.0))
        );
        assert_eq!(
            Range::new(0.0, inf).meet(Range::new(-inf, 0.0)),
            Meeting::Touch(Range::point(0.0))
        );
        assert_eq!(Range::new(1.0, inf).meet(Range::new(-inf, 0.0)), Meeting::Apart);
    }

    #[test]
    fn overlap_and_the_exact_meet_are_readings_of_the_meeting() {
        // The special cases against the general one, over pairs from an overlap to apart.
        let step = parameter_resolution_at(1.0);
        let range = Range::new(0.0, 1.0);
        for start in [
            0.5,
            1.0 - 2.0 * step,
            1.0 - 0.5 * step,
            1.0,
            1.0 + 0.5 * step,
            1.0 + 2.0 * step,
            3.0,
        ] {
            let other = Range::new(start, 4.0);
            let (lo, hi) = range.inner_ends(other);
            match range.meet(other) {
                Meeting::Overlap(part) => {
                    assert_eq!(range.overlap(other), Some(part), "{start}");
                    assert_eq!(range.meet_exact(other), Some(part), "{start}");
                }
                Meeting::Touch(part) => {
                    assert_eq!(range.overlap(other), None, "{start}");
                    assert_eq!(range.meet_exact(other), (lo <= hi).then_some(part), "{start}");
                }
                Meeting::Apart => {
                    assert_eq!(range.overlap(other), None, "{start}");
                    assert_eq!(range.meet_exact(other), None, "{start}");
                }
            }
        }
    }

    #[test]
    fn the_largest_magnitude_is_that_of_the_outer_end() {
        assert_eq!(Range::new(-3.0, 1.0).largest_magnitude(), 3.0);
        assert_eq!(Range::new(1.0, 2.0).largest_magnitude(), 2.0);
        assert_eq!(Range::new(-1.0, f64::INFINITY).largest_magnitude(), f64::INFINITY);
    }
}
