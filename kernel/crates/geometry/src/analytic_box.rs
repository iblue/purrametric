//! Ranges of coordinates for the boxes of the analytic types, in closed form.
//!
//! Every analytic box is assembled per coordinate of space from two kinds of pieces: a conic arc c + p·cos t + q·sin t
//! over a range of t (a circle or an ellipse, also the rim of a surface of revolution), and a straight piece f·[a, b]
//! along a direction (the line of a cylinder, a plane spanned by two axes). Unbounded ranges are allowed for the
//! straight pieces; a zero factor contributes nothing even over an infinite range.

use std::f64::consts::{PI, TAU};

use std::cmp::Ordering;

use pm_numerics::{Box2, Box3, Vec2, Vec3, atan2, compare_exact, larger_exact, sin_cos, smaller_exact};

use crate::periodic::{contains_angle, covers_period};

/// A closed interval [lo, hi] of one coordinate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Range {
    pub(crate) lo: f64,
    pub(crate) hi: f64,
}

impl Range {
    /// The interval containing exactly `value`.
    pub(crate) fn point(value: f64) -> Range {
        Range { lo: value, hi: value }
    }

    /// The interval of every number.
    pub(crate) const ALL: Range = Range {
        lo: f64::NEG_INFINITY,
        hi: f64::INFINITY,
    };

    /// The smallest interval containing both.
    pub(crate) fn union(self, other: Range) -> Range {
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

    /// The largest absolute value of the numbers in the interval: max(|lo|, |hi|), e.g. the bound of a factor whose
    /// values range over it.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn largest_magnitude(self) -> f64 {
        larger_exact(
            self.lo.abs(),
            self.hi.abs(),
            "magnitudes of the ends of one range, the larger of which bounds it; a tie changes nothing",
        )
    }

    /// The Minkowski sum, {a + b}.
    pub(crate) fn plus(self, other: Range) -> Range {
        Range {
            lo: self.lo + other.lo,
            hi: self.hi + other.hi,
        }
    }
}

/// The values of `factor · s` for s in [a, b]. A zero factor gives exactly 0, also for an unbounded range (where the
/// product would be NaN).
pub(crate) fn scaled(a: f64, b: f64, factor: f64) -> Range {
    if compare_exact(
        factor,
        0.0,
        "a factor as given: exactly 0 contributes nothing, any other is a product, also of an unbounded range",
    ) == Ordering::Equal
    {
        return Range::point(0.0);
    }
    let (x, y) = (a * factor, b * factor);
    Range {
        lo: smaller_exact(
            x,
            y,
            "ends of a scaled range in either order, ordered; a tie changes nothing",
        ),
        hi: larger_exact(
            x,
            y,
            "ends of a scaled range in either order, ordered; a tie changes nothing",
        ),
    }
}

/// The values of c + p·cos t + q·sin t for t in [t0, t1], exact up to rounding: the ends and, where the range contains
/// them, the extremes c ± √(p² + q²) at t = atan2(q, p) and t + π; the range contains the rounded values of both. A
/// range that covers a period ([`covers_period`], within the parameter resolution), also an unbounded one, gives both
/// extremes.
///
/// # Preconditions
/// t0 ≤ t1.
///
/// # Cost
/// O(1): two evaluations of sine and cosine and one `atan2`.
pub(crate) fn conic_range(c: f64, p: f64, q: f64, t0: f64, t1: f64) -> Range {
    let amplitude = Vec2::new(p, q).length();
    if compare_exact(
        amplitude,
        0.0,
        "a length as computed: only 0 leaves the arc a point, any other has its extremes",
    ) == Ordering::Equal
    {
        return Range::point(c);
    }
    if covers_period(t0, t1, TAU) {
        return Range {
            lo: c - amplitude,
            hi: c + amplitude,
        };
    }
    let value = |t: f64| {
        let (s, co) = sin_cos(t);
        c + p * co + q * s
    };
    let mut range = Range::point(value(t0)).union(Range::point(value(t1)));
    let top = atan2(q, p);
    // The extremes widen the range of the ends, never narrow it: near an extreme the rounded value at an end may lie
    // an ulp beyond the rounded extreme, and the range must contain both.
    if contains_angle(t0, t1, top) {
        range.hi = larger_exact(
            range.hi,
            c + amplitude,
            "the value at an end and the extreme, the larger of which bounds the range; a tie changes nothing",
        );
    }
    if contains_angle(t0, t1, top + PI) {
        range.lo = smaller_exact(
            range.lo,
            c - amplitude,
            "the value at an end and the extreme, the smaller of which bounds the range; a tie changes nothing",
        );
    }
    range
}

/// The largest absolute value of each coordinate of the derivative of the conic arc c + cos t · p + sin t · q over
/// [t0, t1], exact up to rounding: the derivative −sin t · p + cos t · q is the arc cos t · q + sin t · (−p) about the
/// origin, whose coordinates range as [`conic_range`] gives them. In space or in the parameter plane (N = 3 or 2) or
/// for a single coordinate (N = 1).
///
/// # Preconditions
/// t0 ≤ t1.
///
/// # Cost
/// O(N), as N calls of [`conic_range`].
pub(crate) fn conic_derivative_extent<const N: usize>(
    p: impl Into<[f64; N]>,
    q: impl Into<[f64; N]>,
    t0: f64,
    t1: f64,
) -> [f64; N] {
    let (p, q) = (p.into(), q.into());
    std::array::from_fn(|k| conic_range(0.0, q[k], -p[k], t0, t1).largest_magnitude())
}

/// The box of the coordinate ranges of space.
///
/// # Preconditions
/// Every range is non-empty.
pub(crate) fn box3(ranges: [Range; 3]) -> Box3 {
    Box3::new(
        Vec3::new(ranges[0].lo, ranges[1].lo, ranges[2].lo),
        Vec3::new(ranges[0].hi, ranges[1].hi, ranges[2].hi),
    )
}

/// The box of the coordinate ranges of the plane.
///
/// # Preconditions
/// Every range is non-empty.
pub(crate) fn box2(ranges: [Range; 2]) -> Box2 {
    Box2::new(
        Vec2::new(ranges[0].lo, ranges[1].lo),
        Vec2::new(ranges[0].hi, ranges[1].hi),
    )
}

/// The coordinate ranges of the conic arc `center + cos t · p + sin t · q` over [t0, t1], exact; in space or in the
/// parameter plane (N = 3 or 2, from the type of the vectors).
///
/// # Preconditions
/// t0 ≤ t1.
pub(crate) fn conic_box<const N: usize>(
    center: impl Into<[f64; N]>,
    p: impl Into<[f64; N]>,
    q: impl Into<[f64; N]>,
    t0: f64,
    t1: f64,
) -> [Range; N] {
    let (center, p, q) = (center.into(), p.into(), q.into());
    std::array::from_fn(|k| conic_range(center[k], p[k], q[k], t0, t1))
}

/// The coordinate ranges of the segment `origin + s · direction` for s in [a, b], also unbounded; in space or in the
/// parameter plane (N = 3 or 2, from the type of the vectors).
pub(crate) fn segment<const N: usize>(
    origin: impl Into<[f64; N]>,
    direction: impl Into<[f64; N]>,
    a: f64,
    b: f64,
) -> [Range; N] {
    let (origin, direction) = (origin.into(), direction.into());
    std::array::from_fn(|k| Range::point(origin[k]).plus(scaled(a, b, direction[k])))
}

/// The coordinate ranges of the segment `direction · s` for s in [a, b] (without an origin), also unbounded.
pub(crate) fn sweep3(direction: Vec3, a: f64, b: f64) -> [Range; 3] {
    std::array::from_fn(|k| scaled(a, b, direction.component(k)))
}

/// The componentwise Minkowski sum of two sets of coordinate ranges.
pub(crate) fn plus3(a: [Range; 3], b: [Range; 3]) -> [Range; 3] {
    std::array::from_fn(|k| a[k].plus(b[k]))
}

/// The componentwise union of two sets of coordinate ranges.
pub(crate) fn union3(a: [Range; 3], b: [Range; 3]) -> [Range; 3] {
    std::array::from_fn(|k| a[k].union(b[k]))
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use super::*;

    #[test]
    fn scaled_ignores_a_zero_factor_on_an_unbounded_range() {
        assert_eq!(scaled(f64::NEG_INFINITY, f64::INFINITY, 0.0), Range::point(0.0));
        assert_eq!(scaled(1.0, 2.0, -3.0), Range { lo: -6.0, hi: -3.0 });
        assert_eq!(
            scaled(0.0, f64::INFINITY, 2.0),
            Range {
                lo: 0.0,
                hi: f64::INFINITY
            }
        );
    }

    #[test]
    fn conic_range_finds_the_extremes_inside_the_range() {
        let full = conic_range(1.0, 2.0, 0.0, 0.0, TAU);
        assert_eq!(full, Range { lo: -1.0, hi: 3.0 });
        let quarter = conic_range(0.0, 1.0, 0.0, 0.0, FRAC_PI_2);
        assert!((quarter.lo - 0.0).abs() < 1e-15 && quarter.hi == 1.0);
        let around = conic_range(0.0, 0.0, 1.0, 1.0, 2.0);
        assert_eq!(around.hi, 1.0);
        let unbounded = conic_range(0.0, 1.0, 1.0, f64::NEG_INFINITY, f64::INFINITY);
        assert!((unbounded.hi - std::f64::consts::SQRT_2).abs() < 1e-15);
    }

    #[test]
    fn conic_range_contains_sampled_values() {
        let (c, p, q, t0, t1) = (0.3, -1.5, 0.7, -2.0, 1.1);
        let range = conic_range(c, p, q, t0, t1);
        for i in 0..=100 {
            let t = t0 + (t1 - t0) * i as f64 / 100.0;
            let (s, co) = sin_cos(t);
            let value = c + p * co + q * s;
            assert!(range.lo <= value + 1e-15 && value <= range.hi + 1e-15);
        }
    }

    /// A short arc around an extreme: its ends, rounded, may lie beyond the extreme c ± √(p² + q²), rounded the other
    /// way. The range still contains them, so it is never inverted.
    #[test]
    fn conic_range_around_an_extreme_contains_its_rounded_ends() {
        /// The half width of the arcs around the extremes: so short that the ends round to the extreme itself.
        const HALF_WIDTH: f64 = 1e-9;
        /// How many directions (p, q) the test tries around the circle.
        const DIRECTIONS: u32 = 2000;
        let mut beyond = 0;
        for i in 0..DIRECTIONS {
            let (s, co) = sin_cos(TAU * f64::from(i) / f64::from(DIRECTIONS));
            // The centre of an arc of a part of the library whose box came out inverted.
            let (c, p, q) = (62.49878635493967, 3.1 * co, 3.1 * s);
            let top = atan2(q, p);
            for t in [top, top + PI] {
                let range = conic_range(c, p, q, t - HALF_WIDTH, t + HALF_WIDTH);
                assert!(range.lo <= range.hi, "{range:?}");
                for end in [t - HALF_WIDTH, t + HALF_WIDTH] {
                    let (s, co) = sin_cos(end);
                    let value = c + p * co + q * s;
                    assert!(range.lo <= value && value <= range.hi, "{value} outside {range:?}");
                    beyond += usize::from(value > c + Vec2::new(p, q).length());
                }
            }
        }
        assert!(
            beyond > 0,
            "an end rounds beyond the extreme, the case the test is about"
        );
    }

    #[test]
    fn conic_box_takes_its_dimension_from_the_vectors() {
        let (t0, t1) = (-0.4, 2.0);
        let planar = conic_box(Vec2::new(1.0, 2.0), Vec2::new(3.0, 0.5), Vec2::new(-0.5, 2.0), t0, t1);
        let spatial = conic_box(
            Vec3::new(1.0, 2.0, 7.0),
            Vec3::new(3.0, 0.5, 0.0),
            Vec3::new(-0.5, 2.0, 0.0),
            t0,
            t1,
        );
        assert_eq!(planar[..], spatial[..2]);
        assert_eq!(spatial[2], Range::point(7.0));
        assert_eq!(planar[0], conic_range(1.0, 3.0, -0.5, t0, t1));
    }

    #[test]
    fn segment_takes_its_dimension_from_the_vectors() {
        let planar = segment(Vec2::new(1.0, 2.0), Vec2::new(-2.0, 0.5), 1.0, 3.0);
        assert_eq!(planar, [Range { lo: -5.0, hi: -1.0 }, Range { lo: 2.5, hi: 3.5 }]);
        let spatial = segment(Vec3::new(1.0, 2.0, 0.0), Vec3::new(-2.0, 0.5, 0.0), 1.0, 3.0);
        assert_eq!(spatial[..2], planar[..]);
        let unbounded = segment(Vec2::ZERO, Vec2::new(0.0, 1.0), f64::NEG_INFINITY, 0.0);
        assert_eq!(
            unbounded,
            [
                Range::point(0.0),
                Range {
                    lo: f64::NEG_INFINITY,
                    hi: 0.0
                }
            ]
        );
    }

    #[test]
    fn the_extent_of_the_derivative_of_an_arc_is_that_of_sampled_derivatives() {
        let (p, q) = ([2.0, -1.0, 0.5], [0.3, 1.5, -2.0]);
        for (t0, t1) in [(0.0, 0.5), (-1.0, 2.5), (0.0, 7.0)] {
            let extent = conic_derivative_extent(p, q, t0, t1);
            let mut sampled = [0.0_f64; 3];
            for k in 0..=1000 {
                let t = t0 + (t1 - t0) * k as f64 / 1000.0;
                let (s, c) = sin_cos(t);
                for i in 0..3 {
                    sampled[i] = sampled[i].max((-s * p[i] + c * q[i]).abs());
                }
            }
            for i in 0..3 {
                assert!(extent[i] >= sampled[i] - 1e-15, "{extent:?} against {sampled:?}");
                assert!(extent[i] <= sampled[i] * (1.0 + 1e-5), "{extent:?} against {sampled:?}");
            }
        }
    }
}
