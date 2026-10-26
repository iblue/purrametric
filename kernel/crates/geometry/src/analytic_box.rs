//! Ranges of coordinates for the boxes of the analytic types, in closed form.
//!
//! Every analytic box is assembled per coordinate of space from two kinds of pieces: a conic arc c + p·cos t + q·sin t
//! over a range of t (a circle or an ellipse, also the rim of a surface of revolution), and a straight piece f·[a, b]
//! along a direction (the line of a cylinder, a plane spanned by two axes). Unbounded ranges are allowed for the
//! straight pieces; a zero factor contributes nothing even over an infinite range.

use std::f64::consts::{PI, TAU};

use pm_numerics::{Box2, Box3, Vec2, Vec3, atan2, hypot, sin_cos};

use crate::periodic::contains_angle;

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
            lo: self.lo.min(other.lo),
            hi: self.hi.max(other.hi),
        }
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
    if factor == 0.0 {
        return Range::point(0.0);
    }
    let (x, y) = (a * factor, b * factor);
    Range {
        lo: x.min(y),
        hi: x.max(y),
    }
}

/// The values of c + p·cos t + q·sin t for t in [t0, t1], exact: the ends and, where the range contains them, the
/// extremes c ± √(p² + q²) at t = atan2(q, p) and t + π. A range of a full period or more, also an unbounded one,
/// gives both extremes.
///
/// # Preconditions
/// t0 ≤ t1.
///
/// # Cost
/// O(1): two evaluations of sine and cosine and one `atan2`.
pub(crate) fn conic_range(c: f64, p: f64, q: f64, t0: f64, t1: f64) -> Range {
    let amplitude = hypot(p, q);
    if amplitude == 0.0 {
        return Range::point(c);
    }
    if t1 - t0 >= TAU {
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
    if contains_angle(t0, t1, top) {
        range.hi = c + amplitude;
    }
    if contains_angle(t0, t1, top + PI) {
        range.lo = c - amplitude;
    }
    range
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

/// The box of the conic arc `center + cos t · p + sin t · q` over [t0, t1] in space, exact.
///
/// # Preconditions
/// t0 ≤ t1.
pub(crate) fn conic_box3(center: Vec3, p: Vec3, q: Vec3, t0: f64, t1: f64) -> [Range; 3] {
    std::array::from_fn(|k| conic_range(center.component(k), p.component(k), q.component(k), t0, t1))
}

/// The coordinate ranges of the segment `origin + s · direction` for s in [a, b], also unbounded.
pub(crate) fn segment3(origin: Vec3, direction: Vec3, a: f64, b: f64) -> [Range; 3] {
    std::array::from_fn(|k| Range::point(origin.component(k)).plus(scaled(a, b, direction.component(k))))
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
}
