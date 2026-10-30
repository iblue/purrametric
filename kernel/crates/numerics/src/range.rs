//! Ranges of parameters and where a parameter lies against one: before it, within it (its ends included, with the
//! parameter resolution), or beyond it. The one place of that rule for every range of a curve, an edge or a span.

use crate::accuracy::compare_parameters;
use crate::compare::{Comparison, compare_exact};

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

/// A closed range [t0, t1] of parameters, e.g. that of an edge on its curve.
///
/// # Invariants
/// t0 ≤ t1, neither is NaN (an end may be infinite, the open end of an unbounded range); established by
/// [`Range::new`].
///
/// # Cost
/// 16 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Range {
    t0: f64,
    t1: f64,
}

impl Range {
    /// The range [t0, t1].
    ///
    /// # Preconditions
    /// `t0` and `t1` are not NaN; t0 ≤ t1.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn new(t0: f64, t1: f64) -> Range {
        assert!(
            compare_exact(
                t0,
                t1,
                "the order of the ends is the invariant of the range, checked as given"
            ) != std::cmp::Ordering::Greater,
            "a range runs from its start to its end, got [{t0}, {t1}]"
        );
        Range { t0, t1 }
    }

    /// The start of the range.
    #[inline]
    pub fn t0(self) -> f64 {
        self.t0
    }

    /// The end of the range.
    #[inline]
    pub fn t1(self) -> f64 {
        self.t1
    }

    /// Where the parameter `t` lies against the range: `Before` where it lies before t0 by more than the parameter
    /// resolution ([`compare_parameters`] is `Less`), `Beyond` where it lies beyond t1 alike, `Within` otherwise (the
    /// interior and both ends within their resolution). On a range shorter than the resolution a parameter may be
    /// within one end and outside the other; it is `Within`.
    ///
    /// # Preconditions
    /// `t` is not NaN.
    ///
    /// # Cost
    /// O(1), two comparisons of parameters.
    #[inline]
    pub fn holds(self, t: f64) -> Placement {
        match (compare_parameters(t, self.t0), compare_parameters(t, self.t1)) {
            (Comparison::Less, _) => Placement::Before,
            (_, Comparison::Greater) => Placement::Beyond,
            (Comparison::Within | Comparison::Greater, Comparison::Less | Comparison::Within) => Placement::Within,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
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
            let expected = if compare_parameters(t, range.t0()) == Comparison::Less {
                Placement::Before
            } else if compare_parameters(t, range.t1()) == Comparison::Greater {
                Placement::Beyond
            } else {
                Placement::Within
            };
            assert_eq!(range.holds(t), expected, "{t}");
        }
    }

    #[test]
    fn an_unbounded_range_holds_every_finite_parameter() {
        let line = Range::new(f64::NEG_INFINITY, f64::INFINITY);
        for t in [-1e300, 0.0, 1e300, f64::INFINITY] {
            assert_eq!(line.holds(t), Placement::Within, "{t}");
        }
        assert_eq!(Range::new(0.0, f64::INFINITY).holds(-1.0), Placement::Before);
    }

    #[test]
    #[should_panic(expected = "a range runs from its start to its end, got [1, 0]")]
    fn a_range_backwards_is_a_bug() {
        let _ = Range::new(1.0, 0.0);
    }
}
