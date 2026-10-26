//! Parameters in periodic directions: unrolling an angle next to a reference, testing whether a range contains an
//! angle, and the spans of an angle parameter.
//!
//! A periodic parameter is unbounded (see the crate documentation): u and u + P name the same point, and whoever
//! creates parameters picks the representative next to the previous one instead of reducing into [0, P).

use std::f64::consts::{FRAC_PI_2, TAU};

/// The representative of `value` modulo `period` that lies nearest to `near`: `value + k · period` with the integer
/// k that minimizes the distance (ties rounded away from zero).
///
/// # Preconditions
/// `period` > 0; all arguments are finite.
///
/// # Cost
/// O(1).
pub fn unroll(value: f64, near: f64, period: f64) -> f64 {
    assert!(period > 0.0, "a period is positive, got {period}");
    value + period * ((near - value) / period).round()
}

/// True if some representative `angle + 2π·k` lies in [t0, t1].
///
/// # Preconditions
/// t0 ≤ t1; `angle` is finite.
///
/// # Cost
/// O(1).
pub fn contains_angle(t0: f64, t1: f64, angle: f64) -> bool {
    assert!(t0 <= t1, "a range runs upwards, got [{t0}, {t1}]");
    if t1 - t0 >= TAU {
        return true;
    }
    let first = angle + TAU * ((t0 - angle) / TAU).ceil();
    first <= t1
}

/// The spans of an angle parameter over [t0, t1]: the multiples of a quarter period strictly inside, with t0 and t1,
/// ascending.
///
/// # Preconditions
/// t0 ≤ t1, both finite.
///
/// # Cost
/// O(number of quarters in the range), one allocation.
pub(crate) fn angle_spans(t0: f64, t1: f64) -> Vec<f64> {
    assert!(
        t0 <= t1 && t0.is_finite() && t1.is_finite(),
        "the spans of an angle need a finite range, got [{t0}, {t1}]"
    );
    let mut spans = vec![t0];
    let mut k = (t0 / FRAC_PI_2).floor() + 1.0;
    loop {
        let boundary = k * FRAC_PI_2;
        if boundary >= t1 {
            break;
        }
        if boundary > t0 {
            spans.push(boundary);
        }
        k += 1.0;
    }
    if t1 > t0 {
        spans.push(t1);
    }
    spans
}

/// The spans of a parameter that is an arc length: the whole range, one span.
pub(crate) fn single_span(t0: f64, t1: f64) -> Vec<f64> {
    assert!(t0 <= t1, "a range runs upwards, got [{t0}, {t1}]");
    if t1 > t0 { vec![t0, t1] } else { vec![t0] }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;

    #[test]
    fn unroll_picks_the_nearest_representative() {
        assert!((unroll(0.1, TAU, TAU) - (TAU + 0.1)).abs() < 1e-15);
        assert!((unroll(6.2, 0.0, TAU) - (6.2 - TAU)).abs() < 1e-15);
        assert_eq!(unroll(1.0, 1.2, TAU), 1.0);
        assert!((unroll(-3.0, 10.0 * PI, TAU) - (-3.0 + 5.0 * TAU)).abs() < 1e-12);
    }

    #[test]
    fn contains_angle_handles_every_representative() {
        assert!(contains_angle(4.0, 8.0, 0.5 + TAU - TAU));
        assert!(contains_angle(-1.0, 1.0, TAU));
        assert!(!contains_angle(0.5, 1.0, 2.0));
        assert!(contains_angle(0.0, 7.0, 100.0));
        assert!(contains_angle(1.0, 1.0, 1.0 + TAU));
    }

    #[test]
    fn angle_spans_are_quarters_with_the_ends() {
        let spans = angle_spans(0.0, PI);
        assert_eq!(spans, vec![0.0, FRAC_PI_2, PI]);
        let spans = angle_spans(0.1, 0.2);
        assert_eq!(spans, vec![0.1, 0.2]);
        let spans = angle_spans(-0.1, TAU);
        assert_eq!(spans.len(), 6);
        assert_eq!(spans[0], -0.1);
        assert_eq!(spans[1], 0.0);
        assert_eq!(*spans.last().expect("the end is a boundary"), TAU);
        assert_eq!(angle_spans(1.0, 1.0), vec![1.0]);
    }

    #[test]
    fn single_span_is_the_range() {
        assert_eq!(single_span(-1.0, 2.0), vec![-1.0, 2.0]);
        assert_eq!(single_span(2.0, 2.0), vec![2.0]);
    }
}
