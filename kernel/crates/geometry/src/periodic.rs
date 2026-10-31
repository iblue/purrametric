//! Parameters in periodic directions: unrolling a value next to a reference, the representative of a value at either
//! end of a range, the periods at which two ranges meet, clamping a value into a range across the period, testing
//! whether a range covers a whole period or contains an angle, and the spans of an angle parameter. Every reduction of
//! a periodic value in the kernel goes through these functions.
//!
//! A periodic parameter is unbounded (see the crate documentation): u and u + P name the same point, and whoever
//! creates parameters picks the representative next to the previous one instead of reducing into [0, P).

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, TAU};

use pm_numerics::{
    Comparison, Range, clamp_exact, compare_exact, compare_parameters, is_finite_range, is_sliver, larger_exact,
};

/// The representative of `value` modulo `period` that lies nearest to `near`: `value + k · period` with the integer
/// k that minimizes the distance (ties rounded away from zero).
///
/// # Preconditions
/// `period` > 0; all arguments are finite.
///
/// # Cost
/// O(1).
pub fn unroll(value: f64, near: f64, period: f64) -> f64 {
    value + period * periods_between(value, near, period)
}

/// The whole number of periods nearest to `to − from` (ties rounded away from zero): how often a periodic value
/// wound from `from` to `to`, or the shift that brings `from` next to `to`.
///
/// # Preconditions
/// `period` > 0; all arguments are finite.
///
/// # Cost
/// O(1).
pub fn periods_between(from: f64, to: f64, period: f64) -> f64 {
    assert!(
        compare_exact(period, 0.0, "a period as given, checked as the precondition") == Ordering::Greater,
        "a period is positive, got {period}"
    );
    ((to - from) / period).round()
}

/// The smallest representative `value + k · period` that is at least `lo`, in [lo, lo + period), e.g. an angle in
/// [0, 2π) for `lo` = 0. Never below `lo`, and `lo` itself where rounding would put it at `lo + period`, the same
/// point one period on.
///
/// # Preconditions
/// `period` > 0; all arguments are finite.
///
/// # Cost
/// O(1).
pub fn representative_from(value: f64, lo: f64, period: f64) -> f64 {
    let r = larger_exact(
        value + period * periods_from(value, lo, period),
        lo,
        "a representative and the start of its range, below which only rounding puts it; a tie changes nothing",
    );
    if compare_exact(
        r,
        lo + period,
        "a representative at the end of its period by rounding is the start, one period on",
    ) == Ordering::Less
    {
        r
    } else {
        lo
    }
}

/// The whole number of periods that brings `value` to its smallest representative at or above `lo`: ⌈(lo − value) /
/// period⌉, e.g. the shift that moves a parameter into [0, P) for `lo` = 0.
///
/// # Preconditions
/// `period` > 0; all arguments are finite.
///
/// # Cost
/// O(1).
pub fn periods_from(value: f64, lo: f64, period: f64) -> f64 {
    assert!(
        compare_exact(period, 0.0, "a period as given, checked as the precondition") == Ordering::Greater,
        "a period is positive, got {period}"
    );
    ((lo - value) / period).ceil()
}

/// The largest representative `value + k · period` that is at most `hi`, e.g. an angle in (0, 2π] for `hi` = 2π or
/// in (−π, π] for `hi` = π.
///
/// # Preconditions
/// `period` > 0; all arguments are finite.
///
/// # Cost
/// O(1).
pub fn representative_up_to(value: f64, hi: f64, period: f64) -> f64 {
    value + period * periods_up_to(value, hi, period)
}

/// The whole number of periods that brings `value` to its largest representative at or below `hi`: ⌊(hi − value) /
/// period⌋.
///
/// # Preconditions
/// `period` > 0; all arguments are finite.
///
/// # Cost
/// O(1).
pub fn periods_up_to(value: f64, hi: f64, period: f64) -> f64 {
    assert!(
        compare_exact(period, 0.0, "a period as given, checked as the precondition") == Ordering::Greater,
        "a period is positive, got {period}"
    );
    ((hi - value) / period).floor()
}

/// The multiples k of `period` at which `moved`, shifted by k periods, meets `target`, ascending; without a period 0
/// if the two meet, otherwise none. The ranges are closed and taken exactly, so a touch counts as a meeting: they are
/// typically bounds of enclosing boxes, and a candidate too many costs a test where one too few loses a hit.
///
/// Decision: two [`Range`]s, not pairs of numbers, which would also take the ends of an empty box. A range is never
/// empty, so whoever holds a box that may be empty answers for it. Rejected: reading the ends +∞ and −∞ of such a box
/// through the saturation of a cast to an integer, a meaning that no type states.
///
/// # Preconditions
/// `period`, if given, is positive, and then both ranges are finite.
///
/// # Cost
/// O(1).
pub fn periods_meeting(moved: Range, target: Range, period: Option<f64>) -> std::ops::Range<i64> {
    match period {
        Some(p) => {
            assert!(
                is_finite_range(moved.lo(), moved.hi()) && is_finite_range(target.lo(), target.hi()),
                "periods are counted between finite ranges, got {moved:?} and {target:?}"
            );
            let first = periods_from(moved.hi(), target.lo(), p) as i64;
            let last = periods_up_to(moved.lo(), target.hi(), p) as i64;
            first..last + 1
        }
        None if moved.meet_exact(target).is_some() => 0..1,
        None => 0..0,
    }
}

/// The representative of `value` in [lo, hi]: with a period the first one from `lo` on ([`representative_from`]),
/// without one or with an unbounded `lo` `value` itself; empty if it does not lie in the range.
///
/// # Preconditions
/// `period`, if given, is positive; `value` is finite.
///
/// # Cost
/// O(1).
pub fn representative_in(value: f64, lo: f64, hi: f64, period: Option<f64>) -> Option<f64> {
    let candidate = match period {
        Some(p) if lo.is_finite() => representative_from(value, lo, p),
        _ => value,
    };
    // The contract is exact: a representative returned lies in the range as given.
    let inside = compare_exact(
        lo,
        candidate,
        "a representative in a range as given, the contract of the function",
    ) != Ordering::Greater
        && compare_exact(
            candidate,
            hi,
            "a representative in a range as given, the contract of the function",
        ) != Ordering::Greater;
    inside.then_some(candidate)
}

/// The representative of `value` in [lo, hi] if one lies there ([`representative_in`]); otherwise the end of the
/// range nearer to `value`: with a period measured across it, to the nearest representatives on both sides (on a tie
/// `hi`), without one `value` clamped.
///
/// # Preconditions
/// lo ≤ hi; `period`, if given, is positive, and then the range is finite; `value` is finite.
///
/// # Cost
/// O(1).
pub fn clamp_periodic(value: f64, lo: f64, hi: f64, period: Option<f64>) -> f64 {
    assert!(
        compare_exact(lo, hi, "the ends of a range as given, checked as the precondition") != Ordering::Greater,
        "a range runs upwards, got [{lo}, {hi}]"
    );
    if let Some(inside) = representative_in(value, lo, hi, period) {
        return inside;
    }
    match period {
        Some(p) => {
            assert!(
                is_finite_range(lo, hi),
                "a periodic value is clamped to a finite range, got [{lo}, {hi}]"
            );
            let above = representative_from(value, lo, p);
            match compare_exact(
                above - hi,
                lo + p - above,
                "the distances to the ends of the range, the nearer of which is taken: on a tie `hi`, as either is as \
                 near",
            ) {
                Ordering::Less | Ordering::Equal => hi,
                Ordering::Greater => lo,
            }
        }
        None => clamp_exact(
            value,
            lo,
            hi,
            "a value clamped into its range as given, the contract of the function",
        ),
    }
}

/// True if the range [lo, hi] of a periodic parameter covers a whole period, so that it bounds nothing in that
/// direction: an end is unbounded, or `hi` reaches `lo + period` within the parameter resolution
/// ([`pm_numerics::same_parameter`]).
///
/// Decision: within the parameter resolution, not by hi − lo ≥ period. A range of one period is built as
/// [lo, lo + P], and its width rounds below P where lo is not a multiple of it: from lo = 5.542037194078969 the width
/// of [lo, lo + 2π] is one unit of rounding below 2π. Taken for a bounded range, the face of a whole sphere was cut
/// at lo, and a loop around its axis that was traced from a seed on lo ended there one way and came back to the seed
/// the other way. Rejected: lo + P ≤ hi exactly, which holds for a range built from lo but not for one built from hi,
/// [hi − P, hi].
///
/// # Preconditions
/// `period` > 0; `lo` and `hi` are not NaN.
///
/// # Cost
/// O(1).
pub fn covers_period(lo: f64, hi: f64, period: f64) -> bool {
    assert!(
        compare_exact(period, 0.0, "a period as given, checked as the precondition") == Ordering::Greater,
        "a period is positive, got {period}"
    );
    assert!(!lo.is_nan() && !hi.is_nan(), "a range has ends, got [{lo}, {hi}]");
    if !(lo.is_finite() && hi.is_finite()) {
        return true;
    }
    let end = lo + period;
    match compare_parameters(hi, end) {
        Comparison::Within | Comparison::Greater => true,
        Comparison::Less => false,
    }
}

/// The part of one period that the range [lo, hi] of a periodic parameter leaves free: lo + period − hi, none where
/// the range covers the period ([`covers_period`]). E.g. the gap of a closed curve between the ends of an edge on it,
/// which the extensions beyond both ends share.
///
/// # Preconditions
/// `period` > 0; lo ≤ hi, both finite.
///
/// # Cost
/// O(1).
pub fn rest_of_period(lo: f64, hi: f64, period: f64) -> f64 {
    assert!(
        compare_exact(lo, hi, "the ends of a range as given, checked as the precondition") != Ordering::Greater
            && is_finite_range(lo, hi),
        "a range runs upwards and is finite, got [{lo}, {hi}]"
    );
    if covers_period(lo, hi, period) {
        return 0.0;
    }
    lo + period - hi
}

/// True if some representative `angle + 2π·k` lies in [t0, t1], its ends within the parameter resolution; every one
/// where the range covers the period ([`covers_period`]).
///
/// # Preconditions
/// t0 ≤ t1; `angle` is finite.
///
/// # Cost
/// O(1).
pub fn contains_angle(t0: f64, t1: f64, angle: f64) -> bool {
    assert!(
        compare_exact(t0, t1, "the ends of a range as given, checked as the precondition") != Ordering::Greater,
        "a range runs upwards, got [{t0}, {t1}]"
    );
    if covers_period(t0, t1, TAU) {
        return true;
    }
    // The representative from t0 lies at or after it; within the parameter resolution of t1 it lies on the end.
    match compare_parameters(representative_from(angle, t0, TAU), t1) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// The width of a span of an angle: a quarter period, so that a circle has four spans, as many as its extremes per
/// axis.
pub(crate) const ANGLE_SPAN: f64 = FRAC_PI_2;

/// The span of an angle that contains t: the quarter period from a multiple of [`ANGLE_SPAN`] at or below t.
pub(crate) fn angle_span_at(t: f64) -> (f64, f64) {
    let k = (t / ANGLE_SPAN).floor();
    (k * ANGLE_SPAN, (k + 1.0) * ANGLE_SPAN)
}

/// The single span of a curve without spans of its own: the whole parameter line.
pub(crate) const WHOLE_SPAN: (f64, f64) = (f64::NEG_INFINITY, f64::INFINITY);

/// The spans of an angle parameter over [t0, t1]: the multiples of a quarter period strictly inside, with t0 and t1,
/// ascending. A multiple equal to an end within the parameter resolution is left out: an end computed a few units of
/// rounding beside a quarter (e.g. a projection onto the circle) would otherwise give a span without length, on which
/// a fit or a quadrature cannot converge.
///
/// # Preconditions
/// t0 ≤ t1, both finite.
///
/// # Cost
/// O(number of quarters in the range), one allocation.
pub(crate) fn angle_spans(t0: f64, t1: f64) -> Vec<f64> {
    assert!(
        is_finite_range(t0, t1),
        "the spans of an angle need a finite range, got [{t0}, {t1}]"
    );
    let mut spans = vec![t0];
    let mut k = (t0 / ANGLE_SPAN).floor() + 1.0;
    loop {
        let boundary = k * ANGLE_SPAN;
        if compare_exact(
            boundary,
            t1,
            "a multiple of a quarter at or after the end ends the spans; a sliver is below",
        ) != Ordering::Less
        {
            break;
        }
        let after_start = compare_exact(
            boundary,
            t0,
            "the first multiple of a quarter after the start, but by rounding",
        ) == Ordering::Greater;
        if after_start && !is_sliver(t0, boundary) && !is_sliver(boundary, t1) {
            spans.push(boundary);
        }
        k += 1.0;
    }
    if compare_exact(
        t1,
        t0,
        "the ends of a range as given: one of no width is a single place",
    ) == Ordering::Greater
    {
        spans.push(t1);
    }
    spans
}

/// The spans of a parameter that is an arc length: the whole range, one span.
pub(crate) fn single_span(t0: f64, t1: f64) -> Vec<f64> {
    assert!(
        compare_exact(t0, t1, "the ends of a range as given, checked as the precondition") != Ordering::Greater,
        "a range runs upwards, got [{t0}, {t1}]"
    );
    if compare_exact(
        t1,
        t0,
        "the ends of a range as given: one of no width is a single place",
    ) == Ordering::Greater
    {
        vec![t0, t1]
    } else {
        vec![t0]
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_numerics::parameter_resolution_at;

    use super::*;

    #[test]
    fn unroll_picks_the_nearest_representative() {
        assert!((unroll(0.1, TAU, TAU) - (TAU + 0.1)).abs() < 1e-15);
        assert!((unroll(6.2, 0.0, TAU) - (6.2 - TAU)).abs() < 1e-15);
        assert_eq!(unroll(1.0, 1.2, TAU), 1.0);
        assert!((unroll(-3.0, 10.0 * PI, TAU) - (-3.0 + 5.0 * TAU)).abs() < 1e-12);
    }

    #[test]
    fn a_range_covers_a_period_when_it_reaches_one_period_on_within_the_resolution() {
        // One period built from lo: its width rounds one unit below 2π, and it covers the period all the same.
        let lo = 5.542037194078969;
        assert!(lo + TAU - lo < TAU, "the case of the rounding");
        assert!(covers_period(lo, lo + TAU, TAU));
        // Built from hi, and from 0, where the width is exact.
        let hi = 11.825222501258555;
        assert!(covers_period(hi - TAU, hi, TAU));
        assert!(covers_period(0.0, TAU, TAU));
        // More than a period, and unbounded ends.
        assert!(covers_period(-1.0, 2.0 * TAU, TAU));
        assert!(covers_period(f64::NEG_INFINITY, 0.0, TAU));
        assert!(covers_period(0.0, f64::INFINITY, TAU));
        // Short of a period by more than the resolution, and a range without length.
        assert!(!covers_period(lo, lo + TAU - 1e-9, TAU));
        assert!(!covers_period(0.0, PI, TAU));
        assert!(!covers_period(1.0, 1.0, TAU));
    }

    #[test]
    fn the_rest_of_a_period_is_what_a_range_leaves_free() {
        assert!((rest_of_period(1.0, 4.0, TAU) - (TAU - 3.0)).abs() < 1e-15);
        assert!((rest_of_period(-2.0, 2.0, TAU) - (TAU - 4.0)).abs() < 1e-15, "across 0");
        assert_eq!(
            rest_of_period(0.0, 0.0, TAU),
            TAU,
            "a range without length leaves the whole period"
        );
        // A whole period leaves nothing, also where its width rounds below the period, and more than one too.
        let lo = 5.542037194078969;
        assert_eq!(rest_of_period(lo, lo + TAU, TAU), 0.0);
        assert_eq!(rest_of_period(-1.0, 2.0 * TAU, TAU), 0.0);
    }

    #[test]
    fn periods_between_counts_whole_periods() {
        assert_eq!(periods_between(0.1, TAU + 0.2, TAU), 1.0);
        assert_eq!(periods_between(0.0, -2.0 * TAU + 3.0, TAU), -2.0);
        assert_eq!(periods_between(0.0, -TAU + 3.0, TAU), -1.0);
        assert_eq!(periods_between(1.0, 1.4, TAU), 0.0);
        assert_eq!(periods_between(0.0, 4.5, 3.0), 2.0);
    }

    #[test]
    fn representative_from_is_the_first_at_or_above() {
        assert_eq!(representative_from(-FRAC_PI_2, 0.0, TAU), -FRAC_PI_2 + TAU);
        assert_eq!(representative_from(1.0, 0.0, TAU), 1.0);
        assert_eq!(representative_from(0.0, 0.0, TAU), 0.0);
        assert!((representative_from(0.5, 10.0, TAU) - (0.5 + 2.0 * TAU)).abs() < 1e-14);
        assert_eq!(representative_from(TAU, 0.0, TAU), TAU - TAU);
        // Whatever the rounding of the multiples of a period that is no binary fraction, the representative lies in
        // [lo, lo + period).
        let (lo, period) = (0.3, 0.1);
        for k in -50..50 {
            for value in [lo + period * k as f64, lo + period * k as f64 - 1e-17] {
                let r = representative_from(value, lo, period);
                assert!(lo <= r && r < lo + period, "{value} gives {r}");
            }
        }
    }

    #[test]
    fn periods_from_counts_up_to_the_first_representative() {
        assert_eq!(periods_from(-0.5, 0.0, TAU), 1.0);
        assert_eq!(periods_from(0.5, 0.0, TAU), 0.0);
        assert_eq!(periods_from(3.0 * TAU + 0.5, 0.0, TAU), -3.0);
        assert_eq!(periods_from(1.0, 1.0, TAU), 0.0);
    }

    #[test]
    fn periods_up_to_counts_down_to_the_last_representative() {
        assert_eq!(periods_up_to(0.5, TAU, TAU), 0.0);
        assert_eq!(periods_up_to(-0.5, TAU, TAU), 1.0);
        assert_eq!(periods_up_to(3.0 * TAU + 0.5, TAU, TAU), -3.0);
        assert_eq!(periods_up_to(TAU, TAU, TAU), 0.0);
    }

    #[test]
    fn periods_meeting_counts_a_touch_at_either_end() {
        let moved = Range::new(0.0, 1.0);
        assert_eq!(periods_meeting(moved, Range::new(1.0, 2.0), Some(4.0)), 0..1);
        assert_eq!(periods_meeting(moved, Range::new(-1.0, 0.0), Some(4.0)), 0..1);
        assert_eq!(
            periods_meeting(moved, Range::new(5.0, 6.0), Some(4.0)),
            1..2,
            "touching the next copy"
        );
    }

    #[test]
    fn a_range_between_two_copies_meets_none() {
        assert!(periods_meeting(Range::new(0.0, 1.0), Range::new(1.5, 3.5), Some(4.0)).is_empty());
    }

    #[test]
    fn a_range_of_several_periods_meets_several_copies() {
        assert_eq!(
            periods_meeting(Range::new(0.0, 1.0), Range::new(-3.5, 9.0), Some(4.0)),
            -1..3
        );
    }

    #[test]
    fn a_point_meets_where_its_value_has_representatives() {
        let (lo, hi) = (-2.5, 7.25);
        for level in [-3.0, 0.0, 0.5, 1.25] {
            let shifts = periods_meeting(Range::point(level), Range::new(lo, hi), Some(1.5));
            let first = periods_from(level, lo, 1.5) as i64;
            let last = periods_up_to(level, hi, 1.5) as i64;
            assert_eq!(shifts, first..last + 1, "{level}");
        }
    }

    #[test]
    fn without_a_period_only_the_ranges_themselves_meet() {
        let moved = Range::new(0.0, 1.0);
        assert_eq!(periods_meeting(moved, Range::new(0.5, 3.0), None), 0..1);
        assert_eq!(periods_meeting(moved, Range::new(1.0, 3.0), None), 0..1, "a touch");
        assert!(periods_meeting(moved, Range::new(1.5, 3.0), None).is_empty());
    }

    #[test]
    fn periods_meeting_agrees_with_trying_every_period() {
        let period = 0.75;
        let ranges = [(0.0, 0.0), (0.1, 0.4), (-1.3, 0.2), (2.0, 5.5), (-0.75, 0.75)];
        for (a, b) in ranges {
            for (c, d) in ranges {
                let (moved, target) = (Range::new(a, b), Range::new(c, d));
                let tried: Vec<i64> = (-20..20)
                    .filter(|&k| {
                        let turn = k as f64 * period;
                        Range::new(a + turn, b + turn).meet_exact(target).is_some()
                    })
                    .collect();
                let meeting: Vec<i64> = periods_meeting(moved, target, Some(period)).collect();
                assert_eq!(meeting, tried, "{moved:?} {target:?}");
            }
        }
    }

    #[test]
    #[should_panic(expected = "finite ranges")]
    fn an_unbounded_range_has_no_count_of_periods() {
        let _ = periods_meeting(Range::ALL, Range::new(0.0, 1.0), Some(TAU));
    }

    #[test]
    fn representative_up_to_is_the_last_at_or_below() {
        assert_eq!(representative_up_to(0.0, TAU, TAU), TAU);
        assert_eq!(representative_up_to(1.0, TAU, TAU), 1.0);
        assert_eq!(representative_up_to(-1.0, TAU, TAU), -1.0 + TAU);
        assert_eq!(representative_up_to(PI, PI, TAU), PI);
        assert_eq!(representative_up_to(-PI, PI, TAU), PI);
        assert_eq!(representative_up_to(1.5 * PI, PI, TAU), 1.5 * PI - TAU);
    }

    #[test]
    fn the_representatives_at_both_ends_agree_with_unroll() {
        for (value, lo) in [(0.3, 5.0), (-7.0, -1.0), (12.0, 0.0), (2.0, 2.0)] {
            let first = representative_from(value, lo, TAU);
            assert!(first >= lo && first < lo + TAU, "{value} {lo}");
            assert!((first - unroll(value, first, TAU)).abs() < 1e-12);
            let last = representative_up_to(value, lo + TAU, TAU);
            assert!(last <= lo + TAU && last > lo, "{value} {lo}");
            assert!((last - unroll(value, last, TAU)).abs() < 1e-12);
        }
    }

    #[test]
    fn representative_in_a_range() {
        assert_eq!(representative_in(0.5 - TAU, 0.0, 1.0, Some(TAU)), Some(0.5 - TAU + TAU));
        assert_eq!(representative_in(2.0, 0.0, 1.0, Some(TAU)), None);
        assert_eq!(representative_in(2.0, 0.0, 3.0, None), Some(2.0));
        assert_eq!(representative_in(-2.0, 0.0, 3.0, None), None);
        assert_eq!(representative_in(-2.0, f64::NEG_INFINITY, 3.0, Some(TAU)), Some(-2.0));
    }

    #[test]
    fn clamp_periodic_takes_the_representative_or_the_nearer_end() {
        // The special case (a representative in the range) against the general one (representative_in).
        assert_eq!(
            clamp_periodic(0.5 - TAU, 0.0, 1.0, Some(TAU)),
            representative_in(0.5 - TAU, 0.0, 1.0, Some(TAU)).expect("inside")
        );
        // 2 lies 1 above the range, its representative 2 − 2π about 4.3 below: hi.
        assert_eq!(clamp_periodic(2.0, 0.0, 1.0, Some(TAU)), 1.0);
        // 6 lies 5 above, 6 − 2π about 0.28 below: lo, also from another period.
        assert_eq!(clamp_periodic(6.0, 0.0, 1.0, Some(TAU)), 0.0);
        assert_eq!(clamp_periodic(6.0 + 3.0 * TAU, 0.0, 1.0, Some(TAU)), 0.0);
        // Halfway across the period: a tie, hi.
        assert_eq!(clamp_periodic(1.0 + (TAU - 1.0) / 2.0, 0.0, 1.0, Some(TAU)), 1.0);
        assert_eq!(clamp_periodic(-2.0, 0.0, 1.0, None), 0.0);
        assert_eq!(clamp_periodic(0.4, 0.0, 1.0, None), 0.4);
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
    fn contains_angle_takes_the_ends_within_the_parameter_resolution() {
        let resolution = parameter_resolution_at(1.0);
        assert!(
            contains_angle(0.5, 1.0, 1.0 + 0.5 * resolution),
            "a rounding beyond the end"
        );
        assert!(!contains_angle(0.5, 1.0, 1.0 + 4.0 * resolution), "beyond the end");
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
    fn a_quarter_within_rounding_of_an_end_is_no_span() {
        let (below, above) = (FRAC_PI_2 * (1.0 - 1e-14), FRAC_PI_2 * (1.0 + 1e-14));
        assert_eq!(angle_spans(0.5, above), vec![0.5, above]);
        assert_eq!(angle_spans(below, 2.0), vec![below, 2.0]);
        assert_eq!(angle_spans(below, PI), vec![below, PI]);
        assert_eq!(angle_spans(0.5, 2.0), vec![0.5, FRAC_PI_2, 2.0]);
    }

    #[test]
    fn single_span_is_the_range() {
        assert_eq!(single_span(-1.0, 2.0), vec![-1.0, 2.0]);
        assert_eq!(single_span(2.0, 2.0), vec![2.0]);
    }
}
