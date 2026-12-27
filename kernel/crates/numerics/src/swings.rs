//! The rises and falls of a sequence of values, each counted once with its size: how much a course waves besides the
//! way it goes on the whole, told apart from a ripple of rounding by size instead of by a threshold.

use std::cmp::Ordering;

use crate::compare::{compare_exact, largest_exact, smallest_exact};

/// The swings of `values`, the largest first: how far the sequence goes to and fro besides its largest rise or fall.
///
/// A swing is a rise that a fall at least as large precedes or follows, or a fall that a rise does, by its size. The
/// smallest is taken out first, as a ripple on what is left, so that a ripple on a hump and the hump are two swings,
/// the small one and the large one, and not many of the size of the pieces between the ripples (the counting of load
/// cycles from their history by the same rule is known as rainflow counting). A sequence that only rises or only falls
/// has none; one that rises by 5 and falls by 2 has one of size 2; a course with n waves of a size has n of about that
/// size, and one more for a part of a wave at either end.
///
/// # Parameters
/// - `values`: the sequence, finite.
///
/// # Returns
/// The sizes, each above 0, in descending order; empty for a monotone sequence and for fewer than three values.
///
/// # Preconditions
/// The values are finite.
///
/// # Cost
/// O(n log n) for n values, two allocations.
///
/// # Examples
/// ```
/// use pm_numerics::swings;
///
/// // On the whole it rises from 0 to 9 and falls back to 4: a swing of 5. On the way up it falls by 1 once.
/// assert_eq!(swings(&[0.0, 3.0, 2.0, 6.0, 9.0, 7.0, 4.0]), [5.0, 1.0]);
/// // A rise with a rest is no swing.
/// assert!(swings(&[0.0, 1.0, 1.0, 3.0]).is_empty());
/// ```
pub fn swings(values: &[f64]) -> Vec<f64> {
    assert!(
        values.iter().all(|v| v.is_finite()),
        "the swings of a sequence of finite values"
    );
    // The extremes not yet paired. Between neighbours the ranges first grow and then shrink; before the first and after
    // the last nothing but the start and the end of the sequence is left.
    let mut open: Vec<f64> = Vec::new();
    let mut found = Vec::new();
    for &value in values {
        let turn = |from: f64, to: f64| compare_exact(to, from, "neighbours of a sequence, whose order is its way");
        match open[..] {
            [.., last] if turn(last, value) == Ordering::Equal => {}
            [.., before, last] if turn(before, last) == turn(last, value) => {
                // The sequence runs on the same way: the extreme moves with it.
                let end = open.len() - 1;
                open[end] = value;
            }
            _ => open.push(value),
        }
        while let [.., a, b, c] = open[..] {
            let grows = compare_exact(
                (c - b).abs(),
                (b - a).abs(),
                "neighbouring ranges of a sequence; of two of a size the earlier is a swing on the later",
            );
            if grows == Ordering::Less {
                break;
            }
            found.push((b - a).abs());
            let n = open.len();
            if n == 3 {
                // The swing starts the sequence: what follows starts at its second extreme.
                open.remove(0);
            } else {
                open.drain(n - 3..n - 1);
            }
        }
    }
    // The ranges left shrink from the first, the largest of the sequence: every other is a swing on the one before it.
    found.extend(open.windows(2).skip(1).map(|w| (w[1] - w[0]).abs()));
    found.sort_by(|a, b| compare_exact(*b, *a, "sizes in descending order; equal ones are the same"));
    found
}

/// The swings of `values` ([`swings`]) that are larger than the share `share` of the range of the values, the largest
/// first: the waves that are seen at the scale of the whole course, without its ripples.
///
/// # Parameters
/// - `values`: the sequence, finite.
/// - `share`: the smallest share of the range, from the lowest to the highest value, that counts; at least 0.
///
/// # Returns
/// The sizes in descending order; empty for a monotone sequence and for fewer than three values.
///
/// # Preconditions
/// The values are finite.
///
/// # Cost
/// That of [`swings`].
///
/// # Examples
/// ```
/// use pm_numerics::swings_above;
///
/// // A rise by 100 with a dip by 10 and a ripple of 1: above a twentieth of the range only the dip counts.
/// assert_eq!(swings_above(&[0.0, 40.0, 30.0, 70.0, 69.0, 100.0], 0.05), [10.0]);
/// ```
pub fn swings_above(values: &[f64], share: f64) -> Vec<f64> {
    let ends = "the ends of the range of one sequence";
    let Some(&first) = values.first() else {
        return Vec::new();
    };
    let all = || values.iter().copied();
    let range = largest_exact(all(), first, ends) - smallest_exact(all(), first, ends);
    let mut found = swings(values);
    found.retain(|&swing| {
        let reason = "a size against the share that decides whether it counts; one at the share does not";
        compare_exact(swing, share * range, reason) == Ordering::Greater
    });
    found
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{cos, sin};

    /// The values of `f` at 1001 even places over [0, 1].
    fn sampled(f: impl Fn(f64) -> f64) -> Vec<f64> {
        (0..=1000).map(|k| f(f64::from(k) / 1000.0)).collect()
    }

    #[test]
    fn a_monotone_sequence_and_a_short_one_have_none() {
        for values in [
            &[][..],
            &[1.0],
            &[1.0, 0.0],
            &[3.0, 2.0, 2.0, -1.0],
            &[2.0, 2.0, 2.0],
            &[2.0, 2.0, 3.0],
        ] {
            assert!(swings(values).is_empty(), "{values:?}");
        }
    }

    #[test]
    fn a_hump_is_one_swing_of_its_lower_side() {
        assert_eq!(swings(&[0.0, 5.0, 3.0]), [2.0]);
        assert_eq!(swings(&[3.0, 5.0, 0.0]), [2.0]);
        assert_eq!(swings(&[0.0, 5.0, 5.0, 0.0]), [5.0]);
        assert_eq!(swings(&[0.0, -5.0, -3.0]), [2.0]);
    }

    #[test]
    fn a_ripple_on_a_hump_counts_once_beside_it() {
        assert_eq!(swings(&[0.0, 5.0, 4.0, 8.0, 7.0, 9.0, 1.0]), [8.0, 1.0, 1.0]);
        // At the end of the sequence as well: the last rise by 1 and the fall by 2 before it.
        assert_eq!(swings(&[0.0, 5.0, 3.0, 4.0]), [2.0, 1.0]);
        assert_eq!(swings(&[4.0, 3.0, 5.0, 0.0]), [2.0, 1.0]);
    }

    #[test]
    fn neither_the_way_it_is_run_nor_its_sign_changes_the_swings() {
        let wave = sampled(|x| sin(40.0 * x) * (1.0 - x) + 3.0 * cos(5.0 * x));
        let found = swings(&wave);
        let back: Vec<f64> = wave.iter().rev().copied().collect();
        let down: Vec<f64> = wave.iter().map(|v| -v).collect();
        for (a, b) in found.iter().zip(swings(&back)).chain(found.iter().zip(swings(&down))) {
            assert!((a - b).abs() < 1e-12);
        }
        assert_eq!((found.len(), found.len()), (swings(&back).len(), swings(&down).len()));
    }

    #[test]
    fn waves_on_a_slope_are_counted_with_their_size() {
        // Ten waves of ±0.1 on a rise by 1 lose little of their 0.2 to the slope: ten falls, and the rises before the
        // first and after the last.
        let found = swings(&sampled(|x| x + 0.1 * sin(20.0 * std::f64::consts::PI * x)));
        assert_eq!(found.len(), 12);
        assert!(found.iter().all(|&s| (0.1..0.2).contains(&s)), "{found:?}");
    }

    #[test]
    fn a_ripple_below_the_share_of_the_range_does_not_count() {
        let wave = [0.0, 5.0, 4.0, 8.0, 7.0, 9.0, 1.0];
        assert_eq!(swings_above(&wave, 0.0), swings(&wave));
        assert_eq!(swings_above(&wave, 0.2), [8.0]);
        assert_eq!(swings_above(&[0.0, 10.0, 9.0, 10.0], 0.1), [0.0; 0], "one at the share");
        // The same course twice as high has the same waves.
        let twice = wave.map(|v| 2.0 * v);
        assert_eq!(swings_above(&twice, 0.1).len(), swings_above(&wave, 0.1).len());
        for values in [&[][..], &[1.0], &[2.0, 2.0, 2.0], &[1.0, 2.0, 3.0]] {
            assert!(swings_above(values, 0.0).is_empty(), "{values:?}");
        }
    }

    #[test]
    #[should_panic(expected = "finite values")]
    fn a_value_that_is_no_number_is_a_bug() {
        swings(&[0.0, f64::NAN, 1.0]);
    }
}
