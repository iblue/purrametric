//! Ranges divided into equal parts: the boundaries of the parts, the stations of a sampling at equal steps, and the
//! part that holds a parameter, computed alike everywhere. The spans of a curve or a surface and the span at a point
//! agree (a knot interval of a NURBS of high degree is divided like this, and so is a span of a curve in
//! the parameter plane that crosses many spans of its surface), and no station leaves its range: the ends of the
//! division are the ends of the range.
//!
//! Comparisons with operators: a parameter against the exact bounds of a division, which are computed the same way on
//! both sides, and the preconditions of a division.

/// Boundary k of the division of [a, b] into `parts` equal parts: exactly a for k = 0, exactly b for k = `parts`,
/// a + (b − a) · k / `parts` between. Monotone in k where a ≤ b.
///
/// # Preconditions
/// `parts` ≥ 1; k ≤ `parts`.
///
/// # Cost
/// O(1).
pub fn part_bound(a: f64, b: f64, parts: usize, k: usize) -> f64 {
    assert!(
        parts >= 1 && k <= parts,
        "boundary {k} of a division into {parts} parts"
    );
    if k == 0 {
        a
    } else if k == parts {
        b
    } else {
        a + (b - a) * (k as f64 / parts as f64)
    }
}

/// The `parts` + 1 stations of a sampling of [a, b] at equal steps, in order: the boundaries of its division into
/// `parts` equal parts ([`part_bound`]), the first exactly a and the last exactly b.
///
/// # Preconditions
/// `parts` ≥ 1.
///
/// # Cost
/// O(1) per station; no allocation.
pub fn part_bounds(a: f64, b: f64, parts: usize) -> impl DoubleEndedIterator<Item = f64> + ExactSizeIterator {
    assert!(parts >= 1, "a division into {parts} parts");
    (0..parts + 1).map(move |k| part_bound(a, b, parts, k))
}

/// The middles of the `parts` equal parts of [a, b], in order: stations of a sampling that takes neither end, where a
/// value at the end itself says nothing about the range.
///
/// # Preconditions
/// `parts` ≥ 1.
///
/// # Cost
/// O(1) per station; no allocation.
///
/// # Examples
/// ```
/// use pm_numerics::part_middles;
///
/// assert!(part_middles(1.0, 5.0, 4).eq([1.5, 2.5, 3.5, 4.5]));
/// ```
pub fn part_middles(a: f64, b: f64, parts: usize) -> impl DoubleEndedIterator<Item = f64> + ExactSizeIterator {
    assert!(parts >= 1, "a division into {parts} parts");
    (0..parts).map(move |k| a + (b - a) * (k as f64 + 0.5) / parts as f64)
}

/// The part of the division of [a, b] into `parts` equal parts that holds t, as its bounds ([`part_bound`]); on the
/// boundary of two the one that begins there, the first before a and the last from b on.
///
/// # Preconditions
/// a < b, both finite; `parts` ≥ 1.
///
/// # Cost
/// O(1).
pub fn part_at(a: f64, b: f64, parts: usize, t: f64) -> (f64, f64) {
    assert!(
        a < b && a.is_finite() && b.is_finite(),
        "a span is finite and not empty, got [{a}, {b}]"
    );
    let last = parts - 1;
    let estimate = ((t - a) / (b - a) * parts as f64).floor();
    let mut k = if estimate <= 0.0 {
        0
    } else {
        (estimate as usize).min(last)
    };
    // The estimate may miss by one where the boundary rounds differently from the quotient.
    if k > 0 && t < part_bound(a, b, parts, k) {
        k -= 1;
    } else if k < last && t >= part_bound(a, b, parts, k + 1) {
        k += 1;
    }
    (part_bound(a, b, parts, k), part_bound(a, b, parts, k + 1))
}

/// The quintic smoothstep s³(10 − 15s + 6s²) on [0, 1]: from 0 to 1 with its first and second derivatives zero at both
/// ends, so that what it blends is C2 where the blend begins and ends.
///
/// # Preconditions
/// The argument is finite. The polynomial continues outside the unit interval.
pub fn smoothstep(s: f64) -> f64 {
    s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quintic_smoothstep_is_symmetric_and_flat_to_second_order_at_the_ends() {
        assert_eq!(smoothstep(0.0), 0.0);
        assert_eq!(smoothstep(0.5), 0.5);
        assert_eq!(smoothstep(1.0), 1.0);
        for k in 1..16 {
            let t = k as f64 / 16.0;
            assert_eq!(smoothstep(t) + smoothstep(1.0 - t), 1.0);
            assert!(smoothstep(t) > smoothstep(t - 1.0 / 16.0));
            assert!(smoothstep(t) <= 10.0 * t * t * t);
        }
    }

    #[test]
    fn the_boundaries_divide_the_span_evenly_and_hit_its_ends() {
        assert_eq!(part_bound(1.0, 4.0, 3, 0), 1.0);
        assert_eq!(part_bound(1.0, 4.0, 3, 1), 2.0);
        assert_eq!(part_bound(1.0, 4.0, 3, 3), 4.0);
        // The end is b itself, not a + (b − a) · 1, which may round beside it.
        let (a, b) = (0.1, 0.7);
        assert_eq!(part_bound(a, b, 7, 7), b);
        assert_eq!(part_bound(a, b, 1, 1), b);
    }

    #[test]
    fn the_middles_lie_halfway_between_the_boundaries_of_the_parts() {
        assert_eq!(part_middles(1.0, 4.0, 1).collect::<Vec<_>>(), [2.5]);
        assert_eq!(part_middles(1.0, 5.0, 4).collect::<Vec<_>>(), [1.5, 2.5, 3.5, 4.5]);
        assert_eq!(part_middles(5.0, 1.0, 2).collect::<Vec<_>>(), [4.0, 2.0]);
        assert_eq!(part_middles(-1.0, 1.0, 2).rev().collect::<Vec<_>>(), [0.5, -0.5]);
        for (middle, k) in part_middles(0.1, 0.7, 7).zip(0..) {
            let half = (part_bound(0.1, 0.7, 7, k) + part_bound(0.1, 0.7, 7, k + 1)) / 2.0;
            assert!((middle - half).abs() < 1e-15);
        }
    }

    #[test]
    fn the_stations_begin_and_end_exactly_at_the_ends_of_the_range_and_rise() {
        // The range of edge 89 of bug report 2026-10-30-130238, whose last station computed as t0 + (t1 − t0) · 7 / 7
        // lay two ulp beyond t1.
        let (t0, t1) = (47.157067167407504, 94.48670006787317);
        let last = 7.0;
        assert_eq!(
            t0 + (t1 - t0) * last / last,
            94.48670006787319,
            "the computed end, two ulp beyond t1"
        );
        for (a, b) in [(t0, t1), (0.1, 0.7), (-3.0, 2.0), (1.0, 1.0)] {
            for parts in [1, 2, 3, 7, 100] {
                let stations: Vec<f64> = part_bounds(a, b, parts).collect();
                assert_eq!(stations.len(), parts + 1);
                assert_eq!(stations[0], a, "the first station of [{a}, {b}] in {parts}");
                assert_eq!(stations[parts], b, "the last station of [{a}, {b}] in {parts}");
                assert!(
                    stations.windows(2).all(|w| w[0] <= w[1]),
                    "the stations of [{a}, {b}] in {parts} rise: {stations:?}"
                );
                for (k, &s) in stations.iter().enumerate() {
                    assert_eq!(s, part_bound(a, b, parts, k), "station {k} is boundary {k}");
                }
            }
        }
        // One part: the two ends; two parts: the ends and the middle.
        assert_eq!(part_bounds(2.0, 5.0, 1).collect::<Vec<_>>(), [2.0, 5.0]);
        assert_eq!(part_bounds(2.0, 5.0, 2).collect::<Vec<_>>(), [2.0, 3.5, 5.0]);
        assert_eq!(part_bounds(2.0, 5.0, 2).rev().collect::<Vec<_>>(), [5.0, 3.5, 2.0]);
    }

    #[test]
    #[should_panic(expected = "a division into 0 parts")]
    fn a_division_into_no_parts_is_a_bug() {
        let _ = part_bounds(0.0, 1.0, 0);
    }

    #[test]
    fn the_part_at_a_parameter_lies_between_its_boundaries() {
        // The special case (one part at t) against the general one (all boundaries).
        let (a, b, parts) = (0.1, 0.7, 7);
        for t in part_bounds(a, b, 100) {
            let (lo, hi) = part_at(a, b, parts, t);
            let k = (0..parts)
                .find(|&k| part_bound(a, b, parts, k) == lo)
                .expect("a boundary");
            assert_eq!(hi, part_bound(a, b, parts, k + 1));
            assert!(lo <= t && (t < hi || hi == b), "{t} in [{lo}, {hi}]");
        }
        for k in 0..parts {
            let at = part_bound(a, b, parts, k);
            assert_eq!(part_at(a, b, parts, at).0, at, "a boundary begins its part");
        }
        assert_eq!(part_at(a, b, parts, b), (part_bound(a, b, parts, parts - 1), b));
        assert_eq!(part_at(a, b, parts, -5.0), (a, part_bound(a, b, parts, 1)));
        assert_eq!(part_at(a, b, 1, 0.3), (a, b));
    }
}
