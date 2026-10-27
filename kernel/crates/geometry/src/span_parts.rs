//! Spans divided into equal parts: the boundaries of the parts and the part that holds a parameter, computed alike
//! everywhere, so that the spans of a curve or a surface and the span at a point agree bit for bit. A knot interval of a
//! NURBS of high degree is divided like this, and so is a span of a curve in the parameter plane that crosses many
//! spans of its surface.

/// Boundary k of the division of [a, b] into `parts` equal parts: a for k = 0, b for k = `parts`, a + (b − a) · k /
/// `parts` between.
///
/// # Preconditions
/// `parts` ≥ 1; k ≤ `parts`.
///
/// # Cost
/// O(1).
pub(crate) fn part_bound(a: f64, b: f64, parts: usize, k: usize) -> f64 {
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

/// The part of the division of [a, b] into `parts` equal parts that holds t, as its bounds ([`part_bound`]); on the
/// boundary of two the one that begins there, the first before a and the last from b on.
///
/// # Preconditions
/// a < b, both finite; `parts` ≥ 1.
///
/// # Cost
/// O(1).
pub(crate) fn part_at(a: f64, b: f64, parts: usize, t: f64) -> (f64, f64) {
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

#[cfg(test)]
mod tests {
    use super::*;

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
    fn the_part_at_a_parameter_lies_between_its_boundaries() {
        // The special case (one part at t) against the general one (all boundaries).
        let (a, b, parts) = (0.1, 0.7, 7);
        for i in 0..=100 {
            let t = a + (b - a) * i as f64 / 100.0;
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
