//! Buffers on the stack whose length is known only when they are needed: as large as the case at hand, not as the largest
//! one. A buffer has to be filled before it is used, so one for the largest case costs every small case its whole length,
//! and the data it displaces from the cache.

/// Runs `body` on `count` places on the stack, each holding `fill`.
///
/// # Parameters
/// - `MOST`: the most places any call may ask for.
/// - `count`: how many this call needs.
///
/// # Returns
/// What `body` returns.
///
/// # Preconditions
/// `count` ≤ `MOST`.
///
/// # Cost
/// Fills the next power of two of places from 4 to 4096, beyond that `MOST`. `body` is compiled for each of them: a long one
/// belongs in a function of its own that takes the places as a slice.
///
/// # Examples
/// ```
/// use pm_numerics::with_places;
///
/// let sum = with_places::<100, _, _>(3, 1.5, |places| {
///     places[0] = 1.0;
///     places.iter().sum::<f64>()
/// });
/// assert_eq!(sum, 4.0);
/// ```
#[inline]
pub fn with_places<const MOST: usize, T: Copy, R>(count: usize, fill: T, body: impl FnOnce(&mut [T]) -> R) -> R {
    assert!(
        count <= MOST,
        "a buffer of {count} places where at most {MOST} are needed"
    );
    match count {
        0..=4 => in_array::<4, _, _>(count, fill, body),
        5..=8 => in_array::<8, _, _>(count, fill, body),
        9..=16 => in_array::<16, _, _>(count, fill, body),
        17..=32 => in_array::<32, _, _>(count, fill, body),
        33..=64 => in_array::<64, _, _>(count, fill, body),
        65..=128 => in_array::<128, _, _>(count, fill, body),
        129..=256 => in_array::<256, _, _>(count, fill, body),
        257..=512 => in_array::<512, _, _>(count, fill, body),
        513..=1024 => in_array::<1024, _, _>(count, fill, body),
        1025..=2048 => in_array::<2048, _, _>(count, fill, body),
        2049..=4096 => in_array::<4096, _, _>(count, fill, body),
        _ => in_array::<MOST, _, _>(count, fill, body),
    }
}

/// [`with_places`] in an array of `N` places. A function of its own for every length: inlined, all the arrays would lie
/// on the stack of the caller at once.
#[inline(never)]
fn in_array<const N: usize, T: Copy, R>(count: usize, fill: T, body: impl FnOnce(&mut [T]) -> R) -> R {
    body(&mut [fill; N][..count])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_count_gets_as_many_places_filled() {
        const MOST: usize = 5000;
        for count in (0..=70).chain((70..=MOST).step_by(97)) {
            let (length, filled) =
                with_places::<MOST, _, _>(count, 7, |places| (places.len(), places.iter().all(|&p| p == 7)));
            assert_eq!((length, filled), (count, true));
        }
    }

    #[test]
    #[should_panic(expected = "a buffer of 5 places where at most 4 are needed")]
    fn more_places_than_the_most_is_a_bug() {
        with_places::<4, _, _>(5, 0, |_| ());
    }
}
