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
        0..=4 => body(&mut [fill; 4][..count]),
        5..=8 => body(&mut [fill; 8][..count]),
        9..=16 => body(&mut [fill; 16][..count]),
        17..=32 => body(&mut [fill; 32][..count]),
        33..=64 => body(&mut [fill; 64][..count]),
        65..=128 => body(&mut [fill; 128][..count]),
        129..=256 => body(&mut [fill; 256][..count]),
        257..=512 => body(&mut [fill; 512][..count]),
        513..=1024 => body(&mut [fill; 1024][..count]),
        1025..=2048 => body(&mut [fill; 2048][..count]),
        2049..=4096 => body(&mut [fill; 4096][..count]),
        _ => body(&mut [fill; MOST][..count]),
    }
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
