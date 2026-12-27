//! The search for a count that passes a test by doubling and halving ([`passing_count`]), for tests that cost too much
//! to be made at every count: a fit with that many control points, a whole net that has to be accepted.

/// The first result of `attempt` that passes at a count from `fewest` to `most`, whose predecessor did not pass (or
/// that of `fewest`): the counts grow by `grown` until one passes, then the interval between the last count that did
/// not pass and the first that did is halved.
///
/// A larger count need not pass where a smaller one does, so the count found need not be the fewest that passes.
///
/// # Parameters
/// - `fewest`: the first count tried.
/// - `most`: the last count tried.
/// - `grown`: the count to try after one that did not pass, e.g. twice as many; `most` where it is above that.
/// - `attempt`: the test at a count: its result where it passes, none where it does not.
///
/// # Returns
/// What `attempt` returned at the count found; none where no count tried passes, `most` among them.
///
/// # Errors
/// The first error of `attempt`, which ends the search.
///
/// # Preconditions
/// `fewest` ≤ `most`; `grown` returns more than it takes.
///
/// # Cost
/// With doubling at most 2 log₂(`most` / `fewest`) + 2 attempts.
///
/// # Examples
/// ```
/// use pm_geometric_algorithms::passing_count;
///
/// let mut tried = Vec::new();
/// let found = passing_count(1, 50, |n| 2 * n, |n| {
///     tried.push(n);
///     Ok::<_, ()>((n >= 11).then_some(n))
/// });
/// assert_eq!(found, Ok(Some(11)));
/// assert_eq!(tried, [1, 2, 4, 8, 16, 12, 10, 11]);
/// assert_eq!(passing_count(1, 50, |n| 2 * n, |_| Ok::<Option<usize>, ()>(None)), Ok(None));
/// ```
pub fn passing_count<T, E>(
    fewest: usize,
    most: usize,
    grown: impl Fn(usize) -> usize,
    mut attempt: impl FnMut(usize) -> Result<Option<T>, E>,
) -> Result<Option<T>, E> {
    assert!(fewest <= most, "a range of counts, got {fewest} to {most}");
    let mut missed: Option<usize> = None;
    let mut count = fewest;
    let mut found = loop {
        if let Some(result) = attempt(count)? {
            break result;
        }
        if count == most {
            return Ok(None);
        }
        missed = Some(count);
        let next = grown(count);
        assert!(next > count, "the count after {count} is larger, got {next}");
        count = next.min(most);
    };
    if let Some(mut missed) = missed {
        while count - missed > 1 {
            let middle = missed + (count - missed) / 2;
            match attempt(middle)? {
                Some(result) => (count, found) = (middle, result),
                None => missed = middle,
            }
        }
    }
    Ok(Some(found))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The count found of those that `passes` lets through, and the counts tried.
    fn search(fewest: usize, most: usize, passes: impl Fn(usize) -> bool) -> (Option<usize>, Vec<usize>) {
        let mut tried = Vec::new();
        let attempt = |n: usize| {
            tried.push(n);
            Ok::<_, ()>(passes(n).then_some(n))
        };
        let found = passing_count(fewest, most, |n| 2 * n, attempt).expect("no attempt fails");
        (found, tried)
    }

    #[test]
    fn the_first_count_is_taken_where_it_passes() {
        assert_eq!(search(3, 50, |_| true), (Some(3), vec![3]));
        assert_eq!(search(50, 50, |n| n == 50), (Some(50), vec![50]));
    }

    #[test]
    fn the_predecessor_of_the_count_found_does_not_pass() {
        for least in 2..=50 {
            let (found, tried) = search(1, 50, |n| n >= least);
            assert_eq!(found, Some(least));
            assert!(tried.contains(&(least - 1)) && tried.len() <= 12, "{tried:?}");
        }
        // Passes at 5 and again from 14 on: the search does not see 5 between 4 and 8, and ends at a border of what
        // passes.
        let (found, _) = search(1, 50, |n| n == 5 || n >= 14);
        assert_eq!(found, Some(14));
    }

    #[test]
    fn the_last_count_is_tried_before_the_search_gives_up() {
        assert_eq!(search(3, 20, |_| false), (None, vec![3, 6, 12, 20]));
        assert_eq!(search(3, 20, |n| n == 20).0, Some(20));
    }

    #[test]
    fn an_error_of_an_attempt_ends_the_search() {
        let attempt = |n: usize| if n < 4 { Ok(None::<usize>) } else { Err(n) };
        assert_eq!(passing_count(1, 50, |n| 2 * n, attempt), Err(4));
    }

    #[test]
    #[should_panic(expected = "a range of counts")]
    fn a_range_that_holds_no_count_is_refused() {
        let _ = passing_count(5, 4, |n| 2 * n, |n| Ok::<_, ()>(Some(n)));
    }
}
