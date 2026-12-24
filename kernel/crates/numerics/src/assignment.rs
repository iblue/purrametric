//! Assignments: which of several things is which of several others, each of either at most once, by what every pair
//! costs. For things in an order that the assignment keeps see [`crate::least_ordered_assignment`]; here nothing but
//! the costs and, on a tie, the order decides.

use std::cmp::Ordering;
use std::ops::{Add, Sub};

/// The cost of a set of pairs: first how many of them are not allowed, then the sum of the costs of the others. Sums
/// and differences count both, so that an assignment avoids a pair that is not allowed whatever the others cost,
/// without a number large enough to outweigh them.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Cost {
    forbidden: i64,
    sum: f64,
}

impl Cost {
    const ZERO: Cost = Cost { forbidden: 0, sum: 0.0 };

    /// Whether this cost lies below `other`: fewer pairs that are not allowed, or as many and a smaller sum.
    fn is_below(self, other: Cost) -> bool {
        match self.forbidden.cmp(&other.forbidden) {
            Ordering::Less => true,
            Ordering::Greater => false,
            Ordering::Equal => self.sum < other.sum,
        }
    }
}

impl Add for Cost {
    type Output = Cost;

    fn add(self, other: Cost) -> Cost {
        Cost {
            forbidden: self.forbidden + other.forbidden,
            sum: self.sum + other.sum,
        }
    }
}

impl Sub for Cost {
    type Output = Cost;

    fn sub(self, other: Cost) -> Cost {
        Cost {
            forbidden: self.forbidden - other.forbidden,
            sum: self.sum - other.sum,
        }
    }
}

/// The column of every row in the assignment that pairs as many rows with a column of their own as the allowed pairs
/// let it, and among those costs least in total. Used to find things again that moved: which of the points of today is
/// which of those of before, by the squares of their distances, whose least sum is the same wherever all of them moved
/// to together.
///
/// The pairs of a row and a column at the same place of their lists cost what `cost` says; every place a pair lies off
/// that costs `tol` more. So where two assignments cost the same within the tolerance, e.g. where a point became two
/// that lie equally far from it, the order of the lists decides, the knowledge of the construction as for
/// [`crate::first_of_least`], and not the rounding of the costs.
///
/// # Parameters
/// - `rows`: the number of things to assign.
/// - `columns`: the number of things they are assigned to; more or fewer than `rows`.
/// - `cost`: called with a row and a column; what the pair costs, none where the two may not be paired.
/// - `tol`: the tolerance of a cost, in its unit: the difference of two costs that says nothing.
///
/// # Returns
/// Per row its column, none for a row without one; no column occurs twice.
///
/// # Preconditions
/// No cost is NaN or infinite; `tol` ≥ 0 and finite.
///
/// # Cost
/// O(s² · l) steps for the smaller number s and the larger number l of rows and columns, `rows` · `columns` calls of
/// `cost` and as many numbers of memory.
///
/// # Examples
/// ```
/// use pm_numerics::least_assignment;
///
/// // Three places that moved by 0.8 together, and a new one before them. The nearest of 1.0 is 0.8, but it is new:
/// // paired in order from the second one on, the squares of the distances sum up to the least.
/// let (before, now) = ([1.0, 2.0, 3.0], [0.8, 1.8, 2.8, 3.8]);
/// let squares = |i: usize, j: usize| Some((before[i] - now[j]) * (before[i] - now[j]));
/// assert_eq!(least_assignment(3, 4, squares, 1e-9), vec![Some(0), Some(1), Some(2)]);
/// // The third may not be the last one: it stays without a column where the others take what is left.
/// let without = |i: usize, j: usize| if i == 2 { None } else { Some((i as f64 - j as f64).abs()) };
/// assert_eq!(least_assignment(3, 2, without, 1e-9), vec![Some(0), Some(1), None]);
/// ```
pub fn least_assignment(
    rows: usize,
    columns: usize,
    cost: impl Fn(usize, usize) -> Option<f64>,
    tol: f64,
) -> Vec<Option<usize>> {
    assert!(tol >= 0.0 && tol.is_finite(), "a tolerance is not negative, got {tol}");
    let pair = |i: usize, j: usize| match cost(i, j) {
        None => Cost { forbidden: 1, sum: 0.0 },
        Some(c) => {
            assert!(c.is_finite(), "the cost of a pair is finite, got {c}");
            Cost {
                forbidden: 0,
                sum: c + tol * (i.abs_diff(j) as f64),
            }
        }
    };
    // The shorter list is assigned to the longer one.
    let turned = rows > columns;
    let (short, long) = if turned { (columns, rows) } else { (rows, columns) };
    let costs: Vec<Vec<Cost>> = (0..short)
        .map(|s| {
            (0..long)
                .map(|l| if turned { pair(l, s) } else { pair(s, l) })
                .collect()
        })
        .collect();
    let mut assigned = vec![None; rows];
    for (l, s) in shortest_paths(&costs, long).into_iter().enumerate() {
        let Some(s) = s else { continue };
        if costs[s][l].forbidden == 0 {
            let (row, column) = if turned { (l, s) } else { (s, l) };
            assigned[row] = Some(column);
        }
    }
    assigned
}

/// The row of every one of the `long` columns of `costs` in the assignment of every row to a column of its own at the
/// least total cost, by shortest augmenting paths: the rows come in one by one, each along the path of the least cost
/// over the pairs so far, with potentials of rows and columns that keep every reduced cost at least zero.
///
/// # Preconditions
/// Every row of `costs` has `long` entries, at least as many as there are rows.
fn shortest_paths(costs: &[Vec<Cost>], long: usize) -> Vec<Option<usize>> {
    let mut row_potential = vec![Cost::ZERO; costs.len()];
    let mut column_potential = vec![Cost::ZERO; long];
    let mut row_of: Vec<Option<usize>> = vec![None; long];
    for start in 0..costs.len() {
        // Per column the least cost of a path from `start` to it, and the column before it on that path.
        let mut least: Vec<Option<Cost>> = vec![None; long];
        let mut from: Vec<Option<usize>> = vec![None; long];
        let mut done = vec![false; long];
        let mut row = start;
        let mut column: Option<usize> = None;
        let end = loop {
            let mut next: Option<(usize, Cost)> = None;
            for j in 0..long {
                if done[j] {
                    continue;
                }
                let reduced = costs[row][j] - row_potential[row] - column_potential[j];
                if least[j].is_none_or(|known| reduced.is_below(known)) {
                    least[j] = Some(reduced);
                    from[j] = column;
                }
                let known = least[j].expect("the path over this row reaches every column");
                if next.is_none_or(|(_, best)| known.is_below(best)) {
                    next = Some((j, known));
                }
            }
            let (j, step) = next.expect("there are at least as many columns as rows");
            row_potential[start] = row_potential[start] + step;
            for k in 0..long {
                if done[k] {
                    let taken = row_of[k].expect("a column on the path has a row");
                    row_potential[taken] = row_potential[taken] + step;
                    column_potential[k] = column_potential[k] - step;
                } else if let Some(known) = least[k] {
                    least[k] = Some(known - step);
                }
            }
            done[j] = true;
            column = Some(j);
            match row_of[j] {
                Some(taken) => row = taken,
                None => break j,
            }
        };
        // Every column on the path takes the row of the one before it, the first the new row.
        let mut at = end;
        loop {
            match from[at] {
                Some(before) => {
                    row_of[at] = row_of[before];
                    at = before;
                }
                None => {
                    row_of[at] = Some(start);
                    break;
                }
            }
        }
    }
    row_of
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::SplitMix64;

    /// Every assignment of `rows` rows to `columns` columns, each of either at most once.
    fn all(rows: usize, columns: usize) -> Vec<Vec<Option<usize>>> {
        let mut found = vec![Vec::new()];
        for _ in 0..rows {
            found = found
                .into_iter()
                .flat_map(|head: Vec<Option<usize>>| {
                    let free = (0..columns).filter(|j| !head.contains(&Some(*j))).map(Some);
                    let ends: Vec<Option<usize>> = free.chain([None]).collect();
                    ends.into_iter().map(move |end| [head.clone(), vec![end]].concat())
                })
                .collect();
        }
        found
    }

    #[test]
    fn it_is_the_best_of_all_assignments() {
        let mut random = SplitMix64::new(7);
        for round in 0..400 {
            let (rows, columns) = (1 + round % 4, 1 + (round / 4) % 5);
            let costs: Vec<Vec<Option<f64>>> = (0..rows)
                .map(|_| {
                    (0..columns)
                        .map(|_| (random.unit() < 0.7).then(|| random.between(0.0, 10.0)))
                        .collect()
                })
                .collect();
            let value = |assigned: &[Option<usize>]| -> Option<(usize, f64)> {
                let mut sum = 0.0;
                let mut pairs = 0;
                for (i, j) in assigned.iter().enumerate() {
                    if let Some(j) = j {
                        sum += costs[i][*j]?;
                        pairs += 1;
                    }
                }
                Some((pairs, sum))
            };
            let (most, least) = all(rows, columns)
                .iter()
                .filter_map(|a| value(a))
                .fold((0, 0.0), |best, v| {
                    if v.0 > best.0 || (v.0 == best.0 && v.1 < best.1) {
                        v
                    } else {
                        best
                    }
                });
            let found = least_assignment(rows, columns, |i, j| costs[i][j], 0.0);
            let (pairs, sum) = value(&found).expect("only allowed pairs");
            assert_eq!(pairs, most, "as many pairs as possible: {costs:?}");
            assert!((sum - least).abs() < 1e-9, "{sum} where {least} is possible: {costs:?}");
        }
    }

    #[test]
    fn a_common_move_changes_nothing_where_the_nearest_would() {
        let places = [0.0, 1.0, 2.0, 3.0];
        for by in [0.0, 0.4, 0.6, 5.0, -100.0] {
            let squares = |i: usize, j: usize| Some((places[i] + by - places[j]) * (places[i] + by - places[j]));
            assert_eq!(
                least_assignment(4, 4, squares, 1e-9),
                (0..4).map(Some).collect::<Vec<_>>(),
                "moved by {by}"
            );
        }
    }

    #[test]
    fn the_order_decides_a_tie_and_not_the_rounding() {
        for noise in [0.0, 1e-12, -1e-12] {
            let cost = |_: usize, j: usize| Some(if j == 0 { 4.0 + noise } else { 4.0 });
            assert_eq!(least_assignment(1, 2, cost, 1e-9), vec![Some(0)]);
        }
        // Beyond the tolerance the cost decides.
        let cost = |_: usize, j: usize| Some(if j == 0 { 4.0 + 1e-6 } else { 4.0 });
        assert_eq!(least_assignment(1, 2, cost, 1e-9), vec![Some(1)]);
    }

    #[test]
    fn nothing_is_assigned_where_there_is_nothing_or_nothing_is_allowed() {
        let none = |_: usize, _: usize| None;
        assert_eq!(least_assignment(0, 3, none, 0.0), Vec::<Option<usize>>::new());
        assert_eq!(least_assignment(2, 0, none, 0.0), vec![None, None]);
        assert_eq!(least_assignment(2, 2, none, 0.0), vec![None, None]);
    }
}
