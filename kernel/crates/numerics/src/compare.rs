//! Comparisons of floating-point numbers: the only place of the kernel where `f64` meets a comparison operator on
//! behalf of a decision. Every other layer compares through these functions.
//!
//! A comparison of measured quantities (distances, angles, parameters from projections and intersections, signs of
//! dot products of measured directions) has three answers: less, within the tolerance, greater
//! ([`compare_with_tolerance`], [`classify`] against zero). `Within` means the measurement does not decide; the caller
//! handles it explicitly, with the knowledge of the construction (the end of a range is the end; the edge is its own)
//! or as a clean failure, never as one of the sides. A two-valued comparison (`a < b`, or `a < b − ε`) turns the noise
//! into a side: an ε only moves the point where the answer flips.
//!
//! Some quantities are not measurements: knots of the same curve, values of the same origin whose order the
//! construction guarantees, the nearer of two candidates where a tie changes nothing. They are compared exactly
//! ([`compare_exact`] and [`smaller_exact`], [`larger_exact`], [`smallest_exact`], [`largest_exact`], [`clamp_exact`]
//! built on it), and the call says why. An ε there makes the comparison intransitive (a ≈ b, b ≈ c, but a ≉ c), breaks
//! sorting and hides that one question is asked twice.
//!
//! There is one function for each kind of comparison, with the tolerance as an argument named at the call and derived
//! from the tolerance model (linear, angle times lever, parameter resolution, second order).
//!
//! The functions for the kinds of quantities live beside the types they compare: [`crate::Vec3::coincides`] and
//! [`crate::Vec3::side_within`] for points and directions (and those of [`crate::Vec2`]),
//! [`crate::compare_parameters`] and [`crate::Range`] for parameters, [`crate::touch_zone`] for touches.
//!
//! Comparisons with operators: this module is where the comparisons of the kernel are written, once each.

use std::cmp::Ordering;

/// The answer of a comparison of measured quantities: one side, or within the tolerance, where the measurement does not
/// decide.
///
/// # Cost
/// One byte, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Comparison {
    /// Less than the other by more than the tolerance.
    Less,
    /// Within the tolerance of the other: the measurement does not tell the sides apart.
    Within,
    /// Greater than the other by more than the tolerance.
    Greater,
}

impl Comparison {
    /// The answer of the comparison the other way round: `Less` and `Greater` swap, `Within` stays. The comparison is
    /// antisymmetric: `compare_with_tolerance(b, a, tol)` is `compare_with_tolerance(a, b, tol).reverse()`.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn reverse(self) -> Comparison {
        match self {
            Comparison::Less => Comparison::Greater,
            Comparison::Within => Comparison::Within,
            Comparison::Greater => Comparison::Less,
        }
    }

    /// True if the two answers are opposite sides, one `Less` and the other `Greater`: e.g. a function measured at two
    /// parameters changes its side between them. An answer `Within` has no side, so it is opposite to none.
    ///
    /// # Parameters
    /// - `other`: the other answer; the order of the two changes nothing.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Comparison, classify};
    ///
    /// let side = |value: f64| classify(value, 0.1);
    /// assert!(side(-1.0).is_opposite(side(2.0)));
    /// // 0.05 lies within the tolerance of 0: it has no side.
    /// assert!(!side(-1.0).is_opposite(side(0.05)));
    /// ```
    #[inline]
    pub fn is_opposite(self, other: Comparison) -> bool {
        match (self, other) {
            (Comparison::Less, Comparison::Greater) | (Comparison::Greater, Comparison::Less) => true,
            (Comparison::Within, _) | (_, Comparison::Within) => false,
            (Comparison::Less, Comparison::Less) | (Comparison::Greater, Comparison::Greater) => false,
        }
    }
}

/// Compares the measured quantities `a` and `b` with the tolerance `tol`: `Within` exactly if |a − b| ≤ tol,
/// otherwise the side on which `a` lies. Equal infinities are `Within`; an infinity against a finite value or the
/// opposite infinity lies on its side.
///
/// The tolerance is that of the model for the kind of quantity and its order, named and derived at the call, never a
/// literal: the linear resolution or a local tolerance for distances (the sum of the tolerances of two objects), angle
/// times lever for directions, [`crate::parameter_resolution_at`] for parameters, [`crate::second_order_reach`] for
/// touches. The caller handles `Within` explicitly (a `match` without a default arm): with the knowledge of the
/// construction or as a clean failure.
///
/// # Preconditions
/// `a` and `b` are not NaN; `tol` ≥ 0 and finite.
///
/// # Cost
/// O(1).
#[inline]
pub fn compare_with_tolerance(a: f64, b: f64, tol: f64) -> Comparison {
    if a.is_nan() || b.is_nan() {
        not_numbers("measured quantities", a, b, "");
    }
    if !(tol >= 0.0 && tol.is_finite()) {
        not_a_tolerance(tol);
    }
    // The operators here are the comparison itself: |a − b| against the tolerance, then the side. Equal infinities
    // have no difference (∞ − ∞ is NaN), and are equal.
    if a == b || (a - b).abs() <= tol {
        Comparison::Within
    } else if a < b {
        Comparison::Less
    } else {
        Comparison::Greater
    }
}

/// Classifies the measured quantity `value` against zero with the tolerance `tol`: the sign of `value`, `Within` where
/// |value| ≤ tol. [`compare_with_tolerance`] against 0, with the same contract.
///
/// E.g. the orientation of three points by the signed area of their triangle: an area, so its tolerance is a length
/// times a length, the linear resolution (or the tolerance of the points) times the size of the triangle,
/// `classify(signed_area, tol * size)`; the sign of a determinant alike, with the tolerance of its order.
///
/// # Preconditions
/// `value` is not NaN; `tol` ≥ 0 and finite.
///
/// # Cost
/// O(1).
#[inline]
pub fn classify(value: f64, tol: f64) -> Comparison {
    compare_with_tolerance(value, 0.0, tol)
}

/// Compares `a` and `b` exactly, for quantities that are exactly comparable: knots of the same curve, values of the
/// same origin whose order the construction guarantees, the nearer of two candidates where a tie changes nothing.
/// −0 and +0 are `Equal`.
///
/// `reason` says at the call why the quantities are exactly comparable, as a non-empty string literal (a lint of the
/// kernel checks that). It is not evaluated; it appears only in the message of a violated precondition, which aborts
/// out of line, in a cold function, so the reason costs nothing at run time.
///
/// # Preconditions
/// `a` and `b` are not NaN: NaN is a bug, not `Equal`.
///
/// # Cost
/// O(1).
#[inline]
pub fn compare_exact(a: f64, b: f64, reason: &'static str) -> Ordering {
    if a.is_nan() || b.is_nan() {
        not_numbers("exactly comparable quantities", a, b, reason);
    }
    // The operators here are the exact comparison itself.
    if a < b {
        Ordering::Less
    } else if a > b {
        Ordering::Greater
    } else {
        Ordering::Equal
    }
}

/// The sign of a certified bound of a quantity, exactly: the bound is the decision, and a bound of 0 decides nothing. A
/// lower bound that is `Greater` proves the quantity positive, an upper bound that is `Less` proves it negative
/// ([`proven_sign`] for both at once).
///
/// # Parameters
/// - `bound`: the bound, with its rounding already counted in.
///
/// # Returns
/// The side of zero the bound lies on; `Equal` for −0 and +0.
///
/// # Preconditions
/// `bound` is not NaN.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use std::cmp::Ordering;
///
/// use pm_numerics::sign_of_bound;
///
/// // A lower bound above zero proves the quantity positive, one at zero does not.
/// assert_eq!(sign_of_bound(1e-300), Ordering::Greater);
/// assert_eq!(sign_of_bound(0.0), Ordering::Equal);
/// ```
#[inline]
pub fn sign_of_bound(bound: f64) -> Ordering {
    compare_exact(
        bound,
        0.0,
        "a certified bound against zero: the bound is the decision, and a bound of zero decides nothing",
    )
}

/// The sign of a quantity between two certified bounds, where they prove it: `Greater` where the lower one is positive,
/// `Less` where the upper one is negative, `Equal` where neither is, so that the quantity may be zero.
///
/// # Parameters
/// - `lower`: a certified lower bound of the quantity.
/// - `upper`: a certified upper bound of the quantity.
///
/// # Returns
/// The proven sign, `Equal` where nothing is proven.
///
/// # Preconditions
/// The bounds are not NaN.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use std::cmp::Ordering;
///
/// use pm_numerics::proven_sign;
///
/// assert_eq!(proven_sign(0.5, 2.0), Ordering::Greater);
/// assert_eq!(proven_sign(-2.0, -0.5), Ordering::Less);
/// // The quantity may be zero: at an end of the bounds as between them.
/// assert_eq!(proven_sign(-0.5, 2.0), Ordering::Equal);
/// assert_eq!(proven_sign(0.0, 2.0), Ordering::Equal);
/// ```
#[inline]
pub fn proven_sign(lower: f64, upper: f64) -> Ordering {
    if sign_of_bound(lower) == Ordering::Greater {
        Ordering::Greater
    } else if sign_of_bound(upper) == Ordering::Less {
        Ordering::Less
    } else {
        Ordering::Equal
    }
}

/// How many of the numbers `ascending` are at most `x`, compared exactly: the place of a parameter among the knots of its
/// own vector. The count of `partition_point` for the comparison ≤.
///
/// # Preconditions
/// `ascending` does not fall and `x` is exactly comparable with its numbers; none of them is NaN.
///
/// # Cost
/// Halves the numbers down to [`COUNTED`], then counts without a branch, side by side in the lanes of a vector where the
/// platform has them: where a parameter falls is not to be guessed, and a wrong guess costs more than the count.
///
/// # Examples
/// ```
/// use pm_numerics::count_at_most;
///
/// assert_eq!(count_at_most(&[0.0, 0.0, 1.0, 2.0], 1.0), 3);
/// assert_eq!(count_at_most(&[0.0, 0.0, 1.0, 2.0], -1.0), 0);
/// ```
#[inline]
pub fn count_at_most(ascending: &[f64], x: f64) -> usize {
    let (mut below, mut rest) = (0, ascending);
    while rest.len() > COUNTED {
        let (low, high) = rest.split_at(rest.len() / 2);
        if low[low.len() - 1] <= x {
            below += low.len();
            rest = high;
        } else {
            rest = low;
        }
    }
    below + rest.iter().map(|&number| usize::from(number <= x)).sum::<usize>()
}

/// How many numbers [`count_at_most`] counts instead of halving them further: 32, eight steps of a vector of four, about
/// as long as two halvings.
const COUNTED: usize = 32;

/// The smaller of `a` and `b`, compared exactly ([`compare_exact`]); `a` where they are equal. Instead of `f64::min`,
/// with the reason why they are exactly comparable at the call.
///
/// # Preconditions
/// `a` and `b` are not NaN.
///
/// # Cost
/// O(1).
#[inline]
pub fn smaller_exact(a: f64, b: f64, reason: &'static str) -> f64 {
    match compare_exact(a, b, reason) {
        Ordering::Less | Ordering::Equal => a,
        Ordering::Greater => b,
    }
}

/// The larger of `a` and `b`, compared exactly ([`compare_exact`]); `a` where they are equal. Instead of `f64::max`,
/// with the reason why they are exactly comparable at the call.
///
/// # Preconditions
/// `a` and `b` are not NaN.
///
/// # Cost
/// O(1).
#[inline]
pub fn larger_exact(a: f64, b: f64, reason: &'static str) -> f64 {
    match compare_exact(a, b, reason) {
        Ordering::Greater | Ordering::Equal => a,
        Ordering::Less => b,
    }
}

/// The smallest of `values` and `ceiling`, compared exactly ([`compare_exact`]): `ceiling` without values, or where no
/// value lies below it. Where values are equal, the earliest; `ceiling` before all of them.
///
/// The ceiling is part of the call, not a fallback for no values: it may be a value of its own, a bound or an infinity.
///
/// # Preconditions
/// `ceiling` and every value are not NaN.
///
/// # Cost
/// O(n) for n values, without allocation.
#[inline]
pub fn smallest_exact(values: impl IntoIterator<Item = f64>, ceiling: f64, reason: &'static str) -> f64 {
    values
        .into_iter()
        .fold(ceiling, |smallest, value| smaller_exact(smallest, value, reason))
}

/// The largest of `values` and `floor`, compared exactly ([`compare_exact`]): `floor` without values, or where no
/// value lies above it. Where values are equal, the earliest; `floor` before all of them.
///
/// The floor is part of the call, not a fallback for no values: it may be a value of its own, a bound or an infinity
/// (0 loses negative values).
///
/// # Preconditions
/// `floor` and every value are not NaN.
///
/// # Cost
/// O(n) for n values, without allocation.
#[inline]
pub fn largest_exact(values: impl IntoIterator<Item = f64>, floor: f64, reason: &'static str) -> f64 {
    values
        .into_iter()
        .fold(floor, |largest, value| larger_exact(largest, value, reason))
}

/// The place of the first of the measured `values` that lies within `tol` of the least of them: the least value, where
/// the values within the tolerance of it are a tie that their order decides, the knowledge of the construction that
/// put them in that order (e.g. the order of the points of a loop). The least is found exactly, so that the answer
/// does not depend on the order in which near values are met: a tolerance is not transitive, and a running minimum
/// with a tolerance could drift along a chain of values each within the tolerance of the one before.
///
/// # Parameters
/// - `values`: the measured values, in the order that decides a tie.
/// - `tol`: the tolerance of the values, as for [`compare_with_tolerance`].
///
/// # Returns
/// The place in `values` of the first value within `tol` of the least.
///
/// # Preconditions
/// `values` is not empty and holds no NaN; `tol` ≥ 0 and finite.
///
/// # Cost
/// O(n) for n values, without allocation.
///
/// # Examples
/// ```
/// use pm_numerics::first_of_least;
///
/// // 2.0 and 2.05 tie within 0.1, and the first of them is taken; 1.0 is the least without a rival.
/// assert_eq!(first_of_least(&[3.0, 2.05, 2.0], 0.1), 1);
/// assert_eq!(first_of_least(&[3.0, 1.0, 2.0], 0.1), 1);
/// ```
pub fn first_of_least(values: &[f64], tol: f64) -> usize {
    assert!(!values.is_empty(), "the least of no values");
    let least = smallest_exact(
        values.iter().copied(),
        f64::INFINITY,
        "measured values, the least of which the others are compared against with the tolerance",
    );
    values
        .iter()
        .position(|&value| match compare_with_tolerance(value, least, tol) {
            // Nothing lies below the least; within its tolerance a value ties with it.
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        })
        .expect("the least value lies within the tolerance of itself")
}

/// Which samples of a function g of one variable are a nearest approach of g to zero that the samples take as their
/// own, by the sides of g and of its slope: for the samples at the ascending parameters `at`, with `sides` the side of
/// g at each against its tolerance and `slope_side(i, lever)` the side of the slope g′ at sample i by the change it
/// makes over `lever`, a length of the parameter, against the same tolerance (the angle times the lever of a rate).
///
/// A sample is flat where g lies off zero (`sides` not `Within`) and its slope lies within its tolerance over the
/// shorter of the gaps to its neighbours: g runs flat across that gap, so an extremum of g there lies at the sample
/// within the tolerance, and the gap is not searched. A stretch of neighbouring flat samples is a nearest approach
/// where g comes towards zero before it and leaves it after it: the slope of the sample before the stretch, over its
/// gap to the stretch, lies on the side opposite to that of g, and that of the sample after it on the side of g, each
/// beyond its tolerance; where the stretch reaches an end of the samples only the side that has a neighbour counts (a
/// function that leaves the end towards zero crosses it or comes closest beyond the stretch). Every sample of such a
/// stretch takes the approach; no other sample does. A flat stretch with slopes of one side about it is no extremum
/// (g passes through it monotonely, a crossing at a small angle where it changes its sign), one with slopes away from
/// zero on both sides a farthest place, and one beside a sample of g within its tolerance leaves the approach to that
/// sample, a zero of g itself, whatever the slope there. The rule of the sides is that of
/// [`crate::Lipschitz::isolate_curved`]: a value within its tolerance has no side, and its slope is not asked.
///
/// # Returns
/// Per sample whether it takes a nearest approach.
///
/// # Preconditions
/// `at` ascends (not strictly) and has as many entries as `sides`; `slope_side` follows the contract above. It is
/// called only for samples whose side is not `Within`.
///
/// # Cost
/// O(n) for n samples, two calls of `slope_side` per sample at most, two allocations (the flat samples and the
/// result).
///
/// # Examples
/// ```
/// use pm_numerics::{Comparison, classify, nearest_approaches};
///
/// // g = (t − 1)² + 0.5 sampled at 0, 1, 2: its slope vanishes at 1, falls before and rises after: an approach.
/// let at = [0.0, 1.0, 2.0];
/// let g = |t: f64| (t - 1.0) * (t - 1.0) + 0.5;
/// let slope = |t: f64| 2.0 * (t - 1.0);
/// let sides: Vec<Comparison> = at.iter().map(|&t| classify(g(t), 1e-9)).collect();
/// let takes = nearest_approaches(&at, &sides, |i, lever| classify(slope(at[i]) * lever, 1e-9));
/// assert_eq!(takes, vec![false, true, false]);
/// ```
pub fn nearest_approaches(
    at: &[f64],
    sides: &[Comparison],
    slope_side: impl Fn(usize, f64) -> Comparison,
) -> Vec<bool> {
    let n = at.len();
    assert_eq!(sides.len(), n, "a side of g per sample");
    assert!(
        at.windows(2).all(|w| w[0] <= w[1]),
        "the parameters of the samples ascend, got {at:?}"
    );
    let gap = |i: usize, j: usize| at[j] - at[i];
    let flat: Vec<bool> = (0..n)
        .map(|i| {
            // The shorter of the gaps beside the sample; a single sample has none, and its slope says nothing over one.
            let lever = match (i.checked_sub(1), (i + 1 < n).then_some(i + 1)) {
                (Some(h), Some(j)) => {
                    smaller_exact(gap(h, i), gap(i, j), "gaps beside a sample, the shorter one decides")
                }
                (Some(h), None) => gap(h, i),
                (None, Some(j)) => gap(i, j),
                (None, None) => 0.0,
            };
            match sides[i] {
                Comparison::Within => false,
                Comparison::Less | Comparison::Greater => match slope_side(i, lever) {
                    Comparison::Within => true,
                    Comparison::Less | Comparison::Greater => false,
                },
            }
        })
        .collect();
    // Whether the sample `h` beside a stretch, over its gap `lever` to the stretch, leads into it with a slope on the
    // side `want`; no neighbour there (an end of the samples) leads from either side. A neighbour of g within its
    // tolerance takes the approach itself, a zero of g, whatever its slope.
    let leads = |h: Option<usize>, lever: f64, want: Comparison| match h {
        None => true,
        Some(h) => match sides[h] {
            Comparison::Within => false,
            Comparison::Less | Comparison::Greater => match slope_side(h, lever) {
                s @ (Comparison::Less | Comparison::Greater) => s == want,
                // A neighbour off zero whose slope is within its tolerance over its gap to the stretch is flat over
                // its shorter gap too and belongs to the stretch; a contract of `slope_side` that breaks this gives no
                // approach.
                Comparison::Within => false,
            },
        },
    };
    let mut takes = vec![false; n];
    let mut p = 0;
    while p < n {
        if !flat[p] {
            p += 1;
            continue;
        }
        let mut q = p;
        while q + 1 < n && flat[q + 1] {
            q += 1;
        }
        let before = p.checked_sub(1);
        let after = (q + 1 < n).then_some(q + 1);
        let lever_before = before.map_or(0.0, |h| gap(h, p));
        let lever_after = after.map_or(0.0, |j| gap(q, j));
        for (i, t) in takes.iter_mut().enumerate().take(q + 1).skip(p) {
            *t = leads(before, lever_before, sides[i].reverse()) && leads(after, lever_after, sides[i]);
        }
        p = q + 1;
    }
    takes
}

/// The places in `targets` assigned to `values`, ascending strictly, so that the sum of |value − target| over the
/// pairs is least: an order-preserving assignment by dynamic programming. Sums within `tol` per pair of the least one
/// are a tie, resolved by the order of the targets: the earlier ones, the knowledge of the construction as for
/// [`first_of_least`]. Where every value has a nearest target of its own and these ascend, they are the answer, because
/// each term of the sum is then least on its own.
///
/// # Parameters
/// - `values`: ascending values, each to be assigned a target.
/// - `targets`: ascending targets, at least as many as there are values.
/// - `tol`: the tolerance of one difference.
///
/// # Returns
/// Per value the place of its target, strictly ascending.
///
/// # Preconditions
/// `targets` has at least as many entries as `values`; no NaN; `tol` ≥ 0.
///
/// # Cost
/// O(a · b) time and memory for a values and b targets.
///
/// # Examples
/// ```
/// use pm_numerics::least_ordered_assignment;
///
/// // 0.30 and 0.31 are both nearest to 0.305; in order, the second takes the next target.
/// assert_eq!(least_ordered_assignment(&[0.30, 0.31], &[0.305, 0.4, 0.6], 1e-9), vec![0, 1]);
/// ```
pub fn least_ordered_assignment(values: &[f64], targets: &[f64], tol: f64) -> Vec<usize> {
    let (a, b) = (values.len(), targets.len());
    assert!(a <= b, "{a} values are assigned to {b} targets, one each");
    if a == 0 {
        return Vec::new();
    }
    // `best[i][j]`: the least sum for the values up to i with value i assigned to target j, where a target is left
    // for every later value; `from[i][j]`: the target of value i − 1 on that way.
    // Only the entries from i to b − a + i of row i are reached; the others stay unread.
    let mut best = vec![vec![0.0; b]; a];
    let mut from = vec![vec![0usize; b]; a];
    for j in 0..=b - a {
        best[0][j] = (values[0] - targets[j]).abs();
    }
    for i in 1..a {
        // The least sum of value i − 1 over the targets before j, kept as j grows: the earliest within the tolerance
        // of a tie, a sum of i differences.
        let ties = tol * i as f64;
        let (mut least, mut at) = (best[i - 1][i - 1], i - 1);
        for j in i..=b - a + i {
            let candidate = best[i - 1][j - 1];
            match compare_with_tolerance(candidate, least, ties) {
                Comparison::Less => (least, at) = (candidate, j - 1),
                Comparison::Within | Comparison::Greater => {}
            }
            best[i][j] = least + (values[i] - targets[j]).abs();
            from[i][j] = at;
        }
    }
    let last = &best[a - 1][a - 1..=b - 1];
    let mut j = a - 1 + first_of_least(last, tol * a as f64);
    let mut assigned = vec![0; a];
    for i in (0..a).rev() {
        assigned[i] = j;
        j = from[i][j];
    }
    assigned
}

/// True if two values of floating-point numbers (a point, a vector, an optional or a slice of parameters) are equal
/// number by number, with the reason why an exact comparison is right at the call, as for [`compare_exact`]: values
/// of one origin, copied and not computed again, a definition compared with a definition, or a number that is exactly
/// 0 by its construction.
///
/// # Cost
/// That of `==` on the type.
#[inline]
pub fn equal_exact<T: PartialEq + ?Sized>(a: &T, b: &T, reason: &'static str) -> bool {
    assert!(!reason.is_empty(), "an exact comparison says why it is right");
    a == b
}

/// `value` restricted to [lo, hi], compared exactly ([`compare_exact`]): lo below it, hi above it, `value` itself
/// within. Instead of `f64::clamp`, with the reason why they are exactly comparable at the call.
///
/// # Preconditions
/// `value`, `lo` and `hi` are not NaN; lo ≤ hi.
///
/// # Cost
/// O(1).
#[inline]
pub fn clamp_exact(value: f64, lo: f64, hi: f64, reason: &'static str) -> f64 {
    if compare_exact(lo, hi, reason) == Ordering::Greater {
        backwards(lo, hi, reason);
    }
    larger_exact(lo, smaller_exact(value, hi, reason), reason)
}

/// Aborts on a comparison of quantities that are no numbers, naming them and, for an exact comparison, its reason.
#[cold]
#[inline(never)]
#[track_caller]
fn not_numbers(what: &str, a: f64, b: f64, reason: &str) -> ! {
    if reason.is_empty() {
        panic!("{what} are numbers, got {a} and {b}")
    }
    panic!("{what} are numbers, got {a} and {b} ({reason})")
}

/// Aborts on a tolerance that is negative, infinite or NaN; out of line for the reason of [`not_numbers`].
#[cold]
#[inline(never)]
#[track_caller]
fn not_a_tolerance(tol: f64) -> ! {
    panic!("a tolerance is finite and not negative, got {tol}")
}

/// Aborts on a range [lo, hi] with lo > hi to clamp to; out of line for the reason of [`not_numbers`].
#[cold]
#[inline(never)]
#[track_caller]
fn backwards(lo: f64, hi: f64, reason: &str) -> ! {
    panic!("a value is clamped to a range [lo, hi] with lo ≤ hi, got [{lo}, {hi}] ({reason})")
}

#[cfg(test)]
mod tests {
    use super::*;

    const REASON: &str = "values of a test";

    #[test]
    fn the_first_of_the_values_within_the_tolerance_of_the_least_is_taken() {
        // The least without a rival.
        assert_eq!(first_of_least(&[3.0, 1.0, 2.0], 0.1), 1);
        // A tie within the tolerance: the first in the order of the values, also before the least itself.
        assert_eq!(first_of_least(&[3.0, 2.05, 2.0], 0.1), 1);
        assert_eq!(first_of_least(&[2.0, 2.05, 3.0], 0.1), 0);
        // Against the least, not against a running minimum: 1.08 lies within 0.1 of 1.0, 1.16 only of 1.08.
        assert_eq!(first_of_least(&[1.16, 1.08, 1.0], 0.1), 1);
        // A single value, and equal values.
        assert_eq!(first_of_least(&[5.0], 0.0), 0);
        assert_eq!(first_of_least(&[4.0, 4.0], 0.0), 0);
    }

    #[test]
    #[should_panic(expected = "the least of no values")]
    fn no_values_have_no_least() {
        first_of_least(&[], 0.1);
    }

    #[test]
    fn values_are_equal_number_by_number() {
        let reason = "the same numbers";
        assert!(equal_exact(&Some(1.5), &Some(1.5), reason));
        assert!(!equal_exact(&Some(1.5), &None, reason));
        assert!(equal_exact(&[1.0, 2.0][..], &[1.0, 2.0][..], reason));
        assert!(!equal_exact(&[1.0, 2.0][..], &[1.0, 2.5][..], reason));
    }

    #[test]
    fn only_less_and_greater_are_opposite() {
        let all = [Comparison::Less, Comparison::Within, Comparison::Greater];
        for a in all {
            for b in all {
                let sides = a != Comparison::Within && b != Comparison::Within;
                assert_eq!(a.is_opposite(b), sides && a != b, "{a:?} against {b:?}");
            }
        }
    }

    #[test]
    fn a_bound_proves_a_sign_only_beyond_zero() {
        assert_eq!(sign_of_bound(f64::MIN_POSITIVE), Ordering::Greater);
        assert_eq!(sign_of_bound(-f64::MIN_POSITIVE), Ordering::Less);
        assert_eq!(sign_of_bound(-0.0), Ordering::Equal);
        assert_eq!(proven_sign(f64::MIN_POSITIVE, f64::INFINITY), Ordering::Greater);
        assert_eq!(proven_sign(f64::NEG_INFINITY, -f64::MIN_POSITIVE), Ordering::Less);
        // Zero at either bound, between them and as both.
        for (lower, upper) in [(0.0, 1.0), (-1.0, 0.0), (-1.0, 1.0), (0.0, 0.0)] {
            assert_eq!(proven_sign(lower, upper), Ordering::Equal);
        }
    }

    #[test]
    fn a_comparison_has_three_answers_and_the_bounds_are_within() {
        let tol = 0.25;
        assert_eq!(compare_with_tolerance(1.0, 2.0, tol), Comparison::Less);
        assert_eq!(compare_with_tolerance(2.0, 2.1, tol), Comparison::Within);
        assert_eq!(compare_with_tolerance(3.0, 2.0, tol), Comparison::Greater);
        // |a − b| = tol exactly (all three numbers are exact in binary) is within, on both sides.
        assert_eq!(compare_with_tolerance(2.25, 2.0, tol), Comparison::Within);
        assert_eq!(compare_with_tolerance(1.75, 2.0, tol), Comparison::Within);
        // One ulp beyond the bound is outside.
        assert_eq!(compare_with_tolerance(2.25f64.next_up(), 2.0, tol), Comparison::Greater);
        assert_eq!(compare_with_tolerance(1.75f64.next_down(), 2.0, tol), Comparison::Less);
    }

    #[test]
    fn the_comparison_the_other_way_round_is_the_reverse() {
        let values = [-3.0, -1e-9, -0.0, 0.0, 1e-9, 0.5, 2.0, f64::INFINITY, f64::NEG_INFINITY];
        for tol in [0.0, 1e-9, 1.0] {
            for a in values {
                for b in values {
                    assert_eq!(
                        compare_with_tolerance(b, a, tol),
                        compare_with_tolerance(a, b, tol).reverse(),
                        "{a} against {b} with {tol}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_comparison_without_tolerance_is_the_exact_one() {
        let values = [
            -3.0,
            -1e-300,
            -0.0,
            0.0,
            1e-300,
            0.5,
            2.0,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ];
        for a in values {
            for b in values {
                let exact = match compare_exact(a, b, REASON) {
                    Ordering::Less => Comparison::Less,
                    Ordering::Equal => Comparison::Within,
                    Ordering::Greater => Comparison::Greater,
                };
                assert_eq!(compare_with_tolerance(a, b, 0.0), exact, "{a} against {b}");
            }
        }
    }

    #[test]
    fn infinities_are_equal_to_themselves_and_lie_on_their_side() {
        let inf = f64::INFINITY;
        assert_eq!(compare_with_tolerance(inf, inf, 1.0), Comparison::Within);
        assert_eq!(compare_with_tolerance(-inf, -inf, 1.0), Comparison::Within);
        assert_eq!(compare_with_tolerance(-inf, inf, 1.0), Comparison::Less);
        assert_eq!(compare_with_tolerance(inf, 1e300, 1.0), Comparison::Greater);
    }

    #[test]
    fn classify_is_the_comparison_against_zero() {
        let tol = 1e-5;
        assert_eq!(classify(-1.0, tol), Comparison::Less);
        assert_eq!(classify(1e-6, tol), Comparison::Within);
        assert_eq!(classify(-1e-5, tol), Comparison::Within);
        assert_eq!(classify(2e-5, tol), Comparison::Greater);
        for value in [-2.0, -1e-5, -1e-6, -0.0, 0.0, 1e-6, 1e-5, 1.1e-5, 3.0] {
            for tol in [0.0, 1e-5, 1.0] {
                assert_eq!(
                    classify(value, tol),
                    compare_with_tolerance(value, 0.0, tol),
                    "{value} with {tol}"
                );
            }
        }
    }

    #[test]
    #[should_panic(expected = "measured quantities are numbers")]
    fn comparing_nan_is_a_bug() {
        let _ = compare_with_tolerance(f64::NAN, 1.0, 1e-5);
    }

    #[test]
    #[should_panic(expected = "a tolerance is finite and not negative")]
    fn a_negative_tolerance_is_a_bug() {
        let _ = classify(1.0, -1e-5);
    }

    #[test]
    #[should_panic(expected = "a tolerance is finite and not negative")]
    fn an_infinite_tolerance_is_a_bug() {
        let _ = classify(1.0, f64::INFINITY);
    }

    #[test]
    fn the_exact_comparison_is_the_order_of_the_numbers() {
        assert_eq!(compare_exact(1.0, 2.0, REASON), Ordering::Less);
        assert_eq!(compare_exact(2.0, 2.0, REASON), Ordering::Equal);
        assert_eq!(compare_exact(2.0f64.next_up(), 2.0, REASON), Ordering::Greater);
        assert_eq!(compare_exact(-0.0, 0.0, REASON), Ordering::Equal, "the zeros are equal");
        let values = [-3.0, -1e-300, 0.0, 1e-300, 0.5, f64::INFINITY, f64::NEG_INFINITY];
        for a in values {
            for b in values {
                assert_eq!(Some(compare_exact(a, b, REASON)), a.partial_cmp(&b), "{a} against {b}");
            }
        }
    }

    #[test]
    #[should_panic(expected = "exactly comparable quantities are numbers, got NaN and 1 (values of a test)")]
    fn comparing_nan_exactly_is_a_bug_and_names_the_reason() {
        let _ = compare_exact(f64::NAN, 1.0, REASON);
    }

    #[test]
    fn smaller_larger_and_clamp_are_those_of_f64() {
        let values = [-3.0, -1e-300, 0.0, 1e-300, 0.5, 2.0, f64::INFINITY, f64::NEG_INFINITY];
        for a in values {
            for b in values {
                assert_eq!(smaller_exact(a, b, REASON), a.min(b), "the smaller of {a} and {b}");
                assert_eq!(larger_exact(a, b, REASON), a.max(b), "the larger of {a} and {b}");
            }
        }
        for value in values {
            for (lo, hi) in [(-1.0, 1.0), (0.0, 0.0), (0.5, f64::INFINITY), (f64::NEG_INFINITY, 2.0)] {
                assert_eq!(
                    clamp_exact(value, lo, hi, REASON),
                    value.clamp(lo, hi),
                    "{value} into [{lo}, {hi}]"
                );
            }
        }
        // Where they are equal, the first; the zeros tell which.
        assert!(smaller_exact(-0.0, 0.0, REASON).is_sign_negative());
        assert!(larger_exact(0.0, -0.0, REASON).is_sign_positive());
    }

    #[test]
    fn without_values_the_smallest_is_the_ceiling_and_the_largest_the_floor() {
        assert_eq!(smallest_exact([], 2.0, REASON), 2.0);
        assert_eq!(largest_exact([], -2.0, REASON), -2.0);
        assert_eq!(smallest_exact([], f64::INFINITY, REASON), f64::INFINITY);
        assert_eq!(largest_exact([], f64::NEG_INFINITY, REASON), f64::NEG_INFINITY);
    }

    #[test]
    fn the_smallest_and_the_largest_are_the_pairs_folded() {
        let values = [0.5, -3.0, 2.0, -1e-300, 2.0];
        for bound in [-4.0, 0.0, 1.0, 3.0, f64::INFINITY, f64::NEG_INFINITY] {
            let smallest = values.iter().fold(bound, |m: f64, &v| smaller_exact(m, v, REASON));
            let largest = values.iter().fold(bound, |m: f64, &v| larger_exact(m, v, REASON));
            assert_eq!(smallest_exact(values, bound, REASON), smallest, "below {bound}");
            assert_eq!(largest_exact(values, bound, REASON), largest, "above {bound}");
        }
    }

    #[test]
    fn a_bound_beyond_the_values_stands_and_a_value_beyond_it_replaces_it() {
        assert_eq!(largest_exact([-3.0, -2.0], 0.0, REASON), 0.0, "0 loses negative values");
        assert_eq!(largest_exact([-3.0, -2.0], f64::NEG_INFINITY, REASON), -2.0);
        assert_eq!(smallest_exact([3.0, 2.0], 0.0, REASON), 0.0);
        assert_eq!(smallest_exact([3.0, 2.0], f64::INFINITY, REASON), 2.0);
    }

    #[test]
    fn where_they_tie_the_bound_comes_first() {
        // The zeros are equal, and their signs tell which one stood.
        assert!(largest_exact([-0.0], 0.0, REASON).is_sign_positive());
        assert!(largest_exact([0.0], -0.0, REASON).is_sign_negative());
        assert!(smallest_exact([0.0], -0.0, REASON).is_sign_negative());
        assert!(smallest_exact([-0.0], 0.0, REASON).is_sign_positive());
        // Among values, the earliest.
        assert!(largest_exact([0.0, -0.0], f64::NEG_INFINITY, REASON).is_sign_positive());
        assert!(smallest_exact([-0.0, 0.0], f64::INFINITY, REASON).is_sign_negative());
    }

    #[test]
    #[should_panic(expected = "exactly comparable quantities are numbers, got 0 and NaN (values of a test)")]
    fn a_largest_among_nan_is_a_bug_and_names_the_reason() {
        let _ = largest_exact([-1.0, f64::NAN], 0.0, REASON);
    }

    #[test]
    #[should_panic(expected = "exactly comparable quantities are numbers, got 0 and NaN (values of a test)")]
    fn a_smallest_among_nan_is_a_bug_and_names_the_reason() {
        let _ = smallest_exact([1.0, f64::NAN], 0.0, REASON);
    }

    #[test]
    #[should_panic(expected = "with lo ≤ hi, got [1, 0]")]
    fn clamping_to_an_empty_range_is_a_bug() {
        let _ = clamp_exact(0.5, 1.0, 0.0, REASON);
    }

    #[test]
    fn the_least_ordered_assignment() {
        // Each value nearest to a target of its own: the nearest ones, as each term is least on its own.
        assert_eq!(
            least_ordered_assignment(&[0.2, 0.5, 0.9], &[0.1, 0.22, 0.4, 0.55, 0.8, 0.95], 1e-9),
            vec![1, 3, 5]
        );
        // Two values nearest to one target: the order costs the least sum, here the second value to the next target.
        assert_eq!(
            least_ordered_assignment(&[0.30, 0.31], &[0.1, 0.305, 0.6], 1e-9),
            vec![0, 1]
        );
        assert_eq!(
            least_ordered_assignment(&[0.30, 0.31], &[0.305, 0.4, 0.6], 1e-9),
            vec![0, 1]
        );
        // As many targets as values: each to its own, in order.
        assert_eq!(least_ordered_assignment(&[0.9, 0.95], &[0.1, 0.2], 1e-9), vec![0, 1]);
        // No values.
        assert_eq!(least_ordered_assignment(&[], &[0.5], 1e-9), Vec::<usize>::new());
        // A tie: 0.5 lies midway between 0.4 and 0.6; within the tolerance the earlier target is taken.
        assert_eq!(least_ordered_assignment(&[0.5], &[0.4, 0.6], 1e-9), vec![0]);
        assert_eq!(least_ordered_assignment(&[0.5 + 1e-12], &[0.4, 0.6], 1e-9), vec![0]);
        assert_eq!(least_ordered_assignment(&[0.5 + 1e-6], &[0.4, 0.6], 1e-9), vec![1]);
    }
}
#[cfg(test)]
mod nearest_approach_tests {
    use super::*;

    /// The tolerance of the samples of the tests.
    const TOL: f64 = 1e-9;

    /// The nearest approaches of g with the slope `slope` at the parameters `at`.
    fn approaches(at: &[f64], g: impl Fn(f64) -> f64, slope: impl Fn(f64) -> f64) -> Vec<bool> {
        let sides: Vec<Comparison> = at.iter().map(|&t| classify(g(t), TOL)).collect();
        nearest_approaches(at, &sides, |i, lever| classify(slope(at[i]) * lever, TOL))
    }

    #[test]
    fn a_minimum_of_the_distance_on_a_sample_is_its_approach_on_either_side_of_zero_and_a_maximum_is_not() {
        let at = [0.0, 1.0, 2.0];
        let up = |t: f64| (t - 1.0) * (t - 1.0) + 0.5;
        let slope = |t: f64| 2.0 * (t - 1.0);
        assert_eq!(approaches(&at, up, slope), vec![false, true, false]);
        // Below zero, the nearest approach is the maximum of g.
        assert_eq!(approaches(&at, |t| -up(t), |t| -slope(t)), vec![false, true, false]);
        // The farthest place above zero takes nothing.
        assert_eq!(
            approaches(&at, |t| 2.0 - (t - 1.0) * (t - 1.0), |t| -slope(t)),
            vec![false; 3]
        );
    }

    #[test]
    fn a_flat_sample_of_a_monotone_function_is_no_approach_however_short_its_gaps() {
        // g = 1 + (t − 1)³ is flat at 1 and rises on both sides; with samples a millionth apart about 1 even a slope
        // of some size is flat over the lever, and still no sample takes an approach.
        let cube = |t: f64| 1.0 + (t - 1.0) * (t - 1.0) * (t - 1.0);
        let slope = |t: f64| 3.0 * (t - 1.0) * (t - 1.0);
        assert_eq!(approaches(&[0.0, 1.0, 2.0], cube, slope), vec![false; 3]);
        let dense = [0.0, 1.0 - 1e-6, 1.0, 1.0 + 1e-6, 2.0];
        assert_eq!(approaches(&dense, cube, slope), vec![false; 5]);
    }

    #[test]
    fn a_flat_stretch_between_a_falling_and_a_rising_slope_is_one_approach_of_all_its_samples() {
        // A plateau of g = 0.5 over [1, 3] between a falling and a rising part, sampled at 0 … 4.
        let g = |t: f64| {
            0.5 + if t < 1.0 {
                1.0 - t
            } else if t > 3.0 {
                t - 3.0
            } else {
                0.0
            }
        };
        let slope = |t: f64| {
            if t < 1.0 {
                -1.0
            } else if t > 3.0 {
                1.0
            } else {
                0.0
            }
        };
        let at = [0.0, 1.0, 2.0, 3.0, 4.0];
        // 1 and 3 are where the slope switches; their own slope there taken as 0 (the plateau's), so all three flat.
        assert_eq!(approaches(&at, g, slope), vec![false, true, true, true, false]);
    }

    #[test]
    fn at_an_end_of_the_samples_only_the_side_with_a_neighbour_counts() {
        // Flat at the first sample: an approach where g leaves the end away from zero, none where it comes towards it.
        let at = [0.0, 1.0, 2.0];
        assert_eq!(approaches(&at, |t| 0.5 + t * t, |t| 2.0 * t), vec![true, false, false]);
        assert_eq!(approaches(&at, |t| 0.5 - t * t, |t| -2.0 * t), vec![false; 3]);
        // A single sample has no gap: flat, and its own approach.
        assert_eq!(approaches(&[0.0], |_| 0.5, |_| 3.0), vec![true]);
    }

    #[test]
    fn a_stretch_beside_a_zero_of_g_leaves_the_approach_to_it_whatever_the_slope_there() {
        // g = −t + 7t² − 7t³ + 2t⁴ at 0, 1, 2: zero at 0 and falling there (g′ = −1), flat at 1 (g = 1, g′ = 0) and
        // rising at 2 (g′ = 7). The slopes about the flat sample are those of an approach, but the first sample lies
        // on zero: the place is its, and the flat sample takes nothing (it is a maximum of g). Lifted off zero by a
        // half, the same slopes make the flat sample an approach.
        let at = [0.0, 1.0, 2.0];
        let g = |t: f64| t * (-1.0 + t * (7.0 + t * (-7.0 + 2.0 * t)));
        let slope = |t: f64| -1.0 + t * (14.0 + t * (-21.0 + 8.0 * t));
        assert_eq!(approaches(&at, g, slope), vec![false; 3]);
        assert_eq!(approaches(&at, |t| g(t) + 0.5, slope), vec![false, true, false]);
    }

    #[test]
    #[should_panic(expected = "ascend")]
    fn samples_that_do_not_ascend_are_a_bug() {
        approaches(&[0.0, 2.0, 1.0], |t| t + 1.0, |_| 1.0);
    }

    #[test]
    fn a_stretch_beside_a_zero_of_g_leaves_the_approach_to_it() {
        // g within its tolerance at the first sample, flat at the second: the zero is the place, not the stretch.
        let at = [0.0, 1.0, 2.0];
        let sides = [Comparison::Within, Comparison::Greater, Comparison::Greater];
        let slopes = [Comparison::Within, Comparison::Within, Comparison::Greater];
        assert_eq!(nearest_approaches(&at, &sides, |i, _| slopes[i]), vec![false; 3]);
    }

    #[test]
    fn the_count_of_the_numbers_at_most_x_is_that_of_the_partition() {
        for length in [0, 1, 2, 31, 32, 33, 64, 65, 200] {
            // Every number twice, so that ties lie on either side of every halving.
            let ascending: Vec<f64> = (0..length).map(|i| (i / 2) as f64).collect();
            for x in (-1..=length + 1).flat_map(|i| [i as f64 / 2.0, i as f64 / 2.0 + 0.25]) {
                assert_eq!(
                    count_at_most(&ascending, x),
                    ascending.partition_point(|&number| number <= x),
                    "{length} numbers, {x}"
                );
            }
        }
    }
}
