//! The cubic B-spline through given points: the interpolating spline of a sketch, C2 everywhere, with its knots at the
//! nodes of its points.
//!
//! The steps of [`Nurbs::interpolating`]:
//!
//! 1. **Knots:** the nodes, simple, clamped at the ends of an open spline; a closed spline is periodic over them. A
//!    periodic cubic needs four control points, one per knot interval: a closed spline over fewer intervals gets every
//!    interval halved, which leaves the curve as it is.
//! 2. **Second derivatives:** the classical system of the C2 cubic spline in the second derivatives M at the nodes,
//!    h₍ᵢ₋₁₎·M₍ᵢ₋₁₎ + 2(h₍ᵢ₋₁₎ + hᵢ)·Mᵢ + hᵢ·M₍ᵢ₊₁₎ = 6(Δᵢ/hᵢ − Δ₍ᵢ₋₁₎/h₍ᵢ₋₁₎) at every inner node (h the widths of
//!    the intervals, Δ the differences of the values), and at an open end either the given first derivative D
//!    (2h₀·M₀ + h₀·M₁ = 6(Δ₀/h₀ − D) at the start, mirrored at the end) or M = 0 (a natural end). A closed spline has
//!    the condition of an inner node at every node, the last coupled with the first. The matrix is symmetric, strictly
//!    diagonally dominant with a positive diagonal and so positive definite: one Cholesky decomposition within its
//!    envelope, one solve per coordinate.
//! 3. **Pieces:** per interval the cubic after Hermite from the values and the first derivatives at its nodes, which
//!    follow from M, as Bézier points.
//! 4. **Control points:** control point j is the blossom of the spline at the knots j + 1, j + 2 and j + 3 (the
//!    dual functional of the B-spline basis), taken from the piece of the interval around their middle; the spline is
//!    C2 at every node, so the pieces on both sides of a node agree in every blossom that has the node among its
//!    arguments, which three consecutive knots around a node always have.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_numerics::{Cholesky, LINEAR_RESOLUTION, SymmetricEnvelope, Vector, compare_exact, larger_exact, sqrt};

use crate::bernstein::Segment;
use crate::fit::FitPoint;
use crate::knots::{KnotVector, NurbsError};
use crate::nurbs::Nurbs;
use crate::periodic::representative_from;

/// The degree of a spline through points ([`Nurbs::interpolating`]): cubic, the lowest degree with continuous
/// curvature.
pub const INTERPOLATION_DEGREE: usize = 3;

/// The number of control points of a periodic cubic, one per knot interval, at least: degree + 1.
const PERIODIC_MIN_INTERVALS: usize = INTERPOLATION_DEGREE + 1;

/// How the ends of a spline through points are fixed ([`Nurbs::interpolating`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CubicEnds<P> {
    /// An open spline from the first value to the last. At each end (start, end), the first derivative by the
    /// parameter where one is given (a clamped end), otherwise the second derivative zero (a natural end).
    Open([Option<P>; 2]),
    /// A closed spline: it returns to the first value at the last node and is C2 there as at every node, periodic over
    /// the range of the nodes.
    Closed,
}

/// The nodes of a spline through `points` by the centripetal rule: 0 at the first point, then the square roots of the
/// distances between consecutive points added up, divided by their sum, so that the last node is 1. The nodes of a
/// closed spline come from its points with the first repeated at the end.
///
/// The centripetal rule follows the points more closely than nodes by the distances themselves where the points turn
/// sharply, and spaces nodes closer where they lie close.
///
/// # Parameters
/// - `points`: the points in their order along the spline, at least two.
///
/// # Returns
/// One node per point, ascending from 0 to 1.
///
/// # Preconditions
/// At least two points; consecutive points differ, so that the nodes ascend strictly.
///
/// # Cost
/// One square root per pair of consecutive points; one allocation.
///
/// # Examples
/// ```
/// use pm_geometry::centripetal_nodes;
/// use pm_numerics::Vec2;
///
/// // Distances 1 and 4: their square roots 1 and 2 divide the range at a third.
/// let nodes = centripetal_nodes(&[Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(1.0, 4.0)]);
/// assert_eq!(nodes, vec![0.0, 1.0 / 3.0, 1.0]);
/// ```
pub fn centripetal_nodes<P: FitPoint>(points: &[P]) -> Vec<f64> {
    assert!(
        points.len() >= 2,
        "a spline runs through two points at least, got {}",
        points.len()
    );
    let mut nodes = Vec::with_capacity(points.len());
    nodes.push(0.0);
    let mut sum = 0.0;
    for pair in points.windows(2) {
        let d = pair[1] - pair[0];
        sum += sqrt(sqrt(d.dot(d)));
        nodes.push(sum);
    }
    assert!(
        compare_exact(
            sum,
            0.0,
            "a sum of square roots of distances, zero only if every point is the first"
        ) == Ordering::Greater,
        "the points of a spline differ"
    );
    for node in &mut nodes {
        *node /= sum;
    }
    let last = nodes.len() - 1;
    nodes[last] = 1.0;
    nodes
}

/// The nodes of a spline after its points moved: every interval changes as the distance of its two points does, so that
/// the spline runs over each span as fast as before against the others.
///
/// For a spline whose nodes are its own, as they are those of a curve it was cut out of or got a point more on. Kept as
/// they are, they would no longer fit the points: a span that got long would be run over in a short interval, so fast
/// that the curve shoots far past the points beside it. What comes out depends on where the points are and not on the
/// way they took there, up to rounding: points that come back bring the nodes back.
///
/// # Parameters
/// - `nodes`: the nodes before, ascending from 0 to 1, of a closed spline with one more for its return.
/// - `was`: the points before, one per node, those of a closed spline with the first repeated at the end.
/// - `is`: the points now, in the same order.
///
/// # Returns
/// One node per point, ascending from 0 to 1. Two points within the linear resolution of each other count as that far
/// apart, so that every span keeps an interval.
///
/// # Preconditions
/// At least two nodes, and as many points before and now.
///
/// # Cost
/// Two square roots per span; one allocation.
///
/// # Examples
/// ```
/// use pm_geometry::moved_nodes;
/// use pm_numerics::Vec2;
///
/// let [a, b, c] = [Vec2::new(0.0, 0.0), Vec2::new(4.0, 0.0), Vec2::new(8.0, 0.0)];
/// // The second span gets three times as long, and so does its interval against the first one.
/// let nodes = moved_nodes(&[0.0, 0.5, 1.0], &[a, b, c], &[a, b, Vec2::new(16.0, 0.0)]);
/// assert_eq!(nodes, vec![0.0, 0.25, 1.0]);
/// ```
pub fn moved_nodes<P: FitPoint>(nodes: &[f64], was: &[P], is: &[P]) -> Vec<f64> {
    assert!(
        nodes.len() >= 2 && nodes.len() == was.len() && nodes.len() == is.len(),
        "a spline has a point at every node, before and now: {} nodes, {} points before and {} now",
        nodes.len(),
        was.len(),
        is.len()
    );
    let distance = |pair: &[P]| {
        let d = pair[1] - pair[0];
        larger_exact(
            sqrt(d.dot(d)),
            LINEAR_RESOLUTION,
            "a distance against the shortest one that counts: at a tie both are the same",
        )
    };
    let mut moved = Vec::with_capacity(nodes.len());
    moved.push(0.0);
    let mut sum = 0.0;
    for ((interval, was), is) in nodes.windows(2).zip(was.windows(2)).zip(is.windows(2)) {
        sum += (interval[1] - interval[0]) * (distance(is) / distance(was));
        moved.push(sum);
    }
    for node in &mut moved {
        *node /= sum;
    }
    let last = moved.len() - 1;
    moved[last] = 1.0;
    moved
}

impl<P: FitPoint> Nurbs<P> {
    /// The cubic B-spline through `values` at the parameters `nodes`, C2 everywhere, with simple knots at the nodes,
    /// its ends fixed by `ends` ([`CubicEnds`]). See the module for the steps.
    ///
    /// # Parameters
    /// - `nodes`: the parameters at which the spline takes the values, ascending; for a closed spline the last node
    ///   ends the period and has no value of its own.
    /// - `values`: the values at the nodes, one per node (open) or one per node but the last (closed).
    /// - `ends`: how the ends are fixed: given first derivatives by the parameter or natural ends, or closed.
    ///
    /// # Returns
    /// The spline, open and continued beyond its ends (see the module of the NURBS), or periodic.
    ///
    /// # Preconditions
    /// At least two nodes for an open spline and three for a closed one; `values` has as many entries as `ends`
    /// requires; every value and derivative is finite.
    ///
    /// # Errors
    /// The error of the knots ([`KnotVector::new`]) where the nodes do not ascend strictly or lie within the parameter
    /// resolution of each other; [`NurbsError::Singular`] where the spline is not regular, e.g. a closed spline through
    /// two points, which runs back and forth on the line between them.
    ///
    /// # Cost
    /// O(n) for n nodes: one tridiagonal system (with corners for a closed spline) decomposed within its envelope, a
    /// solve per coordinate, a Bézier piece per interval and a blossom per control point; allocations of the system,
    /// the pieces and the curve, and the check of regularity of the curve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CubicEnds, CurveEval, NurbsCurve};
    /// use pm_numerics::Vec3;
    ///
    /// // Three points with natural ends: the curve passes through every one of them.
    /// let points = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.0), Vec3::new(2.0, 0.0, 0.0)];
    /// let natural = CubicEnds::Open([None, None]);
    /// let curve = NurbsCurve::interpolating(&[0.0, 0.5, 1.0], &points, natural).expect("regular");
    /// assert!(curve.eval(0.5).dist(points[1]) < 1e-12);
    /// assert!(curve.eval(1.0).dist(points[2]) < 1e-12);
    /// ```
    pub fn interpolating(nodes: &[f64], values: &[P], ends: CubicEnds<P>) -> Result<Nurbs<P>, NurbsError> {
        let closed = matches!(ends, CubicEnds::Closed);
        let intervals = nodes.len().saturating_sub(1);
        let expected = if closed { intervals } else { intervals + 1 };
        assert!(
            intervals >= if closed { 2 } else { 1 } && values.len() == expected,
            "a spline over {} nodes takes {expected} values, got {}",
            nodes.len(),
            values.len()
        );
        let knots = Arc::new(spline_knots(nodes, closed)?);
        let points = spline_points(&knots, nodes, values, ends);
        Nurbs::new(knots, points, Vec::new())
    }
}

/// Steps 2 to 4: the control points on `knots` of the cubic spline through `values` at `nodes` with its ends fixed by
/// `ends`, in the order of the knots. E.g. one line of the control points of a spline map through the nodes of a grid
/// ([`crate::SplineMap::through`]), where a line of values may be a single point, which is no regular curve.
///
/// # Preconditions
/// `nodes`, `values` and `ends` as for [`Nurbs::interpolating`]; `knots` are the knots of a spline over `nodes`: cubic,
/// simple at the nodes, clamped at the ends of an open spline and periodic over the range of the nodes of a closed
/// one, whose intervals they may halve.
///
/// # Cost
/// O(n) for n nodes: one tridiagonal system (with corners for a closed spline) decomposed within its envelope, a solve
/// per coordinate, a Bézier piece per interval and a blossom per control point.
pub(crate) fn spline_points<P: FitPoint>(
    knots: &KnotVector,
    nodes: &[f64],
    values: &[P],
    ends: CubicEnds<P>,
) -> Vec<P> {
    let closed = matches!(ends, CubicEnds::Closed);
    let seconds = second_derivatives(nodes, values, ends);
    let pieces = bezier_pieces(nodes, values, &seconds, closed);
    (0..knots.count())
        .map(|j| {
            let j = j as isize;
            blossom_of(
                nodes,
                &pieces,
                closed,
                [knots.knot(j + 1), knots.knot(j + 2), knots.knot(j + 3)],
            )
        })
        .collect()
}

/// The first derivatives at the first and at the last node of the cubic spline through `values` at `nodes` that takes
/// nothing but the values: its third derivative is continuous across its second and its second to last node, so that
/// its first two intervals are one cubic, and its last two (the spline without a knot there). The spline keeps a
/// smooth function within the fourth power of the intervals, these derivatives of it within the third, and a cubic
/// exactly. Through fewer than four nodes: the derivatives of the polynomial through them, a line or a parabola. E.g.
/// the ends of a spline through the points of a map of which no derivative is known
/// ([`crate::SplineMap::through`]).
///
/// The spline clamped with the derivatives d₀ and d₁ has second derivatives M = M⁰ + d₀ a + d₁ b at its nodes: M⁰
/// those with both derivatives zero, a and b those of the spline through zeros with one derivative 1. The jumps of
/// the third derivative across the two nodes are linear in M, which gives two equations for d₀ and d₁.
///
/// # Preconditions
/// At least two nodes, ascending, apart by more than the parameter resolution; a value per node.
///
/// # Cost
/// Three tridiagonal systems of the nodes.
pub(crate) fn free_end_slopes<P: FitPoint>(nodes: &[f64], values: &[P]) -> [P; 2] {
    let n = nodes.len() - 1;
    assert!(n >= 1 && values.len() == n + 1, "a value per node, of at least two");
    let h = |i: usize| nodes[i + 1] - nodes[i];
    let slope = |i: usize| (values[i + 1] - values[i]) * (1.0 / h(i));
    if n == 1 {
        return [slope(0), slope(0)];
    }
    if n == 2 {
        // The parabola through three points: its second divided difference bends the two chords.
        let bend = (slope(1) - slope(0)) * (1.0 / (h(0) + h(1)));
        return [slope(0) - bend * h(0), slope(1) + bend * h(1)];
    }
    let clamped = |values: &[P], d0: P, d1: P| second_derivatives(nodes, values, CubicEnds::Open([Some(d0), Some(d1)]));
    let unit = {
        let mut c = vec![0.0; P::COORDINATES];
        c[0] = 1.0;
        P::from_coordinates(&c)
    };
    let zeros = vec![P::ZERO; n + 1];
    let m0 = clamped(values, P::ZERO, P::ZERO);
    let a: Vec<f64> = clamped(&zeros, unit, P::ZERO).iter().map(|m| m.coordinate(0)).collect();
    let b: Vec<f64> = clamped(&zeros, P::ZERO, unit).iter().map(|m| m.coordinate(0)).collect();
    // The jump of the third derivative across node i, a difference of the slopes of the second derivative.
    let jump = |m: &dyn Fn(usize) -> f64, i: usize| (m(i + 1) - m(i)) / h(i) - (m(i) - m(i - 1)) / h(i - 1);
    let jump_of = |m: &[P], i: usize| (m[i + 1] - m[i]) * (1.0 / h(i)) - (m[i] - m[i - 1]) * (1.0 / h(i - 1));
    let (first, last) = (1, n - 1);
    let (a1, b1) = (jump(&|i| a[i], first), jump(&|i| b[i], first));
    let (an, bn) = (jump(&|i| a[i], last), jump(&|i| b[i], last));
    let (r1, rn) = (jump_of(&m0, first), jump_of(&m0, last));
    let det = a1 * bn - b1 * an;
    [(rn * b1 - r1 * bn) * (1.0 / det), (r1 * an - rn * a1) * (1.0 / det)]
}

/// Step 1: the knots of a spline over `nodes`, open and clamped, or periodic with every interval halved until there
/// are as many as a periodic cubic needs.
///
/// # Errors
/// That of [`KnotVector::new`].
fn spline_knots(nodes: &[f64], closed: bool) -> Result<KnotVector, NurbsError> {
    if !closed {
        return KnotVector::clamped(INTERPOLATION_DEGREE, nodes);
    }
    let mut knots = nodes.to_vec();
    while knots.len() - 1 < PERIODIC_MIN_INTERVALS {
        let mut halved = Vec::with_capacity(2 * knots.len() - 1);
        for pair in knots.windows(2) {
            halved.push(pair[0]);
            halved.push((pair[0] + pair[1]) / 2.0);
        }
        halved.push(knots[knots.len() - 1]);
        knots = halved;
    }
    KnotVector::new(INTERPOLATION_DEGREE, knots, true)
}

/// Step 2: the second derivatives of the spline at every node; for a closed spline at every node but the last, which
/// is the first.
fn second_derivatives<P: FitPoint>(nodes: &[f64], values: &[P], ends: CubicEnds<P>) -> Vec<P> {
    let (closed, given) = match ends {
        CubicEnds::Open(given) => (false, given.map(|d| d.is_some())),
        CubicEnds::Closed => (true, [false, false]),
    };
    SecondDerivatives::new(nodes, closed, given).of(values, ends)
}

/// The equations of step 2 on their nodes, decomposed, for one or more splines there.
///
/// Invariant: `column` has the unknown of every node of the spline, for a closed one of every node but the last; the
/// decomposition is that of the matrix of these unknowns, none without an unknown.
pub(crate) struct SecondDerivatives<'a> {
    nodes: &'a [f64],
    closed: bool,
    /// None for a natural end, whose second derivative is zero.
    column: Vec<Option<usize>>,
    decomposition: Option<Cholesky>,
}

impl<'a> SecondDerivatives<'a> {
    /// The equations on `nodes` of a `closed` spline, or of an open one whose start and end have a `given` first
    /// derivative or are natural.
    ///
    /// # Preconditions
    /// `nodes` as for [`Nurbs::interpolating`].
    ///
    /// # Cost
    /// O(n) for n nodes: a tridiagonal matrix (with corners for a closed spline) decomposed within its envelope.
    pub(crate) fn new(nodes: &'a [f64], closed: bool, given: [bool; 2]) -> SecondDerivatives<'a> {
        let n = nodes.len() - 1;
        let count = if closed { n } else { n + 1 };
        let h = |i: usize| nodes[i + 1] - nodes[i];
        let natural = |i: usize| !closed && ((i == 0 && !given[0]) || (i == n && !given[1]));
        let mut column = vec![None; count];
        let mut unknowns: usize = 0;
        for (i, c) in column.iter_mut().enumerate() {
            if !natural(i) {
                *c = Some(unknowns);
                unknowns += 1;
            }
        }
        if unknowns == 0 {
            return SecondDerivatives {
                nodes,
                closed,
                column,
                decomposition: None,
            };
        }
        let mut first: Vec<usize> = (0..unknowns).map(|k| k.saturating_sub(1)).collect();
        if closed {
            first[unknowns - 1] = 0;
        }
        let mut matrix = SymmetricEnvelope::zeros(first);
        let mut add = |i: usize, j: usize, value: f64| {
            if let (Some(a), Some(b)) = (column[i], column[j]) {
                let (a, b) = if b <= a { (a, b) } else { (b, a) };
                matrix.add(a, b, value);
            }
        };
        for i in 0..count {
            let widths = match (closed, i) {
                (true, 0) => h(n - 1) + h(0),
                (false, 0) => h(0),
                (false, i) if i == n => h(n - 1),
                _ => h(i - 1) + h(i),
            };
            add(i, i, 2.0 * widths);
        }
        // The coupling of the nodes at both ends of every interval, the width of the interval, added once per interval.
        for j in 0..n {
            let (a, b) = (j, if closed { (j + 1) % n } else { j + 1 });
            add(a, b, h(j));
        }
        let decomposition = matrix
            .cholesky()
            .expect("the system of a spline on valid knots is strictly diagonally dominant, so positive definite");
        SecondDerivatives {
            nodes,
            closed,
            column,
            decomposition: Some(decomposition),
        }
    }

    /// The second derivatives at the nodes of the spline through `values` with its ends fixed by `ends`.
    ///
    /// # Preconditions
    /// A value per node of the spline; `ends` are of the kind the equations are for.
    ///
    /// # Cost
    /// O(n) for n nodes and per coordinate.
    pub(crate) fn of<P: FitPoint>(&self, values: &[P], ends: CubicEnds<P>) -> Vec<P> {
        let n = self.nodes.len() - 1;
        // The divided difference over interval i.
        let slope = |i: usize| {
            let after = if self.closed { (i + 1) % n } else { i + 1 };
            (values[after] - values[i]) * (1.0 / (self.nodes[i + 1] - self.nodes[i]))
        };
        let given = match ends {
            CubicEnds::Open(given) => given,
            CubicEnds::Closed => [None, None],
        };
        let sides: Vec<P> = (0..self.column.len())
            .map(|i| match (self.closed, i) {
                (true, 0) => (slope(0) - slope(n - 1)) * 6.0,
                (false, 0) => given[0].map_or(P::ZERO, |d| (slope(0) - d) * 6.0),
                (false, i) if i == n => given[1].map_or(P::ZERO, |d| (d - slope(n - 1)) * 6.0),
                _ => (slope(i) - slope(i - 1)) * 6.0,
            })
            .collect();
        self.solve(&sides)
    }

    /// The solution for the right-hand sides `sides`, one per node of the spline; that of a natural end does not count,
    /// and the solution is zero there.
    ///
    /// # Cost
    /// As for [`SecondDerivatives::of`].
    pub(crate) fn solve<P: FitPoint>(&self, sides: &[P]) -> Vec<P> {
        let mut solution = vec![P::ZERO; self.column.len()];
        let Some(decomposition) = &self.decomposition else {
            return solution;
        };
        let unknowns = self.column.iter().flatten().count();
        let mut rhs = vec![Vector::zeros(unknowns); P::COORDINATES];
        for (column, side) in self.column.iter().zip(sides) {
            if let &Some(row) = column {
                for (k, coordinate) in rhs.iter_mut().enumerate() {
                    coordinate[row] += side.coordinate(k);
                }
            }
        }
        let solved: Vec<Vector> = rhs.iter().map(|side| decomposition.solve(side)).collect();
        for (column, s) in self.column.iter().zip(&mut solution) {
            if let &Some(row) = column {
                let c: Vec<f64> = solved.iter().map(|x| x[row]).collect();
                *s = P::from_coordinates(&c);
            }
        }
        solution
    }
}

/// Step 3: the Bézier points of the cubic on every interval, from the values and second derivatives at its nodes.
fn bezier_pieces<P: FitPoint>(nodes: &[f64], values: &[P], seconds: &[P], closed: bool) -> Vec<[P; 4]> {
    let n = nodes.len() - 1;
    let at = |i: usize| if closed { i % n } else { i };
    (0..n)
        .map(|i| {
            let h = nodes[i + 1] - nodes[i];
            let (p0, p1) = (values[at(i)], values[at(i + 1)]);
            let (m0, m1) = (seconds[at(i)], seconds[at(i + 1)]);
            let slope = (p1 - p0) * (1.0 / h);
            // The first derivatives at both nodes of the cubic with these values and second derivatives.
            let d0 = slope - (m0 * 2.0 + m1) * (h / 6.0);
            let d1 = slope + (m0 + m1 * 2.0) * (h / 6.0);
            [p0, p0 + d0 * (h / 3.0), p1 - d1 * (h / 3.0), p1]
        })
        .collect()
}

/// Step 4: the blossom of the spline at the three parameters `at`, consecutive knots, from the piece of the interval
/// around their middle; on a closed spline the parameters may lie periods beyond the range of the nodes and are moved
/// back together.
fn blossom_of<P: FitPoint>(nodes: &[f64], pieces: &[[P; 4]], closed: bool, at: [f64; 3]) -> P {
    let (lo, hi) = (nodes[0], nodes[nodes.len() - 1]);
    let middle = (at[0] + at[2]) / 2.0;
    let shift = if closed {
        middle - representative_from(middle, lo, hi - lo)
    } else {
        0.0
    };
    let middle = middle - shift;
    // The interval whose start is the last node not beyond the middle, within the range.
    let above = nodes.partition_point(|&t| {
        compare_exact(
            t,
            middle,
            "nodes against a place between knots; a tie lies in the interval it starts",
        ) != Ordering::Greater
    });
    let piece = above.saturating_sub(1).min(pieces.len() - 1);
    Segment::polynomial(nodes[piece], nodes[piece + 1], &pieces[piece]).blossom(&at.map(|t| t - shift))
}

#[cfg(test)]
mod tests {
    use pm_numerics::{Vec2, Vec3};

    use super::*;

    /// The point and its first two derivatives of the curve at t.
    fn jet(curve: &Nurbs<Vec3>, t: f64) -> [Vec3; 3] {
        let d = curve.derivatives_at(t, 2);
        [d[0], d[1], d[2]]
    }

    #[test]
    fn a_cubic_with_its_end_derivatives_is_reproduced_exactly() {
        // The general system against the special case it must reproduce: a cubic polynomial, sampled at uneven nodes
        // and clamped with its own derivatives, is its own spline.
        let c = |t: f64| Vec3::new(t * t * t - 2.0 * t, 3.0 * t * t + t, 0.5 - t * t * t);
        let dc = |t: f64| Vec3::new(3.0 * t * t - 2.0, 6.0 * t + 1.0, -3.0 * t * t);
        let nodes = [0.0, 0.15, 0.4, 0.45, 0.8, 1.0];
        let values: Vec<Vec3> = nodes.iter().map(|&t| c(t)).collect();
        let curve =
            Nurbs::interpolating(&nodes, &values, CubicEnds::Open([Some(dc(0.0)), Some(dc(1.0))])).expect("regular");
        for k in 0..=40 {
            let t = k as f64 / 40.0;
            assert!(curve.eval(t).dist(c(t)) < 1e-12, "at {t}");
        }
    }

    #[test]
    fn the_free_end_slopes_of_a_cubic_are_its_derivatives_and_with_few_nodes_those_of_the_polynomial_through_them() {
        // A cubic at uneven nodes: the spline without a knot at its second and second to last node is the cubic.
        let c = |t: f64| Vec3::new(t * t * t - 2.0 * t, 3.0 * t * t + t, 0.5 - t * t * t);
        let dc = |t: f64| Vec3::new(3.0 * t * t - 2.0, 6.0 * t + 1.0, -3.0 * t * t);
        for nodes in [vec![0.0, 0.15, 0.4, 1.0], vec![0.0, 0.15, 0.4, 0.45, 0.8, 1.0]] {
            let values: Vec<Vec3> = nodes.iter().map(|&t| c(t)).collect();
            let [d0, d1] = free_end_slopes(&nodes, &values);
            assert!(
                d0.dist(dc(0.0)) < 1e-11 && d1.dist(dc(1.0)) < 1e-11,
                "{} nodes",
                nodes.len()
            );
        }
        // Three nodes: the parabola through them, here (t, t²).
        let p = |t: f64| Vec3::new(t, t * t, 0.0);
        let [d0, d1] = free_end_slopes(&[0.0, 0.3, 1.0], &[p(0.0), p(0.3), p(1.0)]);
        assert!(d0.dist(Vec3::new(1.0, 0.0, 0.0)) < 1e-12 && d1.dist(Vec3::new(1.0, 2.0, 0.0)) < 1e-12);
        // Two nodes: the line between them.
        let [d0, d1] = free_end_slopes(&[1.0, 3.0], &[Vec3::ZERO, Vec3::new(4.0, 2.0, 0.0)]);
        assert!(d0.dist(Vec3::new(2.0, 1.0, 0.0)) < 1e-12 && d1.dist(d0) < 1e-12);
    }

    #[test]
    fn the_free_end_slopes_of_an_arc_come_nearer_by_the_cube_of_its_intervals() {
        // A quarter of the unit circle, by its angle: the derivative at its start is (0, 1).
        let miss = |intervals: usize| {
            let nodes: Vec<f64> = (0..=intervals)
                .map(|k| std::f64::consts::FRAC_PI_2 * k as f64 / intervals as f64)
                .collect();
            let values: Vec<Vec2> = nodes
                .iter()
                .map(|&t| {
                    let (sin, cos) = pm_numerics::sin_cos(t);
                    Vec2::new(cos, sin)
                })
                .collect();
            (free_end_slopes(&nodes, &values)[0] - Vec2::Y).length()
        };
        let (wide, narrow) = (miss(8), miss(16));
        assert!(wide > 1e-3 && wide < 2e-3, "{wide}");
        assert!(narrow < wide / 7.0 && narrow > wide / 9.0, "{wide} against {narrow}");
    }

    #[test]
    fn natural_ends_have_no_second_derivative() {
        let nodes = [0.0, 0.3, 0.55, 1.0];
        let values = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(2.0, 3.0, 0.0),
            Vec3::new(4.0, -1.0, 0.0),
            Vec3::new(7.0, 0.5, 0.0),
        ];
        let curve = Nurbs::interpolating(&nodes, &values, CubicEnds::Open([None, None])).expect("regular");
        for (&t, &v) in nodes.iter().zip(&values) {
            assert!(curve.eval(t).dist(v) < 1e-12);
        }
        assert!(jet(&curve, 0.0)[2].length() < 1e-9);
        assert!(jet(&curve, 1.0)[2].length() < 1e-9);
    }

    #[test]
    fn a_clamped_end_takes_its_derivative_and_a_natural_one_none() {
        let nodes = [0.0, 0.5, 1.0];
        let values = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
        ];
        let d = Vec3::new(0.0, 5.0, 0.0);
        let curve = Nurbs::interpolating(&nodes, &values, CubicEnds::Open([Some(d), None])).expect("regular");
        assert!(jet(&curve, 0.0)[1].dist(d) < 1e-12);
        assert!(jet(&curve, 1.0)[2].length() < 1e-9);
        assert!(curve.eval(0.5).dist(values[1]) < 1e-12);
    }

    #[test]
    fn two_points_with_derivatives_are_one_bezier_piece() {
        // The Bézier points of a cubic over [0, 1] with these end derivatives: a third of each beside its end.
        let (p, q) = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(3.0, 0.0, 0.0));
        let (d0, d1) = (Vec3::new(0.0, 3.0, 0.0), Vec3::new(0.0, -3.0, 0.0));
        let curve = Nurbs::interpolating(&[0.0, 1.0], &[p, q], CubicEnds::Open([Some(d0), Some(d1)])).expect("regular");
        let expected = [p, p + d0 * (1.0 / 3.0), q - d1 * (1.0 / 3.0), q];
        assert_eq!(curve.points().len(), 4);
        for (a, b) in curve.points().iter().zip(expected) {
            assert!(a.dist(b) < 1e-12);
        }
    }

    #[test]
    fn two_points_with_natural_ends_are_the_line_between_them() {
        let (p, q) = (Vec3::new(1.0, 1.0, 0.0), Vec3::new(4.0, 5.0, 0.0));
        let curve = Nurbs::interpolating(&[0.0, 1.0], &[p, q], CubicEnds::Open([None, None])).expect("regular");
        assert!(curve.eval(0.25).dist(p + (q - p) * 0.25) < 1e-12);
    }

    #[test]
    fn a_closed_spline_is_c2_across_its_seam() {
        let values = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(4.0, 0.5, 0.0),
            Vec3::new(5.0, 3.0, 0.0),
            Vec3::new(1.0, 4.0, 0.0),
            Vec3::new(-1.0, 2.0, 0.0),
        ];
        let mut chain = values.to_vec();
        chain.push(values[0]);
        let nodes = centripetal_nodes(&chain);
        let curve = Nurbs::interpolating(&nodes, &values, CubicEnds::Closed).expect("regular");
        assert_eq!(curve.period(), Some(1.0));
        for (&t, &v) in nodes.iter().zip(&values) {
            assert!(curve.eval(t).dist(v) < 1e-12);
        }
        let (start, end) = (jet(&curve, 0.0), jet(&curve, 1.0 - 1e-12));
        assert!(start[0].dist(end[0]) < 1e-9);
        assert!(start[1].dist(end[1]) < 1e-6 * start[1].length());
        assert!(start[2].dist(end[2]) < 1e-5 * start[2].length());
    }

    #[test]
    fn a_closed_spline_through_three_points_has_its_intervals_halved() {
        let values = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
            Vec3::new(2.0, 3.0, 0.0),
        ];
        let nodes = [0.0, 0.3, 0.7, 1.0];
        let curve = Nurbs::interpolating(&nodes, &values, CubicEnds::Closed).expect("regular");
        assert_eq!(curve.knots().count(), 6);
        for (&t, &v) in nodes.iter().zip(&values) {
            assert!(curve.eval(t).dist(v) < 1e-12);
        }
        // The halved knots leave the curve as it is: the same spline built with a fourth point on it agrees.
        let middle = curve.eval(0.15);
        let more = [values[0], middle, values[1], values[2]];
        let finer = Nurbs::interpolating(&[0.0, 0.15, 0.3, 0.7, 1.0], &more, CubicEnds::Closed).expect("regular");
        for k in 0..=20 {
            let t = k as f64 / 20.0;
            assert!(curve.eval(t).dist(finer.eval(t)) < 1e-9, "at {t}");
        }
    }

    #[test]
    fn a_closed_spline_through_two_points_is_no_curve() {
        let values = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 0.0)];
        assert!(matches!(
            Nurbs::interpolating(&[0.0, 0.5, 1.0], &values, CubicEnds::Closed),
            Err(NurbsError::Singular(_))
        ));
    }

    #[test]
    fn nodes_too_close_are_refused() {
        let values = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
        ];
        assert!(Nurbs::interpolating(&[0.0, 0.0, 1.0], &values, CubicEnds::Open([None, None])).is_err());
    }

    #[test]
    fn centripetal_nodes_take_the_square_roots_of_the_distances() {
        let points = [
            Vec2::new(0.0, 0.0),
            Vec2::new(0.0, 9.0),
            Vec2::new(16.0, 9.0),
            Vec2::new(16.0, 0.0),
        ];
        let nodes = centripetal_nodes(&points);
        assert_eq!(nodes.len(), 4);
        // Distances 9, 16 and 9: square roots 3, 4 and 3 of the sum 10.
        assert!((nodes[1] - 0.3).abs() < 1e-15);
        assert!((nodes[2] - 0.7).abs() < 1e-15);
        assert_eq!(nodes[3], 1.0);
    }

    #[test]
    #[should_panic(expected = "the points of a spline differ")]
    fn centripetal_nodes_need_points_apart() {
        centripetal_nodes(&[Vec2::new(1.0, 1.0), Vec2::new(1.0, 1.0)]);
    }

    #[test]
    fn moved_nodes_keep_the_speed_over_every_span() {
        let was = [(0.0, 0.0), (0.0, 9.0), (16.0, 9.0), (16.0, 0.0)].map(|(x, y)| Vec2::new(x, y));
        let nodes = [0.0, 0.2, 0.7, 1.0];
        let mut is = was;
        is[1] = Vec2::new(-20.0, 14.0);
        let moved = moved_nodes(&nodes, &was, &is);
        assert_eq!((moved[0], moved[3]), (0.0, 1.0));
        let speeds = |nodes: &[f64], points: &[Vec2]| -> Vec<f64> {
            let spans = nodes.windows(2).zip(points.windows(2));
            spans.map(|(t, p)| (p[1] - p[0]).length() / (t[1] - t[0])).collect()
        };
        let (before, now) = (speeds(&nodes, &was), speeds(&moved, &is));
        for k in 0..3 {
            assert!((now[k] / now[2] - before[k] / before[2]).abs() < 1e-12, "span {k}");
        }
    }

    #[test]
    fn moved_nodes_come_back_with_the_points_by_whatever_way() {
        let was = [(0.0, 0.0), (3.0, 1.0), (5.0, 8.0), (16.0, 0.0)].map(|(x, y)| Vec2::new(x, y));
        let nodes = [0.0, 0.45, 0.5, 1.0];
        assert_eq!(moved_nodes(&nodes, &was, &was), nodes);
        // On its way the second point passes over the first one, where the span between them has no length.
        let (mut now, mut at) = (nodes.to_vec(), was);
        for place in [Vec2::new(1.0, 7.0), was[0], Vec2::new(-30.0, 2.0), was[1]] {
            let mut next = at;
            next[1] = place;
            now = moved_nodes(&now, &at, &next);
            assert!(now.windows(2).all(|pair| pair[0] < pair[1]), "{now:?}");
            at = next;
        }
        for (a, b) in now.iter().zip(nodes) {
            assert!((a - b).abs() < 1e-12, "{now:?}");
        }
    }

    #[test]
    #[should_panic(expected = "a spline has a point at every node")]
    fn moved_nodes_need_a_point_per_node() {
        moved_nodes(&[0.0, 1.0], &[Vec2::ZERO], &[Vec2::ZERO]);
    }
}
