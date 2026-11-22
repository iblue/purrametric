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

use pm_numerics::{SymmetricEnvelope, Vector, compare_exact, sqrt};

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
        let seconds = second_derivatives(nodes, values, ends);
        let pieces = bezier_pieces(nodes, values, &seconds, closed);
        let points = (0..knots.count())
            .map(|j| {
                let j = j as isize;
                blossom_of(
                    nodes,
                    &pieces,
                    closed,
                    [knots.knot(j + 1), knots.knot(j + 2), knots.knot(j + 3)],
                )
            })
            .collect();
        Nurbs::new(knots, points, Vec::new())
    }
}

/// Step 1: the knots of a spline over `nodes`, open and clamped, or periodic with every interval halved until there
/// are as many as a periodic cubic needs.
///
/// # Errors
/// That of [`KnotVector::new`].
fn spline_knots(nodes: &[f64], closed: bool) -> Result<KnotVector, NurbsError> {
    if !closed {
        let (first, last) = (nodes[0], nodes[nodes.len() - 1]);
        let mut knots = vec![first; INTERPOLATION_DEGREE + 1];
        knots.extend_from_slice(&nodes[1..nodes.len() - 1]);
        knots.extend(std::iter::repeat_n(last, INTERPOLATION_DEGREE + 1));
        return KnotVector::new(INTERPOLATION_DEGREE, knots, false);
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
    let n = nodes.len() - 1;
    let closed = matches!(ends, CubicEnds::Closed);
    let given = match ends {
        CubicEnds::Open(given) => given,
        CubicEnds::Closed => [None, None],
    };
    let count = if closed { n } else { n + 1 };
    let h = |i: usize| nodes[i + 1] - nodes[i];
    let value = |i: usize| values[if closed { i % n } else { i }];
    // The divided difference over interval i.
    let slope = |i: usize| (value(i + 1) - value(i)) * (1.0 / h(i));
    // The unknown of each node: none for a natural end, whose second derivative is zero.
    let natural = |i: usize| !closed && ((i == 0 && given[0].is_none()) || (i == n && given[1].is_none()));
    let mut column = vec![None; count];
    let mut unknowns: usize = 0;
    for (i, c) in column.iter_mut().enumerate() {
        if !natural(i) {
            *c = Some(unknowns);
            unknowns += 1;
        }
    }
    let mut seconds = vec![P::ZERO; count];
    if unknowns == 0 {
        return seconds;
    }
    let mut first: Vec<usize> = (0..unknowns).map(|k| k.saturating_sub(1)).collect();
    if closed {
        first[unknowns - 1] = 0;
    }
    let mut matrix = SymmetricEnvelope::zeros(first);
    let mut rhs = vec![Vector::zeros(unknowns); P::COORDINATES];
    let add = |matrix: &mut SymmetricEnvelope, i: usize, j: usize, value: f64| {
        if let (Some(a), Some(b)) = (column[i], column[j]) {
            let (a, b) = if b <= a { (a, b) } else { (b, a) };
            matrix.add(a, b, value);
        }
    };
    let add_rhs = |rhs: &mut Vec<Vector>, i: usize, p: P| {
        if let Some(row) = column[i] {
            for (k, side) in rhs.iter_mut().enumerate() {
                side[row] += p.coordinate(k);
            }
        }
    };
    for i in (0..count).filter(|&i| column[i].is_some()) {
        let before = if closed || i > 0 {
            Some(if i == 0 { n - 1 } else { i - 1 })
        } else {
            None
        };
        let after = (closed || i < n).then_some(i);
        match (before, after) {
            (Some(b), Some(a)) => {
                // An inner node, or any node of a closed spline: the interval before is b, the one after is a.
                add(&mut matrix, i, i, 2.0 * (h(b) + h(a)));
                add_rhs(&mut rhs, i, (slope(a) - slope(b)) * 6.0);
            }
            (None, Some(a)) => {
                let d = given[0].expect("a start with an unknown is clamped");
                add(&mut matrix, i, i, 2.0 * h(a));
                add_rhs(&mut rhs, i, (slope(a) - d) * 6.0);
            }
            (Some(b), None) => {
                let d = given[1].expect("an end with an unknown is clamped");
                add(&mut matrix, i, i, 2.0 * h(b));
                add_rhs(&mut rhs, i, (d - slope(b)) * 6.0);
            }
            (None, None) => unreachable!("a spline has at least one interval"),
        }
    }
    // The coupling of the nodes at both ends of every interval, the width of the interval, added once per interval.
    for j in 0..n {
        let (a, b) = (j, if closed { (j + 1) % n } else { j + 1 });
        add(&mut matrix, a, b, h(j));
    }
    let decomposition = matrix
        .cholesky()
        .expect("the system of a spline on valid knots is strictly diagonally dominant, so positive definite");
    let solutions: Vec<Vector> = rhs.iter().map(|side| decomposition.solve(side)).collect();
    for (i, s) in seconds.iter_mut().enumerate() {
        if let Some(row) = column[i] {
            let c: Vec<f64> = solutions.iter().map(|x| x[row]).collect();
            *s = P::from_coordinates(&c);
        }
    }
    seconds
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
    let (a, b) = (nodes[piece], nodes[piece + 1]);
    let local = at.map(|t| (t - shift - a) / (b - a));
    blossom(&pieces[piece], local)
}

/// The blossom of the cubic with the Bézier points `b` at the local parameters `s`: de Casteljau with one parameter
/// per level.
fn blossom<P: FitPoint>(b: &[P; 4], s: [f64; 3]) -> P {
    let lerp = |p: P, q: P, t: f64| p + (q - p) * t;
    let one = [lerp(b[0], b[1], s[0]), lerp(b[1], b[2], s[0]), lerp(b[2], b[3], s[0])];
    let two = [lerp(one[0], one[1], s[1]), lerp(one[1], one[2], s[1])];
    lerp(two[0], two[1], s[2])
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
}
