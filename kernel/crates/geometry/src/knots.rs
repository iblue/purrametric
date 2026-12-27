//! The knots of one direction of a NURBS with its degree, and the basis functions they define (Piegl–Tiller, The
//! NURBS Book, A2.1 to A2.3).
//!
//! A direction is open or periodic. An open direction is clamped: both end knots have the multiplicity degree + 1. A
//! periodic direction stores the knots of one period k_0 … k_N, continued periodically (k_{i+N} = k_i + k_N − k_0), and
//! its control points run around: after the last comes the first again. Every inner knot has a multiplicity of at most
//! degree − 2, in a periodic direction every knot, also k_0 joined with k_N, so that every NURBS is C2 in its
//! parametrization, at the seam too.

use std::cmp::Ordering;

use pm_numerics::{
    Comparison, Vec2, Vec3, VectorSpace, classify, compare_exact, compare_parameters, count_at_most, larger_exact,
    parameter_resolution_at, part_bounds, same_parameter,
};

use crate::derivatives::MAX_DERIVATIVE_ORDER;
use crate::periodic::representative_from;

/// The degree for which the constants per span are sized (the samples of distances, the steps of tracing, the
/// samples of a fit), and by which a knot interval of a higher degree is divided into spans
/// ([`KnotVector::parts_per_interval`]). Almost everything the kernel evaluates is cubic. Equal to the degree of the
/// fits, but a constant of its own because it means something else: if the degree of the fits changes, the constants
/// per span stay valid.
pub const SPAN_REFERENCE_DEGREE: usize = 3;

/// The highest degree of a NURBS per direction. Common tools produce up to 11 (surface modellers rebuild with degree 1
/// to 11); class A surfaces lie below as Bézier patches with one span, mechanical CAD mostly at 3. Higher degrees add
/// little to the shape but cost quadratically in the buffers and the evaluation; the import approximates them.
pub const MAX_NURBS_DEGREE: usize = 11;

/// The rows of a table of basis functions: the value and the derivatives up to [`MAX_DERIVATIVE_ORDER`].
const BASIS_ORDERS: usize = MAX_DERIVATIVE_ORDER + 1;

/// The number of entries of a [`Basis`]: (`MAX_DERIVATIVE_ORDER` + 1) derivatives of (`MAX_NURBS_DEGREE` + 1)
/// functions. Follows from both.
pub const BASIS_SLOTS: usize = BASIS_ORDERS * (MAX_NURBS_DEGREE + 1);

/// Runs `$body` with the constant `$width` = `$degree` + 1, the number of basis functions of a degree of a
/// [`KnotVector`], so that code over them (the basis and the sums over the control points it weighs) is compiled once
/// per degree with loops of constant length and tables sized to the degree. The same code and arithmetic for every
/// degree.
macro_rules! with_width {
    ($degree:expr, $width:ident => $body:expr) => {{
        const _: () = assert!($crate::knots::MAX_NURBS_DEGREE == 11, "an arm per degree");
        match $degree {
            1 => {
                const $width: usize = 2;
                $body
            }
            2 => {
                const $width: usize = 3;
                $body
            }
            3 => {
                const $width: usize = 4;
                $body
            }
            4 => {
                const $width: usize = 5;
                $body
            }
            5 => {
                const $width: usize = 6;
                $body
            }
            6 => {
                const $width: usize = 7;
                $body
            }
            7 => {
                const $width: usize = 8;
                $body
            }
            8 => {
                const $width: usize = 9;
                $body
            }
            9 => {
                const $width: usize = 10;
                $body
            }
            10 => {
                const $width: usize = 11;
                $body
            }
            11 => {
                const $width: usize = 12;
                $body
            }
            degree => unreachable!("a knot vector has a degree from 1 to MAX_NURBS_DEGREE, got {degree}"),
        }
    }};
}
pub(crate) use with_width;

/// Why a knot vector or a NURBS cannot be built: the invariant it violates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NurbsError {
    /// The degree is 0 or above [`MAX_NURBS_DEGREE`].
    Degree(usize),
    /// The knot at this index is smaller than the one before.
    KnotOrder(usize),
    /// Open: an end knot does not have the multiplicity degree + 1.
    NotClamped,
    /// The range of the knots has the length 0.
    EmptyRange,
    /// A knot with a multiplicity above degree − 2: a jump of curvature or a kink.
    Multiplicity(f64, usize),
    /// The knots at this index and the next differ, but within the parameter resolution.
    KnotsTooClose(usize),
    /// Fewer than degree + 1 control points.
    TooFewPoints(usize),
    /// The number of control points does not fit the knots: (expected, actual).
    PointCount(usize, usize),
    /// The number of weights is neither 0 nor that of the control points: (expected, actual).
    WeightCount(usize, usize),
    /// The weight at this index is not positive.
    Weight(usize),
    /// Regularity cannot be proven, at (u, v); for curves at (t, 0).
    Singular(Vec2),
}

/// Inserts the knot `u` once into B-spline data that a [`KnotVector`] does not hold yet, in every line of homogeneous
/// control points (w · P, w), without moving the spline: e.g. to bring a knot of a file to the full multiplicity at
/// which a spline falls apart into two pieces, or to refine a spline map of the plane. Algorithm: Boehm's insertion,
/// for points of any vector space.
///
/// # Parameters
/// - `degree`: the degree of the spline.
/// - `knots`: the knots, which gain `u`.
/// - `lines`: the lines of points, each of which gains one.
/// - `u`: the value to insert.
///
/// # Preconditions
/// `knots` has `n + degree + 1` values for lines of n points each and does not fall; `u` lies in the range of the
/// spline, k_p ≤ u ≤ k_n with p = `degree`; `u` has at most `degree` − 1 equal knots.
///
/// # Cost
/// O(n) per line, for the shift; one allocation per line.
///
/// # Examples
/// ```
/// use pm_geometry::insert_knot;
/// use pm_numerics::Vec3;
///
/// let mut knots = vec![0.0, 0.0, 1.0, 1.0];
/// let mut lines = vec![vec![(Vec3::ZERO, 1.0), (Vec3::X * 2.0, 1.0)]];
/// insert_knot(1, &mut knots, &mut lines, 0.5);
/// assert_eq!(knots, [0.0, 0.0, 0.5, 1.0, 1.0]);
/// assert_eq!(lines[0][1].0, Vec3::X);
/// ```
pub fn insert_knot<P: VectorSpace>(degree: usize, knots: &mut Vec<f64>, lines: &mut [Vec<(P, f64)>], u: f64) {
    // The span [k_k, k_k+1] of the range that holds u, the last one; at the end of the range k_n the one before it.
    let points = knots.len() - degree - 1;
    let k = knots
        .iter()
        .rposition(|&x| {
            compare_exact(
                x,
                u,
                "knots of one vector against one of their values: equal is one knot",
            ) != Ordering::Greater
        })
        .expect("the knot to insert lies inside the knots")
        .min(points - 1);
    assert!(
        k >= degree,
        "the knot to insert has {degree} knots before it, got the index {k}"
    );
    let weights: Vec<f64> = (k + 1 - degree..=k)
        .map(|i| (u - knots[i]) / (knots[i + degree] - knots[i]))
        .collect();
    for line in lines.iter_mut() {
        assert!(
            k < line.len(),
            "the knot to insert has a control point beyond it, got the index {k}"
        );
        let mut new = Vec::with_capacity(line.len() + 1);
        new.extend_from_slice(&line[..=k - degree]);
        for (offset, &a) in weights.iter().enumerate() {
            let i = k + 1 - degree + offset;
            new.push((
                line[i].0 * a + line[i - 1].0 * (1.0 - a),
                line[i].1 * a + line[i - 1].1 * (1.0 - a),
            ));
        }
        new.extend_from_slice(&line[k..]);
        *line = new;
    }
    knots.insert(k + 1, u);
}

/// Inserts the knot `u` once into periodic B-spline data, in every line of homogeneous control points (w · P, w) that
/// run around, without moving the spline: e.g. to refine a spline map of the plane along the period it winds around.
/// The spline is unrolled to an open one over the period with the `degree` control points before it once more, the knot
/// inserted there ([`insert_knot`]), and the `degree` points that changes taken back; the others move one place on.
///
/// # Parameters
/// - `degree`: the degree of the spline.
/// - `knots`: the knots of one period, k_0 … k_N, which gain `u`.
/// - `lines`: the lines of points, N each, the first after the last; each gains one.
/// - `u`: the value to insert.
///
/// # Preconditions
/// `knots` has N + 1 values for lines of N points each, N > `degree`, and rises; k_0 < `u` < k_N, and `u` is no knot.
///
/// # Cost
/// O(N) per line; two allocations per line.
///
/// # Examples
/// ```
/// use pm_geometry::insert_periodic_knot;
/// use pm_numerics::Vec2;
///
/// // A closed polygon of degree 1, its corner P_i at the knot k_i+1: the knot 1.5 adds the middle of the side from the
/// // corner at 1 to the one at 2, and the polygon stays the same.
/// let mut knots = vec![0.0, 1.0, 2.0, 3.0, 4.0];
/// let square = [Vec2::ZERO, Vec2::X, Vec2::new(1.0, 1.0), Vec2::Y].map(|p| (p, 1.0));
/// let mut lines = vec![square.to_vec()];
/// insert_periodic_knot(1, &mut knots, &mut lines, 1.5);
/// assert_eq!(knots, [0.0, 1.0, 1.5, 2.0, 3.0, 4.0]);
/// assert_eq!(lines[0][1].0, Vec2::new(0.5, 0.0));
/// assert_eq!(lines[0][2].0, Vec2::X);
/// ```
pub fn insert_periodic_knot<P: VectorSpace>(degree: usize, knots: &mut Vec<f64>, lines: &mut [Vec<(P, f64)>], u: f64) {
    let n = knots.len() - 1;
    assert!(
        n > degree,
        "a periodic spline of degree {degree} has more than {degree} control points, got {n}"
    );
    let before = |k: f64| compare_exact(k, u, "knots of one vector against the knot inserted") == Ordering::Less;
    assert!(
        before(knots[0]) && !before(knots[n]),
        "the knot to insert lies inside the period"
    );
    // The span [k_s, k_s+1] that holds u, and the knots continued periodically.
    let s = knots.iter().rposition(|&k| before(k)).expect("k_0 lies before u");
    let period = knots[n] - knots[0];
    let (count, p) = (n as isize, degree as isize);
    let knot = |i: isize| knots[i.rem_euclid(count) as usize] + period * i.div_euclid(count) as f64;
    let at = |i: isize| i.rem_euclid(count) as usize;
    // Unrolled: the knots k_−p … k_N+p and the control points P_−p … P_N−1, of index i + p for the unrolled index i.
    let unrolled: Vec<f64> = (-p..=count + p).map(knot).collect();
    let first = s as isize - p + 1;
    for line in lines.iter_mut() {
        assert_eq!(
            line.len(),
            n,
            "a line of a periodic spline has one control point per knot of its period"
        );
        let mut ks = unrolled.clone();
        let mut open = vec![(-p..count).map(|i| line[at(i)]).collect::<Vec<_>>()];
        insert_knot(degree, &mut ks, &mut open, u);
        // Once around from the first changed point: the changed ones from the open spline, then the old ones, one on.
        let around: Vec<(P, f64)> = (first..=first + count)
            .map(|i| {
                if i <= s as isize {
                    open[0][(i + p) as usize]
                } else {
                    line[at(i - 1)]
                }
            })
            .collect();
        *line = (0..=count)
            .map(|j| around[(j - first).rem_euclid(count + 1) as usize])
            .collect();
    }
    knots.insert(s + 1, u);
}

/// The B-spline data `knots` and `lines` (homogeneous control points (w · P, w), each line along the direction of
/// `knots`) clamped at `a` and `b`, the same spline over [a, b]: both inserted until they have the multiplicity
/// `degree` ([`insert_knot`]), then the knots from a to b with a and b repeated `degree` + 1 times, and per line the
/// control points that act there. E.g. the piece of a spline over a range ([`crate::Nurbs::piece`]), or a spline a file
/// gives unclamped and not periodic, over its own range, k_p to k_n.
///
/// # Preconditions
/// `knots` has n + `degree` + 1 values for lines of n points and does not fall; k_p ≤ a < b ≤ k_n, with p = `degree`.
///
/// # Cost
/// At most `degree` insertions at each end, O(n) per line each.
///
/// # Examples
/// ```
/// use pm_geometry::clamp_ends;
/// use pm_numerics::Vec3;
///
/// // A uniform quadratic over 0..5 with three points, valid on [2, 3]: clamped there, one span with its three points.
/// let mut knots = vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0];
/// let mut lines = vec![vec![(Vec3::ZERO, 1.0), (Vec3::X * 2.0, 1.0), (Vec3::new(2.0, 2.0, 0.0), 1.0)]];
/// clamp_ends(2, &mut knots, &mut lines, 2.0, 3.0);
/// assert_eq!(knots, [2.0, 2.0, 2.0, 3.0, 3.0, 3.0]);
/// assert_eq!(lines[0].len(), 3);
/// assert!(lines[0][0].0.dist(Vec3::X) < 1e-12, "the start of a uniform quadratic is the middle of its first leg");
/// ```
pub fn clamp_ends(degree: usize, knots: &mut Vec<f64>, lines: &mut [Vec<(Vec3, f64)>], a: f64, b: f64) {
    let equal = |k: f64, t: f64| compare_exact(k, t, "knots of one vector, exact: equal knots are one knot");
    let multiplicity = |knots: &[f64], t: f64| knots.iter().filter(|&&k| equal(k, t) == Ordering::Equal).count();
    for t in [a, b] {
        while multiplicity(knots, t) < degree {
            insert_knot(degree, knots, lines, t);
        }
    }
    let start = knots
        .iter()
        .rposition(|&k| equal(k, a) == Ordering::Equal)
        .expect("the start of the range is a knot of full multiplicity");
    let end = knots
        .iter()
        .position(|&k| equal(k, b) == Ordering::Equal)
        .expect("the end of the range is a knot of full multiplicity");
    let mut clamped_knots = vec![a; degree + 1];
    clamped_knots.extend_from_slice(&knots[start + 1..end]);
    clamped_knots.extend(std::iter::repeat_n(b, degree + 1));
    for line in lines.iter_mut() {
        *line = line[start - degree..end].to_vec();
    }
    *knots = clamped_knots;
}

/// Removes the knot at index `last` of `knots` once from B-spline data that a [`KnotVector`] does not hold yet, if
/// every line of homogeneous control points (w · P, w) stays within `tol` of itself: e.g. for a file whose spline
/// carries a knot of too high a multiplicity although it is smooth there, a smooth spline with the knot inserted.
/// `last` is the last index of the knot among its `multiplicity` equal ones. The lines keep their other points; on
/// failure nothing changes. Algorithm: A5.8 of Piegl and Tiller, *The NURBS Book*, for one removal.
///
/// # Preconditions
/// `knots` has `n + degree + 1` values for lines of n points each, does not fall, and `multiplicity` ≥ 1 equal knots
/// end at `last`; at least `degree` + 1 knots lie before them and one control point beyond: `last` ≥ `degree` + 1 and
/// `last` − `multiplicity` + 1 < n; `tol` > 0.
///
/// # Errors
/// None; false if the removal would move a line by more than `tol`.
///
/// # Cost
/// O(degree) per line for the check, O(n) to close the gap; one allocation per line and call.
pub fn remove_knot(
    degree: usize,
    knots: &mut Vec<f64>,
    lines: &mut [Vec<(Vec3, f64)>],
    last: usize,
    multiplicity: usize,
    tol: f64,
) -> bool {
    assert!(
        last > degree && last + 1 - multiplicity < knots.len() - degree - 1,
        "a knot to remove has {degree} + 1 knots before it and a control point beyond, got index {last}"
    );
    let u = knots[last];
    let order = degree + 1;
    let (first, final_index) = (last - degree, last - multiplicity);
    let off = first - 1;
    let alpha = |i: usize| (u - knots[i]) / (knots[i + order] - knots[i]);
    let mut replaced: Vec<Vec<(Vec3, f64)>> = Vec::with_capacity(lines.len());
    for line in lines.iter() {
        let mut temp = vec![(Vec3::ZERO, 0.0); final_index + 2 - off];
        temp[0] = line[off];
        temp[final_index + 1 - off] = line[final_index + 1];
        let combine = |a: f64, x: (Vec3, f64), b: f64, y: (Vec3, f64)| (x.0 * a + y.0 * b, x.1 * a + y.1 * b);
        let (mut i, mut j) = (first, final_index);
        let (mut ii, mut jj) = (1, final_index - off);
        while i < j {
            let (ai, aj) = (alpha(i), alpha(j));
            temp[ii] = combine(1.0 / ai, line[i], -(1.0 - ai) / ai, temp[ii - 1]);
            temp[jj] = combine(1.0 / (1.0 - aj), line[j], -aj / (1.0 - aj), temp[jj + 1]);
            i += 1;
            j -= 1;
            ii += 1;
            jj -= 1;
        }
        let (a, b) = if i > j {
            (temp[ii - 1], temp[jj + 1])
        } else {
            let ai = alpha(i);
            (line[i], combine(ai, temp[ii + 1], 1.0 - ai, temp[ii - 1]))
        };
        let weights = classify(a.1 - b.1, tol);
        if !a.0.coincides(b.0, tol) || weights != Comparison::Within {
            return false;
        }
        replaced.push(temp);
    }
    // The point at the middle of the changed points goes; the changed ones on either side take their new values.
    let gone = (2 * last - multiplicity - degree) / 2;
    for (line, temp) in lines.iter_mut().zip(&replaced) {
        let (mut i, mut j) = (first, final_index);
        while i < j {
            line[i] = temp[i - off];
            line[j] = temp[j - off];
            i += 1;
            j -= 1;
        }
        line.remove(gone);
    }
    knots.remove(last);
    true
}

/// `knots` as different values, each with how often it stands in a row: a list of ascending knots as distinct knots with
/// their multiplicities. Equal knots are exactly equal: they are one knot of higher multiplicity.
///
/// # Preconditions
/// The knots are ascending and not NaN.
///
/// # Cost
/// O(knots), one allocation.
///
/// # Examples
/// ```
/// use pm_geometry::grouped_knots;
///
/// assert_eq!(grouped_knots(&[0.0, 0.0, 1.0, 2.0, 2.0, 2.0]), [(0.0, 2), (1.0, 1), (2.0, 3)]);
/// ```
pub fn grouped_knots(knots: &[f64]) -> Vec<(f64, usize)> {
    knots
        .chunk_by(|&a, &b| {
            compare_exact(
                a,
                b,
                "knots of one vector, exact: equal knots are one knot of higher multiplicity",
            ) == Ordering::Equal
        })
        .map(|group| (group[0], group.len()))
        .collect()
}

/// The knots of one direction of a NURBS with its degree.
///
/// Invariants: `unrolled` holds knot(i) ([`KnotVector::knot`]) for i = −degree … N + degree of a periodic vector of N + 1
/// knots, and nothing of an open one; 1 ≤ degree ≤ [`MAX_NURBS_DEGREE`]; the knots do not fall; open: both end knots have the multiplicity
/// degree + 1, periodic: k_0 < k_N; the range is not empty; every inner knot (periodic: every knot, k_0 joined with
/// k_N) has a multiplicity of at most degree − 2; different knots differ by more than the parameter resolution; there
/// are at least degree + 1 control points; a knot interval is divided into at least one span. Established by
/// [`KnotVector::new`] and [`KnotVector::with_parts_per_interval`].
///
/// # Cost
/// The knots on the heap, 8 bytes each, plus 72 bytes, and for a periodic vector the knots once more with `degree`
/// further ones at each end; shared between the curves of a fit.
#[derive(Clone, Debug, PartialEq)]
pub struct KnotVector {
    degree: usize,
    knots: Vec<f64>,
    periodic: bool,
    /// Of a periodic vector the knots continued by `degree` beyond each end ([`KnotVector::around`]); empty if open.
    unrolled: Vec<f64>,
    /// The spans per knot interval ([`KnotVector::parts_per_interval`]).
    parts: usize,
}

/// The basis functions that do not vanish at a parameter, with their derivatives.
///
/// # Cost
/// 400 bytes, `Copy`, on the stack.
#[derive(Clone, Copy, Debug)]
pub struct Basis {
    first: isize,
    order: usize,
    values: [f64; BASIS_SLOTS],
}

/// The basis functions that do not vanish at a parameter with their derivatives, as a [`Basis`], in tables sized to the
/// degree: for the evaluations of this crate, which are compiled per degree ([`with_width`]).
///
/// Invariant: `W` is the degree + 1; the rows above the order the basis was computed with are 0. Established by
/// [`KnotVector::local_basis`].
///
/// # Cost
/// 32 · `W` bytes and a word, `Copy`, on the stack.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LocalBasis<const W: usize> {
    /// The index of the first control point whose function does not vanish ([`Basis::first`]).
    pub(crate) first: isize,
    /// `values[k][r]`: the k-th derivative of the basis function `first + r`.
    pub(crate) values: [[f64; W]; BASIS_ORDERS],
}

impl Basis {
    /// The basis of no function: every value 0, of the order 0. What [`KnotVector::basis_into`] fills.
    pub(crate) const EMPTY: Basis = Basis {
        first: 0,
        order: 0,
        values: [0.0; BASIS_SLOTS],
    };

    /// The basis of `local`, computed up to `order`: every row, the derivatives above `order` as 0. The places of the
    /// functions beyond the degree are left as they are.
    fn fill<const W: usize>(&mut self, local: &LocalBasis<W>, order: usize) {
        self.first = local.first;
        self.order = order;
        let (rows, _) = self.values.as_chunks_mut::<{ MAX_NURBS_DEGREE + 1 }>();
        for (row, values) in rows.iter_mut().zip(&local.values) {
            row[..W].copy_from_slice(values);
        }
    }

    /// The index of the first control point whose function does not vanish. In a periodic direction it may lie
    /// outside [0, count): the control point of index i is that of i modulo count, and a NURBS with a winding moves it
    /// by the winding times the number of periods i lies off.
    pub fn first(&self) -> isize {
        self.first
    }

    /// The k-th derivative of the basis function `first + r`.
    ///
    /// # Preconditions
    /// k ≤ the order the basis was computed with; r ≤ the degree.
    #[inline]
    pub fn at(&self, k: usize, r: usize) -> f64 {
        assert!(
            k <= self.order,
            "a derivative of order {k} of a basis of order {}",
            self.order
        );
        self.values[k * (MAX_NURBS_DEGREE + 1) + r]
    }
}

impl KnotVector {
    /// The knot vector of degree `degree` with `knots`: open (complete and clamped) or periodic (one period k_0 …
    /// k_N), checked.
    ///
    /// # Errors
    /// The first violated invariant as a [`NurbsError`], in the order degree, order of the knots, ends, range,
    /// multiplicities, distances, number of control points.
    pub fn new(degree: usize, knots: Vec<f64>, periodic: bool) -> Result<KnotVector, NurbsError> {
        if degree == 0 || degree > MAX_NURBS_DEGREE {
            return Err(NurbsError::Degree(degree));
        }
        if let Some(i) = (1..knots.len()).find(|&i| {
            compare_exact(knots[i], knots[i - 1], "knots as given, checked against the invariant") == Ordering::Less
        }) {
            return Err(NurbsError::KnotOrder(i));
        }
        let n = knots.len();
        let count = if periodic {
            n.saturating_sub(1)
        } else {
            n.saturating_sub(degree + 1)
        };
        if count < degree + 1 {
            return Err(NurbsError::TooFewPoints(count));
        }
        let same = |a: f64, b: f64| {
            compare_exact(
                a,
                b,
                "knots of one vector, exact: equal knots are one knot of higher multiplicity",
            ) == Ordering::Equal
        };
        let empty =
            compare_exact(knots[n - 1], knots[0], "knots as given, checked against the invariant") != Ordering::Greater;
        if periodic {
            if empty {
                return Err(NurbsError::EmptyRange);
            }
        } else {
            // Clamped: exactly degree + 1 equal knots at each end.
            let clamped = knots[..=degree].iter().all(|&k| same(k, knots[0]))
                && knots[n - degree - 1..].iter().all(|&k| same(k, knots[n - 1]))
                && !same(knots[degree + 1], knots[0])
                && !same(knots[n - degree - 2], knots[n - 1]);
            if !clamped {
                return Err(NurbsError::NotClamped);
            }
            if empty {
                return Err(NurbsError::EmptyRange);
            }
        }
        check_multiplicities(degree, &knots, periodic)?;
        if let Some(i) = (0..n - 1).find(|&i| !same(knots[i], knots[i + 1]) && same_parameter(knots[i], knots[i + 1])) {
            return Err(NurbsError::KnotsTooClose(i));
        }
        let mut vector = KnotVector {
            degree,
            knots,
            periodic,
            unrolled: Vec::new(),
            parts: KnotVector::parts_for_degree(degree),
        };
        if periodic {
            let (n, p) = (vector.knots.len() as isize - 1, degree as isize);
            vector.unrolled = (-p..=n + p).map(|i| vector.knot(i)).collect();
        }
        Ok(vector)
    }

    /// The knots with `u` once more: a knot within the parameter resolution of `u` once more, else `u` as a new knot;
    /// on a periodic vector `u` taken into one period first. The space of the B-splines over it holds every curve of
    /// this one ([`Nurbs::refined`](crate::Nurbs::refined) is knot insertion there).
    ///
    /// # Preconditions
    /// `u` lies in the range within the parameter resolution.
    ///
    /// # Errors
    /// The invariant that the knot would break ([`KnotVector::new`]): [`NurbsError::Multiplicity`] where it would be
    /// more often than degree − 2 (C2 everywhere), [`NurbsError::NotClamped`] at an end of an open range.
    ///
    /// # Cost
    /// A copy of the knots.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::KnotVector;
    ///
    /// let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid");
    /// assert_eq!(knots.with_knot(0.25).expect("simple").knots(), [0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 1.0, 1.0, 1.0, 1.0]);
    /// // A cubic is C2 at its knots: an inner knot once more would leave it C1.
    /// assert!(knots.with_knot(0.5).is_err());
    /// ```
    pub fn with_knot(&self, u: f64) -> Result<KnotVector, NurbsError> {
        let u = self.reduce(u);
        let mut knots = self.knots.clone();
        let at = match knots.iter().find(|&&k| same_parameter(k, u)) {
            Some(&k) => k,
            None => u,
        };
        let place = knots.partition_point(|&k| {
            compare_exact(k, at, "knots against the knot inserted; equal ones before it") != Ordering::Greater
        });
        // At the end of a period the knot is the one at its start.
        let (place, at) = if self.periodic && place == knots.len() {
            (1, knots[0])
        } else {
            (place, at)
        };
        knots.insert(place, at);
        KnotVector::new(self.degree, knots, self.periodic)
    }

    /// The knots of the degree one higher with every knot once more: of an open vector its ends too, of a periodic one
    /// every knot of one period. The space of the B-splines over it holds every curve of this one with the same
    /// continuity at every knot ([`Nurbs::refined`](crate::Nurbs::refined) is degree elevation there).
    ///
    /// # Errors
    /// [`NurbsError::Degree`] above [`MAX_NURBS_DEGREE`].
    ///
    /// # Cost
    /// A copy of the knots with one more per distinct knot.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::KnotVector;
    ///
    /// let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid");
    /// let raised = knots.elevated().expect("below the highest degree");
    /// assert_eq!(raised.degree(), 4);
    /// assert_eq!(raised.knots(), [0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0, 1.0]);
    /// ```
    pub fn elevated(&self) -> Result<KnotVector, NurbsError> {
        // A periodic vector closes its period with the knot at its start, which is counted there.
        let last = if self.periodic {
            self.knots.len() - 1
        } else {
            self.knots.len()
        };
        let mut knots = Vec::with_capacity(2 * self.knots.len());
        for (i, &k) in self.knots[..last].iter().enumerate() {
            knots.push(k);
            let next = self.knots[..last].get(i + 1).copied();
            let ends_run = next.is_none_or(|n| {
                compare_exact(
                    k,
                    n,
                    "knots of one vector, exact: equal knots are one knot of higher multiplicity",
                ) != Ordering::Equal
            });
            if ends_run {
                knots.push(k);
            }
        }
        if self.periodic {
            knots.push(self.knots[last]);
        }
        KnotVector::new(self.degree + 1, knots, self.periodic)
    }

    /// The same knots with each knot interval divided into `parts` spans instead of the parts the rule of the degree
    /// gives ([`KnotVector::parts_for_degree`]): for a creator that knows its pieces have fewer extrema than that rule
    /// assumes, e.g. the pieces of a traced branch, each of which turns by at most a tenth of a radian, as one span.
    ///
    /// # Parameters
    /// - `parts`: the spans per knot interval, at least 1.
    ///
    /// # Returns
    /// The knot vector with its knot intervals divided so.
    ///
    /// # Preconditions
    /// `parts` ≥ 1.
    ///
    /// # Cost
    /// A copy of the knots.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::KnotVector;
    ///
    /// // A quintic over one interval: two spans by the rule of its degree, one where its creator knows better.
    /// let knots = KnotVector::new(5, vec![0.0; 6].into_iter().chain([1.0; 6]).collect(), false).expect("valid");
    /// assert_eq!(knots.parts_per_interval(), 2);
    /// assert_eq!(knots.with_parts_per_interval(1).parts_per_interval(), 1);
    /// ```
    pub fn with_parts_per_interval(&self, parts: usize) -> KnotVector {
        assert!(parts >= 1, "a knot interval is at least one span");
        KnotVector { parts, ..self.clone() }
    }

    /// The degree.
    pub fn degree(&self) -> usize {
        self.degree
    }

    /// The knots as given: open complete and clamped, periodic one period.
    pub fn knots(&self) -> &[f64] {
        &self.knots
    }

    /// True for a periodic direction.
    pub fn is_periodic(&self) -> bool {
        self.periodic
    }

    /// The number of control points: open the number of knots minus degree + 1, periodic the number of knots minus
    /// one.
    pub fn count(&self) -> usize {
        if self.periodic {
            self.knots.len() - 1
        } else {
            self.knots.len() - self.degree - 1
        }
    }

    /// The range of the knots: open (knot(degree), knot(count)), periodic (k_0, k_N).
    pub fn range(&self) -> (f64, f64) {
        if self.periodic {
            (self.knots[0], self.knots[self.knots.len() - 1])
        } else {
            (self.knots[self.degree], self.knots[self.count()])
        }
    }

    /// k_N − k_0 if periodic, otherwise empty.
    pub fn period(&self) -> Option<f64> {
        self.periodic.then(|| {
            let (lo, hi) = self.range();
            hi - lo
        })
    }

    /// The knot of index i. Periodic for every i, continued with knot(i + N) = knot(i) + period.
    ///
    /// # Preconditions
    /// Open: 0 ≤ i < the number of knots.
    pub fn knot(&self, i: isize) -> f64 {
        if self.periodic {
            let n = (self.knots.len() - 1) as isize;
            let (lo, hi) = self.range();
            self.knots[i.rem_euclid(n) as usize] + (hi - lo) * i.div_euclid(n) as f64
        } else {
            assert!(
                i >= 0 && (i as usize) < self.knots.len(),
                "an open knot vector has the knots 0 to {}, not {i}",
                self.knots.len() - 1
            );
            self.knots[i as usize]
        }
    }

    /// The 2p knots around the knot interval `span`, knot(span − p + 1) to knot(span + p) of [`KnotVector::knot`] for
    /// the degree p: those the basis functions of the interval are made of.
    ///
    /// # Preconditions
    /// `span` is the index of a knot interval of one range ([`KnotVector::span`]).
    ///
    /// # Cost
    /// O(1), no allocation.
    pub(crate) fn around(&self, span: usize) -> &[f64] {
        let p = self.degree;
        // knot(i) of a periodic vector lies at i + p of the continued knots.
        let (knots, first) = if self.periodic {
            (&self.unrolled, span + 1)
        } else {
            (&self.knots, span + 1 - p)
        };
        &knots[first..first + 2 * p]
    }

    /// Periodic: the representative of t in [k_0, k_N) ([`representative_from`]). Open: t unchanged.
    pub fn reduce(&self, t: f64) -> f64 {
        match self.period() {
            Some(p) => representative_from(t, self.knots[0], p),
            None => t,
        }
    }

    /// The knot intervals of positive width of one range, ascending: per interval the index of its span (as
    /// [`KnotVector::span`] gives it for a parameter inside) and its ends.
    ///
    /// # Cost
    /// O(1) per interval, no allocation.
    pub fn intervals(&self) -> impl DoubleEndedIterator<Item = (usize, f64, f64)> + '_ {
        self.intervals_in_range(self.interval_range().0)
    }

    /// [`KnotVector::intervals`] from the one before the first that reaches up to `t` on, found by bisection, so that a
    /// walk to a place in the middle of a long knot vector does not pass all the intervals before it. The one before
    /// keeps a caller safe who compares a shifted knot with a shifted parameter, where rounding can move them past each
    /// other; whoever walks decides per interval whether it counts.
    ///
    /// # Cost
    /// O(log n), then O(1) per interval, no allocation.
    pub fn intervals_from(&self, t: f64) -> impl DoubleEndedIterator<Item = (usize, f64, f64)> + '_ {
        let (first, _) = self.interval_range();
        let above = self.knots.partition_point(|&k| {
            compare_exact(
                k,
                t,
                "knots against a place of the walk, the search of a start; a tie is above",
            ) == Ordering::Less
        });
        // Its upper end `above` is the first knot at t or beyond, and one more interval before that.
        self.intervals_in_range(first.max(above.saturating_sub(2)))
    }

    /// The indices of the first and the last knot interval of one range, of positive width or not.
    fn interval_range(&self) -> (usize, usize) {
        if self.periodic {
            (0, self.knots.len() - 2)
        } else {
            (self.degree, self.count() - 1)
        }
    }

    /// The knot intervals of positive width from the index `first` up to the last of one range.
    fn intervals_in_range(&self, first: usize) -> impl DoubleEndedIterator<Item = (usize, f64, f64)> + '_ {
        let (_, last) = self.interval_range();
        (first..=last)
            .filter(|&i| {
                compare_exact(
                    self.knots[i],
                    self.knots[i + 1],
                    "knots of one vector, exact: equal knots are one knot of higher multiplicity",
                ) == Ordering::Less
            })
            .map(|i| (i, self.knots[i], self.knots[i + 1]))
    }

    /// The different knots of the vector, ascending, each with its multiplicity: of an open vector every knot from the
    /// start of the range (multiplicity degree + 1) to its end; of a periodic one those of one period, k_0 first with
    /// what of its multiplicity lies at the end of the period, k_N, which is k_0 one period on, not listed again. The
    /// B-splines of degree p are C^(p − m) at a knot of multiplicity m, except at the ends of an open vector.
    ///
    /// # Cost
    /// O(knots), one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::KnotVector;
    ///
    /// let open = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid");
    /// assert_eq!(open.distinct(), [(0.0, 4), (0.5, 1), (1.0, 4)]);
    /// // The knot 4 is the knot 0 one period on.
    /// let periodic = KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0], true).expect("valid");
    /// assert_eq!(periodic.distinct(), [(0.0, 1), (1.0, 1), (2.0, 1), (3.0, 1)]);
    /// ```
    pub fn distinct(&self) -> Vec<(f64, usize)> {
        let mut groups = grouped_knots(&self.knots);
        if self.periodic {
            // The knots at the end of the period are k_0 one period on; k_N itself is k_0, counted already.
            let (_, at_end) = groups.pop().expect("a period has two different knots at least");
            groups[0].1 += at_end - 1;
        }
        groups
    }

    /// The widths of the first and the last knot interval of positive width: the lengths over which the geometry fixes
    /// its shape at the ends of the range.
    pub fn end_widths(&self) -> (f64, f64) {
        let mut intervals = self.intervals();
        let (_, a0, b0) = intervals.next().expect("the range of the knots is not empty");
        let (_, a1, b1) = intervals.next_back().unwrap_or((0, a0, b0));
        (b0 - a0, b1 - a1)
    }

    /// The number of equal parts a knot interval is divided into as spans: by default m = max(1, ⌈(p − 1) / (r − 1)⌉)
    /// with r = [`SPAN_REFERENCE_DEGREE`], so that a span has on average no more extrema than a cubic one (a polynomial
    /// of degree p has at most p − 1 extrema per coordinate); what its creator set otherwise
    /// ([`KnotVector::with_parts_per_interval`]).
    pub fn parts_per_interval(&self) -> usize {
        self.parts
    }

    /// The number of equal parts a polynomial piece of `degree` is divided into as spans, see
    /// [`KnotVector::parts_per_interval`]: 1 up to the degree [`SPAN_REFERENCE_DEGREE`], 2 for a quintic.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::KnotVector;
    ///
    /// // A cubic span is a span; a quintic one has up to four extrema per coordinate, twice those of a cubic.
    /// assert_eq!(KnotVector::parts_for_degree(3), 1);
    /// assert_eq!(KnotVector::parts_for_degree(5), 2);
    /// ```
    pub const fn parts_for_degree(degree: usize) -> usize {
        let parts = degree.saturating_sub(1).div_ceil(SPAN_REFERENCE_DEGREE - 1);
        if parts > 1 { parts } else { 1 }
    }

    /// The index i of the interval [knot(i), knot(i + 1)) of positive width that contains t (A2.1); at the end of an
    /// open range the last interval. Periodic in [0, N).
    ///
    /// # Preconditions
    /// t lies in the range within the parameter resolution; periodic: already reduced.
    pub fn span(&self, t: f64) -> usize {
        let (lo, hi) = self.range();
        // The precondition by the rule of Range::holds, written out: the range widened by the parameter resolution
        // at its larger end. Range::holds is not inlined across crates, and this check runs on every evaluation.
        let slack = parameter_resolution_at(larger_exact(
            lo.abs(),
            hi.abs(),
            "magnitudes of the ends of one range, the larger of which sets the resolution; a tie changes nothing",
        ));
        assert!(
            compare_exact(
                t,
                lo - slack,
                "a parameter against its range widened by the resolution, the precondition"
            ) != Ordering::Less
                && compare_exact(
                    t,
                    hi + slack,
                    "a parameter against its range widened by the resolution, the precondition"
                ) != Ordering::Greater,
            "a NURBS is evaluated in its range [{lo}, {hi}], got {t}"
        );
        let (first, last) = if self.periodic {
            (0, self.knots.len() - 2)
        } else {
            (self.degree, self.count() - 1)
        };
        // The intervals are half-open, so at a knot the one after it holds the parameter; the basis is continuous
        // there, and either interval gives its value.
        if compare_exact(
            t,
            self.knots[last + 1],
            "a parameter against a knot: the basis is continuous at it",
        ) != Ordering::Less
        {
            return self.last_interval(last);
        }
        if compare_exact(
            t,
            self.knots[first],
            "a parameter against a knot: the basis is continuous at it",
        ) != Ordering::Greater
        {
            return self.first_interval(first);
        }
        // Here knot(first) < t < knot(last + 1): the interval is the last knot at or below t, `first` and the knots
        // between them that are at or below t.
        first + count_at_most(&self.knots[first + 1..=last], t)
    }

    /// The last interval of positive width at or before `last`: a periodic period may end with knots of
    /// multiplicity above one.
    fn last_interval(&self, last: usize) -> usize {
        let mut i = last;
        while compare_exact(
            self.knots[i],
            self.knots[i + 1],
            "knots of one vector, exact: equal knots are one knot of higher multiplicity",
        ) == Ordering::Equal
        {
            i -= 1;
        }
        i
    }

    /// The first interval of positive width at or after `first`.
    fn first_interval(&self, first: usize) -> usize {
        let mut i = first;
        while compare_exact(
            self.knots[i],
            self.knots[i + 1],
            "knots of one vector, exact: equal knots are one knot of higher multiplicity",
        ) == Ordering::Equal
        {
            i += 1;
        }
        i
    }

    /// The degree + 1 basis functions that do not vanish at t, with their derivatives up to `order` (A2.3), without
    /// allocation.
    ///
    /// # Preconditions
    /// As for [`KnotVector::span`]; `order` ≤ `MAX_DERIVATIVE_ORDER`.
    ///
    /// # Cost
    /// O(log n + degree² + degree · `order`²) for n knots, without allocation.
    pub fn basis(&self, t: f64, order: usize) -> Basis {
        let mut basis = Basis::EMPTY;
        self.basis_into(t, order, &mut basis);
        basis
    }

    /// [`KnotVector::basis`] written into `basis`, for a caller that keeps it in a place of its own (the samples of the
    /// directions of a surface) instead of moving it there: every row, the derivatives above `order` as 0. The places
    /// of the functions beyond the degree are left as they are.
    ///
    /// # Preconditions
    /// As for [`KnotVector::basis`].
    ///
    /// # Cost
    /// As for [`KnotVector::basis`], without the copy of the result.
    pub(crate) fn basis_into(&self, t: f64, order: usize, basis: &mut Basis) {
        with_width!(self.degree, W => basis.fill(&self.local_basis::<W>(t, order), order));
    }

    /// [`KnotVector::basis`] in tables of the width `W`: without derivatives the triangle of the values (A2.2), with
    /// them the same triangle kept whole and the derivatives from it (A2.3, [`with_derivatives`]), with the same
    /// arithmetic for the values, so the same values.
    ///
    /// # Preconditions
    /// As for [`KnotVector::basis`]; `W` is the degree + 1 ([`with_width`]).
    pub(crate) fn local_basis<const W: usize>(&self, t: f64, order: usize) -> LocalBasis<W> {
        const _: () = assert!(MAX_DERIVATIVE_ORDER == 3, "an arm per order of derivative");
        assert!(
            order <= MAX_DERIVATIVE_ORDER,
            "derivatives up to order {MAX_DERIVATIVE_ORDER}, got {order}"
        );
        assert_eq!(W, self.degree + 1, "the tables of a basis are sized to its degree");
        let span = self.span(t);
        basis_around::<W>(span as isize - self.degree as isize, self.around(span), t, order)
    }

    /// Checks `weights` against the invariant of the weights of a curve with these knots: empty (not rational) or one
    /// per control point, each above zero ([`check_weights`]).
    ///
    /// # Errors
    /// As for [`check_weights`].
    pub fn check_weights(&self, weights: &[f64]) -> Result<(), NurbsError> {
        check_weights(weights, self.count())
    }

    /// The clamped knot vector of `degree` over [0, 1] with `spans` knot intervals of equal width: the inner knots
    /// k / `spans` ([`part_bounds`]) once each, the ends `degree` + 1 times.
    ///
    /// # Errors
    /// As [`KnotVector::new`]: [`NurbsError::Multiplicity`] for inner knots of a degree below 3, which would not be C2
    /// at them; [`NurbsError::Degree`] for a degree outside 1 to [`MAX_NURBS_DEGREE`].
    ///
    /// # Preconditions
    /// `spans` ≥ 1.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::KnotVector;
    ///
    /// let knots = KnotVector::clamped_uniform(3, 4).expect("a cubic is C2 at simple knots");
    /// assert_eq!(knots.knots(), [0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0]);
    /// assert!(KnotVector::clamped_uniform(2, 2).is_err());
    /// ```
    pub fn clamped_uniform(degree: usize, spans: usize) -> Result<KnotVector, NurbsError> {
        assert!(spans >= 1, "a knot vector has at least one span");
        KnotVector::clamped(degree, &part_bounds(0.0, 1.0, spans).collect::<Vec<f64>>())
    }

    /// The open knot vector of the degree `degree` with the distinct knots `breaks`, each end repeated to the order: a
    /// spline over it starts and ends at its first and last control point.
    ///
    /// # Errors
    /// As [`KnotVector::new`].
    ///
    /// # Preconditions
    /// At least two breaks.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::KnotVector;
    ///
    /// let knots = KnotVector::clamped(3, &[1.0, 2.5, 4.0]).expect("ascending breaks");
    /// assert_eq!(knots.knots(), [1.0, 1.0, 1.0, 1.0, 2.5, 4.0, 4.0, 4.0, 4.0]);
    /// ```
    pub fn clamped(degree: usize, breaks: &[f64]) -> Result<KnotVector, NurbsError> {
        let [first, .., last] = breaks else {
            panic!("a clamped knot vector has at least two breaks, got {breaks:?}");
        };
        let mut knots = Vec::with_capacity(breaks.len() + 2 * degree);
        knots.resize(degree, *first);
        knots.extend_from_slice(breaks);
        knots.extend(std::iter::repeat_n(*last, degree));
        KnotVector::new(degree, knots, false)
    }

    /// The support of the basis function `i`: from knot(i) to knot(i + degree + 1), outside of which it vanishes.
    ///
    /// # Preconditions
    /// `i` is the index of a control point (below [`KnotVector::count`]).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::KnotVector;
    ///
    /// // A clamped cubic with the inner knot 1/2: the first function lives over [0, 1/2], the second over [0, 1].
    /// let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("knots");
    /// assert_eq!(knots.support(0), (0.0, 0.5));
    /// assert_eq!(knots.support(1), (0.0, 1.0));
    /// ```
    pub fn support(&self, i: usize) -> (f64, f64) {
        assert!(
            i < self.count(),
            "a basis function of {} control points, not {i}",
            self.count()
        );
        (self.knot(i as isize), self.knot((i + self.degree + 1) as isize))
    }

    /// The lowest order of derivative at which the basis function `i` does not vanish at the parameter `x`: 0 inside
    /// its support, where it is positive, and at a clamped end, where it is 1; at an end of its support where the knot
    /// of `x` stands μ times among its own knots, p − μ + 1 (the function and its derivatives up to the order p − μ
    /// vanish there, p the degree); none outside its support, where it vanishes with every derivative. Whether `x` is a
    /// knot is decided by [`compare_parameters`] and [`same_parameter`]: a place within the parameter resolution of a
    /// knot is that knot. Of a periodic vector `x` stands for every place a whole number of periods away
    /// ([`KnotVector::reduce`]), and the lowest order of these places counts: a support that reaches over the end of the
    /// period meets its start there.
    ///
    /// What binds a control point of a net to a held line of the grid: its function across the line binds the order k
    /// if this order is at most k.
    ///
    /// # Parameters
    /// - `i`: the index of the basis function.
    /// - `x`: the parameter.
    ///
    /// # Returns
    /// The lowest order whose derivative does not vanish at `x`; none outside the support.
    ///
    /// # Preconditions
    /// `i` is the index of a control point.
    ///
    /// # Cost
    /// O(degree).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::KnotVector;
    ///
    /// // A clamped cubic of two spans: at the start the first function is 1, the second starts with its slope, the third
    /// // with its curvature, the fourth with its third derivative; the fifth lives only on the second span.
    /// let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("knots");
    /// let orders: Vec<Option<usize>> = (0..5).map(|i| knots.nonvanishing_order(i, 0.0)).collect();
    /// assert_eq!(orders, [Some(0), Some(1), Some(2), Some(3), None]);
    /// // Inside the support every function is positive.
    /// assert_eq!(knots.nonvanishing_order(4, 0.75), Some(0));
    /// ```
    pub fn nonvanishing_order(&self, i: usize, x: f64) -> Option<usize> {
        let order_at = |x: f64| {
            let (start, end) = self.support(i);
            match (compare_parameters(start, x), compare_parameters(x, end)) {
                (Comparison::Greater, _) | (_, Comparison::Greater) => None,
                (Comparison::Less, Comparison::Less) => Some(0),
                _ => {
                    let p = self.degree;
                    let multiplicity = (i..=i + p + 1)
                        .filter(|&k| same_parameter(self.knot(k as isize), x))
                        .count();
                    // All p + 2 knots at x: a function of an empty support, which a valid vector does not have.
                    Some((p + 1).saturating_sub(multiplicity))
                }
            }
        };
        match self.period() {
            // The support of a function lies within [k_0, k_0 + 2·period): it meets x or x + period of the reduced x, or
            // x − period where x lies within the resolution below the end of the period, which is its start.
            Some(period) => {
                let x = self.reduce(x);
                [x - period, x, x + period].into_iter().filter_map(order_at).min()
            }
            None => order_at(x),
        }
    }
}

/// The basis of the degree `W` − 1 at `t` with its derivatives up to `order`, of the 2p knots `around` the knot
/// interval that holds `t` (u[span − p + 1] … u[span + p] for the interval [u[span], u[span + 1])), with the first
/// control point `first` = span − p.
///
/// # Preconditions
/// `around` holds 2(`W` − 1) knots; `order` ≤ [`MAX_DERIVATIVE_ORDER`].
fn basis_around<const W: usize>(first: isize, around: &[f64], t: f64, order: usize) -> LocalBasis<W> {
    let p = W - 1;
    // For j in 1..=p: left[j] = t − u[span + 1 − j] and right[j] = u[span + j] − t.
    let mut left = [0.0; W];
    let mut right = [0.0; W];
    for j in 1..W {
        left[j] = t - around[p - j];
        right[j] = around[p - 1 + j] - t;
    }
    match order {
        0 => values_only(first, &left, &right),
        1 => with_derivatives::<W, 1>(first, &left, &right),
        2 => with_derivatives::<W, 2>(first, &left, &right),
        _ => with_derivatives::<W, 3>(first, &left, &right),
    }
}

/// The basis functions of B-spline data that do not vanish at `t`, with their derivatives up to `order`, of knots that
/// need not satisfy the invariant of a [`KnotVector`]: inner knots of a multiplicity up to the degree (a corner, a simple
/// knot of a quadratic). The function of the interval that holds `t` ([u_i, u_{i+1}) of positive width; at the end of the
/// range the last one, at its start the first one), as [`KnotVector::basis`] gives it for knots that satisfy it.
///
/// # Parameters
/// - `degree`: the degree p, 1 to [`MAX_NURBS_DEGREE`].
/// - `knots`: n + p + 1 knots for n control points, not falling; the range is u_p … u_n.
/// - `t`: the parameter, in the range within the parameter resolution.
/// - `order`: the highest derivative, at most [`MAX_DERIVATIVE_ORDER`].
///
/// # Returns
/// The basis; [`Basis::first`] is the index of the control point of its first function.
///
/// # Preconditions
/// As in the parameters; the range has a positive width.
///
/// # Cost
/// O(log n + p² + p · `order`²), without allocation.
pub(crate) fn data_basis(degree: usize, knots: &[f64], t: f64, order: usize) -> Basis {
    assert!(
        (1..=MAX_NURBS_DEGREE).contains(&degree) && order <= MAX_DERIVATIVE_ORDER,
        "a basis of the degree {degree} up to the order {order}"
    );
    assert!(
        knots.len() > 2 * degree + 1,
        "B-spline data of the degree {degree} have more than {} knots",
        2 * degree + 1
    );
    let n = knots.len() - degree - 1;
    let same = |a: f64, b: f64| {
        compare_exact(
            a,
            b,
            "knots of one vector, exact: equal knots are one knot of higher multiplicity",
        ) == Ordering::Equal
    };
    let at_or_below = |knot: f64| compare_exact(knot, t, "a parameter against a knot: the basis is continuous at it");
    let mut span = degree + knots[degree + 1..n].partition_point(|&k| at_or_below(k) != Ordering::Greater);
    if at_or_below(knots[degree]) != Ordering::Less {
        // At or before the start: the first interval of positive width.
        span = degree;
        while same(knots[span], knots[span + 1]) {
            span += 1;
        }
    } else {
        // Inside or at the end: the last interval of positive width at or before the one found.
        while same(knots[span], knots[span + 1]) {
            span -= 1;
        }
    }
    let mut basis = Basis::EMPTY;
    let around = &knots[span + 1 - degree..=span + degree];
    with_width!(degree, W => basis.fill(&basis_around::<W>(span as isize - degree as isize, around, t, order), order));
    basis
}

/// The basis of the degree `W` − 1 without derivatives (A2.2), of the parameter with the differences to the knots `left`
/// and `right` as [`KnotVector::local_basis`] forms them, with the first control point `first`.
fn values_only<const W: usize>(first: isize, left: &[f64; W], right: &[f64; W]) -> LocalBasis<W> {
    let mut basis = LocalBasis {
        first,
        values: [[0.0; W]; BASIS_ORDERS],
    };
    let n = &mut basis.values[0];
    n[0] = 1.0;
    for j in 1..W {
        let mut saved = 0.0;
        for r in 0..j {
            let temp = n[r] / (right[r + 1] + left[j - r]);
            n[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        n[j] = saved;
    }
    basis
}

/// The basis of the degree `W` − 1 with its derivatives up to the order `ORDER` (A2.3), of the parameter with the
/// differences to the knots `left` and `right` as [`KnotVector::local_basis`] forms them, with the first control point
/// `first`. The degree and the order are constants, so that every loop has a constant length.
///
/// # Preconditions
/// `ORDER` ≤ [`MAX_DERIVATIVE_ORDER`].
fn with_derivatives<const W: usize, const ORDER: usize>(
    first: isize,
    left: &[f64; W],
    right: &[f64; W],
) -> LocalBasis<W> {
    let p = W - 1;
    // The triangle of the values: below the diagonal the differences of the knots, from it upwards the functions of
    // every degree up to p.
    let mut ndu = [[0.0; W]; W];
    ndu[0][0] = 1.0;
    for j in 1..W {
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }
    let mut basis = LocalBasis {
        first,
        values: [[0.0; W]; BASIS_ORDERS],
    };
    let values = &mut basis.values;
    for j in 0..W {
        values[0][j] = ndu[j][p];
    }
    // The derivatives: for each function r the coefficients a of its k-th derivative as a combination of the
    // functions of degree p − k, two rows that alternate as k grows.
    let pi = p as isize;
    for r in 0..=pi {
        let mut a = [[0.0; W]; 2];
        let (mut s1, mut s2) = (0, 1);
        a[s1][0] = 1.0;
        for k in 1..=ORDER.min(p) as isize {
            let (rk, pk) = (r - k, pi - k);
            let mut d = 0.0;
            if r >= k {
                a[s2][0] = a[s1][0] / ndu[(pk + 1) as usize][rk as usize];
                d = a[s2][0] * ndu[rk as usize][pk as usize];
            }
            let j1 = if rk >= -1 { 1 } else { -rk };
            let j2 = if r - 1 <= pk { k - 1 } else { pi - r };
            for j in j1..=j2 {
                let i = (rk + j) as usize;
                a[s2][j as usize] = (a[s1][j as usize] - a[s1][(j - 1) as usize]) / ndu[(pk + 1) as usize][i];
                d += a[s2][j as usize] * ndu[i][pk as usize];
            }
            if r <= pk {
                a[s2][k as usize] = -a[s1][(k - 1) as usize] / ndu[(pk + 1) as usize][r as usize];
                d += a[s2][k as usize] * ndu[r as usize][pk as usize];
            }
            values[k as usize][r as usize] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }
    // The factors p!/(p − k)! of the k-th derivative.
    let mut factor = p as f64;
    for (below, row) in values[1..=ORDER.min(p)].iter_mut().enumerate() {
        for value in row {
            *value *= factor;
        }
        factor *= (p - below - 1) as f64;
    }
    basis
}

/// Checks `weights` against the invariant of the weights of a NURBS with `count` control points: empty (not
/// rational) or one per control point, each above zero and finite.
///
/// # Errors
/// [`NurbsError::WeightCount`] for a wrong number, [`NurbsError::Weight`] with the index of the first weight that is
/// not positive.
pub(crate) fn check_weights(weights: &[f64], count: usize) -> Result<(), NurbsError> {
    if weights.is_empty() {
        return Ok(());
    }
    if weights.len() != count {
        return Err(NurbsError::WeightCount(count, weights.len()));
    }
    match weights.iter().position(|&w| {
        !w.is_finite() || compare_exact(w, 0.0, "a weight as given, checked against the invariant") != Ordering::Greater
    }) {
        Some(i) => Err(NurbsError::Weight(i)),
        None => Ok(()),
    }
}

/// Checks that no knot has a multiplicity above degree − 2: open the inner knots, periodic every knot, k_0 joined with
/// k_N.
fn check_multiplicities(degree: usize, knots: &[f64], periodic: bool) -> Result<(), NurbsError> {
    let n = knots.len();
    let (from, to) = if periodic {
        (0, n - 1)
    } else {
        (degree + 1, n - degree - 1)
    };
    let mut i = from;
    while i < to {
        let mut m = 1;
        while i + m < to
            && compare_exact(
                knots[i + m],
                knots[i],
                "knots of one vector, exact: equal knots are one knot of higher multiplicity",
            ) == Ordering::Equal
        {
            m += 1;
        }
        let mut total = m;
        if periodic && i == 0 {
            // k_0 joins the knots equal to k_N at the end of the period.
            total += knots
                .iter()
                .rev()
                .take_while(|&&k| {
                    compare_exact(
                        k,
                        knots[n - 1],
                        "knots of one vector, exact: equal knots are one knot of higher multiplicity",
                    ) == Ordering::Equal
                })
                .count()
                - 1;
        }
        if total + 2 > degree {
            return Err(NurbsError::Multiplicity(knots[i], total));
        }
        i += m;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A cubic with the inner knots 1, 2.5 and 3 over [0, 4].
    fn open() -> KnotVector {
        let k = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.5, 3.0, 4.0, 4.0, 4.0, 4.0];
        KnotVector::new(3, k, false).expect("valid knots")
    }

    /// A periodic cubic with the knots 0, 1, 2.5, 3, 4 over one period: four control points.
    fn periodic() -> KnotVector {
        KnotVector::new(3, vec![0.0, 1.0, 2.5, 3.0, 4.0], true).expect("valid knots")
    }

    #[test]
    fn the_distinct_knots_carry_their_multiplicity_and_a_period_lists_its_seam_once() {
        assert_eq!(open().distinct(), [(0.0, 4), (1.0, 1), (2.5, 1), (3.0, 1), (4.0, 4)]);
        assert_eq!(periodic().distinct(), [(0.0, 1), (1.0, 1), (2.5, 1), (3.0, 1)]);
        // A knot at the seam of multiplicity 2, one of the two at the end of the period; the multiplicities of a period
        // add up to its control points.
        let quintic = KnotVector::new(5, vec![0.0, 1.0, 2.0, 2.0, 3.0, 4.0, 4.0], true).expect("valid knots");
        assert_eq!(quintic.distinct(), [(0.0, 2), (1.0, 1), (2.0, 2), (3.0, 1)]);
        assert_eq!(
            quintic.distinct().iter().map(|&(_, m)| m).sum::<usize>(),
            quintic.count()
        );
    }

    #[test]
    fn knots_group_by_equal_values_only() {
        assert_eq!(grouped_knots(&[]), []);
        assert_eq!(grouped_knots(&[1.0, 1.0, 1.5]), [(1.0, 2), (1.5, 1)]);
    }

    /// The lowest order of the derivatives of the basis function `i` at `x` that does not vanish, from the polynomial
    /// pieces on both sides of `x`: each piece's derivatives at the middle of its interval, carried to `x` by its Taylor
    /// series (exact for a cubic). None if every derivative vanishes from both sides.
    fn lowest_order_from_the_pieces(k: &KnotVector, i: usize, x: f64) -> Option<usize> {
        assert_eq!(
            k.degree(),
            MAX_DERIVATIVE_ORDER,
            "the Taylor series of a cubic ends at its third derivative"
        );
        let shifts: &[f64] = match k.period() {
            Some(period) => &[-period, 0.0, period],
            None => &[0.0],
        };
        let count = k.count() as isize;
        let mut lowest = None::<usize>;
        for &shift in shifts {
            for (_, a, b) in k.intervals() {
                let (a, b) = (a + shift, b + shift);
                if x < a || b < x {
                    continue;
                }
                let y = (a + b) / 2.0;
                let basis = k.basis(k.reduce(y), MAX_DERIVATIVE_ORDER);
                let Some(r) = (0..=k.degree()).find(|&r| (basis.first() + r as isize).rem_euclid(count) == i as isize)
                else {
                    continue;
                };
                let at_y: Vec<f64> = (0..=MAX_DERIVATIVE_ORDER).map(|m| basis.at(m, r)).collect();
                let at_x = |order: usize| {
                    let (mut sum, mut term) = (0.0, 1.0);
                    for (m, d) in at_y.iter().enumerate().skip(order) {
                        if m > order {
                            term *= (x - y) / (m - order) as f64;
                        }
                        sum += d * term;
                    }
                    sum
                };
                if let Some(order) = (0..=MAX_DERIVATIVE_ORDER).find(|&order| at_x(order).abs() > 1e-9) {
                    lowest = Some(lowest.map_or(order, |l| l.min(order)));
                }
            }
        }
        lowest
    }

    #[test]
    fn the_lowest_order_that_does_not_vanish_is_that_of_the_pieces_beside_the_place() {
        // The rule of the multiplicity against the derivatives of the polynomial pieces on both sides, at every knot
        // (inner ones of multiplicity 1, ends clamped or continued over the period) and inside every interval.
        for k in [open(), periodic()] {
            let (lo, hi) = k.range();
            let mut places: Vec<f64> = k.knots().iter().copied().filter(|&t| lo <= t && t <= hi).collect();
            places.extend(k.intervals().map(|(_, a, b)| (a + b) / 2.0));
            for &x in &places {
                for i in 0..k.count() {
                    assert_eq!(
                        k.nonvanishing_order(i, x),
                        lowest_order_from_the_pieces(&k, i, x),
                        "function {i} at {x}, periodic: {}",
                        k.is_periodic()
                    );
                }
            }
        }
    }

    #[test]
    fn a_place_within_the_resolution_of_a_knot_is_the_knot_and_the_end_of_a_period_is_its_start() {
        let (k, p) = (open(), periodic());
        let near = 1.0 + 0.1 * parameter_resolution_at(1.0);
        for i in 0..k.count() {
            assert_eq!(k.nonvanishing_order(i, near), k.nonvanishing_order(i, 1.0));
        }
        let below_end = 4.0 - 0.1 * parameter_resolution_at(4.0);
        for i in 0..p.count() {
            assert_eq!(p.nonvanishing_order(i, below_end), p.nonvanishing_order(i, 0.0));
            assert_eq!(p.nonvanishing_order(i, 4.0), p.nonvanishing_order(i, 0.0));
        }
    }

    #[test]
    fn a_clamped_uniform_vector_has_equal_spans_and_refuses_inner_knots_below_the_cubic() {
        let quintic = KnotVector::clamped_uniform(5, 3).expect("C2 at simple knots");
        assert_eq!(quintic.count(), 8);
        let widths: Vec<f64> = quintic.intervals().map(|(_, a, b)| b - a).collect();
        assert_eq!(widths.len(), 3);
        assert!(widths.iter().all(|w| (w - 1.0 / 3.0).abs() < 1e-15));
        // One span has no inner knot: every degree.
        for degree in 1..=MAX_NURBS_DEGREE {
            assert_eq!(
                KnotVector::clamped_uniform(degree, 1).expect("a Bézier span").count(),
                degree + 1
            );
        }
        assert!(matches!(
            KnotVector::clamped_uniform(2, 3),
            Err(NurbsError::Multiplicity(..))
        ));
        assert_eq!(KnotVector::clamped_uniform(0, 1), Err(NurbsError::Degree(0)));
    }

    #[test]
    fn a_support_runs_from_the_first_to_the_last_knot_of_its_function() {
        let (k, p) = (open(), periodic());
        assert_eq!(k.support(0), (0.0, 1.0));
        assert_eq!(k.support(3), (0.0, 4.0));
        assert_eq!(k.support(k.count() - 1), (3.0, 4.0));
        // Of a periodic vector the last supports reach over the end of the period, continued by it.
        assert_eq!(p.support(3), (3.0, 7.0));
    }

    #[test]
    fn the_basis_of_data_is_that_of_the_knot_vector_and_reaches_knots_of_the_degree() {
        // The general case (knots as given) against the special one (a knot vector of the kernel), with derivatives.
        let k = open();
        for i in 0..=40 {
            let t = i as f64 * 0.1;
            let (data, vector) = (data_basis(3, k.knots(), t, 3), k.basis(t, 3));
            assert_eq!(data.first(), vector.first());
            for order in 0..=3 {
                for r in 0..=3 {
                    assert!(
                        crate::test_support::same_value(data.at(order, r), vector.at(order, r)),
                        "{t} {order} {r}"
                    );
                }
            }
        }
        // A knot of multiplicity 3 of a cubic: at it only the function of the point there, 1; the basis sums to 1
        // around it.
        let corner = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
        let at = data_basis(3, &corner, 1.0, 0);
        assert_eq!(at.first(), 3);
        assert!(crate::test_support::same_value(at.at(0, 0), 1.0));
        for t in [0.5, 0.999, 1.001, 2.0] {
            let b = data_basis(3, &corner, t, 1);
            let (sum, slope): (f64, f64) = (0..=3)
                .map(|r| (b.at(0, r), b.at(1, r)))
                .fold((0.0, 0.0), |a, v| (a.0 + v.0, a.1 + v.1));
            assert!(crate::test_support::same_value(sum, 1.0) && slope.abs() < 1e-12, "{t}");
        }
    }

    #[test]
    fn the_values_alone_are_those_of_the_basis_with_derivatives() {
        // The special case (order 0, A2.2) against the general one (A2.3): the same values within the accuracy of a
        // measurement.
        for k in [open(), periodic()] {
            for i in 0..40 {
                let t = i as f64 * 0.1;
                let (alone, full) = (k.basis(t, 0), k.basis(t, 2));
                assert_eq!(alone.first(), full.first());
                for r in 0..=3 {
                    assert!(
                        crate::test_support::same_value(alone.at(0, r), full.at(0, r)),
                        "at {t}, function {r}: {} against {}",
                        alone.at(0, r),
                        full.at(0, r)
                    );
                }
            }
        }
    }

    /// An open vector of `degree` over [0, 4] with the inner knots 1, 2.5 and 3 (without them below degree 3, which
    /// allows no inner knot) and, from degree 3 on, a periodic one with degree + 2 knot intervals.
    fn of_degree(degree: usize) -> Vec<KnotVector> {
        let inner: &[f64] = if degree >= 3 { &[1.0, 2.5, 3.0] } else { &[] };
        let mut open = vec![0.0; degree + 1];
        open.extend_from_slice(inner);
        open.extend(vec![4.0; degree + 1]);
        let mut vectors = vec![KnotVector::new(degree, open, false).expect("a clamped vector")];
        if degree >= 3 {
            let count = degree + 2;
            let around = (0..=count).map(|i| 4.0 * i as f64 / count as f64).collect();
            vectors.push(KnotVector::new(degree, around, true).expect("a periodic vector"));
        }
        vectors
    }

    #[test]
    fn the_basis_of_every_degree_sums_to_one_and_is_the_one_in_tables_of_its_degree() {
        for degree in 1..=MAX_NURBS_DEGREE {
            for k in of_degree(degree) {
                for i in 0..=40 {
                    let t = i as f64 * 0.1;
                    // Every order is compiled for itself: each against the highest one.
                    let all = k.basis(t, MAX_DERIVATIVE_ORDER);
                    let sum: f64 = (0..=degree).map(|r| all.at(0, r)).sum();
                    assert!((sum - 1.0).abs() < 1e-13, "degree {degree} at {t}: {sum}");
                    for order in 0..=MAX_DERIVATIVE_ORDER {
                        let b = k.basis(t, order);
                        for d in 0..=order {
                            for r in 0..=degree {
                                assert_eq!(b.at(d, r), all.at(d, r), "degree {degree}, order {d} of {r} at {t}");
                            }
                        }
                        with_width!(degree, W => {
                            let local = k.local_basis::<W>(t, order);
                            assert_eq!(local.first, b.first());
                            for (d, row) in local.values.iter().enumerate() {
                                for (r, &value) in row.iter().enumerate() {
                                    let expected = if d <= order { b.at(d, r) } else { 0.0 };
                                    assert_eq!(value, expected, "degree {degree}, order {d} of function {r} at {t}");
                                }
                            }
                        });
                    }
                }
            }
        }
    }

    #[test]
    #[should_panic(expected = "sized to its degree")]
    fn tables_of_another_width_than_the_degree_plus_one_are_refused() {
        open().local_basis::<3>(0.5, 0);
    }

    #[test]
    fn the_basis_sums_to_one_and_its_derivatives_to_zero() {
        for k in [open(), periodic()] {
            for i in 0..40 {
                let t = i as f64 * 0.1;
                let b = k.basis(t, 3);
                let sums: Vec<f64> = (0..=3).map(|d| (0..=3).map(|r| b.at(d, r)).sum()).collect();
                assert!((sums[0] - 1.0).abs() < 1e-14, "at {t}: {sums:?}");
                assert!(sums[1..].iter().all(|s| s.abs() < 1e-11), "at {t}: {sums:?}");
            }
        }
    }

    #[test]
    fn the_basis_derivatives_match_differences() {
        let h = 1e-6;
        for k in [open(), periodic()] {
            for t in [0.3, 1.2, 1.7, 2.7, 3.6] {
                let b = k.basis(t, 3);
                let (lo, hi) = (k.basis(t - h, 3), k.basis(t + h, 3));
                assert_eq!(lo.first(), b.first());
                for d in 0..3 {
                    for r in 0..=3 {
                        let difference = (hi.at(d, r) - lo.at(d, r)) / (2.0 * h);
                        assert!(
                            (difference - b.at(d + 1, r)).abs() < 1e-5 * (1.0 + b.at(d + 1, r).abs()),
                            "order {} of function {r} at {t}",
                            d + 1
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn a_periodic_vector_continues_its_knots_and_wraps_its_first_index() {
        let k = periodic();
        assert_eq!(k.count(), 4);
        assert_eq!(k.range(), (0.0, 4.0));
        assert_eq!(k.period(), Some(4.0));
        assert_eq!(k.knot(-1), 3.0 - 4.0);
        assert_eq!(k.knot(6), 2.5 + 4.0);
        assert_eq!(k.reduce(-0.5), 3.5);
        assert_eq!(k.reduce(9.0), 1.0);
        assert_eq!(k.span(0.5), 0);
        assert_eq!(
            k.basis(0.5, 0).first(),
            -3,
            "the functions of the indices −3 to 0 reach into the first interval"
        );
    }

    #[test]
    fn the_knots_around_an_interval_are_those_of_the_index() {
        // The general case is knot(i) for every i: of every interval of an open and a periodic vector the 2p knots
        // around it, of the periodic one also beyond its period on both sides.
        for k in [open(), periodic()] {
            let p = k.degree() as isize;
            for (span, ..) in k.intervals() {
                let expected: Vec<f64> = (span as isize - p + 1..=span as isize + p).map(|i| k.knot(i)).collect();
                assert_eq!(k.around(span), expected, "the interval {span} of {k:?}");
            }
        }
    }

    #[test]
    fn the_intervals_are_those_of_positive_width_with_their_spans() {
        let expected = [(0.0, 1.0), (1.0, 2.5), (2.5, 3.0), (3.0, 4.0)];
        for k in [open(), periodic()] {
            let intervals: Vec<(usize, f64, f64)> = k.intervals().collect();
            assert_eq!(intervals.len(), expected.len());
            for (&(span, a, b), &(x, y)) in intervals.iter().zip(&expected) {
                assert_eq!((a, b), (x, y));
                // The special case (the span of an interval) against the general one (the span of a parameter).
                assert_eq!(span, k.span((a + b) / 2.0));
            }
            assert_eq!(k.end_widths(), (1.0, 1.0));
        }
        // A double inner knot leaves an interval of zero width out.
        let double = KnotVector::new(
            4,
            vec![0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 3.0, 3.0, 3.0, 3.0, 3.0],
            false,
        )
        .expect("valid knots");
        let intervals: Vec<(usize, f64, f64)> = double.intervals().collect();
        assert_eq!(intervals, vec![(4, 0.0, 1.0), (6, 1.0, 3.0)]);
        assert_eq!(double.end_widths(), (1.0, 2.0));
    }

    #[test]
    fn the_intervals_from_a_place_are_those_of_the_whole_walk_that_reach_it() {
        for k in [open(), periodic()] {
            let all: Vec<(usize, f64, f64)> = k.intervals().collect();
            for t in [-1.0, 0.0, 0.5, 1.0, 1.7, 2.5, 3.0, 3.5, 4.0, 9.0] {
                let from: Vec<(usize, f64, f64)> = k.intervals_from(t).collect();
                // The general case: every interval of the whole walk that reaches t, and nothing but intervals of it.
                let reaching: Vec<&(usize, f64, f64)> = all.iter().filter(|i| i.2 >= t).collect();
                assert!(reaching.iter().all(|i| from.contains(i)), "at {t}: {from:?}");
                assert!(from.iter().all(|i| all.contains(i)), "at {t}: {from:?}");
                // At most two intervals that end before t: the walk does not start at the beginning.
                assert!(from.iter().filter(|i| i.2 < t).count() <= 2, "at {t}: {from:?}");
            }
            assert_eq!(k.intervals_from(f64::NEG_INFINITY).collect::<Vec<_>>(), all);
        }
    }

    #[test]
    fn a_knot_interval_has_as_many_parts_as_a_cubic_has_extrema() {
        assert_eq!(open().parts_per_interval(), 1);
        let line = KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots");
        assert_eq!(line.parts_per_interval(), 1);
        let high =
            KnotVector::new(11, (0..24).map(|i| if i < 12 { 0.0 } else { 1.0 }).collect(), false).expect("valid knots");
        assert_eq!(high.parts_per_interval(), 5);
    }

    #[test]
    fn a_periodic_basis_repeats_with_its_period() {
        // The functions at t + period are those at t, with indices shifted by the number of control points.
        let k = periodic();
        for t in [0.2, 1.4, 3.9] {
            let (a, b) = (k.basis(t, 2), k.basis(k.reduce(t + 4.0), 2));
            assert_eq!(a.first(), b.first());
            for d in 0..=2 {
                for r in 0..=3 {
                    assert!((a.at(d, r) - b.at(d, r)).abs() < 1e-12);
                }
            }
        }
    }

    #[test]
    fn invalid_knots_are_refused() {
        assert_eq!(KnotVector::new(0, vec![0.0, 1.0], false), Err(NurbsError::Degree(0)));
        assert_eq!(KnotVector::new(12, vec![0.0, 1.0], false), Err(NurbsError::Degree(12)));
        let unclamped = vec![0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0];
        assert_eq!(KnotVector::new(3, unclamped, false), Err(NurbsError::NotClamped));
        let kinked = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
        assert_eq!(KnotVector::new(3, kinked, false), Err(NurbsError::Multiplicity(1.0, 2)));
        let falling = vec![0.0, 0.0, 0.0, 0.0, 2.0, 1.0, 3.0, 3.0, 3.0, 3.0];
        assert_eq!(KnotVector::new(3, falling, false), Err(NurbsError::KnotOrder(5)));
        let close = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0 + 1e-14, 3.0, 3.0, 3.0, 3.0];
        assert_eq!(KnotVector::new(3, close, false), Err(NurbsError::KnotsTooClose(4)));
        assert_eq!(
            KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false),
            Err(NurbsError::TooFewPoints(3))
        );
        assert_eq!(
            KnotVector::new(3, vec![1.0, 1.0, 1.0, 1.0, 1.0], true),
            Err(NurbsError::EmptyRange)
        );
        // k_0 joined with k_N: a double knot at the seam of a cubic.
        assert_eq!(
            KnotVector::new(3, vec![0.0, 0.0, 1.0, 2.0, 3.0, 4.0], true),
            Err(NurbsError::Multiplicity(0.0, 2))
        );
        assert_eq!(
            KnotVector::new(2, vec![0.0, 1.0, 2.0, 3.0], true),
            Err(NurbsError::Multiplicity(0.0, 1)),
            "a periodic quadratic is not C2 at its knots"
        );
    }

    /// The point at `t` of the periodic cubic over one period `knots` with the control points `points` around.
    fn periodic_point(knots: &[f64], points: &[(Vec3, f64)], t: f64) -> Vec3 {
        let vector = KnotVector::new(3, knots.to_vec(), true).expect("a periodic cubic");
        let basis = vector.basis(vector.reduce(t), 0);
        (0..=3)
            .map(|r| points[(basis.first() + r as isize).rem_euclid(points.len() as isize) as usize].0 * basis.at(0, r))
            .fold(Vec3::ZERO, |a, b| a + b)
    }

    #[test]
    fn a_knot_inserted_into_a_periodic_spline_keeps_it_also_across_the_end_of_the_period() {
        let knots = vec![0.0, 1.0, 2.5, 3.0, 4.5, 6.0];
        let line: Vec<(Vec3, f64)> = [(0.0, 0.0), (2.0, 1.0), (3.0, -1.0), (1.0, 3.0), (-1.0, 1.0)]
            .iter()
            .map(|&(x, y)| (Vec3::new(x, y, 0.0), 1.0))
            .collect();
        // In the first span, where the changed points run back over the start, inside, and in the last span.
        for u in [0.4, 2.7, 5.9] {
            let mut new = knots.clone();
            let mut lines = vec![line.clone()];
            insert_periodic_knot(3, &mut new, &mut lines, u);
            assert_eq!(new.len(), knots.len() + 1, "one knot more at {u}");
            assert_eq!(lines[0].len(), line.len() + 1, "one point more at {u}");
            for k in 0..=60 {
                let t = 6.0 * f64::from(k) / 60.0;
                let (before, after) = (periodic_point(&knots, &line, t), periodic_point(&new, &lines[0], t));
                assert!(
                    before.dist(after) < 1e-13,
                    "at {t} after inserting {u}: {before:?} against {after:?}"
                );
            }
        }
    }

    #[test]
    #[should_panic(expected = "inside the period")]
    fn a_knot_at_the_start_of_the_period_is_not_inserted() {
        let mut knots = vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0];
        let mut lines = vec![vec![(Vec3::ZERO, 1.0); 5]];
        insert_periodic_knot(3, &mut knots, &mut lines, 0.0);
    }

    /// Boehm's insertion of `u` into a B-spline of `degree`, once, on one line of points.
    fn inserted(degree: usize, knots: &[f64], line: &[(Vec3, f64)], u: f64) -> (Vec<f64>, Vec<(Vec3, f64)>) {
        let mut new = knots.to_vec();
        let mut lines = vec![line.to_vec()];
        insert_knot(degree, &mut new, &mut lines, u);
        (new, lines.remove(0))
    }

    #[test]
    fn a_knot_inserted_comes_out_again_and_a_real_kink_stays() {
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0, 4.0, 4.0];
        let point = |x: f64, y: f64, w: f64| (Vec3::new(x * w, y * w, 0.0), w);
        let line = vec![
            point(0.0, 0.0, 1.0),
            point(1.0, 2.0, 0.5),
            point(2.0, -1.0, 1.0),
            point(3.0, 3.0, 0.75),
            point(4.0, 0.0, 1.0),
            point(5.0, 1.0, 1.0),
            point(6.0, 0.0, 1.0),
        ];
        // Twice at the knot 2, which then has the multiplicity 3 of a cubic.
        let (once, line_once) = inserted(3, &knots, &line, 2.0);
        let (mut twice, line_twice) = inserted(3, &once, &line_once, 2.0);
        let mut lines = vec![line_twice];
        assert!(remove_knot(3, &mut twice, &mut lines, 7, 3, 1e-9));
        assert!(remove_knot(3, &mut twice, &mut lines, 6, 2, 1e-9));
        assert_eq!(twice, knots);
        for (a, b) in lines[0].iter().zip(&line) {
            assert!(
                a.0.dist(b.0) < 1e-12 && (a.1 - b.1).abs() < 1e-12,
                "{a:?} against {b:?}"
            );
        }
        // A point moved near the knot: a kink no removal may smooth away, and nothing changes.
        let (mut twice, mut moved) = inserted(3, &once, &line_once, 2.0);
        moved[5].0 = moved[5].0 + Vec3::new(0.0, 0.5, 0.0);
        let before = moved.clone();
        let mut lines = vec![moved];
        let knots_before = twice.clone();
        assert!(!remove_knot(3, &mut twice, &mut lines, 7, 3, 1e-9));
        assert_eq!(lines[0], before);
        assert_eq!(twice, knots_before);
    }

    /// The point at `t` of the spline of `degree` with `knots` and the homogeneous `line`, by de Boor's algorithm on
    /// the last span of the range that holds t: a reference that needs no clamped knots.
    fn de_boor(degree: usize, knots: &[f64], line: &[(Vec3, f64)], t: f64) -> Vec3 {
        let k = (degree..line.len())
            .rev()
            .find(|&k| knots[k] <= t)
            .expect("t in the range");
        let mut d: Vec<(Vec3, f64)> = (0..=degree).map(|j| line[j + k - degree]).collect();
        for r in 1..=degree {
            for j in (r..=degree).rev() {
                let i = j + k - degree;
                let a = (t - knots[i]) / (knots[i + degree + 1 - r] - knots[i]);
                d[j] = (d[j - 1].0 * (1.0 - a) + d[j].0 * a, d[j - 1].1 * (1.0 - a) + d[j].1 * a);
            }
        }
        d[degree].0 * (1.0 / d[degree].1)
    }

    #[test]
    fn an_unclamped_spline_clamped_at_the_ends_of_its_range_is_the_same_spline() {
        // A rational cubic of seven points with the simple knots 0 to 10: its range is [3, 7], and both ends need two
        // insertions, the end 7 with the span before it.
        let knots: Vec<f64> = (0..=10).map(f64::from).collect();
        let point = |x: f64, y: f64, w: f64| (Vec3::new(x * w, y * w, 0.0), w);
        let line = vec![
            point(0.0, 0.0, 1.0),
            point(1.0, 2.0, 0.5),
            point(2.0, -1.0, 1.0),
            point(3.0, 3.0, 0.75),
            point(4.0, 0.0, 1.0),
            point(5.0, 1.0, 2.0),
            point(6.0, 0.0, 1.0),
        ];
        let mut clamped_knots = knots.clone();
        let mut lines = vec![line.clone()];
        clamp_ends(3, &mut clamped_knots, &mut lines, 3.0, 7.0);
        assert_eq!(clamped_knots, [3.0, 3.0, 3.0, 3.0, 4.0, 5.0, 6.0, 7.0, 7.0, 7.0, 7.0]);
        let vector = std::sync::Arc::new(KnotVector::new(3, clamped_knots, false).expect("clamped knots"));
        let points = lines[0].iter().map(|&(q, w)| q * (1.0 / w)).collect();
        let weights = lines[0].iter().map(|&(_, w)| w).collect();
        let curve = crate::nurbs::NurbsCurve::new(vector, points, weights).expect("regular");
        for i in 0..=40 {
            let t = 3.0 + f64::from(i) / 10.0;
            let reference = de_boor(3, &knots, &line, t);
            assert!(
                curve.eval(t).dist(reference) < 1e-12,
                "at {t}: {:?} against {reference:?}",
                curve.eval(t)
            );
        }
    }

    #[test]
    fn weights_are_none_or_positive_ones_per_control_point() {
        let k = open();
        assert_eq!(k.check_weights(&[]), Ok(()));
        assert_eq!(k.check_weights(&[1.0; 7]), Ok(()));
        assert_eq!(k.check_weights(&[1.0; 3]), Err(NurbsError::WeightCount(7, 3)));
        let mut w = [1.0; 7];
        w[4] = 0.0;
        assert_eq!(k.check_weights(&w), Err(NurbsError::Weight(4)));
        // The check of a curve is that of any count.
        assert_eq!(check_weights(&w, 7), k.check_weights(&w));
        assert_eq!(check_weights(&[1.0, f64::INFINITY], 2), Err(NurbsError::Weight(1)));
        assert_eq!(check_weights(&[1.0; 6], 12), Err(NurbsError::WeightCount(12, 6)));
    }
}
