//! Quintic pieces: a curve of any point type with numbered coordinates as one polynomial of degree [`PIECE_DEGREE`]
//! per interval between its nodes, kept in the power basis over the local parameter s ∈ [0, 1] of each interval. Two
//! objects are built on such pieces: the branch of an intersection while it is traced (in the algorithms above this
//! crate), whose pieces come after Hermite from the value and the first two derivatives at every node of its guide,
//! and the blend surface, whose curves of the cross section come from the value and the first derivative at every
//! node, with the second derivatives chosen so that the pieces join C3 ([`Pieces::interpolating`]).
//!
//! Both build their pieces the same way from the value and the first two derivatives at both ends of each interval
//! ([`hermite_points`]), and both evaluate, bound and subdivide them here: one evaluation gives every coordinate and
//! its derivatives up to [`MAX_DERIVATIVE_ORDER`], and the Bézier points of a piece, in whose convex hull it lies,
//! give its boxes, cones and bounds of the speed ([`Segment`]). The data a branch leaves when it is traced are the
//! same pieces as a NURBS curve of degree 5 with knots of multiplicity 3 ([`crate::Nurbs::from_c2_quintics`]).

use std::cmp::Ordering;
use std::ops::RangeInclusive;

use pm_numerics::{
    InnerProductSpace, Range, SolveError, SymmetricEnvelope, UpperBound, Vector, VectorSpace, bernstein_to_power,
    compare_exact, largest_exact, power_derivative, power_derivatives, power_to_bernstein,
};

use crate::approximation::UNDERFLOW;
use crate::bernstein::{Coordinates, Segment};
use crate::derivatives::MAX_DERIVATIVE_ORDER;
use crate::fit::FitPoint;
use crate::knots::KnotVector;

/// The degree of a piece: the lowest with which a polynomial meets the value and the first and second derivative at
/// both of its nodes, six conditions.
pub const PIECE_DEGREE: usize = 5;

/// The number of coefficients of a piece: one more than its degree.
pub const PIECE_POINTS: usize = PIECE_DEGREE + 1;

/// The degree of the square of a piece (its squared length, or the product of two of its coordinates): twice that of
/// the piece.
pub const SQUARED_DEGREE: usize = 2 * PIECE_DEGREE;

/// The number of Bernstein coefficients of [`SQUARED_DEGREE`].
pub const SQUARED_POINTS: usize = SQUARED_DEGREE + 1;

/// The binomial coefficient n over k, for the weights of [`PAIR_WEIGHTS`] at compile time.
const fn choose(n: usize, k: usize) -> u64 {
    let mut out: u64 = 1;
    let mut i = 0;
    while i < k {
        // Exact: the product of i + 1 consecutive numbers is divisible by (i + 1)!.
        out = out * (n - i) as u64 / (i + 1) as u64;
        i += 1;
    }
    out
}

/// The weights of the products Pᵢ · Pⱼ in the coefficient i + j of the squared length of a piece
/// ([`squared_norm_coefficients`]): binom(5, i) · binom(5, j) / binom(10, i + j), twice for i ≠ j, where (i, j) and
/// (j, i) give the same term, zero below the diagonal.
const PAIR_WEIGHTS: [[f64; PIECE_POINTS]; PIECE_POINTS] = {
    let mut w = [[0.0; PIECE_POINTS]; PIECE_POINTS];
    let mut i = 0;
    while i < PIECE_POINTS {
        let mut j = i;
        while j < PIECE_POINTS {
            let pairs = if i == j { 1 } else { 2 };
            w[i][j] = (pairs * choose(PIECE_DEGREE, i) * choose(PIECE_DEGREE, j)) as f64
                / choose(SQUARED_DEGREE, i + j) as f64;
            j += 1;
        }
        i += 1;
    }
    w
};

/// The Bernstein coefficients over [0, 1] of the squared length |P(t)|² of the piece with the Bernstein coefficients
/// `points`: the product of the polynomial with itself, c_k = Σ_{i+j=k} binom(5, i) · binom(5, j) / binom(10, k) ·
/// Pᵢ · Pⱼ ([`PAIR_WEIGHTS`]). For the distance of a point from a piece (its points less the point) and the distance of
/// a piece from an axis (its points across the axis).
///
/// # Cost
/// 21 scalar products and weighted sums, no allocation.
pub fn squared_norm_coefficients<P: InnerProductSpace>(points: &[P; PIECE_POINTS]) -> [f64; SQUARED_POINTS] {
    let mut c = [0.0; SQUARED_POINTS];
    for i in 0..PIECE_POINTS {
        for j in i..PIECE_POINTS {
            c[i + j] += points[i].dot(points[j]) * PAIR_WEIGHTS[i][j];
        }
    }
    c
}

/// The six coefficients of a piece over s ∈ [0, 1], as Bézier points or in the power basis (`c[j]` belongs to sʲ).
pub type Coefficients<P> = [P; PIECE_POINTS];

/// The value, the first and the second derivative of a curve at one place, in this order: what a curve joined C2 to
/// a neighbour must meet there, and what [`hermite_points`] takes at each end of a piece.
pub type Join<P> = [P; 3];

/// The Bézier points of the quintic piece of length `l` in the parameter t that has the value and the first and
/// second derivative by t `start` at its first node and `end` at its second, over s ∈ [0, 1] (t = t0 + s · l): the
/// Hermite interpolation of degree 5. Neighbouring pieces that share the three at a node join C2 there.
///
/// A Bézier piece of degree n starts with B₁ = B₀ + B′/n and B₂ = B₀ + 2B′/n + B″/(n(n − 1)), with the derivatives by
/// s, which are l and l² times those by t; and ends alike.
///
/// # Parameters
/// - `l`: the length of the interval in t, positive.
/// - `start`: value, first and second derivative by t at the first node.
/// - `end`: the same at the second node.
///
/// # Returns
/// The six Bézier points of the piece.
///
/// # Cost
/// O(degree) operations on P, no allocation.
pub fn hermite_points<P: VectorSpace>(l: f64, start: Join<P>, end: Join<P>) -> Coefficients<P> {
    let (p0, d0, s0) = (start[0], start[1] * l, start[2] * (l * l));
    let (p1, d1, s1) = (end[0], end[1] * l, end[2] * (l * l));
    let n = PIECE_DEGREE as f64;
    let bend = 1.0 / (n * (n - 1.0));
    [
        p0,
        p0 + d0 * (1.0 / n),
        p0 + d0 * (2.0 / n) + s0 * bend,
        p1 - d1 * (2.0 / n) + s1 * bend,
        p1 - d1 * (1.0 / n),
        p1,
    ]
}

/// The coefficients in the power basis of the piece with the Bézier points `points`.
///
/// # Cost
/// O(degree²) operations on P, no allocation.
pub fn power_form<P: VectorSpace>(points: &Coefficients<P>) -> Coefficients<P> {
    let mut power = [P::ZERO; PIECE_POINTS];
    bernstein_to_power(points, &mut power);
    power
}

/// The Bézier points of the piece with the coefficients `power` in the power basis.
///
/// # Cost
/// O(degree²) operations on P, no allocation.
pub fn bezier_form<P: VectorSpace>(power: &Coefficients<P>) -> Coefficients<P> {
    let mut points = [P::ZERO; PIECE_POINTS];
    power_to_bernstein(power, &mut points);
    points
}

/// The value at s of the piece with the coefficients `power` in the power basis and its derivatives in s up to
/// `order` ([`power_derivatives`]); the derivatives above `order` are zero.
///
/// # Preconditions
/// `order` ≤ [`MAX_DERIVATIVE_ORDER`].
///
/// # Cost
/// O(degree · order) operations on P, no allocation.
pub fn polynomial<P: VectorSpace>(power: &Coefficients<P>, s: f64, order: usize) -> [P; MAX_DERIVATIVE_ORDER + 1] {
    power_derivatives(power, s, order)
}

/// The roundings a coordinate of a Bézier point passes through in the conversion from the power basis
/// ([`power_to_bernstein`], b_k = Σ_{j ≤ k} binom(k, j) / binom(n, j) · c_j), counted at its formula: the binomials are
/// integers, exact; their ratio rounds once, its product with c_j once, and the sum of up to six terms from zero up to
/// five times, so a term carries at most seven roundings and the coordinate errs by at most γ₇ Σ_j w_kj |c_j| ≤ γ₇
/// Σ_j |c_j| (the weights are at most 1), γ₇ = 7u / (1 − 7u). One more for the second order of γ₇ and the sum of the
/// magnitudes, which is rounded up ([`UpperBound`]). Follows from the formula and the degree.
const CONVERSION_ROUNDINGS: f64 = 8.0;

/// The number of equal parts a piece is divided into as spans, so that a span has on average no more extrema than a
/// cubic one ([`KnotVector::parts_for_degree`]): two for a quintic.
pub const PIECE_PARTS: usize = KnotVector::parts_for_degree(PIECE_DEGREE);

/// How the second derivatives at the ends of a spline of [`Pieces::interpolating`] are fixed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SplineEnds<P> {
    /// An open spline. At an end with a value (first, last) the second derivative is that value, the join to a
    /// neighbour; at a free end the fourth derivative vanishes.
    Open([Option<P>; 2]),
    /// A closed spline over one period: the last node is the first moved by this winding, with the same derivatives,
    /// and the pieces join C3 there as everywhere.
    Periodic(P),
}

/// A curve of quintic pieces between ascending breaks, each in the power basis over s ∈ [0, 1], see the module.
///
/// Invariant: `breaks` ascend strictly and have one more entry than `pieces`, at least two; piece i runs from
/// `breaks[i]` to `breaks[i + 1]`. Established by [`Pieces::from_power`], which [`Pieces::from_bezier`] and with it
/// [`Pieces::interpolating`] build on; [`Pieces::mapped`] keeps the breaks.
///
/// # Cost
/// 8 bytes per break and 6 points per piece (48 bytes per coordinate of P).
#[derive(Clone, Debug, PartialEq)]
pub struct Pieces<P> {
    breaks: Vec<f64>,
    pieces: Vec<Coefficients<P>>,
}

impl<P: VectorSpace> Pieces<P> {
    /// The pieces with the Bézier points `points` between `breaks`.
    ///
    /// # Parameters
    /// - `breaks`: the nodes, ascending strictly.
    /// - `points`: the Bézier points of each piece, one fewer than the breaks.
    ///
    /// # Preconditions
    /// At least two breaks, ascending strictly, and one set of points per interval between them.
    ///
    /// # Cost
    /// One conversion to the power basis per piece; two allocations.
    pub fn from_bezier(breaks: Vec<f64>, points: &[Coefficients<P>]) -> Pieces<P> {
        Pieces::from_power(breaks, points.iter().map(power_form).collect())
    }

    /// The pieces with the coefficients `pieces` in the power basis over s ∈ [0, 1] between `breaks`, as they are held:
    /// the inverse of [`Pieces::coefficients`] and [`Pieces::breaks`].
    ///
    /// # Parameters
    /// - `breaks`: the nodes, ascending strictly.
    /// - `pieces`: the coefficients of each piece in the power basis, one fewer than the breaks.
    ///
    /// # Preconditions
    /// At least two breaks, ascending strictly, and one piece per interval between them (checked, as for
    /// [`Pieces::from_bezier`]).
    ///
    /// # Cost
    /// One pass over the breaks; no conversion, no allocation beyond the vectors given.
    pub fn from_power(breaks: Vec<f64>, pieces: Vec<Coefficients<P>>) -> Pieces<P> {
        assert!(
            breaks.len() >= 2
                && breaks.len() == pieces.len() + 1
                && breaks.windows(2).all(|w| compare_exact(
                    w[0],
                    w[1],
                    "breaks as given, whose strict order is the precondition, checked as given"
                ) == Ordering::Less),
            "the pieces of a curve run between at least two breaks of ascending t, one piece between each two"
        );
        Pieces { breaks, pieces }
    }

    /// The coefficients of every piece in the power basis over s ∈ [0, 1], as they are held, in the order of the
    /// breaks: with [`Pieces::breaks`] what [`Pieces::from_power`] takes to give the same pieces.
    ///
    /// # Cost
    /// O(1).
    pub fn coefficients(&self) -> &[Coefficients<P>] {
        &self.pieces
    }

    /// The same pieces with every coefficient mapped by `f`, a linear map of the points (a projection to some of their
    /// coordinates, a change of their basis): the pieces of the mapped curve over the same breaks. A map that takes
    /// coordinates as they are gives the same values where it is evaluated.
    ///
    /// # Preconditions
    /// `f` is linear: f(a + b) = f(a) + f(b) and f(k · a) = k · f(a); otherwise the result is no curve of mapped
    /// points.
    ///
    /// # Cost
    /// One call of `f` per coefficient; two allocations.
    pub fn mapped<Q: VectorSpace>(&self, f: impl Fn(P) -> Q) -> Pieces<Q> {
        Pieces {
            breaks: self.breaks.clone(),
            pieces: self.pieces.iter().map(|c| c.map(&f)).collect(),
        }
    }

    /// The range of t.
    pub fn range(&self) -> (f64, f64) {
        (self.breaks[0], self.breaks[self.breaks.len() - 1])
    }

    /// t of the nodes, ascending.
    pub fn breaks(&self) -> &[f64] {
        &self.breaks
    }

    /// The piece that holds t: on a node the one before it, beyond the range the first or the last.
    ///
    /// # Cost
    /// A binary search in the breaks.
    pub fn piece(&self, t: f64) -> usize {
        self.breaks
            .partition_point(|&b| {
                compare_exact(
                    b,
                    t,
                    "t against the breaks, the knots of the spline: on a node the piece before it, as documented",
                ) == Ordering::Less
            })
            .saturating_sub(1)
            .min(self.pieces.len() - 1)
    }

    /// The point and its derivatives in t up to `order` at t, from the piece that holds it ([`Pieces::piece`]);
    /// beyond the range the polynomial of the first or the last piece continued.
    ///
    /// # Preconditions
    /// `order` ≤ [`MAX_DERIVATIVE_ORDER`].
    ///
    /// # Cost
    /// A binary search and O(degree · order) operations on P, no allocation; the points are written into the result
    /// as they are computed.
    pub fn derivatives_at(&self, t: f64, order: usize) -> [P; MAX_DERIVATIVE_ORDER + 1] {
        self.derivatives_through(t, order)
    }

    /// The derivatives through `order` in the parameter of the spline. Entries above that order are zero.
    /// The returned array has room for all requested derivatives, up to the degree of the pieces.
    pub(crate) fn derivatives_through<const N: usize>(&self, t: f64, order: usize) -> [P; N] {
        assert!(
            order < N && order <= PIECE_DEGREE,
            "the requested derivatives fit the result and degree"
        );
        let (i, s, l) = self.local(t);
        let mut scale = 1.0;
        std::array::from_fn(|k| {
            if k > order {
                return P::ZERO;
            }
            if k > 0 {
                scale /= l;
            }
            power_derivative(&self.pieces[i], s, k) * scale
        })
    }

    /// The piece that holds t ([`Pieces::piece`]), the local parameter s of t in it and its length in t.
    fn local(&self, t: f64) -> (usize, f64, f64) {
        let i = self.piece(t);
        let (t0, t1) = (self.breaks[i], self.breaks[i + 1]);
        let l = t1 - t0;
        (i, (t - t0) / l, l)
    }

    /// The point at t: the value of [`Pieces::derivatives_at`] with the same bits, without the places for the
    /// derivatives.
    ///
    /// # Cost
    /// A binary search and O(degree) operations on P, one value of P on the way out.
    pub fn eval(&self, t: f64) -> P {
        let (i, s, _) = self.local(t);
        let [value] = power_derivatives::<P, PIECE_POINTS, 1>(&self.pieces[i], s, 0);
        value
    }

    /// The pieces that meet [lo, hi] with more than a node: from the one that holds lo, on a node the one after it,
    /// to the one that holds hi, on a node the one before it; for a range of one node the piece before it.
    ///
    /// # Cost
    /// Two binary searches in the nodes.
    pub fn pieces_over(&self, lo: f64, hi: f64) -> RangeInclusive<usize> {
        let last = self.piece(hi);
        let first = self
            .breaks
            .partition_point(|&b| {
                compare_exact(
                    b,
                    lo,
                    "the start of a range against the breaks, the knots of the spline: on a node the piece after it",
                ) != Ordering::Greater
            })
            .saturating_sub(1)
            .min(last);
        first..=last
    }

    /// The Bézier points of piece i over s ∈ [0, 1].
    ///
    /// # Preconditions
    /// i is below the number of pieces.
    pub fn bezier(&self, i: usize) -> Coefficients<P> {
        bezier_form(&self.pieces[i])
    }

    /// The Bézier points of piece i over s ∈ [0, 1] as ranges of their coordinates that hold the Bézier points of the
    /// exact polynomial of its coefficients in the power basis, the datum: those of [`Pieces::bezier`] widened by the
    /// bound of the rounding of the conversion ([`CONVERSION_ROUNDINGS`] units u = 2⁻⁵³ times Σ_{j ≤ k} |c_j| per
    /// coordinate of point k, and the subnormal numbers), rounded outward. For the bounds that hold the curve of the
    /// datum, not only the Bézier points as computed: the derivative bounds and the cones of a fit.
    ///
    /// # Preconditions
    /// i is below the number of pieces.
    ///
    /// # Cost
    /// One conversion and a sum of magnitudes per coordinate, O(degree²) operations, no allocation.
    pub fn bezier_ranges<const D: usize>(&self, i: usize) -> [[Range; D]; PIECE_POINTS]
    where
        P: Coordinates<D>,
    {
        let points = self.bezier(i);
        let power = self.pieces[i].map(Coordinates::coordinates);
        let unit = UpperBound::new(CONVERSION_ROUNDINGS * f64::EPSILON / 2.0);
        std::array::from_fn(|k| {
            let point = points[k].coordinates();
            std::array::from_fn(|d| {
                let magnitude: UpperBound = power[..=k].iter().map(|c| UpperBound::new(c[d].abs())).sum();
                Range::around(point[d], (magnitude * unit + UpperBound::new(UNDERFLOW)).value())
            })
        })
    }

    /// Piece i in Bernstein form over its interval of t, [breaks[i], breaks[i + 1]].
    ///
    /// # Preconditions
    /// i is below the number of pieces.
    pub fn segment(&self, i: usize) -> Segment<P> {
        Segment::polynomial(self.breaks[i], self.breaks[i + 1], &self.bezier(i))
    }

    /// The Bézier points of the pieces that meet [lo, hi] ([`Pieces::pieces_over`]): the curve over the range lies
    /// in their convex hull.
    ///
    /// # Cost
    /// One conversion per piece, one allocation.
    pub fn influencing(&self, lo: f64, hi: f64) -> Vec<P> {
        self.pieces_over(lo, hi).flat_map(|i| self.bezier(i)).collect()
    }

    /// A bound of the speed of the pieces that meet [lo, hi] in the seminorm `norm` of their coordinates: the largest
    /// [`Segment::derivative_bound`] of their Bézier points, each over the whole piece between its nodes.
    ///
    /// # Cost
    /// One conversion to Bézier points per piece, no allocation.
    pub fn speed_bound(&self, lo: f64, hi: f64, norm: impl Fn(P) -> f64 + Copy) -> f64 {
        let bounds = self.pieces_over(lo, hi).map(|i| self.segment(i).derivative_bound(norm));
        largest_exact(
            bounds,
            0.0,
            "bounds of the pieces, the largest of which bounds all; a tie changes nothing",
        )
    }

    /// The boundaries of the spans in [lo, hi], ascending, with lo and hi: every piece divided into [`PIECE_PARTS`]
    /// equal parts, so that a span is as smooth as a cubic one, as the knot intervals of a NURBS of higher degree are
    /// divided ([`KnotVector::parts_for_degree`]).
    ///
    /// # Preconditions
    /// lo ≤ hi.
    ///
    /// # Cost
    /// O(pieces over the range), one allocation.
    pub fn spans(&self, lo: f64, hi: f64) -> Vec<f64> {
        // Boundaries strictly inside the range: the ends are the range itself, a tie no boundary of its own.
        let inside = |t: f64| {
            compare_exact(t, lo, "a boundary of a span against the range, of the same parameter") == Ordering::Greater
                && compare_exact(t, hi, "a boundary of a span against the range, of the same parameter")
                    == Ordering::Less
        };
        let over = self.pieces_over(lo, hi);
        // lo, hi and the part boundaries of each piece.
        let mut out = Vec::with_capacity((over.end() - over.start() + 1) * (PIECE_PARTS + 1) + 2);
        out.push(lo);
        for i in over {
            out.extend(
                (0..=PIECE_PARTS)
                    .map(|k| self.part_boundary(i, k))
                    .filter(|&t| inside(t)),
            );
        }
        out.dedup();
        out.push(hi);
        out
    }

    /// The span that holds t, as [`Pieces::spans`] divides the curve: in the piece that holds t
    /// ([`Pieces::piece`]), the part whose start lies at or before t; beyond the range the first or the last part.
    pub fn span_at(&self, t: f64) -> (f64, f64) {
        let (_, a, b) = self.span_numbered(t);
        (a, b)
    }

    /// The span of [`Pieces::span_at`] with its number among the [`Pieces::span_count`] spans of the curve, in the
    /// order of t.
    ///
    /// # Cost
    /// A binary search in the breaks.
    pub fn span_numbered(&self, t: f64) -> (usize, f64, f64) {
        let i = self.piece(t);
        let k = (1..PIECE_PARTS)
            .take_while(|&k| {
                compare_exact(
                    self.part_boundary(i, k),
                    t,
                    "a boundary of a span against t: on a boundary the span that begins there",
                ) != Ordering::Greater
            })
            .count();
        (
            i * PIECE_PARTS + k,
            self.part_boundary(i, k),
            self.part_boundary(i, k + 1),
        )
    }

    /// The number of spans of the whole curve, as [`Pieces::spans`] divides it.
    pub fn span_count(&self) -> usize {
        self.pieces.len() * PIECE_PARTS
    }

    /// The start of part k of piece i ([`PIECE_PARTS`] equal parts), k = [`PIECE_PARTS`] the end of the piece: the
    /// breaks themselves at both ends.
    fn part_boundary(&self, i: usize, k: usize) -> f64 {
        let (a, b) = (self.breaks[i], self.breaks[i + 1]);
        match k {
            0 => a,
            k if k == PIECE_PARTS => b,
            k => a + (b - a) * k as f64 / PIECE_PARTS as f64,
        }
    }

    /// The piece of the curve over [a, b] in Bernstein form: piece that holds the middle of [a, b], cut to it by de
    /// Casteljau ([`Segment::subdivided`]); the curve over [a, b] lies in the convex hull of its points if [a, b]
    /// lies in one piece.
    ///
    /// # Preconditions
    /// a ≤ b.
    ///
    /// # Cost
    /// A conversion to Bézier points and two steps of de Casteljau, no allocation.
    pub fn segment_over(&self, a: f64, b: f64) -> Segment<P> {
        self.segment(self.piece((a + b) / 2.0)).subdivided(a, b)
    }
}

impl<P: FitPoint> Pieces<P> {
    /// The quintic spline through the nodes `ts` with the values `values` and the first derivatives `rates` at them,
    /// C3 at every inner node (a quintic spline of defect 2): its second derivatives at the nodes are not given but
    /// follow from the continuity of the third derivative, fixed at an end by `ends` ([`SplineEnds`]). Between two
    /// nodes it is the piece after Hermite from the value and the first two derivatives at both ([`hermite_points`]).
    /// Its error against a smooth curve whose values and derivatives it takes is O(h⁶) inside, as for the Hermite
    /// interpolation with exact second derivatives; next to a free end, where the fourth derivative vanishes, O(h⁴).
    ///
    /// With the third derivative of a piece of length h at its ends (in t),
    /// q‴(start) = (60Δ − 36h·d₀ − 24h·d₁) / h³ + (−9a₀ + 3a₁) / h and q‴(end) = (60Δ − 24h·d₀ − 36h·d₁) / h³ +
    /// (−3a₀ + 9a₁) / h (Δ the difference of the values, d the first and a the second derivatives at its nodes), the
    /// condition at node i between the pieces of lengths h and h′ divided by 3 reads −a_{i−1} / h + 3a_i (1/h + 1/h′)
    /// − a_{i+1} / h′ = (q‴_start(right) − q‴_end(left) without the a) / 3: symmetric and tridiagonal, strictly
    /// diagonally dominant with a positive diagonal and so positive definite. A free end q⁗ = 0 gives at the start
    /// (1.5a₀ − a₁) / h = (15Δ − 8h·d₀ − 7h·d₁) / h³ and at the end (−a₀ + 1.5a₁) / h = −(15Δ − 7h·d₀ − 8h·d₁) / h³,
    /// the same matrix still. A closed spline couples the last node with the first.
    ///
    /// # Parameters
    /// - `ts`: the nodes, ascending strictly, at least two.
    /// - `values`: the value at each node; for a closed spline at each node of the period, without the last.
    /// - `rates`: the first derivative by t at each node, as many as the values.
    /// - `ends`: how the second derivatives at the ends are fixed.
    ///
    /// # Returns
    /// The pieces between the nodes, the second derivatives at them.
    ///
    /// # Preconditions
    /// `ts` ascend strictly; `values` and `rates` have one entry per node (open) or one fewer (closed).
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the decomposition of the system finds no positive pivot, which for strictly
    /// diagonally dominant matrices only happens with nodes so close that the entries overflow.
    ///
    /// # Cost
    /// O(n) for n nodes: the tridiagonal system within its envelope ([`SymmetricEnvelope`]), one decomposition and a
    /// solve per coordinate of P; allocations of the system, the right-hand sides and the pieces.
    pub fn interpolating(
        ts: &[f64],
        values: &[P],
        rates: &[P],
        ends: SplineEnds<P>,
    ) -> Result<(Pieces<P>, Vec<P>), SolveError> {
        let (points, seconds) = Self::interpolating_bezier(ts, values, rates, ends)?;
        Ok((Pieces::from_bezier(ts.to_vec(), &points), seconds))
    }

    /// The Bézier control polygons and node accelerations of [`Self::interpolating`].
    /// Each polygon starts and ends with the supplied values exactly. At
    /// the last end of a periodic spline the value is the first plus the winding.
    ///
    /// # Parameters
    /// - `ts` lists the increasing node parameters, including the end of a period.
    /// - `values` and `rates` provide the positions and first derivatives at the distinct nodes.
    /// - `ends` specifies any end accelerations or the periodic displacement.
    ///
    /// # Returns
    /// One polygon per interval and the acceleration at each distinct node.
    ///
    /// # Preconditions
    /// As for [`Self::interpolating`]. The values and rates of a periodic
    /// spline omit the last node.
    ///
    /// # Errors
    /// [`SolveError::Singular`] for a failed decomposition as in [`Self::interpolating`].
    ///
    /// # Cost
    /// The same linear solve and storage as [`Self::interpolating`], saving
    /// the conversion to power coefficients and the storage for them.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Pieces, SplineEnds};
    /// use pm_numerics::Vec3;
    ///
    /// let values = [Vec3::ZERO, Vec3::X];
    /// let (polygons, accelerations) = Pieces::interpolating_bezier(
    ///     &[0.0, 1.0], &values, &[Vec3::X; 2], SplineEnds::Open([None, None]),
    /// ).expect("two distinct nodes");
    /// // Uniform motion along x interpolates both ends without acceleration.
    /// assert_eq!(polygons[0][0], values[0]);
    /// assert_eq!(polygons[0][5], values[1]);
    /// assert_eq!(accelerations, [Vec3::ZERO; 2]);
    /// ```
    pub fn interpolating_bezier(
        ts: &[f64],
        values: &[P],
        rates: &[P],
        ends: SplineEnds<P>,
    ) -> Result<(Vec<Coefficients<P>>, Vec<P>), SolveError> {
        let mut grid = QuinticGrid::new(ts, ends.layout())?;
        grid.interpolate(values, rates, ends);
        Ok((grid.polygons, grid.seconds))
    }
}

impl<P: Copy> SplineEnds<P> {
    /// The end conditions determining the matrix independently of the data.
    fn layout(self) -> SplineEnds<()> {
        match self {
            Self::Open(pair) => SplineEnds::Open(pair.map(|p| p.map(|_| ()))),
            Self::Periodic(_) => SplineEnds::Periodic(()),
        }
    }

    /// Prescribed end data at a node, if any.
    ///
    /// # Preconditions
    /// The node index i lies between zero and the interval count n.
    pub(crate) fn fixed(self, i: usize, n: usize) -> Option<P> {
        match self {
            Self::Open([first, _]) if i == 0 => first,
            Self::Open([_, last]) if i == n => last,
            Self::Periodic(_) | Self::Open(_) => None,
        }
    }
}

/// One factorization of the acceleration equations on a station grid.
/// The breaks and end conditions determine the matrix. [`Self::new`]
/// allocates all buffers for repeated solves in the same point space.
pub(crate) struct QuinticGrid<'a, P> {
    ts: &'a [f64],
    ends: SplineEnds<()>,
    matrix: pm_numerics::Cholesky,
    rhs: Vec<Vector>,
    coordinates: Vec<f64>,
    seconds: Vec<P>,
    polygons: Vec<Coefficients<P>>,
}

impl<'a, P: FitPoint> QuinticGrid<'a, P> {
    /// Factor the equations for [`Pieces::interpolating_bezier`].
    ///
    /// # Preconditions
    /// The grid spans at least one interval and ascends strictly.
    ///
    /// # Errors
    /// [`SolveError::Singular`] when the system has no positive pivot.
    ///
    /// # Cost
    /// O(n) work and storage for n nodes at fixed coordinate count.
    pub(crate) fn new(ts: &'a [f64], ends: SplineEnds<()>) -> Result<Self, SolveError> {
        assert!(ts.len() >= 2, "an interpolation needs at least one interval");
        let n = ts.len() - 1;
        let closed = matches!(ends, SplineEnds::Periodic(_));
        let nodes = ts.len() - usize::from(closed);
        let mut first: Vec<usize> = (0..nodes).map(|i| i.saturating_sub(1)).collect();
        if closed {
            first[nodes - 1] = 0;
        }
        let mut matrix = SymmetricEnvelope::zeros(first);
        for j in 0..n {
            let h = ts[j + 1] - ts[j];
            let (i0, i1) = (j, (j + 1) % nodes);
            let left = ends.fixed(j, n).is_some();
            let right = ends.fixed(j + 1, n).is_some();
            // The free end has half the diagonal of an interior node.
            // Fixed accelerations have their own unit equations.
            if !left {
                matrix.add(i0, i0, if !closed && j == 0 { 1.5 / h } else { 3.0 / h });
            }
            if !right {
                matrix.add(i1, i1, if !closed && j + 1 == n { 1.5 / h } else { 3.0 / h });
            }
            if !left && !right {
                if i0 == i1 {
                    matrix.add(i0, i0, -2.0 / h);
                } else {
                    matrix.add(i0.max(i1), i0.min(i1), -1.0 / h);
                }
            }
        }
        for i in [0, n] {
            if ends.fixed(i, n).is_some() {
                matrix.add(i, i, 1.0);
            }
        }
        Ok(Self {
            ts,
            ends,
            matrix: matrix.cholesky()?,
            rhs: vec![Vector::zeros(nodes); P::COORDINATES],
            coordinates: vec![0.0; P::COORDINATES],
            seconds: Vec::with_capacity(nodes),
            polygons: Vec::with_capacity(n),
        })
    }

    /// Interpolate new data with the factored grid. The returned polygons
    /// remain valid until the next solve.
    ///
    /// # Preconditions
    /// One value and rate per distinct node. The open ends have fixed
    /// accelerations in exactly the places chosen by [`Self::new`].
    /// The closing value of a periodic grid is implied by its winding.
    ///
    /// # Cost
    /// O(n) for n nodes at fixed coordinate count, no allocation.
    pub(crate) fn interpolate(&mut self, values: &[P], rates: &[P], ends: SplineEnds<P>) -> &[Coefficients<P>] {
        assert_eq!(self.ends, ends.layout(), "the factorization fixes the end conditions");
        let ts = self.ts;
        let n = ts.len() - 1;
        let closed = matches!(ends, SplineEnds::Periodic(_));
        let nodes = ts.len() - usize::from(closed);
        assert!(
            values.len() == nodes && rates.len() == nodes,
            "a spline through {} nodes takes {nodes} values and rates, got {} and {}",
            n + 1,
            values.len(),
            rates.len()
        );
        let at = |i: usize| match ends {
            SplineEnds::Periodic(winding) if i == n => (values[0] + winding, rates[0]),
            _ => (values[i], rates[i]),
        };
        for b in &mut self.rhs {
            b.values_mut().fill(0.0);
        }
        let mut add_rhs = |i: usize, p: P| {
            for (k, b) in self.rhs.iter_mut().enumerate() {
                b[i] += p.coordinate(k);
            }
        };
        for j in 0..n {
            let h = ts[j + 1] - ts[j];
            let ((p0, d0), (p1, d1)) = (at(j), at(j + 1));
            let delta = p1 - p0;
            let (i0, i1) = (j, (j + 1) % nodes);
            let (left, right) = (ends.fixed(j, n), ends.fixed(j + 1, n));
            if left.is_none() {
                let rhs = if !closed && j == 0 {
                    (delta * 15.0 - d0 * (8.0 * h) - d1 * (7.0 * h)) * (1.0 / (h * h * h))
                } else {
                    (delta * 60.0 - d0 * (36.0 * h) - d1 * (24.0 * h)) * (1.0 / (3.0 * h * h * h))
                };
                add_rhs(i0, rhs);
                if let Some(a) = right {
                    add_rhs(i0, a * (1.0 / h));
                }
            }
            if right.is_none() {
                let rhs = if !closed && j + 1 == n {
                    (delta * 15.0 - d0 * (7.0 * h) - d1 * (8.0 * h)) * (-1.0 / (h * h * h))
                } else {
                    (delta * 60.0 - d0 * (24.0 * h) - d1 * (36.0 * h)) * (-1.0 / (3.0 * h * h * h))
                };
                add_rhs(i1, rhs);
                if let Some(a) = left {
                    add_rhs(i1, a * (1.0 / h));
                }
            }
        }
        // Fixed nodes are decoupled and read directly, preserving their bits.
        for b in &mut self.rhs {
            self.matrix.solve_in_place(b.values_mut());
        }
        self.seconds.clear();
        for i in 0..nodes {
            let a = ends.fixed(i, n).unwrap_or_else(|| {
                for (coordinate, b) in self.coordinates.iter_mut().zip(&self.rhs) {
                    *coordinate = b[i];
                }
                P::from_coordinates(&self.coordinates)
            });
            self.seconds.push(a);
        }
        self.polygons.clear();
        for j in 0..n {
            let ((p0, d0), (p1, d1)) = (at(j), at(j + 1));
            self.polygons.push(hermite_points(
                ts[j + 1] - ts[j],
                [p0, d0, self.seconds[j]],
                [p1, d1, self.seconds[(j + 1) % nodes]],
            ));
        }
        &self.polygons
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_numerics::{Vec2, Vec3, binomial, cos, sin, sqrt};

    use super::*;

    /// x to the power k, multiplied out.
    #[test]
    fn the_point_of_a_curve_of_pieces_is_the_value_of_its_derivatives_to_the_bit() {
        // The special case against the general one, on a spline of a helix, on and between its nodes and beyond it.
        let ts: Vec<f64> = (0..=7).map(|i| f64::from(i) * 0.7).collect();
        let (values, rates): (Vec<Vec3>, Vec<Vec3>) = ts.iter().map(|&t| (helix(t)[0], helix(t)[1])).unzip();
        let (curve, _) = Pieces::interpolating(&ts, &values, &rates, SplineEnds::Open([None, None])).expect("a spline");
        for k in -3..=60 {
            let t = f64::from(k) * 0.0875;
            let (point, derived) = (curve.eval(t), curve.derivatives_at(t, 0)[0]);
            assert_eq!(
                [point.x, point.y, point.z].map(f64::to_bits),
                [derived.x, derived.y, derived.z].map(f64::to_bits),
                "at {t}"
            );
        }
    }

    #[test]
    fn the_squared_norm_of_a_piece_is_that_of_its_values() {
        // The special case against the general one: the Bernstein form of the square against the square of the value.
        let points = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 2.0, 0.5),
            Vec3::new(2.0, -1.0, 1.0),
            Vec3::new(3.0, 0.5, -1.0),
            Vec3::new(4.0, 1.0, 0.0),
            Vec3::new(5.0, 0.0, 2.0),
        ];
        let c = squared_norm_coefficients(&points);
        let flat = squared_norm_coefficients(&points.map(|p| p.xy()));
        for i in 0..=20 {
            let t = f64::from(i) / 20.0;
            let (p, _) = pm_numerics::bernstein_value_and_slope(&points, t);
            let (value, _) = pm_numerics::bernstein_value_and_slope(&c, t);
            let (across, _) = pm_numerics::bernstein_value_and_slope(&flat, t);
            assert!((value - p.dot(p)).abs() < 1e-12, "{t}");
            assert!((across - p.xy().dot(p.xy())).abs() < 1e-12, "{t}");
        }
    }

    fn power(x: f64, k: usize) -> f64 {
        (0..k).fold(1.0, |p, _| p * x)
    }

    /// A helix of radius 5 and pitch 3 and its derivatives up to the third.
    fn helix(t: f64) -> [Vec3; 4] {
        let (c, s) = (cos(t), sin(t));
        [
            Vec3::new(5.0 * c, 5.0 * s, 3.0 * t / TAU),
            Vec3::new(-5.0 * s, 5.0 * c, 3.0 / TAU),
            Vec3::new(-5.0 * c, -5.0 * s, 0.0),
            Vec3::new(5.0 * s, -5.0 * c, 0.0),
        ]
    }

    fn nodes(n: usize, t1: f64) -> Vec<f64> {
        (0..=n).map(|i| t1 * i as f64 / n as f64).collect()
    }

    #[test]
    fn a_hermite_piece_takes_the_values_and_derivatives_at_both_ends() {
        let (t0, t1) = (0.4, 1.3);
        let (a, b) = (helix(t0), helix(t1));
        let pieces = Pieces::from_bezier(
            vec![t0, t1],
            &[hermite_points(t1 - t0, [a[0], a[1], a[2]], [b[0], b[1], b[2]])],
        );
        for (t, want) in [(t0, a), (t1, b)] {
            let d = pieces.derivatives_at(t, 2);
            for k in 0..3 {
                assert!(d[k].dist(want[k]) < 1e-12, "derivative {k} at {t}");
            }
        }
        // A quintic is reproduced exactly: its own Hermite data give it back.
        let q = |t: f64| [power(t, 5) - t, 5.0 * power(t, 4) - 1.0, 20.0 * power(t, 3)];
        let v = |x: f64| Vec2::new(x, 2.0 * x);
        let quintic = Pieces::from_bezier(vec![-1.0, 2.0], &[hermite_points(3.0, q(-1.0).map(v), q(2.0).map(v))]);
        for t in [-0.7, 0.0, 0.3, 1.9] {
            assert!((quintic.eval(t) - v(q(t)[0])).length() < 1e-12, "at {t}");
        }
    }

    #[test]
    fn the_derivatives_up_to_an_order_are_those_in_s_over_the_length() {
        // A piece of length 3 in t: the k-th derivative by t is that by s divided k times by 3, none above the order.
        let points = [0.0, 0.1, 0.3, 0.6, 1.0, 1.5].map(|x| Vec2::new(x, x * x / 3.0));
        let pieces = Pieces::from_bezier(vec![1.0, 4.0], &[points]);
        let (s, t) = (0.25, 1.75);
        let in_s = polynomial(&pieces.coefficients()[0], s, 3);
        for order in 0..=3 {
            let derived = pieces.derivatives_at(t, order);
            for k in 0..=3 {
                let want = if k <= order {
                    (0..k).fold(in_s[k], |d, _| d * (1.0 / 3.0))
                } else {
                    Vec2::ZERO
                };
                assert!((derived[k] - want).length() < 1e-14, "derivative {k} up to {order}");
            }
        }
    }

    #[test]
    fn pieces_from_their_coefficients_are_the_same_pieces_and_values() {
        // Two pieces of a 2D curve: through the power basis as held the same pieces, the coefficients taken as they
        // are without a conversion, where the Bézier points would round; the same values within the accuracy of a
        // measurement.
        let points = [
            [0.0, 0.1, 0.3, 0.6, 1.0, 1.5].map(|x| Vec2::new(x, x * x / 3.0)),
            [1.5, 2.1, 2.8, 3.6, 4.5, 5.5].map(|x| Vec2::new(x, 1.0 / (1.0 + x))),
        ];
        let original = Pieces::from_bezier(vec![0.0, 0.7, 2.0], &points);
        let again = Pieces::from_power(original.breaks().to_vec(), original.coefficients().to_vec());
        assert_eq!(again, original);
        for t in [0.0, 0.35, 0.7, 1.3, 2.0] {
            let (a, b) = (again.derivatives_at(t, 3), original.derivatives_at(t, 3));
            for k in 0..=3 {
                assert!(
                    crate::test_support::same_vector2(a[k], b[k]),
                    "derivative {k} at {t}: {:?} against {:?}",
                    a[k],
                    b[k]
                );
            }
        }
    }

    #[test]
    #[should_panic(expected = "the pieces of a curve run between at least two breaks of ascending t")]
    fn coefficients_without_a_piece_per_interval_are_a_violated_precondition() {
        let _ = Pieces::<Vec2>::from_power(vec![0.0, 1.0, 2.0], vec![[Vec2::ZERO; PIECE_POINTS]]);
    }

    #[test]
    fn the_bezier_and_the_power_form_convert_into_each_other() {
        let points: Coefficients<Vec2> = std::array::from_fn(|i| Vec2::new(i as f64, (i * i) as f64 - 1.5));
        let back = bezier_form(&power_form(&points));
        for (p, q) in points.iter().zip(&back) {
            assert!((*p - *q).length() < 1e-12);
        }
        // The value of the power form at s is the de Casteljau value of the points there.
        let segment = Segment::polynomial(0.0, 1.0, &points);
        let at = |s: f64| segment.subdivided(0.0, s).hull().last().expect("points");
        for s in [0.25, 0.5, 0.9] {
            assert!((polynomial(&power_form(&points), s, 0)[0] - at(s)).length() < 1e-12);
        }
    }

    #[test]
    fn the_ranges_of_the_bezier_points_hold_those_of_the_exact_coefficients() {
        // The general case of the counted bound: the conversion of the coefficients as they stand on ranges rounded
        // outward. A piece a thousand millimetres from the origin that turns within its interval, so that its
        // coefficients cancel, and one of ordinary size with coefficients that are no binary fractions.
        let far: Coefficients<Vec3> = std::array::from_fn(|i| {
            let s = i as f64 / PIECE_DEGREE as f64;
            Vec3::new(
                1000.0 + 0.3 * s,
                1000.0 - 7.1 * s * (1.0 - s),
                -1000.0 + 0.1 / (1.0 + s),
            )
        });
        let plain: Coefficients<Vec3> = std::array::from_fn(|i| Vec3::new(0.1 * i as f64, 1.0 / 3.0, -sqrt(i as f64)));
        for points in [far, plain] {
            let pieces = Pieces::from_bezier(vec![2.0, 2.5], &[points]);
            let ranges = pieces.bezier_ranges::<3>(0);
            let power = pieces.pieces[0].map(Vec3::coordinates);
            let bezier = pieces.bezier(0);
            for (k, held) in ranges.iter().enumerate() {
                for (d, range) in held.iter().enumerate() {
                    let exact = (0..=k).fold(Range::point(0.0), |sum, j| {
                        let weight = Range::point(binomial(k, j)).over(Range::point(binomial(PIECE_DEGREE, j)));
                        sum.plus(Range::point(power[j][d]).times(weight))
                    });
                    assert!(
                        range.lo() <= exact.lo() && exact.hi() <= range.hi(),
                        "{exact:?} beyond {range:?} at point {k}, coordinate {d}"
                    );
                    // About the Bézier point as computed, within a few units of the last place of the coefficients.
                    let middle = bezier[k].coordinates()[d];
                    assert!(range.lo() <= middle && middle <= range.hi());
                    assert!(range.hi() - range.lo() <= 1e-10, "{range:?}");
                }
            }
        }
    }

    #[test]
    fn the_piece_of_a_node_is_the_one_before_it_and_the_pieces_over_a_range_from_node_to_node() {
        let t = nodes(4, 4.0);
        let points: Vec<Coefficients<Vec2>> = (0..4).map(|i| [Vec2::new(i as f64, 0.0); PIECE_POINTS]).collect();
        let p = Pieces::from_bezier(t, &points);
        assert_eq!((p.piece(1.0), p.piece(1.5), p.piece(-3.0), p.piece(9.0)), (0, 1, 0, 3));
        assert_eq!(p.pieces_over(1.0, 3.0), 1..=2);
        assert_eq!(p.pieces_over(1.0, 1.0), 0..=0);
        assert_eq!(p.range(), (0.0, 4.0));
    }

    #[test]
    fn the_spans_halve_every_piece_and_hold_their_span() {
        let t = vec![0.0, 1.0, 3.0];
        let points: Vec<Coefficients<Vec2>> = vec![[Vec2::ZERO; PIECE_POINTS]; 2];
        let p = Pieces::from_bezier(t, &points);
        assert_eq!(PIECE_PARTS, 2);
        assert_eq!(p.spans(0.0, 3.0), vec![0.0, 0.5, 1.0, 2.0, 3.0]);
        assert_eq!(p.spans(0.7, 2.0), vec![0.7, 1.0, 2.0]);
        assert_eq!(p.spans(1.2, 1.4), vec![1.2, 1.4]);
        assert_eq!(p.span_at(0.5), (0.5, 1.0));
        assert_eq!(p.span_at(0.2), (0.0, 0.5));
        assert_eq!(p.span_at(2.5), (2.0, 3.0));
        assert_eq!(p.span_at(1.0), (0.5, 1.0), "on a node the span of the piece before it");
        assert_eq!(p.span_count(), 4);
        assert_eq!(p.span_numbered(0.2), (0, 0.0, 0.5));
        assert_eq!(p.span_numbered(1.0), (1, 0.5, 1.0));
        assert_eq!(p.span_numbered(1.5), (2, 1.0, 2.0));
        assert_eq!(p.span_numbered(2.5), (3, 2.0, 3.0));
    }

    #[test]
    fn the_speed_bound_and_the_cut_segment_hold_the_curve() {
        let (t0, t1) = (0.0, 2.0);
        let (a, b) = (helix(t0), helix(t1));
        let p = Pieces::from_bezier(
            vec![t0, t1],
            &[hermite_points(t1 - t0, [a[0], a[1], a[2]], [b[0], b[1], b[2]])],
        );
        let bound = p.speed_bound(t0, t1, Vec3::length);
        let cut = p.segment_over(0.5, 1.0);
        let hull: Vec<Vec3> = cut.hull().collect();
        for k in 0..=40 {
            let t = t1 * k as f64 / 40.0;
            assert!(p.derivatives_at(t, 1)[1].length() <= bound, "at {t}");
            let s = 0.5 + 0.5 * k as f64 / 40.0;
            let q = p.eval(s);
            let near = hull.iter().map(|h| h.dist(q)).fold(f64::INFINITY, f64::min);
            assert!(near < 1.0, "near the hull of the cut piece at {s}");
        }
        assert!(cut.hull().next().expect("points").dist(p.eval(0.5)) < 1e-12);
        assert_eq!(p.influencing(t0, t1).len(), PIECE_POINTS);
    }

    /// The largest distance of `p` from the helix over its range, sampled.
    fn helix_error(p: &Pieces<Vec3>) -> f64 {
        let (lo, hi) = p.range();
        (0..=400)
            .map(|k| {
                let t = lo + (hi - lo) * k as f64 / 400.0;
                p.eval(t).dist(helix(t)[0])
            })
            .fold(0.0, f64::max)
    }

    fn interpolated(n: usize, t1: f64, ends: SplineEnds<Vec3>) -> (Pieces<Vec3>, Vec<Vec3>) {
        let t = nodes(n, t1);
        let count = if matches!(ends, SplineEnds::Periodic(_)) {
            n
        } else {
            n + 1
        };
        let values: Vec<Vec3> = t[..count].iter().map(|&t| helix(t)[0]).collect();
        let rates: Vec<Vec3> = t[..count].iter().map(|&t| helix(t)[1]).collect();
        Pieces::interpolating(&t, &values, &rates, ends).expect("a regular system")
    }

    #[test]
    fn the_bezier_spline_has_the_exact_shared_values_and_the_same_accelerations() {
        let t = nodes(6, TAU);
        for ends in [
            SplineEnds::Open([None, None]),
            SplineEnds::Periodic(helix(TAU)[0] - helix(0.0)[0]),
        ] {
            let count = t.len() - usize::from(matches!(ends, SplineEnds::Periodic(_)));
            let values: Vec<_> = t[..count].iter().map(|&u| helix(u)[0]).collect();
            let rates: Vec<_> = t[..count].iter().map(|&u| helix(u)[1]).collect();
            let (polygons, accelerations) = Pieces::interpolating_bezier(&t, &values, &rates, ends).unwrap();
            let (pieces, expected) = Pieces::interpolating(&t, &values, &rates, ends).unwrap();
            assert_eq!(accelerations, expected);
            assert_eq!(pieces, Pieces::from_bezier(t.clone(), &polygons));
            for (i, polygon) in polygons.iter().enumerate() {
                let end = match ends {
                    SplineEnds::Periodic(winding) if i + 1 == count => values[0] + winding,
                    _ => values[i + 1],
                };
                assert_eq!(polygon[0], values[i]);
                assert_eq!(polygon[PIECE_DEGREE], end);
            }
        }
    }

    #[test]
    fn an_interpolating_spline_is_c3_and_takes_its_values_and_rates() {
        let (p, seconds) = interpolated(6, 4.0, SplineEnds::Open([None, None]));
        for (i, &t) in p.breaks().iter().enumerate() {
            let h = helix(t);
            let before = p.derivatives_at(t, 3);
            assert!(before[0].dist(h[0]) < 1e-12 && before[1].dist(h[1]) < 1e-11, "at {t}");
            assert!(before[2].dist(seconds[i]) < 1e-9, "the second derivative at {t}");
            if i > 0 && i + 1 < p.breaks().len() {
                // The piece after the node against the piece before it (the evaluation takes the one before).
                let next = &p.pieces[i];
                let l = p.breaks[i + 1] - t;
                let after = polynomial(next, 0.0, 3);
                for k in 1..=3 {
                    let scale = 1.0 / power(l, k);
                    assert!(
                        (after[k] * scale).dist(before[k]) < 1e-8 * (1.0 + before[k].length()),
                        "derivative {k} at {t}"
                    );
                }
            }
        }
        // A free end has no fourth derivative.
        let (t0, t1) = (p.breaks()[0], p.breaks()[1]);
        let fourth = |s: f64| {
            let c = &p.pieces[0];
            (c[4] * 24.0 + c[5] * (120.0 * s)) * (1.0 / power(t1 - t0, 4))
        };
        assert!(fourth(0.0).length() < 1e-9);
    }

    #[test]
    fn the_error_of_an_interpolating_spline_falls_with_the_sixth_power_inside() {
        // Doubling the nodes divides the error inside by about 2⁶; with the ends joined to the exact second
        // derivatives nothing of the free ends enters.
        let join = |t: f64| Some(helix(t)[2]);
        let joined = |n: usize| interpolated(n, 4.0, SplineEnds::Open([join(0.0), join(4.0)])).0;
        let (coarse, fine) = (helix_error(&joined(4)), helix_error(&joined(8)));
        assert!(coarse / fine > 40.0, "{coarse} against {fine}");
        // With the second derivatives fixed at both ends, the spline is the Hermite interpolation where its second
        // derivatives meet the exact ones: the general case, against which it is close.
        let (_, seconds) = interpolated(8, 4.0, SplineEnds::Open([join(0.0), join(4.0)]));
        for (i, &t) in nodes(8, 4.0).iter().enumerate() {
            assert!(seconds[i].dist(helix(t)[2]) < 1e-3, "at {t}");
        }
        // Free ends cost accuracy next to them, where the error falls with the fourth power: 2⁴ per doubling.
        let free = |n: usize| helix_error(&interpolated(n, 4.0, SplineEnds::Open([None, None])).0);
        let (coarse, fine) = (free(8), free(16));
        assert!(coarse / fine > 12.0, "{coarse} against {fine}");
    }

    #[test]
    fn a_fixed_second_derivative_at_an_end_is_met() {
        let a = Vec3::new(1.0, -2.0, 0.5);
        for ends in [[Some(a), None], [None, Some(a)], [Some(a), Some(a)]] {
            let (p, seconds) = interpolated(3, 2.0, SplineEnds::Open(ends));
            if ends[0].is_some() {
                assert_eq!(seconds[0], a);
                assert!(p.derivatives_at(0.0, 2)[2].dist(a) < 1e-10);
            }
            if ends[1].is_some() {
                assert_eq!(seconds[3], a);
                assert!(p.derivatives_at(2.0, 2)[2].dist(a) < 1e-10);
            }
        }
    }

    #[test]
    fn a_closed_spline_repeats_with_its_winding() {
        // The helix over one turn winds by its pitch: the end is the start moved by it, C3 there as well.
        let winding = Vec3::new(0.0, 0.0, 3.0);
        for n in [1, 2, 3, 8] {
            let (p, _) = interpolated(n, TAU, SplineEnds::Periodic(winding));
            let (start, end) = (p.derivatives_at(0.0, 3), p.derivatives_at(TAU, 3));
            assert!((end[0] - start[0]).dist(winding) < 1e-12, "{n} nodes");
            let l = p.breaks[1] - p.breaks[0];
            let first = polynomial(&p.pieces[0], 0.0, 3);
            for (k, at_end) in end.iter().enumerate().skip(1) {
                let first = first[k] * (1.0 / power(l, k));
                assert!(
                    first.dist(*at_end) < 1e-8 * (1.0 + at_end.length()),
                    "{n} nodes, derivative {k}"
                );
            }
        }
        let (p, _) = interpolated(8, TAU, SplineEnds::Periodic(winding));
        assert!(helix_error(&p) < 1e-4, "{}", helix_error(&p));
    }
}
