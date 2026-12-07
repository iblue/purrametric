//! The chain fitted to a Curve: the one function every tool that takes Curves uses ([`fit_chain`]), and the solve of
//! the cage points along a line of a grid that it rests on ([`Strand`], [`Fitter`]).
//!
//! **The boundary and crease curve of a surface.** A chain of cage vertices along a boundary or a crease is the control
//! polygon of a uniform cubic B-spline, the boundary or crease curve of the surface. The surface passes through the
//! limit point of a vertex, the point of the spline at its knot, (P₍ᵢ₋₁₎ + 4 Pᵢ + P₍ᵢ₊₁₎) / 6, and at an end of a boundary
//! the phantom point 2 P₀ − P₁ makes the limit point the end vertex itself.
//!
//! **Fitting.** Given the points Sᵢ the curve is to pass through (its samples), the cage points are the solution of the
//! tridiagonal system (P₍ᵢ₋₁₎ + 4 Pᵢ + P₍ᵢ₊₁₎) / 6 = Sᵢ: cyclic for a closed chain, and for an open one with the end points
//! equal to the end samples. Its matrix is symmetric, strictly diagonally dominant and so positive definite; one Cholesky
//! decomposition within its envelope serves every coordinate and every line of a grid with the same structure.
//!
//! **Kinks.** A chain with a kink is fitted piece by piece between its kinks: at a kink the chain has a cage vertex whose
//! limit point is the vertex itself, so the system of each piece has the samples at its ends as fixed end points, and the
//! pieces do not influence each other. The edges that cross the chain at a kink are creased by the tool, so that the
//! surface has a sharp edge along them.
//!
//! **Samples.** The samples lie at equal fractions of the arc length between the kinks ([`CurveEval::length`] and
//! [`pm_geometry::Curve::at_length_share`] of the pieces), in as many faces as the count says; the count of a chain is divided among
//! its pieces between kinks by their lengths ([`apportion`]).

use std::cmp::Ordering;
use std::ops::Range;

use pm_geometric_algorithms::PreparedCurve;
use pm_geometry::{ChainPiece, CurveChain, CurveEval, JointKind};
use pm_numerics::{
    Cholesky, Comparison, LINEAR_RESOLUTION, SymmetricEnvelope, Vec3, clamp_exact, classify, compare_exact,
    compare_with_tolerance,
};

use crate::error::{CageError, Parameter};
use crate::ops::round::FACES_AROUND_MIN;
use crate::ops::{FACES_PER_DIRECTION_MAX, count};

/// The fewest points of an open strand: its two ends, one face between them.
const OPEN_POINTS_MIN: usize = 2;

/// The weight of a neighbour in the limit point of a vertex on a crease or boundary: the uniform cubic B-spline has the
/// weights (1, 4, 1) / 6 at its knots.
const NEIGHBOUR_WEIGHT: f64 = 1.0;

/// The weight of the vertex itself in the limit point of a vertex on a crease or boundary.
const CENTRE_WEIGHT: f64 = 4.0;

/// The sum of the weights (1, 4, 1) of the limit point of a vertex on a crease or boundary: what the limit point is
/// divided by.
const WEIGHT_SUM: f64 = 6.0;

/// How the points along one direction of a chain or of a grid hang together: how many there are, whether the line closes
/// on itself, and at which of them it has a kink.
///
/// An open strand of `len` points has `len − 1` faces; a closed one has `len`. Its **runs** are the pieces between its
/// kinks and its ends: each is fitted on its own, with the points at its ends fixed. A closed strand without a kink is
/// one cyclic run.
///
/// Invariant: `len` ≥ 2 for an open strand and ≥ [`FACES_AROUND_MIN`] for a closed one; `kinks` are distinct, ascending,
/// below `len`, and for an open strand neither 0 nor `len − 1` (its ends are fixed anyway). Established by
/// [`Strand::new`].
///
/// # Cost
/// A list of the kinks.
///
/// # Examples
/// ```
/// use pm_subd::Strand;
///
/// // Seven points of an open line with a kink at the fourth: two runs of three faces each.
/// let strand = Strand::new(7, false, vec![3]);
/// assert_eq!(strand.faces(), 6);
/// assert_eq!(strand.runs(), vec![(0, 3), (3, 3)]);
/// ```
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Strand {
    len: usize,
    closed: bool,
    kinks: Vec<usize>,
}

impl Strand {
    /// The strand of `len` points, closed or open, with kinks at the given points.
    ///
    /// # Parameters
    /// - `len`: the number of points: for an open line the number of faces plus 1, for a closed one the number of faces.
    /// - `closed`: whether the last point is joined to the first.
    /// - `kinks`: the points at which the line has a kink; the ends of an open line need not be listed.
    ///
    /// # Preconditions
    /// `len` as in the invariant; the kinks below `len`. Repeats and the ends of an open strand are dropped.
    pub fn new(len: usize, closed: bool, mut kinks: Vec<usize>) -> Strand {
        assert!(
            len >= if closed {
                FACES_AROUND_MIN as usize
            } else {
                OPEN_POINTS_MIN
            },
            "a strand has points enough for its faces, got {len} points, closed: {closed}"
        );
        assert!(
            kinks.iter().all(|&k| k < len),
            "a kink is one of the points of its strand"
        );
        kinks.sort_unstable();
        kinks.dedup();
        if !closed {
            kinks.retain(|&k| k != 0 && k != len - 1);
        }
        Strand { len, closed, kinks }
    }

    /// The number of points.
    pub fn len(&self) -> usize {
        self.len
    }

    /// True if the strand has no point; never, by its invariant.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// True if the last point is joined to the first.
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// The points at which the line has a kink, ascending; for an open strand the inner ones only.
    pub fn kinks(&self) -> &[usize] {
        &self.kinks
    }

    /// The number of faces along the strand: one fewer than its points if it is open, as many as its points if closed.
    pub fn faces(&self) -> usize {
        if self.closed { self.len } else { self.len - 1 }
    }

    /// The runs of the strand as (first point, number of faces): the pieces between its kinks and its ends, in order. A
    /// run of a closed strand may continue past the last point to the first (`first + faces` ≥ `len`: the point
    /// `(first + i) % len`). A closed strand without a kink is one run of all its faces from the point 0 that is cyclic
    /// ([`Strand::is_cyclic`]).
    ///
    /// # Examples
    /// ```
    /// use pm_subd::Strand;
    ///
    /// // A closed line of eight points with kinks at 2 and 6: the second run wraps past the last point to the first.
    /// let strand = Strand::new(8, true, vec![2, 6]);
    /// assert_eq!(strand.runs(), vec![(2, 4), (6, 4)]);
    /// ```
    pub fn runs(&self) -> Vec<(usize, usize)> {
        if self.is_cyclic() {
            return vec![(0, self.len)];
        }
        let mut starts = Vec::with_capacity(self.kinks.len() + 2);
        if !self.closed {
            starts.push(0);
        }
        starts.extend_from_slice(&self.kinks);
        let mut runs: Vec<(usize, usize)> = starts.windows(2).map(|pair| (pair[0], pair[1] - pair[0])).collect();
        let last = *starts.last().expect("a strand with a run has a start");
        if self.closed {
            // The last run goes on to the first kink after the wrap.
            runs.push((last, self.len - last + starts[0]));
        } else {
            runs.push((last, self.len - 1 - last));
        }
        runs
    }

    /// True for a closed strand without a kink: its one run has no end points and is solved as a cycle.
    pub fn is_cyclic(&self) -> bool {
        self.closed && self.kinks.is_empty()
    }

    /// The decomposition that fits cage points along this strand ([`Fitter::fit`]), for as many lines as there are.
    ///
    /// # Cost
    /// O(points) for the decompositions of the runs, one allocation per run.
    pub fn fitter(&self) -> Fitter {
        let runs = self
            .runs()
            .into_iter()
            .map(|(start, faces)| {
                let unknowns = if self.is_cyclic() { faces } else { faces - 1 };
                FitRun {
                    start,
                    faces,
                    factor: (unknowns > 0).then(|| spline_system(unknowns, self.is_cyclic())),
                }
            })
            .collect();
        Fitter {
            len: self.len,
            cyclic: self.is_cyclic(),
            runs,
        }
    }
}

/// The decomposition of the tridiagonal system (1, 4, 1) of `unknowns` cage points, cyclic or with the neighbours of the
/// first and last moved to the right side.
fn spline_system(unknowns: usize, cyclic: bool) -> Cholesky {
    let mut first: Vec<usize> = (0..unknowns).map(|k| k.saturating_sub(1)).collect();
    if cyclic {
        first[unknowns - 1] = 0;
    }
    let mut matrix = SymmetricEnvelope::zeros(first);
    for k in 0..unknowns {
        matrix.add(k, k, CENTRE_WEIGHT);
        if k > 0 {
            matrix.add(k, k - 1, NEIGHBOUR_WEIGHT);
        }
    }
    if cyclic {
        matrix.add(unknowns - 1, 0, NEIGHBOUR_WEIGHT);
    }
    matrix
        .cholesky()
        .expect("the matrix (1, 4, 1) is strictly diagonally dominant, so positive definite")
}

/// One run of a [`Fitter`].
#[derive(Clone, Debug)]
struct FitRun {
    start: usize,
    faces: usize,
    factor: Option<Cholesky>,
}

/// The decompositions that fit cage points along a [`Strand`]: the same for every line of a grid that has the strand's
/// structure.
///
/// Invariant: its runs are those of the strand it was made from. Established by [`Strand::fitter`].
///
/// # Cost
/// Per run the envelope of its decomposition, 16 bytes per point.
#[derive(Clone, Debug)]
pub struct Fitter {
    len: usize,
    cyclic: bool,
    runs: Vec<FitRun>,
}

impl Fitter {
    /// The cage points whose limit points along the strand are `samples`: the solution of the tridiagonal system
    /// (P₍ᵢ₋₁₎ + 4 Pᵢ + P₍ᵢ₊₁₎) / 6 = Sᵢ in every run, with the end points of a run equal to its end samples.
    ///
    /// # Parameters
    /// - `samples`: the points the limit curve is to pass through, one per point of the strand.
    ///
    /// # Returns
    /// The cage points, one per point of the strand. A kink and an end of an open strand are their own samples.
    ///
    /// # Preconditions
    /// `samples` has as many entries as the strand has points.
    ///
    /// # Cost
    /// O(points): a forward and a back substitution per coordinate and run.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::Strand;
    ///
    /// // Samples of a straight line at equal steps are their own cage points: the spline reproduces a line.
    /// let samples: Vec<Vec3> = (0..5).map(|i| Vec3::new(i as f64, 0.0, 0.0)).collect();
    /// let points = Strand::new(5, false, vec![]).fitter().fit(&samples);
    /// assert!(points.iter().zip(&samples).all(|(p, s)| p.dist(*s) < 1e-12));
    /// ```
    pub fn fit(&self, samples: &[Vec3]) -> Vec<Vec3> {
        assert_eq!(samples.len(), self.len, "one sample per point of the strand");
        let mut points = samples.to_vec();
        for run in &self.runs {
            let Some(factor) = &run.factor else { continue };
            let at = |i: usize| (run.start + i) % self.len;
            let unknowns = if self.cyclic { run.faces } else { run.faces - 1 };
            let first = usize::from(!self.cyclic);
            let mut solved = vec![Vec3::ZERO; unknowns];
            for axis in 0..3 {
                let mut rhs: Vec<f64> = (0..unknowns)
                    .map(|k| WEIGHT_SUM * samples[at(first + k)].component(axis))
                    .collect();
                if !self.cyclic {
                    rhs[0] -= NEIGHBOUR_WEIGHT * samples[at(0)].component(axis);
                    rhs[unknowns - 1] -= NEIGHBOUR_WEIGHT * samples[at(run.faces)].component(axis);
                }
                factor.solve_in_place(&mut rhs);
                for (k, &value) in rhs.iter().enumerate() {
                    match axis {
                        0 => solved[k].x = value,
                        1 => solved[k].y = value,
                        _ => solved[k].z = value,
                    }
                }
            }
            for (k, &point) in solved.iter().enumerate() {
                points[at(first + k)] = point;
            }
        }
        points
    }
}

/// How many of `total` faces each piece of lengths `lengths` gets: in proportion to the lengths, at least one each.
///
/// The ideal share of a piece is `total` · its length / the sum of the lengths. A piece whose share is below 1 gets one
/// face, and the others share the remaining faces by their lengths in the same way, until every piece left has a share of
/// at least 1; those get the whole part of their share, and the faces left over go to the pieces with the largest
/// fractional parts (a tie goes to the earlier piece).
///
/// # Parameters
/// - `total`: the number of faces to divide.
/// - `lengths`: the lengths of the pieces, each above 0.
///
/// # Returns
/// One count per piece, each at least 1, adding up to `total`.
///
/// # Preconditions
/// `total` is at least the number of pieces; every length is finite and above 0.
///
/// # Cost
/// O(pieces²) at most, O(pieces log pieces) when no piece is short.
///
/// # Examples
/// ```
/// use pm_subd::apportion;
///
/// // Lengths 1, 3 and 6 over 10 faces: exactly in proportion.
/// assert_eq!(apportion(10, &[1.0, 3.0, 6.0]), vec![1, 3, 6]);
/// // A short piece keeps its one face and the others share the rest: 1 : 9 over the 9 faces left.
/// assert_eq!(apportion(10, &[0.1, 9.9]), vec![1, 9]);
/// ```
pub fn apportion(total: usize, lengths: &[f64]) -> Vec<usize> {
    assert!(
        total >= lengths.len() && !lengths.is_empty(),
        "every piece gets a face: {total} faces for {} pieces",
        lengths.len()
    );
    let mut counts = vec![0_usize; lengths.len()];
    let mut pool: Vec<usize> = (0..lengths.len()).collect();
    let mut left = total;
    loop {
        let sum: f64 = pool.iter().map(|&k| lengths[k]).sum();
        let ideal = |k: usize| left as f64 * lengths[k] / sum;
        let short: Vec<usize> = pool
            .iter()
            .copied()
            .filter(|&k| {
                compare_exact(
                    ideal(k),
                    1.0,
                    "an ideal share against one face: below it the piece gets one",
                ) == Ordering::Less
            })
            .collect();
        if short.is_empty() {
            break;
        }
        for &k in &short {
            counts[k] = 1;
        }
        left -= short.len();
        pool.retain(|k| !short.contains(k));
        if pool.is_empty() {
            return counts;
        }
    }
    let sum: f64 = pool.iter().map(|&k| lengths[k]).sum();
    let ideal: Vec<f64> = pool.iter().map(|&k| left as f64 * lengths[k] / sum).collect();
    for (&k, &q) in pool.iter().zip(&ideal) {
        counts[k] = whole_part(q);
    }
    let given: usize = pool.iter().map(|&k| counts[k]).sum();
    let mut order: Vec<usize> = (0..pool.len()).collect();
    order.sort_by(|&a, &b| {
        let remainder = |i: usize| ideal[i] - whole_part(ideal[i]) as f64;
        compare_exact(
            remainder(b),
            remainder(a),
            "remainders of the ideal shares are ordered only to hand out the leftover faces; a tie keeps the order of the pieces",
        )
    });
    for &i in order.iter().take(left - given) {
        counts[pool[i]] += 1;
    }
    counts
}

/// The integer part of a non-negative number: the number of whole faces of a share.
fn whole_part(share: f64) -> usize {
    // A share is at most the number of faces, which the limit of faces per direction bounds; the cast drops the fraction.
    share.floor() as usize
}

/// A point of a fitted chain: where it lies on the chain and how far along it.
///
/// Invariant: `piece` is a piece of the chain of the [`FittedChain`] that holds the sample, `parameter` lies in the
/// range of its curve, `point` is the curve at it, `share` lies in [0, 1].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// The point of the curve, the place the limit curve passes through.
    pub point: Vec3,
    /// The piece of the chain the point lies on; at the joint of two pieces the one before it.
    pub piece: usize,
    /// The parameter of the curve of that piece at the point.
    pub parameter: f64,
    /// The share of the arc length of the whole chain from its start to the point.
    pub share: f64,
}

/// The cage points of a chain of curves and the samples of the curves they stand for.
///
/// `samples[i]` is the place the limit curve of the surface passes through at the vertex i of the chain, `points[i]` the
/// cage point that puts it there, and `strand` says how the points hang together (closed or open, kinks).
///
/// Invariant: `samples` and `points` have `strand.len()` entries; `run_faces` adds up to the faces of the strand; `points` is the fit of `samples` along `strand`
/// ([`Fitter::fit`]); `chain` is the chain of curves the samples lie on, which is the chain given, or for a closed chain
/// with kinks that chain begun at its first kink. Established by [`fit_chain`].
///
/// # Cost
/// 56 bytes per vertex.
#[derive(Clone, Debug, PartialEq)]
pub struct FittedChain {
    /// The chain the samples lie on: the given one, begun at its first kink if it is closed and has kinks.
    pub chain: CurveChain,
    /// The samples on the curves, one per vertex.
    pub samples: Vec<Sample>,
    /// The cage points whose limit points are the samples.
    pub points: Vec<Vec3>,
    /// The structure of the vertices: closed or open, and the kinks.
    pub strand: Strand,
    /// The number of faces of each run of the chain between its kinks, in the order of the runs: what [`fit_chain_as`]
    /// takes to fit another chain with the same division.
    pub run_faces: Vec<usize>,
}

/// The pieces of a chain between its kinks.
///
/// A joint is a kink where the pieces do not join tangentially by the rule of the tangent chains of the kernel
/// ([`CurveChain::joint`]) with the linear resolution as the tolerance: a corner, or a reversal.
///
/// # Returns
/// The chain itself, begun at its first kink if it is closed and has kinks; the range of pieces of each run; and whether
/// the chain is cyclic (closed without a kink), whose one run has no end points.
fn runs_of(chain: &CurveChain) -> (CurveChain, Vec<Range<usize>>, bool) {
    let n = chain.pieces().len();
    let first = if chain.is_closed() && n > 1 { 0 } else { 1 };
    let kinks: Vec<usize> = (first..n)
        .filter(|&j| chain.joint(j, LINEAR_RESOLUTION) != JointKind::Tangent)
        .collect();
    if chain.is_closed() && kinks.is_empty() {
        return (chain.clone(), std::iter::once(0..n).collect(), true);
    }
    if chain.is_closed() {
        let turned = chain.starting_at(kinks[0]);
        let starts: Vec<usize> = kinks.iter().map(|&j| (j + n - kinks[0]) % n).collect();
        let ends = starts[1..].iter().copied().chain([n]);
        let runs = starts.iter().copied().zip(ends).map(|(a, b)| a..b).collect();
        return (turned, runs, false);
    }
    let starts = std::iter::once(0).chain(kinks.iter().copied());
    let ends = kinks.iter().copied().chain([n]);
    (chain.clone(), starts.zip(ends).map(|(a, b)| a..b).collect(), false)
}

/// The lengths of the pieces of a run.
///
/// # Errors
/// [`CageError::CurveNotMeasurable`] with `which` if the length of a piece does not converge.
fn piece_lengths(pieces: &[ChainPiece], which: Parameter) -> Result<Vec<f64>, CageError> {
    pieces
        .iter()
        .map(|piece| piece.length().map_err(|_| CageError::CurveNotMeasurable(which)))
        .collect()
}

/// The place at the arc length `arc` from the start of a run, in the direction of travel.
///
/// # Parameters
/// - `pieces`: the pieces of the run.
/// - `lengths`: their lengths.
/// - `arc`: the arc length from the start of the run, from 0 to the sum of the lengths.
/// - `which`: the parameter the chain is, for the error.
///
/// # Returns
/// The position of the piece in the run, the parameter of its curve and the point.
///
/// # Errors
/// [`CageError::CurveNotMeasurable`] with `which` where the search for the parameter does not converge.
fn locate(pieces: &[ChainPiece], lengths: &[f64], arc: f64, which: Parameter) -> Result<(usize, f64, Vec3), CageError> {
    let mut before = 0.0;
    let mut chosen = pieces.len() - 1;
    for (k, &length) in lengths.iter().enumerate() {
        let after = before + length;
        if compare_exact(
            arc,
            after,
            "an arc length against the end of a piece, both sums of the same lengths: the piece that holds the arc",
        ) != Ordering::Greater
        {
            chosen = k;
            break;
        }
        before = after;
    }
    let piece = &pieces[chosen];
    let share = clamp_exact(
        (arc - before) / lengths[chosen],
        0.0,
        1.0,
        "a share of a piece, rounded a little beyond its ends where the arc lies at a joint",
    );
    // The share counts in the direction of travel, the curve measures it from its own start.
    let along = if piece.reversed { 1.0 - share } else { share };
    let t = piece
        .curve
        .at_length_share(piece.t0, piece.t1, along)
        .map_err(|_| CageError::CurveNotMeasurable(which))?;
    Ok((chosen, t, piece.curve.eval(t)))
}

/// The place of a chain nearest to a point: the piece, the parameter of its curve there and the distance.
///
/// Of two places equally near, within the linear resolution, the one on the earlier piece.
///
/// # Parameters
/// - `chain`: the chain.
/// - `point`: the point to measure from.
///
/// # Cost
/// One projection of the point onto every piece.
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
/// use pm_numerics::Vec3;
/// use pm_subd::nearest_place;
///
/// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
/// let chain = CurveChain::new(vec![ChainPiece::new(line, 0.0, 4.0, false)], false);
/// let (piece, parameter, distance) = nearest_place(&chain, Vec3::new(3.0, 2.0, 0.0));
/// assert_eq!((piece, parameter, distance), (0, 3.0, 2.0));
/// ```
pub fn nearest_place(chain: &CurveChain, point: Vec3) -> (usize, f64, f64) {
    let mut best: Option<(usize, f64, f64)> = None;
    for (piece, p) in chain.pieces().iter().enumerate() {
        let (parameter, distance) = PreparedCurve::new(&p.curve, p.t0, p.t1).project(point);
        let nearer =
            best.is_none_or(|(_, _, d)| compare_with_tolerance(distance, d, LINEAR_RESOLUTION) == Comparison::Less);
        if nearer {
            best = Some((piece, parameter, distance));
        }
    }
    best.expect("a chain has a piece")
}

/// The closed chain begun at a place: the same loop, run from the place once round.
///
/// # Parameters
/// - `chain`: a closed chain.
/// - `place`: the piece and the parameter of its curve where the new chain begins.
///
/// # Preconditions
/// The chain is closed; the place lies on it.
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame};
/// use pm_numerics::Vec3;
/// use pm_subd::{nearest_place, restarted_at};
///
/// // A circle of radius 2 begun at the point nearest to (0, 5, 0): at the top of the circle.
/// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
/// let circle = Curve::Circle(Circle::new(frame, 2.0));
/// let chain = CurveChain::new(vec![ChainPiece::new(circle, 0.0, std::f64::consts::TAU, false)], true);
/// let (piece, parameter, _) = nearest_place(&chain, Vec3::new(0.0, 5.0, 0.0));
/// let begun = restarted_at(&chain, (piece, parameter));
/// assert!(begun.pieces()[0].start().dist(Vec3::new(0.0, 2.0, 0.0)) < 1e-9);
/// ```
pub fn restarted_at(chain: &CurveChain, place: (usize, f64)) -> CurveChain {
    let (open, _) = chain.opened(Some(place));
    CurveChain::new(open.pieces().to_vec(), true)
}

/// A chain of curves measured once, so that points at given shares of its arc length can be asked for: the point of a rail
/// that corresponds to a point of a path.
///
/// Invariant: `lengths` are the lengths of the pieces of `chain`, each above 0. Established by [`ChainSampler::new`].
///
/// # Cost
/// The chain and a length per piece.
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
/// use pm_numerics::Vec3;
/// use pm_subd::{ChainSampler, Parameter};
///
/// // A line of length 8 along x: the point at the share 3/4 of its length is at x = 6.
/// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
/// let chain = CurveChain::new(vec![ChainPiece::new(line, 0.0, 8.0, false)], false);
/// let sampler = ChainSampler::new(&chain, Parameter::Rail).expect("a line");
/// assert!(sampler.at(0.75).expect("a point").dist(Vec3::new(6.0, 0.0, 0.0)) < 1e-12);
/// ```
#[derive(Clone, Debug)]
pub struct ChainSampler {
    chain: CurveChain,
    lengths: Vec<f64>,
    which: Parameter,
}

impl ChainSampler {
    /// The sampler of a chain.
    ///
    /// # Parameters
    /// - `chain`: the chain, closed or open.
    /// - `which`: the parameter the chain is, for the errors.
    ///
    /// # Errors
    /// [`CageError::CurveNotMeasurable`] with `which` if a length does not converge; [`CageError::CurveTooShort`] if the
    /// chain is no longer than the linear resolution.
    pub fn new(chain: &CurveChain, which: Parameter) -> Result<ChainSampler, CageError> {
        let lengths = piece_lengths(chain.pieces(), which)?;
        if classify(lengths.iter().sum(), LINEAR_RESOLUTION) != Comparison::Greater {
            return Err(CageError::CurveTooShort(which));
        }
        Ok(ChainSampler {
            chain: chain.clone(),
            lengths,
            which,
        })
    }

    /// The point of the chain at the share `share` of its arc length from its start, in its direction of travel.
    ///
    /// # Parameters
    /// - `share`: from 0 (the start) to 1 (the end).
    ///
    /// # Errors
    /// [`CageError::CurveNotMeasurable`] where the search for the parameter does not converge.
    ///
    /// # Cost
    /// One search for the parameter: a closed form on a line and a circle, a few dozen lengths otherwise.
    pub fn at(&self, share: f64) -> Result<Vec3, CageError> {
        let total: f64 = self.lengths.iter().sum();
        let share = clamp_exact(share, 0.0, 1.0, "a share of a chain, rounded a little beyond its ends");
        let (_, _, point) = locate(self.chain.pieces(), &self.lengths, share * total, self.which)?;
        Ok(point)
    }
}

/// A chain of curves fitted: the samples at equal fractions of its arc length between its kinks, in `faces` faces, and
/// the cage points whose cubic B-spline passes through them.
///
/// The count is divided among the pieces of the chain between its kinks by their lengths, at least one face each
/// ([`apportion`]); the samples of a piece lie at equal fractions of its arc length, so the first and the last are the
/// ends of the piece exactly. A closed chain without a kink has `faces` vertices, a cyclic fit and starts at the start
/// of the chain; a closed chain with kinks starts at its first kink, so that its vertex 0 is a kink. An open chain has
/// `faces + 1` vertices, its end points being those of the chain.
///
/// What holds exactly and what approximately: the limit point of every vertex is its sample (to rounding of the
/// solve); between the samples the boundary or crease curve is the cubic spline through them, which departs from the
/// curve by a fraction of the face size that falls with the fourth power of the number of faces away from the ends of
/// an open chain, and near an end, where the end point stands for a phantom point beyond it and so for curvature 0, with
/// the square.
///
/// # Parameters
/// - `chain`: the curves, in the direction of travel; closed or open, as [`CurveChain`] says.
/// - `faces`: the number of faces along the chain, 1 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX), at least [`FACES_AROUND_MIN`] if
///   the chain is closed, and at least the number of its runs between kinks.
/// - `which`: the parameter the chain is, for the errors.
///
/// # Returns
/// The samples, the cage points and the structure, see [`FittedChain`].
///
/// # Preconditions
/// The chain meets the invariant of [`CurveChain`].
///
/// # Errors
/// [`CageError::CountOutOfRange`] with `which` for a count outside its range or below the number of runs;
/// [`CageError::CurveNotMeasurable`] where a length does not converge; [`CageError::CurveTooShort`] where a face of a run
/// would be no longer than the linear resolution.
///
/// # Cost
/// The length of every piece and, per sample, one search for the parameter (a closed form on a line and a circle, a few
/// dozen lengths otherwise); O(faces) for the solve.
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame};
/// use pm_numerics::Vec3;
/// use pm_subd::{Parameter, fit_chain};
///
/// // A closed circle of radius 10 in 8 faces: 8 vertices, each cage point at R · 6 / (4 + 2 cos(2π / 8)) from the centre.
/// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
/// let circle = Curve::Circle(Circle::new(frame, 10.0));
/// let chain = CurveChain::new(vec![ChainPiece::new(circle, 0.0, std::f64::consts::TAU, false)], true);
/// let fitted = fit_chain(&chain, 8, Parameter::Profiles).expect("a circle");
/// assert_eq!(fitted.points.len(), 8);
/// let radius = 10.0 * 6.0 / (4.0 + 2.0 * (std::f64::consts::TAU / 8.0).cos());
/// assert!((fitted.points[3].length() - radius).abs() < 1e-9);
/// ```
pub fn fit_chain(chain: &CurveChain, faces: u32, which: Parameter) -> Result<FittedChain, CageError> {
    let total = count(faces, which)?;
    if chain.is_closed() && total < FACES_AROUND_MIN as usize {
        return Err(CageError::CountOutOfRange(which));
    }
    let split = Split::new(chain, which)?;
    if total < split.ranges.len() {
        return Err(CageError::CountOutOfRange(which));
    }
    let run_faces = apportion(total, &split.run_totals);
    split.fit(&run_faces, which)
}

/// A chain of curves fitted with the number of faces of every run given, as the faces of another chain were divided: the
/// samples of corresponding chains (the sections of a Loft) then correspond vertex by vertex and kink by kink.
///
/// # Parameters
/// - `chain`: the curves, in the direction of travel.
/// - `run_faces`: the number of faces of each run of the chain between its kinks ([`FittedChain::run_faces`] of the chain
///   to correspond to), at least 1 each.
/// - `which`: the parameter the chain is, for the errors.
///
/// # Preconditions
/// `run_faces` has an entry for every run of the chain ([`run_count`]).
///
/// # Errors
/// [`CageError::CountOutOfRange`] with `which` if the faces added up are out of range or fewer than
/// [`FACES_AROUND_MIN`] for a closed chain; [`CageError::CurveNotMeasurable`] where a length does not converge;
/// [`CageError::CurveTooShort`] where a face of a run would be no longer than the linear resolution.
///
/// # Cost
/// As [`fit_chain`].
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
/// use pm_numerics::Vec3;
/// use pm_subd::{Parameter, fit_chain, fit_chain_as};
///
/// // A chain of one run divided into 4 faces; another chain fitted with the same faces has as many vertices.
/// let straight = |length: f64| {
///     let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
///     CurveChain::new(vec![ChainPiece::new(line, 0.0, length, false)], false)
/// };
/// let first = fit_chain(&straight(2.0), 4, Parameter::Sections).expect("a line");
/// let second = fit_chain_as(&straight(8.0), &first.run_faces, Parameter::Sections).expect("a line");
/// assert_eq!(second.samples.len(), first.samples.len());
/// ```
pub fn fit_chain_as(chain: &CurveChain, run_faces: &[usize], which: Parameter) -> Result<FittedChain, CageError> {
    let total: usize = run_faces.iter().sum();
    if run_faces.contains(&0)
        || total > FACES_PER_DIRECTION_MAX as usize
        || (chain.is_closed() && total < FACES_AROUND_MIN as usize)
    {
        return Err(CageError::CountOutOfRange(which));
    }
    Split::new(chain, which)?.fit(run_faces, which)
}

/// The number of runs of a chain: its pieces between kinks, which is the number of entries [`fit_chain_as`] takes.
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
/// use pm_numerics::Vec3;
/// use pm_subd::run_count;
///
/// // Two lines at a right angle: a kink between them, two runs.
/// let leg = |from: Vec3, direction: Vec3| ChainPiece::new(Curve::Line(Line::new(from, direction)), 0.0, 1.0, false);
/// let corner = CurveChain::new(vec![leg(Vec3::ZERO, Vec3::X), leg(Vec3::X, Vec3::Y)], false);
/// assert_eq!(run_count(&corner), 2);
/// ```
pub fn run_count(chain: &CurveChain) -> usize {
    runs_of(chain).1.len()
}

/// True if a closed chain has no kink: it is fitted as a cycle and starts at the start it is given.
pub fn is_cyclic(chain: &CurveChain) -> bool {
    runs_of(chain).2
}

/// A chain split into its runs and measured: what both ways of fitting it ([`fit_chain`], [`fit_chain_as`]) start from.
struct Split {
    chain: CurveChain,
    ranges: Vec<Range<usize>>,
    cyclic: bool,
    lengths: Vec<Vec<f64>>,
    run_totals: Vec<f64>,
}

impl Split {
    /// The runs of the chain and the lengths of their pieces.
    ///
    /// # Errors
    /// [`CageError::CurveNotMeasurable`] with `which` if a length does not converge.
    fn new(chain: &CurveChain, which: Parameter) -> Result<Split, CageError> {
        let (chain, ranges, cyclic) = runs_of(chain);
        let lengths: Vec<Vec<f64>> = ranges
            .iter()
            .map(|range| piece_lengths(&chain.pieces()[range.clone()], which))
            .collect::<Result<_, _>>()?;
        let run_totals = lengths.iter().map(|l| l.iter().sum()).collect();
        Ok(Split {
            chain,
            ranges,
            cyclic,
            lengths,
            run_totals,
        })
    }

    /// The samples and the cage points with `run_faces` faces in each run.
    ///
    /// # Errors
    /// [`CageError::CurveTooShort`] with `which` if a face of a run would be no longer than the linear resolution.
    fn fit(self, run_faces: &[usize], which: Parameter) -> Result<FittedChain, CageError> {
        let Split {
            chain,
            ranges,
            cyclic,
            lengths,
            run_totals,
        } = self;
        assert_eq!(run_faces.len(), ranges.len(), "a count of faces per run of the chain");
        for (&length, &faces) in run_totals.iter().zip(run_faces) {
            if classify(length / faces as f64, LINEAR_RESOLUTION) != Comparison::Greater {
                return Err(CageError::CurveTooShort(which));
            }
        }
        let total: usize = run_faces.iter().sum();
        let chain_length: f64 = run_totals.iter().sum();
        let mut samples: Vec<Sample> = Vec::with_capacity(total + 1);
        let mut kinks = Vec::new();
        let mut before = 0.0;
        for (run, range) in ranges.iter().enumerate() {
            let pieces = &chain.pieces()[range.clone()];
            if run > 0 || (chain.is_closed() && !cyclic) {
                kinks.push(samples.len());
            }
            for i in 0..run_faces[run] {
                // The first sample of a run is the start of its first piece exactly, not a root found.
                let (inside, t, point) = if i == 0 {
                    (0, pieces[0].start_parameter(), pieces[0].start())
                } else {
                    let arc = run_totals[run] * (i as f64 / run_faces[run] as f64);
                    locate(pieces, &lengths[run], arc, which)?
                };
                let arc = run_totals[run] * (i as f64 / run_faces[run] as f64);
                samples.push(Sample {
                    point,
                    piece: range.start + inside,
                    parameter: t,
                    share: (before + arc) / chain_length,
                });
            }
            before += run_totals[run];
        }
        if !chain.is_closed() {
            let last = chain.pieces().len() - 1;
            let end = &chain.pieces()[last];
            samples.push(Sample {
                point: end.end(),
                piece: last,
                parameter: end.end_parameter(),
                share: 1.0,
            });
        }
        let strand = Strand::new(samples.len(), chain.is_closed(), kinks);
        let points = strand
            .fitter()
            .fit(&samples.iter().map(|s| s.point).collect::<Vec<_>>());
        Ok(FittedChain {
            chain,
            samples,
            points,
            strand,
            run_faces: run_faces.to_vec(),
        })
    }
}
