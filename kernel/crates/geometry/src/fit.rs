//! The fit of procedural geometry: a B-spline of degree [`FIT_DEGREE`] with simple knots and without weights through
//! exact points, refined adaptively until it deviates from the exact geometry by at most [`FIT_ACCURACY`], e.g. the
//! curve in the parameter plane of a surface on which a curve in space lies.
//!
//! The steps: start knots at the given breaks (the spans of the curve fitted) without one that bounds a piece within
//! the accuracy ([`fit_breaks`]); least squares on
//! [`FIT_SAMPLES_PER_SPAN`] exact points per span; the error measured per span at [`FIT_SAMPLES_PER_SPAN`] places
//! between them; every span above [`FIT_ACCURACY`] halved, and again from the least squares; more than
//! [`FIT_MAX_SPANS`] spans fail.
//!
//! The least squares are solved by the normal equations with the Cholesky decomposition. A row of the collocation
//! matrix of a B-spline has only degree + 1 entries, so AᵀA is banded (half bandwidth the degree, plus the corners that
//! couple the ends of a closed curve): built and decomposed within its envelope it costs O(n · (degree + 1)²) for n
//! control points. The collocation matrix with several samples in every span is well conditioned, so squaring its
//! condition loses no accuracy that matters against [`FIT_ACCURACY`].
//!
//! A closed curve gets a periodic B-spline: its control points run around, each one past the period the same as one
//! within it moved by the winding, so that the least squares run over the control points of one period. An open curve
//! may have its ends held ([`Nurbs::fit_with_ends`]): the two control points at each end are fixed by the point and the
//! first derivative there, and the least squares run over the others.
//!
//! A surface gets the tensor product of the same fit ([`NurbsSurface::fit`]): bicubic, with simple knots in both
//! directions, refined until it meets [`FIT_ACCURACY`], or the accuracy its caller needs
//! ([`NurbsSurface::fit_within`]), on the grid of its places of measurement.
//!
//! The same least squares fit B-spline data of a fixed layout once, without refinement
//! ([`SplineData::least_squares`]): any degree, knots of a multiplicity up to the degree, control points free, held, or
//! on a line from another one at an unknown length (a held tangent). Such a length couples the coordinates, and the
//! normal equations are then solved for all of them at once, still within their band as the unknowns are ordered along
//! the curve. The rebuild of a curve by the user builds on it.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_numerics::{
    Cholesky, FIT_ACCURACY, InnerProductSpace, SolveError, SymmetricEnvelope, Vec2, Vec3, Vector, compare_exact,
    larger_exact, largest_exact,
};
use pm_trace::{Module, Span, Trace};

use crate::knots::{Basis, KnotVector, NurbsError};
use crate::nurbs::Nurbs;
use crate::nurbs_surface::NurbsSurface;
use crate::spline_data::SplineData;

/// The degree of every fit by least squares the kernel builds itself, e.g. the curves in parameter planes. Cubic is the
/// lowest degree with continuous curvature (C2) and cheap to evaluate. The cross sections of a blend surface are not
/// fitted here: they interpolate exact values and derivatives with quintic pieces (see the blend surface).
pub const FIT_DEGREE: usize = 3;

/// Places per span at which a fit is built, and as many between them at which its error is measured. A power of two,
/// so that halving a span keeps its places dyadic and every exact point serves the later rounds ([`Place`]).
///
/// The error of a fit is a smooth function on a cubic span with few extrema, and the measured maximum underestimates
/// the true one between two places. That is what the margin of [`FIT_ACCURACY`] to the linear resolution carries, a
/// factor of 10, and it decides this number: with 4 places the true maximum lies up to about 1.5 times above the
/// measured one, so a fit stays several times below the linear resolution, which is the bound that matters: below it a
/// fit does not raise the tolerance of an edge. Two places would make a span of a closed fit singular.
pub const FIT_SAMPLES_PER_SPAN: usize = 4;

/// The most spans of a fit. Guards against endless refinement where a fit does not converge (e.g. near a singular point
/// of a surface). Sized by the largest smooth case of a span of the curve fitted, a full circle: one of radius R needs
/// about 2π · (5R / (384 A))^(1/4) cubic spans for the accuracy A (the bound 5/384 · h⁴ · |C⁗| of cubic spline
/// interpolation with |C⁗| = 1/R³). At the edge of the model space (R = [`MODEL_EXTENT`](pm_numerics::MODEL_EXTENT))
/// and A = [`FIT_ACCURACY`] that is about 1,800; the limit leaves twice that as reserve.
pub const FIT_MAX_SPANS: usize = 4096;

/// How many times the largest deviation of a fit at its places of measurement the true one may be, between them. Rounds
/// up the ratio of about 1.5 that the fits reach, see [`FIT_SAMPLES_PER_SPAN`], on which it depends.
pub const FIT_BETWEEN_PLACES: f64 = 1.6;

/// The largest true deviation of a fit from the exact geometry, in mm: [`FIT_ACCURACY`] at its places of measurement,
/// [`FIT_BETWEEN_PLACES`] times that between them; a deviation measured elsewhere than at those places holds to this
/// bound, not to [`FIT_ACCURACY`]. Stays well below the linear resolution.
pub const FIT_TRUE_ACCURACY: f64 = FIT_BETWEEN_PLACES * FIT_ACCURACY;

/// A point a fit approximates: a control point with numbered coordinates, which the least squares solve one by one.
pub trait FitPoint: InnerProductSpace {
    /// The number of coordinates.
    const COORDINATES: usize;

    /// Coordinate i, below [`FitPoint::COORDINATES`].
    fn coordinate(&self, i: usize) -> f64;

    /// The point with the coordinates `c` in the order of [`FitPoint::coordinate`].
    ///
    /// # Preconditions
    /// `c` has [`FitPoint::COORDINATES`] entries.
    fn from_coordinates(c: &[f64]) -> Self;
}

impl FitPoint for Vec2 {
    const COORDINATES: usize = 2;

    fn coordinate(&self, i: usize) -> f64 {
        self.component(i)
    }

    fn from_coordinates(c: &[f64]) -> Vec2 {
        Vec2::new(c[0], c[1])
    }
}

impl FitPoint for Vec3 {
    const COORDINATES: usize = 3;

    fn coordinate(&self, i: usize) -> f64 {
        self.component(i)
    }

    fn from_coordinates(c: &[f64]) -> Vec3 {
        Vec3::new(c[0], c[1], c[2])
    }
}

/// A control point as an affine combination of the free control points and of unknown lengths along given directions:
/// Σ coefficient · free[index] + Σ length[index] · direction + constant. A length couples the coordinates of the
/// point: the least squares then solve them together ([`Design`]).
#[derive(Clone, Debug)]
struct Affine<P> {
    terms: Vec<(usize, f64)>,
    lengths: Vec<(usize, P)>,
    constant: P,
}

impl<P: FitPoint> Affine<P> {
    /// The free control point with this index.
    fn free(index: usize) -> Affine<P> {
        Affine {
            terms: vec![(index, 1.0)],
            lengths: Vec::new(),
            constant: P::ZERO,
        }
    }

    /// A control point held at `point`, of no free one.
    fn held(point: P) -> Affine<P> {
        Affine {
            terms: Vec::new(),
            lengths: Vec::new(),
            constant: point,
        }
    }

    /// self moved by a constant.
    fn shifted(&self, d: P) -> Affine<P> {
        Affine {
            terms: self.terms.clone(),
            lengths: self.lengths.clone(),
            constant: self.constant + d,
        }
    }

    /// self moved by the unknown length of index `length` along `direction`.
    fn along(&self, length: usize, direction: P) -> Affine<P> {
        let mut lengths = self.lengths.clone();
        lengths.push((length, direction));
        Affine {
            terms: self.terms.clone(),
            lengths,
            constant: self.constant,
        }
    }

    /// The value for the free control points `free` and the unknown lengths `lengths`.
    fn value(&self, free: &[P], lengths: &[f64]) -> P {
        self.value_at(self.constant, free, lengths)
    }

    /// The value for the free control points `free` and the unknown lengths `lengths`, with `constant` in place of
    /// its own.
    fn value_at(&self, constant: P, free: &[P], lengths: &[f64]) -> P {
        let points = self.terms.iter().fold(constant, |sum, &(i, c)| sum + free[i] * c);
        self.lengths.iter().fold(points, |sum, &(l, d)| sum + d * lengths[l])
    }
}

/// How many times as wide as a span the one beside it must be for its error to count as spilling over
/// ([`Place::halved_where_missing`]). Halving makes neighbours alike, twice or four times as wide; three lies between
/// the last two, so a refinement that narrows towards a steep place by one halving per span is not held up.
const SPILL_RATIO: f64 = 3.0;

/// How many times as wide as the span beside it a graded span is at most ([`Place::graded`]). More than the 2 one
/// halving makes, so that a refinement may narrow by one halving per span, and so that halving a span never makes it
/// narrower than the one it is graded to; less than the 3 a break makes that stands in the place of the nearest of
/// evenly spread ones, halfway between two of them, so that rounding decides neither.
pub const GRADED_RATIO: f64 = 2.5;

/// A place in the range of a fit: the fraction `fraction` of the way through the interval `interval` between two of
/// the breaks the fit started with. Every fraction is dyadic (halving and the places of the samples divide by powers
/// of two), so the same place has the same parameter, however often its span was halved: an exact point
/// computed in one round serves every later one.
///
/// Invariant: `fraction` is dyadic and lies in [0, 1); established by [`Place::start`] and kept by [`Place::middle`],
/// the only ways to make a place.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place {
    /// The interval between two breaks of the start of the fit that holds the place.
    interval: usize,
    /// How far through its interval the place lies.
    fraction: f64,
}

impl Place {
    /// The start of the interval `interval`: its break.
    ///
    /// # Cost
    /// O(1).
    pub fn start(interval: usize) -> Place {
        Place {
            interval,
            fraction: 0.0,
        }
    }

    /// The parameter of the place between the `breaks` it is a fraction of; at the start of an interval its break
    /// itself.
    ///
    /// # Preconditions
    /// `breaks` are the breaks the fit started with: they hold the interval of the place, and its end unless the place
    /// is at its start.
    ///
    /// # Cost
    /// O(1).
    pub fn t(self, breaks: &[f64]) -> f64 {
        if self.is_break() {
            breaks[self.interval]
        } else {
            let (a, b) = (breaks[self.interval], breaks[self.interval + 1]);
            a + (b - a) * self.fraction
        }
    }

    /// The place that halves the span from this place to `to`, the next one of a fit. Where the span holds breaks (a
    /// fit coarsened across them), the break halfway between the first and the last of them, the lower one of two:
    /// every halving keeps fewer breaks inside, and halving a span merged from whole intervals restores their breaks.
    /// Otherwise the place halfway in the interval of this place, up to the end of it where `to` starts the next
    /// interval. Dyadic as both.
    ///
    /// # Preconditions
    /// `to` follows this place.
    ///
    /// # Cost
    /// O(1).
    pub fn middle(self, to: Place) -> Place {
        let first = self.interval + 1;
        let last = if to.is_break() {
            to.interval.saturating_sub(1)
        } else {
            to.interval
        };
        if first <= last {
            return Place::start((first + last) / 2);
        }
        let end = if to.interval == self.interval { to.fraction } else { 1.0 };
        Place {
            interval: self.interval,
            fraction: (self.fraction + end) / 2.0,
        }
    }

    /// The places with every span for which `split` holds (asked once per span, in order) halved at its middle
    /// ([`Place::middle`]).
    ///
    /// # Preconditions
    /// `spans` is not empty.
    ///
    /// # Cost
    /// One allocation of the new places.
    pub fn halved(spans: &[Place], mut split: impl FnMut(usize) -> bool) -> Vec<Place> {
        assert!(!spans.is_empty(), "the places of a refinement are not empty");
        let mut out = Vec::with_capacity(2 * spans.len());
        for (i, w) in spans.windows(2).enumerate() {
            out.push(w[0]);
            if split(i) {
                out.push(w[0].middle(w[1]));
            }
        }
        out.push(spans[spans.len() - 1]);
        out
    }

    /// The places with the spans that miss the accuracy halved, the wide ones first: a span waits while one beside it
    /// that is more than [`SPILL_RATIO`] times as wide misses as well ([`Place::halved`]).
    ///
    /// The least squares lay a spline over all spans together, so the error of a coarse span spills into the narrow one
    /// beside it. Halving that one lowers nothing there, and its halves are narrower still, down to spans in which the
    /// second derivative of the spline is the rounding of its points. Once the wide span meets the accuracy, what the
    /// narrow one misses is its own.
    ///
    /// The widest of the spans that miss never waits, so every call halves one as long as one misses.
    ///
    /// # Parameters
    /// - `spans`: the places that bound the spans, over the `breaks` the fit started with.
    /// - `closed`: the last span lies beside the first.
    /// - `misses`: whether a span misses the accuracy, asked once per span, in order.
    ///
    /// # Preconditions
    /// `spans` is not empty.
    ///
    /// # Cost
    /// O(spans), three allocations.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Place;
    ///
    /// // A span of 1 beside one of a thousandth. Both miss: only the wide one is halved.
    /// let breaks = [0.0, 1.0, 1.001];
    /// let spans: Vec<Place> = (0..3).map(Place::start).collect();
    /// let next = Place::halved_where_missing(&spans, &breaks, false, |_| true);
    /// assert_eq!(next.iter().map(|p| p.t(&breaks)).collect::<Vec<_>>(), [0.0, 0.5, 1.0, 1.001]);
    /// // The wide one meets the accuracy: the narrow one is halved.
    /// assert_eq!(Place::halved_where_missing(&spans, &breaks, false, |span| span == 1).len(), 4);
    /// ```
    pub fn halved_where_missing(
        spans: &[Place],
        breaks: &[f64],
        closed: bool,
        misses: impl FnMut(usize) -> bool,
    ) -> Vec<Place> {
        let widths = Place::widths(spans, breaks);
        let misses: Vec<bool> = (0..widths.len()).map(misses).collect();
        let spills = |from: usize, into: usize| {
            misses[from]
                && compare_exact(
                    widths[from],
                    SPILL_RATIO * widths[into],
                    "the widths of two spans of one refinement; the ratio lies between two that halving makes, so that \
                     rounding decides nothing",
                ) == Ordering::Greater
        };
        Place::halved(spans, |span| {
            misses[span] && !beside(span, widths.len(), closed).any(|beside| spills(beside, span))
        })
    }

    /// The places with every span halved that is more than [`GRADED_RATIO`] times as wide as one beside it, again and
    /// again until none is: towards a narrow span the widths fall step by step.
    ///
    /// For a spline whose own shape between what it is held to counts, as a surface of least energy does, and whose
    /// control points are to lie evenly: there a wide span beside a narrow one is a fault though it meets the accuracy.
    /// A fit to given points takes [`Place::halved_where_missing`], which leaves a wide span that meets the accuracy as
    /// it is and so needs fewer points. Graded spans never wait there, so [`Place::halved`] halves them.
    ///
    /// Only a span wider than [`GRADED_RATIO`] times another is halved, so the narrowest one stays the narrowest, and
    /// the result does not depend on an order.
    ///
    /// # Parameters
    /// - `spans`: the places that bound the spans, over the `breaks` the refinement started with.
    /// - `closed`: the last span lies beside the first.
    ///
    /// # Preconditions
    /// `spans` is not empty, and its places ascend.
    ///
    /// # Cost
    /// O(spans) per halving of the widest span, the binary logarithm of its width over the narrowest at most.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Place;
    ///
    /// // A span of 8 beside one of 1: halved to 4 and 4, and the nearer one of them to 2 and 2.
    /// let breaks = [0.0, 8.0, 9.0];
    /// let spans: Vec<Place> = (0..3).map(Place::start).collect();
    /// let graded = Place::graded(&spans, &breaks, false);
    /// assert_eq!(graded.iter().map(|p| p.t(&breaks)).collect::<Vec<_>>(), [0.0, 4.0, 6.0, 8.0, 9.0]);
    /// ```
    pub fn graded(spans: &[Place], breaks: &[f64], closed: bool) -> Vec<Place> {
        let mut graded = spans.to_vec();
        loop {
            let widths = Place::widths(&graded, breaks);
            let too_wide = |span: usize| {
                beside(span, widths.len(), closed).any(|beside| {
                    compare_exact(
                        widths[span],
                        GRADED_RATIO * widths[beside],
                        "the widths of two spans of one refinement; the ratio lies between those that halving and evenly \
                         spread breaks make",
                    ) == Ordering::Greater
                })
            };
            let wide: Vec<bool> = (0..widths.len()).map(too_wide).collect();
            if !wide.contains(&true) {
                return graded;
            }
            graded = Place::halved(&graded, |span| wide[span]);
        }
    }

    /// The widths of the spans between the places.
    fn widths(spans: &[Place], breaks: &[f64]) -> Vec<f64> {
        spans.windows(2).map(|w| w[1].t(breaks) - w[0].t(breaks)).collect()
    }

    /// Whether the place is one of the breaks the refinement started with.
    ///
    /// # Cost
    /// O(1).
    pub fn is_break(self) -> bool {
        compare_exact(
            self.fraction,
            0.0,
            "a dyadic fraction, exact: 0 is the start of its interval",
        ) == Ordering::Equal
    }

    /// The share of its interval that the span from this place to `to` takes: 1 for the whole interval, half of it
    /// after every halving.
    ///
    /// # Preconditions
    /// `to` is the next place of a refinement that started with a span per interval, so that no break lies between
    /// them.
    ///
    /// # Cost
    /// O(1).
    pub fn share(self, to: Place) -> f64 {
        let end = if to.interval == self.interval { to.fraction } else { 1.0 };
        end - self.fraction
    }

    /// The interval and the bits of the fraction: the same place has the same key, and as the fraction is not
    /// negative, the keys order the places as their parameters.
    fn key(self) -> (usize, u64) {
        (self.interval, self.fraction.to_bits())
    }

    /// The index in `old` of every place of `new` that `old` holds too, the same interval and the same fraction to
    /// the bit; empty for the others.
    ///
    /// # Preconditions
    /// `new` and `old` ascend, as the places of a round do; otherwise a place both hold may be missed.
    ///
    /// # Cost
    /// O(len(new) + len(old)), one allocation.
    fn matched(new: &[Place], old: &[Place]) -> Vec<Option<usize>> {
        let mut at = 0;
        new.iter()
            .map(|p| {
                while at < old.len() && old[at].key() < p.key() {
                    at += 1;
                }
                (at < old.len() && old[at].key() == p.key()).then_some(at)
            })
            .collect()
    }
}

/// The spans beside `span` of `count`, the one before it first; of a closed row the last one lies beside the first.
fn beside(span: usize, count: usize, closed: bool) -> impl Iterator<Item = usize> {
    let before = if span > 0 {
        Some(span - 1)
    } else {
        closed.then_some(count - 1)
    };
    let after = if span + 1 < count {
        Some(span + 1)
    } else {
        closed.then_some(0)
    };
    before.into_iter().chain(after)
}

/// The exact points at a list of parameters in the same order. Used only between refinement rounds.
pub(crate) type Batch<'a, P> = dyn Fn(&[f64]) -> Result<Vec<P>, SolveError> + 'a;

/// The places and parameters of a fit with its exact points, computed once per place.
struct Places<'f, F, P> {
    breaks: &'f [f64],
    exact: F,
    known: BTreeMap<(usize, u64), P>,
}

impl<P: FitPoint, F: Fn(f64) -> Result<P, SolveError>> Places<'_, F, P> {
    /// The parameter of a place ([`Place::t`]).
    fn t(&self, p: Place) -> f64 {
        p.t(self.breaks)
    }

    /// Evaluate only the new places in this round, including those between samples. Points from coarser
    /// rounds stay in the table. The order of the returned values is the order of the new places.
    fn fill(&mut self, spans: &[Place], batch: &Batch<'_, P>) -> Result<(), SolveError> {
        let mut missing = round_places(spans);
        missing.retain(|p| !self.known.contains_key(&p.key()));
        if !missing.is_empty() {
            let parameters: Vec<_> = missing.iter().map(|&p| self.t(p)).collect();
            let values = batch(&parameters)?;
            assert_eq!(values.len(), missing.len(), "one point per requested parameter");
            self.known
                .extend(missing.into_iter().zip(values).map(|(p, x)| (p.key(), x)));
        }
        Ok(())
    }

    /// The exact point at a place.
    fn exact(&mut self, p: Place) -> Result<P, SolveError> {
        let key = p.key();
        if let Some(&x) = self.known.get(&key) {
            return Ok(x);
        }
        let x = (self.exact)(self.t(p))?;
        self.known.insert(key, x);
        Ok(x)
    }
}

/// The place `k / FIT_SAMPLES_PER_SPAN` (plus `half` of a step) of the way through the span from `from` to `to`.
fn within(from: Place, to: Place, k: usize, half: bool) -> Place {
    let end = if to.interval == from.interval { to.fraction } else { 1.0 };
    let step = (end - from.fraction) / FIT_SAMPLES_PER_SPAN as f64;
    let offset = if half { 0.5 } else { 0.0 };
    Place {
        interval: from.interval,
        fraction: from.fraction + step * (k as f64 + offset),
    }
}

/// The least squares of a round of a fit along one direction at the parameters of its samples, with the normal
/// equations, see the module: the rows of the collocation matrix and the decomposition of the normal equations, which
/// every set of exact points at the same parameters shares. [`Design::solve`] fits one set; a fit of a surface solves
/// every row of its samples along u with one design and every column of control points along v with another. The
/// control point of index i is `points[i + offset]`.
///
/// The unknowns are the free points and the unknown lengths of the control points ([`Affine`]). Without lengths every
/// coordinate has the same rows, and the least squares are solved per coordinate with one decomposition: a row per
/// sample. A length along a direction couples the coordinates; then every coordinate of every free point and every
/// length is an unknown of its own, ordered as they first occur along the control points, so that the coupling stays
/// near the diagonal: a row per sample and coordinate. The per coordinate case is the coupled one without lengths,
/// whose normal equations are block diagonal by coordinate.
///
/// The normal equations are built within their envelope ([`SymmetricEnvelope`]): a row of the collocation matrix
/// couples only the unknowns of the degree + 1 control points of its span, so row i of AᵀA reaches left only to the
/// first unknown that shares a sample with unknown i; on a closed curve the last points also reach the first ones,
/// which the envelope holds as well. The rows are collected once, the envelope found from them, then summed.
///
/// Every exact point has the same weight, so every span the same total weight whatever its length: where a round
/// halves spans, their points count twice per length in the next, and the refinement carries the fit where it is
/// hard. A halved span takes weight from its neighbour, whose error rises a little.
///
/// Invariant: `firsts` holds one entry per sample and `values` degree + 1 per sample; `ends` one entry per row (per
/// sample, or per sample and coordinate where coupled); the entries of row r are `entries[ends[r − 1]..ends[r]]` (from
/// 0 for the first), the unknowns it weighs with their coefficients; `point_unknowns` and `length_unknowns` give the
/// first unknown of every free point and the unknown of every length; `cholesky` decomposes the normal equations of
/// those rows, and is empty only where nothing is unknown. Established by [`Design::new`].
struct Design<P> {
    /// Affine controls in the order of the basis, including the periodic prefix.
    points: Vec<Affine<P>>,
    samples: usize,
    /// The offset of the index of the first control point in `points`.
    offset: isize,
    /// The degree of the spline.
    degree: usize,
    /// Whether the coordinates are solved together: some control point has an unknown length.
    coupled: bool,
    /// The number of unknowns of the normal equations.
    unknowns: usize,
    /// Per free point its unknown, the first of its coordinates where coupled.
    point_unknowns: Vec<usize>,
    /// Per length its unknown.
    length_unknowns: Vec<usize>,
    /// Per sample the index of its first basis function.
    firsts: Vec<isize>,
    /// Per sample the values of the degree + 1 basis functions that do not vanish, one sample after the other.
    values: Vec<f64>,
    /// The rows of the collocation matrix in the unknowns, one after the other.
    entries: Vec<(usize, f64)>,
    /// Per row the end of its entries in `entries`.
    ends: Vec<usize>,
    /// The decomposition of the normal equations; none without an unknown.
    cholesky: Option<Cholesky>,
}

impl<P: FitPoint> Design<P> {
    /// The least squares of the free points and the unknown lengths of `points` over knots of `degree` whose basis at
    /// a parameter `basis` gives, at the parameters `ts` of the samples. `unknowns` are the offset of the index of the
    /// first control point in `points`, the number of free points and the number of lengths.
    ///
    /// # Preconditions
    /// `basis` gives the basis of the knots of `degree` at every parameter of `ts`, of order 0 at least; `points` hold
    /// the control points of the knots from index −offset on as a fit lays them, with every free point and every
    /// length below their numbers.
    ///
    /// # Errors
    /// [`SolveError::Singular`] if the normal equations are singular.
    ///
    /// # Cost
    /// O(samples · (degree + 1)²) for the rows and the sums (times the coordinates squared where coupled), the
    /// decomposition within the envelope, O(n · (degree + 1)²) for n free points of an open fit; allocations of the
    /// rows and the envelope, none per sample.
    fn new(
        degree: usize,
        basis: impl Fn(f64) -> Basis,
        points: Vec<Affine<P>>,
        (offset, free, lengths): (isize, usize, usize),
        ts: &[f64],
    ) -> Result<Self, SolveError> {
        let coupled = lengths > 0;
        let (point_unknowns, length_unknowns, unknowns) = if coupled {
            unknowns_along(&points, free, lengths)
        } else {
            ((0..free).collect(), Vec::new(), free)
        };
        let rows_per_sample = if coupled { P::COORDINATES } else { 1 };
        let mut design = Design {
            points,
            samples: ts.len(),
            offset,
            degree,
            coupled,
            unknowns,
            point_unknowns,
            length_unknowns,
            firsts: Vec::with_capacity(ts.len()),
            values: Vec::with_capacity(ts.len() * (degree + 1)),
            entries: Vec::with_capacity(ts.len() * rows_per_sample * (degree + 1)),
            ends: Vec::with_capacity(ts.len() * rows_per_sample),
            cholesky: None,
        };
        if unknowns == 0 {
            return Ok(design);
        }
        let mut first: Vec<usize> = (0..unknowns).collect();
        for &t in ts {
            let basis = basis(t);
            design.firsts.push(basis.first());
            design.values.extend((0..=degree).map(|r| basis.at(0, r)));
            for coordinate in 0..rows_per_sample {
                let begin = design.entries.len();
                for r in 0..=degree {
                    let n = basis.at(0, r);
                    let point = &design.points[design.control(basis.first(), r)];
                    for &(i, c) in &point.terms {
                        let unknown = design.point_unknowns[i] + if coupled { coordinate } else { 0 };
                        Self::add_entry(&mut design.entries, begin, unknown, n * c);
                    }
                    for &(l, d) in &point.lengths {
                        Self::add_entry(
                            &mut design.entries,
                            begin,
                            design.length_unknowns[l],
                            n * d.coordinate(coordinate),
                        );
                    }
                }
                let row = &design.entries[begin..];
                let lowest = row.iter().fold(unknowns, |m, &(i, _)| m.min(i));
                for &(i, _) in row {
                    first[i] = first[i].min(lowest);
                }
                design.ends.push(design.entries.len());
            }
        }
        let mut normal = SymmetricEnvelope::zeros(first);
        let mut begin = 0;
        for &end in &design.ends {
            let row = &design.entries[begin..end];
            for &(i, ci) in row {
                for &(j, cj) in row {
                    if j <= i {
                        normal.add(i, j, ci * cj);
                    }
                }
            }
            begin = end;
        }
        design.cholesky = Some(normal.cholesky()?);
        Ok(design)
    }

    /// Adds `value` at `unknown` to the row that begins at `begin` in the entries, the last row.
    fn add_entry(entries: &mut Vec<(usize, f64)>, begin: usize, unknown: usize, value: f64) {
        match entries[begin..].iter_mut().find(|(j, _)| *j == unknown) {
            Some(e) => e.1 += value,
            None => entries.push((unknown, value)),
        }
    }

    /// The control point r of the span whose first basis function is `first`.
    fn control(&self, first: isize, r: usize) -> usize {
        (first + r as isize + self.offset) as usize
    }

    /// The free control points and the lengths of the least squares on the exact points `exact`, one per sample in
    /// the order of the parameters of the design.
    ///
    /// # Preconditions
    /// `exact` has one point per sample of the design.
    ///
    /// # Cost
    /// As for [`Self::solve_with`].
    fn solve(&self, exact: &[P]) -> (Vec<P>, Vec<f64>) {
        self.solve_with(|i| self.points[i].constant, exact)
    }

    /// [`Self::solve`] with `constant(i)` in place of the constant of the control point `i` of `points`: the same
    /// factorization for other held positions.
    ///
    /// # Preconditions
    /// `exact` has one point per sample of the design; `constant` gives a constant for every index of `points`.
    ///
    /// # Cost
    /// O(samples · (degree + 1)) for the right-hand sides, a solve of O(n · (degree + 1)) per coordinate for n free
    /// points of an open fit (one solve of all coordinates where coupled); allocations of the right-hand sides and the
    /// result.
    fn solve_with(&self, constant: impl Fn(usize) -> P, exact: &[P]) -> (Vec<P>, Vec<f64>) {
        assert_eq!(
            exact.len(),
            self.samples,
            "one exact point per sample of the least squares"
        );
        let Some(cholesky) = &self.cholesky else {
            return (Vec::new(), Vec::new());
        };
        let sides = if self.coupled { 1 } else { P::COORDINATES };
        let mut rhs = vec![Vector::zeros(self.unknowns); sides];
        let mut ends = self.ends.iter();
        let mut begin = 0;
        for (s, (&first, &point)) in self.firsts.iter().zip(exact).enumerate() {
            let values = &self.values[s * (self.degree + 1)..(s + 1) * (self.degree + 1)];
            let target = values
                .iter()
                .enumerate()
                .fold(point, |target, (r, &n)| target - constant(self.control(first, r)) * n);
            if self.coupled {
                for k in 0..P::COORDINATES {
                    let end = *ends.next().expect("a row per sample and coordinate");
                    for &(i, ci) in &self.entries[begin..end] {
                        rhs[0][i] += ci * target.coordinate(k);
                    }
                    begin = end;
                }
            } else {
                let end = *ends.next().expect("a row per sample");
                for &(i, ci) in &self.entries[begin..end] {
                    for (k, side) in rhs.iter_mut().enumerate() {
                        side[i] += ci * target.coordinate(k);
                    }
                }
                begin = end;
            }
        }
        let solved: Vec<Vector> = rhs.iter().map(|b| cholesky.solve(b)).collect();
        let mut c = vec![0.0; P::COORDINATES];
        let points = self
            .point_unknowns
            .iter()
            .map(|&u| {
                for (k, v) in c.iter_mut().enumerate() {
                    *v = if self.coupled { solved[0][u + k] } else { solved[k][u] };
                }
                P::from_coordinates(&c)
            })
            .collect();
        let lengths = self.length_unknowns.iter().map(|&u| solved[0][u]).collect();
        (points, lengths)
    }
}

/// The unknowns of coupled least squares over `points` with `free` free points and `lengths` lengths, ordered as they
/// first occur along the control points: per free point the first of its coordinates, which follow it, per length its
/// own; and their number.
///
/// # Preconditions
/// Every free point below `free` and every length below `lengths` occurs in `points`.
fn unknowns_along<P: FitPoint>(points: &[Affine<P>], free: usize, lengths: usize) -> (Vec<usize>, Vec<usize>, usize) {
    let (mut point_unknowns, mut length_unknowns) = (vec![None; free], vec![None; lengths]);
    let mut next = 0;
    for point in points {
        for &(i, _) in &point.terms {
            if point_unknowns[i].is_none() {
                point_unknowns[i] = Some(next);
                next += P::COORDINATES;
            }
        }
        for &(l, _) in &point.lengths {
            if length_unknowns[l].is_none() {
                length_unknowns[l] = Some(next);
                next += 1;
            }
        }
    }
    let placed = |unknowns: Vec<Option<usize>>| -> Vec<usize> {
        unknowns
            .into_iter()
            .map(|u| u.expect("every free point and every length of least squares belongs to a control point"))
            .collect()
    };
    (placed(point_unknowns), placed(length_unknowns), next)
}

/// The control points laid as `points` from the free points `solved` of a round of a fit, in their order.
///
/// # Preconditions
/// `solved` holds the free points of `points`.
///
/// # Cost
/// One affine combination per control point, one allocation.
fn laid_values<P: FitPoint>(points: &[Affine<P>], solved: &[P]) -> Vec<P> {
    points.iter().map(|p| p.value(solved, &[])).collect()
}

/// The point of the spline of a round of a fit at the parameter whose basis is `basis`, with its control points
/// `values` laid by [`laid_values`] from index −`offset` on: without building a [`Nurbs`], which would check its
/// regularity, for a fit that only measures it. One basis serves every spline over the same knots at its parameter.
///
/// # Preconditions
/// `basis` is that of the knots of the round at a parameter in their range.
///
/// # Cost
/// degree + 1 weighed points, no allocation.
fn spline_at<P: FitPoint>(basis: &Basis, values: &[P], offset: isize) -> P {
    (0..=FIT_DEGREE).fold(P::ZERO, |sum, r| {
        sum + values[(basis.first() + r as isize + offset) as usize] * basis.at(0, r)
    })
}

/// The knots of a round of a fit with its control points as affine combinations of the free ones, the offset of the
/// index of the first control point in them and the number of free ones.
type Laid<P> = (Arc<KnotVector>, Vec<Affine<P>>, isize, usize);

/// The control points a fit with held ends holds at each end ([`Nurbs::fit_with_ends`]): one for the point and one
/// for the first derivative there. Follows from the order of the derivative held.
const HELD_PER_END: usize = 2;

/// The breaks a fit starts from, out of the boundaries `spans` of the spans of what it fits: both ends of the range,
/// and every boundary between them but one that bounds a piece not longer than [`FIT_ACCURACY`] from the break before
/// it or to the end; that piece joins the span beside it. A range cut or computed elsewhere ends anywhere beside a
/// boundary. A piece within the accuracy holds nothing the fit could tell apart from the span beside it, while as a span
/// of its own it would have to be regular: exact points that come from an iteration are accurate only to a fraction of
/// the accuracy, and over such a piece they do not advance by more than they may miss.
///
/// # Parameters
/// - `spans`: the boundaries of the spans over the range, with its ends.
/// - `longer`: whether the piece between `spans[i]` and `spans[j]`, i < j, is longer than [`FIT_ACCURACY`], measured
///   as the fit measures its deviation.
///
/// # Returns
/// The indices in `spans` of the breaks, ascending, with the first and the last.
///
/// # Preconditions
/// `spans` ascends and holds at least two parameters.
///
/// # Cost
/// `longer` up to twice per inner boundary; one allocation.
///
/// # Examples
/// ```
/// use pm_geometry::fit_breaks;
/// use pm_numerics::FIT_ACCURACY;
///
/// // A curve of speed 1 whose range ends a ten-thousandth of the accuracy behind a boundary of its spans.
/// let spans = [0.0, 1.0, 2.0, 2.0 + 1e-4 * FIT_ACCURACY];
/// assert_eq!(fit_breaks(&spans, |i, j| spans[j] - spans[i] > FIT_ACCURACY), [0, 1, 3]);
/// ```
pub fn fit_breaks(spans: &[f64], longer: impl Fn(usize, usize) -> bool) -> Vec<usize> {
    assert!(
        spans.len() >= 2,
        "the spans of a range hold its two ends, got {spans:?}"
    );
    let end = spans.len() - 1;
    let mut breaks = Vec::with_capacity(spans.len());
    breaks.push(0);
    for b in 1..end {
        let last = *breaks.last().expect("the breaks start with the start of the range");
        if longer(last, b) && longer(b, end) {
            breaks.push(b);
        }
    }
    breaks.push(end);
    breaks
}

/// The breaks a fit starts from ([`fit_breaks`]), a piece measured by the exact points at its ends and its middle: it
/// is longer than the accuracy where, at one of the `N` places across it (one for a curve, several across a surface),
/// the point at its end or at its middle deviates from the one at its start by more than the accuracy. A point that
/// cannot be found keeps the break.
///
/// # Parameters
/// - `given`: per break the exact points across, empty where there is none.
/// - `exact`: the same at a parameter between two breaks.
/// - `deviation`: how far the second point lies from the first at the parameter of the first, as the fit measures.
/// - `accuracy`: the largest deviation the fit may have, in mm.
///
/// # Returns
/// The indices in `breaks` of the breaks kept, ascending, with the first and the last.
///
/// # Preconditions
/// `breaks` ascends and holds at least two parameters, `given` one entry for each.
///
/// # Cost
/// `exact` up to twice per inner break; one allocation.
fn breaks_apart<P: Copy, const N: usize>(
    breaks: &[f64],
    given: &[[Option<P>; N]],
    exact: impl Fn(f64) -> [Option<P>; N],
    deviation: impl Fn(f64, P, P) -> f64,
    accuracy: f64,
) -> Vec<usize> {
    assert_eq!(breaks.len(), given.len(), "the exact points of every break");
    let beyond = |a: f64, from: &[Option<P>; N], to: &[Option<P>; N]| {
        from.iter().zip(to).any(|(from, to)| match (from, to) {
            (Some(from), Some(to)) => {
                compare_exact(
                    deviation(a, *to, *from),
                    accuracy,
                    "a deviation against the accuracy of the fit, which is the decision: a piece within it holds \
                     nothing the fit could tell apart from the span beside it",
                ) == Ordering::Greater
            }
            _ => true,
        })
    };
    fit_breaks(breaks, |i, j| {
        let (a, b) = (breaks[i], breaks[j]);
        beyond(a, &given[i], &given[j]) || beyond(a, &given[i], &exact((a + b) / 2.0))
    })
}

/// How the control points of a fit hang on its knots.
#[derive(Clone, Copy, Debug)]
enum Layout<P> {
    /// Clamped knots, every control point free.
    Open,
    /// Clamped knots, the two control points at each end held so that the spline has the point and the first
    /// derivative there: per end, the start first, the point and the derivative ([`ended_points`]).
    Ended([[P; 2]; 2]),
    /// A periodic knot vector over one period, the control points running around and moving by the winding per
    /// period (see [`Nurbs::wound`]).
    Periodic(P),
}

/// The fit of [`Nurbs::fit_over`] and [`Nurbs::fit_with_ends`]: start knots at `breaks`
/// without one that bounds a piece within the accuracy ([`fit_breaks`]), laid out by `layout`, refined until it meets
/// [`FIT_ACCURACY`] with its free control points held by `hold`; with the largest deviation measured on the held
/// spline.
///
/// # Preconditions
/// `breaks` ascend (at least two).
///
/// # Errors
/// As for [`Nurbs::fit`].
fn refine<P: FitPoint>(
    breaks: Vec<f64>,
    layout: Layout<P>,
    batch: Option<&Batch<'_, P>>,
    hold: impl Fn(P) -> P,
    exact: impl Fn(f64) -> Result<P, SolveError>,
    deviation: impl Fn(f64, P, P) -> f64,
) -> Result<(Nurbs<P>, f64), SolveError> {
    Trace::span(Span::CurveFit, Module::Geometry, || {
        assert!(
            breaks.len() >= 2
                && breaks.windows(2).all(
                    |w| compare_exact(w[0], w[1], "breaks as given, checked as the precondition") == Ordering::Less
                ),
            "a fit needs ascending breaks, got {breaks:?}"
        );
        Trace::count(pm_trace::Counter::Fits, 1);
        // The start without a break that bounds a piece within the accuracy, measured as the fit measures.
        let given: Vec<P> = match batch {
            Some(many) => {
                let points = many(&breaks)?;
                assert_eq!(points.len(), breaks.len(), "one point per requested parameter");
                points
            }
            None => breaks.iter().map(|&t| exact(t)).collect::<Result<_, _>>()?,
        };
        let known: Vec<[Option<P>; 1]> = given.iter().map(|&p| [Some(p)]).collect();
        let kept = breaks_apart(&breaks, &known, |t| [exact(t).ok()], &deviation, FIT_ACCURACY);
        let breaks: Vec<f64> = kept.iter().map(|&i| breaks[i]).collect();
        let last = breaks.len() - 1;
        let mut places = Places {
            breaks: &breaks,
            exact,
            known: kept
                .iter()
                .enumerate()
                .map(|(k, &i)| (Place::start(k).key(), given[i]))
                .collect(),
        };
        let mut spans: Vec<Place> = (0..=last).map(Place::start).collect();
        let mut irregular = 0;
        loop {
            let n = spans.len() - 1;
            if n > FIT_MAX_SPANS {
                return Err(SolveError::NotConverged);
            }
            let ts: Vec<f64> = spans.iter().map(|&p| places.t(p)).collect();
            let laid = match layout {
                Layout::Open => open_points(&ts)?,
                Layout::Ended(ends) => ended_points(&ts, ends)?,
                Layout::Periodic(winding) => periodic_points(&ts, winding)?,
            };
            let Some((knots, points, offset, free)) = laid else {
                spans = Place::halved(&spans, |_| true);
                continue;
            };
            if let Some(many) = batch {
                places.fill(&spans, many)?;
            }
            let (mut sample_ts, mut samples) = (Vec::with_capacity(n * FIT_SAMPLES_PER_SPAN + 1), Vec::new());
            for p in sample_places(&spans) {
                sample_ts.push(places.t(p));
                samples.push(places.exact(p)?);
            }
            let design = Design::new(FIT_DEGREE, |t| knots.basis(t, 0), points, (offset, free, 0), &sample_ts)?;
            // Held before anything is measured, so that the deviation of the spline that is returned holds the move.
            let solved: Vec<P> = design.solve(&samples).0.into_iter().map(&hold).collect();
            let control: Vec<P> = laid_values(&design.points, &solved);
            let spline = match layout {
                Layout::Open | Layout::Ended(_) => Nurbs::new(Arc::clone(&knots), control.clone(), Vec::new()),
                Layout::Periodic(winding) => Nurbs::wound(Arc::clone(&knots), solved, Vec::new(), winding),
            };
            // A spline too coarse for a steep stretch can stand still between its knots although the curve never does:
            // no verdict on the curve yet, and its errors say where it is too coarse ([`FIT_IRREGULAR_HALVINGS`]).
            let spline = match spline {
                Ok(spline) => Some(spline),
                Err(NurbsError::Singular(_)) => None,
                Err(other) => return Err(refinement_failed(other)),
            };
            let mut errors = Vec::with_capacity(n);
            for w in spans.windows(2) {
                let mut worst: f64 = 0.0;
                for k in 0..FIT_SAMPLES_PER_SPAN {
                    let p = within(w[0], w[1], k, true);
                    let t = places.t(p);
                    let fitted = match &spline {
                        Some(spline) => spline.eval(t),
                        None => spline_at(&knots.basis(t, 0), &control, offset),
                    };
                    worst = larger_exact(
                        worst,
                        deviation(t, fitted, places.exact(p)?),
                        "deviations of one span, the largest of which is its error; a tie changes nothing",
                    );
                }
                errors.push(worst);
            }
            let error = largest_exact(
                errors.iter().copied(),
                0.0,
                "errors of the spans of one fit, the largest of which is its error; a tie changes nothing",
            );
            // The deviation against the accuracy of the fit is the decision, no measurement with a tolerance: a
            // deviation at the accuracy meets it, and the refinement has no third answer.
            let meets = |e: f64| {
                compare_exact(
                    e,
                    FIT_ACCURACY,
                    "a deviation against the accuracy of the fit, which is the decision: a deviation at it meets it",
                ) != Ordering::Greater
            };
            if meets(error) {
                match spline {
                    Some(spline) => return Ok((spline, error)),
                    // Accurate and still not regular: nothing says where, so every span is halved.
                    None if irregular < FIT_IRREGULAR_HALVINGS => {
                        irregular += 1;
                        spans = Place::halved(&spans, |_| true);
                        continue;
                    }
                    None => return Err(SolveError::NotConverged),
                }
            }
            irregular = 0;
            let closed = matches!(layout, Layout::Periodic(_));
            spans = Place::halved_where_missing(&spans, &breaks, closed, |span| !meets(errors[span]));
        }
    })
}

/// The failure of a refinement whose spline cannot be built: the halving brought two knots within the parameter
/// resolution ([`NurbsError::KnotsTooClose`]), or the least squares gave a spline that is not regular
/// ([`NurbsError::Singular`], at a standstill of the exact curve).
/// Both mean that the refinement does not reach [`FIT_ACCURACY`], [`SolveError::NotConverged`]. Every other [`NurbsError`] is a bug: a
/// fit builds ordered knots with admissible multiplicities and the corresponding number of control points.
///
/// # Preconditions
/// The error arises from a fit with valid control counts, degrees and multiplicities.
pub(crate) fn refinement_failed(error: NurbsError) -> SolveError {
    match error {
        NurbsError::KnotsTooClose(_) | NurbsError::Singular(_) => SolveError::NotConverged,
        other => panic!("a fit builds valid knots and control points, got {other:?}"),
    }
}

/// The clamped knot vector at the knots `ts` and its control points, all free.
///
/// # Errors
/// [`SolveError::NotConverged`] if two knots come within the parameter resolution.
fn open_points<P: FitPoint>(ts: &[f64]) -> Result<Option<Laid<P>>, SolveError> {
    let knots = Arc::new(KnotVector::clamped(FIT_DEGREE, ts).map_err(refinement_failed)?);
    let free = knots.count();
    let laid = (0..free).map(Affine::free).collect();
    Ok(Some((knots, laid, 0, free)))
}

/// The clamped knot vector at the knots `ts` and its control points, the two at each end held so that the spline
/// has the point and the first derivative `ends[0]` at its start and `ends[1]` at its end, the others free. A clamped
/// B-spline of degree p starts at its first control point with the derivative p / (t₁ − t₀) · (P₁ − P₀), t₁ the
/// first inner knot (the end of the range where there is none), and ends likewise: so P₀ = C(t₀) and
/// P₁ = C(t₀) + C′(t₀) · (t₁ − t₀) / p, and so at the end. A single span holds all four control points of the cubic,
/// which is the Hermite interpolant of the ends.
///
/// # Errors
/// [`SolveError::NotConverged`] if two knots come within the parameter resolution.
fn ended_points<P: FitPoint>(ts: &[f64], ends: [[P; 2]; 2]) -> Result<Option<Laid<P>>, SolveError> {
    let n = ts.len() - 1;
    let knots = Arc::new(KnotVector::clamped(FIT_DEGREE, ts).map_err(refinement_failed)?);
    let count = knots.count();
    let degree = FIT_DEGREE as f64;
    let [[start, start_derivative], [end, end_derivative]] = ends;
    let free = count - 2 * HELD_PER_END;
    let mut laid = Vec::with_capacity(count);
    laid.push(Affine::held(start));
    laid.push(Affine::held(start + start_derivative * ((ts[1] - ts[0]) / degree)));
    laid.extend((0..free).map(Affine::free));
    laid.push(Affine::held(end - end_derivative * ((ts[n] - ts[n - 1]) / degree)));
    laid.push(Affine::held(end));
    Ok(Some((knots, laid, 0, free)))
}

/// The periodic knot vector at the knots `ts` of one period and its control points: point i is the free point i
/// modulo N, moved by the winding times the number of periods i lies off; indices from −degree on, so the offset is
/// the degree. Empty while there are fewer knot intervals than a periodic cubic needs control points.
///
/// # Errors
/// [`SolveError::NotConverged`] if two knots come within the parameter resolution.
fn periodic_points<P: FitPoint>(ts: &[f64], winding: P) -> Result<Option<Laid<P>>, SolveError> {
    let n = ts.len() - 1;
    if n < FIT_DEGREE + 1 {
        return Ok(None);
    }
    let knots = Arc::new(KnotVector::new(FIT_DEGREE, ts.to_vec(), true).map_err(refinement_failed)?);
    let p = FIT_DEGREE as isize;
    let points = (-p..n as isize)
        .map(|i| Affine::free(i.rem_euclid(n as isize) as usize).shifted(winding * i.div_euclid(n as isize) as f64))
        .collect();
    Ok(Some((knots, points, p, n)))
}

impl<P: FitPoint> Nurbs<P> {
    /// The cubic B-spline of a fit to `exact` over the range of `breaks`, with clamped ends: start knots at the
    /// breaks, refined until `deviation(t, fitted, exact)` is at most [`FIT_ACCURACY`] at every place of measurement.
    /// With the largest deviation measured. E.g. the curve in the parameter plane of a surface on which a curve in
    /// space lies, measured in space. A break that bounds a piece whose exact points at its end or its middle deviate
    /// from the one at its start by no more than the accuracy is left out, the piece joins the span beside it
    /// ([`fit_breaks`]): the range of what is fitted may end anywhere beside a boundary of its spans.
    ///
    /// # Preconditions
    /// `breaks` ascend (at least two) and differ by more than the parameter resolution; `deviation(t, p, exact(t))`
    /// measures how far any point p lies from the exact point at t, also an exact point at another parameter.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`FIT_MAX_SPANS`] spans would be needed, if halving would bring two
    /// knots within the parameter resolution, as at a jump of `exact`, or if more than [`FIT_IRREGULAR_HALVINGS`]
    /// rounds in a row give a spline that meets the accuracy and is not regular, as at a standstill of `exact`. The
    /// error of `exact` where it fails; [`SolveError::Singular`] if the least squares have no unique solution.
    ///
    /// # Cost
    /// As for the fits of procedural geometry: a few rounds of the normal equations, `exact` at
    /// 2 · [`FIT_SAMPLES_PER_SPAN`] places per span, and at the middles of up to two pieces per inner break.
    pub fn fit(
        breaks: Vec<f64>,
        exact: impl Fn(f64) -> Result<P, SolveError>,
        deviation: impl Fn(f64, P, P) -> f64,
    ) -> Result<(Nurbs<P>, f64), SolveError> {
        Self::fit_over(breaks, None, |p| p, exact, deviation, None)
    }

    /// [`Nurbs::fit`] with the point and the first derivative of the spline held at both ends of the range of
    /// `breaks`: it starts and ends where the exact geometry does, with its derivatives there, and lies within
    /// [`FIT_ACCURACY`] of it between them. Where two fits of curves that join meet, they meet as the curves do, in
    /// their points and their tangents. The deviation is measured as for [`Nurbs::fit`]; at the ends it is 0.
    ///
    /// # Parameters
    /// - `breaks`: the start knots, ascending; the range of the fit is from the first to the last.
    /// - `ends`: the point and the first derivative by the parameter of the exact geometry at the start of the range,
    ///   then at its end.
    /// - `exact`: the exact point at a parameter of the range.
    /// - `deviation`: the deviation of a point of the spline from the exact one at a parameter, which the fit brings
    ///   within [`FIT_ACCURACY`].
    ///
    /// # Returns
    /// The cubic B-spline with clamped ends over the range of `breaks`, and the largest deviation measured.
    ///
    /// # Preconditions
    /// As for [`Nurbs::fit`]; `ends` are those of `exact`.
    ///
    /// # Errors
    /// As for [`Nurbs::fit`].
    ///
    /// # Cost
    /// As for [`Nurbs::fit`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurveEval, NurbsCurve};
    /// use pm_numerics::{FIT_ACCURACY, Vec3, cos, sin};
    ///
    /// // A quarter of the unit circle: the fit starts at (1, 0, 0) along y and ends at (0, 1, 0) along −x, exactly.
    /// let exact = |t: f64| Vec3::new(cos(t), sin(t), 0.0);
    /// let quarter = std::f64::consts::FRAC_PI_2;
    /// let ends = [[exact(0.0), Vec3::Y], [exact(quarter), -Vec3::X]];
    /// let (fit, error) = NurbsCurve::fit_with_ends(vec![0.0, quarter], ends, |t| Ok(exact(t)), |_, p, q| p.dist(q))
    ///     .expect("a smooth curve");
    /// assert!(error <= FIT_ACCURACY);
    /// assert!(fit.eval(0.0).dist(exact(0.0)) < 1e-15 && fit.derivative(quarter).dist(-Vec3::X) < 1e-14);
    /// ```
    pub fn fit_with_ends(
        breaks: Vec<f64>,
        ends: [[P; 2]; 2],
        exact: impl Fn(f64) -> Result<P, SolveError>,
        deviation: impl Fn(f64, P, P) -> f64,
    ) -> Result<(Nurbs<P>, f64), SolveError> {
        refine(breaks, Layout::Ended(ends), None, |p| p, exact, deviation)
    }

    /// The same for a closed curve over one period, the range of `breaks`: a periodic B-spline that moves by
    /// `winding` per period, so that exact(t + period) must be exact(t) + winding.
    ///
    /// # Preconditions
    /// As for [`Nurbs::fit`].
    ///
    /// # Errors
    /// As for [`Nurbs::fit`].
    pub fn fit_closed(
        breaks: Vec<f64>,
        winding: P,
        exact: impl Fn(f64) -> Result<P, SolveError>,
        deviation: impl Fn(f64, P, P) -> f64,
    ) -> Result<(Nurbs<P>, f64), SolveError> {
        Self::fit_over(breaks, Some(winding), |p| p, exact, deviation, None)
    }

    /// [`Nurbs::fit`], or with a `winding` [`Nurbs::fit_closed`], with every control point held by `hold` before the
    /// deviation is measured, e.g. into the domain of the surface in whose parameter plane the curve lies: the curve
    /// lies in the convex hull of its control points, so it stays where they are held, and the deviation measured, the
    /// error of the fit, holds the move. An optional batch computes the same points as `exact` in groups of new
    /// parameters for each round.
    ///
    /// # Preconditions
    /// As for [`Nurbs::fit`]; `hold` maps every point into a convex set and leaves the points of the set as they are,
    /// and `exact` gives points of the set; with a `winding` the set is unbounded along it, so that the points moved by
    /// it stay in the set.
    ///
    /// # Errors
    /// As for [`Nurbs::fit`].
    ///
    /// # Cost
    /// As for [`Nurbs::fit`], and `hold` per control point and round.
    pub(crate) fn fit_over(
        breaks: Vec<f64>,
        winding: Option<P>,
        hold: impl Fn(P) -> P,
        exact: impl Fn(f64) -> Result<P, SolveError>,
        deviation: impl Fn(f64, P, P) -> f64,
        batch: Option<&Batch<'_, P>>,
    ) -> Result<(Nurbs<P>, f64), SolveError> {
        let layout = winding.map_or(Layout::Open, Layout::Periodic);
        refine(breaks, layout, batch, hold, exact, deviation)
    }
}

/// How often in a row the error of a span may fail to fall when the span is halved before a refinement by halving
/// gives up there ([`Progress`]).
///
/// An interpolating fit whose pieces have degree p reduces the error at the middle of a halved span by 2^(p + 1) once
/// the span resolves the function (64 for the quintic pieces of a blend surface); even before, where the span is still
/// coarse, the error of a smooth function falls when its span shrinks. An error that does not fall over three halvings
/// in a row, while the span shrank eightfold, is no error of the interpolation but the noise of the exact points, e.g.
/// the cross sections of a blend beside a fold of its centre path, where the system is so badly conditioned that Newton
/// leaves them scattered by about the accuracy of the fit: no refinement goes below it. A slow but steady convergence
/// at a singular end (the error of √(u* − u) falls by √2 per halving) still falls in every halving.
pub const FIT_STALLED_HALVINGS: usize = 3;

/// How many rounds in a row a refinement goes on over a spline that meets the accuracy and is not regular, halving
/// every span, as no error says where it is too coarse, before it gives up.
///
/// A spline too coarse for a steep stretch can stand still between its knots although the curve never does. The curve
/// of a rim on a round whose ball pivots about it, with u moving thousands of times as fast as the parameter of the
/// rim, can be irregular once at a coarse number of spans and meet the accuracy later. So can one with a span only a
/// little longer than the accuracy beside long ones, which passes the points of the short span with the errors of the
/// long ones and turns there by their ratio to its length. While such a spline misses the accuracy it is refined where
/// it does, as a regular one: the errors of the long spans fall, and the short one, whose halves would turn as much,
/// stays whole. Only a real standstill of the exact curve stays irregular beyond that. Three, as for a stall of a
/// refinement ([`FIT_STALLED_HALVINGS`]): the spans have shrunk eightfold by then.
pub const FIT_IRREGULAR_HALVINGS: usize = 3;

/// The progress of a refinement by halving, per span: the error each span had when it was measured last, inherited by
/// both halves of a span that was halved, how often in a row the error did not fall from one halving to the next, and
/// whether it was turned down for something else than its error.
///
/// Invariant: one entry per span of the refinement, in order; a span that was not halved starts afresh (no error
/// before, no stall, not turned down). Established by [`Progress::new`] and kept by [`Progress::halved`], called with
/// every halving.
pub struct Progress {
    spans: Vec<Halved>,
}

/// What a span takes over from the span it was halved from.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Halved {
    /// The error measured before the last halving, ∞ at the start.
    error: f64,
    /// The number of halvings in a row whose error did not fall.
    stalls: usize,
    /// Whether it was turned down although its error was negligible ([`Progress::idles`]).
    idle: bool,
}

impl Halved {
    /// A span nothing is known of.
    const AFRESH: Halved = Halved {
        error: f64::INFINITY,
        stalls: 0,
        idle: false,
    };
}

impl Progress {
    /// The progress at the start of a refinement over `spans` spans: nothing measured.
    ///
    /// # Cost
    /// One allocation of `spans` entries.
    pub fn new(spans: usize) -> Progress {
        Progress {
            spans: vec![Halved::AFRESH; spans],
        }
    }

    /// Records the error of span i measured in this round and whether the refinement has stalled there: the error did
    /// not fall below the one of the span it was halved from in [`FIT_STALLED_HALVINGS`] halvings in a row. Asked once
    /// per span and round, before [`Progress::halved`].
    ///
    /// # Preconditions
    /// i is a span of the refinement.
    ///
    /// # Cost
    /// O(1).
    pub fn stalled(&mut self, i: usize, error: f64) -> bool {
        let span = &mut self.spans[i];
        // Errors of one fit at places of the same refinement: a tie is no progress, which is what is counted.
        let falls = compare_exact(
            error,
            span.error,
            "errors of one refinement compared for its progress: a tie is no progress",
        ) == Ordering::Less;
        span.stalls = if falls { 0 } else { span.stalls + 1 };
        span.error = error;
        span.stalls >= FIT_STALLED_HALVINGS
    }

    /// Records that span i was turned down in this round although its error is negligible, and whether the span it was
    /// halved from was, too: halving brings the error down and nothing else, so what turns the span down stays. The
    /// first time it is halved once more, as the one place where its error is measured can be a chance zero of it.
    /// Asked at most once per span and round, before [`Progress::halved`].
    ///
    /// # Preconditions
    /// i is a span of the refinement.
    ///
    /// # Cost
    /// O(1).
    pub fn idles(&mut self, i: usize) -> bool {
        std::mem::replace(&mut self.spans[i].idle, true)
    }

    /// Follows a halving ([`Place::halved`]) in which the spans with `split` were halved: both halves inherit what is
    /// known of their span, every other span starts afresh.
    ///
    /// # Preconditions
    /// `split` has one entry per span.
    ///
    /// # Cost
    /// One allocation of the new spans.
    pub fn halved(&mut self, split: &[bool]) {
        assert_eq!(split.len(), self.spans.len(), "one decision per span of the refinement");
        let mut next = Vec::with_capacity(2 * self.spans.len());
        for (&entry, &halved) in self.spans.iter().zip(split) {
            if halved {
                next.extend([entry, entry]);
            } else {
                next.push(Halved::AFRESH);
            }
        }
        self.spans = next;
    }
}

/// The most patches (pairs of a span in u and a span in v) of a fit of a surface. Guards against endless refinement
/// where a fit does not converge, and bounds its memory: the exact points of a round, about 4 ·
/// [`FIT_SAMPLES_PER_SPAN`]² per patch at 24 bytes, with those of the round before while they are taken over, stay
/// below 256 MB. Sized by the largest smooth case:
/// a face of a blend about a circular edge at the edge of the model space needs about half of [`FIT_MAX_SPANS`] spans
/// along the edge (see there) and a few dozen across, the arc of its section; the limit leaves twice that as reserve.
pub const FIT_MAX_PATCHES: usize = 1 << 16;

/// The places of the samples of a round of a fit along one direction: [`FIT_SAMPLES_PER_SPAN`] per span from its start
/// ([`within`]), and the end of the last span.
///
/// # Preconditions
/// `spans` holds at least two places.
fn sample_places(spans: &[Place]) -> Vec<Place> {
    let mut places = Vec::with_capacity((spans.len() - 1) * FIT_SAMPLES_PER_SPAN + 1);
    for w in spans.windows(2) {
        places.extend((0..FIT_SAMPLES_PER_SPAN).map(|k| within(w[0], w[1], k, false)));
    }
    places.push(spans[spans.len() - 1]);
    places
}

/// The places of a round of a fit of a surface along one direction, in ascending order: the sample of index m
/// ([`sample_places`]) at 2m, and the place between it and the next sample ([`within`] by half a step) at 2m + 1.
///
/// # Preconditions
/// `spans` holds at least two places.
///
/// # Cost
/// One allocation of 2 · [`FIT_SAMPLES_PER_SPAN`] places per span.
fn round_places(spans: &[Place]) -> Vec<Place> {
    let mut places = Vec::with_capacity(2 * (spans.len() - 1) * FIT_SAMPLES_PER_SPAN + 1);
    for w in spans.windows(2) {
        for k in 0..FIT_SAMPLES_PER_SPAN {
            places.extend([within(w[0], w[1], k, false), within(w[0], w[1], k, true)]);
        }
    }
    places.push(spans[spans.len() - 1]);
    places
}

/// The exact points of a round of a fit of a surface at every pair of its places ([`round_places`] in u and in v):
/// the samples, the places between them and the places between them in both directions, which the least squares and
/// the measurement of the round read.
///
/// Invariant: `points` holds `exact` at (`u[i]`, `v[j]`) at i · `v.len()` + j. Established by [`ExactGrid::of`].
struct ExactGrid {
    /// The places in u.
    u: Vec<Place>,
    /// The places in v.
    v: Vec<Place>,
    /// The exact points, row by row in u.
    points: Vec<Vec3>,
}

impl ExactGrid {
    /// The grid of no place, before the first round.
    const EMPTY: ExactGrid = ExactGrid {
        u: Vec::new(),
        v: Vec::new(),
        points: Vec::new(),
    };

    /// The exact points at every pair of the places `u` and `v`: taken from the grid of the round before, `previous`,
    /// where it holds both places, else `exact` at their parameters between the breaks (u by `breaks.0`, v by
    /// `breaks.1`), row by row in u. A place of a halved span is a sample of the next round, and a span not halved keeps
    /// its places, so every exact point is computed once over all rounds.
    ///
    /// # Preconditions
    /// `u` and `v` ascend, as the places of a round do.
    ///
    /// # Errors
    /// The error of `exact` at the first pair, row by row, where it fails.
    ///
    /// # Cost
    /// `exact` per new pair; one allocation of the points.
    fn of(
        u: Vec<Place>,
        v: Vec<Place>,
        breaks: (&[f64], &[f64]),
        previous: &ExactGrid,
        exact: &impl Fn(f64, f64) -> Result<Vec3, SolveError>,
    ) -> Result<ExactGrid, SolveError> {
        let (old_u, old_v) = (Place::matched(&u, &previous.u), Place::matched(&v, &previous.v));
        let tv: Vec<f64> = v.iter().map(|p| p.t(breaks.1)).collect();
        let mut points = Vec::with_capacity(u.len() * v.len());
        for (place, &old_i) in u.iter().zip(&old_u) {
            let tu = place.t(breaks.0);
            for (&t, &old_j) in tv.iter().zip(&old_v) {
                points.push(match (old_i, old_j) {
                    (Some(i), Some(j)) => previous.at(i, j),
                    _ => exact(tu, t)?,
                });
            }
        }
        Ok(ExactGrid { u, v, points })
    }

    /// The exact point at (`u[i]`, `v[j]`).
    fn at(&self, i: usize, j: usize) -> Vec3 {
        self.points[i * self.v.len() + j]
    }
}

/// The knots and control points of one direction of a round of a fit of a surface, open or periodic without a winding
/// (a closed surface returns to its points), as [`open_points`] and [`periodic_points`] lay them.
///
/// # Errors
/// As for [`open_points`].
fn laid_direction(ts: &[f64], closed: bool) -> Result<Option<Laid<Vec3>>, SolveError> {
    if closed {
        periodic_points(ts, Vec3::ZERO)
    } else {
        open_points(ts)
    }
}

/// The breaks a fit of a surface over the spans `breaks` starts from along one direction, `exact` its points at a
/// parameter along it at the places across, for a fit within `accuracy` ([`breaks_apart`]).
///
/// # Preconditions
/// `breaks` ascends and holds at least two parameters.
///
/// # Cost
/// Nothing without an inner break; otherwise `exact` once per break and up to twice per inner one.
fn surface_breaks<const N: usize>(
    breaks: Vec<f64>,
    accuracy: f64,
    exact: impl Fn(f64) -> [Option<Vec3>; N],
) -> Vec<f64> {
    if breaks.len() == 2 {
        return breaks;
    }
    let given: Vec<[Option<Vec3>; N]> = breaks.iter().map(|&t| exact(t)).collect();
    let kept = breaks_apart(&breaks, &given, &exact, |_, a, b| a.dist(b), accuracy);
    kept.into_iter().map(|i| breaks[i]).collect()
}

impl NurbsSurface {
    /// The bicubic B-spline surface of a fit to `exact` over the rectangle of `u_breaks` × `v_breaks`, with clamped or
    /// (per direction where `closed`) periodic knots: start knots at the breaks, refined until the surface deviates
    /// from `exact` in space by at most [`FIT_ACCURACY`] at every place of measurement. With the largest deviation
    /// measured. E.g. a procedural surface written to a file that has no form for it.
    ///
    /// The fit is the tensor product of the fit of curves ([`Nurbs::fit`]): on a grid of [`FIT_SAMPLES_PER_SPAN`]
    /// places per span in each direction, the least squares of the whole grid separate into a fit of every row of
    /// samples along u, then of every column of the control points found along v, each with the normal equations of
    /// the curves. The deviation of a patch is measured at the places between the samples along u (at the samples in
    /// v), along v, and between them in both directions. Where a patch misses the accuracy, its span is halved in the
    /// direction that misses half of it: along u where the rows of the samples deviate from `exact` between their
    /// places, along v where the columns deviate from the rows fitted between theirs. The fit deviates by at most the
    /// sum of both (the basis functions in u sum to 1), so one of them misses half the accuracy, or both are halved.
    /// The knots are simple, so that the surface is C2 as every NURBS of the kernel ([`KnotVector`]).
    ///
    /// Every break becomes a knot, however near it lies to the next: a caller sets two close together where the surface
    /// turns sharply between them. Breaks from the spans of what is fitted over a range that may end anywhere beside a
    /// boundary of them go to [`NurbsSurface::fit_over_spans`], and a fit that needs another accuracy to
    /// [`NurbsSurface::fit_within`].
    ///
    /// # Parameters
    /// - `u_breaks`: where the fit starts its knots in u, e.g. the spans of the surface; their range is the range of
    ///   the fit in u, one period if u is closed.
    /// - `v_breaks`: the same in v.
    /// - `closed`: per direction (u, v), whether the range is one period of `exact`, which then repeats: exact(u +
    ///   period, v) = exact(u, v) for a closed u.
    /// - `exact`: the point of the surface fitted at (u, v); called once per place of a sample or a measurement.
    ///
    /// # Returns
    /// The surface over the rectangle, with the parameters of `exact`, and the largest deviation measured.
    ///
    /// # Preconditions
    /// The breaks of each direction ascend (at least two) and differ by more than the parameter resolution.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`FIT_MAX_SPANS`] spans in a direction or [`FIT_MAX_PATCHES`] patches
    /// would be needed, if halving would bring two knots within the parameter resolution, or if more than
    /// [`FIT_IRREGULAR_HALVINGS`] rounds in a row give a surface whose rows and columns meet the accuracy and which is
    /// not regular, e.g. at a pole of `exact`, which a net without a side of one point only comes close to; the error
    /// of `exact` where it fails; [`SolveError::Singular`] if the least squares have no unique solution.
    ///
    /// # Cost
    /// Per round `exact` at about 4 · [`FIT_SAMPLES_PER_SPAN`]² places per patch (each once over all rounds), the
    /// normal equations decomposed once along u and once along v, one solve along u per row of samples and one along
    /// v per column of control points, and the surface at 3 · [`FIT_SAMPLES_PER_SPAN`]² places per patch on grids of
    /// its parameters ([`NurbsSurface::grid`]), a basis per parameter.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{NurbsSurface, SurfaceEval};
    /// use pm_numerics::{FIT_ACCURACY, Vec3, cos, sin};
    ///
    /// // A saddle with a wave across it: no polynomial, fitted to the accuracy.
    /// let saddle = |u: f64, v: f64| Ok(Vec3::new(u, v, u * u - v * v + 0.1 * sin(3.0 * u) * cos(2.0 * v)));
    /// let (fitted, error) =
    ///     NurbsSurface::fit(vec![-1.0, 0.0, 1.0], vec![-1.0, 1.0], [false; 2], saddle).expect("a smooth surface");
    /// assert!(error <= FIT_ACCURACY);
    /// let exact = saddle(0.3, -0.7).expect("everywhere");
    /// assert!(fitted.eval(0.3, -0.7).dist(exact) < 2.0 * FIT_ACCURACY);
    /// ```
    pub fn fit(
        u_breaks: Vec<f64>,
        v_breaks: Vec<f64>,
        closed: [bool; 2],
        exact: impl Fn(f64, f64) -> Result<Vec3, SolveError>,
    ) -> Result<(NurbsSurface, f64), SolveError> {
        NurbsSurface::fit_within(u_breaks, v_breaks, closed, FIT_ACCURACY, exact)
    }

    /// The surface of [`NurbsSurface::fit`] that deviates from `exact` by at most `accuracy` at every place of
    /// measurement, and by at most [`FIT_BETWEEN_PLACES`] times that between them.
    ///
    /// The error of a span falls with the fourth power of its width where the fourth derivatives of `exact` are bounded
    /// on it, and only with the second power where the second derivatives jump inside, as those of the offset of a
    /// bicubic surface do at each of its knots: there ten times the accuracy takes three times as many knots around
    /// every jump, and the knots of the one direction multiply with those of the other. A caller that needs no more
    /// than the linear resolution asks for no more.
    ///
    /// # Parameters
    /// - `u_breaks`, `v_breaks`, `closed`, `exact`: as in [`NurbsSurface::fit`].
    /// - `accuracy`: the largest deviation at the places of measurement, in mm.
    ///
    /// # Returns
    /// As [`NurbsSurface::fit`].
    ///
    /// # Preconditions
    /// Those of [`NurbsSurface::fit`]; `accuracy` is positive.
    ///
    /// # Errors
    /// Those of [`NurbsSurface::fit`].
    ///
    /// # Cost
    /// That of [`NurbsSurface::fit`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NurbsSurface;
    /// use pm_numerics::{FIT_ACCURACY, LINEAR_RESOLUTION, Vec3, cos, sin};
    ///
    /// let tube = |u: f64, v: f64| Ok(Vec3::new(10.0 * cos(u), 10.0 * sin(u), v));
    /// let within = |accuracy: f64| {
    ///     NurbsSurface::fit_within(vec![0.0, 1.5], vec![0.0, 1.0], [false; 2], accuracy, tube).expect("smooth")
    /// };
    /// let ((fine, _), (coarse, error)) = (within(FIT_ACCURACY), within(LINEAR_RESOLUTION));
    /// assert!(error <= LINEAR_RESOLUTION);
    /// assert!(coarse.u_knots().count() < fine.u_knots().count());
    /// ```
    pub fn fit_within(
        u_breaks: Vec<f64>,
        v_breaks: Vec<f64>,
        closed: [bool; 2],
        accuracy: f64,
        exact: impl Fn(f64, f64) -> Result<Vec3, SolveError>,
    ) -> Result<(NurbsSurface, f64), SolveError> {
        assert!(
            compare_exact(accuracy, 0.0, "an accuracy as given, checked as the precondition") == Ordering::Greater,
            "a fit needs a positive accuracy, got {accuracy}"
        );
        Trace::span(Span::SurfaceFit, Module::Geometry, || {
            for breaks in [&u_breaks, &v_breaks] {
                assert!(
                    breaks.len() >= 2
                        && breaks.windows(2).all(|w| {
                            compare_exact(w[0], w[1], "breaks as given, checked as the precondition") == Ordering::Less
                        }),
                    "a fit needs ascending breaks, got {breaks:?}"
                );
            }
            Trace::count(pm_trace::Counter::Fits, 1);
            // The exact points of the last round, which the next takes over at the places it shares with it.
            let mut known = ExactGrid::EMPTY;
            let start = |breaks: &[f64]| -> Vec<Place> { (0..breaks.len()).map(Place::start).collect() };
            let (mut us, mut vs) = (start(&u_breaks), start(&v_breaks));
            let mut irregular = 0;
            // Place m of the samples of a direction is place 2m of the round, the place after it between the samples
            // 2m + 1 ([`round_places`]).
            let (sample, between) = (|m: usize| 2 * m, |m: usize| 2 * m + 1);
            loop {
                let (nu, nv) = (us.len() - 1, vs.len() - 1);
                if nu > FIT_MAX_SPANS || nv > FIT_MAX_SPANS || nu * nv > FIT_MAX_PATCHES {
                    return Err(SolveError::NotConverged);
                }
                let tu: Vec<f64> = us.iter().map(|p| p.t(&u_breaks)).collect();
                let tv: Vec<f64> = vs.iter().map(|p| p.t(&v_breaks)).collect();
                let (Some(along_u), Some(along_v)) = (laid_direction(&tu, closed[0])?, laid_direction(&tv, closed[1])?)
                else {
                    // A periodic direction with fewer intervals than its control points need: more of them, in both.
                    us = Place::halved(&us, |_| true);
                    vs = Place::halved(&vs, |_| true);
                    continue;
                };
                let (u_knots, u_points, u_offset, u_free) = along_u;
                let (v_knots, v_points, v_offset, v_free) = along_v;
                let grid = ExactGrid::of(
                    round_places(&us),
                    round_places(&vs),
                    (&u_breaks, &v_breaks),
                    &known,
                    &exact,
                )?;
                // The parameters of the places of the round in each direction: of the samples, with the end of the last
                // span, and between them.
                let parameters = |places: &[Place], breaks: &[f64], of: fn(usize) -> usize, count: usize| -> Vec<f64> {
                    (0..count).map(|m| places[of(m)].t(breaks)).collect()
                };
                let (u_samples, v_samples) = (nu * FIT_SAMPLES_PER_SPAN + 1, nv * FIT_SAMPLES_PER_SPAN + 1);
                let (u_between, v_between) = (u_samples - 1, v_samples - 1);
                let tu_samples = parameters(&grid.u, &u_breaks, sample, u_samples);
                let tu_between = parameters(&grid.u, &u_breaks, between, u_between);
                let tv_samples = parameters(&grid.v, &v_breaks, sample, v_samples);
                let tv_between = parameters(&grid.v, &v_breaks, between, v_between);
                // Every row fitted along u, all with one least squares: at the samples in v, for the columns, and
                // between them, for the deviation of the columns.
                let rows_along_u = Design::new(
                    FIT_DEGREE,
                    |t| u_knots.basis(t, 0),
                    u_points,
                    (u_offset, u_free, 0),
                    &tu_samples,
                )?;
                let row_at = |j: usize| -> Vec<Vec3> {
                    let exact: Vec<Vec3> = (0..u_samples).map(|m| grid.at(sample(m), j)).collect();
                    rows_along_u.solve(&exact).0
                };
                let rows: Vec<Vec<Vec3>> = (0..v_samples).map(|m| row_at(sample(m))).collect();
                let rows_between: Vec<Vec<Vec3>> = (0..v_between).map(|m| row_at(between(m))).collect();
                // Every column of the control points of the rows fitted along v, all with one least squares.
                let columns_along_v = Design::new(
                    FIT_DEGREE,
                    |t| v_knots.basis(t, 0),
                    v_points,
                    (v_offset, v_free, 0),
                    &tv_samples,
                )?;
                let columns: Vec<Vec<Vec3>> = (0..u_free)
                    .map(|i| {
                        let points: Vec<Vec3> = rows.iter().map(|row| row[i]).collect();
                        columns_along_v.solve(&points).0
                    })
                    .collect();
                // How far each direction alone misses: per span in u the rows between their places, per span in v the
                // columns against the rows fitted between their places. The fit deviates from `exact` by at most the
                // sum of both, as the basis functions in u sum to 1 and are not negative.
                let laid_rows: Vec<(usize, Vec<Vec3>)> = rows
                    .iter()
                    .enumerate()
                    .map(|(m, row)| (sample(m), laid_values(&rows_along_u.points, row)))
                    .chain(
                        rows_between
                            .iter()
                            .enumerate()
                            .map(|(m, row)| (between(m), laid_values(&rows_along_u.points, row))),
                    )
                    .collect();
                let mut along_u = vec![0.0; nu];
                for (m, &t) in tu_between.iter().enumerate() {
                    let (i, basis) = (m / FIT_SAMPLES_PER_SPAN, u_knots.basis(t, 0));
                    for (j, row) in &laid_rows {
                        along_u[i] = larger_exact(
                            along_u[i],
                            spline_at(&basis, row, u_offset).dist(grid.at(between(m), *j)),
                            "deviations of the rows in one span, the largest of which is its error; a tie changes \
                             nothing",
                        );
                    }
                }
                let laid_columns: Vec<Vec<Vec3>> = columns
                    .iter()
                    .map(|column| laid_values(&columns_along_v.points, column))
                    .collect();
                let mut along_v = vec![0.0; nv];
                for (m, (&t, row)) in tv_between.iter().zip(&rows_between).enumerate() {
                    let (j, basis) = (m / FIT_SAMPLES_PER_SPAN, v_knots.basis(t, 0));
                    for (column, &exact) in laid_columns.iter().zip(row) {
                        along_v[j] = larger_exact(
                            along_v[j],
                            spline_at(&basis, column, v_offset).dist(exact),
                            "deviations of the columns in one span, the largest of which is its error; a tie changes \
                             nothing",
                        );
                    }
                }
                // The error of the patch is at most the sum of the errors along u and along v: at least one of them
                // misses half the accuracy, unless both lie just below it.
                let misses = |e: f64| {
                    compare_exact(
                        e,
                        accuracy / 2.0,
                        "the error along one direction against half the accuracy of the fit, which decides the \
                         direction refined: at it the direction is refined",
                    ) != Ordering::Less
                };
                let points = columns.into_iter().flatten().collect();
                let surface = match NurbsSurface::new(u_knots, v_knots, points, Vec::new()) {
                    Ok(surface) => surface,
                    // As for a curve: a net too coarse for a steep stretch, no verdict yet, refined where its rows and
                    // columns miss ([`FIT_IRREGULAR_HALVINGS`]).
                    Err(NurbsError::Singular(_)) => {
                        if along_u.iter().chain(&along_v).any(|&e| misses(e)) {
                            irregular = 0;
                            us = Place::halved_where_missing(&us, &u_breaks, closed[0], |i| misses(along_u[i]));
                            vs = Place::halved_where_missing(&vs, &v_breaks, closed[1], |j| misses(along_v[j]));
                        } else if irregular < FIT_IRREGULAR_HALVINGS {
                            irregular += 1;
                            us = Place::halved(&us, |_| true);
                            vs = Place::halved(&vs, |_| true);
                        } else {
                            return Err(SolveError::NotConverged);
                        }
                        known = grid;
                        continue;
                    }
                    Err(other) => return Err(refinement_failed(other)),
                };
                irregular = 0;
                // As for a curve: the deviation against the accuracy of the fit is the decision.
                let meets = |e: f64| {
                    compare_exact(
                        e,
                        accuracy,
                        "a deviation against the accuracy of the fit, which is the decision: a deviation at it meets \
                         it",
                    ) != Ordering::Greater
                };
                // The deviation of every patch from `exact` at its places between the samples along u (at the samples
                // in v), along v, and between them in both directions: the surface on three grids of its parameters.
                // The sample at the end of the last span starts no patch.
                let mut patches = vec![0.0; nu * nv];
                let (u_starts, v_starts) = (&tu_samples[..u_between], &tv_samples[..v_between]);
                for (us_of, u_place, vs_of, v_place) in [
                    (
                        &tu_between[..],
                        between as fn(usize) -> usize,
                        v_starts,
                        sample as fn(usize) -> usize,
                    ),
                    (u_starts, sample, &tv_between[..], between),
                    (&tu_between[..], between, &tv_between[..], between),
                ] {
                    surface.grid(us_of, vs_of, 0).for_each(|a, b, at| {
                        let patch = &mut patches[a / FIT_SAMPLES_PER_SPAN * nv + b / FIT_SAMPLES_PER_SPAN];
                        *patch = larger_exact(
                            *patch,
                            at.at(0, 0).dist(grid.at(u_place(a), v_place(b))),
                            "deviations of one patch, the largest of which is its error; a tie changes nothing",
                        );
                    });
                }
                let (mut split_u, mut split_v) = (vec![false; nu], vec![false; nv]);
                let mut error: f64 = 0.0;
                for i in 0..nu {
                    for j in 0..nv {
                        let patch = patches[i * nv + j];
                        error = larger_exact(
                            error,
                            patch,
                            "errors of the patches of one fit, the largest of which is its error; a tie changes \
                             nothing",
                        );
                        if !meets(patch) {
                            let (u_misses, v_misses) = (misses(along_u[i]), misses(along_v[j]));
                            split_u[i] |= u_misses || !v_misses;
                            split_v[j] |= v_misses || !u_misses;
                        }
                    }
                }
                if meets(error) {
                    return Ok((surface, error));
                }
                known = grid;
                us = Place::halved_where_missing(&us, &u_breaks, closed[0], |i| split_u[i]);
                vs = Place::halved_where_missing(&vs, &v_breaks, closed[1], |j| split_v[j]);
            }
        })
    }

    /// The surface of [`NurbsSurface::fit_within`] over the spans of what is fitted, from a range that may end anywhere beside
    /// a boundary of them: a break that bounds a piece within the accuracy, at both sides of the rectangle and in the
    /// middle between them, is left out and the piece joins the span beside it ([`fit_breaks`]), as in a fit of a
    /// curve. On a piece of no length no refinement converges.
    ///
    /// # Parameters
    /// - `u_spans`: the boundaries of the spans in u, the first and the last the ends of the range.
    /// - `v_spans`: the same in v.
    /// - `closed`, `accuracy`, `exact`: as in [`NurbsSurface::fit_within`].
    ///
    /// # Returns
    /// As [`NurbsSurface::fit`].
    ///
    /// # Preconditions
    /// Those of [`NurbsSurface::fit_within`], with the spans as the breaks.
    ///
    /// # Errors
    /// Those of [`NurbsSurface::fit`].
    ///
    /// # Cost
    /// That of [`NurbsSurface::fit`]; before it, in a direction with inner boundaries, `exact` three times per boundary
    /// and up to six times per inner one.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{NurbsSurface, SurfaceEval};
    /// use pm_numerics::{FIT_ACCURACY, Vec3};
    /// // The range begins a rounding before a boundary of the spans.
    /// let tube = |u: f64, v: f64| Ok(Vec3::new(pm_numerics::cos(u), pm_numerics::sin(u), v));
    /// let (fitted, deviation) =
    ///     NurbsSurface::fit_over_spans(vec![0.0, 1e-12, 1.0], vec![0.0, 1.0], [false; 2], FIT_ACCURACY, tube)
    ///         .expect("smooth");
    /// assert!(deviation <= FIT_ACCURACY);
    /// assert!(fitted.eval(0.5, 0.5).dist(tube(0.5, 0.5).expect("everywhere")) <= 2.0 * FIT_ACCURACY);
    /// ```
    pub fn fit_over_spans(
        u_spans: Vec<f64>,
        v_spans: Vec<f64>,
        closed: [bool; 2],
        accuracy: f64,
        exact: impl Fn(f64, f64) -> Result<Vec3, SolveError>,
    ) -> Result<(NurbsSurface, f64), SolveError> {
        let across = |spans: &[f64]| {
            let (lo, hi) = (spans[0], spans[spans.len() - 1]);
            [lo, (lo + hi) / 2.0, hi]
        };
        let (over_u, over_v) = (across(&u_spans), across(&v_spans));
        let u_breaks = surface_breaks(u_spans, accuracy, |u| over_v.map(|v| exact(u, v).ok()));
        let v_breaks = surface_breaks(v_spans, accuracy, |v| over_u.map(|u| exact(u, v).ok()));
        NurbsSurface::fit_within(u_breaks, v_breaks, closed, accuracy, exact)
    }
}

/// How a control point of B-spline data fitted by least squares with a fixed layout is laid
/// ([`SplineData::least_squares`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ControlLaying {
    /// Free: the least squares place it.
    Free,
    /// Held at the point.
    Held(Vec3),
    /// On the line from the control point `of` along `direction`, at a length the least squares find: the second
    /// control point of a curve whose tangent at its end is held.
    Along {
        /// The control point it lies on the line from; itself free or held.
        of: usize,
        /// The direction of the line.
        direction: Vec3,
    },
}

impl SplineData {
    /// The B-spline data of `degree` over `knots` (open or `periodic`) whose control points lie as `layings` say and
    /// that come nearest to the points `exact` at the parameters `ts` by least squares: the sum of the squared
    /// distances is least over the free points and the lengths. With the lengths the control points laid along a
    /// direction have, in the order of their control points.
    ///
    /// The fit of a fixed layout: one solve, no refinement. The knots may have inner knots of a multiplicity up to the
    /// degree (a corner whose control point is held, the simple knots of a quadratic); the data are held as their
    /// pieces ([`SplineData::chain`]).
    ///
    /// # Parameters
    /// - `degree`: the degree.
    /// - `knots`: as for [`SplineData::new`].
    /// - `periodic`: whether the knots are one period of a closed curve.
    /// - `layings`: one per control point; a control point laid along a direction lies on the line from one that is
    ///   free or held.
    /// - `ts`: the parameters of the samples, in the range of the knots.
    /// - `exact`: the point of every sample.
    ///
    /// # Returns
    /// The data, without weights, and the length of every control point laid along a direction.
    ///
    /// # Errors
    /// [`SolveError::Singular`] if the least squares have no unique solution: too few samples for the free control
    /// points, e.g. a span without a sample.
    ///
    /// # Preconditions
    /// The knots and the number of `layings` satisfy the invariant of [`SplineData`]; `ts` and `exact` have one entry
    /// per sample; a laying along a direction names a control point that is free or held.
    ///
    /// # Cost
    /// One least squares within the band ([`FIT_SAMPLES_PER_SPAN`] and the module): O(m · (p + 1)²) for m samples
    /// and degree p, O(n · (p + 1)²) for n control points; with lengths every coordinate is an unknown of its own, the
    /// band three times as wide.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ControlLaying, SplineData};
    /// use pm_numerics::Vec3;
    ///
    /// // A quadratic Bézier span through the parabola y = x² over [−1, 1], its ends held: the middle point is found.
    /// let ts: Vec<f64> = (0..=8).map(|i| f64::from(i) / 8.0).collect();
    /// let exact: Vec<Vec3> = ts.iter().map(|&t| Vec3::new(2.0 * t - 1.0, (2.0 * t - 1.0).powi(2), 0.0)).collect();
    /// let layings = [
    ///     ControlLaying::Held(Vec3::new(-1.0, 1.0, 0.0)),
    ///     ControlLaying::Free,
    ///     ControlLaying::Held(Vec3::new(1.0, 1.0, 0.0)),
    /// ];
    /// let (data, _) =
    ///     SplineData::least_squares(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false, &layings, &ts, &exact)
    ///         .expect("enough samples");
    /// assert!(data.points()[1].dist(Vec3::new(0.0, -1.0, 0.0)) < 1e-12);
    /// ```
    pub fn least_squares(
        degree: usize,
        knots: Vec<f64>,
        periodic: bool,
        layings: &[ControlLaying],
        ts: &[f64],
        exact: &[Vec3],
    ) -> Result<(SplineData, Vec<f64>), SolveError> {
        assert_eq!(ts.len(), exact.len(), "one exact point per sample");
        Ok(SplineProjection::new(degree, knots, periodic, layings, ts)?.solve(exact))
    }
}

/// The factored normal equations for samples of one spline space. The knots,
/// sample parameters, free indices and directions are fixed by [`Self::new`].
/// Moving a held point changes the right hand sides, including those of any
/// controls constrained to lines through that point ([`Self::solve_points_held`]).
pub struct SplineProjection {
    layout: SplineData,
    design: Design<Vec3>,
    /// Indices in the original order, before repeating controls.
    held: Vec<usize>,
    /// Pairs of a constrained control and the control its line passes through.
    along: Vec<(usize, usize)>,
}

impl SplineProjection {
    /// Factors one layout of [`SplineData::least_squares`] for repeated solves.
    ///
    /// # Parameters
    /// - `degree`, `knots` and `periodic` specify the basis as in [`SplineData::new`].
    /// - `layings` specify each control and the initial positions of held controls.
    /// - `ts` are the fixed sample parameters.
    ///
    /// # Returns
    /// A projection reusable for any number of rows with the same constraints.
    ///
    /// # Preconditions
    /// The basis and control count are valid, the samples lie in its domain
    /// and each constrained line starts at a free or held control.
    ///
    /// # Errors
    /// [`SolveError::Singular`] if the samples do not determine the unknowns.
    ///
    /// # Cost
    /// The factorization cost of [`SplineData::least_squares`] once. For an
    /// open spline of fixed degree and local constraints, linear storage in
    /// samples and controls.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ControlLaying, SplineProjection};
    /// let fit = SplineProjection::new(1, vec![0., 0., 1., 1.], false,
    ///     &[ControlLaying::Free; 2], &[0., 1.]).expect("two distinct samples");
    /// ```
    pub fn new(
        degree: usize,
        knots: Vec<f64>,
        periodic: bool,
        layings: &[ControlLaying],
        ts: &[f64],
    ) -> Result<Self, SolveError> {
        let n = layings.len();
        // The data with every point at the origin, which checks the knots and gives their basis.
        let layout = SplineData::new(degree, knots, periodic, vec![Vec3::ZERO; n], Vec::new());
        let (mut free, mut lengths) = (0, 0);
        let mut laid: Vec<Affine<Vec3>> = Vec::with_capacity(n);
        let mut held = Vec::new();
        let mut along = Vec::new();
        for (i, laying) in layings.iter().enumerate() {
            laid.push(match *laying {
                ControlLaying::Free => {
                    free += 1;
                    Affine::free(free - 1)
                }
                ControlLaying::Held(point) => {
                    held.push(i);
                    Affine::held(point)
                }
                // Laid once the point it lies along is.
                ControlLaying::Along { .. } => Affine::held(Vec3::ZERO),
            });
        }
        for (i, laying) in layings.iter().enumerate() {
            if let ControlLaying::Along { of, direction } = *laying {
                assert!(
                    !matches!(layings[of], ControlLaying::Along { .. }),
                    "a control point lies along a direction from one that is free or held"
                );
                laid[i] = laid[of].along(lengths, direction);
                lengths += 1;
                along.push((i, of));
            }
        }
        // The unrolled basis starts before control zero on a ring.
        if periodic {
            laid.extend_from_within(n - degree..);
            laid.rotate_right(degree);
        }
        let design = Design::new(degree, |t| layout.unrolled_basis(t, 0), laid, (0, free, lengths), ts)?;
        Ok(Self {
            layout,
            design,
            held,
            along,
        })
    }

    /// Projects one row with the held positions of the layings given to [`Self::new`].
    ///
    /// # Parameters
    /// - `exact` supplies one point per sample in the order given to [`Self::new`].
    ///
    /// # Returns
    /// The least-squares spline and the signed lengths in control order.
    ///
    /// # Preconditions
    /// The sample count must match and every point must be finite.
    ///
    /// # Errors
    /// None. Construction checked the rank of the system.
    ///
    /// # Cost
    /// The right hand sides and substitutions cost linear work and storage
    /// for fixed degree, open knots and local constraints.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ControlLaying, SplineProjection};
    /// use pm_numerics::Vec3;
    /// let fit = SplineProjection::new(1, vec![0., 0., 1., 1.], false,
    ///     &[ControlLaying::Free; 2], &[0., 1.]).expect("linear basis");
    /// for end in [Vec3::X, Vec3::Y] {
    ///     let (line, lengths) = fit.solve(&[Vec3::ZERO, end]);
    ///     assert_eq!(line.points()[1], end);
    ///     assert!(lengths.is_empty());
    /// }
    /// ```
    pub fn solve(&self, exact: &[Vec3]) -> (SplineData, Vec<f64>) {
        let (points, lengths) = self.solve_points(exact);
        let data = self
            .layout
            .with_points(points, Vec::new())
            .expect("data without weights have no weight to refuse");
        (data, lengths)
    }

    /// The control points and signed lengths of [`Self::solve`] on the
    /// existing basis. Rows of a tensor product can share the knot vector.
    ///
    /// # Preconditions
    /// `exact` contains one finite point per sample in the order of [`Self::new`].
    ///
    /// # Errors
    /// None. Construction checked the rank of the system.
    ///
    /// # Cost
    /// As [`Self::solve`] without copying the knots.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ControlLaying, SplineProjection};
    /// use pm_numerics::Vec3;
    /// let fit = SplineProjection::new(1, vec![0., 0., 1., 1.], false,
    ///     &[ControlLaying::Free; 2], &[0., 1.]).expect("linear basis");
    /// let row = [Vec3::Y, Vec3::X];
    /// assert_eq!(fit.solve_points(&row).0, row);
    /// ```
    pub fn solve_points(&self, exact: &[Vec3]) -> (Vec<Vec3>, Vec<f64>) {
        let offset = self.design.points.len() - self.layout.points().len();
        self.solve_points_held(|i| self.design.points[offset + i].constant, exact)
    }

    /// [`Self::solve_points`] with the held control points at `position`: the same factorization for held positions
    /// that differ from row to row, a control constrained to a line through a held one moved along with it. The
    /// projection itself is not changed, so rows with their own held positions may be solved side by side.
    ///
    /// # Parameters
    /// - `position` supplies the point at each held index in the original control order. Each such index is visited
    ///   once, in ascending order, even on a periodic spline.
    /// - `exact` supplies one point per sample in the order given to [`Self::new`].
    ///
    /// # Preconditions
    /// The sample count must match and every point, supplied or exact, must be finite.
    ///
    /// # Cost
    /// That of [`Self::solve_points`], plus linear work and one allocation in the controls for their positions.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ControlLaying, SplineProjection};
    /// use pm_numerics::Vec3;
    /// let fit = SplineProjection::new(1, vec![0., 0., 1., 1.], false,
    ///     &[ControlLaying::Held(Vec3::ZERO), ControlLaying::Free], &[1.]).expect("one free point");
    /// assert_eq!(fit.solve_points_held(|_| Vec3::Y, &[Vec3::X]).0, [Vec3::Y, Vec3::X]);
    /// ```
    pub fn solve_points_held(&self, mut position: impl FnMut(usize) -> Vec3, exact: &[Vec3]) -> (Vec<Vec3>, Vec<f64>) {
        let n = self.layout.points().len();
        let offset = self.design.points.len() - n;
        let mut constants: Vec<Vec3> = self.design.points.iter().map(|p| p.constant).collect();
        let (prefix, laid) = constants.split_at_mut(offset);
        for &i in &self.held {
            laid[i] = position(i);
        }
        for &(i, of) in &self.along {
            laid[i] = laid[of];
        }
        // The periodic prefix repeats the last controls.
        for (i, p) in prefix.iter_mut().enumerate() {
            *p = laid[n - self.layout.degree() + i];
        }
        let (solved, lengths) = self.design.solve_with(|i| constants[i], exact);
        let points = self.design.points[offset..]
            .iter()
            .zip(&constants[offset..])
            .map(|(p, &constant)| p.value_at(constant, &solved, &lengths))
            .collect();
        (points, lengths)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, TAU};

    use pm_numerics::{LINEAR_RESOLUTION, atan2, cos, sin};

    use super::*;
    use crate::eval::{CurveEval, SurfaceEval};

    #[test]
    fn the_breaks_of_a_fit_are_the_spans_without_one_that_bounds_a_piece_within_the_accuracy() {
        // Along a curve of speed 2.
        let breaks = |spans: &[f64]| -> Vec<f64> {
            let longer = |i: usize, j: usize| 2.0 * (spans[j] - spans[i]) > FIT_ACCURACY;
            fit_breaks(spans, longer).into_iter().map(|i| spans[i]).collect()
        };
        let short = 0.4 * FIT_ACCURACY;
        // The spans themselves where every piece is longer, also by little.
        for spans in [vec![0.0, 1.0], vec![0.0, 1.0, 2.0], vec![0.0, 0.6 * FIT_ACCURACY, 1.0]] {
            assert_eq!(breaks(&spans), spans);
        }
        // Behind the start, before the end, at both, and between two boundaries, of which the first stays.
        assert_eq!(breaks(&[-short, 0.0, 1.0]), [-short, 1.0]);
        assert_eq!(breaks(&[0.0, 1.0, 1.0 + short]), [0.0, 1.0 + short]);
        assert_eq!(
            breaks(&[-short, 0.0, 1.0, 2.0, 2.0 + short]),
            [-short, 1.0, 2.0 + short]
        );
        assert_eq!(breaks(&[0.0, 1.0, 1.0 + short, 2.0]), [0.0, 1.0, 2.0]);
        // Short pieces in a row count from the break that stays, so that they do not add up unseen.
        assert_eq!(
            breaks(&[0.0, 1.0, 1.0 + short, 1.0 + 2.0 * short, 2.0]),
            [0.0, 1.0, 1.0 + 2.0 * short, 2.0]
        );
        // The range stays as it is, however short.
        assert_eq!(breaks(&[0.0, short]), [0.0, short]);
    }

    /// A helix of radius 5 and pitch 3.
    fn helix(t: f64) -> Vec3 {
        Vec3::new(5.0 * cos(t), 5.0 * sin(t), 3.0 * t / TAU)
    }

    /// The same spline: equal knots and control points, and the same deviation.
    fn assert_same_fit<P: FitPoint + PartialEq + std::fmt::Debug>(
        special: Result<(Nurbs<P>, f64), SolveError>,
        general: Result<(Nurbs<P>, f64), SolveError>,
    ) {
        let ((special, a), (general, b)) = (special.expect("a smooth curve"), general.expect("a smooth curve"));
        assert!(a <= FIT_ACCURACY, "{a}");
        assert_eq!(a, b);
        assert_eq!(special.knots().knots(), general.knots().knots());
        assert_eq!(special.knots().is_periodic(), general.knots().is_periodic());
        assert_eq!(special.points(), general.points());
    }

    #[test]
    fn a_fit_leaves_out_a_break_that_bounds_a_piece_within_its_accuracy() {
        // The helix runs at a speed of about 5: a tenth of the accuracy along it is a short piece, three times the
        // accuracy a long one. The fit from breaks with a short piece is the fit from the breaks without it.
        let short = 0.02 * FIT_ACCURACY;
        let quarter = TAU / 4.0;
        let open = |extra: &[f64], without: &[f64]| {
            let mut with: Vec<f64> = breaks(4, TAU).into_iter().filter(|t| !without.contains(t)).collect();
            with.extend_from_slice(extra);
            with.sort_by(f64::total_cmp);
            with
        };
        for (special, general) in [
            // The range ends beyond a break, starts before one, or a break lies beside another inside it.
            (open(&[TAU + short], &[]), open(&[TAU + short], &[TAU])),
            (open(&[-short], &[]), open(&[-short], &[0.0])),
            (open(&[quarter + short], &[]), open(&[], &[])),
        ] {
            assert_same_fit(
                Nurbs::fit(special.clone(), |t| Ok(helix(t)), distance),
                Nurbs::fit(general.clone(), |t| Ok(helix(t)), distance),
            );
            let derivative = |t: f64| Vec3::new(-5.0 * sin(t), 5.0 * cos(t), 3.0 / TAU);
            let (t0, t1) = (special[0], special[special.len() - 1]);
            let ends = [[helix(t0), derivative(t0)], [helix(t1), derivative(t1)]];
            assert_same_fit(
                Nurbs::fit_with_ends(special, ends, |t| Ok(helix(t)), distance),
                Nurbs::fit_with_ends(general, ends, |t| Ok(helix(t)), distance),
            );
        }
        // Closed: a break just after the start of the period, or just before its end.
        let plane = |t: f64| Vec2::new(t, 3.0 * t / TAU + 0.4 * sin(2.0 * t));
        let winding = plane(TAU) - plane(0.0);
        let measure = |_: f64, f: Vec2, e: Vec2| (f - e).length();
        for extra in [short, TAU - short] {
            let mut special = breaks(4, TAU);
            special.push(extra);
            special.sort_by(f64::total_cmp);
            assert_same_fit(
                Nurbs::fit_closed(special, winding, |t| Ok(plane(t)), measure),
                Nurbs::fit_closed(breaks(4, TAU), winding, |t| Ok(plane(t)), measure),
            );
        }
    }

    #[test]
    fn a_fit_keeps_a_break_that_bounds_a_piece_longer_than_its_accuracy_or_one_that_comes_back() {
        // Three times the accuracy along the helix beyond its last break: the break stays a knot.
        let long = 0.6 * FIT_ACCURACY;
        let mut beyond = breaks(4, TAU);
        beyond.push(TAU + long);
        let (fit, error) = Nurbs::fit(beyond, |t| Ok(helix(t)), distance).expect("a smooth curve");
        assert!(error <= FIT_ACCURACY, "{error}");
        assert!(fit.knots().knots().contains(&TAU), "{:?}", fit.knots().knots());
        // A whole circle ends where it starts, but its middle lies across it: the break after it stays.
        let circle = |t: f64| Ok(Vec3::new(cos(t), sin(t), 0.0));
        let (fit, error) = Nurbs::fit(vec![0.0, TAU, TAU + 1.0], circle, distance).expect("a smooth curve");
        assert!(error <= FIT_ACCURACY, "{error}");
        assert!(fit.knots().knots().contains(&TAU), "{:?}", fit.knots().knots());
    }

    #[test]
    fn a_spline_too_coarse_to_be_regular_is_refined_as_any_other() {
        // A hairpin passed fast at its middle and slowly at its ends: the spline over the first breaks stands still
        // where its overshoots turn back, while the curve moves everywhere.
        let hairpin = |t: f64| {
            let s = atan2(400.0 * (t - 0.5), 1.0);
            Ok(Vec3::new(s, s * s, 0.0))
        };
        let (fitted, error) = Nurbs::fit(vec![0.0, 0.25, 0.5, 0.75, 1.0], hairpin, distance).expect("converges");
        assert!(error <= FIT_ACCURACY, "{error}");
        for k in 0..=1000 {
            let t = f64::from(k) / 1000.0;
            let exact = hairpin(t).expect("everywhere");
            assert!(fitted.eval(t).dist(exact) <= 10.0 * FIT_ACCURACY, "at {t}");
        }
    }

    fn distance(_: f64, f: Vec3, e: Vec3) -> f64 {
        f.dist(e)
    }

    fn breaks(n: usize, t1: f64) -> Vec<f64> {
        (0..=n).map(|i| t1 * i as f64 / n as f64).collect()
    }

    #[test]
    fn a_fit_across_a_jump_does_not_converge() {
        // A jump at an irrational place: the spans around it are halved until their knots come within the parameter
        // resolution, which the knot vector refuses.
        let jump = |t: f64| Ok(Vec2::new(t, if t < FRAC_1_SQRT_2 { 0.0 } else { 1.0 }));
        let fit = Nurbs::fit(breaks(4, 1.0), jump, |_, f: Vec2, e: Vec2| (f - e).length());
        assert_eq!(fit.map(|(_, error)| error), Err(SolveError::NotConverged));
    }

    #[test]
    fn a_fit_with_a_break_a_little_before_its_end_meets_the_accuracy_with_a_regular_spline() {
        // A circle of radius 50 over a radian and a little more, with a boundary of its spans at the radian: the piece
        // beyond it is a few accuracies to a few thousand long, the first span 50 mm.
        let circle = |t: f64| Vec3::new(50.0 * cos(t), 50.0 * sin(t), 0.0);
        for beyond in [4e-8, 1e-7, 1e-6, 1e-4] {
            for breaks in [
                vec![0.0, 1.0, 1.0 + beyond],
                vec![-beyond, 0.0, 1.0],
                vec![0.0, 0.5, 0.5 + beyond, 1.0],
            ] {
                let (c, error) = Nurbs::fit(breaks.clone(), |t| Ok(circle(t)), distance).expect("a smooth curve");
                assert!(error <= FIT_ACCURACY, "{breaks:?}");
                for (a, b) in breaks.windows(2).map(|w| (w[0], w[1])) {
                    for i in 0..=10 {
                        let t = a + (b - a) * f64::from(i) / 10.0;
                        assert!(c.eval(t).dist(circle(t)) < FIT_TRUE_ACCURACY, "{breaks:?} at {t}");
                        // The tangent runs along that of the circle also within the short piece.
                        let along = Vec3::new(-sin(t), cos(t), 0.0).dot(c.derivative(t)) / 50.0;
                        assert!((along - 1.0).abs() < 0.5, "{breaks:?} at {t}: {along}");
                    }
                }
            }
        }
    }

    #[test]
    fn a_fit_at_a_standstill_does_not_converge() {
        // A cusp: the curve stands still at an irrational place and turns back there.
        let cusp = |t: f64| {
            let s = t - FRAC_1_SQRT_2;
            Ok(Vec2::new(s * s, s * s * s))
        };
        let fit = Nurbs::fit(breaks(4, 1.0), cusp, |_, f: Vec2, e: Vec2| (f - e).length());
        assert_eq!(fit.map(|(_, error)| error), Err(SolveError::NotConverged));
    }

    #[test]
    fn a_fit_of_a_surface_with_a_break_a_little_before_its_border_meets_the_accuracy_with_a_regular_net() {
        // A cylinder of radius 50 that bulges along its axis, over a radian and 20 mm and a little more of either: the
        // pieces beyond the boundaries of the spans are from a few accuracies to a few hundred long.
        let bulged = |u: f64, v: f64| {
            let radius = 50.0 + 0.01 * v * v;
            Vec3::new(radius * cos(u), radius * sin(u), v)
        };
        for beyond in [4e-8, 1e-6] {
            let long = 50.0 * beyond;
            for (us, vs) in [
                (vec![0.0, 1.0, 1.0 + beyond], vec![0.0, 20.0]),
                (vec![0.0, 1.0], vec![-long, 0.0, 20.0]),
                (vec![-beyond, 0.0, 1.0], vec![0.0, 20.0, 20.0 + long]),
            ] {
                let (s, error) = NurbsSurface::fit(us.clone(), vs.clone(), [false; 2], |u, v| Ok(bulged(u, v)))
                    .expect("a smooth surface");
                assert!(error <= FIT_ACCURACY, "{us:?} × {vs:?}");
                let (u, v) = (us[us.len() - 1], vs[0]);
                assert!(s.eval(u, v).dist(bulged(u, v)) < FIT_TRUE_ACCURACY, "{us:?} × {vs:?}");
                assert!(
                    s.normal(u, v).dot(Vec3::new(cos(u), sin(u), 0.0)) > 0.9,
                    "{us:?} × {vs:?}"
                );
            }
        }
    }

    #[test]
    fn a_fit_of_a_whole_turn_and_a_little_more_refines_the_turn_and_not_the_little() {
        // A pipe that bulges along its axis, over a turn and a piece of 2e-6 mm or 5e-5 mm beyond it: the turn is one
        // coarse span, and the net turns back in the short one until the turn meets the accuracy. Halving every span
        // would keep the ratio of their lengths, and the net would turn back round after round. A piece of 2e-9 mm is
        // shorter than the accuracy, so that the fit could not tell its direction, and joins the turn.
        for (radius, beyond) in [(200.0, 1e-8), (2.0, 1e-9), (50.0, 1e-6)] {
            let bulged = |u: f64, v: f64| {
                let r = radius + 0.01 * v * v;
                Vec3::new(r * cos(u), r * sin(u), v)
            };
            for us in [vec![0.0, TAU, TAU + beyond], vec![-beyond, 0.0, TAU]] {
                let exact = |u: f64, v: f64| Ok(bulged(u, v));
                let (s, error) =
                    NurbsSurface::fit_over_spans(us.clone(), vec![0.0, 20.0], [false; 2], FIT_ACCURACY, exact)
                        .expect("a smooth surface");
                assert!(error <= FIT_ACCURACY, "{us:?}");
                for u in [us[0], 1.0, us[1], us[2]] {
                    assert!(s.eval(u, 7.0).dist(bulged(u, 7.0)) < FIT_TRUE_ACCURACY, "{us:?} at {u}");
                    let outward = Vec3::new(cos(u), sin(u), 0.0);
                    assert!(s.normal(u, 7.0).dot(outward) > 0.9, "{us:?} at {u}");
                }
            }
        }
    }

    #[test]
    fn a_spline_a_refinement_cannot_build_is_no_convergence() {
        assert_eq!(
            refinement_failed(NurbsError::KnotsTooClose(3)),
            SolveError::NotConverged
        );
        assert_eq!(
            refinement_failed(NurbsError::Singular(Vec2::ZERO)),
            SolveError::NotConverged
        );
    }

    #[test]
    #[should_panic(expected = "valid knots and control points")]
    fn other_errors_of_a_refinement_are_bugs() {
        refinement_failed(NurbsError::Weight(0));
    }

    #[test]
    fn an_open_fit_meets_the_accuracy() {
        let (c, error) = Nurbs::fit(breaks(6, TAU), |t| Ok(helix(t)), distance).expect("a smooth curve");
        assert!(error <= FIT_ACCURACY);
        assert!(!c.knots().is_periodic());
        for i in 0..=50 {
            let t = TAU * i as f64 / 50.0;
            assert!(c.eval(t).dist(helix(t)) < 2.0 * FIT_ACCURACY, "at {t}");
        }
    }

    #[test]
    fn a_fit_with_held_ends_meets_the_accuracy_as_the_open_fit_and_has_the_ends_of_the_curve() {
        // The helix with its ends held, against the open fit with free ends (the general case): both within the
        // accuracy between the ends, the held one with the point and the first derivative of the helix at both ends.
        let derivative = |t: f64| Vec3::new(-5.0 * sin(t), 5.0 * cos(t), 3.0 / TAU);
        let ends = [[helix(0.0), derivative(0.0)], [helix(TAU), derivative(TAU)]];
        let (held, error) =
            Nurbs::fit_with_ends(breaks(6, TAU), ends, |t| Ok(helix(t)), distance).expect("a smooth curve");
        let (free, free_error) = Nurbs::fit(breaks(6, TAU), |t| Ok(helix(t)), distance).expect("a smooth curve");
        assert!(error <= FIT_ACCURACY && free_error <= FIT_ACCURACY);
        assert!(!held.knots().is_periodic() && held.knots().range() == (0.0, TAU));
        for i in 0..=50 {
            let t = TAU * i as f64 / 50.0;
            assert!(held.eval(t).dist(helix(t)) < 2.0 * FIT_ACCURACY, "at {t}");
            assert!(held.eval(t).dist(free.eval(t)) < 4.0 * FIT_ACCURACY, "at {t}");
        }
        for t in [0.0, TAU] {
            assert!(held.eval(t).dist(helix(t)) < 1e-13, "at {t}");
            assert!(held.derivative(t).dist(derivative(t)) < 1e-12, "at {t}");
        }
    }

    #[test]
    fn a_cubic_with_held_ends_over_one_span_is_its_own_fit() {
        // Every control point of a single span is held: the spline is the Hermite cubic of the ends, which a cubic is.
        let cubic = |t: f64| Vec3::new(t, t * t - 2.0 * t, 0.5 * t * t * t);
        let slope = |t: f64| Vec3::new(1.0, 2.0 * t - 2.0, 1.5 * t * t);
        let (fit, error) = Nurbs::fit_with_ends(
            vec![-1.0, 2.0],
            [[cubic(-1.0), slope(-1.0)], [cubic(2.0), slope(2.0)]],
            |t| Ok(cubic(t)),
            distance,
        )
        .expect("a cubic");
        assert!(
            error < 1e-13 && fit.points().len() == 4,
            "{error}, {} points",
            fit.points().len()
        );
        for t in [-1.0, -0.3, 0.5, 2.0] {
            assert!(fit.eval(t).dist(cubic(t)) < 1e-13, "at {t}");
        }
    }

    /// Places per span at which a test measures the true deviation: enough to meet every extremum of the error.
    const DENSE_PLACES: usize = 32;

    #[test]
    fn the_deviation_between_the_places_stays_within_the_true_accuracy() {
        // A curve of varying curvature and a quarter of a circle, as curves in parameter planes run.
        let curves: [fn(f64) -> Vec2; 2] = [
            |t| Vec2::new(t, sin(3.0 * t) + 0.3 * cos(7.0 * t)),
            |t| Vec2::new(5.0 * cos(t), 5.0 * sin(t)),
        ];
        for curve in curves {
            let (fit, measured) =
                Nurbs::<Vec2>::fit(vec![0.0, 0.5, 1.0, 1.5], |t| Ok(curve(t)), |_, a, b| (a - b).length())
                    .expect("a smooth curve");
            assert!(measured <= FIT_ACCURACY, "{measured}");
            for span in fit.spans(0.0, 1.5).windows(2) {
                for k in 0..DENSE_PLACES {
                    let t = span[0] + (span[1] - span[0]) * (k as f64 + 0.5) / DENSE_PLACES as f64;
                    let deviation = (fit.eval(t) - curve(t)).length();
                    assert!(deviation <= FIT_TRUE_ACCURACY, "{deviation} at {t}");
                    assert!(deviation < LINEAR_RESOLUTION);
                }
            }
        }
    }

    #[test]
    fn a_fit_held_in_a_half_plane_stays_in_it_and_held_by_nothing_is_the_fit() {
        // A curve that starts on the line x = 0 running along it: the unheld cubic starts beyond it by its error. Held
        // in x ≥ 0, every control point lies there and the error measured on the held spline meets the accuracy. The
        // general case held by the identity is the fit, open and closed: the same knots and points within the accuracy
        // of the fit, both errors within it.
        let along = |t: f64| Vec2::new(1.0 - cos(t), 0.3 + 0.2 * t);
        let measure = |_: f64, f: Vec2, e: Vec2| (f - e).length();
        let half_plane = |p: Vec2| Vec2::new(p.x.max(0.0), p.y);
        let (held, error) =
            Nurbs::fit_over(breaks(2, 1.0), None, half_plane, |t| Ok(along(t)), measure, None).expect("smooth");
        assert!(error <= FIT_ACCURACY, "{error}");
        assert!(held.points().iter().all(|p| p.x >= 0.0), "{:?}", held.points());
        let (free, _) = Nurbs::fit(breaks(2, 1.0), |t| Ok(along(t)), measure).expect("smooth");
        assert!(
            free.points().iter().any(|p| p.x < 0.0),
            "the case holds a point: {:?}",
            free.points()
        );
        // The special case: a hold that moves no point, here into x ≥ −100, gives the fit, open and
        // closed (with the winding along x, along which the half plane has no end).
        let same_fit = |a: Result<(Nurbs<Vec2>, f64), SolveError>, b: Result<(Nurbs<Vec2>, f64), SolveError>| {
            let ((a, ea), (b, eb)) = (a.expect("smooth"), b.expect("smooth"));
            assert!(ea <= FIT_ACCURACY && eb <= FIT_ACCURACY, "the errors {ea} and {eb}");
            let (ka, kb) = (a.knots(), b.knots());
            assert_eq!(
                (ka.degree(), ka.is_periodic(), ka.knots().len()),
                (kb.degree(), kb.is_periodic(), kb.knots().len())
            );
            for (x, y) in ka.knots().iter().zip(kb.knots()) {
                assert!(pm_numerics::same_parameter(*x, *y), "the knot {x} against {y}");
            }
            assert_eq!(a.points().len(), b.points().len(), "the control points");
            for (p, q) in a.points().iter().zip(b.points()) {
                assert!(
                    (*p - *q).length() <= FIT_ACCURACY,
                    "the control point {p:?} against {q:?}"
                );
            }
        };
        let far = |p: Vec2| Vec2::new(p.x.max(-100.0), p.y);
        same_fit(
            Nurbs::fit_over(breaks(2, 1.0), None, far, |t| Ok(along(t)), measure, None),
            Nurbs::fit(breaks(2, 1.0), |t| Ok(along(t)), measure),
        );
        let plane = |t: f64| Vec2::new(t, 0.4 * sin(2.0 * t));
        let winding = Vec2::new(TAU, 0.0);
        let below = |p: Vec2| Vec2::new(p.x, p.y.max(-100.0));
        same_fit(
            Nurbs::fit_over(breaks(4, TAU), Some(winding), below, |t| Ok(plane(t)), measure, None),
            Nurbs::fit_closed(breaks(4, TAU), winding, |t| Ok(plane(t)), measure),
        );
    }

    #[test]
    fn a_closed_curve_is_fitted_periodic_with_its_winding() {
        // The angle and the height of the helix as a curve in a plane: it winds by (2π, 3) per period.
        let plane = |t: f64| Vec2::new(t, 3.0 * t / TAU + 0.4 * sin(2.0 * t));
        let winding = plane(TAU) - plane(0.0);
        let measure = |_: f64, f: Vec2, e: Vec2| (f - e).length();
        let (c, error) = Nurbs::fit_closed(breaks(4, TAU), winding, |t| Ok(plane(t)), measure).expect("smooth");
        assert!(c.knots().is_periodic());
        assert!(error <= FIT_ACCURACY);
        for i in -20..=60 {
            let t = TAU * i as f64 / 40.0;
            assert!((c.eval(t) - plane(t)).length() < 2.0 * FIT_ACCURACY, "at {t}");
        }
        let (open, error) = Nurbs::fit(breaks(3, 2.0), |t| Ok(plane(t)), measure).expect("smooth");
        assert!(!open.knots().is_periodic() && error <= FIT_ACCURACY);
        assert!((open.eval(1.3) - plane(1.3)).length() < 2.0 * FIT_ACCURACY);
    }

    #[test]
    #[should_panic(expected = "the places of a refinement are not empty")]
    fn halving_no_places_is_a_violated_precondition() {
        let _ = Place::halved(&[], |_| true);
    }

    #[test]
    fn the_middle_of_two_places_is_dyadic_and_halves_their_span() {
        let breaks = [0.0, 1.0, 3.0];
        let (a, b) = (Place::start(0), Place::start(1));
        let m = a.middle(b);
        assert_eq!(m.t(&breaks), 0.5);
        assert_eq!(m.middle(b).t(&breaks), 0.75);
        assert_eq!(b.middle(Place::start(2)).t(&breaks), 2.0);
        assert_eq!(Place::halved(&[a, b], |_| true), vec![a, m, b]);
        assert_eq!(Place::halved(&[a, b], |_| false), vec![a, b]);
    }

    #[test]
    fn a_narrow_span_waits_for_the_wide_ones_beside_it_that_miss() {
        let widths = |breaks: &[f64], closed: bool, misses: &[bool]| {
            let spans: Vec<Place> = (0..breaks.len()).map(Place::start).collect();
            let next = Place::halved_where_missing(&spans, breaks, closed, |span| misses[span]);
            next.windows(2)
                .map(|w| w[1].t(breaks) - w[0].t(breaks))
                .collect::<Vec<_>>()
        };
        // Beside a span four times as wide it waits, on either side, unless that one meets the accuracy.
        assert_eq!(widths(&[0.0, 4.0, 5.0], false, &[true, true]), [2.0, 2.0, 1.0]);
        assert_eq!(widths(&[0.0, 1.0, 5.0], false, &[true, true]), [1.0, 2.0, 2.0]);
        assert_eq!(widths(&[0.0, 4.0, 5.0], false, &[false, true]), [4.0, 0.5, 0.5]);
        // Beside one twice as wide it does not wait.
        assert_eq!(widths(&[0.0, 2.0, 3.0], false, &[true, true]), [1.0, 1.0, 0.5, 0.5]);
        // One that waits does not hold up a narrower one beside it for good: the widest is always halved.
        assert_eq!(
            widths(&[0.0, 16.0, 20.0, 21.0], false, &[true; 3]),
            [8.0, 8.0, 4.0, 1.0]
        );
        // The first and the last span lie side by side in a closed direction only.
        assert_eq!(
            widths(&[0.0, 1.0, 2.0, 6.0], true, &[true, false, true]),
            [1.0, 1.0, 2.0, 2.0]
        );
        assert_eq!(
            widths(&[0.0, 1.0, 2.0, 6.0], false, &[true, false, true]),
            [0.5, 0.5, 1.0, 2.0, 2.0]
        );
        // No span misses, and a single one that does.
        assert_eq!(widths(&[0.0, 1.0], true, &[false]), [1.0]);
        assert_eq!(widths(&[0.0, 1.0], true, &[true]), [0.5, 0.5]);
    }

    /// A span merged across breaks is halved at the break halfway between its first and last break inside, so that
    /// halving a span of whole intervals gives back their breaks one by one; a span inside one interval, or ending at
    /// the start of the next, is halved as before.
    #[test]
    fn graded_spans_are_at_most_the_ratio_wider_than_the_one_beside_them() {
        let graded = |breaks: &[f64], closed: bool| {
            let spans: Vec<Place> = (0..breaks.len()).map(Place::start).collect();
            let graded = Place::graded(&spans, breaks, closed);
            assert_eq!(Place::graded(&graded, breaks, closed), graded, "graded once is graded");
            assert!(
                (0..breaks.len()).all(|i| graded.contains(&Place::start(i))),
                "every break stays"
            );
            let widths = Place::widths(&graded, breaks);
            for span in 0..widths.len() {
                for other in beside(span, widths.len(), closed) {
                    assert!(widths[span] <= GRADED_RATIO * widths[other], "{breaks:?}: {widths:?}");
                }
            }
            let narrowest = |widths: &[f64]| widths.iter().copied().fold(f64::MAX, f64::min);
            let before: Vec<f64> = breaks.windows(2).map(|w| w[1] - w[0]).collect();
            assert_eq!(
                narrowest(&widths),
                narrowest(&before),
                "no span is narrower than the narrowest"
            );
            widths
        };
        // one halving makes the double and stays; a break in the middle between two makes the triple and does not
        assert_eq!(graded(&[0.0, 2.0, 3.0], false), [2.0, 1.0]);
        assert_eq!(graded(&[0.0, 3.0, 4.0], false), [1.5, 1.5, 1.0]);
        // a narrow one at an end, and round a closed row on both sides of it
        assert_eq!(graded(&[0.0, 1.0, 9.0, 17.0], false), [1.0, 2.0, 2.0, 4.0, 8.0]);
        assert_eq!(
            graded(&[0.0, 1.0, 9.0, 17.0], true),
            [1.0, 2.0, 2.0, 4.0, 4.0, 2.0, 2.0]
        );
        // a thousandth: the widths fall by halves
        assert_eq!(graded(&[0.0, 1.0, 1.001], false).len(), 11);
        assert_eq!(graded(&[0.0, 1.0], true), [1.0]);
        assert_eq!(graded(&[0.0], false), [0.0; 0]);
    }

    #[test]
    fn a_span_takes_half_the_share_of_its_interval_after_every_halving() {
        let mut places = vec![Place::start(0), Place::start(1), Place::start(2)];
        assert!(places.iter().all(|place| place.is_break()));
        for share in [1.0, 0.5, 0.25] {
            assert_eq!(places[0].share(places[1]), share);
            let last = places.len() - 1;
            assert_eq!(places[last - 1].share(places[last]), share, "up to the next break");
            places = Place::halved(&places, |_| true);
        }
        assert_eq!(places.iter().filter(|place| place.is_break()).count(), 3);
    }

    #[test]
    fn a_span_that_holds_breaks_is_halved_at_the_middle_one() {
        let breaks = [0.0, 1.0, 2.0, 3.0, 4.0];
        let ends = [Place::start(0), Place::start(4)];
        let at = |p: Place| p.t(&breaks);
        assert_eq!(at(ends[0].middle(ends[1])), 2.0);
        assert_eq!(at(ends[0].middle(Place::start(2))), 1.0);
        assert_eq!(at(ends[0].middle(Place::start(3))), 1.0);
        let inside = Place::start(0).middle(Place::start(1));
        assert_eq!(at(inside), 0.5);
        // From the middle of an interval to the middle of the next: the break between them.
        let later = Place::start(1).middle(Place::start(2));
        assert_eq!(at(inside.middle(later)), 1.0);
        // The special case against the general one: without breaks inside, the same place as before.
        assert_eq!(at(inside.middle(Place::start(1))), 0.75);
        let mut places = ends.to_vec();
        for expected in [vec![0.0, 2.0, 4.0], vec![0.0, 1.0, 2.0, 3.0, 4.0]] {
            places = Place::halved(&places, |_| true);
            assert_eq!(places.iter().map(|&p| at(p)).collect::<Vec<_>>(), expected);
        }
    }

    #[test]
    fn an_error_that_falls_with_every_halving_never_stalls() {
        // The error of a quintic interpolation, falling by 64 per halving, and that of a singular end, by √2.
        // Followed along the first half of every halving.
        for factor in [64.0, std::f64::consts::SQRT_2] {
            let mut progress = Progress::new(1);
            let mut error = 1.0;
            for round in 0..40 {
                assert!(!progress.stalled(0, error), "factor {factor}, round {round}");
                progress.halved(&[true]);
                progress.spans.truncate(1);
                error /= factor;
            }
        }
    }

    #[test]
    fn a_span_turned_down_with_a_negligible_error_idles_from_the_second_time_on() {
        let mut progress = Progress::new(2);
        assert!(!progress.idles(1), "the first time");
        progress.halved(&[true, true]);
        assert!(
            !progress.idles(0) && !progress.idles(1),
            "the halves of a span that passed"
        );
        assert!(progress.idles(2) && progress.idles(3), "both halves inherit it");
        progress.halved(&[false, true, false, true]);
        assert!(
            !progress.idles(0) && !progress.idles(3),
            "a span that was not halved starts afresh"
        );
        assert!(progress.idles(1) && progress.idles(4));
    }

    #[test]
    fn an_error_that_does_not_fall_stalls_after_the_halvings_in_a_row() {
        // The first measurement has nothing before it; then each halving that leaves the error where it was counts.
        let mut progress = Progress::new(1);
        assert!(!progress.stalled(0, 2.0e-6));
        for k in 1..FIT_STALLED_HALVINGS {
            progress.halved(&[true]);
            progress.spans.truncate(1);
            assert!(!progress.stalled(0, 2.0e-6), "halving {k}");
        }
        progress.halved(&[true]);
        assert_eq!(progress.spans.len(), 2);
        assert!(progress.stalled(1, 3.0e-6), "the last halving without a fall stalls");
        // A fall in between starts the count afresh.
        let mut progress = Progress::new(1);
        progress.stalled(0, 2.0e-6);
        for error in [2.0e-6, 2.0e-6, 1.0e-6, 1.0e-6, 1.5e-6] {
            progress.halved(&[true]);
            progress.spans.truncate(1);
            assert!(!progress.stalled(0, error), "at {error}");
        }
    }

    #[test]
    fn the_halves_of_a_span_inherit_its_progress_and_the_others_start_afresh() {
        let mut progress = Progress::new(3);
        for (i, error) in [1.0, 2.0, 3.0].into_iter().enumerate() {
            progress.stalled(i, error);
        }
        progress.halved(&[false, true, false]);
        let of = |error, stalls| Halved {
            error,
            stalls,
            idle: false,
        };
        assert_eq!(progress.spans, [Halved::AFRESH, of(2.0, 0), of(2.0, 0), Halved::AFRESH]);
        // The halves compare with the error of their span, the other spans with nothing.
        assert!(!progress.stalled(0, 5.0));
        progress.stalled(1, 2.0);
        assert_eq!(progress.spans[1], of(2.0, 1));
        progress.stalled(2, 1.0);
        assert_eq!(progress.spans[2], of(1.0, 0));
    }

    #[test]
    fn a_failing_exact_point_fails_the_fit() {
        let failing = |t: f64| {
            if t > 1.0 {
                Err(SolveError::NotConverged)
            } else {
                Ok(helix(t))
            }
        };
        assert!(Nurbs::fit(breaks(2, 2.0), failing, distance).is_err());
    }

    /// A tube about z whose radius waves along its height and around: closed in u over 2π.
    fn wavy_tube(u: f64, v: f64) -> Vec3 {
        let r = 4.0 + 0.5 * sin(v) + 0.3 * cos(3.0 * u);
        Vec3::new(r * cos(u), r * sin(u), v)
    }

    #[test]
    fn a_surface_is_fitted_within_the_true_accuracy_also_between_the_places() {
        let (u0, u1, v0, v1) = (0.0, 2.0, -1.0, 2.0);
        let (fitted, measured) = NurbsSurface::fit(breaks(2, u1), vec![v0, v1], [false; 2], |u, v| Ok(wavy_tube(u, v)))
            .expect("a smooth surface");
        assert!(measured <= FIT_ACCURACY, "{measured}");
        assert!(!fitted.u_knots().is_periodic() && !fitted.v_knots().is_periodic());
        let range = fitted.knot_range();
        assert_eq!((range.min.x, range.max.x, range.min.y, range.max.y), (u0, u1, v0, v1));
        for i in 0..=DENSE_PLACES {
            for j in 0..=DENSE_PLACES {
                let (u, v) = (
                    u0 + (u1 - u0) * i as f64 / DENSE_PLACES as f64,
                    v0 + (v1 - v0) * j as f64 / DENSE_PLACES as f64,
                );
                let deviation = fitted.eval(u, v).dist(wavy_tube(u, v));
                assert!(deviation <= FIT_TRUE_ACCURACY, "{deviation} at ({u}, {v})");
            }
        }
    }

    #[test]
    fn every_exact_point_of_a_fit_of_a_surface_is_computed_once_over_all_its_rounds() {
        // A tube whose radius waves fast along u: several rounds, which halve spans in both directions.
        let asked = std::cell::RefCell::new(std::collections::BTreeSet::new());
        let (_, measured) = NurbsSurface::fit(breaks(2, 2.0), vec![-1.0, 2.0], [false; 2], |u, v| {
            assert!(
                asked.borrow_mut().insert((u.to_bits(), v.to_bits())),
                "({u}, {v}) asked twice"
            );
            let r = 4.0 + 0.5 * sin(3.0 * v) + 0.3 * cos(9.0 * u);
            Ok(Vec3::new(r * cos(u), r * sin(u), v))
        })
        .expect("a smooth surface");
        assert!(measured <= FIT_ACCURACY, "{measured}");
        assert!(asked.borrow().len() > 1000, "more than one round");
    }

    #[test]
    fn places_are_matched_where_both_rounds_hold_them() {
        let place = |interval: usize, fraction: f64| Place { interval, fraction };
        let old = [place(0, 0.0), place(0, 0.5), place(1, 0.0), place(1, 0.25)];
        let new = [
            place(0, 0.0),
            place(0, 0.25),
            place(0, 0.5),
            place(1, 0.25),
            place(2, 0.0),
        ];
        assert_eq!(Place::matched(&new, &old), vec![Some(0), None, Some(1), Some(3), None]);
        assert_eq!(Place::matched(&new, &[]), vec![None; 5]);
        assert!(Place::matched(&[], &old).is_empty());
    }

    #[test]
    fn a_closed_direction_is_fitted_periodic() {
        let (fitted, measured) = NurbsSurface::fit(breaks(4, TAU), vec![0.0, 1.0], [true, false], |u, v| {
            Ok(wavy_tube(u, v))
        })
        .expect("a smooth surface");
        assert!(measured <= FIT_ACCURACY, "{measured}");
        assert_eq!(fitted.u_knots().period(), Some(TAU));
        assert!(!fitted.v_knots().is_periodic());
        // Beyond the period the fit repeats, as the tube does.
        for u in [-1.0, 0.0, 3.0, TAU, 7.5] {
            assert!(
                fitted.eval(u, 0.4).dist(wavy_tube(u, 0.4)) < 2.0 * FIT_ACCURACY,
                "at {u}"
            );
        }
    }

    #[test]
    fn a_bicubic_surface_is_its_own_fit() {
        // The special case of a surface the fit can hold: a bicubic polynomial, reproduced at the first knots up to
        // the rounding of the least squares.
        let cubic = |u: f64, v: f64| Vec3::new(u, v, u * u * u - 2.0 * u * v * v + v * v * v - u);
        let (fitted, measured) = NurbsSurface::fit(vec![0.0, 1.0], vec![0.0, 1.0], [false; 2], |u, v| Ok(cubic(u, v)))
            .expect("a polynomial");
        assert!(measured < 1e-12, "{measured}");
        assert_eq!(fitted.u_knots().count(), FIT_DEGREE + 1, "no knot was added");
        assert!(fitted.eval(0.37, 0.81).dist(cubic(0.37, 0.81)) < 1e-12);
    }

    #[test]
    fn a_surface_fit_meets_the_accuracy_asked_for_with_fewer_points_the_coarser_it_is() {
        // A ridge whose second derivative along u jumps from 0 to 40 at the break at 1, on a wave along v.
        let ridge = |u: f64, v: f64| {
            let beyond = if u > 1.0 { u - 1.0 } else { 0.0 };
            Vec3::new(u, v, 20.0 * beyond * beyond + 0.2 * sin(3.0 * v))
        };
        let mut points = Vec::new();
        for accuracy in [FIT_ACCURACY, LINEAR_RESOLUTION, 1e-3] {
            let (fitted, error) =
                NurbsSurface::fit_within(vec![0.0, 1.0, 2.0], vec![0.0, 1.0], [false; 2], accuracy, |u, v| {
                    Ok(ridge(u, v))
                })
                .expect("a regular surface");
            assert!(error <= accuracy, "{error} for {accuracy}");
            for i in 0..=400 {
                // Around the jump, where the fit deviates most, and over the whole range.
                for u in [0.995 + 2.5e-5 * f64::from(i), 0.005 * f64::from(i)] {
                    let deviation = fitted.eval(u, 0.37).dist(ridge(u, 0.37));
                    assert!(
                        deviation <= FIT_BETWEEN_PLACES * accuracy,
                        "{deviation} at {u} for {accuracy}"
                    );
                }
            }
            points.push(fitted.u_knots().count() * fitted.v_knots().count());
        }
        assert!(points.windows(2).all(|w| w[0] > w[1]), "{points:?}");
    }

    #[test]
    #[should_panic(expected = "a fit needs a positive accuracy")]
    fn a_surface_fit_without_an_accuracy_is_a_bug() {
        let plane = |u: f64, v: f64| Ok(Vec3::new(u, v, 0.0));
        let _ = NurbsSurface::fit_within(vec![0.0, 1.0], vec![0.0, 1.0], [false; 2], 0.0, plane);
    }

    #[test]
    fn a_surface_fit_over_spans_leaves_out_a_boundary_within_the_accuracy_of_another() {
        // Half a ring between two ellipses whose range starts a piece before a boundary of its spans. The piece joins
        // the span beside it where it is shorter than the accuracy and stays a span of its own where it is longer; the
        // fit meets the accuracy in both cases, along u and, with the directions exchanged, along v.
        let ring = |t: f64, s: f64| Ok(Vec3::new((1.2 - s) * cos(t), 1.1 * (1.0 - s) * sin(t), 0.0));
        let half = std::f64::consts::PI;
        for (piece, stays) in [(1e-12, false), (1e-9, false), (0.1 * FIT_ACCURACY, false), (1e-3, true)] {
            let breaks = vec![0.0, piece, half / 2.0, half];
            let (along_u, error) =
                NurbsSurface::fit_over_spans(breaks.clone(), vec![0.0, 0.5], [false; 2], FIT_ACCURACY, ring)
                    .expect("a regular ring");
            assert!(error <= FIT_ACCURACY, "{error} for {piece}");
            assert_eq!(along_u.u_knots().knots().contains(&piece), stays, "{piece}");
            let (along_v, error) =
                NurbsSurface::fit_over_spans(vec![0.0, 0.5], breaks, [false; 2], FIT_ACCURACY, |s, t| ring(t, s))
                    .expect("a regular ring");
            assert!(error <= FIT_ACCURACY, "{error} for {piece}");
            assert_eq!(along_v.v_knots().knots().contains(&piece), stays, "{piece}");
            assert!(along_u.eval(1.0, 0.2).dist(ring(1.0, 0.2).expect("everywhere")) <= 2.0 * FIT_ACCURACY);
        }
        // The fit itself keeps every break it is given: a caller sets two close together on purpose.
        let piece = 0.1 * FIT_ACCURACY;
        let (kept, _) = NurbsSurface::fit(vec![0.0, piece, 1.0], vec![0.0, 0.5], [false; 2], |u, v| {
            Ok(Vec3::new(u, v, 0.0))
        })
        .expect("a plane");
        assert!(kept.u_knots().knots().contains(&piece));
    }

    #[test]
    fn a_failing_exact_point_fails_the_fit_of_a_surface() {
        let failing = |u: f64, v: f64| {
            if u + v > 1.5 {
                Err(SolveError::NotConverged)
            } else {
                Ok(Vec3::new(u, v, 0.0))
            }
        };
        assert_eq!(
            NurbsSurface::fit(breaks(2, 1.0), breaks(2, 1.0), [false; 2], failing).map(|(_, e)| e),
            Err(SolveError::NotConverged)
        );
    }

    #[test]
    #[should_panic(expected = "a fit needs ascending breaks")]
    fn a_surface_fit_over_breaks_that_fall_is_a_violated_precondition() {
        let _ = NurbsSurface::fit(vec![1.0, 0.0], vec![0.0, 1.0], [false; 2], |u, v| {
            Ok(Vec3::new(u, v, 0.0))
        });
    }

    /// Samples of `curve` at `count` + 1 parameters evenly over [0, 1].
    fn sampled(count: usize, curve: impl Fn(f64) -> Vec3) -> (Vec<f64>, Vec<Vec3>) {
        let ts: Vec<f64> = (0..=count).map(|i| i as f64 / count as f64).collect();
        let exact = ts.iter().map(|&t| curve(t)).collect();
        (ts, exact)
    }

    #[test]
    fn least_squares_of_data_reproduce_data_of_their_knots_with_corners_and_around() {
        // B-spline data whose layout can hold them come out as they are: an open quintic with a corner (a knot of
        // multiplicity 5) whose control point is held, and a periodic cubic.
        let corner = SplineData::new(
            5,
            [vec![0.0; 6], vec![0.3, 0.5, 0.5, 0.5, 0.5, 0.5, 0.8], vec![1.0; 6]].concat(),
            false,
            (0..13).map(|i| helix(0.5 * i as f64)).collect(),
            Vec::new(),
        );
        let around = SplineData::new(
            3,
            vec![0.0, 0.2, 0.3, 0.55, 0.7, 0.9, 1.0],
            true,
            (0..6).map(|i| helix(i as f64)).collect(),
            Vec::new(),
        );
        for data in [corner, around] {
            let layings: Vec<ControlLaying> = (0..data.points().len())
                .map(|i| {
                    if !data.is_periodic() && i == 7 {
                        ControlLaying::Held(data.points()[i])
                    } else {
                        ControlLaying::Free
                    }
                })
                .collect();
            let (ts, exact) = sampled(200, |t| data.eval(t));
            let (fitted, lengths) = SplineData::least_squares(
                data.degree(),
                data.knots().to_vec(),
                data.is_periodic(),
                &layings,
                &ts,
                &exact,
            )
            .expect("enough samples");
            assert!(lengths.is_empty());
            for (a, b) in fitted.points().iter().zip(data.points()) {
                assert!(a.dist(*b) < 1e-9, "{a:?} against {b:?}");
            }
        }
    }

    #[test]
    fn a_length_along_a_direction_couples_the_coordinates_as_the_point_it_gives_held() {
        // The general case (the second control point on the tangent at an unknown length, the coordinates solved
        // together) against the special one (that point held where the general case put it, solved per coordinate):
        // the same free points.
        let knots = [vec![0.0; 4], vec![0.25, 0.5, 0.75], vec![1.0; 4]].concat();
        let (ts, exact) = sampled(80, |t| helix(5.0 * t));
        let start = helix(0.0);
        let tangent = Vec3::new(0.0, 5.0, 3.0 / TAU).normalized().expect("not zero");
        let mut layings = vec![ControlLaying::Free; 7];
        layings[0] = ControlLaying::Held(start);
        layings[1] = ControlLaying::Along {
            of: 0,
            direction: tangent,
        };
        let (coupled, lengths) =
            SplineData::least_squares(3, knots.clone(), false, &layings, &ts, &exact).expect("enough samples");
        assert_eq!(lengths.len(), 1);
        assert!(
            lengths[0] > 0.0,
            "the tangent leaves the start forwards: {}",
            lengths[0]
        );
        assert!(coupled.points()[1].dist(start + tangent * lengths[0]) < 1e-12);
        layings[1] = ControlLaying::Held(coupled.points()[1]);
        let (separate, none) =
            SplineData::least_squares(3, knots, false, &layings, &ts, &exact).expect("enough samples");
        assert!(none.is_empty());
        for (a, b) in coupled.points().iter().zip(separate.points()) {
            assert!(a.dist(*b) < 1e-9, "{a:?} against {b:?}");
        }
        // Along from a free point: the first control point moves with it.
        layings[0] = ControlLaying::Free;
        layings[1] = ControlLaying::Along {
            of: 0,
            direction: tangent,
        };
        let (free_start, _) = SplineData::least_squares(3, coupled.knots().to_vec(), false, &layings, &ts, &exact)
            .expect("enough samples");
        let from = free_start.points()[1] - free_start.points()[0];
        assert!(from.cross(tangent).length() < 1e-9, "{from:?}");
    }

    #[test]
    fn one_factorization_moves_held_controls_and_their_tangent_lines() {
        // The last three controls also appear at the start of the
        // periodic basis. The line starts at a later held point.
        for (periodic, knots) in [
            (false, [vec![0.; 4], vec![0.25, 0.75], vec![1.; 4]].concat()),
            (true, vec![0., 0.2, 0.3, 0.55, 0.7, 0.9, 1.]),
        ] {
            let (ts, samples) = sampled(80, |t| helix(TAU * t));
            let mut layings = [ControlLaying::Free; 6];
            layings[0] = ControlLaying::Held(Vec3::ZERO);
            layings[4] = ControlLaying::Along {
                of: 5,
                direction: Vec3::Y,
            };
            layings[5] = ControlLaying::Held(Vec3::ZERO);
            let projection = SplineProjection::new(3, knots.clone(), periodic, &layings, &ts).unwrap();
            // The held positions of the construction, the special case, against the general one.
            let (data, lengths) = projection.solve(&samples);
            assert_eq!(
                projection.solve_points_held(|_| Vec3::ZERO, &samples),
                (data.points().to_vec(), lengths)
            );
            for shift in [Vec3::X, Vec3::Y, Vec3::ZERO] {
                let mut held = Vec::new();
                let row: Vec<_> = samples.iter().map(|&p| p + shift).collect();
                let (points, lengths) = projection.solve_points_held(
                    |index| {
                        held.push(index);
                        let p = helix(index as f64) + shift;
                        layings[index] = ControlLaying::Held(p);
                        p
                    },
                    &row,
                );
                assert_eq!(held, [0, 5]);
                let (fresh, individual) =
                    SplineData::least_squares(3, knots.clone(), periodic, &layings, &ts, &row).unwrap();
                assert_eq!(points, fresh.points());
                assert_eq!(lengths, individual);
                assert_eq!(points[4], points[5] + Vec3::Y * lengths[0]);
            }
        }
    }

    #[test]
    fn a_fully_held_layout_needs_no_samples_and_has_no_unknowns() {
        let knots = vec![0., 0., 1., 1.];
        let held = [ControlLaying::Held(Vec3::ZERO); 2];
        let projection = SplineProjection::new(1, knots.clone(), false, &held, &[]).unwrap();
        let (data, lengths) = projection.solve(&[]);
        assert!(lengths.is_empty());
        assert_eq!(data.points(), &[Vec3::ZERO, Vec3::ZERO]);
        assert_eq!(
            projection.solve_points_held(|i| [Vec3::X, Vec3::Z][i], &[]),
            (vec![Vec3::X, Vec3::Z], Vec::new())
        );
        assert!(matches!(
            SplineProjection::new(1, knots, false, &[ControlLaying::Free; 2], &[]),
            Err(SolveError::Singular)
        ));
    }

    #[test]
    fn least_squares_without_a_sample_in_a_span_are_singular() {
        let knots = [vec![0.0; 4], vec![0.5], vec![1.0; 4]].concat();
        let ts = [0.0, 0.1, 0.2, 0.3, 0.4];
        let exact: Vec<Vec3> = ts.iter().map(|&t| helix(t)).collect();
        assert_eq!(
            SplineData::least_squares(3, knots, false, &[ControlLaying::Free; 5], &ts, &exact).map(|(_, l)| l),
            Err(SolveError::Singular)
        );
    }
}
