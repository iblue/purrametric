//! The fit of procedural geometry: a B-spline of degree [`FIT_DEGREE`] with simple knots and without weights through
//! exact points, refined adaptively until it deviates from the exact geometry by at most [`FIT_ACCURACY`], e.g. the
//! curve in the parameter plane of a surface on which a curve in space lies.
//!
//! The steps: start knots at the given breaks (the spans of the curve fitted); least squares on
//! [`FIT_SAMPLES_PER_SPAN`] exact points per span; the error measured per span at [`FIT_SAMPLES_PER_SPAN`] places
//! between them; every span above [`FIT_ACCURACY`] halved, and again from the least squares; more than
//! [`FIT_MAX_SPANS`] spans fail.
//!
//! Decision: the least squares are solved by the normal equations with the Cholesky decomposition. A row of the
//! collocation matrix of a B-spline has only degree + 1 entries, so AᵀA costs O(rows · (degree + 1)²) and is banded
//! (half bandwidth the degree, plus the corners that couple the ends of a closed curve): built and decomposed within
//! its envelope it costs O(n · (degree + 1)²) for n control points, where the QR decomposition would cost
//! O(rows · n²). The collocation matrix with several samples in every span is well conditioned, so squaring its
//! condition loses no accuracy that matters against [`FIT_ACCURACY`]. Rejected: the dense normal equations, whose n²
//! entries and back substitution over all rows cost a round of a fit of a hundred spans about as much as measuring
//! it, every round again, although only a band of them is not zero.
//!
//! A closed curve gets a periodic B-spline: its control points run around, each one past the period the same as one
//! within it moved by the winding, so that the least squares run over the control points of one period.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_numerics::{
    FIT_ACCURACY, InnerProductSpace, SolveError, SymmetricEnvelope, Vec2, Vec3, Vector, compare_exact, larger_exact,
    largest_exact,
};

use crate::knots::{KnotVector, NurbsError};
use crate::nurbs::Nurbs;

/// The degree of every fit by least squares the kernel builds itself, e.g. the curves in parameter planes. Cubic is the
/// lowest degree with continuous curvature (C2) and cheap to evaluate. The cross sections of a blend surface are not
/// fitted here: they interpolate exact values and derivatives with quintic pieces (see the blend surface).
pub const FIT_DEGREE: usize = 3;

/// Places per span at which a fit is built, and as many between them at which its error is measured. A power of two,
/// so that halving a span keeps its places dyadic and every exact point serves the later rounds ([`Place`]).
///
/// The error of a fit is a smooth function on a cubic span with few extrema, and the measured maximum underestimates
/// the true one between two places. That is what the margin of [`FIT_ACCURACY`] to the linear resolution carries, a
/// factor of 10, and it decides this number: at 32 places per span over all fits of the fillets of the part tests
/// (146 812 spans) the true maximum lies up to 1.52 times above the measured one with 4 places (median 1.18, 99 % at
/// 1.50), against 1.13 with 8; the largest true deviation is 1.46 · 10⁻⁶ mm against 1.10 · 10⁻⁶ mm, and 21 % of the
/// fits exceed [`FIT_ACCURACY`] by a little against 8 %. A fit therefore stays 6.8 times below the linear resolution,
/// which is the bound that matters: below it a fit does not raise the tolerance of an edge. Half of the places
/// cost 4.4 % of the instructions of those fillets less.
/// Rejected: 2 places, a span of a closed fit then being singular; and 8 places, whose better estimate is
/// a margin nothing uses.
pub const FIT_SAMPLES_PER_SPAN: usize = 4;

/// The most spans of a fit. Guards against endless refinement where a fit does not converge (e.g. near a singular point
/// of a surface). Sized by the largest smooth case of a span of the curve fitted, a full circle: one of radius R needs
/// about 2π · (5R / (384 A))^(1/4) cubic spans for the accuracy A (the bound 5/384 · h⁴ · |C⁗| of cubic spline
/// interpolation with |C⁗| = 1/R³). At the edge of the model space (R = [`MODEL_EXTENT`](pm_numerics::MODEL_EXTENT))
/// and A = [`FIT_ACCURACY`] that is about 1,800; the limit leaves twice that as reserve.
pub const FIT_MAX_SPANS: usize = 4096;

/// The largest true deviation of a fit from the exact geometry, in mm: [`FIT_ACCURACY`] at its places of measurement,
/// 1.6 times that between them. The factor rounds up what the fits of the part tests reach, 1.52, see
/// [`FIT_SAMPLES_PER_SPAN`]; a deviation measured elsewhere than at those places holds to this bound, not to
/// [`FIT_ACCURACY`]. Depends on [`FIT_SAMPLES_PER_SPAN`], and stays well below the linear resolution.
pub const FIT_TRUE_ACCURACY: f64 = 1.6 * FIT_ACCURACY;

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

/// A control point as an affine combination of the free control points: Σ coefficient · free[index] + constant.
#[derive(Clone, Debug)]
struct Affine<P> {
    terms: Vec<(usize, f64)>,
    constant: P,
}

impl<P: FitPoint> Affine<P> {
    /// The free control point with this index.
    fn free(index: usize) -> Affine<P> {
        Affine {
            terms: vec![(index, 1.0)],
            constant: P::ZERO,
        }
    }

    /// self moved by a constant.
    fn shifted(&self, d: P) -> Affine<P> {
        Affine {
            terms: self.terms.clone(),
            constant: self.constant + d,
        }
    }

    /// The value for the free control points `free`.
    fn value(&self, free: &[P]) -> P {
        self.terms.iter().fold(self.constant, |sum, &(i, c)| sum + free[i] * c)
    }
}

/// A place in the range of a fit: the fraction `fraction` of the way through the interval `interval` between two of
/// the breaks the fit started with. Every fraction is dyadic (halving and the places of the samples divide by powers
/// of two), so the same place has the same parameter, bit for bit, however often its span was halved: an exact point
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
        if compare_exact(
            self.fraction,
            0.0,
            "a dyadic fraction, exact: 0 is the start of its interval",
        ) == Ordering::Equal
        {
            breaks[self.interval]
        } else {
            let (a, b) = (breaks[self.interval], breaks[self.interval + 1]);
            a + (b - a) * self.fraction
        }
    }

    /// The place halfway from this place to `to`, the next one of a fit: in the interval of this place, up to the end
    /// of it where `to` starts the next interval. Dyadic as both.
    ///
    /// # Preconditions
    /// `to` follows this place in the same refinement: in its interval or at the start of the next one.
    ///
    /// # Cost
    /// O(1).
    pub fn middle(self, to: Place) -> Place {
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
}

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

    /// The exact point at a place.
    fn exact(&mut self, p: Place) -> Result<P, SolveError> {
        let key = (p.interval, p.fraction.to_bits());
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

/// The control points of the free part by least squares on the exact points `samples` (parameter and point), with the
/// normal equations, see the module. The control point of index i is `points[i + offset]`.
///
/// The normal equations are built within their envelope ([`SymmetricEnvelope`]): a row of the collocation matrix
/// couples only the free points of the degree + 1 control points of its span, so row i of AᵀA reaches left only to
/// the first free point that shares a sample with point i; on a closed curve the last points also reach the first
/// ones, which the envelope holds as well. The rows are collected once, the envelope found from them, then summed.
///
/// Decision: every exact point has the same weight, so every span the same total weight whatever its length. This
/// acts like an iteratively reweighted least squares: where a round halves spans, their points count twice per length
/// in the next, so the refinement carries the fit where it is hard, at a singular end of a blend (a ball running off
/// to infinity) and beside a jump in the lengths of the start spans. The price is a wave in the tail of a fit: a
/// halved span takes weight from its neighbour, whose error rises by a factor of 1.3 to 1.45, and where many spans lie
/// just below [`FIT_ACCURACY`] the bad spans move on by one interval per round (the round of a crossing edge of two
/// tori with r = 1: the core in 10 rounds, the last six with one or two bad spans and 1 % less error each). Rejected:
/// weights by the length of the span, the discrete projection in L², whose error in the maximum norm is bounded
/// independently of the knots (Shadrin's proof of de Boor's conjecture): it took the wave away (the core in 4 rounds,
/// 96 spans instead of 106), but over the part tests the round of the rim of a revolved teardrop failed (CannotExtend)
/// and a round rolling onto a side beyond its chain aborted with a bug, because the error at the end of a long span
/// beside a short one lies between its places of measurement and only the short span was halved, round after
/// round; measured at the knots as well, the fits at the singular end of the round of a D-shaped boss stagnated at
/// 1.9 · 10⁻⁶ over 25 rounds (59,000 to 183,000 Newton solves) and the rounds of a ridge needed 14 % more spans.
///
/// # Errors
/// [`SolveError::Singular`] if the normal equations are singular.
///
/// # Cost
/// O(samples · (degree + 1)²) for the rows and the sums, the decomposition within the envelope, O(n · (degree + 1)²)
/// for n free points of an open fit; a solve of O(n · (degree + 1)) per coordinate; allocations of the rows, the
/// envelope and the right-hand sides, none per sample.
fn least_squares<P: FitPoint>(
    knots: &KnotVector,
    points: &[Affine<P>],
    offset: isize,
    free: usize,
    samples: &[(f64, P)],
) -> Result<Vec<P>, SolveError> {
    if free == 0 {
        return Ok(Vec::new());
    }
    let mut entries: Vec<(usize, f64)> = Vec::with_capacity(samples.len() * (knots.degree() + 1));
    let mut ends: Vec<usize> = Vec::with_capacity(samples.len());
    let mut targets: Vec<P> = Vec::with_capacity(samples.len());
    let mut first: Vec<usize> = (0..free).collect();
    for &(t, exact) in samples {
        let basis = knots.basis(t, 0);
        let mut target = exact;
        let begin = entries.len();
        for r in 0..=knots.degree() {
            let n = basis.at(0, r);
            let point = &points[(basis.first() + r as isize + offset) as usize];
            target = target - point.constant * n;
            for &(i, c) in &point.terms {
                match entries[begin..].iter_mut().find(|(j, _)| *j == i) {
                    Some(e) => e.1 += n * c,
                    None => entries.push((i, n * c)),
                }
            }
        }
        let row = &entries[begin..];
        let lowest = row.iter().fold(free, |m, &(i, _)| m.min(i));
        for &(i, _) in row {
            first[i] = first[i].min(lowest);
        }
        ends.push(entries.len());
        targets.push(target);
    }
    let mut normal = SymmetricEnvelope::zeros(first);
    let mut rhs = vec![Vector::zeros(free); P::COORDINATES];
    let mut begin = 0;
    for (&end, target) in ends.iter().zip(&targets) {
        let row = &entries[begin..end];
        for &(i, ci) in row {
            for &(j, cj) in row {
                if j <= i {
                    normal.add(i, j, ci * cj);
                }
            }
            for (k, side) in rhs.iter_mut().enumerate() {
                side[i] += ci * target.coordinate(k);
            }
        }
        begin = end;
    }
    let cholesky = normal.cholesky()?;
    let solved: Vec<Vector> = rhs.iter().map(|b| cholesky.solve(b)).collect();
    Ok((0..free)
        .map(|i| {
            let c: Vec<f64> = solved.iter().map(|x| x[i]).collect();
            P::from_coordinates(&c)
        })
        .collect())
}

/// The knots of a round of a fit with its control points as affine combinations of the free ones, the offset of the
/// index of the first control point in them and the number of free ones.
type Laid<P> = (Arc<KnotVector>, Vec<Affine<P>>, isize, usize);

/// How the control points of a fit hang on its knots.
#[derive(Clone, Copy, Debug)]
enum Layout<P> {
    /// Clamped knots, every control point free.
    Open,
    /// A periodic knot vector over one period, the control points running around and moving by the winding per
    /// period (see [`Nurbs::wound`]).
    Periodic(P),
}

/// The fit of [`Nurbs::fit_held`] and [`Nurbs::fit_closed_held`]: start knots at `breaks`, refined until it meets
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
    hold: impl Fn(P) -> P,
    exact: impl Fn(f64) -> Result<P, SolveError>,
    deviation: impl Fn(f64, P, P) -> f64,
) -> Result<(Nurbs<P>, f64), SolveError> {
    assert!(
        breaks.len() >= 2
            && breaks
                .windows(2)
                .all(|w| compare_exact(w[0], w[1], "breaks as given, checked as the precondition") == Ordering::Less),
        "a fit needs ascending breaks, got {breaks:?}"
    );
    pm_trace::Trace::count(pm_trace::Counter::Fits, 1);
    let last = breaks.len() - 1;
    let mut places = Places {
        breaks: &breaks,
        exact,
        known: BTreeMap::new(),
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
            Layout::Periodic(winding) => periodic_points(&ts, winding)?,
        };
        let Some((knots, points, offset, free)) = laid else {
            spans = Place::halved(&spans, |_| true);
            continue;
        };
        let mut samples = Vec::with_capacity(n * FIT_SAMPLES_PER_SPAN + 1);
        for w in spans.windows(2) {
            for k in 0..FIT_SAMPLES_PER_SPAN {
                let p = within(w[0], w[1], k, false);
                samples.push((places.t(p), places.exact(p)?));
            }
        }
        samples.push((ts[n], places.exact(spans[n])?));
        // Held before anything is measured, so that the deviation of the spline that is returned holds the move.
        let solved: Vec<P> = least_squares(&knots, &points, offset, free, &samples)?
            .into_iter()
            .map(&hold)
            .collect();
        let spline = match layout {
            Layout::Open => {
                let control: Vec<P> = points.iter().map(|p| p.value(&solved)).collect();
                Nurbs::new(knots, control, Vec::new())
            }
            Layout::Periodic(winding) => Nurbs::wound(knots, solved, Vec::new(), winding),
        };
        // A spline too coarse for a steep stretch can stand still between its knots although the curve never does: no
        // verdict on the curve yet, see [`FIT_IRREGULAR_HALVINGS`].
        let spline = match spline {
            Ok(spline) => spline,
            Err(NurbsError::Singular(_)) if irregular < FIT_IRREGULAR_HALVINGS => {
                irregular += 1;
                spans = Place::halved(&spans, |_| true);
                continue;
            }
            Err(other) => return Err(refinement_failed(other)),
        };
        irregular = 0;
        let mut errors = Vec::with_capacity(n);
        for w in spans.windows(2) {
            let mut worst: f64 = 0.0;
            for k in 0..FIT_SAMPLES_PER_SPAN {
                let p = within(w[0], w[1], k, true);
                let t = places.t(p);
                worst = larger_exact(
                    worst,
                    deviation(t, spline.eval(t), places.exact(p)?),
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
        // The deviation against the accuracy of the fit is the decision, no measurement with a tolerance: a deviation
        // at the accuracy meets it, and the refinement has no third answer.
        let meets = |e: f64| {
            compare_exact(
                e,
                FIT_ACCURACY,
                "a deviation against the accuracy of the fit, which is the decision: a deviation at it meets it",
            ) != Ordering::Greater
        };
        if meets(error) {
            return Ok((spline, error));
        }
        let mut span = 0;
        spans = Place::halved(&spans, |_| {
            let bad = !meets(errors[span]);
            span += 1;
            bad
        });
    }
}

/// The failure of a refinement whose spline cannot be built: the halving brought two knots within the parameter
/// resolution ([`NurbsError::KnotsTooClose`]), or the least squares gave a spline that is not regular
/// ([`NurbsError::Singular`]; the fit of a smooth curve is regular, so it would not converge either). Both mean that
/// the refinement cannot reach [`FIT_ACCURACY`], [`SolveError::NotConverged`]. Every other [`NurbsError`] is a bug: a
/// fit builds its knots ascending without multiple knots, its control points by count and without weights.
fn refinement_failed(error: NurbsError) -> SolveError {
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
    let n = ts.len() - 1;
    let mut knots = vec![ts[0]; FIT_DEGREE];
    knots.extend_from_slice(ts);
    knots.extend(std::iter::repeat_n(ts[n], FIT_DEGREE));
    let knots = Arc::new(KnotVector::new(FIT_DEGREE, knots, false).map_err(refinement_failed)?);
    let free = knots.count();
    let laid = (0..free).map(Affine::free).collect();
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
    /// space lies, measured in space.
    ///
    /// # Preconditions
    /// `breaks` ascend (at least two) and differ by more than the parameter resolution.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`FIT_MAX_SPANS`] spans would be needed, if halving would bring two
    /// knots within the parameter resolution, or if more than [`FIT_IRREGULAR_HALVINGS`] rounds in a row give a spline
    /// that is not regular: the refinement cannot reach the accuracy, e.g. at a jump of `exact`; the error of `exact`
    /// where it fails; [`SolveError::Singular`] if the least squares have no unique solution.
    ///
    /// # Cost
    /// As for the fits of procedural geometry: a few rounds of the normal equations, `exact` at
    /// 2 · [`FIT_SAMPLES_PER_SPAN`] places per span.
    pub fn fit(
        breaks: Vec<f64>,
        exact: impl Fn(f64) -> Result<P, SolveError>,
        deviation: impl Fn(f64, P, P) -> f64,
    ) -> Result<(Nurbs<P>, f64), SolveError> {
        Nurbs::fit_held(breaks, |p| p, exact, deviation)
    }

    /// [`Nurbs::fit`] with every control point held by `hold` before the deviation is measured, e.g. into the domain
    /// of the surface in whose parameter plane the curve lies: the curve lies in the convex hull of its control points,
    /// so it stays where they are held, and the deviation measured, the error of the fit, holds the move. The special
    /// case `hold` = identity is [`Nurbs::fit`].
    ///
    /// # Preconditions
    /// As for [`Nurbs::fit`]; `hold` maps every point into a convex set and leaves the points of the set as they are,
    /// and `exact` gives points of the set.
    ///
    /// # Errors
    /// As for [`Nurbs::fit`].
    ///
    /// # Cost
    /// As for [`Nurbs::fit`], and `hold` per control point and round.
    pub fn fit_held(
        breaks: Vec<f64>,
        hold: impl Fn(P) -> P,
        exact: impl Fn(f64) -> Result<P, SolveError>,
        deviation: impl Fn(f64, P, P) -> f64,
    ) -> Result<(Nurbs<P>, f64), SolveError> {
        refine(breaks, Layout::Open, hold, exact, deviation)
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
        Nurbs::fit_closed_held(breaks, winding, |p| p, exact, deviation)
    }

    /// [`Nurbs::fit_closed`] with the free control points held by `hold` before the deviation is measured, see
    /// [`Nurbs::fit_held`]; the points of the other periods are those moved by the winding.
    ///
    /// # Preconditions
    /// As for [`Nurbs::fit_held`]; the set `hold` maps onto is unbounded along the winding, so that the points moved by
    /// it stay in the set.
    ///
    /// # Errors
    /// As for [`Nurbs::fit`].
    ///
    /// # Cost
    /// As for [`Nurbs::fit_held`].
    pub fn fit_closed_held(
        breaks: Vec<f64>,
        winding: P,
        hold: impl Fn(P) -> P,
        exact: impl Fn(f64) -> Result<P, SolveError>,
        deviation: impl Fn(f64, P, P) -> f64,
    ) -> Result<(Nurbs<P>, f64), SolveError> {
        refine(breaks, Layout::Periodic(winding), hold, exact, deviation)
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
/// leaves them scattered by about the accuracy of the fit: no refinement goes below it, and the fit only ended at
/// [`FIT_MAX_SPANS`] after about 7,500 exact points.
///
/// Decision: 3, measured over the part tests: of 5,559 fits of cross sections that converged, 18 had one halving in a
/// row whose error did not fall and none had two; each of the 10 that did not converge reached three after 92 to 725
/// exact points and eight to eleven before it ended. Rejected: 2, which separates the measured fits as well but leaves
/// no margin above them; a required fall by a factor (e.g. 2), which would also stop the slow but steady convergence
/// at a singular end (the error of √(u* − u) falls by √2 per halving).
pub const FIT_STALLED_HALVINGS: usize = 3;

/// How many rounds in a row a refinement goes on over a spline that is not regular, halving every span, as nothing has
/// been measured on it, before it gives up.
///
/// A spline too coarse for a steep stretch can stand still between its knots although the curve never does, and then
/// only says that the spans are too long. The curve of a rim on a round whose ball pivots about it, with u moving
/// thousands of times as fast as the parameter of the rim, is irregular once at 64 spans and meets the accuracy at 476
/// (r = 13.84 over a hole of r = 10.65). A jump or a real standstill of the exact curve is irregular round after round.
///
/// Decision: 3, as a stall of a refinement ([`FIT_STALLED_HALVINGS`]): the spans have shrunk eightfold by then. Rejected:
/// ending at the first such spline, which that round failed on; no limit, which took a failing fit up to
/// [`FIT_MAX_SPANS`] and the exact points of all its rounds, ten times the Newton solves on the foot of a wide boss.
pub const FIT_IRREGULAR_HALVINGS: usize = 3;

/// The progress of a refinement by halving, per span: the error each span had when it was measured last, inherited by
/// both halves of a span that was halved, and how often in a row the error did not fall from one halving to the next.
///
/// Invariant: one entry per span of the refinement, in order; a span that was not halved starts afresh (no error
/// before, no stall). Established by [`Progress::new`] and kept by [`Progress::halved`], called with every halving.
pub struct Progress {
    /// Per span the error measured before its last halving (∞ at the start) and the number of halvings in a row whose
    /// error did not fall.
    spans: Vec<(f64, usize)>,
}

impl Progress {
    /// The progress at the start of a refinement over `spans` spans: nothing measured.
    ///
    /// # Cost
    /// One allocation of `spans` entries.
    pub fn new(spans: usize) -> Progress {
        Progress {
            spans: vec![(f64::INFINITY, 0); spans],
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
        let (before, stalls) = self.spans[i];
        // Errors of one fit at places of the same refinement: a tie is no progress, which is what is counted.
        let falls = compare_exact(
            error,
            before,
            "errors of one refinement compared for its progress: a tie is no progress",
        ) == Ordering::Less;
        let stalls = if falls { 0 } else { stalls + 1 };
        self.spans[i] = (error, stalls);
        stalls >= FIT_STALLED_HALVINGS
    }

    /// Follows a halving ([`Place::halved`]) in which the spans with `split` were halved: both halves inherit the error
    /// and the count of their span, every other span starts afresh.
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
                next.push((f64::INFINITY, 0));
            }
        }
        self.spans = next;
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, TAU};

    use pm_numerics::{LINEAR_RESOLUTION, atan2, cos, sin};

    use super::*;

    /// A helix of radius 5 and pitch 3.
    fn helix(t: f64) -> Vec3 {
        Vec3::new(5.0 * cos(t), 5.0 * sin(t), 3.0 * t / TAU)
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
        // general case held by the identity is the fit, bit for bit, open and closed.
        let along = |t: f64| Vec2::new(1.0 - cos(t), 0.3 + 0.2 * t);
        let measure = |_: f64, f: Vec2, e: Vec2| (f - e).length();
        let half_plane = |p: Vec2| Vec2::new(p.x.max(0.0), p.y);
        let (held, error) = Nurbs::fit_held(breaks(2, 1.0), half_plane, |t| Ok(along(t)), measure).expect("smooth");
        assert!(error <= FIT_ACCURACY, "{error}");
        assert!(held.points().iter().all(|p| p.x >= 0.0), "{:?}", held.points());
        let (free, _) = Nurbs::fit(breaks(2, 1.0), |t| Ok(along(t)), measure).expect("smooth");
        assert!(
            free.points().iter().any(|p| p.x < 0.0),
            "the case holds a point: {:?}",
            free.points()
        );
        // The special case: a hold that moves no point, here into x ≥ −100, gives the fit, bit for bit, open and
        // closed (with the winding along x, along which the half plane has no end).
        let far = |p: Vec2| Vec2::new(p.x.max(-100.0), p.y);
        assert_eq!(
            Nurbs::fit_held(breaks(2, 1.0), far, |t| Ok(along(t)), measure),
            Nurbs::fit(breaks(2, 1.0), |t| Ok(along(t)), measure)
        );
        let plane = |t: f64| Vec2::new(t, 0.4 * sin(2.0 * t));
        let winding = Vec2::new(TAU, 0.0);
        let below = |p: Vec2| Vec2::new(p.x, p.y.max(-100.0));
        assert_eq!(
            Nurbs::fit_closed_held(breaks(4, TAU), winding, below, |t| Ok(plane(t)), measure),
            Nurbs::fit_closed(breaks(4, TAU), winding, |t| Ok(plane(t)), measure)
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
        assert_eq!(
            progress.spans,
            vec![(f64::INFINITY, 0), (2.0, 0), (2.0, 0), (f64::INFINITY, 0)]
        );
        // The halves compare with the error of their span, the other spans with nothing.
        assert!(!progress.stalled(0, 5.0));
        progress.stalled(1, 2.0);
        assert_eq!(progress.spans[1], (2.0, 1));
        progress.stalled(2, 1.0);
        assert_eq!(progress.spans[2], (1.0, 0));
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
}
