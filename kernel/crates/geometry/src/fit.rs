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
    InnerProductSpace, LINEAR_RESOLUTION, SolveError, SymmetricEnvelope, TENTH, Vec2, Vec3, Vector, compare_exact,
    larger_exact,
};

use crate::knots::{KnotVector, NurbsError};
use crate::nurbs::Nurbs;

/// The degree of every fit the kernel builds itself. Cubic is the lowest degree with continuous curvature (C2) and
/// cheap to evaluate.
pub const FIT_DEGREE: usize = 3;

/// Places per span at which a fit is built and its error measured. The error of a fit is a smooth function on a cubic
/// span with few extrema, and 8 places hit each; the measured maximum can underestimate the true one between two
/// places, which the margin of [`FIT_ACCURACY`] to the linear resolution (a factor of 10) carries.
pub const FIT_SAMPLES_PER_SPAN: usize = 8;

/// The most spans of a fit. Guards against endless refinement where a fit does not converge (e.g. near a singular point
/// of a surface). Sized by the largest smooth case of a span of the curve fitted, a full circle: one of radius R needs
/// about 2π · (5R / (384 A))^(1/4) cubic spans for the accuracy A (the bound 5/384 · h⁴ · |C⁗| of cubic spline
/// interpolation with |C⁗| = 1/R³). At the edge of the model space (R = [`MODEL_EXTENT`](pm_numerics::MODEL_EXTENT))
/// and A = [`FIT_ACCURACY`] that is about 1,800; the limit leaves twice that as reserve.
pub const FIT_MAX_SPANS: usize = 4096;

/// The largest deviation of a fit from the exact geometry, in mm. It enters the tolerance of an edge and therefore
/// lies a tenth below the linear resolution, like the resolution of the sketch: no tolerance falls below the linear
/// resolution, so a fit does not raise the tolerance of an edge.
pub const FIT_ACCURACY: f64 = LINEAR_RESOLUTION / TENTH;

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
#[derive(Clone, Copy, Debug, PartialEq)]
struct Place {
    interval: usize,
    fraction: f64,
}

/// The places and parameters of a fit with its exact points, computed once per place.
struct Places<'f, F, P> {
    breaks: &'f [f64],
    exact: F,
    known: BTreeMap<(usize, u64), P>,
}

impl<P: FitPoint, F: Fn(f64) -> Result<P, SolveError>> Places<'_, F, P> {
    /// The parameter of a place; at the start of an interval its break itself.
    fn t(&self, p: Place) -> f64 {
        if compare_exact(
            p.fraction,
            0.0,
            "a dyadic fraction, exact: 0 is the start of its interval",
        ) == Ordering::Equal
        {
            self.breaks[p.interval]
        } else {
            let (a, b) = (self.breaks[p.interval], self.breaks[p.interval + 1]);
            a + (b - a) * p.fraction
        }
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
/// beside a short one lies between its eight places of measurement and only the short span was halved, round after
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

/// The value, the first and the second derivative of a curve at one end, in this order: what a fit joined C2 to a
/// neighbour must meet there.
pub type Join<P> = [P; 3];

/// How the control points of a fit hang on its knots.
#[derive(Clone, Copy, Debug)]
enum Layout<P> {
    /// Clamped knots, every control point free except the three at an end with a join, which meet it.
    Open {
        start: Option<Join<P>>,
        end: Option<Join<P>>,
    },
    /// A periodic knot vector over one period, the control points running around and moving by the winding per
    /// period (see [`Nurbs::wound`]).
    Periodic(P),
}

/// The fit of [`Nurbs::fit`] and [`Nurbs::fit_closed`]: start knots at `breaks`, refined until it meets
/// [`FIT_ACCURACY`]; with the largest deviation measured.
///
/// # Preconditions
/// `breaks` ascend (at least two).
///
/// # Errors
/// As for [`Nurbs::fit`].
fn refine<P: FitPoint>(
    breaks: Vec<f64>,
    layout: Layout<P>,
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
    let mut spans: Vec<Place> = (0..=last)
        .map(|interval| Place {
            interval,
            fraction: 0.0,
        })
        .collect();
    loop {
        let n = spans.len() - 1;
        if n > FIT_MAX_SPANS {
            return Err(SolveError::NotConverged);
        }
        let ts: Vec<f64> = spans.iter().map(|&p| places.t(p)).collect();
        let laid = match layout {
            Layout::Open { start, end } => open_points(&ts, start, end)?,
            Layout::Periodic(winding) => periodic_points(&ts, winding)?,
        };
        let Some((knots, points, offset, free)) = laid else {
            spans = halved(&spans, |_| true);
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
        let solved = least_squares(&knots, &points, offset, free, &samples)?;
        // A fit of a smooth curve is regular; one that is not would not converge either.
        let spline = match layout {
            Layout::Open { .. } => {
                let control: Vec<P> = points.iter().map(|p| p.value(&solved)).collect();
                Nurbs::new(knots, control, Vec::new())
            }
            Layout::Periodic(winding) => Nurbs::wound(knots, solved, Vec::new(), winding),
        }
        .map_err(refinement_failed)?;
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
        let error = errors.iter().fold(0.0, |m: f64, &e| {
            larger_exact(
                m,
                e,
                "errors of the spans of one fit, the largest of which is its error; a tie changes nothing",
            )
        });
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
        spans = halved(&spans, |_| {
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

/// The clamped knot vector at the knots `ts` and its control points: all free, except the first three where `start`
/// is given and the last three where `end` is given, which are then fixed so that the spline meets the join there.
/// Empty while there are too few control points for both joins and one free point.
///
/// With h₁ and h₂ the distances of the second and third distinct knot from the start a, a clamped cubic has
/// C(a) = P₀, C′(a) = 3 (P₁ − P₀) / h₁ and C″(a) = 6 / h₁ · ((P₂ − P₁) / h₂ − (P₁ − P₀) / h₁) (Piegl–Tiller, The NURBS
/// Book, eq. 3.9); solved for P₀, P₁, P₂, and mirrored at the end.
///
/// # Errors
/// [`SolveError::NotConverged`] if two knots come within the parameter resolution.
fn open_points<P: FitPoint>(
    ts: &[f64],
    start: Option<Join<P>>,
    end: Option<Join<P>>,
) -> Result<Option<Laid<P>>, SolveError> {
    let n = ts.len() - 1;
    let mut knots = vec![ts[0]; FIT_DEGREE];
    knots.extend_from_slice(ts);
    knots.extend(std::iter::repeat_n(ts[n], FIT_DEGREE));
    let knots = Arc::new(KnotVector::new(FIT_DEGREE, knots, false).map_err(refinement_failed)?);
    let count = knots.count();
    let fixed = |join: &Option<Join<P>>| if join.is_some() { 3 } else { 0 };
    if count < fixed(&start) + fixed(&end) + 1 {
        return Ok(None);
    }
    let mut points: Vec<Option<P>> = vec![None; count];
    let p = FIT_DEGREE as f64;
    if let Some([value, first, second]) = start {
        let (h1, h2) = (ts[1] - ts[0], ts[2.min(n)] - ts[0]);
        let p1 = value + first * (h1 / p);
        let p2 = p1 + (second * (h1 / (p * (p - 1.0))) + (p1 - value) * (1.0 / h1)) * h2;
        points[0] = Some(value);
        points[1] = Some(p1);
        points[2] = Some(p2);
    }
    if let Some([value, first, second]) = end {
        let (g1, g2) = (ts[n] - ts[n - 1], ts[n] - ts[n.saturating_sub(2)]);
        let q1 = value - first * (g1 / p);
        let q2 = q1 - ((value - q1) * (1.0 / g1) - second * (g1 / (p * (p - 1.0)))) * g2;
        points[count - 1] = Some(value);
        points[count - 2] = Some(q1);
        points[count - 3] = Some(q2);
    }
    let mut free = 0;
    let laid = points
        .into_iter()
        .map(|fixed| match fixed {
            Some(value) => Affine {
                terms: Vec::new(),
                constant: value,
            },
            None => {
                free += 1;
                Affine::free(free - 1)
            }
        })
        .collect();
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
    /// knots within the parameter resolution, or if a round gives a spline that is not regular: the refinement cannot
    /// reach the accuracy, e.g. at a jump of `exact`; the error of `exact` where it fails; [`SolveError::Singular`] if
    /// the least squares have no unique solution.
    ///
    /// # Cost
    /// As for the fits of procedural geometry: a few rounds of the normal equations, `exact` at
    /// 2 · [`FIT_SAMPLES_PER_SPAN`] places per span.
    pub fn fit(
        breaks: Vec<f64>,
        exact: impl Fn(f64) -> Result<P, SolveError>,
        deviation: impl Fn(f64, P, P) -> f64,
    ) -> Result<(Nurbs<P>, f64), SolveError> {
        refine(breaks, Layout::Open { start: None, end: None }, exact, deviation)
    }

    /// The same, joined C2 to neighbours: the spline meets `start` at the first break and `end` at the last, each
    /// with its value and its first and second derivative. E.g. a fit in chunks, each joined to the one before it,
    /// so that the chunks together are C2 and each depends only on the definition and its predecessor.
    ///
    /// # Preconditions
    /// As for [`Nurbs::fit`].
    ///
    /// # Errors
    /// As for [`Nurbs::fit`].
    ///
    /// # Cost
    /// As for [`Nurbs::fit`].
    pub fn fit_joined(
        breaks: Vec<f64>,
        start: Option<Join<P>>,
        end: Option<Join<P>>,
        exact: impl Fn(f64) -> Result<P, SolveError>,
        deviation: impl Fn(f64, P, P) -> f64,
    ) -> Result<(Nurbs<P>, f64), SolveError> {
        refine(breaks, Layout::Open { start, end }, exact, deviation)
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
        refine(breaks, Layout::Periodic(winding), exact, deviation)
    }
}

/// The places with every span for which `split` holds (asked once per span, in order) halved.
fn halved(spans: &[Place], mut split: impl FnMut(usize) -> bool) -> Vec<Place> {
    let mut out = Vec::with_capacity(2 * spans.len());
    for (i, w) in spans.windows(2).enumerate() {
        out.push(w[0]);
        if split(i) {
            let end = if w[1].interval == w[0].interval {
                w[1].fraction
            } else {
                1.0
            };
            out.push(Place {
                interval: w[0].interval,
                fraction: (w[0].fraction + end) / 2.0,
            });
        }
    }
    out.push(spans[spans.len() - 1]);
    out
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, TAU};

    use pm_numerics::{cos, sin};

    use super::*;

    /// A helix of radius 5 and pitch 3.
    fn helix(t: f64) -> Vec3 {
        Vec3::new(5.0 * cos(t), 5.0 * sin(t), 3.0 * t / TAU)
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
    fn a_joined_fit_meets_its_joins_and_the_accuracy() {
        // The helix on [π, 2π], joined to the exact helix at π and at 2π: value, tangent and curvature of the spline
        // there are those of the helix, so it continues a neighbour C2.
        let join = |t: f64| {
            let d = |k: usize| {
                let (c, s) = (cos(t), sin(t));
                match k {
                    1 => Vec3::new(-5.0 * s, 5.0 * c, 3.0 / TAU),
                    _ => Vec3::new(-5.0 * c, -5.0 * s, 0.0),
                }
            };
            [helix(t), d(1), d(2)]
        };
        let half = TAU / 2.0;
        let breaks: Vec<f64> = (0..=3).map(|i| half + half * i as f64 / 3.0).collect();
        for (start, end) in [
            (Some(join(half)), None),
            (None, Some(join(TAU))),
            (Some(join(half)), Some(join(TAU))),
        ] {
            let (c, error) = Nurbs::fit_joined(breaks.clone(), start, end, |t| Ok(helix(t)), distance).expect("smooth");
            assert!(error <= FIT_ACCURACY);
            for (join, t) in [(start, half), (end, TAU)] {
                if let Some(j) = join {
                    let d = c.derivatives_at(t, 2);
                    for k in 0..3 {
                        assert!(d[k].dist(j[k]) < 1e-9 * (1.0 + j[k].length()), "derivative {k} at {t}");
                    }
                }
            }
        }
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
