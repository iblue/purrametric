//! The fit of procedural geometry: a B-spline of degree [`FIT_DEGREE`] with simple knots and without weights through
//! exact points, refined adaptively until it deviates from the exact geometry by at most [`FIT_ACCURACY`]. A fit grows
//! in chunks; each chunk is built only from the definition and its neighbour, whose value and first two derivatives it
//! takes over at the common end, so that the fit is C2 across the chunks and every place has the same bits however
//! far it was evaluated.
//!
//! The steps of a chunk: start knots at the given breaks (the points of the guide); least squares on
//! [`FIT_SAMPLES_PER_SPAN`] exact points per span; the error measured per span at [`FIT_SAMPLES_PER_SPAN`] places
//! between them; every span above [`FIT_ACCURACY`] halved, and again from the least squares; more than
//! [`FIT_MAX_SPANS`] spans fail.
//!
//! Decision: the least squares are solved by the normal equations with the Cholesky decomposition. A row of the
//! collocation matrix of a B-spline has only degree + 1 entries, so AᵀA costs O(rows · (degree + 1)²) and its
//! decomposition O(n³ / 3) for n control points, where the QR decomposition would cost O(rows · n²), about thirty
//! times more for the 9 rows per span of a fit. The collocation matrix with several samples in every span is well
//! conditioned, so squaring its condition loses no accuracy that matters against [`FIT_ACCURACY`].
//!
//! The conditions at an end fix the control points there in closed form, from the knots of a clamped B-spline: the
//! value fixes the end point, the first derivative the next, the second derivative the third. A periodic end
//! expresses its three control points by the three at the start. The least squares then run over the control points
//! that remain free.

use std::collections::BTreeMap;
use std::ops::{Add, Mul, Sub};
use std::sync::Arc;

use pm_numerics::{LINEAR_RESOLUTION, Matrix, SolveError, TENTH, Vec2, Vec3, Vector};

use crate::derivatives::MAX_DERIVATIVE_ORDER;
use crate::knots::KnotVector;
use crate::nurbs::{ControlPoint, Nurbs};

/// The degree of every fit the kernel builds itself. Cubic is the lowest degree with continuous curvature (C2) and
/// cheap to evaluate.
pub const FIT_DEGREE: usize = 3;

/// Places per span at which a fit is built and its error measured. The error of a fit is a smooth function on a cubic
/// span with few extrema, and 8 places hit each; the measured maximum can underestimate the true one between two
/// places, which the margin of [`FIT_ACCURACY`] to the linear resolution (a factor of 10) carries.
pub const FIT_SAMPLES_PER_SPAN: usize = 8;

/// The most spans of a fit per chunk. Guards against endless refinement where a fit does not converge (e.g. near a
/// point where two surfaces touch). Sized by the largest smooth case: a chunk of a guide is at most about a full
/// circle, and a full circle of radius R needs about 2π · (5R / (384 A))^(1/4) cubic spans for the accuracy A
/// (the bound 5/384 · h⁴ · |C⁗| of cubic spline interpolation with |C⁗| = 1/R³). At the edge of the model space
/// (R = 5·10⁵ mm) and A = [`FIT_ACCURACY`] that is about 1,800; the limit leaves twice that as reserve.
pub const FIT_MAX_SPANS: usize = 4096;

/// The largest deviation of a fit from the exact geometry, in mm. It enters the tolerance of an edge and therefore
/// lies a tenth below the linear resolution, like the resolution of the sketch: no tolerance falls below the linear
/// resolution, so a fit does not raise the tolerance of an edge.
pub const FIT_ACCURACY: f64 = LINEAR_RESOLUTION / TENTH;

/// A point of a curve in space with its points in the parameter planes of two surfaces: the seven coordinates a joint
/// fit approximates with one knot vector, so that the curve and both curves in the parameter planes share their
/// parameter.
///
/// # Cost
/// 56 bytes, `Copy`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Joint {
    pub(crate) xyz: Vec3,
    pub(crate) a: Vec2,
    pub(crate) b: Vec2,
}

/// A point a fit approximates: a control point with numbered coordinates, which the least squares solve one by one.
pub trait FitPoint: ControlPoint {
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

impl FitPoint for Joint {
    const COORDINATES: usize = 7;

    /// Coordinate i in the order x, y, z, u_a, v_a, u_b, v_b.
    fn coordinate(&self, i: usize) -> f64 {
        match i {
            0 => self.xyz.x,
            1 => self.xyz.y,
            2 => self.xyz.z,
            3 => self.a.x,
            4 => self.a.y,
            5 => self.b.x,
            6 => self.b.y,
            _ => unreachable!("a joint point has seven coordinates"),
        }
    }

    fn from_coordinates(c: &[f64]) -> Joint {
        Joint {
            xyz: Vec3::new(c[0], c[1], c[2]),
            a: Vec2::new(c[3], c[4]),
            b: Vec2::new(c[5], c[6]),
        }
    }
}

impl Add for Joint {
    type Output = Joint;

    fn add(self, o: Joint) -> Joint {
        Joint {
            xyz: self.xyz + o.xyz,
            a: self.a + o.a,
            b: self.b + o.b,
        }
    }
}

impl Sub for Joint {
    type Output = Joint;

    fn sub(self, o: Joint) -> Joint {
        Joint {
            xyz: self.xyz - o.xyz,
            a: self.a - o.a,
            b: self.b - o.b,
        }
    }
}

impl Mul<f64> for Joint {
    type Output = Joint;

    fn mul(self, s: f64) -> Joint {
        Joint {
            xyz: self.xyz * s,
            a: self.a * s,
            b: self.b * s,
        }
    }
}

impl ControlPoint for Joint {
    const ZERO: Joint = Joint {
        xyz: Vec3::ZERO,
        a: Vec2::ZERO,
        b: Vec2::ZERO,
    };

    /// The scalar product over all seven coordinates.
    fn dot(self, other: Joint) -> f64 {
        self.xyz.dot(other.xyz) + self.a.dot(other.a) + self.b.dot(other.b)
    }
}

/// What an end of a chunk of a fit has to meet.
#[derive(Clone, Copy, Debug)]
pub(crate) enum End<P> {
    /// Nothing: the least squares decide.
    Free,
    /// The value and the first and second derivative there: the end joins C2 to the neighbouring chunk.
    Joined([P; 3]),
    /// Only at the end of the range: value and derivatives equal those at its start, the value moved by the shift
    /// (the winding of a closed curve in a periodic parameter plane). The start must be free.
    Periodic(P),
}

/// A built chunk of a fit: the B-spline and the largest deviation measured.
#[derive(Clone, Debug)]
pub(crate) struct Fitted<P> {
    pub(crate) spline: Nurbs<P>,
    pub(crate) error: f64,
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

    /// A fixed control point.
    fn fixed(value: P) -> Affine<P> {
        Affine {
            terms: Vec::new(),
            constant: value,
        }
    }

    /// self + s · other, terms with the same index combined.
    fn plus(&self, other: &Affine<P>, s: f64) -> Affine<P> {
        let mut terms = self.terms.clone();
        for &(i, c) in &other.terms {
            match terms.iter_mut().find(|(j, _)| *j == i) {
                Some(t) => t.1 += s * c,
                None => terms.push((i, s * c)),
            }
        }
        Affine {
            terms,
            constant: self.constant + other.constant * s,
        }
    }

    /// s · self.
    fn scaled(&self, s: f64) -> Affine<P> {
        Affine {
            terms: self.terms.iter().map(|&(i, c)| (i, s * c)).collect(),
            constant: self.constant * s,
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

/// The step lengths of a clamped B-spline at its start: (h1, h2, g) with x1 = x0 + h1 · C′, x2 = x1 + h2 · (C′ + g ·
/// C″), from the derivative of a B-spline at a clamped end (Piegl–Tiller, The NURBS Book, 3.3).
fn start_steps(knots: &[f64], p: usize) -> (f64, f64, f64) {
    let a = knots[p];
    let p_f = p as f64;
    (
        (knots[p + 1] - a) / p_f,
        (knots[p + 2] - a) / p_f,
        (knots[p + 1] - a) / (p_f - 1.0),
    )
}

/// The same at the end, for the curve run backwards: x_{m−2} = x_{m−1} − e1 · C′, x_{m−3} = x_{m−2} + e2 · (−C′ + g ·
/// C″), with m control points.
fn end_steps(knots: &[f64], p: usize, m: usize) -> (f64, f64, f64) {
    let b = knots[m];
    let p_f = p as f64;
    (
        (b - knots[m - 1]) / p_f,
        (b - knots[m - 2]) / p_f,
        (b - knots[m - 1]) / (p_f - 1.0),
    )
}

/// The control points of a chunk as affine combinations of the free ones, by the conditions at both ends, and the
/// number of free control points. Empty if there are too few control points for both conditions.
fn control_points<P: FitPoint>(knots: &KnotVector, start: End<P>, end: End<P>) -> Option<(Vec<Affine<P>>, usize)> {
    let p = knots.degree();
    let m = knots.count();
    let k = knots.knots();
    let fixed_start = matches!(start, End::Joined(_));
    let fixed_end = !matches!(end, End::Free);
    let needed = if fixed_end { 2 * (p + 1) } else { p + 1 };
    if m < needed {
        return None;
    }
    let mut points: Vec<Option<Affine<P>>> = vec![None; m];
    let (h1, h2, g) = start_steps(k, p);
    if let End::Joined([d0, d1, d2]) = start {
        points[0] = Some(Affine::fixed(d0));
        points[1] = Some(Affine::fixed(d0 + d1 * h1));
        points[2] = Some(Affine::fixed(d0 + d1 * h1 + (d1 + d2 * g) * h2));
    }
    // The free control points: all not fixed by an end, numbered in order.
    let first_free = if fixed_start { 3 } else { 0 };
    let last_free = if fixed_end { m - 3 } else { m };
    let mut free = 0;
    for slot in points.iter_mut().take(last_free).skip(first_free) {
        *slot = Some(Affine::free(free));
        free += 1;
    }
    let (e1, e2, g_end) = end_steps(k, p, m);
    match end {
        End::Free => {}
        End::Joined([d0, d1, d2]) => {
            let x1 = d0 - d1 * e1;
            points[m - 1] = Some(Affine::fixed(d0));
            points[m - 2] = Some(Affine::fixed(x1));
            points[m - 3] = Some(Affine::fixed(x1 + (d2 * g_end - d1) * e2));
        }
        End::Periodic(shift) => {
            assert!(!fixed_start, "a periodic end needs a free start");
            let x = |i: usize| points[i].clone().expect("the start is free");
            let (x0, x1, x2) = (x(0), x(1), x(2));
            // The derivatives at the start: C′ = (x1 − x0) / h1 and g · C″ = (x2 − x1) / h2 − C′.
            let first = x1.plus(&x0, -1.0).scaled(1.0 / h1);
            let bent = x2.plus(&x1, -1.0).scaled(1.0 / h2).plus(&first, -1.0);
            let last = x0.shifted(shift);
            let before = last.plus(&first, -e1);
            // −C′ + g_end · C″ at the end, with the same C′ and C″.
            let bend = first.scaled(-1.0).plus(&bent, g_end / g);
            points[m - 1] = Some(last);
            points[m - 2] = Some(before.clone());
            points[m - 3] = Some(before.plus(&bend, e2));
        }
    }
    let points = points
        .into_iter()
        .map(|p| p.expect("every control point is free or fixed by an end"))
        .collect();
    Some((points, free))
}

/// A place in the range of a chunk: the fraction `fraction` of the way through the interval `interval` between two of
/// the breaks the fit started with. Every fraction is dyadic (halving and the places of the samples divide by powers
/// of two), so the same place has the same parameter, bit for bit, however often its span was halved: an exact point
/// computed in one round serves every later one.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Place {
    interval: usize,
    fraction: f64,
}

/// The places and parameters of a chunk with its exact points, computed once per place.
struct Places<'f, F, P> {
    breaks: &'f [f64],
    exact: F,
    known: BTreeMap<(usize, u64), P>,
}

impl<P: FitPoint, F: Fn(f64) -> Result<P, SolveError>> Places<'_, F, P> {
    /// The parameter of a place; at the start of an interval its break itself.
    fn t(&self, p: Place) -> f64 {
        if p.fraction == 0.0 {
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
/// # Errors
/// [`SolveError::Singular`] if the normal equations are singular.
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
    let mut normal = Matrix::zeros(free, free);
    let mut rhs = vec![Vector::zeros(free); P::COORDINATES];
    let mut row: Vec<(usize, f64)> = Vec::new();
    for &(t, exact) in samples {
        let basis = knots.basis(t, 0);
        let mut target = exact;
        row.clear();
        for r in 0..=knots.degree() {
            let n = basis.at(0, r);
            let point = &points[(basis.first() + r as isize + offset) as usize];
            target = target - point.constant * n;
            for &(i, c) in &point.terms {
                match row.iter_mut().find(|(j, _)| *j == i) {
                    Some(e) => e.1 += n * c,
                    None => row.push((i, n * c)),
                }
            }
        }
        for &(i, ci) in &row {
            for &(j, cj) in &row {
                normal[(i, j)] += ci * cj;
            }
            for (k, side) in rhs.iter_mut().enumerate() {
                side[i] += ci * target.coordinate(k);
            }
        }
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
    /// Clamped knots, with the conditions at both ends.
    Open(End<P>, End<P>),
    /// A periodic knot vector over one period, the control points running around and moving by the winding per
    /// period (see [`Nurbs::wound`]).
    Periodic(P),
}

/// The fit of a chunk over the range of `breaks` (ascending, at least two): start knots at the breaks, conditions
/// `start` and `end`, built against `exact` and measured with `deviation(t, fitted, exact)`.
///
/// # Preconditions
/// `breaks` ascend and differ by more than the parameter resolution; `start` is not periodic.
///
/// # Errors
/// [`SolveError::NotConverged`] if more than [`FIT_MAX_SPANS`] spans would be needed or two knots come within the
/// parameter resolution; the error of `exact` where it fails; [`SolveError::Singular`] if the least squares have no
/// unique solution.
///
/// # Cost
/// Per round the normal equations, O(n · degree²) for n control points, and `exact` once at every place not seen in
/// an earlier round: [`FIT_SAMPLES_PER_SPAN`] samples and as many places of measurement per span in the first round,
/// in later ones only the places of measurement of the halved spans. A few rounds, each halving the spans that are
/// too far off.
pub(crate) fn fit<P: FitPoint>(
    breaks: Vec<f64>,
    start: End<P>,
    end: End<P>,
    exact: impl Fn(f64) -> Result<P, SolveError>,
    deviation: impl Fn(f64, P, P) -> f64,
) -> Result<Fitted<P>, SolveError> {
    assert!(
        !matches!(start, End::Periodic(_)),
        "only the end of a fit can be periodic"
    );
    refine(breaks, Layout::Open(start, end), exact, deviation)
}

/// The fit of [`fit`] for both layouts: start knots at `breaks`, refined until it meets [`FIT_ACCURACY`].
fn refine<P: FitPoint>(
    breaks: Vec<f64>,
    layout: Layout<P>,
    exact: impl Fn(f64) -> Result<P, SolveError>,
    deviation: impl Fn(f64, P, P) -> f64,
) -> Result<Fitted<P>, SolveError> {
    assert!(
        breaks.len() >= 2 && breaks.windows(2).all(|w| w[0] < w[1]),
        "a fit needs ascending breaks, got {breaks:?}"
    );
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
            Layout::Open(start, end) => {
                let mut knots = vec![ts[0]; FIT_DEGREE];
                knots.extend_from_slice(&ts);
                knots.extend(std::iter::repeat_n(ts[n], FIT_DEGREE));
                let knots = Arc::new(KnotVector::new(FIT_DEGREE, knots, false).map_err(|_| SolveError::NotConverged)?);
                control_points(&knots, start, end).map(|(points, free)| (knots, points, 0, free))
            }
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
            Layout::Open(..) => {
                let control: Vec<P> = points.iter().map(|p| p.value(&solved)).collect();
                Nurbs::new(knots, control, Vec::new())
            }
            Layout::Periodic(winding) => Nurbs::wound(knots, solved, Vec::new(), winding),
        }
        .map_err(|_| SolveError::NotConverged)?;
        let mut errors = Vec::with_capacity(n);
        for w in spans.windows(2) {
            let mut worst: f64 = 0.0;
            for k in 0..FIT_SAMPLES_PER_SPAN {
                let p = within(w[0], w[1], k, true);
                let t = places.t(p);
                worst = worst.max(deviation(t, spline.eval(t), places.exact(p)?));
            }
            errors.push(worst);
        }
        let error = errors.iter().fold(0.0, |m: f64, &e| m.max(e));
        if error <= FIT_ACCURACY {
            return Ok(Fitted { spline, error });
        }
        let mut span = 0;
        spans = halved(&spans, |_| {
            let bad = errors[span] > FIT_ACCURACY;
            span += 1;
            bad
        });
    }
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
    let knots = Arc::new(KnotVector::new(FIT_DEGREE, ts.to_vec(), true).map_err(|_| SolveError::NotConverged)?);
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
    /// [`SolveError::NotConverged`] if more than [`FIT_MAX_SPANS`] spans would be needed; the error of `exact` where
    /// it fails; [`SolveError::Singular`] if the least squares have no unique solution.
    ///
    /// # Cost
    /// As for the fits of procedural geometry: a few rounds of the normal equations, `exact` at
    /// 2 · [`FIT_SAMPLES_PER_SPAN`] places per span.
    pub fn fit(
        breaks: Vec<f64>,
        exact: impl Fn(f64) -> Result<P, SolveError>,
        deviation: impl Fn(f64, P, P) -> f64,
    ) -> Result<(Nurbs<P>, f64), SolveError> {
        let f = refine(breaks, Layout::Open(End::Free, End::Free), exact, deviation)?;
        Ok((f.spline, f.error))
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
        let f = refine(breaks, Layout::Periodic(winding), exact, deviation)?;
        Ok((f.spline, f.error))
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

/// The value and the first two derivatives of a fitted spline at t: what a neighbouring chunk joins to.
pub(crate) fn joint_at<P: FitPoint>(spline: &Nurbs<P>, t: f64) -> [P; 3] {
    const { assert!(MAX_DERIVATIVE_ORDER >= 2, "a C2 join needs the second derivative") };
    let d = spline.derivatives_at(t, 2);
    [d[0], d[1], d[2]]
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_numerics::{cos, sin};

    use super::*;

    /// A helix of radius 5 and pitch 3 with the angle and the height as the "parameter planes".
    fn helix(t: f64) -> Joint {
        Joint {
            xyz: Vec3::new(5.0 * cos(t), 5.0 * sin(t), 3.0 * t / TAU),
            a: Vec2::new(t, 3.0 * t / TAU),
            b: Vec2::new(cos(t), sin(t)),
        }
    }

    fn distance(_: f64, f: Joint, e: Joint) -> f64 {
        (f.xyz - e.xyz)
            .length()
            .max((f.a - e.a).length())
            .max((f.b - e.b).length())
    }

    fn breaks(n: usize, t1: f64) -> Vec<f64> {
        (0..=n).map(|i| t1 * i as f64 / n as f64).collect()
    }

    #[test]
    fn a_free_fit_meets_the_accuracy() {
        let f = fit(breaks(6, TAU), End::Free, End::Free, |t| Ok(helix(t)), distance).expect("a smooth curve");
        assert!(f.error <= FIT_ACCURACY);
        for i in 0..=50 {
            let t = TAU * i as f64 / 50.0;
            assert!(distance(t, f.spline.eval(t), helix(t)) < 2.0 * FIT_ACCURACY, "at {t}");
        }
    }

    #[test]
    fn a_joined_start_takes_over_the_value_and_the_derivatives() {
        let first = fit(breaks(4, 2.0), End::Free, End::Free, |t| Ok(helix(t)), distance).expect("smooth");
        let join = joint_at(&first.spline, 2.0);
        let second = fit(
            vec![2.0, 3.0, 4.0, 5.0],
            End::Joined(join),
            End::Free,
            |t| Ok(helix(t)),
            distance,
        )
        .expect("smooth");
        let there = joint_at(&second.spline, 2.0);
        for (x, y) in join.iter().zip(&there) {
            assert!(distance(0.0, *x, *y) < 1e-9, "{x:?} against {y:?}");
        }
        assert!(second.error <= FIT_ACCURACY);
    }

    #[test]
    fn a_joined_end_takes_over_the_value_and_the_derivatives() {
        let later = fit(breaks(4, 2.0), End::Free, End::Free, |t| Ok(helix(t)), distance).expect("smooth");
        let join = joint_at(&later.spline, 0.0);
        let earlier = fit(
            vec![-3.0, -2.0, -1.0, 0.0],
            End::Free,
            End::Joined(join),
            |t| Ok(helix(t)),
            distance,
        )
        .expect("smooth");
        let there = joint_at(&earlier.spline, 0.0);
        for (x, y) in join.iter().zip(&there) {
            assert!(distance(0.0, *x, *y) < 1e-9, "{x:?} against {y:?}");
        }
    }

    #[test]
    fn a_periodic_end_closes_with_the_winding() {
        // The angle winds once: the end lies one period further in u_a and in the height.
        let winding = helix(TAU) - helix(0.0);
        let f = fit(
            breaks(5, TAU),
            End::Free,
            End::Periodic(winding),
            |t| Ok(helix(t)),
            distance,
        )
        .expect("smooth");
        let (s, e) = (joint_at(&f.spline, 0.0), joint_at(&f.spline, TAU));
        assert!(distance(0.0, e[0] - winding, s[0]) < 1e-12);
        assert!(distance(0.0, e[1], s[1]) < 1e-9);
        assert!(distance(0.0, e[2], s[2]) < 1e-9);
        assert!(f.error <= FIT_ACCURACY);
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
    fn a_failing_exact_point_fails_the_fit() {
        let failing = |t: f64| {
            if t > 1.0 {
                Err(SolveError::NotConverged)
            } else {
                Ok(helix(t))
            }
        };
        assert!(fit(breaks(2, 2.0), End::Free, End::Free, failing, distance).is_err());
    }
}
