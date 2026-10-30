//! Distances of curves: the projection of a point onto a curve and the largest distance between two curves.
//!
//! The general way samples [`DISTANCE_SAMPLES`] start values per span and refines from each; the closed forms of line
//! and circle are optimizations that give the same result within the tolerance and are tested against it.

use std::borrow::Cow;
use std::f64::consts::TAU;

use pm_geometry::{Circle, Curve, CurveDerivatives, CurveEval, Line, representative_from};
use pm_numerics::{Box3, Newton, Roots, Vec3, is_finite_range};
use pm_trace::{Counter, Trace};

use crate::{DISTANCE_SAMPLES, DistanceCheck, PROJECTION_TARGET};

/// The projection of a point onto a curve over [t0, t1]: (t, distance).
pub(crate) fn project(curve: &Curve, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
    Onto::new(curve, t0, t1).project(point)
}

/// The spans of a curve over a range, each with the box of the curve over it, and the union of these boxes: where the
/// curve lies, span by span. The general projection onto the curve visits its spans by these boxes, and the
/// intersection of two curves tells by them which spans of one come near the other.
///
/// Invariant: `bounds` ascend from the start to the end of the range, as [`CurveEval::spans`] delivers them, and hold
/// one more value than `boxes`; box i holds the curve over [bounds[i], bounds[i + 1]] (the first and the last may hold
/// it over the whole span the range cuts them from, see [`CurveEval::span_boxes`]: every use, the order of the general
/// projection and the spans near another curve, needs boxes that hold the curve, not tight ones); `whole` is the union
/// of the boxes. Established by [`SpanBoxes::new`].
///
/// # Cost
/// Per span a box and its bound: 56 bytes; two allocations.
#[derive(Clone, Debug)]
pub(crate) struct SpanBoxes<'c> {
    curve: &'c Curve,
    bounds: Vec<f64>,
    boxes: Vec<Box3>,
    whole: Box3,
}

impl<'c> SpanBoxes<'c> {
    /// The spans of `curve` over [t0, t1] with their boxes.
    ///
    /// # Preconditions
    /// t0 <= t1, both finite; the range lies in the domain of the curve ([`CurveEval::domain`]), where every span has
    /// points and so a box that is not empty.
    ///
    /// # Cost
    /// The spans and their boxes ([`CurveEval::span_boxes`], kept by a curve that keeps them), two allocations.
    pub(crate) fn new(curve: &'c Curve, t0: f64, t1: f64) -> SpanBoxes<'c> {
        assert!(
            is_finite_range(t0, t1),
            "the boxes of the spans of a curve need a finite range t0 <= t1, got [{t0}, {t1}]"
        );
        let bounds = curve.spans(t0, t1);
        let boxes = curve.span_boxes(t0, t1);
        assert_eq!(
            boxes.len() + 1,
            bounds.len().max(1),
            "a box per span of a curve over [{t0}, {t1}]"
        );
        assert!(
            boxes.iter().all(|b| !b.is_empty()),
            "the range [{t0}, {t1}] of the boxes of the spans of a curve lies in its domain, {:?}",
            curve.domain(t0, t1)
        );
        let whole = boxes.iter().fold(Box3::empty(), |w, b| w.union(b));
        SpanBoxes {
            curve,
            bounds,
            boxes,
            whole,
        }
    }

    /// The curve.
    pub(crate) fn curve(&self) -> &'c Curve {
        self.curve
    }

    /// The range (t0, t1): the first and the last bound.
    pub(crate) fn range(&self) -> (f64, f64) {
        let last = self.bounds.len() - 1;
        (self.bounds[0], self.bounds[last])
    }

    /// The bounds of the spans, ascending from the start to the end of the range.
    pub(crate) fn bounds(&self) -> &[f64] {
        &self.bounds
    }

    /// The box of the curve over each span, in the order of the spans.
    pub(crate) fn boxes(&self) -> &[Box3] {
        &self.boxes
    }

    /// The union of the boxes of the spans: a box of the curve over the range.
    pub(crate) fn whole(&self) -> &Box3 {
        &self.whole
    }
}

/// A curve over [t0, t1] prepared for projections onto it: for a curve without a closed form the boxes of its spans,
/// computed once, so that many projections onto the same curve (the separations of the general ways) do not compute
/// them again.
///
/// Invariant: `spans` holds the boxes of the spans over [t0, t1] for every curve without a closed form, and for a curve
/// with one only where it is prepared for the general way. Established by [`Onto::new`] and [`Onto::general`].
///
/// # Cost
/// For a curve without a closed form its [`SpanBoxes`]; nothing otherwise.
pub(crate) struct Onto<'c> {
    curve: &'c Curve,
    t0: f64,
    t1: f64,
    spans: Option<SpanBoxes<'c>>,
}

impl<'c> Onto<'c> {
    /// `curve` over [t0, t1], prepared.
    ///
    /// # Preconditions
    /// t0 <= t1; the range is finite for a curve without a closed form.
    pub(crate) fn new(curve: &'c Curve, t0: f64, t1: f64) -> Onto<'c> {
        assert!(t0 <= t1, "a projection needs t0 <= t1, got [{t0}, {t1}]");
        match curve {
            Curve::Line(_) | Curve::Circle(_) => Onto {
                curve,
                t0,
                t1,
                spans: None,
            },
            Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Intersection(_) | Curve::Surface(_) => {
                Onto::general(curve, t0, t1)
            }
        }
    }

    /// `curve` over [t0, t1] prepared for the general projection: the boxes of its spans.
    ///
    /// # Preconditions
    /// The range is finite.
    fn general(curve: &'c Curve, t0: f64, t1: f64) -> Onto<'c> {
        Onto {
            curve,
            t0,
            t1,
            spans: Some(SpanBoxes::new(curve, t0, t1)),
        }
    }

    /// The boxes of the spans of the curve over its range: those prepared for the general projection, or, for a curve
    /// with a closed form, which prepares none, computed now.
    ///
    /// Decision: borrowed where prepared, owned where computed here ([`Cow`]). The intersection of two curves needs
    /// the boxes of both, and the general projection onto a curve without a closed form has them already; a curve with
    /// a closed form has a few spans, whose boxes cost little. Rejected: preparing them for every curve, which would
    /// cost each projection onto a line or a circle a box it never uses; computing them in the intersection again,
    /// which would compute the boxes of a long curve twice.
    ///
    /// # Preconditions
    /// The range is finite.
    ///
    /// # Cost
    /// Nothing for a curve without a closed form; otherwise [`SpanBoxes::new`].
    pub(crate) fn span_boxes(&self) -> Cow<'_, SpanBoxes<'c>> {
        match &self.spans {
            Some(spans) => Cow::Borrowed(spans),
            None => Cow::Owned(SpanBoxes::new(self.curve, self.t0, self.t1)),
        }
    }

    /// The projection of `point`: (t, distance), in closed form where there is one.
    pub(crate) fn project(&self, point: Vec3) -> (f64, f64) {
        Trace::count(Counter::Projections, 1);
        match self.curve {
            Curve::Line(line) => project_line(line, point, self.t0, self.t1),
            Curve::Circle(circle) => project_circle(circle, point, self.t0, self.t1),
            Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Intersection(_) | Curve::Surface(_) => {
                self.project_general(point)
            }
        }
    }
}

/// The foot (p − o) · d, clamped into the range: the squared distance is a convex quadratic in t.
fn project_line(line: &Line, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
    let t = (point - line.origin()).dot(line.direction()).clamp(t0, t1);
    (t, point.dist(line.eval(t)))
}

/// The angle of `point` about the axis, as the first representative from t0 on if it lies in the range: the distance
/// to the circle grows with the angle from there, up to the opposite angle. Otherwise the nearer end, on equal
/// distances t0. On the axis every point is nearest; then t0.
fn project_circle(circle: &Circle, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
    assert!(
        is_finite_range(t0, t1),
        "a projection onto a circle needs a finite range t0 <= t1, got [{t0}, {t1}]"
    );
    let l = circle.frame().local(point);
    if l.x == 0.0 && l.y == 0.0 {
        return (t0, point.dist(circle.eval(t0)));
    }
    let angle = l.azimuth();
    let first = representative_from(angle, t0, TAU);
    if first <= t1 {
        return (first, point.dist(circle.eval(first)));
    }
    nearer_end(circle, point, t0, t1)
}

/// The nearer of the two ends; on equal distances t0.
fn nearer_end(curve: &impl CurveEval, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
    let (d0, d1) = (point.dist(curve.eval(t0)), point.dist(curve.eval(t1)));
    if d1 < d0 { (t1, d1) } else { (t0, d0) }
}

/// True if the piece of `curve` over [t0, t1] is longer than `tol`: its end or its middle lies farther than `tol`
/// from its start. The middle counts too, so that a whole closed curve, whose ends are one point, is long.
pub(crate) fn is_longer_than(curve: &Curve, t0: f64, t1: f64, tol: f64) -> bool {
    let start = curve.eval(t0);
    start.dist(curve.eval(t1)) > tol || start.dist(curve.eval((t0 + t1) / 2.0)) > tol
}

/// The start values of the general ways (projections, distances, checks) on a range divided into `spans`:
/// [`DISTANCE_SAMPLES`] equal pieces per span, from the start of each span, and the end of the last.
///
/// # Preconditions
/// `spans` is not empty and ascending, as [`CurveEval::spans`] delivers it.
///
/// # Cost
/// One allocation of spans · [`DISTANCE_SAMPLES`] + 1 values.
pub(crate) fn distance_samples(spans: &[f64]) -> Vec<f64> {
    let last = *spans.last().expect("spans contain the ends of the range");
    let mut samples = Vec::with_capacity(spans.len() * DISTANCE_SAMPLES + 1);
    for w in spans.windows(2) {
        for j in 0..DISTANCE_SAMPLES {
            samples.push(w[0] + (w[1] - w[0]) * (j as f64 / DISTANCE_SAMPLES as f64));
        }
    }
    samples.push(last);
    samples
}

/// The start values of the general way on `curve` over [t0, t1]: [`distance_samples`] of its spans.
pub(crate) fn samples(curve: &Curve, t0: f64, t1: f64) -> Vec<f64> {
    distance_samples(&curve.spans(t0, t1))
}

impl Onto<'_> {
    /// The general projection: per span the distance at its start values and its end; from every one of them where
    /// that distance is a local minimum among them (not larger than the one before, smaller than the one after, the
    /// ends of the span towards its inside) Newton on f(t) = (C − p) · C′ with f′ = C′ · C′ + (C − p) · C″, bounded
    /// by the span, but from an end only where the distance falls into the span (f < 0 at its start, f > 0 at its
    /// end); the ends and the start values themselves are candidates too. A start from which Newton does not converge
    /// contributes only itself. The smallest distance wins, on equal distances the smallest parameter.
    ///
    /// Decision: no Newton from an end where the distance grows into the span. Its minimum over the span lies at that
    /// end, and the root of f, if any, beyond it in the span next to it: Newton steps across the bound, is held there
    /// and shrinks its step until it gives up, a failure that contributed only the end, which is a candidate anyway.
    /// On the contact curves of a round these were all but six of eighteen thousand failed projections, each some
    /// thirty evaluations. The slope comes with the distance from the same evaluation of the end. Rejected: leaving
    /// it to Newton to fail faster, which still costs the evaluations of its first step and its shrinks.
    ///
    /// Deviation: the documentation starts Newton from every start value. Newton from a start value on the falling or
    /// rising flank of a basin converges to the minimum of that basin, which the start value at the bottom of the
    /// sampled distance reaches as well; a basin between two start values that shows no local minimum among them
    /// escapes both. The evaluations at the start values cost a fraction of a Newton solve, usually one per span
    /// remains instead of [`DISTANCE_SAMPLES`].
    ///
    /// The spans are visited by the distance of their boxes from the point, nearest first, and a span whose box lies
    /// farther than the best candidate so far is left out: every candidate of a span lies in its box, because Newton
    /// stays in its span, so leaving it out changes nothing. A projection onto a long curve then costs Newton on the
    /// few spans near the point, not on all.
    ///
    /// # Cost
    /// [`DISTANCE_SAMPLES`] + 1 evaluations (with the first derivative at the ends) and Newton from the local minima
    /// among them, usually one, on every span whose box comes within the best distance; one allocation for the order
    /// of the spans.
    fn project_general(&self, point: Vec3) -> (f64, f64) {
        let curve = self.curve;
        let spans = self
            .spans
            .as_ref()
            .expect("a curve projected the general way is prepared with the boxes of its spans");
        let mut best = nearer_end(curve, point, self.t0, self.t1);
        let mut order: Vec<(f64, usize)> = spans
            .boxes
            .iter()
            .enumerate()
            .map(|(i, b)| (b.distance_to(point), i))
            .collect();
        order.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        for (reach, i) in order {
            if reach > best.1 {
                break;
            }
            let (w0, w1) = (spans.bounds[i], spans.bounds[i + 1]);
            let mut consider = |t: f64, d: f64| {
                if d < best.1 || (d == best.1 && t < best.0) {
                    best = (t, d);
                }
            };
            let at = |j: usize| {
                if j == DISTANCE_SAMPLES {
                    w1
                } else {
                    w0 + (w1 - w0) * (j as f64 / DISTANCE_SAMPLES as f64)
                }
            };
            let mut distances = [0.0; DISTANCE_SAMPLES + 1];
            // Whether the distance falls into the span at its start and at its end.
            let mut inwards = [false; 2];
            for (j, d) in distances.iter_mut().enumerate() {
                if j == 0 || j == DISTANCE_SAMPLES {
                    let c = curve.derivatives(at(j), 1);
                    *d = point.dist(c.at(0));
                    inwards[usize::from(j > 0)] = falls_into(&c, point, j == 0);
                } else {
                    *d = point.dist(curve.eval(at(j)));
                }
            }
            for j in 0..=DISTANCE_SAMPLES {
                let start = at(j);
                consider(start, distances[j]);
                // The ends of the span count as minima towards the inside: a minimum beyond an end is that of the
                // neighbouring span.
                let falling = j == 0 || distances[j] <= distances[j - 1];
                let rising = j == DISTANCE_SAMPLES || distances[j] < distances[j + 1];
                let into = match j {
                    0 => inwards[0],
                    DISTANCE_SAMPLES => inwards[1],
                    _ => true,
                };
                if falling
                    && into
                    && rising
                    && let Some(t) = newton_foot(curve, point, start, w0, w1)
                {
                    consider(t, point.dist(curve.eval(t)));
                }
            }
        }
        best
    }
}

/// True if the distance from `point` falls into a range at its end where the curve has the derivatives `at` (at least
/// of order 1): D′ = (C − p) · C′ of D = ½·distance² is negative at its start (`start`), positive at its end. Where it
/// grows into the range instead, the end is the foot over the range near it, and Newton from it would step across the
/// end and stay held there ([`Newton::solve`]).
fn falls_into(at: &CurveDerivatives, point: Vec3, start: bool) -> bool {
    let slope = (at.at(0) - point).dot(at.at(1));
    if start { slope < 0.0 } else { slope > 0.0 }
}

/// The foot of `point` on `curve` by Newton from `start` on f(t) = (C − p) · C′ with f′ = C′ · C′ + (C − p) · C″,
/// bounded by [w0, w1]; empty where the curve stands still at `start` or Newton does not converge.
fn newton_foot(curve: &Curve, point: Vec3, start: f64, w0: f64, w1: f64) -> Option<f64> {
    let speed = curve.derivative(start).length();
    if speed == 0.0 {
        return None;
    }
    let gradient = |x: &[f64; 1]| {
        let (slope, curvature) = curve.derivatives(x[0], 2).squared_distance_derivatives(point);
        ([slope], [[curvature]])
    };
    Newton::solve(gradient, [start], [w0], [w1], PROJECTION_TARGET * speed)
        .ok()
        .map(|[t]| t)
}

/// The foot of `point` on `curve` over [t0, t1] and its distance, by Newton from `start` alone with the ends as
/// candidates: the projection onto a short piece of a curve near which the point is known to lie (e.g. between two
/// nodes of the guide of an intersection), without the start values of every span. A start at an end from which the
/// distance grows into the range is the foot: the point lies beyond that end, where Newton could not take a step.
/// Where Newton does not converge, the general projection.
///
/// # Preconditions
/// t0 ≤ t1, finite; `start` lies in [t0, t1].
///
/// # Cost
/// Newton from one start value and two evaluations at the ends; [`project`] where it fails.
pub(crate) fn project_from(curve: &Curve, point: Vec3, t0: f64, t1: f64, start: f64) -> (f64, f64) {
    assert!(
        t0 <= start && start <= t1,
        "a projection starts in its range [{t0}, {t1}], got {start}"
    );
    if start == t0 || start == t1 {
        let d = curve.derivatives(start, 1);
        if !falls_into(&d, point, start == t0) {
            return (start, point.dist(d.at(0)));
        }
    }
    let Some(t) = newton_foot(curve, point, start, t0, t1) else {
        return project(curve, point, t0, t1);
    };
    let foot = (t, point.dist(curve.eval(t)));
    let end = nearer_end(curve, point, t0, t1);
    if end.1 < foot.1 { end } else { foot }
}

/// The separation of `a` at t from `b` over [s0, s1]: the foot s, the distance d, and D′ and D″ of D(t) = ½·d².
///
/// D′ = (A − B) · A′ by the envelope theorem (the foot is a minimum in s). D″ = A′ · A′ + (A − B) · A″ − (A′ · B′) · s′
/// with s′ = (A′ · B′) / (B′ · B′ − (A − B) · B″) from differentiating (A − B) · B′ = 0, where the foot lies inside
/// the range; at an end s′ = 0. Where the denominator is not positive (beyond a centre of curvature of b) the last
/// term is left out; the root searches that use D″ are safeguarded and need only a usable slope.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Separation {
    pub(crate) s: f64,
    pub(crate) distance: f64,
    pub(crate) slope: f64,
    pub(crate) curvature: f64,
}

impl Separation {
    /// The derivative of the distance d itself: D′ / d, since D = ½·d²; 0 where the curves meet, where d has none.
    pub(crate) fn distance_slope(&self) -> f64 {
        if self.distance > 0.0 {
            self.slope / self.distance
        } else {
            0.0
        }
    }
}

pub(crate) fn separation(a: &Curve, b: &Onto<'_>, t: f64) -> Separation {
    let (s0, s1) = (b.t0, b.t1);
    let da = a.derivatives(t, 2);
    let (s, distance) = b.project(da.at(0));
    let db = b.curve.derivatives(s, 2);
    let offset = da.at(0) - db.at(0);
    let (slope, mut curvature) = da.squared_distance_derivatives(db.at(0));
    let denominator = db.at(1).dot(db.at(1)) - offset.dot(db.at(2));
    if s > s0 && s < s1 && denominator > 0.0 {
        let coupling = da.at(1).dot(db.at(1));
        curvature -= coupling * coupling / denominator;
    }
    Separation {
        s,
        distance,
        slope,
        curvature,
    }
}

/// D′ and D″ of the separation of `a` at `x` from `b` (see [`Separation`]): the function whose roots the searches for
/// the extremes of the distance refine.
pub(crate) fn separation_slope(a: &Curve, b: &Onto<'_>, x: f64) -> (f64, f64) {
    let s = separation(a, b, x);
    (s.slope, s.curvature)
}

/// The largest distance of `a` over [t0, t1] from `b`, prepared over its range: at every start value, and at the
/// local maxima between start values where D′ changes from positive to negative, found by the safeguarded root search
/// on D′. Stops at the first point farther than `tol`, in the order of the start values. A bracket whose root search
/// fails (only for values that are not numbers) contributes its start values only. `b` is prepared by the caller, so
/// that many checks against the same curve (the chains of points of an intersection) prepare it once.
///
/// # Cost
/// O(spans · [`DISTANCE_SAMPLES`]) projections onto `b`, plus a root search per local maximum.
pub(crate) fn max_distance_between(a: &Curve, b: &Onto<'_>, t0: f64, t1: f64, tol: f64) -> DistanceCheck {
    assert!(tol > 0.0, "a tolerance is positive, got {tol}");
    let ts = samples(a, t0, t1);
    let mut largest: f64 = 0.0;
    let mut previous: Option<(f64, Separation)> = None;
    for &t in &ts {
        let here = separation(a, b, t);
        if here.distance > tol {
            return DistanceCheck::Exceeds(a.eval(t), here.distance);
        }
        largest = largest.max(here.distance);
        if let Some((tp, before)) = previous
            && before.slope > 0.0
            && here.slope < 0.0
            && let Ok(x) = Roots::find_in(|x| separation_slope(a, b, x), tp, t, 0.0)
        {
            let d = separation(a, b, x).distance;
            if d > tol {
                return DistanceCheck::Exceeds(a.eval(x), d);
            }
            largest = largest.max(d);
        }
        previous = Some((t, here));
    }
    DistanceCheck::Within(largest)
}

/// The largest distance of `a` over [t0, t1] from `b` over [s0, s1].
pub(crate) fn max_distance_to_piece(
    a: &Curve,
    b: &Curve,
    t0: f64,
    t1: f64,
    s0: f64,
    s1: f64,
    tol: f64,
) -> DistanceCheck {
    assert!(
        is_finite_range(t0, t1) && is_finite_range(s0, s1),
        "the largest distance needs finite ranges, got [{t0}, {t1}] and [{s0}, {s1}]"
    );
    max_distance_between(a, &Onto::new(b, s0, s1), t0, t1, tol)
}

/// The largest distance of `a` over [t0, t1] from the whole of `b`.
pub(crate) fn max_distance_to_curve(a: &Curve, b: &Curve, t0: f64, t1: f64, tol: f64) -> DistanceCheck {
    assert!(
        is_finite_range(t0, t1),
        "the largest distance needs a finite range, got [{t0}, {t1}]"
    );
    let (s0, s1) = b.principal_range(f64::NEG_INFINITY, f64::INFINITY);
    max_distance_between(a, &Onto::new(b, s0, s1), t0, t1, tol)
}

/// See [`crate::GeometricAlgorithmsCurve::parameter_map`].
pub(crate) fn parameter_map(
    curve: &Curve,
    (t0, t1): (f64, f64),
    other: &Curve,
    (s0, s1): (f64, f64),
    tol: f64,
) -> Option<(f64, f64)> {
    assert!(s0 < s1, "a map of parameters needs s0 < s1, got [{s0}, {s1}]");
    assert!(tol > 0.0, "a tolerance is positive, got {tol}");
    let middle = (s0 + s1) / 2.0;
    let (tm, d) = project(curve, other.eval(middle), t0, t1);
    if d > tol {
        return None;
    }
    let along = curve.derivative(tm);
    let a = other.derivative(middle).dot(along) / along.dot(along);
    if a == 0.0 || !a.is_finite() {
        return None;
    }
    let b = tm - a * middle;
    (0..=PARAMETER_MAP_CHECKS)
        .map(|k| s0 + (s1 - s0) * k as f64 / PARAMETER_MAP_CHECKS as f64)
        .all(|s| curve.eval(a * s + b).dist(other.eval(s)) <= tol)
        .then_some((a, b))
}

/// Intervals of the range of the other curve at whose ends [`parameter_map`] checks the map: the ends, the quarters
/// and the middle. The map of a line on a line and of a circle on the same circle is affine and passes everywhere if
/// it passes at two places; four intervals find a curve that only touches or crosses at the middle, and a map that
/// is not affine (a curve with another parametrization) parts from it between the ends.
const PARAMETER_MAP_CHECKS: usize = 4;

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use std::sync::Arc;

    use pm_geometry::{Ellipse, Frame, KnotVector, NurbsCurve};
    use pm_numerics::{LINEAR_RESOLUTION, cos, sin};
    use pm_trace::{TraceLevel, monotonic_clock};

    use super::*;

    fn frame() -> Frame {
        Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel")
    }

    fn points() -> Vec<Vec3> {
        let mut points = Vec::new();
        for i in 0..7 {
            for j in 0..5 {
                let (x, y) = (i as f64 - 3.0, j as f64 - 2.0);
                points.push(Vec3::new(x * 1.3, y * 1.1 + 0.2, 0.3 * x - 0.7));
            }
        }
        points
    }

    /// The spans of `spans` hold their curve: every start value of a span lies in its box (within the linear
    /// resolution, as the exact box of a conic is rounded), and every box in the union.
    fn holds_its_curve(spans: &SpanBoxes<'_>) {
        assert_eq!(spans.bounds().len(), spans.boxes().len() + 1);
        for (w, b) in spans.bounds().windows(2).zip(spans.boxes()) {
            assert!(w[0] < w[1], "{:?}", spans.bounds());
            for t in distance_samples(w) {
                assert!(
                    b.expanded(LINEAR_RESOLUTION).contains(spans.curve().eval(t)),
                    "{t} beyond {b:?}"
                );
            }
            assert_eq!(spans.whole().union(b), *spans.whole());
        }
    }

    #[test]
    fn the_boxes_of_the_spans_hold_the_curve_over_its_range() {
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        let spans = SpanBoxes::new(&ellipse, 0.3, 4.0);
        assert_eq!(spans.range(), (0.3, 4.0));
        assert_eq!(spans.boxes().len(), 3);
        holds_its_curve(&spans);
    }

    #[test]
    fn the_boxes_of_the_spans_are_those_prepared_for_the_general_projection_or_computed_for_a_closed_form() {
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        let circle = Curve::Circle(Circle::new(frame(), 2.0));
        for (curve, prepared) in [(&ellipse, true), (&circle, false)] {
            let onto = Onto::new(curve, 0.3, 4.0);
            let spans = onto.span_boxes();
            assert_eq!(matches!(spans, Cow::Borrowed(_)), prepared);
            let fresh = SpanBoxes::new(curve, 0.3, 4.0);
            assert_eq!((spans.bounds(), spans.boxes()), (fresh.bounds(), fresh.boxes()));
            holds_its_curve(&spans);
        }
    }

    #[test]
    fn the_line_in_closed_form_matches_the_general_way() {
        let line = Curve::Line(Line::new(
            Vec3::new(1.0, 0.0, 2.0),
            Vec3::new(1.0, 2.0, -2.0) * (1.0 / 3.0),
        ));
        for p in points() {
            let (t, d) = project(&line, p, -2.0, 3.0);
            let (tg, dg) = Onto::general(&line, -2.0, 3.0).project_general(p);
            assert!((d - dg).abs() < 1e-9, "{p:?}: {d} against {dg}");
            assert!((t - tg).abs() < 1e-6);
        }
    }

    #[test]
    fn the_circle_in_closed_form_matches_the_general_way() {
        let circle = Curve::Circle(Circle::new(frame(), 2.0));
        for (t0, t1) in [(0.0, TAU), (0.3, 1.9), (-2.0, 0.5), (1.0, 1.0 + 3.0 * PI)] {
            for p in points() {
                let (t, d) = project(&circle, p, t0, t1);
                let (tg, dg) = Onto::general(&circle, t0, t1).project_general(p);
                assert!((d - dg).abs() < 1e-9, "{p:?} over [{t0}, {t1}]: {d} against {dg}");
                assert!(circle.eval(t).dist(circle.eval(tg)) < 1e-5);
            }
        }
    }

    #[test]
    fn a_line_on_a_line_maps_its_parameter_affinely() {
        // The line from (1, 0, 0) along x and the line through (5, 0, 0) backwards: the point at s on the second,
        // x = 5 − s, is the point at t = 4 − s on the first.
        let a = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::X));
        let b = Curve::Line(Line::new(Vec3::new(5.0, 0.0, 0.0), -Vec3::X));
        let (m, c) = parameter_map(&a, (-10.0, 10.0), &b, (0.0, 4.0), 1e-9).expect("the lines lie on each other");
        assert!((m + 1.0).abs() < 1e-12 && (c - 4.0).abs() < 1e-12, "{m}, {c}");
    }

    #[test]
    fn a_circle_on_the_same_circle_turned_maps_its_parameter_affinely() {
        // The second circle has its x axis turned by π/2 and its normal reversed: the point at angle s on it is the
        // point at π/2 − s on the first.
        let f = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let g = Frame::new(Vec3::ZERO, -Vec3::Z, Vec3::Y).expect("not parallel");
        let a = Curve::Circle(Circle::new(f, 2.0));
        let b = Curve::Circle(Circle::new(g, 2.0));
        let (m, c) = parameter_map(&a, (0.0, TAU), &b, (0.0, 1.0), 1e-9).expect("the circles lie on each other");
        assert!((m + 1.0).abs() < 1e-12, "{m}");
        assert!(a.eval(c).dist(a.eval(PI / 2.0)) < 1e-12, "{c}");
    }

    #[test]
    fn curves_that_only_cross_have_no_map() {
        let a = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let crossing = Curve::Line(Line::new(Vec3::new(1.0, -1.0, 0.0), Vec3::new(0.0, 1.0, 0.0)));
        assert_eq!(parameter_map(&a, (-5.0, 5.0), &crossing, (0.0, 2.0), 1e-9), None);
        let parallel = Curve::Line(Line::new(Vec3::new(0.0, 1e-3, 0.0), Vec3::X));
        assert_eq!(parameter_map(&a, (-5.0, 5.0), &parallel, (0.0, 2.0), 1e-9), None);
        let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect(""), 1.0));
        let tangent = Curve::Line(Line::new(Vec3::new(1.0, -1.0, 0.0), Vec3::Y));
        assert_eq!(parameter_map(&circle, (0.0, TAU), &tangent, (0.0, 2.0), 1e-9), None);
    }

    #[test]
    fn a_point_on_the_axis_projects_to_the_start() {
        let c = Circle::new(frame(), 2.0);
        let (t, d) = project_circle(&c, frame().global(Vec3::new(0.0, 0.0, 1.5)), 0.5, 2.0);
        assert_eq!(t, 0.5);
        assert!((d - 2.5).abs() < 1e-14);
    }

    /// A cubic NURBS through the plane of `frame()` over the knot intervals of `knots`, with `points` in that plane.
    fn planar_nurbs(knots: Vec<f64>, points: &[(f64, f64)]) -> Curve {
        let knots = KnotVector::new(3, knots, false).expect("valid knots");
        let points = points
            .iter()
            .map(|&(a, b)| frame().global(Vec3::new(a, b, 0.0)))
            .collect();
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ))
    }

    /// The general projection as the documentation gives it, the general case of [`Onto::project_general`]: Newton
    /// from every start value of every span, the ends of the spans included, and every start value a candidate; the
    /// smallest distance wins, on equal distances the smallest parameter.
    fn project_from_every_start(curve: &Curve, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
        let mut best = nearer_end(curve, point, t0, t1);
        let mut consider = |t: f64| {
            let d = point.dist(curve.eval(t));
            if d < best.1 || (d == best.1 && t < best.0) {
                best = (t, d);
            }
        };
        for w in curve.spans(t0, t1).windows(2) {
            for start in distance_samples(w) {
                consider(start);
                if let Some(t) = newton_foot(curve, point, start, w[0], w[1]) {
                    consider(t);
                }
            }
        }
        best
    }

    #[test]
    fn the_projection_is_that_from_every_start_with_fewer_solves() {
        // An ellipse, a hairpin (a tight turn between two long legs) and a wave over seven knot intervals, with
        // points around them and near their turns: the same foot as Newton from every start value, the documented
        // way, within the target of the projection; with fewer Newton solves, and none that fails at an end of a span
        // where the distance grows into it.
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        let hairpin = planar_nurbs(
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0],
            &[
                (-3.0, 0.2),
                (2.0, 0.2),
                (3.0, 0.1),
                (3.0, -0.1),
                (2.0, -0.2),
                (-3.0, -0.2),
            ],
        );
        let wave = planar_nurbs(
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 7.0, 7.0, 7.0],
            &[
                (-3.0, 0.0),
                (-2.0, 1.0),
                (-1.0, -1.0),
                (0.0, 1.0),
                (1.0, -1.0),
                (2.0, 1.0),
                (3.0, -1.0),
                (4.0, 1.0),
                (5.0, 0.0),
                (6.0, 0.5),
            ],
        );
        for (curve, (t0, t1)) in [(&ellipse, (0.0, TAU)), (&hairpin, (0.0, 3.0)), (&wave, (0.0, 7.0))] {
            let near = (0..=12).map(|k| {
                let t = t0 + (t1 - t0) * f64::from(k) / 12.0;
                curve.eval(t) + frame().z() * 0.05 + frame().y() * 0.03
            });
            let counted = |f: &dyn Fn()| {
                let ((), record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, f);
                let counters = record.expect("recorded").counters;
                (counters.get(Counter::NewtonSolves), counters.get(Counter::NotConverged))
            };
            let points: Vec<Vec3> = points().into_iter().chain(near).collect();
            for &p in &points {
                let (t, d) = project(curve, p, t0, t1);
                let (tg, dg) = project_from_every_start(curve, p, t0, t1);
                assert!((d - dg).abs() <= PROJECTION_TARGET, "{p:?}: {d} against {dg}");
                assert!(curve.eval(t).dist(curve.eval(tg)) <= 1e-6, "{p:?}: {t} against {tg}");
            }
            let (solves, failed) = counted(&|| {
                for &p in &points {
                    project(curve, p, t0, t1);
                }
            });
            let (solves_every, failed_every) = counted(&|| {
                for &p in &points {
                    project_from_every_start(curve, p, t0, t1);
                }
            });
            assert!(
                solves < solves_every && failed <= failed_every,
                "{solves} {failed} {solves_every} {failed_every}"
            );
        }
    }

    #[test]
    fn the_projection_onto_an_ellipse_is_a_foot() {
        let e = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        for p in points() {
            let (t, d) = project(&e, p, 0.0, TAU);
            let deriv = e.derivatives(t, 1);
            assert!(((deriv.at(0) - p).dot(deriv.at(1))).abs() < 1e-6);
            for k in 0..100 {
                let other = TAU * k as f64 / 100.0;
                assert!(d <= p.dist(e.eval(other)) + 1e-12);
            }
        }
    }

    #[test]
    fn a_projection_from_a_start_onto_a_short_piece_is_the_projection() {
        // Short pieces of an ellipse, the points near them and far off: from the middle of the piece the foot of the
        // general projection, also where it is an end.
        let e = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        for k in 0..12 {
            let (t0, t1) = (TAU * k as f64 / 12.0, TAU * (k as f64 + 0.5) / 12.0);
            for p in points()
                .into_iter()
                .chain([e.eval((t0 + t1) / 2.0) + Vec3::new(0.01, -0.02, 0.0)])
            {
                let (t, d) = project_from(&e, p, t0, t1, (t0 + t1) / 2.0);
                let (tg, dg) = project(&e, p, t0, t1);
                assert!((d - dg).abs() < 1e-9, "{p:?} over [{t0}, {t1}]: {d} against {dg}");
                assert!(e.eval(t).dist(e.eval(tg)) < 1e-6);
            }
        }
    }

    #[test]
    fn a_projection_from_an_end_is_the_projection() {
        // Starts at either end of short pieces of an ellipse, with points beyond that end (the end is the foot),
        // beyond the other end and beside the middle: the same as the general projection.
        let e = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        for k in 0..12 {
            let (t0, t1) = (TAU * k as f64 / 12.0, TAU * (k as f64 + 0.5) / 12.0);
            let beyond = |t: f64, sign: f64| {
                let d = e.derivatives(t, 1);
                d.at(0) + d.at(1) * (sign * 0.3) + Vec3::new(0.01, -0.02, 0.005)
            };
            let near = [
                beyond(t0, -1.0),
                beyond(t1, 1.0),
                e.eval((t0 + t1) / 2.0) + Vec3::new(0.01, 0.0, 0.02),
            ];
            for p in near {
                for start in [t0, t1] {
                    let (t, d) = project_from(&e, p, t0, t1, start);
                    let (tg, dg) = project(&e, p, t0, t1);
                    assert!((d - dg).abs() < 1e-9, "{p:?} from {start}: {d} against {dg}");
                    assert!(e.eval(t).dist(e.eval(tg)) < 1e-6);
                }
            }
        }
    }

    #[test]
    fn the_slope_of_the_distance_is_its_derivative_and_zero_where_the_curves_meet() {
        // The line (0, t − 1, 0) against the x axis: d(t) = |t − 1|, with the slope ±1 off the axis.
        let a = Curve::Line(Line::new(Vec3::new(0.0, -1.0, 0.0), Vec3::Y));
        let axis = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let onto = Onto::new(&axis, -5.0, 5.0);
        for (t, distance, slope) in [(3.0, 2.0, 1.0), (-0.5, 1.5, -1.0), (1.0, 0.0, 0.0)] {
            let s = separation(&a, &onto, t);
            assert!((s.distance - distance).abs() < 1e-15, "{s:?}");
            assert_eq!(s.distance_slope(), slope, "{s:?}");
        }
    }

    #[test]
    fn the_largest_distance_of_concentric_circles_is_the_difference_of_the_radii() {
        let a = Curve::Circle(Circle::new(frame(), 2.0));
        let b = Curve::Circle(Circle::new(frame(), 2.5));
        let DistanceCheck::Within(d) = max_distance_to_curve(&a, &b, 0.0, 1.0, 1.0) else {
            panic!("within 1");
        };
        assert!((d - 0.5).abs() < 1e-12);
        match max_distance_to_curve(&a, &b, 0.0, 1.0, 0.1) {
            DistanceCheck::Exceeds(at, d) => {
                assert!((d - 0.5).abs() < 1e-12);
                assert!(at.dist(a.eval(0.0)) < 1e-12);
            }
            other => panic!("expected the first point to exceed, got {other:?}"),
        }
    }

    #[test]
    fn the_largest_distance_finds_a_maximum_between_start_values() {
        // A line along the major axis of an ellipse, distance largest at the ends of the minor axis.
        let e = Curve::Ellipse(Ellipse::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            3.0,
            1.0,
        ));
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let DistanceCheck::Within(d) = max_distance_to_curve(&e, &line, 0.3, 2.9, 2.0) else {
            panic!("within 2");
        };
        assert!((d - 1.0).abs() < 1e-12);
    }

    #[test]
    fn the_largest_distance_from_a_piece_ignores_the_rest_of_its_curve() {
        // A quarter of a circle lies on the whole circle, but not on the opposite quarter, whose nearest point lies
        // at least the chord of a quarter turn away: 2r·sin(π/4).
        let circle = Curve::Circle(Circle::new(frame(), 2.0));
        let DistanceCheck::Within(d) = max_distance_to_curve(&circle, &circle, 0.0, PI / 2.0, 0.1) else {
            panic!("a piece lies on its whole curve");
        };
        assert!(d < 1e-12);
        match max_distance_to_piece(&circle, &circle, 0.0, PI / 2.0, PI, 1.5 * PI, 0.1) {
            DistanceCheck::Exceeds(_, d) => assert!(d >= 4.0 * sin(PI / 4.0) - 1e-12, "{d}"),
            other => panic!("expected the opposite quarter to be far, got {other:?}"),
        }
        // A chord of the quarter lies within the sagitta r(1 − cos(π/4)) of it, the general case of the piece.
        let (a, b) = (circle.eval(0.0), circle.eval(PI / 2.0));
        let chord = Curve::Line(Line::new(a, (b - a) * (1.0 / a.dist(b))));
        let sagitta = 2.0 * (1.0 - cos(PI / 4.0));
        let DistanceCheck::Within(d) = max_distance_to_piece(&circle, &chord, 0.0, PI / 2.0, 0.0, a.dist(b), 1.0)
        else {
            panic!("within 1");
        };
        assert!((d - sagitta).abs() < 1e-9, "{d} against {sagitta}");
        let DistanceCheck::Within(e) = max_distance_to_curve(&circle, &chord, 0.0, PI / 2.0, 1.0) else {
            panic!("within 1");
        };
        assert!((d - e).abs() < 1e-12, "the piece of the line holds the feet of the arc");
    }
}
