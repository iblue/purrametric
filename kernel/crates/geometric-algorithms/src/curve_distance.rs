//! Distances of curves: the projection of a point onto a curve and the largest distance between two curves, or between
//! two chains of curves, the distance from a chain being that from its nearest piece ([`PreparedChain`]).
//!
//! The general way samples [`DISTANCE_SAMPLES`] start values per span and refines from each; the closed forms of line
//! and circle are optimizations that give the same result within the tolerance and are tested against it. The feet on
//! an ellipse, at most two, are each found between two places that hold no other ([`EllipseFeet`]): on a slender one
//! both lie closer together than the start values of the general way, which finds only one of them. An optimization is
//! also the projection continued from the foot of a nearby point, Newton from there in place of the start values of the
//! span of its foot ([`PreparedCurve::project_near`]).
//!
//! Start values see a basin of the distance only where one of them lies in it, and a spline that turns sharply between
//! two of them has basins that hold none. Every foot is therefore checked against the whole of the spans near the point
//! ([`nearer`]): a place nearer than it by more than [`NEARER_FOOT_MARGIN`] leads to the foot of its basin. On a NURBS
//! curve the check is a proof, on a curve on a surface it sees what cubic pieces through the start values show.

mod nearer;
#[cfg(test)]
mod nearest_tests;

use std::cell::Cell;
use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_cache::Cache;
use pm_geometry::{
    ChainPiece, Circle, Curve, CurveDerivatives, CurveEval, Ellipse, Line, covers_period, representative_from,
};
use pm_numerics::{
    Box3, Comparison, Extremum, LINEAR_RESOLUTION, Newton, Roots, Vec3, acos, atan2, cbrt, clamp_exact, classify,
    compare_exact, compare_with_tolerance, is_finite_range, larger_exact, parameter_resolution_at, part_bound,
    part_bounds, same_parameter, sign_of_bound, sin_cos,
};
use pm_trace::{Counter, Trace};

use crate::{DISTANCE_SAMPLES, DistanceCheck, NEARER_FOOT_MARGIN, PROJECTION_TARGET};
use nearer::Nearness;

/// The projection of a point onto a curve over [t0, t1]: (t, distance).
pub(crate) fn project(curve: &Curve, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
    PreparedCurve::new(curve, t0, t1).project(point)
}

/// The spans of a curve over a range, each with the box of the curve over it, and the union of these boxes: where the
/// curve lies, span by span. The general projection onto the curve visits its spans by these boxes, and the
/// intersection of two curves tells by them which spans of one come near the other.
///
/// Invariant: `bounds` ascend from the start to the end of the range, as [`CurveEval::spans`] delivers them, and hold
/// one more value than `boxes`; box i holds the curve over [bounds[i], bounds[i + 1]] (the first and the last may hold
/// it over more of the span the range cuts them from, see [`CurveEval::span_boxes`]: every use, the order of the general
/// projection and the spans near another curve, needs boxes that hold the curve, not tight ones); `whole` is the union
/// of the boxes. Established by [`SpanBoxes::new`].
///
/// # Cost
/// The curve (cheap to clone) and per span a box and its bound: 56 bytes; two allocations.
#[derive(Clone, Debug)]
pub(crate) struct SpanBoxes {
    curve: Curve,
    bounds: Vec<f64>,
    boxes: Vec<Box3>,
    whole: Box3,
}

/// What the projections onto a span of a curve read of the curve at the start values of the span ([`distance_samples`]
/// of its bounds): the point at each of the [`DISTANCE_SAMPLES`] + 1 of them, as the general projection takes them (the
/// ends from their derivatives), and the derivatives up to the first order at the two ends. A projection onto the span
/// measures from these points to its point; the curve is evaluated only where Newton starts.
///
/// Invariant: `points[j]` is the point of the curve at the start value j of the span, `slopes[j]` its first derivative
/// there, kept for a curve whose spans are no polynomials ([`Nearness`]), `ends` the derivatives at its start and its
/// end. Established by [`SpanStarts::of`].
///
/// # Cost
/// 9 points, as many slopes and 2 derivatives with their order: about 670 bytes per span visited by a projection.
#[derive(Clone, Debug)]
struct SpanStarts {
    points: [Vec3; DISTANCE_SAMPLES + 1],
    slopes: Option<[Vec3; DISTANCE_SAMPLES + 1]>,
    ends: [CurveDerivatives; 2],
}

impl SpanStarts {
    /// The start values of the span [w0, w1] of `curve`.
    ///
    /// # Cost
    /// [`DISTANCE_SAMPLES`] − 1 evaluations of the curve, with the first derivative unless it is a NURBS curve, and two
    /// with the first derivative.
    fn of(curve: &Curve, w0: f64, w1: f64) -> SpanStarts {
        let at = |j: usize| start_value(w0, w1, j);
        let ends = [0, DISTANCE_SAMPLES].map(|j| curve.derivatives(at(j), 1));
        let mut slopes = (!matches!(curve, Curve::Nurbs(_))).then_some([Vec3::ZERO; DISTANCE_SAMPLES + 1]);
        let points = std::array::from_fn(|j| {
            let end = match j {
                0 => Some(ends[0]),
                DISTANCE_SAMPLES => Some(ends[1]),
                _ => None,
            };
            let Some(slopes) = &mut slopes else {
                return end.map_or_else(|| curve.eval(at(j)), |end| end.at(0));
            };
            let start = end.unwrap_or_else(|| curve.derivatives(at(j), 1));
            slopes[j] = start.at(1);
            start.at(0)
        });
        SpanStarts { points, slopes, ends }
    }
}

/// The start value j of the span [w0, w1], from its start (0) to its end ([`DISTANCE_SAMPLES`]).
///
/// # Cost
/// O(1).
fn start_value(w0: f64, w1: f64, j: usize) -> f64 {
    part_bound(w0, w1, DISTANCE_SAMPLES, j)
}

/// What the projections onto a span of a curve keep of it: the curve at its start values once a projection visited it,
/// and what decides whether it holds a place nearer than a distance once a projection asked.
///
/// # Cost
/// 32 bytes; [`SpanStarts`] and [`Nearness`] when asked for.
#[derive(Clone, Debug)]
struct SpanSearch {
    starts: Cache<Box<SpanStarts>>,
    nearness: Cache<Box<Nearness>>,
}

impl SpanBoxes {
    /// The spans of `curve` over [t0, t1] with their boxes.
    ///
    /// # Preconditions
    /// t0 <= t1, both finite; the range lies in the domain of the curve ([`CurveEval::domain`]), where every span has
    /// points and so a box that is not empty.
    ///
    /// # Cost
    /// The spans and their boxes ([`CurveEval::span_boxes`], kept by a curve that keeps them), two allocations.
    pub(crate) fn new(curve: &Curve, t0: f64, t1: f64) -> SpanBoxes {
        assert!(
            is_finite_range(t0, t1),
            "the boxes of the spans of a curve need a finite range t0 <= t1, got [{t0}, {t1}]"
        );
        let (bounds, boxes) = curve.span_boxes(t0, t1);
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
            curve: curve.clone(),
            bounds,
            boxes,
            whole,
        }
    }

    /// The curve.
    pub(crate) fn curve(&self) -> &Curve {
        &self.curve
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

/// A curve over a range prepared for many projections onto it (the curve of an edge that many points are projected
/// onto, the curve the separations of the general ways measure from): the bounds of its spans and their boxes, each
/// computed when first needed and then kept, so that many projections onto it do not compute them again, and a
/// projection that needs no box (in closed form, or continued from a foot where no span lies beside it) computes none.
///
/// Invariant: `bounds`, once built, holds the bounds of the spans over [t0, t1] ([`CurveEval::spans`]), and `spans`
/// these spans with their boxes; `searches` a slot per span for what the projections keep of it; `ends` the points of
/// the curve at t0 and t1. Established by `bounds`, `span_boxes`, `searches` and `ends`.
///
/// # Cost
/// The curve (cheap to clone) and nothing until a projection asks; then the bounds with a slot per span (40 bytes per
/// span), the boxes of the spans (56 bytes per span, a further clone of the curve), or both, and what the visited
/// spans keep.
///
/// # Examples
/// ```
/// use pm_geometric_algorithms::{GeometricAlgorithmsCurve, PreparedCurve};
/// use pm_geometry::{Curve, Ellipse, Frame};
/// use pm_numerics::Vec3;
///
/// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
/// let ellipse = Curve::Ellipse(Ellipse::new(frame, 3.0, 1.0));
/// let prepared = PreparedCurve::new(&ellipse, 0.0, std::f64::consts::TAU);
/// for point in [Vec3::new(0.0, 4.0, 0.0), Vec3::new(5.0, 0.5, 1.0)] {
///     assert_eq!(prepared.project(point), ellipse.project(point, 0.0, std::f64::consts::TAU));
/// }
/// ```
#[derive(Clone, Debug)]
pub struct PreparedCurve {
    curve: Curve,
    t0: f64,
    t1: f64,
    bounds: Cache<Vec<f64>>,
    spans: Cache<Box<SpanBoxes>>,
    searches: Cache<Vec<SpanSearch>>,
    ends: Cache<[Vec3; 2]>,
}

impl PreparedCurve {
    /// `curve` over [t0, t1], prepared.
    ///
    /// # Parameters
    /// - `curve`: the curve, cloned (cheap).
    /// - `t0`: the start of the range onto which points are projected.
    /// - `t1`: its end.
    ///
    /// # Returns
    /// The prepared curve, with nothing computed yet.
    ///
    /// # Preconditions
    /// t0 <= t1; the range is finite for a curve without a closed form, and lies in its domain
    /// ([`CurveEval::domain`]), which is checked when the boxes of the spans are computed.
    ///
    /// # Cost
    /// O(1), the curve cloned.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::PreparedCurve;
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::Vec3;
    ///
    /// let x_axis = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let prepared = PreparedCurve::new(&x_axis, 0.0, 2.0);
    /// // Beyond the end of the range the end is the foot.
    /// assert_eq!(prepared.project(Vec3::new(3.0, 4.0, 0.0)).0, 2.0);
    /// ```
    pub fn new(curve: &Curve, t0: f64, t1: f64) -> PreparedCurve {
        assert!(
            compare_exact(t0, t1, "the ends of a range as given, a precondition") != Ordering::Greater,
            "a projection needs t0 <= t1, got [{t0}, {t1}]"
        );
        match curve {
            Curve::Line(_) | Curve::Circle(_) => {}
            Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => assert!(
                is_finite_range(t0, t1),
                "the general projection needs a finite range t0 <= t1, got [{t0}, {t1}]"
            ),
        }
        PreparedCurve {
            curve: curve.clone(),
            t0,
            t1,
            bounds: Cache::new(),
            spans: Cache::new(),
            searches: Cache::new(),
            ends: Cache::new(),
        }
    }

    /// The bounds of the spans of the curve over its range ([`CurveEval::spans`]), without their boxes.
    ///
    /// # Preconditions
    /// The range is finite.
    ///
    /// # Cost
    /// A read where the boxes are built, which hold the same bounds; otherwise on the first ask the spans of the curve,
    /// one allocation, then a read.
    fn bounds(&self) -> &[f64] {
        match self.spans.get() {
            Some(spans) => spans.bounds(),
            None => self.bounds.get_or_build(|| self.curve.spans(self.t0, self.t1)),
        }
    }

    /// The boxes of the spans of the curve over its range.
    ///
    /// # Preconditions
    /// The range is finite and lies in the domain of the curve.
    ///
    /// # Cost
    /// On the first ask [`SpanBoxes::new`]; then a read.
    pub(crate) fn span_boxes(&self) -> &SpanBoxes {
        self.spans
            .get_or_build(|| Box::new(SpanBoxes::new(&self.curve, self.t0, self.t1)))
    }

    /// The curve.
    pub(crate) fn curve(&self) -> &Curve {
        &self.curve
    }

    /// The bounds [w0, w1] of span `i` and what the projections keep of it.
    ///
    /// # Preconditions
    /// The range is finite; `i` is a span of it.
    ///
    /// # Cost
    /// On the first ask the bounds of the spans and an allocation; then a read.
    fn search(&self, i: usize) -> ((f64, f64), &SpanSearch) {
        let bounds = self.bounds();
        let searches = self.searches.get_or_build(|| {
            let empty = SpanSearch {
                starts: Cache::new(),
                nearness: Cache::new(),
            };
            vec![empty; bounds.len() - 1]
        });
        ((bounds[i], bounds[i + 1]), &searches[i])
    }

    /// The curve at the start values of span `i`.
    ///
    /// # Cost
    /// On the first ask [`SpanStarts::of`]; then a read.
    fn starts(&self, i: usize) -> &SpanStarts {
        let ((w0, w1), search) = self.search(i);
        search
            .starts
            .get_or_build(|| Box::new(SpanStarts::of(&self.curve, w0, w1)))
    }

    /// What decides whether span `i` holds a place nearer to a point than a distance.
    ///
    /// # Cost
    /// On the first ask [`Nearness::of`]; then a read.
    fn nearness(&self, i: usize) -> &Nearness {
        let ((w0, w1), search) = self.search(i);
        search
            .nearness
            .get_or_build(|| Box::new(Nearness::of(&self.curve, (w0, w1), self.starts(i))))
    }

    /// The points of the curve at the ends of its range, evaluated once: every projection takes the nearer of them as
    /// its first candidate.
    ///
    /// # Cost
    /// On the first ask two evaluations of the curve; then a read.
    fn ends(&self) -> &[Vec3; 2] {
        self.ends
            .get_or_build(|| [self.t0, self.t1].map(|t| self.curve.eval(t)))
    }

    /// The projection of `point` onto the curve over its range, that of [`crate::GeometricAlgorithmsCurve::project`]:
    /// in closed form where there is one.
    ///
    /// # Parameters
    /// - `point`: the point to project, in model units.
    ///
    /// # Returns
    /// The parameter of the nearest point of the curve over the range, and its distance from `point`.
    ///
    /// # Cost
    /// Closed form: O(1). Otherwise the boxes of the spans on the first ask, then Newton on the spans whose box comes
    /// within the best distance.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::PreparedCurve;
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let prepared = PreparedCurve::new(&Curve::Circle(Circle::new(frame, 2.0)), 0.0, std::f64::consts::TAU);
    /// // A point at the distance 5 from the centre lies 3 from the circle of radius 2.
    /// let (_, distance) = prepared.project(Vec3::new(0.0, 5.0, 0.0));
    /// assert!((distance - 3.0).abs() < 1e-12);
    /// ```
    pub fn project(&self, point: Vec3) -> (f64, f64) {
        let (t, distance, _) = self.project_at_foot(point);
        (t, distance)
    }

    /// [`PreparedCurve::project`] with the derivatives of the curve at the foot up to the second order where the
    /// projection has them from its Newton search (a foot at an end of the range or at a start value has none).
    ///
    /// # Cost
    /// That of [`PreparedCurve::project`]; the derivatives are the ones Newton ended on, no evaluation more.
    pub(crate) fn project_at_foot(&self, point: Vec3) -> (f64, f64, Option<CurveDerivatives>) {
        Trace::count(Counter::Projections, 1);
        match &self.curve {
            Curve::Line(line) => {
                let (t, d) = project_line(line, point, self.t0, self.t1);
                (t, d, None)
            }
            Curve::Circle(circle) => {
                let (t, d) = project_circle(circle, point, self.t0, self.t1);
                (t, d, None)
            }
            Curve::Ellipse(ellipse) => {
                let (t, d) = EllipseFeet::of(ellipse, point).nearest(|| *self.ends(), (self.t0, self.t1));
                (t, d, None)
            }
            Curve::Nurbs(_) | Curve::Surface(_) => self.project_general(point),
        }
    }
}

/// The foot (p − o) · d, clamped into the range: the squared distance is a convex quadratic in t.
fn project_line(line: &Line, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
    let t = clamp_exact(
        (point - line.origin()).dot(line.direction()),
        t0,
        t1,
        "the foot on the whole line clamped into the range, where the convex quadratic is least at the nearer end",
    );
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
    // Only on the axis itself has the point no azimuth; beside it every azimuth gives a foot, and near the axis all
    // points of the circle lie at about the same distance.
    let on_axis = |x: f64| {
        compare_exact(
            x,
            0.0,
            "a coordinate against the axis, where alone the azimuth is undefined",
        )
    };
    if on_axis(l.x) == Ordering::Equal && on_axis(l.y) == Ordering::Equal {
        return (t0, point.dist(circle.eval(t0)));
    }
    let angle = l.azimuth();
    let first = representative_from(angle, t0, TAU);
    if compare_exact(
        first,
        t1,
        "the representative against the end of the range, which the foot must not pass: beyond it the nearer end is \
         the foot",
    ) != Ordering::Greater
    {
        return (first, point.dist(circle.eval(first)));
    }
    nearer_end(circle, point, t0, t1)
}

/// The places on a whole ellipse where its distance from a point has a local minimum.
///
/// With (x, y) the point in the plane of the ellipse, both taken positive by the symmetry of the ellipse, a and b its
/// semi-axes and e = a² − b², half the derivative of the squared distance at the angle t is
/// g(t) = sin t · (a·x − e·cos t) − b·y·cos t. A minimum is a change of sign of g from − to +:
///
/// - In the quadrant of the point g goes from −b·y to a·x and has one root, the nearest place of the whole ellipse.
/// - In the quadrant across the major axis, at t = −φ, −g / (sin φ · cos φ) = a·x / cos φ + b·y / sin φ − e is convex
///   in φ and least where tan³ φ = b·y / (a·x). Where it is negative there, inside the evolute, it has two roots, and
///   the one nearer to the minor axis is a minimum. Elsewhere there is none.
/// - In the quadrants across the minor axis there is none: g keeps its sign, or changes it from + to −.
///
/// Invariant: `ax`, `by` ≥ 0 are a·x and b·y, `excess` is e ≥ 0; `beside` and `below` tell the quadrant of the point.
/// Established by [`EllipseFeet::of`].
struct EllipseFeet<'e> {
    ellipse: &'e Ellipse,
    point: Vec3,
    ax: f64,
    by: f64,
    excess: f64,
    /// The point lies on the negative side of the minor axis.
    beside: bool,
    /// The point lies on the negative side of the major axis.
    below: bool,
}

impl<'e> EllipseFeet<'e> {
    /// # Cost
    /// O(1), no root is sought yet.
    fn of(ellipse: &'e Ellipse, point: Vec3) -> EllipseFeet<'e> {
        let l = ellipse.frame().local(point);
        let (a, b) = (ellipse.major(), ellipse.minor());
        let negative = |v: f64| Roots::sign(v) == Ordering::Less;
        EllipseFeet {
            ellipse,
            point,
            ax: a * l.x.abs(),
            by: b * l.y.abs(),
            excess: (a - b) * (a + b),
            beside: negative(l.x),
            below: negative(l.y),
        }
    }

    /// True if the point, on an axis of the ellipse, lies nearer to the centre than the centre of curvature of the end
    /// of that axis, `moment` being a·x or b·y.
    fn is_inside(&self, moment: f64) -> bool {
        compare_exact(
            moment,
            self.excess,
            "a point on an axis of an ellipse against the centre of curvature of its end: at it and beyond it the end \
             is the only foot there",
        ) == Ordering::Less
    }

    /// The change of sign of g(sign · t) between `from` and `to`, angles of the first quadrant; empty where g has the
    /// same sign at both.
    ///
    /// # Cost
    /// One root search in a bracket ([`Roots::find_in`]), a sine and a cosine per step.
    fn root(&self, from: f64, to: f64, sign: f64) -> Option<f64> {
        let (ax, by, e) = (self.ax, self.by, self.excess);
        let g = |t: f64| {
            let (s, c) = sin_cos(sign * t);
            let value = s * (ax - e * c) - by * c;
            (value, sign * (ax * c + by * s - e * (c - s) * (c + s)))
        };
        let (start, end) = (g(from), g(to));
        Roots::brackets(start.0, end.0).then(|| {
            Roots::find_in_from(g, (from, start), (to, end), 0.0)
                .expect("the function is finite and its bracket no wider than a quarter turn")
        })
    }

    /// The nearest place of the whole ellipse, in the quadrant of the point.
    fn own(&self) -> f64 {
        let is_zero = |v: f64| Roots::sign(v) == Ordering::Equal;
        let foot = if is_zero(self.by) {
            // On the major axis: the end of it, or two places symmetric to it.
            if self.is_inside(self.ax) {
                acos(self.ax / self.excess)
            } else {
                0.0
            }
        } else {
            // Without a change of sign the point lies on the minor axis or within a rounding of it.
            self.root(0.0, FRAC_PI_2, 1.0).unwrap_or(FRAC_PI_2)
        };
        self.placed(foot, self.below)
    }

    /// The minimum in the quadrant across the major axis; empty where there is none.
    fn across(&self) -> Option<f64> {
        let is_zero = |v: f64| Roots::sign(v) == Ordering::Equal;
        let foot = if is_zero(self.by) {
            self.is_inside(self.ax).then(|| acos(self.ax / self.excess))
        } else if is_zero(self.ax) {
            self.is_inside(self.by).then_some(FRAC_PI_2)
        } else {
            self.root(atan2(cbrt(self.by), cbrt(self.ax)), FRAC_PI_2, -1.0)
        };
        foot.map(|t| self.placed(t, !self.below))
    }

    /// The angle of the place whose mirror image in the first quadrant is at `t`, on the side of the minor axis on
    /// which the point lies and below the major axis or above it.
    fn placed(&self, t: f64, below: bool) -> f64 {
        let t = if self.beside { PI - t } else { t };
        if below { -t } else { t }
    }

    /// The place at the angle `t` as its first parameter from t0 on with its distance from the point; empty where that
    /// lies beyond t1.
    fn within(&self, t: f64, (t0, t1): (f64, f64)) -> Option<(f64, f64)> {
        let first = representative_from(t, t0, TAU);
        let beyond = compare_exact(
            first,
            t1,
            "a foot against the end of the range, which it must not pass: beyond it the ends are the candidates",
        ) == Ordering::Greater;
        (!beyond).then(|| (first, self.point.dist(self.ellipse.eval(first))))
    }

    /// The places over `range` where the distance from the whole ellipse has a local minimum, the nearest first.
    fn over(&self, range: (f64, f64)) -> impl Iterator<Item = (f64, f64)> {
        [Some(self.own()), self.across()]
            .into_iter()
            .flatten()
            .filter_map(move |t| self.within(t, range))
    }

    /// The nearest place of the ellipse over `range` to the point: the nearest one of the whole ellipse where the range
    /// holds it, otherwise the other foot in it or one of its ends, the points `ends`. From a point of the major axis
    /// both feet are equally near, and the one at the smaller parameter is taken ([`is_nearer`]).
    ///
    /// # Cost
    /// One root search, two where the range does not hold the nearest place of the whole ellipse.
    fn nearest(&self, ends: impl FnOnce() -> [Vec3; 2], range: (f64, f64)) -> (f64, f64) {
        let own = self.within(self.own(), range);
        if let Some(own) = own
            && Roots::sign(self.by) != Ordering::Equal
        {
            return own;
        }
        let across = self.across().and_then(|t| self.within(t, range));
        [own, across]
            .into_iter()
            .flatten()
            .fold(nearer_of_ends(self.point, ends(), range), |best, foot| {
                if is_nearer(foot, best) { foot } else { best }
            })
    }
}

/// The nearer of the two ends; on equal distances t0.
fn nearer_end(curve: &impl CurveEval, point: Vec3, t0: f64, t1: f64) -> (f64, f64) {
    nearer_of_ends(point, [curve.eval(t0), curve.eval(t1)], (t0, t1))
}

/// The nearer of the two ends `ends`, the points of the curve at t0 and t1; on equal distances t0.
fn nearer_of_ends(point: Vec3, ends: [Vec3; 2], (t0, t1): (f64, f64)) -> (f64, f64) {
    let (d0, d1) = (point.dist(ends[0]), point.dist(ends[1]));
    if is_nearer((t1, d1), (t0, d0)) {
        (t1, d1)
    } else {
        (t0, d0)
    }
}

/// True if the candidate `(t, d)` of a projection, at the parameter t and the distance d, is nearer than the best so
/// far, `best`: at a smaller distance, or at the same distance at a smaller parameter. Compared exactly: the distances
/// of the candidates of one projection, of which the nearest is the foot, and on a tie the smaller parameter, so that
/// the foot does not depend on the order in which the candidates are visited.
///
/// # Cost
/// O(1).
fn is_nearer((t, d): (f64, f64), best: (f64, f64)) -> bool {
    match compare_exact(
        d,
        best.1,
        "distances of the candidates of one projection, the nearest of which is the foot",
    ) {
        Ordering::Less => true,
        Ordering::Equal => {
            compare_exact(
                t,
                best.0,
                "parameters of candidates at the same distance, the smaller taken so that the foot does not depend on \
                 the order of the visit",
            ) == Ordering::Less
        }
        Ordering::Greater => false,
    }
}

/// The sign of the second derivative D″ = C′ · C′ + (C − p) · C″ of D = ½·d², half the squared distance of a point p
/// from a curve C, at a parameter where the second derivative of the curve is `acceleration`: `Greater` where the
/// distance is convex there (a foot there is a minimum), `Less` where it is concave, `Within` where p lies within the
/// linear resolution of a point where it changes (a centre of curvature of C), and the measurement does not decide.
///
/// The tolerance is the linear resolution times |C″|: D″ changes by at most |C″| per unit of the displacement of p,
/// so within it a displacement of p by the linear resolution may change the sign. On a line (C″ = 0) D″ = |C′|² is
/// never within it but at a standstill.
///
/// # Cost
/// O(1), a square root.
fn convexity(second_derivative: f64, acceleration: Vec3) -> Comparison {
    classify(second_derivative, LINEAR_RESOLUTION * acceleration.length())
}

/// See [`crate::GeometricAlgorithmsCurve::is_longer_than`]. Within the tolerance of the start a point is the start,
/// and the callers here take a piece whose end and middle are as not longer.
pub(crate) fn is_longer_than(curve: &Curve, t0: f64, t1: f64, tol: f64) -> bool {
    let start = curve.eval(t0);
    !start.coincides(curve.eval(t1), tol) || !start.coincides(curve.eval((t0 + t1) / 2.0), tol)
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
            samples.push(part_bound(w[0], w[1], DISTANCE_SAMPLES, j));
        }
    }
    samples.push(last);
    samples
}

/// The start values of the general way on `curve` over [t0, t1]: [`distance_samples`] of its spans.
pub(crate) fn samples(curve: &Curve, t0: f64, t1: f64) -> Vec<f64> {
    distance_samples(&curve.spans(t0, t1))
}

impl PreparedCurve {
    /// The general projection: per span the distance at its start values and its end; from every one of them where
    /// that distance is a local minimum among them (not larger than the one before, smaller than the one after, the
    /// ends of the span towards its inside) Newton on f(t) = (C − p) · C′ with f′ = C′ · C′ + (C − p) · C″, bounded
    /// by the span, but from an end only where the distance falls into the span (f < 0 at its start, f > 0 at its
    /// end), and where Newton does not end lower, the minimum beside the start value ([`lowest_between`]); the ends and
    /// the start values themselves are candidates too. The smallest distance wins, on equal distances the smallest
    /// parameter. Then the basins that hold no start value are looked for ([`PreparedCurve::nearest_from`]).
    ///
    /// The spans are visited by the distance of their boxes from the point, nearest first, and a span whose box lies
    /// farther than the best candidate so far is left out: every candidate of a span lies in its box, because Newton
    /// stays in its span, so leaving it out changes nothing. A projection onto a long curve then costs Newton on the
    /// few spans near the point, not on all.
    ///
    /// # Cost
    /// The boxes of the spans, on the first ask ([`PreparedCurve::span_boxes`]); [`DISTANCE_SAMPLES`] + 1 evaluations
    /// (with the first derivative at the ends) and Newton from the local minima among them, usually one, on every span
    /// whose box comes within the best distance; the check of these spans; one allocation for the order of the spans.
    fn project_general(&self, point: Vec3) -> (f64, f64, Option<CurveDerivatives>) {
        let spans = self.span_boxes();
        let mut best = Foot::at(nearer_of_ends(point, *self.ends(), (self.t0, self.t1)));
        let mut reaches: Vec<f64> = spans.boxes.iter().map(|b| b.distance_to(point)).collect();
        let nearer = |x: (f64, usize), y: (f64, usize)| {
            compare_exact(
                x.0,
                y.0,
                "distances of the boxes of the spans, ordered exactly for the order of the visit; a tie by the index",
            )
            .then(x.1.cmp(&y.1))
        };
        // The nearest span first: its candidates bound the others, of which usually none comes within the best distance.
        let Some(first) = reaches
            .iter()
            .enumerate()
            .map(|(i, &reach)| (reach, i))
            .min_by(|&x, &y| nearer(x, y))
        else {
            return best.found();
        };
        // Every candidate of a span lies in its box: one farther than the best so far holds no nearer candidate,
        // one at its distance may hold one at the same distance with a smaller parameter.
        let within = |reach: f64, best: &Foot| within_distance(reach, best.d);
        if !within(first.0, &best) {
            return best.found();
        }
        self.visit_foot(first.1, point, &mut best);
        let mut order: Vec<(f64, usize)> = reaches
            .iter()
            .enumerate()
            .filter(|&(i, &reach)| i != first.1 && within(reach, &best))
            .map(|(i, &reach)| (reach, i))
            .collect();
        order.sort_by(|&x, &y| nearer(x, y));
        for (reach, i) in order {
            if !within(reach, &best) {
                break;
            }
            // Not even at the margin beyond which a foot is no tie of the best: neither its candidates nor its check.
            if self.is_beyond(i, point, best.d + NEARER_FOOT_MARGIN) {
                reaches[i] = f64::INFINITY;
                continue;
            }
            self.visit_foot(i, point, &mut best);
        }
        self.nearest_from(point, best, 0..reaches.len(), |i, distance| {
            within_distance(reaches[i], distance)
        })
        .found()
    }

    /// True if span `i` of a NURBS curve is proven at once to hold no place within `distance` of `point`
    /// ([`pm_geometry::SquaredDistance::is_beyond`]), which its box, wider than the curve, did not show.
    ///
    /// # Cost
    /// On the first ask of a span its squared distance ([`Nearness::of`]); then O(degree).
    fn is_beyond(&self, i: usize, point: Vec3, distance: f64) -> bool {
        matches!(self.curve, Curve::Nurbs(_))
            && match self.nearness(i) {
                Nearness::Polynomial(squared) => squared.is_beyond(point, distance),
                Nearness::Pieces(_) | Nearness::Unknown => false,
            }
    }

    /// The nearest place of the curve to `point`, from `best`, the nearest one that a search over start values found:
    /// where a span of `spans` that `may_hold` a place within a distance holds one nearer than `best` by more than
    /// [`NEARER_FOOT_MARGIN`] ([`Nearness::nearer_than`]), the nearest foot from its start values takes the place
    /// of `best`, or where none of them is nearer the foot of the basin of that place, and the question is asked again.
    /// Within the margin of the point nothing is asked: `best` is the point itself.
    ///
    /// # Preconditions
    /// Every span outside `spans`, and every one that may not hold a place within the distance of `best`, holds none
    /// nearer than `best`.
    ///
    /// # Cost
    /// Usually one ask per span that may hold a nearer place, tens of operations each; per basin found a safeguarded
    /// search of its minimum. No allocation besides what a span keeps on its first ask.
    fn nearest_from(
        &self,
        point: Vec3,
        mut best: Foot,
        spans: std::ops::Range<usize>,
        may_hold: impl Fn(usize, f64) -> bool,
    ) -> Foot {
        loop {
            let distance = best.d - NEARER_FOOT_MARGIN;
            if sign_of_bound(distance) != Ordering::Greater {
                return best;
            }
            let nearer = spans.clone().filter(|&i| may_hold(i, distance)).find_map(|i| {
                let ((w0, w1), _) = self.search(i);
                let nearer = self
                    .nearness(i)
                    .nearer_than((&self.curve, w0, w1), (point, distance), best.t);
                nearer.map(|t| (i, t))
            });
            let Some((i, t)) = nearer else {
                return best;
            };
            let known = best.d;
            self.visit_foot(i, point, &mut best);
            if sign_of_bound(known - best.d) == Ordering::Greater {
                continue;
            }
            let foot = self.foot_about(i, point, t);
            // Not nearer only where the rounding of the proof found a place: `best` is the nearest up to it.
            if !is_nearer((foot.t, foot.d), (best.t, best.d)) {
                return best;
            }
            best = foot;
        }
    }

    /// The foot of `point` in the basin of the distance that holds `t`, a place of span `i`: the minimum between `t`
    /// and the start value towards which the distance falls ([`lowest_between`]).
    ///
    /// # Preconditions
    /// No start value of the span lies nearer to `point` than `t`.
    ///
    /// # Cost
    /// That of [`lowest_between`] and an evaluation.
    fn foot_about(&self, i: usize, point: Vec3, t: f64) -> Foot {
        let ((w0, w1), _) = self.search(i);
        let at = self.curve.derivatives(t, 2);
        let side = match Roots::sign(at.squared_distance_derivatives(point).0) {
            // The distance rises here: its minimum lies before.
            Ordering::Greater => (0..DISTANCE_SAMPLES)
                .rev()
                .map(|j| start_value(w0, w1, j))
                .find(|&s| compare_exact(s, t, "a start value against a place between two of them") == Ordering::Less),
            Ordering::Less => (1..=DISTANCE_SAMPLES).map(|j| start_value(w0, w1, j)).find(|&s| {
                compare_exact(s, t, "a start value against a place between two of them") == Ordering::Greater
            }),
            Ordering::Equal => None,
        };
        match side {
            Some(other) => lowest_between(&self.curve, point, (t, at), other),
            None => Foot {
                t,
                d: point.dist(at.at(0)),
                at: Some(at),
            },
        }
    }

    /// Every foot of `point` on the curve over its range: the parameters where the distance has a local minimum, with
    /// the distance, and the nearest point (the projection) among them, which may be an end of the range. On a line or
    /// a circle the projection alone, the only local minimum of the distance there (on a circle the azimuth of the
    /// point; the opposite one is the maximum). Otherwise every span is visited as the general projection visits it
    /// ([`PreparedCurve::project_general`]), without leaving out the far ones, and every foot Newton reaches is kept.
    ///
    /// For the cross sections of a sweep, whose plane holds a point at a foot of the point on the spine, which need
    /// not be the nearest one where the spine comes back near itself; and for the places a follower of a mate may
    /// touch a curve, all of which are its start where they are as near.
    ///
    /// # Returns
    /// (t, distance) per foot, the projection first; a foot Newton reaches from several starts is listed once per
    /// start.
    ///
    /// # Cost
    /// The visit of every span ([`PreparedCurve::visit_foot`]); one allocation.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::{FRAC_PI_2, TAU};
    ///
    /// use pm_geometric_algorithms::PreparedCurve;
    /// use pm_geometry::{Curve, Ellipse, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // Seen from its centre, an ellipse of half axes 3 and 1 is nearest at both ends of its minor axis.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let ellipse = PreparedCurve::new(&Curve::Ellipse(Ellipse::new(frame, 3.0, 1.0)), 0.0, TAU);
    /// let feet = ellipse.feet(Vec3::new(0.0, 0.0, 0.5));
    /// for end in [FRAC_PI_2, 3.0 * FRAC_PI_2] {
    ///     assert!(feet.iter().any(|&(t, d)| (t - end).abs() < 1e-9 && (d - 1.25_f64.sqrt()).abs() < 1e-9));
    /// }
    /// ```
    pub fn feet(&self, point: Vec3) -> Vec<(f64, f64)> {
        let mut out = vec![self.project(point)];
        match &self.curve {
            Curve::Line(_) | Curve::Circle(_) => {}
            Curve::Ellipse(ellipse) => {
                out.extend(EllipseFeet::of(ellipse, point).over((self.t0, self.t1)));
            }
            Curve::Nurbs(_) | Curve::Surface(_) => {
                for i in 0..self.bounds().len() - 1 {
                    self.candidates_of(i, point, &mut |t, d, foot| {
                        if foot.is_some() {
                            out.push((t, d));
                        }
                    });
                }
            }
        }
        out
    }

    /// The projection of `point` continued from `near`, a parameter whose point lies near the foot (the foot of a
    /// nearby point, on a walk along another curve): (t, distance) as the general projection finds it
    /// ([`PreparedCurve::project_general`]), with the foot of Newton from `near` in place of the start values of the
    /// span that holds it. Empty where Newton does not converge to a minimum, and the caller takes
    /// [`PreparedCurve::project`]. A curve with a closed form is projected in closed form.
    ///
    /// Newton from `near` ends at a minimum of the distance δ (the second derivative of ½·d² is positive there), or the
    /// start is an end of the range from which the distance grows into it, at t* in span k. The nearest point of the
    /// curve lies in a span whose box comes within δ of `point`; every such span but k is visited as the general
    /// projection visits it ([`PreparedCurve::visit_foot`]), and its candidates replace the foot where they lie nearer,
    /// as does an end of the range in span k. Then the spans visited and span k are checked as those of the general
    /// projection are, which finds a second basin of span k below δ ([`PreparedCurve::nearest_from`]).
    ///
    /// # Preconditions
    /// `near` is finite.
    ///
    /// # Cost
    /// Newton from `near`, a few evaluations with two derivatives from a start near the foot; one evaluation with two
    /// derivatives at the foot and at most two at the ends of the range; the bounds of the spans on the first ask. Only
    /// where a span lies beside those of the foot: their boxes on the first ask ([`PreparedCurve::span_boxes`]), a
    /// distance test against each, and a visit of every one whose box comes within the distance. The check of the span
    /// of the foot. No allocation once these are kept, where the general projection sorts the spans by their boxes and
    /// visits the span of the foot as well.
    pub(crate) fn project_near(&self, point: Vec3, near: f64) -> Option<(f64, f64)> {
        assert!(
            near.is_finite(),
            "a projection continues from a finite parameter, got {near}"
        );
        match &self.curve {
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) => return Some(self.project(point)),
            Curve::Nurbs(_) | Curve::Surface(_) => {}
        }
        Trace::count(Counter::Projections, 1);
        let (curve, t0, t1) = (&self.curve, self.t0, self.t1);
        let start = clamp_exact(
            near,
            t0,
            t1,
            "a start clamped into the range, an end where it lies beyond: Newton is bounded by the range",
        );
        let at_start = curve.derivatives(start, 2);
        let at_end = |end: f64| {
            compare_exact(
                start,
                end,
                "a start clamped into the range against its end, the end itself where it was clamped",
            ) == Ordering::Equal
        };
        let mut best = if (at_end(t0) || at_end(t1)) && !falls_into(&at_start, point, at_end(t0)) {
            Foot {
                t: start,
                d: point.dist(at_start.at(0)),
                at: Some(at_start),
            }
        } else {
            let (t, at_foot) = newton_foot_from(curve, point, (start, at_start), (t0, t1))?;
            let (_, curvature) = at_foot.squared_distance_derivatives(point);
            match convexity(curvature, at_foot.at(2)) {
                Comparison::Greater => {}
                // No minimum of the distance, or none the measurement proves: the general projection decides.
                Comparison::Within | Comparison::Less => return None,
            }
            Foot {
                t,
                d: point.dist(at_foot.at(0)),
                at: Some(at_foot),
            }
        };
        let bounds = self.bounds();
        let last = bounds.len() - 2;
        // The spans whose closed range holds the foot: two where it lies on a bound. The bounds only choose the spans
        // that are not visited, and a foot on a bound lies in both.
        let below = |b: f64, inclusive: bool| match compare_exact(
            b,
            best.t,
            "the bounds of the spans against the foot, which choose the spans not visited; on a bound both",
        ) {
            Ordering::Less => true,
            Ordering::Equal => inclusive,
            Ordering::Greater => false,
        };
        let lowest = bounds[1..].partition_point(|&b| below(b, false)).min(last);
        let highest = bounds[..=last].partition_point(|&b| below(b, true)).saturating_sub(1);
        let foot = best.t;
        for (end, (t, i)) in [(t0, 0), (t1, last)].into_iter().enumerate() {
            if (lowest..=highest).contains(&i)
                && compare_exact(
                    t,
                    foot,
                    "an end of the range against the foot, no other candidate where it is the foot",
                ) != Ordering::Equal
            {
                let d = point.dist(self.ends()[end]);
                if is_nearer((t, d), (best.t, best.d)) {
                    best = Foot::at((t, d));
                }
            }
        }
        // Only a span beside those of the foot can come nearer, so only then are the boxes needed.
        if lowest == 0 && highest == last {
            return Some(self.nearest_from(point, best, 0..last + 1, |_, _| true).place());
        }
        let boxes = self.span_boxes().boxes();
        let holds_foot = lowest..=highest;
        // The spans to check, a range about those of the foot that holds every one visited.
        let (mut from, mut to) = (lowest, highest);
        for (i, b) in boxes.iter().enumerate() {
            if !holds_foot.contains(&i) && within_distance(b.distance_to(point), best.d) {
                self.visit_foot(i, point, &mut best);
                (from, to) = (from.min(i), to.max(i));
            }
        }
        let may_hold =
            |i: usize, distance: f64| holds_foot.contains(&i) || within_distance(boxes[i].distance_to(point), distance);
        Some(self.nearest_from(point, best, from..to + 1, may_hold).place())
    }

    /// The candidates of span `i` for the projection of `point`, each taken for `best` where it lies nearer, on equal
    /// distances where its parameter is smaller (see [`PreparedCurve::project_general`]): the distance at the start
    /// values of the span and its end; the foot from every one of them where that distance is a local minimum among
    /// them, from an end only where the distance falls into the span; the start values themselves.
    ///
    /// # Cost
    /// On the first visit [`DISTANCE_SAMPLES`] + 1 evaluations (with the first derivative at the ends); Newton from
    /// each local minimum among them.
    fn visit_foot(&self, i: usize, point: Vec3, best: &mut Foot) {
        self.candidates_of(i, point, &mut |t, d, at| {
            if is_nearer((t, d), (best.t, best.d)) {
                *best = Foot { t, d, at: at.copied() };
            }
        });
    }

    /// The candidates of span `i` for the projection of `point`, each given to `consider` with its distance and, where
    /// it is a foot (a local minimum of the distance inside the span) and not a start value, the derivatives of the
    /// curve there, which the search ended on: as [`PreparedCurve::visit_foot`] takes them.
    ///
    /// # Cost
    /// As [`PreparedCurve::visit_foot`].
    fn candidates_of(&self, i: usize, point: Vec3, consider: &mut impl FnMut(f64, f64, Option<&CurveDerivatives>)) {
        let ((w0, w1), _) = self.search(i);
        let starts = self.starts(i);
        let distances: [f64; DISTANCE_SAMPLES + 1] = std::array::from_fn(|j| point.dist(starts.points[j]));
        // Whether the distance falls into the span at its start and at its end.
        let inwards = [
            falls_into(&starts.ends[0], point, true),
            falls_into(&starts.ends[1], point, false),
        ];
        for j in 0..=DISTANCE_SAMPLES {
            let start = start_value(w0, w1, j);
            consider(start, distances[j], None);
            // The ends of the span count as minima towards the inside: a minimum beyond an end is that of the
            // neighbouring span.
            let falling = j == 0
                || compare_exact(
                    distances[j],
                    distances[j - 1],
                    "distances at start values, whose local minima choose the starts of Newton; a tie starts one more",
                ) != Ordering::Greater;
            let rising = j == DISTANCE_SAMPLES
                || compare_exact(
                    distances[j],
                    distances[j + 1],
                    "distances at start values, whose local minima choose the starts of Newton; a tie starts the later \
                     one",
                ) == Ordering::Less;
            let into = match j {
                0 => inwards[0],
                DISTANCE_SAMPLES => inwards[1],
                _ => true,
            };
            if falling && into && rising {
                let foot = self.foot_from(point, (w0, w1), j);
                consider(foot.t, foot.d, foot.at.as_ref());
            }
        }
    }

    /// The foot of `point` from start value `j` of the span [w0, w1], a local minimum of the distance among the start
    /// values: by Newton from it, and where Newton does not converge or ends farther than the start (where the distance
    /// is concave there, it runs towards a maximum), the minimum between the start value and the one beside it towards
    /// which the distance falls ([`lowest_between`]).
    ///
    /// # Preconditions
    /// The start value lies not farther from `point` than those beside it; from an end of the span the distance falls
    /// into it.
    ///
    /// # Cost
    /// Newton; where it does not end lower, the evaluations of [`lowest_between`] besides.
    fn foot_from(&self, point: Vec3, (w0, w1): (f64, f64), j: usize) -> Foot {
        let start = start_value(w0, w1, j);
        let at = self.curve.derivatives(start, 2);
        let begin = Foot {
            t: start,
            d: point.dist(at.at(0)),
            at: Some(at),
        };
        if let Some((t, at)) = newton_foot_from(&self.curve, point, (start, at), (w0, w1)) {
            let foot = Foot {
                t,
                d: point.dist(at.at(0)),
                at: Some(at),
            };
            let farther = compare_exact(
                foot.d,
                begin.d,
                "the distance where Newton ended against that of its start, below which the minimum about it lies",
            ) == Ordering::Greater;
            if !farther {
                return foot;
            }
        }
        match Roots::sign(at.squared_distance_derivatives(point).0) {
            Ordering::Less if j < DISTANCE_SAMPLES => {
                lowest_between(&self.curve, point, (start, at), start_value(w0, w1, j + 1))
            }
            Ordering::Greater if j > 0 => lowest_between(&self.curve, point, (start, at), start_value(w0, w1, j - 1)),
            // The distance does not fall into the span: the start is the foot.
            Ordering::Less | Ordering::Greater | Ordering::Equal => begin,
        }
    }
}

/// True if a box at the distance `reach` from a point may hold a place within `distance` of it: every place in it is at
/// least as far, one at that distance itself included.
fn within_distance(reach: f64, distance: f64) -> bool {
    compare_exact(
        reach,
        distance,
        "the distance of a box against the best distance, a bound of the candidates in it",
    ) != Ordering::Greater
}

/// The size of D′ = (C − p) · C′ below which a parameter with the derivatives `at` (at least of order 1) is a foot:
/// [`PROJECTION_TARGET`] times the speed there, so that the foot is accurate to about that target along the curve.
///
/// # Cost
/// A square root.
fn slope_target(at: &CurveDerivatives) -> f64 {
    PROJECTION_TARGET * at.at(1).length()
}

/// A local minimum of the distance of `point` from `curve` between `from`, a parameter with the derivatives of the
/// curve there from which the distance falls towards `other`, and `other`, not nearer than `from`; not farther than
/// `from` itself. Where the distance falls into the part at both ends, D′ changes its sign between them, at a minimum
/// ([`Roots::find_in_from`]). Where it does not, or that minimum lies farther than `from` (beyond another one), the
/// part is halved, keeping the half on whose near end the distance falls and whose other end is not nearer.
///
/// # Preconditions
/// `from` and `other` differ, and `other` may be the smaller; `at` holds the derivatives at `from` up to the second
/// order.
///
/// # Cost
/// An evaluation of the curve with two derivatives per halving, usually none, and per step of the root search.
fn lowest_between(curve: &Curve, point: Vec3, (from, at): (f64, CurveDerivatives), other: f64) -> Foot {
    let place = |t: f64, at: CurveDerivatives| Foot {
        t,
        d: point.dist(at.at(0)),
        at: Some(at),
    };
    let slope = |t: f64| curve.derivatives(t, 2).squared_distance_derivatives(point);
    let is_farther = |a: &Foot, b: &Foot| {
        compare_exact(
            a.d,
            b.d,
            "distances of places of one curve, the nearer of which leads to the lower minimum; a tie does as well",
        ) == Ordering::Greater
    };
    let target = slope_target(&at);
    let mut near = place(from, at);
    let mut near_slope = at.squared_distance_derivatives(point);
    let (mut far, mut far_slope) = (other, slope(other));
    loop {
        if Roots::brackets(near_slope.0, far_slope.0) {
            let (a, b) = ((near.t, near_slope), (far, far_slope));
            let (a, b) = match compare_exact(near.t, far, "the ends of a part, in their order along the curve") {
                Ordering::Less => (a, b),
                Ordering::Equal | Ordering::Greater => (b, a),
            };
            let Ok(t) = Roots::find_in_from(slope, a, b, target) else {
                // Only for values that are no numbers.
                return near;
            };
            let foot = place(t, curve.derivatives(t, 2));
            if !is_farther(&foot, &near) {
                return foot;
            }
            far = t;
        }
        if same_parameter(near.t, far) {
            return near;
        }
        let t = (near.t + far) / 2.0;
        let at = curve.derivatives(t, 2);
        let middle = place(t, at);
        let middle_slope = at.squared_distance_derivatives(point);
        if Roots::brackets(near_slope.0, middle_slope.0) || is_farther(&middle, &near) {
            (far, far_slope) = (t, middle_slope);
        } else {
            (near, near_slope) = (middle, middle_slope);
        }
    }
}

/// The best candidate of a projection: its parameter, its distance and, where Newton found it, the derivatives of the
/// curve there up to the second order, which Newton ended on.
///
/// Invariant: `at` holds the derivatives of the curve at `t`, or none. Established by the searches of
/// [`PreparedCurve`], [`lowest_between`] and [`Foot::at`].
///
/// # Cost
/// 128 bytes, `Copy`.
#[derive(Clone, Copy, Debug)]
struct Foot {
    t: f64,
    d: f64,
    at: Option<CurveDerivatives>,
}

impl Foot {
    /// The candidate `(t, d)` without derivatives.
    fn at((t, d): (f64, f64)) -> Foot {
        Foot { t, d, at: None }
    }

    /// The parameter and the distance of the candidate.
    fn place(self) -> (f64, f64) {
        (self.t, self.d)
    }

    /// The parts of the candidate as a projection returns them.
    fn found(self) -> (f64, f64, Option<CurveDerivatives>) {
        (self.t, self.d, self.at)
    }
}

/// True if the distance from `point` falls into a range at its end where the curve has the derivatives `at` (at least
/// of order 1): D′ = (C − p) · C′ of D = ½·distance² is negative at its start (`start`), positive at its end. Where it
/// grows into the range instead, the end is the foot over the range near it, and Newton from it would step across the
/// end and stay held there ([`Newton::solve`]).
///
/// The sign is compared exactly: it only chooses between Newton from the end and the end itself as the foot. Where D′
/// lies within the target of that Newton ([`PROJECTION_TARGET`] times the speed, see [`newton_foot`]), Newton stops at
/// the end at once, so both answers give the end, and a tolerance would only move the place where the one gives way to
/// the other.
fn falls_into(at: &CurveDerivatives, point: Vec3, start: bool) -> bool {
    let slope = (at.at(0) - point).dot(at.at(1));
    let inwards = if start { Ordering::Less } else { Ordering::Greater };
    compare_exact(
        slope,
        0.0,
        "the sign of D′ at an end, choosing between Newton from it and the end: within its target both give the end",
    ) == inwards
}

/// The foot of `point` on `curve` by Newton from `start` on f(t) = (C − p) · C′ with f′ = C′ · C′ + (C − p) · C″,
/// bounded by [w0, w1], its distance from `point` and the derivatives of the curve there, up to the second order; empty
/// where the curve stands still at `start` or Newton does not converge. Newton ends wherever f vanishes, which is also
/// at a place where the distance is largest.
fn newton_foot(curve: &Curve, point: Vec3, start: f64, w0: f64, w1: f64) -> Option<(f64, f64, CurveDerivatives)> {
    newton_foot_from(curve, point, (start, curve.derivatives(start, 2)), (w0, w1))
        .map(|(t, at_foot)| (t, point.dist(at_foot.at(0)), at_foot))
}

/// [`newton_foot`] for a caller that holds the derivatives of the curve at `start` up to the second order, and the
/// derivatives at the foot it finds: the evaluation Newton ended on where that is the foot, else a new one.
///
/// # Preconditions
/// `at_start` holds the derivatives of `curve` at `start` up to the second order.
///
/// # Cost
/// Newton: one evaluation of the curve with two derivatives per iterate after `start`; one more where its last
/// evaluation was not at the foot.
fn newton_foot_from(
    curve: &Curve,
    point: Vec3,
    (start, at_start): (f64, CurveDerivatives),
    (w0, w1): (f64, f64),
) -> Option<(f64, CurveDerivatives)> {
    let speed = at_start.at(1).length();
    if compare_exact(
        speed,
        0.0,
        "a speed, of which only zero gives Newton the target zero; any other a positive one",
    ) == Ordering::Equal
    {
        return None;
    }
    let last = Cell::new((start, at_start));
    let gradient = |x: &[f64; 1]| {
        let at = curve.derivatives(x[0], 2);
        last.set((x[0], at));
        let (slope, curvature) = at.squared_distance_derivatives(point);
        ([slope], [[curvature]])
    };
    let (slope, curvature) = at_start.squared_distance_derivatives(point);
    let [t] = Newton::minimize_from(
        gradient,
        ([slope], [[curvature]]),
        [start],
        [w0],
        [w1],
        PROJECTION_TARGET * speed,
    )
    .ok()?;
    let (evaluated, at) = last.get();
    let at_foot = match compare_exact(
        evaluated,
        t,
        "the parameter of the last evaluation of Newton against its result: the same iterate or not",
    ) {
        Ordering::Equal => at,
        Ordering::Less | Ordering::Greater => curve.derivatives(t, 2),
    };
    Some((t, at_foot))
}

/// The foot of `point` on `curve` over [t0, t1] and its distance, by Newton from `start` alone with the ends as
/// candidates: the projection onto a short piece of a curve near which the point is known to lie (e.g. between two
/// nodes of the guide of an intersection), without the start values of every span. A start at an end from which the
/// distance grows into the range is the foot: the point lies beyond that end, where Newton could not take a step.
///
/// The general projection where Newton leads to no foot: where it does not converge, where it ends at the place
/// farthest from the point (it does from a start on the far side of a round curve, where the distance is concave), and
/// where the range is a whole period, which has no ends ([`has_ends`]), and the place where it begins is nearer than
/// what Newton found.
///
/// # Preconditions
/// t0 ≤ t1, finite; `start` lies in [t0, t1].
///
/// # Cost
/// Newton from one start value and two evaluations at the ends; [`project`] where it leads to no foot.
pub(crate) fn project_from(curve: &Curve, point: Vec3, t0: f64, t1: f64, start: f64) -> (f64, f64) {
    let order = |a: f64, b: f64| compare_exact(a, b, "a start against the ends of its range, as given");
    assert!(
        order(t0, start) != Ordering::Greater && order(start, t1) != Ordering::Greater,
        "a projection starts in its range [{t0}, {t1}], got {start}"
    );
    let has_ends = has_ends(curve, t0, t1);
    let (at_t0, at_t1) = (order(start, t0) == Ordering::Equal, order(start, t1) == Ordering::Equal);
    if has_ends && (at_t0 || at_t1) {
        let d = curve.derivatives(start, 1);
        if !falls_into(&d, point, at_t0) {
            return (start, point.dist(d.at(0)));
        }
    }
    let found = newton_foot(curve, point, start, t0, t1).filter(|(_, _, at)| {
        let (_, second) = at.squared_distance_derivatives(point);
        match convexity(second, at.at(2)) {
            Comparison::Greater | Comparison::Within => true,
            Comparison::Less => false,
        }
    });
    let Some((t, distance, _)) = found else {
        return project(curve, point, t0, t1);
    };
    let end = nearer_end(curve, point, t0, t1);
    match compare_exact(
        end.1,
        distance,
        "distances of the candidates of one projection, the nearest of which is the foot; a tie keeps the foot",
    ) {
        Ordering::Less if has_ends => end,
        Ordering::Less => project(curve, point, t0, t1),
        Ordering::Equal | Ordering::Greater => (t, distance),
    }
}

/// Whether the curve ends where the range [t0, t1] does: not over a whole period of a periodic curve, which goes on
/// there.
///
/// # Cost
/// O(1).
fn has_ends(curve: &Curve, t0: f64, t1: f64) -> bool {
    !curve.period().is_some_and(|period| covers_period(t0, t1, period))
}

/// The separation of `a` at t from `b` over [s0, s1]: the foot s, the distance d, the offset A − B of the point from
/// its foot, whose length is d, and D′ and D″ of D(t) = d² / 2.
///
/// D′ = (A − B) · A′ by the envelope theorem (the foot is a minimum in s). D″ = A′ · A′ + (A − B) · A″ − (A′ · B′) · s′
/// with s′ = (A′ · B′) / (B′ · B′ − (A − B) · B″) from differentiating (A − B) · B′ = 0, where the foot lies inside
/// the range; at an end s′ = 0. Where the denominator is not positive (beyond a centre of curvature of b) the last
/// term is left out; the root searches that use D″ are safeguarded and need only a usable slope.
///
/// The foot is known to [`PROJECTION_TARGET`] along `b`, and where that is no small part of the distance, A − B leans
/// by it: over 10⁻⁵ mm by 10⁻⁴, more than the angle at which two curves so close to each other mostly run, so its
/// product with A′ would have either sign. Inside the range the part along `b` is therefore taken off, which leaves the
/// offset across `b` to the second order of the error of the foot.
///
/// # Cost
/// 176 bytes, no allocation.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Separation {
    pub(crate) s: f64,
    pub(crate) distance: f64,
    /// The point A(t).
    pub(crate) point: Vec3,
    /// A′ at t and B′ at the foot.
    pub(crate) tangents: [Vec3; 2],
    /// A″ at t and B″ at the foot.
    pub(crate) bends: [Vec3; 2],
    pub(crate) offset: Vec3,
    pub(crate) slope: f64,
    pub(crate) curvature: f64,
}

impl Separation {
    /// The side of the slope of the distance here, by the rule of [`pm_numerics::Lipschitz::isolate`] (a value within
    /// the target of its root search has no side): `Within` where the curves meet to the accuracy of the projection
    /// (the distance within [`PROJECTION_TARGET`], the target of the searches of the distance: the place is a root
    /// itself), or where the distance runs flat over `lever`, a length of the parameter (the gap to a neighbouring
    /// value), to that accuracy: |d′| · `lever` ≤ the target, the angle between the curve and the direction to its
    /// foot times the lever of the gap, so that an extremum of the gap lies here within the target; otherwise the sign
    /// of D′, which is that of d′. D′ = d · d′ itself is no measure for a tolerance: it vanishes with d, where the
    /// curves cross at an angle.
    ///
    /// # Preconditions
    /// `lever` ≥ 0.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn slope_side(&self, lever: f64) -> Comparison {
        match classify(self.distance, PROJECTION_TARGET) {
            Comparison::Less | Comparison::Within => Comparison::Within,
            Comparison::Greater => classify(self.distance_slope() * lever, PROJECTION_TARGET),
        }
    }

    /// The derivative of the distance d itself: D′ / d, since D = ½·d²; 0 where the curves meet, where d has none.
    pub(crate) fn distance_slope(&self) -> f64 {
        match compare_exact(
            self.distance,
            0.0,
            "a distance as the divisor of D′, undefined only at zero",
        ) {
            Ordering::Greater => self.slope / self.distance,
            Ordering::Equal | Ordering::Less => 0.0,
        }
    }
}

pub(crate) fn separation(a: &Curve, b: &impl DistanceTarget, t: f64) -> Separation {
    let da = a.derivatives(t, 2);
    let foot = b.foot_of(da.at(0));
    let db = foot.derivatives;
    let mut offset = da.at(0) - db.at(0);
    if foot.inside
        && let Some(along) = db.at(1).normalized()
    {
        offset = offset.perpendicular_to(along);
    }
    let (slope, mut curvature) = da.squared_distance_derivatives(da.at(0) - offset);
    if foot.inside {
        curvature = with_moving_foot(curvature, da.at(1), offset, (db.at(1), db.at(2)));
    }
    Separation {
        s: foot.s,
        distance: foot.distance,
        point: da.at(0),
        tangents: [da.at(1), db.at(1)],
        bends: [da.at(2), db.at(2)],
        offset,
        slope,
        curvature,
    }
}

/// What the distance of a point is measured from: a curve over its range ([`PreparedCurve`]), or the pieces of a chain
/// ([`PreparedChain`]).
pub(crate) trait DistanceTarget {
    /// The foot of `point`: the nearest point of the target ([`TargetFoot`]).
    fn foot_of(&self, point: Vec3) -> TargetFoot;
}

/// The foot of a point on a [`DistanceTarget`]: the parameter of the foot on the curve it lies on, its distance from
/// the point, the derivatives of that curve there up to the second order, and whether it lies inside the range of that
/// curve, where it moves along the curve with the point; at an end of the range it stays.
///
/// Invariant: `derivatives` are those of the curve of the foot at `s`. Established by [`DistanceTarget::foot_of`].
#[derive(Clone, Copy, Debug)]
pub(crate) struct TargetFoot {
    s: f64,
    distance: f64,
    derivatives: CurveDerivatives,
    inside: bool,
}

impl DistanceTarget for PreparedCurve {
    /// The projection onto the curve over its range ([`PreparedCurve::project_at_foot`]), with the derivatives Newton
    /// ended on where it found the foot, else evaluated there.
    fn foot_of(&self, point: Vec3) -> TargetFoot {
        let (s, distance, at_foot) = self.project_at_foot(point);
        let derivatives = at_foot.unwrap_or_else(|| self.curve.derivatives(s, 2));
        // The projection returns an end of the range itself where the foot lies there.
        let inside = compare_exact(
            s,
            self.t0,
            "a foot against the start of its range, the start itself at it",
        ) == Ordering::Greater
            && compare_exact(s, self.t1, "a foot against the end of its range, the end itself at it") == Ordering::Less;
        TargetFoot {
            s,
            distance,
            derivatives,
            inside,
        }
    }
}

/// The pieces of a chain of curves, each prepared over its range ([`PreparedCurve`]): the distance of a point from the
/// chain is its distance from the nearest piece, and its foot is the foot there. A foot at a joint lies at the end of a
/// piece and stays there, as at an end of the chain: it lies on a corner, or where a smooth chain passes the point at
/// that very place.
///
/// Invariant: at least one piece. Established by [`PreparedChain::new`].
///
/// # Cost
/// A [`PreparedCurve`] per piece, whose boxes are computed on the first projection onto it.
#[derive(Clone, Debug)]
pub(crate) struct PreparedChain {
    pieces: Vec<PreparedCurve>,
}

impl PreparedChain {
    /// The pieces `pieces`, each a curve over its range, prepared.
    ///
    /// # Preconditions
    /// At least one piece; each range as [`PreparedCurve::new`] needs it.
    ///
    /// # Cost
    /// O(pieces), each curve cloned (cheap).
    pub(crate) fn new<'p>(pieces: impl IntoIterator<Item = &'p ChainPiece>) -> PreparedChain {
        let pieces: Vec<PreparedCurve> = pieces
            .into_iter()
            .map(|piece| PreparedCurve::new(&piece.curve, piece.t0, piece.t1))
            .collect();
        assert!(!pieces.is_empty(), "a chain to measure distances from has a piece");
        PreparedChain { pieces }
    }
}

impl DistanceTarget for PreparedChain {
    /// The foot on the nearest piece: the pieces are visited in their order, and a piece whose box lies farther than
    /// the nearest foot so far is left out, since every point of it lies in its box. Of two pieces at the same
    /// distance, the first.
    ///
    /// # Cost
    /// A projection onto every piece whose box comes within the nearest distance found before it; the boxes of a
    /// piece on its first visit.
    fn foot_of(&self, point: Vec3) -> TargetFoot {
        let mut nearest: Option<TargetFoot> = None;
        for piece in &self.pieces {
            if let Some(found) = &nearest
                && compare_exact(
                    piece.span_boxes().whole().distance_to(point),
                    found.distance,
                    "the distance of a box against the nearest distance found, a bound of the points in it",
                ) == Ordering::Greater
            {
                continue;
            }
            let foot = piece.foot_of(point);
            let nearer = nearest.as_ref().is_none_or(|found| {
                compare_exact(
                    foot.distance,
                    found.distance,
                    "distances of one point from the pieces of a chain, the nearest of which is the foot; a tie keeps \
                     the first",
                ) == Ordering::Less
            });
            if nearer {
                nearest = Some(foot);
            }
        }
        nearest.expect("a chain to measure distances from has a piece")
    }
}

/// D″ of D = ½·d², half the squared distance of a moving point A from a curve B, where the foot on B moves with A:
/// `fixed`, D″ for a foot that stays where it is (A′ · A′ + (A − B) · A″), less (A′ · B′)² / (B′ · B′ − (A − B) · B″),
/// with `velocity` A′, `offset` A − B and `foot` (B′, B″) at the foot. The foot moves by s′ = (A′ · B′) / (B′ · B′ − (A
/// − B) · B″), from differentiating (A − B) · B′ = 0. The denominator is D″ of the projection onto B; where it is not
/// positive, or within the resolution of zero (A at a centre of curvature of B, where the term would be its rounding
/// over nothing, [`convexity`]), the term is left out, and `fixed` is returned. The searches that take D″ as a slope
/// are safeguarded and need only a usable one.
///
/// # Cost
/// O(1).
pub(crate) fn with_moving_foot(fixed: f64, velocity: Vec3, offset: Vec3, foot: (Vec3, Vec3)) -> f64 {
    match foot_coupling(velocity, offset, foot) {
        Some((coupling, denominator)) => fixed - coupling * coupling / denominator,
        None => fixed,
    }
}

/// The motion s′ = (A′ · B′) / (B′ · B′ − (A − B) · B″) of the foot on a curve B of a moving point A (see
/// [`with_moving_foot`]), with `velocity` A′, `offset` A − B and `foot` (B′, B″) at the foot; zero where the
/// denominator is not positive beyond its resolution, as there.
///
/// # Cost
/// O(1).
pub(crate) fn foot_motion(velocity: Vec3, offset: Vec3, foot: (Vec3, Vec3)) -> f64 {
    match foot_coupling(velocity, offset, foot) {
        Some((coupling, denominator)) => coupling / denominator,
        None => 0.0,
    }
}

/// How far in space the foot on a curve B of a point A may lie from the nearest point of B near it, where the slope of
/// the squared distance at the foot is within `target` · |B′| of zero (the foot lies within `target` of the nearest
/// point along B, as the projection places it): with `offset` A − B and `foot` (B′, B″) at the foot, the slope
/// (A − B) · B′ moves by −(B′ · B′ − (A − B) · B″) per unit of the parameter of B, so the foot lies within
/// `target` · |B′| / (B′ · B′ − (A − B) · B″) of the nearest point in the parameter and `target` · |B′|² / (B′ · B′ −
/// (A − B) · B″) in space, to first order. Empty where the denominator is not positive beyond its resolution
/// ([`convexity`]): there the nearest point is no minimum of the distance along B that the bound could hold.
///
/// # Preconditions
/// `target` ≥ 0.
///
/// # Cost
/// O(1).
pub(crate) fn foot_accuracy(offset: Vec3, (tangent, acceleration): (Vec3, Vec3), target: f64) -> Option<f64> {
    assert!(
        compare_exact(target, 0.0, "a target as given, checked as the precondition") != Ordering::Less,
        "the target of a foot is not negative, got {target}"
    );
    foot_denominator(offset, (tangent, acceleration)).map(|denominator| target * tangent.dot(tangent) / denominator)
}

/// The coupling A′ · B′ and the denominator B′ · B′ − (A − B) · B″ of the motion of the foot ([`foot_motion`]),
/// empty where the denominator is not positive beyond its resolution ([`convexity`]).
fn foot_coupling(velocity: Vec3, offset: Vec3, foot: (Vec3, Vec3)) -> Option<(f64, f64)> {
    foot_denominator(offset, foot).map(|denominator| (velocity.dot(foot.0), denominator))
}

/// The denominator B′ · B′ − (A − B) · B″ of the motion of the foot on a curve B of a point A, D″ of the projection
/// onto B, with `offset` A − B and `foot` (B′, B″) at the foot; empty where it is not positive beyond its resolution
/// ([`convexity`]), where the nearest point is no minimum of the distance along B.
fn foot_denominator(offset: Vec3, (tangent, acceleration): (Vec3, Vec3)) -> Option<f64> {
    let denominator = tangent.dot(tangent) - offset.dot(acceleration);
    match convexity(denominator, acceleration) {
        Comparison::Greater => Some(denominator),
        Comparison::Less | Comparison::Within => None,
    }
}

/// The foot of a point on a curve found near a known one, with what a solver needs of it: the parameter, the
/// derivatives of the curve there and how the parameter moves with the point.
///
/// Invariant: `rate` is zero where the foot lies at an end of the range or where the distance along the curve is no
/// minimum beyond its resolution. Established by [`foot_near`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveFoot {
    /// The parameter of the foot.
    pub t: f64,
    /// The point of the curve there.
    pub at: Vec3,
    /// The first derivative of the curve there.
    pub tangent: Vec3,
    /// The second derivative of the curve there.
    pub acceleration: Vec3,
    /// The gradient of the parameter of the foot with respect to the point: B′ / (B′ · B′ − (A − B) · B″), from
    /// differentiating (A − B) · B′ = 0; zero at an end of the range, where the foot stays (a whole period of a
    /// periodic curve has none), and where the denominator is not positive beyond its resolution.
    pub rate: Vec3,
}

impl CurveFoot {
    /// Whether the foot is an isolated minimum of the distance of `point` along the curve: the sign of
    /// D″ = C′ · C′ − (p − C) · C″ there with the tolerance of [`convexity`]. `Greater` where it is; `Within` where
    /// `point` lies within the linear resolution of the centre of curvature of the foot, where every nearby place of
    /// the curve is as near (a point at the centre of an arc); `Less` beyond the centre, where the foot is no minimum.
    ///
    /// # Preconditions
    /// The foot is that of `point`.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::PI;
    ///
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::{Comparison, Vec3};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let outside = Vec3::new(0.0, 4.0, 0.0);
    /// assert_eq!(circle.foot_near(outside, 0.0, PI, 1.0).convexity(outside), Comparison::Greater);
    /// assert_eq!(circle.foot_near(Vec3::ZERO, 0.0, PI, 1.0).convexity(Vec3::ZERO), Comparison::Within);
    /// ```
    pub fn convexity(&self, point: Vec3) -> Comparison {
        let second = self.tangent.dot(self.tangent) - (point - self.at).dot(self.acceleration);
        convexity(second, self.acceleration)
    }
}

/// The foot of `point` on `curve` over [t0, t1] by Newton from `start` ([`project_from`]), with the derivatives of
/// the curve there and the rate of the foot ([`CurveFoot`]).
///
/// # Preconditions
/// t0 ≤ t1, finite; `start` lies in [t0, t1].
///
/// # Cost
/// That of [`project_from`] and one evaluation of two derivatives.
pub(crate) fn foot_near(curve: &Curve, point: Vec3, t0: f64, t1: f64, start: f64) -> CurveFoot {
    let (t, _) = project_from(curve, point, t0, t1, start);
    let d = curve.derivatives(t, 2);
    let (at, tangent, acceleration) = (d.at(0), d.at(1), d.at(2));
    let at_end = |end: f64| {
        has_ends(curve, t0, t1)
            && compare_exact(
                t,
                end,
                "the foot as the projection returns it, which is the end itself where it clamps",
            ) == Ordering::Equal
    };
    let rate = match at_end(t0) || at_end(t1) {
        true => Vec3::ZERO,
        false => foot_denominator(point - at, (tangent, acceleration))
            .map_or(Vec3::ZERO, |denominator| tangent * (1.0 / denominator)),
    };
    CurveFoot {
        t,
        at,
        tangent,
        acceleration,
        rate,
    }
}

/// D′ and D″ of the separation of `a` at `x` from `b` (see [`Separation`]): the function whose roots the searches for
/// the extremes of the distance refine.
pub(crate) fn separation_slope(a: &Curve, b: &impl DistanceTarget, x: f64) -> (f64, f64) {
    let s = separation(a, b, x);
    (s.slope, s.curvature)
}

/// The largest distance of `a` over [t0, t1] from `b`, a curve prepared over its range or a chain of them: at every
/// start value, and at the local maxima between start values where the slope of the distance changes from positive to
/// negative beyond its tolerance ([`Separation::slope_side`]), found by the safeguarded root search on D′; where it
/// lies within its tolerance at a start value off `b`, the maximum of the gap is that start value. Where the values
/// of a gap contradict its slopes, it holds a maximum the slopes do not bracket: a distance that falls at both ends of
/// the gap but is higher at its end than at its start rose between them, one that rises at both ends but is lower at
/// its end fell between them; there the largest distance in the gap is sought ([`Extremum::maximize`]). Where the
/// curves meet at a start value (the distance within [`PROJECTION_TARGET`]), the distance can only rise from it: a
/// maximum lies between it and a neighbour where the distance falls towards it beyond its tolerance
/// ([`maximum_from_meeting`]); between two start values where the curves meet none is sought, as for the slopes within
/// their tolerance. With a `limit`, a tolerance, it stops at the first point farther than that, in the order of the
/// start values, and checks `a` against it; without, it measures the largest distance, always
/// [`DistanceCheck::Within`]. A bracket whose root search fails (only for values that are not numbers) contributes its
/// start values only. `b` is prepared by the caller, so that many checks against the same curve (the chains of points
/// of an intersection) prepare it once.
///
/// # Preconditions
/// A `limit` is positive.
///
/// # Cost
/// O(spans · [`DISTANCE_SAMPLES`]) projections onto `b`, plus a root search per local maximum, or a search of the
/// maximum in a gap whose values contradict its slopes; beside a start value where the curves meet, up to log₂ of the
/// gap over the parameter resolution projections more to bracket it.
pub(crate) fn max_distance_between(
    a: &Curve,
    b: &impl DistanceTarget,
    t0: f64,
    t1: f64,
    limit: Option<f64>,
) -> DistanceCheck {
    max_distance_with(a, b, (t0, t1), limit, |_, _| None)
}

/// [`max_distance_between`] over the range `[t0, t1]`, with one place more between two neighbouring start values where
/// `between` names one: it gets both, the smaller first, each with the separation there.
fn max_distance_with(
    a: &Curve,
    b: &impl DistanceTarget,
    (t0, t1): (f64, f64),
    limit: Option<f64>,
    between: impl Fn((f64, &Separation), (f64, &Separation)) -> Option<f64>,
) -> DistanceCheck {
    if let Some(tol) = limit {
        assert!(
            compare_exact(tol, 0.0, "a tolerance as given, a precondition") == Ordering::Greater,
            "a tolerance is positive, got {tol}"
        );
    }
    let mut largest: f64 = 0.0;
    let mut previous: Option<(f64, Separation)> = None;
    // A distance, not negative, against the tolerance: within it the curves meet there. Without one, no point is
    // beyond.
    let beyond = |d: f64| limit.is_some_and(|tol| classify(d, tol) == Comparison::Greater);
    let largest_of = |x: f64, y: f64| {
        larger_exact(
            x,
            y,
            "distances found, the largest of which is the result; a tie changes nothing",
        )
    };
    // The sides of the slope at neighbouring start values bracket a maximum ([`Separation::slope_side`] over their
    // gap); where one lies off `b` with its slope within its tolerance, the start value is the extreme itself and
    // counts as one; where the curves meet at one, the distance rises from it.
    let meets = |s: &Separation| match classify(s.distance, PROJECTION_TARGET) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    for t in samples(a, t0, t1) {
        let here = separation(a, b, t);
        if beyond(here.distance) {
            return DistanceCheck::Exceeds(a.eval(t), here.distance);
        }
        largest = largest_of(largest, here.distance);
        let named = previous
            .as_ref()
            .and_then(|(tp, before)| between((*tp, before), (t, &here)));
        let maximum = |(tp, before): (f64, Separation)| {
            let lever = (t - tp).abs();
            // The values against the slopes: each distance lies within the target of its projection, so their
            // difference within the sum, inside which it tells nothing.
            let rise = compare_with_tolerance(here.distance, before.distance, PROJECTION_TARGET + PROJECTION_TARGET);
            let inside = || {
                let width = parameter_resolution_at(tp.abs() + t.abs());
                Some(Extremum::maximize(|x| separation(a, b, x).distance, tp, t, width).0)
            };
            match (meets(&before), meets(&here)) {
                (false, false) => match (before.slope_side(lever), here.slope_side(lever), rise) {
                    (Comparison::Greater, Comparison::Less, _) => {
                        Roots::find_in(|x| separation_slope(a, b, x), tp, t, 0.0).ok()
                    }
                    (Comparison::Less, Comparison::Less, Comparison::Greater)
                    | (Comparison::Greater, Comparison::Greater, Comparison::Less) => inside(),
                    (Comparison::Within, _, _) | (_, Comparison::Within, _) => None,
                    (Comparison::Less, Comparison::Less, Comparison::Less | Comparison::Within)
                    | (Comparison::Greater, Comparison::Greater, Comparison::Greater | Comparison::Within)
                    | (Comparison::Less, Comparison::Greater, _) => None,
                },
                (true, false) => match here.slope_side(lever) {
                    Comparison::Less => maximum_from_meeting(a, b, tp, t),
                    Comparison::Within | Comparison::Greater => None,
                },
                (false, true) => match before.slope_side(lever) {
                    Comparison::Greater => maximum_from_meeting(a, b, t, tp),
                    Comparison::Within | Comparison::Less => None,
                },
                (true, true) => None,
            }
        };
        for x in [named, previous.and_then(maximum)].into_iter().flatten() {
            let d = separation(a, b, x).distance;
            if beyond(d) {
                return DistanceCheck::Exceeds(a.eval(x), d);
            }
            largest = largest_of(largest, d);
        }
        previous = Some((t, here));
    }
    DistanceCheck::Within(largest)
}

/// The place of the maximum of the distance of `a` from `b` between `meet`, a parameter where the curves meet (the
/// distance within [`PROJECTION_TARGET`]), and `falls`, one where the distance falls towards `meet` beyond its
/// tolerance ([`Separation::slope_side`]): the distance rises from `meet` and falls at `falls`, so a maximum lies
/// between. The slope at `meet` is the rounding of zero and brackets nothing, so the gap is halved from `falls`
/// towards `meet` until a middle where the distance rises away from `meet` beyond its tolerance (the bracket of the
/// root search on D′ with the side of `falls`), or runs flat (the maximum itself); a middle where the curves still
/// meet moves `meet` there. Empty where the halving reaches the parameter resolution first (the rise lies within it),
/// or the root search fails (only for values that are not numbers).
///
/// # Preconditions
/// `meet` and `falls` are as above; either may be the larger.
///
/// # Cost
/// Up to log₂(|falls − meet| / resolution) projections onto `b`, mostly a few, and a root search.
fn maximum_from_meeting(a: &Curve, b: &impl DistanceTarget, meet: f64, falls: f64) -> Option<f64> {
    // Whether `falls` lies after `meet`: a slope of the distance away from `meet` rises with that sign.
    let forward = compare_exact(falls, meet, "two start values, distinct and ordered as given") == Ordering::Greater;
    let away = if forward { 1.0 } else { -1.0 };
    let (mut near, mut far) = (meet, falls);
    loop {
        let middle = (near + far) / 2.0;
        if same_parameter(middle, near) || same_parameter(middle, far) {
            return None;
        }
        let s = separation(a, b, middle);
        match classify(s.distance, PROJECTION_TARGET) {
            Comparison::Less | Comparison::Within => {
                near = middle;
                continue;
            }
            Comparison::Greater => {}
        }
        let lever = (far - near).abs();
        match classify(s.distance_slope() * away * lever, PROJECTION_TARGET) {
            Comparison::Greater => {
                let (lo, hi) = if forward { (middle, far) } else { (far, middle) };
                return Roots::find_in(|x| separation_slope(a, b, x), lo, hi, 0.0).ok();
            }
            Comparison::Within => return Some(middle),
            Comparison::Less => far = middle,
        }
    }
}

/// The largest distance of `a` over [t0, t1] from `b` over [s0, s1]: [`max_distance_between`], and where `b` nearly
/// closes, the gap between its ends as well. `a` can run on over it, and a gap narrower than the spacing of the start
/// values lies between two at which the curves meet. Their feet then lie at the two ends of `b`, farther apart than
/// half of its range; there the place of `a` in the middle between those nearest to the ends of `b` is looked at.
///
/// # Cost
/// That of [`max_distance_between`]; three projections more where feet lie that far apart.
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
    let over_the_gap = |(before, was): (f64, &Separation), (t, here): (f64, &Separation)| {
        let apart = compare_exact(
            (here.s - was.s).abs(),
            (s1 - s0) / 2.0,
            "whether a gap is looked for: feet half of the range apart are none of neighbouring places but at a gap, \
             and looking in vain changes nothing",
        );
        (apart == Ordering::Greater).then(|| {
            let onto_a = PreparedCurve::new(a, before, t);
            let [from, to] = [s0, s1].map(|s| onto_a.project(b.eval(s)).0);
            (from + to) / 2.0
        })
    };
    max_distance_with(a, &PreparedCurve::new(b, s0, s1), (t0, t1), Some(tol), over_the_gap)
}

/// The largest distance of `a` over [t0, t1] from the whole of `b`.
pub(crate) fn max_distance_to_curve(a: &Curve, b: &Curve, t0: f64, t1: f64, tol: f64) -> DistanceCheck {
    assert!(
        is_finite_range(t0, t1),
        "the largest distance needs a finite range, got [{t0}, {t1}]"
    );
    let (s0, s1) = b
        .principal_range(f64::NEG_INFINITY, f64::INFINITY)
        .expect("the whole line holds the curve")
        .ends();
    max_distance_between(a, &PreparedCurve::new(b, s0, s1), t0, t1, Some(tol))
}

/// The largest distance between two chains of curves, both ways: of every point of `a` from `b` and of every point of
/// `b` from `a`, each from the nearest piece of the other ([`PreparedChain`]), by [`max_distance_between`] piece by
/// piece. With a `limit`, a tolerance, it stops at the first point farther than that, `a` checked before `b`; without,
/// it measures the largest distance, always [`DistanceCheck::Within`].
///
/// # Preconditions
/// A `limit` is positive.
///
/// # Cost
/// That of [`max_distance_between`] for every piece of either chain against the other; a projection of a point onto
/// the pieces of the other chain whose boxes come within the nearest distance found.
pub(crate) fn max_distance_between_chains(a: &PreparedChain, b: &PreparedChain, limit: Option<f64>) -> DistanceCheck {
    let mut largest: f64 = 0.0;
    for (from, onto) in [(a, b), (b, a)] {
        for piece in &from.pieces {
            match max_distance_between(&piece.curve, onto, piece.t0, piece.t1, limit) {
                DistanceCheck::Exceeds(at, distance) => return DistanceCheck::Exceeds(at, distance),
                DistanceCheck::Within(distance) => {
                    largest = larger_exact(
                        largest,
                        distance,
                        "the largest distances of pieces, the largest of which is that of the chains; a tie changes \
                         nothing",
                    );
                }
            }
        }
    }
    DistanceCheck::Within(largest)
}

/// See [`crate::GeometricAlgorithmsCurve::parameter_map`].
pub(crate) fn parameter_map(
    curve: &Curve,
    (t0, t1): (f64, f64),
    other: &Curve,
    (s0, s1): (f64, f64),
    tol: f64,
) -> Option<(f64, f64)> {
    assert!(
        compare_exact(s0, s1, "the ends of a range as given, a precondition") == Ordering::Less,
        "a map of parameters needs s0 < s1, got [{s0}, {s1}]"
    );
    assert!(
        compare_exact(tol, 0.0, "a tolerance as given, a precondition") == Ordering::Greater,
        "a tolerance is positive, got {tol}"
    );
    let middle = (s0 + s1) / 2.0;
    let (tm, d) = project(curve, other.eval(middle), t0, t1);
    // Distances, not negative, against the tolerance: within it the curves lie on each other there.
    if classify(d, tol) == Comparison::Greater {
        return None;
    }
    let along = curve.derivative(tm);
    let a = other.derivative(middle).dot(along) / along.dot(along);
    // Only a slope of zero maps every parameter onto one; any other is checked at the samples below.
    if compare_exact(a, 0.0, "a slope of the map, degenerate only at zero") == Ordering::Equal || !a.is_finite() {
        return None;
    }
    let b = tm - a * middle;
    part_bounds(s0, s1, PARAMETER_MAP_CHECKS)
        .all(|s| classify(curve.eval(a * s + b).dist(other.eval(s)), tol) == Comparison::Within)
        .then_some((a, b))
}

/// Intervals of the range of the other curve at whose ends [`parameter_map`] checks the map: the ends, the quarters
/// and the middle. The map of a line on a line and of a circle on the same circle is affine and passes everywhere if
/// it passes at two places; four intervals find a curve that only touches or crosses at the middle, and a map that
/// is not affine (a curve with another parametrization) parts from it between the ends.
const PARAMETER_MAP_CHECKS: usize = 4;

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_geometry::{Ellipse2, Frame, Frame2, KnotVector, NurbsCurve, PCurve, Plane, Surface, SurfaceCurve};
    use pm_numerics::{Vec2, cos, sin};
    use pm_trace::{Trace, TraceLevel, monotonic_clock};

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
    fn holds_its_curve(spans: &SpanBoxes) {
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
    fn the_accuracy_of_a_foot_is_the_target_on_a_line_and_follows_the_curvature_of_a_circle() {
        // A point at the distance 2 from a line: the slope of the squared distance moves by |B′|² per unit, so the
        // foot is as accurate in space as its target. Outside a circle of radius 3 (B′ of length 3, B″ of length 3
        // towards the centre) the slope moves faster, 9 · (1 + 2 / 3), and the foot is more accurate, target · 3 / 5;
        // inside at the centre the slope does not move, and nothing bounds the foot.
        const TARGET: f64 = 1e-8;
        let up = Vec3::new(0.0, 2.0, 0.0);
        let on_line = foot_accuracy(up, (Vec3::X, Vec3::ZERO), TARGET).expect("a minimum");
        assert!((on_line - TARGET).abs() <= 1e-24, "{on_line}");
        let (tangent, inwards) = (Vec3::new(0.0, 3.0, 0.0), Vec3::new(-3.0, 0.0, 0.0));
        let outside = foot_accuracy(Vec3::new(2.0, 0.0, 0.0), (tangent, inwards), TARGET).expect("a minimum");
        assert!((outside - TARGET * 3.0 / 5.0).abs() <= 1e-24, "{outside}");
        assert_eq!(
            foot_accuracy(Vec3::new(-3.0, 0.0, 0.0), (tangent, inwards), TARGET),
            None
        );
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
    fn the_boxes_of_the_spans_are_built_once_and_are_those_of_the_curve() {
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        let circle = Curve::Circle(Circle::new(frame(), 2.0));
        for curve in [&ellipse, &circle] {
            let onto = PreparedCurve::new(curve, 0.3, 4.0);
            assert!(onto.spans.get().is_none(), "nothing is computed before it is asked");
            let spans = onto.span_boxes();
            assert!(std::ptr::eq(spans, onto.span_boxes()), "built once");
            let fresh = SpanBoxes::new(curve, 0.3, 4.0);
            assert_eq!((spans.bounds(), spans.boxes()), (fresh.bounds(), fresh.boxes()));
            assert_eq!(onto.bounds(), fresh.bounds());
            holds_its_curve(spans);
        }
    }

    #[test]
    fn a_prepared_curve_projects_as_the_curve_itself_however_often_it_is_asked() {
        // Closed forms and the general way, each point projected onto one prepared curve and onto the curve itself.
        let curves = [
            Curve::Line(Line::new(Vec3::new(1.0, 0.0, 2.0), Vec3::Y)),
            Curve::Circle(Circle::new(frame(), 2.0)),
            Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0)),
        ];
        for curve in &curves {
            let prepared = PreparedCurve::new(curve, 0.3, 4.0);
            for p in points() {
                assert_eq!(prepared.project(p), project(curve, p, 0.3, 4.0), "{p:?}");
                assert_eq!(prepared.project(p), project(curve, p, 0.3, 4.0), "again {p:?}");
            }
        }
    }

    /// The ellipse of semi-axes 3 and 1 of the tests as a curve on its plane, which is projected onto the general way.
    fn ellipse_without_closed_form() -> Curve {
        let (origin, x, y) = (Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let on_plane = PCurve::Ellipse2(Ellipse2::new(Frame2::new(origin, x, y), 3.0, 1.0));
        Curve::Surface(Arc::new(SurfaceCurve::new(
            Surface::Plane(Plane::new(frame())),
            on_plane,
        )))
    }

    #[test]
    fn a_span_projected_onto_again_evaluates_its_curve_at_the_foot_only() {
        // The curve at the start values of a span is read once; a second projection onto the prepared curve
        // evaluates it only where Newton goes, and finds what the first and a fresh curve find.
        let ellipse = ellipse_without_closed_form();
        let onto = PreparedCurve::new(&ellipse, 0.3, 4.0);
        let evaluations = |onto: &PreparedCurve, point: Vec3| {
            let (found, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
                onto.project(point)
            });
            (found, record.expect("recorded").counters.get(Counter::CurveEvaluations))
        };
        let (a, b) = (ellipse.eval(0.6) * 1.1, ellipse.eval(0.7) * 0.9);
        let (first, first_count) = evaluations(&onto, a);
        let (again, again_count) = evaluations(&onto, a);
        let (other, _) = evaluations(&onto, b);
        assert_eq!(first, again);
        assert_eq!(first, PreparedCurve::new(&ellipse, 0.3, 4.0).project(a));
        assert_eq!(other, PreparedCurve::new(&ellipse, 0.3, 4.0).project(b));
        assert!(
            again_count < first_count,
            "{again_count} evaluations the second time, {first_count} the first"
        );
    }

    #[test]
    fn the_derivatives_at_a_foot_found_by_newton_are_those_of_the_curve_there() {
        let ellipse = ellipse_without_closed_form();
        let onto = PreparedCurve::new(&ellipse, 0.3, 4.0);
        let mut found = 0;
        for p in points() {
            let (t, d, at) = onto.project_at_foot(p);
            assert_eq!((t, d), onto.project(p), "{p:?}");
            if let Some(at) = at {
                found += 1;
                assert_eq!(at, ellipse.derivatives(t, 2), "{p:?}");
            }
        }
        assert!(found > 0, "Newton finds the foot of some of the points");
        // A closed form has none: the foot is not found by a search.
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert_eq!(
            PreparedCurve::new(&line, 0.0, 2.0)
                .project_at_foot(Vec3::new(1.0, 1.0, 0.0))
                .2,
            None
        );
    }

    #[test]
    fn a_continued_projection_computes_boxes_only_where_a_span_lies_beside_the_foot() {
        let ellipse = ellipse_without_closed_form();
        // The range [0.3, 1.0] lies in one span of the ellipse, [0.3, 4.0] crosses two of its bounds.
        for (t1, spans_beside) in [(1.0, false), (4.0, true)] {
            let onto = PreparedCurve::new(&ellipse, 0.3, t1);
            let point = ellipse.eval(0.6) * 1.1;
            let found = onto.project_near(point, 0.6).expect("a minimum near the start");
            assert_eq!(onto.spans.get().is_some(), spans_beside, "over [0.3, {t1}]");
            let general = PreparedCurve::new(&ellipse, 0.3, t1).project(point);
            assert!(
                (found.0 - general.0).abs() < 1e-6 && (found.1 - general.1).abs() < 1e-9,
                "{found:?} against {general:?}"
            );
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
            let (tg, dg, _) = PreparedCurve::new(&line, -2.0, 3.0).project_general(p);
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
                let (tg, dg, _) = PreparedCurve::new(&circle, t0, t1).project_general(p);
                assert!((d - dg).abs() < 1e-9, "{p:?} over [{t0}, {t1}]: {d} against {dg}");
                assert!(circle.eval(t).dist(circle.eval(tg)) < 1e-5);
            }
        }
    }

    #[test]
    fn the_feet_on_an_ellipse_match_the_general_way() {
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        for (t0, t1) in [(0.0, TAU), (0.3, 1.9), (-2.0, 0.5), (1.0, 1.0 + 3.0 * PI)] {
            for p in points() {
                let (t, d) = project(&ellipse, p, t0, t1);
                let (tg, dg, _) = PreparedCurve::new(&ellipse, t0, t1).project_general(p);
                assert!((d - dg).abs() < 1e-9, "{p:?} over [{t0}, {t1}]: {d} against {dg}");
                assert!(ellipse.eval(t).dist(ellipse.eval(tg)) < 1e-5);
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

    /// The distance from points on the normal of a circle at a point of it: convex nearer than the centre, concave
    /// beyond it, and within the linear resolution of the centre undecided.
    #[test]
    fn the_distance_from_a_curve_changes_its_convexity_at_the_centre_of_curvature() {
        let circle = Circle::new(frame(), 2.0);
        let d = Curve::Circle(circle).derivatives(0.7, 2);
        let towards = (frame().origin() - d.at(0)).normalized().expect("off the centre");
        let at = |depth: f64| {
            let (_, second) = d.squared_distance_derivatives(d.at(0) + towards * depth);
            convexity(second, d.at(2))
        };
        assert_eq!(at(0.0), Comparison::Greater, "on the curve");
        assert_eq!(at(1.5), Comparison::Greater, "inside");
        assert_eq!(at(2.0), Comparison::Within, "the centre");
        assert_eq!(
            at(2.0 + 0.5 * LINEAR_RESOLUTION),
            Comparison::Within,
            "beside the centre"
        );
        assert_eq!(at(2.0 - 2.0 * LINEAR_RESOLUTION), Comparison::Greater);
        assert_eq!(at(2.0 + 2.0 * LINEAR_RESOLUTION), Comparison::Less);
        assert_eq!(at(3.0), Comparison::Less, "beyond");
        // A line is convex everywhere.
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X)).derivatives(0.3, 2);
        let (_, second) = line.squared_distance_derivatives(Vec3::new(5.0, 7.0, -1.0));
        assert_eq!(convexity(second, line.at(2)), Comparison::Greater);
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

    /// The general projection as the documentation gives it, the general case of [`PreparedCurve::project_general`]:
    /// Newton from every start value of every span, the ends of the spans included, and every start value a candidate;
    /// the smallest distance wins, on equal distances the smallest parameter.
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
                if let Some((t, ..)) = newton_foot(curve, point, start, w[0], w[1]) {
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

    /// Asserts that the points of `curve` over [0, 1] are their own feet, and that no place of the curve lies nearer to
    /// points beside it than their feet.
    fn assert_feet_are_nearest(curve: &Curve, what: &str) {
        // The target of Newton is that of the speed where it starts, which may be some times the speed at the foot.
        let tol = 10.0 * PROJECTION_TARGET;
        let count = 4000;
        let places: Vec<Vec3> = (0..=count)
            .map(|k| curve.eval(f64::from(k) / f64::from(count)))
            .collect();
        for k in 0..=200 {
            let t = f64::from(k) / 200.0;
            let on = curve.eval(t);
            let (foot, distance) = project(curve, on, 0.0, 1.0);
            assert!(distance <= tol, "{what}, {t}: {foot} at {distance}");
            assert!(curve.eval(foot).dist(on) <= tol, "{what}, {t}: {foot}");
            for aside in [frame().x() * 0.4, frame().y() * -0.3, frame().z() * 2.0] {
                let (_, distance) = project(curve, on + aside, 0.0, 1.0);
                let least = places.iter().map(|p| p.dist(on + aside)).fold(f64::INFINITY, f64::min);
                assert!(
                    distance <= least + NEARER_FOOT_MARGIN,
                    "{what}, {t}: {distance} against {least}"
                );
            }
        }
    }

    #[test]
    fn a_point_of_a_conic_is_its_own_foot() {
        // From nearly the chord, over one with a hook at its end narrower than the way between two start values, to
        // nearly the two legs, which the curve runs along within a few hundredths of its range.
        let triangles = [
            [(3.0, 1.0), (12.0, -9.0), (13.0, 4.0)],
            [(0.0, 0.0), (60.0, 4.0), (10.0, 0.0)],
            [(0.0, 0.0), (40.0, 0.05), (100.0, 0.0)],
        ];
        for triangle in triangles {
            let [start, apex, end] = triangle.map(|(a, b)| frame().global(Vec3::new(a, b, 0.0)));
            for weight in [0.02, 0.7, 1.0, 4.0, 49.0, 999.0] {
                let conic = NurbsCurve::conic(start, apex, end, weight).expect("regular");
                assert_feet_are_nearest(&Curve::Nurbs(Arc::new(conic)), &format!("{triangle:?} {weight}"));
            }
        }
    }

    #[test]
    fn a_conic_has_every_foot_and_no_farthest_place_among_its_feet() {
        // A slender parabola seen from beside its axis: a foot on each of its two legs, close together, and the vertex
        // between them no foot, as the point lies beyond its centre of curvature.
        let at = |a: f64, b: f64| frame().global(Vec3::new(a, b, 0.0));
        let conic = NurbsCurve::conic(at(0.0, 0.0), at(60.0, 0.5), at(0.0, 1.0), 1.0).expect("regular");
        let conic = Curve::Nurbs(Arc::new(conic));
        let point = at(29.0, 0.501);
        let feet = PreparedCurve::new(&conic, 0.0, 1.0).feet(point);
        for (t, d) in &feet {
            let near = [t - 1e-4, t + 1e-4].map(|t| conic.eval(t).dist(point));
            assert!(near.iter().all(|n| n >= d), "{t} {d} {near:?}");
        }
        let sides = [0.0, 0.5].map(|lo| feet.iter().any(|&(t, _)| lo < t && t < lo + 0.5));
        assert_eq!(sides, [true, true], "{feet:?}");
        // Seen from the centre of a circle every place is as near.
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let arc = NurbsCurve::conic(at(2.0, 0.0), at(2.0, 2.0), at(0.0, 2.0), w).expect("regular");
        let (_, distance) = project(&Curve::Nurbs(Arc::new(arc)), at(0.0, 0.0), 0.0, 1.0);
        assert!((distance - 2.0).abs() < 1e-12);
    }

    #[test]
    fn a_point_of_a_rational_cubic_with_large_weights_is_its_own_foot() {
        let points =
            [(3.0, 1.0), (12.0, -9.0), (20.0, 2.0), (13.0, 8.0)].map(|(a, b)| frame().global(Vec3::new(a, b, 0.0)));
        for weight in [0.05, 1.0, 9.0, 49.0, 499.0] {
            let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots");
            let weights = vec![1.0, weight, weight, 1.0];
            let cubic = NurbsCurve::new(Arc::new(knots), points.to_vec(), weights).expect("regular");
            assert_feet_are_nearest(&Curve::Nurbs(Arc::new(cubic)), &format!("a cubic of {weight}"));
        }
    }

    #[test]
    fn newton_from_known_derivatives_finds_the_foot_with_the_derivatives_there() {
        // The foot of points around a wave and an ellipse, from start values near and far: that of `newton_foot`, with
        // the derivatives of the curve at it as an evaluation there gives them, also where Newton starts at the foot.
        let wave = planar_nurbs(
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0, 4.0, 4.0],
            &[
                (-3.0, 0.0),
                (-2.0, 1.0),
                (-1.0, -1.0),
                (0.0, 1.0),
                (1.0, -1.0),
                (2.0, 1.0),
                (3.0, 0.0),
            ],
        );
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        for (curve, (t0, t1)) in [(&wave, (0.0, 4.0)), (&ellipse, (0.0, TAU))] {
            for k in 0..=16 {
                let t = t0 + (t1 - t0) * f64::from(k) / 16.0;
                let point = curve.eval(t) + frame().z() * 0.05 + frame().y() * 0.03;
                for start in [t, t + 0.05 * (t1 - t0), t - 0.1 * (t1 - t0)].map(|s| s.clamp(t0, t1)) {
                    let found = newton_foot(curve, point, start, t0, t1).map(|(t, d, _)| (t, d));
                    let from = newton_foot_from(curve, point, (start, curve.derivatives(start, 2)), (t0, t1));
                    assert_eq!(
                        from.map(|(t, _)| t),
                        found.map(|(t, _)| t),
                        "from {start} for {point:?}"
                    );
                    if let Some((foot, at)) = from {
                        assert_eq!(at, curve.derivatives(foot, 2), "at the foot {foot}");
                        assert_eq!(
                            found,
                            Some((foot, point.dist(curve.eval(foot)))),
                            "the distance at {foot}"
                        );
                    }
                }
            }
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

    /// The least distance of `point` from the ellipse over [t0, t1] at `count` places of equal steps.
    fn least_of(ellipse: &Curve, point: Vec3, (t0, t1): (f64, f64), count: usize) -> f64 {
        (0..=count)
            .map(|k| point.dist(ellipse.eval(t0 + (t1 - t0) * k as f64 / count as f64)))
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn a_point_on_a_slender_ellipse_near_its_tip_projects_onto_itself_and_not_across_the_major_axis() {
        // The ellipses in which a plane cuts a round almost along it: 81 and 47 times as long as wide.
        for (major, minor) in [(40.516, 0.5), (6633.14, 141.045), (3.0, 1.0)] {
            let e = Curve::Ellipse(Ellipse::new(frame(), major, minor));
            for k in 0..2000 {
                let t = TAU * (f64::from(k) + 0.37) / 2000.0;
                let (found, distance) = project(&e, e.eval(t), 0.0, TAU);
                assert!(
                    distance < 1e-9 * major,
                    "{major} x {minor} at {t}: {found}, {distance} off"
                );
            }
        }
    }

    #[test]
    fn the_projection_onto_an_ellipse_is_the_nearest_of_many_places_also_from_the_axes_and_over_a_part() {
        const PLACES: usize = 20_000;
        let place = |x: f64, y: f64, z: f64| {
            let f = frame();
            f.origin() + f.x() * x + f.y() * y + f.z() * z
        };
        for (major, minor) in [(3.0, 1.0), (3.0, 3.0), (10.0, 0.2)] {
            let e = Curve::Ellipse(Ellipse::new(frame(), major, minor));
            for x in [-1.5, -0.95, -0.3, 0.0, 1e-9, 0.4, 0.999, 2.0] {
                for y in [-40.0, -1.0, -0.2, 0.0, 1e-9, 0.6, 3.0] {
                    let p = place(x * major, y * minor, 0.3);
                    for (t0, t1) in [(0.0, TAU), (-1.0, 0.7), (2.9, 3.3), (3.2, 9.0), (1.0, 1.0)] {
                        let (t, d) = project(&e, p, t0, t1);
                        assert!((t0..=t1).contains(&t) && (p.dist(e.eval(t)) - d).abs() < 1e-12);
                        let least = least_of(&e, p, (t0, t1), PLACES);
                        assert!(
                            d <= least + 1e-12,
                            "{major} x {minor}, {x}, {y} over [{t0}, {t1}]: {d} > {least}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn a_point_of_the_major_axis_of_an_ellipse_projects_onto_the_foot_at_the_smaller_parameter() {
        // The frame of the axes, so that the point lies on the major axis without a rounding. Both feet lie at
        // cos t = a·x / (a² − b²) = 3 / 8.
        let e = Curve::Ellipse(Ellipse::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            3.0,
            1.0,
        ));
        let foot = acos(0.375);
        for (range, expected) in [((0.0, TAU), foot), ((-PI, PI), -foot), ((2.0, 7.0), TAU - foot)] {
            let (t, _) = project(&e, Vec3::X, range.0, range.1);
            assert!((t - expected).abs() < 1e-9, "over {range:?}: {t} against {expected}");
        }
    }

    #[test]
    fn a_point_inside_the_evolute_of_an_ellipse_has_two_feet_and_one_outside_a_single_one() {
        let e = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        let f = frame();
        let feet = |x: f64, y: f64| {
            let mut feet = PreparedCurve::new(&e, 0.0, TAU).feet(f.origin() + f.x() * x + f.y() * y);
            // The projection comes first and once more among the feet.
            feet.remove(0);
            feet.len()
        };
        // The evolute meets the major axis at (a² − b²) / a = 8 / 3 and the minor one at (a² − b²) / b = 8.
        for (x, y, count) in [
            (0.5, 0.3, 2),
            (-2.6, 0.0, 2),
            (2.7, 0.0, 1),
            (0.0, -7.9, 2),
            (0.0, 8.1, 1),
            (-2.0, 3.0, 1),
            (0.0, 0.0, 2),
        ] {
            assert_eq!(feet(x, y), count, "({x}, {y})");
        }
    }

    #[test]
    fn every_foot_of_a_point_is_a_local_minimum_and_the_projection_comes_first() {
        let e = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        let prepared = PreparedCurve::new(&e, 0.0, TAU);
        for p in points() {
            let feet = prepared.feet(p);
            assert_eq!(feet[0], prepared.project(p), "the projection first");
            for &(t, d) in &feet {
                assert!((p.dist(e.eval(t)) - d).abs() < 1e-12, "the distance of the foot");
                // A local minimum: no nearer place a little either way.
                for side in [-1e-4, 1e-4] {
                    assert!(d <= p.dist(e.eval(t + side)) + 1e-12, "{p:?} at {t}: a minimum");
                }
            }
        }
        // On a circle the projection alone: its only local minimum.
        let circle = Curve::Circle(pm_geometry::Circle::new(frame(), 2.0));
        let p = frame().origin() + frame().x() * 5.0;
        assert_eq!(PreparedCurve::new(&circle, 0.0, TAU).feet(p).len(), 1);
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
    fn a_projection_from_any_start_on_a_closed_curve_is_a_foot_all_around_it() {
        // Over a whole period, in and out of the plane, inside and outside, from a start anywhere: the place found is
        // one where the distance changes no more along the curve, however far around it lies, and so it is a circle's
        // nearest. A whole period has no ends, so none of them is found.
        let closed = [
            Curve::Circle(Circle::new(frame(), 2.0)),
            Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0)),
        ];
        let place = |angle: f64, share: f64, above: f64| {
            let f = frame();
            f.origin() + (f.x() * cos(angle) + f.y() * sin(angle)) * share + f.z() * above
        };
        // The target of Newton is one of the speed where it starts, up to three times that at the foot on the ellipse.
        let allowed = 3.0 * PROJECTION_TARGET;
        for curve in &closed {
            for start in [-PI, 0.0, 1.0] {
                for k in 0..24 {
                    let angle = TAU * (f64::from(k) + 0.25) / 24.0;
                    for (share, above) in [(0.7, 0.0), (0.7, 1.5), (2.5, 0.0), (6.0, 4.0)] {
                        let p = place(angle, share, above);
                        let foot = foot_near(curve, p, -PI, PI, start);
                        let slope = (p - foot.at).dot(foot.tangent) / foot.tangent.length();
                        assert!(slope.abs() <= allowed, "{p:?} from {start}: {foot:?} leans by {slope}");
                        assert_ne!(
                            foot.rate,
                            Vec3::ZERO,
                            "{p:?} from {start}: the foot moves with the point"
                        );
                        if matches!(curve, Curve::Circle(_)) {
                            let nearest = project(curve, p, -PI, PI).1;
                            assert!((p.dist(foot.at) - nearest).abs() < 1e-9, "{p:?} from {start}");
                        }
                    }
                }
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
        let onto = PreparedCurve::new(&axis, -5.0, 5.0);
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
    fn the_largest_distance_finds_the_maximum_beside_a_start_value_where_the_curves_meet() {
        // A curve of degree 9 over [0, 1] at the height h(t) = P(t) + T/2 above a line, over the first of its pieces,
        // [0, 1/4], whose start values are its eighths g·k with g = 1/32; P has roots at 0, at g + ε and at 2g, …, 8g:
        // at every start value but g the curves meet within the target of the projection T, at g the distance is half
        // the tolerance and falls, and between 0 and g it rises to more than twice the tolerance. The start value 0
        // has no slope beyond its tolerance, being a place where the curves meet, but from a meeting the distance can
        // only rise: the maximum between it and the falling g is sought. The same curve reversed, over its last piece
        // [3/4, 1], has the meeting after the falling start value.
        const TOL: f64 = 1e-3;
        const GAP: f64 = 1.0 / 32.0;
        const EPSILON: f64 = 0.04 * GAP;
        let times = |p: &[f64], q: &[f64]| {
            let mut r = vec![0.0; p.len() + q.len() - 1];
            for (i, a) in p.iter().enumerate() {
                for (j, b) in q.iter().enumerate() {
                    r[i + j] += a * b;
                }
            }
            r
        };
        let at = |p: &[f64], t: f64| p.iter().rev().fold(0.0, |acc, c| acc * t + c);
        let mut roots = vec![0.0, GAP + EPSILON];
        roots.extend((2..=8).map(|k| GAP * f64::from(k)));
        let unit = roots.iter().fold(vec![1.0], |p, &r| times(&p, &[-r, 1.0]));
        let scale = TOL / 2.0 / at(&unit, GAP);
        let mut height: Vec<f64> = unit.iter().map(|c| c * scale).collect();
        height[0] += PROJECTION_TARGET / 2.0;
        let bump = (1..64)
            .map(|k| at(&height, GAP * f64::from(k) / 64.0))
            .fold(0.0, f64::max);
        assert!(bump > 2.0 * TOL, "a bump of {bump}");
        let along = pm_numerics::Polynomial::new(&[0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0.0, 1.0);
        let up = pm_numerics::Polynomial::new(&height, 0.0, 1.0);
        let forwards: Vec<Vec3> = along
            .coefficients()
            .iter()
            .zip(up.coefficients())
            .map(|(&x, &y)| frame().global(Vec3::new(x, y, 0.0)))
            .collect();
        for mirrored in [false, true] {
            let mut points = forwards.clone();
            if mirrored {
                points.reverse();
            }
            let mut knots = vec![0.0; 10];
            knots.extend([1.0; 10]);
            let knots = KnotVector::new(9, knots, false).expect("knots");
            let curve = Curve::Nurbs(Arc::new(
                NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
            ));
            let line = Curve::Line(Line::new(frame().global(Vec3::ZERO), frame().x()));
            let (t0, t1) = if mirrored {
                (1.0 - 8.0 * GAP, 1.0)
            } else {
                (0.0, 8.0 * GAP)
            };
            let ts = samples(&curve, t0, t1);
            assert_eq!(ts.len(), 9, "the start values are the eighths of the piece: {ts:?}");
            match max_distance_to_curve(&curve, &line, t0, t1, TOL) {
                // At least the largest of 64 samples of the bump, and not much beyond it.
                DistanceCheck::Exceeds(_, d) => assert!(d >= bump && d < bump + TOL, "{d} against {bump}"),
                other => panic!("the bump of {bump} lies beyond the tolerance, mirrored {mirrored}, got {other:?}"),
            }
        }
    }

    #[test]
    fn the_largest_distance_finds_a_maximum_where_the_values_of_a_gap_contradict_its_slopes() {
        // A curve of degree 9 over [0, 1] at the height h(t) = s (t − ε)(t − r)(1 − t/8g)⁷ above a line, over the first
        // of its pieces, [0, 8g] with g = 1/32, whose start values are its eighths. Between 0 and g the height falls
        // through zero at ε and turns into a bump below the line, the largest distance of the piece; at both 0 and g
        // the distance falls, but it is higher at g than at 0: it rose between them, so the gap holds a maximum its
        // slopes do not bracket. The largest of the start values lies below the bump.
        const GAP: f64 = 1.0 / 32.0;
        const EPSILON: f64 = 0.04 * GAP;
        const RISE: f64 = 1.3 * GAP;
        const SCALE: f64 = 5.0;
        let times = |p: &[f64], q: &[f64]| {
            let mut r = vec![0.0; p.len() + q.len() - 1];
            for (i, a) in p.iter().enumerate() {
                for (j, b) in q.iter().enumerate() {
                    r[i + j] += a * b;
                }
            }
            r
        };
        let at = |p: &[f64], t: f64| p.iter().rev().fold(0.0, |acc, c| acc * t + c);
        let fading = (0..7).fold(vec![1.0], |p, _| times(&p, &[1.0, -1.0 / (8.0 * GAP)]));
        let height: Vec<f64> = times(&times(&fading, &[-EPSILON, 1.0]), &[-RISE, 1.0])
            .iter()
            .map(|c| c * SCALE)
            .collect();
        let dense = (0..=8000)
            .map(|k| at(&height, 8.0 * GAP * f64::from(k) / 8000.0).abs())
            .fold(0.0, f64::max);
        let starts = (0..=8)
            .map(|k| at(&height, GAP * f64::from(k)).abs())
            .fold(0.0, f64::max);
        assert!(starts < 0.9 * dense, "the start values reach {starts} of {dense}");
        let along = pm_numerics::Polynomial::new(&[0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0.0, 1.0);
        let up = pm_numerics::Polynomial::new(&height, 0.0, 1.0);
        let points: Vec<Vec3> = along
            .coefficients()
            .iter()
            .zip(up.coefficients())
            .map(|(&x, &y)| frame().global(Vec3::new(x, y, 0.0)))
            .collect();
        let mut knots = vec![0.0; 10];
        knots.extend([1.0; 10]);
        let knots = KnotVector::new(9, knots, false).expect("knots");
        let curve = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ));
        let line = Curve::Line(Line::new(frame().global(Vec3::ZERO), frame().x()));
        let (s0, s1) = line
            .principal_range(f64::NEG_INFINITY, f64::INFINITY)
            .expect("the whole line holds the curve")
            .ends();
        let target = PreparedCurve::new(&line, s0, s1);
        let (first, second) = (separation(&curve, &target, 0.0), separation(&curve, &target, GAP));
        assert_eq!(
            (first.slope_side(GAP), second.slope_side(GAP)),
            (Comparison::Less, Comparison::Less),
            "the distance falls at both ends of the first gap"
        );
        assert!(second.distance > first.distance);
        let DistanceCheck::Within(d) = max_distance_to_curve(&curve, &line, 0.0, 8.0 * GAP, 1.0) else {
            panic!("within 1");
        };
        assert!((d - dense).abs() < 1e-9, "{d} against {dense}");
    }

    #[test]
    fn the_largest_distance_between_chains_takes_each_point_from_the_nearest_piece_of_the_other() {
        // A quarter circle as one piece and as two: the foot of a point of one runs on from piece to piece of the
        // other, and they lie on each other. Against the polygon of the two chords, both ways the sagitta of an eighth
        // of the circle.
        let r = 2.0;
        let circle = Curve::Circle(Circle::new(frame(), r));
        let whole = [ChainPiece::new(circle.clone(), 0.0, PI / 2.0, false)];
        let halves = [
            ChainPiece::new(circle.clone(), 0.0, PI / 4.0, false),
            ChainPiece::new(circle.clone(), PI / 4.0, PI / 2.0, false),
        ];
        let corners = [circle.eval(0.0), circle.eval(PI / 4.0), circle.eval(PI / 2.0)];
        let chords: Vec<ChainPiece> = corners
            .windows(2)
            .map(|w| {
                let length = w[0].dist(w[1]);
                ChainPiece::new(
                    Curve::Line(Line::new(w[0], (w[1] - w[0]) * (1.0 / length))),
                    0.0,
                    length,
                    false,
                )
            })
            .collect();
        let (whole, halves, chords) = (
            PreparedChain::new(&whole),
            PreparedChain::new(&halves),
            PreparedChain::new(&chords),
        );
        let DistanceCheck::Within(d) = max_distance_between_chains(&whole, &halves, None) else {
            panic!("without a limit, within");
        };
        assert!(d < 1e-12, "{d}");
        let sagitta = r * (1.0 - cos(PI / 8.0));
        for (a, b) in [(&whole, &chords), (&chords, &whole)] {
            let DistanceCheck::Within(d) = max_distance_between_chains(a, b, None) else {
                panic!("without a limit, within");
            };
            assert!((d - sagitta).abs() < 1e-9, "{d} against {sagitta}");
        }
        assert!(matches!(
            max_distance_between_chains(&whole, &chords, Some(sagitta / 2.0)),
            DistanceCheck::Exceeds(..)
        ));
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

    #[test]
    fn a_turn_does_not_lie_on_another_whose_gap_it_covers() {
        // Two arcs of one circle, each a turn without a gap somewhere else, from a hundredth of a degree to a quarter
        // turn wide: each covers the gap of the other, half of whose chord is the largest distance.
        let circle = Curve::Circle(Circle::new(frame(), 40.0));
        for gap in [PI / 18_000.0, 0.01, 0.07, 0.3, PI / 2.0] {
            for at in [0.8, 1.7, 2.9, 4.1] {
                let (t0, t1) = (0.0, TAU - gap);
                let (s0, s1) = (at + gap, at + TAU);
                match max_distance_to_piece(&circle, &circle, t0, t1, s0, s1, LINEAR_RESOLUTION) {
                    DistanceCheck::Exceeds(p, d) => {
                        assert!(d <= 80.0 * sin(gap / 4.0) + 1e-9, "{gap} at {at}: {d}");
                        assert!(project(&circle, p, s0, s1).1 > LINEAR_RESOLUTION, "{gap} at {at}");
                    }
                    other => panic!("{gap} at {at}: the gap is covered, got {other:?}"),
                }
                // The same turn lies on itself, and its part on it.
                for (from, to) in [(t0, t1), (at, at + 0.5)] {
                    match max_distance_to_piece(&circle, &circle, from, to, t0, t1, LINEAR_RESOLUTION) {
                        DistanceCheck::Within(d) => assert!(d < 1e-9, "{gap} at {at}: {d}"),
                        other => panic!("{gap} at {at}: a part lies on its whole, got {other:?}"),
                    }
                }
            }
        }
    }

    /// A cubic NURBS in the plane of `frame()` through the control points `points` on uniform clamped knots: one span
    /// per control point beyond the fourth.
    fn cubic_through(points: &[(f64, f64)]) -> Curve {
        let last = (points.len() - 3) as f64;
        let mut knots = vec![0.0; 4];
        knots.extend((1..points.len() - 3).map(|k| k as f64));
        knots.extend([last; 4]);
        planar_nurbs(knots, points)
    }

    /// The same foot as the general projection: the distance within the target of the projection, the point within
    /// a micrometre.
    fn same_foot(curve: &Curve, near: (f64, f64), general: (f64, f64)) {
        assert!(
            (near.1 - general.1).abs() <= PROJECTION_TARGET,
            "{near:?} against {general:?}"
        );
        assert!(
            curve.eval(near.0).dist(curve.eval(general.0)) < 1e-6,
            "{near:?} against {general:?}"
        );
    }

    /// A hairpin of 13 spans in the plane of `frame()`: out along y = 0 and back along y = 0.4, two arms close beside
    /// each other as the contact curves of two rounds where they meet.
    fn hairpin() -> Curve {
        let mut points: Vec<(f64, f64)> = (0..8).map(|i| (f64::from(i), 0.0)).collect();
        points.extend((0..8).rev().map(|i| (f64::from(i), 0.4)));
        cubic_through(&points)
    }

    #[test]
    fn a_projection_continued_on_a_smooth_curve_is_the_projection() {
        // Points beside an ellipse and a wave of 12 spans, each continued from the foot of a point a little before it,
        // as a walk along another curve gives it.
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        let wave = cubic_through(
            &(0..15)
                .map(|i| (f64::from(i), 0.3 * sin(f64::from(i))))
                .collect::<Vec<_>>(),
        );
        for (curve, (t0, t1)) in [(&ellipse, (0.0, TAU)), (&wave, (0.0, 12.0))] {
            let onto = PreparedCurve::new(curve, t0, t1);
            for k in 1..40 {
                let t = t0 + (t1 - t0) * f64::from(k) / 40.0;
                let lift = frame().z() * 0.05 + frame().y() * 0.03;
                let point = curve.eval(t) + lift;
                let before = onto.project(curve.eval(t - (t1 - t0) / 200.0) + lift).0;
                let near = onto
                    .project_near(point, before)
                    .expect("Newton converges near the foot");
                same_foot(curve, near, onto.project(point));
            }
        }
    }

    #[test]
    fn a_projection_continued_to_an_end_or_onto_a_closed_form_is_the_projection() {
        let wave = cubic_through(
            &(0..8)
                .map(|i| (f64::from(i), 0.2 * sin(f64::from(i))))
                .collect::<Vec<_>>(),
        );
        let onto = PreparedCurve::new(&wave, 1.0, 4.0);
        // Beyond the end of the range the distance grows into it: from the end the end is the foot.
        let beyond = wave.eval(4.0) + wave.derivative(4.0) * 0.5 + frame().z() * 0.1;
        let near = onto.project_near(beyond, 4.0).expect("the end");
        assert_eq!(near.0, 4.0);
        same_foot(&wave, near, onto.project(beyond));
        // A line and a circle are projected in closed form, whatever the start.
        let line = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 2.0), Vec3::Y));
        let circle = Curve::Circle(Circle::new(frame(), 2.0));
        for (curve, (t0, t1)) in [(&line, (-3.0, 3.0)), (&circle, (0.0, TAU))] {
            let onto = PreparedCurve::new(curve, t0, t1);
            for p in points() {
                assert_eq!(onto.project_near(p, 0.5), Some(onto.project(p)));
            }
        }
    }

    #[test]
    fn a_projection_continued_from_the_farther_of_two_arms_finds_the_nearer() {
        // A point between the arms of the hairpin, nearer the arm back: continued from a foot on the arm out, Newton
        // ends at the foot there, a local minimum, but the boxes of the arm back lie nearer, and their spans give the
        // nearest point, as the general projection does. Continued from a foot on the arm back, the same.
        let hairpin = hairpin();
        let onto = PreparedCurve::new(&hairpin, 0.0, 13.0);
        let point = frame().global(Vec3::new(3.0, 0.25, 0.0));
        let general = onto.project(point);
        assert!(
            frame().local(hairpin.eval(general.0)).y > 0.3,
            "the nearest point lies on the arm back: {general:?}"
        );
        let (local, ..) = newton_foot(&hairpin, point, 2.8, 0.0, 13.0).expect("Newton converges on the arm out");
        assert!(
            frame().local(hairpin.eval(local)).y < 0.1,
            "a local foot on the arm out: {local}"
        );
        same_foot(&hairpin, onto.project_near(point, 2.8).expect("a minimum"), general);
        let back = onto.project(frame().global(Vec3::new(3.1, 0.3, 0.0))).0;
        same_foot(&hairpin, onto.project_near(point, back).expect("a minimum"), general);
    }

    #[test]
    fn a_probe_walking_between_two_arms_finds_the_foot_of_the_general_projection_at_every_step() {
        // The walk of the probe of a contact: from a point on the arm out, steps that double along a line that
        // leaves it towards the arm back and beyond, each projected within a window that grows with the step,
        // continued from the foot of the step before; at every step the same foot as the general projection in that
        // window, also where the nearest point changes from one arm to the other.
        let hairpin = hairpin();
        let s = 2.5;
        let start = hairpin.eval(s);
        let direction = (frame().x() + frame().y() * 0.2).normalized().expect("not zero");
        let mut foot = s;
        let mut step = 1e-3;
        let mut arms = [false; 2];
        while step < 4.0 {
            let q = start + direction * step;
            let (lo, hi) = ((s - 4.0 * step).max(0.0), (s + 4.0 * step).min(13.0));
            let onto = PreparedCurve::new(&hairpin, lo, hi);
            let near = onto.project_near(q, foot).unwrap_or_else(|| onto.project(q));
            let general = onto.project(q);
            same_foot(&hairpin, near, general);
            arms[usize::from(frame().local(hairpin.eval(near.0)).y > 0.2)] = true;
            foot = near.0;
            step *= 2.0;
        }
        assert_eq!(arms, [true, true], "the walk passes from the arm out to the arm back");
    }

    #[test]
    fn a_projection_continued_across_a_curve_of_long_spans_finds_the_nearest_of_two_basins() {
        // An ellipse of four spans and points near the circle of radius 2 about its centre, which lie near the
        // ellipse on two sides: from a foot on the far side, Newton ends there, and the quarter beside it holds the
        // nearer basin.
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        let onto = PreparedCurve::new(&ellipse, 0.0, TAU);
        for k in 0..24 {
            let angle = TAU * f64::from(k) / 24.0;
            let point = frame().global(Vec3::new(2.0 * cos(angle), 2.0 * sin(angle), 0.0));
            for near in [angle - 1.0, angle, angle + 1.0, angle + PI] {
                if let Some(found) = onto.project_near(point, near.rem_euclid(TAU)) {
                    same_foot(&ellipse, found, onto.project(point));
                }
            }
        }
    }
}
