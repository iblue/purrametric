//! The enum of all curves in space; it forwards every method of [`CurveEval`] to its variant with one `match`.

use std::cmp::Ordering;
use std::fmt;
use std::sync::Arc;

use pm_numerics::{
    Box3, Comparison, KRONROD_EXACT_DEGREE, LINEAR_RESOLUTION, LowerBound, MODEL_EXTENT, MODEL_SPACING, Placement,
    Quadrature, Range, Roots, SolveError, Transform, UpperBound, Vec3, clamp_exact, classify, compare_exact,
    compare_with_tolerance, composed, cos_sin_derivative, larger_exact, largest_exact, same_parameter, sin,
    smaller_exact, sqrt,
};
use pm_trace::{Counter, Trace};

use crate::approximation::{CurveApproximation, FACTORIALS, taylor_segment};
use crate::bernstein::length_of;
use crate::circle::Circle;
use crate::curves_plane::PlaneHeight;
use crate::derivatives::{CurveDerivatives, MAX_DERIVATIVE_ORDER, NEXT_DERIVATIVE_ORDER};
use crate::domain::{CurveDomain, DomainLimit};
use crate::ellipse::Ellipse;
use crate::eval::CurveEval;
use crate::frame::Frame;
use crate::knots::MAX_NURBS_DEGREE;
use crate::line::Line;
use crate::normal_cone::NormalCone;
use crate::nurbs::{NurbsCurve, NurbsCurve2};
use crate::pcurve::PCurve;
use crate::plane::Plane;
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;
use crate::wave::Wave;

/// How often a range of a curve is halved at most to bring the tangents over a part of it into a cone
/// ([`Curve::parts_within_cone`]): 2²⁰ parts are far beyond a curve whose tangent turns by a few turns. The tangent of a
/// regular curve is continuous, so that the cones narrow under halving; one that needs more turns round within a
/// millionth of the range, as a spline does that is a cusp but for the linear resolution. Depends on nothing else.
const CONE_HALVINGS_MAX: usize = 20;

/// How often a part of a curve on a surface is halved at most while its extent along a direction is sought
/// ([`Curve::extent_along_tightly`]): a part of 2⁻¹⁶ of the range, over which a curve as long as the model space is wide
/// moves by less than a millimetre and near an extreme, where it moves by the square of the part, by less than any
/// tolerance. Reached only where the curve has no bound of its derivative that narrows. Depends on nothing else.
const EXTENT_HALVINGS_MAX: usize = 16;

/// A curve in space. Only the variants of the types that exist are present; a new type is a new variant.
///
/// Invariant: those of the variant. Cloning is cheap: procedural curves are shared behind an [`Arc`].
///
/// # Cost
/// 128 bytes (the largest analytic variant plus the tag).
#[derive(Clone, Debug)]
pub enum Curve {
    /// A line.
    Line(Line),
    /// A circle.
    Circle(Circle),
    /// An ellipse.
    Ellipse(Ellipse),
    /// A NURBS curve, shared.
    Nurbs(Arc<NurbsCurve>),
    /// A curve on a surface, given by a curve in its parameter plane, shared.
    Surface(Arc<SurfaceCurve>),
}

/// Equal values. Two handles of one shared definition are equal without a comparison of its data.
impl PartialEq for Curve {
    fn eq(&self, other: &Curve) -> bool {
        match (self, other) {
            (Curve::Line(a), Curve::Line(b)) => a == b,
            (Curve::Circle(a), Curve::Circle(b)) => a == b,
            (Curve::Ellipse(a), Curve::Ellipse(b)) => a == b,
            (Curve::Nurbs(a), Curve::Nurbs(b)) => Arc::ptr_eq(a, b) || a == b,
            (Curve::Surface(a), Curve::Surface(b)) => Arc::ptr_eq(a, b) || a == b,
            _ => false,
        }
    }
}

/// A surface that a curve lies on, with the curve in its parameter plane at the same parameter: surface(pcurve(t))
/// is the point of the curve at t, within the deviation of their construction. E.g. the surface of a curve on a
/// surface, a surface of an intersection curve, or the face of a lane of an edge with the curve of the lane.
///
/// # Cost
/// A reference and a curve in the parameter plane (72 bytes, cheap to clone).
#[derive(Clone, Debug)]
pub struct Carrier<'s> {
    /// The surface the curve lies on.
    pub surface: &'s Surface,
    /// The curve in the parameter plane of `surface`.
    pub pcurve: PCurve,
}

/// A curve that lies on two surfaces, with its curves in their parameter planes at its parameter: e.g. the
/// continuation of the curve of an edge beyond an end of its range ([`Continuation`]).
///
/// Invariant: surface(pcurves[k](t)) is the point of `curve` at t on the k-th of the two surfaces, within the deviation
/// of their construction, over the domain of `curve`. Established by its creator.
///
/// # Cost
/// Three curves (cheap to clone, shared where they hold data).
#[derive(Clone, Debug, PartialEq)]
pub struct CurveContinuation {
    /// The curve in space.
    pub curve: Curve,
    /// The curves in the parameter planes of the two surfaces.
    pub pcurves: [PCurve; 2],
}

impl CurveContinuation {
    /// The data of an intersection that this triple is: its NURBS curve in space and its two NURBS curves in the
    /// parameter planes; empty for any other curve.
    fn data(&self) -> Option<(&NurbsCurve, [&NurbsCurve2; 2])> {
        match (&self.curve, &self.pcurves[0], &self.pcurves[1]) {
            (Curve::Nurbs(c), PCurve::Nurbs2(a), PCurve::Nurbs2(b)) => Some((c, [a, b])),
            _ => None,
        }
    }

    /// True if `next` continues this curve beyond its end `end` (0 its start, 1 its end) as the same curve: `next` is
    /// this curve (a curve that goes on as it is, known whole to its creator), or both are the data of an intersection
    /// that meet on the same parameter line ([`crate::Nurbs::meets`], in space and in both parameter planes), with the
    /// curves in each parameter plane on each other at the joint and the same 2-jet in space. The one place that
    /// decides it: [`CurveContinuation::joined`] takes it as its precondition, and whoever merges two edges asks it.
    ///
    /// The same 2-jet means within the linear resolution in the place it makes over the joint: the positions within
    /// it, and the first and second derivatives so close that their difference moves a point over the shorter of the
    /// two knot intervals at the joint, h, by at most it (|Δd₁| · h and |Δd₂| · h² / 2). The curves in a parameter
    /// plane lie on each other at the joint within the parameter resolution there, per coordinate: a curve shifted by a
    /// period of its surface is not the same continuation, and this method moves neither curve. A caller that knows
    /// where the curves of an object lie on the surfaces lays `next` there by whole periods before it asks
    /// ([`CurveContinuation::laid_after`]).
    ///
    /// # Preconditions
    /// `end` < 2.
    ///
    /// # Cost
    /// O(1): the 2-jets of both curves and the points of the curves in the parameter planes at the joint.
    pub fn continues(&self, next: &CurveContinuation, end: usize) -> bool {
        assert!(end < 2, "a curve has the ends 0 and 1, got {end}");
        if next == self {
            return true;
        }
        let (first, second) = if end == 1 { (self, next) } else { (next, self) };
        let (Some((a, on_a)), Some((b, on_b))) = (first.data(), second.data()) else {
            return false;
        };
        if !(a.meets(b) && on_a[0].meets(on_b[0]) && on_a[1].meets(on_b[1])) {
            return false;
        }
        let (_, joint) = a.knots().range();
        let on_each_other = (0..2).all(|k| {
            let (p, q) = (on_a[k].derivatives_at(joint, 0)[0], on_b[k].derivatives_at(joint, 0)[0]);
            same_parameter(p.x, q.x) && same_parameter(p.y, q.y)
        });
        if !on_each_other {
            return false;
        }
        let width = |c: &NurbsCurve| {
            let (lo, hi) = c.span_at(joint);
            hi - lo
        };
        let h = smaller_exact(
            width(a),
            width(b),
            "the widths of the knot intervals at a joint, the shorter of which bounds the reach of the jets",
        );
        let (p, q) = (a.derivatives_at(joint, 2), b.derivatives_at(joint, 2));
        let within = |d: f64| match classify(d, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        within(p[0].dist(q[0])) && within((p[1] - q[1]).length() * h) && within((p[2] - q[2]).length() * h * h / 2.0)
    }

    /// This curve with `next`, a continuation of it beyond its end `end` (0 its start, 1 its end), as one curve with
    /// one curve on each surface ([`crate::Nurbs::joined`]): the geometry of an object that grows along both, e.g. an
    /// edge extended beyond its vertex. Itself where `next` is this curve, which goes on as it is.
    ///
    /// # Preconditions
    /// `end` < 2; `next` continues this curve at `end` ([`CurveContinuation::continues`]).
    ///
    /// # Errors
    /// As for [`crate::Nurbs::joined`].
    ///
    /// # Cost
    /// O(1) where `next` is this curve; otherwise the joins of the three curves.
    pub fn joined(&self, next: &CurveContinuation, end: usize) -> Result<CurveContinuation, crate::NurbsError> {
        assert!(end < 2, "a curve has the ends 0 and 1, got {end}");
        if next == self {
            return Ok(self.clone());
        }
        assert!(
            self.continues(next, end),
            "a curve joins a continuation of it: the same parameter line, the same curves in the parameter planes and \
             the same 2-jet at the joint"
        );
        let (first, second) = if end == 1 { (self, next) } else { (next, self) };
        let invariant = "only the data of an intersection continue another curve, checked by `continues`";
        let ((a, on_a), (b, on_b)) = (first.data().expect(invariant), second.data().expect(invariant));
        let on = |k: usize| on_a[k].joined(on_b[k]).map(|c| PCurve::Nurbs2(Arc::new(c)));
        Ok(CurveContinuation {
            curve: Curve::Nurbs(Arc::new(a.joined(b)?)),
            pcurves: [on(0)?, on(1)?],
        })
    }

    /// This curve joined with `next` where `next` continues it beyond its end `end` as the same curve
    /// ([`Self::continues`], [`Self::joined`]): how data grow by a piece of more data, the body of
    /// [`Continuation::extended`] for a curve whose continuation comes in pieces that join.
    ///
    /// # Preconditions
    /// `end` < 2.
    ///
    /// # Errors
    /// [`DomainLimit::Singular`] where `next` does not continue this curve as the same curve (another parameter line,
    /// another place in a parameter plane, another 2-jet), or where the joined data cannot be proven regular.
    ///
    /// # Cost
    /// As for [`Self::continues`] and [`Self::joined`].
    pub fn followed_by(&self, next: &CurveContinuation, end: usize) -> Result<CurveContinuation, DomainLimit> {
        if !self.continues(next, end) {
            return Err(DomainLimit::Singular);
        }
        self.joined(next, end).map_err(|_| DomainLimit::Singular)
    }

    /// This curve with its curves in the parameter planes moved by whole periods of `surfaces` (those of the two
    /// curves, in their order) so that at the joint, the end `end` of `before` (0 its start, 1 its end), they lie where
    /// those of `before` lie ([`crate::SurfaceEval::unrolled_pcurve`]): a curve laid where the curves it continues lie,
    /// which the alignment of a loop may have moved by periods since it was made, before [`Self::continues`] asks
    /// whether it continues them. Itself where no period is crossed, where `before` has no end there, and where a
    /// curve in a parameter plane of either is not defined at the joint (within the parameter resolution): such a
    /// curve continues nothing there.
    ///
    /// # Preconditions
    /// `end` < 2.
    ///
    /// # Cost
    /// The domain of the curve of `before`; four evaluations of curves in the parameter planes; a copy of a curve
    /// moved where a period is crossed.
    pub fn laid_after(&self, before: &CurveContinuation, end: usize, surfaces: [&Surface; 2]) -> CurveContinuation {
        assert!(end < 2, "a curve has the ends 0 and 1, got {end}");
        let joint = before
            .curve
            .domain(f64::NEG_INFINITY, f64::INFINITY)
            .range
            .map(|r| if end == 0 { r.lo() } else { r.hi() })
            .filter(|t| t.is_finite());
        let Some(joint) = joint else {
            return self.clone();
        };
        let holds = |c: &PCurve| {
            crate::PCurveEval::domain(c, f64::NEG_INFINITY, f64::INFINITY)
                .range
                .is_some_and(|r| r.holds(joint) == Placement::Within)
        };
        if !self.pcurves.iter().chain(&before.pcurves).all(holds) {
            return self.clone();
        }
        let lay = |k: usize| {
            let near = crate::PCurveEval::eval(&before.pcurves[k], joint);
            crate::SurfaceEval::unrolled_pcurve(surfaces[k], &self.pcurves[k], joint, near)
        };
        CurveContinuation {
            curve: self.curve.clone(),
            pcurves: [lay(0), lay(1)],
        }
    }
}

/// Continues a curve that lies on two surfaces beyond the end of its data, by the definition of the curve: the curve
/// of an edge between two faces, for an object built along it beyond its end (a blend surface, a face that grows along
/// the edge). The data of an intersection are continued by intersecting the two surfaces on, the contact curve of a
/// blend by the blend. The edge stays as it is; the object keeps what it asked for. A lower layer than the algorithms
/// names the question, they answer it.
///
/// Invariant: the same question gives the same answer, whoever asked what before: an answer depends only on the curve
/// the continuation was made for and the arguments. Established by the implementation.
pub trait Continuation: fmt::Debug + Send + Sync + std::panic::RefUnwindSafe + std::panic::UnwindSafe {
    /// The curve beyond its end `end` (0 its start, 1 its end) up to the parameter `target`, from the end of the data
    /// of the curve itself (`from` empty) or from the far end of an answer given before (`from`): a curve with its
    /// curves on the two surfaces over [end, target] (or [target, end]). It starts where what it continues ends,
    /// within the accuracy of the data of both; the data of an intersection start with the 2-jet of what they continue.
    ///
    /// # Preconditions
    /// `target` lies beyond that end by more than the parameter resolution; `from` is an answer of this continuation
    /// for the same `end`.
    ///
    /// # Errors
    /// The reason why the curve does not reach `target` ([`DomainLimit`]); never a shorter answer.
    fn beyond(
        &self,
        from: Option<&CurveContinuation>,
        end: usize,
        target: f64,
    ) -> Result<CurveContinuation, DomainLimit>;

    /// `own`, the curve the continuation was made for as the object along it has it now, extended across its end `end`
    /// (0 its start, 1 its end) up to the parameter `target`: one curve with one curve on each surface, over the range
    /// of the data of `own` and on to `target`, the curves on the surfaces laid where those of `own` lie. The geometry
    /// of an object that grows along the curve beyond that end. How the data grow follows from the definition: the
    /// data of an intersection are joined with the piece beyond them ([`CurveContinuation::joined`]); a contact curve
    /// is computed over the whole range, the same curve within the accuracy of its data.
    ///
    /// # Preconditions
    /// `end` < 2; `own` holds the curve this continuation was made for, with its curves on the two surfaces in the
    /// order of the continuation, and its data end at `end` before `target` by more than the parameter resolution.
    ///
    /// # Errors
    /// The reason why the curve does not reach `target` ([`DomainLimit`]), never a shorter one;
    /// [`DomainLimit::Singular`] where what lies beyond does not go on as the same curve.
    fn extended(&self, own: &CurveContinuation, end: usize, target: f64) -> Result<CurveContinuation, DomainLimit>;
}

/// Forwards a method to the variant.
macro_rules! each {
    ($self:expr, $c:ident => $body:expr) => {
        match $self {
            Curve::Line($c) => $body,
            Curve::Circle($c) => $body,
            Curve::Ellipse($c) => $body,
            Curve::Nurbs($c) => $body,
            Curve::Surface($c) => $body,
        }
    };
}

/// The highest order of the derivatives the enclosure of [`Curve::separations`] reads: the fourth, whose bounds
/// ([`CurveEval::derivative_bounds_to_fourth`]) bound the remainder of its Taylor polynomial. Over a range across which
/// a derivative of this order or below jumps, the bounds of that order are unbounded or loose, and the enclosure falls
/// to the lower orders. Follows from the bounds the curves give.
pub const SEPARATION_ORDER: usize = 4;

/// Separation at corresponding parameters established by [`Curve::separations`] or [`SurfaceCurve::analytic_separation`].
/// The two points are evaluated at its middle. The bound, where available, covers the entire interval.
#[derive(Clone, Copy, Debug)]
pub struct CurveSeparation {
    /// The interval covered by the bound, in the parameter of both Curves.
    pub range: Range,
    /// The two points in the order of the Curves.
    pub points: [Vec3; 2],
    /// The upper bound on the distance, or none without a finite enclosure.
    pub upper: Option<UpperBound>,
}

impl CurveEval for Curve {
    fn eval(&self, t: f64) -> Vec3 {
        Trace::count(Counter::CurveEvaluations, 1);
        each!(self, c => c.eval(t))
    }

    fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        Trace::count(Counter::CurveEvaluations, 1);
        each!(self, c => c.derivatives(t, order))
    }

    fn period(&self) -> Option<f64> {
        each!(self, c => c.period())
    }

    fn repeat(&self) -> Option<f64> {
        each!(self, c => c.repeat())
    }

    fn tangent_cone(&self, t0: f64, t1: f64) -> NormalCone {
        each!(self, c => c.tangent_cone(t0, t1))
    }

    fn hull_tangent_cone(&self, t0: f64, t1: f64) -> NormalCone {
        each!(self, c => c.hull_tangent_cone(t0, t1))
    }

    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<f64> {
        each!(self, c => c.derivative_bound(t0, t1))
    }

    fn derivative_bounds_to_fourth(&self, t0: f64, t1: f64) -> Option<[UpperBound; 4]> {
        each!(self, c => c.derivative_bounds_to_fourth(t0, t1))
    }

    fn derivative_box(&self, t0: f64, t1: f64) -> Box3 {
        each!(self, c => c.derivative_box(t0, t1))
    }

    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        each!(self, c => c.domain(t0, t1))
    }

    fn bounding_box(&self, t0: f64, t1: f64) -> Box3 {
        each!(self, c => c.bounding_box(t0, t1))
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        each!(self, c => c.spans(t0, t1))
    }

    fn span_at(&self, t: f64) -> (f64, f64) {
        each!(self, c => c.span_at(t))
    }

    fn span_boxes(&self, t0: f64, t1: f64) -> (Vec<f64>, Vec<Box3>) {
        each!(self, c => c.span_boxes(t0, t1))
    }

    fn tight_box(&self, t0: f64, t1: f64) -> Box3 {
        each!(self, c => c.tight_box(t0, t1))
    }

    fn part_box(&self, t0: f64, t1: f64) -> Box3 {
        each!(self, c => c.part_box(t0, t1))
    }

    fn extent_along(&self, t0: f64, t1: f64, d: Vec3) -> (f64, f64) {
        each!(self, c => c.extent_along(t0, t1, d))
    }

    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        each!(self, c => c.length(t0, t1))
    }

    fn speed_spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        each!(self, c => c.speed_spans(t0, t1))
    }

    fn parameter_is_length(&self) -> bool {
        each!(self, c => c.parameter_is_length())
    }

    fn similar(&self, t: &Transform) -> Option<Curve> {
        each!(self, c => c.similar(t))
    }

    fn held_range(&self) -> Option<Range> {
        match self {
            Curve::Line(c) => c.held_range(),
            Curve::Circle(c) => c.held_range(),
            Curve::Ellipse(c) => c.held_range(),
            Curve::Nurbs(c) => CurveEval::held_range(c.as_ref()),
            Curve::Surface(c) => c.held_range(),
        }
    }

    fn evaluated_at(&self, t: f64) -> bool {
        each!(self, c => c.evaluated_at(t))
    }
}

/// Whether a curve lies in a plane, see [`Curve::plane`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CurvePlane {
    /// Straight: it lies in every plane through its line.
    Straight,
    /// In this plane, and in no other.
    In(Plane),
    /// In no plane known to hold it: a curve in space, also a NURBS curve whose distance from the plane of its control
    /// points lies at the tolerance, where that is not decided ([`crate::PlaneHeight::AtTolerance`]), and a curve on a
    /// surface other than a plane, which is not examined.
    Spatial,
}

/// The arc lengths of a curve over a range and over each of its spans there ([`Curve::span_lengths`]).
///
/// Invariant: the spans lie in a row from the start of the range to its end, each with the length of the curve over it.
/// Established by [`Curve::span_lengths`].
///
/// # Cost
/// 24 bytes per span and 48 bytes.
#[derive(Clone, Debug)]
pub struct SpanLengths {
    /// The ends of the range.
    range: [f64; 2],
    /// The arc length over the range.
    total: f64,
    /// The ends of every span and its arc length.
    spans: Vec<([f64; 2], f64)>,
}

impl SpanLengths {
    /// The arc length over the whole range.
    pub fn total(&self) -> f64 {
        self.total
    }
}

impl Curve {
    /// The whole range the curve is given over, with the reason why it ends at each end: that of its
    /// [`CurveEval::domain`] without a request, for a curve on a surface that of its curve in the parameter plane,
    /// whose data end where nobody asked for more also where the surface goes on. An end at
    /// [`DomainLimit::EndOfData`] is one a [`Continuation`] of the curve can go past; a NURBS curve that is not
    /// bounded at an end ([`NurbsCurve::bounded`]) has none there and runs on by its extension.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // A line goes on forever: no end, no reason.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// assert_eq!((line.given().start, line.given().end), (None, None));
    /// ```
    pub fn given(&self) -> CurveDomain {
        match self {
            Curve::Surface(on) => crate::PCurveEval::domain(on.pcurve(), f64::NEG_INFINITY, f64::INFINITY),
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) => {
                self.domain(f64::NEG_INFINITY, f64::INFINITY)
            }
        }
    }

    /// The plane the curve lies in: a line is straight; a circle and an ellipse lie in the plane of their frame; a
    /// NURBS curve is straight where its control points span no plane within `tol` (its points are their weighted
    /// means), and otherwise lies in the plane through them ([`Plane::through_points`]) where every point of it over
    /// its knots lies within `tol` of that plane ([`Curve::height_against`]), else in space; a curve on a plane lies in
    /// it.
    ///
    /// # Preconditions
    /// `tol` > 0, a length.
    ///
    /// # Cost
    /// O(1); for a NURBS curve O(control points) and the bound of [`Curve::height_against`].
    pub fn plane(&self, tol: f64) -> CurvePlane {
        match self {
            Curve::Line(_) => CurvePlane::Straight,
            Curve::Circle(c) => CurvePlane::In(Plane::new(*c.frame())),
            Curve::Ellipse(e) => CurvePlane::In(Plane::new(*e.frame())),
            Curve::Nurbs(n) => match Plane::through_points(n.points(), tol) {
                None => CurvePlane::Straight,
                Some(plane) => match self.height_against(&plane, n.knots().range(), tol) {
                    PlaneHeight::In(_) => CurvePlane::In(plane),
                    // Undecided at the tolerance, or off the plane: no plane is known to hold the curve.
                    PlaneHeight::AtTolerance | PlaneHeight::Off => CurvePlane::Spatial,
                },
            },
            Curve::Surface(c) => match c.surface() {
                Surface::Plane(plane) => CurvePlane::In(*plane),
                _ => CurvePlane::Spatial,
            },
        }
    }

    /// The parts of [t0, t1], ascending, that halving it gives until the tangents over each lie in a cone of at most
    /// `half_angle` ([`CurveEval::tangent_cone`]), with that cone: for a frame that is carried along the curve and has
    /// to know about which directions its tangents lie.
    ///
    /// # Returns
    /// The parts; none where the tangent turns round within a millionth of the range ([`CONE_HALVINGS_MAX`]): a cusp but
    /// for the linear resolution, or a straight line there and back.
    ///
    /// # Preconditions
    /// t0 < t1, both finite and in the domain; `half_angle` > 0.
    ///
    /// # Cost
    /// A tangent cone per part tried, about twice as many as there are parts.
    pub(crate) fn parts_within_cone(&self, t0: f64, t1: f64, half_angle: f64) -> Option<Vec<(Range, NormalCone)>> {
        let mut parts = Vec::new();
        let mut pending = vec![(t0, t1, 0)];
        while let Some((lo, hi, halvings)) = pending.pop() {
            let cone = self.tangent_cone(lo, hi);
            if cone.is_within(half_angle) {
                parts.push((Range::new(lo, hi), cone));
            } else if halvings == CONE_HALVINGS_MAX {
                return None;
            } else {
                let middle = lo + (hi - lo) / 2.0;
                pending.push((middle, hi, halvings + 1));
                pending.push((lo, middle, halvings + 1));
            }
        }
        Some(parts)
    }

    /// The smallest and the largest value of d · C(t) over [t0, t1], each a value the curve reaches and at most `tol`
    /// short of the true one, where [`CurveEval::extent_along`] only holds the curve from outside.
    ///
    /// | Curve | How |
    /// |---|---|
    /// | line, circle, ellipse | the closed form of [`CurveEval::extent_along`], exact |
    /// | NURBS | branch and bound over the hulls of its pieces ([`crate::Nurbs::extent_along_tightly`]) |
    /// | curve on a surface | branch and bound over its spans: a part over which d · C′ keeps its sign reaches its extremes at its ends; any other is bounded by its box and by its ends and the largest slope, and halved while that bound lies beyond the value reached by more than `tol` |
    ///
    /// A part of a curve on a surface that was halved [`EXTENT_HALVINGS_MAX`] times counts by its ends.
    ///
    /// # Parameters
    /// - `t0`, `t1`: the range.
    /// - `d`: the direction; its length scales the result.
    /// - `tol`: how far short of the true value a result may fall, in the unit of d · C.
    ///
    /// # Returns
    /// (smallest, largest).
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite and in the domain; `tol` > 0.
    ///
    /// # Cost
    /// O(1) for a line and a conic; that of [`crate::Nurbs::extent_along_tightly`] for a NURBS curve; for a curve on a
    /// surface a box of its derivative, one of its points and an evaluation per part, about log₂(width of a span /
    /// √`tol`) parts per extreme.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    ///
    /// // A half of the unit circle about x, above z = 0: between 0 and 1 high.
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"), 1.0));
    /// let (lo, hi) = circle.extent_along_tightly(0.0, std::f64::consts::PI, Vec3::Z, LINEAR_RESOLUTION);
    /// assert!(lo.abs() < 1e-15 && (hi - 1.0).abs() < 1e-15);
    /// ```
    pub fn extent_along_tightly(&self, t0: f64, t1: f64, d: Vec3, tol: f64) -> (f64, f64) {
        assert!(
            t0.is_finite() && t1.is_finite(),
            "the extent of a part of a curve is taken over a finite range, got [{t0}, {t1}]"
        );
        match self {
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) => self.extent_along(t0, t1, d),
            Curve::Nurbs(nurbs) => nurbs
                .extent_along_tightly(t0, t1, d, tol)
                .expect("a NURBS curve over a finite range is bounded"),
            Curve::Surface(on) => (
                -on.largest_along((t0, t1), d * -1.0, tol),
                on.largest_along((t0, t1), d, tol),
            ),
        }
    }

    /// The unit direction the tangent of the curve turns about over [t0, t1], from which a frame carried along it
    /// takes its binormal: the normal of the plane the curve lies in ([`Curve::plane`] within `tol`), for a straight
    /// curve, which lies in every plane through its line, a perpendicular of its chord ([`Vec3::any_perpendicular`]),
    /// and the axis of a helix ([`SurfaceCurve::winding`]); none for a curve in space without one.
    ///
    /// # Preconditions
    /// t0 < t1, both in the domain; the curve has a length over the range; `tol` > 0, a length.
    ///
    /// # Cost
    /// That of [`Curve::plane`].
    pub fn turning_axis(&self, t0: f64, t1: f64, tol: f64) -> Option<Vec3> {
        match self.plane(tol) {
            CurvePlane::Straight => {
                let along = (self.eval(t1) - self.eval(t0))
                    .normalized()
                    .expect("a curve whose turning axis is asked has a length over its range");
                Some(along.any_perpendicular())
            }
            CurvePlane::In(plane) => Some(plane.frame().z()),
            CurvePlane::Spatial => match self {
                Curve::Surface(curve) => curve.winding().map(|winding| winding.axis),
                Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) => None,
            },
        }
    }
}

/// A short description for developers (logs, traces, debuggers), e.g. `circle r=5`. Never shown to the user of the
/// application.
impl SurfaceCurve {
    /// The largest value of d · C(t) over [t0, t1] that the parts examined reach, at most `tol` short of the true one
    /// ([`Curve::extent_along_tightly`]).
    fn largest_along(&self, (t0, t1): (f64, f64), d: Vec3, tol: f64) -> f64 {
        let value = |t: f64| self.eval(t).dot(d);
        let spans = self.spans(t0, t1);
        let mut reached = largest_exact(
            spans.iter().map(|&t| value(t)),
            f64::NEG_INFINITY,
            "values of the curve at the ends of its spans, the largest of which it reaches",
        );
        let mut open: Vec<(f64, f64, usize)> = spans.windows(2).map(|w| (w[0], w[1], 0)).collect();
        while let Some((a, b, depth)) = open.pop() {
            let (falling, rising) = self.derivative_box(a, b).extent_along(d);
            let slope = smaller_exact(
                larger_exact(
                    rising,
                    0.0,
                    "a slope that never rises leaves the start the largest value",
                ),
                larger_exact(
                    -falling,
                    0.0,
                    "a slope that never falls leaves the end the largest value",
                ),
                "bounds from the two ends of a part, of which either holds",
            );
            // From the end the slope leads away from least, the curve gains no more than that slope over the part.
            let ends = larger_exact(value(a), value(b), "values at the ends of a part, both reached");
            let by_slope = ends + slope * (b - a);
            let by_box = self.part_box(a, b).extent_along(d).1;
            let bound = smaller_exact(
                by_slope,
                by_box,
                "two bounds of one part, of which the smaller holds as well",
            );
            match compare_with_tolerance(bound, reached, tol) {
                Comparison::Less | Comparison::Within => continue,
                Comparison::Greater => {}
            }
            if depth == EXTENT_HALVINGS_MAX || same_parameter(a, b) {
                continue;
            }
            let middle = a + (b - a) / 2.0;
            reached = larger_exact(
                reached,
                value(middle),
                "values the curve reaches, of which the larger counts",
            );
            open.push((a, middle, depth + 1));
            open.push((middle, b, depth + 1));
        }
        reached
    }
}

impl Curve {
    /// The same curve run the other way: its point at t is the point of this curve at −t, so that it runs over
    /// [−t1, −t0] from the end of [t0, t1] to its start, with the opposite tangent. Every kind stays the same kind: a
    /// line with the opposite direction, a circle and an ellipse with the opposite normal of their frames, a NURBS
    /// curve with its knots mirrored, a curve on a surface with its curve in the parameter plane reversed
    /// ([`PCurve::reversed`]).
    ///
    /// # Cost
    /// O(1) for an analytic curve; a NURBS curve and a curve on a surface are copied.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, CurveEval, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// assert!(circle.reversed().eval(-1.0).coincides(circle.eval(1.0), 1e-12));
    /// ```
    pub fn reversed(&self) -> Curve {
        match self {
            Curve::Line(line) => Curve::Line(Line::new(line.origin(), -line.direction())),
            Curve::Circle(circle) => Curve::Circle(Circle::new(flipped(circle.frame()), circle.radius())),
            Curve::Ellipse(ellipse) => {
                Curve::Ellipse(Ellipse::new(flipped(ellipse.frame()), ellipse.major(), ellipse.minor()))
            }
            Curve::Nurbs(nurbs) => Curve::Nurbs(Arc::new(nurbs.reversed())),
            Curve::Surface(on) => Curve::Surface(Arc::new(SurfaceCurve::new(
                on.surface().clone(),
                on.pcurve().reversed(),
            ))),
        }
    }

    /// True if the curve continues past the parameter length `length` by repeating its shape, moved by a constant
    /// vector: its repeat is `length` within the parameter resolution ([`CurveEval::repeat`]), as that of a closed
    /// curve over one period. So a curve that repeats over the range of an edge runs on across either end of the range
    /// without a seam. False for a curve that does not repeat, e.g. a NURBS curve that closes only over its knots.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, Line};
    /// use pm_numerics::Vec3;
    ///
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// assert!(circle.repeats_over(std::f64::consts::TAU) && !circle.repeats_over(5.0) && !line.repeats_over(5.0));
    /// ```
    pub fn repeats_over(&self, length: f64) -> bool {
        self.repeat().is_some_and(|r| same_parameter(r, length))
    }

    /// The range about [t0, t1] beyond which the curve is not evaluated, for a curve known to be evaluated over it, as
    /// that of an edge is: [t0, t1] and what the held range ([`CurveEval::held_range`]) reaches beyond it. A held
    /// range alone may stop short of the end of an edge: that of a curve on a surface is proven over boxes, which are
    /// wider than a curve that runs along the end of the data of its surface.
    ///
    /// # Parameters
    /// - `t0`: the start of the range known to be evaluated.
    /// - `t1`: its end.
    ///
    /// # Returns
    /// A range that holds t0 and t1; [t0, t1] itself where the curve has no held range or one apart from it.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; the curve is evaluated over [t0, t1].
    ///
    /// # Cost
    /// That of [`CurveEval::held_range`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // A line goes on without end.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// assert_eq!(line.held_about(0.0, 1.0).ends(), (f64::NEG_INFINITY, f64::INFINITY));
    /// ```
    pub fn held_about(&self, t0: f64, t1: f64) -> Range {
        let known = Range::new(t0, t1);
        match self.held_range() {
            Some(held) if held.meet_exact(known).is_some() => held.union(known),
            _ => known,
        }
    }

    /// The domain of the curve ([`CurveEval::domain`]) over its whole parameter line, for a curve known to be defined
    /// over [t0, t1], as that of an edge is: that domain and [t0, t1], with the reason on each side. The domain alone
    /// may stop short of the end of an edge by the resolution of its search, or beside one that wanders along the end
    /// of the data of its surface.
    ///
    /// # Parameters
    /// - `t0`: the start of the range known to be defined.
    /// - `t1`: its end.
    ///
    /// # Returns
    /// A domain whose range holds t0 and t1, never empty; where the domain of the curve lies apart from them, [t0, t1]
    /// with the reasons it gives.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; the curve is defined over [t0, t1].
    ///
    /// # Cost
    /// That of [`CurveEval::domain`] over the whole parameter line, which a curve on a surface keeps.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, CurveDomain, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // A line goes on without end.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// assert_eq!(line.domain_about(0.0, 1.0), CurveDomain::unlimited(f64::NEG_INFINITY, f64::INFINITY));
    /// ```
    pub fn domain_about(&self, t0: f64, t1: f64) -> CurveDomain {
        let known = Range::new(t0, t1);
        let domain = self.domain(f64::NEG_INFINITY, f64::INFINITY);
        match domain.range {
            Some(range) if range.meet_exact(known).is_some() => CurveDomain {
                range: Some(range.union(known)),
                ..domain
            },
            _ => CurveDomain {
                range: Some(known),
                start: domain.start.or(domain.end),
                end: domain.end.or(domain.start),
            },
        }
    }

    /// `t`, or the end of the curve it lies beyond by at most `slack` ([`CurveDomain::end_within`]). For a curve asked
    /// through a map from another parameter: that parameter is known to its own resolution, which the map may stretch
    /// past the resolution of the parameter of the curve, beyond which a curve whose data end is not evaluated.
    ///
    /// # Parameters
    /// - `t`: the parameter as the map gives it.
    /// - `slack`: the resolution of the parameter mapped, taken through the map, at least 0.
    ///
    /// # Cost
    /// That of [`CurveEval::domain`] over the whole parameter line, which a curve on a surface keeps.
    pub(crate) fn end_within(&self, t: f64, slack: f64) -> f64 {
        self.domain(f64::NEG_INFINITY, f64::INFINITY).end_within(t, slack)
    }

    /// The range of the curve that a search for its nearest point covers where the search has no start value, as a
    /// surface made from the curve searches it ([`SurfaceEval::defined_region`] of an extrusion or a sweep): one period
    /// [start, start + P] of a periodic curve (e.g. from the place of the profile on the spine of a sweep, which a
    /// twist does not close); otherwise its domain within [`MODEL_EXTENT`] to both sides of the origin of its
    /// parameter, which holds the whole curve the model can reach where the curve is unbounded (a line, a spline
    /// continued beyond its knots), and `start` is not used.
    ///
    /// # Cost
    /// One call of `domain`.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, Line};
    /// use pm_numerics::{MODEL_EXTENT, Vec3};
    ///
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// assert_eq!(circle.defined_range(1.0), (1.0, 1.0 + std::f64::consts::TAU));
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// assert_eq!(line.defined_range(1.0), (-MODEL_EXTENT, MODEL_EXTENT));
    /// ```
    pub fn defined_range(&self, start: f64) -> (f64, f64) {
        match self.period() {
            Some(period) => (start, start + period),
            None => self
                .domain(-MODEL_EXTENT, MODEL_EXTENT)
                .range
                .map_or((-MODEL_EXTENT, MODEL_EXTENT), |d| (d.lo(), d.hi())),
        }
    }

    /// True for the analytic types, line, circle and ellipse: closed forms that go on beyond any range as the same
    /// curve, as [`Surface::is_analytic`] for surfaces. False for a NURBS, which beyond its knots goes on only as its
    /// extension or not at all, and for a curve on a surface, which goes on as its curve in the parameter plane does.
    ///
    /// # Returns
    /// Whether the curve is a line, a circle or an ellipse.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Curve, Line, NurbsCurve};
    /// use pm_numerics::Vec3;
    ///
    /// assert!(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)).is_analytic());
    /// let straight = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X]).expect("a segment");
    /// assert!(!Curve::Nurbs(Arc::new(straight)).is_analytic(), "a NURBS, even a straight one");
    /// ```
    pub fn is_analytic(&self) -> bool {
        match self {
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) => true,
            Curve::Nurbs(_) | Curve::Surface(_) => false,
        }
    }

    /// The identifier of the variant as in the source (e.g. `"Nurbs"`): the kind of the curve for the trace
    /// and the tools of developers, without its data.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn variant_name(&self) -> &'static str {
        match self {
            Curve::Line(_) => "Line",
            Curve::Circle(_) => "Circle",
            Curve::Ellipse(_) => "Ellipse",
            Curve::Nurbs(_) => "Nurbs",
            Curve::Surface(_) => "Surface",
        }
    }

    /// The parameters in [t0, t1] (closed) at which a derivative of the curve may jump, ascending, each with the order
    /// of the lowest such derivative: none for a line, a circle and an ellipse, which are smooth; the joins of a NURBS
    /// curve ([`crate::NurbsCurve::joints`]); those of a curve on a surface from its curve in the parameter plane and
    /// the joint lines of its surface it meets ([`SurfaceCurve::joints`]). For the singular lines of the surfaces built
    /// from curves ([`crate::SurfaceEval::singularities`]) and the pieces over which a bound of derivatives holds.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// That of the spans or the knots over the range, one allocation.
    pub fn joints(&self, t0: f64, t1: f64) -> Vec<(f64, usize)> {
        match self {
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) => Vec::new(),
            Curve::Nurbs(c) => c.joints(t0, t1),
            Curve::Surface(c) => c.joints(t0, t1),
        }
    }

    /// The joints of the parametrization of the curve in [t0, t1] (closed), ascending, each with the order of the
    /// lowest derivative that may jump: those of [`Curve::joints`] but on a curve on a surface, which has those of its
    /// curve in the parameter plane ([`PCurve::joints`]) without the joint lines of its surface it crosses. Across such
    /// a line the bounds of its derivatives over a range fall to the orders that stay continuous there
    /// ([`CurveEval::derivative_bounds_to_fourth`] from those of the surface), and where it crosses one is known only as
    /// near as its spans locate it; a parameter of the curve at the joints of its own pieces is exact.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// That of the knots over the range, one allocation.
    pub fn parameter_joints(&self, t0: f64, t1: f64) -> Vec<(f64, usize)> {
        match self {
            Curve::Surface(c) => c.pcurve().joints(t0, t1),
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) => self.joints(t0, t1),
        }
    }

    /// The parameter at which the representative period of a closed curve begins, where its seam lies: the first knot
    /// of a periodic NURBS curve, 0 for every other curve (the angle of a conic, the parameter of a curve on a surface
    /// from the start of its curve in the parameter plane). For the seams of the surfaces built from closed curves
    /// ([`crate::SurfaceEval::singularities`]).
    ///
    /// # Cost
    /// O(1).
    pub fn period_start(&self) -> f64 {
        match self {
            Curve::Nurbs(c) => c.knots().range().0,
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Surface(_) => 0.0,
        }
    }

    /// The curve moved along `direction` onto `plane`: every point p goes to p + s · direction with the s that puts it
    /// on the plane, s = (q − p) · m / (direction · m) for a point q and the normal m of the plane. The map is affine
    /// (an oblique projection), so the image is exact and of the same kind: a line a line, a circle or an ellipse an
    /// ellipse, a NURBS curve the NURBS curve of the moved control points with the same knots and weights. Its
    /// parameter is that of this curve up to an affine map t′ = scale · t + shift with scale > 0: the point of this
    /// curve at t goes to the point of the image at t′.
    ///
    /// # Parameters
    /// - `direction`: the unit direction along which every point moves.
    /// - `plane`: the plane the points move onto.
    ///
    /// # Returns
    /// The image and (scale, shift): scale the length of the image of the unit direction of a line and 1 for every
    /// other curve, shift the angle of the major axis of the image of a conic (whose parameter counts from it), 0 for
    /// every other curve. None for a curve on a surface, whose image has no exact form; for a conic whose plane holds
    /// `direction` (the images of its axes parallel), whose image is a segment run over back and forth and no conic;
    /// and for a NURBS curve whose image is not provably regular ([`crate::NurbsError::Singular`]): the map takes its
    /// tangent to zero or almost to zero where the tangent lies along `direction`, and the image folds there, as the
    /// image of a planar curve whose plane contains `direction` does.
    ///
    /// # Preconditions
    /// `direction` is a unit vector that leaves the plane (direction · m ≠ 0) and is not parallel to a line.
    ///
    /// # Cost
    /// O(1) for a line and a conic, O(control points) and one allocation for a NURBS curve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, CurveEval, Frame, Plane};
    /// use pm_numerics::Vec3;
    ///
    /// // A circle of radius 1 in the plane z = 0, moved along z onto the plane through the origin tilted by 45°
    /// // about y: an ellipse with the semi-axes √2 and 1.
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 1.0));
    /// let tilted = Plane::new(Frame::new(Vec3::ZERO, Vec3::new(1.0, 0.0, 1.0), Vec3::Y).expect("a frame"));
    /// let (image, scale, shift) = circle.projected_along(Vec3::Z, &tilted).expect("a conic has an image");
    /// let Curve::Ellipse(ellipse) = &image else { panic!("an ellipse") };
    /// assert!((ellipse.major() - 2f64.sqrt()).abs() < 1e-12 && (ellipse.minor() - 1.0).abs() < 1e-12);
    /// let t = 0.7;
    /// let p = circle.eval(t);
    /// assert!(image.eval(scale * t + shift).dist(Vec3::new(p.x, p.y, -p.x)) < 1e-12);
    /// ```
    pub fn projected_along(&self, direction: Vec3, plane: &Plane) -> Option<(Curve, f64, f64)> {
        let m = plane.frame().z();
        let across = direction.dot(m);
        assert!(
            compare_exact(
                across,
                0.0,
                "the precondition that the direction leaves the plane, as given"
            ) != Ordering::Equal,
            "a curve is moved onto a plane along a direction that leaves it, got {direction:?} for the normal {m:?}"
        );
        let point = |p: Vec3| p + direction * plane.distance_along(p, direction);
        let vector = |v: Vec3| v - direction * (v.dot(m) / across);
        // The image of the conic about the centre `frame.origin()` with the semi-axes a along x and b along y: the
        // ellipse of the images of the two, which are conjugate semi-diameters where they are not parallel.
        let conic = |frame: &Frame, a: f64, b: f64| {
            let (p, r) = (vector(frame.x() * a), vector(frame.y() * b));
            p.cross(r).normalized()?;
            let (image, shift) = Ellipse::from_conjugate_diameters(point(frame.origin()), p, r);
            Some((Curve::Ellipse(image), 1.0, shift))
        };
        match self {
            Curve::Line(line) => {
                let along = vector(line.direction());
                let scale = along.length();
                let unit = along
                    .normalized()
                    .expect("the direction is not parallel to the line, by the precondition");
                Some((Curve::Line(Line::new(point(line.origin()), unit)), scale, 0.0))
            }
            Curve::Circle(circle) => conic(circle.frame(), circle.radius(), circle.radius()),
            Curve::Ellipse(ellipse) => conic(ellipse.frame(), ellipse.major(), ellipse.minor()),
            Curve::Nurbs(nurbs) => Some((Curve::Nurbs(Arc::new(nurbs.projected(point, vector)?)), 1.0, 0.0)),
            Curve::Surface(_) => None,
        }
    }

    /// Whether the bounds of the higher derivatives of the curve ([`CurveEval::derivative_bounds_to_fourth`]), and with
    /// them the deviations of its Taylor pieces ([`Curve::approximate`]), follow from its own data: true for a line, a
    /// circle and an ellipse (closed forms) and for a NURBS curve (its control points); false for a curve on a surface,
    /// whose bounds come from those of its surface by the chain rule and are as loose as those. For a caller whose cost
    /// grows with the looseness of the bounds, to keep a curve whose bounds are borrowed on a way that does not need
    /// them.
    ///
    /// Not the way the searches take ([`Curve::has_taylor_pieces`]): that a curve takes Taylor pieces does not make its
    /// bounds its own (a curve on a torus or on a blend), and a curve with its own bounds takes Taylor pieces always.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::Vec3;
    ///
    /// assert!(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)).has_own_derivative_bounds());
    /// ```
    pub fn has_own_derivative_bounds(&self) -> bool {
        match self {
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) => true,
            Curve::Surface(_) => false,
        }
    }

    /// The surface the curve lies on by its construction, with its curve in the parameter plane ([`Carrier`]): the
    /// surface of a curve on a surface; none for a line, a conic or a NURBS curve, which have no surface. The branch of
    /// an intersection is a NURBS curve: its curves in the parameter planes are data of the result and of the lanes of
    /// its edge, not of the curve.
    ///
    /// # Cost
    /// O(1), no allocation: a reference count per carrier.
    pub fn carriers(&self) -> impl Iterator<Item = Carrier<'_>> {
        let (first, second) = match self {
            Curve::Surface(c) => (
                Some(Carrier {
                    surface: c.surface(),
                    pcurve: c.pcurve().clone(),
                }),
                None,
            ),
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) => (None, None),
        };
        first.into_iter().chain(second)
    }

    /// A polynomial piece of the curve over [t0, t1] with the same parametrization and a certified bound of its
    /// deviation: the cubic Taylor piece about the middle with the remainder from the bounds of the fourth derivative
    /// ([`CurveEval::derivative_bounds_to_fourth`]), the quadratic one where a third derivative may jump within the
    /// range; exact (deviation 0) for a line. For the intersection of a curve with a surface by subdivision, which
    /// clips such pieces against the patches of the surface ([`crate::Surface::approximate`]). Empty where t0 < t1
    /// fails or an end is not finite, for a curve the searches do not take by Taylor pieces
    /// ([`Curve::has_taylor_pieces`]), and where the type has no bounds of its higher derivatives (a curve on a surface
    /// whose curve in the parameter plane or whose surface has none over the range).
    ///
    /// # Cost
    /// One evaluation of the derivatives up to the third order and the bounds of the higher derivatives; no
    /// allocation.
    pub fn approximate(&self, t0: f64, t1: f64) -> Option<CurveApproximation> {
        let ascending = t0.is_finite()
            && t1.is_finite()
            && compare_exact(t0, t1, "the ends of a range as given: only a width is a range") == Ordering::Less;
        if !ascending || !self.has_taylor_pieces(t0, t1) {
            return None;
        }
        taylor_segment(self, t0, t1)
    }

    /// Enclose the separation at corresponding parameters over `range`. At displacement s
    /// from the middle m the Taylor polynomial of the difference D contributes at most
    /// Σ |D⁽ʲ⁾(m)| |s|ʲ/j! up to j = k − 1. The sum of both bounds of the k-th derivatives
    /// times |s|ᵏ/k! bounds the remainder. Take the smallest enclosure over all finite orders.
    /// The first order uses just the speeds and the two points. Without a finite derivative
    /// bound the diameter of a box enclosing both Curves bounds their separation.
    ///
    /// Share the derivative bounds over equal parts. Estimate the number of parts from the
    /// Taylor remainder alone at `target`, using orders that measure a derivative of the
    /// difference. A speed bound alone gives no information about cancellation of the
    /// two velocities across a knot. With no such order or insufficient budget, return
    /// the enclosure over the whole range for local refinement. Every enclosure includes all
    /// terms on its actual interval regardless of the estimate. A budget of one requests
    /// the bound over the whole range, including at a single point.
    ///
    /// # Parameters
    /// - `other` is the second Curve in the common parameter.
    /// - `range` selects the parameter interval.
    /// - `target` sets the desired accuracy for choosing the subdivision.
    /// - `budget` limits the number of intervals returned.
    ///
    /// # Returns
    /// An iterator of intervals with point pairs and, where finite, upper bounds on separation.
    ///
    /// # Preconditions
    /// The interval is finite and within both domains. The target is finite and nonnegative
    /// and the budget is at least one.
    ///
    /// # Cost
    /// One set of derivative bounds per Curve, O(log budget) scalar work for the division,
    /// one evaluation through at most third order per Curve per part. Without finite derivative
    /// bounds, one bounding box per Curve. No allocation for the iterator.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::{LINEAR_RESOLUTION, Range, Vec3};
    ///
    /// let a = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let b = Curve::Line(Line::new(Vec3::Y, Vec3::X));
    /// let mut bounds = a.separations(&b, Range::new(0.0, 2.0), LINEAR_RESOLUTION, 1);
    /// let span = bounds.next().expect("one interval");
    /// // The y displacement is constant and both velocities agree.
    /// let distance = span.upper.expect("finite speeds").value();
    /// assert!(distance >= 1.0 && distance < 1.0 + LINEAR_RESOLUTION);
    /// ```
    pub fn separations(
        &self,
        other: &impl CurveEval,
        range: Range,
        target: f64,
        budget: usize,
    ) -> impl ExactSizeIterator<Item = CurveSeparation> {
        let (t0, t1) = (range.lo(), range.hi());
        assert!(
            pm_numerics::is_finite_range(t0, t1) && pm_numerics::is_finite_range(0.0, target) && budget > 0,
            "a finite interval, finite nonnegative target and positive budget are required"
        );
        let mut rates = [UpperBound::INFINITY; SEPARATION_ORDER];
        if compare_exact(t0, t1, "the ends of the interval as given") == Ordering::Equal {
            rates[0] = UpperBound::ZERO;
        } else {
            if let Some((a, b)) = self
                .derivative_bounds_to_fourth(t0, t1)
                .zip(other.derivative_bounds_to_fourth(t0, t1))
            {
                rates = std::array::from_fn(|i| a[i] + b[i]);
            }
            if !rates[0].is_finite()
                && let Some((a, b)) = self.derivative_bound(t0, t1).zip(other.derivative_bound(t0, t1))
            {
                rates[0] = UpperBound::new(a) + UpperBound::new(b);
            }
        }
        let order = rates.iter().rposition(|b| b.is_finite()).unwrap_or(0);
        let half = (t1 - t0) / 2.0;
        let fits = |count: usize| {
            let h = half / (count as f64);
            let mut factor = 1.0;
            rates[..=order].iter().enumerate().any(|(j, rate)| {
                factor *= h / ((j + 1) as f64);
                j > 0
                    && rate.is_finite()
                    && compare_exact(
                        rate.value() * factor,
                        target,
                        "an estimate for the division only, every resulting interval is checked",
                    ) == Ordering::Less
            })
        };
        let mut parts = 1;
        if budget > 1 && !fits(1) && fits(budget) {
            let mut left = 1;
            parts = budget;
            while parts - left > 1 {
                let middle = left + (parts - left) / 2;
                if fits(middle) {
                    parts = middle;
                } else {
                    left = middle;
                }
            }
        }
        (0..parts).map(move |i| {
            let interval = Range::new(
                pm_numerics::part_bound(t0, t1, parts, i),
                pm_numerics::part_bound(t0, t1, parts, i + 1),
            );
            let m = interval.middle();
            let (a, b) = (self.derivatives(m, order), other.derivatives(m, order));
            let mut sum = UpperBound::ZERO;
            let mut bound = UpperBound::INFINITY;
            let h = interval.reach_from(m);
            let mut factor = UpperBound::new(1.0);
            for (j, rate) in rates.iter().enumerate().take(order + 1) {
                sum = sum + UpperBound::distance(a.at(j), b.at(j)) * factor;
                factor = h.power(j + 1).over(LowerBound::new(FACTORIALS[j + 1]));
                bound = bound.smaller(sum + *rate * factor);
            }
            if !bound.is_finite() {
                let left = self.bounding_box(interval.lo(), interval.hi());
                let right = other.bounding_box(interval.lo(), interval.hi());
                let both = left.union(&right);
                if !left.is_empty() && !right.is_empty() && both.is_finite() {
                    bound = UpperBound::distance(both.min, both.max);
                }
            }
            CurveSeparation {
                range: interval,
                points: [a.at(0), b.at(0)],
                upper: bound.is_finite().then_some(bound),
            }
        })
    }

    /// True where the searches take the curve over [t0, t1] by its Taylor pieces ([`Curve::approximate`]), as the
    /// searches stand: a line, a conic and a NURBS curve everywhere; a curve on a surface where the searches take its
    /// surface by Taylor patches ([`crate::Surface::has_taylor_patches`]) over the region over which the surface bounds
    /// the curve ([`crate::SurfaceCurve::bounds_region`], the same region the bounds take, found only where the answer
    /// of the surface depends on it): not on a plane, a cylinder, a cone or a sphere, nor on an extrusion or a guided
    /// loft built on such a curve there. Where there is no such region the curve has no bounds there and takes no
    /// pieces: false. Such a curve has bounds of its higher derivatives all the same
    /// ([`CurveEval::derivative_bounds_to_fourth`], by the chain rule from those of its surface), for whoever proves
    /// with them without building pieces (the feet of a point on the curve); having bounds does not make a curve take
    /// pieces.
    ///
    /// Not whether its bounds are its own ([`Curve::has_own_derivative_bounds`]): that tells the cost of a way that
    /// needs the bounds, this the way the searches take. A curve on a torus or on a blend takes Taylor pieces with
    /// bounds borrowed from its surface; a curve with its own bounds takes them always. The band of a curve against a
    /// surface asks both.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// O(1) for every curve but one on a surface, and for that on every surface but an extrusion and a guided loft;
    /// on those [`crate::SurfaceCurve::bounds_region`] and [`crate::Surface::has_taylor_patches`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Cylinder, Frame, Line, Line2, PCurve, Surface, SurfaceCurve, Torus};
    /// use pm_numerics::{Vec2, Vec3};
    /// use std::sync::Arc;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.6, 0.8)));
    /// let on = |s: Surface| Curve::Surface(Arc::new(SurfaceCurve::new(s, line.clone())));
    /// assert!(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)).has_taylor_pieces(0.0, 1.0));
    /// assert!(!on(Surface::Cylinder(Cylinder::new(frame, 2.0))).has_taylor_pieces(0.0, 1.0));
    /// assert!(on(Surface::Torus(Torus::new(frame, 3.0, 1.0))).has_taylor_pieces(0.0, 1.0));
    /// ```
    pub fn has_taylor_pieces(&self, t0: f64, t1: f64) -> bool {
        match self {
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) => true,
            Curve::Surface(c) => c.surface().has_taylor_patches_over(|| c.bounds_region(t0, t1).ok()),
        }
    }

    /// ½ ∫ C × C′ dt over [t0, t1] in closed form: ½ (A × B) for a line from A to B; that and the segment between the
    /// chord and the arc, ½ (x × y)·a·b·(θ − sin θ) with θ = t1 − t0, for a circle or an ellipse with the axes x and y
    /// and the half axes a and b, so that a flat arc about a centre far away is no less exact than its ends; for a
    /// NURBS curve without weights the sum over its spans of the 15-point Kronrod rule ([`Quadrature::kronrod`]), which
    /// integrates the polynomial C × C′ of degree 2p − 1 on each span exactly, as 2p − 1 lies within
    /// [`KRONROD_EXACT_DEGREE`] for every degree p up to [`MAX_NURBS_DEGREE`]. The curve lies in no distinguished
    /// plane: projected onto a direction, this is the area that the ray from the origin sweeps along the curve seen
    /// along that direction, e.g. its component z for a curve in the plane z = 0. Empty for every other curve, which
    /// has no closed form.
    ///
    /// # Preconditions
    /// `t0` and `t1` are finite, t0 ≤ t1 for a NURBS curve.
    ///
    /// # Cost
    /// O(1), two evaluations of the curve; for a NURBS curve 15 evaluations of the first derivative per span in the
    /// range and the allocation of the spans.
    pub fn area_vector(&self, t0: f64, t1: f64) -> Option<Vec3> {
        let conic = |frame: &Frame, axes: f64| {
            let turn = t1 - t0;
            (self.eval(t0).cross(self.eval(t1)) + frame.x().cross(frame.y()) * axes * (turn - sin(turn))) * 0.5
        };
        match self {
            Curve::Line(_) => Some(self.eval(t0).cross(self.eval(t1)) * 0.5),
            Curve::Circle(c) => Some(conic(c.frame(), c.radius() * c.radius())),
            Curve::Ellipse(e) => Some(conic(e.frame(), e.major() * e.minor())),
            Curve::Nurbs(n) if !n.is_rational() => {
                const _: () = assert!(
                    2 * MAX_NURBS_DEGREE - 1 <= KRONROD_EXACT_DEGREE,
                    "the Kronrod rule integrates C × C′ of every NURBS curve without weights exactly"
                );
                let half_cross = |t: f64| {
                    let d = n.derivatives_at(t, 1);
                    let c = d[0].cross(d[1]) * 0.5;
                    [c.x, c.y, c.z]
                };
                let sum = n.spans(t0, t1).windows(2).fold([0.0; 3], |sum, span| {
                    let part = Quadrature::kronrod(half_cross, span[0], span[1]);
                    std::array::from_fn(|i| sum[i] + part[i])
                });
                Some(Vec3::new(sum[0], sum[1], sum[2]))
            }
            Curve::Nurbs(_) | Curve::Surface(_) => None,
        }
    }

    /// The signed arc length s from `t0` to `t` and its derivatives by t up to `order`: s = the length over [t0, t] for
    /// t ≥ t0 and minus the length over [t, t0] before it ([`CurveEval::length`]), s′ = |C′(t)| (the speed),
    /// s″ = T · C″ (the change of the speed, T the unit tangent) and s‴ = (|C″|² + C′ · C‴ − s″²) / |C′|, from
    /// differentiating s′² = C′ · C′ twice. E.g. for a value that changes with the arc length along an edge, such as the
    /// radius of a variable blend or the angle of a twisted sweep.
    ///
    /// # Parameters
    /// - `t0`: the parameter from which the length is measured, where s = 0.
    /// - `t`: the parameter at which s and its derivatives are taken.
    /// - `order`: the highest derivative of s wanted; the slots above it are 0.
    ///
    /// # Returns
    /// [s, s′, s″, s‴] at `t`, the slots above `order` 0.
    ///
    /// # Preconditions
    /// `t0` and `t` are finite; `order` ≤ [`MAX_DERIVATIVE_ORDER`]; the curve is regular at `t` for `order` ≥ 2 (s″ and
    /// s‴ divide by the speed).
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the length does not converge ([`CurveEval::length`]).
    ///
    /// # Cost
    /// One [`CurveEval::length`] and, for `order` ≥ 1, one evaluation of the derivatives up to `order`.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // On a circle of radius 2 the arc length grows by 2 per radian, and the speed does not change.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let [s, speed, change, _] = circle.arc_length_from(1.0, 0.5, 2).expect("closed form");
    /// assert_eq!(s, -1.0);
    /// assert!((speed - 2.0).abs() < 1e-15 && change.abs() < 1e-15);
    /// ```
    pub fn arc_length_from(
        &self,
        t0: f64,
        t: f64,
        order: usize,
    ) -> Result<[f64; MAX_DERIVATIVE_ORDER + 1], SolveError> {
        assert!(
            order <= MAX_DERIVATIVE_ORDER,
            "an arc length has derivatives up to the order {MAX_DERIVATIVE_ORDER}, asked for {order}"
        );
        let s = match compare_exact(t, t0, "a parameter against the start, where both arc lengths are zero") {
            Ordering::Greater | Ordering::Equal => self.length(t0, t)?,
            Ordering::Less => -self.length(t, t0)?,
        };
        if order == 0 {
            return Ok([s, 0.0, 0.0, 0.0]);
        }
        Ok(self.derivatives(t, order).arc_length(s, order))
    }

    /// The parameter where the arc length from `t0` is the share `share` of the length over [t0, t1]: the point that
    /// divides the curve between them by length, e.g. its middle at the share 0.5. The root of s(t) − share · L, with s
    /// the arc length from `t0` ([`Curve::arc_length_from`]) and L the length over [t0, t1], found with the speed as its
    /// derivative ([`Roots::find_in`]) to within [`MODEL_SPACING`] of length, so that the place does not depend on the
    /// way of the search. On a line and a circle, whose parameter is proportional to the arc length, the same in closed
    /// form, t0 + share · (t1 − t0).
    ///
    /// # Parameters
    /// - `t0`: the start of the range the share is taken of, where the share is 0.
    /// - `t1`: the end of that range, where the share is 1.
    /// - `share`: the share of the length from `t0`, from 0 (at `t0`) to 1 (at `t1`).
    ///
    /// # Returns
    /// The parameter in [t0, t1].
    ///
    /// # Preconditions
    /// t0 < t1, both finite and in the domain; 0 ≤ `share` ≤ 1.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if a length does not converge ([`CurveEval::length`]).
    ///
    /// # Cost
    /// O(1) on a line and a circle; otherwise the length over the range and what [`Curve::at_length`] costs.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // A third of the length of a quarter circle lies a third of its angle along.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let t = circle.at_length_share(0.0, std::f64::consts::FRAC_PI_2, 1.0 / 3.0).expect("closed form");
    /// assert!((t - std::f64::consts::FRAC_PI_6).abs() < 1e-15);
    /// ```
    pub fn at_length_share(&self, t0: f64, t1: f64, share: f64) -> Result<f64, SolveError> {
        let within = compare_exact(
            share,
            0.0,
            "a share as the caller gives it, against the start of the range",
        ) != Ordering::Less
            && compare_exact(
                share,
                1.0,
                "a share as the caller gives it, against the end of the range",
            ) != Ordering::Greater;
        assert!(within, "a share of a length lies in [0, 1], not {share}");
        match self {
            Curve::Line(_) | Curve::Circle(_) => Ok(t0 + share * (t1 - t0)),
            Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => self.at_length_share_searched(t0, t1, share),
        }
    }

    /// The share of the length over [t0, t1] at the parameter `t`: the arc length from `t0` over the length, the inverse
    /// of [`Curve::at_length_share`]. Exactly 0 at `t0` and 1 at `t1`, so that two pieces of a curve that meet at a
    /// parameter both take the end there; below 0 before `t0` and above 1 beyond `t1` ([`Curve::arc_length_from`]). On a
    /// line and a circle, whose parameter is proportional to the arc length, the same in closed form,
    /// (t − t0) / (t1 − t0).
    ///
    /// # Preconditions
    /// t0 < t1, both finite and in the domain; `t` finite and in the domain.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if a length does not converge ([`CurveEval::length`]).
    ///
    /// # Cost
    /// O(1) on a line and a circle; otherwise two lengths.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // A third of the angle of a quarter circle is a third of its length.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let quarter = std::f64::consts::FRAC_PI_2;
    /// let share = circle.length_share(0.0, quarter, quarter / 3.0).expect("closed form");
    /// assert!((share - 1.0 / 3.0).abs() < 1e-15);
    /// assert_eq!(circle.length_share(0.0, quarter, quarter).expect("closed form"), 1.0);
    /// ```
    pub fn length_share(&self, t0: f64, t1: f64, t: f64) -> Result<f64, SolveError> {
        assert!(
            compare_exact(t0, t1, "the ends of a range as the caller gives them") == Ordering::Less,
            "a share of a length is taken of a range t0 < t1, not [{t0}, {t1}]"
        );
        let at =
            |end: f64| compare_exact(t, end, "a parameter against an end of its range, as given") == Ordering::Equal;
        if at(t0) {
            return Ok(0.0);
        }
        if at(t1) {
            return Ok(1.0);
        }
        match self {
            Curve::Line(_) | Curve::Circle(_) => Ok((t - t0) / (t1 - t0)),
            Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => self.length_share_measured(t0, t1, t),
        }
    }

    /// [`Curve::length_share`] also at a parameter beyond an end at which the data of the curve end
    /// ([`DomainLimit::EndOfData`]), along `continuation`, the curve beyond them ([`Continuation::beyond`]): for an
    /// object along an edge that reaches farther than the curve of the edge has data.
    ///
    /// # Parameters
    /// - `continuation`: what continues the curve beyond the ends of its data; empty where nothing does.
    /// - `range`: the range [t0, t1] of the curve whose length is 1.
    /// - `t`: the parameter.
    ///
    /// # Returns
    /// The share; empty where the curve ends before `t` with its continuation, or a length does not converge
    /// ([`CurveEval::length`]).
    ///
    /// # Preconditions
    /// t0 < t1, both finite and in the domain; `t` is finite; `continuation` continues this curve.
    ///
    /// # Cost
    /// That of [`Curve::length_share`]; beyond the data the piece of the continuation up to `t` and its length.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // A line goes on by itself.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// assert_eq!(line.length_share_continued(None, (0.0, 4.0), 5.0), Some(1.25));
    /// ```
    pub fn length_share_continued(
        &self,
        continuation: Option<&dyn Continuation>,
        (t0, t1): (f64, f64),
        t: f64,
    ) -> Option<f64> {
        let end = match Range::new(t0, t1).holds(t) {
            Placement::Within => return self.length_share(t0, t1, t).ok(),
            Placement::Before => 0,
            Placement::Beyond => 1,
        };
        // Where the curve ends on the way to t, and why; it reaches t where it names no reason.
        let within = Range::spanning([t1, t0][end], t);
        let domain = self.domain(within.lo(), within.hi());
        let reached = domain.range.map(|r| [r.lo(), r.hi()][end])?;
        match [domain.start, domain.end][end] {
            None => return self.length_share(t0, t1, t).ok(),
            Some(_) if same_parameter(reached, t) => return self.length_share(t0, t1, reached).ok(),
            Some(DomainLimit::EndOfData) => {}
            Some(_) => return None,
        }
        let piece = continuation?.beyond(None, end, t).ok()?;
        let beyond = Range::spanning(reached, t);
        let length = piece.curve.length(beyond.lo(), beyond.hi()).ok()? / self.length(t0, t1).ok()?;
        let on_curve = self.length_share(t0, t1, reached).ok()?;
        Some(if end == 0 { on_curve - length } else { on_curve + length })
    }

    /// [`Curve::length_share`] by the arc lengths, on every type: the general case its closed forms are tested against.
    ///
    /// # Errors
    /// As for [`Curve::length_share`].
    fn length_share_measured(&self, t0: f64, t1: f64, t: f64) -> Result<f64, SolveError> {
        Ok(self.arc_length_from(t0, t, 0)?[0] / self.length(t0, t1)?)
    }

    /// [`Curve::at_length_share`] by the search for the root, on every type: the general case its closed forms are
    /// tested against.
    ///
    /// # Errors
    /// As for [`Curve::at_length_share`].
    fn at_length_share_searched(&self, t0: f64, t1: f64, share: f64) -> Result<f64, SolveError> {
        self.at_length_searched(t0, t1, share * self.length(t0, t1)?, MODEL_SPACING)
    }

    /// The parameter in [t0, t1] where the arc length from `t0` is `length`: [`Curve::at_length_share`] for whoever
    /// knows the length of the range already or needs the place less exactly. In closed form on a line and a circle.
    ///
    /// # Parameters
    /// - `t0`: the start of the range.
    /// - `t1`: the end of the range.
    /// - `length`: the arc length from `t0`.
    /// - `target`: how far the arc length at the parameter may lie from `length`, unless the parameters there lie
    ///   closer together than their resolution.
    ///
    /// # Preconditions
    /// t0 < t1, both finite and in the domain; 0 ≤ `length` ≤ the length over [t0, t1], but for the rounding.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if a length does not converge ([`CurveEval::length`]).
    ///
    /// # Cost
    /// O(1) on a line and a circle; otherwise the length up to the end of the span that holds the place, and one within
    /// it per step of the root search, a few dozen at most.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::{MODEL_SPACING, Vec3};
    ///
    /// // On a circle of the radius 2 the length 1 is half a radian.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let t = circle.at_length(0.25, 3.0, 1.0, MODEL_SPACING).expect("closed form");
    /// assert!((t - 0.75).abs() < 1e-15);
    /// ```
    pub fn at_length(&self, t0: f64, t1: f64, length: f64, target: f64) -> Result<f64, SolveError> {
        match self {
            Curve::Line(_) | Curve::Circle(_) => Ok(clamp_exact(
                t0 + length / self.derivative(t0).length(),
                t0,
                t1,
                "a parameter by its length, at an end of the range beyond it by the rounding",
            )),
            Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => self.at_length_searched(t0, t1, length, target),
        }
    }

    /// The arc lengths of the curve over [t0, t1] and over each of its spans there, for whoever looks for many places
    /// by their arc length ([`Curve::at_length_share_of`]).
    ///
    /// # Parameters
    /// - `t0`: the start of the range.
    /// - `t1`: the end of the range.
    ///
    /// # Preconditions
    /// t0 < t1, both finite and in the domain.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if a length does not converge ([`CurveEval::length`]).
    ///
    /// # Cost
    /// Twice the length over the range, on a line and a circle O(1); one allocation, 24 bytes per span.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::Vec3;
    ///
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// assert_eq!(line.span_lengths(1.0, 4.0).expect("a line").total(), 3.0);
    /// ```
    pub fn span_lengths(&self, t0: f64, t1: f64) -> Result<SpanLengths, SolveError> {
        let ends = self.spans(t0, t1);
        let over = ends
            .windows(2)
            .map(|span| Ok(([span[0], span[1]], self.length(span[0], span[1])?)));
        Ok(SpanLengths {
            range: [t0, t1],
            total: self.length(t0, t1)?,
            spans: over.collect::<Result<_, SolveError>>()?,
        })
    }

    /// [`Curve::at_length_share`] over a range whose spans are measured: the same parameter to the last digit.
    ///
    /// # Parameters
    /// - `measured`: the lengths of this curve ([`Curve::span_lengths`]).
    /// - `share`: the share of the length, from the start of the range.
    ///
    /// # Preconditions
    /// `measured` is of this curve; 0 ≤ `share` ≤ 1.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if a length does not converge ([`CurveEval::length`]).
    ///
    /// # Cost
    /// O(1) on a line and a circle; otherwise O(spans) and a length within one span per step of the root search, a few
    /// dozen at most.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Ellipse, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // A quarter of the way around an ellipse is a quarter of its angle.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let ellipse = Curve::Ellipse(Ellipse::new(frame, 3.0, 2.0));
    /// let measured = ellipse.span_lengths(0.0, std::f64::consts::TAU).expect("a length");
    /// let t = ellipse.at_length_share_of(&measured, 0.25).expect("a place");
    /// assert!((t - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    /// ```
    pub fn at_length_share_of(&self, measured: &SpanLengths, share: f64) -> Result<f64, SolveError> {
        let [t0, t1] = measured.range;
        match self {
            Curve::Line(_) | Curve::Circle(_) => self.at_length_share(t0, t1, share),
            Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => {
                let spans = measured.spans.iter().map(|&span| Ok(span));
                self.at_length_among(spans, t1, share * measured.total, MODEL_SPACING)
            }
        }
    }

    /// [`Curve::at_length`] by the search for the root, on every type.
    ///
    /// # Errors
    /// As for [`Curve::at_length`].
    fn at_length_searched(&self, t0: f64, t1: f64, length: f64, target: f64) -> Result<f64, SolveError> {
        let ends = self.spans(t0, t1);
        // Measured only as far as the place lies.
        let spans = ends
            .windows(2)
            .map(|span| Ok(([span[0], span[1]], self.length(span[0], span[1])?)));
        self.at_length_among(spans, t1, length, target)
    }

    /// The parameter where the arc length from the start of the first of `spans` is `length`: within the span that
    /// holds it, found by the lengths of those before it; `end` beyond the last.
    ///
    /// # Parameters
    /// - `spans`: the spans of the curve in a row, each by its ends with its arc length.
    /// - `target`: as for [`Curve::at_length`].
    ///
    /// # Errors
    /// Those of `spans`; [`SolveError::NotConverged`] if a length within the span does not converge.
    fn at_length_among(
        &self,
        spans: impl Iterator<Item = Result<([f64; 2], f64), SolveError>>,
        end: f64,
        length: f64,
        target: f64,
    ) -> Result<f64, SolveError> {
        let mut left = length;
        for span in spans {
            let ([lo, hi], over) = span?;
            let is_beyond = compare_exact(
                left,
                over,
                "a length against that of a span: at its end both ways give the same place",
            ) != Ordering::Less;
            if is_beyond {
                left -= over;
                continue;
            }
            let mut failed = None;
            let f = |t: f64| match self.arc_length_from(lo, t, 1) {
                Ok([s, speed, ..]) => (s - left, speed),
                Err(error) => {
                    failed = Some(error);
                    (f64::NAN, f64::NAN)
                }
            };
            let root = Roots::find_in(f, lo, hi, target);
            return match failed {
                Some(error) => Err(error),
                None => root,
            };
        }
        // The whole length, or more by the rounding.
        Ok(end)
    }

    /// The fourth derivative C⁗(t), one order above [`MAX_DERIVATIVE_ORDER`]: for whoever differentiates a frame that
    /// turns with the tangent of the curve three times, e.g. the third derivative of a surface swept along it. 0 on a
    /// line; on a circle and an ellipse that of the angle, C⁗ = C − centre; on a NURBS curve from its knot interval in
    /// Bernstein form, the derivative of its third derivative where it is not rational, the quotient rule on the
    /// derivatives of its homogeneous numerator and its weight where it is (0 in the cubic extension beyond its range);
    /// on a curve on a surface by the chain rule, where the surface has its partial derivatives of the order in closed
    /// form (an arc drawn on a cylinder or a cone). Empty for a curve on any other surface, e.g. a sphere, an offset or
    /// a round.
    ///
    /// # Parameters
    /// - `t`: the parameter.
    ///
    /// # Returns
    /// The fourth derivative by the parameter, or nothing where the type has no closed form of it
    /// ([`Curve::has_fourth_derivative`]).
    ///
    /// # Preconditions
    /// `t` is finite and lies in the domain.
    ///
    /// # Cost
    /// O(1) for the analytic types; for a NURBS curve the extraction of the piece that holds `t` to Bernstein form,
    /// O(degree²), without allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, CurveEval, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // The derivatives of a circle by its angle repeat every four orders: the fourth is the radius vector itself.
    /// let frame = Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let fourth = circle.fourth_derivative(0.0).expect("a closed form");
    /// assert!(fourth.dist(circle.eval(0.0) - Vec3::new(1.0, 0.0, 0.0)) < 1e-15);
    /// ```
    pub fn fourth_derivative(&self, t: f64) -> Option<Vec3> {
        self.higher_derivative(t, NEXT_DERIVATIVE_ORDER)
    }

    /// Whether the curve has its fourth derivative in closed form ([`Curve::fourth_derivative`]): a property of its
    /// definition, the same at every parameter. Every curve but a curve on a surface without its partial derivatives of
    /// that order in closed form ([`crate::SurfaceEval::has_fourth_derivatives`]). What a loft and an extrusion ask of
    /// their curves to carry an offset ([`crate::Surface::carries_offset`]).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Circle2, Curve, Cylinder, Frame, Frame2, PCurve, Surface, SurfaceCurve};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // A circle drawn on a cylinder has its fourth derivative in closed form, and no closed form of its fifth.
    /// let cylinder = Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 2.0);
    /// let drawn = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 0.5));
    /// let circle = Curve::Surface(Arc::new(SurfaceCurve::new(Surface::Cylinder(cylinder), drawn)));
    /// assert!(circle.has_fourth_derivative() && !circle.has_higher_derivatives());
    /// ```
    pub fn has_fourth_derivative(&self) -> bool {
        match self {
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) => true,
            Curve::Surface(c) => c.has_fourth_derivative(),
        }
    }

    /// The fifth derivative C⁽⁵⁾(t), two orders above [`MAX_DERIVATIVE_ORDER`]: for whoever differentiates a frame
    /// that turns with the tangent of the curve four times, e.g. the fourth derivatives of a surface swept along it
    /// ([`crate::SurfaceEval::fourth_derivatives`]). As [`Curve::fourth_derivative`] one order higher: 0 on a line, on
    /// a circle and an ellipse that of the angle, C⁽⁵⁾ = C′, on a NURBS curve from its knot interval in Bernstein
    /// form, on a curve on a surface along a straight line in its parameter plane that of the surface along it, where
    /// the surface has its partial derivatives of the order in closed form (a helix on a cylinder or a cone). Empty for
    /// every other curve on a surface.
    ///
    /// # Parameters
    /// - `t`: the parameter.
    ///
    /// # Returns
    /// The fifth derivative by the parameter, or nothing where the type has no closed form of it.
    ///
    /// # Preconditions
    /// `t` is finite and lies in the domain.
    ///
    /// # Cost
    /// As [`Curve::fourth_derivative`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, CurveEval, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // The derivatives of a circle by its angle repeat every four orders: the fifth is the first.
    /// let frame = Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let fifth = circle.fifth_derivative(0.3).expect("a closed form");
    /// assert!(fifth.dist(circle.derivative(0.3)) < 1e-15);
    /// ```
    pub fn fifth_derivative(&self, t: f64) -> Option<Vec3> {
        self.higher_derivative(t, NEXT_DERIVATIVE_ORDER + 1)
    }

    /// Whether the curve has its fourth and its fifth derivative in closed form ([`Curve::fourth_derivative`],
    /// [`Curve::fifth_derivative`]): a property of its definition, the same at every parameter. Every curve but a curve
    /// on a surface, except one along a straight line in the parameter plane of a surface with its partial derivatives
    /// of those orders in closed form (a helix on a cylinder or a cone). The curves that have them are the spines a
    /// sweep carries a profile along as they are ([`crate::SweepMotion`]).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::Vec3;
    ///
    /// assert!(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)).has_higher_derivatives());
    /// ```
    pub fn has_higher_derivatives(&self) -> bool {
        match self {
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) => true,
            Curve::Surface(c) => c.has_higher_derivatives(),
        }
    }

    /// The jet of the curve composed with a parameter map, up to `order`, with zeros above it.
    /// Empty if the requested fourth derivative is unavailable.
    ///
    /// # Preconditions
    /// The map gives a parameter in the domain and its derivatives through `order`.
    /// `order < N` and `N ≤ NEXT_DERIVATIVE_ORDER + 1`.
    pub(crate) fn composed_jet<const N: usize>(&self, map: [f64; N], order: usize) -> Option<[Vec3; N]> {
        let lower = order.min(MAX_DERIVATIVE_ORDER);
        let d = self.derivatives(map[0], lower);
        let mut outer = std::array::from_fn(|k| if k <= lower { d.at(k) } else { Vec3::ZERO });
        if order == NEXT_DERIVATIVE_ORDER {
            outer[order] = self.fourth_derivative(map[0])?;
        }
        let mut result = composed(outer, map);
        result[order + 1..].fill(Vec3::ZERO);
        Some(result)
    }

    /// The derivative of the order `order` above [`MAX_DERIVATIVE_ORDER`] in closed form
    /// ([`Curve::fourth_derivative`], [`Curve::fifth_derivative`]).
    ///
    /// # Preconditions
    /// `order` > [`MAX_DERIVATIVE_ORDER`]; `t` is finite and lies in the domain.
    fn higher_derivative(&self, t: f64, order: usize) -> Option<Vec3> {
        match self {
            Curve::Line(_) => Some(Vec3::ZERO),
            Curve::Circle(c) => Some(c.frame().radial_derivative(t, order) * c.radius()),
            Curve::Ellipse(e) => {
                let (c, s) = cos_sin_derivative(t, order);
                Some(e.frame().x() * (e.major() * c) + e.frame().y() * (e.minor() * s))
            }
            Curve::Nurbs(n) => Some(n.higher_derivative_at(t, order)),
            Curve::Surface(c) if order == NEXT_DERIVATIVE_ORDER => c.fourth_derivative(t),
            Curve::Surface(c) => c.fifth_derivative(t),
        }
    }

    /// A bound of |C⁽⁵⁾| over [t0, t1], one order above [`CurveEval::derivative_bounds_to_fourth`]: for whoever bounds
    /// the fourth derivative of a frame that turns with the tangent of the curve, e.g. the fourth derivatives of a
    /// surface swept along it. 0 on a line; on a circle and an ellipse that of the first derivative, the derivatives by
    /// the angle repeating every four orders; on a NURBS curve from its fifth hodographs, by the rule of Leibniz where
    /// it is rational, ∞ where the range holds more than one piece, at whose join the fourth derivative may jump; on a
    /// curve on a surface along a straight line in its parameter plane from the bounds of the fifth partial derivatives
    /// of the surface along the line ([`crate::SurfaceEval::fifth_derivative_bounds`]). Empty for another curve on a
    /// surface and where the surface gives no such bounds.
    ///
    /// # Parameters
    /// - `t0`: the start of the range.
    /// - `t1`: its end.
    ///
    /// # Returns
    /// The bound, conservative, or nothing where the type has none it can prove.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite, in the domain.
    ///
    /// # Cost
    /// O(1) for the analytic types; for a NURBS curve one pass over the pieces of the range.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// assert_eq!(Curve::Circle(Circle::new(frame, 2.0)).fifth_derivative_bound(0.0, 1.0), Some(2.0));
    /// ```
    pub fn fifth_derivative_bound(&self, t0: f64, t1: f64) -> Option<f64> {
        match self {
            Curve::Line(_) => Some(0.0),
            Curve::Circle(_) | Curve::Ellipse(_) => Some(self.derivative_bounds_to_fourth(t0, t1)?[0].value()),
            Curve::Nurbs(n) => Some(n.hodograph_bounds::<3, 6>(t0, t1, length_of)[5].value()),
            Curve::Surface(c) => c.fifth_derivative_bound(t0, t1),
        }
    }

    /// Enclosures of C⁽ᵏ⁾(t) per coordinate for every t in [t0, t1], k = 1 … 5 (entry k − 1), with signs, in the
    /// centred form ([`Range::centred_coordinates`]): the value at the middle m of the range ([`Range::middle`])
    /// within the bound of the next order times the reach from m (the mean value theorem), met with the range
    /// symmetric about 0 from its own bound; the first also within the box of the derivative
    /// ([`CurveEval::derivative_box`]), the fifth symmetric about 0 from its bound ([`Curve::fifth_derivative_bound`]).
    /// Where the fifth has no finite bound (a curve on a surface that bounds its derivatives up to the fourth order
    /// only, or a curve across a join where only the fourth or fifth may jump), use the symmetric bound of
    /// the fourth and the whole line for the fifth. For a SurfaceCurve intersect the fourth with the signed
    /// chain rule on the Surface and PCurve wherever both have enclosures. As in the Taylor
    /// patches, the error of the evaluations at the middle, some units in the last place, is not added. For the
    /// enclosures of the partial derivatives of the surfaces built on curves
    /// ([`crate::SurfaceEval::derivative_enclosures`]). Empty where a bound up to the fourth order is missing or not
    /// finite over the range, where a third derivative may jump (a knot of a cubic), and for the curves of the types
    /// without bounds.
    ///
    /// # Parameters
    /// - `t0`: the start of the range.
    /// - `t1`: its end.
    ///
    /// # Returns
    /// The five enclosures, or nothing where the type has no bounds up to the fourth order that are finite here.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite, in the domain.
    ///
    /// # Cost
    /// The derivatives at the middle up to the fourth, the bounds over the range up to the fifth and the box of the
    /// first. A SurfaceCurve also takes one enclosure of its Surface and PCurve. No allocation beyond theirs.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, CurveEval, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // On the circle of radius 2 about z the second derivative at t = 0.05 is −2·(cos t, sin t, 0): its x
    /// // coordinate, about −2, lies in the enclosure over [0, 0.1].
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let circle = Curve::Circle(Circle::new(frame, 2.0));
    /// let e = circle.derivative_enclosures(0.0, 0.1).expect("bounds of a circle");
    /// let second = circle.derivatives(0.05, 2).at(2);
    /// assert!(e[1][0].lo() <= second.x && second.x <= e[1][0].hi());
    /// ```
    pub fn derivative_enclosures(&self, t0: f64, t1: f64) -> Option<[[Range; 3]; 5]> {
        let [b1, b2, b3, b4] = self.derivative_bounds_to_fourth(t0, t1)?;
        let signed = match self {
            Curve::Surface(curve) => curve.signed_fourth(t0, t1),
            _ => None,
        };
        // A composed enclosure can certify the whole interval even
        // where the per-piece derivative bounds stop at order three.
        let b4 = signed.map_or(b4, |r| b4.smaller(UpperBound::length_over(r)));
        if ![b2, b3, b4].iter().all(|b| b.is_finite()) {
            return None;
        }
        let b5 = UpperBound::new(self.fifth_derivative_bound(t0, t1).unwrap_or(f64::INFINITY));
        let range = Range::new(t0, t1);
        let m = range.middle();
        let reach = range.reach_from(m);
        let d = self.derivatives(m, MAX_DERIVATIVE_ORDER);
        let centred = |value: Option<Vec3>, own: UpperBound, next: UpperBound| {
            Range::centred_coordinates(value, own, next, reach)
        };
        let first_box = self.derivative_box(t0, t1);
        let around = centred(Some(d.at(1)), b1, b2);
        let first = std::array::from_fn(|k| {
            let boxed = Range::new(first_box.min.component(k), first_box.max.component(k));
            boxed.meet_exact(around[k]).unwrap_or(boxed)
        });
        let mut fourth = centred(self.fourth_derivative(m), b4, b5);
        if let Some(signed) = signed {
            for (bound, coordinate) in fourth.iter_mut().zip(signed) {
                *bound = bound.meet_exact(coordinate)?;
            }
        }
        Some([
            first,
            centred(Some(d.at(2)), b2, b3),
            centred(Some(d.at(3)), b3, b4),
            fourth,
            centred(None, b5, UpperBound::new(f64::INFINITY)),
        ])
    }

    /// A range that surely holds the signed curvature κ = (C′ × C″) · `normal` / |C′|³ over [t0, t1] of a curve in a
    /// plane with the unit normal `normal`: positive where the curve turns counterclockwise seen against `normal`.
    /// Exact on a line (0), a circle (±1/ρ) and an ellipse (ab / D^(3/2) with D = a²·sin² t + b²·cos² t, whose range is
    /// that of a [`Wave`] in 2t); on a NURBS curve that is not rational the interval quotient of the hulls of its first
    /// and second derivatives per piece in Bernstein form (the hodographs), on a rational one that of their centred
    /// enclosures over the range, both of which shrink with the range. Empty for a NURBS curve whose first derivative
    /// is not bounded away from 0 over the range or a piece, and for the curves of other types. For the bounds of a
    /// surface swept along the curve, whose frame turns at the rate κ · |C′|.
    ///
    /// # Parameters
    /// - `t0`: the start of the range.
    /// - `t1`: the end of the range.
    /// - `normal`: the unit normal of the plane of the curve, which gives κ its sign.
    ///
    /// # Returns
    /// The range of κ, conservative up to the rounding of its formula, or nothing where the type has no bound it can
    /// prove.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `normal` is a unit vector, and the curve lies in a plane perpendicular to it.
    ///
    /// # Cost
    /// O(1) for the analytic types; for a NURBS curve one pass over its pieces in the range, O(degree²) each.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Ellipse, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // An ellipse with the half axes 2 and 1 is most curved at the ends of its major axis, a / b² = 2, and least at
    /// // those of its minor axis, b / a² = 1/4; seen against its normal it turns counterclockwise.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let ellipse = Curve::Ellipse(Ellipse::new(frame, 2.0, 1.0));
    /// let k = ellipse.signed_curvature_range(0.0, 1.6, Vec3::Z).expect("a closed form");
    /// assert!((k.lo() - 0.25).abs() < 1e-12 && (k.hi() - 2.0).abs() < 1e-12);
    /// ```
    pub fn signed_curvature_range(&self, t0: f64, t1: f64, normal: Vec3) -> Option<Range> {
        let sign = |frame: &Frame| frame.x().cross(frame.y()).dot(normal);
        match self {
            Curve::Line(_) => Some(Range::point(0.0)),
            Curve::Circle(c) => Some(conic_curvature(c.radius(), c.radius(), t0, t1).scaled(sign(c.frame()))),
            Curve::Ellipse(e) => Some(conic_curvature(e.major(), e.minor(), t0, t1).scaled(sign(e.frame()))),
            Curve::Nurbs(n) => n.curvature_range_about(t0, t1, Some(normal)),
            Curve::Surface(_) => None,
        }
    }

    /// A range that surely holds the curvature κ = |C′ × C″| / |C′|³ over [t0, t1] of a curve in a plane or in none:
    /// the sibling of [`Curve::signed_curvature_range`] without a normal, from the same closed forms on a line, a
    /// circle and an ellipse and on a NURBS curve from the boxes of its first and second derivative, the box of the
    /// cross product between its nearest and farthest point from the origin. Empty where that bound is empty (a NURBS
    /// curve whose first derivative is not bounded away from 0) and for the curves of other types. Its upper end is a
    /// curvature no point of the range exceeds, e.g. for the largest radius of a tube about the curve that does not
    /// fold.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// O(1) for the analytic types; for a NURBS curve one pass over its pieces in the range, O(degree²) each.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // A circle of radius 4 has the curvature 1/4 everywhere, whichever way its plane faces.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::new(1.0, 2.0, 2.0), Vec3::X).expect("not parallel");
    /// let k = Curve::Circle(Circle::new(frame, 4.0)).curvature_range(0.0, 1.0).expect("a closed form");
    /// assert!((k.lo() - 0.25).abs() < 1e-12 && (k.hi() - 0.25).abs() < 1e-12);
    /// ```
    pub fn curvature_range(&self, t0: f64, t1: f64) -> Option<Range> {
        match self {
            Curve::Line(_) => Some(Range::point(0.0)),
            Curve::Circle(c) => Some(conic_curvature(c.radius(), c.radius(), t0, t1)),
            Curve::Ellipse(e) => Some(conic_curvature(e.major(), e.minor(), t0, t1)),
            Curve::Nurbs(n) => n.curvature_range_about(t0, t1, None),
            Curve::Surface(_) => None,
        }
    }
}

/// The range of the curvature of an ellipse with the half axes `a` ≥ `b` over [t0, t1] of its parameter (a circle
/// where they are equal): ab / D^(3/2) with D = a²·sin² t + b²·cos² t, whose range is that of a [`Wave`] in 2t.
fn conic_curvature(a: f64, b: f64, t0: f64, t1: f64) -> Range {
    let half = (a * a - b * b) / 2.0;
    let d = Wave::new((a * a + b * b) / 2.0, -half, 0.0).range(2.0 * t0, 2.0 * t1);
    let kappa = |d: f64| a * b / (d * sqrt(d));
    Range::spanning(kappa(d.lo()), kappa(d.hi()))
}

impl fmt::Display for Curve {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Curve::Line(_) => write!(f, "line"),
            Curve::Circle(c) => write!(f, "circle r={}", c.radius()),
            Curve::Ellipse(e) => write!(f, "ellipse a={} b={}", e.major(), e.minor()),
            Curve::Nurbs(c) => write!(f, "{c}"),
            Curve::Surface(c) => write!(f, "{c}"),
        }
    }
}

/// `frame` with the opposite normal and the same x axis: its y axis is the opposite one, so a conic in it runs the
/// other way at the same points.
fn flipped(frame: &Frame) -> Frame {
    Frame::new(frame.origin(), -frame.z(), frame.x()).expect("the x axis of a frame is not parallel to its normal")
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{PI, TAU};

    use pm_numerics::{Quadrature, Vec2, asin};

    use super::*;

    /// A cubic Bézier curve through the control points `points`.
    fn bezier(points: [Vec3; 4]) -> Curve {
        let knots = crate::knots::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false)
            .expect("a clamped cubic");
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points.to_vec(), Vec::new()).expect("a cubic"),
        ))
    }

    #[test]
    fn the_tight_extent_is_reached_on_every_type_of_curve_and_only_within_its_range() {
        let tol = 1e-7;
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.3, -0.2, 1.0), Vec3::X).expect("a frame");
        let sphere = Surface::Sphere(crate::sphere::Sphere::new(frame, 4.0));
        let cylinder = Surface::Cylinder(crate::cylinder::Cylinder::new(frame, 2.0));
        let drawn = |from: Vec2, along: Vec2| PCurve::Line2(crate::line2::Line2::new(from, along));
        let on = |surface: &Surface, from: Vec2, along: Vec2| {
            Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), drawn(from, along))))
        };
        let curves = [
            Curve::Line(Line::new(Vec3::Y, Vec3::Z)),
            Curve::Circle(Circle::new(frame, 2.0)),
            Curve::Ellipse(Ellipse::new(frame, 3.0, 1.0)),
            bezier([
                Vec3::ZERO,
                Vec3::new(1.0, 3.0, 5.0),
                Vec3::new(2.0, -3.0, 4.0),
                Vec3::X * 3.0,
            ]),
            on(&sphere, Vec2::new(0.1, -0.4), Vec2::new(0.8, 0.6)),
            on(&cylinder, Vec2::new(0.0, 0.0), Vec2::new(0.6, 0.8)),
            // A circle across the axis, whose height along the axis is one value.
            on(&cylinder, Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0)),
        ];
        let samples = 20_000;
        for (n, curve) in curves.iter().enumerate() {
            for (t0, t1) in [(0.0, 1.0), (0.2, 0.7)] {
                for d in [Vec3::Z, frame.z(), Vec3::new(0.6, 0.0, -0.8)] {
                    let (lo, hi) = curve.extent_along_tightly(t0, t1, d, tol);
                    let values = (0..=samples).map(|k| curve.eval(t0 + (t1 - t0) * k as f64 / samples as f64).dot(d));
                    let (least, most) = values.fold((f64::MAX, f64::MIN), |(l, m), v| (l.min(v), m.max(v)));
                    // Sampled values lie inside the true extent, by less than the tolerance at this spacing.
                    assert!(
                        (lo - least).abs() <= 2.0 * tol,
                        "curve {n} along {d:?}: {lo} instead of {least}"
                    );
                    assert!(
                        (hi - most).abs() <= 2.0 * tol,
                        "curve {n} along {d:?}: {hi} instead of {most}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_domain_about_an_edge_holds_its_range_and_the_reason_of_each_end() {
        // A line whose data end at both sides: about a range inside the data, and one that ends beyond them by less
        // than the domain resolves, over which the edge on it is defined all the same.
        let points = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0].map(|x| Vec3::X * x).to_vec();
        let both = [DomainLimit::EndOfData; 2];
        let segment = NurbsCurve::bezier(points).expect("a segment");
        let bounded = Curve::Nurbs(Arc::new(segment.clone().bounded(both)));
        let ends = |range: (f64, f64), limits: [Option<DomainLimit>; 2]| CurveDomain {
            range: Some(Range::new(range.0, range.1)),
            start: limits[0],
            end: limits[1],
        };
        assert_eq!(bounded.domain_about(0.25, 0.5), ends((0.0, 1.0), both.map(Some)));
        let beyond = 1.0 + 1e-9;
        assert_eq!(bounded.domain_about(0.25, beyond), ends((0.0, beyond), both.map(Some)));
        // Apart from the data only the range known is left, with the reasons.
        assert_eq!(bounded.domain_about(2.0, 3.0), ends((2.0, 3.0), both.map(Some)));
        let free = Curve::Nurbs(Arc::new(segment));
        assert_eq!(
            free.domain_about(0.25, 0.5),
            CurveDomain::unlimited(f64::NEG_INFINITY, f64::INFINITY)
        );
    }

    #[test]
    fn a_parameter_at_the_end_of_the_data_is_held_there_within_the_slack() {
        let points = [0.0, 1.0, 2.0].map(|x| Vec3::X * x).to_vec();
        let segment = NurbsCurve::bezier(points).expect("a segment");
        let bounded = Curve::Nurbs(Arc::new(segment.bounded([DomainLimit::EndOfData; 2])));
        assert_eq!(bounded.end_within(1.0 + 1e-10, 1e-9), 1.0);
        assert_eq!(bounded.end_within(-1e-10, 1e-9), 0.0);
        // Farther beyond, and inside, it stays.
        assert_eq!(bounded.end_within(1.0 + 1e-8, 1e-9), 1.0 + 1e-8);
        assert_eq!(bounded.end_within(0.5, 1e-9), 0.5);
    }

    #[test]
    fn a_curve_is_divided_until_its_tangents_lie_in_a_cone() {
        let circle = Curve::Circle(Circle::new(Frame::WORLD, 2.0));
        let parts = circle.parts_within_cone(0.0, TAU, 0.5).expect("it turns by a round");
        // A half angle of 0.5 holds an arc of a radian: an eighth of a round, 0.79, and not a quarter.
        assert_eq!(parts.len(), 8);
        assert_eq!((parts[0].0.lo(), parts[7].0.hi()), (0.0, TAU));
        for pair in parts.windows(2) {
            assert_eq!(pair[0].0.hi(), pair[1].0.lo(), "without a gap");
        }
        for (range, cone) in &parts {
            assert!(cone.is_within(0.5));
            let tangent = circle.derivative(range.middle()).normalized().expect("regular");
            assert!(cone.axis().dist(tangent) < 1e-9);
        }
        // Ten on and forty back along a line, but for a billionth.
        let points = vec![Vec3::ZERO, Vec3::new(10.0, 1e-9, 0.0), Vec3::new(-30.0, 2e-9, 0.0)];
        let back = Curve::Nurbs(Arc::new(NurbsCurve::bezier(points).expect("regular")));
        assert!(back.parts_within_cone(0.0, 1.0, 0.5).is_none());
    }

    #[test]
    fn a_curve_repeats_over_its_period_and_a_curve_closed_only_over_its_knots_does_not() {
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            2.0,
        ));
        assert!(circle.repeats_over(TAU));
        assert!(!circle.repeats_over(PI) && !circle.repeats_over(TAU + 1e-6));
        // A clamped cubic from a point back to it: closed over its knots, beyond them along its end tangents.
        let closed = bezier([Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::ZERO]);
        assert!(closed.eval(0.0).coincides(closed.eval(1.0), 0.0));
        assert!(!closed.repeats_over(1.0));
        // The line once around a cylinder in its parameter plane carried into space: a circle, which repeats.
        let cylinder = Surface::Cylinder(crate::Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            3.0,
        ));
        let around = PCurve::Line2(crate::Line2::new(
            pm_numerics::Vec2::new(0.0, 1.0),
            pm_numerics::Vec2::new(1.0, 0.0),
        ));
        let wound = Curve::Surface(Arc::new(SurfaceCurve::new(cylinder, around)));
        assert!(wound.repeats_over(TAU) && !wound.repeats_over(PI));
    }

    #[test]
    fn separation_bounds_compare_corresponding_parameters_even_on_a_point() {
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let other = Curve::Line(Line::new(Vec3::Y, Vec3::X));
        for (a, b) in [(-1.0, 2.0), (1.0, 1.0)] {
            let bound = line
                .separations(&other, pm_numerics::Range::new(a, b), 0.0, 1)
                .next()
                .expect("one interval")
                .upper
                .expect("line bounds")
                .value();
            assert!((1.0..1.0 + 1e-14).contains(&bound));
        }
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let opposite = circle.reversed();
        let bound = circle
            .separations(&opposite, pm_numerics::Range::new(0.0, std::f64::consts::PI), 0.0, 1)
            .next()
            .expect("one interval")
            .upper
            .expect("circle bounds");
        assert!(bound.value() >= 4.0);
        let range = pm_numerics::Range::new(0.0, std::f64::consts::PI);
        let target = 1e-5;
        let parts = circle.separations(&circle, range, target, crate::FIT_MAX_SPANS);
        assert!(parts.len() > 1);
        let mut start = range.lo();
        for part in parts {
            assert_eq!(part.range.lo(), start);
            start = part.range.hi();
            assert!(part.upper.expect("the fourth derivative is bounded").value() <= target);
        }
        assert_eq!(start, range.hi());
        assert_eq!(circle.separations(&circle, range, target, 2).len(), 1);
    }

    #[test]
    fn a_curve_is_analytic_where_it_is_a_line_a_circle_or_an_ellipse() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let analytic = [
            Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            Curve::Circle(Circle::new(frame, 2.0)),
            Curve::Ellipse(Ellipse::new(frame, 3.0, 2.0)),
        ];
        assert!(analytic.iter().all(Curve::is_analytic));
        let spline = bezier([Vec3::ZERO, Vec3::X, Vec3::new(2.0, 1.0, 0.0), Vec3::new(3.0, 1.0, 0.0)]);
        assert!(!spline.is_analytic(), "a NURBS");
        let cylinder = Surface::Cylinder(crate::cylinder::Cylinder::new(frame, 2.0));
        let around = PCurve::Line2(crate::line2::Line2::new(pm_numerics::Vec2::ZERO, pm_numerics::Vec2::X));
        let on = Curve::Surface(Arc::new(SurfaceCurve::new(cylinder, around)));
        assert!(!on.is_analytic(), "a curve on a surface, even one that is a circle");
    }

    #[test]
    fn a_reversed_curve_is_the_curve_at_the_negated_parameter_with_the_opposite_tangent() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 1.0, 1.0), Vec3::X).expect("a frame");
        let cylinder = Surface::Cylinder(crate::cylinder::Cylinder::new(frame, 2.0));
        let on = PCurve::Sinusoid2(crate::sinusoid2::Sinusoid2::new(
            pm_numerics::Vec2::new(0.5, 1.0),
            0.7,
            0.3,
            -0.2,
        ));
        let curves = [
            Curve::Line(Line::new(Vec3::new(1.0, -1.0, 2.0), Vec3::Y)),
            Curve::Circle(Circle::new(frame, 2.0)),
            Curve::Ellipse(Ellipse::new(frame, 3.0, 1.5)),
            bezier([
                Vec3::ZERO,
                Vec3::new(1.0, 2.0, 0.0),
                Vec3::new(3.0, -1.0, 1.0),
                Vec3::new(4.0, 0.0, 2.0),
            ]),
            Curve::Surface(Arc::new(SurfaceCurve::new(cylinder, on))),
        ];
        for curve in &curves {
            let reversed = curve.reversed();
            assert_eq!(reversed.variant_name(), curve.variant_name());
            for i in 0..=8 {
                let t = 0.1 + 0.1 * f64::from(i);
                let (p, d) = (curve.eval(t), curve.derivative(t));
                let (q, e) = (reversed.eval(-t), reversed.derivative(-t));
                assert!(p.coincides(q, 1e-12), "{curve:?} at {t}: {p:?} {q:?}");
                assert!((d + e).length() < 1e-9, "{curve:?} at {t}: {d:?} {e:?}");
            }
        }
    }

    #[test]
    fn a_curve_lies_in_the_plane_of_its_frame_or_of_its_control_points_a_line_in_every_one() {
        assert_eq!(
            Curve::Line(Line::new(Vec3::ZERO, Vec3::X)).plane(1e-9),
            CurvePlane::Straight
        );
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Y, Vec3::Z).expect("not parallel");
        assert_eq!(
            Curve::Circle(Circle::new(frame, 2.0)).plane(1e-9),
            CurvePlane::In(Plane::new(frame))
        );
        let flat = bezier([
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 1.0),
            Vec3::new(2.0, 0.0, 2.0),
            Vec3::new(3.0, 1.0, 3.0),
        ]);
        let CurvePlane::In(plane) = flat.plane(1e-9) else {
            panic!("the control points lie in the plane x = z");
        };
        let normal = plane.frame().z();
        assert!(normal.cross(Vec3::new(1.0, 0.0, -1.0)).length() < 1e-12, "{normal:?}");
        let straight = bezier([Vec3::ZERO, Vec3::X, Vec3::X * 2.0, Vec3::X * 3.0]);
        assert_eq!(straight.plane(1e-9), CurvePlane::Straight);
        // A control point off the plane of the others by more than the tolerance, and by less.
        let lifted = |by: f64| bezier([Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, by), Vec3::Y]).plane(1e-6);
        assert_eq!(lifted(1e-3), CurvePlane::Spatial);
        assert!(matches!(lifted(1e-8), CurvePlane::In(_)));
    }

    #[test]
    fn a_curve_turns_about_the_normal_of_its_plane_or_the_axis_of_its_helix() {
        let line = Curve::Line(Line::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Y));
        let across = line
            .turning_axis(0.0, 2.0, 1e-9)
            .expect("a straight curve lies in a plane");
        assert!(
            (across.length() - 1.0).abs() < 1e-12 && across.dot(Vec3::Y).abs() < 1e-12,
            "{across:?}"
        );
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 1.0, 1.0), Vec3::X).expect("a frame");
        assert_eq!(
            Curve::Circle(Circle::new(frame, 2.0)).turning_axis(0.0, 1.0, 1e-9),
            Some(frame.z())
        );
        assert_eq!(
            Curve::Ellipse(Ellipse::new(frame, 3.0, 1.0)).turning_axis(0.0, 1.0, 1e-9),
            Some(frame.z())
        );
        let spatial = bezier([Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 1.0), Vec3::Y]);
        assert_eq!(spatial.turning_axis(0.0, 1.0, 1e-9), None);
        // On a cylinder: a helix turns about the axis; a curve that is no helix in space has no axis.
        let cylinder = Surface::Cylinder(crate::cylinder::Cylinder::new(frame, 2.0));
        let on = |pcurve: PCurve| Curve::Surface(Arc::new(SurfaceCurve::new(cylinder.clone(), pcurve)));
        let helix = on(PCurve::Line2(crate::line2::Line2::new(
            pm_numerics::Vec2::ZERO,
            pm_numerics::Vec2::new(1.0, 0.5),
        )));
        assert_eq!(helix.turning_axis(0.0, 3.0, 1e-9), Some(frame.z()));
        let wavy = on(PCurve::Sinusoid2(crate::sinusoid2::Sinusoid2::new(
            pm_numerics::Vec2::new(0.5, 1.0),
            0.7,
            0.3,
            -0.2,
        )));
        assert_eq!(wavy.turning_axis(0.0, 1.0, 1e-9), None);
        // On a plane: its normal, as for every curve in it.
        let plane = Surface::Plane(Plane::new(frame));
        let in_plane = Curve::Surface(Arc::new(SurfaceCurve::new(
            plane,
            PCurve::Line2(crate::line2::Line2::new(pm_numerics::Vec2::ZERO, pm_numerics::Vec2::X)),
        )));
        assert_eq!(in_plane.turning_axis(0.0, 1.0, 1e-9), Some(frame.z()));
    }

    /// Asserts that `image`, with the map (scale, shift) of [`Curve::projected_along`], is `curve` moved along
    /// `direction` onto `plane` at every parameter of [t0, t1] it is sampled at.
    fn assert_projection(curve: &Curve, (t0, t1): (f64, f64), direction: Vec3, plane: &Plane) {
        let (image, scale, shift) = curve.projected_along(direction, plane).expect("an exact image");
        for k in 0..=12 {
            let t = t0 + (t1 - t0) * f64::from(k) / 12.0;
            let p = curve.eval(t);
            let expected = p + direction * plane.distance_along(p, direction);
            let q = image.eval(scale * t + shift);
            assert!(
                q.dist(expected) < 1e-12,
                "{} at {t}: {q:?} against {expected:?}",
                curve.variant_name()
            );
            assert!(
                (q - plane.frame().origin()).dot(plane.frame().z()).abs() < 1e-12,
                "on the plane"
            );
        }
    }

    #[test]
    fn a_curve_moved_along_a_direction_onto_a_plane_is_its_affine_image_of_the_same_kind() {
        // The plane through (0, 0, 3) tilted about y, reached along z and along an oblique direction.
        let plane = Plane::new(Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::new(1.0, 0.0, 2.0), Vec3::Y).expect("frame"));
        let oblique = Vec3::new(0.0, 0.6, 0.8);
        let frame = Frame::new(Vec3::new(1.0, 2.0, 0.0), Vec3::Z, Vec3::new(1.0, 1.0, 0.0)).expect("frame");
        let line = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.6, 0.8, 0.0)));
        let circle = Curve::Circle(Circle::new(frame, 1.5));
        let ellipse = Curve::Ellipse(Ellipse::new(frame, 2.0, 0.5));
        let knots = crate::KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid");
        let points = vec![Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::new(3.0, 0.0, 0.0)];
        let nurbs = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ));
        for direction in [Vec3::Z, oblique] {
            assert_projection(&line, (-2.0, 3.0), direction, &plane);
            assert_projection(&circle, (0.0, TAU), direction, &plane);
            assert_projection(&ellipse, (1.0, 4.0), direction, &plane);
            assert_projection(&nurbs, (0.0, 1.0), direction, &plane);
        }
        // A line keeps the arc length as its parameter: the scale is the length of the image of its direction.
        let (_, scale, shift) = line.projected_along(Vec3::Z, &plane).expect("a line");
        assert!(
            (scale - pm_numerics::sqrt(0.36 + 0.64 + 0.36 / 4.0)).abs() < 1e-12 && shift == 0.0,
            "{scale}"
        );
        // A circle seen along its axis stays round: an ellipse of equal semi-axes.
        let flat = Plane::new(Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::X).expect("frame"));
        let (round, ..) = circle.projected_along(Vec3::Z, &flat).expect("a conic");
        let Curve::Ellipse(round) = round else {
            panic!("the image of a circle is an ellipse");
        };
        assert!((round.major() - 1.5).abs() < 1e-12 && (round.minor() - 1.5).abs() < 1e-12);
        let on = Curve::Surface(Arc::new(SurfaceCurve::new(
            Surface::Plane(flat),
            PCurve::Line2(crate::Line2::new(pm_numerics::Vec2::ZERO, pm_numerics::Vec2::X)),
        )));
        assert!(
            on.projected_along(oblique, &plane).is_none(),
            "a curve on a surface has no exact image"
        );
    }

    #[test]
    fn a_nurbs_curve_whose_image_folds_has_no_exact_image() {
        // A quadratic in the plane y = 0 that runs out and back in x: its tangent (4 (1 − 2t), 0, 2) lies along z at
        // t = 1/2, so its image on the plane z = 0 has no tangent there.
        let knots = crate::KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid");
        let points = vec![Vec3::ZERO, Vec3::new(2.0, 0.0, 1.0), Vec3::new(0.0, 0.0, 2.0)];
        let upright = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ));
        let ground = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"));
        assert!(upright.projected_along(Vec3::Z, &ground).is_none());
        // Along a direction that leaves the plane of the curve, the same curve has an image.
        let oblique = Vec3::new(0.0, 0.6, 0.8);
        assert_projection(&upright, (0.0, 1.0), oblique, &ground);
    }

    /// Two traces of one branch, the line along x on the planes z = 0 and y = 0 as data over [0, 1] and [1, 3] that
    /// meet at 1, the second one's curve on the first plane moved by `shift` in its parameter plane.
    fn two_traces(shift: pm_numerics::Vec2) -> (CurveContinuation, CurveContinuation) {
        use crate::DomainLimit::EndOfData;
        use crate::test_support::straight_data;
        use pm_numerics::Vec2;
        let trace = |range: (f64, f64), moved: Vec2| CurveContinuation {
            curve: Curve::Nurbs(Arc::new(straight_data(Vec3::ZERO, Vec3::X, range, [EndOfData; 2]))),
            pcurves: [
                PCurve::Nurbs2(Arc::new(straight_data(moved, Vec2::X, range, [EndOfData; 2]))),
                PCurve::Nurbs2(Arc::new(straight_data(Vec2::ZERO, Vec2::Y, range, [EndOfData; 2]))),
            ],
        };
        (trace((0.0, 1.0), Vec2::ZERO), trace((1.0, 3.0), shift))
    }

    #[test]
    fn a_trace_whose_curve_in_a_parameter_plane_lies_elsewhere_at_the_joint_does_not_continue_the_other() {
        // The same branch, its curves in both parameter planes on each other at the joint: it continues, and the
        // joined curves run on without a jump. The same with the curve in the first plane moved by a period of a
        // surface (2π in u): the same parameter line, the same point and 2-jet in space, but another curve in the
        // plane, which no join may take.
        let (behind, ahead) = two_traces(pm_numerics::Vec2::ZERO);
        assert!(behind.continues(&ahead, 1));
        assert!(ahead.continues(&behind, 0));
        let joined = behind.joined(&ahead, 1).expect("regular");
        for k in 0..=30 {
            let t = 3.0 * f64::from(k) / 30.0;
            let uv = crate::PCurveEval::eval(&joined.pcurves[0], t);
            assert!((uv - pm_numerics::Vec2::new(t, 0.0)).length() < 1e-12, "at {t}: {uv:?}");
        }
        let (behind, moved) = two_traces(pm_numerics::Vec2::new(TAU, 0.0));
        assert!(!behind.continues(&moved, 1));
        assert!(!moved.continues(&behind, 0));
    }

    #[test]
    fn a_trace_whose_curve_in_a_parameter_plane_lies_off_by_less_than_the_parameter_resolution_continues_the_other() {
        // The boundary of the rule against the general case above. At the joint the curve in the first plane is at
        // (1, 0): an offset of the size of the rounding (four ulp of 1) and one of half the parameter resolution of
        // each coordinate there still join; twice the resolution does not.
        use pm_numerics::{Vec2, parameter_resolution_at};
        let (in_u, in_v) = (parameter_resolution_at(1.0), parameter_resolution_at(0.0));
        let shifts = [
            Vec2::new(4.0 * f64::EPSILON, 0.0),
            Vec2::new(0.0, -4.0 * f64::EPSILON),
            Vec2::new(in_u / 2.0, 0.0),
            Vec2::new(0.0, -in_v / 2.0),
        ];
        for shift in shifts {
            let (behind, ahead) = two_traces(shift);
            assert!(behind.continues(&ahead, 1), "offset {shift:?}");
            assert!(ahead.continues(&behind, 0), "offset {shift:?}");
        }
        let (behind, apart) = two_traces(Vec2::new(2.0 * in_u, 0.0));
        assert!(!behind.continues(&apart, 1));
        assert!(!apart.continues(&behind, 0));
    }

    #[test]
    fn a_trace_moved_by_a_period_continues_the_other_once_laid_after_it() {
        // The second trace with its curve on the first plane moved by 2π: on a surface periodic by 2π in u (a
        // cylinder) it is laid back next to the first and then continues it, as the unmoved one does, with the same
        // curves up to the rounding of the move; on a plane, which has no period, it stays where it is and does not.
        let cylinder = Surface::Cylinder(crate::Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            1.0,
        ));
        let plane = Surface::Plane(crate::Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Y, Vec3::Z).expect("not parallel"),
        ));
        let (behind, moved) = two_traces(pm_numerics::Vec2::new(TAU, 0.0));
        let (_, ahead) = two_traces(pm_numerics::Vec2::ZERO);
        let laid = moved.laid_after(&behind, 1, [&cylinder, &plane]);
        assert!(behind.continues(&laid, 1));
        assert_eq!(laid.pcurves[1], ahead.pcurves[1]);
        for k in 0..=6 {
            let t = 1.0 + f64::from(k) / 3.0;
            let (p, q) = (
                crate::PCurveEval::eval(&laid.pcurves[0], t),
                crate::PCurveEval::eval(&ahead.pcurves[0], t),
            );
            assert!((p - q).length() < 1e-12, "at {t}: {p:?} against {q:?}");
        }
        let flat = moved.laid_after(&behind, 1, [&plane, &plane]);
        assert_eq!(flat, moved);
        assert!(!behind.continues(&flat, 1));
    }

    #[test]
    #[should_panic(expected = "a curve has the ends 0 and 1, got 2")]
    fn asking_whether_a_curve_continues_another_at_a_third_end_is_a_violated_precondition() {
        let (behind, ahead) = two_traces(pm_numerics::Vec2::ZERO);
        behind.continues(&ahead, 2);
    }

    /// The places at which [`the_enclosures_of_the_derivatives_hold_them_and_meet_them_on_a_quartic`] samples a range,
    /// its ends included.
    const ENCLOSURE_PLACES: usize = 33;

    /// The rounding allowed between a derivative as evaluated and its enclosure, relative to its size: some units in
    /// the last place of the evaluation, which the centred form does not add.
    const ENCLOSURE_SLACK: f64 = 1e-12;

    /// The enclosures of the derivatives of a curve hold them, with signs, over a range: on a line, a circle, an
    /// ellipse, a quartic polynomial t ↦ (t⁴, t, 0) as a NURBS curve of one piece and two rational curves within a
    /// piece, the fourth too (as the closed form gives it). On the quartic the centred form meets C‴ = 24 t exactly
    /// over [0, 0.1]: C‴(0.05) ± |C⁗| · 0.05 = [0, 2.4], so that a spread taken from the wrong order fails. Across
    /// the knot of a cubic, where its third derivative jumps, there are none. A curve on a torus, without a bound of
    /// the fifth order, has them through fourth order by signed composition.
    #[test]
    fn the_enclosures_of_the_derivatives_hold_them_and_meet_them_on_a_quartic() {
        let frame = Frame::new(Vec3::new(1.0, -0.5, 0.2), Vec3::new(0.2, -0.3, 1.0), Vec3::X).expect("a frame");
        let knots = Arc::new(
            crate::KnotVector::new(4, vec![0.0; 5].into_iter().chain([1.0; 5]).collect(), false).expect("knots"),
        );
        // t⁴ in the Bernstein basis of degree 4 is B₄, t is (0, ¼, ½, ¾, 1).
        let points = (0..=4)
            .map(|i| Vec3::new(if i == 4 { 1.0 } else { 0.0 }, i as f64 / 4.0, 0.0))
            .collect();
        let quartic = Curve::Nurbs(Arc::new(NurbsCurve::new(knots, points, Vec::new()).expect("a quartic")));
        let curves = [
            (
                Curve::Line(Line::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.6, 0.0, 0.8))),
                (-1.0, 2.0),
            ),
            (Curve::Circle(Circle::new(frame, 2.0)), (0.3, 1.1)),
            (Curve::Ellipse(Ellipse::new(frame, 3.0, 1.2)), (4.0, 4.6)),
            (quartic.clone(), (0.0, 0.1)),
            (quartic.clone(), (0.4, 0.9)),
            (rational_cubic(), (0.1, 0.3)),
            (rational_quarter(), (0.2, 0.7)),
        ];
        for (c, (t0, t1)) in curves {
            let e = c.derivative_enclosures(t0, t1).expect("bounds up to the fifth order");
            for i in 0..ENCLOSURE_PLACES {
                let t = t0 + (t1 - t0) * i as f64 / (ENCLOSURE_PLACES - 1) as f64;
                let d = c.derivatives(t, MAX_DERIVATIVE_ORDER);
                let values = [
                    d.at(1),
                    d.at(2),
                    d.at(3),
                    c.fourth_derivative(t).expect("a closed form"),
                ];
                for (k, value) in values.iter().enumerate() {
                    for (coordinate, range) in e[k].iter().enumerate() {
                        let x = value.component(coordinate);
                        let slack = ENCLOSURE_SLACK * (1.0 + value.length());
                        assert!(
                            range.lo() <= x + slack && x - slack <= range.hi(),
                            "{c:?} over [{t0}, {t1}]: order {} coordinate {coordinate} at {t}: {x} outside {range:?}",
                            k + 1
                        );
                    }
                }
            }
        }
        let third = quartic.derivative_enclosures(0.0, 0.1).expect("bounds of a quartic")[2][0];
        assert!(
            third.lo().abs() <= ENCLOSURE_SLACK && (third.hi() - 2.4).abs() <= ENCLOSURE_SLACK,
            "{third:?}"
        );
        let cubic_knots = Arc::new(
            crate::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("knots"),
        );
        let cubic_points = (0..5).map(|i| Vec3::new(i as f64, ((i * i) % 3) as f64, 0.0)).collect();
        let cubic = Curve::Nurbs(Arc::new(
            NurbsCurve::new(cubic_knots, cubic_points, Vec::new()).expect("a cubic"),
        ));
        assert_eq!(cubic.derivative_enclosures(0.4, 0.6), None);
        assert!(cubic.derivative_enclosures(0.1, 0.4).is_some());
        // A loxodrome on a torus as a curve on it, which bounds its derivatives up to the fourth order (from the
        // Taylor patches of the torus) but not the fifth. The fourth keeps the signs of the partials
        // along the line. The fifth remains the whole line.
        let torus = Surface::Torus(crate::Torus::new(frame, 5.0, 2.0));
        let line = PCurve::Line2(crate::Line2::new(
            pm_numerics::Vec2::new(0.3, -1.0),
            pm_numerics::Vec2::new(1.0, 0.5),
        ));
        let on = Curve::Surface(Arc::new(SurfaceCurve::new(torus, line)));
        let (t0, t1) = (0.2, 0.9);
        assert_eq!(on.fifth_derivative_bound(t0, t1), None);
        let e = on.derivative_enclosures(t0, t1).expect("bounds up to the fourth order");
        let b4 = on.derivative_bounds_to_fourth(t0, t1).expect("bounds")[3].value();
        assert!(e[3].iter().all(|r| r.largest_magnitude() <= b4));
        assert!(e[3][0].lo() > 0.0 && e[3][1].lo() > 0.0, "{:?}", e[3]);
        assert_eq!(e[4], [Range::ALL; 3]);
        for i in 0..ENCLOSURE_PLACES {
            let t = t0 + (t1 - t0) * i as f64 / (ENCLOSURE_PLACES - 1) as f64;
            let d = on.derivatives(t, MAX_DERIVATIVE_ORDER);
            // The product 2 cos(v) r(u) equals r(u+v) + r(u−v).
            // Those harmonics have speeds 3/2 and 1/2 in the tilted frame.
            let (u, v) = (0.3 + t, -1.0 + 0.5 * t);
            let fourth = frame.radial(u) * 5.0
                + frame.radial(u + v) * (81.0 / 16.0)
                + frame.radial(u - v) * (1.0 / 16.0)
                + frame.z() * (pm_numerics::sin(v) / 8.0);
            for (k, value) in [d.at(1), d.at(2), d.at(3), fourth].iter().enumerate() {
                for (coordinate, range) in e[k].iter().enumerate() {
                    let x = value.component(coordinate);
                    let slack = ENCLOSURE_SLACK * (1.0 + value.length());
                    assert!(
                        range.lo() <= x + slack && x - slack <= range.hi(),
                        "order {} at {t}: {x}",
                        k + 1
                    );
                }
            }
        }
    }

    #[test]
    fn a_curve_on_a_surface_is_carried_by_its_surface_and_others_by_none() {
        let frame = Frame::new(Vec3::new(1.0, 0.0, 2.0), Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(crate::Cylinder::new(frame, 2.0));
        let wave = PCurve::Line2(crate::Line2::new(
            pm_numerics::Vec2::new(0.3, -1.0),
            pm_numerics::Vec2::new(1.0, 0.5),
        ));
        let on = Curve::Surface(Arc::new(SurfaceCurve::new(cylinder.clone(), wave)));
        let carriers: Vec<Carrier<'_>> = on.carriers().collect();
        assert_eq!(carriers.len(), 1);
        for t in [0.0, 0.7, 1.9] {
            let uv = crate::PCurveEval::eval(&carriers[0].pcurve, t);
            let on_surface = crate::SurfaceEval::eval(carriers[0].surface, uv.x, uv.y);
            assert!(on_surface.dist(on.eval(t)) < 1e-6, "at {t}");
        }
        assert_eq!(on.carriers().next().map(|c| c.surface == &cylinder), Some(true));
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert_eq!(line.carriers().count(), 0);
        assert_eq!(Curve::Circle(Circle::new(frame, 1.0)).carriers().count(), 0);
    }

    #[test]
    fn only_a_curve_on_a_surface_borrows_the_bounds_of_its_derivatives() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let plane = Surface::Plane(crate::Plane::new(frame));
        let line2 = PCurve::Line2(crate::Line2::new(
            pm_numerics::Vec2::ZERO,
            pm_numerics::Vec2::new(1.0, 0.0),
        ));
        let on = Curve::Surface(Arc::new(SurfaceCurve::new(plane, line2)));
        let knots = crate::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots");
        let nurbs = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), vec![Vec3::ZERO, Vec3::X], Vec::new()).expect("regular"),
        ));
        // Every curve with its own bounds has Taylor pieces; the branch of an intersection is a NURBS curve and has
        // them.
        for curve in [
            Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            Curve::Circle(Circle::new(frame, 1.0)),
            Curve::Ellipse(crate::Ellipse::new(frame, 2.0, 1.0)),
            nurbs,
        ] {
            assert!(curve.has_own_derivative_bounds(), "{curve}");
            assert!(curve.approximate(0.0, 0.5).is_some(), "{curve}");
        }
        assert!(!on.has_own_derivative_bounds());
    }

    #[test]
    fn the_name_of_the_variant_is_its_identifier() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert_eq!(line.variant_name(), "Line");
        assert_eq!(Curve::Circle(Circle::new(frame, 1.0)).variant_name(), "Circle");
        let on = Curve::Surface(Arc::new(SurfaceCurve::new(
            Surface::Plane(crate::Plane::new(frame)),
            PCurve::Line2(crate::Line2::new(
                pm_numerics::Vec2::ZERO,
                pm_numerics::Vec2::new(1.0, 0.0),
            )),
        )));
        assert_eq!(on.variant_name(), "Surface");
        for curve in [&line, &on] {
            assert!(format!("{curve:?}").starts_with(curve.variant_name()));
        }
    }

    #[test]
    fn the_enum_forwards_to_the_variant() {
        let c = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Y));
        assert_eq!(c.eval(2.0), Vec3::new(1.0, 2.0, 0.0));
        assert_eq!(c.period(), None);
        assert_eq!(c.length(0.0, 3.0), Ok(3.0));
        assert_eq!(c.derivative_box(0.0, 3.0), Box3::from_point(Vec3::Y));
        assert!(std::mem::size_of::<Curve>() <= 128);
    }

    /// ½ ∫ C × C′ dt by quadrature, the general way, component by component.
    fn swept_by_quadrature(c: &Curve, t0: f64, t1: f64) -> Vec3 {
        let component = |k: usize| {
            let half_cross = |t: f64| c.eval(t).cross(c.derivative(t)).component(k) / 2.0;
            Quadrature::integrate(half_cross, t0, t1, 1e-12).expect("a smooth integrand")
        };
        Vec3::new(component(0), component(1), component(2))
    }

    #[test]
    fn the_area_vector_is_the_integral_of_the_general_way() {
        let tilted = Frame::new(
            Vec3::new(1.0, -2.0, 3.0),
            Vec3::new(1.0, 2.0, 2.0),
            Vec3::new(2.0, 1.0, -2.0),
        )
        .expect("not parallel");
        let flipped = Frame::from_axes(Vec3::new(4.0, 1.0, 0.0), Vec3::X, -Vec3::Y, -Vec3::Z);
        let curves = [
            (Curve::Line(Line::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Y)), -1.0, 4.0),
            (Curve::Circle(Circle::new(flipped, 2.0)), 0.3, 2.0),
            (Curve::Circle(Circle::new(tilted, 2.5)), -1.0, 4.0),
            (Curve::Ellipse(Ellipse::new(tilted, 3.0, 1.5)), 0.5, 5.0),
        ];
        for (curve, t0, t1) in curves {
            let closed = curve.area_vector(t0, t1).expect("a closed form");
            let general = swept_by_quadrature(&curve, t0, t1);
            assert!(closed.dist(general) < 1e-10, "{curve}: {closed:?} {general:?}");
        }
    }

    #[test]
    fn a_full_turn_sweeps_the_area_of_the_curve_wherever_the_origin_lies() {
        let frame = Frame::new(Vec3::new(5.0, -3.0, 2.0), Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.0)).area_vector(0.0, TAU);
        assert!(circle.expect("a closed form").dist(Vec3::Z * (PI * 4.0)) < 1e-14);
        let ellipse = Curve::Ellipse(Ellipse::new(frame, 3.0, 2.0)).area_vector(1.0, 1.0 + TAU);
        assert!(ellipse.expect("a closed form").dist(Vec3::Z * (PI * 6.0)) < 1e-13);
    }

    #[test]
    fn a_flat_arc_about_a_centre_far_away_sweeps_the_thin_segment_over_its_chord() {
        // Arcs over the chord from (−20, 0) to (20, 0), bent by the height h: between both lie 2/3 · 40 · h, for
        // h = 3·10⁻⁶ about a centre 6.7·10⁷ mm away. The chord runs through the origin and sweeps nothing.
        let half: f64 = 20.0;
        for height in [3e-6, 1e-4, 1e-2] {
            let radius = (half * half + height * height) / (2.0 * height);
            let frame = Frame::new(Vec3::new(0.0, height - radius, 0.0), Vec3::Z, Vec3::Y).expect("not parallel");
            let turn = asin(half / radius);
            let swept = Curve::Circle(Circle::new(frame, radius)).area_vector(-turn, turn);
            let expected = Vec3::Z * (half * height * 4.0 / 3.0);
            let error = swept.expect("a closed form").dist(expected);
            assert!(
                error < 1e-6 + 1e-6 * expected.z,
                "{height}: {swept:?} against {expected:?}"
            );
        }
    }

    /// A planar quintic Bézier, not rational, whose fourth derivative is not zero.
    fn quintic() -> Curve {
        let k = Arc::new(
            crate::KnotVector::new(
                5,
                vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
                false,
            )
            .expect("valid knots"),
        );
        let points = vec![
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(2.0, -1.0, 0.0),
            Vec3::new(3.0, 2.0, 0.0),
            Vec3::new(4.0, 0.5, 0.0),
            Vec3::new(5.0, 1.0, 0.0),
        ];
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(k, points, Vec::new()).expect("a regular quintic"),
        ))
    }

    /// A rational cubic of two pieces in the plane z = 0 with weights far from 1, its knot at 0.5.
    fn rational_cubic() -> Curve {
        let k = Arc::new(
            crate::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots"),
        );
        let points = vec![
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(2.0, 1.5, 0.0),
            Vec3::new(3.0, 1.0, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
        ];
        let weights = vec![1.0, 0.6, 1.8, 0.9, 1.2];
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(k, points, weights).expect("a regular rational cubic"),
        ))
    }

    /// The quarter of the circle of radius 2 about the origin in the plane z = 0 from (2, 0, 0) to (0, 2, 0), as a
    /// rational quadratic.
    fn rational_quarter() -> Curve {
        let k = Arc::new(crate::KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ];
        let weights = vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0];
        Curve::Nurbs(Arc::new(NurbsCurve::new(k, points, weights).expect("a regular arc")))
    }

    fn tilted_ellipse() -> Curve {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 0.0), Vec3::Z, Vec3::new(1.0, 1.0, 0.0)).expect("not parallel");
        Curve::Ellipse(Ellipse::new(frame, 3.0, 1.5))
    }

    #[test]
    fn the_arc_length_and_its_derivatives_match_the_length_and_differences() {
        const H: f64 = 1e-5;
        for (curve, t0, t) in [
            (tilted_ellipse(), 0.4, 1.7),
            (tilted_ellipse(), 0.4, -0.8),
            (quintic(), 0.2, 0.7),
        ] {
            let [s, s1, s2, s3] = curve.arc_length_from(t0, t, 3).expect("converges");
            let length = curve.length(t0.min(t), t0.max(t)).expect("converges");
            assert!((s.abs() - length).abs() < 1e-12 && (s > 0.0) == (t > t0));
            let at = |x: f64| curve.arc_length_from(t0, x, 3).expect("converges");
            assert!((s1 - (at(t + H)[0] - at(t - H)[0]) / (2.0 * H)).abs() < 1e-6);
            assert!((s2 - (at(t + H)[1] - at(t - H)[1]) / (2.0 * H)).abs() < 1e-6);
            assert!((s3 - (at(t + H)[2] - at(t - H)[2]) / (2.0 * H)).abs() < 1e-5);
        }
        // Lower orders leave the slots above them 0, and the length alone needs no derivative.
        let [_, _, s2, s3] = tilted_ellipse().arc_length_from(0.0, 1.0, 1).expect("converges");
        assert_eq!((s2, s3), (0.0, 0.0));
    }

    #[test]
    fn a_share_of_the_length_divides_the_curve_by_length() {
        for (curve, t0, t1) in [(tilted_ellipse(), 0.4, 2.9), (quintic(), 0.1, 0.9)] {
            let whole = curve.length(t0, t1).expect("converges");
            for share in [0.0, 0.25, 0.5, 0.8, 1.0] {
                let t = curve.at_length_share(t0, t1, share).expect("converges");
                assert!((t0..=t1).contains(&t));
                let part = curve.length(t0, t).expect("converges");
                assert!(
                    (part - share * whole).abs() < 2.0 * MODEL_SPACING,
                    "{share}: {part} of {whole}"
                );
            }
        }
    }

    #[test]
    fn a_share_of_a_measured_range_is_that_of_the_range_to_the_last_digit() {
        // Four spans, so that a place lies behind some whose lengths are taken off.
        let spans = [0.0, 0.0, 0.0, 0.0, 0.2, 0.5, 0.7, 1.0, 1.0, 1.0, 1.0].to_vec();
        let knots = Arc::new(crate::KnotVector::new(3, spans, false).expect("valid knots"));
        let heights = [0.0, 3.0, -1.0, 4.0, 0.5, 2.0, 1.0];
        let points = heights
            .into_iter()
            .enumerate()
            .map(|(k, y)| Vec3::new(2.0 * k as f64, y, 0.0));
        let wave = NurbsCurve::new(knots, points.collect(), vec![1.0; heights.len()]).expect("regular");
        let wave = Curve::Nurbs(Arc::new(wave));
        assert_eq!(wave.spans(0.1, 0.9).len(), 5);
        let upright = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(upright, 2.0));
        for (curve, t0, t1) in [(wave, 0.1, 0.9), (tilted_ellipse(), 0.4, 2.9), (circle, 0.4, 2.9)] {
            let measured = curve.span_lengths(t0, t1).expect("converges");
            assert_eq!(measured.total(), curve.length(t0, t1).expect("converges"));
            for k in 0..=40 {
                let share = f64::from(k) / 40.0;
                assert_eq!(
                    curve.at_length_share_of(&measured, share),
                    curve.at_length_share(t0, t1, share),
                    "{share}"
                );
            }
        }
    }

    #[test]
    fn a_place_by_its_length_is_as_exact_as_asked_also_where_the_curve_is_slow() {
        // In its middle the curve turns round on a short way, where it is about a hundred thousand times slower than at
        // its ends: a step of Newton from there leads nowhere.
        let height = 1e-3;
        let turn = NurbsCurve::bezier(vec![
            Vec3::ZERO,
            Vec3::new(100.0, 100.0, height),
            Vec3::new(0.0, 100.0, -height),
            Vec3::new(100.0, 0.0, 0.0),
        ]);
        let turn = Curve::Nurbs(Arc::new(turn.expect("regular")));
        for (curve, t0, t1) in [(tilted_ellipse(), 0.4, 2.9), (quintic(), 0.1, 0.9), (turn, 0.0, 1.0)] {
            let whole = curve.length(t0, t1).expect("converges");
            for share in [0.0, 1e-9, 0.25, 0.499_999_99, 0.5, 0.500_01, 0.8, 1.0] {
                let t = curve
                    .at_length(t0, t1, share * whole, MODEL_SPACING)
                    .expect("converges");
                assert!((t0..=t1).contains(&t));
                let part = curve.arc_length_from(t0, t, 0).expect("converges")[0];
                assert!((part - share * whole).abs() < 2.0 * MODEL_SPACING, "{share}: {part}");
            }
        }
    }

    #[test]
    fn the_closed_form_of_a_place_by_its_length_is_the_searched_one() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Y, Vec3::Z).expect("not parallel");
        let line = Curve::Line(Line::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.6, 0.0, 0.8)));
        for (curve, t0, t1) in [(Curve::Circle(Circle::new(frame, 7.0)), -1.0, 4.5), (line, -3.0, 11.0)] {
            let whole = curve.length(t0, t1).expect("closed form");
            for length in [0.0, 1.5, 0.5 * whole, whole] {
                let closed = curve.at_length(t0, t1, length, MODEL_SPACING).expect("closed form");
                let searched = curve.at_length_searched(t0, t1, length, MODEL_SPACING);
                assert!(
                    (closed - searched.expect("converges")).abs() < MODEL_SPACING,
                    "{length}"
                );
            }
        }
    }

    #[test]
    fn the_closed_form_of_a_share_is_the_searched_one() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Y, Vec3::Z).expect("not parallel");
        let line = Curve::Line(Line::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.6, 0.0, 0.8)));
        for (curve, t0, t1) in [(Curve::Circle(Circle::new(frame, 7.0)), -1.0, 4.5), (line, -3.0, 11.0)] {
            for share in [0.0, 0.3, 0.5, 1.0] {
                let closed = curve.at_length_share(t0, t1, share).expect("closed form");
                let searched = curve.at_length_share_searched(t0, t1, share).expect("converges");
                assert!(
                    curve.eval(closed).dist(curve.eval(searched)) < 2.0 * MODEL_SPACING,
                    "{share}"
                );
            }
        }
    }

    #[test]
    fn the_share_at_a_parameter_is_the_inverse_of_the_parameter_at_a_share() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Y, Vec3::Z).expect("not parallel");
        let line = Curve::Line(Line::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.6, 0.0, 0.8)));
        let closed = [(Curve::Circle(Circle::new(frame, 7.0)), -1.0, 4.5), (line, -3.0, 11.0)];
        for (curve, t0, t1) in closed
            .into_iter()
            .chain([(tilted_ellipse(), 0.2, 2.9), (quintic(), 0.1, 0.8)])
        {
            // The ends exactly, so that pieces that meet there agree.
            assert_eq!(curve.length_share(t0, t1, t0).expect("converges"), 0.0);
            assert_eq!(curve.length_share(t0, t1, t1).expect("converges"), 1.0);
            for share in [0.3, 0.5, 0.85] {
                let t = curve.at_length_share(t0, t1, share).expect("converges");
                let back = curve.length_share(t0, t1, t).expect("converges");
                let length = curve.length(t0, t1).expect("converges");
                assert!(
                    (back - share).abs() * length < LINEAR_RESOLUTION,
                    "{curve} at {share}: {back}"
                );
                // The special case of a line and a circle against the general one.
                let measured = curve.length_share_measured(t0, t1, t).expect("converges");
                assert!(
                    (measured - back).abs() * length < LINEAR_RESOLUTION,
                    "{curve} at {share}"
                );
            }
            // Before the range the share is negative.
            let before = t0 - (t1 - t0) / 10.0;
            assert!(curve.length_share(t0, t1, before).expect("converges") < 0.0, "{curve}");
        }
    }

    #[test]
    fn a_share_beyond_the_data_of_a_curve_is_measured_along_its_continuation() {
        // Data over [0, 10] along x at unit speed, which a continuation carries on over [−20, 25].
        let (_, _, edge, continuation) = crate::test_support::blend_fixtures::box_edge_as_data((-20.0, 25.0));
        let share = |t: f64| edge.length_share_continued(Some(&*continuation), (0.0, 10.0), t);
        for (t, expected) in [(4.0, 0.4), (15.0, 1.5), (-5.0, -0.5), (25.0, 2.5)] {
            let found = share(t).expect("the continuation reaches it");
            assert!((found - expected).abs() < 1e-12, "{t}: {found}");
        }
        // The ends exactly; a rounding beyond the data is their end.
        assert_eq!((share(0.0), share(10.0)), (Some(0.0), Some(1.0)));
        assert!((share(10.0 + 1e-12).expect("the end") - 1.0).abs() < 1e-11);
        // Beyond the continuation, and beyond the data without one, the curve has ended.
        assert_eq!((share(26.0), share(-21.0)), (None, None));
        assert_eq!(edge.length_share_continued(None, (0.0, 10.0), 15.0), None);
        // A curve that goes on by itself has the same share as without a continuation.
        let ellipse = tilted_ellipse();
        for t in [0.1, 0.2, 1.4, 2.9, 3.3] {
            assert_eq!(
                ellipse.length_share_continued(None, (0.2, 2.9), t),
                Some(ellipse.length_share(0.2, 2.9, t).expect("converges"))
            );
        }
    }

    #[test]
    #[should_panic(expected = "a share of a length lies in [0, 1]")]
    fn a_share_beyond_the_range_is_a_bug() {
        let _ = tilted_ellipse().at_length_share(0.0, 1.0, 1.5);
    }

    #[test]
    fn the_fourth_derivative_is_the_difference_of_the_third() {
        const H: f64 = 1e-5;
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::Y, Vec3::Z, Vec3::X).expect("a frame"),
            2.0,
        ));
        for curve in [
            line,
            circle,
            tilted_ellipse(),
            quintic(),
            rational_cubic(),
            rational_quarter(),
        ] {
            for t in [0.3, 0.65] {
                let third = |x: f64| curve.derivatives(x, 3).at(3);
                let difference = (third(t + H) - third(t - H)) * (0.5 / H);
                let fourth = curve.fourth_derivative(t).expect("a closed form");
                assert!(
                    fourth.dist(difference) < 1e-5 * (1.0 + fourth.length()),
                    "{curve} at {t}"
                );
            }
        }
        // Beyond its range a NURBS curve continues as a cubic, a rational one too.
        assert_eq!(quintic().fourth_derivative(1.5), Some(Vec3::ZERO));
        assert_eq!(rational_cubic().fourth_derivative(-0.5), Some(Vec3::ZERO));
    }

    #[test]
    fn the_higher_derivatives_of_a_rational_curve_with_unit_weights_are_those_of_the_polynomial() {
        // The quotient rule with w = 1 and its derivatives 0 against the hodographs of the curve that is not rational.
        let Curve::Nurbs(polynomial) = quintic() else {
            unreachable!("the quintic is a NURBS curve")
        };
        let unit = NurbsCurve::new(
            polynomial.knots().clone(),
            polynomial.points().to_vec(),
            vec![1.0; polynomial.points().len()],
        )
        .expect("the same curve with unit weights");
        let rational = Curve::Nurbs(Arc::new(unit));
        let curve = Curve::Nurbs(polynomial);
        for t in [0.0, 0.2, 0.5, 0.9, 1.0, 1.5] {
            for (found, expected) in [
                (rational.fourth_derivative(t), curve.fourth_derivative(t)),
                (rational.fifth_derivative(t), curve.fifth_derivative(t)),
            ] {
                let (found, expected) = (found.expect("a closed form"), expected.expect("a closed form"));
                assert!(found.dist(expected) < 1e-9 * (1.0 + expected.length()), "at {t}");
            }
        }
    }

    #[test]
    fn a_rational_curve_has_its_higher_derivatives() {
        // Every NURBS curve has them, rational or not; a curve on a surface without them has none.
        assert!(rational_cubic().has_higher_derivatives() && quintic().has_higher_derivatives());
    }

    #[test]
    fn the_fifth_derivative_is_the_difference_of_the_fourth_and_missing_where_the_fourth_is() {
        const H: f64 = 1e-5;
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::Y, Vec3::Z, Vec3::X).expect("a frame"),
            2.0,
        ));
        for curve in [
            line,
            circle,
            tilted_ellipse(),
            quintic(),
            rational_cubic(),
            rational_quarter(),
        ] {
            for t in [0.3, 0.65] {
                let fourth = |x: f64| curve.fourth_derivative(x).expect("a closed form");
                let difference = (fourth(t + H) - fourth(t - H)) * (0.5 / H);
                let fifth = curve.fifth_derivative(t).expect("a closed form");
                assert!(fifth.dist(difference) < 1e-5 * (1.0 + fifth.length()), "{curve} at {t}");
            }
        }
        assert_eq!(quintic().fifth_derivative(1.5), Some(Vec3::ZERO));
        // A curve on an offset has neither in closed form.
        let on_offset = Curve::Surface(Arc::new(crate::SurfaceCurve::new(
            crate::test_support::offset_cylinder(),
            crate::PCurve::Line2(crate::Line2::new(
                pm_numerics::Vec2::ZERO,
                pm_numerics::Vec2::new(1.0, 0.0),
            )),
        )));
        assert_eq!(
            (on_offset.fourth_derivative(0.5), on_offset.fifth_derivative(0.5)),
            (None, None)
        );
    }

    #[test]
    fn the_curvature_range_holds_the_sampled_curvatures_and_shrinks() {
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::Y, -Vec3::Z, Vec3::X).expect("a frame"),
            2.0,
        ));
        for curve in [tilted_ellipse(), quintic(), circle] {
            let kappa = |t: f64| {
                let d = curve.derivatives(t, 2);
                d.at(1).cross(d.at(2)).dot(Vec3::Z) / (d.at(1).length() * d.at(1).length() * d.at(1).length())
            };
            for (t0, t1) in [(0.1, 0.9), (0.4, 0.45)] {
                let r = curve.signed_curvature_range(t0, t1, Vec3::Z).expect("a bound");
                for i in 0..=20 {
                    let k = kappa(t0 + (t1 - t0) * f64::from(i) / 20.0);
                    assert!(r.lo() - 1e-12 <= k && k <= r.hi() + 1e-12, "{curve}: {k} outside {r:?}");
                }
            }
            let wide = curve.signed_curvature_range(0.1, 0.9, Vec3::Z).expect("a bound");
            let narrow = curve.signed_curvature_range(0.4, 0.45, Vec3::Z).expect("a bound");
            assert!(narrow.hi() - narrow.lo() <= wide.hi() - wide.lo());
        }
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert_eq!(line.signed_curvature_range(0.0, 1.0, Vec3::Z), Some(Range::point(0.0)));
    }

    #[test]
    fn the_unsigned_curvature_range_holds_the_sampled_curvatures_in_a_plane_and_in_none() {
        let spatial = {
            let k = Arc::new(
                crate::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false)
                    .expect("valid knots"),
            );
            let points = vec![
                Vec3::ZERO,
                Vec3::new(1.0, 1.0, 0.5),
                Vec3::new(2.0, -1.0, 2.0),
                Vec3::new(3.0, 2.0, -1.0),
                Vec3::new(4.0, 0.5, 1.0),
            ];
            Curve::Nurbs(Arc::new(
                NurbsCurve::new(k, points, Vec::new()).expect("a regular cubic"),
            ))
        };
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::Y, Vec3::new(1.0, -1.0, 2.0), Vec3::X).expect("a frame"),
            2.0,
        ));
        // Over ranges with and without an end of the major axis of the ellipse (at t = 0 and π).
        for curve in [tilted_ellipse(), quintic(), circle, spatial] {
            let kappa = |t: f64| {
                let d = curve.derivatives(t, 2);
                let speed = d.at(1).length();
                d.at(1).cross(d.at(2)).length() / (speed * speed * speed)
            };
            for (t0, t1) in [(0.1, 0.9), (0.4, 0.45), (0.0, 0.3)] {
                let r = curve.curvature_range(t0, t1).expect("a bound");
                for i in 0..=20 {
                    let k = kappa(t0 + (t1 - t0) * f64::from(i) / 20.0);
                    assert!(r.lo() - 1e-12 <= k && k <= r.hi() + 1e-12, "{curve}: {k} outside {r:?}");
                }
            }
        }
        // In a plane the magnitude of the signed range, exact on the conics: the ellipse with the half axes 3 and 1.5
        // is most curved at the end of its major axis, 3 / 1.5² = 4/3.
        let ellipse = tilted_ellipse().curvature_range(-0.1, 0.1).expect("a closed form");
        assert!((ellipse.hi() - 3.0 / (1.5 * 1.5)).abs() < 1e-12);
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert_eq!(line.curvature_range(0.0, 1.0), Some(Range::point(0.0)));
    }

    #[test]
    fn the_curvature_range_of_a_rational_curve_holds_the_sampled_curvatures_and_shrinks_to_them() {
        // The centred enclosures of C′ and C″ over a range: they hold the curvature of the rational cubic, across its
        // knot too, and shrink with the range; on the quarter circle of radius 2 they close in on its curvature 1/2.
        let curve = rational_cubic();
        let kappa = |t: f64| {
            let d = curve.derivatives(t, 2);
            d.at(1).cross(d.at(2)).dot(Vec3::Z) / (d.at(1).length() * d.at(1).length() * d.at(1).length())
        };
        let mut widths = Vec::new();
        for (t0, t1) in [(0.4, 0.6), (0.45, 0.55), (0.48, 0.52), (0.1, 0.15)] {
            let r = curve
                .signed_curvature_range(t0, t1, Vec3::Z)
                .expect("a bound over a short range");
            for i in 0..=20 {
                let k = kappa(t0 + (t1 - t0) * f64::from(i) / 20.0);
                assert!(
                    r.lo() - 1e-12 <= k && k <= r.hi() + 1e-12,
                    "{k} outside {r:?} over [{t0}, {t1}]"
                );
            }
            widths.push(r.hi() - r.lo());
        }
        assert!(widths[1] < widths[0] && widths[2] < widths[1], "{widths:?}");
        let quarter = rational_quarter();
        let wide = quarter.signed_curvature_range(0.3, 0.7, Vec3::Z).expect("a bound");
        let narrow = quarter.signed_curvature_range(0.49, 0.51, Vec3::Z).expect("a bound");
        assert!(wide.lo() <= 0.5 && 0.5 <= wide.hi() && narrow.lo() <= 0.5 && 0.5 <= narrow.hi());
        assert!(
            narrow.hi() - narrow.lo() < 0.1 * (wide.hi() - wide.lo()),
            "{narrow:?} against {wide:?}"
        );
    }

    #[test]
    fn the_derivative_box_of_a_rational_curve_holds_the_derivatives_and_leaves_the_origin_over_a_short_range() {
        // The general box from the tangent cone holds the origin; met with the centred enclosure of C′ it leaves it
        // where the range is short, and it still holds every derivative, across the knot too.
        let curve = rational_cubic();
        for (t0, t1) in [(0.0, 1.0), (0.4, 0.6), (0.1, 0.12)] {
            let b = curve.derivative_box(t0, t1);
            for i in 0..=40 {
                let d = curve.derivative(t0 + (t1 - t0) * f64::from(i) / 40.0);
                assert!(b.expanded(1e-12).contains(d), "{d:?} outside {b:?} over [{t0}, {t1}]");
            }
        }
        for (t0, t1) in [(0.45, 0.55), (0.1, 0.12)] {
            assert!(!curve.derivative_box(t0, t1).contains(Vec3::ZERO), "over [{t0}, {t1}]");
        }
    }

    #[test]
    fn a_curve_without_a_closed_form_has_no_area_vector() {
        let k = std::sync::Arc::new(crate::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let rational = NurbsCurve::new(k, vec![Vec3::ZERO, Vec3::X], vec![1.0, 2.0]).expect("a regular segment");
        assert_eq!(Curve::Nurbs(Arc::new(rational)).area_vector(0.0, 1.0), None);
    }

    #[test]
    fn the_area_vector_of_a_spline_without_weights_is_the_integral_of_the_general_way() {
        // The quintic Bézier and a cubic spline over several knots, also beyond the range of the cubic, where its
        // extension runs on: the closed form per span against the adaptive quadrature over the whole range.
        let cubic = crate::CubicEnds::Open([None, Some(Vec3::new(1.0, 4.0, -1.0))]);
        let values = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(3.0, 1.0, 1.0),
            Vec3::new(5.0, -2.0, 0.5),
            Vec3::new(8.0, 0.0, 2.0),
        ];
        let spline = NurbsCurve::interpolating(&[0.0, 0.2, 0.7, 1.0], &values, cubic).expect("regular");
        let curves = [
            (quintic(), 0.1, 0.9),
            (Curve::Nurbs(Arc::new(spline.clone())), 0.0, 1.0),
            (Curve::Nurbs(Arc::new(spline)), -0.5, 1.8),
        ];
        for (curve, t0, t1) in curves {
            let closed = curve.area_vector(t0, t1).expect("a closed form");
            let general = swept_by_quadrature(&curve, t0, t1);
            assert!(closed.dist(general) < 1e-10, "{curve}: {closed:?} {general:?}");
        }
    }

    #[test]
    fn the_description_names_the_type_and_its_sizes() {
        let frame = crate::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        assert_eq!(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)).to_string(), "line");
        assert_eq!(
            Curve::Ellipse(Ellipse::new(frame, 5.0, 1.5)).to_string(),
            "ellipse a=5 b=1.5"
        );
    }

    #[test]
    #[should_panic(expected = "rigid motions only")]
    fn a_curve_is_not_scaled() {
        let k = std::sync::Arc::new(crate::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let nurbs = NurbsCurve::new(k, vec![Vec3::ZERO, Vec3::X], Vec::new()).expect("a regular segment");
        Curve::Nurbs(Arc::new(nurbs)).transformed(&Transform::from_scale(2.0));
    }

    #[test]
    fn a_curve_is_given_over_its_whole_data_and_tells_why_it_ends() {
        // Nothing ends a circle, nor a cubic that runs on beyond its knots; the data of a bounded one end at both.
        let circle = Curve::Circle(Circle::new(Frame::WORLD, 2.0));
        let whole = circle.given();
        assert_eq!((whole.start, whole.end), (None, None));
        let knots =
            crate::knots::KnotVector::new(3, vec![1.0, 1.0, 1.0, 1.0, 4.0, 4.0, 4.0, 4.0], false).expect("a cubic");
        let points = [(0.0, 0.0), (1.0, 2.0), (3.0, 2.0), (4.0, 0.0)];
        let cubic = NurbsCurve::new(
            Arc::new(knots.clone()),
            points.map(|(x, y)| Vec3::new(x, y, 0.0)).to_vec(),
            Vec::new(),
        )
        .expect("a cubic");
        let open = Curve::Nurbs(Arc::new(cubic.clone())).given();
        assert_eq!((open.start, open.end), (None, None));
        let given = Curve::Nurbs(Arc::new(cubic.bounded([DomainLimit::EndOfData; 2]))).given();
        assert_eq!(given.range, Some(Range::new(1.0, 4.0)));
        assert_eq!(
            (given.start, given.end),
            (Some(DomainLimit::EndOfData), Some(DomainLimit::EndOfData))
        );
        // On a plane, which has no end, the data of the curve in its parameter plane still end.
        let flat = NurbsCurve2::new(
            Arc::new(knots),
            points.map(|(x, y)| pm_numerics::Vec2::new(x, y)).to_vec(),
            Vec::new(),
        )
        .expect("a cubic")
        .bounded([DomainLimit::EndOfData; 2]);
        let on = SurfaceCurve::new(Surface::Plane(Plane::new(Frame::WORLD)), PCurve::Nurbs2(Arc::new(flat)));
        let given = Curve::Surface(Arc::new(on)).given();
        assert_eq!(given.range, Some(Range::new(1.0, 4.0)));
        assert_eq!(
            (given.start, given.end),
            (Some(DomainLimit::EndOfData), Some(DomainLimit::EndOfData))
        );
    }

    #[test]
    fn the_derivative_is_the_first_of_the_derivatives() {
        let frame = crate::Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let c = Curve::Ellipse(Ellipse::new(frame, 5.0, 1.5));
        assert_eq!(c.derivative(0.4), c.derivatives(0.4, 2).at(1));
        assert_eq!(Curve::Line(Line::new(Vec3::ZERO, Vec3::Y)).derivative(7.0), Vec3::Y);
    }
}
