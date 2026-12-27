//! The enum of all curves in the parameter plane; it forwards every method of [`PCurveEval`] to its variant with one
//! `match`.

use std::cmp::Ordering;
use std::fmt;
use std::sync::Arc;

use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, Range, UpperBound, Vec2, Vec3, compare_exact, compare_with_tolerance,
    equal_exact, larger_exact, same_parameter,
};

use crate::bernstein::Segment;
use crate::circle::Circle;
use crate::circle2::Circle2;
use crate::curve::Curve;
use crate::derivatives::{MAX_DERIVATIVE_ORDER, NEXT_DERIVATIVE_ORDER, PCurveDerivatives};
use crate::domain::CurveDomain;
use crate::domain::ParameterAxis;
use crate::ellipse::Ellipse;
use crate::ellipse2::Ellipse2;
use crate::eval::{PCurveEval, SurfaceEval};
use crate::frame::Frame;
use crate::frame::Frame2;
use crate::line::Line;
use crate::line2::Line2;
use crate::nurbs::{NurbsCurve2, Reach, TRANSITION_DEGREE};
use crate::periodic::covers_period;
use crate::sinusoid2::Sinusoid2;
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;

/// A curve in the parameter plane of a surface. Only the variants of the types that exist are present.
///
/// Invariant: those of the variant. Cloning is cheap.
///
/// # Cost
/// 72 bytes (the largest variant plus the tag).
#[derive(Clone, Debug)]
pub enum PCurve {
    /// A line.
    Line2(Line2),
    /// A circle.
    Circle2(Circle2),
    /// An ellipse.
    Ellipse2(Ellipse2),
    /// A sinusoid: an oblique plane section of a cylinder.
    Sinusoid2(Sinusoid2),
    /// A NURBS curve, shared.
    Nurbs2(std::sync::Arc<NurbsCurve2>),
}

/// Equal values. Two handles of one shared definition are equal without a comparison of its data.
impl PartialEq for PCurve {
    fn eq(&self, other: &PCurve) -> bool {
        match (self, other) {
            (PCurve::Line2(a), PCurve::Line2(b)) => a == b,
            (PCurve::Circle2(a), PCurve::Circle2(b)) => a == b,
            (PCurve::Ellipse2(a), PCurve::Ellipse2(b)) => a == b,
            (PCurve::Sinusoid2(a), PCurve::Sinusoid2(b)) => a == b,
            (PCurve::Nurbs2(a), PCurve::Nurbs2(b)) => Arc::ptr_eq(a, b) || a == b,
            _ => false,
        }
    }
}

/// Forwards a method to the variant.
macro_rules! each {
    ($self:expr, $c:ident => $body:expr) => {
        match $self {
            PCurve::Line2($c) => $body,
            PCurve::Circle2($c) => $body,
            PCurve::Ellipse2($c) => $body,
            PCurve::Sinusoid2($c) => $body,
            PCurve::Nurbs2($c) => $body,
        }
    };
}

impl PCurveEval for PCurve {
    fn eval(&self, t: f64) -> Vec2 {
        each!(self, c => c.eval(t))
    }

    fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives {
        each!(self, c => c.derivatives(t, order))
    }

    fn period(&self) -> Option<f64> {
        each!(self, c => c.period())
    }

    fn repeat(&self) -> Option<f64> {
        each!(self, c => c.repeat())
    }

    fn repeat_shift(&self) -> Option<Vec2> {
        each!(self, c => c.repeat_shift())
    }

    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<Vec2> {
        each!(self, c => c.derivative_bound(t0, t1))
    }

    fn second_derivative_bound(&self) -> Option<Vec2> {
        each!(self, c => c.second_derivative_bound())
    }

    fn derivative_bounds_to_fourth(&self, t0: f64, t1: f64) -> Option<[Vec2; 4]> {
        each!(self, c => c.derivative_bounds_to_fourth(t0, t1))
    }

    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        each!(self, c => c.domain(t0, t1))
    }

    fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        each!(self, c => c.bounding_box(t0, t1))
    }

    fn reached_box(&self, t0: f64, t1: f64) -> Box2 {
        each!(self, c => c.reached_box(t0, t1))
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        each!(self, c => c.spans(t0, t1))
    }

    fn span_at(&self, t: f64) -> (f64, f64) {
        each!(self, c => c.span_at(t))
    }

    fn span_boxes(&self, t0: f64, t1: f64) -> (Vec<f64>, Vec<Box2>) {
        each!(self, c => c.span_boxes(t0, t1))
    }

    fn shifted(&self, d: Vec2) -> PCurve {
        each!(self, c => c.shifted(d))
    }

    fn held_range(&self) -> Range {
        each!(self, c => c.held_range())
    }
}

/// The pieces of a NURBS curve over [t0, t1] for [`PCurve::bernstein_pieces`]. A range of a whole period or more of a
/// closed curve is visited by the curve as the one period of its knots, which holds all of the curve but is not the
/// range asked for; it is halved until each part is shorter than the period, except for the period of the knots itself.
fn nurbs_pieces(nurbs: &NurbsCurve2, t0: f64, t1: f64, visit: &mut impl FnMut(&Segment<Vec2>, Vec2)) -> bool {
    if let Some(period) = nurbs.period() {
        let (first, _) = nurbs.knots().range();
        let is_period = equal_exact(
            &(t0, t1),
            &(first, first + period),
            "the range asked for against the period of the knots: the same numbers where it is that period",
        );
        if covers_period(t0, t1, period) && !is_period {
            let middle = t0 + (t1 - t0) / 2.0;
            return nurbs_pieces(nurbs, t0, middle, visit) && nurbs_pieces(nurbs, middle, t1, visit);
        }
    }
    nurbs.moved_pieces(t0, t1, |piece, (a, b), shift, turned| {
        if equal_exact(
            &piece.range(),
            &(a, b),
            "the part of a piece the range holds, the piece itself where they are the same numbers",
        ) {
            visit(&piece.moved(turned), shift);
        } else {
            visit(&piece.subdivided(a, b).moved(turned), shift);
        }
    }) == Reach::Bounded
}

impl PCurve {
    /// The fourth derivative c⁗(t), one order above [`MAX_DERIVATIVE_ORDER`], in closed form for every type: 0 on a
    /// line; on a circle and an ellipse that of the angle, c⁗ = c − centre; on a sinusoid that of its wave, 0 along u; on
    /// a NURBS curve from its knot interval in Bernstein form, 0 in the extension beyond its range. For the fourth
    /// derivative of the curve on a surface ([`crate::Curve::fourth_derivative`]).
    ///
    /// # Parameters
    /// - `t`: the parameter.
    ///
    /// # Returns
    /// The fourth derivative by the parameter.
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
    /// use pm_geometry::{Circle2, Frame2, PCurve, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// // The derivatives of a circle by its angle repeat every four orders: the fourth is the radius vector itself.
    /// let centre = Vec2::new(1.0, 0.0);
    /// let circle = PCurve::Circle2(Circle2::new(Frame2::new(centre, Vec2::X, Vec2::Y), 2.0));
    /// assert!((circle.fourth_derivative(0.3) - (circle.eval(0.3) - centre)).length() < 1e-15);
    /// ```
    pub fn fourth_derivative(&self, t: f64) -> Vec2 {
        const ORDER: usize = NEXT_DERIVATIVE_ORDER;
        match self {
            PCurve::Line2(_) => Vec2::ZERO,
            PCurve::Circle2(c) => c.derivative_of_order(t, ORDER),
            PCurve::Ellipse2(e) => e.derivative_of_order(t, ORDER),
            PCurve::Sinusoid2(s) => s.derivative_of_order(t, ORDER),
            PCurve::Nurbs2(n) => n.higher_derivative_at(t, ORDER),
        }
    }

    /// The parameters in [t0, t1] (closed) at which a derivative of the curve may jump, ascending, each with the order
    /// of the lowest such derivative: the joins of a NURBS curve ([`crate::Nurbs::joints`]); none for a line, a
    /// circle, an ellipse and a sinusoid, which are smooth.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// That of the knots over the range, one allocation.
    pub fn joints(&self, t0: f64, t1: f64) -> Vec<(f64, usize)> {
        match self {
            PCurve::Nurbs2(c) => c.joints(t0, t1),
            PCurve::Line2(_) | PCurve::Circle2(_) | PCurve::Ellipse2(_) | PCurve::Sinusoid2(_) => Vec::new(),
        }
    }

    /// Signed ranges of the first four derivatives. The mean value
    /// theorem centres each order with the next derivative bound.
    /// Empty without finite bounds through order four.
    ///
    /// # Preconditions
    /// The finite interval [t0, t1] is ordered and in the domain.
    ///
    /// # Cost
    /// One set of derivative bounds and one evaluation at the middle.
    pub(crate) fn derivative_enclosures(&self, t0: f64, t1: f64) -> Option<[[Range; 2]; NEXT_DERIVATIVE_ORDER]> {
        let bounds = self.derivative_bounds_to_fourth(t0, t1)?;
        if !bounds.iter().all(|v| v.is_finite()) {
            return None;
        }
        let interval = Range::new(t0, t1);
        let mid = interval.middle();
        let reach = interval.reach_from(mid);
        let d = self.derivatives(mid, MAX_DERIVATIVE_ORDER);
        Some(std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                let own = bounds[i].component(j);
                let symmetric = Range::new(-own, own);
                let Some(next) = bounds.get(i + 1) else {
                    return symmetric;
                };
                let radius = UpperBound::new(next.component(j)) * reach;
                let centred = Range::around(d.at(i + 1).component(j), radius.value());
                centred.meet_exact(symmetric).unwrap_or(centred)
            })
        }))
    }

    /// A bound of the degree of the polynomial that the curve is between every two consecutive ones of its spans
    /// ([`PCurveEval::spans`]), its extension beyond its data included: 1 for a line; for a NURBS curve without weights
    /// its degree, at least that of the transition of the extension, a cubic. `None` for a curve that is no polynomial:
    /// a circle, an ellipse, a sinusoid and a rational NURBS curve.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Line2, PCurve};
    /// use pm_numerics::Vec2;
    ///
    /// let line = PCurve::Line2(Line2::new(Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)));
    /// assert_eq!(line.polynomial_degree(), Some(1));
    /// ```
    pub fn polynomial_degree(&self) -> Option<usize> {
        match self {
            PCurve::Line2(_) => Some(1),
            PCurve::Nurbs2(n) if !n.is_rational() => Some(n.knots().degree().max(TRANSITION_DEGREE)),
            PCurve::Nurbs2(_) | PCurve::Circle2(_) | PCurve::Ellipse2(_) | PCurve::Sinusoid2(_) => None,
        }
    }

    /// Visits the pieces of the curve over [t0, t1] as polynomials in Bernstein form (rational ones with weights), in
    /// ascending order of the parameter, each with the vector by which the curve is moved there (a wound NURBS curve
    /// by one step per turn, any other curve by none): a line is one piece of degree 1, a NURBS curve its knot
    /// intervals cut to the range, each over the parameters it has in the range (a closed curve over more than its range
    /// of knots has the pieces of the periods before and after it). The pieces are those the boxes and bounds of the
    /// curve are made of, so that what a caller proves about them holds for the curve over the range.
    ///
    /// # Returns
    /// True if every piece was visited. False, with the pieces visited so far not to be relied on, for a curve that is
    /// no piecewise (rational) polynomial (a circle, an ellipse, a sinusoid) and for one whose range reaches a ray
    /// that runs to infinity.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// O(degree) per knot interval and a lookup of its kept points; O(degree²) per interval the range cuts.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Line2, PCurve};
    /// use pm_numerics::Vec2;
    ///
    /// let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(2.0, 0.0)));
    /// let mut pieces = Vec::new();
    /// assert!(line.bernstein_pieces(1.0, 3.0, |piece, shift| pieces.push((piece.range(), shift))));
    /// assert_eq!(pieces, vec![((1.0, 3.0), Vec2::ZERO)]);
    /// ```
    pub fn bernstein_pieces(&self, t0: f64, t1: f64, mut visit: impl FnMut(&Segment<Vec2>, Vec2)) -> bool {
        match self {
            PCurve::Line2(line) => {
                let at = |t: f64| line.origin() + line.direction() * t;
                visit(&Segment::polynomial(t0, t1, &[at(t0), at(t1)]), Vec2::ZERO);
                true
            }
            PCurve::Nurbs2(nurbs) => nurbs_pieces(nurbs, t0, t1, &mut visit),
            PCurve::Circle2(_) | PCurve::Ellipse2(_) | PCurve::Sinusoid2(_) => false,
        }
    }

    /// True for the analytic types, line, circle, ellipse and sinusoid: closed forms that go on beyond any range as
    /// the same curve, as [`crate::Curve::is_analytic`] in space. False for a NURBS, which beyond its knots goes on
    /// only as its extension or not at all.
    ///
    /// # Returns
    /// Whether the curve is a line, a circle, an ellipse or a sinusoid.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Line2, NurbsCurve2, PCurve};
    /// use pm_numerics::Vec2;
    ///
    /// assert!(PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)).is_analytic());
    /// let straight = NurbsCurve2::bezier(vec![Vec2::ZERO, Vec2::X]).expect("a segment");
    /// assert!(!PCurve::Nurbs2(Arc::new(straight)).is_analytic(), "a NURBS, even a straight one");
    /// ```
    pub fn is_analytic(&self) -> bool {
        match self {
            PCurve::Line2(_) | PCurve::Circle2(_) | PCurve::Ellipse2(_) | PCurve::Sinusoid2(_) => true,
            PCurve::Nurbs2(_) => false,
        }
    }

    /// The same curve run the other way: its point at t is the point of this curve at −t, so that it runs over
    /// [−t1, −t0] from the end of [t0, t1] to its start, with the opposite tangent. Every kind stays the same kind: a
    /// line with the opposite direction, a circle and an ellipse with the other side of their frames, a sinusoid with
    /// the opposite rate and sine, a NURBS curve with its knots mirrored.
    ///
    /// # Cost
    /// O(1) for an analytic curve; a NURBS curve is copied.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Line2, PCurve, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// let line = PCurve::Line2(Line2::new(Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)));
    /// assert_eq!(line.reversed().eval(-2.0), line.eval(2.0));
    /// ```
    pub fn reversed(&self) -> PCurve {
        match self {
            PCurve::Line2(line) => PCurve::Line2(Line2::new(line.origin(), -line.direction())),
            PCurve::Circle2(circle) => {
                let frame = circle.frame();
                PCurve::Circle2(Circle2::new(
                    Frame2::new(frame.origin(), frame.x(), -frame.y()),
                    circle.radius(),
                ))
            }
            PCurve::Ellipse2(ellipse) => {
                let frame = ellipse.frame();
                let flipped = Frame2::new(frame.origin(), frame.x(), -frame.y());
                PCurve::Ellipse2(Ellipse2::new(flipped, ellipse.major(), ellipse.minor()))
            }
            PCurve::Sinusoid2(wave) => {
                let (cos, sin) = wave.wave();
                PCurve::Sinusoid2(Sinusoid2::new(wave.origin(), -wave.rate(), cos, -sin))
            }
            PCurve::Nurbs2(nurbs) => PCurve::Nurbs2(Arc::new(nurbs.reversed())),
        }
    }

    /// True if the curve continues past the parameter length `period` by repeating its shape, moved by a constant
    /// vector: a line always (c(t + L) = c(t) + L · d), any other curve whose repeat is `period` within the parameter
    /// resolution ([`PCurveEval::repeat`]). So the curve of a lane on a ring edge over one period holds over any
    /// range of that length, where a split of the ring puts it; a NURBS fitted over one period from an end to the
    /// same point (through a pole) does not, its extension beyond the knots leaves the surface curve.
    ///
    /// # Parameters
    /// - `period`: the parameter length, the period of the curve in space of the edge.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle2, Frame2, Line2, PCurve};
    /// use pm_numerics::Vec2;
    ///
    /// let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
    /// let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)), 1.0));
    /// assert!(line.repeats_over(5.0) && circle.repeats_over(std::f64::consts::TAU) && !circle.repeats_over(5.0));
    /// ```
    pub fn repeats_over(&self, period: f64) -> bool {
        match self {
            PCurve::Line2(_) => true,
            other => other.repeat().is_some_and(|r| same_parameter(r, period)),
        }
    }

    /// The curve that follows this one when the parameter of its edge is multiplied by `along` and the parameters of
    /// its surface by `across` = (k_u, k_v), as the image under a similarity does ([`crate::CurveEval::similar`],
    /// [`crate::SurfaceEval::similar`]): q(t′) = D · c(t′ / k) with D = diag(k_u, k_v) and k = `along`.
    ///
    /// - A line and a NURBS curve follow every factor: a line through D·o along D·d / k, a NURBS curve with its points
    ///   mapped by D and its knots times k.
    /// - A circle, an ellipse and a sinusoid have an angle as their parameter, so they follow only k = 1; a circle and
    ///   an ellipse only k_u = k_v, which keeps them a circle or an ellipse with the axes of their frame (D otherwise
    ///   skews them into an ellipse whose conjugate semi-diameters are not its axes, which no curve here represents); a
    ///   sinusoid every D, its rate times k_u and its wave times k_v.
    ///
    /// Empty where no curve here represents the result, and where the knots of a NURBS curve so multiplied fail their
    /// check. Every factor is 1 or the one length factor of a similarity, so they are compared exactly.
    ///
    /// # Preconditions
    /// `along`, k_u and k_v are positive and finite.
    ///
    /// # Cost
    /// O(1); a copy of the points and knots of a NURBS curve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Line2, PCurve, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// // A line in the plane of a plane scaled by 2, on an edge whose arc length doubles: the same speed, twice as far.
    /// let line = PCurve::Line2(Line2::new(Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)));
    /// let scaled = line.mapped(2.0, Vec2::new(2.0, 2.0)).expect("a line follows every factor");
    /// assert_eq!(scaled.eval(6.0), Vec2::new(2.0, 6.0));
    /// ```
    pub fn mapped(&self, along: f64, across: Vec2) -> Option<PCurve> {
        let scale = |p: Vec2| Vec2::new(p.x * across.x, p.y * across.y);
        let unit_along =
            compare_exact(along, 1.0, "a factor of a similarity, exactly 1 or its length factor") == Ordering::Equal;
        let alike = compare_exact(
            across.x,
            across.y,
            "factors of a similarity, each exactly 1 or its length factor",
        ) == Ordering::Equal;
        match self {
            PCurve::Line2(l) => Some(PCurve::Line2(Line2::new(
                scale(l.origin()),
                scale(l.direction()) * (1.0 / along),
            ))),
            PCurve::Circle2(c) => (unit_along && alike).then(|| {
                let f = c.frame();
                PCurve::Circle2(Circle2::new(
                    Frame2::new(scale(f.origin()), f.x(), f.y()),
                    c.radius() * across.x,
                ))
            }),
            PCurve::Ellipse2(e) => (unit_along && alike).then(|| {
                let f = e.frame();
                PCurve::Ellipse2(Ellipse2::new(
                    Frame2::new(scale(f.origin()), f.x(), f.y()),
                    e.major() * across.x,
                    e.minor() * across.x,
                ))
            }),
            PCurve::Sinusoid2(w) => unit_along.then(|| {
                let (cos, sin) = w.wave();
                PCurve::Sinusoid2(Sinusoid2::new(
                    scale(w.origin()),
                    w.rate() * across.x,
                    cos * across.y,
                    sin * across.y,
                ))
            }),
            PCurve::Nurbs2(n) => {
                let moved = n.moved(scale, scale);
                Some(PCurve::Nurbs2(std::sync::Arc::new(moved.reparametrized(along)?)))
            }
        }
    }

    /// The image of the curve under the affine map A(p) = `linear`[0] · p.x + `linear`[1] · p.y + `offset` of the plane,
    /// e.g. the development of a cylinder or a rigid motion: of the same kind where a kind represents it, with the
    /// parameter of this curve up to an affine map t′ = scale · t + shift with scale > 0, as
    /// [`crate::Curve::projected_along`] in space: the point of this curve at t goes to the point of the image at t′.
    ///
    /// - A line goes to a line, a NURBS curve to the NURBS curve of the mapped control points, both with the same
    ///   parameter.
    /// - A circle or an ellipse goes to the ellipse of the images of its semi-axes as conjugate semi-diameters
    ///   ([`Ellipse2::from_conjugate_diameters`]); to a circle where these form a frame, perpendicular and of equal
    ///   length within [`pm_numerics::ANGULAR_RESOLUTION`] relative to the radius, the resolution the axes of a frame
    ///   are held to.
    /// - A sinusoid goes to a sinusoid where A keeps the directions of u and of v, which a sinusoid needs; elsewhere no
    ///   kind represents it.
    ///
    /// # Parameters
    /// - `linear`: the images of the unit vectors along u and along v, the columns of the linear part.
    /// - `offset`: the image of the origin.
    ///
    /// # Returns
    /// The image and (scale, shift); none for a sinusoid under a map that turns its directions.
    ///
    /// # Preconditions
    /// The linear part is invertible: `linear`[0] × `linear`[1] ≠ 0.
    ///
    /// # Cost
    /// O(1) for a line and a conic, O(control points) and one allocation for a NURBS curve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle2, Frame2, PCurve, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// // A circle in the parameter plane of a cylinder of radius 2, unrolled by (u, v) -> (2u, v): an ellipse.
    /// let frame = Frame2::new(Vec2::new(1.0, 0.0), Vec2::X, Vec2::Y);
    /// let circle = PCurve::Circle2(Circle2::new(frame, 0.5));
    /// let (image, scale, shift) =
    ///     circle.affine_image([Vec2::new(2.0, 0.0), Vec2::Y], Vec2::ZERO).expect("a conic has an image");
    /// assert!(matches!(image, PCurve::Ellipse2(_)));
    /// let p = circle.eval(0.3);
    /// assert!(image.eval(scale * 0.3 + shift).coincides(Vec2::new(2.0 * p.x, p.y), 1e-12));
    /// ```
    pub fn affine_image(&self, linear: [Vec2; 2], offset: Vec2) -> Option<(PCurve, f64, f64)> {
        let [lu, lv] = linear;
        assert!(
            compare_exact(
                lu.cross(lv),
                0.0,
                "the precondition that the map is invertible, as given"
            ) != Ordering::Equal,
            "an affine map of the plane is invertible, got the columns {lu:?} and {lv:?}"
        );
        let vector = |d: Vec2| lu * d.x + lv * d.y;
        let point = |p: Vec2| offset + vector(p);
        let conic = |frame: &Frame2, a: f64, b: f64| -> (PCurve, f64, f64) {
            let (p, r) = (vector(frame.x() * a), vector(frame.y() * b));
            let (lp, lr) = (p.length(), r.length());
            let size = larger_exact(
                lp,
                lr,
                "lengths of the two semi-diameters, the larger of which is the size",
            );
            let (pu, ru) = (p * (1.0 / lp), r * (1.0 / lr));
            let round = pu.is_perpendicular_within(ru, 1.0, ANGULAR_RESOLUTION)
                && compare_with_tolerance(lp, lr, ANGULAR_RESOLUTION * size) == Comparison::Within;
            if round {
                let frame = Frame2::new(point(frame.origin()), pu, ru);
                (PCurve::Circle2(Circle2::new(frame, (lp + lr) / 2.0)), 1.0, 0.0)
            } else {
                let (ellipse, shift) = Ellipse2::from_conjugate_diameters(point(frame.origin()), p, r);
                (PCurve::Ellipse2(ellipse), 1.0, shift)
            }
        };
        match self {
            PCurve::Line2(l) => Some((
                PCurve::Line2(Line2::new(point(l.origin()), vector(l.direction()))),
                1.0,
                0.0,
            )),
            PCurve::Circle2(c) => Some(conic(c.frame(), c.radius(), c.radius())),
            PCurve::Ellipse2(e) => Some(conic(e.frame(), e.major(), e.minor())),
            PCurve::Sinusoid2(w) => {
                let diagonal = compare_exact(
                    lu.y,
                    0.0,
                    "an entry of the map, exactly zero where the map keeps the axes, as a sinusoid needs",
                ) == Ordering::Equal
                    && compare_exact(
                        lv.x,
                        0.0,
                        "an entry of the map, exactly zero where the map keeps the axes, as a sinusoid needs",
                    ) == Ordering::Equal;
                diagonal.then(|| {
                    let (cos, sin) = w.wave();
                    (
                        PCurve::Sinusoid2(Sinusoid2::new(
                            point(w.origin()),
                            w.rate() * lu.x,
                            cos * lv.y,
                            sin * lv.y,
                        )),
                        1.0,
                        0.0,
                    )
                })
            }
            PCurve::Nurbs2(n) => Some((PCurve::Nurbs2(std::sync::Arc::new(n.moved(point, vector))), 1.0, 0.0)),
        }
    }

    /// The analytic curve in space that this curve describes on `surface`, where there is one: the one place where a
    /// curve on a surface becomes the line, the circle, the ellipse or the curve with control points it is. Its
    /// parameter is that of this curve up to t′ = scale · t + shift: the point of this curve at t on the surface is the
    /// point of the result at t′.
    ///
    /// - On a plane, whose parameters are lengths along orthonormal axes: a line goes to a line, a circle to a circle,
    ///   an ellipse to an ellipse, a NURBS curve to the NURBS curve of its control points; a sinusoid has no analytic
    ///   image.
    /// - On every surface, a line along a parameter direction (no step across it) is the parameter line there
    ///   ([`SurfaceEval::parameter_line`]) where that is a line, a circle or an ellipse: a ruling or a circle of a
    ///   cylinder, a generator or a parallel of a cone, a parallel or a meridian of a sphere or a torus.
    /// - On a cylinder, a sinusoid of rate ±1 (u advances by one radian per unit of t) is the section of the cylinder
    ///   by a plane, an ellipse ([`crate::Ellipse::from_conjugate_diameters`]).
    ///
    /// Every other curve, e.g. a helix on a cylinder (an oblique line), has none, and stays the curve on the surface.
    /// The steps of a line and the rate of a sinusoid are compared exactly: they are what the curve was built with, and
    /// a curve that is a parameter line or a section only within the noise is no such curve.
    ///
    /// # Returns
    /// The curve and (scale, shift), scale not zero, negative where the result runs against this curve; none where
    /// there is no analytic curve.
    ///
    /// # Preconditions
    /// The curve lies in the domain of `surface`.
    ///
    /// # Cost
    /// O(1) for a line and a conic, O(control points) and one allocation for a NURBS curve on a plane.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Cylinder, Frame, Line2, PCurve, Surface, CurveEval, PCurveEval};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // A circle of a cylinder of radius 2, run backwards from u = 1 at the height 3.
    /// let cylinder = Surface::Cylinder(Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let line = PCurve::Line2(Line2::new(Vec2::new(1.0, 3.0), Vec2::new(-1.0, 0.0)));
    /// let (circle, scale, shift) = line.analytic_on(&cylinder).expect("a circle of the cylinder");
    /// assert!(matches!(circle, Curve::Circle(_)));
    /// assert!(circle.eval(scale * 0.4 + shift).dist(line.eval_on(&cylinder, 0.4)) < 1e-12);
    /// ```
    pub fn analytic_on(&self, surface: &Surface) -> Option<(Curve, f64, f64)> {
        if let Surface::Plane(plane) = surface {
            let f = plane.frame();
            let frame = |frame: &Frame2| {
                let (x, y) = (f.in_plane(frame.x()), f.in_plane(frame.y()));
                Frame::from_axes(plane.eval(frame.origin().x, frame.origin().y), x, y, x.cross(y))
            };
            return match self {
                PCurve::Line2(line) => {
                    let o = line.origin();
                    let speed = line.direction().length();
                    let direction = f.in_plane(line.direction() * (1.0 / speed));
                    Some((Curve::Line(Line::new(plane.eval(o.x, o.y), direction)), speed, 0.0))
                }
                PCurve::Circle2(c) => Some((Curve::Circle(Circle::new(frame(c.frame()), c.radius())), 1.0, 0.0)),
                PCurve::Ellipse2(e) => Some((
                    Curve::Ellipse(Ellipse::new(frame(e.frame()), e.major(), e.minor())),
                    1.0,
                    0.0,
                )),
                PCurve::Nurbs2(n) => Some((
                    Curve::Nurbs(std::sync::Arc::new(
                        n.embedded(|p| plane.eval(p.x, p.y), |v| f.in_plane(v)),
                    )),
                    1.0,
                    0.0,
                )),
                PCurve::Sinusoid2(_) => None,
            };
        }
        match self {
            PCurve::Line2(line) => {
                let (o, d) = (line.origin(), line.direction());
                let along =
                    |axis: ParameterAxis, at: f64, start: f64, step: f64| match surface.parameter_line(axis, at)? {
                        c @ (Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_)) => Some((c, step, start)),
                        _ => None,
                    };
                if compare_exact(
                    d.y,
                    0.0,
                    "a step of a line as built, exactly zero along a parameter line",
                ) == Ordering::Equal
                {
                    along(ParameterAxis::U, o.y, o.x, d.x)
                } else if compare_exact(
                    d.x,
                    0.0,
                    "a step of a line as built, exactly zero along a parameter line",
                ) == Ordering::Equal
                {
                    along(ParameterAxis::V, o.x, o.y, d.y)
                } else {
                    None
                }
            }
            PCurve::Sinusoid2(w) => {
                let Surface::Cylinder(cylinder) = surface else {
                    return None;
                };
                let rate = w.rate();
                if compare_exact(
                    rate.abs(),
                    1.0,
                    "the rate of a sinusoid as built, exactly 1 for the section of a cylinder by a plane",
                ) != Ordering::Equal
                {
                    return None;
                }
                let (f, r) = (cylinder.frame(), cylinder.radius());
                let (a, b) = w.wave();
                let o = w.origin();
                let p = f.radial(o.x) * r + f.z() * a;
                let q = f.radial_derivative(o.x, 1) * (rate * r) + f.z() * b;
                let (ellipse, shift) = Ellipse::from_conjugate_diameters(f.origin() + f.z() * o.y, p, q);
                Some((Curve::Ellipse(ellipse), 1.0, shift))
            }
            PCurve::Circle2(_) | PCurve::Ellipse2(_) | PCurve::Nurbs2(_) => None,
        }
    }

    /// The Curve in space this curve describes on `surface`: the analytic Curve where it is one
    /// ([`PCurve::analytic_on`]), otherwise the Curve on the surface ([`SurfaceCurve`]), with the factor and the offset
    /// of its parameter over that of this curve ((1, 0) for the Curve on the surface). E.g. the image on a Face of a
    /// piece of a curve of a Surface Sketch.
    ///
    /// # Returns
    /// The Curve and (scale, shift): the point of the Curve at scale · t + shift is that of this curve at t; scale is
    /// not zero, negative where the Curve runs against this curve.
    ///
    /// # Preconditions
    /// The curve lies in the domain of `surface`.
    ///
    /// # Cost
    /// That of [`PCurve::analytic_on`]; one allocation for the Curve on the surface.
    pub fn curve_on(&self, surface: &Surface) -> (Curve, f64, f64) {
        self.analytic_on(surface).unwrap_or_else(|| {
            (
                Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), self.clone()))),
                1.0,
                0.0,
            )
        })
    }

    /// The Curve in space this curve describes on `surface` ([`PCurve::curve_on`]) and this curve in the parameter of
    /// that Curve: what a lane on a Face of `surface` takes, whose curve and curve in the parameter plane share their
    /// parameter. A line follows the factor and the offset of its analytic Curve (a parameter line of a cylinder runs
    /// in the angle of its circle), a sinusoid the offset of its ellipse; every other kind keeps its parameter, as
    /// [`PCurve::curve_on`] gives them.
    ///
    /// # Returns
    /// The Curve; the curve in the parameter plane whose point at t lies on `surface` at the point of the Curve at t;
    /// and (scale, shift) of [`PCurve::curve_on`]: the parameter of the Curve at the point of this curve at p is
    /// scale · p + shift.
    ///
    /// # Preconditions
    /// As for [`PCurve::curve_on`].
    ///
    /// # Cost
    /// That of [`PCurve::curve_on`], and O(1) for the change of the parameter.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurveEval, Cylinder, Frame, Line2, PCurve, PCurveEval, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // A circle of a cylinder of radius 2 at the height 3, from u = 1 backwards at twice the speed: the circle runs
    /// // in its angle, and the line in the parameter plane follows it.
    /// let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let cylinder = Surface::Cylinder(Cylinder::new(axis, 2.0));
    /// let line = PCurve::Line2(Line2::new(Vec2::new(1.0, 3.0), Vec2::new(-2.0, 0.0)));
    /// let (circle, lane, _, _) = line.lane_on(&cylinder);
    /// let t = 0.7;
    /// assert!(circle.eval(t).dist(lane.eval_on(&cylinder, t)) < 1e-12);
    /// ```
    pub fn lane_on(&self, surface: &Surface) -> (Curve, PCurve, f64, f64) {
        let (curve, scale, shift) = self.curve_on(surface);
        // The point of the Curve at t is that of this curve at (t − shift) / scale.
        let lane = match self {
            PCurve::Line2(line) => PCurve::Line2(line.reparametrized(1.0 / scale, -shift / scale)),
            PCurve::Sinusoid2(wave) => {
                assert!(
                    equal_exact(
                        &scale,
                        &1.0,
                        "the factor of the ellipse of a sinusoid, set to 1 where it is built"
                    ),
                    "the ellipse of a sinusoid keeps its speed, got the factor {scale}"
                );
                PCurve::Sinusoid2(wave.reparametrized(-shift))
            }
            PCurve::Circle2(_) | PCurve::Ellipse2(_) | PCurve::Nurbs2(_) => {
                assert!(
                    equal_exact(
                        &scale,
                        &1.0,
                        "the factor of a conic or a NURBS curve, set to 1 where it is built"
                    ) && equal_exact(
                        &shift,
                        &0.0,
                        "the offset of a conic or a NURBS curve, set to 0 where it is built"
                    ),
                    "a conic and a NURBS curve keep their parameter on a surface, got ({scale}, {shift})"
                );
                self.clone()
            }
        };
        (curve, lane, scale, shift)
    }

    /// The point in space at `t`: the curve evaluated in the parameter plane of `surface`, the surface at that (u, v).
    /// E.g. the point of a lane on the surface of its face.
    pub fn eval_on(&self, surface: &Surface, t: f64) -> Vec3 {
        let uv = self.eval(t);
        surface.eval(uv.x, uv.y)
    }
}

/// A short description for developers (logs, traces, debuggers), e.g. `circle2 r=5`. Never shown to the user of the
/// application.
impl fmt::Display for PCurve {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            PCurve::Line2(_) => write!(f, "line2"),
            PCurve::Circle2(c) => write!(f, "circle2 r={}", c.radius()),
            PCurve::Ellipse2(e) => write!(f, "ellipse2 a={} b={}", e.major(), e.minor()),
            PCurve::Sinusoid2(s) => write!(f, "sinusoid2 w={} a={} b={}", s.rate(), s.wave().0, s.wave().1),
            PCurve::Nurbs2(c) => write!(f, "{c}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_curve_in_the_parameter_plane_is_analytic_unless_it_is_a_nurbs() {
        let frame = Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y);
        let analytic = [
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            PCurve::Circle2(Circle2::new(frame, 2.0)),
            PCurve::Ellipse2(Ellipse2::new(frame, 3.0, 2.0)),
        ];
        assert!(analytic.iter().all(PCurve::is_analytic));
        let segment = NurbsCurve2::bezier(vec![Vec2::ZERO, Vec2::X]).expect("a segment");
        assert!(
            !PCurve::Nurbs2(Arc::new(segment)).is_analytic(),
            "a NURBS, even a straight one"
        );
    }

    #[test]
    fn the_polynomial_degree_of_a_curve_counts_the_cubic_of_its_extension() {
        use crate::knots::KnotVector;
        let knots = |degree: usize| {
            let ends = |t: f64| std::iter::repeat_n(t, degree + 1);
            Arc::new(KnotVector::new(degree, ends(0.0).chain(ends(1.0)).collect(), false).expect("valid"))
        };
        let nurbs = |degree: usize, weights: Vec<f64>| {
            let points = (0..=degree).map(|k| Vec2::new(k as f64, (k * k) as f64)).collect();
            PCurve::Nurbs2(Arc::new(
                NurbsCurve2::new(knots(degree), points, weights).expect("regular"),
            ))
        };
        let line = PCurve::Line2(Line2::new(Vec2::new(0.5, -1.0), Vec2::new(0.6, 0.8)));
        assert_eq!(line.polynomial_degree(), Some(1));
        // A degree below that of the transition counts as the transition's, one above as its own.
        for (degree, bound) in [(1, 3), (2, 3), (3, 3), (5, 5)] {
            assert_eq!(
                nurbs(degree, Vec::new()).polynomial_degree(),
                Some(bound),
                "degree {degree}"
            );
        }
        assert_eq!(nurbs(2, vec![1.0, 0.5, 1.0]).polynomial_degree(), None);
        let frame = Frame2::new(Vec2::ZERO, Vec2::X, Vec2::new(0.0, 1.0));
        assert_eq!(PCurve::Circle2(Circle2::new(frame, 1.0)).polynomial_degree(), None);
        assert_eq!(
            PCurve::Ellipse2(Ellipse2::new(frame, 2.0, 1.0)).polynomial_degree(),
            None
        );
        assert_eq!(
            PCurve::Sinusoid2(Sinusoid2::new(Vec2::ZERO, 1.0, 1.0, 0.0)).polynomial_degree(),
            None
        );
    }

    #[test]
    fn the_enum_forwards_to_the_variant() {
        let c = PCurve::Line2(Line2::new(Vec2::new(1.0, 0.0), Vec2::new(0.0, 2.0)));
        assert_eq!(c.eval(1.5), Vec2::new(1.0, 3.0));
        assert_eq!(c.shifted(Vec2::new(1.0, 1.0)).eval(0.0), Vec2::new(2.0, 1.0));
        assert!(std::mem::size_of::<PCurve>() <= 72);
    }

    #[test]
    fn a_lane_on_a_surface_shares_its_parameter_with_its_curve() {
        use crate::cylinder::Cylinder;
        use crate::eval::CurveEval;
        use crate::plane::Plane;
        let frame = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.0, 0.6, 0.8), Vec3::X).expect("a frame");
        let (cylinder, plane) = (
            Surface::Cylinder(Cylinder::new(frame, 2.0)),
            Surface::Plane(Plane::new(frame)),
        );
        let frame2 = Frame2::new(Vec2::new(1.0, 2.0), Vec2::new(0.6, 0.8), Vec2::new(-0.8, 0.6));
        let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(0.3 * k as f64, (k * k) as f64 / 8.0));
        let nurbs = PCurve::Nurbs2(Arc::new(
            NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[points], None).expect("regular"),
        ));
        let cases = [
            // On the cylinder: a ruling (a line), a circle run backwards at twice the speed, a helix (a Curve on the
            // surface), the section by a plane (an ellipse whose angle starts elsewhere), and a spline.
            (
                &cylinder,
                PCurve::Line2(Line2::new(Vec2::new(0.5, -1.0), Vec2::new(0.0, 3.0))),
            ),
            (
                &cylinder,
                PCurve::Line2(Line2::new(Vec2::new(1.0, 3.0), Vec2::new(-2.0, 0.0))),
            ),
            (
                &cylinder,
                PCurve::Line2(Line2::new(Vec2::new(1.0, 3.0), Vec2::new(1.0, 0.5))),
            ),
            (
                &cylinder,
                PCurve::Sinusoid2(Sinusoid2::new(Vec2::new(0.7, 1.0), 1.0, 0.5, -0.3)),
            ),
            (&cylinder, nurbs.clone()),
            // On the plane: a line at its speed, a circle, an ellipse, a spline.
            (
                &plane,
                PCurve::Line2(Line2::new(Vec2::new(1.0, -1.0), Vec2::new(3.0, 4.0))),
            ),
            (&plane, PCurve::Circle2(Circle2::new(frame2, 2.0))),
            (&plane, PCurve::Ellipse2(Ellipse2::new(frame2, 3.0, 1.5))),
            (&plane, nurbs),
        ];
        for (surface, pcurve) in &cases {
            let (curve, lane, scale, shift) = pcurve.lane_on(surface);
            for i in 0..=10 {
                let p = 0.1 + 0.4 * f64::from(i);
                let t = scale * p + shift;
                // The lane at the parameter of the Curve is the curve at its own parameter, and the Curve there.
                let on = lane.eval_on(surface, t);
                assert!(on.coincides(pcurve.eval_on(surface, p), 1e-9), "{pcurve:?} at {p}");
                assert!(
                    on.coincides(curve.eval(t), 1e-9),
                    "{pcurve:?} at {p}: {on:?} {:?}",
                    curve.eval(t)
                );
            }
        }
    }

    #[test]
    fn a_reversed_curve_in_the_plane_is_the_curve_at_the_negated_parameter() {
        let frame = Frame2::new(Vec2::new(1.0, 2.0), Vec2::new(0.6, 0.8), Vec2::new(-0.8, 0.6));
        let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(k as f64, (k * k) as f64 / 4.0));
        let nurbs = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[points], None).expect("regular");
        let curves = [
            PCurve::Line2(Line2::new(Vec2::new(1.0, -1.0), Vec2::new(0.0, 1.0))),
            PCurve::Circle2(Circle2::new(frame, 2.0)),
            PCurve::Ellipse2(Ellipse2::new(frame, 3.0, 1.5)),
            PCurve::Sinusoid2(Sinusoid2::new(Vec2::new(0.5, 1.0), 0.7, 0.3, -0.2)),
            PCurve::Nurbs2(Arc::new(nurbs)),
        ];
        for curve in &curves {
            let reversed = curve.reversed();
            assert_eq!(std::mem::discriminant(&reversed), std::mem::discriminant(curve));
            for i in 0..=8 {
                let t = 0.1 + 0.4 * f64::from(i);
                let (p, d) = (curve.eval(t), curve.derivative(t));
                let (q, e) = (reversed.eval(-t), reversed.derivative(-t));
                assert!(p.coincides(q, 1e-12), "{curve:?} at {t}: {p:?} {q:?}");
                assert!((d + e).length() < 1e-9, "{curve:?} at {t}: {d:?} {e:?}");
            }
        }
    }

    /// The affine map (u, v) ↦ `columns`[0]·u + `columns`[1]·v + `offset`.
    fn apply(columns: [Vec2; 2], offset: Vec2, p: Vec2) -> Vec2 {
        offset + columns[0] * p.x + columns[1] * p.y
    }

    /// Checks that `image` with (scale, shift) is the image of `curve` under the map, at points of [t0, t1].
    fn is_image(curve: &PCurve, columns: [Vec2; 2], offset: Vec2, image: &(PCurve, f64, f64), t0: f64, t1: f64) {
        let (c, scale, shift) = image;
        assert!(*scale > 0.0);
        for i in 0..=20 {
            let t = t0 + (t1 - t0) * i as f64 / 20.0;
            let want = apply(columns, offset, curve.eval(t));
            assert!(
                (c.eval(scale * t + shift) - want).length() < 1e-12,
                "at {t}: {:?} against {want:?}",
                c.eval(scale * t + shift)
            );
        }
    }

    #[test]
    fn an_affine_image_keeps_the_kind_where_one_represents_it() {
        let frame = Frame2::new(Vec2::new(1.0, -0.5), Vec2::new(0.6, 0.8), Vec2::new(-0.8, 0.6));
        let circle = PCurve::Circle2(Circle2::new(frame, 0.7));
        let ellipse = PCurve::Ellipse2(Ellipse2::new(frame, 0.9, 0.4));
        let line = PCurve::Line2(Line2::new(Vec2::new(0.3, 0.2), Vec2::new(2.0, -1.0)));
        let sinusoid = PCurve::Sinusoid2(Sinusoid2::new(Vec2::new(0.1, 0.4), 1.5, 0.3, -0.2));
        let stretch = [Vec2::new(3.0, 0.0), Vec2::new(0.0, 1.0)];
        let (s, c) = pm_numerics::sin_cos(0.7);
        let turn = [Vec2::new(c, s), Vec2::new(-s, c)];
        let mirror = [Vec2::new(c, s), Vec2::new(s, -c)];
        let shear = [Vec2::new(1.0, 0.0), Vec2::new(0.5, 2.0)];
        let offset = Vec2::new(-2.0, 5.0);
        for columns in [stretch, turn, mirror, shear] {
            for curve in [&circle, &ellipse, &line] {
                let image = curve
                    .affine_image(columns, offset)
                    .expect("a line and a conic have an image");
                is_image(curve, columns, offset, &image, -1.0, 4.0);
            }
        }
        // A rigid motion, mirrored or not, keeps a circle a circle; a stretch makes it an ellipse.
        for columns in [turn, mirror] {
            let (image, _, _) = circle.affine_image(columns, offset).expect("an image");
            assert!(matches!(image, PCurve::Circle2(_)), "{image:?}");
        }
        let mirrored = circle.affine_image(mirror, offset).expect("an image").0;
        let PCurve::Circle2(c2) = &mirrored else { unreachable!() };
        assert!(c2.frame().is_mirrored(), "a mirror turns the circle the other way");
        assert!(matches!(
            circle.affine_image(stretch, offset).expect("an image").0,
            PCurve::Ellipse2(_)
        ));
        // A sinusoid follows a map that keeps the axes, not one that turns them.
        let image = sinusoid
            .affine_image(stretch, offset)
            .expect("a sinusoid under a stretch");
        is_image(&sinusoid, stretch, offset, &image, -1.0, 4.0);
        assert!(sinusoid.affine_image(turn, offset).is_none());
    }

    #[test]
    fn a_nurbs_curve_maps_with_its_control_points() {
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0];
        let knots = std::sync::Arc::new(crate::KnotVector::new(3, knots, false).expect("knots"));
        let points = vec![
            Vec2::ZERO,
            Vec2::new(1.0, 2.0),
            Vec2::new(2.0, -1.0),
            Vec2::new(3.0, 0.5),
            Vec2::new(4.0, 1.0),
        ];
        let weights = vec![1.0, 0.5, 2.0, 1.0, 1.0];
        let nurbs = PCurve::Nurbs2(std::sync::Arc::new(
            crate::Nurbs::new(knots, points, weights).expect("a curve"),
        ));
        let columns = [Vec2::new(0.5, 1.0), Vec2::new(-2.0, 0.3)];
        let image = nurbs
            .affine_image(columns, Vec2::new(1.0, 1.0))
            .expect("a NURBS curve has an image");
        is_image(&nurbs, columns, Vec2::new(1.0, 1.0), &image, 0.0, 2.0);
    }

    /// Checks that the analytic curve of `pcurve` on `surface` is the curve on the surface, at points of [t0, t1].
    fn is_analytic(pcurve: &PCurve, surface: &Surface, t0: f64, t1: f64) -> Curve {
        let (curve, scale, shift) = pcurve.analytic_on(surface).expect("an analytic curve");
        assert!(matches!(
            curve,
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_)
        ));
        for i in 0..=16 {
            let t = t0 + (t1 - t0) * i as f64 / 16.0;
            let (want, got) = (
                pcurve.eval_on(surface, t),
                crate::CurveEval::eval(&curve, scale * t + shift),
            );
            assert!(got.dist(want) < 1e-12, "at {t}: {got:?} against {want:?}");
        }
        curve
    }

    #[test]
    fn a_curve_on_a_surface_is_analytic_where_it_can_be_and_on_the_surface_otherwise() {
        use crate::{CurveEval, Cylinder, Sphere};
        use pm_numerics::Vec3;
        let frame = Frame::new(Vec3::new(1.0, 2.0, -1.0), Vec3::new(0.2, -0.3, 1.0), Vec3::X).expect("a frame");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let sphere = Surface::Sphere(Sphere::new(frame, 2.0));
        // Across the axis of the cylinder a circle, run backwards; an oblique line on a sphere has no analytic curve.
        let across = PCurve::Line2(Line2::new(Vec2::new(1.0, 3.0), Vec2::new(-1.0, 0.0)));
        let oblique = PCurve::Line2(Line2::new(Vec2::new(0.1, -0.2), Vec2::new(0.6, 0.8)));
        for (pcurve, surface, analytic) in [(&across, &cylinder, true), (&oblique, &sphere, false)] {
            let (curve, scale, shift) = pcurve.curve_on(surface);
            assert_eq!(!matches!(curve, Curve::Surface(_)), analytic);
            assert_eq!(pcurve.analytic_on(surface).is_some(), analytic);
            for i in 0..=8 {
                let t = f64::from(i) * 0.1;
                assert!(curve.eval(scale * t + shift).dist(pcurve.eval_on(surface, t)) < 1e-12);
            }
        }
    }

    #[test]
    fn a_curve_on_a_surface_is_the_analytic_curve_it_describes() {
        use crate::{Cone, Cylinder, Plane, Sphere};
        use pm_numerics::Vec3;
        let frame = Frame::new(Vec3::new(1.0, 2.0, -1.0), Vec3::new(0.2, -0.3, 1.0), Vec3::X).expect("a frame");
        let line = |o: Vec2, d: Vec2| PCurve::Line2(Line2::new(o, d));
        let f2 = Frame2::new(Vec2::new(0.5, 0.2), Vec2::new(0.6, -0.8), Vec2::new(-0.8, -0.6));
        // On a plane every kind but the sinusoid, a line at any speed.
        let plane = Surface::Plane(Plane::new(frame));
        assert!(matches!(
            is_analytic(&line(Vec2::ZERO, Vec2::new(3.0, 4.0)), &plane, -1.0, 2.0),
            Curve::Line(_)
        ));
        assert!(matches!(
            is_analytic(&PCurve::Circle2(Circle2::new(f2, 2.0)), &plane, 0.0, 6.0),
            Curve::Circle(_)
        ));
        let ellipse = PCurve::Ellipse2(Ellipse2::new(f2, 2.0, 1.0));
        assert!(matches!(is_analytic(&ellipse, &plane, 0.0, 6.0), Curve::Ellipse(_)));
        let knots = std::sync::Arc::new(
            crate::KnotVector::new(3, vec![0.0; 4].into_iter().chain(vec![1.0; 4]).collect(), false).expect("knots"),
        );
        let points = vec![
            Vec2::ZERO,
            Vec2::new(1.0, 2.0),
            Vec2::new(2.0, -1.0),
            Vec2::new(3.0, 0.5),
        ];
        let nurbs = PCurve::Nurbs2(std::sync::Arc::new(
            crate::Nurbs::new(knots, points, vec![1.0, 0.5, 2.0, 1.0]).expect("a curve"),
        ));
        assert!(matches!(is_analytic(&nurbs, &plane, 0.0, 1.0), Curve::Nurbs(_)));
        let section = PCurve::Sinusoid2(Sinusoid2::new(Vec2::new(0.3, 1.0), 1.0, 0.5, -0.2));
        assert!(section.analytic_on(&plane).is_none());
        // On a cylinder: rulings and circles either way, the sections of rate ±1; a helix and other rates have none.
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        assert!(matches!(
            is_analytic(&line(Vec2::new(0.4, 1.0), Vec2::new(0.0, -2.0)), &cylinder, 0.0, 3.0),
            Curve::Line(_)
        ));
        for d in [1.0, -0.5] {
            let circle = line(Vec2::new(0.4, 1.0), Vec2::new(d, 0.0));
            assert!(matches!(is_analytic(&circle, &cylinder, -1.0, 7.0), Curve::Circle(_)));
        }
        assert!(line(Vec2::ZERO, Vec2::new(1.0, 0.3)).analytic_on(&cylinder).is_none());
        for rate in [1.0, -1.0] {
            let section = PCurve::Sinusoid2(Sinusoid2::new(Vec2::new(0.3, 1.0), rate, 0.5, -0.2));
            assert!(matches!(is_analytic(&section, &cylinder, 0.0, 6.0), Curve::Ellipse(_)));
        }
        assert!(
            PCurve::Sinusoid2(Sinusoid2::new(Vec2::ZERO, 2.0, 0.5, 0.1))
                .analytic_on(&cylinder)
                .is_none()
        );
        assert!(PCurve::Circle2(Circle2::new(f2, 0.3)).analytic_on(&cylinder).is_none());
        // On a cone a generator and a parallel; on a sphere a parallel and a meridian.
        let cone = Surface::Cone(Cone::new(frame, 1.0, 0.4));
        assert!(matches!(
            is_analytic(&line(Vec2::new(0.4, 0.5), Vec2::new(0.0, 1.0)), &cone, 0.0, 2.0),
            Curve::Line(_)
        ));
        assert!(matches!(
            is_analytic(&line(Vec2::new(0.4, 0.5), Vec2::new(-1.0, 0.0)), &cone, 0.0, 2.0),
            Curve::Circle(_)
        ));
        let sphere = Surface::Sphere(Sphere::new(frame, 3.0));
        assert!(matches!(
            is_analytic(&line(Vec2::new(0.4, 0.5), Vec2::new(1.0, 0.0)), &sphere, 0.0, 2.0),
            Curve::Circle(_)
        ));
        assert!(matches!(
            is_analytic(&line(Vec2::new(0.4, -0.5), Vec2::new(0.0, 1.0)), &sphere, 0.0, 1.0),
            Curve::Circle(_)
        ));
    }

    #[test]
    fn the_description_names_the_type_and_its_sizes() {
        let frame = crate::Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        assert_eq!(PCurve::Circle2(Circle2::new(frame, 0.5)).to_string(), "circle2 r=0.5");
    }

    #[test]
    fn the_derivative_is_the_first_of_the_derivatives() {
        let frame = crate::Frame2::new(Vec2::new(1.0, 2.0), Vec2::new(0.0, 1.0), Vec2::new(-1.0, 0.0));
        let c = PCurve::Circle2(Circle2::new(frame, 0.5));
        assert_eq!(c.derivative(1.1), c.derivatives(1.1, 3).at(1));
        let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(3.0, 4.0)));
        assert_eq!(line.derivative(-2.0), Vec2::new(3.0, 4.0));
    }

    #[test]
    fn the_bounds_of_the_higher_derivatives_hold_per_coordinate() {
        use crate::test_support::check_pcurve_bounds_to_fourth;
        let frame = crate::Frame2::new(Vec2::new(1.0, 2.0), Vec2::new(0.6, 0.8), Vec2::new(-0.8, 0.6));
        let line = Line2::new(Vec2::new(0.5, -1.0), Vec2::new(1.0, -2.0));
        assert_eq!(
            line.derivative_bounds_to_fourth(0.0, 3.0),
            Some([Vec2::new(1.0, 2.0), Vec2::ZERO, Vec2::ZERO, Vec2::ZERO])
        );
        let knots = std::sync::Arc::new(
            crate::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("knots"),
        );
        let points = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(1.0, 2.0),
            Vec2::new(2.0, -1.0),
            Vec2::new(3.0, 1.5),
            Vec2::new(4.0, 0.0),
        ];
        let nurbs = NurbsCurve2::new(knots, points, Vec::new()).expect("a cubic");
        let curves = [
            PCurve::Line2(line),
            PCurve::Circle2(Circle2::new(frame, 0.7)),
            PCurve::Ellipse2(Ellipse2::new(frame, 2.0, 0.5)),
            PCurve::Sinusoid2(Sinusoid2::new(Vec2::new(0.3, 1.0), 0.4, 1.5, -0.5)),
            PCurve::Nurbs2(std::sync::Arc::new(nurbs.clone())),
        ];
        for c in &curves {
            check_pcurve_bounds_to_fourth(c, -0.3, 0.9);
            check_pcurve_bounds_to_fourth(c, 0.1, 0.4);
            let ranges = c.derivative_enclosures(0.1, 0.4).expect("a single span");
            for t in pm_numerics::part_bounds(0.1, 0.4, 16) {
                let d = c.derivatives(t, MAX_DERIVATIVE_ORDER);
                for (i, pair) in ranges.iter().take(MAX_DERIVATIVE_ORDER).enumerate() {
                    for (j, bound) in pair.iter().enumerate() {
                        let x = d.at(i + 1).component(j);
                        assert!(bound.lo() <= x && x <= bound.hi(), "{c:?} {t} {i} {j} {x} {bound:?}");
                    }
                }
            }
        }
        assert!(curves.last().unwrap().derivative_enclosures(0.1, 0.9).is_none());
        // Within one knot interval a cubic has no fourth derivative; across the knot its third may jump.
        assert_eq!(
            nurbs.derivative_bounds_to_fourth(0.1, 0.4).expect("bounds")[3],
            Vec2::ZERO
        );
        assert!(
            !nurbs.derivative_bounds_to_fourth(0.1, 0.9).expect("bounds")[3]
                .x
                .is_finite()
        );
    }

    #[test]
    fn eval_on_maps_the_parameter_point_onto_the_surface() {
        let frame = crate::Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(crate::Cylinder::new(frame, 2.0));
        let c = PCurve::Line2(Line2::new(Vec2::new(0.5, -1.0), Vec2::new(1.0, 2.0)));
        let uv = c.eval(0.7);
        assert_eq!(c.eval_on(&cylinder, 0.7), cylinder.eval(uv.x, uv.y));
    }

    #[test]
    fn a_mapped_curve_runs_over_the_scaled_parameter_onto_the_scaled_values() {
        let frame = crate::Frame2::new(Vec2::new(0.5, -0.2), Vec2::new(0.6, 0.8), Vec2::new(-0.8, 0.6));
        let knots = std::sync::Arc::new(
            crate::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("knots"),
        );
        let points = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(1.0, 2.0),
            Vec2::new(2.0, -1.0),
            Vec2::new(3.0, 1.5),
            Vec2::new(4.0, 0.0),
        ];
        let nurbs = NurbsCurve2::new(knots, points, Vec::new()).expect("a cubic");
        let line = PCurve::Line2(Line2::new(Vec2::new(0.5, -1.0), Vec2::new(1.0, 2.0)));
        let circle = PCurve::Circle2(Circle2::new(frame, 0.7));
        let ellipse = PCurve::Ellipse2(Ellipse2::new(frame, 2.0, 0.5));
        let sinusoid = PCurve::Sinusoid2(Sinusoid2::new(Vec2::new(0.3, 1.0), 0.4, 1.5, -0.5));
        let spline = PCurve::Nurbs2(std::sync::Arc::new(nurbs));
        // (curve, along, across): every curve under equal factors and k = 1, a line and a NURBS curve under any.
        let cases = [
            (&line, 2.5, Vec2::new(2.5, 2.5)),
            (&line, 2.5, Vec2::new(1.0, 2.5)),
            (&circle, 1.0, Vec2::new(2.5, 2.5)),
            (&ellipse, 1.0, Vec2::new(0.4, 0.4)),
            (&sinusoid, 1.0, Vec2::new(1.0, 2.5)),
            (&spline, 2.5, Vec2::new(1.0, 2.5)),
            (&spline, 1.0, Vec2::new(1.0, 1.0)),
        ];
        for (curve, along, across) in cases {
            let mapped = curve.mapped(along, across).expect("an image");
            for t in [0.0, 0.3, 0.9] {
                let p = curve.eval(t);
                let q = mapped.eval(along * t);
                assert!(
                    (q - Vec2::new(p.x * across.x, p.y * across.y)).length() < 1e-12,
                    "{curve} at {t}"
                );
            }
        }
        assert_eq!(
            line.mapped(1.0, Vec2::new(1.0, 1.0)),
            Some(line.clone()),
            "the identity keeps the curve"
        );
        // An angle as the parameter takes no factor along, and a circle no unequal factors across.
        assert_eq!(circle.mapped(2.5, Vec2::new(2.5, 2.5)), None);
        assert_eq!(circle.mapped(1.0, Vec2::new(1.0, 2.5)), None);
        assert_eq!(ellipse.mapped(1.0, Vec2::new(2.5, 1.0)), None);
        assert_eq!(sinusoid.mapped(2.5, Vec2::new(1.0, 1.0)), None);
    }
}
