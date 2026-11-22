//! The enum of all curves in the parameter plane; it forwards every method of [`PCurveEval`] to its variant with one
//! `match`.

use std::cmp::Ordering;
use std::fmt;

use pm_numerics::{Box2, Range, Vec2, Vec3, compare_exact, same_parameter};

use crate::circle2::Circle2;
use crate::derivatives::PCurveDerivatives;
use crate::domain::CurveDomain;
use crate::ellipse2::Ellipse2;
use crate::eval::{PCurveEval, SurfaceEval};
use crate::frame::Frame2;
use crate::line2::Line2;
use crate::nurbs::NurbsCurve2;
use crate::sinusoid2::Sinusoid2;
use crate::surface::Surface;

/// A curve in the parameter plane of a surface. Only the variants of the types that exist are present.
///
/// Invariant: those of the variant. Cloning is cheap.
///
/// # Cost
/// 72 bytes (the largest variant plus the tag).
#[derive(Clone, Debug, PartialEq)]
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

impl PCurve {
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
    fn the_enum_forwards_to_the_variant() {
        let c = PCurve::Line2(Line2::new(Vec2::new(1.0, 0.0), Vec2::new(0.0, 2.0)));
        assert_eq!(c.eval(1.5), Vec2::new(1.0, 3.0));
        assert_eq!(c.shifted(Vec2::new(1.0, 1.0)).eval(0.0), Vec2::new(2.0, 1.0));
        assert!(std::mem::size_of::<PCurve>() <= 72);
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
        }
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
