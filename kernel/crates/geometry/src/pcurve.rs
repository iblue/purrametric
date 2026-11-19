//! The enum of all curves in the parameter plane; it forwards every method of [`PCurveEval`] to its variant with one
//! `match`.

use std::fmt;
use std::hash::Hasher;

use pm_numerics::{BitHash, Box2, Range, Vec2, Vec3, same_parameter};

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

    /// The curve moved by `shift` in the parameter plane, with the same parameter: its point at t is that of this
    /// curve plus `shift`. E.g. the curve at a distance from a parameter line of a surface whose parameters measure
    /// lengths, such as a ruling of a cylinder moved around it.
    ///
    /// # Cost
    /// O(1) for the analytic curves; a copy of the control points of a NURBS, which shares its knots.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Line2, PCurve, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// let line = PCurve::Line2(Line2::new(Vec2::new(1.0, 2.0), Vec2::new(0.0, 1.0)));
    /// let moved = line.translated(Vec2::new(0.5, -2.0));
    /// assert_eq!(moved.eval(3.0), Vec2::new(1.5, 3.0));
    /// ```
    pub fn translated(&self, shift: Vec2) -> PCurve {
        let moved = |frame: &Frame2| Frame2::new(frame.origin() + shift, frame.x(), frame.y());
        match self {
            PCurve::Line2(line) => PCurve::Line2(Line2::new(line.origin() + shift, line.direction())),
            PCurve::Circle2(circle) => PCurve::Circle2(Circle2::new(moved(circle.frame()), circle.radius())),
            PCurve::Ellipse2(ellipse) => {
                PCurve::Ellipse2(Ellipse2::new(moved(ellipse.frame()), ellipse.major(), ellipse.minor()))
            }
            PCurve::Sinusoid2(sinusoid) => {
                let (cos, sin) = sinusoid.wave();
                PCurve::Sinusoid2(Sinusoid2::new(sinusoid.origin() + shift, sinusoid.rate(), cos, sin))
            }
            PCurve::Nurbs2(nurbs) => {
                let points = nurbs.points().iter().map(|&point| point + shift).collect();
                let moved = NurbsCurve2::new(nurbs.knots().clone(), points, nurbs.weights().to_vec())
                    .expect("the knots and weights of a valid curve, with as many points as it has");
                PCurve::Nurbs2(std::sync::Arc::new(moved))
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

impl BitHash for PCurve {
    /// The number of the variant, then the variant. A number is never given to another variant: 5 was the side of an
    /// intersection curve, whose curves in the parameter planes are NURBS curves now.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        let variant: u32 = match self {
            PCurve::Line2(_) => 0,
            PCurve::Circle2(_) => 1,
            PCurve::Ellipse2(_) => 2,
            PCurve::Sinusoid2(_) => 3,
            PCurve::Nurbs2(_) => 4,
        };
        variant.bit_hash(state);
        each!(self, x => x.bit_hash(state));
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
}
