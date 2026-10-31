//! The enum of all curves in space; it forwards every method of [`CurveEval`] to its variant with one `match`.

use std::fmt;
use std::hash::Hasher;
use std::sync::Arc;

use pm_numerics::{BitHash, Box3, SolveError, Transform, Vec3};
use pm_trace::{Counter, Trace};

use crate::circle::Circle;
use crate::derivatives::CurveDerivatives;
use crate::domain::CurveDomain;
use crate::ellipse::Ellipse;
use crate::eval::CurveEval;
use crate::frame::{Frame, assert_rigid};
use crate::intersection_curve::IntersectionCurve;
use crate::line::Line;
use crate::normal_cone::NormalCone;
use crate::nurbs::NurbsCurve;
use crate::surface_curve::SurfaceCurve;

/// A curve in space. Only the variants of the types that exist are present; a new type is a new variant.
///
/// Invariant: those of the variant. Cloning is cheap: procedural curves are shared behind an [`Arc`].
///
/// # Cost
/// 128 bytes (the largest analytic variant plus the tag).
#[derive(Clone, Debug, PartialEq)]
pub enum Curve {
    /// A line.
    Line(Line),
    /// A circle.
    Circle(Circle),
    /// An ellipse.
    Ellipse(Ellipse),
    /// A NURBS curve, shared.
    Nurbs(Arc<NurbsCurve>),
    /// The intersection curve of two surfaces, shared.
    Intersection(Arc<IntersectionCurve>),
    /// A curve on a surface, given by a curve in its parameter plane, shared.
    Surface(Arc<SurfaceCurve>),
}

/// Forwards a method to the variant.
macro_rules! each {
    ($self:expr, $c:ident => $body:expr) => {
        match $self {
            Curve::Line($c) => $body,
            Curve::Circle($c) => $body,
            Curve::Ellipse($c) => $body,
            Curve::Nurbs($c) => $body,
            Curve::Intersection($c) => $body,
            Curve::Surface($c) => $body,
        }
    };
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

    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<f64> {
        each!(self, c => c.derivative_bound(t0, t1))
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

    fn part_box(&self, t0: f64, t1: f64) -> Box3 {
        each!(self, c => c.part_box(t0, t1))
    }

    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        each!(self, c => c.length(t0, t1))
    }

    /// Asserts the precondition, a rigid motion, once for every variant (also those without a frame that would
    /// check it), then forwards.
    fn transformed(&self, t: &Transform) -> Curve {
        assert_rigid(t);
        each!(self, c => c.transformed(t))
    }
}

/// A short description for developers (logs, traces, debuggers), e.g. `circle r=5`. Never shown to the user of the
/// application.
impl Curve {
    /// ½ ∫ C × C′ dt over [t0, t1] in closed form: ½ (A × B) for a line from A to B; ½ (o × (B − A) + (x × y)·a·b·(t1 −
    /// t0)) for a circle or an ellipse with centre o, axes x and y and half axes a and b. The curve lies in no
    /// distinguished plane: projected onto a direction, this is the area that the ray from the origin sweeps along the
    /// curve seen along that direction, e.g. its component z for a curve in the plane z = 0. Empty for every other curve,
    /// which has no closed form.
    ///
    /// # Preconditions
    /// `t0` and `t1` are finite.
    ///
    /// # Cost
    /// O(1), two evaluations of the curve.
    pub fn area_vector(&self, t0: f64, t1: f64) -> Option<Vec3> {
        let conic = |frame: &Frame, axes: f64| {
            let chord = self.eval(t1) - self.eval(t0);
            (frame.origin().cross(chord) + frame.x().cross(frame.y()) * axes * (t1 - t0)) * 0.5
        };
        match self {
            Curve::Line(_) => Some(self.eval(t0).cross(self.eval(t1)) * 0.5),
            Curve::Circle(c) => Some(conic(c.frame(), c.radius() * c.radius())),
            Curve::Ellipse(e) => Some(conic(e.frame(), e.major() * e.minor())),
            Curve::Nurbs(_) | Curve::Intersection(_) | Curve::Surface(_) => None,
        }
    }
}

impl fmt::Display for Curve {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Curve::Line(_) => write!(f, "line"),
            Curve::Circle(c) => write!(f, "circle r={}", c.radius()),
            Curve::Ellipse(e) => write!(f, "ellipse a={} b={}", e.major(), e.minor()),
            Curve::Nurbs(c) => write!(f, "{c}"),
            Curve::Intersection(c) => write!(f, "{c}"),
            Curve::Surface(c) => write!(f, "{c}"),
        }
    }
}

impl BitHash for Curve {
    /// The number of the variant in the order of declaration, then the variant.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        let variant: u32 = match self {
            Curve::Line(_) => 0,
            Curve::Circle(_) => 1,
            Curve::Ellipse(_) => 2,
            Curve::Nurbs(_) => 3,
            Curve::Intersection(_) => 4,
            Curve::Surface(_) => 5,
        };
        variant.bit_hash(state);
        each!(self, x => x.bit_hash(state));
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{PI, TAU};

    use pm_numerics::Quadrature;

    use super::*;

    #[test]
    fn the_enum_forwards_to_the_variant() {
        let c = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Y));
        assert_eq!(c.eval(2.0), Vec3::new(1.0, 2.0, 0.0));
        assert_eq!(c.period(), None);
        assert_eq!(c.length(0.0, 3.0), Ok(3.0));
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
    fn a_curve_without_a_closed_form_has_no_area_vector() {
        let k = std::sync::Arc::new(crate::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let nurbs = NurbsCurve::new(k, vec![Vec3::ZERO, Vec3::X], Vec::new()).expect("a regular segment");
        assert_eq!(Curve::Nurbs(Arc::new(nurbs)).area_vector(0.0, 1.0), None);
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
    fn the_derivative_is_the_first_of_the_derivatives() {
        let frame = crate::Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let c = Curve::Ellipse(Ellipse::new(frame, 5.0, 1.5));
        assert_eq!(c.derivative(0.4), c.derivatives(0.4, 2).at(1));
        assert_eq!(Curve::Line(Line::new(Vec3::ZERO, Vec3::Y)).derivative(7.0), Vec3::Y);
    }
}
