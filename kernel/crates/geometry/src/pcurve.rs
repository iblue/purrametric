//! The enum of all curves in the parameter plane; it forwards every method of [`PCurveEval`] to its variant with one
//! `match`.

use std::fmt;

use pm_numerics::{Box2, Vec2};

use crate::circle2::Circle2;
use crate::derivatives::PCurveDerivatives;
use crate::domain::CurveDomain;
use crate::ellipse2::Ellipse2;
use crate::eval::PCurveEval;
use crate::line2::Line2;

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
}

/// Forwards a method to the variant.
macro_rules! each {
    ($self:expr, $c:ident => $body:expr) => {
        match $self {
            PCurve::Line2($c) => $body,
            PCurve::Circle2($c) => $body,
            PCurve::Ellipse2($c) => $body,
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

    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        each!(self, c => c.domain(t0, t1))
    }

    fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        each!(self, c => c.bounding_box(t0, t1))
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        each!(self, c => c.spans(t0, t1))
    }

    fn shifted(&self, d: Vec2) -> PCurve {
        each!(self, c => c.shifted(d))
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
}
