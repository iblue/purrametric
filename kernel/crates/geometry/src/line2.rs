//! The line in the parameter plane: c(t) = origin + t·direction, with a direction of any length.

use pm_numerics::{Box2, Vec2};

use crate::analytic_box::{Range, box2, scaled};
use crate::derivatives::PCurveDerivatives;
use crate::domain::CurveDomain;
use crate::eval::PCurveEval;
use crate::pcurve::PCurve;
use crate::periodic::single_span;

/// The whole line through `origin` along `direction`. The direction may have any length, because a curve in the
/// parameter plane takes over the parameter of its edge: e.g. the line of a helix on a cylinder, whose speed in u and
/// in v follows from the pitch.
///
/// Invariant: `direction` is not zero and finite. Established by [`Line2::new`].
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line2 {
    origin: Vec2,
    direction: Vec2,
}

impl Line2 {
    /// The line through `origin` along `direction`.
    ///
    /// # Preconditions
    /// `direction` is not zero and finite.
    pub fn new(origin: Vec2, direction: Vec2) -> Line2 {
        assert!(
            direction != Vec2::ZERO && direction.x.is_finite() && direction.y.is_finite(),
            "the direction of a line in the plane is finite and not zero, got {direction:?}"
        );
        Line2 { origin, direction }
    }

    /// The point at t = 0.
    pub fn origin(&self) -> Vec2 {
        self.origin
    }

    /// The direction, the derivative by t.
    pub fn direction(&self) -> Vec2 {
        self.direction
    }
}

impl PCurveEval for Line2 {
    fn eval(&self, t: f64) -> Vec2 {
        self.origin + self.direction * t
    }

    /// c′ = direction; every higher derivative is zero.
    fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives {
        let mut d = PCurveDerivatives::new(order);
        d.set(0, self.eval(t));
        if order >= 1 {
            d.set(1, self.direction);
        }
        d
    }

    fn period(&self) -> Option<f64> {
        None
    }

    /// Unbounded.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        CurveDomain::unlimited(t0, t1)
    }

    /// The box of the two ends, exact; also for an unbounded range.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        box2([
            Range::point(self.origin.x).plus(scaled(t0, t1, self.direction.x)),
            Range::point(self.origin.y).plus(scaled(t0, t1, self.direction.y)),
        ])
    }

    /// One span.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        single_span(t0, t1)
    }

    fn shifted(&self, d: Vec2) -> PCurve {
        PCurve::Line2(Line2::new(self.origin + d, self.direction))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::check_pcurve;

    #[test]
    fn derivatives_and_box() {
        let l = Line2::new(Vec2::new(1.0, -2.0), Vec2::new(0.0, 3.0));
        check_pcurve(&l, -1.0, 2.0);
        assert_eq!(l.spans(-1.0, 2.0), vec![-1.0, 2.0]);
        let b = l.bounding_box(f64::NEG_INFINITY, 0.0);
        assert_eq!(b.min, Vec2::new(1.0, f64::NEG_INFINITY));
        assert_eq!(b.max, Vec2::new(1.0, -2.0));
    }

    #[test]
    fn shifted_moves_the_origin() {
        let l = Line2::new(Vec2::new(1.0, -2.0), Vec2::new(0.5, 3.0));
        let PCurve::Line2(m) = l.shifted(Vec2::new(2.0, 0.0)) else {
            panic!("a shifted line stays a line");
        };
        assert_eq!(m.origin(), Vec2::new(3.0, -2.0));
        assert_eq!(m.direction(), l.direction());
    }
}
