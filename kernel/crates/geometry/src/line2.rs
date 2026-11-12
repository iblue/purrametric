//! The line in the parameter plane: c(t) = origin + t·direction, with a direction of any length.

use std::hash::Hasher;

use pm_numerics::{BitHash, Box2, Range, Vec2, equal_exact};

use crate::analytic_box::{box2, segment};
use crate::derivatives::PCurveDerivatives;
use crate::domain::CurveDomain;
use crate::eval::PCurveEval;
use crate::pcurve::PCurve;
use crate::periodic::{WHOLE_SPAN, single_span};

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
            !equal_exact(&direction, &Vec2::ZERO, "a direction as given, checked as given") && direction.is_finite(),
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

    /// The same line in the parameter s with t = a·s + b: the point at s is the point of this line at a·s + b.
    ///
    /// # Preconditions
    /// `a` is not zero; both are finite.
    pub fn reparametrized(&self, a: f64, b: f64) -> Line2 {
        Line2::new(self.origin + self.direction * b, self.direction * a)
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

    /// |direction| per coordinate, constant.
    fn derivative_bound(&self, _t0: f64, _t1: f64) -> Option<Vec2> {
        Some(Vec2::new(self.direction.x.abs(), self.direction.y.abs()))
    }

    fn second_derivative_bound(&self) -> Option<Vec2> {
        Some(Vec2::ZERO)
    }

    /// |direction| per coordinate in the first, nothing above.
    fn derivative_bounds_to_fourth(&self, t0: f64, t1: f64) -> Option<[Vec2; 4]> {
        let first = self.derivative_bound(t0, t1)?;
        Some([first, Vec2::ZERO, Vec2::ZERO, Vec2::ZERO])
    }

    /// Unbounded.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        CurveDomain::unlimited(t0, t1)
    }

    /// The box of the two ends, exact; also for an unbounded range.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        box2(segment(self.origin, self.direction, t0, t1))
    }

    /// One span.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        single_span(t0, t1)
    }

    /// A single span.
    fn span_at(&self, _t: f64) -> (f64, f64) {
        WHOLE_SPAN
    }

    fn shifted(&self, d: Vec2) -> PCurve {
        PCurve::Line2(Line2::new(self.origin + d, self.direction))
    }

    /// Unbounded: a line is evaluated everywhere.
    fn held_range(&self) -> Range {
        Range::new(f64::NEG_INFINITY, f64::INFINITY)
    }
}

impl BitHash for Line2 {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.origin.bit_hash(state);
        self.direction.bit_hash(state);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{check_pcurve, check_pcurve_derivative_bound, exact_bound};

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
    fn a_reparametrized_line_has_the_point_of_the_mapped_parameter() {
        let line = Line2::new(Vec2::new(1.0, 2.0), Vec2::new(3.0, -1.0));
        let other = line.reparametrized(-0.5, 2.0);
        for s in [-1.0, 0.0, 0.5, 3.0] {
            assert!((other.eval(s) - line.eval(-0.5 * s + 2.0)).length() < 1e-14, "{s}");
        }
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

    #[test]
    fn the_derivative_bound_is_the_direction_per_coordinate() {
        let line = Line2::new(Vec2::new(1.0, -2.0), Vec2::new(-3.0, 0.5));
        let bound = check_pcurve_derivative_bound(&line, -1.0, 4.0, exact_bound());
        assert_eq!(bound, Vec2::new(3.0, 0.5));
        let along_u = Line2::new(Vec2::ZERO, Vec2::new(2.0, 0.0));
        assert_eq!(along_u.derivative_bound(0.0, 1.0), Some(Vec2::new(2.0, 0.0)));
    }
}
