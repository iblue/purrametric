//! The circle in the parameter plane: c(t) = o + ρ·(cos t·x + sin t·y).

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_numerics::{Box2, Range, Vec2, compare_exact};

use crate::analytic_box::{box2, conic_box, conic_derivative_extent};
use crate::derivatives::PCurveDerivatives;
use crate::domain::CurveDomain;
use crate::eval::PCurveEval;
use crate::frame::Frame2;
use crate::pcurve::PCurve;
use crate::periodic::{angle_span_at, angle_spans};

/// The circle around the origin of `frame` with the given radius. A mirrored frame makes it run clockwise in (u, v),
/// so that it keeps the parameter of its circle in space when that circle's axis points against the normal of the
/// plane. Periodic with 2π.
///
/// Invariant: `radius` > 0 and finite. Established by [`Circle2::new`]. Fills a gap: the invariant of the radius
/// is that of the circle in space.
///
/// # Cost
/// 56 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle2 {
    frame: Frame2,
    radius: f64,
}

impl Circle2 {
    /// The circle of `frame` with `radius`.
    ///
    /// # Preconditions
    /// `radius` > 0 and finite.
    pub fn new(frame: Frame2, radius: f64) -> Circle2 {
        assert!(
            compare_exact(radius, 0.0, "a radius as given, checked as the invariant of the type") == Ordering::Greater
                && radius.is_finite(),
            "the radius of a circle is positive, got {radius}"
        );
        Circle2 { frame, radius }
    }

    /// The frame: origin in the centre, x at t = 0.
    pub fn frame(&self) -> &Frame2 {
        &self.frame
    }

    /// The radius.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// The derivative of the order `k` at t, in closed form for every order: c^(k) = ρ·(cos^(k) t·x + sin^(k) t·y).
    ///
    /// # Preconditions
    /// `k` ≥ 1.
    pub(crate) fn derivative_of_order(&self, t: f64, k: usize) -> Vec2 {
        self.frame.radial_derivative(t, k) * self.radius
    }
}

impl PCurveEval for Circle2 {
    fn eval(&self, t: f64) -> Vec2 {
        self.frame.origin() + self.frame.radial(t) * self.radius
    }

    /// [`Circle2::derivative_of_order`] of every order.
    fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives {
        let mut d = PCurveDerivatives::new(order);
        d.set(0, self.eval(t));
        for k in 1..=order {
            d.set(k, self.derivative_of_order(t, k));
        }
        d
    }

    fn period(&self) -> Option<f64> {
        Some(TAU)
    }

    /// Exact per coordinate: the derivative is the arc ρ·(−sin t·x + cos t·y) ([`conic_derivative_extent`]).
    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<Vec2> {
        let f = &self.frame;
        let [u, v] = conic_derivative_extent(f.x() * self.radius, f.y() * self.radius, t0, t1);
        Some(Vec2::new(u, v))
    }

    /// c″ = −(c − centre): the radius bounds every coordinate.
    fn second_derivative_bound(&self) -> Option<Vec2> {
        Some(Vec2::new(self.radius, self.radius))
    }

    /// Every derivative ρ·(cos⁽ᵏ⁾ t·x + sin⁽ᵏ⁾ t·y) is a sinusoid in each coordinate with the amplitude ρ·|(x_c, y_c)|.
    fn derivative_bounds_to_fourth(&self, _t0: f64, _t1: f64) -> Option<[Vec2; 4]> {
        let (x, y) = (self.frame.x(), self.frame.y());
        let amplitude = Vec2::new(Vec2::new(x.x, y.x).length(), Vec2::new(x.y, y.y).length()) * self.radius;
        Some([amplitude; 4])
    }

    /// Periodic.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        CurveDomain::unlimited(t0, t1)
    }

    /// Exact from the extremes of the arc.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        let f = &self.frame;
        box2(conic_box(f.origin(), f.x() * self.radius, f.y() * self.radius, t0, t1))
    }

    /// Quarters of the period.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        angle_spans(t0, t1)
    }

    /// A quarter period.
    fn span_at(&self, t: f64) -> (f64, f64) {
        angle_span_at(t)
    }

    fn shifted(&self, d: Vec2) -> PCurve {
        PCurve::Circle2(Circle2::new(self.frame.shifted(d), self.radius))
    }

    /// Unbounded: a circle is evaluated everywhere.
    fn held_range(&self) -> Range {
        Range::new(f64::NEG_INFINITY, f64::INFINITY)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{check_pcurve, check_pcurve_derivative_bound, exact_bound};

    #[test]
    fn derivatives_and_box_also_clockwise() {
        for y in [Vec2::new(0.0, 1.0), Vec2::new(0.0, -1.0)] {
            let c = Circle2::new(Frame2::new(Vec2::new(1.0, 2.0), Vec2::new(1.0, 0.0), y), 0.5);
            check_pcurve(&c, -1.0, 2.0);
            check_pcurve(&c, 0.0, 7.0);
        }
    }

    #[test]
    fn shifted_moves_the_centre() {
        let c = Circle2::new(Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)), 1.0);
        let moved = c.shifted(Vec2::new(TAU, 0.0));
        assert!((moved.eval(0.3) - (c.eval(0.3) + Vec2::new(TAU, 0.0))).length() < 1e-15);
    }

    #[test]
    fn the_derivative_bound_is_exact_per_coordinate() {
        // A frame turned by 0.5: c′(t) = ρ·(−sin(t + 0.5), cos(t + 0.5)). Over a whole turn each coordinate reaches
        // the radius; over [0.1, 0.4] u′ is largest at the end, v′ at the start.
        let (s, c) = pm_numerics::sin_cos(0.5);
        let frame = Frame2::new(Vec2::new(1.0, 2.0), Vec2::new(c, s), Vec2::new(-s, c));
        let circle = Circle2::new(frame, 1.5);
        let whole = check_pcurve_derivative_bound(&circle, 0.0, TAU, exact_bound());
        assert!(
            (whole.x - 1.5).abs() < 1e-15 && (whole.y - 1.5).abs() < 1e-15,
            "{whole:?}"
        );
        // Over the arc the bounds lie at the values at its ends, rounded outward by the error bound of the sine.
        let arc = check_pcurve_derivative_bound(&circle, 0.1, 0.4, exact_bound());
        let (x, y) = (1.5 * pm_numerics::sin(0.9), 1.5 * pm_numerics::cos(0.6));
        assert!(arc.x >= x && arc.x - x < 1e-14, "{arc:?}");
        assert!(arc.y >= y && arc.y - y < 1e-14, "{arc:?}");
    }
}
