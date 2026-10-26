//! The circle in the parameter plane: c(t) = o + ρ·(cos t·x + sin t·y).

use std::f64::consts::TAU;

use pm_numerics::{Box2, Vec2, sin_cos};

use crate::analytic_box::{box2, conic_range};
use crate::derivatives::PCurveDerivatives;
use crate::domain::CurveDomain;
use crate::eval::PCurveEval;
use crate::frame::Frame2;
use crate::pcurve::PCurve;
use crate::periodic::angle_spans;
use crate::sphere::trig_derivatives;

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
            radius > 0.0 && radius.is_finite(),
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
}

impl PCurveEval for Circle2 {
    fn eval(&self, t: f64) -> Vec2 {
        let (s, c) = sin_cos(t);
        self.frame.origin() + (self.frame.x() * c + self.frame.y() * s) * self.radius
    }

    /// c^(k) = ρ·(cos^(k) t·x + sin^(k) t·y).
    fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives {
        let mut d = PCurveDerivatives::new(order);
        d.set(0, self.eval(t));
        for k in 1..=order {
            let (c, s) = trig_derivatives(t, k);
            d.set(k, (self.frame.x() * c + self.frame.y() * s) * self.radius);
        }
        d
    }

    fn period(&self) -> Option<f64> {
        Some(TAU)
    }

    /// Periodic.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        CurveDomain::unlimited(t0, t1)
    }

    /// Exact from the extremes of the arc.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        let (o, x, y, r) = (self.frame.origin(), self.frame.x(), self.frame.y(), self.radius);
        box2([
            conic_range(o.x, x.x * r, y.x * r, t0, t1),
            conic_range(o.y, x.y * r, y.y * r, t0, t1),
        ])
    }

    /// Quarters of the period.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        angle_spans(t0, t1)
    }

    fn shifted(&self, d: Vec2) -> PCurve {
        PCurve::Circle2(Circle2::new(self.frame.shifted(d), self.radius))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::check_pcurve;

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
}
