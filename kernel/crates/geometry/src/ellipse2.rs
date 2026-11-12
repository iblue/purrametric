//! The ellipse in the parameter plane: c(t) = o + a·cos t·x + b·sin t·y.

use std::cmp::Ordering;
use std::f64::consts::TAU;
use std::hash::Hasher;

use pm_numerics::{BitHash, Box2, Range, Vec2, compare_exact, cos_sin_derivative, sin_cos};

use crate::analytic_box::{box2, conic_box, conic_derivative_extent};
use crate::derivatives::PCurveDerivatives;
use crate::domain::CurveDomain;
use crate::eval::PCurveEval;
use crate::frame::Frame2;
use crate::pcurve::PCurve;
use crate::periodic::{angle_span_at, angle_spans};

/// The ellipse around the origin of `frame` with the semi-axis `major` a along x and `minor` b along y; clockwise for
/// a mirrored frame. Periodic with 2π.
///
/// Invariant: a ≥ b > 0, both finite. Established by [`Ellipse2::new`]. Fills a gap: the invariant is that of the
/// ellipse in space.
///
/// # Cost
/// 64 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse2 {
    frame: Frame2,
    major: f64,
    minor: f64,
}

impl Ellipse2 {
    /// The ellipse of `frame` with the semi-axes `major` and `minor`.
    ///
    /// # Preconditions
    /// `major` ≥ `minor` > 0, both finite.
    pub fn new(frame: Frame2, major: f64, minor: f64) -> Ellipse2 {
        assert!(
            compare_exact(major, minor, "semi-axes as given, checked as the invariant of the type") != Ordering::Less
                && compare_exact(minor, 0.0, "a semi-axis as given, checked as the invariant of the type")
                    == Ordering::Greater
                && major.is_finite(),
            "the semi-axes of an ellipse satisfy major >= minor > 0, got {major} and {minor}"
        );
        Ellipse2 { frame, major, minor }
    }

    /// The frame: origin in the centre, x along the major axis.
    pub fn frame(&self) -> &Frame2 {
        &self.frame
    }

    /// The semi-axis a along x.
    pub fn major(&self) -> f64 {
        self.major
    }

    /// The semi-axis b along y.
    pub fn minor(&self) -> f64 {
        self.minor
    }
}

impl PCurveEval for Ellipse2 {
    fn eval(&self, t: f64) -> Vec2 {
        let (s, c) = sin_cos(t);
        self.frame.origin() + self.frame.x() * (self.major * c) + self.frame.y() * (self.minor * s)
    }

    /// c^(k) = a·cos^(k) t·x + b·sin^(k) t·y.
    fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives {
        let mut d = PCurveDerivatives::new(order);
        d.set(0, self.eval(t));
        for k in 1..=order {
            let (c, s) = cos_sin_derivative(t, k);
            d.set(k, self.frame.x() * (self.major * c) + self.frame.y() * (self.minor * s));
        }
        d
    }

    fn period(&self) -> Option<f64> {
        Some(TAU)
    }

    /// Exact per coordinate: the derivative is the arc −a·sin t·x + b·cos t·y ([`conic_derivative_extent`]).
    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<Vec2> {
        let f = &self.frame;
        let [u, v] = conic_derivative_extent(f.x() * self.major, f.y() * self.minor, t0, t1);
        Some(Vec2::new(u, v))
    }

    /// c″ = −(c − centre): the sum of the semi-axes bounds every coordinate.
    fn second_derivative_bound(&self) -> Option<Vec2> {
        let bound = self.major + self.minor;
        Some(Vec2::new(bound, bound))
    }

    /// Every derivative a·cos⁽ᵏ⁾ t·x + b·sin⁽ᵏ⁾ t·y is a sinusoid in each coordinate with the amplitude |(a·x_c,
    /// b·y_c)|.
    fn derivative_bounds_to_fourth(&self, _t0: f64, _t1: f64) -> Option<[Vec2; 4]> {
        let (x, y) = (self.frame.x() * self.major, self.frame.y() * self.minor);
        Some([Vec2::new(Vec2::new(x.x, y.x).length(), Vec2::new(x.y, y.y).length()); 4])
    }

    /// Periodic.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        CurveDomain::unlimited(t0, t1)
    }

    /// Exact from the extremes per axis.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        let f = &self.frame;
        box2(conic_box(f.origin(), f.x() * self.major, f.y() * self.minor, t0, t1))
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
        PCurve::Ellipse2(Ellipse2::new(self.frame.shifted(d), self.major, self.minor))
    }

    /// Unbounded: an ellipse is evaluated everywhere.
    fn held_range(&self) -> Range {
        Range::new(f64::NEG_INFINITY, f64::INFINITY)
    }
}

impl BitHash for Ellipse2 {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.frame.bit_hash(state);
        self.major.bit_hash(state);
        self.minor.bit_hash(state);
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::sqrt;

    use super::*;
    use crate::test_support::{check_pcurve, check_pcurve_derivative_bound, exact_bound};

    #[test]
    fn derivatives_and_box() {
        let r = 1.0 / sqrt(2.0);
        let e = Ellipse2::new(
            Frame2::new(Vec2::new(1.0, 2.0), Vec2::new(r, r), Vec2::new(r, -r)),
            2.0,
            0.5,
        );
        check_pcurve(&e, -1.0, 2.0);
        check_pcurve(&e, 0.0, 7.0);
        assert_eq!(e.period(), Some(TAU));
        let moved = e.shifted(Vec2::new(0.0, 1.0));
        assert!((moved.eval(1.0) - e.eval(1.0) - Vec2::new(0.0, 1.0)).length() < 1e-15);
    }

    #[test]
    fn the_derivative_bound_is_exact_per_coordinate() {
        let frame = Frame2::new(Vec2::new(-1.0, 0.5), Vec2::new(0.6, 0.8), Vec2::new(-0.8, 0.6));
        let ellipse = Ellipse2::new(frame, 3.0, 1.0);
        for (t0, t1) in [(0.0, TAU), (0.2, 1.1), (-2.0, -0.5)] {
            check_pcurve_derivative_bound(&ellipse, t0, t1, exact_bound());
        }
        // Over a whole turn the derivative −3·sin t·x + cos t·y reaches √(9·x_k² + y_k²) in coordinate k.
        let whole = ellipse.derivative_bound(0.0, TAU).expect("a bound");
        assert!((whole.x - sqrt(9.0 * 0.36 + 0.64)).abs() < 1e-14, "{whole:?}");
        assert!((whole.y - sqrt(9.0 * 0.64 + 0.36)).abs() < 1e-14, "{whole:?}");
    }
}
