//! The sinusoid in the parameter plane: c(t) = o + (w·t, a·cos t + b·sin t). The curve of an oblique plane section of
//! a cylinder in its parameter plane: the section runs once around the axis per period, so the angle u grows linearly,
//! and its height v along the axis is a sinusoid of the angle. It is exact, needs no fit, evaluates with one sine and
//! cosine, and has an exact box and spans.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_numerics::{Box2, Range, Vec2, compare_exact, cos_sin_derivative, sin_cos};

use crate::analytic_box::{box2, conic_derivative_extent};
use crate::derivatives::PCurveDerivatives;
use crate::domain::CurveDomain;
use crate::eval::PCurveEval;
use crate::pcurve::PCurve;
use crate::periodic::{angle_span_at, angle_spans};
use crate::wave::Wave;

/// The sinusoid through `origin` at t = 0 shifted by its wave: u = o_u + w·t, v = o_v + a·cos t + b·sin t. It winds
/// by (2π·w, 0) per period 2π, so it has no period of its own (see [`PCurveEval::repeat`]).
///
/// Invariant: w is finite and not zero; a and b are finite. Established by [`Sinusoid2::new`].
///
/// # Cost
/// 40 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sinusoid2 {
    origin: Vec2,
    rate: f64,
    cos: f64,
    sin: f64,
}

impl Sinusoid2 {
    /// The sinusoid with u = `origin.x` + `rate`·t and v = `origin.y` + `cos`·cos t + `sin`·sin t.
    ///
    /// # Preconditions
    /// `rate` is finite and not zero; `cos` and `sin` are finite.
    pub fn new(origin: Vec2, rate: f64, cos: f64, sin: f64) -> Sinusoid2 {
        assert!(
            compare_exact(rate, 0.0, "a rate as given, checked as the invariant of the type") != Ordering::Equal
                && rate.is_finite()
                && cos.is_finite()
                && sin.is_finite(),
            "a sinusoid runs along u at a finite rate with a finite wave, got rate {rate}, wave ({cos}, {sin})"
        );
        Sinusoid2 { origin, rate, cos, sin }
    }

    /// (u, v) at t = 0 without the wave.
    pub fn origin(&self) -> Vec2 {
        self.origin
    }

    /// du/dt.
    pub fn rate(&self) -> f64 {
        self.rate
    }

    /// The coefficients (a, b) of cos t and sin t in v.
    pub fn wave(&self) -> (f64, f64) {
        (self.cos, self.sin)
    }

    /// The same sinusoid in the parameter s with t = s + `b`: the point at s is the point of this sinusoid at s + b.
    /// The wave turns by b: a·cos(s + b) + b′·sin(s + b) = (a·cos b + b′·sin b)·cos s + (b′·cos b − a·sin b)·sin s.
    ///
    /// # Preconditions
    /// `b` is finite.
    ///
    /// # Cost
    /// O(1): one sine and cosine.
    pub fn reparametrized(&self, b: f64) -> Sinusoid2 {
        let (s, c) = sin_cos(b);
        Sinusoid2::new(
            self.origin + Vec2::new(self.rate * b, 0.0),
            self.rate,
            self.cos * c + self.sin * s,
            self.sin * c - self.cos * s,
        )
    }

    /// The derivative of the order `k` at t, in closed form for every order: u′ = w and u⁽ᵏ⁾ = 0 above;
    /// v⁽ᵏ⁾ = a·cos⁽ᵏ⁾ t + b·sin⁽ᵏ⁾ t.
    ///
    /// # Preconditions
    /// `k` ≥ 1.
    pub(crate) fn derivative_of_order(&self, t: f64, k: usize) -> Vec2 {
        let (c, s) = cos_sin_derivative(t, k);
        let u = if k == 1 { self.rate } else { 0.0 };
        Vec2::new(u, self.cos * c + self.sin * s)
    }
}

impl PCurveEval for Sinusoid2 {
    fn eval(&self, t: f64) -> Vec2 {
        let (s, c) = sin_cos(t);
        self.origin + Vec2::new(self.rate * t, self.cos * c + self.sin * s)
    }

    /// [`Sinusoid2::derivative_of_order`] of every order.
    fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives {
        let mut d = PCurveDerivatives::new(order);
        d.set(0, self.eval(t));
        for k in 1..=order {
            d.set(k, self.derivative_of_order(t, k));
        }
        d
    }

    /// None: u winds by 2π·w per period.
    fn period(&self) -> Option<f64> {
        None
    }

    /// 2π: one turn around the cylinder.
    fn repeat(&self) -> Option<f64> {
        Some(TAU)
    }

    /// 2π·rate along u per turn.
    fn repeat_shift(&self) -> Option<Vec2> {
        Some(Vec2::new(self.rate * TAU, 0.0))
    }

    /// Exact: |w| in u; in v the extent of the wave −a·sin t + b·cos t over the range ([`conic_derivative_extent`]).
    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<Vec2> {
        let [v] = conic_derivative_extent([self.cos], [self.sin], t0, t1);
        Some(Vec2::new(self.rate.abs(), v))
    }

    /// u is linear; v″ = −(a·cos t + b·sin t), of the amplitude of the wave.
    fn second_derivative_bound(&self) -> Option<Vec2> {
        Some(Vec2::new(0.0, Vec2::new(self.cos, self.sin).length()))
    }

    /// u is linear, |w| in the first and nothing above; every derivative of v is a sinusoid of the amplitude of the
    /// wave.
    fn derivative_bounds_to_fourth(&self, _t0: f64, _t1: f64) -> Option<[Vec2; 4]> {
        let wave = Vec2::new(self.cos, self.sin).length();
        let higher = Vec2::new(0.0, wave);
        Some([Vec2::new(self.rate.abs(), wave), higher, higher, higher])
    }

    /// Defined everywhere.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        CurveDomain::unlimited(t0, t1)
    }

    /// Exact: u from the ends, v from the ends and the extremes of the wave in the range.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        let u = Range::point(self.origin.x).plus(Range::spanning(t0, t1).scaled(self.rate));
        box2([u, Wave::new(self.origin.y, self.cos, self.sin).range(t0, t1)])
    }

    /// Quarters of the period, as for a circle.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        angle_spans(t0, t1)
    }

    /// A quarter period.
    fn span_at(&self, t: f64) -> (f64, f64) {
        angle_span_at(t)
    }

    fn shifted(&self, d: Vec2) -> PCurve {
        PCurve::Sinusoid2(Sinusoid2::new(self.origin + d, self.rate, self.cos, self.sin))
    }

    /// Unbounded: a sinusoid is evaluated everywhere.
    fn held_range(&self) -> Range {
        Range::new(f64::NEG_INFINITY, f64::INFINITY)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{check_pcurve, check_pcurve_derivative_bound, exact_bound};

    #[test]
    fn a_reparametrized_sinusoid_is_the_same_curve_at_the_shifted_parameter() {
        let s = Sinusoid2::new(Vec2::new(0.3, 2.0), -1.5, 1.5, -0.7);
        for b in [0.0, 0.4, -2.0, 7.0] {
            let shifted = s.reparametrized(b);
            assert_eq!(shifted.rate(), s.rate());
            for i in 0..=10 {
                let t = -1.0 + 0.3 * f64::from(i);
                assert!(shifted.eval(t).coincides(s.eval(t + b), 1e-12), "shift {b} at {t}");
            }
        }
    }

    #[test]
    fn derivatives_box_and_winding() {
        let s = Sinusoid2::new(Vec2::new(0.3, 2.0), -1.0, 1.5, -0.7);
        check_pcurve(&s, -1.0, 2.0);
        check_pcurve(&s, 0.0, 7.0);
        check_pcurve(&s, 0.2, 0.4);
        assert_eq!(s.period(), None);
        assert_eq!(s.repeat(), Some(TAU));
        // One period on: u moved by 2π·w, v the same.
        let step = s.eval(1.1 + TAU) - s.eval(1.1);
        assert!((step - Vec2::new(-TAU, 0.0)).length() < 1e-12, "{step:?}");
        assert_eq!(s.repeat_shift(), Some(Vec2::new(-TAU, 0.0)));
        let moved = s.shifted(Vec2::new(TAU, 0.5));
        assert!((moved.eval(1.0) - s.eval(1.0) - Vec2::new(TAU, 0.5)).length() < 1e-15);
    }

    #[test]
    fn the_box_of_a_whole_period_holds_the_amplitude() {
        let s = Sinusoid2::new(Vec2::new(0.0, 1.0), 1.0, 3.0, 4.0);
        let b = s.bounding_box(0.0, TAU);
        assert!((b.min.y - (1.0 - 5.0)).abs() < 1e-12 && (b.max.y - (1.0 + 5.0)).abs() < 1e-12);
        assert!((b.min.x - 0.0).abs() < 1e-12 && (b.max.x - TAU).abs() < 1e-12);
    }

    #[test]
    fn the_derivative_bound_is_the_rate_and_the_extent_of_the_wave() {
        let s = Sinusoid2::new(Vec2::new(0.5, 1.0), -2.0, 0.3, 0.4);
        let whole = check_pcurve_derivative_bound(&s, 0.0, TAU, exact_bound());
        assert!(
            (whole.x - 2.0).abs() < 1e-15 && (whole.y - 0.5).abs() < 1e-15,
            "{whole:?}"
        );
        check_pcurve_derivative_bound(&s, 1.0, 1.5, exact_bound());
    }
}
