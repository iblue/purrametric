//! The ellipse in the parameter plane: c(t) = o + a·cos t·x + b·sin t·y.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_numerics::{Box2, Range, Vec2, compare_exact, cos_sin_derivative, sin_cos};

use crate::analytic_box::{box2, conic_box, conic_derivative_extent};
use crate::derivatives::PCurveDerivatives;
use crate::domain::CurveDomain;
use crate::ellipse::PrincipalAxes;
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

    /// The ellipse c(t) = `centre` + p · cos t + r · sin t of the two conjugate semi-diameters p and r, e.g. the image
    /// of a circle under an affine map of the plane, as [`crate::Ellipse::from_conjugate_diameters`] in space: its
    /// frame is mirrored where r lies clockwise of p, so that it runs the same way.
    ///
    /// # Returns
    /// The ellipse and the shift of the parameter: the point at t above is the point of the ellipse at t + shift.
    ///
    /// # Preconditions
    /// p and r are not parallel (p × r ≠ 0).
    ///
    /// # Cost
    /// O(1): an arc tangent, a sine and a cosine, four square roots.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Ellipse2, PCurveEval};
    /// use pm_numerics::{Vec2, sin_cos};
    ///
    /// // A circle of radius 1 stretched by 2 along x and sheared: its image through the conjugate semi-diameters.
    /// let (p, r) = (Vec2::new(2.0, 0.0), Vec2::new(0.5, -1.0));
    /// let (ellipse, shift) = Ellipse2::from_conjugate_diameters(Vec2::new(1.0, 1.0), p, r);
    /// let (s, c) = sin_cos(0.8);
    /// assert!(ellipse.eval(0.8 + shift).coincides(Vec2::new(1.0, 1.0) + p * c + r * s, 1e-12));
    /// assert!(ellipse.frame().is_mirrored());
    /// ```
    pub fn from_conjugate_diameters(centre: Vec2, p: Vec2, r: Vec2) -> (Ellipse2, f64) {
        assert!(
            compare_exact(
                p.cross(r),
                0.0,
                "the precondition that the semi-diameters are not parallel, as given"
            ) != Ordering::Equal,
            "the conjugate semi-diameters of an ellipse are not parallel, got {p:?} and {r:?}"
        );
        let axes = PrincipalAxes::of(p, r);
        let x = axes
            .major
            .normalized()
            .expect("the major semi-axis of an ellipse is not zero");
        let y = axes
            .minor
            .normalized()
            .expect("the minor semi-axis of semi-diameters that are not parallel is not zero");
        (Ellipse2::new(Frame2::new(centre, x, y), axes.a, axes.b), axes.shift)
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

    /// The derivative of the order `k` at t, in closed form for every order: c^(k) = a·cos^(k) t·x + b·sin^(k) t·y.
    ///
    /// # Preconditions
    /// `k` ≥ 1.
    pub(crate) fn derivative_of_order(&self, t: f64, k: usize) -> Vec2 {
        let (c, s) = cos_sin_derivative(t, k);
        self.frame.x() * (self.major * c) + self.frame.y() * (self.minor * s)
    }
}

impl PCurveEval for Ellipse2 {
    fn eval(&self, t: f64) -> Vec2 {
        let (s, c) = sin_cos(t);
        self.frame.origin() + self.frame.x() * (self.major * c) + self.frame.y() * (self.minor * s)
    }

    /// [`Ellipse2::derivative_of_order`] of every order.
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

#[cfg(test)]
mod tests {
    use pm_numerics::sqrt;

    use super::*;
    use crate::test_support::{check_pcurve, check_pcurve_derivative_bound, exact_bound};

    #[test]
    fn conjugate_semi_diameters_give_the_ellipse_through_them() {
        let centre = Vec2::new(0.5, -1.0);
        for (p, r) in [
            (Vec2::new(2.0, 0.0), Vec2::new(0.0, 1.0)),
            (Vec2::new(1.0, 1.0), Vec2::new(-0.3, 0.7)),
            (Vec2::new(1.0, 0.0), Vec2::new(0.5, -2.0)),
            (Vec2::new(0.0, 1.0), Vec2::new(-1.0, 0.0)),
        ] {
            let (ellipse, shift) = Ellipse2::from_conjugate_diameters(centre, p, r);
            assert!(ellipse.major() >= ellipse.minor());
            assert_eq!(ellipse.frame().is_mirrored(), p.cross(r) < 0.0);
            for i in 0..12 {
                let t = i as f64 * 0.5;
                let (s, c) = sin_cos(t);
                assert!((ellipse.eval(t + shift) - (centre + p * c + r * s)).length() < 1e-12);
            }
        }
    }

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
