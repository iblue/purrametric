//! The circle in space: C(t) = o + ρ·r(t), t the angle.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, Range, SolveError, Transform, UpperBound, Vec3, classify, compare_exact,
    larger_exact,
};

use crate::analytic_box::{box3, conic_box};
use crate::curve::Curve;
use crate::derivatives::CurveDerivatives;
use crate::domain::CurveDomain;
use crate::ellipse::{conic_speed, conic_tangent_cone};
use crate::eval::CurveEval;
use crate::frame::Frame;
use crate::normal_cone::NormalCone;
use crate::periodic::{angle_span_at, angle_spans};

/// The circle around the origin of `frame` in the plane of x and y, with the given radius, running from x towards y.
/// Periodic with 2π.
///
/// Invariant: `radius` > 0 and finite; the frame is right-handed, so the circle runs counterclockwise about its z axis.
/// Established by [`Circle::new`].
///
/// # Cost
/// 112 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle {
    frame: Frame,
    radius: f64,
}

impl Circle {
    /// The circle about the origin of `frame` in the plane of its x and y axes with `radius`, C(t) = o + ρ·(cos t·x +
    /// sin t·y). A mirrored frame is taken right-handed ([`Frame::right_handed`]): the same points at the same
    /// parameters.
    ///
    /// # Parameters
    /// - `frame`: the centre, the direction x of t = 0 and the direction y of t = π/2; its z axis is the axis the
    ///   circle runs counterclockwise about, or that axis turned around if the frame is mirrored.
    /// - `radius`: the radius ρ, in model units.
    ///
    /// # Returns
    /// The circle, with a right-handed frame.
    ///
    /// # Preconditions
    /// `radius` > 0 and finite.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, CurveEval, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// let circle = Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 2.0);
    /// assert_eq!(circle.eval(0.0), Vec3::new(2.0, 0.0, 0.0));
    /// // A quarter turn on, counterclockwise about z.
    /// assert!(circle.eval(std::f64::consts::FRAC_PI_2).dist(Vec3::new(0.0, 2.0, 0.0)) < 1e-12);
    /// ```
    pub fn new(frame: Frame, radius: f64) -> Circle {
        assert!(
            compare_exact(radius, 0.0, "a radius as given, checked as the invariant of the type") == Ordering::Greater
                && radius.is_finite(),
            "the radius of a circle is positive, got {radius}"
        );
        Circle {
            frame: frame.right_handed(),
            radius,
        }
    }

    /// The circle about the axis of `frame` at the height `height` along z with the radius `radius`, its axes those of
    /// `frame`: the u line of a surface of revolution about that axis (sphere, cone, torus). Empty where the radius is
    /// within [`LINEAR_RESOLUTION`] of 0, where the line shrinks to a point on the axis, and below that, where it lies
    /// beyond the domain of the surface.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn about_axis(frame: &Frame, height: f64, radius: f64) -> Option<Circle> {
        match classify(radius, LINEAR_RESOLUTION) {
            Comparison::Greater => Some(Circle::new(
                Frame::from_axes(frame.origin() + frame.z() * height, frame.x(), frame.y(), frame.z()),
                radius,
            )),
            Comparison::Within | Comparison::Less => None,
        }
    }

    /// The frame: origin in the centre, z the axis, x at t = 0.
    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    /// The radius.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// True if `other` lies about the same axis within `tol`: their axes parallel, the angle between them times the
    /// larger radius at most `tol`, and the centre of `other` within `tol` of the axis line of this one. Either sense
    /// of the axes; the circles may lie at any height along it and have any radius.
    ///
    /// # Preconditions
    /// `tol` ≥ 0 and finite.
    ///
    /// # Cost
    /// O(1).
    pub fn is_coaxial_with(&self, other: &Circle, tol: f64) -> bool {
        let axis = self.frame.z();
        let lever = larger_exact(
            self.radius,
            other.radius,
            "two radii, the larger of which is the lever of a tilt",
        );
        axis.is_parallel_within(other.frame.z(), lever, tol)
            && classify(
                (other.frame.origin() - self.frame.origin())
                    .perpendicular_to(axis)
                    .length(),
                tol,
            ) == Comparison::Within
    }

    /// True if `other` is the same circle within `tol`, as a set of points: coaxial ([`Circle::is_coaxial_with`]), its
    /// centre within `tol` of this one and its radius within `tol` of this one. Either sense, any start of the angle.
    ///
    /// # Preconditions
    /// `tol` ≥ 0 and finite.
    ///
    /// # Cost
    /// O(1).
    pub fn coincides(&self, other: &Circle, tol: f64) -> bool {
        self.is_coaxial_with(other, tol)
            && self.frame.origin().coincides(other.frame.origin(), tol)
            && classify(self.radius - other.radius, tol) == Comparison::Within
    }
}

impl CurveEval for Circle {
    fn eval(&self, t: f64) -> Vec3 {
        self.frame.origin() + self.frame.radial(t) * self.radius
    }

    /// C^(k) = ρ·r^(k)(t).
    fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        let mut d = CurveDerivatives::new(order);
        d.set(0, self.eval(t));
        for k in 1..=order {
            d.set(k, self.frame.radial_derivative(t, k) * self.radius);
        }
        d
    }

    fn period(&self) -> Option<f64> {
        Some(TAU)
    }

    /// Axis r′ at the middle of [t0, t1], half angle (t1 − t0) / 2, grown by the angular resolution; from a width of
    /// π on, the axis z with the half angle π/2. The formula of the ellipse with a = b.
    fn tangent_cone(&self, t0: f64, t1: f64) -> NormalCone {
        conic_tangent_cone(&self.frame, self.radius, self.radius, t0, t1)
    }

    /// The tangent cone, a closed form.
    fn hull_tangent_cone(&self, t0: f64, t1: f64) -> NormalCone {
        self.tangent_cone(t0, t1)
    }

    /// The radius: the formula of the ellipse ([`conic_speed`]) with a = b, √(ρ²) = ρ exactly.
    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<f64> {
        Some(conic_speed(self.radius, self.radius, t0, t1))
    }

    /// The radius for every order: C⁽ᵏ⁾ = ρ · (cos⁽ᵏ⁾ t · x + sin⁽ᵏ⁾ t · y), a radius vector of the circle turned by a
    /// multiple of a quarter.
    fn derivative_bounds_to_fourth(&self, _t0: f64, _t1: f64) -> Option<[UpperBound; 4]> {
        Some([UpperBound::new(self.radius); 4])
    }

    /// C′ = ρ · (−sin t · x + cos t · y), the arc cos t · ρy + sin t · (−ρx) about the origin: exact ranges per
    /// coordinate, the box of the circle itself a quarter period on, moved to the origin.
    fn derivative_box(&self, t0: f64, t1: f64) -> Box3 {
        let f = &self.frame;
        box3(conic_box(Vec3::ZERO, f.y() * self.radius, f.x() * -self.radius, t0, t1))
    }

    /// Periodic.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        CurveDomain::unlimited(t0, t1)
    }

    /// Exact from the extremes of the arc.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box3 {
        let f = &self.frame;
        box3(conic_box(f.origin(), f.x() * self.radius, f.y() * self.radius, t0, t1))
    }

    /// Exact from the extremes of the arc along d: d · C(t) = d · c + ρ (d · x) cos t + ρ (d · y) sin t.
    fn extent_along(&self, t0: f64, t1: f64, d: Vec3) -> (f64, f64) {
        let f = &self.frame;
        conic_box(
            [f.origin().dot(d)],
            [f.x().dot(d) * self.radius],
            [f.y().dot(d) * self.radius],
            t0,
            t1,
        )[0]
        .ends()
    }

    /// Quarters of the period.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        angle_spans(t0, t1)
    }

    /// A quarter period.
    fn span_at(&self, t: f64) -> (f64, f64) {
        angle_span_at(t)
    }

    /// ρ·(t1 − t0).
    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        Ok(self.radius * (t1 - t0))
    }

    /// The angle.
    fn parameter_is_length(&self) -> bool {
        false
    }

    /// The frame moved, the radius times the factor of `t`.
    fn similar(&self, t: &Transform) -> Option<Curve> {
        Some(Curve::Circle(Circle::new(
            self.frame.transformed(t),
            self.radius * t.length_factor(),
        )))
    }

    /// Unbounded: a circle is evaluated everywhere.
    fn held_range(&self) -> Option<Range> {
        Some(Range::new(f64::NEG_INFINITY, f64::INFINITY))
    }

    /// Always: the curve is evaluated everywhere.
    fn evaluated_at(&self, _t: f64) -> bool {
        true
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::test_support::*;

    fn circle() -> Circle {
        Circle::new(
            Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel"),
            2.0,
        )
    }

    #[test]
    fn circles_about_one_axis_are_coaxial_at_any_height_radius_and_sense() {
        let c = circle();
        let f = c.frame;
        let up = |h: f64, r: f64, z: Vec3| {
            Circle::new(Frame::new(f.origin() + f.z() * h, z, f.x()).expect("not parallel"), r)
        };
        assert!(c.is_coaxial_with(&up(3.0, 0.5, f.z()), 1e-9));
        assert!(c.is_coaxial_with(&up(-2.0, 7.0, -f.z()), 1e-9), "the other sense");
        // Off the axis by twice the tolerance, or tilted so that the larger radius moves by that much.
        let off = Circle::new(
            Frame::new(f.origin() + f.x() * 2e-6, f.z(), f.x()).expect("a frame"),
            2.0,
        );
        assert!(!c.is_coaxial_with(&off, 1e-6));
        assert!(c.is_coaxial_with(&off, 3e-6));
        let tilt = (f.z() + f.x() * 1e-6).normalized().expect("not zero");
        assert!(!c.is_coaxial_with(&up(0.0, 2.0, tilt), 1e-6), "2e-6 at the rim");
        assert!(c.is_coaxial_with(&up(0.0, 2.0, tilt), 3e-6));
    }

    #[test]
    fn the_same_circle_coincides_in_either_sense_and_from_any_start() {
        let c = circle();
        let f = c.frame;
        let turned = Circle::new(Frame::new(f.origin(), -f.z(), f.y()).expect("a frame"), 2.0);
        assert!(c.coincides(&turned, 1e-9));
        let wider = Circle::new(f, 2.0 + 2e-6);
        assert!(!c.coincides(&wider, 1e-6));
        assert!(c.coincides(&wider, 3e-6));
        let higher = Circle::new(
            Frame::new(f.origin() + f.z() * 2e-6, f.z(), f.x()).expect("a frame"),
            2.0,
        );
        assert!(!c.coincides(&higher, 1e-6), "coaxial, but its centre lies above");
        assert!(c.is_coaxial_with(&higher, 1e-6));
    }

    #[test]
    fn derivatives_box_and_cone() {
        check_curve_derivatives(&circle(), 0.7);
        for (t0, t1) in [(0.1, 0.4), (-1.0, 2.0), (2.5, 2.5 + PI - 1e-3), (0.0, 7.0)] {
            check_curve_bounds(&circle(), t0, t1);
        }
        let cone = circle().tangent_cone(0.0, 1.0);
        assert!((cone.half_angle() - 0.5).abs() < 1e-10);
    }

    #[test]
    fn the_derivative_box_holds_the_derivatives_and_is_exact_at_the_extremes() {
        for (t0, t1) in [(0.1, 0.4), (-1.0, 2.0), (2.5, 2.5 + PI - 1e-3), (0.0, 7.0)] {
            check_curve_derivative_box(&circle(), t0, t1);
        }
        // Over a whole turn the derivative reaches the radius times the length of each coordinate of x and y.
        let b = circle().derivative_box(0.0, 7.0);
        let f = circle().frame;
        for k in 0..3 {
            let reach = 2.0 * Vec3::new(f.x().component(k), f.y().component(k), 0.0).length();
            assert!((b.max.component(k) - reach).abs() < 1e-12 && (b.min.component(k) + reach).abs() < 1e-12);
        }
    }

    #[test]
    fn a_circle_about_an_axis_is_empty_where_it_shrinks_to_the_axis() {
        let frame = *circle().frame();
        let about = Circle::about_axis(&frame, 1.5, 3.0).expect("a radius beyond the resolution");
        assert_eq!(about.radius(), 3.0);
        assert!((about.frame().origin() - (frame.origin() + frame.z() * 1.5)).length() < 1e-15);
        assert_eq!(about.frame().x(), frame.x());
        assert_eq!(about.frame().z(), frame.z());
        assert!(Circle::about_axis(&frame, 1.5, 2.0 * LINEAR_RESOLUTION).is_some());
        assert!(
            Circle::about_axis(&frame, 1.5, LINEAR_RESOLUTION).is_none(),
            "on the axis"
        );
        assert!(Circle::about_axis(&frame, 1.5, 0.0).is_none(), "on the axis");
        assert!(Circle::about_axis(&frame, 1.5, -1.0).is_none(), "beyond the domain");
    }

    #[test]
    fn the_length_in_closed_form_matches_the_quadrature() {
        let closed = circle().length(-0.3, 4.0).expect("closed form");
        let quadrature = circle().quadrature_length(-0.3, 4.0).expect("converges");
        assert!((closed - quadrature).abs() < 1e-11);
    }

    #[test]
    fn the_moment_of_an_arc_is_its_centroid_times_its_length() {
        // A half circle of radius r: its centroid lies 2 r / π from the centre, on its axis of symmetry.
        let c = circle();
        let (frame, r) = (*c.frame(), c.radius());
        let (length, moment) = c.length_moment(0.0, PI).expect("converges");
        assert!((length - PI * r).abs() < 1e-11);
        let centroid = moment * (1.0 / length);
        assert!((centroid - (frame.origin() + frame.y() * (2.0 * r / PI))).length() < 1e-11);
        // The moments of two arcs add up to that of both; a full turn has its centroid at the centre.
        let (first, m0) = c.length_moment(0.0, 1.0).expect("converges");
        let (second, m1) = c.length_moment(1.0, PI).expect("converges");
        assert!((first + second - length).abs() < 1e-11);
        assert!((m0 + m1 - moment).length() < 1e-10);
        let (around, full) = c.length_moment(0.0, 2.0 * PI).expect("converges");
        assert!((full * (1.0 / around) - frame.origin()).length() < 1e-11);
        // A range of one point has neither.
        assert_eq!(
            c.length_moment(1.0, 1.0).expect("nothing to integrate"),
            (0.0, Vec3::ZERO)
        );
    }

    #[test]
    fn transformed_keeps_the_parameter() {
        check_curve_transform(&circle(), &motion(), 1.5);
        check_curve_transform(&circle(), &reflection(), -0.5);
    }

    #[test]
    fn the_derivative_bound_is_the_radius_as_for_the_ellipse_with_equal_axes() {
        let c = circle();
        for (t0, t1) in [(0.0, 0.3), (-1.0, 2.5), (-PI, 3.0 * PI)] {
            assert_eq!(check_curve_derivative_bound(&c, t0, t1, exact_bound()), 2.0);
            // The special case against the general one: an ellipse with a = b is the same circle.
            let ellipse = crate::Ellipse::new(*c.frame(), 2.0, 2.0);
            assert_eq!(ellipse.derivative_bound(t0, t1), c.derivative_bound(t0, t1));
        }
    }
}
