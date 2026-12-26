//! The circular cylinder: S(u, v) = o + ρ·r(u) + v·z, u the angle, v the arc length along the axis.

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, Range, Transform, UpperBound, Vec2, Vec3, classify, compare_exact,
};

use crate::analytic_box::{box3, conic_box, plus3, segment, sweep3};
use crate::approximation::HigherDerivativeBounds;
use crate::circle::Circle;
use crate::curve::Curve;
use crate::derivatives::{FIFTH_DERIVATIVES, FOURTH_DERIVATIVES, NEXT_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::domain::{Domain, ParameterAxis};
use crate::eval::{AnalyticSurface, DerivativeEnclosures, SurfaceEval};
use crate::frame::Frame;
use crate::line::Line;
use crate::normal_cone::NormalCone;
use crate::periodic::{ANGLE_SPAN, angle_spans, single_span, unroll};
use crate::singularity::{Singularity, across, seams_in};
use crate::surface::Surface;
use crate::wave::Wave;

/// The cylinder with the axis through the origin of `frame` along z and the given radius. Periodic in u with 2π,
/// unbounded in v. The normal σ·r(u) points away from the axis for a right-handed frame.
///
/// Invariant: `radius` > 0 and finite. Established by [`Cylinder::new`].
///
/// # Cost
/// 112 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cylinder {
    frame: Frame,
    radius: f64,
}

impl Cylinder {
    /// The cylinder of `frame` with `radius`.
    ///
    /// # Preconditions
    /// `radius` > 0 and finite.
    pub fn new(frame: Frame, radius: f64) -> Cylinder {
        assert!(
            compare_exact(radius, 0.0, "a radius as given, checked as the invariant of the type") == Ordering::Greater
                && radius.is_finite(),
            "the radius of a cylinder is positive, got {radius}"
        );
        Cylinder { frame, radius }
    }

    /// The frame: origin and z on the axis, x at u = 0.
    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    /// The radius.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// A bound of |ρ·r⁽ⁱ⁾(u)| for every i ≥ 1 and u: r⁽ⁱ⁾(u) is ±cos u·x ± sin u·y, at most as long as the axes
    /// stretch a unit vector ([`Frame::stretch_bound`], 1 up to their rounding), rounded up.
    fn along_bound(&self) -> UpperBound {
        UpperBound::new(self.radius) * self.frame.stretch_bound()
    }

    /// See [`Surface::parameter_shift_onto`]: (φ, h) where the frame lies on the axis of `other` turned by φ at the
    /// height h ([`Frame::along_axis_of`]) and the radii agree within [`LINEAR_RESOLUTION`].
    pub(crate) fn parameter_shift_onto(&self, other: &Cylinder) -> Option<Vec2> {
        let (turn, height) = self.frame.along_axis_of(&other.frame)?;
        let same = classify(self.radius - other.radius, LINEAR_RESOLUTION) == Comparison::Within;
        same.then_some(Vec2::new(turn, height))
    }
}

impl SurfaceEval for Cylinder {
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        self.frame.origin() + self.frame.radial(u) * self.radius + self.frame.z() * v
    }

    /// ∂u^i S = ρ·r^(i)(u), S_v = z; mixed and higher derivatives in v are zero.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        let mut d = SurfaceDerivatives::new(order);
        d.set(0, 0, self.eval(u, v));
        for i in 1..=order {
            d.set(i, 0, self.frame.radial_derivative(u, i) * self.radius);
        }
        if order >= 1 {
            d.set(0, 1, self.frame.z());
        }
        d
    }

    fn normal(&self, u: f64, _v: f64) -> Vec3 {
        self.frame.radial(u) * self.frame.sigma()
    }

    fn periods(&self) -> (Option<f64>, Option<f64>) {
        (Some(TAU), None)
    }

    /// Periodic in u, unbounded in v.
    fn domain(&self, within: Box2) -> Domain {
        Domain::unlimited(within)
    }

    /// The arc over [u0, u1], moved along the axis over [v0, v1]: exact, also for an unbounded v.
    ///
    /// # Cost
    /// O(1).
    fn bounding_box(&self, region: Box2) -> Box3 {
        let f = &self.frame;
        let arc = conic_box(
            f.origin(),
            f.x() * self.radius,
            f.y() * self.radius,
            region.min.x,
            region.max.x,
        );
        box3(plus3(arc, sweep3(f.z(), region.min.y, region.max.y)))
    }

    /// Exact up to rounding: the arc over [u0, u1] seen along `d`, moved by v (d · z), also for an unbounded v.
    ///
    /// # Cost
    /// O(1).
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        let f = &self.frame;
        let arc = Wave::new(
            d.dot(f.origin()),
            self.radius * d.dot(f.x()),
            self.radius * d.dot(f.y()),
        );
        let [along_v] = segment([0.0], [d.dot(f.z())], region.min.y, region.max.y);
        arc.range(region.min.x, region.max.x).plus(along_v).ends()
    }

    /// Axis σ·r(u_m) at the middle of [u0, u1], half angle (u1 − u0) / 2; from a width of π on, the axis z with the
    /// half angle π/2, because every normal is perpendicular to z. Grown by the angular resolution.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        let (u0, u1) = (region.min.x, region.max.x);
        if compare_exact(
            u1 - u0,
            PI,
            "a width of a range of angles as computed: the wide cone holds for every width, the narrow one below half \
             a period, so the threshold decides only which bound is taken",
        ) != Ordering::Less
        {
            return NormalCone::rounded(self.frame.z(), FRAC_PI_2);
        }
        NormalCone::rounded(self.normal((u0 + u1) / 2.0, 0.0), (u1 - u0) / 2.0)
    }

    /// Quarters of the period in u, one span in v.
    /// None: the surface is regular everywhere by its definition.
    fn poles(&self) -> Vec<Singularity> {
        Vec::new()
    }

    /// The seams of u, at the multiples of 2π; regular and smooth everywhere.
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut out = Vec::new();
        seams_in(&mut out, ParameterAxis::V, across(region, ParameterAxis::V), 0.0, TAU);
        out
    }

    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        (
            angle_spans(region.min.x, region.max.x),
            single_span(region.min.y, region.max.y),
        )
    }

    /// Constant: |S_u| is the radius, |S_v| is 1.
    fn lengths_depend_on(&self) -> Option<ParameterAxis> {
        Some(ParameterAxis::V)
    }

    /// The circles and the lines along the axis are the lines of curvature of a cylinder.
    fn has_principal_parameter_lines(&self, _region: Box2) -> bool {
        true
    }

    /// A quarter period in u, a single span in v.
    fn span_widths(&self, _u: f64, _v: f64) -> Vec2 {
        Vec2::new(ANGLE_SPAN, f64::INFINITY)
    }

    /// The circle at the height v, the line along the axis at the angle u.
    /// (ρ, 1): S_u = ρ·r′(u) and S_v = z, exact.
    fn derivative_bounds(&self, _region: Box2) -> Option<Vec2> {
        Some(Vec2::new(self.radius, 1.0))
    }

    /// In closed form: S = o + ρ·r(u) + v·z, so ∂uⁱ S = ρ·r⁽ⁱ⁾(u) and every derivative of the second order and above
    /// with a v vanishes. r⁽ⁱ⁾(u) is ±cos u·x ± sin u·y, at most as long as the axes stretch a unit vector
    /// ([`Frame::stretch_bound`], 1 up to their rounding): |∂u³ S| and |∂u⁴ S| ≤ ρ times that, rounded up, the rest 0.
    /// Finite everywhere. The searches take a cylinder by its exact surface, not by Taylor patches
    /// ([`Surface::has_taylor_patches`]); these bounds serve the proof of a curve on it.
    fn higher_derivative_bounds(&self, _region: Box2) -> Option<HigherDerivativeBounds> {
        let along = self.along_bound();
        let zero = UpperBound::ZERO;
        Some(HigherDerivativeBounds {
            third: [zero, zero, zero, along],
            fourth: [zero, zero, zero, zero, along],
        })
    }

    /// In closed form to every order, as the derivatives.
    fn has_fourth_derivatives(&self) -> bool {
        true
    }

    /// ∂u⁴ S = ρ·r⁗(u), every other one 0: S is linear in v.
    fn fourth_derivatives(&self, u: f64, _v: f64) -> Option<[Vec3; FOURTH_DERIVATIVES]> {
        let mut fourth = [Vec3::ZERO; FOURTH_DERIVATIVES];
        fourth[NEXT_DERIVATIVE_ORDER] = self.frame.radial_derivative(u, NEXT_DERIVATIVE_ORDER) * self.radius;
        Some(fourth)
    }

    /// In closed form to every order, as the derivatives.
    fn has_fifth_derivatives(&self) -> bool {
        true
    }

    /// ∂u⁵ S = ρ·r⁽⁵⁾(u), every other one 0: S is linear in v.
    fn fifth_derivatives(&self, u: f64, _v: f64) -> Option<[Vec3; FIFTH_DERIVATIVES]> {
        let order = FIFTH_DERIVATIVES - 1;
        let mut fifth = [Vec3::ZERO; FIFTH_DERIVATIVES];
        fifth[order] = self.frame.radial_derivative(u, order) * self.radius;
        Some(fifth)
    }

    /// |∂u⁵ S| ≤ ρ times the stretch of the axes, as |∂u³ S| and |∂u⁴ S| ([`SurfaceEval::higher_derivative_bounds`]);
    /// the rest 0. Finite everywhere.
    fn fifth_derivative_bounds(&self, _region: Box2) -> Option<[UpperBound; FIFTH_DERIVATIVES]> {
        let mut bounds = [UpperBound::ZERO; FIFTH_DERIVATIVES];
        bounds[FIFTH_DERIVATIVES - 1] = self.along_bound();
        Some(bounds)
    }

    /// S = o + ρ·r(u) + v·z: a surface of revolution ([`Frame::revolution_enclosures`]) with A = ρ and B = v, so
    /// ∂uⁱ S = ρ·r⁽ⁱ⁾(u) over the range of u, S_v = z, the rest 0. Finite everywhere.
    fn derivative_enclosures(&self, region: Box2) -> Option<DerivativeEnclosures> {
        let zero = Range::point(0.0);
        let along = [Range::point(self.radius), zero, zero, zero, zero];
        let height = [
            Range::new(region.min.y, region.max.y),
            Range::point(1.0),
            zero,
            zero,
            zero,
        ];
        Some(
            self.frame
                .revolution_enclosures(region.min.x, region.max.x, along, height),
        )
    }

    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        let f = &self.frame;
        Some(match axis {
            ParameterAxis::U => Curve::Circle(Circle::new(
                Frame::from_axes(f.origin() + f.z() * at, f.x(), f.y(), f.z()),
                self.radius,
            )),
            ParameterAxis::V => Curve::Line(Line::new(f.origin() + f.radial(at) * self.radius, f.z())),
        })
    }

    /// u the angle, v the length along the axis.
    fn parameters_are_lengths(&self) -> [bool; 2] {
        [false, true]
    }

    /// The frame moved, the radius times the factor of `t`.
    fn similar(&self, t: &Transform) -> Option<Surface> {
        Some(Surface::Cylinder(Cylinder::new(
            self.frame.transformed(t),
            self.radius * t.length_factor(),
        )))
    }
}

impl AnalyticSurface for Cylinder {
    const U_LINES_ARE_CIRCLES: bool = false;
    const V_LINES_ARE_CIRCLES: bool = true;

    fn is_implicit(&self) -> bool {
        true
    }

    /// σ·(ρ_p − radius) with ρ_p the distance of `p` from the axis, gradient σ times the radial direction of `p`. Not
    /// smooth on the axis, at the distance `radius` from the surface; there the gradient is σ·x.
    fn signed_distance(&self, p: Vec3) -> (f64, Vec3) {
        let (rho, radial) = self.frame.radial_of(self.frame.local(p));
        let sigma = self.frame.sigma();
        (sigma * (rho - self.radius), radial * sigma)
    }

    /// (atan2(b, a), h), u unrolled next to `near`. On the axis every u is nearest; then u = 0 unrolled.
    fn uv_of(&self, p: Vec3, near: Vec2) -> Vec2 {
        let l = self.frame.local(p);
        Vec2::new(unroll(l.azimuth(), near.x, TAU), l.z)
    }

    /// h, the height of `p` along the axis.
    fn foot_on_u_line(&self, p: Vec3, _u: f64) -> f64 {
        self.frame.local(p).z
    }

    /// The angle of `p` about the axis.
    fn foot_on_v_line(&self, p: Vec3, _v: f64) -> f64 {
        self.frame.local(p).azimuth()
    }

    /// The radial directions σ·r(u) over the angles about the axis within which the box lies ([`Frame::spread_of`]):
    /// the normal cone over that range of u. No statement where the box may reach the axis.
    fn gradient_cone(&self, bounds: &Box3) -> NormalCone {
        let spread = self.frame.spread_of(bounds);
        let Some(half) = spread.half_angle() else {
            return NormalCone::all();
        };
        self.normal_cone(Box2::new(
            Vec2::new(spread.azimuth - half, 0.0),
            Vec2::new(spread.azimuth + half, 0.0),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::*;

    #[test]
    fn the_fourth_and_fifth_derivatives_of_a_cylinder_are_those_of_its_circles_and_bounded() {
        let c = cylinder();
        assert!(c.has_fourth_derivatives() && c.has_fifth_derivatives());
        for (u, v) in [(0.3, -1.0), (2.5, 4.0), (5.9, 0.0)] {
            check_fourth_derivatives(&c, u, v);
            check_fifth_derivatives(&c, u, v);
        }
        for (u0, u1, v0, v1) in [(0.1, 0.4, -1.0, 2.0), (0.0, TAU, -5.0, 5.0), (2.0, 2.01, 0.3, 0.31)] {
            check_fifth_derivative_bounds(&c, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)));
        }
    }

    #[test]
    fn the_bounds_of_the_higher_derivatives_of_a_cylinder_hold_and_it_takes_no_patches() {
        let c = cylinder();
        for (u0, u1, v0, v1) in [(0.1, 0.4, -1.0, 2.0), (0.0, TAU, -5.0, 5.0), (2.0, 2.01, 0.3, 0.31)] {
            check_higher_derivative_bounds(&c, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)));
        }
        let r = Box2::new(Vec2::new(0.1, -1.0), Vec2::new(0.4, 2.0));
        assert!(Surface::Cylinder(c).approximate(r).is_none());
    }

    /// The enclosures of the partial derivatives hold them with their signs over the regions of the bounds and shrink
    /// with the region.
    #[test]
    fn the_enclosures_of_a_cylinder_hold_its_derivatives_and_shrink_with_the_region() {
        let c = cylinder();
        for (u0, u1, v0, v1) in [(0.1, 0.4, -1.0, 2.0), (0.0, TAU, -5.0, 5.0), (2.0, 2.01, 0.3, 0.31)] {
            check_derivative_enclosures(&c, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)), 4);
        }
        check_enclosures_shrink(&c, Box2::new(Vec2::new(0.1, -1.0), Vec2::new(0.4, 2.0)), 4);
    }

    fn cylinder() -> Cylinder {
        Cylinder::new(
            Frame::new(Vec3::new(1.0, -1.0, 0.5), Vec3::new(0.3, 1.0, 0.2), Vec3::X).expect("not parallel"),
            2.5,
        )
    }

    #[test]
    fn derivatives_match_differences() {
        check_surface_derivatives(&cylinder(), 0.8, -0.4);
        check_surface_derivatives(&cylinder(), 4.0, 2.0);
    }

    #[test]
    fn the_extent_along_a_direction_is_that_of_the_points() {
        for (low, high) in [
            ((0.3, -2.0), (0.35, -1.95)),
            ((-1.0, 0.5), (2.5, 3.0)),
            ((0.0, 0.0), (TAU, 1.0)),
        ] {
            check_extent_along(
                &cylinder(),
                Box2::new(Vec2::new(low.0, low.1), Vec2::new(high.0, high.1)),
            );
        }
    }

    #[test]
    fn box_and_cone_contain_the_region() {
        for (u0, u1) in [(0.2, 1.3), (-1.0, 2.5), (0.0, 7.0)] {
            let region = Box2::new(Vec2::new(u0, -1.0), Vec2::new(u1, 2.0));
            check_surface_bounds(&cylinder(), region);
            check_surface_box_is_tight(&cylinder(), region, 5e-2);
        }
    }

    #[test]
    fn transformed_keeps_the_parametrization() {
        check_surface_transform(&cylinder(), &motion(), 0.4, -1.2);
        check_surface_transform(&cylinder(), &reflection(), 2.0, 0.3);
    }

    #[test]
    fn signed_distance_and_uv_of_invert_eval() {
        check_analytic_inverse(&cylinder(), (2.0 + TAU, -0.6, -0.4), Vec2::new(7.5, 0.0));
    }

    #[test]
    fn periods_and_spans() {
        assert_eq!(cylinder().periods(), (Some(TAU), None));
        let (us, vs) = cylinder().spans(Box2::new(Vec2::new(0.0, 0.0), Vec2::new(PI, 1.0)));
        assert_eq!(us, vec![0.0, FRAC_PI_2, PI]);
        assert_eq!(vs, vec![0.0, 1.0]);
    }

    #[test]
    fn the_derivative_bounds_are_the_radius_and_one() {
        let region = Box2::new(Vec2::new(-1.0, -2.0), Vec2::new(4.0, 3.0));
        let b = check_surface_derivative_bounds(&cylinder(), region, Vec2::new(exact_bound(), exact_bound()));
        assert_eq!(b, Vec2::new(2.5, 1.0));
    }
}
