//! The sphere: S(u, v) = o + ρ·(cos v·r(u) + sin v·z), u the longitude, v the latitude.

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::hash::Hasher;

use pm_numerics::{
    BitHash, Box2, Box3, Comparison, LINEAR_RESOLUTION, Placement, Range, Transform, Vec2, Vec3, asin, atan2, classify,
    compare_exact, compare_with_tolerance, cos_sin_derivative, sin_cos,
};

use crate::analytic_box::{box3, conic_box, union3};
use crate::circle::Circle;
use crate::curve::Curve;
use crate::derivatives::SurfaceDerivatives;
use crate::domain::{Domain, DomainLimit, ParameterAxis};
use crate::eval::{AnalyticSurface, SurfaceEval};
use crate::frame::Frame;
use crate::normal_cone::NormalCone;
use crate::periodic::{ANGLE_SPAN, angle_spans, contains_angle, unroll};
use crate::surface::Surface;
use crate::wave::Wave;

/// The half angle of the normal cone of the map (u, v) → cos v·r(u) + sin v·z over `region`, which sphere and torus
/// share: by the triangle inequality from the middle of the region, at most (v1 − v0) / 2 + (u1 − u0) / 2 · max |cos v|
/// over [v0, v1], grown by the angular resolution. Fills a gap: the maximum of |cos v|, not of cos v, because on the
/// inside of a torus cos v is negative and the latitude circles turn as fast as on the outside.
pub(crate) fn latitude_cone(frame: &Frame, region: Box2) -> NormalCone {
    let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
    let cos = Wave::new(0.0, 1.0, 0.0).range(v0, v1);
    let half = (v1 - v0) / 2.0 + (u1 - u0) / 2.0 * cos.largest_magnitude();
    if compare_exact(
        half,
        PI,
        "a half angle against that of every direction: from π on the cone is all of them, and a tie changes nothing",
    ) != Ordering::Less
    {
        return NormalCone::all();
    }
    let (um, vm) = ((u0 + u1) / 2.0, (v0 + v1) / 2.0);
    let axis = frame.direction_at(um, vm) * frame.sigma();
    NormalCone::rounded(axis, half)
}

/// The sphere around the origin of `frame` with the given radius. Periodic in u; v in [−π/2, π/2] with a pole at
/// each end. The normal σ·(cos v·r(u) + sin v·z) points outwards for a right-handed frame and is ±σ·z at the poles.
///
/// Invariant: `radius` > 0 and finite. Established by [`Sphere::new`].
///
/// # Cost
/// 112 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sphere {
    frame: Frame,
    radius: f64,
}

impl Sphere {
    /// The sphere of `frame` with `radius`.
    ///
    /// # Preconditions
    /// `radius` > 0 and finite.
    pub fn new(frame: Frame, radius: f64) -> Sphere {
        assert!(
            compare_exact(radius, 0.0, "a radius as given, checked as the invariant of the type") == Ordering::Greater
                && radius.is_finite(),
            "the radius of a sphere is positive, got {radius}"
        );
        Sphere { frame, radius }
    }

    /// The frame: origin in the centre, z towards the pole at v = π/2, x at u = 0.
    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    /// The radius.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// The change of u over one turn of `circle`, which lies on the sphere, in the direction of its parameter: ±2π
    /// where the circle separates the poles, so that its points run once around the axis of the sphere, + where they
    /// run the way u grows; 0 where both poles lie on one side of its plane.
    ///
    /// Addition: the winding of the curve in the parameter plane of a circle on the sphere about an axis other than
    /// its own, e.g. the contact curve of a ring blend between two spheres along the circle where they meet.
    ///
    /// # Preconditions
    /// The circle lies on the sphere and passes through neither pole: its plane keeps both farther than the
    /// [`LINEAR_RESOLUTION`].
    ///
    /// # Cost
    /// O(1).
    pub fn winding_of(&self, circle: &Circle) -> f64 {
        let f = circle.frame();
        let normal = f.x().cross(f.y());
        let pole = self.frame.z() * self.radius;
        let side = |p: Vec3| (p - f.origin()).dot(normal);
        // The distances of the poles from the plane of the circle, against the linear resolution: a pole within it
        // lies on the circle, which the precondition excludes.
        let (north, south) = (
            classify(side(self.frame.origin() + pole), LINEAR_RESOLUTION),
            classify(side(self.frame.origin() - pole), LINEAR_RESOLUTION),
        );
        match (north, south) {
            (Comparison::Within, _) | (_, Comparison::Within) => {
                panic!("a circle on a sphere whose winding is asked passes through no pole")
            }
            (Comparison::Less, Comparison::Less) | (Comparison::Greater, Comparison::Greater) => return 0.0,
            (Comparison::Less, Comparison::Greater) | (Comparison::Greater, Comparison::Less) => {}
        }
        let about = self.frame.x().cross(self.frame.y());
        // The poles lie on opposite sides of the plane, each beyond the resolution: their distances differ by
        // 2·radius·(normal · axis), so its sign is far from the rounding.
        match compare_exact(
            normal.dot(about),
            0.0,
            "the sign of the normal against the axis where the plane separates the poles beyond the resolution",
        ) {
            Ordering::Greater => TAU,
            Ordering::Less | Ordering::Equal => -TAU,
        }
    }

    /// True if the point o + radius·e lies in the image of `region`, e a unit vector in local coordinates.
    fn reaches(&self, local: Vec3, region: Box2) -> bool {
        let rho = local.radial_distance();
        let v = atan2(local.z, rho);
        match Range::new(region.min.y, region.max.y).holds(v) {
            Placement::Before | Placement::Beyond => return false,
            Placement::Within => {}
        }
        // A point within the linear resolution of a pole lies on every meridian of the region.
        match classify(rho * self.radius, LINEAR_RESOLUTION) {
            Comparison::Within => true,
            Comparison::Less | Comparison::Greater => contains_angle(region.min.x, region.max.x, local.azimuth()),
        }
    }
}

impl SurfaceEval for Sphere {
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        self.frame.origin() + self.frame.direction_at(u, v) * self.radius
    }

    /// ∂u^i ∂v^j S = ρ·cos^(j)(v)·r^(i)(u) for i ≥ 1, and ρ·(cos^(j)(v)·r(u) + sin^(j)(v)·z) for i = 0.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        let mut d = SurfaceDerivatives::new(order);
        d.set(0, 0, self.eval(u, v));
        for k in 1..=order {
            for i in 0..=k {
                let j = k - i;
                let (cv, sv) = cos_sin_derivative(v, j);
                let value = if i == 0 {
                    self.frame.radial(u) * cv + self.frame.z() * sv
                } else {
                    self.frame.radial_derivative(u, i) * cv
                };
                d.set(i, j, value * self.radius);
            }
        }
        d
    }

    fn normal(&self, u: f64, v: f64) -> Vec3 {
        self.frame.direction_at(u, v) * self.frame.sigma()
    }

    fn periods(&self) -> (Option<f64>, Option<f64>) {
        (Some(TAU), None)
    }

    /// Periodic in u; v in [−π/2, π/2] with a pole at each end.
    fn domain(&self, within: Box2) -> Domain {
        Domain::cut_in_v(within, -FRAC_PI_2, FRAC_PI_2, DomainLimit::Pole)
    }

    /// Exact: the four arcs of the rim of `region` (two latitude circles, two meridians) and the six points
    /// o ± radius·e_k of the axes of space where their (u, v) lies in `region`.
    ///
    /// # Cost
    /// O(1).
    fn bounding_box(&self, region: Box2) -> Box3 {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let f = &self.frame;
        let rho = self.radius;
        let latitude = |v: f64| {
            let (s, c) = sin_cos(v);
            conic_box(
                f.origin() + f.z() * (rho * s),
                f.x() * (rho * c),
                f.y() * (rho * c),
                u0,
                u1,
            )
        };
        let meridian = |u: f64| conic_box(f.origin(), f.radial(u) * rho, f.z() * rho, v0, v1);
        let mut ranges = union3(union3(latitude(v0), latitude(v1)), union3(meridian(u0), meridian(u1)));
        for (k, range) in ranges.iter_mut().enumerate() {
            let axis = Vec3::new(f.x().component(k), f.y().component(k), f.z().component(k));
            let o = f.origin().component(k);
            if self.reaches(axis, region) {
                *range = range.union(Range::point(o + rho));
            }
            if self.reaches(-axis, region) {
                *range = range.union(Range::point(o - rho));
            }
        }
        box3(ranges)
    }

    /// Axis the normal at the middle of `region`, half angle (v1 − v0) / 2 + (u1 − u0) / 2 · max |cos v|.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        latitude_cone(&self.frame, region)
    }

    /// Quarters of the period in both directions.
    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        (
            angle_spans(region.min.x, region.max.x),
            angle_spans(region.min.y, region.max.y),
        )
    }

    /// A quarter period in both directions.
    fn span_widths(&self, _u: f64, _v: f64) -> Vec2 {
        Vec2::new(ANGLE_SPAN, ANGLE_SPAN)
    }

    /// The circle of latitude v (empty at the poles), the meridian at the angle u.
    /// (ρ·max |cos v| over [v0, v1], ρ): S_u = ρ·cos v·r′(u), largest at the end of the range nearer the equator or
    /// on the equator ([`Wave::range`] of cos v), and |S_v| = ρ. Exact.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        let cosine = Wave::new(0.0, 1.0, 0.0).range(region.min.y, region.max.y);
        Some(Vec2::new(self.radius * cosine.largest_magnitude(), self.radius))
    }

    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        let f = &self.frame;
        match axis {
            ParameterAxis::U => {
                let (s, c) = sin_cos(at);
                Circle::about_axis(f, self.radius * s, self.radius * c).map(Curve::Circle)
            }
            ParameterAxis::V => {
                let r = f.radial(at);
                let meridian = Frame::from_axes(f.origin(), r, f.z(), r.cross(f.z()));
                Some(Curve::Circle(Circle::new(meridian, self.radius)))
            }
        }
    }

    fn transformed(&self, t: &Transform) -> Surface {
        Surface::Sphere(Sphere::new(self.frame.transformed(t), self.radius))
    }
}

/// The angle v of a point on the meridian circle, from its distance ρ from the axis in the half plane of the meridian
/// and its height h: atan2(h, ρ). Shared by [`AnalyticSurface::uv_of`] and [`AnalyticSurface::foot_on_u_line`].
fn meridian_angle(rho: f64, h: f64) -> f64 {
    atan2(h, rho)
}

impl AnalyticSurface for Sphere {
    const U_LINES_ARE_CIRCLES: bool = true;
    const V_LINES_ARE_CIRCLES: bool = true;

    fn is_implicit(&self) -> bool {
        true
    }

    /// σ·(|p − o| − radius), gradient σ·(p − o) / |p − o|. Not smooth in the centre; there the gradient is σ·z.
    fn signed_distance(&self, p: Vec3) -> (f64, Vec3) {
        let d = p - self.frame.origin();
        let length = d.length();
        let sigma = self.frame.sigma();
        let direction = if compare_exact(
            length,
            0.0,
            "a length as computed: only 0 has no direction, any other is the direction from the centre",
        ) == Ordering::Greater
        {
            d * (1.0 / length)
        } else {
            self.frame.z()
        };
        (sigma * (length - self.radius), direction * sigma)
    }

    /// (atan2(b, a), atan2(h, ρ_p)), u unrolled next to `near`.
    fn uv_of(&self, p: Vec3, near: Vec2) -> Vec2 {
        let l = self.frame.local(p);
        Vec2::new(
            unroll(l.azimuth(), near.x, TAU),
            meridian_angle(l.radial_distance(), l.z),
        )
    }

    /// The angle of `p` on the meridian circle at u, with ρ = (p − o) · r(u).
    fn foot_on_u_line(&self, p: Vec3, u: f64) -> f64 {
        let h = self.frame.in_half_plane(p, u);
        meridian_angle(h.x, h.y)
    }

    /// The angle of `p` about the axis.
    fn foot_on_v_line(&self, p: Vec3, _v: f64) -> f64 {
        self.frame.local(p).azimuth()
    }

    /// The directions σ·(p − o) / |p − o| from the centre to the points of the box: about the direction to the centre
    /// of the box, within the angle asin(h / D) under which the ball of radius h (half the diagonal of the box) about
    /// that centre appears from the distance D. No statement where the ball reaches the centre of the sphere.
    fn gradient_cone(&self, bounds: &Box3) -> NormalCone {
        assert!(
            bounds.is_finite() && !bounds.is_empty(),
            "the gradient cone of a sphere is taken over a finite box, got {bounds:?}"
        );
        let towards = bounds.center() - self.frame.origin();
        let (distance, half) = (towards.length(), bounds.diagonal() / 2.0);
        // A ball within the linear resolution of the centre may reach it: no statement, which holds either way.
        match compare_with_tolerance(half, distance, LINEAR_RESOLUTION) {
            Comparison::Within | Comparison::Greater => return NormalCone::all(),
            Comparison::Less => {}
        }
        NormalCone::rounded(towards * (self.frame.sigma() / distance), asin(half / distance))
    }
}

impl BitHash for Sphere {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.frame.bit_hash(state);
        self.radius.bit_hash(state);
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::{cos, sin, sqrt};

    use super::*;
    use crate::domain::SurfaceSide;
    use crate::test_support::*;

    fn sphere() -> Sphere {
        Sphere::new(
            Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel"),
            1.5,
        )
    }

    #[test]
    fn a_circle_runs_once_around_the_axis_where_it_separates_the_poles() {
        let s = sphere();
        let (o, z) = (s.frame().origin(), s.frame().z());
        let r = s.radius();
        let other = z.any_perpendicular().normalized().expect("a unit vector");
        // A circle of latitude about the axis runs around once, the way u grows with its frame (x, y) as the sphere's.
        let latitude = |h: f64, x: Vec3, y: Vec3| {
            let rho = sqrt(r * r - h * h);
            Circle::new(Frame::from_axes(o + z * h, x, y, x.cross(y)), rho)
        };
        let (x, y) = (s.frame().x(), s.frame().y());
        assert_eq!(s.winding_of(&latitude(0.4, x, y)), TAU);
        assert_eq!(s.winding_of(&latitude(-0.4, y, x)), -TAU, "against u");
        // Tilted by less than its angular radius from the pole it still encloses the pole; by more it does not.
        let tilted = |angle: f64, alpha: f64| {
            let axis = z * cos(angle) + other * sin(angle);
            let x = axis.any_perpendicular().normalized().expect("a unit vector");
            let y = axis.cross(x);
            Circle::new(
                Frame::from_axes(o + axis * (r * cos(alpha)), x, y, axis),
                r * sin(alpha),
            )
        };
        assert_eq!(s.winding_of(&tilted(0.3, 0.5)).abs(), TAU);
        assert_eq!(s.winding_of(&tilted(0.7, 0.5)), 0.0);
        assert_eq!(s.winding_of(&tilted(PI - 0.7, 0.5)), 0.0, "near the other pole");
    }

    #[test]
    fn derivatives_match_differences() {
        check_surface_derivatives(&sphere(), 0.8, -0.4);
        check_surface_derivatives(&sphere(), 5.0, 1.2);
    }

    #[test]
    fn box_and_cone_contain_the_region() {
        for (u0, u1, v0, v1) in [
            (0.2, 1.3, -1.0, 0.5),
            (-1.0, 2.5, -FRAC_PI_2, 1.0),
            (0.0, 7.0, -FRAC_PI_2, FRAC_PI_2),
            (3.0, 3.4, 0.1, 0.2),
        ] {
            let region = Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1));
            check_surface_bounds(&sphere(), region);
            check_surface_box_is_tight(&sphere(), region, 5e-2);
        }
    }

    #[test]
    fn the_poles_bound_v() {
        let d = sphere().domain(Box2::new(Vec2::new(0.0, -3.0), Vec2::new(1.0, 3.0)));
        assert_eq!(d.limit(SurfaceSide::VMin), Some(DomainLimit::Pole));
        assert_eq!(d.limit(SurfaceSide::VMax), Some(DomainLimit::Pole));
        assert_eq!((d.range.min.y, d.range.max.y), (-FRAC_PI_2, FRAC_PI_2));
        let s = sphere();
        assert!((s.normal(1.0, FRAC_PI_2) - s.frame().z()).length() < 1e-15);
    }

    #[test]
    fn transformed_keeps_the_parametrization() {
        check_surface_transform(&sphere(), &motion(), 0.4, -1.2);
        check_surface_transform(&sphere(), &reflection(), 2.0, 0.3);
    }

    #[test]
    fn signed_distance_and_uv_of_invert_eval() {
        let s = sphere();
        for (u, v, h) in [(2.0, 0.6, 0.3), (-1.0 + TAU, -1.0, -0.2)] {
            let q = s.eval(u, v) + s.normal(u, v) * h;
            let (d, gradient) = s.signed_distance(q);
            assert!((d - h).abs() < 1e-13);
            assert!((gradient - s.normal(u, v)).length() < 1e-13);
            assert!((s.uv_of(q, Vec2::new(u, 0.0)) - Vec2::new(u, v)).length() < 1e-13);
        }
    }

    #[test]
    fn the_derivative_bounds_take_the_circle_nearest_the_equator() {
        let s = sphere();
        // Across the equator (on the grid of the samples), on one side of it, and up to the pole.
        for (v0, v1) in [(-0.5, 0.5), (0.2, 1.0), (-FRAC_PI_2, -0.3)] {
            let region = Box2::new(Vec2::new(0.0, v0), Vec2::new(2.0, v1));
            let b = check_surface_derivative_bounds(&s, region, Vec2::new(exact_bound(), exact_bound()));
            assert_eq!(b.y, 1.5);
        }
        let cap = Box2::new(Vec2::new(0.0, 1.0), Vec2::new(TAU, FRAC_PI_2));
        let b = s.derivative_bounds(cap).expect("bounds");
        assert!((b.x - 1.5 * pm_numerics::cos(1.0)).abs() < 1e-15, "{b:?}");
    }
}
