//! The sphere: S(u, v) = o + ρ·(cos v·r(u) + sin v·z), u the longitude, v the latitude.

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, Placement, Range, Transform, UpperBound, Vec2, Vec3, atan2,
    ball_half_angle, classify, compare_exact, cos_sin_derivative, largest_exact, sin_cos,
};

use crate::analytic_box::{box3, conic_box, union3};
use crate::approximation::HigherDerivativeBounds;
use crate::circle::Circle;
use crate::curve::Curve;
use crate::derivatives::{FOURTH_DERIVATIVES, NEXT_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::domain::{Domain, DomainLimit, ParameterAxis};
use crate::eval::{AnalyticSurface, DerivativeEnclosures, SurfaceEval};
use crate::frame::Frame;
use crate::normal_cone::NormalCone;
use crate::periodic::{ANGLE_SPAN, angle_spans, contains_angle, unroll};
use crate::singularity::{Singularity, SingularityKind, across, poles_in, seams_in};
use crate::surface::Surface;
use crate::wave::Wave;

/// The directions tried for the axis of a sphere across the mean of given points ([`Sphere::with_poles_off`]), evenly
/// over half a turn (an axis is a line): one every 15°, far finer than the angle the poles of a face that fits into a
/// hemisphere need from it, and few enough that one try per direction and point stays a handful of products.
const POLE_AXIS_DIRECTIONS: usize = 12;

/// The range of d · S over `region` for the map S(u, v) = o + (R + ρ·cos v)·r(u) + ρ·sin v·z of a torus with the major
/// radius R = `major` and the minor radius ρ = `minor`, and of a sphere of radius ρ with R = 0. Exact up to rounding:
/// d · S = d · o + (R + ρ·cos v)·a(u) + ρ·sin v·(d · z), with a(u) = d · r(u) over the range of u ([`Wave::range`]). It
/// is linear in a for every v, so its extremes lie at the two ends of that range, and for each of them it is a wave in
/// v. The box would say little: the extent of a small piece along a direction near its normal is second order in its
/// size, that of its box first order.
///
/// # Cost
/// Four scalar products and three ranges of a wave, O(1).
pub(crate) fn latitude_extent(frame: &Frame, major: f64, minor: f64, region: Box2, d: Vec3) -> (f64, f64) {
    let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
    let radial = Wave::new(0.0, d.dot(frame.x()), d.dot(frame.y())).range(u0, u1);
    let height = minor * d.dot(frame.z());
    let at = |a: f64| Wave::new(major * a, minor * a, height).range(v0, v1);
    let range = at(radial.lo()).union(at(radial.hi()));
    let base = d.dot(frame.origin());
    (base + range.lo(), base + range.hi())
}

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

    /// See [`Surface::parameter_shift_onto`]: (φ, 0) where the frame lies on the axis of `other` turned by φ at its
    /// centre ([`Frame::along_axis_of`]) and the radii agree, both within [`LINEAR_RESOLUTION`]. A sphere moved along
    /// its axis is another sphere.
    pub(crate) fn parameter_shift_onto(&self, other: &Sphere) -> Option<Vec2> {
        let (turn, height) = self.frame.along_axis_of(&other.frame)?;
        let same = classify(height, LINEAR_RESOLUTION) == Comparison::Within
            && classify(self.radius - other.radius, LINEAR_RESOLUTION) == Comparison::Within;
        same.then_some(Vec2::new(turn, 0.0))
    }

    /// The same sphere, as a surface with its parameters turned so that its poles lie as far as they can from
    /// `rim`, the points of the boundary of a face around the direction `towards` from the centre: no curve in the
    /// parameter plane passes a pole, where u jumps. The axis is the one of the directions tried across `towards` whose
    /// poles lie farthest from the rim, with u = 0 at `towards`, so that the face lies away from the poles and the
    /// seam; or `towards` itself where it is strictly better: every axis meets a hemisphere, so a face of that size has
    /// its pole in its middle, with its rim a circle around it. The handedness of the frame stays, so the normal keeps
    /// its direction. Empty if `towards` is zero.
    ///
    /// A sphere whose frame fits a face that the frame it came with does not fit, e.g. a lune of a full round
    /// through one of its poles.
    ///
    /// # Cost
    /// O(points of the rim), for [`POLE_AXIS_DIRECTIONS`] directions.
    pub fn with_poles_off(&self, towards: Vec3, rim: &[Vec3]) -> Option<Sphere> {
        let origin = self.frame.origin();
        let mean = towards.normalized()?;
        let first = mean.any_perpendicular();
        let second = mean.cross(first);
        let reach_of = |axis: Vec3| {
            largest_exact(
                rim.iter().map(|&p| ((p - origin).dot(axis)).abs()),
                0.0,
                "the distances of points from the plane across an axis, the largest of which tells how near a pole \
                 comes; a tie changes nothing",
            )
        };
        let mut best = (first, reach_of(first));
        for k in 1..POLE_AXIS_DIRECTIONS {
            let (sin, cos) = sin_cos(PI * k as f64 / POLE_AXIS_DIRECTIONS as f64);
            let axis = first * cos + second * sin;
            let reach = reach_of(axis);
            if compare_exact(
                reach,
                best.1,
                "how near the poles come to the points, per direction; a tie keeps the earlier direction",
            ) == Ordering::Less
            {
                best = (axis, reach);
            }
        }
        let reach = reach_of(mean);
        let (x, z) = if compare_exact(
            reach,
            best.1,
            "how near the poles come to the points, per direction; a tie keeps the axis across the face",
        ) == Ordering::Less
        {
            (first, mean)
        } else {
            (mean, best.0)
        };
        // Perpendicular unit vectors; only the handedness is carried over.
        let y = z.cross(x);
        let z = if self.frame.is_mirrored() { -z } else { z };
        Some(Sphere::new(Frame::from_axes(origin, x, y, z), self.radius))
    }

    /// The parameters on this sphere of the point at `uv` of `other`, the same sphere in another frame: the map between
    /// the parameter planes of two frames of one sphere, u unrolled next to `near`, so that the places of the points of
    /// a curve follow it without a jump of a period where `near` follows it. At a pole of this frame, where u names no
    /// direction, u is that of `near`.
    ///
    /// # Parameters
    /// - `other`: this sphere in another frame.
    /// - `uv`: the place on `other`.
    /// - `near`: a place on this sphere next to which u is unrolled; its u stands at a pole.
    ///
    /// # Returns
    /// The place on this sphere of the point `other` has at `uv`.
    ///
    /// # Preconditions
    /// `other` has the centre and the radius of this sphere, each within the linear resolution.
    ///
    /// # Cost
    /// O(1): an evaluation of `other` and an inversion.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Sphere, SurfaceEval};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let about_z = Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0);
    /// let about_x = Sphere::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"), 2.0);
    /// // The pole of the sphere about z lies on the equator of the sphere about x, a quarter turn from its u = 0.
    /// let place = about_x.place_from(&about_z, Vec2::new(0.3, std::f64::consts::FRAC_PI_2), Vec2::ZERO);
    /// assert!(place.coincides(Vec2::new(std::f64::consts::FRAC_PI_2, 0.0), 1e-12));
    /// // The other way round the point is the pole, where u is that of the place it is unrolled next to.
    /// let pole = about_z.place_from(&about_x, place, Vec2::new(0.7, 1.5));
    /// assert_eq!(pole.x, 0.7);
    /// assert!(about_z.eval(pole.x, pole.y).coincides(Vec3::new(0.0, 0.0, 2.0), 1e-12));
    /// ```
    pub fn place_from(&self, other: &Sphere, uv: Vec2, near: Vec2) -> Vec2 {
        assert!(
            self.frame.origin().coincides(other.frame.origin(), LINEAR_RESOLUTION)
                && classify(self.radius - other.radius, LINEAR_RESOLUTION) == Comparison::Within,
            "a place is taken to the same sphere in another frame, got {self:?} and {other:?}"
        );
        let p = other.eval(uv.x, uv.y);
        let place = self.uv_of(p, near);
        // A point within the linear resolution of a pole lies on every meridian.
        match classify(self.frame.local(p).radial_distance(), LINEAR_RESOLUTION) {
            Comparison::Within => Vec2::new(near.x, place.y),
            Comparison::Less | Comparison::Greater => place,
        }
    }

    /// The change of u over one turn of `circle`, which lies on the sphere, in the direction of its parameter: ±2π
    /// where the circle separates the poles, so that its points run once around the axis of the sphere, + where they
    /// run the way u grows; 0 where both poles lie on one side of its plane. None where the circle runs through a
    /// pole (its plane holds a pole within the [`LINEAR_RESOLUTION`]): no curve in the parameter plane follows it
    /// there, since u jumps at the pole.
    ///
    /// The winding of the curve in the parameter plane of a circle on the sphere about an axis other than
    /// its own, e.g. the contact curve of a ring blend between two spheres along the circle where they meet.
    ///
    /// # Preconditions
    /// The circle lies on the sphere.
    ///
    /// # Cost
    /// O(1).
    pub fn winding_of(&self, circle: &Circle) -> Option<f64> {
        let f = circle.frame();
        let normal = f.x().cross(f.y());
        let pole = self.frame.z() * self.radius;
        let side = |p: Vec3| (p - f.origin()).dot(normal);
        // The distances of the poles from the plane of the circle, against the linear resolution: a pole within it
        // lies on the circle.
        let (north, south) = (
            classify(side(self.frame.origin() + pole), LINEAR_RESOLUTION),
            classify(side(self.frame.origin() - pole), LINEAR_RESOLUTION),
        );
        match (north, south) {
            (Comparison::Within, _) | (_, Comparison::Within) => return None,
            (Comparison::Less, Comparison::Less) | (Comparison::Greater, Comparison::Greater) => return Some(0.0),
            (Comparison::Less, Comparison::Greater) | (Comparison::Greater, Comparison::Less) => {}
        }
        let about = self.frame.x().cross(self.frame.y());
        // The poles lie on opposite sides of the plane, each beyond the resolution: their distances differ by
        // 2·radius·(normal · axis), so its sign is far from the rounding.
        Some(
            match compare_exact(
                normal.dot(about),
                0.0,
                "the sign of the normal against the axis where the plane separates the poles beyond the resolution",
            ) {
                Ordering::Greater => TAU,
                Ordering::Less | Ordering::Equal => -TAU,
            },
        )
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

    /// ∂u^i ∂v^j S = ρ·cos^(j)(v)·r^(i)(u) for i ≥ 1, and ρ·(cos^(j)(v)·r(u) + sin^(j)(v)·z) for i = 0: in closed form
    /// for every order.
    ///
    /// # Preconditions
    /// i + j ≥ 1.
    fn partial(&self, u: f64, v: f64, i: usize, j: usize) -> Vec3 {
        let (cv, sv) = cos_sin_derivative(v, j);
        let value = if i == 0 {
            self.frame.radial(u) * cv + self.frame.z() * sv
        } else {
            self.frame.radial_derivative(u, i) * cv
        };
        value * self.radius
    }
}

impl SurfaceEval for Sphere {
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        self.frame.origin() + self.frame.direction_at(u, v) * self.radius
    }

    /// [`Sphere::partial`] of every order.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        let mut d = SurfaceDerivatives::new(order);
        d.set(0, 0, self.eval(u, v));
        for k in 1..=order {
            for i in 0..=k {
                d.set(i, k - i, self.partial(u, v, i, k - i));
            }
        }
        d
    }

    /// In closed form to every order, as the derivatives.
    fn has_fourth_derivatives(&self) -> bool {
        true
    }

    /// [`Sphere::partial`] of the fourth order.
    fn fourth_derivatives(&self, u: f64, v: f64) -> Option<[Vec3; FOURTH_DERIVATIVES]> {
        Some(std::array::from_fn(|i| {
            self.partial(u, v, i, NEXT_DERIVATIVE_ORDER - i)
        }))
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

    /// Exact up to rounding ([`latitude_extent`] without a major radius).
    ///
    /// # Cost
    /// O(1).
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        latitude_extent(&self.frame, 0.0, self.radius, region, d)
    }

    /// Axis the normal at the middle of `region`, half angle (v1 − v0) / 2 + (u1 − u0) / 2 · max |cos v|.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        latitude_cone(&self.frame, region)
    }

    /// Quarters of the period in both directions.
    /// The poles, the u lines at v = ±π/2.
    fn poles(&self) -> Vec<Singularity> {
        vec![
            Singularity::new(ParameterAxis::U, -FRAC_PI_2, SingularityKind::Pole),
            Singularity::new(ParameterAxis::U, FRAC_PI_2, SingularityKind::Pole),
        ]
    }

    /// The poles ([`SurfaceEval::poles`]) and the seams of u, at the multiples of 2π.
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut out = Vec::new();
        poles_in(&mut out, &self.poles(), region);
        seams_in(&mut out, ParameterAxis::V, across(region, ParameterAxis::V), 0.0, TAU);
        out
    }

    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        (
            angle_spans(region.min.x, region.max.x),
            angle_spans(region.min.y, region.max.y),
        )
    }

    /// v: the lengths are |S_u| = ρ(v), the radius of the parallel, and a constant |S_v|.
    fn lengths_depend_on(&self) -> Option<ParameterAxis> {
        Some(ParameterAxis::V)
    }

    /// The meridians and the parallels of a surface of revolution are its lines of curvature.
    fn has_principal_parameter_lines(&self, _region: Box2) -> bool {
        true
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

    /// In closed form: S = o + ρ·(cos v·r(u) + sin v·z), so ∂uⁱ ∂vʲ S = ρ·cos⁽ʲ⁾(v)·r⁽ⁱ⁾(u) for i ≥ 1, ±ρ cos v or
    /// ±ρ sin v times ±cos u·x ± sin u·y, and ρ·(cos⁽ʲ⁾(v)·r(u) + sin⁽ʲ⁾(v)·z) for i = 0, a unit combination of the axes.
    /// With B the stretch of the axes ([`Frame::stretch_bound`], 1 up to their rounding): |∂vʲ S| ≤ ρ·B, and for
    /// i ≥ 1 ρ·B times the largest |cos v| (j even) or |sin v| (j odd) over [v0, v1] ([`Wave::enclosure`], rounded
    /// outward), so that the derivatives along the parallels shrink towards a pole. Finite everywhere, also at the
    /// poles, where the map of the parameters stays smooth and only the normal fails; beyond them lies no domain, where
    /// no region is asked. The searches take a sphere by its exact surface, not by Taylor patches
    /// ([`Surface::has_taylor_patches`]); these bounds serve the proof of a curve on it.
    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        let (v0, v1) = (region.min.y, region.max.y);
        let largest = |wave: Wave| UpperBound::new(wave.enclosure(v0, v1).largest_magnitude());
        let whole = UpperBound::new(self.radius) * self.frame.stretch_bound();
        let (even, odd) = (
            whole * largest(Wave::new(0.0, 1.0, 0.0)),
            whole * largest(Wave::new(0.0, 0.0, 1.0)),
        );
        Some(HigherDerivativeBounds {
            third: [whole, even, odd, even],
            fourth: [whole, odd, even, odd, even],
        })
    }

    /// S = o + ρ·(cos v·r(u) + sin v·z): a surface of revolution ([`Frame::revolution_enclosures`]) with A = ρ·cos v
    /// and B = ρ·sin v, their derivatives over the range of v ([`Wave::cosine_sine_enclosures`]). Finite everywhere,
    /// also at the poles, as the bounds.
    fn derivative_enclosures(&self, region: Box2) -> Option<DerivativeEnclosures> {
        let d = Wave::cosine_sine_enclosures(region.min.y, region.max.y);
        let radius = Range::point(self.radius);
        let along = d.map(|[c, _]| radius.times(c));
        let height = d.map(|[_, s]| radius.times(s));
        Some(
            self.frame
                .revolution_enclosures(region.min.x, region.max.x, along, height),
        )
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

    /// Two angles.
    fn parameters_are_lengths(&self) -> [bool; 2] {
        [false, false]
    }

    /// The frame moved, the radius times the factor of `t`.
    fn similar(&self, t: &Transform) -> Option<Surface> {
        Some(Surface::Sphere(Sphere::new(
            self.frame.transformed(t),
            self.radius * t.length_factor(),
        )))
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
        // A ball that reaches the centre leaves no statement, which holds either way.
        match ball_half_angle(half, distance) {
            Some(angle) => NormalCone::rounded(towards * (self.frame.sigma() / distance), angle),
            None => NormalCone::all(),
        }
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::{cos, sin, sqrt};

    use super::*;
    use crate::domain::SurfaceSide;
    use crate::test_support::*;

    /// The enclosures of the partial derivatives hold them with their signs over the regions of the bounds, up to the
    /// poles, and shrink with the region.
    #[test]
    fn the_enclosures_of_a_sphere_hold_its_derivatives_up_to_its_poles_and_shrink_with_the_region() {
        let s = sphere();
        for (u0, u1, v0, v1) in [
            (0.1, 0.4, -0.3, 0.8),
            (0.0, TAU, -FRAC_PI_2, FRAC_PI_2),
            (2.0, 2.05, FRAC_PI_2 - 0.05, FRAC_PI_2),
            (5.0, 5.3, -FRAC_PI_2, -1.2),
        ] {
            check_derivative_enclosures(&s, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)), 4);
        }
        check_enclosures_shrink(&s, Box2::new(Vec2::new(0.1, -0.3), Vec2::new(0.4, 0.8)), 4);
    }

    #[test]
    fn the_bounds_of_the_higher_derivatives_of_a_sphere_hold_up_to_its_poles_and_it_takes_no_patches() {
        let s = sphere();
        for (u0, u1, v0, v1) in [
            (0.1, 0.4, -0.3, 0.8),
            (0.0, TAU, -FRAC_PI_2, FRAC_PI_2),
            (2.0, 2.05, FRAC_PI_2 - 0.05, FRAC_PI_2),
            (5.0, 5.3, -FRAC_PI_2, -1.2),
        ] {
            check_higher_derivative_bounds(&s, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)));
        }
        // Towards a pole the derivatives along the parallels shrink with cos v.
        let near = s
            .higher_derivative_bounds(Box2::new(Vec2::new(2.0, FRAC_PI_2 - 0.05), Vec2::new(2.05, FRAC_PI_2)))
            .expect("bounds of a sphere");
        assert!(near.fourth[4].value() < 0.06 * s.radius && near.fourth[0].value() >= s.radius);
        let r = Box2::new(Vec2::new(0.1, -0.3), Vec2::new(0.4, 0.8));
        assert!(Surface::Sphere(s).approximate(r).is_none());
    }

    fn sphere() -> Sphere {
        Sphere::new(
            Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel"),
            1.5,
        )
    }

    /// Points of the rim of a lune of a full round, between −x and +y with its tips on the axis z.
    fn lune_points(o: Vec3, r: f64) -> [Vec3; 4] {
        [o + Vec3::Z * r, o - Vec3::Z * r, o - Vec3::X * r, o + Vec3::Y * r]
    }

    #[test]
    fn a_sphere_with_its_poles_off_points_is_the_same_sphere_with_a_pole_far_from_them() {
        let o = Vec3::new(1.0, 2.0, 3.0);
        let s = Sphere::new(Frame::new(o, -Vec3::X, Vec3::Z).expect("not parallel"), 5.0);
        let points = lune_points(o, 5.0);
        let towards = Vec3::new(-1.0, 1.0, 0.0);
        let moved = s.with_poles_off(towards, &points).expect("a direction");
        assert_eq!(moved.frame().origin(), o);
        assert_eq!(moved.radius(), 5.0);
        // The file's pole lay on a point; the new poles lie at least 45° from every point.
        for p in points {
            let cosine = (p - o).dot(moved.frame().z()) / 5.0;
            assert!(cosine.abs() <= sqrt(0.5) + 1e-12, "{p:?} at the cosine {cosine}");
        }
        // The face lies around u = 0.
        assert!((moved.eval(0.0, 0.0) - (o + Vec3::new(-1.0, 1.0, 0.0) * (5.0 * sqrt(0.5)))).length() < 1e-12);
    }

    #[test]
    fn a_sphere_with_its_poles_off_keeps_the_direction_of_its_normal() {
        let o = Vec3::ZERO;
        let (x, y) = (Vec3::X, Vec3::Y);
        let mirrored = Sphere::new(Frame::from_axes(o, x, y, -x.cross(y)), 2.0);
        let moved = mirrored
            .with_poles_off(Vec3::new(-1.0, 1.0, 0.0), &lune_points(o, 2.0))
            .expect("a direction");
        let inward = moved.normal(0.3, 0.2).dot(moved.eval(0.3, 0.2) - o);
        assert!(
            inward < 0.0,
            "the normal of a mirrored frame points into the sphere: {inward}"
        );
    }

    #[test]
    fn a_hemisphere_has_its_pole_in_its_middle() {
        let s = sphere();
        let (o, r) = (s.frame().origin(), s.radius());
        let rim: Vec<Vec3> = (0..16)
            .map(|k| {
                let (sin, cos) = sin_cos(TAU * k as f64 / 16.0);
                o + (Vec3::X * cos + Vec3::Y * sin) * r
            })
            .collect();
        let moved = s.with_poles_off(-Vec3::Z, &rim).expect("a direction");
        assert!(moved.frame().z().dist(-Vec3::Z) < 1e-12, "{:?}", moved.frame().z());
    }

    /// The sphere of the tests in a frame turned against its own, its poles elsewhere.
    fn turned() -> Sphere {
        let s = sphere();
        Sphere::new(
            Frame::new(s.frame().origin(), Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.0, 1.0, 4.0)).expect("not parallel"),
            s.radius(),
        )
    }

    #[test]
    fn a_place_in_another_frame_is_the_same_point_unrolled_next_to_the_reference() {
        let (s, t) = (sphere(), turned());
        for (u, v) in [(0.4, 0.3), (-2.0, -1.1), (5.5, 1.4)] {
            for near_u in [0.0, 7.0, -12.0] {
                let near = Vec2::new(near_u, 0.0);
                let place = t.place_from(&s, Vec2::new(u, v), near);
                assert!(t.eval(place.x, place.y).dist(s.eval(u, v)) < 1e-12, "({u}, {v})");
                assert!((place.x - near_u).abs() <= PI, "{place:?} next to {near_u}");
            }
            // There and back is the place, unrolled next to itself.
            let there = t.place_from(&s, Vec2::new(u, v), Vec2::ZERO);
            let back = s.place_from(&t, there, Vec2::new(u, v));
            assert!(back.coincides(Vec2::new(u, v), 1e-12), "{back:?}");
        }
    }

    #[test]
    fn a_place_in_its_own_frame_is_the_place_unrolled() {
        let s = sphere();
        let place = s.place_from(&s, Vec2::new(0.5, -0.2), Vec2::new(TAU, 0.0));
        assert!(place.coincides(Vec2::new(0.5 + TAU, -0.2), 1e-12), "{place:?}");
    }

    #[test]
    fn at_a_pole_of_the_frame_a_place_takes_the_u_of_the_reference() {
        let (s, t) = (sphere(), turned());
        let pole = t.frame().origin() + t.frame().z() * t.radius();
        let on_s = s.uv_of(pole, Vec2::ZERO);
        let place = t.place_from(&s, on_s, Vec2::new(2.5, 0.0));
        assert_eq!(place.x, 2.5);
        // The general case gives the same point, whatever its u.
        assert!((place.y - FRAC_PI_2).abs() < 1e-12, "{place:?}");
        assert!(t.eval(place.x, place.y).dist(s.eval(on_s.x, on_s.y)) < 1e-12);
    }

    #[test]
    #[should_panic(expected = "the same sphere in another frame")]
    fn a_place_is_taken_only_to_the_same_sphere() {
        let s = sphere();
        let larger = Sphere::new(*s.frame(), s.radius() + 1.0);
        larger.place_from(&s, Vec2::ZERO, Vec2::ZERO);
    }

    #[test]
    fn no_direction_gives_no_frame() {
        assert!(sphere().with_poles_off(Vec3::ZERO, &[Vec3::X]).is_none());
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
        assert_eq!(s.winding_of(&latitude(0.4, x, y)), Some(TAU));
        assert_eq!(s.winding_of(&latitude(-0.4, y, x)), Some(-TAU), "against u");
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
        assert_eq!(s.winding_of(&tilted(0.3, 0.5)).map(f64::abs), Some(TAU));
        assert_eq!(s.winding_of(&tilted(0.7, 0.5)), Some(0.0));
        assert_eq!(s.winding_of(&tilted(PI - 0.7, 0.5)), Some(0.0), "near the other pole");
        // Tilted by its angular radius exactly it runs through the pole: no curve of the parameter plane follows it.
        assert_eq!(s.winding_of(&tilted(0.5, 0.5)), None);
        assert_eq!(s.winding_of(&tilted(PI - 0.5, 0.5)), None, "through the other pole");
    }

    #[test]
    fn derivatives_match_differences() {
        for (u, v) in [(0.8, -0.4), (5.0, 1.2)] {
            check_surface_derivatives(&sphere(), u, v);
            check_fourth_derivatives(&sphere(), u, v);
        }
    }

    #[test]
    fn the_extent_along_a_direction_is_that_of_the_points_and_of_the_whole_sphere_its_radius() {
        for (low, high) in [
            ((0.3, -1.2), (0.35, -1.15)),
            ((-1.0, 0.5), (2.5, 1.4)),
            ((0.0, -FRAC_PI_2), (TAU, 0.3)),
        ] {
            check_extent_along(&sphere(), Box2::new(Vec2::new(low.0, low.1), Vec2::new(high.0, high.1)));
        }
        let whole = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
        let d = Vec3::new(0.6, -0.48, 0.64);
        let (lo, hi) = sphere().extent_along(whole, d);
        let middle = sphere().frame().origin().dot(d);
        assert!((lo - middle + sphere().radius()).abs() < 1e-12 && (hi - middle - sphere().radius()).abs() < 1e-12);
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
        for (u, v, h) in [(2.0, 0.6, 0.3), (-1.0 + TAU, -1.0, -0.2)] {
            check_analytic_inverse(&sphere(), (u, v, h), Vec2::new(u, 0.0));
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
