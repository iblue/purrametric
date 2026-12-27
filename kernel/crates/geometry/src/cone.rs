//! The circular cone: S(u, v) = o + ρ(v)·r(u) + v·cos α·z with ρ(v) = radius + v·sin α, u the angle, v the arc
//! length along the generator.

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, LINEAR_RESOLUTION, Range, Transform, UpperBound, Vec2, Vec3, classify,
    compare_exact, compare_with_tolerance, larger_exact, sin_cos,
};

use crate::analytic_box::{box3, conic_box, segment, union3};
use crate::approximation::HigherDerivativeBounds;
use crate::circle::Circle;
use crate::curve::Curve;
use crate::derivatives::{FIFTH_DERIVATIVES, FOURTH_DERIVATIVES, SurfaceDerivatives};
use crate::domain::{Domain, DomainLimit, ParameterAxis};
use crate::eval::{AnalyticSurface, DerivativeEnclosures, SurfaceEval};
use crate::frame::Frame;
use crate::line::Line;
use crate::normal_cone::NormalCone;
use crate::periodic::{ANGLE_SPAN, angle_spans, single_span, unroll};
use crate::singularity::{Singularity, SingularityKind, across, poles_in, seams_in};
use crate::surface::Surface;
use crate::wave::Wave;

/// The half of a cone with the axis through the origin of `frame` along z, the radius `radius` at v = 0 and the half
/// opening angle α; it widens towards +z for a right-handed frame. Periodic in u, in v bounded by the apex at v =
/// −radius / sin α (a pole). The normal σ·(cos α·r(u) − sin α·z) depends only on u, also at the apex.
///
/// Invariant: `radius` ≥ 0 and finite; 0 < `half_angle` < π/2. Established by [`Cone::new`].
///
/// # Cost
/// 120 bytes, `Copy`. Every evaluation computes sin α and cos α; caching them would cost 16 bytes per surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cone {
    frame: Frame,
    radius: f64,
    half_angle: f64,
}

impl Cone {
    /// The cone of `frame` with `radius` at v = 0 and `half_angle`.
    ///
    /// # Preconditions
    /// `radius` ≥ 0 and finite; 0 < `half_angle` < π/2.
    pub fn new(frame: Frame, radius: f64, half_angle: f64) -> Cone {
        assert!(
            compare_exact(radius, 0.0, "a radius as given, checked as the invariant of the type") != Ordering::Less
                && radius.is_finite(),
            "the radius of a cone is not negative, got {radius}"
        );
        assert!(
            compare_exact(
                half_angle,
                0.0,
                "an angle as given, checked as the invariant of the type"
            ) == Ordering::Greater
                && compare_exact(
                    half_angle,
                    FRAC_PI_2,
                    "an angle as given, checked as the invariant of the type"
                ) == Ordering::Less,
            "the half angle of a cone lies in (0, π/2), got {half_angle}"
        );
        Cone {
            frame,
            radius,
            half_angle,
        }
    }

    /// The frame: origin and z on the axis, x at u = 0.
    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    /// The radius at v = 0.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// The half opening angle α.
    pub fn half_angle(&self) -> f64 {
        self.half_angle
    }

    /// See [`Surface::parameter_shift_onto`]: (φ, h / cos α) where the frame lies on the axis of `other` turned by φ at
    /// the height h ([`Frame::along_axis_of`]), the half angles agree within [`ANGULAR_RESOLUTION`] and the radius at
    /// v = 0 is that of `other` at v = h / cos α, within [`LINEAR_RESOLUTION`]: the same cone with its origin moved
    /// along the axis, where v, the arc length along the generator, grows by h / cos α.
    pub(crate) fn parameter_shift_onto(&self, other: &Cone) -> Option<Vec2> {
        let (turn, height) = self.frame.along_axis_of(&other.frame)?;
        if compare_with_tolerance(self.half_angle, other.half_angle, ANGULAR_RESOLUTION) != Comparison::Within {
            return None;
        }
        let (s, c) = sin_cos(other.half_angle);
        let dv = height / c;
        let same = classify(self.radius - (other.radius + dv * s), LINEAR_RESOLUTION) == Comparison::Within;
        same.then_some(Vec2::new(turn, dv))
    }

    /// The parameter v of the apex, −radius / sin α.
    pub fn apex_v(&self) -> f64 {
        let (s, _) = sin_cos(self.half_angle);
        -self.radius / s
    }

    /// The apex, the point of the axis at v = [`Cone::apex_v`]: exactly on the axis, where `eval` at the apex leaves a
    /// rounding of the vanishing radius across it.
    ///
    /// # Cost
    /// One sine and cosine.
    pub fn apex(&self) -> Vec3 {
        let (_, c) = sin_cos(self.half_angle);
        self.frame.origin() + self.frame.z() * (self.apex_v() * c)
    }

    /// The signed height of `p` over the generator on its side of the axis, run on straight beyond the apex, along the
    /// normal of the cone there. Beside the cone that is the signed distance from it. Beyond the apex, whose distance
    /// says nothing of it, it is the distance by which the cone has to be offset for its image, which ends in an apex
    /// of its own, to pass through `p`; on the axis that of any generator.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cone, Frame};
    /// use pm_numerics::Vec3;
    /// use std::f64::consts::{FRAC_PI_4, SQRT_2};
    ///
    /// // A cone of 90° about z that opens upwards from its apex in the origin; its normal points down and out.
    /// let cone = Cone::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 0.0, FRAC_PI_4);
    /// assert!((cone.height_over_generator(Vec3::new(3.0, 0.0, 1.0)) - SQRT_2).abs() < 1e-12);
    /// // Below the apex, on the axis: offset by √2 / 2 the cone has its apex there.
    /// assert!((cone.height_over_generator(Vec3::new(0.0, 0.0, -1.0)) - SQRT_2 / 2.0).abs() < 1e-12);
    /// ```
    pub fn height_over_generator(&self, p: Vec3) -> f64 {
        let (s, c) = sin_cos(self.half_angle);
        let way = p - self.apex();
        let along = way.dot(self.frame.z());
        let off_axis = (way - self.frame.z() * along).length();
        (off_axis * c - along * s) * self.frame.sigma()
    }

    /// The radius ρ(v) = radius + v·sin α of the circle at v.
    pub fn radius_at(&self, v: f64) -> f64 {
        let (s, _) = sin_cos(self.half_angle);
        self.radius + v * s
    }

    /// Bounds over `region` of |ρ(v)·r⁽ⁱ⁾(u)| and of |sin α·r⁽ⁱ⁾(u)| for every i ≥ 1, the derivatives ∂uⁱ S and ∂uⁱ ∂v S
    /// of every order: r⁽ⁱ⁾(u) is ±cos u·x ± sin u·y, at most as long as the axes stretch a unit vector
    /// ([`Frame::stretch_bound`]), and |ρ| is largest at an end of the range of v, ρ being linear (on ranges, rounded
    /// outward).
    fn radial_bounds(&self, region: Box2) -> (UpperBound, UpperBound) {
        let (s, _) = sin_cos(self.half_angle);
        let rho = Range::new(region.min.y, region.max.y)
            .scaled(s)
            .plus(Range::point(self.radius))
            .largest_magnitude();
        let stretch = self.frame.stretch_bound();
        (UpperBound::new(rho) * stretch, UpperBound::new(s) * stretch)
    }

    /// The partial derivatives of the order N − 1 ≥ 2 at (u, v), place i holding ∂uⁱ ∂vᴺ⁻¹⁻ⁱ S: ρ(v)·r⁽ᴺ⁻¹⁾(u) at the
    /// last place, sin α·r⁽ᴺ⁻²⁾(u) before it, 0 elsewhere, S being linear in v.
    fn highest_partials<const N: usize>(&self, u: f64, v: f64) -> [Vec3; N] {
        let (s, _) = sin_cos(self.half_angle);
        let order = N - 1;
        let mut partials = [Vec3::ZERO; N];
        partials[order] = self.frame.radial_derivative(u, order) * self.radius_at(v);
        partials[order - 1] = self.frame.radial_derivative(u, order - 1) * s;
        partials
    }

    /// The parameter v of the foot of a point on a generator, from its distance ρ from the axis in the half plane of
    /// the generator and its height h: (ρ − radius)·sin α + h·cos α. Shared by [`AnalyticSurface::uv_of`] and
    /// [`AnalyticSurface::foot_on_u_line`].
    fn generator_foot(&self, rho: f64, h: f64) -> f64 {
        let (s, c) = sin_cos(self.half_angle);
        (rho - self.radius) * s + h * c
    }
}

impl SurfaceEval for Cone {
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        let (s, c) = sin_cos(self.half_angle);
        self.frame.origin() + self.frame.radial(u) * (self.radius + v * s) + self.frame.z() * (v * c)
    }

    /// ∂u^i S = ρ(v)·r^(i)(u), ∂u^i ∂v S = sin α·r^(i)(u) (for i = 0 plus cos α·z); everything twice in v is zero.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        let (s, c) = sin_cos(self.half_angle);
        let rho = self.radius + v * s;
        let mut d = SurfaceDerivatives::new(order);
        d.set(0, 0, self.eval(u, v));
        for i in 1..=order {
            d.set(i, 0, self.frame.radial_derivative(u, i) * rho);
        }
        if order >= 1 {
            d.set(0, 1, self.frame.radial(u) * s + self.frame.z() * c);
        }
        for i in 1..order {
            d.set(i, 1, self.frame.radial_derivative(u, i) * s);
        }
        d
    }

    fn normal(&self, u: f64, _v: f64) -> Vec3 {
        let (s, c) = sin_cos(self.half_angle);
        (self.frame.radial(u) * c - self.frame.z() * s) * self.frame.sigma()
    }

    fn periods(&self) -> (Option<f64>, Option<f64>) {
        (Some(TAU), None)
    }

    /// Periodic in u; in v from the apex on (`Pole`).
    fn domain(&self, within: Box2) -> Domain {
        Domain::cut_in_v(within, self.apex_v(), f64::INFINITY, DomainLimit::Pole)
    }

    /// The arcs at v0 and v1: at fixed u the surface is linear in v, so the extremes lie on them. For an unbounded v
    /// the box is unbounded in every coordinate (conservative).
    ///
    /// # Cost
    /// O(1).
    fn bounding_box(&self, region: Box2) -> Box3 {
        let v0 = larger_exact(
            region.min.y,
            self.apex_v(),
            "the region cut at the apex, where the surface ends; a tie changes nothing",
        );
        let v1 = region.max.y;
        if !v1.is_finite() {
            return box3([Range::ALL; 3]);
        }
        let (s, c) = sin_cos(self.half_angle);
        let f = &self.frame;
        let arc = |v: f64| {
            let rho = larger_exact(
                self.radius + v * s,
                0.0,
                "a radius a rounding beyond the apex is that of the apex; a tie changes nothing",
            );
            conic_box(
                f.origin() + f.z() * (v * c),
                f.x() * rho,
                f.y() * rho,
                region.min.x,
                region.max.x,
            )
        };
        box3(union3(arc(v0), arc(v1)))
    }

    /// Exact up to rounding: d · S = d · o + R a(u) + v (sin α · a(u) + cos α (d · z)) with a(u) = d · r(u) is linear
    /// in a and in v, so its extremes lie where both are at an end of their range ([`Wave::range`] for a); also for an
    /// unbounded v. The region ends at the apex.
    ///
    /// # Cost
    /// O(1).
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        let v0 = larger_exact(
            region.min.y,
            self.apex_v(),
            "the region cut at the apex, where the surface ends; a tie changes nothing",
        );
        let v1 = larger_exact(
            region.max.y,
            v0,
            "a region beyond the apex is the apex; a tie changes nothing",
        );
        let (s, c) = sin_cos(self.half_angle);
        let f = &self.frame;
        let radial = Wave::new(0.0, d.dot(f.x()), d.dot(f.y())).range(region.min.x, region.max.x);
        let generator = |a: f64| {
            let [along] = segment(
                [d.dot(f.origin()) + self.radius * a],
                [s * a + c * d.dot(f.z())],
                v0,
                v1,
            );
            along
        };
        generator(radial.lo()).union(generator(radial.hi())).ends()
    }

    /// Axis the normal at the middle of [u0, u1], half angle the angle to the normals at the ends; from a width of π
    /// on, the axis −σ·z with the half angle π/2 − α. Grown by the angular resolution.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        let (u0, u1) = (region.min.x, region.max.x);
        if compare_exact(
            u1 - u0,
            PI,
            "a width of a range of angles as computed: the wide cone holds for every width, the narrow one below half \
             a period, so the threshold decides only which bound is taken",
        ) != Ordering::Less
        {
            return NormalCone::rounded(self.frame.z() * -self.frame.sigma(), FRAC_PI_2 - self.half_angle);
        }
        let axis = self.normal((u0 + u1) / 2.0, 0.0);
        NormalCone::rounded(axis, axis.angle(self.normal(u0, 0.0)))
    }

    /// Quarters of the period in u, one span in v.
    /// The apex, the u line at v = [`Cone::apex_v`].
    fn poles(&self) -> Vec<Singularity> {
        vec![Singularity::new(ParameterAxis::U, self.apex_v(), SingularityKind::Pole)]
    }

    /// The seams of u, at the multiples of 2π, and the apex ([`SurfaceEval::poles`]).
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut out = Vec::new();
        poles_in(&mut out, &self.poles(), region);
        seams_in(&mut out, ParameterAxis::V, across(region, ParameterAxis::V), 0.0, TAU);
        out
    }

    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        (
            angle_spans(region.min.x, region.max.x),
            single_span(region.min.y, region.max.y),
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

    /// A quarter period in u, a single span in v.
    fn span_widths(&self, _u: f64, _v: f64) -> Vec2 {
        Vec2::new(ANGLE_SPAN, f64::INFINITY)
    }

    /// The circle at v (empty at the apex), the generator at the angle u.
    /// (max |ρ(v)| over [v0, v1], 1): S_u = ρ(v)·r′(u) with ρ linear in v, largest at an end of the range (∞ towards
    /// v = ∞), and S_v = sin α·r(u) + cos α·z, a unit vector. Exact.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        let rho = larger_exact(
            self.radius_at(region.min.y).abs(),
            self.radius_at(region.max.y).abs(),
            "magnitudes of a linear factor at the ends of the range, the larger of which bounds it; a tie changes \
             nothing",
        );
        Some(Vec2::new(rho, 1.0))
    }

    /// In closed form: S = o + ρ(v)·r(u) + v·cos α·z with ρ(v) = r + v·sin α (the sine as the evaluation computes it),
    /// so ∂uⁱ S = ρ(v)·r⁽ⁱ⁾(u), ∂uⁱ ∂v S = sin α·r⁽ⁱ⁾(u) for i ≥ 1, and every derivative with v twice vanishes. r⁽ⁱ⁾(u)
    /// is ±cos u·x ± sin u·y, at most as long as the axes stretch a unit vector ([`Frame::stretch_bound`]):
    /// |∂u³ S|, |∂u⁴ S| ≤ max |ρ(v)| over [v0, v1] (at an end, ρ is linear; on ranges, rounded outward) times that,
    /// |∂u² ∂v S|, |∂u³ ∂v S| ≤ sin α times that, the rest 0. Finite everywhere, also at the apex, where the map of the
    /// parameters stays smooth and only the normal fails; beyond the apex lies the other nappe, outside the domain,
    /// where no region is asked. The searches take a cone by its exact surface, not by Taylor patches
    /// ([`Surface::has_taylor_patches`]); these bounds serve the proof of a curve on it.
    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        let (along, across) = self.radial_bounds(region);
        let zero = UpperBound::ZERO;
        Some(HigherDerivativeBounds {
            third: [zero, zero, across, along],
            fourth: [zero, zero, zero, across, along],
        })
    }

    /// In closed form to every order, as the derivatives.
    fn has_fourth_derivatives(&self) -> bool {
        true
    }

    /// ∂u⁴ S = ρ(v)·r⁗(u), ∂u³ ∂v S = sin α·r‴(u), every other one 0: S is linear in v.
    fn fourth_derivatives(&self, u: f64, v: f64) -> Option<[Vec3; FOURTH_DERIVATIVES]> {
        Some(self.highest_partials(u, v))
    }

    /// In closed form to every order, as the derivatives.
    fn has_fifth_derivatives(&self) -> bool {
        true
    }

    /// ∂u⁵ S = ρ(v)·r⁽⁵⁾(u), ∂u⁴ ∂v S = sin α·r⁗(u), every other one 0: S is linear in v.
    fn fifth_derivatives(&self, u: f64, v: f64) -> Option<[Vec3; FIFTH_DERIVATIVES]> {
        Some(self.highest_partials(u, v))
    }

    /// |∂u⁵ S| ≤ max |ρ(v)| and |∂u⁴ ∂v S| ≤ sin α, each times the stretch of the axes, as the third and the fourth
    /// ([`SurfaceEval::higher_derivative_bounds`]); the rest 0. Finite everywhere.
    fn fifth_derivative_bounds(&self, region: Box2) -> Option<[UpperBound; FIFTH_DERIVATIVES]> {
        let (along, across) = self.radial_bounds(region);
        let mut bounds = [UpperBound::ZERO; FIFTH_DERIVATIVES];
        bounds[FIFTH_DERIVATIVES - 2] = across;
        bounds[FIFTH_DERIVATIVES - 1] = along;
        Some(bounds)
    }

    /// S = o + (ρ + v·sin α)·r(u) + v·cos α·z with the sine and the cosine as the evaluation computes them: a surface
    /// of revolution ([`Frame::revolution_enclosures`]) with A = ρ + v·sin α and B = v·cos α over the range of v, A′ =
    /// sin α, B′ = cos α, the rest 0. Finite everywhere, also at the apex, as the bounds.
    fn derivative_enclosures(&self, region: Box2) -> Option<DerivativeEnclosures> {
        let (s, c) = sin_cos(self.half_angle);
        let (zero, v) = (Range::point(0.0), Range::new(region.min.y, region.max.y));
        let along = [
            v.scaled(s).plus(Range::point(self.radius)),
            Range::point(s),
            zero,
            zero,
            zero,
        ];
        let height = [v.scaled(c), Range::point(c), zero, zero, zero];
        Some(
            self.frame
                .revolution_enclosures(region.min.x, region.max.x, along, height),
        )
    }

    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        let f = &self.frame;
        let (s, c) = sin_cos(self.half_angle);
        match axis {
            ParameterAxis::U => Circle::about_axis(f, at * c, self.radius + at * s).map(Curve::Circle),
            ParameterAxis::V => {
                let r = f.radial(at);
                Some(Curve::Line(Line::new(f.origin() + r * self.radius, r * s + f.z() * c)))
            }
        }
    }

    /// u the angle, v the length along the generator.
    fn parameters_are_lengths(&self) -> [bool; 2] {
        [false, true]
    }

    /// The frame moved, the radius times the factor of `t`, the half angle kept.
    fn similar(&self, t: &Transform) -> Option<Surface> {
        Some(Surface::Cone(Cone::new(
            self.frame.transformed(t),
            self.radius * t.length_factor(),
            self.half_angle,
        )))
    }
}

impl AnalyticSurface for Cone {
    const U_LINES_ARE_CIRCLES: bool = false;
    const V_LINES_ARE_CIRCLES: bool = true;

    /// The signed distance holds for points whose foot lies on this half of the cone.
    fn is_implicit(&self) -> bool {
        true
    }

    /// σ·((ρ_p − radius)·cos α − h·sin α), the distance to the generator in the half plane of `p`, gradient
    /// σ·(cos α·r̂ − sin α·z) with r̂ the radial direction of `p`. Not smooth at the apex and on the axis (there
    /// r̂ = x), and only a distance for points whose foot lies on this half of the cone.
    fn signed_distance(&self, p: Vec3) -> (f64, Vec3) {
        let l = self.frame.local(p);
        let (rho, radial) = self.frame.radial_of(l);
        let (s, c) = sin_cos(self.half_angle);
        let sigma = self.frame.sigma();
        (
            sigma * ((rho - self.radius) * c - l.z * s),
            (radial * c - self.frame.z() * s) * sigma,
        )
    }

    /// (atan2(b, a), (ρ_p − radius)·sin α + h·cos α), the foot on the generator in the half plane of `p`, u unrolled
    /// next to `near`. Fills a gap: if that foot lies beyond the apex, the nearest point of the half cone is the apex,
    /// and v is the apex (the foot on the opposite generator lies beyond the apex too).
    fn uv_of(&self, p: Vec3, near: Vec2) -> Vec2 {
        let l = self.frame.local(p);
        let v = larger_exact(
            self.generator_foot(l.radial_distance(), l.z),
            self.apex_v(),
            "a foot beyond the apex is the apex, where the surface ends; a tie changes nothing",
        );
        Vec2::new(unroll(l.azimuth(), near.x, TAU), v)
    }

    /// The foot on the generator at u, with ρ = (p − o) · r(u).
    fn foot_on_u_line(&self, p: Vec3, u: f64) -> f64 {
        let h = self.frame.in_half_plane(p, u);
        self.generator_foot(h.x, h.y)
    }

    /// The angle of `p` about the axis.
    fn foot_on_v_line(&self, p: Vec3, _v: f64) -> f64 {
        self.frame.local(p).azimuth()
    }

    /// The gradient σ·(cos α·r̂ − sin α·z) depends on the angle of the point about the axis only: the normal cone over
    /// the angles within which the box lies ([`Frame::spread_of`]). No statement where the box may reach the axis
    /// (the apex lies on it).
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
    use crate::domain::SurfaceSide;
    use crate::test_support::*;

    #[test]
    fn the_fourth_and_fifth_derivatives_of_a_cone_are_those_of_its_circles_and_generators_and_bounded() {
        let c = cone();
        assert!(c.has_fourth_derivatives() && c.has_fifth_derivatives());
        for (u, v) in [(0.3, -1.0), (2.5, 4.0), (5.9, 0.0)] {
            check_fourth_derivatives(&c, u, v);
            check_fifth_derivatives(&c, u, v);
        }
        let apex = c
            .domain(Box2::new(Vec2::new(0.0, -100.0), Vec2::new(1.0, 0.0)))
            .range
            .min
            .y;
        for (u0, u1, v0, v1) in [
            (0.1, 0.4, -1.0, 2.0),
            (0.0, TAU, apex, 3.0),
            (2.0, 2.05, apex, apex + 0.05),
        ] {
            check_fifth_derivative_bounds(&c, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)));
        }
    }

    #[test]
    fn the_height_over_the_generator_of_a_cone_is_the_offset_whose_image_passes_through_the_point() {
        // The cone of the tests and its mirror image, whose frame turns the other way: over the cone, inside it, and
        // beyond the apex, beside the axis and on it.
        let right = cone();
        let frame = right.frame();
        let left = Cone::new(
            Frame::from_axes(frame.origin(), frame.x(), -frame.y(), frame.z()),
            right.radius(),
            right.half_angle(),
        );
        for cone in [right, left] {
            let apex = cone.apex();
            let beyond = |along: f64, beside: f64| apex + cone.frame().z() * along + cone.frame().x() * beside;
            for p in [
                cone.eval(0.7, 2.0) + cone.normal(0.7, 2.0) * 1.5,
                cone.eval(4.0, 1.0) - cone.normal(4.0, 1.0) * 0.25,
                beyond(-0.8, 0.3),
                beyond(-0.8, 0.0),
            ] {
                let height = cone.height_over_generator(p);
                let (s, c) = sin_cos(cone.half_angle());
                // The image is the cone about the same axis whose apex lies height / sin α farther back.
                let image = apex - cone.frame().z() * (height * cone.frame().sigma() / s);
                let way = p - image;
                let along = way.dot(cone.frame().z());
                let off_axis = (way - cone.frame().z() * along).length();
                assert!((off_axis * c - along * s).abs() < 1e-12, "{p:?}: {height}");
            }
            let over = cone.eval(0.7, 2.0) + cone.normal(0.7, 2.0) * 1.5;
            assert!((cone.height_over_generator(over) - 1.5).abs() < 1e-12);
        }
    }

    /// The enclosures of the partial derivatives hold them with their signs over the regions of the bounds, up to the
    /// apex, and shrink with the region.
    #[test]
    fn the_enclosures_of_a_cone_hold_its_derivatives_up_to_its_apex_and_shrink_with_the_region() {
        let c = cone();
        let apex = c
            .domain(Box2::new(Vec2::new(0.0, -100.0), Vec2::new(1.0, 0.0)))
            .range
            .min
            .y;
        for (u0, u1, v0, v1) in [
            (0.1, 0.4, -1.0, 2.0),
            (0.0, TAU, apex, 3.0),
            (2.0, 2.05, apex, apex + 0.05),
        ] {
            check_derivative_enclosures(&c, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)), 4);
        }
        check_enclosures_shrink(&c, Box2::new(Vec2::new(0.1, -1.0), Vec2::new(0.4, 2.0)), 4);
    }

    #[test]
    fn the_bounds_of_the_higher_derivatives_of_a_cone_hold_up_to_its_apex_and_it_takes_no_patches() {
        let c = cone();
        let apex = c
            .domain(Box2::new(Vec2::new(0.0, -100.0), Vec2::new(1.0, 0.0)))
            .range
            .min
            .y;
        for (u0, u1, v0, v1) in [
            (0.1, 0.4, -1.0, 2.0),
            (0.0, TAU, apex, 3.0),
            (2.0, 2.05, apex, apex + 0.05),
        ] {
            check_higher_derivative_bounds(&c, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)));
        }
        let r = Box2::new(Vec2::new(0.1, -1.0), Vec2::new(0.4, 2.0));
        assert!(Surface::Cone(c).approximate(r).is_none());
    }

    fn cone() -> Cone {
        Cone::new(
            Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel"),
            1.5,
            0.4,
        )
    }

    #[test]
    fn derivatives_match_differences() {
        check_surface_derivatives(&cone(), 0.8, -0.4);
        check_surface_derivatives(&cone(), 5.0, 3.0);
    }

    #[test]
    fn the_extent_along_a_direction_is_that_of_the_points_from_the_apex_on() {
        let apex = cone().apex_v();
        for (low, high) in [
            ((0.3, 1.0), (0.35, 1.05)),
            ((-1.0, 0.5), (2.5, 3.0)),
            ((0.0, apex), (TAU, 1.0)),
        ] {
            check_extent_along(&cone(), Box2::new(Vec2::new(low.0, low.1), Vec2::new(high.0, high.1)));
        }
        // What lies beyond the apex does not count: the surface ends there.
        let (whole, from_apex) = (Vec2::new(0.0, apex - 5.0), Vec2::new(0.0, apex));
        let end = Vec2::new(TAU, 1.0);
        assert_eq!(
            cone().extent_along(Box2::new(whole, end), Vec3::X),
            cone().extent_along(Box2::new(from_apex, end), Vec3::X)
        );
        let endless = Box2::new(from_apex, Vec2::new(TAU, f64::INFINITY));
        assert_eq!(cone().extent_along(endless, cone().frame().z()).1, f64::INFINITY);
    }

    #[test]
    fn box_and_cone_contain_the_region() {
        let apex = cone().apex_v();
        for (u0, u1, v0, v1) in [(0.2, 1.3, -1.0, 2.0), (-1.0, 2.5, apex, 1.0), (0.0, 7.0, 0.0, 3.0)] {
            let region = Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1));
            check_surface_bounds(&cone(), region);
            check_surface_box_is_tight(&cone(), region, 5e-2);
        }
    }

    #[test]
    fn the_apex_is_a_pole() {
        let c = cone();
        let d = c.domain(Box2::new(Vec2::new(0.0, -10.0), Vec2::new(1.0, 10.0)));
        assert_eq!(d.limit(SurfaceSide::VMin), Some(DomainLimit::Pole));
        assert_eq!(d.limit(SurfaceSide::VMax), None);
        assert_eq!(d.range.min.y, c.apex_v());
        assert!(c.radius_at(c.apex_v()).abs() < 1e-15);
        let apex = c.eval(0.0, c.apex_v());
        assert!(apex.dist(c.eval(2.0, c.apex_v())) < 1e-14);
    }

    #[test]
    fn the_apex_lies_on_the_axis_where_the_surface_meets_it() {
        let c = cone();
        let apex = c.apex();
        let f = c.frame();
        let across = apex - f.origin() - f.z() * (apex - f.origin()).dot(f.z());
        assert!(
            across.length() < 1e-15,
            "on the axis up to the rounding of the projection"
        );
        assert!(apex.dist(c.eval(0.0, c.apex_v())) < 1e-14);
        assert!(apex.dist(c.eval(2.0, c.apex_v())) < 1e-14);
    }

    #[test]
    fn transformed_keeps_the_parametrization() {
        check_surface_transform(&cone(), &motion(), 0.4, -1.2);
        check_surface_transform(&cone(), &reflection(), 2.0, 0.3);
    }

    #[test]
    fn signed_distance_and_uv_of_invert_eval() {
        for (u, v, h) in [(2.0, 0.6, 0.3), (-1.0, -1.0, -0.2)] {
            check_analytic_inverse(&cone(), (u, v, h), Vec2::new(u, 0.0));
        }
    }

    #[test]
    fn uv_of_beyond_the_apex_is_the_apex() {
        let c = cone();
        let below = c.frame().global(Vec3::new(0.0, 0.0, c.apex_v() - 5.0));
        assert_eq!(c.uv_of(below, Vec2::ZERO).y, c.apex_v());
    }

    #[test]
    fn the_derivative_bounds_take_the_widest_circle_of_the_region() {
        let c = cone();
        // From the apex outwards and on the other side of v = 0: the circle at the upper end is the widest.
        for (v0, v1) in [(c.apex_v(), 2.0), (-1.0, 0.0), (0.5, 4.0)] {
            let region = Box2::new(Vec2::new(0.3, v0), Vec2::new(2.0, v1));
            let b = check_surface_derivative_bounds(&c, region, Vec2::new(exact_bound(), exact_bound()));
            assert!((b.x - c.radius_at(v1)).abs() < 1e-14, "{b:?}");
        }
        let up = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, f64::INFINITY));
        assert_eq!(c.derivative_bounds(up).map(|b| b.x), Some(f64::INFINITY));
    }
}
