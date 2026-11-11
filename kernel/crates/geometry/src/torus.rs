//! The torus: S(u, v) = o + (R + r·cos v)·r(u) + r·sin v·z, u the angle about the axis, v the angle about the circle of
//! the tube.

use std::cmp::Ordering;
use std::f64::consts::TAU;
use std::hash::Hasher;

use pm_numerics::{
    BitHash, Box2, Box3, Comparison, LINEAR_RESOLUTION, Range, Transform, UpperBound, Vec2, Vec3, acos, atan2,
    clamp_exact, classify, compare_exact, cos_sin_derivative, larger_exact, sin_cos,
};

use crate::analytic_box::{box3, conic_box, plus3, sweep3, union3};
use crate::approximation::HigherDerivativeBounds;
use crate::circle::Circle;
use crate::curve::Curve;
use crate::derivatives::SurfaceDerivatives;
use crate::domain::{Domain, DomainLimit, ParameterAxis};
use crate::eval::{AnalyticSurface, DerivativeEnclosures, SurfaceEval};
use crate::frame::Frame;
use crate::normal_cone::NormalCone;
use crate::periodic::{ANGLE_SPAN, angle_spans, unroll};
use crate::singularity::{Singularity, SingularityKind, across, canonical, poles_in, seams_in};
use crate::sphere::latitude_cone;
use crate::surface::Surface;
use crate::wave::Wave;

/// The torus about the axis through the origin of `frame` along z with the major radius R (`major`, from the axis to
/// the centre of the tube) and the minor radius r (`minor`, of the tube). For R > r both directions are periodic; for
/// |R| ≤ r only u is, and v is the arc with R + r·cos v ≥ 0 between the two points on the axis (poles).
///
/// Decision: the horn torus (R = r) counts as a spindle: v runs over [−π, π] with a pole at each end, the one point
/// where the tube touches the axis. Its normal has no limit there that does not depend on the direction of approach,
/// and the domain must not be larger than where the surface is regular, so the pole bounds v as on every spindle.
/// Rejected: excluding R = r from the type, which a fillet of a circular edge with half its radius produces.
///
/// The normal σ·(cos v·r(u) + sin v·z) points out of the tube for a right-handed frame.
///
/// Invariant: `minor` > 0, `major` > −`minor`, `major` ≠ 0 (that would be a sphere), both finite. Established by
/// [`Torus::new`].
///
/// # Cost
/// 120 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Torus {
    frame: Frame,
    major: f64,
    minor: f64,
}

impl Torus {
    /// The torus of `frame` with `major` R and `minor` r.
    ///
    /// # Preconditions
    /// r > 0, R > −r, R ≠ 0, both finite.
    pub fn new(frame: Frame, major: f64, minor: f64) -> Torus {
        assert!(
            compare_exact(minor, 0.0, "a radius as given, checked as the invariant of the type") == Ordering::Greater
                && minor.is_finite(),
            "the minor radius of a torus is positive, got {minor}"
        );
        assert!(
            compare_exact(major, -minor, "radii as given, checked as the invariant of the type") == Ordering::Greater
                && compare_exact(major, 0.0, "a radius as given, checked as the invariant of the type")
                    != Ordering::Equal
                && major.is_finite(),
            "the major radius of a torus is above −minor and not zero, got {major} with the minor {minor}"
        );
        Torus { frame, major, minor }
    }

    /// The frame: origin and z on the axis, x at u = 0.
    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    /// The major radius R.
    pub fn major(&self) -> f64 {
        self.major
    }

    /// The minor radius r.
    pub fn minor(&self) -> f64 {
        self.minor
    }

    /// See [`Surface::parameter_shift_onto`]: (φ, 0) where the frame lies on the axis of `other` turned by φ at its
    /// centre ([`Frame::along_axis_of`]) and both radii agree, all within [`LINEAR_RESOLUTION`]. A torus moved along
    /// its axis is another torus.
    pub(crate) fn parameter_shift_onto(&self, other: &Torus) -> Option<Vec2> {
        let (turn, height) = self.frame.along_axis_of(&other.frame)?;
        let same = classify(height, LINEAR_RESOLUTION) == Comparison::Within
            && classify(self.major - other.major, LINEAR_RESOLUTION) == Comparison::Within
            && classify(self.minor - other.minor, LINEAR_RESOLUTION) == Comparison::Within;
        same.then_some(Vec2::new(turn, 0.0))
    }

    /// True for the spindle torus (apple or lemon) and the horn torus, |R| ≤ r: v is bounded by the poles on the axis
    /// (see [`Torus`]).
    ///
    /// Decision: exact on the stored radii. The kind is a property of the type, not a measurement: periods, domain and
    /// signed distance follow from it, and they must agree for every call. A torus with R a rounding above r is a ring
    /// whose hole is below the resolution; that is the input, not noise of a computation here.
    pub fn is_spindle(&self) -> bool {
        compare_exact(
            self.major,
            self.minor,
            "the stored radii decide the kind of the torus, the horn (R = r) a spindle by the decision of the type",
        ) != Ordering::Greater
    }

    /// For the spindle torus the end v_a of the valid arc v ∈ [−v_a, v_a], with cos v_a = −R / r; π for the horn
    /// torus.
    pub fn spindle_end(&self) -> f64 {
        acos(-self.major / self.minor)
    }

    /// The angle v of a point on the circle of the tube, from its distance ρ from the axis in the half plane of the
    /// circle and its height h: atan2(h, ρ − R). Shared by [`AnalyticSurface::uv_of`] and
    /// [`AnalyticSurface::foot_on_u_line`].
    fn tube_angle(&self, rho: f64, h: f64) -> f64 {
        atan2(h, rho - self.major)
    }
}

impl SurfaceEval for Torus {
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        let (s, c) = sin_cos(v);
        self.frame.origin() + self.frame.radial(u) * (self.major + self.minor * c) + self.frame.z() * (self.minor * s)
    }

    /// With ρ_j the j-th derivative of R + r·cos v: ∂u^i ∂v^j S = ρ_j·r^(i)(u) for i ≥ 1, and ρ_j·r(u) +
    /// r·sin^(j)(v)·z for i = 0.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        let mut d = SurfaceDerivatives::new(order);
        d.set(0, 0, self.eval(u, v));
        for k in 1..=order {
            for i in 0..=k {
                let j = k - i;
                let (cv, sv) = cos_sin_derivative(v, j);
                let rho = if j == 0 {
                    self.major + self.minor * cv
                } else {
                    self.minor * cv
                };
                let value = if i == 0 {
                    self.frame.radial(u) * rho + self.frame.z() * (self.minor * sv)
                } else {
                    self.frame.radial_derivative(u, i) * rho
                };
                d.set(i, j, value);
            }
        }
        d
    }

    fn normal(&self, u: f64, v: f64) -> Vec3 {
        self.frame.direction_at(u, v) * self.frame.sigma()
    }

    fn periods(&self) -> (Option<f64>, Option<f64>) {
        if self.is_spindle() {
            (Some(TAU), None)
        } else {
            (Some(TAU), Some(TAU))
        }
    }

    /// For R > r unbounded (periodic); for the spindle and the horn v ∈ [−v_a, v_a] with a pole at each end.
    fn domain(&self, within: Box2) -> Domain {
        if !self.is_spindle() {
            return Domain::unlimited(within);
        }
        let end = self.spindle_end();
        Domain::cut_in_v(within, -end, end, DomainLimit::Pole)
    }

    /// Conservative: the box of the two arcs with the smallest and the largest radius R + r·cos v over [v0, v1],
    /// grown by the range of r·sin v along z. At fixed u the point is linear in the radius, so the extremes lie on
    /// those arcs.
    ///
    /// # Cost
    /// O(1).
    fn bounding_box(&self, region: Box2) -> Box3 {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let cos = Wave::new(self.major, self.minor, 0.0).range(v0, v1);
        let height = Wave::new(0.0, 0.0, self.minor).range(v0, v1);
        let f = &self.frame;
        let arc = |rho: f64| conic_box(f.origin(), f.x() * rho, f.y() * rho, u0, u1);
        // A radius below 0 lies beyond the domain of a spindle, where the arc has shrunk to the axis.
        let on_axis = |rho: f64| {
            larger_exact(
                rho,
                0.0,
                "a radius beyond the domain is that of the axis; a tie changes nothing",
            )
        };
        let arcs = union3(arc(on_axis(cos.lo())), arc(on_axis(cos.hi())));
        box3(plus3(arcs, sweep3(f.z(), height.lo(), height.hi())))
    }

    /// Exact up to rounding: d · S = d · o + (R + r·cos v)·a(u) + r·sin v·(d · z), with a(u) = (d · r(u)) over the
    /// range of u ([`Wave::range`]). It is linear in a for every v, so its extremes lie at the two ends of that range,
    /// and for each of them it is a wave in v. The box would say little: the extent of a small piece along a direction
    /// near its normal is second order in its size, that of its box first order, and the search for the cut of two tori
    /// that meet at a small angle lost every piece near the cut to that (16,384 pieces at 0.5°). A region with a radius
    /// below 0, beyond the domain of a spindle, where the arc has shrunk to the axis, takes the box.
    ///
    /// # Cost
    /// Four scalar products and three ranges of a wave, O(1).
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let beyond_the_domain = compare_exact(
            Wave::new(self.major, self.minor, 0.0).range(v0, v1).lo(),
            0.0,
            "a radius of the domain of a spindle against the axis, where the formula ends; a tie is on the axis",
        ) == Ordering::Less;
        if beyond_the_domain {
            return self.bounding_box(region).extent_along(d);
        }
        let f = &self.frame;
        let radial = Wave::new(0.0, d.dot(f.x()), d.dot(f.y())).range(u0, u1);
        let height = self.minor * d.dot(f.z());
        let at = |a: f64| Wave::new(self.major * a, self.minor * a, height).range(v0, v1);
        let range = at(radial.lo()).union(at(radial.hi()));
        let base = d.dot(f.origin());
        (base + range.lo(), base + range.hi())
    }

    /// The normal at the middle of `region`, half angle (v1 − v0) / 2 + (u1 − u0) / 2 · max |cos v|, as for the sphere.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        latitude_cone(&self.frame, region)
    }

    /// Quarters of the period in both directions.
    /// On a spindle (also the horn) the poles where the circle of the tube meets the axis, the u lines at
    /// v = ±[`Torus::spindle_end`], where its v ends; none on a ring torus.
    fn poles(&self) -> Vec<Singularity> {
        if !self.is_spindle() {
            return Vec::new();
        }
        let end = self.spindle_end();
        vec![
            Singularity::new(ParameterAxis::U, -end, SingularityKind::Pole),
            Singularity::new(ParameterAxis::U, end, SingularityKind::Pole),
        ]
    }

    /// The seams of u at the multiples of 2π, and those of v on a ring torus; the poles of a spindle
    /// ([`SurfaceEval::poles`]).
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut out = Vec::new();
        poles_in(&mut out, &self.poles(), region);
        if self.periods().1.is_some() {
            seams_in(&mut out, ParameterAxis::U, across(region, ParameterAxis::U), 0.0, TAU);
        }
        seams_in(&mut out, ParameterAxis::V, across(region, ParameterAxis::V), 0.0, TAU);
        canonical(out)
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

    /// The circle about the axis at v (empty where it shrinks to the axis), the circle of the tube at the angle u.
    /// (max |R + r·cos v| over [v0, v1], r): S_u = (R + r·cos v)·r′(u), whose factor ranges as [`Wave::range`] gives
    /// it (for a lemon or an apple R + r·cos v changes sign only beyond the domain), and |S_v| = r. Exact.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        let rho = Wave::new(self.major, self.minor, 0.0).range(region.min.y, region.max.y);
        Some(Vec2::new(rho.largest_magnitude(), self.minor))
    }

    /// In closed form: with ρ_j the j-th derivative of R + r·cos v, ∂u^i ∂v^j S = ρ_j·r^(i)(u) for i ≥ 1, whose
    /// length is |ρ_j| (the derivatives of the radial direction r(u) are unit vectors), and ρ_j·r(u) + r·sin^(j)(v)·z
    /// for i = 0, of length r for j ≥ 1 (ρ_j = r·cos^(j) v there, and r(u) ⊥ z). So every derivative of the third and
    /// the fourth order is bounded by r but ∂u³ S and ∂u⁴ S, by max |R + r·cos v| over the region ([`Wave::enclosure`],
    /// rounded outward). Exact up to the bound of |ρ_j| by r; finite everywhere, the torus is smooth.
    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        let rho = Wave::new(self.major, self.minor, 0.0).enclosure(region.min.y, region.max.y);
        let (along, r) = (UpperBound::new(rho.largest_magnitude()), UpperBound::new(self.minor));
        Some(HigherDerivativeBounds {
            third: [r, r, r, along],
            fourth: [r, r, r, r, along],
        })
    }

    /// S = o + (R + r·cos v)·r(u) + r·sin v·z: a surface of revolution ([`Frame::revolution_enclosures`]) with A = R +
    /// r·cos v and B = r·sin v, their derivatives over the range of v ([`Wave::cosine_sine_enclosures`]). Finite
    /// everywhere, the torus is smooth.
    fn derivative_enclosures(&self, region: Box2) -> Option<DerivativeEnclosures> {
        let d = Wave::cosine_sine_enclosures(region.min.y, region.max.y);
        let minor = Range::point(self.minor);
        let mut along = d.map(|[c, _]| minor.times(c));
        along[0] = along[0].plus(Range::point(self.major));
        let height = d.map(|[_, s]| minor.times(s));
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
                Circle::about_axis(f, self.minor * s, self.major + self.minor * c).map(Curve::Circle)
            }
            ParameterAxis::V => {
                let r = f.radial(at);
                let tube = Frame::from_axes(f.origin() + r * self.major, r, f.z(), r.cross(f.z()));
                Some(Curve::Circle(Circle::new(tube, self.minor)))
            }
        }
    }

    fn transformed(&self, t: &Transform) -> Surface {
        Surface::Torus(Torus::new(self.frame.transformed(t), self.major, self.minor))
    }
}

impl AnalyticSurface for Torus {
    const U_LINES_ARE_CIRCLES: bool = true;
    const V_LINES_ARE_CIRCLES: bool = true;

    /// Only for R > r: otherwise the distance is also zero on the part of the torus that is not the surface.
    fn is_implicit(&self) -> bool {
        !self.is_spindle()
    }

    /// [`Torus::tube_distance`], which for R > r is the distance from the torus.
    ///
    /// # Preconditions
    /// R > r ([`AnalyticSurface::is_implicit`]).
    fn signed_distance(&self, p: Vec3) -> (f64, Vec3) {
        assert!(self.is_implicit(), "the signed distance of a torus needs R > r");
        self.tube_distance(p)
    }

    /// (atan2(b, a), atan2(h, ρ_p − R)): the nearest point lies in the half plane of `p`, on the circle of the tube in
    /// the direction of `p`. Periodic directions are unrolled next to `near`. For the spindle the arc ends at ±v_a;
    /// a direction beyond it has its nearest point at the nearer end (the distance grows with the angle on the circle).
    fn uv_of(&self, p: Vec3, near: Vec2) -> Vec2 {
        let l = self.frame.local(p);
        let u = unroll(l.azimuth(), near.x, TAU);
        let v = self.tube_angle(l.radial_distance(), l.z);
        if !self.is_spindle() {
            return Vec2::new(u, unroll(v, near.y, TAU));
        }
        let end = self.spindle_end();
        Vec2::new(
            u,
            clamp_exact(
                v,
                -end,
                end,
                "an angle beyond an end of the arc has its foot at that end, continuous there; a tie changes nothing",
            ),
        )
    }

    /// The angle of `p` on the circle of the tube at u, with ρ = (p − o) · r(u).
    fn foot_on_u_line(&self, p: Vec3, u: f64) -> f64 {
        let h = self.frame.in_half_plane(p, u);
        self.tube_angle(h.x, h.y)
    }

    /// The angle of `p` about the axis.
    fn foot_on_v_line(&self, p: Vec3, _v: f64) -> f64 {
        self.frame.local(p).azimuth()
    }

    /// [`Torus::tube_gradient_cone`].
    ///
    /// # Preconditions
    /// R > r ([`AnalyticSurface::is_implicit`]); `bounds` is finite and not empty.
    fn gradient_cone(&self, bounds: &Box3) -> NormalCone {
        assert!(self.is_implicit(), "the gradient cone of a torus needs R > r");
        self.tube_gradient_cone(bounds)
    }
}

impl Torus {
    /// σ·(√((ρ_p − R)² + h²) − r) and its gradient, a unit vector: the distance of `p` from the point of the middle
    /// circle in the half plane of `p` (for R < 0 the point of the circle of radius |R| opposite to it), less r, with
    /// the gradient the direction from that point. For R > r it is the signed distance from the torus
    /// ([`AnalyticSurface::signed_distance`]). For every torus it vanishes on the torus (the arc of the profile in the
    /// half plane of each point is the circle of radius r about that point) and is 1-Lipschitz in space: the distance
    /// from the nearest point of the middle circle (for R < 0 from the farthest one), a distance from a set or the
    /// largest of the distances from its points, each of which changes by at most as much as the point moves. Not
    /// smooth on the middle circle and on the axis.
    ///
    /// Addition: the signed distance of a spindle torus is not a distance near the whole surface (near the poles a
    /// point lies nearer to a pole than to the circle of the tube in its half plane), but a search that needs only a
    /// function of space that vanishes on the surface and changes no faster than a distance can take this one.
    ///
    /// # Cost
    /// O(1).
    pub fn tube_distance(&self, p: Vec3) -> (f64, Vec3) {
        let l = self.frame.local(p);
        let (rho, radial) = self.frame.radial_of(l);
        let (a, h) = (rho - self.major, l.z);
        let tube = Vec2::new(a, h).length();
        let sigma = self.frame.sigma();
        let gradient = if compare_exact(
            tube,
            0.0,
            "a length as computed: only 0 has no direction, any other is the direction from the middle circle",
        ) == Ordering::Greater
        {
            (radial * a + self.frame.z() * h) * (1.0 / tube)
        } else {
            radial
        };
        (sigma * (tube - self.minor), gradient * sigma)
    }

    /// A cone that surely contains the gradient of [`Torus::tube_distance`] at every point of `bounds`, as
    /// [`AnalyticSurface::gradient_cone`] has it for R > r: the directions σ·(cos v·r(u) + sin v·z) from the middle
    /// circle of the tube to the points of the box: u over the angles about the axis within which the box lies
    /// ([`Frame::spread_of`]), and v over the angles under which the rectangle of the box in the half plane of the
    /// profile, its distances from the axis less R by its heights, appears from the middle circle (a rectangle that
    /// does not hold the circle lies within half a turn of the direction to its centre, and its extreme angles lie at
    /// its corners); then the normal cone over that range of (u, v). No statement where the box may reach the axis or
    /// the rectangle holds the middle circle.
    ///
    /// # Preconditions
    /// `bounds` is finite and not empty.
    ///
    /// # Cost
    /// O(1).
    pub fn tube_gradient_cone(&self, bounds: &Box3) -> NormalCone {
        let spread = self.frame.spread_of(bounds);
        let Some(half) = spread.half_angle() else {
            return NormalCone::all();
        };
        let (near, far) = spread.distances();
        let (across, (low, high)) = ((near - self.major, far - self.major), spread.heights);
        // The rectangle holds the middle circle where it reaches it from both sides in both coordinates. A side within
        // the linear resolution of the circle may hold it: no statement, which is the answer that holds either way.
        let reaches_down = |lo: f64| match classify(lo, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        let reaches_up = |hi: f64| match classify(hi, LINEAR_RESOLUTION) {
            Comparison::Within | Comparison::Greater => true,
            Comparison::Less => false,
        };
        if reaches_down(across.0) && reaches_up(across.1) && reaches_down(low) && reaches_up(high) {
            return NormalCone::all();
        }
        let middle = atan2((low + high) / 2.0, (across.0 + across.1) / 2.0);
        let corners = [(across.0, low), (across.0, high), (across.1, low), (across.1, high)];
        let angles = corners.map(|(a, h)| unroll(atan2(h, a), middle, TAU) - middle);
        let (lo, hi) = Range::hull(angles)
            .expect("a box has corners")
            .union(Range::point(0.0))
            .ends();
        self.normal_cone(Box2::new(
            Vec2::new(spread.azimuth - half, middle + lo),
            Vec2::new(spread.azimuth + half, middle + hi),
        ))
    }
}

impl BitHash for Torus {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.frame.bit_hash(state);
        self.major.bit_hash(state);
        self.minor.bit_hash(state);
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::domain::SurfaceSide;
    use crate::test_support::*;

    fn frame() -> Frame {
        Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel")
    }

    /// The enclosures of the partial derivatives hold them with their signs, on a ring torus and on a lemon, and
    /// shrink with the region.
    #[test]
    fn the_enclosures_of_a_torus_hold_its_derivatives_and_shrink_with_the_region() {
        for torus in [Torus::new(frame(), 5.0, 2.0), Torus::new(frame(), 1.0, 2.0)] {
            for (u0, u1, v0, v1) in [(0.3, 0.35, -2.0, -1.95), (-1.0, 2.5, 0.5, 1.5), (0.0, TAU, -1.0, 1.0)] {
                check_derivative_enclosures(&torus, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)), 4);
            }
            check_enclosures_shrink(&torus, Box2::new(Vec2::new(0.2, -0.5), Vec2::new(1.0, 0.9)), 4);
        }
    }

    #[test]
    fn the_extent_along_a_direction_is_that_of_the_points_and_within_that_of_the_box() {
        const SAMPLES: usize = 64;
        let torus = Torus::new(frame(), 5.0, 2.0);
        let regions = [
            Box2::new(Vec2::new(0.3, -2.0), Vec2::new(0.35, -1.95)),
            Box2::new(Vec2::new(-1.0, 0.5), Vec2::new(2.5, 3.0)),
            Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU, TAU)),
        ];
        let directions = [Vec3::X, Vec3::new(0.6, -0.48, 0.64), Vec3::new(-0.36, 0.48, 0.8)];
        for region in regions {
            for d in directions {
                let (lo, hi) = torus.extent_along(region, d);
                let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
                for i in 0..=SAMPLES {
                    for j in 0..=SAMPLES {
                        let u = region.min.x + (region.max.x - region.min.x) * i as f64 / SAMPLES as f64;
                        let v = region.min.y + (region.max.y - region.min.y) * j as f64 / SAMPLES as f64;
                        let x = d.dot(torus.eval(u, v));
                        low = low.min(x);
                        high = high.max(x);
                    }
                }
                let slack = 1e-2 * (hi - lo) + 1e-12;
                assert!(lo <= low + 1e-12 && low - lo <= slack, "{lo} against {low}");
                assert!(hi >= high - 1e-12 && hi - high <= slack, "{hi} against {high}");
                let (box_lo, box_hi) = torus.bounding_box(region).extent_along(d);
                assert!(box_lo <= lo + 1e-12 && hi <= box_hi + 1e-12);
            }
        }
    }

    #[test]
    fn the_extent_of_a_small_piece_along_its_normal_is_second_order_in_its_size() {
        let torus = Torus::new(frame(), 5.0, 2.0);
        let side = 0.01;
        let region = Box2::new(Vec2::new(0.3, 0.7), Vec2::new(0.3 + side, 0.7 + side));
        let normal = torus.normal(0.3 + side / 2.0, 0.7 + side / 2.0);
        let (lo, hi) = torus.extent_along(region, normal);
        assert!(hi - lo < side * side, "{}", hi - lo);
    }

    fn tori() -> [Torus; 4] {
        [
            Torus::new(frame(), 3.0, 1.0),
            Torus::new(frame(), 1.0, 1.0),
            Torus::new(frame(), 2.0, 8.0),
            Torus::new(frame(), -1.0, 2.0),
        ]
    }

    #[test]
    fn the_tube_distance_vanishes_on_every_torus_and_is_its_signed_distance_on_a_ring() {
        for t in tori() {
            let (lo, hi) = if t.is_spindle() {
                (-t.spindle_end(), t.spindle_end())
            } else {
                (-PI, PI)
            };
            for k in 0..=8 {
                let (u, v) = (0.7 * f64::from(k), lo + (hi - lo) * f64::from(k) / 8.0);
                let (d, gradient) = t.tube_distance(t.eval(u, v));
                assert!(d.abs() < 1e-12, "{t:?} at ({u}, {v}): {d}");
                if k % 8 != 0 || !t.is_spindle() {
                    // Off the poles the gradient is the normal of the surface.
                    assert!((gradient - t.normal(u, v)).length() < 1e-12, "{t:?} at ({u}, {v})");
                }
                let q = t.eval(u, v) + Vec3::new(0.3, -0.2, 0.1);
                if !t.is_spindle() {
                    assert_eq!(t.tube_distance(q), t.signed_distance(q));
                }
            }
        }
    }

    #[test]
    fn the_tube_distance_changes_no_faster_than_the_point_moves() {
        // Pairs of points across the axis and the middle circle, where it is not smooth, and far from both.
        let points = [
            Vec3::new(0.1, 0.2, 0.3),
            Vec3::new(-0.2, 0.1, -0.4),
            Vec3::new(2.5, 1.0, -1.0),
            Vec3::new(-3.0, 4.0, 2.0),
            Vec3::new(0.5, 1.0, 5.0),
        ];
        for t in tori() {
            for &p in &points {
                for &q in &points {
                    let (dp, dq) = (t.tube_distance(p).0, t.tube_distance(q).0);
                    assert!(
                        (dp - dq).abs() <= p.dist(q) * (1.0 + 1e-12),
                        "{t:?} between {p:?} and {q:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_tube_gradient_cone_holds_the_gradient_at_every_point_of_the_box_on_a_spindle() {
        // The special case against the general one: on a ring torus the cone of the signed distance.
        let ring = tori()[0];
        let probe = Box3::new(Vec3::new(3.0, 0.5, -0.5), Vec3::new(3.5, 1.0, 0.0));
        assert_eq!(ring.tube_gradient_cone(&probe), ring.gradient_cone(&probe));
        for t in [tori()[2], tori()[3]] {
            for corner in [
                Vec3::new(4.0, 1.0, 2.0),
                Vec3::new(-6.0, 2.0, -3.0),
                Vec3::new(1.0, 7.0, 6.0),
            ] {
                let b = Box3::new(corner, corner + Vec3::new(0.4, 0.3, 0.5));
                let cone = t.tube_gradient_cone(&b);
                assert!(
                    !cone.is_all(),
                    "{t:?} over {b:?}: a box away from the axis and the middle circle"
                );
                for i in 0..=4 {
                    for j in 0..=4 {
                        let s = (f64::from(i) / 4.0, f64::from(j) / 4.0);
                        let p = b.min + Vec3::new(0.4 * s.0, 0.3 * s.1, 0.5 * (s.0 + s.1) / 2.0);
                        assert!(cone.contains(t.tube_distance(p).1), "{t:?} at {p:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn derivatives_match_differences() {
        for t in tori() {
            check_surface_derivatives(&t, 0.8, -0.4);
            check_surface_derivatives(&t, 5.0, 0.9);
        }
    }

    #[test]
    fn box_and_cone_contain_the_region() {
        for t in tori() {
            let end = if t.is_spindle() { t.spindle_end() } else { PI };
            for (u0, u1, v0, v1) in [(0.2, 1.3, -1.0, 0.5), (-1.0, 2.5, -end, end), (3.0, 3.4, 0.1, 0.2)] {
                let region = Box2::new(Vec2::new(u0, v0.max(-end)), Vec2::new(u1, v1.min(end)));
                check_surface_bounds(&t, region);
            }
        }
    }

    #[test]
    fn the_kinds_have_their_periods_and_poles() {
        let [ring, horn, apple, lemon] = tori();
        assert_eq!(ring.periods(), (Some(TAU), Some(TAU)));
        assert_eq!(
            ring.domain(Box2::new(Vec2::new(0.0, -4.0), Vec2::new(1.0, 4.0))).limits,
            [None; 4]
        );
        // The horn is the spindle at its limit: its poles at ±π are the one point where the tube touches the axis.
        assert!(horn.is_spindle());
        assert_eq!(horn.spindle_end(), PI);
        assert!(horn.eval(0.3, PI).dist(horn.frame().origin()) < 1e-14);
        assert!(
            horn.parameter_line(ParameterAxis::U, PI).is_none(),
            "the u line through the pole is a point"
        );
        for spindle in [horn, apple, lemon] {
            assert_eq!(spindle.periods(), (Some(TAU), None));
            let d = spindle.domain(Box2::new(Vec2::new(0.0, -4.0), Vec2::new(1.0, 4.0)));
            assert_eq!(d.limit(SurfaceSide::VMin), Some(DomainLimit::Pole));
            assert_eq!(d.limit(SurfaceSide::VMax), Some(DomainLimit::Pole));
            let pole = spindle.eval(1.0, spindle.spindle_end());
            assert!(spindle.frame().local(pole).x.abs() < 1e-14 && spindle.frame().local(pole).y.abs() < 1e-14);
        }
        assert!(ring.is_implicit() && !horn.is_implicit() && !apple.is_implicit());
    }

    #[test]
    fn transformed_keeps_the_parametrization() {
        for t in tori() {
            check_surface_transform(&t, &motion(), 0.4, -0.2);
            check_surface_transform(&t, &reflection(), 2.0, 0.3);
        }
    }

    #[test]
    fn signed_distance_and_uv_of_invert_eval() {
        for (u, v, h) in [(2.0, 0.6 + TAU, 0.3), (-1.0, -2.5, -0.2)] {
            check_analytic_inverse(&tori()[0], (u, v, h), Vec2::new(u, v));
        }
        for spindle in [tori()[2], tori()[3]] {
            let (u, v) = (0.4, 0.3 * spindle.spindle_end());
            let q = spindle.eval(u, v) + spindle.normal(u, v) * 0.1;
            assert!((spindle.uv_of(q, Vec2::new(u, 0.0)) - Vec2::new(u, v)).length() < 1e-13);
        }
    }

    #[test]
    fn uv_of_clamps_to_the_ends_of_the_spindle() {
        let apple = tori()[2];
        let beyond = apple.frame().global(Vec3::new(0.5, 0.0, 0.1));
        let uv = apple.uv_of(beyond, Vec2::ZERO);
        assert_eq!(uv.y, apple.spindle_end());
    }

    #[test]
    #[should_panic(expected = "needs R > r")]
    fn the_signed_distance_of_a_spindle_is_a_bug() {
        tori()[2].signed_distance(Vec3::ZERO);
    }

    #[test]
    fn the_derivative_bounds_take_the_widest_circle_about_the_axis() {
        for t in tori() {
            let whole = t.domain(Box2::new(Vec2::new(0.0, -PI), Vec2::new(1.0, PI))).range;
            let (lo, hi) = (whole.min.y, whole.max.y);
            // The whole tube, the outer half and a band on the inside where the domain reaches it.
            let bands = [(lo, hi), (lo.max(-1.0), hi.min(1.0)), (lo.max(2.0), hi)];
            for (v0, v1) in bands.into_iter().filter(|(v0, v1)| v0 < v1) {
                let region = Box2::new(Vec2::new(0.0, v0), Vec2::new(1.0, v1));
                let b = check_surface_derivative_bounds(&t, region, Vec2::new(exact_bound(), exact_bound()));
                assert_eq!(b.y, t.minor());
            }
        }
    }
}
