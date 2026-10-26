//! The traits every type of geometry implements: [`SurfaceEval`], [`CurveEval`] and [`PCurveEval`], and
//! [`AnalyticSurface`] for the analytic surfaces with a signed distance in closed form.
//!
//! The traits unify the methods that concern a single object. `box` of the documentation is called `bounding_box`
//! here, because `box` is a reserved word of the language.

use pm_numerics::{Box2, Box3, SolveError, Transform, Vec2, Vec3};

use crate::curve::Curve;
use crate::derivatives::{CurveDerivatives, PCurveDerivatives, SurfaceDerivatives};
use crate::domain::{CurveDomain, Domain};
use crate::normal_cone::NormalCone;
use crate::pcurve::PCurve;
use crate::surface::Surface;

/// A surface (u, v) → (x, y, z).
///
/// Methods with a region have the precondition that the region lies in `domain` (the caller cuts it beforehand) and
/// is not empty.
pub trait SurfaceEval {
    /// The point at (u, v). Defined for every (u, v) in `domain`; in a periodic direction the surface repeats.
    fn eval(&self, u: f64, v: f64) -> Vec3;

    /// The point and every partial derivative up to `order` in one call.
    ///
    /// # Preconditions
    /// `order` ≤ [`crate::MAX_DERIVATIVE_ORDER`].
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives;

    /// The unit normal in the direction S_u × S_v; at a pole the limit.
    fn normal(&self, u: f64, v: f64) -> Vec3;

    /// The period in u and in v; empty where the direction is not periodic.
    fn periods(&self) -> (Option<f64>, Option<f64>);

    /// True if the surface is periodic in u and in v, e.g. a ring torus: a face on it may have no boundary at all.
    fn is_doubly_periodic(&self) -> bool {
        let (pu, pv) = self.periods();
        pu.is_some() && pv.is_some()
    }

    /// The part of `within` in which the surface is defined and regular, with the reason at each side where it ends.
    /// For the whole range: `within` unbounded.
    fn domain(&self, within: Box2) -> Domain;

    /// A box in space that surely contains the image of `region`: conservative and deterministic.
    fn bounding_box(&self, region: Box2) -> Box3;

    /// A cone that surely contains every normal over `region`: conservative and deterministic.
    fn normal_cone(&self, region: Box2) -> NormalCone;

    /// The boundaries of the spans in u and in v that meet `region`, ascending, with the edges of `region`.
    ///
    /// # Preconditions
    /// `region` is bounded in every direction whose spans are angles.
    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>);

    /// The region in which the whole surface appears once: per periodic direction one period [0, P], in the others
    /// the range of `within`; cut to the domain (e.g. a sphere ends at its poles). For drawing or bounding a surface
    /// without a face, with `within` unbounded or a window.
    ///
    /// # Preconditions
    /// `within` is not empty.
    ///
    /// # Cost
    /// One call of `domain`.
    fn principal_region(&self, within: Box2) -> Box2 {
        let (pu, pv) = self.periods();
        let (u0, u1) = pu.map_or((within.min.x, within.max.x), |p| (0.0, p));
        let (v0, v1) = pv.map_or((within.min.y, within.max.y), |p| (0.0, p));
        self.domain(Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))).range
    }

    /// The image under `t` with the same parametrization: `eval(u, v)` of the result is `t.apply_point(eval(u, v))`.
    /// The normal stays S_u × S_v of the image, so a reflection turns it against the image of the old normal.
    ///
    /// # Preconditions
    /// `t` is a rigid motion (scale 1 within the parameter resolution), a reflection allowed.
    fn transformed(&self, t: &Transform) -> Surface;
}

/// A curve t → (x, y, z).
///
/// Methods with a range have the precondition t0 ≤ t1 and that the range lies in `domain`.
pub trait CurveEval {
    /// The point at t; defined for every t in `domain`.
    fn eval(&self, t: f64) -> Vec3;

    /// The point and the derivatives up to `order`.
    ///
    /// # Preconditions
    /// `order` ≤ [`crate::MAX_DERIVATIVE_ORDER`].
    fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives;

    /// The first derivative C′(t): the tangent, scaled by the speed of the parametrization.
    fn derivative(&self, t: f64) -> Vec3 {
        self.derivatives(t, 1).at(1)
    }

    /// The period of a closed curve, otherwise empty.
    fn period(&self) -> Option<f64>;

    /// A cone that surely contains every direction of C′ over [t0, t1]: conservative and deterministic. For the
    /// normal cones of extrusions, whose normals follow from the tangents of their profile.
    fn tangent_cone(&self, t0: f64, t1: f64) -> NormalCone;

    /// The part of [t0, t1] in which the curve is defined and regular, with the reason at each end where it ends.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain;

    /// A box that surely contains the curve over [t0, t1]: conservative and deterministic.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box3;

    /// The boundaries of the spans in [t0, t1], ascending, with t0 and t1.
    ///
    /// # Preconditions
    /// The range is finite where the spans are angles.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64>;

    /// The arc length over [t0, t1]: in closed form where there is one, otherwise with the quadrature of the numerics
    /// per span, with the target parameter resolution times the length of the chord. Deterministic.
    ///
    /// # Preconditions
    /// The range is finite.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the quadrature does not reach its target.
    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError>;

    /// The image under `t` with the same parametrization.
    ///
    /// # Preconditions
    /// `t` is a rigid motion, a reflection allowed.
    fn transformed(&self, t: &Transform) -> Curve;

    /// The range in which the whole curve appears once: one period [0, P] of a closed curve, otherwise the domain
    /// within [t0, t1] (unbounded for the whole curve).
    ///
    /// # Preconditions
    /// t0 ≤ t1.
    ///
    /// # Cost
    /// At most one call of `domain`.
    fn principal_range(&self, t0: f64, t1: f64) -> (f64, f64) {
        principal_range(self.period(), || self.domain(t0, t1))
    }
}

/// A curve t → (u, v) in the parameter plane of a surface.
///
/// The curve knows neither its surface nor its curve in space; which belong to it follows from the topology. It has
/// the direction and the parameter of the curve of its edge, within the tolerance of the edge.
pub trait PCurveEval {
    /// The point at t.
    fn eval(&self, t: f64) -> Vec2;

    /// The point and the derivatives up to `order`.
    ///
    /// # Preconditions
    /// `order` ≤ [`crate::MAX_DERIVATIVE_ORDER`].
    fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives;

    /// The first derivative c′(t): the tangent in the parameter plane, scaled by the speed of the parametrization.
    fn derivative(&self, t: f64) -> Vec2 {
        self.derivatives(t, 1).at(1)
    }

    /// The period of a closed curve, otherwise empty.
    fn period(&self) -> Option<f64>;

    /// The part of [t0, t1] in which the curve is defined.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain;

    /// A box that surely contains the curve over [t0, t1]: conservative and deterministic.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box2;

    /// The boundaries of the spans in [t0, t1], ascending, with t0 and t1.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64>;

    /// The same curve moved by `d`. For aligning on periodic surfaces, where a curve has a representation per multiple
    /// of the period.
    fn shifted(&self, d: Vec2) -> PCurve;

    /// The range in which the whole curve appears once: one period [0, P] of a closed curve, otherwise the domain
    /// within [t0, t1] (unbounded for the whole curve).
    ///
    /// # Preconditions
    /// t0 ≤ t1.
    ///
    /// # Cost
    /// At most one call of `domain`.
    fn principal_range(&self, t0: f64, t1: f64) -> (f64, f64) {
        principal_range(self.period(), || self.domain(t0, t1))
    }
}

/// [`CurveEval::principal_range`] and [`PCurveEval::principal_range`] from the period and the domain of the curve.
fn principal_range(period: Option<f64>, domain: impl FnOnce() -> CurveDomain) -> (f64, f64) {
    match period {
        Some(p) => (0.0, p),
        None => {
            let d = domain();
            (d.t0, d.t1)
        }
    }
}

/// An analytic surface with a signed distance and an inverse in closed form, for the reduction while tracing and
/// for projections in closed form.
///
/// Decision: a cone and a torus whose major radius is not above its minor radius implement the trait too. For them
/// the type does not decide whether the signed distance is valid, its values do; [`AnalyticSurface::is_implicit`]
/// tells, and [`AnalyticSurface::signed_distance`] has it as precondition. [`AnalyticSurface::uv_of`] holds for every
/// such surface, because it is defined as the nearest point. Rejected: two traits by the kind of torus (the kind is a
/// value, not a type).
pub trait AnalyticSurface {
    /// True if the lines u = const are circles in v (sphere, torus), false if they are lines (plane, cylinder, cone).
    const U_LINES_ARE_CIRCLES: bool;

    /// True if the lines v = const are circles in u (every surface of revolution), false for the plane.
    const V_LINES_ARE_CIRCLES: bool;

    /// True if the signed distance is a distance near the whole surface: for plane, cylinder and sphere always, for a
    /// cone near its half (feet beyond the apex lie on the other half, which is not the surface), for a torus only if
    /// the major radius is above the minor (otherwise the distance is also zero on the part of the torus that is not
    /// the surface).
    fn is_implicit(&self) -> bool;

    /// The distance of `p` to the surface with sign (positive on the side of the normal) and its gradient, a unit
    /// vector. Smooth near the surface except where each type names.
    ///
    /// # Preconditions
    /// [`AnalyticSurface::is_implicit`].
    fn signed_distance(&self, p: Vec3) -> (f64, Vec3);

    /// (u, v) of the nearest point of the surface to `p`, periodic directions moved by multiples of the period to lie
    /// nearest to `near` (unrolled). Where the nearest point is not unique (on an axis, in a centre), one of them.
    fn uv_of(&self, p: Vec3, near: Vec2) -> Vec2;

    /// The parameter v of the nearest point to `p` on the whole line u = `u`, in closed form: on a circle its angle
    /// (any representative), on a line the foot. For `u` the u of [`AnalyticSurface::uv_of`] it is the v of `uv_of`
    /// before any clamping, by the same formula.
    fn foot_on_u_line(&self, p: Vec3, u: f64) -> f64;

    /// The parameter u of the nearest point to `p` on the whole line v = `v`, in closed form (any representative on a
    /// circle).
    fn foot_on_v_line(&self, p: Vec3, v: f64) -> f64;
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, TAU};

    use super::*;
    use crate::{Circle, Circle2, Cone, Cylinder, Frame, Frame2, Line, Line2, Plane, Sphere, Torus, unroll};

    fn frame() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    #[test]
    fn the_principal_range_of_a_closed_curve_is_one_period() {
        let circle = Circle::new(frame(), 2.0);
        assert_eq!(circle.principal_range(f64::NEG_INFINITY, f64::INFINITY), (0.0, TAU));
        let circle2 = Circle2::new(Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)), 1.0);
        assert_eq!(circle2.principal_range(-1.0, 1.0), (0.0, TAU));
    }

    #[test]
    fn the_principal_range_of_an_open_curve_is_its_domain() {
        let line = Line::new(Vec3::ZERO, Vec3::X);
        assert_eq!(line.principal_range(-3.0, 4.0), (-3.0, 4.0));
        let line2 = Line2::new(Vec2::ZERO, Vec2::new(0.0, 1.0));
        let d = line2.domain(f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(line2.principal_range(f64::NEG_INFINITY, f64::INFINITY), (d.t0, d.t1));
    }

    #[test]
    fn the_principal_region_takes_a_period_and_the_domain() {
        let cylinder = Cylinder::new(frame(), 1.0);
        let window = Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0));
        assert_eq!(
            cylinder.principal_region(window),
            Box2::new(Vec2::new(0.0, -5.0), Vec2::new(TAU, 5.0))
        );
        let sphere = Sphere::new(frame(), 1.0);
        assert_eq!(
            sphere.principal_region(Box2::unbounded()),
            Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2))
        );
    }

    /// The feet on the parameter lines through the nearest point are that point: the closed forms agree with
    /// `uv_of` up to rounding.
    fn feet_agree_with_uv_of(s: &impl AnalyticSurface, p: Vec3) {
        let uv = s.uv_of(p, Vec2::ZERO);
        let v = s.foot_on_u_line(p, uv.x);
        let u = s.foot_on_v_line(p, uv.y);
        assert!((v - uv.y).abs() < 1e-12, "v {v} against {}", uv.y);
        assert!((unroll(u, uv.x, TAU) - uv.x).abs() < 1e-12, "u {u} against {}", uv.x);
    }

    #[test]
    fn the_feet_on_the_parameter_lines_agree_with_the_inverse() {
        let f = Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel");
        let p = Vec3::new(3.0, -1.5, 2.0);
        feet_agree_with_uv_of(&Plane::new(f), p);
        feet_agree_with_uv_of(&Cylinder::new(f, 1.5), p);
        feet_agree_with_uv_of(&Cone::new(f, 1.0, 0.5), p);
        feet_agree_with_uv_of(&Sphere::new(f, 2.0), p);
        feet_agree_with_uv_of(&Torus::new(f, 3.0, 1.0), p);
    }
}
