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
}
