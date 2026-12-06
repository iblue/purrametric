//! The supports of a blend evaluated for its system: point, unit normal and their derivatives up to the second order,
//! on a surface or on a curve.

use std::cell::Cell;
use std::f64::consts::TAU;

use pm_geometry::{BlendSupport, CurveEval, CurveSupport, Surface, SurfaceDerivatives, SurfaceEval};
use pm_numerics::{Vec2, Vec3};

use super::Build;

/// A support evaluated at (u, v) for the system: the point, the unit normal (that of the surface) and its
/// derivatives by u and v, and the derivatives of the point.
#[derive(Clone, Copy)]
pub(crate) struct SupportPoint {
    pub(crate) point: Vec3,
    pub(crate) normal: Vec3,
    pub(crate) su: Vec3,
    pub(crate) sv: Vec3,
    pub(crate) nu: Vec3,
    pub(crate) nv: Vec3,
}

/// The second derivatives of a support at (u, v), of the point and of the unit normal, for the second order of the
/// system ([`Build::accelerations`]).
pub(crate) struct SupportBend {
    pub(crate) suu: Vec3,
    pub(crate) suv: Vec3,
    pub(crate) svv: Vec3,
    pub(crate) nuu: Vec3,
    pub(crate) nuv: Vec3,
    pub(crate) nvv: Vec3,
}

/// The sign that orients N = S_u × S_v of each support like its normal, as the first evaluation of a solve found it:
/// the places of one solve lie within a Newton of each other, on one piece of the surface where N does not vanish, and
/// a continuous normal keeps its sign along N there. One evaluation of the normal of the surface serves every
/// evaluation of the solve, each of which would ask the surface for it again.
///
/// Invariant: an entry present is the sign at a place of its support that a solve evaluated. Established by
/// [`SupportPoint::at`].
///
/// # Cost
/// Two optional numbers.
#[derive(Default)]
pub(crate) struct Orientation {
    signs: [Cell<Option<f64>>; 2],
}

impl SupportPoint {
    /// The support at (u, v): n = N / |N| with N = S_u × S_v oriented like the normal of the surface, and its
    /// derivatives (N_u − n (n · N_u)) / |N| by Weingarten's rule; empty where N vanishes (a pole). The orientation
    /// is that of the normal of the surface at this place, the first the support is evaluated at, and then the
    /// one kept ([`Orientation`]).
    ///
    /// # Cost
    /// The derivatives of the surface up to the second order, and its normal where `orientation` has none.
    pub(crate) fn at(surface: &Surface, u: f64, v: f64, orientation: &Cell<Option<f64>>) -> Option<SupportPoint> {
        let d = surface.derivatives(u, v, 2);
        let (point, sign, _) = SupportPoint::of(surface, u, v, &d, orientation.get())?;
        orientation.set(Some(sign));
        Some(point)
    }

    /// The support at (u, v) from its derivatives `d` (at least of the second order), with the sign that orients
    /// N = S_u × S_v like the normal of the surface (`orientation` if known, otherwise the normal of the surface
    /// there) and |N|; empty where N vanishes.
    ///
    /// The surface is asked for its normal only where N does not vanish. Where it vanishes there is nothing
    /// to orient, and not every surface has a normal there: a loft has none where its derivatives are parallel, and a
    /// Newton of the cross section on a loft whose section map folds, started from the predictor of a step, reached
    /// such a place exactly and failed on the precondition of the normal of the loft.
    fn of(
        surface: &Surface,
        u: f64,
        v: f64,
        d: &SurfaceDerivatives,
        orientation: Option<f64>,
    ) -> Option<(SupportPoint, f64, f64)> {
        d.normal()?;
        let oriented = match orientation {
            Some(sign) => d.oriented_normal_by(sign)?,
            None => d.oriented_normal(surface.normal(u, v))?,
        };
        let point = SupportPoint {
            point: d.at(0, 0),
            normal: oriented.n,
            su: d.at(1, 0),
            sv: d.at(0, 1),
            nu: oriented.nu,
            nv: oriented.nv,
        };
        Some((point, oriented.sign, oriented.length))
    }

    /// The support by a curve at (s, φ) with its second derivatives: S_φ and everything derived from it vanish.
    ///
    /// # Cost
    /// The derivatives of the curve up to the third order.
    fn on_curve(curve: &CurveSupport, s: f64, phi: f64) -> (SupportPoint, SupportBend) {
        let p = curve.at(s, phi);
        (
            SupportPoint {
                point: p.point,
                normal: p.normal,
                su: p.su,
                sv: Vec3::ZERO,
                nu: p.nu,
                nv: p.nv,
            },
            SupportBend {
                suu: p.suu,
                suv: Vec3::ZERO,
                svv: Vec3::ZERO,
                nuu: p.nuu,
                nuv: p.nuv,
                nvv: p.nvv,
            },
        )
    }

    /// The support at (u, v) with its second derivatives: of the point from the surface, of the normal by
    /// differentiating Weingarten's rule once more, n_ij = (P·N_ij − n_i (n·N_j) − n_j (n·N_i) − n (n_i·N_j)) / |N|
    /// with P = I − n·nᵀ and N_ij the second derivatives of S_u × S_v (third derivatives of the surface); empty at a
    /// pole.
    ///
    /// # Cost
    /// The derivatives of the surface up to the third order.
    pub(crate) fn bent(surface: &Surface, u: f64, v: f64) -> Option<(SupportPoint, SupportBend)> {
        let d = surface.derivatives(u, v, 3);
        let (p, sign, length) = SupportPoint::of(surface, u, v, &d, None)?;
        let (su, sv, suu, suv, svv) = (p.su, p.sv, d.at(2, 0), d.at(1, 1), d.at(0, 2));
        let n = p.normal;
        let big_u = (suu.cross(sv) + su.cross(suv)) * sign;
        let big_v = (suv.cross(sv) + su.cross(svv)) * sign;
        let big_uu = (d.at(3, 0).cross(sv) + suu.cross(suv) * 2.0 + su.cross(d.at(2, 1))) * sign;
        let big_uv = (d.at(2, 1).cross(sv) + suu.cross(svv) + su.cross(d.at(1, 2))) * sign;
        let big_vv = (d.at(1, 2).cross(sv) + suv.cross(svv) * 2.0 + su.cross(d.at(0, 3))) * sign;
        let second = |big_ij: Vec3, (ni, big_i): (Vec3, Vec3), (nj, big_j): (Vec3, Vec3)| {
            (big_ij - n * n.dot(big_ij) - ni * n.dot(big_j) - nj * n.dot(big_i) - n * ni.dot(big_j)) * (1.0 / length)
        };
        let (along_u, along_v) = ((p.nu, big_u), (p.nv, big_v));
        let bend = SupportBend {
            suu,
            suv,
            svv,
            nuu: second(big_uu, along_u, along_u),
            nuv: second(big_uv, along_u, along_v),
            nvv: second(big_vv, along_v, along_v),
        };
        Some((p, bend))
    }
}

impl SupportBend {
    /// The second derivative of the centre σr·n + S along a path through the parameters of the support with the
    /// rate `w`, without the part of the second derivative of the parameters: S″[w, w] + s₀·n″[w, w] + 2s₁·n′[w] +
    /// s₂·n, with s the signed radius σ·r and its first two derivatives along the path.
    pub(super) fn along(&self, p: &SupportPoint, w: Vec2, s: [f64; 3]) -> Vec3 {
        let (wu, wv) = (w.x, w.y);
        let point = self.suu * (wu * wu) + self.suv * (2.0 * wu * wv) + self.svv * (wv * wv);
        let normal = self.nuu * (wu * wu) + self.nuv * (2.0 * wu * wv) + self.nvv * (wv * wv);
        point + normal * s[0] + (p.nu * wu + p.nv * wv) * (2.0 * s[1]) + p.normal * s[2]
    }
}

impl Build<'_> {
    /// The support `side` at its parameters.
    pub(super) fn support_point(&self, side: usize, u: f64, v: f64) -> Option<SupportPoint> {
        self.support_point_in(side, u, v, &Orientation::default())
    }

    /// The support `side` at its parameters, oriented as the other places of one solve ([`Orientation`]).
    pub(super) fn support_point_in(
        &self,
        side: usize,
        u: f64,
        v: f64,
        orientation: &Orientation,
    ) -> Option<SupportPoint> {
        match self.definition.support_at(side) {
            BlendSupport::Surface(s, _) => SupportPoint::at(s, u, v, &orientation.signs[side]),
            BlendSupport::Curve(c) => Some(SupportPoint::on_curve(c, u, v).0),
        }
    }

    /// The support `side` at its parameters, with its second derivatives.
    pub(super) fn support_bent(&self, side: usize, u: f64, v: f64) -> Option<(SupportPoint, SupportBend)> {
        match self.definition.support_at(side) {
            BlendSupport::Surface(s, _) => SupportPoint::bent(s, u, v),
            BlendSupport::Curve(c) => Some(SupportPoint::on_curve(c, u, v)),
        }
    }

    /// `place` as the representative next to `near`: on a periodic direction of a surface, of the angle about a curve,
    /// and of the place along a closed curve, which Newton moves as freely (a rim of a hole, whose foot turns fast where
    /// the ball passes its axis).
    pub(super) fn support_unrolled(&self, side: usize, place: Vec2, near: Vec2) -> Vec2 {
        match self.definition.support_at(side) {
            BlendSupport::Surface(s, _) => s.unrolled(place, near),
            BlendSupport::Curve(c) => {
                let along = c
                    .curve()
                    .period()
                    .map_or(place.x, |p| pm_geometry::unroll(place.x, near.x, p));
                Vec2::new(along, pm_geometry::unroll(place.y, near.y, TAU))
            }
        }
    }

    /// σ of a support: 1 if the centre lies on the side of its normal, −1 otherwise.
    pub(super) fn sigma(&self, side: usize) -> f64 {
        let sign = match self.definition.support_at(side) {
            BlendSupport::Surface(_, c) => c.sign(),
            // The normal about a curve points at the centre.
            BlendSupport::Curve(_) => 1.0,
        };
        sign * self.definition.offset_scale()[side]
    }
}
