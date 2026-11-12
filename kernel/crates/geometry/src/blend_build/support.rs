//! The supports of a blend evaluated for its system: point, unit normal and their derivatives up to the second order,
//! on a surface or on a curve.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_numerics::{Vec2, Vec3, compare_exact};

use super::Build;
use crate::blend::BlendSupport;
use crate::curve_support::CurveSupport;
use crate::derivatives::SurfaceDerivatives;
use crate::eval::{CurveEval, SurfaceEval};
use crate::surface::Surface;

/// A support evaluated at (u, v) for the system: the point, the unit normal (that of the surface) and its
/// derivatives by u and v, and the derivatives of the point.
pub(crate) struct SupportPoint {
    pub(crate) point: Vec3,
    pub(crate) normal: Vec3,
    pub(crate) su: Vec3,
    pub(crate) sv: Vec3,
    pub(crate) nu: Vec3,
    pub(crate) nv: Vec3,
}

/// The second derivatives of a support at (u, v), of the point and of the unit normal, for the second order of the
/// system ([`BlendSurface::accelerations`]).
pub(crate) struct SupportBend {
    pub(crate) suu: Vec3,
    pub(crate) suv: Vec3,
    pub(crate) svv: Vec3,
    pub(crate) nuu: Vec3,
    pub(crate) nuv: Vec3,
    pub(crate) nvv: Vec3,
}

impl SupportPoint {
    /// The support at (u, v): n = N / |N| with N = S_u × S_v oriented like the normal of the surface, and its
    /// derivatives (N_u − n (n · N_u)) / |N| by Weingarten's rule; empty where N vanishes (a pole).
    ///
    /// # Cost
    /// The derivatives of the surface up to the second order.
    pub(crate) fn at(surface: &Surface, u: f64, v: f64) -> Option<SupportPoint> {
        SupportPoint::of(surface, u, v, &surface.derivatives(u, v, 2)).map(|(p, _, _)| p)
    }

    /// The support at (u, v) from its derivatives `d` (at least of the second order), with the sign that orients
    /// N = S_u × S_v like the normal of the surface and |N|.
    fn of(surface: &Surface, u: f64, v: f64, d: &SurfaceDerivatives) -> Option<(SupportPoint, f64, f64)> {
        let (su, sv) = (d.at(1, 0), d.at(0, 1));
        let big = su.cross(sv);
        let length = big.length();
        // As for every normalization, only a length of exactly zero leaves no direction.
        if compare_exact(length, 0.0, "a length, not negative, whose zero alone has no direction") == Ordering::Equal {
            return None;
        }
        let normal = surface.normal(u, v);
        let sign = match compare_exact(
            normal.dot(big),
            0.0,
            "the normal of the surface is parallel to N, so the product is ± its length, not zero",
        ) {
            Ordering::Less => -1.0,
            Ordering::Equal | Ordering::Greater => 1.0,
        };
        let n = big * (sign / length);
        let derive = |dn: Vec3| {
            let dn = dn * sign;
            (dn - n * n.dot(dn)) * (1.0 / length)
        };
        let nu = derive(d.at(2, 0).cross(sv) + su.cross(d.at(1, 1)));
        let nv = derive(d.at(1, 1).cross(sv) + su.cross(d.at(0, 2)));
        let point = SupportPoint {
            point: d.at(0, 0),
            normal: n,
            su,
            sv,
            nu,
            nv,
        };
        Some((point, sign, length))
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
        let (p, sign, length) = SupportPoint::of(surface, u, v, &d)?;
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
        match self.definition.support_at(side) {
            BlendSupport::Surface(s, _) => SupportPoint::at(s, u, v),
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
                    .map_or(place.x, |p| crate::periodic::unroll(place.x, near.x, p));
                Vec2::new(along, crate::periodic::unroll(place.y, near.y, TAU))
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
