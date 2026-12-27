//! The supports of a blend evaluated for its system: point, unit normal and their derivatives up to the second order,
//! on a surface or on a curve.

use std::cell::Cell;
use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_geometry::{
    BlendDefinition, BlendStart, BlendSupport, CurveEval, CurveSupport, MAX_DERIVATIVE_ORDER, SectionSolution, Surface,
    SurfaceDerivatives, SurfaceEval,
};
use pm_numerics::{Comparison, Jet, Jet3, LINEAR_RESOLUTION, Vec2, Vec3, classify, compare_exact, smaller_exact};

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
    /// The support at (u, v) with the derivatives `d` there: n = N / |N| with N = S_u × S_v oriented like the normal of
    /// the surface, and its derivatives (N_u − n (n · N_u)) / |N| by Weingarten's rule; empty where N vanishes (a
    /// pole). The orientation is that of the normal of the surface at this place, the first the support is evaluated
    /// at, and then the one kept ([`Orientation`]).
    ///
    /// # Preconditions
    /// `d` holds the derivatives of the surface at (u, v), or of the surface displaced by a [`Closing`], at least of the
    /// second order.
    ///
    /// # Cost
    /// The normal of the surface where `orientation` has none, otherwise O(1).
    pub(crate) fn at(
        surface: &Surface,
        (u, v): (f64, f64),
        d: &SurfaceDerivatives,
        orientation: &Cell<Option<f64>>,
    ) -> Option<SupportPoint> {
        let (point, sign, _) = SupportPoint::of(surface, u, v, d, orientation.get())?;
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

    /// The support at (u, v) with the derivatives `d` there and its second derivatives: of the point from `d`, of the
    /// normal by differentiating Weingarten's rule once more, n_ij = (P·N_ij − n_i (n·N_j) − n_j (n·N_i) − n (n_i·N_j)) / |N|
    /// with P = I − n·nᵀ and N_ij the second derivatives of S_u × S_v (third derivatives of the surface); empty at a
    /// pole.
    ///
    /// # Preconditions
    /// As for [`SupportPoint::at`], with `d` of the third order.
    ///
    /// # Cost
    /// The normal of the surface, otherwise O(1).
    pub(crate) fn bent(
        surface: &Surface,
        (u, v): (f64, f64),
        d: &SurfaceDerivatives,
    ) -> Option<(SupportPoint, SupportBend)> {
        let (p, sign, length) = SupportPoint::of(surface, u, v, d, None)?;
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

/// The displacement of one support that closes the gap to the other one at a tangent end of a blend
/// ([`pm_geometry::RunOutEnd::Tangent`]).
///
/// Two supports that touch at the end of an edge do so within a tolerance: their points there lie the distance g apart.
/// Beside the end they open by the angle θ, and a cross section that takes both as they are lies g / θ from where it
/// would lie if they touched, without a bound where θ closes to 0. With the one support displaced by D from its point R
/// there to the point of the other one, both touch, and the cross sections close there. The displacement fades with the
/// distance from R, D · (1 − |P − R|² / ρ²)⁴ at the point P, and is gone from ρ on, three times continuously
/// differentiable like the derivatives the system takes: at the other end of the blend the supports are as they are,
/// and so is the ball that a neighbour shares there.
///
/// The displaced support is a surface of its own, with its tangents and normals: a ball that touches it does so along
/// its normal, and the contact point lies in the plane of the cross section.
///
/// Invariant: ρ > 0. Established by [`Closing::at_ends`].
///
/// # Cost
/// 8 numbers, `Copy`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Closing {
    /// The support displaced (0 left, 1 right).
    side: usize,
    /// The point of that support at the end.
    at: Vec3,
    /// The displacement there.
    gap: Vec3,
    /// The distance from which on nothing is displaced.
    reach: f64,
}

/// The number of values of a function of one parameter with its derivatives up to [`MAX_DERIVATIVE_ORDER`]. Follows from
/// it.
const JET_LENGTH: usize = MAX_DERIVATIVE_ORDER + 1;

/// A function of (u, v) with its derivatives: a jet by u of jets by v.
type SurfaceJet = Jet<Jet<f64, JET_LENGTH>, JET_LENGTH>;

impl Closing {
    /// The closings at the tangent ends of `definition`, by the end; none where the blend does not run out so, and at
    /// the second end where both ends are one point.
    ///
    /// The right support is displaced, or the left one where the right one is a curve, which has no normal of its own to
    /// displace it along; neither where both are curves.
    ///
    /// The reach is the distance from the end of the edge to its middle, and no more than that between both ends if the
    /// supports touch at both, so that the closing of one end displaces nothing at the other.
    ///
    /// # Cost
    /// Without a tangent end O(1); otherwise per end two points of the edge and one of each support.
    pub(super) fn at_ends(definition: &BlendDefinition) -> [Option<Closing>; 2] {
        let BlendStart::RunOuts(run_outs) = definition.start() else {
            return [None; 2];
        };
        let touches = run_outs.touches();
        let surface = |side: &usize| matches!(definition.support_at(*side), BlendSupport::Surface(..));
        let Some(side) = [1, 0].into_iter().find(surface) else {
            return [None; 2];
        };
        if touches.iter().all(Option::is_none) {
            return [None; 2];
        }
        let (t0, t1) = (definition.t0(), definition.t1());
        let middle = definition.edge().eval((t0 + t1) / 2.0);
        let mut closings: [Option<Closing>; 2] = std::array::from_fn(|k| {
            let places = touches[k]?;
            let at = definition.support_position(side, places[side]);
            let end = definition.edge().eval(if k == 0 { t0 } else { t1 });
            Some(Closing {
                side,
                at,
                gap: definition.support_position(1 - side, places[1 - side]) - at,
                reach: end.dist(middle),
            })
        });
        if let [Some(first), Some(last)] = &mut closings {
            let apart = first.at.dist(last.at);
            match classify(apart, LINEAR_RESOLUTION) {
                Comparison::Greater => {
                    for closing in [first, last] {
                        closing.reach = smaller_exact(closing.reach, apart, "two reaches; a tie changes nothing");
                    }
                }
                Comparison::Within | Comparison::Less => closings[1] = None,
            }
        }
        closings
            .map(|closing| closing.filter(|closing| classify(closing.reach, LINEAR_RESOLUTION) == Comparison::Greater))
    }

    /// The derivatives `d` of the support at a place, displaced.
    ///
    /// # Cost
    /// Beyond the reach O(1), otherwise five products of functions of (u, v) with their derivatives.
    fn displaced(&self, d: SurfaceDerivatives) -> SurfaceDerivatives {
        let way = d.at(0, 0) - self.at;
        let scale = 1.0 / (self.reach * self.reach);
        if compare_exact(
            way.dot(way) * scale,
            1.0,
            "a factor that fades to 0 with three derivatives: a tie changes nothing",
        ) != Ordering::Less
        {
            return d;
        }
        // The derivatives above the order of `d` are 0 and enter none up to it.
        let order = d.order();
        let coordinate = |of: fn(Vec3) -> f64| -> SurfaceJet {
            Jet::new(std::array::from_fn(|i| {
                Jet::new(std::array::from_fn(|j| match i + j {
                    0 => of(way),
                    total if total <= order => of(d.at(i, j)),
                    _ => 0.0,
                }))
            }))
        };
        let way = Jet3::new([coordinate(|p| p.x), coordinate(|p| p.y), coordinate(|p| p.z)]);
        let nearness = SurfaceJet::constant(Jet::constant(1.0)).minus(way.dot(way).scaled(scale));
        let square = nearness.times(nearness);
        let weight = square.times(square);
        SurfaceDerivatives::from_fn(order, |i, j| d.at(i, j) + self.gap * weight.derivative(i).derivative(j))
    }
}

impl Build<'_> {
    /// The support `side` at its parameters, displaced where it closes the gap at a tangent end ([`Closing`]).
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
            BlendSupport::Surface(s, _) => {
                let d = self.closed(side, s.derivatives(u, v, 2));
                SupportPoint::at(s, (u, v), &d, &orientation.signs[side])
            }
            BlendSupport::Curve(c) => Some(SupportPoint::on_curve(c, u, v).0),
        }
    }

    /// The support `side` at its parameters, with its second derivatives.
    pub(super) fn support_bent(&self, side: usize, u: f64, v: f64) -> Option<(SupportPoint, SupportBend)> {
        match self.definition.support_at(side) {
            BlendSupport::Surface(s, _) => {
                let d = self.closed(side, s.derivatives(u, v, MAX_DERIVATIVE_ORDER));
                SupportPoint::bent(s, (u, v), &d)
            }
            BlendSupport::Curve(c) => Some(SupportPoint::on_curve(c, u, v)),
        }
    }

    /// The derivatives `d` of the support `side` at a place, displaced by the closings of its ends.
    fn closed(&self, side: usize, d: SurfaceDerivatives) -> SurfaceDerivatives {
        self.closings_of(side).fold(d, |d, closing| closing.displaced(d))
    }

    /// The closings that displace the support `side`.
    fn closings_of(&self, side: usize) -> impl Iterator<Item = &Closing> {
        self.closings
            .iter()
            .flatten()
            .filter(move |closing| closing.side == side)
    }

    /// The contact point of the solution `s` on the support `side` itself: without the displacement of a [`Closing`],
    /// and where the cross section is modelled the point of the support beside that of the circle ([`Self::modelled`]).
    ///
    /// # Cost
    /// O(1); with a closing for this side or for a modelled cross section an evaluation of the support.
    pub(super) fn contact_on_support(&self, s: &SectionSolution, side: usize) -> Vec3 {
        if self.closings_of(side).next().is_none() && self.beside_run_out(s.u).is_none() {
            return s.contacts[side];
        }
        self.definition
            .support_position(side, Vec2::new(s.x[2 * side], s.x[2 * side + 1]))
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
