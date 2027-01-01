//! The band of two surfaces along a crest: where a surface P and another surface come within the tolerance τ of each
//! other without crossing cleanly (a touch along a curve, a touch in a point, a shallow cut, the crossing of two
//! branches), decided along the curve on which their distance is extremal across.
//!
//! **The gap and its crest.** g = σ · d ∘ S_P over the parameter plane of P, with d the distance from the other surface:
//! its signed distance where it has one in closed form, else the distance along its normal at the foot of the point
//! ([`Other`]); and σ = ±1 the side from which P comes near, so that g is convex across the touch. Across is one of the parameters of P, t, along the other, s. The crest
//! is the curve t = c(s) with ∂ₜ g = 0: where g is convex along t over a ribbon of the half width W about it, every
//! line across holds exactly one point of the crest, and the least value of g on that line is m(s) = g(s, c(s)). All
//! that the tolerance asks about the surfaces in the ribbon follows from m, a function of one variable:
//!
//! - m > τ: the surfaces are farther apart than the tolerance on the whole line across.
//! - |m| ≤ τ: they touch there, within the tolerance, in one interval of the line about the crest.
//! - m < −τ: P cuts through the other surface twice on the line, once on each side of the crest.
//!
//! So the band of the surfaces in the ribbon is the band of m in one dimension ([`pm_numerics::Band`]): a stretch of
//! it a touch along the crest, a part about a minimum of m an isolated touch, a part about a maximum a crossing of two
//! branches, and where m leaves the band downward two transversal branches begin, one on each side.
//!
//! **Following the crest.** From a start near it, Newton across (∂ₜ g = 0 along t, regular where g is convex across)
//! finds a point of the crest; the crest is followed both ways along s in steps, each step predicted by its slope
//! c′ = −∂ₛₜ g / ∂ₜₜ g and corrected by Newton across, the step halved until the cubic through the points and slopes of
//! both ends lies within a fraction of the zone of the touch, √(2τ / ∂ₜₜ g), of the crest at its middle. It ends
//! where the range of P ends along it, where g is no longer convex across, or where m lies clearly beyond the band on
//! a side ([`CREST_FAR`] tolerances) and moves farther from it: there the surfaces part or cut cleanly, and the search
//! of the intersection decides.
//!
//! **At a rim of the range.** The crest is that of the range of P the search asks over: the curve of the least gap on
//! every line across within that range. Where ∂ₜ g = 0 lies beyond a rim of the range, the least gap within it is on
//! the rim, and the crest runs along the rim ([`Held`]) for as long as the gap falls by little beyond it
//! ([`HELD_ZONES`]). m is then the gap on the rim; everything the band says of m holds for the range, and a touch
//! along such a stretch is a touch along the rim ([`Crest::curve_over`]).
//!
//! **Certificates.** A part [a, b] of the crest is decided over a ribbon about the chord of the crest
//! ([`pm_geometry::Ribbon`]), in whose coordinates s runs along and t across, both over [−1, 1]. The distance of the
//! other surface is evaluated on jets along s of jets across t ([`Implicit::signed_distance_of`]) from the derivatives
//! of P that the ribbon gives: at its centre, where they are those of the exact surface, for the Taylor polynomial of
//! g and of ∂ₜ g along the middle line, and over the middle line and over the whole ribbon as ranges, for the
//! remainder of that polynomial and for how the derivatives change across ([`Certificate`]). With Λ > 0 a lower bound
//! of ∂ₜₜ g over the ribbon, g(s, t) ≥ g(s, 0) + ∂ₜ g(s, 0) · t + Λ t² / 2, so on every line across the least gap m is
//! at least g(s, 0) − (∂ₜ g(s, 0))² / 2Λ, at a place within |∂ₜ g| / Λ of the middle line, and at most g(s, 0). That
//! proves m above the band, below it or within it over the part; the derivative of m along the crest, ∂ₛ g there,
//! proves it monotone, and ∂ₛₛ g − (∂ₛₜ g)² / ∂ₜₜ g there its curvature, for a touch in a point. Nothing here compares a
//! size with a bound that names nothing: a part that nothing decides is halved, and one below the least width is
//! undecided.
//!
//! **Without a signed distance: matched ribbons.** The distance of a surface B that has none in closed form is no
//! formula jets can be put into, and its foot per point is a search. To the ribbon on P belongs a ribbon on B
//! ([`Matched`]): about the foot of its centre, with the images of its vectors under the derivative of the foot map
//! there ([`pm_geometry::SurfaceDerivatives::foot_rate`]), so that in the common coordinates S̃_B(s, t) is the foot of
//! S̃_P(s, t) to the first order. The certificate is that of g̃ = D · N / |N|, the part of the difference D = S̃_P − S̃_B of
//! matched points along the normal N = ∂ₛ S̃_B × ∂ₜ S̃_B of B at the matched point: jets of the two expansions, no foot
//! and no implicit function. D is expanded as one ribbon ([`pm_geometry::Ribbon::minus`]), whose coefficients are the
//! small differences of those of the surfaces; the boxes of the two surfaces over a ribbon, subtracted, are as wide
//! as the ribbon is long. The gap lies within 4K |T|² of g̃, with T the part of D in the tangent plane and K a bound of
//! the curvature of B over its ribbon ([`Enclosure`], [`Missed`]): of the fourth order in the size of the ribbon, as
//! the remainder is. The normal takes a derivative of B, so the certificate is of one order less than with a signed
//! distance, and its parts about half as long. The feet on B that following the crest needs are sought by Newton,
//! each from the foot of the point before ([`Gap::distance`]).
//!
//! **Beside the ribbon.** The ribbon is as wide as the certificates of the band need it: [`RIBBON_ZONES`] zones of the
//! touch. Beside it, strips that double the distance from the crest are proven to hold nothing but what the band says
//! ([`Crest::spread`]): over each the gap is above the band, or rises away from the crest. So the part the crest
//! explains grows to the size of the surfaces where they part steadily beside the touch.
//!
//! **What the search takes.** The part of the ribbon that every certificate covers, and the strips beside it, hold
//! nothing but what the band says ([`Crest::explains`]): the subdivision drops its pieces there; where the gap is
//! measured at feet on the other surface, the pieces of that surface under the ribbon, about the feet of the crest
//! ([`Crest::covers`]), since another part of it may come near the ribbon too. A stretch of the band is a touch along
//! the crest, as a curve on P ([`Crest::curve_over`]); a stretch between two parts over which the least gap lies below the
//! band has the two crossings beside the crest ([`Crest::below`], [`Crest::crossings`]).
//!
//! **Without a decided band.** Where a part of the band is undecided the crest proves nothing. In a point in which the
//! surfaces are known to touch, the values of m still show whether a branch turns round there, as measured: where they
//! leave the band downward on one side of it and upward on the other ([`Crest::turn_about`]). The two arms of that
//! branch pass the lower border beside the crest ([`Crest::arms`]).

use std::cell::Cell;
use std::cmp::Ordering;

use std::sync::Arc;

use pm_geometry::{
    Implicit, LEVEL_PATCH_POINTS, NurbsCurve2, PCurve, ParameterAxis, Pieces, Ribbon, SingularityKind, SplineEnds,
    Surface, SurfaceEval,
};
use pm_numerics::{
    Band, BandBounds, BandError, BandPart, Box2, Comparison, DISPLACEMENT_FACTOR, Jet, Jet3, MIN_FEATURE_FACTOR, Mat3,
    Range, Roots, Vec2, Vec3, Verdict, clamp_exact, classify, compare_exact, cross_of_ranges, is_regular_within,
    is_same_curvature_within, is_same_normal_within, larger_exact, largest_exact, parameter_resolution_at, proven_sign,
    same_parameter, second_order_reach, sign_of_bound, smaller_exact, smallest_exact, sqrt,
};

use crate::{PROJECTION_TARGET, surface_distance};

/// How far beyond the band, in tolerances, the least gap m must lie on a point of the crest for the crest to end
/// there: 16. Beyond the band the surfaces part or cut cleanly, and the further the crest is followed the more of
/// that the ribbon explains for the search beside it; at 16 tolerances the gap at the rim of a ribbon is several
/// times its value on the crest, so the boxes of the pieces of the search beside the ribbon part there. Depends on
/// nothing else.
const CREST_FAR: f64 = 16.0;

/// The half width of the ribbon about a crest in zones of the touch, √(2τ / λ): 16. The part of it the crest explains
/// to the search, half of it ([`CREST_INSIDE`]), ends where the gap is λ (W / 2)² / 2 = 64 τ above its value on the
/// crest, clearly beyond the band, so the band lies inside it and the search beside it parts its pieces from the
/// other surface early. Depends on nothing else.
const RIBBON_ZONES: f64 = 16.0;

/// How many times the part a crest explains is widened on each side by a strip beside it ([`Crest::spread`]): five
/// times by [`SPREAD_FACTOR`], up to a thousand times the part of the ribbon, from the zone of a touch (hundredths of
/// a millimetre) to the size of the surfaces. A choice of the search.
const SPREAD_STRIPS: usize = 5;

/// The factor by which a strip beside a crest widens the part the crest explains: four, the strip reaching from the
/// rim of that part to four times its distance from the crest. Where the gap is a parabola across, the bound of its
/// least value over a strip ([`Proof::least`]) is exact whatever the factor, and each strip costs a certificate: with
/// two, twice as many for the same reach. A choice of the search.
const SPREAD_FACTOR: f64 = 4.0;

/// What the function of a certificate may miss of the gap over a part of a strip beside a ribbon that is proven by
/// the rise of that function alone ([`Crest::above`]), as a share of the tolerance: a sixteenth. Where the band says
/// the surfaces are apart and the gap is still that close to the band half a ribbon from the crest, it may lie below
/// the tolerance in the strip by this share. Nothing is missed of a signed distance. A choice.
const STRIP_MISSED: f64 = 1.0 / 16.0;

/// How many times a part of a strip beside a ribbon that lies within one step of the crest is halved along it where
/// its certificate does not decide: twice, to a quarter of the step. A strip is tried over the whole crest first and
/// cut at the nodes of the crest where that does not decide; the enclosure of the gap over a strip tightens with the
/// fourth power of its length, and a strip that a quarter of a step does not decide lies where the gap is not above
/// the band, or where a surface ends. A choice of the search.
const SPREAD_HALVINGS: usize = 2;

/// How slender the part a crest explains is at most for a strip beside it to be asked for: sixteen times as long as
/// it reaches across, in space. The pieces the search has to part beside it number about that ratio; beside a part
/// wider than a sixteenth of the length of the crest they cost less than the certificate of the strip. A choice of the
/// search.
const SPREAD_SLENDER: f64 = 16.0;

/// How many certificates the strips of one side of a crest may take beside two per strip, per step of the crest: two,
/// so that one strip can be cut at every node of the crest (its steps, and the parts they were cut from). A crest
/// whose strips take more is long against what one certificate holds, and each further strip would cost as much
/// again for a quarter of the pieces it spares the search. A choice of the search.
const SPREAD_CERTIFICATES: usize = 2;

/// The largest distance of the cubic through two points of a crest from the crest at their middle, as a fraction of
/// the zone of the touch: an eighth. The middle line of a ribbon follows the cubic, and the bound of the least gap
/// loses (∂ₜ q)² / 2Λ = λ e² / 2 for a distance e of the crest from it: at an eighth of the zone, τ / 64. Depends on
/// nothing else.
const CREST_ACCURACY: f64 = 1.0 / 8.0;

/// Below this fraction of [`CREST_ACCURACY`] the next step of a crest is doubled: a sixteenth, the factor by which the
/// distance of a cubic from a smooth curve falls when the step is halved, so that a doubled step still holds the
/// accuracy.
const CREST_GROW: f64 = 1.0 / 16.0;

/// The first step of a crest as a fraction of the range of P along it: an eighth; the step control settles from there
/// in a few halvings or doublings. A choice of the search.
const CREST_FIRST_STEP: f64 = 1.0 / 8.0;

/// The most steps one crest is followed, both ways together: 4,096, the order of the parts of a band. A crest that
/// needs more takes steps far below what its curvature asks; the following ends there, and the search decides the
/// rest.
const CREST_MAX_STEPS: usize = 4096;

/// The most steps of Newton across that find a point of a crest: 12. From a start within the ribbon, where the gap is
/// convex across, the steps converge quadratically; a start that needs more is none.
const CREST_NEWTON_STEPS: usize = 12;

/// How far from the middle line of its ribbon, as a fraction of the half width, a crest may lie for a part to be
/// decided: a half. Within it the ribbon holds the crest with room on both sides for the rims to lie beyond the band.
const CREST_INSIDE: f64 = 0.5;

/// By how much the zone of the touch, in the parameter across, may grow or shrink along one crest against that at
/// its start: a factor of two, so that the widest zone of a crest is at most four times its narrowest. What a crest
/// explains across is told in zones of the touch where it is asked ([`Crest::reach_within`]), from one factor for the
/// whole crest; that holds a crest together only while its zones are of one order. Towards a pole of P the parameter
/// across stops resolving the surface and the zone grows without bound: there the crest ends, and the stretch beyond
/// is left to a crest of its own, sought from there. A choice.
const CREST_ZONE_RATIO: f64 = 2.0;

/// How far beyond the crest, in zones of the touch, the ribbon of a part reaches where the ribbon of
/// [`RIBBON_ZONES`] about the crest does not lie in the domain of P ([`Crest::clipped`]): 4, cut where the domain
/// ends and where the range across does. Such a ribbon does not lie about the crest, which may run along its edge, and what its certificate says of
/// the gap at the crest it says from its middle line, half its width away: by the second derivative across times
/// the square of that distance, 8 tolerances at four zones, of which the enclosure must hold a few hundredths. At
/// 16 zones that term is 128 tolerances, and no part is decided. At its rim the gap lies 16 tolerances above its
/// value on the crest, beyond the band. A choice.
const CLIPPED_ZONES: f64 = 4.0;

/// How far beyond a rim of the range across the gap may still fall for the crest to run along that rim
/// ([`Held`]), in zones of the touch: 4, half of what a ribbon surely holds of a crest ([`RIBBON_ZONES`] times
/// [`CREST_INSIDE`]), so that the bounds of a certificate, looser than the values at a point, still hold the place of
/// the least gap beyond the rim. The gap on the rim then lies at most its square, 16 tolerances, above that least
/// gap. Farther out the rim crosses the other surface as cleanly as any curve does, and no crest explains it.
const HELD_ZONES: f64 = RIBBON_ZONES * CREST_INSIDE / 2.0;

/// The least width of a part of the band of a crest, in parameter resolutions at the larger magnitude of the ends of
/// its range: two, as for the band of a curve, so that the halves of the narrowest part still halved are distinct
/// parameters.
const WIDTH_RESOLUTIONS: f64 = 2.0;

/// How far the gap may fall beyond a rim of the range across, to its least value there, for the crest to run along
/// that rim at the tolerance `tol`: the gap of a touch [`HELD_ZONES`] zones from its crest, their square in
/// tolerances.
fn held_dip(tol: f64) -> f64 {
    HELD_ZONES * HELD_ZONES * tol
}

/// The surface from which a gap is measured: by its signed distance in closed form, or any surface by the distance
/// along its normal at the foot of the point.
#[derive(Clone, Copy)]
pub(crate) enum Other<'s> {
    /// A surface with a signed distance of space ([`Surface::implicit`]).
    Distance(Implicit<'s>),
    /// A surface without one, over the range within which the feet of points are sought: d(p) = (p − q) · n with q
    /// the foot of p on the surface and n its normal S_u × S_v there, made a unit vector.
    Foot(&'s Surface, Box2),
}

/// The gap g = σ · d ∘ S_P of a surface P from another surface with the distance d, see the module.
///
/// Invariant: `side` is 1 or −1.
#[derive(Clone, Copy)]
pub(crate) struct Gap<'s> {
    surface: &'s Surface,
    other: Other<'s>,
    /// σ: 1 where P comes near from the side of positive d, −1 from the other.
    side: f64,
    /// A foot on the other surface near which the feet of the points asked first are sought, where the gap is
    /// measured at one ([`Other::Foot`]) and one is known.
    near: Option<Vec2>,
}

/// g at a point of the parameter plane of P with its derivatives up to the second order.
#[derive(Clone, Copy, Debug)]
struct GapJet {
    value: f64,
    /// (∂u g, ∂v g).
    first: Vec2,
    /// (∂uu g, ∂uv g, ∂vv g).
    second: [f64; 3],
    /// The foot of the point on the other surface, where the gap is measured at one ([`Other::Foot`]).
    foot: Option<Vec2>,
}

/// Where a point of a crest lies against the range across within which the crest is followed.
///
/// The crest of a range is the curve of the least gap on every line across *within the range*. Where the gap is
/// convex across, that least gap lies where ∂ₜ g = 0, or, where that place lies beyond a rim of the range, on the rim:
/// the crest then runs along the rim, and the gap rises from it into the range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Held {
    /// Inside the range, or on a rim of it: ∂ₜ g = 0 there.
    Free,
    /// On the lower rim of the range, the gap falling beyond it.
    Lower,
    /// On the upper rim of the range, the gap falling beyond it.
    Upper,
}

/// A point of a crest: the place across, the least gap there and its derivatives along the crest.
#[derive(Clone, Copy, Debug)]
struct Valley {
    /// The parameter across of the least gap within the range: where ∂ₜ g = 0, or the rim the point is held at.
    t: f64,
    /// m, the gap there.
    gap: f64,
    /// m′ = ∂ₛ g there, on a rim too: the least gap changes along the crest as the gap does at a fixed place across,
    /// since either ∂ₜ g or the slope of the crest vanishes.
    slope: f64,
    /// m″ there: ∂ₛₛ g − (∂ₛₜ g)² / ∂ₜₜ g, the Schur complement of the second derivatives, where the point is free; ∂ₛₛ g
    /// where it is held at a rim.
    bend: f64,
    /// ∂ₜₜ g there, positive.
    across: f64,
    /// c′, the slope of the crest in the parameter plane: −∂ₛₜ g / ∂ₜₜ g where the point is free, zero on a rim.
    turn: f64,
    /// The foot of the point on the other surface, where the gap is measured at one ([`Other::Foot`]).
    foot: Option<Vec2>,
    /// Whether the point is held at a rim of the range.
    held: Held,
}

/// Along how many rays from a point the gap is followed to tell whether the surfaces agree there to the second order
/// ([`Gap::stays_within`]): 8, both parameter lines and both diagonals, both ways. A difference of curvatures has two
/// principal directions, of which a diagonal is at most 22.5° off; along it the gap rises by at least cos² of that, 85
/// % of what it rises along the direction itself. A choice.
const REGION_RAYS: usize = 8;

/// At how many places along a ray from a point the gap is measured ([`Gap::stays_within`]): 8, at equal steps up to
/// the reach. A gap that leaves the band by its curvature does so at the far end; one that leaves it by a crossing
/// does within the first step of any ray across it, far from parallel to the crossing. A choice.
const REGION_STEPS: usize = 8;

/// What one certificate over a rectangle says of the gap against the band of the tolerance ([`Gap::banded`]).
#[derive(Clone, Copy, Debug)]
pub(crate) enum Banded {
    /// |g| ≤ τ over the whole rectangle.
    Within,
    /// g beyond the band over the whole rectangle, above or below.
    Beyond,
    /// Neither is proven: the gap may leave the band over the rectangle, by its enclosure.
    Open(Range),
    /// No certificate over the rectangle.
    Unknown,
}

/// Whether the surfaces lie on each other at a point, by the definition of a region ([`Gap::lies_at`]).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Lies {
    /// The gap lies within the tolerance.
    pub(crate) in_band: bool,
    /// The surfaces are regular there and their normals and curvatures are the same.
    pub(crate) equal: bool,
    /// (∂u g, ∂v g).
    pub(crate) slope: Vec2,
    /// The largest curvature of the gap, the difference of the curvatures of the surfaces.
    pub(crate) bend: f64,
    /// The step in (u, v) to the place at which the gap has no slope across the direction of its largest curvature,
    /// by its second order: one Newton step along that direction. The line of a touch from a place in its zone, and
    /// a step towards the rim of a region from a place beside it. Empty where the gap has no curvature.
    pub(crate) critical: Option<Vec2>,
}

impl<'s> Gap<'s> {
    /// The gap of `surface` from `other`, on the side `side` (1 or −1).
    pub(crate) fn new(surface: &'s Surface, other: Other<'s>, side: f64) -> Gap<'s> {
        Gap {
            surface,
            other,
            side,
            near: None,
        }
    }

    /// The distance d of the point `p` from the other surface, its gradient, a unit vector, and its second derivative
    /// D²d there; empty where the distance has none: on the axis or the middle circle of a surface with a signed
    /// distance, and for a surface without one where `p` has no foot in its range or the surface is not regular at
    /// the foot.
    ///
    /// For a surface without a signed distance: with the foot q and its unit normal n, d = (p − q) · n and ∇d = n; D²d
    /// has the principal directions e₁, e₂ of the surface at q as eigenvectors with the eigenvalues −kᵢ / (1 − d · kᵢ)
    /// (kᵢ the principal curvatures for n: those of the surface offset by d through p), and n with 0. The foot is
    /// sought by Newton from `start`, the foot of a point beside `p` ([`Surface::foot`]), or from the nearest point of
    /// the range where none is given, and comes back with the distance.
    ///
    /// The foot is refined to the rounding of the arithmetic ([`Surface::refined_foot`]): the gradient is the normal
    /// at the foot, and a crest is the root of a derivative of the gap across. With a foot that stays where it was
    /// found while `p` moves by less than the accuracy of a projection, that derivative changes in steps, and Newton
    /// across never settles below them (a face of a blend against one of a NURBS, moved rigidly, aborted so).
    ///
    /// # Cost
    /// A signed distance and its second derivative in closed form; or a foot, its refinement (two evaluations of the
    /// second derivatives of the other surface), and its principal curvatures there; without a start a projection
    /// onto the other surface before.
    fn distance(&self, p: Vec3, start: Option<Vec2>) -> Option<(f64, Vec3, Mat3, Option<Vec2>)> {
        match self.other {
            Other::Distance(level) => {
                let (distance, gradient) = level.signed_distance(p);
                Some((distance, gradient, level.second_derivative(p)?, None))
            }
            Other::Foot(surface, range) => {
                let found = Self::foot_on(surface, range, p, start)?;
                let (q, at) = surface.refined_foot(p, found, range);
                let normal = at.normal()?;
                let distance = (p - at.at(0, 0)).dot(normal);
                let principal = at.fundamental_forms()?.principal();
                let (su, sv) = (at.at(1, 0), at.at(0, 1));
                let mut rows = [Vec3::ZERO; 3];
                for (k, d) in [(principal.k1, principal.d1), (principal.k2, principal.d2)] {
                    // Beyond the centre of curvature the foot is no nearest point, and the distance not smooth.
                    let room = 1.0 - distance * k;
                    if sign_of_bound(room) != Ordering::Greater {
                        return None;
                    }
                    let e = su * d.x + sv * d.y;
                    let value = -k / room;
                    for (row, x) in rows.iter_mut().zip([e.x, e.y, e.z]) {
                        *row = *row + e * (value * x);
                    }
                }
                Some((distance, normal, Mat3::from_rows(rows[0], rows[1], rows[2]), Some(q)))
            }
        }
    }

    /// The foot of `p` on `surface` within `range`, by Newton from `start` or, without one, from the nearest point of
    /// the range; empty where the foot lies beyond the range or Newton does not find it.
    fn foot_on(surface: &Surface, range: Box2, p: Vec3, start: Option<Vec2>) -> Option<Vec2> {
        let start = start.unwrap_or_else(|| surface_distance::project(surface, p, range).0);
        surface.foot(p, start, range, PROJECTION_TARGET).ok()
    }

    /// The gap that is convex across at `uv`, with the parameter across: of both sides and both parameters the one
    /// along which σ · ∂ₓₓ g is largest in the measure of space (over |S_x|², a curvature in 1/mm), where it is
    /// positive; empty where the second derivatives of the distance do not exist there or none is positive. `foot` is
    /// a point of the other surface near the foot of the point at `uv`, where the gap is measured at one and such a
    /// point is known; without it the nearest point of the range is sought.
    ///
    /// # Cost
    /// One evaluation of the second derivatives of P and of the distance ([`Gap::distance`]).
    pub(crate) fn across(
        surface: &'s Surface,
        other: Other<'s>,
        uv: Vec2,
        foot: Option<Vec2>,
    ) -> Option<(Gap<'s>, ParameterAxis)> {
        let gap = Gap::new(surface, other, 1.0);
        let jet = gap.jet(uv, foot)?;
        let d = surface.derivatives(uv.x, uv.y, 1);
        let curvature = |axis: ParameterAxis| {
            let (second, speed) = match axis {
                ParameterAxis::U => (jet.second[0], d.at(1, 0).dot(d.at(1, 0))),
                ParameterAxis::V => (jet.second[2], d.at(0, 1).dot(d.at(0, 1))),
            };
            second / speed
        };
        let (u, v) = (curvature(ParameterAxis::U), curvature(ParameterAxis::V));
        let axis = match compare_exact(
            u.abs(),
            v.abs(),
            "curvatures of the gap along both parameters, the larger of which is across; on a tie u",
        ) {
            Ordering::Less => ParameterAxis::V,
            Ordering::Equal | Ordering::Greater => ParameterAxis::U,
        };
        let side = match sign_of_bound(curvature(axis)) {
            Ordering::Greater => 1.0,
            Ordering::Less => -1.0,
            Ordering::Equal => return None,
        };
        Some((
            Gap {
                side,
                near: jet.foot,
                ..gap
            },
            axis,
        ))
    }

    /// g at `uv` with its derivatives up to the second order; empty where the distance has no second derivative there
    /// (on the axis of the other surface, on its middle circle, without a foot in its range). `foot` is the foot on
    /// the other surface of a point beside, where the gap is measured at one.
    ///
    /// # Cost
    /// One evaluation of P to the second order, a distance and its second derivative ([`Gap::distance`]).
    fn jet(&self, uv: Vec2, foot: Option<Vec2>) -> Option<GapJet> {
        let d = self.surface.derivatives(uv.x, uv.y, 2);
        let (distance, gradient, hessian, foot) = self.distance(d.at(0, 0), foot)?;
        let (su, sv) = (d.at(1, 0), d.at(0, 1));
        let second = |a: Vec3, b: Vec3, ab: Vec3| self.side * (a.dot(hessian * b) + gradient.dot(ab));
        Some(GapJet {
            value: self.side * distance,
            first: Vec2::new(gradient.dot(su), gradient.dot(sv)) * self.side,
            second: [
                second(su, su, d.at(2, 0)),
                second(su, sv, d.at(1, 1)),
                second(sv, sv, d.at(0, 2)),
            ],
            foot,
        })
    }

    /// The point of the crest on the line across at `s` within `limits` of the parameter across, from the start `t`:
    /// the place of the least gap on that line within the limits ([`Held`]). Newton on ∂ₜ g = 0 along t, each step
    /// held to the limits; at a limit beyond which the gap still falls, the point is that of the limit. Empty where g
    /// is not convex across on the way, where the steps do not settle within [`CREST_NEWTON_STEPS`], and at a limit
    /// beyond which the gap falls by more than `dip` to its least value there, to the second order (∂ₜ g)² / 2 ∂ₜₜ g:
    /// the surfaces then cross at the rim, and the line has no point of a crest. `foot` is the foot on the other
    /// surface of a point of the crest beside, where the gap is measured at one.
    ///
    /// # Preconditions
    /// `limits.0` ≤ `limits.1`; `dip` ≥ 0.
    ///
    /// # Cost
    /// One jet of the gap per step.
    fn valley(
        &self,
        across: ParameterAxis,
        s: f64,
        t: f64,
        limits: (f64, f64),
        dip: f64,
        mut foot: Option<Vec2>,
    ) -> Option<Valley> {
        let along = across.other();
        // Nothing is evaluated beyond the limits: the surface may end there.
        let within = |t: f64| {
            clamp_exact(
                t,
                limits.0,
                limits.1,
                "a place across held to the limits of its range, which are the bounds",
            )
        };
        let mut t = within(t);
        for _ in 0..CREST_NEWTON_STEPS {
            let uv = Vec2::ZERO
                .with_component(across.index(), t)
                .with_component(along.index(), s);
            let jet = self.jet(uv, foot)?;
            foot = jet.foot;
            let (g_t, g_s) = (jet.first.component(across.index()), jet.first.component(along.index()));
            let (g_tt, g_ss) = match across {
                ParameterAxis::U => (jet.second[0], jet.second[2]),
                ParameterAxis::V => (jet.second[2], jet.second[0]),
            };
            let g_st = jet.second[1];
            if sign_of_bound(g_tt) != Ordering::Greater {
                return None;
            }
            let step = -g_t / g_tt;
            // Settled where the step no longer moves the parameter: the crest is where ∂ₜ g vanishes, to the resolution
            // of the parameter.
            let settled = compare_exact(
                step.abs(),
                parameter_resolution_at(t.abs()),
                "a step of Newton against the resolution of its parameter, where it is settled",
            ) != Ordering::Greater;
            if settled {
                return Some(Valley {
                    t,
                    gap: jet.value,
                    slope: g_s,
                    bend: g_ss - g_st * g_st / g_tt,
                    across: g_tt,
                    turn: -g_st / g_tt,
                    foot,
                    held: Held::Free,
                });
            }
            // On a limit with the step pointing beyond it: the gap falls beyond the rim, and its least value within
            // the range is here.
            let on = |limit: f64| {
                compare_exact(t, limit, "a place across against a limit it was held to") == Ordering::Equal
            };
            let held = if on(limits.0) && sign_of_bound(step) == Ordering::Less {
                Held::Lower
            } else if on(limits.1) && sign_of_bound(step) == Ordering::Greater {
                Held::Upper
            } else {
                Held::Free
            };
            if held != Held::Free {
                let falls = g_t * g_t / (2.0 * g_tt);
                if compare_exact(
                    falls,
                    dip,
                    "how far the gap falls beyond a rim against the most for a crest along that rim, a choice of the \
                     search",
                ) == Ordering::Greater
                {
                    return None;
                }
                return Some(Valley {
                    t,
                    gap: jet.value,
                    slope: g_s,
                    bend: g_ss,
                    across: g_tt,
                    turn: 0.0,
                    foot,
                    held,
                });
            }
            t = within(t + step);
        }
        None
    }

    /// What is proven of the gap over the rectangle `piece` of the parameter plane of P against the band of the
    /// tolerance `tol`: within it over the whole rectangle, beyond it over the whole rectangle (above or below), or
    /// neither, then with an enclosure of the gap. With a signed distance only: where the gap is measured at feet,
    /// nothing is proven here.
    ///
    /// For a NURBS surface P first by the levels of the other surface over its spans
    /// ([`Gap::banded_by_levels`]), which hold however large the rectangle is; where they decide nothing, and for
    /// every other surface, by one certificate of the derivatives of the gap ([`Gap::banded_by_derivatives`]). The
    /// levels are the special case: where both decide, they say the same.
    ///
    /// # Cost
    /// That of the two, the second only where the first decides nothing.
    pub(crate) fn banded(&self, piece: Box2, tol: f64) -> Banded {
        if matches!(self.other, Other::Foot(..)) {
            return Banded::Unknown;
        }
        if let Some(decided) = self.banded_by_levels(piece, tol) {
            return decided;
        }
        self.banded_by_derivatives(piece, tol)
    }

    /// [`Gap::banded`] where P is a NURBS surface and the gap a signed distance, by the levels of the other surface
    /// over the spans of P in `piece` ([`Implicit::level_over`]): within the band where over every span each
    /// coefficient of the level offset by `tol` is negative and each offset by −`tol` positive; beyond it where over
    /// every span each coefficient of the one is positive, or over every span each of the other negative. Empty where
    /// the spans say neither, P is no NURBS surface, a span has no level (a degree above that of a quintic, a cone
    /// about its apex, a torus about its axis), or the gap is measured at feet.
    ///
    /// A polynomial lies in the hull of its Bernstein coefficients whatever the size of its piece: a patch fitted to
    /// a cylinder of radius 8 lies within the band by the levels of its spans as a whole, where the certificate of
    /// the derivatives ([`Gap::banded_by_derivatives`]), whose remainder grows with the fourth power of the piece,
    /// holds a quarter of a millimetre (12 by 12: 7,055 pieces and 0.76 s, against one piece and its 258 spans).
    ///
    /// # Cost
    /// Per span in the piece, up to the first that decides otherwise than those before it, its patch and two levels
    /// over ranges.
    fn banded_by_levels(&self, piece: Box2, tol: f64) -> Option<Banded> {
        let (Some(nurbs), Other::Distance(level)) = (self.surface.spline_net(), self.other) else {
            return None;
        };
        let (us, vs) = nurbs.spans(piece);
        let mut coefficients = [Range::point(0.0); LEVEL_PATCH_POINTS];
        let mut decided: Option<Banded> = None;
        for u in us.windows(2) {
            for v in vs.windows(2) {
                let span = Box2::new(Vec2::new(u[0], v[0]), Vec2::new(u[1], v[1]));
                let patch = nurbs.exact_patch(span)?;
                // The signs of the level offset by `offset` over the span: all negative, all positive.
                let mut signs = |offset: f64| {
                    let n = level.level_over(&patch, offset, &mut coefficients)?;
                    let all = |keep: fn(&Range) -> bool| coefficients[..n].iter().all(keep);
                    Some((
                        all(|c| sign_of_bound(c.hi()) == Ordering::Less),
                        all(|c| sign_of_bound(c.lo()) == Ordering::Greater),
                    ))
                };
                let (below_upper, above_upper) = signs(tol)?;
                let here = if above_upper {
                    Banded::Beyond
                } else {
                    let (below_lower, above_lower) = signs(-tol)?;
                    if below_lower {
                        Banded::Beyond
                    } else if below_upper && above_lower {
                        Banded::Within
                    } else {
                        return None;
                    }
                };
                // Beyond the band on one side over one span and on the other over another, the surface passes the
                // band between them, and the spans between say so; the verdicts of all agree.
                match (&decided, &here) {
                    (None, _) | (Some(Banded::Within), Banded::Within) | (Some(Banded::Beyond), Banded::Beyond) => {
                        decided = Some(here);
                    }
                    _ => return None,
                }
            }
        }
        decided
    }

    /// Enclosures of the oriented gap over the rectangle and at its centre,
    /// in that order. Both come from the same signed distance certificate.
    /// Its Taylor remainder is needed only for the whole rectangle. Empty
    /// where P has no ribbon or distances are measured at individual feet.
    ///
    /// # Preconditions
    /// The rectangle is bounded and lies in the domain of P.
    ///
    /// # Cost
    /// A ribbon of P over the rectangle and its certificate ([`Gap::enclosure`]).
    pub(crate) fn distance_bounds(&self, piece: Box2) -> Option<(Range, Range)> {
        if matches!(self.other, Other::Foot(..)) {
            return None;
        }
        let half = (piece.max - piece.min) * 0.5;
        let ribbon = Ribbon::of(
            self.surface,
            piece.center(),
            Vec2::new(half.x, 0.0),
            Vec2::new(0.0, half.y),
        )?;
        let enclosure = self.enclosure(&ribbon, None)?;
        let proof = enclosure.certificate.proof();
        let missed = Range::point(enclosure.missed.over_whole());
        let lo = Range::point(proof.least()).minus(missed).lo();
        let hi = Range::point(proof.most()).plus(missed).hi();
        Some((
            Range::new(lo, hi),
            enclosure.certificate.centre.derivative(0).derivative(0),
        ))
    }

    /// The smooth spans over which the gap is bounded.
    pub(crate) fn span_regions(&self, region: Box2) -> impl ExactSizeIterator<Item = Box2> {
        self.surface.span_regions(region)
    }

    /// [`Gap::banded`] by the signed bounds from [`Gap::distance_bounds`].
    /// The fourth-order remainder grows with the size of the rectangle
    /// even where the surfaces coincide.
    fn banded_by_derivatives(&self, piece: Box2, tol: f64) -> Banded {
        let Some((range, _)) = self.distance_bounds(piece) else {
            return Banded::Unknown;
        };
        match Verdict::of(range, tol) {
            Some(Verdict::Within(_)) => Banded::Within,
            Some(Verdict::Above | Verdict::Below) => Banded::Beyond,
            Some(Verdict::Monotone | Verdict::Curved(_) | Verdict::Open) | None => Banded::Open(range),
        }
    }

    /// Whether the surfaces lie on each other at the point `uv` of P, by the definition of a region: the gap lies
    /// within the tolerance there, and the surfaces agree to the second order as far
    /// as one surface moved by the tolerance agrees with itself, in its normals by τ κ and in its curvatures by τ κ²,
    /// each times [`pm_numerics::DISPLACEMENT_FACTOR`], with κ the largest principal curvature of both there. Where
    /// the curvatures differ by more, the surfaces touch, however wide the zone is in which they stay within the
    /// tolerance; where the normals differ, they cross.
    ///
    /// How the two orders are measured depends on κ against the extent `size`:
    ///
    /// - **Curved at the scale of the extent.** The largest difference of curvatures that still counts as the same
    ///   lifts the gap by the tolerance over the distance √(2 τ / (c τ κ²)) = √(2 / c) / κ
    ///   ([`pm_numerics::second_order_reach`]), for c = 2 the radius of curvature; a larger difference, or normals
    ///   that differ, lift it out of the band sooner. Where that distance is less than `size`, the surfaces agree
    ///   where the gap stays within the band along eight rays from the point up to that distance, within `range`
    ///   ([`Gap::stays_within`]). The gap is measured over that distance, not by its derivatives at the point, so that
    ///   the ripple of the second derivatives of a fitted surface does not count.
    /// - **Flat at the scale of the extent.** No such distance fits the extent, and two flat surfaces are told apart
    ///   by the rules of the tolerance model over it: the angle between the normals (the slope of the gap by arc
    ///   length) and the largest curvature of the gap (the eigenvalues of its second derivative by arc length on P)
    ///   part the surfaces by at most the tolerance over `size` ([`pm_numerics::is_same_normal_within`],
    ///   [`pm_numerics::is_same_curvature_within`]). At the point, so that a patch lying on a plane over a part of
    ///   its range lies on it there and not beyond.
    ///
    /// No region where a surface curves within the least size of a feature ([`pm_numerics::is_regular_within`]).
    /// Empty where the gap has no second derivatives at the point or P is not regular there.
    ///
    /// # Preconditions
    /// `uv` lies in `range`, the range of P that is compared; `size` ≥ 0, the extent over which directions count,
    /// e.g. the diagonal of the space of the search region.
    ///
    /// # Cost
    /// A jet of the gap, the second derivative of the distance and the principal curvatures of P; where the surfaces
    /// are curved at the scale of the extent up to [`REGION_RAYS`] · [`REGION_STEPS`] distances more.
    pub(crate) fn lies_at(&self, uv: Vec2, foot: Option<Vec2>, range: Box2, size: f64, tol: f64) -> Option<Lies> {
        let jet = self.jet(uv, foot)?;
        let d = self.surface.derivatives(uv.x, uv.y, 2);
        let (_, _, hessian, _) = self.distance(d.at(0, 0), foot)?;
        let (su, sv) = (d.at(1, 0), d.at(0, 1));
        // The first fundamental form of P: lengths and curvatures by arc length from derivatives by (u, v).
        let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let det = e * g - f * f;
        if sign_of_bound(det) != Ordering::Greater {
            return None;
        }
        // The angle between the normals: the length of the gradient of the gap by arc length.
        let (gu, gv) = (jet.first.x, jet.first.y);
        let tilt = sqrt(larger_exact(
            (g * gu * gu - 2.0 * f * gu * gv + e * gv * gv) / det,
            0.0,
            "a squared length, not negative but for its rounding",
        ));
        // The difference of the curvatures: the larger eigenvalue, by magnitude, of the second derivative of the gap
        // by arc length, G⁻¹ H.
        let [guu, guv, gvv] = jet.second;
        let (m11, m12) = ((g * guu - f * guv) / det, (g * guv - f * gvv) / det);
        let (m21, m22) = ((e * guv - f * guu) / det, (e * gvv - f * guv) / det);
        let (half, product) = ((m11 + m22) / 2.0, m11 * m22 - m12 * m21);
        let root = sqrt(larger_exact(
            half * half - product,
            0.0,
            "a discriminant of a symmetric form, not negative but for its rounding",
        ));
        let bend = larger_exact(
            (half + root).abs(),
            (half - root).abs(),
            "the magnitudes of two curvatures, the larger of which bounds both",
        );
        // The Newton step of the slope along the direction of that curvature λ, an eigenvector v of G⁻¹ H: by arc
        // length the gap has the slope ∇g · v / |v| and the curvature λ along it, so the step is −(∇g · v) / (λ |v|²)
        // times v, with |v|² = vᵀ G v. Of the two forms of the eigenvector the longer; where both vanish every
        // direction has that curvature, and the step runs along the gradient G⁻¹ ∇g.
        let lambda = if compare_exact(
            (half + root).abs(),
            (half - root).abs(),
            "the magnitudes of two curvatures, of which the larger is taken",
        ) == Ordering::Less
        {
            half - root
        } else {
            half + root
        };
        let squared = |v: (f64, f64)| e * v.0 * v.0 + 2.0 * f * v.0 * v.1 + g * v.1 * v.1;
        let forms = [(m12, lambda - m11), (lambda - m22, m21)];
        let across = if compare_exact(
            squared(forms[0]),
            squared(forms[1]),
            "the lengths of two forms of one eigenvector, of which the longer is the better conditioned",
        ) == Ordering::Less
        {
            forms[1]
        } else {
            forms[0]
        };
        let gradient = ((g * gu - f * gv) / det, (e * gv - f * gu) / det);
        let along = [across, gradient]
            .into_iter()
            .find(|&v| sign_of_bound(squared(v)) == Ordering::Greater);
        let critical = (sign_of_bound(bend) == Ordering::Greater).then(|| match along {
            Some(v) => {
                let k = -(gu * v.0 + gv * v.1) / (lambda * squared(v));
                Vec2::new(k * v.0, k * v.1)
            }
            // No gradient where every direction has the curvature: the place itself.
            None => Vec2::new(0.0, 0.0),
        });
        // The largest principal curvature of both surfaces: of P by its fundamental forms, of the other one by the
        // second derivative of its distance, whose eigenvalues are its principal curvatures at the foot (and 0).
        let own = d.fundamental_forms()?.principal().largest_magnitude();
        let other: f64 = hessian.values.iter().map(|x| x * x).sum();
        let curvature = larger_exact(
            own,
            sqrt(other),
            "the curvatures of two surfaces, the larger of which bounds both",
        );
        let in_band = compare_exact(
            jet.value.abs(),
            tol,
            "a gap against the tolerance, for the definition of a region",
        ) != Ordering::Greater;
        // The distance over which the largest difference of curvatures that counts as the same parts the surfaces by
        // the tolerance.
        let reach = second_order_reach(DISPLACEMENT_FACTOR * tol * curvature * curvature, tol);
        let curved = compare_exact(
            reach,
            size,
            "the reach of a difference of curvatures against the extent, which chooses how the orders are measured",
        ) == Ordering::Less;
        let same = if curved {
            in_band && self.stays_within(uv, (su, sv), foot, reach, range, tol)
        } else {
            is_same_normal_within(tilt, curvature, size, tol) && is_same_curvature_within(bend, curvature, size, tol)
        };
        Some(Lies {
            in_band,
            equal: is_regular_within(curvature, tol) && same,
            slope: jet.first,
            bend,
            critical,
        })
    }

    /// True if the gap stays within the band of the tolerance `tol` along [`REGION_RAYS`] rays from the point `uv` of
    /// P up to the distance `reach` in space, at [`REGION_STEPS`] places each: along both parameters and both
    /// diagonals, both ways, each ray measured by the speed of P at `uv` (`speeds`, S_u and S_v there) and ending where
    /// it leaves `range`. Beyond the range there is nothing to compare: a range narrower than the reach is asked as
    /// far as it goes.
    ///
    /// # Cost
    /// Up to [`REGION_RAYS`] · [`REGION_STEPS`] distances, each an evaluation of P.
    fn stays_within(
        &self,
        uv: Vec2,
        (su, sv): (Vec3, Vec3),
        foot: Option<Vec2>,
        reach: f64,
        range: Box2,
        tol: f64,
    ) -> bool {
        const DIRECTIONS: [(f64, f64); REGION_RAYS] = [
            (1.0, 0.0),
            (-1.0, 0.0),
            (0.0, 1.0),
            (0.0, -1.0),
            (1.0, 1.0),
            (1.0, -1.0),
            (-1.0, 1.0),
            (-1.0, -1.0),
        ];
        DIRECTIONS.iter().all(|&(du, dv)| {
            // The step of the parameters that moves the point by the reach along this direction, to the first order.
            let speed = (su * du + sv * dv).length();
            if sign_of_bound(speed) != Ordering::Greater {
                return true;
            }
            let whole = Vec2::new(du, dv) * (reach / speed);
            let mut near = foot;
            (1..=REGION_STEPS).all(|k| {
                let at = uv + whole * (k as f64 / REGION_STEPS as f64);
                if !range.contains(at) {
                    return true;
                }
                let p = self.surface.eval(at.x, at.y);
                let Some((distance, _, _, found)) = self.distance(p, near) else {
                    return false;
                };
                near = found;
                compare_exact(
                    distance.abs(),
                    tol,
                    "a gap against the tolerance, along a ray from a point",
                ) != Ordering::Greater
            })
        })
    }

    /// What is proven of the gap over `ribbon`, a ribbon of P; empty where nothing is: the other surface has no signed
    /// distance and no ribbon matched to this one ([`Matched::of`]), or the points of P on the middle line do not
    /// surely lie over the matched ribbon. `foot` is the foot on the other surface of a point of P near the centre of
    /// the ribbon, where the gap is measured at one.
    ///
    /// # Cost
    /// Some fifteen derivatives of the ribbon and three distances on jets of jets of ranges; where the other surface
    /// has no signed distance a foot, a ribbon of it, as many of its derivatives and three gaps of the two ribbons on
    /// jets of jets of ranges.
    fn enclosure(&self, ribbon: &Ribbon, foot: Option<Vec2>) -> Option<Enclosure> {
        let (middle, whole) = (Range::point(0.0), Range::new(-1.0, 1.0));
        match self.other {
            Other::Distance(level) => {
                let order = ribbon.order();
                let jets = |centre: bool, across: Range| {
                    move |i: usize, j: usize| match centre {
                        true => (i + j < order).then(|| ribbon.at_centre(i, j)),
                        false => (i + j <= order).then(|| ribbon.over(i, j, across)),
                    }
                };
                Some(Enclosure {
                    certificate: Certificate {
                        centre: distance_jets(level, self.side, jets(true, middle)),
                        line: distance_jets(level, self.side, jets(false, middle)),
                        whole: distance_jets(level, self.side, jets(false, whole)),
                        order,
                    },
                    missed: Missed::NOTHING,
                    matched: None,
                })
            }
            Other::Foot(surface, range) => {
                let matched = Matched::of(surface, range, ribbon, foot)?;
                let missed = matched.missed();
                // The point of the other surface straight below a point of the middle line lies on the matched ribbon.
                if compare_exact(
                    missed.beside_line(),
                    matched.reach,
                    "a certified bound of the distance of matched points in the tangent plane against the reach of \
                     the matched ribbon about them: the bound is the decision",
                ) == Ordering::Greater
                {
                    return None;
                }
                Some(Enclosure {
                    certificate: Certificate {
                        centre: matched.jets(self.side, None),
                        line: matched.jets(self.side, Some(middle)),
                        whole: matched.jets(self.side, Some(whole)),
                        order: matched.order(),
                    },
                    missed,
                    matched: Some(matched),
                })
            }
        }
    }

    /// The largest |∂ₛₛₜ| over `ribbon` of the function of the certificate of `enclosure`; empty where the certificate
    /// is of an order below three, which holds no third derivative.
    ///
    /// # Cost
    /// Six derivatives of the ribbon and a distance on jets of jets of ranges, or as many of both ribbons and a gap
    /// of them.
    fn bent(&self, ribbon: &Ribbon, enclosure: &Enclosure) -> Option<f64> {
        if enclosure.certificate.order < BENT_ORDER {
            return None;
        }
        let whole = Range::new(-1.0, 1.0);
        let jets: Jet<Jet<Range, 2>, 3> = match (self.other, &enclosure.matched) {
            (Other::Distance(level), _) => distance_jets(level, self.side, |i, j| Some(ribbon.over(i, j, whole))),
            (Other::Foot(..), Some(matched)) => matched.jets(self.side, Some(whole)),
            (Other::Foot(..), None) => return None,
        };
        Some(jets.derivative(2).derivative(1).largest_magnitude())
    }
}

/// The least order of a certificate that holds the third derivatives of the gap, which the curvature of the least
/// gap along a crest is proven with. Mathematics.
const BENT_ORDER: usize = 3;

/// The table of the derivatives ∂ₛⁱ ∂ₜʲ of a point over a ribbon as jets along s of jets across t, per coordinate; a
/// derivative that `given` does not name counts as zero, and what is computed from the table is then valid up to the
/// orders below it only.
fn lifted<const I: usize, const J: usize>(
    given: impl Fn(usize, usize) -> Option<[Range; 3]>,
) -> Jet3<Jet<Range, J>, I> {
    let zero = [Range::point(0.0); 3];
    let sets: [[[Range; 3]; J]; I] = std::array::from_fn(|i| std::array::from_fn(|j| given(i, j).unwrap_or(zero)));
    Jet3::new(std::array::from_fn(|c| {
        Jet::new(std::array::from_fn(|i| {
            Jet::new(std::array::from_fn(|j| sets[i][j][c]))
        }))
    }))
}

/// g = σ · d ∘ S̃ over a ribbon of P with its derivatives along s up to the order I − 1 and across up to J − 1, in the
/// coordinates of the ribbon, for the signed distance d of `level` and the side σ = `side`: the distance in the
/// arithmetic of jets of jets of ranges ([`Implicit::signed_distance_of`]), from the derivatives of P that `given`
/// names, ∂ₛⁱ ∂ₜʲ S̃ per coordinate as a range, or nothing where the ribbon has no such derivative; the derivative
/// ∂ₛⁱ ∂ₜʲ g is then valid where every derivative of P up to (i, j) was given.
///
/// # Cost
/// One distance on jets of jets, I · J numbers each: a product of two of them costs about I · (I + 1) · J · (J + 1) / 4
/// products of ranges. No allocation.
fn distance_jets<const I: usize, const J: usize>(
    level: Implicit<'_>,
    side: f64,
    given: impl Fn(usize, usize) -> Option<[Range; 3]>,
) -> Jet<Jet<Range, J>, I> {
    let point: Jet3<Jet<Range, J>, I> = lifted(given);
    level
        .signed_distance_of(std::array::from_fn(|c| point.coordinate(c)))
        .scaled(side)
}

/// The part of the half length of the ribbon expanded on the other surface that the ribbon on P is matched to:
/// fifteen sixteenths, so that ribbon runs on by a fifteenth of the half length beyond both ends. The point of the
/// other surface straight below a point of P lies beside the point matched to it by their tangential distance, of the
/// second order in the length of the ribbon, and must lie on the matched ribbon for the gap to be measured to it: a
/// sixteenth holds that for a ribbon short enough to be decided, and widens the enclosures over the matched ribbon by
/// as much only. A choice.
const MATCH_INSIDE: f64 = 15.0 / 16.0;

/// The factor of K |T|² in the bound of what the gap along the normal at a matched point misses of the distance: 4,
/// from the proof ([`Enclosure`]). Mathematics.
const MATCH_ERROR: f64 = 4.0;

/// The ribbon on the other surface B that belongs to a ribbon on P, where B has no signed distance, see the module.
///
/// Invariant: `other` is the expansion of B about the foot of the centre of the ribbon on P, along the image of its
/// vector along under the derivative of the foot map there and across the image of its vector across: the point
/// matched to S̃_P(s, t) is S̃_B(s, t). It is the part within [`MATCH_INSIDE`] of a ribbon longer by that, over which
/// its bounds hold. `apart` is the expansion of S̃_P − S̃_B. `curvature` is K, a bound of
/// 2 |(q′ − q) · n| / |q′ − q|² for any two points q, q′ of the longer ribbon and the unit normal n of B at any point of
/// it (of the curvature of B over it); K times its diameter in space is at most 1, and K times the distance of two
/// matched points at most 1 / [`MATCH_ERROR`]. `reach` is a distance in the tangent plane at a point matched to the middle line
/// of the ribbon on P within which the longer ribbon lies over every point of that plane. Established by
/// [`Matched::of`].
#[derive(Clone, Copy)]
struct Matched {
    other: Ribbon,
    apart: Ribbon,
    /// 1 where the normal of the ribbon, ∂ₛ S̃_B × ∂ₜ S̃_B, points as the normal of B, S_u × S_v, and −1 where against it:
    /// the sign of the determinant of the vectors of the ribbon in the parameter plane of B.
    sense: f64,
    curvature: f64,
    reach: f64,
}

impl Matched {
    /// The ribbon of `surface` matched to `ribbon`, a ribbon of P; empty where the centre of the ribbon has no foot
    /// within `range` (sought from `foot`, or from the nearest point of the range), the foot does not move smoothly
    /// with it, the matched ribbon leaves the domain of the surface or has no bounds of its derivatives, or the
    /// surface bends by more than the reciprocal of the diameter of the ribbon over it, or of four times the distance
    /// of matched points.
    ///
    /// # Cost
    /// A foot, a ribbon of the surface and some two hundred operations on ranges for the bound of its curvature and
    /// the difference of the ribbons.
    fn of(surface: &Surface, range: Box2, ribbon: &Ribbon, foot: Option<Vec2>) -> Option<Matched> {
        let middle = |r: [Range; 3]| Vec3::new(r[0].middle(), r[1].middle(), r[2].middle());
        let p = middle(ribbon.at_centre(0, 0));
        let foot = Gap::foot_on(surface, range, p, foot)?;
        let at = surface.derivatives(foot.x, foot.y, 2);
        let along = at.foot_rate(p, middle(ribbon.at_centre(1, 0)))? * (1.0 / MATCH_INSIDE);
        let across = at.foot_rate(p, middle(ribbon.at_centre(0, 1)))?;
        let sense = match compare_exact(
            along.x * across.y - along.y * across.x,
            0.0,
            "the determinant of the vectors of a ribbon as computed: its sign is the sense of the ribbon, and only \
             a ribbon without area has none",
        ) {
            Ordering::Greater => 1.0,
            Ordering::Less => -1.0,
            Ordering::Equal => return None,
        };
        let reach = Vec2::new(along.x.abs() + across.x.abs(), along.y.abs() + across.y.abs());
        let region = Box2::new(foot - reach, foot + reach);
        let domain = surface.domain(region).range;
        if !(domain.contains(region.min) && domain.contains(region.max)) {
            return None;
        }
        let longer = Ribbon::of(surface, foot, along, across)?;
        // The forms of the surface over the ribbon with each entry as a range over every pair of its points: the
        // first, S_i(ξ) · S_j(ξ′), and the second against the normal at a third, S_ij(ξ) · n(ξ″).
        let whole = Range::new(-1.0, 1.0);
        let dot = |a: [Range; 3], b: [Range; 3]| a[0].times(b[0]).plus(a[1].times(b[1])).plus(a[2].times(b[2]));
        let (s, t) = (longer.over(1, 0, whole), longer.over(0, 1, whole));
        let (e, f, g) = (dot(s, s), dot(s, t), dot(t, t));
        let normal = cross_of_ranges(s, t);
        let length = dot(normal, normal).root();
        let area = e.times(g).minus(f.times(f));
        if sign_of_bound(length.lo()) != Ordering::Greater || sign_of_bound(area.lo()) != Ordering::Greater {
            return None;
        }
        let second = |i: usize, j: usize| dot(longer.over(i, j, whole), normal).over(length);
        let (l, m, n) = (second(2, 0), second(1, 1), second(0, 2));
        // The largest magnitude of a principal curvature of any such pair of forms, |H| + √(H² − K).
        let mean = e
            .times(n)
            .minus(f.times(m).scaled(2.0))
            .plus(g.times(l))
            .over(area.scaled(2.0));
        let gauss = l.times(n).minus(m.times(m)).over(area);
        let curvature = Range::point(mean.largest_magnitude())
            .plus(mean.times(mean).minus(gauss).root())
            .hi();
        let diameter = e.root().plus(g.root()).scaled(2.0).hi();
        if compare_exact(
            Range::point(curvature).times(Range::point(diameter)).hi(),
            1.0,
            "a certified bound of the curvature of a ribbon times its diameter against one, below which the surface \
             over it is a graph over each of its tangent planes: the bound is the decision",
        ) == Ordering::Greater
        {
            return None;
        }
        // Two points of the ribbon lie apart by at least √λ times the distance of their coordinates, λ the least
        // eigenvalue of the first form, at least its determinant over its trace; a point matched to the middle line
        // lies 1 − MATCH_INSIDE from the ends of the longer ribbon; and of a distance in space at least 1 / √2 lies in
        // the tangent plane, the surface being a graph over it.
        let least = Range::point(area.lo()).over(Range::point(e.hi()).plus(Range::point(g.hi())));
        let reach = least
            .root()
            .scaled((1.0 - MATCH_INSIDE) * std::f64::consts::FRAC_1_SQRT_2)
            .lo();
        let other = longer.shortened(MATCH_INSIDE);
        let apart = ribbon.minus(&other);
        let distance = apart.over(0, 0, whole);
        if compare_exact(
            Range::point(curvature)
                .scaled(MATCH_ERROR)
                .times(dot(distance, distance).root())
                .hi(),
            1.0,
            "a certified bound of the curvature of a ribbon times four times the distance of matched points against \
             one, below which the bound of the distance holds: the bound is the decision",
        ) == Ordering::Greater
        {
            return None;
        }
        Some(Matched {
            other,
            apart,
            sense,
            curvature,
            reach,
        })
    }

    /// The order of the certificates of the gap from these ribbons: that of the difference of the ribbons, and one
    /// less than that of the ribbon of the other surface, whose normal takes a derivative.
    fn order(&self) -> usize {
        self.apart.order().min(self.other.order() - 1)
    }

    /// σ · g̃ over the ribbons with its derivatives along s up to the order I − 1 and across up to J − 1, in their
    /// common coordinates: with D = S̃_P − S̃_B the difference of matched points, from its own expansion, and
    /// N = ± ∂ₛ S̃_B × ∂ₜ S̃_B the normal of the other surface at the matched point, g̃ = D · N / |N| the part of D along the
    /// normal, in the arithmetic of jets of jets of ranges; at the centre of the ribbons (`across` empty), or over
    /// the range `across` of t. A derivative ∂ₛⁱ ∂ₜʲ is valid for i + j below [`Matched::order`] at the centre, and up to
    /// it over a range.
    ///
    /// # Cost
    /// Some seventeen products of jets of jets, I · J numbers each: a product costs about I · (I + 1) · J · (J + 1) / 4
    /// products of ranges. No allocation.
    fn jets<const I: usize, const J: usize>(&self, side: f64, across: Option<Range>) -> Jet<Jet<Range, J>, I> {
        let of = |ribbon: &Ribbon, i: usize, j: usize| match across {
            None => (i + j < ribbon.order()).then(|| ribbon.at_centre(i, j)),
            Some(across) => (i + j <= ribbon.order()).then(|| ribbon.over(i, j, across)),
        };
        let apart: Jet3<Jet<Range, J>, I> = lifted(|i, j| of(&self.apart, i, j));
        let along: Jet3<Jet<Range, J>, I> = lifted(|i, j| of(&self.other, i + 1, j));
        let across: Jet3<Jet<Range, J>, I> = lifted(|i, j| of(&self.other, i, j + 1));
        let normal = along.cross(across);
        apart
            .dot(normal)
            .over(normal.dot(normal).root())
            .scaled(side * self.sense)
    }

    /// What the part of D along the normal misses of the gap over the ribbons ([`Missed`]): with F = D × N / |N|,
    /// whose length is that of T, the part of the difference D of matched points in the tangent plane at the matched
    /// point, bounds of |∂ₛₛ F|, |∂ₛₜ F| and |∂ₜₜ F| over the ribbons, from F in the arithmetic of jets of jets of ranges.
    ///
    /// # Cost
    /// Some twenty products of jets of jets of nine numbers each, about 36 products of ranges per product. No
    /// allocation.
    fn missed(&self) -> Missed {
        let whole = Range::new(-1.0, 1.0);
        let of = |ribbon: &Ribbon, i: usize, j: usize| (i + j <= ribbon.order()).then(|| ribbon.over(i, j, whole));
        let apart: Jet3<Jet<Range, 3>, 3> = lifted(|i, j| of(&self.apart, i, j));
        let along: Jet3<Jet<Range, 3>, 3> = lifted(|i, j| of(&self.other, i + 1, j));
        let across: Jet3<Jet<Range, 3>, 3> = lifted(|i, j| of(&self.other, i, j + 1));
        let normal = along.cross(across);
        let length = normal.dot(normal).root();
        let beside = apart.cross(normal);
        // The length of the vector of the derivative (i, j) of F over the ribbons, at most.
        let second = |i: usize, j: usize| {
            let square = (0..3).fold(Range::point(0.0), |sum, c| {
                let d = beside.coordinate(c).over(length).derivative(i).derivative(j);
                let magnitude = Range::point(d.largest_magnitude());
                sum.plus(magnitude.times(magnitude))
            });
            square.root().hi()
        };
        Missed {
            curvature: self.curvature,
            bends: [second(2, 0), second(1, 1), second(0, 2)],
        }
    }
}

/// How far the gap lies at most from the function g̃ a certificate holds, over its ribbon ([`Enclosure`]).
///
/// With K = `curvature` the bound of the curvature of the other surface over the matched ribbon and T the part of the
/// difference of matched points in the tangent plane there, the gap lies within [`MATCH_ERROR`] · K |T|² of g̃. T and
/// its first derivatives vanish at the centre of the ribbons, where the point of the other surface is the foot and
/// its ribbon the image of the derivative of the foot map, so with `bends` = (A, B, C) bounds of the lengths of its
/// second derivatives ∂ₛₛ, ∂ₛₜ, ∂ₜₜ over the ribbons, |T(s, t)| ≤ (A s² + 2B |s t| + C t²) / 2, and the gap lies within
/// K (A s² + 2B |s t| + C t²)² of g̃ at (s, t). Nothing for a surface with a signed distance, whose g̃ is the gap.
#[derive(Clone, Copy, Debug)]
struct Missed {
    curvature: f64,
    bends: [f64; 3],
}

impl Missed {
    /// Nothing missed: the function is the gap.
    const NOTHING: Missed = Missed {
        curvature: 0.0,
        bends: [0.0; 3],
    };

    /// A bound of |T| on the middle line of the ribbon: A / 2.
    fn beside_line(&self) -> f64 {
        Range::point(self.bends[0]).scaled(0.5).hi()
    }

    /// K (a + b)², rounded up: what is missed where the form A s² + 2B |s t| + C t² is at most a + b.
    fn of_form(&self, form: Range) -> f64 {
        Range::point(self.curvature).times(form.times(form)).hi()
    }

    /// What is missed at most on the middle line: K A².
    fn on_line(&self) -> f64 {
        self.of_form(Range::point(self.bends[0]))
    }

    /// What is missed at most over the whole ribbon: K (A + 2B + C)².
    fn over_whole(&self) -> f64 {
        let [a, b, c] = self.bends.map(Range::point);
        self.of_form(a.plus(b.scaled(2.0)).plus(c))
    }

    /// What is missed at most of the least value across, where g̃ has its least on every line across within `reach` of
    /// the middle line and is convex across with ∂ₜₜ g̃ ≥ `convexity` > 0 over the ribbon: the gap is nowhere on such a
    /// line below that least value less this. Empty where the bound does not hold the gap up: the convexity does not
    /// exceed what the bound itself bends by.
    ///
    /// At |t| = `reach` + x the function lies at least `convexity` · x² / 2 above its least value, and what is missed
    /// there is at most K (a₀ + a₁ x)² with a₀ = A + 2B · reach + C · reach² and a₁ = 2B + 2C; the least of
    /// convexity · x² / 2 − K (a₀ + a₁ x)² over x ≥ 0 is −K a₀² · convexity / (convexity − 2K a₁²).
    fn below_least(&self, reach: f64, convexity: f64) -> Option<f64> {
        let [a, b, c] = self.bends.map(Range::point);
        let reach = Range::point(reach);
        let inner = a.plus(b.scaled(2.0).times(reach)).plus(c.times(reach).times(reach));
        let outer = b.plus(c).scaled(2.0);
        let convexity = Range::point(convexity);
        let rest = convexity.minus(Range::point(self.curvature).scaled(2.0).times(outer).times(outer));
        (sign_of_bound(rest.lo()) == Ordering::Greater).then(|| {
            Range::point(self.curvature)
                .times(inner)
                .times(inner)
                .times(convexity)
                .over(rest)
                .hi()
        })
    }
}

/// What is proven of the gap over a ribbon: the certificate of a function g̃, and how far the gap lies from it at most
/// ([`Missed`]).
///
/// For a surface with a signed distance g̃ is the gap itself. For a surface B without one it is the part of the
/// difference D of a point p of P and the point q of B matched to it along the normal n of B at q, and the gap lies
/// within 4K |T|² of it, T the part of D in the tangent plane at q and K the bound of the curvature of B over the
/// matched ribbon ([`Matched`]).
///
/// The bound holds because, over the tangent plane at q, any other point q′ of the ribbon lies at the height
/// a = (q′ − q) · n with |a| ≤ K |q′ − q|² / 2, which with K times the diameter at most 1 is at most K β² for its
/// distance β from q in the plane. With h = D · n: the point of B straight below p has a height of at most K |T|², so p
/// lies on the side of B that h less that height names, at most |h| + K |T|² from it. And for every point q′ of the
/// ribbon |p − q′|² ≥ (h − a)² + (β − |T|)² ≥ h² − 2 |h| K β² + (β − |T|)², least at β = |T| / (1 − 2K |h|), where it
/// is h² − 2K |h| |T|² / (1 − 2K |h|): with K |h| at most a quarter no point of the ribbon is nearer to p than
/// |h| − 4K |T|². So the signed distance of p from the ribbon lies within 4K |T|² of h. T grows with the square of the
/// distance from the centre, the points being matched to the first order: the bound is of the fourth order in the
/// size of the ribbon, as the remainder of the certificate is.
///
/// What the certificate proves of the derivatives of g̃ (that its least value along the crest rises or falls, or how
/// it bends) is taken for the gap, which runs within what is missed of g̃: where one crosses a level, the other does
/// within that of it.
#[derive(Clone, Copy)]
struct Enclosure {
    certificate: Certificate,
    missed: Missed,
    /// The ribbon of the other surface the certificate rests on, where it has no signed distance.
    matched: Option<Matched>,
}

/// The derivatives of the gap along s kept by a certificate: up to the fourth, the order of the remainder of a cubic.
const ALONG: usize = 5;

/// What is proven of a function g over a ribbon, the gap or a bound of it ([`Enclosure`]), in the coordinates of the
/// ribbon (s and t in [−1, 1]): its Taylor polynomial along the middle line about the centre with the remainder of
/// Lagrange, for g and for its derivative across, and enclosures of its second derivatives over the whole ribbon.
///
/// With n the order of the certificate, that of the ribbon where the gap is a signed distance (4, or 3 where a third
/// derivative of P jumps over it) and at least 2 ([`Matched::order`]): `centre` holds ∂ₛⁱ ∂ₜʲ g at the centre for i + j
/// < n, `line` enclosures of them over the middle line for i + j ≤ n, and `whole` enclosures over the whole ribbon for
/// i ≤ 1, j ≤ 3, as far as n reaches. A function F = ∂ₛⁱ ∂ₜʲ g along the middle line is its Taylor polynomial of the
/// degree n − 1 − i − j, from the derivatives at the centre, plus ∂ₛⁿ⁻ʲ ∂ₜʲ g at some place of the line times sᵏ / k!
/// for k = n − i − j ([`Certificate::along`]). Over the whole ribbon a derivative is that on the middle line plus its
/// derivative across somewhere in the ribbon times t ([`Certificate::across`]): the enclosure by intervals of a second
/// derivative of the distance over a wide ribbon loses the cancellation of its terms, that of the third enters with one
/// power of the width more and need only be small against the second.
///
/// The polynomial is that of the distance itself, evaluated with jets, so one certificate decides every threshold. The
/// remainder is a bound of the derivative of order n by intervals, which does not see that g is flat along a touch: it
/// is of the size of the remainder of the ribbon itself, a few times that, and falls with the n-th power of the length
/// of the part.
#[derive(Clone, Copy)]
struct Certificate {
    centre: Jet<Jet<Range, 3>, ALONG>,
    line: Jet<Jet<Range, 3>, ALONG>,
    whole: Jet<Jet<Range, 4>, 2>,
    order: usize,
}

impl Certificate {
    /// A range that holds ∂ₛⁱ ∂ₜʲ g on the whole middle line of the ribbon, see the type.
    ///
    /// # Preconditions
    /// j ≤ 2 and i + j ≤ the order of the ribbon.
    fn along(&self, i: usize, j: usize) -> Range {
        let terms = self.order - i - j;
        let zero = Range::point(0.0);
        let mut derivatives = [zero; 4];
        for (k, slot) in derivatives.iter_mut().enumerate().take(terms) {
            *slot = self.centre.derivative(i + k).derivative(j);
        }
        // The remainder: the derivative of the order of the ribbon somewhere on the line times sᵏ / k!, with sᵏ in
        // [0, 1] for an even k and in [−1, 1] for an odd one.
        let last = self.line.derivative(self.order - j).derivative(j);
        let factorial = (1..=terms).fold(1.0, |f, k| f * k as f64);
        let power = if terms == 0 {
            Range::point(1.0)
        } else if terms.is_multiple_of(2) {
            Range::new(0.0, 1.0)
        } else {
            Range::new(-1.0, 1.0)
        };
        Range::of_cubic_over_unit(derivatives).plus(last.times(power).over(Range::point(factorial)))
    }

    /// A range that holds ∂ₛⁱ ∂ₜʲ g over the whole ribbon, by intervals alone.
    ///
    /// # Preconditions
    /// i ≤ 1, j ≤ 3 and i + j ≤ the order of the certificate.
    fn over(&self, i: usize, j: usize) -> Range {
        assert!(
            i + j <= self.order,
            "a certificate of the order {} holds no derivative ({i}, {j})",
            self.order
        );
        self.whole.derivative(i).derivative(j)
    }

    /// A range that holds ∂ₛⁱ ∂ₜʲ g over the whole ribbon: that on the middle line plus ∂ₛⁱ ∂ₜʲ⁺¹ g somewhere in the
    /// ribbon times t in [−1, 1]; for i + j the order of the certificate, which holds no derivative above, the
    /// enclosure by intervals alone.
    ///
    /// # Preconditions
    /// i ≤ 1, j ≤ 2 and i + j ≤ the order of the certificate.
    fn across(&self, i: usize, j: usize) -> Range {
        if i + j < self.order {
            self.along(i, j).plus(self.over(i, j + 1).times(Range::new(-1.0, 1.0)))
        } else {
            self.over(i, j)
        }
    }

    /// What the certificate proves of g across the ribbon.
    fn proof(&self) -> Proof {
        Proof {
            middle: self.along(0, 0),
            tilt: self.along(0, 1).largest_magnitude(),
            bend: self.across(0, 2),
        }
    }

    /// The range of m′, the derivative of the least gap along the crest: ∂ₛ g on the middle line widened by the reach
    /// of the crest times the largest |∂ₛₜ g| over the ribbon. Empty where the ribbon does not surely hold the crest.
    fn slope(&self, proof: &Proof) -> Option<Range> {
        let reach = proof.reach()?;
        let spread = Range::point(reach)
            .times(Range::point(self.across(1, 1).largest_magnitude()))
            .hi();
        Some(self.along(1, 0).plus(Range::around(0.0, spread)))
    }

    /// Ranges that hold ∂ₛₛ g and ∂ₛₜ g at a crest that lies within `reach` of the middle line (in half widths of the
    /// ribbon): the derivatives on the middle line, each widened by the reach times its derivative across over the
    /// ribbon; `bent` is the largest |∂ₛₛₜ g| over the ribbon.
    ///
    /// # Preconditions
    /// The order of the certificate is at least [`BENT_ORDER`].
    fn second_order(&self, reach: f64, bent: f64) -> (Range, Range) {
        let reach = Range::point(reach);
        let around = |spread: f64| Range::around(0.0, reach.times(Range::point(spread)).hi());
        (
            self.along(2, 0).plus(around(bent)),
            self.along(1, 1).plus(around(self.over(1, 2).largest_magnitude())),
        )
    }

    /// The sign of m″ at a crest anywhere across the ribbon, where g is convex across with ∂ₜₜ g ≥ `convexity` over the
    /// ribbon, as far as it is proven whether the crest is free or held at a rim: convex by the lower bound of
    /// ∂ₛₛ g − (∂ₛₜ g)² / ∂ₜₜ g there ([`schur_floor`]), concave by the upper bound of ∂ₛₛ g, which m″ does not exceed;
    /// `Equal` where neither proves it. `bent` is the largest |∂ₛₛₜ g| over the ribbon.
    ///
    /// # Preconditions
    /// The order of the certificate is at least [`BENT_ORDER`]; `convexity` > 0.
    fn curvature_anywhere(&self, convexity: f64, bent: f64) -> Ordering {
        let (direct, mixed) = self.second_order(1.0, bent);
        proven_sign(schur_floor(direct, mixed, convexity), direct.hi())
    }

    /// The sign of m″, ∂ₛₛ g − (∂ₛₜ g)² / ∂ₜₜ g at the crest, where it is proven, `Equal` where it is not, from the
    /// derivatives within the reach of the crest ([`Certificate::second_order`]); `bent` is the largest |∂ₛₛₜ g| over
    /// the ribbon.
    ///
    /// # Preconditions
    /// The order of the certificate is at least [`BENT_ORDER`].
    fn curvature(&self, proof: &Proof, bent: f64) -> Ordering {
        let (Some(reach), Some(convexity)) = (proof.reach(), proof.convexity()) else {
            return Ordering::Equal;
        };
        let (direct, mixed) = self.second_order(reach, bent);
        let least = Range::point(mixed.distance_to(0.0));
        let upper = Range::point(direct.hi())
            .minus(least.times(least).over(Range::point(proof.bend.hi())))
            .hi();
        proven_sign(schur_floor(direct, mixed, convexity), upper)
    }
}

/// A lower bound of ∂ₛₛ g − (∂ₛₜ g)² / ∂ₜₜ g where ∂ₛₛ g lies in `direct`, ∂ₛₜ g in `mixed` and ∂ₜₜ g ≥ `convexity`.
///
/// # Preconditions
/// `convexity` > 0.
fn schur_floor(direct: Range, mixed: Range, convexity: f64) -> f64 {
    let largest = Range::point(mixed.largest_magnitude());
    Range::point(direct.lo())
        .minus(largest.times(largest).over(Range::point(convexity)))
        .lo()
}

/// What a certificate proves of the gap g across its ribbon, in the coordinates of the ribbon.
#[derive(Clone, Copy, Debug)]
struct Proof {
    /// g on the middle line.
    middle: Range,
    /// The largest |∂ₜ g| on the middle line.
    tilt: f64,
    /// ∂ₜₜ g over the whole ribbon.
    bend: Range,
}

impl Proof {
    /// Λ, the lower bound of ∂ₜₜ g over the ribbon, where g is proven convex across; empty otherwise.
    fn convexity(&self) -> Option<f64> {
        (sign_of_bound(self.bend.lo()) == Ordering::Greater).then_some(self.bend.lo())
    }

    /// How far from the middle line the crest lies at most, |∂ₜ g| / Λ, where g is proven convex across and that is
    /// within [`CREST_INSIDE`] of the half width; empty otherwise: the ribbon then does not surely hold the crest.
    fn reach(&self) -> Option<f64> {
        let convexity = self.convexity()?;
        let reach = Range::point(self.tilt).over(Range::point(convexity)).hi();
        (compare_exact(
            reach,
            CREST_INSIDE,
            "a certified bound of the place of the crest against the part of the ribbon it may lie in: the bound is \
             the decision",
        ) != Ordering::Greater)
            .then_some(reach)
    }

    /// A lower bound of g over the whole ribbon, whether or not it holds a crest: on every line across,
    /// g(s, t) ≥ g(s, 0) − |∂ₜ g(s, 0)| · |t| + Λ t² / 2 with Λ the lower bound of ∂ₜₜ g over the ribbon. With T the largest
    /// |∂ₜ g| on the middle line, the least of −T |t| + Λ t² / 2 over |t| ≤ 1 is −T² / 2Λ where Λ ≥ T (at |t| = T / Λ), and
    /// −T + Λ / 2 else (at the rim), whatever the sign of Λ: that below the least of g on the middle line.
    fn least(&self) -> f64 {
        let (tilt, bend) = (Range::point(self.tilt), Range::point(self.bend.lo()));
        let inside = compare_exact(
            self.bend.lo(),
            self.tilt,
            "a certified lower bound of a curvature against a bound of a slope: where the least of their parabola \
             lies, of which both sides give its value",
        ) != Ordering::Less
            && sign_of_bound(self.bend.lo()) == Ordering::Greater;
        let below = if inside {
            tilt.times(tilt).over(bend.scaled(2.0)).hi()
        } else {
            tilt.minus(bend.scaled(0.5)).hi()
        };
        Range::point(self.middle.lo()).minus(Range::point(below)).lo()
    }

    /// An upper bound of g over the whole ribbon: [`Proof::least`] of −g, negated.
    fn most(&self) -> f64 {
        let mirrored = Proof {
            middle: Range::new(-self.middle.hi(), -self.middle.lo()),
            tilt: self.tilt,
            bend: Range::new(-self.bend.hi(), -self.bend.lo()),
        };
        -mirrored.least()
    }

    /// A lower bound of the least gap m on every line across the ribbon, g(s, 0) − (∂ₜ g)² / 2Λ, where the ribbon holds
    /// the crest ([`Proof::reach`]); empty otherwise.
    fn floor(&self) -> Option<f64> {
        self.reach()?;
        let convexity = Range::point(self.convexity()?);
        let tilt = Range::point(self.tilt);
        Some(
            Range::point(self.middle.lo())
                .minus(tilt.times(tilt).over(convexity.scaled(2.0)))
                .lo(),
        )
    }
}

/// A point of a followed crest: the parameter along, the place across and the slope of the crest there.
#[derive(Clone, Copy, Debug)]
struct Node {
    s: f64,
    t: f64,
    turn: f64,
    /// ∂ₜₜ g there.
    across: f64,
    /// m there.
    gap: f64,
    /// The foot of the point on the other surface, where the gap is measured at one ([`Other::Foot`]).
    foot: Option<Vec2>,
    /// Whether the node is held at a rim of the range across.
    held: Held,
}

impl Node {
    /// The place and differential data of a measured minimum along the crest at `s`.
    fn at(s: f64, v: &Valley) -> Self {
        Self {
            s,
            t: v.t,
            turn: v.turn,
            across: v.across,
            gap: v.gap,
            foot: v.foot,
            held: v.held,
        }
    }
}

/// The curve of a stretch of a crest within the range across ([`Crest::curve_over`]).
#[derive(Clone, Debug)]
pub(crate) enum CrestCurve {
    /// The parameter line of P at this value of the parameter across: a rim of the range the crest runs along.
    Rim(f64),
    /// A curve in the parameter plane of P with the parameter along the crest as its parameter.
    Spline(PCurve),
}

/// The middle line of the ribbon about a part of a crest, in the parameter plane of P ([`Crest::chord`]).
///
/// Invariant: the line lies in the range across within which the crest was followed. Established by
/// [`Crest::chord`].
#[derive(Clone, Copy, Debug)]
struct Chord {
    /// Its middle.
    centre: Vec2,
    /// From its middle to its end.
    along: Vec2,
    /// The rim of the range across the line lies on, where it lies on one.
    rim: Held,
    /// The least and the largest place across of the line.
    places: (f64, f64),
    /// The half width of the ribbon about the line, in the parameter across: [`RIBBON_ZONES`] of the widest zone of
    /// the touch over the part ([`Crest::zones_over`]), or half of what a ribbon cut to the domain covers.
    width: f64,
    /// Where the crest lies across a ribbon cut to the domain of P ([`Crest::clipped`]), in the coordinate across of
    /// that ribbon (−1 to 1), its accuracy included; empty for a ribbon about the crest.
    crest: Option<Range>,
}

/// A crest of the gap of two surfaces, followed over a range of the parameter along it, see the module.
///
/// Invariant: at least two nodes, ascending in s; at each g is convex across and has its least value on the line
/// across within the range there ([`Held`]): ∂ₜ g = 0 within the resolution of the parameter, or the node lies on a
/// rim of the range beyond which the gap falls by at most [`HELD_ZONES`] zones; between two neighbours the cubic
/// through their places and slopes lies within [`CREST_ACCURACY`] of the zone of the touch of the crest at their
/// middle, as measured there for every pair of neighbours. Established by [`Crest::follow`].
pub(crate) struct Crest<'s> {
    gap: Gap<'s>,
    across: ParameterAxis,
    nodes: Vec<Node>,
    /// The half width of the widest ribbon about the crest, in the parameter across: [`RIBBON_ZONES`] of its widest
    /// zone. The ribbon of a part is as wide as the zones over that part ask ([`Crest::chord`]).
    width: f64,
    /// How far beyond its first and its last node the crest still explains, in the parameter along it: the least
    /// size of a feature, [`MIN_FEATURE_FACTOR`] tolerances, over the speed of the crest in space there. A piece of the
    /// search that reaches beyond an end of the crest by less is not split further, and lies within that of the end.
    margin: [f64; 2],
    /// How far across from the crest, below and above it, the part reaches that the crest explains, as a multiple of
    /// the part of the ribbon the certificates of the band cover at each place ([`Crest::reach_within`]): one at
    /// first, then widened by the strips beside it over which the gap is proven above the band ([`Crest::spread`]).
    reach: [f64; 2],
    /// The widest zone of the touch along the crest, in the parameter across.
    zone: f64,
    /// The range of the parameter across within which the crest is sought.
    limits: (f64, f64),
    /// The domain of P about the crest: a ribbon must lie in it.
    domain: Box2,
    /// Per parameter of P its period where the crest was followed without bounds in it ([`Crest::follow`]).
    periods: [Option<f64>; 2],
    /// Whether the crest comes round once along a periodic direction: its range is then one period.
    closed: bool,
    /// Whether the ribbons of the crest are cut to the domain of P: at some node the ribbon of [`RIBBON_ZONES`] zones
    /// about the crest does not lie in it (the crest runs along a rim where P ends, or nearer to an end of P than
    /// that). Every part is then decided over a ribbon of [`CLIPPED_ZONES`] zones to each side of the crest, cut where
    /// the domain and the range across end ([`Crest::chord`]), and the crest explains as far as those reach.
    clipped: bool,
    /// The points of the crest between its nodes at which the cubic through two neighbours was measured, one per
    /// pair, in no order: they tell where the crest is held at a rim between two nodes at which it is free.
    between: Vec<Node>,
    /// The part of the other surface under the part of the ribbon the crest explains, where the gap is measured at
    /// feet on it and the band was decided ([`Crest::decided`]) over feet that run on along one of its parameters.
    under: Option<Under>,
    tol: f64,
}

/// The share of the image, on the other surface, of the part of a ribbon a crest explains that counts as lying under
/// it: seven eighths. The image is taken by the derivative of the foot map at the nodes of the crest, to the first
/// order across; an eighth is left for what the foot map bends across the ribbon. A choice.
const UNDER_INSIDE: f64 = 7.0 / 8.0;

/// The feet of a crest on the other surface B, as a curve of its parameter plane with the reach across it of the
/// part of B under the part of the ribbon the crest explains.
///
/// Invariant: `nodes` are the feet of the nodes of the crest, one per parameter along, at least two, ascending in the
/// parameter of B along the feet, the other one than `across`. Established by [`Crest::under`].
struct Under {
    /// The parameter of B across the feet; the other runs along them.
    across: ParameterAxis,
    nodes: Vec<UnderNode>,
    /// How far before the first and beyond the last foot, in the parameter along, the part still reaches: the least
    /// size of a feature over the speed of the feet in space there, as the crest itself ([`Crest::explains`]).
    margin: [f64; 2],
    /// Per parameter of B its period.
    periods: [Option<f64>; 2],
}

/// The foot of a node of a crest on the other surface.
#[derive(Clone, Copy, Debug)]
struct UnderNode {
    /// The parameter of B along the feet.
    s: f64,
    /// The parameter of B across them.
    t: f64,
    /// The slope of the curve of the feet, dt / ds.
    turn: f64,
    /// How far across, at this s, the feet of the points of the part the crest explains reach from the curve of the
    /// feet, below and above it in the parameter across of B, to the first order.
    reach: [f64; 2],
}

impl Under {
    /// True if the rectangle `piece` of the parameter plane of B lies under the part of the ribbon the crest
    /// explains, at some turn of a periodic direction of B: along within the feet of the crest, and across within
    /// [`UNDER_INSIDE`] of the least reach of the nodes about it from the curve of the feet over it.
    ///
    /// # Cost
    /// The cubic through the feet at the nodes the rectangle reaches along, per turn; at most nine turns.
    fn holds(&self, piece: Box2) -> bool {
        turns(self.periods).any(|shift| self.holds_as_given(Box2::new(piece.min + shift, piece.max + shift)))
    }

    /// [`Under::holds`] for the rectangle at the turn of the periodic directions it is given at.
    fn holds_as_given(&self, piece: Box2) -> bool {
        let (along, across) = (self.across.other().index(), self.across.index());
        let (a, b) = (piece.min.component(along), piece.max.component(along));
        let last = self.nodes.len() - 1;
        if compare_exact(
            a,
            self.nodes[0].s - self.margin[0],
            "a rectangle against the start of the part under a crest along its feet",
        ) == Ordering::Less
            || compare_exact(
                b,
                self.nodes[last].s + self.margin[1],
                "a rectangle against the end of the part under a crest along its feet",
            ) == Ordering::Greater
        {
            return false;
        }
        // Beyond an end, within its margin, the feet are where they end.
        let within = |s: f64| {
            clamp_exact(
                s,
                self.nodes[0].s,
                self.nodes[last].s,
                "a parameter along the feet of a crest held to their range, whose ends are the bounds",
            )
        };
        let (a, b) = (within(a), within(b));
        // The nodes about [a, b]: from the last one at or before a to the first one at or after b.
        let before = |x: f64| {
            self.nodes.partition_point(|n| {
                compare_exact(n.s, x, "feet of a crest against a parameter along them") != Ordering::Greater
            })
        };
        let first = before(a).clamp(1, last) - 1;
        let end = self
            .nodes
            .partition_point(|n| {
                compare_exact(n.s, b, "feet of a crest against a parameter along them") == Ordering::Less
            })
            .clamp(first + 1, last);
        let mut hull = (f64::INFINITY, f64::NEG_INFINITY);
        let mut reach = [f64::INFINITY; 2];
        for k in first..end {
            let (from, to) = (self.nodes[k], self.nodes[k + 1]);
            for (side, least) in reach.iter_mut().enumerate() {
                *least = smallest_exact(
                    [*least, from.reach[side], to.reach[side]],
                    f64::INFINITY,
                    "reaches of the feet of a crest, the least of which holds for all",
                );
            }
            // The curve over the part of [a, b] between the two nodes: at its ends and its middle.
            let lo = larger_exact(a, from.s, "the starts of two ranges, the later of which starts both");
            let hi = smaller_exact(b, to.s, "the ends of two ranges, the earlier of which ends both");
            for s in [lo, lo + (hi - lo) / 2.0, hi] {
                let t = hermite((from.s, from.t, from.turn), (to.s, to.t, to.turn), s).0;
                hull = (
                    smaller_exact(
                        hull.0,
                        t,
                        "places of the feet of a crest, the least of which bounds them",
                    ),
                    larger_exact(
                        hull.1,
                        t,
                        "places of the feet of a crest, the largest of which bounds them",
                    ),
                );
            }
        }
        compare_exact(
            piece.min.component(across),
            hull.1 - UNDER_INSIDE * reach[0],
            "the lower side of a rectangle against the side of the part of a surface under a ribbon",
        ) != Ordering::Less
            && compare_exact(
                piece.max.component(across),
                hull.0 + UNDER_INSIDE * reach[1],
                "the upper side of a rectangle against the side of the part of a surface under a ribbon",
            ) != Ordering::Greater
    }
}

/// A part of the band of the surfaces along a crest, see [`Crest::band`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum CrestPart {
    /// The surfaces touch along the crest over [s0, s1], the gap in `gap` there.
    Along { s0: f64, s1: f64, gap: Range },
    /// The surfaces touch in the point of the crest at `s`: the least gap has a minimum within the band there.
    Touch { s: f64, zone: (f64, f64), gap: Range },
    /// Two branches cross in the point of the crest at `s`: the least gap has a maximum within the band there, and
    /// falls below the band on both sides.
    Saddle { s: f64, zone: (f64, f64), gap: Range },
    /// The least gap crosses zero at `s`, from beyond the band on one side to beyond it on the other: the two
    /// branches of the side where it lies below the band are one there, turning round on the crest.
    Turn { s: f64, zone: (f64, f64) },
}

/// The zone of a turn as the least gap measured along a crest shows it ([`Crest::turn_about`]).
///
/// Invariant: `zone` ascending. Established by [`Crest::turn_about`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct MeasuredTurn {
    /// The stretch along the crest over which the least gap lies within the tolerance of zero.
    pub(crate) zone: (f64, f64),
    /// Whether the least gap rises along the crest: from below the band before the zone to above it beyond.
    pub(crate) rises: bool,
}

impl MeasuredTurn {
    /// The border of the zone beyond which the least gap lies below the band: there the two arms of the branch that
    /// turns round lie, one on each side of the crest.
    pub(crate) fn below(&self) -> f64 {
        if self.rises { self.zone.0 } else { self.zone.1 }
    }
}

impl CrestPart {
    /// The range along the crest that the part covers: the stretch of a touch along it, the zone of a point.
    pub(crate) fn extent(&self) -> (f64, f64) {
        match *self {
            CrestPart::Along { s0, s1, .. } => (s0, s1),
            CrestPart::Touch { zone, .. } | CrestPart::Saddle { zone, .. } | CrestPart::Turn { zone, .. } => zone,
        }
    }
}

impl<'s> Crest<'s> {
    /// The crest of `gap` across `across` through the point of it nearest across to `start`, followed both ways over
    /// the range `range` of P; empty where no point of a crest lies across `start` within the range, or it cannot be
    /// followed a step.
    ///
    /// # Parameters
    /// - `gap`: the gap g = σ · d ∘ S_P of the surface P from the other surface, whose crest is followed.
    /// - `across`: the parameter of P across the crest, u or v, along whose lines the gap has its least value.
    /// - `start`: the place of P the crest is sought through: its point on the line across `start`.
    /// - `range`: the range of P within which the crest is followed. In a periodic direction that the search does not
    ///   bound, unbounded: the crest runs on across the seam.
    /// - `periods`: per parameter of P its period where `range` is unbounded in it, else nothing. A crest that comes
    ///   round once along such a direction is closed, and is followed over one period.
    /// - `resolved`: the widest zone of the touch at the start, √(2τ / ∂ₜₜ g) in the parameter across, for which the
    ///   crest is followed: the size across of what asked for it. Over a wider zone the gap changes by less than the
    ///   tolerance across the asker, which then lies on no crest but, where on anything, on a region of both surfaces.
    /// - `near`: the range of the parameter across within which the point of the crest on the line across `start`
    ///   must lie: that of what asked for it and its neighbourhood. The gap has a line of extremal distance across
    ///   almost anywhere, also far from where the surfaces come near; only one through the asker is its crest.
    /// - `tol`: the tolerance τ of the gap in mm, which sets the zone of a touch √(2τ / ∂ₜₜ g) and the band of the gap.
    ///
    /// Across, the crest is that of `range`: where the gap has its least value on a line across beyond a rim of the
    /// range, the crest runs along that rim ([`Held`]), for as long as the gap falls by at most [`HELD_ZONES`] zones
    /// beyond it. Along, it ends where the zone of the touch has changed by [`CREST_ZONE_RATIO`] against that at the
    /// start.
    ///
    /// # Preconditions
    /// `start` lies in `range`; `range` is bounded in every direction without a period in `periods`; `tol` > 0.
    ///
    /// # Cost
    /// Per step of the crest two points of it by Newton across, a few jets of the gap each; at most
    /// [`CREST_MAX_STEPS`] steps.
    pub(crate) fn follow(
        gap: Gap<'s>,
        across: ParameterAxis,
        start: Vec2,
        range: Box2,
        periods: [Option<f64>; 2],
        (resolved, near): (f64, (f64, f64)),
        tol: f64,
    ) -> Option<Crest<'s>> {
        let along = across.other();
        let limits = (range.min.component(across.index()), range.max.component(across.index()));
        let (lo, hi) = (range.min.component(along.index()), range.max.component(along.index()));
        let period = periods[along.index()];
        let s0 = start.component(along.index());
        let dip = held_dip(tol);
        let first = gap.valley(across, s0, start.component(across.index()), limits, dip, gap.near)?;
        // Only a crest through what asked for it: the point lies within `near`, where the range does not end before.
        if compare_exact(
            first.t,
            near.0,
            "a point of a crest against the lower side of where it is asked for",
        ) == Ordering::Less
            || compare_exact(
                first.t,
                near.1,
                "a point of a crest against the upper side of where it is asked for",
            ) == Ordering::Greater
        {
            return None;
        }
        let zone = |across: f64| sqrt(2.0 * tol / across);
        if compare_exact(
            zone(first.across),
            resolved,
            "the zone of a touch against the size of what asked for its crest, a choice of the search",
        ) == Ordering::Greater
        {
            return None;
        }
        // One crest runs as far as its zone stays of the order of that at its start.
        let started = zone(first.across);
        let steady = |v: &Valley| {
            compare_exact(
                zone(v.across),
                started * CREST_ZONE_RATIO,
                "the zone of a touch against the widest for the crest it began, a choice of the search",
            ) != Ordering::Greater
                && compare_exact(
                    zone(v.across) * CREST_ZONE_RATIO,
                    started,
                    "the zone of a touch against the narrowest for the crest it began, a choice of the search",
                ) != Ordering::Less
        };
        // Far beyond the band and going farther in the direction followed: the crest ends. Far and coming nearer, it is
        // followed on, towards the band.
        let far = |v: &Valley, direction: f64| {
            compare_exact(
                v.gap.abs(),
                CREST_FAR * tol,
                "the least gap on a crest against the distance at which the crest ends, a choice of the search",
            ) == Ordering::Greater
                && sign_of_bound(v.gap * v.slope * direction) == Ordering::Greater
        };
        let mut nodes = vec![Node::at(s0, &first)];
        // The points of the crest at which the cubics between the nodes were measured.
        let mut between: Vec<Node> = Vec::new();
        let mut steps = 0;
        // What the crest has reached so far: with a period, it is followed over one period at most.
        let (mut least, mut most) = (s0, s0);
        for forward in [true, false] {
            let direction = if forward { 1.0 } else { -1.0 };
            let mut end = match (period, forward) {
                (Some(p), true) => least + p,
                (Some(p), false) => most - p,
                (None, true) => hi,
                (None, false) => lo,
            };
            let mut from = Node::at(s0, &first);
            let mut ended = far(&first, direction);
            let mut h = period.unwrap_or(hi - lo) * CREST_FIRST_STEP;
            while !ended && steps < CREST_MAX_STEPS {
                let left = (end - from.s) * direction;
                if compare_exact(
                    left,
                    parameter_resolution_at(from.s.abs()),
                    "what is left of the range along a crest against the resolution of its parameter",
                ) != Ordering::Greater
                {
                    break;
                }
                let step = smaller_exact(
                    h,
                    left,
                    "a step and what is left of the range, the smaller of which is taken",
                );
                let s1 = if compare_exact(step, left, "a step against what is left of the range: the same value")
                    == Ordering::Equal
                {
                    end
                } else {
                    from.s + direction * step
                };
                let accuracy = |a: f64, b: f64| CREST_ACCURACY * zone(smaller_exact(a, b, "curvatures across"));
                let ahead = |s: f64| {
                    gap.valley(across, s, from.t + from.turn * (s - from.s), limits, dip, from.foot)
                        .filter(steady)
                };
                let Some(to) = ahead(s1) else {
                    // The crest has no point there: it ends before, where the gap ends (the other surface), is no
                    // longer convex across, falls too far beyond a rim of the range across for a crest along that
                    // rim ([`HELD_ZONES`]), or has a zone of another order than that of the start
                    // ([`CREST_ZONE_RATIO`]). Where, by halving between the last point and
                    // this place, to the resolution of the parameter; the steps then run up to there.
                    let (mut reached, mut beyond) = (from.s, s1);
                    while compare_exact(
                        (beyond - reached).abs(),
                        parameter_resolution_at(from.s.abs()),
                        "what is left between the last point of a crest and where it has none, against the \
                         resolution of its parameter",
                    ) == Ordering::Greater
                    {
                        let middle = reached + (beyond - reached) / 2.0;
                        if ahead(middle).is_some() {
                            reached = middle;
                        } else {
                            beyond = middle;
                        }
                    }
                    if compare_exact(
                        reached,
                        from.s,
                        "the end of a crest against its last point: the same value",
                    ) == Ordering::Equal
                    {
                        break;
                    }
                    end = reached;
                    continue;
                };
                // How far the cubic through the nodes `p` and `q` lies from the crest at their middle; empty where the
                // crest has no point there.
                let off = |p: &Node, q: &Node| {
                    let middle = p.s + (q.s - p.s) / 2.0;
                    let predicted = hermite((p.s, p.t, p.turn), (q.s, q.t, q.turn), middle).0;
                    gap.valley(across, middle, predicted, limits, dip, p.foot)
                        .filter(steady)
                        .map(|at| (at, middle, (at.t - predicted).abs()))
                };
                // The point at the middle of the step becomes a node, and the cubics the crest keeps are those of
                // the two halves: each is measured at its own middle, as the invariant of the crest says, so that a
                // crest that leaves a rim between two places where it lies on it is not taken for the rim.
                let taken = off(&from, &Node::at(s1, &to)).and_then(|(at, middle, error)| {
                    let between = Node::at(middle, &at);
                    let first = off(&from, &between)?;
                    let second = off(&between, &Node::at(s1, &to))?;
                    let error = largest_exact(
                        [error, first.2, second.2],
                        0.0,
                        "distances of the cubics of a step from the crest, the largest of which bounds them",
                    );
                    Some((
                        to,
                        at,
                        middle,
                        error,
                        [Node::at(first.1, &first.0), Node::at(second.1, &second.0)],
                    ))
                });
                let Some((to, at, middle, error, measured)) = taken else {
                    h = step / 2.0;
                    if compare_exact(
                        h,
                        parameter_resolution_at(from.s.abs()),
                        "a halved step of a crest against the resolution of its parameter",
                    ) != Ordering::Greater
                    {
                        break;
                    }
                    continue;
                };
                let allowed = accuracy(from.across, to.across);
                if compare_exact(
                    error,
                    allowed,
                    "the distance of a cubic from its crest against the accuracy of a step, a choice of the search",
                ) == Ordering::Greater
                {
                    h = step / 2.0;
                    continue;
                }
                steps += 1;
                // The point at the middle is on the crest too: a node of its own.
                nodes.push(Node::at(middle, &at));
                nodes.push(Node::at(s1, &to));
                between.extend(measured);
                least = smaller_exact(
                    least,
                    s1,
                    "the ends a crest has reached, the least of which is its start",
                );
                most = larger_exact(
                    most,
                    s1,
                    "the ends a crest has reached, the largest of which is its end",
                );
                from = Node::at(s1, &to);
                ended = far(&to, direction);
                if compare_exact(
                    error,
                    allowed * CREST_GROW,
                    "the distance of a cubic from its crest against the bound below which the step grows",
                ) != Ordering::Greater
                {
                    h = step * 2.0;
                } else {
                    h = step;
                }
            }
        }
        if nodes.len() < 2 {
            return None;
        }
        nodes.sort_by(|a, b| compare_exact(a.s, b.s, "parameters of the nodes of a crest, distinct by construction"));
        let widest = nodes.iter().fold(0.0, |w, n| {
            larger_exact(
                w,
                zone(n.across),
                "zones of a crest, the widest of which sets its ribbon",
            )
        });
        let closed = period.is_some_and(|p| same_parameter(most - least, p));
        let mut crest = Crest {
            gap,
            across,
            nodes,
            width: RIBBON_ZONES * widest,
            margin: [0.0; 2],
            reach: [1.0; 2],
            zone: widest,
            limits,
            domain: Box2::new(Vec2::ZERO, Vec2::ZERO),
            periods,
            closed,
            clipped: false,
            between,
            under: None,
            tol,
        };
        crest.domain = crest.domain_about(crest.width);
        let (lowest, highest) = (
            crest.domain.min.component(across.index()),
            crest.domain.max.component(across.index()),
        );
        crest.clipped = crest.nodes.iter().any(|n| {
            let width = RIBBON_ZONES * zone(n.across);
            compare_exact(
                n.t - width,
                lowest,
                "the lower side of a ribbon about a crest against the end of the domain",
            ) == Ordering::Less
                || compare_exact(
                    n.t + width,
                    highest,
                    "the upper side of a ribbon about a crest against the end of the domain",
                ) == Ordering::Greater
        });
        let last = crest.nodes.len() - 1;
        crest.margin = [0, last].map(|k| {
            let node = crest.nodes[k];
            let at = crest.uv(node.s, node.t);
            margin_at(crest.gap.surface, at, crest.across, node.turn, tol)
        });
        Some(crest)
    }

    /// The narrowest and the widest zone of the touch, in the parameter across, at the nodes of the crest over [a, b]:
    /// those within it, the last at or before a and the first at or after b.
    ///
    /// # Preconditions
    /// a ≤ b.
    fn zones_over(&self, a: f64, b: f64) -> (f64, f64) {
        let first = self
            .nodes
            .partition_point(|n| {
                compare_exact(n.s, a, "nodes of a crest against the start of a part") != Ordering::Greater
            })
            .saturating_sub(1);
        let last = self
            .nodes
            .partition_point(|n| compare_exact(n.s, b, "nodes of a crest against the end of a part") == Ordering::Less)
            .min(self.nodes.len() - 1);
        self.nodes[first..=last.max(first)]
            .iter()
            .map(|n| sqrt(2.0 * self.tol / n.across))
            .fold((f64::INFINITY, 0.0), |(narrowest, widest), zone| {
                (
                    smaller_exact(
                        narrowest,
                        zone,
                        "zones of a part of a crest, the narrowest of which is asked",
                    ),
                    larger_exact(widest, zone, "zones of a part of a crest, the widest of which is asked"),
                )
            })
    }

    /// How far across from the crest, on `side` (0 below it in the parameter across, 1 above), the part the crest
    /// explains reaches at every place over [a, b] along it: [`Crest::reach`] times the part of the ribbon that the
    /// certificates of the band cover there, [`RIBBON_ZONES`] of the narrowest zone over [a, b] less the share the
    /// crest may lie from the middle line ([`CREST_INSIDE`]) and less the accuracy of the cubic through its nodes
    /// ([`CREST_ACCURACY`] of the widest zone).
    ///
    /// # Cost
    /// The zones of the nodes over [a, b].
    fn reach_within(&self, side: usize, a: f64, b: f64) -> f64 {
        let (narrowest, widest) = self.zones_over(a, b);
        self.reach[side] * (self.covered_zones() * narrowest - CREST_ACCURACY * widest)
    }

    /// How far from the crest, in zones of the touch, the ribbon of every part covers the surface: half of
    /// [`RIBBON_ZONES`], the rest being where the crest may lie from the middle line ([`CREST_INSIDE`]), or
    /// [`CLIPPED_ZONES`] where the ribbons are cut to the domain ([`Crest::clipped`]).
    fn covered_zones(&self) -> f64 {
        if self.clipped {
            CLIPPED_ZONES
        } else {
            RIBBON_ZONES * (1.0 - CREST_INSIDE)
        }
    }

    /// The farthest across from the crest, on `side`, that the part the crest explains reaches anywhere over [a, b]:
    /// as [`Crest::reach_within`], of the widest zone there.
    fn reach_about(&self, side: usize, a: f64, b: f64) -> f64 {
        let (_, widest) = self.zones_over(a, b);
        self.reach[side] * self.covered_zones() * widest
    }

    /// The domain of P about the crest grown by twice the half width `width` of a ribbon, which then lies inside it
    /// wherever the surface does not end: where the surface ends, a ribbon ends.
    fn domain_about(&self, width: f64) -> Box2 {
        let window = Box2::from_points(
            self.nodes
                .iter()
                .flat_map(|n| [n.t - 2.0 * width, n.t + 2.0 * width].map(|t| self.uv(n.s, t))),
        );
        self.gap.surface.domain(window.expanded(width)).range
    }

    /// Widens the part the crest explains on each side by [`SPREAD_FACTOR`], at most [`SPREAD_STRIPS`] times, while the
    /// strip beside it that this adds is proven to hold nothing but what the band says, along the whole crest: the gap
    /// above the band over it, or rising away from the crest where a stretch of the crest lies below the band
    /// ([`Crest::above`]); while the strip reaches into the range across in which the crest was sought; and while the
    /// part explained is slender against the length of the crest ([`SPREAD_SLENDER`]).
    ///
    /// The wider the part, the farther apart the surfaces are at its rim, and the larger the pieces at which the
    /// search beside it parts them: beside the ribbon alone, where the gap is 64 τ, the search halved along the whole
    /// touch down to pieces as small as their distance from the crest.
    ///
    /// # Cost
    /// Per side at most [`SPREAD_CERTIFICATES`] ribbons with their certificates per step of the crest and two per
    /// strip; mostly one per strip.
    fn spread(&mut self) {
        let steps = self.nodes.len() - 1;
        // The length of the crest in space, along the chords of its nodes, and the speed across at its middle.
        let points: Vec<Vec3> = self
            .nodes
            .iter()
            .map(|n| {
                let uv = self.uv(n.s, n.t);
                self.gap.surface.eval(uv.x, uv.y)
            })
            .collect();
        let length: f64 = points.windows(2).map(|w| w[0].dist(w[1])).sum();
        let middle = self.nodes[steps / 2];
        let at = self.uv(middle.s, middle.t);
        let d = self.gap.surface.derivatives(at.x, at.y, 1);
        let speed = d.along(self.across).at(1).length();
        for side in 0..2 {
            let direction = if side == 0 { -1.0 } else { 1.0 };
            let left = Cell::new(SPREAD_CERTIFICATES * steps + 2 * SPREAD_STRIPS);
            for _ in 0..SPREAD_STRIPS {
                let (lo, hi) = self.range();
                // Beyond the range across nothing is asked of the crest.
                let asked = self.nodes.iter().any(|n| {
                    let rim = n.t + direction * self.reach_within(side, n.s, n.s);
                    compare_exact(
                        rim,
                        self.limits.0,
                        "the rim of what a crest explains against the range across",
                    ) == Ordering::Greater
                        && compare_exact(
                            rim,
                            self.limits.1,
                            "the rim of what a crest explains against the range across",
                        ) == Ordering::Less
                });
                let slender = compare_exact(
                    self.reach_about(side, lo, hi) * speed * SPREAD_SLENDER,
                    length,
                    "the reach of what a crest explains against the share of its length up to which a strip is \
                     asked for, a choice of the search",
                ) == Ordering::Less;
                if !asked || !slender {
                    break;
                }
                let domain = self.domain_about(SPREAD_FACTOR * self.reach_about(side, lo, hi));
                // Over the whole crest at once; where that is not proven, the step at the middle of the crest first:
                // where that is not proven either, the strip is not, and nothing else is asked of it.
                let probe = (self.nodes[steps / 2].s, self.nodes[steps / 2 + 1].s);
                let proven = self.above((lo, hi), side, &domain, (None, &left))
                    || (self.above(probe, side, &domain, (Some(0), &left))
                        && self.above((lo, hi), side, &domain, (Some(SPREAD_HALVINGS), &left)));
                if !proven {
                    break;
                }
                self.reach[side] *= SPREAD_FACTOR;
            }
        }
    }

    /// True if the strip beside the crest along [a, b], on the side `direction` (−1 below the crest in the parameter
    /// across, 1 above it), from `inner` to `outer` from the crest across, holds nothing but what the band says, as far
    /// as P reaches within `domain`. By the certificate of the gap over a ribbon that holds the strip:
    ///
    /// - the gap is above the band over it ([`Proof::least`], less what the certificate misses of the gap): the
    ///   surfaces are apart there; or
    /// - with `halvings` given and [a, b] within one step of the crest, the gap rises away from the crest over it,
    ///   ∂ₜ g̃ having the sign of the side: on every line across the gap then crosses zero in the strip at most once,
    ///   the crossing of a stretch of the crest below the band, whose branches run beside the crest there; with what
    ///   the certificate misses of the gap at most [`STRIP_MISSED`] of the tolerance; or
    /// - with `halvings` given, over both parts of [a, b], cut at the node of the crest nearest to its middle, or,
    ///   within one step of the crest, at its middle, at most `halvings` times.
    ///
    /// `left` is the number of certificates still to be taken: each takes one, and with none left nothing is proven.
    ///
    /// # Cost
    /// A ribbon and its certificate, and those of the parts where it does not decide.
    fn above(
        &self,
        (a, b): (f64, f64),
        side: usize,
        domain: &Box2,
        (halvings, left): (Option<usize>, &Cell<usize>),
    ) -> bool {
        if left.get() == 0 {
            return false;
        }
        let direction = if side == 0 { -1.0 } else { 1.0 };
        // From the rim of what the crest explains over the part, the nearest to the crest, to the far rim of what the
        // strip adds, the farthest.
        let strip = (
            self.reach_within(side, a, b),
            SPREAD_FACTOR * self.reach_about(side, a, b),
        );
        left.set(left.get() - 1);
        let middle = a + (b - a) / 2.0;
        // Where the part is cut: at the node nearest to its middle, or within a step at the middle while halvings
        // are left.
        let inside = |n: &&Node| {
            compare_exact(n.s, a, "a node of a crest against the start of a part of a strip") == Ordering::Greater
                && compare_exact(n.s, b, "a node of a crest against the end of a part of a strip") == Ordering::Less
        };
        let node = || {
            self.nodes.iter().filter(inside).min_by(|x, y| {
                compare_exact(
                    (x.s - middle).abs(),
                    (y.s - middle).abs(),
                    "the distances of two nodes from the middle of a part, the nearer of which cuts it; on a tie the \
                     first",
                )
            })
        };
        let node = node();
        let cut = halvings.and_then(|halvings| match node {
            Some(node) => Some((node.s, halvings)),
            None => (halvings > 0).then(|| (middle, halvings - 1)),
        });
        // The rise alone proves only a part within one step of the crest.
        let last = halvings.is_some() && node.is_none();
        let proven = match self.strip((a, b), direction, strip, domain) {
            // Nothing of the strip lies on P there.
            None => true,
            Some(None) => false,
            Some(Some(ribbon)) => self
                .gap
                .enclosure(&ribbon, self.foot_near(middle))
                .is_some_and(|enclosure| {
                    let missed = enclosure.missed.over_whole();
                    let floor = Range::point(enclosure.certificate.proof().least())
                        .minus(Range::point(missed))
                        .lo();
                    let apart = compare_exact(
                        floor,
                        self.tol,
                        "a certified lower bound of the gap over a strip against the band: the bound is the decision",
                    ) == Ordering::Greater;
                    apart
                        || (last
                            && compare_exact(
                                missed,
                                STRIP_MISSED * self.tol,
                                "a certified bound of what a certificate misses of the gap against the share of the \
                                 tolerance it may: the bound is the decision",
                            ) != Ordering::Greater
                            && {
                                let slope = enclosure.certificate.across(0, 1);
                                let away = if sign_of_bound(direction) == Ordering::Greater {
                                    slope.lo()
                                } else {
                                    slope.hi()
                                };
                                sign_of_bound(direction * away) == Ordering::Greater
                            })
                }),
        };
        proven
            || cut.is_some_and(|(at, halvings)| {
                self.above((a, at), side, domain, (Some(halvings), left))
                    && self.above((at, b), side, domain, (Some(halvings), left))
            })
    }

    /// A ribbon that holds the strip beside the crest along [a, b] on the side `direction`, from `inner` to `outer`
    /// from the crest across: about the chord of the crest moved across, as wide as the strip and as the crest
    /// leaves its chord over [a, b]. Cut to `domain` across, where P ends: nothing at all (the outer `None`) where the
    /// whole strip lies beyond it. The inner `None` where P has no bounds of its derivatives over the ribbon.
    fn strip(
        &self,
        (a, b): (f64, f64),
        direction: f64,
        (inner, outer): (f64, f64),
        domain: &Box2,
    ) -> Option<Option<Ribbon>> {
        let half = (b - a) / 2.0;
        let (ta, tb) = (self.place(a).0, self.place(b).0);
        // How far the crest leaves its chord, at the quarters of [a, b] and at the nodes within: nothing at its ends.
        let inside = |n: &&Node| {
            compare_exact(n.s, a, "a node of a crest against the start of a part of a strip") == Ordering::Greater
                && compare_exact(n.s, b, "a node of a crest against the end of a part of a strip") == Ordering::Less
        };
        let quarters = [1.0, 2.0, 3.0].map(|k| a + half * k / 2.0);
        let mut bow = (0.0, 0.0);
        for s in quarters
            .into_iter()
            .chain(self.nodes.iter().filter(inside).map(|n| n.s))
        {
            let leaves = self.place(s).0 - (ta + (tb - ta) * (s - a) / (b - a));
            bow = (
                smaller_exact(
                    bow.0,
                    leaves,
                    "what a crest leaves its chord by, the least of which bounds it",
                ),
                larger_exact(
                    bow.1,
                    leaves,
                    "what a crest leaves its chord by, the largest of which bounds it",
                ),
            );
        }
        let slack = CREST_ACCURACY * self.zone;
        // The strip against the chord: from its side nearer to the crest to its far side, cut where P ends.
        let across = self.across.index();
        let (lo, hi) = (domain.min.component(across), domain.max.component(across));
        let (from, to) = if sign_of_bound(direction) == Ordering::Greater {
            let far = smaller_exact(
                outer + bow.1 + slack,
                hi - larger_exact(
                    ta,
                    tb,
                    "the ends of a chord, the higher of which reaches the end of the surface first",
                ),
                "the far side of a strip and the end of the surface, the nearer of which bounds the strip",
            );
            (inner + bow.0 - slack, far)
        } else {
            let far = larger_exact(
                -outer + bow.0 - slack,
                lo - smaller_exact(
                    ta,
                    tb,
                    "the ends of a chord, the lower of which reaches the end of the surface first",
                ),
                "the far side of a strip and the end of the surface, the nearer of which bounds the strip",
            );
            (far, -inner + bow.1 + slack)
        };
        if compare_exact(
            from,
            to,
            "the sides of a strip cut to the surface: none of it is left where they pass",
        ) != Ordering::Less
        {
            return None;
        }
        let centre = self.uv(a + half, ta + (tb - ta) / 2.0 + from + (to - from) / 2.0);
        let along = self.uv(half, (tb - ta) / 2.0);
        let wide = self.uv(0.0, (to - from) / 2.0);
        let reach = Vec2::new(along.x.abs() + wide.x.abs(), along.y.abs() + wide.y.abs());
        // Along, the strip lies in the range of the crest; across, it was cut to the surface.
        let inside = domain.expanded(slack).contains(centre - reach) && domain.expanded(slack).contains(centre + reach);
        Some(
            inside
                .then(|| Ribbon::of(self.gap.surface, centre, along, wide))
                .flatten(),
        )
    }

    /// True if the crest comes round once along a periodic direction of P: its range is one period, and its end is its
    /// start.
    pub(crate) fn is_closed(&self) -> bool {
        self.closed
    }

    /// The parameter of P across the crest; the other runs along it.
    pub(crate) fn across(&self) -> ParameterAxis {
        self.across
    }

    /// Per parameter of P its period where the crest was followed without bounds in it.
    pub(crate) fn periods(&self) -> [Option<f64>; 2] {
        self.periods
    }

    /// The range of the places across of the crest over [a, b] along it: the hull of the cubic through its nodes at
    /// both ends, at the nodes between and at the middles between those.
    fn places(&self, a: f64, b: f64) -> (f64, f64) {
        let inside = |n: &&Node| {
            compare_exact(n.s, a, "a node of a crest against the start of a range along it") == Ordering::Greater
                && compare_exact(n.s, b, "a node of a crest against the end of a range along it") == Ordering::Less
        };
        let mut stops = vec![a];
        stops.extend(self.nodes.iter().filter(inside).map(|n| n.s));
        stops.push(b);
        let mut hull = (f64::INFINITY, f64::NEG_INFINITY);
        let mut take = |s: f64| {
            let t = self.place(s).0;
            hull = (
                smaller_exact(hull.0, t, "places of a crest, the least of which bounds them"),
                larger_exact(hull.1, t, "places of a crest, the largest of which bounds them"),
            );
        };
        for pair in stops.windows(2) {
            take(pair[0]);
            take(pair[0] + (pair[1] - pair[0]) / 2.0);
        }
        take(b);
        hull
    }

    /// The rectangle of the parameter plane of P that holds the part of the ribbon the crest explains over the stretch
    /// [a, b] along it ([`Crest::explains`]), at the turn of a periodic direction at which the crest was followed:
    /// along the stretch, across from the least place of the crest less its reach below to the largest plus its reach
    /// above. The hull of that part, not the part: a rectangle in it need not be explained.
    ///
    /// # Preconditions
    /// a ≤ b, both in the range of the crest.
    ///
    /// # Cost
    /// The cubic through the nodes at the nodes of the stretch, at least three evaluations.
    pub(crate) fn explained_over(&self, a: f64, b: f64) -> Box2 {
        let (least, largest) = self.places(a, b);
        Box2::from_points([
            self.uv(a, least - self.reach_about(0, a, b)),
            self.uv(b, largest + self.reach_about(1, a, b)),
        ])
    }

    /// True if the rectangle `piece` of the parameter plane of P lies in the part that the band of the crest explains:
    /// along within the range the crest was followed over, and beyond its ends by less than the least size of a
    /// feature; across within the reach of that part from the crest, the part of the ribbon every certificate covers
    /// and the strips beside it ([`Crest::spread`]). There the surfaces meet only as the band of the crest says.
    ///
    /// # Cost
    /// The cubic through the nodes at the nodes the rectangle reaches along, at least three evaluations.
    pub(crate) fn explains(&self, piece: Box2) -> bool {
        // In a periodic direction the crest was followed without bounds: the rectangle counts at every turn of it.
        turns(self.periods).any(|shift| self.explains_as_given(Box2::new(piece.min + shift, piece.max + shift)))
    }

    /// [`Crest::explains`] for the rectangle at the turn of the periodic directions it is given at.
    fn explains_as_given(&self, piece: Box2) -> bool {
        let along = self.across.other().index();
        let (a, b) = (piece.min.component(along), piece.max.component(along));
        let (lo, hi) = self.range();
        if compare_exact(
            a,
            lo - self.margin[0],
            "a rectangle against the start of what a crest explains along it",
        ) == Ordering::Less
            || compare_exact(
                b,
                hi + self.margin[1],
                "a rectangle against the end of what a crest explains along it",
            ) == Ordering::Greater
        {
            return false;
        }
        // Beyond an end, within its margin, the crest is where it ends.
        let within = |s: f64| {
            clamp_exact(
                s,
                lo,
                hi,
                "a parameter along a crest held to its range, whose ends are the bounds",
            )
        };
        let (a, b) = (within(a), within(b));
        let (least, largest) = self.places(a, b);
        let across = self.across.index();
        compare_exact(
            piece.min.component(across),
            largest - self.reach_within(0, a, b),
            "the lower side of a rectangle against the side of the part a crest explains",
        ) != Ordering::Less
            && compare_exact(
                piece.max.component(across),
                least + self.reach_within(1, a, b),
                "the upper side of a rectangle against the side of the part a crest explains",
            ) != Ordering::Greater
    }

    /// True if the point `uv` of the parameter plane of P lies in the part of the ribbon the band of the crest
    /// explains ([`Crest::explains`]).
    pub(crate) fn explains_point(&self, uv: Vec2) -> bool {
        self.explains(Box2::new(uv, uv))
    }

    /// Where the point `uv` of the parameter plane of P lies against the crest, where it lies in the part of the
    /// ribbon the crest explains: its parameter along the crest, at the turn of a periodic direction at which the
    /// crest was followed, and whether it lies on the side of the growing parameter across. Empty elsewhere.
    ///
    /// # Cost
    /// That of [`Crest::explains`] per turn, at most nine.
    pub(crate) fn locate(&self, uv: Vec2) -> Option<(f64, bool)> {
        let (along, across) = (self.across.other().index(), self.across.index());
        turns(self.periods)
            .map(|shift| uv + shift)
            .find(|&at| self.explains_as_given(Box2::new(at, at)))
            .map(|at| {
                let s = at.component(along);
                let above = compare_exact(
                    at.component(across),
                    self.place(s).0,
                    "a place across against the crest, for the side it lies on; on the crest the lower side",
                ) == Ordering::Greater;
                (s, above)
            })
    }

    /// The crest as a curve in the parameter plane of P, with the parameter along it as its parameter over
    /// [`Crest::range`]: the quintic spline through the places and slopes of its nodes, joined C2 as every curve of
    /// the geometry is ([`Pieces::interpolating`]); empty where the nodes lie too close for a spline.
    ///
    /// Where the crest meets a rim of the range it has a corner, which the spline rounds, and may pass the rim there
    /// ([`Crest::curve_over`] gives a curve of a stretch within the range).
    ///
    /// # Cost
    /// O(nodes): a tridiagonal system per coordinate; a few allocations.
    fn spline(&self) -> Option<PCurve> {
        self.spline_through(&self.nodes)
    }

    /// The spline of [`Crest::spline`] through the points `nodes` of the crest, over the range from the first to the
    /// last of them; empty for fewer than two, or where they lie too close for a spline.
    ///
    /// Of points that lie within the tolerance τ of each other on P, in space, the spline passes through one: they are
    /// the same point. A point within τ of the one taken before it is left out, and of the last two the one before
    /// the last; the first and the last are always taken, so the spline runs over the whole range. Through both, the
    /// spline would take the rounding of their places over the short span between them for its curvature: it is C3,
    /// and its third derivative there, of the order of that rounding over the cube of the span, sets the second
    /// derivatives of the spans beside it.
    ///
    /// # Preconditions
    /// The points ascend in their parameter along the crest.
    ///
    /// # Cost
    /// O(points): an evaluation of P per point and a tridiagonal system per coordinate; a few allocations.
    fn spline_through(&self, nodes: &[Node]) -> Option<PCurve> {
        if nodes.len() < 2 {
            return None;
        }
        let point = |n: &Node| {
            let uv = self.uv(n.s, n.t);
            self.gap.surface.eval(uv.x, uv.y)
        };
        let last = nodes.len() - 1;
        let mut taken: Vec<(Node, Vec3)> = vec![(nodes[0], point(&nodes[0]))];
        for node in &nodes[1..last] {
            let p = point(node);
            if !p.coincides(taken[taken.len() - 1].1, self.tol) {
                taken.push((*node, p));
            }
        }
        let end = point(&nodes[last]);
        if taken.len() > 1 && end.coincides(taken[taken.len() - 1].1, self.tol) {
            taken.pop();
        }
        taken.push((nodes[last], end));
        let nodes: Vec<Node> = taken.into_iter().map(|(node, _)| node).collect();
        let stops: Vec<f64> = nodes.iter().map(|n| n.s).collect();
        let values: Vec<Vec2> = nodes.iter().map(|n| self.uv(n.s, n.t)).collect();
        let rates: Vec<Vec2> = nodes.iter().map(|n| self.uv(1.0, n.turn)).collect();
        let (points, _) = Pieces::interpolating_bezier(&stops, &values, &rates, SplineEnds::Open([None, None])).ok()?;
        let curve = NurbsCurve2::from_c2_quintics(&stops, &points, None).ok()?;
        Some(PCurve::Nurbs2(Arc::new(curve)))
    }

    /// The measured node at this parameter, or a new minimum between nodes. At the limit of
    /// the other Surface a new projection can round beyond its range even from the measured foot.
    ///
    /// # Preconditions
    /// `s` is in the range of the crest.
    ///
    /// # Cost
    /// One binary search and, between nodes, a solve across the crest.
    fn node_at(&self, s: f64) -> Option<Node> {
        match self
            .nodes
            .binary_search_by(|n| compare_exact(n.s, s, "only the stored parameter identifies its node"))
        {
            Ok(i) => Some(self.nodes[i]),
            Err(_) => self.valley(s).map(|v| Node::at(s, &v)),
        }
    }

    /// The curve of the crest along the stretch [s0, s1] of it, within the range across the crest was followed in.
    /// The crest is asked at both ends of the stretch, at its nodes between them and at the points between those
    /// nodes at which it was measured ([`Crest::between`]):
    ///
    /// - At all of them held at the same rim of the range, or within [`CREST_ACCURACY`] of the zone of its touch of
    ///   it: that rim, a parameter line of P. The crest runs along the rim and beside it by less than it is known
    ///   to.
    /// - Else, held at a rim at none of them: the spline through the nodes ([`Crest::spline`]), the curve of a crest
    ///   inside the range. It may come to a rim, and end there.
    /// - Else nothing: the crest runs along a rim over a part of the stretch and inside the range over the rest,
    ///   and the spline that rounds its corner between them may pass the rim.
    ///
    /// # Preconditions
    /// s0 < s1, both in the range of the crest.
    ///
    /// # Cost
    /// Two points of the crest; that of [`Crest::spline`] where the stretch does not run along a rim.
    pub(crate) fn curve_over(&self, s0: f64, s1: f64) -> Option<CrestCurve> {
        let zone = |across: f64| sqrt(2.0 * self.tol / across);
        let within = |n: &&Node| {
            compare_exact(n.s, s0, "a point of a crest against the start of a stretch") == Ordering::Greater
                && compare_exact(n.s, s1, "a point of a crest against the end of a stretch") == Ordering::Less
        };
        let ends = [s0, s1].map(|s| self.node_at(s).map(|n| (n.t, n.across, n.held)));
        let [Some(first), Some(last)] = ends else {
            return None;
        };
        let points: Vec<(f64, f64, Held)> = [first, last]
            .into_iter()
            .chain(
                self.nodes
                    .iter()
                    .chain(&self.between)
                    .filter(within)
                    .map(|n| (n.t, n.across, n.held)),
            )
            .collect();
        // At a rim: held there, or free within the accuracy of the crest of it.
        let at_rim = |limit: f64, side: Held| {
            limit.is_finite()
                && points.iter().all(|&(t, across, held)| {
                    held == side
                        || (held == Held::Free
                            && compare_exact(
                                (t - limit).abs(),
                                CREST_ACCURACY * zone(across),
                                "the distance of a point of a crest from a rim against the accuracy of the crest, \
                                 within which the crest runs along the rim",
                            ) != Ordering::Greater)
                })
        };
        if let Some((limit, _)) = [(self.limits.0, Held::Lower), (self.limits.1, Held::Upper)]
            .into_iter()
            .find(|&(limit, side)| at_rim(limit, side))
        {
            return Some(CrestCurve::Rim(limit));
        }
        points
            .iter()
            .all(|&(_, _, held)| held == Held::Free)
            .then(|| self.spline())
            .flatten()
            .map(CrestCurve::Spline)
    }

    /// The curves of the crest along the stretch [s0, s1] of it, piece by piece in the order of the parameter along
    /// it, each with its range: the one curve of [`Crest::curve_over`] where the stretch has one. Else the crest runs
    /// along a rim of the range over a part of the stretch and inside the range over the rest: the stretch is cut
    /// where the crest comes to the rim or leaves it, and a piece along which it is held is that rim, a piece along
    /// which it is free the spline through the points of that piece alone, from one cut to the next
    /// ([`Crest::spline_through`]). Empty where a piece has no curve. The spline of a free piece, which ends on the
    /// rim at the slope the crest arrives with, stays on the side of the rim the crest is on.
    ///
    /// A cut lies between two points of the stretch next to each other of which one is held and the other free: the
    /// place up to which the crest is free, by halving down to the resolution of the parameter. There the free crest
    /// lies on the rim within what it moves by over that resolution. Of the points of a free piece between its ends,
    /// those within [`CREST_ACCURACY`] of the zone of the touch of the rim of a cut are left out: the crest does not
    /// tell them from that rim.
    ///
    /// # Preconditions
    /// s0 < s1, both in the range of the crest.
    ///
    /// # Cost
    /// That of [`Crest::curve_over`]; where the stretch has no one curve, per cut about fifty points of the crest and
    /// per free piece a spline.
    pub(crate) fn curves_over(&self, s0: f64, s1: f64) -> Vec<(f64, f64, CrestCurve)> {
        if let Some(curve) = self.curve_over(s0, s1) {
            return vec![(s0, s1, curve)];
        }
        let at = |s| self.node_at(s);
        let (Some(first), Some(last)) = (at(s0), at(s1)) else {
            return Vec::new();
        };
        let mut inner: Vec<Node> = self
            .nodes
            .iter()
            .chain(&self.between)
            .filter(|n| {
                compare_exact(n.s, s0, "a point of a crest against the start of a stretch") == Ordering::Greater
                    && compare_exact(n.s, s1, "a point of a crest against the end of a stretch") == Ordering::Less
            })
            .copied()
            .collect();
        inner.sort_by(|a, b| compare_exact(a.s, b.s, "parameters along a crest, in their order"));
        let mut points = vec![first];
        points.extend(inner);
        points.push(last);
        let limit = |held: Held| match held {
            Held::Lower => Some(self.limits.0),
            Held::Upper => Some(self.limits.1),
            Held::Free => None,
        };
        // The pieces: runs of points held alike, each from the cut before it to the cut after it, with the rims its
        // cuts lie on.
        let mut pieces: Vec<(Vec<Node>, [Option<f64>; 2])> = Vec::new();
        let (mut run, mut from) = (vec![points[0]], None);
        for pair in points.windows(2) {
            let (before, after) = (pair[0], pair[1]);
            if before.held == after.held {
                run.push(after);
                continue;
            }
            // The cut: the crest is held as `before` up to `lo` and as `after` from `hi` on.
            let (mut lo, mut hi) = (before, after);
            while !same_parameter(lo.s, hi.s) {
                let Some(middle) = at(lo.s + (hi.s - lo.s) / 2.0) else {
                    return Vec::new();
                };
                if middle.held == before.held {
                    lo = middle;
                } else if middle.held == after.held {
                    hi = middle;
                } else {
                    // From one rim to the other between two points next to each other: no crest of a range.
                    return Vec::new();
                }
            }
            // One place for both pieces: that of the free side, which is the point of the rim within the resolution.
            let cut = if before.held == Held::Free { lo.s } else { hi.s };
            let rim = limit(before.held).or(limit(after.held));
            run.push(Node { s: cut, ..lo });
            pieces.push((
                std::mem::replace(&mut run, vec![Node { s: cut, ..hi }, after]),
                [from, rim],
            ));
            from = rim;
        }
        pieces.push((run, [from, None]));
        let zone = |across: f64| sqrt(2.0 * self.tol / across);
        let mut curves = Vec::with_capacity(pieces.len());
        for (piece, cuts) in pieces {
            let (first, last) = (piece[0], piece[piece.len() - 1]);
            // Between the ends of a free piece its points, but those the crest does not tell from the rim of a cut:
            // within its accuracy of that rim they say nothing the cut does not, and a point a rounding beside a cut
            // leaves a piece of the spline too short to be a curve. A point within the tolerance of an end is that end
            // ([`Crest::spline_through`]).
            let at_cut = |n: &Node| {
                cuts.iter().flatten().any(|&rim| {
                    compare_exact(
                        (n.t - rim).abs(),
                        CREST_ACCURACY * zone(n.across),
                        "the distance of a point of a crest from a rim against the accuracy of the crest, within \
                         which the crest runs along the rim",
                    ) != Ordering::Greater
                })
            };
            let mut nodes = vec![first];
            nodes.extend(
                piece[1..piece.len() - 1]
                    .iter()
                    .filter(|n| !(first.held == Held::Free && at_cut(n)))
                    .copied(),
            );
            if same_parameter(first.s, last.s) {
                // A piece without a length: the crest touches the rim in a point of the stretch.
                continue;
            }
            nodes.push(last);
            let curve = match limit(first.held) {
                Some(rim) => CrestCurve::Rim(rim),
                None => match self.spline_through(&nodes) {
                    Some(spline) => CrestCurve::Spline(spline),
                    None => return Vec::new(),
                },
            };
            curves.push((first.s, last.s, curve));
        }
        curves
    }

    /// The stretches of the range of the crest between the parts `parts` of its band over which the least gap lies
    /// below the band: there P cuts through the other surface on both sides of the crest.
    ///
    /// # Cost
    /// One point of the crest per stretch between two parts.
    pub(crate) fn below(&self, parts: &[CrestPart]) -> Vec<(f64, f64)> {
        let (lo, hi) = self.range();
        let mut ends = vec![lo];
        for part in parts {
            let (a, b) = part.extent();
            ends.extend([a, b]);
        }
        ends.push(hi);
        ends.chunks(2)
            .map(|c| (c[0], c[1]))
            .filter(|&(a, b)| {
                compare_exact(a, b, "the ends of a stretch between two parts of a band") == Ordering::Less
            })
            .filter(|&(a, b)| {
                self.valley(a + (b - a) / 2.0)
                    .is_some_and(|v| sign_of_bound(v.gap) == Ordering::Less)
            })
            .collect()
    }

    /// True if the crest lies on a rim of the range across at `s`: held there ([`Held`]), or free with its place on
    /// the rim within the resolution of the parameter. On the side of that rim the range has nothing of the touch.
    ///
    /// # Cost
    /// A point of the crest.
    pub(crate) fn on_rim_at(&self, s: f64) -> bool {
        self.valley(s).is_some_and(|v| {
            v.held != Held::Free || same_parameter(v.t, self.limits.0) || same_parameter(v.t, self.limits.1)
        })
    }

    /// The points of the parameter plane of P on the line across at `s`, on each side of the crest at most one, at
    /// which the gap vanishes within what the crest explains, where the least gap is negative there: between the crest
    /// and the rim of the ribbon or of the part the crest explains on that side, the farther, or the end of the domain
    /// of P where that reaches beyond it. None on a side where the gap is not positive at that rim, or has no value
    /// on the way (the other surface ends there): the surfaces then cross beyond what the crest explains, or not on
    /// P, or before the other surface ends within the step that lost it ([`Crest::arms`] tells which).
    ///
    /// The place where the gap turns positive is sought outward from the crest, the distance from it doubled from the
    /// half width of the ribbon, each foot on the other surface sought from the one before: from the foot of the
    /// crest alone, a point far across has none that Newton finds.
    ///
    /// # Cost
    /// A point of the crest; per side a jet of the gap per doubling and a root search across, a few jets more.
    pub(crate) fn crossings(&self, s: f64) -> Vec<Vec2> {
        let Some(valley) = self.valley(s) else {
            return Vec::new();
        };
        if sign_of_bound(valley.gap) != Ordering::Less {
            return Vec::new();
        }
        let across = self.across.index();
        // Per side as far as the crest explains, and at least to the rim of the ribbon.
        let reach = [0, 1].map(|side| {
            larger_exact(
                self.reach_about(side, s, s),
                self.width,
                "the reach a crest explains and the half width of its ribbon, the larger of which is searched",
            )
        });
        let domain = self.domain_about(larger_exact(
            reach[0],
            reach[1],
            "the reaches of a crest on both sides, the larger of which the domain is asked for",
        ));
        let (lo, hi) = (domain.min.component(across), domain.max.component(across));
        let mut crossings = Vec::new();
        for (side, direction, beyond) in [(0, -1.0, Held::Lower), (1, 1.0, Held::Upper)] {
            // Held at the rim of the range on this side: what lies beyond is none of the range.
            if valley.held == beyond {
                continue;
            }
            // The rim on this side: of what the crest explains, or the end of the domain before it.
            let rim = if side == 0 {
                larger_exact(
                    valley.t - reach[0],
                    lo,
                    "a rim of what a crest explains and the end of the domain",
                )
            } else {
                smaller_exact(
                    valley.t + reach[1],
                    hi,
                    "a rim of what a crest explains and the end of the domain",
                )
            };
            // Outward from the crest, where the gap is negative, to the first place where it is positive.
            let (mut below, mut foot) = (valley.t, valley.foot);
            let mut step = self.width;
            let bracket = loop {
                let t = if side == 0 {
                    larger_exact(
                        valley.t - step,
                        rim,
                        "a place across and the rim, the nearer of which is asked",
                    )
                } else {
                    smaller_exact(
                        valley.t + step,
                        rim,
                        "a place across and the rim, the nearer of which is asked",
                    )
                };
                let Some(jet) = self.gap.jet(self.uv(s, t), foot) else {
                    break None;
                };
                if sign_of_bound(jet.value) == Ordering::Greater {
                    break Some((below, t, foot));
                }
                let at_rim = compare_exact(
                    t,
                    rim,
                    "a place across against the rim it was held to: the same value there",
                ) == Ordering::Equal;
                if at_rim {
                    break None;
                }
                (below, foot) = (t, jet.foot);
                step *= 2.0;
            };
            let Some((below, above, foot)) = bracket else {
                continue;
            };
            let value = |t: f64| {
                self.gap
                    .jet(self.uv(s, t), foot)
                    .map_or((f64::NAN, f64::NAN), |jet| (jet.value, jet.first.component(across)))
            };
            let (a, b) = if sign_of_bound(direction) == Ordering::Greater {
                (below, above)
            } else {
                (above, below)
            };
            if let Ok(t) = Roots::find_in(value, a, b, PROJECTION_TARGET) {
                crossings.push(self.uv(s, t));
            }
        }
        crossings
    }

    /// The places on the line across at `s` at which the arms of the branches beside the crest pass, at most one on
    /// each side, where the least gap is negative there: where the gap vanishes ([`Crest::crossings`]), and on a side
    /// where that finds no place, where the gap vanishes by its second order at the crest, √(2 |g| / ∂ₜₜ g) beside it.
    /// The other surface may end within the first step of that search, the half width of the ribbon, before the arm or
    /// beyond it, and the search does not tell which; the place by the second order does, but for the third order of
    /// the gap. A side has none where the domain of P ends before that place, and none where the crest is held at the
    /// rim of the range on that side. Whether a place lies in the ranges of both surfaces is left to the caller. Empty
    /// where the least gap is not negative at `s` or the point of the crest is lost.
    ///
    /// # Cost
    /// That of [`Crest::crossings`], and a point of the crest.
    pub(crate) fn arms(&self, s: f64) -> Option<Vec<Vec2>> {
        let valley = self.valley(s).filter(|v| sign_of_bound(v.gap) == Ordering::Less)?;
        let (across, domain) = (self.across.index(), self.domain_about(self.width));
        let beside = second_order_reach(valley.across, valley.gap.abs());
        let mut arms = self.crossings(s);
        for (t, side, rim) in [
            (valley.t - beside, Ordering::Less, Held::Lower),
            (valley.t + beside, Ordering::Greater, Held::Upper),
        ] {
            let found = arms.iter().any(|uv| {
                compare_exact(
                    uv.component(across),
                    valley.t,
                    "a crossing beside a crest against the crest on the same line across, for its side",
                ) == side
            });
            let arm = self.uv(s, t);
            if !found && valley.held != rim && domain.contains(arm) {
                arms.push(arm);
            }
        }
        Some(arms)
    }

    /// The zone of the turn in the point of the crest at `s` as the values of the least gap show it: the stretch about
    /// `s` over which that gap lies within the tolerance of zero, where it lies below the band beyond the one end of
    /// the stretch and above it beyond the other. Empty where the gap lies beyond the band at `s` itself, where it does
    /// not leave the band on both sides as far as the crest was followed, where it leaves it with one sign on both (the
    /// surfaces touch there, or two branches cross), and where a point of the crest is lost.
    ///
    /// The zone is that of a [`CrestPart::Turn`], for a crest whose band is not decided ([`Crest::band`]): measured,
    /// not proven. On each side the first node of the crest beyond the band brackets the border, so a gap that leaves
    /// the band and comes back between two nodes is not seen, and nothing is said of the rest of the ribbon.
    ///
    /// # Preconditions
    /// `s` lies in the range of the crest.
    ///
    /// # Cost
    /// O(nodes), and per side a root search along the crest, each value a point of the crest by Newton across.
    pub(crate) fn turn_about(&self, s: f64) -> Option<MeasuredTurn> {
        if classify(self.valley(s)?.gap, self.tol) != Comparison::Within {
            return None;
        }
        // The border of the band between the last node within it from `s` on, or `s` itself, and the first beyond it,
        // with the side of the band on which the gap leaves it.
        let border = |nodes: &mut dyn Iterator<Item = &Node>| {
            let mut inside = s;
            for node in nodes {
                let side = classify(node.gap, self.tol);
                let bound = match side {
                    Comparison::Within => {
                        inside = node.s;
                        continue;
                    }
                    Comparison::Less => -self.tol,
                    Comparison::Greater => self.tol,
                };
                let past_bound = |s: f64| self.valley(s).map(|v| (v.gap - bound, v.slope));
                let from = smaller_exact(
                    inside,
                    node.s,
                    "two places of a crest, the first of which starts a bracket",
                );
                let to = larger_exact(
                    inside,
                    node.s,
                    "two places of a crest, the last of which ends a bracket",
                );
                let (at_from, at_to) = (past_bound(from)?, past_bound(to)?);
                // Within the rounding of the gap the node beyond the band is the border itself.
                if !Roots::brackets(at_from.0, at_to.0) {
                    return Some((node.s, side));
                }
                let lost = (f64::NAN, f64::NAN);
                let value = |s: f64| past_bound(s).unwrap_or(lost);
                let at = Roots::find_in_from(value, (from, at_from), (to, at_to), PROJECTION_TARGET).ok()?;
                return Some((at, side));
            }
            None
        };
        let at_or_before = self.nodes.partition_point(|n| {
            compare_exact(n.s, s, "nodes of a crest against a parameter along it") != Ordering::Greater
        });
        let (nodes_before, nodes_after) = self.nodes.split_at(at_or_before);
        let (start, before) = border(&mut nodes_before.iter().rev())?;
        let (end, after) = border(&mut nodes_after.iter())?;
        let rises = match (before, after) {
            (Comparison::Less, Comparison::Greater) => true,
            (Comparison::Greater, Comparison::Less) => false,
            (Comparison::Less, Comparison::Less)
            | (Comparison::Greater, Comparison::Greater)
            | (Comparison::Within, _)
            | (_, Comparison::Within) => return None,
        };
        Some(MeasuredTurn {
            zone: (start, end),
            rises,
        })
    }

    /// The points of the crest, in the parameter plane of P, at which the least gap lies within [`CREST_FAR`]
    /// tolerances of zero: where its band can have a part. For telling a crest found again from another start.
    pub(crate) fn near(&self) -> impl Iterator<Item = Vec2> + '_ {
        self.nodes
            .iter()
            .filter(|n| {
                compare_exact(
                    n.gap.abs(),
                    CREST_FAR * self.tol,
                    "the least gap at a node of a crest against the distance at which a crest ends",
                ) != Ordering::Greater
            })
            .map(|n| self.uv(n.s, n.t))
    }

    /// The range of the parameter along the crest over which it was followed.
    pub(crate) fn range(&self) -> (f64, f64) {
        (self.nodes[0].s, self.nodes[self.nodes.len() - 1].s)
    }

    /// The place across and the slope of the crest at `s`, on the cubic through the nodes about it.
    fn place(&self, s: f64) -> (f64, f64) {
        let after = self.nodes.partition_point(|n| {
            compare_exact(n.s, s, "nodes of a crest against a parameter along it") != Ordering::Greater
        });
        let k = after.clamp(1, self.nodes.len() - 1);
        let (a, b) = (self.nodes[k - 1], self.nodes[k]);
        hermite((a.s, a.t, a.turn), (b.s, b.t, b.turn), s)
    }

    /// The point of the parameter plane of P at `s` along and `t` across.
    fn uv(&self, s: f64, t: f64) -> Vec2 {
        Vec2::ZERO
            .with_component(self.across.index(), t)
            .with_component(self.across.other().index(), s)
    }

    /// The point of the crest at `s` in the parameter plane of P.
    pub(crate) fn at(&self, s: f64) -> Vec2 {
        match self.valley(s) {
            Some(v) => self.uv(s, v.t),
            None => self.uv(s, self.place(s).0),
        }
    }

    /// The point of the crest at `s` by Newton across from the cubic through its nodes.
    fn valley(&self, s: f64) -> Option<Valley> {
        self.gap.valley(
            self.across,
            s,
            self.place(s).0,
            self.limits,
            held_dip(self.tol),
            self.foot_near(s),
        )
    }

    /// The foot on the other surface of the node of the crest about `s` that follows it, or of the last: the start of
    /// the search of the foot of a point of the crest at `s`. Empty where the gap is not measured at a foot.
    fn foot_near(&self, s: f64) -> Option<Vec2> {
        let after = self.nodes.partition_point(|n| {
            compare_exact(n.s, s, "nodes of a crest against a parameter along it") == Ordering::Less
        });
        self.nodes[after.min(self.nodes.len() - 1)].foot
    }

    /// The middle line of the ribbon about the crest over [a, b]: midway between the chord of the crest and the crest
    /// at the middle, the line nearest to the crest over the part, from the cubic through the nodes held to the range
    /// across; on a rim of that range where the cubic lies on it at both ends and at the middle, within the
    /// resolution of the parameter. With it the width of that ribbon, as wide as the zones of the touch over the part
    /// ask, not as the widest zone of the crest does: over a ribbon several times too wide for its part the gap is
    /// not proven convex across (a round against the torus beside it, a fifth of the round across).
    ///
    /// # Cost
    /// Three evaluations of the cubic through the nodes, and the zones of the nodes of the part.
    fn chord(&self, a: f64, b: f64) -> Chord {
        let half = (b - a) / 2.0;
        let middle = a + half;
        // The cubic may pass a rim between a free node and one held there, by less than its accuracy; the crest it
        // stands for does not.
        let place = |s: f64| {
            clamp_exact(
                self.place(s).0,
                self.limits.0,
                self.limits.1,
                "a place of a crest held to the range across, whose rims are the bounds",
            )
        };
        let places = [place(a), place(b), place(middle)];
        let on = |limit: f64| places.iter().all(|&t| same_parameter(t, limit));
        let (rim, [ta, tb, tm]) = if on(self.limits.0) {
            (Held::Lower, [self.limits.0; 3])
        } else if on(self.limits.1) {
            (Held::Upper, [self.limits.1; 3])
        } else {
            (Held::Free, places)
        };
        let widest = self.zones_over(a, b).1;
        if self.clipped {
            // The ribbon over the part, straight along it: from the crest [`CLIPPED_ZONES`] zones to each side, cut
            // where the domain of P ends and where the range across does: what the certificate says of the least of
            // the gap over the ribbon, it says of the range, whose least gap the crest is; beyond a rim of the range
            // the gap may fall on.
            let across = self.across.index();
            let (least, largest) = self.places(a, b);
            let (least, largest) = (
                clamp_exact(
                    least,
                    self.limits.0,
                    self.limits.1,
                    "a place of a crest held to the range across",
                ),
                clamp_exact(
                    largest,
                    self.limits.0,
                    self.limits.1,
                    "a place of a crest held to the range across",
                ),
            );
            let lower = largest_exact(
                [
                    least - CLIPPED_ZONES * widest,
                    self.domain.min.component(across),
                    self.limits.0,
                ],
                f64::NEG_INFINITY,
                "the lower side of a ribbon, the end of the domain and the rim of the range, the nearest of which \
                 bounds the ribbon",
            );
            let upper = smallest_exact(
                [
                    largest + CLIPPED_ZONES * widest,
                    self.domain.max.component(across),
                    self.limits.1,
                ],
                f64::INFINITY,
                "the upper side of a ribbon, the end of the domain and the rim of the range, the nearest of which \
                 bounds the ribbon",
            );
            let (centre, width) = (lower + (upper - lower) / 2.0, (upper - lower) / 2.0);
            let slack = CREST_ACCURACY * widest;
            let within = |t: f64| {
                clamp_exact(
                    (t - centre) / width,
                    -1.0,
                    1.0,
                    "a place across a ribbon in its coordinate, whose sides are the bounds",
                )
            };
            return Chord {
                centre: self.uv(middle, centre),
                along: self.uv(half, 0.0),
                rim,
                places: (least, largest),
                width,
                crest: Some(Range::new(within(least - slack), within(largest + slack))),
            };
        }
        let centre = (tm + (ta + tb) / 2.0) / 2.0;
        let slant = (tb - ta) / 2.0;
        Chord {
            centre: self.uv(middle, centre),
            along: self.uv(half, slant),
            rim,
            places: (centre - slant.abs(), centre + slant.abs()),
            width: RIBBON_ZONES * widest,
            crest: None,
        }
    }

    /// The ribbon about the middle line `chord` of a part of the crest ([`Crest::chord`]); empty where it leaves the
    /// domain of P or P has no bounds of its derivatives over it.
    fn ribbon(&self, chord: &Chord) -> Option<Ribbon> {
        let across = self.uv(0.0, chord.width);
        let reach = Vec2::new(
            chord.along.x.abs() + across.x.abs(),
            chord.along.y.abs() + across.y.abs(),
        );
        let inside = self.domain.contains(chord.centre - reach) && self.domain.contains(chord.centre + reach);
        inside
            .then(|| Ribbon::of(self.gap.surface, chord.centre, chord.along, across))
            .flatten()
    }

    /// What the certificate of `enclosure` over the ribbon about `chord` proves of the range side of a rim, where the
    /// middle line lies on one and the gap is proven to rise from it into the range: ∂ₜ g on the whole middle line has
    /// the sign of the range side, and g is convex across the ribbon. On every line across, the least gap within the
    /// range is then the gap on the middle line itself, whatever lies beyond the rim. False elsewhere.
    fn rises_from_rim(&self, chord: &Chord, enclosure: &Enclosure) -> bool {
        let tilt = enclosure.certificate.along(0, 1);
        let rises = match chord.rim {
            Held::Free => false,
            Held::Lower => sign_of_bound(tilt.lo()) != Ordering::Less,
            Held::Upper => sign_of_bound(tilt.hi()) != Ordering::Greater,
        };
        rises && enclosure.certificate.proof().convexity().is_some()
    }

    /// True if the crest is proven free over the part of `chord`: with `reach` the most it lies from the middle line,
    /// in half widths of the ribbon, the middle line lies farther than that from both rims of the range across. The
    /// least gap of the range is then that of the surfaces, where ∂ₜ g = 0.
    fn is_free(&self, chord: &Chord, reach: f64) -> bool {
        let room = reach * chord.width;
        compare_exact(
            chord.places.0 - room,
            self.limits.0,
            "the lowest place a crest may have over a part against the lower rim of the range across",
        ) == Ordering::Greater
            && compare_exact(
                chord.places.1 + room,
                self.limits.1,
                "the highest place a crest may have over a part against the upper rim of the range across",
            ) == Ordering::Less
    }

    /// What is proven of the least gap m over the part [a, b] of the crest, see the module: above the band, below it,
    /// within it, monotone or curved.
    ///
    /// The least gap is that within the range across ([`Held`]). Where the crest is free it is the least gap of the
    /// surfaces, and where it is held at a rim it is the gap on the rim, which is not less: every lower bound of the
    /// one holds for the other, and the gap on the middle line, which lies in the range, bounds both from above. Where
    /// the middle line lies on a rim from which the gap is proven to rise into the range
    /// ([`Crest::rises_from_rim`]), the least gap is the gap on the middle line, and nothing is asked of where the
    /// surfaces have theirs beyond the rim.
    ///
    /// # Cost
    /// A ribbon and its certificate.
    fn verdict(&self, a: f64, b: f64) -> Verdict {
        let chord = self.chord(a, b);
        let Some(ribbon) = self.ribbon(&chord) else {
            return Verdict::Open;
        };
        let Some(enclosure) = self.gap.enclosure(&ribbon, self.foot_near(a + (b - a) / 2.0)) else {
            return Verdict::Open;
        };
        if let Some(at) = chord.crest {
            return self.clipped_verdict(&ribbon, &enclosure, at);
        }
        let proof = enclosure.certificate.proof();
        let on_line = enclosure.missed.on_line();
        let from_rim = self.rises_from_rim(&chord, &enclosure);
        let floor = if from_rim {
            Range::point(proof.middle.lo()).minus(Range::point(on_line)).lo()
        } else {
            // Where the ribbon does not surely hold the place of the least gap of the surfaces, nothing is proven of
            // it. It is at least the least of the function of the certificate less what that misses of the gap over
            // the ribbon, and at most that function on the middle line and what it misses there.
            let (Some(floor), Some(reach), Some(convexity)) = (proof.floor(), proof.reach(), proof.convexity()) else {
                return Verdict::Open;
            };
            let Some(missed) = enclosure.missed.below_least(reach, convexity) else {
                return Verdict::Open;
            };
            Range::point(floor).minus(Range::point(missed)).lo()
        };
        let ceiling = Range::point(proof.middle.hi()).plus(Range::point(on_line)).hi();
        // m′ is ∂ₛ g at the crest, free or held: on the middle line itself where the gap rises from a rim there.
        let slope = || {
            if from_rim {
                Some(enclosure.certificate.along(1, 0))
            } else {
                enclosure.certificate.slope(&proof)
            }
        };
        self.verdict_of(Range::new(floor, ceiling), slope, || {
            self.curvature(&chord, &ribbon, &enclosure)
        })
    }

    /// The verdict of a part of the crest from what is proven of the least gap m over it, the first that decides: the
    /// range `gap` that holds m against the band ([`Verdict::of`]), the range of m′ that `slope` gives (empty where
    /// nothing is known of it) and the sign of m″ that `curvature` gives, `Equal` where it is not proven.
    ///
    /// # Cost
    /// That of `slope` where the range does not decide, and that of `curvature` where neither does.
    fn verdict_of(
        &self,
        gap: Range,
        slope: impl FnOnce() -> Option<Range>,
        curvature: impl FnOnce() -> Ordering,
    ) -> Verdict {
        if let Some(verdict) = Verdict::of(gap, self.tol) {
            return verdict;
        }
        if slope().is_some_and(|slope| proven_sign(slope.lo(), slope.hi()) != Ordering::Equal) {
            return Verdict::Monotone;
        }
        match curvature() {
            Ordering::Equal => Verdict::Open,
            bend => Verdict::Curved(bend),
        }
    }

    /// [`Crest::verdict`] over a ribbon cut to the domain of P, across which the crest lies at `at` (in the coordinate
    /// across of the ribbon, see [`Chord`]):
    ///
    /// - the least gap is at least the least of the gap over the whole ribbon ([`Proof::least`], which holds whatever
    ///   the sign of the second derivative across), and at most the gap on the lines the crest lies on, by its
    ///   expansion across from the middle line with the enclosure of that second derivative;
    /// - it is monotone where ∂ₛ g keeps its sign over the whole ribbon: the least of functions that all rise, rises;
    /// - its curvature as for a ribbon about the crest, with the crest anywhere across.
    ///
    /// # Cost
    /// As [`Crest::verdict`], the ribbon and its certificate given.
    fn clipped_verdict(&self, ribbon: &Ribbon, enclosure: &Enclosure, at: Range) -> Verdict {
        let certificate = &enclosure.certificate;
        let proof = certificate.proof();
        let missed = Range::point(enclosure.missed.over_whole());
        let floor = Range::point(proof.least()).minus(missed).lo();
        let on_crest = proof
            .middle
            .plus(certificate.along(0, 1).times(at))
            .plus(proof.bend.times(at.times(at)).scaled(0.5));
        let ceiling = Range::point(on_crest.hi()).plus(missed).hi();
        self.verdict_of(
            Range::new(floor, ceiling),
            || Some(certificate.across(1, 0)),
            || self.clipped_curvature(ribbon, enclosure),
        )
    }

    /// The sign of m″ over a ribbon cut to the domain of P where its certificate proves it: convex by the lower bound
    /// of the Schur complement with the crest anywhere across the ribbon, concave by the upper bound of ∂ₛₛ g there,
    /// which holds the least gap at a rim too.
    fn clipped_curvature(&self, ribbon: &Ribbon, enclosure: &Enclosure) -> Ordering {
        let proof = enclosure.certificate.proof();
        let (Some(convexity), Some(bent)) = (proof.convexity(), self.gap.bent(ribbon, enclosure)) else {
            return Ordering::Equal;
        };
        enclosure.certificate.curvature_anywhere(convexity, bent)
    }

    /// The sign of m″ over the ribbon about `chord` where its certificate proves it.
    ///
    /// Where the gap rises from a rim on the middle line ([`Crest::rises_from_rim`]), m is the gap on that line and
    /// m″ = ∂ₛₛ g there. Elsewhere m″ is the Schur complement ∂ₛₛ g − (∂ₛₜ g)² / ∂ₜₜ g where the crest is free and ∂ₛₛ g
    /// where it is held at a rim, which is not less: the lower bound of the complement proves m convex either way,
    /// its upper bound proves it concave only where the crest is proven free ([`Crest::is_free`]).
    ///
    /// # Cost
    /// That of [`Gap::bent`].
    fn curvature(&self, chord: &Chord, ribbon: &Ribbon, enclosure: &Enclosure) -> Ordering {
        if chord.crest.is_some() {
            return self.clipped_curvature(ribbon, enclosure);
        }
        if self.rises_from_rim(chord, enclosure) {
            let direct = enclosure.certificate.along(2, 0);
            return proven_sign(direct.lo(), direct.hi());
        }
        let proof = enclosure.certificate.proof();
        let free = proof.reach().is_some_and(|reach| self.is_free(chord, reach));
        match self.gap.bent(ribbon, enclosure) {
            Some(bent) => match enclosure.certificate.curvature(&proof, bent) {
                Ordering::Less if !free => Ordering::Equal,
                bend => bend,
            },
            None => Ordering::Equal,
        }
    }

    /// The sign of the curvature of the least gap over the part [a, b] where it is proven, for the band.
    fn curved(&self, a: f64, b: f64) -> Ordering {
        let chord = self.chord(a, b);
        let enclosure = self.ribbon(&chord).and_then(|ribbon| {
            self.gap
                .enclosure(&ribbon, self.foot_near(a + (b - a) / 2.0))
                .map(|enclosure| (ribbon, enclosure))
        });
        match enclosure {
            Some((ribbon, enclosure)) => self.curvature(&chord, &ribbon, &enclosure),
            None => Ordering::Equal,
        }
    }

    /// The parts of the band of the surfaces along the crest, ascending, see the module.
    ///
    /// # Errors
    /// Those of [`Band::find`]: a part the levels do not decide at the least width, more parts than a band takes, or a
    /// root search that fails; and [`BandError::NotConverged`] where a point of the crest is lost.
    ///
    /// # Cost
    /// Per part of the band a ribbon and the proofs of up to three levels; per border and point a root search on the
    /// exact surfaces, each value a point of the crest by Newton across.
    pub(crate) fn band(&self) -> Result<Vec<CrestPart>, BandError> {
        let (lo, hi) = self.range();
        let magnitude = larger_exact(
            lo.abs(),
            hi.abs(),
            "magnitudes of the ends of a range, the larger of which sets its resolution",
        );
        let d = self.gap.surface.derivatives(self.at(lo).x, self.at(lo).y, 1);
        let speed = d.along(self.across.other()).at(1).length();
        let width = larger_exact(
            WIDTH_RESOLUTIONS * parameter_resolution_at(magnitude),
            MIN_FEATURE_FACTOR * self.tol / speed,
            "the least widths of a part by the resolution and by the least size of a feature, the larger of which holds",
        );
        // A point of the crest lost by Newton (it should not be, inside the range followed) reads as not a number, and
        // the band fails there.
        let lost = Valley {
            t: f64::NAN,
            gap: f64::NAN,
            slope: f64::NAN,
            bend: f64::NAN,
            across: f64::NAN,
            turn: f64::NAN,
            foot: None,
            held: Held::Free,
        };
        let g = |s: f64| {
            let v = self.valley(s).unwrap_or(lost);
            (v.gap, v.slope)
        };
        let slope = |s: f64| {
            let v = self.valley(s).unwrap_or(lost);
            (v.slope, v.bend)
        };
        // The lines across the crest over which a derivative of P up to the third may jump: a ribbon over one certifies
        // an order less, so the parts of the band are cut there.
        let reach = self.places(lo, hi);
        let window = Box2::from_points([self.uv(lo, reach.0 - self.width), self.uv(hi, reach.1 + self.width)]);
        let cuts: Vec<f64> = self
            .gap
            .surface
            .singularities(window)
            .into_iter()
            .filter(|line| line.axis == self.across && matches!(line.kind, SingularityKind::Joint(_)))
            .map(|line| line.at)
            .filter(|&s| {
                compare_exact(s, lo, "a joint against the start of the range of a crest") == Ordering::Greater
                    && compare_exact(s, hi, "a joint against the end of the range of a crest") == Ordering::Less
            })
            .collect();
        let bounds = BandBounds {
            tau: self.tol,
            accuracy: PROJECTION_TARGET,
            width,
            cuts: &cuts,
        };
        let parts = Band::find(
            (lo, hi),
            bounds,
            |a, b| self.verdict(a, b),
            g,
            slope,
            |a, b| self.curved(a, b),
        )?;
        Ok(self.parts_of(parts))
    }

    /// [`Crest::band`], and with it decided the part the crest explains spread beside the ribbon as far as the gap
    /// is proven above the band there ([`Crest::spread`]), with the part of the other surface under it where the gap
    /// is measured at feet on that ([`Crest::under`]).
    ///
    /// # Errors
    /// Those of [`Crest::band`].
    ///
    /// # Cost
    /// That of [`Crest::band`] and of [`Crest::spread`].
    pub(crate) fn decided(&mut self) -> Result<Vec<CrestPart>, BandError> {
        let parts = self.band()?;
        self.spread();
        self.under = self.under();
        Ok(parts)
    }

    /// True if the band of the crest says how the part of the ribbon it explains lies to the rectangle `piece` of the
    /// parameter plane of the other surface: always for a surface with a signed distance, which is that of the whole
    /// surface; for one without, where the band was decided ([`Crest::decided`]) and the rectangle lies under that
    /// part of the ribbon, about the feet of the crest ([`Under::holds`]). Another part of the other surface may come
    /// near the ribbon too, and of that the band says nothing.
    ///
    /// # Cost
    /// O(1) for a signed distance; else the cubic through the feet at the nodes the rectangle reaches along.
    pub(crate) fn covers(&self, piece: Box2) -> bool {
        match self.gap.other {
            Other::Distance(_) => true,
            Other::Foot(..) => self.under.as_ref().is_some_and(|under| under.holds(piece)),
        }
    }

    /// The part of the other surface under the part of the ribbon the crest explains, where the gap is measured at
    /// feet on it; empty where it is not, where the foot of a node does not move smoothly with it, or where the feet
    /// do not run on along one parameter of the other surface (a crest whose feet turn back along both).
    ///
    /// Per node the curve of the feet has the direction of the image of the tangent of the crest under the
    /// derivative of the foot map, and the feet of the line across the crest that of the image of the direction
    /// across: the reach across the feet, at a fixed parameter along them, is the reach explained across the crest
    /// times the area the two images span over the rate of the feet along, and the sign of that area says which side
    /// of the crest lies on which side of its feet.
    ///
    /// # Cost
    /// Per node of the crest an evaluation of both surfaces; one allocation.
    fn under(&self) -> Option<Under> {
        let Other::Foot(other, _) = self.gap.other else {
            return None;
        };
        // Per node the foot, the rate of the feet along the crest and the rate of the feet across it.
        let rates = self
            .nodes
            .iter()
            .map(|node| {
                let foot = node.foot?;
                let on = self.uv(node.s, node.t);
                let d = self.gap.surface.derivatives(on.x, on.y, 1);
                let (ahead, aside) = (d.along(self.across.other()).at(1), d.along(self.across).at(1));
                let at = other.derivatives(foot.x, foot.y, 2);
                let along = at.foot_rate(d.at(0, 0), ahead + aside * node.turn)?;
                let across = at.foot_rate(d.at(0, 0), aside)?;
                // What the crest explains across at the node, below and above it.
                let explained = [0, 1].map(|side| self.reach_within(side, node.s, node.s));
                Some((foot, along, across, at, explained))
            })
            .collect::<Option<Vec<_>>>()?;
        // The parameter of the other surface the feet run along: the one along which they move farther in space at
        // the middle of the crest.
        let (_, rate, _, at, _) = &rates[rates.len() / 2];
        let across = match compare_exact(
            (at.at(1, 0) * rate.x).length(),
            (at.at(0, 1) * rate.y).length(),
            "the speeds of the feet of a crest along both parameters, the larger of which is along; on a tie u",
        ) {
            Ordering::Less => ParameterAxis::U,
            Ordering::Equal | Ordering::Greater => ParameterAxis::V,
        };
        let (i, j) = (across.other().index(), across.index());
        let mut nodes = rates
            .iter()
            .map(|(foot, along, aside, _, explained)| {
                let ahead = along.component(i);
                // The rate across the feet, at a fixed parameter along them, per unit across the crest.
                let rate = (ahead * aside.component(j) - along.component(j) * aside.component(i)) / ahead;
                let reach = match sign_of_bound(rate) {
                    Ordering::Greater => [explained[0] * rate, explained[1] * rate],
                    Ordering::Less => [explained[1] * -rate, explained[0] * -rate],
                    Ordering::Equal => return None,
                };
                (sign_of_bound(ahead.abs()) == Ordering::Greater).then_some(UnderNode {
                    s: foot.component(i),
                    t: foot.component(j),
                    turn: along.component(j) / ahead,
                    reach,
                })
            })
            .collect::<Option<Vec<_>>>()?;
        // Feet at one parameter along are one: at an end of the range of the other surface the feet of the last nodes
        // of the crest, a step of Newton apart, are all held on its rim.
        nodes.dedup_by(|next, kept| {
            compare_exact(
                next.s,
                kept.s,
                "the feet of neighbouring nodes of a crest along them: the same value",
            ) == Ordering::Equal
        });
        let rising = |nodes: &[UnderNode]| {
            nodes.windows(2).all(|w| {
                compare_exact(w[0].s, w[1].s, "the feet of neighbouring nodes of a crest along them") == Ordering::Less
            })
        };
        if !rising(&nodes) {
            nodes.reverse();
            if !rising(&nodes) {
                return None;
            }
        }
        if nodes.len() < 2 {
            return None;
        }
        let margin = [0, nodes.len() - 1].map(|k| {
            let node = nodes[k];
            let at = Vec2::ZERO.with_component(i, node.s).with_component(j, node.t);
            margin_at(other, at, across, node.turn, self.tol)
        });
        let periods = other.periods();
        Some(Under {
            across,
            nodes,
            margin,
            periods: [periods.0, periods.1],
        })
    }

    /// True if the point `uv` of the parameter plane of P lies on the crest: within the range followed along it and
    /// within the ribbon of [`RIBBON_ZONES`] zones of it across, at some turn of a periodic direction it was followed
    /// across. For telling a crest found again from another start, whether its band was decided or not.
    ///
    /// # Cost
    /// The cubic through the nodes once per turn, at most nine.
    pub(crate) fn passes(&self, uv: Vec2) -> bool {
        let (along, across) = (self.across.other().index(), self.across.index());
        let (lo, hi) = self.range();
        turns(self.periods).map(|shift| uv + shift).any(|at| {
            let s = at.component(along);
            compare_exact(s, lo, "a parameter along a crest against the start of its range") != Ordering::Less
                && compare_exact(s, hi, "a parameter along a crest against the end of its range") != Ordering::Greater
                && compare_exact(
                    (at.component(across) - self.place(s).0).abs(),
                    RIBBON_ZONES * self.zone,
                    "the distance of a point from a crest across against the least ribbon about it",
                ) != Ordering::Greater
        })
    }

    /// True if the crest runs through the line across the middle of the rectangle `piece` of the parameter plane of P
    /// within the rectangle or within its own extent across beside it, at some turn of a periodic direction the crest
    /// was followed across: a crest sought from the rectangle ([`Crest::follow`] with the range across that the
    /// rectangle asks) would be this one.
    ///
    /// # Cost
    /// The cubic through the nodes once per turn, at most nine.
    pub(crate) fn runs_by(&self, piece: Box2) -> bool {
        let (along, across) = (self.across.other().index(), self.across.index());
        let (lo, hi) = self.range();
        let extent = piece.max.component(across) - piece.min.component(across);
        turns(self.periods).any(|shift| {
            let s = piece.center().component(along) + shift.component(along);
            let within = compare_exact(s, lo, "a parameter along a crest against the start of its range")
                != Ordering::Less
                && compare_exact(s, hi, "a parameter along a crest against the end of its range") != Ordering::Greater;
            within && {
                let t = self.place(s).0 - shift.component(across);
                compare_exact(
                    t,
                    piece.min.component(across) - extent,
                    "the place of a crest against the lower side of the neighbourhood of a rectangle",
                ) != Ordering::Less
                    && compare_exact(
                        t,
                        piece.max.component(across) + extent,
                        "the place of a crest against the upper side of the neighbourhood of a rectangle",
                    ) != Ordering::Greater
            }
        })
    }

    /// The parts of the band of the least gap as parts of the band of the surfaces.
    fn parts_of(&self, parts: Vec<BandPart>) -> Vec<CrestPart> {
        parts
            .into_iter()
            .map(|part| match part {
                BandPart::Lying { t0, t1, gap } => CrestPart::Along { s0: t0, s1: t1, gap },
                BandPart::Crossing { t, zone } => CrestPart::Turn { s: t, zone },
                BandPart::Touch { t, zone, gap } => {
                    let bend = self.valley(t).map_or(0.0, |v| v.bend);
                    match sign_of_bound(bend) {
                        Ordering::Less => CrestPart::Saddle { s: t, zone, gap },
                        Ordering::Equal | Ordering::Greater => CrestPart::Touch { s: t, zone, gap },
                    }
                }
            })
            .collect()
    }
}

/// The shifts of a point of a parameter plane with the periods `periods` to the turn before the one it is given at, to
/// that turn and to the one after, in each periodic direction: these reach whatever runs over at most one period. In
/// this order, u outermost; no shift in a direction without a period.
///
/// # Cost
/// At most nine shifts, no allocation.
#[inline]
fn turns([u, v]: [Option<f64>; 2]) -> impl Iterator<Item = Vec2> {
    let along = |period: Option<f64>| [period.map(|p| -p), Some(0.0), period].into_iter().flatten();
    along(u).flat_map(move |du| along(v).map(move |dv| Vec2::new(du, dv)))
}

/// The least size of a feature at the tolerance `tol` as a length in the parameter along a curve in the parameter plane
/// of `surface`, at its point `at`: that size over the speed in space of the curve there, which moves across, in the
/// parameter `across`, by `turn` per unit of the other one.
///
/// # Cost
/// The first derivatives of the surface.
fn margin_at(surface: &Surface, at: Vec2, across: ParameterAxis, turn: f64, tol: f64) -> f64 {
    let d = surface.derivatives(at.x, at.y, 1);
    let (ahead, aside) = (d.along(across.other()).at(1), d.along(across).at(1));
    MIN_FEATURE_FACTOR * tol / (ahead + aside * turn).length()
}

/// The value and the slope at `x` of the cubic through (x0, y0) with the slope m0 and (x1, y1) with the slope m1.
fn hermite((x0, y0, m0): (f64, f64, f64), (x1, y1, m1): (f64, f64, f64), x: f64) -> (f64, f64) {
    let h = x1 - x0;
    let u = (x - x0) / h;
    let (u2, u3) = (u * u, u * u * u);
    let value = (2.0 * u3 - 3.0 * u2 + 1.0) * y0
        + (u3 - 2.0 * u2 + u) * h * m0
        + (-2.0 * u3 + 3.0 * u2) * y1
        + (u3 - u2) * h * m1;
    let slope = (6.0 * u2 - 6.0 * u) / h * y0
        + (3.0 * u2 - 4.0 * u + 1.0) * m0
        + (-6.0 * u2 + 6.0 * u) / h * y1
        + (3.0 * u2 - 2.0 * u) * m1;
    (value, slope)
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Frame, NurbsSurface, Plane, Torus};
    use pm_numerics::Vec3;

    use super::*;

    const TOL: f64 = 2e-5;

    /// No bound of the zone of the touch and none of where the crest lies: a crest through any start.
    const ANYWHERE: (f64, (f64, f64)) = (f64::INFINITY, (f64::NEG_INFINITY, f64::INFINITY));

    fn graph(f: impl Fn(f64, f64) -> f64, breaks: Vec<f64>) -> Surface {
        let (s, _) =
            NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| Ok(Vec3::new(x, y, f(x, y)))).expect("smooth");
        Surface::Nurbs(Arc::new(s))
    }

    fn ground(height: f64) -> Surface {
        Surface::Plane(Plane::new(
            Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Z, Vec3::X).expect("not parallel"),
        ))
    }

    fn square() -> Box2 {
        Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0))
    }

    /// A flat patch over the square at the height `lift`.
    fn flat_at(lift: f64) -> Surface {
        graph(move |_, _| lift, vec![-5.0, 0.0, 5.0])
    }

    /// The parts of the band of `surface` against `other` along the crest through `start`, with the number of steps
    /// of the crest.
    fn band(surface: &Surface, other: &Surface, start: Vec2, range: Box2) -> (Vec<CrestPart>, usize) {
        let level = other.implicit().expect("a signed distance");
        let (gap, across) = Gap::across(surface, Other::Distance(level), start, None).expect("convex across");
        let crest = Crest::follow(gap, across, start, range, [None; 2], ANYWHERE, TOL).expect("a crest");
        (crest.band().expect("decided"), crest.nodes.len())
    }

    #[test]
    fn the_turns_run_from_the_one_before_to_the_one_after_in_each_periodic_direction() {
        let of = |periods| turns(periods).map(|shift| (shift.x, shift.y)).collect::<Vec<_>>();
        assert_eq!(of([None, None]), [(0.0, 0.0)]);
        assert_eq!(of([Some(2.0), None]), [(-2.0, 0.0), (0.0, 0.0), (2.0, 0.0)]);
        assert_eq!(of([None, Some(3.0)]), [(0.0, -3.0), (0.0, 0.0), (0.0, 3.0)]);
        let both = of([Some(2.0), Some(3.0)]);
        assert_eq!(both.len(), 9);
        assert_eq!(both[..4], [(-2.0, -3.0), (-2.0, 0.0), (-2.0, 3.0), (0.0, -3.0)]);
    }

    /// The rectangle of what a crest explains over a stretch runs along that stretch and holds every point the crest
    /// explains there: the points of the crest itself, and none far across.
    #[test]
    fn the_rectangle_of_what_a_crest_explains_over_a_stretch_holds_the_points_it_explains_there() {
        // A trough whose crest runs askew to the parameter lines: along x = 0.1 · y.
        let surface = graph(
            |x, y| (x - 0.1 * y) * (x - 0.1 * y) / 50.0,
            vec![-5.0, -2.5, 0.0, 2.5, 5.0],
        );
        let plane = ground(0.0);
        let level = plane.implicit().expect("a signed distance");
        let start = Vec2::new(0.07, 0.7);
        let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
        let crest = Crest::follow(gap, across, start, square(), [None; 2], ANYWHERE, TOL).expect("a crest");
        crest.band().expect("decided");
        let (a, b) = (-1.0, 2.0);
        let part = crest.explained_over(a, b);
        let along = across.other().index();
        assert_eq!((part.min.component(along), part.max.component(along)), (a, b));
        let mut explained = 0;
        for i in 0..=30 {
            for j in -40..=40 {
                let uv = Vec2::ZERO
                    .with_component(along, a + (b - a) * f64::from(i) / 30.0)
                    .with_component(across.index(), f64::from(j) * 0.01);
                if crest.explains_point(uv) {
                    explained += 1;
                    assert!(part.contains(uv), "{uv:?} is explained, outside {part:?}");
                }
            }
        }
        assert!(
            explained > 30,
            "the crest explains points along the stretch, got {explained}"
        );
        // The crest lies in the rectangle, and the rectangle about the crest: its places run from −0.1 to 0.2.
        let across = across.index();
        assert!(
            part.min.component(across) < -0.1 && part.max.component(across) > 0.2,
            "{part:?}"
        );
        assert!(
            part.max.component(across) - part.min.component(across) < 1.0,
            "{part:?}"
        );
    }

    /// One certificate over a rectangle against the band: a flat patch half a tolerance over a plane lies within it
    /// as a whole, two tolerances over it beyond it as a whole (above or below), and a patch tilted through the plane
    /// is neither, its enclosure holding zero. Where the gap is measured at feet nothing is said.
    #[test]
    fn a_certificate_over_a_rectangle_tells_whether_the_gap_lies_within_the_band_or_beyond_it_as_a_whole() {
        let flat = |lift: f64| graph(move |_, _| lift, vec![-5.0, 0.0, 5.0]);
        let level = ground(0.0);
        let piece = Box2::new(Vec2::new(-2.0, -1.0), Vec2::new(3.0, 4.0));
        let banded = |surface: &Surface| {
            let plane = level.implicit().expect("a signed distance");
            Gap::new(surface, Other::Distance(plane), 1.0).banded(piece, TOL)
        };
        assert!(matches!(banded(&flat(0.5 * TOL)), Banded::Within));
        assert!(matches!(banded(&flat(-0.9 * TOL)), Banded::Within));
        assert!(matches!(banded(&flat(2.0 * TOL)), Banded::Beyond));
        assert!(matches!(banded(&flat(-2.0 * TOL)), Banded::Beyond));
        let tilted = graph(|x, _| 1e-3 * x, vec![-5.0, 0.0, 5.0]);
        let Banded::Open(range) = banded(&tilted) else {
            panic!("a patch through the plane is neither within nor beyond the band");
        };
        assert!(range.lo() < -1e-3 && range.hi() > 2e-3, "{range:?}");
        // The enclosure holds what the gap takes over the rectangle: from −2 · 10⁻³ to 3 · 10⁻³.
        assert!(range.lo() <= -2e-3 && range.hi() >= 3e-3, "{range:?}");
        let other = flat(0.0);
        let at_feet = Gap::new(&other, Other::Foot(&level, square()), 1.0);
        assert!(matches!(at_feet.banded(piece, TOL), Banded::Unknown));
    }

    /// The band of a patch fitted to a cylinder by the levels of its spans ([`Gap::banded_by_levels`]) against the
    /// certificate of its derivatives ([`Gap::banded_by_derivatives`]), the general case: over small pieces both say
    /// the same, and the levels decide a patch of 12 by 12 as a whole, where the certificate holds a quarter of a
    /// millimetre.
    #[test]
    fn the_levels_of_its_spans_decide_the_band_of_a_fitted_patch_as_a_whole_and_as_its_derivatives_do_in_small() {
        use pm_geometry::Cylinder;
        let radius = 8.0;
        let on_top = |x: f64, _: f64| sqrt(radius * radius - x * x) - radius;
        let arc = graph(on_top, vec![-6.0, -4.0, -2.0, 0.0, 2.0, 4.0, 6.0]);
        let whole = Box2::new(Vec2::new(-6.0, -6.0), Vec2::new(6.0, 6.0));
        // The cylinder of the radius `r` about the line through (`shift`, 0, −8) along y.
        let cylinder = |r: f64, shift: f64| {
            let frame = Frame::new(Vec3::new(shift, 0.0, -radius), Vec3::Y, Vec3::Z).expect("not parallel");
            Surface::Cylinder(Cylinder::new(frame, r))
        };
        let (on, inside, across) = (
            cylinder(radius, 0.0),
            cylinder(radius - 1.5 * TOL, 0.0),
            cylinder(radius, 0.05),
        );
        let verdicts = |other: &Surface, piece: Box2| {
            let level = other.implicit().expect("a signed distance");
            let gap = Gap::new(&arc, Other::Distance(level), 1.0);
            let name = |b: &Banded| match b {
                Banded::Within => "within",
                Banded::Beyond => "beyond",
                Banded::Open(_) => "open",
                Banded::Unknown => "unknown",
            };
            (
                gap.banded_by_levels(piece, TOL).as_ref().map(name),
                name(&gap.banded_by_derivatives(piece, TOL)),
                name(&gap.banded(piece, TOL)),
            )
        };
        // As a whole: the levels decide, the derivatives do not.
        assert_eq!(verdicts(&on, whole), (Some("within"), "open", "within"));
        assert_eq!(verdicts(&inside, whole), (Some("beyond"), "open", "beyond"));
        // Through its cylinder moved by 0.05 across, which the patch passes along x = 0.025: the levels decide
        // nothing, and the answer is that of the derivatives.
        assert_eq!(verdicts(&across, whole), (None, "open", "open"));
        // In small, at places from the top of the cylinder to the rim of the patch: the same from both.
        for x in [0.05, 1.3, 3.1, 5.8] {
            for y in [-5.0, 0.4] {
                let small = Box2::new(Vec2::new(x - 0.05, y - 0.05), Vec2::new(x + 0.05, y + 0.05));
                for other in [&on, &inside] {
                    let (levels, derivatives, both) = verdicts(other, small);
                    assert_eq!(levels, Some(derivatives), "about ({x}, {y})");
                    assert_eq!(both, derivatives, "about ({x}, {y})");
                }
            }
        }
        // No NURBS surface, no levels: a plane over the ground.
        let level = ground(0.0);
        let level = level.implicit().expect("a signed distance");
        let flat = ground(0.5 * TOL);
        let gap = Gap::new(&flat, Other::Distance(level), 1.0);
        assert!(gap.banded_by_levels(square(), TOL).is_none());
        assert!(matches!(gap.banded(square(), TOL), Banded::Within));
    }

    /// The definition of a region at a point. Flat at the scale of the extent, where the orders are taken at the
    /// point: a flat patch on a plane lies on it; a trough that touches the plane along a line lies within the band
    /// there, but its curvature is not that of the plane; a patch tilted through the plane lies within the band at
    /// the crossing, but its normal is not that of the plane.
    #[test]
    fn flat_surfaces_lie_on_each_other_at_a_point_where_gap_normals_and_curvatures_agree() {
        const SIZE: f64 = 14.0;
        let level = ground(0.0);
        let plane = level.implicit().expect("a signed distance");
        let lies = |surface: &Surface, uv: Vec2| {
            Gap::new(surface, Other::Distance(plane), 1.0)
                .lies_at(uv, None, square(), SIZE, TOL)
                .expect("a regular point")
        };
        let on = lies(&flat_at(0.5 * TOL), Vec2::new(1.0, 2.0));
        assert!(on.in_band && on.equal, "{on:?}");
        // A trough of radius 25 against an extent of 14: not flat by much, but its reach is beyond the extent.
        let trough = graph(|x, _| x * x / 50.0, vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        let touch = lies(&trough, Vec2::new(0.0, 2.0));
        assert!(touch.in_band && !touch.equal, "{touch:?}");
        assert!((touch.bend - 1.0 / 25.0).abs() < 1e-9, "{touch:?}");
        // On the line the gap has no slope across it, and the step to where it has none is none; a thousandth beside
        // the line the step leads back to it.
        let on_line = touch.critical.expect("a gap with a curvature");
        assert!(on_line.length() < 1e-12, "{touch:?}");
        let beside = lies(&trough, Vec2::new(1e-3, 2.0));
        assert!(beside.in_band && !beside.equal, "{beside:?}");
        let back = beside.critical.expect("a gap with a curvature");
        assert!((back - Vec2::new(-1e-3, 0.0)).length() < 1e-9, "{beside:?}");
        // A flat patch on the plane has no curvature of the gap to step by, but for the rounding of its fit.
        assert!(on.bend < 1e-12, "{on:?}");
        let tilted = graph(|x, _| 1e-3 * x, vec![-5.0, 0.0, 5.0]);
        let crossing = lies(&tilted, Vec2::new(0.0, 2.0));
        assert!(crossing.in_band && !crossing.equal, "{crossing:?}");
        // Beside the band nothing lies, whatever the orders say.
        let beside = lies(&flat_at(3.0 * TOL), Vec2::new(1.0, 2.0));
        assert!(!beside.in_band, "{beside:?}");
    }

    /// The definition of a region at a point of surfaces curved at the scale of the extent, where the gap is followed
    /// over the reach of a difference of curvatures: a patch fitted to a cylinder of radius 8 lies on that cylinder,
    /// though the second derivatives of the fit are not those of the cylinder; and on a cylinder that touches it
    /// along a line with a radius larger by one and a half tolerances, not by three, the bound of two tolerances
    /// between them. Over a range narrower than the reach the three are not told apart: there the surfaces stay
    /// within the tolerance of each other as far as the range goes.
    #[test]
    fn curved_surfaces_lie_on_each_other_at_a_point_where_the_gap_stays_within_the_band_over_their_reach() {
        const SIZE: f64 = 40.0;
        let radius = 8.0;
        // The cylinder of radius 8 about the line z = −8 along y, between x = −7.5 and 7.5: 70° to each side.
        let arc = graph(
            move |x, _| sqrt(radius * radius - x * x) - radius,
            vec![-7.5, -5.0, -2.5, 0.0, 2.5, 5.0, 7.5],
        );
        let wide = Box2::new(Vec2::new(-7.5, -7.5), Vec2::new(7.5, 7.5));
        let against = |clearance: f64, range: Box2| {
            // The cylinder of the larger radius that touches the patch along the line x = 0, z = 0.
            let larger = roller(radius + clearance, 0.0);
            let level = larger.implicit().expect("a signed distance");
            Gap::new(&arc, Other::Distance(level), 1.0)
                .lies_at(Vec2::new(0.0, 0.5), None, range, SIZE, TOL)
                .expect("a regular point")
        };
        let same = against(0.0, wide);
        assert!(same.in_band && same.equal, "{same:?}");
        // The second derivatives of the fit differ from those of the cylinder by far more than a move by the
        // tolerance would change them (measured: 76 times).
        assert!(
            same.bend > 10.0 * DISPLACEMENT_FACTOR * TOL / (radius * radius),
            "{same:?}"
        );
        let near = against(1.5 * TOL, wide);
        assert!(near.in_band && near.equal, "{near:?}");
        let apart = against(3.0 * TOL, wide);
        assert!(apart.in_band && !apart.equal, "{apart:?}");
        // Over a strip of 15° to each side the gap of three tolerances of clearance rises by a tenth of one.
        let narrow = Box2::new(Vec2::new(-2.0, -7.5), Vec2::new(2.0, 7.5));
        let strip = against(3.0 * TOL, narrow);
        assert!(strip.in_band && strip.equal, "{strip:?}");
    }

    #[test]
    fn a_parabolic_cylinder_on_a_plane_touches_it_along_its_crest_within_the_tolerance() {
        let surface = graph(|x, _| x * x / 50.0, vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        for (shift, wanted) in [
            (0.0, 1),
            (0.3, 1),
            (-0.3, 1),
            (0.9, 1),
            (-0.9, 1),
            (1.5, 0),
            (-1.5, 0),
            (3.0, 0),
        ] {
            // The plane lifted towards the surface cuts into it: a shift of the plane by −k τ is a gap of k τ.
            let (parts, _) = band(&surface, &ground(-shift * TOL), Vec2::new(0.3, 0.7), square());
            assert_eq!(parts.len(), wanted, "shift {shift}: {parts:?}");
            if let Some(CrestPart::Along { s0, s1, gap }) = parts.first() {
                assert!(
                    (*s0 + 5.0).abs() < 1e-9 && (*s1 - 5.0).abs() < 1e-9,
                    "shift {shift}: {parts:?}"
                );
                assert!(gap.lo() <= shift * TOL && shift * TOL <= gap.hi());
            } else {
                assert!(parts.is_empty(), "shift {shift}: {parts:?}");
            }
        }
    }

    #[test]
    fn a_parabolic_cylinder_through_a_tilted_plane_turns_round_on_the_crest_where_the_gap_crosses_zero() {
        // The plane rises by 10⁻⁵ per mm along the crest: the gap on the crest is −10⁻⁵ · y, in the band for
        // |y| ≤ 2, below it beyond 2 and above it below −2.
        let surface = graph(|x, _| x * x / 50.0, vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        let rise = 1e-5;
        let normal = Vec3::new(0.0, -rise, 1.0).normalized().expect("not zero");
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, normal, Vec3::X).expect("not parallel"),
        ));
        // The surfaces cut in the parabola x² = 50 · 10⁻⁵ · y, one branch that turns round on the crest at y = 0, where
        // the gap crosses zero; the band about the turn reaches from −2 to 2.
        let (parts, _) = band(&surface, &plane, Vec2::new(0.3, 0.7), square());
        let [CrestPart::Turn { s, zone }] = parts.as_slice() else {
            panic!("a turn on the crest, got {parts:?}");
        };
        assert!(s.abs() < 1e-6, "{parts:?}");
        assert!((zone.0 + 2.0).abs() < 1e-3 && (zone.1 - 2.0).abs() < 1e-3, "{parts:?}");
    }

    #[test]
    fn a_paraboloid_on_a_plane_touches_it_in_a_point_and_cuts_it_in_a_loop_below_the_band() {
        let surface = graph(|x, y| (x * x + y * y) / 50.0, vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        for (shift, wanted) in [
            (0.0, "touch"),
            (0.9, "touch"),
            (-0.9, "touch"),
            (1.5, "none"),
            (-1.5, "loop"),
        ] {
            let (parts, _) = band(&surface, &ground(-shift * TOL), Vec2::new(0.3, 0.7), square());
            let got = match parts.as_slice() {
                [] => "none",
                [CrestPart::Touch { s, .. }] if s.abs() < 1e-6 => "touch",
                [CrestPart::Turn { .. }, CrestPart::Turn { .. }] => "loop",
                _ => "other",
            };
            assert_eq!(got, wanted, "shift {shift}: {parts:?}");
        }
    }

    #[test]
    fn a_torus_on_a_plane_at_its_outer_equator_touches_it_in_a_point() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let torus = Surface::Torus(Torus::new(frame, 5.0, 1.0));
        let range = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0));
        for (shift, wanted) in [
            (0.0, "touch"),
            (-0.9, "touch"),
            (0.9, "touch"),
            (-1.5, "loop"),
            (1.5, "none"),
        ] {
            // The plane x = 6 + shift · τ, its normal along x: the torus reaches x = 6 at u = v = 0.
            let plane = Surface::Plane(Plane::new(
                Frame::new(Vec3::new(6.0 + shift * TOL, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel"),
            ));
            let (parts, _) = band(&torus, &plane, Vec2::new(0.05, 0.03), range);
            let got = match parts.as_slice() {
                [] => "none",
                [CrestPart::Touch { s, .. }] if s.abs() < 1e-6 => "touch",
                [CrestPart::Turn { .. }, CrestPart::Turn { .. }] => "loop",
                _ => "other",
            };
            assert_eq!(got, wanted, "shift {shift}: {parts:?}");
        }
    }

    /// The crest of the parabolic cylinder z = x² / 50 on the plane z = −`shift` · τ, with its band.
    fn trough(shift: f64) -> (Surface, Surface) {
        (
            graph(|x, _| x * x / 50.0, vec![-5.0, -2.5, 0.0, 2.5, 5.0]),
            ground(-shift * TOL),
        )
    }

    #[test]
    fn a_crest_explains_the_rectangles_within_half_its_ribbon_and_the_strips_beside_it_and_no_others() {
        let (surface, plane) = trough(0.0);
        let level = plane.implicit().expect("a signed distance");
        let start = Vec2::new(0.3, 0.7);
        let rect = |u: (f64, f64), v: (f64, f64)| Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1));
        // Sought within 1 of the crest across: the zone of the touch is √(2 τ · 25) ≈ 0.032, the ribbon 16 zones wide,
        // and half of it is explained; the strips beside it widen that fourfold while their inner rim lies in the
        // range: 0.25 to 1 and 1 to 4.
        let narrow = rect((-1.0, 1.0), (-5.0, 5.0));
        let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
        assert_eq!(across, ParameterAxis::U);
        let mut crest = Crest::follow(gap, across, start, narrow, [None; 2], ANYWHERE, TOL).expect("a crest");
        // Before its band is decided, half the ribbon: 0.2 beside the crest lies in it, 0.3 does not.
        assert!(crest.explains(rect((-0.2, 0.2), (-5.0, 5.0))));
        assert!(!crest.explains(rect((-0.3, 0.2), (-5.0, 5.0))));
        let parts = crest.decided().expect("decided");
        assert!(matches!(parts.as_slice(), [CrestPart::Along { .. }]), "{parts:?}");
        assert!(crest.explains(rect((-0.9, 0.9), (-5.0, 5.0))));
        assert!(crest.explains_point(Vec2::new(0.0, 1.0)));
        // Beyond the range followed along, and beyond the last strip across: not explained.
        assert!(!crest.explains(rect((-0.2, 0.2), (-5.0, 5.5))));
        assert!(!crest.explains(rect((-0.2, 4.1), (-1.0, 1.0))));
        // Over the strips the gap is above the band, as it is at their inner rim: τ · 0.25² / (2 τ · 25) · … = 62 τ.
        for u in [-0.9, -0.3, 0.3, 0.9] {
            let gap = gap.jet(Vec2::new(u, 2.0), None).expect("a jet").value;
            assert!(gap > TOL, "{gap} at {u}");
        }
        // The crest as a curve: the line u = 0 with v as its parameter.
        let curve = crest.spline().expect("a spline through the nodes");
        for v in [-5.0, -1.3, 0.0, 2.2, 5.0] {
            use pm_geometry::PCurveEval;
            assert!((curve.eval(v) - Vec2::new(0.0, v)).length() < 1e-9, "at {v}");
        }
    }

    #[test]
    fn where_the_gap_lies_below_the_band_the_surfaces_cross_on_both_sides_of_the_crest() {
        // The plane 1.5 τ into the trough: the least gap is −1.5 τ along all of the crest, and the surfaces cross at
        // x = ±√(50 · 1.5 τ) on every line across.
        let (surface, plane) = trough(-1.5);
        let level = plane.implicit().expect("a signed distance");
        let start = Vec2::new(0.3, 0.7);
        let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
        let mut crest = Crest::follow(gap, across, start, square(), [None; 2], ANYWHERE, TOL).expect("a crest");
        let parts = crest.decided().expect("decided");
        assert!(parts.is_empty(), "{parts:?}");
        assert_eq!(crest.below(&parts), vec![(-5.0, 5.0)]);
        let [left, right] = crest.crossings(1.0)[..] else {
            panic!("two crossings");
        };
        let x = sqrt(50.0 * 1.5 * TOL);
        // To the target of a root of the gap, 10⁻⁸ mm, over its slope there, x / 25: the starts of two branches, which
        // their corrector pulls onto both surfaces.
        assert!((left - Vec2::new(-x, 1.0)).length() < 1e-4 && (right - Vec2::new(x, 1.0)).length() < 1e-4);
        // Within the band there is no stretch below it, and no crossing is given on the crest.
        let (surface, plane) = trough(0.5);
        let level = plane.implicit().expect("a signed distance");
        let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
        let mut crest = Crest::follow(gap, across, start, square(), [None; 2], ANYWHERE, TOL).expect("a crest");
        let parts = crest.decided().expect("decided");
        assert!(crest.below(&parts).is_empty());
        assert!(crest.crossings(1.0).is_empty());
    }

    #[test]
    fn a_crest_runs_on_across_a_seam_and_closes_after_one_turn() {
        // A torus lying on the plane z = −1: they touch along the lowest circle of the tube, v = −π/2, for every u.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let torus = Surface::Torus(Torus::new(frame, 5.0, 1.0));
        let plane = ground(-1.0);
        let level = plane.implicit().expect("a signed distance");
        let start = Vec2::new(0.1, -1.5);
        let (gap, across) = Gap::across(&torus, Other::Distance(level), start, None).expect("convex across");
        assert_eq!(across, ParameterAxis::V);
        let tau = std::f64::consts::TAU;
        let unbounded = Box2::new(Vec2::new(f64::NEG_INFINITY, -3.0), Vec2::new(f64::INFINITY, 0.0));
        let mut crest =
            Crest::follow(gap, across, start, unbounded, [Some(tau), None], ANYWHERE, TOL).expect("a crest");
        assert!(crest.is_closed());
        let (lo, hi) = crest.range();
        assert!((hi - lo - tau).abs() < 1e-12, "one turn: [{lo}, {hi}]");
        let parts = crest.decided().expect("decided");
        assert!(
            matches!(parts.as_slice(), [CrestPart::Along { s0, s1, .. }] if *s0 == lo && *s1 == hi),
            "{parts:?}"
        );
        // A point at another turn of u is explained as the one at the turn followed.
        let on = Vec2::new(lo + 1.0, -std::f64::consts::FRAC_PI_2);
        assert!(crest.explains_point(on) && crest.explains_point(on + Vec2::new(tau, 0.0)));
    }

    #[test]
    fn a_zone_of_the_touch_wider_than_what_asked_is_no_crest() {
        // The zone of the trough is about 0.032: a piece 0.01 wide lies within the band across all of itself.
        let (surface, plane) = trough(0.0);
        let level = plane.implicit().expect("a signed distance");
        let start = Vec2::new(0.3, 0.7);
        let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
        let whole = (f64::NEG_INFINITY, f64::INFINITY);
        assert!(Crest::follow(gap, across, start, square(), [None; 2], (0.01, whole), TOL).is_none());
        assert!(Crest::follow(gap, across, start, square(), [None; 2], (0.1, whole), TOL).is_some());
    }

    #[test]
    fn a_crest_that_does_not_pass_near_what_asked_is_none_for_it() {
        // The crest of the trough is the line x = 0: from a start at x = 0.3 it is found within [−0.5, 0.5] and not
        // within [0.1, 0.5].
        let (surface, plane) = trough(0.0);
        let level = plane.implicit().expect("a signed distance");
        let start = Vec2::new(0.3, 0.7);
        let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
        let follow =
            |near: (f64, f64)| Crest::follow(gap, across, start, square(), [None; 2], (f64::INFINITY, near), TOL);
        assert!(follow((-0.5, 0.5)).is_some());
        assert!(follow((0.1, 0.5)).is_none());
    }

    #[test]
    fn the_gap_from_a_surface_by_its_foot_is_that_by_its_signed_distance() {
        use pm_geometry::Cylinder;
        // A wavy graph beside a cylinder along y of radius 3 below it: the gap with its derivatives up to the second
        // order by the foot on the cylinder, a surface like any other, against that by its signed distance.
        let surface = graph(
            |x, y| 0.4 + x * x / 30.0 + 0.02 * x * y + 0.01 * y * y,
            vec![-5.0, -2.5, 0.0, 2.5, 5.0],
        );
        let frame = Frame::new(Vec3::new(0.0, 0.0, -3.0), Vec3::Y, Vec3::Z).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 3.0));
        let level = cylinder.implicit().expect("a signed distance");
        let range = Box2::new(Vec2::new(-3.0, -10.0), Vec2::new(3.0, 10.0));
        for at in [Vec2::new(0.2, 0.3), Vec2::new(-0.7, 1.9), Vec2::new(1.1, -2.4)] {
            let (closed, axis) = Gap::across(&surface, Other::Distance(level), at, None).expect("convex across");
            let (by_foot, same) =
                Gap::across(&surface, Other::Foot(&cylinder, range), at, None).expect("convex across");
            assert_eq!(axis, same);
            let (a, b) = (
                closed.jet(at, None).expect("a jet"),
                by_foot.jet(at, None).expect("a jet"),
            );
            assert!((a.value - b.value).abs() < 1e-9, "{a:?} against {b:?}");
            assert!((a.first - b.first).length() < 1e-9, "{a:?} against {b:?}");
            for k in 0..3 {
                assert!((a.second[k] - b.second[k]).abs() < 1e-7, "{a:?} against {b:?}");
            }
        }
    }

    /// The crest of `surface` against `other` through `start`, the gap measured by the signed distance of `other`
    /// (`by_foot` false) or at the feet on it within `feet`, as on a surface without one.
    fn crest_against<'s>(
        surface: &'s Surface,
        other: &'s Surface,
        (by_foot, feet): (bool, Box2),
        start: Vec2,
        range: Box2,
    ) -> Crest<'s> {
        let other = if by_foot {
            Other::Foot(other, feet)
        } else {
            Other::Distance(other.implicit().expect("a signed distance"))
        };
        let (gap, across) = Gap::across(surface, other, start, None).expect("convex across");
        Crest::follow(gap, across, start, range, [None; 2], ANYWHERE, TOL).expect("a crest")
    }

    /// A part of a band as its kind and its extent, for comparing two bands.
    fn outline(part: &CrestPart) -> (&'static str, (f64, f64)) {
        match *part {
            CrestPart::Along { s0, s1, .. } => ("along", (s0, s1)),
            CrestPart::Touch { zone, .. } => ("touch", zone),
            CrestPart::Saddle { zone, .. } => ("saddle", zone),
            CrestPart::Turn { zone, .. } => ("turn", zone),
        }
    }

    /// The least gap along the crest of a test, over the parameter along it.
    type LeastGap = fn(f64) -> f64;

    /// The zone of a turn measured along a crest is that of its band, the general case, from any place within it: where
    /// the least gap leaves zero to the third order and where it does to the first, with the arms of the branch towards
    /// either end of the crest, the gap measured by the signed distance and at feet.
    #[test]
    fn the_zone_of_a_turn_measured_along_a_crest_is_that_of_its_band_from_any_place_within_it() {
        const C: f64 = 0.05;
        const RISE: f64 = 1e-5;
        let (level, half) = (ground(0.0), pm_numerics::cbrt(TOL / C));
        // Per case the least gap along y, half the width of its zone, and whether it rises along the crest.
        let cases: [(LeastGap, f64, bool); 3] = [
            (|y| -C * y * y * y, half, false),
            (|y| C * y * y * y, half, true),
            (|y| -RISE * y, TOL / RISE, false),
        ];
        for (k, (least, half, rises)) in cases.into_iter().enumerate() {
            let surface = graph(|x, y| x * x / 50.0 + least(y), vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
            for by_foot in [false, true] {
                let crest = crest_against(&surface, &level, (by_foot, square()), Vec2::new(0.3, 0.02), square());
                let parts = crest.band().expect("decided");
                let [CrestPart::Turn { zone, .. }] = parts.as_slice() else {
                    panic!("case {k}: one turn on the crest, got {parts:?}");
                };
                for s in [0.0, 0.9 * half, -0.9 * half] {
                    let turn = crest.turn_about(s).expect("a turn");
                    // The root searches end where the gap is within a billionth of a millimetre of the border of the
                    // band, a ten-thousandth of the tolerance.
                    let apart = [
                        turn.zone.0 - zone.0,
                        turn.zone.1 - zone.1,
                        turn.zone.0 + half,
                        turn.zone.1 - half,
                    ];
                    assert!(
                        apart.iter().all(|d| d.abs() < 1e-3 * half),
                        "case {k} from {s}: {turn:?} against {zone:?} and {half}"
                    );
                    assert_eq!(turn.rises, rises, "case {k} from {s}: {turn:?}");
                    let below = if rises { turn.zone.0 } else { turn.zone.1 };
                    assert_eq!(turn.below(), below, "case {k} from {s}: {turn:?}");
                }
            }
        }
    }

    /// No turn is measured where the least gap leaves the band with one sign on both sides, where it does not leave it
    /// on one side as far as the crest runs, and from a place beyond the band.
    #[test]
    fn no_turn_is_measured_where_the_least_gap_does_not_change_its_side_of_the_band() {
        let level = ground(0.0);
        let turn = |least: LeastGap, range: Box2, s: f64| {
            let surface = graph(|x, y| x * x / 50.0 + least(y), vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
            crest_against(&surface, &level, (false, square()), Vec2::new(0.3, 0.02), range).turn_about(s)
        };
        assert_eq!(turn(|y| y * y / 50.0, square(), 0.0), None, "a touch in a point");
        assert_eq!(turn(|y| -y * y / 50.0, square(), 0.0), None, "two branches cross");
        assert_eq!(turn(|_| 0.0, square(), 0.0), None, "a touch along the whole crest");
        let short = Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 1.0));
        assert_eq!(turn(|y| -1e-5 * y, short, 0.0), None, "the crest ends within the band");
        assert_eq!(turn(|y| -1e-5 * y, square(), 3.0), None, "from a place below the band");
        assert_eq!(turn(|y| -1e-5 * y, square(), -3.0), None, "from a place above it");
    }

    /// Beside a turn the arms pass the border of its zone where the surfaces cross there, and on a side where the other
    /// surface ends within the first step of the search across at the place by the second order; the crest held at the
    /// rim of the range has none beyond it.
    #[test]
    fn the_arms_beside_a_turn_are_told_also_where_the_other_surface_ends_beside_the_crest() {
        const C: f64 = 0.05;
        const BEND: f64 = 1.0 / 25.0;
        // The gap BEND · x² / 2 − C · y³: at the border below the band it is −τ on the crest and vanishes at
        // x = ±√(2τ / BEND).
        let surface = graph(
            |x, y| BEND * x * x / 2.0 - C * y * y * y,
            vec![-5.0, -2.5, 0.0, 2.5, 5.0],
        );
        let level = ground(0.0);
        let (border, beside) = (pm_numerics::cbrt(TOL / C), sqrt(2.0 * TOL / BEND));
        // The arms and the crossings beside the crest sought up to `range`, against the plane up to `feet`.
        let found = |range: f64, feet: f64| {
            let up_to = |x: f64| Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(x, 5.0));
            let crest = crest_against(
                &surface,
                &level,
                (true, up_to(feet)),
                Vec2::new(-0.02, 0.02),
                up_to(range),
            );
            assert_eq!(crest.arms(-border), None, "no arm above the band");
            (crest.arms(border).expect("below the band"), crest.crossings(border))
        };
        let at = |case: &str, arms: &[Vec2], places: &[f64]| {
            assert_eq!(arms.len(), places.len(), "{case}: {arms:?} against {places:?}");
            for (arm, x) in arms.iter().zip(places) {
                assert!(
                    arm.coincides(Vec2::new(*x, border), TOL),
                    "{case}: {arms:?} against {places:?}"
                );
            }
        };
        let (arms, crossings) = found(5.0, 5.0);
        at("both surfaces run on", &arms, &[-beside, beside]);
        assert_eq!(arms, crossings, "the crossings, where the search finds both");
        // The other surface ends beyond the arm and before it: the place of the arm is told in both.
        for feet in [3.0 * beside, 0.5 * beside] {
            let (arms, crossings) = found(5.0, feet);
            at("the crossings where the other surface ends", &crossings, &[-beside]);
            at("the arms where the other surface ends", &arms, &[-beside, beside]);
        }
        // The crest held at the rim of the range, a tenth of the way to the arm before its free place.
        let (arms, _) = found(-0.1 * beside, 5.0);
        at("the crest lies on the rim", &arms, &[-beside]);
    }

    /// A trough whose lowest line at x = 0 lies τ below a plane, and whose lines of constant v meet in one point at
    /// x = `fold`, beyond which it does not go on: an arm lies on each side of the crest, but none on the side on which
    /// the trough ends first.
    #[test]
    fn a_side_on_which_the_surface_of_a_crest_ends_before_the_arm_has_none() {
        const BEND: f64 = 1.0 / 25.0;
        let (level, beside) = (ground(0.0), sqrt(2.0 * TOL / BEND));
        for (fold, arms) in [(3.0 * beside, vec![-beside, beside]), (0.5 * beside, vec![-beside])] {
            let along = vec![-5.0, -2.5, 0.0, 2.5, 5.0];
            let trough = |u: f64, v: f64| Ok(Vec3::new(u, v * (fold - u), BEND * u * u / 2.0 - TOL));
            let (trough, _) =
                NurbsSurface::fit(vec![-5.0, -2.5, fold / 2.0], along, [false; 2], trough).expect("smooth");
            let trough = Surface::Nurbs(Arc::new(trough));
            let range = Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(fold / 2.0, 5.0));
            let crest = crest_against(&trough, &level, (false, range), Vec2::new(-0.02, 0.02), range);
            let found = crest.arms(0.0).expect("below zero");
            assert_eq!(found.len(), arms.len(), "up to {fold}: {found:?} against {arms:?}");
            for (arm, x) in found.iter().zip(&arms) {
                assert!(
                    arm.coincides(Vec2::new(*x, 0.0), TOL),
                    "up to {fold}: {found:?} against {arms:?}"
                );
            }
        }
    }

    /// A cylinder of the radius `r` along y whose top line lies at the height `top` over the x axis.
    fn roller(r: f64, top: f64) -> Surface {
        use pm_geometry::Cylinder;
        let frame = Frame::new(Vec3::new(0.0, 0.0, top - r), Vec3::Y, Vec3::Z).expect("not parallel");
        Surface::Cylinder(Cylinder::new(frame, r))
    }

    #[test]
    fn the_band_at_the_feet_on_a_surface_is_the_band_by_its_signed_distance() {
        // The general case, the gap measured along the normal of the other surface at matched points with the bound
        // of what that misses, against the special one of a surface with a signed distance: the same parts over the
        // same stretches, for a plane (no curvature, nothing missed), a cylinder under a trough that touches it
        // along a line, and a cylinder under a trough that rises along it, which the band leaves and enters.
        let trough = |rise: f64| graph(move |x, y| x * x / 50.0 + rise * y * y, vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        let feet = Box2::new(Vec2::new(-1.0, -20.0), Vec2::new(1.0, 20.0));
        let wide = Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0));
        // Per case the surface, whether the other one is the plane (else the cylinder), and the range of its feet.
        let cases = [
            ("plane", trough(0.0), true, wide),
            ("cylinder", trough(0.0), false, feet),
            ("cylinder under a rising trough", trough(2e-6), false, feet),
        ];
        for (name, surface, flat, feet) in &cases {
            for shift in [0.0, 0.3, -0.9, 1.5, -1.5, -3.0] {
                let other = if *flat {
                    ground(-shift * TOL)
                } else {
                    roller(20.0, -shift * TOL)
                };
                let start = Vec2::new(0.3, 0.7);
                let exact = crest_against(surface, &other, (false, *feet), start, square());
                let general = crest_against(surface, &other, (true, *feet), start, square());
                let (exact, general) = (
                    exact.band().expect("decided"),
                    general.band().expect("decided at the feet"),
                );
                assert_eq!(
                    exact.len(),
                    general.len(),
                    "{name}, shift {shift}: {exact:?} against {general:?}"
                );
                for (a, b) in exact.iter().zip(&general) {
                    let ((kind, extent), (kind_at_feet, extent_at_feet)) = (outline(a), outline(b));
                    assert_eq!(
                        kind, kind_at_feet,
                        "{name}, shift {shift}: {exact:?} against {general:?}"
                    );
                    assert!(
                        (extent.0 - extent_at_feet.0).abs() < 1e-3 && (extent.1 - extent_at_feet.1).abs() < 1e-3,
                        "{name}, shift {shift}: {exact:?} against {general:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_part_of_the_other_surface_under_a_crest_lies_about_its_feet() {
        // The trough on the top line of a cylinder along y: the feet of the crest are that line, u = 0 with v = y.
        let surface = graph(|x, _| x * x / 50.0, vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        let other = roller(20.0, 0.0);
        let feet = Box2::new(Vec2::new(-1.0, -20.0), Vec2::new(1.0, 20.0));
        let rect = |u: (f64, f64), v: (f64, f64)| Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1));
        let mut crest = crest_against(&surface, &other, (true, feet), Vec2::new(0.3, 0.7), square());
        // Before the band is decided nothing of the other surface is spoken of.
        assert!(!crest.covers(rect((-0.001, 0.001), (-1.0, 1.0))));
        crest.decided().expect("decided");
        // What the crest explains reaches at least a quarter across, so its feet a hundredth of a radian around.
        assert!(crest.covers(rect((-0.01, 0.01), (-4.9, 4.9))));
        // Beyond the feet across (the far side of the cylinder), and beyond them along: another part of the surface.
        assert!(!crest.covers(rect((2.9, 3.1), (-1.0, 1.0))));
        assert!(!crest.covers(rect((-0.01, 0.01), (4.0, 6.0))));
        // The signed distance is that of the whole surface: every part of it is spoken of.
        let mut whole = crest_against(&surface, &other, (false, feet), Vec2::new(0.3, 0.7), square());
        whole.decided().expect("decided");
        assert!(whole.covers(rect((2.9, 3.1), (-1.0, 1.0))));
    }

    #[test]
    fn a_crest_ends_where_its_feet_leave_the_other_surface_without_a_node_per_halving() {
        // The feet are sought along the cylinder up to v = 2 only: the crest ends there, to the resolution of its
        // parameter, with the nodes its accuracy asks for and no more; and the feet of its nodes, of which those at
        // the end are held on the rim, still give the part of the cylinder under it.
        let surface = graph(|x, _| x * x / 50.0, vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        let other = roller(20.0, 0.0);
        let feet = Box2::new(Vec2::new(-1.0, -20.0), Vec2::new(1.0, 2.0));
        let mut crest = crest_against(&surface, &other, (true, feet), Vec2::new(0.3, 0.7), square());
        let (lo, hi) = crest.range();
        assert!((lo + 5.0).abs() < 1e-9 && (hi - 2.0).abs() < 1e-6, "{lo} to {hi}");
        assert!(crest.nodes.len() < 24, "{} nodes", crest.nodes.len());
        let parts = crest.decided().expect("decided");
        assert!(matches!(parts.as_slice(), [CrestPart::Along { .. }]), "{parts:?}");
        let last = *crest.nodes.last().expect("the end at the limit of the feet");
        let end = crest.node_at(hi).expect("the measured node");
        assert_eq!((end.s, end.t, end.foot), (last.s, last.t, last.foot));
        let span = crest.nodes[1].s - lo;
        for start in [lo, lo + span / 2.0] {
            let pieces = crest.curves_over(start, hi);
            let [(a, b, CrestCurve::Spline(curve))] = &pieces[..] else {
                panic!("one free stretch up to the limit of the feet, got {pieces:?}");
            };
            assert_eq!((*a, *b), (start, hi));
            let uv = crest.uv(last.s, last.t);
            assert!(curve.eval_on(&surface, hi).coincides(surface.eval(uv.x, uv.y), TOL));
        }
        assert!(crest.covers(Box2::new(Vec2::new(-0.001, 0.0), Vec2::new(0.001, 1.9))));
    }

    #[test]
    fn beside_a_stretch_far_below_the_band_the_strips_hold_the_crossings() {
        // The plane 490 τ into the trough: the surfaces cross at x = ±0.7 on every line across, beyond the ribbon about
        // the crest (0.5). Over the strip from 0.25 to 1 the gap is not above the band, but rises away from the crest,
        // which only the parts that are cut no further are proven by; the crossings are found from the crest
        // outward.
        let (surface, plane) = trough(-490.0);
        let level = plane.implicit().expect("a signed distance");
        let start = Vec2::new(0.3, 0.7);
        let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
        let mut crest = Crest::follow(gap, across, start, square(), [None; 2], ANYWHERE, TOL).expect("a crest");
        let domain = crest.domain_about(1.0);
        assert!(!crest.above(crest.range(), 1, &domain, (None, &Cell::new(100))));
        // Cut at the nodes: a certificate per step and per part the steps were cut from.
        let left = Cell::new(100);
        assert!(crest.above(crest.range(), 1, &domain, (Some(0), &left)));
        assert_eq!(100 - left.get(), 2 * (crest.nodes.len() - 1) - 1);
        // With too few certificates left, nothing is proven.
        assert!(!crest.above(crest.range(), 1, &domain, (Some(0), &Cell::new(5))));
        let parts = crest.decided().expect("decided");
        assert!(parts.is_empty(), "{parts:?}");
        let (lo, hi) = crest.range();
        let reach = [crest.reach_within(0, lo, hi), crest.reach_within(1, lo, hi)];
        assert!(reach[0] > 0.9 && reach[1] > 0.9, "{reach:?}");
        let [left, right] = crest.crossings(1.0)[..] else {
            panic!("two crossings");
        };
        let x = sqrt(50.0 * 490.0 * TOL);
        assert!((left - Vec2::new(-x, 1.0)).length() < 1e-4 && (right - Vec2::new(x, 1.0)).length() < 1e-4);
        assert!(crest.explains_point(left) && crest.explains_point(right));
    }

    #[test]
    fn a_crest_runs_by_the_rectangles_it_passes_through_or_beside() {
        let (surface, plane) = trough(0.0);
        let level = plane.implicit().expect("a signed distance");
        let start = Vec2::new(0.3, 0.7);
        let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
        let crest = Crest::follow(gap, across, start, square(), [None; 2], ANYWHERE, TOL).expect("a crest");
        let rect = |u: (f64, f64), v: (f64, f64)| Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1));
        // Through it, and beside it within its extent across.
        assert!(crest.runs_by(rect((-0.1, 0.2), (1.0, 2.0))));
        assert!(crest.runs_by(rect((0.05, 0.15), (1.0, 2.0))));
        // Farther beside it than it is wide, and with its middle beyond the range of the crest along.
        assert!(!crest.runs_by(rect((0.2, 0.3), (1.0, 2.0))));
        assert!(!crest.runs_by(rect((-0.1, 0.2), (5.5, 6.5))));
    }

    #[test]
    fn the_least_of_a_function_over_a_ribbon_is_that_of_its_parabola_across() {
        // g = 3 + T t + Λ t² / 2 across: least at t = −T / Λ where that lies in the ribbon, at the rim else.
        let proof = |tilt: f64, bend: f64| Proof {
            middle: Range::point(3.0),
            tilt,
            bend: Range::point(bend),
        };
        assert!((proof(1.0, 4.0).least() - (3.0 - 1.0 / 8.0)).abs() < 1e-12);
        assert!((proof(2.0, 1.0).least() - (3.0 - 2.0 + 0.5)).abs() < 1e-12);
        // Concave across: at the rim, lower by half the curvature.
        assert!((proof(1.0, -2.0).least() - (3.0 - 1.0 - 1.0)).abs() < 1e-12);
    }

    #[test]
    fn the_functions_of_matched_ribbons_hold_the_gap_between_them() {
        // A wavy surface over a cylinder: over a ribbon at an angle to the parameter lines of both, the gap by the
        // signed distance of the cylinder lies between the two functions from the matched ribbons, on the middle
        // line and over the whole ribbon, and they lie close: the bound of what the matched points miss is of the
        // second order in their distance.
        let surface = graph(
            |x, y| 0.01 + x * x / 30.0 + 0.002 * x * y + 0.001 * y * y,
            vec![-5.0, -2.5, 0.0, 2.5, 5.0],
        );
        let cylinder = roller(8.0, 0.0);
        let level = cylinder.implicit().expect("a signed distance");
        let feet = Box2::new(Vec2::new(-1.0, -20.0), Vec2::new(1.0, 20.0));
        let (centre, along, across) = (Vec2::new(0.1, 0.4), Vec2::new(0.02, 0.2), Vec2::new(0.05, 0.0));
        let ribbon = Ribbon::of(&surface, centre, along, across).expect("bounds of the derivatives");
        let exact = Gap::new(&surface, Other::Distance(level), 1.0);
        let general = Gap::new(&surface, Other::Foot(&cylinder, feet), 1.0);
        let enclosure = general.enclosure(&ribbon, None).expect("a matched ribbon");
        let proof = enclosure.certificate.proof();
        let (lowest, highest) = (
            proof.middle.lo() - enclosure.missed.on_line(),
            proof.middle.hi() + enclosure.missed.on_line(),
        );
        let mut widest: f64 = 0.0;
        for k in 0..=8 {
            let s = -1.0 + 0.25 * k as f64;
            let on_line = exact.jet(centre + along * s, None).expect("a jet").value;
            assert!(
                lowest <= on_line && on_line <= highest,
                "{on_line} in {lowest} to {highest}"
            );
            widest = widest.max(highest - on_line).max(on_line - lowest);
        }
        // Over the whole ribbon: at its corners and the middles of its sides.
        let least = proof.least() - enclosure.missed.over_whole();
        for (s, t) in [
            (-1.0, -1.0),
            (1.0, -1.0),
            (-1.0, 1.0),
            (1.0, 1.0),
            (0.0, -1.0),
            (0.0, 1.0),
        ] {
            let at = exact.jet(centre + along * s + across * t, None).expect("a jet").value;
            assert!(least <= at, "{at} above {least}");
        }
        // What the function of the certificate misses of the gap is small against the tolerance.
        assert!(
            enclosure.missed.on_line() < TOL / 16.0 && enclosure.missed.over_whole() < TOL / 4.0,
            "{:?}",
            enclosure.missed
        );
        // The gap changes by 6 · 10⁻⁴ along the line; the functions hold it to a fraction of the tolerance beyond.
        let change = exact.jet(centre + along, None).expect("a jet").value
            - exact.jet(centre - along, None).expect("a jet").value;
        assert!(widest < change.abs() + TOL / 4.0, "{widest} against {change}");
        // The curvature across is that of the gap, within a tenth.
        let bend = exact.jet(centre, None).expect("a jet").second[0] * across.x * across.x;
        assert!(
            proof.bend.lo() > 0.9 * bend && proof.bend.hi() < 1.1 * bend,
            "{:?} about {bend}",
            proof.bend
        );
        // The order: that of the ribbon of P, less one for the normal of the other surface.
        assert_eq!(enclosure.certificate.order, ribbon.order() - 1);
    }

    /// Two surfaces without a signed distance, a shallow bowl over a hill ten times as curved across x: the gap has a
    /// crest near x = 0.03, where the slopes of both agree, and nearly all of its curvature across comes from the
    /// hill, the surface the feet lie on.
    fn bowl_over_a_hill() -> (Surface, Surface) {
        let breaks = || vec![-5.0, -2.5, 0.0, 2.5, 5.0];
        let bowl = graph(|x, y| 0.01 + x * x / 200.0 + 0.001 * y * y, breaks());
        let hill = graph(|x, y| 0.003 * x - x * x / 20.0 + 0.0005 * x * y, breaks());
        (bowl, hill)
    }

    /// A foot found by Newton within the accuracy of a projection stays where the search started, where the start
    /// already lies within it; the gap is measured at the foot refined, so its value and its slope do not depend on
    /// the start. Unrefined, the slopes from starts a quarter of the accuracy apart differed by that times the
    /// curvature of the other surface, 10⁻¹⁰ here.
    #[test]
    fn the_slope_of_a_gap_measured_at_a_foot_does_not_depend_on_where_the_search_of_the_foot_started() {
        let (bowl, hill) = bowl_over_a_hill();
        let gap = Gap::new(&bowl, Other::Foot(&hill, square()), 1.0);
        let uv = Vec2::new(0.3, 0.7);
        let wanted = gap.jet(uv, None).expect("a jet from the nearest point");
        let foot = wanted.foot.expect("measured at a foot");
        for (du, dv) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0), (0.7, -0.7)] {
            let start = foot + Vec2::new(du, dv) * (PROJECTION_TARGET / 4.0);
            let jet = gap.jet(uv, Some(start)).expect("a jet from a start beside the foot");
            assert!(
                (jet.first - wanted.first).length() < 1e-14 && (jet.value - wanted.value).abs() < 1e-15,
                "from {start:?}: {:?} against {:?}",
                (jet.value, jet.first),
                (wanted.value, wanted.first)
            );
            assert!((jet.foot.expect("measured at a foot") - foot).length() < 1e-13);
        }
    }

    /// The point of a crest is the root of the slope of the gap across; Newton finds it to the resolution of the
    /// parameter whatever foot the search of the first foot starts from, as it does on a signed distance. With feet
    /// that stay where they were found, the slope was that of the bowl alone between two moves of a foot, a tenth of
    /// the slope of the gap, and the steps shrank by a tenth each instead of settling.
    #[test]
    fn the_point_of_a_crest_between_surfaces_without_a_signed_distance_is_found_from_any_foot_beside_the_first() {
        let (bowl, hill) = bowl_over_a_hill();
        let uv = Vec2::new(0.3, 0.7);
        let (gap, across) = Gap::across(&bowl, Other::Foot(&hill, square()), uv, None).expect("convex across");
        assert_eq!(across, ParameterAxis::U);
        let limits = (-5.0, 5.0);
        let wanted = gap
            .valley(across, uv.y, uv.x, limits, 0.0, None)
            .expect("a point of the crest");
        // The slopes of both agree at the crest, to the first order in them: x / 100 = 0.003 − x / 10 + 0.0005 · y.
        assert!((wanted.t - (0.003 + 0.0005 * uv.y) / 0.11).abs() < 1e-4, "{}", wanted.t);
        let foot = wanted.foot.expect("measured at a foot");
        for k in -8..=8 {
            let start = foot + Vec2::new(1.0, 0.5) * (f64::from(k) * PROJECTION_TARGET / 8.0);
            let found = gap
                .valley(across, uv.y, wanted.t + 1e-7, limits, 0.0, Some(start))
                .unwrap_or_else(|| panic!("the crest is lost from the foot {start:?}"));
            assert!((found.t - wanted.t).abs() < 1e-11, "{} against {}", found.t, wanted.t);
        }
    }

    #[test]
    fn a_ribbon_whose_feet_leave_the_other_surface_has_no_enclosure() {
        let surface = graph(|x, _| x * x / 50.0, vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        let cylinder = roller(8.0, 0.0);
        let ribbon = Ribbon::of(&surface, Vec2::new(0.0, 0.4), Vec2::new(0.0, 0.2), Vec2::new(0.05, 0.0))
            .expect("bounds of the derivatives");
        // The feet are sought along the cylinder up to 0.5 only: the centre of the ribbon has one, and the gap its
        // enclosure; with the range ending before the centre, none.
        let within = |v1: f64| Box2::new(Vec2::new(-1.0, -20.0), Vec2::new(1.0, v1));
        let gap = |feet: Box2| Gap::new(&surface, Other::Foot(&cylinder, feet), 1.0);
        assert!(gap(within(20.0)).enclosure(&ribbon, None).is_some());
        assert!(gap(within(0.3)).enclosure(&ribbon, None).is_none());
    }

    /// A trough z = (x − slant · y)² / 50 over the ground: its lowest line, where it touches the ground, runs along
    /// x = slant · y. Over the half x ≥ 0 of the square that line lies in the range for y > 0 and beyond the rim x = 0
    /// for y < 0, by −slant · y; the zone of the touch is √(2 τ · 25).
    fn slanted_trough(slant: f64) -> Surface {
        graph(
            move |x, y| (x - slant * y) * (x - slant * y) / 50.0,
            vec![-5.0, -2.5, 0.0, 2.5, 5.0],
        )
    }

    /// A crest followed from a start a few nanometres before the end of the range along it: its last step, to that
    /// end, is far shorter than the tolerance in space, its other steps a good part of the range. Its curve runs from
    /// end to end on the crest within the accuracy of the crest, as that of the same crest followed from the middle of
    /// the range does.
    #[test]
    fn the_curve_of_a_crest_whose_last_step_is_shorter_than_the_tolerance_lies_on_the_crest_from_end_to_end() {
        use pm_geometry::PCurveEval;
        // A trough whose crest bends in the parameter plane: along x = 0.1 y + 0.02 y².
        let bent = |y: f64| 0.1 * y + 0.02 * y * y;
        let surface = graph(
            move |x, y| (x - bent(y)) * (x - bent(y)) / 50.0,
            vec![-5.0, -2.5, 0.0, 2.5, 5.0],
        );
        let plane = ground(0.0);
        let level = plane.implicit().expect("a signed distance");
        let end = 2.0;
        let range = Box2::new(Vec2::new(-5.0, -2.0), Vec2::new(5.0, end));
        let curve_from = |y: f64| {
            let start = Vec2::new(bent(y), y);
            let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
            let crest = Crest::follow(gap, across, start, range, [None; 2], ANYWHERE, TOL).expect("a crest");
            assert_eq!(crest.range(), (-2.0, end));
            let pieces = crest.curves_over(-2.0, end);
            let [(a, b, CrestCurve::Spline(curve))] = &pieces[..] else {
                panic!("one spline: {pieces:?}");
            };
            assert_eq!((*a, *b), (-2.0, end));
            // On the crest within its accuracy, at the narrowest zone of the touch: ∂ₜₜ g = 2 / 50 throughout.
            let accuracy = CREST_ACCURACY * sqrt(2.0 * TOL * 25.0);
            for k in 0..=400 {
                let y = -2.0 + (end + 2.0) * f64::from(k) / 400.0;
                let off = (curve.eval(y) - crest.at(y)).length();
                assert!(
                    off < accuracy,
                    "{off} off the crest at {y}, starting {} before the end",
                    end - start.y
                );
            }
            (crest.nodes.len(), curve.clone())
        };
        // The general case: steps that are a good part of the range.
        let (_, general) = curve_from(0.3);
        for before in [5e-9, 2e-9, 7e-10] {
            // The last step is the one to the end: a node at its middle and one at the end, within 10⁻⁸ of the start.
            let (count, curve) = curve_from(end - before);
            assert!(count >= 3, "{count} nodes");
            for k in 0..=40 {
                let y = -2.0 + (end + 2.0) * f64::from(k) / 40.0;
                let apart = (curve.eval(y) - general.eval(y)).length();
                assert!(apart < 1e-6, "{apart} from the curve of the general case at {y}");
            }
        }
    }

    /// The half of the square with x ≥ 0.
    fn half() -> Box2 {
        Box2::new(Vec2::new(0.0, -5.0), Vec2::new(5.0, 5.0))
    }

    /// The point of a crest on a line across is the place of the least gap within the range: where the gap has its
    /// least value beyond a rim, the rim, with the gap and its derivatives along the rim there; none where the gap
    /// falls farther beyond the rim than a crest along it may.
    #[test]
    fn the_point_of_a_crest_is_held_at_a_rim_beyond_which_the_gap_has_its_least_value() {
        let surface = slanted_trough(0.02);
        let level = ground(0.0);
        let level = level.implicit().expect("a signed distance");
        let (gap, across) = Gap::across(&surface, Other::Distance(level), Vec2::new(0.3, 0.7), None).expect("convex");
        assert_eq!(across, ParameterAxis::U);
        let limits = (0.0, 5.0);
        let at = |y: f64, dip: f64| gap.valley(across, y, 0.3, limits, dip, None);
        // Inside the range: free, on the lowest line, where the gap vanishes.
        let free = at(2.5, held_dip(TOL)).expect("a point of the crest");
        assert_eq!(free.held, Held::Free);
        assert!((free.t - 0.05).abs() < 1e-9 && free.gap.abs() < 1e-12, "{free:?}");
        assert!((free.turn - 0.02).abs() < 1e-9, "{free:?}");
        // Beyond the rim by 0.05: held at x = 0, where the gap is 0.05² / 50 and changes along the rim as the gap does.
        let held = at(-2.5, held_dip(TOL)).expect("a point on the rim");
        assert_eq!(held.held, Held::Lower);
        assert_eq!(held.t, 0.0);
        assert!((held.gap - 0.05 * 0.05 / 50.0).abs() < 1e-12, "{held:?}");
        // g = (0.02 y)² / 50 on the rim: g′ = 2 · 0.0004 y / 50, g″ = 0.0008 / 50.
        assert!((held.slope + 2.0 * 0.0004 * 2.5 / 50.0).abs() < 1e-12, "{held:?}");
        assert!(
            (held.bend - 0.0008 / 50.0).abs() < 1e-12 && held.turn == 0.0,
            "{held:?}"
        );
        // The same place with less allowed than the gap falls beyond the rim (0.05² / 50): no point of a crest.
        assert!(at(-2.5, 0.04 * 0.04 / 50.0).is_none());
        // Against the general case: over a range that holds the lowest line, the point is free there.
        let general = gap
            .valley(across, -2.5, 0.3, (-5.0, 5.0), held_dip(TOL), None)
            .expect("a point of the crest");
        assert_eq!(general.held, Held::Free);
        assert!(
            (general.t + 0.05).abs() < 1e-9 && general.gap.abs() < 1e-12,
            "{general:?}"
        );
    }

    /// A crest that leaves the range across a rim runs on along that rim: one crest over the whole range, and its band
    /// is that of the least gap within the range. Over the half x ≥ 0 the trough touches the ground along its lowest
    /// line for y > 0, and for y < 0 along the rim for as long as the gap there, (0.02 y)² / 50, stays within the
    /// tolerance: down to y = −√(50 τ) / 0.02 = −1.58.
    #[test]
    fn a_crest_runs_along_a_rim_where_the_gap_has_its_least_value_beyond_it() {
        let surface = slanted_trough(0.02);
        let other = ground(0.0);
        let level = other.implicit().expect("a signed distance");
        let (gap, across) = Gap::across(&surface, Other::Distance(level), Vec2::new(0.3, 0.7), None).expect("convex");
        let crest = Crest::follow(gap, across, Vec2::new(0.3, 0.7), half(), [None; 2], ANYWHERE, TOL).expect("a crest");
        assert_eq!(crest.range(), (-5.0, 5.0));
        for node in &crest.nodes {
            let wanted = if node.s < -1e-9 {
                Held::Lower
            } else if node.s > 1e-9 {
                Held::Free
            } else {
                node.held
            };
            assert_eq!(node.held, wanted, "{node:?}");
            assert!((node.t - (0.02 * node.s).max(0.0)).abs() < 1e-9, "{node:?}");
        }
        let parts = crest.band().expect("decided");
        let [CrestPart::Along { s0, s1, gap }] = parts[..] else {
            panic!("one touch along the crest, got {parts:?}");
        };
        let border = -sqrt(50.0 * TOL) / 0.02;
        assert!((s0 - border).abs() < 1e-6 && (s1 - 5.0).abs() < 1e-9, "{parts:?}");
        assert!(
            gap.lo() <= 0.0 && gap.hi() >= TOL * (1.0 - 1e-6) && gap.hi() <= TOL * 1.01,
            "{gap:?}"
        );
        // Against the general case: over the whole square the crest is the lowest line, free, a touch along all of
        // it; where that line lies in the half, both are the same touch.
        let (general, _) = band(&surface, &other, Vec2::new(0.3, 0.7), square());
        let [CrestPart::Along { s0: g0, s1: g1, .. }] = general[..] else {
            panic!("one touch along the crest, got {general:?}");
        };
        assert!((g0 + 5.0).abs() < 1e-9 && (g1 - 5.0).abs() < 1e-9, "{general:?}");
        // The curve of a stretch: the rim where the crest runs along it, the spline where it is free, and no one
        // curve over a stretch that is partly the one and partly the other.
        assert!(matches!(crest.curve_over(border, -0.5), Some(CrestCurve::Rim(at)) if at == 0.0));
        assert!(matches!(crest.curve_over(1.0, 5.0), Some(CrestCurve::Spline(_))));
        assert!(crest.curve_over(border, 5.0).is_none());
        // Piece by piece: the rim up to where the lowest line enters the half, at y = 0, and that line from there, on
        // its side of the rim all the way.
        use pm_geometry::PCurveEval;
        let pieces = crest.curves_over(border, 5.0);
        let [(r0, r1, CrestCurve::Rim(at)), (l0, l1, CrestCurve::Spline(line))] = &pieces[..] else {
            panic!("the rim, then the line: {pieces:?}");
        };
        assert!(
            *at == 0.0 && (r0 - border).abs() < 1e-12 && r1.abs() < 1e-6,
            "{r0} to {r1}"
        );
        assert!((l0 - r1).abs() < 1e-12 && (l1 - 5.0).abs() < 1e-12, "{l0} to {l1}");
        for k in 0..=50 {
            let y = l0 + (l1 - l0) * f64::from(k) / 50.0;
            let uv = line.eval(y);
            assert!(
                (uv.x - 0.02 * y).abs() < 1e-7 && (uv.y - y).abs() < 1e-12,
                "{uv:?} at {y}"
            );
            assert!(uv.x >= -1e-9, "beyond the rim at {y}: {}", uv.x);
        }
        // A stretch with one curve is that curve.
        assert!(matches!(&crest.curves_over(1.0, 5.0)[..], [(a, b, CrestCurve::Spline(_))] if *a == 1.0 && *b == 5.0));
    }

    /// Two surfaces that touch along a rim of the range, the lowest line of the one now inside the rim, now beyond
    /// it by less than the crest is known to (0.003 against a zone of 0.03): the search gives the touch along the
    /// rim as one branch, as it does over a range that holds the whole line.
    #[test]
    fn a_touch_along_a_rim_about_which_the_lowest_line_weaves_is_one_branch_along_the_rim() {
        use pm_geometry::CurveEval;

        use crate::{BranchEnds, Contact, GeometricAlgorithmsSurface, Hints, SearchRegion};
        // The lowest line at x = 0.003 · (y³ / 25 − y) · 2.6: zero at y = −5, 0, 5, at most 0.003 · 5 from the rim.
        let weave = |y: f64| 0.003 * 2.6 * (y * y * y / 25.0 - y) / 5.0;
        let surface = graph(
            move |x, y| (x - weave(y)) * (x - weave(y)) / 50.0,
            vec![-5.0, -2.5, 0.0, 2.5, 5.0],
        );
        let other = ground(0.0);
        let space = pm_numerics::Box3::new(Vec3::new(-6.0, -6.0, -1.0), Vec3::new(6.0, 6.0, 1.0));
        let plane_range = Box2::new(Vec2::new(-6.0, -6.0), Vec2::new(6.0, 6.0));
        for (range, name) in [(half(), "the half"), (square(), "the square")] {
            let region = SearchRegion {
                uv_a: range,
                uv_b: plane_range,
                space,
            };
            let x = surface
                .intersect(&other, &region, &Hints::default(), TOL)
                .expect("answered");
            assert!(x.uncertain.is_empty(), "{name}: {:?}", x.uncertain);
            let touches: Vec<_> = x.branches.iter().filter(|b| b.contact == Contact::Tangential).collect();
            assert_eq!(touches.len(), 1, "{name}: {} branches", x.branches.len());
            assert_eq!(x.branches.len(), 1, "{name}");
            let touch = touches[0];
            assert!(matches!(touch.ends, BranchEnds::Open(..)), "{name}");
            let (from, to) = (touch.curve.eval(touch.t0), touch.curve.eval(touch.t1));
            let (low, high) = if from.y < to.y { (from, to) } else { (to, from) };
            assert!(
                (low.y + 5.0).abs() < 1e-6 && (high.y - 5.0).abs() < 1e-6,
                "{name}: {low:?} to {high:?}"
            );
            for k in 0..=16 {
                let p = touch.curve.eval(touch.t0 + (touch.t1 - touch.t0) * f64::from(k) / 16.0);
                assert!(p.z.abs() <= TOL + touch.deviation, "{name}: {p:?}");
                if name == "the half" {
                    assert!(p.x.abs() < 1e-9, "{name}: off the rim at {p:?}");
                }
            }
        }
    }

    /// Two surfaces that touch along a line which enters the range across a rim: within the range the touch runs
    /// along the rim for as long as the gap there stays within the tolerance, and along the line from where it
    /// enters. The search gives both pieces, the rim from y = −1.58 to 0 and the line x = 0.02 y from there to 5, and
    /// leaves nothing undecided; over a range that holds the whole line, the one branch along it.
    #[test]
    fn a_touch_along_a_line_that_enters_the_range_across_a_rim_is_the_rim_and_then_the_line() {
        use pm_geometry::CurveEval;

        use crate::{Contact, GeometricAlgorithmsSurface, Hints, SearchRegion};
        let surface = slanted_trough(0.02);
        let other = ground(0.0);
        let space = pm_numerics::Box3::new(Vec3::new(-6.0, -6.0, -1.0), Vec3::new(6.0, 6.0, 1.0));
        let plane_range = Box2::new(Vec2::new(-6.0, -6.0), Vec2::new(6.0, 6.0));
        let asked = |range: Box2| {
            let region = SearchRegion {
                uv_a: range,
                uv_b: plane_range,
                space,
            };
            let x = surface
                .intersect(&other, &region, &Hints::default(), TOL)
                .expect("answered");
            assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
            assert!(x.branches.iter().all(|b| b.contact == Contact::Tangential));
            // Per branch its ends, the lower y first.
            let mut ends: Vec<(Vec3, Vec3)> = x
                .branches
                .iter()
                .map(|b| {
                    let (from, to) = (b.curve.eval(b.t0), b.curve.eval(b.t1));
                    if from.y < to.y { (from, to) } else { (to, from) }
                })
                .collect();
            ends.sort_by(|p, q| p.0.y.total_cmp(&q.0.y));
            for b in &x.branches {
                for k in 0..=16 {
                    let p = b.curve.eval(b.t0 + (b.t1 - b.t0) * f64::from(k) / 16.0);
                    assert!(p.z.abs() <= TOL + b.deviation, "{p:?}");
                    assert!(range.min.x - 1e-9 <= p.x, "beyond the rim: {p:?}");
                }
            }
            ends
        };
        // The general case: the whole line.
        let whole = asked(square());
        assert_eq!(whole.len(), 1);
        assert!(
            (whole[0].0.y + 5.0).abs() < 1e-6 && (whole[0].1.y - 5.0).abs() < 1e-6,
            "{whole:?}"
        );
        // Over the half: the rim, then the line.
        let border = -sqrt(50.0 * TOL) / 0.02;
        let pieces = asked(half());
        assert_eq!(pieces.len(), 2, "{pieces:?}");
        let (rim, line) = (pieces[0], pieces[1]);
        assert!((rim.0.y - border).abs() < 1e-4 && rim.0.x.abs() < 1e-9, "{rim:?}");
        assert!(rim.1.y.abs() < 1e-4 && rim.1.x.abs() < 1e-9, "{rim:?}");
        assert!(line.0.dist(rim.1) < TOL, "the line begins where the rim ends: {line:?}");
        assert!(
            (line.1.y - 5.0).abs() < 1e-6 && (line.1.x - 0.1).abs() < 1e-6,
            "{line:?}"
        );
    }

    /// A trough z = x² (1 + 0.18 y) / 50 on the ground: it touches along x = 0, and its curvature across grows with
    /// y, from a tenth at y = −5 to 1.9 at y = 5. The zone of the touch, √(50 τ / (1 + 0.18 y)), narrows with it.
    fn narrowing_trough() -> Surface {
        graph(|x, y| x * x * (1.0 + 0.18 * y) / 50.0, vec![-5.0, -2.5, 0.0, 2.5, 5.0])
    }

    /// The zone of the touch of [`narrowing_trough`] at y.
    fn narrowing_zone(y: f64) -> f64 {
        sqrt(50.0 * TOL / (1.0 + 0.18 * y))
    }

    /// One crest runs as far as the zone of its touch stays within a factor of two of that at its start: from y =
    /// 0.7, down to where the curvature across is a quarter of that there, and up to the end of the range, where it
    /// has not yet grown fourfold. The stretch beyond is a crest of its own from a start there.
    #[test]
    fn a_crest_ends_where_the_zone_of_its_touch_has_doubled() {
        let surface = narrowing_trough();
        let other = ground(0.0);
        let level = other.implicit().expect("a signed distance");
        let follow = |start: Vec2| {
            let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
            Crest::follow(gap, across, start, square(), [None; 2], ANYWHERE, TOL).expect("a crest")
        };
        let crest = follow(Vec2::new(0.3, 0.7));
        // 1 + 0.18 y = (1 + 0.18 · 0.7) / 4.
        let wanted = ((1.0 + 0.18 * 0.7) / 4.0 - 1.0) / 0.18;
        let (lo, hi) = crest.range();
        assert!(
            (lo - wanted).abs() < 1e-6 && (hi - 5.0).abs() < 1e-9,
            "{lo} to {hi}, wanted from {wanted}"
        );
        let (narrowest, widest) = crest.zones_over(lo, hi);
        assert!((widest - narrowing_zone(lo)).abs() < 1e-9 && (narrowest - narrowing_zone(5.0)).abs() < 1e-9);
        assert!(widest <= 2.0 * narrowing_zone(0.7) * (1.0 + 1e-9));
        // Beyond its end: a crest of its own, to the end of the range.
        let beyond = follow(Vec2::new(0.3, -4.5));
        let (lo, hi) = beyond.range();
        assert!((lo + 5.0).abs() < 1e-9 && hi > wanted, "{lo} to {hi}");
    }

    /// What a crest explains across is told in zones of the touch at the place asked: beside the wide end of its
    /// touch farther than beside the narrow end. A small rectangle six zones of its own place from the crest is
    /// explained at either end; at the narrow end one as far out as six zones of the wide end is not.
    #[test]
    fn a_crest_explains_as_far_across_as_the_zone_of_the_touch_at_each_place_asks() {
        let surface = narrowing_trough();
        let other = ground(0.0);
        let level = other.implicit().expect("a signed distance");
        let start = Vec2::new(0.3, 0.7);
        let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
        let crest = Crest::follow(gap, across, start, square(), [None; 2], ANYWHERE, TOL).expect("a crest");
        assert!(matches!(crest.band().expect("decided")[..], [CrestPart::Along { .. }]));
        let (wide, narrow) = (-3.5, 4.5);
        assert!(narrowing_zone(wide) > 2.0 * narrowing_zone(narrow));
        let beside = |y: f64, x: f64| Box2::new(Vec2::new(x, y), Vec2::new(x + 1e-6, y + 1e-6));
        for y in [wide, narrow] {
            assert!(
                crest.explains(beside(y, 6.0 * narrowing_zone(y))),
                "six zones beside the crest at {y}"
            );
            assert!(
                crest.explains(beside(y, -6.0 * narrowing_zone(y))),
                "six zones beside the crest at {y}"
            );
            assert!(
                !crest.explains(beside(y, 9.0 * narrowing_zone(y))),
                "nine zones beside the crest at {y}"
            );
        }
        assert!(!crest.explains(beside(narrow, 6.0 * narrowing_zone(wide))));
        // The rectangle that holds what the crest explains over a stretch reaches as far as its widest zone asks.
        let hull = crest.explained_over(wide, narrow);
        assert!(hull.contains(Vec2::new(6.0 * narrowing_zone(wide), wide)));
    }

    /// A trough tilted along its lowest line, z = x² / 50 + y / 1000, through the ground: the least gap crosses zero
    /// at y = 0, and below it the trough cuts through the ground along x = ±√(−y / 20). Over a strip from the lowest
    /// line to x = 0.025, narrower than the zone of the touch (0.032), the branch crosses the strip within the zone
    /// of that turn, from the far rim at y = −0.0125 to the lowest line, which is the near rim: no stretch below the
    /// band holds it. It is traced from where it leaves through the far rim and ends where the least gap vanishes on
    /// the near one. Over a wider part it is the same branch, longer, and over both sides it turns round there.
    #[test]
    fn a_branch_across_a_strip_narrower_than_the_zone_of_a_touch_is_traced_from_the_rim_it_leaves_through() {
        use pm_geometry::CurveEval;

        use crate::{BranchEnds, Contact, GeometricAlgorithmsSurface, Hints, SearchRegion};
        let surface = graph(|x, y| x * x / 50.0 + y / 1000.0, vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        let other = ground(0.0);
        let space = pm_numerics::Box3::new(Vec3::new(-6.0, -6.0, -1.0), Vec3::new(6.0, 6.0, 1.0));
        assert!(
            sqrt(50.0 * TOL) > 0.025,
            "the strip is narrower than the zone of the touch"
        );
        // Per range across: where the branch ends, as (x, y).
        let cases = [
            ((0.0, 0.025), [(0.025, -0.0125), (0.0, 0.0)]),
            ((0.0, 0.2), [(0.2, -0.8), (0.0, 0.0)]),
            ((-0.2, 0.2), [(0.2, -0.8), (-0.2, -0.8)]),
        ];
        for ((x0, x1), wanted) in cases {
            let region = SearchRegion {
                uv_a: Box2::new(Vec2::new(x0, -5.0), Vec2::new(x1, 5.0)),
                uv_b: Box2::new(Vec2::new(-6.0, -6.0), Vec2::new(6.0, 6.0)),
                space,
            };
            let x = surface
                .intersect(&other, &region, &Hints::default(), TOL)
                .expect("answered");
            assert!(x.uncertain.is_empty(), "x in [{x0}, {x1}]: {:?}", x.uncertain);
            let [branch] = &x.branches[..] else {
                panic!("x in [{x0}, {x1}]: one branch, got {}", x.branches.len());
            };
            assert_eq!(branch.contact, Contact::Transversal);
            assert!(matches!(branch.ends, BranchEnds::Open(..)));
            let ends = [branch.curve.eval(branch.t0), branch.curve.eval(branch.t1)];
            for (x, y) in wanted {
                let at = Vec3::new(x, y, 0.0);
                assert!(
                    ends.iter().any(|end| end.dist(at) < 1e-5),
                    "x in [{x0}, {x1}]: an end at {at:?}, got {ends:?}"
                );
            }
            // On the curve −y = 20 x², in the ground.
            for k in 0..=16 {
                let p = branch
                    .curve
                    .eval(branch.t0 + (branch.t1 - branch.t0) * f64::from(k) / 16.0);
                assert!(
                    (p.y + 20.0 * p.x * p.x).abs() < 1e-4 && p.z.abs() < TOL,
                    "x in [{x0}, {x1}]: {p:?}"
                );
            }
        }
    }

    /// The outline of the parts of a band: per part its kind and the places that tell it.
    fn outlines(parts: &[CrestPart]) -> Vec<(&'static str, (f64, f64))> {
        parts.iter().map(outline).collect()
    }

    /// A crest whose ribbons are cut to the domain of its surface decides its band as one with ribbons about the
    /// crest does: a touch along the whole crest, a touch that ends where the gap leaves the band along a rim, and
    /// the place where the least gap crosses zero on a tilted trough.
    #[test]
    fn the_band_over_ribbons_cut_to_the_domain_is_the_band_over_ribbons_about_the_crest() {
        let tilted = graph(|x, y| x * x / 50.0 + y / 1000.0, vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        let cases: [(Surface, Box2); 3] = [
            (slanted_trough(0.02), square()),
            (slanted_trough(0.02), half()),
            (tilted, square()),
        ];
        for (surface, range) in cases {
            let other = ground(0.0);
            let level = other.implicit().expect("a signed distance");
            let start = Vec2::new(0.3, 0.7);
            let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
            let mut crest = Crest::follow(gap, across, start, range, [None; 2], ANYWHERE, TOL).expect("a crest");
            assert!(!crest.clipped, "the graph runs on beyond the square");
            let about = outlines(&crest.band().expect("decided"));
            crest.clipped = true;
            let cut = outlines(&crest.band().expect("decided over the ribbons cut to the domain"));
            assert_eq!(about.len(), cut.len(), "{about:?} against {cut:?}");
            for (p, q) in about.iter().zip(&cut) {
                assert_eq!(p.0, q.0, "{about:?} against {cut:?}");
                assert!(
                    (p.1.0 - q.1.0).abs() < 1e-6 && (p.1.1 - q.1.1).abs() < 1e-6,
                    "{about:?} against {cut:?}"
                );
            }
            assert!(!about.is_empty());
        }
    }

    /// Between every two neighbouring nodes of a crest the cubic through their places and slopes lies within the
    /// accuracy of the crest at their middle: on a crest that swings by six zones of its touch, and on one held at
    /// a rim over half its length.
    #[test]
    fn the_cubic_between_two_neighbouring_nodes_of_a_crest_lies_within_its_accuracy_at_their_middle() {
        let swing = |y: f64| 0.2 * (y * y * y / 25.0 - y) / 5.0;
        let swinging = graph(
            move |x, y| (x - swing(y)) * (x - swing(y)) / 50.0,
            vec![-5.0, -2.5, 0.0, 2.5, 5.0],
        );
        for (surface, range) in [(swinging, square()), (slanted_trough(0.02), half())] {
            let other = ground(0.0);
            let level = other.implicit().expect("a signed distance");
            let start = Vec2::new(0.3, 0.7);
            let (gap, across) = Gap::across(&surface, Other::Distance(level), start, None).expect("convex across");
            let crest = Crest::follow(gap, across, start, range, [None; 2], ANYWHERE, TOL).expect("a crest");
            assert!(crest.nodes.len() > 4);
            for pair in crest.nodes.windows(2) {
                let (p, q) = (pair[0], pair[1]);
                let middle = p.s + (q.s - p.s) / 2.0;
                let on_cubic = hermite((p.s, p.t, p.turn), (q.s, q.t, q.turn), middle).0;
                let on_crest = crest.valley(middle).expect("a point of the crest").t;
                let zone = sqrt(2.0 * TOL / p.across.min(q.across));
                assert!(
                    (on_cubic - on_crest).abs() <= CREST_ACCURACY * zone,
                    "between {} and {}: {on_cubic} against {on_crest}",
                    p.s,
                    q.s
                );
            }
        }
    }

    #[test]
    fn the_cubic_through_two_points_and_slopes_has_them() {
        let (a, b) = ((1.0, 2.0, 0.5), (3.0, -1.0, 2.0));
        assert_eq!(hermite(a, b, 1.0), (2.0, 0.5));
        let (value, slope) = hermite(a, b, 3.0);
        assert!((value + 1.0).abs() < 1e-12 && (slope - 2.0).abs() < 1e-12);
    }
}
