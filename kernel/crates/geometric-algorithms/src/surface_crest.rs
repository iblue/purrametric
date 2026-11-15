//! The band of two surfaces along a crest: where a surface P and a surface with a signed distance d come within the
//! tolerance τ of each other without crossing cleanly (a touch along a curve, a touch in a point, a shallow cut, the
//! crossing of two branches), decided along the curve on which their distance is extremal across.
//!
//! **The gap and its crest.** g = σ · d ∘ S_P over the parameter plane of P, with σ = ±1 the side from which P comes
//! near, so that g is convex across the touch. Across is one of the parameters of P, t, along the other, s. The crest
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
//! where a range of P ends, where g is no longer convex across, or where m lies clearly beyond the band on a side
//! ([`CREST_FAR`] tolerances) and moves farther from it: there the surfaces part or cut cleanly, and the search of the
//! intersection decides.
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
//! **What the search takes.** The part of the ribbon that every certificate covers holds nothing but what the band
//! says ([`Crest::explains`]): the subdivision drops its pieces there. A stretch of the band is a touch along the
//! crest, as a curve on P ([`Crest::pcurve`]); a stretch between two parts over which the least gap lies below the
//! band has the two crossings beside the crest ([`Crest::below`], [`Crest::crossings`]).
//!
//! Decision: the structure of the band along the crest, in one dimension, not over cells of the parameter plane. A
//! cell proves g beyond the band by a bound of the first order only where it is as small as the zone of the touch,
//! √(2τ / λ) for a curvature λ of the gap, a few hundredths of a millimetre, along the whole touch: thousands of cells
//! per 100 mm, and each new pair of surfaces ran into the limit of the search. Along the crest a part is as long as
//! the Taylor polynomial of the ribbon holds the surface to a fraction of τ, millimetres. Rejected: bounds of g along
//! the crest from the lengths of the derivatives of the surface (they lose the cancellation that makes g flat along a
//! touch: 10³ to 10⁸ times the true variation, measured); cells in the parameter plane, for their number.

use std::cmp::Ordering;

use std::sync::Arc;

use pm_geometry::{
    Implicit, NurbsCurve2, PCurve, ParameterAxis, Pieces, Ribbon, SingularityKind, SplineEnds, Surface, SurfaceEval,
};
use pm_numerics::{
    Band, BandBounds, BandError, BandPart, Box2, Jet, MIN_FEATURE_FACTOR, Range, Roots, Vec2, Verdict, compare_exact,
    larger_exact, parameter_resolution_at, same_parameter, smaller_exact, sqrt,
};

use crate::PROJECTION_TARGET;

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

/// How many times the half width of the ribbon about a crest is doubled from [`RIBBON_ZONES`] zones while the gap
/// stays convex across it: ten, up to a thousand times the first width, from the zone of a touch (hundredths of a
/// millimetre) to the size of the surfaces. A choice of the search.
const RIBBON_DOUBLINGS: usize = 10;

/// The share of the curvature of the gap across at the crest that it must keep over a widened ribbon: a half, so that
/// the gap at the rim is at least half of what its curvature at the crest promises. A choice of the search.
const RIBBON_CONVEXITY: f64 = 0.5;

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

/// The least width of a part of the band of a crest, in parameter resolutions at the larger magnitude of the ends of
/// its range: two, as for the band of a curve, so that the halves of the narrowest part still halved are distinct
/// parameters.
const WIDTH_RESOLUTIONS: f64 = 2.0;

/// The sign of a certified bound against zero: the bound is the decision.
fn sign(bound: f64) -> Ordering {
    compare_exact(
        bound,
        0.0,
        "a certified bound against zero: the bound is the decision, and a bound of zero decides nothing",
    )
}

/// The gap g = σ · d ∘ S_P of a surface P from a surface with a signed distance d, see the module.
#[derive(Clone, Copy)]
pub(crate) struct Gap<'s> {
    surface: &'s Surface,
    level: Implicit<'s>,
    /// σ: 1 where P comes near from the side of positive d, −1 from the other.
    side: f64,
}

/// g at a point of the parameter plane of P with its derivatives up to the second order.
#[derive(Clone, Copy, Debug)]
struct GapJet {
    value: f64,
    /// (∂u g, ∂v g).
    first: Vec2,
    /// (∂uu g, ∂uv g, ∂vv g).
    second: [f64; 3],
}

/// A point of a crest: the place across, the least gap there and its derivatives along the crest.
#[derive(Clone, Copy, Debug)]
struct Valley {
    /// The parameter across at which ∂ₜ g = 0.
    t: f64,
    /// m, the gap there.
    gap: f64,
    /// m′ = ∂ₛ g there.
    slope: f64,
    /// m″ = ∂ₛₛ g − (∂ₛₜ g)² / ∂ₜₜ g there, the Schur complement of the second derivatives.
    bend: f64,
    /// ∂ₜₜ g there, positive.
    across: f64,
    /// c′, the slope of the crest in the parameter plane, −∂ₛₜ g / ∂ₜₜ g.
    turn: f64,
}

impl<'s> Gap<'s> {
    /// The gap of `surface` from the surface of `level`, on the side `side` (1 or −1).
    pub(crate) fn new(surface: &'s Surface, level: Implicit<'s>, side: f64) -> Gap<'s> {
        Gap { surface, level, side }
    }

    /// The gap that is convex across at `uv`, with the parameter across: of both sides and both parameters the one
    /// along which σ · ∂ₓₓ g is largest in the measure of space (over |S_x|², a curvature in 1/mm), where it is
    /// positive; empty where the second derivatives of the distance do not exist there or none is positive.
    ///
    /// # Cost
    /// One evaluation of the second derivatives of P and of the distance.
    pub(crate) fn across(surface: &'s Surface, level: Implicit<'s>, uv: Vec2) -> Option<(Gap<'s>, ParameterAxis)> {
        let gap = Gap::new(surface, level, 1.0);
        let jet = gap.jet(uv)?;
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
        let side = match sign(curvature(axis)) {
            Ordering::Greater => 1.0,
            Ordering::Less => -1.0,
            Ordering::Equal => return None,
        };
        Some((Gap::new(surface, level, side), axis))
    }

    /// g at `uv` with its derivatives up to the second order; empty where the distance has no second derivative there
    /// (on the axis of the other surface, on its middle circle).
    ///
    /// # Cost
    /// One evaluation of P to the second order, a signed distance and its second derivative.
    fn jet(&self, uv: Vec2) -> Option<GapJet> {
        let d = self.surface.derivatives(uv.x, uv.y, 2);
        let (distance, gradient) = self.level.signed_distance(d.at(0, 0));
        let hessian = self.level.second_derivative(d.at(0, 0))?;
        let (su, sv) = (d.at(1, 0), d.at(0, 1));
        let second = |a: pm_numerics::Vec3, b: pm_numerics::Vec3, ab: pm_numerics::Vec3| {
            self.side * (a.dot(hessian * b) + gradient.dot(ab))
        };
        Some(GapJet {
            value: self.side * distance,
            first: Vec2::new(gradient.dot(su), gradient.dot(sv)) * self.side,
            second: [
                second(su, su, d.at(2, 0)),
                second(su, sv, d.at(1, 1)),
                second(sv, sv, d.at(0, 2)),
            ],
        })
    }

    /// The point of the crest on the line across at `s`, from the start `t` across, within `limits` of the parameter
    /// across: Newton on ∂ₜ g = 0 along t. Empty where g is not convex across on the way, the steps leave the limits,
    /// or they do not settle within [`CREST_NEWTON_STEPS`].
    ///
    /// # Cost
    /// One jet of the gap per step.
    fn valley(&self, across: ParameterAxis, s: f64, mut t: f64, limits: (f64, f64)) -> Option<Valley> {
        let along = across.other();
        let outside = |t: f64| {
            compare_exact(t, limits.0, "a place across against the lower limit of its range") == Ordering::Less
                || compare_exact(t, limits.1, "a place across against the upper limit of its range")
                    == Ordering::Greater
        };
        // Nothing is evaluated beyond the limits: the surface may end there.
        if outside(t) {
            return None;
        }
        for _ in 0..CREST_NEWTON_STEPS {
            let uv = Vec2::ZERO
                .with_component(across.index(), t)
                .with_component(along.index(), s);
            let jet = self.jet(uv)?;
            let (g_t, g_s) = (jet.first.component(across.index()), jet.first.component(along.index()));
            let (g_tt, g_ss) = match across {
                ParameterAxis::U => (jet.second[0], jet.second[2]),
                ParameterAxis::V => (jet.second[2], jet.second[0]),
            };
            let g_st = jet.second[1];
            if sign(g_tt) != Ordering::Greater {
                return None;
            }
            let step = -g_t / g_tt;
            // Settled where the step no longer moves the parameter: the crest is where ∂ₜ g vanishes, to the resolution
            // of the parameter.
            if compare_exact(
                step.abs(),
                parameter_resolution_at(t.abs()),
                "a step of Newton against the resolution of its parameter, where it is settled",
            ) != Ordering::Greater
            {
                return Some(Valley {
                    t,
                    gap: jet.value,
                    slope: g_s,
                    bend: g_ss - g_st * g_st / g_tt,
                    across: g_tt,
                    turn: -g_st / g_tt,
                });
            }
            t += step;
            if outside(t) {
                return None;
            }
        }
        None
    }

    /// g over `ribbon` with its derivatives along s up to the order I − 1 and across up to J − 1, in the coordinates of
    /// the ribbon: the distance of the other surface in the arithmetic of jets of jets of ranges
    /// ([`Implicit::signed_distance_of`]), from the derivatives of P that `given` names, ∂ₛⁱ ∂ₜʲ S̃ per coordinate as a
    /// range, or nothing where the ribbon has no such derivative; the derivative ∂ₛⁱ ∂ₜʲ g is then valid where every
    /// derivative of P up to (i, j) was given.
    ///
    /// # Cost
    /// One distance on jets of jets, I · J numbers each: a product of two of them costs about I · (I + 1) · J ·
    /// (J + 1) / 4 products of ranges. No allocation.
    fn jets<const I: usize, const J: usize>(
        &self,
        given: impl Fn(usize, usize) -> Option<[Range; 3]>,
    ) -> Jet<Jet<Range, J>, I> {
        let zero = [Range::point(0.0); 3];
        let sets: [[[Range; 3]; J]; I] = std::array::from_fn(|i| std::array::from_fn(|j| given(i, j).unwrap_or(zero)));
        let point: [Jet<Jet<Range, J>, I>; 3] = std::array::from_fn(|c| {
            Jet::new(std::array::from_fn(|i| {
                Jet::new(std::array::from_fn(|j| sets[i][j][c]))
            }))
        });
        self.level.signed_distance_of(point).scaled(self.side)
    }
}

/// The derivatives of the gap along s kept by a certificate: up to the fourth, the order of the remainder of a cubic.
const ALONG: usize = 5;

/// What is proven of the gap g over a ribbon, in the coordinates of the ribbon (s and t in [−1, 1]): its Taylor
/// polynomial along the middle line about the centre with the remainder of Lagrange, for g and for its derivative
/// across, and enclosures of its second derivatives over the whole ribbon.
///
/// With n the order of the ribbon: `centre` holds ∂ₛⁱ ∂ₜʲ g at the centre for i + j < n, `line` enclosures of them over
/// the middle line for i + j ≤ n, and `whole` enclosures over the whole ribbon for i ≤ 1, j ≤ 3, as far as n reaches. A
/// function F = ∂ₛⁱ ∂ₜʲ g along the middle line is its Taylor polynomial of the degree n − 1 − i − j, from the
/// derivatives at the centre, plus ∂ₛⁿ⁻ʲ ∂ₜʲ g at some place of the line times sᵏ / k! for k = n − i − j
/// ([`Certificate::along`]). Over the whole ribbon a derivative is that on the middle line plus its derivative across
/// somewhere in the ribbon times t ([`Certificate::across`]): the enclosure by intervals of a second derivative of the
/// distance over a wide ribbon loses the cancellation of its terms (on a round inside a cylinder it held ∂ₜₜ g only to
/// ±100 % at twice the width of 16 zones), that of the third enters with one power of the width more and need only be
/// small against the second.
///
/// Decision: the Taylor polynomial of the distance itself with jets, not the polynomial level of the other surface
/// along a polynomial piece of P. The distance is one formula for every surface with one (a square root, two for a
/// torus) where the level of a torus is a quartic of the piece, whose coefficients held the gap 10 to 500 times
/// looser and cost ten times as much (measured on a round against a torus: 95 to 543 parts of 0.6 ms each, some
/// undecided); it is g itself, so one certificate decides every threshold; and its derivatives along the crest come
/// with it. The remainder is a bound of the fourth derivative of g by intervals, which does not see that g is flat
/// along a touch: it is of the size of the remainder of the ribbon itself, a few times that, and falls with the fourth
/// power of the length of the part.
struct Certificate {
    centre: Jet<Jet<Range, 3>, ALONG>,
    line: Jet<Jet<Range, 3>, ALONG>,
    whole: Jet<Jet<Range, 4>, 2>,
    order: usize,
}

impl Certificate {
    /// The certificate of `gap` over `ribbon`.
    ///
    /// # Cost
    /// Some fifteen derivatives of the ribbon and three distances on jets of jets of ranges.
    fn new(gap: &Gap<'_>, ribbon: &Ribbon) -> Certificate {
        let order = ribbon.order();
        let middle = Range::point(0.0);
        Certificate {
            centre: gap.jets(|i, j| (i + j < order).then(|| ribbon.at_centre(i, j))),
            line: gap.jets(|i, j| (i + j <= order).then(|| ribbon.over(i, j, middle))),
            whole: gap.jets(|i, j| (i + j <= order).then(|| ribbon.over(i, j, Range::new(-1.0, 1.0)))),
            order,
        }
    }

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
        let power = if terms.is_multiple_of(2) {
            Range::new(0.0, 1.0)
        } else {
            Range::new(-1.0, 1.0)
        };
        Range::of_cubic_over_unit(derivatives).plus(last.times(power).over(Range::point(factorial)))
    }

    /// A range that holds ∂ₛⁱ ∂ₜʲ g over the whole ribbon, by intervals alone.
    ///
    /// # Preconditions
    /// i ≤ 1, j ≤ 3 and i + j ≤ the order of the ribbon.
    fn over(&self, i: usize, j: usize) -> Range {
        self.whole.derivative(i).derivative(j)
    }

    /// A range that holds ∂ₛⁱ ∂ₜʲ g over the whole ribbon: that on the middle line plus ∂ₛⁱ ∂ₜʲ⁺¹ g somewhere in the
    /// ribbon times t in [−1, 1].
    ///
    /// # Preconditions
    /// i ≤ 1, j ≤ 2 and i + j < the order of the ribbon.
    fn across(&self, i: usize, j: usize) -> Range {
        self.along(i, j).plus(self.over(i, j + 1).times(Range::new(-1.0, 1.0)))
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

    /// The sign of m″, ∂ₛₛ g − (∂ₛₜ g)² / ∂ₜₜ g at the crest, where it is proven, `Equal` where it is not: the
    /// derivatives on the middle line, each widened by the reach of the crest times its derivative across over the
    /// ribbon; `bent` is the largest |∂ₛₛₜ g| over the ribbon.
    fn curvature(&self, proof: &Proof, bent: f64) -> Ordering {
        let (Some(reach), Some(convexity)) = (proof.reach(), proof.convexity()) else {
            return Ordering::Equal;
        };
        let reach = Range::point(reach);
        let around = |spread: f64| Range::around(0.0, reach.times(Range::point(spread)).hi());
        let direct = self.along(2, 0).plus(around(bent));
        let mixed = self.along(1, 1).plus(around(self.over(1, 2).largest_magnitude()));
        let largest = Range::point(mixed.largest_magnitude());
        let least = Range::point(mixed.distance_to(0.0));
        let lower = Range::point(direct.lo())
            .minus(largest.times(largest).over(Range::point(convexity)))
            .lo();
        let upper = Range::point(direct.hi())
            .minus(least.times(least).over(Range::point(proof.bend.hi())))
            .hi();
        if sign(lower) == Ordering::Greater {
            Ordering::Greater
        } else if sign(upper) == Ordering::Less {
            Ordering::Less
        } else {
            Ordering::Equal
        }
    }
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
        (sign(self.bend.lo()) == Ordering::Greater).then_some(self.bend.lo())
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
}

/// A crest of the gap of two surfaces, followed over a range of the parameter along it, see the module.
///
/// Invariant: at least two nodes, ascending in s; at each ∂ₜ g = 0 within the resolution of the parameter and g is
/// convex across; between two neighbours the cubic through their places and slopes lies within [`CREST_ACCURACY`] of
/// the zone of the touch of the crest at their middle, as measured. Established by [`Crest::follow`].
pub(crate) struct Crest<'s> {
    gap: Gap<'s>,
    across: ParameterAxis,
    nodes: Vec<Node>,
    /// The half width of the ribbon about the crest, in the parameter across.
    width: f64,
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
    tol: f64,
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
        let node = |s: f64, v: &Valley| Node {
            s,
            t: v.t,
            turn: v.turn,
            across: v.across,
            gap: v.gap,
        };
        let s0 = start.component(along.index());
        let near = (
            larger_exact(
                near.0,
                limits.0,
                "lower limits of a place across, the nearer of which holds",
            ),
            smaller_exact(
                near.1,
                limits.1,
                "upper limits of a place across, the nearer of which holds",
            ),
        );
        let first = gap.valley(across, s0, start.component(across.index()), near)?;
        let zone = |across: f64| sqrt(2.0 * tol / across);
        if compare_exact(
            zone(first.across),
            resolved,
            "the zone of a touch against the size of what asked for its crest, a choice of the search",
        ) == Ordering::Greater
        {
            return None;
        }
        // Far beyond the band and going farther in the direction followed: the crest ends. Far and coming nearer, it is
        // followed on, towards the band.
        let far = |v: &Valley, direction: f64| {
            compare_exact(
                v.gap.abs(),
                CREST_FAR * tol,
                "the least gap on a crest against the distance at which the crest ends, a choice of the search",
            ) == Ordering::Greater
                && sign(v.gap * v.slope * direction) == Ordering::Greater
        };
        let mut nodes = vec![node(s0, &first)];
        let mut steps = 0;
        // What the crest has reached so far: with a period, it is followed over one period at most.
        let (mut least, mut most) = (s0, s0);
        for forward in [true, false] {
            let direction = if forward { 1.0 } else { -1.0 };
            let end = match (period, forward) {
                (Some(p), true) => least + p,
                (Some(p), false) => most - p,
                (None, true) => hi,
                (None, false) => lo,
            };
            let mut from = node(s0, &first);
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
                let taken = gap
                    .valley(across, s1, from.t + from.turn * (s1 - from.s), limits)
                    .and_then(|to| {
                        let middle = from.s + (s1 - from.s) / 2.0;
                        let predicted = hermite((from.s, from.t, from.turn), (s1, to.t, to.turn), middle).0;
                        let at = gap.valley(across, middle, predicted, limits)?;
                        Some((to, at, middle, (at.t - predicted).abs()))
                    });
                let Some((to, at, middle, error)) = taken else {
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
                nodes.push(node(middle, &at));
                nodes.push(node(s1, &to));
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
                from = node(s1, &to);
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
            zone: widest,
            limits,
            domain: Box2::new(Vec2::ZERO, Vec2::ZERO),
            periods,
            closed,
            tol,
        };
        crest.domain = crest.domain_about(crest.width);
        Some(crest)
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

    /// Doubles the half width of the ribbon while the gap stays convex across it, keeping at least
    /// [`RIBBON_CONVEXITY`] of its curvature across at the crest, at up to five nodes of the crest (both ends, the
    /// middle and the quarters), at most [`RIBBON_DOUBLINGS`] times.
    ///
    /// The wider the ribbon, the farther apart the surfaces are at the rim of the part the crest explains, and the
    /// larger the pieces at which the search beside it parts them: with the ribbon of a few zones, the search still
    /// halved along the whole touch down to pieces whose boxes are thinner than the gap there, 64 τ. A part of the
    /// band whose ribbon is not convex after all is undecided, and the band is then found again on a narrower ribbon
    /// ([`Crest::band`]).
    ///
    /// # Cost
    /// Per doubling and probed node a ribbon and a distance on jets of ranges.
    fn widen(&mut self) {
        let last = self.nodes.len() - 1;
        let mut probes = vec![0, last / 4, last / 2, last - last / 4, last];
        probes.dedup();
        for _ in 0..RIBBON_DOUBLINGS {
            let wider = self.width * 2.0;
            let domain = self.domain_about(wider);
            let convex = probes.iter().all(|&k| {
                let node = self.nodes[k];
                // Along, the piece to the next node: as long as a part of the band is.
                let next = self.nodes[if k == last { k - 1 } else { k + 1 }];
                let (a, b) = if k == last { (next.s, node.s) } else { (node.s, next.s) };
                self.ribbon_of(a, b, wider, &domain).is_some_and(|ribbon| {
                    // In the coordinates of the ribbon the curvature across is that of the parameter times W².
                    compare_exact(
                        Certificate::new(&self.gap, &ribbon).proof().bend.lo(),
                        RIBBON_CONVEXITY * node.across * wider * wider,
                        "a certified lower bound of the curvature across a ribbon against the share of that at the \
                         crest it must keep, a choice of the search",
                    ) != Ordering::Less
                })
            });
            if !convex {
                break;
            }
            self.width = wider;
            self.domain = domain;
        }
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

    /// The half width, in the parameter across, of the part of the ribbon about the crest that every certificate of
    /// its band covers: a certificate holds over the ribbon about its middle line, from which the crest lies at most
    /// [`CREST_INSIDE`] of the half width, so what lies within the rest of the half width of the crest lies in the
    /// ribbon; less the accuracy of the cubic through the nodes, from which the distance is measured.
    fn explained(&self) -> f64 {
        self.width * (1.0 - CREST_INSIDE) - CREST_ACCURACY * self.zone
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

    /// True if the rectangle `piece` of the parameter plane of P lies in the part of the ribbon that the band of the
    /// crest explains: within the range followed along the crest and within [`Crest::explained`] of it across. There
    /// the surfaces meet only as the band of the crest says.
    ///
    /// # Cost
    /// The cubic through the nodes at the nodes the rectangle reaches along, at least three evaluations.
    pub(crate) fn explains(&self, piece: Box2) -> bool {
        // In a periodic direction the crest was followed without bounds: the rectangle counts at every turn of it,
        // of which the one before, the one given and the one after reach a crest of at most one period.
        let turns = |period: Option<f64>| match period {
            Some(p) => vec![-p, 0.0, p],
            None => vec![0.0],
        };
        turns(self.periods[0]).into_iter().any(|du| {
            turns(self.periods[1]).into_iter().any(|dv| {
                let shift = Vec2::new(du, dv);
                self.explains_as_given(Box2::new(piece.min + shift, piece.max + shift))
            })
        })
    }

    /// [`Crest::explains`] for the rectangle at the turn of the periodic directions it is given at.
    fn explains_as_given(&self, piece: Box2) -> bool {
        let along = self.across.other().index();
        let (a, b) = (piece.min.component(along), piece.max.component(along));
        let (lo, hi) = self.range();
        if compare_exact(a, lo, "a rectangle against the start of the range of a crest") == Ordering::Less
            || compare_exact(b, hi, "a rectangle against the end of the range of a crest") == Ordering::Greater
        {
            return false;
        }
        let (least, largest) = self.places(a, b);
        let reach = self.explained();
        let across = self.across.index();
        compare_exact(
            piece.min.component(across),
            largest - reach,
            "the lower side of a rectangle against the side of the part of a ribbon a crest explains",
        ) != Ordering::Less
            && compare_exact(
                piece.max.component(across),
                least + reach,
                "the upper side of a rectangle against the side of the part of a ribbon a crest explains",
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
        let turns = |period: Option<f64>| match period {
            Some(p) => vec![-p, 0.0, p],
            None => vec![0.0],
        };
        let (along, across) = (self.across.other().index(), self.across.index());
        turns(self.periods[0])
            .into_iter()
            .flat_map(|du| turns(self.periods[1]).into_iter().map(move |dv| uv + Vec2::new(du, dv)))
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
    /// # Cost
    /// O(nodes): a tridiagonal system per coordinate; a few allocations.
    pub(crate) fn pcurve(&self) -> Option<PCurve> {
        let stops: Vec<f64> = self.nodes.iter().map(|n| n.s).collect();
        let values: Vec<Vec2> = self.nodes.iter().map(|n| self.uv(n.s, n.t)).collect();
        let rates: Vec<Vec2> = self.nodes.iter().map(|n| self.uv(1.0, n.turn)).collect();
        let (pieces, _) = Pieces::interpolating(&stops, &values, &rates, SplineEnds::Open([None, None])).ok()?;
        let points: Vec<_> = (0..stops.len() - 1).map(|i| pieces.bezier(i)).collect();
        let curve = NurbsCurve2::from_c2_quintics(&stops, &points, None).ok()?;
        Some(PCurve::Nurbs2(Arc::new(curve)))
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
                    .is_some_and(|v| sign(v.gap) == Ordering::Less)
            })
            .collect()
    }

    /// The points of the parameter plane of P on the line across at `s`, on each side of the crest at most one, at
    /// which the gap vanishes within the ribbon, where the least gap is negative there: between the crest and the rim
    /// of the ribbon on that side, or the end of the domain of P where the ribbon reaches beyond it, where the gap is
    /// positive there. None on a side where it is not: the surfaces then cross beyond the ribbon, or not on P.
    ///
    /// # Cost
    /// A point of the crest and up to two root searches across, each a few jets of the gap.
    pub(crate) fn crossings(&self, s: f64) -> Vec<Vec2> {
        let Some(valley) = self.valley(s) else {
            return Vec::new();
        };
        if sign(valley.gap) != Ordering::Less {
            return Vec::new();
        }
        let across = self.across.index();
        let value = |t: f64| {
            self.gap
                .jet(self.uv(s, t))
                .map_or((f64::NAN, f64::NAN), |jet| (jet.value, jet.first.component(across)))
        };
        let (lo, hi) = (self.domain.min.component(across), self.domain.max.component(across));
        // Per side the bracket from the crest to the rim, ascending.
        let brackets = [
            (
                larger_exact(
                    valley.t - self.width,
                    lo,
                    "a rim of a ribbon and the end of the domain, the nearer of which",
                ),
                valley.t,
                true,
            ),
            (
                valley.t,
                smaller_exact(
                    valley.t + self.width,
                    hi,
                    "a rim of a ribbon and the end of the domain, the nearer of which",
                ),
                false,
            ),
        ];
        brackets
            .into_iter()
            .filter(|&(a, b, rim_first)| sign(value(if rim_first { a } else { b }).0) == Ordering::Greater)
            .filter_map(|(a, b, _)| Roots::find_in(value, a, b, PROJECTION_TARGET).ok())
            .map(|t| self.uv(s, t))
            .collect()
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
        self.gap.valley(self.across, s, self.place(s).0, self.limits)
    }

    /// The ribbon about the chord of the crest over [a, b]; empty where it leaves the domain of P or P has no bounds
    /// of its derivatives over it.
    fn ribbon(&self, a: f64, b: f64) -> Option<Ribbon> {
        self.ribbon_of(a, b, self.width, &self.domain)
    }

    /// The ribbon of the half width `width` about the chord of the crest over [a, b], within `domain`; empty where it
    /// leaves the domain or P has no bounds of its derivatives over it.
    fn ribbon_of(&self, a: f64, b: f64, width: f64, domain: &Box2) -> Option<Ribbon> {
        let half = (b - a) / 2.0;
        let middle = a + half;
        let (ta, tb, tm) = (self.place(a).0, self.place(b).0, self.place(middle).0);
        // Midway between the chord and the crest at the middle: the line nearest to the crest over the part.
        let centre = self.uv(middle, (tm + (ta + tb) / 2.0) / 2.0);
        let along = self.uv(half, (tb - ta) / 2.0);
        let across = self.uv(0.0, width);
        let reach = Vec2::new(along.x.abs() + across.x.abs(), along.y.abs() + across.y.abs());
        let inside = domain.contains(centre - reach) && domain.contains(centre + reach);
        inside
            .then(|| Ribbon::of(self.gap.surface, centre, along, across))
            .flatten()
    }

    /// What is proven of the least gap m over the part [a, b] of the crest, see the module: above the band, below it,
    /// within it, monotone or curved.
    ///
    /// # Cost
    /// A ribbon and its certificate.
    fn verdict(&self, a: f64, b: f64) -> Verdict {
        let Some(ribbon) = self.ribbon(a, b) else {
            return Verdict::Open;
        };
        let certificate = Certificate::new(&self.gap, &ribbon);
        let proof = certificate.proof();
        // Where the ribbon does not surely hold the crest, nothing is proven of the least gap.
        let Some(floor) = proof.floor() else {
            return Verdict::Open;
        };
        let tau = self.tol;
        let beyond = |bound: f64, level: f64| {
            compare_exact(
                bound,
                level,
                "a certified bound of the gap against a side of the band: the bound decides",
            )
        };
        if beyond(floor, tau) == Ordering::Greater {
            return Verdict::Above;
        }
        if beyond(proof.middle.hi(), -tau) == Ordering::Less {
            return Verdict::Below;
        }
        if beyond(floor, -tau) != Ordering::Less && beyond(proof.middle.hi(), tau) != Ordering::Greater {
            return Verdict::Within(Range::new(floor, proof.middle.hi()));
        }
        if certificate
            .slope(&proof)
            .is_some_and(|slope| sign(slope.lo()) == Ordering::Greater || sign(slope.hi()) == Ordering::Less)
        {
            return Verdict::Monotone;
        }
        match self.curvature(&ribbon, &certificate, &proof) {
            Ordering::Equal => Verdict::Open,
            bend => Verdict::Curved(bend),
        }
    }

    /// The sign of m″ over a ribbon where its certificate proves it.
    ///
    /// # Cost
    /// Six derivatives of the ribbon and a distance on jets of jets of ranges.
    fn curvature(&self, ribbon: &Ribbon, certificate: &Certificate, proof: &Proof) -> Ordering {
        let bent: Jet<Jet<Range, 2>, 3> = self.gap.jets(|i, j| Some(ribbon.over(i, j, Range::new(-1.0, 1.0))));
        certificate.curvature(proof, bent.derivative(2).derivative(1).largest_magnitude())
    }

    /// The sign of the curvature of the least gap over the part [a, b] where it is proven, for the band.
    fn curved(&self, a: f64, b: f64) -> Ordering {
        let Some(ribbon) = self.ribbon(a, b) else {
            return Ordering::Equal;
        };
        let certificate = Certificate::new(&self.gap, &ribbon);
        self.curvature(&ribbon, &certificate, &certificate.proof())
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
        let speed = match self.across {
            ParameterAxis::U => d.at(0, 1).length(),
            ParameterAxis::V => d.at(1, 0).length(),
        };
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

    /// [`Crest::band`] on the ribbon widened as far as the gap stays convex across it ([`Crest::widen`]); where the
    /// band is undecided on it, once more on the ribbon of [`RIBBON_ZONES`] zones it was widened from: the part of the
    /// ribbon the crest explains is then that of the width that decided it.
    ///
    /// Decision: the least ribbon at once, not the widths between. A band undecided on the widened ribbon is mostly
    /// undecided on every one (a part of the crest that nothing proves), and each width costs a whole band: a round
    /// over a hole near its axis spent 10 ms per crest on the halved widths, to no end.
    ///
    /// # Errors
    /// Those of [`Crest::band`] on the least ribbon.
    ///
    /// # Cost
    /// That of [`Crest::band`], twice where the widened ribbon does not decide it.
    pub(crate) fn decided(&mut self) -> Result<Vec<CrestPart>, BandError> {
        let least = self.width;
        self.widen();
        self.band().or_else(|e| {
            if compare_exact(
                self.width,
                least,
                "the half width of a ribbon against the one it was widened from: wider, or the same",
            ) != Ordering::Greater
            {
                return Err(e);
            }
            self.width = least;
            self.band()
        })
    }

    /// True if the point `uv` of the parameter plane of P lies on the crest: within the range followed along it and
    /// within the ribbon of [`RIBBON_ZONES`] zones of it across, at some turn of a periodic direction it was followed
    /// across. For telling a crest found again from another start, whether its band was decided or not.
    ///
    /// # Cost
    /// The cubic through the nodes once per turn, at most nine.
    pub(crate) fn passes(&self, uv: Vec2) -> bool {
        let turns = |period: Option<f64>| match period {
            Some(p) => vec![-p, 0.0, p],
            None => vec![0.0],
        };
        let (along, across) = (self.across.other().index(), self.across.index());
        let (lo, hi) = self.range();
        turns(self.periods[0])
            .into_iter()
            .flat_map(|du| turns(self.periods[1]).into_iter().map(move |dv| uv + Vec2::new(du, dv)))
            .any(|at| {
                let s = at.component(along);
                compare_exact(s, lo, "a parameter along a crest against the start of its range") != Ordering::Less
                    && compare_exact(s, hi, "a parameter along a crest against the end of its range")
                        != Ordering::Greater
                    && compare_exact(
                        (at.component(across) - self.place(s).0).abs(),
                        RIBBON_ZONES * self.zone,
                        "the distance of a point from a crest across against the least ribbon about it",
                    ) != Ordering::Greater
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
                    match sign(bend) {
                        Ordering::Less => CrestPart::Saddle { s: t, zone, gap },
                        Ordering::Equal | Ordering::Greater => CrestPart::Touch { s: t, zone, gap },
                    }
                }
            })
            .collect()
    }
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

    /// The parts of the band of `surface` against `other` along the crest through `start`, with the number of steps
    /// of the crest.
    fn band(surface: &Surface, other: &Surface, start: Vec2, range: Box2) -> (Vec<CrestPart>, usize) {
        let level = other.implicit().expect("a signed distance");
        let (gap, across) = Gap::across(surface, level, start).expect("convex across");
        let crest = Crest::follow(gap, across, start, range, [None; 2], ANYWHERE, TOL).expect("a crest");
        (crest.band().expect("decided"), crest.nodes.len())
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
    fn a_crest_explains_the_rectangles_within_half_its_ribbon_and_no_others() {
        let (surface, plane) = trough(0.0);
        let level = plane.implicit().expect("a signed distance");
        let start = Vec2::new(0.3, 0.7);
        let (gap, across) = Gap::across(&surface, level, start).expect("convex across");
        assert_eq!(across, ParameterAxis::U);
        let mut crest = Crest::follow(gap, across, start, square(), [None; 2], ANYWHERE, TOL).expect("a crest");
        let parts = crest.decided().expect("decided");
        assert!(matches!(parts.as_slice(), [CrestPart::Along { .. }]), "{parts:?}");
        // The zone of the touch is √(2 τ · 25) ≈ 0.032; the ribbon is at least 16 zones wide, and half of it is
        // explained: 0.2 beside the crest lies in it, as does the crest itself.
        let rect = |u: (f64, f64), v: (f64, f64)| Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1));
        assert!(crest.explains(rect((-0.2, 0.2), (-5.0, 5.0))));
        assert!(crest.explains_point(Vec2::new(0.0, 1.0)));
        // Beyond the range followed along, and beyond the ribbon across: not explained.
        assert!(!crest.explains(rect((-0.2, 0.2), (-5.0, 5.5))));
        assert!(!crest.explains(rect((-0.2, 4.9), (-1.0, 1.0))));
        // The crest as a curve: the line u = 0 with v as its parameter.
        let curve = crest.pcurve().expect("a spline through the nodes");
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
        let (gap, across) = Gap::across(&surface, level, start).expect("convex across");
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
        let (gap, across) = Gap::across(&surface, level, start).expect("convex across");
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
        let (gap, across) = Gap::across(&torus, level, start).expect("convex across");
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
        let (gap, across) = Gap::across(&surface, level, start).expect("convex across");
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
        let (gap, across) = Gap::across(&surface, level, start).expect("convex across");
        let follow =
            |near: (f64, f64)| Crest::follow(gap, across, start, square(), [None; 2], (f64::INFINITY, near), TOL);
        assert!(follow((-0.5, 0.5)).is_some());
        assert!(follow((0.1, 0.5)).is_none());
    }

    #[test]
    fn the_cubic_through_two_points_and_slopes_has_them() {
        let (a, b) = ((1.0, 2.0, 0.5), (3.0, -1.0, 2.0));
        assert_eq!(hermite(a, b, 1.0), (2.0, 0.5));
        let (value, slope) = hermite(a, b, 3.0);
        assert!((value + 1.0).abs() < 1e-12 && (slope - 2.0).abs() < 1e-12);
    }
}
