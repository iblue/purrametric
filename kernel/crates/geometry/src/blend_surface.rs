//! The procedural surface of a blend: the envelope of the balls of the cross section along an edge, a channel surface,
//! for every blend that does not fold to an analytic type (see [`Surface::blend`]).
//!
//! **Definition.** To every parameter u of the edge belongs a ball of radius r(u) whose centre lies in the plane
//! perpendicular to the edge at edge(u) and on the side `centre` of both supports, at distance r from each. The
//! surface is the envelope of these balls: at u the circle in which neighbouring balls meet, the cross section, with
//! its centre M, the radius vector X to the shoulder point (the point of the circle nearest to the edge) and Y a
//! quarter turn further in the direction of growing v: S(u, v) = M(u) + cos v · X(u) + sin v · Y(u). The surface
//! reaches beyond the contact points (the whole circle), so that v measures the place on the cross section
//! independently of them; the face of a blend is the band between its contact curves.
//!
//! **Exact cross section.** Four unknowns, (u, v) on each support, and four equations: the contact point plus σ·r
//! times the normal of its support gives the same centre on both sides (σ = 1 for `centre` Positive, −1 for Negative),
//! and the centre lies in the plane perpendicular to the edge at u. The signs pick one of the four solutions. Newton
//! of the numerics solves the system, started from a neighbouring cross section with the predictor of the implicit
//! function theorem (dx/du = −F_x⁻¹ · F_u), which also gives the motion of the centre M′ that tilts the plane of the
//! circle for a variable radius.
//!
//! **Fit.** Evaluation runs on a fit of the curves M, X, Y over u, quintic pieces on common nodes ([`Pieces`]),
//! with the parameters of the contact points on both supports, the contact curves in the parameter planes of the
//! supports: the spline C3 through the exact cross sections at its nodes and their derivatives by u in closed form,
//! refined where the middle of a span deviates (see [`BlendSurface::fit_over`]). In v the circle is exact.
//!
//! **The fit is the datum.** It is built in chunks that follow from the definition alone: the core over [t0, t1] (one
//! period for a closed edge, which repeats), and beyond each end chunks of doubling length at ends the definition fixes
//! ([`BLEND_FIRST_CHUNK_DIVISOR`]), each joined C2 to the one before. A surface holds the core
//! ([`BlendSurface::new`]) and as many chunks beyond each end as its creator asked for: [`BlendSurface::extended`]
//! gives the surface over a window, a new value that shares every chunk of the old one and holds the whole chunks up
//! to the first that reaches the window. No evaluation, bound or intersection builds a cross section. The data end
//! with the outermost chunk ([`DomainLimit::EndOfData`]), or before its end where the cross sections end, leave the
//! model space or fold (the reasons of [`DomainLimit`]); evaluating beyond the end of the data is a violated
//! precondition, never a point of a fit that grows.
//!
//! Decision: the window is known before the surface is used beyond its edge. Whoever needs the surface beyond its
//! data (the operation of the blend: the reach of its sheet, a few widths of the strip, or the reach of a search
//! beside it) extends it before asking there. Rejected: the chunks that grew with whoever evaluated first; the surface
//! was an algorithm then, not data, and an intersection that evaluated beyond the fitted range fitted a chunk inside
//! its own time.
//!
//! Decision: the chunks are whole, their ends those of the definition, never those of a window. The bits of a surface
//! are then a function of its definition wherever it has data, whichever windows were asked for and in which order:
//! two surfaces of one definition are the same surface ([`PartialEq`]), a surface extended twice is the surface
//! extended once to the wider window, and no window leaves a joint of its own in the fit. Rejected: the last chunk of
//! an extension cut at the end of its window, which fits no more than is asked (the features of the part tests about
//! 2 % faster, 16 % fewer exact cross sections), but makes the fit depend on the windows before it: every later
//! extension starts another chunk at the old end, as short as the two windows differ, with a joint inside the sheet
//! (the intersections of the round of r = 1 of the edge of a revolved region rounded before split there, RootSteps
//! 15,232 → 135,478), and a surface differs from its own extension.
//!
//! The supports belong to the definition as surfaces, not with the extent of their data. A support that is itself a
//! blend surface therefore has to hold data wherever a cross section of this one touches it: where its data end, the
//! Newton of the cross section is held at that end ([`Surface::search_bounds`]) and finds none, and the cross sections
//! of this surface end there as if the support did ([`DomainLimit::NoSection`]). Whoever builds a blend on such a
//! support extends the support first, or the blend ends where those data do.
//!
//! A support by a curve (a cliff edge) has the parameters (s, φ) of [`CurveSupport`] in the system, and its contact curve
//! lies on the surface of the face whose edge the curve is.
//!
//! **Run-out.** Where the supports become tangent at an end of [t0, t1] ([`BlendRunOuts`]), the contact points fall
//! together in the common point S of the supports and the system is singular, since all its columns lie in the common
//! tangent plane. The cross section there is the limit: the centre S ± r·n in closed form with the common normal n, the
//! full circle about it, and both contact points at the shoulder, so the surface stays regular and only the band
//! between the contact curves closes in a point. The surface has no cross section beyond that end
//! ([`DomainLimit::NoSection`]).
//!
//! **Chord.** A chamfer has the same system with one offset per side: the centre C lies at `left` from the left and at
//! `right` from the right support. Its cross section is the straight line through both contact points L and R, which
//! are the feet of C: S(u, v) = M(u) + v · X(u) with M = (L + R) / 2 and X = (R − L) / 2, so that the contact points
//! lie at v = −1 and v = 1 at every u. The fit carries the same 13 coordinates, its Y the unit normal of the chord in
//! the plane of the cross section, away from C, which the evaluation does not read; everything else about the fit holds
//! as for a circle. In v the line is exact, and it ends at [`CHORD_PLACE_REACH`].
//!
//! Decision: the half chord as X and the fixed places ±1, not a unit X with v = ±ℓ(u) / 2 as the chord that folds has.
//! Its contact curves are then straight in the parameter plane, and a fit of X alone also fits the width, which a unit
//! X would leave to a fit of ℓ. Rejected: a NURBS of degree (5, 1) instead of this surface: the circle in v is exact
//! here, and the representation is not what a NURBS would improve.
//!
//! Deviation: the cross section `Conic` joins with the operation that needs it.

use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::f64::consts::TAU;
use std::fmt;
use std::hash::Hasher;
use std::ops::{Add, Mul, Sub};
use std::sync::Arc;

use pm_cache::{Cache, KeyedCache};
use pm_numerics::{
    ANGULAR_RESOLUTION, BitHash, Box2, Box3, Comparison, InnerProductSpace, LINEAR_RESOLUTION, MODEL_EXTENT, Newton,
    Placement, Range, SolveError, SymmetricEigen2, Transform, UpperBound, Vec2, Vec3, VectorSpace, atan2,
    bernstein_value_and_slope, clamp_exact, classify, compare_exact, compare_parameters, compare_with_tolerance, cos,
    cos_sin_derivative_of, equal_exact, is_sliver, larger_exact, largest_exact, same_parameter, sin, sin_cos,
    smaller_exact, solve_small, sqrt, total_order_key,
};
use pm_trace::{Counter, Module, Trace, TraceValue};

use crate::approximation::HigherDerivativeBounds;
use crate::bernstein::{Coordinates, Patch, cross_product_cone, derivative_coefficient_ranges};
use crate::blend::{BlendSection, BlendSupport, ContactPoint, Law, MIN_CHORD_WIDTH, SupportSide};
use crate::blend_trace::{DRAWN_CHORDS, DRAWN_STATIONS, arc_line, line, points, stations};
use crate::circle::Circle;
use crate::continued::ContinuedPieces;
use crate::curve::{Continuation, Curve};
use crate::curve_support::CurveSupport;
use crate::derivatives::{CurveDerivatives, SurfaceDerivatives};
use crate::domain::{CurveDomain, Domain, DomainLimit, ParameterAxis, SurfaceSide};
use crate::eval::{CurveEval, SurfaceEval};
use crate::fit::{FitPoint, Place, Progress, halved};
use crate::frame::Frame;
use crate::line2::Line2;
use crate::normal_cone::NormalCone;
use crate::nurbs::{Nurbs, NurbsCurve2};
use crate::pcurve::PCurve;
use crate::periodic::{
    ANGLE_SPAN, angle_spans, clamp_periodic, periods_between, periods_from, periods_up_to, representative_from,
    representative_in,
};
use crate::pieces::{Join, PIECE_DEGREE, PIECE_POINTS, Pieces, SplineEnds};
use crate::singularity::{C2_JOINT_ORDER, Singularity, across, canonical, joints_of_spans, seams_in};
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;
use crate::wave::Wave;
use course::{ChunkEnds, Course};
use pm_numerics::CORRECTOR_TARGET;

#[cfg(test)]
mod chord_tests;
mod course;
mod nearest;
mod spine;
mod tube;

pub use nearest::BLEND_FOOT_HALVINGS;
use nearest::SpanIndex;
pub use tube::{TUBE_CONE_HALVINGS, TUBE_PROOF_HALVINGS};

/// The divisor of the length L of [t0, t1] for the first chunk of the fit of a blend surface beyond each end
/// ([`BlendSurface::extended`]): chunk k ≥ 1 is 2ᵏ⁻¹ · L / 4 long and reaches (2ᵏ − 1) · L / 4 beyond the end.
///
/// An operation extends a blend beyond the end of its edge by a few widths of its strip (the reach of its sheet and of
/// its contact curves). Over the part tests, of 621 ends asked beyond, 35 % asked at most L / 16 (the arc of a lens
/// rounded with radius 1: 0.03 L) and half at most 0.26 L (the bar rounded with radius 9: 0.09 L and 0.26 L); the far
/// questions, up to 250 L, come from edges shorter than the width of their strip. A first chunk of L fitted a whole
/// edge length for a question of 3 % of it: on the lens 92 spans and 1,457 exact cross sections per end, because the
/// extension runs into a region of strongly turning cross sections half an edge length away. A quarter keeps such a
/// region out of the usual question. The doubling keeps the number of chunks logarithmic in the reach,
/// log₂(4 · d / L + 1) for a reach d beyond the end, and the fitted length below twice the reach plus L / 4.
///
/// Decision: 4, measured over the 40 part tests that fitted chunks on demand. Rejected: 1, the cost above. Rejected:
/// 16, which holds even the questions of 3 % in one chunk but costs more where an extension is used up to its end:
/// every chunk refines on its own grid of halvings from its own start and fixes its first three control points by the
/// C2 join, so a short chunk ends with finer spans than the same stretch of a longer one; 8 and 32 lie between.
/// Depends on the width of the strip relative to the length of the edge.
pub const BLEND_FIRST_CHUNK_DIVISOR: f64 = 4.0;

/// How often the step from a known cross section to the one wanted is halved at most when Newton does not converge
/// from the predictor. After 10 halvings the step is a thousandth of the way: so close that the predictor of first
/// order is off by a millionth of it, well inside the basin of Newton wherever the cross section varies smoothly;
/// failing there means that the cross section ends. The same depth bounds the bisection for the place where it ends,
/// which therefore lies within a thousandth of a chunk.
pub const BLEND_MARCH_HALVINGS: usize = 10;

/// The weights of the derivative at the end of a range from values there and at 1, 2, 3 and 4 steps beside it, over the
/// step: the polynomial of degree 4 through them, differentiated at the end, exact up to that degree.
const RUN_OUT_END_RATE: [f64; 5] = [-25.0 / 12.0, 4.0, -3.0, 4.0 / 3.0, -1.0 / 4.0];

/// The step of [`RUN_OUT_END_RATE`] as a fraction of the stretch from a run-out to the last break of the edge before
/// it at which the cross section is conditioned ([`RUN_OUT_CONDITIONED_OPENING_SQUARED`]). Its error falls with the
/// fifth power of the step and the system is conditioned like the inverse of the opening, which grows with the
/// distance from the end, so the cross sections lie where the fit would place its nodes after a few halvings; 32 gives
/// a step of about 3 % of the stretch, where the opening of a stretch that closes linearly still is 3 % of its largest.
const RUN_OUT_SPAN_DIVISOR: f64 = 32.0;

/// The square of the least opening of the supports at a break of the edge beside a run-out up to which the stretch of
/// [`RUN_OUT_SPAN_DIVISOR`] reaches: the opening is the sine of the angle between the normals of both supports at the
/// contact points, which closes to 0 at the run-out. The system of the cross section is conditioned like the inverse of
/// the opening there, so a solution carries what is left of its residual times 1 / opening in its point, and its
/// derivatives by u, solved with its Jacobian off by that error of the point, carry it times 1 / opening². For those
/// rates to stay within the accuracy of the fit, the opening² must be at least [`CONDITIONED_CORRECTOR_TARGET`] /
/// [`pm_numerics::FIT_ACCURACY`], 10⁻⁵ (an opening of 3 · 10⁻³): where it is, the system resolves the motion of the
/// circle that the differences at the end extrapolate.
///
/// Why: a trace of an edge that ends where its supports become tangent refines its spans towards that singular end,
/// and its last span set the step of the rates at the end. On the rim rounded up to the tangent point of its wall with
/// a boss that span was 2.4 · 10⁻⁵ long, with an opening of 2 · 10⁻⁶ at its break: the cross sections beside the end
/// turned the plane of the circle by up to 30°, the limit at the run-out came out 12.6° off the cross sections before
/// them, and the fitted circle left its radius (|Y| up to 1.8 for r = 1.5875) and folded beside the band, which only
/// the band was measured against. Every intersection with the surface there subdivided down to its limit.
const RUN_OUT_CONDITIONED_OPENING_SQUARED: f64 = CONDITIONED_CORRECTOR_TARGET / pm_numerics::FIT_ACCURACY;

/// The residual a badly conditioned cross section is corrected to, as far as the rounding of the supports allows, in
/// mm: a thousandth of [`CORRECTOR_TARGET`]. Two systems need it, in which that target leaves the exact cross sections
/// scattered by more than [`pm_numerics::FIT_ACCURACY`], so that a fit through them stalls:
/// - a surface that runs out, conditioned like the inverse of the opening, where the opening is about a hundredth, as
///   beside the end of the fit (a blend of r = 20 on two tubes of 7.25 mm stalled on its last span at 8 · 10⁻⁶ mm);
/// - a ball that rolls along a curve, whose foot turns up to R / ρ times as fast as the ball moves, with ρ the distance
///   of the contact curve from the centre of curvature of the curve (a round of r = 13.82 over a hole of r = 10.65,
///   0.03 from its axis, stalled at 2 · 10⁻⁶ mm after 319 spans, and needs 170 with this target).
///
/// A Newton step more costs little: Newton converges quadratically there.
const CONDITIONED_CORRECTOR_TARGET: f64 = CORRECTOR_TARGET / 1000.0;

/// The largest deviation of a contact curve fitted through the contact points that the fit of the cross sections
/// carries ([`BlendSurface::contact_pcurves`]), in mm: twice [`pm_numerics::FIT_ACCURACY`]. Such a curve has two
/// approximations in series, the fit of the cross sections that carries the contact points and the fit of the curve
/// through them, each with the budget of a fit; their sum leaves a factor of 5 to the linear resolution, below which
/// the deviation does not raise the tolerance of the edge, for the underestimation of a maximum measured at places.
/// Beyond it the contact curve is fitted through exact contact points.
///
/// Decision: the sum. Rejected: [`pm_numerics::FIT_ACCURACY`] for the carried contact points alone, which turned the
/// round of a crossing edge of two tori with r = 1, whose core carries them within 1.1 and 1.4 · 10⁻⁶ mm, to the
/// exact contact points, 1,761 exact cross sections per side; over the part tests 91 % of the fits carry them within
/// it and 94.5 % within twice it (both measured with the earlier fit by least squares, which did not check the
/// contact points; the quintic fit checks them at the middle of its spans, see [`BlendSurface::fit_over`]). Depends on
/// [`pm_numerics::FIT_ACCURACY`] and the linear resolution.
pub const CARRIED_CONTACT_ACCURACY: f64 = 2.0 * pm_numerics::FIT_ACCURACY;

/// How far a chord reaches beyond its centre in the place v: four half chords, so one and a half widths of the band
/// beyond each contact point. What cuts a band crosses its contact curves near them, and an intersection with a support
/// needs a little of the surface beyond; a chord has no other end, and every bound of a span needs one. Depends on
/// nothing else: the unit of v is the half width of the band.
pub const CHORD_PLACE_REACH: f64 = 4.0;

/// The cross section of a blend at u: the circle and the contact points on it, or the chord through them.
///
/// Invariant: on a circle `x` and `y` are perpendicular, of the same length ρ ≤ r; the contact points lie on it, the
/// left one at negative, the right one at positive place v. On a chord `x` is half of the vector from the left to the
/// right contact point, which lie at v = −1 and v = 1, `centre` the middle between them and `y` the unit normal of the
/// chord away from `ball`. Established by [`BlendSurface::section`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CrossSection {
    /// The centre of the ball, at distance r from both supports.
    pub ball: Vec3,
    /// The centre of the circle; the centre of the ball for a constant radius.
    pub centre: Vec3,
    /// The radius vector to the shoulder point, at v = 0.
    pub x: Vec3,
    /// The radius vector at v = π/2.
    pub y: Vec3,
    /// The contact points left and right.
    pub contacts: [ContactPoint; 2],
    /// The derivative of each contact point by u: whether a contact curve runs backwards.
    pub contact_rates: [Vec3; 2],
}

/// The fitted cross section of a blend surface at one u in the world, the line u = const of the surface: S(u, v) =
/// centre + cos v · x + sin v · y, or centre + v · x on a chord.
///
/// Invariant: on a circle `x` and `y` are perpendicular and of the same length within the accuracy of the fit, as the
/// exact cross section has them ([`CrossSection`]); on a chord `x` is no zero vector. Established by
/// [`BlendSurface::circle`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionCircle {
    /// The centre M of the circle.
    pub centre: Vec3,
    /// The radius vector X at v = 0.
    pub x: Vec3,
    /// The radius vector Y at v = π/2; on a chord its unit normal, which is no part of the line.
    pub y: Vec3,
    /// The cross section is the chord through the contact points, not a circle.
    pub chord: bool,
}

impl SectionPoint {
    /// The largest length of cos θ · X + sin θ · Y over all angles θ: the largest singular value of the matrix with the
    /// columns X and Y, the square root of the larger eigenvalue of [[X · X, X · Y], [X · Y, Y · Y]]. The radius of a
    /// circle (X ⊥ Y, |X| = |Y|), exactly; the larger of |X| and |Y| for X ⊥ Y.
    ///
    /// # Cost
    /// One square root for the eigenvalue and one for the result.
    pub fn largest_radius(&self) -> f64 {
        let (xx, xy, yy) = (self.x.dot(self.x), self.x.dot(self.y), self.y.dot(self.y));
        SymmetricEigen2::new(xx, xy, yy).larger_root()
    }

    /// The box of the points centre + cos v · x + sin v · y over all v (the circle of a cross section, an ellipse for
    /// any x and y): per coordinate the centre ± the amplitude of that coordinate of cos v · x + sin v · y
    /// ([`Wave::amplitude`]), where the wave reaches its extremes.
    ///
    /// # Cost
    /// Three square roots.
    pub fn circle_box(&self) -> Box3 {
        let reach = |axis: usize| {
            Wave::new(
                self.centre.component(axis),
                self.x.component(axis),
                self.y.component(axis),
            )
            .amplitude()
        };
        let reach = Vec3::new(reach(0), reach(1), reach(2));
        Box3::new(self.centre - reach, self.centre + reach)
    }
}

impl SectionCircle {
    /// The point at the place v: centre + cos v · x + sin v · y, on a chord centre + v · x.
    ///
    /// # Cost
    /// O(1): a sine and a cosine.
    pub fn at(&self, v: f64) -> Vec3 {
        if self.chord {
            return self.centre + self.x * v;
        }
        let (s, c) = sin_cos(v);
        self.centre + self.x * c + self.y * s
    }

    /// The place v in (−π, π] of the point of the circle nearest to `p`: atan2((p − M) · Y, (p − M) · X). The distance
    /// from p falls monotonically towards it along the circle in both directions (|p − S(v)|² = |p − M|² + ρ² −
    /// 2·ρ·d·cos(v − v*), with d the distance of p from the axis in the plane of the circle), so it is also the
    /// nearest place of every arc that holds it, and the end of an arc nearer in angle is its nearest point otherwise.
    /// 0 for a point on the axis, from which every place lies equally far. On a chord (p − M) · X / |X|², whose
    /// distance falls monotonically towards it as well.
    ///
    /// Exact for a circle; on the fit, whose `x` and `y` are perpendicular and equally long only within its accuracy,
    /// the nearest point lies off by the relative error of the fit times the radius at most.
    ///
    /// # Cost
    /// O(1): an arc tangent.
    pub fn nearest_place(&self, p: Vec3) -> f64 {
        let d = p - self.centre;
        if self.chord {
            return d.dot(self.x) / self.x.dot(self.x);
        }
        atan2(d.dot(self.y), d.dot(self.x))
    }

    /// The place of the point of the arc over [v0, v1] nearest to `p`, and whether it is the nearest place of the
    /// whole circle ([`SectionCircle::nearest_place`]) rather than an end of the arc: the representative of the nearest
    /// place in [v0, v1] where it lies on the arc, otherwise the end nearer to it in angle, at which the distance is
    /// least along the arc because it falls monotonically towards the nearest place in both directions.
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite.
    ///
    /// # Cost
    /// O(1): an arc tangent.
    pub fn nearest_in(&self, p: Vec3, v0: f64, v1: f64) -> (f64, bool) {
        let nearest = self.nearest_place(p);
        let period = (!self.chord).then_some(TAU);
        match representative_in(nearest, v0, v1, period) {
            Some(v) => (v, true),
            None => (clamp_periodic(nearest, v0, v1, period), false),
        }
    }

    /// The circle through the fitted cross section, with the place v as its parameter: centre M, the frame of the
    /// axis X × Y with x along X (so y along the part of Y perpendicular to X), the radius ρ the mean of |X| and |Y|.
    /// Empty where the cross section contracts to a point within the linear resolution, or X and Y are parallel, and
    /// for a chord.
    ///
    /// The fit has X and Y perpendicular and of the same length only within its accuracy (see the invariant), so the
    /// circle deviates from [`SectionCircle::at`] by |cos v·(X − ρ·x) + sin v·(Y − ρ·y)| ≤ |X − ρ·x| + |Y − ρ·y|: half
    /// the difference of the lengths for X, and that plus the component of Y along X for Y, both of the order of the
    /// error of the fit ([`pm_numerics::FIT_ACCURACY`]), far below the linear resolution.
    ///
    /// Decision: the radius the mean of |X| and |Y|, which halves the larger of the deviations at v = 0 and v = π/2,
    /// where |X| alone is exact at the shoulder point and off by the whole difference a quarter turn further; the
    /// frame by orthogonalizing Y against X, as every frame of the kernel is built. Rejected: the nearest orthonormal
    /// pair to X and Y (a polar decomposition), which would share the error of the angle between both axes but costs
    /// an eigen decomposition for a deviation already far below the linear resolution.
    ///
    /// # Cost
    /// Two lengths, a cross product and a frame.
    pub fn to_circle(&self) -> Option<Circle> {
        if self.chord {
            return None;
        }
        let radius = (self.x.length() + self.y.length()) / 2.0;
        let axis = self.x.cross(self.y);
        // A radius within the linear resolution is a point; a radius is not negative.
        let contracted = match classify(radius, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        if contracted || axis.normalized().is_none() {
            return None;
        }
        Frame::new(self.centre, axis, self.x).map(|frame| Circle::new(frame, radius))
    }
}

/// A point of the fit of a blend surface: the curves of its cross section and the parameters of its contact points
/// on the supports, which start the exact cross sections near it. A vector space of 13 coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionPoint {
    /// The centre M of the circle.
    pub centre: Vec3,
    /// The radius vector X to the shoulder point.
    pub x: Vec3,
    /// The radius vector Y at a quarter turn.
    pub y: Vec3,
    /// (u, v) of the left contact point on its support.
    pub left: Vec2,
    /// (u, v) of the right contact point on its support.
    pub right: Vec2,
}

impl Add for SectionPoint {
    type Output = SectionPoint;
    fn add(self, o: SectionPoint) -> SectionPoint {
        SectionPoint {
            centre: self.centre + o.centre,
            x: self.x + o.x,
            y: self.y + o.y,
            left: self.left + o.left,
            right: self.right + o.right,
        }
    }
}

impl Sub for SectionPoint {
    type Output = SectionPoint;
    fn sub(self, o: SectionPoint) -> SectionPoint {
        SectionPoint {
            centre: self.centre - o.centre,
            x: self.x - o.x,
            y: self.y - o.y,
            left: self.left - o.left,
            right: self.right - o.right,
        }
    }
}

impl Mul<f64> for SectionPoint {
    type Output = SectionPoint;
    fn mul(self, k: f64) -> SectionPoint {
        SectionPoint {
            centre: self.centre * k,
            x: self.x * k,
            y: self.y * k,
            left: self.left * k,
            right: self.right * k,
        }
    }
}

impl VectorSpace for SectionPoint {
    const ZERO: SectionPoint = SectionPoint {
        centre: Vec3::ZERO,
        x: Vec3::ZERO,
        y: Vec3::ZERO,
        left: Vec2::ZERO,
        right: Vec2::ZERO,
    };
}

impl InnerProductSpace for SectionPoint {
    /// The sum of the scalar products of the parts.
    fn dot(self, o: SectionPoint) -> f64 {
        self.centre.dot(o.centre) + self.x.dot(o.x) + self.y.dot(o.y) + self.left.dot(o.left) + self.right.dot(o.right)
    }

    /// The angle in the space of all 13 coordinates.
    fn angle(self, o: SectionPoint) -> f64 {
        let (a, b) = (sqrt(self.dot(self)), sqrt(o.dot(o)));
        // Only a length of exactly zero has no direction; any other divides.
        if compare_exact(a, 0.0, "a length, not negative, whose zero alone has no direction") == Ordering::Equal
            || compare_exact(b, 0.0, "a length, not negative, whose zero alone has no direction") == Ordering::Equal
        {
            return 0.0;
        }
        let d = self * (1.0 / a) - o * (1.0 / b);
        let s = self * (1.0 / a) + o * (1.0 / b);
        2.0 * atan2(sqrt(d.dot(d)), sqrt(s.dot(s)))
    }
}

impl FitPoint for SectionPoint {
    const COORDINATES: usize = 13;

    fn coordinate(&self, i: usize) -> f64 {
        match i {
            0..3 => self.centre.component(i),
            3..6 => self.x.component(i - 3),
            6..9 => self.y.component(i - 6),
            9..11 => self.left.component(i - 9),
            _ => self.right.component(i - 11),
        }
    }

    fn from_coordinates(c: &[f64]) -> SectionPoint {
        SectionPoint {
            centre: Vec3::new(c[0], c[1], c[2]),
            x: Vec3::new(c[3], c[4], c[5]),
            y: Vec3::new(c[6], c[7], c[8]),
            left: Vec2::new(c[9], c[10]),
            right: Vec2::new(c[11], c[12]),
        }
    }
}

impl SectionPoint {
    /// The centre and the axes, the part the surface is evaluated from.
    fn shape(&self) -> SectionShape {
        SectionShape {
            centre: self.centre,
            x: self.x,
            y: self.y,
        }
    }
}

/// The centre M and the axes X and Y of a cross section of the fit, or their derivatives by u: the part of a
/// [`SectionPoint`] the surface is evaluated from, without the places of the contact points on the supports.
///
/// Decision: the evaluation on a spline of these nine coordinates ([`SectionFit::shape`]), not on that of all
/// thirteen. Horner's scheme takes each coordinate on its own, so the nine give the same bits, and an evaluation of
/// the surface, the hottest use of the fit (the quadrature of the mass of a face, the searches of the intersections),
/// costs nine thirteenths of the arithmetic and moves less: over the part tests the evaluation of the fit was a sixth
/// of the profile, and copies of its points another sixteenth.
#[derive(Clone, Copy, Debug, PartialEq)]
struct SectionShape {
    centre: Vec3,
    x: Vec3,
    y: Vec3,
}

impl Add for SectionShape {
    type Output = SectionShape;
    fn add(self, o: SectionShape) -> SectionShape {
        SectionShape {
            centre: self.centre + o.centre,
            x: self.x + o.x,
            y: self.y + o.y,
        }
    }
}

impl Sub for SectionShape {
    type Output = SectionShape;
    fn sub(self, o: SectionShape) -> SectionShape {
        SectionShape {
            centre: self.centre - o.centre,
            x: self.x - o.x,
            y: self.y - o.y,
        }
    }
}

impl Mul<f64> for SectionShape {
    type Output = SectionShape;
    fn mul(self, k: f64) -> SectionShape {
        SectionShape {
            centre: self.centre * k,
            x: self.x * k,
            y: self.y * k,
        }
    }
}

impl VectorSpace for SectionShape {
    const ZERO: SectionShape = SectionShape {
        centre: Vec3::ZERO,
        x: Vec3::ZERO,
        y: Vec3::ZERO,
    };
}

/// The number of coordinates of a [`SectionShape`]: three vectors in space.
const SHAPE_COORDINATES: usize = 9;

impl SectionShape {
    /// The shape with the coordinates `c` in the order of [`Coordinates::coordinates`].
    fn of_coordinates(c: [f64; SHAPE_COORDINATES]) -> SectionShape {
        SectionShape {
            centre: Vec3::new(c[0], c[1], c[2]),
            x: Vec3::new(c[3], c[4], c[5]),
            y: Vec3::new(c[6], c[7], c[8]),
        }
    }
}

impl Coordinates<SHAPE_COORDINATES> for SectionShape {
    /// The centre, then X, then Y, each x, y, z.
    fn coordinates(self) -> [f64; SHAPE_COORDINATES] {
        let c = [self.centre, self.x, self.y].map(|v| v.coordinates());
        std::array::from_fn(|d| c[d / 3][d % 3])
    }
}

/// A chunk of the fit of a blend surface over [lo, hi] of u: the core over [t0, t1], or the k-th chunk beyond one of
/// its ends ([`BlendSurface::extended`]).
///
/// Invariant: `spline` is defined over [lo, hi] (for a closed edge one period, which repeats moved by `winding`, zero
/// otherwise) and deviates from the exact cross sections by `error` ≤ [`pm_numerics::FIT_ACCURACY`], measured as |ΔM| +
/// √(|ΔX|² + |ΔY|²), a bound over all v, at the middle of every span; the contact points it carries
/// ([`BlendSurface::carried_contact`]) lie off the exact ones by at most [`pm_numerics::FIT_ACCURACY`] there, and by
/// `contact_error`, per side, at the places of all its exact cross sections. A chunk beyond the core joins the chunk
/// before it C2. Never changes after its build. Established by [`BlendSurface::core`] and [`BlendSurface::chunk`].
#[derive(Debug)]
pub struct SectionFit {
    lo: f64,
    hi: f64,
    spline: Pieces<SectionPoint>,
    /// The centre and the axes of `spline`, the same pieces of nine of its coordinates, from which the surface is
    /// evaluated ([`SectionShape`]).
    shape: Pieces<SectionShape>,
    /// The winding of the parameters on periodic supports per period of a closed edge; zero otherwise.
    winding: SectionPoint,
    error: f64,
    /// Per side (left, right) the largest distance of the contact point the fit carries from the exact one.
    contact_error: [f64; 2],
    /// Why the cross sections end at the outer side of this chunk before the end the definition fixes for it; empty
    /// where it reaches that end.
    limit: Option<DomainLimit>,
    /// The spans of the spline with their bounds for the search of the nearest point, built on first use.
    spans: Cache<SpanIndex>,
    /// The control points per span of the spline, in the order of [`Pieces::span_numbered`]: the table on first use, an
    /// entry when its span is first asked for. Used through [`SectionFit::hull_over`].
    ///
    /// Decision: a table of values built on first use, not a [`pm_cache::ChainCache`], whose links are built in order,
    /// each from the one before: a control net follows from its piece alone, and the chain would build all spans before
    /// the one asked for. Like a chain it is deterministic: an entry depends only on the spline.
    ///
    /// Rejected: an entry per span and quarter of the turn, or per span and range of v, for the boxes and cones: the
    /// ranges of v of a subdivision begin on a quarter for a fifth of the patches only, and neither pays beyond the
    /// control points, which save 2 % of the instructions of the rounds of the part tests; spans cut from an entry by
    /// de Casteljau, which round otherwise than from the piece and would change the bits of a box.
    ///
    /// # Cost
    /// 632 bytes per span of a chunk, about 22 KB for a chunk of 35 spans, allocated with the first question to the
    /// chunk; an entry costs a conversion to Bézier points and two steps of de Casteljau once, each question afterwards
    /// an atomic load and the copy of the 624 bytes.
    hulls: Cache<Box<[Cache<SpanHull>]>>,
    /// Per piece of `shape` its Bézier points and those of its hodograph as ranges that hold those of the datum
    /// ([`PieceRanges`]): the table on first use, an entry when its piece is first asked for. Used through
    /// [`SectionFit::piece_ranges`].
    ///
    /// Decision: kept, not formed per question. The cone of a span and quarter and the bounds of the higher
    /// derivatives ask for them per region, and the conversion with its sums of magnitudes and the hodograph on ranges
    /// cost about as much as the rest of a cone (measured: the cone of a blend over a region ×2.6 without the table).
    ///
    /// # Cost
    /// 1.6 KB per piece, about 28 KB for a chunk of 35 spans (18 pieces), allocated with the first question; an entry
    /// costs one conversion and one hodograph on ranges once, each question afterwards an atomic load.
    pieces: Cache<Box<[Cache<PieceRanges>]>>,
    /// Per span of `shape` the bounds of the derivatives up to the fourth of the centre and the axes over it
    /// ([`SectionFit::higher_bounds_over`]), in the order of [`Pieces::span_numbered`]: the table on first use, an entry
    /// when its span is first asked for whole.
    ///
    /// Decision: kept for whole spans. A region of the search that covers spans asks for them whole, and a span is half
    /// a piece, whose cuts on ranges in five orders cost more than the rest of the bounds.
    ///
    /// # Cost
    /// 80 bytes per span; an entry costs the cuts once, each question afterwards an atomic load.
    span_bounds: Cache<Box<[Cache<HigherShapeBounds>]>>,
}

/// Bounds of the derivatives of the centre and the axes of a fit over a range of u: per order k ≤ 4 of |M⁽ᵏ⁾| and of
/// √(|X⁽ᵏ⁾|² + |Y⁽ᵏ⁾|²), or |X⁽ᵏ⁾| on a chord.
type HigherShapeBounds = [[UpperBound; 5]; 2];

/// The Bézier points of a piece of the centre and the axes of a fit ([`SectionFit::shape`]) and those of its hodograph,
/// as ranges that hold those of the datum, the coefficients of the piece ([`Pieces::bezier_ranges`]; the hodograph
/// the differences times the degree over the width of the piece on ranges rounded outward), with the range of the
/// piece.
///
/// Invariant: `points` hold the Bézier points of the exact piece over `range`, `rates` those of its derivative.
/// Established by [`SectionFit::piece_ranges`].
///
/// # Cost
/// 1.6 KB, `Copy`.
#[derive(Clone, Copy, Debug)]
struct PieceRanges {
    range: (f64, f64),
    points: [[Range; SHAPE_COORDINATES]; PIECE_POINTS],
    rates: [[Range; SHAPE_COORDINATES]; PIECE_DEGREE],
}

impl SectionFit {
    /// The chunk over [lo, hi] from the fit `fitted` there, ending with `limit` at its outer side.
    ///
    /// # Cost
    /// A copy of nine of the thirteen coordinates of the pieces of the fit.
    fn new(lo: f64, hi: f64, fitted: Fitted, limit: Option<DomainLimit>) -> SectionFit {
        SectionFit {
            lo,
            hi,
            shape: fitted.spline.mapped(|p| p.shape()),
            spline: fitted.spline,
            winding: fitted.winding,
            error: fitted.error,
            contact_error: fitted.contact_error,
            limit,
            spans: Cache::new(),
            hulls: Cache::new(),
            pieces: Cache::new(),
            span_bounds: Cache::new(),
        }
    }

    /// The control points of the spline over [a, b] ([`Pieces::segment_over`]), kept where [a, b] is a whole span.
    ///
    /// # Preconditions
    /// a ≤ b, within the range of the spline.
    ///
    /// # Cost
    /// A binary search in the breaks and a copy; a conversion to Bézier points and two steps of de Casteljau where
    /// [a, b] is no whole span, or the first time.
    fn hull_over(&self, a: f64, b: f64) -> SpanHull {
        let hull_of = |a: f64, b: f64| {
            let mut hull = [SectionPoint::ZERO; PIECE_POINTS];
            for (slot, point) in hull.iter_mut().zip(self.spline.segment_over(a, b).hull()) {
                *slot = point;
            }
            hull
        };
        let (k, x, y) = self.spline.span_numbered((a + b) / 2.0);
        if !equal_exact(
            &[a, b],
            &[x, y],
            "a range against the boundaries of the span that holds it: only the same bits are the whole span",
        ) {
            return hull_of(a, b);
        }
        let table = self
            .hulls
            .get_or_build(|| (0..self.spline.span_count()).map(|_| Cache::new()).collect());
        *table[k].get_or_build(|| hull_of(x, y))
    }

    /// The ranges of the piece of `shape` that holds t ([`PieceRanges`]), kept.
    ///
    /// # Preconditions
    /// t lies within the range of the spline.
    ///
    /// # Cost
    /// A binary search in the breaks; a conversion with the sums of magnitudes and a hodograph on ranges the first
    /// time.
    fn piece_ranges(&self, t: f64) -> &PieceRanges {
        let piece = self.shape.piece(t);
        let table = self
            .pieces
            .get_or_build(|| (0..self.shape.breaks().len() - 1).map(|_| Cache::new()).collect());
        table[piece].get_or_build(|| {
            let breaks = self.shape.breaks();
            let range = (breaks[piece], breaks[piece + 1]);
            let points = self.shape.bezier_ranges::<SHAPE_COORDINATES>(piece);
            let mut rates = [[Range::point(0.0); SHAPE_COORDINATES]; PIECE_DEGREE];
            // The hodograph with the cut to the whole piece, which keeps the ranges as derived.
            derivative_coefficient_ranges::<SHAPE_COORDINATES, 2>(&points, range, range, |k, c| {
                if k == 1 {
                    rates.copy_from_slice(c);
                }
            });
            PieceRanges { range, points, rates }
        })
    }

    /// The bounds of the derivatives up to the fourth of the centre and the axes over [a, b] within one span
    /// ([`HigherShapeBounds`]): the piece that holds it as ranges ([`SectionFit::piece_ranges`]), derived whole and cut
    /// to [a, b] on ranges rounded outward ([`derivative_coefficient_ranges`]), the largest lengths of the
    /// coefficients, rounded up; kept where [a, b] is a whole span. `chord` says whether the axes are a chord's.
    ///
    /// # Preconditions
    /// a ≤ b within one span of the spline; `chord` is the same for every question to this fit.
    ///
    /// # Cost
    /// A binary search; the hodographs and cuts of five orders on ranges where [a, b] is no whole span, or the first
    /// time.
    fn higher_bounds_over(&self, a: f64, b: f64, chord: bool) -> HigherShapeBounds {
        let bounds = |a: f64, b: f64| {
            let piece = self.piece_ranges((a + b) / 2.0);
            let (x, y) = piece.range;
            let part = (
                larger_exact(a, x, "a part within its piece; a tie changes nothing"),
                smaller_exact(b, y, "a part within its piece; a tie changes nothing"),
            );
            let mut out = [[UpperBound::ZERO; 5]; 2];
            derivative_coefficient_ranges::<SHAPE_COORDINATES, 5>(&piece.points, (x, y), part, |k, coefficients| {
                for c in coefficients {
                    out[0][k] = out[0][k].larger(UpperBound::length_over([c[0], c[1], c[2]]));
                    let along = if chord {
                        UpperBound::length_over([c[3], c[4], c[5]])
                    } else {
                        UpperBound::length_over([c[3], c[4], c[5], c[6], c[7], c[8]])
                    };
                    out[1][k] = out[1][k].larger(along);
                }
            });
            out
        };
        let (k, x, y) = self.shape.span_numbered((a + b) / 2.0);
        if !equal_exact(
            &[a, b],
            &[x, y],
            "a range against the boundaries of the span that holds it: only the same bits are the whole span",
        ) {
            return bounds(a, b);
        }
        let table = self
            .span_bounds
            .get_or_build(|| (0..self.shape.span_count()).map(|_| Cache::new()).collect());
        *table[k].get_or_build(|| bounds(x, y))
    }
}

/// The control points of the cross section over a span of u, in the space of the definition.
type SpanHull = [SectionPoint; PIECE_POINTS];

/// The centre M and the axes X and Y of a control point of a cross section, or their rates, with the placement.
type PlacedSection = (Vec3, Vec3, Vec3);

/// A fit of the cross sections of a blend surface over a range of u, the parts of a [`SectionFit`] that the fit
/// gives: the spline with its winding, its largest deviation and that of the contact points it carries, per side.
struct Fitted {
    spline: Pieces<SectionPoint>,
    winding: SectionPoint,
    error: f64,
    contact_error: [f64; 2],
}

/// The chunks of the fit of a blend surface, in the space of its definition: the data of the surface.
///
/// Invariant: `chunks` follow each other along u, each beginning where the one before ends and joined to it C2;
/// `chunks[core]` is the chunk over [t0, t1] (the whole fit of a closed edge, which has no other), and the k-th chunk
/// beyond it on either side ends where the definition fixes it ([`BlendSurface::chunk_end`]) or before, with its
/// limit: each chunk follows from the definition and the chunk before it alone. `ends` says per end of the data,
/// before (0) and beyond (1), why they end there: the limit of the outermost chunk on that side, or
/// [`DomainLimit::EndOfData`] where that chunk reaches its end and nobody asked beyond it, or
/// [`DomainLimit::NoSection`] at a run-out of [t0, t1]; `ends` empty for a closed edge, whose data repeat. Empty only
/// while [`BlendSurface::new`] builds the core. Never changes once built: an extension builds new data that share the
/// chunks. Established by [`BlendSurface::new`] and [`BlendSurface::extended`].
///
/// # Cost
/// A pointer per chunk; the chunks are shared by every surface extended from the same one.
#[derive(Debug, Default)]
struct BlendFits {
    chunks: Vec<Arc<SectionFit>>,
    core: usize,
    ends: [Option<DomainLimit>; 2],
}

/// What a blend surface is, in the space of its definition: the supports, the cross section, the edge, the range
/// [t0, t1] of its face and where its first cross section is found, and what follows from these without solving a
/// cross section. Two surfaces of one definition (and placement) are the same surface ([`PartialEq`] of
/// [`BlendSurface`]), whatever data they hold.
///
/// Invariant: t0 < t1; a start at a cross section lies at t0 or t1, a start between run-outs strictly inside; a chord
/// ([`BlendSection::Chamfer`]) has constant offsets, lies on no curve and does not run out; `closed` is true exactly
/// where the edge is periodic and t1 lies one period on from t0 or beyond, within the parameter resolution;
/// `offset_scale` is [1, 1] for a circle and the two offsets over the larger one for a chord. These derived values
/// follow from the others alone, without data and without a continuation. Established by [`BlendDefinition::new`].
///
/// # Cost
/// 560 bytes on 64-bit targets (measured by `the_sizes_of_a_blend_surface_and_its_parts`), half of it the two
/// supports by value (136 bytes each: a support surface is held, not shared); the cross section is shared.
#[derive(Clone)]
struct BlendDefinition {
    left: BlendSupport,
    right: BlendSupport,
    section: Arc<BlendSection>,
    edge: Curve,
    t0: f64,
    t1: f64,
    start: BlendStart,
    /// Whether u is periodic ([`BlendSurface::is_closed`]), derived from the edge and [t0, t1]: every evaluation asks.
    closed: bool,
    /// Per side the distance of the centre from that support as a fraction of the larger one: 1 on both for a circle,
    /// the offsets over their larger one for a chord, whose `radius` is the larger one. Derived from `section`.
    offset_scale: [f64; 2],
}

impl BlendDefinition {
    /// The definition of the blend between `left` and `right` along `edge` over [t0, t1] with the cross section
    /// `section`, its first cross section found at `start`, with what follows from these alone: whether u is periodic
    /// and the scale of the offsets.
    ///
    /// # Preconditions
    /// t0 < t1; a start at a cross section lies at t0 or t1; a start between run-outs strictly between them.
    ///
    /// # Errors
    /// [`BlendSurfaceError::Unsupported`] for a chamfer whose offsets vary, or that lies on a curve or runs out: its
    /// cross section has no meaning where a support is a line in it, and a chord without a width has no cross section.
    ///
    /// # Cost
    /// O(1).
    fn new(
        left: BlendSupport,
        right: BlendSupport,
        section: Arc<BlendSection>,
        edge: Curve,
        (t0, t1): (f64, f64),
        start: BlendStart,
    ) -> Result<BlendDefinition, BlendSurfaceError> {
        assert!(
            compare_exact(
                t0,
                t1,
                "the ends of the range as given, whose order is the precondition"
            ) == Ordering::Less,
            "a blend surface lies over t0 < t1, got {t0} and {t1}"
        );
        assert!(
            match start {
                BlendStart::Edge(_) => true,
                BlendStart::Section(u, _) => {
                    compare_exact(u, t0, "a start as given, at an end of the range itself") == Ordering::Equal
                        || compare_exact(u, t1, "a start as given, at an end of the range itself") == Ordering::Equal
                }
                BlendStart::RunOuts(r) => {
                    compare_exact(t0, r.start.0, "a start as given, inside the range") == Ordering::Less
                        && compare_exact(r.start.0, t1, "a start as given, inside the range") == Ordering::Less
                }
            },
            "a blend surface starts at a cross section at an end of [{t0}, {t1}], got {start:?}"
        );
        let offset_scale = match section.as_ref() {
            BlendSection::Circular(_) => [1.0, 1.0],
            BlendSection::Chamfer(..) => {
                let on_curve = matches!(left, BlendSupport::Curve(_)) || matches!(right, BlendSupport::Curve(_));
                let (Some([l, r]), false, false) = (
                    section.constant_offsets(),
                    on_curve,
                    matches!(start, BlendStart::RunOuts(_)),
                ) else {
                    return Err(BlendSurfaceError::Unsupported);
                };
                let larger = larger_exact(
                    l,
                    r,
                    "stored sizes of the cross section, the larger of which is its lever; a tie changes nothing",
                );
                [l / larger, r / larger]
            }
        };
        // An end one period on from the start within the parameter resolution is that end.
        let closed = edge.period().is_some_and(|p| match compare_parameters(t1, t0 + p) {
            Comparison::Within | Comparison::Greater => true,
            Comparison::Less => false,
        });
        Ok(BlendDefinition {
            left,
            right,
            section,
            edge,
            t0,
            t1,
            start,
            closed,
            offset_scale,
        })
    }
}

/// What a blend surface holds of its definition, built from it and never changed: the chunks of the fit, the limits
/// of the cross section at the run-outs, the arc length of the edge, and the pieces that continue the edge beyond the
/// end of the data of its curve. An extension ([`BlendSurface::extended`]) holds new data that share all of these.
///
/// Invariant: every value follows from the definition, from the continuation its creator gave, which continues the
/// edge (the precondition of [`BlendSurface::new_continued`]), and from the data of a support that is itself a blend
/// surface; the chunks also from the windows the surface was extended to, as far as the definition fixes their ends.
/// Where two surfaces of one definition both hold data over a place, these are the same there, except where a support
/// that is a blend surface holds data over less in one than in the other: its supports are equal by their definition,
/// not by the extent of their data, and where the data of the support end, the cross sections of this surface end
/// there ([`DomainLimit::NoSection`]) and a chunk is cut short at its last cross section, with other bits, while
/// over the wider support it goes on (see the module: whoever builds on such a support extends it first, and until
/// every builder does, this exception stands). One surface may hold more than the other (an extension, or a
/// continuation where the other has none), and they are the same surface ([`PartialEq`] of [`BlendSurface`]).
/// Established by [`BlendSurface::new_continued`] and [`BlendSurface::extended`].
///
/// # Cost
/// 1256 bytes on 64-bit targets (measured by `the_sizes_of_a_blend_surface_and_its_parts`), 1232 of them the two
/// limits of the run-outs, held by value whether there are run-outs or not; the chunks and the pieces are shared.
#[derive(Clone)]
struct BlendData {
    fits: Arc<BlendFits>,
    /// Per end of [t0, t1] the limit of the cross section where the supports become tangent there, derived from the
    /// start of the definition.
    run_outs: [Option<RunOutSection>; 2],
    /// What continues the edge beyond the ends of the data of its curve, with the pieces asked of it: part of the data
    /// like the chunks of the fit, not of the definition. Empty where its creator gave no continuation: the edge then
    /// ends where its data end.
    beyond: Option<Arc<ContinuedPieces<ChunkEnds>>>,
    /// The arc length of the edge over [t0, t1] along its course, for the fraction of a course that is not constant; 0
    /// otherwise. Derived from the course of the edge, beyond the data of its curve from the continuation.
    length: f64,
}

/// The surface of a blend that does not fold: see the module. Its definition (what fixes the surface: supports, cross
/// section, edge, range and start) and its data (the fit and what is derived with it) are two values; the placement
/// moves both.
///
/// Invariant: at every u of [t0, t1] there is a cross section touching both supports, the centre on the sides
/// `centre` of both; the left contact point lies at negative, the right one at positive place on it; the fit covers
/// [t0, t1] and every window it was extended to as far as the cross sections reach. Established by
/// [`BlendSurface::new`], which builds the chunk over [t0, t1], and [`BlendSurface::extended`].
///
/// # Cost
/// 1920 bytes on 64-bit targets (measured by `the_sizes_of_a_blend_surface_and_its_parts`): the definition and the
/// data by value, the placement and a pointer to the values in place. The fit, built with the surface and shared by
/// its extensions, holds per span of a chunk the six points of a quintic of the 13 coordinates of the fit (104 bytes
/// each) and of the 9 of the shape (72 bytes each) and a break of each, 1072 bytes, so about 37 KB for a chunk of 35
/// spans; the index of the spans and the control points per span come on first use.
#[derive(Clone)]
pub struct BlendSurface {
    definition: BlendDefinition,
    data: BlendData,
    placement: Transform,
    /// The values that depend on the placement, kept after their first use; empty for a new placement.
    placed: Arc<PlacedValues>,
}

/// The bits of a region of the parameters, ([`total_order_key`] of u₀, v₀, u₁, v₁), the key of [`PlacedValues`].
type RegionKey = [i64; 4];

/// The values of the surface with its placement that are kept after their first use: over regions of more than one span
/// of the fit in u ([`BlendSurface::kept`]) its box, the cone of its normals and the bounds of its derivatives; and σ of
/// the tube distance ([`BlendSurface::tube_side`]), asked for with every value of the distance.
///
/// Decision: kept for regions of several spans, built on first use. The trees of patches of the curve × surface
/// intersections are built per curve, and their nodes near the root cover a face of a blend over a hundred spans; every
/// intersection with the same face asked again for their box, cone and bounds, each a pass over all spans and quarters
/// (the cone 270 cross products per span and quarter): the rounds of a ring revolved by 324 degrees asked for 127,000
/// cones of quarters, nearly all of them over such regions. A region within one span is a leaf of a subdivision, of
/// which there are many, rarely asked twice, and it is not kept. Rejected: the cone per span and quarter, whose lookup
/// costs about as much as a cone of a region of a few spans and whose merge over a hundred spans stays; the trees
/// kept per face, which their searches own.
///
/// Invariant: every value is the one computed without the cache; an entry never changes. Established by
/// [`BlendSurface::kept`] and [`BlendSurface::tube_side`], which build a value only from the surface and the region.
///
/// # Cost
/// Per region kept its key and value in a map node, about a hundred bytes; three maps and a number per placed surface.
#[derive(Default)]
struct PlacedValues {
    boxes: KeyedCache<RegionKey, Box3>,
    cones: KeyedCache<RegionKey, NormalCone>,
    derivatives: KeyedCache<RegionKey, Option<Vec2>>,
    side: Cache<f64>,
}

/// The limit of the cross section at a run-out, where the system of the cross section is singular.
#[derive(Clone, Copy, Debug)]
struct RunOutSection {
    /// The solution with the closed form of its centre and contact points; its rates come from the cross sections
    /// beside.
    solution: Solution,
    /// The derivative of the point of the fit by u, from the cross sections beside.
    rate: SectionPoint,
    /// The cross section at the break of the edge nearest to the run-out up to which every break is conditioned
    /// ([`RUN_OUT_CONDITIONED_OPENING_SQUARED`]), with the second derivative of its ball by u: where the motion of the
    /// ball is resolved, the start of the stretch over which [`BlendSurface::node`] models it.
    anchor: (Solution, Vec3),
}

/// The ends of a blend surface where its supports become tangent, with the place where they are not.
///
/// Invariant: at least one end is given, and `start.0` lies strictly inside [t0, t1], where the supports open.
/// Established by the operation, which knows the opening of the edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlendRunOuts {
    /// A parameter inside the range and the parameters on the left and the right support of a point near edge(u) there.
    pub start: (f64, [Vec2; 2]),
    /// Per end of the range, t0 and t1, where the supports become tangent: the parameters on the left and the right
    /// support of the point they share there.
    pub ends: [Option<[Vec2; 2]>; 2],
}

/// Where the first cross section of a blend surface is found, from which every other is marched.
///
/// Addition: the geometry names no start, but a procedural surface needs one for its Newton, as the intersection
/// curve has its seed; only the operation knows it from the topology.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BlendStart {
    /// At t0 by continuation in the radius from 0, where both contact points are edge(t0) itself: the parameters on
    /// the left and the right support of a point near edge(t0). For an edge that lies on both supports.
    Edge([Vec2; 2]),
    /// At u, which is t0 or t1, with the full radius from the parameters on the left and the right support of the
    /// contact points of a cross section known there: the piece after a change of support starts at the cross
    /// section where the piece before it ends, and the edge does not lie on its new support.
    Section(f64, [Vec2; 2]),
    /// Inside the range by continuation in the radius as for [`BlendStart::Edge`], since the supports are tangent at an
    /// end of the range: the edge has no cross section to grow from there, and the surface ends at that end.
    RunOuts(BlendRunOuts),
}

impl BitHash for BlendStart {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        let (u, seeds) = match *self {
            BlendStart::Edge(seeds) => (None, seeds),
            BlendStart::Section(u, seeds) => (Some(u), seeds),
            BlendStart::RunOuts(r) => (Some(r.start.0), r.start.1),
        };
        u.bit_hash(state);
        seeds.bit_hash(state);
        if let BlendStart::RunOuts(r) = self {
            for end in r.ends {
                end.is_some().bit_hash(state);
                if let Some(end) = end {
                    end.bit_hash(state);
                }
            }
        }
    }
}

/// Why a blend surface cannot be built.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BlendSurfaceError {
    /// At t there is no cross section that touches both supports: the edge is more tightly curved than the radius, the
    /// radius changes faster than the centre moves, or the radius does not fit between the supports. The operation
    /// turns it into its error `TooBig`.
    NoSection(f64),
    /// At t the contact points of a chord lie closer than the minimum size, or on each other: no band to build. The
    /// operation turns it into its error `TooSmall`.
    TooNarrow(f64),
    /// The procedural surface has no chord yet: a chamfer that does not fold. The operation reports the edge as not
    /// supported.
    Unsupported,
}

/// A solution of the system of the cross section at u, with its derivatives by u.
#[derive(Clone, Copy, Debug)]
struct Solution {
    u: f64,
    /// (u, v) on the left support, then on the right one.
    x: [f64; 4],
    /// dx/du.
    rate: [f64; 4],
    ball: Vec3,
    ball_rate: Vec3,
    radius: f64,
    radius_rate: f64,
    /// The second derivative of the radius by u.
    radius_accel: f64,
    contacts: [Vec3; 2],
    contact_rates: [Vec3; 2],
}

/// A support evaluated at (u, v) for the system: the point, the unit normal (that of the surface) and its
/// derivatives by u and v, and the derivatives of the point.
struct SupportPoint {
    point: Vec3,
    normal: Vec3,
    su: Vec3,
    sv: Vec3,
    nu: Vec3,
    nv: Vec3,
}

/// The second derivatives of a support at (u, v), of the point and of the unit normal, for the second order of the
/// system ([`BlendSurface::accelerations`]).
struct SupportBend {
    suu: Vec3,
    suv: Vec3,
    svv: Vec3,
    nuu: Vec3,
    nuv: Vec3,
    nvv: Vec3,
}

impl SupportPoint {
    /// The support at (u, v): n = N / |N| with N = S_u × S_v oriented like the normal of the surface, and its
    /// derivatives (N_u − n (n · N_u)) / |N| by Weingarten's rule; empty where N vanishes (a pole).
    ///
    /// # Cost
    /// The derivatives of the surface up to the second order.
    fn at(surface: &Surface, u: f64, v: f64) -> Option<SupportPoint> {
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
    fn bent(surface: &Surface, u: f64, v: f64) -> Option<(SupportPoint, SupportBend)> {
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
    fn along(&self, p: &SupportPoint, w: Vec2, s: [f64; 3]) -> Vec3 {
        let (wu, wv) = (w.x, w.y);
        let point = self.suu * (wu * wu) + self.suv * (2.0 * wu * wv) + self.svv * (wv * wv);
        let normal = self.nuu * (wu * wu) + self.nuv * (2.0 * wu * wv) + self.nvv * (wv * wv);
        point + normal * s[0] + (p.nu * wu + p.nv * wv) * (2.0 * s[1]) + p.normal * s[2]
    }
}

impl BlendSurface {
    /// The blend surface between `left` and `right` along `edge`, whose face lies over [t0, t1], its first cross
    /// section found at `start` ([`BlendStart`]). Checks that there is a cross section at every t of [t0, t1] by
    /// building the chunk of the fit over it.
    ///
    /// # Preconditions
    /// t0 < t1; the left support lies at negative place on the cross section at the start (see [`SupportSide`]); a
    /// start at a cross section lies at t0 or t1; a start between run-outs strictly between them. A support may be a
    /// surface or a curve on the surface of a face ([`BlendSupport`]).
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at the first t where there is no cross section;
    /// [`BlendSurfaceError::Unsupported`] for a chamfer whose offsets vary, or that lies on a curve or runs out: its
    /// cross section has no meaning where a support is a line in it, and a chord without a width has no cross section.
    ///
    /// # Cost
    /// The fit over [t0, t1] ([`BlendSurface::fit_over`]): a few Newton solves of the system of four unknowns per node
    /// and per check, one of each per span; for a course that is not constant the arc length of the edge.
    pub fn new(
        left: BlendSupport,
        right: BlendSupport,
        section: Arc<BlendSection>,
        edge: Curve,
        t0: f64,
        t1: f64,
        start: BlendStart,
    ) -> Result<BlendSurface, BlendSurfaceError> {
        BlendSurface::new_continued(left, right, section, edge, (t0, t1), start, None)
    }

    /// [`BlendSurface::new`] along an edge that `continuation` continues beyond the ends of the data of its curve (the
    /// data of an intersection, bounded where they end): the cross sections there, of the range or of an extension
    /// ([`BlendSurface::extended`]), lie along the pieces it gives, which the surface keeps with its data. The
    /// definition holds the edge as built: the surface is the same (==, its hash) whatever it was extended to.
    ///
    /// Decision: the continuation is part of the data, not of the definition. A blend of an intersection edge beyond
    /// its end is the same surface as the one over the edge alone; the pieces beyond follow from the definition alone,
    /// each up to an end it fixes (the end of [t0, t1], the outer ends of the chunks), so that a wider window keeps the
    /// bits of a narrower one, stepwise as at once. Rejected: an edge curve joined with its continuation in the
    /// definition, whose surface would differ with every reach someone asked for.
    ///
    /// # Preconditions
    /// As for [`BlendSurface::new`]; `continuation` continues `edge`, and its answers depend on the edge alone: two
    /// continuations of the same edge give the same pieces for the same questions, whatever was asked of them before.
    /// The data over a place and the arc length beyond the data of the edge rest on this.
    ///
    /// # Errors
    /// As for [`BlendSurface::new`]; [`BlendSurfaceError::NoSection`] also where the edge cannot be continued up to an
    /// end of [t0, t1].
    ///
    /// # Cost
    /// As for [`BlendSurface::new`], and the pieces of the continuation over [t0, t1] beyond the data of the edge.
    #[allow(
        clippy::too_many_arguments,
        reason = "the parameters of a blend surface, its start and what continues its edge"
    )]
    pub fn new_continued(
        left: BlendSupport,
        right: BlendSupport,
        section: Arc<BlendSection>,
        edge: Curve,
        (t0, t1): (f64, f64),
        start: BlendStart,
        continuation: Option<Arc<dyn Continuation>>,
    ) -> Result<BlendSurface, BlendSurfaceError> {
        let definition = BlendDefinition::new(left, right, section, edge, (t0, t1), start)?;
        let measured = match definition.section.as_ref() {
            BlendSection::Circular(law) => !law.is_constant(),
            BlendSection::Chamfer(..) => false,
        };
        let mut surface = BlendSurface {
            definition,
            data: BlendData {
                fits: Arc::new(BlendFits::default()),
                run_outs: [None, None],
                beyond: continuation.map(|c| Arc::new(ContinuedPieces::new(c, ChunkEnds { t0, t1 }))),
                length: 0.0,
            },
            placement: Transform::IDENTITY,
            placed: Arc::new(PlacedValues::default()),
        };
        if measured {
            surface.data.length = surface
                .course()
                .length(t0, t1)
                .map_err(|_| BlendSurfaceError::NoSection(t0))?;
        }
        if let BlendStart::RunOuts(r) = start {
            for (k, end) in r.ends.iter().enumerate() {
                if let Some(seeds) = end
                    && surface.offset_collapses(if k == 0 { t0 } else { t1 }, *seeds)
                {
                    return Err(BlendSurfaceError::NoSection(if k == 0 { t0 } else { t1 }));
                }
            }
            let first = surface.first().map_err(|_| BlendSurfaceError::NoSection(r.start.0))?;
            for (k, end) in r.ends.iter().enumerate() {
                if let Some(seeds) = end {
                    let limit = surface.run_out_section(k, *seeds, first);
                    surface.data.run_outs[k] = Some(limit.map_err(|_| {
                        BlendSurfaceError::NoSection(if k == 0 {
                            surface.definition.t0
                        } else {
                            surface.definition.t1
                        })
                    })?);
                }
            }
        }
        let core = surface.core().map_err(BlendSurfaceError::NoSection)?;
        let ends = if surface.is_closed() {
            [None, None]
        } else {
            [0, 1].map(|k| {
                Some(if surface.data.run_outs[k].is_some() {
                    DomainLimit::NoSection
                } else {
                    DomainLimit::EndOfData
                })
            })
        };
        surface.data.fits = Arc::new(BlendFits {
            chunks: vec![Arc::new(core)],
            core: 0,
            ends,
        });
        Ok(surface)
    }

    /// Whether the ball at the run-out at `end` has no neighbours: at the point of the parameters `seeds` the offset of
    /// a support by the radius there collapses to a curve, the centre of curvature of a cylinder or a sphere of the
    /// radius of the ball. A mitre of two rounds of the radius of the blend has such an end, the offsets of both being
    /// their axes; every ball then lies on one point of the axes, and there is no path of the centre to march along.
    /// Asked first, since it costs two evaluations against the failed Newtons of the continuation in the radius.
    ///
    /// # Cost
    /// An evaluation of each support with its first derivatives.
    fn offset_collapses(&self, end: f64, seeds: [Vec2; 2]) -> bool {
        let Ok(r) = self.radius(end) else {
            return false;
        };
        [0, 1].into_iter().any(|side| {
            let Some(p) = self.support_point(side, seeds[side].x, seeds[side].y) else {
                return false;
            };
            let s = self.sigma(side) * r[0];
            let (du, dv) = (p.su + p.nu * s, p.sv + p.nv * s);
            let speed = p.su.cross(p.sv).length();
            // The area of the offset per area of the support is the product of 1 − s·κ over both principal directions.
            classify(du.cross(dv).length() / speed, ANGULAR_RESOLUTION) != Comparison::Greater
        })
    }

    /// The edge as the cross sections read it: its curve, continued beyond the ends of its data where a continuation
    /// is given ([`BlendSurface::new_continued`]).
    fn course(&self) -> Course<'_> {
        Course::of(self)
    }

    /// The limit of the cross section at the run-out at u, if u is an end of the range where the surface runs out.
    fn run_out_at(&self, u: f64) -> Option<&RunOutSection> {
        [self.definition.t0, self.definition.t1]
            .iter()
            .zip(&self.data.run_outs)
            .find_map(|(&end, limit)| limit.as_ref().filter(|_| same_parameter(u, end)))
    }

    /// Whether the cross section of the solution `s` beside a run-out resolves the motion of its circle: the opening of the supports at its contact points, the sine of the angle between their normals, at
    /// least √[`RUN_OUT_CONDITIONED_OPENING_SQUARED`]. A support with a pole at a contact point gives no opening, and
    /// the cross section counts as not conditioned.
    ///
    /// # Cost
    /// An evaluation of each support with its first derivatives.
    fn is_conditioned(&self, s: &Solution) -> bool {
        let (Some(a), Some(b)) = (
            self.support_point(0, s.x[0], s.x[1]),
            self.support_point(1, s.x[2], s.x[3]),
        ) else {
            return false;
        };
        // The opening is a sine measured from two normals, against a bound of conditioning: within the angular
        // resolution of the bound either side serves, and the bound is the decision.
        match compare_with_tolerance(
            a.normal.cross(b.normal).length(),
            sqrt(RUN_OUT_CONDITIONED_OPENING_SQUARED),
            ANGULAR_RESOLUTION,
        ) {
            Comparison::Greater | Comparison::Within => true,
            Comparison::Less => false,
        }
    }

    /// Whether the supports become tangent at the end `k` of [t0, t1] (0 at t0, 1 at t1), where the band between the
    /// contact curves closes in a point and the surface ends.
    pub fn runs_out(&self, k: usize) -> bool {
        self.data.run_outs[k].is_some()
    }

    /// The limit of the cross section at the end `k` of [t0, t1], where the supports touch in the point of the
    /// parameters `seeds`: the system is singular there, its centre S + σ·r·n and contact points are known in closed
    /// form, and the motion of the centre, of the circle and of the contact points are the limits of those of the cross
    /// sections that come up to it. All of these are analytic in u across the end, though the Jacobian is not
    /// invertible there, so they follow from [`RUN_OUT_END_RATE`] over cross sections beside the end, at a step of
    /// [`RUN_OUT_SPAN_DIVISOR`] of the stretch from the end to the break of the edge nearest to it up to which every
    /// break from `first` on is conditioned ([`RUN_OUT_CONDITIONED_OPENING_SQUARED`]), from `first` itself where the
    /// first break is not.
    ///
    /// Decision: the stretch up to the last conditioned break, not the last span of the edge. A trace of an edge that
    /// ends at the tangent point of its supports refines its spans towards that singular end, so the last span can lie
    /// wholly where the system resolves no rate: 2.4 · 10⁻⁵ long on the rim rounded up to the tangent point of its wall
    /// with a boss, whose rate at the end came out 12.6° off the cross sections before it. Over the stretch the edge
    /// joins its pieces at least C2 (a trace) and the differences hold to the order of that join; their accuracy is
    /// decided by the fit, which measures its last span at its middle. Rejected: the closed form of the second order
    /// (below); leaving the breaks of the stretch out of the nodes of the fit, which smoothed the circles further but
    /// stalled the fit of the round of r = 1 of a partly revolved region (a trace joins its pieces only C2, and the
    /// contact points missed the accuracy beside such a join).
    ///
    /// Decision: rates from differences at the run-out alone, against the rule of closed forms for the nodes of the fit
    /// ([`Self::fit_over`]). The second order of the singular system would need the second fundamental forms of both
    /// offset supports for the direction of the spine (the root of a quadratic form) and, for the frame of the circle,
    /// its third order. Differences here decide no accuracy: every span of the fit is measured at its middle against an
    /// exact cross section, and a worse rate at the end only halves the last span further. Rejected: stopping the fit
    /// short of the end, which leaves a gap in the surface for a band that has no width there but a real extent.
    ///
    /// # Errors
    /// [`SolveError`] where a cross section beside the end has no solution, or a support has a pole at `seeds`.
    ///
    /// # Cost
    /// A march through the spans of the edge from `first` and through [`RUN_OUT_END_RATE`]`.len() − 1` cross sections.
    fn run_out_section(&self, k: usize, seeds: [Vec2; 2], first: Solution) -> Result<RunOutSection, SolveError> {
        let (end, breaks) = (
            if k == 0 { self.definition.t0 } else { self.definition.t1 },
            self.course().spans(self.definition.t0, self.definition.t1),
        );
        // Through the breaks between the start of the march and the end of the range, then the cross sections beside the
        // end from the far one in.
        let mut towards: Vec<f64> = breaks
            .iter()
            .copied()
            .filter(|&b| {
                let between = |lo: f64, hi: f64| {
                    compare_exact(lo, b, "a break of the edge against the end of a march") == Ordering::Less
                        && compare_exact(b, hi, "a break of the edge against the end of a march") == Ordering::Less
                };
                if k == 0 {
                    between(end, first.u)
                } else {
                    between(first.u, end)
                }
            })
            .collect();
        if k == 0 {
            towards.reverse();
        }
        // The march goes on through the breaks that are not conditioned, as the path to the cross sections beside.
        let mut path = vec![first];
        let (mut inner, mut conditioned) = (first, true);
        for u in towards {
            let at = self.march(&path[path.len() - 1], u, 0)?;
            conditioned = conditioned && self.is_conditioned(&at);
            if conditioned {
                inner = at;
            }
            path.push(at);
        }
        let step = (inner.u - end) / RUN_OUT_SPAN_DIVISOR;
        let count = RUN_OUT_END_RATE.len() - 1;
        let far = end + step * count as f64;
        // From the last solution of the path before the far cross section beside the end, on the side away from it.
        let mut at = *path
            .iter()
            .rev()
            .find(|s| {
                compare_exact(
                    (s.u - far) * step,
                    0.0,
                    "a place of the march against the far cross section beside the end, of one parameter",
                ) == Ordering::Greater
            })
            .unwrap_or(&first);
        let mut beside: Vec<Solution> = Vec::with_capacity(count);
        for j in (1..=count).rev() {
            at = self.march(&at, end + step * j as f64, 0)?;
            beside.push(at);
        }
        beside.reverse();
        let place = |side: usize| {
            let near = Vec2::new(beside[0].x[2 * side], beside[0].x[2 * side + 1]);
            self.support_unrolled(side, seeds[side], near)
        };
        let (a_uv, b_uv) = (place(0), place(1));
        let a = self.support_point(0, a_uv.x, a_uv.y).ok_or(SolveError::Singular)?;
        let b = self.support_point(1, b_uv.x, b_uv.y).ok_or(SolveError::Singular)?;
        let r = self.radius(end)?;
        let rate_of = |at_end: Vec3, of: &dyn Fn(&Solution) -> Vec3| {
            let sum = beside
                .iter()
                .zip(&RUN_OUT_END_RATE[1..])
                .fold(at_end * RUN_OUT_END_RATE[0], |sum, (s, &c)| sum + of(s) * c);
            sum * (1.0 / step)
        };
        let x = [a_uv.x, a_uv.y, b_uv.x, b_uv.y];
        let rate = std::array::from_fn(|i| {
            let sum = beside
                .iter()
                .zip(&RUN_OUT_END_RATE[1..])
                .fold(x[i] * RUN_OUT_END_RATE[0], |sum, (s, &c)| sum + s.x[i] * c);
            sum / step
        });
        let ball = a.point + a.normal * (self.sigma(0) * r[0]);
        let solution = Solution {
            u: end,
            x,
            rate,
            ball,
            // The ball stays on both offsets of the supports, so it moves in their common tangent plane: what the
            // differences leave along the normal would tilt the plane of the circle.
            ball_rate: {
                let moved = rate_of(ball, &|s| s.ball);
                moved - a.normal * a.normal.dot(moved)
            },
            radius: r[0],
            radius_rate: r[1],
            radius_accel: r[2],
            contacts: [a.point, b.point],
            contact_rates: [
                rate_of(a.point, &|s| s.contacts[0]),
                rate_of(b.point, &|s| s.contacts[1]),
            ],
        };
        let rate = beside
            .iter()
            .zip(&RUN_OUT_END_RATE[1..])
            .try_fold(self.fit_point(&solution)? * RUN_OUT_END_RATE[0], |sum, (s, &c)| {
                Ok::<_, SolveError>(sum + self.fit_point(s)? * c)
            })?
            * (1.0 / step);
        let anchor = (inner, self.accelerations(&inner)?.1);
        Ok(RunOutSection { solution, rate, anchor })
    }

    /// The left support.
    pub fn left(&self) -> &BlendSupport {
        &self.definition.left
    }

    /// The right support.
    pub fn right(&self) -> &BlendSupport {
        &self.definition.right
    }

    /// The support of `side`.
    pub fn support(&self, side: SupportSide) -> &BlendSupport {
        match side {
            SupportSide::Left => &self.definition.left,
            SupportSide::Right => &self.definition.right,
        }
    }

    /// The cross section, shared with the face.
    pub fn section(&self) -> &Arc<BlendSection> {
        &self.definition.section
    }

    /// The blended edge, in the space of the definition.
    pub fn edge(&self) -> &Curve {
        &self.definition.edge
    }

    /// The length of the blended edge over [t0, t1] as the cross sections read it: along its curve, and beyond the end
    /// of the data of its curve along the continuation the surface holds ([`BlendSurface::new_continued`]).
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain of the edge as the surface reads it, as far as the continuation reaches.
    ///
    /// # Errors
    /// As for [`CurveEval::length`].
    ///
    /// # Cost
    /// That of [`CurveEval::length`] over the parts; beyond the data the pieces of the continuation up to t1, on first
    /// use.
    pub fn edge_length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        self.course().length(t0, t1)
    }

    /// The domain of the blended edge over [t0, t1] as the cross sections read it: that of its curve, continued beyond
    /// the end of its data along the continuation the surface holds ([`BlendSurface::new_continued`]), up to where the
    /// continuation ends, with its reason.
    ///
    /// # Cost
    /// Beyond the data the pieces of the continuation up to the ends of the request, on first use.
    pub fn edge_domain(&self, t0: f64, t1: f64) -> CurveDomain {
        self.course().domain(t0, t1)
    }

    /// The derivatives of the blended edge at t up to `order` as the cross sections read it: on its curve, and beyond
    /// the end of its data on the piece of the continuation that holds t.
    ///
    /// # Preconditions
    /// t lies in the domain of the edge as the surface reads it ([`BlendSurface::edge_domain`]).
    ///
    /// # Cost
    /// One evaluation of the curve or the piece; beyond the data the pieces up to t, on first use.
    pub fn edge_derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        self.course().derivatives(t, order)
    }

    /// The range of the blended edge on its curve.
    pub fn range(&self) -> (f64, f64) {
        (self.definition.t0, self.definition.t1)
    }

    /// The rigid motion from the space of the definition into the world.
    pub fn placement(&self) -> &Transform {
        &self.placement
    }

    /// Whether u is periodic: the edge is closed and [t0, t1] one period of it.
    ///
    /// # Cost
    /// O(1).
    pub fn is_closed(&self) -> bool {
        self.definition.closed
    }

    /// The surface of a support, 0 left, 1 right.
    fn support_surface(&self, side: usize) -> &Surface {
        self.support_at(side).surface()
    }

    /// A support, 0 left, 1 right.
    fn support_at(&self, side: usize) -> &BlendSupport {
        if side == 0 {
            &self.definition.left
        } else {
            &self.definition.right
        }
    }

    /// The support `side` at its parameters.
    fn support_point(&self, side: usize, u: f64, v: f64) -> Option<SupportPoint> {
        match self.support_at(side) {
            BlendSupport::Surface(s, _) => SupportPoint::at(s, u, v),
            BlendSupport::Curve(c) => Some(SupportPoint::on_curve(c, u, v).0),
        }
    }

    /// The support `side` at its parameters, with its second derivatives.
    fn support_bent(&self, side: usize, u: f64, v: f64) -> Option<(SupportPoint, SupportBend)> {
        match self.support_at(side) {
            BlendSupport::Surface(s, _) => SupportPoint::bent(s, u, v),
            BlendSupport::Curve(c) => Some(SupportPoint::on_curve(c, u, v)),
        }
    }

    /// The point of the support `side` at its parameters `place`.
    fn support_position(&self, side: usize, place: Vec2) -> Vec3 {
        match self.support_at(side) {
            BlendSupport::Surface(s, _) => s.eval(place.x, place.y),
            BlendSupport::Curve(c) => c.point(place.x),
        }
    }

    /// `place` as the representative next to `near`: on a periodic direction of a surface, of the angle about a curve,
    /// and of the place along a closed curve, which Newton moves as freely (a rim of a hole, whose foot turns fast where
    /// the ball passes its axis).
    fn support_unrolled(&self, side: usize, place: Vec2, near: Vec2) -> Vec2 {
        match self.support_at(side) {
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

    /// (u, v) on the surface of the support `side` of its parameters `place`, which on a curve are not those of the
    /// surface of its face.
    fn on_support_surface(&self, side: usize, place: Vec2) -> Vec2 {
        match self.support_at(side) {
            BlendSupport::Surface(..) => place,
            BlendSupport::Curve(c) => c.on_surface(place.x),
        }
    }

    /// σ of a support: 1 if the centre lies on the side of its normal, −1 otherwise.
    fn sigma(&self, side: usize) -> f64 {
        let sign = match self.support_at(side) {
            BlendSupport::Surface(_, c) => c.sign(),
            // The normal about a curve points at the centre.
            BlendSupport::Curve(_) => 1.0,
        };
        sign * self.definition.offset_scale[side]
    }

    /// Whether the cross section is a chord ([`BlendSection::Chamfer`]) and not a circle.
    pub fn is_chord(&self) -> bool {
        matches!(self.definition.section.as_ref(), BlendSection::Chamfer(..))
    }

    /// The cross section of the fitted point `p` as a line of the surface, in the space `p` is in.
    fn section_line(&self, p: &SectionShape) -> SectionCircle {
        SectionCircle {
            centre: p.centre,
            x: p.x,
            y: p.y,
            chord: self.is_chord(),
        }
    }

    /// The radius at u and its first two derivatives by u: the course at the fraction f = s(u) / L of the arc length
    /// of the edge from t0, r′ = law′(f) · |E′| / L and r″ = law′(f) · (T · E″) / L, the change of the speed of the
    /// edge, all three from [`Curve::arc_length_from`]; every course is piecewise linear in f ([`Law`]), so law″ = 0
    /// within a piece.
    fn radius(&self, u: f64) -> Result<[f64; 3], SolveError> {
        let law = match self.definition.section.as_ref() {
            BlendSection::Circular(law) => law,
            // The offsets are constant ([`BlendDefinition::new`]); the larger one with [`BlendSurface::sigma`] gives
            // both.
            BlendSection::Chamfer(left, right) => {
                let size = larger_exact(
                    left.at(0.0),
                    right.at(0.0),
                    "stored sizes of the cross section, the larger of which is its lever; a tie changes nothing",
                );
                return Ok([size, 0.0, 0.0]);
            }
        };
        if let Law::Constant(r) = law {
            return Ok([*r, 0.0, 0.0]);
        }
        if compare_exact(
            self.data.length,
            0.0,
            "the stored length, exactly zero where the course is constant and the arc length is skipped",
        ) == Ordering::Equal
        {
            return Ok([law.at(0.0), 0.0, 0.0]);
        }
        let [s, speed, speed_rate, _] = self.course().arc_length_from(self.definition.t0, u, 2)?;
        let f = s / self.data.length;
        let slope = law.derivative(f);
        Ok([
            law.at(f),
            slope * speed / self.data.length,
            slope * speed_rate / self.data.length,
        ])
    }

    /// The system of the cross section at u for the unknowns x: values and Jacobian, and with them the centre of the
    /// ball, its partial derivative by u at fixed x, and the contact points. Empty at a pole of a support.
    #[allow(
        clippy::type_complexity,
        reason = "the values, the Jacobian and the partial derivative of one evaluation of the system"
    )]
    fn system(&self, u: f64, x: &[f64; 4], r: [f64; 3]) -> Option<([f64; 4], [[f64; 4]; 4], [f64; 4], Vec3)> {
        let a = self.support_point(0, x[0], x[1])?;
        let b = self.support_point(1, x[2], x[3])?;
        let (sa, sb) = (self.sigma(0) * r[0], self.sigma(1) * r[0]);
        let ca = a.point + a.normal * sa;
        let cb = b.point + b.normal * sb;
        let ed = self.course().derivatives(u, 2);
        let speed = ed.at(1).length();
        let t = ed.at(1) * (1.0 / speed);
        let t_rate = (ed.at(2) - t * t.dot(ed.at(2))) * (1.0 / speed);
        let d = ca - cb;
        let value = [d.x, d.y, d.z, (ca - ed.at(0)).dot(t)];
        let (au, av) = (a.su + a.nu * sa, a.sv + a.nv * sa);
        let (bu, bv) = (b.su + b.nu * sb, b.sv + b.nv * sb);
        let mut jacobian = [[0.0; 4]; 4];
        for (k, row) in jacobian.iter_mut().take(3).enumerate() {
            *row = [au.component(k), av.component(k), -bu.component(k), -bv.component(k)];
        }
        jacobian[3] = [au.dot(t), av.dot(t), 0.0, 0.0];
        let ball_by_u = a.normal * (self.sigma(0) * r[1]);
        let du = ball_by_u - b.normal * (self.sigma(1) * r[1]);
        let partial = [
            du.x,
            du.y,
            du.z,
            ball_by_u.dot(t) - ed.at(1).dot(t) + (ca - ed.at(0)).dot(t_rate),
        ];
        Some((value, jacobian, partial, ca))
    }

    /// The bounds of the unknowns for a Newton from x: where each support by a surface ends near its contact point
    /// ([`Surface::search_bounds`]), unbounded elsewhere; s on a support by a curve within its window about the start
    /// ([`CurveSupport::window`]: the reach of the curve, continued beyond the end of its data where it is), the angle
    /// about it unbounded.
    ///
    /// A cross section is solved from a neighbouring one, so its contact points lie near the start, and an end of a
    /// support beyond the window binds no such Newton. Decision: not the whole domains, which for a support that is
    /// itself a blend surface (a round over an earlier round) cost the fits of all its chunks up to the extent of the
    /// model.
    fn bounds(&self, x: &[f64; 4]) -> ([f64; 4], [f64; 4]) {
        let near = |side: usize| match self.support_at(side) {
            BlendSupport::Surface(s, _) => s.search_bounds(Vec2::new(x[2 * side], x[2 * side + 1])),
            BlendSupport::Curve(c) => {
                let window = c.window(x[2 * side]);
                Box2::new(
                    Vec2::new(window.lo(), f64::NEG_INFINITY),
                    Vec2::new(window.hi(), f64::INFINITY),
                )
            }
        };
        let (a, b) = (near(0), near(1));
        (
            [a.min.x, a.min.y, b.min.x, b.min.y],
            [a.max.x, a.max.y, b.max.x, b.max.y],
        )
    }

    /// The cross section at u solved from the start x0, with its derivatives. Its parameters on a periodic support are
    /// the representatives next to the start ([`SurfaceEval::unrolled`]): the solution lies on the sheet of its start.
    ///
    /// Addition: the sheet of the start. Newton is unbounded in a periodic direction of a support, and where the
    /// contact point turns fast about the pole of a support it can converge to the right ball a period off: the round
    /// of the meridian edge of a lemon torus, marched from 0.0085 to 0.0097 towards the pole, found the torus u at
    /// 7.948 instead of 1.664 (from the predictor 1.084). A fit through the exact cross sections, each marched from
    /// the nearest one known, then held parameters a period apart; its deviation measures only the circles, not the
    /// parameters, and the contact points it carried lay up to 72 mm off. A Newton started from them near the core
    /// found another ball, which has no cross section, and whether the round built tipped with its radius (it failed at
    /// r = 2, 3, 5, 8 and 11 and built between). Whoever creates a periodic parameter picks the representative next to
    /// the one before. Rejected: a step of half a period or more as no convergence, to be halved, which drops a ball
    /// that is right and ends a chunk where there are cross sections; the parameters in the deviation of the fit,
    /// which measures the jump but does not undo it; rejecting a chunk by the error of the contact points it carries
    /// ([`Self::contact_error`]), which comes after the chunk is built.
    fn solve(&self, u: f64, x0: [f64; 4]) -> Result<Solution, SolveError> {
        if let Some(limit) = self.run_out_at(u) {
            return Ok(limit.solution);
        }
        Trace::count(Counter::BlendSections, 1);
        let r = self.radius(u)?;
        let (lower, upper) = self.bounds(&x0);
        let start = std::array::from_fn(|i| {
            clamp_exact(
                x0[i],
                lower[i],
                upper[i],
                "a start value clamped into the bounds of Newton, whose ends are the bounds",
            )
        });
        let x = Newton::solve(
            |x: &[f64; 4]| match self.system(u, x, r) {
                Some((value, jacobian, _, _)) => (value, jacobian),
                None => ([f64::NAN; 4], [[0.0; 4]; 4]),
            },
            start,
            lower,
            upper,
            CORRECTOR_TARGET,
        )?;
        // Beside a run-out, and on a ball that rolls along a curve, the system is badly conditioned, which multiplies
        // what is left of the residual in the solution. Where the rounding of the supports allows no less, the solution
        // above stands.
        let badly_conditioned = matches!(self.definition.start, BlendStart::RunOuts(_))
            || matches!(self.definition.left, BlendSupport::Curve(_))
            || matches!(self.definition.right, BlendSupport::Curve(_));
        let x = if badly_conditioned {
            Newton::solve(
                |x: &[f64; 4]| match self.system(u, x, r) {
                    Some((value, jacobian, _, _)) => (value, jacobian),
                    None => ([f64::NAN; 4], [[0.0; 4]; 4]),
                },
                x,
                lower,
                upper,
                CONDITIONED_CORRECTOR_TARGET,
            )
            .unwrap_or(x)
        } else {
            x
        };
        let on_sheet = |side: usize| {
            let near = Vec2::new(start[2 * side], start[2 * side + 1]);
            self.support_unrolled(side, Vec2::new(x[2 * side], x[2 * side + 1]), near)
        };
        let (a, b) = (on_sheet(0), on_sheet(1));
        let x = [a.x, a.y, b.x, b.y];
        let (_, jacobian, partial, ball) = self.system(u, &x, r).ok_or(SolveError::Singular)?;
        let rate = solve_small(jacobian, partial.map(|p| -p)).ok_or(SolveError::Singular)?;
        let a = self.support_point(0, x[0], x[1]).ok_or(SolveError::Singular)?;
        let b = self.support_point(1, x[2], x[3]).ok_or(SolveError::Singular)?;
        let sa = self.sigma(0) * r[0];
        let ball_rate = (a.su + a.nu * sa) * rate[0] + (a.sv + a.nv * sa) * rate[1] + a.normal * (self.sigma(0) * r[1]);
        Ok(Solution {
            u,
            x,
            rate,
            ball,
            ball_rate,
            radius: r[0],
            radius_rate: r[1],
            radius_accel: r[2],
            contacts: [a.point, b.point],
            contact_rates: [a.su * rate[0] + a.sv * rate[1], b.su * rate[2] + b.sv * rate[3]],
        })
    }

    /// The cross section at u marched from the known one `from`: Newton from the predictor x + dx/du · Δu; where it
    /// does not converge, or finds another ball ([`Self::follows`]), first to the middle and from there on, at most
    /// [`BLEND_MARCH_HALVINGS`] times halved.
    fn march(&self, from: &Solution, u: f64, depth: usize) -> Result<Solution, SolveError> {
        let du = u - from.u;
        let predicted = std::array::from_fn(|i| from.x[i] + from.rate[i] * du);
        // Towards a run-out the two balls that touch both supports come together: the other one has no cross section,
        // since the contact points lie on the wrong sides of its shoulder, and a step that lands on it is too long.
        let runs_out = matches!(self.definition.start, BlendStart::RunOuts(_));
        // A ball on a curve lies at the same distance from it on the far side of the curve too, the other solution of
        // the same contact point, and a long step can land there: on the round of r = 6 over a hole of r = 10.65 the
        // step over a whole span landed 6 above the top of the block, where no cross section stands.
        let on_a_curve = matches!(self.definition.left, BlendSupport::Curve(_))
            || matches!(self.definition.right, BlendSupport::Curve(_));
        let solved = self.solve(u, predicted).and_then(|s| {
            if self.follows(from, &s) && (!(runs_out || on_a_curve) || self.cross_section(&s).is_ok()) {
                Ok(s)
            } else {
                Err(SolveError::NotConverged)
            }
        });
        match solved {
            Ok(s) => Ok(s),
            Err(error) if depth >= BLEND_MARCH_HALVINGS => Err(error),
            Err(_) => {
                let middle = self.march(from, from.u + du / 2.0, depth + 1)?;
                self.march(&middle, u, depth + 1)
            }
        }
    }

    /// Whether `to` is the cross section the march from `from` leads to: Newton moved its ball from the predictor by no
    /// more than the predictor moved it from `from`, within the linear resolution, and its parameters on periodic
    /// supports lie on the sheet of `from` as well as of the predictor.
    ///
    /// Why: the balls along an edge are one branch among all balls that touch both supports, and a predictor over a
    /// long step can lie nearer to another. The round of the edge of a spindle cut by a revolved arc, whose span of
    /// 0.64 in u has its first samples of the fit marched from its start, found a ball 80 to 100 mm off the branch for
    /// r = 12, though every step of 1/64 of the span stays on it. A fit through such a point does not converge at that
    /// place, and the round failed as too big at the end of its edge, with a cross section everywhere along it.
    /// Rejected: a limit on the step in u, which knows no length of the branch; asking only that a cross section
    /// exists, which that other ball passes; the corrector measured against a length, which depends on the model, where
    /// this rule says that Newton has to correct a predictor, not replace it.
    ///
    /// The sheet: the same ball lies a period off in the parameters of a periodic support where the predictor
    /// overshoots, as it does from a place where the parameters move fast. At r = 20 of the same round the rate at the
    /// start of the span led the predictor 2π off; the fit of the cross sections measures the circles, not the
    /// parameters, and so carried contact points up to 203 mm off, from which [`Self::section_at`] found other balls.
    /// Where the sheets of the start and of the predictor differ, the step is too long to tell.
    ///
    /// # Cost
    /// O(1), and the representative of a parameter per periodic support.
    fn follows(&self, from: &Solution, to: &Solution) -> bool {
        let step = from.ball_rate * (to.u - from.u);
        let corrected = (to.ball - from.ball - step).length();
        let on_branch = match compare_with_tolerance(corrected, step.length(), LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        on_branch
            && (0..2).all(|side| self.same_foot(side, from, to))
            && (0..2).all(|side| {
                let at = |x: &[f64; 4]| Vec2::new(x[2 * side], x[2 * side + 1]);
                let (place, before) = (at(&to.x), at(&from.x));
                let unrolled = self.support_unrolled(side, place, before);
                let same = |a: f64, b: f64| {
                    compare_exact(
                        a,
                        b,
                        "a parameter against its representative, the same bits unless moved by a whole period",
                    ) == Ordering::Equal
                };
                same(unrolled.x, place.x) && same(unrolled.y, place.y)
            })
    }

    /// Whether the balls `from` and `to` touch the curve the support `side` rolls on from the same side of its centres
    /// of curvature; always on a support by a surface.
    ///
    /// Why: a ball over a closed curve stands square to it twice, at the nearest and at the farthest point of it, and
    /// both are cross sections. The first has (C − P) · P″ − |P′|² below 0, the second above; between them lies the centre
    /// of curvature, where the foot turns as fast as the ball passes it. On the round of r = 13 whose contact curve runs
    /// 0.86 past the axis of a hole of r = 10.65, the predictor over the turn landed on the far side of the rim, 1.7
    /// from the near one, less than the step: [`Self::follows`] took it, and the fit through both did not converge.
    /// Rejected: asking Newton to correct the parameter by less than the predictor moved it, which the fast turn itself
    /// defeats; a shorter step near the turn, which knows no length of the turn.
    ///
    /// # Cost
    /// The derivatives of the curve at both feet.
    fn same_foot(&self, side: usize, from: &Solution, to: &Solution) -> bool {
        let BlendSupport::Curve(curve) = self.support_at(side) else {
            return true;
        };
        let turn = |s: &Solution| {
            let foot = curve.at(s.x[2 * side], s.x[2 * side + 1]);
            let along = foot.su.length();
            classify(
                (s.ball - foot.point).dot(foot.suu) - along * along,
                LINEAR_RESOLUTION * along,
            )
        };
        !matches!(
            (turn(from), turn(to)),
            (Comparison::Less, Comparison::Greater) | (Comparison::Greater, Comparison::Less)
        )
    }

    /// The first cross section, at the start ([`BlendStart`]): at a known cross section solved there with the full
    /// radius; at the edge by continuation in the radius: at radius 0 both contact points are edge(t0), at the seeds;
    /// the radius grows in [`BLEND_MARCH_HALVINGS`] doubling steps from 2⁻ᴷ·r to r, each solved from the one before.
    fn first(&self) -> Result<Solution, SolveError> {
        let mut grown = Vec::new();
        let first = self.first_of(&mut grown)?;
        Trace::step(Module::Geometry, "procedural.first", || {
            let mut values = self.drawn_solution(&first);
            values.push(points("centre.grown", grown));
            (
                format!("start {:?}, radius {}", self.definition.start, first.radius),
                values,
            )
        });
        Ok(first)
    }

    /// The solution of [`Self::first`]; while a recording runs, `grown` receives the centre at each radius on the way.
    fn first_of(&self, grown: &mut Vec<Vec3>) -> Result<Solution, SolveError> {
        let (at, seeds) = match self.definition.start {
            BlendStart::Section(u, [a, b]) => return self.solve(u, [a.x, a.y, b.x, b.y]),
            BlendStart::Edge(seeds) => (self.definition.t0, seeds),
            BlendStart::RunOuts(r) => r.start,
        };
        let r = self.radius(at)?;
        let mut x = [seeds[0].x, seeds[0].y, seeds[1].x, seeds[1].y];
        let (lower, upper) = self.bounds(&x);
        for k in (0..=BLEND_MARCH_HALVINGS).rev() {
            let scale = 1.0 / (1u64 << k) as f64;
            let rk = r.map(|v| v * scale);
            let start = std::array::from_fn(|i| {
                clamp_exact(
                    x[i],
                    lower[i],
                    upper[i],
                    "a start value clamped into the bounds of Newton, whose ends are the bounds",
                )
            });
            x = Newton::solve(
                |x: &[f64; 4]| match self.system(at, x, rk) {
                    Some((value, jacobian, _, _)) => (value, jacobian),
                    None => ([f64::NAN; 4], [[0.0; 4]; 4]),
                },
                start,
                lower,
                upper,
                CORRECTOR_TARGET,
            )?;
            if Trace::records_steps()
                && let Some((_, _, _, ball)) = self.system(at, &x, rk)
            {
                grown.push(ball);
            }
        }
        self.solve(at, x)
    }

    /// What a step draws of one solution: the centre, the contact points and the cross section through them.
    fn drawn_solution(&self, s: &Solution) -> Vec<Arc<dyn TraceValue>> {
        let mut values = vec![
            points("centre", vec![s.ball]),
            points("contact.point", s.contacts.to_vec()),
        ];
        if let Ok(section) = self.cross_section(s) {
            values.push(if self.is_chord() {
                line("ball", vec![s.contacts[0], s.contacts[1]])
            } else {
                arc_line("ball", section.centre, section.x, section.y, 0.0, TAU)
            });
        }
        values
    }

    /// What the step of the fit draws: the path of the fitted centre, the contact points the fit carries and the
    /// fitted arc between them at stations along the range.
    fn drawn_fit(&self, spline: &Pieces<SectionPoint>) -> Vec<Arc<dyn TraceValue>> {
        let along = || stations(self.definition.t0, self.definition.t1, DRAWN_CHORDS).map(|u| spline.eval(u));
        let carried = |p: &SectionPoint, side: usize| {
            let place = if side == 0 { p.left } else { p.right };
            self.support_position(side, place)
        };
        let mut values = vec![
            line("centre.path", along().map(|p| p.centre).collect()),
            line("contact", along().map(|p| carried(&p, 0)).collect()),
            line("contact", along().map(|p| carried(&p, 1)).collect()),
        ];
        for p in stations(self.definition.t0, self.definition.t1, DRAWN_STATIONS).map(|u| spline.eval(u)) {
            let circle = self.section_line(&p.shape());
            let (v0, v1) = (
                circle.nearest_place(carried(&p, 0)),
                circle.nearest_place(carried(&p, 1)),
            );
            values.push(if circle.chord {
                line("ball", vec![circle.at(v0), circle.at(v1)])
            } else {
                arc_line("ball", p.centre, p.x, p.y, v0, v1)
            });
        }
        values
    }

    /// The second derivatives by u along the solution `s`: of its unknowns x″ and of the centre of the ball B″, from
    /// the second derivative of the system, F_x · x″ = −(F_xx[x′, x′] + 2 F_xu · x′ + F_uu), with the Jacobian F_x of
    /// [`Self::system`]. For the centre from support A, C_A = S_A + σ_A·r·n_A, its second derivative along the path is
    /// K_A · x_A″ + Q_A with K_A the columns S_u + σr·n_u, S_v + σr·n_v of the Jacobian and Q_A = S″[w, w] +
    /// σr·n″[w, w] + 2σr′·n′[w] + σr″·n ([`SupportBend::along`], w = x_A′); the equations C_A = C_B take the
    /// difference. The plane of the cross section, f = (C_A − E)·T, has f″ = (C_A″ − E″)·T + 2(C_A′ − E′)·T′ + (C_A −
    /// E)·T″, with T′ and T″ of the unit tangent from the edge up to its third derivative. B″ = C_A″.
    ///
    /// Addition: what the derivatives of the frame of the cross section need, which tilts with B′ / |B′|
    /// ([`Self::section_rate`]).
    ///
    /// # Errors
    /// [`SolveError::Singular`] at a pole of a support or where the Jacobian is singular.
    ///
    /// # Cost
    /// The derivatives of both supports up to the third order, the edge up to the third, one solve of four unknowns.
    fn accelerations(&self, s: &Solution) -> Result<([f64; 4], Vec3), SolveError> {
        let r = [s.radius, s.radius_rate, s.radius_accel];
        let (_, jacobian, _, _) = self.system(s.u, &s.x, r).ok_or(SolveError::Singular)?;
        let bend = |side: usize| -> Result<(SupportPoint, Vec3), SolveError> {
            let (point, bend) = self
                .support_bent(side, s.x[2 * side], s.x[2 * side + 1])
                .ok_or(SolveError::Singular)?;
            let w = Vec2::new(s.rate[2 * side], s.rate[2 * side + 1]);
            let sigma = self.sigma(side);
            let q = bend.along(&point, w, r.map(|v| v * sigma));
            Ok((point, q))
        };
        let ((a, qa), (_, qb)) = (bend(0)?, bend(1)?);
        let ed = self.course().derivatives(s.u, 3);
        let (e0, e1, e2, e3) = (ed.at(0), ed.at(1), ed.at(2), ed.at(3));
        let speed = e1.length();
        let t = e1 * (1.0 / speed);
        let speed_rate = t.dot(e2);
        let t_rate = (e2 - t * speed_rate) * (1.0 / speed);
        let speed_accel = (e2.dot(e2) + e1.dot(e3) - speed_rate * speed_rate) / speed;
        let t_accel = (e3 - t * speed_accel - t_rate * (2.0 * speed_rate)) * (1.0 / speed);
        let d = qa - qb;
        let plane = qa.dot(t) - e2.dot(t) + (s.ball_rate - e1).dot(t_rate) * 2.0 + (s.ball - e0).dot(t_accel);
        let accel = solve_small(jacobian, [-d.x, -d.y, -d.z, -plane]).ok_or(SolveError::Singular)?;
        let sa = self.sigma(0) * r[0];
        let ball_accel = (a.su + a.nu * sa) * accel[0] + (a.sv + a.nv * sa) * accel[1] + qa;
        Ok((accel, ball_accel))
    }

    /// The derivative by u of the point of the fit of a solution ([`Self::fit_point`]): of the centre M, the radius
    /// vectors X and Y and the parameters of the contact points, in closed form from the solution and its second
    /// order ([`Self::accelerations`]). With a = B′ / |B′|, σ = |B′|: a′ = (B″ − a (a·B″)) / σ; the offset c = −r·r′ /
    /// σ has c′ = −(r′² + r·r″) / σ + r·r′·(a·B″) / σ²; M = B + a·c, ρ = √(r² − c²) with ρ′ = (r·r′ − c·c′) / ρ; the
    /// shoulder direction e = w / |w| with w = (E − M) − a (a·(E − M)) has e′ = (w′ − e (e·w′)) / |w|; X = ρ·e,
    /// Y = ρ·(e × a). The parameters move by the rates of the solution, dx/du.
    ///
    /// # Preconditions
    /// The solution has a cross section ([`Self::cross_section`]).
    ///
    /// # Errors
    /// As for [`Self::accelerations`].
    ///
    /// # Cost
    /// That of [`Self::accelerations`] and a first derivative of the edge.
    fn section_rate(&self, s: &Solution) -> Result<SectionPoint, SolveError> {
        if let Some(limit) = self.run_out_at(s.u) {
            return Ok(limit.rate);
        }
        if self.is_chord() {
            return self.chord_rate(s);
        }
        let (_, ball_accel) = self.accelerations(s)?;
        Ok(self.circle_rate(s, ball_accel))
    }

    /// The point of the fit at a node and its derivative by u ([`Self::fit_point`], [`Self::section_rate`]) of the
    /// solution `s`; beside a run-out, where the cross section is not conditioned ([`Self::is_conditioned`]), with the
    /// motion of the ball modelled over the stretch from the anchor of the run-out ([`RunOutSection::anchor`]) to the
    /// end: B′(u) = B′ₐ + B″ₐ·(u − uₐ) + Δ·((u − uₐ) / h)², h = t − uₐ, the quadratic with the velocity and the
    /// acceleration of the ball at the anchor and the velocity of the limit at the end t, whose Δ = B′ₜ − B′ₐ − B″ₐ·h.
    /// The centre, the contact points and their rates stay those of the solution.
    ///
    /// Why: there the system resolves the points but not their motion. The motion of the ball sets the plane of the
    /// circle and its derivative the turn of that plane, solved with the Jacobian off by the error of the point, so
    /// they carry it times 1 / opening and 1 / opening². On the rim rounded up to the tangent point of its wall with
    /// a boss the nodes at the breaks of the edge within 10⁻⁴ of the run-out turned the circle at random by up to
    /// 7 · 10⁻³ of its radius between them, and the intersections with the surface there needed three times the
    /// cells. B′ is analytic across the end, and over the stretch the quadratic follows it to its third derivative.
    ///
    /// Decision: the motion of the ball modelled, not the breaks of the edge left out of the nodes there, which
    /// smoothed the circles as well but stalled the fit of the contact points beside the C2 joins of a trace (see
    /// [`Self::run_out_section`]). Rejected: the closed form of the second order of the singular system, which would
    /// need the third order of the supports for the turn of the plane.
    ///
    /// # Errors
    /// Those of [`Self::fit_point`] and [`Self::section_rate`].
    ///
    /// # Cost
    /// That of [`Self::section_rate`]; beside a run-out the opening of the solution in addition.
    fn node(&self, s: &Solution) -> Result<[SectionPoint; 2], SolveError> {
        let anchored = [self.definition.t0, self.definition.t1]
            .into_iter()
            .zip(&self.data.run_outs)
            .find_map(|(end, limit)| {
                let limit = limit.as_ref()?;
                let (anchor, accel) = limit.anchor;
                // Strictly between the anchor and the end, by the fraction of the stretch: the end is the limit
                // itself, the anchor a node of its own.
                let h = end - anchor.u;
                let f = (s.u - anchor.u) / h;
                let inside = compare_exact(f, 0.0, "a place on the stretch of a run-out, of one parameter")
                    == Ordering::Greater
                    && compare_exact(f, 1.0, "a place on the stretch of a run-out, of one parameter") == Ordering::Less;
                (inside && !self.is_chord() && !self.is_conditioned(s)).then(|| {
                    let delta = limit.solution.ball_rate - anchor.ball_rate - accel * h;
                    let d = s.u - anchor.u;
                    (
                        anchor.ball_rate + accel * d + delta * (f * f),
                        accel + delta * (2.0 * f / h),
                    )
                })
            });
        match anchored {
            Some((ball_rate, ball_accel)) => {
                let modelled = Solution { ball_rate, ..*s };
                Ok([self.fit_point(&modelled)?, self.circle_rate(&modelled, ball_accel)])
            }
            None => Ok([self.fit_point(s)?, self.section_rate(s)?]),
        }
    }

    /// The derivative by u of the point of the fit of the solution `s` on a circle ([`Self::section_rate`]), with
    /// `ball_accel` the second derivative of its ball.
    ///
    /// # Preconditions
    /// As for [`Self::section_rate`].
    fn circle_rate(&self, s: &Solution, ball_accel: Vec3) -> SectionPoint {
        let (r, r1, r2) = (s.radius, s.radius_rate, s.radius_accel);
        let speed = s.ball_rate.length();
        let a = s.ball_rate * (1.0 / speed);
        let speed_rate = a.dot(ball_accel);
        let a_rate = (ball_accel - a * speed_rate) * (1.0 / speed);
        let c = -r * r1 / speed;
        let c_rate = -(r1 * r1 + r * r2) / speed + r * r1 * speed_rate / (speed * speed);
        let centre = s.ball + a * c;
        let centre_rate = s.ball_rate + a_rate * c + a * c_rate;
        let rho = sqrt(r * r - c * c);
        let rho_rate = (r * r1 - c * c_rate) / rho;
        let ed = self.course().derivatives(s.u, 1);
        let (to_edge, to_edge_rate) = (ed.at(0) - centre, ed.at(1) - centre_rate);
        let along = a.dot(to_edge);
        let w = to_edge - a * along;
        let w_rate = to_edge_rate - a_rate * along - a * (a_rate.dot(to_edge) + a.dot(to_edge_rate));
        let length = w.length();
        let e = w * (1.0 / length);
        let e_rate = (w_rate - e * e.dot(w_rate)) * (1.0 / length);
        let across = e.cross(a);
        let across_rate = e_rate.cross(a) + e.cross(a_rate);
        SectionPoint {
            centre: centre_rate,
            x: e * rho_rate + e_rate * rho,
            y: across * rho_rate + across_rate * rho,
            left: Vec2::new(s.rate[0], s.rate[1]),
            right: Vec2::new(s.rate[2], s.rate[3]),
        }
    }

    /// The derivative by u of the point of the fit of a chord, in closed form from the first order of the solution:
    /// with d = R − L and x = d / |d|, M′ = (L′ + R′) / 2, X′ = d′ / 2, x′ = (d′ − x (x·d′)) / |d|; for the normal
    /// y = w / |w| with w = (M − B) − x (x·(M − B)), w′ = (M − B)′ − x′ (x·(M − B)) − x (x′·(M − B) + x·(M − B)′) and
    /// y′ = (w′ − y (y·w′)) / |w|. The parameters move by the rates of the solution.
    ///
    /// # Preconditions
    /// The solution has a cross section ([`Self::cross_section`]).
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the contact points or the centre and the chord coincide, which the precondition
    /// leaves only to rounding.
    ///
    /// # Cost
    /// O(1): the first order of the solution is at hand, without the second order a circle needs.
    fn chord_rate(&self, s: &Solution) -> Result<SectionPoint, SolveError> {
        let d = s.contacts[1] - s.contacts[0];
        let d_rate = s.contact_rates[1] - s.contact_rates[0];
        let width = d.length();
        let x = d.normalized().ok_or(SolveError::Singular)?;
        let x_rate = (d_rate - x * x.dot(d_rate)) * (1.0 / width);
        let middle_rate = (s.contact_rates[0] + s.contact_rates[1]) * 0.5;
        let to = (s.contacts[0] + s.contacts[1]) * 0.5 - s.ball;
        let to_rate = middle_rate - s.ball_rate;
        let along = x.dot(to);
        let w = to - x * along;
        let w_rate = to_rate - x_rate * along - x * (x_rate.dot(to) + x.dot(to_rate));
        let y = w.normalized().ok_or(SolveError::Singular)?;
        Ok(SectionPoint {
            centre: middle_rate,
            x: d_rate * 0.5,
            y: (w_rate - y * y.dot(w_rate)) * (1.0 / w.length()),
            left: Vec2::new(s.rate[0], s.rate[1]),
            right: Vec2::new(s.rate[2], s.rate[3]),
        })
    }

    /// The cross section of a solution on a chord, whose contact points lie on the sides of the shoulder
    /// ([`Self::cross_section`]): the line through them, see the module.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the contact points lie closer than [`MIN_CHORD_WIDTH`], or the centre lies on
    /// the line through them: the supports have become tangent, and the chord has no side away from the centre.
    ///
    /// # Cost
    /// O(1).
    fn chord_section(&self, s: &Solution) -> Result<CrossSection, SolveError> {
        let d = s.contacts[1] - s.contacts[0];
        match classify(d.length(), MIN_CHORD_WIDTH) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(SolveError::NotConverged),
        }
        let centre = (s.contacts[0] + s.contacts[1]) * 0.5;
        let along = d.normalized().ok_or(SolveError::NotConverged)?;
        let to = centre - s.ball;
        let w = to - along * along.dot(to);
        match classify(w.length(), LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(SolveError::NotConverged),
        }
        let y = w.normalized().ok_or(SolveError::NotConverged)?;
        let contact = |side: usize, v: f64| ContactPoint {
            position: s.contacts[side],
            uv: Vec2::new(s.x[2 * side], s.x[2 * side + 1]),
            v,
        };
        Ok(CrossSection {
            ball: s.ball,
            centre,
            x: d * 0.5,
            y,
            contacts: [contact(0, -1.0), contact(1, 1.0)],
            contact_rates: s.contact_rates,
        })
    }

    /// Whether `u` lies beyond [t0, t1], on a continuation of the surface.
    fn beyond_the_range(&self, u: f64) -> bool {
        Range::new(self.definition.t0, self.definition.t1).holds(u) != Placement::Within
    }

    /// The cross section of a solution: the characteristic circle of the balls. With a the direction of the motion of
    /// the ball, the circle lies in the plane perpendicular to a at the offset c = −r·r′ / |M′| from the ball, with
    /// radius ρ = √(r² − c²); for a constant radius c = 0. The shoulder direction e is the part of edge(u) − centre
    /// perpendicular to a.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where there is no circle: the ball does not move forward along the edge (the edge
    /// is more tightly curved than the radius), the radius changes faster than the ball moves, or the edge passes
    /// through the axis of the circle; or the contact points lie on the wrong sides of the shoulder.
    fn cross_section(&self, s: &Solution) -> Result<CrossSection, SolveError> {
        let speed = s.ball_rate.length();
        // Only a speed of exactly zero leaves the ball no direction of motion.
        if compare_exact(speed, 0.0, "a length, not negative, whose zero alone has no direction") == Ordering::Equal {
            return Err(SolveError::NotConverged);
        }
        let a = s.ball_rate * (1.0 / speed);
        let Some(tangent) = self.course().derivative(s.u).normalized() else {
            return Err(SolveError::NotConverged);
        };
        // The ball moves forward along the edge by more than the linear resolution over the radius, the extent of
        // the cross section the direction of its motion tilts; within it the cross section is not decided.
        match a.side_within(tangent, s.radius, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(SolveError::NotConverged),
        }
        let c = -s.radius * s.radius_rate / speed;
        // An offset of the circle within the linear resolution of the radius leaves a circle of no radius.
        match compare_with_tolerance(c.abs(), s.radius, LINEAR_RESOLUTION) {
            Comparison::Less => {}
            Comparison::Within | Comparison::Greater => return Err(SolveError::NotConverged),
        }
        let rho = sqrt(s.radius * s.radius - c * c);
        let centre = s.ball + a * c;
        let to_edge = self.course().eval(s.u) - centre;
        let e = (to_edge - a * a.dot(to_edge))
            .normalized()
            .ok_or(SolveError::NotConverged)?;
        let across = e.cross(a);
        let (x, y) = (e * rho, across * rho);
        let place = |p: Vec3| {
            let d = p - centre;
            atan2(d.dot(across), d.dot(e))
        };
        let (vl, vr) = (place(s.contacts[0]), place(s.contacts[1]));
        // Each contact point on its side of the shoulder by more than the linear resolution along the circle (the
        // place times the radius); within it the point lies at the shoulder, and the sides are not decided, unless the
        // surface runs out, where both contact points come up to the shoulder.
        let left = classify(vl * rho, LINEAR_RESOLUTION);
        let right = classify(vr * rho, LINEAR_RESOLUTION);
        // Only over the range of the surface, where its ends are known: a continuation beyond the far end of a surface
        // that runs out at its other end, where the supports become tangent once more, has no section there, like any
        // other surface. No limit section holds the fit at such a place, and the plane of the circle turns freely there
        // as the band closes (see [`Self::section_deviation`]): the round of r = 1 of a plate whose rims and slots were
        // rounded, on a face along the mitre of two rims, searched fit patches 16 mm wide over a nanometre of u up to
        // the limit of its pieces, 5 s per try, and failed.
        let runs_out = matches!(self.definition.start, BlendStart::RunOuts(_)) && !self.beyond_the_range(s.u);
        match (left, right) {
            (Comparison::Less, Comparison::Greater) => {}
            (Comparison::Less | Comparison::Within, Comparison::Greater | Comparison::Within) if runs_out => {}
            (Comparison::Within | Comparison::Greater, _) | (_, Comparison::Less | Comparison::Within) => {
                return Err(SolveError::NotConverged);
            }
        }
        if self.is_chord() {
            return self.chord_section(s);
        }
        // At the run-out itself both contact points lie at the shoulder by definition, with what rounding leaves of it.
        let (vl, vr) = if self.run_out_at(s.u).is_some() {
            (0.0, 0.0)
        } else {
            (vl, vr)
        };
        Ok(CrossSection {
            ball: s.ball,
            centre,
            x,
            y,
            contacts: [
                ContactPoint {
                    position: s.contacts[0],
                    uv: Vec2::new(s.x[0], s.x[1]),
                    v: vl,
                },
                ContactPoint {
                    position: s.contacts[1],
                    uv: Vec2::new(s.x[2], s.x[3]),
                    v: vr,
                },
            ],
            contact_rates: s.contact_rates,
        })
    }

    /// The point of the fit of a solution.
    fn fit_point(&self, s: &Solution) -> Result<SectionPoint, SolveError> {
        let c = self.cross_section(s)?;
        Ok(SectionPoint {
            centre: c.centre,
            x: c.x,
            y: c.y,
            left: c.contacts[0].uv,
            right: c.contacts[1].uv,
        })
    }

    /// The deviation of a fitted point from an exact one, a bound over all v: |ΔM| + √(|ΔX|² + |ΔY|²), because
    /// |cos v · a + sin v · b| ≤ √(|a|² + |b|²).
    fn deviation(f: SectionPoint, e: SectionPoint) -> f64 {
        let (dx, dy) = (f.x - e.x, f.y - e.y);
        (f.centre - e.centre).length() + sqrt(dx.dot(dx) + dy.dot(dy))
    }

    /// The deviation of the fitted point `f` from the exact solution `s`: [`Self::deviation`], and on a surface that
    /// runs out how far the fitted circle lies from the ball of `s`, at both contact points and between them.
    ///
    /// Decision: beside a run-out the band decides, not the whole circle. The motion of the ball is the solution of a
    /// system conditioned like the inverse of the opening, so the plane of the circle turns freely about the common
    /// normal of the supports as the band closes: within 10⁻⁵ of the end of a round of r = 2 the deviation of the
    /// circle grew to 10⁻² mm, with the contact points it carries right within 10⁻⁹, and the fit halved its last span
    /// to its limit. On the narrow band that turn moves nothing, since the band lies at the shoulder, where the axis of
    /// the turn pierces the circle. The contact points are measured as anywhere ([`Self::contact_deviation`]).
    /// Rejected: the closed form of the plane beside the end, which the differences at the end already give only at the
    /// end itself.
    ///
    /// # Errors
    /// Those of the point of the fit of `s` ([`Self::fit_point`]).
    ///
    /// # Cost
    /// An exact cross section at hand; on a surface that runs out three points of the circle.
    fn section_deviation(&self, f: SectionPoint, s: &Solution) -> Result<f64, SolveError> {
        // Over the band of a chord, v in [−1, 1], |ΔM + v · ΔX| ≤ |ΔM| + |ΔX|; its Y is no part of the surface.
        if self.is_chord() {
            let e = self.fit_point(s)?;
            return Ok((f.centre - e.centre).length() + (f.x - e.x).length());
        }
        if !matches!(self.definition.start, BlendStart::RunOuts(_)) {
            return Ok(BlendSurface::deviation(f, self.fit_point(s)?));
        }
        let c = self.cross_section(s)?;
        let (vl, vr) = (c.contacts[0].v, c.contacts[1].v);
        let off = |v: f64| {
            let (sin_v, cos_v) = sin_cos(v);
            ((f.centre + f.x * cos_v + f.y * sin_v).dist(s.ball) - s.radius).abs()
        };
        Ok(largest_exact(
            [off(vl), off((vl + vr) / 2.0)],
            off(vr),
            "distances of a band from a ball, the largest of which bounds it; a tie changes nothing",
        ))
    }

    /// Why the range of u ends at a solution, or nothing if its cross section counts: [`DomainLimit::ModelExtent`]
    /// where the centre of the ball lies outside the model space, [`DomainLimit::NoSection`] where the solution has
    /// no cross section.
    ///
    /// Addition: the end at the model space. Beyond the end of its edge the ball can run off to infinity (the round
    /// of the arc foot of a D-shaped boss: its parameters grow from 5 · 10³ to 7 · 10⁶ mm within 0.017 of u, like
    /// 1 / (u* − u)²), and the chunks used to march and fit it until Newton or the fit gave up, with the end called
    /// [`DomainLimit::NoSection`] although there were cross sections. Every body lies in the model space, so nothing
    /// beyond it is asked of a blend: the range ends there, as a branch of an intersection curve does. Measured in the
    /// space of the definition, because the fits are shared with the moved copies (see the module).
    fn section_end(&self, s: &Solution) -> Option<DomainLimit> {
        if compare_exact(
            s.ball.max_norm(),
            MODEL_EXTENT,
            "a coordinate against the edge of the model space, a bound and no measurement",
        ) == Ordering::Greater
        {
            Some(DomainLimit::ModelExtent)
        } else if self.cross_section(s).is_err() {
            Some(DomainLimit::NoSection)
        } else {
            None
        }
    }

    /// The solutions at `breaks` marched from `start` towards the other end, each from the one before over one span,
    /// up to the first break without a cross section that counts ([`Self::section_end`]), which is returned with them
    /// with the reason; `start` comes first.
    ///
    /// A march over one span keeps Newton on the sheet of the periodic parameters of the supports that the solution
    /// before lies on. A march over a whole chunk may find the same ball with a parameter a period off, or another
    /// ball without a cross section; a fit through such solutions has no meaning in the parameters, which its
    /// deviation does not measure.
    ///
    /// # Preconditions
    /// `breaks` ascend (at least two), and `start` is the solution at the first or the last of them.
    ///
    /// # Cost
    /// A march and a cross section per break.
    fn march_breaks(&self, breaks: &[f64], start: Solution) -> (Vec<Solution>, Option<(f64, DomainLimit)>) {
        let (first, last) = (breaks[0], breaks[breaks.len() - 1]);
        assert!(
            compare_exact(
                start.u,
                first,
                "the parameter of the start as given, one of the breaks itself"
            ) == Ordering::Equal
                || compare_exact(
                    start.u,
                    last,
                    "the parameter of the start as given, one of the breaks itself"
                ) == Ordering::Equal,
            "the start of a march through breaks lies at one of their ends"
        );
        let mut order = breaks.to_vec();
        if compare_exact(
            start.u,
            last,
            "the parameter of the start as given, one of the breaks itself",
        ) == Ordering::Equal
        {
            order.reverse();
        }
        let mut marched = Vec::with_capacity(order.len());
        marched.push(start);
        for &b in &order[1..] {
            let before = marched[marched.len() - 1];
            match self.march(&before, b, 0).map(|s| (self.section_end(&s), s)) {
                Ok((None, s)) => marched.push(s),
                Ok((Some(why), _)) => return (marched, Some((b, why))),
                Err(_) => return (marched, Some((b, DomainLimit::NoSection))),
            }
        }
        (marched, None)
    }

    /// The solutions at `breaks` marched from `start`, which lies between two of them, towards both ends
    /// ([`Self::march_breaks`]); `start` comes first, and a march that stops ends the list.
    ///
    /// # Cost
    /// A march and a cross section per break.
    fn march_both_ways(&self, breaks: &[f64], start: Solution) -> (Vec<Solution>, Option<(f64, DomainLimit)>) {
        let beyond = |b: &f64, sign: Ordering| {
            compare_exact(*b, start.u, "a break of the edge against the place of the start") == sign
        };
        let mut below: Vec<f64> = breaks.iter().copied().filter(|b| beyond(b, Ordering::Less)).collect();
        below.push(start.u);
        let mut above = vec![start.u];
        above.extend(breaks.iter().copied().filter(|b| beyond(b, Ordering::Greater)));
        let (mut marched, stop) = self.march_breaks(&below, start);
        if stop.is_some() {
            return (marched, stop);
        }
        let (upper, stop) = self.march_breaks(&above, start);
        marched.extend(upper.into_iter().skip(1));
        (marched, stop)
    }

    /// A fit over [lo, hi] through exact cross sections, joined at the end of `marched[0]` to `join` if given: the
    /// quintic spline C3 through the fitted points of the exact cross sections at its nodes and their derivatives by u
    /// ([`Pieces::interpolating`], [`Self::section_rate`]), with the nodes first at the spans of the edge. Each span is
    /// checked at its middle against the exact cross section there: by the deviation of the circle
    /// ([`Self::deviation`]) and by that of the contact points the fit carries ([`Self::contact_deviation`]), both at
    /// most [`pm_numerics::FIT_ACCURACY`]; a span above it is split at its middle, which becomes a node, and the spline
    /// is solved again. The places are dyadic fractions of the spans of the edge ([`Place`]), so that an exact cross
    /// section of one round serves every later one. Every exact cross section is marched from the nearest one known, in
    /// the deterministic order of the fit; the solutions `marched` through the breaks ([`Self::march_breaks`]) are
    /// known from the start, so that no march goes further than to the nearest break.
    ///
    /// The error of the quintic interpolation of a span between two nodes is f⁽⁶⁾ / 720 · ((u − a)(u − b))³ inside,
    /// largest at the middle, so one check per span bounds it; the underestimation of a maximum measured at a place is
    /// carried by the margin of [`pm_numerics::FIT_ACCURACY`] to the linear resolution. Where the fit joins a chunk
    /// before it, the joined end takes the value and the first two derivatives of the chunk before, so that both join
    /// C2; a free end has a vanishing fourth derivative ([`SplineEnds`]). A closed fit is periodic over one period, its
    /// parameters on periodic supports wound by the march once around.
    ///
    /// With the fit, the largest distance of the contact points it carries from the exact ones
    /// ([`Self::contact_error`]), measured at the places of all its exact cross sections, which are at hand only here.
    ///
    /// Decision: interpolation with exact derivatives instead of least squares. The least squares takes
    /// [`FIT_SAMPLES_PER_SPAN`] exact cross sections per span and measures at as many more, each a Newton solve of four
    /// unknowns; the interpolation takes one per node and one per check, and its quintic spans are about twice as long
    /// for the same accuracy. The derivatives by u come in closed form from the implicit function theorem, the second
    /// order of the system for the motion of the frame ([`Self::accelerations`]), not from differences, whose step
    /// decides the accuracy. Rejected: Hermite pieces from the value and the first two derivatives at every node, which
    /// needs the second derivatives of X and Y and so the third of the centre of the ball; the cubic spline through the
    /// points alone, which needs about 1.7 times the exact cross sections.
    ///
    /// Deviation: the radius of a linear course has a kink at each inner sample, where r′ jumps and with it the offset
    /// c = −r·r′ / |M′| of the circle: the cross section itself jumps there, which no fit holds, and a range with such
    /// a sample does not converge and ends before it (the same as for the least squares before). Within a piece of the
    /// course r″ follows from the speed of the edge alone ([`Self::radius`]), and the samples at the ends of [t0, t1]
    /// are ends of the chunks.
    ///
    /// # Preconditions
    /// `marched` are solutions within [lo, hi], the first at lo or hi, each marched from the one before over at most a
    /// span (a march through breaks); for a closed fit through all breaks of [lo, hi], from lo.
    ///
    /// Addition: the end where the refinement stalls. A span whose deviation (the largest of the circle and the contact
    /// points) has not fallen over [`crate::FIT_STALLED_HALVINGS`] halvings in a row while it still misses the accuracy
    /// fails the fit at once ([`crate::fit::Progress`]): beside a fold of the path of the centre the exact cross
    /// sections scatter by about [`pm_numerics::FIT_ACCURACY`] (the system is badly conditioned there), and the halving
    /// went on down to spans of 10⁻⁹ with deviations of 1 to 4 · 10⁻⁶ until [`crate::FIT_MAX_SPANS`] ended it, about
    /// 7,500 exact cross sections per fit. The fits that fail so are those beyond the end of an edge that
    /// [`Self::shortened`] moves back: on the rim of a blind hole beside the round of a block 8 of them, 94 % of phase
    /// B of the round; such a fit now ends after 92 to 725. The fits that converge are the same: none of them stalls
    /// that long (see the constant).
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`crate::FIT_MAX_SPANS`] spans would be needed, the halving brings
    /// two nodes within the parameter resolution or stalls at a span (see above); the error of an exact cross section
    /// or of its derivatives where they fail; [`SolveError::Singular`] where the system of the spline has no solution.
    ///
    /// # Cost
    /// Per node an exact cross section with its second order (a third derivative of both supports), per span and round
    /// one more at its middle; per round the tridiagonal system of the spline over 13 coordinates, O(n). Then per exact
    /// cross section an evaluation of the spline and of both supports. A fit that does not converge ends within a few
    /// rounds after its deviation stops falling.
    fn fit_over(
        &self,
        lo: f64,
        hi: f64,
        marched: &[Solution],
        join: Option<(Join<SectionPoint>, bool)>,
        closed: bool,
    ) -> Result<Fitted, SolveError> {
        Trace::count(Counter::Fits, 1);
        let known: RefCell<BTreeMap<i64, Solution>> = RefCell::new(BTreeMap::new());
        for s in marched {
            known.borrow_mut().insert(total_order_key(s.u), *s);
        }
        let exact = |u: f64| -> Result<Solution, SolveError> {
            let cached = known.borrow().get(&total_order_key(u)).copied();
            match cached {
                Some(s) => Ok(s),
                None => {
                    let nearest = nearest_solution(&known.borrow(), u);
                    let s = self.march(&nearest, u, 0)?;
                    known.borrow_mut().insert(total_order_key(u), s);
                    Ok(s)
                }
            }
        };
        let mut nodes: BTreeMap<i64, [SectionPoint; 2]> = BTreeMap::new();
        let breaks = self.course().spans(lo, hi);
        let (start_join, end_join) = match join {
            Some((j, true)) => (Some(j), None),
            Some((j, false)) => (None, Some(j)),
            None => (None, None),
        };
        let winding = if closed {
            // The march once around gives the winding of the parameters on periodic supports.
            let first = self.fit_point(&exact(lo)?)?;
            let end = self.fit_point(&marched[marched.len() - 1])?;
            SectionPoint {
                left: end.left - first.left,
                right: end.right - first.right,
                ..SectionPoint::ZERO
            }
        } else {
            SectionPoint::ZERO
        };
        let ends = if closed {
            SplineEnds::Periodic(winding)
        } else {
            SplineEnds::Open([start_join.map(|j| j[2]), end_join.map(|j| j[2])])
        };
        let mut places: Vec<Place> = (0..breaks.len()).map(Place::start).collect();
        let mut progress = Progress::new(breaks.len() - 1);
        loop {
            let n = places.len() - 1;
            if n > crate::FIT_MAX_SPANS {
                return Err(SolveError::NotConverged);
            }
            let ts: Vec<f64> = places.iter().map(|p| p.t(&breaks)).collect();
            if ts.windows(2).any(|w| same_parameter(w[0], w[1])) {
                return Err(SolveError::NotConverged);
            }
            let count = if closed { n } else { n + 1 };
            let (mut values, mut rates) = (Vec::with_capacity(count), Vec::with_capacity(count));
            for (i, &u) in ts.iter().enumerate().take(count) {
                let joined = match (i, start_join, end_join) {
                    (0, Some(j), _) => Some(j),
                    (i, _, Some(j)) if i == n => Some(j),
                    _ => None,
                };
                let [value, rate] = match joined {
                    Some([value, rate, _]) => [value, rate],
                    None => match nodes.get(&total_order_key(u)) {
                        Some(&node) => node,
                        None => {
                            let s = exact(u)?;
                            let node = self.node(&s)?;
                            nodes.insert(total_order_key(u), node);
                            node
                        }
                    },
                };
                values.push(value);
                rates.push(rate);
            }
            let (spline, _) = Pieces::interpolating(&ts, &values, &rates, ends)?;
            let (mut error, mut bad) = (0.0_f64, Vec::with_capacity(n));
            for w in places.windows(2) {
                let u = w[0].middle(w[1]).t(&breaks);
                let s = exact(u)?;
                let fitted = spline.eval(u);
                let deviation = self.section_deviation(fitted, &s)?;
                let [left, right] = self.contact_deviation(&fitted, &s);
                error = larger_exact(
                    error,
                    deviation,
                    "deviations of one fit, the largest of which is its error; a tie changes nothing",
                );
                // A deviation at the accuracy meets it: the accuracy is the decision, and the refinement has no third
                // answer.
                let meets = |e: f64| {
                    compare_exact(
                        e,
                        pm_numerics::FIT_ACCURACY,
                        "a deviation against the accuracy of the fit, which is the decision: a deviation at it meets it",
                    ) != Ordering::Greater
                };
                let failed = !(meets(deviation) && meets(left) && meets(right));
                let worst = largest_exact(
                    [left, right],
                    deviation,
                    "deviations of one span, the largest of which is its error; a tie changes nothing",
                );
                if progress.stalled(bad.len(), worst) && failed {
                    return Err(SolveError::NotConverged);
                }
                bad.push(failed);
            }
            if bad.iter().all(|&b| !b) {
                let contact_error = self.contact_error(&spline, &known.borrow());
                return Ok(Fitted {
                    spline,
                    winding,
                    error,
                    contact_error,
                });
            }
            places = halved(&places, |i| bad[i]);
            progress.halved(&bad);
        }
    }

    /// The contact point with the support `side` (0 left, 1 right) that the fitted point `p` carries, in the space of
    /// the definition: on the support at the parameters of its coordinates `left` or `right`, and on the blend at the
    /// place of that point on the fitted circle ([`SectionCircle::nearest_place`]); with the point of the circle there.
    ///
    /// # Cost
    /// An evaluation of the support and an arc tangent.
    fn carried_contact(&self, p: &SectionPoint, side: usize) -> (ContactPoint, Vec3) {
        let uv = if side == 0 { p.left } else { p.right };
        let position = self.support_position(side, uv);
        let circle = self.section_line(&p.shape());
        let v = circle.nearest_place(position);
        (ContactPoint { position, uv, v }, circle.at(v))
    }

    /// Per side the largest distance of the contact point that the fitted point `p` carries ([`Self::carried_contact`])
    /// from the exact one of the solution `s`, on the support and on the blend.
    ///
    /// # Cost
    /// Per side an evaluation of the support and an arc tangent.
    fn contact_deviation(&self, p: &SectionPoint, s: &Solution) -> [f64; 2] {
        std::array::from_fn(|side| {
            let (carried, on_circle) = self.carried_contact(p, side);
            let exact = s.contacts[side];
            larger_exact(
                carried.position.dist(exact),
                on_circle.dist(exact),
                "distances, the largest of which bounds all; a tie changes nothing",
            )
        })
    }

    /// Per side the largest distance of the contact point that `spline` carries ([`Self::contact_deviation`]) from the
    /// exact one, over the exact cross sections `known`.
    ///
    /// # Cost
    /// Per solution an evaluation of the spline, and per side one of the support.
    fn contact_error(&self, spline: &Pieces<SectionPoint>, known: &BTreeMap<i64, Solution>) -> [f64; 2] {
        let mut worst = [0.0f64; 2];
        for s in known.values() {
            let deviation = self.contact_deviation(&spline.eval(s.u), s);
            for (w, d) in worst.iter_mut().zip(deviation) {
                *w = larger_exact(
                    *w,
                    d,
                    "distances, the largest of which bounds all; a tie changes nothing",
                );
            }
        }
        worst
    }

    /// The chunk over [t0, t1], or the parameter where it has no cross section.
    fn core(&self) -> Result<SectionFit, f64> {
        let at = match self.definition.start {
            BlendStart::Edge(_) => self.definition.t0,
            BlendStart::Section(u, _) => u,
            BlendStart::RunOuts(r) => r.start.0,
        };
        let first = self.first().map_err(|_| at)?;
        self.cross_section(&first).map_err(|_| at)?;
        let breaks = self.course().spans(self.definition.t0, self.definition.t1);
        let (marched, stop) = match self.definition.start {
            BlendStart::RunOuts(_) => self.march_both_ways(&breaks, first),
            BlendStart::Edge(_) | BlendStart::Section(..) => self.march_breaks(&breaks, first),
        };
        Trace::step(Module::Geometry, "procedural.march", || {
            let stride = (marched.len() / DRAWN_STATIONS).max(1);
            let mut values = vec![line("centre.path", marched.iter().map(|s| s.ball).collect())];
            for s in marched.iter().step_by(stride) {
                values.extend(self.drawn_solution(s));
            }
            (
                format!(
                    "{} cross sections through the spans of the edge, stopped {stop:?}",
                    marched.len()
                ),
                values,
            )
        });
        if let Some((bad, _)) = stop {
            let good = marched[marched.len() - 1];
            return Err(self.last_section(good.u, bad, good).0.map_or(good.u, |(t, _)| t));
        }
        let closed = self.is_closed();
        match self.fit_over(self.definition.t0, self.definition.t1, &marched, None, closed) {
            Ok(fitted) => {
                Trace::step(Module::Geometry, "procedural.fit", || {
                    (
                        format!(
                            "{} spans, deviation {:.3e}, of the contact points {:.3e}",
                            fitted.spline.spans(self.definition.t0, self.definition.t1).len() - 1,
                            fitted.error,
                            largest_exact(
                                fitted.contact_error,
                                0.0,
                                "two errors, the larger of which a report names"
                            ),
                        ),
                        self.drawn_fit(&fitted.spline),
                    )
                });
                Ok(SectionFit::new(self.definition.t0, self.definition.t1, fitted, None))
            }
            Err(_) => {
                let to = match compare_exact(at, self.definition.t0, "the start as given, at t0 or t1 itself") {
                    Ordering::Equal => self.definition.t1,
                    Ordering::Less | Ordering::Greater => self.definition.t0,
                };
                Err(self.last_section(at, to, first).0.map_or(at, |(t, _)| t))
            }
        }
    }

    /// The last parameter from `from` (whose solution is `start`) towards `to` at which there is a cross section that
    /// counts ([`Self::section_end`]), by bisection over [`BLEND_MARCH_HALVINGS`] levels, with its solution, empty if
    /// there is none beyond `from`; and why the range ends after it, the reason at the nearest place found without.
    fn last_section(&self, from: f64, to: f64, start: Solution) -> (Option<(f64, Solution)>, DomainLimit) {
        let end = |u: f64, from: &Solution| match self.march(from, u, 0) {
            Ok(s) => self.section_end(&s).map_or(Ok(s), Err),
            Err(_) => Err(DomainLimit::NoSection),
        };
        let mut good = (from, start);
        let mut bad = match end(to, &start) {
            Ok(s) => return (Some((to, s)), DomainLimit::NoSection),
            Err(why) => (to, why),
        };
        for _ in 0..BLEND_MARCH_HALVINGS {
            let middle = (good.0 + bad.0) / 2.0;
            match end(middle, &good.1) {
                Ok(s) => good = (middle, s),
                Err(why) => bad = (middle, why),
            }
        }
        let moved =
            compare_exact(good.0, from, "the start as kept, or a middle the bisection moved it to") != Ordering::Equal;
        (moved.then_some(good), bad.1)
    }

    /// The chunk beyond the end of `previous` towards growing u (`ahead`) or before it, from that end, `inner`, up to
    /// `outer`, joined C2 to `previous` at `inner`; empty where the range ends at `inner`. The chunk ends early where
    /// the edge ends (with its limit), where the cross sections end ([`DomainLimit::NoSection`]) or leave the model
    /// space ([`DomainLimit::ModelExtent`], see [`Self::section_end`]), before an end at which its fit fails
    /// ([`DomainLimit::Singular`], see [`Self::shortened`]), and on a periodic edge where the blend has gone once
    /// around from the other end of [t0, t1] ([`DomainLimit::Loop`]); its limit says which.
    ///
    /// Addition: the end after a period. The ball on a periodic edge comes back to its cross section at the start
    /// after a period and would only repeat itself beyond, and it never leaves the model space: without the end, a
    /// window of many periods fitted it as many times around.
    ///
    /// # Preconditions
    /// `previous` is the outermost chunk on its side, `outer` lies beyond its end there and is finite.
    ///
    /// # Cost
    /// A march through the breaks of the edge and the fit of the chunk ([`Self::fit_over`]); where the fit fails, the
    /// fits of [`Self::shortened`].
    fn chunk(&self, ahead: bool, previous: &SectionFit, mut outer: f64) -> Option<SectionFit> {
        let inner = if ahead { previous.hi } else { previous.lo };
        let outwards = if ahead { Ordering::Greater } else { Ordering::Less };
        assert!(
            outer.is_finite()
                && compare_exact(
                    outer,
                    inner,
                    "the end of a window against the end of the data, as given"
                ) == outwards,
            "a chunk reaches beyond the end of the data, got {outer} from {inner}"
        );
        let mut limit = None;
        let (lo, hi) = if ahead { (inner, outer) } else { (outer, inner) };
        let domain = self.course().domain(lo, hi);
        // Nothing of the range on the edge: the edge ended before it.
        let reach = domain.range?;
        // The domain is the range cut to the reach of the edge, so its ends are those of the range where the edge
        // does not end before them.
        if ahead
            && compare_exact(
                reach.hi(),
                hi,
                "an end of the domain, the end of the range itself where the edge does not end before it",
            ) == Ordering::Less
        {
            outer = reach.hi();
            limit = domain.end;
        } else if !ahead
            && compare_exact(
                reach.lo(),
                lo,
                "an end of the domain, the end of the range itself where the edge does not end before it",
            ) == Ordering::Greater
        {
            outer = reach.lo();
            limit = domain.start;
        }
        if let Some(period) = self.course().period() {
            // An end within the parameter resolution of a period on from the other end of the range is that end.
            let once_around = |end: f64| match compare_parameters(outer, end) {
                Comparison::Within => true,
                Comparison::Greater => ahead,
                Comparison::Less => !ahead,
            };
            if ahead && once_around(self.definition.t0 + period) {
                outer = self.definition.t0 + period;
                limit = Some(DomainLimit::Loop);
            } else if !ahead && once_around(self.definition.t1 - period) {
                outer = self.definition.t1 - period;
                limit = Some(DomainLimit::Loop);
            }
        }
        if same_parameter(outer, inner) {
            return None;
        }
        let at = previous.spline.derivatives_at(inner, 2);
        let seed = at[0];
        let start = self
            .solve(inner, [seed.left.x, seed.left.y, seed.right.x, seed.right.y])
            .ok()?;
        self.cross_section(&start).ok()?;
        let join = ([at[0], at[1], at[2]], ahead);
        let range = |o: f64| if ahead { (inner, o) } else { (o, inner) };
        let (a, b) = range(outer);
        let (mut marched, stop) = self.march_breaks(&self.course().spans(a, b), start);
        if let Some((bad, _)) = stop {
            // The cross sections end in the span before `bad`: the chunk ends at the last of them.
            let good = marched[marched.len() - 1];
            let (last, why) = self.last_section(good.u, bad, good);
            if let Some((_, at_end)) = last {
                marched.push(at_end);
            }
            outer = marched[marched.len() - 1].u;
            limit = Some(why);
            if compare_exact(
                outer,
                inner,
                "the parameter of the last solution, the start itself where none followed",
            ) == Ordering::Equal
            {
                return None;
            }
        }
        let (a, b) = range(outer);
        match self.fit_over(a, b, &marched, Some(join), false) {
            Ok(fitted) => Some(SectionFit::new(a, b, fitted, limit)),
            Err(_) => self.shortened(ahead, inner, outer, &marched, join),
        }
    }

    /// The chunk beyond `inner` towards `outer` whose fit over [inner, outer] failed: the fit up to an end moved back
    /// towards `inner`, first by 2⁻ᴷ of the chunk with K [`BLEND_MARCH_HALVINGS`], then by twice as much each time up
    /// to half of it, the first end at which the fit succeeds with [`DomainLimit::Singular`]; empty if none does.
    /// `marched` holds the solutions through the breaks from `inner` outwards, `join` the join to the chunk before.
    ///
    /// Addition: the end where the fit fails. A fit can fail even where there are cross sections: where the ball runs
    /// into a fold of the path of its centre (it reaches the end of its cross sections with an infinite speed, like
    /// √(u* − u)) or off to infinity (like 1 / (u* − u)²), its derivatives grow without bound towards the end and
    /// refinement does not reach [`pm_numerics::FIT_ACCURACY`] within [`crate::FIT_MAX_SPANS`] or the parameter
    /// resolution. The chunk then ends a little before, where the fit converges, and the range with it, as a branch of
    /// an intersection curve ends where tracing cannot go on. Before, the whole chunk was dropped and the range ended
    /// at the chunk before with [`DomainLimit::NoSection`] although there were cross sections up to the end.
    ///
    /// The ends tried follow from `inner`, `outer` and [`BLEND_MARCH_HALVINGS`] alone, and each fit is deterministic;
    /// so the shortened chunk is the same for the same window.
    ///
    /// # Cost
    /// At most [`BLEND_MARCH_HALVINGS`] fits more, only where a fit fails.
    fn shortened(
        &self,
        ahead: bool,
        inner: f64,
        outer: f64,
        marched: &[Solution],
        join: (Join<SectionPoint>, bool),
    ) -> Option<SectionFit> {
        for depth in (1..=BLEND_MARCH_HALVINGS).rev() {
            let end = outer + (inner - outer) / f64::from(1u32 << depth);
            let before = |u: f64| {
                let order = compare_exact(
                    u,
                    end,
                    "a break against the end that shortens the chunk: a solution at the end is marched anew",
                );
                if ahead {
                    order == Ordering::Less
                } else {
                    order == Ordering::Greater
                }
            };
            let mut known: Vec<Solution> = marched.iter().copied().take_while(|s| before(s.u)).collect();
            let last = known[known.len() - 1];
            let Ok(at_end) = self.march(&last, end, 0) else {
                continue;
            };
            if self.section_end(&at_end).is_some() {
                continue;
            }
            known.push(at_end);
            let (lo, hi) = if ahead { (inner, end) } else { (end, inner) };
            if let Ok(fitted) = self.fit_over(lo, hi, &known, Some(join), false) {
                return Some(SectionFit::new(lo, hi, fitted, Some(DomainLimit::Singular)));
            }
        }
        None
    }

    /// The surface over the window [w0, w1] of u, as far as its cross sections reach: a new value with every chunk of
    /// this one, and on each side where the window reaches beyond the end of the data the next chunks up to the first
    /// that holds the end of the window, each whole, at the end the definition fixes for it ([`Self::chunk_end`]), and
    /// joined C2 to the chunk before ([`Self::chunk`]). The data so reach the window or beyond it. An end at which the
    /// data end for a reason of their own ([`DomainLimit`]) stays where it is, and so do the data of a closed edge,
    /// which repeat. This surface itself where the window asks nothing beyond its data. The extension of whoever needs
    /// the surface beyond its data, who names the window: the surface itself never grows.
    ///
    /// The result follows from the definition and the window alone, whatever was extended before: a surface extended
    /// to a window and then to a wider one is the surface extended to the wider one at once, and two extensions of one
    /// surface have the same bits wherever both have data (see the module for the decision).
    ///
    /// Decision: the chunks double in length outwards. A fit that fails towards a fold of the path of the centre then
    /// fails in the outermost chunk only, which [`Self::shortened`] shortens at the cost of a few fits of its own
    /// length: one chunk over the whole stretch beyond the edge fitted the round of r = 55 of a rim that passes under a
    /// cylinder up to 18.9 before a fold 37.8 beyond the edge, with 11,781 exact cross sections, the feature 75 ms
    /// slower than with the doubling chunks. Rejected: chunks of a fixed length, which take as many fits for a reach of
    /// many lengths of the edge as the doubling takes doublings.
    ///
    /// # Preconditions
    /// w0 ≤ w1, both finite, and so is the end of the chunk that holds each: it lies within twice the reach of the
    /// window beyond [t0, t1] and a quarter of its length.
    ///
    /// # Cost
    /// The fit of each new chunk ([`Self::chunk`]), up to twice the stretch the window reaches beyond the data and a
    /// quarter of [t0, t1]; a copy of the pointers to the chunks. O(1) where the window asks nothing beyond the data.
    pub fn extended(&self, w0: f64, w1: f64) -> BlendSurface {
        assert!(
            w0.is_finite()
                && w1.is_finite()
                && compare_exact(w0, w1, "the ends of a window as given") != Ordering::Greater,
            "a blend surface is extended to a finite window, got [{w0}, {w1}]"
        );
        if self.is_closed() {
            return self.clone();
        }
        let mut chunks = self.data.fits.chunks.clone();
        let (mut core, mut ends) = (self.data.fits.core, self.data.fits.ends);
        for (k, wanted) in [w0, w1].into_iter().enumerate() {
            let ahead = k == 1;
            while ends[k] == Some(DomainLimit::EndOfData) {
                let outermost = if ahead { chunks.last() } else { chunks.first() }
                    .expect("the data of a blend surface hold its core")
                    .clone();
                let end = if ahead { outermost.hi } else { outermost.lo };
                // A window that ends within the parameter resolution of the end of the data asks nothing beyond it.
                let beyond = match compare_parameters(wanted, end) {
                    Comparison::Greater => ahead,
                    Comparison::Less => !ahead,
                    Comparison::Within => false,
                };
                if !beyond {
                    break;
                }
                let index = if ahead { chunks.len() - core } else { core + 1 };
                // Where the course of the edge ends at the end of the data, the data end with its reason: the end of
                // the data of the edge where nothing continues it, or why its continuation does not go on.
                let course = if ahead {
                    self.course().domain(end, self.chunk_end(ahead, index))
                } else {
                    self.course().domain(self.chunk_end(ahead, index), end)
                };
                let reach = course.range.map(|r| if ahead { r.hi() } else { r.lo() });
                if reach.is_none_or(|r| same_parameter(r, end)) {
                    ends[k] = Some(if ahead { course.end } else { course.start }.unwrap_or(DomainLimit::NoSection));
                    break;
                }
                match self.chunk(ahead, &outermost, self.chunk_end(ahead, index)) {
                    Some(chunk) => {
                        ends[k] = Some(chunk.limit.unwrap_or(DomainLimit::EndOfData));
                        if ahead {
                            chunks.push(Arc::new(chunk));
                        } else {
                            chunks.insert(0, Arc::new(chunk));
                            core += 1;
                        }
                    }
                    None => ends[k] = Some(DomainLimit::NoSection),
                }
            }
        }
        if chunks.len() == self.data.fits.chunks.len() && ends == self.data.fits.ends {
            return self.clone();
        }
        BlendSurface {
            definition: self.definition.clone(),
            data: BlendData {
                fits: Arc::new(BlendFits { chunks, core, ends }),
                run_outs: self.data.run_outs,
                beyond: self.data.beyond.clone(),
                length: self.data.length,
            },
            placement: self.placement,
            placed: Arc::new(PlacedValues::default()),
        }
    }

    /// The outer end of chunk k ≥ 1 beyond [t0, t1] towards growing u (`ahead`) or before it: (2ᵏ − 1) · L / D beyond
    /// that end of the range of length L, with D [`BLEND_FIRST_CHUNK_DIVISOR`], so that the chunks double in length
    /// from L / D. The ends depend only on the definition, never on the window somebody asked for.
    ///
    /// # Preconditions
    /// k ≥ 1.
    ///
    /// # Cost
    /// O(k).
    fn chunk_end(&self, ahead: bool, k: usize) -> f64 {
        chunk_end_of((self.definition.t0, self.definition.t1), ahead, k)
    }

    /// The range of u over which the fit has data, [lo, hi]: [t0, t1] and the chunks beyond it that hold the windows
    /// it was extended to ([`Self::extended`]), as far as the cross sections reach; for a closed edge one period, which
    /// repeats.
    ///
    /// # Cost
    /// O(1).
    pub fn data_range(&self) -> (f64, f64) {
        let chunks = &self.data.fits.chunks;
        let (first, last) = (
            chunks.first().expect("the data of a blend surface hold its core"),
            chunks.last().expect("the data of a blend surface hold its core"),
        );
        (first.lo, last.hi)
    }

    /// The box `b` cut in u at the ends of the data ([`Self::data_range`]), beyond which the surface is not evaluated
    /// ([`Surface::held_at_ends`]); for a closed edge, whose data repeat, `b` itself. Empty in u where `b` lies wholly
    /// beyond the data.
    ///
    /// # Cost
    /// O(1).
    pub fn held_at_ends(&self, b: Box2) -> Box2 {
        if self.is_closed() {
            return b;
        }
        let (lo, hi) = self.data_range();
        Box2::new(
            Vec2::new(
                larger_exact(
                    b.min.x,
                    lo,
                    "a side of a box and the end of the data that cuts it; a tie changes nothing",
                ),
                b.min.y,
            ),
            Vec2::new(
                smaller_exact(
                    b.max.x,
                    hi,
                    "a side of a box and the end of the data that cuts it; a tie changes nothing",
                ),
                b.max.y,
            ),
        )
    }

    /// The chunk over [t0, t1], built by the constructor.
    fn core_fit(&self) -> &SectionFit {
        self.data
            .fits
            .chunks
            .get(self.data.fits.core)
            .expect("the constructor built the chunk over [t0, t1]")
    }

    /// The chunks that meet [u0, u1], with the shift of their parameter, ordered along u: for a closed edge the core
    /// once per period it meets, shifted by whole periods; otherwise the chunks that overlap the range, and the core
    /// also where it only touches it.
    fn chunks_over(&self, u0: f64, u1: f64) -> Vec<(&SectionFit, f64)> {
        let core = self.core_fit();
        if self.is_closed() {
            let period = self.definition.t1 - self.definition.t0;
            let first = periods_up_to(self.definition.t0, u0, period) as i64;
            let last = (periods_from(self.definition.t0, u1, period) as i64).max(first + 1);
            return (first..last).map(|k| (core, k as f64 * period)).collect();
        }
        // Ranges of the same parameter: a chunk that only touches the range adds no piece, a tie changing nothing; the
        // core holds a range that touches it.
        let order = |a: f64, b: f64| {
            compare_exact(
                a,
                b,
                "ends of ranges of the same parameter, of which a touch is no overlap",
            )
        };
        self.data
            .fits
            .chunks
            .iter()
            .enumerate()
            .filter(|&(i, c)| {
                if i == self.data.fits.core {
                    order(c.hi, u0) != Ordering::Less && order(c.lo, u1) != Ordering::Greater
                } else {
                    order(c.hi, u0) == Ordering::Greater && order(c.lo, u1) == Ordering::Less
                }
            })
            .map(|(_, c)| (c.as_ref(), 0.0))
            .collect()
    }

    /// The chunk that holds u, and u reduced to its range for a closed edge: the core, or the chunk beyond it; beyond
    /// the end of the data the outermost chunk on that side.
    fn chunk_at(&self, u: f64) -> (&SectionFit, f64) {
        let core = self.core_fit();
        if self.is_closed() {
            let period = self.definition.t1 - self.definition.t0;
            return (core, representative_from(u, self.definition.t0, period));
        }
        let order = |a: f64, b: f64| {
            compare_exact(
                a,
                b,
                "a parameter against the ends of the core and the chunks, which join there",
            )
        };
        // On an end of the core the core, which the chunks beyond join C2.
        let ahead = order(u, self.definition.t1) == Ordering::Greater;
        if !ahead && order(u, self.definition.t0) != Ordering::Less {
            return (core, u);
        }
        let (chunks, at) = (&self.data.fits.chunks, self.data.fits.core);
        let holds = |c: &SectionFit| order(c.lo, u) != Ordering::Greater && order(u, c.hi) != Ordering::Greater;
        let found = if ahead {
            chunks[at + 1..].iter().find(|c| holds(c)).or(chunks.last())
        } else {
            chunks[..at].iter().rev().find(|c| holds(c)).or(chunks.first())
        };
        (found.map_or(core, |c| c.as_ref()), u)
    }

    /// The fitted point of the cross section at u and its derivatives by u up to `order`, in the space of the
    /// definition; for a closed edge the periodic fit at u itself, whose parameters on periodic supports move by their
    /// winding per period, so that the contact curves stay continuous in the parameter planes of the supports beyond
    /// one period. Within the parameter resolution of an end of the data the cross section at that end.
    ///
    /// # Preconditions
    /// u lies within the data ([`Self::data_range`]), within the parameter resolution of its ends: the surface has no
    /// points beyond them, and its domain says so ([`SurfaceEval::domain`]).
    fn fitted(&self, u: f64, order: usize) -> [SectionPoint; 4] {
        let (chunk, at) = self.located(u);
        let mut d = chunk.spline.derivatives_at(at, order);
        if self.is_closed() {
            d[0] = d[0] + chunk.winding * periods_between(at, u, self.definition.t1 - self.definition.t0);
        }
        d
    }

    /// The centre and the axes of the fitted cross section at u and their derivatives by u up to `order`
    /// ([`Self::fitted`] without the contact points, [`SectionShape`]), from which the surface is evaluated.
    ///
    /// # Preconditions
    /// As for [`Self::fitted`].
    fn shaped(&self, u: f64, order: usize) -> [SectionShape; 4] {
        let (chunk, at) = self.located(u);
        chunk.shape.derivatives_at(at, order)
    }

    /// The chunk that holds u and the place of u in it: for a closed edge u reduced to the period of the core, else u
    /// held to the range of its chunk (within the parameter resolution of an end of the data that end).
    ///
    /// # Preconditions
    /// As for [`Self::fitted`].
    fn located(&self, u: f64) -> (&SectionFit, f64) {
        let (chunk, reduced) = self.chunk_at(u);
        if self.is_closed() {
            return (chunk, reduced);
        }
        let (lo, hi) = self.data_range();
        assert!(
            Range::new(lo, hi).holds(u) == Placement::Within,
            "a blend surface is evaluated within its data [{lo}, {hi}], got u = {u}; the data end with {:?}",
            self.data.fits.ends
        );
        let at = clamp_exact(
            reduced,
            chunk.lo,
            chunk.hi,
            "a parameter clamped into the range of a chunk, whose ends are the ends of the fit",
        );
        (chunk, at)
    }

    /// A bound of |S_uv| over [u0, u1] and the whole turn of v: how fast the tangents of the circles turn along u.
    /// S_uv = −sin v · X′(u) + cos v · Y′(u) (on a chord X′(u)), and X′, Y′ over a span [a, b] of the fit are convex
    /// combinations of the differences of its control points times n / (b − a), n the degree of the pieces; the largest
    /// length of −sin v · A + cos v · B over v is the largest singular value of (A, B) ([`SectionPoint::largest_radius`]),
    /// convex in (A, B), so its largest value over the differences bounds it. The placement scales lengths by its
    /// factor, which the placed points carry. Spans outside the fit count nothing, as for
    /// [`SurfaceEval::derivative_bounds`].
    ///
    /// Why: |S_u| bounds |S_uv| as well (half the difference of S_u a quarter turn before and after), but carries the
    /// motion of the centre, which does not turn the tangents: along a straight edge S_uv vanishes while |S_u| is the
    /// speed of the ball.
    ///
    /// # Preconditions
    /// u0 < u1, both finite.
    ///
    /// # Cost
    /// Per span of the fit over [u0, u1] its control points ([`BlendSurface::span_hull`]) placed, and a singular value
    /// per difference.
    pub fn turn_rate_bound(&self, u0: f64, u1: f64) -> f64 {
        assert!(
            u0.is_finite() && u1.is_finite() && compare_exact(u0, u1, "the ends of a range as given") == Ordering::Less,
            "the turn of the tangents of a blend surface is bounded over a range with width, got [{u0}, {u1}]"
        );
        let (us, _) = self.spans(Box2::new(Vec2::new(u0, 0.0), Vec2::new(u1, 0.0)));
        let mut bound: f64 = 0.0;
        for w in us.windows(2) {
            let Some(hull) = self.span_hull(w[0], w[1]) else {
                continue;
            };
            let per_u = PIECE_DEGREE as f64 / (w[1] - w[0]);
            for pair in hull.windows(2) {
                let (_, ax, ay) = self.placed(&pair[0]);
                let (_, bx, by) = self.placed(&pair[1]);
                let difference = SectionPoint {
                    x: bx - ax,
                    y: by - ay,
                    ..SectionPoint::ZERO
                };
                let length = if self.is_chord() {
                    difference.x.length()
                } else {
                    difference.largest_radius()
                };
                bound = larger_exact(
                    bound,
                    length * per_u,
                    "bounds of the differences, the largest of which bounds all; a tie changes nothing",
                );
            }
        }
        bound
    }

    /// Bounds (A, B) of |S_uu| and |S_uuv| over [u0, u1] and the whole turn of v, for the second order of a distance
    /// along the surface: S_uu = M″ + cos v · X″ + sin v · Y″ and S_uuv = −sin v · X″ + cos v · Y″. Over a span [a, b]
    /// of the fit M″, X″ and Y″ are convex combinations of the second differences of its control points times the
    /// factor n · (n − 1) / (b − a)², n the degree of the pieces. The largest length of cos v · A + sin v · B over v,
    /// and so of −sin v · A + cos v · B, is the largest singular value of (A, B) ([`SectionPoint::largest_radius`]),
    /// and the largest length of the sum of C and cos v · A + sin v · B is at most |C| plus it; both are convex in the
    /// differences, so their largest values over the second differences bound them. As for [`BlendSurface::turn_rate_bound`], the placement scales lengths and
    /// spans outside the fit count nothing.
    ///
    /// # Preconditions
    /// u0 < u1, both finite; the cross sections are circles, not chords ([`BlendSurface::is_chord`]).
    ///
    /// # Cost
    /// Per span of the fit over [u0, u1] its control points placed, and a singular value per second difference.
    pub fn acceleration_bounds(&self, u0: f64, u1: f64) -> (f64, f64) {
        assert!(
            u0.is_finite() && u1.is_finite() && compare_exact(u0, u1, "the ends of a range as given") == Ordering::Less,
            "the second order of a blend surface is bounded over a range with width, got [{u0}, {u1}]"
        );
        assert!(
            !self.is_chord(),
            "the second order is bounded for circles, the cross sections are chords"
        );
        let (us, _) = self.spans(Box2::new(Vec2::new(u0, 0.0), Vec2::new(u1, 0.0)));
        let (mut along, mut turn): (f64, f64) = (0.0, 0.0);
        for w in us.windows(2) {
            let Some(hull) = self.span_hull(w[0], w[1]) else {
                continue;
            };
            let per_u2 = (PIECE_DEGREE * (PIECE_DEGREE - 1)) as f64 / ((w[1] - w[0]) * (w[1] - w[0]));
            for triple in hull.windows(3) {
                let [p0, p1, p2] = [0, 1, 2].map(|i| self.placed(&triple[i]));
                let second = |i: usize| match i {
                    0 => p2.0 - p1.0 * 2.0 + p0.0,
                    1 => p2.1 - p1.1 * 2.0 + p0.1,
                    _ => p2.2 - p1.2 * 2.0 + p0.2,
                };
                let rotating = SectionPoint {
                    x: second(1),
                    y: second(2),
                    ..SectionPoint::ZERO
                }
                .largest_radius();
                turn = larger_exact(
                    turn,
                    rotating * per_u2,
                    "bounds of the second differences, the largest of which bounds all; a tie changes nothing",
                );
                along = larger_exact(
                    along,
                    (second(0).length() + rotating) * per_u2,
                    "bounds of the second differences, the largest of which bounds all; a tie changes nothing",
                );
            }
        }
        (along, turn)
    }

    /// The fitted cross section at u as a circle in the world, the line u = const of the surface: [`SurfaceEval::eval`]
    /// at (u, v) is its point at v.
    ///
    /// # Preconditions
    /// u lies within the data of the fit ([`BlendSurface::data_range`]), as for the evaluation.
    ///
    /// # Cost
    /// One evaluation of the fit.
    pub fn circle(&self, u: f64) -> SectionCircle {
        let c = self.local_circle(u);
        SectionCircle {
            centre: self.placement.apply_point(c.centre),
            x: self.placement.apply_vector(c.x),
            y: self.placement.apply_vector(c.y),
            chord: c.chord,
        }
    }

    /// The fitted cross section at u as a circle in the space of the definition, without the placement: what
    /// [`BlendSurface::circle`] places.
    ///
    /// # Cost
    /// One evaluation of the fit.
    fn local_circle(&self, u: f64) -> SectionCircle {
        self.section_line(&self.shaped(u, 0)[0])
    }

    /// The exact cross section at u, in the space of the definition: Newton from the fitted contact points; beyond an
    /// end of the data where the window ends ([`DomainLimit::EndOfData`]), marched from the cross section at that end
    /// through the breaks of the edge ([`Self::march_breaks`]), as the fit of an extension would march, without
    /// fitting. None where the blended edge is not defined at u ([`CurveEval::domain`]): the system of the cross
    /// section holds the point of the edge at u; none beyond an end of the data with another limit, where the cross
    /// sections end.
    ///
    /// Why: callers ask at a place found from a length along the edge, which can lie beyond the end of its curve. The
    /// round of bug report 2026-11-01-233828 measured how far its contact curves run beyond the end of its edge, a
    /// branch of an intersection curve, at u = −202 beyond the reach of that branch, and its evaluation aborted. And
    /// the operation measures the reach of the contact curves beyond the edge before it names the window
    /// ([`Self::extended`]).
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] if there is none at u, also where the edge is not defined at u or u lies beyond
    /// an end of the data where the cross sections end, or the march there stops.
    ///
    /// # Cost
    /// The domain of the edge at u (for an intersection curve its tracing up to u, on first use), then one Newton;
    /// beyond the data a march and a cross section per break of the edge up to u.
    pub fn section_at(&self, u: f64) -> Result<CrossSection, BlendSurfaceError> {
        if self.course().domain(u, u).range.is_none() {
            return Err(BlendSurfaceError::NoSection(u));
        }
        let (lo, hi) = self.data_range();
        let at = if self.is_closed() {
            Placement::Within
        } else {
            Range::new(lo, hi).holds(u)
        };
        let solved = match at {
            Placement::Within => {
                let fitted = self.fitted(u, 0)[0];
                self.solve(u, [fitted.left.x, fitted.left.y, fitted.right.x, fitted.right.y])
            }
            Placement::Before | Placement::Beyond => {
                let ahead = at == Placement::Beyond;
                if self.data.fits.ends[usize::from(ahead)] != Some(DomainLimit::EndOfData) {
                    return Err(BlendSurfaceError::NoSection(u));
                }
                let end = if ahead { hi } else { lo };
                let fitted = self.fitted(end, 0)[0];
                let start = self
                    .solve(end, [fitted.left.x, fitted.left.y, fitted.right.x, fitted.right.y])
                    .map_err(|_| BlendSurfaceError::NoSection(u))?;
                let breaks = if ahead {
                    self.course().spans(end, u)
                } else {
                    self.course().spans(u, end)
                };
                match self.march_breaks(&breaks, start) {
                    (marched, None) => Ok(marched[marched.len() - 1]),
                    (_, Some(_)) => Err(SolveError::NotConverged),
                }
            }
        };
        solved
            .and_then(|s| self.cross_section(&s))
            .map_err(|_| BlendSurfaceError::NoSection(u))
    }

    /// The first knot of the fit in [u0, u1] at which the band between the contact points does not move forward
    /// everywhere: a point of the cross section between them whose derivative by u has no positive component along
    /// the direction a in which the cross section moves, the normal of its plane. There the band folds over itself
    /// (a swallowtail): for a constant radius r that component is |M′| · (1 − r · κ · cos θ), κ the curvature of the
    /// path M of the centre and θ the angle between the radius vector to the point and the principal normal of M,
    /// so it vanishes where the path of the centre is curved more tightly than the radius reaches towards its centre
    /// of curvature. At the contact points it is the check that a contact curve runs backwards; between them a full
    /// round of a curved wall folds at its shoulder while both contact curves still run forward. Empty where the band
    /// moves forward at every knot or a knot has no cross section (where the fit ends, which the domain reports).
    ///
    /// Along u the component is A + B · cos v + C · sin v with A = M′ · a, B = X′ · a, C = Y′ · a, the derivatives of
    /// the fit at the knot, over the arc of v between the exact contact points: its least value in closed form
    /// ([`Wave::range`]). A band that moves forward by a small margin is regular but badly conditioned: |S_u| is
    /// small, and the parameters of a point on it move fast along u. A round of r = 18 over the rounds of a cut
    /// spindle folds at a knot where 1 − r · κ · cos θ = −0.022, and beside it, where the factor was about 0.05, the
    /// corrector of an intersection on the band no longer converged; the check fails only the fold, a band that moves
    /// forward everywhere passes.
    ///
    /// Decision: a surface that runs out at both ends is checked at its contact points only. Its band closes at both
    /// run-outs, so that no blend beside it takes over and nothing cuts it between its contact curves, and it goes
    /// through a fold of its shoulder as the rolled surface: the round of r = 20 of two tubes of 7.25 mm that meet in a
    /// T has a path of the centre of radius 19.27 at the middle of each edge, and the cross curve of the reference there
    /// passes through the shoulder of the full circle (13.108 from the axes) without a crease. Rejected: trimming the
    /// shoulder at the crease, a cut of the sheet with itself between its rims, which that reference does not have.
    ///
    /// Addition: a surface that runs out at one end only is checked across its band as any other. At its other end the
    /// chain goes on into a blend beside it, which cuts the band between its contact curves, and a fold of the shoulder
    /// there stays in the face: a round of r = 1.5 that runs on from a round of r = 1 into its run-out along an arc
    /// whose centre path bends more tightly than the radius at the joint (1 − r · κ · cos θ = −0.2 at the shoulder)
    /// folded its face there, an invalid body, where checked at its contact points only. Rejected: exempting every
    /// surface that runs out, which built that body.
    ///
    /// # Cost
    /// Per knot an exact cross section and the first derivatives of the fit.
    pub fn band_folds(&self, u0: f64, u1: f64) -> Option<f64> {
        self.knots(u0, u1).into_iter().find(|&u| {
            let Ok(c) = self.section_at(u) else {
                return false;
            };
            // On a circle x = ρ·e and y = ρ·(e × a), so x × y = −ρ²·a; on a chord x along e × a and y = e, so x × y
            // along a.
            let axis = c.x.cross(c.y);
            let Some(a) = (if self.is_chord() { axis } else { -axis }).normalized() else {
                return false;
            };
            let rate = self.shaped(u, 1)[1];
            let wave = Wave::new(rate.centre.dot(a), rate.x.dot(a), rate.y.dot(a));
            let (vl, vr) = (c.contacts[0].v, c.contacts[1].v);
            let forward = if self.is_chord() {
                // Linear in v, so least at a contact point: a chord folds only where a contact curve runs backwards.
                smaller_exact(
                    (rate.centre - rate.x).dot(a),
                    (rate.centre + rate.x).dot(a),
                    "the motion at both contact points, the smaller of which decides; a tie changes nothing",
                )
            } else if matches!(self.definition.start, BlendStart::RunOuts(r) if r.ends.iter().all(Option::is_some)) {
                smaller_exact(
                    wave.range(vl, vl).lo(),
                    wave.range(vr, vr).lo(),
                    "the motion at both contact points, the smaller of which decides; a tie changes nothing",
                )
            } else {
                wave.range(vl, vr).lo()
            };
            // The band folds where it does not move forward. u runs along the spine as a length, so the motion per u
            // is a ratio of lengths, the sine of an angle: below the angular resolution the band stands still, which
            // folds as well.
            match classify(forward, ANGULAR_RESOLUTION) {
                Comparison::Greater => false,
                Comparison::Less | Comparison::Within => true,
            }
        })
    }

    /// The exact point at (u, v), for checks and for building the fit: the cross section at u from the system, the
    /// point at v on its circle, mapped with the placement.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] if there is no cross section at u.
    pub fn exact(&self, u: f64, v: f64) -> Result<Vec3, BlendSurfaceError> {
        let c = self.section_at(u)?;
        if self.is_chord() {
            return Ok(self.placement.apply_point(c.centre + c.x * v));
        }
        Ok(self.placement.apply_point(c.centre + c.x * cos(v) + c.y * sin(v)))
    }

    /// The contact point with a support at u: in space (with the placement), on the support and on the blend.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] if there is no cross section at u.
    pub fn contact(&self, u: f64, side: SupportSide) -> Result<ContactPoint, BlendSurfaceError> {
        let c = self.section_at(u)?;
        let point = c.contacts[side.index()];
        Ok(ContactPoint {
            position: self.placement.apply_point(point.position),
            ..point
        })
    }

    /// The contact curve with a support in the parameter plane of the blend over [u0, u1]: (u, v_side(u)) as a
    /// fitted `Nurbs2` with the parameter u, its deviation measured in space; and the curve on the support, (u, v) of
    /// the contact point on it, fitted the same way, with the largest deviation of both from the exact contact points.
    /// The range is a parameter because the continuation of a fit is no longer the contact curve.
    ///
    /// On a closed edge over one period (u1 − u0 the period within the parameter resolution) both fits are periodic
    /// over [u0, u0 + period], so that the contact curve is closed and runs on around the edge without a seam, as the
    /// curve of a ring edge must: on the blend wound by the period in u, along which the surface repeats itself; on
    /// the support wound as the contact point of the fit of the cross sections is, whose parameters on a periodic
    /// support move by whole periods once around. Otherwise clamped at u0 and u1.
    ///
    /// Where the fit of the cross sections carries the contact points accurately enough, the curves come from the
    /// contact points it carries ([`Self::carried_contact`]): on the support the spline of its coordinates `left` or
    /// `right` itself, which the fit of the cross sections fits along with M, X and Y on the same knots, as a quintic
    /// [`NurbsCurve2`] ([`Self::contact_quintic`]), or on a support that is a curve a fit through it; on the blend a
    /// fit through the place of that point on the fitted circle, which is no polynomial. Neither solves an exact cross
    /// section. Accurate enough means that the deviation of these curves, that
    /// of their fits plus the largest `contact_error` of the chunks over [u0, u1], is at most
    /// [`CARRIED_CONTACT_ACCURACY`]; the contact errors are checked before the fits, the sum after them. Otherwise, or
    /// where a fit through the carried points does not converge, both are fitted through the exact contact points,
    /// solved once per place from the fitted contact point there ([`Self::section_at`]), and serving both fits and the
    /// deviation on the blend, which all ask at the same places.
    ///
    /// Deviation: the specification fits the curve on the blend through the v of [`Self::contact`], exact contact
    /// points. The fit of the cross sections already carries them, with the same knots: the exact solutions of the
    /// contact curves were 17 % of the round of a crossing edge of two tori (1,761 per side). The fit of the cross
    /// sections checks the contact points it carries at the middle of each span against [`pm_numerics::FIT_ACCURACY`]
    /// as it checks the circles ([`Self::fit_over`]), but between its checks they may lie a little beyond, which
    /// `contact_error` measures at all its exact cross sections. So the carried points are the special case where
    /// measured accurate, the exact points the general one.
    ///
    /// Decision: the curve on the support as the projection of the spline of the cross sections, not as a fit through
    /// it. The fit only turned a polynomial into a cubic with the same shape, for 3.5 % of the instructions of a round,
    /// and evaluating the quintic costs less than that gains. Its bounds hold by the hull of its control points, like
    /// those of any NURBS. Rejected: a new variant of [`PCurve`] that reads the fit of the cross sections at every
    /// question, which saves as much, but which every place that knows a [`NurbsCurve2`] would have to learn, and which
    /// would tie the curves of later faces to the blend; bounds sampled along it, which broke the Booleans that
    /// followed with `VertexOffTolerance`.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] where a cross section is missing or a fit does not converge.
    ///
    /// # Cost
    /// One fit and a quintic through the carried contact points, with an evaluation of the fit of the cross sections
    /// and of the support per place; otherwise two fits and an exact cross section per place of either.
    pub fn contact_pcurves(
        &self,
        side: SupportSide,
        u0: f64,
        u1: f64,
    ) -> Result<(PCurve, PCurve, f64), BlendSurfaceError> {
        let carried_error = self.carried_error(side, u0, u1);
        // An error at the accuracy has met it, and the carried contact points are used; above it the exact ones,
        // which meet it as well: the accuracy is the decision.
        let met = |error: f64| {
            compare_exact(
                error,
                CARRIED_CONTACT_ACCURACY,
                "an error against the accuracy it is to meet: an error at it has met it",
            ) != Ordering::Greater
        };
        if met(carried_error)
            && let Ok((on_blend, on_support, deviation)) = self.carried_contact_pcurves(side, u0, u1, carried_error)
            && met(deviation)
        {
            return Ok((
                on_blend,
                on_support,
                larger_exact(
                    deviation,
                    self.fit_error(u0, u1),
                    "deviations, the largest of which bounds all; a tie changes nothing",
                ),
            ));
        }
        self.exact_contact_pcurves(side, u0, u1)
    }

    /// The largest distance of the contact points with the support `side` that the chunks of the fit over [u0, u1]
    /// carry from the exact ones ([`SectionFit`]).
    ///
    /// # Cost
    /// A pass over the chunks.
    fn carried_error(&self, side: SupportSide, u0: f64, u1: f64) -> f64 {
        largest_exact(
            self.chunks_over(u0, u1)
                .iter()
                .map(|(c, _)| c.contact_error[side.index()]),
            0.0,
            "stored errors, the largest of which bounds all; a tie changes nothing",
        )
    }

    /// The contact curves of [`Self::contact_pcurves`] from the contact points the fit of the cross sections carries,
    /// which lie off the exact ones by `carried_error`; their deviation from the exact contact points is that of the
    /// fits plus `carried_error`. The quintic on a support ([`Self::contact_quintic`]) is the spline of those points
    /// and adds no deviation of its own.
    ///
    /// # Errors
    /// As for [`Self::contact_pcurves`].
    ///
    /// # Cost
    /// The fit on the blend and the quintic on the support, or a second fit where there is no quintic; an evaluation of
    /// the fit of the cross sections and of the support per place.
    fn carried_contact_pcurves(
        &self,
        side: SupportSide,
        u0: f64,
        u1: f64,
        carried_error: f64,
    ) -> Result<(PCurve, PCurve, f64), BlendSurfaceError> {
        let carried = |u: f64| self.carried_contact(&self.fitted(u, 0)[0], side.index()).0;
        let on_blend = |u: f64| Ok(Vec2::new(u, carried(u).v));
        let on_blend_deviation = |u: f64, f: Vec2, e: Vec2| self.eval(f.x, f.y).dist(self.eval(u, e.y));
        if let Some(on_support) = self.contact_quintic(side, u0, u1) {
            let (on_blend, deviation) = self.blend_contact_fit(u0, u1, on_blend, on_blend_deviation)?;
            return Ok((on_blend, on_support, deviation + carried_error));
        }
        let (on_blend, on_support, e1, e2) = self.contact_fits(side, u0, u1, on_blend, on_blend_deviation, |u| {
            Ok(self.on_support_surface(side.index(), carried(u).uv))
        })?;
        Ok((
            on_blend,
            on_support,
            larger_exact(
                e1,
                e2,
                "deviations, the largest of which bounds all; a tie changes nothing",
            ) + carried_error,
        ))
    }

    /// The contact curves of [`Self::contact_pcurves`] fitted through the exact contact points, each solved once.
    ///
    /// # Errors
    /// As for [`Self::contact_pcurves`].
    ///
    /// # Cost
    /// Two fits, an exact cross section per place of either.
    fn exact_contact_pcurves(
        &self,
        side: SupportSide,
        u0: f64,
        u1: f64,
    ) -> Result<(PCurve, PCurve, f64), BlendSurfaceError> {
        let known: RefCell<BTreeMap<i64, Result<ContactPoint, SolveError>>> = RefCell::new(BTreeMap::new());
        let exact = |u: f64| -> Result<ContactPoint, SolveError> {
            let key = total_order_key(u);
            if let Some(&c) = known.borrow().get(&key) {
                return c;
            }
            let c = self.contact(u, side).map_err(|_| SolveError::NotConverged);
            known.borrow_mut().insert(key, c);
            c
        };
        let (on_blend, on_support, e1, e2) = self.contact_fits(
            side,
            u0,
            u1,
            |u| exact(u).map(|c| Vec2::new(u, c.v)),
            |u, f: Vec2, _| {
                let c = exact(u).map(|c| c.position).unwrap_or(Vec3::ZERO);
                self.eval(f.x, f.y).dist(c)
            },
            |u| exact(u).map(|c| self.on_support_surface(side.index(), c.uv)),
        )?;
        let deviation = larger_exact(
            larger_exact(
                e1,
                e2,
                "deviations, the largest of which bounds all; a tie changes nothing",
            ),
            self.fit_error(u0, u1),
            "deviations, the largest of which bounds all; a tie changes nothing",
        );
        Ok((on_blend, on_support, deviation))
    }

    /// The curve on the support `side` over [u0, u1] as the fit of the cross sections carries it, without a fit of its
    /// own: its pieces cut to the range and put together ([`Nurbs::from_c2_quintics`]), periodic over a period of a
    /// closed edge. Empty on a support that is a curve, whose parameters are not those of the surface of its face, and
    /// where the pieces make no regular curve (knots too close to each other or a piece that stands still).
    ///
    /// # Cost
    /// The chunks over the range, a conversion to Bézier points per piece and the check of the curve.
    fn contact_quintic(&self, side: SupportSide, u0: f64, u1: f64) -> Option<PCurve> {
        let BlendSupport::Surface(..) = self.support_at(side.index()) else {
            return None;
        };
        let place = |p: SectionPoint| match side {
            SupportSide::Left => p.left,
            SupportSide::Right => p.right,
        };
        let period = self.definition.t1 - self.definition.t0;
        let closed = self.is_closed() && same_parameter(u1 - u0, period);
        let end = if closed { u0 + period } else { u1 };
        let winding = self.chunk_at(u0).0.winding;
        let mut breaks = vec![u0];
        let mut pieces = Vec::new();
        for (chunk, shift) in self.chunks_over(u0, end) {
            let (lo, hi) = Range::new(u0 - shift, end - shift).inner_ends(Range::new(chunk.lo, chunk.hi));
            if compare_exact(hi, lo, "ends of ranges of the same parameter, intersected") != Ordering::Greater {
                continue;
            }
            let turns = if self.is_closed() {
                periods_between(0.0, shift, period)
            } else {
                0.0
            };
            let moved = place(winding) * turns;
            for i in chunk.spline.pieces_over(lo, hi) {
                let knots = chunk.spline.breaks();
                let a = larger_exact(
                    knots[i],
                    lo,
                    "a break against the range, of the same parameter; a tie is that end",
                );
                let b = smaller_exact(
                    knots[i + 1],
                    hi,
                    "a break against the range, of the same parameter; a tie is that end",
                );
                // A sliver is no piece: the next one begins at its end, and a knot beside it would be refused.
                if is_sliver(a, b) {
                    continue;
                }
                let mut points = [Vec2::ZERO; PIECE_POINTS];
                for (slot, p) in points.iter_mut().zip(chunk.spline.segment_over(a, b).hull()) {
                    *slot = place(p) + moved;
                }
                pieces.push(points);
                breaks.push(b + shift);
            }
        }
        // The curve ends at the end of the range and not at a rounding of the shifted end of its last chunk.
        *breaks.last_mut()? = end;
        if closed && pieces.len() < 2 {
            return None;
        }
        let closing = closed.then(|| place(winding));
        NurbsCurve2::from_c2_quintics(&breaks, &pieces, closing)
            .ok()
            .map(|c| PCurve::Nurbs2(Arc::new(c)))
    }

    /// The fit of the contact curve with the support `side` on the blend over [u0, u1] through `on_blend`, with the
    /// deviation `on_blend_deviation` (see [`Self::contact_pcurves`]): periodic over a period of a closed edge, clamped
    /// otherwise.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at u0 where the fit does not converge or a point fails.
    ///
    /// # Cost
    /// One fit.
    fn blend_contact_fit(
        &self,
        u0: f64,
        u1: f64,
        on_blend: impl Fn(f64) -> Result<Vec2, SolveError>,
        on_blend_deviation: impl Fn(f64, Vec2, Vec2) -> f64,
    ) -> Result<(PCurve, f64), BlendSurfaceError> {
        let failed = BlendSurfaceError::NoSection(u0);
        let period = self.definition.t1 - self.definition.t0;
        let (curve, error) = if self.is_closed() && same_parameter(u1 - u0, period) {
            Nurbs::fit_closed(
                self.knots(u0, u0 + period),
                Vec2::new(period, 0.0),
                on_blend,
                on_blend_deviation,
            )
        } else {
            Nurbs::fit(self.knots(u0, u1), on_blend, on_blend_deviation)
        }
        .map_err(|_| failed)?;
        Ok((PCurve::Nurbs2(Arc::new(curve)), error))
    }

    /// The fits of the contact curve with the support `side` over [u0, u1] (see [`Self::contact_pcurves`]): on the
    /// blend through `on_blend` with the deviation `on_blend_deviation`, on the support through `on_support` with the
    /// distance in space on the support as deviation; periodic over a period of a closed edge, clamped otherwise. With
    /// the largest deviation of each.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at u0 where a fit does not converge or a point fails.
    ///
    /// # Cost
    /// Two fits.
    fn contact_fits(
        &self,
        side: SupportSide,
        u0: f64,
        u1: f64,
        on_blend: impl Fn(f64) -> Result<Vec2, SolveError>,
        on_blend_deviation: impl Fn(f64, Vec2, Vec2) -> f64,
        on_support: impl Fn(f64) -> Result<Vec2, SolveError>,
    ) -> Result<(PCurve, PCurve, f64, f64), BlendSurfaceError> {
        let failed = BlendSurfaceError::NoSection(u0);
        let support = self.support_surface(side.index());
        let period = self.definition.t1 - self.definition.t0;
        let (blend_curve, e1) = self.blend_contact_fit(u0, u1, on_blend, on_blend_deviation)?;
        let (support_curve, e2) = if self.is_closed() && same_parameter(u1 - u0, period) {
            let winding = self.chunk_at(u0).0.winding;
            let winding_of_support = match side {
                SupportSide::Left => winding.left,
                SupportSide::Right => winding.right,
            };
            // On a curve the parameters are not those of the surface of its face.
            let on_support_winding = match self.support_at(side.index()) {
                BlendSupport::Surface(..) => winding_of_support,
                BlendSupport::Curve(c) => c.on_surface(winding_of_support.x) - c.on_surface(0.0),
            };
            support
                .fit_pcurve(self.knots(u0, u0 + period), Some(on_support_winding), on_support)
                .map_err(|_| failed)?
        } else {
            support
                .fit_pcurve(self.knots(u0, u1), None, on_support)
                .map_err(|_| failed)?
        };
        Ok((blend_curve, support_curve, e1, e2))
    }

    /// The knots of the fit within [u0, u1], with u0 and u1: the start breaks of fits along the blend and the spans
    /// of the surface in u.
    ///
    /// # Cost
    /// A pass over the chunks of the fit over [u0, u1].
    pub fn knots(&self, u0: f64, u1: f64) -> Vec<f64> {
        let mut out = vec![u0, u1];
        for (chunk, shift) in self.chunks_over(u0, u1) {
            // Ranges of the same parameter, intersected exactly: a range of one point has no spans.
            let (lo, hi) = Range::new(u0 - shift, u1 - shift).inner_ends(Range::new(chunk.lo, chunk.hi));
            if compare_exact(hi, lo, "ends of ranges of the same parameter, intersected") == Ordering::Greater {
                out.extend(chunk.spline.spans(lo, hi).into_iter().map(|k| k + shift));
            }
        }
        out.retain(|&k| {
            compare_exact(
                u0,
                k,
                "knots against the ends of the range they were found in, of the same parameter",
            ) != Ordering::Greater
                && compare_exact(
                    k,
                    u1,
                    "knots against the ends of the range they were found in, of the same parameter",
                ) != Ordering::Greater
        });
        out.sort_by(|a, b| compare_exact(*a, *b, "knots, sorted exactly: a tolerance would not be transitive"));
        out.dedup();
        out
    }

    /// The largest error of the fit over [u0, u1].
    fn fit_error(&self, u0: f64, u1: f64) -> f64 {
        largest_exact(
            self.chunks_over(u0, u1).iter().map(|(c, _)| c.error),
            0.0,
            "stored errors, the largest of which bounds all; a tie changes nothing",
        )
    }

    /// The patches in Bernstein form of the surface over `region`: per span of the fit in u and quarter of the
    /// circle in v, a rational patch of degree (5, 2) whose control net bounds it (see the module of the geometry: a
    /// circular arc of angle θ ≤ π/2 is the rational quadratic with the weights 1, cos(θ/2), 1). A region without width
    /// in u (a cross curve) has the patches of its cross section, of no width in u. Visited in order, u outer.
    ///
    /// Each patch is visited with the control points of the fit over its span in u ([`BlendSurface::span_hull`]), from
    /// which it is built.
    ///
    /// Decision: visited, not collected. A patch holds the places of the largest NURBS patch (several KB), and the
    /// subdivision of an intersection asks for the box, the cone and the extents of pieces over a hundred spans of
    /// the fit and more; collecting them moved megabytes per question. A question that needs only the control points
    /// takes [`BlendSurface::control_points`] without a patch.
    fn patches(&self, region: Box2, mut visit: impl FnMut(&Patch, &[SectionPoint])) {
        let (us, _) = self.spans(region);
        let arcs = self.arcs_within_a_turn(region);
        for w in us.windows(2) {
            let Some(hull) = self.span_hull(w[0], w[1]) else {
                continue;
            };
            for arc in &arcs {
                visit(&self.patch(w[0], w[1], arc, &hull), &hull);
            }
        }
    }

    /// The control points of the patches over `region` as [`Patch::hull`] gives them, projected and in the order of
    /// [`BlendSurface::patches`], each span and quarter without a [`Patch`].
    ///
    /// Decision: the angles once per quarter and the control points once per span, not per patch: a patch has the
    /// places of the largest NURBS patch and takes three sines and four cosines per control point of the span, which a
    /// box of the subdivision does not need.
    ///
    /// # Cost
    /// 18 points per span and quarter, one allocation per question for the quarters.
    fn control_points(&self, region: Box2, mut visit: impl FnMut(Vec3)) {
        let (us, _) = self.spans(region);
        let arcs = self.arcs_within_a_turn(region);
        for w in us.windows(2) {
            if let Some(hull) = self.span_hull(w[0], w[1]) {
                let sections = hull.map(|p| self.placed(&p));
                for arc in &arcs {
                    arc_control_points(&sections, arc, &mut visit);
                }
            }
        }
    }

    /// The line of constant v = `v` over [u0, u1] as quintic pieces, one per span of the fit in u: each with its range
    /// [a, b] of u and its Bézier points in the world. S(u, v) = M(u) + cos v · X(u) + sin v · Y(u) (on a chord M(u) +
    /// v · X(u)) has constant factors at a fixed v, so its Bézier points over a span are M + cos v · X + sin v · Y of
    /// the control points of the fit, placed: the line exactly as the surface evaluates it. Spans outside the fit have
    /// none.
    ///
    /// # Preconditions
    /// u0 < u1, both finite; `v` is finite.
    ///
    /// # Cost
    /// Per span the control points of the fit over it ([`BlendSurface::span_hull`]), a sine and a cosine; one
    /// allocation.
    pub fn line_pieces(&self, v: f64, u0: f64, u1: f64) -> Vec<(f64, f64, [Vec3; PIECE_POINTS])> {
        assert!(
            u0.is_finite() && u1.is_finite() && v.is_finite(),
            "the pieces of a line of a blend surface are asked over a finite range, got [{u0}, {u1}] at {v}"
        );
        let (s, c) = sin_cos(v);
        let point = |p: &SectionPoint| {
            if self.is_chord() {
                p.centre + p.x * v
            } else {
                p.centre + p.x * c + p.y * s
            }
        };
        let (us, _) = self.spans(Box2::new(Vec2::new(u0, v), Vec2::new(u1, v)));
        us.windows(2)
            .filter_map(|w| {
                let hull = self.span_hull(w[0], w[1])?;
                Some((w[0], w[1], hull.map(|p| self.placement.apply_point(point(&p)))))
            })
            .collect()
    }

    /// The cross section at u = `u` over [v0, v1] as rational pieces of degree two, its quarters within a turn (on a
    /// chord the line, raised to that degree): each with its Bernstein points in the world and its weights
    /// ([`ArcPiece`]), from the fitted circle at u ([`BlendSurface::circle`]), the line of constant u exactly as the
    /// surface evaluates it.
    ///
    /// # Preconditions
    /// v0 < v1, both finite; u is finite.
    ///
    /// # Cost
    /// An evaluation of the fit; per quarter three sines and four cosines; one allocation.
    pub fn cross_pieces(&self, u: f64, v0: f64, v1: f64) -> Vec<ArcPiece> {
        assert!(
            u.is_finite() && v0.is_finite() && v1.is_finite(),
            "the pieces of a cross section are asked over a finite range, got [{v0}, {v1}] at {u}"
        );
        let c = self.local_circle(u);
        let section = (
            self.placement.apply_point(c.centre),
            self.placement.apply_vector(c.x),
            self.placement.apply_vector(c.y),
        );
        let region = Box2::new(Vec2::new(u, v0), Vec2::new(u, v1));
        self.arcs_within_a_turn(region)
            .into_iter()
            .map(|arc| ArcPiece {
                points: std::array::from_fn(|k| arc.numerator(section, k) * (1.0 / arc.weights[k])),
                weights: arc.weights,
                arc,
            })
            .collect()
    }

    /// The pieces of the cross section over the range of v of `region`: of a circle its quarters within a turn, of a
    /// chord the line over the whole range.
    ///
    /// # Cost
    /// O(quarters), one allocation per list.
    fn arcs_within_a_turn(&self, region: Box2) -> Vec<QuarterArc> {
        if self.is_chord() {
            return vec![QuarterArc::chord(region.min.y, region.max.y)];
        }
        quarter_arcs_within_a_turn(region)
    }

    /// The centre and the axes of `p` with the placement.
    fn placed(&self, p: &SectionPoint) -> PlacedSection {
        (
            self.placement.apply_point(p.centre),
            self.placement.apply_vector(p.x),
            self.placement.apply_vector(p.y),
        )
    }

    /// The range of the chunk that holds the span [a, b] of u, cut to it, with the chunk; empty where the span lies
    /// outside the chunk at its middle.
    fn span_in_chunk(&self, a: f64, b: f64) -> Option<(&SectionFit, f64, f64)> {
        if compare_exact(
            b,
            a,
            "ends of ranges of the same parameter, intersected; a range of one point is a span",
        ) == Ordering::Less
        {
            return None;
        }
        let (chunk, reduced) = self.chunk_at((a + b) / 2.0);
        let shift = (a + b) / 2.0 - reduced;
        // A range of one point is a span.
        let (ra, rb) = Range::new(a - shift, b - shift)
            .meet_exact(Range::new(chunk.lo, chunk.hi))?
            .ends();
        Some((chunk, ra, rb))
    }

    /// The control points of the fit of the cross section over the span [a, b] of u: the Bézier points of the piece of
    /// the chunk that holds it, cut to it ([`SectionFit::hull_over`]); empty where the span lies outside the chunk at
    /// its middle.
    ///
    /// # Cost
    /// A look at the chunk and [`SectionFit::hull_over`], no allocation.
    fn span_hull(&self, a: f64, b: f64) -> Option<SpanHull> {
        let (chunk, ra, rb) = self.span_in_chunk(a, b)?;
        Some(chunk.hull_over(ra, rb))
    }

    /// The control net of the fit of the cross section over the span [a, b] of u ([`SpanNet`]), from the piece of the
    /// chunk that holds it, cut to it ([`Segment::subdivided`]); empty where the span lies outside the chunk at its
    /// middle.
    ///
    /// # Cost
    /// A conversion to Bézier points and four steps of de Casteljau, no allocation.
    fn span_net(&self, a: f64, b: f64) -> Option<SpanNet> {
        let (chunk, ra, rb) = self.span_in_chunk(a, b)?;
        Some(SpanNet::of(chunk.piece_ranges((ra + rb) / 2.0), ra, rb))
    }

    /// The patch over [a, b] × `arc` from the control points `hull` of the span [a, b] ([`BlendSurface::span_hull`]).
    fn patch(&self, a: f64, b: f64, arc: &QuarterArc, hull: &[SectionPoint]) -> Patch {
        let region = Box2::new(Vec2::new(a, arc.start), Vec2::new(b, arc.end));
        let mut patch = Patch::new(PIECE_DEGREE, ARC_DEGREE, region, true);
        for (i, p) in hull.iter().enumerate() {
            let section = self.placed(p);
            for k in 0..ARC_POINTS {
                let at = patch.index(i, k);
                patch.points[at] = arc.numerator(section, k);
                patch.weights[at] = arc.weights[k];
            }
        }
        patch
    }

    /// The span of the fit in u that holds u, [a, b] in the parameter of the surface: of a closed edge in the period of
    /// u; beyond the range of the fit the span at its end, where the evaluation clamps.
    ///
    /// # Cost
    /// A look at the chunk and a binary search in its breaks.
    fn span_around(&self, u: f64) -> (f64, f64) {
        let (chunk, reduced) = self.chunk_at(u);
        let (a, b) = chunk.spline.span_at(clamp_exact(
            reduced,
            chunk.lo,
            chunk.hi,
            "a parameter clamped into the range of a chunk, whose ends are the ends of the fit",
        ));
        let shift = u - reduced;
        (a + shift, b + shift)
    }

    /// The value of `cache` for `region`, built by `build` on first use, where the region reaches beyond the span of
    /// the fit in u at its start ([`PlacedValues`]); otherwise `build` itself.
    ///
    /// # Cost
    /// The span at the start of the region (a binary search); for a region of several spans a lookup in the map.
    fn kept<V: Clone>(&self, region: Box2, cache: &KeyedCache<RegionKey, V>, build: impl FnOnce() -> V) -> V {
        let (_, end) = self.span_around(region.min.x);
        let beyond = compare_exact(
            region.max.x,
            end,
            "the end of a region against the end of the span at its start, of the same parameter",
        ) == Ordering::Greater;
        if !beyond {
            return build();
        }
        let key = [region.min.x, region.min.y, region.max.x, region.max.y].map(total_order_key);
        cache.get_or_build(key, build)
    }

    /// The cone of the normals over `net` × `arc`: the numerator of the normal in Bernstein form of the degree (9, 4)
    /// in u and the parameter t of the arc.
    ///
    /// With C(t), S(t), W(t) the numerators of the circle over the arc ([`QuarterArc`]), W · S_u = W · M′ + C · X′ + S
    /// · Y′ has the degree (4, 2) and W · S_v = C · Y − S · X the degree (5, 2), and W² · S_u × S_v is their product:
    /// the normal times a positive factor, a sum of its coefficients with non-negative weights. The general way
    /// ([`Patch::normal_coefficients`]) forms the numerator of a rational surface of the degree (14, 5) from three
    /// products of 90 coefficients, the same polynomial raised in degree, and holds the normals only a little more
    /// tightly, by 0.6 % of the half angle on average, for a fifth of all the instructions of the rounds of the part
    /// tests.
    ///
    /// Decision: the factor W · S_u from the rates of the fit ([`SpanNet::rates`]), not from the differences of the
    /// control points of the span, and W · S_v from the numerators of the circle, not from the difference of the
    /// control points across the arc. Differences of control points close together lose the digits of the position:
    /// over a span 10⁻⁵ wide next to a fold, where S_u nearly lies along S_v, that turned the cone 10⁻² rad off the
    /// normals, the general way as well as this one on differences; on the rates it stays within its growth.
    ///
    /// Rejected: the cones of S_u and of S_v and from them the cone of the cross product, which needs no product at all
    /// but opens a third wider (29.6° against 22.3° on average) and asks for 1.7 % more pairs of the subdivision; a
    /// radial cone from X and Y, which proves nothing about S_u × S_v, while [`SurfaceEval::normal_cone`] answers for
    /// its not vanishing to the search along the cross sections.
    ///
    /// # Cost
    /// 270 cross products, no allocation.
    fn quarter_cone(&self, net: &SpanNet, arc: &QuarterArc) -> NormalCone {
        let vector = |d: Vec3| self.placement.apply_vector(d);
        let mut along = [[Vec3::ZERO; ARC_POINTS]; PIECE_DEGREE];
        for (row, rate) in along.iter_mut().zip(&net.rates) {
            let (m, x, y) = (vector(rate.centre), vector(rate.x), vector(rate.y));
            for (k, slot) in row.iter_mut().enumerate() {
                *slot = arc.numerator((m, x, y), k);
            }
        }
        let mut across = [[Vec3::ZERO; ARC_POINTS]; PIECE_POINTS];
        for (row, point) in across.iter_mut().zip(&net.points) {
            let (x, y) = (vector(point.x), vector(point.y));
            for (k, slot) in row.iter_mut().enumerate() {
                *slot = arc.across((x, y), k);
            }
        }
        // The noise of a coefficient of the product: the errors of the net, each times the other factor with its own
        // error, and the roundings of the cone itself ([`NET_ROUNDINGS`]), with A and B of the net (the placement keeps
        // lengths up to the rounding counted there).
        let up = UpperBound::new;
        let (along_size, across_size) = (net.along_size, net.across_size);
        let noise = net.rate_rounding * (across_size + net.point_rounding)
            + along_size * net.point_rounding
            + up(NET_ROUNDINGS * f64::EPSILON / 2.0) * (along_size * across_size);
        cross_product_cone::<QUARTER_NORMAL_POINTS>(
            (PIECE_DEGREE - 1, ARC_DEGREE),
            (PIECE_DEGREE, ARC_DEGREE),
            |i1, j1, i2, j2| along[i1][j1].cross(across[i2][j2]),
            noise.value(),
        )
    }
}

/// The degree of a circular arc of at most a quarter of the turn as a rational polynomial.
const ARC_DEGREE: usize = 2;

/// The number of coefficients of [`ARC_DEGREE`].
const ARC_POINTS: usize = ARC_DEGREE + 1;

/// The number of Bernstein coefficients of the numerator of the normal over a span and a quarter
/// ([`BlendSurface::quarter_cone`]): of the degree (2 · [`PIECE_DEGREE`] − 1, 2 · [`ARC_DEGREE`]).
const QUARTER_NORMAL_POINTS: usize = 2 * PIECE_DEGREE * (2 * ARC_DEGREE + 1);

/// The roundings of a coefficient of the numerator of the normal over a span and a quarter
/// ([`BlendSurface::quarter_cone`]) beyond those of the net, in units u = 2⁻⁵³ of A · B, with A the largest sum
/// |M′| + |X′| + |Y′| of a rate of the net and B the largest sum |X| + |Y| of a point, counted at the formulas: the
/// placement, a product with an orthogonal matrix, errs by √3 γ₃ of the length of a vector; a coefficient of W · S_u,
/// w M′ + c X′ + s Y′ with |w|, |c|, |s| ≤ 1, by γ₄ (|M′| + |X′| + |Y′|), and one of W · S_v, c Y − s X, by
/// γ₂ (|X| + |Y|); a cross product by 2 γ₂ of the product of the lengths; a coefficient of the product
/// ([`cross_product_cone`]) sums up to fifteen pairs with weights that sum to 1, each weight a ratio of binomials and
/// a product of two (three roundings) and its product with the pair (one), so γ₁₈ of the largest pair. Together
/// (√3 γ₃ + γ₄) + (√3 γ₃ + γ₂) + 2 γ₂ + γ₁₈ ≈ 38.4u; rounded up for the second order of the γ and the products of the
/// errors of both factors with each other. Follows from the formulas of the cone and the degrees.
const NET_ROUNDINGS: f64 = 48.0;

/// The control net of the fit of the cross section over a span of u.
///
/// Invariant: `points` and `rates` lie within `point_rounding` and `rate_rounding` of the Bernstein coefficients of
/// the piece of the datum over the span ([`Pieces::bezier_ranges`]) and of its derivative: per coefficient the sum of
/// the distances of M, X and Y (of M′, X′ and Y′) from theirs. Established by [`SpanNet::of`].
///
/// # Cost
/// 0.8 KB, `Copy`, no allocation.
#[derive(Clone, Copy, Debug)]
struct SpanNet {
    /// The control points of the cross section over the span.
    points: [SectionShape; PIECE_POINTS],
    /// The Bernstein coefficients of the derivative by u over the span, the hodograph of the piece cut to the span and
    /// not the differences of `points`: these are as wide as the span and lose all digits the position has beyond its
    /// width, where de Casteljau on the hodograph only forms convex combinations.
    rates: [SectionShape; PIECE_DEGREE],
    /// A bound of |ΔM| + |ΔX| + |ΔY| of a point of `points` from the exact one, in mm.
    point_rounding: UpperBound,
    /// A bound of |ΔM′| + |ΔX′| + |ΔY′| of a rate of `rates` from the exact one, in mm per unit of u.
    rate_rounding: UpperBound,
    /// The largest |M′| + |X′| + |Y′| of a rate of `rates`.
    along_size: UpperBound,
    /// The largest |X| + |Y| of a point of `points`.
    across_size: UpperBound,
}

impl SpanNet {
    /// The net over [a, b] of the piece `piece` ([`PieceRanges`]): its points and its rates cut to [a, b] on ranges
    /// rounded outward ([`derivative_coefficient_ranges`]), their midpoints as the net and the reach of the ranges from
    /// them as its rounding. So the bound of the rounding comes from the data, the coefficients of the piece, however
    /// the conversion and the cut are conditioned.
    ///
    /// # Preconditions
    /// [a, b] ⊆ the range of the piece, which has a positive width.
    ///
    /// # Cost
    /// Two cuts on midpoints, of the points and of the rates, and a length per vector; no allocation.
    fn of(piece: &PieceRanges, a: f64, b: f64) -> SpanNet {
        let mut net = SpanNet {
            points: [SectionShape::ZERO; PIECE_POINTS],
            rates: [SectionShape::ZERO; PIECE_DEGREE],
            point_rounding: UpperBound::ZERO,
            rate_rounding: UpperBound::ZERO,
            along_size: UpperBound::ZERO,
            across_size: UpperBound::ZERO,
        };
        let middles = |slots: &mut [SectionShape], rounding: &mut UpperBound, cut: &[[Range; SHAPE_COORDINATES]]| {
            for (slot, ranges) in slots.iter_mut().zip(cut) {
                let middles = ranges.map(|r| (r.lo() + r.hi()) / 2.0);
                let reach: [UpperBound; SHAPE_COORDINATES] = std::array::from_fn(|d| ranges[d].reach_from(middles[d]));
                // The sum of the lengths of the reaches of M, X and Y.
                let off = (0..3)
                    .map(|v| {
                        let r = &reach[3 * v..3 * v + 3];
                        (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).root()
                    })
                    .sum();
                *rounding = rounding.larger(off);
                *slot = SectionShape::of_coordinates(middles);
            }
        };
        derivative_coefficient_ranges::<SHAPE_COORDINATES, 1>(&piece.points, piece.range, (a, b), |_, cut| {
            middles(&mut net.points, &mut net.point_rounding, cut)
        });
        derivative_coefficient_ranges::<SHAPE_COORDINATES, 1>(&piece.rates, piece.range, (a, b), |_, cut| {
            middles(&mut net.rates, &mut net.rate_rounding, cut)
        });
        let length = UpperBound::length;
        net.along_size = net
            .rates
            .iter()
            .map(|r| length(r.centre) + length(r.x) + length(r.y))
            .fold(UpperBound::ZERO, UpperBound::larger);
        net.across_size = net
            .points
            .iter()
            .map(|p| length(p.x) + length(p.y))
            .fold(UpperBound::ZERO, UpperBound::larger);
        net
    }
}

/// An arc of the circle of a cross section over [start, end] of v, at most a quarter of the turn, as a rational
/// quadratic in a parameter t ∈ [0, 1]: (cos v, sin v) = (C(t), S(t)) / W(t), with the Bernstein coefficients of the
/// numerators C, S and W. The weights are 1, cos(θ/2), 1 for the angle θ of the arc, so W is positive, and the middle
/// coefficients of C and S are cos and sin of the middle of the arc.
///
/// Invariant: the coefficients are those of the arc. Established by [`QuarterArc::new`].
///
/// # Cost
/// 88 bytes, `Copy`.
#[derive(Clone, Copy, Debug)]
struct QuarterArc {
    start: f64,
    end: f64,
    cosines: [f64; ARC_POINTS],
    sines: [f64; ARC_POINTS],
    weights: [f64; ARC_POINTS],
    /// The piece is a line, not an arc: `cosines` holds the coefficients of v over it, `sines` nothing.
    straight: bool,
}

impl QuarterArc {
    /// The arc over [start, end].
    ///
    /// # Preconditions
    /// end − start is at most a quarter of the turn and not negative.
    ///
    /// # Cost
    /// Three sines and four cosines.
    fn new(start: f64, end: f64) -> QuarterArc {
        let half = (end - start) / 2.0;
        let middle = start + half;
        QuarterArc {
            start,
            end,
            cosines: [cos(start), cos(middle), cos(end)],
            sines: [sin(start), sin(middle), sin(end)],
            weights: [1.0, cos(half), 1.0],
            straight: false,
        }
    }

    /// The line of a chord over [start, end] in the form of an arc: S = centre + v · x has the degree 1 in the
    /// parameter t of the piece, raised to [`ARC_DEGREE`] so that every question to a piece holds for both: v over it
    /// has the coefficients start, its middle and end, the weights are 1 and y has no share.
    ///
    /// # Preconditions
    /// start ≤ end.
    ///
    /// # Cost
    /// O(1).
    fn chord(start: f64, end: f64) -> QuarterArc {
        QuarterArc {
            start,
            end,
            cosines: [start, (start + end) / 2.0, end],
            sines: [0.0; ARC_POINTS],
            weights: [1.0; ARC_POINTS],
            straight: true,
        }
    }

    /// Coefficient k in t of W(t) · S_v over the piece, of the axes (x, y) of a cross section: C · y − S · x on an arc
    /// and x on a line.
    ///
    /// # Preconditions
    /// k < [`ARC_POINTS`].
    fn across(&self, (x, y): (Vec3, Vec3), k: usize) -> Vec3 {
        if self.straight {
            x
        } else {
            y * self.cosines[k] - x * self.sines[k]
        }
    }

    /// Coefficient k in t of W(t) · (centre + cos v · x + sin v · y) over the arc, of (centre, x, y) of a cross section
    /// or of their derivatives alike.
    ///
    /// # Preconditions
    /// k < [`ARC_POINTS`].
    fn numerator(&self, (centre, x, y): PlacedSection, k: usize) -> Vec3 {
        centre * self.weights[k] + x * self.cosines[k] + y * self.sines[k]
    }
}

/// A piece of the cross section of a blend surface ([`BlendSurface::cross_pieces`]): a rational piece of degree two
/// in a parameter t ∈ [0, 1] with its Bernstein points `points` and its positive `weights`, the arc of the circle (or
/// the line of a chord) over a range of the place v, which [`ArcPiece::place`] gives at t.
///
/// Invariant: the points and weights are those of the arc of the fitted circle at its u. Established by
/// [`BlendSurface::cross_pieces`].
///
/// # Cost
/// 160 bytes, `Copy`.
#[derive(Clone, Copy, Debug)]
pub struct ArcPiece {
    /// The Bernstein points, projected.
    pub points: [Vec3; ARC_POINTS],
    /// The weights.
    pub weights: [f64; ARC_POINTS],
    arc: QuarterArc,
}

impl ArcPiece {
    /// The range [start, end] of the place v the piece covers.
    pub fn range(&self) -> (f64, f64) {
        (self.arc.start, self.arc.end)
    }

    /// The place v at the parameter t ∈ [0, 1] of the piece: on an arc the angle of (C(t), S(t)) from the start of the
    /// arc, its numerators of the cosine and the sine; on a chord the place itself, which its numerator holds.
    ///
    /// # Cost
    /// Two evaluations of a quadratic Bernstein form, an arc tangent on an arc.
    pub fn place(&self, t: f64) -> f64 {
        let (c, _) = bernstein_value_and_slope(&self.arc.cosines, t);
        if self.arc.straight {
            return c;
        }
        let (s, _) = bernstein_value_and_slope(&self.arc.sines, t);
        let (s0, c0) = sin_cos(self.arc.start);
        // The angle from the start of the arc, at most a quarter, of the direction (c, s) of length W(t).
        self.arc.start + atan2(c0 * s - s0 * c, c0 * c + s0 * s)
    }
}

/// The control points over `sections`, the placed cross sections of a span ([`BlendSurface::placed`]), × `arc` as
/// [`Patch::hull`] gives them.
///
/// # Cost
/// 18 points, no allocation.
fn arc_control_points(sections: &[PlacedSection; PIECE_POINTS], arc: &QuarterArc, mut visit: impl FnMut(Vec3)) {
    for &section in sections {
        for k in 0..ARC_POINTS {
            visit(arc.numerator(section, k) * (1.0 / arc.weights[k]));
        }
    }
}

/// The arcs of [`quarters`] over the range of v of `region`, at most a turn.
///
/// # Cost
/// O(quarters), one allocation per list.
fn quarter_arcs_within_a_turn(region: Box2) -> Vec<QuarterArc> {
    let v0 = region.min.y;
    let v1 = smaller_exact(
        region.max.y,
        v0 + TAU,
        "the end of a range of v and its bound a turn on, the smaller of which ends it; a tie changes nothing",
    );
    quarter_arcs(&angle_spans(v0, v1))
}

/// The arcs between neighbouring boundaries `vs` of [`quarters`].
fn quarter_arcs(vs: &[f64]) -> Vec<QuarterArc> {
    quarters(vs).iter().map(|&(a, b)| QuarterArc::new(a, b)).collect()
}

/// The solution of `known` (keyed by [`total_order_key`] of their parameter) nearest to u; of several equally near the
/// one whose parameter has the smallest bits, the first a walk over all of them by the bits of their parameter meets.
/// Found from the neighbours of u in the map and those beside them at the same distance, not by that walk.
///
/// Decision: a fit asks for an exact cross section at every sample, marched from the nearest one known; the walk over
/// all known ones made the fit quadratic in its samples, a sixth of the time of a round on a revolved part.
///
/// # Preconditions
/// `known` is not empty.
fn nearest_solution(known: &BTreeMap<i64, Solution>, u: f64) -> Solution {
    let key = total_order_key(u);
    let distance = |s: &Solution| (s.u - u).abs();
    let below = known.range(..key).next_back().map(|(_, s)| distance(s));
    let above = known.range(key..).next().map(|(_, s)| distance(s));
    let least = match (below, above) {
        (Some(b), Some(a)) => smaller_exact(b, a, "distances from u, the least of which; a tie is resolved below"),
        (Some(d), None) | (None, Some(d)) => d,
        (None, None) => panic!("the march through the breaks starts with a solution"),
    };
    // Every solution at the least distance: on each side a run next to u, as the distance grows away from u.
    let at_least = |s: &Solution| {
        compare_exact(
            distance(s),
            least,
            "distances computed the same way as the least: the same bits are the same distance",
        ) == Ordering::Equal
    };
    let tied = known
        .range(..key)
        .rev()
        .take_while(|(_, s)| at_least(s))
        .chain(known.range(key..).take_while(|(_, s)| at_least(s)));
    *tied
        .min_by_key(|(_, s)| s.u.to_bits())
        .map(|(_, s)| s)
        .expect("the nearest solution lies next to u")
}

/// The derivatives up to `order` at the place v of the surface whose cross section and its derivatives by u are
/// `fitted` (as [`BlendSurface::fitted`] gives them): ∂uⁱ∂vʲ S = δⱼ₀ · M⁽ⁱ⁾ + cos⁽ʲ⁾ v · X⁽ⁱ⁾ + sin⁽ʲ⁾ v · Y⁽ⁱ⁾, the
/// point mapped by `point` and the derivatives by `vector` (the placement, or nothing in the space of the definition).
///
/// # Preconditions
/// `order` ≤ [`crate::derivatives::MAX_DERIVATIVE_ORDER`], the derivatives `fitted` holds.
///
/// # Cost
/// A sine and a cosine per order in v, O(order²) operations on vectors, no allocation.
fn section_derivatives(
    fitted: &[SectionShape; 4],
    v: f64,
    order: usize,
    chord: bool,
    point: impl Fn(Vec3) -> Vec3,
    vector: impl Fn(Vec3) -> Vec3,
) -> SurfaceDerivatives {
    let mut d = SurfaceDerivatives::new(order);
    // The sine and the cosine once for all orders; a chord has none.
    let turn = (!chord).then(|| sin_cos(v));
    for (i, pi) in fitted.iter().enumerate().take(order + 1) {
        for j in 0..=order - i {
            let mut value = match turn {
                None => match j {
                    0 => pi.x * v,
                    1 => pi.x,
                    _ => Vec3::ZERO,
                },
                Some(sc) => {
                    let (c, s) = cos_sin_derivative_of(sc, j);
                    pi.x * c + pi.y * s
                }
            };
            if j == 0 {
                value = value + pi.centre;
            }
            d.set(i, j, if i + j == 0 { point(value) } else { vector(value) });
        }
    }
    d
}

/// The pieces of v between neighbouring boundaries `vs` of [`angle_spans`]; for a range of one value (a line of
/// constant v) the one piece of no width there, so that the line has its patches of no width in v, as a cross curve
/// has them of no width in u. Without it the box of a line of constant v was empty, and every bound built on it
/// (the box of the line as a curve on the surface) held none of its points.
fn quarters(vs: &[f64]) -> Vec<(f64, f64)> {
    match vs {
        [v] => vec![(*v, *v)],
        _ => vs.windows(2).map(|w| (w[0], w[1])).collect(),
    }
}

/// The outer end of chunk k ≥ 1 beyond the range [t0, t1] of a blend surface ([`BlendSurface::chunk_end`]), from the
/// range alone: for the pieces of the continuation of its edge, which end where the chunks do.
///
/// # Preconditions
/// k ≥ 1.
///
/// # Cost
/// O(k).
fn chunk_end_of((t0, t1): (f64, f64), ahead: bool, k: usize) -> f64 {
    let length = t1 - t0;
    // 2ᵏ by doublings, each exact.
    let doubled = (0..k).fold(1.0, |n, _| 2.0 * n);
    let reach = (doubled - 1.0) * length / BLEND_FIRST_CHUNK_DIVISOR;
    if ahead { t1 + reach } else { t0 - reach }
}

impl SurfaceEval for BlendSurface {
    /// M(u) + cos v · X(u) + sin v · Y(u) from the fit, with the placement.
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        let p = self.shaped(u, 0)[0];
        if self.is_chord() {
            return self.placement.apply_point(p.centre + p.x * v);
        }
        let (sin_v, cos_v) = sin_cos(v);
        self.placement.apply_point(p.centre + p.x * cos_v + p.y * sin_v)
    }

    /// ∂uⁱ∂vʲ S = δⱼ₀ · M⁽ⁱ⁾ + cos⁽ʲ⁾ v · X⁽ⁱ⁾ + sin⁽ʲ⁾ v · Y⁽ⁱ⁾, the derivatives of the fit in u and of the circle in
    /// v ([`section_derivatives`]), with the placement.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        section_derivatives(
            &self.shaped(u, order),
            v,
            order,
            self.is_chord(),
            |p| self.placement.apply_point(p),
            |d| self.placement.apply_vector(d),
        )
    }

    /// (S_u × S_v) / |S_u × S_v| from the derivatives with the placement, which keeps the orientation of a mirror
    /// (see the procedural types of the geometry).
    fn normal(&self, u: f64, v: f64) -> Vec3 {
        let d = self.derivatives(u, v, 1);
        d.at(1, 0)
            .cross(d.at(0, 1))
            .normalized()
            .expect("a blend surface is regular in its domain: the circle moves along its axis")
    }

    /// |S_u × S_v|, with the sign of its side of the radius of the cross section at (u, v), in the space of the
    /// definition. S_u × S_v is a smooth length times the normal away from the centre of the ball, which keeps
    /// its side of the radius and passes smoothly through a fold, while the length vanishes and turns negative there:
    /// that length is the density. X × Y points against the motion of the ball, which goes forward
    /// ([`BlendSurface::cross_section`]), so that S_u × S_v points out along the radius where the surface is regular,
    /// and the density is positive there.
    ///
    /// # Cost
    /// One evaluation of the first derivatives of the fit, a sine and a cosine.
    fn area_density(&self, u: f64, v: f64) -> f64 {
        let [p, rate, ..] = self.shaped(u, 1);
        let (radius, along_u, along_v) = if self.is_chord() {
            // The normal of the chord away from its centre takes the place of the radius.
            (p.y, rate.centre + rate.x * v, p.x)
        } else {
            let (s, c) = sin_cos(v);
            (
                p.x * c + p.y * s,
                rate.centre + rate.x * c + rate.y * s,
                p.y * c - p.x * s,
            )
        };
        let area = along_u.cross(along_v);
        match compare_exact(
            area.dot(radius),
            0.0,
            "the side of the area vector, on which only the sign of a length hangs: a tie is an area vector of no length",
        ) {
            Ordering::Less => -area.length(),
            Ordering::Equal | Ordering::Greater => area.length(),
        }
    }

    /// (the period of the edge if it is closed, 2π).
    fn periods(&self) -> (Option<f64>, Option<f64>) {
        (
            self.is_closed().then_some(self.definition.t1 - self.definition.t0),
            (!self.is_chord()).then_some(TAU),
        )
    }

    /// In u the data of the fit ([`BlendSurface::data_range`]), with why they end on each side
    /// ([`DomainLimit::EndOfData`] at the end of their outermost chunk, beyond which nobody asked); in v unbounded on a
    /// circle and up to [`CHORD_PLACE_REACH`] on a chord. A closed edge is unbounded in u.
    fn domain(&self, within: Box2) -> Domain {
        let mut domain = Domain::unlimited(within);
        if self.is_chord() {
            // A window up to the reach asks nothing beyond it, a tie changing nothing.
            if compare_exact(
                within.max.y,
                CHORD_PLACE_REACH,
                "a place against the fixed end of a chord",
            ) == Ordering::Greater
            {
                domain.range.max.y = CHORD_PLACE_REACH;
                domain.limits[SurfaceSide::VMax.index()] = Some(DomainLimit::NoSection);
            }
            if compare_exact(
                within.min.y,
                -CHORD_PLACE_REACH,
                "a place against the fixed end of a chord",
            ) == Ordering::Less
            {
                domain.range.min.y = -CHORD_PLACE_REACH;
                domain.limits[SurfaceSide::VMin.index()] = Some(DomainLimit::NoSection);
            }
        }
        if self.is_closed() {
            return domain;
        }
        // A window that ends within the parameter resolution of an end of the data asks nothing beyond it.
        let (lo, hi) = self.data_range();
        if compare_parameters(within.max.x, hi) == Comparison::Greater {
            domain.range.max.x = hi;
            domain.limits[SurfaceSide::UMax.index()] = self.data.fits.ends[1];
        }
        if compare_parameters(within.min.x, lo) == Comparison::Less {
            domain.range.min.x = lo;
            domain.limits[SurfaceSide::UMin.index()] = self.data.fits.ends[0];
        }
        domain
    }

    /// The union of the hulls of the patches over `region`: a hard bound, because the patches are the surface.
    ///
    /// Decision: over the part of `region` in the domain, and empty where `region` lies wholly beyond it. The surface
    /// has no points there (its chunks end, [`SurfaceEval::domain`]), and the box of no points is empty; an empty box
    /// meets nothing, which is right for a search region that reaches beyond the surface. Rejected: an assertion that
    /// `region` meets the domain, which would forbid the search regions the intersections grow beyond a face and clip
    /// to the domain themselves; the box of the cross section at the end of the range, where the evaluation clamps,
    /// which would give points to a part of the surface that does not exist. A question that needs a point there (a
    /// distance) asks beyond the domain of its curve or surface, which its own precondition forbids.
    ///
    /// Kept for a region of several spans ([`PlacedValues`]).
    fn bounding_box(&self, region: Box2) -> Box3 {
        self.kept(region, &self.placed.boxes, || {
            let mut out = Box3::empty();
            self.control_points(region, |p| out = out.union(&Box3::from_point(p)));
            out
        })
    }

    /// The range of the control points of the patches over `region` along d.
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        self.extents_along(region, &[d])[0]
    }

    /// The ranges of the control points of the patches over `region` along each of `ds`, from one pass over the
    /// patches.
    fn extents_along(&self, region: Box2, ds: &[Vec3]) -> Vec<(f64, f64)> {
        let mut out = vec![(f64::INFINITY, f64::NEG_INFINITY); ds.len()];
        self.control_points(region, |q| {
            for (&d, (lo, hi)) in ds.iter().zip(out.iter_mut()) {
                let x = q.dot(d);
                *lo = smaller_exact(*lo, x, "extents of control points, the least of which bounds them");
                *hi = larger_exact(*hi, x, "extents of control points, the greatest of which bounds them");
            }
        });
        out
    }

    /// The boxes of the patches over the span areas of [`SurfaceEval::spans`], the control points of each span of
    /// the fit in u found once for all its quarters of the turn in v; the empty box for an area outside the fit.
    fn span_boxes(&self, region: Box2) -> Vec<Box3> {
        let (us, vs) = self.spans(region);
        let arcs = if self.is_chord() {
            vec![QuarterArc::chord(region.min.y, region.max.y)]
        } else {
            quarter_arcs(&vs)
        };
        let mut out = Vec::with_capacity(us.len() * arcs.len());
        for w in us.windows(2) {
            let sections = self.span_hull(w[0], w[1]).map(|hull| hull.map(|p| self.placed(&p)));
            for arc in &arcs {
                let mut area = Box3::empty();
                if let Some(sections) = &sections {
                    arc_control_points(sections, arc, |p| area = area.union(&Box3::from_point(p)));
                }
                out.push(area);
            }
        }
        out
    }

    /// The union of the cones of the normals over the spans of the fit in u and the quarters of the turn in v
    /// ([`BlendSurface::quarter_cone`]), up to the first union that makes no statement, which no further cone changes.
    /// Kept for a region of several spans ([`PlacedValues`]).
    ///
    /// # Cost
    /// 270 cross products per span and quarter, no allocation per span.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        self.kept(region, &self.placed.cones, || {
            let (us, _) = self.spans(region);
            let arcs = self.arcs_within_a_turn(region);
            let mut cone: Option<NormalCone> = None;
            for w in us.windows(2) {
                let Some(net) = self.span_net(w[0], w[1]) else {
                    continue;
                };
                for arc in &arcs {
                    let next = self.quarter_cone(&net, arc);
                    let union = cone.map_or(next, |c| c.merged(&next));
                    if union.is_all() {
                        return union;
                    }
                    cone = Some(union);
                }
            }
            cone.unwrap_or_else(NormalCone::all)
        })
    }

    /// The largest bounds of the patches over `region` ([`Patch::derivative_bounds`]), walked like the normal cone; in
    /// v the smaller of that and the closed form of the circle: S_v = −sin v · X(u) + cos v · Y(u), and X, Y over a
    /// span of the fit are convex combinations of its control points (Xₖ, Yₖ) by the Bernstein polynomials, so |S_v| ≤
    /// maxₖ [`SectionPoint::largest_radius`]. The placement is a rigid motion and keeps both. The closed form is exact
    /// for the circle and holds for any range of v, also one without width, where the patches carry no derivative in v;
    /// the patches bound the rational quarter arcs only within a factor of up to about two. Over a range of u without
    /// width (a cross section) the patches carry no derivative in u: ∞ there.
    ///
    /// Kept for a region of several spans ([`PlacedValues`]).
    ///
    /// # Cost
    /// One pass over the patches of `region`, and a singular value per control point of the fit and patch.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        self.kept(region, &self.placed.derivatives, || {
            let mut patches = Vec2::ZERO;
            let mut circle: f64 = 0.0;
            self.patches(region, |p, hull| {
                let b = p.derivative_bounds();
                patches = Vec2::new(
                    larger_exact(
                        patches.x,
                        b.x,
                        "bounds of the patches, the largest of which bounds all; a tie changes nothing",
                    ),
                    larger_exact(
                        patches.y,
                        b.y,
                        "bounds of the patches, the largest of which bounds all; a tie changes nothing",
                    ),
                );
                circle = largest_exact(
                    hull.iter().map(|q| {
                        if self.is_chord() {
                            q.x.length()
                        } else {
                            q.largest_radius()
                        }
                    }),
                    circle,
                    "bounds of the patches, the largest of which bounds all; a tie changes nothing",
                );
            });
            Some(Vec2::new(
                patches.x,
                smaller_exact(
                    patches.y,
                    circle,
                    "two bounds of the same speed, both of which hold: the smaller; a tie changes nothing",
                ),
            ))
        })
    }

    /// ∂uⁱ ∂vʲ S = δⱼ₀ · M⁽ⁱ⁾ + cos⁽ʲ⁾ v · X⁽ⁱ⁾ + sin⁽ʲ⁾ v · Y⁽ⁱ⁾ on a circle, at most δⱼ₀ · |M⁽ⁱ⁾| + √(|X⁽ⁱ⁾|² +
    /// |Y⁽ⁱ⁾|²) by the inequality of Cauchy and Schwarz (cos² + sin² = 1); on a chord S = M + v · X, so δⱼ₀ · (|M⁽ⁱ⁾| +
    /// |v| · |X⁽ⁱ⁾|) + δⱼ₁ · |X⁽ⁱ⁾|. The derivatives of M, X and Y from the hodographs of the Bézier points of the piece
    /// of the fit that holds each span of `region` in u, as ranges that hold those of its coefficients, the datum
    /// ([`Pieces::bezier_ranges`]), derived over the whole piece and cut to the part on ranges rounded outward
    /// ([`derivative_coefficient_ranges`]), whose hulls hold them; every bound rounded up ([`UpperBound`]). The placement is rigid and keeps every length. The fourth ∞ where `region` holds more than one
    /// span of the fit, at whose joins a third derivative may jump. A range of u without width (a cross section) takes
    /// the bounds of the span that holds it. Empty where a span lies outside the fit.
    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        let (us, _) = self.spans(region);
        let mut centre = [UpperBound::ZERO; 5];
        let mut axes = [UpperBound::ZERO; 5];
        let chord = self.is_chord();
        for w in us.windows(2) {
            // A range without width (a cross section) has its derivatives in u from the span that holds it, whose
            // bounds hold at every place of it; its own cut of the fit carries none.
            let (a, b) = match compare_exact(w[0], w[1], "the ends of a span of the region, as given") {
                Ordering::Equal => self.span_around(w[0]),
                Ordering::Less | Ordering::Greater => (w[0], w[1]),
            };
            let (chunk, ra, rb) = self.span_in_chunk(a, b)?;
            let [c, x] = chunk.higher_bounds_over(ra, rb, chord);
            for k in 0..5 {
                centre[k] = centre[k].larger(c[k]);
                axes[k] = axes[k].larger(x[k]);
            }
        }
        let (mut third, mut fourth) = ([UpperBound::ZERO; 4], [UpperBound::ZERO; 5]);
        if chord {
            let reach = UpperBound::new(Range::new(region.min.y, region.max.y).largest_magnitude());
            third[3] = centre[3] + reach * axes[3];
            third[2] = axes[2];
            fourth[4] = centre[4] + reach * axes[4];
            fourth[3] = axes[3];
        } else {
            third = std::array::from_fn(|i| axes[i]);
            third[3] = third[3] + centre[3];
            fourth = axes;
            fourth[4] = fourth[4] + centre[4];
        }
        if us.len() > 2 {
            fourth = [UpperBound::INFINITY; 5];
        }
        Some(HigherDerivativeBounds { third, fourth })
    }

    /// In u the knots of the chunks of the fit within the region with its bounds, but no knot within the parameter
    /// resolution of a bound; in v the quarters of the period.
    ///
    /// Decision: a knot that leaves a sliver to a bound is no boundary ([`is_sliver`]). The box of a curve on the blend
    /// in its parameter plane reaches a rounding beyond the knot at which the curve begins (its fit has its knots
    /// there), and the sliver became a span of its own, whose patch carries no derivative in u (∞, see
    /// [`Patch::derivative_bounds`]): a tenth of the spans of the contact curves of a round had no bound of their
    /// speed, and their scans fell back to every start value. Rejected: leaving the slivers out in
    /// [`BlendSurface::knots`], which are the breaks of the fits of the contact curves too, whose fits would change.
    /// None: the cross section is a circle of the radius of the ball or a chord between the contact points, of
    /// positive size over the domain. Where the surface runs out ([`BlendSurface::runs_out`]) the contact points meet,
    /// which ends the face on it, not the surface: its cross section there is a whole circle.
    fn poles(&self) -> Vec<Singularity> {
        Vec::new()
    }

    /// Across u the knots of the fit ([`BlendSurface::knots`]) as joints of [`C2_JOINT_ORDER`], at whose joins a third
    /// derivative may jump (see [`SurfaceEval::higher_derivative_bounds`]), and the seams of a closed edge from the
    /// start of its range; across v the seams of the angle of the circle, at the multiples of 2π.
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut out = Vec::new();
        let (u0, u1) = across(region, ParameterAxis::V);
        if compare_exact(u0, u1, "the ends of a region as given") == Ordering::Less {
            joints_of_spans(&mut out, ParameterAxis::V, &self.knots(u0, u1), C2_JOINT_ORDER);
        }
        let (pu, pv) = self.periods();
        if let Some(period) = pu {
            seams_in(&mut out, ParameterAxis::V, (u0, u1), self.definition.t0, period);
        }
        if let Some(period) = pv {
            seams_in(
                &mut out,
                ParameterAxis::U,
                across(region, ParameterAxis::U),
                0.0,
                period,
            );
        }
        canonical(out)
    }

    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        let (u0, u1) = (region.min.x, region.max.x);
        let mut us = match compare_exact(
            u1,
            u0,
            "the bounds of the region as given, and the knots built from them, the same values",
        ) {
            Ordering::Greater => self.knots(u0, u1),
            Ordering::Equal | Ordering::Less => vec![u0, u1],
        };
        us.retain(|&k| {
            compare_exact(
                k,
                u0,
                "the bounds of the region as given, and the knots built from them, the same values",
            ) == Ordering::Equal
                || compare_exact(
                    k,
                    u1,
                    "the bounds of the region as given, and the knots built from them, the same values",
                ) == Ordering::Equal
                || !(is_sliver(u0, k) || is_sliver(k, u1))
        });
        let vs = if self.is_chord() {
            vec![region.min.y, region.max.y]
        } else {
            angle_spans(region.min.y, region.max.y)
        };
        (us, vs)
    }

    /// The knot span of the fit at u; a quarter period in v.
    fn span_widths(&self, u: f64, _v: f64) -> Vec2 {
        let (a, b) = self.span_around(u);
        Vec2::new(
            b - a,
            if self.is_chord() {
                2.0 * CHORD_PLACE_REACH
            } else {
                ANGLE_SPAN
            },
        )
    }

    /// Along v (the line u = `at`, the cross section) the circle of the fitted cross section
    /// ([`SectionCircle::to_circle`]), within the accuracy of the fit, so that intersections and projections take the
    /// closed forms of a circle; empty where it contracts to a point, and on a chord, whose straight line has another
    /// parameter than the place v. Along u (the line v = `at`) the curve of the
    /// surface along the line of its parameter plane, exactly on the surface.
    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        match axis {
            ParameterAxis::U => Some(Curve::Surface(Arc::new(SurfaceCurve::new(
                Surface::Blend(Arc::new(self.clone())),
                PCurve::Line2(Line2::new(Vec2::new(0.0, at), Vec2::new(1.0, 0.0))),
            )))),
            ParameterAxis::V => self.circle(at).to_circle().map(Curve::Circle),
        }
    }

    /// The same definition and fit, the placement followed by `t`.
    fn transformed(&self, t: &Transform) -> Surface {
        Surface::Blend(Arc::new(BlendSurface {
            placement: self.placement.then(t),
            placed: Arc::new(PlacedValues::default()),
            ..self.clone()
        }))
    }
}

impl PartialEq for BlendDefinition {
    /// The same supports, cross section, edge, range and start; the derived values follow from these.
    fn eq(&self, o: &BlendDefinition) -> bool {
        self.left == o.left
            && self.right == o.right
            && self.section == o.section
            && self.edge == o.edge
            && compare_exact(
                self.t0,
                o.t0,
                "the definition as stored: the same range is the same surface",
            ) == Ordering::Equal
            && compare_exact(
                self.t1,
                o.t1,
                "the definition as stored: the same range is the same surface",
            ) == Ordering::Equal
            && self.start == o.start
    }
}

impl BitHash for BlendDefinition {
    /// Supports, section, edge, range and start: what [`PartialEq`] compares.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        for support in [&self.left, &self.right] {
            match support {
                BlendSupport::Surface(s, side) => {
                    s.bit_hash(state);
                    side.sign().bit_hash(state);
                }
                BlendSupport::Curve(c) => {
                    c.curve().bit_hash(state);
                    c.surface().bit_hash(state);
                }
            }
        }
        self.section.bit_hash(state);
        self.edge.bit_hash(state);
        self.t0.bit_hash(state);
        self.t1.bit_hash(state);
        self.start.bit_hash(state);
    }
}

impl PartialEq for BlendSurface {
    /// The same definition and placement: the fit follows from the definition wherever a surface has data
    /// ([`BlendSurface::extended`]), so that a surface and its extension to a larger window are the same surface.
    fn eq(&self, o: &BlendSurface) -> bool {
        self.definition == o.definition
            && equal_exact(
                &self.placement,
                &o.placement,
                "a placement compared as a part of a definition",
            )
    }
}

impl fmt::Debug for BlendSurface {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let d = &self.definition;
        f.debug_struct("BlendSurface")
            .field("left", &d.left)
            .field("right", &d.right)
            .field("section", &d.section)
            .field("edge", &d.edge)
            .field("t0", &d.t0)
            .field("t1", &d.t1)
            .field("placement", &self.placement)
            .finish_non_exhaustive()
    }
}

impl BitHash for BlendSurface {
    /// The definition and the placement: what [`PartialEq`] compares.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.definition.bit_hash(state);
        self.placement.bit_hash(state);
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::bernstein::Segment;
    use crate::blend::{Blended, NormalSide, Sample};
    use crate::circle::Circle;
    use crate::cylinder::Cylinder;
    use crate::eval::PCurveEval;
    use crate::frame::Frame;
    use crate::line::Line;
    use crate::test_support::*;
    use crate::torus::Torus;
    use pm_numerics::{StableHasher, parameter_resolution_at};
    use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};

    /// How close the procedural surface comes to the folded one: the accuracy of the fit, doubled for the error
    /// between the places of measurement.
    const FIT_MATCH: f64 = 2.0 * pm_numerics::FIT_ACCURACY;

    /// How close an exact cross section comes to the closed form: Newton stops when the centres from both supports
    /// agree within its target, which near the axis of a torus moves the contact points by a few times that.
    const SECTION_MATCH: f64 = pm_numerics::LINEAR_RESOLUTION / pm_numerics::TARGET_DIVISOR;

    pub(super) fn circular(law: Law) -> Arc<BlendSection> {
        Arc::new(BlendSection::Circular(law))
    }

    /// The parameters of edge(t0) on both supports, as the operation finds them on the curves of the edge.
    pub(super) fn seeds(left: &Surface, right: &Surface, edge: &Curve, t0: f64) -> [Vec2; 2] {
        let p = edge.eval(t0);
        [left, right].map(|s| s.uv_of(p, Vec2::ZERO).expect("an analytic support"))
    }

    /// The blend between two supports, folded and procedural, the two compared: the same centres and contact points
    /// and the same points at the same places of the blend. Returns the procedural one.
    fn compare_with_folded(
        left: (&Surface, NormalSide),
        right: (&Surface, NormalSide),
        r: f64,
        edge: &Curve,
        range: (f64, f64),
        us: &[f64],
    ) -> Blended {
        let (t0, t1) = range;
        let l = BlendSupport::Surface(left.0.clone(), left.1);
        let rr = BlendSupport::Surface(right.0.clone(), right.1);
        let s = seeds(left.0, right.0, edge, t0);
        let folded = Surface::blend(
            &l,
            &rr,
            &circular(Law::Constant(r)),
            edge,
            t0,
            t1,
            true,
            BlendStart::Edge(s),
        )
        .expect("folds");
        assert!(folded.symmetry.is_some(), "folds");
        let general = Surface::blend(
            &l,
            &rr,
            &circular(Law::Constant(r)),
            edge,
            t0,
            t1,
            false,
            BlendStart::Edge(s),
        )
        .expect("builds");
        let Surface::Blend(b) = &general.surface else {
            panic!("a blend surface, got {:?}", general.surface)
        };
        let b = b.extended(
            us.iter().fold(t0, |a, &u| a.min(u)),
            us.iter().fold(t1, |a, &u| a.max(u)),
        );
        let (vl, vr) = folded.contact_places();
        for &u in us {
            let c = b.section_at(u).expect("a cross section");
            assert!(c.ball.dist(folded.centre_at(u)) < SECTION_MATCH, "the centre at {u}");
            for (i, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
                let want = folded.contact(side, u, u).expect("folded").curve.eval(u);
                assert!(
                    c.contacts[i].position.dist(want) < SECTION_MATCH,
                    "the contact point at {u}"
                );
                assert!(
                    (c.contacts[i].position.dist(c.ball) - r).abs() < SECTION_MATCH,
                    "at distance r"
                );
            }
            for k in 0..=4 {
                let v = vl + (vr - vl) * k as f64 / 4.0;
                let f = folded.on_surface(u, v);
                assert!(
                    b.eval(u, v).dist(folded.surface.eval(f.x, f.y)) < FIT_MATCH,
                    "the surface at ({u}, {v})"
                );
            }
        }
        general
    }

    /// G1 at the supports: along each contact curve the normal of the blend is that of its support, up to the sign.
    fn check_tangent_to_supports(b: &BlendSurface, us: &[f64]) {
        for &u in us {
            let c = b.section_at(u).expect("a cross section");
            for (i, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
                let s = b.support(side).surface();
                let uv = c.contacts[i].uv;
                let n = s.normal(uv.x, uv.y);
                let m = b.normal(u, c.contacts[i].v);
                assert!(n.cross(m).length() < 1e-5, "G1 at the {side:?} support at {u}");
            }
        }
    }

    /// The surface along the half of the ellipse where two cylinders of radius `tube`, about the axes x and y, cross
    /// with z ≥ 0 or z ≤ 0 on the side x, y > 0, from the top of one to its bottom: the supports touch at both ends, a
    /// T of two tubes.
    fn tubes_in_a_t(tube: f64, r: f64) -> BlendSurface {
        let frame = |z: Vec3| Frame::new(Vec3::ZERO, z, z.any_perpendicular()).expect("an axis");
        let along_x = Surface::Cylinder(Cylinder::new(frame(Vec3::new(1.0, 0.0, 0.0)), tube));
        let along_y = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 1.0, 0.0)), tube));
        // The ellipse in the plane x = y, its minor axis along −z at t = π/2.
        let plane = Frame::new(Vec3::ZERO, Vec3::new(-1.0, 1.0, 0.0), Vec3::new(1.0, 1.0, 0.0)).expect("a frame");
        let edge = Curve::Ellipse(crate::Ellipse::new(plane, tube * sqrt(2.0), tube));
        let (t0, t1) = (-PI / 2.0, PI / 2.0);
        let ends = |t: f64| seeds(&along_y, &along_x, &edge, t);
        let start = (0.0, ends(0.0));
        let (first, last) = (ends(t0), ends(t1));
        BlendSurface::new(
            BlendSupport::Surface(along_y, NormalSide::Positive),
            BlendSupport::Surface(along_x, NormalSide::Positive),
            circular(Law::Constant(r)),
            edge,
            t0,
            t1,
            BlendStart::RunOuts(BlendRunOuts {
                start,
                ends: [Some(first), Some(last)],
            }),
        )
        .expect("a ball fits along the whole edge")
    }

    #[test]
    fn a_ball_between_two_tubes_runs_out_where_they_touch() {
        let (tube, r) = (7.25, 10.0);
        let b = tubes_in_a_t(tube, r);
        let (t0, t1) = b.range();
        assert!(b.runs_out(0) && b.runs_out(1));
        for t in [t0, t1] {
            let c = b.section_at(t).expect("the limit is a cross section");
            let touch = c.contacts[0].position;
            assert!(touch.dist(c.contacts[1].position) < LINEAR_RESOLUTION);
            assert!(c.ball.dist(touch) - r < LINEAR_RESOLUTION);
            assert!(c.contacts[0].v.abs() < ANGULAR_RESOLUTION && c.contacts[1].v.abs() < ANGULAR_RESOLUTION);
        }
        // Everywhere the ball lies on the offset of both cylinders, in the plane of the ellipse, and the band between
        // its contact points on the ball: the rolled surface, by its definition.
        for i in 0..=32 {
            let u = t0 + (t1 - t0) * f64::from(i) / 32.0;
            let m = b.circle(u);
            let c = b.section_at(u).expect("a cross section along the edge");
            let (x, y, z) = (c.ball.x, c.ball.y, c.ball.z);
            assert!((sqrt(x * x + z * z) - tube - r).abs() < CARRIED_CONTACT_ACCURACY);
            assert!((sqrt(y * y + z * z) - tube - r).abs() < CARRIED_CONTACT_ACCURACY);
            assert!((x - y).abs() < CARRIED_CONTACT_ACCURACY);
            assert!((m.at(0.0).dist(c.ball) - r).abs() < FIT_MATCH);
            let span = c.contacts[1].v - c.contacts[0].v;
            assert!(
                span > -ANGULAR_RESOLUTION,
                "the contact points keep their order: {span}"
            );
        }
    }

    #[test]
    fn a_surface_that_runs_out_has_nothing_beyond_that_end() {
        let b = tubes_in_a_t(7.25, 10.0);
        let (t0, t1) = b.range();
        let region = Box2::new(Vec2::new(t0 - 1.0, -PI), Vec2::new(t1 + 1.0, PI));
        let domain = b.domain(region);
        assert_eq!(domain.range.min.x, t0);
        assert_eq!(domain.range.max.x, t1);
        assert_eq!(domain.limit(SurfaceSide::UMin), Some(DomainLimit::NoSection));
        assert_eq!(domain.limit(SurfaceSide::UMax), Some(DomainLimit::NoSection));
    }

    #[test]
    fn a_surface_that_runs_out_at_one_end_has_no_section_where_it_would_run_out_again_beyond_the_other() {
        let (tube, r) = (0.6, 0.4);
        let frame = |z: Vec3| Frame::new(Vec3::ZERO, z, z.any_perpendicular()).expect("an axis");
        let along_x = Surface::Cylinder(Cylinder::new(frame(Vec3::new(1.0, 0.0, 0.0)), tube));
        let along_y = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 1.0, 0.0)), tube));
        let plane = Frame::new(Vec3::ZERO, Vec3::new(-1.0, 1.0, 0.0), Vec3::new(1.0, 1.0, 0.0)).expect("a frame");
        let edge = Curve::Ellipse(crate::Ellipse::new(plane, tube * sqrt(2.0), tube));
        let (t0, t1) = (-PI / 2.0, 0.0);
        let (start, first) = (
            seeds(&along_y, &along_x, &edge, (t0 + t1) / 2.0),
            seeds(&along_y, &along_x, &edge, t0),
        );
        let b = BlendSurface::new(
            BlendSupport::Surface(along_y, NormalSide::Positive),
            BlendSupport::Surface(along_x, NormalSide::Positive),
            circular(Law::Constant(r)),
            edge,
            t0,
            t1,
            BlendStart::RunOuts(BlendRunOuts {
                start: ((t0 + t1) / 2.0, start),
                ends: [Some(first), None],
            }),
        )
        .expect("a ball fits along the edge");
        assert!(b.runs_out(0) && !b.runs_out(1));
        // The supports touch again at π/2, beyond the end of the range: the continuation ends before it, without a
        // section whose contact points lie at the shoulder.
        let far = PI / 2.0;
        let b = b.extended(t0, far + 1.0);
        let domain = b.domain(Box2::new(Vec2::new(t0, -PI), Vec2::new(far + 1.0, PI)));
        assert!(domain.range.max.x > t1, "the surface continues beyond its range");
        assert!(
            domain.range.max.x < far,
            "it ends before the supports touch: {}",
            domain.range.max.x
        );
        assert_eq!(domain.limit(SurfaceSide::UMax), Some(DomainLimit::NoSection));
        // What the continuation has is the ball of the blend: its far side stays on the tube of the ball, where beside
        // the second touch the plane of a circle would turn freely.
        let (lo, hi) = (t1, domain.range.max.x);
        let box_of_end = b.bounding_box(Box2::new(Vec2::new(lo, -PI), Vec2::new(hi, PI)));
        assert!(box_of_end.diagonal() < 4.0 * (tube + r), "{}", box_of_end.diagonal());
    }

    #[test]
    fn a_band_that_runs_out_at_one_end_only_folds_at_its_shoulder_where_one_closed_at_both_ends_does_not() {
        // The round of r = 20 of two tubes of 7.25 in a T: at the middle of the edge the path of the centre has a
        // radius of 19.27, below the radius, so that the shoulder runs backwards there while the contact curves run
        // forward.
        let (tube, r) = (7.25, 20.0);
        let both = tubes_in_a_t(tube, r);
        let (t0, t1) = both.range();
        assert_eq!(
            both.band_folds(t0, t1),
            None,
            "closed at both run-outs: the contact points only"
        );
        let frame = |z: Vec3| Frame::new(Vec3::ZERO, z, z.any_perpendicular()).expect("an axis");
        let along_x = Surface::Cylinder(Cylinder::new(frame(Vec3::new(1.0, 0.0, 0.0)), tube));
        let along_y = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 1.0, 0.0)), tube));
        let plane = Frame::new(Vec3::ZERO, Vec3::new(-1.0, 1.0, 0.0), Vec3::new(1.0, 1.0, 0.0)).expect("a frame");
        let edge = Curve::Ellipse(crate::Ellipse::new(plane, tube * sqrt(2.0), tube));
        let half = 0.0;
        let (start, first) = (
            seeds(&along_y, &along_x, &edge, t0 / 2.0),
            seeds(&along_y, &along_x, &edge, t0),
        );
        let one = BlendSurface::new(
            BlendSupport::Surface(along_y, NormalSide::Positive),
            BlendSupport::Surface(along_x, NormalSide::Positive),
            circular(Law::Constant(r)),
            edge,
            t0,
            half,
            BlendStart::RunOuts(BlendRunOuts {
                start: (t0 / 2.0, start),
                ends: [Some(first), None],
            }),
        )
        .expect("a ball fits along the half of the edge");
        // The same band, checked as a surface without run-outs: it folds at the end in the middle of the edge.
        let at = one
            .band_folds(t0, half)
            .expect("the shoulder runs backwards at the middle of the edge");
        assert!(at > t0 / 2.0, "the fold lies near the middle of the edge: {at}");
    }

    #[test]
    fn a_surface_that_runs_out_is_regular_at_that_end() {
        let b = tubes_in_a_t(7.25, 10.0);
        let (t0, t1) = b.range();
        for u in [t0, t1] {
            let d = b.derivatives(u, 0.0, 1);
            assert!(d.at(1, 0).length() > ANGULAR_RESOLUTION);
            assert!(d.at(0, 1).length() > ANGULAR_RESOLUTION);
        }
    }

    /// The quarter of the ellipse of [`tubes_in_a_t`] from its middle to its end below, as a rational cubic NURBS over
    /// [0, 1] (the rational quadratic arc raised by one degree), with the knots `extra` inserted: the same curve with
    /// the same parameter and more spans.
    fn quarter_ellipse_with_knots(tube: f64, extra: &[f64]) -> Curve {
        let corner = std::f64::consts::FRAC_1_SQRT_2;
        // The quadratic arc in homogeneous points (w · P, w), raised: Q₁ = (P₀ + 2 P₁) / 3, Q₂ = (2 P₁ + P₂) / 3.
        let quadratic = [
            (Vec3::new(tube, tube, 0.0), 1.0),
            (Vec3::new(tube, tube, -tube) * corner, corner),
            (Vec3::new(0.0, 0.0, -tube), 1.0),
        ];
        let between = |a: (Vec3, f64), b: (Vec3, f64)| ((a.0 + b.0 * 2.0) * (1.0 / 3.0), (a.1 + b.1 * 2.0) / 3.0);
        let mut lines = vec![vec![
            quadratic[0],
            between(quadratic[0], quadratic[1]),
            between(quadratic[2], quadratic[1]),
            quadratic[2],
        ]];
        let mut knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        for &u in extra {
            crate::insert_knot(3, &mut knots, &mut lines, u);
        }
        let (points, weights): (Vec<Vec3>, Vec<f64>) = lines[0].iter().map(|&(p, w)| (p * (1.0 / w), w)).unzip();
        let knots = Arc::new(crate::KnotVector::new(3, knots, false).expect("clamped knots"));
        Curve::Nurbs(Arc::new(Nurbs::new(knots, points, weights).expect("a regular arc")))
    }

    /// The blend of r = `r` between two tubes of radius `tube` in a T along `edge`, a quarter of their ellipse
    /// ([`quarter_ellipse_with_knots`]), which runs out at its end 1, where the tubes touch.
    fn tubes_in_a_t_along(tube: f64, edge: Curve, r: f64) -> BlendSurface {
        let frame = |z: Vec3| Frame::new(Vec3::ZERO, z, z.any_perpendicular()).expect("an axis");
        let along_x = Surface::Cylinder(Cylinder::new(frame(Vec3::new(1.0, 0.0, 0.0)), tube));
        let along_y = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 1.0, 0.0)), tube));
        let start = (0.5, seeds(&along_y, &along_x, &edge, 0.5));
        let last = seeds(&along_y, &along_x, &edge, 1.0);
        BlendSurface::new(
            BlendSupport::Surface(along_y, NormalSide::Positive),
            BlendSupport::Surface(along_x, NormalSide::Positive),
            circular(Law::Constant(r)),
            edge,
            0.0,
            1.0,
            BlendStart::RunOuts(BlendRunOuts {
                start,
                ends: [None, Some(last)],
            }),
        )
        .expect("a ball fits along the whole edge")
    }

    #[test]
    fn a_fit_that_runs_out_keeps_its_circles_where_the_breaks_of_the_edge_crowd_at_the_end() {
        // Breaks of the edge down to 4⁻¹² before the run-out at 1, as a trace refines towards the tangent point of its
        // supports. With the rate at the end from cross sections beside it within the last of them, where the system
        // resolves no rate, the fit did not converge at all; now its circles keep their radius and their plane follows
        // that of the same edge without the breaks. Both are measured beside the band, where only the motion of the
        // circle, not the band, decides them, and the band is what the fit is measured against near a run-out.
        let (tube, r) = (7.25, 10.0);
        let crowded: Vec<f64> = std::iter::successors(Some(0.25), |d| Some(d * 0.25))
            .take(12)
            .map(|d| 1.0 - d)
            .collect();
        let plain = tubes_in_a_t_along(tube, quarter_ellipse_with_knots(tube, &[]), r);
        let refined = tubes_in_a_t_along(tube, quarter_ellipse_with_knots(tube, &crowded), r);
        for d in std::iter::successors(Some(0.1), |d| Some(d * 0.1)).take(9) {
            let u = 1.0 - d;
            let (a, b) = (plain.circle(u), refined.circle(u));
            for c in [a, b] {
                assert!(
                    (c.x.length() - r).abs() < LINEAR_RESOLUTION,
                    "|X| = r at {u}: {}",
                    c.x.length()
                );
                assert!(
                    (c.y.length() - r).abs() < LINEAR_RESOLUTION,
                    "|Y| = r at {u}: {}",
                    c.y.length()
                );
            }
            // A thousandth: the planes turned freely by tens of degrees before.
            let axis = |c: SectionCircle| c.x.cross(c.y).normalized().expect("a circle");
            let turn = axis(a).cross(axis(b)).length();
            assert!(turn < 1e-3, "the planes of both circles at {u} agree: {turn}");
        }
    }

    #[test]
    fn the_second_order_of_a_blend_is_bounded_over_a_range() {
        // The T of two tubes: the circles move and turn along the ellipse; the bounds hold |S_uu| and |S_uuv| at
        // samples over the turn.
        let b = tubes_in_a_t(7.25, 10.0);
        let (t0, t1) = b.range();
        let (u0, u1) = (t0 + (t1 - t0) * 0.25, t0 + (t1 - t0) * 0.5);
        let (along, turning) = b.acceleration_bounds(u0, u1);
        assert!(along.is_finite() && turning.is_finite() && along > 0.0);
        for i in 0..=16 {
            for j in 0..16 {
                let (u, v) = (u0 + (u1 - u0) * f64::from(i) / 16.0, TAU * f64::from(j) / 16.0);
                let d = b.derivatives(u, v, 3);
                let (suu, suuv) = (d.at(2, 0).length(), d.at(2, 1).length());
                assert!(suu <= along * (1.0 + 1e-9), "|S_uu| {suu} at ({u}, {v}) within {along}");
                assert!(
                    suuv <= turning * (1.0 + 1e-9),
                    "|S_uuv| {suuv} at ({u}, {v}) within {turning}"
                );
            }
        }
    }

    #[test]
    fn the_turn_of_the_tangents_of_a_blend_is_bounded_over_a_range_and_vanishes_along_a_straight_edge() {
        // The T of two tubes: the circles turn along the ellipse, and the bound holds |S_uv| at samples over the turn.
        let b = tubes_in_a_t(7.25, 10.0);
        let (t0, t1) = b.range();
        let (u0, u1) = (t0 + (t1 - t0) * 0.25, t0 + (t1 - t0) * 0.5);
        let bound = b.turn_rate_bound(u0, u1);
        assert!(bound.is_finite() && bound > 0.0);
        for i in 0..=16 {
            for j in 0..16 {
                let (u, v) = (u0 + (u1 - u0) * f64::from(i) / 16.0, TAU * f64::from(j) / 16.0);
                let suv = b.derivatives(u, v, 2).at(1, 1).length();
                assert!(suv <= bound * (1.0 + 1e-9), "|S_uv| {suv} at ({u}, {v}) within {bound}");
            }
        }
        // A straight round of constant radius: its circles do not turn.
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        let s = seeds(&front, &top, &edge, 0.0);
        let straight = BlendSurface::new(
            BlendSupport::Surface(front, NormalSide::Negative),
            BlendSupport::Surface(top, NormalSide::Negative),
            circular(Law::Constant(2.0)),
            edge,
            0.0,
            5.0,
            BlendStart::Edge(s),
        )
        .expect("a round along the edge");
        assert!(straight.turn_rate_bound(1.0, 4.0) < LINEAR_RESOLUTION);
    }

    #[test]
    fn the_edge_of_a_box_gives_the_cylinder_of_the_folded_blend() {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        let g = compare_with_folded(
            (&front, NormalSide::Negative),
            (&top, NormalSide::Negative),
            2.0,
            &edge,
            (0.0, 5.0),
            &[0.0, 1.3, 5.0, 7.5, -3.0],
        );
        let Surface::Blend(b) = &g.surface else {
            unreachable!("compared above")
        };
        check_tangent_to_supports(b, &[0.0, 2.5, 5.0]);
        assert_eq!(b.periods(), (None, Some(TAU)));
    }

    #[test]
    fn a_march_follows_the_ball_it_predicts_on_the_sheet_of_its_start() {
        // The rim of a cylinder: a step of 0.1 corrects the ball by far less than it moves it, so the solution follows.
        // A ball taken from elsewhere does not, nor the same ball a period off in the parameter of the mantle.
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let b = BlendSurface::new(
            BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(1.0)),
            rim.clone(),
            0.5,
            2.0,
            BlendStart::Edge(seeds(&mantle, &top, &rim, 0.5)),
        )
        .expect("a blend");
        let from = b.first().expect("the first cross section");
        let to = b.march(&from, 0.6, 0).expect("the next one");
        assert!(b.follows(&from, &to));
        let elsewhere = Solution {
            ball: to.ball + Vec3::new(0.0, 0.0, 10.0),
            ..to
        };
        assert!(!b.follows(&from, &elsewhere));
        let mut around = to;
        around.x[0] += TAU;
        assert!(!b.follows(&from, &around));
    }

    #[test]
    fn a_blend_on_a_periodic_edge_ends_after_going_once_around() {
        // The rim of a cylinder rounded over [0.5, 2]: ahead the blend reaches its start once around at 0.5 + 2π,
        // behind its end at 2 − 2π, and ends there instead of going on around.
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let b = BlendSurface::new(
            BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(1.0)),
            rim.clone(),
            0.5,
            2.0,
            BlendStart::Edge(seeds(&mantle, &top, &rim, 0.5)),
        )
        .expect("a cross section everywhere")
        .extended(-1e3, 1e3);
        let domain = b.domain(Box2::unbounded());
        assert_eq!(domain.range.min.x, 2.0 - TAU);
        assert_eq!(domain.range.max.x, 0.5 + TAU);
        assert_eq!(domain.limit(SurfaceSide::UMin), Some(DomainLimit::Loop));
        assert_eq!(domain.limit(SurfaceSide::UMax), Some(DomainLimit::Loop));
        let inside = b.domain(Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(3.0, 1.0)));
        assert_eq!(
            inside.limit(SurfaceSide::UMax),
            None,
            "a range within the turn has no end"
        );
    }

    /// The round of radius r of the meridian edge of a lemon torus (R = −300, r = 400 about z, poles at z = ±264.6)
    /// and the meridian plane y = 0, over the edge from v = −0.57 to 0.06 of the tube circle at u = 0: the chunk
    /// behind runs towards the lower pole at v = −0.7227, where the contact point on the torus turns fast about the
    /// axis to keep its distance r from the plane.
    fn lemon_round(r: f64) -> BlendSurface {
        let lemon = Surface::Torus(Torus::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            -300.0,
            400.0,
        ));
        let meridian = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(-300.0, 0.0, 0.0), -Vec3::Y, Vec3::X).expect("a frame"),
            400.0,
        ));
        BlendSurface::new(
            BlendSupport::Surface(lemon.clone(), NormalSide::Negative),
            BlendSupport::Surface(meridian.clone(), NormalSide::Negative),
            circular(Law::Constant(r)),
            edge.clone(),
            -0.57,
            0.06,
            BlendStart::Edge(seeds(&lemon, &meridian, &edge, -0.57)),
        )
        .expect("a cross section everywhere")
    }

    #[test]
    fn a_blend_marched_towards_the_pole_of_a_support_keeps_its_parameters_on_one_sheet() {
        // Without the sheet of the start, Newton found the torus u a period off near the pole at r = 2 and 11, and
        // the contact points the chunk behind carried lay 58 and 67 mm off; with it they lie within 10⁻⁴ mm at every
        // radius. A parameter a period off carries a contact point tens of millimetres away, far beyond the largest
        // local tolerance.
        for r in (1..=11).map(f64::from) {
            let lemon = lemon_round(r);
            let b = lemon.extended(
                lemon.definition.t0 - (lemon.definition.t1 - lemon.definition.t0) / 4.0,
                lemon.definition.t1,
            );
            let behind = b.data.fits.chunks.first().expect("the chunk behind the core");
            assert!(
                behind.contact_error[0] <= pm_numerics::MAX_LOCAL_TOL,
                "r = {r}: the contact points on the torus lie {} off",
                behind.contact_error[0]
            );
            let near_core = b.definition.t0 - (b.definition.t0 - behind.lo) / 16.0;
            let exact = b.section_at(near_core).expect("a cross section near the core");
            let carried = b.fitted(near_core, 0)[0].left;
            assert!(
                (exact.contacts[0].uv - carried).length() < pm_numerics::MAX_LOCAL_TOL,
                "r = {r}: the exact contact {:?} against the carried {carried:?}",
                exact.contacts[0].uv
            );
        }
    }

    #[test]
    fn a_cross_section_solved_from_a_start_a_period_off_lies_a_period_off() {
        // The special case of the sheet of the start: the same ball, its torus u a period from that of the start
        // on the sheet before.
        let b = lemon_round(2.0);
        let f = b.fitted(b.definition.t0, 0)[0];
        let s = b
            .solve(b.definition.t0, [f.left.x, f.left.y, f.right.x, f.right.y])
            .expect("the cross section at t0");
        for turns in [-1.0, 1.0, 3.0] {
            let mut start = s.x;
            start[0] += turns * TAU;
            let shifted = b.solve(b.definition.t0, start).expect("the same cross section");
            assert!(
                shifted.ball.dist(s.ball) < SECTION_MATCH,
                "{turns} turns: the same ball"
            );
            assert!(
                (shifted.x[0] - s.x[0] - turns * TAU).abs() < SECTION_MATCH,
                "{turns} turns: u {} against {}",
                shifted.x[0],
                s.x[0]
            );
        }
    }

    #[test]
    fn the_boxes_of_the_span_areas_are_those_of_each_area() {
        // Built once from the patches of each span, the boxes of the areas against the box of each area by itself.
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let b = BlendSurface::new(
            BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(1.0)),
            rim.clone(),
            0.0,
            2.0,
            BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
        )
        .expect("a cross section everywhere");
        for region in [
            Box2::new(Vec2::new(0.3, -3.0), Vec2::new(1.7, 0.5)),
            Box2::new(Vec2::new(1.0, -1.5), Vec2::new(1.0, 0.0)),
        ] {
            let (us, vs) = b.spans(region);
            let mut each = Vec::new();
            for w in us.windows(2) {
                for wv in vs.windows(2) {
                    each.push(b.bounding_box(Box2::new(Vec2::new(w[0], wv[0]), Vec2::new(w[1], wv[1]))));
                }
            }
            assert_eq!(b.span_boxes(region), each, "over {region:?}");
        }
    }

    #[test]
    fn the_pieces_of_a_line_of_constant_v_are_the_line() {
        // The special case against the general one: the Bézier pieces against the evaluation of the surface, for a
        // placed blend.
        let placed = growing().transformed(&motion());
        let Surface::Blend(placed) = &placed else {
            unreachable!("a transformed blend stays a blend")
        };
        for s in [placed.as_ref(), &growing(), &rim_round()] {
            let (t0, t1) = s.range();
            let (u0, u1) = (t0 + 0.13 * (t1 - t0), t0 + 0.77 * (t1 - t0));
            for v in [-0.4, 0.3, 1.1] {
                let pieces = s.line_pieces(v, u0, u1);
                assert_eq!((pieces[0].0, pieces[pieces.len() - 1].1), (u0, u1));
                for (a, b, points) in pieces {
                    for i in 0..=8 {
                        let t = f64::from(i) / 8.0;
                        let (p, _) = pm_numerics::bernstein_value_and_slope(&points, t);
                        let u = a + (b - a) * t;
                        assert!(p.dist(s.eval(u, v)) < 1e-9, "({u}, {v})");
                    }
                }
            }
        }
    }

    #[test]
    fn the_pieces_of_a_cross_section_are_the_circle_at_their_places() {
        // The special case against the general one: the rational pieces at their parameters against the evaluation of
        // the surface at the place they give, over a range across quarters, for a placed blend.
        let placed = rim_round().transformed(&motion());
        let Surface::Blend(placed) = &placed else {
            unreachable!("a transformed blend stays a blend")
        };
        for s in [placed.as_ref(), &growing()] {
            let (t0, t1) = s.range();
            let u = t0 + 0.4 * (t1 - t0);
            let pieces = s.cross_pieces(u, -2.0, 1.0);
            assert_eq!((pieces[0].range().0, pieces[pieces.len() - 1].range().1), (-2.0, 1.0));
            for piece in pieces {
                let (a, b) = piece.range();
                assert_eq!((piece.place(0.0), piece.place(1.0)), (a, b));
                for i in 0..=8 {
                    let t = f64::from(i) / 8.0;
                    let homogeneous: Vec<Vec3> = piece.points.iter().zip(piece.weights).map(|(&p, w)| p * w).collect();
                    let (h, _) = pm_numerics::bernstein_value_and_slope(&homogeneous, t);
                    let (w, _) = pm_numerics::bernstein_value_and_slope(&piece.weights, t);
                    let v = piece.place(t);
                    assert!(a - 1e-12 <= v && v <= b + 1e-12, "{v} in [{a}, {b}]");
                    assert!((h * (1.0 / w)).dist(s.eval(u, v)) < 1e-9, "({u}, {v})");
                }
            }
        }
    }

    #[test]
    fn a_cross_section_has_the_higher_derivative_bounds_of_the_span_that_holds_it() {
        // The special case against the general one: a range of u without width against the span around it.
        let s = growing();
        let (t0, t1) = s.range();
        let u = t0 + 0.37 * (t1 - t0);
        let (a, b) = s.span_around(u);
        let point = s
            .higher_derivative_bounds(Box2::new(Vec2::new(u, -1.0), Vec2::new(u, 1.0)))
            .expect("bounds of a cross section");
        let span = s
            .higher_derivative_bounds(Box2::new(Vec2::new(a, -1.0), Vec2::new(b, 1.0)))
            .expect("bounds of its span");
        assert_eq!(point, span);
        assert!(a <= u && u < b, "{u} in [{a}, {b}]");
    }

    #[test]
    fn the_enclosures_of_a_region_of_several_spans_are_kept_and_hold_the_surface() {
        // The special case against the general one: the kept enclosures against those of a surface that has kept
        // none, and against the surface itself at samples; a placed surface keeps its own.
        let s = growing();
        let (t0, t1) = s.range();
        let fresh = || growing();
        for region in [
            Box2::new(Vec2::new(t0, -PI), Vec2::new(t1, PI)),
            Box2::new(Vec2::new(t0 + 0.1, -0.4), Vec2::new(t1 - 0.3, 1.2)),
        ] {
            let (us, _) = s.spans(region);
            assert!(us.len() > 2, "a region of several spans: {us:?}");
            let (cone, space, bounds) = (
                s.normal_cone(region),
                s.bounding_box(region),
                s.derivative_bounds(region),
            );
            assert_eq!(s.normal_cone(region), cone);
            assert_eq!(s.bounding_box(region), space);
            assert_eq!(s.derivative_bounds(region), bounds);
            let other = fresh();
            assert_eq!(other.normal_cone(region), cone);
            assert_eq!(other.bounding_box(region), space);
            assert_eq!(other.derivative_bounds(region), bounds);
            for i in 0..=8 {
                for j in 0..=8 {
                    let u = region.min.x + (region.max.x - region.min.x) * f64::from(i) / 8.0;
                    let v = region.min.y + (region.max.y - region.min.y) * f64::from(j) / 8.0;
                    assert!(space.expanded(1e-9).contains(s.eval(u, v)), "({u}, {v})");
                    assert!(cone.is_all() || cone.contains(s.normal(u, v)), "({u}, {v})");
                }
            }
            let Surface::Blend(placed) = s.transformed(&motion()) else {
                unreachable!("a transformed blend stays a blend")
            };
            let moved = placed.normal_cone(region);
            assert!(moved.is_all() || moved.contains(placed.normal(region.min.x, region.min.y)));
            assert_eq!(moved.is_all(), cone.is_all());
        }
    }

    /// How far the bounds over a region a rounding wider than its knots may lie from those over the knots, relative:
    /// the bound of a patch is its differences over its width, and the width grows by the parameter resolution (10⁻¹²
    /// relative) while the hull of its span stays; a thousandfold of that for the rounding of the subdivision.
    const SLIVER_WIDTH_CHANGE: f64 = 1e-9;

    #[test]
    fn a_region_a_rounding_beside_a_knot_has_no_sliver_span_and_a_finite_bound() {
        // A region in u from a rounding below a knot of the fit (as the box of a contact curve reaches beyond the
        // knot it begins at) to a rounding above another: the same inner spans and, within the rounding of the width,
        // the same bounds as the region from knot to knot, the general case.
        let b = rim_round();
        let knots = b.knots(0.0, 2.0);
        assert!(knots.len() > 3, "{knots:?}");
        let (k0, k1) = (knots[1], knots[knots.len() - 2]);
        let exact = Box2::new(Vec2::new(k0, -1.5), Vec2::new(k1, -0.5));
        let (lo, hi) = (
            k0 - parameter_resolution_at(k0) / 2.0,
            k1 + parameter_resolution_at(k1) / 2.0,
        );
        let rounded = Box2::new(Vec2::new(lo, -1.5), Vec2::new(hi, -0.5));
        let (us, _) = b.spans(rounded);
        let (inner, _) = b.spans(exact);
        assert_eq!((us[0], us[us.len() - 1]), (lo, hi));
        assert_eq!(
            us[1..us.len() - 1],
            inner[1..inner.len() - 1],
            "{us:?} against {inner:?}"
        );
        let bound = b.derivative_bounds(rounded).expect("a bound");
        let general = b.derivative_bounds(exact).expect("a bound");
        assert!(bound.x.is_finite() && bound.y.is_finite(), "{bound:?}");
        assert!(
            (bound - general).length() <= SLIVER_WIDTH_CHANGE * general.length(),
            "{bound:?} against {general:?}"
        );
    }

    #[test]
    fn the_box_of_a_cross_curve_holds_its_points() {
        // A region of no width in u, the cross curve at u = 1, bounded like any other region.
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let b = BlendSurface::new(
            BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(1.0)),
            rim.clone(),
            0.0,
            2.0,
            BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
        )
        .expect("a cross section everywhere");
        let region = Box2::new(Vec2::new(1.0, -1.5), Vec2::new(1.0, 0.0));
        let bounds = b.bounding_box(region);
        assert!(!bounds.is_empty(), "the box of a cross curve");
        for k in 0..=10 {
            let p = b.eval(1.0, -1.5 * f64::from(k) / 10.0);
            assert!(bounds.distance_to(p) < SECTION_MATCH, "{p:?} in {bounds:?}");
        }
        assert!(
            bounds.diagonal()
                < b.bounding_box(Box2::new(Vec2::new(0.5, -1.5), Vec2::new(1.5, 0.0)))
                    .diagonal()
        );
    }

    #[test]
    fn the_nearest_known_solution_is_that_of_a_walk_over_all() {
        let at = |u: f64| Solution {
            u,
            x: [0.0; 4],
            rate: [0.0; 4],
            ball: Vec3::ZERO,
            ball_rate: Vec3::ZERO,
            radius: 1.0,
            radius_rate: 0.0,
            radius_accel: 0.0,
            contacts: [Vec3::ZERO; 2],
            contact_rates: [Vec3::ZERO; 2],
        };
        // Negative and positive parameters, and places halfway between two, where both are equally near.
        let us = [-4.0, -2.0, -1.0, -0.0, 0.5, 1.0, 3.0, 3.0 + 1e-12];
        let known: BTreeMap<i64, Solution> = us.iter().map(|&u| (total_order_key(u), at(u))).collect();
        let by_bits: BTreeMap<u64, Solution> = us.iter().map(|&u| (u.to_bits(), at(u))).collect();
        for u in [-5.0, -3.0, -1.5, -0.5, -1e-9, 0.25, 0.75, 2.0, 3.0 + 5e-13, 3.5, 9.0] {
            let walk = by_bits
                .values()
                .min_by(|a, b| (a.u - u).abs().total_cmp(&(b.u - u).abs()))
                .expect("not empty");
            assert_eq!(nearest_solution(&known, u).u.to_bits(), walk.u.to_bits(), "at {u}");
        }
    }

    #[test]
    fn the_box_of_a_line_of_constant_v_holds_its_points() {
        // A region of no width in v, the line along the blend at v = -0.5: bounded like any other region, also among
        // the boxes of the span areas.
        let b = growing();
        let region = Box2::new(Vec2::new(2.0, -0.5), Vec2::new(8.0, -0.5));
        let bounds = b.bounding_box(region);
        assert!(!bounds.is_empty(), "the box of a line of constant v");
        let areas = b.span_boxes(region);
        let (us, _) = b.spans(region);
        assert_eq!(areas.len(), us.len() - 1);
        for k in 0..=20 {
            let p = b.eval(2.0 + 6.0 * f64::from(k) / 20.0, -0.5);
            assert!(bounds.distance_to(p) < SECTION_MATCH, "{p:?} in {bounds:?}");
            assert!(
                areas.iter().any(|a| a.distance_to(p) < SECTION_MATCH),
                "{p:?} in an area"
            );
        }
    }

    #[test]
    fn a_blend_started_at_a_known_cross_section_is_that_started_at_the_edge() {
        // The rim of a cylinder rounded: started at the edge, and again at its cross section at either end of the
        // range, solved there with the full radius, where the edge need not lie on the supports.
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let (t0, t1) = (0.5, 2.0);
        let left = BlendSupport::Surface(mantle.clone(), NormalSide::Negative);
        let right = BlendSupport::Surface(top.clone(), NormalSide::Negative);
        let section = circular(Law::Constant(1.0));
        let blend =
            |start| match BlendSurface::new(left.clone(), right.clone(), section.clone(), rim.clone(), t0, t1, start) {
                Ok(b) => b.extended(t0, 2.6),
                Err(e) => panic!("a cross section everywhere, got {e:?}"),
            };
        let edge = blend(BlendStart::Edge(seeds(&mantle, &top, &rim, t0)));
        for u in [t0, t1] {
            let known = edge.section_at(u).expect("a cross section");
            let at = blend(BlendStart::Section(u, known.contacts.map(|c| c.uv)));
            for w in [t0, 1.1, t1, 2.6] {
                let (a, b) = (edge.section_at(w).expect("built"), at.section_at(w).expect("built"));
                assert!(a.ball.dist(b.ball) < SECTION_MATCH, "the centre at {w} from {u}");
                for v in [-1.0, -0.5, 0.0] {
                    assert!(
                        edge.eval(w, v).dist(at.eval(w, v)) < FIT_MATCH,
                        "the surface at ({w}, {v}) from {u}"
                    );
                }
            }
        }
    }

    /// The corner round and the hole of a part whose blend failed: a cylinder of radius 20 along the x axis, its
    /// material inside, and a cylinder of radius 37.071 tilted by 37.8° about the y axis, its material outside, which
    /// cuts deep into the round. The edge is the curve where they meet, seeded at its point on the top of the round.
    fn round_and_hole() -> (Surface, Surface, Curve) {
        let round_axis = Vec3::new(0.0, 39.398_581_645, 42.221_532_227);
        let round = Surface::Cylinder(Cylinder::new(
            Frame::new(round_axis, -Vec3::X, Vec3::Z).expect("a frame"),
            ROUND_RADIUS,
        ));
        let axis = Vec3::new(-0.612_823_886_9, 0.0, 0.790_219_516_1);
        let frame = Frame::new(
            Vec3::new(171.723_328_253, 18.644_913_367, -71.998_924_902),
            axis,
            -Vec3::Y,
        )
        .expect("a frame");
        let hole = Surface::Cylinder(Cylinder::new(frame, HOLE_RADIUS));
        // The generator of the hole at the angle θ has no part along y, the axis of the round runs along x: it meets
        // the top of the round where z − z₀ = √(r² − (y − y₀)²). θ runs from that of the seed, and the parameter of the
        // edge is θ scaled to about the arc length, with the edge running along the normal of the round across that of
        // the hole, as the trace of the intersection runs.
        // The point and its derivative by t, in closed form: q the point of the generator on the circle of the hole at
        // the end of its frame, s how far along the axis it meets the top of the round.
        let at = |t: f64| -> (Vec3, Vec3) {
            let (sin, cos) = sin_cos(HOLE_RIM_SEED_ANGLE + t * HOLE_RIM_ANGLE_PER_LENGTH);
            let q = frame.origin() + (frame.x() * cos + frame.y() * sin) * HOLE_RADIUS;
            let dq = (frame.y() * cos - frame.x() * sin) * (HOLE_RADIUS * HOLE_RIM_ANGLE_PER_LENGTH);
            let dy = q.y - round_axis.y;
            let height = sqrt(ROUND_RADIUS * ROUND_RADIUS - dy * dy);
            let (z, dz) = (round_axis.z + height, -dy * dq.y / height);
            let along = frame.z();
            (q + along * ((z - q.z) / along.z), dq + along * ((dz - dq.z) / along.z))
        };
        // The quintic spline C3 through the points and their derivatives at nodes every half a millimetre: its error,
        // O(h⁶), lies far below the accuracy of the fits of the blend.
        let nodes = ((HOLE_RIM_REACH.1 - HOLE_RIM_REACH.0) / HOLE_RIM_NODE_SPACING).round() as usize;
        let ts: Vec<f64> = (0..=nodes)
            .map(|k| HOLE_RIM_REACH.0 + (HOLE_RIM_REACH.1 - HOLE_RIM_REACH.0) * k as f64 / nodes as f64)
            .collect();
        let (values, rates): (Vec<Vec3>, Vec<Vec3>) = ts.iter().map(|&t| at(t)).unzip();
        let (pieces, _) =
            crate::pieces::Pieces::interpolating(&ts, &values, &rates, crate::pieces::SplineEnds::Open([None, None]))
                .expect("well spaced");
        let bezier: Vec<_> = (0..nodes).map(|i| pieces.bezier(i)).collect();
        let edge = crate::NurbsCurve::from_c2_quintics(&ts, &bezier, None).expect("the edge is regular");
        (round, hole, Curve::Nurbs(Arc::new(edge)))
    }

    /// The radius of the round of [`round_and_hole`].
    const ROUND_RADIUS: f64 = 20.0;

    /// The radius of the hole of [`round_and_hole`].
    const HOLE_RADIUS: f64 = 37.071_018_924;

    /// The angle of the generator of the hole of [`round_and_hole`] through the seed of its edge on the top of the
    /// round, near (106.564, 39.330, 62.221).
    const HOLE_RIM_SEED_ANGLE: f64 = 2.162_766_630_510_821;

    /// How far the angle of the generator turns per unit of the parameter of the edge of [`round_and_hole`]: over the
    /// first 44 mm of the edge it turns by 1.08312, measured along it, so that the parameter is about the arc length.
    const HOLE_RIM_ANGLE_PER_LENGTH: f64 = 1.083_12 / 44.0;

    /// The range of the edge of [`round_and_hole`]: the range [0, 44] of its blends with room at both ends.
    const HOLE_RIM_REACH: (f64, f64) = (-4.0, 48.0);

    /// The spacing of the nodes of the edge of [`round_and_hole`], in its parameter.
    const HOLE_RIM_NODE_SPACING: f64 = 0.5;

    #[test]
    fn a_blend_started_at_the_upper_end_of_a_long_range_is_that_started_at_the_lower_end() {
        // The round of radius 1 along the rim of the hole of `round_and_hole`, started at its cross section at the
        // upper end of a long range. The fit asks its places from the lower end on; a single march from the start
        // reached them only by extrapolating the cross section across the whole range, Newton converged there to a
        // ball that touches the cylinders elsewhere, and the fit failed. Marched down the spans of the edge first, the
        // blend has the cross sections and the surface of the blend started at the lower end.
        let (round, hole, edge) = round_and_hole();
        let (t0, t1) = (0.0, 44.0);
        let left = BlendSupport::Surface(round.clone(), NormalSide::Negative);
        let right = BlendSupport::Surface(hole.clone(), NormalSide::Positive);
        let blend = |start| match BlendSurface::new(
            left.clone(),
            right.clone(),
            circular(Law::Constant(1.0)),
            edge.clone(),
            t0,
            t1,
            start,
        ) {
            Ok(b) => b,
            Err(e) => panic!("a cross section everywhere, got {e:?}"),
        };
        let lower = blend(BlendStart::Edge(seeds(&round, &hole, &edge, t0)));
        let known = lower.section_at(t1).expect("a cross section");
        let upper = blend(BlendStart::Section(t1, known.contacts.map(|c| c.uv)));
        for w in [t0, 5.0, 13.0, 22.0, 37.0, t1] {
            let (a, b) = (lower.section_at(w).expect("built"), upper.section_at(w).expect("built"));
            assert!(a.ball.dist(b.ball) < SECTION_MATCH, "the centre at {w}");
            for v in [-1.0, -0.5, 0.0] {
                assert!(
                    lower.eval(w, v).dist(upper.eval(w, v)) < FIT_MATCH,
                    "the surface at ({w}, {v})"
                );
            }
        }
    }

    #[test]
    fn the_rim_of_a_cylinder_gives_the_torus_of_the_folded_blend() {
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            5.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
            5.0,
        ));
        let g = compare_with_folded(
            (&mantle, NormalSide::Negative),
            (&top, NormalSide::Negative),
            1.5,
            &rim,
            (0.0, 2.0 * PI),
            &[0.0, 1.0, 3.0, 2.0 * PI, 7.0, -1.0],
        );
        let Surface::Blend(b) = &g.surface else {
            unreachable!("compared above")
        };
        assert!(b.is_closed());
        assert_eq!(b.periods(), (Some(2.0 * PI), Some(TAU)));
        check_tangent_to_supports(b, &[0.5, 4.0]);
    }

    #[test]
    fn a_parameter_beside_the_seam_of_a_closed_edge_is_reduced_into_its_range() {
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            5.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
            5.0,
        ));
        let g = compare_with_folded(
            (&mantle, NormalSide::Negative),
            (&top, NormalSide::Negative),
            1.5,
            &rim,
            (0.0, 2.0 * PI),
            &[0.0, 3.0],
        );
        let Surface::Blend(b) = &g.surface else {
            unreachable!("compared above")
        };
        let period = b.definition.t1 - b.definition.t0;
        for u in [
            b.definition.t0 - f64::EPSILON,
            b.definition.t0 - period,
            b.definition.t1 + period,
            b.definition.t0 + 3.0 * period,
            1.0 - 2.0 * period,
        ] {
            let (_, reduced) = b.chunk_at(u);
            assert!(
                b.definition.t0 <= reduced && reduced < b.definition.t1,
                "{u} reduced to {reduced} outside [{}, {})",
                b.definition.t0,
                b.definition.t1
            );
        }
    }

    #[test]
    fn the_quintic_on_a_support_is_the_curve_the_fit_of_the_sections_carries() {
        let mut blends = moving_blends();
        blends.push((closed_rim(), Vec::new()));
        for (b, _) in blends {
            let (t0, t1) = b.range();
            let third = (t1 - t0) / 3.0;
            let b = b.extended(t0, t1 + third);
            // Off the knots and, on an open edge, beyond its end into the next chunks of the fit.
            let reach = if b.is_closed() { t1 } else { t1 + third };
            for (u0, u1) in [(t0, t1), (t0 + third, t1 - third), (t0 + third, reach)] {
                for side in [SupportSide::Left, SupportSide::Right] {
                    let curve = b.contact_quintic(side, u0, u1).expect("a regular curve");
                    let carried = |u: f64| b.carried_contact(&b.fitted(u, 0)[0], side.index()).0.uv;
                    let general = b
                        .support_surface(side.index())
                        .fit_pcurve(b.knots(u0, u1), None, |u| Ok(carried(u)));
                    let (general, _) = general.expect("a fit through the same points");
                    for k in 0..=64 {
                        let u = u0 + (u1 - u0) * f64::from(k) / 64.0;
                        let on = PCurveEval::eval(&curve, u);
                        assert!((on - carried(u)).length() < 1e-9, "{on:?} at {u} off the pieces");
                        let (p, q) = (
                            b.support_surface(side.index()).eval(on.x, on.y),
                            PCurveEval::eval(&general, u),
                        );
                        let fitted = b.support_surface(side.index()).eval(q.x, q.y);
                        assert!(
                            p.dist(fitted) <= 2.0 * pm_numerics::FIT_ACCURACY,
                            "against the fit at {u}"
                        );
                    }
                    let (lo, hi) = (u0 + (u1 - u0) / 7.0, u0 + (u1 - u0) / 2.0);
                    let bounds = PCurveEval::bounding_box(&curve, lo, hi);
                    assert!(bounds.contains(PCurveEval::eval(&curve, (lo + hi) / 2.0)));
                }
            }
        }
    }

    #[test]
    fn a_closed_edge_has_a_closed_quintic_and_a_support_curve_has_none() {
        let b = closed_rim();
        let (t0, t1) = b.range();
        let period = t1 - t0;
        for u0 in [t0, t0 + period / 3.0] {
            for side in [SupportSide::Left, SupportSide::Right] {
                let curve = b.contact_quintic(side, u0, u0 + period).expect("a regular curve");
                let winding = b.chunk_at(u0).0.winding;
                let turn = if side == SupportSide::Left {
                    winding.left
                } else {
                    winding.right
                };
                assert_eq!(curve.repeat(), Some(period));
                assert_eq!(curve.repeat_shift(), Some(turn));
            }
        }
    }

    #[test]
    fn the_contact_curves_around_a_closed_edge_are_periodic() {
        // The procedural round of the rim of a cylinder over the whole turn: on the blend each contact curve winds
        // once along u, the period of the blend surface, and closes there; on the mantle it winds with the turn, on
        // the top it is closed. Over part of the turn the curves are clamped and do not repeat.
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            5.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
            5.0,
        ));
        let g = compare_with_folded(
            (&mantle, NormalSide::Negative),
            (&top, NormalSide::Negative),
            1.5,
            &rim,
            (0.0, 2.0 * PI),
            &[0.0, 3.0],
        );
        let Surface::Blend(b) = &g.surface else {
            unreachable!("compared above")
        };
        let period = 2.0 * PI;
        for side in [SupportSide::Left, SupportSide::Right] {
            let c = g.contact(side, 0.0, period).expect("fits");
            assert_eq!(c.curve.period(), Some(period), "closed in space");
            assert_eq!(c.on_blend.repeat_shift(), Some(Vec2::new(period, 0.0)));
            let shift = c.on_support.repeat_shift().expect("periodic on the support");
            assert_eq!(c.on_support.repeat(), Some(period));
            let support = b.support(side).surface();
            for t in [0.0, 1.3, 4.0, 6.0] {
                let p = c.curve.eval(t);
                assert!(
                    c.curve.eval(t + period).dist(p) < 1e-12,
                    "the same point a period on at {t}"
                );
                assert!(((c.on_support.eval(t + period) - c.on_support.eval(t)) - shift).length() < 1e-12);
                let on = c.on_support.eval(t + period);
                assert!(
                    support.eval(on.x, on.y).dist(p) < FIT_MATCH,
                    "on the support a period on at {t}"
                );
            }
            let part = g.contact(side, 0.0, 3.0).expect("fits");
            assert_eq!(part.curve.period(), None);
            assert_eq!(part.curve.repeat(), None);
        }
    }

    #[test]
    fn a_torus_barely_off_its_axis_matches_the_folded_one() {
        // The rim of a boss of radius 2 rounded with 1.9: the torus of the folded blend has the major radius 0.1, a
        // twentieth of the radius off the sphere that a radius of 2 would give.
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            2.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
            2.0,
        ));
        compare_with_folded(
            (&mantle, NormalSide::Negative),
            (&top, NormalSide::Negative),
            1.9,
            &rim,
            (0.0, 2.0 * PI),
            &[0.0, 2.0],
        );
    }

    #[test]
    fn a_radius_too_large_for_a_circle_has_no_section() {
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            2.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
            2.0,
        ));
        let result = BlendSurface::new(
            BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(3.0)),
            rim.clone(),
            0.0,
            2.0 * PI,
            BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
        );
        assert_eq!(result.err(), Some(BlendSurfaceError::NoSection(0.0)));
    }

    /// The blend of the box edge with the radius growing linearly from 1 to 3 over the edge of length 10.
    pub(super) fn growing() -> BlendSurface {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        let law = Law::linear(vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 }]);
        BlendSurface::new(
            BlendSupport::Surface(front.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(law),
            edge.clone(),
            0.0,
            10.0,
            BlendStart::Edge(seeds(&front, &top, &edge, 0.0)),
        )
        .expect("a growing radius fits")
    }

    /// The round of radius 1 of the rim of radius 5 of a cylinder over the first two radians, not folded: a fit of
    /// several knots in u.
    pub(super) fn rim_round() -> BlendSurface {
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        BlendSurface::new(
            BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(1.0)),
            rim.clone(),
            0.0,
            2.0,
            BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
        )
        .expect("a cross section everywhere")
    }

    /// The round of radius 1 of the rim of radius 5 of a cylinder over the whole turn: a closed edge, whose blend
    /// repeats in u with the period 2π.
    pub(super) fn closed_rim() -> BlendSurface {
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        BlendSurface::new(
            BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(1.0)),
            rim.clone(),
            0.0,
            2.0 * PI,
            BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
        )
        .expect("a cross section everywhere")
    }

    /// The round of radius 2 of the edge x in [0, 10] of a box (front y = 0, top z = 10), not folded.
    pub(super) fn box_round() -> BlendSurface {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        BlendSurface::new(
            BlendSupport::Surface(front.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(2.0)),
            edge.clone(),
            0.0,
            10.0,
            BlendStart::Edge(seeds(&front, &top, &edge, 0.0)),
        )
        .expect("a cross section everywhere")
    }

    #[test]
    fn a_blend_is_approximated_within_its_bounds_and_its_bounds_hold_its_derivatives() {
        for b in [rim_round(), growing()] {
            let (t0, t1) = b.range();
            let middle = (t0 + t1) / 2.0;
            let width = (t1 - t0) / 64.0;
            let within = Box2::new(Vec2::new(middle, -0.6), Vec2::new(middle + width, 0.6));
            check_higher_derivative_bounds(&b, within);
            check_higher_derivative_bounds(&b, Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 1.0)));
            let s = Surface::Blend(Arc::new(b));
            let mut before = check_approximation(&s, within).deviation.position.value();
            for k in 1..=3 {
                let half = width / f64::from(1 << k);
                let r = Box2::new(
                    Vec2::new(middle, -0.6 / f64::from(1 << k)),
                    Vec2::new(middle + half, 0.6 / f64::from(1 << k)),
                );
                let now = check_approximation(&s, r).deviation.position.value();
                assert!(before / now >= 7.9, "the bound fell by {} per halving", before / now);
                before = now;
            }
            // Over the whole edge, across the spans of the fit: coarse, but certified.
            check_approximation(&s, Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 1.0)));
        }
    }

    /// How many fits and exact cross sections `f` makes, from the counters of the trace.
    fn solves_of<T>(f: impl FnOnce() -> T) -> (T, [u64; 2]) {
        let (result, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, f);
        let counters = record.expect("recorded").counters;
        (
            result,
            [counters.get(Counter::Fits), counters.get(Counter::BlendSections)],
        )
    }

    #[test]
    fn a_blend_surface_does_not_grow() {
        let b = box_round();
        // Its data end with the window, [t0, t1]: the domain says so, and asking for it builds nothing.
        let (whole, solves) = solves_of(|| b.domain(Box2::unbounded()));
        assert_eq!(solves, [0, 0]);
        assert_eq!((whole.range.min.x, whole.range.max.x), (0.0, 10.0));
        assert_eq!(whole.limit(SurfaceSide::UMin), Some(DomainLimit::EndOfData));
        assert_eq!(whole.limit(SurfaceSide::UMax), Some(DomainLimit::EndOfData));
        // Evaluations, boxes, cones and bounds up to the ends of the window build no cross section and fit nothing.
        let region = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(10.0, 2.0));
        let (_, solves) = solves_of(|| {
            for u in [0.0, 3.3, 10.0] {
                b.derivatives(u, 0.4, 3);
            }
            b.bounding_box(region);
            b.normal_cone(region);
            b.higher_derivative_bounds(region);
            b.nearest(Vec3::new(5.0, 3.0, 9.0), region, LINEAR_RESOLUTION)
        });
        assert_eq!(solves, [0, 0]);
        // The same surface fresh and after evaluations elsewhere has the same bits.
        let wide = b.extended(-12.0, 22.0);
        let fresh = box_round().extended(-12.0, 22.0);
        let us = places_beyond();
        let far_first: Vec<_> = us.iter().rev().map(|&u| wide.derivatives(u, 0.3, 2)).collect();
        for (i, &u) in us.iter().enumerate() {
            let d = fresh.derivatives(u, 0.3, 2);
            let other = &far_first[us.len() - 1 - i];
            for (p, q) in [(0, 0), (1, 0), (0, 1), (2, 0), (1, 1), (0, 2)] {
                assert_eq!(d.at(p, q), other.at(p, q), "at u = {u}, derivative ({p}, {q})");
            }
        }
        // An extension that reaches out of the model space ends where the centre (u, 2, 8) leaves it, at u = ±5 · 10⁵,
        // found by bisection within a step of 2⁻ᴷ of the chunk, K the halvings of the march.
        let unbounded = b.extended(-1e6, 1e6);
        let whole = unbounded.domain(Box2::unbounded());
        assert_eq!(whole.limit(SurfaceSide::UMax), Some(DomainLimit::ModelExtent));
        assert_eq!(whole.limit(SurfaceSide::UMin), Some(DomainLimit::ModelExtent));
        let step = 1e6 / f64::from(1u32 << BLEND_MARCH_HALVINGS);
        for end in [whole.range.max.x, -whole.range.min.x] {
            assert!(
                end <= MODEL_EXTENT && end > MODEL_EXTENT - step,
                "ends within a step of the bisection before the extent of the model, got {end}"
            );
        }
    }

    #[test]
    fn a_cross_section_beyond_the_window_is_marched_as_its_extension_fits_it() {
        // Beyond an end of the window the exact cross section is marched from that end: the one the extension holds.
        let b = growing();
        let wide = b.extended(-2.0, 12.0);
        for u in [-2.0, 11.0, 12.0] {
            let (beyond, within) = (b.section_at(u).expect("marched"), wide.section_at(u).expect("fitted"));
            assert!(beyond.ball.dist(within.ball) < SECTION_MATCH, "the centre at {u}");
            for (p, q) in beyond.contacts.iter().zip(&within.contacts) {
                assert!(p.position.dist(q.position) < SECTION_MATCH, "a contact point at {u}");
            }
        }
        // Where the cross sections end, the radius 1 + u / 5 reaching 0 at u = −5, there is none.
        assert!(b.section_at(-6.0).is_err());
        let ended = b.extended(-6.0, 10.0);
        assert_eq!(
            ended.domain(Box2::unbounded()).limit(SurfaceSide::UMin),
            Some(DomainLimit::NoSection)
        );
        assert_eq!(ended.section_at(-5.5).err(), Some(BlendSurfaceError::NoSection(-5.5)));
    }

    #[test]
    fn a_search_on_a_blend_surface_is_held_at_the_ends_of_its_data() {
        let b = Surface::Blend(Arc::new(box_round()));
        let wide = Box2::new(Vec2::new(-5.0, -1.0), Vec2::new(15.0, 2.0));
        assert_eq!(
            b.held_at_ends(wide),
            Box2::new(Vec2::new(0.0, -1.0), Vec2::new(10.0, 2.0))
        );
        // A window inside the data has no end, yet its search is bounded by the ends of the data.
        let window = Box2::new(Vec2::new(2.0, -1.0), Vec2::new(8.0, 1.0));
        let bounds = b.bounds_within(window);
        assert_eq!((bounds.min.x, bounds.max.x), (0.0, 10.0));
        assert_eq!(bounds, b.search_bounds(Vec2::new(5.0, 0.0)).intersection(&bounds));
        // A closed edge repeats: nothing holds it.
        let ring = Surface::Blend(Arc::new(closed_rim()));
        assert_eq!(ring.held_at_ends(wide), wide);
    }

    #[test]
    #[should_panic(expected = "evaluated within its data")]
    fn evaluating_a_blend_surface_beyond_its_data_is_a_violated_precondition() {
        // Extended to 12, the data end with their first chunk beyond the range, at 12.5.
        box_round().extended(-2.0, 12.0).eval(12.6, 0.3);
    }

    /// The places of the curve on [`box_round`] that starts at the end u = 0 of its data running along it: u = 1 − cos
    /// t, v = 0.3 + 0.2·t over [0, 1], as the curve of a cliff edge on a blend whose data end where its edge ends and
    /// where the cliff meets the cross section there.
    fn along_the_end_of_the_data(t: f64) -> Vec2 {
        Vec2::new(1.0 - pm_numerics::cos(t), 0.3 + 0.2 * t)
    }

    #[test]
    fn a_curve_fitted_into_the_parameter_plane_of_a_blend_from_the_end_of_its_data_stays_in_them() {
        // The cubic fit through those places, unheld, starts 7.7·10⁻⁹ beyond u = 0, its first control point: the check
        // of a sheet evaluated the blend at such a place. Held, every control point lies in the data, so the curve
        // does, and it meets the accuracy measured on the held curve.
        let s = Surface::Blend(Arc::new(box_round()));
        let (lo, hi) = (0.0, 10.0);
        let (pcurve, error) = s
            .fit_pcurve(vec![0.0, 0.5, 1.0], None, |t| Ok(along_the_end_of_the_data(t)))
            .expect("a smooth curve fits");
        assert!(error <= pm_numerics::FIT_ACCURACY, "{error:e}");
        let PCurve::Nurbs2(fitted) = &pcurve else {
            panic!("a fit, got {pcurve:?}");
        };
        for p in fitted.points() {
            assert!(p.x >= lo && p.x <= hi, "a control point beyond the data: {p:?}");
        }
        for k in 0..=64 {
            let t = f64::from(k) / 64.0;
            let (f, e) = (pcurve.eval(t), along_the_end_of_the_data(t));
            assert!(f.x >= lo, "at {t} beyond the data: {f:?}");
            assert!(
                s.eval(f.x, f.y).dist(s.eval(e.x, e.y)) <= error + crate::FIT_TRUE_ACCURACY,
                "at {t}"
            );
        }
    }

    #[test]
    fn evaluating_a_blend_surface_within_the_resolution_of_its_window_is_at_its_end() {
        let b = box_round();
        let beside = 10.0 + parameter_resolution_at(10.0) / 2.0;
        assert_eq!(b.eval(beside, 0.3), b.eval(10.0, 0.3));
    }

    /// Whether the plane of the cross section at u is tilted against the plane perpendicular to the edge.
    fn tilted(b: &BlendSurface, u: f64) -> bool {
        let c = b.section_at(u).expect("a cross section");
        c.x.cross(c.y).normalized().expect("a circle").cross(Vec3::X).length() > 1e-3
    }

    #[test]
    fn a_growing_radius_tilts_the_cross_section_and_keeps_the_contact() {
        // Between two perpendicular planes the ball of radius r(u) = 1 + u / 5 has its centre at (u, r, 10 − r);
        // the cross section is the circle in which neighbouring balls meet, tilted against the edge, and the contact
        // points lie on it, on the planes, at distance r from the centre.
        let b = growing().extended(0.0, 12.0);
        for u in [0.0, 2.5, 7.0, 10.0, 12.0] {
            let r = 1.0 + u / 5.0;
            let c = b.section_at(u).expect("a cross section");
            assert!(c.ball.dist(Vec3::new(u, r, 10.0 - r)) < 1e-9, "the centre at {u}");
            for p in c.contacts {
                assert!(
                    (p.position.dist(c.ball) - r).abs() < 1e-9,
                    "the contact at distance r at {u}"
                );
                let on_circle = p.position - c.centre;
                assert!(
                    (on_circle.length() - c.x.length()).abs() < 1e-9,
                    "the contact on the circle at {u}"
                );
            }
            assert!(c.x.dot(c.y).abs() < 1e-9 && (c.x.length() - c.y.length()).abs() < 1e-12);
            assert!(
                c.x.length() < r,
                "the circle of a growing radius is smaller than the ball at {u}"
            );
        }
        assert!(tilted(&b, 5.0));
        check_tangent_to_supports(&b, &[1.0, 5.0, 9.0]);
    }

    #[test]
    fn the_contact_curves_lie_on_the_blend_and_on_the_supports() {
        let b = growing();
        for side in [SupportSide::Left, SupportSide::Right] {
            let (on_blend, on_support, deviation) = b.contact_pcurves(side, 0.0, 10.0).expect("fits");
            assert!(deviation <= 2.0 * pm_numerics::FIT_ACCURACY);
            let s = b.support(side).surface();
            for k in 0..=10 {
                let u = k as f64;
                let exact = b.contact(u, side).expect("a contact").position;
                let p = on_blend.eval(u);
                let q = on_support.eval(u);
                assert!(b.eval(p.x, p.y).dist(exact) < FIT_MATCH, "on the blend at {u}");
                assert!(s.eval(q.x, q.y).dist(exact) < FIT_MATCH, "on the support at {u}");
            }
        }
    }

    fn newton_solves(f: &dyn Fn()) -> u64 {
        let ((), record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, f);
        record.expect("recorded").counters.get(Counter::NewtonSolves)
    }

    #[test]
    fn both_exact_contact_curves_solve_each_exact_contact_point_once() {
        // The fit on the support alone solves an exact cross section per place; both curves together, whose fits ask
        // at the same places here, solve no more, though the deviation on the blend measures at them again.
        let b = growing().extended(-2.0, 12.0);
        for side in [SupportSide::Left, SupportSide::Right] {
            let s = b.support(side).surface();
            let alone = newton_solves(&|| {
                Nurbs::fit(
                    b.knots(-2.0, 12.0),
                    |u| b.contact(u, side).map(|c| c.uv).map_err(|_| SolveError::NotConverged),
                    |_, f: Vec2, e: Vec2| s.eval(f.x, f.y).dist(s.eval(e.x, e.y)),
                )
                .expect("fits");
            });
            let both = newton_solves(&|| {
                b.exact_contact_pcurves(side, -2.0, 12.0).expect("fits");
            });
            assert_eq!(both, alone, "{side:?}");
        }
    }

    #[test]
    fn the_carried_contact_curves_solve_no_cross_section() {
        let b = growing().extended(-2.0, 12.0);
        for side in [SupportSide::Left, SupportSide::Right] {
            b.contact_pcurves(side, -2.0, 12.0).expect("fits");
            assert!(
                b.carried_error(side, -2.0, 12.0) <= pm_numerics::FIT_ACCURACY,
                "{side:?}"
            );
            let solves = newton_solves(&|| {
                b.contact_pcurves(side, -2.0, 12.0).expect("fits");
            });
            assert_eq!(solves, 0, "{side:?}");
        }
    }

    #[test]
    fn the_carried_contact_curves_are_the_exact_ones_within_their_deviation() {
        // The special case, the curves through the contact points the fit of the cross sections carries, against the
        // general one through the exact contact points: on a growing radius, the rim of a hole and a box edge, over the
        // edge and beyond it, and closed around the rim of a cylinder; both against the exact contact points.
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            5.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
            5.0,
        ));
        let closed = BlendSurface::new(
            BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(1.5)),
            rim.clone(),
            0.0,
            2.0 * PI,
            BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
        )
        .expect("a section everywhere");
        let cases = [
            (growing().extended(-2.0, 12.0), -2.0, 12.0),
            (growing(), 1.0, 4.0),
            (rim_round(), 0.0, 2.0),
            (rim_round().extended(-0.5, 2.5), -0.5, 2.5),
            (box_round().extended(-3.0, 13.0), -3.0, 13.0),
            (closed, 0.0, 2.0 * PI),
        ];
        for (b, u0, u1) in &cases {
            let (u0, u1) = (*u0, *u1);
            for side in [SupportSide::Left, SupportSide::Right] {
                let s = b.support(side).surface();
                let (carried_blend, carried_support, carried) = b
                    .carried_contact_pcurves(side, u0, u1, b.carried_error(side, u0, u1))
                    .expect("fits");
                let (exact_blend, exact_support, exact) = b.exact_contact_pcurves(side, u0, u1).expect("fits");
                assert!(
                    carried <= 2.0 * pm_numerics::FIT_ACCURACY,
                    "{side:?} over [{u0}, {u1}]: {carried}"
                );
                for k in 0..=40 {
                    let u = u0 + (u1 - u0) * k as f64 / 40.0;
                    let at = |c: &PCurve, on_blend: bool| {
                        let p = c.eval(u);
                        if on_blend { b.eval(p.x, p.y) } else { s.eval(p.x, p.y) }
                    };
                    let point = b.contact(u, side).expect("a contact").position;
                    for (c, e, on_blend) in [
                        (&carried_blend, &exact_blend, true),
                        (&carried_support, &exact_support, false),
                    ] {
                        let (pc, pe) = (at(c, on_blend), at(e, on_blend));
                        assert!(pc.dist(pe) <= carried + exact + FIT_MATCH, "{side:?} at {u}");
                        assert!(pc.dist(point) <= carried + FIT_MATCH, "{side:?} carried at {u}");
                    }
                }
            }
        }
    }

    #[test]
    fn the_circle_at_u_is_the_line_of_constant_u_and_its_nearest_place_that_of_a_dense_walk() {
        // Placed by a motion and a mirror, inside the range and beyond it: the circle gives the points of the surface,
        // and its nearest place to a point is where the distance along a dense walk around it is least.
        let b = growing().extended(-2.0, 13.0);
        for surface in [
            Surface::Blend(Arc::new(b.clone())),
            b.transformed(&motion()),
            b.transformed(&reflection()),
        ] {
            let Surface::Blend(s) = &surface else {
                unreachable!("transformed blends stay blends")
            };
            for u in [0.0, 3.7, 10.0, 13.0, -2.0] {
                let circle = s.circle(u);
                for v in [-3.0, -0.4, 0.0, 1.2, 2.9] {
                    assert!(circle.at(v).dist(s.eval(u, v)) < 1e-12, "the point at ({u}, {v})");
                }
                let on = s.eval(u, 0.7);
                for offset in [Vec3::ZERO, Vec3::new(0.0, 4.0, -1.5), Vec3::new(1.0, -2.0, 5.0)] {
                    let p = on + offset;
                    let nearest = circle.nearest_place(p);
                    let walk = 4000;
                    let least = (0..walk)
                        .map(|k| p.dist(circle.at(TAU * k as f64 / walk as f64)))
                        .fold(f64::INFINITY, f64::min);
                    assert!(p.dist(circle.at(nearest)) <= least + 1e-9, "{p:?} at {u}");
                }
            }
        }
    }

    #[test]
    fn the_area_density_is_the_norm_of_the_area_vector_and_turns_negative_behind_a_fold() {
        // The band of r = 20 on two tubes of 7.25 passes through a fold of its shoulder at the middle of its edge: the
        // path of the centre has the radius 19.27 there.
        let b = tubes_in_a_t(7.25, 20.0);
        let range = b
            .domain(Box2::new(
                Vec2::new(b.definition.t0, -PI),
                Vec2::new(b.definition.t1, PI),
            ))
            .range;
        let mut behind = 0;
        for i in 1..40 {
            let u = range.min.x + (range.max.x - range.min.x) * f64::from(i) / 40.0;
            for j in 0..64 {
                let v = -PI + TAU * f64::from(j) / 64.0;
                let d = b.derivatives(u, v, 1);
                let norm = d.at(1, 0).cross(d.at(0, 1)).length();
                let density = b.area_density(u, v);
                // The general case: the norm of S_u × S_v, up to the sign on one side of the fold.
                assert!(
                    (density.abs() - norm).abs() <= 1e-6 * (1.0 + norm),
                    "{density} {norm} at ({u}, {v})"
                );
                behind += usize::from(density < -1e-6);
            }
        }
        assert!(behind > 0, "the surface folds");
        // On a surface without a fold it is the norm itself, also through a mirror, which keeps the area.
        let regular = growing();
        let d = regular.derivatives(3.3, 0.4, 1);
        let norm = d.at(1, 0).cross(d.at(0, 1)).length();
        assert!((regular.area_density(3.3, 0.4) - norm).abs() <= 1e-9 * norm);
        let Surface::Blend(mirrored) = regular.transformed(&reflection()) else {
            panic!("a blend stays a blend");
        };
        assert!((mirrored.area_density(3.3, 0.4) - norm).abs() <= 1e-9 * norm);
    }

    #[test]
    fn derivatives_bounds_and_transform_hold_for_the_fit() {
        let b = growing().extended(-2.0, 12.0);
        check_surface_derivatives(&b, 3.3, 0.4);
        check_surface_derivatives(&b, 11.0, -1.0);
        check_surface_bounds(&b, Box2::new(Vec2::new(-2.0, -1.0), Vec2::new(12.0, 2.5)));
        check_surface_bounds(&b, Box2::new(Vec2::new(4.0, 0.0), Vec2::new(4.5, 0.3)));
        check_surface_transform(&b, &motion(), 2.0, 0.5);
        check_surface_transform(&b, &reflection(), 8.0, -0.5);
    }

    #[test]
    fn a_surface_and_its_extension_are_the_same_surface_with_other_data() {
        // The definition decides equality and hash: the extension holds more chunks and a wider range of data, and is
        // the same surface; another placement of the same definition is another surface.
        let b = box_round();
        let (t0, t1) = b.range();
        let extended = b.extended(t0 - (t1 - t0), t1 + (t1 - t0));
        assert_ne!(extended.data_range(), b.data_range());
        assert!(extended.data.fits.chunks.len() > b.data.fits.chunks.len());
        assert!(extended == b);
        assert_eq!(StableHasher::hash_bits(&extended), StableHasher::hash_bits(&b));
        let Surface::Blend(moved) = b.transformed(&Transform::from_translation(Vec3::X)) else {
            panic!("a blend surface stays one when it is moved");
        };
        assert!(*moved != b);
        assert_ne!(StableHasher::hash_bits(moved.as_ref()), StableHasher::hash_bits(&b));
    }

    #[test]
    #[cfg(target_pointer_width = "64")]
    fn the_sizes_of_a_blend_surface_and_its_parts() {
        // The bytes the costs of the types name (64-bit targets): the definition with its two supports by value, the
        // data with the two limits of the run-outs, the surface with both, its placement and a pointer, and the two
        // points of the fit per control point. A tripwire for the costs in the doc comments: the layout of a Rust type
        // depends on the toolchain, and a change here asks for those costs to be read again.
        assert_eq!(
            (
                size_of::<BlendDefinition>(),
                size_of::<BlendSupport>(),
                size_of::<BlendData>(),
                size_of::<[Option<RunOutSection>; 2]>(),
                size_of::<BlendSurface>()
            ),
            (560, 136, 1256, 1232, 1920)
        );
        assert_eq!((size_of::<SectionPoint>(), size_of::<SectionShape>()), (104, 72));
    }

    #[test]
    fn a_wider_window_keeps_the_bits_of_the_narrower() {
        // Over [t0, t1] and over twice as wide a window, fresh and extended from the narrower one: the same bits over
        // the narrower window, and beyond it the chunks join C2 (see the test of the joins).
        for b in [box_round(), growing()] {
            let (t0, t1) = b.range();
            let half = (t1 - t0) / 2.0;
            let wide = b.extended(t0 - half, t1 + half);
            let narrow = b.extended(t0 - half / 2.0, t1 + half / 2.0);
            let wider = narrow.extended(t0 - half, t1 + half);
            for k in 0..=64 {
                let u = t0 + (t1 - t0) * f64::from(k) / 64.0;
                for v in [-1.0, 0.0, 0.7] {
                    assert_eq!(wide.derivatives(u, v, 2), b.derivatives(u, v, 2), "at ({u}, {v})");
                }
            }
            let (lo, hi) = narrow.data_range();
            for k in 0..=64 {
                let u = lo + (hi - lo) * f64::from(k) / 64.0;
                assert_eq!(wider.derivatives(u, 0.3, 2), narrow.derivatives(u, 0.3, 2), "at {u}");
            }
            // A surface and its extensions are one surface, with data over more or less of it.
            assert_eq!(wider, narrow, "an extension is the same surface");
            assert_eq!(wider, b, "and so is the surface over [t0, t1] alone");
        }
        let d = growing()
            .extended(-30.0, 30.0)
            .domain(Box2::new(Vec2::new(-30.0, -1.0), Vec2::new(30.0, 1.0)));
        // The radius 1 + u / 5 reaches 0 at u = −5: before it there is no cross section.
        assert_eq!(d.limit(SurfaceSide::UMin), Some(DomainLimit::NoSection));
        assert!(
            d.range.min.x > -5.0 && d.range.min.x < -4.0,
            "ends near the radius 0, got {:?}",
            d.range
        );
        assert_eq!(d.limit(SurfaceSide::UMax), None);
    }

    #[test]
    fn the_data_of_an_extension_follow_from_the_window_alone_whatever_was_extended_before() {
        // The round of a box edge over [0, 10]: its chunks end 2.5, 7.5 and 17.5 beyond each end of the range.
        let b = box_round();
        // The data hold the whole chunks up to the first that holds the end of the window, not the window alone.
        for ((w0, w1), data) in [
            ((0.0, 10.0), (0.0, 10.0)),
            ((-1.0, 10.0), (-2.5, 10.0)),
            ((-2.5, 12.5), (-2.5, 12.5)),
            ((-3.0, 14.0), (-7.5, 17.5)),
            ((0.0, 18.0), (0.0, 27.5)),
        ] {
            assert_eq!(b.extended(w0, w1).data_range(), data, "the window [{w0}, {w1}]");
        }
        // Extended in steps, in either order of the sides, or at once: the same chunks, bit for bit.
        let at_once = b.extended(-3.0, 14.0);
        let in_steps = b.extended(-1.0, 11.0).extended(-1.0, 14.0).extended(-3.0, 12.0);
        assert_eq!(in_steps.data_range(), at_once.data_range());
        let ranges = |s: &BlendSurface| s.data.fits.chunks.iter().map(|c| (c.lo, c.hi)).collect::<Vec<_>>();
        assert_eq!(ranges(&in_steps), ranges(&at_once));
        let (lo, hi) = at_once.data_range();
        for k in 0..=200 {
            let u = lo + (hi - lo) * f64::from(k) / 200.0;
            assert_eq!(
                in_steps.derivatives(u, 0.3, 2),
                at_once.derivatives(u, 0.3, 2),
                "at {u}"
            );
        }
        // A window within the data asks nothing: the same data, not a copy of them.
        let again = at_once.extended(-5.0, 15.0);
        assert!(Arc::ptr_eq(&again.data.fits, &at_once.data.fits));
        // An end at which the cross sections end stays where it is: the radius 1 + u / 5 of the growing round reaches 0
        // at u = −5, in its second chunk before the range.
        let ended = growing().extended(-30.0, 10.0);
        assert_eq!(ended.data.fits.ends[0], Some(DomainLimit::NoSection));
        assert_eq!(ended.extended(-60.0, 10.0).data_range(), ended.data_range());
    }

    /// Places in u from t0 − 12 to t1 + 22 of a blend over [0, 10]: in the core and beyond each end.
    fn places_beyond() -> Vec<f64> {
        vec![
            -12.0, -7.5, -2.5, -0.3, -0.01, 0.0, 0.01, 5.0, 9.99, 10.0, 10.01, 10.3, 12.5, 17.0, 17.5, 22.0,
        ]
    }

    /// How far the value and the first two derivatives of two chunks may differ at their common boundary: the outer
    /// chunk takes them at its first node, and its piece there evaluates them back from its power form, which rounds a
    /// few ulps of the largest coordinate, divided by the square of the first span for the second derivative.
    const JOIN_ROUNDING: f64 = 1e-9;

    #[test]
    fn the_fit_is_c2_at_every_boundary_of_its_chunks() {
        // The growing radius tilts the cross sections, so that all three curves M, X, Y bend; behind t0 the chunks
        // run up to where the radius ends, at u = −5 in the second of them. Extended in three steps, so that chunks
        // join chunks as well as the core.
        let b = growing().extended(-1.0, 12.0).extended(-3.0, 17.0).extended(-1e3, 1e3);
        assert!(
            b.data.fits.core == 2 && b.data.fits.chunks.len() - b.data.fits.core > 3,
            "two chunks behind the core and more than three ahead of it"
        );
        for (k, pair) in b.data.fits.chunks.windows(2).enumerate() {
            let (inner, outer) = (&pair[0], &pair[1]);
            let at = inner.hi;
            assert_eq!(at, outer.lo, "chunk {k} joins the next one");
            let (d0, d1) = (inner.spline.derivatives_at(at, 2), outer.spline.derivatives_at(at, 2));
            for i in 0..=2 {
                let (p, q) = (d0[i], d1[i]);
                let scale = 1.0 + p.dot(p).max(q.dot(q));
                assert!(
                    (p - q).dot(p - q) <= JOIN_ROUNDING * JOIN_ROUNDING * scale,
                    "derivative {i} at the boundary {at} of chunk {k}: {p:?} against {q:?}"
                );
            }
        }
    }

    #[test]
    fn the_extension_is_the_exact_surface_within_the_fit() {
        // The fit beyond the edge against the exact cross sections there, in every chunk up to t1 + 22 and down to
        // where the radius of the growing blend ends at u = −5.
        for b in [box_round(), growing()] {
            let b = b.extended(-12.0, 22.0);
            let (lo, _) = b.data_range();
            for u in places_beyond().into_iter().filter(|&u| u > lo) {
                for v in [-1.0, 0.0, 0.7] {
                    let exact = b.exact(u, v).expect("a cross section within the domain");
                    assert!(
                        b.eval(u, v).dist(exact) <= FIT_MATCH,
                        "at ({u}, {v}): {:?} against {exact:?}",
                        b.eval(u, v)
                    );
                }
            }
        }
    }

    /// The round of radius 1 inside a cylinder of radius 5 about z, above the plane z = 0, along the line y = 5 in
    /// that plane, which touches the cylinder at the origin, over [0, 1]: the centre runs on the circle of radius 4 at
    /// height 1, at x = u in the plane of the cross section, and folds at u = ±4, where that plane leaves the circle.
    pub(super) fn folding() -> BlendSurface {
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let edge = Curve::Line(Line::new(Vec3::new(0.0, 5.0, 0.0), Vec3::X));
        BlendSurface::new(
            BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
            BlendSupport::Surface(floor.clone(), NormalSide::Positive),
            circular(Law::Constant(1.0)),
            edge.clone(),
            0.0,
            1.0,
            BlendStart::Edge(seeds(&mantle, &floor, &edge, 0.0)),
        )
        .expect("a cross section everywhere")
    }

    #[test]
    fn a_chunk_whose_fit_fails_at_a_fold_ends_before_it() {
        // Ahead the cross sections reach the fold at u = 4; the centre y = √(16 − u²) has unbounded derivatives there,
        // and the fit up to the fold fails. The chunk from t1 = 1 ends at the first end moved back from the last cross
        // section by 2⁻ᵈ of the chunk at which the fit converges, with the end Singular.
        // A chunk over [2.75, 4.75] marches up to the cross section at the fold itself, where the centre stands still
        // across the edge, and its fit up to there fails.
        let window = |b: BlendSurface| b.extended(0.0, 2.75).extended(0.0, 4.75);
        let b = window(folding());
        let d = b.domain(Box2::new(Vec2::new(0.0, -1.0), Vec2::new(10.0, 1.0)));
        assert_eq!(d.limit(SurfaceSide::UMax), Some(DomainLimit::Singular));
        let (inner, fold) = (2.75, 4.0);
        let ends: Vec<f64> = (1..=BLEND_MARCH_HALVINGS)
            .map(|depth| fold + (inner - fold) / f64::from(1u32 << depth))
            .collect();
        let end = d.range.max.x;
        assert!(ends.contains(&end), "an end of the halvings, got {end}");
        assert!(
            b.section_at(end).is_ok() && b.section_at(fold - (fold - end) / 2.0).is_err(),
            "no cross section beyond the data"
        );
        // Within the shortened chunk the fit is the exact surface; fitted again for the same window, the same bits.
        for u in [inner, (inner + end) / 2.0, end] {
            let exact = b.exact(u, 0.4).expect("a cross section");
            assert!(b.eval(u, 0.4).dist(exact) <= FIT_MATCH, "at {u}");
        }
        let again = window(folding());
        assert_eq!(again.eval(end, 0.4), b.eval(end, 0.4));
        assert_eq!(again.domain(Box2::new(Vec2::new(0.0, -1.0), Vec2::new(10.0, 1.0))), d);
    }

    /// The meridian in which the plane y = 0 cuts the sphere of `radius` about the z axis of `frame`, an axis in that
    /// plane, from `p` on both: the half circle from pole to pole, along Y × the normal of the sphere at `p`, with the
    /// arc length from `p` as its parameter, ending at the poles as a branch of their intersection does. The plane, the
    /// sphere, the curve and its curve on the plane.
    fn meridian(frame: Frame, radius: f64, p: Vec3) -> (Surface, Surface, Curve, PCurve) {
        let plane = plane(Vec3::ZERO, Vec3::Y);
        let sphere = Surface::Sphere(crate::sphere::Sphere::new(frame, radius));
        let out = ((p - frame.origin()) * (1.0 / radius))
            .normalized()
            .expect("p lies on the sphere");
        let along = Vec3::Y.cross(out);
        let exact = |t: f64| -> Result<Vec3, SolveError> {
            let (sin, cos) = sin_cos(t / radius);
            Ok(frame.origin() + (out * cos + along * sin) * radius)
        };
        let quarter = radius * std::f64::consts::FRAC_PI_2;
        let breaks: Vec<f64> = (0..=MERIDIAN_BREAKS)
            .map(|k| -quarter + 2.0 * quarter * k as f64 / MERIDIAN_BREAKS as f64)
            .collect();
        let (curve, _) = crate::NurbsCurve::fit(breaks.clone(), exact, |_, fitted, exact| fitted.dist(exact))
            .expect("a circle fits");
        let on_plane =
            |t: f64| -> Result<Vec2, SolveError> { Ok(plane.uv_of(exact(t)?, Vec2::ZERO).expect("a plane")) };
        let (pcurve, _) = crate::NurbsCurve2::fit(breaks, on_plane, |t, fitted, _| {
            plane.eval(fitted.x, fitted.y).dist(exact(t).expect("in closed form"))
        })
        .expect("a circle fits");
        let ends = [DomainLimit::Pole; 2];
        (
            plane,
            sphere,
            Curve::Nurbs(Arc::new(curve.bounded(ends))),
            PCurve::Nurbs2(Arc::new(pcurve.bounded(ends))),
        )
    }

    /// The breaks the fit of a meridian starts from ([`meridian`]).
    const MERIDIAN_BREAKS: usize = 8;

    /// The round of radius 1/2 over [0, 1] between the plane y = 0 and a sphere of radius 3 about z along the meridian
    /// in which they cut, from the equator on the x axis; with its edge, the meridian.
    fn meridian_round() -> (BlendSurface, Curve) {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let (plane, sphere, edge, _) = meridian(frame, 3.0, Vec3::new(3.0, 0.0, 0.0));
        let b = BlendSurface::new(
            BlendSupport::Surface(sphere.clone(), NormalSide::Positive),
            BlendSupport::Surface(plane.clone(), NormalSide::Positive),
            circular(Law::Constant(0.5)),
            edge.clone(),
            0.0,
            1.0,
            BlendStart::Edge(seeds(&sphere, &plane, &edge, 0.0)),
        )
        .expect("a cross section everywhere");
        (b, edge)
    }

    #[test]
    fn there_is_no_cross_section_where_the_edge_is_not_defined() {
        // The edge of the round, the meridian, ends at the pole of the sphere a quarter circle from the equator; the
        // exact cross section holds the point of the edge, so beyond the pole there is none, and the edge is not
        // asked there. Within its range the same question finds the cross section.
        let (b, edge) = meridian_round();
        let end = edge
            .domain(f64::NEG_INFINITY, f64::INFINITY)
            .range
            .expect("the seed lies on the edge")
            .hi();
        assert!(b.section_at(0.5).is_ok());
        for u in [end + 0.25, end + 100.0] {
            assert_eq!(b.section_at(u).err(), Some(BlendSurfaceError::NoSection(u)), "at {u}");
        }
    }

    #[test]
    fn a_ball_on_a_curve_that_ends_stays_within_its_reach() {
        // A ball of radius 3 on the plane z = 0 rolls along the meridian in which the plane y = 0 cuts the sphere of
        // radius 30 about the x axis through (0, 0, 31): the curve passes 1 above the plane at x = 0, as the line of
        // the ball on a line does, rises towards the poles at x = ±30 and ends there. Newton keeps the contact point
        // within the reach of the curve, so a cross section asked far beyond the pole is none, and the extension of
        // the surface ends before the pole, instead of evaluating the curve beyond its end.
        let frame = Frame::new(Vec3::new(0.0, 0.0, 31.0), Vec3::X, Vec3::Z).expect("a frame");
        let (side, _, curve, pcurve) = meridian(frame, 30.0, Vec3::new(0.0, 0.0, 1.0));
        let reach = curve
            .domain(f64::NEG_INFINITY, f64::INFINITY)
            .range
            .expect("the seed lies on the curve");
        // A window far beyond the poles: the reach ends where the curve does.
        let cliff = CurveSupport::new(curve, side, pcurve, -1.0..1.0);
        assert_eq!(cliff.reach(), reach);
        assert!(reach.lo().is_finite() && reach.hi().is_finite(), "{reach:?}");
        let floor = Surface::Plane(crate::Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        ));
        let centre = Vec3::new(0.0, sqrt(5.0), 3.0);
        let seeds = [Vec2::new(0.0, centre.y), cliff.place(0.0, centre)];
        let blend = BlendSurface::new(
            BlendSupport::Surface(floor, NormalSide::Positive),
            BlendSupport::Curve(Arc::new(cliff)),
            Arc::new(BlendSection::Circular(Law::Constant(3.0))),
            Curve::Line(Line::new(Vec3::new(0.0, 1.0, 0.5), Vec3::X)),
            0.0,
            5.0,
            BlendStart::Section(0.0, seeds),
        )
        .expect("a blend");
        let (lower, upper) = blend.bounds(&[0.0, centre.y, 0.0, 0.0]);
        assert_eq!((lower[2], upper[2]), (reach.lo(), reach.hi()));
        assert_eq!((lower[3], upper[3]), (f64::NEG_INFINITY, f64::INFINITY));
        assert!(blend.section_at(2.5).is_ok());
        let blend = blend.extended(-100.0, 100.0);
        assert_eq!(blend.section_at(100.0).err(), Some(BlendSurfaceError::NoSection(100.0)));
        let d = blend.domain(Box2::new(Vec2::new(-100.0, -1.0), Vec2::new(100.0, 1.0)));
        assert!(d.range.max.x < 30.0 && d.range.min.x > -30.0, "{d:?}");
    }

    #[test]
    fn the_extension_ends_where_the_edge_ends() {
        // The round of radius 1/2 between the plane y = 0 and a sphere of radius 3 along the meridian in which they
        // cut, an intersection curve that ends at the poles of the sphere, a quarter circle from the equator. The
        // blend over [0, 1], extended to a window up to 10, reaches ahead to the end of the edge at the pole, 3π/2 − 1
        // beyond t1, in the fourth chunk of the extension, which reaches (2⁴ − 1) / 4 beyond.
        let (b, edge) = meridian_round();
        let b = b.extended(0.0, 10.0);
        let ends = edge.domain(f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(ends.end, Some(DomainLimit::Pole));
        let d = b.domain(Box2::new(Vec2::new(0.0, -1.0), Vec2::new(10.0, 1.0)));
        assert_eq!(d.limit(SurfaceSide::UMax), Some(DomainLimit::Pole));
        let end = ends.range.expect("the seed lies on the edge").hi();
        assert_eq!(d.range.max.x, end);
        assert_eq!(b.data.fits.chunks.len(), 5, "the core and four chunks ahead");
    }

    #[test]
    fn the_derivative_bounds_hold_the_fit_and_are_exact_on_the_circle() {
        let b = growing();
        // In u the patches of the quintic fit; in v the closed form of the circle, which the sampled |S_v| reaches
        // where the circle is widest. Placed by a motion, the bounds stay.
        let region = Box2::new(Vec2::new(1.0, -1.0), Vec2::new(9.0, 2.5));
        let bounds = check_surface_derivative_bounds(&b, region, Vec2::new(3.0, 1.0 + 1e-6));
        let moved = b.transformed(&motion());
        let moved_bounds = moved.derivative_bounds(region).expect("bounds");
        assert!(
            (moved_bounds - bounds).length() < 1e-12 * bounds.length(),
            "{moved_bounds:?}"
        );
        // The closed form in v against the circle: |S_v| is the radius ρ(u) = |X(u)| for every v, largest at the end
        // of the range where the radius of the blend is largest.
        let widest = (0..=400)
            .map(|k| b.circle(1.0 + 8.0 * k as f64 / 400.0).x.length())
            .fold(0.0, f64::max);
        assert!(
            bounds.y >= widest * (1.0 - 1e-12) && bounds.y <= widest * (1.0 + 1e-6),
            "{} against {widest}",
            bounds.y
        );
        // A cross section, a region without width in u: no bound across it from the patches, the radius along it.
        let section = b
            .derivative_bounds(Box2::new(Vec2::new(4.0, -1.0), Vec2::new(4.0, 2.0)))
            .expect("bounds");
        let radius = b.circle(4.0).x.length();
        assert!(
            section.x == f64::INFINITY && (section.y - radius).abs() < 1e-9 * radius,
            "{section:?}"
        );
    }

    #[test]
    fn the_largest_radius_of_a_section_point_is_that_of_its_circle() {
        let point = |x: Vec3, y: Vec3| SectionPoint {
            centre: Vec3::new(1.0, 2.0, 3.0),
            x,
            y,
            left: Vec2::ZERO,
            right: Vec2::ZERO,
        };
        // A circle: X ⊥ Y of the same length, the radius.
        assert!((point(Vec3::new(0.0, 3.0, 4.0), Vec3::new(5.0, 0.0, 0.0)).largest_radius() - 5.0).abs() < 1e-14);
        // Perpendicular of different lengths: the longer; oblique: the largest length over a dense walk of angles.
        assert!((point(Vec3::X * 2.0, Vec3::Y * 3.0).largest_radius() - 3.0).abs() < 1e-14);
        let oblique = point(Vec3::new(1.0, 0.5, 0.0), Vec3::new(0.8, 1.0, -0.3));
        let walk = (0..20_000)
            .map(|k| {
                let (s, c) = sin_cos(TAU * k as f64 / 20_000.0);
                (oblique.x * c + oblique.y * s).length()
            })
            .fold(0.0, f64::max);
        let radius = oblique.largest_radius();
        assert!(radius >= walk && radius - walk < 1e-7, "{radius} against {walk}");
    }

    #[test]
    fn the_box_of_the_circle_of_a_section_point_is_that_of_a_dense_walk() {
        // A circle and an oblique ellipse: every point of a dense walk in the box, and the box no larger than the walk.
        for (x, y) in [
            (Vec3::new(0.0, 3.0, 4.0), Vec3::new(5.0, 0.0, 0.0)),
            (Vec3::new(1.0, 0.5, 0.0), Vec3::new(0.8, 1.0, -0.3)),
        ] {
            let p = SectionPoint {
                centre: Vec3::new(1.0, 2.0, 3.0),
                x,
                y,
                left: Vec2::ZERO,
                right: Vec2::ZERO,
            };
            let bounds = p.circle_box();
            let walk = Box3::from_points((0..20_000).map(|k| {
                let (s, c) = sin_cos(TAU * k as f64 / 20_000.0);
                p.centre + p.x * c + p.y * s
            }));
            assert!(bounds.expanded(1e-12).contains(walk.min) && bounds.expanded(1e-12).contains(walk.max));
            assert!(walk.expanded(1e-7).contains(bounds.min) && walk.expanded(1e-7).contains(bounds.max));
        }
    }

    #[test]
    fn the_nearest_place_on_an_arc_is_that_of_a_dense_walk_over_it() {
        // On the whole circle and on arcs that hold the nearest place, miss it, or wrap past a turn: the place is on
        // the arc, free exactly where the nearest place of the circle lies on it, and no point of the walk is nearer.
        let b = growing();
        let circle = b.circle(3.7);
        let on = b.eval(3.7, 0.7);
        for offset in [Vec3::ZERO, Vec3::new(0.0, 4.0, -1.5), Vec3::new(1.0, -2.0, 5.0)] {
            let p = on + offset;
            let nearest = circle.nearest_place(p);
            for (v0, v1) in [(-PI, PI), (-0.5, 1.5), (1.0, 2.5), (-3.0, -1.0), (2.0, 9.0)] {
                let (v, free) = circle.nearest_in(p, v0, v1);
                assert!(v0 <= v && v <= v1, "{v} on [{v0}, {v1}]");
                assert_eq!(free, representative_in(nearest, v0, v1, Some(TAU)).is_some());
                let walk = 20_000;
                let least = (0..=walk)
                    .map(|k| p.dist(circle.at(v0 + (v1 - v0) * k as f64 / walk as f64)))
                    .fold(f64::INFINITY, f64::min);
                assert!(p.dist(circle.at(v)) <= least + 1e-9, "{p:?} on [{v0}, {v1}]");
            }
        }
    }

    #[test]
    fn the_line_of_constant_u_is_the_circle_of_the_cross_section_within_the_fit() {
        // Inside the range and beyond it, placed by a motion and a mirror: the circle runs on the surface with its
        // parameter v, within the accuracy of the fit, whose X and Y are perpendicular and equally long only within it.
        let b = growing().extended(-2.0, 13.0);
        for surface in [
            Surface::Blend(Arc::new(b.clone())),
            b.transformed(&motion()),
            b.transformed(&reflection()),
        ] {
            for u in [0.0, 3.7, 10.0, 13.0, -2.0] {
                let Some(Curve::Circle(circle)) = surface.parameter_line(ParameterAxis::V, u) else {
                    panic!("the cross section at {u} is a circle");
                };
                let mut deviation: f64 = 0.0;
                for k in 0..=64 {
                    let v = -PI + TAU * k as f64 / 64.0;
                    deviation = deviation.max(circle.eval(v).dist(surface.eval(u, v)));
                }
                assert!(deviation <= pm_numerics::FIT_ACCURACY, "{deviation} at {u}");
            }
            assert!(matches!(
                surface.parameter_line(ParameterAxis::U, 0.3),
                Some(Curve::Surface(_))
            ));
        }
    }

    #[test]
    fn a_section_circle_without_extent_has_no_circle() {
        let flat = SectionCircle {
            centre: Vec3::new(1.0, 2.0, 3.0),
            x: Vec3::X * 2.0,
            y: Vec3::X * -2.0,
            chord: false,
        };
        assert_eq!(flat.to_circle(), None, "X and Y parallel");
        let point = SectionCircle {
            centre: Vec3::ZERO,
            x: Vec3::X * 1e-6,
            y: Vec3::Y * 1e-6,
            chord: false,
        };
        assert_eq!(point.to_circle(), None, "a point within the linear resolution");
        // X and Y a hair off a circle: the mean radius, the frame along X.
        let near = SectionCircle {
            centre: Vec3::ZERO,
            x: Vec3::new(2.0, 0.0, 0.0),
            y: Vec3::new(1e-7, 2.0 + 2e-7, 0.0),
            chord: false,
        };
        let circle = near.to_circle().expect("a circle");
        assert!((circle.radius() - (2.0 + 1e-7)).abs() < 1e-14);
        assert_eq!(circle.frame().x(), Vec3::X);
        for v in [0.0, 0.5, 2.0, -1.0] {
            assert!(circle.eval(v).dist(near.at(v)) <= 3e-7, "at {v}");
        }
    }

    /// The exact solution at u, solved from the fitted contact points as [`BlendSurface::section_at`] solves it.
    fn solution_at(b: &BlendSurface, u: f64) -> Solution {
        let f = b.fitted(u, 0)[0];
        b.solve(u, [f.left.x, f.left.y, f.right.x, f.right.y])
            .expect("a cross section")
    }

    /// The step of the central differences against which the derivatives in closed form are checked: small enough that
    /// the error of the difference, h² times the third derivative, lies far below the tolerance of the check, large
    /// enough that the rounding of Newton's target (10⁻⁸ mm) over 2h stays below it.
    const DIFFERENCE_STEP: f64 = 1e-4;

    /// How far a derivative in closed form may lie from the central difference, relative to its size and 1: the error
    /// of the difference, h² · f‴ / 6, and the rounding of the solutions over 2h.
    const DIFFERENCE_MATCH: f64 = 1e-5;

    #[test]
    fn the_second_derivatives_of_a_support_are_the_differences_of_its_first() {
        // A torus and a cylinder, where the normal turns in both directions or in one.
        let torus = Surface::Torus(Torus::new(
            Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.0, 0.6, 0.8), Vec3::X).expect("a frame"),
            7.0,
            2.5,
        ));
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let h = DIFFERENCE_STEP;
        for (surface, (u, v)) in [(&torus, (0.7, -1.2)), (&torus, (2.9, 0.4)), (&cylinder, (1.1, 3.0))] {
            let (p, bend) = SupportPoint::bent(surface, u, v).expect("no pole");
            let at = |u: f64, v: f64| SupportPoint::at(surface, u, v).expect("no pole");
            let (pu0, pu1, pv0, pv1) = (at(u - h, v), at(u + h, v), at(u, v - h), at(u, v + h));
            let near = |a: Vec3, b: Vec3| (a - b).length() <= DIFFERENCE_MATCH * (1.0 + b.length());
            let d = |a: Vec3, b: Vec3| (b - a) * (1.0 / (2.0 * h));
            assert!(near(bend.nuu, d(pu0.nu, pu1.nu)), "n_uu at ({u}, {v})");
            assert!(near(bend.nuv, d(pv0.nu, pv1.nu)), "n_uv at ({u}, {v})");
            assert!(near(bend.nuv, d(pu0.nv, pu1.nv)), "n_vu at ({u}, {v})");
            assert!(near(bend.nvv, d(pv0.nv, pv1.nv)), "n_vv at ({u}, {v})");
            assert!(near(bend.suu, d(pu0.su, pu1.su)) && near(bend.svv, d(pv0.sv, pv1.sv)));
            assert!(near(bend.suv, d(pu0.sv, pu1.sv)));
            assert!(near(p.nu, d(pu0.normal, pu1.normal)) && near(p.nv, d(pv0.normal, pv1.normal)));
        }
    }

    /// Samples per direction of a span and quarter in the tests of the cones.
    const SAMPLES: i32 = 8;

    /// How much wider the cone of the numerator of the lower degree may be than that of the general numerator, which
    /// is the same polynomial raised in degree and so has its coefficients closer to it.
    const LOWER_DEGREE_WIDENING: f64 = 1.25;

    /// Blends whose cross sections move in every way: the box edge, the rim of a cylinder (the frame turns), the
    /// growing radius (the circle tilts and shrinks), the rim of a hole in a round (the edge an intersection curve,
    /// both supports curved), with places inside their ranges.
    fn moving_blends() -> Vec<(BlendSurface, Vec<f64>)> {
        let (round, hole, edge) = round_and_hole();
        let hole_rim = BlendSurface::new(
            BlendSupport::Surface(round.clone(), NormalSide::Negative),
            BlendSupport::Surface(hole.clone(), NormalSide::Positive),
            circular(Law::Constant(1.0)),
            edge.clone(),
            0.0,
            44.0,
            BlendStart::Edge(seeds(&round, &hole, &edge, 0.0)),
        )
        .expect("a cross section everywhere");
        vec![
            (box_round(), vec![1.0, 6.3]),
            (rim_round(), vec![0.3, 1.7]),
            (growing(), vec![0.5, 4.0, 9.2]),
            (hole_rim, vec![3.0, 20.0, 41.0]),
        ]
    }

    #[test]
    fn the_control_points_without_a_patch_are_those_of_the_patches() {
        for (b, _) in moving_blends() {
            let placed = BlendSurface {
                placement: motion(),
                ..b.clone()
            };
            let (t0, t1) = b.range();
            let middle = (t0 + t1) / 2.0;
            for s in [b, placed] {
                for region in [
                    Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 3.0)),
                    Box2::new(Vec2::new(middle, 0.2), Vec2::new(middle + 0.01, 0.3)),
                    Box2::new(Vec2::new(middle, 0.2), Vec2::new(middle, 0.3)),
                ] {
                    let mut general = Vec::new();
                    s.patches(region, |p, _| general.extend(p.hull()));
                    let mut direct = Vec::new();
                    s.control_points(region, |p| direct.push(p));
                    assert_eq!(direct, general, "bit for bit over {region:?}");
                }
                let region = Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 3.0));
                let (us, vs) = s.spans(region);
                let arcs = quarter_arcs(&vs);
                let boxes = s.span_boxes(region);
                assert_eq!(boxes.len(), (us.len() - 1) * arcs.len());
                for (w, row) in us.windows(2).zip(boxes.chunks(arcs.len())) {
                    let hull = s.span_hull(w[0], w[1]).expect("a span of the fit");
                    for (arc, area) in arcs.iter().zip(row) {
                        let patch = s.patch(w[0], w[1], arc, &hull);
                        assert_eq!(*area, Box3::from_points(patch.hull()), "over {w:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn the_control_points_of_a_span_do_not_depend_on_who_asked_first() {
        for (b, _) in moving_blends() {
            let chunk = b.core_fit();
            let spans = chunk.spline.spans(chunk.lo, chunk.hi);
            let direct = |a: f64, e: f64| -> Vec<SectionPoint> { chunk.spline.segment_over(a, e).hull().collect() };
            // From the last span to the first, each twice: built, then kept.
            for w in spans.windows(2).rev() {
                for _ in 0..2 {
                    assert_eq!(chunk.hull_over(w[0], w[1]).to_vec(), direct(w[0], w[1]));
                }
            }
            assert!(chunk.hulls.get().is_some(), "whole spans are kept");
            // Part of a span is not kept, and comes from the piece as well.
            let (a, e) = (spans[0] + (spans[1] - spans[0]) / 3.0, spans[1]);
            assert_eq!(chunk.hull_over(a, e).to_vec(), direct(a, e));
        }
    }

    #[test]
    fn the_cone_of_a_span_and_quarter_holds_the_normals_as_tightly_as_the_general_way() {
        for (b, _) in moving_blends() {
            let (t0, t1) = b.range();
            for w in b.knots(t0, t1).windows(2) {
                let net = b.span_net(w[0], w[1]).expect("a span of the fit");
                for arc in quarter_arcs(&angle_spans(0.3, 0.3 + TAU)) {
                    let cone = b.quarter_cone(&net, &arc);
                    let general = b
                        .patch(w[0], w[1], &arc, &b.span_hull(w[0], w[1]).expect("a span of the fit"))
                        .normal_coefficients([false; 4])
                        .cone();
                    assert_eq!(cone.is_all(), general.is_all(), "both say something or neither");
                    assert!(
                        cone.half_angle() <= general.half_angle() * LOWER_DEGREE_WIDENING,
                        "{} against the general {} over {w:?}",
                        cone.half_angle(),
                        general.half_angle()
                    );
                    for i in 0..=SAMPLES {
                        for j in 0..=SAMPLES {
                            let s = f64::from(i) / f64::from(SAMPLES);
                            let t = f64::from(j) / f64::from(SAMPLES);
                            let n = b.normal(w[0] + (w[1] - w[0]) * s, arc.start + (arc.end - arc.start) * t);
                            assert!(cone.contains(n), "{n:?} outside the cone over {w:?}");
                            assert!(general.contains(n), "{n:?} outside the general cone over {w:?}");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_cone_of_a_narrow_region_holds_its_normals() {
        // Regions as narrow as a subdivision reaches, in u and in v, and without width: the normals and the point stay
        // in the bounds.
        for (b, us) in moving_blends() {
            for u in us {
                for width in [1e-3, 1e-6, 1e-9] {
                    check_surface_bounds(&b, Box2::new(Vec2::new(u, 0.4), Vec2::new(u + width, 0.4 + width)));
                }
                for line in [
                    Box2::new(Vec2::new(u, 0.4), Vec2::new(u, 0.9)),
                    Box2::new(Vec2::new(u, 0.4), Vec2::new(u + 0.1, 0.4)),
                ] {
                    let cone = b.normal_cone(line);
                    assert!(!cone.is_all(), "a line of the surface has normals over {line:?}");
                    assert!(cone.contains(b.normal(line.max.x, line.max.y)));
                }
            }
        }
    }

    #[test]
    fn the_cone_next_to_a_fold_far_from_the_origin_holds_the_normals() {
        // S_u all but along S_v: at v = 0 the circle runs along y, and the centre moves along y with a rise a millionth
        // of that. The rates keep their digits over a span of 10⁻⁷ a thousand millimetres from the origin, where the
        // rise between its control points lies below the rounding of the position.
        let rise = 1e-6;
        let radius = 20.0;
        let section = |y: f64, z: f64| SectionPoint {
            centre: Vec3::new(1000.0, 1000.0 + y, 1000.0 + z),
            x: Vec3::X * radius,
            y: Vec3::Y * radius,
            left: Vec2::ZERO,
            right: Vec2::ZERO,
        };
        let points: Vec<SectionPoint> = (0..PIECE_POINTS)
            .map(|k| {
                let s = k as f64 / PIECE_DEGREE as f64;
                section(0.3 * s, rise * (s + s * s))
            })
            .collect();
        let piece = Segment::polynomial(0.0, 1.0, &points);
        let (a, e) = (0.4, 0.4 + 1e-7);
        let rates = piece.hodograph();
        let exact = PieceRanges {
            range: (0.0, 1.0),
            points: std::array::from_fn(|k| points[k].shape().coordinates().map(Range::point)),
            rates: std::array::from_fn(|k| rates.points[k].shape().coordinates().map(Range::point)),
        };
        let net = SpanNet::of(&exact, a, e);
        let arc = QuarterArc::new(-1e-7, 1e-7);
        let cone = box_round().quarter_cone(&net, &arc);
        assert!(cone.half_angle() < 0.2, "the cone says something: {cone:?}");
        for i in 0..=SAMPLES {
            for j in 0..=SAMPLES {
                let u = a + (e - a) * f64::from(i) / f64::from(SAMPLES);
                let v = arc.start + (arc.end - arc.start) * f64::from(j) / f64::from(SAMPLES);
                let (p, rate) = (piece.value_and_derivative(u).0, rates.value_and_derivative(u).0);
                let (c, s) = (cos(v), sin(v));
                let su = rate.centre + rate.x * c + rate.y * s;
                let sv = p.y * c - p.x * s;
                let n = su.cross(sv).normalized().expect("not parallel");
                assert!(cone.contains(n), "{n:?} outside the cone at ({u}, {v})");
            }
        }
    }

    #[test]
    fn the_rates_of_a_span_are_the_derivative_of_its_points() {
        let b = box_round();
        let (t0, t1) = b.range();
        let knots = b.knots(t0, t1);
        let (lo, hi) = (knots[1], knots[2]);
        let (a, e) = (lo + (hi - lo) * 0.25, lo + (hi - lo) * 0.75);
        let net = b.span_net(a, e).expect("a span of the fit");
        let scale = PIECE_DEGREE as f64 / (e - a);
        for (k, rate) in net.rates.iter().enumerate() {
            let off = (net.points[k + 1] - net.points[k]) * scale - *rate;
            assert!(
                off.centre.length() + off.x.length() + off.y.length() <= 1e-9,
                "rate {k}: {rate:?}"
            );
            assert!(net.rate_rounding.value() > 0.0 && net.point_rounding.value() > 0.0);
        }
    }

    #[test]
    fn the_numerators_of_an_arc_give_the_circle() {
        let arc = QuarterArc::new(0.4, 0.4 + ANGLE_SPAN);
        for k in 0..=8 {
            let t = f64::from(k) / 8.0;
            let bernstein = [(1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t), t * t];
            let sum = |c: &[f64; ARC_POINTS]| c.iter().zip(&bernstein).map(|(c, b)| c * b).sum::<f64>();
            let w = sum(&arc.weights);
            let (c, s) = (sum(&arc.cosines) / w, sum(&arc.sines) / w);
            assert!((c * c + s * s - 1.0).abs() < 1e-14, "on the circle at {t}");
            let v = atan2(s, c);
            assert!((0.4..=0.4 + ANGLE_SPAN + 1e-14).contains(&v), "{v} within the arc");
        }
    }

    #[test]
    fn the_derivatives_of_a_cross_section_are_the_differences_of_its_neighbours() {
        let h = DIFFERENCE_STEP;
        for (b, us) in moving_blends() {
            for u in us {
                let s = solution_at(&b, u);
                let (lo, hi) = (
                    b.march(&s, u - h, 0).expect("near"),
                    b.march(&s, u + h, 0).expect("near"),
                );
                let d = 1.0 / (2.0 * h);
                // The second order of the system: x″ and B″ against the differences of x′ and B′.
                let (accel, ball_accel) = b.accelerations(&s).expect("regular");
                for (i, a) in accel.iter().enumerate() {
                    let want = (hi.rate[i] - lo.rate[i]) * d;
                    assert!(
                        (a - want).abs() <= DIFFERENCE_MATCH * (1.0 + want.abs()),
                        "x″[{i}] at {u}: {a} against {want}"
                    );
                }
                let want = (hi.ball_rate - lo.ball_rate) * d;
                assert!(
                    (ball_accel - want).length() <= DIFFERENCE_MATCH * (1.0 + want.length()),
                    "B″ at {u}: {ball_accel:?} against {want:?}"
                );
                // The motion of the point of the fit: M′, X′, Y′ and the rates of the contact points.
                let rate = b.section_rate(&s).expect("regular");
                let (p0, p1) = (
                    b.fit_point(&lo).expect("a section"),
                    b.fit_point(&hi).expect("a section"),
                );
                let want = (p1 - p0) * d;
                let off = rate - want;
                assert!(
                    off.dot(off) <= DIFFERENCE_MATCH * DIFFERENCE_MATCH * (1.0 + want.dot(want)),
                    "the rate of the section at {u}: {rate:?} against {want:?}"
                );
            }
        }
    }

    #[test]
    fn the_fit_is_the_exact_surface_and_carries_the_exact_contact_points() {
        // At many places of every span, between the nodes as well: the fit against the exact cross sections, the
        // circles by their bound over v and the contact points it carries, all within the accuracy of the fit and the
        // underestimation of a maximum measured at the middle of each span.
        for (b, _) in moving_blends() {
            let (t0, t1) = b.range();
            let knots = b.knots(t0, t1);
            let mut worst = (0.0_f64, 0.0_f64);
            for w in knots.windows(2) {
                for k in 0..=8 {
                    let u = w[0] + (w[1] - w[0]) * f64::from(k) / 8.0;
                    let s = solution_at(&b, u);
                    let fitted = b.fitted(u, 0)[0];
                    let deviation = BlendSurface::deviation(fitted, b.fit_point(&s).expect("a section"));
                    let [left, right] = b.contact_deviation(&fitted, &s);
                    worst = (worst.0.max(deviation), worst.1.max(left.max(right)));
                }
            }
            assert!(
                worst.0 <= FIT_MATCH && worst.1 <= FIT_MATCH,
                "{worst:?} over [{t0}, {t1}]"
            );
        }
    }

    #[test]
    fn a_ball_rolls_along_a_curve_as_the_tube_about_it_says() {
        // A plane z = 0 and a line along x at height 1 above y = 0: a ball of radius 3 on the plane with the line on
        // its surface has its centre at z = 3, at the distance 3 from the line, so y = √(9 − 4) = √5.
        let plane = Surface::Plane(crate::Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        ));
        let at = Vec3::new(0.0, 0.0, 1.0);
        let line = Curve::Line(Line::new(at, Vec3::X));
        let on_surface = PCurve::Line2(crate::Line2::new(Vec2::ZERO, Vec2::X));
        let cliff = CurveSupport::new(line.clone(), plane.clone(), on_surface, 0.0..10.0);
        let centre = Vec3::new(0.0, sqrt(5.0), 3.0);
        let seeds = [Vec2::new(0.0, centre.y), cliff.place(0.0, centre)];
        let edge = Curve::Line(Line::new(Vec3::new(0.0, 1.0, 0.5), Vec3::X));
        let blend = BlendSurface::new(
            BlendSupport::Surface(plane, NormalSide::Positive),
            BlendSupport::Curve(Arc::new(cliff)),
            Arc::new(BlendSection::Circular(Law::Constant(3.0))),
            edge,
            0.0,
            10.0,
            BlendStart::Section(0.0, seeds),
        )
        .expect("a blend");
        for u in [0.0, 2.5, 7.0, 10.0] {
            let c = blend.section_at(u).expect("a cross section");
            assert!(
                (c.ball - Vec3::new(u, centre.y, 3.0)).length() < 1e-9,
                "at {u}: {:?}",
                c.ball
            );
            assert!((c.contacts[1].position - Vec3::new(u, 0.0, 1.0)).length() < 1e-9);
            assert!((c.contacts[0].position - Vec3::new(u, centre.y, 0.0)).length() < 1e-9);
        }
        let (_, on_support, deviation) = blend
            .contact_pcurves(SupportSide::Right, 0.0, 10.0)
            .expect("the contact");
        assert!(deviation < crate::CARRIED_CONTACT_ACCURACY * 2.0, "{deviation}");
        assert!((on_support.eval(4.0) - Vec2::new(4.0, 0.0)).length() < 1e-6);
    }
}
