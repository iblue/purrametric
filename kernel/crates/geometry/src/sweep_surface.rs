//! The sweep surface: S(u, v) = M(v) · C(u), a profile curve C moved rigidly along a spine curve P and twisted about it
//! as it goes.
//!
//! The motion follows the frame of the spine by a fixed unit direction d: with T(v) = P′ / |P′| the unit tangent, the
//! binormal B(v) = (d − (d · T) T) / |d × T| is d made perpendicular to the tangent, and N(v) = B × T =
//! (d × T) / |d × T|; the frame F(v) maps local (x, y, z) to P(v) + x·N(v) + y·B(v) + z·T(v), also through an inflection. On a spine in a
//! plane across d, B = d along the whole spine and the frame does not turn about its tangent; along a helix about d the
//! frame is the screw motion about its axis. The twist turns the profile about the tangent by θ(v) = rate · s(at → v),
//! s the signed arc length of the spine from the parameter `at` at which the profile lies as given:
//! M(v) = F(v) · Rot_z(θ(v)) · F(at)⁻¹, so S(u, at) = C(u). A positive rate turns counterclockwise looking against the
//! direction of travel, a right-handed screw.
//!
//! The frame turned by the twist, F(v) · Rot_z(θ(v)), turns with the angular velocity ω = T × T′ + ((d · T) (T′ · N) /
//! |d × T|) · T + rate · |P′| · T (derivatives by v), in closed form from P′ and P″ (T × T′ = (P′ × P″) / |P′|²,
//! T′ · N = (P″ · N) / |P′|): every vector r fixed in it changes by r′ = ω × r. On a spine in a plane across d the
//! middle term vanishes and ω = ((P′ × P″) · d / |P′|²) · d + rate · P′.
//!
//! A spine without a direction of its own (a curve in space that is no helix) is followed by the frame that does not
//! turn about its tangent (rotation-minimizing): ω = T × T′ + rate · |P′| · T, the middle term taken away. It has no
//! closed form; it is the frame by a reference direction d across every tangent turned about T by
//! ψ(v) = −∫ (d · T) (T′ · N) / |d × T| ds, M(v) = F(v) · Rot_z(θ(v) + ψ(v)) · F(at)⁻¹, and ψ is kept per span as the
//! arc length is. On a spine in a plane it is the frame of the plane, which keeps its closed form. Where the tangents
//! turn so far that no direction lies across all of them, d changes along the spine ([`Reference`]): from one section
//! to the next such that the frame by d is the same on both sides of the change, so that F, ψ and M are continuous
//! there.
//!
//! A motion can also carry the profile without turning it at all ([`SweepMotion::translating`]): the frame is moved by
//! P(v) − P(at) and keeps its axes, here those of space, so that ω = 0 and S(u, v) = C(u) + P(v) − P(at), the
//! translational surface of the two curves. Every mixed derivative vanishes, and u and v may change places.
//!
//! The sweep of a profile along a curve with a twist is no analytic surface; this type is exact and computes from its
//! parts as the extrusion does: derivatives in closed form by the angular velocity of the frame, boxes and cones by
//! interval arithmetic from those of the profile and the spine, which shrink with the region; nothing is sampled. The
//! arc length of a spine without a closed form of it (an ellipse, a NURBS curve) is kept at the boundaries of its spans
//! in a deterministic cache, so that an evaluation integrates within one span only.

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::fmt;
use std::sync::Arc;

use pm_cache::{Cache, KeyedCache};
use pm_numerics::{
    ANGULAR_RESOLUTION, Antiderivative, Box2, Box3, Comparison, Jet, Jet3, JetScalar, LINEAR_RESOLUTION, LowerBound,
    MODEL_SPACING, Mat3, PARAMETER_RESOLUTION, Range, SolveError, Transform, UpperBound, Vec2, Vec3, atan2, binomial,
    clamp_exact, classify, compare_exact, compare_parameters, compare_with_tolerance, cross_of_ranges, equal_exact,
    is_sliver, larger_exact, largest_exact, residual_rounding_at, sin_cos, smaller_exact, sqrt, total_order_key,
};

use crate::approximation::{HigherDerivativeBounds, bounds_over_halves};

use crate::circle::Circle;
use crate::curve::{Curve, CurvePlane};
use crate::cylinder::Cylinder;
use crate::derivatives::{FOURTH_DERIVATIVES, MAX_DERIVATIVE_ORDER, NEXT_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::domain::{CurveDomain, Domain, DomainLimit, ParameterAxis, SurfaceSide};
use crate::eval::{CurveEval, DerivativeEnclosures, SurfaceEval};
use crate::frame::Frame;
use crate::line::Line;
use crate::line2::Line2;
use crate::normal_cone::NormalCone;
use crate::pcurve::PCurve;
use crate::periodic::periods_from;
use crate::piece_memo::PieceMemo;
use crate::row_fit::FitRun;
use crate::singularity::{Singularity, SingularityKind, across, canonical, lines_in, seams_in};
use crate::surface::Surface;
use crate::surface_curve::{SurfaceCurve, Winding};
use crate::torus::Torus;
use crate::wave::Wave;

/// The largest angle by which the frame of a sweep surface turns over one span in v, by the twist or with the tangent of
/// the spine: a quarter period, as the angle spans of a cylinder, so that a span sees at most one extreme of each
/// coordinate of the turning frame and its box and cone stay tight. Depends on nothing else.
pub const SWEEP_SPAN_ANGLE: f64 = FRAC_PI_2;

/// How often the cells of a profile curve and of a part of the spine are halved at most in the search for the side a
/// motion carries a profile to ([`SweepMotion::plane_crossing`]): 2⁻¹² of the curve and of the part, finer than a profile
/// that comes within the tolerance of a fold (the centre of curvature, the plane of its own side lines) needs to be told
/// from one that reaches it; a cell that is still not clear of it counts as folding. Depends on nothing else.
pub const FOLD_HALVINGS: usize = 12;

/// A piece of a profile as [`SweepMotion::plane_crossing`] decides on it: a curve over a range of its parameter, in the
/// world where the profile lies.
///
/// Invariant: `t0` < `t1` are finite parameters within the domain of `curve`. Established by the caller.
#[derive(Clone, Debug)]
pub struct CarriedCurve {
    /// The curve, where the profile lies.
    pub curve: Curve,
    /// The start of the range of the parameter.
    pub t0: f64,
    /// The end of the range of the parameter.
    pub t1: f64,
    /// Whether the surface the curve sweeps stays regular where its points move along the plane of the profile, whatever
    /// the direction of the curve: a curve whose surface is analytic (a surface of revolution), whose regularity does not
    /// depend on the velocity crossing the curve.
    pub analytic: bool,
}

/// The side of the plane of a profile to which a motion carries its points ([`SweepMotion::plane_crossing`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlaneCrossing {
    /// Every point moves forward through the plane, along its normal as it turns with the frame.
    Forward,
    /// Every point moves backward through the plane.
    Backward,
    /// No point leaves the plane: every point moves along it, across its curve, where the surface it sweeps is regular
    /// (a flat ribbon in the plane of the profile).
    Along,
    /// A point moves forward and another backward, or one comes to rest or moves along its own curve: the surface folds.
    Folds,
}

/// The target to which the turn ψ of a rotation-minimizing frame against the frame by its reference direction is
/// integrated over a span ([`Binormal::Minimizing`]): a tenth of the angular resolution, so that the frame stands within
/// the angular resolution of its exact place. Depends on [`ANGULAR_RESOLUTION`].
const SWEEP_TURN_TARGET: f64 = ANGULAR_RESOLUTION / 10.0;

/// The widest half angle of the cone of the tangents of a spine across whose axis a direction is a reference for a
/// rotation-minimizing frame ([`SweepMotion::has_reference`]): 85°. The frame by the direction turns about T by up to
/// the cotangent of the angle left between it and a tangent, here 5°, times the turn of the tangent, about 11 times: ψ
/// stays a smooth function of the length whose integral converges in few pieces. Up to the right angle that turn grows
/// without bound. Depends on nothing else.
const REFERENCE_CONE: f64 = 17.0 / 36.0 * PI;

/// The widest half angle of the cone of the tangents over one section of a spine whose tangents have no direction
/// across all of them ([`Reference::Sections`]): 45°. The frame by the direction of the section then turns about T by
/// at most as much as the tangent turns (the tangent of 45°), so that the bounds of that turn, which the enclosures of
/// the surface take, stay of the order of the curvature. A narrower cone gives more sections and hardly tighter bounds,
/// a wider one bounds that grow without limit towards the right angle. Depends on nothing else.
const SECTION_CONE: f64 = PI / 4.0;

/// How far beyond its range, in lengths of the range, a rotation-minimizing frame is kept at most
/// ([`SweepMotion::reach`]): far enough for whoever takes the surface on beyond its ends to cut it with a neighbour.
/// Depends on nothing else.
const REFERENCE_REACH: f64 = 8.0;

/// How often [`REFERENCE_REACH`] is halved at most, from the length of the section at the end of the range on, in the
/// search for the part beyond the range over which its direction keeps its angle: down to a thirty-second of that
/// section, below which the motion ends with its range. Depends on [`REFERENCE_REACH`].
const REFERENCE_HALVINGS: i32 = 8;

/// The most halvings in v of a region whose bounds of the derivatives of a sweep surface, from interval arithmetic on
/// the angular velocity of its frame, are unbounded or, for the first ones, lie far above the derivative
/// ([`SurfaceEval::higher_derivative_bounds`], [`SurfaceEval::derivative_bounds`]): over a
/// range on which the tangent of the spine turns far the box of P′ holds the origin and |P′|², which the turn of the
/// tangent divides by, encloses 0 though the spine has a tangent everywhere. 6 halvings, 64 pieces, leave less than
/// 6° of a full turn of the tangent per piece, over which the box of P′ stays far from the origin. Depends on nothing
/// else.
const SWEEP_BOUND_HALVINGS: usize = 6;

/// How the profile of a sweep surface turns about the tangent of its spine.
///
/// # Cost
/// 16 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Twist {
    /// A rate in radians per length of the spine: θ = rate · s.
    Rate(f64),
    /// `turns` whole turns over `runs` periods of a closed spine: θ = 2π · turns · s / (runs · L) with L the length of
    /// a period, so that the surface closes in v after `runs` periods exactly, by its structure, not by the rounding of
    /// a rate. More than one run is a profile that a part of a turn maps onto itself: a rectangle by half a turn around
    /// a ring, a band of Möbius, runs twice around, one side face after the other.
    Turns {
        /// The whole turns of the frame.
        turns: i32,
        /// The periods of the spine, at least one.
        runs: u32,
    },
}

/// The surface `profile` sweeps along `spine` with `twist` (see the module); u is the parameter of the profile, v that
/// of the spine.
///
/// Invariant: those of its [`SweepMotion`]; the profile is no curve on a surface. Established by
/// [`SweepSurface::new`]. The surface is regular
/// (S_u × S_v ≠ 0) where it is used, which its creator establishes, as for the extrusion: e.g. a profile perpendicular
/// to the spine is regular where 1 − κ·x ≠ 0 with κ the curvature of the spine and x the coordinate along N.
///
/// # Cost
/// The profile, the spine and the profile in the frame at `at`, behind the `Arc` of [`Surface::Sweep`], and per span of
/// a spine without a closed arc length an entry of 16 bytes and its arc length as polynomials, 160 bytes each, once
/// evaluated there. An evaluation costs one of the profile, the derivatives of the spine one order higher and its arc
/// length: O(1) on a line and a circle, a lookup and a polynomial on an ellipse or a NURBS curve.
#[derive(Clone, Debug)]
pub struct SweepSurface {
    profile: Curve,
    motion: SweepMotion,
    /// The profile in the frame of the spine at `at`: x along N, y along B, z along T.
    local: Curve,
    /// The enclosures and the approximations of the pieces of the range the searches asked for ([`PieceMemo`]).
    pub(crate) memo: PieceMemo,
}

/// The motion of a sweep: the frame of the spine by a fixed direction (see the module), turned by the twist, from the
/// parameter `at` of the spine on. M(v) = F(v) · Rot_z(θ(v)) · F(at)⁻¹ carries what lies at v = `at` to v. For a sweep
/// surface and for whoever places a profile along a path.
///
/// Invariant: the directions of `reference` are unit vectors, and no tangent of the spine is parallel to the one that
/// holds there (|d × T| > 0 over the domain of the spine); `binormal` is [`Binormal::Fixed`] only where the spine lies
/// in a plane across its one direction ([`Binormal::of`]), [`Binormal::Minimizing`] only along a spine in no plane, the
/// direction across the axis of the tangent cone over the range it is used on, and parallel to no tangent over `reach`,
/// which holds that range and is everything for every other frame; `reference` has sections only for
/// [`Binormal::Minimizing`]; for [`Binormal::Still`] the direction is that of z, of which nothing is taken, and the
/// twist is none; the spine has a tangent everywhere in its domain and its fourth and fifth derivatives in closed form
/// ([`Curve::has_higher_derivatives`]: a line, a circle, an ellipse, a NURBS curve, a helix), which the third and
/// fourth derivatives of a surface need; `Twist::Turns` only with a closed spine. Established by [`SweepMotion::new`],
/// the tangents not parallel to the direction by its caller, by [`SweepMotion::minimizing`] and by
/// [`SweepMotion::translating`].
///
/// # Cost
/// The spine and 72 bytes; per section of a reference that changes 32 bytes; per span of a spine without a closed arc
/// length an entry of 16 bytes and its arc length as polynomials, 160 bytes each, once evaluated there; for a
/// rotation-minimizing frame as much again for ψ, per part of a span in one section; per bounded span asked for its
/// spans in v the boundaries inside it, 8 bytes each. A place on it costs the derivatives of the spine one order higher
/// than asked and its arc length: O(1) on a line and a circle, a lookup and a polynomial on an ellipse or a NURBS
/// curve; with sections of the reference a binary search among them.
#[derive(Clone, Debug)]
pub struct SweepMotion {
    spine: Curve,
    /// The direction the frame takes its axes from.
    reference: Reference,
    binormal: Binormal,
    at: f64,
    twist: Twist,
    /// The range of v over which `reference` serves the frame ([`SweepMotion::reach`]).
    reach: Range,
    /// The arc length of the spine from `at`, where it has no closed form.
    length: SpineIntegral,
    /// The turn ψ of a rotation-minimizing frame against the frame by its reference direction, from `at`.
    turn: SpineIntegral,
    /// Per bounded span of the spine, keyed by the bits of its start, the boundaries inside it where the surface
    /// divides it ([`SweepMotion::division`]).
    divisions: KeyedCache<i64, Arc<[f64]>>,
}

/// An integral of a function along the spine of a motion from its start `at` ([`SweepMotion::integral_to`]), kept at the
/// boundaries of the spans of the spine and as polynomials within them, so that an evaluation integrates within one span
/// only.
///
/// # Cost
/// Per span boundary between `at` and a place asked for an entry of 16 bytes, per span asked for its integral as
/// polynomials, about 160 bytes.
#[derive(Clone, Debug)]
struct SpineIntegral {
    /// Per span boundary b of the spine above `at`, keyed by its bits, the integral from `at` to b.
    ahead: KeyedCache<i64, f64>,
    /// Per span boundary b of the spine below `at`, keyed by its bits, the integral from b to `at`.
    behind: KeyedCache<i64, f64>,
    /// Per span of the spine, keyed by the bits of its start, the integral from there along it.
    within: KeyedCache<i64, Arc<Antiderivative>>,
    /// The integral over a period of a closed spine.
    period: Cache<f64>,
}

impl SpineIntegral {
    /// An integral of which nothing is kept yet.
    fn new() -> SpineIntegral {
        SpineIntegral {
            ahead: KeyedCache::new(),
            behind: KeyedCache::new(),
            within: KeyedCache::new(),
            period: Cache::new(),
        }
    }
}

/// A function along the spine that a motion integrates from its start ([`SweepMotion::integral_to`]), with how it is
/// integrated over a whole span and where the spine has no bounded span.
trait AlongSpine {
    /// The function at the parameter `t` of the spine.
    fn at(&self, t: f64) -> f64;
    /// The integral over the whole span [a, b].
    fn over(&self, a: f64, b: f64) -> f64;
    /// The signed integral from `from` to `to` on a span without a bound, which is not kept.
    fn between(&self, from: f64, to: f64) -> f64;
    /// The absolute target to which the polynomials of the integral over the span [lo, hi] hold it.
    fn target(&self, lo: f64, hi: f64) -> f64;
    /// The span that holds `v` and over which the function is smooth: one of the spine or a part of it.
    fn span_at(&self, v: f64) -> (f64, f64);
    /// The boundaries of those spans that meet [a, b], ascending, with a and b.
    fn spans(&self, a: f64, b: f64) -> Vec<f64>;
    /// The integral over the span [lo, hi] as polynomials, to the target of the function over the span.
    fn integral(&self, lo: f64, hi: f64) -> Result<Antiderivative, SolveError> {
        Antiderivative::of(|t| self.at(t), lo, hi, self.target(lo, hi))
    }
    /// The part of the spine over which the function is integrated; everything unless it says otherwise.
    fn reach(&self) -> Range {
        Range::ALL
    }
    /// What the integral grows by, besides the function, over each whole period of a closed spine from the start on.
    fn jump(&self) -> f64 {
        0.0
    }
}

/// The speed of the spine, |P′|: its arc length.
struct Speed<'a>(&'a Curve);

impl AlongSpine for Speed<'_> {
    fn at(&self, t: f64) -> f64 {
        self.0.derivative(t).length()
    }

    /// The length of the span ([`CurveEval::length`]), in closed form where the spine has one.
    fn over(&self, a: f64, b: f64) -> f64 {
        self.0
            .length(a, b)
            .expect("the spine is regular, so the quadrature of its speed converges over a span")
    }

    fn between(&self, from: f64, to: f64) -> f64 {
        self.0
            .arc_length_from(from, to, 0)
            .expect("the spine is regular, so the quadrature of its speed converges over a span")[0]
    }

    /// The parameter resolution of the chord of the span, at least the spacing of the model.
    fn target(&self, lo: f64, hi: f64) -> f64 {
        larger_exact(
            PARAMETER_RESOLUTION * self.0.eval(lo).dist(self.0.eval(hi)),
            MODEL_SPACING,
            "a target and its floor, the larger of which the integral meets; a tie changes nothing",
        )
    }

    fn span_at(&self, v: f64) -> (f64, f64) {
        self.0.span_at(v)
    }

    fn spans(&self, a: f64, b: f64) -> Vec<f64> {
        self.0.spans(a, b)
    }
}

/// The turn of the frame by the reference direction d about T per parameter, negated: −(d · T)(T′ · N) / |d × T| =
/// −(d · P′)·((P′ × P″) · d) / (|P′|·|d × P′|²), whose integral is ψ, the turn of a rotation-minimizing frame against
/// it ([`Binormal::Minimizing`]).
struct Spin<'a>(&'a SweepMotion);

impl Spin<'_> {
    /// How far P′ may lie from the exact one by rounding ([`residual_rounding_at`]) anywhere on [lo, hi], a part of a
    /// span of the spine. It comes from terms as large as the speed anywhere on the part, whose rounding it keeps also
    /// where the spine is slow, and from differences of coordinates over the width of the span, whose rounding is all
    /// that is left of them over a very short one.
    fn rounding_of_derivative(&self, lo: f64, hi: f64) -> f64 {
        let spine = &self.0.spine;
        let fastest = spine.derivative_bound(lo, hi).unwrap_or(0.0);
        let (from, to) = spine.span_at(lo + (hi - lo) / 2.0);
        residual_rounding_at(fastest) + residual_rounding_at(spine.eval(lo).length()) / (to - from)
    }

    /// The rate at `t`, and how far it may lie from the exact one where P′ is known to `rounding`.
    ///
    /// The rate is the cosine of the angle between d and T times the rate (P′ × P″) · d / |d × P′|² at which T turns
    /// about d, at most |P″| / |d × P′|. The rounding e of P′ changes the cosine by e / |P′|, the numerator by
    /// e · |P″| and the denominator |d × P′|² by 2 · e · |d × P′|: in sum the rate changes by at most
    /// 4 · e · |P″| / |d × P′|². That is large where the spine is slow because it turns round on a short way, also
    /// where the rate itself passes 0.
    fn known_to(&self, t: f64, rounding: f64) -> (f64, f64) {
        /// The changes above added up, each at most e · |P″| / |d × P′|² but the last, which is twice that.
        const CHANGES: f64 = 4.0;
        let d = self.0.spine.derivatives(t, 2);
        let (p1, p2, direction) = (d.at(1), d.at(2), self.0.reference.at(t));
        let across = direction.cross(p1);
        let across = across.dot(across);
        (
            -direction.dot(p1) * p1.cross(p2).dot(direction) / (p1.length() * across),
            CHANGES * rounding * p2.length() / across,
        )
    }
}

impl AlongSpine for Spin<'_> {
    fn at(&self, t: f64) -> f64 {
        self.known_to(t, 0.0).0
    }

    fn over(&self, a: f64, b: f64) -> f64 {
        self.between(a, b)
    }

    fn between(&self, from: f64, to: f64) -> f64 {
        let range = Range::spanning(from, to);
        let (lo, hi) = (range.lo(), range.hi());
        if compare_exact(lo, hi, "the ends of a range, empty where they are the same") == Ordering::Equal {
            return 0.0;
        }
        let integral = self
            .integral(lo, hi)
            .expect("the spine is regular, so the integral of a smooth function of it converges")
            .value(hi);
        match compare_exact(to, from, "the ends of a range, given") {
            Ordering::Less => -integral,
            Ordering::Equal | Ordering::Greater => integral,
        }
    }

    /// [`SWEEP_TURN_TARGET`], at least the angle the rounding of the coordinates ([`residual_rounding_at`]) stands for
    /// over the chord: over a span of a spline a ten-thousandth of a millimetre long the tangents are known no better,
    /// and no quadrature of their turn meets a finer target.
    fn target(&self, lo: f64, hi: f64) -> f64 {
        let (from, to) = (self.0.spine.eval(lo), self.0.spine.eval(hi));
        let known = residual_rounding_at(from.length()) / from.dist(to);
        if known.is_finite() {
            larger_exact(
                SWEEP_TURN_TARGET,
                known,
                "a target and its floor, the larger of which the integral meets; a tie changes nothing",
            )
        } else {
            SWEEP_TURN_TARGET
        }
    }

    /// The span of the spine that holds `v`, cut at the changes of the reference, across which the rate jumps.
    fn span_at(&self, v: f64) -> (f64, f64) {
        let (lo, hi) = self.0.spine.span_at(v);
        let section = self.0.reference.section_at(v).range;
        Range::new(lo, hi)
            .meet_exact(section)
            .map_or((lo, hi), |part| part.ends())
    }

    fn spans(&self, a: f64, b: f64) -> Vec<f64> {
        let mut bounds = self.0.spine.spans(a, b);
        let changes = self.0.reference.changes(Range::new(a, b));
        if !changes.is_empty() {
            bounds.extend(changes);
            bounds.sort_by_key(|&v| total_order_key(v));
            bounds.dedup();
        }
        bounds
    }

    /// To the target as far as the rate is known where P′ is ([`Spin::rounding_of_derivative`]).
    fn integral(&self, lo: f64, hi: f64) -> Result<Antiderivative, SolveError> {
        let rounding = self.rounding_of_derivative(lo, hi);
        Antiderivative::of_known(|t| self.known_to(t, rounding), lo, hi, self.target(lo, hi))
    }

    /// [`SweepMotion::reach`]: beyond it a tangent may be parallel to the direction, where the rate has no bound.
    fn reach(&self) -> Range {
        self.0.reach
    }

    /// The turn from the frame by the first section to that by the last where a round of a closed spine ends
    /// ([`Round::turn`]).
    fn jump(&self) -> f64 {
        self.0.reference.round().map_or(0.0, |round| round.turn)
    }
}

/// The direction d from which the frame of a motion takes its axes ([`SweepMotion::axes`]), along its spine.
///
/// # Cost
/// 24 bytes, and 32 bytes per section behind the `Arc`.
#[derive(Clone, Debug)]
enum Reference {
    /// One direction along the whole spine.
    Whole(Vec3),
    /// A direction per section of the spine, for a rotation-minimizing frame ([`Binormal::Minimizing`]) along a spine
    /// whose tangents turn too far for one ([`REFERENCE_CONE`]).
    Sections(Arc<Sections>),
}

/// The sections of a spine with a reference direction each ([`Reference::Sections`]).
///
/// Invariant: at least one section, ascending by `start`; the tangents over a section lie in a cone of at most
/// [`SECTION_CONE`] about an axis across its direction; at the start of every section but the first the frame by its
/// direction is that by the direction of the section before. Established by [`Sections::over`], kept by
/// [`Sections::image`].
///
/// # Cost
/// 32 bytes per section. A place is found by a binary search.
#[derive(Debug, PartialEq)]
struct Sections {
    sections: Vec<Section>,
    /// Where the sections go once around a closed spine and on from there; none along a part of a spine, whose first
    /// section reaches back and whose last one reaches on without end.
    round: Option<Round>,
}

/// A section of a spine with one reference direction ([`Sections`]); it ends where the next one starts.
#[derive(Clone, Copy, Debug)]
struct Section {
    /// The parameter of the spine at which it starts.
    start: f64,
    /// Its reference direction.
    direction: Vec3,
}

impl PartialEq for Section {
    fn eq(&self, o: &Section) -> bool {
        self.start.to_bits() == o.start.to_bits()
            && equal_exact(
                &self.direction,
                &o.direction,
                "the stored directions of two definitions, the same values or not",
            )
    }
}

/// How the sections of a reference repeat along a closed spine: from the start of the first section on, a period of the
/// spine per round.
#[derive(Clone, Copy, Debug)]
struct Round {
    /// The period of the spine.
    period: f64,
    /// The angle about the tangent at the start of the first section from the normal of the frame by its direction to
    /// that by the direction of the last section, in (−π, π]: by it the turn ψ against the frame by the direction jumps
    /// where a round ends, so that the frame that does not turn about the tangent is continuous there.
    turn: f64,
}

impl PartialEq for Round {
    fn eq(&self, o: &Round) -> bool {
        self.period.to_bits() == o.period.to_bits() && self.turn.to_bits() == o.turn.to_bits()
    }
}

/// The section of a reference that holds a parameter ([`Reference::section_at`]).
#[derive(Clone, Copy, Debug)]
struct SectionAt {
    /// The range of the parameter over which the direction holds.
    range: Range,
    /// The direction.
    direction: Vec3,
    /// The number of the section.
    index: usize,
    /// The rounds of a closed spine from its first section on, 0 along a part of a spine.
    round: f64,
}

/// N = (d × T) / |d × T| for the reference direction d and the unit tangent T ([`SweepMotion::axes`]).
///
/// # Preconditions
/// The tangent is not parallel to the direction.
fn normal_by(direction: Vec3, tangent: Vec3) -> Vec3 {
    direction
        .cross(tangent)
        .normalized()
        .expect("no tangent of the spine of a sweep is parallel to its direction")
}

impl Reference {
    /// The section that holds the parameter `v`; for one direction the whole spine.
    ///
    /// # Cost
    /// O(1), with sections a binary search.
    fn section_at(&self, v: f64) -> SectionAt {
        match self {
            Reference::Whole(direction) => SectionAt {
                range: Range::ALL,
                direction: *direction,
                index: 0,
                round: 0.0,
            },
            Reference::Sections(sections) => sections.at(v),
        }
    }

    /// The direction at the parameter `v`.
    ///
    /// # Cost
    /// That of [`Reference::section_at`].
    fn at(&self, v: f64) -> Vec3 {
        match self {
            Reference::Whole(direction) => *direction,
            Reference::Sections(sections) => sections.at(v).direction,
        }
    }

    /// The sections that meet `range`, ascending: the one that holds its start and every one that starts before its
    /// end.
    ///
    /// # Cost
    /// That of [`Reference::section_at`] and O(1) per section.
    fn sections_over(&self, range: Range) -> Vec<SectionAt> {
        let mut out = vec![self.section_at(range.lo())];
        if let Reference::Sections(sections) = self {
            let ends_before = |section: &SectionAt| {
                compare_exact(
                    section.range.hi(),
                    range.hi(),
                    "the end of a section against the end of a range, both exact parameters",
                ) == Ordering::Less
            };
            while let Some(last) = out.last().filter(|s| ends_before(s)) {
                out.push(sections.after(last));
            }
        }
        out
    }

    /// The parameters strictly inside `range` at which the direction changes, ascending.
    fn changes(&self, range: Range) -> Vec<f64> {
        self.sections_over(range)
            .windows(2)
            .map(|pair| pair[1].range.lo())
            .filter(|&v| {
                compare_exact(v, range.lo(), "the start of a section against that of a range") == Ordering::Greater
            })
            .collect()
    }

    /// How the sections repeat along a closed spine; none for one direction and along a part of a spine.
    fn round(&self) -> Option<Round> {
        match self {
            Reference::Whole(_) => None,
            Reference::Sections(sections) => sections.round,
        }
    }

    /// The reference of the image of the motion under the similarity `t` along the image `spine` of its spine, `factor`
    /// the factor of its parameter ([`SweepMotion::similar`]): the images of the directions, which give the image of
    /// the frame, its normal turned round by a reflection, along the whole spine alike.
    fn image(&self, t: &Transform, factor: f64, spine: &Curve) -> Reference {
        match self {
            Reference::Whole(direction) => Reference::Whole(t.apply_direction(*direction)),
            Reference::Sections(sections) => Reference::Sections(Arc::new(Sections {
                sections: sections
                    .sections
                    .iter()
                    .map(|s| Section {
                        start: s.start * factor,
                        direction: t.apply_direction(s.direction),
                    })
                    .collect(),
                round: sections.round.map(|round| Round {
                    period: spine.period().expect("the image of a closed spine is closed"),
                    turn: if t.is_mirror() { -round.turn } else { round.turn },
                }),
            })),
        }
    }
}

impl Sections {
    /// The sections along `spine` from `from` on up to `to`: the range halved until the tangents over each part lie in
    /// a cone of at most [`SECTION_CONE`] ([`Curve::parts_within_cone`]); none where that has no parts. The first
    /// direction is any one across the axis of its cone. Each other one is the direction across the axis a of its cone
    /// in the plane of the tangent and the binormal B of the section before at the place where it starts, on the side
    /// of B: N × a for N the normal there, with its sign. So N is the normal of the new frame there too.
    ///
    /// # Parameters
    /// - `spine`: the spine, in no plane.
    /// - `(from, to)`: the range, `from` < `to`; a whole period from `from` on for a `period`.
    /// - `period`: the period with which the sections repeat along a closed spine; none along a part of a spine.
    ///
    /// # Cost
    /// A tangent cone per halving, two evaluations of the tangent per section.
    fn over(spine: &Curve, (from, to): (f64, f64), period: Option<f64>) -> Option<Sections> {
        let tangent = |v: f64| {
            spine
                .derivative(v)
                .normalized()
                .expect("the spine of a sweep has a tangent everywhere")
        };
        let mut sections: Vec<Section> = Vec::new();
        for (range, cone) in spine.parts_within_cone(from, to, SECTION_CONE)? {
            let axis = cone.axis();
            let direction = match sections.last() {
                None => axis.any_perpendicular(),
                Some(before) => {
                    let at = tangent(range.lo());
                    let normal = normal_by(before.direction, at);
                    let across = normal
                        .cross(axis)
                        .normalized()
                        .expect("the axis of a cone narrower than a right angle about a tangent is not across it");
                    match compare_exact(
                        across.dot(at.cross(normal)),
                        0.0,
                        "the cosine of an angle that differs from 0 or 180° by at most that of the cone, far from 0",
                    ) {
                        Ordering::Less => -across,
                        Ordering::Equal | Ordering::Greater => across,
                    }
                }
            };
            sections.push(Section {
                start: range.lo(),
                direction,
            });
        }
        let round = period.map(|period| {
            let at = tangent(from);
            let (first, last) = (sections[0], sections[sections.len() - 1]);
            Round {
                period,
                turn: normal_by(first.direction, at).angle_about(normal_by(last.direction, at), at),
            }
        });
        Some(Sections { sections, round })
    }

    /// The section that holds `v`: along a part of a spine the first one also before its start.
    fn at(&self, v: f64) -> SectionAt {
        // The rounds are counted as the integrals along the spine count their periods, by the same formula from the
        // same start, so that the direction and the turn against it change at the same place.
        let (round, place) = match self.round {
            Some(Round { period, .. }) => {
                let round = -periods_from(v, self.sections[0].start, period);
                (round, v - round * period)
            }
            None => (0.0, v),
        };
        let started = self.sections.partition_point(|s| {
            compare_exact(s.start, place, "the start of a section against a parameter") != Ordering::Greater
        });
        self.section(started.max(1) - 1, round)
    }

    /// The section after `section`.
    ///
    /// # Preconditions
    /// `section` is not the last one along a part of a spine, which has no end.
    fn after(&self, section: &SectionAt) -> SectionAt {
        if section.index + 1 < self.sections.len() {
            self.section(section.index + 1, section.round)
        } else {
            self.section(0, section.round + 1.0)
        }
    }

    /// The section number `index` in the round `round`.
    fn section(&self, index: usize, round: f64) -> SectionAt {
        let start = |index: usize| self.sections[index].start;
        let ends = match self.round {
            Some(Round { period, .. }) => {
                let end = if index + 1 < self.sections.len() {
                    start(index + 1) + round * period
                } else {
                    start(0) + (round + 1.0) * period
                };
                (start(index) + round * period, end)
            }
            None => (
                if index == 0 { f64::NEG_INFINITY } else { start(index) },
                self.sections.get(index + 1).map_or(f64::INFINITY, |next| next.start),
            ),
        };
        SectionAt {
            range: Range::new(ends.0, ends.1),
            direction: self.sections[index].direction,
            index,
            round,
        }
    }
}

/// How the frame of a sweep takes its binormal B from the direction d of its motion, decided once when the motion is
/// made ([`Binormal::of`]). The first two have the same axes ([`SweepMotion::axes`]); the first computes the angular
/// velocity in the closed form of a plane spine, which is cheaper and gives tighter bounds, and which differs from
/// that of the second by the lean of the tangents on the plane.
///
/// # Cost
/// 1 byte, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Binormal {
    /// The spine lies in a plane across d: B = d and N = d × T along the whole spine where its tangents lie in the
    /// plane, and the frame turns about d alone, by the signed curvature of the spine in its plane.
    Fixed,
    /// Any spine: B = (d − (d · T) T) / |d × T| and N = (d × T) / |d × T|, turning with the tangent.
    Turning,
    /// The frame that does not turn about the tangent (rotation-minimizing, [`SweepMotion::minimizing`]) along a spine in
    /// no plane: the frame of [`Binormal::Turning`] by d, here a reference across every tangent of the spine, turned
    /// about T by ψ(v) = −∫ (d · T)(T′ · N) / |d × T| ds from `at` to v, which takes away its turn about T. Its angular
    /// velocity is T × T′; ψ is kept per span of the spine as its arc length is. Where the coordinates of the motion
    /// refer to the axes of the frame, they are those of the frame by d, and ψ turns the profile against them as the
    /// twist does ([`SweepMotion::twist_range`]).
    Minimizing,
    /// The frame that does not turn at all ([`SweepMotion::translating`]): its axes are those of space along the whole
    /// spine, whatever the tangent, so that T is none of them. Without a twist.
    Still,
}

impl Binormal {
    /// How `spine` takes its binormal from `direction`: [`Binormal::Fixed`] where it lies in a plane across it
    /// ([`Curve::plane`] within the linear resolution), the normal of that plane parallel to `direction`, or, where the
    /// spine is straight, its tangent at `at` perpendicular to `direction`, both within the angular resolution over
    /// the lever 1, the resolution to which the axes of a frame are perpendicular ([`Frame::from_axes`]);
    /// [`Binormal::Turning`] otherwise.
    ///
    /// # Preconditions
    /// `direction` is a unit vector; the spine has a tangent at `at`.
    ///
    /// # Cost
    /// That of [`Curve::plane`]: O(1), for a NURBS curve O(control points).
    fn of(spine: &Curve, direction: Vec3, at: f64) -> Binormal {
        let across = match spine.plane(LINEAR_RESOLUTION) {
            CurvePlane::Straight => {
                let tangent = spine
                    .derivative(at)
                    .normalized()
                    .expect("the spine of a sweep has a tangent everywhere");
                match tangent.side_within(direction, 1.0, ANGULAR_RESOLUTION) {
                    Comparison::Within => true,
                    Comparison::Less | Comparison::Greater => false,
                }
            }
            CurvePlane::In(plane) => plane.frame().z().is_parallel_within(direction, 1.0, ANGULAR_RESOLUTION),
            CurvePlane::Spatial => false,
        };
        if across { Binormal::Fixed } else { Binormal::Turning }
    }
}

/// Two sweep surfaces are the same if their definitions are; what is kept follows from them.
impl PartialEq for SweepSurface {
    fn eq(&self, o: &SweepSurface) -> bool {
        self.profile == o.profile && self.motion == o.motion
    }
}

/// Two references are the same if their directions are, and with sections the places where those change.
impl PartialEq for Reference {
    fn eq(&self, o: &Reference) -> bool {
        match (self, o) {
            (Reference::Whole(a), Reference::Whole(b)) => {
                equal_exact(a, b, "the stored directions of two definitions, the same values or not")
            }
            (Reference::Sections(a), Reference::Sections(b)) => a == b,
            (Reference::Whole(_), Reference::Sections(_)) | (Reference::Sections(_), Reference::Whole(_)) => false,
        }
    }
}

/// Two motions are the same if their definitions are, the kind of their frame among them: with one direction, the frame
/// by it and the frame that does not turn about the tangent differ. What is kept follows from them.
impl PartialEq for SweepMotion {
    fn eq(&self, o: &SweepMotion) -> bool {
        self.spine == o.spine
            && self.binormal == o.binormal
            && self.reference == o.reference
            && self.at.to_bits() == o.at.to_bits()
            && equal_exact(
                &self.reach.ends(),
                &o.reach.ends(),
                "the stored reaches of two definitions, the same values or not",
            )
            && equal_exact(
                &self.twist,
                &o.twist,
                "the stored twists of two definitions, the same values or not",
            )
    }
}

/// A motion that turns at constant rates in the axes N, B and T of its frame ([`SweepMotion::steady`]): along its spine
/// T′ = α·N and N′ = −α·T, B stays, and the twist turns what is carried about T by `twist` · (v − `at`).
///
/// # Cost
/// 136 bytes, no heap.
pub(crate) struct SteadyMotion {
    /// The spine and the axes along it.
    pub path: SteadyPath,
    /// The rate of the twist per unit of the parameter of the spine.
    pub twist: f64,
    /// The parameter of the spine at which the profile lies as given.
    pub at: f64,
}

/// The spine of a [`SteadyMotion`] with the axes of the frame along it.
pub(crate) enum SteadyPath {
    /// Along `origin` + v·T with the constant axes N, B and T (α = 0).
    Line {
        /// The point at v = 0.
        origin: Vec3,
        /// N, B and T, of which T is the unit direction of the line.
        axes: [Vec3; 3],
    },
    /// Around `centre` + `radius` · (cos v · x + sin v · y) with T = cos v · y − sin v · x, B constant and N = B × T.
    Circle {
        /// The centre.
        centre: Vec3,
        /// The directions x and y of the circle at v = 0 and a quarter turn later.
        directions: [Vec3; 2],
        /// The radius.
        radius: f64,
        /// B, the direction of the motion.
        binormal: Vec3,
        /// α: 1 where the circle runs counterclockwise about B, −1 where it runs clockwise.
        sense: f64,
    },
}

/// The frame of the motion at one v, with the derivatives the surface needs: the spine and its derivatives, the turned
/// axes c1 = cos θ·N + sin θ·B, c2 = −sin θ·N + cos θ·B and c3 = T (the axes of space for a frame that does not turn at
/// all, [`Binormal::Still`]), and the angular velocity ω of the frame with the twist
/// ([`angular_velocity`]) with its derivatives, by which every vector fixed in the frame changes: r′ = ω × r.
struct Moving {
    point: [Vec3; MAX_DERIVATIVE_ORDER + 1],
    c1: Vec3,
    c2: Vec3,
    c3: Vec3,
    omega: [Vec3; MAX_DERIVATIVE_ORDER],
}

impl Moving {
    /// The vector with the local coordinates `x` (along c1, c2, c3) and its derivatives by v up to `order`, as a vector
    /// fixed in the frame: r′ = ω × r, r″ = ω′ × r + ω × r′, r‴ = ω″ × r + 2·ω′ × r′ + ω × r″.
    fn carried(&self, x: Vec3, order: usize) -> [Vec3; MAX_DERIVATIVE_ORDER + 1] {
        turned_with(&self.omega, self.fixed(x), order)
    }

    /// The vector with the local coordinates `x` (along c1, c2, c3) in space.
    fn fixed(&self, x: Vec3) -> Vec3 {
        self.c1 * x.x + self.c2 * x.y + self.c3 * x.z
    }
}

/// The vector `r` fixed in a frame that turns with the angular velocity ω, with its derivatives up to `order`: place 0
/// holds r, place n + 1 the derivative r⁽ⁿ⁺¹⁾ = Σₖ C(n, k) ω⁽ᵏ⁾ × r⁽ⁿ⁻ᵏ⁾, the rule of Leibniz on r′ = ω × r; the places
/// above `order` hold 0.
///
/// # Preconditions
/// `order` < N, and `omega` holds ω and its derivatives up to `order` − 1.
fn turned_with<const N: usize>(omega: &[Vec3], r: Vec3, order: usize) -> [Vec3; N] {
    let mut out = [Vec3::ZERO; N];
    out[0] = r;
    for n in 0..order {
        out[n + 1] = (0..=n)
            .rev()
            .fold(Vec3::ZERO, |sum, k| sum + omega[k].cross(out[n - k]) * binomial(n, k));
    }
    out
}

/// The angular velocity ω of the frame of a sweep with the twist, with its derivatives up to the order N − 1 (see
/// [`Moving`]), on jets of any arithmetic. With q = P′ · P′, e = d · P′, c = |d × P′|² and w = (P′ × P″) · d:
/// - [`Binormal::Turning`]: ω = (P′ × P″) / q + (e·w / (q·c))·P′ + rate·P′, the closed form of the module written in
///   P′ and P″ (T × T′ = (P′ × P″) / q, and (d · T)(T′ · N) / |d × T| · T = (e·w / (q·c))·P′);
/// - [`Binormal::Fixed`]: ω = (w / q)·d + rate·P′, the same where the spine lies in a plane across d (e = 0, and
///   P′ × P″ along d);
/// - [`Binormal::Minimizing`]: ω = (P′ × P″) / q + rate·P′, without the turn about T;
/// - [`Binormal::Still`]: ω = 0.
///
/// Over numbers the derivatives at a point, over ranges their enclosures.
///
/// # Parameters
/// - `p1`: P′ with its derivatives up to the order N − 1.
/// - `p2`: P″ with its derivatives up to the order N − 1.
/// - `direction`: d, the unit direction of the motion.
/// - `binormal`: how the frame takes its binormal from d.
/// - `rate`: the rate of the twist per length of the spine.
///
/// # Preconditions
/// P′ does not vanish, and for [`Binormal::Turning`] it is not parallel to d (over ranges: q and c are bounded away from
/// 0 over the enclosures, otherwise the result is unbounded).
fn angular_velocity<T: JetScalar, const N: usize>(
    p1: Jet3<T, N>,
    p2: Jet3<T, N>,
    direction: Vec3,
    binormal: Binormal,
    rate: f64,
) -> Jet3<T, N> {
    let d = Jet3::constant(<[f64; 3]>::from(direction).map(T::constant));
    let q = p1.dot(p1);
    let bend = p1.cross(p2);
    let twist = p1.times(Jet::constant(T::constant(rate)));
    match binormal {
        Binormal::Fixed => twist.plus(d.times(bend.dot(d).over(q))),
        Binormal::Turning => {
            let across = d.cross(p1);
            let lean = d.dot(p1).times(bend.dot(d)).over(q.times(across.dot(across)));
            twist.plus(bend.times(q.reciprocal())).plus(p1.times(lean))
        }
        Binormal::Minimizing => twist.plus(bend.times(q.reciprocal())),
        Binormal::Still => Jet3::constant([0.0; 3].map(T::constant)),
    }
}

/// The rates per length of the spine at which the frame (N, B, T) of a sweep turns about its own axes, without the
/// twist: ω₀ / |P′| = r_N·N + r_B·B + r_T·T with ω₀ the angular velocity of [`angular_velocity`] without the twist. With
/// κ_N = T′ · N / |P′| and κ_B = T′ · B / |P′| the components of the curvature vector of the spine and q, e, c, w as
/// there: r_N = −κ_B, r_B = κ_N, r_T = (d · T) κ_N / |d × T| = e·w / (q·c), with κ_N = w / (q·√c) and
/// κ_B = (q·(d · P″) − e·(P′ · P″)) / (q·√q·√c), from N = (d × P′) / √c and B = (q·d − e·P′) / (√q·√c). On a spine in
/// a plane across d, (0, κ, 0) with κ its signed curvature about d.
///
/// # Parameters
/// - `p1`: the enclosure of P′ per coordinate.
/// - `p2`: the enclosure of P″ per coordinate.
/// - `direction`: d, the unit direction of the motion.
///
/// The lengths √q = |P′| and √c = |d × P′| are enclosed from the boxes of the vectors ([`LowerBound::length_over`],
/// [`UpperBound::length_over`]), not as sums of interval products, which would lose that a square is not negative.
///
/// # Returns
/// The ranges of (r_N, r_B, r_T); not finite where the enclosure of P′ comes near the origin or near the line of d.
///
/// # Cost
/// Some fifty operations on ranges, no allocation.
fn turn_rates_over(p: [Range; 3], a: [Range; 3], direction: Vec3) -> [Range; 3] {
    let along = |v: [Range; 3]| {
        v[0].scaled(direction.x)
            .plus(v[1].scaled(direction.y))
            .plus(v[2].scaled(direction.z))
    };
    let length = |v: [Range; 3]| Range::new(LowerBound::length_over(v).value(), UpperBound::length_over(v).value());
    let d = Range::coordinates_of(direction);
    let speed = length(p);
    let sine = length(cross_of_ranges(d, p));
    let (q, c) = (speed.times(speed), sine.times(sine));
    let e = along(p);
    let w = along(cross_of_ranges(p, a));
    let p_a = p[0].times(a[0]).plus(p[1].times(a[1])).plus(p[2].times(a[2]));
    let normal = w.over(q.times(sine));
    let binormal = q.times(along(a)).minus(e.times(p_a)).over(q.times(speed).times(sine));
    let tangent = e.times(w).over(q.times(c));
    [binormal.scaled(-1.0), normal, tangent]
}

/// The axes (N, B, T) of the frame of a motion over a range of its spine, without the twist
/// ([`SweepMotion::axes_over`]).
///
/// Invariant: `reference` is a right-handed orthonormal frame (N, B, T), and every frame of the motion over the range is
/// it turned by at most `spread` (in [0, π]); `columns[i][k]` holds the coordinate k of the axis i of every one of them.
/// Established by [`SweepMotion::axes_over`].
///
/// # Cost
/// 9 ranges, 3 vectors and a number, about 230 bytes, on the stack.
struct AxesOver {
    /// Per axis N, B, T the ranges of its coordinates.
    columns: [[Range; 3]; 3],
    /// The axes N, B, T of the frame the others turn from.
    reference: [Vec3; 3],
    /// The angle by which they turn from it at most.
    spread: f64,
}

/// How the frame of a motion turns over a range of its spine ([`SweepMotion::turning`]).
///
/// # Cost
/// 10 ranges, `Copy`.
#[derive(Clone, Copy, Debug)]
struct Turning {
    /// The rates per length of the spine at which the frame turns about N, B and T, the twist included about T.
    rates: [Range; 3],
    /// Those rates without the twist ([`SweepMotion::turn_rates`]).
    untwisted: [Range; 3],
    /// The twist over the range ([`SweepMotion::twist_range`]).
    twist: Range,
    /// The unit tangent of the spine in the axes of the frame: (0, 0, 1) for a frame that follows it, the ranges of its
    /// coordinates in space for one that does not turn at all ([`Binormal::Still`]).
    travel: [Range; 3],
}

impl Turning {
    /// The largest rates at which the frame turns across the tangent and about it, the twist included.
    fn across_and_about(&self) -> (UpperBound, UpperBound) {
        let [n, b, t] = self.rates;
        (UpperBound::length_over([n, b]), UpperBound::new(t.largest_magnitude()))
    }

    /// The points of `local`, a box in the frame at the start of the motion, carried over the range.
    fn carry(&self, local: &Box3) -> CarriedBox {
        let [x, y, z] = [0, 1, 2].map(|i| Range::new(local.min.component(i), local.max.component(i)));
        CarriedBox {
            turning: *self,
            local: [x, y, z],
            turned: SweepSurface::turned(x, y, self.twist),
        }
    }
}

/// A box of points carried by a motion over a range of its spine, with what the speeds of its points need
/// ([`SweepMotion::carried`]).
///
/// # Cost
/// 12 ranges, on the stack.
struct CarriedBox {
    /// How the frame turns over the range.
    turning: Turning,
    /// The coordinates x, y and z of the box in the frame at `at`.
    local: [Range; 3],
    /// x and y turned by the twist over the range: X and Y.
    turned: (Range, Range),
}

impl CarriedBox {
    /// The range of the speed of the points of the box along the normal `normal` of a plane that turns with the frame
    /// ([`SweepMotion::normal_speed`]).
    fn speed_along(&self, normal: Vec3) -> Range {
        let [wn, wb, wt] = self.turning.rates;
        let [x, y, z] = self.local;
        let (turned_x, turned_y) = self.turned;
        let (turned_nx, turned_ny) =
            SweepSurface::turned(Range::point(normal.x), Range::point(normal.y), self.turning.twist);
        let [travel_x, travel_y, travel_z] = self.turning.travel;
        let along = travel_z
            .plus(wn.times(turned_y))
            .minus(wb.times(turned_x))
            .scaled(normal.z)
            .plus(travel_x.times(turned_nx))
            .plus(travel_y.times(turned_ny));
        let across = wb.times(turned_nx).minus(wn.times(turned_ny)).times(z);
        let turning = x.scaled(normal.y).minus(y.scaled(normal.x)).times(wt);
        along.plus(across).plus(turning)
    }
}

/// How the span of the spine is divided into the spans of the surface in v.
enum Division {
    /// At these boundaries inside the span, ascending; none for a span that stays whole.
    Inside(Arc<[f64]>),
    /// At every whole step from the anchor, on a span without end along which the frame turns at a constant rate.
    Steps { anchor: f64, step: f64 },
}

/// What the decision of [`SweepMotion::plane_crossing`] reads of a motion over a cell: a box of points of the profile, in
/// the frame at the start of the motion, and a range [a, b] of the spine.
trait CellMotion {
    /// The range of the speed of the points of the boxes `cells`, at least one, and of all points between them, through
    /// the plane with the normal `normal` (in that frame), per length of the spine in the direction of growing v, and
    /// the rate by which the tolerance is multiplied: an upper bound of the rate at which the motion turns and scales
    /// over [a, b]. None where the motion has no bound over it. At each place of the spine the speed is affine in the
    /// point, so between two points it lies between theirs.
    fn speed(&self, cells: &[Box3], normal: Vec3, a: f64, b: f64) -> Option<(Range, f64)>;

    /// How often the part `along` of the spine is halved until its pieces are about as short as the spans of the spine
    /// in it.
    fn halvings_to_spans(&self, along: Range) -> usize;

    /// The ranges of the velocity of the points of `cell` over [a, b], and of its part across the unit tangent of the
    /// profile `tangent` (the ranges of its coordinates in that frame), in one frame. None where the motion has no bound
    /// over [a, b].
    fn velocity_across(&self, cell: &Box3, tangent: [Range; 3], a: f64, b: f64) -> Option<([Range; 3], [Range; 3])>;
}

/// The frame of the spine turned by the twist, as the decision reads it: the velocity in the axes (N, B, T) of the frame
/// as it turns, in which the profile, and so its tangent, is turned by the twist.
impl CellMotion for SweepMotion {
    fn speed(&self, cells: &[Box3], normal: Vec3, a: f64, b: f64) -> Option<(Range, f64)> {
        let turning = self.turning(a, b)?;
        let rate = UpperBound::length_over(turning.untwisted).value() + self.rate().abs();
        let speed = cells
            .iter()
            .map(|cell| turning.carry(cell).speed_along(normal))
            .reduce(Range::union)?;
        Some((speed, rate))
    }

    fn halvings_to_spans(&self, along: Range) -> usize {
        let spans = self.spine.spans(along.lo(), along.hi()).len() - 1;
        spans.next_power_of_two().trailing_zeros() as usize
    }

    fn velocity_across(&self, cell: &Box3, tangent: [Range; 3], a: f64, b: f64) -> Option<([Range; 3], [Range; 3])> {
        let velocity = self.velocity(cell, a, b)?;
        let (x, y) = SweepSurface::turned(tangent[0], tangent[1], self.twist_range(a, b));
        Some((velocity, cross_of_ranges(velocity, [x, y, tangent[2]])))
    }
}

/// The decision of [`SweepMotion::plane_crossing`] on the profile `curves`, placed in the frame at the start of the
/// motion as `placed`, for the motion as `motion` reads it over a cell (the motion itself, or with the scale and turn to
/// a second rail).
///
/// # Parameters
/// - `motion`: what the decision reads of the motion over a cell.
/// - `curves`: the curves of the profile, for their `analytic` flags.
/// - `placed`: the curves in the frame at the start of the motion.
/// - `normal`: the unit normal of the plane, in that frame.
/// - `along`: the range of the spine the motion is run over, and the direction of travel along it.
/// - `tol`: the tolerance of the profile, a length.
fn decide(
    motion: &impl CellMotion,
    curves: &[CarriedCurve],
    placed: &[Curve],
    normal: Vec3,
    (along, forward): (Range, f64),
    tol: f64,
) -> PlaneCrossing {
    /// A part of a curve of the profile and of the range of the spine, and how often it was divided: the curve by its
    /// position, its range, the range of the spine.
    type Cell = (usize, f64, f64, f64, f64, usize);
    // A range too wide for the motion to have a bound over it is halved down to the spans of the spine first.
    let halvings = FOLD_HALVINGS + motion.halvings_to_spans(along);
    let mut cells: Vec<Cell> = curves
        .iter()
        .enumerate()
        .map(|(i, c)| (i, c.t0, c.t1, along.lo(), along.hi(), 0))
        .collect();
    let (mut ahead, mut back) = (false, false);
    while let Some((i, u0, u1, a, b, depth)) = cells.pop() {
        let curve = &placed[i];
        let cell = curve.bounding_box(u0, u1);
        // The points of a line lie between its ends, and so do their speeds.
        let straight = matches!(curve, Curve::Line(_));
        let ends;
        let points = if straight {
            ends = [u0, u1].map(|u| Box3::from_point(curve.eval(u)));
            &ends[..]
        } else {
            std::slice::from_ref(&cell)
        };
        let quartered = |cells: &mut Vec<Cell>| {
            let (um, vm) = ((u0 + u1) / 2.0, (a + b) / 2.0);
            for (c0, c1) in [(u0, um), (um, u1)] {
                for (d0, d1) in [(a, vm), (vm, b)] {
                    cells.push((i, c0, c1, d0, d1, depth + 1));
                }
            }
        };
        // Where the part of the spine alone leaves the cell undecided, not that of the curve.
        let halved = |cells: &mut Vec<Cell>| {
            let middle = (a + b) / 2.0;
            cells.extend([(a, middle), (middle, b)].map(|(d0, d1)| (i, u0, u1, d0, d1, depth + 1)));
        };
        let Some((speed, rate)) = motion.speed(points, normal, a, b) else {
            if depth == halvings {
                return PlaneCrossing::Folds;
            }
            halved(&mut cells);
            continue;
        };
        let lever = tol * rate;
        let speed = speed.scaled(forward);
        // A component of the velocity, or of its part across the curve, beyond the tolerance at the lever of the turn of
        // the frame: the point moves, across the curve.
        let beyond = |v: [Range; 3]| {
            v.iter()
                .any(|c| classify(c.distance_to(0.0), lever) == Comparison::Greater)
        };
        let moves = || {
            let tangent = curve.tangent_cone(u0, u1).coordinate_ranges();
            motion
                .velocity_across(&cell, tangent, a, b)
                .is_some_and(|(velocity, across)| beyond(velocity) && (curves[i].analytic || beyond(across)))
        };
        // The speed against the tolerance at the lever of the turn of the frame: beyond it the cell moves to one side;
        // within it on one end, and moving, it moves along the plane there and to that side or along it elsewhere.
        let sides = (classify(speed.lo(), lever), classify(speed.hi(), lever));
        match sides {
            (Comparison::Greater, _) => ahead = true,
            (_, Comparison::Less) => back = true,
            (Comparison::Within, Comparison::Within) if moves() => {}
            (Comparison::Within, Comparison::Greater) if moves() => ahead = true,
            (Comparison::Less, Comparison::Within) if moves() => back = true,
            (Comparison::Less | Comparison::Within, Comparison::Within | Comparison::Greater) => {
                if depth == halvings {
                    return PlaneCrossing::Folds;
                }
                // A line whose ends move to different sides folds, so only a shorter part of the spine can clear it.
                match straight && sides == (Comparison::Less, Comparison::Greater) {
                    true => halved(&mut cells),
                    false => quartered(&mut cells),
                }
            }
        }
        if ahead && back {
            return PlaneCrossing::Folds;
        }
    }
    match (ahead, back) {
        (true, _) => PlaneCrossing::Forward,
        (false, true) => PlaneCrossing::Backward,
        (false, false) => PlaneCrossing::Along,
    }
}

impl SweepSurface {
    /// The sweep of `profile` along `spine` from the parameter `at`, twisted by `twist`, with the frame by the
    /// direction `direction` ([`SweepMotion::new`]).
    ///
    /// # Parameters
    /// - `profile`: the curve swept, where it lies at v = `at`; in any position, also oblique to the spine.
    /// - `spine`: the curve along which the profile moves; its parameter is v.
    /// - `direction`: the unit direction d from which the frame takes its binormal B, for a spine in a plane the normal
    ///   of that plane (then B = d); its sign decides that of N = B × T and so the sense in which the local x runs,
    ///   not the surface.
    /// - `at`: the parameter of the spine at which the profile lies as given and the twist is 0.
    /// - `twist`: how the profile turns about the tangent.
    ///
    /// # Returns
    /// The surface; S(u, `at`) is the profile.
    ///
    /// # Preconditions
    /// Those of the invariant of the type; `at` is finite and lies in the domain of the spine.
    ///
    /// # Cost
    /// That of [`SweepMotion::new`] and the profile transformed into the frame at `at`; for a closed spine with whole
    /// turns its length.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, SurfaceEval, SweepSurface, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// // A segment from the axis out to x = 1, swept up along z with a quarter turn per unit: a helicoid.
    /// let profile = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    /// let s = SweepSurface::new(profile, spine, Vec3::Y, 0.0, Twist::Rate(std::f64::consts::FRAC_PI_2));
    /// assert!(s.eval(1.0, 1.0).dist(Vec3::new(0.0, 1.0, 1.0)) < 1e-15);
    /// ```
    pub fn new(profile: Curve, spine: Curve, direction: Vec3, at: f64, twist: Twist) -> SweepSurface {
        SweepSurface::along(profile, SweepMotion::new(spine, direction, at, twist))
    }

    /// The sweep of `profile` by `motion`, where it lies at the start of the motion: the surface of
    /// [`SweepSurface::new`] for a motion made otherwise, e.g. one with a rotation-minimizing frame
    /// ([`SweepMotion::minimizing`]).
    ///
    /// # Preconditions
    /// The profile is no curve on a surface.
    ///
    /// # Cost
    /// The profile transformed into the frame at the start of the motion.
    pub fn along(profile: Curve, motion: SweepMotion) -> SweepSurface {
        assert!(
            !matches!(profile, Curve::Surface(_)),
            "the profile of a sweep is no curve on a surface"
        );
        let local = profile.transformed(&motion.start().to_world().inverse());
        SweepSurface {
            profile,
            motion,
            local,
            memo: PieceMemo::default(),
        }
    }

    /// The profile in the axes of the frame at its start: x along N, y along B, z along T.
    pub(crate) fn local(&self) -> &Curve {
        &self.local
    }

    /// The profile, where it lies at v = `at`.
    pub fn profile(&self) -> &Curve {
        &self.profile
    }

    /// The spine.
    pub fn spine(&self) -> &Curve {
        &self.motion.spine
    }

    /// The parameters in `range` at which the surface passes the point of the spine at `v`: `v` itself and, on a
    /// surface that runs several times around its closed spine, the same point on the other runs, each with the profile
    /// turned differently. Whoever goes from a point of the spine to the surface needs all of them.
    ///
    /// # Cost
    /// O(runs), no allocation.
    pub fn parameters_at_spine_point(&self, v: f64, range: Range) -> impl Iterator<Item = f64> {
        let (runs, period) = match (self.motion.twist, self.motion.spine.period()) {
            (Twist::Turns { runs, .. }, Some(period)) => (i64::from(runs), period),
            _ => (1, 0.0),
        };
        (1 - runs..runs).filter_map(move |k| {
            let at = v + k as f64 * period;
            (k == 0 || range.holds(at) == pm_numerics::Placement::Within).then_some(at)
        })
    }

    /// The range of v outside which every point of the surface over [u0, u1] in u lies farther than `distance` from
    /// `point`, where the motion is a screw ([`SweepMotion::screw`]): the screw keeps the height along its axis of
    /// every point but for its rise, so the point of the surface at (u, v) has the height of the profile at u plus
    /// rise · (v − at), and one within `distance` of `point` lies where the heights of the profile over [u0, u1]
    /// ([`CurveEval::extent_along`]), so lifted, come within `distance` of the height of `point`. None where the motion
    /// is no screw.
    ///
    /// # Returns
    /// (lo, hi), lo ≤ hi, unbounded where the heights of the profile over [u0, u1] are.
    ///
    /// # Preconditions
    /// u0 ≤ u1, in the domain of the profile; `distance` is not negative and not NaN.
    ///
    /// # Cost
    /// The extent of the profile along the axis: exact and O(1) for a line, a circle and an ellipse, its box otherwise.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Curve, Frame, Line, SurfaceCurve, SweepSurface, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// // A line out from the axis swept along a helix about z rising 8 per turn, one turn over [0, 1]: the helicoid
    /// // whose points at v have the height 8 · v. Those within 1 of a point at the height 20 lie at v in [2.375, 2.625].
    /// let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let helix = Curve::Surface(Arc::new(SurfaceCurve::helix(&axis, 3.0, 8.0, 1.0, false, 0.0)));
    /// let out = Curve::Line(Line::new(Vec3::new(3.0, 0.0, 0.0), Vec3::X));
    /// let helicoid = SweepSurface::new(out, helix, Vec3::Z, 0.0, Twist::Rate(0.0));
    /// let (lo, hi) = helicoid.near_range(Vec3::new(1.0, 1.0, 20.0), 1.0, (-1.0, 4.0)).expect("a screw");
    /// assert!((lo - 2.375).abs() < 1e-12 && (hi - 2.625).abs() < 1e-12);
    /// ```
    pub fn near_range(&self, point: Vec3, distance: f64, (u0, u1): (f64, f64)) -> Option<(f64, f64)> {
        let winding = self.motion.screw()?;
        let (low, high) = self.profile.extent_along(u0, u1, winding.axis);
        let height = point.dot(winding.axis);
        let ends =
            [height - high - distance, height - low + distance].map(|lift| self.motion.at() + lift / winding.rise);
        Some(Range::spanning(ends[0], ends[1]).ends())
    }

    /// The motion that carries the profile along the spine.
    pub fn motion(&self) -> &SweepMotion {
        &self.motion
    }

    /// The unit direction from which the frame takes its binormal ([`SweepMotion::direction`]).
    pub fn direction(&self) -> Vec3 {
        self.motion.direction()
    }

    /// The parameter of the spine at which the profile lies as given.
    pub fn at(&self) -> f64 {
        self.motion.at
    }

    /// The twist.
    pub fn twist(&self) -> Twist {
        self.motion.twist
    }

    /// The unit normal of the plane of the profile, to the side to which the tangent of the spine points at the start
    /// of the motion. The plane is the one the profile lies in ([`Curve::plane`] within the linear resolution); a
    /// straight profile lies in every plane through its line, and the one taken is the plane across the tangent of the
    /// spine at the start of the motion made perpendicular to the line.
    ///
    /// # Parameters
    /// - `u`: a parameter of the profile, at which the direction of a straight one is read.
    ///
    /// # Returns
    /// Empty where the profile lies in no plane, and where the tangent of the spine lies in its plane within the
    /// angular resolution.
    ///
    /// # Cost
    /// The plane of the profile ([`Curve::plane`]) and the tangent of the spine at one place.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, Line, SweepSurface, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// // A circle in the plane z = 0 about a spine along z, its own normal against the spine: the normal is turned.
    /// let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    /// let round = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, -Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let sweep = SweepSurface::new(round, spine, Vec3::X, 0.0, Twist::Rate(0.0));
    /// assert!(sweep.forward_normal(0.0).expect("a plane across the spine").dist(Vec3::Z) < 1e-12);
    /// ```
    pub fn forward_normal(&self, u: f64) -> Option<Vec3> {
        let tangent = self
            .spine()
            .derivative(self.at())
            .normalized()
            .expect("the spine of a sweep has a tangent everywhere");
        let normal = match self.profile.plane(LINEAR_RESOLUTION) {
            CurvePlane::In(plane) => plane.frame().z(),
            CurvePlane::Straight => {
                let along = self.profile.derivative(u).normalized()?;
                tangent.perpendicular_to(along).normalized()?
            }
            CurvePlane::Spatial => return None,
        };
        // The side of the tangent against the plane over the lever 1: it only orients the plane.
        match normal.side_within(tangent, 1.0, ANGULAR_RESOLUTION) {
            Comparison::Greater => Some(normal),
            Comparison::Less => Some(-normal),
            Comparison::Within => None,
        }
    }

    /// True if the surface is proven regular over `region` and lies there on the side of its folds on which its spine
    /// lies: every point of the profile over the u range of the region, carried from the start of the motion to every
    /// v of the region, moves through the plane of the profile the way the spine moves through it
    /// ([`SweepMotion::plane_crossing`] from [`SweepSurface::at`] to the ends of the v range, each
    /// [`PlaneCrossing::Forward`] with the linear resolution). Then S_v leaves the plane in which S_u lies, so
    /// S_u × S_v ≠ 0, and the orientation is the one the surface has where its profile meets the spine: a profile across
    /// a spine in a plane stays short of the centres of curvature of the spine (1 − κ·x > 0, x towards them). For
    /// whoever builds a sweep surface through its spine and needs it regular, with that orientation, over a region found
    /// later, e.g. the surface of a drafted face.
    ///
    /// The plane of the profile is that of [`SweepSurface::forward_normal`].
    ///
    /// # Parameters
    /// - `region`: the region of the parameter plane, u along the profile and v along the spine.
    ///
    /// # Returns
    /// False where the profile lies in no plane, where the tangent of the spine at the start of the motion lies in its
    /// plane within the angular resolution, and where the proof does not give `Forward`: the surface folds within the
    /// region or between it and the start of the motion, lies beyond a fold, or comes too near to one for the proof.
    /// False is no proof that it folds.
    ///
    /// # Preconditions
    /// `region` is bounded, not empty, and lies in the domain of the surface.
    ///
    /// # Cost
    /// One or two runs of [`SweepMotion::plane_crossing`] over the piece of the profile from the start of the motion to
    /// the ends of the region: a few cells per span of the spine, at most 4^[`FOLD_HALVINGS`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, Line, SweepSurface, Twist};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A segment across the circle of radius 2 about the origin, in its normal plane at (2, 0, 0): short of the centre
    /// // it is regular, through the centre it folds.
    /// let spine = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let across = Curve::Line(Line::new(Vec3::new(2.0, 0.0, 0.0), -Vec3::X));
    /// let sweep = SweepSurface::new(across, spine, Vec3::Z, 0.0, Twist::Rate(0.0));
    /// let region = |u1: f64| Box2::new(Vec2::new(0.0, -1.0), Vec2::new(u1, 1.0));
    /// assert!(sweep.runs_forward_over(region(1.5)));
    /// assert!(!sweep.runs_forward_over(region(3.0)));
    /// ```
    pub fn runs_forward_over(&self, region: Box2) -> bool {
        let at = self.at();
        let (u0, u1) = (region.min.x, region.max.x);
        let Some(normal) = self.forward_normal(u0) else {
            return false;
        };
        let curves = [CarriedCurve {
            curve: self.profile.clone(),
            t0: u0,
            t1: u1,
            analytic: false,
        }];
        let ends = [
            (
                smaller_exact(
                    region.min.y,
                    at,
                    "the lower end of a hull of parameters of the spine as given",
                ),
                -1.0,
            ),
            (
                larger_exact(
                    region.max.y,
                    at,
                    "the upper end of a hull of parameters of the spine as given",
                ),
                1.0,
            ),
        ];
        ends.into_iter()
            .filter(|&(to, _)| {
                compare_exact(
                    to,
                    at,
                    "an end of a hull against the start of the motion it holds: an equal one carries nothing",
                ) != Ordering::Equal
            })
            .all(|(to, forward)| {
                self.motion
                    .plane_crossing(&curves, normal * forward, (to, forward), None, LINEAR_RESOLUTION)
                    == PlaneCrossing::Forward
            })
    }

    /// The ranges of the local coordinates X = x·cos θ − y·sin θ and Y = x·sin θ + y·cos θ for (x, y) in the box `x`,
    /// `y` and θ in `theta`: X and Y are linear in (x, y) for each θ, so their extremes lie at the corners, and over θ
    /// each corner is a [`Wave`]. E.g. where a profile in the frame of the motion lies across the spine while it turns.
    ///
    /// # Parameters
    /// - `x`: the range of the coordinate along N before the turn.
    /// - `y`: the range of the coordinate along B before the turn.
    /// - `theta`: the range of the angle of the turn about T.
    ///
    /// # Returns
    /// The ranges of X and Y, exact for the box up to rounding.
    ///
    /// # Cost
    /// Eight ranges of a [`Wave`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SweepSurface;
    /// use pm_numerics::Range;
    ///
    /// // The point (1, 0) turned by up to a quarter turn sweeps X over [0, 1] and Y over [0, 1].
    /// let (x, y) = SweepSurface::turned(Range::point(1.0), Range::point(0.0), Range::new(0.0, 1.5707963267948966));
    /// assert!(x.lo().abs() < 1e-15 && (x.hi() - 1.0).abs() < 1e-15 && (y.hi() - 1.0).abs() < 1e-15);
    /// ```
    pub fn turned(x: Range, y: Range, theta: Range) -> (Range, Range) {
        let mut out: Option<(Range, Range)> = None;
        for cx in [x.lo(), x.hi()] {
            for cy in [y.lo(), y.hi()] {
                let a = Wave::new(0.0, cx, -cy).range(theta.lo(), theta.hi());
                let b = Wave::new(0.0, cy, cx).range(theta.lo(), theta.hi());
                out = Some(out.map_or((a, b), |(p, q)| (p.union(a), q.union(b))));
            }
        }
        out.expect("a box has corners")
    }

    /// The local derivative by v over the speed of the spine, g = S_v / σ in the coordinates of (N, B, T) for the point
    /// r = (X, Y, z) there: (w_B·z − w_T·Y, w_T·X − w_N·z, 1 + w_N·Y − w_B·X), from S_v = σ·T + ω × r with ω / σ =
    /// w_N·N + w_B·B + w_T·T the rates of the turn of the frame with the twist ([`SweepMotion::carried`]). On a
    /// spine in a plane across the direction w = (0, κ, rate): (κ·z − rate·Y, rate·X, 1 − κ·X). Of a frame that does
    /// not turn at all the unit tangent in its axes, which stands for the T of the others ([`Turning::travel`]).
    fn velocity_ranges(carried: &CarriedBox) -> [Range; 3] {
        let ((x, y), z) = (carried.turned, carried.local[2]);
        let ([wn, wb, wt], [tx, ty, tz]) = (carried.turning.rates, carried.turning.travel);
        [
            tx.plus(wb.times(z)).minus(wt.times(y)),
            ty.plus(wt.times(x)).minus(wn.times(z)),
            tz.plus(wn.times(y)).minus(wb.times(x)),
        ]
    }

    /// A bound of |S_v| over [v0, v1] for the points `q` of the profile, given in the frame at the start: σ_max ·
    /// |g|_max with σ the speed of the spine and σ · g the velocity of a point ([`SweepSurface::velocity_ranges`]). The
    /// rates of the turn of the frame come from interval arithmetic that divides by the box of P′, which over a range
    /// where the tangent turns far comes near the origin: the bound then holds but lies orders of magnitude above the
    /// speed, or there is none. So the range is halved, down to `halvings` halvings, where there is no bound or the
    /// turn by those rates over it exceeds a half turn, and the larger of the halves holds.
    ///
    /// # Returns
    /// The bound; none where the spine has no bound of its speed, the range has no end, or the frame no range of its
    /// turn over a piece that is not halved further.
    ///
    /// # Preconditions
    /// v0 ≤ v1.
    ///
    /// # Cost
    /// Per piece the bound of the speed of the spine and the rates of the turn of its frame; at most
    /// 2^(`halvings` + 1) − 1 pieces, and at most `halvings` + 1 where there is no bound.
    fn path_speed_bound(&self, q: &Box3, (v0, v1): (f64, f64), halvings: usize) -> Option<f64> {
        let speed = self.motion.spine.derivative_bound(v0, v1)?;
        if !self.motion.follows() {
            return Some(speed);
        }
        let whole = self.motion.carried(q, v0, v1).map(|c| {
            let g = SweepSurface::velocity_ranges(&c);
            let squared: f64 = g.iter().map(|r| r.largest_magnitude() * r.largest_magnitude()).sum();
            let turn = speed * UpperBound::length_over(c.turning.rates).value() * (v1 - v0);
            (speed * sqrt(squared), turn)
        });
        if halvings == 0 || !(v0.is_finite() && v1.is_finite()) || is_sliver(v0, v1) {
            return whole.map(|(bound, _)| bound);
        }
        if let Some((bound, turn)) = whole
            && compare_exact(
                turn,
                PI,
                "a bound of a turn against the half turn beyond which it says little",
            ) != Ordering::Greater
        {
            return Some(bound);
        }
        let middle = (v0 + v1) / 2.0;
        Some(larger_exact(
            self.path_speed_bound(q, (v0, middle), halvings - 1)?,
            self.path_speed_bound(q, (middle, v1), halvings - 1)?,
            "bounds over the halves of a range, the larger of which holds over both; a tie changes nothing",
        ))
    }

    /// The bounds of the higher derivatives over `region` in one piece ([`SurfaceEval::higher_derivative_bounds`]), and
    /// whether the fourth ones may be finite at all (the profile has no knot within the range of u). With S = P + R q,
    /// R = [c1 c2 T] the turned frame and q the profile in the frame at `at`, ∂uⁱ ∂vʲ S = R⁽ʲ⁾ q⁽ⁱ⁾ + δᵢ₀ P⁽ʲ⁾. R′ = Ω
    /// R with Ω the cross product with ω, so R⁽ʲ⁾ = Aⱼ R with A₁ = Ω and Aⱼ₊₁ = Aⱼ′ + Aⱼ Ω: each Aⱼ is a sum of
    /// products of the derivatives of Ω with the coefficients of the complete polynomial of Bell Bⱼ, which bounds it
    /// with |ω⁽ᵏ⁾| for the derivatives (R is a rotation, |Ω| = |ω|): |R′| ≤ x₁, |R″| ≤ x₁² + x₂, |R‴| ≤ x₁³ + 3x₁x₂ +
    /// x₃, |R⁗| ≤ x₁⁴ + 6x₁²x₂ + 4x₁x₃ + 3x₂² + x₄ with xₖ the bound of |ω⁽ᵏ⁻¹⁾|
    /// ([`SweepMotion::angular_velocity_bounds`]). The profile by its bounds
    /// ([`CurveEval::derivative_bounds_to_fourth`]) and |q| by the farthest corner of its box from the spine at `at`;
    /// the spine by its bounds and [`Curve::fifth_derivative_bound`].
    ///
    /// Where the frame turns about one of its own axes alone ([`SweepMotion::turning_axis`]), every Aⱼ takes a vector
    /// along that axis to 0, so |R⁽ʲ⁾ q⁽ⁱ⁾| ≤ |Aⱼ| times the part of q⁽ⁱ⁾ across the axis: the lever of the turn is the
    /// distance from the axis, not the height along it. That part comes from the box of the profile and the coordinates
    /// of its derivatives ([`Curve::derivative_enclosures`]); so the bounds of a wall do not grow with its height.
    ///
    /// Empty where the profile or the spine has no bounds, and where the range of v holds a join of the pieces of a
    /// NURBS spine: its third derivative may jump there, and with it, through the turn of the frame, the second
    /// derivatives of the surface. Where the frame does not turn at all ([`Binormal::Still`]), the bounds are those of
    /// the spine along v and of the profile along u, and every mixed derivative vanishes.
    fn bounds_of_piece(&self, region: Box2) -> Option<(HigherDerivativeBounds, bool)> {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let spine = &self.motion.spine;
        let [_, p2, p3, p4] = spine.derivative_bounds_to_fourth(v0, v1)?;
        if !self.motion.follows() {
            let [_, _, q3, q4] = self.local.derivative_bounds_to_fourth(u0, u1)?;
            let zero = UpperBound::ZERO;
            let bounds = HigherDerivativeBounds {
                third: [p3, zero, zero, q3],
                fourth: [p4, zero, zero, zero, q4],
            };
            return Some((bounds, p4.is_finite() && q4.is_finite()));
        }
        if !p4.is_finite() {
            return None;
        }
        let p5 = UpperBound::new(spine.fifth_derivative_bound(v0, v1)?);
        let [q1, q2, q3, q4] = self.local.derivative_bounds_to_fourth(u0, u1)?;
        let b = self.local.bounding_box(u0, u1);
        let q0 = UpperBound::length_over::<3>(std::array::from_fn(|k| {
            Range::new(b.min.component(k), b.max.component(k))
        }));
        let q = [q0, q1, q2, q3, q4];
        let levers = self.levers(q, (u0, u1));
        let [x1, x2, x3, x4] = self.motion.angular_velocity_bounds(v0, v1, [p2, p3, p4, p5]);
        let n = UpperBound::new;
        let r = [
            n(1.0),
            x1,
            x1 * x1 + x2,
            x1 * (x1 * x1) + n(3.0) * (x1 * x2) + x3,
            (x1 * x1) * (x1 * x1) + n(6.0) * ((x1 * x1) * x2) + n(4.0) * (x1 * x3) + n(3.0) * (x2 * x2) + x4,
        ];
        let zero = UpperBound::ZERO;
        let spine_at = [zero, zero, zero, p3, p4];
        let entry = |n: usize, i: usize| {
            let carried = if n == i { q[i] } else { r[n - i] * levers[i] };
            carried + if i == 0 { spine_at[n] } else { zero }
        };
        let bounds = HigherDerivativeBounds {
            third: std::array::from_fn(|i| entry(3, i)),
            fourth: std::array::from_fn(|i| entry(4, i)),
        };
        Some((bounds, q4.is_finite()))
    }

    /// Bounds over [u0, u1] of the parts of the profile and of its derivatives up to the fourth that the turn of the
    /// frame moves: across the axis it turns about alone ([`SweepMotion::turning_axis`]), by the coordinates of the
    /// profile in the frame at `at`; without such an axis, or where the profile has no enclosures, their lengths
    /// `lengths`, which hold in every case.
    ///
    /// # Cost
    /// O(1) without such an axis; otherwise the box of the profile and [`Curve::derivative_enclosures`].
    fn levers(&self, lengths: [UpperBound; 5], (u0, u1): (f64, f64)) -> [UpperBound; 5] {
        let Some(axis) = self.motion.turning_axis() else {
            return lengths;
        };
        let across = |mut coordinates: [Range; 3]| {
            coordinates[axis] = Range::point(0.0);
            UpperBound::length_over(coordinates)
        };
        let b = self.local.bounding_box(u0, u1);
        let mut levers = lengths;
        levers[0] = lengths[0].smaller(across(std::array::from_fn(|k| {
            Range::new(b.min.component(k), b.max.component(k))
        })));
        if let Some(derivatives) = self.local.derivative_enclosures(u0, u1) {
            for (lever, coordinates) in levers[1..].iter_mut().zip(derivatives) {
                *lever = lever.smaller(across(coordinates));
            }
        }
        levers
    }

    /// Enclosures over `region` of the coordinates of every ∂uⁱ ∂vʲ S = R⁽ʲ⁾ q⁽ⁱ⁾ + δᵢ₀ P⁽ʲ⁾ with 1 ≤ i + j ≤ 4, the
    /// whole sums over ranges. The columns E of R satisfy E′ = ω × E, so E⁽ʲ⁺¹⁾ = Σₖ C(j, k) ω⁽ᵏ⁾ × E⁽ʲ⁻ᵏ⁾ from the jets
    /// of ω over ranges (as in [`SweepMotion::angular_velocity_bounds`]) and E over the range of v, E at the middle
    /// within |ω| times the reach. The derivatives of the spine P⁽ᵏ⁾ (k = 1 … 5) and of the profile q⁽ⁱ⁾ (i = 1 … 4)
    /// as the curves enclose them ([`Curve::derivative_enclosures`]: in the centred form, the highest order symmetric
    /// about 0 from its bound); the profile at order 0 by its box. As in the Taylor patches, the error of the
    /// evaluations at the middle, some units in the last place, is not added. Empty where a bound of the spine or of
    /// the profile up to the fourth order (the fifth for the spine) is not finite over the region: a joint of either
    /// lies in it. Where the frame does not turn at all, the enclosures of the profile and of the spine alone.
    ///
    /// # Cost
    /// The enclosures of the spine and of the profile ([`Curve::derivative_enclosures`]), the frame at the middle, the
    /// jets of ω over ranges and some four hundred operations on ranges; no allocation.
    fn enclosed_derivatives(&self, region: Box2) -> Option<DerivativeEnclosures> {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let motion = &self.motion;
        // The spine: P⁽ᵏ⁾ for k = 1 … 5, the fifth finite for the jets of ω up to the third order.
        let p = motion.spine.derivative_enclosures(v0, v1)?;
        if !motion.follows() {
            let q = self.local.derivative_enclosures(u0, u1)?;
            return Some(DerivativeEnclosures::from_fn(|i, j| match (i, j) {
                (_, 0) => q[i - 1],
                (0, _) => p[j - 1],
                _ => [Range::point(0.0); 3],
            }));
        }
        if !UpperBound::length_over(p[4]).is_finite() {
            return None;
        }
        let profile_derivatives = self.local.derivative_enclosures(u0, u1)?;
        let vm = Range::new(v0, v1).middle();
        let hv = Range::new(v0, v1).reach_from(vm);
        // ω and its derivatives up to the third over ranges.
        let p1: Jet3<Range, 4> = Jet3::of_ranges([p[0], p[1], p[2], p[3]]);
        let p2: Jet3<Range, 4> = Jet3::of_ranges([p[1], p[2], p[3], p[4]]);
        let omega = angular_velocity(p1, p2, motion.direction(), motion.binormal, motion.rate());
        let w: [[Range; 3]; 4] = std::array::from_fn(|k| omega.ranges(k));
        // The columns of R and their derivatives up to the fourth.
        let at = motion.moving(vm, 0);
        let reach = UpperBound::length_over(w[0]) * hv;
        let columns = [at.c1, at.c2, at.c3].map(|c| {
            let mut e = [[Range::point(0.0); 3]; 5];
            e[0] = std::array::from_fn(|k| Range::around(c.component(k), reach.value()));
            for j in 0..4 {
                let mut sum = [Range::point(0.0); 3];
                for k in 0..=j {
                    let term = cross_of_ranges(w[k], e[j - k]);
                    for (slot, t) in sum.iter_mut().zip(term) {
                        *slot = slot.plus(t.scaled(binomial(j, k)));
                    }
                }
                e[j + 1] = sum;
            }
            e
        });
        // The profile: q⁽ⁱ⁾ for i = 0 … 4 in the frame at `at`, q by its box.
        let q_box = self.local.bounding_box(u0, u1);
        let profile = [
            std::array::from_fn(|k| Range::new(q_box.min.component(k), q_box.max.component(k))),
            profile_derivatives[0],
            profile_derivatives[1],
            profile_derivatives[2],
            profile_derivatives[3],
        ];
        Some(DerivativeEnclosures::from_fn(|i, j| {
            let mut sum = if i == 0 { p[j - 1] } else { [Range::point(0.0); 3] };
            for (c, column) in columns.iter().enumerate() {
                for (slot, x) in sum.iter_mut().zip(column[j]) {
                    *slot = slot.plus(x.times(profile[i][c]));
                }
            }
            sum
        }))
    }

    /// The v line through the profile at u, the path of one point (see [`SurfaceEval::parameter_line`]); empty where
    /// it is one point, a point on the axis of a circular spine without twist.
    fn path_of(&self, u: f64) -> Option<Curve> {
        let q = self.local.eval(u);
        // Within the linear resolution of the axis of the motion, a point lies on it.
        let on_axis = |r: f64| match compare_with_tolerance(r, 0.0, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        if on_axis(q.length()) {
            return Some(self.motion.spine.clone());
        }
        let radial = Vec2::new(q.x, q.y).length();
        let general = || {
            Some(self.curve_on(
                Surface::Sweep(Arc::new(self.clone())),
                Line2::new(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0)),
            ))
        };
        if !self.motion.follows() {
            return Some(self.motion.spine.transformed(&Transform::from_translation(q)));
        }
        let rate = self.motion.rate();
        match (&self.motion.spine, self.motion.binormal) {
            (Curve::Line(line), _) => {
                let d = line.direction();
                if self.motion.untwisted() || on_axis(radial) {
                    return Some(Curve::Line(Line::new(line.origin() + self.local_offset(q), d)));
                }
                // The frame of a straight spine is the same all along it. The point at v: P(at) + (v − at)·d +
                // ρ·(cos ψ·N + sin ψ·B) + z·d with ψ = ψ0 + rate·(v − at), on the cylinder about the spine with x = N
                // and y = B at u = ψ, v = (v − at) + z.
                let start = self.motion.spine.eval(self.motion.at);
                let (normal, binormal) = self.motion.axes(self.motion.at, d);
                let frame = Frame::from_axes(start, normal, binormal, d);
                let psi = atan2(q.y, q.x);
                let pcurve = Line2::new(
                    Vec2::new(psi - rate * self.motion.at, q.z - self.motion.at),
                    Vec2::new(rate, 1.0),
                );
                Some(Curve::Surface(Arc::new(SurfaceCurve::new(
                    Surface::Cylinder(Cylinder::new(frame, radial)),
                    PCurve::Line2(pcurve),
                ))))
            }
            // Only across the direction does the frame of a circle turn with the circle about its axis.
            (Curve::Circle(circle), Binormal::Fixed) => {
                let c = circle.frame().origin();
                let axis = circle.frame().z();
                if self.motion.untwisted() {
                    // A turn about the axis of the circle by v − at: the circle about the axis through the point, its
                    // x turned back by `at` so that its angle is v.
                    let p = self.motion.spine.eval(self.motion.at) + self.local_offset(q);
                    let foot = c + axis * (p - c).dot(axis);
                    if on_axis((p - foot).length()) {
                        return None;
                    }
                    let frame = Frame::new(foot, axis, p - foot).expect("the point lies off the axis");
                    let turned = Frame::from_axes(
                        foot,
                        frame.radial(-self.motion.at),
                        frame.radial(FRAC_PI_2 - self.motion.at),
                        axis,
                    );
                    return Some(Curve::Circle(Circle::new(turned, (p - foot).length())));
                }
                let major = circle.radius();
                let near = compare_with_tolerance(radial, major, LINEAR_RESOLUTION) == Comparison::Less;
                if !on_axis(q.z.abs()) || on_axis(radial) || !near {
                    return general();
                }
                // With the torus about B through the spine at `at` and ε = ±1 the sense of the circle about B: u = ε·(v
                // − at), and the point c + (R − ε·X)·r(u) + Y·B with (X, Y) = ρ·(cos ψ, sin ψ) lies at the angle π − ψ
                // of the tube for ε = 1 and ψ for ε = −1; ψ = ψ0 + rate·R·(v − at).
                let x0 = (self.motion.spine.eval(self.motion.at) - c)
                    .normalized()
                    .expect("a circle has a positive radius");
                let b = self.motion.direction();
                let frame = Frame::from_axes(c, x0, b.cross(x0), b);
                let psi = atan2(q.y, q.x);
                let slope = rate * major;
                let pcurve =
                    if compare_exact(axis.dot(b), 0.0, "±1, the sense of the circle about B") == Ordering::Greater {
                        Line2::new(
                            Vec2::new(-self.motion.at, PI - psi + slope * self.motion.at),
                            Vec2::new(1.0, -slope),
                        )
                    } else {
                        Line2::new(
                            Vec2::new(self.motion.at, psi - slope * self.motion.at),
                            Vec2::new(-1.0, slope),
                        )
                    };
                Some(self.curve_on(Surface::Torus(Torus::new(frame, major, radial)), pcurve))
            }
            (Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_), _) => general(),
        }
    }

    /// The path of a point as the line `line` on `surface`: closing with the period of this surface in v, where it has
    /// one.
    fn curve_on(&self, surface: Surface, line: Line2) -> Curve {
        let pcurve = PCurve::Line2(line);
        Curve::Surface(Arc::new(match self.periods().1 {
            Some(period) => SurfaceCurve::closing(surface, pcurve, period),
            None => SurfaceCurve::new(surface, pcurve),
        }))
    }

    /// The vector from the spine at `at` to the point with the local coordinates `q`.
    fn local_offset(&self, q: Vec3) -> Vec3 {
        let start = self.motion.start();
        start.x() * q.x + start.y() * q.y + start.z() * q.z
    }

    /// The box `b` cut at the ends beyond which the surface is not evaluated ([`crate::Surface::held_at_ends`]): in u
    /// where the profile is not ([`CurveEval::held_range`]), in v where the spine is not (e.g. the data of an
    /// intersection; a closed spine repeats itself and holds nothing) and where the frame of the motion has no
    /// reference ([`SweepMotion::reach`]): towards a tangent along the reference direction the turn of a
    /// rotation-minimizing frame against it grows without bound.
    ///
    /// # Cost
    /// O(1).
    pub fn held_at_ends(&self, b: Box2) -> Box2 {
        b.intersection(&ParameterAxis::U.held_band(self.profile.held_range()))
            .intersection(&ParameterAxis::V.held_band(self.motion.spine.held_range()))
            .intersection(&ParameterAxis::V.held_band(Some(self.motion.reach)))
    }
}

impl SweepMotion {
    /// The motion along `spine` from the parameter `at`, twisted by `twist`, with the frame by the direction
    /// `direction` (see the module). Whether the spine lies in a plane across the direction, where B is the direction
    /// along the whole spine, is decided here once ([`SweepMotion::lies_across`]).
    ///
    /// # Parameters
    /// - `spine`: the curve along which the frame moves; its parameter is v.
    /// - `direction`: the unit direction d from which the frame takes its binormal B = (d − (d · T) T) / |d × T|; for a
    ///   spine in a plane the normal of that plane, so that B = d.
    /// - `at`: the parameter of the spine where the motion starts: M(`at`) is the identity and the twist 0 there.
    /// - `twist`: how the frame turns about the tangent.
    ///
    /// # Returns
    /// The motion.
    ///
    /// # Preconditions
    /// Those of the invariant of the type, among them that no tangent of the spine is parallel to `direction`; `at` is
    /// finite and lies in the domain of the spine.
    ///
    /// # Cost
    /// O(1), for a NURBS spine O(control points) ([`Curve::plane`]).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, SweepMotion, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// // Along a straight spine with half a turn per unit, the point (1, 0, 0) is turned to (−1, 0, 1) after one unit.
    /// let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    /// let m = SweepMotion::new(spine, Vec3::Y, 0.0, Twist::Rate(std::f64::consts::PI));
    /// assert!(m.transform(1.0).apply_point(Vec3::X).dist(Vec3::new(-1.0, 0.0, 1.0)) < 1e-15);
    /// ```
    pub fn new(spine: Curve, direction: Vec3, at: f64, twist: Twist) -> SweepMotion {
        SweepMotion::checked(&spine, direction, at, twist);
        let binormal = Binormal::of(&spine, direction, at);
        SweepMotion::with_binormal(spine, Reference::Whole(direction), (binormal, Range::ALL), at, twist)
    }

    /// The motion that carries the profile along `spine` from the parameter `at` without turning it: M(v) is the
    /// translation by P(v) − P(`at`). A curve C it carries sweeps the translational surface C(u) + P(v) − P(`at`),
    /// regular where no tangent of C is parallel to one of the spine.
    ///
    /// # Parameters
    /// - `spine`: the curve along which the profile moves; its parameter is v.
    /// - `at`: the parameter of the spine where the motion starts.
    ///
    /// # Returns
    /// The motion.
    ///
    /// # Preconditions
    /// `at` is finite and lies in the domain of the spine; the spine has its higher derivatives in closed form
    /// ([`Curve::has_higher_derivatives`]).
    ///
    /// # Cost
    /// O(1). A place on it costs an evaluation of the spine; no arc length is taken.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, SweepMotion};
    /// use pm_numerics::Vec3;
    ///
    /// // A quarter of the circle of radius 2 from (2, 0, 0) to (0, 2, 0) moves every point by (−2, 2, 0).
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let m = SweepMotion::translating(circle, 0.0);
    /// let moved = m.transform(std::f64::consts::FRAC_PI_2).apply_point(Vec3::new(5.0, 1.0, 1.0));
    /// assert!(moved.dist(Vec3::new(3.0, 3.0, 1.0)) < 1e-12);
    /// assert!(!m.follows());
    /// ```
    pub fn translating(spine: Curve, at: f64) -> SweepMotion {
        // The frame takes none of its axes from the direction: any unit vector.
        SweepMotion::checked(&spine, Vec3::Z, at, Twist::Rate(0.0));
        SweepMotion::with_binormal(
            spine,
            Reference::Whole(Vec3::Z),
            (Binormal::Still, Range::ALL),
            at,
            Twist::Rate(0.0),
        )
    }

    /// The motion along `spine` from the parameter `at`, twisted by `twist`, with the frame that does not turn about
    /// the tangent (rotation-minimizing): carried along the spine by T × T′ alone. Along a spine in a plane
    /// ([`Curve::plane`] within the linear resolution) that is the frame by the normal of the plane, any normal of a
    /// straight spine ([`SweepMotion::new`]), which keeps its closed form. Along any other spine it is the frame by a
    /// reference direction d turned about T by ψ ([`Binormal::Minimizing`]); d is taken across the axis of the tangent
    /// cone of the spine over `range` ([`CurveEval::tangent_cone`]), so that no tangent there is parallel to it; the
    /// motion does not depend on that choice. Where the tangents turn too far for one direction
    /// ([`SweepMotion::has_reference`]), d changes along the spine ([`Reference::Sections`]). Beyond `range` the motion
    /// goes on as far as d keeps its angle to the tangents ([`SweepMotion::reach`]); along a closed spine over a whole
    /// period without end.
    ///
    /// # Parameters
    /// - `spine`: the curve along which the frame moves; its parameter is v.
    /// - `range`: the range of the spine the motion is used over, (t0, t1) with t0 < t1.
    /// - `at`: the parameter of the spine where the motion starts: M(`at`) is the identity and the twist 0 there.
    /// - `twist`: how the frame turns about the tangent; [`Twist::Turns`] counts from the frame that comes back as it
    ///   left ([`SweepMotion::rate`]).
    ///
    /// # Returns
    /// The motion; none where the tangent of a spine that lies in no plane of its own turns round within a millionth
    /// of the range ([`Curve::parts_within_cone`]): a cusp in space but for the linear resolution, or a straight line
    /// there and back. Behind it the frame could stand either way.
    ///
    /// # Preconditions
    /// Those of [`SweepMotion::new`] but the direction; `at` lies in the range.
    ///
    /// # Cost
    /// The tangent cone of the spine over the range and, per side of it, over the ranges beyond it that are tried, at
    /// most [`REFERENCE_HALVINGS`] + 1 where one direction serves the range; where it does not, a tangent cone per
    /// halving of the range, about one per 45° the tangent turns. ψ, like the arc length, per span on the first
    /// evaluation there. Nothing of it along a spine in a plane, and one cone along a straight one.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, CurveEval, Frame, SweepMotion, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// // Along a quarter of a circle in z = 0 the minimizing frame is that of the plane: it carries (2, 0, 1), above the
    /// // start of the circle, to (0, 2, 1).
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let m = SweepMotion::minimizing(circle, (0.0, 1.6), 0.0, Twist::Rate(0.0)).expect("a circle has no cusp");
    /// let moved = m.transform(std::f64::consts::FRAC_PI_2).apply_point(Vec3::new(2.0, 0.0, 1.0));
    /// assert!(moved.dist(Vec3::new(0.0, 2.0, 1.0)) < 1e-9);
    /// ```
    pub fn minimizing(spine: Curve, (t0, t1): (f64, f64), at: f64, twist: Twist) -> Option<SweepMotion> {
        match spine.plane(LINEAR_RESOLUTION) {
            CurvePlane::In(plane) => return Some(SweepMotion::new(spine, plane.frame().z(), at, twist)),
            CurvePlane::Straight => {
                spine.parts_within_cone(t0, t1, SECTION_CONE)?;
                let along = spine
                    .derivative(at)
                    .normalized()
                    .expect("the spine of a sweep has a tangent everywhere");
                return Some(SweepMotion::new(spine, along.any_perpendicular(), at, twist));
            }
            CurvePlane::Spatial => {}
        }
        let cone = spine.tangent_cone(t0, t1);
        if cone.is_within(REFERENCE_CONE) {
            let direction = cone.axis().any_perpendicular();
            SweepMotion::checked(&spine, direction, at, twist);
            let reach = Range::new(
                SweepMotion::reference_beyond(&spine, direction, t0, t0 - t1, t1 - t0),
                SweepMotion::reference_beyond(&spine, direction, t1, t1 - t0, t1 - t0),
            );
            return Some(SweepMotion::with_binormal(
                spine,
                Reference::Whole(direction),
                (Binormal::Minimizing, reach),
                at,
                twist,
            ));
        }
        // A range shorter than a period by no more than its resolution is the whole curve.
        let round = spine
            .period()
            .filter(|&period| match compare_parameters(t0 + period, t1) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            });
        let sections = match round {
            Some(period) => Sections::over(&spine, (at, at + period), Some(period))?,
            None => Sections::over(&spine, (t0, t1), None)?,
        };
        let (first, last) = (sections.sections[0], sections.sections[sections.sections.len() - 1]);
        SweepMotion::checked(&spine, first.direction, at, twist);
        let reach = if round.is_some() {
            Range::ALL
        } else {
            let first_end = sections.sections[1].start;
            Range::new(
                SweepMotion::reference_beyond(&spine, first.direction, t0, t0 - t1, first_end - t0),
                SweepMotion::reference_beyond(&spine, last.direction, t1, t1 - t0, t1 - last.start),
            )
        };
        let reference = Reference::Sections(Arc::new(sections));
        Some(SweepMotion::with_binormal(
            spine,
            reference,
            (Binormal::Minimizing, reach),
            at,
            twist,
        ))
    }

    /// Whether one reference direction serves a rotation-minimizing frame along `spine` over all of `range`: the
    /// tangents there lie in a cone narrow enough for a direction across its axis to keep an angle to all of them
    /// ([`REFERENCE_CONE`]). Where none does, [`SweepMotion::minimizing`] changes it along the spine; halves of the
    /// range may have one each.
    ///
    /// # Cost
    /// The tangent cone of the spine over the range.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, SweepMotion};
    /// use pm_numerics::Vec3;
    ///
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// assert!(SweepMotion::has_reference(&circle, (0.0, 1.6)));
    /// assert!(!SweepMotion::has_reference(&circle, (0.0, 3.2)), "half a turn");
    /// ```
    pub fn has_reference(spine: &Curve, (t0, t1): (f64, f64)) -> bool {
        spine.tangent_cone(t0, t1).is_within(REFERENCE_CONE)
    }

    /// How far beyond `end`, an end of the range of a rotation-minimizing frame, the reference `direction` keeps its
    /// angle to every tangent of `spine` ([`REFERENCE_CONE`]): the farthest of the places `end` + [`REFERENCE_REACH`] ·
    /// 2⁻ᵏ · `range`, with `range` the length of the range, signed outwards, that the tangent cone up to it proves,
    /// down to [`REFERENCE_REACH`] · 2^−[`REFERENCE_HALVINGS`] times `section`, the length of the section of the
    /// reference at that end; `end` itself where it proves none.
    ///
    /// # Cost
    /// The tangent cones over at most [`REFERENCE_HALVINGS`] + 1 + log₂(|`range`| / `section`) ranges.
    fn reference_beyond(spine: &Curve, direction: Vec3, end: f64, range: f64, section: f64) -> f64 {
        let nearest = REFERENCE_REACH * section / f64::from(1_u32 << REFERENCE_HALVINGS);
        std::iter::successors(Some(REFERENCE_REACH * range), |reach| Some(reach / 2.0))
            .take_while(|reach| {
                compare_exact(
                    reach.abs(),
                    nearest,
                    "a reach against the least one tried, both the same length halved; a tie is tried",
                ) != Ordering::Less
            })
            .map(|reach| end + reach)
            .find(|&to| {
                let reached = Range::spanning(end, to);
                let cone = spine.tangent_cone(reached.lo(), reached.hi());
                // The tangents lean towards the direction by at most the lean of the axis of the cone and its half
                // angle.
                let lean = (FRAC_PI_2 - cone.axis().angle(direction)).abs() + cone.half_angle();
                compare_exact(
                    lean,
                    REFERENCE_CONE,
                    "a bound of the lean of the tangents, grown by the angular resolution with the cone, against the \
                     largest one a reference allows; a tie keeps the angle",
                ) != Ordering::Greater
            })
            .unwrap_or(end)
    }

    /// The motion of [`SweepMotion::new`] with the binormal decided by the caller: by [`Binormal::of`], or as the
    /// motion it is the image of decided it.
    ///
    /// # Preconditions
    /// Those of [`SweepMotion::new`], checked ([`SweepMotion::checked`]) or holding for the motion this is the image of;
    /// `binormal` is [`Binormal::Fixed`] only where the spine lies in a plane across `direction`.
    fn with_binormal(
        spine: Curve,
        reference: Reference,
        (binormal, reach): (Binormal, Range),
        at: f64,
        twist: Twist,
    ) -> SweepMotion {
        SweepMotion {
            spine,
            reference,
            binormal,
            at,
            twist,
            reach,
            length: SpineIntegral::new(),
            turn: SpineIntegral::new(),
            divisions: KeyedCache::new(),
        }
    }

    /// Asserts the preconditions of [`SweepMotion::new`] that can be checked at once: a unit direction, a finite
    /// start, a spine with its higher derivatives in closed form, and whole turns only along a closed spine and at
    /// least once around.
    fn checked(spine: &Curve, direction: Vec3, at: f64, twist: Twist) {
        assert!(
            direction.is_unit(),
            "the direction of a sweep is a unit vector, got {direction:?}"
        );
        assert!(at.is_finite(), "a sweep starts at a finite parameter, got {at}");
        assert!(
            spine.has_higher_derivatives(),
            "the spine of a sweep has its fourth and fifth derivatives in closed form, got {spine}"
        );
        if let Twist::Turns { runs, .. } = twist {
            assert!(spine.period().is_some(), "whole turns of a sweep need a closed spine");
            assert!(runs > 0, "a sweep runs at least once around a closed spine");
        }
    }

    /// The spine.
    pub fn spine(&self) -> &Curve {
        &self.spine
    }

    /// The unit direction from which the frame takes its binormal B = (d − (d · T) T) / |d × T|; for a spine in a
    /// plane across it, B itself. The frame that does not turn about the tangent takes it as a reference alone and may
    /// change it along the spine ([`SweepMotion::minimizing`]): there the direction at the start of the motion.
    ///
    /// # Cost
    /// O(1); where it changes along the spine a binary search.
    pub fn direction(&self) -> Vec3 {
        self.reference.at(self.at)
    }

    /// True if the spine lies in a plane across the direction ([`Curve::plane`] within the linear resolution, the
    /// normal of that plane or, along a straight spine, its tangent against the direction within the angular
    /// resolution), as decided when the motion was made: then B is the direction along the whole spine, N = B × T, and
    /// the frame turns about B alone, by the signed curvature of the spine in its plane. Otherwise B turns with the
    /// tangent.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, SweepMotion, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// assert!(SweepMotion::new(circle.clone(), Vec3::Z, 0.0, Twist::Rate(0.0)).lies_across());
    /// let tilted = Vec3::new(0.0, 0.6, 0.8);
    /// assert!(!SweepMotion::new(circle, tilted, 0.0, Twist::Rate(0.0)).lies_across());
    /// ```
    pub fn lies_across(&self) -> bool {
        match self.binormal {
            Binormal::Fixed => true,
            Binormal::Turning | Binormal::Minimizing | Binormal::Still => false,
        }
    }

    /// True if the frame follows the spine, its z axis the tangent everywhere; false for the motion that moves the
    /// profile along the spine without turning it ([`SweepMotion::translating`]).
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// See [`SweepMotion::translating`].
    pub fn follows(&self) -> bool {
        self.binormal != Binormal::Still
    }

    /// The parameter of the spine where the motion starts.
    pub fn at(&self) -> f64 {
        self.at
    }

    /// The range of v over which the direction is a reference for the frame: everything for a frame by a direction,
    /// which no tangent of the spine is parallel to. A rotation-minimizing frame along a spine in no plane has one over
    /// the range it was made for and beyond it as far as the direction at its end keeps its angle to the tangents
    /// ([`REFERENCE_CONE`]), at most [`REFERENCE_REACH`] times the range at each end ([`SweepMotion::minimizing`]);
    /// beyond, the motion is not defined. Made for a whole closed spine, it goes on around it: everything.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, SweepMotion, Twist};
    /// use pm_numerics::{Range, Vec3};
    ///
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    /// assert_eq!(SweepMotion::new(line, Vec3::X, 0.0, Twist::Rate(0.0)).reach(), Range::ALL);
    /// ```
    pub fn reach(&self) -> Range {
        self.reach
    }

    /// The domain of the motion over [v0, v1]: that of the spine ([`Curve::domain`]) as far as the motion has a
    /// reference for its frame ([`SweepMotion::reach`]), beyond which it ends with [`DomainLimit::Singular`].
    ///
    /// # Preconditions
    /// v0 ≤ v1, neither is NaN.
    ///
    /// # Cost
    /// The domain of the spine.
    pub(crate) fn domain(&self, v0: f64, v1: f64) -> CurveDomain {
        let on_spine = self.spine.domain(v0, v1);
        let Some(spine) = on_spine.range else {
            return on_spine;
        };
        let ends_before = |reached: f64, end: f64| {
            compare_exact(
                reached,
                end,
                "an end of the reach of the motion against that of the spine within the request, both exact parameters",
            )
        };
        CurveDomain {
            range: spine.meet_exact(self.reach),
            start: if ends_before(self.reach.lo(), spine.lo()) == Ordering::Greater {
                Some(DomainLimit::Singular)
            } else {
                on_spine.start
            },
            end: if ends_before(self.reach.hi(), spine.hi()) == Ordering::Less {
                Some(DomainLimit::Singular)
            } else {
                on_spine.end
            },
        }
    }

    /// The twist.
    pub fn twist(&self) -> Twist {
        self.twist
    }

    /// The frame F(`at`) of the spine where the motion starts: origin on the spine, x = N, y = B, z = T, or the axes of
    /// space for a motion that does not turn ([`SweepMotion::translating`]). A profile in its coordinates is the
    /// profile as the motion turns it.
    ///
    /// # Returns
    /// The frame, right-handed.
    ///
    /// # Cost
    /// One evaluation of the spine and its derivative.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, SweepMotion, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    /// let start = SweepMotion::new(spine, Vec3::Y, 0.0, Twist::Rate(0.0)).start();
    /// assert_eq!((start.x(), start.z()), (Vec3::X, Vec3::Z));
    /// ```
    pub fn start(&self) -> Frame {
        if self.binormal == Binormal::Still {
            return Frame::from_axes(self.spine.eval(self.at), Vec3::X, Vec3::Y, Vec3::Z);
        }
        let tangent = self
            .spine
            .derivative(self.at)
            .normalized()
            .expect("the spine of a sweep has a tangent everywhere");
        let (normal, binormal) = self.axes(self.at, tangent);
        Frame::from_axes(self.spine.eval(self.at), normal, binormal, tangent)
    }

    /// The axes N and B of the frame by the direction d at the parameter `v`, where the unit tangent of the spine is
    /// `tangent`: N = (d × T) / |d × T| and B = T × N, which is (d − (d · T) T) / |d × T|, perpendicular to T and to
    /// each other for every binormal. Across the direction ([`Binormal::Fixed`]) that is N = d × T and B = d; a spine
    /// that lies in its plane within a tolerance has tangents that lean on it, and B leans with them. For a
    /// rotation-minimizing frame the frame it turns from by ψ ([`Binormal::Minimizing`]).
    ///
    /// # Preconditions
    /// `tangent` is the unit tangent of the spine at `v`; the frame follows the spine ([`SweepMotion::follows`]).
    pub fn axes(&self, v: f64, tangent: Vec3) -> (Vec3, Vec3) {
        let normal = normal_by(self.reference.at(v), tangent);
        (normal, tangent.cross(normal))
    }

    /// The same motion under the similarity `t`. The direction is carried as a direction, and the frame it gives is the
    /// image of the frame: B is the image of B; whether the spine lies across the direction is kept, as the image of a
    /// plane across d is a plane across the image of d. A reflection turns the sense of every rotation, so the twist
    /// changes its sign there: N = B × T is the reflection of −N, and the turned coordinates turn the other way. A
    /// scaling by the factor s carries the spine into its image ([`CurveEval::similar`]), whose parameter is that of
    /// the spine times its factor k, so `at` is multiplied by k; the arc length grows by s, so a rate in radians per
    /// length is divided by s, while whole turns over periods stay. The frames stay rigid: the image of a place is s
    /// times as far from the spine, which the profile's image carries.
    ///
    /// # Parameters
    /// - `t`: the similarity, a reflection allowed.
    ///
    /// # Returns
    /// The motion along the image of the spine whose transforms are those of this one conjugated by the rigid part of
    /// `t`; empty where the spine has no image.
    ///
    /// # Cost
    /// The image of the spine.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, SweepMotion, Twist};
    /// use pm_numerics::{Mat3, Transform, Vec3};
    ///
    /// let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    /// let m = SweepMotion::new(spine, Vec3::Y, 0.0, Twist::Rate(0.5));
    /// let mirror = Transform::new(Mat3::from_rows(-Vec3::X, Vec3::Y, Vec3::Z), Vec3::ZERO);
    /// assert_eq!(m.similar(&mirror).expect("a line has an image").twist(), Twist::Rate(-0.5));
    /// let scaled = m.similar(&Transform::from_scale(2.0)).expect("a line has an image");
    /// assert_eq!(scaled.twist(), Twist::Rate(0.25));
    /// ```
    pub fn similar(&self, t: &Transform) -> Option<SweepMotion> {
        let sense = if t.is_mirror() { -1.0 } else { 1.0 };
        let twist = match self.twist {
            Twist::Rate(r) => Twist::Rate(sense * r / t.length_factor()),
            Twist::Turns { turns, runs } => Twist::Turns {
                turns: if t.is_mirror() { -turns } else { turns },
                runs,
            },
        };
        let factor = self.spine.parameter_factor(t);
        let (lo, hi) = self.reach.ends();
        let spine = self.spine.similar(t)?;
        let reference = match self.binormal {
            // The axes stay those of space.
            Binormal::Still => self.reference.clone(),
            Binormal::Fixed | Binormal::Turning | Binormal::Minimizing => self.reference.image(t, factor, &spine),
        };
        Some(SweepMotion::with_binormal(
            spine,
            reference,
            (self.binormal, Range::new(lo * factor, hi * factor)),
            self.at * factor,
            twist,
        ))
    }

    /// The twist as a rate in radians per length of the spine: the rate itself, or 2π · k / (n · L) for k whole turns
    /// over n periods of length L. A rotation-minimizing frame along a closed spine comes back turned about the tangent
    /// by an angle β in [−π, π]: whole turns take that away first, 2π · k / (n · L) − β / L, so that the frame with the
    /// twist comes back as it left.
    ///
    /// # Returns
    /// dθ / ds.
    ///
    /// # Cost
    /// O(1); for whole turns on a spine without a closed arc length the quadrature over a period on the first call.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, SweepSurface, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// // One turn around a circle of radius 2, 4π long.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let spine = Curve::Circle(Circle::new(frame, 2.0));
    /// let profile = Curve::Circle(Circle::new(Frame::new(Vec3::new(2.0, 0.0, 0.0), Vec3::Y, Vec3::X).expect("a frame"), 0.5));
    /// let s = SweepSurface::new(profile, spine, Vec3::Z, 0.0, Twist::Turns { turns: 1, runs: 1 });
    /// assert!((s.motion().rate() - 0.5).abs() < 1e-15);
    /// ```
    pub fn rate(&self) -> f64 {
        match self.twist {
            Twist::Rate(r) => r,
            Twist::Turns { turns, runs } => {
                let whole = TAU * f64::from(turns) / (f64::from(runs) * self.length_of_period());
                match self.binormal {
                    Binormal::Fixed | Binormal::Turning | Binormal::Still => whole,
                    Binormal::Minimizing => whole - self.turned_back() / self.length_of_period(),
                }
            }
        }
    }

    /// The angle about the tangent by which a rotation-minimizing frame comes back turned after a period of the closed
    /// spine, in [−π, π]: ψ over a period less the whole turns in it, which depend on the reference alone.
    fn turned_back(&self) -> f64 {
        let turn = self.period_of(&self.turn, &Spin(self));
        turn - TAU * (turn / TAU).round()
    }

    /// The axis of the frame, by its place among the local coordinates (c1, c2, T), about which alone the frame turns
    /// along the whole spine: c2, the direction of the motion, where the spine lies in a plane across it and the profile
    /// does not twist (θ = 0 there, so that c2 is the binormal). None otherwise, and also where the frame may turn
    /// about one axis for another reason.
    ///
    /// # Cost
    /// That of [`SweepMotion::rate`].
    fn turning_axis(&self) -> Option<usize> {
        /// The place of c2 among the local coordinates.
        const BINORMAL: usize = 1;
        let untwisted = compare_exact(self.rate(), 0.0, "the rate of the twist as defined, 0 for none");
        (self.binormal == Binormal::Fixed && untwisted == Ordering::Equal).then_some(BINORMAL)
    }

    /// Whether every carried point follows an affine line or a single circular motion in
    /// the spine parameter, including a stationary point. A fixed binormal on a circle
    /// carries the entire frame by the rotation of the spine, a frame that does not turn every
    /// point along a circle of its own.
    pub(crate) fn has_conic_paths(&self) -> bool {
        self.untwisted()
            && (matches!(self.spine, Curve::Line(_))
                || (matches!(self.spine, Curve::Circle(_))
                    && matches!(self.binormal, Binormal::Fixed | Binormal::Still)))
    }

    /// The motion where its frame turns at constant rates in its own axes: along a line, whatever its direction, and
    /// around a circle whose plane lies across the direction. None along any other spine, and around a circle whose
    /// axis leans on the direction by more than rounding: the frame turns with that lean then.
    ///
    /// # Cost
    /// That of [`SweepMotion::start`] and [`SweepMotion::rate`].
    pub(crate) fn steady(&self) -> Option<SteadyMotion> {
        let (path, speed) = match &self.spine {
            Curve::Line(line) => {
                let frame = self.start();
                let axes = [frame.x(), frame.y(), frame.z()];
                (
                    SteadyPath::Line {
                        origin: line.origin(),
                        axes,
                    },
                    1.0,
                )
            }
            Curve::Circle(circle) if self.binormal == Binormal::Fixed => {
                let (frame, binormal) = (circle.frame(), self.direction());
                let sense = match frame.z().side_within(binormal, 1.0, ANGULAR_RESOLUTION) {
                    Comparison::Greater => 1.0,
                    Comparison::Less => -1.0,
                    Comparison::Within => return None,
                };
                let lean = (binormal - frame.z() * sense).length();
                if compare_with_tolerance(lean, 0.0, residual_rounding_at(1.0)) == Comparison::Greater {
                    return None;
                }
                let path = SteadyPath::Circle {
                    centre: frame.origin(),
                    directions: [frame.x(), frame.y()],
                    radius: circle.radius(),
                    binormal,
                    sense,
                };
                (path, circle.radius())
            }
            Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => return None,
        };
        let twist = if self.untwisted() { 0.0 } else { self.rate() * speed };
        Some(SteadyMotion {
            path,
            twist,
            at: self.at,
        })
    }

    /// True if the twist is none at all: a rate of exactly 0, or no whole turn of a frame that comes back as it left
    /// (a rotation-minimizing frame does not, [`SweepMotion::rate`]).
    pub fn untwisted(&self) -> bool {
        match (self.twist, self.binormal) {
            (Twist::Rate(r), _) => {
                compare_exact(r, 0.0, "a rate as given: exactly 0 is no twist at all") == Ordering::Equal
            }
            (Twist::Turns { turns, .. }, Binormal::Fixed | Binormal::Turning | Binormal::Still) => turns == 0,
            (Twist::Turns { .. }, Binormal::Minimizing) => false,
        }
    }

    /// True if the motion moves everything as `other` does, up to the place where it starts: along the same spine with
    /// the same frame and twist, as the pieces of one sweep and the Faces merged from them have them. The frame that
    /// does not turn about the tangent ([`SweepMotion::minimizing`]) is the same whatever range it was made for. So the
    /// motion from one place to another is the same in both, wherever both are defined.
    ///
    /// # Cost
    /// The comparison of the spines.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, SweepMotion, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// let along = |at, twist| SweepMotion::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), Vec3::X, at, twist);
    /// assert!(along(0.0, Twist::Rate(0.5)).moves_as(&along(2.0, Twist::Rate(0.5))));
    /// assert!(!along(0.0, Twist::Rate(0.5)).moves_as(&along(0.0, Twist::Rate(0.4))));
    /// ```
    pub fn moves_as(&self, other: &SweepMotion) -> bool {
        let same_frame = match (self.binormal, other.binormal) {
            (Binormal::Minimizing, Binormal::Minimizing) => true,
            (a, b) => a == b && self.reference == other.reference,
        };
        same_frame
            && equal_exact(
                &self.spine,
                &other.spine,
                "the stored spines of two motions: one motion has the same values in both",
            )
            && equal_exact(
                &self.twist,
                &other.twist,
                "the stored twists of two motions: one motion has the same values in both",
            )
    }

    /// The screw of the motion where it is one: along a helix on a cylinder ([`SurfaceCurve::winding`]), the frame
    /// taken from the direction ([`Binormal::Turning`]), the direction along the axis of the helix within the angular
    /// resolution, and no twist. The tangent of the helix turns about the axis at the rate of the helix, and so does the
    /// frame it takes from the axis: the motion turns every point about the axis by `rate` and moves it along the axis
    /// by `rise` per unit of the parameter of the spine from `at` ([`SweepMotion::transform`]). None for every other
    /// motion, the rotation-minimizing frame along a helix among them, which turns against the screw.
    ///
    /// # Returns
    /// How the spine winds about the axis of the screw.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Curve, Frame, SurfaceCurve, SweepMotion, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let helix = Curve::Surface(Arc::new(SurfaceCurve::helix(&axis, 3.0, 8.0, 2.0, false, 0.0)));
    /// let screw = SweepMotion::new(helix.clone(), Vec3::Z, 0.0, Twist::Rate(0.0)).screw().expect("a screw");
    /// assert_eq!((screw.axis, screw.rise), (Vec3::Z, 8.0));
    /// assert_eq!(SweepMotion::new(helix, Vec3::Z, 0.0, Twist::Rate(0.5)).screw(), None, "twisted");
    /// ```
    pub fn screw(&self) -> Option<Winding> {
        let Curve::Surface(helix) = &self.spine else {
            return None;
        };
        let Surface::Cylinder(_) = helix.surface() else {
            return None;
        };
        let winding = helix.winding()?;
        let by_direction = match self.binormal {
            Binormal::Turning => true,
            Binormal::Fixed | Binormal::Minimizing | Binormal::Still => false,
        };
        let along_axis = self
            .direction()
            .is_parallel_within(winding.axis, 1.0, ANGULAR_RESOLUTION);
        (by_direction && along_axis && self.untwisted()).then_some(winding)
    }

    /// The length of a period of the closed spine.
    fn length_of_period(&self) -> f64 {
        self.period_of(&self.length, &Speed(&self.spine))
    }

    /// The signed arc length of the spine from `at` to `v`: in closed form on a line and a circle and on a helix on a
    /// cylinder or a cone ([`SurfaceCurve::closed_length`]); otherwise the integral of its speed kept per span
    /// ([`SweepMotion::integral_to`]).
    pub(crate) fn spine_length(&self, v: f64) -> f64 {
        let closed = match &self.spine {
            Curve::Line(_) | Curve::Circle(_) => Some(
                self.spine
                    .arc_length_from(self.at, v, 0)
                    .expect("the arc length of a line and a circle has a closed form")[0],
            ),
            Curve::Surface(c) => c.closed_length(self.at, v),
            Curve::Ellipse(_) | Curve::Nurbs(_) => None,
        };
        closed.unwrap_or_else(|| self.integral_to(&self.length, v, &Speed(&self.spine)))
    }

    /// The turn ψ(v) by which a rotation-minimizing frame is turned about T against the frame by its reference
    /// direction ([`Binormal::Minimizing`]), the integral of −(d · T)(T′ · N) / |d × T| from `at` kept per span
    /// ([`SweepMotion::integral_to`]); 0 for every other frame.
    fn minimizing_turn(&self, v: f64) -> f64 {
        match self.binormal {
            Binormal::Minimizing => self.integral_to(&self.turn, v, &Spin(self)),
            Binormal::Fixed | Binormal::Turning | Binormal::Still => 0.0,
        }
    }

    /// What the integral of `f` grows by over a period of the closed spine from `at`, the jump of `f` at its end
    /// included ([`AlongSpine::jump`]), kept in `kept`.
    fn period_of(&self, kept: &SpineIntegral, f: &impl AlongSpine) -> f64 {
        let period = self.spine.period().expect("a period of a closed spine");
        *kept
            .period
            .get_or_build(|| self.integral_ahead(kept, self.at + period, f) + f.jump())
    }

    /// The span of `f` that holds `v` ([`AlongSpine::span_at`]), as far as `f` is integrated ([`AlongSpine::reach`]).
    fn span_within(&self, v: f64, f: &impl AlongSpine) -> (f64, f64) {
        let (lo, hi) = f.span_at(v);
        Range::new(lo, hi)
            .meet_exact(f.reach())
            .map_or((lo, hi), |part| part.ends())
    }

    /// The signed integral of `f` along the spine from `at` to `v`, kept in `kept`: on a closed spine a whole period is
    /// the integral over a period ([`SweepMotion::period_of`]) where `f` is integrated over all of it; otherwise from
    /// the value kept at the boundary of the span of v nearest to `at` and that within the span
    /// ([`SweepMotion::integral_in_span`]).
    ///
    /// # Cost
    /// A lookup and a polynomial; on the first ask beyond the spans kept, the integrals over the spans between.
    fn integral_to(&self, kept: &SpineIntegral, v: f64, f: &impl AlongSpine) -> f64 {
        if let Some(period) = self.spine.period()
            && f.reach().is_all()
        {
            let n = periods_from(v, self.at, period);
            let ahead = self.integral_ahead(kept, v + n * period, f);
            return match compare_exact(n, 0.0, "a whole number of periods, exactly 0 within the first") {
                Ordering::Equal => ahead,
                Ordering::Less | Ordering::Greater => ahead - n * self.period_of(kept, f),
            };
        }
        match compare_exact(
            v,
            self.at,
            "a parameter against the start, where both integrals are zero",
        ) {
            Ordering::Greater | Ordering::Equal => self.integral_ahead(kept, v, f),
            Ordering::Less => self.integral_behind(kept, v, f),
        }
    }

    /// [`SweepMotion::integral_to`] at v ≥ `at`: the integral kept at the start of the span of v plus that within it.
    fn integral_ahead(&self, kept: &SpineIntegral, v: f64, f: &impl AlongSpine) -> f64 {
        let (lo, hi) = self.span_within(v, f);
        if compare_exact(
            lo,
            self.at,
            "a boundary of a span against the start, both exact parameters",
        ) != Ordering::Greater
        {
            return self.integral_in_span(kept, (lo, hi), self.at, v, f);
        }
        let before = match kept.ahead.get(total_order_key(lo)) {
            Some(before) => before,
            None => {
                let bounds = f.spans(self.at, lo);
                let mut sum = 0.0;
                for w in bounds.windows(2) {
                    sum = kept
                        .ahead
                        .get_or_build(total_order_key(w[1]), || sum + f.over(w[0], w[1]));
                }
                sum
            }
        };
        before + self.integral_in_span(kept, (lo, hi), lo, v, f)
    }

    /// [`SweepMotion::integral_to`] at v < `at` on an open spine: minus the integral kept from the end of the span of v
    /// to `at`, plus the (negative) integral from that end back to v.
    fn integral_behind(&self, kept: &SpineIntegral, v: f64, f: &impl AlongSpine) -> f64 {
        let (lo, hi) = self.span_within(v, f);
        if compare_exact(
            hi,
            self.at,
            "a boundary of a span against the start, both exact parameters",
        ) != Ordering::Less
        {
            return self.integral_in_span(kept, (lo, hi), self.at, v, f);
        }
        let after = match kept.behind.get(total_order_key(hi)) {
            Some(after) => after,
            None => {
                let bounds = f.spans(hi, self.at);
                let mut sum = 0.0;
                for w in bounds.windows(2).rev() {
                    sum = kept
                        .behind
                        .get_or_build(total_order_key(w[0]), || sum + f.over(w[0], w[1]));
                }
                sum
            }
        };
        self.integral_in_span(kept, (lo, hi), hi, v, f) - after
    }

    /// The integral of `f` from `from` to `to`, signed, both in the span [lo, hi] of the spine ([`CurveEval::span_at`]):
    /// from the integral over the span as polynomials, kept once built ([`Antiderivative`], to the target of `f` over
    /// the span). On a span without a bound (the ray of an extension) `f` integrates between both without keeping.
    fn integral_in_span(
        &self,
        kept: &SpineIntegral,
        (lo, hi): (f64, f64),
        from: f64,
        to: f64,
        f: &impl AlongSpine,
    ) -> f64 {
        if !lo.is_finite() || !hi.is_finite() {
            return f.between(from, to);
        }
        // A span that begins where the reach of `f` ends holds nothing of it.
        if compare_exact(lo, hi, "the ends of the part of a span within the reach of a function") == Ordering::Equal {
            return 0.0;
        }
        let integral = kept.within.get_or_build(total_order_key(lo), || {
            Arc::new(
                f.integral(lo, hi)
                    .expect("the spine is regular, so the integral of a smooth function of it converges over a span"),
            )
        });
        let at = |t: f64| {
            integral.value(clamp_exact(
                t,
                lo,
                hi,
                "a parameter in a span, which reducing it by a period may leave by its rounding",
            ))
        };
        at(to) - at(from)
    }

    /// Writes N terms of the angular velocity from spine derivatives through order N + 1.
    /// The spine and frame are regular at the evaluation point and 1 ≤ N ≤ MAX_DERIVATIVE_ORDER.
    fn fill_velocity<const N: usize>(
        &self,
        p: &[Vec3; NEXT_DERIVATIVE_ORDER + 1],
        rate: f64,
        omega: &mut [Vec3; MAX_DERIVATIVE_ORDER],
    ) {
        let p1 = Jet3::<f64, N>::of(std::array::from_fn(|k| p[k + 1]));
        let p2 = Jet3::<f64, N>::of(std::array::from_fn(|k| p[k + 2]));
        let w = angular_velocity(p1, p2, self.direction(), self.binormal, rate);
        for (k, slot) in omega[..N].iter_mut().enumerate() {
            *slot = w.at(k);
        }
    }

    /// The frame of the motion at v with the derivatives up to `order` (see [`Moving`]): the axes N and B from the
    /// tangent ([`SweepMotion::axes`]), turned by the twist θ = rate · s, and the angular velocity with its derivatives
    /// up to the order `order` − 1. Along a spine across the direction in closed form by the signed turn of the tangent
    /// α′ = w / q with w = (P′ × P″) · B, q = σ² and σ = |P′|:
    /// - α″ = w′/q − α′·q′/q and α‴ = w″/q − w′·q′/q² − α″·q′/q − α′·q″/q + α′·q′²/q², with w′ = (P′ × P‴) · B,
    ///   w″ = (P″ × P‴ + P′ × P⁗) · B, q′ = 2·P′ · P″, q″ = 2·(P″ · P″ + P′ · P‴);
    /// - ω = θ′·T + α′·B, ω′ = θ″·T + θ′·α′·N + α″·B, ω″ = (θ‴ − θ′·α′²)·T + (2·θ″·α′ + θ′·α″)·N + α‴·B, from
    ///   T′ = α′·N and N′ = −α′·T;
    ///
    /// along any other spine by [`angular_velocity`] on jets of the derivatives of the spine up to P⁽ᵒʳᵈᵉʳ⁺¹⁾ (the
    /// places above them 0, which only the derivatives of ω above those asked for read). A frame that does not turn at
    /// all has the axes of space and ω = 0.
    fn moving(&self, v: f64, order: usize) -> Moving {
        let known = (order + 1).min(MAX_DERIVATIVE_ORDER);
        let d = self.spine.derivatives(v, known);
        let mut point = [Vec3::ZERO; MAX_DERIVATIVE_ORDER + 1];
        for (k, slot) in point.iter_mut().enumerate().take(order + 1) {
            *slot = d.at(k);
        }
        if self.binormal == Binormal::Still {
            return Moving {
                point,
                c1: Vec3::X,
                c2: Vec3::Y,
                c3: Vec3::Z,
                omega: [Vec3::ZERO; MAX_DERIVATIVE_ORDER],
            };
        }
        let p1 = d.at(1);
        let tangent = p1.normalized().expect("the spine of a sweep has a tangent everywhere");
        let (normal, b) = self.axes(v, tangent);
        // Without a twist nothing goes with the length, which costs an integral along the spine.
        let (s, rate) = match self.untwisted() {
            true => ([0.0; MAX_DERIVATIVE_ORDER + 1], 0.0),
            false => (d.arc_length(self.spine_length(v), order), self.rate()),
        };
        let (sin, cos) = sin_cos(rate * s[0] + self.minimizing_turn(v));
        let c1 = normal * cos + b * sin;
        let c2 = normal * -sin + b * cos;
        let mut omega = [Vec3::ZERO; MAX_DERIVATIVE_ORDER];
        let fourth = || {
            self.spine
                .fourth_derivative(v)
                .expect("the spine of a sweep has a fourth derivative in closed form")
        };
        match self.binormal {
            Binormal::Fixed if order >= 1 => {
                let p2 = d.at(2);
                let q = p1.dot(p1);
                let w = p1.cross(p2).dot(b);
                let a1 = w / q;
                let theta = [rate * s[1], rate * s[2], rate * s[3]];
                omega[0] = tangent * theta[0] + b * a1;
                if order >= 2 {
                    let p3 = d.at(3);
                    let dq = 2.0 * p1.dot(p2);
                    let dw = p1.cross(p3).dot(b);
                    let a2 = dw / q - a1 * dq / q;
                    omega[1] = tangent * theta[1] + normal * (theta[0] * a1) + b * a2;
                    if order >= 3 {
                        let p4 = fourth();
                        let ddq = 2.0 * (p2.dot(p2) + p1.dot(p3));
                        let ddw = (p2.cross(p3) + p1.cross(p4)).dot(b);
                        let a3 = ddw / q - dw * dq / (q * q) - a2 * dq / q - a1 * ddq / q + a1 * dq * dq / (q * q);
                        omega[2] = tangent * (theta[2] - theta[0] * a1 * a1)
                            + normal * (2.0 * theta[1] * a1 + theta[0] * a2)
                            + b * a3;
                    }
                }
            }
            Binormal::Turning | Binormal::Minimizing if order >= 1 => {
                // The k-th derivative of a carried point uses ω through order k − 1.
                let mut p = [Vec3::ZERO; NEXT_DERIVATIVE_ORDER + 1];
                for (k, slot) in p.iter_mut().enumerate().take(known + 1) {
                    *slot = d.at(k);
                }
                if order == MAX_DERIVATIVE_ORDER {
                    p[NEXT_DERIVATIVE_ORDER] = fourth();
                }
                match order {
                    1 => self.fill_velocity::<1>(&p, rate, &mut omega),
                    2 => self.fill_velocity::<2>(&p, rate, &mut omega),
                    MAX_DERIVATIVE_ORDER => self.fill_velocity::<MAX_DERIVATIVE_ORDER>(&p, rate, &mut omega),
                    _ => unreachable!("velocity is needed for derivatives of orders one through three"),
                }
            }
            Binormal::Fixed | Binormal::Turning | Binormal::Minimizing | Binormal::Still => {}
        }
        Moving {
            point,
            c1,
            c2,
            c3: tangent,
            omega,
        }
    }

    /// Bounds of |ω⁽ᵏ⁾| for k = 0 … 3 over [v0, v1] of the angular velocity ω of the frame with the twist
    /// ([`angular_velocity`]), by interval arithmetic on jets of the order 3: P′ from the box of the derivative of the
    /// spine; P″ … P⁽⁴⁾ in the centred form ([`Range::centred_coordinates`]), their values at the middle within the
    /// bound of the next order (in `higher`, those of the lengths of P″ … P⁽⁵⁾) times the reach from it, met with the
    /// range symmetric about 0 from their own bound; P⁽⁵⁾ symmetric. ∞ where the box of P′ holds the origin, so that
    /// q = P′ · P′ encloses 0, or, along a spine that does not lie across the direction, where the enclosure of
    /// |d × P′|² does. As in the Taylor patches, the error of the evaluation at the middle is not added.
    fn angular_velocity_bounds(&self, v0: f64, v1: f64, higher: [UpperBound; 4]) -> [UpperBound; 4] {
        let d = self.spine.derivative_box(v0, v1);
        let first = std::array::from_fn(|k| Range::new(d.min.component(k), d.max.component(k)));
        let range = Range::new(v0, v1);
        let middle = range.middle();
        let reach = range.reach_from(middle);
        let at = self.spine.derivatives(middle, 3);
        let fourth = self.spine.fourth_derivative(middle);
        // P⁽ᵏ⁾ for k = 2, 3, 4: centred where its value at the middle and the bound of the next order are known.
        let centred = |value: Option<Vec3>, own: UpperBound, next: UpperBound| {
            Range::centred_coordinates(value, own, next, reach)
        };
        let p = [
            centred(Some(at.at(2)), higher[0], higher[1]),
            centred(Some(at.at(3)), higher[1], higher[2]),
            centred(fourth, higher[2], higher[3]),
            centred(None, higher[3], UpperBound::new(f64::INFINITY)),
        ];
        let p1: Jet3<Range, 4> = Jet3::of_ranges([first, p[0], p[1], p[2]]);
        let p2: Jet3<Range, 4> = Jet3::of_ranges(p);
        let omega = angular_velocity(p1, p2, self.direction(), self.binormal, self.rate());
        std::array::from_fn(|k| UpperBound::length_over(omega.ranges(k)))
    }

    /// The angular velocity ω of the frame at v with its derivatives up to the third, one order above those of
    /// [`SweepMotion::moving`] ([`angular_velocity`] at a point), and P⁗(v). Empty where the spine has no fourth or
    /// fifth derivative in closed form ([`Curve::fifth_derivative`]), which the invariant excludes.
    ///
    /// # Preconditions
    /// `v` is finite and lies in the domain of the spine.
    ///
    /// # Cost
    /// The derivatives of the spine up to the fifth and O(1) arithmetic on jets of four numbers.
    fn turning_to_third(&self, v: f64) -> Option<([Vec3; NEXT_DERIVATIVE_ORDER], Vec3)> {
        let d = self.spine.derivatives(v, MAX_DERIVATIVE_ORDER);
        let (fourth, fifth) = (self.spine.fourth_derivative(v)?, self.spine.fifth_derivative(v)?);
        let p1 = Jet3::of([d.at(1), d.at(2), d.at(3), fourth]);
        let p2 = Jet3::of([d.at(2), d.at(3), fourth, fifth]);
        let omega = angular_velocity(p1, p2, self.direction(), self.binormal, self.rate());
        Some((std::array::from_fn(|k| omega.at(k)), fourth))
    }

    /// The rigid motion M(v) that carries the profile from v = `at` to v: F(v) · Rot_z(θ(v)) · F(at)⁻¹.
    ///
    /// # Parameters
    /// - `v`: the parameter of the spine.
    ///
    /// # Returns
    /// The motion; the profile transformed by it is the u line at v.
    ///
    /// # Preconditions
    /// `v` is finite and lies in the domain of the spine.
    ///
    /// # Cost
    /// One evaluation of the frame at v and the composition of two transforms.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, CurveEval, Line, SweepSurface, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// // Along a straight spine without twist the motion is the translation along it.
    /// let profile = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    /// let s = SweepSurface::new(profile, spine, Vec3::Y, 0.0, Twist::Rate(0.0));
    /// assert!(s.motion().transform(2.0).apply_point(Vec3::X).dist(Vec3::new(1.0, 0.0, 2.0)) < 1e-15);
    /// ```
    pub fn transform(&self, v: f64) -> Transform {
        let m = self.moving(v, 0);
        self.start()
            .to_world()
            .inverse()
            .then(&Transform::new(Mat3::from_columns(m.c1, m.c2, m.c3), m.point[0]))
    }

    /// The range over [v0, v1] of the angle by which the profile is turned about T against the axes of the frame by the
    /// direction ([`SweepMotion::axes`]): the twist θ, at both ends as the arc length grows with v, and for a
    /// rotation-minimizing frame its turn ψ against that frame ([`Binormal::Minimizing`]).
    ///
    /// # Parameters
    /// - `v0`: the start of the range of the spine.
    /// - `v1`: the end of the range of the spine.
    ///
    /// # Returns
    /// The range of θ, in radians.
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite.
    ///
    /// # Cost
    /// Two arc lengths of the spine.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, SweepMotion, Twist};
    /// use pm_numerics::{Range, Vec3};
    ///
    /// let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    /// let m = SweepMotion::new(spine, Vec3::Y, 1.0, Twist::Rate(-0.5));
    /// assert_eq!(m.twist_range(0.0, 3.0), Range::new(-1.0, 0.5));
    /// ```
    pub fn twist_range(&self, v0: f64, v1: f64) -> Range {
        let twist = self.rate_range(v0, v1);
        match self.binormal {
            Binormal::Fixed | Binormal::Turning | Binormal::Still => twist,
            Binormal::Minimizing => {
                let about = self.direction_rates(v0, v1).map(|[_, _, about]| about);
                twist.plus(self.minimizing_turn_range(v0, v1, about))
            }
        }
    }

    /// The range of the twist θ over [v0, v1], rate · s, without the turn ψ of a rotation-minimizing frame.
    fn rate_range(&self, v0: f64, v1: f64) -> Range {
        if self.untwisted() {
            return Range::point(0.0);
        }
        let rate = self.rate();
        Range::spanning(rate * self.spine_length(v0), rate * self.spine_length(v1))
    }

    /// The range of the turn ψ of a rotation-minimizing frame against the frame by its reference direction over
    /// [v0, v1] ([`Binormal::Minimizing`]): ψ at the middle of the range, within the integral of its rate from there,
    /// |r_T|_max · σ_max · h with r_T the rate `about` of the frame by the direction about T over the range
    /// ([`SweepMotion::direction_rates`], none without a bound), σ_max the bound of the speed of the spine and h the
    /// reach of the range from its middle; a whole turn about it where that is not below π or not bounded, and about 0
    /// where the range has no end.
    ///
    /// # Cost
    /// ψ at the middle and the bound of the speed.
    fn minimizing_turn_range(&self, v0: f64, v1: f64, about: Option<Range>) -> Range {
        if !(v0.is_finite() && v1.is_finite()) {
            return Range::around(0.0, PI);
        }
        let range = Range::new(v0, v1);
        let middle = range.middle();
        let spread = match (about, self.spine.derivative_bound(v0, v1)) {
            (Some(about), Some(speed)) => {
                (UpperBound::new(speed) * UpperBound::new(about.largest_magnitude()) * range.reach_from(middle)).value()
            }
            _ => f64::INFINITY,
        };
        let spread = smaller_exact(
            spread,
            PI,
            "a bound of the angle by which the frame turns against the whole turn, beyond which it says nothing; a tie \
             changes nothing",
        );
        Range::around(self.minimizing_turn(middle), spread)
    }

    /// The range of the speed through a moving plane: for the points p of `local`, a box in the frame at `at` (x along
    /// N, y along B, z along T, [`SweepMotion::start`]), carried by the motion, and v in [v0, v1], the component of the
    /// velocity of p per arc length of the spine, in the direction of growing v, along the normal n of a plane that
    /// turns with the frame, `normal` in the same frame at `at`. With (X, Y) the coordinates (x, y) turned by the twist
    /// θ and w = (w_N, w_B, w_T) the rates per length at which the frame turns about its axes, the twist included in
    /// w_T ([`SweepMotion::velocity`]), the velocity is (w_B · z − w_T · Y, w_T · X − w_N · z, 1 + w_N · Y − w_B · X)
    /// in (N, B, T) and its component n_z · (1 + w_N · Y − w_B · X) + z · (w_B · n′_x − w_N · n′_y) + w_T · (n_y · x −
    /// n_x · y), with n′ the normal turned by θ; the last term is free of θ, which turns both factors of the cross
    /// product. Along a spine across the direction w = (0, κ, rate) with κ the signed curvature of the spine about B:
    /// n_z · (1 − κ · X) + κ · z · n′_x + rate · (n_y · x − n_x · y). Enclosed by interval arithmetic, so it shrinks
    /// with the box and the range of v.
    ///
    /// For a profile on the plane of `normal`, a point moves forward through its plane while the speed is positive:
    /// for a profile across a path in a plane (n along T) while 1 − κ · X > 0, short of the centre of curvature.
    ///
    /// # Parameters
    /// - `local`: the box of the points, in the frame at `at`.
    /// - `normal`: the unit normal of the plane, in the frame at `at`.
    /// - `v0`: the start of the range of the spine.
    /// - `v1`: the end of that range.
    ///
    /// # Returns
    /// The range of the speed; none where the spine has no range of the turn of its frame
    /// ([`SweepMotion::velocity`]).
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite; `normal` is a unit vector.
    ///
    /// # Cost
    /// The range of the turn of the frame, two arc lengths and the turn of two boxes.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, SweepMotion, Twist};
    /// use pm_numerics::{Box3, Vec3};
    ///
    /// // The circle of radius 2 about the origin in the plane z = 0, from (2, 0, 0): N points to the centre, so a
    /// // point across the path at x = −1, outside, moves at 1 − κ · x = 1 + 1/2, one at x = 3, beyond the centre,
    /// // backwards.
    /// let spine = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let m = SweepMotion::new(spine, Vec3::Z, 0.0, Twist::Rate(0.0));
    /// let near = Box3::new(Vec3::new(-1.0, 0.0, 0.0), Vec3::new(-1.0, 0.0, 0.0));
    /// let speed = m.normal_speed(&near, Vec3::Z, 0.0, 1.0).expect("a circle");
    /// assert!((speed.lo() - 1.5).abs() < 1e-12 && (speed.hi() - 1.5).abs() < 1e-12);
    /// let far = Box3::new(Vec3::new(3.0, 0.0, 0.0), Vec3::new(3.0, 0.0, 0.0));
    /// assert!(m.normal_speed(&far, Vec3::Z, 0.0, 1.0).expect("a circle").hi() < 0.0);
    /// ```
    pub fn normal_speed(&self, local: &Box3, normal: Vec3, v0: f64, v1: f64) -> Option<Range> {
        Some(self.carried(local, v0, v1)?.speed_along(normal))
    }

    /// The ranges of the velocity of the points of `local`, a box in the frame at `at` ([`SweepMotion::start`]),
    /// carried by the motion over [v0, v1], per arc length of the spine in the direction of growing v, in the moving
    /// frame (N, B, T): (w_B · z − w_T · Y, w_T · X − w_N · z, 1 + w_N · Y − w_B · X) with (X, Y) the coordinates
    /// (x, y) turned by the twist and w = (w_N, w_B, w_T) the rates per length at which the frame turns about its axes,
    /// the rate of the twist in w_T (from P′ and P″ by interval arithmetic); along a spine across the direction
    /// (κ · z − rate · Y, rate · X, 1 − κ · X) with κ the signed curvature of the spine about B. A point does not move where all three are
    /// zero: on the axis about which the frame turns.
    ///
    /// # Returns
    /// The three ranges; none where the spine has no range of the turn of its frame: across the direction no range of
    /// its curvature ([`Curve::signed_curvature_range`]), otherwise no bounds of its first two derivatives or a box of
    /// P′ that comes near the origin or the line of the direction.
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite.
    ///
    /// # Cost
    /// The range of the turn of the frame, two arc lengths and the turn of a box.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, SweepMotion, Twist};
    /// use pm_numerics::{Box3, Vec3};
    ///
    /// // Along the circle of radius 2 about the origin, from (2, 0, 0): its centre, at x = 2 in the frame there,
    /// // stays.
    /// let spine = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let m = SweepMotion::new(spine, Vec3::Z, 0.0, Twist::Rate(0.0));
    /// let centre = Box3::new(Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0));
    /// let [n, b, t] = m.velocity(&centre, 0.0, 1.0).expect("a circle");
    /// assert!(n.largest_magnitude() < 1e-12 && b.largest_magnitude() < 1e-12 && t.largest_magnitude() < 1e-12);
    /// ```
    pub fn velocity(&self, local: &Box3, v0: f64, v1: f64) -> Option<[Range; 3]> {
        let c = self.carried(local, v0, v1)?;
        Some(SweepSurface::velocity_ranges(&c))
    }

    /// The side of the plane of a profile to which this motion, run from its start up to `to`, carries the points of
    /// `curves` (the profile, where it lies in the world, before the motion): by the sign of the speed J of its points
    /// along the normal of the profile as it turns with the frame, per length of the spine in the direction of travel
    /// ([`SweepMotion::normal_speed`]). The profile is [`PlaneCrossing::Forward`] if J lies above zero everywhere by more
    /// than the tolerance times the rate at which the motion turns over the part of the spine, |w|_max + |rate| with w the
    /// rates of the turn of the frame ([`SweepMotion::turn_rates`]; in a plane (0, κ, 0)); J over that rate is a length:
    /// for a profile across a path in a plane the distance from the centre of curvature, for a turn the distance from the
    /// axis. It is [`PlaneCrossing::Backward`] if J lies below zero everywhere so, and [`PlaneCrossing::Folds`] where J
    /// lies within that tolerance of zero somewhere or takes both signs: there the profile reaches the centre of
    /// curvature, crosses the axis of a turn, or turns faster by the twist than it moves, and the surface would fold over
    /// itself.
    ///
    /// With `fit` the rows are also scaled and turned to a second rail ([`FitRun`]): a point of the profile carried to X
    /// is moved to P + S (X − P), with P the point of the spine and S = σ R the similarity that takes the carried marked
    /// point onto the rail point, and the normal of the plane is turned by R. The speed of a point is then the component
    /// along R n of P′ + S′ y + S (ω × y) with y = X − P and ω the turn of the frame: the points of the plane move as a
    /// similarity, scaled at the rate |σ′/σ| and turned at the rate |ω_R| of R besides that of the frame, and the rate by
    /// which the tolerance is multiplied is the sum of the three: J over it is again a length, the distance from the
    /// centre of the similarity. S′ is enclosed from the box and the tangent of the rail over the part of the spine
    /// ([`crate::MeasuredChain::over`]) by jets of ranges; where it has no bound (the carried marked point lies against
    /// the rail point, so that no smallest rotation in space takes it there, or the rail point comes to the spine) the
    /// cell is not clear. Where the spine, the rail and the marked point lie in one plane, the smallest rotation is the
    /// turn about its normal ([`SweepMotion::fit_plane`]), which passes a half turn smoothly, and the cell is bounded
    /// there.
    ///
    /// A point whose speed through the plane lies within that tolerance but which moves (its velocity,
    /// [`SweepMotion::velocity`], beyond the tolerance) moves along the plane: it lies on the boundary of a profile on one
    /// side (a curve on the line where a turn about an axis off the plane moves along it) and takes neither side, where
    /// the surface of its curve stays regular there: on a curve whose surface is analytic
    /// ([`CarriedCurve::analytic`]), or where the velocity crosses the curve, its part across the unit tangent beyond the
    /// tolerance, which keeps a sweep surface regular. A profile all of whose points move so is
    /// [`PlaneCrossing::Along`].
    ///
    /// Decided per cell of a curve and a part of the range of the spine, from the box of the curve in the frame at the
    /// start of the motion, for a line from its ends, between whose speeds those of its points lie. A cell that is not
    /// clear is quartered. One over whose part of the spine the turn of the frame has no bound (a range over which the
    /// tangents turn so far that the box of P′ reaches the line of the direction) is halved along the spine alone, and
    /// so is one of a line with speeds to both sides: a line whose ends move to different sides folds, so only the part
    /// of the spine can clear it. After [`FOLD_HALVINGS`] divisions, and as many more as halve the run down to the
    /// spans of the spine, a cell that is still not clear folds.
    ///
    /// # Parameters
    /// - `curves`: the curves of the profile, where it lies before the motion.
    /// - `normal`: the unit normal of the plane of the profile, in the world where the profile lies; its sign names the
    ///   side that is forward.
    /// - `to`: where the motion is run to, a parameter of the spine in its domain.
    /// - `forward`: 1 if `to` lies beyond the start of the motion along the parameter of the spine, −1 if before it.
    /// - `fit`: the scale and turn to a second rail that the rows take, if they do.
    /// - `tol`: the tolerance of the profile, a length.
    ///
    /// # Preconditions
    /// `normal` is a unit vector; `forward` is ±1 and has the sign of `to` − [`SweepMotion::at`]; the curves meet the
    /// invariant of [`CarriedCurve`] and lie in the plane of `normal`; `fit` meets its invariant ([`FitRun`]) and is
    /// given only for a motion whose frame follows the spine ([`SweepMotion::follows`]).
    ///
    /// # Cost
    /// Per cell the range of the turn of the frame, the speed and, near the tolerance, the velocity and a tangent cone;
    /// with `fit` in addition the box and the tangent of the rail over the part of the spine and some five hundred
    /// operations on ranges; in practice a few cells per curve and per span of the spine, at most 4^[`FOLD_HALVINGS`]
    /// per curve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CarriedCurve, Circle, Curve, Frame, Line, PlaneCrossing, SweepMotion, Twist};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    ///
    /// // The circle of radius 2 about the origin in z = 0, run from (2, 0, 0) along y; its centre of curvature, the
    /// // origin, lies 2 from the start. A segment across the path, in the plane y = 0 whose normal is the direction of
    /// // travel, from x = 0.5 to x = 1.5 lies short of the centre: its points move forward. A segment from x = 1 to
    /// // x = −1 reaches the centre and passes it: the surface folds.
    /// let spine = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let motion = SweepMotion::new(spine, Vec3::Z, 0.0, Twist::Rate(0.0));
    /// let across = |from: f64, to: f64| {
    ///     let line = Curve::Line(Line::new(Vec3::new(from, 0.0, 0.0), Vec3::X));
    ///     [CarriedCurve { curve: line, t0: 0.0, t1: to - from, analytic: false }]
    /// };
    /// let side = |curves: &[CarriedCurve]| {
    ///     motion.plane_crossing(curves, Vec3::Y, (1.0, 1.0), None, LINEAR_RESOLUTION)
    /// };
    /// assert_eq!(side(&across(0.5, 1.5)), PlaneCrossing::Forward);
    /// assert_eq!(side(&across(-1.0, 1.0)), PlaneCrossing::Folds);
    /// ```
    pub fn plane_crossing(
        &self,
        curves: &[CarriedCurve],
        normal: Vec3,
        (to, forward): (f64, f64),
        fit: Option<&FitRun<'_>>,
        tol: f64,
    ) -> PlaneCrossing {
        let local = self.start().to_world().inverse();
        let normal = local.apply_vector(normal);
        let placed: Vec<Curve> = curves.iter().map(|c| c.curve.transformed(&local)).collect();
        let along = Range::spanning(self.at(), to);
        assert!(
            fit.is_none() || self.follows(),
            "rows are fitted to a second rail by a frame that follows the spine"
        );
        match fit {
            None => decide(self, curves, &placed, normal, (along, forward), tol),
            Some(run) => {
                let fitted = Fitted::new(self, run, local.apply_point(run.mark), (to, forward), tol);
                decide(&fitted, curves, &placed, normal, (along, forward), tol)
            }
        }
    }

    /// The coordinates of `local` and its x and y turned by the twist over [v0, v1], with the turn of the frame over
    /// that range ([`SweepMotion::turning`]): what the speeds of the points of a box need.
    fn carried(&self, local: &Box3, v0: f64, v1: f64) -> Option<CarriedBox> {
        self.turning(v0, v1).map(|turning| turning.carry(local))
    }

    /// The rates of the turn of the frame over [v0, v1], without the twist ([`SweepMotion::turn_rates`]) and with it
    /// (the rate of the twist added about T), and the range of the twist ([`SweepMotion::twist_range`]); none where the
    /// spine gives no range of the turn.
    fn turning(&self, v0: f64, v1: f64) -> Option<Turning> {
        // The rates of a rotation-minimizing frame and the range of its ψ come from the same enclosure, that of the
        // frame by the direction.
        let mut travel = [Range::point(0.0), Range::point(0.0), Range::point(1.0)];
        let (untwisted, twist) = match self.binormal {
            Binormal::Still => {
                travel = self.spine.tangent_cone(v0, v1).coordinate_ranges();
                ([Range::point(0.0); 3], Range::point(0.0))
            }
            Binormal::Fixed | Binormal::Turning => (self.turn_rates(v0, v1)?, self.twist_range(v0, v1)),
            Binormal::Minimizing => {
                let [n, b, about] = self.direction_rates(v0, v1)?;
                let turn = self.minimizing_turn_range(v0, v1, Some(about));
                ([n, b, Range::point(0.0)], self.rate_range(v0, v1).plus(turn))
            }
        };
        let [wn, wb, wt] = untwisted;
        Some(Turning {
            rates: [wn, wb, wt.plus(Range::point(self.rate()))],
            untwisted,
            twist,
            travel,
        })
    }

    /// The ranges over [v0, v1] of the rates per length of the spine at which the frame turns, without the twist, as
    /// components along the axes N, B and T of the frame by the direction ([`SweepMotion::axes`], [`turn_rates_over`]):
    /// across the direction (0, κ, 0) with κ the signed curvature of the spine about it
    /// ([`Curve::signed_curvature_range`]); for a rotation-minimizing frame those of the frame by the direction without
    /// the turn about T, (r_N, r_B, 0), the curvature vector turned a quarter about T; otherwise from the box of P′
    /// ([`CurveEval::derivative_box`]) and P″ in the centred form ([`Range::centred_coordinates`]), its value at the
    /// middle within the bound of P‴ times the reach from it, met with the range symmetric about 0 from its own bound
    /// ([`CurveEval::derivative_bounds_to_fourth`]).
    ///
    /// # Returns
    /// The three ranges; none where the spine has no range of its curvature (across the direction), and otherwise over
    /// a range without end, where the spine has no finite bound of P″, or where an enclosure is not finite: the box of
    /// P′ comes near the origin or near the line of the direction.
    ///
    /// # Preconditions
    /// v0 ≤ v1.
    ///
    /// # Cost
    /// Across the direction that of [`Curve::signed_curvature_range`]; otherwise the box of P′, the bounds of the
    /// derivatives of the spine, its second derivative at the middle and some fifty operations on ranges.
    pub fn turn_rates(&self, v0: f64, v1: f64) -> Option<[Range; 3]> {
        match self.binormal {
            Binormal::Fixed => {
                let curvature = self.spine.signed_curvature_range(v0, v1, self.direction())?;
                Some([Range::point(0.0), curvature, Range::point(0.0)])
            }
            Binormal::Still => Some([Range::point(0.0); 3]),
            Binormal::Turning => self.direction_rates(v0, v1),
            Binormal::Minimizing => {
                // The frame by the direction turns at (r_N, r_B, r_T); the minimizing frame does not turn about T.
                let [n, b, _] = self.direction_rates(v0, v1)?;
                Some([n, b, Range::point(0.0)])
            }
        }
    }

    /// The ranges over [v0, v1] of the rates of the turn of the frame by the direction off the plane across it
    /// ([`Binormal::Turning`], [`turn_rates_over`]); see [`SweepMotion::turn_rates`]. Where the direction changes along
    /// the spine ([`Reference::Sections`]), the hull of those of the sections met, each over its part: the frame goes
    /// on from one to the next, but for the turn about T where a round of a closed spine ends ([`Round::turn`]), so the
    /// axes along which the rates are given are those of the section that holds the middle of the range, continued.
    fn direction_rates(&self, v0: f64, v1: f64) -> Option<[Range; 3]> {
        if !(v0.is_finite() && v1.is_finite()) {
            return None;
        }
        let range = Range::new(v0, v1);
        let sections = self.reference.sections_over(range);
        if let [only] = sections[..] {
            return self.rates_by(only.direction, v0, v1);
        }
        let middle = self.reference.section_at(range.middle()).round;
        let turn = self.reference.round().map_or(0.0, |round| round.turn);
        sections
            .iter()
            .filter_map(|section| Some((section, section.range.meet_exact(range)?)))
            .map(|(section, part)| {
                let [n, b, t] = self.rates_by(section.direction, part.lo(), part.hi())?;
                let (n, b) = SweepSurface::turned(n, b, Range::point((middle - section.round) * turn));
                Some([n, b, t])
            })
            .reduce(|all, part| {
                let (all, part) = (all?, part?);
                Some(std::array::from_fn(|k| all[k].union(part[k])))
            })
            .flatten()
    }

    /// [`SweepMotion::direction_rates`] for the one direction `direction` over [v0, v1], both finite.
    fn rates_by(&self, direction: Vec3, v0: f64, v1: f64) -> Option<[Range; 3]> {
        let d = self.spine.derivative_box(v0, v1);
        let first = std::array::from_fn(|k| Range::new(d.min.component(k), d.max.component(k)));
        let [_, second_bound, third_bound, _] = self.spine.derivative_bounds_to_fourth(v0, v1)?;
        if !second_bound.is_finite() {
            return None;
        }
        let range = Range::new(v0, v1);
        let middle = range.middle();
        let second = Range::centred_coordinates(
            Some(self.spine.derivatives(middle, 2).at(2)),
            second_bound,
            third_bound,
            range.reach_from(middle),
        );
        let rates = turn_rates_over(first, second, direction);
        UpperBound::length_over(rates).is_finite().then_some(rates)
    }

    /// The axes (N, B, T) of the frame over [v0, v1], without the twist ([`AxesOver`]): across the direction from the
    /// angles of the tangent in the plane ([`SweepMotion::tangent_angles`]), B the direction and N and T on [`Wave`]s
    /// over those angles, about the frame at the angle 0; otherwise about the frame at the middle of the range, from
    /// which the frame turns by at most the integral of its angular velocity, σ_max · |r|_max · h with r its rates
    /// ([`SweepMotion::turn_rates`]), σ_max the bound of the speed of the spine and h the reach of the range from its
    /// middle, each axis within that angle of its place there (a chord is no longer than its arc), and the coordinates
    /// within [−1, 1]; the whole turn π where that angle is not below π or not bounded, or the range has no end.
    ///
    /// # Preconditions
    /// v0 ≤ v1.
    ///
    /// # Cost
    /// Across the direction the tangent cone of the spine and six ranges of a [`Wave`]; otherwise the frame at the
    /// middle, the rates of the turn and the bound of the speed.
    fn axes_over(&self, v0: f64, v1: f64) -> AxesOver {
        match self.binormal {
            Binormal::Fixed => {
                let (e1, e2, h) = self.tangent_angles(v0, v1);
                let b = self.direction();
                AxesOver {
                    columns: [
                        std::array::from_fn(|k| Wave::new(0.0, e2.component(k), -e1.component(k)).range(-h, h)),
                        std::array::from_fn(|k| Range::point(b.component(k))),
                        std::array::from_fn(|k| Wave::new(0.0, e1.component(k), e2.component(k)).range(-h, h)),
                    ],
                    reference: [e2, b, e1],
                    spread: h,
                }
            }
            Binormal::Still => {
                let axes = [Vec3::X, Vec3::Y, Vec3::Z];
                AxesOver {
                    columns: axes.map(|axis| std::array::from_fn(|k| Range::point(axis.component(k)))),
                    reference: axes,
                    spread: 0.0,
                }
            }
            Binormal::Turning | Binormal::Minimizing => {
                let bounded = v0.is_finite() && v1.is_finite();
                let place = if bounded { Range::new(v0, v1).middle() } else { self.at };
                let tangent = self
                    .spine
                    .derivative(place)
                    .normalized()
                    .expect("the spine of a sweep has a tangent everywhere");
                let (normal, binormal) = self.axes(place, tangent);
                let turn = match (
                    bounded,
                    self.direction_rates(v0, v1),
                    self.spine.derivative_bound(v0, v1),
                ) {
                    (true, Some(rates), Some(speed)) => {
                        let reach = Range::new(v0, v1).reach_from(place);
                        (UpperBound::new(speed) * UpperBound::length_over(rates) * reach).value()
                    }
                    _ => f64::INFINITY,
                };
                let spread = smaller_exact(
                    turn,
                    PI,
                    "a bound of the angle by which the frame turns against the whole turn, beyond which it says \
                     nothing; a tie changes nothing",
                );
                let reference = [normal, binormal, tangent];
                let unit = Range::new(-1.0, 1.0);
                AxesOver {
                    columns: reference.map(|axis| {
                        std::array::from_fn(|k| {
                            let around = Range::around(axis.component(k), spread);
                            around.meet_exact(unit).unwrap_or(around)
                        })
                    }),
                    reference,
                    spread,
                }
            }
        }
    }

    /// The directions e1 and e2 = B × e1 in the plane of a spine across the direction and the half width h of the
    /// range [−h, h] of the angle of the tangent from e1 over [v0, v1]: from the tangent cone of the spine, its axis
    /// put into the plane; a cone of more than a right angle gives the whole turn, h = π. Then T = cos α·e1 + sin α·e2
    /// and N = cos α·e2 − sin α·e1 for some α in [−h, h].
    ///
    /// # Preconditions
    /// The spine lies across the direction ([`SweepMotion::lies_across`]).
    fn tangent_angles(&self, v0: f64, v1: f64) -> (Vec3, Vec3, f64) {
        let b = self.direction();
        let cone = self.spine.tangent_cone(v0, v1);
        let whole = || {
            let e1 = b.any_perpendicular();
            (e1, b.cross(e1), PI)
        };
        let narrow = compare_exact(
            cone.half_angle(),
            FRAC_PI_2,
            "a half angle grown by the angular resolution against a right angle, up to which the axis put into the \
             plane bounds the angle of the tangent; a tie bounds it too",
        ) != Ordering::Greater;
        if !narrow {
            return whole();
        }
        match cone.axis().perpendicular_to(b).normalized() {
            Some(e1) => (e1, b.cross(e1), cone.half_angle()),
            None => whole(),
        }
    }

    /// The bound of the angle by which the frame turns over the bounded range [lo, hi] of one span of the spine, by the
    /// twist (at most |rate| · σ_max · width) and by its own turn (at most |r|_max · σ_max · width with r the rates of
    /// its turn, [`SweepMotion::turn_rates`]), σ_max the bound of the speed of the spine over the range. Across the
    /// direction the frame turns with the tangent: on a NURBS spine by |κ|_max, while a span of a line, a circle or an
    /// ellipse turns its tangent by a quarter period at most by its own division; a curve on a surface by the rates of
    /// its turn, as every spine off the plane across the direction. 0 where nothing turns; not finite where the spine
    /// gives no bound of its speed or of those rates over the range.
    ///
    /// # Preconditions
    /// lo < hi, both finite, within one span of the spine.
    ///
    /// # Cost
    /// The bound of the speed and that of the rates over the range: of the curvature, or the box of P′, the bounds of
    /// the derivatives of the spine and some fifty operations on ranges.
    fn turn_bound(&self, lo: f64, hi: f64) -> f64 {
        let turning = match (&self.spine, self.binormal) {
            (Curve::Nurbs(_), Binormal::Fixed) => self
                .spine
                .signed_curvature_range(lo, hi, self.direction())
                .map_or(f64::INFINITY, Range::largest_magnitude),
            (Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_), Binormal::Fixed) | (_, Binormal::Still) => 0.0,
            (Curve::Surface(_), Binormal::Fixed) | (_, Binormal::Turning | Binormal::Minimizing) => self
                .turn_rates(lo, hi)
                .map_or(f64::INFINITY, |rates| UpperBound::length_over(rates).value()),
        };
        let fastest = larger_exact(
            self.rate().abs(),
            turning,
            "two rates of turning, the larger of which bounds the turn; a tie changes nothing",
        );
        if compare_exact(fastest, 0.0, "a rate of turning, exactly 0 where nothing turns") == Ordering::Equal {
            return 0.0;
        }
        let speed = self.spine.derivative_bound(lo, hi).unwrap_or(f64::INFINITY);
        fastest * speed * (hi - lo)
    }

    /// How the span [a, b] of the spine is divided into spans of the surface. A span without end turns the frame at a
    /// constant rate, the spine being straight there: divided at whole steps of [`SWEEP_SPAN_ANGLE`] from its finite
    /// end, or from `at` on a line, by the rate of the twist; one span where nothing turns there or the speed has no
    /// bound.
    /// A bounded span is halved until the bound of the turn over each piece ([`SweepMotion::turn_bound`]) is within
    /// [`SWEEP_SPAN_ANGLE`], as long as halving tightens the bound ([`SweepMotion::halve`]): a bound over a wide range
    /// may hold a divisor that never is 0 by a range that holds it (the box of P′ near the origin), which narrower
    /// ranges no longer do. The boundaries of a bounded span are found on the first ask and kept per span.
    ///
    /// # Cost
    /// On the first ask for a bounded span the bounds of the turn over the pieces visited, three per halving; after it
    /// a lookup. For a span without end some operations.
    fn division(&self, a: f64, b: f64) -> Division {
        if !(a.is_finite() && b.is_finite()) {
            let rate = self.rate().abs();
            let speed = self.spine.derivative_bound(a, b).unwrap_or(f64::INFINITY);
            if compare_exact(rate, 0.0, "a rate of turning, exactly 0 where nothing turns") == Ordering::Equal
                || !speed.is_finite()
            {
                return Division::Inside(Arc::from([]));
            }
            let anchor = match (a.is_finite(), b.is_finite()) {
                (true, _) => a,
                (false, true) => b,
                (false, false) => self.at,
            };
            return Division::Steps {
                anchor,
                step: SWEEP_SPAN_ANGLE / (rate * speed),
            };
        }
        Division::Inside(self.divisions.get_or_build(total_order_key(a), || {
            let mut inside = Vec::new();
            self.halve(a, b, self.turn_bound(a, b), &mut inside);
            Arc::from(inside)
        }))
    }

    /// Appends to `out`, ascending, the boundaries inside [lo, hi] at which it is halved, `bound` the bound of the turn
    /// over it: none where that is within [`SWEEP_SPAN_ANGLE`], where a half would be a sliver, or where the bound over
    /// a half is not below `bound` (halving does not tighten it, as for a spine without bounds); otherwise the middle,
    /// with the boundaries of each half by the same rule.
    ///
    /// # Cost
    /// Two bounds of the turn per halving; the halvings end where the bounds, which converge with the width, are within
    /// the angle, or at the slivers.
    fn halve(&self, lo: f64, hi: f64, bound: f64, out: &mut Vec<f64>) {
        if compare_exact(
            bound,
            SWEEP_SPAN_ANGLE,
            "a bound of the turn against the largest a span may turn by; a tie is within",
        ) != Ordering::Greater
        {
            return;
        }
        let middle = lo + (hi - lo) / 2.0;
        if is_sliver(lo, middle) || is_sliver(middle, hi) {
            return;
        }
        let (lower, upper) = (self.turn_bound(lo, middle), self.turn_bound(middle, hi));
        let tighter = |half: f64| {
            compare_exact(
                half,
                bound,
                "two bounds of one turn, over a range and over its half; only a lower one is progress",
            ) == Ordering::Less
        };
        if !(tighter(lower) && tighter(upper)) {
            return;
        }
        self.halve(lo, middle, lower, out);
        out.push(middle);
        self.halve(middle, hi, upper, out);
    }

    /// The boundaries of the spans in v strictly inside (w0, w1), a piece of the span [a, b] of the spine, ascending:
    /// those of its [`Division`] that lie a sliver or more inside.
    fn inner_bounds(&self, a: f64, b: f64, w0: f64, w1: f64, out: &mut Vec<f64>) {
        let mut push = |x: f64| {
            let inside = compare_exact(x, w0, "a boundary against the start of the piece") == Ordering::Greater
                && compare_exact(x, w1, "a boundary against the end of the piece") == Ordering::Less;
            if inside && !is_sliver(w0, x) && !is_sliver(x, w1) {
                out.push(x);
            }
        };
        match self.division(a, b) {
            Division::Inside(boundaries) => {
                for &x in boundaries.iter() {
                    push(x);
                }
            }
            // A piece without end has steps without end: it is not divided, as the precondition of the spans of a
            // direction whose spans are angles excludes it.
            Division::Steps { .. } if !(w0.is_finite() && w1.is_finite()) => {}
            Division::Steps { anchor, step } => {
                let first = ((w0 - anchor) / step).floor() + 1.0;
                let last = ((w1 - anchor) / step).ceil() - 1.0;
                let mut k = first;
                while compare_exact(k, last, "whole numbers of steps") != Ordering::Greater {
                    push(anchor + k * step);
                    k += 1.0;
                }
            }
        }
    }

    /// The spans in v over [v0, v1] (see [`SweepMotion::division`]), with v0 and v1.
    fn v_spans(&self, v0: f64, v1: f64) -> Vec<f64> {
        let natural = self.spine.spans(v0, v1);
        if natural.len() < 2 {
            return natural;
        }
        let mut out = vec![natural[0]];
        for w in natural.windows(2) {
            let (a, b) = self.spine.span_at((w[0] + w[1]) / 2.0);
            self.inner_bounds(a, b, w[0], w[1], &mut out);
            out.push(w[1]);
        }
        out
    }

    /// The span in v that holds v (see [`SweepMotion::division`]); on a boundary the one that begins there.
    fn v_span_at(&self, v: f64) -> (f64, f64) {
        let (a, b) = self.spine.span_at(v);
        match self.division(a, b) {
            Division::Inside(boundaries) => {
                // The boundaries at or before v; on a boundary the span that begins there.
                let k = boundaries.partition_point(|&x| {
                    compare_exact(x, v, "a boundary of a span against a parameter in it") != Ordering::Greater
                });
                let lo = if k == 0 { a } else { boundaries[k - 1] };
                (lo, boundaries.get(k).copied().unwrap_or(b))
            }
            Division::Steps { anchor, step } => {
                let k = ((v - anchor) / step).floor();
                let lo = larger_exact(anchor + k * step, a, "a step cut to the span; a tie changes nothing");
                let hi = smaller_exact(
                    anchor + (k + 1.0) * step,
                    b,
                    "a step cut to the span; a tie changes nothing",
                );
                (lo, hi)
            }
        }
    }
}

impl SurfaceEval for SweepSurface {
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        let m = self.motion.moving(v, 0);
        let q = self.local.eval(u);
        m.point[0] + m.c1 * q.x + m.c2 * q.y + m.c3 * q.z
    }

    /// ∂u^i ∂v^j S = (R q^(i))^(j) + [i = 0]·P^(j): every derivative of the profile is a vector fixed in the turning
    /// frame, carried by its angular velocity ([`Moving`]). One evaluation of the profile and of the frame.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        let m = self.motion.moving(v, order);
        let q = self.local.derivatives(u, order);
        let mut d = SurfaceDerivatives::new(order);
        for i in 0..=order {
            let carried = m.carried(q.at(i), order - i);
            for (j, r) in carried.iter().enumerate().take(order - i + 1) {
                let value = if i == 0 { *r + m.point[j] } else { *r };
                d.set(i, j, value);
            }
        }
        d
    }

    /// Where the profile has its fourth derivative in closed form ([`Curve::has_higher_derivatives`]); the spine has
    /// its fourth and fifth by the invariant.
    fn has_fourth_derivatives(&self) -> bool {
        self.local.has_higher_derivatives() && self.motion.spine.has_higher_derivatives()
    }

    /// ∂uⁱ ∂v⁴⁻ⁱ S = (R q⁽ⁱ⁾)⁽⁴⁻ⁱ⁾ + [i = 0]·P⁗, as [`SweepSurface::derivatives`] one order higher: the frame carries
    /// every derivative of the profile by its angular velocity up to ω‴ ([`SweepMotion::turning_to_third`]). Empty
    /// where the profile has no fourth derivative in closed form (a curve on a surface that is no helix).
    fn fourth_derivatives(&self, u: f64, v: f64) -> Option<[Vec3; FOURTH_DERIVATIVES]> {
        let fourth_of_profile = self.local.fourth_derivative(u)?;
        let (omega, fourth_of_spine) = self.motion.turning_to_third(v)?;
        let frame = self.motion.moving(v, 0);
        let q = self.local.derivatives(u, MAX_DERIVATIVE_ORDER);
        Some(std::array::from_fn(|i| {
            let j = NEXT_DERIVATIVE_ORDER - i;
            let along = if i == NEXT_DERIVATIVE_ORDER {
                fourth_of_profile
            } else {
                q.at(i)
            };
            let carried: [Vec3; FOURTH_DERIVATIVES] = turned_with(&omega, frame.fixed(along), j);
            if i == 0 {
                carried[j] + fourth_of_spine
            } else {
                carried[j]
            }
        }))
    }

    fn normal(&self, u: f64, v: f64) -> Vec3 {
        self.normal_off_folds(u, v)
            .expect("a sweep surface is regular where it is used")
    }

    fn normal_off_folds(&self, u: f64, v: f64) -> Option<Vec3> {
        self.derivatives(u, v, 1).normal()
    }

    /// (the period of the profile, the period of the spine where the twist closes over it: whole turns or none, and the
    /// frame by a direction, which returns with the tangent; a rotation-minimizing frame is kept over a part of it).
    fn periods(&self) -> (Option<f64>, Option<f64>) {
        let v = match self.motion.twist {
            Twist::Turns { runs, .. } => self.motion.spine.period().map(|p| p * f64::from(runs)),
            Twist::Rate(_) if self.motion.untwisted() && self.motion.reach.is_all() => self.motion.spine.period(),
            Twist::Rate(_) => None,
        };
        (self.profile.period(), v)
    }

    /// The range of the profile in u times that of the spine in v ([`Curve::defined_range`]): of a closed profile a
    /// period from its start, of a closed spine one run from the place of the profile ([`SweepSurface::at`]), which a
    /// twist need not close.
    fn defined_region(&self) -> Option<Box2> {
        let profile = self.profile().defined_range(self.profile().period_start());
        let (u0, u1) = profile;
        let (v0, v1) = self.spine().defined_range(self.at());
        let (v0, v1) = Range::new(v0, v1).meet_exact(self.motion.reach)?.ends();
        Some(Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)))
    }

    /// In u the domain of the profile, in v that of the motion ([`SweepMotion::domain`]), each with its reasons. An
    /// empty request asks nothing.
    fn domain(&self, within: Box2) -> Domain {
        if within.is_empty() {
            return Domain::unlimited(Box2::empty());
        }
        let u = self.profile.domain(within.min.x, within.max.x);
        let v = self.motion.domain(within.min.y, within.max.y);
        let mut limits = [None; 4];
        limits[SurfaceSide::UMin.index()] = u.start;
        limits[SurfaceSide::UMax.index()] = u.end;
        limits[SurfaceSide::VMin.index()] = v.start;
        limits[SurfaceSide::VMax.index()] = v.end;
        let range = match (u.range, v.range) {
            (Some(u), Some(v)) => Box2::new(Vec2::new(u.lo(), v.lo()), Vec2::new(u.hi(), v.hi())),
            _ => Box2::empty(),
        };
        Domain { range, limits }
    }

    /// Per coordinate k: P_k + X·N_k + Y·B_k + z·T_k with interval products, P from the box of the spine, (x, y, z)
    /// from the box of the profile in the frame at `at`, X and Y turned by the range of the twist
    /// ([`SweepSurface::turned`]), and N_k, B_k, T_k the ranges of the axes of the frame ([`SweepMotion::axes_over`]):
    /// along a spine across the direction B fixed and N_k, T_k as [`Wave`]s over the range of the angle of the tangent.
    /// Conservative, and every factor shrinks with the region.
    fn bounding_box(&self, region: Box2) -> Box3 {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let q = self.local.bounding_box(u0, u1);
        let (x, y, z) = (
            Range::new(q.min.x, q.max.x),
            Range::new(q.min.y, q.max.y),
            Range::new(q.min.z, q.max.z),
        );
        let (big_x, big_y) = SweepSurface::turned(x, y, self.motion.twist_range(v0, v1));
        let spine = self.motion.spine.bounding_box(v0, v1);
        let [n, b, t] = self.motion.axes_over(v0, v1).columns;
        let coordinate = |k: usize| {
            Range::new(spine.min.component(k), spine.max.component(k))
                .plus(big_x.times(n[k]))
                .plus(big_y.times(b[k]))
                .plus(z.times(t[k]))
        };
        let ranges = [coordinate(0), coordinate(1), coordinate(2)];
        Box3::new(
            Vec3::new(ranges[0].lo(), ranges[1].lo(), ranges[2].lo()),
            Vec3::new(ranges[0].hi(), ranges[1].hi(), ranges[2].hi()),
        )
    }

    /// The normal in the frame (N, B, T) is h × g with h the unit tangent of the profile turned by the twist and g =
    /// S_v / σ ([`SweepSurface::velocity_ranges`]), both as boxes by interval arithmetic; a box of normals that misses
    /// the origin lies in the cone about its centre through its farthest corner (the cone being convex up to a right
    /// angle). Into space by the frame from which the frame over the range turns by at most an angle, grown by that
    /// angle ([`SweepMotion::axes_over`]): along a spine across the direction the frame at the axis of the tangent cone
    /// of the spine, grown by its half angle, by which the frame turns about B. No statement where the profile has no
    /// tangent cone, the spine no range of the turn of its frame ([`SweepMotion::velocity`]) or the box holds the
    /// origin.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let q = self.local.bounding_box(u0, u1);
        let Some(c) = self.motion.carried(&q, v0, v1) else {
            return NormalCone::all();
        };
        let tangents = self.local.tangent_cone(u0, u1);
        if tangents.is_all() {
            return NormalCone::all();
        }
        let [tx, ty, tz] = tangents.coordinate_ranges();
        let (hx, hy) = SweepSurface::turned(tx, ty, c.turning.twist);
        let g = SweepSurface::velocity_ranges(&c);
        let n = cross_of_ranges([hx, hy, tz], g);
        let normals = Box3::new(
            Vec3::new(n[0].lo(), n[1].lo(), n[2].lo()),
            Vec3::new(n[0].hi(), n[1].hi(), n[2].hi()),
        );
        let Some(axis) = normals.center().normalized() else {
            return NormalCone::all();
        };
        if normals.contains(Vec3::ZERO) {
            return NormalCone::all();
        }
        let spread = largest_exact(
            normals.corners().into_iter().map(|c| axis.angle(c)),
            0.0,
            "angles to the corners of a box, the largest of which bounds the cone; a tie changes nothing",
        );
        if compare_exact(
            spread,
            FRAC_PI_2,
            "an angle against the right angle up to which a cone is convex",
        ) == Ordering::Greater
        {
            return NormalCone::all();
        }
        let axes = self.motion.axes_over(v0, v1);
        let [e_n, e_b, e_t] = axes.reference;
        let world = e_n * axis.x + e_b * axis.y + e_t * axis.z;
        let world = world.normalized().expect("a unit vector in an orthonormal frame");
        NormalCone::rounded(world, spread + axes.spread)
    }
    /// (the spans of the profile, the spans of the spine divided by the turning of the frame, see
    /// [`SweepMotion::division`]).
    /// None: the surface is regular everywhere by its definition.
    fn poles(&self) -> Vec<Singularity> {
        Vec::new()
    }

    /// Across u those of the profile ([`Curve::joints`], [`Curve::period_start`]); across v the joins of the spine one
    /// order lower, since the frame turns with the derivative of its tangent, so that a jump of the k-th derivative of
    /// the spine makes one of the (k − 1)-th of the surface, or of the k-th where the frame does not turn; the seams of
    /// a periodic v from the start of the period of the spine.
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut out = Vec::new();
        let (pu, pv) = self.periods();
        let span_u = across(region, ParameterAxis::V);
        lines_in(
            &mut out,
            ParameterAxis::V,
            span_u,
            self.profile
                .joints(span_u.0, span_u.1)
                .into_iter()
                .map(|(at, order)| (at, SingularityKind::Joint(order))),
        );
        if let Some(period) = pu {
            seams_in(&mut out, ParameterAxis::V, span_u, self.profile.period_start(), period);
        }
        let span_v = across(region, ParameterAxis::U);
        let spine = &self.motion.spine;
        lines_in(
            &mut out,
            ParameterAxis::U,
            span_v,
            spine.joints(span_v.0, span_v.1).into_iter().map(|(at, order)| {
                let order = if self.motion.follows() {
                    order.saturating_sub(1).max(1)
                } else {
                    order
                };
                (at, SingularityKind::Joint(order))
            }),
        );
        if let Some(period) = pv {
            seams_in(&mut out, ParameterAxis::U, span_v, spine.period_start(), period);
        }
        canonical(out)
    }

    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        (
            self.profile.spans(region.min.x, region.max.x),
            self.motion.v_spans(region.min.y, region.max.y),
        )
    }

    /// The bound of the profile, and the speed of the points of its box ([`SweepSurface::path_speed_bound`]): S_u is
    /// the turned derivative of the profile, of the same length, and S_v the velocity of a point of the profile. Empty
    /// where the profile or the spine has no bound or the spine no range of the turn of its frame
    /// ([`SweepMotion::velocity`]).
    ///
    /// # Cost
    /// The bound and the box of the profile, and per piece of the range in v the bound of the speed of the spine and
    /// the rates of the turn of its frame: one piece where the frame turns by less than a half turn, at most 2⁷ − 1.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let along = self.profile.derivative_bound(u0, u1)?;
        let across = self.path_speed_bound(&self.local.bounding_box(u0, u1), (v0, v1), SWEEP_BOUND_HALVINGS)?;
        Some(Vec2::new(along, across))
    }

    /// From the bounds of the profile and of the angular velocity of the frame ([`SweepSurface::bounds_of_piece`]),
    /// over the halves of the region in v where interval arithmetic gives no bound, down to [`SWEEP_BOUND_HALVINGS`]
    /// halvings ([`bounds_over_halves`]). The fourth ones ∞ only where they involve a fourth derivative of the profile
    /// across one of its knots. Empty where the profile or the spine has no bounds and across a join of the pieces of
    /// a NURBS spine.
    ///
    /// # Cost
    /// Per piece the bounds of the profile and of the spine and the angular velocity on jets of four ranges per
    /// coordinate: measured 3 to 5 µs; at most 2⁷ − 1 pieces where the tangent of the spine turns far over the region.
    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        bounds_over_halves(region, SWEEP_BOUND_HALVINGS, &|piece| self.bounds_of_piece(piece))
    }

    /// ∂uⁱ ∂vʲ S = R⁽ʲ⁾ q⁽ⁱ⁾ + δᵢ₀ P⁽ʲ⁾ per coordinate over ranges ([`SweepSurface::enclosed_derivatives`]), the whole sum,
    /// so that R⁽ʲ⁾ q and P⁽ʲ⁾, which cancel along a curved spine, are not added by their lengths.
    ///
    /// # Cost
    /// On the twisted ring of the tests over the boxes of the pieces of a step of tracing 14.6 µs per region, measured
    /// in release as the difference of the proof of a piece ([`crate::PieceOnSurface::deviation_on`]) with and without
    /// them, the median of six runs; no allocation.
    fn derivative_enclosures(&self, region: Box2) -> Option<DerivativeEnclosures> {
        self.enclosed_derivatives(region)
    }

    /// The u line at v is the profile moved by M(v), exact. The v line at u is the path of one point: the spine for a
    /// point on it; a line along a straight spine without twist or for a point on it, a helix on the cylinder about a
    /// straight spine, a circle about the axis of a circular spine without twist, a line of the ring torus about a
    /// circular spine for a point in its normal plane nearer to it than its radius; the spine moved to the point where
    /// the motion does not turn ([`SweepMotion::translating`]); otherwise the curve of the line u = const on this
    /// surface. Each with the parameter v.
    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        match axis {
            ParameterAxis::U => Some(self.profile.transformed(&self.motion.transform(at))),
            ParameterAxis::V => self.path_of(at),
        }
    }

    /// The span of the profile in u, the span in v ([`SweepMotion::division`]).
    fn span_widths(&self, u: f64, v: f64) -> Vec2 {
        let (u0, u1) = self.profile.span_at(u);
        let (v0, v1) = self.motion.v_span_at(v);
        Vec2::new(u1 - u0, v1 - v0)
    }

    /// u that of the profile, v that of the spine.
    fn parameters_are_lengths(&self) -> [bool; 2] {
        [
            self.profile.parameter_is_length(),
            self.motion.spine.parameter_is_length(),
        ]
    }

    /// The image of the profile carried by the image of the motion ([`SweepMotion::similar`]); the profile in the
    /// frame at the start is that image seen from the rigid frame there.
    fn similar(&self, t: &Transform) -> Option<Surface> {
        let motion = self.motion.similar(t)?;
        let profile = self.profile.similar(t)?;
        let local = profile.transformed(&motion.start().to_world().inverse());
        Some(Surface::Sweep(Arc::new(SweepSurface {
            profile,
            motion,
            local,
            memo: PieceMemo::default(),
        })))
    }
}

/// A short description for developers, e.g. `sweep of circle r=1 along ellipse a=5 b=3, twist 0.5/mm`.
impl fmt::Display for SweepSurface {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "sweep of {} along {}", self.profile, self.motion.spine)?;
        if !self.motion.follows() {
            return write!(f, ", not turned");
        }
        match self.motion.twist {
            Twist::Rate(r) => write!(f, ", twist {r}/mm"),
            Twist::Turns { turns, runs: 1 } => write!(f, ", {turns} turns"),
            Twist::Turns { turns, runs } => write!(f, ", {turns} turns over {runs} runs"),
        }
    }
}

mod rail;
use rail::Fitted;

mod sections;
pub use sections::{CarriedProfile, CarriedSections, PlaneSide, SectionPlane};

#[cfg(test)]
mod tests;
