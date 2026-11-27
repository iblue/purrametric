//! The sweep surface: S(u, v) = M(v) · C(u), a profile curve C moved rigidly along a plane spine curve P and twisted
//! about it as it goes.
//!
//! The motion follows the frame of the spine that does not turn about its tangent, which a plane curve has in closed
//! form: with T(v) = P′ / |P′| the unit tangent, B the fixed unit normal of the plane of the spine and N(v) = B × T(v),
//! the frame F(v) maps local (x, y, z) to P(v) + x·N(v) + y·B + z·T(v), also through an inflection. The twist turns the
//! profile about the tangent by θ(v) = rate · s(at → v), s the signed arc length of the spine from the parameter
//! `at` at which the profile lies as given: M(v) = F(v) · Rot_z(θ(v)) · F(at)⁻¹, so S(u, at) = C(u). A positive rate
//! turns counterclockwise looking against the direction of travel, a right-handed screw.
//!
//! The sweep of a profile along a curve with a twist is no analytic surface; this type is exact and computes from its
//! parts as the extrusion does: derivatives in closed form by the
//! angular velocity of the frame, boxes and cones by interval arithmetic from those of the profile and the spine, which
//! shrink with the region; nothing is sampled. The arc length of a spine without a closed form of it (an ellipse, a
//! NURBS curve) is kept at the boundaries of its spans in a deterministic cache, so that an evaluation integrates
//! within one span only.

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::fmt;
use std::sync::Arc;

use pm_cache::{Cache, KeyedCache};
use pm_numerics::{
    Antiderivative, Box2, Box3, Comparison, Jet, Jet3, JetScalar, LINEAR_RESOLUTION, MODEL_SPACING, Mat3,
    PARAMETER_RESOLUTION, Range, Transform, UpperBound, Vec2, Vec3, atan2, binomial, clamp_exact, compare_exact,
    compare_with_tolerance, cross_of_ranges, equal_exact, is_sliver, larger_exact, largest_exact, sin_cos,
    smaller_exact, sqrt, total_order_key,
};

use crate::approximation::{HigherDerivativeBounds, bounds_over_halves};

use crate::circle::Circle;
use crate::curve::Curve;
use crate::cylinder::Cylinder;
use crate::derivatives::{FOURTH_DERIVATIVES, MAX_DERIVATIVE_ORDER, NEXT_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::domain::{Domain, ParameterAxis, SurfaceSide};
use crate::eval::{CurveEval, DerivativeEnclosures, SurfaceEval};
use crate::frame::Frame;
use crate::line::Line;
use crate::line2::Line2;
use crate::normal_cone::NormalCone;
use crate::pcurve::PCurve;
use crate::periodic::periods_from;
use crate::singularity::{Singularity, SingularityKind, across, canonical, lines_in, seams_in};
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;
use crate::torus::Torus;
use crate::wave::Wave;

/// The largest angle by which the frame of a sweep surface turns over one span in v, by the twist or with the tangent of
/// the spine: a quarter period, as the angle spans of a cylinder, so that a span sees at most one extreme of each
/// coordinate of the turning frame and its box and cone stay tight. Depends on nothing else.
pub const SWEEP_SPAN_ANGLE: f64 = FRAC_PI_2;

/// The most halvings in v of a region whose bounds of the higher derivatives of a sweep surface, from interval
/// arithmetic on the angular velocity of its frame, are unbounded ([`SurfaceEval::higher_derivative_bounds`]): over a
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
/// Invariant: `binormal` is a unit vector, and the spine lies in a plane perpendicular to it; the spine has a tangent
/// everywhere in its domain and is a line, a circle, an ellipse or a NURBS curve that is not rational (whose fourth
/// derivative the third derivative of the surface needs, [`Curve::fourth_derivative`]); the profile is no curve on a
/// surface; `Twist::Turns` only with a closed spine. Established by [`SweepSurface::new`]. The surface is regular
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
}

/// The motion of a sweep: a frame moved along a plane spine curve that does not turn about its tangent, turned by the
/// twist, from the parameter `at` of the spine on (see the module). M(v) = F(v) · Rot_z(θ(v)) · F(at)⁻¹ carries what
/// lies at v = `at` to v. For a sweep surface and for whoever places a profile along a path.
///
/// Invariant: `binormal` is a unit vector, and the spine lies in a plane perpendicular to it; the spine has a tangent
/// everywhere in its domain and is a line, a circle, an ellipse or a NURBS curve that is not rational (whose fourth
/// derivative the third derivative of a surface needs, [`Curve::fourth_derivative`]); `Twist::Turns` only with a
/// closed spine. Established by [`SweepMotion::new`].
///
/// # Cost
/// The spine and 40 bytes; per span of a spine without a closed arc length an entry of 16 bytes and its arc length as
/// polynomials, 160 bytes each, once evaluated there. A place on it costs the derivatives of the spine one order higher
/// than asked and its arc length: O(1) on a line and a circle, a lookup and a polynomial on an ellipse or a NURBS curve.
#[derive(Clone, Debug)]
pub struct SweepMotion {
    spine: Curve,
    binormal: Vec3,
    at: f64,
    twist: Twist,
    /// Per span boundary b of the spine above `at`, keyed by its bits, the arc length from `at` to b.
    ahead: KeyedCache<i64, f64>,
    /// Per span boundary b of the spine below `at`, keyed by its bits, the arc length from b to `at`.
    behind: KeyedCache<i64, f64>,
    /// Per span of the spine, keyed by the bits of its start, the arc length from there along it.
    within: KeyedCache<i64, Arc<Antiderivative>>,
    /// The length of a period of a closed spine.
    period_length: Cache<f64>,
}

/// Two sweep surfaces are the same if their definitions are; what is kept follows from them.
impl PartialEq for SweepSurface {
    fn eq(&self, o: &SweepSurface) -> bool {
        self.profile == o.profile && self.motion == o.motion
    }
}

/// Two motions are the same if their definitions are; what is kept follows from them.
impl PartialEq for SweepMotion {
    fn eq(&self, o: &SweepMotion) -> bool {
        self.spine == o.spine
            && equal_exact(
                &self.binormal,
                &o.binormal,
                "the stored normals of two definitions, the same values or not",
            )
            && self.at.to_bits() == o.at.to_bits()
            && equal_exact(
                &self.twist,
                &o.twist,
                "the stored twists of two definitions, the same values or not",
            )
    }
}

/// The frame of the motion at one v, with the derivatives the surface needs: the spine and its derivatives, the turned
/// axes c1 = cos θ·N + sin θ·B, c2 = −sin θ·N + cos θ·B and T, and the angular velocity ω = θ′·T + α′·B of the frame
/// (α the angle of the tangent in the plane) with its derivatives, by which every vector fixed in the frame changes:
/// r′ = ω × r.
struct Moving {
    point: [Vec3; MAX_DERIVATIVE_ORDER + 1],
    c1: Vec3,
    c2: Vec3,
    tangent: Vec3,
    omega: [Vec3; MAX_DERIVATIVE_ORDER],
}

impl Moving {
    /// The vector with the local coordinates `x` (along c1, c2, T) and its derivatives by v up to `order`, as a vector
    /// fixed in the frame: r′ = ω × r, r″ = ω′ × r + ω × r′, r‴ = ω″ × r + 2·ω′ × r′ + ω × r″.
    fn carried(&self, x: Vec3, order: usize) -> [Vec3; MAX_DERIVATIVE_ORDER + 1] {
        turned_with(&self.omega, self.fixed(x), order)
    }

    /// The vector with the local coordinates `x` (along c1, c2, T) in space.
    fn fixed(&self, x: Vec3) -> Vec3 {
        self.c1 * x.x + self.c2 * x.y + self.tangent * x.z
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

/// The angular velocity ω = θ′·T + α′·B of the frame of a sweep with its derivatives up to the third (see [`Moving`]),
/// on jets of any arithmetic: θ′·T = rate·P′, and α′ = w / q with w = (P′ × P″) · B and q = P′ · P′. Over numbers the
/// derivatives at a point, over ranges their enclosures.
///
/// # Parameters
/// - `p1`: P′ with its derivatives up to the third, so P′ … P⁗.
/// - `p2`: P″ with its derivatives up to the third, so P″ … P⁽⁵⁾.
/// - `binormal`: B, the unit normal of the plane of the spine.
/// - `rate`: the rate of the twist per length of the spine.
///
/// # Preconditions
/// P′ does not vanish (over ranges: its enclosure misses the origin, otherwise the result is unbounded).
fn angular_velocity<T: JetScalar>(p1: Jet3<T, 4>, p2: Jet3<T, 4>, binormal: Vec3, rate: f64) -> Jet3<T, 4> {
    let b = Jet3::constant(<[f64; 3]>::from(binormal).map(T::constant));
    let turn = p1.cross(p2).dot(b).over(p1.dot(p1));
    p1.times(Jet::constant(T::constant(rate))).plus(b.times(turn))
}

/// How the span of the spine is divided into the spans of the surface in v.
enum Division {
    /// Into this many equal parts of the parameter.
    Equal(usize),
    /// At every whole step from the anchor, on a span without end along which the frame turns at a constant rate.
    Steps { anchor: f64, step: f64 },
}

impl SweepSurface {
    /// The sweep of `profile` along `spine` from the parameter `at`, twisted by `twist`, in the plane with the normal
    /// `binormal`.
    ///
    /// # Parameters
    /// - `profile`: the curve swept, where it lies at v = `at`; in any position, also oblique to the spine.
    /// - `spine`: the curve along which the profile moves; its parameter is v.
    /// - `binormal`: the unit normal of the plane of the spine, B of the frame; its sign decides that of N = B × T and
    ///   so the sense in which the local x runs, not the surface.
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
    /// The profile transformed into the frame at `at`; for a closed spine with whole turns its length.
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
    pub fn new(profile: Curve, spine: Curve, binormal: Vec3, at: f64, twist: Twist) -> SweepSurface {
        assert!(
            !matches!(profile, Curve::Surface(_)),
            "the profile of a sweep is no curve on a surface"
        );
        let motion = SweepMotion::new(spine, binormal, at, twist);
        let local = profile.transformed(&motion.start().to_world().inverse());
        SweepSurface { profile, motion, local }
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

    /// The motion that carries the profile along the spine.
    pub fn motion(&self) -> &SweepMotion {
        &self.motion
    }

    /// The unit normal of the plane of the spine.
    pub fn binormal(&self) -> Vec3 {
        self.motion.binormal
    }

    /// The parameter of the spine at which the profile lies as given.
    pub fn at(&self) -> f64 {
        self.motion.at
    }

    /// The twist.
    pub fn twist(&self) -> Twist {
        self.motion.twist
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

    /// The local derivative by v over the speed of the spine, g = S_v / σ in the coordinates of (N, B, T): (κ·z −
    /// rate·Y, rate·X, 1 − κ·X), from S_v = σ·T + ω × r with ω = σ·(rate·T + κ·B).
    fn velocity_ranges(x: Range, y: Range, z: Range, kappa: Range, rate: f64) -> [Range; 3] {
        [
            kappa.times(z).plus(y.scaled(-rate)),
            x.scaled(rate),
            Range::point(1.0).plus(kappa.times(x).scaled(-1.0)),
        ]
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
    /// Empty where the profile or the spine has no bounds, and where the range of v holds a join of the pieces of a
    /// NURBS spine: its third derivative may jump there, and with it, through the turn of the frame, the second
    /// derivatives of the surface.
    fn bounds_of_piece(&self, region: Box2) -> Option<(HigherDerivativeBounds, bool)> {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let spine = &self.motion.spine;
        let [_, p2, p3, p4] = spine.derivative_bounds_to_fourth(v0, v1)?;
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
        let entry = |n: usize, i: usize| r[n - i] * q[i] + if i == 0 { spine_at[n] } else { zero };
        let bounds = HigherDerivativeBounds {
            third: std::array::from_fn(|i| entry(3, i)),
            fourth: std::array::from_fn(|i| entry(4, i)),
        };
        Some((bounds, q4.is_finite()))
    }

    /// Enclosures over `region` of the coordinates of every ∂uⁱ ∂vʲ S = R⁽ʲ⁾ q⁽ⁱ⁾ + δᵢ₀ P⁽ʲ⁾ with 1 ≤ i + j ≤ 4, the
    /// whole sums over ranges. The columns E of R satisfy E′ = ω × E, so E⁽ʲ⁺¹⁾ = Σₖ C(j, k) ω⁽ᵏ⁾ × E⁽ʲ⁻ᵏ⁾ from the jets
    /// of ω over ranges (as in [`SweepMotion::angular_velocity_bounds`]) and E over the range of v, E at the middle
    /// within |ω| times the reach. The derivatives of the spine P⁽ᵏ⁾ (k = 1 … 5) and of the profile q⁽ⁱ⁾ (i = 1 … 4)
    /// as the curves enclose them ([`Curve::derivative_enclosures`]: in the centred form, the highest order symmetric
    /// about 0 from its bound); the profile at order 0 by its box. As in the Taylor patches, the error of the
    /// evaluations at the middle, some units in the last place, is not added. Empty where a bound of the spine or of
    /// the profile up to the fourth order (the fifth for the spine) is not finite over the region: a joint of either
    /// lies in it.
    ///
    /// # Cost
    /// The enclosures of the spine and of the profile ([`Curve::derivative_enclosures`]), the frame at the middle, the
    /// jets of ω over ranges and some four hundred operations on ranges; no allocation.
    fn enclosed_derivatives(&self, region: Box2) -> Option<DerivativeEnclosures> {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let motion = &self.motion;
        // The spine: P⁽ᵏ⁾ for k = 1 … 5, the fifth finite for the jets of ω up to the third order.
        let p = motion.spine.derivative_enclosures(v0, v1)?;
        if !UpperBound::length_over(p[4]).is_finite() {
            return None;
        }
        let profile_derivatives = self.local.derivative_enclosures(u0, u1)?;
        let vm = Range::new(v0, v1).middle();
        let hv = Range::new(v0, v1).reach_from(vm);
        // ω and its derivatives up to the third over ranges.
        let p1: Jet3<Range, 4> = Jet3::of_ranges([p[0], p[1], p[2], p[3]]);
        let p2: Jet3<Range, 4> = Jet3::of_ranges([p[1], p[2], p[3], p[4]]);
        let b = Jet3::constant(<[f64; 3]>::from(motion.binormal).map(Range::point));
        let turn = p1.cross(p2).dot(b).over(p1.dot(p1));
        let omega = p1.times(Jet::constant(Range::point(motion.rate()))).plus(b.times(turn));
        let w: [[Range; 3]; 4] = std::array::from_fn(|k| omega.ranges(k));
        // The columns of R and their derivatives up to the fourth.
        let at = motion.moving(vm, 0);
        let reach = UpperBound::length_over(w[0]) * hv;
        let columns = [at.c1, at.c2, at.tangent].map(|c| {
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
        let rate = self.motion.rate();
        match &self.motion.spine {
            Curve::Line(line) => {
                let d = line.direction();
                if self.motion.untwisted() || on_axis(radial) {
                    return Some(Curve::Line(Line::new(line.origin() + self.local_offset(q), d)));
                }
                // The point at v: P(at) + (v − at)·d + ρ·(cos ψ·N + sin ψ·B) + z·d with ψ = ψ0 + rate·(v − at), on the
                // cylinder about the spine with x = N and y = B at u = ψ, v = (v − at) + z.
                let start = self.motion.spine.eval(self.motion.at);
                let frame = Frame::from_axes(start, self.motion.binormal.cross(d), self.motion.binormal, d);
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
            Curve::Circle(circle) => {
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
                let frame = Frame::from_axes(c, x0, self.motion.binormal.cross(x0), self.motion.binormal);
                let psi = atan2(q.y, q.x);
                let slope = rate * major;
                let pcurve = if compare_exact(
                    axis.dot(self.motion.binormal),
                    0.0,
                    "±1, the sense of the circle about B",
                ) == Ordering::Greater
                {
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
            Curve::Ellipse(_) | Curve::Nurbs(_) => general(),
            Curve::Surface(_) => unreachable!("the spine is no such curve"),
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
    /// intersection); a closed spine repeats itself and holds nothing.
    ///
    /// # Cost
    /// O(1).
    pub fn held_at_ends(&self, b: Box2) -> Box2 {
        b.intersection(&ParameterAxis::U.held_band(self.profile.held_range()))
            .intersection(&ParameterAxis::V.held_band(self.motion.spine.held_range()))
    }
}

impl SweepMotion {
    /// The motion along `spine` from the parameter `at`, twisted by `twist`, in the plane with the normal `binormal`.
    ///
    /// # Parameters
    /// - `spine`: the curve along which the frame moves; its parameter is v.
    /// - `binormal`: the unit normal of the plane of the spine, B of the frame.
    /// - `at`: the parameter of the spine where the motion starts: M(`at`) is the identity and the twist 0 there.
    /// - `twist`: how the frame turns about the tangent.
    ///
    /// # Returns
    /// The motion.
    ///
    /// # Preconditions
    /// Those of the invariant of the type; `at` is finite and lies in the domain of the spine.
    ///
    /// # Cost
    /// O(1).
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
    pub fn new(spine: Curve, binormal: Vec3, at: f64, twist: Twist) -> SweepMotion {
        assert!(
            binormal.is_unit(),
            "the binormal of a sweep is a unit vector, got {binormal:?}"
        );
        assert!(at.is_finite(), "a sweep starts at a finite parameter, got {at}");
        match &spine {
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) => {}
            Curve::Nurbs(n) => assert!(!n.is_rational(), "the spine of a sweep is no rational NURBS curve"),
            Curve::Surface(_) => {
                panic!("the spine of a sweep is a line, a circle, an ellipse or a NURBS curve, got {spine}")
            }
        }
        if let Twist::Turns { runs, .. } = twist {
            assert!(spine.period().is_some(), "whole turns of a sweep need a closed spine");
            assert!(runs > 0, "a sweep runs at least once around a closed spine");
        }
        SweepMotion {
            spine,
            binormal,
            at,
            twist,
            ahead: KeyedCache::new(),
            behind: KeyedCache::new(),
            within: KeyedCache::new(),
            period_length: Cache::new(),
        }
    }

    /// The spine.
    pub fn spine(&self) -> &Curve {
        &self.spine
    }

    /// The unit normal of the plane of the spine.
    pub fn binormal(&self) -> Vec3 {
        self.binormal
    }

    /// The parameter of the spine where the motion starts.
    pub fn at(&self) -> f64 {
        self.at
    }

    /// The twist.
    pub fn twist(&self) -> Twist {
        self.twist
    }

    /// The frame F(`at`) of the spine where the motion starts: origin on the spine, x = N, y = B, z = T. A profile in
    /// its coordinates is the profile as the motion turns it.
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
        let tangent = self
            .spine
            .derivative(self.at)
            .normalized()
            .expect("the spine of a sweep has a tangent everywhere");
        Frame::from_axes(
            self.spine.eval(self.at),
            self.binormal.cross(tangent),
            self.binormal,
            tangent,
        )
    }

    /// The same motion under the similarity `t`. A reflection turns the sense of every rotation, so the twist changes
    /// its sign there: with B the image of B, N = B × T is the reflection of −N, and the turned coordinates turn the
    /// other way. A scaling by the factor s carries the spine into its image ([`CurveEval::similar`]), whose parameter
    /// is that of the spine times its factor k, so `at` is multiplied by k; the arc length grows by s, so a rate in
    /// radians per length is divided by s, while whole turns over periods stay. The frames stay rigid: the image of a
    /// place is s times as far from the spine, which the profile's image carries.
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
        let at = self.at * self.spine.parameter_factor(t);
        Some(SweepMotion::new(
            self.spine.similar(t)?,
            t.apply_direction(self.binormal),
            at,
            twist,
        ))
    }

    /// The twist as a rate in radians per length of the spine: the rate itself, or 2π · k / (n · L) for k whole turns
    /// over n periods of length L.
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
            Twist::Turns { turns, runs } => TAU * f64::from(turns) / (f64::from(runs) * self.length_of_period()),
        }
    }

    /// True if the twist is none at all: a rate of exactly 0 or no whole turn.
    pub fn untwisted(&self) -> bool {
        match self.twist {
            Twist::Rate(r) => compare_exact(r, 0.0, "a rate as given: exactly 0 is no twist at all") == Ordering::Equal,
            Twist::Turns { turns, .. } => turns == 0,
        }
    }

    /// The arc length of the spine from `from` to `to`, signed, both in its span [lo, hi] ([`CurveEval::span_at`]): from
    /// the integral of its speed over the span, kept once built ([`Antiderivative`], to the target of
    /// [`CurveEval::quadrature_length`] over it). On a span without a bound (the ray of an extension) the quadrature
    /// between both.
    fn length_in_span(&self, (lo, hi): (f64, f64), from: f64, to: f64) -> f64 {
        const CONVERGES: &str = "the spine is regular, so the quadrature of its speed converges over a span";
        if !lo.is_finite() || !hi.is_finite() {
            return self.spine.arc_length_from(from, to, 0).expect(CONVERGES)[0];
        }
        let integral = self.within.get_or_build(total_order_key(lo), || {
            let speed = |t: f64| self.spine.derivative(t).length();
            let target = larger_exact(
                PARAMETER_RESOLUTION * self.spine.eval(lo).dist(self.spine.eval(hi)),
                MODEL_SPACING,
                "a target and its floor, the larger of which the integral meets; a tie changes nothing",
            );
            Arc::new(Antiderivative::of(speed, lo, hi, target).expect(CONVERGES))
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

    /// The length of a period of the closed spine.
    fn length_of_period(&self) -> f64 {
        let period = self.spine.period().expect("whole turns need a closed spine");
        *self.period_length.get_or_build(|| self.ahead_of(self.at + period))
    }

    /// The signed arc length of the spine from `at` to `v`: in closed form on a line and a circle; otherwise from the
    /// length kept at the boundary of the span of v nearest to `at` and that within the span
    /// ([`SweepMotion::length_in_span`]); on a closed spine a whole period is the length of a period.
    pub(crate) fn spine_length(&self, v: f64) -> f64 {
        match &self.spine {
            Curve::Line(_) | Curve::Circle(_) => {
                return self
                    .spine
                    .arc_length_from(self.at, v, 0)
                    .expect("the arc length of a line and a circle has a closed form")[0];
            }
            Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => {}
        }
        if let Some(period) = self.spine.period() {
            let n = periods_from(v, self.at, period);
            let length = self.ahead_of(v + n * period);
            return match compare_exact(n, 0.0, "a whole number of periods, exactly 0 within the first") {
                Ordering::Equal => length,
                Ordering::Less | Ordering::Greater => length - n * self.length_of_period(),
            };
        }
        match compare_exact(
            v,
            self.at,
            "a parameter against the start, where both arc lengths are zero",
        ) {
            Ordering::Greater | Ordering::Equal => self.ahead_of(v),
            Ordering::Less => self.behind_of(v),
        }
    }

    /// [`SweepMotion::spine_length`] at v ≥ `at`: the length kept at the start of the span of v plus that within it.
    fn ahead_of(&self, v: f64) -> f64 {
        const CONVERGES: &str = "the spine is regular, so the quadrature of its speed converges over a span";
        let (lo, hi) = self.spine.span_at(v);
        if compare_exact(
            lo,
            self.at,
            "a boundary of a span against the start, both exact parameters",
        ) != Ordering::Greater
        {
            return self.length_in_span((lo, hi), self.at, v);
        }
        let kept = match self.ahead.get(total_order_key(lo)) {
            Some(kept) => kept,
            None => {
                let bounds = self.spine.spans(self.at, lo);
                let mut sum = 0.0;
                for w in bounds.windows(2) {
                    sum = self.ahead.get_or_build(total_order_key(w[1]), || {
                        sum + self.spine.length(w[0], w[1]).expect(CONVERGES)
                    });
                }
                sum
            }
        };
        kept + self.length_in_span((lo, hi), lo, v)
    }

    /// [`SweepMotion::spine_length`] at v < `at` on an open spine: minus the length kept from the end of the span of v
    /// to `at`, plus the (negative) length from that end back to v.
    fn behind_of(&self, v: f64) -> f64 {
        const CONVERGES: &str = "the spine is regular, so the quadrature of its speed converges over a span";
        let (lo, hi) = self.spine.span_at(v);
        if compare_exact(
            hi,
            self.at,
            "a boundary of a span against the start, both exact parameters",
        ) != Ordering::Less
        {
            return self.length_in_span((lo, hi), self.at, v);
        }
        let kept = match self.behind.get(total_order_key(hi)) {
            Some(kept) => kept,
            None => {
                let bounds = self.spine.spans(hi, self.at);
                let mut sum = 0.0;
                for w in bounds.windows(2).rev() {
                    sum = self.behind.get_or_build(total_order_key(w[0]), || {
                        sum + self.spine.length(w[0], w[1]).expect(CONVERGES)
                    });
                }
                sum
            }
        };
        self.length_in_span((lo, hi), hi, v) - kept
    }

    /// The frame of the motion at v with the derivatives up to `order` (see [`Moving`]). With σ = |P′|, the signed
    /// turn of the tangent α′ = w / q with w = (P′ × P″) · B and q = σ², and the twist θ = rate · s:
    /// - α″ = w′/q − α′·q′/q and α‴ = w″/q − w′·q′/q² − α″·q′/q − α′·q″/q + α′·q′²/q², with w′ = (P′ × P‴) · B,
    ///   w″ = (P″ × P‴ + P′ × P⁗) · B, q′ = 2·P′ · P″, q″ = 2·(P″ · P″ + P′ · P‴);
    /// - ω = θ′·T + α′·B, ω′ = θ″·T + θ′·α′·N + α″·B, ω″ = (θ‴ − θ′·α′²)·T + (2·θ″·α′ + θ′·α″)·N + α‴·B, from
    ///   T′ = α′·N and N′ = −α′·T.
    fn moving(&self, v: f64, order: usize) -> Moving {
        let d = self.spine.derivatives(v, (order + 1).min(MAX_DERIVATIVE_ORDER));
        let mut point = [Vec3::ZERO; MAX_DERIVATIVE_ORDER + 1];
        for (k, slot) in point.iter_mut().enumerate().take(order + 1) {
            *slot = d.at(k);
        }
        let b = self.binormal;
        let p1 = d.at(1);
        let tangent = p1.normalized().expect("the spine of a sweep has a tangent everywhere");
        let normal = b.cross(tangent);
        let s = d.arc_length(self.spine_length(v), order);
        let rate = self.rate();
        let (sin, cos) = sin_cos(rate * s[0]);
        let c1 = normal * cos + b * sin;
        let c2 = normal * -sin + b * cos;
        let mut omega = [Vec3::ZERO; MAX_DERIVATIVE_ORDER];
        if order >= 1 {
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
                    let p4 = self
                        .spine
                        .fourth_derivative(v)
                        .expect("the spine of a sweep has a fourth derivative in closed form");
                    let ddq = 2.0 * (p2.dot(p2) + p1.dot(p3));
                    let ddw = (p2.cross(p3) + p1.cross(p4)).dot(b);
                    let a3 = ddw / q - dw * dq / (q * q) - a2 * dq / q - a1 * ddq / q + a1 * dq * dq / (q * q);
                    omega[2] = tangent * (theta[2] - theta[0] * a1 * a1)
                        + normal * (2.0 * theta[1] * a1 + theta[0] * a2)
                        + b * a3;
                }
            }
        }
        Moving {
            point,
            c1,
            c2,
            tangent,
            omega,
        }
    }

    /// Bounds of |ω⁽ᵏ⁾| for k = 0 … 3 over [v0, v1] of the angular velocity ω = θ′·T + α′·B of the frame (see
    /// [`Moving`]): θ′·T = rate·P′ and α′ = w / q with w = (P′ × P″) · B and q = P′ · P′, so ω⁽ᵏ⁾ = rate·P⁽ᵏ⁺¹⁾ +
    /// α′⁽ᵏ⁾·B, by interval arithmetic on jets of the order 3: P′ from the box of the derivative of the spine; P″ …
    /// P⁽⁴⁾ in the centred form ([`Range::centred_coordinates`]), their values at the middle within the bound of the
    /// next order (in `higher`, those of the lengths of P″ … P⁽⁵⁾) times the reach from it, met with the range
    /// symmetric about 0 from their own bound; P⁽⁵⁾ symmetric. ∞ where the box of P′ holds the origin, so that q
    /// encloses 0. As in the Taylor patches, the error of the evaluation at the middle is not added.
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
        let omega = angular_velocity(p1, p2, self.binormal, self.rate());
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
        let omega = angular_velocity(p1, p2, self.binormal, self.rate());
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
        let tangent = self
            .spine
            .derivative(self.at)
            .normalized()
            .expect("the spine of a sweep has a tangent everywhere");
        let start = Frame::from_axes(
            self.spine.eval(self.at),
            self.binormal.cross(tangent),
            self.binormal,
            tangent,
        );
        start
            .to_world()
            .inverse()
            .then(&Transform::new(Mat3::from_columns(m.c1, m.c2, m.tangent), m.point[0]))
    }

    /// The range of the twist angle θ over [v0, v1]: θ at both ends, the arc length growing with v.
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
        let rate = self.rate();
        Range::spanning(rate * self.spine_length(v0), rate * self.spine_length(v1))
    }

    /// The range of the speed through a moving plane: for the points p of `local`, a box in the frame at `at` (x along
    /// N, y along B, z along T, [`SweepMotion::start`]), carried by the motion, and v in [v0, v1], the component of the
    /// velocity of p per arc length of the spine, in the direction of growing v, along the normal n of a plane that
    /// turns with the frame, `normal` in the same frame at `at`. With (X, Y) the coordinates (x, y) turned by the twist
    /// θ, κ the signed curvature of the spine about B and ω the rate of the twist, the velocity is (κ · z − ω · Y,
    /// ω · X, 1 − κ · X) in (N, B, T) and its component n_z · (1 − κ · X) + κ · z · n′_x + ω · (n_y · x − n_x · y),
    /// with n′ the normal turned by θ; the last term is free of θ, which turns both factors of the cross product.
    /// Enclosed by interval arithmetic, so it shrinks with the box and the range of v.
    ///
    /// For a profile on the plane of `normal`, a point moves forward through its plane while the speed is positive:
    /// for a profile across the path (n along T) while 1 − κ · X > 0, short of the centre of curvature.
    ///
    /// # Parameters
    /// - `local`: the box of the points, in the frame at `at`.
    /// - `normal`: the unit normal of the plane, in the frame at `at`.
    /// - `v0`: the start of the range of the spine.
    /// - `v1`: the end of that range.
    ///
    /// # Returns
    /// The range of the speed; none where the spine has no range of its curvature ([`Curve::signed_curvature_range`]).
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite; `normal` is a unit vector.
    ///
    /// # Cost
    /// The range of the curvature of the spine, two arc lengths and the turn of two boxes.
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
        let (kappa, [x, y, z], (turned_x, _)) = self.carried(local, v0, v1)?;
        let theta = self.twist_range(v0, v1);
        let (turned_nx, _) = SweepSurface::turned(Range::point(normal.x), Range::point(normal.y), theta);
        let along = Range::point(1.0).minus(kappa.times(turned_x)).scaled(normal.z);
        let across = kappa.times(z).times(turned_nx);
        let turning = x.scaled(normal.y).minus(y.scaled(normal.x)).scaled(self.rate());
        Some(along.plus(across).plus(turning))
    }

    /// The ranges of the velocity of the points of `local`, a box in the frame at `at` ([`SweepMotion::start`]),
    /// carried by the motion over [v0, v1], per arc length of the spine in the direction of growing v, in the moving
    /// frame (N, B, T): (κ · z − ω · Y, ω · X, 1 − κ · X) with (X, Y) the coordinates (x, y) turned by the twist, κ the
    /// signed curvature of the spine about B and ω the rate of the twist. A point does not move where all three are
    /// zero: on the axis about which the frame turns.
    ///
    /// # Returns
    /// The three ranges; none where the spine has no range of its curvature ([`Curve::signed_curvature_range`]).
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite.
    ///
    /// # Cost
    /// The range of the curvature of the spine, two arc lengths and the turn of a box.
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
        let (kappa, [_, _, z], (turned_x, turned_y)) = self.carried(local, v0, v1)?;
        Some(SweepSurface::velocity_ranges(turned_x, turned_y, z, kappa, self.rate()))
    }

    /// The range of the signed curvature of the spine over [v0, v1], the coordinates of `local` and its x and y turned
    /// by the twist over that range: what the speeds of the points of a box need.
    fn carried(&self, local: &Box3, v0: f64, v1: f64) -> Option<(Range, [Range; 3], (Range, Range))> {
        let kappa = self.spine.signed_curvature_range(v0, v1, self.binormal)?;
        let theta = self.twist_range(v0, v1);
        let [x, y, z] = [0, 1, 2].map(|i| Range::new(local.min.component(i), local.max.component(i)));
        Some((kappa, [x, y, z], SweepSurface::turned(x, y, theta)))
    }

    /// The directions e1 and e2 = B × e1 in the plane of the spine and the half width h of the range [−h, h] of the
    /// angle of the tangent from e1 over [v0, v1]: from the tangent cone of the spine, its axis put into the plane; a
    /// cone of more than a right angle gives the whole turn, h = π. Then T = cos α·e1 + sin α·e2 and N = cos α·e2 −
    /// sin α·e1 for some α in [−h, h].
    fn tangent_angles(&self, v0: f64, v1: f64) -> (Vec3, Vec3, f64) {
        let cone = self.spine.tangent_cone(v0, v1);
        let whole = || {
            let e1 = self.binormal.any_perpendicular();
            (e1, self.binormal.cross(e1), PI)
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
        match cone.axis().perpendicular_to(self.binormal).normalized() {
            Some(e1) => (e1, self.binormal.cross(e1), cone.half_angle()),
            None => whole(),
        }
    }

    /// How the span [a, b] of the spine is divided into spans of the surface: so that over each the twist turns the
    /// frame by at most [`SWEEP_SPAN_ANGLE`] (at most |rate| · σ_max · width), and on a NURBS spine the tangent as
    /// well (at most |κ|_max · σ_max · width; a span of a line, a circle or an ellipse turns its tangent by a quarter
    /// period at most by its own division). A span without end turns the frame at a constant rate, the spine being
    /// straight there: divided at whole steps from its finite end, or from `at` on a line.
    fn division(&self, a: f64, b: f64) -> Division {
        let rate = self.rate().abs();
        let turning = match &self.spine {
            Curve::Nurbs(_) if a.is_finite() && b.is_finite() => self
                .spine
                .signed_curvature_range(a, b, self.binormal)
                .map_or(f64::INFINITY, Range::largest_magnitude),
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) => 0.0,
            Curve::Surface(_) => unreachable!("the spine is no such curve"),
        };
        let fastest = larger_exact(
            rate,
            turning,
            "two rates of turning, the larger of which divides; a tie changes nothing",
        );
        if compare_exact(fastest, 0.0, "a rate of turning, exactly 0 where nothing turns") == Ordering::Equal {
            return Division::Equal(1);
        }
        let speed = self.spine.derivative_bound(a, b).unwrap_or(f64::INFINITY);
        if !speed.is_finite() {
            // No bound of the speed, no division that bounds the turn: the span stays whole, as wide as the spine
            // gives it.
            return Division::Equal(1);
        }
        if !(a.is_finite() && b.is_finite()) {
            let anchor = match (a.is_finite(), b.is_finite()) {
                (true, _) => a,
                (false, true) => b,
                (false, false) => self.at,
            };
            return Division::Steps {
                anchor,
                step: SWEEP_SPAN_ANGLE / (fastest * speed),
            };
        }
        let parts = (fastest * speed * (b - a) / SWEEP_SPAN_ANGLE).ceil();
        // A span so short or so slowly turning that it needs no division gives 1; the number is a whole number of
        // parts, finite for a bounded speed.
        Division::Equal(if parts.is_finite() { (parts as usize).max(1) } else { 1 })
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
            Division::Equal(n) => {
                for k in 1..n {
                    push(a + (b - a) * (k as f64 / n as f64));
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

    /// The spans in v over [v0, v1] (see [`SweepSurface::division`]), with v0 and v1.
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

    /// The span in v that holds v (see [`SweepSurface::division`]); on a boundary the one that begins there.
    fn v_span_at(&self, v: f64) -> (f64, f64) {
        let (a, b) = self.spine.span_at(v);
        match self.division(a, b) {
            Division::Equal(1) => (a, b),
            Division::Equal(n) => {
                // A cast to a whole number saturates: a v a rounding before the span is part 0.
                let k = ((((v - a) / (b - a)) * n as f64).floor() as usize).min(n - 1);
                let at = |k: usize| a + (b - a) * (k as f64 / n as f64);
                (at(k), at(k + 1))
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
        m.point[0] + m.c1 * q.x + m.c2 * q.y + m.tangent * q.z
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
    /// where the profile has no fourth derivative in closed form (a rational NURBS curve).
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
        let d = self.derivatives(u, v, 1);
        d.at(1, 0)
            .cross(d.at(0, 1))
            .normalized()
            .expect("a sweep surface is regular where it is used")
    }

    /// (the period of the profile, the period of the spine where the twist closes over it: whole turns or none).
    fn periods(&self) -> (Option<f64>, Option<f64>) {
        let v = match self.motion.twist {
            Twist::Turns { runs, .. } => self.motion.spine.period().map(|p| p * f64::from(runs)),
            Twist::Rate(_) if self.motion.untwisted() => self.motion.spine.period(),
            Twist::Rate(_) => None,
        };
        (self.profile.period(), v)
    }

    /// In u the domain of the profile, in v that of the spine, each with its reasons. An empty request asks nothing.
    /// The range of the profile in u times that of the spine in v ([`Curve::defined_range`]): of a closed profile a
    /// period from its start, of a closed spine one run from the place of the profile ([`SweepSurface::at`]), which a
    /// twist need not close.
    fn defined_region(&self) -> Option<Box2> {
        let profile = self.profile().defined_range(self.profile().period_start());
        let ((u0, u1), (v0, v1)) = (profile, self.spine().defined_range(self.at()));
        Some(Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)))
    }

    fn domain(&self, within: Box2) -> Domain {
        if within.is_empty() {
            return Domain::unlimited(Box2::empty());
        }
        let u = self.profile.domain(within.min.x, within.max.x);
        let v = self.motion.spine.domain(within.min.y, within.max.y);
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
    /// ([`SweepSurface::turned`]), and N_k, T_k as [`Wave`]s over the range of the angle of the tangent. Conservative,
    /// and every factor shrinks with the region.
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
        let (e1, e2, h) = self.motion.tangent_angles(v0, v1);
        let coordinate = |k: usize| {
            let n = Wave::new(0.0, e2.component(k), -e1.component(k)).range(-h, h);
            let t = Wave::new(0.0, e1.component(k), e2.component(k)).range(-h, h);
            Range::new(spine.min.component(k), spine.max.component(k))
                .plus(big_x.times(n))
                .plus(big_y.scaled(self.motion.binormal.component(k)))
                .plus(z.times(t))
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
    /// angle). Into space by the frame at the axis of the tangent cone of the spine, grown by its half angle, by which
    /// the frame turns about B. No statement where the profile has no tangent cone, the spine no curvature bound
    /// ([`Curve::signed_curvature_range`]) or the box holds the origin.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let Some(kappa) = self.motion.spine.signed_curvature_range(v0, v1, self.motion.binormal) else {
            return NormalCone::all();
        };
        let tangents = self.local.tangent_cone(u0, u1);
        if tangents.is_all() {
            return NormalCone::all();
        }
        let theta = self.motion.twist_range(v0, v1);
        let [tx, ty, tz] = tangents.coordinate_ranges();
        let (hx, hy) = SweepSurface::turned(tx, ty, theta);
        let q = self.local.bounding_box(u0, u1);
        let (x, y, z) = (
            Range::new(q.min.x, q.max.x),
            Range::new(q.min.y, q.max.y),
            Range::new(q.min.z, q.max.z),
        );
        let (big_x, big_y) = SweepSurface::turned(x, y, theta);
        let g = SweepSurface::velocity_ranges(big_x, big_y, z, kappa, self.motion.rate());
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
        let (e1, e2, turn) = self.motion.tangent_angles(v0, v1);
        let world = e2 * axis.x + self.motion.binormal * axis.y + e1 * axis.z;
        let world = world.normalized().expect("a unit vector in an orthonormal frame");
        NormalCone::rounded(world, spread + turn)
    }

    /// (the spans of the profile, the spans of the spine divided by the turning of the frame, see
    /// [`SweepSurface::division`]).
    /// None: the surface is regular everywhere by its definition.
    fn poles(&self) -> Vec<Singularity> {
        Vec::new()
    }

    /// Across u those of the profile ([`Curve::joints`], [`Curve::period_start`]); across v the joins of the spine one
    /// order lower, since the frame turns with the derivative of its tangent, so that a jump of the k-th derivative of
    /// the spine makes one of the (k − 1)-th of the surface; the seams of a periodic v from the start of the period of
    /// the spine.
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
            spine
                .joints(span_v.0, span_v.1)
                .into_iter()
                .map(|(at, order)| (at, SingularityKind::Joint(order.saturating_sub(1).max(1)))),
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

    /// The bound of the profile, and σ_max · |g|_max: S_u is the turned derivative of the profile, of the same length,
    /// and S_v = σ·g ([`SweepSurface::velocity_ranges`]). Empty where the profile or the spine has no bound or the
    /// spine no bound of its curvature.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let along = self.profile.derivative_bound(u0, u1)?;
        let speed = self.motion.spine.derivative_bound(v0, v1)?;
        let kappa = self.motion.spine.signed_curvature_range(v0, v1, self.motion.binormal)?;
        let q = self.local.bounding_box(u0, u1);
        let (x, y, z) = (
            Range::new(q.min.x, q.max.x),
            Range::new(q.min.y, q.max.y),
            Range::new(q.min.z, q.max.z),
        );
        let (big_x, big_y) = SweepSurface::turned(x, y, self.motion.twist_range(v0, v1));
        let g = SweepSurface::velocity_ranges(big_x, big_y, z, kappa, self.motion.rate());
        let squared: f64 = g.iter().map(|r| r.largest_magnitude() * r.largest_magnitude()).sum();
        Some(Vec2::new(along, speed * sqrt(squared)))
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
    /// circular spine for a point in its normal plane nearer to it than its radius; otherwise the curve of the line u =
    /// const on this surface. Each with the parameter v.
    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        match axis {
            ParameterAxis::U => Some(self.profile.transformed(&self.motion.transform(at))),
            ParameterAxis::V => self.path_of(at),
        }
    }

    /// The span of the profile in u, the span in v ([`SweepSurface::division`]).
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
        Some(Surface::Sweep(Arc::new(SweepSurface { profile, motion, local })))
    }
}

/// A short description for developers, e.g. `sweep of circle r=1 along ellipse a=5 b=3, twist 0.5/mm`.
impl fmt::Display for SweepSurface {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "sweep of {} along {}", self.profile, self.motion.spine)?;
        match self.motion.twist {
            Twist::Rate(r) => write!(f, ", twist {r}/mm"),
            Twist::Turns { turns, runs: 1 } => write!(f, ", {turns} turns"),
            Twist::Turns { turns, runs } => write!(f, ", {turns} turns over {runs} runs"),
        }
    }
}

#[cfg(test)]
mod tests;
