//! The profile of the cross section of a blend surface ([`SectionProfile`]): the planar curve (a(v), b(v)) in which the
//! fitted vectors of a cross section place it in space, S(u, v) = M(u) + a(v) · X(u) + b(v) · Y(u), the same curve for
//! the whole surface; and its pieces over ranges of v as rational quadratics ([`SectionPiece`], [`ArcPiece`]), from
//! which the patches of the surface are built.
//!
//! A section is a profile where its shape in the frame of its fitted vectors does not change along the edge:
//!
//! - the circle of a ball, (cos v, sin v) in its centre and two radius vectors, v the angle from the shoulder;
//! - the chord of a chamfer, (v, 0) in the middle of its contact points and half the chord between them, the contact
//!   points at v = ∓1;
//! - the conic of a ball of a constant ρ, the rational quadratic (v, w · (1 − v²) / 2) / D(v) with
//!   D(v) = 1 + (w − 1) · (1 − v²) / 2 and the weight w = ρ / (1 − ρ) of its apex, in the middle of its contact points,
//!   half the chord between them and the apex less that middle, the contact points at v = ∓1. It is the arc of the
//!   folded conic ([`crate::ConicArc`]) with the control points L = M − X, P1 = M + Y, R = M + X and the weights 1, w,
//!   1, in the place v = 2t − 1 of its parameter t ∈ [0, 1]: for a constant ρ the same curve in its frame at every
//!   place, whatever the angle between the supports, which only changes the frame.
//!
//! Over a range of v the profile is a rational quadratic in a parameter t ∈ [0, 1] of the range ([`SectionPiece`]): an
//! arc of the circle of at most a quarter of the turn with the weights 1, cos(θ/2), 1; the line of the chord raised to
//! the second degree; the conic over any range within its reach, its weights the Bernstein coefficients of D over the
//! range, all positive there. W(t) · S = W(t) · M + A(t) · X + B(t) · Y with the Bernstein coefficients of W, A and B.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_numerics::{
    Bounded, Jet, Polynomial, Range, UpperBound, Vec3, atan2, bernstein_value_and_slope, compare_exact,
    cos_sin_derivative_of, sin_cos, smaller_exact,
};

use crate::blend_conic::ConicArc;
use crate::derivatives::MAX_DERIVATIVE_ORDER;
use crate::periodic::{angle_spans, clamp_periodic, representative_in};
use crate::wave::Wave;

use super::CHORD_PLACE_REACH;

/// The degree of a piece of a profile as a rational polynomial: two, that of an arc of a circle of at most a quarter
/// of the turn and of a conic; the line of a chord is raised to it.
pub(super) const ARC_DEGREE: usize = 2;

/// The number of coefficients of [`ARC_DEGREE`].
pub(super) const ARC_POINTS: usize = ARC_DEGREE + 1;

/// The orders of the derivatives of a profile that its bounds over a range of v hold ([`SectionProfile::reaches`]): up
/// to the fourth, the highest order the bounds of the surface ask for (the fourth derivatives of the higher bounds).
pub(super) const PROFILE_ORDERS: usize = 5;

/// The curve of the cross section of a blend surface in the frame of its fitted vectors: see the module. Fixed for the
/// whole surface; derived from its cross section by the definition of the surface ([`super::BlendDefinition::new`]).
///
/// Invariant: a conic has `weight` > 0 and `reach` ≥ 0, the reach in v beyond each contact point of the folded conic
/// of that weight. Established by [`SectionProfile::conic`].
///
/// # Cost
/// 24 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SectionProfile {
    /// The circle of a ball: (cos v, sin v), v the angle from the shoulder, periodic.
    Circle,
    /// The chord of a chamfer: (v, 0), the contact points at ∓1, reaching [`CHORD_PLACE_REACH`].
    Chord,
    /// The conic of a ball: (v, w · (1 − v²) / 2) / D(v), the contact points at ∓1.
    Conic {
        /// The weight w of the apex, ρ / (1 − ρ).
        weight: f64,
        /// How far the curve reaches in v beyond each contact point.
        reach: f64,
    },
}

impl SectionProfile {
    /// The profile of the conic of the shoulder `rho`: its weight and the reach of the folded conic of that weight
    /// ([`ConicArc::reach_of_weight`]), doubled into the place v = 2t − 1.
    ///
    /// # Preconditions
    /// 0 < `rho` < 1.
    ///
    /// # Cost
    /// O(1): a square root.
    pub fn conic(rho: f64) -> SectionProfile {
        let weight = ConicArc::weight_of(rho);
        SectionProfile::Conic {
            weight,
            reach: 2.0 * ConicArc::reach_of_weight(weight),
        }
    }

    /// Whether the profile is the circle of a ball, whose closed forms the algorithms of circles take.
    ///
    /// # Cost
    /// O(1).
    pub fn is_circle(&self) -> bool {
        matches!(self, SectionProfile::Circle)
    }

    /// Whether the contact points lie at fixed places, v = ∓1, at every u: the chord and the conic, whose M is the
    /// middle of the contact points and whose X is half the chord between them. On a circle they lie at their angles.
    ///
    /// # Cost
    /// O(1).
    pub fn fixes_contacts(&self) -> bool {
        !self.is_circle()
    }

    /// Whether Y is a part of the surface: on a chord it is the normal of the line, which the evaluation does not read.
    ///
    /// # Cost
    /// O(1).
    pub fn reads_y(&self) -> bool {
        !matches!(self, SectionProfile::Chord)
    }

    /// Whether the bound of |S_v| over the cross section bounds |S_vv| as well: on a circle both are its radius
    /// (S_vv = −(S − M)), on a chord S_vv vanishes; not on a conic, whose curvature is no bound of its speed. What the
    /// way along the cross sections of an intersection assumes of the blend surface it walks.
    ///
    /// # Cost
    /// O(1).
    pub fn bend_within_speed(&self) -> bool {
        !matches!(self, SectionProfile::Conic { .. })
    }

    /// The period of v: a turn on a circle; none otherwise.
    ///
    /// # Cost
    /// O(1).
    pub fn period(&self) -> Option<f64> {
        self.is_circle().then_some(TAU)
    }

    /// The range of v the surface reaches over: none on a circle, which is periodic; ±[`CHORD_PLACE_REACH`] on a chord;
    /// the contact points and the reach beyond them on a conic.
    ///
    /// # Cost
    /// O(1).
    pub fn place_range(&self) -> Option<(f64, f64)> {
        match *self {
            SectionProfile::Circle => None,
            SectionProfile::Chord => Some((-CHORD_PLACE_REACH, CHORD_PLACE_REACH)),
            SectionProfile::Conic { reach, .. } => Some((-1.0 - reach, 1.0 + reach)),
        }
    }

    /// The sign by which X × Y points along the motion of the cross section: −1 on a circle, where Y lies a quarter
    /// turn from X towards e × a; 1 on a chord and a conic, whose X runs from the left contact point to the right one
    /// and whose Y points away from the centre of the ball.
    ///
    /// # Cost
    /// O(1).
    pub fn along_motion(&self) -> f64 {
        if self.is_circle() { -1.0 } else { 1.0 }
    }

    /// (a(v), b(v)) and their derivatives by v up to `order`, place j holding the j-th.
    ///
    /// # Preconditions
    /// `order` ≤ [`MAX_DERIVATIVE_ORDER`]; v within the range of the profile ([`SectionProfile::place_range`]).
    ///
    /// # Cost
    /// A sine and a cosine on a circle; a quotient of jets of `order` + 1 numbers on a conic.
    pub fn values(&self, v: f64, order: usize) -> [(f64, f64); MAX_DERIVATIVE_ORDER + 1] {
        let mut out = [(0.0, 0.0); MAX_DERIVATIVE_ORDER + 1];
        match *self {
            SectionProfile::Circle => {
                let turn = sin_cos(v);
                for (j, slot) in out.iter_mut().enumerate().take(order + 1) {
                    *slot = cos_sin_derivative_of(turn, j);
                }
            }
            SectionProfile::Chord => {
                out[0] = (v, 0.0);
                out[1] = (1.0, 0.0);
            }
            SectionProfile::Conic { weight, .. } => {
                let (a, b) = conic_jets::<f64, { MAX_DERIVATIVE_ORDER + 1 }>(weight, v, 1.0);
                for (j, slot) in out.iter_mut().enumerate().take(order + 1) {
                    *slot = (a.derivative(j), b.derivative(j));
                }
            }
        }
        out
    }

    /// (a(v), b(v)): the point of the profile at v, the value of [`SectionProfile::values`] in closed form, which every
    /// evaluation of the surface asks.
    ///
    /// # Preconditions
    /// v within the range of the profile.
    ///
    /// # Cost
    /// A sine and a cosine on a circle, a quotient on a conic.
    pub fn point(&self, v: f64) -> (f64, f64) {
        match *self {
            SectionProfile::Circle => {
                let (s, c) = sin_cos(v);
                (c, s)
            }
            SectionProfile::Chord => (v, 0.0),
            SectionProfile::Conic { weight, .. } => {
                let rest = 1.0 - v * v;
                let denominator = 1.0 + (weight - 1.0) * rest / 2.0;
                (v / denominator, weight * rest / (2.0 * denominator))
            }
        }
    }

    /// Upper bounds over the range `vs` of v of √(a⁽ʲ⁾² + b⁽ʲ⁾²) for every order j < [`PROFILE_ORDERS`], and on a
    /// chord of |a⁽ʲ⁾| alone, whose b is no part of the surface: by how much the fitted axes and their derivatives
    /// enter the derivatives of the surface, ∂uⁱ∂vʲ (S − δⱼ₀ · M) = a⁽ʲ⁾ · X⁽ⁱ⁾ + b⁽ʲ⁾ · Y⁽ⁱ⁾ ≤ that times
    /// √(|X⁽ⁱ⁾|² + |Y⁽ⁱ⁾|²) by Cauchy and Schwarz. 1 for every order on a circle; on a chord the largest |v| of the
    /// range, 1, then 0; on a conic the enclosures of the jets of a and b over the range by interval arithmetic.
    ///
    /// # Preconditions
    /// `vs` lies within the range of the profile.
    ///
    /// # Cost
    /// O(1) on a circle and a chord; a quotient of jets of five ranges on a conic.
    pub fn reaches(&self, vs: Range) -> [UpperBound; PROFILE_ORDERS] {
        match *self {
            SectionProfile::Circle => [UpperBound::new(1.0); PROFILE_ORDERS],
            SectionProfile::Chord => {
                let mut out = [UpperBound::ZERO; PROFILE_ORDERS];
                out[0] = UpperBound::new(vs.largest_magnitude());
                out[1] = UpperBound::new(1.0);
                out
            }
            SectionProfile::Conic { weight, .. } => {
                let (a, b) = conic_jets::<Range, PROFILE_ORDERS>(weight, vs, Range::point(1.0));
                std::array::from_fn(|j| UpperBound::length_over([a.derivative(j), b.derivative(j)]))
            }
        }
    }

    /// The bounds of |a| and |b| over the band between the contact points, by which the deviations of the fitted X and
    /// Y enter the deviation of the cross section there ([`SectionProfile::reaches`] of the order 0 per coordinate): 1
    /// and 1 on a circle (a bound over the whole turn), 1 and 0 on a chord, 1 and ρ = w / (1 + w) on a conic, whose |a|
    /// grows to 1 at the contact points and whose b falls from ρ at the shoulder to 0 at them.
    ///
    /// # Cost
    /// O(1).
    pub fn band_reach(&self) -> (f64, f64) {
        match *self {
            SectionProfile::Circle => (1.0, 1.0),
            SectionProfile::Chord => (1.0, 0.0),
            SectionProfile::Conic { weight, .. } => (1.0, weight / (1.0 + weight)),
        }
    }

    /// The pieces of the profile over [v0, v1] as rational quadratics ([`SectionPiece`]): on a circle its quarters
    /// within a turn from v0 (for a range of one value the one piece of no width there), on a chord and a conic one
    /// piece over the whole range.
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite; on a chord and a conic within the range of the profile.
    ///
    /// # Cost
    /// O(quarters), one allocation.
    pub(super) fn pieces(&self, v0: f64, v1: f64) -> Vec<SectionPiece> {
        self.pieces_of(v0, v1)
    }

    /// The same pieces in the arithmetic of the enclosures or of the evaluation.
    pub(super) fn pieces_of<S: Bounded>(&self, v0: f64, v1: f64) -> Vec<SectionPiece<S>> {
        match *self {
            SectionProfile::Circle => {
                let end = smaller_exact(
                    v1,
                    v0 + TAU,
                    "the end of a range of v and its bound a turn on, the smaller of which ends it; a tie changes \
                     nothing",
                );
                quarters(&angle_spans(v0, end))
                    .into_iter()
                    .map(|(a, b)| SectionPiece::arc(a, b))
                    .collect()
            }
            SectionProfile::Chord => vec![SectionPiece::chord(v0, v1)],
            SectionProfile::Conic { weight, .. } => vec![SectionPiece::conic(weight, v0, v1)],
        }
    }

    /// The pieces of the profile between neighbouring boundaries `vs` of the spans of v
    /// ([`crate::SurfaceEval::spans`]): the quarters between them on a circle, one piece over their whole range on a
    /// chord and a conic.
    ///
    /// # Preconditions
    /// `vs` ascend and are not empty.
    ///
    /// # Cost
    /// O(quarters), one allocation.
    pub(super) fn pieces_between(&self, vs: &[f64]) -> Vec<SectionPiece> {
        match self {
            SectionProfile::Circle => quarters(vs).into_iter().map(|(a, b)| SectionPiece::arc(a, b)).collect(),
            SectionProfile::Chord | SectionProfile::Conic { .. } => {
                self.pieces(vs[0], *vs.last().expect("the boundaries of the spans are not empty"))
            }
        }
    }

    /// The place v of the point whose offset from the centre M of the cross section has the coordinates (ξ, η) in its
    /// axes, p − M = ξ · X + η · Y in the plane of the section: the inverse of the profile in closed form, exact for a
    /// point of the profile and a place of a point near it for one beside it. On a circle the angle atan2(η, ξ) (0 at
    /// the centre); on a chord ξ; on a conic ξ / (1 + η · (1 − w) / w), which is v on the conic, since there
    /// 1 + b · (1 − w) / w = 1 / D(v).
    ///
    /// # Cost
    /// O(1): an arc tangent on a circle.
    pub fn place_of(&self, xi: f64, eta: f64) -> f64 {
        match *self {
            SectionProfile::Circle => atan2(eta, xi),
            SectionProfile::Chord => xi,
            SectionProfile::Conic { weight, .. } => conic_place(weight, xi, eta),
        }
    }

    /// The least over [v0, v1] of m + x · a(v) + y · b(v): the motion along a direction of the points of a cross
    /// section whose centre and axes move by m, x and y along it. On a circle the least of the wave
    /// m + x cos v + y sin v over the arc ([`Wave::range`]); on a chord the smaller of its values at the ends, as it is
    /// linear in v; on a conic the least of its values at the ends and at the roots in the range of the slope of q / D,
    /// q(v) = m · D(v) + x · v + y · w (1 − v²) / 2: q′ D − q D′ is a quadratic (the cubic terms cancel, D has no
    /// linear term).
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite; on a chord and a conic within the range of the profile.
    ///
    /// # Cost
    /// O(1): a wave, two values, or the roots of a quadratic and up to four values.
    pub fn least_motion(&self, (m, x, y): (f64, f64, f64), v0: f64, v1: f64) -> f64 {
        let at = |v: f64| {
            let (a, b) = self.point(v);
            m + x * a + y * b
        };
        let least = |p: f64, q: f64| {
            smaller_exact(
                p,
                q,
                "two values of one function, the smaller of which is the least; a tie changes nothing",
            )
        };
        match *self {
            SectionProfile::Circle => Wave::new(m, x, y).range(v0, v1).lo(),
            SectionProfile::Chord => least(at(v0), at(v1)),
            SectionProfile::Conic { weight, .. } => {
                let half = (weight - 1.0) / 2.0;
                // D = d0 + d2 v², q = q0 + q1 v + q2 v².
                let (d0, d2) = (1.0 + half, -half);
                let (q0, q1, q2) = (m * d0 + y * weight / 2.0, x, m * d2 - y * weight / 2.0);
                let slope = [q1 * d0, 2.0 * (q2 * d0 - q0 * d2), -q1 * d2];
                let mut out = least(at(v0), at(v1));
                let vanishes = slope
                    .iter()
                    .all(|&c| compare_exact(c, 0.0, "a coefficient that vanishes only exactly") == Ordering::Equal);
                if compare_exact(v0, v1, "the ends of a range as given") == Ordering::Less && !vanishes {
                    for v in Polynomial::new(&slope, v0, v1).real_roots() {
                        out = least(out, at(v));
                    }
                }
                out
            }
        }
    }

    /// The place of the point of the profile over [v0, v1] nearest to the point whose offset from M is q, in the frame
    /// of the axes x and y of a cross section (`centre` M, x X, y Y, all in one space): the nearest place of the whole
    /// profile where it lies in the range, and whether it does (rather than an end of the range). On a circle the angle
    /// of q in the plane (see [`super::SectionCircle::nearest_place`]), its representative in the range or the end
    /// nearer to it in angle; on a chord the projection onto the line, clamped. On a conic the roots in the range of
    /// the quartic (S − p) · S_v = 0 (N(v) · T(v) with N = W · (S − p) and T = W² · S_v, both quadratic) and the ends,
    /// the nearest of them; where the quartic vanishes identically every place is as near, and the start of the range
    /// is taken.
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite; on a chord and a conic within the range of the profile.
    ///
    /// # Cost
    /// O(1) on a circle and a chord; on a conic the real roots of a quartic over the range ([`Polynomial`]) and an
    /// evaluation per candidate.
    pub fn nearest_in(&self, (x, y): (Vec3, Vec3), q: Vec3, v0: f64, v1: f64) -> (f64, bool) {
        match *self {
            SectionProfile::Circle => {
                let nearest = atan2(q.dot(y), q.dot(x));
                match representative_in(nearest, v0, v1, Some(TAU)) {
                    Some(v) => (v, true),
                    None => (clamp_periodic(nearest, v0, v1, Some(TAU)), false),
                }
            }
            SectionProfile::Chord => {
                let nearest = q.dot(x) / x.dot(x);
                match representative_in(nearest, v0, v1, None) {
                    Some(v) => (v, true),
                    None => (clamp_periodic(nearest, v0, v1, None), false),
                }
            }
            SectionProfile::Conic { weight, .. } => {
                let distance = |v: f64| {
                    let (a, b) = self.point(v);
                    (x * a + y * b - q).length()
                };
                let mut best = (v0, distance(v0), false);
                let mut consider = |v: f64, free: bool| {
                    let d = distance(v);
                    if compare_exact(
                        d,
                        best.1,
                        "distances of candidates, the nearest of which; a tie keeps the first",
                    ) == Ordering::Less
                    {
                        best = (v, d, free);
                    }
                };
                consider(v1, false);
                if compare_exact(v0, v1, "the ends of a range as given") == Ordering::Less {
                    let quartic = conic_slope_quartic(weight, (x, y), q);
                    if quartic
                        .iter()
                        .any(|&c| compare_exact(c, 0.0, "a coefficient that vanishes only exactly") != Ordering::Equal)
                    {
                        for v in Polynomial::new(&quartic, v0, v1).real_roots() {
                            consider(v, true);
                        }
                    }
                }
                (best.0, best.2)
            }
        }
    }
}

/// The place v on the conic of the weight `weight` of the point with the coordinates (ξ, η) in its frame,
/// ξ / (1 + η · (1 − w) / w) ([`SectionProfile::place_of`]), in any arithmetic of jets: over numbers the place, over
/// jets along u its derivatives.
///
/// # Preconditions
/// 1 + η · (1 − w) / w ≠ 0, which holds near the conic within its reach (it is 1 / D there).
///
/// # Cost
/// A quotient.
pub(super) fn conic_place<T: pm_numerics::JetScalar>(weight: f64, xi: T, eta: T) -> T {
    xi.over(T::constant(1.0).plus(eta.scaled((1.0 - weight) / weight)))
}

/// The jets of a and b of the conic of the weight `weight` at the place v with the rate `rate` of v (1 for the
/// derivatives by v): a = v / D, b = w · (1 − v²) / (2D), D = 1 + (w − 1) · (1 − v²) / 2.
///
/// # Preconditions
/// D ≠ 0 at v, which holds within the reach of the conic; N ≥ 2.
///
/// # Cost
/// O(N²).
fn conic_jets<T: pm_numerics::JetScalar, const N: usize>(weight: f64, v: T, rate: T) -> (Jet<T, N>, Jet<T, N>) {
    let mut derivatives = [T::constant(0.0); N];
    derivatives[0] = v;
    derivatives[1] = rate;
    let place = Jet::new(derivatives);
    let rest = Jet::constant(T::constant(1.0)).minus(place.times(place));
    let denominator = Jet::constant(T::constant(1.0)).plus(rest.scaled((weight - 1.0) / 2.0));
    (place.over(denominator), rest.scaled(weight / 2.0).over(denominator))
}

/// The power coefficients of the quartic (S − p) · S_v · W³ of the conic of the weight w at the place v, with
/// q = p − M and the axes X and Y: with N = v · X + w (1 − v²) / 2 · Y − D · q and T = T₁ · X − w v · Y,
/// T₁ = (w + 1) / 2 + c · v², c = (w − 1) / 2, D · T₁ = (1 + c)² − c² v⁴.
fn conic_slope_quartic(weight: f64, (x, y): (Vec3, Vec3), q: Vec3) -> [f64; 5] {
    let w = weight;
    let c = (w - 1.0) / 2.0;
    let (xx, xy, yy, qx, qy) = (x.dot(x), x.dot(y), y.dot(y), q.dot(x), q.dot(y));
    [
        xy * w * (w + 1.0) / 4.0 - qx * (1.0 + c) * (1.0 + c),
        xx * (w + 1.0) / 2.0 - yy * w * w / 2.0 + qy * w * (1.0 + c),
        -1.5 * w * xy,
        xx * c + yy * w * w / 2.0 - qy * w * c,
        -xy * w * (w - 1.0) / 4.0 + qx * c * c,
    ]
}

/// The pieces of v between neighbouring boundaries `vs`; for a range of one value (a line of constant v) the one piece
/// of no width there, so that the line has its patches of no width in v, as a cross curve has them of no width in u.
/// Without it the box of a line of constant v would be empty, and every bound built on it (the box of the line as a curve
/// on the surface) would hold none of its points.
fn quarters(vs: &[f64]) -> Vec<(f64, f64)> {
    match vs {
        [v] => vec![(*v, *v)],
        _ => vs.windows(2).map(|w| (w[0], w[1])).collect(),
    }
}

/// What a piece of a profile is, for what its form does not tell ([`SectionPiece`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PieceKind {
    /// An arc of the circle: the place of a point is its angle.
    Arc,
    /// The line of a chord: `xs` holds the coefficients of v, `ys` nothing.
    Line,
    /// A piece of a conic: `xs` holds the coefficients of v as well, since A(v) = v.
    Conic,
}

/// A piece of a profile over [start, end] of v as a rational quadratic in a parameter t ∈ [0, 1]: W(t) · S(u, v(t)) =
/// W(t) · M(u) + A(t) · X(u) + B(t) · Y(u), with the Bernstein coefficients `weights` of W, `xs` of A and `ys` of B.
///
/// Invariant: the coefficients are those of the profile over the range, the weights positive: an arc of at most a
/// quarter of the turn with the weights 1, cos(θ/2), 1 and (cos, sin) the numerators; the line of a chord raised to the
/// second degree, the weights 1 and v its numerator; a range of a conic within its reach. Established by
/// [`SectionPiece::arc`], [`SectionPiece::chord`] and [`SectionPiece::conic`].
///
/// # Cost
/// 96 bytes, `Copy`.
#[derive(Clone, Copy, Debug)]
pub(super) struct SectionPiece<S = f64> {
    pub(super) start: f64,
    pub(super) end: f64,
    pub(super) xs: [S; ARC_POINTS],
    pub(super) ys: [S; ARC_POINTS],
    pub(super) weights: [S; ARC_POINTS],
    kind: PieceKind,
}

impl<S: Bounded> SectionPiece<S> {
    /// The arc of the circle over [start, end].
    ///
    /// # Preconditions
    /// end − start is at most a quarter of the turn and not negative.
    ///
    /// # Cost
    /// Two sines and cosines and a square root.
    pub(super) fn arc(start: f64, end: f64) -> SectionPiece<S> {
        // The middle numerator points along the sum of the two radii.
        // Its weight is half the length of that sum, at least 1/√2.
        let (s, c) = S::sine_cosine(start);
        let (t, d) = S::sine_cosine(end);
        let x = c.plus(d).scaled(0.5);
        let y = s.plus(t).scaled(0.5);
        let w = x.times(x).plus(y.times(y)).root();
        SectionPiece {
            start,
            end,
            xs: [c, x.over(w), d],
            ys: [s, y.over(w), t],
            weights: [S::constant(1.0), w, S::constant(1.0)],
            kind: PieceKind::Arc,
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
    pub(super) fn chord(start: f64, end: f64) -> SectionPiece<S> {
        SectionPiece {
            start,
            end,
            xs: [
                S::constant(start),
                S::constant(start).plus(S::constant(end)).scaled(0.5),
                S::constant(end),
            ],
            ys: [S::constant(0.0); ARC_POINTS],
            weights: [S::constant(1.0); ARC_POINTS],
            kind: PieceKind::Line,
        }
    }

    /// The conic of the weight w over [start, end]: the Bernstein coefficients of the quadratics D, v and
    /// w · (1 − v²) / 2 over the range, the values of their blossoms at (start, start), (start, end) and (end, end):
    /// D(s, t) = 1 + (w − 1) · (1 − s t) / 2, A(s, t) = (s + t) / 2, B(s, t) = w · (1 − s t) / 2.
    ///
    /// # Preconditions
    /// start ≤ end within the reach of the conic.
    ///
    /// # Cost
    /// O(1).
    pub(super) fn conic(weight: f64, start: f64, end: f64) -> SectionPiece<S> {
        let (a, b, one) = (S::constant(start), S::constant(end), S::constant(1.0));
        let ends = [(a, a), (a, b), (b, b)];
        let bend = ends.map(|(s, t)| one.minus(s.times(t)).scaled(0.5));
        let change = S::constant(weight).minus(one);
        SectionPiece {
            start,
            end,
            xs: ends.map(|(s, t)| s.plus(t).scaled(0.5)),
            ys: bend.map(|v| v.scaled(weight)),
            weights: bend.map(|v| one.plus(change.times(v))),
            kind: PieceKind::Conic,
        }
    }
}

impl SectionPiece {
    /// Whether the piece is an arc of a circle, whose closed forms of the normal hold.
    pub(super) fn is_arc(&self) -> bool {
        self.kind == PieceKind::Arc
    }

    /// Coefficient k in t of W(t) · S_v over an arc or a line, of the axes (x, y) of a cross section: C · y − S · x on
    /// an arc and x on a line. Not asked of a conic, whose normals the patches give.
    ///
    /// # Preconditions
    /// k < [`ARC_POINTS`]; the piece is no conic.
    pub(super) fn across(&self, (x, y): (Vec3, Vec3), k: usize) -> Vec3 {
        match self.kind {
            PieceKind::Line => x,
            PieceKind::Arc => y * self.xs[k] - x * self.ys[k],
            PieceKind::Conic => unreachable!("the normals of a conic come from its patches"),
        }
    }

    /// Coefficient k in t of W(t) · (centre + a · x + b · y) over the piece, of (centre, x, y) of a cross section or of
    /// their derivatives alike.
    ///
    /// # Preconditions
    /// k < [`ARC_POINTS`].
    pub(super) fn numerator(&self, (centre, x, y): (Vec3, Vec3, Vec3), k: usize) -> Vec3 {
        centre * self.weights[k] + x * self.xs[k] + y * self.ys[k]
    }

    /// The place v at the parameter t ∈ [0, 1] of the piece: on an arc the angle of (C(t), S(t)) from the start of the
    /// arc, its numerators of the cosine and the sine; on a line and a conic the place itself, which the numerator of
    /// X holds (A(v) = v), over the range in proportion to t.
    ///
    /// # Cost
    /// Two evaluations of a quadratic Bernstein form, an arc tangent on an arc.
    pub(super) fn place(&self, t: f64) -> f64 {
        let (c, _) = bernstein_value_and_slope(&self.xs, t);
        match self.kind {
            PieceKind::Line | PieceKind::Conic => c,
            PieceKind::Arc => {
                let (s, _) = bernstein_value_and_slope(&self.ys, t);
                let (s0, c0) = sin_cos(self.start);
                // The angle from the start of the arc, at most a quarter, of the direction (c, s) of length W(t).
                self.start + atan2(c0 * s - s0 * c, c0 * c + s0 * s)
            }
        }
    }
}

/// A piece of the cross section of a blend surface ([`super::BlendSurface::cross_pieces`]): a rational piece of degree
/// two in a parameter t ∈ [0, 1] with its Bernstein points `points` and its positive `weights`, the arc of the circle
/// (the line of a chord, the piece of a conic) over a range of the place v, which [`ArcPiece::place`] gives at t.
///
/// Invariant: the points and weights are those of the piece of the fitted cross section at its u. Established by
/// [`super::BlendSurface::cross_pieces`].
///
/// # Cost
/// 168 bytes, `Copy`.
#[derive(Clone, Copy, Debug)]
pub struct ArcPiece {
    /// The Bernstein points, projected.
    pub points: [Vec3; ARC_POINTS],
    /// The weights.
    pub weights: [f64; ARC_POINTS],
    pub(super) piece: SectionPiece,
}

impl ArcPiece {
    /// The range [start, end] of the place v the piece covers.
    pub fn range(&self) -> (f64, f64) {
        (self.piece.start, self.piece.end)
    }

    /// The place v at the parameter t ∈ [0, 1] of the piece ([`SectionPiece::place`]).
    ///
    /// # Cost
    /// Two evaluations of a quadratic Bernstein form, an arc tangent on an arc.
    pub fn place(&self, t: f64) -> f64 {
        self.piece.place(t)
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::{cos, sin};
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;

    /// The conics of the tests: an ellipse, the parabola and a hyperbola.
    const RHOS: [f64; 3] = [0.2, 0.5, 0.9];

    /// The places of the tests across the band and over the reach of the profile, by fraction of its range.
    const STEPS: usize = 16;

    /// The places over the range of a profile with a range.
    fn places(profile: &SectionProfile) -> Vec<f64> {
        let (lo, hi) = profile.place_range().expect("a range");
        (0..=STEPS).map(|k| lo + (hi - lo) * k as f64 / STEPS as f64).collect()
    }

    #[test]
    fn the_circle_and_the_chord_are_their_closed_forms() {
        for v in [-2.0, -0.3, 0.0, 0.7, 2.5] {
            let circle = SectionProfile::Circle.values(v, 3);
            assert_eq!(circle[0], (cos(v), sin(v)));
            assert_eq!(circle[1], (-sin(v), cos(v)));
            assert_eq!(circle[2], (-cos(v), -sin(v)));
            assert_eq!(circle[3], (sin(v), -cos(v)));
            let chord = SectionProfile::Chord.values(v, 3);
            assert_eq!(chord, [(v, 0.0), (1.0, 0.0), (0.0, 0.0), (0.0, 0.0)]);
        }
        assert_eq!(SectionProfile::Circle.period(), Some(TAU));
        assert_eq!(SectionProfile::Chord.period(), None);
        assert_eq!(
            SectionProfile::Chord.place_range(),
            Some((-CHORD_PLACE_REACH, CHORD_PLACE_REACH))
        );
    }

    #[test]
    fn a_conic_meets_its_contact_points_at_the_ends_of_the_band_and_its_shoulder_at_rho() {
        for rho in RHOS {
            let conic = SectionProfile::conic(rho);
            assert_eq!(conic.point(-1.0), (-1.0, 0.0));
            assert_eq!(conic.point(1.0), (1.0, 0.0));
            let (a, b) = conic.point(0.0);
            assert_eq!(a, 0.0);
            assert!((b - rho).abs() < 1e-15, "{rho}: the shoulder at {b}");
            // Tangent at the contact points to the sides L P1 and P1 R of the triangle, (1, 1) and (1, −1) in the
            // frame.
            let [_, (da, db), ..] = conic.values(-1.0, 1);
            assert!((da - db).abs() < 1e-14 && da > 0.0, "{rho}: along L P1 at the left");
            let [_, (da, db), ..] = conic.values(1.0, 1);
            assert!((da + db).abs() < 1e-14 && da > 0.0, "{rho}: along P1 R at the right");
            assert!(conic.fixes_contacts() && conic.reads_y() && !conic.is_circle());
            let (lo, hi) = conic.place_range().expect("a range");
            assert!(lo < -1.0 && hi > 1.0 && (lo + hi).abs() < 1e-15);
        }
    }

    #[test]
    fn a_conic_is_the_arc_of_the_folded_conic_in_its_frame() {
        // The folded conic of the ball of radius 2 in the corner of the planes y = 0 and x = 0: contact points (2, 0)
        // and (0, 2), apex at the corner; in the frame M = (1, 1), X = (−1, 1), Y = (−1, −1).
        let (m, x, y) = (
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(-1.0, 1.0, 0.0),
            Vec3::new(-1.0, -1.0, 0.0),
        );
        for rho in RHOS {
            let arc = ConicArc::of_ball(Vec3::new(2.0, 2.0, 0.0), m - x, m + x, rho).expect("a right angle");
            assert!(arc.apex.coincides(m + y, 1e-14));
            let conic = SectionProfile::conic(rho);
            for v in places(&conic) {
                let (a, b) = conic.point(v);
                let t = (v + 1.0) / 2.0;
                assert!((m + x * a + y * b).coincides(arc.point(t), 1e-13), "{rho} at {v}");
            }
            // The reach of the procedural conic is that of the folded one, doubled into the place.
            let (_, hi) = conic.place_range().expect("a range");
            assert!((hi - (1.0 + 2.0 * arc.reach())).abs() < 1e-15);
        }
    }

    #[test]
    fn the_derivatives_of_a_conic_are_those_of_its_points() {
        let step = 1e-6;
        for rho in RHOS {
            let conic = SectionProfile::conic(rho);
            for v in places(&conic).into_iter().skip(1).take(STEPS - 1) {
                let values = conic.values(v, 3);
                let ((a, b), (pa, pb)) = (values[0], conic.point(v));
                assert!(
                    (a - pa).abs() < 1e-15 && (b - pb).abs() < 1e-15,
                    "{rho} at {v}: the point"
                );
                for (j, &(a, b)) in values.iter().enumerate().skip(1) {
                    let (lo, hi) = (conic.values(v - step, 3)[j - 1], conic.values(v + step, 3)[j - 1]);
                    let difference = ((hi.0 - lo.0) / (2.0 * step), (hi.1 - lo.1) / (2.0 * step));
                    let scale = 1.0 + a.abs() + b.abs();
                    assert!(
                        (difference.0 - a).abs() < 1e-6 * scale && (difference.1 - b).abs() < 1e-6 * scale,
                        "{rho} at {v}, order {j}: {difference:?} against {:?}",
                        values[j]
                    );
                }
            }
        }
    }

    #[test]
    fn the_reaches_of_a_profile_hold_its_derivatives_over_the_range() {
        let profiles = [
            SectionProfile::Circle,
            SectionProfile::Chord,
            SectionProfile::conic(0.2),
            SectionProfile::conic(0.9),
        ];
        for profile in profiles {
            let (lo, hi) = profile.place_range().unwrap_or((-PI, PI));
            for (v0, v1) in [(lo, hi), (lo, (lo + hi) / 2.0), (0.1, 0.2)] {
                let reach = profile.reaches(Range::new(v0, v1));
                for k in 0..=STEPS {
                    let v = v0 + (v1 - v0) * k as f64 / STEPS as f64;
                    let values = profile.values(v, 3);
                    for (j, (a, b)) in values.iter().enumerate() {
                        let length = if profile.reads_y() {
                            pm_numerics::sqrt(a * a + b * b)
                        } else {
                            a.abs()
                        };
                        assert!(
                            length <= reach[j].value() * (1.0 + 1e-12),
                            "{profile:?} over [{v0}, {v1}] at {v}, order {j}: {length} above {}",
                            reach[j].value()
                        );
                    }
                }
            }
        }
        assert_eq!(SectionProfile::Chord.reaches(Range::new(-1.0, 3.0))[0].value(), 3.0);
        assert_eq!(SectionProfile::Chord.reaches(Range::new(-1.0, 3.0))[2].value(), 0.0);
    }

    #[test]
    fn the_band_reach_bounds_the_profile_over_the_band() {
        for profile in [
            SectionProfile::Chord,
            SectionProfile::conic(0.2),
            SectionProfile::conic(0.9),
        ] {
            let (along, across) = profile.band_reach();
            for k in 0..=STEPS {
                let v = 2.0 * k as f64 / STEPS as f64 - 1.0;
                let (a, b) = profile.point(v);
                assert!(
                    a.abs() <= along * (1.0 + 1e-14) && b.abs() <= across * (1.0 + 1e-14),
                    "{profile:?} at {v}"
                );
            }
        }
    }

    #[test]
    fn a_piece_of_a_profile_is_its_rational_quadratic() {
        let profiles = [
            SectionProfile::Circle,
            SectionProfile::Chord,
            SectionProfile::conic(0.2),
            SectionProfile::conic(0.5),
            SectionProfile::conic(0.9),
        ];
        for profile in profiles {
            let (lo, hi) = profile.place_range().unwrap_or((-PI, PI));
            for piece in profile.pieces(lo, hi) {
                assert!(piece.weights.iter().all(|&w| w > 0.0), "{profile:?}: positive weights");
                for k in 0..=STEPS {
                    let t = k as f64 / STEPS as f64;
                    let (w, _) = bernstein_value_and_slope(&piece.weights, t);
                    let (a, _) = bernstein_value_and_slope(&piece.xs, t);
                    let (b, _) = bernstein_value_and_slope(&piece.ys, t);
                    let v = piece.place(t);
                    let (pa, pb) = profile.point(v);
                    assert!(
                        (a / w - pa).abs() < 1e-13 && (b / w - pb).abs() < 1e-13,
                        "{profile:?} at {t}: ({}, {}) against ({pa}, {pb})",
                        a / w,
                        b / w
                    );
                }
                // The place runs over the range of the piece.
                assert!((piece.place(0.0) - piece.start).abs() < 1e-14);
                assert!((piece.place(1.0) - piece.end).abs() < 1e-14);
            }
        }
    }

    #[test]
    fn the_place_of_a_point_of_a_profile_is_its_place() {
        let (x, y) = (Vec3::new(2.0, 0.1, 0.0), Vec3::new(-0.2, 1.5, 0.0));
        for profile in [
            SectionProfile::Chord,
            SectionProfile::conic(0.3),
            SectionProfile::conic(0.8),
        ] {
            for v in places(&profile) {
                let (a, b) = profile.point(v);
                // The coordinates of the point in the axes are (a, b), in which the inverse is closed.
                assert!((profile.place_of(a, b) - v).abs() < 1e-12, "{profile:?} at {v}");
                let q = x * a + y * b;
                let (nearest, free) = profile.nearest_in((x, y), q, -1.0, 1.0);
                if (-1.0..=1.0).contains(&v) {
                    assert!((nearest - v).abs() < 1e-9, "{profile:?}: {nearest} for {v}");
                    assert!(free || v.abs() > 1.0 - 1e-9, "{profile:?}: {v} is inside the range");
                }
            }
        }
        let circle = SectionProfile::Circle;
        assert!((circle.place_of(cos(0.7), sin(0.7)) - 0.7).abs() < 1e-15);
    }

    #[test]
    fn the_nearest_place_on_a_conic_is_nearer_than_every_other_place() {
        let (x, y) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.8, 0.0));
        for rho in RHOS {
            let conic = SectionProfile::conic(rho);
            let (lo, hi) = conic.place_range().expect("a range");
            for q in [
                Vec3::new(0.3, 2.0, 0.0),
                Vec3::new(-0.7, -0.5, 0.3),
                Vec3::new(1.5, 0.2, 0.0),
                Vec3::new(0.0, 0.1, 0.0),
            ] {
                let distance = |v: f64| {
                    let (a, b) = conic.point(v);
                    (x * a + y * b - q).length()
                };
                let (v, _) = conic.nearest_in((x, y), q, lo, hi);
                let best = distance(v);
                for k in 0..=200 {
                    let w = lo + (hi - lo) * k as f64 / 200.0;
                    assert!(best <= distance(w) + 1e-12, "{rho}, {q:?}: {v} against {w}");
                }
            }
        }
    }

    #[test]
    fn the_least_motion_of_a_profile_is_its_least_value_over_the_range() {
        let motions = [(1.0, 0.3, -0.5), (-0.2, 1.0, 2.0), (0.5, 0.0, 0.0), (0.0, -1.0, 0.7)];
        let profiles = [
            SectionProfile::Circle,
            SectionProfile::Chord,
            SectionProfile::conic(0.2),
            SectionProfile::conic(0.9),
        ];
        for profile in profiles {
            for (m, x, y) in motions {
                for (v0, v1) in [(-1.0, 1.0), (-0.8, 0.3), (0.5, 0.5)] {
                    let least = profile.least_motion((m, x, y), v0, v1);
                    let mut sampled = f64::INFINITY;
                    for k in 0..=400 {
                        let v = v0 + (v1 - v0) * k as f64 / 400.0;
                        let (a, b) = profile.point(v);
                        sampled = sampled.min(m + x * a + y * b);
                    }
                    assert!(
                        least <= sampled + 1e-12,
                        "{profile:?}, {:?}: {least} above {sampled}",
                        (m, x, y)
                    );
                    assert!(
                        least >= sampled - 1e-4,
                        "{profile:?}, {:?}: {least} below {sampled}",
                        (m, x, y)
                    );
                }
            }
        }
    }

    #[test]
    fn the_quarters_of_a_circle_stay_within_a_turn_and_a_line_has_one_piece() {
        let quarters = SectionProfile::Circle.pieces(0.3, 0.3 + 2.0 * TAU);
        assert_eq!(quarters.len(), 5);
        assert!((quarters[4].end - (0.3 + TAU)).abs() < 1e-15);
        assert!(
            quarters
                .iter()
                .all(|q| q.end - q.start <= FRAC_PI_2 + 1e-15 && q.is_arc())
        );
        let line = SectionProfile::Circle.pieces_between(&[0.4]);
        assert_eq!((line.len(), line[0].start, line[0].end), (1, 0.4, 0.4));
        let chord = SectionProfile::Chord.pieces_between(&[-1.0, 0.0, 2.0]);
        assert_eq!((chord.len(), chord[0].start, chord[0].end), (1, -1.0, 2.0));
        assert!(!chord[0].is_arc());
    }
}
