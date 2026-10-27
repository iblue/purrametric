//! NURBS curves in space ([`NurbsCurve`]) and in the parameter plane ([`NurbsCurve2`]): rational B-splines up to the
//! degree [`MAX_NURBS_DEGREE`], open or periodic, one generic type [`Nurbs`] over the space of the control points.
//! Not rational is a property with a fast path, not a type of its own.
//!
//! An open curve is continued beyond its range of knots (the extension): C(t_max + s) = B + s · D + φ(s) · E with the
//! data at the end, B = C(t_max), D = C′(t_max), E = C″(t_max), and φ(s) = s²/2 − s³/(6ℓ) over the transition
//! 0 ≤ s ≤ ℓ, φ(s) = ℓ²/3 + (s − ℓ) · ℓ/2 beyond, the ray; ℓ is [`EXTENSION_TRANSITION_SPANS`] widths of the last
//! knot interval. The curvature across the end fades linearly to zero over the transition, then the curve runs
//! straight on. The extension is C2 at the end and at the end of the transition, in the parametrization, and runs on
//! as long as it is regular (see [`Nurbs::domain`]); at the start the same with s = t_min − t and D = −C′(t_min).
//!
//! Boxes and cones come from the pieces in Bernstein form ([`Segment`]): the knot intervals extracted, the transition
//! a cubic, the ray a line. A piece lies in the hull of its coefficients, and its derivative in the cone of the
//! coefficients of its derivative.
//!
//! Decision: a periodic curve in the parameter plane may wind: control point i + N is control point i plus the
//! winding W, so that c(t + period) = c(t) + W. That is the unrolled image of a closed curve on a periodic surface,
//! e.g. an ellipse on a cylinder, whose u grows by 2π per turn; a curve in the plane that does not jump must be able
//! to describe it (curves on periodic surfaces are unrolled, never split at the seam). A wound curve has no period,
//! like a wound side of an intersection curve. Rejected: a clamped curve over one turn, which would end where its
//! edge continues across the seam.

use std::fmt;
use std::hash::Hasher;
use std::ops::{Add, Mul, Sub};
use std::sync::Arc;

use pm_numerics::{
    BitHash, Box2, Box3, LINEAR_RESOLUTION, PARAMETER_RESOLUTION, SolveError, Transform, Vec2, Vec3, sqrt,
};

use crate::bernstein::{Segment, coefficient_cone, cone_of};
use crate::curve::Curve;
use crate::derivatives::{CurveDerivatives, MAX_DERIVATIVE_ORDER, PCurveDerivatives};
use crate::domain::{CurveDomain, DomainLimit};
use crate::ellipse::quadrature_length;
use crate::eval::{CurveEval, PCurveEval};
use crate::knots::{KnotVector, NurbsError};
use crate::normal_cone::NormalCone;
use crate::pcurve::PCurve;

/// The degree for which the constants per span are sized (the samples of distances, the steps of tracing, the
/// samples of a fit). Almost everything the kernel evaluates is cubic. Equal to the degree of the fits, but a
/// constant of its own because it means something else: if the degree of the fits changes, the constants per span
/// stay valid.
pub const SPAN_REFERENCE_DEGREE: usize = 3;

/// The length ℓ of the transition of the extension, in widths of the last knot interval. The transition fades the
/// curvature over the same stretch over which the geometry fixes its shape at the end. Shorter would mean fast
/// changing curvature (large third derivative, restless fits across the end), longer more bending (the ray points
/// along D + ℓ/2 · E) and an earlier fold where the end is concave. Depends on the parametrization, not on the size.
pub const EXTENSION_TRANSITION_SPANS: f64 = 1.0;

/// How often a piece is halved at most to prove its regularity: in the constructor of a NURBS and for the regular
/// range of the extension of a surface. After 10 halvings a piece is a thousandth (2⁻¹⁰) of a span wide: so precisely
/// lies the bound of the regular range, and a NURBS is refused only where it is almost singular on a thousandth of an
/// interval, where normals and tracing would be badly conditioned anyway. Depends only on the parametrization.
pub const REGULARITY_MAX_DEPTH: usize = 10;

/// What a control point of a NURBS needs: a vector space over `f64` with a scalar product, which reads the hull and
/// the cone of directions of a piece off its coefficients.
pub trait ControlPoint: Copy + Add<Output = Self> + Sub<Output = Self> + Mul<f64, Output = Self> {
    /// The zero vector.
    const ZERO: Self;
    /// The scalar product.
    fn dot(self, other: Self) -> f64;
}

impl ControlPoint for Vec3 {
    const ZERO: Vec3 = Vec3::ZERO;
    fn dot(self, other: Vec3) -> f64 {
        Vec3::dot(self, other)
    }
}

impl ControlPoint for Vec2 {
    const ZERO: Vec2 = Vec2::ZERO;
    fn dot(self, other: Vec2) -> f64 {
        Vec2::dot(self, other)
    }
}

/// Weights and the scalar coefficients of extraction are control points of dimension one.
impl ControlPoint for f64 {
    const ZERO: f64 = 0.0;
    fn dot(self, other: f64) -> f64 {
        self * other
    }
}

/// φ(s) of the extension with its derivatives up to the third: over the transition (s ≤ ℓ) the cubic s²/2 − s³/(6ℓ),
/// beyond it the line ℓ²/3 + (s − ℓ) · ℓ/2. At s = ℓ the transition belongs to the piece nearer the knots.
pub(crate) fn fade(s: f64, ell: f64) -> [f64; 4] {
    if s <= ell {
        [
            s * s / 2.0 - s * s * s / (6.0 * ell),
            s - s * s / (2.0 * ell),
            1.0 - s / ell,
            -1.0 / ell,
        ]
    } else {
        [ell * ell / 3.0 + (s - ell) * ell / 2.0, ell / 2.0, 0.0, 0.0]
    }
}

/// The extension at one end of an open direction, with the data at the end and how far it is regular.
///
/// Invariant: `length` > 0; `reach` > 0 (∞ where the extension is regular for every s). Established by
/// [`Extension::new`].
///
/// # Cost
/// Three points and two numbers, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Extension<P> {
    /// B: the point at the end.
    pub(crate) base: P,
    /// D: the derivative at the end, pointing outwards (−C′ at the start).
    pub(crate) outward: P,
    /// E: the second derivative at the end.
    pub(crate) bend: P,
    /// ℓ: the length of the transition in s.
    pub(crate) length: f64,
    /// The s up to which the extension is surely regular.
    pub(crate) reach: f64,
}

impl<P: ControlPoint> Extension<P> {
    /// The extension with the data B, D, E at an end whose last knot interval has the width `width`. Regular while
    /// its derivative D + φ′(s) · E does not vanish: with φ′ growing from 0 to ℓ/2, (D + φ′ · E) · D = |D|² + φ′ · (E ·
    /// D) stays positive for every s if |D|² + ℓ/2 · min(E · D, 0) > 0, and otherwise up to φ′(s) = |D|² / (−E · D),
    /// at s = ℓ · (1 − √(1 − 2φ′/ℓ)).
    pub(crate) fn new(base: P, outward: P, bend: P, width: f64) -> Extension<P> {
        let length = EXTENSION_TRANSITION_SPANS * width;
        let (dd, ed) = (outward.dot(outward), bend.dot(outward));
        let reach = if dd + length / 2.0 * ed.min(0.0) > 0.0 {
            f64::INFINITY
        } else {
            let c = dd / -ed;
            length * (1.0 - sqrt((1.0 - 2.0 * c / length).max(0.0)))
        };
        Extension {
            base,
            outward,
            bend,
            length,
            reach,
        }
    }

    /// The point and its derivatives with respect to s, up to the third, at s ≥ 0.
    pub(crate) fn at(&self, s: f64) -> [P; MAX_DERIVATIVE_ORDER + 1] {
        let f = fade(s, self.length);
        [
            self.base + self.outward * s + self.bend * f[0],
            self.outward + self.bend * f[1],
            self.bend * f[2],
            self.bend * f[3],
        ]
    }

    /// The Bernstein coefficients of the transition over s in [0, ℓ]: Q_0 = B, Q_1 = B + ℓ/3 · D, Q_2 = B + 2ℓ/3 · D +
    /// ℓ²/6 · E, Q_3 = B + ℓ · D + ℓ²/3 · E, the coefficients of s and φ(s).
    pub(crate) fn transition(&self) -> [P; 4] {
        let (b, d, e, l) = (self.base, self.outward, self.bend, self.length);
        [
            b,
            b + d * (l / 3.0),
            b + d * (2.0 * l / 3.0) + e * (l * l / 6.0),
            b + d * l + e * (l * l / 3.0),
        ]
    }

    /// The same under a linear map of points `point` and of vectors `vector`.
    fn mapped<Q: ControlPoint>(&self, point: impl Fn(P) -> Q, vector: impl Fn(P) -> Q) -> Extension<Q> {
        Extension {
            base: point(self.base),
            outward: vector(self.outward),
            bend: vector(self.bend),
            length: self.length,
            reach: self.reach,
        }
    }
}

/// A rational B-spline curve with control points of type P: [`NurbsCurve`] in space, [`NurbsCurve2`] in the
/// parameter plane, and the joint points of the fits.
///
/// Invariants: those of [`KnotVector`]; as many control points as the knots count; no weights or one positive weight
/// per control point; regular (the derivative vanishes nowhere in the range of the knots); a winding only in a
/// periodic direction; open curves carry the extension at both ends. Established by [`Nurbs::new`] and
/// [`Nurbs::wound`], kept by the maps.
///
/// # Cost
/// The shared knots, 8 bytes per weight and the control points on the heap, plus two extensions; about 0.7 KB for a
/// piece of a fit with 20 control points in space.
#[derive(Clone, Debug, PartialEq)]
pub struct Nurbs<P> {
    knots: Arc<KnotVector>,
    points: Vec<P>,
    weights: Vec<f64>,
    winding: P,
    ends: [Option<Extension<P>>; 2],
}

/// A NURBS curve in space.
pub type NurbsCurve = Nurbs<Vec3>;

/// A NURBS curve in the parameter plane of a surface.
pub type NurbsCurve2 = Nurbs<Vec2>;

/// Whether the pieces of a curve over a range are bounded, as told by [`Nurbs::pieces`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Reach {
    /// Every piece is bounded.
    Bounded,
    /// A ray reaches to infinity: the box is unbounded.
    Unbounded,
}

impl<P: ControlPoint> Nurbs<P> {
    /// The curve with `knots`, `points` and `weights` (empty: not rational), checked.
    ///
    /// # Errors
    /// [`NurbsError::PointCount`], [`NurbsError::WeightCount`] or [`NurbsError::Weight`] for data that do not fit
    /// the knots; [`NurbsError::Singular`] where the regularity cannot be proven.
    ///
    /// # Cost
    /// One extraction to Bernstein form per knot interval, O(p³), and the cone of the coefficients of its derivative;
    /// halving only where the derivative turns by almost π/2 within an interval.
    pub fn new(knots: Arc<KnotVector>, points: Vec<P>, weights: Vec<f64>) -> Result<Nurbs<P>, NurbsError> {
        Nurbs::wound(knots, points, weights, P::ZERO)
    }

    /// The periodic curve that moves by `winding` per period (see the module), checked like [`Nurbs::new`].
    ///
    /// # Preconditions
    /// The knots are periodic, or `winding` is zero.
    ///
    /// # Errors
    /// As for [`Nurbs::new`].
    pub fn wound(
        knots: Arc<KnotVector>,
        points: Vec<P>,
        weights: Vec<f64>,
        winding: P,
    ) -> Result<Nurbs<P>, NurbsError> {
        assert!(
            knots.is_periodic() || winding.dot(winding) == 0.0,
            "only a periodic curve winds"
        );
        if points.len() != knots.count() {
            return Err(NurbsError::PointCount(knots.count(), points.len()));
        }
        knots.check_weights(&weights)?;
        let mut curve = Nurbs {
            knots,
            points,
            weights,
            winding,
            ends: [None, None],
        };
        curve.check_regular()?;
        curve.ends = curve.extensions();
        Ok(curve)
    }

    /// Checks regularity per knot interval: the coefficients of the numerator of the derivative lie in a cone below
    /// π/2, otherwise the piece is halved, down to [`REGULARITY_MAX_DEPTH`].
    fn check_regular(&self) -> Result<(), NurbsError> {
        let breaks = self.knots.breaks();
        for w in breaks.windows(2) {
            let span = self.knots.span((w[0] + w[1]) / 2.0);
            let segment = self.extracted(span);
            prove_regular(&segment, 0)?;
        }
        Ok(())
    }

    /// The extensions at both ends of an open curve, from its derivatives there.
    fn extensions(&self) -> [Option<Extension<P>>; 2] {
        if self.knots.is_periodic() {
            return [None, None];
        }
        let breaks = self.knots.breaks();
        let (lo, hi) = self.knots.range();
        let start = self.inside(lo, 2);
        let end = self.inside(hi, 2);
        let n = breaks.len();
        [
            Some(Extension::new(
                start[0],
                start[1] * -1.0,
                start[2],
                breaks[1] - breaks[0],
            )),
            Some(Extension::new(end[0], end[1], end[2], breaks[n - 1] - breaks[n - 2])),
        ]
    }

    /// The knots, shared.
    pub fn knots(&self) -> &Arc<KnotVector> {
        &self.knots
    }

    /// The control points of one period (periodic) or all (open).
    pub fn points(&self) -> &[P] {
        &self.points
    }

    /// The weights; empty if not rational.
    pub fn weights(&self) -> &[f64] {
        &self.weights
    }

    /// True if the curve has weights.
    pub fn is_rational(&self) -> bool {
        !self.weights.is_empty()
    }

    /// The winding per period; zero for an open curve and a closed one.
    pub fn winding(&self) -> P {
        self.winding
    }

    /// The control point of index i: periodic the point of i modulo the count, moved by the winding times the number
    /// of periods i lies off.
    pub fn point(&self, i: isize) -> P {
        if self.knots.is_periodic() {
            let n = self.points.len() as isize;
            self.points[i.rem_euclid(n) as usize] + self.winding * i.div_euclid(n) as f64
        } else {
            self.points[i as usize]
        }
    }

    /// The weight of the control point of index i; 1 if not rational.
    pub fn weight(&self, i: isize) -> f64 {
        if self.weights.is_empty() {
            1.0
        } else {
            self.weights[i.rem_euclid(self.weights.len() as isize) as usize]
        }
    }

    /// The point and its derivatives up to `order` at t in the range of the knots (periodic: reduced), by the basis
    /// functions; rational with the homogeneous derivatives A^(k) and w^(k) and C^(k) = (A^(k) − Σ_{i=1..k} binom(k,
    /// i) · w^(i) · C^(k−i)) / w^(0) (Piegl–Tiller A4.2), summed in a fixed order.
    fn inside(&self, t: f64, order: usize) -> [P; MAX_DERIVATIVE_ORDER + 1] {
        let basis = self.knots.basis(t, order);
        let p = self.knots.degree();
        let mut out = [P::ZERO; MAX_DERIVATIVE_ORDER + 1];
        if self.weights.is_empty() {
            for (k, slot) in out.iter_mut().enumerate().take(order + 1) {
                for r in 0..=p {
                    *slot = *slot + self.point(basis.first() + r as isize) * basis.at(k, r);
                }
            }
            return out;
        }
        let mut a = [P::ZERO; MAX_DERIVATIVE_ORDER + 1];
        let mut w = [0.0; MAX_DERIVATIVE_ORDER + 1];
        for k in 0..=order {
            for r in 0..=p {
                let i = basis.first() + r as isize;
                let nw = basis.at(k, r) * self.weight(i);
                a[k] = a[k] + self.point(i) * nw;
                w[k] += nw;
            }
        }
        for k in 0..=order {
            let mut v = a[k];
            for i in 1..=k {
                v = v - out[k - i] * (crate::bernstein::binomial(k, i) * w[i]);
            }
            out[k] = v * (1.0 / w[0]);
        }
        out
    }

    /// The point and its derivatives up to `order` at any t: periodic reduced and moved by the winding, an open curve
    /// beyond its range by the extension (s runs against t at the start, so odd derivatives change sign). At the end
    /// of the range the piece nearer the knots holds, so that the same place always has the same bits.
    ///
    /// # Preconditions
    /// `order` ≤ [`MAX_DERIVATIVE_ORDER`].
    pub fn derivatives_at(&self, t: f64, order: usize) -> [P; MAX_DERIVATIVE_ORDER + 1] {
        if let Some(period) = self.knots.period() {
            let r = self.knots.reduce(t);
            let mut out = self.inside(r, order);
            out[0] = out[0] + self.winding * ((t - r) / period).round();
            return out;
        }
        let (lo, hi) = self.knots.range();
        let (side, s, sign) = if t > hi {
            (1, t - hi, 1.0)
        } else if t < lo {
            (0, lo - t, -1.0)
        } else {
            return self.inside(t, order);
        };
        let e = self.ends[side].expect("an open curve has its extensions");
        let d = e.at(s);
        let mut out = [P::ZERO; MAX_DERIVATIVE_ORDER + 1];
        for k in 0..=order {
            out[k] = if k % 2 == 1 { d[k] * sign } else { d[k] };
        }
        out
    }

    /// The point at t.
    pub fn eval(&self, t: f64) -> P {
        self.derivatives_at(t, 0)[0]
    }

    /// The same curve with every control point mapped by `f`, the same knots and weights; the extensions follow.
    ///
    /// # Preconditions
    /// `f` is linear and its image of the curve regular, e.g. one group of coordinates of a joint fit.
    pub fn map<Q: ControlPoint>(&self, f: impl Fn(P) -> Q) -> Nurbs<Q> {
        let mut out = Nurbs {
            knots: Arc::clone(&self.knots),
            points: self.points.iter().map(|&p| f(p)).collect(),
            weights: self.weights.clone(),
            winding: f(self.winding),
            ends: [None, None],
        };
        out.ends = out.extensions();
        out
    }

    /// The same curve under an affine map: points by `point`, the winding and the derivatives in the extensions by
    /// its linear part `vector`. Rational B-splines are invariant under affine maps, and a rigid motion keeps every
    /// invariant, so nothing is checked again and the reach of the extensions is kept.
    pub(crate) fn moved(&self, point: impl Fn(P) -> P, vector: impl Fn(P) -> P) -> Nurbs<P> {
        Nurbs {
            knots: Arc::clone(&self.knots),
            points: self.points.iter().map(|&p| point(p)).collect(),
            weights: self.weights.clone(),
            winding: vector(self.winding),
            ends: self.ends.map(|e| e.map(|e| e.mapped(&point, &vector))),
        }
    }

    /// The control points that influence [t0, t1] within the range of an open curve: by the convex hull property the
    /// curve there lies in their hull. For the pieces of fits, which are evaluated only in their range.
    ///
    /// # Preconditions
    /// Open and not rational.
    pub fn influencing(&self, t0: f64, t1: f64) -> &[P] {
        assert!(
            !self.knots.is_periodic() && self.weights.is_empty(),
            "the influencing control points of an open curve without weights"
        );
        let (lo, hi) = self.knots.range();
        let (a, b) = (self.knots.span(t0.clamp(lo, hi)), self.knots.span(t1.clamp(lo, hi)));
        &self.points[a - self.knots.degree()..=b]
    }

    /// The knot interval `span` (of the range, periodic in [0, N)) in Bernstein form.
    fn extracted(&self, span: usize) -> Segment<P> {
        Segment::extracted(
            &self.knots,
            span,
            |i| {
                if self.weights.is_empty() {
                    self.point(i)
                } else {
                    self.point(i) * self.weight(i)
                }
            },
            |i| self.weight(i),
            !self.weights.is_empty(),
        )
    }

    /// Visits the pieces of the curve over [t0, t1] in Bernstein form, cut to the range, in the order of t, each with
    /// the shift by which a wound curve moves it: open the ray and the transition at the start, the knot intervals,
    /// the transition and the ray at the end; periodic the knot intervals of each period the range meets. A ray to
    /// infinity is visited as its piece of length 1 at its finite end (its direction is all that is left to read) and
    /// makes the result [`Reach::Unbounded`].
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    pub(crate) fn pieces(&self, t0: f64, t1: f64, mut visit: impl FnMut(&Segment<P>, P)) -> Reach {
        assert!(t0 <= t1, "a range runs upwards, got [{t0}, {t1}]");
        if let Some(period) = self.knots.period() {
            assert!(
                t0.is_finite() && t1.is_finite(),
                "the pieces of a periodic curve over a finite range, got [{t0}, {t1}]"
            );
            let (k0, _) = self.knots.range();
            let whole = self.winding.dot(self.winding) == 0.0 && t1 - t0 >= period;
            let (first, last) = if whole {
                (0.0, 0.0)
            } else {
                (((t0 - k0) / period).floor(), ((t1 - k0) / period).floor())
            };
            let mut turn = first;
            while turn <= last {
                let base = k0 + turn * period;
                let (a, b) = if whole {
                    (k0, k0 + period)
                } else {
                    (t0.max(base) - turn * period, t1.min(base + period) - turn * period)
                };
                self.intervals(a, b, &mut visit, self.winding * turn);
                turn += 1.0;
            }
            return Reach::Bounded;
        }
        let (lo, hi) = self.knots.range();
        let [start, end] = self.ends.map(|e| e.expect("an open curve has its extensions"));
        let mut reach = Reach::Bounded;
        // The ray and the transition at the start, in the order of t.
        let ray_start = lo - start.length;
        if t0 < ray_start {
            let b = t1.min(ray_start);
            let a = if t0.is_finite() {
                t0
            } else {
                reach = Reach::Unbounded;
                b - 1.0
            };
            visit(&Segment::polynomial(a, b, &[self.eval(a), self.eval(b)]), P::ZERO);
        }
        if t0 < lo && t1 > ray_start {
            let q = start.transition();
            let s = Segment::polynomial(ray_start, lo, &[q[3], q[2], q[1], q[0]]);
            visit(&s.subdivided(t0.max(ray_start), t1.min(lo)), P::ZERO);
        }
        if t1 >= lo && t0 <= hi {
            self.intervals(t0.max(lo), t1.min(hi), &mut visit, P::ZERO);
        }
        let ray_end = hi + end.length;
        if t1 > hi && t0 < ray_end {
            let s = Segment::polynomial(hi, ray_end, &end.transition());
            visit(&s.subdivided(t0.max(hi), t1.min(ray_end)), P::ZERO);
        }
        if t1 > ray_end {
            let a = t0.max(ray_end);
            let b = if t1.is_finite() {
                t1
            } else {
                reach = Reach::Unbounded;
                a + 1.0
            };
            visit(&Segment::polynomial(a, b, &[self.eval(a), self.eval(b)]), P::ZERO);
        }
        reach
    }

    /// Visits the knot intervals meeting [a, b] within the range of the knots, each cut to [a, b].
    fn intervals(&self, a: f64, b: f64, visit: &mut impl FnMut(&Segment<P>, P), shift: P) {
        let breaks = self.knots.breaks();
        for w in breaks.windows(2) {
            if w[1] < a || w[0] > b || (w[1] == a && a < b) {
                continue;
            }
            let span = self.knots.span((w[0] + w[1]) / 2.0);
            let (x, y) = (a.max(w[0]), b.min(w[1]));
            visit(&self.extracted(span).subdivided(x, y), shift);
            if y >= b {
                break;
            }
        }
    }

    /// The number of equal parts a knot interval is divided into as spans: m = max(1, ⌈(p − 1) / (r − 1)⌉) with r =
    /// [`SPAN_REFERENCE_DEGREE`], so that a span has on average no more extrema than a cubic one (a polynomial of
    /// degree p has at most p − 1 extrema per coordinate).
    fn parts(&self) -> usize {
        let p = self.knots.degree();
        (p.saturating_sub(1)).div_ceil(SPAN_REFERENCE_DEGREE - 1).max(1)
    }

    /// The boundaries of the spans of one range of the knots: the knot intervals, each divided into [`Nurbs::parts`]
    /// equal parts.
    fn divided_breaks(&self) -> Vec<f64> {
        let m = self.parts();
        let breaks = self.knots.breaks();
        let mut out = vec![breaks[0]];
        for w in breaks.windows(2) {
            for k in 1..m {
                out.push(w[0] + (w[1] - w[0]) * (k as f64 / m as f64));
            }
            out.push(w[1]);
        }
        out
    }

    /// The boundaries of the spans in [t0, t1], ascending, with t0 and t1: the knot intervals divided into equal parts
    /// (periodic in every period), the transitions and the rays of an open curve, each a span.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    pub fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        assert!(t0 <= t1, "a range runs upwards, got [{t0}, {t1}]");
        let mut inner: Vec<f64> = Vec::new();
        let divided = self.divided_breaks();
        match self.knots.period() {
            Some(period) => {
                assert!(
                    t0.is_finite() && t1.is_finite(),
                    "the spans of a periodic curve over a finite range, got [{t0}, {t1}]"
                );
                let k0 = divided[0];
                let mut turn = ((t0 - k0) / period).floor();
                while k0 + turn * period < t1 {
                    for &b in &divided[..divided.len() - 1] {
                        inner.push(b + turn * period);
                    }
                    turn += 1.0;
                }
            }
            None => {
                let [start, end] = self.ends.map(|e| e.expect("an open curve has its extensions"));
                let (lo, hi) = self.knots.range();
                inner.push(lo - start.length);
                inner.extend_from_slice(&divided);
                inner.push(hi + end.length);
            }
        }
        let mut spans = vec![t0];
        spans.extend(inner.into_iter().filter(|&b| b > t0 && b < t1));
        if t1 > t0 {
            spans.push(t1);
        }
        spans
    }

    /// The span that contains t, as [`Nurbs::spans`] divides the curve; on the boundary of two the one that begins
    /// there; a ray reaches to ±∞.
    pub fn span_at(&self, t: f64) -> (f64, f64) {
        let m = self.parts() as f64;
        let part = |r: f64, shift: f64| {
            let span = self.knots.span(r) as isize;
            let (a, b) = (self.knots.knot(span), self.knots.knot(span + 1));
            let w = (b - a) / m;
            let k = ((r - a) / w).floor().clamp(0.0, m - 1.0);
            let end = if k == m - 1.0 { b } else { a + w * (k + 1.0) };
            (a + w * k + shift, end + shift)
        };
        if self.knots.is_periodic() {
            let r = self.knots.reduce(t);
            return part(r, t - r);
        }
        let [start, end] = self.ends.map(|e| e.expect("an open curve has its extensions"));
        let (lo, hi) = self.knots.range();
        if t >= hi + end.length {
            (hi + end.length, f64::INFINITY)
        } else if t >= hi {
            (hi, hi + end.length)
        } else if t >= lo {
            part(t, 0.0)
        } else if t >= lo - start.length {
            (lo - start.length, lo)
        } else {
            (f64::NEG_INFINITY, lo - start.length)
        }
    }

    /// The part of [t0, t1] in which the curve is defined and regular: periodic everything; open the range of the
    /// knots and the extension as far as it is regular, ending with [`DomainLimit::Folds`] beyond.
    pub fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        if self.knots.is_periodic() {
            return CurveDomain::unlimited(t0, t1);
        }
        let [start, end] = self.ends.map(|e| e.expect("an open curve has its extensions"));
        let (lo, hi) = self.knots.range();
        let (from, to) = (lo - start.reach, hi + end.reach);
        CurveDomain {
            t0: t0.max(from),
            t1: t1.min(to),
            start: (t0 < from).then_some(DomainLimit::Folds),
            end: (t1 > to).then_some(DomainLimit::Folds),
        }
    }

    /// The period of a closed curve: periodic without winding.
    pub fn period(&self) -> Option<f64> {
        self.knots.period().filter(|_| self.winding.dot(self.winding) == 0.0)
    }
}

/// Proves the regularity of a piece: the coefficients of the numerator of its derivative are all non-zero and lie in a
/// cone below π/2, or both halves are regular, down to [`REGULARITY_MAX_DEPTH`] halvings. A zero coefficient fails
/// even where the others form a cone: at an end of the piece it alone carries the derivative, which vanishes there (a
/// cusp at a boundary of halving).
///
/// # Errors
/// [`NurbsError::Singular`] at the middle of the first piece that stays unproven.
fn prove_regular<P: ControlPoint>(segment: &Segment<P>, depth: usize) -> Result<(), NurbsError> {
    let (coefficients, n) = segment.derivative_coefficients();
    let all_present = coefficients[..n].iter().all(|c| c.dot(*c) > 0.0);
    if all_present && coefficient_cone(coefficients[..n].iter().copied()).is_some() {
        return Ok(());
    }
    let middle = (segment.t0 + segment.t1) / 2.0;
    if depth == REGULARITY_MAX_DEPTH {
        return Err(NurbsError::Singular(Vec2::new(middle, 0.0)));
    }
    prove_regular(&segment.subdivided(segment.t0, middle), depth + 1)?;
    prove_regular(&segment.subdivided(middle, segment.t1), depth + 1)
}

impl NurbsCurve {
    /// The derivatives at t as [`CurveDerivatives`].
    fn curve_derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        let values = self.derivatives_at(t, order);
        let mut d = CurveDerivatives::new(order);
        for (k, &v) in values.iter().enumerate().take(order + 1) {
            d.set(k, v);
        }
        d
    }
}

impl CurveEval for NurbsCurve {
    fn eval(&self, t: f64) -> Vec3 {
        Nurbs::eval(self, t)
    }

    fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        self.curve_derivatives(t, order)
    }

    /// The period of the knots if periodic.
    fn period(&self) -> Option<f64> {
        Nurbs::period(self)
    }

    /// The period of the knots, also with a winding.
    fn repeat(&self) -> Option<f64> {
        self.knots().period()
    }

    /// The cones of the coefficients of the derivative of every piece, merged in their order.
    fn tangent_cone(&self, t0: f64, t1: f64) -> NormalCone {
        let mut cone: Option<NormalCone> = None;
        self.pieces(t0, t1, |s, _| {
            let (c, n) = s.derivative_coefficients();
            let piece = cone_of(c[..n].iter().copied());
            cone = Some(match cone {
                Some(k) => k.merged(&piece),
                None => piece,
            });
        });
        cone.unwrap_or_else(NormalCone::all)
    }

    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        Nurbs::domain(self, t0, t1)
    }

    /// The hulls of the pieces, united in their order and grown by the linear resolution for the rounding of the
    /// extraction and the subdivision; unbounded where a ray reaches to infinity.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box3 {
        let mut b = Box3::empty();
        let reach = self.pieces(t0, t1, |s, shift| {
            b = b.union(&Box3::from_points(s.hull().map(|p| p + shift)));
        });
        match reach {
            Reach::Bounded => b.expanded(LINEAR_RESOLUTION),
            Reach::Unbounded => Box3::new(
                Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
                Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
            ),
        }
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        Nurbs::spans(self, t0, t1)
    }

    fn span_at(&self, t: f64) -> (f64, f64) {
        Nurbs::span_at(self, t)
    }

    /// The quadrature per span.
    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        quadrature_length(self, t0, t1)
    }

    /// Every control point moved, knots and weights unchanged.
    fn transformed(&self, t: &Transform) -> Curve {
        Curve::Nurbs(Arc::new(self.moved(|p| t.apply_point(p), |v| t.apply_vector(v))))
    }
}

impl PCurveEval for NurbsCurve2 {
    fn eval(&self, t: f64) -> Vec2 {
        Nurbs::eval(self, t)
    }

    fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives {
        let values = self.derivatives_at(t, order);
        let mut d = PCurveDerivatives::new(order);
        for (k, &v) in values.iter().enumerate().take(order + 1) {
            d.set(k, v);
        }
        d
    }

    /// The period of the knots if periodic and not wound.
    fn period(&self) -> Option<f64> {
        Nurbs::period(self)
    }

    /// The period of the knots, also with a winding.
    fn repeat(&self) -> Option<f64> {
        self.knots().period()
    }

    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        Nurbs::domain(self, t0, t1)
    }

    /// The hulls of the pieces moved by their windings, united and grown by the parameter resolution at the largest
    /// coordinate; unbounded where a ray reaches to infinity.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        let mut b = Box2::empty();
        let reach = self.pieces(t0, t1, |s, shift| {
            b = b.union(&Box2::from_points(s.hull().map(|p| p + shift)));
        });
        match reach {
            Reach::Bounded => {
                let size = b.min.x.abs().max(b.min.y.abs()).max(b.max.x.abs()).max(b.max.y.abs());
                b.expanded(PARAMETER_RESOLUTION * (1.0 + size))
            }
            Reach::Unbounded => Box2::unbounded(),
        }
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        Nurbs::spans(self, t0, t1)
    }

    fn span_at(&self, t: f64) -> (f64, f64) {
        Nurbs::span_at(self, t)
    }

    /// `d` added to every control point.
    fn shifted(&self, d: Vec2) -> PCurve {
        PCurve::Nurbs2(Arc::new(self.moved(|p| p + d, |v| v)))
    }
}

impl<P: ControlPoint + BitHash> BitHash for Nurbs<P> {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        (self.knots.degree() as u64).bit_hash(state);
        self.knots.is_periodic().bit_hash(state);
        for k in self.knots.knots() {
            k.bit_hash(state);
        }
        for p in &self.points {
            p.bit_hash(state);
        }
        for w in &self.weights {
            w.bit_hash(state);
        }
        self.winding.bit_hash(state);
    }
}

impl<P> fmt::Display for Nurbs<P> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "nurbs degree {} with {} points{}{}",
            self.knots.degree(),
            self.points.len(),
            if self.knots.is_periodic() { ", periodic" } else { "" },
            if self.weights.is_empty() { "" } else { ", rational" }
        )
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU};

    use super::*;
    use crate::test_support::{check_curve_bounds, check_curve_derivatives, check_curve_transform, motion};

    /// A cubic with the inner knots 1, 2.5 and 3 over [0, 4].
    fn knots() -> Arc<KnotVector> {
        let k = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.5, 3.0, 4.0, 4.0, 4.0, 4.0];
        Arc::new(KnotVector::new(3, k, false).expect("valid knots"))
    }

    fn curve() -> NurbsCurve {
        let points = [
            (0.0, 0.0, 0.0),
            (1.0, 2.0, 0.5),
            (3.0, 2.5, -1.0),
            (4.0, 0.0, 0.0),
            (6.0, -1.0, 2.0),
            (7.0, 1.0, 1.0),
            (8.0, 0.0, 0.0),
        ]
        .map(|(x, y, z)| Vec3::new(x, y, z));
        NurbsCurve::new(knots(), points.to_vec(), Vec::new()).expect("a regular curve")
    }

    /// A quarter of the unit circle about z as a rational quadratic with one span.
    fn quarter() -> NurbsCurve {
        let k = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ];
        NurbsCurve::new(k, points, vec![1.0, FRAC_1_SQRT_2, 1.0]).expect("a regular arc")
    }

    /// A closed periodic cubic through the corners of a square-ish loop.
    fn closed() -> NurbsCurve {
        let k = Arc::new(KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0], true).expect("valid knots"));
        let points =
            [(0.0, 0.0), (2.0, -1.0), (4.0, 0.0), (5.0, 2.0), (2.0, 4.0)].map(|(x, y)| Vec3::new(x, y, 0.5 * x));
        NurbsCurve::new(k, points.to_vec(), Vec::new()).expect("a regular loop")
    }

    #[test]
    fn the_ends_are_the_end_points_and_the_derivatives_match_differences() {
        let c = curve();
        assert_eq!(Nurbs::eval(&c, 0.0), Vec3::ZERO);
        assert_eq!(Nurbs::eval(&c, 4.0), Vec3::new(8.0, 0.0, 0.0));
        for t in [0.3, 1.2, 1.7, 2.7, 2.9, 3.6] {
            check_curve_derivatives(&c, t);
        }
    }

    #[test]
    fn a_rational_quadratic_is_a_circle() {
        // The rational case against the circle: the same points and derivatives.
        let q = quarter();
        for i in 1..10 {
            let t = i as f64 / 10.0;
            let d = q.curve_derivatives(t, 3);
            assert!((d.at(0).length() - 1.0).abs() < 1e-14, "on the circle at {t}");
            assert!(d.at(0).dot(d.at(1)).abs() < 1e-13, "tangent at {t}");
            check_curve_derivatives(&q, t);
        }
        let mid = Nurbs::eval(&q, 0.5);
        assert!((mid - Vec3::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.0)).length() < 1e-15);
    }

    #[test]
    fn the_extension_continues_the_curve_c2_and_runs_straight_on() {
        let c = curve();
        let h = 1e-7;
        for end in [0.0, 4.0] {
            let (inner, outer) = (
                c.curve_derivatives(end, 2),
                c.curve_derivatives(end + if end == 0.0 { -h } else { h }, 2),
            );
            for k in 0..=2 {
                assert!(
                    (inner.at(k) - outer.at(k)).length() < 1e-4 * (1.0 + inner.at(k).length()),
                    "order {k} at the end {end}"
                );
            }
        }
        // Beyond the transition (ℓ = 1, the width of the last interval) the extension is a line.
        let ray = |t: f64| c.curve_derivatives(t, 2);
        assert!(ray(5.5).at(2).length() == 0.0);
        assert!((ray(5.5).at(1) - ray(9.0).at(1)).length() < 1e-14);
        for t in [-3.0, -0.4, 4.2, 4.99, 5.01, 7.0] {
            check_curve_derivatives(&c, t);
        }
        assert_eq!(
            c.domain(-10.0, 20.0),
            CurveDomain::unlimited(-10.0, 20.0),
            "straight enough to never fold"
        );
    }

    #[test]
    fn a_curve_bending_back_at_its_end_folds_in_its_extension() {
        // A cubic whose end turns hard: the second derivative points against the first.
        let k = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("one span"));
        // D = 3 (P3 − P2) = (0.3, 0, 0) and E = 6 (P3 − 2 P2 + P1) = (−5.4, 0, 0): it brakes hard at its end.
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.1, 0.0, 0.0),
        ];
        let c = NurbsCurve::new(k, points, Vec::new()).expect("regular in its range");
        let d = c.domain(0.0, 10.0);
        assert_eq!(d.end, Some(DomainLimit::Folds));
        // |D|² = 0.09 = φ′ · 1.62 at φ′ = 1/18, so s = 1 − √(1 − 1/9).
        let s = 1.0 - sqrt(1.0 - 1.0 / 9.0);
        assert!((d.t1 - 1.0 - s).abs() < 1e-14, "within the transition, got {}", d.t1);
        let tangent = c.curve_derivatives(d.t1 - 1e-9, 1).at(1);
        assert!(tangent.length() > 0.0);
    }

    #[test]
    fn a_periodic_curve_repeats_and_is_c2_at_its_seam() {
        let c = closed();
        assert_eq!(CurveEval::period(&c), Some(5.0));
        for t in [0.1, 0.3, 2.2, 4.9] {
            assert!((Nurbs::eval(&c, t) - Nurbs::eval(&c, t + 5.0)).length() < 1e-12);
            check_curve_derivatives(&c, t);
        }
        let (a, b) = (c.curve_derivatives(5.0 - 1e-9, 2), c.curve_derivatives(5.0, 2));
        for k in 0..=2 {
            assert!((a.at(k) - b.at(k)).length() < 1e-6, "order {k} at the seam");
        }
    }

    #[test]
    fn a_wound_curve_moves_by_its_winding_per_period() {
        // The unrolled image of a closed curve on a cylinder: u grows by 2π per turn.
        let k = Arc::new(KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0], true).expect("valid knots"));
        let points = [(0.5, 0.0), (2.0, 1.0), (3.5, 0.0), (5.0, -1.0)].map(|(u, v)| Vec2::new(u, v));
        let c = NurbsCurve2::wound(k, points.to_vec(), Vec::new(), Vec2::new(TAU, 0.0)).expect("regular");
        assert_eq!(PCurveEval::period(&c), None);
        for t in [0.2, 1.7, 3.9] {
            let shift = Nurbs::eval(&c, t + 4.0) - Nurbs::eval(&c, t);
            assert!((shift - Vec2::new(TAU, 0.0)).length() < 1e-12);
            let d = PCurveEval::derivatives(&c, t, 1).at(1);
            assert!((d - PCurveEval::derivatives(&c, t + 4.0, 1).at(1)).length() < 1e-12);
        }
        let b = PCurveEval::bounding_box(&c, 0.0, 8.0);
        for i in 0..=80 {
            assert!(b.contains(Nurbs::eval(&c, i as f64 * 0.1)));
        }
    }

    #[test]
    fn boxes_hold_the_curve_also_in_its_extension_and_across_periods() {
        check_curve_bounds(&curve(), -2.0, 6.5);
        check_curve_bounds(&curve(), 1.2, 2.8);
        check_curve_bounds(&quarter(), -0.5, 1.5);
        check_curve_bounds(&closed(), -1.0, 12.0);
        check_curve_bounds(&closed(), 3.5, 4.2);
        let unbounded = CurveEval::bounding_box(&curve(), 0.0, f64::INFINITY);
        assert!(!unbounded.is_finite());
    }

    #[test]
    fn the_tangent_cone_holds_every_tangent() {
        let c = curve();
        for (t0, t1) in [(0.0, 4.0), (1.1, 1.4), (-1.0, 0.5), (3.9, 7.0)] {
            let cone = c.tangent_cone(t0, t1);
            for i in 0..=20 {
                let t = t0 + (t1 - t0) * i as f64 / 20.0;
                let tangent = c.derivative(t).normalized().expect("regular");
                assert!(cone.is_all() || cone.contains(tangent), "at {t} in [{t0}, {t1}]");
            }
        }
        let arc = quarter().tangent_cone(0.0, 1.0);
        assert!(!arc.is_all() && arc.half_angle() < FRAC_PI_2);
    }

    #[test]
    fn spans_are_the_knot_intervals_and_the_pieces_of_the_extension() {
        let c = curve();
        assert_eq!(Nurbs::spans(&c, 0.5, 3.5), vec![0.5, 1.0, 2.5, 3.0, 3.5]);
        assert_eq!(
            Nurbs::spans(&c, -2.0, 6.0),
            vec![-2.0, -1.0, 0.0, 1.0, 2.5, 3.0, 4.0, 5.0, 6.0]
        );
        assert_eq!(Nurbs::span_at(&c, 1.0), (1.0, 2.5));
        assert_eq!(Nurbs::span_at(&c, 4.0), (4.0, 5.0));
        assert_eq!(Nurbs::span_at(&c, 7.0), (5.0, f64::INFINITY));
        assert_eq!(Nurbs::span_at(&closed(), 6.5), (6.0, 7.0));
        assert_eq!(Nurbs::spans(&closed(), 4.5, 6.5), vec![4.5, 5.0, 6.0, 6.5]);
        // A knot interval of degree 11 is five spans.
        let k = (0..12).map(|_| 0.0).chain((0..12).map(|_| 1.0)).collect();
        let k = Arc::new(KnotVector::new(11, k, false).expect("one span"));
        let points = (0..12)
            .map(|i| Vec3::new(i as f64, (i * i) as f64 * 0.1, 0.0))
            .collect();
        let high = NurbsCurve::new(k, points, Vec::new()).expect("regular");
        assert_eq!(Nurbs::spans(&high, 0.0, 1.0).len(), 6);
    }

    #[test]
    fn a_cusp_is_refused_and_bad_data_named() {
        let k = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("one span"));
        let cusp = vec![
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
        ];
        assert!(matches!(
            NurbsCurve::new(Arc::clone(&k), cusp, Vec::new()),
            Err(NurbsError::Singular(_))
        ));
        assert_eq!(
            NurbsCurve2::new(Arc::clone(&k), vec![Vec2::ZERO; 3], Vec::new()),
            Err(NurbsError::PointCount(4, 3))
        );
        let line = vec![Vec3::ZERO, Vec3::X, Vec3::X * 2.0, Vec3::X * 3.0];
        assert_eq!(
            NurbsCurve::new(Arc::clone(&k), line.clone(), vec![1.0; 2]),
            Err(NurbsError::WeightCount(4, 2))
        );
        assert_eq!(
            NurbsCurve::new(k, line, vec![1.0, -1.0, 1.0, 1.0]),
            Err(NurbsError::Weight(1))
        );
    }

    #[test]
    fn a_moved_curve_is_the_image_and_a_curve_in_the_plane_the_image_of_one_in_space() {
        check_curve_transform(&curve(), &motion(), 2.2);
        check_curve_transform(&quarter(), &motion(), -0.3);
        // The general case (a curve in space) against its image (the curve of the images of its points): a linear
        // map of the control points maps the curve.
        let c = curve();
        let flat: NurbsCurve2 = c.map(|p| Vec2::new(p.x, p.y));
        for t in [0.0, 0.7, 2.5, 3.9, 4.0] {
            let (d3, d2) = (c.curve_derivatives(t, 2), PCurveEval::derivatives(&flat, t, 2));
            for k in 0..=2 {
                assert!((d3.at(k).xy() - d2.at(k)).length() < 1e-12, "order {k} at {t}");
            }
        }
        assert!(Arc::ptr_eq(flat.knots(), c.knots()), "the knots are shared");
        let moved = PCurveEval::shifted(&flat, Vec2::new(1.0, -2.0));
        assert!((moved.eval(5.0) - Nurbs::eval(&flat, 5.0) - Vec2::new(1.0, -2.0)).length() < 1e-14);
    }
}
