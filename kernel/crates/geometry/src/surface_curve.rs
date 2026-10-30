//! A curve on a surface: the curve that a curve in the parameter plane of a surface describes, surface(pcurve(t)). It
//! lies exactly on its surface.
//!
//! Where a curve on a surface folds to an analytic curve (a line in the parameter plane of a plane is a line), the
//! geometric algorithms fold it when they create it; what remains are curves without such an image, e.g. a side of an
//! intersection curve carried onto a plane to be intersected there.

use std::fmt;
use std::hash::Hasher;
use std::sync::Arc;

use pm_cache::{Cache, KeyedCache};
use pm_numerics::{
    BitHash, Box3, SolveError, Transform, Vec2, Vec3, is_finite_range, is_sliver, same_parameter, total_order_key,
};

use crate::curve::Curve;
use crate::derivatives::CurveDerivatives;
use crate::domain::{CurveDomain, SurfaceSide};
use crate::eval::{CurveEval, PCurveEval, SurfaceEval};
use crate::normal_cone::NormalCone;
use crate::pcurve::PCurve;
use crate::span_parts::{part_at, part_bound};
use crate::surface::Surface;

/// The curve surface(pcurve(t)).
///
/// Its spans are the spans of the curve in the parameter plane, each divided into as many equal parts as its box there
/// meets spans of the surface ([`SurfaceCurve::parts`]): the natural spans of the curve, the same whatever range asks
/// for them, which a range only cuts at its ends. The division and the boxes of the parts of a span are kept once they
/// are asked for, so that the many intersections and projections on a long curve (a contact curve of a round) build
/// them once.
///
/// Decision: the boxes kept at the curve, as the boxes of the pieces of an intersection curve are kept at its branch,
/// not by the caller: the curve knows what it is, and every caller (the intersection of two curves, each projection
/// onto the curve) gains. Rejected: the caller building the boxes of the spans once and handing them on through its
/// algorithms, which would change the interfaces of the face algorithms for the one caller that does so and leave the
/// projections of every other caller to build them again; the boxes of a range kept as a whole, which the next caller
/// asks for with another range.
///
/// Invariant: the curve in the parameter plane lies in the domain of the surface over one interval of its parameter,
/// the domain of the curve ([`CurveEval::domain`]), and wherever it is evaluated (unrolled on a periodic surface).
/// Established by the creator, who passes it to [`SurfaceCurve::new`]. `spans` holds per span of
/// the curve in the parameter plane, keyed by its bounds, its division and the boxes of its parts as the definition
/// gives them. Established by [`SurfaceCurve::natural`].
///
/// # Cost
/// The surface and the curve in the parameter plane, both cheap to clone. Per span asked for an entry of about 100
/// bytes and a box (48 bytes) per part once the boxes are asked for.
#[derive(Clone, Debug)]
pub struct SurfaceCurve {
    surface: Surface,
    pcurve: PCurve,
    spans: KeyedCache<(i64, i64), Arc<SpanParts>>,
}

/// The division of a span of the curve in the parameter plane into parts ([`SurfaceCurve::parts`]) and the boxes of
/// the curve over these parts.
///
/// Invariant: `boxes`, once built, holds `parts` boxes; box k holds the curve over part k of the span
/// ([`part_bound`]). Established by [`SurfaceCurve::natural`] and [`SurfaceCurve::part_boxes`].
#[derive(Debug)]
struct SpanParts {
    parts: usize,
    boxes: Cache<Vec<Box3>>,
}

/// A span of the curve over a range ([`CurveEval::spans`]): its bounds and, in `kept`, the part it lies in of a span
/// [s0, s1] of the curve in the parameter plane: the division of that span, s0, s1 and the index of the part. Empty
/// where it lies on a span without bounds, which is divided as the range cuts it.
struct Piece {
    lo: f64,
    hi: f64,
    kept: Option<(Arc<SpanParts>, f64, f64, usize)>,
}

/// Two curves are the same if surface and curve in the parameter plane are; what is kept follows from them.
impl PartialEq for SurfaceCurve {
    fn eq(&self, o: &SurfaceCurve) -> bool {
        self.surface == o.surface && self.pcurve == o.pcurve
    }
}

impl SurfaceCurve {
    /// The curve `pcurve` describes on `surface`.
    ///
    /// # Preconditions
    /// `pcurve` lies in the domain of `surface` over the range in which the curve is used.
    pub fn new(surface: Surface, pcurve: PCurve) -> SurfaceCurve {
        SurfaceCurve {
            surface,
            pcurve,
            spans: KeyedCache::new(),
        }
    }

    /// The surface.
    pub fn surface(&self) -> &Surface {
        &self.surface
    }

    /// The curve in the parameter plane of the surface.
    pub fn pcurve(&self) -> &PCurve {
        &self.pcurve
    }

    /// How many spans of the surface the box of the curve in the parameter plane over [s0, s1] meets, the larger
    /// number of u and v: into so many equal parts a span of the curve is divided. A plane has a single span, so its
    /// curves need no box (the curves of the parameter planes carried onto a plane to be intersected there).
    fn parts(&self, s0: f64, s1: f64) -> usize {
        if let Surface::Plane(_) = self.surface {
            return 1;
        }
        let (us, vs) = self.surface.spans(self.pcurve.bounding_box(s0, s1));
        us.len().max(vs.len()).saturating_sub(1).max(1)
    }

    /// The division of the span [s0, s1] of the curve in the parameter plane, kept.
    ///
    /// # Preconditions
    /// [s0, s1] is a span of the curve in the parameter plane ([`PCurveEval::span_at`]), finite.
    ///
    /// # Cost
    /// A lookup; on the first ask for the span [`SurfaceCurve::parts`].
    fn natural(&self, s0: f64, s1: f64) -> Arc<SpanParts> {
        self.spans.get_or_build((total_order_key(s0), total_order_key(s1)), || {
            Arc::new(SpanParts {
                parts: self.parts(s0, s1),
                boxes: Cache::new(),
            })
        })
    }

    /// The boxes of the parts of the span [s0, s1] of the curve in the parameter plane, divided as `kept` says, kept.
    ///
    /// # Cost
    /// One atomic load; on the first ask a box per part ([`SurfaceCurve::part_box`]).
    fn part_boxes<'k>(&self, kept: &'k SpanParts, s0: f64, s1: f64) -> &'k [Box3] {
        let n = kept.parts;
        kept.boxes.get_or_build(|| {
            (0..n)
                .map(|k| self.part_box(part_bound(s0, s1, n, k), part_bound(s0, s1, n, k + 1)))
                .collect()
        })
    }

    /// The box of the curve over the part [t0, t1] of a span.
    fn part_box(&self, t0: f64, t1: f64) -> Box3 {
        self.surface.bounding_box(self.pcurve.bounding_box(t0, t1))
    }

    /// The spans of the curve over [t0, t1] ([`CurveEval::spans`]), each with the part of a span of the curve in the
    /// parameter plane it lies in: the parts of the spans of the curve in the parameter plane, cut by the range at its
    /// ends; a span of it without bounds (a ray, a line) divided as the range cuts it. A part that leaves a sliver to
    /// an end of the range ([`is_sliver`]) is joined with its neighbour, unless the range is that short itself.
    ///
    /// # Preconditions
    /// t0 ≤ t1; the spans of the curve in the parameter plane over the range lie in the spans it gives at their
    /// middles ([`PCurveEval::span_at`]).
    ///
    /// # Cost
    /// The spans of the curve in the parameter plane, a span and a lookup per span of it; one allocation.
    fn pieces(&self, t0: f64, t1: f64) -> Vec<Piece> {
        let mut out: Vec<Piece> = Vec::new();
        for w in self.pcurve.spans(t0, t1).windows(2) {
            let (w0, w1) = (w[0], w[1]);
            let (s0, s1) = self.pcurve.span_at(w0 + (w1 - w0) / 2.0);
            let (a, b, kept) = if s0.is_finite() && s1.is_finite() {
                (s0, s1, Some(self.natural(s0, s1)))
            } else {
                (w0, w1, None)
            };
            let n = kept.as_ref().map_or_else(|| self.parts(a, b), |k| k.parts);
            let mut lo = w0;
            for k in 0..n {
                let end = part_bound(a, b, n, k + 1);
                if end <= lo && k + 1 < n {
                    continue;
                }
                let hi = if end >= w1 || k + 1 == n { w1 } else { end };
                out.push(Piece {
                    lo,
                    hi,
                    kept: kept.as_ref().map(|kept| (Arc::clone(kept), a, b, k)),
                });
                lo = hi;
                if hi == w1 {
                    break;
                }
            }
        }
        while out.len() > 1 && is_sliver(t0, out[0].hi) {
            out.remove(0);
            out[0].lo = t0;
        }
        while out.len() > 1 && is_sliver(out[out.len() - 1].lo, t1) {
            out.pop();
            let last = out.len() - 1;
            out[last].hi = t1;
        }
        out
    }
}

impl CurveEval for SurfaceCurve {
    fn eval(&self, t: f64) -> Vec3 {
        let uv = self.pcurve.eval(t);
        self.surface.eval(uv.x, uv.y)
    }

    /// The chain rule up to the order 3: C′ = S_u u′ + S_v v′; C″ = S_uu u′² + 2 S_uv u′ v′ + S_vv v′² + S_u u″ +
    /// S_v v″; C‴ = S_uuu u′³ + 3 S_uuv u′² v′ + 3 S_uvv u′ v′² + S_vvv v′³ + 3 (S_uu u′ u″ + S_uv (u′ v″ + u″ v′) +
    /// S_vv v′ v″) + S_u u‴ + S_v v‴.
    fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        let c = self.pcurve.derivatives(t, order);
        let uv = c.at(0);
        let s = self.surface.derivatives(uv.x, uv.y, order);
        let mut d = CurveDerivatives::new(order);
        d.set(0, s.at(0, 0));
        let at = |k: usize| if k <= order { c.at(k) } else { Vec2::ZERO };
        let (d1, d2, d3) = (at(1), at(2), at(3));
        let (u1, v1, u2, v2, u3, v3) = (d1.x, d1.y, d2.x, d2.y, d3.x, d3.y);
        if order >= 1 {
            d.set(1, s.at(1, 0) * u1 + s.at(0, 1) * v1);
        }
        if order >= 2 {
            d.set(
                2,
                s.at(2, 0) * (u1 * u1)
                    + s.at(1, 1) * (2.0 * u1 * v1)
                    + s.at(0, 2) * (v1 * v1)
                    + s.at(1, 0) * u2
                    + s.at(0, 1) * v2,
            );
        }
        if order >= 3 {
            d.set(
                3,
                s.at(3, 0) * (u1 * u1 * u1)
                    + s.at(2, 1) * (3.0 * u1 * u1 * v1)
                    + s.at(1, 2) * (3.0 * u1 * v1 * v1)
                    + s.at(0, 3) * (v1 * v1 * v1)
                    + (s.at(2, 0) * (u1 * u2) + s.at(1, 1) * (u1 * v2 + u2 * v1) + s.at(0, 2) * (v1 * v2)) * 3.0
                    + s.at(1, 0) * u3
                    + s.at(0, 1) * v3,
            );
        }
        d
    }

    /// The period of the curve in the parameter plane if it is closed there; otherwise the repeat of a curve wound
    /// by whole periods of the surface ([`PCurveEval::repeat_shift`]), which closes on it: the contact curve of a blend
    /// around a closed edge, wound once along u on the blend surface. Exact: a winding that is a whole multiple of a
    /// period only up to rounding is no closure.
    fn period(&self) -> Option<f64> {
        if let Some(period) = self.pcurve.period() {
            return Some(period);
        }
        let repeat = self.pcurve.repeat()?;
        let winding = self.pcurve.repeat_shift()?;
        let (pu, pv) = self.surface.periods();
        let whole = |w: f64, period: Option<f64>| {
            w == 0.0 || period.is_some_and(|p| (w / p).round() != 0.0 && w == (w / p).round() * p)
        };
        (whole(winding.x, pu) && whole(winding.y, pv)).then_some(repeat)
    }

    /// That of the curve in the parameter plane: a wound one repeats on a periodic surface.
    fn repeat(&self) -> Option<f64> {
        self.pcurve.repeat()
    }

    /// No statement: C′ mixes the directions of the surface with those of the curve in its parameter plane, and the
    /// traits bound only the lengths of the derivatives of a surface over a region, not their directions. A curve on
    /// a surface is therefore no profile of an extrusion.
    fn tangent_cone(&self, _t0: f64, _t1: f64) -> NormalCone {
        NormalCone::all()
    }

    /// The chain rule: C′ = S_u · u′ + S_v · v′, so |C′| ≤ L_u · U + L_v · V with the bounds L_u, L_v of the surface
    /// over the box of the curve in the parameter plane and U, V those of |u′|, |v′| of that curve. A direction in
    /// which the curve does not move (U or V zero, a line along an axis) contributes nothing, also where the surface
    /// has no finite bound across it (its box has no width there). Empty where the surface or the curve in the
    /// parameter plane has no bound.
    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<f64> {
        let surface = self.surface.derivative_bounds(self.pcurve.bounding_box(t0, t1))?;
        let pcurve = self.pcurve.derivative_bound(t0, t1)?;
        Some(weighed(surface.x, pcurve.x) + weighed(surface.y, pcurve.y))
    }

    /// The part of [t0, t1] in which the curve is defined: where the curve in the parameter plane is defined and lies
    /// in the domain of the surface. The curve is defined over one interval over which its surface is (the curve on a
    /// blend surface ends with the chunks of its fit, the curve on a sphere at its pole); an end of that interval inside
    /// the request is where the curve in the parameter plane leaves the domain of the surface, found by bisection to
    /// the parameter resolution, and its reason is the limit of the surface at the side it leaves across.
    ///
    /// Decision: the surface is asked only over the box of the curve in the parameter plane over the request, never
    /// over an unbounded region. The domain of a blend surface over a region is the fit of its chunks up to there; an
    /// unbounded region fitted them up to the end of the model space. Rejected: the domain of the curve in the
    /// parameter plane alone, as before: a contact curve of a blend, a NURBS defined everywhere, claimed to be defined
    /// beyond the chunks of its surface, and the probes of the contact at a meeting of two contact curves projected
    /// onto it there, where the surface has no patches and its box is empty.
    ///
    /// # Preconditions
    /// The request is finite where the curve in the parameter plane is unbounded; the curve in the parameter plane lies
    /// in the domain of the surface over one interval of the request (see [`SurfaceCurve`]).
    ///
    /// # Cost
    /// The box of the curve in the parameter plane and the domain of the surface over it; where the surface ends
    /// inside it, a bisection per end down to the parameter resolution, an evaluation of the curve in the parameter
    /// plane per step.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        let d = self.pcurve.domain(t0, t1);
        assert!(
            is_finite_range(d.t0, d.t1),
            "the domain of a curve on a surface is asked over a finite range, got [{}, {}]",
            d.t0,
            d.t1
        );
        let on = self.surface.domain(self.pcurve.bounding_box(d.t0, d.t1));
        if on.limits.iter().all(Option::is_none) {
            return d;
        }
        // The side of the domain of the surface that the curve in the parameter plane lies beyond at t, if any.
        let beyond = |t: f64| {
            let p = self.pcurve.eval(t);
            let r = on.range;
            SurfaceSide::ALL.into_iter().find(|&side| {
                on.limit(side).is_some()
                    && match side {
                        SurfaceSide::UMin => p.x < r.min.x,
                        SurfaceSide::UMax => p.x > r.max.x,
                        SurfaceSide::VMin => p.y < r.min.y,
                        SurfaceSide::VMax => p.y > r.max.y,
                    }
            })
        };
        let middle = (d.t0 + d.t1) / 2.0;
        let anchor = std::iter::once(middle)
            .chain(self.pcurve.spans(d.t0, d.t1))
            .find(|&t| beyond(t).is_none());
        let Some(anchor) = anchor else {
            let side =
                beyond(middle).expect("a place where the curve is not defined lies beyond a side of the surface");
            return CurveDomain {
                t0: middle,
                t1: middle,
                start: on.limit(side),
                end: on.limit(side),
            };
        };
        // The end of the interval between the place `outside` beyond the side and `inside`, with its reason.
        let edge = |mut outside: f64, mut inside: f64| {
            while !same_parameter(outside, inside) {
                let between = (outside + inside) / 2.0;
                if beyond(between).is_some() {
                    outside = between;
                } else {
                    inside = between;
                }
            }
            let side = beyond(outside).expect("the bisection keeps a place beyond a side of the surface");
            (inside, on.limit(side))
        };
        let (t0, start) = if beyond(d.t0).is_some() {
            edge(d.t0, anchor)
        } else {
            (d.t0, d.start)
        };
        let (t1, end) = if beyond(d.t1).is_some() {
            edge(d.t1, anchor)
        } else {
            (d.t1, d.end)
        };
        CurveDomain { t0, t1, start, end }
    }

    /// The box of the surface over the box of the curve in the parameter plane: conservative.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box3 {
        self.part_box(t0, t1)
    }

    /// The spans of the curve in the parameter plane, each divided into as many equal parts as its box there meets
    /// spans of the surface (the larger number of u and v), so that a curve that crosses many spans of a surface does
    /// not lie in one span: the natural spans (see [`SurfaceCurve`]), cut by the range at its ends.
    ///
    /// Decision: a span cut by the range is divided as the whole span is, not as its cut piece. A division of the
    /// piece depended on the range, so that the spans of two ranges differed inside both and no box of a span could
    /// be kept for the next range; and it disagreed with [`CurveEval::span_at`], which divided the whole span already.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        let pieces = self.pieces(t0, t1);
        let mut spans = Vec::with_capacity(pieces.len() + 1);
        spans.push(t0);
        spans.extend(pieces.iter().map(|p| p.hi));
        spans
    }

    /// The part of the span of the curve in the parameter plane that holds t, as [`CurveEval::spans`] divides it; a
    /// span without bounds is not divided.
    fn span_at(&self, t: f64) -> (f64, f64) {
        let (s0, s1) = self.pcurve.span_at(t);
        if !s0.is_finite() || !s1.is_finite() {
            return (s0, s1);
        }
        part_at(s0, s1, self.natural(s0, s1).parts, t)
    }

    /// The boxes of the parts of the natural spans, kept (see [`SurfaceCurve`]); the box of a span cut by the range
    /// that of its whole part cut by the box of the surface over the cut span ([`Box3::common`]); on a span without
    /// bounds the box of the span itself.
    ///
    /// Decision: the ends cut, not the box of the whole part alone, as [`CurveEval::span_boxes`] would allow. A range
    /// that cuts a small piece from a long span (a quarter of a circle in the parameter plane, a short edge on it)
    /// took the box of the whole quarter, which came near curves the piece never comes near: the intersections in
    /// the booleans of crossing cylinders scanned spans they had left out and solved more. The two boxes of the ends
    /// cost what every box of a span cost before the boxes were kept.
    ///
    /// # Cost
    /// The spans ([`CurveEval::spans`]) and a lookup per span, the box of the surface over each end; on the first ask
    /// for a span of the curve in the parameter plane the boxes of its parts.
    fn span_boxes(&self, t0: f64, t1: f64) -> Vec<Box3> {
        let pieces = self.pieces(t0, t1);
        let last = pieces.len().saturating_sub(1);
        pieces
            .iter()
            .enumerate()
            .map(|(i, p)| match &p.kept {
                Some((kept, s0, s1, k)) => {
                    let whole = self.part_boxes(kept, *s0, *s1)[*k];
                    if i == 0 || i == last {
                        whole.common(&self.part_box(p.lo, p.hi))
                    } else {
                        whole
                    }
                }
                None => self.part_box(p.lo, p.hi),
            })
            .collect()
    }

    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        self.quadrature_length(t0, t1)
    }

    /// The same curve in the parameter plane on the transformed surface.
    fn transformed(&self, t: &Transform) -> Curve {
        Curve::Surface(Arc::new(SurfaceCurve::new(
            self.surface.transformed(t),
            self.pcurve.clone(),
        )))
    }
}

/// The bound `surface` of a partial derivative of the surface weighed by the bound `pcurve` of the rate of its
/// parameter: their product, 0 if either is 0 (a direction the curve does not move in adds nothing, also against an
/// infinite bound, where the product would be NaN).
fn weighed(surface: f64, pcurve: f64) -> f64 {
    if surface == 0.0 || pcurve == 0.0 {
        0.0
    } else {
        surface * pcurve
    }
}

impl BitHash for SurfaceCurve {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.surface.bit_hash(state);
        self.pcurve.bit_hash(state);
    }
}

impl fmt::Display for SurfaceCurve {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} on {}", self.pcurve, self.surface)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;
    use crate::test_support::{
        check_curve_bounds, check_curve_derivative_bound, check_curve_derivatives, check_curve_transform, motion,
    };
    use crate::{Circle2, Cylinder, Frame, Frame2, Line2, Plane, Sphere};

    fn helix() -> SurfaceCurve {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.6, 0.8)));
        SurfaceCurve::new(Surface::Cylinder(Cylinder::new(frame, 2.0)), line)
    }

    #[test]
    fn a_line_on_a_cylinder_is_a_helix() {
        let h = helix();
        let p = h.eval(5.0);
        let local = Vec3::new(p.x - 1.0, p.y - 2.0, p.z - 3.0);
        assert!((local.x * local.x + local.y * local.y - 4.0).abs() < 1e-12);
        assert!((local.z - 4.0).abs() < 1e-12, "v = 0.8 · 5");
        for t in [0.0, 1.3, 7.0] {
            check_curve_derivatives(&h, t);
        }
        check_curve_bounds(&h, 0.0, 9.0);
        check_curve_transform(&h, &motion(), 2.5);
    }

    /// A cubic NURBS in the parameter plane of a cylinder of radius 2 that winds once and a half around it in u over
    /// the knot intervals [0, 1], [1, 2], [2, 3]: a span of the curve meets several quarters of the cylinder.
    fn winding() -> SurfaceCurve {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let knots = crate::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0], false)
            .expect("valid knots");
        let points = [(0.0, 0.0), (1.5, 0.4), (3.2, -0.3), (5.0, 1.0), (7.1, 0.2), (9.4, 0.8)]
            .map(|(u, v)| Vec2::new(u, v))
            .to_vec();
        let pcurve = crate::NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("a regular curve");
        SurfaceCurve::new(
            Surface::Cylinder(Cylinder::new(frame, 2.0)),
            PCurve::Nurbs2(Arc::new(pcurve)),
        )
    }

    /// Ranges that cut the spans of [`winding`] in their middles, at their bounds, a rounding beside a bound and in
    /// the extension beyond the knots.
    fn ranges() -> Vec<(f64, f64)> {
        let rounding = 1e-13;
        vec![
            (0.0, 3.0),
            (0.3, 2.6),
            (1.0, 2.0),
            (1.0 - rounding, 2.0 + rounding),
            (0.45, 0.55),
            (-0.5, 3.4),
        ]
    }

    #[test]
    fn the_spans_are_the_natural_spans_cut_by_the_range() {
        // Every span of a range is the span at its middle, cut by the range (the general case of the division of the
        // whole span); a bound a rounding beside a natural bound leaves no sliver.
        let c = winding();
        assert!(
            c.spans(0.0, 3.0).len() > 4,
            "the spans of the curve in the parameter plane are divided"
        );
        for (t0, t1) in ranges() {
            let spans = c.spans(t0, t1);
            assert_eq!((spans[0], spans[spans.len() - 1]), (t0, t1));
            for w in spans.windows(2) {
                assert!(
                    !is_sliver(w[0], w[1]) || is_sliver(t0, t1),
                    "a sliver {w:?} over [{t0}, {t1}]"
                );
                let (s0, s1) = c.span_at(w[0] + (w[1] - w[0]) / 2.0);
                let cut = (s0.max(t0), s1.min(t1));
                let joined = is_sliver(w[0], cut.0) && is_sliver(w[1], cut.1);
                assert!(cut == (w[0], w[1]) || joined, "{w:?} against {cut:?} over [{t0}, {t1}]");
            }
        }
        // A range inside a span of the curve in the parameter plane has the parts of the whole span, not its own.
        let inner = c.spans(0.45, 0.55);
        let (s0, s1) = c.pcurve().span_at(0.5);
        let whole: Vec<f64> = c.spans(s0, s1).into_iter().filter(|&b| 0.45 < b && b < 0.55).collect();
        assert_eq!(inner[1..inner.len() - 1], whole[..]);
    }

    #[test]
    fn the_kept_boxes_of_the_spans_are_those_of_each_span_or_of_the_whole_span_at_the_ends() {
        // The boxes kept per span against the box of each span by itself, the general case: the same inside the
        // range, and at its ends the box of the whole span cut by that of the cut one. Asked again, from a clone and
        // from another range, the same.
        let c = winding();
        for (t0, t1) in ranges() {
            let spans = c.spans(t0, t1);
            let kept = c.span_boxes(t0, t1);
            assert_eq!(kept.len() + 1, spans.len());
            let last = kept.len() - 1;
            for (i, (w, b)) in spans.windows(2).zip(&kept).enumerate() {
                let own = c.bounding_box(w[0], w[1]);
                let (s0, s1) = c.span_at(w[0] + (w[1] - w[0]) / 2.0);
                if i == 0 || i == last {
                    assert_eq!(*b, c.bounding_box(s0, s1).common(&own), "{w:?} over [{t0}, {t1}]");
                } else {
                    assert_eq!(*b, own, "{w:?} over [{t0}, {t1}]");
                }
            }
            assert_eq!(c.span_boxes(t0, t1), kept);
            assert_eq!(c.clone().span_boxes(t0, t1), kept);
        }
    }

    #[test]
    fn a_curve_wound_by_whole_periods_of_its_surface_is_closed_on_it() {
        // An oblique plane section of a cylinder, u = rate·t: once around (rate 1) and twice (rate 2) it closes on the
        // cylinder after 2π; half around (rate 0.5) it winds by π, no period of the cylinder, and does not close.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let on = |surface: &Surface, rate: f64| {
            let wave = PCurve::Sinusoid2(crate::Sinusoid2::new(Vec2::new(0.3, 1.0), rate, 0.5, -0.2));
            SurfaceCurve::new(surface.clone(), wave)
        };
        for rate in [1.0, 2.0, -1.0] {
            let c = on(&cylinder, rate);
            assert_eq!(c.period(), Some(TAU), "wound {rate} times");
            assert_eq!(c.repeat(), Some(TAU));
            for t in [0.0, 1.3, 4.0] {
                assert!(c.eval(t + TAU).dist(c.eval(t)) < 1e-12, "closed at {t}");
            }
        }
        let half = on(&cylinder, 0.5);
        assert_eq!(half.period(), None);
        assert_eq!(half.repeat(), Some(TAU));
        let plane = Surface::Plane(Plane::new(frame));
        assert_eq!(
            on(&plane, 1.0).period(),
            None,
            "a plane has no period to close a winding"
        );
        let ring = SurfaceCurve::new(
            cylinder.clone(),
            PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, 1.0), Vec2::X, Vec2::Y), 0.5)),
        );
        assert_eq!(ring.period(), Some(TAU), "closed in the parameter plane");
        assert_eq!(helix().period(), None, "a line does not repeat");
    }

    #[test]
    fn a_circle_on_a_sphere_has_its_derivatives_by_the_chain_rule() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::Z).expect("not parallel");
        let around = Frame2::new(Vec2::new(0.4, 0.2), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let c = SurfaceCurve::new(
            Surface::Sphere(Sphere::new(frame, 3.0)),
            PCurve::Circle2(Circle2::new(around, 0.5)),
        );
        for t in [0.1, 2.0, 4.5] {
            check_curve_derivatives(&c, t);
        }
        assert_eq!(c.period(), Some(TAU));
        check_curve_bounds(&c, 0.0, TAU);
    }

    #[test]
    fn the_spans_of_the_curve_are_divided_by_those_of_the_surface() {
        // The line of a helix is one span; over a whole turn it meets the four spans of the cylinder in u.
        let h = helix();
        let turn = TAU / 0.6;
        let spans = h.spans(0.0, turn);
        assert_eq!(spans.len(), 1 + 4, "{spans:?}");
        assert_eq!((spans[0], spans[4]), (0.0, turn));
        let (s0, s1) = h.span_at(1.0);
        assert_eq!(
            (s0, s1),
            (f64::NEG_INFINITY, f64::INFINITY),
            "a span without bounds is not divided"
        );
    }

    #[test]
    fn on_a_plane_the_spans_are_those_of_the_curve_in_the_parameter_plane() {
        // A plane has one span over every region: the shortcut gives the spans the division by the surface gives.
        let plane = Plane::new(Frame::new(Vec3::new(1.0, 0.0, 2.0), Vec3::Y, Vec3::Z).expect("not parallel"));
        let around = Frame2::new(Vec2::new(30.0, -4.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let pcurve = PCurve::Circle2(Circle2::new(around, 50.0));
        let c = SurfaceCurve::new(Surface::Plane(plane), pcurve.clone());
        for (t0, t1) in [(0.0, TAU), (-1.0, 2.5)] {
            assert_eq!(c.spans(t0, t1), pcurve.spans(t0, t1));
            let (us, vs) = plane.spans(pcurve.bounding_box(t0, t1));
            assert_eq!((us.len(), vs.len()), (2, 2));
        }
        assert_eq!(c.span_at(1.0), pcurve.span_at(1.0));
    }

    #[test]
    fn the_derivative_bound_is_the_chain_rule_over_the_bounds_of_surface_and_curve() {
        // On the cylinder of radius 2, u′ = 0.6 and v′ = 0.8: the bound 2 · 0.6 + 1 · 0.8 against the speed
        // √(1.2² + 0.8²). S_u and S_v are perpendicular there, so the sum of their terms is at most √2 times the speed.
        let h = helix();
        let bound = check_curve_derivative_bound(&h, -1.0, 4.0, std::f64::consts::SQRT_2);
        assert!((bound - 2.0).abs() < 1e-15, "{bound}");
    }

    #[test]
    fn a_line_along_u_needs_no_bound_of_the_surface_across_it() {
        // A bilinear NURBS patch: its box over a line of constant v has no width in v, where the patches carry no
        // derivative (∞); the line does not move in v, so only S_u = (2, 0, 1) counts.
        let k = std::sync::Arc::new(crate::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(2.0, 0.0, 1.0),
            Vec3::new(2.0, 1.0, 1.0),
        ];
        let patch = crate::NurbsSurface::new(k.clone(), k, points, Vec::new()).expect("a regular patch");
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.5), Vec2::new(1.0, 0.0)));
        let surface = Surface::Nurbs(Arc::new(patch));
        assert_eq!(
            surface.derivative_bounds(line.bounding_box(0.2, 0.8)).map(|b| b.y),
            Some(f64::INFINITY)
        );
        let on = SurfaceCurve::new(surface, line);
        let bound = check_curve_derivative_bound(&on, 0.2, 0.8, 1.0 + 1e-12);
        assert!((bound - pm_numerics::sqrt(5.0)).abs() < 1e-14, "{bound}");
    }

    /// A line down a cone of radius 1 and half angle 30° from v = 3, v = 3 − t: the cone ends at its apex at v = −2,
    /// the line in the parameter plane, defined everywhere, at t = 5.
    fn down_a_cone(direction: f64) -> SurfaceCurve {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cone = Surface::Cone(crate::Cone::new(frame, 1.0, std::f64::consts::FRAC_PI_6));
        SurfaceCurve::new(
            cone,
            PCurve::Line2(Line2::new(Vec2::new(0.5, 3.0), Vec2::new(0.0, -direction))),
        )
    }

    #[test]
    fn a_curve_on_a_surface_ends_where_its_surface_ends() {
        let down = down_a_cone(1.0);
        let d = down.domain(0.0, 10.0);
        assert_eq!((d.t0, d.start), (0.0, None));
        assert!(same_parameter(d.t1, 5.0), "the apex at t = 5, got {}", d.t1);
        assert!(d.t1 <= 5.0, "the end lies where the surface is, got {}", d.t1);
        assert_eq!(d.end, Some(crate::DomainLimit::Pole));
        // The other way round, the start ends at the apex.
        let up = down_a_cone(-1.0);
        let d = up.domain(-10.0, 0.0);
        assert!(same_parameter(d.t0, -5.0) && d.t0 >= -5.0, "{}", d.t0);
        assert_eq!((d.start, d.t1, d.end), (Some(crate::DomainLimit::Pole), 0.0, None));
        // Wholly beyond the apex: nothing of the request, with the limit of the surface at both ends.
        let d = down.domain(6.0, 10.0);
        assert_eq!(d.t0, d.t1);
        assert_eq!(
            (d.start, d.end),
            (Some(crate::DomainLimit::Pole), Some(crate::DomainLimit::Pole))
        );
    }

    #[test]
    fn a_curve_on_a_surface_without_an_end_has_the_domain_of_its_curve_in_the_parameter_plane() {
        // The special case of the general one: within the cone's domain and on a cylinder, which never ends.
        let down = down_a_cone(1.0);
        assert_eq!(down.domain(0.0, 4.0), down.pcurve().domain(0.0, 4.0));
        let h = helix();
        assert_eq!(h.domain(-50.0, 70.0), h.pcurve().domain(-50.0, 70.0));
    }

    #[test]
    #[should_panic(expected = "finite range")]
    fn the_domain_of_a_curve_on_a_surface_is_asked_over_a_finite_range() {
        down_a_cone(1.0).domain(0.0, f64::INFINITY);
    }
}
