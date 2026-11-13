//! A curve on a surface: the curve that a curve in the parameter plane of a surface describes, surface(pcurve(t)). It
//! lies exactly on its surface.
//!
//! Where a curve on a surface folds to an analytic curve (a line in the parameter plane of a plane is a line), the
//! geometric algorithms fold it when they create it; what remains are curves without such an image, e.g. a side of an
//! intersection curve carried onto a plane to be intersected there.

use std::cmp::Ordering;
use std::fmt;
use std::hash::Hasher;
use std::sync::Arc;

use pm_cache::{Cache, KeyedCache};
use pm_numerics::{
    BitHash, Box2, Box3, Comparison, Placement, Range, SolveError, Transform, UpperBound, Vec2, Vec3, compare_exact,
    compare_parameters, is_finite_range, is_sliver, larger_exact, part_at, part_bound, same_parameter, smaller_exact,
    total_order_key,
};

use crate::approximation::{composed_surface_bounds, half_widths, second_derivative_bounds};
use crate::curve::Curve;
use crate::derivatives::CurveDerivatives;
use crate::domain::{CurveDomain, SurfaceSide};
use crate::eval::{CurveEval, NoRegion, PCurveEval, SurfaceEval};
use crate::normal_cone::NormalCone;
use crate::pcurve::PCurve;
use crate::periodic::periods_between;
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
/// The box of a span the range cuts at an end is the union of the kept boxes of the [`CUT_BOX_PIECES`] equal pieces of
/// its part that the cut piece meets ([`SurfaceCurve::cut_box`]); the box of a range is the union of the kept boxes of
/// its whole parts and the exact boxes of the cut pieces at its ends ([`CurveEval::bounding_box`]).
///
/// Invariant: the curve in the parameter plane lies in the domain of the surface over one interval of its parameter,
/// the domain of the curve ([`CurveEval::domain`]), and wherever it is evaluated (unrolled on a periodic surface).
/// Established by the creator, who passes it to [`SurfaceCurve::new`]. `spans` holds per span of
/// the curve in the parameter plane, keyed by its bounds, its division, the boxes of its parts and those of the pieces
/// of a part as the definition gives them. Established by [`SurfaceCurve::natural`].
///
/// # Cost
/// The surface and the curve in the parameter plane, both cheap to clone. Per span asked for an entry of about 100
/// bytes and a box (48 bytes) per part once the boxes are asked for; per part a range has cut [`CUT_BOX_PIECES`]
/// boxes more.
#[derive(Clone, Debug)]
pub struct SurfaceCurve {
    surface: Surface,
    pcurve: PCurve,
    /// The period after which the curve closes on the surface by its construction, where the curve in the parameter
    /// plane does not say so itself ([`SurfaceCurve::closing`]).
    closes: Option<f64>,
    spans: KeyedCache<(i64, i64), Arc<SpanParts>>,
    /// The range beyond which the curve is not evaluated ([`CurveEval::held_range`]), found on first use; empty where
    /// none is proven.
    held: Cache<Option<Range>>,
}

/// The division of a span of the curve in the parameter plane into parts ([`SurfaceCurve::parts`]) and the boxes of
/// the curve over these parts.
///
/// Invariant: `boxes`, once built, holds `parts` boxes; box k holds the curve over part k of the span
/// ([`part_bound`]). `pieces` holds per part k asked for [`CUT_BOX_PIECES`] boxes, box j that of the curve over piece j
/// of the equal division of part k. Established by [`SurfaceCurve::natural`], [`SurfaceCurve::part_boxes`] and
/// [`SurfaceCurve::piece_boxes`].
#[derive(Debug)]
struct SpanParts {
    parts: usize,
    boxes: Cache<Vec<Box3>>,
    pieces: KeyedCache<usize, Arc<[Box3]>>,
}

/// How the boxes of the spans of a curve on a surface take the parts a range cuts at its ends
/// ([`SurfaceCurve::boxes_of`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CutEnds {
    /// The union of the kept boxes of the pieces of the part that the cut piece meets ([`SurfaceCurve::cut_box`]).
    Pieces,
    /// The kept box of the whole part cut by the box of the surface over the cut piece ([`Box3::common`]).
    Exact,
}

/// Into how many equal pieces a part of a span of a curve on a surface is divided for the box of a range that cuts it
/// ([`SurfaceCurve::cut_box`]): the box of a cut part reaches at most an eighth of the part beyond the cut piece at
/// either end. As fine as the start values of the general ways divide a span (eight per span), which see the curve at
/// that resolution anyway; the pieces are built once per part a range cuts, a box of the surface each.
///
/// Decision: the boxes of fixed pieces of the part, kept, not the box of the surface over the cut piece. That box was a
/// pass over the patches of a blend surface twice per range asked, for the boxes of its ends; on the contact curves of
/// a round it was a third of the time of the boxes of the spans. Rejected: the box of the whole part, which on a long
/// part (a quarter of a circle in the parameter plane of a cylinder) holds what a short piece never comes near, and
/// made the intersections of crossing cylinders solve up to three times as often; the box of the cut piece kept per
/// range, which grows without bound with the ranges asked; a box from points of the curve and a bound of its speed,
/// whose bound on a surface is a pass over its patches as well.
pub const CUT_BOX_PIECES: usize = 8;

/// How much longer than the cut piece the pieces of a part that it meets may be before the box of the cut piece is
/// taken from the surface instead ([`SurfaceCurve::cut_box`]): twice, so that the box of the pieces holds at most as
/// much again of the curve as the cut piece. A short range on a long part (the window of a probe of a contact, a
/// hundred-thousandth of a quarter of a circle on a plane) took the box of a whole piece, an eighth of the quarter, and
/// the booleans of crossing cylinders evaluated their curves more often; the box of the surface over so short a piece
/// is a pass over few patches.
pub const CUT_BOX_REACH: f64 = 2.0;

/// A span of the curve over a range ([`CurveEval::spans`]): its bounds and, in `kept`, the part it lies in of a span
/// [s0, s1] of the curve in the parameter plane: the division of that span, s0, s1 and the index of the part. Empty
/// where it lies on a span without bounds, which is divided as the range cuts it.
struct Piece {
    lo: f64,
    hi: f64,
    kept: Option<(Arc<SpanParts>, f64, f64, usize)>,
}

/// Two curves are the same if surface and curve in the parameter plane are; what is kept follows from them.
/// True if `inner` lies in `outer`, its sides on or within the sides of `outer`: the sides of a part of a surface that
/// is evaluated are the decision, and a box on them lies in it.
fn within(inner: Box2, outer: Box2) -> bool {
    let not_before =
        |a: f64, b: f64| compare_exact(a, b, "a side of a box against a held side, the decision") != Ordering::Less;
    not_before(inner.min.x, outer.min.x)
        && not_before(inner.min.y, outer.min.y)
        && not_before(outer.max.x, inner.max.x)
        && not_before(outer.max.y, inner.max.y)
}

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
            closes: None,
            spans: KeyedCache::new(),
            held: Cache::new(),
        }
    }

    /// The curve of [`SurfaceCurve::new`], which closes on the surface with the period `period`: for a line in the
    /// parameter plane that winds around a surface in a whole number of turns, which a line cannot say, as no winding
    /// comes out exact from a slope of a turn over a length.
    ///
    /// # Preconditions
    /// The curve repeats on the surface with the period `period`, which is positive.
    ///
    /// # Cost
    /// That of [`SurfaceCurve::new`].
    pub fn closing(surface: Surface, pcurve: PCurve, period: f64) -> SurfaceCurve {
        assert!(
            compare_exact(period, 0.0, "a period as given, whose sign is a precondition") == Ordering::Greater,
            "a period is positive, got {period}"
        );
        SurfaceCurve {
            closes: Some(period),
            ..SurfaceCurve::new(surface, pcurve)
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

    /// The region of the parameter plane over which the surface bounds the curve over [t0, t1]: the box of the curve
    /// in the parameter plane, widened where it has no width in a direction ([`SurfaceEval::region_about_line`]). The
    /// one choice of that region, for the bounds of the higher derivatives of the curve
    /// ([`CurveEval::derivative_bounds_to_fourth`]) and for whether the searches take it by Taylor pieces
    /// ([`Curve::has_taylor_pieces`]), so that both ask the surface over the same region.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Errors
    /// As for [`SurfaceEval::region_about_line`]: [`NoRegion::Point`] for a piece within the parameter resolution in
    /// the plane, [`NoRegion::BeyondDomain`] for a line outside the domain or without room in it.
    ///
    /// # Cost
    /// The box of the curve in the parameter plane; where it is a line, one domain and the singular lines of the
    /// surface over the widened box.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Line2, PCurve, Plane, Surface, SurfaceCurve};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // The line v = 1 from u = 0 to 2 on a plane: widened by its length to the side of rising v.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let c = SurfaceCurve::new(plane, PCurve::Line2(Line2::new(Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0))));
    /// assert_eq!(c.bounds_region(0.0, 2.0), Ok(Box2::new(Vec2::new(0.0, 1.0), Vec2::new(2.0, 3.0))));
    /// ```
    pub fn bounds_region(&self, t0: f64, t1: f64) -> Result<Box2, NoRegion> {
        self.surface.region_about_line(self.pcurve.bounding_box(t0, t1))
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
                pieces: KeyedCache::new(),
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

    /// The boxes of the [`CUT_BOX_PIECES`] equal pieces of part k of the span [s0, s1] of the curve in the parameter
    /// plane, divided as `kept` says, kept.
    ///
    /// # Cost
    /// A lookup; on the first ask for the part a box per piece ([`SurfaceCurve::part_box`]).
    fn piece_boxes(&self, kept: &SpanParts, s0: f64, s1: f64, k: usize) -> Arc<[Box3]> {
        kept.pieces.get_or_build(k, || {
            let (p0, p1) = (part_bound(s0, s1, kept.parts, k), part_bound(s0, s1, kept.parts, k + 1));
            (0..CUT_BOX_PIECES)
                .map(|j| {
                    self.part_box(
                        part_bound(p0, p1, CUT_BOX_PIECES, j),
                        part_bound(p0, p1, CUT_BOX_PIECES, j + 1),
                    )
                })
                .collect()
        })
    }

    /// The box of the curve over [lo, hi], cut from part k of the span [s0, s1] of the curve in the parameter plane:
    /// the union of the kept boxes of the pieces of the part ([`SurfaceCurve::piece_boxes`]) that [lo, hi] meets; the
    /// box of the whole part where it meets all of them; where the pieces met reach more than [`CUT_BOX_REACH`] times
    /// as far as [lo, hi], the kept box of the part cut by the box of the surface over [lo, hi] ([`Box3::common`]).
    /// Bounds of [lo, hi] beyond the part (a sliver of the next part joined to it, see [`SurfaceCurve::pieces`]) count
    /// as its ends.
    ///
    /// # Cost
    /// A lookup of the part and of its pieces, a union per piece met; on the first ask the boxes of the pieces; for a
    /// short cut piece a box of the surface.
    fn cut_box(&self, kept: &SpanParts, (s0, s1, k): (f64, f64, usize), lo: f64, hi: f64) -> Box3 {
        let (p0, p1) = (part_bound(s0, s1, kept.parts, k), part_bound(s0, s1, kept.parts, k + 1));
        let bound = |j: usize| part_bound(p0, p1, CUT_BOX_PIECES, j);
        let first = (0..CUT_BOX_PIECES)
            .rev()
            .find(|&j| {
                compare_exact(
                    bound(j),
                    lo,
                    "a bound of a piece against an end of the range: at a tie either piece beside it encloses the end",
                ) != Ordering::Greater
            })
            .unwrap_or(0);
        let last = (0..CUT_BOX_PIECES)
            .find(|&j| {
                compare_exact(
                    bound(j + 1),
                    hi,
                    "a bound of a piece against an end of the range: at a tie either piece beside it encloses the end",
                ) != Ordering::Less
            })
            .unwrap_or(CUT_BOX_PIECES - 1);
        let reaches_far = compare_exact(
            bound(last + 1) - bound(first),
            CUT_BOX_REACH * (hi - lo),
            "a reach against its bound, a choice between two boxes that both enclose the curve: at the bound either",
        ) == Ordering::Greater;
        if reaches_far {
            return self.part_boxes(kept, s0, s1)[k].common(&self.part_box(lo, hi));
        }
        if first == 0 && last == CUT_BOX_PIECES - 1 {
            return self.part_boxes(kept, s0, s1)[k];
        }
        self.piece_boxes(kept, s0, s1, k)[first..=last]
            .iter()
            .fold(Box3::empty(), |b, x| b.union(x))
    }

    /// The box of the curve over the part [t0, t1] of a span: that of the surface over the box of the curve in the
    /// parameter plane.
    fn part_box(&self, t0: f64, t1: f64) -> Box3 {
        self.surface.bounding_box(self.pcurve.bounding_box(t0, t1))
    }

    /// The boxes of `pieces` ([`SurfaceCurve::pieces`]): those of the whole parts kept, at the first and the last the
    /// box of the cut part as `ends` says; on a span without bounds the box of the piece itself.
    ///
    /// # Cost
    /// A lookup per piece and those of the cut parts as `ends` says; on the first ask for a span of the curve in the
    /// parameter plane the boxes of its parts.
    fn boxes_of(&self, pieces: &[Piece], ends: CutEnds) -> Vec<Box3> {
        let last = pieces.len().saturating_sub(1);
        pieces
            .iter()
            .enumerate()
            .map(|(i, p)| match &p.kept {
                Some((kept, s0, s1, k)) if i == 0 || i == last => match ends {
                    CutEnds::Pieces => self.cut_box(kept, (*s0, *s1, *k), p.lo, p.hi),
                    CutEnds::Exact => self.part_boxes(kept, *s0, *s1)[*k].common(&self.part_box(p.lo, p.hi)),
                },
                Some((kept, s0, s1, k)) => self.part_boxes(kept, *s0, *s1)[*k],
                None => self.part_box(p.lo, p.hi),
            })
            .collect()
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
                // A part that ends within the parameter resolution of the start of the piece would leave a sliver;
                // the next part takes it. One that ends within it of the end of the span reaches that end: the end
                // of the span is the end.
                let before = match compare_parameters(end, lo) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                };
                if before && k + 1 < n {
                    continue;
                }
                let reaches = match compare_parameters(end, w1) {
                    Comparison::Within | Comparison::Greater => true,
                    Comparison::Less => false,
                };
                let hi = if reaches || k + 1 == n { w1 } else { end };
                out.push(Piece {
                    lo,
                    hi,
                    kept: kept.as_ref().map(|kept| (Arc::clone(kept), a, b, k)),
                });
                lo = hi;
                if compare_exact(
                    hi,
                    w1,
                    "the end of a piece, the end of the span itself where it reaches it",
                ) == Ordering::Equal
                {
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

    /// The range of t in which the curve in the parameter plane lies in `bounds`, the part of the surface that is
    /// evaluated, within the range in which the curve in the parameter plane is: for a line its exact clip; for every
    /// other curve the widest range about a place of the curve in `bounds` over which its box lies in `bounds`, its
    /// ends found by bisection to the parameter resolution from within. Never wider than where the curve lies in
    /// `bounds`; narrower by up to the resolution at an end, by the overestimate of the box where the curve runs close
    /// along a side, and beyond the core where the curve in the parameter plane is unbounded: a period of a closed
    /// curve (held as a whole where its box over one period lies in `bounds`), the range of the knots of a NURBS.
    /// Empty where nothing is proven: a line that misses `bounds`, and any other curve where neither the middle of its
    /// range nor a bound of a span of it lies in `bounds` (one that meets `bounds` only between them), for which no
    /// place to prove a range from is known.
    ///
    /// # Cost
    /// For a line O(1); otherwise a box of the curve in the parameter plane per step of two bisections, about a
    /// hundred, once per curve.
    fn held_in(&self, bounds: Box2) -> Option<Range> {
        let held = self.pcurve.held_range();
        if let PCurve::Line2(line) = &self.pcurve {
            return bounds
                .clip_line(line.origin(), line.direction())
                .and_then(|on| held.meet_exact(on));
        }
        let inside = |t0: f64, t1: f64| within(self.pcurve.bounding_box(t0, t1), bounds);
        let (mut lo, mut hi) = held.ends();
        if !lo.is_finite() || !hi.is_finite() {
            let core = match (self.pcurve.period(), &self.pcurve) {
                (Some(period), _) => {
                    if inside(0.0, period) {
                        // A closed curve that lies in `bounds` over one period lies there everywhere.
                        return Some(held);
                    }
                    Range::new(0.0, period)
                }
                (None, PCurve::Nurbs2(n)) => {
                    let (a, b) = n.knots().range();
                    Range::new(a, b)
                }
                (None, _) => match self.pcurve.repeat() {
                    Some(step) => Range::new(0.0, step),
                    None => unreachable!("an unbounded curve in a parameter plane repeats or is a line or a NURBS"),
                },
            };
            let core = held.meet_exact(core).unwrap_or(core);
            (lo, hi) = core.ends();
        }
        if inside(lo, hi) {
            return Some(Range::new(lo, hi));
        }
        let middle = (lo + hi) / 2.0;
        let anchor = std::iter::once(middle)
            .chain(self.pcurve.spans(lo, hi))
            .find(|&t| bounds.contains(self.pcurve.eval(t)))?;
        // The widest end from the anchor towards `far` over which the box lies in `bounds`: the box over a longer range
        // holds that over a shorter one, so the bisection keeps a range proven within from the inside.
        let edge = |far: f64| {
            let proven = |t: f64| {
                inside(
                    smaller_exact(anchor, t, "ends of a range"),
                    larger_exact(anchor, t, "ends of a range"),
                )
            };
            if proven(far) {
                return far;
            }
            let (mut near, mut out) = (anchor, far);
            while !same_parameter(near, out) {
                let between = (near + out) / 2.0;
                if proven(between) {
                    near = between;
                } else {
                    out = between;
                }
            }
            near
        };
        Some(Range::new(edge(lo), edge(hi)))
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
        if let Some(period) = self.closes.or(self.pcurve.period()) {
            return Some(period);
        }
        let repeat = self.pcurve.repeat()?;
        let winding = self.pcurve.repeat_shift()?;
        let (pu, pv) = self.surface.periods();
        let whole = |w: f64, period: Option<f64>| {
            let none =
                compare_exact(w, 0.0, "a winding as stored: a closure only up to rounding is none") == Ordering::Equal;
            none || period.is_some_and(|p| {
                let count = periods_between(0.0, w, p);
                compare_exact(count, 0.0, "a count of periods, a whole number") != Ordering::Equal
                    && compare_exact(
                        w,
                        count * p,
                        "a winding as stored: a closure only up to rounding is none",
                    ) == Ordering::Equal
            })
        };
        (whole(winding.x, pu) && whole(winding.y, pv)).then_some(repeat)
    }

    /// That of the curve in the parameter plane: a wound one repeats on a periodic surface.
    fn repeat(&self) -> Option<f64> {
        self.closes.or(self.pcurve.repeat())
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
        let bound = |a: f64, b: f64| UpperBound::new(a) * UpperBound::new(b);
        Some((bound(surface.x, pcurve.x) + bound(surface.y, pcurve.y)).value())
    }

    /// By the chain rule in two variables ([`composed_surface_bounds`]) from the bounds of the curve in the parameter
    /// plane per coordinate ([`PCurveEval::derivative_bounds_to_fourth`]) and those of the surface over the box of that
    /// curve: of the first derivatives ([`SurfaceEval::derivative_bounds`]), of the second ones from their values at
    /// the middle of the box and the bounds of the third ones ([`second_derivative_bounds`]), of the third and the
    /// fourth ones ([`SurfaceEval::higher_derivative_bounds`]). A line in the parameter plane asks for the derivatives
    /// of the surface along its direction only. Empty where the curve in the parameter plane or the surface has no
    /// bounds over the box. A curve on a plane, a cylinder, a cone or a sphere has these bounds too; that the searches
    /// take it by no Taylor pieces is the property of the curve ([`crate::Curve::has_taylor_pieces`]), which those who
    /// build pieces from the bounds ask.
    ///
    /// Decision: the bounds of the surface over the box of the curve in the parameter plane, the region the chain rule
    /// needs, not over its spans: the box of a span of the curve is all the bounds can know of where it runs. Rejected:
    /// the bounds of the curve in space from its own Taylor pieces, which would need the bounds asked for here.
    ///
    /// Decision: a box without width in one direction (a line along u or v) widened in it to the width it has in the
    /// other, to one side only, into the domain and not across a joint ([`Surface::region_about_line`]): the bounds of
    /// the higher derivatives of a surface are asked over a region with a width in both directions (a blend surface
    /// takes the hodographs of its fit over the range of u, which divide by its width), and the bounds over the wider
    /// region hold over the line. The partial derivatives across the line enter the chain rule times a derivative of 0
    /// and fall away; those along it are bounded over a region about as wide as the piece is long, which shrinks with
    /// the piece. Rejected: a width of the parameter resolution, whose hodographs would carry the rounding of the
    /// coefficients divided by it; the widening to both sides, which for a line on a joint (the parameter lines of C4
    /// on the rims of a guided loft) reached across it, made the bounds of the fourth derivatives ∞ and the Taylor
    /// pieces of the line quadratic, whose deviation falls only with the third power of their length.
    fn derivative_bounds_to_fourth(&self, t0: f64, t1: f64) -> Option<[UpperBound; 4]> {
        let inner = self.pcurve.derivative_bounds_to_fourth(t0, t1)?;
        let region = match self.bounds_region(t0, t1) {
            Ok(region) => region,
            // A piece within the parameter resolution in the plane has no region whose bounds would not carry the
            // rounding divided by its width, one without room in the domain none at all: no bounds either way, as
            // for a curve whose piece the surface gives none over.
            Err(NoRegion::Point | NoRegion::BeyondDomain) => return None,
        };
        let first = self.surface.derivative_bounds(region)?;
        let higher = self.surface.higher_derivative_bounds(region)?;
        let middle = region.center();
        let (a, b) = half_widths(region, middle);
        let second = second_derivative_bounds(&self.surface.derivatives(middle.x, middle.y, 2), higher.third, a, b);
        let [uu, uv, vv] = second.map(UpperBound::new);
        let [t0, t1, t2, t3] = higher.third;
        let zero = UpperBound::ZERO;
        let partials = [
            [UpperBound::new(first.y), UpperBound::new(first.x), zero, zero, zero],
            [vv, uv, uu, zero, zero],
            [t0, t1, t2, t3, zero],
            higher.fourth,
        ];
        Some(composed_surface_bounds(partials, inner))
    }

    /// The part of [t0, t1] in which the curve is defined: where the curve in the parameter plane is defined and lies
    /// in the domain of the surface. The curve is defined over one interval over which its surface is (the curve on a
    /// blend surface ends with the chunks of its fit, the curve on a sphere at its pole); an end of that interval inside
    /// the request is where the curve in the parameter plane leaves the domain of the surface, found by bisection to
    /// the parameter resolution, and its reason is the limit of the surface at the side it leaves across. A request
    /// wholly beyond that interval has an empty range, with that limit at both ends.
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
        let Some(range) = d.range else {
            return d;
        };
        let (from, to) = range.ends();
        assert!(
            is_finite_range(from, to),
            "the domain of a curve on a surface is asked over a finite range, got [{from}, {to}]",
        );
        let on = self.surface.domain(self.pcurve.bounding_box(from, to));
        if on.limits.iter().all(Option::is_none) {
            return d;
        }
        // The side of the domain of the surface that the curve in the parameter plane lies beyond at t, if any.
        let beyond = |t: f64| {
            let p = self.pcurve.eval(t);
            let r = on.range;
            SurfaceSide::ALL.into_iter().find(|&side| {
                // Exact: the bisection below finds the end to the parameter resolution from the inside, so that the
                // domain never reaches beyond the side; a tolerance here would move its end out by the resolution
                // (beyond the apex of a cone, onto the other nappe).
                let beyond = |a: f64, b: f64| {
                    compare_exact(
                        a,
                        b,
                        "a point against a side of the domain, the end the bisection approaches",
                    ) == Ordering::Less
                };
                on.limit(side).is_some()
                    && match side {
                        SurfaceSide::UMin => beyond(p.x, r.min.x),
                        SurfaceSide::UMax => beyond(r.max.x, p.x),
                        SurfaceSide::VMin => beyond(p.y, r.min.y),
                        SurfaceSide::VMax => beyond(r.max.y, p.y),
                    }
            })
        };
        let middle = (from + to) / 2.0;
        let anchor = std::iter::once(middle)
            .chain(self.pcurve.spans(from, to))
            .find(|&t| beyond(t).is_none());
        let Some(anchor) = anchor else {
            let side =
                beyond(middle).expect("a place where the curve is not defined lies beyond a side of the surface");
            return CurveDomain {
                range: None,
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
        let (t0, start) = if beyond(from).is_some() {
            edge(from, anchor)
        } else {
            (from, d.start)
        };
        let (t1, end) = if beyond(to).is_some() {
            edge(to, anchor)
        } else {
            (to, d.end)
        };
        CurveDomain {
            range: Some(Range::new(t0, t1)),
            start,
            end,
        }
    }

    /// The union of the boxes of the spans, each that of the surface over a part of the curve in the parameter plane:
    /// the kept boxes of the whole parts (see [`SurfaceCurve`]), at the ends the kept box of the part cut by the box of
    /// the surface over the cut piece; over a range that is not finite or has no width the box of the surface over the
    /// box of the curve in the parameter plane. Conservative.
    ///
    /// Decision: from the kept boxes of the parts, not the box of the surface over the whole range. That box was a pass
    /// over the patches of a blend surface over the whole range per call, and the boxes of the contact curves of a
    /// round, asked over their whole range by the crossings with the boundary of a face and by the sewing, were a fifth
    /// of the time of a round over the tangent chains of a hollow torus. The union is no larger, each box holding the
    /// surface over a part of the region only; what remains per call are the boxes of the surface over the two cut
    /// pieces at the ends. Rejected: the ends as [`CurveEval::span_boxes`] takes them, from the kept boxes of the pieces
    /// of the cut parts, which reach beyond the range by up to a piece at each end: a box of a range is compared as a
    /// whole with others (a curve with the edges of a face), and that round failed 18 more solves of 2184.
    ///
    /// # Cost
    /// The pieces ([`SurfaceCurve::pieces`]), a lookup and a union per span and the boxes of the surface over the
    /// cut pieces at the ends.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box3 {
        if !is_finite_range(t0, t1)
            || compare_exact(
                t0,
                t1,
                "the ends of a range as given: only one of no width has no pieces",
            ) == Ordering::Equal
        {
            return self.part_box(t0, t1);
        }
        self.boxes_of(&self.pieces(t0, t1), CutEnds::Exact)
            .iter()
            .fold(Box3::empty(), |b, x| b.union(x))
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

    /// The spans with the boxes of the parts of the natural spans, kept (see [`SurfaceCurve`]); the box of a span cut
    /// by the range the union of the kept boxes of the pieces of its part that it meets ([`SurfaceCurve::cut_box`]); on
    /// a span without bounds the box of the span itself.
    ///
    /// Decision: the ends narrowed, not the box of the whole part alone, as [`CurveEval::span_boxes`] would allow. A
    /// range that cuts a small piece from a long span (a quarter of a circle in the parameter plane, a short edge on it)
    /// took the box of the whole quarter, which came near curves the piece never comes near: the intersections in the
    /// booleans of crossing cylinders scanned spans they had left out and solved more.
    ///
    /// # Cost
    /// The pieces ([`SurfaceCurve::pieces`]) and a lookup per span, two more for the cut parts at the ends; on the
    /// first ask for a span of the curve in the parameter plane the boxes of its parts, and on the first cut of a part
    /// those of its pieces.
    fn span_boxes(&self, t0: f64, t1: f64) -> (Vec<f64>, Vec<Box3>) {
        let pieces = self.pieces(t0, t1);
        let mut spans = Vec::with_capacity(pieces.len() + 1);
        spans.push(t0);
        spans.extend(pieces.iter().map(|p| p.hi));
        (spans, self.boxes_of(&pieces, CutEnds::Pieces))
    }

    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        self.quadrature_length(t0, t1)
    }

    /// The same curve in the parameter plane on the transformed surface.
    fn transformed(&self, t: &Transform) -> Curve {
        Curve::Surface(Arc::new(SurfaceCurve {
            closes: self.closes,
            ..SurfaceCurve::new(self.surface.transformed(t), self.pcurve.clone())
        }))
    }

    /// That of the curve in the parameter plane, cut where it leaves the part of the surface that is evaluated
    /// ([`crate::Surface::held_at_ends`]): a line in the parameter plane exactly, every other curve where its boxes
    /// prove it within that part ([`SurfaceCurve::held_in`]), empty where they prove nothing. Kept with the curve.
    fn held_range(&self) -> Option<Range> {
        *self.held.get_or_build(|| {
            let bounds = self.surface.held_at_ends(Box2::unbounded());
            let unbounded = [bounds.min.x, bounds.min.y, bounds.max.x, bounds.max.y]
                .iter()
                .all(|c| !c.is_finite());
            if unbounded {
                // A surface evaluated everywhere: the curve is held where the curve in the parameter plane is.
                return Some(self.pcurve.held_range());
            }
            self.held_in(bounds)
        })
    }

    /// The curve in the parameter plane is evaluated at `t` and its place lies in the part of the surface that is
    /// evaluated ([`crate::Surface::held_at_ends`]), each coordinate up to the parameter resolution: exact at the
    /// point, where the held range is proven over boxes.
    fn evaluated_at(&self, t: f64) -> bool {
        if self.pcurve.held_range().holds(t) != Placement::Within {
            return false;
        }
        let bounds = self.surface.held_at_ends(Box2::unbounded());
        if bounds.is_empty() {
            return false;
        }
        let p = self.pcurve.eval(t);
        let within = |lo: f64, hi: f64, x: f64| Range::new(lo, hi).holds(x) == Placement::Within;
        within(bounds.min.x, bounds.max.x, p.x) && within(bounds.min.y, bounds.max.y, p.y)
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
        check_curve_bounds, check_curve_derivative_bound, check_curve_derivative_box, check_curve_derivatives,
        check_curve_transform, motion,
    };
    use crate::{Circle2, Cone, Cylinder, Frame, Frame2, KnotVector, Line2, NurbsCurve2, Plane, Sphere, Torus};

    fn helix() -> SurfaceCurve {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.6, 0.8)));
        SurfaceCurve::new(Surface::Cylinder(Cylinder::new(frame, 2.0)), line)
    }

    /// Four curves in the parameter plane about (1, 0): a cubic spline, a circle, a line along u and one along v; each
    /// runs over [0.1, 0.9] within v ∈ [−0.6, 0.7], inside the domain of a sphere and of a cone of radius 2.
    fn pcurves() -> [PCurve; 4] {
        let knots = std::sync::Arc::new(
            KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"),
        );
        let points = vec![
            Vec2::new(0.1, -0.5),
            Vec2::new(0.8, 0.2),
            Vec2::new(1.5, -0.3),
            Vec2::new(2.2, 0.4),
        ];
        [
            PCurve::Nurbs2(std::sync::Arc::new(
                NurbsCurve2::new(knots, points, Vec::new()).expect("a cubic"),
            )),
            PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, 0.2), Vec2::X, Vec2::Y), 0.5)),
            PCurve::Line2(Line2::new(Vec2::new(0.3, 0.4), Vec2::new(1.0, 0.0))),
            PCurve::Line2(Line2::new(Vec2::new(0.3, -0.6), Vec2::new(0.0, 1.0))),
        ]
    }

    #[test]
    fn the_bounds_of_the_higher_derivatives_hold_by_the_chain_rule_on_every_analytic_surface() {
        use crate::test_support::check_curve_bounds_to_fourth;
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let surfaces = [
            Surface::Plane(Plane::new(frame)),
            Surface::Cylinder(Cylinder::new(frame, 2.0)),
            Surface::Cone(Cone::new(frame, 2.0, 0.4)),
            Surface::Sphere(Sphere::new(frame, 2.0)),
            Surface::Torus(Torus::new(frame, 3.0, 1.0)),
        ];
        for surface in &surfaces {
            for pcurve in pcurves() {
                let line = matches!(pcurve, PCurve::Line2(_));
                let c = SurfaceCurve::new(surface.clone(), pcurve);
                for (t0, t1) in [(0.1, 0.9), (0.4, 0.45)] {
                    check_curve_bounds_to_fourth(&c, t0, t1);
                }
                // A piece of a line within the parameter resolution in the plane, whose box is a point, has no region
                // about it ([`NoRegion::Point`]) and no bounds.
                if line {
                    assert_eq!(c.derivative_bounds_to_fourth(0.4, 0.4), None, "{c}");
                }
            }
        }
    }

    #[test]
    fn the_bounds_of_a_curve_hold_at_the_pole_of_a_sphere_and_the_apex_of_a_cone_and_are_none_beyond_the_domain() {
        use crate::test_support::check_curve_bounds_to_fourth;
        use std::f64::consts::FRAC_PI_2;
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let line = |origin: Vec2, direction: Vec2| PCurve::Line2(Line2::new(origin, direction));
        // On the sphere a meridian up to the pole and a circle of latitude just below it.
        let sphere = Surface::Sphere(Sphere::new(frame, 2.0));
        let meridian = SurfaceCurve::new(
            sphere.clone(),
            line(Vec2::new(0.3, FRAC_PI_2 - 1.0), Vec2::new(0.0, 1.0)),
        );
        check_curve_bounds_to_fourth(&meridian, 0.5, 1.0);
        let below = SurfaceCurve::new(sphere, line(Vec2::new(0.0, FRAC_PI_2 - 0.01), Vec2::new(1.0, 0.0)));
        check_curve_bounds_to_fourth(&below, 0.2, 1.4);
        // On the cone a generator up to the apex and a circle just above it.
        let cone = Cone::new(frame, 2.0, 0.4);
        let apex = cone.apex_v();
        let cone = Surface::Cone(cone);
        let generator = SurfaceCurve::new(cone.clone(), line(Vec2::new(0.3, apex + 1.0), Vec2::new(0.0, -1.0)));
        check_curve_bounds_to_fourth(&generator, 0.0, 1.0);
        let above = SurfaceCurve::new(cone.clone(), line(Vec2::new(0.0, apex + 0.01), Vec2::new(1.0, 0.0)));
        check_curve_bounds_to_fourth(&above, 0.2, 1.4);
        // A circle beyond the apex lies outside the domain: no region about it ([`NoRegion::BeyondDomain`]), no
        // bounds.
        let beyond = SurfaceCurve::new(cone, line(Vec2::new(0.0, apex - 1.0), Vec2::new(1.0, 0.0)));
        assert_eq!(beyond.bounds_region(0.2, 1.4), Err(NoRegion::BeyondDomain));
        assert_eq!(beyond.derivative_bounds_to_fourth(0.2, 1.4), None);
        assert!(!Curve::Surface(Arc::new(beyond)).has_taylor_pieces(0.2, 1.4));
        // A piece within the parameter resolution in the plane: a point ([`NoRegion::Point`]).
        assert_eq!(above.bounds_region(0.4, 0.4), Err(NoRegion::Point));
    }

    #[test]
    fn only_a_curve_on_a_surface_with_taylor_patches_takes_taylor_pieces() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let without = [
            Surface::Plane(Plane::new(frame)),
            Surface::Cylinder(Cylinder::new(frame, 2.0)),
            Surface::Cone(Cone::new(frame, 2.0, 0.4)),
            Surface::Sphere(Sphere::new(frame, 2.0)),
        ];
        for surface in without {
            for pcurve in pcurves() {
                let c = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), pcurve)));
                // The bounds are there, the pieces are not: the property decides, not the bounds.
                assert!(!c.has_taylor_pieces(0.1, 0.9), "{c}");
                assert!(c.derivative_bounds_to_fourth(0.1, 0.9).is_some(), "{c}");
                assert!(c.approximate(0.1, 0.9).is_none(), "{c}");
            }
        }
        assert!(!Curve::Surface(Arc::new(helix())).has_taylor_pieces(0.0, 1.0));
        let torus = Surface::Torus(Torus::new(frame, 3.0, 1.0));
        for pcurve in pcurves() {
            let on = SurfaceCurve::new(torus.clone(), pcurve);
            let c = Curve::Surface(Arc::new(on.clone()));
            assert!(c.has_taylor_pieces(0.1, 0.9), "{c}");
            for (t0, t1) in [(0.1, 0.9), (0.4, 0.45)] {
                // The Taylor piece of the curve holds it within its deviation.
                let piece = c.approximate(t0, t1).expect("a piece");
                for i in 0..=16 {
                    let t = t0 + (t1 - t0) * f64::from(i) / 16.0;
                    let gap = piece.segment.value(t).dist(on.eval(t));
                    assert!(
                        gap <= piece.deviation + 1e-12,
                        "{on} at {t}: {gap} beyond {}",
                        piece.deviation
                    );
                }
            }
        }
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
            (0.5, 0.5001),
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

    /// The box of the surface over the pieces of the division of the span [s0, s1] of [`winding`] that `[lo, hi]`
    /// meets, computed piece by piece: the general case of the box of a cut part, the box of the whole span where it
    /// meets every piece; where the pieces met reach more than [`CUT_BOX_REACH`] times as far, the box of the whole
    /// span cut by that of the cut piece.
    fn pieces_met(c: &SurfaceCurve, (s0, s1): (f64, f64), lo: f64, hi: f64) -> Box3 {
        let bound = |j: usize| part_bound(s0, s1, CUT_BOX_PIECES, j);
        let met: Vec<usize> = (0..CUT_BOX_PIECES)
            .filter(|&j| bound(j + 1) > lo && bound(j) < hi)
            .collect();
        let (first, last) = (met[0], met[met.len() - 1]);
        if bound(last + 1) - bound(first) > CUT_BOX_REACH * (hi - lo) {
            return c.part_box(s0, s1).common(&c.part_box(lo, hi));
        }
        if met.len() == CUT_BOX_PIECES {
            return c.part_box(s0, s1);
        }
        met.iter()
            .map(|&j| c.part_box(bound(j), bound(j + 1)))
            .fold(Box3::empty(), |b, x| b.union(&x))
    }

    #[test]
    fn the_kept_boxes_of_the_spans_are_those_of_each_span_or_of_the_pieces_of_the_cut_span_at_the_ends() {
        // The boxes kept per span against the box of the surface over each span by itself, the general case: the same
        // inside the range; at its ends the union of the boxes of the pieces of the whole span that the cut span meets,
        // which holds the curve over it and is no larger than the box of the whole span. The spans are those of
        // `spans`; asked again, from a clone and from another range, the same.
        let c = winding();
        for (t0, t1) in ranges() {
            let (spans, kept) = c.span_boxes(t0, t1);
            assert_eq!(spans, c.spans(t0, t1));
            assert_eq!(kept.len() + 1, spans.len());
            let last = kept.len() - 1;
            for (i, (w, b)) in spans.windows(2).zip(&kept).enumerate() {
                let own = c.part_box(w[0], w[1]);
                let whole = c.span_at(w[0] + (w[1] - w[0]) / 2.0);
                if i == 0 || i == last {
                    assert_eq!(*b, pieces_met(&c, whole, w[0], w[1]), "{w:?} over [{t0}, {t1}]");
                    assert_eq!(b.union(&c.part_box(whole.0, whole.1)), c.part_box(whole.0, whole.1));
                } else {
                    assert_eq!(*b, own, "{w:?} over [{t0}, {t1}]");
                }
                for k in 0..=8 {
                    let t = w[0] + (w[1] - w[0]) * f64::from(k) / 8.0;
                    assert!(b.expanded(1e-12).contains(c.eval(t)), "{t} beyond the box of {w:?}");
                }
            }
            assert_eq!(c.span_boxes(t0, t1), (spans.clone(), kept.clone()));
            assert_eq!(c.clone().span_boxes(t0, t1), (spans, kept));
        }
    }

    #[test]
    fn the_box_of_a_range_is_the_union_of_the_boxes_of_its_spans() {
        // The general case, the union of the kept boxes inside and the boxes of the whole spans cut by those of the cut
        // ones at the ends, against the special cases of a range without width and of a range without end, which take
        // the box of the surface over the box of the curve in the parameter plane. Over a range of whole parts the
        // union is no larger than that box over the range, which it replaces.
        let c = winding();
        for (t0, t1) in ranges() {
            let (spans, kept) = c.span_boxes(t0, t1);
            let last = kept.len() - 1;
            let union = spans
                .windows(2)
                .zip(&kept)
                .enumerate()
                .fold(Box3::empty(), |b, (i, (w, x))| {
                    let (s0, s1) = c.span_at(w[0] + (w[1] - w[0]) / 2.0);
                    let end = c.part_box(s0, s1).common(&c.part_box(w[0], w[1]));
                    b.union(if i == 0 || i == last { &end } else { x })
                });
            assert_eq!(c.bounding_box(t0, t1), union, "[{t0}, {t1}]");
            check_curve_bounds(&c, t0, t1);
        }
        for (t0, t1) in [(0.0, 3.0), (1.0, 2.0)] {
            let over_region = c.part_box(t0, t1);
            assert_eq!(over_region.union(&c.bounding_box(t0, t1)), over_region, "[{t0}, {t1}]");
        }
        assert_eq!(c.bounding_box(1.5, 1.5), c.part_box(1.5, 1.5));
        let h = helix();
        assert_eq!(h.bounding_box(0.0, f64::INFINITY), h.part_box(0.0, f64::INFINITY));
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
    fn the_derivative_box_from_the_tangent_cone_and_the_bound_holds_the_derivatives() {
        // The default of a type without a closed form: the directions of its tangent cone times the speeds up to its
        // bound, which holds the origin.
        let h = helix();
        for (t0, t1) in [(-1.0, 4.0), (0.2, 0.9), (2.0, 2.0)] {
            check_curve_derivative_box(&h, t0, t1);
            assert!(h.derivative_box(t0, t1).contains(Vec3::ZERO));
        }
        let w = winding();
        for (t0, t1) in ranges() {
            check_curve_derivative_box(&w, t0, t1);
        }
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
    fn a_closing_curve_answers_with_its_period_where_the_curve_in_the_parameter_plane_has_none() {
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0)));
        let surface = down_a_cone(1.0).surface().clone();
        let open = SurfaceCurve::new(surface.clone(), line.clone());
        assert_eq!(open.period(), None);
        assert_eq!(open.repeat(), None);
        let closing = SurfaceCurve::closing(surface, line, 2.5);
        assert_eq!(closing.period(), Some(2.5));
        assert_eq!(closing.repeat(), Some(2.5));
        assert_eq!(closing.eval(0.25), open.eval(0.25));
    }

    #[test]
    #[should_panic(expected = "a period is positive")]
    fn a_closing_curve_needs_a_positive_period() {
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0)));
        SurfaceCurve::closing(down_a_cone(1.0).surface().clone(), line, 0.0);
    }

    #[test]
    fn a_curve_on_a_surface_ends_where_its_surface_ends() {
        let down = down_a_cone(1.0);
        let d = down.domain(0.0, 10.0);
        let (t0, t1) = d.range.expect("the curve starts in the request").ends();
        assert_eq!((t0, d.start), (0.0, None));
        assert!(same_parameter(t1, 5.0), "the apex at t = 5, got {t1}");
        assert!(t1 <= 5.0, "the end lies where the surface is, got {t1}");
        assert_eq!(d.end, Some(crate::DomainLimit::Pole));
        // The other way round, the start ends at the apex.
        let up = down_a_cone(-1.0);
        let d = up.domain(-10.0, 0.0);
        let (t0, t1) = d.range.expect("the curve ends in the request").ends();
        assert!(same_parameter(t0, -5.0) && t0 >= -5.0, "{t0}");
        assert_eq!((d.start, t1, d.end), (Some(crate::DomainLimit::Pole), 0.0, None));
        // Wholly beyond the apex: nothing of the request, with the limit of the surface at both ends.
        let d = down.domain(6.0, 10.0);
        assert_eq!(d.range, None);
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

    /// A cubic on a plane that brakes hard at both ends and folds beyond them, over the knots [0, 1].
    fn folding_at_both_ends() -> SurfaceCurve {
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("one span");
        let points = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(0.1, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(2.1, 0.0),
        ];
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        SurfaceCurve::new(
            Surface::Plane(Plane::new(frame)),
            PCurve::Nurbs2(Arc::new(
                NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("regular in its range"),
            )),
        )
    }

    #[test]
    fn a_request_beyond_the_curve_in_the_parameter_plane_holds_nothing() {
        let curve = folding_at_both_ends();
        let d = curve.domain(5.0, 6.0);
        assert_eq!(d, curve.pcurve().domain(5.0, 6.0));
        assert_eq!((d.range, d.end), (None, Some(crate::DomainLimit::Folds)));
    }

    #[test]
    #[should_panic(expected = "finite range")]
    fn the_domain_of_a_curve_on_a_surface_is_asked_over_a_finite_range() {
        down_a_cone(1.0).domain(0.0, f64::INFINITY);
    }
    #[test]
    fn the_held_range_of_each_type_of_curve_is_where_it_is_evaluated() {
        // The closed forms in space and in the parameter plane are evaluated everywhere.
        let unbounded = Range::new(f64::NEG_INFINITY, f64::INFINITY);
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let in_space = [
            Curve::Line(crate::Line::new(Vec3::ZERO, Vec3::X)),
            Curve::Circle(crate::Circle::new(frame, 2.0)),
            Curve::Ellipse(crate::Ellipse::new(frame, 3.0, 2.0)),
            Curve::Surface(Arc::new(helix())),
        ];
        for c in &in_space {
            assert_eq!(c.held_range(), Some(unbounded), "{c}");
            assert!(c.evaluated_at(-1e9) && c.evaluated_at(1e9), "{c}");
        }
        let in_plane = [
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 1.0)),
            PCurve::Ellipse2(crate::Ellipse2::new(
                Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y),
                2.0,
                1.0,
            )),
        ];
        for c in &in_plane {
            assert_eq!(c.held_range(), unbounded, "{c:?}");
        }
        // A curve on a surface is held where its curve in the parameter plane is: the data of a line along u over
        // [0, 5], bounded at both ends.
        let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(k as f64, 0.5));
        let data = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[points], None)
            .expect("regular")
            .bounded([crate::DomainLimit::EndOfData; 2]);
        let on = SurfaceCurve::new(Surface::Plane(Plane::new(frame)), PCurve::Nurbs2(Arc::new(data)));
        assert_eq!(
            Curve::Surface(Arc::new(on.clone())).held_range(),
            Some(Range::new(0.0, 5.0))
        );
        // Within it every point evaluates, its ends included; the data in space answer at a point as their range does.
        let _ = (on.eval(0.0), on.eval(5.0));
        let in_space = Curve::Nurbs(Arc::new(
            crate::NurbsCurve::from_c2_quintics(
                &[0.0, 5.0],
                &[std::array::from_fn(|k| Vec3::new(k as f64, 0.5, 0.0))],
                None,
            )
            .expect("regular")
            .bounded([crate::DomainLimit::EndOfData; 2]),
        ));
        assert!(in_space.evaluated_at(0.0) && in_space.evaluated_at(5.0));
        assert!(!in_space.evaluated_at(5.0 + BEYOND_THE_DATA) && !in_space.evaluated_at(-BEYOND_THE_DATA));
    }
    /// The round of radius 2 of the edge along x at the top of the front y = 0 and the top z = 10 of a box, with data
    /// over u = x in [0, 10] alone, where they end: beyond them it is not evaluated.
    fn round_with_data_over_ten() -> Surface {
        Surface::Blend(Arc::new(crate::test_support::blend_fixtures::box_round()))
    }

    /// The line of constant v in the middle of the round of [`round_with_data_over_ten`], as the round gives it.
    fn line_along_the_round() -> Curve {
        round_with_data_over_ten()
            .parameter_line(crate::ParameterAxis::U, 0.0)
            .expect("a line along u")
    }

    /// How many places of [`line_along_the_round`] within its held range the test evaluates, its ends included.
    const PLACES_ALONG_THE_ROUND: usize = 16;

    /// How far beyond the held range of [`line_along_the_round`] it is evaluated: far beyond the parameter resolution.
    const BEYOND_THE_DATA: f64 = 1e-6;

    #[test]
    fn a_line_of_a_surface_is_held_where_the_surface_is() {
        // A line in the parameter plane is evaluated everywhere, the round only over its data: the line along u on it
        // is held at the ends of the data, and every place within evaluates. An extrusion of it holds there as well.
        let Surface::Blend(round) = round_with_data_over_ten() else {
            unreachable!("a blend surface")
        };
        let (lo, hi) = round.data_range();
        let line = line_along_the_round();
        let held = line.held_range().expect("held on the round");
        assert!(
            same_parameter(held.lo(), lo) && same_parameter(held.hi(), hi),
            "{held:?} against {:?}",
            (lo, hi)
        );
        for k in 0..=PLACES_ALONG_THE_ROUND {
            let _ = line.derivatives(part_bound(held.lo(), held.hi(), PLACES_ALONG_THE_ROUND, k), 2);
        }
        let extrusion = Surface::Extrusion(Arc::new(crate::ExtrusionSurface::new(line, Vec3::Y)));
        let box_held = extrusion.held_at_ends(Box2::unbounded());
        assert!(
            same_parameter(box_held.min.x, lo) && same_parameter(box_held.max.x, hi),
            "{box_held:?}"
        );
    }

    /// A curve on the round of [`round_with_data_over_ten`] up to the end of its data at u = 10, in the parameter plane
    /// one quintic piece over t in [0, 10] whose u reaches 10 at its second control point and stays there: it runs
    /// along the end of the data, so the boxes of its pieces reach that end long before the curve does.
    fn curve_along_the_end_of_the_round() -> SurfaceCurve {
        const U: [f64; 6] = [0.0, 10.0, 10.0, 10.0, 10.0, 10.0];
        let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(U[k], 0.3 + 0.1 * k as f64));
        let data = NurbsCurve2::from_c2_quintics(&[0.0, 10.0], &[points], None)
            .expect("regular")
            .bounded([crate::DomainLimit::EndOfData; 2]);
        SurfaceCurve::new(round_with_data_over_ten(), PCurve::Nurbs2(Arc::new(data)))
    }

    #[test]
    fn a_curve_on_a_surface_is_evaluated_up_to_an_end_its_held_range_stops_short_of() {
        // The general case against its special one: the held range, proven over boxes, stops short of the end t = 10
        // by more than the parameter resolution, but at the point the curve is evaluated there, and it evaluates.
        // Beyond the end of the data it is not.
        let on = curve_along_the_end_of_the_round();
        let held = on.held_range().expect("held on the round");
        assert_eq!(held.holds(10.0), Placement::Beyond, "{held:?}");
        assert!(on.evaluated_at(held.middle()));
        assert!(on.evaluated_at(10.0));
        let _ = on.eval(10.0);
        assert!(!on.evaluated_at(10.0 + BEYOND_THE_DATA));
        // A line of the surface: the held range is exact, and the point answers as it does.
        let line = line_along_the_round();
        let held = line.held_range().expect("held on the round");
        for t in [held.lo(), held.middle(), held.hi()] {
            assert!(line.evaluated_at(t), "at {t}");
        }
        assert!(!line.evaluated_at(held.hi() + BEYOND_THE_DATA));
    }

    #[test]
    fn a_curve_on_a_surface_that_meets_its_held_part_only_between_the_places_it_is_asked_at_is_held_nowhere() {
        // On the round of [`round_with_data_over_ten`] a quintic in the parameter plane that starts, passes its middle
        // and ends at u = 12, beyond the data, and dips to u = 7.9 at t = 2 between them: no place to prove a range
        // from, so its held range is empty, the conservative answer, and no abort. At the point it answers exactly.
        // A line of the parameter plane beyond the data is held nowhere either.
        const U: [f64; 6] = [12.0, 2.0, 12.0, 12.0, 12.0, 12.0];
        let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(U[k], 0.1 * k as f64));
        let data = NurbsCurve2::from_c2_quintics(&[0.0, 10.0], &[points], None)
            .expect("regular")
            .bounded([crate::DomainLimit::EndOfData; 2]);
        let dipping = SurfaceCurve::new(round_with_data_over_ten(), PCurve::Nurbs2(Arc::new(data)));
        assert_eq!(dipping.held_range(), None);
        assert!(dipping.evaluated_at(2.0));
        assert!(!dipping.evaluated_at(5.0));
        let beyond = SurfaceCurve::new(
            round_with_data_over_ten(),
            PCurve::Line2(Line2::new(Vec2::new(12.0, 0.0), Vec2::Y)),
        );
        assert_eq!(beyond.held_range(), None);
        // A surface on such a curve is held nowhere.
        let extrusion = Surface::Extrusion(Arc::new(crate::ExtrusionSurface::new(
            Curve::Surface(Arc::new(beyond)),
            Vec3::Z,
        )));
        assert!(extrusion.held_at_ends(Box2::unbounded()).is_empty());
    }

    #[test]
    fn the_domain_of_a_curve_on_a_blend_about_an_end_of_its_data_within_the_resolution_is_that_end() {
        // A request of twice the parameter resolution about the ends of the data of the curve in the parameter plane:
        // its part within the knots is a sliver, the rest lies beyond the bounded end. The box of that part is the end
        // of the curve (it had no piece, and the empty box grown by the resolution had a side NaN), and the domain of
        // the curve holds the end.
        let on = curve_along_the_end_of_the_round();
        for end in [0.0, 10.0] {
            let reach = pm_numerics::parameter_resolution_at(end);
            let b = on.pcurve.bounding_box(end - reach, end + reach);
            assert!(!b.is_empty() && b.contains(on.pcurve.eval(end)), "about {end}: {b:?}");
            let d = on.domain(end - reach, end + reach);
            let range = d.range.expect("the end is held");
            assert_eq!(range.holds(end), Placement::Within, "about {end}: {d:?}");
        }
    }

    #[test]
    #[should_panic(expected = "a blend surface is evaluated within its data")]
    fn a_line_of_a_surface_beyond_its_held_range_is_a_violated_precondition() {
        let line = line_along_the_round();
        let held = line.held_range().expect("held on the round");
        let _ = line.eval(held.hi() + BEYOND_THE_DATA);
    }
}
