//! The course of the edge of a blend surface ([`Course`]): its curve as built, and beyond an end of the data of that
//! curve the pieces that continue it ([`Continuation`]), read as one curve by the cross sections. The pieces belong to
//! the data of the surface like the chunks of its fit: they follow from the definition alone, each from the one before
//! it up to an end the definition fixes, whoever asked how far before.

use std::cmp::Ordering;
use std::fmt;
use std::sync::Arc;

use pm_cache::ChainCache;
use pm_numerics::{Comparison, Placement, Range, SolveError, Vec3, compare_exact, compare_parameters};

use super::BlendSurface;
use crate::curve::{Continuation, Curve, CurveContinuation};
use crate::derivatives::{CurveDerivatives, MAX_DERIVATIVE_ORDER};
use crate::domain::{CurveDomain, DomainLimit};
use crate::eval::CurveEval;

/// A piece of the course beyond an end of the data of the edge, or why the course ends there.
type Piece = Result<Arc<CurveContinuation>, DomainLimit>;

/// What continues the edge of a blend surface beyond the ends of its data: the continuation its creator gave, with the
/// pieces asked of it so far per end (0 before, 1 beyond).
///
/// Invariant: the first piece at an end reaches from the end of the data of the edge, every further one from the end
/// of the piece before it, to the first end the definition fixes beyond that by more than the parameter resolution
/// ([`Course::stop_after`]); an error ends the chain with the reason why the edge does not reach that end. So every
/// piece follows from the definition alone. Established by [`Course::piece`], which builds the pieces in order.
///
/// # Cost
/// A pointer to the continuation and two chains; per piece its curves (about 0.3 KB per node of their data).
pub(super) struct EdgeBeyond {
    continuation: Arc<dyn Continuation>,
    pieces: [ChainCache<Piece>; 2],
}

impl fmt::Debug for EdgeBeyond {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("EdgeBeyond")
            .field("continuation", &self.continuation)
            .finish_non_exhaustive()
    }
}

impl EdgeBeyond {
    /// The pieces of `continuation`, none asked yet.
    pub(super) fn new(continuation: Arc<dyn Continuation>) -> EdgeBeyond {
        EdgeBeyond {
            continuation,
            pieces: [ChainCache::new(), ChainCache::new()],
        }
    }
}

/// The edge of a blend surface as the cross sections read it: the curve as built within the data of its curve, the
/// pieces of its continuation beyond them.
///
/// Invariant: the pieces join the curve and each other C2 at the ends of the data (each starts with the 2-jet of
/// what it continues), over the parameter of the edge. Established by the continuation ([`Continuation`]).
pub(super) struct Course<'s> {
    surface: &'s BlendSurface,
}

/// Where the course holds a parameter: on the edge, on a piece beyond its data, or nowhere with the reason.
enum Holder<'s> {
    Edge,
    Piece(&'s Curve),
    Ends(DomainLimit),
}

/// The parts of a request over the course, each with its curve, and the reasons where the course ends before the
/// start or the end of the request.
type Parts<'s> = (Vec<(f64, f64, &'s Curve)>, Option<DomainLimit>, Option<DomainLimit>);

impl<'s> Course<'s> {
    /// The course of the edge of `surface`.
    pub(super) fn of(surface: &'s BlendSurface) -> Course<'s> {
        Course { surface }
    }

    fn edge(&self) -> &'s Curve {
        &self.surface.edge
    }

    /// The first end the definition fixes at `end` beyond `from` by more than the parameter resolution: the end of
    /// [t0, t1] there, then the outer ends of the chunks ([`BlendSurface::chunk_end`]).
    fn stop_after(&self, end: usize, from: f64) -> f64 {
        let outwards = if end == 0 {
            Comparison::Less
        } else {
            Comparison::Greater
        };
        let ahead = end == 1;
        for k in 0.. {
            let at = if k == 0 {
                if ahead { self.surface.t1 } else { self.surface.t0 }
            } else {
                self.surface.chunk_end(ahead, k)
            };
            if compare_parameters(at, from) == outwards {
                return at;
            }
        }
        unreachable!("the ends of the chunks grow without bound")
    }

    /// Piece j at `end`, built with every piece before it if they are not yet. Empty past a piece that failed.
    ///
    /// # Cost
    /// O(1) if built; otherwise the continuation of each missing piece.
    fn piece(&self, beyond: &'s EdgeBeyond, end: usize, j: usize) -> Option<&'s Piece> {
        let data = self.edge().domain(f64::NEG_INFINITY, f64::INFINITY).range;
        beyond.pieces[end].get(j, |previous| {
            let (from, at) = match previous {
                None => {
                    let r = data.expect("an edge with data beyond which it is continued");
                    (None, if end == 0 { r.lo() } else { r.hi() })
                }
                Some(Ok(piece)) => {
                    let r = piece
                        .curve
                        .domain(f64::NEG_INFINITY, f64::INFINITY)
                        .range
                        .expect("a piece has a domain");
                    (Some(piece.as_ref()), if end == 0 { r.lo() } else { r.hi() })
                }
                // The chain ended with the reason: no piece after it.
                Some(Err(_)) => return None,
            };
            let target = self.stop_after(end, at);
            Some(beyond.continuation.beyond(from, end, target).map(Arc::new))
        })
    }

    /// The continuation where the data of the edge end at `limit` and one is given.
    fn continued_at(&self, limit: Option<DomainLimit>) -> Option<&'s EdgeBeyond> {
        self.surface
            .beyond
            .as_deref()
            .filter(|_| limit == Some(DomainLimit::EndOfData))
    }

    /// What holds `t`.
    fn holder(&self, t: f64) -> Holder<'s> {
        if self.surface.beyond.is_none() {
            return Holder::Edge;
        }
        let data = self.edge().domain(f64::NEG_INFINITY, f64::INFINITY);
        let Some(range) = data.range else {
            return Holder::Edge;
        };
        let end = match range.holds(t) {
            Placement::Within => return Holder::Edge,
            Placement::Before => 0,
            Placement::Beyond => 1,
        };
        let limit = if end == 0 { data.start } else { data.end };
        let Some(beyond) = self.continued_at(limit) else {
            return Holder::Ends(limit.expect("a curve that ends before a parameter names the reason"));
        };
        for j in 0.. {
            match self.piece(beyond, end, j) {
                Some(Ok(piece)) => {
                    let r = piece
                        .curve
                        .domain(f64::NEG_INFINITY, f64::INFINITY)
                        .range
                        .expect("a piece has a domain");
                    if r.holds(t) == Placement::Within {
                        return Holder::Piece(&piece.curve);
                    }
                }
                Some(Err(why)) => return Holder::Ends(*why),
                None => unreachable!("a chain of pieces ends with its reason"),
            }
        }
        unreachable!("the pieces grow without bound or end with a reason")
    }

    /// The curve that holds `t`: the edge or a piece of its continuation.
    ///
    /// # Preconditions
    /// t lies in the domain of the course ([`Course::domain`]).
    fn at(&self, t: f64) -> &'s Curve {
        match self.holder(t) {
            Holder::Edge => self.edge(),
            Holder::Piece(c) => c,
            Holder::Ends(why) => panic!("the course of an edge holds t = {t}, ended with {why:?}"),
        }
    }

    /// The point at t.
    pub(super) fn eval(&self, t: f64) -> Vec3 {
        self.at(t).eval(t)
    }

    /// The first derivative at t.
    pub(super) fn derivative(&self, t: f64) -> Vec3 {
        self.at(t).derivative(t)
    }

    /// The derivatives at t up to `order`.
    pub(super) fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        self.at(t).derivatives(t, order)
    }

    /// The period of the edge; a closed edge has no ends, and no continuation.
    pub(super) fn period(&self) -> Option<f64> {
        self.edge().period()
    }

    /// The parts of [t0, t1] on the edge and on the pieces, in order, each with its curve; up to where the course ends,
    /// with the reasons where it ends before t0 or t1. On the edge alone where its data reach the request or no
    /// continuation goes on from where they end.
    fn parts(&self, t0: f64, t1: f64) -> Parts<'s> {
        let data = self.edge().domain(t0, t1);
        let mut parts = Vec::new();
        if let Some(r) = data.range {
            parts.push((r.lo(), r.hi(), self.edge()));
        }
        let (mut start, mut end) = (data.start, data.end);
        for side in [0, 1] {
            let limit = if side == 0 { data.start } else { data.end };
            let Some(beyond) = self.continued_at(limit) else {
                continue;
            };
            let mut found = Vec::new();
            let mut why = None;
            for j in 0.. {
                match self.piece(beyond, side, j) {
                    Some(Ok(piece)) => {
                        let d = piece.curve.domain(t0, t1);
                        if let Some(r) = d.range {
                            found.push((r.lo(), r.hi(), &piece.curve));
                        }
                        // The piece reaches the request: the course goes on to it.
                        if (if side == 0 { d.start } else { d.end }).is_none() {
                            break;
                        }
                    }
                    Some(Err(reason)) => {
                        why = Some(*reason);
                        break;
                    }
                    None => unreachable!("a chain of pieces ends with its reason"),
                }
            }
            if side == 0 {
                found.reverse();
                parts.splice(0..0, found);
                start = why;
            } else {
                parts.extend(found);
                end = why;
            }
        }
        (parts, start, end)
    }

    /// The domain of the course over [t0, t1]: that of the edge, continued by the pieces where the data of the edge
    /// end ([`DomainLimit::EndOfData`]) and a continuation is given, up to where it ends with its reason.
    pub(super) fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        if self.surface.beyond.is_none() {
            return self.edge().domain(t0, t1);
        }
        let (parts, start, end) = self.parts(t0, t1);
        let range = match (parts.first(), parts.last()) {
            (Some(first), Some(last)) => Some(Range::new(first.0, last.1)),
            _ => None,
        };
        CurveDomain { range, start, end }
    }

    /// The ends of the spans of the course over [t0, t1], with t0 and t1: those of the edge and of each piece over
    /// its part, the joints between them once.
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain of the course.
    pub(super) fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        if self.surface.beyond.is_none() {
            return self.edge().spans(t0, t1);
        }
        let (parts, _, _) = self.parts(t0, t1);
        let mut out: Vec<f64> = Vec::new();
        for (lo, hi, curve) in parts {
            let skip = usize::from(!out.is_empty());
            out.extend(curve.spans(lo, hi).into_iter().skip(skip));
        }
        out
    }

    /// The length of the course over [t0, t1], the sum over its parts.
    ///
    /// # Errors
    /// As for [`CurveEval::length`].
    pub(super) fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        if self.surface.beyond.is_none() {
            return self.edge().length(t0, t1);
        }
        let (parts, _, _) = self.parts(t0, t1);
        parts.into_iter().map(|(lo, hi, c)| c.length(lo, hi)).sum()
    }

    /// The arc length from t0 to t and its derivatives by t up to `order` ([`Curve::arc_length_from`]), over the
    /// parts of the course.
    ///
    /// # Errors
    /// As for [`Curve::arc_length_from`].
    pub(super) fn arc_length_from(
        &self,
        t0: f64,
        t: f64,
        order: usize,
    ) -> Result<[f64; MAX_DERIVATIVE_ORDER + 1], SolveError> {
        let curve = self.at(t);
        let (lo, hi) =
            if compare_exact(t, t0, "a parameter against the start, ordered for the range between") == Ordering::Less {
                (t, t0)
            } else {
                (t0, t)
            };
        let on_edge = self.edge().domain(lo, hi);
        // The edge reaches the whole stretch where its domain names no end within it.
        if std::ptr::eq(curve, self.edge())
            && on_edge.range.is_some()
            && on_edge.start.is_none()
            && on_edge.end.is_none()
        {
            return self.edge().arc_length_from(t0, t, order);
        }
        let mut out = curve.arc_length_from(t, t, order)?;
        out[0] = match compare_exact(t, t0, "a parameter against the start, where both arc lengths are zero") {
            Ordering::Less => -self.length(t, t0)?,
            Ordering::Equal | Ordering::Greater => self.length(t0, t)?,
        };
        Ok(out)
    }
}
