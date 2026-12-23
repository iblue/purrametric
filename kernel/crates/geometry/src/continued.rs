//! The pieces that continue a curve beyond the ends of its data ([`ContinuedPieces`]): what an object built along the
//! curve of an edge reads where the data of that curve end and the object goes on (a blend surface along its edge, the
//! support of a ball that rolls along a cliff edge). The pieces belong to the data of the object, like the chunks of a
//! fit: each follows from the definition of its owner alone, from the end of the piece before it up to an end the
//! owner fixes ([`PieceEnds`]), whoever asked how far before.

use std::sync::Arc;

use pm_cache::{Cache, ChainCache};
use pm_numerics::{Placement, Range, is_sliver};

use crate::curve::{Continuation, Curve, CurveContinuation};
use crate::domain::{CurveDomain, DomainLimit};
use crate::eval::CurveEval;

/// A piece beyond an end of the data, or why the curve does not go on there.
type Piece = Result<Arc<CurveContinuation>, DomainLimit>;

/// Where the pieces at an end of the data stop: the rule of their owner, from its definition alone.
pub(crate) trait PieceEnds {
    /// The far end of the piece that starts at `from` beyond the end `end` (0 before the data, 1 beyond them): beyond
    /// `from` by more than the parameter resolution, outwards.
    fn stop_after(&self, end: usize, from: f64) -> f64;
}

/// The pieces of a continuation at both ends of the data of a curve, built in order as they are asked.
///
/// Invariant: the first piece at an end reaches from the end of the data of the curve, every further one from the end
/// of the piece before it, up to [`PieceEnds::stop_after`] of where it starts; an error ends the chain with the reason
/// why the curve does not go on. Pieces exist only beyond an end at which the data end for no reason of the curve
/// ([`DomainLimit::EndOfData`]): beyond a pole, a singular point, a fold or a loop nothing continues. So every piece
/// follows from the definition alone. Established by [`ContinuedPieces::piece`], which builds the pieces in order.
/// `data`, once built, is the domain over all parameters of the curve these pieces continue, the one every method is
/// given. Established by [`ContinuedPieces::data`], its only writer.
///
/// # Cost
/// A pointer to the continuation, the rule, two chains and the domain of the data (32 bytes); per piece its three
/// curves (about 0.3 KB per node of their data).
pub(crate) struct ContinuedPieces<E> {
    continuation: Arc<dyn Continuation>,
    ends: E,
    pieces: [ChainCache<Piece>; 2],
    data: Cache<CurveDomain>,
}

/// What holds a parameter: the data of the curve, a piece of the continuation beyond them, or nothing, with the reason
/// why the curve ends before it.
pub(crate) enum Holder<'c> {
    /// The data of the curve, up to the parameter resolution beyond their ends.
    Data,
    /// A piece of the continuation.
    Piece(&'c CurveContinuation),
    /// The curve ends before the parameter for this reason.
    Ends(DomainLimit),
}

/// How far the curve goes towards a parameter from one end of its data ([`ContinuedPieces::walk`]).
pub(crate) struct Walk {
    /// Whether the parameter lies beyond the end of the data by more than the parameter resolution.
    pub past: bool,
    /// How far the data and the pieces go on the way: to the end of the data where the parameter does not lie past it,
    /// otherwise to the far end of the last piece reached, or to the parameter where it lies beyond that end but within
    /// the parameter resolution, where the piece still holds it.
    pub reached: f64,
    /// Why the curve ends before the parameter: the reason of the end of the data where nothing continues it, or why
    /// the continuation ends. Empty where it reaches the parameter or the parameter does not lie past the data.
    pub ended: Option<DomainLimit>,
}

/// The parts of a request over the data and the pieces, in order, each with its curve.
pub(crate) type Parts<'c> = Vec<(f64, f64, &'c Curve)>;

/// The end `end` (0 the lower, 1 the upper) of `range`.
fn end_of(range: Range, end: usize) -> f64 {
    if end == 0 { range.lo() } else { range.hi() }
}

/// The range of a piece of a continuation, which its creator bounds at both ends.
fn range_of(piece: &CurveContinuation) -> Range {
    piece
        .curve
        .domain(f64::NEG_INFINITY, f64::INFINITY)
        .range
        .expect("a piece of a continuation has a domain")
}

impl<E: PieceEnds> ContinuedPieces<E> {
    /// The pieces of `continuation` with the ends `ends`, none asked yet.
    pub(crate) fn new(continuation: Arc<dyn Continuation>, ends: E) -> ContinuedPieces<E> {
        ContinuedPieces {
            continuation,
            ends,
            pieces: [ChainCache::new(), ChainCache::new()],
            data: Cache::new(),
        }
    }

    /// The domain of `curve`, the curve these pieces continue, over all parameters, asked once: that of a curve on a
    /// surface builds the spans and boxes of its curve in the parameter plane, and every evaluation beside the data
    /// reads it.
    ///
    /// # Preconditions
    /// `curve` is the curve these pieces continue.
    ///
    /// # Cost
    /// The domain of the curve on the first call, one atomic load after it.
    fn data(&self, curve: &Curve) -> CurveDomain {
        *self
            .data
            .get_or_build(|| curve.domain(f64::NEG_INFINITY, f64::INFINITY))
    }

    /// The rule by which the pieces end.
    pub(crate) fn ends(&self) -> &E {
        &self.ends
    }

    /// What gives the pieces: the continuation they were made with.
    pub(crate) fn continuation(&self) -> &Arc<dyn Continuation> {
        &self.continuation
    }

    /// Piece j at `end` beyond `data`, the range of the data of the curve, built with every piece before it if they
    /// are not yet.
    ///
    /// # Preconditions
    /// The data end at `end` with [`DomainLimit::EndOfData`]; no piece before j failed.
    ///
    /// # Cost
    /// O(1) if built; otherwise the continuation of each missing piece.
    fn piece(&self, data: Range, end: usize, j: usize) -> &Piece {
        self.pieces[end]
            .get(j, |previous| {
                let (from, at) = match previous {
                    None => (None, end_of(data, end)),
                    Some(Ok(piece)) => (Some(piece.as_ref()), end_of(range_of(piece), end)),
                    // The chain ended with the reason: no piece after it.
                    Some(Err(_)) => return None,
                };
                let target = self.ends.stop_after(end, at);
                Some(self.continuation.beyond(from, end, target).map(Arc::new))
            })
            .expect("a piece is asked only up to the first that failed, the precondition")
    }

    /// Whether `t` lies beyond the end `end` of `range` by more than the parameter resolution.
    fn past(range: Range, end: usize, t: f64) -> bool {
        match range.holds(t) {
            Placement::Before => end == 0,
            Placement::Beyond => end == 1,
            Placement::Within => false,
        }
    }

    /// How far `curve`, the curve whose data these pieces continue, goes from the end `end` of its data towards
    /// `wanted`: past the data by more than the parameter resolution along the pieces, built as far as needed, up to
    /// the first that reaches `wanted` or to where the continuation ends; each piece visited by `visit`, outwards.
    ///
    /// # Preconditions
    /// `end` < 2; `curve` is the curve these pieces continue; `wanted` is not NaN.
    ///
    /// # Cost
    /// The domain of the curve, asked once; beyond its data the pieces up to `wanted`, built once.
    pub(crate) fn walk<'c>(
        &'c self,
        curve: &Curve,
        end: usize,
        wanted: f64,
        mut visit: impl FnMut(&'c CurveContinuation),
    ) -> Walk {
        assert!(end < 2, "a curve has the ends 0 and 1, got {end}");
        let data = self.data(curve);
        let range = data.range.expect("a curve with data has a domain");
        let limit = if end == 0 { data.start } else { data.end };
        let at = end_of(range, end);
        // A curve that goes on without end at this side has nothing beyond it to reach.
        let Some(limit) = limit else {
            return Walk {
                past: false,
                reached: at,
                ended: None,
            };
        };
        if !Self::past(range, end, wanted) {
            return Walk {
                past: false,
                reached: at,
                ended: None,
            };
        }
        if limit != DomainLimit::EndOfData {
            return Walk {
                past: true,
                reached: at,
                ended: Some(limit),
            };
        }
        let mut reached = at;
        for j in 0.. {
            match self.piece(range, end, j) {
                Ok(piece) => {
                    visit(piece);
                    let r = range_of(piece);
                    reached = end_of(r, end);
                    if !Self::past(r, end, wanted) {
                        return Walk {
                            past: true,
                            reached: end_of(Range::spanning(reached, wanted), end),
                            ended: None,
                        };
                    }
                }
                Err(why) => {
                    return Walk {
                        past: true,
                        reached,
                        ended: Some(*why),
                    };
                }
            }
        }
        unreachable!("the pieces reach every parameter or end with a reason")
    }

    /// What holds `t` on `curve` and its continuation: the data within the parameter resolution, otherwise the piece
    /// that holds it, built as far as needed, or the reason why the curve ends before it.
    ///
    /// # Preconditions
    /// `curve` is the curve these pieces continue; `t` is not NaN.
    ///
    /// # Cost
    /// The domain of the curve, asked once; beyond its data the pieces up to t, built once.
    pub(crate) fn holder(&self, curve: &Curve, t: f64) -> Holder<'_> {
        let range = self.data(curve).range.expect("a curve with data has a domain");
        let end = match range.holds(t) {
            Placement::Within => return Holder::Data,
            Placement::Before => 0,
            Placement::Beyond => 1,
        };
        let mut found = None;
        let walk = self.walk(curve, end, t, |piece| found = Some(piece));
        match (walk.ended, found) {
            (None, Some(piece)) => Holder::Piece(piece),
            (Some(why), _) => Holder::Ends(why),
            (None, None) => unreachable!("a parameter past the data is held by a piece or the curve ends before it"),
        }
    }

    /// The parts of [t0, t1] on the data of `curve` and on the pieces of its continuation, in order, each with its
    /// curve, up to where the course ends; a side that does not reach past the data, or past the piece that holds it,
    /// by more than the parameter resolution keeps the end of the request, and a part at an end of the request within
    /// the resolution of the next is no part of its own (see [`is_sliver`]): the next one reaches to that end.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `curve` is the curve these pieces continue.
    ///
    /// # Cost
    /// The domain of the curve, asked once; beyond its data the pieces up to the ends of the request, built once. One
    /// allocation.
    pub(crate) fn parts<'c>(&'c self, curve: &'c Curve, t0: f64, t1: f64) -> Parts<'c> {
        let range = self.data(curve).range.expect("a curve with data has a domain");
        let request = Range::new(t0, t1);
        let mut parts: Parts<'c> = Vec::new();
        let mut before = Vec::new();
        let low = self.walk(curve, 0, t0, |piece| before.push(piece));
        for piece in before.into_iter().rev() {
            if let Some(r) = request.meet_exact(range_of(piece)) {
                parts.push((r.lo(), r.hi(), &piece.curve));
            }
        }
        let (lo, hi) = (
            if low.past { range.lo() } else { t0 },
            if Self::past(range, 1, t1) { range.hi() } else { t1 },
        );
        if let Some(r) = Range::checked(lo, hi).and_then(|data| request.meet_exact(data)) {
            parts.push((r.lo(), r.hi(), curve));
        }
        let high = self.walk(curve, 1, t1, |piece| {
            if let Some(r) = request.meet_exact(range_of(piece)) {
                parts.push((r.lo(), r.hi(), &piece.curve));
            }
        });
        if let Some(first) = parts.first_mut()
            && low.past
            && low.ended.is_none()
        {
            first.0 = t0;
        }
        if let Some(last) = parts.last_mut()
            && high.past
            && high.ended.is_none()
        {
            last.1 = t1;
        }
        if parts.len() > 1 && is_sliver(parts[0].0, parts[0].1) {
            let (start, _, _) = parts.remove(0);
            parts[0].0 = start;
        }
        if parts.len() > 1 && is_sliver(parts[parts.len() - 1].0, parts[parts.len() - 1].1) {
            let (_, stop, _) = parts.pop().expect("more than one part");
            let last = parts.len() - 1;
            parts[last].1 = stop;
        }
        parts
    }

    /// The domain of `curve` with its continuation over [t0, t1]: that of the curve where the request does not reach
    /// past its data by more than the parameter resolution, otherwise the data and the pieces up to where they end,
    /// with the reason.
    ///
    /// # Preconditions
    /// t0 ≤ t1, neither is NaN; `curve` is the curve these pieces continue.
    ///
    /// # Cost
    /// The domain of the curve; beyond its data the pieces up to the ends of the request, built once.
    pub(crate) fn domain(&self, curve: &Curve, t0: f64, t1: f64) -> CurveDomain {
        let (low, high) = (self.walk(curve, 0, t0, |_| ()), self.walk(curve, 1, t1, |_| ()));
        let on_data = curve.domain(t0, t1);
        if !low.past && !high.past {
            return on_data;
        }
        CurveDomain {
            range: Range::new(t0, t1).meet_exact(Range::new(low.reached, high.reached)),
            start: if low.past { low.ended } else { on_data.start },
            end: if high.past { high.ended } else { on_data.end },
        }
    }

    /// Whether [t0, t1] reaches past the data of `curve` by more than the parameter resolution at an end where they
    /// end with [`DomainLimit::EndOfData`]: only then is a piece asked; otherwise the data answer alone.
    ///
    /// # Preconditions
    /// `curve` is the curve these pieces continue.
    ///
    /// # Cost
    /// The domain of the curve, asked once.
    pub(crate) fn needed(&self, curve: &Curve, t0: f64, t1: f64) -> bool {
        let data = self.data(curve);
        let Some(range) = data.range else {
            return false;
        };
        (data.start == Some(DomainLimit::EndOfData) && Self::past(range, 0, t0))
            || (data.end == Some(DomainLimit::EndOfData) && Self::past(range, 1, t1))
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Range;

    use super::{ContinuedPieces, PieceEnds};
    use crate::domain::{CurveDomain, DomainLimit};
    use crate::test_support::blend_fixtures::box_edge_as_data;

    /// Pieces of the length 5.
    struct Fives;

    impl PieceEnds for Fives {
        fn stop_after(&self, end: usize, from: f64) -> f64 {
            if end == 0 { from - 5.0 } else { from + 5.0 }
        }
    }

    #[test]
    fn a_request_that_a_piece_reaches_within_the_parameter_resolution_ends_at_the_request_without_a_reason() {
        // The data reach over [0, 10] and the pieces up to −20 and 20.
        let (_, _, edge, continuation) = box_edge_as_data((-20.0, 20.0));
        let pieces = ContinuedPieces::new(continuation, Fives);
        // Below the parameter resolution at 15.
        let beside = 1e-12;
        for (request, range, start, end) in [
            // Inside the first piece, at its end, and beyond it by less and by more than the parameter resolution.
            ((2.0, 13.0), (2.0, 13.0), None, None),
            ((2.0, 15.0), (2.0, 15.0), None, None),
            ((2.0, 15.0 + beside), (2.0, 15.0 + beside), None, None),
            ((-5.0 - beside, 8.0), (-5.0 - beside, 8.0), None, None),
            ((2.0, 15.1), (2.0, 15.1), None, None),
            // Beyond the last piece: its end, with the reason.
            ((2.0, 21.0), (2.0, 20.0), None, Some(DomainLimit::Singular)),
            ((-21.0, 8.0), (-20.0, 8.0), Some(DomainLimit::Singular), None),
        ] {
            assert_eq!(
                pieces.domain(&edge, request.0, request.1),
                CurveDomain {
                    range: Some(Range::new(range.0, range.1)),
                    start,
                    end
                },
                "{request:?}"
            );
            // The parts cover the domain, each from where the one before it ends.
            let parts = pieces.parts(&edge, request.0, request.1);
            assert_eq!((parts[0].0, parts[parts.len() - 1].1), range, "{request:?}");
            assert!(parts.windows(2).all(|w| w[0].1 == w[1].0), "{request:?}");
        }
    }
}
