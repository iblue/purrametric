//! Pieces of a boundary joined into chains at their ends, by the one rule of where two ends meet: two ends are one
//! corner where they lie within the sum of their tolerances, at most what a vertex can hold ([`MAX_LOCAL_TOL`]). The
//! ends of edges of different bodies, or of an edge and a sketch curve, meet by the same rule as those of one body:
//! a vertex shared by two edges is the case of distance zero. Every operation that takes a boundary of picked curves
//! and edges (planar faces, meowNURBS fills) chains it here.

use pm_geometry::{ChainPiece, CurveChain, CurveEval};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec3, larger_tolerance, smaller_exact};

use crate::planar::BoundaryCurve;

/// An end of a piece: where the piece ends and how far from there it may end.
#[derive(Clone, Copy, Debug)]
pub(crate) struct PieceEnd {
    /// The point.
    pub(crate) point: Vec3,
    /// The tolerance of the point: that of the vertex there, or of the piece.
    pub(crate) tol: f64,
}

/// A corner of a boundary: where ends of pieces meet, at the first end that came there, with how far the other ends
/// lie from it at most.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Corner {
    /// The point of the first end.
    pub(crate) point: Vec3,
    /// The largest distance of another end from `point`.
    pub(crate) tol: f64,
}

/// The ends of the pieces of a boundary, each with its corner.
///
/// Invariant: `of_end[2 i]` is the corner of the start of piece i, `of_end[2 i + 1]` that of its end, each an index
/// into `corners`; every corner holds at least one end, `first[c]` the tolerance of the first end at corner c.
/// Established by [`Corners::of`].
#[derive(Clone, Debug)]
pub(crate) struct Corners {
    corners: Vec<Corner>,
    first: Vec<f64>,
    of_end: Vec<usize>,
}

/// Whether `end` meets the corner `corner` whose first end has the tolerance `first`: within the sum of the two
/// tolerances, at most [`MAX_LOCAL_TOL`] and at least [`LINEAR_RESOLUTION`].
fn meets(corner: &Corner, first: f64, end: PieceEnd) -> bool {
    let reach = smaller_exact(
        end.tol + first,
        MAX_LOCAL_TOL,
        "the reach of two tolerances against the most a vertex holds, the smaller of which bounds it",
    );
    corner
        .point
        .coincides(end.point, larger_tolerance(reach, LINEAR_RESOLUTION))
}

/// A chain of pieces.
///
/// Invariant: `corners[k]` is where `steps[k]` starts in the direction of travel; an open chain has one corner more,
/// where its last step ends. Established by [`Corners::chains`].
#[derive(Clone, Debug)]
pub(crate) struct Chained {
    /// The pieces in the direction of travel, each with whether it is run against its curve.
    pub(crate) steps: Vec<(usize, bool)>,
    /// The corners the steps start at (and, open, the one the last ends at).
    pub(crate) corners: Vec<Corner>,
    /// Whether the last step ends where the first starts.
    pub(crate) closed: bool,
}

impl Chained {
    /// The two terminals in travel order, as the piece index and whether the terminal is at its upper parameter.
    pub(crate) fn terminals(&self) -> [(usize, bool); 2] {
        let &(last, back) = self.steps.last().expect("a chain has at least one piece");
        [self.steps[0], (last, !back)]
    }
}

impl Corners {
    /// The corners of the pieces with the ends `ends` (start and end per piece): each end belongs to the corner of
    /// the first end before it within reach, the sum of the two tolerances, at most [`MAX_LOCAL_TOL`] and at least
    /// [`LINEAR_RESOLUTION`]; else it starts a corner of its own.
    ///
    /// # Cost
    /// O(n · c) comparisons of points for n pieces with c corners; two indices per piece.
    pub(crate) fn of(ends: &[[PieceEnd; 2]]) -> Corners {
        let mut corners = Corners {
            corners: Vec::new(),
            first: Vec::new(),
            of_end: Vec::with_capacity(2 * ends.len()),
        };
        for &end in ends.iter().flatten() {
            let at = match corners.near(end) {
                Some(at) => {
                    let corner = &mut corners.corners[at];
                    corner.tol = larger_tolerance(corner.tol, corner.point.dist(end.point));
                    at
                }
                None => {
                    corners.corners.push(Corner {
                        point: end.point,
                        tol: 0.0,
                    });
                    corners.first.push(end.tol);
                    corners.corners.len() - 1
                }
            };
            corners.of_end.push(at);
        }
        corners
    }

    /// The first corner that `end` meets by the rule of [`Corners::of`], e.g. a point that is no end of a piece;
    /// None where it meets none.
    ///
    /// # Cost
    /// O(c) comparisons of points for c corners.
    pub(crate) fn near(&self, end: PieceEnd) -> Option<usize> {
        self.matching(end).next()
    }

    /// The corner that `end` meets if exactly one is within reach. Scans at most all corners.
    pub(crate) fn unique(&self, end: PieceEnd) -> Option<usize> {
        let mut matches = self.matching(end);
        let first = matches.next()?;
        matches.next().is_none().then_some(first)
    }

    /// Every corner within reach of this end, by the rule for joining pieces.
    fn matching(&self, end: PieceEnd) -> impl Iterator<Item = usize> + '_ {
        (0..self.corners.len()).filter(move |&c| meets(&self.corners[c], self.first[c], end))
    }

    /// How many ends meet at the corner `corner`.
    ///
    /// # Preconditions
    /// `corner` is a corner of these ([`Corners::near`], [`Corners::at`]).
    ///
    /// # Cost
    /// O(n) for n pieces.
    pub(crate) fn count(&self, corner: usize) -> usize {
        self.of_end.iter().filter(|&&c| c == corner).count()
    }

    /// The first end at the corner `corner`, as (piece, at_end).
    ///
    /// # Preconditions
    /// `corner` is a corner of these ([`Corners::near`], [`Corners::at`]).
    ///
    /// # Cost
    /// O(n) for n pieces.
    pub(crate) fn first_end(&self, corner: usize) -> (usize, bool) {
        let k = self
            .of_end
            .iter()
            .position(|&c| c == corner)
            .expect("every corner holds an end");
        (k / 2, k % 2 == 1)
    }

    /// The corner of the start (`at_end` false) or the end of piece `piece`.
    ///
    /// # Preconditions
    /// `piece` is one of the pieces the corners were made of.
    pub(crate) fn at(&self, piece: usize, at_end: bool) -> usize {
        self.of_end[2 * piece + usize::from(at_end)]
    }

    /// How many ends meet at the corner of the start (`at_end` false) or the end of piece `piece`, it included.
    ///
    /// # Preconditions
    /// `piece` is one of the pieces the corners were made of.
    ///
    /// # Cost
    /// O(n) for n pieces.
    pub(crate) fn ends_at(&self, piece: usize, at_end: bool) -> usize {
        self.count(self.at(piece, at_end))
    }

    /// The other end at the corner of the end `(piece, at_end)`, as (piece, at_end); None where it is alone there.
    fn other(&self, piece: usize, at_end: bool) -> Option<(usize, bool)> {
        let corner = self.at(piece, at_end);
        let own = 2 * piece + usize::from(at_end);
        (0..self.of_end.len())
            .find(|&k| k != own && self.of_end[k] == corner)
            .map(|k| (k / 2, k % 2 == 1))
    }

    /// The pieces joined into chains through their corners. Every piece lies in exactly one chain, and the chains
    /// come in the order of their pieces of the smallest index. A closed chain starts with that piece, run along its
    /// curve; an open chain runs through it from its loose start to its loose end, that piece run along its curve.
    /// One piece whose ends meet each other is a closed chain of its own.
    ///
    /// # Errors
    /// The pieces whose ends meet at the first corner (in the order of the ends) at which more than two ends meet,
    /// ascending, each once.
    ///
    /// # Cost
    /// O(n²) for n pieces.
    pub(crate) fn chains(&self) -> Result<Vec<Chained>, Vec<usize>> {
        let n = self.of_end.len() / 2;
        for corner in 0..self.corners.len() {
            let mut here: Vec<usize> = (0..2 * n)
                .filter(|&k| self.of_end[k] == corner)
                .map(|k| k / 2)
                .collect();
            if here.len() > 2 {
                here.dedup();
                return Err(here);
            }
        }
        let mut taken = vec![false; n];
        let mut chains = Vec::new();
        for first in 0..n {
            if taken[first] {
                continue;
            }
            taken[first] = true;
            let (mut steps, mut corners) = (vec![(first, false)], vec![self.corners[self.at(first, false)]]);
            // on along the direction of travel: a step (piece, back) is left at its end `!back`, the next entered
            // at the other end there, which it starts at
            let closed = loop {
                let &(piece, back) = steps.last().expect("a chain has its first step");
                let leaving = (piece, !back);
                let Some((next, at_end)) = self.other(leaving.0, leaving.1) else {
                    corners.push(self.corners[self.at(leaving.0, leaving.1)]);
                    break false;
                };
                if next == first && !at_end {
                    break true;
                }
                taken[next] = true;
                steps.push((next, at_end));
                corners.push(self.corners[self.at(next, at_end)]);
            };
            if !closed {
                // back from the start of the first: the step before ends where it starts
                while let Some((before, at_end)) = self.other(steps[0].0, steps[0].1) {
                    taken[before] = true;
                    steps.insert(0, (before, !at_end));
                    corners.insert(0, self.corners[self.at(before, !at_end)]);
                }
            }
            chains.push(Chained { steps, corners, closed });
        }
        Ok(chains)
    }
}

/// Curves joined into a chain of curves: the pieces in the direction of travel and what each is taken from.
///
/// Invariant: `sources` and `tolerances` have the source and the tolerance of each piece of `chain`, in its order.
/// Established by [`BoundaryCurve::chains`].
#[derive(Clone, Debug, PartialEq)]
pub struct BoundaryChain {
    /// The curves end to end in the direction of travel, open or closed.
    pub chain: CurveChain,
    /// Per piece the source of its curve ([`BoundaryCurve::source`]).
    pub sources: Vec<Name>,
    /// Per piece the tolerance of its curve ([`BoundaryCurve::tol`]).
    pub tolerances: Vec<f64>,
}

/// Why curves do not join into chains: more than two ends meet at one corner. The sources of the curves whose ends meet
/// there, sorted, each once.
#[derive(Clone, Debug, PartialEq)]
pub struct ChainBranch(pub Vec<Name>);

impl BoundaryCurve {
    /// The curves joined into chains at their ends by the one rule of the boundaries of planar faces and meowNURBS fills
    /// ([`Corners`]): two ends are one corner where they lie within the sum of their tolerances (at least the linear
    /// resolution, at most what a vertex can hold). Curves of sketches and edges of bodies join the same way: a vertex
    /// shared by two edges is the case of distance zero.
    ///
    /// Every curve lies in exactly one chain. The chains come in the order of their first curve in `curves`; a chain runs
    /// through its first curve along the curve and on from there both ways, a closed chain starts with it, so the same
    /// curves in the same order give the same chains however they lie. A curve whose ends meet each other (a circle, a ring
    /// edge) is a closed chain on its own.
    ///
    /// # Parameters
    /// - `curves`: the curves, each once.
    ///
    /// # Returns
    /// The chains.
    ///
    /// # Preconditions
    /// Every curve satisfies the invariant of [`BoundaryCurve`] and is regular at both ends of its range.
    ///
    /// # Errors
    /// [`ChainBranch`] at the first corner at which more than two ends meet.
    ///
    /// # Cost
    /// O(n²) comparisons of points for n curves, and the derivatives of every curve at both ends.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    /// use pm_operations::BoundaryCurve;
    ///
    /// // Two segments given in the wrong direction and order still make one chain, run as the first is given.
    /// let segment = |from: Vec3, to: Vec3, number: u32| BoundaryCurve {
    ///     curve: Curve::Line(Line::new(from, (to - from).normalized().expect("a direction"))),
    ///     t0: 0.0,
    ///     t1: from.dist(to),
    ///     tol: LINEAR_RESOLUTION,
    ///     source: Name::numbered(None, Token::Line, number),
    /// };
    /// let first = segment(Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0), 1);
    /// let second = segment(Vec3::new(1.0, 0.0, 0.0), Vec3::ZERO, 2);
    /// let chains = BoundaryCurve::chains(&[first, second]).expect("one chain");
    /// assert_eq!(chains.len(), 1);
    /// // The chain runs from the free end of the second curve through the first.
    /// assert_eq!(chains[0].chain.pieces().len(), 2);
    /// assert!(chains[0].chain.pieces()[0].reversed && !chains[0].chain.pieces()[1].reversed);
    /// ```
    pub fn chains(curves: &[BoundaryCurve]) -> Result<Vec<BoundaryChain>, ChainBranch> {
        let ends: Vec<[PieceEnd; 2]> = curves
            .iter()
            .map(|c| {
                [c.t0, c.t1].map(|t| PieceEnd {
                    point: c.curve.eval(t),
                    tol: c.tol,
                })
            })
            .collect();
        let chained = Corners::of(&ends).chains().map_err(|meeting| {
            let mut sources: Vec<Name> = meeting.into_iter().map(|i| curves[i].source.clone()).collect();
            sources.sort();
            sources.dedup();
            ChainBranch(sources)
        })?;
        chained
            .into_iter()
            .map(|link| {
                let pieces: Vec<ChainPiece> = link
                    .steps
                    .iter()
                    .map(|&(i, back)| ChainPiece::new(curves[i].curve.clone(), curves[i].t0, curves[i].t1, back))
                    .collect();
                let sources: Vec<Name> = link.steps.iter().map(|&(i, _)| curves[i].source.clone()).collect();
                Ok(BoundaryChain {
                    chain: CurveChain::new(pieces, link.closed),
                    sources,
                    tolerances: link.steps.iter().map(|&(i, _)| curves[i].tol).collect(),
                })
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The ends of a straight piece from `a` to `b` with tolerance `tol` at both.
    fn piece(a: Vec3, b: Vec3, tol: f64) -> [PieceEnd; 2] {
        [PieceEnd { point: a, tol }, PieceEnd { point: b, tol }]
    }

    fn p(x: f64, y: f64) -> Vec3 {
        Vec3::new(x, y, 0.0)
    }

    #[test]
    fn a_square_in_any_order_and_direction_is_one_closed_chain() {
        let ends = [
            piece(p(0.0, 0.0), p(1.0, 0.0), 0.0),
            piece(p(0.0, 1.0), p(1.0, 1.0), 0.0),
            piece(p(1.0, 1.0), p(1.0, 0.0), 0.0),
            piece(p(0.0, 1.0), p(0.0, 0.0), 0.0),
        ];
        let corners = Corners::of(&ends);
        let chains = corners.chains().expect("a chain");
        assert_eq!(chains.len(), 1);
        let chain = &chains[0];
        assert!(chain.closed);
        assert_eq!(chain.steps, vec![(0, false), (2, true), (1, true), (3, false)]);
        assert_eq!(chain.corners.len(), 4);
        // each step starts at its corner
        for (k, &(piece, back)) in chain.steps.iter().enumerate() {
            let start = ends[piece][usize::from(back)].point;
            assert_eq!(chain.corners[k].point, start);
        }
    }

    #[test]
    fn ends_meet_within_the_sum_of_their_tolerances_and_no_farther() {
        // a gap of 3e-4 between the first piece's end and the second's start: met by tolerances of 2e-4 each, not by
        // tolerances of 1e-4
        let gap = 3e-4;
        for (tol, met) in [(2e-4, true), (1e-4, false)] {
            let ends = [
                piece(p(0.0, 0.0), p(1.0, 0.0), tol),
                piece(p(1.0 + gap, 0.0), p(2.0, 0.0), tol),
            ];
            let corners = Corners::of(&ends);
            assert_eq!(corners.at(0, true) == corners.at(1, false), met, "tolerance {tol}");
            assert_eq!(corners.ends_at(0, true), if met { 2 } else { 1 });
            if met {
                let tol_of_corner = corners.chains().expect("a chain")[0].corners[1].tol;
                assert!((tol_of_corner - gap).abs() < 1e-12, "{tol_of_corner}");
            }
        }
    }

    #[test]
    fn a_point_meets_the_corner_its_ends_would_join() {
        let ends = [
            piece(p(0.0, 0.0), p(1.0, 0.0), 1e-4),
            piece(p(1.0, 0.0), p(2.0, 0.0), 1e-4),
        ];
        let corners = Corners::of(&ends);
        let joint = corners.at(0, true);
        let at = |x: f64, tol: f64| corners.near(PieceEnd { point: p(x, 0.0), tol });
        assert_eq!(at(1.0 + 1.5e-4, 1e-4), Some(joint));
        assert_eq!(at(1.0 + 3e-4, 1e-4), None);
        assert_eq!(at(5.0, 1e-4), None);
        assert_eq!(corners.count(joint), 2);
        assert_eq!(corners.first_end(joint), (0, true));
        assert_eq!(corners.first_end(corners.at(1, true)), (1, true));
    }

    #[test]
    fn a_cut_needs_one_corner_within_reach() {
        let tol = LINEAR_RESOLUTION;
        let corners = Corners::of(&[piece(p(0.0, 0.0), p(3.0 * tol, 0.0), tol)]);
        let at = |x| {
            corners.unique(PieceEnd {
                point: p(x * tol, 0.0),
                tol,
            })
        };
        assert_eq!(at(0.0), Some(corners.at(0, false)));
        assert_eq!(at(1.5), None);
        assert_eq!(at(6.0), None);
    }

    #[test]
    fn ends_never_meet_farther_than_a_vertex_holds() {
        let tol = MAX_LOCAL_TOL;
        let ends = [
            piece(p(0.0, 0.0), p(1.0, 0.0), tol),
            piece(p(1.0 + 1.5 * MAX_LOCAL_TOL, 0.0), p(2.0, 0.0), tol),
        ];
        let corners = Corners::of(&ends);
        assert_ne!(corners.at(0, true), corners.at(1, false));
    }

    #[test]
    fn an_open_chain_runs_from_its_loose_start_to_its_loose_end_through_its_first_piece() {
        // the pieces 0 from (1, 0) to (2, 0), 1 from (1, 0) back to (0, 0), 2 from (2, 0) to (3, 0)
        let ends = [
            piece(p(1.0, 0.0), p(2.0, 0.0), 0.0),
            piece(p(1.0, 0.0), p(0.0, 0.0), 0.0),
            piece(p(2.0, 0.0), p(3.0, 0.0), 0.0),
        ];
        let chains = Corners::of(&ends).chains().expect("a chain");
        assert_eq!(chains.len(), 1);
        assert!(!chains[0].closed);
        assert_eq!(chains[0].steps, vec![(1, true), (0, false), (2, false)]);
        assert_eq!(chains[0].terminals(), [(1, true), (2, true)]);
        let points: Vec<Vec3> = chains[0].corners.iter().map(|c| c.point).collect();
        assert_eq!(points, vec![p(0.0, 0.0), p(1.0, 0.0), p(2.0, 0.0), p(3.0, 0.0)]);
    }

    #[test]
    fn a_piece_whose_ends_meet_is_a_closed_chain_of_its_own() {
        let ends = [
            piece(p(0.0, 0.0), p(0.0, 0.0), 0.0),
            piece(p(5.0, 0.0), p(6.0, 0.0), 0.0),
        ];
        let chains = Corners::of(&ends).chains().expect("chains");
        assert_eq!(chains.len(), 2);
        assert!(chains[0].closed);
        assert_eq!(chains[0].steps, vec![(0, false)]);
        assert!(!chains[1].closed);
    }

    #[test]
    fn three_ends_at_a_corner_are_no_chain() {
        let ends = [
            piece(p(0.0, 0.0), p(1.0, 0.0), 0.0),
            piece(p(1.0, 0.0), p(2.0, 0.0), 0.0),
            piece(p(1.0, 0.0), p(1.0, 1.0), 0.0),
        ];
        assert_eq!(Corners::of(&ends).chains().err(), Some(vec![0, 1, 2]));
    }

    /// A segment from `a` to `b` as a boundary curve, named Line `number`.
    fn segment(a: Vec3, b: Vec3, number: u32) -> BoundaryCurve {
        use pm_geometry::{Curve, Line};
        use pm_naming::Token;
        BoundaryCurve {
            curve: Curve::Line(Line::new(a, (b - a).normalized().expect("a direction"))),
            t0: 0.0,
            t1: a.dist(b),
            tol: LINEAR_RESOLUTION,
            source: Name::numbered(None, Token::Line, number),
        }
    }

    #[test]
    fn curves_join_into_chains_that_carry_their_sources_in_order() {
        let curves = [
            segment(p(1.0, 0.0), p(2.0, 0.0), 1),
            segment(p(1.0, 0.0), p(0.0, 0.0), 2),
            segment(p(0.0, 5.0), p(1.0, 5.0), 3),
        ];
        let chains = BoundaryCurve::chains(&curves).expect("chains");
        assert_eq!(chains.len(), 2);
        assert_eq!(
            chains[0].sources,
            vec![curves[1].source.clone(), curves[0].source.clone()]
        );
        assert!(!chains[0].chain.is_closed());
        assert_eq!(chains[1].sources, vec![curves[2].source.clone()]);
    }

    #[test]
    fn three_curves_at_a_point_name_their_sources() {
        let curves = [
            segment(p(0.0, 0.0), p(1.0, 0.0), 1),
            segment(p(1.0, 0.0), p(2.0, 0.0), 2),
            segment(p(1.0, 0.0), p(1.0, 1.0), 3),
        ];
        let sources: Vec<Name> = curves.iter().map(|c| c.source.clone()).collect();
        assert_eq!(BoundaryCurve::chains(&curves), Err(ChainBranch(sources)));
    }
}
