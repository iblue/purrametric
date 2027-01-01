//! The chain of a fill closed at its joints.
//!
//! Two curves that meet at a vertex end within its tolerance of each other, not in one point. A fill held to both would
//! have to climb the step between their ends within no length at all: no grid does, and every finer one is steeper
//! there. So a fill is laid through the chain without its steps. At a step the curves on either side are moved by half
//! of it towards each other, and along the chain what they are moved by fades over [`REACH`] of its length, however
//! many pieces that is: moved within a piece alone, a short one would be tilted, and a fill carries a tilt of its
//! boundary on over its whole width.
//!
//! What the step g at the place s₀ of a chain of the length L moves the point at s by is −g · G(s − s₀) with
//! G(x) = sinh((L/2 − x)/ℓ) / (2 sinh(L/2ℓ)) for x from 0 to L, ℓ the length it fades over. Of all moves that take the
//! step away it is the one with the least ∫ |δ′|² + |δ|²/ℓ²: it has no kink anywhere.
//!
//! It bends the chain by |δ″| ≤ g / 2ℓ² = 32 g / L² at most, right beside the step, whatever the length of the sides
//! there; the bends of several steps add up. A closed chain is bent by 2π / L on average at least, so that is at most
//! the share 5 g / L of its own bend: a hundredth of it on a chain 500 steps long, half a millimetre for a step of
//! 0.001, and less on every longer one.

use pm_geometry::CurveEval;
use pm_numerics::{Vec3, clamp_exact, equal_exact, exp};

use super::domain::{length_table, table_at};
use super::{FillEdge, MeowSource, range};

/// The part of a chain's length over which what a step moves its points by fades by the factor e: an eighth, which is
/// half a side of a square. Over a shorter part the fill bends more to follow it, over a longer one steps far away from
/// each other add up.
pub(super) const REACH: f64 = 0.125;

/// The chains of a fill, each by its first and its last piece, of the piece that follows each piece.
///
/// # Preconditions
/// The pieces of a chain stand in a row, and the last one is followed by the first.
pub(super) fn chains_of(next: &[usize]) -> Vec<(usize, usize)> {
    let mut chains = Vec::new();
    let mut first = 0;
    while first < next.len() {
        let last = (first..next.len())
            .find(|&piece| next[piece] == first)
            .expect("a chain ends in the piece its first one follows");
        chains.push((first, last));
        first = last + 1;
    }
    chains
}

/// A chain by its length.
pub(super) struct Lengths {
    /// The place of the chain's first piece in the row of all.
    pub(super) first: usize,
    /// Per piece where it starts and how long it is, as shares of the length of the chain.
    pieces: Vec<(f64, f64)>,
    /// The length of the chain.
    pub(super) whole: f64,
}

impl Lengths {
    /// The chain of pieces of the lengths `lengths`, one after the other, from the piece `first` on.
    pub(super) fn new(first: usize, lengths: &[f64]) -> Lengths {
        let whole: f64 = lengths.iter().sum();
        let mut start = 0.0;
        let pieces = lengths
            .iter()
            .map(|length| {
                let piece = (start, length / whole);
                start += length / whole;
                piece
            })
            .collect();
        Lengths { first, pieces, whole }
    }

    /// Where a piece stands among those of the chain; None for a piece of another one.
    pub(super) fn place(&self, piece: usize) -> Option<usize> {
        piece.checked_sub(self.first).filter(|&place| place < self.pieces.len())
    }

    /// How far a point lies behind the end of the piece at the place `joint`, the chain's way, as a share of the length
    /// of the chain: from 0 right behind it to 1 right before it. The point lies on the piece at the place `place`, at
    /// the share `along` of the length of that.
    pub(super) fn behind(&self, joint: usize, place: usize, along: f64) -> f64 {
        let (joint_start, joint_share) = self.pieces[joint];
        let (start, share) = self.pieces[place];
        let (at, along) = (joint_start + joint_share, along * share);
        // (from the joint on to the point: the joint at the end of the point's own piece lies ahead of all of it)
        let behind = if joint < place {
            start - at + along
        } else {
            1.0 - at + start + along
        };
        clamp_exact(behind, 0.0, 1.0, "a share of the whole length, up to rounding")
    }
}

/// A chain with steps.
struct Stepped {
    lengths: Lengths,
    /// Per piece of it the table of (parameter, share of its length), and the way from its end to the start of the next
    /// one.
    pieces: Vec<(Vec<(f64, f64)>, Vec3)>,
}

/// The chains of a fill, closed (see the module).
///
/// Invariant: with what they are moved by, the end of a piece is the start of the next one. Established by
/// [`Closed::new`].
pub(super) struct Closed {
    /// The chains that have a step.
    stepped: Vec<Stepped>,
}

/// How much of a step at the place 0 a point of the chain at the place x is moved by (G of the module), x and the
/// reach as shares of the length of the chain: ½ right after the step, −½ right before it.
///
/// # Preconditions
/// 0 ≤ x ≤ 1.
fn faded(x: f64) -> f64 {
    // (sinh((1/2 − x)/ℓ) / (2 sinh(1/2ℓ)), without the large exponentials)
    0.5 * (exp(-x / REACH) - exp((x - 1.0) / REACH)) / (1.0 - exp(-1.0 / REACH))
}

impl Closed {
    /// The chains with the pieces `chain` in a row, each followed by the piece `next` says, closed.
    ///
    /// # Cost
    /// Two points per piece, and for a chain with a step the table of lengths of every piece of it.
    pub(super) fn new(src: &MeowSource, chain: &[FillEdge], next: &[usize]) -> Closed {
        let end = |piece: usize, at_end: bool| {
            let fe = &chain[piece];
            let (a, b) = range(src, fe);
            src.curve(fe.edge).eval(if at_end { b } else { a })
        };
        let mut stepped = Vec::new();
        for (first, last) in chains_of(next) {
            let steps: Vec<Vec3> = (first..=last)
                .map(|piece| end(next[piece], false) - end(piece, true))
                .collect();
            let none = |step: &Vec3| equal_exact(step, &Vec3::ZERO, "the same point of two curves, computed twice");
            if !steps.iter().all(none) {
                let (tables, lengths): (Vec<_>, Vec<f64>) =
                    chain[first..=last].iter().map(|fe| length_table(src, fe)).unzip();
                stepped.push(Stepped {
                    lengths: Lengths::new(first, &lengths),
                    pieces: tables.into_iter().zip(steps).collect(),
                });
            }
        }
        Closed { stepped }
    }

    /// The point of the closed chain on a piece at the parameter t of its edge.
    ///
    /// # Preconditions
    /// `src` and `chain` are those the chain was closed from; t lies in the range of the edge.
    ///
    /// # Cost
    /// A point of the curve, and on a chain with a step O(pieces of the chain).
    pub(super) fn point(&self, src: &MeowSource, chain: &[FillEdge], piece: usize, t: f64) -> Vec3 {
        let p = src.curve(chain[piece].edge).eval(t);
        let on = |stepped: &'_ Stepped| stepped.lengths.place(piece);
        let Some((stepped, place)) = self.stepped.iter().find_map(|s| Some((s, on(s)?))) else {
            return p;
        };
        let along = table_at(&stepped.pieces[place].0, t);
        stepped.pieces.iter().enumerate().fold(p, |p, (joint, (_, by))| {
            p - *by * faded(stepped.lengths.behind(joint, place, along))
        })
    }
}
