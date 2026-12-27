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
const REACH: f64 = 0.125;

/// A step of a chain.
#[derive(Clone, Copy, Debug)]
struct Step {
    /// Its place, as a share of the length of the chain.
    at: f64,
    /// From the end of the piece before it to the start of the one after it.
    by: Vec3,
}

/// A chain with steps: its pieces by their length, and the steps.
struct Stepped {
    /// The first of its pieces, and per piece its table of (parameter, share of its length), and where it starts and
    /// how long it is, as shares of the length of the chain.
    first: usize,
    pieces: Vec<(Vec<(f64, f64)>, f64, f64)>,
    steps: Vec<Step>,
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
        let mut first = 0;
        while first < chain.len() {
            let last = (first..chain.len())
                .find(|&piece| next[piece] == first)
                .expect("a chain ends in the piece its first one follows");
            let steps: Vec<Vec3> = (first..=last)
                .map(|piece| end(next[piece], false) - end(piece, true))
                .collect();
            let none = |step: &Vec3| equal_exact(step, &Vec3::ZERO, "the same point of two curves, computed twice");
            if !steps.iter().all(none) {
                let tables: Vec<_> = chain[first..=last].iter().map(|fe| length_table(src, fe)).collect();
                let whole: f64 = tables.iter().map(|(_, length)| length).sum();
                let mut start = 0.0;
                let mut pieces = Vec::new();
                let mut places = Vec::new();
                for ((table, length), by) in tables.into_iter().zip(steps) {
                    pieces.push((table, start, length / whole));
                    start += length / whole;
                    places.push(Step { at: start, by });
                }
                stepped.push(Stepped {
                    first,
                    pieces,
                    steps: places,
                });
            }
            first = last + 1;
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
        let own = |stepped: &&Stepped| (stepped.first..stepped.first + stepped.pieces.len()).contains(&piece);
        let Some(stepped) = self.stepped.iter().find(own) else {
            return p;
        };
        let within = piece - stepped.first;
        let (table, start, share) = &stepped.pieces[within];
        let along = table_at(table, t) * share;
        stepped.steps.iter().enumerate().fold(p, |p, (k, step)| {
            // (from the step on to the point: the step at the end of the piece lies ahead of all of it)
            let after = if k < within {
                start - step.at + along
            } else {
                1.0 - step.at + start + along
            };
            let after = clamp_exact(after, 0.0, 1.0, "a share of the whole length, up to rounding");
            p - step.by * faded(after)
        })
    }
}
