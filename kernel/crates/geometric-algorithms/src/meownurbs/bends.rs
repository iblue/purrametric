//! The bends of a rim that no smooth surface follows.
//!
//! Where two pieces of a chain meet and the chain runs straight on over the plane of the fill but bends across it (its
//! height over the plane changes its slope by j), no surface with a tangent plane holds both pieces: along one line of
//! the plane it has one slope. The energy of the third derivatives has no least value there. The closer the fill has to
//! come to the bend, the more it costs, without limit, and the fill trades that cost against anything it can have for
//! less, above all against a bulge of even curvature over its whole width, which has no third derivatives at all.
//! Where the chain turns over the plane by the angle θ, a surface can hold both pieces, by a slope of
//! j / (2 sin(θ/2)) across the rim: the smaller the turn, the steeper, and a whole rim of such joints makes a dome of
//! any height out of a wave of any size.
//!
//! So such a bend is no matter of that energy. The fill is counted from a surface of its own that holds the bends (see
//! `Meow::count_from_bends`), and what it adds to that is laid through the rim without them: along the chain, what is
//! taken out of the height fades over [`REACH`] of its length, as at a step (module `closed`).
//!
//! What the bend j at the place s₀ of a chain of the length L adds to the height at s is −j · L · K(s − s₀) with
//! K(x) = ℓ cosh((1/2 − x)/ℓ) / (2 sinh(1/2ℓ)) for x from 0 to 1, ℓ the reach. Its slope is that of a step of the size
//! j: the rim without it has the bend nowhere, bends by j / 2ℓL at most instead, and moves by about j ℓL / 2.
//!
//! How much of a bend is taken out goes by the turn alone, see [`taken_out`].
//!
//! Only a fill over a plane has such joints. Over a rectangle or a band every side is a straight line of the domain: a
//! slope across it bends no rim, and the fill has nothing to gain from one.

use pm_numerics::{ANGULAR_RESOLUTION, Comparison, Vec2, compare_with_tolerance, equal_exact, exp, smaller_exact};

use super::closed::{Lengths, REACH, chains_of};
use super::policy::Policy;
use super::support::{V2, V3};
use super::{Domain, FillEdge, MeowSource, range};

/// How steep a fill stands across its rim at a joint at most where it follows a bend there itself, as a multiple of the
/// bend: twice. A smooth surface needs that where the rim turns by 29° over the plane; the corners of every regular
/// polygon with up to twelve sides turn by more, and there it needs less.
const STEEPEST: f64 = 2.0;

/// The share of a bend that is taken out of the rim where the chain runs into the direction `into` over the plane and
/// out of it in the direction `out` (unit vectors): 1 − k with k = min(1, [`STEEPEST`] · |out − into|)², |out − into|
/// being 2 sin(θ/2) for the turn θ.
///
/// The slope across the rim that the share k left to the fill asks for is k j / |out − into|. It is `STEEPEST` times the
/// bend at most and falls to 0 with the turn, so that a rim that hardly turns and one that runs straight on are filled
/// alike. From a turn of 29° on the fill keeps the whole bend.
pub(super) fn taken_out(into: Vec2, out: Vec2) -> f64 {
    let kept = smaller_exact(
        STEEPEST * (out - into).len(),
        1.0,
        "a share, the same from either side of its end",
    );
    1.0 - kept * kept
}

/// The height that a bend of 1 per length of the chain at the place 0 takes out at the place x, as a share of that
/// length (K of the module).
///
/// # Preconditions
/// 0 ≤ x ≤ 1.
fn faded(x: f64) -> f64 {
    // (ℓ cosh((1/2 − x)/ℓ) / (2 sinh(1/2ℓ)), without the large exponentials)
    0.5 * REACH * (exp(-x / REACH) + exp((x - 1.0) / REACH)) / (1.0 - exp(-1.0 / REACH))
}

/// The bends of one chain.
struct Bent {
    lengths: Lengths,
    /// Per joint with one the place of the piece it ends, and what is taken out of the slope there.
    bends: Vec<(usize, f64)>,
}

/// The bends taken out of the rim of a fill over its plane (see the module).
///
/// Invariant: the heights of the chains less those of [`Bends::height`] change their slope at a joint of two pieces
/// held in position only by no more than what [`taken_out`] leaves. Established by [`Bends::new`].
pub(super) struct Bends {
    /// The chains that have one.
    bent: Vec<Bent>,
}

impl Bends {
    /// No bends: of a fill that is not over a plane.
    pub(super) const NONE: Bends = Bends { bent: Vec::new() };

    /// The bends of the chains with the pieces `chain` in a row, each followed by the piece `next` says, over the plane
    /// `dm`.
    ///
    /// Only at joints between two pieces held in position only: a face beside a piece held to it says how steep the
    /// fill stands there. A piece that leaves the plane more steeply than the walls of a height field may
    /// (`Policy::height_cos`) has no height over it, and its joints keep their bends.
    ///
    /// # Cost
    /// Two tangents per piece, and for a chain with a bend the table of lengths of every piece of it.
    pub(super) fn new(src: &MeowSource, chain: &[FillEdge], next: &[usize], dm: &Domain) -> Bends {
        let up = dm.e1.cross(dm.e2);
        // the direction over the plane and the slope of the height at an end of a piece, the chain's way
        let leaves = |piece: usize, at_end: bool| {
            let (a, b) = range(src, &chain[piece]);
            let along = chain[piece].along(src, if at_end { b } else { a }).try_normalize()?;
            let over = (along - up * along.dot(up)).len();
            match compare_with_tolerance(over, Policy::DEFAULT.height_cos, ANGULAR_RESOLUTION) {
                Comparison::Greater => Some((dm.direction(along), along.dot(up) / over)),
                Comparison::Less | Comparison::Within => None,
            }
        };
        let bend = |piece: usize| {
            if src.holds(&chain[piece]) || src.holds(&chain[next[piece]]) {
                return None;
            }
            let ((into, before), (out, after)) = (leaves(piece, true)?, leaves(next[piece], false)?);
            let by = taken_out(into, out) * (after - before);
            (!equal_exact(&by, &0.0, "nothing taken out, or no bend at all")).then_some(by)
        };
        let bent = chains_of(next)
            .into_iter()
            .filter_map(|(first, last)| {
                let bends: Vec<(usize, f64)> = (first..=last)
                    .filter_map(|piece| Some((piece - first, bend(piece)?)))
                    .collect();
                (!bends.is_empty()).then(|| {
                    let lengths: Vec<f64> = chain[first..=last].iter().map(|fe| src.whole_length(fe)).collect();
                    Bent {
                        lengths: Lengths::new(first, &lengths),
                        bends,
                    }
                })
            })
            .collect();
        Bends { bent }
    }

    /// Whether the rim has none.
    pub(super) fn are_none(&self) -> bool {
        self.bent.is_empty()
    }

    /// The pieces that end at a joint with one, by their places in the row, each with what is taken out of the slope
    /// there (never 0).
    pub(super) fn joints(&self) -> impl Iterator<Item = (usize, f64)> {
        self.bent
            .iter()
            .flat_map(|bent| bent.bends.iter().map(|&(joint, by)| (bent.lengths.first + joint, by)))
    }

    /// The height over the plane that the bends make at the point of a piece at the parameter t of its edge: what is
    /// taken out of the rim there.
    ///
    /// The place of the point on the chain is its arc length, to the accuracy of the curve's own: a bend is taken out as
    /// a slope by length, and what is left of it by a length that is a little off is a bend again.
    ///
    /// # Preconditions
    /// `src` and `chain` are those the bends were made of; t lies in the range of the edge.
    ///
    /// # Cost
    /// On a chain with a bend one length of a part of the curve and O(bends of the chain).
    pub(super) fn height(&self, src: &MeowSource, chain: &[FillEdge], piece: usize, t: f64) -> f64 {
        let Some((bent, place)) = self.bent.iter().find_map(|b| Some((b, b.lengths.place(piece)?))) else {
            return 0.0;
        };
        let fe = &chain[piece];
        let along = src.length(fe.edge, range(src, fe).0, t) / src.whole_length(fe);
        let at =
            |&(joint, by): &(usize, f64)| -by * bent.lengths.whole * faded(bent.lengths.behind(joint, place, along));
        bent.bends.iter().map(at).sum()
    }
}
