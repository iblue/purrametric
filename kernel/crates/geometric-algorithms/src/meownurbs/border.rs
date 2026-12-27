//! The boundary of a fill by its places on the sides of the domain: which point of which piece lies at a parameter of a
//! side. The other way round, from a piece to the domain, is that of the domain itself ([`Setup::uv_at`]).

use std::cmp::Ordering;

use pm_geometry::CurveEval;
use pm_numerics::{Vec3, compare_exact};

use super::{Over, Setup};

/// A step of a piece's table on a side: between its two entries the piece's parameter is linear in that of the side.
#[derive(Clone, Copy, Debug)]
struct Step {
    /// The parameters of the side at its ends, the smaller one first.
    from: f64,
    to: f64,
    /// The piece, and its parameters there.
    piece: usize,
    t: [f64; 2],
}

/// The boundary of a fill over a rectangle or a band, by its sides.
///
/// Invariant: the steps of a side ascend, have a length and lie end to end over its range, round a band over one period
/// from the first one on. Established by [`Border::new`].
pub(super) struct Border<'a> {
    setup: &'a Setup<'a>,
    /// Per axis (0: u, 1: v) the sides along it, at the start of the other axis and at its end.
    sides: [[Vec<Step>; 2]; 2],
    /// The period of u over a band.
    period: Option<f64>,
}

impl<'a> Border<'a> {
    /// The boundary of the fill `setup`; none over a plane, where no side of the domain is one of the boundary.
    ///
    /// # Cost
    /// O(n log n) for the n steps of the pieces' tables.
    pub(super) fn new(setup: &'a Setup<'a>) -> Option<Border<'a>> {
        // per piece its table, its axis and the end of the other axis at which it lies
        type Piece<'t> = (&'t [(f64, f64)], usize, usize);
        let (pieces, period): (Vec<Piece<'_>>, Option<f64>) = match &setup.over {
            Over::Plane => return None,
            // (the sides of a rectangle run on from the first one, along u at v = 0, counter-clockwise)
            Over::Rectangle(sides) => {
                let of = |(table, &side): (&'a Vec<(f64, f64)>, &usize)| {
                    let (axis, end) = [(0, 0), (1, 1), (0, 1), (1, 0)][side];
                    (&table[..], axis, end)
                };
                (sides.table.iter().zip(&sides.side).map(of).collect(), None)
            }
            Over::Band(band) => {
                let of = |(piece, table): (usize, &'a Vec<(f64, f64)>)| (&table[..], 0, usize::from(band.of_b(piece)));
                (band.tables().iter().enumerate().map(of).collect(), Some(band.l))
            }
        };
        let mut sides = [0, 1].map(|_| [0, 1].map(|_| Vec::new()));
        for (piece, (table, axis, end)) in pieces.into_iter().enumerate() {
            let place = |t: f64| {
                let q = setup.uv_at(piece, t);
                if axis == 0 { q.x } else { q.y }
            };
            for pair in table.windows(2) {
                let t = [pair[0].0, pair[1].0];
                let (a, b) = (place(t[0]), place(t[1]));
                let (from, to, t) = match compare_exact(a, b, "places of one table, which rise or fall along it") {
                    Ordering::Less => (a, b, t),
                    Ordering::Greater => (b, a, [t[1], t[0]]),
                    Ordering::Equal => continue,
                };
                let moved = period.map_or(0.0, |l| from - from.rem_euclid(l));
                sides[axis][end].push(Step {
                    from: from - moved,
                    to: to - moved,
                    piece,
                    t,
                });
            }
        }
        for steps in sides.iter_mut().flatten() {
            steps.sort_by(|a, b| compare_exact(a.from, b.from, "starts of steps, kept in the order they rise"));
        }
        Some(Border { setup, sides, period })
    }

    /// The point of the boundary on a side along `axis`, at the start of the other axis (0) or at its end (1), at the
    /// parameter `at` of the side; beyond its range the point at the end of it.
    ///
    /// # Preconditions
    /// Along v the domain is a rectangle.
    ///
    /// # Cost
    /// O(log n) and a point of a curve.
    pub(super) fn point(&self, axis: usize, end: usize, at: f64) -> Vec3 {
        let steps = &self.sides[axis][end];
        let at = self.period.map_or(at, |l| at.rem_euclid(l));
        let after = steps.partition_point(|step| {
            compare_exact(step.from, at, "a parameter against the starts of the steps of its side") != Ordering::Greater
        });
        // (before the first step round a band lies the last one, a period on)
        let (step, at) = match (after, self.period) {
            (0, Some(l)) => (&steps[steps.len() - 1], at + l),
            _ => (&steps[after.saturating_sub(1)], at),
        };
        let share = ((at - step.from) / (step.to - step.from)).clamp(0.0, 1.0);
        let t = step.t[0] + (step.t[1] - step.t[0]) * share;
        self.setup.src.curve(self.setup.chain[step.piece].edge).eval(t)
    }
}
