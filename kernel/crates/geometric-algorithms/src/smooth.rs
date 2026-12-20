//! A chain in as few curves as follow it within a tolerance ([`crate::GeometricAlgorithmsChain::smoothed`]): the joints
//! that are none of its shape go, the others stay.
//!
//! A system that fits a curve by cubics through points and tangents leaves a joint at every point, at which the curvature
//! jumps a little and the speed of the parameter much more. Both say how the curve was written down, not what its shape
//! is. A joint between a line and an arc, or a corner, is a joint of the shape. The two are told apart by the C2 cubic
//! that runs by arc length through the ends of all spans of the chain, with the directions of the chain at its own ends:
//!
//! - It depends on the points of the chain only, not on the parameters of its curves.
//! - On spans that resolve a smooth curve, both the chain and the cubic lie within the fourth power of the spans of that
//!   curve, so within a small distance of each other. Beside a jump of the curvature the cubic departs by the jump times
//!   the square of the span.
//! - It has no knots but the ends of the spans, so it never rounds a jump off on spans made shorter for it.
//!
//! The steps:
//!
//! 1. **Corners.** A joint whose sides do not meet within the tolerance, or do not run on tangentially
//!    ([`ChainPiece::joint_with`]), stays.
//! 2. **Ring.** A closed chain without such a joint is one periodic cubic if that follows it. Otherwise its first joint
//!    stays, and it is treated as an open chain from there around.
//! 3. **Run.** The cubic over the pieces between two joints that stay. Where it follows them, it takes their place.
//! 4. **Cut.** Otherwise the joints stay that keep the cubic away ([`blamed`]), and the pieces between them are runs of
//!    their own. A run of one piece is that piece, unchanged.

use std::cmp::Ordering;
use std::ops::Range;
use std::sync::Arc;

use pm_geometry::{ChainPiece, CubicEnds, Curve, CurveChain, CurveEval, FIT_SAMPLES_PER_SPAN, JointKind, NurbsCurve};
use pm_numerics::{compare_exact, larger_exact, largest_exact, part_bounds};

use crate::GeometricAlgorithmsCurve;

/// A span of a curve of the chain with its arc length.
struct Span {
    /// The span, run as its piece.
    part: ChainPiece,
    /// Its arc length, above 0.
    length: f64,
}

/// Why no one cubic takes the place of a run.
enum Parted {
    /// The largest distance between the cubic and the chain along each span of the run, one of them above the
    /// tolerance.
    Departs(Vec<f64>),
    /// The cubic is no regular curve, or two ends of spans coincide: nothing is known about where it departs.
    Irregular,
}

/// The chain with its curves divided into their spans.
struct Spans {
    /// The spans of all pieces, in the direction of travel.
    spans: Vec<Span>,
    /// The index of the first span of every piece, and the number of spans at the end.
    firsts: Vec<usize>,
}

impl Spans {
    /// The spans of `chain`; none where an arc length does not converge.
    fn of(chain: &CurveChain) -> Option<Spans> {
        let (mut spans, mut firsts) = (Vec::new(), vec![0]);
        for piece in chain.pieces() {
            let before = spans.len();
            for w in piece.curve.spans(piece.t0, piece.t1).windows(2) {
                let part = ChainPiece::new(piece.curve.clone(), w[0], w[1], piece.reversed);
                let length = part.length().ok()?;
                spans.push(Span { part, length });
            }
            if piece.reversed {
                spans[before..].reverse();
            }
            firsts.push(spans.len());
        }
        Some(Spans { spans, firsts })
    }

    /// The C2 cubic by arc length through the ends of the spans of `pieces`, periodic if `closed`, if it follows them
    /// within `tol`.
    ///
    /// # Cost
    /// The system of the cubic, and two feet at each of [`FIT_SAMPLES_PER_SPAN`] + 1 places of every span.
    fn followed(&self, pieces: &Range<usize>, closed: bool, tol: f64) -> Result<NurbsCurve, Parted> {
        let spans = &self.spans[self.firsts[pieces.start]..self.firsts[pieces.end]];
        let mut nodes = vec![0.0];
        for span in spans {
            nodes.push(nodes[nodes.len() - 1] + span.length);
        }
        let (first, last) = (&spans[0].part, &spans[spans.len() - 1].part);
        let mut values: Vec<_> = spans.iter().map(|s| s.part.start()).collect();
        let ends = if closed {
            CubicEnds::Closed
        } else {
            values.push(last.end());
            let direction = |piece: &ChainPiece, t: f64| piece.tangent_at(t).normalized();
            CubicEnds::Open([
                direction(first, first.start_parameter()),
                direction(last, last.end_parameter()),
            ])
        };
        let cubic = NurbsCurve::interpolating(&nodes, &values, ends).map_err(|_| Parted::Irregular)?;
        let curve = Curve::Nurbs(Arc::new(cubic.clone()));
        let departures: Vec<f64> = spans
            .iter()
            .zip(nodes.windows(2))
            .map(|(span, w)| departure(&span.part, &curve, (w[0], w[1])))
            .collect();
        if departures.iter().any(|&d| is_above(d, tol)) {
            return Err(Parted::Departs(departures));
        }
        Ok(cubic)
    }
}

/// The largest distance between the span `part` of the chain and `cubic` over `range`, both ways, at places at equal
/// shares of both ranges, the ends among them. Each point is measured to its foot on the other curve, so that a
/// difference of their speeds does not count.
fn departure(part: &ChainPiece, cubic: &Curve, range: (f64, f64)) -> f64 {
    let ts = part_bounds(part.start_parameter(), part.end_parameter(), FIT_SAMPLES_PER_SPAN);
    let ss = part_bounds(range.0, range.1, FIT_SAMPLES_PER_SPAN);
    largest_exact(
        ts.zip(ss).map(|(t, s)| {
            let (on_part, on_cubic) = (part.curve.eval(t), cubic.eval(s));
            let there = cubic.foot_near(on_part, range.0, range.1, s).at.dist(on_part);
            let back = part.curve.foot_near(on_cubic, part.t0, part.t1, t).at.dist(on_cubic);
            larger_exact(there, back, "two distances measured in one way: the larger")
        }),
        0.0,
        "distances measured in one way: the largest of them",
    )
}

/// Whether the measured distance `d` is above the limit `tol`.
fn is_above(d: f64, tol: f64) -> bool {
    compare_exact(
        d,
        tol,
        "a measured distance against the tolerance, which is its limit: at the limit it is kept",
    ) == Ordering::Greater
}

/// The joints inside a run that keep its cubic away, each by the number of pieces of the run before it, rising.
/// `beside` holds per joint the departures of the cubic along the last span before it and along the first one after it.
///
/// The departure beside a joint of the shape dies away over the spans next to it. So a joint is to blame if a span beside
/// it departs by more than `tol` and no joint next to it has a larger departure. The departure at a joint is the larger
/// one of its two spans; two joints at the ends of one span may share it, and the larger sum of both spans decides. Of
/// equal ones the first is to blame. Empty where the cubic departs only along spans without a joint.
fn blamed(beside: &[(f64, f64)], tol: f64) -> Vec<usize> {
    let at: Vec<(f64, f64)> = beside
        .iter()
        .map(|&(before, after)| {
            let larger = larger_exact(before, after, "two departures measured in one way: the larger");
            (larger, before + after)
        })
        .collect();
    let compared = |a: f64, b: f64| {
        compare_exact(
            a,
            b,
            "departures measured in one way, ordered: of equal ones the first joint is to blame",
        )
    };
    let order = |i: usize, j: usize| compared(at[i].0, at[j].0).then(compared(at[i].1, at[j].1));
    (0..at.len())
        .filter(|&i| {
            is_above(at[i].0, tol)
                && (i == 0 || order(i, i - 1) == Ordering::Greater)
                && (i + 1 == at.len() || order(i, i + 1) != Ordering::Less)
        })
        .map(|i| i + 1)
        .collect()
}

/// See [`crate::GeometricAlgorithmsChain::smoothed`].
pub(crate) fn smoothed(chain: &CurveChain, tol: f64) -> CurveChain {
    let pieces = chain.pieces();
    let n = pieces.len();
    if n == 1 {
        return chain.clone();
    }
    let Some(spans) = Spans::of(chain) else {
        return chain.clone();
    };
    let as_piece = |curve: NurbsCurve| {
        let (s0, s1) = curve.knots().range();
        ChainPiece::new(Curve::Nurbs(Arc::new(curve)), s0, s1, false)
    };
    // Whether the piece before piece k runs on into it.
    let runs_on = |k: usize| {
        let (before, after) = (&pieces[(k + n - 1) % n], &pieces[k]);
        before.end().coincides(after.start(), tol) && before.joint_with(after, tol) == JointKind::Tangent
    };
    let corners: Vec<usize> = (1..n).filter(|&k| !runs_on(k)).collect();
    if chain.is_closed()
        && corners.is_empty()
        && runs_on(0)
        && let Ok(ring) = spans.followed(&(0..n), true, tol)
    {
        return CurveChain::new(vec![as_piece(ring)], true);
    }
    // The runs still to settle, the next one last.
    let mut open: Vec<Range<usize>> = Vec::new();
    let cut = |open: &mut Vec<Range<usize>>, run: Range<usize>, joints: &[usize]| {
        let mut end = run.end;
        for start in joints.iter().copied().rev().chain([run.start]) {
            open.push(start..end);
            end = start;
        }
    };
    cut(&mut open, 0..n, &corners);
    let mut settled = Vec::new();
    while let Some(run) = open.pop() {
        if run.len() == 1 {
            settled.push(pieces[run.start].clone());
            continue;
        }
        let joints = match spans.followed(&run, false, tol) {
            Ok(curve) => {
                settled.push(as_piece(curve));
                continue;
            }
            Err(Parted::Departs(departures)) => {
                let first = spans.firsts[run.start];
                let beside: Vec<(f64, f64)> = (run.start + 1..run.end)
                    .map(|k| spans.firsts[k] - first)
                    .map(|span| (departures[span - 1], departures[span]))
                    .collect();
                blamed(&beside, tol).into_iter().map(|k| run.start + k).collect()
            }
            Err(Parted::Irregular) => Vec::new(),
        };
        if joints.is_empty() {
            // No joint is known to be the cause: the run stays as it is.
            settled.extend(pieces[run].iter().cloned());
        } else {
            cut(&mut open, run, &joints);
        }
    }
    let closed = chain.is_closed() && settled.len() > 1;
    CurveChain::new(settled, closed)
}

#[cfg(test)]
#[path = "smooth_tests.rs"]
mod tests;
