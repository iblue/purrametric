//! One direction of a NURBS, the parameter of a curve or one of the two of a surface: its knots and the extension at
//! its ends, divided into pieces (the ray and the transition of the extension at each end, the knot intervals) and
//! into spans (the knot intervals divided into equal parts, each transition and each ray one span). The curve and the
//! surface divide their directions with the same code, so that both have the same pieces and spans for the same knots.

use std::cmp::Ordering;

use pm_numerics::{
    Comparison, Range, clamp_exact, compare_exact, compare_parameters, is_sliver, larger_exact, part_at, part_bound,
    same_parameter, smaller_exact,
};

use crate::knots::KnotVector;
use crate::periodic::{periods_between, periods_up_to};
use crate::singularity::C2_JOINT_ORDER;

/// An end of a direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum End {
    /// The start of the range.
    Min,
    /// The end of the range.
    Max,
}

impl End {
    /// +1 at the end Max, −1 at Min: the sign of s against the parameter.
    pub(crate) fn sign(self) -> f64 {
        match self {
            End::Min => -1.0,
            End::Max => 1.0,
        }
    }

    /// 0 at Min, 1 at Max: the index of the end in arrays per end.
    pub(crate) fn index(self) -> usize {
        match self {
            End::Min => 0,
            End::Max => 1,
        }
    }
}

/// The kind of a piece of one direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Kind {
    /// A knot interval of the range, by the index of its span.
    Interval(usize),
    /// The transition of the extension at an end.
    Transition(End),
    /// The ray of the extension at an end.
    Ray(End),
}

/// A piece of one direction over a part [lo, hi] of the parameter (a ray may reach to ±∞), in the period `turn`
/// periods from the range of the knots; `shift` = `turn` · period brings the part back into the range.
///
/// Invariant: lo ≤ hi; `turn` and `shift` are 0 in an open direction. Established by [`Axis::pieces`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Piece {
    pub(crate) kind: Kind,
    pub(crate) lo: f64,
    pub(crate) hi: f64,
    pub(crate) turn: f64,
    pub(crate) shift: f64,
}

impl Piece {
    /// True if both ends are finite.
    pub(crate) fn is_bounded(&self) -> bool {
        self.lo.is_finite() && self.hi.is_finite()
    }

    /// The part in the range of the knots (moved back by the shift).
    pub(crate) fn part(&self) -> (f64, f64) {
        (self.lo - self.shift, self.hi - self.shift)
    }

    /// The same piece over a representative part of unit length at the finite end of an unbounded ray: a ray is
    /// linear in its parameter, so this part tells everything about its direction.
    pub(crate) fn representative(&self) -> Piece {
        match (self.lo.is_finite(), self.hi.is_finite()) {
            (true, false) => Piece {
                hi: self.lo + 1.0,
                ..*self
            },
            (false, true) => Piece {
                lo: self.hi - 1.0,
                ..*self
            },
            _ => *self,
        }
    }
}

/// Where a parameter lies in its direction.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Place {
    /// In the range of the knots (periodic: reduced).
    Inside(f64),
    /// In the extension at `end`, s beyond the end of the range.
    Beyond(End, f64),
}

/// One direction of a NURBS: its knots and per end the length ℓ of the transition of the extension, empty where the
/// direction is not continued (periodic, a pole of a surface, or a bounded end of a curve).
///
/// Invariant: a periodic direction has no transitions; every length is positive. Established by its creator, the curve
/// or the surface, from the widths of the knot intervals at the ends.
///
/// # Cost
/// A reference and two optional lengths, 40 bytes, built on the stack for each use.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Axis<'a> {
    pub(crate) knots: &'a KnotVector,
    pub(crate) transition: [Option<f64>; 2],
}

impl Axis<'_> {
    /// The range of the knots.
    pub(crate) fn range(&self) -> (f64, f64) {
        self.knots.range()
    }

    /// The parameter at an end of the range.
    pub(crate) fn end(&self, end: End) -> f64 {
        let (lo, hi) = self.range();
        match end {
            End::Min => lo,
            End::Max => hi,
        }
    }

    /// The length ℓ of the transition at `end`.
    ///
    /// # Preconditions
    /// The end is continued.
    pub(crate) fn ell(&self, end: End) -> f64 {
        self.transition[end.index()].expect("the end is continued")
    }

    /// Where t lies: in the range (periodic: reduced, an end of an open range included) or beyond an end. A t beyond an
    /// end that is not continued by at most the parameter resolution is that end: parameters within the resolution of
    /// each other are the same parameter, and a curve in the parameter plane that ends at the pole reaches it rounded,
    /// as does a parameter computed for the end of a bounded curve.
    ///
    /// # Preconditions
    /// t lies in the range, within the parameter resolution of it, or beyond an end that is continued: beyond a pole of
    /// a surface and beyond a bounded end of a curve nothing is defined.
    pub(crate) fn place(&self, t: f64) -> Place {
        if self.knots.is_periodic() {
            return Place::Inside(self.knots.reduce(t));
        }
        let (lo, hi) = self.range();
        // The extension continues the curve at the ends with C2: at an end either side gives its value.
        let (end, s) = if compare_exact(
            t,
            hi,
            "a parameter against an end of the range, at which the extension continues",
        ) == Ordering::Greater
        {
            (End::Max, t - hi)
        } else if compare_exact(
            t,
            lo,
            "a parameter against an end of the range, at which the extension continues",
        ) == Ordering::Less
        {
            (End::Min, lo - t)
        } else {
            return Place::Inside(t);
        };
        if self.transition[end.index()].is_none() && same_parameter(t, self.end(end)) {
            return Place::Inside(self.end(end));
        }
        assert!(
            self.transition[end.index()].is_some(),
            "a NURBS is evaluated beyond an end it is not continued at (a pole, a bounded end), got the parameter {t} \
             outside [{lo}, {hi}]"
        );
        Place::Beyond(end, s)
    }

    /// [t0, t1] held at each end of the range that is not continued (a bounded end, a pole): beyond it the curve has
    /// no piece, and what of the range lies beyond it is that end. Unchanged where the direction is periodic or both
    /// ends are continued.
    ///
    /// # Preconditions
    /// t0 ≤ t1.
    ///
    /// # Cost
    /// O(1).
    fn held_part(&self, t0: f64, t1: f64) -> (f64, f64) {
        if self.knots.is_periodic() {
            return (t0, t1);
        }
        let (lo, hi) = self.range();
        let after_lo = |t: f64| {
            larger_exact(
                t,
                lo,
                "a range against the start of the knots that holds it, which a tie leaves where it is",
            )
        };
        let before_hi = |t: f64| {
            smaller_exact(
                t,
                hi,
                "a range against the end of the knots that holds it, which a tie leaves where it is",
            )
        };
        let (mut a, mut b) = (t0, t1);
        if self.transition[End::Min.index()].is_none() {
            (a, b) = (after_lo(a), after_lo(b));
        }
        if self.transition[End::Max.index()].is_none() {
            (a, b) = (before_hi(a), before_hi(b));
        }
        (a, b)
    }

    /// Visits the pieces over [t0, t1] in the order of t: periodic the knot intervals of each period the range
    /// meets; open the ray and the transition at the start, the knot intervals, the transition and the ray at the
    /// end, each where the end is continued. A range of zero width meets every piece that holds its point, at the end
    /// of a piece both pieces there. A sliver ([`is_sliver`]) is left out unless the range is that short itself:
    /// its points lie within the resolution of the end of the piece next to it. Where every piece of the range is a
    /// sliver (a range that takes in a knot by a rounding to either side), no piece next to them holds their points,
    /// and the slivers are visited after all. Beyond an end that is not continued
    /// there is no piece: the range is held at that end first ([`Axis::held_part`]), so that a range whose part within
    /// the knots is a sliver, or that lies beyond such an end within the parameter resolution, is that short itself and
    /// visits its piece at the end, instead of none.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    ///
    /// # Cost
    /// O(1) per piece, no allocation.
    pub(crate) fn pieces(&self, t0: f64, t1: f64, mut visit: impl FnMut(Piece)) {
        assert!(
            compare_exact(t0, t1, "the ends of a range as given, checked as the precondition") != Ordering::Greater,
            "a range runs upwards, got [{t0}, {t1}]"
        );
        let (t0, t1) = self.held_part(t0, t1);
        let short = is_sliver(t0, t1);
        // The slivers left out, at most one at each end of the range, in their order; visited where nothing else is.
        let mut held: [Option<Piece>; 2] = [None, None];
        let mut visited = false;
        let mut visit_some = |p: Piece| {
            if short || !is_sliver(p.lo, p.hi) {
                visited = true;
                visit(p);
            } else if held[0].is_none() {
                held[0] = Some(p);
            } else {
                held[1] = Some(p);
            }
        };
        self.visit_pieces(t0, t1, &mut visit_some);
        if !visited {
            for p in held.into_iter().flatten() {
                visit(p);
            }
        }
    }

    /// The pieces of [`Axis::pieces`] over the held part [t0, t1], slivers included.
    fn visit_pieces(&self, t0: f64, t1: f64, mut visit: impl FnMut(Piece)) {
        if let Some(period) = self.knots.period() {
            assert!(
                t0.is_finite() && t1.is_finite(),
                "the pieces of a periodic direction over a finite range, got [{t0}, {t1}]"
            );
            let (k0, _) = self.range();
            let mut turn = periods_up_to(k0, t0, period);
            loop {
                let base = k0 + turn * period;
                if let Some(part) = Range::new(t0, t1).meet_exact(Range::new(base, base + period)) {
                    self.intervals(part.lo(), part.hi(), turn, turn * period, &mut visit);
                }
                turn += 1.0;
                if compare_exact(
                    k0 + turn * period,
                    t1,
                    "a range against the bounds of its pieces: one it meets in a rounding is a sliver, left out",
                ) != Ordering::Less
                {
                    break;
                }
            }
            return;
        }
        let (lo, hi) = self.range();
        let piece = |kind: Kind, lo: f64, hi: f64| Piece {
            kind,
            lo,
            hi,
            turn: 0.0,
            shift: 0.0,
        };
        let before = |a: f64, b: f64| {
            compare_exact(
                a,
                b,
                "a range against the bounds of its pieces: one it meets in a rounding is a sliver, left out",
            ) == Ordering::Less
        };
        let inner_lo = |a: f64, b: f64| {
            larger_exact(
                a,
                b,
                "bounds of a range and a piece, the inner of which bounds the part; a tie changes nothing",
            )
        };
        let inner_hi = |a: f64, b: f64| {
            smaller_exact(
                a,
                b,
                "bounds of a range and a piece, the inner of which bounds the part; a tie changes nothing",
            )
        };
        // A piece [x, y] meets a range of positive width where they overlap by a positive width, and a range of zero
        // width where it holds its point: at the end of a piece, both pieces there, as for the knot intervals.
        let meets = |x: f64, y: f64| match compare_exact(t0, t1, "the ends of a range as held, in order") {
            Ordering::Less => before(x, t1) && before(t0, y),
            Ordering::Equal => !before(t0, x) && !before(y, t1),
            Ordering::Greater => unreachable!("a range is held in order"),
        };
        if let Some(l) = self.transition[End::Min.index()] {
            if meets(f64::NEG_INFINITY, lo - l) {
                visit(piece(Kind::Ray(End::Min), t0, inner_hi(t1, lo - l)));
            }
            if meets(lo - l, lo) {
                visit(piece(
                    Kind::Transition(End::Min),
                    inner_lo(t0, lo - l),
                    inner_hi(t1, lo),
                ));
            }
        }
        if !before(t1, lo) && !before(hi, t0) {
            self.intervals(inner_lo(t0, lo), inner_hi(t1, hi), 0.0, 0.0, &mut visit);
        }
        if let Some(l) = self.transition[End::Max.index()] {
            if meets(hi, hi + l) {
                visit(piece(
                    Kind::Transition(End::Max),
                    inner_lo(t0, hi),
                    inner_hi(t1, hi + l),
                ));
            }
            if meets(hi + l, f64::INFINITY) {
                visit(piece(Kind::Ray(End::Max), inner_lo(t0, hi + l), t1));
            }
        }
    }

    /// Visits the knot intervals meeting [a, b] in the period `turn` periods (`shift` in the parameter) from the
    /// range of the knots, each cut to [a, b]: those that overlap a range of positive width by a positive width, and
    /// every one that holds the point of a range of zero width, at a knot both intervals there.
    pub(crate) fn intervals(&self, a: f64, b: f64, turn: f64, shift: f64, visit: &mut impl FnMut(Piece)) {
        for (span, x0, y0) in self.knots.intervals_from(a - shift) {
            let (x, y) = (x0 + shift, y0 + shift);
            // An interval that ends where a range of positive width starts meets it in a point only.
            let (ends_at_a, ends_by_b) = (
                compare_exact(
                    y,
                    a,
                    "a range against the bounds of its pieces: one it meets in a rounding is a sliver, left out",
                ),
                compare_exact(
                    y,
                    b,
                    "a range against the bounds of its pieces: one it meets in a rounding is a sliver, left out",
                ),
            );
            let starts_after_b = compare_exact(
                x,
                b,
                "a range against the bounds of its pieces: one it meets in a rounding is a sliver, left out",
            ) == Ordering::Greater;
            let positive = compare_exact(a, b, "the ends of a range as given: one of positive width") == Ordering::Less;
            if ends_at_a == Ordering::Less || starts_after_b || (ends_at_a == Ordering::Equal && positive) {
                continue;
            }
            let (lo, hi) = Range::new(a, b).inner_ends(Range::new(x, y));
            visit(Piece {
                kind: Kind::Interval(span),
                lo,
                hi,
                turn,
                shift,
            });
            // The interval after one that ends where the range ends meets a range of zero width there as well.
            if ends_by_b == Ordering::Greater || (ends_by_b == Ordering::Equal && positive) {
                break;
            }
        }
    }

    /// The bound on derivative k controls the variation of its predecessor
    /// if every join between the pieces has order at least k. Use the same
    /// pieces as the hodographs, including the treatment of slivers. The
    /// joints of a complete period include the seam when crossed.
    ///
    /// # Preconditions
    /// The range is ordered and finite on a periodic direction.
    ///
    /// # Cost
    /// One pass over the pieces in at most one period and one knot
    /// lookup per join. No allocations.
    pub(crate) fn continuous_below(&self, k: usize, t0: f64, t1: f64) -> bool {
        let mut holds = true;
        let mut check = |a, b| self.visit_joints(a, b, |_, order| holds &= order >= k);
        let full = self.knots.period().is_some_and(|p| {
            compare_exact(
                t1,
                t0 + p,
                "the next copy of the lower end strictly inside the given interval",
            ) == Ordering::Greater
        });
        if full {
            let (lo, hi) = self.range();
            check(lo, hi);
        } else {
            let mut first = true;
            self.pieces(t0, t1, |piece| {
                if compare_exact(piece.lo, piece.hi, "the ends of a piece as cut from the range") == Ordering::Less {
                    if !first {
                        check(piece.lo, piece.lo);
                    }
                    first = false;
                }
            });
        }
        holds
    }

    /// The joins of the pieces of the direction in [t0, t1] (closed, exact), ascending, each with the order of the
    /// derivatives that may jump there: every inner knot of an open direction and every knot of a periodic one (in
    /// every period the range meets) with p − m + 1, the B-spline of degree p being C^(p − m) at a knot of multiplicity
    /// m; at each continued end of an open direction the end of the range and the end of its transition with
    /// [`C2_JOINT_ORDER`], the extension joining C2 at both. The ends of an open direction that is not continued (a
    /// pole of a surface) are ends of the domain, no joins.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    ///
    /// # Cost
    /// O(knots + joins in the range), one allocation for the result.
    pub(crate) fn joints(&self, t0: f64, t1: f64) -> Vec<(f64, usize)> {
        let mut out = Vec::new();
        self.visit_joints(t0, t1, |k, order| out.push((k, order)));
        out
    }

    /// The same joints as [`Axis::joints`], in order, without allocating
    /// the result. Search the relevant range of distinct knots in each period.
    ///
    /// # Preconditions
    /// t0 ≤ t1. Both ends are finite on a periodic direction.
    pub(crate) fn visit_joints<F: FnMut(f64, usize)>(&self, t0: f64, t1: f64, mut visit: F) {
        let p = self.knots.degree();
        let knots = self.knots.knots();
        let same = |a: f64, b: f64| {
            compare_exact(
                a,
                b,
                "knots of one vector, exact: equal knots are one knot of higher multiplicity",
            ) == Ordering::Equal
        };
        let before = |x: f64, y: f64| {
            compare_exact(x, y, "a join of the definition against an end of the range as given") == Ordering::Less
        };
        let distinct = |part: &[f64], wrapped: usize, shift: f64, visit: &mut F| {
            let start = part.partition_point(|&k| before(k + shift, t0));
            let end = part.partition_point(|&k| !before(t1, k + shift));
            for group in part[start..end].chunk_by(|&a, &b| same(a, b)) {
                let m = group.len() + if same(group[0], part[0]) { wrapped } else { 0 };
                visit(group[0] + shift, p + 1 - m);
            }
        };
        if let Some(period) = self.knots.period() {
            let n = knots.len() - 1;
            // The knots equal to k_N at the end of the period are the knot k_0 one period on.
            let wrapped = knots[..n].iter().rev().take_while(|&&k| same(k, knots[n])).count();
            let (k0, _) = self.range();
            let mut turn = periods_up_to(k0, t0, period);
            while !before(t1, k0 + turn * period) {
                distinct(&knots[..n - wrapped], wrapped, turn * period, &mut visit);
                turn += 1.0;
            }
            return;
        }
        let (lo, hi) = self.range();
        let within = |&x: &f64| !before(x, t0) && !before(t1, x);
        if let Some(l) = self.transition[End::Min.index()] {
            for at in [lo - l, lo].into_iter().filter(within) {
                visit(at, C2_JOINT_ORDER);
            }
        }
        distinct(&knots[p + 1..self.knots.count()], 0, 0.0, &mut visit);
        if let Some(l) = self.transition[End::Max.index()] {
            for at in [hi, hi + l].into_iter().filter(within) {
                visit(at, C2_JOINT_ORDER);
            }
        }
    }

    /// The boundaries of the spans in [t0, t1], ascending, with t0 and t1: the knot intervals divided into
    /// [`KnotVector::parts_per_interval`] equal parts (periodic in every period), each transition and each ray of an
    /// open direction one span.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    ///
    /// # Cost
    /// O(spans in the range); one allocation for a range within one knot interval, further ones as the result grows
    /// beyond that.
    pub(crate) fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        let m = self.knots.parts_per_interval();
        // A range within one knot interval has t0, at most its m boundaries and t1.
        let mut spans = Vec::with_capacity(m + 2);
        spans.push(t0);
        // A boundary within the parameter resolution of an end of the range would leave a sliver (see
        // [`is_sliver`]); it is none, and the end is the end.
        let mut keep = |b: f64| match (compare_parameters(b, t0), compare_parameters(b, t1)) {
            (Comparison::Greater, Comparison::Less) => spans.push(b),
            (Comparison::Less | Comparison::Within, _) | (_, Comparison::Within | Comparison::Greater) => {}
        };
        self.pieces(t0, t1, |p| match p.kind {
            // The end of an interval is the start of the next piece, or not below t1.
            Kind::Interval(span) => {
                let (a, b) = (self.knots.knot(span as isize), self.knots.knot(span as isize + 1));
                for k in 0..m {
                    keep(part_bound(a, b, m, k) + p.shift);
                }
            }
            Kind::Transition(end) => {
                let e = self.end(end);
                keep(e);
                keep(e + end.sign() * self.ell(end));
            }
            Kind::Ray(_) => {}
        });
        // The boundaries after t0, which the transition before the data gives in falling order.
        spans[1..].sort_by(|a, b| {
            compare_exact(
                *a,
                *b,
                "boundaries of spans sorted exactly, an order with a tolerance would not be transitive",
            )
        });
        if compare_exact(
            t1,
            t0,
            "the ends of a range as given: one of no width is a single place",
        ) == Ordering::Greater
        {
            spans.push(t1);
        }
        spans.dedup();
        spans
    }

    /// The span that contains t, as [`Axis::spans`] divides the direction: its bounds, ±∞ on a ray; on the boundary
    /// of two the one that begins there. Beyond an end that is not continued (a pole) no span contains t: the span at
    /// that end, because a search that starts there, predicted beyond the surface, measures its window by it.
    ///
    /// # Preconditions
    /// t is not NaN.
    ///
    /// # Cost
    /// O(log knots), no allocation.
    pub(crate) fn span_at(&self, t: f64) -> (f64, f64) {
        let m = self.knots.parts_per_interval();
        let inside = |r: f64| {
            let span = self.knots.span(r) as isize;
            part_at(self.knots.knot(span), self.knots.knot(span + 1), m, r)
        };
        if let Some(period) = self.knots.period() {
            let r = self.knots.reduce(t);
            let shift = periods_between(r, t, period) * period;
            let (lo, hi) = inside(r);
            return (lo + shift, hi + shift);
        }
        let (lo, hi) = self.range();
        // On the boundary of two spans the one that begins there, by the contract: exact.
        let from = |t: f64, b: f64| {
            compare_exact(
                t,
                b,
                "a parameter on the boundary of two spans is in the one that begins there",
            ) != Ordering::Less
        };
        if let Some(l) = self.transition[End::Max.index()]
            && from(t, hi)
        {
            let far = hi + l;
            return if from(t, far) { (far, f64::INFINITY) } else { (hi, far) };
        }
        if let Some(l) = self.transition[End::Min.index()]
            && !from(t, lo)
        {
            let far = lo - l;
            return if from(t, far) {
                (far, lo)
            } else {
                (f64::NEG_INFINITY, far)
            };
        }
        inside(clamp_exact(
            t,
            lo,
            hi,
            "a parameter beyond an end that is not continued belongs to the span at that end",
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A cubic with the inner knots 1, 2.5 and 3 over [0, 4], continued by transitions of 1 at both ends.
    fn open() -> KnotVector {
        let k = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.5, 3.0, 4.0, 4.0, 4.0, 4.0];
        KnotVector::new(3, k, false).expect("valid knots")
    }

    /// A periodic cubic with the knots 0, 1, 2, 3, 4, 5 over one period.
    fn periodic() -> KnotVector {
        KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0], true).expect("valid knots")
    }

    #[test]
    fn a_range_about_an_end_that_is_not_continued_visits_the_piece_at_that_end() {
        // The general case: a range within the knots visits its intervals. The special one: a range about an end that
        // is not continued, whose part within is a sliver, and one beyond that end within the resolution, each visit
        // the interval at that end over the end alone, where they visited nothing before.
        let knots = open();
        let axis = Axis {
            knots: &knots,
            transition: [None, None],
        };
        let parts = |t0: f64, t1: f64| {
            let mut out = Vec::new();
            axis.pieces(t0, t1, |p| out.push((p.kind, p.lo, p.hi)));
            out
        };
        assert_eq!(parts(0.5, 2.0).len(), 2);
        let reach = pm_numerics::parameter_resolution_at(4.0);
        assert_eq!(
            parts(4.0 - reach, 4.0 + reach),
            vec![(Kind::Interval(6), 4.0 - reach, 4.0)]
        );
        assert_eq!(
            parts(4.0 + reach / 4.0, 4.0 + reach / 2.0),
            vec![(Kind::Interval(6), 4.0, 4.0)]
        );
        assert_eq!(parts(-reach, -reach / 2.0), vec![(Kind::Interval(3), 0.0, 0.0)]);
    }

    #[test]
    fn a_range_of_slivers_about_a_knot_visits_them_where_nothing_else_holds_their_points() {
        // The general case: a sliver beside a wide part is left out, the part beside it holds its points. The special
        // one: a range that takes in an inner knot by a sliver to each side, wider than a sliver itself, has no wide
        // part, and visits both slivers instead of none.
        let knots = open();
        let axis = Axis {
            knots: &knots,
            transition: [None, None],
        };
        let parts = |t0: f64, t1: f64| {
            let mut out = Vec::new();
            axis.pieces(t0, t1, |p| out.push((p.kind, p.lo, p.hi)));
            out
        };
        let sliver = pm_numerics::parameter_resolution_at(1.0) / 2.0;
        assert_eq!(parts(1.0 - sliver, 2.0), vec![(Kind::Interval(4), 1.0, 2.0)]);
        let about = 1.5 * sliver;
        assert!(!is_sliver(1.0 - about, 1.0 + about) && is_sliver(1.0 - about, 1.0));
        assert_eq!(
            parts(1.0 - about, 1.0 + about),
            vec![
                (Kind::Interval(3), 1.0 - about, 1.0),
                (Kind::Interval(4), 1.0, 1.0 + about)
            ]
        );
    }

    #[test]
    fn beyond_an_end_that_is_not_continued_the_span_is_the_one_at_that_end() {
        let knots = open();
        let axis = Axis {
            knots: &knots,
            transition: [None, None],
        };
        assert_eq!(axis.span_at(-3.0), axis.span_at(0.0));
        assert_eq!(axis.span_at(7.0), axis.span_at(4.0));
    }

    #[test]
    fn the_joins_of_an_open_direction_are_its_inner_knots_and_the_ends_of_its_extension() {
        let knots = open();
        let axis = continued(&knots);
        // A cubic is C2 at a simple knot: the third derivative may jump; the extension joins C2.
        assert_eq!(
            axis.joints(-5.0, 9.0),
            vec![(-1.0, 3), (0.0, 3), (1.0, 3), (2.5, 3), (3.0, 3), (4.0, 3), (5.0, 3)]
        );
        assert_eq!(axis.joints(1.0, 2.5), vec![(1.0, 3), (2.5, 3)]);
        let bare = Axis {
            knots: &knots,
            transition: [None, None],
        };
        assert_eq!(bare.joints(0.0, 4.0), vec![(1.0, 3), (2.5, 3), (3.0, 3)]);
    }

    #[test]
    fn a_double_knot_of_a_quintic_lets_the_fifth_derivative_jump_and_a_periodic_direction_repeats_its_knots() {
        let k = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 2.0, 3.0, 3.0, 3.0, 3.0, 3.0, 3.0];
        let quintic = KnotVector::new(5, k, false).expect("valid knots");
        let axis = Axis {
            knots: &quintic,
            transition: [None, None],
        };
        assert_eq!(axis.joints(0.0, 3.0), vec![(2.0, 4)]);
        let knots = periodic();
        let axis = Axis {
            knots: &knots,
            transition: [None, None],
        };
        let at: Vec<(f64, usize)> = axis.joints(4.0, 11.0);
        assert_eq!(
            at,
            vec![
                (4.0, 3),
                (5.0, 3),
                (6.0, 3),
                (7.0, 3),
                (8.0, 3),
                (9.0, 3),
                (10.0, 3),
                (11.0, 3)
            ]
        );
    }

    fn continued(knots: &KnotVector) -> Axis<'_> {
        Axis {
            knots,
            transition: [Some(1.0), Some(1.0)],
        }
    }

    fn kinds(axis: &Axis, t0: f64, t1: f64) -> Vec<(Kind, f64, f64, f64)> {
        let mut out = Vec::new();
        axis.pieces(t0, t1, |p| out.push((p.kind, p.lo, p.hi, p.turn)));
        out
    }

    #[test]
    fn an_open_direction_has_rays_transitions_and_intervals_in_order() {
        let k = open();
        let axis = continued(&k);
        assert_eq!(
            kinds(&axis, f64::NEG_INFINITY, 1.5),
            vec![
                (Kind::Ray(End::Min), f64::NEG_INFINITY, -1.0, 0.0),
                (Kind::Transition(End::Min), -1.0, 0.0, 0.0),
                (Kind::Interval(3), 0.0, 1.0, 0.0),
                (Kind::Interval(4), 1.0, 1.5, 0.0),
            ]
        );
        assert_eq!(
            kinds(&axis, 3.5, 6.0),
            vec![
                (Kind::Interval(6), 3.5, 4.0, 0.0),
                (Kind::Transition(End::Max), 4.0, 5.0, 0.0),
                (Kind::Ray(End::Max), 5.0, 6.0, 0.0),
            ]
        );
        // Not continued at a pole: the intervals only.
        let bare = Axis {
            knots: &k,
            transition: [None, None],
        };
        assert_eq!(kinds(&bare, 0.0, 1.0), vec![(Kind::Interval(3), 0.0, 1.0, 0.0)]);
    }

    #[test]
    fn a_range_of_zero_width_visits_every_piece_that_holds_its_point() {
        let k = open();
        let axis = continued(&k);
        let point = |t: f64| kinds(&axis, t, t);
        // The general case: a point inside a piece visits that piece.
        assert_eq!(point(-3.0), vec![(Kind::Ray(End::Min), -3.0, -3.0, 0.0)]);
        assert_eq!(point(4.5), vec![(Kind::Transition(End::Max), 4.5, 4.5, 0.0)]);
        // At the end of a piece both pieces there: a ray and its transition, a transition and the first or last knot
        // interval, two knot intervals.
        assert_eq!(
            point(-1.0),
            vec![
                (Kind::Ray(End::Min), -1.0, -1.0, 0.0),
                (Kind::Transition(End::Min), -1.0, -1.0, 0.0),
            ]
        );
        assert_eq!(
            point(5.0),
            vec![
                (Kind::Transition(End::Max), 5.0, 5.0, 0.0),
                (Kind::Ray(End::Max), 5.0, 5.0, 0.0),
            ]
        );
        assert_eq!(
            point(0.0),
            vec![
                (Kind::Transition(End::Min), 0.0, 0.0, 0.0),
                (Kind::Interval(3), 0.0, 0.0, 0.0),
            ]
        );
        assert_eq!(
            point(4.0),
            vec![
                (Kind::Interval(6), 4.0, 4.0, 0.0),
                (Kind::Transition(End::Max), 4.0, 4.0, 0.0),
            ]
        );
        assert_eq!(
            point(2.5),
            vec![(Kind::Interval(4), 2.5, 2.5, 0.0), (Kind::Interval(5), 2.5, 2.5, 0.0)]
        );
    }

    #[test]
    fn a_boundary_of_spans_a_rounding_beside_an_end_of_the_range_is_none() {
        let k = open();
        let axis = continued(&k);
        let rounding = 0.5 * pm_numerics::parameter_resolution_at(1.0);
        assert_eq!(axis.spans(1.0 - rounding, 2.0), vec![1.0 - rounding, 2.0]);
        assert_eq!(axis.spans(0.5, 1.0 + rounding), vec![0.5, 1.0 + rounding]);
        // The general case: a boundary farther inside is one.
        assert_eq!(axis.spans(0.5, 2.0), vec![0.5, 1.0, 2.0]);
    }

    #[test]
    fn a_periodic_direction_has_its_intervals_in_every_period() {
        let k = periodic();
        let axis = Axis {
            knots: &k,
            transition: [None, None],
        };
        let pieces = kinds(&axis, 3.5, 6.5);
        assert_eq!(
            pieces,
            vec![
                (Kind::Interval(3), 3.5, 4.0, 0.0),
                (Kind::Interval(4), 4.0, 5.0, 0.0),
                (Kind::Interval(0), 5.0, 6.0, 1.0),
                (Kind::Interval(1), 6.0, 6.5, 1.0),
            ]
        );
        // A range of one point on a boundary of knot intervals: both intervals there, here across the start of the
        // period.
        assert_eq!(
            kinds(&axis, -1.0, -1.0),
            vec![
                (Kind::Interval(3), -1.0, -1.0, -1.0),
                (Kind::Interval(4), -1.0, -1.0, -1.0)
            ]
        );
    }

    #[test]
    fn the_span_at_a_parameter_is_one_of_the_spans() {
        // The special case (the span at t) against the general one (the spans over a window around t).
        let (o, p) = (open(), periodic());
        let axes = [
            continued(&o),
            Axis {
                knots: &p,
                transition: [None, None],
            },
        ];
        for axis in &axes {
            let (w0, w1) = (-3.0, 8.0);
            let spans = axis.spans(w0, w1);
            for i in 0..110 {
                let t = w0 + (w1 - w0) * i as f64 / 110.0;
                let (lo, hi) = axis.span_at(t);
                assert!(lo <= t && t < hi, "{t} in [{lo}, {hi}]");
                let inner = spans
                    .windows(2)
                    .find(|w| w[0] <= t && t < w[1])
                    .expect("the window holds t");
                assert_eq!((lo.max(w0), hi.min(w1)), (inner[0], inner[1]), "at {t}");
            }
        }
        assert_eq!(
            axes[0].spans(-2.0, 6.0),
            vec![-2.0, -1.0, 0.0, 1.0, 2.5, 3.0, 4.0, 5.0, 6.0]
        );
        assert_eq!(axes[0].span_at(4.0), (4.0, 5.0));
        assert_eq!(axes[0].span_at(-1.0), (-1.0, 0.0));
        assert_eq!(axes[0].span_at(-7.0), (f64::NEG_INFINITY, -1.0));
        assert_eq!(axes[1].span_at(6.5), (6.0, 7.0));
    }

    #[test]
    fn a_place_is_inside_or_beyond_an_end() {
        let (o, p) = (open(), periodic());
        let axis = continued(&o);
        assert!(matches!(axis.place(2.0), Place::Inside(t) if t == 2.0));
        assert!(matches!(axis.place(4.0), Place::Inside(t) if t == 4.0));
        assert!(matches!(axis.place(5.5), Place::Beyond(End::Max, s) if s == 1.5));
        assert!(matches!(axis.place(-0.5), Place::Beyond(End::Min, s) if s == 0.5));
        let around = Axis {
            knots: &p,
            transition: [None, None],
        };
        assert!(matches!(around.place(6.5), Place::Inside(t) if t == 1.5));
    }

    #[test]
    fn a_ray_is_represented_by_a_unit_part_at_its_finite_end() {
        let ray = Piece {
            kind: Kind::Ray(End::Max),
            lo: 5.0,
            hi: f64::INFINITY,
            turn: 0.0,
            shift: 0.0,
        };
        assert!(!ray.is_bounded());
        assert_eq!(ray.representative().part(), (5.0, 6.0));
        let shifted = Piece {
            kind: Kind::Interval(0),
            lo: 5.5,
            hi: 6.0,
            turn: 1.0,
            shift: 5.0,
        };
        assert_eq!(shifted.part(), (0.5, 1.0));
        assert_eq!(shifted.representative(), shifted);
    }

    #[test]
    #[should_panic(expected = "beyond an end it is not continued at (a pole")]
    fn a_place_beyond_a_pole_is_a_bug() {
        let k = open();
        Axis {
            knots: &k,
            transition: [None, None],
        }
        .place(-1.0);
    }
}
