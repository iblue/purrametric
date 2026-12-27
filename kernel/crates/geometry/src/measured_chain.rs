//! A chain of curves with the arc lengths of its pieces measured: the place at an arc length, and the box and the
//! directions of travel over a range of arc length.
//!
//! A point that keeps its share of the arc length of one chain while another chain is run (the point of a second rail
//! that a row of a sweep is fitted to) lies at the place of the rail given by that arc length.
//! [`MeasuredChain::place_at_arc`] finds it: the piece that holds the arc length and the parameter of its curve at the
//! share of the piece ([`Curve::at_length_share_of`](crate::Curve::at_length_share_of)). [`MeasuredChain::over`] bounds
//! where the points of a range of arc length lie and which way the chain runs there.
//!
//! **Cost:** a measured chain holds the chain and the lengths of the spans of its curves; a place costs one search for
//! the parameter within a span, in closed form on a line and a circle.

use std::cmp::Ordering;

use pm_numerics::{Box3, Range, SolveError, Vec3, clamp_exact, compare_exact, larger_exact, smaller_exact};

use crate::curve::SpanLengths;
use crate::curve_chain::{ChainPiece, CurveChain};
use crate::eval::CurveEval;

/// The parameter of the curve of `piece` at the arc length `arc` from the start of the piece, in its direction of
/// travel.
///
/// # Parameters
/// - `piece`: the piece.
/// - `measured`: the arc lengths of its curve over its range.
/// - `arc`: the arc length from its start, from 0 to that of the piece; a little beyond either end is taken as the end.
///
/// # Errors
/// [`SolveError::NotConverged`] where the search for the parameter does not converge
/// ([`Curve::at_length_share_of`](crate::Curve::at_length_share_of)).
///
/// # Preconditions
/// The arc length of the piece is above 0.
fn parameter_at(piece: &ChainPiece, measured: &SpanLengths, arc: f64) -> Result<f64, SolveError> {
    let share = clamp_exact(
        arc / measured.total(),
        0.0,
        1.0,
        "a share of a piece, rounded a little beyond its ends where the arc lies at a joint",
    );
    // The share counts in the direction of travel, the curve measures it from its own start.
    let along = if piece.reversed { 1.0 - share } else { share };
    piece.curve.at_length_share_of(measured, along)
}

/// A chain of curves with the arc length of each piece measured.
///
/// Invariant: `measured` and `lengths` are the arc lengths of the pieces of `chain`, each above 0 (a piece is a regular
/// curve over a range of positive width); `total` is the sum of `lengths`. Established by [`MeasuredChain::new`].
///
/// # Cost
/// The chain (its curves cheap to clone), a length per piece and those of the spans of its curves ([`SpanLengths`]).
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Curve, CurveChain, Line, MeasuredChain};
/// use pm_numerics::Vec3;
///
/// // A line of length 8 along x: the point at the share 3/4 of its length is at x = 6.
/// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
/// let chain = CurveChain::new(vec![ChainPiece::new(line, 0.0, 8.0, false)], false);
/// let measured = MeasuredChain::new(&chain).expect("a line");
/// assert!(measured.at_share(0.75).expect("a point").dist(Vec3::new(6.0, 0.0, 0.0)) < 1e-12);
/// ```
#[derive(Clone, Debug)]
pub struct MeasuredChain {
    chain: CurveChain,
    /// The arc lengths of the spans of the curve of each piece.
    measured: Vec<SpanLengths>,
    /// The arc length of each piece.
    lengths: Vec<f64>,
    total: f64,
}

impl MeasuredChain {
    /// The chain with the arc length of every piece measured.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the length of a piece does not converge
    /// ([`Curve::span_lengths`](crate::Curve::span_lengths)).
    ///
    /// # Preconditions
    /// The chain has at least one piece, and every piece is regular, so that its arc length is above 0.
    ///
    /// # Cost
    /// Twice the length of every piece.
    pub fn new(chain: &CurveChain) -> Result<MeasuredChain, SolveError> {
        let measured = chain
            .pieces()
            .iter()
            .map(|piece| piece.curve.span_lengths(piece.t0, piece.t1))
            .collect::<Result<Vec<SpanLengths>, SolveError>>()?;
        let lengths: Vec<f64> = measured.iter().map(SpanLengths::total).collect();
        let total = lengths.iter().sum();
        Ok(MeasuredChain {
            chain: chain.clone(),
            measured,
            lengths,
            total,
        })
    }

    /// The chain.
    pub fn chain(&self) -> &CurveChain {
        &self.chain
    }

    /// The arc length of the chain.
    pub fn length(&self) -> f64 {
        self.total
    }

    /// The point of the chain at the share `share` of its arc length from its start, in its direction of travel; a
    /// share a little beyond 0 or 1 is taken as the end.
    ///
    /// # Parameters
    /// - `share`: from 0 (the start) to 1 (the end).
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the search for the parameter does not converge.
    ///
    /// # Cost
    /// That of [`MeasuredChain::place_at_arc`].
    pub fn at_share(&self, share: f64) -> Result<Vec3, SolveError> {
        let (piece, t) = self.place_at_share(share)?;
        Ok(self.chain.pieces()[piece].curve.eval(t))
    }

    /// The arc length of every piece, in the order of the chain.
    pub fn lengths(&self) -> &[f64] {
        &self.lengths
    }

    /// The place of the chain at the share `share` of its arc length from its start
    /// ([`MeasuredChain::place_at_arc`]); a share a little beyond 0 or 1 is taken as the end.
    ///
    /// # Parameters
    /// - `share`: from 0 (the start) to 1 (the end).
    ///
    /// # Returns
    /// The index of the piece and the parameter of its curve there. A share at a joint belongs to the piece before it.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the search for the parameter does not converge.
    ///
    /// # Cost
    /// As for [`MeasuredChain::at_share`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Line, MeasuredChain};
    /// use pm_numerics::Vec3;
    ///
    /// // Two lines of length 2 and 6 along x: the share 1/2 lies 2 into the second.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let chain = CurveChain::new(
    ///     vec![ChainPiece::new(line.clone(), 0.0, 2.0, false), ChainPiece::new(line, 2.0, 8.0, false)],
    ///     false,
    /// );
    /// let measured = MeasuredChain::new(&chain).expect("lines");
    /// let (piece, t) = measured.place_at_share(0.5).expect("a place");
    /// assert_eq!(piece, 1);
    /// assert!((t - 4.0).abs() < 1e-12);
    /// ```
    pub fn place_at_share(&self, share: f64) -> Result<(usize, f64), SolveError> {
        let share = clamp_exact(share, 0.0, 1.0, "a share of a chain, rounded a little beyond its ends");
        self.place_at_arc(share * self.total)
    }

    /// The place at the arc length `arc` from the start of the chain, in its direction of travel.
    ///
    /// # Parameters
    /// - `arc`: from 0 to the length of the chain; a little beyond either end is taken as the end.
    ///
    /// # Returns
    /// The index of the piece and the parameter of its curve there. An arc length at a joint belongs to the piece
    /// before it.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the search for the parameter does not converge.
    ///
    /// # Cost
    /// A pass over the pieces and the spans of the one that holds the place, and one search for the parameter within a
    /// span ([`Curve::at_length_share_of`](crate::Curve::at_length_share_of)).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Line, MeasuredChain};
    /// use pm_numerics::Vec3;
    ///
    /// // Two lines of length 2 and 4 along x: the arc length 3 lies 1 into the second.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let pieces = vec![ChainPiece::new(line.clone(), 0.0, 2.0, false), ChainPiece::new(line, 2.0, 6.0, false)];
    /// let measured = MeasuredChain::new(&CurveChain::new(pieces, false)).expect("lines");
    /// assert_eq!(measured.place_at_arc(3.0).expect("a line"), (1, 3.0));
    /// ```
    pub fn place_at_arc(&self, arc: f64) -> Result<(usize, f64), SolveError> {
        let last = self.lengths.len() - 1;
        let mut before = 0.0;
        let mut chosen = last;
        for (k, &length) in self.lengths.iter().enumerate() {
            let after = before + length;
            // The last piece holds every arc length beyond the others, a little beyond its end among them.
            if k == last
                || compare_exact(
                    arc,
                    after,
                    "an arc length against the end of a piece, both sums of the same lengths: the piece that holds it",
                ) != Ordering::Greater
            {
                chosen = k;
                break;
            }
            before = after;
        }
        let t = parameter_at(&self.chain.pieces()[chosen], &self.measured[chosen], arc - before)?;
        Ok((chosen, t))
    }

    /// Where the chain lies over the range of arc length `arcs`, and which way it runs there: a box that holds every
    /// point of it, and the ranges of the coordinates of the unit tangent in the direction of travel.
    ///
    /// # Parameters
    /// - `arcs`: the range of the arc length from the start of the chain; the part beyond its ends is cut off, a range
    ///   wholly beyond an end is that end.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the search for a parameter does not converge.
    ///
    /// # Cost
    /// Two searches for a parameter per piece the range meets, and a box and a tangent cone of each part.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Line, MeasuredChain};
    /// use pm_numerics::{Range, Vec3};
    ///
    /// // A line of length 8 along x: from the arc length 2 to 4 it lies in x from 2 to 4 and runs along +x.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let chain = CurveChain::new(vec![ChainPiece::new(line, 0.0, 8.0, false)], false);
    /// let (b, tangent) = MeasuredChain::new(&chain)
    ///     .expect("a line")
    ///     .over(Range::new(2.0, 4.0))
    ///     .expect("a line");
    /// assert!((b.min.x - 2.0).abs() < 1e-12 && (b.max.x - 4.0).abs() < 1e-12);
    /// assert!(tangent[0].lo() > 0.999 && tangent[1].hi() < 1e-6);
    /// ```
    pub fn over(&self, arcs: Range) -> Result<(Box3, [Range; 3]), SolveError> {
        let cut = |arc: f64| clamp_exact(arc, 0.0, self.total, "an arc length cut to the ends of the chain");
        let (lo, hi) = (cut(arcs.lo()), cut(arcs.hi()));
        let mut hull: Option<(Box3, [Range; 3])> = None;
        let mut before = 0.0;
        for (piece, measured) in self.chain.pieces().iter().zip(&self.measured) {
            let after = before + measured.total();
            let (from, to) = (
                larger_exact(lo, before, "the start of the range against that of a piece: the later"),
                smaller_exact(hi, after, "the end of the range against that of a piece: the earlier"),
            );
            if compare_exact(
                from,
                to,
                "the part of the range in a piece, whose ends are cut to the piece: empty where they pass each other",
            ) != Ordering::Greater
            {
                let parameters = Range::spanning(
                    parameter_at(piece, measured, from - before)?,
                    parameter_at(piece, measured, to - before)?,
                );
                let (t0, t1) = parameters.ends();
                let part = piece.curve.bounding_box(t0, t1);
                let cone = piece.curve.tangent_cone(t0, t1).coordinate_ranges();
                // The cone holds the directions of growing parameter; against it the chain runs the other way.
                let tangent = if piece.reversed {
                    cone.map(|c| c.scaled(-1.0))
                } else {
                    cone
                };
                hull = Some(match hull {
                    None => (part, tangent),
                    Some((b, t)) => (b.union(&part), std::array::from_fn(|k| t[k].union(tangent[k]))),
                });
            }
            before = after;
        }
        Ok(hull.expect("a range that meets the chain meets one of its pieces"))
    }
}

#[cfg(test)]
#[path = "measured_chain_tests.rs"]
mod tests;
