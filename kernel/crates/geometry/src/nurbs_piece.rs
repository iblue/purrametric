//! The piece of a NURBS curve over a range as a curve of its own ([`Nurbs::piece`]): the same points at the same
//! parameters, clamped at the ends of the range, e.g. the piece of a spline that an edge uses, so that a surface built
//! from it ends where the edge does.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_numerics::{Vec3, compare_exact, same_parameter};

use crate::knots::{KnotVector, NurbsError, clamp_ends};
use crate::nurbs::Nurbs;

impl Nurbs<Vec3> {
    /// The curve over [t0, t1] as an open curve of its own, clamped at t0 and t1: its knots are those of this curve
    /// strictly between t0 and t1, its control points and weights those that Boehm's insertion of t0 and t1 leaves
    /// between them ([`clamp_ends`]). Over the range it is the same curve, up to the rounding of the insertion, with
    /// the same parameter; an end within the parameter resolution of a knot is that knot. A periodic curve is unrolled
    /// over the range, which may lie in any period.
    ///
    /// # Parameters
    /// - `t0`: the start of the range.
    /// - `t1`: the end of the range.
    ///
    /// # Returns
    /// The piece, open and continued beyond its ends like every curve its creator knows as a whole.
    ///
    /// # Preconditions
    /// t0 < t1, both finite, further apart than the parameter resolution; for an open curve the range lies in the range
    /// of its knots within the parameter resolution, for a periodic one it spans at most one period.
    ///
    /// # Errors
    /// [`NurbsError::Singular`] where the piece cannot be proven regular (as [`Nurbs::new`] checks it).
    ///
    /// # Cost
    /// O((p + spans of the range) · p) for the degree p: the window of the knots and control points over the range and
    /// at most p insertions at each end; allocations of the window and of the piece.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CubicEnds, NurbsCurve};
    /// use pm_numerics::Vec3;
    ///
    /// // The middle of a spline through four points, from its second fit point to its third: the same points.
    /// let points = [Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::new(3.0, 2.0, 0.0), Vec3::new(4.0, 0.0, 0.0)];
    /// let nodes = [0.0, 0.3, 0.7, 1.0];
    /// let spline = NurbsCurve::interpolating(&nodes, &points, CubicEnds::Open([None, None])).expect("regular");
    /// let middle = spline.piece(0.3, 0.7).expect("regular");
    /// assert!(middle.eval(0.5).dist(spline.eval(0.5)) < 1e-12);
    /// assert!(middle.points()[0].dist(points[1]) < 1e-12);
    /// ```
    pub fn piece(&self, t0: f64, t1: f64) -> Result<Nurbs<Vec3>, NurbsError> {
        let clamped = clamped_polygons(self.knots(), (t0, t1), 1, |_, i| {
            let w = self.weight(i);
            (self.point(i) * w, w)
        });
        let line = &clamped.lines[0];
        let points = line.iter().map(|&(q, w)| q * (1.0 / w)).collect();
        let weights = if self.is_rational() {
            line.iter().map(|&(_, w)| w).collect()
        } else {
            Vec::new()
        };
        let knots = KnotVector::new(self.knots().degree(), clamped.knots, false)?;
        Nurbs::new(Arc::new(knots), points, weights)
    }
}

/// The control polygons of one or several curves over the knots of one direction, clamped to a range
/// ([`clamped_polygons`]).
///
/// Invariant: every polygon has `knots.len() − degree − 1` points, as the knots of a clamped curve have. Established by
/// [`clamped_polygons`].
pub(crate) struct ClampedPolygons {
    /// The knots of the piece, shifted back to the period the range lies in.
    pub knots: Vec<f64>,
    /// The polygons, per curve the homogeneous control points w · P with their weights w.
    pub lines: Vec<Vec<(Vec3, f64)>>,
}

/// The control polygons of `count` curves that share the knots `knots` (the lines of a surface along one direction)
/// over the range [t0, t1], clamped at t0 and t1 ([`clamp_ends`]): the window of the knots and of each polygon over the
/// range, with the insertions at its ends. The piece of a curve ([`Nurbs::piece`]) and of a surface in one direction
/// (`NurbsSurface::restricted`) are this and the assembly of what it returns.
///
/// # Parameters
/// - `knots`: the knots of the direction.
/// - `t0`: the start of the range.
/// - `t1`: the end of the range.
/// - `count`: the number of curves.
/// - `at`: the homogeneous control point w · P and the weight w of curve `line` at the index `i` (a periodic
///   direction asks it beyond its count).
///
/// # Preconditions
/// t0 < t1, both finite, further apart than the parameter resolution; for an open direction the range lies in the range
/// of its knots within the parameter resolution, for a periodic one it spans at most one period.
///
/// # Cost
/// O((p + spans of the range) · p) per curve for the degree p, with the allocations of the window.
pub(crate) fn clamped_polygons(
    knots: &KnotVector,
    (t0, t1): (f64, f64),
    count: usize,
    at: impl Fn(usize, isize) -> (Vec3, f64),
) -> ClampedPolygons {
    assert!(
        compare_exact(t0, t1, "the ends of a range as given, checked as the precondition") == Ordering::Less,
        "a piece runs over a range t0 < t1, got [{t0}, {t1}]"
    );
    let p = knots.degree();
    // The representative period of the range on a periodic curve, moved back at the end.
    let shift = t0 - knots.reduce(t0);
    let (a, b) = (t0 - shift, t1 - shift);
    let first = knots.span(a) as isize;
    // The last interval that starts at or before b, so that a control point lies beyond b for its insertion; on an
    // open curve at most the last of its range, where b is the end of the knots and needs no insertion.
    let mut last = first;
    let reaches = |k: f64| {
        same_parameter(k, b)
            || compare_exact(
                k,
                b,
                "knots against the end of a range: the intervals that start at or before it",
            ) == Ordering::Less
    };
    while reaches(knots.knot(last + 1)) && (knots.is_periodic() || ((last + 1) as usize) < knots.count()) {
        last += 1;
    }
    let mut local: Vec<f64> = (first - p as isize..=last + p as isize + 1)
        .map(|i| knots.knot(i))
        .collect();
    let mut lines: Vec<Vec<(Vec3, f64)>> = (0..count)
        .map(|line| (first - p as isize..=last).map(|i| at(line, i)).collect())
        .collect();
    // An end within the parameter resolution of a knot of the window is that knot.
    let snapped = |t: f64, local: &[f64]| local.iter().copied().find(|&k| same_parameter(k, t)).unwrap_or(t);
    let (a, b) = (snapped(a, &local), snapped(b, &local));
    clamp_ends(p, &mut local, &mut lines, a, b);
    ClampedPolygons {
        knots: local.iter().map(|k| k + shift).collect(),
        lines,
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;

    use crate::interpolation::{CubicEnds, centripetal_nodes};
    use crate::nurbs::NurbsCurve;

    /// A spline through five points, open with natural ends or closed.
    fn spline(closed: bool) -> NurbsCurve {
        let points = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(4.0, 1.0, 0.0),
            Vec3::new(6.0, 5.0, 1.0),
            Vec3::new(2.0, 7.0, 0.0),
            Vec3::new(-1.0, 3.0, -1.0),
        ];
        let mut chain = points.to_vec();
        if closed {
            chain.push(points[0]);
        }
        let ends = if closed {
            CubicEnds::Closed
        } else {
            CubicEnds::Open([None, None])
        };
        NurbsCurve::interpolating(&centripetal_nodes(&chain), &points, ends).expect("regular")
    }

    /// Whether `piece` is `curve` over [t0, t1], sampled.
    fn agrees(piece: &NurbsCurve, curve: &NurbsCurve, t0: f64, t1: f64) -> bool {
        (0..=20).all(|k| {
            let t = t0 + (t1 - t0) * f64::from(k) / 20.0;
            piece.eval(t).dist(curve.eval(t)) < 1e-12
        })
    }

    #[test]
    fn a_piece_is_the_curve_over_its_range_clamped_at_its_ends() {
        let curve = spline(false);
        for (t0, t1) in [(0.0, 1.0), (0.1, 0.9), (0.25, 0.3), (0.0, 0.5)] {
            let piece = curve.piece(t0, t1).expect("regular");
            assert_eq!(piece.knots().range(), (t0, t1));
            assert!(agrees(&piece, &curve, t0, t1), "over [{t0}, {t1}]");
            assert!(piece.points()[0].dist(curve.eval(t0)) < 1e-12);
            assert!(piece.points().last().expect("points").dist(curve.eval(t1)) < 1e-12);
        }
    }

    #[test]
    fn a_piece_of_a_closed_curve_runs_across_its_seam_in_any_period() {
        let curve = spline(true);
        for (t0, t1) in [(0.8, 1.3), (-0.4, 0.2), (1.1, 1.9), (0.0, 1.0)] {
            let piece = curve.piece(t0, t1).expect("regular");
            assert!(agrees(&piece, &curve, t0, t1), "over [{t0}, {t1}]");
            assert!(!piece.knots().is_periodic());
        }
    }

    #[test]
    fn an_end_next_to_a_knot_is_the_knot() {
        let curve = spline(false);
        let knot = curve.knots().knots()[5];
        let piece = curve.piece(knot + 1e-14, 1.0).expect("regular");
        assert_eq!(piece.knots().range().0, knot);
    }
}
