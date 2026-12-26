//! B-spline data the kernel holds only as pieces, and the one cut that makes the pieces.
//!
//! The kernel holds a NURBS as C2 at least ([`KnotVector`]): no inner knot has a multiplicity above degree − 2. B-spline
//! data with such a knot (a kink of a spline of a file, a kept corner of a rebuilt curve, the simple knots of a
//! quadratic, see [`allowed_multiplicity`]) are cut there into pieces, each a NURBS of the kernel ([`SplineCut`]). The
//! cut is written over the degree, the knots and lines of homogeneous control points before any NURBS is made of them,
//! so that it serves a curve (one line) and both directions of a surface (a line per row).
//!
//! The pieces keep the parameters of the data, so that a point on two pieces has the same parameter on both. A ring (the
//! unclamped closed form of a file, a periodic spline, or a clamped direction called closed whose ends meet) is also cut
//! at its seam, the start of its range: its last piece ends where its first begins.
//!
//! [`SplineData`] is the B-spline data of one curve in space whose knots the kernel may not hold as one NURBS, with
//! its control points as one list: a rebuilt curve whose control points a user moves by their indices along the whole
//! curve. [`SplineData::chain`] is that curve as the chain of its pieces.
//!
//! **Cost:** the cut copies the data once per piece and inserts at most 2 · degree knots into each copy; a piece of a
//! curve costs O(n) for n control points.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_numerics::{Comparison, LINEAR_RESOLUTION, Matrix, SolveError, Vec3, compare_exact, compare_with_tolerance};

use crate::curve::Curve;
use crate::curve_chain::{ChainPiece, CurveChain};
use crate::knots::{Basis, KnotVector, NurbsError, check_weights, clamp_ends, data_basis};
use crate::nurbs::NurbsCurve;

/// Lines of homogeneous control points (w · P, w) along one direction of a spline: one line for a curve, a line per
/// row of a surface.
pub type HomogeneousNet = Vec<Vec<(Vec3, f64)>>;

/// The largest multiplicity the kernel allows an inner knot of a spline of `degree`, at least C2.
///
/// # Examples
/// ```
/// use pm_geometry::allowed_multiplicity;
///
/// // A cubic may have simple inner knots, a quadratic none.
/// assert_eq!((allowed_multiplicity(3), allowed_multiplicity(2)), (1, 0));
/// ```
pub fn allowed_multiplicity(degree: usize) -> usize {
    degree.saturating_sub(2)
}

/// True if two knots of one spline are one knot of a multiplicity: a multiple knot repeats one value exactly.
///
/// # Examples
/// ```
/// use pm_geometry::same_knot;
///
/// assert!(same_knot(0.5, 0.5) && !same_knot(0.5, 0.5 + 1e-12));
/// ```
pub fn same_knot(a: f64, b: f64) -> bool {
    compare_exact(
        a,
        b,
        "knots of one spline as they are given: a multiple knot repeats one value",
    ) == Ordering::Equal
}

/// True if two weights agree within the linear resolution relative to the first: weights are ratios without unit.
///
/// # Examples
/// ```
/// use pm_geometry::same_weight;
///
/// assert!(same_weight(2.0, 2.0 + 1e-9) && !same_weight(2.0, 2.1));
/// ```
pub fn same_weight(a: f64, b: f64) -> bool {
    compare_with_tolerance(a, b, LINEAR_RESOLUTION * a.abs()) == Comparison::Within
}

/// The distinct knots strictly inside the range k_p … k_n of a direction of degree p with n control points whose
/// multiplicity exceeds [`allowed_multiplicity`], rising: where the spline is cut. Empty if the knots do not fit n.
///
/// # Parameters
/// - `degree`: the degree p.
/// - `knots`: the knots, n + p + 1 of them for n control points.
/// - `n`: the number of control points along the direction.
///
/// # Cost
/// O(knots²) for the multiplicities, without an allocation where there is no such knot.
///
/// # Examples
/// ```
/// use pm_geometry::inner_kinks;
///
/// // A cubic of six points with a double knot at 1: a kink there.
/// let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
/// assert_eq!(inner_kinks(3, &knots, 6), vec![1.0]);
/// ```
pub fn inner_kinks(degree: usize, knots: &[f64], n: usize) -> Vec<f64> {
    if n <= degree || knots.len() != n + degree + 1 {
        return Vec::new();
    }
    let (start, end) = (knots[degree], knots[n]);
    let allowed = allowed_multiplicity(degree);
    let mut kinks: Vec<f64> = Vec::new();
    for (i, &k) in knots.iter().enumerate().take(n).skip(degree + 1) {
        let fresh = !same_knot(knots[i - 1], k);
        let inside = !same_knot(k, start) && !same_knot(k, end);
        if fresh && inside && multiplicity(knots, k) > allowed {
            kinks.push(k);
        }
    }
    kinks
}

/// How often `value` occurs among `knots`.
fn multiplicity(knots: &[f64], value: f64) -> usize {
    knots.iter().filter(|&&k| same_knot(k, value)).count()
}

/// The spline of `degree` with `knots` and the homogeneous `lines` along one direction over its range k_p … k_n,
/// clamped there ([`clamp_ends`]), and whether it is a ring: the direction is called closed, and every line ends where
/// it starts, with the same weight.
///
/// # Parameters
/// - `degree`: the degree p.
/// - `closed`: whether the direction is called closed (by a file, or as a periodic spline unrolled).
/// - `knots`: the knots, n + p + 1 of them for lines of n points.
/// - `lines`: the lines of homogeneous control points along the direction.
///
/// # Returns
/// The clamped knots and lines and whether they make a ring; empty for knots that do not fit the lines.
///
/// # Cost
/// O(lines · n) for the copy, at most 2 · `degree` insertions.
///
/// # Examples
/// ```
/// use pm_geometry::over_range;
/// use pm_numerics::Vec3;
///
/// // A uniform quadratic of three points over its range [2, 3]: one clamped span, open.
/// let line = vec![(Vec3::ZERO, 1.0), (Vec3::X * 2.0, 1.0), (Vec3::new(2.0, 2.0, 0.0), 1.0)];
/// let (knots, lines, ring) =
///     over_range(2, false, &[0.0, 1.0, 2.0, 3.0, 4.0, 5.0], vec![line]).expect("the knots fit the points");
/// assert_eq!((knots, lines[0].len(), ring), (vec![2.0, 2.0, 2.0, 3.0, 3.0, 3.0], 3, false));
/// ```
pub fn over_range(
    degree: usize,
    closed: bool,
    knots: &[f64],
    mut lines: HomogeneousNet,
) -> Option<(Vec<f64>, HomogeneousNet, bool)> {
    let n = lines.first().map_or(0, Vec::len);
    if n <= degree || knots.len() != n + degree + 1 {
        return None;
    }
    let mut knots = knots.to_vec();
    let (start, end) = (knots[degree], knots[n]);
    clamp_ends(degree, &mut knots, &mut lines, start, end);
    let point = |(q, w): (Vec3, f64)| q * (1.0 / w);
    let ring = closed
        && lines.iter().all(|line| {
            let (a, b) = (line[0], line[line.len() - 1]);
            point(a).coincides(point(b), LINEAR_RESOLUTION) && same_weight(a.1, b.1)
        });
    Some((knots, lines, ring))
}

/// One direction of a spline cut into pieces at its kinks ([`inner_kinks`]), over its range k_p … k_n. A ring (the
/// unclamped closed form of a file or of a periodic spline, or a clamped direction called closed, whose ends meet) is
/// also cut at its seam, the start of its range: its last piece ends where its first begins.
///
/// Invariant: `starts` rises and is not empty, its first value is the start of the range of `knots`, `end` its end;
/// `knots` are clamped at both. Established by [`SplineCut::new`] and [`SplineCut::whole`].
///
/// # Cost
/// The clamped data and a number per piece.
#[derive(Clone, Debug)]
pub struct SplineCut {
    /// The degree.
    degree: usize,
    /// The knots, clamped at the ends of the range.
    knots: Vec<f64>,
    /// The lines of homogeneous control points along the direction.
    lines: HomogeneousNet,
    /// Where the pieces begin.
    starts: Vec<f64>,
    /// Where the last piece ends.
    end: f64,
    /// Whether the pieces close into a ring.
    ring: bool,
}

/// A piece of a [`SplineCut`]: the spline over its range, clamped there.
#[derive(Clone, Debug, PartialEq)]
pub struct SplinePiece {
    /// The range of the parameter.
    pub range: (f64, f64),
    /// The knots, both ends of multiplicity degree + 1.
    pub knots: Vec<f64>,
    /// The lines of homogeneous control points.
    pub lines: HomogeneousNet,
}

impl SplineCut {
    /// The direction of `degree` with `knots` and the homogeneous `lines` along it cut at its kinks, `closed` as it is
    /// called. Empty for a direction without a kink inside its range, which needs no cut, and for knots that do not fit
    /// the lines, which the caller reports.
    ///
    /// # Parameters
    /// - `degree`: the degree p.
    /// - `closed`: whether the direction is called closed; a ring is cut at its seam too.
    /// - `knots`: the knots, n + p + 1 of them for lines of n points.
    /// - `lines`: the lines of homogeneous control points along the direction.
    ///
    /// # Cost
    /// O(knots²) to find the kinks, O(lines · n) to clamp the data at the ends of the range.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SplineCut;
    /// use pm_numerics::Vec3;
    ///
    /// // A cubic of six points with a double knot at 1: two pieces, [0, 1] and [1, 2].
    /// let line = (0..6).map(|i| (Vec3::new(i as f64, (i % 2) as f64, 0.0), 1.0)).collect();
    /// let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
    /// let cut = SplineCut::new(3, false, &knots, vec![line]).expect("a kink at 1");
    /// let ranges: Vec<(f64, f64)> = cut.pieces().iter().map(|p| p.range).collect();
    /// assert_eq!(ranges, [(0.0, 1.0), (1.0, 2.0)]);
    /// ```
    pub fn new(degree: usize, closed: bool, knots: &[f64], lines: HomogeneousNet) -> Option<SplineCut> {
        let kinks = inner_kinks(degree, knots, lines.first().map_or(0, Vec::len));
        if kinks.is_empty() {
            return None;
        }
        let (knots, lines, ring) = over_range(degree, closed, knots, lines)?;
        Some(SplineCut {
            degree,
            starts: std::iter::once(knots[0]).chain(kinks).collect(),
            end: knots[knots.len() - 1],
            knots,
            lines,
            ring,
        })
    }

    /// A direction without kinks as one piece over its range, open; empty for knots that do not fit the lines.
    ///
    /// # Parameters
    /// - `degree`: the degree p.
    /// - `knots`: the knots, n + p + 1 of them for lines of n points.
    /// - `lines`: the lines of homogeneous control points along the direction.
    ///
    /// # Cost
    /// O(lines · n) to clamp the data at the ends of the range.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SplineCut;
    /// use pm_numerics::Vec3;
    ///
    /// let line = (0..4).map(|i| (Vec3::new(i as f64, 0.0, 0.0), 1.0)).collect();
    /// let cut = SplineCut::whole(3, &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], vec![line]).expect("the knots fit");
    /// assert_eq!(cut.pieces().len(), 1);
    /// ```
    pub fn whole(degree: usize, knots: &[f64], lines: HomogeneousNet) -> Option<SplineCut> {
        let (knots, lines, _) = over_range(degree, false, knots, lines)?;
        Some(SplineCut {
            degree,
            starts: vec![knots[0]],
            end: knots[knots.len() - 1],
            knots,
            lines,
            ring: false,
        })
    }

    /// The degree.
    pub fn degree(&self) -> usize {
        self.degree
    }

    /// Where the pieces begin, rising: the start of the range, then every kink.
    pub fn starts(&self) -> &[f64] {
        &self.starts
    }

    /// Whether the pieces close into a ring: the last ends where the first begins.
    pub fn is_ring(&self) -> bool {
        self.ring
    }

    /// The ranges of the pieces, in their order.
    pub fn ranges(&self) -> impl Iterator<Item = (f64, f64)> + '_ {
        (0..self.starts.len()).map(|j| (self.starts[j], self.starts.get(j + 1).copied().unwrap_or(self.end)))
    }

    /// The pieces, in their order.
    ///
    /// # Cost
    /// O(lines · n) per piece: a copy of the data and at most 2 · degree insertions.
    pub fn pieces(&self) -> Vec<SplinePiece> {
        self.ranges()
            .map(|(a, b)| {
                let (mut knots, mut lines) = (self.knots.clone(), self.lines.clone());
                clamp_ends(self.degree, &mut knots, &mut lines, a, b);
                SplinePiece {
                    range: (a, b),
                    knots,
                    lines,
                }
            })
            .collect()
    }
}

/// The Greville abscissae of B-spline data: per control point the mean of the `degree` knots after its first, the
/// parameter where it acts most. Of periodic data (one period of n + 1 knots for n points, continued by the period)
/// reduced into the period [k_0, k_n).
///
/// # Parameters
/// - `degree`: the degree p.
/// - `knots`: open: n + p + 1 knots for n points; periodic: n + 1 knots of one period.
/// - `periodic`: whether the knots are one period.
///
/// # Returns
/// One abscissa per control point, in their order.
///
/// # Preconditions
/// At least p + 1 control points by the number of knots; the knots do not fall; degree ≥ 1.
///
/// # Cost
/// O(n · p), one allocation.
///
/// # Examples
/// ```
/// use pm_geometry::greville_abscissae;
///
/// // A clamped cubic over [0, 1] with the inner knot 1/2: its five points act most at 0, 1/6, 1/2, 5/6 and 1.
/// let g = greville_abscissae(3, &[0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false);
/// let expected = [0.0, 1.0 / 6.0, 0.5, 5.0 / 6.0, 1.0];
/// assert!(g.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-15));
/// ```
pub fn greville_abscissae(degree: usize, knots: &[f64], periodic: bool) -> Vec<f64> {
    assert!(degree >= 1, "a spline has a degree of at least 1");
    let count = if periodic {
        knots.len().saturating_sub(1)
    } else {
        knots.len().saturating_sub(degree + 1)
    };
    assert!(
        count > degree,
        "B-spline data of degree {degree} have at least {} control points, the knots give {count}",
        degree + 1
    );
    let (first, last) = (knots[0], knots[knots.len() - 1]);
    let period = last - first;
    // Of a periodic spline the knots of the next period are those of the first one later by the period.
    let knot = |j: usize| {
        if periodic && j >= count {
            knots[j - count] + period
        } else {
            knots[j]
        }
    };
    (0..count)
        .map(|i| {
            let mean = (1..=degree).map(|r| knot(i + r)).sum::<f64>() / degree as f64;
            match periodic
                && compare_exact(
                    mean,
                    last,
                    "a mean of knots against the end of the period, both knots of one vector",
                ) != Ordering::Less
            {
                true => mean - period,
                false => mean,
            }
        })
        .collect()
}

/// B-spline data of a curve in space whose knots the kernel may not hold as one NURBS: a degree, knots whose
/// multiplicities may reach the degree (a corner, or a simple knot of a quadratic), control points and weights, open
/// (clamped) or periodic, with the control points as one list. The kernel holds such data as the chain of its C2 pieces
/// ([`SplineData::chain`]).
///
/// Invariant: 1 ≤ degree ≤ [`crate::MAX_NURBS_DEGREE`]; open: n + degree + 1 knots for n points, degree + 1 equal knots at
/// each end and no inner knot more often than the degree; periodic: n + 1 knots of one period for n points, k_n > k_0,
/// no knot (k_0 joined with k_n) more often than the degree; at least degree + 1 points; the knots do not fall; every
/// point is finite; the weights are empty (not rational) or one per point, each positive; `unrolled` are the knots in
/// the form of an open spline ([`SplineData::unrolled_knots`]). Established by [`SplineData::new`].
///
/// # Cost
/// The knots twice (as given and unrolled), the points and the weights on the heap: 16 bytes per knot, 24 per point, 8
/// per weight.
#[derive(Clone, Debug, PartialEq)]
pub struct SplineData {
    degree: usize,
    knots: Vec<f64>,
    periodic: bool,
    points: Vec<Vec3>,
    weights: Vec<f64>,
    /// The knots in the form of an open spline: as given, of periodic data k_{−p} … k_{n+p} continued by the period.
    unrolled: Vec<f64>,
}

impl SplineData {
    /// The data of `degree` with `knots`, `points` and `weights` (empty: not rational), open or `periodic`.
    ///
    /// # Parameters
    /// - `degree`: the degree.
    /// - `knots`: open: n + degree + 1 knots for n points, clamped; periodic: n + 1 knots of one period.
    /// - `periodic`: whether the knots are one period of a closed curve.
    /// - `points`: the control points.
    /// - `weights`: one per point, or empty for a curve that is not rational.
    ///
    /// # Preconditions
    /// The invariant of [`SplineData`].
    ///
    /// # Cost
    /// O(knots) for the checks.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SplineData;
    /// use pm_numerics::Vec3;
    ///
    /// // A quadratic of four points: two spans, C1 at the knot between them.
    /// let points = vec![Vec3::ZERO, Vec3::X, Vec3::new(2.0, 1.0, 0.0), Vec3::new(3.0, 1.0, 0.0)];
    /// let data = SplineData::new(2, vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0], false, points, Vec::new());
    /// assert_eq!(data.points().len(), 4);
    /// ```
    pub fn new(degree: usize, knots: Vec<f64>, periodic: bool, points: Vec<Vec3>, weights: Vec<f64>) -> SplineData {
        assert!(
            (1..=crate::knots::MAX_NURBS_DEGREE).contains(&degree),
            "B-spline data have a degree from 1 to {}, got {degree}",
            crate::knots::MAX_NURBS_DEGREE
        );
        let n = points.len();
        let expected = if periodic { n + 1 } else { n + degree + 1 };
        assert!(
            n > degree && knots.len() == expected,
            "B-spline data of degree {degree} with {n} points have {expected} knots, got {}",
            knots.len()
        );
        assert!(
            knots
                .windows(2)
                .all(|w| compare_exact(w[0], w[1], "knots as given, checked as the precondition") != Ordering::Greater),
            "the knots of B-spline data do not fall"
        );
        assert!(
            points
                .iter()
                .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite()),
            "the control points of B-spline data are finite"
        );
        if periodic {
            assert!(
                compare_exact(
                    knots[n],
                    knots[0],
                    "the ends of a period as given, checked as the precondition"
                ) == Ordering::Greater,
                "a period of B-spline data is not empty"
            );
        } else {
            assert!(
                knots[..=degree].iter().all(|&k| same_knot(k, knots[0]))
                    && knots[n..].iter().all(|&k| same_knot(k, knots[n + degree])),
                "open B-spline data are clamped"
            );
        }
        let longest = knots.iter().map(|&k| multiplicity(&knots, k)).max().unwrap_or(0);
        let ends = if periodic { 0 } else { degree + 1 };
        let inner = (if periodic { 0 } else { degree + 1 }..knots.len() - ends)
            .map(|i| multiplicity(&knots, knots[i]))
            .max()
            .unwrap_or(0);
        assert!(
            inner <= degree && (periodic || longest <= degree + 1),
            "no inner knot of B-spline data is more often than the degree {degree}"
        );
        assert!(
            check_weights(&weights, n).is_ok(),
            "the weights of B-spline data are none or positive, one per point"
        );
        let unrolled = SplineData::unrolled_knots(degree, &knots, periodic);
        let data = SplineData {
            degree,
            knots,
            periodic,
            points,
            weights,
            unrolled,
        };
        assert!(
            !periodic || data.seam_multiplicity() <= degree,
            "the seam of periodic B-spline data is no knot more often than the degree"
        );
        data
    }

    /// The degree.
    pub fn degree(&self) -> usize {
        self.degree
    }

    /// The knots: open n + degree + 1 of them, periodic n + 1 of one period.
    pub fn knots(&self) -> &[f64] {
        &self.knots
    }

    /// True if the knots are one period of a closed curve.
    pub fn is_periodic(&self) -> bool {
        self.periodic
    }

    /// The control points.
    pub fn points(&self) -> &[Vec3] {
        &self.points
    }

    /// The weights; empty for a curve that is not rational.
    pub fn weights(&self) -> &[f64] {
        &self.weights
    }

    /// The range of the parameter: from the first knot to the last, one period of periodic data.
    pub fn range(&self) -> (f64, f64) {
        (self.knots[0], self.knots[self.knots.len() - 1])
    }

    /// The Greville abscissa of every control point ([`greville_abscissae`]): where it acts most, in the range.
    ///
    /// # Cost
    /// O(n · degree), one allocation.
    pub fn greville(&self) -> Vec<f64> {
        greville_abscissae(self.degree, &self.knots, self.periodic)
    }

    /// The same knots with other control points and weights, e.g. the control points moved by a user.
    ///
    /// # Parameters
    /// - `points`: one per control point, finite.
    /// - `weights`: one per control point, or empty for a curve that is not rational.
    ///
    /// # Errors
    /// [`NurbsError::WeightCount`] or [`NurbsError::Weight`] with the index of the first weight that is not positive:
    /// the check of the weights of every NURBS of the kernel.
    ///
    /// # Preconditions
    /// One point per control point, each finite.
    ///
    /// # Cost
    /// A copy of the knots.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{NurbsError, SplineData};
    /// use pm_numerics::Vec3;
    ///
    /// let points = vec![Vec3::ZERO, Vec3::X, Vec3::new(2.0, 0.0, 0.0)];
    /// let data = SplineData::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false, points.clone(), Vec::new());
    /// assert!(data.with_points(points.clone(), vec![1.0, 2.0, 1.0]).is_ok());
    /// assert_eq!(data.with_points(points, vec![1.0, 0.0, 1.0]), Err(NurbsError::Weight(1)));
    /// ```
    pub fn with_points(&self, points: Vec<Vec3>, weights: Vec<f64>) -> Result<SplineData, NurbsError> {
        assert!(
            points.len() == self.points.len()
                && points
                    .iter()
                    .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite()),
            "one finite point per control point of the data"
        );
        check_weights(&weights, points.len())?;
        Ok(SplineData {
            points,
            weights,
            ..self.clone()
        })
    }

    /// How often the knot at the seam of periodic data occurs: the knots equal to k_0 at the start of the period and
    /// those equal to k_n at its end, which are one knot.
    fn seam_multiplicity(&self) -> usize {
        let n = self.knots.len();
        let at_start = self.knots.iter().take_while(|&&k| same_knot(k, self.knots[0])).count();
        let at_end = self
            .knots
            .iter()
            .rev()
            .take_while(|&&k| same_knot(k, self.knots[n - 1]))
            .count();
        at_start + at_end - 1
    }

    /// The knots of `degree` (open, or one period of `periodic` data of n points) in the form of an open spline: as they
    /// are, of periodic data k_{−p} … k_{n+p} continued by the period, so that the range k_p … k_{n+p} of the open
    /// spline is the period [k_0, k_n].
    ///
    /// # Cost
    /// O(n + degree), one allocation.
    fn unrolled_knots(degree: usize, knots: &[f64], periodic: bool) -> Vec<f64> {
        if !periodic {
            return knots.to_vec();
        }
        let n = knots.len() - 1;
        let period = knots[n] - knots[0];
        let p = degree as isize;
        let knot = |i: isize| knots[i.rem_euclid(n as isize) as usize] + period * i.div_euclid(n as isize) as f64;
        (-p..=n as isize + p).map(knot).collect()
    }

    /// The homogeneous control points (w · P, w) in the form of an open spline ([`SplineData::unrolled_knots`]): as
    /// they are, of periodic data the n points from index −p on (the last p first).
    ///
    /// # Cost
    /// O(n + degree), one allocation.
    fn unrolled_line(&self) -> Vec<(Vec3, f64)> {
        let weight = |i: usize| if self.weights.is_empty() { 1.0 } else { self.weights[i] };
        let homogeneous = |i: usize| (self.points[i] * weight(i), weight(i));
        let n = self.points.len();
        let lead = if self.periodic { self.degree } else { 0 };
        (0..n + lead).map(|i| homogeneous((i + n - lead) % n)).collect()
    }

    /// The basis functions of the data in the form of an open spline that do not vanish at `t` in the range, with
    /// their derivatives up to `order`: [`Basis::first`] is the index of the first among the control points of that
    /// form ([`SplineData::unrolled_line`]), of periodic data the control point of that index less the degree.
    ///
    /// # Preconditions
    /// `t` lies in the range within the parameter resolution; `order` ≤ the highest order of a [`Basis`].
    ///
    /// # Cost
    /// O(log n + degree² + degree · `order`²), without allocation.
    pub(crate) fn unrolled_basis(&self, t: f64, order: usize) -> Basis {
        data_basis(self.degree, &self.unrolled, t, order)
    }

    /// The point of the curve at `t`.
    ///
    /// # Preconditions
    /// `t` lies in the range within the parameter resolution.
    ///
    /// # Cost
    /// One basis, O(log n + degree²), without allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SplineData;
    /// use pm_numerics::Vec3;
    ///
    /// // A quadratic Bézier arc: its middle is the mean of the middle of its legs.
    /// let points = vec![Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::new(2.0, 0.0, 0.0)];
    /// let data = SplineData::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false, points, Vec::new());
    /// assert!(data.eval(0.5).dist(Vec3::new(1.0, 1.0, 0.0)) < 1e-15);
    /// ```
    pub fn eval(&self, t: f64) -> Vec3 {
        let (mut sum, mut weight) = (Vec3::ZERO, 0.0);
        for (i, value) in self.shares_at(t) {
            let w = if self.weights.is_empty() { 1.0 } else { self.weights[i] };
            sum = sum + self.points[i] * (value * w);
            weight += value * w;
        }
        sum * (1.0 / weight)
    }

    /// The control points whose basis functions do not vanish at `t`, by their indices, each with the value of its
    /// function there. Of periodic data with no more points than the degree + 1 one may come twice, its values adding
    /// up.
    ///
    /// # Preconditions
    /// `t` lies in the range within the parameter resolution.
    ///
    /// # Cost
    /// One basis, O(log n + degree²), without allocation.
    fn shares_at(&self, t: f64) -> impl Iterator<Item = (usize, f64)> {
        let basis = self.unrolled_basis(t, 0);
        let n = self.points.len();
        let lead = if self.periodic { self.degree } else { 0 };
        let first =
            usize::try_from(basis.first()).expect("the first basis function of open data has an index") + n - lead;
        (0..=self.degree).map(move |r| ((first + r) % n, basis.at(0, r)))
    }

    /// The data on the same knots whose curve passes through `places`, with the least change of the control points: of
    /// all moves of them that put the curve there, the one with the smallest sum of squares. The curve moves nowhere by
    /// more than the farthest control point does, as its points are means of them.
    ///
    /// # Parameters
    /// - `places`: a parameter each and where the curve is to be there.
    /// - `held`: how many control points at each end of open data stay as they are: 1 keeps the ends, 2 the tangents
    ///   there as well. Periodic data have no end, and none of theirs is held.
    ///
    /// # Preconditions
    /// The data are not rational; every parameter lies in the range within the parameter resolution.
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the control points that may move cannot put the curve there: more places than
    /// such points on a stretch of the curve, two places at one parameter, or one at a held end.
    ///
    /// # Cost
    /// For k places and n control points O(k · degree² + k² · n + k³), and three allocations of k · n and k² numbers.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SplineData;
    /// use pm_numerics::Vec3;
    ///
    /// // A straight cubic lifted by 0.1 in its middle; its ends stay.
    /// let points = (0..5).map(|i| Vec3::new(f64::from(i), 0.0, 0.0)).collect();
    /// let knots = vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0];
    /// let data = SplineData::new(3, knots, false, points, Vec::new());
    /// let middle = Vec3::new(2.0, 0.1, 0.0);
    /// let lifted = data.through(&[(0.5, middle)], 1)?;
    /// assert!(lifted.eval(0.5).dist(middle) < 1e-15);
    /// assert_eq!([lifted.points()[0], lifted.points()[4]], [data.points()[0], data.points()[4]]);
    /// # Ok::<(), pm_numerics::SolveError>(())
    /// ```
    pub fn through(&self, places: &[(f64, Vec3)], held: usize) -> Result<SplineData, SolveError> {
        assert!(
            self.weights.is_empty(),
            "the points of a rational curve are no means of its control points alone"
        );
        let n = self.points.len();
        let moves = |i: usize| self.periodic || (i >= held && i + held < n);
        let mut shares = Matrix::zeros(places.len(), n);
        for (k, &(t, _)) in places.iter().enumerate() {
            for (i, value) in self.shares_at(t).filter(|&(i, _)| moves(i)) {
                shares[(k, i)] += value;
            }
        }
        let missing: Vec<Vec3> = places.iter().map(|&(t, place)| place - self.eval(t)).collect();
        // The least move m with S · m = missing is Sᵀ · (S · Sᵀ)⁻¹ · missing.
        let transposed = shares.transposed();
        let by = shares.times(&transposed).cholesky()?.solve_points(&missing);
        let points = self.points.iter().enumerate().map(|(i, &point)| {
            let shares = transposed.row(i).iter().zip(&by);
            shares.fold(point, |at, (&share, &by)| at + by * share)
        });
        Ok(SplineData {
            points: points.collect(),
            ..self.clone()
        })
    }

    /// The curve of the data as the chain of its pieces: one NURBS over the whole range where no knot has a multiplicity
    /// above degree − 2 (periodic: one closed piece), otherwise the pieces of the cut at every such knot
    /// ([`SplineCut`]), each a NURBS of the kernel over its range in the parameter of the data, the last one ending
    /// where the first begins on periodic data. Rational where the data have weights.
    ///
    /// # Returns
    /// The chain, closed for periodic data.
    ///
    /// # Errors
    /// [`NurbsError::Singular`] with the parameter of the data where a piece is not provably regular (the curve folds
    /// or stands still there): the check of every NURBS of the kernel ([`crate::Nurbs::new`]);
    /// [`NurbsError::KnotsTooClose`] for distinct knots within the parameter resolution.
    ///
    /// # Cost
    /// The cut ([`SplineCut::pieces`]) and the regularity of every piece.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SplineData;
    /// use pm_numerics::Vec3;
    ///
    /// // A quadratic of four points is two pieces, one per span; a cubic of five points with a simple knot is one.
    /// let quadratic = SplineData::new(
    ///     2,
    ///     vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0],
    ///     false,
    ///     vec![Vec3::ZERO, Vec3::X, Vec3::new(2.0, 1.0, 0.0), Vec3::new(3.0, 1.0, 0.0)],
    ///     Vec::new(),
    /// );
    /// assert_eq!(quadratic.chain().expect("regular").pieces().len(), 2);
    /// let cubic = SplineData::new(
    ///     3,
    ///     vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0],
    ///     false,
    ///     (0..5).map(|i| Vec3::new(i as f64, (i % 2) as f64, 0.0)).collect(),
    ///     Vec::new(),
    /// );
    /// assert_eq!(cubic.chain().expect("regular").pieces().len(), 1);
    /// ```
    pub fn chain(&self) -> Result<CurveChain, NurbsError> {
        let curve = |knots: KnotVector, points: Vec<Vec3>, weights: Vec<f64>| {
            NurbsCurve::new(Arc::new(knots), points, weights).map(|c| Curve::Nurbs(Arc::new(c)))
        };
        let (lo, hi) = self.range();
        if let Ok(knots) = KnotVector::new(self.degree, self.knots.clone(), self.periodic) {
            let whole = curve(knots, self.points.clone(), self.weights.clone())?;
            return Ok(CurveChain::new(
                vec![ChainPiece::new(whole, lo, hi, false)],
                self.periodic,
            ));
        }
        let (knots, line) = (&self.unrolled, self.unrolled_line());
        let rational = !self.weights.is_empty();
        let pieces = match SplineCut::new(self.degree, self.periodic, knots, vec![line.clone()]) {
            Some(cut) => cut.pieces(),
            // No kink inside the range: the seam of periodic data is the only knot of too high a multiplicity.
            None => SplineCut::whole(self.degree, knots, vec![line])
                .expect("the unrolled data fit their knots")
                .pieces(),
        };
        let mut chain = Vec::with_capacity(pieces.len());
        for piece in pieces {
            let knots = KnotVector::new(self.degree, piece.knots, false)?;
            let line = &piece.lines[0];
            let points = line.iter().map(|&(q, w)| q * (1.0 / w)).collect();
            let weights = if rational {
                line.iter().map(|&(_, w)| w).collect()
            } else {
                Vec::new()
            };
            chain.push(ChainPiece::new(
                curve(knots, points, weights)?,
                piece.range.0,
                piece.range.1,
                false,
            ));
        }
        Ok(CurveChain::new(chain, self.periodic))
    }
}

#[cfg(test)]
#[path = "spline_data_tests.rs"]
mod tests;
