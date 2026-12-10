//! The rebuild of a chain of curves as one clean B-spline of a chosen degree: by a number of control points, or with
//! the fewest control points that come within a tolerance of the chain ([`GeometricAlgorithmsChain::rebuilt`]).
//!
//! The rebuild fits B-spline data (a degree p, knots over [0, 1] and n control points) to the chain by least squares
//! ([`SplineData::least_squares`]). The parameter of the data is the share of the arc length of the chain at the start,
//! and the Greville abscissa of a control point is its share of the curve.
//!
//! - **Knots.** A kept corner (a joint the caller keeps) is a knot of multiplicity p at its share of the arc length,
//!   its control point held on the corner: the stretches between kept corners have nothing in common, and the data
//!   are one list of control points. The simple knots are spread over the stretches in proportion to their lengths
//!   (largest remainder, of two equal remainders the earlier stretch first), evenly within each stretch. Without kept
//!   corners the knots are uniform.
//! - **Held points.** With ends held, the first and last control points lie on the ends of the chain; with tangents
//!   held, the second and the second to last lie on the tangents of the chain at its ends, at lengths the least squares
//!   find, which must come out positive.
//! - **Places.** The least squares weigh places evenly in arc length: max([`FIT_SAMPLES_PER_SPAN`], p + 1) on each span
//!   of the data, so that every span has as many as its polynomial has coefficients, and [`FIT_SAMPLES_PER_SPAN`] on
//!   each span of every curve of the chain, so that the fit sees every detail of it. The start of every piece of the
//!   chain is one of them, and so is every kept corner.
//! - **Parameter correction.** The parameter of every place moves to the foot of its point on the fit, within its
//!   stretch, and the fit is solved again. The rounds end with the first that does not lower the deviation by more than
//!   [`FIT_ACCURACY`]; of the last two fits the one with the smaller deviation is the result.
//! - **Deviation**, both ways: from the places of the chain to the fit (at their feet), and from the fit between two
//!   neighbouring feet to the chain (projected onto the pieces of the two places).
//! - **Count or tolerance.** With a tolerance, the search starts at the fewest control points, doubles the spans until
//!   the fit lies within it, then halves the interval between the last count above and the first within. Where even
//!   the most control points miss, the fit with the smallest deviation found is the result, and it says so.
//! - **Closed chain.** The data are periodic: as smooth where the chain closes as at any simple knot. With kept corners
//!   they begin at the first of them, and the seam is a kept corner, its control point the last one.
//!
//! **Cost:** one fit is a least squares within its band and a foot per place per round; the tolerance method about
//! 2 log₂ n fits. The places of the chain cost a search for a parameter by arc length each.

use std::cmp::Ordering;

use pm_geometry::{
    ChainPiece, ControlLaying, CurveChain, CurveEval, FIT_MAX_SPANS, FIT_SAMPLES_PER_SPAN, MAX_NURBS_DEGREE,
    MeasuredChain, NurbsError, SplineData, representative_from,
};
use pm_numerics::{
    Comparison, FIT_ACCURACY, LINEAR_RESOLUTION, SolveError, Vec3, clamp_exact, classify, compare_exact,
    compare_with_tolerance, largest_exact,
};

use crate::curve_distance::foot_near;

/// The lowest degree of a rebuild: a quadratic is the lowest degree that bends.
pub const REBUILD_MIN_DEGREE: u32 = 2;

/// How a rebuild finds its number of control points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RebuildMethod {
    /// This many control points.
    Count(u32),
    /// The fewest control points whose fit lies within this deviation of the chain, in mm.
    Tolerance(f64),
}

/// What a rebuild of a chain builds ([`GeometricAlgorithmsChain::rebuilt`]): the degree, how many control points, and
/// what is held. Shared by every feature that rebuilds a curve.
///
/// `keep_corners` is the caller's: it decides which joints of the chain are kept ([`GeometricAlgorithmsChain::rebuilt`]
/// takes them).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rebuild {
    /// The degree, from [`REBUILD_MIN_DEGREE`] to [`MAX_NURBS_DEGREE`].
    pub degree: u32,
    /// How the number of control points is found.
    pub method: RebuildMethod,
    /// Whether the first and the last control point lie on the ends of an open chain.
    pub hold_ends: bool,
    /// Whether the second and the second to last control point lie on the tangents of an open chain at its ends.
    pub hold_tangents: bool,
    /// Whether the corners of the chain are kept as corners.
    pub keep_corners: bool,
}

impl Rebuild {
    /// The fewest control points of a rebuild with `corners` kept corners, of a `closed` chain or an open one: one span
    /// per stretch, p(k + 1) + 1 for k kept corners of an open chain and p · k of a closed one; at least p + 1, the
    /// fewest of any B-spline data of degree p (a closed chain without a kept corner, or with one, which takes a simple
    /// knot more); at least 4 with the tangents of an open chain held (the two points on the tangents are two points).
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{Rebuild, RebuildMethod};
    ///
    /// let quadratic = Rebuild {
    ///     degree: 2,
    ///     method: RebuildMethod::Count(3),
    ///     hold_ends: true,
    ///     hold_tangents: false,
    ///     keep_corners: false,
    /// };
    /// assert_eq!((quadratic.fewest(0, false), quadratic.fewest(1, false), quadratic.fewest(2, true)), (3, 5, 4));
    /// assert_eq!((quadratic.fewest(0, true), quadratic.fewest(1, true)), (3, 3));
    /// let tangents = Rebuild { hold_tangents: true, ..quadratic };
    /// assert_eq!(tangents.fewest(0, false), 4);
    /// ```
    pub fn fewest(&self, corners: usize, closed: bool) -> u32 {
        let (p, k) = (self.degree, u32::try_from(corners).expect("fewer than 2³² corners"));
        let spans = if closed { p * k } else { p * (k + 1) + 1 };
        let held = if !closed && self.hold_tangents { 4 } else { 0 };
        spans.max(p + 1).max(held)
    }

    /// The most control points: [`FIT_MAX_SPANS`] + p, the most spans of any fit of the kernel.
    ///
    /// # Cost
    /// O(1).
    pub fn most(&self) -> u32 {
        u32::try_from(FIT_MAX_SPANS).expect("the most spans of a fit fit 32 bits") + self.degree
    }
}

/// Why a rebuild fails.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RebuildError {
    /// The least squares have no unique solution ([`SolveError::Singular`]); the places make every span determined, so
    /// this guards rather than happens.
    Singular,
    /// A held tangent came out with a length that is not positive: the curve would leave its end backwards. `end` is
    /// 0 for the start, 1 for the end.
    TangentNotHeld {
        /// 0 for the start, 1 for the end.
        end: usize,
    },
    /// A length, a parameter by arc length or a fit that is not regular: the rebuild cannot be measured.
    NotConverged,
}

/// A kept corner of a rebuild: the control point held on it, its knot and the joint of the chain it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RebuiltCorner {
    /// The index of the control point on the corner.
    pub point: usize,
    /// The knot of the data at the corner, of multiplicity p: its share of the arc length; 0 for the seam of a closed
    /// chain, where its data begin and end.
    pub share: f64,
    /// The joint of the chain: the start of this piece.
    pub joint: usize,
}

/// A place of a rebuild on the chain and its foot on the fit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RebuiltPlace {
    /// The parameter of the foot on the data.
    pub t: f64,
    /// The piece of the chain the place lies on.
    pub piece: usize,
    /// The parameter of the curve of that piece at the place.
    pub at: f64,
}

/// The result of a rebuild ([`GeometricAlgorithmsChain::rebuilt`]).
///
/// Invariant: the data have knots over [0, 1]; every corner names a control point of the data and a joint of the chain;
/// the places ascend along the chain, their feet in the range of the data. Established by
/// [`GeometricAlgorithmsChain::rebuilt`].
///
/// # Cost
/// The data and 24 bytes per place.
#[derive(Clone, Debug, PartialEq)]
pub struct Rebuilt {
    data: SplineData,
    corners: Vec<RebuiltCorner>,
    start_piece: usize,
    deviation: f64,
    reached: bool,
    rounds: usize,
    places: Vec<RebuiltPlace>,
}

impl Rebuilt {
    /// The B-spline data of the fit, without weights, its parameter over [0, 1].
    pub fn data(&self) -> &SplineData {
        &self.data
    }

    /// The kept corners in the order of the data.
    pub fn corners(&self) -> &[RebuiltCorner] {
        &self.corners
    }

    /// The piece of the chain at whose start the data begin: 0, but the first kept corner of a closed chain.
    pub fn start_piece(&self) -> usize {
        self.start_piece
    }

    /// The deviation of the fit from the chain, both ways, in mm.
    pub fn deviation(&self) -> f64 {
        self.deviation
    }

    /// False where a tolerance was asked and even the most control points miss it; true otherwise.
    pub fn reached(&self) -> bool {
        self.reached
    }

    /// The number of control points.
    pub fn count(&self) -> usize {
        self.data.points().len()
    }

    /// How many rounds of the parameter correction the fit took.
    pub fn rounds(&self) -> usize {
        self.rounds
    }

    /// The share of the curve of every control point: its Greville abscissa ([`SplineData::greville`]).
    ///
    /// # Cost
    /// O(n · p), one allocation.
    pub fn shares(&self) -> Vec<f64> {
        self.data.greville()
    }

    /// The places of the chain the fit was measured at, along the chain.
    pub fn places(&self) -> &[RebuiltPlace] {
        &self.places
    }

    /// The deviation of a curve of the same parameter, e.g. the fit with its control points moved, from the chain at
    /// the places of the rebuild: per place the parameter of its foot on the fit and the distance of `curve` there from
    /// the piece of the chain of the place, projected near the place.
    ///
    /// # Parameters
    /// - `chain`: the chain the rebuild was made of.
    /// - `curve`: data with the knots of the fit, e.g. its control points moved.
    ///
    /// # Preconditions
    /// `chain` is the chain the rebuild was made of; `curve` has the range of the fit.
    ///
    /// # Cost
    /// One evaluation and one projection per place.
    pub fn deviations(&self, chain: &CurveChain, curve: &SplineData) -> Vec<(f64, f64)> {
        self.places
            .iter()
            .map(|place| {
                let point = curve.eval(place.t);
                let piece = &chain.pieces()[place.piece];
                let foot = foot_near(&piece.curve, point, piece.t0, piece.t1, place.at);
                (place.t, foot.at.dist(point))
            })
            .collect()
    }
}

/// A place of the chain the least squares weigh: its share of the arc length, the piece and the parameter of its curve
/// there, the point, and the stretch of the data it lies in.
#[derive(Clone, Copy, Debug)]
struct Place {
    share: f64,
    piece: usize,
    at: f64,
    point: Vec3,
}

/// A kept corner while rebuilding: its share of the arc length, the joint of the chain and the point.
#[derive(Clone, Copy, Debug)]
struct Corner {
    share: f64,
    joint: usize,
    point: Vec3,
}

/// A fit of one count, after its rounds.
#[derive(Clone, Debug)]
struct Fit {
    data: SplineData,
    lengths: Vec<f64>,
    corner_points: Vec<usize>,
    deviation: f64,
    rounds: usize,
    places: Vec<RebuiltPlace>,
}

/// What a rebuild of one chain fits at every count: the chain measured, its kept corners and stretches, its ends and
/// the places on the spans of its curves.
struct Rebuilding<'c> {
    chain: &'c CurveChain,
    measured: MeasuredChain,
    degree: usize,
    hold_ends: bool,
    hold_tangents: bool,
    /// The kept corners along the chain; of a closed chain the first at the share 0.
    corners: Vec<Corner>,
    /// The ranges of the stretches between the kept corners and the ends, in shares.
    stretches: Vec<(f64, f64)>,
    /// The places on the spans of the curves of the chain, along it.
    input: Vec<Place>,
    /// The point and the unit tangent in the direction of travel at the start and at the end of an open chain.
    ends: [(Vec3, Vec3); 2],
}

/// The failure of a measurement of the chain or of a fit as a [`RebuildError`].
fn not_converged(_: SolveError) -> RebuildError {
    RebuildError::NotConverged
}

impl<'c> Rebuilding<'c> {
    /// The rebuild of `chain` with the kept joints `kept` (ascending; of a closed chain the first at 0).
    ///
    /// # Errors
    /// [`RebuildError::NotConverged`] where a length or a parameter by arc length does not converge.
    fn new(chain: &'c CurveChain, kept: &[usize], rebuild: &Rebuild) -> Result<Rebuilding<'c>, RebuildError> {
        let measured = MeasuredChain::new(chain).map_err(not_converged)?;
        let total = measured.length();
        let pieces = chain.pieces();
        let corners: Vec<Corner> = kept
            .iter()
            .map(|&j| Corner {
                share: measured.lengths()[..j].iter().sum::<f64>() / total,
                joint: j,
                point: pieces[j].start(),
            })
            .collect();
        let mut bounds: Vec<f64> = corners.iter().map(|c| c.share).collect();
        if !chain.is_closed() || corners.is_empty() {
            bounds.insert(0, 0.0);
        }
        bounds.push(1.0);
        let stretches = bounds.windows(2).map(|w| (w[0], w[1])).collect();
        let mut input = Vec::new();
        for (k, piece) in pieces.iter().enumerate() {
            let breaks = piece.curve.spans(piece.t0, piece.t1);
            let spans: Vec<(f64, f64)> = breaks.windows(2).map(|w| (w[0], w[1])).collect();
            let ordered: Vec<(f64, f64)> = match piece.reversed {
                false => spans,
                true => spans.into_iter().rev().collect(),
            };
            for (a, b) in ordered {
                for i in 0..FIT_SAMPLES_PER_SPAN {
                    let along = i as f64 / FIT_SAMPLES_PER_SPAN as f64;
                    let share = if piece.reversed { 1.0 - along } else { along };
                    let t = piece.curve.at_length_share(a, b, share).map_err(not_converged)?;
                    let arc = measured.arc_at(k, t).map_err(not_converged)?;
                    input.push(Place {
                        share: arc / total,
                        piece: k,
                        at: t,
                        point: piece.curve.eval(t),
                    });
                }
            }
        }
        let last = pieces.len() - 1;
        if !chain.is_closed() {
            let end = &pieces[last];
            input.push(Place {
                share: 1.0,
                piece: last,
                at: end.end_parameter(),
                point: end.end(),
            });
        }
        let unit = |piece: &ChainPiece, t: f64| {
            piece
                .tangent_at(t)
                .normalized()
                .expect("a piece of a chain is regular at its ends")
        };
        let ends = [
            (pieces[0].start(), unit(&pieces[0], pieces[0].start_parameter())),
            (pieces[last].end(), unit(&pieces[last], pieces[last].end_parameter())),
        ];
        Ok(Rebuilding {
            chain,
            measured,
            degree: rebuild.degree as usize,
            hold_ends: rebuild.hold_ends,
            hold_tangents: rebuild.hold_tangents,
            corners,
            stretches,
            input,
            ends,
        })
    }

    /// Whether the data are periodic without a kept corner: a closed chain without one.
    fn cyclic(&self) -> bool {
        self.chain.is_closed() && self.corners.is_empty()
    }

    /// The number of spans of the data with `count` control points.
    fn spans(&self, count: usize) -> usize {
        let (p, k) = (self.degree, self.corners.len());
        match (self.chain.is_closed(), k) {
            (true, 0) => count,
            (true, k) => count - k * p + k,
            (false, k) => count + k - p * (k + 1),
        }
    }

    /// The knots of the data with `count` control points over [0, 1] (clamped, or one period of a closed chain), and
    /// the control point on every kept corner, in the order of the corners.
    fn knots(&self, count: usize) -> (Vec<f64>, Vec<usize>) {
        let (p, k) = (self.degree, self.corners.len());
        if self.cyclic() {
            return ((0..=count).map(|i| i as f64 / count as f64).collect(), Vec::new());
        }
        let closed = self.chain.is_closed();
        let simple = if closed { count - k * p } else { count - p - 1 - k * p };
        let per_stretch = self.spread(simple);
        let mut knots = vec![0.0; if closed { p } else { p + 1 }];
        let mut corner_points = Vec::with_capacity(k);
        if closed {
            // The seam is the first kept corner: its control point is the last.
            corner_points.push(count - 1);
        }
        for (j, (&(a, b), &s)) in self.stretches.iter().zip(&per_stretch).enumerate() {
            if j > 0 {
                corner_points.push(knots.len() - 1);
                knots.extend(std::iter::repeat_n(a, p));
            }
            knots.extend((1..=s).map(|i| a + (b - a) * i as f64 / (s + 1) as f64));
        }
        knots.extend(std::iter::repeat_n(1.0, if closed { 1 } else { p + 1 }));
        (knots, corner_points)
    }

    /// `simple` simple knots spread over the stretches in proportion to their lengths: each its whole share, the rest
    /// to the largest remainders, of two remainders whose lengths differ by less than the linear resolution the
    /// earlier stretch first.
    fn spread(&self, simple: usize) -> Vec<usize> {
        let quotas: Vec<f64> = self.stretches.iter().map(|&(a, b)| simple as f64 * (b - a)).collect();
        let mut counts: Vec<usize> = quotas.iter().map(|q| q.floor() as usize).collect();
        let given: usize = counts.iter().sum();
        // A remainder is a share of a knot: two lengths within the linear resolution give remainders within this.
        let tie = simple as f64 * LINEAR_RESOLUTION / self.measured.length();
        let mut chosen = vec![false; quotas.len()];
        for _ in given..simple {
            let mut best: Option<usize> = None;
            for (j, q) in quotas.iter().enumerate() {
                let remainder = q - counts[j] as f64;
                let better = match best {
                    None => true,
                    Some(b) => {
                        let best_remainder = quotas[b] - counts[b] as f64;
                        compare_with_tolerance(remainder, best_remainder, tie) == Comparison::Greater
                    }
                };
                if !chosen[j] && better {
                    best = Some(j);
                }
            }
            let j = best.expect("fewer knots left than stretches");
            chosen[j] = true;
            counts[j] += 1;
        }
        counts
    }

    /// How every control point of data with `count` control points and kept corners on `corner_points` is laid.
    fn layings(&self, count: usize, corner_points: &[usize]) -> Vec<ControlLaying> {
        let mut layings = vec![ControlLaying::Free; count];
        if !self.chain.is_closed() {
            let [(start, start_tangent), (end, end_tangent)] = self.ends;
            if self.hold_ends {
                layings[0] = ControlLaying::Held(start);
                layings[count - 1] = ControlLaying::Held(end);
            }
            if self.hold_tangents {
                layings[1] = ControlLaying::Along {
                    of: 0,
                    direction: start_tangent,
                };
                layings[count - 2] = ControlLaying::Along {
                    of: count - 1,
                    direction: -end_tangent,
                };
            }
        }
        for (corner, &point) in self.corners.iter().zip(corner_points) {
            layings[point] = ControlLaying::Held(corner.point);
        }
        layings
    }

    /// The places of a fit over `knots`: those of the curves of the chain and max([`FIT_SAMPLES_PER_SPAN`], p + 1)
    /// evenly on every span of the data, along the chain.
    ///
    /// # Errors
    /// [`RebuildError::NotConverged`] where a parameter by arc length does not converge.
    fn places(&self, knots: &[f64]) -> Result<Vec<Place>, RebuildError> {
        let per_span = FIT_SAMPLES_PER_SPAN.max(self.degree + 1);
        let mut places = self.input.clone();
        for w in knots.windows(2) {
            if compare_exact(w[0], w[1], "knots of one vector: a span has two distinct knots") != Ordering::Less {
                continue;
            }
            for i in 0..per_span {
                let share = w[0] + (w[1] - w[0]) * i as f64 / per_span as f64;
                let (piece, at) = self.measured.place_at_share(share).map_err(not_converged)?;
                places.push(Place {
                    share,
                    piece,
                    at,
                    point: self.chain.pieces()[piece].curve.eval(at),
                });
            }
        }
        places.sort_by(|a, b| compare_exact(a.share, b.share, "shares of places of one chain, in their order"));
        Ok(places)
    }

    /// The fit with `count` control points after its rounds of parameter correction.
    ///
    /// # Errors
    /// [`RebuildError::Singular`] for least squares without a unique solution, [`RebuildError::NotConverged`] for a
    /// fit that is not regular or a parameter that does not converge.
    fn fit(&self, count: usize) -> Result<Fit, RebuildError> {
        let (knots, corner_points) = self.knots(count);
        let layings = self.layings(count, &corner_points);
        let places = self.places(&knots)?;
        let points: Vec<Vec3> = places.iter().map(|p| p.point).collect();
        let mut ts: Vec<f64> = places.iter().map(|p| p.share).collect();
        let mut previous: Option<Fit> = None;
        let mut rounds = 0;
        loop {
            rounds += 1;
            let (data, lengths) = SplineData::least_squares(
                self.degree,
                knots.clone(),
                self.chain.is_closed(),
                &layings,
                &ts,
                &points,
            )
            .map_err(|_| RebuildError::Singular)?;
            let (feet, deviation) = self.measured_fit(&data, &places, &ts)?;
            let fit = Fit {
                data,
                lengths,
                corner_points: corner_points.clone(),
                deviation,
                rounds,
                places: places
                    .iter()
                    .zip(&feet)
                    .map(|(p, &t)| RebuiltPlace {
                        t,
                        piece: p.piece,
                        at: p.at,
                    })
                    .collect(),
            };
            // The rounds go on while each lowers the deviation by more than the accuracy of a fit.
            if let Some(before) = previous.take()
                && compare_with_tolerance(before.deviation, fit.deviation, FIT_ACCURACY) != Comparison::Greater
            {
                let kept = match compare_exact(
                    fit.deviation,
                    before.deviation,
                    "two deviations of fits of one count: the smaller fit is the result, a tie keeps the earlier",
                ) {
                    Ordering::Less => fit,
                    Ordering::Equal | Ordering::Greater => before,
                };
                return Ok(Fit { rounds, ..kept });
            }
            previous = Some(fit);
            ts = feet;
        }
    }

    /// The fewest control points from `fewest` to `most` whose fit lies within `tolerance` of the chain: from the
    /// fewest, the spans doubled until a fit lies within it, then the interval between the last count above it and the
    /// first within halved. With whether one was found: where even `most` misses, the fit with the smallest deviation.
    ///
    /// # Errors
    /// Those of [`Rebuilding::fit`].
    fn search(&self, tolerance: f64, fewest: usize, most: usize) -> Result<(Fit, bool), RebuildError> {
        // The deviation against the tolerance: within the linear resolution of it the measurement cannot tell.
        let within =
            |fit: &Fit| compare_with_tolerance(fit.deviation, tolerance, LINEAR_RESOLUTION) != Comparison::Greater;
        let mut closest: Option<Fit> = None;
        let mut above: Option<usize> = None;
        let mut count = fewest;
        let (mut first_within, mut found) = loop {
            let fit = self.fit(count)?;
            if within(&fit) {
                break (count, fit);
            }
            above = Some(count);
            let closer = closest.as_ref().is_none_or(|c| {
                compare_exact(
                    fit.deviation,
                    c.deviation,
                    "deviations of fits, the smallest kept; a tie keeps the earlier",
                ) == Ordering::Less
            });
            if closer {
                closest = Some(fit);
            }
            if count == most {
                return Ok((closest.expect("a fit was made"), false));
            }
            count = (count + self.spans(count)).min(most);
        };
        if let Some(mut last_above) = above {
            while first_within - last_above > 1 {
                let middle = last_above + (first_within - last_above) / 2;
                let fit = self.fit(middle)?;
                if within(&fit) {
                    (first_within, found) = (middle, fit);
                } else {
                    last_above = middle;
                }
            }
        }
        Ok((found, true))
    }

    /// The feet of the places on the fit `data`, from their parameters `ts`, each within its stretch, and the
    /// deviation of the fit both ways: the largest distance of a place from its foot, and of the fit halfway between
    /// two neighbouring feet from the chain, projected onto the pieces of the two places.
    ///
    /// # Errors
    /// [`RebuildError::NotConverged`] where the fit is not regular, so that it has no feet.
    fn measured_fit(&self, data: &SplineData, places: &[Place], ts: &[f64]) -> Result<(Vec<f64>, f64), RebuildError> {
        let base = data.chain().map_err(|e| match e {
            NurbsError::Singular(_) | NurbsError::KnotsTooClose(_) => RebuildError::NotConverged,
            other => panic!("the data of a rebuild make valid pieces, got {other:?}"),
        })?;
        let mut feet = Vec::with_capacity(places.len());
        let mut deviations = Vec::with_capacity(2 * places.len());
        for (place, &t) in places.iter().zip(ts) {
            let (foot, at) = self.foot(base.pieces(), place.share, place.point, t);
            feet.push(foot);
            deviations.push(at.dist(place.point));
        }
        let n = places.len();
        let pairs = if self.chain.is_closed() { n } else { n - 1 };
        for i in 0..pairs {
            let j = (i + 1) % n;
            let (a, b) = (feet[i], if j == 0 { feet[j] + 1.0 } else { feet[j] });
            let middle = representative_from((a + b) / 2.0, 0.0, 1.0);
            let point = data.eval(middle);
            let distance = |place: &Place| {
                let piece = &self.chain.pieces()[place.piece];
                foot_near(&piece.curve, point, piece.t0, piece.t1, place.at)
                    .at
                    .dist(point)
            };
            let (first, second) = (distance(&places[i]), distance(&places[j]));
            deviations.push(
                match compare_exact(first, second, "two distances of one point: the nearer piece") {
                    Ordering::Less | Ordering::Equal => first,
                    Ordering::Greater => second,
                },
            );
        }
        let deviation = largest_exact(
            deviations,
            0.0,
            "deviations of one fit, the largest of which is its deviation; a tie changes nothing",
        );
        Ok((feet, deviation))
    }

    /// The foot of `point` on the pieces `base` of the fit from the parameter `start`, within the stretch that holds
    /// `share`: on a lone periodic piece within half a period either way; otherwise from piece to piece of the stretch
    /// (of a closed chain without kept corners around the ring) as long as the foot runs off one into the next.
    fn foot(&self, base: &[ChainPiece], share: f64, point: Vec3, start: f64) -> (f64, Vec3) {
        if let [lone] = base
            && self.cyclic()
        {
            let foot = foot_near(&lone.curve, point, start - 0.5, start + 0.5, start);
            return (representative_from(foot.t, 0.0, 1.0), foot.at);
        }
        let (a, b) = self.stretch_of(share);
        let cyclic = self.cyclic();
        let n = base.len();
        let holds = |piece: &ChainPiece, t: f64| {
            compare_exact(
                piece.t1,
                t,
                "a parameter against the ends of the pieces of the data, knots",
            ) != Ordering::Less
        };
        let inside = |end: f64| {
            cyclic
                || compare_exact(end, a, "the ends of a piece against the stretch, knots") == Ordering::Greater
                    && compare_exact(end, b, "the ends of a piece against the stretch, knots") == Ordering::Less
        };
        let mut k = base.iter().position(|piece| holds(piece, start)).unwrap_or(n - 1);
        let mut shift = 0.0;
        let mut from = start;
        let mut way: Option<bool> = None;
        // Each move goes on in one way, so that after as many moves as pieces the foot has been sought on each.
        for moves in 0..=n {
            let piece = &base[k];
            let from_within = clamp_exact(from, piece.t0, piece.t1, "a parameter of the data brought into a piece");
            let foot = foot_near(&piece.curve, point, piece.t0, piece.t1, from_within);
            let at = |end: f64| {
                compare_exact(
                    foot.t,
                    end,
                    "the foot as the projection returns it, the end itself where it clamps",
                ) == Ordering::Equal
            };
            let last = moves == n;
            if !last && at(piece.t1) && way != Some(false) && inside(piece.t1) {
                way = Some(true);
                if k + 1 == n {
                    shift += 1.0;
                }
                k = (k + 1) % n;
                from = base[k].t0;
                continue;
            }
            if !last && at(piece.t0) && way != Some(true) && inside(piece.t0) {
                way = Some(false);
                if k == 0 {
                    shift -= 1.0;
                }
                k = (k + n - 1) % n;
                from = base[k].t1;
                continue;
            }
            let t = foot.t + shift;
            return (if cyclic { representative_from(t, 0.0, 1.0) } else { t }, foot.at);
        }
        unreachable!("the last move returns the foot")
    }

    /// The stretch that holds the share `share`: at a kept corner the one after it.
    fn stretch_of(&self, share: f64) -> (f64, f64) {
        *self
            .stretches
            .iter()
            .rev()
            .find(|&&(a, _)| compare_exact(a, share, "a share against the start of a stretch") != Ordering::Greater)
            .unwrap_or(&self.stretches[0])
    }
}

/// [`crate::GeometricAlgorithmsChain::rebuilt`] of `chain`.
pub(crate) fn rebuilt(chain: &CurveChain, kept: &[usize], rebuild: &Rebuild) -> Result<Rebuilt, RebuildError> {
    let n = chain.pieces().len();
    let closed = chain.is_closed();
    let max_degree = u32::try_from(MAX_NURBS_DEGREE).expect("the highest degree fits 32 bits");
    assert!(
        (REBUILD_MIN_DEGREE..=max_degree).contains(&rebuild.degree),
        "a rebuild has a degree from {REBUILD_MIN_DEGREE} to {max_degree}, got {}",
        rebuild.degree
    );
    assert!(
        kept.windows(2).all(|w| w[0] < w[1]) && kept.iter().all(|&j| j < n && (j > 0 || closed)),
        "the kept joints of a rebuild ascend and lie between two pieces, got {kept:?} of {n} pieces"
    );
    let (fewest, most) = (rebuild.fewest(kept.len(), closed), rebuild.most());
    match rebuild.method {
        RebuildMethod::Count(count) => assert!(
            (fewest..=most).contains(&count),
            "a rebuild has from {fewest} to {most} control points, got {count}"
        ),
        RebuildMethod::Tolerance(tolerance) => assert!(
            compare_with_tolerance(tolerance, LINEAR_RESOLUTION, FIT_ACCURACY) == Comparison::Greater,
            "the tolerance of a rebuild lies above the linear resolution, got {tolerance}"
        ),
    }
    // A closed chain with kept corners begins at the first of them.
    let start_piece = if closed && !kept.is_empty() { kept[0] } else { 0 };
    let turned = (start_piece > 0).then(|| chain.starting_at(start_piece));
    let used = turned.as_ref().unwrap_or(chain);
    let kept_used: Vec<usize> = kept.iter().map(|&j| (j + n - start_piece) % n).collect();
    let rebuilding = Rebuilding::new(used, &kept_used, rebuild)?;
    let (fit, reached) = match rebuild.method {
        RebuildMethod::Count(count) => (rebuilding.fit(count as usize)?, true),
        RebuildMethod::Tolerance(tolerance) => rebuilding.search(tolerance, fewest as usize, most as usize)?,
    };
    if !closed && rebuild.hold_tangents {
        // A control point within the linear resolution of the end gives no tangent.
        if let Some(end) = fit
            .lengths
            .iter()
            .position(|&length| classify(length, LINEAR_RESOLUTION) != Comparison::Greater)
        {
            return Err(RebuildError::TangentNotHeld { end });
        }
    }
    let back = |piece: usize| (piece + start_piece) % n;
    Ok(Rebuilt {
        corners: fit
            .corner_points
            .iter()
            .zip(&rebuilding.corners)
            .map(|(&point, corner)| RebuiltCorner {
                point,
                share: corner.share,
                joint: back(corner.joint),
            })
            .collect(),
        places: fit
            .places
            .iter()
            .map(|place| RebuiltPlace {
                piece: back(place.piece),
                ..*place
            })
            .collect(),
        data: fit.data,
        start_piece,
        deviation: fit.deviation,
        reached,
        rounds: fit.rounds,
    })
}

#[cfg(test)]
#[path = "rebuild_tests.rs"]
mod tests;
