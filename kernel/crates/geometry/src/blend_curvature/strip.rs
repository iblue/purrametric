//! Interpolate consecutive curvature strips on a shared transverse basis.
//! Transfer preceding end sections by knot insertion, including their two
//! longitudinal derivatives and the matching data on the supports.

use std::cmp::Ordering;
use std::sync::Arc;

use super::{CurvatureFit, CurvatureStation, KeptContacts, KeptProjections};
use crate::pieces::{Coefficients, bezier_form};
use crate::{DomainLimit, SurfaceEval, SurfaceSide};
use crate::{Join, KnotVector, NurbsCurve2, NurbsSurface, Pieces, SectionFit, SectionRejection, SectionSolution};
use crate::{clamp_ends, refined_points};
use pm_numerics::{
    Box2, CORRECTOR_TARGET, Comparison, LINEAR_RESOLUTION, LowerBound, Mat3, Newton, Range, SolveError, UpperBound,
    Vec2, Vec3, VectorSpace, compare_exact, equal_exact, is_sliver, total_order_key,
};

/// The comparison with a prescribed moving curvature section over
/// one or more intervals. [`crate::RowProofs::section_error`]
/// establishes the single-interval bounds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvatureBounds {
    /// Maximum displacement in model units at corresponding parameters.
    /// The fit also includes the displacement of the rolling centres.
    pub position: UpperBound,
    /// Lower bounds on the usable lengths beyond the two springs,
    /// in the normalized transverse coordinate.
    pub reach: [LowerBound; 2],
    /// Lower bound on the component of the fitted transverse derivative
    /// along the unit tangent of the prescribed section.
    pub forward: LowerBound,
    /// Number of accepted intervals covering the full strip.
    pub intervals: usize,
}

impl CurvatureBounds {
    /// Combine the checks of adjoining intervals. Both springs
    /// must keep the indicated reach throughout their common range.
    ///
    /// # Preconditions
    /// The intervals refer to the same transverse coordinate.
    ///
    /// # Cost
    /// Constant time and storage.
    ///
    /// # Examples
    /// ```
    /// # fn pair(a: pm_geometry::CurvatureBounds, b: pm_geometry::CurvatureBounds) {
    /// let whole = a.combined(b);
    /// assert_eq!(whole.intervals, a.intervals + b.intervals);
    /// # }
    /// ```
    pub fn combined(self, other: Self) -> Self {
        Self {
            position: self.position.larger(other.position),
            reach: std::array::from_fn(|i| self.reach[i].smaller(other.reach[i])),
            forward: self.forward.smaller(other.forward),
            intervals: self.intervals + other.intervals,
        }
    }

    /// Transfer the comparison to a refinement of the same rows.
    /// For each u control compare the v polynomials and their first
    /// derivatives ([`refinement_change`]), the rows side by side on the
    /// threads of the pool. The Bernstein weights in u sum to one throughout.
    /// A change in the derivative can reduce its component along
    /// any unit reference tangent by at most the length of the change.
    fn on_refinement(
        self,
        source: &NurbsSurface,
        joined: &NurbsSurface,
        rows: impl Iterator<Item = f64>,
        centre_gap: UpperBound,
    ) -> Option<Self> {
        let rows: Vec<f64> = rows.collect();
        let changes = pm_trace::map_slots_until(
            pm_trace::Module::Geometry,
            &rows,
            |&u| refinement_change(source, joined, u),
            Option::is_none,
        );
        let mut position = centre_gap;
        let mut speed = UpperBound::ZERO;
        for change in changes {
            let [gap, rate] = change?;
            position = position.larger(gap);
            speed = speed.larger(rate);
        }
        let forward = self.forward.minus(speed);
        let (lo, hi) = joined.v_knots().range();
        let reach = std::array::from_fn(|i| {
            let width = Range::point([-lo, hi][i]).minus(Range::point(1.0));
            self.reach[i].smaller(LowerBound::new(width.lo()))
        });
        forward.exceeds(UpperBound::ZERO).then_some(Self {
            position: self.position + position,
            forward,
            reach,
            ..self
        })
    }

    /// Bound a replacement row by its displacement from a checked row.
    /// Compare all centre coefficients, positions and transverse velocities
    /// on the new rectangle. The caller still checks both spring images.
    ///
    /// # Returns
    /// The transferred bounds, including any loss of transverse reach, or
    /// `None` if the rows differ in extent along u, the new transverse grid
    /// is not a refinement or forward motion cannot be established.
    ///
    /// # Preconditions
    /// Both strips represent the same prescribed section and branch.
    /// These bounds include the rolling centre and cover the entire
    /// polynomial row of `source` over `interval`.
    ///
    /// # Cost
    /// A search for each row and one scan of both sets of patches.
    /// Temporary storage is independent of the number of patches.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{CurvatureBounds, CurvatureStrip};
    /// # fn check(bounds: CurvatureBounds, old: &CurvatureStrip, new: &CurvatureStrip, span: pm_numerics::Range) {
    /// let transfer = bounds.on_replacement(old, new, span);
    /// let fits = transfer.is_some_and(|b| b.position.value() <= pm_numerics::FIT_ACCURACY);
    /// # }
    /// ```
    pub fn on_replacement(self, source: &CurvatureStrip, target: &CurvatureStrip, interval: Range) -> Option<Self> {
        let row = |path: &Pieces<Vec3>| {
            let i = path.piece(interval.hi());
            let breaks = path.breaks();
            equal_exact(
                &(breaks[i], breaks[i + 1]),
                &interval.ends(),
                "the two knots delimiting this row",
            )
            .then(|| path.bezier_ranges::<3>(i))
        };
        let mut gap = UpperBound::ZERO;
        for (a, b) in row(&source.centres)?.into_iter().zip(row(&target.centres)?) {
            gap = gap.larger(UpperBound::length_over::<3>(std::array::from_fn(|i| a[i].minus(b[i]))));
        }
        self.on_refinement(&source.net, &target.net, std::iter::once(interval.lo()), gap)
    }

    /// The common usable interval in v. Round both limits inwards.
    ///
    /// # Preconditions
    /// These bounds were obtained for a strip with springs at −1 and +1.
    ///
    /// # Cost
    /// Constant time and storage.
    ///
    /// # Examples
    /// ```
    /// # fn check(bounds: pm_geometry::CurvatureBounds) {
    /// let range = bounds.transverse_range();
    /// assert!(range.lo() < -1.0 && range.hi() > 1.0);
    /// # }
    /// ```
    pub fn transverse_range(self) -> Range {
        let [a, b] = self.reach.map(|r| Range::point(1.0).plus(Range::point(r.value())).lo());
        Range::new(-a, b)
    }
}

/// The rows of a strip whose motion is verified, with the bounds there ([`CurvatureStrip::proven`]).
///
/// Invariant: `rows` begins and ends at knots of the strip in u. Established by whoever checks the rows, kept by
/// [`CurvatureStrip::continued_by`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProvenRows {
    /// The rows, from the first knot of the first to the last knot of the last.
    pub rows: Range,
    /// The bounds of the motion over all of them.
    pub motion: CurvatureBounds,
}

impl ProvenRows {
    /// Whether the row that begins at the knot `u` of the strip is one of them.
    fn begin_at(&self, u: f64) -> bool {
        let (lo, hi) = self.rows.ends();
        let from = |knot| compare_exact(u, knot, "knots of one strip, whose rows begin and end at them");
        from(lo) != Ordering::Less && from(hi) == Ordering::Less
    }

    /// Both stretches as one where `next` begins where this one ends. None where rows without a proof, or none at all,
    /// lie between them.
    fn joined(self, next: Self) -> Option<Self> {
        let adjoin = equal_exact(
            &self.rows.hi(),
            &next.rows.lo(),
            "the ends of two stretches, both the parameter held at the join where they adjoin",
        );
        adjoin.then(|| Self {
            rows: self.rows.union(next.rows),
            motion: self.motion.combined(next.motion),
        })
    }
}

/// The largest separation and the largest change of the first derivative in v, in that order, between the row of
/// `source` at `u` and the patches of `joined` on that row, which refines it: per patch of `joined` and each of its
/// polynomial lines in v, the line of the patch of `source` that holds it, compared over the span of the patch. None
/// where a patch of `joined` has another u interval than the row of `source`, or lies in no single patch of it.
///
/// # Preconditions
/// Both nets are polynomial biquintics, and `u` lies in their knot domains in u.
///
/// # Cost
/// One extraction of the row of each net and, per patch of `joined`, six comparisons of two quintics over a part
/// ([`Segment::compare_polynomial_controls_over`]); fixed buffers on the stack besides the rows.
fn refinement_change(source: &NurbsSurface, joined: &NurbsSurface, u: f64) -> Option<[UpperBound; 2]> {
    use crate::pieces::{PIECE_DEGREE, PIECE_POINTS};
    use crate::{Patch, Segment};
    let mut position = UpperBound::ZERO;
    let mut speed = UpperBound::ZERO;
    let mut row = source.patch_row(u).peekable();
    for patch in joined.patch_row(u) {
        let r = patch.region();
        let span = Range::new(r.min.y, r.max.y);
        while compare_exact(row.peek()?.region().max.y, span.lo(), "ordered knots of the refinement")
            != std::cmp::Ordering::Greater
        {
            row.next();
        }
        let old = row.peek()?;
        let before = old.region();
        if !equal_exact(
            &(before.min.x, before.max.x),
            &(r.min.x, r.max.x),
            "preserve each u interval",
        ) || !equal_exact(
            &Range::new(before.min.y, before.max.y).meet_exact(span),
            &Some(span),
            "each refined patch lies in one original patch",
        ) {
            return None;
        }
        for i in 0..=PIECE_DEGREE {
            let line = |p: &Patch| {
                let rect = p.region();
                let points = std::array::from_fn::<_, PIECE_POINTS, _>(|j| p.point(i, j));
                Segment::polynomial(rect.min.y, rect.max.y, &points)
            };
            let [gap, change] = line(old).compare_polynomial_controls_over::<2>(&line(&patch), span.ends(), |_, _| {});
            position = position.larger(gap);
            speed = speed.larger(change);
        }
    }
    Some([position, speed])
}

/// End data of an open strip in its original coordinates. The three
/// entries of each jet are the value, velocity and acceleration in u.
/// [`CurvatureStrip::boundary`] preserves the outer control points.
pub struct CurvatureBoundary {
    /// Longitudinal parameter at the join.
    pub u: f64,
    /// Common clamped transverse basis of the three rows.
    pub basis: Arc<KnotVector>,
    /// The weight of each transverse control, the same in every row;
    /// empty for a polynomial strip.
    pub weights: Vec<f64>,
    /// Control rows in order of increasing transverse parameter.
    pub rows: Join<Vec<Vec3>>,
    /// Centre of the rolling ball and its first two derivatives.
    pub centre: Join<Vec3>,
    /// The two spring jets in the support frames of the solve.
    pub images: [Join<Vec2>; 2],
}

/// How closely the band of a strip meets its supports along the springs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpringOrder {
    /// With the normal of the support: a conic, whose curvature at its
    /// ends is its own.
    Normal,
    /// With the normal and the curvature of the support.
    Curvature,
}

/// A candidate biquintic Surface, the rolling centres and the two
/// spring PCurves on the solver supports. [`Self::interpolate`] uses
/// the same station grid throughout. Agreement between stations
/// needs a separate check.
#[derive(Clone, Debug, PartialEq)]
pub struct CurvatureStrip {
    /// Surface with the springs at v = −1 and +1, quintic along u.
    /// Polynomial, or for a conic rational and quadratic in v with
    /// weights that change only across v.
    pub net: Arc<NurbsSurface>,
    /// How the net meets the supports at the springs.
    pub order: SpringOrder,
    /// Path of the spring ball. The centre may be stationary.
    pub centres: Arc<Pieces<Vec3>>,
    /// Fitted support coordinates in order of increasing v. Open
    /// PCurves end with the data of the strip.
    pub springs: [Arc<NurbsCurve2>; 2],
    /// The rows whose motion is verified, if any are. A strip that goes on beyond its Edge may owe the proof of its
    /// further rows ([`Self::unproven_rows`]): they place whatever the sheet of a blend is cut with, and no Face lies
    /// on one before it is proven. Any change to the controls or centres invalidates the bounds.
    pub proven: Option<ProvenRows>,
    /// The proofs of the contact of rows with the supports, shared by the strips of one blend: by the data each reads,
    /// so that no change of the strip invalidates them. Empty for a strip of [`Self::interpolate`].
    pub contacts: Arc<KeptContacts>,
}

/// The point in which a strip closes where its two supports become
/// tangent, with the motion of the sections as they come up to it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvatureTouch {
    /// Longitudinal parameter at which the supports touch.
    pub u: f64,
    /// The common point of the supports, in which both contacts end.
    pub point: Vec3,
    /// The unit normal of both supports there, on either side.
    pub normal: Vec3,
    /// The derivatives by u of both contacts there. They are the same, to
    /// the bit, where the supports open slower than linearly.
    pub rates: [Vec3; 2],
    /// Centre of the rolling ball there and its derivative by u.
    pub centre: [Vec3; 2],
    /// Place on each solver support and its derivative by u, which the
    /// partials of the support map to the derivative of its contact.
    pub images: [[Vec2; 2]; 2],
}

/// The way of a closing row from the jet `from` at the last section to the
/// value and rate `to`, the parameter growing by `length`, which is
/// negative at a lower end: the quartic with these five values, in the
/// power basis over the share of the way.
fn closing_way<P: VectorSpace>(length: f64, from: Join<P>, to: [P; 2]) -> Coefficients<P> {
    let [start, rate, bend] = [from[0], from[1] * length, from[2] * (length * length / 2.0)];
    let left = to[0] - start - rate - bend;
    let slope = to[1] * length - rate - bend * 2.0;
    [start, rate, bend, left * 4.0 - slope, slope - left * 3.0, P::ZERO]
}

/// The Bézier points of a closing row in increasing u from its `way`. The
/// last two points of the way follow from the value and rate `to` at its end
/// alone, to the bit: ways to one end with one rate end in the same points.
fn closing_points<P: VectorSpace>(length: f64, way: &Coefficients<P>, to: [P; 2]) -> Coefficients<P> {
    let mut points = bezier_form(way);
    let last = points.len() - 1;
    points[last] = to[0];
    points[last - 1] = to[0] - to[1] * (length / last as f64);
    if compare_exact(length, 0.0, "the direction of the row, whose length is not 0") == Ordering::Less {
        points.reverse();
    }
    points
}

/// Restrict the continuations and insert knots into the retained region.
/// The target is a common refinement over the intersection of the domains.
fn transfer(source: &KnotVector, rows: &mut [Vec<Vec3>], target: &KnotVector) {
    if source == target {
        return;
    }
    let mut knots = source.knots().to_vec();
    let mut lines: Vec<Vec<_>> = rows.iter().map(|row| row.iter().map(|&p| (p, 1.0)).collect()).collect();
    let (lo, hi) = target.range();
    clamp_ends(source.degree(), &mut knots, &mut lines, lo, hi);
    let restricted = KnotVector::new(source.degree(), knots, false)
        .expect("clamping inside the outer spans of a common basis preserves resolved knots");
    for (row, line) in rows.iter_mut().zip(lines) {
        row.clear();
        row.extend(line.into_iter().map(|(p, _)| p));
        *row = refined_points(&restricted, row, target);
    }
}

impl CurvatureStrip {
    /// Interpolate the sections of one march. Fixed joints share their
    /// position while keeping the two limiting rates.
    ///
    /// # Parameters
    /// - `solutions` are the distinct stations in increasing u.
    /// - `sections` supplies the prescribed position and rate at each
    ///   station, twice at each joint, left limit first.
    /// - `joints` lists the indices in `solutions` of the shared stations.
    /// - `closed` uses periodic interpolation, including the winding of the springs.
    /// - `joins` specifies the lower and upper boundaries held through second order.
    /// - `kept` holds the projections of earlier fits of the same strip ([`CurvatureFit::project_kept`]).
    ///
    /// # Returns
    /// One strip between successive ends and joints, in increasing u.
    /// The common v range retains the continuation available on every
    /// section and both adjoining boundaries. Firmer bounds on usable
    /// reach require comparison with the moving sections.
    ///
    /// # Preconditions
    /// At least two stations with resolved spacing. The joint indices
    /// are strictly increasing and interior. Every boundary is from an
    /// incident strip at the same parameter and in the same coordinates.
    /// A closed march covers one period with at least two intervals,
    /// coincident ends, matching rates and no joints or neighbours.
    ///
    /// # Errors
    /// [`SectionRejection::Fit`] if the common transverse projection
    /// fails or the longitudinal system cannot be solved. A failed
    /// spline construction returns [`SectionRejection::Interpolation`].
    ///
    /// # Cost
    /// One [`CurvatureFit::project_kept`] over all sections. For n sections
    /// and m transverse controls, O(nm) storage and interpolation work
    /// at fixed degree plus knot insertion for any common refinement.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{CurvatureStrip, CurvatureStation, KeptProjections, SectionSolution};
    /// # fn strips(balls: &[SectionSolution], sections: &[CurvatureStation]) {
    /// let kept = KeptProjections::default();
    /// let strips = CurvatureStrip::interpolate(balls, sections, &[], false, [None; 2], &kept).unwrap();
    /// assert_eq!(strips.len(), 1);
    /// assert_eq!(strips[0].net.u_knots(), strips[0].springs[0].knots());
    /// # }
    /// ```
    pub fn interpolate(
        solutions: &[SectionSolution],
        sections: &[CurvatureStation],
        joints: &[usize],
        closed: bool,
        joins: [Option<&CurvatureBoundary>; 2],
        kept: &KeptProjections,
    ) -> Result<Vec<Self>, SectionRejection> {
        assert!(solutions.len() >= 2, "a strip needs an interval");
        assert!(
            !closed || (solutions.len() >= 3 && joints.is_empty() && joins.iter().all(Option::is_none)),
            "a periodic strip needs at least two spans and no joins"
        );
        let last = solutions.len() - 1;
        assert!(
            joints.iter().all(|&index| 0 < index && index < last) && joints.windows(2).all(|w| w[0] < w[1]),
            "the joints are distinct interior stations in increasing order"
        );
        assert_eq!(
            sections.len(),
            solutions.len() + joints.len(),
            "two limits at each joint"
        );
        let ts: Vec<_> = solutions.iter().map(|s| s.u).collect();
        for (neighbour, u) in joins.into_iter().zip([ts[0], ts[last]]) {
            assert!(
                neighbour.is_none_or(|b| equal_exact(&b.u, &u, "the adjoining strips use the same end parameter")),
                "the held boundary must belong to this end"
            );
        }
        let reject = |error| SectionRejection::Fit {
            interval: (ts[0], ts[last]),
            error,
            deviation: None,
        };
        let mut fit = CurvatureFit::project_kept(sections, kept).map_err(reject)?;
        let basis = if joins.iter().all(Option::is_none) {
            fit.basis
        } else {
            let adjacent = joins.into_iter().flatten().map(|b| b.basis.as_ref());
            let common = fit.common_basis(adjacent).map_err(reject)?;
            for pair in &mut fit.rows {
                transfer(&fit.basis, pair, &common);
            }
            common
        };
        let basis = Arc::new(basis);
        let mut rows = fit.rows;
        let neighbours = joins.map(|end| {
            end.map(|b| {
                let mut rows = b.rows.clone();
                transfer(&b.basis, &mut rows, &basis);
                rows
            })
        });
        let mut strips = Vec::with_capacity(joints.len() + 1);
        let mut a = 0;
        for (i, b) in joints.iter().copied().chain([last]).enumerate() {
            let outer = [a == 0, b == last];
            let l = a + i;
            if a != 0 {
                let (before, after) = rows.split_at_mut(l);
                after[0][0].clone_from(&before[l - 1][0]);
            }
            let held = [0, 1].map(|j| {
                neighbours[j]
                    .as_ref()
                    .filter(|_| outer[j])
                    .map(|r| r.each_ref().map(Vec::as_slice))
            });
            let ts = &ts[a..=b];
            let net = CurvatureFit::surface(ts, basis.clone(), &rows[l..=b + i], closed, held)?;
            let spring = |k: usize| {
                let images = [0, 1].map(|j| joins[j].filter(|_| outer[j]).map(|end| end.images[k]));
                let curve = SectionFit::spring_pcurve(ts, &solutions[a..=b], k, closed, images)?;
                let curve = if closed {
                    curve
                } else {
                    curve.bounded([crate::DomainLimit::EndOfData; 2])
                };
                Ok::<_, SectionRejection>(Arc::new(curve.on_knots(net.u_knots())))
            };
            let ends = [0, 1].map(|j| joins[j].filter(|_| outer[j]).map(|end| end.centre));
            let path = SectionFit::interpolate(ts, closed.then_some(Vec3::ZERO), ends, |j| {
                let s = &solutions[a + j];
                Ok([s.ball, s.ball_rate])
            })?;
            strips.push(Self {
                order: SpringOrder::Curvature,
                proven: None,
                contacts: Arc::default(),
                centres: Arc::new(Pieces::from_bezier(ts.to_vec(), &path)),
                springs: [spring(0)?, spring(1)?],
                net: Arc::new(net),
            });
            a = b;
        }
        Ok(strips)
    }

    /// Extend one open end with a strip fitted against its boundary.
    /// The common transverse domain is the one of the extension. The
    /// joined strip shares the kept contact proofs of this strip.
    /// Only the blossom spanning the join needs a new control row.
    /// This is a candidate for verification, without domain limits.
    /// The bounds of the proven rows on either side enclose the changes to
    /// position and transverse speed. Rows proven up to the join on both
    /// sides are proven as one stretch. Otherwise the proven rows are those of
    /// this strip, or of the extension where this strip has none. The caller
    /// must test the new bounds against the budget and recheck the support images.
    ///
    /// # Preconditions
    /// Both strips come from [`Self::interpolate`]. The extension
    /// holds [`Self::boundary`] of this strip at end 0 or 1. Its
    /// transverse knots refine the retained basis.
    ///
    /// # Errors
    /// [`SectionRejection::Interpolation`] for an unresolved knot
    /// interval or a singular joined Surface or spring.
    ///
    /// # Cost
    /// O(rows × columns) new controls and the cost of transverse
    /// knot insertion and the regularity check. Transferring motion
    /// bounds visits each patch once with fixed-size stack buffers, the
    /// rows side by side on the threads of the pool.
    ///
    /// # Examples
    /// ```
    /// # fn extend(core: &pm_geometry::CurvatureStrip, next: &pm_geometry::CurvatureStrip) {
    /// let whole = core.continued_by(next, 1).unwrap();
    /// assert_eq!(whole.net.u_knots().range().1, next.net.u_knots().range().1);
    /// # }
    /// ```
    pub fn continued_by(&self, extension: &Self, end: usize) -> Result<Self, SectionRejection> {
        use crate::NurbsCurve;
        use SectionRejection::Interpolation;
        assert!(end < 2, "one of two ends of the strip");
        let v = extension.net.v_knots();
        let source = self.net.v_knots();
        let mut rows: Vec<_> = self
            .net
            .points()
            .chunks_exact(source.count())
            .map(<[_]>::to_vec)
            .collect();
        transfer(source, &mut rows, v);
        // Knot insertion rounds each control on its own. A row that is one
        // point stays one, to the bit.
        for (at, given) in rows.iter_mut().zip(self.net.points().chunks_exact(source.count())) {
            if given
                .iter()
                .all(|p| equal_exact(p, &given[0], "a row of a pole as given"))
            {
                at.fill(given[0]);
            }
        }
        let old: Vec<_> = rows.into_iter().flatten().collect();
        let new = extension.net.points();
        let (first, last, a, b) = if end == 1 {
            (self, extension, old.as_slice(), new)
        } else {
            (extension, self, new, old.as_slice())
        };
        let mut breaks = first.centres.breaks().to_vec();
        let rest = last.centres.breaks();
        let join = breaks.len() - 1;
        assert!(
            equal_exact(
                &breaks[join],
                &rest[0],
                "the held parameter is copied from the preceding strip"
            ),
            "the strips meet at the held section"
        );
        let width = breaks[join] - breaks[join - 1];
        let next_width = rest[1] - rest[0];
        breaks.extend_from_slice(&rest[1..]);
        let along = Arc::new(KnotVector::c2_quintics(&breaks, false).map_err(Interpolation)?);
        let count = v.count();
        let mut controls = Vec::with_capacity(along.count() * count);
        let keep = a.len() - 2 * count;
        controls.extend_from_slice(&a[..keep]);
        for i in keep..keep + count {
            controls.push(NurbsCurve::across_join(a[i - count], a[i], width, next_width));
        }
        controls.extend_from_slice(&b[2 * count..]);
        // The weights change only across v, and are those of every row.
        let weights = self.boundary(end).weights;
        let weights = weights.repeat(along.count());
        let net = NurbsSurface::new(along, v.clone(), controls, weights).map_err(Interpolation)?;
        // The joined strip ends with its data, as each of its parts.
        let data = net.knot_range();
        let net = net.limited_to_data(data);
        let mut pieces = first.centres.coefficients().to_vec();
        pieces.extend_from_slice(last.centres.coefficients());
        let spring = |i: usize| {
            first.springs[i]
                .joined(&last.springs[i])
                .map(Arc::new)
                .map_err(Interpolation)
        };
        let carried = |strip: &Self| {
            let proven = strip.proven?;
            let rows = strip.net.u_knots().intervals().map(|(_, u, _)| u);
            let proven_rows = rows.filter(|&u| proven.begin_at(u));
            let motion = proven
                .motion
                .on_refinement(&strip.net, &net, proven_rows, UpperBound::ZERO)?;
            Some(ProvenRows { motion, ..proven })
        };
        let (own, new) = (carried(self), carried(extension));
        let in_order = if end == 1 { own.zip(new) } else { new.zip(own) };
        let proven = in_order.and_then(|(a, b)| a.joined(b)).or(own).or(new);
        Ok(Self {
            order: self.order,
            proven,
            contacts: Arc::clone(&self.contacts),
            net: Arc::new(net),
            centres: Arc::new(Pieces::from_power(breaks, pieces)),
            springs: [spring(0)?, spring(1)?],
        })
    }

    /// The rows with prescribed sections ([`Self::prescribed`]) that hold a part of `within` wider than a sliver and
    /// have no proof of their motion yet ([`Self::proven`]): per stretch of rows that follow one another its knots, in
    /// increasing u. A row that closes the strip in a point follows no section and owes no such proof.
    ///
    /// # Preconditions
    /// The strip is open and `within` lies in its longitudinal domain.
    ///
    /// # Cost
    /// O(rows).
    ///
    /// # Examples
    /// ```
    /// # fn inspect(strip: &pm_geometry::CurvatureStrip) {
    /// let (lo, hi) = strip.net.u_knots().range();
    /// let whole = pm_numerics::Range::new(lo, hi);
    /// let all_are_proven = strip.proven.is_some_and(|proven| proven.rows == strip.prescribed());
    /// assert_eq!(strip.unproven_rows(whole).is_empty(), all_are_proven);
    /// # }
    /// ```
    pub fn unproven_rows(&self, within: Range) -> Vec<Vec<f64>> {
        let mut stretches: Vec<Vec<f64>> = Vec::new();
        let Some(within) = within.meet_exact(self.prescribed()) else {
            return stretches;
        };
        let mut follows = false;
        for (_, a, b) in self.net.u_knots().intervals() {
            let is_asked = Range::new(a, b)
                .meet_exact(within)
                .is_some_and(|part| !is_sliver(part.lo(), part.hi()));
            let is_unproven = is_asked && !self.proven.is_some_and(|proven| proven.begin_at(a));
            match stretches.last_mut() {
                Some(last) if is_unproven && follows => last.push(b),
                _ if is_unproven => stretches.push(vec![a, b]),
                _ => {}
            }
            follows = is_unproven;
        }
        stretches
    }

    /// This strip with the motion of the `rows` verified as well, within the bounds `motion` over all of them.
    ///
    /// # Preconditions
    /// `rows` begins and ends at knots of the strip and overlaps or adjoins the rows already proven, so that the proven
    /// rows stay one stretch. The bounds hold for the controls and the centres as they are.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// # fn prove(strip: pm_geometry::CurvatureStrip, motion: pm_geometry::CurvatureBounds) {
    /// let (lo, hi) = strip.net.u_knots().range();
    /// let whole = pm_numerics::Range::new(lo, hi);
    /// assert!(strip.with_proof(whole, motion).unproven_rows(whole).is_empty());
    /// # }
    /// ```
    pub fn with_proof(self, rows: Range, motion: CurvatureBounds) -> Self {
        let new = ProvenRows { rows, motion };
        let proven = self.proven.map_or(new, |old| {
            assert!(
                old.rows.meet_exact(rows).is_some(),
                "the rows proven at {rows:?} lie apart from those at {:?}",
                old.rows
            );
            ProvenRows {
                rows: old.rows.union(rows),
                motion: old.motion.combined(motion),
            }
        });
        Self {
            proven: Some(proven),
            ..self
        }
    }

    /// This strip with the Surface confined to `rows` and, across them, to the reach that the bounds of its proven rows
    /// certify ([`CurvatureBounds::transverse_range`]). Its open sides end every search there
    /// ([`crate::DomainLimit::EndOfData`]). The polynomials, the centres and the PCurves are unchanged.
    ///
    /// # Preconditions
    /// The strip has proven rows. `rows` lies in the longitudinal domain of its Surface, covers the period of a closed
    /// strip and holds the rows that close it in a point.
    ///
    /// # Cost
    /// Constant time with sole ownership of the net. If the Surface is shared, cloning it copies the control points and
    /// its caches.
    ///
    /// # Examples
    /// ```
    /// # fn confine(strip: pm_geometry::CurvatureStrip) {
    /// use pm_geometry::SurfaceEval;
    /// let rows = strip.proven.expect("a core is proven with its fit").rows;
    /// let domain = strip.confined_to(rows).net.domain(pm_numerics::Box2::unbounded());
    /// assert_eq!((domain.range.min.x, domain.range.max.x), rows.ends());
    /// # }
    /// ```
    pub fn confined_to(self, rows: Range) -> Self {
        let proven = self
            .proven
            .expect("the proven rows of a strip certify its reach across");
        let across = proven.motion.transverse_range();
        let region = Box2::new(Vec2::new(rows.lo(), across.lo()), Vec2::new(rows.hi(), across.hi()));
        Self {
            net: Arc::new(Arc::unwrap_or_clone(self.net).limited_to_data(region)),
            ..self
        }
    }

    /// Whether the strip closes in a point at the lower (0) or upper (1)
    /// end, where its supports become tangent ([`Self::closed_at`]). The
    /// row at that end is then a closing row.
    ///
    /// # Preconditions
    /// `end` is 0 or 1.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// # fn ends(strip: &pm_geometry::CurvatureStrip) {
    /// // Without a closing row the whole strip has prescribed sections.
    /// if !strip.closes(0) && !strip.closes(1) {
    ///     assert_eq!(strip.prescribed().ends(), strip.net.u_knots().range());
    /// }
    /// # }
    /// ```
    pub fn closes(&self, end: usize) -> bool {
        assert!(end < 2, "one of two ends of the strip");
        let side = [SurfaceSide::UMin, SurfaceSide::UMax][end];
        self.net.domain(self.net.knot_range()).limit(side) == Some(DomainLimit::Pole)
    }

    /// The part of the parameters over which the strip follows prescribed
    /// sections: all of them without the rows that close it in a point
    /// ([`Self::closed_at`]). Its ends are knots.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// # fn rows(strip: &pm_geometry::CurvatureStrip) {
    /// let (lo, hi) = strip.net.u_knots().range();
    /// let part = strip.prescribed();
    /// assert!(lo <= part.lo() && part.hi() <= hi);
    /// # }
    /// ```
    pub fn prescribed(&self) -> Range {
        let breaks = self.centres.breaks();
        let last = breaks.len() - 1;
        Range::new(
            breaks[usize::from(self.closes(0))],
            breaks[last - usize::from(self.closes(1))],
        )
    }

    /// The closing row at the lower (0) or upper (1) end, if the strip has
    /// one there: its two knots.
    ///
    /// # Preconditions
    /// `end` is 0 or 1.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// # fn rows(strip: &pm_geometry::CurvatureStrip) {
    /// if let Some(row) = strip.closing_row(1) {
    ///     assert_eq!(row.lo(), strip.prescribed().hi());
    /// }
    /// # }
    /// ```
    pub fn closing_row(&self, end: usize) -> Option<Range> {
        let (lo, hi) = self.centres.range();
        let part = self.prescribed();
        self.closes(end)
            .then(|| [Range::new(lo, part.lo()), Range::new(part.hi(), hi)][end])
    }

    /// The strip closed in a point at one end by a single row, from its
    /// last prescribed section there to the place where the supports touch.
    /// A strip with weights keeps them in the row.
    ///
    /// Every control column runs on with its value, first and second
    /// derivative and arrives in the point. Its rate there lies between
    /// those of the two contacts as its place lies between the springs in
    /// the last section. The quartic of these five values reproduces a
    /// section whose width falls with the distance to the end or with its
    /// square, the usual ways in which two supports become tangent. The row
    /// meets the strip C² and ends in a pole of the net.
    ///
    /// Contacts with one rate leave the tangent plane at the pole to the
    /// second derivatives of the columns, in which the errors of the fit
    /// weigh most. A term of the fifth degree, which changes nothing at the
    /// strip nor in the value and the rate at the point, then gives all of
    /// them the same height over the tangent plane of the supports, so that
    /// the pole has that plane.
    ///
    /// The row follows no prescribed section, and no curvature is claimed
    /// on it: across a pole a Surface can take the curvature of two
    /// supports only where these agree. How thin the last section has to be
    /// and that the row stays at both supports is for the caller to show.
    ///
    /// # Parameters
    /// - `end` is the end to close, lower (0) or upper (1).
    /// - `touch` is the point beyond that end.
    ///
    /// # Returns
    /// The strip with one more row. Its motion is unproven.
    ///
    /// # Preconditions
    /// The strip is open and does not close at `end` yet. `touch.u` lies
    /// beyond that end, and the last section there has a width.
    ///
    /// # Errors
    /// [`SectionRejection::Interpolation`] where the closing row is not a
    /// regular Surface up to its pole. So it is where the supports open
    /// with the third power of the distance or slower: the width of the
    /// sections falls with that power, the columns arrive with the same
    /// first and second derivative, and only their third ones still tell
    /// them apart. A pole takes its tangent plane from the first two.
    ///
    /// # Cost
    /// Six controls per column and that of [`Self::continued_by`].
    ///
    /// # Examples
    /// ```
    /// # fn close(strip: &pm_geometry::CurvatureStrip, touch: &pm_geometry::CurvatureTouch) {
    /// let whole = strip.closed_at(1, touch).expect("the supports open at once");
    /// assert!(whole.closes(1));
    /// assert_eq!(whole.prescribed().hi(), strip.net.u_knots().range().1);
    /// # }
    /// ```
    pub fn closed_at(&self, end: usize, touch: &CurvatureTouch) -> Result<Self, SectionRejection> {
        use SectionRejection::Interpolation;
        assert!(!self.closes(end), "a strip closes once at an end");
        let from = self.boundary(end);
        let length = touch.u - from.u;
        assert!(
            compare_exact(
                length,
                0.0,
                "the place of the touch against the end of the strip, both as given"
            ) == [Ordering::Less, Ordering::Greater][end],
            "the supports touch beyond the end of the strip"
        );
        let [left, right] = [-1.0, 1.0].map(|v| self.net.eval(from.u, v));
        let chord = right - left;
        let mut breaks = vec![from.u, touch.u];
        breaks.sort_by_key(|&u| total_order_key(u));
        let rate_at = |p: Vec3| {
            let across = (p - left).dot(chord) / chord.dot(chord);
            touch.rates[0] + (touch.rates[1] - touch.rates[0]) * across
        };
        let common_rate = equal_exact(
            &touch.rates[0],
            &touch.rates[1],
            "the rates of both contacts, given as one where they are",
        );
        // The height over the tangent plane that the second derivative of a way has at its end.
        let bend = |way: &Coefficients<Vec3>| (way[2] * 2.0 + way[3] * 6.0 + way[4] * 12.0).dot(touch.normal);
        let level = [-1.0, 1.0]
            .map(|v| {
                let at = self.net.derivatives(from.u, v, 2);
                let jet = [at.at(0, 0), at.at(1, 0), at.at(2, 0)];
                bend(&closing_way(length, jet, [touch.point, rate_at(jet[0])]))
            })
            .into_iter()
            .sum::<f64>()
            / 2.0;
        let row: Vec<_> = (0..from.basis.count())
            .map(|j| {
                let jet = from.rows.each_ref().map(|r| r[j]);
                let to = [touch.point, rate_at(jet[0])];
                let mut way = closing_way(length, jet, to);
                if common_rate {
                    // s³ (1 − s)² / 2 has the second derivative 1 at s = 1 and no other value or derivative up to the
                    // second at either end.
                    let lift = touch.normal * ((level - bend(&way)) / 2.0);
                    way[3] = way[3] + lift;
                    way[4] = way[4] - lift * 2.0;
                    way[5] = lift;
                }
                closing_points(length, &way, to)
            })
            .collect();
        let points = (0..crate::pieces::PIECE_POINTS)
            .flat_map(|i| row.iter().map(move |column| column[i]))
            .collect();
        let along = KnotVector::c2_quintics(&breaks, false).map_err(Interpolation)?;
        // The weights change only across v: each control runs on as a polynomial of its own.
        let weights = from.weights.repeat(along.count());
        let net = NurbsSurface::new(Arc::new(along), from.basis.clone(), points, weights).map_err(Interpolation)?;
        let spring = |i: usize| {
            let way = closing_way(length, from.images[i], touch.images[i]);
            let piece = closing_points(length, &way, touch.images[i]);
            NurbsCurve2::from_c2_quintics(&breaks, &[piece], None)
                .map(|curve| Arc::new(curve.bounded([DomainLimit::EndOfData; 2])))
                .map_err(Interpolation)
        };
        let centres = closing_points(length, &closing_way(length, from.centre, touch.centre), touch.centre);
        let row = Self {
            net: Arc::new(net),
            order: self.order,
            springs: [spring(0)?, spring(1)?],
            centres: Arc::new(Pieces::from_bezier(breaks.clone(), &[centres])),
            proven: None,
            contacts: Arc::clone(&self.contacts),
        };
        self.continued_by(&row, end)
    }

    /// Partition a retained longitudinal interval at every knot.
    /// Each pair gives the full knot span in the original period
    /// and its retained part in the caller's unrolled coordinates.
    /// Cuts preserve the original span used for contact budgets.
    /// Where an end of the interval lies a rounding beside a knot,
    /// the sliver between the two ([`pm_numerics::is_sliver`]) is no
    /// row: its points are those of the next row within the parameter
    /// resolution. An interval that is a sliver itself keeps its rows.
    ///
    /// # Preconditions
    /// The finite interval has positive length inside the domain.
    /// Its endpoints may cross the seam of a periodic strip.
    ///
    /// # Cost
    /// One list of spring joints, then a knot search per retained span.
    ///
    /// # Examples
    /// ```
    /// # fn inspect(strip: &pm_geometry::CurvatureStrip) {
    /// let (lo, hi) = strip.net.u_knots().range();
    /// let interval = pm_numerics::Range::new(lo, hi);
    /// assert_eq!(strip.retained_rows(interval).count(), strip.net.u_knots().intervals().count());
    /// # }
    /// ```
    pub fn retained_rows(&self, interval: Range) -> impl Iterator<Item = (Range, Range)> + '_ {
        let on = &self.springs[0];
        let inside = on.domain(interval.lo(), interval.hi()).range;
        assert!(
            equal_exact(&inside, &Some(interval), "a restriction to the represented spring")
                && !equal_exact(&interval.lo(), &interval.hi(), "distinct bounds of the retained part"),
            "a nonempty retained interval of this strip"
        );
        let knots = on.knots();
        let is_short = is_sliver(interval.lo(), interval.hi());
        let mut lo = interval.lo();
        on.joints(lo, interval.hi())
            .into_iter()
            .map(|(u, _)| u)
            .chain([interval.hi()])
            .filter_map(move |hi| {
                let from = std::mem::replace(&mut lo, hi);
                let is_row = if is_short {
                    !equal_exact(&from, &hi, "a cut coincides with a knot of the spring")
                } else {
                    !is_sliver(from, hi)
                };
                is_row.then(|| {
                    let part = Range::new(from, hi);
                    let j = knots.span(knots.reduce(part.middle())) as isize;
                    (Range::new(knots.knot(j), knots.knot(j + 1)), part)
                })
            })
    }

    /// Check that the fitted strip supplies the station at u. The
    /// caller keeps the original parameter, including the number
    /// of turns used by each periodic support PCurve.
    ///
    /// # Preconditions
    /// The requested station is finite.
    ///
    /// # Errors
    /// [`crate::BlendSurfaceError::NoSection`] with
    /// [`crate::DomainLimit::EndOfData`] outside an open strip.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// # fn ends(strip: &pm_geometry::CurvatureStrip) {
    /// let (a, b) = strip.net.u_knots().range();
    /// assert!(strip.check_station(a).is_ok());
    /// assert!(strip.check_station(b).is_ok());
    /// # }
    /// ```
    pub fn check_station(&self, u: f64) -> Result<(), crate::BlendSurfaceError> {
        let knots = self.net.u_knots();
        let (a, b) = knots.range();
        match pm_numerics::Range::new(a, b).holds(knots.reduce(u)) {
            pm_numerics::Placement::Within => Ok(()),
            pm_numerics::Placement::Before | pm_numerics::Placement::Beyond => {
                let why = SectionRejection::Domain(crate::DomainLimit::EndOfData);
                Err(crate::BlendSurfaceError::NoSection(crate::SectionStop::unresolved(
                    u, why,
                )))
            }
        }
    }

    /// The fitted rolling centre at u, repeated with the Surface on
    /// a closed strip. No direction of travel is required at the centre.
    ///
    /// # Preconditions
    /// The parameter belongs to the fitted longitudinal interval or
    /// a periodic copy of it.
    ///
    /// # Cost
    /// A binary search and one quintic evaluation.
    ///
    /// # Examples
    /// ```
    /// # fn centre(strip: &pm_geometry::CurvatureStrip) {
    /// let start = strip.net.u_knots().range().0;
    /// assert_eq!(strip.centre(start), strip.centres.eval(start));
    /// # }
    /// ```
    pub fn centre(&self, u: f64) -> Vec3 {
        self.centres.eval(self.net.u_knots().reduce(u))
    }

    /// The direction in which the section moves along the strip as u grows: the unit normal, on that side, of the
    /// plane through the centre and the tangent of the section at its middle. Empty where that tangent points at the
    /// centre or vanishes.
    ///
    /// The middle of the section keeps its direction from the centre and its tangent apart for every turn, where the
    /// directions to the two springs become parallel as the section gets thin or opens to a half turn. The side
    /// follows from the order of the two springs, as for a circle ([`crate::SectionCircle::motion`]), so it is known
    /// also where the section stands still.
    ///
    /// # Preconditions
    /// The parameter belongs to the fitted longitudinal interval or
    /// a periodic copy of it.
    ///
    /// # Cost
    /// The first derivatives of the net and one centre.
    ///
    /// # Examples
    /// ```
    /// # fn motion(strip: &pm_geometry::CurvatureStrip) {
    /// use pm_geometry::SurfaceEval;
    /// let start = strip.net.u_knots().range().0;
    /// let along = strip.section_motion(start).expect("a section with a plane");
    /// // The spring moves forward with the section.
    /// assert!(strip.net.derivatives(start, -1.0, 1).at(1, 0).dot(along) > 0.0);
    /// # }
    /// ```
    pub fn section_motion(&self, u: f64) -> Option<Vec3> {
        let u = self.net.u_knots().reduce(u);
        let middle = self.net.derivatives(u, 0.0, 1);
        // The tangent runs from the left spring to the right one.
        middle
            .at(0, 1)
            .cross(middle.at(0, 0) - self.centres.eval(u))
            .normalized()
    }

    /// Find a ray from a rolling centre through the strip to a point.
    /// The whole Curve at a fixed u participates even when it leaves
    /// the plane of the prescribed section.
    ///
    /// # Parameters
    /// - `point` is in the coordinates of the Surface.
    /// - `seed` selects the local branch in `region`.
    /// - `region` restricts the allowed stations and transverse parameters.
    ///
    /// # Returns
    /// The parameters of the point on the strip and the signed distance
    /// beyond it along the ray. Both ends of the segment between that
    /// point and the query must see the same orientation. The search
    /// makes no uniqueness assertion outside this local branch.
    ///
    /// # Preconditions
    /// A finite region of the fitted Surface containing the seed.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] for an unresolved root,
    /// [`SolveError::Singular`] for a collapsed or folded frame.
    ///
    /// # Cost
    /// A three variable Newton solve, one Surface and centre evaluation
    /// with first derivatives per iterate. No allocation.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{CurvatureStrip, SurfaceEval};
    /// # fn station(strip: &CurvatureStrip) {
    /// let region = strip.net.knot_range();
    /// let uv = region.center();
    /// let p = strip.net.eval(uv.x, uv.y);
    /// let (_, gap) = strip.radial_place(p, uv, region).unwrap();
    /// assert!(gap.abs() <= pm_numerics::LINEAR_RESOLUTION);
    /// # }
    /// ```
    pub fn radial_place(&self, point: Vec3, seed: Vec2, region: Box2) -> Result<(Vec2, f64), SolveError> {
        assert!(
            region.is_finite() && region.contains(seed) && self.net.domain(region).is_whole(region),
            "the starting ray belongs to a finite search region of the strip"
        );
        // R = C + t (S − C). The varying column of the Jacobian
        // after removing the factor t from R_v is affine in t.
        let frame = |u, v| {
            let at = self.net.derivatives(u, v, 1);
            let [centre, rate, ..] = self.centres.derivatives_at(self.net.u_knots().reduce(u), 1);
            let ray = at.at(0, 0) - centre;
            let difference = at.at(1, 0) - rate;
            let along = move |t: f64| rate + difference * t;
            (centre, ray, along, at.at(0, 1))
        };
        let [u, v, t] = Newton::solve(
            |&[u, v, t]| {
                let (centre, ray, along, across) = frame(u, v);
                let d = centre + ray * t - point;
                let jacobian = Mat3::from_columns(along(t), across * t, ray);
                (d.into(), std::array::from_fn(|i| jacobian.row(i).into()))
            },
            [seed.x, seed.y, 1.0],
            [region.min.x, region.min.y, 0.0],
            [region.max.x, region.max.y, f64::INFINITY],
            CORRECTOR_TARGET,
        )?;
        let (centre, ray, along, across) = frame(u, v);
        if !(centre + ray * t).coincides(point, LINEAR_RESOLUTION) {
            return Err(SolveError::NotConverged);
        }
        let direction = ray.normalized().ok_or(SolveError::Singular)?;
        let side = |s| -> Result<Comparison, SolveError> {
            let normal = along(s).cross(across).normalized().ok_or(SolveError::Singular)?;
            Ok(normal.side_within(direction, ray.length() * s, LINEAR_RESOLUTION))
        };
        let start = side(1.0)?;
        if start == Comparison::Within || start != side(t)? {
            return Err(SolveError::Singular);
        }
        Ok((Vec2::new(u, v), ray.length() * (t - 1.0)))
    }

    /// Take an end section in the original basis including its two
    /// longitudinal derivatives and the centre and support jets.
    ///
    /// # Parameters
    /// `end` selects the lower (0) or upper (1) end.
    ///
    /// # Preconditions
    /// An open strip produced by [`Self::interpolate`] and a valid end index.
    ///
    /// # Cost
    /// Linear work and storage in the number of transverse controls.
    ///
    /// # Examples
    /// ```
    /// # fn upper(strip: &pm_geometry::CurvatureStrip) {
    /// let join = strip.boundary(1);
    /// assert_eq!(join.u, strip.net.u_knots().range().1);
    /// # }
    /// ```
    pub fn boundary(&self, end: usize) -> CurvatureBoundary {
        let along = self.net.u_knots();
        assert!(end < 2 && !along.is_periodic(), "an end of an open strip");
        let (lo, hi) = along.range();
        let u = [lo, hi][end];
        let index = end * (along.count() - 1);
        let rows = CurvatureFit::end_rows(&self.net, end);
        let images = self.springs.each_ref().map(|on| {
            assert_eq!(on.knots(), along, "both springs use the longitudinal basis");
            let data = on.derivatives_at(u, 2);
            [on.points()[index], data[1], data[2]]
        });
        let [point, rate, acceleration, _] = self.centres.derivatives_at(u, 2);
        CurvatureBoundary {
            centre: [point, rate, acceleration],
            u,
            basis: self.net.v_knots().clone(),
            weights: self
                .net
                .weights()
                .iter()
                .copied()
                .take(self.net.v_knots().count())
                .collect(),
            rows,
            images,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_numerics::Vec3;

    use super::*;

    /// The degree of the nets of a strip in both directions.
    const DEGREE: usize = 5;

    /// A clamped quintic basis over [a, b] with the inner knots `inner`, each once.
    fn basis(a: f64, b: f64, inner: &[f64]) -> Arc<KnotVector> {
        let knots = [vec![a; DEGREE + 1], inner.to_vec(), vec![b; DEGREE + 1]].concat();
        Arc::new(KnotVector::new(DEGREE, knots, false).unwrap())
    }

    /// A biquintic bump over [0, 1] × [−1, 1] in one patch.
    fn bump() -> NurbsSurface {
        let points = (0..=DEGREE)
            .flat_map(|i| (0..=DEGREE).map(move |j| (i, j)))
            .map(|(i, j)| {
                let height = f64::from(u8::from((i * j) % 4 == 1)) / 8.0;
                Vec3::new(i as f64 / 5.0, -1.0 + 2.0 * j as f64 / 5.0, height)
            })
            .collect();
        NurbsSurface::new(basis(0.0, 1.0, &[]), basis(-1.0, 1.0, &[]), points, Vec::new()).unwrap()
    }

    /// The angle about the axis over which the ball of [`around_a_room`] rolls.
    const ROLLED: f64 = 0.3;

    /// The strip of a ball of radius 1 that rolls about z in the corner of the floor z = 0, on its left, and the wall of
    /// a round room of radius 4, over the angles from 0 to [`ROLLED`]. Its centre runs on the circle of radius 3.
    fn around_a_room() -> CurvatureStrip {
        use crate::{Cylinder, Frame, Surface, test_support::plane};
        let (room, path) = (4.0, 3.0);
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let wall = Surface::Cylinder(Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap(), room));
        let balls: Vec<_> = (0..=3)
            .map(|k| {
                let u = ROLLED * f64::from(k) / 3.0;
                let (out, along) = (radial(u), radial(u + std::f64::consts::FRAC_PI_2));
                let contacts = [out * path, out * room + Vec3::Z];
                let places = [&floor, &wall].map(|s| s.uv_of(contacts[usize::from(s == &wall)], Vec2::new(u, 1.0)));
                let [on_floor, on_wall] = places.map(|place| place.expect("a contact on its support"));
                let ahead = floor
                    .uv_of(contacts[0] + along * path, Vec2::ZERO)
                    .expect("the floor is flat")
                    - on_floor;
                SectionSolution {
                    u,
                    x: [on_floor.x, on_floor.y, on_wall.x, on_wall.y],
                    rate: [ahead.x, ahead.y, 1.0, 0.0],
                    ball: out * path + Vec3::Z,
                    ball_rate: along * path,
                    radius: 1.0,
                    radius_rate: 0.0,
                    radius_accel: 0.0,
                    contacts,
                    contact_rates: [along * path, along * room],
                }
            })
            .collect();
        let sections: Vec<_> = balls
            .iter()
            .map(|s| CurvatureStation::at([&floor, &wall], s, 0.5).unwrap())
            .collect();
        CurvatureStrip::interpolate(&balls, &sections, &[], false, [None; 2], &KeptProjections::default())
            .unwrap()
            .pop()
            .unwrap()
    }

    /// The unit vector at the angle `u` about z from x.
    fn radial(u: f64) -> Vec3 {
        let (sin, cos) = pm_numerics::sin_cos(u);
        Vec3::new(cos, sin, 0.0)
    }

    #[test]
    fn a_section_moves_along_the_circle_its_ball_rolls_on_and_has_no_plane_through_a_centre_on_it() {
        let strip = around_a_room();
        for k in 0..=12 {
            let u = ROLLED * f64::from(k) / 12.0;
            let along = strip.section_motion(u).expect("a section with a plane");
            let expected = radial(u + std::f64::consts::FRAC_PI_2);
            assert!(along.dist(expected) < 1e-7, "{u}: {along:?} against {expected:?}");
        }
        // The same net with its centre on the middle of the first section.
        let middle = strip.net.eval(0.0, 0.0);
        let still = [middle, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO];
        let centred = CurvatureStrip {
            centres: Arc::new(Pieces::from_power(vec![0.0, ROLLED], vec![still])),
            ..strip
        };
        assert_eq!(centred.section_motion(0.0), None);
    }

    /// Bounds of a proof of `intervals` intervals of `strip` within `position`, whose reach is that of the net.
    fn bounds(strip: &CurvatureStrip, position: f64, intervals: usize) -> CurvatureBounds {
        let (lo, hi) = strip.net.v_knots().range();
        CurvatureBounds {
            position: UpperBound::new(position),
            reach: [-1.0 - lo, hi - 1.0].map(LowerBound::new),
            forward: LowerBound::new(0.5),
            intervals,
        }
    }

    /// The knots of `strip` along its course, from the first to the last.
    fn knots(strip: &CurvatureStrip) -> Vec<f64> {
        let mut knots = vec![strip.net.u_knots().range().0];
        knots.extend(strip.net.u_knots().intervals().map(|(_, _, b)| b));
        knots
    }

    #[test]
    fn the_rows_without_a_proof_are_told_in_stretches_and_a_proof_beside_the_proven_ones_joins_them() {
        let strip = around_a_room();
        let [a, b, c, d] = knots(&strip)[..] else {
            panic!("three rows")
        };
        let whole = Range::new(a, d);
        assert_eq!(strip.unproven_rows(whole), [vec![a, b, c, d]]);
        let first = bounds(&strip, 1e-7, 2);
        let middle = strip.with_proof(Range::new(b, c), first);
        assert_eq!(middle.unproven_rows(whole), [vec![a, b], vec![c, d]]);
        // A part of a row asks for all of it. A part that goes past a knot by a rounding does not ask for the next row.
        assert_eq!(middle.unproven_rows(Range::new(b, c + (d - c) / 2.0)), [vec![c, d]]);
        assert!(middle.unproven_rows(Range::new(b.next_down(), c.next_up())).is_empty());
        let further = bounds(&middle, 3e-7, 4);
        let wider = middle.with_proof(Range::new(c, d), further);
        let proven = wider.proven.expect("two proofs");
        assert_eq!(proven.rows, Range::new(b, d));
        assert_eq!(proven.motion, first.combined(further));
        assert_eq!(wider.unproven_rows(whole), [vec![a, b]]);
    }

    #[test]
    fn a_row_that_closes_the_strip_owes_no_proof_and_stays_an_end_of_the_data() {
        let strip = around_a_room();
        let rows = knots(&strip);
        let (lo, hi) = strip.net.u_knots().range();
        for end in [0, 1] {
            let touch = touch_beyond(&strip, end, 0.25);
            let closed = strip.closed_at(end, &touch).expect("a regular row");
            let whole = Range::new(lo, hi).union(Range::point(touch.u));
            assert_eq!(closed.unproven_rows(whole), std::slice::from_ref(&rows), "end {end}");
            let row = closed.closing_row(end).expect("a closed end");
            assert!(closed.unproven_rows(row).is_empty(), "end {end}");
            let motion = bounds(&closed, 1e-7, 1);
            let proven = closed.with_proof(strip.prescribed(), motion);
            assert!(proven.unproven_rows(whole).is_empty(), "end {end}");
            let confined = proven.confined_to(whole);
            assert!(confined.closes(end) && !confined.closes(1 - end));
            assert_eq!(confined.closing_row(end), Some(row));
        }
    }

    #[test]
    #[should_panic(expected = "lie apart from")]
    fn rows_proven_apart_from_the_others_are_no_stretch_with_them() {
        let strip = around_a_room();
        let [a, b, c, d] = knots(&strip)[..] else {
            panic!("three rows")
        };
        let motion = bounds(&strip, 1e-7, 1);
        let _ = strip
            .with_proof(Range::new(a, b), motion)
            .with_proof(Range::new(c, d), motion);
    }

    #[test]
    fn a_strip_confined_to_its_proven_rows_ends_with_them_and_keeps_its_polynomials() {
        use crate::{DomainLimit, SurfaceSide};
        let strip = around_a_room();
        let [a, _, c, d] = knots(&strip)[..] else {
            panic!("three rows")
        };
        let rows = Range::new(a, c);
        let narrow = CurvatureBounds {
            reach: [LowerBound::ZERO; 2],
            ..bounds(&strip, 1e-7, 2)
        };
        let confined = strip.clone().with_proof(rows, narrow).confined_to(rows);
        let domain = confined.net.domain(Box2::unbounded());
        assert_eq!(domain.range, Box2::new(Vec2::new(a, -1.0), Vec2::new(c, 1.0)));
        for side in [
            SurfaceSide::UMin,
            SurfaceSide::UMax,
            SurfaceSide::VMin,
            SurfaceSide::VMax,
        ] {
            assert_eq!(domain.limit(side), Some(DomainLimit::EndOfData), "{side:?}");
        }
        assert_eq!(confined.net.points(), strip.net.points());
        assert_eq!(confined.net.u_knots().range(), (a, d));
        assert_eq!(confined.centres, strip.centres);
        assert_eq!(confined.springs, strip.springs);
    }

    #[test]
    fn a_closing_way_repeats_a_place_that_falls_linearly_or_with_the_square_of_the_way() {
        // Over the way d left to the end: along the end's rate, a width d or d², and a height with the square of it.
        let raised = |d: f64, n: i32| (0..n).map(|_| d).product::<f64>();
        for power in [1, 2] {
            let place = |d: f64| {
                let width = raised(d, power);
                Vec3::new(-3.0 * d, width, width * width)
            };
            for length in [0.5, -0.5] {
                // As a function of u the way left is (length − u) against the direction of the row.
                let toward = f64::signum(length);
                let d = length.abs();
                let n = f64::from(power);
                let jet = [
                    place(d),
                    Vec3::new(3.0, -n * raised(d, power - 1), -2.0 * n * raised(d, 2 * power - 1)) * toward,
                    Vec3::new(0.0, n * (n - 1.0), 2.0 * n * (2.0 * n - 1.0) * raised(d, 2 * power - 2)),
                ];
                let end = Vec3::new(3.0, if power == 1 { -1.0 } else { 0.0 }, 0.0) * toward;
                let to = [Vec3::ZERO, end];
                let points = closing_points(length, &closing_way(length, jet, to), to);
                let (breaks, ends) = if length > 0.0 {
                    (vec![0.0, length], [points[0], points[5]])
                } else {
                    (vec![length, 0.0], [points[5], points[0]])
                };
                assert!(ends[0].dist(jet[0]) < 1e-15 && ends[1] == Vec3::ZERO, "{ends:?}");
                let row = Pieces::from_bezier(breaks, &[points]);
                for k in 0..=8 {
                    let u = length * f64::from(k) / 8.0;
                    let gap = row.eval(u).dist(place((length - u).abs()));
                    assert!(gap < 1e-14, "power {power}, length {length}, at {u}: {gap}");
                }
            }
        }
    }

    /// [`around_a_room`] as it is, and with its controls weighted across v alone, as those of a conic are.
    fn plain_and_weighted() -> [CurvatureStrip; 2] {
        let plain = around_a_room();
        let across = plain.net.v_knots().clone();
        let weights: Vec<f64> = (0..across.count())
            .map(|j| 1.0 - 0.5 * f64::from(u8::from(j > 0 && j + 1 < across.count())))
            .collect();
        let net = NurbsSurface::new(
            plain.net.u_knots().clone(),
            across,
            plain.net.points().to_vec(),
            weights.repeat(plain.net.u_knots().count()),
        );
        let net = net.expect("a regular net");
        let data = net.knot_range();
        let weighted = CurvatureStrip {
            net: Arc::new(net.limited_to_data(data)),
            order: SpringOrder::Normal,
            ..plain.clone()
        };
        [plain, weighted]
    }

    /// The point in which [`around_a_room`] is closed at the end `end`: `ahead` beyond it on the way of the middle
    /// between both contacts, each contact with the rate that leads there straight.
    fn touch_beyond(strip: &CurvatureStrip, end: usize, ahead: f64) -> CurvatureTouch {
        let toward = [-1.0, 1.0][end];
        let u = [0.0, ROLLED][end];
        let along = radial(u + std::f64::consts::FRAC_PI_2) * toward;
        let contacts = [-1.0, 1.0].map(|v| strip.net.eval(u, v));
        let point = (contacts[0] + contacts[1]) * 0.5 + along * (3.5 * ahead);
        CurvatureTouch {
            u: u + toward * ahead,
            point,
            normal: along.cross(contacts[1] - contacts[0]).normalized().expect("a plane"),
            rates: contacts.map(|c| (point - c) * (toward / ahead)),
            centre: [point, along * (3.5 * toward)],
            images: [[Vec2::ZERO, Vec2::X]; 2],
        }
    }

    #[test]
    fn a_strip_closed_in_a_point_has_one_more_row_that_joins_it_with_two_derivatives() {
        for (strip, end) in plain_and_weighted().into_iter().flat_map(|s| [(s.clone(), 0), (s, 1)]) {
            let (lo, hi) = strip.net.u_knots().range();
            assert_eq!(strip.prescribed(), Range::new(lo, hi));
            assert!(!strip.closes(end));
            assert_eq!(strip.closing_row(end), None);
            let touch = touch_beyond(&strip, end, 0.25);
            let closed = strip.closed_at(end, &touch).expect("a regular row");
            assert!(closed.closes(end) && !closed.closes(1 - end));
            assert_eq!(closed.prescribed(), strip.prescribed());
            let row = Range::spanning(touch.u, [lo, hi][end]);
            assert_eq!(closed.closing_row(end), Some(row));
            assert_eq!(closed.closing_row(1 - end), None);
            assert_eq!(knots(&closed).len(), knots(&strip).len() + 1);
            let last = [lo, hi][end];
            for v in [-1.0, -0.25, 0.5, 1.0] {
                assert!(closed.net.eval(touch.u, v).dist(touch.point) < 1e-14, "at {v}");
                let [before, after] = [&strip, &closed].map(|s| s.net.derivatives(last, v, 2));
                for k in 0..=2 {
                    let gap = (before.at(k, 0) - after.at(k, 0)).length();
                    assert!(
                        gap < 1e-9 * (1.0 + before.at(k, 0).length()),
                        "derivative {k} at {v}: {gap}"
                    );
                }
            }
            let normal = closed.net.normal(touch.u, 0.5);
            assert!(normal.cross(touch.normal).length() < 1e-9, "{normal:?}");
        }
    }

    #[test]
    fn contacts_that_arrive_with_one_rate_end_in_the_tangent_plane_of_the_touch() {
        // Without the term of the fifth degree the columns of a wide section end with second derivatives of many
        // heights over this plane.
        for strip in plain_and_weighted() {
            let mut touch = touch_beyond(&strip, 1, 0.25);
            touch.rates = [(touch.rates[0] + touch.rates[1]) * 0.5; 2];
            let closed = strip.closed_at(1, &touch).expect("a regular row");
            for v in [-1.0, -0.25, 0.5, 1.0] {
                let normal = closed.net.normal(touch.u, v);
                assert!(normal.cross(touch.normal).length() < 1e-9, "at {v}: {normal:?}");
            }
        }
    }

    #[test]
    #[should_panic(expected = "a strip closes once at an end")]
    fn a_closed_end_is_not_closed_again() {
        let strip = around_a_room();
        let touch = touch_beyond(&strip, 1, 0.25);
        let closed = strip.closed_at(1, &touch).expect("a regular row");
        let _ = closed.closed_at(1, &touch);
    }

    #[test]
    #[should_panic(expected = "the supports touch beyond the end of the strip")]
    fn a_point_beside_the_strip_closes_no_end() {
        let strip = around_a_room();
        let touch = touch_beyond(&strip, 1, 0.25);
        let _ = strip.closed_at(0, &touch);
    }

    #[test]
    fn a_refined_row_changes_by_rounding_and_a_moved_control_by_no_more_than_its_move() {
        let net = bump();
        let rounding = 1e-12;
        // The special case, the net itself, against the general one, a refinement in v: both leave the row as it is,
        // to rounding.
        let refined = net
            .refined(net.u_knots().clone(), basis(-1.0, 1.0, &[-0.25, 0.5]))
            .unwrap();
        for joined in [&net, &refined] {
            let [gap, change] = refinement_change(&net, joined, 0.5).unwrap();
            assert!(
                gap.value() < rounding && change.value() < rounding,
                "{gap:?} {change:?}"
            );
        }
        // A control of the refinement moved by `step`: the row changes, by no more than the move.
        let step = 1.0 / 64.0;
        let mut points = refined.points().to_vec();
        points[2 * refined.v_knots().count() + 3] = points[2 * refined.v_knots().count() + 3] + Vec3::Z * step;
        let moved =
            NurbsSurface::new(refined.u_knots().clone(), refined.v_knots().clone(), points, Vec::new()).unwrap();
        let [gap, change] = refinement_change(&net, &moved, 0.5).unwrap();
        assert!(gap.value() > rounding && gap.value() <= step + rounding, "{gap:?}");
        assert!(change.value() > rounding, "{change:?}");
        // A net cut in u has rows of another u interval: no transfer.
        let cut = net.refined(basis(0.0, 1.0, &[0.25]), net.v_knots().clone()).unwrap();
        assert!(refinement_change(&net, &cut, 0.5).is_none());
    }
}
