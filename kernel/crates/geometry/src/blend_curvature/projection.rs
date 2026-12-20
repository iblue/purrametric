//! Transverse projection of curvature-continuous sections and their longitudinal rates.
//! A single basis spans the common continuation. Its two outer polynomial pieces are
//! held exactly by their blossoms. The free controls share one factorization per grid.

use std::cmp::Ordering;
use std::hash::Hasher;
use std::sync::Arc;

use pm_cache::Memo;
use pm_numerics::{
    Comparison, LowerBound, Range, SolveError, StableHasher, UpperBound, Vec3, classify, compare_exact, dot_of_ranges,
    is_sliver, part_bound, total_order_key,
};

use super::{CurvatureStation, G2_JET};
use crate::{
    ControlLaying, FIT_MAX_SPANS, FIT_SAMPLES_PER_SPAN, KnotVector, NurbsSurface, ParameterAxis, Place, Progress,
    Segment, SplineProjection,
};

/// Two end jets determine a polynomial of degree 2k − 1. The inner knots retain k − 1 derivatives.
const DEGREE: usize = 2 * G2_JET - 1;

/// One interval of position and velocity at fixed normalized place, both in the same basis.
type Piece = [Segment<Vec3>; 2];

/// Control polygons of the position and longitudinal rate in the same basis.
type Controls = [Vec<Vec3>; 2];

/// A dyadic partition of [−1, 1]. The fit begins with a held transition
/// at either end. Every refinement preserves both outer polynomials.
struct Grid {
    breaks: Vec<f64>,
    domain: Range,
}

impl Grid {
    /// Start with a held and a free span on each side. Halve the end spans until
    /// each fits inside the corresponding transition at every station.
    fn new(references: &[Vec<Piece>], domain: Range) -> Result<Self, SolveError> {
        let mut width = 1.0 / 2.0;
        for pieces in references {
            let left = pieces[0][0].range().1;
            let right = pieces.last().expect("a section has both transitions")[0].range().0;
            while compare_exact(-1.0 + width, left, "both ends in the same normalized partition") == Ordering::Greater
                || compare_exact(1.0 - width, right, "both ends in the same normalized partition") == Ordering::Less
            {
                width /= 2.0;
                if is_sliver(1.0 - width, 1.0) {
                    return Err(SolveError::NotConverged);
                }
            }
        }
        let breaks = vec![-1.0, -1.0 + width, 0.0, 1.0 - width, 1.0];
        Ok(Self { breaks, domain })
    }

    /// Intersect the two continuations and preserve the knots of both fits.
    fn include(&mut self, knots: &KnotVector) {
        let (lo, hi) = knots.range();
        self.domain = self
            .domain
            .meet_exact(Range::new(lo, hi))
            .expect("each basis includes both springs");
        self.breaks.extend(knots.intervals().skip(1).map(|(_, v, _)| v));
    }

    fn knots(&self) -> Result<KnotVector, SolveError> {
        // The outer polynomial includes the continuation in the very same span. Its six active
        // controls are held, so the sampling equations for the free controls are unchanged.
        let mut breaks = self.breaks.clone();
        let last = breaks.len() - 1;
        breaks[0] = self.domain.lo();
        breaks[last] = self.domain.hi();
        KnotVector::c2_quintics(&breaks, false).map_err(crate::fit::refinement_failed)
    }

    /// One factorization per refinement. The samples and free indices stay
    /// fixed in v as the original joints move, so the same projection applies
    /// to the positions and their derivatives at every station. The projection of a station changes nothing that
    /// another one reads, so stations may be projected side by side.
    fn projector<'a>(
        &self,
        basis: &'a KnotVector,
    ) -> Result<impl Fn(&[Piece]) -> Controls + Sync + use<'a>, SolveError> {
        let knots = basis.knots();
        let count = basis.count();
        let samples = FIT_SAMPLES_PER_SPAN * (self.breaks.len() - 1);
        let mut ts = Vec::with_capacity(samples);
        for span in self.breaks.windows(2) {
            for j in 0..FIT_SAMPLES_PER_SPAN {
                ts.push(part_bound(span[0], span[1], 2 * FIT_SAMPLES_PER_SPAN, 2 * j + 1));
            }
        }
        let mut layings = vec![ControlLaying::Free; count];
        layings[..=DEGREE].fill(ControlLaying::Held(Vec3::ZERO));
        layings[count - DEGREE - 1..].fill(ControlLaying::Held(Vec3::ZERO));
        let projection = SplineProjection::new(DEGREE, knots.to_vec(), false, &layings, &ts)?;
        Ok(move |reference: &[Piece]| {
            let mut values = [0, 1].map(|_| Vec::with_capacity(samples));
            for &t in &ts {
                let r = reference
                    .iter()
                    .find(|r| {
                        compare_exact(r[0].range().1, t, "a sample in the normalized partition") != Ordering::Less
                    })
                    .expect("reference pieces cover the band");
                for k in 0..2 {
                    values[k].push(r[k].value(t));
                }
            }
            // The held blossom fixes both end polynomials over their continuations.
            [0, 1].map(|k| {
                let held = |j| {
                    let end = if j <= DEGREE {
                        reference.first()
                    } else {
                        reference.last()
                    }
                    .expect("each reference includes both transitions");
                    end[k].blossom(&knots[j + 1..=j + DEGREE])
                };
                projection.solve_points_held(held, &values[k]).0
            })
        })
    }
}

/// Bounds at fixed normalized transverse parameter. The default encloses the
/// empty set. Each call of [`Self::include`] extends all five bounds together.
#[derive(Debug, Default, Clone, Copy)]
pub struct SectionResidual {
    /// Position separation in model units.
    pub position: f64,
    /// Difference of first transverse derivatives.
    pub tangent: f64,
    /// Difference of second transverse derivatives.
    pub second: f64,
    /// Difference of longitudinal velocities at a fixed transverse place.
    pub velocity: f64,
    /// At least one overlap lacks a positive dot product certificate.
    pub unresolved_orientation: bool,
}

impl SectionResidual {
    /// Accumulate an overlap, including continuations. A positive dot product
    /// between every pair of tangent controls certifies forward motion on it.
    ///
    /// # Parameters
    /// - `p` and `q` each supply a position and a longitudinal rate.
    /// - `part` is the closed interval for the comparison.
    ///
    /// # Returns
    /// True if this overlap alone preserves forward motion and meets
    /// [`pm_numerics::TRANSVERSE_FIT_ACCURACY`]. The other bounds are measurements.
    ///
    /// # Preconditions
    /// Both pairs are polynomial quintics as in [`CurvatureStation::normalized_pieces`].
    /// The ends of `part` are ordered and finite.
    ///
    /// # Cost
    /// Two polynomial comparisons and a fixed number of interval operations, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{SectionResidual, Segment};
    /// use pm_numerics::Vec3;
    ///
    /// let points: [_; 6] = std::array::from_fn(|i| Vec3::X * i as f64);
    /// let pair = [Segment::polynomial(0.0, 1.0, &points), Segment::polynomial(0.0, 1.0, &[Vec3::Z; 6])];
    /// let mut bound = SectionResidual::default();
    /// assert!(bound.include(&pair, &pair, (0.25, 0.75)));
    /// ```
    pub fn include(&mut self, p: &[Segment<Vec3>; 2], q: &[Segment<Vec3>; 2], part: (f64, f64)) -> bool {
        assert!(
            p.iter().chain(q).all(|s| s.degree() == DEGREE),
            "section comparisons use quintic pieces"
        );
        let mut forward = true;
        let errors = p[0].compare_polynomial_controls_over::<G2_JET>(&q[0], part, |k, x, y| {
            if k == 1 {
                forward = x.iter().all(|&s| {
                    y.iter()
                        .all(|&t| LowerBound::new(dot_of_ranges(s, t).lo()).exceeds(UpperBound::ZERO))
                });
            }
        });
        let [velocity] = p[1].compare_polynomial_controls_over::<1>(&q[1], part, |_, _, _| {});
        let [position, tangent, second] = errors.map(UpperBound::value);
        self.combine(&Self {
            position,
            tangent,
            second,
            velocity: velocity.value(),
            unresolved_orientation: !forward,
        });
        match classify(position, pm_numerics::TRANSVERSE_FIT_ACCURACY) {
            Comparison::Within => forward,
            Comparison::Greater => false,
            Comparison::Less => unreachable!("a norm bound is nonnegative"),
        }
    }

    /// Compare one stored polynomial with every prescribed piece over their
    /// exact common part. Only the two transitions extend past the springs.
    fn across(&mut self, p: &Piece, reference: &[Piece], domain: Range) -> bool {
        let mut accepted = true;
        let (lo, hi) = p[0].range();
        for (i, q) in reference.iter().enumerate() {
            let (l, h) = q[0].range();
            let start = if i == 0 { domain.lo() } else { l };
            let end = if i + 1 == reference.len() { domain.hi() } else { h };
            if let Some(part) = Range::new(lo, hi).meet_exact(Range::new(start, end)) {
                accepted &= self.include(p, q, part.ends());
            }
        }
        accepted
    }

    fn combine(&mut self, other: &Self) {
        let larger = |x, y| UpperBound::new(x).larger(UpperBound::new(y)).value();
        self.position = larger(self.position, other.position);
        self.tangent = larger(self.tangent, other.tangent);
        self.second = larger(self.second, other.second);
        self.velocity = larger(self.velocity, other.velocity);
        self.unresolved_orientation |= other.unresolved_orientation;
    }
}

impl CurvatureStation {
    /// Compare the actual transverse section and its rate at `u` against this
    /// prescription over every polynomial overlap of the fitted Surface.
    /// The two outer polynomials are evaluated to the ends of the fitted
    /// domain. The comparison alone does not establish usable continuation.
    ///
    /// # Parameters
    /// - `net` is a strip built by [`CurvatureFit::surface`].
    /// - `u` is the longitudinal parameter of the reference station.
    ///
    /// # Returns
    /// Bounds on the four discrepancies and whether a forward tangent
    /// could not be established on some overlap, including either extension.
    ///
    /// # Preconditions
    /// `net` uses the same normalized place and longitudinal parameter.
    /// The station lies in the knot domain or on a periodic longitudinal axis.
    ///
    /// # Cost
    /// One longitudinal basis evaluation and O(m) quintic extractions and
    /// comparisons for m transverse spans. No allocation.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{CurvatureArc, CurvatureFit, CurvatureStation, LayoutMotion, SpringJet};
    /// # use pm_numerics::Vec3;
    /// # let plane = SpringJet { curvature: 0.0, rate: 0.0 };
    /// # let motion = LayoutMotion { centre: Vec3::Z, springs: [Vec3::Z; 2], curvatures: [0.0; 2] };
    /// # let section = |u: f64, shape| {
    /// #     let c = Vec3::Z * u;
    /// #     let arc = CurvatureArc::layout(c, [c + Vec3::X, c + Vec3::Y], [plane; 2], shape, false).unwrap();
    /// #     CurvatureStation { arc, rate: arc.rate(&motion).unwrap() }
    /// # };
    /// let ts = [0.0, 0.5, 1.0];
    /// let fit = CurvatureFit::project(&ts.map(|u| section(u, 0.5))).expect("a translating profile");
    /// let net = CurvatureFit::surface(&ts, fit.basis.into(), &fit.rows, false, [None; 2]).unwrap();
    /// let error = section(0.25, 0.5).residual(&net, 0.25);
    /// assert!(error.position <= pm_numerics::FIT_ACCURACY);
    /// assert!(!error.unresolved_orientation);
    /// ```
    pub fn residual(&self, net: &NurbsSurface, u: f64) -> SectionResidual {
        let across = net.v_knots();
        assert!(
            !net.is_rational() && across.degree() == DEGREE && !across.is_periodic(),
            "a strip uses polynomial quintics across the band"
        );
        let controls = net.line_controls(ParameterAxis::V, u, 1);
        let (lo, hi) = across.range();
        let domain = Range::new(lo, hi);
        // The layout consists of two transitions and at most one middle arc.
        const MAX_PIECES: usize = 3;
        let mut pieces = self.normalized_pieces();
        let mut reference = [pieces.next().expect("a layout starts with a transition"); MAX_PIECES];
        let mut count = 1;
        for q in pieces {
            reference[count] = q;
            count += 1;
        }
        let mut result = SectionResidual::default();
        for (i, _, _) in across.intervals() {
            let piece = [0, 1].map(|k| Segment::extracted(across, i, |j| controls(j, k).0, |_| 1.0, false));
            result.across(&piece, &reference[..count], domain);
        }
        result
    }
}

/// Positions and rates projected onto one common quintic basis.
/// [`Self::project`] establishes C2 continuity in the transverse coordinate,
/// the positional allowance and forward motion at every supplied station.
/// The error between stations requires a separate longitudinal check.
pub struct CurvatureFit {
    /// Clamped transverse basis with both continuations in its outer spans.
    pub basis: KnotVector,
    /// One pair of control rows per station, position followed by rate.
    pub rows: Vec<[Vec<Vec3>; 2]>,
    /// Bounds on the complete common domain, including the continuations.
    pub error: SectionResidual,
}

/// The projections of stations onto transverse bases kept across the fits of one strip ([`CurvatureFit::project_kept`]),
/// by station and basis. Every answer it computed is kept: the fits of a strip ask each station on the few bases of
/// their common refinement, so its memory follows the projections done.
///
/// Invariant: a kept answer is the projection of its station onto its basis. Established by
/// [`CurvatureFit::project_kept`].
///
/// # Cost
/// Per kept projection the station (536 bytes), the knots, the two control rows and a residual per span: a few
/// kilobytes.
pub struct KeptProjections(Memo<Question, Arc<Projected>>);

impl Default for KeptProjections {
    fn default() -> Self {
        Self(Memo::with_capacity(usize::MAX))
    }
}

/// The question of one projection: a station and the knots of the basis it is projected onto.
///
/// Invariant: none beyond its parts; two questions are equal if their stations are and their knots are, exactly.
struct Question {
    station: CurvatureStation,
    knots: Vec<f64>,
}

impl Question {
    /// True if this is the question of `station` on the basis with `knots`.
    fn is(&self, station: &CurvatureStation, knots: &[f64]) -> bool {
        self.station == *station
            && self.knots.len() == knots.len()
            && self.knots.iter().zip(knots).all(|(&a, &b)| {
                compare_exact(a, b, "the knots of two questions: equal questions only") == Ordering::Equal
            })
    }
}

/// The hash that sorts the projections into buckets: of the centre of the ball of the station and of the knots.
/// Equal questions have equal hashes; others share one only by chance, which costs a comparison.
fn kept_hash(station: &CurvatureStation, knots: &[f64]) -> u64 {
    let mut hasher = StableHasher::new();
    let centre = station.arc.centre;
    for x in [centre.x, centre.y, centre.z].iter().chain(knots) {
        hasher.write_i64(total_order_key(*x));
    }
    hasher.finish()
}

/// What projecting one station onto one basis gives.
///
/// Invariant: `spans` has one entry per span of the basis. Established by [`Projected::all`].
struct Projected {
    /// The control rows of the position and of the rate.
    row: Controls,
    /// Per span the residual of the station and whether it meets the accuracy with a forward rate there.
    spans: Vec<(SectionResidual, bool)>,
    /// Whether both held continuations meet the accuracy beyond the springs.
    held: bool,
}

impl Projected {
    /// The projections of the stations `stations` with the pieces `references` onto `basis` of `grid`, in their order:
    /// those kept in `kept` from there; the others projected by one factorization and compared with their references
    /// ([`Projected::compared`]), side by side on the threads of the pool ([`pm_trace::map_slots`]), and kept.
    ///
    /// # Preconditions
    /// As for [`CurvatureFit::project`]; `references` holds the pieces of each station, `basis` is the basis of `grid`.
    ///
    /// # Errors
    /// A failed factorization ([`Grid::projector`]), where a station is not kept.
    ///
    /// # Cost
    /// Per station a lookup; per station not kept two banded solves and its comparisons, and one factorization for
    /// all of them.
    fn all(
        stations: &[CurvatureStation],
        references: &[Vec<Piece>],
        (grid, basis): (&Grid, &KnotVector),
        domain: Range,
        kept: &KeptProjections,
    ) -> Result<Vec<Arc<Self>>, SolveError> {
        let knots = basis.knots();
        let mut found: Vec<Option<Arc<Self>>> = stations
            .iter()
            .map(|station| kept.0.get(kept_hash(station, knots), |q| q.is(station, knots)))
            .collect();
        let missing: Vec<usize> = (0..stations.len()).filter(|&i| found[i].is_none()).collect();
        if !missing.is_empty() {
            let project = grid.projector(basis)?;
            let projected = pm_trace::map_slots(pm_trace::Module::Geometry, &missing, |&i| {
                let row = project(&references[i]);
                let (spans, held) = Self::compared(&row, basis, &references[i], domain);
                (row, spans, held)
            });
            for (&i, (row, spans, held)) in missing.iter().zip(projected) {
                let station = &stations[i];
                let projected = Arc::new(Self { row, spans, held });
                found[i] = Some(kept.0.get_or_build(
                    kept_hash(station, knots),
                    |q| q.is(station, knots),
                    || Question {
                        station: *station,
                        knots: knots.to_vec(),
                    },
                    || projected,
                ));
            }
        }
        Ok(found
            .into_iter()
            .map(|projected| projected.expect("every station is kept or projected"))
            .collect())
    }

    /// The control rows `row` of a station on `basis` compared with its pieces `reference` over each span and, in the
    /// two outer spans, over the continuations within `domain`: per span the residual and whether it meets the accuracy
    /// with a forward rate there, and whether both held continuations meet it.
    ///
    /// # Cost
    /// The polynomial comparisons of the spans with the pieces they overlap ([`SectionResidual::include`]).
    fn compared(
        row: &Controls,
        basis: &KnotVector,
        reference: &[Piece],
        domain: Range,
    ) -> (Vec<(SectionResidual, bool)>, bool) {
        let last = basis.intervals().count() - 1;
        let mut held = true;
        let spans = extracted(basis, row)
            .enumerate()
            .map(|(i, p)| {
                let mut bound = SectionResidual::default();
                let accepted = bound.across(&p, reference, Range::new(-1.0, 1.0));
                if i == 0 {
                    held &= bound.include(&p, &reference[0], (domain.lo(), -1.0));
                }
                if i == last {
                    held &= bound.include(&p, &reference[reference.len() - 1], (1.0, domain.hi()));
                }
                (bound, accepted)
            })
            .collect();
        (spans, held)
    }
}

fn extracted<'a>(basis: &'a KnotVector, row: &'a Controls) -> impl Iterator<Item = Piece> + 'a {
    basis
        .intervals()
        .map(|(i, _, _)| [0, 1].map(|k| Segment::extracted(basis, i, |j| row[k][j as usize], |_| 1.0, false)))
}

impl CurvatureFit {
    /// Project the sections and their velocities onto the same transverse basis.
    /// The held transition at each spring continues over the common reach on that side.
    ///
    /// # Parameters
    /// `stations` contains the reference sections with their longitudinal rates.
    ///
    /// # Returns
    /// A C2 spline row pair per station, in input order. The position and direction
    /// checks cover each entire piece at that station. The velocity error is reported
    /// separately and has no independent acceptance threshold.
    ///
    /// # Preconditions
    /// At least one station. Each station satisfies [`CurvatureStation::normalized_pieces`].
    ///
    /// # Errors
    /// A failed projection propagates its [`SolveError`]. Unresolved knots, an excessive
    /// error on a held span or exhausted refinement give [`SolveError::NotConverged`].
    ///
    /// # Cost
    /// Per grid, one [`SplineProjection`] factorization. For each of n stations and m
    /// spans, two banded solves per station and O(nm) polynomial comparisons overall, those of the stations side by
    /// side on the threads of the pool. Storage for O(nm) output controls plus the factorization and O(n + m) scratch.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurvatureFit, CurvatureStation, Frame, Plane, SectionSolution, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // A unit ball moves along z between the planes x = 1 and y = 1.
    /// # let wall = |n| Plane::new(Frame::new(n, n, Vec3::Z).expect("orthogonal axes"));
    /// let jets = [Vec3::X, Vec3::Y].map(|n| wall(n).derivatives(0.0, 0.0, 3));
    /// let s = SectionSolution {
    ///     u: 0.0, x: [0.0; 4], rate: [1.0, 0.0, 1.0, 0.0],
    ///     ball: Vec3::ZERO, ball_rate: Vec3::Z,
    ///     radius: 1.0, radius_rate: 0.0, radius_accel: 0.0,
    ///     contacts: [Vec3::X, Vec3::Y], contact_rates: [Vec3::Z; 2],
    /// };
    /// let station = |shape| CurvatureStation::from_derivatives(jets.each_ref(), &s, shape).unwrap();
    /// let a = CurvatureFit::project(&[station(0.5), station(1.0)]).expect("two regular sections");
    /// assert_eq!(a.rows[1][0].len(), a.basis.count());
    /// assert!(!a.error.unresolved_orientation);
    /// ```
    pub fn project(stations: &[CurvatureStation]) -> Result<Self, SolveError> {
        Self::project_kept(stations, &KeptProjections::default())
    }

    /// [`Self::project`], with the projections of the stations onto each basis kept in `kept`: a station projected
    /// onto a basis it was projected onto before takes its rows and residuals from there. The fits of one strip
    /// refine the same grid through the same bases for the stations they share, so only their new stations are
    /// projected again. The result is that of [`Self::project`].
    ///
    /// # Preconditions
    /// As for [`Self::project`].
    ///
    /// # Errors
    /// As for [`Self::project`].
    ///
    /// # Cost
    /// That of [`Self::project`] for the stations not kept on a basis ([`Projected::all`]); for a kept one a comparison
    /// of the station and of the knots, and a copy of its rows. A factorization only on a basis with a station not kept.
    pub fn project_kept(stations: &[CurvatureStation], kept: &KeptProjections) -> Result<Self, SolveError> {
        assert!(!stations.is_empty(), "a transverse fit needs at least one station");
        let references: Vec<Vec<_>> = stations.iter().map(|s| s.normalized_pieces().collect()).collect();
        let domain = stations
            .iter()
            .map(|s| {
                let half = s.arc.contact_places().1;
                let (a, b) = s.arc.place_range();
                Range::new(a / half, b / half)
            })
            .reduce(|a, b| a.meet_exact(b).expect("every station includes both springs"))
            .expect("at least one station");
        let mut grid = Grid::new(&references, domain)?;
        let initial = grid.breaks.clone();
        let mut places: Vec<_> = (0..initial.len()).map(Place::start).collect();
        let mut progress = Progress::new(places.len() - 1);
        loop {
            if places.len() > FIT_MAX_SPANS + 1 {
                return Err(SolveError::NotConverged);
            }
            let basis = grid.knots()?;
            let spans = grid.breaks.len() - 1;
            let mut split = vec![false; spans];
            let mut bounds = vec![SectionResidual::default(); spans];
            let mut rows = Vec::with_capacity(references.len());
            for projected in Projected::all(stations, &references, (&grid, &basis), domain, kept)? {
                // Refinement inside the band cannot change a held continuation.
                if !projected.held {
                    return Err(SolveError::NotConverged);
                }
                for (i, (bound, accepted)) in projected.spans.iter().enumerate() {
                    bounds[i].combine(bound);
                    split[i] |= !accepted;
                }
                rows.push(projected.row.clone());
            }
            if !split.contains(&true) {
                let mut error = SectionResidual::default();
                for bound in &bounds {
                    error.combine(bound);
                }
                return Ok(Self { basis, rows, error });
            }
            for (i, bound) in bounds.iter().enumerate() {
                if split[i] && progress.stalled(i, bound.position) {
                    return Err(SolveError::NotConverged);
                }
            }
            progress.halved(&split);
            places = Place::halved(&places, |i| split[i]);
            grid.breaks = places.iter().map(|p| p.t(&initial)).collect();
        }
    }

    /// The polynomial pieces of one fitted station in increasing transverse order.
    /// Each pair contains the position and the longitudinal rate.
    ///
    /// # Parameters
    /// `index` selects the station.
    ///
    /// # Returns
    /// One pair per span of the basis, including the continuations.
    ///
    /// # Preconditions
    /// `index` is a station index in the original sequence.
    ///
    /// # Cost
    /// Two extractions of degree five per span, no allocation.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{CurvatureArc, CurvatureFit, CurvatureStation, LayoutMotion, SpringJet};
    /// # use pm_numerics::Vec3;
    /// # let plane = SpringJet { curvature: 0.0, rate: 0.0 };
    /// # let motion = LayoutMotion { centre: Vec3::Z, springs: [Vec3::Z; 2], curvatures: [0.0; 2] };
    /// # let section = |u: f64, shape| {
    /// #     let c = Vec3::Z * u;
    /// #     let arc = CurvatureArc::layout(c, [c + Vec3::X, c + Vec3::Y], [plane; 2], shape, false).unwrap();
    /// #     CurvatureStation { arc, rate: arc.rate(&motion).unwrap() }
    /// # };
    /// let fit = CurvatureFit::project(&[section(0.0, 0.5)]).unwrap();
    /// let [position, rate] = fit.pieces(0).next().expect("first transition");
    /// assert!(position.value(-1.0).dist(Vec3::X) < pm_numerics::FIT_ACCURACY);
    /// assert!(rate.value(-1.0).dist(Vec3::Z) < pm_numerics::FIT_ACCURACY);
    /// ```
    pub fn pieces(&self, index: usize) -> impl Iterator<Item = [Segment<Vec3>; 2]> + '_ {
        extracted(&self.basis, &self.rows[index])
    }

    /// The common basis for adjoining fits over their shared continuation. Every
    /// interior knot survives. Transfer the controls by restricting the end spans
    /// and then applying [`crate::refined_points`].
    ///
    /// # Parameters
    /// `adjacent` supplies the transverse bases of the neighbouring sections.
    ///
    /// # Returns
    /// The clamped quintic basis on the intersection of the domains.
    ///
    /// # Preconditions
    /// Each adjacent basis is from a [`CurvatureFit`] or a previous common refinement.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the combined knots are too close.
    ///
    /// # Cost
    /// For m knots in all, O(m log m) work and O(m) temporary storage.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{CurvatureArc, CurvatureFit, CurvatureStation, LayoutMotion, SpringJet};
    /// # use pm_numerics::Vec3;
    /// # let plane = SpringJet { curvature: 0.0, rate: 0.0 };
    /// # let motion = LayoutMotion { centre: Vec3::Z, springs: [Vec3::Z; 2], curvatures: [0.0; 2] };
    /// # let section = |u: f64, shape| {
    /// #     let c = Vec3::Z * u;
    /// #     let arc = CurvatureArc::layout(c, [c + Vec3::X, c + Vec3::Y], [plane; 2], shape, false).unwrap();
    /// #     CurvatureStation { arc, rate: arc.rate(&motion).unwrap() }
    /// # };
    /// let a = CurvatureFit::project(&[section(0.0, 0.5)]).unwrap();
    /// let b = CurvatureFit::project(&[section(1.0, 1.0)]).unwrap();
    /// let common = a.common_basis([&b.basis]).expect("resolved knots");
    /// assert_eq!(common, b.common_basis([&a.basis]).unwrap());
    /// ```
    pub fn common_basis<'a>(
        &self,
        adjacent: impl IntoIterator<Item = &'a KnotVector>,
    ) -> Result<KnotVector, SolveError> {
        let (lo, hi) = self.basis.range();
        let mut grid = Grid {
            breaks: vec![-1.0, 1.0],
            domain: Range::new(lo, hi),
        };
        grid.include(&self.basis);
        for knots in adjacent {
            grid.include(knots);
        }
        grid.breaks.sort_unstable_by_key(|&v| total_order_key(v));
        grid.breaks.dedup_by_key(|v| total_order_key(*v));
        grid.knots()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{CurvatureArc, LayoutMotion, SpringJet};

    /// The special case against the general one: projections kept across the fits of a strip give the fits that
    /// fresh projections give, and a fit of stations that are all kept projects none again.
    #[test]
    fn kept_projections_give_the_fits_of_fresh_ones_and_project_only_new_stations() {
        let plane = SpringJet {
            curvature: 0.0,
            rate: 0.0,
        };
        let motion = LayoutMotion {
            centre: Vec3::Z,
            springs: [Vec3::Z; 2],
            curvatures: [0.0; 2],
        };
        let station = |u: f64, shape| {
            let c = Vec3::Z * u;
            let arc = CurvatureArc::layout(c, [c + Vec3::X, c + Vec3::Y], [plane; 2], shape, false).unwrap();
            CurvatureStation {
                arc,
                rate: arc.rate(&motion).unwrap(),
            }
        };
        let first = [station(0.0, 0.5), station(1.0, 0.5)];
        let more = [station(0.0, 0.5), station(0.5, 1.0), station(1.0, 0.5)];
        let kept = KeptProjections::default();
        let mut added = Vec::new();
        for stations in [&first[..], &more[..], &first[..], &more[..]] {
            let before = kept.0.len();
            let fit = CurvatureFit::project_kept(stations, &kept).unwrap();
            added.push(kept.0.len() - before);
            let fresh = CurvatureFit::project(stations).unwrap();
            assert_eq!(fit.basis, fresh.basis);
            assert_eq!(fit.rows, fresh.rows);
            let fields = |e: SectionResidual| (e.position, e.tangent, e.second, e.velocity, e.unresolved_orientation);
            assert_eq!(fields(fit.error), fields(fresh.error));
        }
        assert!(added[0] > 0 && added[1] > 0, "{added:?}");
        assert_eq!(added[2..], [0, 0]);
    }
}
