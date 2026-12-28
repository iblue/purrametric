//! Compare a fitted strip on two smooth support charts with its moving
//! prescription, retaining the longitudinal interval of a failed proof.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use super::curvature_fit::{Ends, Spring, StationDemand};
use super::{Build, longitudinal::within};
use pm_geometry::{
    BlendBuild, BlendGuide, BlendSurfaceError, CurvatureStrip, KeptContacts, NurbsSurface, Patch, SectionRejection,
    SectionSolution, SectionStop, SupportSide,
};
use pm_numerics::{PARAMETER_RESOLUTION, Range, SolveError, UpperBound, compare_exact, equal_exact, total_order_key};
use pm_trace::Refined;

pub use pm_geometry::CurvatureBounds;

/// How often the proof of a row halves an interval before the row is turned down: down to a millionth of its length.
/// Where a band runs out in a point, its cross sections shrink with the way to that point, and the intervals on which
/// they can be proven with them. A level more costs a few proofs ([`pm_trace::refine_slots`]), a fit with shorter rows
/// those of all rows.
pub(super) const ROW_PROOF_HALVINGS: usize = 20;

/// A fitted strip and the checks on its accepted polynomial rows.
/// [`GeometricAlgorithmsBlendBuild::fitted_curvature_strips`] obtains
/// both from one trial. Only [`CurvatureBounds::transverse_range`]
/// has verified reach, even where the polynomial net continues farther.
pub struct FittedCurvatureStrip {
    /// Prescribed section at the lower end of [`CurvatureStrip::prescribed`], approached from inside.
    pub reference: pm_geometry::CurvatureArc,
    /// The polynomial Surface and PCurves on the two solver supports.
    pub strip: CurvatureStrip,
    /// Position and reach over all rows with prescribed sections.
    pub bounds: CurvatureBounds,
}

impl FittedCurvatureStrip {
    /// Confine the fitted Surface to its proven common reach after
    /// checking the complete polynomial rows. The PCurves are unchanged.
    ///
    /// # Returns
    /// A strip whose open sides stop searches at the ends of the data.
    /// The polynomial pieces and all parameter values remain unchanged.
    ///
    /// # Preconditions
    /// The strip and bounds are one result of
    /// [`GeometricAlgorithmsBlendBuild::fitted_curvature_strips`].
    ///
    /// # Cost
    /// Constant time with sole ownership of the net. If the Surface
    /// is shared, cloning it copies the control points and its caches.
    ///
    /// # Examples
    /// ```
    /// # fn check(fit: pm_geometric_algorithms::FittedCurvatureStrip) {
    /// use pm_geometry::SurfaceEval;
    /// use pm_numerics::Box2;
    /// let range = fit.bounds.transverse_range();
    /// let strip = fit.into_data();
    /// let domain = strip.net.domain(Box2::unbounded());
    /// assert_eq!(domain.range.min.y,range.lo());
    /// assert_eq!(domain.range.max.y,range.hi());
    /// # }
    /// ```
    pub fn into_data(self) -> CurvatureStrip {
        let whole = longitudinal_range(&self.strip);
        let prescribed = self.strip.prescribed();
        self.strip.with_proof(prescribed, self.bounds).confined_to(whole)
    }
}

/// The parameters u from the first to the last knot of `strip`.
fn longitudinal_range(strip: &CurvatureStrip) -> Range {
    let (lo, hi) = strip.net.u_knots().range();
    Range::new(lo, hi)
}

/// What the rows of a fitted strip beyond its Edge rest on ([`crate::GeometricAlgorithmsBlended::extended`]).
///
/// The sheet of a blend reaches far beyond the Edge, so that whatever ends the blend cuts it, and its Faces keep little
/// of that reach. A proof of every row costs more than all the rest of such a blend.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RowsBeyond {
    /// They are measured at their stations and owe the proof. Whoever keeps a Face on one of them has it proven first
    /// ([`crate::GeometricAlgorithmsBlended::proven_over`]).
    #[default]
    Owed,
    /// Each is proven with its fit. A row that finds no proof is divided, and where that does not help the strip ends
    /// before its chunk.
    Proven,
}

/// Checks that need the ball solve and the definition, independent of the
/// representation of the fitted Surface.
pub trait GeometricAlgorithmsBlendBuild {
    /// Fit curvature-continuous sections and both support PCurves over
    /// the selected Edge. Check the prescribed motion and both solver
    /// contacts over each complete row, including after coarsening.
    ///
    /// # Parameters
    /// - `shape` is the transition share of the curvature layout.
    /// - `joints` lists the interior guide parameters at support changes
    ///   where one-sided section velocities are required.
    ///
    /// # Returns
    /// One candidate per smooth interval in increasing u. Adjacent
    /// candidates share their end Curve on a common basis and have a
    /// single inverse over the fitted domains, modulo a period. The result
    /// still needs the checks on the given supports, on the shared
    /// sections and on the material retained after trimming.
    ///
    /// # Preconditions
    /// As for [`Self::verified_curvature_strip`] with a regular ball. An
    /// end may run out where the supports become tangent, with its limit in
    /// the data of the build ([`BlendBuild::set_run_out`]): there the
    /// prescribed sections end short of it, and one row closes the strip in
    /// the point of the touch ([`CurvatureStrip::closed_at`]).
    /// The interior joints are strictly increasing and resolved. At
    /// each joint the ball solution is C1 and the supports are C2 with
    /// smooth incident cells. A periodic selection has no interior
    /// joints and covers one smooth period with at least two spans.
    ///
    /// # Errors
    /// [`SectionRejection::Layout`] identifies the first unresolved
    /// station and its layout failure. [`SectionRejection::Inverse`]
    /// gives the first unresolved pair of patches. [`SectionRejection::Spring`]
    /// identifies a failed contact check, with its interval and evidence.
    /// Other rejections identify a failed march, interpolation or motion check.
    ///
    /// # Cost
    /// One [`CurvatureStrip::interpolate`] and a scan of all candidate
    /// rows per trial. Station solves are cached across trials. In addition
    /// to the current and trial nets, store the marched stations and one
    /// row of patches for the comparison with the moving section,
    /// plus one set of bounds per fitted row of each trial.
    /// The final inverse check uses [`NurbsSurface::inverse_bounds`].
    ///
    /// # Examples
    /// ```
    /// # fn fit(build: &pm_geometry::BlendBuild) {
    /// use pm_geometric_algorithms::GeometricAlgorithmsBlendBuild;
    /// let strips = build.fitted_curvature_strips(0.5, &[]).expect("one regular strip");
    /// assert_eq!(strips.len(), 1);
    /// # }
    /// ```
    fn fitted_curvature_strips(
        &self,
        shape: f64,
        joints: &[f64],
    ) -> Result<Vec<FittedCurvatureStrip>, SectionRejection>;

    /// Check the entire fitted strip against the moving curvature section
    /// on the two solver supports. Repeat the ball march at the knots and
    /// bisect the proof intervals until their enclosures suffice.
    ///
    /// # Parameters
    /// - `net` is the candidate strip in the space of the definition.
    /// - `shape` is the transition share of the curvature layout.
    ///
    /// # Returns
    /// Bounds on the represented polynomial pieces including their
    /// continuations. Only the common reach on each side is certified
    /// usable. Contact continuity and material side need separate proofs.
    ///
    /// # Preconditions
    /// An Edge-guided ball between two regular Surface supports, with
    /// the size of the spring ball, no run-outs and 0 < shape ≤ 1.
    /// The polynomial biquintic net covers the full selected interval
    /// in u and at least the two springs v = ±1. The guide and support
    /// charts satisfy [`pm_geometry::RowProofs::section_error`].
    ///
    /// # Errors
    /// [`SectionRejection`] retains the first failed solve or march,
    /// or the interval where position, forward motion or continuation
    /// could not be established. Exhaustion establishes no size limit.
    ///
    /// # Cost
    /// For n rows and m transverse patches per row, store n station
    /// solutions and one row of m patches. Each trial interval needs
    /// one march to its midpoint and one comparison against all m patches.
    /// The bisection stack is bounded by [`ROW_PROOF_HALVINGS`].
    ///
    /// # Examples
    /// ```
    /// # fn check(build: &pm_geometry::BlendBuild, strip: &pm_geometry::NurbsSurface) {
    /// use pm_geometric_algorithms::GeometricAlgorithmsBlendBuild;
    /// let checked = build.verified_curvature_strip(strip, 0.5).expect("a regular fitted strip");
    /// assert!(checked.position.value() <= pm_numerics::FIT_ACCURACY);
    /// # }
    /// ```
    fn verified_curvature_strip(&self, net: &NurbsSurface, shape: f64) -> Result<CurvatureBounds, SectionRejection>;
}

impl GeometricAlgorithmsBlendBuild for BlendBuild {
    fn fitted_curvature_strips(
        &self,
        shape: f64,
        joints: &[f64],
    ) -> Result<Vec<FittedCurvatureStrip>, SectionRejection> {
        let build = Build::of(self);
        let definition = self.definition();
        let mut closings = [None; 2];
        for (closing, limit) in closings.iter_mut().zip(self.data().run_outs()) {
            *closing = limit.as_ref().map(|limit| build.closing(shape, limit)).transpose()?;
        }
        let last_section = |end: usize, given: f64| closings[end].map_or(given, |(at, _)| at);
        let mut ends = Vec::with_capacity(joints.len() + 2);
        ends.push(last_section(0, definition.t0()));
        ends.extend_from_slice(joints);
        ends.push(last_section(1, definition.t1()));
        assert!(
            ends.windows(2)
                .all(|p| match pm_numerics::compare_parameters(p[0], p[1]) {
                    pm_numerics::Comparison::Less => true,
                    pm_numerics::Comparison::Within | pm_numerics::Comparison::Greater => false,
                }),
            "interior joints divide the selection into ordered intervals"
        );
        let limits = Ends::initial(definition.is_closed());
        let (nets, checks) = build.fit_and_check(shape, limits, &ends, &std::sync::Arc::default())?;
        let surfaces: Vec<_> = nets.iter().map(|n| n.spline()).collect();
        NurbsSurface::inverse_bounds(&surfaces).map_err(|(first, second)| SectionRejection::Inverse {
            patches: [first, second],
        })?;
        let mut rows = checks.into_iter();
        let last = nets.len() - 1;
        let strips = nets
            .into_iter()
            .enumerate()
            .map(|(i, net)| {
                let count = net.stations.len() - 1;
                let bounds = rows
                    .by_ref()
                    .take(count)
                    .reduce(CurvatureBounds::combined)
                    .expect("each accepted strip covers at least one checked row");
                let mut strip = net.strip;
                for (end, outer) in [0, last].into_iter().enumerate() {
                    if let Some((_, touch)) = closings[end].filter(|_| i == outer) {
                        strip = build.closed_strip(&strip, end, &touch)?;
                    }
                }
                Ok(FittedCurvatureStrip {
                    reference: net.reference,
                    strip,
                    bounds,
                })
            })
            .collect::<Result<_, SectionRejection>>()?;
        assert_eq!(rows.len(), 0, "every verified row belongs to one strip");
        Ok(strips)
    }

    fn verified_curvature_strip(&self, net: &NurbsSurface, shape: f64) -> Result<CurvatureBounds, SectionRejection> {
        let build = Build::of(self);
        let definition = self.definition();
        let range = (definition.t0(), definition.t1());
        assert!(
            equal_exact(
                &net.u_knots().range(),
                &range,
                "the represented interval must equal the selected interval"
            ),
            "the strip must cover the entire selection"
        );
        let mut knots = vec![range.0];
        knots.extend(net.u_knots().intervals().map(|(_, _, b)| b));
        build.check_rows(net, shape, None, &[knots])
    }
}

/// Bounds from a single interpolant, indexed by its centre pieces.
/// Only fully checked rows have an entry. The stations come from
/// the same exact table for every trial on one smooth interval.
struct CheckedRows {
    strip: CurvatureStrip,
    rows: Vec<Option<CurvatureBounds>>,
}

impl CheckedRows {
    fn new(strip: &CurvatureStrip) -> Self {
        Self {
            strip: strip.clone(),
            rows: vec![None; strip.centres.coefficients().len()],
        }
    }

    fn transfer(&self, strip: &CurvatureStrip, span: Range) -> Option<CurvatureBounds> {
        let i = self.strip.centres.piece(span.hi());
        let next = self.rows[i]?.on_replacement(&self.strip, strip, span)?;
        Self::accepts(&next).then_some(next)
    }

    /// The common error and reach budgets for a complete row or any part of it.
    fn accepts(bounds: &CurvatureBounds) -> bool {
        within(bounds.position.value())
            && bounds
                .reach
                .iter()
                .all(|length| length.exceeds(UpperBound::new(PARAMETER_RESOLUTION)))
    }
}

/// Adjacent trials of one smooth interval. Retain two shared nets
/// and O(rows) bounds, independent of the number of refinements.
/// The previous table is complete and no longer written: it is shared, so that the rows of the current trial move
/// their bounds from it without holding the lock.
#[derive(Default)]
struct Trials {
    previous: Option<std::sync::Arc<CheckedRows>>,
    current: Option<CheckedRows>,
}

impl Trials {
    /// The bounds of the row of `strip` over `span`: those the previous trial on the same smooth interval proved, moved
    /// to this one where they still hold ([`CheckedRows::transfer`]), otherwise `verify`; kept for the next trial. The
    /// trials of one interval are behind `trials` under the key `at`, locked only to look up and to keep, so that the
    /// rows of one trial are proven side by side; the first row of a new net makes the current table the previous.
    fn check(
        trials: &std::sync::Mutex<std::collections::BTreeMap<i64, Trials>>,
        at: i64,
        strip: &CurvatureStrip,
        span: Range,
        verify: impl FnOnce() -> Result<CurvatureBounds, SectionRejection>,
    ) -> Result<CurvatureBounds, SectionRejection> {
        let lock = || trials.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let previous = {
            let mut all = lock();
            let one = all.entry(at).or_default();
            if one
                .current
                .as_ref()
                .is_none_or(|c| !std::sync::Arc::ptr_eq(&c.strip.net, &strip.net))
            {
                one.previous = one.current.replace(CheckedRows::new(strip)).map(std::sync::Arc::new);
            }
            one.previous.clone()
        };
        let moved = previous.and_then(|p| p.transfer(strip, span));
        let bounds = match moved {
            Some(moved) => moved,
            None => verify()?,
        };
        let row = strip.centres.piece(span.hi());
        let mut all = lock();
        let one = all.get_mut(&at).expect("the trials of the interval were made above");
        one.current.as_mut().expect("the current net has a row table").rows[row] = Some(bounds);
        Ok(bounds)
    }
}

/// The strip of the one smooth interval that a chunk is fitted on.
fn chunk_of(mut nets: Vec<super::curvature_fit::Net>) -> CurvatureStrip {
    nets.pop().expect("a single interval gives one net").strip
}

impl Build<'_> {
    /// Fit a core or continuation with the same row and spring checks; the contact proofs of its trials go into
    /// `contacts`, which its strips share ([`CurvatureStrip::contacts`]).
    fn fit_and_check(
        &self,
        shape: f64,
        limits: Ends<'_>,
        ends: &[f64],
        contacts: &std::sync::Arc<KeptContacts>,
    ) -> Result<(Vec<super::curvature_fit::Net>, Vec<CurvatureBounds>), SectionRejection> {
        let trials = std::sync::Mutex::new(std::collections::BTreeMap::new());
        let proofs = self.definition.row_proofs();
        let (nets, checks) = self.curvature_fit(
            shape,
            limits,
            ends,
            contacts,
            StationDemand::Position,
            |net, interval| {
                net.check_contacts(interval)?;
                let at = pm_numerics::total_order_key(net.strip.centres.range().0);
                Trials::check(&trials, at, &net.strip, Range::new(interval.0, interval.1), || {
                    let mut row = Vec::new();
                    net.verify_motion(self, interval, &mut row, |patches, samples| {
                        proofs.section_error(patches, shape, samples, Some(&net.strip.centres), within)
                    })
                })
            },
        )?;
        Ok((nets, checks))
    }

    /// Check the final controls after any change of basis or of domain, on the rows of the net between the consecutive
    /// knots in u of each of the `stretches`.
    ///
    /// # Preconditions
    /// At least one stretch, each of at least two knots in increasing order.
    ///
    /// # Errors
    /// The first failed march, or the first row without a proof.
    ///
    /// # Cost
    /// The proofs of the rows side by side on the threads of the pool ([`pm_trace::map_slots_until`]), a row of
    /// patches and the stations per row.
    fn check_rows(
        &self,
        net: &NurbsSurface,
        shape: f64,
        centres: Option<&pm_geometry::Pieces<pm_numerics::Vec3>>,
        stretches: &[Vec<f64>],
    ) -> Result<CurvatureBounds, SectionRejection> {
        let mut pairs: Vec<[SectionSolution; 2]> = Vec::new();
        for knots in stretches {
            let stations = self.curvature_stations(knots)?;
            pairs.extend(stations.windows(2).map(|pair| [pair[0], pair[1]]));
        }
        let proofs = self.definition.row_proofs();
        // The rows are independent proofs: side by side on the threads of the pool, up to the first that fails in
        // their order, whose rejection is that of the rows one after the other.
        let proven = pm_trace::map_slots_until(
            pm_trace::Module::GeometricAlgorithms,
            &pairs,
            |&pair| {
                let row: Vec<Patch> = net.patch_row(pair[0].u).collect();
                self.verify_row(
                    &row,
                    pair,
                    |r, samples| proofs.section_error(r, shape, samples, centres, |_| true),
                    |_, _| {},
                )
            },
            Result::is_err,
        );
        let mut all: Option<CurvatureBounds> = None;
        for bounds in proven {
            let bounds = bounds?;
            all = Some(all.map_or(bounds, |previous| previous.combined(bounds)));
        }
        Ok(all.expect("the stretches hold at least one row"))
    }

    /// `strip` with its rows over `within` proven on the controls as they are, whole rows
    /// ([`CurvatureStrip::unproven_rows`]): their motion, and both contacts with the supports as a fit proves them. Its
    /// proven rows stay one stretch: the rows between them and `within` are proven too. A proof it carries counts as
    /// long as its bounds fit the budgets.
    ///
    /// # Preconditions
    /// The strip is open, belongs to this definition and holds `within`.
    ///
    /// # Errors
    /// The first failed march, or the first row without a proof.
    ///
    /// # Cost
    /// That of [`Self::check_rows`] for the rows without a proof, and their contact proofs that the strip does not
    /// keep.
    fn with_rows_proven(
        &self,
        strip: CurvatureStrip,
        shape: f64,
        within: Range,
    ) -> Result<CurvatureStrip, SectionRejection> {
        let within = strip.proven.map_or(within, |proven| proven.rows.union(within));
        let kept = strip.proven.filter(|proven| CheckedRows::accepts(&proven.motion));
        let strip = CurvatureStrip { proven: kept, ..strip };
        let owed = strip.unproven_rows(within);
        let (Some(first), Some(last)) = (owed.first(), owed.last()) else {
            return Ok(strip);
        };
        let rows = Range::new(first[0], last[last.len() - 1]);
        let motion = self.check_rows(&strip.net, shape, Some(&strip.centres), &owed)?;
        let springs = Spring::both(&strip, [0, 1].map(|i| self.definition.support_at(i).surface()))?;
        let intervals: Vec<(f64, f64)> = owed
            .iter()
            .flat_map(|knots| knots.windows(2))
            .map(|w| (w[0], w[1]))
            .collect();
        let touching = pm_trace::map_slots_until(
            pm_trace::Module::GeometricAlgorithms,
            &intervals,
            |&interval| Spring::check_contacts(&springs, &strip, interval),
            Result::is_err,
        );
        touching.into_iter().collect::<Result<(), _>>()?;
        Ok(strip.with_proof(rows, motion))
    }

    /// Fit the chunk over `ends` beyond the end `end` of `strip` from the original spring solve, holding the outer jet
    /// of the strip, and join both. The inverse is checked on the controls of the union; with [`RowsBeyond::Proven`] so
    /// are the motion of all rows and both contacts, with [`RowsBeyond::Owed`] the motion of the rows that were proven
    /// before.
    ///
    /// # Errors
    /// The first check that fails. A chunk whose stations miss what later proofs ask of them
    /// ([`StationDemand::LaterProof`]) is fitted with its proofs and fails only where these do.
    fn continued_strip(
        &self,
        strip: &CurvatureStrip,
        reference: pm_geometry::CurvatureArc,
        end: usize,
        ends: [f64; 2],
        rows: RowsBeyond,
    ) -> Result<CurvatureStrip, BlendSurfaceError> {
        let boundary = strip.boundary(end);
        let mut limits = Ends::initial(false);
        limits.joins[1 - end] = Some(&boundary);
        let shape = reference.shape();
        let failed = |why| BlendSurfaceError::NoSection(SectionStop::unresolved(boundary.u, why));
        let with_proofs = || -> Result<CurvatureStrip, SectionRejection> {
            let (nets, checks) = self.fit_and_check(shape, limits, &ends, &strip.contacts)?;
            let motion = checks.into_iter().reduce(CurvatureBounds::combined);
            let motion = motion.expect("the accepted chunk has at least one row");
            Ok(chunk_of(nets).with_proof(Range::new(ends[0], ends[1]), motion))
        };
        let chunk = match rows {
            RowsBeyond::Proven => with_proofs(),
            RowsBeyond::Owed => {
                let demand = StationDemand::LaterProof;
                match self.curvature_fit(shape, limits, &ends, &strip.contacts, demand, |_, _| Ok(())) {
                    Ok((nets, _)) => Ok(chunk_of(nets)),
                    Err(SectionRejection::Fit { .. }) => with_proofs(),
                    Err(why) => Err(why),
                }
            }
        };
        let joined = strip.continued_by(&chunk.map_err(failed)?, end).map_err(failed)?;
        NurbsSurface::inverse_bounds(&[joined.net.as_ref()])
            .map_err(|(a, b)| failed(SectionRejection::Inverse { patches: [a, b] }))?;
        let whole = longitudinal_range(&joined);
        match rows {
            RowsBeyond::Proven => {
                let proven = self.with_rows_proven(joined, shape, whole).map_err(failed)?;
                self.delivered(proven, whole)
            }
            RowsBeyond::Owed => {
                let before = strip.proven.expect("a strip goes on from proven rows").rows;
                let kept = self.with_rows_proven(joined, shape, before).map_err(failed)?;
                Ok(kept.confined_to(whole))
            }
        }
    }

    /// Advance in the prescribed chunks while both the guide and the
    /// verified strip continue, with what `rows` asks of each chunk. A failed trial leaves the previous
    /// end available to the caller.
    pub(super) fn extend_curvature(
        &self,
        core: &CurvatureStrip,
        reference: pm_geometry::CurvatureArc,
        window: [f64; 2],
        rows: RowsBeyond,
    ) -> Option<CurvatureStrip> {
        use pm_geometry::CurveEval;
        if self.definition.is_closed() {
            return None;
        }
        let mut result = None;
        for (end, wanted) in window.into_iter().enumerate() {
            let ahead = end == 1;
            for k in 1.. {
                let current = result.as_ref().unwrap_or(core);
                let (lo, hi) = current.net.u_knots().range();
                let at = [lo, hi][end];
                if !super::needs_extension(ahead, wanted, at) {
                    break;
                }
                let target = self.definition.chunk_end(ahead, k);
                if !super::needs_extension(ahead, target, at) {
                    continue;
                }
                let span = Range::spanning(at, target);
                let Some(range) = self.definition.edge().domain(span.lo(), span.hi()).range else {
                    break;
                };
                let next = [range.lo(), range.hi()][end];
                if !super::needs_extension(ahead, next, at) {
                    break;
                }
                let Ok(strip) = self.continued_strip(current, reference, end, [range.lo(), range.hi()], rows) else {
                    break;
                };
                result = Some(strip);
                if !equal_exact(&next, &target, "the guide clipped the requested chunk") {
                    break;
                }
            }
        }
        result
    }

    /// The strip that a Face over `needed` keeps: every row under it proven, and beyond it the rows that hold a part of
    /// `room`, at each end as far as they find a proof one after the other. Its Surface ends with the last proven row,
    /// so that nothing built on it later reaches another.
    ///
    /// # Preconditions
    /// The strip is open and belongs to this definition, with its core proven. `needed` meets its longitudinal range.
    ///
    /// # Errors
    /// The first row under `needed` without a proof, or a spring that does not hold on the strip as it is delivered.
    ///
    /// # Cost
    /// The proofs of the rows that have none yet, those of `needed` side by side.
    pub(super) fn proven_over(
        &self,
        strip: &CurvatureStrip,
        reference: pm_geometry::CurvatureArc,
        needed: Range,
        room: Range,
    ) -> Result<CurvatureStrip, BlendSurfaceError> {
        let whole = longitudinal_range(strip);
        let held = |range: Range| range.meet_exact(whole).expect("a Face lies on its strip");
        let failed = |why| BlendSurfaceError::NoSection(SectionStop::unresolved(needed.lo(), why));
        let shape = reference.shape();
        let mut proven = self
            .with_rows_proven(strip.clone(), shape, held(needed))
            .map_err(failed)?;
        let rows = proven.proven.expect("the core of a strip is proven").rows;
        for knots in proven.unproven_rows(rows.union(held(room))) {
            let mut outwards: Vec<Range> = knots.windows(2).map(|row| Range::new(row[0], row[1])).collect();
            if !equal_exact(&knots[0], &rows.hi(), "the rows ahead begin where the proven ones end") {
                outwards.reverse();
            }
            for row in outwards {
                let Ok(wider) = self.with_rows_proven(proven.clone(), shape, row) else {
                    break;
                };
                proven = wider;
            }
        }
        let rows = proven.proven.expect("the core of a strip is proven").rows;
        self.delivered(proven, rows)
    }

    /// `strip` cut to `rows` and the rows that close it in a point, which stay its ends, both its springs proven there
    /// on the controls as they are: the contacts of a row whose motion was proven on another basis are asked again.
    ///
    /// # Preconditions
    /// `rows` lie in the strip, their motion is proven, and they adjoin its closing rows.
    ///
    /// # Errors
    /// As for [`super::GeometricAlgorithmsCurvatureStrip::verified_spring`].
    ///
    /// # Cost
    /// The contact proofs of the rows that the strip does not keep.
    fn delivered(&self, strip: CurvatureStrip, rows: Range) -> Result<CurvatureStrip, BlendSurfaceError> {
        use super::GeometricAlgorithmsCurvatureStrip;
        let closing = [0, 1].into_iter().filter_map(|end| strip.closing_row(end));
        let rows = closing.fold(rows, Range::union);
        for side in [SupportSide::Left, SupportSide::Right] {
            strip.verified_spring(self.definition, side, rows)?;
        }
        Ok(strip.confined_to(rows))
    }

    /// March a regular Edge-guided chunk from the prescribed start: from an end of the chunk to the other, or from a
    /// place inside it to both. Return the stations at `breaks` in increasing u for interpolation and proof.
    pub(super) fn curvature_stations(&self, breaks: &[f64]) -> Result<Vec<SectionSolution>, SectionRejection> {
        let definition = self.definition;
        assert!(
            matches!(definition.guide(), BlendGuide::Edge),
            "a regular strip uses the normal planes of the selected Edge"
        );
        let at = self.start_parameter();
        let before = |a: f64, b: f64| {
            compare_exact(a, b, "the prescribed start against the ends of the chunk, as given") == Ordering::Less
        };
        if before(breaks[0], at) && before(at, breaks[breaks.len() - 1]) {
            let first = self.first().map_err(|error| SectionRejection::Solve { at, error })?;
            let (marched, stop) = self.march_both_ways(breaks, first);
            if let Some((_, failure)) = stop {
                return Err(failure.rejection);
            }
            let known: BTreeMap<i64, SectionSolution> = marched.iter().map(|s| (total_order_key(s.u), *s)).collect();
            return Ok(breaks.iter().map(|&b| known[&total_order_key(b)]).collect());
        }
        let from_end = equal_exact(
            &at,
            &definition.t1(),
            "the prescribed start at the upper end marches in reverse",
        );
        let first = self.first().map_err(|error| SectionRejection::Solve { at, error })?;
        let initial = breaks[if from_end { breaks.len() - 1 } else { 0 }];
        let start = if equal_exact(&at, &initial, "a core starts at the prescribed station itself") {
            first
        } else {
            self.march_trailed(&first, initial, None, None)
                .map_err(|failure| failure.rejection())?
        };
        let (mut stations, stop) = self.march_breaks(breaks, start);
        if let Some((_, failure)) = stop {
            return Err(failure.rejection);
        }
        if from_end {
            stations.reverse();
        }
        Ok(stations)
    }

    /// Bisect only the proof interval. Its original patches stay fixed. An interval is proven from its ends and the
    /// station marched from its left end to its middle; one that is not proven is halved at that station, down to
    /// [`ROW_PROOF_HALVINGS`] halvings. Each accepted interval contributes once to the aggregate bounds, and is
    /// handed to `accepted`, in the order of the row.
    ///
    /// # Preconditions
    /// The ordered station pair bounds one polynomial row.
    ///
    /// # Errors
    /// The first failed march or a remaining unverified interval in the order of the row.
    ///
    /// # Cost
    /// One march and one enclosure per interval of the bisection, a few of those that wait side by side on the threads
    /// of the pool ([`pm_trace::refine_slots`]); a row with a place that finds no proof is given up after as many
    /// steps as it may be halved.
    pub(super) fn verify_row(
        &self,
        row: &[Patch],
        [start, end]: [SectionSolution; 2],
        enclose: impl Fn(&[Patch], [SectionSolution; 3]) -> Option<CurvatureBounds> + Sync,
        mut accepted: impl FnMut([SectionSolution; 3], CurvatureBounds),
    ) -> Result<CurvatureBounds, SectionRejection> {
        let proven = pm_trace::refine_slots(
            pm_trace::Module::GeometricAlgorithms,
            (start, end, 0),
            |&(l, h, depth)| {
                let range = Range::new(l.u, h.u);
                let reject = |deviation| SectionRejection::Fit {
                    interval: range.ends(),
                    error: SolveError::NotConverged,
                    deviation,
                };
                let Some(at) = range.resolved_middle() else {
                    return Refined::Fails(reject(None));
                };
                let m = match self.march_trailed(&l, at, None, None) {
                    Ok(m) => m,
                    Err(failure) => return Refined::Fails(failure.rejection()),
                };
                let samples = [l, m, h];
                let bounds = enclose(row, samples);
                match bounds.filter(CheckedRows::accepts) {
                    Some(part) => Refined::Done((samples, part)),
                    None if depth == ROW_PROOF_HALVINGS => Refined::Fails(reject(bounds.map(|b| b.position.value()))),
                    None => Refined::Split(vec![(l, m, depth + 1), (m, h, depth + 1)]),
                }
            },
        )?;
        let mut all: Option<CurvatureBounds> = None;
        for (samples, part) in proven {
            all = Some(all.map_or(part, |previous| previous.combined(part)));
            accepted(samples, part);
        }
        Ok(all.expect("the accepted row covers at least one proof interval"))
    }
}
