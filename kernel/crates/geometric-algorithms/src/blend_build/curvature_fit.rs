//! Adaptive interpolation of the rolling sections, sharing the longitudinal
//! refinement and coarsening of the other profiles. The same span checks
//! apply before and after a proposed merge.

use std::sync::Arc;

use super::Build;
use super::curvature::CurvatureBounds;
use super::longitudinal::{Residual, Stations, within};
use crate::{GeometricAlgorithmsCurve, GeometricAlgorithmsPCurve, GeometricAlgorithmsSurfaceCurve, UnverifiedContact};
use pm_geometry::{BlendDefinition, BlendSurfaceError, ContactCurve, ParameterAxis, SectionStop, SupportSide};
use pm_geometry::{
    CurvatureBoundary, CurvatureStation, CurvatureStrip, CurveEval, KeptContacts, KeptProjections, Line2, NormalSide,
    NurbsSurface, PCurve, PCurveEval, Patch, SectionRejection, SectionSolution, SpringOrder, Surface, SurfaceCurve,
    SurfaceEval,
};
use pm_numerics::{
    Box2, Comparison, ContactBudget, FIT_ACCURACY, LINEAR_RESOLUTION, Range, SolveError, UpperBound, Vec2, equal_exact,
    larger_exact, largest_exact, same_parameter, total_order_key,
};
use pm_trace::Module;

/// The part of a support against which a fitted strip needs a clearance proof.
/// The caller supplies the finite search rectangle in solver coordinates. A shared
/// wall requires complementary checks on the two sides over exactly the same stations.
#[derive(Clone, Copy, Debug)]
pub enum SupportSearch {
    /// Only this spring belongs to the wall. Check the entire width against its other sheets.
    Separate(Box2),
    /// Both springs belong to this wall. Each side checks its closed half against other sheets.
    Shared(Box2),
}

impl From<Box2> for SupportSearch {
    /// A search rectangle alone asks for separation over the entire strip.
    fn from(bounds: Box2) -> Self {
        Self::Separate(bounds)
    }
}

/// Contact data delivered by an interpolated curvature strip.
pub trait GeometricAlgorithmsCurvatureStrip {
    /// Verify that both parts of each transverse Curve leave the
    /// tolerance zone of one support on the prescribed sides. Construct
    /// a support chart from the spring and the net on each row.
    ///
    /// # Parameters
    /// - `definition` supplies the oriented solver supports.
    /// - `side` chooses the spring at v = −1 or +1.
    /// - `search` covers the support in use, in solver coordinates. A rectangle requests
    ///   the entire width. For [`SupportSearch::Shared`], the reach and separation
    ///   apply on the closed half adjacent to the given spring, split at v = 0.
    /// - `retained` spans the entire band between both end cuts.
    /// - `tolerance` measures height along the oriented chart direction.
    /// - `distance` is the spatial search budget for the zone and
    ///   separation from the rest of the wall. It covers `tolerance`.
    ///
    /// # Returns
    /// Search limits including both continuations. The reach bounds the
    /// distance to the spring for every retained station of the strip lying within
    /// `distance` of the support in the search rectangle.
    /// On each row, all meetings with the support in the checked width lie on
    /// a single graph containing this spring. The remaining support is farther
    /// away than the search distance there. The graph height proof spans the
    /// entire transverse Curve for either kind of search. Beside an end where the
    /// blend runs out ([`BlendDefinition::run_out_ends`]) the sections are narrower than the
    /// touch and need not leave the zone: the reach covers them whole.
    ///
    /// # Preconditions
    /// A shared search requires the same solver Surface for both supports. Verify both
    /// sides over the same rectangle and interval with the same distance before using either result.
    /// Use the net from the same regular definition, covering the
    /// nonempty finite retained range and extending beyond both springs. A limited transverse
    /// domain restricts the check to its verified continuation. The search rectangle is finite, nonempty
    /// and in the support domain. The tolerance is finite and positive.
    ///
    /// # Errors
    /// [`crate::UnverifiedClearance`] reports the first unresolved part,
    /// including the full row if the graph or its separation from
    /// other parts of the support cannot be established.
    ///
    /// # Cost
    /// A scan of the patches and one [`pm_geometry::SurfaceGraph::new`]
    /// per row followed by [`crate::GeometricAlgorithmsSurfaceGraph::verified_departure`]
    /// with a subdivision budget per row. One [`crate::EnclosedSurface::is_apart_inside`] per row: the band
    /// touches the support along its spring, outside the graph. The rows are proven side by side on the threads of the
    /// pool ([`pm_trace::map_slots_until`]), each with its own trees of the support and of the band.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{BlendDefinition, CurvatureStrip, SupportSide};
    /// # fn check(strip: &CurvatureStrip, definition: &BlendDefinition, search: pm_numerics::Box2) {
    /// use pm_geometric_algorithms::GeometricAlgorithmsCurvatureStrip;
    /// let tol = pm_numerics::FIT_ACCURACY;
    /// let (a, b) = strip.net.u_knots().range();
    /// let part = pm_numerics::Range::new(a, b);
    /// let result = strip.verified_support_side(definition, SupportSide::Left, search, part, tol, tol);
    /// assert!(result.is_ok());
    /// # }
    /// ```
    fn verified_support_side(
        &self,
        definition: &BlendDefinition,
        side: SupportSide,
        search: impl Into<SupportSearch>,
        retained: Range,
        tolerance: f64,
        distance: f64,
    ) -> Result<crate::SpringZone, crate::UnverifiedClearance>;

    /// Extract the exact parameter line of the net and return both PCurves
    /// after checking their complete images and differential agreement
    /// over the requested interval on the original support.
    ///
    /// # Parameters
    /// - `definition` supplies the solver and original support frames.
    /// - `side` chooses the spring at v = −1 or +1.
    /// - `interval` is the part of the spring retained after trimming.
    ///
    /// # Returns
    /// A [`ContactCurve`] in the space of the definition. Its deviation
    /// is the certified allowance in model units. All three Curves use
    /// the original u. A trim keeps the contact budget of each full row.
    ///
    /// # Preconditions
    /// The strip comes from the same regular definition. The requested
    /// interval has positive length inside the strip's domain. A
    /// closed strip accepts unrolled intervals through the seam.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] if a PCurve cannot be transferred
    /// to the original support, a regular spring cannot be extracted or
    /// a position, normal or second fundamental form remains unverified.
    /// [`SectionRejection::Spring`] retains the side and the complete
    /// position or differential check when that check fails.
    ///
    /// # Cost
    /// One parameter line and one possible frame conversion. Two
    /// Curve-to-PCurve checks and a contact proof on each retained
    /// part of a row, the parts side by side on the threads of the pool. Split at the [parameter crossings](GeometricAlgorithmsPCurve::parameter_crossings)
    /// of support joints through third order, sorting k crossings in O(k log k).
    /// Store the joints, crossings and interior knots, and a stack
    /// proportional to the subdivision depth.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{BlendDefinition, CurvatureStrip, SupportSide};
    /// # use pm_numerics::Range;
    /// # fn contact(strip: &CurvatureStrip, definition: &BlendDefinition) {
    /// use pm_geometric_algorithms::GeometricAlgorithmsCurvatureStrip;
    /// let (a, b) = strip.net.u_knots().range();
    /// let spring = strip.verified_spring(definition, SupportSide::Left, Range::new(a, b)).unwrap();
    /// assert_eq!(spring.tolerance(), pm_numerics::LINEAR_RESOLUTION);
    /// # }
    /// ```
    fn verified_spring(
        &self,
        definition: &BlendDefinition,
        side: SupportSide,
        interval: Range,
    ) -> Result<ContactCurve, BlendSurfaceError>;

    /// Check the retained portion of a spring using the Curve and
    /// PCurves that will be sewn. Reuse the original row budgets.
    ///
    /// # Parameters
    /// - `definition` supplies the given and solver support frames.
    /// - `side` chooses the spring.
    /// - `contact` supplies the Curve and both images to check.
    /// - `interval` restricts the check to the retained part.
    ///
    /// # Preconditions
    /// The nonempty interval belongs to one strip and the supplied
    /// Curves are defined there in the coordinates of the strip.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] for an unresolved orientation,
    /// position or differential check. A failed interval check retains
    /// its evidence in [`SectionRejection::Spring`].
    ///
    /// # Cost
    /// The interval checks of [`Self::verified_spring`] without fitting
    /// or converting the support PCurve again.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{BlendDefinition, ContactCurve, CurvatureStrip, SupportSide};
    /// # use pm_numerics::Range;
    /// # fn check(strip: &CurvatureStrip, d: &BlendDefinition, curve: &ContactCurve, retained: Range) {
    /// use pm_geometric_algorithms::GeometricAlgorithmsCurvatureStrip;
    /// strip.verify_retained_spring(d, SupportSide::Left, curve, retained).unwrap();
    /// # }
    /// ```
    fn verify_retained_spring(
        &self,
        definition: &BlendDefinition,
        side: SupportSide,
        contact: &ContactCurve,
        interval: Range,
    ) -> Result<(), BlendSurfaceError>;
}

impl GeometricAlgorithmsCurvatureStrip for CurvatureStrip {
    fn verified_support_side(
        &self,
        definition: &BlendDefinition,
        side: SupportSide,
        search: impl Into<SupportSearch>,
        retained: Range,
        tolerance: f64,
        distance: f64,
    ) -> Result<crate::SpringZone, crate::UnverifiedClearance> {
        use pm_geometry::BlendSupport;
        let i = side.index();
        let BlendSupport::Surface(wall, centre) = definition.support_at(i) else {
            panic!("a regular curvature strip has two Surface supports")
        };
        let (search, shared) = match search.into() {
            SupportSearch::Separate(bounds) => (bounds, false),
            SupportSearch::Shared(bounds) => {
                assert!(
                    wall == definition.support_at(1 - i).surface(),
                    "a shared wall has one solver Surface"
                );
                (bounds, true)
            }
        };
        assert!(
            search.is_finite() && !search.is_empty() && wall.domain(search).is_whole(search),
            "a finite part of the solver support"
        );
        let band = Surface::Nurbs(self.net.clone());
        let domain = self.net.domain(self.net.knot_range()).range;
        let (low, high) = match (shared, side) {
            (false, _) => (domain.min.y, domain.max.y),
            (true, SupportSide::Left) => (domain.min.y, 0.0),
            (true, SupportSide::Right) => (0.0, domain.max.y),
        };
        let rows: Vec<Range> = self.retained_rows(retained).map(|(_, part)| part).collect();
        let runs_out = definition.run_out_ends().map(|end| end.is_some());
        crate::departure::check_rows(&self.net, &rows, side, [tolerance, distance], runs_out, |row| {
            // Cover the uncertainty at the spring and the distance
            // from which the remaining support must be excluded.
            // A closing row is many times as long as wide. A chart as
            // wide as the row is long leaves no more of the wall beside
            // it than beside any other row.
            let mut margin = UpperBound::new(distance) + UpperBound::new(tolerance);
            if (0..2).any(|end| {
                self.closing_row(end)
                    .is_some_and(|closing| closing.overlap(row).is_some())
            }) {
                let [from, to] = [row.lo(), row.hi()].map(|u| self.net.eval(u, SPRINGS[i]));
                margin = margin + UpperBound::new(from.dist(to));
            }
            let graph = row_graph(self, wall, -centre.sign(), i, row, margin)?;
            // The local graph proves departure over the whole section. Only the exclusion
            // of other sheets is split when the opposite spring also touches this wall.
            let rect = Box2::new(Vec2::new(row.lo(), low), Vec2::new(row.hi(), high));
            let mut strip = crate::EnclosedSurface::new(&band, rect);
            let mut support = crate::EnclosedSurface::new(wall, search);
            support
                .is_apart_inside(&mut strip, distance, |part| graph.covers(part), |_| false)
                .then_some(graph)
        })
    }

    fn verified_spring(
        &self,
        definition: &BlendDefinition,
        side: SupportSide,
        interval: Range,
    ) -> Result<ContactCurve, BlendSurfaceError> {
        let i = side.index();
        let a = self.net.u_knots().range().0;
        let stopped = |u, error| BlendSurfaceError::NoSection(SectionStop::unresolved(u, error));
        let spring = Spring::new(self, definition.support_at(i).surface(), i).map_err(|error| stopped(a, error))?;
        let (on_support, _) =
            super::frames::given_curve(definition, side, spring.support.pcurve().clone(), interval.ends())?;
        let curve = self
            .net
            .parameter_line(ParameterAxis::U, SPRINGS[i])
            .ok_or_else(|| stopped(a, SectionRejection::Contact(spring.band.eval(a))))?;
        let contact = ContactCurve {
            curve,
            on_blend: spring.band.pcurve().clone(),
            on_support,
            deviation: LINEAR_RESOLUTION,
        };
        spring.verify_retained(self, definition, side, &contact, interval)?;
        Ok(contact)
    }

    fn verify_retained_spring(
        &self,
        definition: &BlendDefinition,
        side: SupportSide,
        contact: &ContactCurve,
        interval: Range,
    ) -> Result<(), BlendSurfaceError> {
        let i = side.index();
        let a = self.net.u_knots().range().0;
        let stopped = |u, error| BlendSurfaceError::NoSection(SectionStop::unresolved(u, error));
        let spring = Spring::new(self, definition.support_at(i).surface(), i).map_err(|error| stopped(a, error))?;
        spring.verify_retained(self, definition, side, contact, interval)
    }
}

impl Spring {
    /// Use the actual images of the retained boundary in the original frames.
    fn verify_retained(
        mut self,
        strip: &CurvatureStrip,
        definition: &BlendDefinition,
        side: SupportSide,
        contact: &ContactCurve,
        interval: Range,
    ) -> Result<(), BlendSurfaceError> {
        let rows = strip.retained_rows(interval);
        let stopped = |u, error| BlendSurfaceError::NoSection(SectionStop::unresolved(u, error));
        // Where the support is that of the solver and the contact the spring itself, a part is the proof of the fit
        // ([`Spring::verify_kept`]).
        let own = !definition.reframes(side.index())
            && contact.on_blend == *self.band.pcurve()
            && contact.on_support == *self.support.pcurve();
        let support = definition.given_support(side.index()).surface();
        let given = SurfaceCurve::new(support.clone(), contact.on_support.clone());
        self.band = SurfaceCurve::new(self.band.surface().clone(), contact.on_blend.clone());
        let curve = &contact.curve;
        let allowed = Range::point(LINEAR_RESOLUTION);
        for image in [&self.band, &given] {
            curve
                .verified_on_surface(image.surface(), image.pcurve(), interval.lo(), interval.hi(), allowed)
                .map_err(|miss| {
                    let failure = UnverifiedContact::Position(miss);
                    stopped(miss.range.lo(), SectionRejection::Spring { side, failure })
                })?;
        }
        // The ends of a run along a joint are cuts too. Every cut
        // partitions the proof, keeping the complete row as its lever.
        let region = contact.on_support.bounding_box(interval.lo(), interval.hi());
        let lines = support.joints_in(region, pm_geometry::C2_JOINT_ORDER);
        let cuts = contact
            .on_support
            .parameter_crossings(interval.ends(), Vec2::ZERO, &lines)
            .map_err(|error| {
                stopped(
                    interval.lo(),
                    SectionRejection::Fit {
                        interval: interval.ends(),
                        error,
                        deviation: None,
                    },
                )
            })?;
        let mut remaining = cuts.as_slice();
        let mut parts = Vec::new();
        // A closing row meets its supports within the angle that its width allows ([`CurvatureStrip::closed_at`]), and
        // its two images were compared with the contact above.
        let prescribed = strip.prescribed();
        for (span, part) in rows.filter(|(span, _)| {
            equal_exact(
                &prescribed.meet_exact(*span),
                &Some(*span),
                "the prescribed rows end at knots of the strip, and a row is a whole knot interval",
            )
        }) {
            let end = remaining.partition_point(|&u| pm_numerics::compare_parameters(u, part.hi()) == Comparison::Less);
            let inside = remaining[..end]
                .iter()
                .copied()
                .filter(|&u| pm_numerics::compare_parameters(u, part.lo()) == Comparison::Greater);
            let mut start = part.lo();
            for stop in inside.chain([part.hi()]) {
                parts.push((span, Range::new(start, stop)));
                start = stop;
            }
            remaining = &remaining[end..];
        }
        // The parts are independent proofs: side by side on the threads of the pool, up to the first that fails in
        // their order, whose failure is that of the parts one after the other.
        let proven = pm_trace::map_slots_until(
            Module::GeometricAlgorithms,
            &parts,
            |&(span, part)| {
                let proven = if own {
                    self.verify_kept(strip, side, span, part)
                } else {
                    self.verify_on(&given, side, span, part)
                };
                proven.map_err(|error| stopped(part.lo(), error))
            },
            Result::is_err,
        );
        proven.into_iter().collect()
    }
}

/// The support `wall` of the spring `i` as a graph below the `row` of
/// `strip` in u, wide enough to hold the lift of every point within `margin`
/// of the row. Heights over it count along the normal of the wall at the
/// middle of the spring times `inward`. None where the wall is no graph
/// there or a bound of the row is not finite.
///
/// # Preconditions
/// `row` lies within one row of the strip, whose spring `i` lies on `wall`.
/// `inward` is 1 or −1.
///
/// # Cost
/// One scan of the patches of the row and one [`pm_geometry::SurfaceGraph::new`].
pub(super) fn row_graph<'w>(
    strip: &CurvatureStrip,
    wall: &'w Surface,
    inward: f64,
    i: usize,
    row: Range,
    margin: UpperBound,
) -> Option<pm_geometry::SurfaceGraph<'w>> {
    let on = &strip.springs[i];
    let at = on.eval(row.middle());
    let e = wall.normal(at.x, at.y) * inward;
    // Use the diameter of the row in each coordinate of the
    // tangent plane at the spring. Between any two stations
    // one path follows the spring, then crosses the patches.
    // Its longitudinal range is the spring box itself. The
    // projection only proposes a chart. The graph, the lifts and,
    // where asked for, the separation from the rest of the wall
    // are checked by whoever uses it.
    let d = wall.derivatives(at.x, at.y, 1);
    let dual = pm_numerics::Mat3::from_columns(d.at(1, 0), d.at(0, 1), e).inverse()?;
    let axes = [0, 1].map(|i| Range::coordinates_of(dual.row(i)));
    let mut travel = axes.map(|axis| UpperBound::length_over(axis) * margin);
    for patch in strip.net.patch_row(row.lo()) {
        let r = patch.region();
        let width = Range::new(r.min.y, r.max.y).reach_from(r.min.y);
        let tangent = patch.partial_ranges(false);
        for (extent, axis) in travel.iter_mut().zip(axes) {
            let rate = pm_numerics::dot_of_ranges(tangent, axis);
            *extent = *extent + width * rate.reach_from(0.0);
        }
    }
    if !travel.into_iter().all(UpperBound::is_finite) {
        return None;
    }
    let spring = on.bounding_box(row.lo(), row.hi());
    let step = (spring.max - spring.min) + Vec2::new(travel[0].value(), travel[1].value());
    let bounds = wall.domain(Box2::new(spring.min - step, spring.max + step)).range;
    pm_geometry::SurfaceGraph::new(wall, bounds, e)
}

/// Normalized transverse coordinates in the order of the supports.
pub(super) const SPRINGS: [f64; 2] = [-1.0, 1.0];

/// The part of the position budget that a station may take where the rows are proven after their fit. The deviation of
/// a quintic between its nodes is largest near the middle of a row, where the station measures it, and a bound over the
/// whole row adds little to it. More than a half, which the projection across may take on its own
/// ([`pm_numerics::TRANSVERSE_FIT_ACCURACY`]) and no further row along the strip takes away.
const STATION_POSITION_PART: f64 = 0.75;

/// The part of the budget of its row that the contact may take at a station and at both nodes of the row where the rows
/// are proven after their fit. The normals and second forms of the two Surfaces differ at the nodes too, and a bound
/// over the row encloses their difference with what it varies between the three places: a half leaves it as much again.
const STATION_CONTACT_PART: f64 = 0.5;

/// What the stations ask of a fit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum StationDemand {
    /// The position of the section and of both contacts within the fit budget. The checks of the intervals, which
    /// follow the stations, decide on the rest and divide a row that fails.
    Position,
    /// The parts [`STATION_POSITION_PART`] of the fit budget for the position of the section and of both contacts and
    /// [`STATION_CONTACT_PART`] of the budget of the row for the normals and second forms at both contacts, so that a
    /// proof of the row that comes later finds room.
    LaterProof,
}

/// End conditions of a single march. Only open strips have adjoining chunks.
#[derive(Clone, Copy)]
pub(super) struct Ends<'a> {
    pub closed: bool,
    pub joins: [Option<&'a CurvatureBoundary>; 2],
}

impl Ends<'_> {
    pub(super) fn initial(closed: bool) -> Self {
        Self {
            closed,
            joins: [None; 2],
        }
    }
}

/// One pair of PCurves on the candidate and the solver support.
/// The first regular contact sets the orientation over the full interval.
pub(super) struct Spring {
    pub band: SurfaceCurve,
    pub support: SurfaceCurve,
    pub side: NormalSide,
    pub order: SpringOrder,
}

impl Spring {
    /// Resolve the orientation at the chord of the first prescribed section,
    /// which has a width also where the strip closes in a point before it.
    /// An unresolved direction cannot fix the normal throughout a candidate.
    pub(super) fn new(strip: &CurvatureStrip, support: &Surface, i: usize) -> Result<Self, SectionRejection> {
        let surface = Surface::Nurbs(strip.net.clone());
        let on = strip.springs[i].clone();
        let u = strip.prescribed().lo();
        let start = on.eval(u);
        let w = SPRINGS[i];
        let contact = strip.net.eval(u, w);
        let chord = contact.dist(strip.net.eval(u, -w));
        let curve = PCurve::Line2(Line2::new(Vec2::Y * w, Vec2::X));
        let other = support.normal(start.x, start.y);
        let side = match surface.normal(u, w).side_within(other, chord, LINEAR_RESOLUTION) {
            Comparison::Greater => NormalSide::Positive,
            Comparison::Less => NormalSide::Negative,
            Comparison::Within => return Err(SectionRejection::Contact(contact)),
        };
        Ok(Self {
            band: SurfaceCurve::new(surface, curve),
            support: SurfaceCurve::new(support.clone(), PCurve::Nurbs2(on)),
            side,
            order: strip.order,
        })
    }

    /// Both springs of `strip` on the `supports` of the solver.
    ///
    /// # Errors
    /// Those of [`Self::new`].
    pub(super) fn both(strip: &CurvatureStrip, supports: [&Surface; 2]) -> Result<[Self; 2], SectionRejection> {
        Ok([Self::new(strip, supports[0], 0)?, Self::new(strip, supports[1], 1)?])
    }

    /// Require both contact images on the solver supports to agree to
    /// second order with their parameter lines on the net of `strip` over the
    /// whole row between the knots `interval`. The proofs are kept with the
    /// strip ([`Self::verify_kept`]).
    ///
    /// # Preconditions
    /// `springs` are those of `strip` ([`Self::both`]).
    ///
    /// # Errors
    /// The first spring whose contact is not proven.
    pub(super) fn check_contacts(
        springs: &[Self; 2],
        strip: &CurvatureStrip,
        interval: (f64, f64),
    ) -> Result<(), SectionRejection> {
        let span = Range::new(interval.0, interval.1);
        for side in [SupportSide::Left, SupportSide::Right] {
            springs[side.index()].verify_kept(strip, side, span, span)?;
        }
        Ok(())
    }

    /// The local tangent lengths of the entire station interval, fixed
    /// through any subdivision of its contact proof.
    pub(super) fn budget(&self, span: Range) -> Option<ContactBudget> {
        let steps = [span.reach_from(span.lo()), UpperBound::new(1.0)];
        let budget = ContactBudget::over(self.band.tangent_lengths(span, steps)?, LINEAR_RESOLUTION)?;
        Some(match self.order {
            SpringOrder::Normal => budget.first_order(),
            SpringOrder::Curvature => budget,
        })
    }

    /// The part of the budget of the row over `span` that the differential contact takes at the place `u` in it
    /// ([`ContactBudget::part_taken`]), infinite where the budget or a basis is not resolved.
    fn part_taken(&self, span: Range, u: f64) -> f64 {
        let taken = || {
            let measured = self.band.contact_at(&self.support, self.side, u)?;
            Some(self.budget(span)?.part_taken(measured.normal, measured.curvature))
        };
        taken().unwrap_or(f64::INFINITY)
    }

    /// [`Self::verify_on`] against the support of the solver along the spring itself, kept with `strip`
    /// ([`KeptContacts::proven`]): a row whose data a kept proof read, to the bit, holds without proving it again.
    ///
    /// # Preconditions
    /// This spring is that of `strip` on `side` as [`Spring::new`] makes it: its band the line of the net at the
    /// spring, its support the support of the solver along the spring of the strip.
    fn verify_kept(
        &self,
        strip: &CurvatureStrip,
        side: SupportSide,
        span: Range,
        part: Range,
    ) -> Result<(), SectionRejection> {
        let support = self.support.surface();
        strip
            .contacts
            .proven(strip, support, side.index(), self.side, span, part, || {
                self.verify_on(&self.support, side, span, part)
            })
    }

    /// Verify the portion of a spring retained within a station span.
    fn verify_on(
        &self,
        image: &SurfaceCurve,
        side: SupportSide,
        span: Range,
        part: Range,
    ) -> Result<(), SectionRejection> {
        let budget = self.budget(span).ok_or_else(|| SectionRejection::Fit {
            interval: part.ends(),
            error: SolveError::NotConverged,
            deviation: None,
        })?;
        self.band
            .verified_contact(image, self.side, part, budget)
            .map_err(|failure| SectionRejection::Spring { side, failure })?;
        Ok(())
    }
}

/// A trial strip together with the stations and contact images used to
/// assess it. Every consecutive pair of stations bounds one patch row.
pub(super) struct Net {
    pub reference: pm_geometry::CurvatureArc,
    pub stations: Vec<SectionSolution>,
    pub strip: CurvatureStrip,
    pub springs: [Spring; 2],
}

impl Net {
    /// Project the two limits of each joint on the same transverse basis
    /// and compare the actually shared Curve with both prescriptions.
    /// The projections of earlier trials of the same fit come from `kept`;
    /// the strips share the contact proofs `contacts`.
    fn joined(
        solutions: &[SectionSolution],
        supports: [&Surface; 2],
        shape: f64,
        limits: Ends<'_>,
        joints: &[f64],
        (kept, contacts): (&KeptProjections, &Arc<KeptContacts>),
    ) -> Result<Vec<Self>, SectionRejection> {
        let index = |u| {
            solutions
                .binary_search_by_key(&total_order_key(u), |s| total_order_key(s.u))
                .expect("fixed joints remain in every trial grid")
        };
        let mut ends = Vec::with_capacity(joints.len() + 2);
        ends.push(0);
        ends.extend(joints.iter().copied().map(index));
        ends.push(solutions.len() - 1);
        let mut sections = Vec::with_capacity(solutions.len() + joints.len());
        for pair in ends.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let interval = Range::new(solutions[a].u, solutions[b].u);
            for s in &solutions[a..=b] {
                let station = CurvatureStation::on_interval(supports, s, shape, interval);
                sections.push(station.map_err(|error| SectionRejection::Layout { at: s.u, error })?);
            }
        }
        let strips = CurvatureStrip::interpolate(
            solutions,
            &sections,
            &ends[1..ends.len() - 1],
            limits.closed,
            limits.joins,
            kept,
        )?;
        let mut pieces = Vec::with_capacity(strips.len());
        for (i, (mut strip, pair)) in strips.into_iter().zip(ends.windows(2)).enumerate() {
            strip.contacts = Arc::clone(contacts);
            let (a, b) = (pair[0], pair[1]);
            for k in [a, b] {
                let u = solutions[k].u;
                let bound = sections[k + i].residual(&strip.net, u);
                if bound.unresolved_orientation || !within(bound.position) {
                    return Err(SectionRejection::Fit {
                        interval: (solutions[a].u, solutions[b].u),
                        error: SolveError::NotConverged,
                        deviation: Some(bound.position),
                    });
                }
            }
            pieces.push(Self {
                reference: sections[a + i].arc,
                stations: solutions[a..=b].to_vec(),
                springs: Spring::both(&strip, supports)?,
                strip,
            });
        }
        Ok(pieces)
    }

    /// A shared end has a single position. Its two limits were already
    /// checked by [`Self::joined`].
    fn containing(nets: &[Self], u: f64) -> &Self {
        let key = total_order_key(u);
        &nets[nets.partition_point(|net| total_order_key(net.strip.net.u_knots().range().1) < key)]
    }

    pub(super) fn spline(&self) -> &NurbsSurface {
        &self.strip.net
    }

    /// Compare the fitted position to the exact section and each of the
    /// spring images to the corresponding ball contact. Where the rows wait
    /// for their proof, the normals and second forms at the station and at
    /// both nodes of its row count too, and a residual is the length whose
    /// share of the fit budget is the largest share taken of the part each
    /// of these may take ([`StationDemand::LaterProof`]).
    fn measure(&self, s: &SectionSolution, station: &CurvatureStation, demand: StationDemand) -> Residual {
        let bound = station.residual(self.spline(), s.u);
        let contacts = [0, 1].map(|i| {
            let exact = s.contacts[i];
            let spring = &self.springs[i];
            larger_exact(
                exact.dist(spring.band.eval(s.u)),
                exact.dist(spring.support.eval(s.u)),
                "both images must meet the contact budget",
            )
        });
        let section = if bound.unresolved_orientation {
            f64::INFINITY
        } else {
            larger_exact(
                bound.position,
                s.ball.dist(self.strip.centres.eval(s.u)),
                "the section and its centre must both meet the position budget",
            )
        };
        match demand {
            StationDemand::Position => Residual { section, contacts },
            StationDemand::LaterProof => {
                let row = self.row_at(s.u);
                let differentials = self.springs.each_ref().map(|spring| {
                    let taken = [row.lo(), s.u, row.hi()].map(|u| spring.part_taken(row, u));
                    let most = largest_exact(taken, 0.0, "shares of one budget, the largest of which counts");
                    most / STATION_CONTACT_PART * FIT_ACCURACY
                });
                Residual {
                    section: section / STATION_POSITION_PART,
                    contacts: [0, 1].map(|i| {
                        larger_exact(
                            contacts[i] / STATION_POSITION_PART,
                            differentials[i],
                            "the budget whose largest share is taken decides, equal shares are the same",
                        )
                    }),
                }
            }
        }
    }

    /// The row between two consecutive nodes of the fit that holds `u`, at a node the one behind it.
    fn row_at(&self, u: f64) -> Range {
        let after = self
            .stations
            .partition_point(|node| total_order_key(node.u) <= total_order_key(u));
        let i = after.clamp(1, self.stations.len() - 1);
        Range::new(self.stations[i - 1].u, self.stations[i].u)
    }

    /// Compare the entire fitted row. The stations come from this trial,
    /// including after a merge. Reuse the patch storage across trials.
    pub(super) fn verify_motion(
        &self,
        build: &Build<'_>,
        (a, b): (f64, f64),
        row: &mut Vec<Patch>,
        enclose: impl Fn(&[Patch], [SectionSolution; 3]) -> Option<CurvatureBounds> + Sync,
    ) -> Result<CurvatureBounds, SectionRejection> {
        let i = self
            .stations
            .binary_search_by_key(&total_order_key(a), |s| total_order_key(s.u))
            .expect("a trial span starts at a station");
        let ends = [self.stations[i], self.stations[i + 1]];
        assert!(
            equal_exact(&ends[1].u, &b, "the next knot ends the row"),
            "one complete row"
        );
        row.clear();
        row.extend(self.spline().patch_row(a));
        build.verify_row(row, ends, enclose, |_, _| {})
    }

    /// Both contacts over the row between the nodes `interval` ([`Spring::check_contacts`]).
    pub(super) fn check_contacts(&self, interval: (f64, f64)) -> Result<(), SectionRejection> {
        Spring::check_contacts(&self.springs, &self.strip, interval)
    }
}

impl Build<'_> {
    /// Fit a connected march on the prescribed smooth intervals. The
    /// outer endpoints may restrict the definition to one chunk.
    ///
    /// # Preconditions
    /// Ordered, distinct ends including all interior chart changes. All
    /// stations use the solver's support coordinates.
    ///
    /// # Errors
    /// The first failed march, layout or interpolation, a station that
    /// misses what `demand` asks at the finest grid, or an interval whose
    /// `check` remains unresolved.
    ///
    /// # Cost
    /// The checks of the rows of a trial side by side on the threads of the
    /// pool ([`pm_trace::map_slots`]). The strips of the trials share
    /// `contacts`, which keeps the contact proofs that `check` asks for
    /// ([`Net::check_contacts`]).
    pub(super) fn curvature_fit<R>(
        &self,
        shape: f64,
        limits: Ends<'_>,
        ends: &[f64],
        contacts: &Arc<KeptContacts>,
        demand: StationDemand,
        check: impl Fn(&Net, (f64, f64)) -> Result<R, SectionRejection> + Sync,
    ) -> Result<(Vec<Net>, Vec<R>), SectionRejection>
    where
        R: Send,
    {
        let supports = [self.definition.left().surface(), self.definition.right().surface()];
        let joints = &ends[1..ends.len() - 1];
        let mut breaks = vec![ends[0]];
        for pair in ends.windows(2) {
            let span = self.course().spans(pair[0], pair[1]);
            assert!(
                same_parameter(span[0], pair[0]),
                "each chart starts at its prescribed boundary"
            );
            breaks.extend_from_slice(&span[1..]);
        }
        let marched = self.curvature_stations(&breaks)?;
        let mut stations = Stations::new(self, &marched);
        // The trials share their stations, and so their transverse projections.
        let kept = KeptProjections::default();
        let (nets, _, checks) = stations.fit(
            &breaks,
            joints,
            |ts, table| {
                let solutions: Vec<_> = ts.iter().map(|&u| table.exact(u)).collect::<Result<_, _>>()?;
                Net::joined(&solutions, supports, shape, limits, joints, (&kept, contacts))
            },
            // The stations of a trial are independent measurements: side by side on the threads of the pool, up to the
            // first that fails in their order.
            |nets, solutions| {
                pm_trace::map_slots_until(
                    Module::GeometricAlgorithms,
                    solutions,
                    |s| {
                        let net = Net::containing(nets, s.u);
                        let (lo, hi) = net.spline().u_knots().range();
                        let station = CurvatureStation::on_interval(supports, s, shape, Range::new(lo, hi))
                            .map_err(|error| SectionRejection::Layout { at: s.u, error })?;
                        Ok(net.measure(s, &station, demand))
                    },
                    Result::is_err,
                )
            },
            // The rows of a trial are independent proofs: side by side on the threads of the pool, in their order.
            |nets, intervals| {
                pm_trace::map_slots(Module::GeometricAlgorithms, intervals, |&interval| {
                    let net = Net::containing(nets, Range::new(interval.0, interval.1).middle());
                    check(net, interval)
                })
            },
        )?;
        Ok((nets, checks))
    }
}
