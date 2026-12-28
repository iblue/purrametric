//! The last row of a fitted curvature strip at an end where its two supports
//! become tangent: from a section too thin for the contact check to tell its
//! supports apart, straight into the point where they touch.

use std::cmp::Ordering;

use pm_geometry::{
    BlendSupport, CurvatureStrip, CurvatureTouch, LayoutError, NormalSide, RunOutSection, SectionRejection,
    SectionSolution, SupportSide, Surface, SurfaceEval, UnverifiedContact,
};
use pm_numerics::{
    Box2, ContactBudget, LINEAR_RESOLUTION, Range, SolveError, UpperBound, Vec2, Vec3, compare_exact, larger_exact,
    parameter_resolution_at,
};

use super::curvature::ROW_PROOF_HALVINGS;
use super::{BLEND_MARCH_HALVINGS, Build};
use crate::departure::within_heights;

/// How far the halvings may leave the last section below the width it may
/// have: down to a half. A width closer to the limit saves little, since the
/// row before it is fitted over a stretch many times as long.
const CLOSING_WIDTH_SPREAD: f64 = 2.0;

/// The part of the width of the last section that has to close linearly for
/// the two contacts to keep rates of their own at the point. Below it the
/// difference of the two rates may be the error of their measurement, and
/// both take the mean: the springs then lie beside the contacts by up to a
/// tenth of this part of half the width.
const LINEAR_PART: f64 = 1.0 / 16.0;

/// How far a closing row may lie from either support: the allowance of a contact for its position, a third of the
/// linear resolution.
const AT_SUPPORT: f64 = LINEAR_RESOLUTION / 3.0;

/// The part of the length of the closing row over which the sections before it have to be enclosed: the shortest
/// interval that the proof of a row comes to ([`ROW_PROOF_HALVINGS`]), of a row a thousand times (2 to the
/// [`BLEND_MARCH_HALVINGS`]) shorter than the closing one. The rows of a fit get shorter toward the thin end, but not by
/// as much, so that no part of theirs that a proof can come to is as short.
const RESOLVED_PART: f64 = 1.0 / (1u64 << (BLEND_MARCH_HALVINGS + ROW_PROOF_HALVINGS)) as f64;

/// The length of the shortest interval that a proof divides, in units of the parameter resolution there: each half has
/// to be longer than the resolution ([`Range::resolved_middle`]), and is twice as long.
const SHORTEST_DIVIDED: f64 = 4.0;

/// Whether a section between springs `width` apart on a ball of this
/// radius is thin enough to be followed by a closing row. The normals of
/// the supports turn by width / radius over it. A Surface that lies between
/// the supports meets either one within that angle, and a contact is
/// allowed as much over a lever as short as the width
/// ([`ContactBudget::accepts`]).
fn may_close(width: f64, radius: f64) -> bool {
    ContactBudget::over([UpperBound::new(width); 2], LINEAR_RESOLUTION).is_none_or(|budget| {
        budget
            .first_order()
            .accepts(UpperBound::new(width / radius), UpperBound::INFINITY)
    })
}

impl Build<'_> {
    /// The parameter of the last prescribed section before the run-out
    /// `limit` and the point in which a closing row ends there: the section
    /// is thin enough for it ([`may_close`]) and one [`CLOSING_WIDTH_SPREAD`]
    /// times as wide is not. The sections before it, of the share `shape`,
    /// can be enclosed there, without which no fit up to them is proven.
    ///
    /// # Preconditions
    /// The supports open at the start of the build.
    ///
    /// # Errors
    /// Those of [`Self::thin_section`] and [`Self::touch`], and
    /// [`SectionRejection::Fit`] where the sections right before the last one
    /// have no enclosure.
    ///
    /// # Cost
    /// That of [`Self::thin_section`] and one enclosure of the sections.
    pub(super) fn closing(&self, shape: f64, limit: &RunOutSection) -> Result<(f64, CurvatureTouch), SectionRejection> {
        let last = self.thin_section(limit)?;
        self.resolved_before(shape, &last, limit.solution.u)?;
        Ok((last.u, self.touch(limit, &last)?))
    }

    /// The last section before the run-out `limit` that is prescribed: thin
    /// enough for a closing row behind it ([`may_close`]), while one
    /// [`CLOSING_WIDTH_SPREAD`] times as wide is not.
    ///
    /// # Preconditions
    /// The supports open at the start of the build.
    ///
    /// # Errors
    /// [`SectionRejection::Layout`] where the first section is as thin
    /// already, [`SectionRejection::Solve`] where no place between is
    /// resolved, and the failure of a march.
    ///
    /// # Cost
    /// A march and a section per halving, about as many as the width at the
    /// start halves down to the last one.
    pub(super) fn thin_section(&self, limit: &RunOutSection) -> Result<SectionSolution, SectionRejection> {
        let end = limit.solution.u;
        let width = |s: &SectionSolution| s.contacts[0].dist(s.contacts[1]);
        let at = self.start_parameter();
        let mut wide = self.first().map_err(|error| SectionRejection::Solve { at, error })?;
        if may_close(width(&wide), wide.radius) {
            let error = LayoutError::NoLayout;
            return Err(SectionRejection::Layout { at, error });
        }
        let mut thin = end;
        loop {
            let between = Range::spanning(wide.u, thin)
                .resolved_middle()
                .ok_or(SectionRejection::Solve {
                    at: thin,
                    error: SolveError::NotConverged,
                })?;
            let section = self
                .march_trailed(&wide, between, None, None)
                .map_err(|failure| failure.rejection())?;
            if !may_close(width(&section), section.radius) {
                wide = section;
            } else if may_close(width(&section) * CLOSING_WIDTH_SPREAD, section.radius) {
                thin = between;
            } else {
                return Ok(section);
            }
        }
    }

    /// Asks for an enclosure of the sections over a piece before the section `last`, on the side away from the run-out
    /// at `end` and as short as any interval that the proof of a row before it comes to: [`RESOLVED_PART`] of the way to
    /// the run-out long, and not too short to be divided ([`SHORTEST_DIVIDED`]).
    ///
    /// # Errors
    /// [`SectionRejection::Fit`] over the piece where there is none, and the failure of a march.
    fn resolved_before(&self, shape: f64, last: &SectionSolution, end: f64) -> Result<(), SectionRejection> {
        let away = last.u - end;
        let length = larger_exact(
            away.abs() * RESOLVED_PART,
            SHORTEST_DIVIDED * parameter_resolution_at(last.u),
            "both lengths are computed bounds of the same interval; a tie changes nothing",
        );
        let before = last.u + length.copysign(away);
        let piece = Range::spanning(before, last.u);
        let reject = SectionRejection::Fit {
            interval: piece.ends(),
            error: SolveError::NotConverged,
            deviation: None,
        };
        let Some(middle) = piece.resolved_middle() else {
            return Err(reject);
        };
        let at = |u: f64| {
            self.march_trailed(last, u, None, None)
                .map_err(|failure| failure.rejection())
        };
        let mut sections = [*last, at(middle)?, at(before)?];
        if compare_exact(
            before,
            last.u,
            "the piece goes away from the run-out by its construction",
        ) == Ordering::Less
        {
            sections.reverse();
        }
        if self.definition.row_proofs().encloses(shape, sections) {
            Ok(())
        } else {
            Err(reject)
        }
    }

    /// The point of a run-out as the end of a closing row behind the
    /// section `last`.
    ///
    /// # Errors
    /// [`SectionRejection::Solve`] where a support has no tangent plane
    /// at the touch.
    pub(super) fn touch(
        &self,
        limit: &RunOutSection,
        last: &SectionSolution,
    ) -> Result<CurvatureTouch, SectionRejection> {
        let s = &limit.solution;
        let mean = |pair: [Vec3; 2]| (pair[0] + pair[1]) * 0.5;
        let linear = s.contact_rates[0].dist(s.contact_rates[1]) * (s.u - last.u).abs();
        let own = compare_exact(
            linear,
            last.contacts[0].dist(last.contacts[1]) * LINEAR_PART,
            "a measured part against the bound that tells it from noise: either rate gives a row within its bounds",
        ) == Ordering::Greater;
        let rates = if own {
            s.contact_rates
        } else {
            [mean(s.contact_rates); 2]
        };
        let image = |side: usize| {
            let [place, _] = s.on_support(side);
            let support = [self.definition.left(), self.definition.right()][side].surface();
            let along = support.derivatives(place.x, place.y, 1).parameters_of(rates[side]);
            along.map(|along| [place, along]).ok_or(SectionRejection::Solve {
                at: s.u,
                error: SolveError::Singular,
            })
        };
        Ok(CurvatureTouch {
            u: s.u,
            point: mean(s.contacts),
            normal: {
                let [place, _] = s.on_support(0);
                self.definition.left().surface().normal(place.x, place.y)
            },
            rates,
            centre: [s.ball, s.ball_rate],
            images: [image(0)?, image(1)?],
        })
    }

    /// `strip` closed at `end` in the point `touch`, the closing row proven
    /// to lie at both supports over its whole length and width.
    ///
    /// Every point of the row between the springs lies within a third of the
    /// linear resolution of either support, the allowance of a contact for
    /// its position. The prescribed sections there lie between the supports
    /// too: at the last one the normals turn by w / r over the width w, and
    /// the supports stand at most w² / 2r apart between the contacts, half
    /// that allowance. So the row passes the prescribed sections or the
    /// supports beside them by no more than both together. No curvature is
    /// claimed on it, and its length is the way on which the supports open
    /// by w / r.
    ///
    /// # Preconditions
    /// Those of [`CurvatureStrip::closed_at`], with a touch from
    /// [`Self::closing`].
    ///
    /// # Errors
    /// Those of [`CurvatureStrip::closed_at`], and
    /// [`SectionRejection::Spring`] or [`SectionRejection::Departure`] for a
    /// spring or a place between them that is not shown to lie at a support.
    ///
    /// # Cost
    /// The position check of two springs and the heights of the row over
    /// two charts, each with the subdivision budget of a row.
    pub(super) fn closed_strip(
        &self,
        strip: &CurvatureStrip,
        end: usize,
        touch: &CurvatureTouch,
    ) -> Result<CurvatureStrip, SectionRejection> {
        let closed = strip.closed_at(end, touch)?;
        let row = closed.closing_row(end).expect("the strip was closed at this end");
        for side in [SupportSide::Left, SupportSide::Right] {
            let i = side.index();
            let BlendSupport::Surface(wall, sigma) = self.definition.support_at(i) else {
                panic!("a regular curvature strip has two Surface supports")
            };
            let line = closed
                .net
                .parameter_line(pm_geometry::ParameterAxis::U, super::curvature_fit::SPRINGS[i])
                .ok_or(SectionRejection::Contact(touch.point))?;
            crate::check::verified_on_surface(
                &line,
                wall,
                &pm_geometry::PCurve::Nurbs2(closed.springs[i].clone()),
                row.lo(),
                row.hi(),
                Range::point(AT_SUPPORT),
            )
            .map_err(|miss| SectionRejection::Spring {
                side,
                failure: UnverifiedContact::Position(miss),
            })?;
            row_at_support(&closed, (wall, *sigma), i, row).map_err(|miss| SectionRejection::Departure {
                side,
                region: miss.region,
                bounds: miss.bounds,
            })?;
        }
        Ok(closed)
    }
}

/// Shows that the closing `row` of the strip `closed` lies between its springs within a third of the linear resolution
/// of the `support` of the spring `i`, a Surface with the side the ball lies on.
///
/// # Returns
/// The number of cells the proof took ([`within_heights`]).
///
/// # Errors
/// [`crate::UnverifiedClearance`] with the first place that is not shown to lie there.
pub(super) fn row_at_support(
    closed: &CurvatureStrip,
    (wall, side): (&Surface, NormalSide),
    i: usize,
    row: Range,
) -> Result<usize, crate::UnverifiedClearance> {
    let region = Box2::new(Vec2::new(row.lo(), -1.0), Vec2::new(row.hi(), 1.0));
    let graph = super::curvature_fit::row_graph(closed, wall, -side.sign(), i, row, UpperBound::new(AT_SUPPORT))
        .ok_or(crate::UnverifiedClearance { region, bounds: None })?;
    within_heights(&graph, &closed.net, region, AT_SUPPORT)
}
