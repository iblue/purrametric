//! The ends of a blend with a conic or a curvature-continuous section where its supports become tangent.
//!
//! The supports open with an angle θ that vanishes there, and the cross section between the contact points of a ball of
//! radius R has the chord w ≈ R · θ. Every section shrinks with its chord; only a circle keeps its curvature on the
//! way, so that its Surface goes on through the end. The strip of any other section closes in the point where the
//! supports touch, with a pole.
//!
//! The sections are solved up to a chord between [`MIN_CHORD_WIDTH`] and twice that. The rest of the strip is one row,
//! which continues the last section and its first two derivatives into the point ([`CurvatureStrip::closed_at`]). A
//! section of that width lies within w² / (8R) of its chord, far below the accuracy of the fit, so that row has no
//! section to be compared with: what it has to meet are the supports, along both springs and over its width.
//!
//! [`CurvatureStrip::closed_at`]: pm_geometry::CurvatureStrip::closed_at

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{
    BlendBuild, BlendDefinition, BlendStart, BlendSurface, BlendSurfaceError, Blended, ConicArc, Continuation,
    CurvatureStrip, MIN_CHORD_WIDTH, Pieces, SectionFit, SectionProfile, SectionRejection, SectionSolution,
    SectionStop, StripTip, SupportSide,
};
use pm_numerics::{Range, SolveError, Vec2, Vec3, compare_exact};

use super::longitudinal::within;
use super::{
    Build, FittedCurvatureStrip, GeometricAlgorithmsBlendBuild, GeometricAlgorithmsBlendSurface,
    GeometricAlgorithmsCurvatureStrip,
};

/// The widest last section before a tip, as a multiple of [`MIN_CHORD_WIDTH`], the narrowest: the width falls with the
/// distance or its square, so that halving the distance to the tip changes it by at most a factor of four, and a few
/// halvings more meet a zone as wide as this one.
const LAST_CHORD_SPREAD: f64 = 2.0;

/// The definition whose sections are solved for the strip of `definition`: that over `range`, or the whole range of the
/// blend, without a limit at its tangent ends ([`BlendDefinition::opened_within`]); `definition` itself where it has no
/// such end.
///
/// # Preconditions
/// Those of [`BlendDefinition::opened_within`] where the blend has a tangent end.
pub(super) fn solved_definition(definition: &BlendDefinition, range: Option<(f64, f64)>) -> BlendDefinition {
    if !runs_into_a_tip(definition) {
        return definition.clone();
    }
    definition.opened_within(range.unwrap_or((definition.t0(), definition.t1())))
}

/// Whether the supports of `definition` become tangent at an end of its range.
///
/// # Cost
/// O(1).
pub(super) fn runs_into_a_tip(definition: &BlendDefinition) -> bool {
    touches(definition).iter().any(Option::is_some)
}

/// Per end the places on the supports of `definition` of the point where they touch.
fn touches(definition: &BlendDefinition) -> [Option<[Vec2; 2]>; 2] {
    match definition.start() {
        BlendStart::RunOuts(run_outs) => run_outs.touches(),
        BlendStart::Edge(_) | BlendStart::Section(..) => [None; 2],
    }
}

/// The rows that close at the tangent ends of a blend: what a strip of its solved sections still needs.
struct Tips<'b> {
    build: Build<'b>,
    touches: [Option<[Vec2; 2]>; 2],
    /// The range over which sections are solved: [t0, t1], at a tangent end up to the last section before it.
    solved: [f64; 2],
}

impl<'b> Tips<'b> {
    /// The tips of the blend `definition`, whose sections `opened` solves without a limit ([`solved_definition`]).
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] where the first section, or one narrow enough before a tip, is not found.
    fn of(definition: &BlendDefinition, opened: &'b BlendBuild) -> Result<Tips<'b>, BlendSurfaceError> {
        let build = Build::of(opened);
        let touches = touches(definition);
        let first = build.first().map_err(super::unsolved(build.start_parameter()))?;
        let mut solved = [definition.t0(), definition.t1()];
        for (at, _) in solved.iter_mut().zip(&touches).filter(|(_, touch)| touch.is_some()) {
            *at = build.last_open_section(&first, *at).map_err(failed(*at))?.u;
        }
        Ok(Tips { build, touches, solved })
    }

    /// `strip`, whose sections were solved over the range of these tips, closed in a pole at every one of them, with the
    /// contact of the closing rows proven on the supports of `definition`.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] with those of [`CurvatureStrip::closed_at`] and
    /// [`GeometricAlgorithmsCurvatureStrip::verified_spring`].
    fn close(
        &self,
        definition: &BlendDefinition,
        mut strip: CurvatureStrip,
    ) -> Result<CurvatureStrip, BlendSurfaceError> {
        let ends = [definition.t0(), definition.t1()];
        for (end, touch) in self.touches.iter().enumerate() {
            let Some(places) = touch else { continue };
            let tip = self
                .build
                .tip(ends[end], *places, &strip, end)
                .map_err(super::unsolved(ends[end]))?;
            strip = strip.closed_at(end, tip).map_err(failed(ends[end]))?;
        }
        for row in strip.closing_rows().into_iter().flatten() {
            for side in [SupportSide::Left, SupportSide::Right] {
                strip.verified_spring(definition, side, row)?;
            }
        }
        Ok(strip)
    }
}

/// The failure `why` of a strip at the place `at`.
fn failed(at: f64) -> impl Fn(SectionRejection) -> BlendSurfaceError {
    move |why| BlendSurfaceError::NoSection(SectionStop::unresolved(at, why))
}

/// The curvature strip of `definition` over its whole range, with the share `shape` of its transitions: the fit of its
/// cross sections ([`GeometricAlgorithmsBlendBuild::fitted_curvature_strips`]), closed in a pole at every end where the
/// supports become tangent.
///
/// # Preconditions
/// A ball of a radius between two Surfaces, guided by the Edge, in the frames of the solver.
///
/// # Errors
/// [`BlendSurfaceError::NoSection`] with the reason: at a tangent end also where no section narrow enough is found, the
/// chord does not vanish to the first or second order there, or the springs of the last row are not proven on the
/// supports.
///
/// # Cost
/// The fit; per tangent end some tens of solved sections, one row of controls and the contact proofs of that row.
pub(super) fn curvature_strip(
    definition: &BlendDefinition,
    continuation: Option<Arc<dyn Continuation>>,
    shape: f64,
) -> Result<FittedCurvatureStrip, BlendSurfaceError> {
    let fitted = |definition: BlendDefinition, continuation| -> Result<FittedCurvatureStrip, BlendSurfaceError> {
        let at = definition.t0();
        Ok(BlendBuild::new(definition, continuation)?
            .fitted_curvature_strips(shape, &[])
            .map_err(failed(at))?
            .pop()
            .expect("a single interval gives one curvature strip"))
    };
    if !runs_into_a_tip(definition) {
        return fitted(definition.clone(), continuation);
    }
    let opened = BlendBuild::new(solved_definition(definition, None), continuation.clone())?;
    let tips = Tips::of(definition, &opened)?;
    let core = solved_definition(definition, Some(tips.solved.into()));
    let fit = fitted(core, continuation)?;
    Ok(FittedCurvatureStrip {
        strip: tips.close(definition, fit.strip)?,
        ..fit
    })
}

/// The band of the conic `definition`, which has an end where its supports become tangent, over its range and at its
/// other end up to `window` where that reaches further: the blend surface of its solved sections as a strip
/// ([`CurvatureStrip::of_conic`]), closed in a pole at every such end.
///
/// # Preconditions
/// A ball of a radius with a conic of a constant ρ between two Surfaces, guided by the Edge, in the frames of the
/// solver, with a tangent end ([`runs_into_a_tip`]).
///
/// # Errors
/// As for [`curvature_strip`], and where the centres of the balls at the nodes of the blend surface do not give their
/// path between them.
///
/// # Cost
/// The blend surface, two solved sections per piece of its fit, and the closing rows as for [`curvature_strip`].
pub(super) fn conic_band(
    definition: &BlendDefinition,
    continuation: Option<Arc<dyn Continuation>>,
    window: [f64; 2],
) -> Result<Blended, BlendSurfaceError> {
    let opened = BlendBuild::new(solved_definition(definition, None), continuation.clone())?;
    let tips = Tips::of(definition, &opened)?;
    let core = solved_definition(definition, Some(tips.solved.into()));
    let surface = super::defined(core, continuation)?;
    let [lo, hi] = [0, 1].map(|end| match tips.touches[end] {
        Some(_) => tips.solved[end],
        None => window[end],
    });
    let surface = surface.extended(lo, hi);
    let first = surface.section_at(tips.solved[0])?;
    let SectionProfile::Conic { weight, .. } = surface.profile() else {
        unreachable!("the blend surface of a conic has the profile of one")
    };
    let arc = ConicArc::of_ball_weighted(first.ball, first.centre - first.x, first.centre + first.x, weight)
        .expect("a solved section of a conic has its apex");
    let centres = ball_path(&surface)?;
    let strip = CurvatureStrip::of_conic(&surface, centres).map_err(failed(definition.t0()))?;
    let strip = tips.close(definition, strip)?;
    Blended::with_conic(definition.clone(), strip, arc).map_err(super::unsolved(definition.t0()))
}

/// The path of the centre of the ball over the data of `surface`, on the nodes of its fit.
///
/// # Errors
/// [`BlendSurfaceError::NoSection`] where a section is not solved, and with [`SectionRejection::Fit`] over the span at
/// whose middle the path lies further than [`FIT_ACCURACY`] from the centre there.
///
/// # Cost
/// Two solved sections per span.
fn ball_path(surface: &BlendSurface) -> Result<Pieces<Vec3>, BlendSurfaceError> {
    let build = Build::of_surface(surface);
    let ball = |u: f64| super::solution_at(surface, &build, u).map(|s| [s.ball, s.ball_rate]);
    let mut nodes: Vec<f64> = Vec::new();
    for chunk in surface.data().chunks() {
        // Consecutive chunks share the node between them.
        nodes.pop();
        nodes.extend_from_slice(chunk.spline().breaks());
    }
    let known = nodes.iter().map(|&u| ball(u)).collect::<Result<Vec<_>, _>>()?;
    let path = SectionFit::interpolate(&nodes, None, [None; 2], |i| Ok(known[i])).map_err(failed(nodes[0]))?;
    let path = Pieces::from_bezier(nodes, &path);
    for span in path.breaks().windows(2) {
        let at = Range::new(span[0], span[1]).middle();
        let deviation = path.eval(at).dist(ball(at)?[0]);
        if !within(deviation) {
            return Err(failed(at)(SectionRejection::Fit {
                interval: (span[0], span[1]),
                error: SolveError::NotConverged,
                deviation: Some(deviation),
            }));
        }
    }
    Ok(path)
}

impl<'s> Build<'s> {
    /// The last section solved before the end `tip` of the Edge, at which the supports become tangent: one whose
    /// contact points lie between [`MIN_CHORD_WIDTH`] and [`LAST_CHORD_SPREAD`] times that apart, found by bisection
    /// between the section `first` and the end. The chord grows from the end; a place where no section is solved counts
    /// as beyond the last one.
    ///
    /// # Errors
    /// [`SectionRejection::Fit`] between the last two places tried, with [`SolveError::NotConverged`], where the
    /// bisection ends at the resolution of the parameters without such a section, or `first` is narrower itself.
    ///
    /// # Cost
    /// A march per halving, some ten to thirty.
    fn last_open_section(&self, first: &SectionSolution, tip: f64) -> Result<SectionSolution, SectionRejection> {
        let width = |s: &SectionSolution| {
            let against = |bound: f64| {
                compare_exact(
                    s.contacts[0].dist(s.contacts[1]),
                    bound,
                    "a bound of the zone of the last section, either side of which serves",
                )
            };
            match (against(MIN_CHORD_WIDTH), against(LAST_CHORD_SPREAD * MIN_CHORD_WIDTH)) {
                (Ordering::Less, _) => Ordering::Less,
                (_, Ordering::Greater) => Ordering::Greater,
                _ => Ordering::Equal,
            }
        };
        let (mut open, mut beyond) = (*first, tip);
        let failed = |open: f64, beyond: f64| SectionRejection::Fit {
            interval: Range::spanning(open, beyond).ends(),
            error: SolveError::NotConverged,
            deviation: None,
        };
        match width(first) {
            Ordering::Greater => {}
            Ordering::Equal => return Ok(*first),
            Ordering::Less => return Err(failed(first.u, tip)),
        }
        while let Some(at) = Range::spanning(open.u, beyond).resolved_middle() {
            match self.march(&open, at) {
                Ok(s) => match width(&s) {
                    Ordering::Greater => open = s,
                    Ordering::Equal => return Ok(s),
                    Ordering::Less => beyond = at,
                },
                Err(_) => beyond = at,
            }
        }
        Err(failed(open.u, beyond))
    }

    /// The point where the supports touch at the end `u`, at `places` on them, as `strip` closes in it at its
    /// end `end`: its places next to those of the springs there on periodic supports, and the centre of the ball.
    ///
    /// # Errors
    /// [`SolveError::Singular`] where a support has no normal at the point; that of the radius of the ball.
    fn tip(&self, u: f64, places: [Vec2; 2], strip: &CurvatureStrip, end: usize) -> Result<StripTip<'s>, SolveError> {
        let last = strip.boundary(end);
        let places = [0, 1].map(|i| self.support_unrolled(i, places[i], last.images[i][0]));
        let at = self
            .support_point(0, places[0].x, places[0].y)
            .ok_or(SolveError::Singular)?;
        let definition: &'s BlendDefinition = self.definition;
        Ok(StripTip {
            u,
            supports: [definition.left().surface(), definition.right().surface()],
            places,
            centre: at.point + at.normal * (self.sigma(0) * self.radius(u)?[0]),
        })
    }
}
