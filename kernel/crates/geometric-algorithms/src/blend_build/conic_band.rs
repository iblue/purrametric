//! The band of a conic that runs out where its supports become tangent.
//!
//! The supports open with an angle θ that vanishes there, and the cross section between the contact points of a ball of
//! radius R has the chord w ≈ R · θ. Every section shrinks with its chord; only a circle keeps its curvature on the
//! way, so that its Surface goes on through the end. The band of a conic closes in the point where the supports touch,
//! as a curvature-continuous one does: its sections are solved up to one thin enough for a closing row
//! ([`Build::thin_section`]), and that row, with a pole, is the rest ([`Build::closed_strip`]). The contacts of a ball do
//! not depend on the curve between them, so both find the same last section.

use std::sync::Arc;

use pm_geometry::{
    BlendBuild, BlendDefinition, BlendSurface, BlendSurfaceError, Blended, ConicArc, Continuation, CurvatureStrip,
    Pieces, RunOutEnd, SectionFit, SectionProfile, SectionRejection, SectionStop,
};
use pm_numerics::{Range, SolveError, Vec3};

use super::longitudinal::within;
use super::{Build, GeometricAlgorithmsBlendSurface};

/// How often the spans of the fit are halved at most until the path of the ball meets [`pm_numerics::FIT_ACCURACY`]
/// between its nodes. The error of a quintic falls with the sixth power of its span, by 64 per halving, so that four
/// take it down by 1.7e7: a path that still misses then has a jump or noise, which no further node removes.
const PATH_HALVINGS: usize = 4;

/// The failure `why` of a strip at the place `at`.
fn failed(at: f64) -> impl Fn(SectionRejection) -> BlendSurfaceError {
    move |why| BlendSurfaceError::NoSection(SectionStop::unresolved(at, why))
}

/// The band of the conic `definition`, which has an end where its supports become tangent, over its range and at its
/// other end up to `window` where that reaches further: the blend surface of its solved sections as a strip
/// ([`CurvatureStrip::of_conic`]), closed in a pole at every such end.
///
/// # Preconditions
/// A ball of a radius with a conic of a constant ρ between two Surfaces, guided by the Edge, in the frames of the
/// solver, with a tangent end.
///
/// # Errors
/// [`BlendSurfaceError::Unsupported`], before any section is solved, for an end whose sections are to be modelled
/// ([`RunOutEnd::Modelled`]): the sections of the band are solved from both supports, which do not tell them there; and
/// for a radius that varies, whose course runs over the whole range and not over the part up to the last solved section.
/// [`BlendSurfaceError::NoSection`] with the reason where no section thin enough is found ([`Build::thin_section`]), the
/// closing row is not proven to lie at the supports ([`Build::closed_strip`]), or the centres of the balls at the nodes
/// of the blend surface do not give their path between them.
///
/// # Cost
/// The blend surface, two solved sections per piece of its fit, and per tangent end some tens of solved sections and
/// the proof of one row.
pub(super) fn conic_band(
    definition: &BlendDefinition,
    continuation: Option<Arc<dyn Continuation>>,
    window: [f64; 2],
) -> Result<Blended, BlendSurfaceError> {
    let modelled = |end: &Option<RunOutEnd>| matches!(end, Some(RunOutEnd::Modelled(_)));
    if definition.run_out_ends().iter().any(modelled) || !definition.section().is_constant() {
        return Err(BlendSurfaceError::Unsupported);
    }
    let ends = [definition.t0(), definition.t1()];
    let build = super::with_run_outs(BlendBuild::new(definition.with_arc(), continuation.clone())?)?;
    let sections = Build::of(&build);
    let mut closings = [None; 2];
    for (closing, limit) in closings.iter_mut().zip(build.data().run_outs()) {
        let Some(limit) = limit else { continue };
        let at = |last| Ok((last, sections.touch(limit, &last)?));
        *closing = Some(
            sections
                .thin_section(limit)
                .and_then(at)
                .map_err(failed(limit.solution.u))?,
        );
    }
    let solved = [0, 1].map(|end| closings[end].map_or(ends[end], |(last, _)| last.u));
    let surface = super::defined(definition.opened_within(solved.into()), continuation)?;
    let [lo, hi] = [0, 1].map(|end| closings[end].map_or(window[end], |(last, _)| last.u));
    let surface = surface.extended(lo, hi);
    let mut strip = CurvatureStrip::of_conic(&surface, ball_path(&surface)?).map_err(failed(ends[0]))?;
    let first = surface.section_at(strip.prescribed().lo())?;
    let SectionProfile::Conic { weight, .. } = surface.profile() else {
        unreachable!("the blend surface of a conic has the profile of one")
    };
    let arc = ConicArc::of_ball_weighted(first.ball, first.centre - first.x, first.centre + first.x, weight)
        .expect("a solved section of a conic has its apex");
    for (end, closing) in closings.iter().enumerate() {
        if let Some((_, touch)) = closing {
            strip = sections.closed_strip(&strip, end, touch).map_err(failed(ends[end]))?;
        }
    }
    Blended::with_conic(definition.clone(), strip, arc).map_err(super::unsolved(ends[0]))
}

/// The nodes of the fit of `surface` along u, ascending.
///
/// # Cost
/// O(nodes), one allocation.
pub(super) fn nodes_of(surface: &BlendSurface) -> Vec<f64> {
    let mut nodes: Vec<f64> = Vec::new();
    for chunk in surface.data().chunks() {
        // Consecutive chunks share the node between them.
        nodes.pop();
        nodes.extend_from_slice(chunk.spline().breaks());
    }
    nodes
}

/// The path of the centre of the ball over the data of `surface`: interpolated on the nodes of its fit, and on the
/// middle of every span in which it lies further than [`pm_numerics::FIT_ACCURACY`] from the centre there, up to
/// [`PATH_HALVINGS`] times. The fit is one of the section, whose centre is not among its values.
///
/// # Errors
/// [`BlendSurfaceError::NoSection`] where a section is not solved, and with [`SectionRejection::Fit`] over the first
/// span that still misses after the last halving.
///
/// # Cost
/// Two solved sections per span of the path, and an interpolation per halving.
fn ball_path(surface: &BlendSurface) -> Result<Pieces<Vec3>, BlendSurfaceError> {
    let build = Build::of_surface(surface);
    let ball = |u: f64| super::solution_at(surface, &build, u).map(|s| (u, [s.ball, s.ball_rate]));
    let mut known = nodes_of(surface).into_iter().map(ball).collect::<Result<Vec<_>, _>>()?;
    let mut halvings = 0;
    loop {
        let nodes: Vec<f64> = known.iter().map(|&(u, _)| u).collect();
        let path = SectionFit::interpolate(&nodes, None, [None; 2], |i| Ok(known[i].1)).map_err(failed(nodes[0]))?;
        let path = Pieces::from_bezier(nodes, &path);
        let mut refined = Vec::with_capacity(2 * known.len());
        for span in known.windows(2) {
            refined.push(span[0]);
            let interval = Range::new(span[0].0, span[1].0);
            let middle = ball(interval.middle())?;
            let deviation = path.eval(middle.0).dist(middle.1[0]);
            if within(deviation) {
                continue;
            }
            if halvings == PATH_HALVINGS {
                return Err(failed(middle.0)(SectionRejection::Fit {
                    interval: interval.ends(),
                    error: SolveError::NotConverged,
                    deviation: Some(deviation),
                }));
            }
            refined.push(middle);
        }
        refined.push(known[known.len() - 1]);
        if refined.len() == known.len() {
            return Ok(path);
        }
        known = refined;
        halvings += 1;
    }
}
