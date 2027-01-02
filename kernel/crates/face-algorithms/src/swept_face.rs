//! Whether a face touches or runs through itself ([`meets_itself`]), decided from what its surface is: a sweep surface
//! is the product of its profile with the path and meets itself where two of its sections do ([`SweptPath`]); what a
//! screw carries is known by one section across the axis ([`GeometricAlgorithmsSurface::screw_turns_meet`]), an offset
//! surface on such a sweep as well.

use pm_geometric_algorithms::{GeometricAlgorithmsSurface, IntersectionError, RunSections, SweptPath, SweptRun};
use pm_geometry::{CurveEval, Surface, SurfaceEval, SweepSurface};
use pm_numerics::{Box2, Comparison, Vec2, compare_parameters};
use pm_oriented_geometry::OrientedFaceRef;
use pm_topology::FaceRef;

use crate::face_face::tolerance;

/// Whether `face` touches or runs through itself within twice its tolerance, e.g. a tube whose wall has been moved out
/// until its turns overlap. The whole range of the face in its parameter plane is asked; a part of it that an inner
/// loop or an oblique end leaves out counts as well.
///
/// # Returns
/// False as well where the question is not asked: a face on a surface that is neither a sweep surface nor an offset
/// surface on a sweep by a screw, and those [`sections_meet`] and [`GeometricAlgorithmsSurface::screw_turns_meet`]
/// name.
///
/// # Errors
/// As for [`GeometricAlgorithmsSurface::screw_turns_meet`].
///
/// # Cost
/// O(1) where the question is not asked; that of [`GeometricAlgorithmsSurface::screw_turns_meet`] on a surface that a
/// screw carries, and that of [`sections_meet`] on any other sweep surface.
pub(crate) fn meets_itself(face: FaceRef<'_>) -> Result<bool, IntersectionError> {
    let surface = face.surface();
    let region = || {
        let range = face.uv_box();
        let (period_u, period_v) = surface.periods();
        let end = Vec2::new(
            one_turn(range.min.x, range.max.x, period_u),
            one_turn(range.min.y, range.max.y, period_v),
        );
        Box2::new(range.min, end)
    };
    match surface {
        Surface::Sweep(sweep) => {
            let (region, tol) = (region(), tolerance(face, face));
            let turns = surface.screw_turns_meet(region, tol)?;
            Ok(turns.unwrap_or_else(|| sections_meet(sweep, region, tol)))
        }
        Surface::Offset(_) => Ok(surface.screw_turns_meet(region(), tolerance(face, face))? == Some(true)),
        _ => Ok(false),
    }
}

/// Whether two sections of the sweep surface `sweep` over `region` touch or cross each other within `tol`.
///
/// # Returns
/// False as well where the sections say nothing: the profile lies in no plane, runs along the path, or does not move
/// through its plane to one side over the whole region ([`SweepSurface::runs_forward_over`]); the profile is moved
/// without turning ([`pm_geometry::SweepMotion::follows`]); or the region goes around a closed path more than once,
/// each time with another part of a profile.
///
/// # Cost
/// That of [`SweepSurface::runs_forward_over`] and of [`SweptPath::meeting`] for one run.
fn sections_meet(sweep: &SweepSurface, region: Box2, tol: f64) -> bool {
    let (v0, v1) = (region.min.y, region.max.y);
    let around = match sweep.spine().period().map(|period| compare_parameters(v1 - v0, period)) {
        None | Some(Comparison::Less) => false,
        Some(Comparison::Within) => true,
        Some(Comparison::Greater) => return false,
    };
    if !sweep.motion().follows() || !sweep.runs_forward_over(region) {
        return false;
    }
    let Some(normal) = sweep.forward_normal(region.min.x) else {
        return false;
    };
    let profile = vec![(sweep.profile().clone(), region.min.x, region.max.x)];
    let run = SweptRun::new(sweep.motion().clone(), profile, normal, (v0, v1), RunSections::Asked);
    // Around a closed path the run goes on into itself; an open one has no joint. A face has no caps.
    let joints = if around { vec![true] } else { Vec::new() };
    SweptPath::new(vec![run], joints, tol).meeting(|_, _, _| true).is_some()
}

/// Where a range from `from` to `to` ends once it is cut to `period`: the loops of a face around a surface may be laid
/// out a period apart.
fn one_turn(from: f64, to: f64, period: Option<f64>) -> f64 {
    match period.map(|period| from + period) {
        Some(end) if compare_parameters(end, to) == Comparison::Less => end,
        _ => to,
    }
}
