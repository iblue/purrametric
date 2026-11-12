//! The planar sheet of a profile: loops of pieces of curves with their corners, as the boundary of a region of a
//! sketch delivers them.

use std::cmp::Ordering;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Plane, Surface};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, Vec3, compare_exact, same_parameter};
use pm_topology::{BodyId, BodyKind, Direction, Facing, LaneSpec, LoopSpec, VertexId, World};
use pm_trace::{Module, Span, Trace};

/// A piece of the boundary of a profile: a range of a curve in the plane, run in a direction.
///
/// Invariant: t0 < t1. Established by the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct ProfileSegment {
    /// The curve, in the plane of the profile.
    pub curve: Curve,
    /// Start of the range of the curve.
    pub t0: f64,
    /// End of the range of the curve.
    pub t1: f64,
    /// `Along`: the loop runs through the curve from t0 to t1; `Against`: the other way.
    pub direction: Direction,
    /// The name of the edge, e.g. the name of the entity of the sketch.
    pub name: Name,
}

/// A closed boundary of a profile.
///
/// Invariant: as many corners as segments, or one segment on a closed curve without corners. Established by the
/// caller.
#[derive(Clone, Debug, PartialEq)]
pub struct ProfileLoop {
    /// The segments in the direction of travel: the region lies left, seen from the side of the normal of the plane.
    pub segments: Vec<ProfileSegment>,
    /// `corners[i]` is the point at the start of `segments[i]` in the direction of travel. Empty for a loop of one
    /// segment on a closed curve (a ring edge).
    pub corners: Vec<Vec3>,
}

/// Why a profile cannot become a sheet.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ProfileError {
    /// The end or the start of a segment lies farther than the linear resolution from its corner.
    GapAtCorner {
        /// The index of the loop.
        r#loop: usize,
        /// The index of the corner in the loop.
        corner: usize,
    },
}

/// The ends of a segment in its direction of travel.
fn ends(s: &ProfileSegment) -> (Vec3, Vec3) {
    s.direction.ordered(s.curve.eval(s.t0), s.curve.eval(s.t1))
}

/// Checks that the corners match the ends of the segments and that a loop without corners is one closed segment.
fn check(loops: &[ProfileLoop]) -> Result<(), ProfileError> {
    for (l, lp) in loops.iter().enumerate() {
        let n = lp.segments.len();
        assert!(n > 0, "a profile loop has segments");
        if lp.corners.is_empty() {
            let s = &lp.segments[0];
            assert!(
                n == 1 && s.curve.period().is_some_and(|p| same_parameter(s.t1 - s.t0, p)),
                "a profile loop without corners is one segment over a whole period"
            );
            continue;
        }
        assert_eq!(lp.corners.len(), n, "a profile loop has a corner per segment");
        for (i, s) in lp.segments.iter().enumerate() {
            assert!(
                compare_exact(s.t0, s.t1, "the ends of a segment as given, checked as given") == Ordering::Less,
                "a segment runs over t0 < t1, got [{}, {}]",
                s.t0,
                s.t1
            );
            let (start, end) = ends(s);
            if !start.coincides(lp.corners[i], LINEAR_RESOLUTION) {
                return Err(ProfileError::GapAtCorner { r#loop: l, corner: i });
            }
            let next = (i + 1) % n;
            if !end.coincides(lp.corners[next], LINEAR_RESOLUTION) {
                return Err(ProfileError::GapAtCorner {
                    r#loop: l,
                    corner: next,
                });
            }
        }
    }
    Ok(())
}

/// See [`crate::OperationsWorld::planar_sheet`].
pub(crate) fn planar_sheet(
    world: &mut World,
    plane: Plane,
    loops: &[ProfileLoop],
    face: Name,
    body: Name,
) -> Result<BodyId, ProfileError> {
    Trace::span(Span::PlanarSheet, Module::Operations, || {
        check(loops)?;
        let sheet = world.add_body(BodyKind::Sheet, body);
        let shell = world.add_shell(sheet);
        let mut specs = Vec::with_capacity(loops.len());
        for lp in loops {
            let corners: Vec<VertexId> = lp.corners.iter().map(|&p| world.add_vertex(p, None, None)).collect();
            let n = lp.segments.len();
            let lanes = lp
                .segments
                .iter()
                .enumerate()
                .map(|(i, s)| {
                    let (start, end) = if corners.is_empty() {
                        (None, None)
                    } else {
                        s.direction.ordered(Some(corners[i]), Some(corners[(i + 1) % n]))
                    };
                    // The curve in the plane lies as far from the segment as its points move onto the plane: the
                    // tolerance of the edge (at least the linear resolution).
                    let (pcurve, shift) = s.curve.on_plane(&plane, s.t0, s.t1);
                    let tol = Some(shift);
                    let edge = world.add_edge(s.curve.clone(), s.t0, s.t1, start, end, tol, Some(s.name.clone()));
                    LaneSpec {
                        edge,
                        direction: s.direction,
                        pcurve,
                    }
                })
                .collect();
            specs.push(LoopSpec { lanes });
        }
        world.add_face(shell, Surface::Plane(plane), Facing::Outward, face, None, specs);
        Ok(sheet)
    })
}
