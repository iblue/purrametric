//! The nearest point of a set of Faces to a point, with the normal of the Face there: what a tool that pulls points
//! onto Faces asks of the model.
//!
//! The point becomes a probe vertex in a clone of the world (O(1)), and the certified distance
//! ([`crate::AnalysisWorld::distance`]) measures it to every Face. The nearest point is single only where the search
//! reached its target for the nearest Face and every other Face lies beyond what its search proved or has the same
//! foot: otherwise there is no answer (a point on the axis of a cylinder has a whole circle of nearest points on the
//! mantle).

use pm_geometric_algorithms::prelude::*;
use std::cmp::Ordering;

use pm_numerics::{Comparison, Vec3, compare_exact, compare_with_tolerance};
use pm_oriented_geometry::prelude::*;
use pm_topology::{FaceId, World};

use crate::distance::{Distance, Element, distance};

/// The nearest point of Faces to a point.
///
/// Invariant: `normal` is a unit vector, the normal of the Face at `point`, out of its material; `distance` is the
/// distance from the probed point to `point`. Established by [`crate::AnalysisWorld::nearest_on_faces`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NearestPoint {
    /// The point of the Faces nearest to the probed point.
    pub point: Vec3,
    /// The unit normal of the Face at `point`.
    pub normal: Vec3,
    /// The distance of the probed point to `point`.
    pub distance: f64,
}

/// The nearest point of `faces` to `point`: see [`crate::AnalysisWorld::nearest_on_faces`].
pub(crate) fn nearest_on_faces(world: &World, point: Vec3, faces: &[FaceId]) -> Option<NearestPoint> {
    let mut probed = world.clone();
    let probe = probed.add_vertex(point, None, None);
    let measured: Vec<(FaceId, Distance)> = faces
        .iter()
        .map(|&face| (face, distance(&probed, Element::Vertex(probe), Element::Face(face))))
        .collect();
    // The Face the smallest distance was found for.
    let (face, best) =
        measured
            .iter()
            .copied()
            .fold(None, |best: Option<(FaceId, Distance)>, (face, found)| match best {
                Some((_, held))
                    if compare_exact(
                        found.distance,
                        held.distance,
                        "the smallest of the distances found, a tie keeps the first",
                    ) != Ordering::Less =>
                {
                    best
                }
                _ => Some((face, found)),
            })?;
    if !best.is_certified() {
        return None;
    }
    // Every other Face either lies beyond what its search proved (its lower bound exceeds the best distance by the sum
    // of the targets), or is certified and has the same foot; otherwise the nearest point is not single.
    for &(other, found) in &measured {
        let tolerance = best.target + found.target;
        match compare_with_tolerance(found.lower, best.distance, tolerance) {
            Comparison::Greater => continue,
            Comparison::Less | Comparison::Within => {}
        }
        if other != face && !(found.is_certified() && found.feet[1].coincides(best.feet[1], tolerance)) {
            return None;
        }
    }
    let foot = best.feet[1];
    let found = best.distance;
    let face = probed.face(face);
    let (uv, _) = face.surface().project(foot, face.uv_box());
    Some(NearestPoint {
        point: face.point(uv),
        normal: face.normal(uv),
        distance: found,
    })
}
