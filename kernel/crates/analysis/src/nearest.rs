//! The nearest point of a set of Faces to a point, with the normal of the Face there: what a tool that pulls points
//! onto Faces asks of the model.
//!
//! The point becomes a probe vertex in a clone of the world (O(1)), and the certified distance
//! ([`crate::AnalysisWorld::distance`]) measures it to every Face. The nearest point is single only where the search
//! reached its target for every Face and the Faces that tie within it have the same foot: otherwise there is no answer
//! (a point on the axis of a cylinder has a whole circle of nearest points).

use pm_geometric_algorithms::prelude::*;
use pm_numerics::{Comparison, Vec3, compare_with_tolerance};
use pm_oriented_geometry::prelude::*;
use pm_topology::{FaceId, World};

use crate::distance::{Element, distance};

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
    // The best Face so far: its distance, the target the search of that distance reached, its foot and the Face.
    let mut best: Option<(f64, f64, Vec3, FaceId)> = None;
    for &face in faces {
        let measured = distance(&probed, Element::Vertex(probe), Element::Face(face));
        if !measured.is_certified() {
            return None;
        }
        let foot = measured.feet[1];
        match best {
            None => best = Some((measured.distance, measured.target, foot, face)),
            Some((held, target, held_foot, _)) => {
                // Two measurements: the sum of their targets.
                let tolerance = target + measured.target;
                match compare_with_tolerance(measured.distance, held, tolerance) {
                    Comparison::Less => best = Some((measured.distance, measured.target, foot, face)),
                    Comparison::Greater => {}
                    // Equally near: a single nearest point only if the feet are the same place.
                    Comparison::Within => {
                        if !foot.coincides(held_foot, tolerance) {
                            return None;
                        }
                    }
                }
            }
        }
    }
    let (found, _, foot, face) = best?;
    let face = probed.face(face);
    let (uv, _) = face.surface().project(foot, face.uv_box());
    Some(NearestPoint {
        point: face.point(uv),
        normal: face.normal(uv),
        distance: found,
    })
}
