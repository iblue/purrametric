//! Faces of a solid moved by a similarity and offset along their normals ([`crate::OperationsWorld::move_faces`]):
//! every face chosen is replaced by the image of its surface under the similarity, taken as a set
//! ([`Surface::set_image`](pm_geometry::Surface::set_image)), at a distance along its normal, and every other face
//! stays: the local operation ([`crate::OperationsWorld::local_operation`]) with those images decides every edge and
//! vertex and the faces that grow, shrink or vanish around them, and builds the blends beside the moved faces again.
//! A face moves by what the similarity does to its surface: where the similarity slides the surface along itself (a
//! shift in a plane, a turn of a cylinder about its axis) the face stays where it is. A face chosen that is a blend
//! built for an edge gets no image: the local operation takes it out and builds it again. One that records a reading
//! of its shape ([`crate::local::is_reading`]) moves as the face it is.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_face_algorithms::prelude::*;
use pm_geometry::SurfaceEval;
use pm_naming::Name;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Transform, classify, compare_exact};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, FaceId, World};

use crate::OperationsWorld;
use crate::local::{LocalOperationError, binds};
use crate::patch::Partition;
use crate::skin::{FaceImage, SkinCell};

/// Why faces of a solid are not moved.
#[derive(Clone, Debug, PartialEq)]
pub enum MoveFacesError {
    /// The surface of the face has no image under the motion with its parameters
    /// ([`Surface::set_image`](pm_geometry::Surface::set_image)).
    NoImage(FaceId),
    /// The local operation with the moved faces fails.
    Offset(LocalOperationError),
}

/// See [`crate::OperationsWorld::move_faces`].
pub(crate) fn move_faces(
    world: &mut World,
    body: BodyId,
    faces: &[FaceId],
    motion: &Transform,
    distance: f64,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> Result<Option<Vec<BodyId>>, MoveFacesError> {
    assert!(
        distance.is_finite(),
        "a face is offset by a finite distance, got {distance}"
    );
    let offset = compare_exact(distance, 0.0, "a distance as given: exactly zero offsets nothing") != Ordering::Equal;
    let mut images: BTreeMap<FaceId, FaceImage> = BTreeMap::new();
    let mut blends = false;
    for &id in faces {
        let face = world.face(id);
        assert!(face.body().id() == body, "the faces of a motion lie on its solid");
        if binds(face) {
            blends = true;
            continue;
        }
        let image = face
            .surface()
            .set_image(motion, face.inner_point())
            .ok_or(MoveFacesError::NoImage(id))?;
        let stays = match classify(image.reach(&face.space_box().corners()), LINEAR_RESOLUTION) {
            Comparison::Within => true,
            Comparison::Greater => false,
            Comparison::Less => unreachable!("a reach is a sum of distances, never below zero"),
        };
        match (stays, offset) {
            (true, false) => {}
            (true, true) => {
                images.insert(id, FaceImage::offset(distance));
            }
            (false, _) => {
                images.insert(id, FaceImage::moved(image.surface).at_distance(distance));
            }
        }
    }
    if images.is_empty() && !blends {
        return Ok(None);
    }
    let chosen: Vec<FaceId> = faces
        .iter()
        .copied()
        .filter(|id| images.contains_key(id) || binds(world.face(*id)))
        .collect();
    // At a smooth join two Surfaces have a common tangent plane. Sliding their parameters
    // independently can separate the two images of the Edge even though the Surfaces still touch.
    // Carry both sides by the same rigid motion when both Faces actually move.
    if motion.is_rigid() && images.len() > 1 {
        for &id in &chosen {
            let moves = |face: FaceId| images.get(&face).and_then(FaceImage::base).is_some();
            if !moves(id) {
                continue;
            }
            let face = world.face(id);
            if face.lanes().any(|lane| {
                lane.edge().is_smooth()
                    && lane.partner().is_some_and(|other| {
                        let adjacent = other.face().id();
                        adjacent != id && moves(adjacent)
                    })
            }) {
                let carried = FaceImage::moved(face.surface().transformed(motion));
                images.insert(id, carried.at_distance(distance));
            }
        }
    }
    let image = |face: FaceId| images.get(&face).cloned().unwrap_or_else(FaceImage::identity);
    world
        .local_operation(body, &chosen, image, &name)
        .or_else(|failure| {
            let single = faces.len() == 1;
            let turn = !offset && faces.len() == Partition::FACE_COUNT;
            if blends || !motion.is_rigid() || !(single || turn) {
                return Err(failure);
            }
            // Work on a named copy. A growing end may disappear into the wall it reaches.
            // A turning partition can leave its original walls. Its stationary top still bounds it.
            let mut work = World::new();
            let copy = work.copy_body_from(world, body);
            crate::solid_offset::name_copy(&mut work, &copy, &name);
            let result = if let [end] = faces {
                let (_, cap) = copy
                    .faces
                    .iter()
                    .find(|&&(old, _)| old == *end)
                    .expect("a copied solid includes its end");
                crate::sides::grow_end(&mut work, *cap, &image(*end))
            } else {
                let selected = copy
                    .faces
                    .iter()
                    .filter_map(|&(old, new)| faces.contains(&old).then_some(new))
                    .collect();
                Partition::of(&work, &selected).and_then(|p| p.moved(&mut work, motion))
            }
            .ok_or(failure)?;
            Ok(vec![world.copy_body_from(&work, result).body])
        })
        .map(Some)
        .map_err(MoveFacesError::Offset)
}
