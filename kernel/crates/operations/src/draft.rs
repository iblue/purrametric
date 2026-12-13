//! The draft of faces of a solid about a neutral plane ([`crate::OperationsWorld::draft_faces`]): every face chosen is
//! replaced by its drafted surface ([`GeometricAlgorithmsSurface::drafted`]), each point of it carried along its ruling
//! onto that surface, and every other face stays: the local operation ([`crate::OperationsWorld::local_operation`])
//! with those images decides every edge and vertex and the faces that grow, shrink or vanish around them, and builds
//! the blends beside the drafted faces again. A face chosen that is a blend built for an edge gets no drafted surface:
//! the local operation takes it out and builds it again. One that records a reading of its shape
//! ([`crate::local::is_reading`]) is drafted as the face it is.

use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Draft, DraftRefusal};
use pm_geometry::NormalSide;
use pm_naming::Name;
use pm_numerics::LINEAR_RESOLUTION;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, FaceId, Facing, World};

use crate::OperationsWorld;
use crate::local::{LocalOperationError, binds};
use crate::skin::{FaceImage, SkinCell};

/// Why faces of a solid have no draft.
#[derive(Clone, Debug, PartialEq)]
pub enum DraftError {
    /// The rulings of the face do not meet the neutral plane ([`DraftRefusal::NoNeutralCurve`]).
    NoNeutralCurve(FaceId),
    /// The surface of the face is outside the table of the draft ([`DraftRefusal::NotDraftable`]).
    NotDraftable(FaceId),
    /// The local operation with the drafted faces fails.
    Offset(LocalOperationError),
}

/// See [`crate::OperationsWorld::draft_faces`].
pub(crate) fn draft_faces(
    world: &mut World,
    body: BodyId,
    faces: &[FaceId],
    draft: &Draft,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> Result<Vec<BodyId>, DraftError> {
    let mut images: BTreeMap<FaceId, FaceImage> = BTreeMap::new();
    for &id in faces {
        let face = world.face(id);
        assert!(face.body().id() == body, "the faces of a draft lie on its solid");
        if binds(face) {
            continue;
        }
        let outside = match face.facing() {
            Facing::Outward => NormalSide::Positive,
            Facing::Inward => NormalSide::Negative,
        };
        let (surface, map) = face
            .surface()
            .drafted(face.uv_box(), draft, outside, LINEAR_RESOLUTION)
            .map_err(|refusal| match refusal {
                DraftRefusal::NoNeutralCurve => DraftError::NoNeutralCurve(id),
                DraftRefusal::NotDraftable => DraftError::NotDraftable(id),
            })?;
        images.insert(id, FaceImage::onto(surface, map));
    }
    let image = |face: FaceId| images[&face].clone();
    world
        .local_operation(body, faces, image, name)
        .map_err(DraftError::Offset)
}
