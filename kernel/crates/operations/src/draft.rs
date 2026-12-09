//! The draft of faces of a solid about a neutral plane ([`crate::OperationsWorld::draft_faces`]): every face chosen is
//! replaced by its drafted surface ([`GeometricAlgorithmsSurface::drafted`]), each point of it carried along its ruling
//! onto that surface, and every other face stays: the local operation ([`crate::OperationsWorld::offset_solid`]) with
//! those images decides every edge and vertex and the faces that grow, shrink or vanish around them.

use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Draft, DraftRefusal};
use pm_geometry::NormalSide;
use pm_naming::Name;
use pm_numerics::LINEAR_RESOLUTION;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, FaceId, Facing, World};

use crate::OperationsWorld;
use crate::skin::{FaceImage, SkinCell};
use crate::solid_offset::SolidOffsetError;

/// Why faces of a solid have no draft.
#[derive(Clone, Debug, PartialEq)]
pub enum DraftError {
    /// The rulings of the face do not meet the neutral plane ([`DraftRefusal::NoNeutralCurve`]).
    NoNeutralCurve(FaceId),
    /// The surface of the face is outside the table of the draft ([`DraftRefusal::NotDraftable`]).
    NotDraftable(FaceId),
    /// The local operation with the drafted faces fails.
    Offset(SolidOffsetError),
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
    let image = |face: FaceId| images.get(&face).cloned().unwrap_or_else(FaceImage::identity);
    world.offset_solid(body, image, name).map_err(DraftError::Offset)
}
