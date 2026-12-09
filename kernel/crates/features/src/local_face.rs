//! What the features of the local operation on solids share (Move Face, Draft, Hollow, through
//! [`pm_operations::OperationsWorld::offset_solid`]): the solids of the faces chosen, each of which has to be a solid,
//! and the failure of the operation as the failure of the feature.

use pm_naming::Name;
use pm_operations::SolidOffsetError;
use pm_topology::{BodyId, BodyKind, FaceId, World};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::offset_surface::skin_objects;

/// The solids `solids` with those of the faces `faces` of `world` added, each once, in the order of their names.
///
/// # Errors
/// [`ParameterError::NotSolid`] with the first body in that order that is not a solid.
///
/// # Cost
/// O(faces · solids), the solids being few.
pub(crate) fn solids_of(
    world: &World,
    mut solids: Vec<(Name, BodyId)>,
    faces: &[FaceId],
) -> Result<Vec<(Name, BodyId)>, FeatureError> {
    for &face in faces {
        let body = world.face(face).body();
        if !solids.iter().any(|(_, b)| *b == body.id()) {
            solids.push((body.name().clone(), body.id()));
        }
    }
    solids.sort();
    if let Some((name, _)) = solids
        .iter()
        .find(|(_, body)| world.body(*body).kind() != BodyKind::Solid)
    {
        return Err(FeatureError::Parameter(ParameterError::NotSolid { body: name.clone() }));
    }
    Ok(solids)
}

/// The failure of a feature whose local operation fails with `error` ([`OperationKind::OffsetSolid`]), in `world`, the
/// state it ran on, which the failure left unchanged: the error of the skin with the face, the edge or the vertex it
/// names; that of a boolean between pieces of the solid with none, since those pieces are gone again.
pub(crate) fn offset_failure(world: &World, error: SolidOffsetError) -> FeatureError {
    let (error, objects) = match error {
        SolidOffsetError::Skin(error) => (OperationError::Skin(error), skin_objects(world, error)),
        SolidOffsetError::Boolean(error) => (OperationError::Boolean(Box::new(error)), Vec::new()),
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::OffsetSolid,
        error,
        objects,
        position: None,
    })
}
