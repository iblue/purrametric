//! What the features of the local operation on solids share (Move Face and Draft through
//! [`pm_operations::OperationsWorld::local_operation`], Hollow through
//! [`pm_operations::OperationsWorld::offset_solid`]): the solids of the faces chosen, each of which has to be a solid,
//! and the failure of the operation as the failure of the feature.

use pm_naming::Name;
use pm_operations::{LocalOperationError, RebuildError, SolidOffsetError};
use pm_topology::{BodyId, BodyKind, FaceId, World};

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::offset_surface::{skin_face_name, skin_objects};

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
/// names; that of an uneven wall with the face or the edge it lies over; that of a boolean between pieces of the solid
/// with none, since those pieces are gone again.
pub(crate) fn offset_failure(world: &World, error: SolidOffsetError) -> FeatureError {
    let objects = match error {
        SolidOffsetError::Skin(error) => skin_objects(world, error),
        SolidOffsetError::UnevenWall(over) => skin_face_name(world, over).into_iter().collect(),
        SolidOffsetError::Boolean(_) => Vec::new(),
    };
    offset_failure_at(error, objects)
}

/// The failure of a feature whose local operation fails with `error` ([`OperationKind::OffsetSolid`]) at the objects
/// named `objects`.
fn offset_failure_at(error: SolidOffsetError, objects: Vec<Name>) -> FeatureError {
    let error = match error {
        SolidOffsetError::Skin(error) => OperationError::Skin(error),
        SolidOffsetError::UnevenWall(over) => OperationError::UnevenWall(over),
        SolidOffsetError::Boolean(error) => OperationError::Boolean(Box::new(error)),
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::OffsetSolid,
        error,
        objects,
        position: None,
    })
}

/// The failure of a feature whose local operation with the blends built again
/// ([`pm_operations::OperationsWorld::local_operation`]) fails with `error`, in `world`, the state it ran on, which the
/// failure left unchanged, for the faces `faces` chosen on the solid: [`ParameterError::OnlyBlends`] with those faces
/// where every one is a blend; the failure of the offset as [`offset_failure`] gives it, at the blends it lies under
/// where it names an object that exists only once they are taken out; a blend that is not built again ([`OperationError::Rebuild`]) with the names of the blends it names.
pub(crate) fn local_failure(world: &World, error: LocalOperationError, faces: &[FaceId]) -> FeatureError {
    let rebuild = match error {
        LocalOperationError::OnlyBlends => {
            let faces = faces.iter().map(|&face| world.face(face).name().clone()).collect();
            return FeatureError::Parameter(ParameterError::OnlyBlends { faces });
        }
        LocalOperationError::Offset(error) => return offset_failure(world, error),
        LocalOperationError::OffsetUnderBlends(blends, error) => {
            let objects = blends.iter().filter_map(|&face| world.face_name(face)).collect();
            return offset_failure_at(error, objects);
        }
        LocalOperationError::Rebuild(error) => error,
    };
    let objects = match &rebuild {
        RebuildError::InTheWay(face) => world.face_name(*face).into_iter().collect(),
        RebuildError::Fails(blends, _) => blends.iter().filter_map(|&face| world.face_name(face)).collect(),
    };
    FeatureError::Operation(OperationFailure {
        operation: OperationKind::OffsetSolid,
        error: OperationError::Rebuild(rebuild),
        objects,
        position: None,
    })
}
