//! Mirror: components are reflected at a plane, in place.

use pm_geometry::Plane;
use pm_numerics::Transform;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::CageFaceId;
use crate::ops::Outcome;
use crate::ops::flip::{faces_of_components, reverse_faces};
use crate::ops::support::{moved, require_faces};
use crate::source::GeometrySource;

/// The parameters of the tool Mirror: the components that the given faces belong to are reflected at a plane, in place.
///
/// The positions of their vertices are reflected and their faces are reversed, so that the faces face the side they
/// faced before: a box stays a box with its faces outward. Tags and numbers stay. Mirroring twice at the same plane
/// gives the cage back, up to the rounding of the two reflections.
///
/// # Under symmetry
///
/// Refused ([`SymmetryClass::Refused`](crate::SymmetryClass::Refused)) on a component that has a symmetry: it moves the
/// whole component in place, so the domain would leave its fundamental domain; it fails with
/// [`CageError::SymmetricComponent`](crate::CageError::SymmetricComponent). Clear the symmetry first.
#[derive(Clone, Debug, PartialEq)]
pub struct MirrorParameters {
    /// A face of each component to mirror; two faces of one component count once. At least one.
    pub faces: Vec<CageFaceId>,
    /// The plane of the mirror.
    pub plane: Plane,
}

/// Runs the tool Mirror. The faces of the mirrored components are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the faces and the plane.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the faces.
///
/// # Errors
/// [`CageError::TooFewElements`] for no face; [`CageError::PositionOutsideModel`] if a reflected vertex lies outside the
/// model space. A frozen vertex gets its position back from [`Cage::apply`](crate::Cage::apply).
///
/// # Cost
/// O(faces).
pub(crate) fn run(
    cage: &Cage,
    parameters: &MirrorParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_faces(cage, &parameters.faces);
    if parameters.faces.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let faces = faces_of_components(cage, &parameters.faces);
    let frame = parameters.plane.frame();
    let reflection = Transform::from_reflection(frame.origin(), frame.z());
    let elements = Elements {
        faces: faces.clone(),
        ..Elements::default()
    };
    let mut builder = CageBuilder::new(cage);
    for vertex in cage.vertices_of(&elements) {
        builder.set_position(vertex, reflection.apply_point(cage.vertex(vertex).position()));
    }
    reverse_faces(&mut builder, cage, &faces);
    moved(
        builder.finish().cage,
        Elements::default(),
        Elements {
            faces,
            ..Elements::default()
        },
    )
}
