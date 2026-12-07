//! Flip: the orientation of components is reversed.

use std::collections::BTreeSet;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::CageFaceId;
use crate::ops::Outcome;
use crate::ops::support::{moved, require_faces};
use crate::source::GeometrySource;

/// The parameters of the tool Flip: the orientation of the components that the given faces belong to is reversed.
///
/// Every face of such a component runs round the other way, its corners in reverse order; positions, tags and numbers
/// stay. Flipping twice gives the cage back.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. It moves nothing.
#[derive(Clone, Debug, PartialEq)]
pub struct FlipParameters {
    /// A face of each component to flip; two faces of one component count once. At least one.
    pub faces: Vec<CageFaceId>,
}

/// The faces of the components that the given faces belong to, in ascending order of their handles.
///
/// # Parameters
/// - `cage`: the cage.
/// - `faces`: any face of each component.
///
/// # Preconditions
/// The cage holds the faces.
///
/// # Cost
/// O(faces).
pub(crate) fn faces_of_components(cage: &Cage, faces: &[CageFaceId]) -> Vec<CageFaceId> {
    let topology = cage.topology();
    let components: BTreeSet<usize> = faces
        .iter()
        .map(|&face| topology.component_of(topology.face_index(face).expect("the cage holds the face")))
        .collect();
    topology
        .face_ids()
        .iter()
        .copied()
        .filter(|&face| {
            let index = topology.face_index(face).expect("a face of the index");
            components.contains(&topology.component_of(index))
        })
        .collect()
}

/// Reverses the corners of the faces in the builder.
pub(crate) fn reverse_faces(builder: &mut CageBuilder, cage: &Cage, faces: &[CageFaceId]) {
    for &face in faces {
        let mut corners = cage.face(face).corners().to_vec();
        corners.reverse();
        builder.replace_face(face, &corners);
    }
}

/// Runs the tool Flip. The faces of the flipped components are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: a face of each component.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the faces.
///
/// # Errors
/// [`CageError::TooFewElements`] for no face.
///
/// # Cost
/// O(faces).
pub(crate) fn run(
    cage: &Cage,
    parameters: &FlipParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_faces(cage, &parameters.faces);
    if parameters.faces.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let faces = faces_of_components(cage, &parameters.faces);
    let mut builder = CageBuilder::new(cage);
    reverse_faces(&mut builder, cage, &faces);
    let built = builder.finish();
    moved(
        built.cage,
        Elements::default(),
        Elements {
            faces,
            ..Elements::default()
        },
    )
}
