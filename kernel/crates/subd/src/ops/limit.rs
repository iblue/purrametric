//! What the tools that work with the limit points of the vertices share: the layout of the cage as a failure of the tool,
//! and the vertices a solve places.

use std::sync::Arc;

use crate::cage::{Cage, Element};
use crate::complex::SubdFaces;
use crate::error::CageError;
use crate::ids::{CageFaceId, CageVertexId, VertexIndex};
use crate::layout::Layout;
use crate::ops::support::{distinct, require_vertices};
use crate::subd_error::SubdError;

/// The element a failed conversion of the cage names, as the failure of a tool that needs the surface.
///
/// # Parameters
/// - `error`: why the cage has no surface.
///
/// # Returns
/// [`CageError::NoSurface`] with the first vertex or face the conversion names; [`CageError::EmptySelection`] for a cage
/// without a face.
pub(crate) fn no_surface(error: &SubdError) -> CageError {
    let first_face = |faces: &[CageFaceId]| {
        let face = faces
            .first()
            .expect("a failure of the conversion names at least one face");
        CageError::NoSurface(Element::Face(*face))
    };
    match error {
        SubdError::Fold { faces } | SubdError::Degenerate { faces } | SubdError::TwistedBand { faces } => {
            first_face(faces)
        }
        SubdError::ZeroVolume { face } => CageError::NoSurface(Element::Face(*face)),
        SubdError::FanUnsupported { vertex } => CageError::NoSurface(Element::Vertex(*vertex)),
        SubdError::Empty => CageError::EmptySelection,
    }
}

/// The layout of the cage, the one a surface of merged faces has, as a tool gets it.
///
/// # Errors
/// [`CageError::NoSurface`] where the conversion of the cage fails at an element; see [`no_surface`].
///
/// # Cost
/// A lookup if the cage has the layout of its version, else the build of the layout.
pub(crate) fn layout_of(cage: &Cage) -> Result<Arc<Layout>, CageError> {
    cage.layout(SubdFaces::Merged).map_err(|error| no_surface(&error))
}

/// The vertices a tool places: the vertices it is given without repeats, in the order of their first occurrence, and the
/// dense indices of those among them that are not frozen: a frozen vertex stays where it is.
///
/// # Parameters
/// - `cage`: the cage.
/// - `vertices`: the vertices the tool is given.
///
/// # Preconditions
/// The cage holds the vertices.
///
/// # Errors
/// [`CageError::EmptySelection`] for no vertex.
pub(crate) fn placed_vertices(
    cage: &Cage,
    vertices: &[CageVertexId],
) -> Result<(Vec<CageVertexId>, Vec<VertexIndex>), CageError> {
    require_vertices(cage, vertices);
    let chosen = distinct(vertices);
    if chosen.is_empty() {
        return Err(CageError::EmptySelection);
    }
    let topology = cage.topology();
    let free = chosen
        .iter()
        .filter(|&&vertex| !cage.vertex(vertex).is_frozen())
        .map(|&vertex| topology.vertex_index(vertex).expect("the cage holds the vertex"))
        .collect();
    Ok((chosen, free))
}
