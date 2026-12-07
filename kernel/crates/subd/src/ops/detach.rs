//! Detach: the selected faces become a component of their own.

use std::collections::BTreeSet;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId};
use crate::ops::Outcome;
use crate::ops::support::{checked, distinct, edge_of_side, require_faces, unchanged};
use crate::source::GeometrySource;

/// The parameters of the tool Detach: the selected faces become a component of their own.
///
/// This is Unweld along the boundary of the region ([`UnweldParameters`](crate::UnweldParameters)): every edge
/// between a face of the region and a face outside it is cut open, and the vertices on the cut are split. The side
/// with the face of the smallest number keeps the vertices, the other side gets new ones.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. It moves nothing: the faces become a component of
/// their own, with their images.
#[derive(Clone, Debug, PartialEq)]
pub struct DetachParameters {
    /// The faces of the region; repeats count once. At least one.
    pub faces: Vec<CageFaceId>,
}

/// Runs the tool Detach. The edges that now bound the detached faces are selected. A region without an edge to a face
/// outside it (whole components) is already a component of its own: the cage is returned as it is.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the faces.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the faces.
///
/// # Errors
/// [`CageError::TooFewElements`] for no face.
///
/// # Cost
/// O(elements log elements).
pub(crate) fn run(
    cage: &Cage,
    parameters: &DetachParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_faces(cage, &parameters.faces);
    let faces = distinct(&parameters.faces);
    if faces.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let region: BTreeSet<CageFaceId> = faces.iter().copied().collect();
    let topology = cage.topology();
    let mut cut: Vec<CageEdgeId> = Vec::new();
    let mut sides = Vec::new();
    for &face in &faces {
        let index = topology.face_index(face).expect("the cage holds the face");
        for half in topology.face_half_edges(index) {
            let Some(twin) = topology.twin(half) else {
                continue;
            };
            if !region.contains(&topology.face_id(topology.face(twin))) {
                cut.push(topology.edge_id(topology.edge(half)));
                sides.push(half);
            }
        }
    }
    if cut.is_empty() {
        return Ok(unchanged(cage));
    }
    let ends: BTreeSet<CageVertexId> = cut.iter().flat_map(|&e| cage.edge(e).vertices()).collect();
    let ends: Vec<CageVertexId> = ends.into_iter().collect();
    let mut builder = CageBuilder::new(cage);
    builder.split_vertices(&ends, &cut);
    let built = builder.finish();
    let selection = Elements {
        edges: sides
            .iter()
            .filter_map(|&half| edge_of_side(topology, half, &built.cage))
            .collect(),
        ..Elements::default()
    };
    checked(built, selection)
}
