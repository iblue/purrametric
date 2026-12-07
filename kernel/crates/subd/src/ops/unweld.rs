//! Unweld: inner edges are cut open into two boundary edges each.

use std::collections::BTreeSet;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::{CageEdgeId, CageVertexId};
use crate::ops::Outcome;
use crate::ops::support::{checked, distinct, edge_of_side, require_edges};
use crate::source::GeometrySource;

/// The parameters of the tool Unweld: each chosen inner edge becomes two boundary edges.
///
/// The faces around a vertex are grouped into fans that the chosen edges do not separate; a vertex whose faces the cut
/// separates into several fans is replaced by one vertex per fan, at the same position. The fan with the face of the
/// smallest number keeps the vertex, the others get new ones, and the edges of a moved fan take over the tag of the
/// edge they replace. A vertex at which the cut ends inside the surface stays one vertex.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. It moves nothing.
#[derive(Clone, Debug, PartialEq)]
pub struct UnweldParameters {
    /// The edges to cut open, each an inner edge (two faces); repeats count once. At least one.
    pub edges: Vec<CageEdgeId>,
}

/// Runs the tool Unweld: the chosen edges are cut open. The two boundary edges each cut makes are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the edges.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the edges.
///
/// # Errors
/// [`CageError::TooFewElements`] for no edge; [`CageError::NotInner`] for an edge with one face;
/// [`CageError::NotSeparated`] for an edge that keeps its two faces because the cut does not separate the faces at
/// either end of it: a lone edge between two vertices inside the surface cannot be cut open, since the two boundary
/// edges would join the same two vertices.
///
/// # Cost
/// O(elements log elements).
pub(crate) fn run(
    cage: &Cage,
    parameters: &UnweldParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_edges(cage, &parameters.edges);
    let edges = distinct(&parameters.edges);
    if edges.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let topology = cage.topology();
    let mut halves = Vec::new();
    for &edge in &edges {
        let index = topology.edge_index(edge).expect("the cage holds the edge");
        if topology.is_boundary_edge(index) {
            return Err(CageError::NotInner(edge));
        }
        let half = topology.edge_half_edge(index);
        halves.extend([half, topology.twin(half).expect("an inner edge has two half-edges")]);
    }
    let ends: BTreeSet<CageVertexId> = edges.iter().flat_map(|&e| cage.edge(e).vertices()).collect();
    let ends: Vec<CageVertexId> = ends.into_iter().collect();
    let mut builder = CageBuilder::new(cage);
    builder.split_vertices(&ends, &edges);
    let built = builder.finish();
    built.cage.check().map_err(CageError::into_failure)?;
    let after = built.cage.topology();
    for &edge in &edges {
        if let Some(index) = after.edge_index(edge)
            && !after.is_boundary_edge(index)
        {
            return Err(CageError::NotSeparated(edge));
        }
    }
    let selection = Elements {
        edges: halves
            .iter()
            .filter_map(|&half| edge_of_side(topology, half, &built.cage))
            .collect(),
        ..Elements::default()
    };
    checked(built, selection)
}
