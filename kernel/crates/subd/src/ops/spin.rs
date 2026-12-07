//! Spin Edge: an edge between two faces is turned to the next pair of vertices.

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::{CageEdgeId, CageVertexId, HalfEdgeIndex};
use crate::ops::Outcome;
use crate::ops::support::{require_edges, tidied};
use crate::source::GeometrySource;

/// The parameters of the tool Spin Edge: an edge between two faces is removed and inserted again between the next
/// vertices around the polygon the two faces make.
///
/// Walking the boundary of the two faces joined along the edge in the direction of the faces, the edge from `a` to `b`
/// is replaced by the edge from the vertex after `a` to the vertex after `b`: counter-clockwise seen from the side the
/// faces face. Both faces keep their handles, numbers and numbers of sides; the new edge is smooth.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. It moves nothing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SpinEdgeParameters {
    /// The edge to turn, an inner edge.
    pub edge: CageEdgeId,
}

/// Runs the tool Spin Edge. The new edge is selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the edge.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the edge.
///
/// # Errors
/// [`CageError::NotInner`] for an edge with one face; [`CageError::NotManifold`] if the new edge would join two vertices
/// that an edge joins already, or if a new face would visit a vertex twice (the two faces share a second vertex).
///
/// # Cost
/// O(elements log elements) for the checks; the turn itself is O(sides).
pub(crate) fn run(
    cage: &Cage,
    parameters: &SpinEdgeParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_edges(cage, &[parameters.edge]);
    let topology = cage.topology();
    let index = topology.edge_index(parameters.edge).expect("the cage holds the edge");
    let half = topology.edge_half_edge(index);
    let Some(twin) = topology.twin(half) else {
        return Err(CageError::NotInner(parameters.edge));
    };
    // The face of `half` runs a, b, x1 … xk and the face of its twin b, a, y1 … ym.
    let (front, back) = (topology.face(half), topology.face(twin));
    // The corners of the face of a half-edge from its target round to its origin, the origin excluded.
    let walk = |side: HalfEdgeIndex| -> Vec<CageVertexId> {
        let mut vertices = Vec::new();
        let mut at = topology.next(side);
        while at != side {
            vertices.push(topology.vertex_id(topology.origin(at)));
            at = topology.next(at);
        }
        vertices
    };
    // b x1 … xk of the front face, and a y1 … ym of the back face.
    let after_b = walk(half);
    let after_a = walk(twin);
    let [a, b] = [half, twin].map(|h| topology.vertex_id(topology.origin(h)));
    let (x1, y1) = (after_b[1], after_a[1]);
    // The faces after the turn: x1 … xk a y1, and y1 … ym b x1. Both go round the same way as before.
    let mut front_corners: Vec<CageVertexId> = after_b[1..].to_vec();
    front_corners.extend([a, y1]);
    let mut back_corners: Vec<CageVertexId> = after_a[1..].to_vec();
    back_corners.extend([b, x1]);
    let mut builder = CageBuilder::new(cage);
    builder.replace_face(topology.face_id(front), &front_corners);
    builder.replace_face(topology.face_id(back), &back_corners);
    let spun = builder.edge_between(x1, y1);
    let selection = Elements {
        edges: spun.into_iter().collect(),
        ..Elements::default()
    };
    tidied(builder.finish(), selection)
}
