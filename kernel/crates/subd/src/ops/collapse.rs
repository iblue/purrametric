//! Collapse: edges shrink to their middle.

use std::collections::BTreeSet;

use pm_numerics::{DisjointSets, Vec3};

use crate::cage::Cage;
use crate::error::CageError;
use crate::ids::{CageEdgeId, CageVertexId};
use crate::ops::Outcome;
use crate::ops::support::{distinct, require_edges};
use crate::ops::weld::{WeldGroup, weld_groups};
use crate::source::GeometrySource;

/// The parameters of the tool Collapse: each chosen edge shrinks to its middle.
///
/// Edges that follow one another (they share vertices) shrink together: the vertices of such a chain of edges are
/// welded at their centroid, which for one edge is its middle. The vertex of the group with the smallest handle
/// remains, with its handle and number.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. The position of a vertex it makes is that of a
/// vertex it names or a point between named vertices, so nothing is displaced.
#[derive(Clone, Debug, PartialEq)]
pub struct CollapseParameters {
    /// The edges to collapse, boundary edges included; repeats count once. At least one.
    pub edges: Vec<CageEdgeId>,
}

/// Runs the tool Collapse: the vertices of each group of chosen edges are welded at their centroid. The vertices that
/// remain are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the edges.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// A component that is left as two faces on the same vertices (a tetrahedron with an edge collapsed) has no vertex with
/// more than two edges and disappears.
///
/// # Preconditions
/// The cage holds the edges.
///
/// # Errors
/// [`CageError::TooFewElements`] for no edge; [`CageError::NotManifold`] if the weld would not give a manifold surface
/// (the edge joins two vertices that both lie on the boundary but is no boundary edge, say: the vertex would have two
/// fans).
///
/// # Cost
/// O(elements log elements).
pub(crate) fn run(
    cage: &Cage,
    parameters: &CollapseParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_edges(cage, &parameters.edges);
    let edges = distinct(&parameters.edges);
    if edges.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let vertices: Vec<CageVertexId> = edges
        .iter()
        .flat_map(|&e| cage.edge(e).vertices())
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    let at = |v: CageVertexId| vertices.binary_search(&v).expect("a vertex of a chosen edge");
    let mut sets = DisjointSets::new(vertices.len());
    for &edge in &edges {
        let [a, b] = cage.edge(edge).vertices();
        sets.union(at(a), at(b));
    }
    let groups: Vec<WeldGroup> = sets
        .groups_of(&vertices)
        .into_iter()
        .map(|members| WeldGroup {
            survivor: members[0],
            position: Vec3::centroid(members.iter().map(|&v| cage.vertex(v).position())),
            members,
        })
        .collect();
    weld_groups(cage, &groups)
}
