//! Stitch: two boundary chains become one, their vertices paired in order and welded.

use std::collections::BTreeSet;

use pm_numerics::Vec3;

use crate::cage::Cage;
use crate::error::CageError;
use crate::ids::CageVertexId;
use crate::ops::Outcome;
use crate::ops::support::{require_vertices, unchanged};
use crate::ops::weld::{WeldGroup, weld_groups};
use crate::source::GeometrySource;

/// Where the vertices a stitch welds lie.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum StitchPosition {
    /// Each pair at the position of its vertex of the first chain; the vertex of the first chain remains.
    First,
    /// Each pair at the position of its vertex of the second chain; the vertex of the second chain remains.
    Second,
    /// Each pair in the middle of its two vertices; the vertex of the first chain remains.
    Middle,
}

/// The parameters of the tool Stitch: two boundary chains become one.
///
/// A chain is a list of vertices that follows boundary edges: each is joined to the next by an edge with one face. The
/// vertices are paired against each other's direction: the first vertex of `first` with the last of `second`, the
/// second of `first` with the one before the last of `second`, and so on, because two chains that face each other run
/// opposite ways along the seam when each is listed in the direction of its own boundary (the face on its left). Each
/// pair is welded; a vertex paired with itself stays as it is.
///
/// A chain that closes up is listed once around, without repeating its first vertex: the edge that closes it is welded
/// to the closing edge of the other chain by the weld of the pairs.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. The position of a vertex it makes is that of a
/// vertex it names or a point between named vertices, so nothing is displaced.
#[derive(Clone, Debug, PartialEq)]
pub struct StitchParameters {
    /// The first chain: at least one vertex, each joined to the next by a boundary edge.
    pub first: Vec<CageVertexId>,
    /// The second chain: as many vertices as the first, each joined to the next by a boundary edge.
    pub second: Vec<CageVertexId>,
    /// Where the welded vertices lie.
    pub position: StitchPosition,
}

/// Runs the tool Stitch: the pairs of vertices of the two chains are welded.
///
/// If every pair is a vertex with itself, the cage is returned as it is.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the two chains and where the welded vertices lie.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the vertices.
///
/// # Errors
/// [`CageError::TooFewElements`] for an empty chain; [`CageError::StitchCounts`] if the chains have different
/// numbers of vertices; [`CageError::NotAChain`] if two consecutive vertices of a chain are not joined by an edge;
/// [`CageError::NotBoundary`] if the edge between them has two faces; [`CageError::RepeatedVertex`] if a vertex is in
/// two pairs or twice in a chain; [`CageError::NotManifold`] if the weld would not give a manifold surface (an edge
/// with three faces); [`CageError::Orientation`] if the chains face the same way, so that two faces would run through
/// an edge the same way.
///
/// # Cost
/// O(n) for chains of n vertices, then the cost of the weld.
pub(crate) fn run(
    cage: &Cage,
    parameters: &StitchParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let StitchParameters {
        first,
        second,
        position,
    } = parameters;
    if first.len() != second.len() {
        return Err(CageError::StitchCounts {
            first: first.len(),
            second: second.len(),
        });
    }
    if first.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    require_vertices(cage, first);
    require_vertices(cage, second);
    check_chain(cage, first)?;
    check_chain(cage, second)?;
    let mut used = BTreeSet::new();
    let mut groups = Vec::new();
    for (k, &a) in first.iter().enumerate() {
        let b = second[second.len() - 1 - k];
        for vertex in if a == b { vec![a] } else { vec![a, b] } {
            if !used.insert(vertex) {
                return Err(CageError::RepeatedVertex(vertex));
            }
        }
        if a == b {
            continue;
        }
        let (pa, pb) = (cage.vertex(a).position(), cage.vertex(b).position());
        let (survivor, at) = match position {
            StitchPosition::First => (a, pa),
            StitchPosition::Second => (b, pb),
            StitchPosition::Middle => (a, Vec3::centroid([pa, pb])),
        };
        groups.push(WeldGroup {
            survivor,
            members: vec![a, b],
            position: at,
        });
    }
    if groups.is_empty() {
        return Ok(unchanged(cage));
    }
    weld_groups(cage, &groups)
}

/// Checks that each vertex of the chain is joined to the next by a boundary edge, and that no vertex occurs twice.
fn check_chain(cage: &Cage, chain: &[CageVertexId]) -> Result<(), CageError> {
    let topology = cage.topology();
    let mut seen = BTreeSet::new();
    for &vertex in chain {
        if !seen.insert(vertex) {
            return Err(CageError::RepeatedVertex(vertex));
        }
    }
    for pair in chain.windows(2) {
        let index = |v: CageVertexId| topology.vertex_index(v).expect("the cage holds the vertex");
        let Some(edge) = topology.edge_joining(index(pair[0]), index(pair[1])) else {
            return Err(CageError::NotAChain {
                from: pair[0],
                to: pair[1],
            });
        };
        if !topology.is_boundary_edge(edge) {
            return Err(CageError::NotBoundary(topology.edge_id(edge)));
        }
    }
    Ok(())
}
