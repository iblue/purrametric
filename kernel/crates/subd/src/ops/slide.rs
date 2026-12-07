//! Slide: vertices move along the edges beside them.

use std::cmp::Ordering;
use std::collections::BTreeSet;

use pm_numerics::compare_exact;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageEdgeId, CageVertexId, HalfEdgeIndex};
use crate::ops::Outcome;
use crate::ops::support::{in_range, moved, require_edges, require_vertices, unchanged};
use crate::source::GeometrySource;

/// What slides.
#[derive(Clone, Debug, PartialEq)]
pub enum SlideTarget {
    /// A chain of vertices, each joined to the next by an edge. Every vertex of the chain moves along the edge that
    /// crosses the chain at it.
    ///
    /// The chain has a direction, the order of the list, and two sides: the left one, on which the faces lie whose
    /// boundary runs along the chain in that direction, and the right one. At a vertex the crossing edge on a side is
    /// the other edge at the vertex of the face on that side of the chain edge that leaves the vertex (of the one that
    /// arrives at it, for the last vertex). At a vertex of valence 4 inside the surface that is the one edge to that
    /// side; at another vertex it is the edge of the face beside the chain.
    Chain(Vec<CageVertexId>),
    /// One vertex along an edge that ends at it.
    Vertex {
        /// The vertex.
        vertex: CageVertexId,
        /// The edge, which has the vertex as an end.
        edge: CageEdgeId,
    },
}

/// The parameters of the tool Slide: vertices move along edges, by a ratio of the length of the edge.
///
/// The new position of a vertex is its position plus the ratio times the vector along the edge from the vertex to its
/// other end. For a chain a ratio of 0 or more slides toward the left side of the chain and a negative one toward the
/// right side, by its magnitude. For a vertex a negative ratio slides away from the other end of the edge.
///
/// # Under symmetry
///
/// Moves only ([`SymmetryClass::MovesOnly`](crate::SymmetryClass::MovesOnly)): on a cage with a symmetric component it
/// runs on the domain alone, whatever image of its elements is named. A vertex on a bounding plane keeps its place on
/// it, the two copies of a vertex on the half-planes of a radial symmetry move together, and the images follow from the
/// fold.
#[derive(Clone, Debug, PartialEq)]
pub struct SlideParameters {
    /// What slides.
    pub target: SlideTarget,
    /// The ratio of the length of the edge: −1 to 1.
    pub ratio: f64,
}

/// Runs the tool Slide. The vertices that moved are selected. A ratio of 0 moves nothing: the cage is returned as it is.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: what slides and by how much.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the vertices and the edge.
///
/// # Errors
/// [`CageError::ValueOutOfRange`] with [`Parameter::Ratio`] for a ratio outside −1 to 1; [`CageError::TooFewElements`]
/// for a chain of fewer than two vertices; [`CageError::RepeatedVertex`] for a chain that visits a vertex twice;
/// [`CageError::NotAChain`] for two consecutive vertices that no edge joins; [`CageError::NoCrossingEdge`] for a vertex
/// of the chain at which there is no face on the side the ratio slides to; [`CageError::VertexNotOnEdge`] for an edge
/// that does not end at the vertex. Positions are moved only along existing edges, so they stay in the model space.
///
/// # Cost
/// O(n · valence) for a chain of n vertices.
pub(crate) fn run(
    cage: &Cage,
    parameters: &SlideParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let ratio = in_range(parameters.ratio, (-RATIO_LIMIT, true), RATIO_LIMIT, Parameter::Ratio)?;
    let steps = match &parameters.target {
        SlideTarget::Chain(chain) => chain_steps(cage, chain, ratio)?,
        SlideTarget::Vertex { vertex, edge } => {
            require_vertices(cage, &[*vertex]);
            require_edges(cage, &[*edge]);
            let ends = cage.edge(*edge).vertices();
            let Some(other) = ends
                .iter()
                .copied()
                .find(|&end| end != *vertex)
                .filter(|_| ends.contains(vertex))
            else {
                return Err(CageError::VertexNotOnEdge {
                    vertex: *vertex,
                    edge: *edge,
                });
            };
            vec![(*vertex, other, ratio)]
        }
    };
    if steps.is_empty() {
        return Ok(unchanged(cage));
    }
    let mut builder = CageBuilder::new(cage);
    let mut selection = Elements::default();
    for (vertex, towards, amount) in steps {
        let from = cage.vertex(vertex).position();
        let to = cage.vertex(towards).position();
        builder.set_position(vertex, from + (to - from) * amount);
        selection.vertices.push(vertex);
    }
    moved(builder.finish().cage, Elements::default(), selection)
}

/// For every vertex of the chain the end of its crossing edge on the side the ratio asks for, and the amount to slide.
/// Empty for a ratio of 0.
fn chain_steps(
    cage: &Cage,
    chain: &[CageVertexId],
    ratio: f64,
) -> Result<Vec<(CageVertexId, CageVertexId, f64)>, CageError> {
    require_vertices(cage, chain);
    if chain.len() < MIN_CHAIN {
        return Err(CageError::TooFewElements { needed: MIN_CHAIN });
    }
    let mut seen = BTreeSet::new();
    if let Some(&repeated) = chain.iter().find(|&&v| !seen.insert(v)) {
        return Err(CageError::RepeatedVertex(repeated));
    }
    let side = compare_exact(
        ratio,
        0.0,
        "0 is the ratio that moves nothing and is given exactly; its sign is the side",
    );
    if side == Ordering::Equal {
        return Ok(Vec::new());
    }
    let left = side == Ordering::Greater;
    let topology = cage.topology();
    let index = |v: CageVertexId| topology.vertex_index(v).expect("the cage holds the vertex");
    // For each step of the chain its half-edges: the one that runs along the chain (its face is on the left) and the
    // one against it (on the right), where they exist.
    let mut along: Vec<(Option<HalfEdgeIndex>, Option<HalfEdgeIndex>)> = Vec::new();
    for pair in chain.windows(2) {
        let Some(edge) = topology.edge_joining(index(pair[0]), index(pair[1])) else {
            return Err(CageError::NotAChain {
                from: pair[0],
                to: pair[1],
            });
        };
        let first = topology.edge_half_edge(edge);
        let second = topology.twin(first);
        let (forward, backward) = if topology.origin(first) == index(pair[0]) {
            (Some(first), second)
        } else {
            (second, Some(first))
        };
        along.push((forward, backward));
    }
    let mut steps = Vec::new();
    for (k, &vertex) in chain.iter().enumerate() {
        let last = k + 1 == chain.len();
        let (forward, backward) = along[if last { k - 1 } else { k }];
        // The vertex is the origin of the chain edge's half-edge that leaves it, the target of the one that arrives.
        let other = match (left, last) {
            (true, false) => forward.map(|h| topology.origin(topology.prev(h))),
            (true, true) => forward.map(|h| topology.target(topology.next(h))),
            (false, false) => backward.map(|h| topology.target(topology.next(h))),
            (false, true) => backward.map(|h| topology.origin(topology.prev(h))),
        };
        let Some(other) = other else {
            return Err(CageError::NoCrossingEdge(vertex));
        };
        steps.push((vertex, topology.vertex_id(other), ratio.abs()));
    }
    Ok(steps)
}

/// The largest ratio of the length of an edge a vertex slides by, in either direction: the whole edge.
const RATIO_LIMIT: f64 = 1.0;

/// The fewest vertices of a chain: one edge.
const MIN_CHAIN: usize = 2;
