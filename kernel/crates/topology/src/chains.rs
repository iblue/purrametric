//! Chains of edges: chosen edges joined at the vertices they share, e.g. the guides of a loft picked on a body, each
//! as a chain of curves ([`CurveChain`]). Which edges follow each other is decided by their vertices alone, as
//! [`link_chains`] decides it for any items with shared ends; a ring edge, without vertices, is a chain of its own.
//!
//! **Cost:** O(e log e) for e edges, a clone of every curve and two derivatives per edge.

use pm_geometry::{ChainBranch, ChainPiece, CurveChain, link_chains};
use pm_numerics::{LINEAR_RESOLUTION, larger_tolerance};

use crate::ids::EdgeId;
use crate::world::World;

/// Chosen edges as a chain ([`World::edge_chains`]).
///
/// Invariant: `edges` has the edge of each piece of `chain`, in its order, each piece the whole range of its edge;
/// `tol` is the largest tolerance of the edges and their vertices, at least the linear resolution. Established by
/// [`World::edge_chains`].
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeChain {
    /// The pieces in the direction of travel.
    pub chain: CurveChain,
    /// Per piece its edge.
    pub edges: Vec<EdgeId>,
    /// How far the chain may lie from its exact place, its joints included: the tolerance of decisions about it, e.g.
    /// whether its pieces join tangentially ([`CurveChain::corner`]).
    pub tol: f64,
}

impl World {
    /// The chosen edges joined into chains at the vertices they share: the edges reached from one another through
    /// vertices that join two of them form one chain, open or closed, starting as [`link_chains`] starts it in the
    /// order given.
    ///
    /// # Parameters
    /// - `edges`: the edges, each once.
    ///
    /// # Returns
    /// The chains, ordered by their first edge in the order given.
    ///
    /// # Preconditions
    /// The edges exist and are distinct.
    ///
    /// # Errors
    /// [`ChainBranch`] with the places in `edges` of the edges at a vertex that joins more than two of them.
    ///
    /// # Cost
    /// See the module.
    pub fn edge_chains(&self, edges: &[EdgeId]) -> Result<Vec<EdgeChain>, ChainBranch> {
        let ends: Vec<_> = edges
            .iter()
            .map(|&e| {
                let data = self.edge(e).data();
                data.start.zip(data.end)
            })
            .collect();
        Ok(link_chains(&ends)?
            .into_iter()
            .map(|link| {
                let pieces = link
                    .items
                    .iter()
                    .map(|&(i, reversed)| {
                        let edge = self.edge(edges[i]);
                        ChainPiece::new(edge.curve().clone(), edge.t0(), edge.t1(), reversed)
                    })
                    .collect();
                let tol = link.items.iter().fold(LINEAR_RESOLUTION, |tol, &(i, _)| {
                    larger_tolerance(tol, self.edge(edges[i]).largest_tolerance())
                });
                EdgeChain {
                    chain: CurveChain::new(pieces, link.closed),
                    edges: link.items.iter().map(|&(i, _)| edges[i]).collect(),
                    tol,
                }
            })
            .collect())
    }
}
