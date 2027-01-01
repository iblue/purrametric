//! The corners of the elements at each independent node.

use super::{Basis, Cell};

/// For each independent node the element corners that move with it and their weights, in the
/// order of the elements and of their corners. Corner `c` of element `e` has the index
/// `CORNERS * e + c` with [`super::CORNERS`].
#[derive(Clone, Debug)]
pub(super) struct Incidence {
    /// The end of the corners of each node.
    ends: Vec<usize>,
    corners: Vec<(u32, f64)>,
}

impl Incidence {
    /// # Cost
    /// Two passes over the corners of all elements and sixteen bytes per corner and master.
    pub(super) fn new(basis: &Basis, cells: &[Cell]) -> Self {
        let terms = || {
            let corners = cells.iter().flat_map(|cell| cell.nodes).enumerate();
            corners.flat_map(|(corner, node)| basis.row(node).iter().map(move |&(i, w)| (corner as u32, i, w)))
        };
        let mut next = vec![0; basis.masters.len() + 1];
        terms().for_each(|(_, i, _)| next[i + 1] += 1);
        for i in 1..next.len() {
            next[i] += next[i - 1];
        }
        let mut corners = vec![(0, 0.0); next[basis.masters.len()]];
        // The start of each node moves to its end while the corners are entered.
        for (corner, i, w) in terms() {
            corners[next[i]] = (corner, w);
            next[i] += 1;
        }
        next.pop();
        Self { ends: next, corners }
    }

    /// The corners at one node and their weights.
    pub(super) fn of(&self, node: usize) -> &[(u32, f64)] {
        let start = if node == 0 { 0 } else { self.ends[node - 1] };
        &self.corners[start..self.ends[node]]
    }
}
