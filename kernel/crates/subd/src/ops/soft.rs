//! Soft selection: the vertices near a selection that follow it with a weight that falls with their distance.

use std::cmp::{Ordering, Reverse};
use std::collections::BinaryHeap;

use pm_numerics::{Comparison, LINEAR_RESOLUTION, compare_exact, compare_with_tolerance, sqrt, total_order_key};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::ids::{CageVertexId, EdgeIndex, VertexIndex};
use crate::ops::size;

/// How the weight of a vertex falls from 1 at the selection to 0 at the end of the reach: a function of the fraction d
/// of the reach that lies between the vertex and the selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Falloff {
    /// 1 − d: the weight falls evenly.
    Linear,
    /// 1 − 3 d² + 2 d³: the weight leaves 1 and arrives at 0 with a horizontal tangent, so the motion has no kink at
    /// either end.
    Smooth,
    /// √(1 − d²): the weight stays near 1 for long and falls steeply at the end, which makes a bulge of the neighbourhood.
    Bulge,
}

impl Falloff {
    /// The weight at a fraction of the reach.
    ///
    /// # Parameters
    /// - `fraction`: the distance from the selection as a fraction of the reach, from 0 to 1.
    ///
    /// # Returns
    /// 1 at 0 and 0 at 1; in between the weight of the falloff.
    ///
    /// # Preconditions
    /// `fraction` is in [0, 1].
    ///
    /// # Examples
    /// ```
    /// use pm_subd::Falloff;
    ///
    /// assert_eq!(Falloff::Linear.weight(0.25), 0.75);
    /// // The smooth falloff is a half at the middle of the reach, as the linear one.
    /// assert_eq!(Falloff::Smooth.weight(0.5), 0.5);
    /// assert!(Falloff::Bulge.weight(0.5) > 0.8);
    /// ```
    pub fn weight(self, fraction: f64) -> f64 {
        assert!(
            compare_exact(
                fraction,
                0.0,
                "a fraction of a reach is a ratio of lengths and 0 is the start of the falloff"
            ) != Ordering::Less
                && compare_exact(
                    fraction,
                    1.0,
                    "a fraction of a reach is a ratio of lengths and 1 is the end of the falloff"
                ) != Ordering::Greater,
            "the fraction of the reach is in [0, 1], got {fraction}"
        );
        match self {
            Falloff::Linear => 1.0 - fraction,
            Falloff::Smooth => 1.0 - 3.0 * fraction * fraction + 2.0 * fraction * fraction * fraction,
            Falloff::Bulge => sqrt(1.0 - fraction * fraction),
        }
    }
}

/// The number of rings added to the rings of a reach to get the distance, in edges, at which the weight is 0: the ring
/// after the last one that follows.
const RINGS_TO_ZERO_WEIGHT: f64 = 1.0;

/// How far a soft selection reaches.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Reach {
    /// A length in millimetres along the edges of the cage: the shortest path from the nearest selected vertex.
    Length(f64),
    /// A number of rings: the least number of edges to the nearest selected vertex. The vertices up to that many edges
    /// away follow; the vertices one edge further would have the weight 0.
    Rings(u32),
}

/// A soft selection: the vertices within a reach of the selected ones follow a motion with a weight that falls with
/// their distance.
///
/// The distance of a vertex is that of the shortest path along the edges of the cage from the nearest selected vertex,
/// measured in the lengths of the edges for [`Reach::Length`], in edges for [`Reach::Rings`]. Its fraction d of the
/// reach is the distance divided by the reach (for rings, the distance divided by the number of rings plus one: the
/// ring after the last has the weight 0), and its weight is that of the falloff at d; a vertex at or beyond the reach
/// has no weight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoftSelection {
    /// How far the selection reaches.
    pub reach: Reach,
    /// How the weight falls.
    pub falloff: Falloff,
}

impl Cage {
    /// The vertices that follow a selection, with their weights.
    ///
    /// # Parameters
    /// - `selected`: the selected vertices; each has the weight 1.
    /// - `soft`: the reach and the falloff.
    ///
    /// # Returns
    /// The selected vertices and every other vertex within the reach with a weight above 0, each with its weight, in
    /// ascending order of the handles.
    ///
    /// # Preconditions
    /// The cage holds the selected vertices and is valid.
    ///
    /// # Errors
    /// [`CageError::SizeNotPositive`] with [`Parameter::Reach`] for a length that is not a finite number above the
    /// linear resolution; [`CageError::CountOutOfRange`] with [`Parameter::Reach`] for 0 rings.
    ///
    /// # Cost
    /// O(E log V) for a cage of V vertices and E edges in the worst case; the search stops at the reach.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{Anchor, Cage, CageOp, Falloff, NoGeometry, Placement, PlaneParameters, Reach, SoftSelection};
    /// use pm_geometry::Frame;
    ///
    /// // A strip of four quads along x, one wide. The first vertex is selected and the reach is two lengths of
    /// // an edge: the vertices at the distance 1 have the linear weight 1/2.
    /// let plane = PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 4.0,
    ///     width: 1.0,
    ///     faces: [4, 1],
    /// };
    /// let cage = Cage::new().apply(&CageOp::Plane(plane), &NoGeometry).expect("a plane").cage;
    /// let first = cage.vertex_by_number(1).expect("a vertex");
    /// let soft = SoftSelection { reach: Reach::Length(2.0), falloff: Falloff::Linear };
    /// let weights = cage.soft_weights(&[first], &soft).expect("a reach");
    /// let weight_of = |number: u32| {
    ///     let id = cage.vertex_by_number(number).expect("a vertex");
    ///     weights.iter().find(|(v, _)| *v == id).map(|(_, w)| *w)
    /// };
    /// assert_eq!(weight_of(1), Some(1.0));
    /// assert_eq!(weight_of(2), Some(0.5));
    /// // Two edges away is the end of the reach, and the diagonal neighbour is farther than the edge.
    /// assert_eq!(weight_of(3), None);
    /// ```
    pub fn soft_weights(
        &self,
        selected: &[CageVertexId],
        soft: &SoftSelection,
    ) -> Result<Vec<(CageVertexId, f64)>, CageError> {
        let (reach, by_edges) = match soft.reach {
            Reach::Length(length) => (size(length, Parameter::Reach)?, false),
            Reach::Rings(0) => return Err(CageError::CountOutOfRange(Parameter::Reach)),
            Reach::Rings(rings) => (f64::from(rings) + RINGS_TO_ZERO_WEIGHT, true),
        };
        let topology = self.topology();
        let n = topology.vertex_count();
        let mut neighbours: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
        for e in 0..topology.edge_count() {
            let [a, b] = topology.edge_ends(EdgeIndex::from_at(e));
            let length = if by_edges {
                1.0
            } else {
                self.vertex(topology.vertex_id(a))
                    .position()
                    .dist(self.vertex(topology.vertex_id(b)).position())
            };
            neighbours[a.at()].push((b.at(), length));
            neighbours[b.at()].push((a.at(), length));
        }
        let mut distance = vec![f64::INFINITY; n];
        let mut is_selected = vec![false; n];
        let mut queue: BinaryHeap<Reverse<(i64, usize)>> = BinaryHeap::new();
        for &vertex in selected {
            let at = topology.vertex_index(vertex).expect("the cage holds the vertex").at();
            distance[at] = 0.0;
            is_selected[at] = true;
            queue.push(Reverse((total_order_key(0.0), at)));
        }
        while let Some(Reverse((key, at))) = queue.pop() {
            // Keys of non-negative numbers order like the numbers; an entry with an older key has been improved.
            if key != total_order_key(distance[at]) {
                continue;
            }
            for &(next, length) in &neighbours[at] {
                let candidate = distance[at] + length;
                if compare_with_tolerance(candidate, reach, LINEAR_RESOLUTION) == Comparison::Greater {
                    continue;
                }
                if total_order_key(candidate) < total_order_key(distance[next]) {
                    distance[next] = candidate;
                    queue.push(Reverse((total_order_key(candidate), next)));
                }
            }
        }
        let mut weights = Vec::new();
        for (at, &reached) in distance.iter().enumerate() {
            let vertex = topology.vertex_id(VertexIndex::from_at(at));
            if is_selected[at] {
                weights.push((vertex, 1.0));
                continue;
            }
            // At the reach (within the tolerance of it) the weight is 0 for every falloff: such a vertex does not follow.
            if reached.is_finite() && compare_with_tolerance(reached, reach, LINEAR_RESOLUTION) == Comparison::Less {
                weights.push((vertex, soft.falloff.weight(reached / reach)));
            }
        }
        Ok(weights)
    }
}
