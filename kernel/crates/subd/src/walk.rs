//! Walking the cage: the rings, loops and chains the tools and the selection queries follow through the half-edge
//! index.
//!
//! Every walk runs on a [`CageTopology`] and returns dense indices; none reads positions or tags. Each has its stop
//! conditions, and every walk ends: a walk that can come back to its start stops there, and the loop walk, whose
//! steps are not reversible at the boundary, stops at the first edge it meets twice.
//!
//! | Walk | From the edge to the next | Stops at |
//! |---|---|---|
//! | [`CageTopology::edge_ring`] | the edge opposite in the quad beside it, on both sides | a face that is not a quad, a boundary edge, the start |
//! | [`CageTopology::edge_loop`] | at a vertex of four edges inside the surface the edge sharing no face with it; a boundary edge goes on along the boundary | a vertex of another valence, a vertex on the boundary (for an inner edge), the start |
//! | [`CageTopology::face_loop`] | the quads of the ring through the common edge of two faces | as the ring |
//! | [`CageTopology::boundary_chain`] | the other boundary edge at the vertex | the start (a boundary chain is always closed) |
//! | [`CageTopology::region_boundary`] | the next boundary edge of the region around the face | always closed |

use crate::ids::{EdgeIndex, FaceIndex, HalfEdgeIndex, VertexIndex};
use crate::topology::CageTopology;

/// The number of sides of a face the ring walk goes through: a quad has an opposite edge; a face with another number
/// of sides is no quad.
pub(crate) const QUAD_SIDES: usize = 4;

/// The number of edges of a vertex the loop walk goes straight through: of four, the opposite one is the one that
/// shares no face with the current one.
const LOOP_VALENCE: usize = 4;

/// The distance, in positions around a vertex of four edges, from an edge to the one opposite to it.
const OPPOSITE_SPOKE: usize = 2;

/// Vertices joined by edges in order: an open chain or a closed loop.
///
/// Invariant: `edges[k]` joins `vertices[k]` and `vertices[k + 1]`; a closed chain has as many edges as vertices and
/// its last edge joins the last vertex and the first, an open one has one vertex more than edges. A vertex may occur
/// twice in a chain of [`CageTopology::region_boundary`], where the boundary of a region pinches. Established by the
/// walks that return it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Chain {
    /// The vertices in the order of the chain.
    pub vertices: Vec<VertexIndex>,
    /// The edges in the order of the chain.
    pub edges: Vec<EdgeIndex>,
    /// True if the last edge returns to the first vertex.
    pub closed: bool,
}

/// The edge ring through an edge: the edges of a strip of quads, and the quads between them.
///
/// Invariant: `edges[k]` and `edges[k + 1]` are opposite sides of the quad `quads[k]`; a closed ring has as many quads
/// as edges, and `quads[last]` lies between the last edge and the first, an open one has one edge more than quads.
/// `sides[k]` holds the two ends of `edges[k]` in an order that is the same along the whole ring: the quad `quads[k]`
/// joins `sides[k][0]` to `sides[k + 1][0]` and `sides[k][1]` to `sides[k + 1][1]` by its other two sides, and
/// `sides[start]` is the order the walk was asked for. Established by [`CageTopology::edge_ring`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EdgeRing {
    /// The edges, from one end of the strip to the other, or all around if the ring is closed.
    pub edges: Vec<EdgeIndex>,
    /// For every edge its two ends, in the order carried along the ring.
    pub sides: Vec<[VertexIndex; 2]>,
    /// The quads between consecutive edges.
    pub quads: Vec<FaceIndex>,
    /// True if the ring returns to its start edge.
    pub closed: bool,
    /// The position of the edge the walk started at in `edges`: 0 for a closed ring.
    pub start: usize,
}

impl CageTopology {
    /// The edges of the vertex in the order of its fan: all its edges, an open fan ending with its last boundary edge.
    ///
    /// # Parameters
    /// - `vertex`: the dense index of the vertex.
    ///
    /// # Cost
    /// O(valence), one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// let topology = cage.topology();
    /// let vertex = topology.vertex_index(corners[0]).expect("a vertex");
    /// assert_eq!(topology.vertex_edges(vertex).len(), 2);
    /// ```
    pub fn vertex_edges(&self, vertex: VertexIndex) -> Vec<EdgeIndex> {
        self.ring(vertex).spokes
    }

    /// The faces of the vertex in the order of its fan.
    ///
    /// # Parameters
    /// - `vertex`: the dense index of the vertex.
    ///
    /// # Cost
    /// O(valence), one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// let topology = cage.topology();
    /// let vertex = topology.vertex_index(corners[0]).expect("a vertex");
    /// assert_eq!(topology.vertex_faces(vertex).len(), 1);
    /// ```
    pub fn vertex_faces(&self, vertex: VertexIndex) -> Vec<FaceIndex> {
        self.fan(vertex).map(|h| self.face(h)).collect()
    }

    /// The end of an edge that is not `vertex`.
    ///
    /// # Parameters
    /// - `edge`: the dense index of the edge.
    /// - `vertex`: one of its ends.
    ///
    /// # Preconditions
    /// `vertex` is an end of `edge`.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, EdgeIndex};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// let topology = cage.topology();
    /// let [a, b] = topology.edge_ends(EdgeIndex::from_at(0));
    /// assert_eq!(topology.other_end(EdgeIndex::from_at(0), a), b);
    /// ```
    pub fn other_end(&self, edge: EdgeIndex, vertex: VertexIndex) -> VertexIndex {
        let [a, b] = self.edge_ends(edge);
        assert!(
            vertex == a || vertex == b,
            "the vertex {vertex:?} is no end of the edge {edge:?}"
        );
        if vertex == a { b } else { a }
    }

    /// The half-edge that runs from one vertex to another: the side of a face from `from` to `to`.
    ///
    /// # Parameters
    /// - `from`: the dense index of the origin.
    /// - `to`: the dense index of the target.
    ///
    /// # Returns
    /// The half-edge; empty if no face has the side `from` → `to` in that direction (an edge between them may still
    /// exist, run the other way).
    ///
    /// # Cost
    /// O(valence of `from`).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// let topology = cage.topology();
    /// let [a, b] = [corners[0], corners[1]].map(|id| topology.vertex_index(id).expect("a vertex"));
    /// assert!(topology.half_edge_between(a, b).is_some());
    /// assert!(topology.half_edge_between(b, a).is_none(), "the face runs from a to b only");
    /// ```
    pub fn half_edge_between(&self, from: VertexIndex, to: VertexIndex) -> Option<HalfEdgeIndex> {
        self.fan(from).find(|&h| self.target(h) == to)
    }

    /// The edge ring through an edge: from the edge to the opposite edge of each quad beside it, in both directions.
    ///
    /// The walk stops at a face that is not a quad (the edge before it is the last of the ring, the face is not in
    /// it), at a boundary edge, and where it comes back to the edge it started at, which closes the ring.
    ///
    /// # Parameters
    /// - `edge`: the dense index of the edge the ring passes through.
    /// - `from`: one end of `edge`; the ring carries it: on every edge of the ring the end on the same side is first in
    ///   [`EdgeRing::sides`].
    ///
    /// # Returns
    /// The ring. An edge with no quad beside it is a ring of its own, with no quad.
    ///
    /// # Preconditions
    /// `from` is an end of `edge`.
    ///
    /// # Cost
    /// O(length of the ring), allocations for the lists.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// // A strip of two quads: the ring through an end edge of the strip has three edges and two quads.
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let v: Vec<_> = (0..6)
    ///     .map(|k| builder.add_vertex(Vec3::new((k % 3) as f64, (k / 3) as f64, 0.0)))
    ///     .collect();
    /// builder.add_face(&[v[0], v[1], v[4], v[3]]);
    /// builder.add_face(&[v[1], v[2], v[5], v[4]]);
    /// let edge_id = builder.edge_between(v[0], v[3]).expect("a side of the first quad");
    /// let cage = builder.finish().cage;
    /// let topology = cage.topology();
    /// let edge = topology.edge_index(edge_id).expect("an edge");
    /// let from = topology.vertex_index(v[0]).expect("a vertex");
    /// let ring = topology.edge_ring(edge, from);
    /// assert_eq!((ring.edges.len(), ring.quads.len(), ring.closed), (3, 2, false));
    /// ```
    pub fn edge_ring(&self, edge: EdgeIndex, from: VertexIndex) -> EdgeRing {
        let first = self.edge_half_edge(edge);
        let [origin, target] = self.edge_ends(edge);
        assert!(
            from == origin || from == target,
            "the vertex {from:?} is no end of the edge {edge:?}"
        );
        let second = self.other_end(edge, from);
        // Through the face of the first half-edge, and through the face of its twin.
        let through_first = self.ring_side(edge, first, from == self.origin(first));
        let through_second = self
            .twin(first)
            .map(|twin| self.ring_side(edge, twin, from == self.origin(twin)));
        let mut edges = Vec::new();
        let mut sides = Vec::new();
        let mut quads = Vec::new();
        if through_first.closed {
            edges.push(edge);
            sides.push([from, second]);
            for step in &through_first.steps {
                edges.push(step.edge);
                sides.push(step.side);
                quads.push(step.quad);
            }
            // The last step arrived at the start edge itself: it closes the ring and is not an edge of its own.
            edges.pop();
            sides.pop();
            return EdgeRing {
                edges,
                sides,
                quads,
                closed: true,
                start: 0,
            };
        }
        let behind = through_second.map(|side| side.steps).unwrap_or_default();
        for step in behind.iter().rev() {
            edges.push(step.edge);
            sides.push(step.side);
        }
        for step in behind.iter().rev() {
            quads.push(step.quad);
        }
        let start = edges.len();
        edges.push(edge);
        sides.push([from, second]);
        for step in &through_first.steps {
            edges.push(step.edge);
            sides.push(step.side);
            quads.push(step.quad);
        }
        EdgeRing {
            edges,
            sides,
            quads,
            closed: false,
            start,
        }
    }

    /// The steps of a ring walk from the half-edge `start`, through the face it lies in, and whether it came back to the
    /// edge it started at.
    fn ring_side(&self, start_edge: EdgeIndex, start: HalfEdgeIndex, carried_is_origin: bool) -> RingSide {
        let mut steps = Vec::new();
        let mut h = start;
        loop {
            let face = self.face(h);
            if self.face_sides(face) != QUAD_SIDES {
                return RingSide { steps, closed: false };
            }
            let opposite = self.next(self.next(h));
            // The side of the quad from the carried end of `h` leads to the end of `opposite` on the same side: the
            // quad runs p → q → r → s, and p lies beside s, q beside r.
            let carried = if carried_is_origin {
                [self.target(opposite), self.origin(opposite)]
            } else {
                [self.origin(opposite), self.target(opposite)]
            };
            let edge = self.edge(opposite);
            steps.push(RingStep {
                edge,
                side: carried,
                quad: face,
            });
            if edge == start_edge {
                return RingSide { steps, closed: true };
            }
            match self.twin(opposite) {
                Some(next) => h = next,
                None => return RingSide { steps, closed: false },
            }
        }
    }

    /// The edge loop through an edge: at each end of the edge with four edges inside the surface, on to the edge
    /// opposite to it (the one sharing no face with the current one); a boundary edge goes on along the boundary.
    ///
    /// The walk stops at a vertex with another number of edges, at a vertex on the boundary when the current edge is
    /// not a boundary edge (a boundary vertex with four edges is not passed by an inner edge, so that the loop through
    /// an edge contains exactly the edges whose loop is the same), and where it comes back to an edge it has seen,
    /// which closes the loop when that edge is the first.
    ///
    /// # Parameters
    /// - `edge`: the dense index of the edge the loop passes through.
    ///
    /// # Returns
    /// The loop as a chain, in the direction of the first half-edge of `edge`; a closed loop starts with `edge`.
    ///
    /// # Cost
    /// O(length of the loop + edges): one flag per edge of the cage, one allocation per list.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, Cage, CageOp, EdgeIndex, NoGeometry, Placement, PlaneParameters};
    ///
    /// // The first edge of a plane of 2 × 2 faces lies on its boundary: its loop is the boundary, eight edges long.
    /// let parameters = PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     faces: [2, 2],
    /// };
    /// let cage = Cage::new().apply(&CageOp::Plane(parameters), &NoGeometry).expect("a plane").cage;
    /// let walked = cage.topology().edge_loop(EdgeIndex::from_at(0));
    /// assert!(walked.closed);
    /// assert_eq!(walked.edges.len(), 8);
    /// ```
    pub fn edge_loop(&self, edge: EdgeIndex) -> Chain {
        let mut seen = vec![false; self.edge_count()];
        seen[edge.at()] = true;
        let [origin, target] = self.edge_ends(edge);
        let (ahead, closed) = self.loop_direction(edge, target, &mut seen);
        if closed {
            // The last step arrived at the origin again: it closes the loop and is no vertex of its own.
            let mut vertices = vec![origin, target];
            vertices.extend(ahead.iter().map(|&(_, vertex)| vertex));
            vertices.pop();
            let mut edges = vec![edge];
            edges.extend(ahead.iter().map(|&(step, _)| step));
            return Chain {
                vertices,
                edges,
                closed: true,
            };
        }
        let (behind, _) = self.loop_direction(edge, origin, &mut seen);
        let mut vertices: Vec<VertexIndex> = behind.iter().rev().map(|&(_, vertex)| vertex).collect();
        let mut edges: Vec<EdgeIndex> = behind.iter().rev().map(|&(step, _)| step).collect();
        vertices.push(origin);
        vertices.push(target);
        edges.push(edge);
        for &(step, vertex) in &ahead {
            edges.push(step);
            vertices.push(vertex);
        }
        Chain {
            vertices,
            edges,
            closed: false,
        }
    }

    /// The loop walk from `edge` onward through `vertex`: every edge it reaches with the vertex that edge leads to, and
    /// whether it came back to `edge`, which is then not among the steps.
    fn loop_direction(
        &self,
        edge: EdgeIndex,
        vertex: VertexIndex,
        seen: &mut [bool],
    ) -> (Vec<(EdgeIndex, VertexIndex)>, bool) {
        let mut steps = Vec::new();
        let (mut current, mut at) = (edge, vertex);
        loop {
            let Some(next) = self.loop_successor(current, at) else {
                return (steps, false);
            };
            if next == edge {
                return (steps, true);
            }
            if seen[next.at()] {
                return (steps, false);
            }
            seen[next.at()] = true;
            at = self.other_end(next, at);
            steps.push((next, at));
            current = next;
        }
    }

    /// The edge a loop continues with when it arrives at `vertex` along `edge`; empty where the loop stops.
    fn loop_successor(&self, edge: EdgeIndex, vertex: VertexIndex) -> Option<EdgeIndex> {
        if self.is_boundary_edge(edge) {
            return self.other_boundary_edge(vertex, edge);
        }
        if self.is_boundary_vertex(vertex) || self.valence(vertex) != LOOP_VALENCE {
            return None;
        }
        let spokes = self.vertex_edges(vertex);
        let at = spokes
            .iter()
            .position(|&spoke| spoke == edge)
            .expect("an edge of a vertex is one of its spokes");
        Some(spokes[(at + OPPOSITE_SPOKE) % LOOP_VALENCE])
    }

    /// The boundary edge at a vertex on the boundary other than `edge`; empty if the vertex is no boundary vertex or
    /// `edge` is its only boundary edge.
    fn other_boundary_edge(&self, vertex: VertexIndex, edge: EdgeIndex) -> Option<EdgeIndex> {
        if !self.is_boundary_vertex(vertex) {
            return None;
        }
        let leaving = self.edge(self.outgoing(vertex));
        let last = self.fan(vertex).last().expect("a fan has a half-edge");
        let arriving = self.edge(self.prev(last));
        let other = if leaving == edge { arriving } else { leaving };
        (other != edge).then_some(other)
    }

    /// The face loop through two adjacent faces: the quads of the edge ring through their common edge.
    ///
    /// # Parameters
    /// - `a`: the dense index of one face.
    /// - `b`: the dense index of a face that shares an edge with `a`.
    ///
    /// # Returns
    /// The quads in the order along the ring, from one end of the strip to the other, or around if it closes; empty if
    /// the faces share no edge. A face that is not a quad is not in the loop, and so ends it on its side.
    ///
    /// # Cost
    /// As [`CageTopology::edge_ring`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, FaceIndex, NoGeometry, Placement};
    ///
    /// let parameters = BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0, width: 1.0, height: 1.0, faces: [2, 1, 1],
    /// };
    /// let cage = Cage::new().apply(&CageOp::Box(parameters), &NoGeometry).expect("a box").cage;
    /// let topology = cage.topology();
    /// // The two bottom faces are neighbours; their face loop goes round the box through the four sides it meets.
    /// let lane = topology.face_loop(FaceIndex::from_at(0), FaceIndex::from_at(1));
    /// assert!(lane.contains(&FaceIndex::from_at(0)) && lane.contains(&FaceIndex::from_at(1)));
    /// ```
    pub fn face_loop(&self, a: FaceIndex, b: FaceIndex) -> Vec<FaceIndex> {
        let Some(shared) = self
            .face_half_edges(a)
            .find(|&h| self.twin(h).is_some_and(|twin| self.face(twin) == b))
        else {
            return Vec::new();
        };
        let edge = self.edge(shared);
        let ring = self.edge_ring(edge, self.edge_ends(edge)[0]);
        ring.quads
    }

    /// The boundary chain through a boundary edge: the boundary edges joined at boundary vertices, in the direction the
    /// faces beside them run.
    ///
    /// The walk stops where it comes back to the edge it started at. On a cage that meets its invariants every
    /// boundary vertex has exactly two boundary edges, so a boundary chain is always a closed loop and the walk has no
    /// other end.
    ///
    /// # Parameters
    /// - `edge`: the dense index of the edge.
    ///
    /// # Returns
    /// The chain, starting with `edge`; empty if the edge is not a boundary edge. It is closed.
    ///
    /// # Cost
    /// O(length of the chain), allocations for the lists.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, EdgeIndex};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// let chain = cage.topology().boundary_chain(EdgeIndex::from_at(0)).expect("a boundary edge");
    /// assert_eq!((chain.vertices.len(), chain.closed), (3, true));
    /// ```
    pub fn boundary_chain(&self, edge: EdgeIndex) -> Option<Chain> {
        if !self.is_boundary_edge(edge) {
            return None;
        }
        let first = self.edge_half_edge(edge);
        let mut vertices = vec![self.origin(first)];
        let mut edges = vec![edge];
        let mut h = first;
        loop {
            // The target of a boundary half-edge is a boundary vertex, and the only half-edge without twin that leaves
            // it is the next boundary half-edge.
            let next = self.outgoing(self.target(h));
            if next == first {
                return Some(Chain {
                    vertices,
                    edges,
                    closed: true,
                });
            }
            vertices.push(self.origin(next));
            edges.push(self.edge(next));
            h = next;
        }
    }

    /// Every boundary chain of the cage, each once: the boundary edges joined at boundary vertices, in the direction
    /// the faces beside them run, each starting at its edge of the smallest index, the chains ordered by that edge.
    ///
    /// # Cost
    /// O(edges), allocations for the lists.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, Cage, CageOp, NoGeometry, Placement, PlaneParameters};
    ///
    /// let parameters = PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0, width: 1.0, faces: [2, 2],
    /// };
    /// let cage = Cage::new().apply(&CageOp::Plane(parameters), &NoGeometry).expect("a plane").cage;
    /// let chains = cage.topology().boundary_chains();
    /// assert_eq!((chains.len(), chains[0].edges.len()), (1, 8));
    /// ```
    pub fn boundary_chains(&self) -> Vec<Chain> {
        let mut covered = vec![false; self.edge_count()];
        let mut chains = Vec::new();
        for e in 0..self.edge_count() {
            let edge = EdgeIndex::from_at(e);
            if covered[e] || !self.is_boundary_edge(edge) {
                continue;
            }
            let chain = self.boundary_chain(edge).expect("a boundary edge starts a chain");
            for &member in &chain.edges {
                covered[member.at()] = true;
            }
            chains.push(chain);
        }
        chains
    }

    /// The boundary edges between consecutive vertices of a list.
    ///
    /// # Parameters
    /// - `vertices`: the dense indices of the vertices in order.
    ///
    /// # Returns
    /// The boundary edge between every two consecutive vertices; or, for the first pair that no boundary edge joins,
    /// the position of its first vertex.
    ///
    /// # Cost
    /// O(vertices · valence).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// let topology = cage.topology();
    /// let order = corners.map(|id| topology.vertex_index(id).expect("a vertex"));
    /// assert_eq!(topology.boundary_path(&order).map(|edges| edges.len()), Ok(2));
    /// assert_eq!(topology.boundary_path(&[order[0], order[0]]), Err(0));
    /// ```
    pub fn boundary_path(&self, vertices: &[VertexIndex]) -> Result<Vec<EdgeIndex>, usize> {
        let mut edges = Vec::with_capacity(vertices.len().saturating_sub(1));
        for (at, pair) in vertices.windows(2).enumerate() {
            let joined = self
                .vertex_edges(pair[0])
                .into_iter()
                .find(|&e| self.is_boundary_edge(e) && self.edge_ends(e).contains(&pair[1]) && pair[0] != pair[1]);
            match joined {
                Some(edge) => edges.push(edge),
                None => return Err(at),
            }
        }
        Ok(edges)
    }

    /// The boundary of a region of faces: the edges with exactly one face in the region, ordered into closed loops that
    /// keep the region on their left (the direction the faces of the region run along them).
    ///
    /// At a vertex where the boundary pinches (the region touches itself) the loops are separated: a loop leaves the
    /// vertex along the first boundary edge of the region it meets when it turns around the vertex through the faces of
    /// the region.
    ///
    /// # Parameters
    /// - `faces`: the dense indices of the faces of the region; repeats are ignored.
    ///
    /// # Returns
    /// The loops, ordered by the half-edge of the smallest index in each, each starting at that half-edge; empty if the
    /// region has no boundary (all faces of closed components) or no face.
    ///
    /// # Cost
    /// O(faces of the cage + the size of the region · valence), allocations for the lists.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, Cage, CageOp, FaceIndex, NoGeometry, Placement, PlaneParameters};
    ///
    /// let parameters = PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0, width: 1.0, faces: [3, 3],
    /// };
    /// let cage = Cage::new().apply(&CageOp::Plane(parameters), &NoGeometry).expect("a plane").cage;
    /// // The middle face of a grid of 3 × 3 has a boundary of four edges.
    /// let loops = cage.topology().region_boundary(&[FaceIndex::from_at(4)]);
    /// assert_eq!((loops.len(), loops[0].edges.len()), (1, 4));
    /// ```
    pub fn region_boundary(&self, faces: &[FaceIndex]) -> Vec<Chain> {
        let mut inside = vec![false; self.face_count()];
        for &face in faces {
            inside[face.at()] = true;
        }
        let on_boundary = |h: HalfEdgeIndex| match self.twin(h) {
            None => true,
            Some(twin) => !inside[self.face(twin).at()],
        };
        let mut done = vec![false; self.half_edge_count()];
        let mut loops = Vec::new();
        for start in 0..self.half_edge_count() {
            let first = HalfEdgeIndex::from_at(start);
            if done[start] || !inside[self.face(first).at()] || !on_boundary(first) {
                continue;
            }
            let mut vertices = Vec::new();
            let mut edges = Vec::new();
            let mut h = first;
            loop {
                done[h.at()] = true;
                vertices.push(self.origin(h));
                edges.push(self.edge(h));
                // The next boundary half-edge leaves the target: turn around it through the faces of the region until
                // a side without a neighbour in the region.
                let mut next = self.next(h);
                while !on_boundary(next) {
                    let across = self
                        .twin(next)
                        .expect("a side with a neighbour in the region has a twin");
                    next = self.next(across);
                }
                if next == first {
                    break;
                }
                h = next;
            }
            loops.push(Chain {
                vertices,
                edges,
                closed: true,
            });
        }
        loops
    }
}

/// One edge a ring walk reached: the edge, its two ends in the carried order, and the quad it was reached through.
#[derive(Clone, Copy, Debug)]
struct RingStep {
    edge: EdgeIndex,
    side: [VertexIndex; 2],
    quad: FaceIndex,
}

/// The result of a ring walk on one side of the start edge.
#[derive(Debug)]
struct RingSide {
    steps: Vec<RingStep>,
    closed: bool,
}

#[cfg(test)]
#[path = "walk_tests.rs"]
mod tests;
