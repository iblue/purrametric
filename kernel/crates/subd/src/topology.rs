//! The dense half-edge index of a cage: the adjacency of a version of its topology in flat arrays.

use pm_numerics::DisjointSets;

use crate::cage::Cage;
use crate::error::CageError;
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId, EdgeIndex, FaceIndex, HalfEdgeIndex, IdTable, VertexIndex};
use crate::sharpness::{FACE_SIDES_MAX, VALENCE_MAX};

/// The adjacency of a cage: per half-edge its origin, next, previous, twin, edge and face; per vertex one outgoing
/// half-edge; per face its first half-edge; the components.
///
/// A half-edge is a side of a face, directed along the order of the corners of the face. The half-edges of one face are
/// consecutive, so that the face with rank k owns the half-edges from `face_start[k]` to `face_start[k + 1]`, the
/// first of which leaves its first corner. An edge with two faces has two half-edges, which are twins of each other.
/// A half-edge without twin lies on a boundary edge.
///
/// A fan of faces around a vertex is walked by [`CageTopology::fan`]: from an outgoing half-edge to the outgoing
/// half-edge of the next face, the face across the edge that arrives at the vertex. A vertex in the interior of the
/// surface has a closed fan; a vertex on the boundary has an open one, which starts at its only outgoing half-edge
/// without twin and ends at the half-edge whose face has a boundary edge arriving at the vertex.
///
/// Invariant: the tables describe the version of the cage they were built from, for which the invariants of shape,
/// manifold, orientation and valence hold: `next` and `prev` are inverse permutations that cycle through the
/// half-edges of each face, `twin` is an involution that pairs the two half-edges of every edge with two faces and
/// reverses their direction, the fan of every vertex covers all its outgoing half-edges exactly once. Established by
/// [`CageTopology::build`], which refuses a cage that violates them; the index is never changed.
///
/// Valid for every cage that has the same elements as the one it was built from: a change of positions, sharpness,
/// corner or frozen tags keeps it.
///
/// # Cost
/// 24 bytes per half-edge, about 21 per vertex and 14 per edge and face; built in O(elements).
#[derive(Clone, Debug)]
pub struct CageTopology {
    vertices: IdTable<CageVertexId, VertexIndex>,
    edges: IdTable<CageEdgeId, EdgeIndex>,
    faces: IdTable<CageFaceId, FaceIndex>,
    origin: Vec<VertexIndex>,
    next: Vec<HalfEdgeIndex>,
    prev: Vec<HalfEdgeIndex>,
    twin: Vec<Option<HalfEdgeIndex>>,
    edge_of: Vec<EdgeIndex>,
    face_of: Vec<FaceIndex>,
    face_start: Vec<u32>,
    edge_half: Vec<HalfEdgeIndex>,
    vertex_out: Vec<HalfEdgeIndex>,
    valence: Vec<u32>,
    component_of: Vec<u32>,
    component_closed: Vec<bool>,
}

impl CageTopology {
    /// The index of `cage`.
    ///
    /// # Parameters
    /// - `cage`: the cage.
    ///
    /// # Errors
    /// The first violation, edges before faces before vertices, of an invariant of shape (the ends of an edge, no two
    /// edges between the same vertices, the number and distinctness of the corners of a face, an edge for every side of
    /// a face), of manifoldness (one or two faces per edge, no vertex without edge, one fan per vertex), of
    /// orientation, and of valence.
    ///
    /// # Cost
    /// O(elements log elements) for the lookup of the edge of every side; the tables are allocated once.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, CageError, CageTopology};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let [a, b, c] = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&[a, b, c]);
    /// let cage = builder.finish().cage;
    /// let topology = CageTopology::build(&cage).expect("a triangle");
    /// assert_eq!((topology.vertex_count(), topology.edge_count(), topology.face_count()), (3, 3, 1));
    ///
    /// // A second triangle through the same side in the same direction cannot be indexed.
    /// let mut builder = CageBuilder::new(&cage);
    /// let d = builder.add_vertex(Vec3::Z);
    /// builder.add_face(&[a, b, d]);
    /// assert!(matches!(CageTopology::build(&builder.finish().cage), Err(CageError::EdgeNotOriented(_))));
    /// ```
    pub fn build(cage: &Cage) -> Result<CageTopology, CageError> {
        let vertices: IdTable<CageVertexId, VertexIndex> = IdTable::new(&cage.vertices);
        let edges: IdTable<CageEdgeId, EdgeIndex> = IdTable::new(&cage.edges);
        let faces: IdTable<CageFaceId, FaceIndex> = IdTable::new(&cage.faces);

        let lookup = edge_lookup(cage, &vertices, &edges)?;

        // The half-edges, face by face.
        let mut origin = Vec::new();
        let mut edge_of = Vec::new();
        let mut face_of = Vec::new();
        let mut face_start = Vec::with_capacity(faces.len() + 1);
        for (rank, &face_id) in faces.ids().iter().enumerate() {
            let corners = cage.face(face_id).corners();
            if corners.len() < 3 {
                return Err(CageError::FaceTooFewCorners(face_id));
            }
            if corners.len() > FACE_SIDES_MAX {
                return Err(CageError::FaceTooManyCorners(face_id));
            }
            let mut indices = Vec::with_capacity(corners.len());
            for &corner in corners {
                let Some(index) = vertices.index(corner) else {
                    return Err(CageError::FaceVertexMissing {
                        face: face_id,
                        vertex: corner,
                    });
                };
                if let Some(at) = indices.iter().position(|&seen| seen == index) {
                    return Err(CageError::FaceRepeatsVertex {
                        face: face_id,
                        vertex: corners[at],
                    });
                }
                indices.push(index);
            }
            face_start.push(origin.len() as u32);
            for (side, &from) in indices.iter().enumerate() {
                let to = indices[(side + 1) % indices.len()];
                let Some(edge) = lookup.find(from, to) else {
                    return Err(CageError::FaceSideWithoutEdge { face: face_id, side });
                };
                origin.push(from);
                edge_of.push(edge);
                face_of.push(FaceIndex::from_at(rank));
            }
        }
        face_start.push(origin.len() as u32);
        let half_edges = origin.len();

        let mut next = Vec::with_capacity(half_edges);
        let mut prev = Vec::with_capacity(half_edges);
        for rank in 0..faces.len() {
            let (start, end) = (face_start[rank] as usize, face_start[rank + 1] as usize);
            for h in start..end {
                next.push(HalfEdgeIndex::from_at(if h + 1 == end { start } else { h + 1 }));
                prev.push(HalfEdgeIndex::from_at(if h == start { end - 1 } else { h - 1 }));
            }
        }

        // The twins: the two half-edges of an edge, which must run in opposite directions.
        let mut first: Vec<Option<HalfEdgeIndex>> = vec![None; edges.len()];
        let mut twin: Vec<Option<HalfEdgeIndex>> = vec![None; half_edges];
        for (h, (&from, &edge)) in origin.iter().zip(&edge_of).enumerate() {
            let this = HalfEdgeIndex::from_at(h);
            match first[edge.at()] {
                None => first[edge.at()] = Some(this),
                Some(other) => {
                    if twin[other.at()].is_some() {
                        return Err(CageError::EdgeTooManyFaces(edges.id(edge)));
                    }
                    if origin[other.at()] == from {
                        return Err(CageError::EdgeNotOriented(edges.id(edge)));
                    }
                    twin[other.at()] = Some(this);
                    twin[h] = Some(other);
                }
            }
        }
        let mut edge_half = Vec::with_capacity(edges.len());
        for (rank, half) in first.iter().enumerate() {
            match half {
                Some(h) => edge_half.push(*h),
                None => return Err(CageError::EdgeWithoutFaces(edges.id(EdgeIndex::from_at(rank)))),
            }
        }

        // The vertices: valence, and the start of the fan.
        let mut valence = vec![0u32; vertices.len()];
        for &[a, b] in lookup.ends() {
            valence[a.at()] += 1;
            valence[b.at()] += 1;
        }
        let mut out_start = vec![0usize; vertices.len() + 1];
        for &o in &origin {
            out_start[o.at() + 1] += 1;
        }
        for v in 0..vertices.len() {
            out_start[v + 1] += out_start[v];
        }
        let mut filled = out_start.clone();
        let mut outgoing = vec![HalfEdgeIndex::from_at(0); half_edges];
        for (h, from) in origin.iter().enumerate() {
            outgoing[filled[from.at()]] = HalfEdgeIndex::from_at(h);
            filled[from.at()] += 1;
        }
        let mut vertex_out = Vec::with_capacity(vertices.len());
        for v in 0..vertices.len() {
            let id = vertices.id(VertexIndex::from_at(v));
            if valence[v] == 0 {
                return Err(CageError::VertexIsolated(id));
            }
            if valence[v] as usize > VALENCE_MAX {
                return Err(CageError::ValenceTooHigh(id));
            }
            let around = &outgoing[out_start[v]..out_start[v + 1]];
            let mut open = around.iter().filter(|h| twin[h.at()].is_none());
            let start = match (open.next(), open.next()) {
                (None, _) => around[0],
                (Some(&only), None) => only,
                (Some(_), Some(_)) => return Err(CageError::VertexNotAFan(id)),
            };
            let mut walked = 0;
            let mut h = start;
            loop {
                walked += 1;
                match twin[prev[h.at()].at()] {
                    None => break,
                    Some(across) if across == start => break,
                    Some(across) => h = across,
                }
            }
            if walked != around.len() {
                return Err(CageError::VertexNotAFan(id));
            }
            vertex_out.push(start);
        }

        // The components: faces joined across the edges with two faces.
        let mut sets = DisjointSets::new(faces.len());
        for (face, twin) in face_of.iter().zip(&twin) {
            if let Some(t) = twin {
                sets.union(face.at(), face_of[t.at()].at());
            }
        }
        let component_of: Vec<u32> = sets.labels().into_iter().map(|label| label as u32).collect();
        let components = component_of.iter().max().map_or(0, |&last| last as usize + 1);
        let mut component_closed = vec![true; components];
        for (face, twin) in face_of.iter().zip(&twin) {
            if twin.is_none() {
                component_closed[component_of[face.at()] as usize] = false;
            }
        }

        Ok(CageTopology {
            vertices,
            edges,
            faces,
            origin,
            next,
            prev,
            twin,
            edge_of,
            face_of,
            face_start,
            edge_half,
            vertex_out,
            valence,
            component_of,
            component_closed,
        })
    }

    /// The number of vertices.
    pub fn vertex_count(&self) -> usize {
        self.vertices.len()
    }

    /// The number of edges.
    pub fn edge_count(&self) -> usize {
        self.edges.len()
    }

    /// The number of faces.
    pub fn face_count(&self) -> usize {
        self.faces.len()
    }

    /// The number of half-edges: the number of corners of all faces.
    pub fn half_edge_count(&self) -> usize {
        self.origin.len()
    }

    /// The id of the vertex with this dense index.
    ///
    /// # Preconditions
    /// `vertex` < [`CageTopology::vertex_count`].
    pub fn vertex_id(&self, vertex: VertexIndex) -> CageVertexId {
        self.vertices.id(vertex)
    }

    /// The id of the edge with this dense index.
    ///
    /// # Preconditions
    /// `edge` < [`CageTopology::edge_count`].
    pub fn edge_id(&self, edge: EdgeIndex) -> CageEdgeId {
        self.edges.id(edge)
    }

    /// The id of the face with this dense index.
    ///
    /// # Preconditions
    /// `face` < [`CageTopology::face_count`].
    pub fn face_id(&self, face: FaceIndex) -> CageFaceId {
        self.faces.id(face)
    }

    /// The dense index of the vertex; empty if the version this index was built from does not hold it.
    pub fn vertex_index(&self, id: CageVertexId) -> Option<VertexIndex> {
        self.vertices.index(id)
    }

    /// The dense index of the edge; empty if the version this index was built from does not hold it.
    pub fn edge_index(&self, id: CageEdgeId) -> Option<EdgeIndex> {
        self.edges.index(id)
    }

    /// The dense index of the face; empty if the version this index was built from does not hold it.
    pub fn face_index(&self, id: CageFaceId) -> Option<FaceIndex> {
        self.faces.index(id)
    }

    /// The ids of the vertices in the order of their dense indices.
    pub fn vertex_ids(&self) -> &[CageVertexId] {
        self.vertices.ids()
    }

    /// The ids of the edges in the order of their dense indices.
    pub fn edge_ids(&self) -> &[CageEdgeId] {
        self.edges.ids()
    }

    /// The ids of the faces in the order of their dense indices.
    pub fn face_ids(&self) -> &[CageFaceId] {
        self.faces.ids()
    }

    /// The vertex the half-edge leaves.
    ///
    /// # Preconditions
    /// `half_edge` < [`CageTopology::half_edge_count`]; holds for every method that takes a dense index.
    pub fn origin(&self, half_edge: HalfEdgeIndex) -> VertexIndex {
        self.origin[half_edge.at()]
    }

    /// The vertex the half-edge arrives at: the origin of the next one.
    pub fn target(&self, half_edge: HalfEdgeIndex) -> VertexIndex {
        self.origin(self.next(half_edge))
    }

    /// The next half-edge of the face.
    pub fn next(&self, half_edge: HalfEdgeIndex) -> HalfEdgeIndex {
        self.next[half_edge.at()]
    }

    /// The previous half-edge of the face.
    pub fn prev(&self, half_edge: HalfEdgeIndex) -> HalfEdgeIndex {
        self.prev[half_edge.at()]
    }

    /// The half-edge of the other face along the same edge; empty on a boundary edge.
    pub fn twin(&self, half_edge: HalfEdgeIndex) -> Option<HalfEdgeIndex> {
        self.twin[half_edge.at()]
    }

    /// The edge of the half-edge.
    pub fn edge(&self, half_edge: HalfEdgeIndex) -> EdgeIndex {
        self.edge_of[half_edge.at()]
    }

    /// The face of the half-edge.
    pub fn face(&self, half_edge: HalfEdgeIndex) -> FaceIndex {
        self.face_of[half_edge.at()]
    }

    /// The half-edges of a face, in the order of its corners: the half-edge k leaves the corner k.
    pub fn face_half_edges(&self, face: FaceIndex) -> impl ExactSizeIterator<Item = HalfEdgeIndex> + '_ {
        (self.face_start[face.at()] as usize..self.face_start[face.at() + 1] as usize).map(HalfEdgeIndex::from_at)
    }

    /// The number of sides of a face.
    pub fn face_sides(&self, face: FaceIndex) -> usize {
        (self.face_start[face.at() + 1] - self.face_start[face.at()]) as usize
    }

    /// The vertices of a face in the order of its corners.
    pub fn face_vertices(&self, face: FaceIndex) -> impl Iterator<Item = VertexIndex> + '_ {
        self.face_half_edges(face).map(|h| self.origin(h))
    }

    /// The two ends of an edge, in the order of its first half-edge: the origin and the target of that half-edge.
    pub fn edge_ends(&self, edge: EdgeIndex) -> [VertexIndex; 2] {
        let h = self.edge_half[edge.at()];
        [self.origin(h), self.target(h)]
    }

    /// A half-edge of the edge: the first one in the order of the faces.
    pub fn edge_half_edge(&self, edge: EdgeIndex) -> HalfEdgeIndex {
        self.edge_half[edge.at()]
    }

    /// The faces of an edge: the face of its first half-edge, and the face of its twin if it has one.
    pub fn edge_faces(&self, edge: EdgeIndex) -> (FaceIndex, Option<FaceIndex>) {
        let h = self.edge_half[edge.at()];
        (self.face(h), self.twin(h).map(|t| self.face(t)))
    }

    /// True if the edge has one face.
    pub fn is_boundary_edge(&self, edge: EdgeIndex) -> bool {
        self.twin(self.edge_half[edge.at()]).is_none()
    }

    /// The number of edges at a vertex.
    pub fn valence(&self, vertex: VertexIndex) -> usize {
        self.valence[vertex.at()] as usize
    }

    /// The half-edge a fan around the vertex starts at: for a vertex on the boundary its only outgoing half-edge
    /// without twin, otherwise the first outgoing half-edge in the order of the faces.
    pub fn outgoing(&self, vertex: VertexIndex) -> HalfEdgeIndex {
        self.vertex_out[vertex.at()]
    }

    /// True if the vertex lies on a boundary edge: its fan is open.
    pub fn is_boundary_vertex(&self, vertex: VertexIndex) -> bool {
        self.twin(self.outgoing(vertex)).is_none()
    }

    /// The outgoing half-edges of a vertex in the order of its fan, starting at [`CageTopology::outgoing`]: each is
    /// followed by the outgoing half-edge of the face across the edge that arrives at the vertex. Their faces are the
    /// faces of the vertex; their edges are its edges, except for the last boundary edge of an open fan, which no
    /// outgoing half-edge leaves (it is the edge of the previous half-edge of the last one).
    ///
    /// # Cost
    /// O(valence), no allocation.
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
    /// let vertex = topology.vertex_index(corners[1]).expect("a vertex");
    /// assert_eq!(topology.fan(vertex).count(), 1);
    /// assert!(topology.is_boundary_vertex(vertex));
    /// ```
    pub fn fan(&self, vertex: VertexIndex) -> Fan<'_> {
        let start = self.outgoing(vertex);
        Fan {
            topology: self,
            start,
            next: Some(start),
        }
    }

    /// The faces around a vertex and the edges between them, in the order of the fan, as one sector without cuts.
    ///
    /// # Parameters
    /// - `vertex`: the dense index of the vertex.
    ///
    /// # Cost
    /// O(valence), two allocations.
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
    /// let ring = topology.ring(topology.vertex_index(corners[0]).expect("a vertex"));
    /// // One face between its two boundary edges: an open run with one spoke more than faces.
    /// assert_eq!((ring.faces.len(), ring.spokes.len(), ring.closed), (1, 2, false));
    /// ```
    pub fn ring(&self, vertex: VertexIndex) -> Sector {
        Sector {
            faces: self.fan(vertex).map(|h| self.face(h)).collect(),
            spokes: self.spokes(vertex).collect(),
            closed: !self.is_boundary_vertex(vertex),
        }
    }

    /// The edges at a vertex in the order of its fan: the edge of each outgoing half-edge, and for an open fan the
    /// boundary edge that closes it, last.
    ///
    /// # Parameters
    /// - `vertex`: the dense index of the vertex.
    ///
    /// # Cost
    /// O(valence), no allocation.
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
    /// // The two boundary edges of a lone triangle's corner: one more than there are faces.
    /// assert_eq!(topology.spokes(vertex).count(), 2);
    /// ```
    pub fn spokes(&self, vertex: VertexIndex) -> impl Iterator<Item = EdgeIndex> + '_ {
        let mut fan = self.fan(vertex);
        let mut closing = self.is_boundary_vertex(vertex).then_some(None);
        std::iter::from_fn(move || match fan.next() {
            Some(half_edge) => {
                if let Some(last) = closing.as_mut() {
                    *last = Some(half_edge);
                }
                Some(self.edge(half_edge))
            }
            None => closing.take().flatten().map(|last| self.edge(self.prev(last))),
        })
    }

    /// The edge between two vertices, in either direction.
    ///
    /// # Parameters
    /// - `a`: one end.
    /// - `b`: the other end.
    ///
    /// # Returns
    /// The edge, or nothing if the two vertices are not joined by an edge.
    ///
    /// # Cost
    /// O(valence of `a`), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let [a, b, c] = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&[a, b, c]);
    /// let cage = builder.finish().cage;
    /// let topology = cage.topology();
    /// let index = |v| topology.vertex_index(v).expect("a vertex");
    /// // Found whichever way it runs, also at the boundary vertex where it is the last edge of the fan.
    /// assert!(topology.edge_joining(index(a), index(b)).is_some());
    /// assert_eq!(topology.edge_joining(index(b), index(a)), topology.edge_joining(index(a), index(b)));
    /// assert_eq!(topology.edge_joining(index(c), index(a)), topology.edge_joining(index(a), index(c)));
    /// ```
    pub fn edge_joining(&self, a: VertexIndex, b: VertexIndex) -> Option<EdgeIndex> {
        // An edge has a half-edge in at least one of its two directions; on a boundary only in one.
        self.half_edge_between(a, b)
            .or_else(|| self.half_edge_between(b, a))
            .map(|h| self.edge(h))
    }

    /// The number of components: sets of faces connected through edges with two faces. They are numbered in the order
    /// of their first face.
    pub fn component_count(&self) -> usize {
        self.component_closed.len()
    }

    /// The component of a face.
    pub fn component_of(&self, face: FaceIndex) -> usize {
        self.component_of[face.at()] as usize
    }

    /// True if the component has no boundary edge.
    ///
    /// # Preconditions
    /// `component` < [`CageTopology::component_count`].
    pub fn is_component_closed(&self, component: usize) -> bool {
        self.component_closed[component]
    }
}

/// A run of the faces around a vertex and the edges between them: a sector of the vertex when it lies between two
/// sharp edges, the whole ring of faces when it does not.
///
/// Invariant: face k lies between the spokes k and k + 1 (the spoke after the last is the first one when the sector is
/// closed); an open sector has one spoke more than faces, a closed one as many. A face of the cage has at most one
/// corner at the vertex, so a face occurs once.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Sector {
    /// The faces in the order around the vertex.
    pub faces: Vec<FaceIndex>,
    /// The edges at the vertex that separate neighbouring faces of the run and, for an open run, bound it.
    pub spokes: Vec<EdgeIndex>,
    /// True if the faces form a whole cycle around the vertex.
    pub closed: bool,
}

/// The outgoing half-edges around a vertex in the order of its fan; see [`CageTopology::fan`].
#[derive(Clone, Debug)]
pub struct Fan<'a> {
    topology: &'a CageTopology,
    start: HalfEdgeIndex,
    next: Option<HalfEdgeIndex>,
}

impl Iterator for Fan<'_> {
    type Item = HalfEdgeIndex;

    fn next(&mut self) -> Option<HalfEdgeIndex> {
        let current = self.next?;
        self.next = match self.topology.twin(self.topology.prev(current)) {
            Some(across) if across != self.start => Some(across),
            Some(_) | None => None,
        };
        Some(current)
    }
}

/// The edges of a cage by their two ends, to find the edge of a side of a face.
///
/// Invariant: `entries` is sorted by the pair of ends (the smaller dense index first); no pair occurs twice; `ends`
/// holds the ends of every edge in the order of the dense indices of the edges.
struct EdgeLookup {
    entries: Vec<([u32; 2], EdgeIndex)>,
    ends: Vec<[VertexIndex; 2]>,
}

impl EdgeLookup {
    /// The edge between the two vertices, in either order.
    fn find(&self, a: VertexIndex, b: VertexIndex) -> Option<EdgeIndex> {
        let key = ordered(a, b);
        let at = self.entries.binary_search_by(|(k, _)| k.cmp(&key)).ok()?;
        Some(self.entries[at].1)
    }

    /// The ends of every edge in the order of the dense indices of the edges.
    fn ends(&self) -> &[[VertexIndex; 2]] {
        &self.ends
    }
}

/// The pair of dense indices, the smaller first.
fn ordered(a: VertexIndex, b: VertexIndex) -> [u32; 2] {
    let (a, b) = (a.at() as u32, b.at() as u32);
    if a < b { [a, b] } else { [b, a] }
}

/// The lookup of the edges of `cage`, after checking their ends.
fn edge_lookup(
    cage: &Cage,
    vertices: &IdTable<CageVertexId, VertexIndex>,
    edges: &IdTable<CageEdgeId, EdgeIndex>,
) -> Result<EdgeLookup, CageError> {
    let mut ends = Vec::with_capacity(edges.len());
    let mut entries = Vec::with_capacity(edges.len());
    for (rank, &edge_id) in edges.ids().iter().enumerate() {
        let [a, b] = cage.edge(edge_id).vertices;
        let end = |vertex: CageVertexId| {
            vertices
                .index(vertex)
                .ok_or(CageError::EdgeVertexMissing { edge: edge_id, vertex })
        };
        let (from, to) = (end(a)?, end(b)?);
        if from == to {
            return Err(CageError::EdgeEndsEqual(edge_id));
        }
        ends.push([from, to]);
        entries.push((ordered(from, to), EdgeIndex::from_at(rank)));
    }
    entries.sort_by(|(ka, ea), (kb, eb)| ka.cmp(kb).then(ea.cmp(eb)));
    for pair in entries.windows(2) {
        if pair[0].0 == pair[1].0 {
            return Err(CageError::DuplicateEdge {
                edge: edges.id(pair[1].1),
                other: edges.id(pair[0].1),
            });
        }
    }
    Ok(EdgeLookup { entries, ends })
}
