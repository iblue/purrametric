//! Removing: objects are never removed from an arena directly, only by these methods, which remove in cascade so
//! that no object of the world reaches a removed one.

use crate::LOOP_LANES_INLINE;
use crate::ids::{BodyId, EdgeId, FaceId, LaneId, LoopId, VertexId};
use crate::world::{World, local_invariant};
use pm_arena::SmallList;

impl World {
    /// Removes the body in cascade: the faces of its shells with [`World::remove_face`] in the order of their IDs,
    /// then the shells, then the body.
    ///
    /// # Cost
    /// O(faces of the world) for finding the faces, plus O(lanes of the body · length of their loops).
    pub fn remove_body(&mut self, body: BodyId) {
        let faces: Vec<FaceId> = self.body(body).faces().map(|f| f.id()).collect();
        for face in faces {
            self.remove_face(face);
        }
        let shells = self.bodies.get(body).shells.clone();
        for shell in shells.iter() {
            self.shells.remove(shell);
        }
        self.bodies.remove(body);
    }

    /// Removes the face in cascade: its loops and lanes (each removed from the lanes of its edge), then the edges left
    /// without lanes, in the order they occurred, then the vertices left without edges. First the lanes, then the
    /// edges: an edge with both lanes in this face (a slit) is removed once. The shell stays, even if it becomes
    /// empty; `regroup_shells` or `remove_body` clears it. A lane of another face across it no longer records the side
    /// of a blend ([`crate::BlendSide`]): the support it named is gone.
    ///
    /// # Cost
    /// O(lanes of the face).
    pub fn remove_face(&mut self, face: FaceId) {
        let mut bare = Vec::new();
        self.retire_face(face, &mut bare);
        for edge in bare {
            self.remove_edge(edge);
        }
    }

    /// Retire the Face and its Lanes, deferring the cascade for Edges that
    /// lose their last Lane until the remaining boundary is installed.
    pub(crate) fn retire_face(&mut self, face: FaceId, bare: &mut Vec<EdgeId>) {
        let loops = self.faces.get(face).loops.clone();
        for r#loop in loops.iter() {
            let lanes = self.loops.get(r#loop).lanes.clone();
            for lane in lanes.iter() {
                self.retire_lane(lane, bare);
            }
            self.loops.remove(r#loop);
        }
        self.faces.remove(face);
    }

    /// Append the Edge exactly when its last old Lane goes.
    pub(crate) fn retire_lane(&mut self, lane: LaneId, bare: &mut Vec<EdgeId>) {
        let edge = self.lanes.get(lane).edge;
        self.unlink_lane(lane);
        self.lanes.remove(lane);
        self.forget_across(edge);
        if self.edges.get(edge).lane_count() == 0 {
            bare.push(edge);
        }
    }

    /// Removes the face with its loops and lanes (each removed from the lanes of its edge), and nothing else: its edges
    /// and vertices stay, an edge perhaps without lanes, for faces that replace it on the same edges (the regions a face
    /// is split into where they are planned on its edges before they exist). The shell stays, even if it becomes empty.
    /// The lanes of other faces across it keep the side of a blend they record ([`crate::BlendSide`]): the faces that
    /// replace it are pieces of the same support.
    ///
    /// # Cost
    /// O(lanes of the face).
    pub fn strip_face(&mut self, face: FaceId) {
        let loops = self.faces.get(face).loops.clone();
        for r#loop in loops.iter() {
            let lanes = self.loops.get(r#loop).lanes.clone();
            for lane in lanes.iter() {
                self.unlink_lane(lane);
                self.lanes.remove(lane);
            }
            self.loops.remove(r#loop);
        }
        self.faces.remove(face);
    }

    /// Removes an edge without lanes, then its vertices if they have no edges left. For edges an operation created and
    /// then did not need.
    ///
    /// # Preconditions
    /// The edge has no lanes, otherwise [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(edges of its vertices).
    pub fn remove_edge(&mut self, edge: EdgeId) {
        let e = self.edges.get(edge);
        if e.lane_count() != 0 {
            local_invariant(&e.name, "only an edge without lanes is removed".to_string());
        }
        for vertex in e.vertices() {
            self.unlink_edge(vertex, edge);
        }
        self.edges.remove(edge);
    }

    /// Removes a slit (see [`crate::EdgeRef::is_slit`]): both lanes of the edge leave their loop L, then the edge goes
    /// and with it each of its vertices left without edges. With p and q the two lanes in the order of L, L runs
    /// p A q B, where A and B are the lanes between them (cyclic):
    ///
    /// - **A or B is empty:** the slit ends inside the face at the vertex between p and q, its tip, which has no
    ///   other edge and goes with it; L keeps the other part. The inverse of one edge of [`World::insert_slit`].
    /// - **Both are not empty:** the slit bridges two boundaries of the face. L keeps B, and a new loop of the face
    ///   gets A. The inverse of one edge of [`World::join_loops`], e.g. a bridge from the rim to a hole leaves the
    ///   rim and the hole, and a bridge between the two rims of the mantle of a cylinder leaves both rims.
    /// - **Both are empty:** L was the slit alone, the rest of a tree of slits whose other edges went before; L goes,
    ///   and both vertices with it.
    ///
    /// The face stays one: its interior only grows by the edge. The edge has no name yet if the operation that
    /// imprinted it removes it; an edge with a name loses it with the edge, as with [`World::remove_face`].
    ///
    /// Euler–Poincaré stays balanced, V − E + Σ_f (2 − L_f) does not change: −1 for the tip and +1 for the edge in
    /// the first case, +1 for the edge and −1 for the new loop in the second, −2 for the vertices, +1 for the edge
    /// and +1 for the removed loop in the third.
    ///
    /// # Preconditions
    /// The edge is a slit with two different vertices (a slit that is a closed edge cannot arise: a closed curve
    /// with the face on both sides in one loop would cut the face apart), otherwise
    /// [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(length of L + edges of the vertices of the edge); a new loop in the second case, besides no allocation up to
    /// [`LOOP_LANES_INLINE`] lanes in L.
    pub fn remove_slit(&mut self, edge: EdgeId) {
        let e = self.edges.get(edge);
        let fail = |detail: &str| -> ! { local_invariant(&e.name, detail.to_string()) };
        if !self.edge(edge).is_slit() {
            fail("a removed slit has both lanes in the same loop");
        }
        if e.start == e.end {
            fail("a removed slit has two different vertices");
        }
        let [Some(p), Some(q)] = e.lanes else {
            fail("a removed slit has two lanes");
        };
        let r#loop = self.lanes.get(p).r#loop;
        let face = self.loops.get(r#loop).face;
        let (i, j) = (self.position(r#loop, p), self.position(r#loop, q));
        let (i, j) = (i.min(j), i.max(j));
        let lanes = self.loops.get(r#loop).lanes.as_slice();
        let a: SmallList<LaneId, LOOP_LANES_INLINE> = SmallList::from_slice(&lanes[i + 1..j]);
        let mut b: SmallList<LaneId, LOOP_LANES_INLINE> = SmallList::from_slice(&lanes[j + 1..]);
        for &lane in &lanes[..i] {
            b.push(lane);
        }
        for lane in [p, q] {
            self.unlink_lane(lane);
            self.lanes.remove(lane);
        }
        match (a.is_empty(), b.is_empty()) {
            (true, true) => self.drop_loop(r#loop),
            (false, true) => self.loops.get_mut(r#loop).lanes = a,
            (true, false) => self.loops.get_mut(r#loop).lanes = b,
            (false, false) => {
                self.loops.get_mut(r#loop).lanes = b;
                self.new_loop(face, a.as_slice());
            }
        }
        self.remove_edge(edge);
    }

    /// Removes a vertex without edges: a point an operation created and did not need.
    ///
    /// # Preconditions
    /// The vertex has no edges, otherwise [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(1).
    pub fn remove_bare_vertex(&mut self, vertex: VertexId) {
        let v = self.vertices.get(vertex);
        if !v.edges.is_empty() {
            local_invariant(&v.name, "only a vertex without edges is removed".to_string());
        }
        self.vertices.remove(vertex);
    }

    /// Removes `edge` from the edges of `vertex` if it is listed (a closed edge is listed once, so the second call for
    /// its other end finds nothing), and removes the vertex if it has no edges left.
    fn unlink_edge(&mut self, vertex: VertexId, edge: EdgeId) {
        let Some(v) = self.vertices.try_get(vertex) else {
            return;
        };
        let Some(i) = v.edges.position(edge) else {
            return;
        };
        let v = self.vertices.get_mut(vertex);
        v.edges.remove(i);
        if v.edges.is_empty() {
            self.vertices.remove(vertex);
        }
    }

    /// Removes the loop from the loops of its face and from the world; its lanes are the caller's.
    pub(crate) fn drop_loop(&mut self, r#loop: LoopId) {
        let face = self.loops.get(r#loop).face;
        let loops = &mut self.faces.get_mut(face).loops;
        let i = loops
            .position(r#loop)
            .expect("a loop is listed at its face, kept by every method");
        loops.remove(i);
        self.loops.remove(r#loop);
    }

    /// Clears the side of a blend that the lanes on `edge` record ([`crate::BlendSide`]): the face across them is gone
    /// or another one.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn forget_across(&mut self, edge: EdgeId) {
        for lane in self.edges.get(edge).lanes.into_iter().flatten() {
            self.lanes.get_mut(lane).blend_side = None;
        }
    }

    /// Clears the side of a blend that the lanes `lanes` record, those of them that still exist: they are no lanes of
    /// that blend any more.
    ///
    /// # Cost
    /// O(lanes).
    pub(crate) fn forget_sides(&mut self, lanes: &[LaneId]) {
        for &lane in lanes {
            if self.lanes.try_get(lane).is_some() {
                self.lanes.get_mut(lane).blend_side = None;
            }
        }
    }

    /// Removes the lane from the lanes of its edge, keeping the first slot filled; the loop is left to the caller.
    pub(crate) fn unlink_lane(&mut self, lane: LaneId) {
        let edge = self.lanes.get(lane).edge;
        let e = self.edges.get_mut(edge);
        match e.lanes {
            [Some(a), b] if a == lane => e.lanes = [b, None],
            [a, Some(b)] if b == lane => e.lanes = [a, None],
            _ => {
                local_invariant(&e.name, "a lane is listed at its edge".to_string());
            }
        }
    }
}
