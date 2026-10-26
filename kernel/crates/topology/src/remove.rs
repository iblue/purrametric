//! Removing: objects are never removed from an arena directly, only by these methods, which remove in cascade so
//! that no object of the world reaches a removed one.

use crate::ids::{BodyId, EdgeId, FaceId, LaneId, VertexId};
use crate::world::{World, local_invariant};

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
    /// empty; `regroup_shells` or `remove_body` clears it.
    ///
    /// # Cost
    /// O(lanes of the face).
    pub fn remove_face(&mut self, face: FaceId) {
        let loops = self.faces.get(face).loops.clone();
        let mut bare = Vec::new();
        for r#loop in loops.iter() {
            let lanes = self.loops.get(r#loop).lanes.clone();
            for lane in lanes.iter() {
                let edge = self.lanes.get(lane).edge;
                self.unlink_lane(lane);
                self.lanes.remove(lane);
                if self.edges.get(edge).lane_count() == 0 {
                    bare.push(edge);
                }
            }
            self.loops.remove(r#loop);
        }
        self.faces.remove(face);
        for edge in bare {
            self.remove_edge(edge);
        }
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
            local_invariant(
                e.name.iter().cloned().collect(),
                "only an edge without lanes is removed".to_string(),
            );
        }
        let ends = [e.start, e.end];
        for vertex in ends.into_iter().flatten() {
            self.unlink_edge(vertex, edge);
        }
        self.edges.remove(edge);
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

    /// Removes the lane from the lanes of its edge, keeping the first slot filled; the loop is left to the caller.
    fn unlink_lane(&mut self, lane: LaneId) {
        let edge = self.lanes.get(lane).edge;
        let e = self.edges.get_mut(edge);
        match e.lanes {
            [Some(a), b] if a == lane => e.lanes = [b, None],
            [a, Some(b)] if b == lane => e.lanes = [a, None],
            _ => {
                let names = e.name.iter().cloned().collect();
                local_invariant(names, "a lane is listed at its edge".to_string());
            }
        }
    }
}
