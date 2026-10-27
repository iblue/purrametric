//! Merging: two vertices that are one point, and two edges that describe the same curve, e.g. a cut edge of the
//! target of a boolean with its counterpart in the tool. Combinatorial: which object survives and its tolerance, and
//! the curves in the parameter plane of the lanes that move, come from the caller.

use pm_geometry::PCurve;

use crate::ids::{EdgeId, VertexId};
use crate::world::{World, local_invariant, local_tol};

impl World {
    /// Replaces `remove` by `keep` in all its edges and removes it. An edge between the two becomes a closed edge at
    /// `keep`, listed there once; that its curve is closed is the caller's concern. `tol` is the new tolerance of
    /// `keep`, enclosing both points, which the caller computes; `keep` keeps its name. Lanes do not change: they
    /// reach vertices through their edges.
    ///
    /// # Preconditions
    /// `keep` ≠ `remove`, both alive; `tol` at most `MAX_LOCAL_TOL`. Otherwise
    /// [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(edges of `remove` · edges of `keep`).
    pub fn merge_vertices(&mut self, keep: VertexId, remove: VertexId, tol: f64) {
        if keep == remove {
            let name = self.vertices.get(keep).name.clone();
            local_invariant(&name, "a vertex is merged with another one".to_string());
        }
        let edges = self.vertices.get(remove).edges.clone();
        for edge in edges.iter() {
            let e = self.edges.get_mut(edge);
            if e.start == Some(remove) {
                e.start = Some(keep);
            }
            if e.end == Some(remove) {
                e.end = Some(keep);
            }
            let listed = &mut self.vertices.get_mut(keep).edges;
            if !listed.contains(edge) {
                listed.push(edge);
            }
        }
        self.vertices.remove(remove);
        let v = self.vertices.get(keep);
        let tol = local_tol(Some(tol), v.name.as_ref());
        self.vertices.get_mut(keep).tol = tol;
    }

    /// Merges two edges that describe the same curve. The lanes of `remove` become lanes of `keep`, at the same place
    /// in their loops; `remove` is removed. `opposite`: the edges run against each other, and the direction of the
    /// moved lanes is switched. A parameter and not derived from the vertices, because ring edges and closed edges
    /// have no direction from their vertices. `pcurves` are the new curves in the parameter plane of the moved lanes,
    /// in the order of the lanes of `remove`, in the parameter of the curve of `keep`; empty if both edges have the
    /// same curve over the same range and run the same way, then the curves stay. `tol` is the new tolerance of
    /// `keep`, computed by the caller.
    ///
    /// # Preconditions
    /// Both edges have the same vertices (swapped with `opposite`), merged before with [`World::merge_vertices`], or
    /// both are ring edges; together they have at most two lanes; `pcurves` is empty or has one curve per lane of
    /// `remove`; `tol` at most `MAX_LOCAL_TOL`. Otherwise [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(1) besides removing `remove` from the edges of its vertices.
    pub fn merge_edges(&mut self, keep: EdgeId, remove: EdgeId, opposite: bool, pcurves: Vec<PCurve>, tol: f64) {
        let k = self.edges.get(keep);
        let r = self.edges.get(remove).clone();
        let fail = |detail: &str| -> ! { local_invariant(&k.name, detail.to_string()) };
        if keep == remove {
            fail("an edge is merged with another one");
        }
        let ends = if opposite { (r.end, r.start) } else { (r.start, r.end) };
        if (k.start, k.end) != ends {
            fail("merged edges have the same vertices");
        }
        if k.lane_count() + r.lane_count() > 2 {
            fail("a merged edge has at most two lanes");
        }
        if !pcurves.is_empty() && pcurves.len() != r.lane_count() {
            fail("a merge gives one curve in the parameter plane per moved lane, or none");
        }
        let tol = local_tol(Some(tol), k.name.as_ref());
        let mut pcurves = pcurves.into_iter();
        for lane in r.lanes() {
            let l = self.lanes.get_mut(lane);
            l.edge = keep;
            if opposite {
                l.direction = l.direction.reversed();
            }
            if let Some(pcurve) = pcurves.next() {
                l.pcurve = pcurve;
            }
            let e = self.edges.get_mut(keep);
            match e.lanes {
                [None, _] => e.lanes[0] = Some(lane),
                _ => e.lanes[1] = Some(lane),
            }
        }
        for vertex in r.vertices() {
            let listed = &mut self.vertices.get_mut(vertex).edges;
            if let Some(i) = listed.position(remove) {
                listed.remove(i);
            }
        }
        self.edges.remove(remove);
        self.edges.get_mut(keep).tol = tol;
    }
}
