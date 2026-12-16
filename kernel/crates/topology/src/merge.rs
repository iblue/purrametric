//! Merging: two vertices that are one point, two edges that describe the same curve (e.g. a cut edge of the target
//! of a boolean with its counterpart in the tool), two faces on the same surface across the edges between them, two
//! edges that continue each other on the same curve at a vertex between them alone, and the two ends of a closed edge
//! alone at its vertex into a ring edge. Combinatorial: which object
//! survives and its tolerance, and the curves in the parameter plane of the lanes that move or grow, come from the
//! caller; whether two faces lie on the same surface and two edges on the same curve is the caller's geometric
//! decision.
//!
//! Names: a merged face or edge gets [`Name::merged_or_single`] from the names of both, so that a reference to either
//! finds it; an edge new in the feature has no name yet and contributes none. The topology forms no other name.

use pm_geometry::{Curve, PCurve};
use pm_naming::Name;
use pm_numerics::{Comparison, compare_parameters};

use crate::LOOP_LANES_INLINE;
use crate::ids::{EdgeId, FaceId, LaneId, VertexId};
use crate::world::{World, local_invariant, local_tol};
use pm_arena::SmallList;

impl World {
    /// Replaces `remove` by `keep` in all its edges and removes it. An edge between the two becomes a closed edge at
    /// `keep`, listed there once; that its curve is closed is the caller's concern. `tol` is the new tolerance of
    /// `keep`, enclosing both points, which the caller computes; `keep` keeps its name. Lanes do not change: they
    /// reach vertices through their edges.
    ///
    /// # Preconditions
    /// `keep` ≠ `remove`, both alive; `tol` at most the bound of the world ([`World::tolerance_bound`]). Otherwise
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
        let tol = local_tol(Some(tol), v.name.as_ref(), self.tolerance_bound());
        self.vertices.get_mut(keep).tol = tol;
    }

    /// Contracts an edge to its start vertex: its lanes leave their loops, which close over the vertex that is left,
    /// the end vertex is replaced by the start in all its edges ([`World::merge_vertices`]), and the edge goes. For an
    /// edge that is no edge at the tolerance of its ends: shorter than the smallest edge that tolerance allows, so that
    /// its two vertices are one point. `tol` is the new tolerance of the vertex that stays, enclosing both points, which
    /// the caller computes; it keeps its name and its point, which the caller may move.
    ///
    /// Euler–Poincaré stays balanced: a vertex and an edge go, no loop and no face.
    ///
    /// # Preconditions
    /// The edge has two different vertices; every loop one of its lanes lies in holds a lane of another edge (a loop
    /// of the edge alone would go with it, and its face would bound another region); `tol` at most the bound of the
    /// world ([`World::tolerance_bound`]). Otherwise [`pm_errors::BugKind::LocalInvariant`]. That the curves of the
    /// edges at both vertices end within `tol` of the vertex that stays is the caller's geometric decision, which the
    /// geometric check verifies.
    ///
    /// # Parameters
    /// - `edge`: the edge that goes.
    /// - `tol`: the tolerance of its start vertex afterwards, which encloses the points of both vertices.
    ///
    /// # Cost
    /// O(length of the loops of its lanes + edges of its end vertex · edges of its start vertex).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Line2, PCurve, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// // A sheet of one triangle in the plane z = 0, whose third side is 0.00002 long.
    /// let corners = [Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 2e-5, 0.0)];
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Sheet, Name::numbered(None, Token::Body, 1));
    /// let shell = world.add_shell(body);
    /// let vertices = corners.map(|p| world.add_vertex(p, None, None));
    /// let lanes: Vec<LaneSpec> = (0..3)
    ///     .map(|i| {
    ///         let (a, b) = (corners[i], corners[(i + 1) % 3]);
    ///         let (length, along) = ((b - a).length(), (b - a).normalized().expect("distinct corners"));
    ///         let (from, to) = (Some(vertices[i]), Some(vertices[(i + 1) % 3]));
    ///         let edge = world.add_edge(Curve::Line(Line::new(a, along)), 0.0, length, from, to, None, None);
    ///         let pcurve = PCurve::Line2(Line2::new(Vec2::new(a.x, a.y), Vec2::new(along.x, along.y)));
    ///         LaneSpec { edge, direction: Direction::Along, pcurve }
    ///     })
    ///     .collect();
    /// let short = lanes[1].edge;
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let name = Name::numbered(None, Token::Side, 1);
    /// let face = world.add_face(shell, plane, Facing::Outward, name, None, vec![LoopSpec { lanes }]);
    /// // The short side goes: its two vertices are one, and the loop of the face has two lanes.
    /// world.contract_edge(short, 3e-5);
    /// assert_eq!(world.face(face).lanes().count(), 2);
    /// assert_eq!((world.edges().live(), world.vertices().live()), (2, 2));
    /// assert_eq!(world.vertex(vertices[1]).tolerance(), 3e-5);
    /// ```
    pub fn contract_edge(&mut self, edge: EdgeId, tol: f64) {
        let e = self.edges.get(edge);
        let fail = |detail: &str| -> ! { local_invariant(&e.name, detail.to_string()) };
        let (Some(start), Some(end)) = (e.start, e.end) else {
            fail("a contracted edge has vertices");
        };
        if start == end {
            fail("a contracted edge has two different vertices");
        }
        let lanes = e.lanes;
        for lane in lanes.into_iter().flatten() {
            let r#loop = self.lanes.get(lane).r#loop;
            let others = self
                .loops
                .get(r#loop)
                .lanes
                .iter()
                .any(|l| self.lanes.get(l).edge != edge);
            if !others {
                fail("a loop of a contracted edge holds a lane of another edge");
            }
        }
        for lane in lanes.into_iter().flatten() {
            let r#loop = self.lanes.get(lane).r#loop;
            let at = self.position(r#loop, lane);
            self.loops.get_mut(r#loop).lanes.remove(at);
            self.unlink_lane(lane);
            self.lanes.remove(lane);
        }
        self.merge_vertices(start, end, tol);
        self.remove_edge(edge);
    }

    /// Merges two edges that describe the same curve. The lanes of `remove` become lanes of `keep`, at the same place
    /// in their loops; `remove` is removed. `opposite`: the edges run against each other, and the direction of the
    /// moved lanes is switched. A parameter and not derived from the vertices, because ring edges and closed edges
    /// have no direction from their vertices. `pcurves` are the new curves in the parameter plane of the moved lanes,
    /// in the order of the lanes of `remove`, in the parameter of the curve of `keep`; empty if both edges have the
    /// same curve over the same range and run the same way, then the curves stay. `tol` is the new tolerance of
    /// `keep`, computed by the caller. The faces across the lanes are others than before: no lane of the merged edge
    /// records the side of a blend ([`crate::BlendSide`]).
    ///
    /// # Preconditions
    /// Both edges have the same vertices (swapped with `opposite`), merged before with [`World::merge_vertices`], or
    /// both are ring edges; together they have at most two lanes; `pcurves` is empty or has one curve per lane of
    /// `remove`; `tol` at most the bound of the world ([`World::tolerance_bound`]). Otherwise
    /// [`pm_errors::BugKind::LocalInvariant`].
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
        let tol = local_tol(Some(tol), k.name.as_ref(), self.tolerance_bound());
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
        self.forget_across(keep);
    }

    /// Merges `remove` into `keep`, two faces on the same surface that share at least one edge, and returns the
    /// vertices of the shared edges that remain, ascending: where two edges may now continue each other alone.
    ///
    /// The lanes of `remove` get `pcurves`, its loops move to `keep`, and `remove` goes. Then every shared edge goes,
    /// in the order of their IDs, with its vertices that have no other edges left:
    ///
    /// - **Lanes in two loops:** the loops are joined where the edge was. With p and q the two lanes, the loop of p
    ///   runs p X and the loop of q runs q Y; the loop of p becomes X Y, and the loop of q goes. Both lanes run
    ///   against each other, so X ends where Y begins and the other way round. A loop left empty goes as well (two
    ///   loops of a single closed or ring edge each, e.g. the meridians at which two halves of a torus meet). The
    ///   first shared edge always has its lanes in both faces; the inverse of [`World::split_face`] and of
    ///   [`World::cut_ring`].
    /// - **Lanes in one loop:** the edge has become a slit and goes with [`World::remove_slit`], e.g. the second of
    ///   two edges between two halves of an annulus, which leaves the outer and the inner circle as two loops (the
    ///   merge creates a hole), or the rest of a chain of shared edges, which goes edge by edge from its tip.
    ///
    /// An edge whose lanes lie at two places of the surface ([`crate::EdgeRef::lies_at_two_places`]) is not shared: the
    /// faces meet there at an angle where the surface meets itself (two pieces of the side face of a twisted sweep
    /// that has both rims on one side edge), and it stays, with both lanes in `keep`.
    ///
    /// `keep` keeps its ID, surface, facing and blend, and gets [`Name::merged_or_single`] of both names: the name of
    /// either part, or the name itself where both are pieces of one face. The edges and vertices that remain keep
    /// their names.
    ///
    /// Euler–Poincaré stays balanced, V − E + Σ_f (2 − L_f − 2 g_f) does not change: the first join takes a face and
    /// a loop and gives back the edge; a later join takes a loop and gives back the edge, or two loops and a ring
    /// edge on a surface periodic in both directions whose face is left without winding loops (g_f grows by one);
    /// [`World::remove_slit`] is balanced.
    ///
    /// The lanes of `remove` that become lanes of `keep` keep the side of a blend they record ([`crate::BlendSide`])
    /// where both faces are the same blend (two pieces of one blend face); in a face of another kind they are no lanes
    /// of that blend.
    ///
    /// # Preconditions
    /// `keep` ≠ `remove`, both in the same shell; at least one edge has one lane in each at one place, and every such
    /// edge has its lanes running against each other (one `Along`, one `Against`); `pcurves` is empty or has one curve per
    /// lane of `remove`, in the order of its loops and their lanes, each in the parameter plane of the surface of
    /// `keep`; empty only if both faces have the same surface and facing. A violation is
    /// [`pm_errors::BugKind::LocalInvariant`]. That `remove` lies on the surface of `keep` with its normal pointing
    /// the same way is the caller's geometric decision, which the geometric check verifies; the loops must be aligned
    /// by the caller afterwards on a periodic surface, since the topology evaluates no curves.
    ///
    /// # Cost
    /// O(lanes of both faces) for finding the shared edges, plus O(length of the loops) per shared edge; no
    /// allocation besides the lists of lanes and loops that change.
    pub fn merge_faces(&mut self, keep: FaceId, remove: FaceId, pcurves: Vec<PCurve>) -> Vec<VertexId> {
        let (k, r) = (self.faces.get(keep), self.faces.get(remove));
        let names = [k.name.clone(), r.name.clone()];
        let fail = |detail: &str| -> ! { local_invariant(&names, detail.to_string()) };
        if keep == remove {
            fail("a face is merged with another one");
        }
        if k.shell != r.shell {
            fail("merged faces lie in the same shell");
        }
        if pcurves.is_empty() && (k.surface != r.surface || k.facing != r.facing) {
            fail("faces merged without new curves in the parameter plane have the same surface and facing");
        }
        let lanes: Vec<LaneId> = self.face(remove).lanes().map(|l| l.id()).collect();
        if !pcurves.is_empty() && pcurves.len() != lanes.len() {
            fail("a merge gives one curve in the parameter plane per lane of the removed face, or none");
        }
        let other_blend = k.blend != r.blend;
        let mut shared: Vec<(EdgeId, LaneId, LaneId)> = Vec::new();
        for &q in &lanes {
            let Some(p) = self.lane(q).partner().filter(|p| p.face().id() == keep) else {
                continue;
            };
            if p.edge().lies_at_two_places() {
                continue;
            }
            if p.direction() == self.lanes.get(q).direction {
                fail("the lanes of an edge between merged faces run against each other");
            }
            shared.push((self.lanes.get(q).edge, p.id(), q));
        }
        shared.sort_unstable();
        let Some(&(_, p, q)) = shared.first() else {
            fail("merged faces share an edge");
        };
        for (&lane, pcurve) in lanes.iter().zip(pcurves) {
            self.lanes.get_mut(lane).pcurve = pcurve;
        }
        let mut ends: Vec<VertexId> = shared
            .iter()
            .flat_map(|&(e, _, _)| self.edges.get(e).vertices())
            .collect();
        self.join_at(p, q);
        let rest = self.faces.get(remove).loops.clone();
        self.move_loops(remove, keep, rest.as_slice());
        self.faces.remove(remove);
        for &(edge, p, q) in &shared[1..] {
            if self.edge(edge).is_slit() {
                self.remove_slit(edge);
            } else {
                self.join_at(p, q);
            }
        }
        if other_blend {
            self.forget_sides(&lanes);
        }
        self.faces.get_mut(keep).name = Name::merged_or_single(names.to_vec());
        ends.sort_unstable();
        ends.dedup();
        ends.retain(|&v| self.vertices.try_get(v).is_some());
        ends
    }

    /// Unites `remove` with `keep` at `vertex`, where the two faces touch without sharing an edge there: the loop of
    /// `remove` through the vertex is spliced into the loop of `keep` through it, so that the one loop passes the
    /// vertex twice; the other loops of `remove` become loops of `keep`, and `remove` goes. E.g. two triangles of one
    /// plane that meet in a point at the end of a round that both cap: rerouted past the vertex along the cap, the
    /// loop bounds one connected face.
    ///
    /// The loop of `keep`, running X a b with a the lane that ends at the vertex, becomes X a Y b with Y the loop of
    /// `remove` from the lane that leaves the vertex around to the lane that ends at it. `keep` keeps its ID, surface,
    /// facing and blend, and gets [`Name::merged_or_single`] of both names. No edge and no vertex changes.
    ///
    /// The local invariants hold afterwards. The united face is two regions that meet in one point, which the formula
    /// of Euler and Poincaré counts as two faces: it holds again once the caller has rerouted the loop past the
    /// vertex ([`World::reroute_loop`]), which the caller does.
    ///
    /// # Preconditions
    /// `keep` ≠ `remove`, both in the same shell, with the same surface and facing; each has exactly one lane that ends
    /// at `vertex`, and no edge at the vertex has a lane in each. A violation is
    /// [`pm_errors::BugKind::LocalInvariant`]. That the curves of both faces in the parameter plane meet at the same
    /// place at the vertex (on a periodic surface they can lie a period apart) is the caller's geometric decision, since
    /// the topology evaluates no curves.
    ///
    /// # Cost
    /// O(lanes of both faces).
    pub fn unite_faces_at(&mut self, keep: FaceId, remove: FaceId, vertex: VertexId) {
        let (k, r) = (self.faces.get(keep), self.faces.get(remove));
        let names = [k.name.clone(), r.name.clone()];
        let fail = |detail: &str| -> ! { local_invariant(&names, detail.to_string()) };
        if keep == remove {
            fail("a face is united with another one");
        }
        if k.shell != r.shell {
            fail("united faces lie in the same shell");
        }
        if k.surface != r.surface || k.facing != r.facing {
            fail("united faces have the same surface and facing");
        }
        let ending_at = |world: &World, face: FaceId| -> Vec<LaneId> {
            world
                .face(face)
                .lanes()
                .filter(|l| l.end_vertex().is_some_and(|v| v.id() == vertex))
                .map(|l| l.id())
                .collect()
        };
        let (&[a], &[c]) = (ending_at(self, keep).as_slice(), ending_at(self, remove).as_slice()) else {
            fail("each of two faces united at a vertex has exactly one lane that ends there");
        };
        let shares_an_edge = self
            .vertex(vertex)
            .edges()
            .any(|e| e.faces().any(|f| f.id() == keep) && e.faces().any(|f| f.id() == remove));
        if shares_an_edge {
            fail("faces united at a vertex share no edge there");
        }
        if k.blend != r.blend {
            let moved: Vec<LaneId> = self.face(remove).lanes().map(|l| l.id()).collect();
            self.forget_sides(&moved);
        }
        let (into, round) = (self.lanes.get(a).r#loop, self.lanes.get(c).r#loop);
        // The loop of `remove` from the lane after c, which leaves the vertex, around to c.
        let (_, from_c) = self.arcs(round, c, c);
        let leaving: Vec<LaneId> = from_c[1..].iter().copied().chain([c]).collect();
        let (_, from_a) = self.arcs(into, a, a);
        let mut lanes: SmallList<LaneId, LOOP_LANES_INLINE> = SmallList::from_slice(&[a]);
        for &lane in &leaving {
            lanes.push(lane);
            self.lanes.get_mut(lane).r#loop = into;
        }
        for &lane in &from_a[1..] {
            lanes.push(lane);
        }
        self.loops.get_mut(into).lanes = lanes;
        self.drop_loop(round);
        let rest = self.faces.get(remove).loops.clone();
        self.move_loops(remove, keep, rest.as_slice());
        self.faces.remove(remove);
        self.faces.get_mut(keep).name = Name::merged_or_single(names.to_vec());
    }

    /// Merges the two edges at `vertex`, which has no other edge, into `keep`, the inverse of [`World::split_edge`]:
    /// `keep` grows over the other edge to its far vertex, which it reaches at the parameter `t` of its own curve
    /// (t > t1 if `keep` ends at `vertex`, t < t0 if it starts there); the other edge, its lanes and `vertex` go. The
    /// lanes of `keep` stay in their loops, where the lanes of the other edge followed or preceded them; with
    /// `pcurves` not empty they get these curves in the parameter plane, one per lane of `keep` in its order, over
    /// the grown range. Empty if the curves of the lanes of `keep` hold over the grown range as they are, e.g. for
    /// the two pieces of a split edge, which share their curves. If the far vertex is the other end of `keep`, `keep`
    /// becomes a closed edge there.
    ///
    /// `keep` gets the tolerance `tol`, which the caller computes, `smooth` only if both were smooth, and
    /// [`Name::merged_or_single`] of the names of both, without the name of an edge new in the feature; the name of
    /// `vertex` goes with it. A lane of `keep` keeps the side of a blend it records ([`crate::BlendSide`]) only where the
    /// lane of the other edge in its loop records the same.
    ///
    /// Euler–Poincaré stays balanced: one vertex and one edge fewer.
    ///
    /// # Preconditions
    /// `vertex` has exactly two edges, `keep` and another, each with `vertex` at one of its ends only (no closed
    /// edge); `t` lies beyond the range of `keep` at `vertex`, also beyond the parameter resolution; both edges have
    /// as many lanes, and every lane of the other edge follows or precedes a lane of `keep` in its loop; `pcurves` is
    /// empty or has one curve per lane of `keep`; `tol` at most the bound of the world ([`World::tolerance_bound`]).
    /// Otherwise [`pm_errors::BugKind::LocalInvariant`]. That both edges lie on the curve of `keep` is the caller's
    /// geometric decision, which the geometric check verifies.
    ///
    /// # Cost
    /// O(length of the loops of the lanes + edges of the far vertex).
    pub fn merge_edges_at(&mut self, vertex: VertexId, keep: EdgeId, t: f64, pcurves: Vec<PCurve>, tol: f64) {
        self.merge_at(vertex, keep, t, None, pcurves, tol);
    }

    /// [`World::merge_edges_at`] where the curve of `keep` does not reach the grown range (the data of an
    /// intersection, which end where they end): `keep` takes `curve`, its curve extended across the end of its data
    /// beyond the vertex, the geometry of the edge that grows there.
    ///
    /// # Preconditions
    /// As for [`World::merge_edges_at`]; `curve` is the curve of `keep` over its range up to the rounding of its
    /// data, at the same parameter, and reaches t. That it does is the caller's geometric decision, which the geometric
    /// check verifies.
    ///
    /// # Cost
    /// As for [`World::merge_edges_at`].
    pub fn merge_edges_at_along(
        &mut self,
        vertex: VertexId,
        keep: EdgeId,
        t: f64,
        curve: Curve,
        pcurves: Vec<PCurve>,
        tol: f64,
    ) {
        self.merge_at(vertex, keep, t, Some(curve), pcurves, tol);
    }

    /// [`World::merge_edges_at`], with the curve of `keep` replaced by `curve` where given.
    fn merge_at(
        &mut self,
        vertex: VertexId,
        keep: EdgeId,
        t: f64,
        curve: Option<Curve>,
        pcurves: Vec<PCurve>,
        tol: f64,
    ) {
        let v = self.vertices.get(vertex);
        let names: Vec<Name> = v.name.iter().cloned().collect();
        let fail = |detail: &str| -> ! { local_invariant(&names, detail.to_string()) };
        if v.edges.len() != 2 || !v.edges.contains(keep) {
            fail("a vertex where edges are merged has exactly two, the kept one among them");
        }
        let other = v.edges.iter().find(|&e| e != keep).unwrap_or_else(|| {
            fail("a vertex where edges are merged has two different edges");
        });
        let (k, o) = (self.edges.get(keep).clone(), self.edges.get(other).clone());
        if k.start == k.end || o.start == o.end {
            fail("edges merged at a vertex reach it at one of their ends only");
        }
        let at_end = k.end == Some(vertex);
        // Beyond the end at the vertex by more than the parameter resolution: a parameter within the resolution of the
        // end is that end, and the edge would not grow.
        let (at, outward) = if at_end {
            (k.t1, Comparison::Greater)
        } else {
            (k.t0, Comparison::Less)
        };
        if compare_parameters(t, at) != outward {
            fail("a merged edge grows beyond its range at the vertex");
        }
        let far = if o.start == Some(vertex) { o.end } else { o.start };
        if k.lane_count() != o.lane_count() {
            fail("edges merged at a vertex have as many lanes");
        }
        for lane in o.lanes() {
            let l = self.lanes.get(lane).r#loop;
            let list = self.loops.get(l).lanes.as_slice();
            let i = self.position(l, lane);
            let n = list.len();
            let (before, after) = (list[(i + n - 1) % n], list[(i + 1) % n]);
            if !k.lanes().any(|x| x == before || x == after) {
                fail("every lane of an edge merged away lies next to a lane of the kept edge in its loop");
            }
        }
        if !pcurves.is_empty() && pcurves.len() != k.lane_count() {
            fail("a merge gives one curve in the parameter plane per lane of the kept edge, or none");
        }
        let names: Vec<Name> = k.name.iter().chain(&o.name).cloned().collect();
        let tol = local_tol(Some(tol), k.name.as_ref(), self.tolerance_bound());
        for lane in o.lanes() {
            let l = self.lanes.get(lane).r#loop;
            let i = self.position(l, lane);
            // The lane of the kept edge in the same loop goes on over the merged range: one contact curve of a blend
            // only where both pieces record the same side.
            let side = self.lanes.get(lane).blend_side;
            if let Some(kept) = k.lanes().find(|&x| self.lanes.get(x).r#loop == l)
                && self.lanes.get(kept).blend_side != side
            {
                self.lanes.get_mut(kept).blend_side = None;
            }
            self.loops.get_mut(l).lanes.remove(i);
            self.unlink_lane(lane);
            self.lanes.remove(lane);
        }
        for (lane, pcurve) in k.lanes().zip(pcurves) {
            self.lanes.get_mut(lane).pcurve = pcurve;
        }
        if let Some(far) = far {
            let listed = &mut self.vertices.get_mut(far).edges;
            if let Some(i) = listed.position(other) {
                listed.remove(i);
            }
            if !listed.contains(keep) {
                listed.push(keep);
            }
        }
        self.vertices.remove(vertex);
        self.edges.remove(other);
        let e = self.edges.get_mut(keep);
        if at_end {
            e.t1 = t;
            e.end = far;
        } else {
            e.t0 = t;
            e.start = far;
        }
        e.tol = tol;
        e.smooth = k.smooth && o.smooth;
        e.name = (!names.is_empty()).then(|| Name::merged_or_single(names));
        if let Some(curve) = curve {
            e.curve = curve;
        }
    }

    /// Turns a closed edge alone at its vertex into a ring edge: the vertex goes, the edge keeps its range, lanes,
    /// tolerance and name. The last step of merging edges at a vertex, when the two edges there are the two ends of
    /// one edge, e.g. a circle split at two vertices whose arcs were merged at one of them; the inverse of splitting a
    /// ring edge with [`World::split_edge`]. A loop of the ring stays its only lane, as a closed edge alone at its
    /// vertex is the only lane of its loops. That the range of the edge is one period of its curve is the caller's
    /// geometric decision.
    ///
    /// Euler–Poincaré stays balanced: a vertex and an edge with vertices fewer, and a ring edge does not count.
    ///
    /// # Preconditions
    /// The edge is closed and its vertex has no other edge. Otherwise [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(1).
    pub fn make_ring(&mut self, edge: EdgeId) {
        let e = self.edges.get(edge);
        let Some(vertex) = e.start.filter(|&v| e.end == Some(v)) else {
            local_invariant(&e.name, "only a closed edge becomes a ring edge".to_string());
        };
        if self.vertices.get(vertex).edges.len() != 1 {
            local_invariant(
                &e.name,
                "a closed edge becomes a ring edge alone at its vertex".to_string(),
            );
        }
        self.vertices.remove(vertex);
        let e = self.edges.get_mut(edge);
        e.start = None;
        e.end = None;
    }

    /// Collapses an edge of one lane into its start vertex: the lane leaves its loop, the end vertex is merged into the
    /// start ([`World::merge_vertices`], every other edge of the end then ends at the start), and the edge goes. The
    /// loop then runs from the lane before it straight into the lane after it, through the start vertex: for an edge so
    /// short that it lies within the tolerance `tol` of one point, e.g. a sliver of the rim of a sheet that knitting
    /// with a tolerance closes. `tol` is the new tolerance of the start vertex, enclosing the points of both vertices
    /// and the ends of the curves of the lanes that meet there, which the caller computes; the start keeps its name.
    ///
    /// Euler–Poincaré stays balanced: a vertex and an edge fewer.
    ///
    /// # Preconditions
    /// The edge has one lane and two different vertices, and its loop another lane; `tol` at most `MAX_LOCAL_TOL`.
    /// Otherwise [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(length of the loop + edges of the end vertex · edges of the start).
    pub fn collapse_edge(&mut self, edge: EdgeId, tol: f64) {
        let e = self.edges.get(edge);
        let fail = |detail: &str| -> ! { local_invariant(&e.name, detail.to_string()) };
        let [Some(lane), None] = e.lanes else {
            fail("a collapsed edge has one lane");
        };
        let (Some(start), Some(end)) = (e.start, e.end) else {
            fail("a collapsed edge has two vertices");
        };
        if start == end {
            fail("a collapsed edge has two different vertices");
        }
        let r#loop = self.lanes.get(lane).r#loop;
        if self.loops.get(r#loop).lanes.len() < 2 {
            fail("the loop of a collapsed edge keeps another lane");
        }
        let at = self.position(r#loop, lane);
        self.loops.get_mut(r#loop).lanes.remove(at);
        self.unlink_lane(lane);
        self.lanes.remove(lane);
        self.merge_vertices(start, end, tol);
        self.remove_edge(edge);
    }

    /// Joins the loops of the lanes `p` and `q` of one edge, which run against each other in two different loops,
    /// where the edge was: the loop of p, running p X, becomes X Y with Y the loop of q after q; the loop of q goes,
    /// and so does the loop of p if it is left empty. Then the edge goes with its vertices that have no other edges.
    /// The faces of both loops are the caller's: the loop of q may lie in another face, which it leaves.
    ///
    /// # Cost
    /// O(length of both loops).
    fn join_at(&mut self, p: LaneId, q: LaneId) {
        let (lp, lq) = (self.lanes.get(p).r#loop, self.lanes.get(q).r#loop);
        let edge = self.lanes.get(p).edge;
        let (_, round_p) = self.arcs(lp, p, p);
        let (_, round_q) = self.arcs(lq, q, q);
        let mut lanes: SmallList<LaneId, LOOP_LANES_INLINE> = SmallList::from_slice(&round_p[1..]);
        for &lane in &round_q[1..] {
            lanes.push(lane);
            self.lanes.get_mut(lane).r#loop = lp;
        }
        self.drop_loop(lq);
        for lane in [p, q] {
            self.unlink_lane(lane);
            self.lanes.remove(lane);
        }
        if lanes.is_empty() {
            self.drop_loop(lp);
        } else {
            self.loops.get_mut(lp).lanes = lanes;
        }
        self.remove_edge(edge);
    }
}
