//! Splitting: an edge at a vertex, a face along a chain of new edges, a closed chain cut into a face, two loops of a
//! face joined by a chain, and a chain from a loop that ends inside the face. Operations that imprint curves into
//! faces (boolean, blend) insert their chains with these methods; which of them, the order of the chains and the
//! geometric decisions (where a chain attaches to a loop, which loops fall into which piece) are the caller's.
//!
//! Also the inverses of merging, where two solids only touch: a lane taken off its edge onto an edge of its own, so
//! that the lanes at a line where four faces meet can be paired anew, and a vertex given once to every fan of faces
//! around it. Which lanes pair is the caller's geometric decision.
//!
//! All of them are combinatorial: the parameter and the vertex of a split, the lanes where a chain attaches and the
//! loops that move come from the caller. The exception are the windings in [`World::cut_ring`], read from the ends of
//! the curves in the parameter plane, a property of the stored data.

use std::cmp::Ordering;
use std::collections::BTreeSet;

use pm_geometry::SurfaceEval;
use pm_numerics::{Comparison, compare_exact, compare_parameters};

use crate::ids::{EdgeId, FaceId, LaneId, LoopId, VertexId};
use crate::objects::{Direction, Face, Lane, Loop};
use crate::small::SmallList;
use crate::spec::{LaneSpec, LoopSpec};
use crate::world::{World, local_invariant};

impl World {
    /// Splits the edge at t at `vertex`, which the caller created or chose (the topology does not evaluate curve(t)).
    /// The edge keeps its ID and ends at t; the new edge begins at t, runs to the old end and is returned, with the
    /// tolerance, `smooth` and the name of the original. Every lane of the edge is replaced in its loop by two lanes
    /// with the same curve in the parameter plane (the same object, defined over the whole parameter): along the
    /// edge the new lane follows the old one, against it it precedes it.
    ///
    /// A ring edge instead becomes a closed edge that begins and ends at `vertex`, over [t, t + (t1 − t0)]; no new
    /// edge and no new lane, so a loop of one lane stays closed. Returns empty then.
    ///
    /// # Preconditions
    /// For an edge with vertices t0 < t < t1, also beyond the parameter resolution, and `vertex` is not a vertex of
    /// the edge; for a ring edge t0 ≤ t < t1 (a parameter outside the caller brings into the range by multiples of
    /// the period) and `vertex` has no edges yet or other ones. Otherwise [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(length of the loops of the lanes); one new edge and one lane per lane of the edge.
    pub fn split_edge(&mut self, edge: EdgeId, t: f64, vertex: VertexId) -> Option<EdgeId> {
        let e = self.edges.get(edge).clone();
        self.vertices.get(vertex);
        let (Some(start), Some(end)) = (e.start, e.end) else {
            // The caller brings the parameter into the range by whole periods: the half-open range is the
            // precondition, checked as given.
            let in_range = compare_exact(e.t0, t, "a parameter brought into the range of a ring by the caller")
                != Ordering::Greater
                && compare_exact(t, e.t1, "a parameter brought into the range of a ring by the caller")
                    == Ordering::Less;
            if !in_range {
                local_invariant(
                    &e.name,
                    format!("a ring edge is split in [{}, {}), got {t}", e.t0, e.t1),
                );
            }
            let length = e.t1 - e.t0;
            let ring = self.edges.get_mut(edge);
            ring.t0 = t;
            ring.t1 = t + length;
            ring.start = Some(vertex);
            ring.end = Some(vertex);
            self.vertices.get_mut(vertex).edges.push(edge);
            return None;
        };
        // Inside beyond the parameter resolution of both ends: a parameter within the resolution of an end is that end,
        // where the edge has its vertex already, and a bug like one outside.
        let inside = matches!(
            (compare_parameters(t, e.t0), compare_parameters(t, e.t1)),
            (Comparison::Greater, Comparison::Less)
        );
        if !inside {
            local_invariant(
                &e.name,
                format!("an edge is split inside ({}, {}), got {t}", e.t0, e.t1),
            );
        }
        if vertex == start || vertex == end {
            local_invariant(&e.name, "an edge is split at a vertex that is not its own".to_string());
        }
        let piece = self.add_edge(e.curve.clone(), t, e.t1, Some(vertex), Some(end), e.tol, e.name.clone());
        self.edges.get_mut(piece).smooth = e.smooth;
        // add_edge listed the piece at the old end; the edge itself leaves it unless it also starts there (closed).
        if end != start {
            let ends = &mut self.vertices.get_mut(end).edges;
            let i = ends
                .position(edge)
                .expect("an edge is listed at its vertices, kept by every method");
            ends.remove(i);
        }
        self.vertices.get_mut(vertex).edges.push(edge);
        let first = self.edges.get_mut(edge);
        first.t1 = t;
        first.end = Some(vertex);
        for lane in e.lanes() {
            let l = self.lanes.get(lane).clone();
            let at = self.position(l.r#loop, lane);
            let at = match l.direction {
                Direction::Along => at + 1,
                Direction::Against => at,
            };
            let spec = LaneSpec {
                edge: piece,
                direction: l.direction,
                pcurve: l.pcurve,
            };
            self.new_lane(l.r#loop, at, spec);
        }
        Some(piece)
    }

    /// Takes `lane` off its edge, which has two lanes, onto a new edge with the same curve, range, vertices,
    /// tolerance, `smooth` and name, and returns the new edge. The lane keeps its direction, its curve in the
    /// parameter plane (the parameter of the curve does not change) and its place in its loop; the other lane stays.
    /// Both edges then have one lane, and the caller gives each a partner with [`World::merge_edges`]: the inverse of
    /// merging two edges of one lane each. The name is that of the original, as for every piece of a split object.
    ///
    /// Addition: the boolean needs it where two solids touch along a line and the lanes of both operands there have
    /// to be paired by the wedges of material between their faces, not by operand (see the boolean, phase 7). An edge
    /// never holds more than two lanes, so the pairs are exchanged through edges of one lane.
    ///
    /// Euler–Poincaré: one edge more; the shells of both lanes are open until the caller merges the edges.
    ///
    /// # Preconditions
    /// The edge of `lane` has two lanes. Otherwise [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(edges of the vertices of the edge) for listing the new edge there; one new edge.
    pub fn detach_lane(&mut self, lane: LaneId) -> EdgeId {
        let edge = self.lanes.get(lane).edge;
        let e = self.edges.get(edge).clone();
        if e.lane_count() != 2 {
            local_invariant(&e.name, "a lane is detached from an edge with two lanes".to_string());
        }
        let other = e.lanes().find(|&l| l != lane);
        let detached = self.add_edge(e.curve, e.t0, e.t1, e.start, e.end, e.tol, e.name);
        let d = self.edges.get_mut(detached);
        d.smooth = e.smooth;
        d.lanes = [Some(lane), None];
        self.edges.get_mut(edge).lanes = [other, None];
        self.lanes.get_mut(lane).edge = detached;
        detached
    }

    /// Gives every fan of faces around `vertex` a vertex of its own, as far as the edges of the fans can be told apart
    /// ([`crate::VertexRef::fan_edges`]): the first group of edges keeps `vertex`, every further one gets a new vertex
    /// at the same point with the same tolerance and name, and its edges end there instead. Edges without lanes, which
    /// belong to no fan, stay at `vertex`. Returns the vertices, `vertex` first, one per group; `vertex` alone if it
    /// has at most one. Fans joined by a closed edge stay at one vertex, which then still has several fans
    /// ([`crate::VertexRef::fans`]): the shell is pinched there whatever is separated. The inverse of
    /// [`World::merge_vertices`] where two cones of faces touch at their tips; lanes do not change, they reach
    /// vertices through their edges. The new vertices are pieces of `vertex` and carry its name, as every piece of a
    /// split object does; the feature tells them apart.
    ///
    /// Addition: the boolean needs it where two solids touch in a point, or along a line whose lanes it paired anew,
    /// so that the pieces become bodies of their own (see the boolean, phase 7).
    ///
    /// Euler–Poincaré: a vertex more per further fan. A shell through one fan of the vertex counts it once, before and
    /// after; a shell pinched at the vertex (through two of its fans) counts one vertex more, as a manifold shell must.
    ///
    /// # Cost
    /// That of [`crate::VertexRef::fan_edges`], plus O(edges of the vertex) per moved edge; one new vertex per further
    /// fan.
    pub fn separate_fans(&mut self, vertex: VertexId) -> Vec<VertexId> {
        let fans = self.vertex(vertex).fan_edges();
        let v = self.vertices.get(vertex).clone();
        let mut vertices = vec![vertex];
        for fan in fans.iter().skip(1) {
            let piece = self.add_vertex(v.point, v.tol, v.name.clone());
            for &edge in fan {
                let e = self.edges.get_mut(edge);
                if e.start == Some(vertex) {
                    e.start = Some(piece);
                }
                if e.end == Some(vertex) {
                    e.end = Some(piece);
                }
                let listed = &mut self.vertices.get_mut(vertex).edges;
                let i = listed
                    .position(edge)
                    .expect("an edge is listed at its vertices, kept by every method");
                listed.remove(i);
                self.vertices.get_mut(piece).edges.push(edge);
            }
            vertices.push(piece);
        }
        vertices
    }

    /// Splits the face along a chain of edges (created, without lanes) that begins and ends at vertices of the same
    /// loop K. `at_start` and `at_end` are the lanes of K that begin at the start and the end of `path`; the caller
    /// chooses them, because a vertex can occur more than once in a loop, and between which lanes the chain attaches
    /// is then a geometric question.
    ///
    /// The face keeps its ID, the arc of K from `at_start` to before `at_end` and the chain against `path`; the new
    /// face gets the arc from `at_end` to before `at_start` and the chain along `path`, so it lies left of `path`.
    /// `inner_to_new` are the other loops that fall into the new face, decided geometrically by the caller. The new
    /// face has the shell, surface, facing, name and blend of the original. Returns the new face.
    ///
    /// # Preconditions
    /// `at_start` and `at_end` lie in the same loop of `face`, the first begins at the start of `path`, the second at
    /// its end (the same vertex is allowed, and with `at_start` = `at_end` the first arc is empty); `path` is not
    /// empty, chained, and its edges have no lanes; `inner_to_new` are loops of `face` other than K. Otherwise
    /// [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(length of K + length of `path` + `inner_to_new`); a new face, a loop and two lanes per edge of `path`.
    pub fn split_face(
        &mut self,
        face: FaceId,
        at_start: LaneId,
        at_end: LaneId,
        path: Vec<LaneSpec>,
        inner_to_new: &[LoopId],
    ) -> FaceId {
        let k = self.lanes.get(at_start).r#loop;
        self.check_attachment(face, k, at_start, at_end, &path, true);
        let (first, second) = self.arcs(k, at_start, at_end);
        let new = self.new_face_like(face);
        let k2 = self.new_loop(new, &second);
        let mut along: Vec<LaneId> = path.iter().map(|spec| self.create_lane(k2, spec.clone())).collect();
        along.extend_from_slice(&second);
        self.loops.get_mut(k2).lanes = SmallList::from_slice(&along);
        let mut lanes = first;
        lanes.extend(LaneSpec::backwards(&path).map(|spec| self.create_lane(k, spec)));
        self.loops.get_mut(k).lanes = SmallList::from_slice(&lanes);
        self.move_loops(face, new, inner_to_new);
        new
    }

    /// Cuts a closed chain of edges (created, without lanes in this face) into the face, touching no vertex of a loop
    /// of the face, with any winding number; a single ring edge is such a chain.
    ///
    /// The ring does not separate exactly when the surface is periodic in both directions, no loop of the face winds
    /// and the ring winds (windings from the ends of the curves in the parameter plane, as
    /// [`crate::LoopRef::winding`]). Then the face gets the ring in both directions as two loops, both lanes of every
    /// edge in the same face, and the result is empty. Otherwise a new face arises left of the ring (in its direction
    /// of travel, seen from the side of the normal of the face) with the ring and the loops `loops_to_new`; the face
    /// keeps its ID, the ring reversed and the other loops. The new face has the shell, surface, facing, name and
    /// blend of the original. Returns the new face.
    ///
    /// # Preconditions
    /// In `ring` each lane ends at the vertex at which the next begins and the curves in the parameter plane are
    /// aligned; its edges have no lanes; `loops_to_new` are loops of the face, and empty if the ring does not
    /// separate. Otherwise [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(lanes of the face) for the windings, O(lanes of `ring` + `loops_to_new`) for creating and moving.
    pub fn cut_ring(&mut self, face: FaceId, ring: LoopSpec, loops_to_new: &[LoopId]) -> Option<FaceId> {
        let name = self.faces.get(face).name.clone();
        if ring.lanes.is_empty() {
            local_invariant([&name], "a ring has at least one lane".to_string());
        }
        for lane in &ring.lanes {
            if self.edges.get(lane.edge).lane_count() != 0 {
                local_invariant([&name], "the edges of a ring have no lanes yet".to_string());
            }
        }
        if !self.separates(face, &ring) {
            if !loops_to_new.is_empty() {
                local_invariant([&name], "a ring that does not separate moves no loop".to_string());
            }
            let backwards = LoopSpec {
                lanes: LaneSpec::backwards(&ring.lanes).collect(),
            };
            self.add_loop(face, ring);
            self.add_loop(face, backwards);
            return None;
        }
        let new = self.new_face_like(face);
        let backwards = LoopSpec {
            lanes: LaneSpec::backwards(&ring.lanes).collect(),
        };
        self.add_loop(new, ring);
        self.add_loop(face, backwards);
        self.move_loops(face, new, loops_to_new);
        Some(new)
    }

    /// Joins two loops of the face with a chain from the first to the second (e.g. from the rim to a hole): the loops
    /// become one with the chain in both directions, a slit with both lanes of every new edge in the same face. The
    /// face stays one. `at_start` is the lane of the first loop that begins at the start of `path`, `at_end` the lane
    /// of the second that begins at its end. The first loop becomes: itself from `at_start` all the way round,
    /// `path`, the second loop from `at_end` all the way round, `path` reversed; the second loop is removed.
    ///
    /// # Preconditions
    /// `at_start` and `at_end` lie in two different loops of `face` and begin at the start and the end of `path`;
    /// `path` is not empty, chained, and its edges have no lanes. Otherwise [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(length of both loops + length of `path`).
    pub fn join_loops(&mut self, face: FaceId, at_start: LaneId, at_end: LaneId, path: Vec<LaneSpec>) {
        let k1 = self.lanes.get(at_start).r#loop;
        let k2 = self.lanes.get(at_end).r#loop;
        self.check_attachment(face, k1, at_start, at_end, &path, false);
        let (_, round1) = self.arcs(k1, at_start, at_start);
        let (_, round2) = self.arcs(k2, at_end, at_end);
        for &lane in &round2 {
            self.lanes.get_mut(lane).r#loop = k1;
        }
        self.drop_loop(k2);
        let mut lanes = round1;
        lanes.extend(path.iter().map(|spec| self.create_lane(k1, spec.clone())));
        lanes.extend_from_slice(&round2);
        lanes.extend(LaneSpec::backwards(&path).map(|spec| self.create_lane(k1, spec)));
        self.loops.get_mut(k1).lanes = SmallList::from_slice(&lanes);
    }

    /// Inserts a chain of edges (created, without lanes) that begins at a vertex of a loop K of the face and ends
    /// inside the face, at a vertex on no lane of K, e.g. a curve imprinted into a face that ends in its interior.
    /// `at_start` is the lane of K that begins at the start of `path`; the caller chooses it, because a vertex can
    /// occur more than once in a loop. K becomes: itself from `at_start` all the way round, `path`, `path` reversed; a
    /// slit with both lanes of every new edge in the same loop. The face stays one, and no loop moves.
    ///
    /// Euler–Poincaré stays satisfied: a chain of k edges brings k vertices (its end and the k − 1 inside), so
    /// V − E does not change, nor do the faces and loops.
    ///
    /// Addition: [`World::join_loops`] runs a chain into another loop and [`World::split_face`] back to the same
    /// one; a chain that ends inside the face has neither. The slit it leaves is the one that joining two loops leaves,
    /// without the second loop.
    ///
    /// # Preconditions
    /// `at_start` lies in a loop K of `face` and begins at the start of `path`; `path` is not empty, chained, its
    /// edges have no lanes, and it ends at a vertex that begins no lane of K. Otherwise
    /// [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(length of K + length of `path`); two lanes per edge of `path`.
    pub fn insert_slit(&mut self, face: FaceId, at_start: LaneId, path: Vec<LaneSpec>) {
        let k = self.lanes.get(at_start).r#loop;
        let fail =
            |world: &World, detail: &str| -> ! { local_invariant([&world.faces.get(face).name], detail.to_string()) };
        if !self.faces.get(face).loops.contains(k) {
            fail(self, "a chain attaches to lanes of the face it is inserted into");
        }
        let (first, last) = self.check_chain(face, &path);
        if self.lane_start(at_start) != first.start_vertex(self) {
            fail(self, "a chain begins where the lane at its start begins");
        }
        let end = last.end_vertex(self);
        if end.is_none() || self.loops.get(k).lanes.iter().any(|l| self.lane_start(l) == end) {
            fail(self, "a slit ends at a vertex inside the face, on no lane of its loop");
        }
        let (_, mut lanes) = self.arcs(k, at_start, at_start);
        lanes.extend(path.iter().map(|spec| self.create_lane(k, spec.clone())));
        lanes.extend(LaneSpec::backwards(&path).map(|spec| self.create_lane(k, spec)));
        self.loops.get_mut(k).lanes = SmallList::from_slice(&lanes);
    }

    /// Inserts a chain of edges (created, without lanes) that lies inside the face and meets none of its loops, e.g.
    /// the line along which an edge of another body lies on the face. The face gets a loop of its own that runs along
    /// the chain and back, `path` and then `path` reversed: a slit with both lanes of every new edge in that loop,
    /// which bounds nothing. The face stays one, and no loop moves.
    ///
    /// Euler–Poincaré stays satisfied: a chain of k edges brings k + 1 vertices and one loop, so
    /// V − E + Σ_f (2 − L_f) does not change.
    ///
    /// Addition: [`World::insert_slit`] hangs a chain on the loop it begins at, and a chain that begins inside the
    /// face as well has no such loop. The loop it gets is the one [`World::remove_slit`] knows as the rest of a tree
    /// of slits, and removing its edges from either end removes it again.
    ///
    /// # Parameters
    /// - `face`: the face the chain lies in.
    /// - `path`: the chain from its first vertex to its last, each edge with its direction along the chain and its
    ///   curve in the parameter plane of the surface of the face.
    ///
    /// # Preconditions
    /// `path` is not empty, chained, its edges have no lanes, it passes no vertex twice (so it is open and none of its
    /// edges is a ring), and none of its vertices lies on a lane of `face`. Otherwise
    /// [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(length of `path` · (length of `path` + edges at its vertices)) for the preconditions; a loop and two lanes
    /// per edge of `path`.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Cylinder, Frame, Line, Line2, PCurve, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// // A sheet of one face: the mantle of a cylinder of radius 1 about z, between its rings at z = 0 and z = 2.
    /// let name = |n| Name::numbered(None, Token::Extrude, n);
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Sheet, name(1));
    /// let shell = world.add_shell(body);
    /// let ring = |world: &mut World, z: f64, direction| {
    ///     let at = Frame::new(Vec3::Z * z, Vec3::Z, Vec3::X).expect("not parallel");
    ///     let circle = Curve::Circle(Circle::new(at, 1.0));
    ///     let edge = world.add_edge(circle, 0.0, std::f64::consts::TAU, None, None, None, None);
    ///     let pcurve = PCurve::Line2(Line2::new(Vec2::new(0.0, z), Vec2::new(1.0, 0.0)));
    ///     LoopSpec { lanes: vec![LaneSpec { edge, direction, pcurve }] }
    /// };
    /// let loops = vec![ring(&mut world, 0.0, Direction::Along), ring(&mut world, 2.0, Direction::Against)];
    /// let mantle = Surface::Cylinder(Cylinder::new(frame, 1.0));
    /// let face = world.add_face(shell, mantle, Facing::Outward, name(2), None, loops);
    ///
    /// // A line on the mantle from z = 0.5 to 1.5, which reaches neither ring: an edge of another body lying on it.
    /// let (low, high) = (Vec3::new(1.0, 0.0, 0.5), Vec3::new(1.0, 0.0, 1.5));
    /// let ends = [world.add_vertex(low, None, None), world.add_vertex(high, None, None)];
    /// let line = Curve::Line(Line::new(low, Vec3::Z));
    /// let edge = world.add_edge(line, 0.0, 1.0, Some(ends[0]), Some(ends[1]), None, None);
    /// let pcurve = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.5), Vec2::new(0.0, 1.0)));
    /// world.insert_free_slit(face, vec![LaneSpec { edge, direction: Direction::Along, pcurve }]);
    ///
    /// // The face is one, with a third loop that runs along the line and back.
    /// assert_eq!(world.face(face).loops().count(), 3);
    /// assert!(world.edge(edge).is_slit());
    /// // Removed, the line leaves the face as it was.
    /// world.remove_slit(edge);
    /// assert_eq!(world.face(face).loops().count(), 2);
    /// ```
    pub fn insert_free_slit(&mut self, face: FaceId, path: Vec<LaneSpec>) {
        let fail =
            |world: &World, detail: &str| -> ! { local_invariant([&world.faces.get(face).name], detail.to_string()) };
        let (first, _) = self.check_chain(face, &path);
        let mut passed: Vec<VertexId> = Vec::with_capacity(path.len() + 1);
        let ends = path.iter().map(|lane| lane.end_vertex(self));
        for vertex in std::iter::once(first.start_vertex(self)).chain(ends) {
            let Some(vertex) = vertex else {
                fail(self, "a chain inside a face has vertices: a ring edge is cut as a ring");
            };
            if passed.contains(&vertex) {
                fail(
                    self,
                    "a chain inside a face passes no vertex twice: what closes is cut as a ring",
                );
            }
            let on_face = self.vertices.get(vertex).edges.iter().any(|edge| {
                let lanes = self.edges.get(edge).lanes;
                lanes
                    .into_iter()
                    .flatten()
                    .any(|lane| self.loops.get(self.lanes.get(lane).r#loop).face == face)
            });
            if on_face {
                fail(
                    self,
                    "a chain inside a face meets none of its loops: from a loop it is a slit of that loop",
                );
            }
            passed.push(vertex);
        }
        let back: Vec<LaneSpec> = LaneSpec::backwards(&path).collect();
        let mut lanes = path;
        lanes.extend(back);
        self.add_loop(face, LoopSpec { lanes });
    }

    /// Replaces in the loop K of `from` the run of lanes from `from` to `to` (both included, in the direction of travel,
    /// cyclic) by `path`, in its place, which begins at the start vertex of `from` and ends at the end vertex of `to`;
    /// a run over the end of the list of K is replaced at its end, after the kept lanes. The face grows
    /// or shrinks to the new boundary, which the caller knows. The replaced lanes are removed from their edges; an edge
    /// left without lanes goes with its vertices that have no edges left, as in [`World::remove_face`]. If the run is
    /// the whole loop (`to` is the lane before `from`, or `from` = `to` in a loop of one lane), `path` is a closed chain
    /// that replaces the loop, also a single ring edge. E.g. the rim of a face that a blend cuts back or lets grow up
    /// to the blend.
    ///
    /// The local invariants hold afterwards; the formula of Euler and Poincaré of the shell holds again only once the
    /// faces on the other side of the replaced lanes are rebuilt too, which the caller does.
    ///
    /// # Preconditions
    /// `from` and `to` lie in the same loop of `face`; `path` is not empty, chained, and every edge of it has at most
    /// one lane; it begins at the start of `from` and ends at the end of `to`, or is closed if the run is the whole
    /// loop. Otherwise [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(length of K + length of `path`); one lane per lane of `path`.
    pub fn reroute_loop(&mut self, face: FaceId, from: LaneId, to: LaneId, path: Vec<LaneSpec>) {
        let k = self.lanes.get(from).r#loop;
        let fail =
            |world: &World, detail: &str| -> ! { local_invariant([&world.faces.get(face).name], detail.to_string()) };
        if self.loops.get(k).face != face || self.lanes.get(to).r#loop != k {
            fail(self, "a rerouted run of lanes lies in one loop of the face");
        }
        let (Some(first), Some(last)) = (path.first(), path.last()) else {
            fail(self, "a rerouted run is replaced by at least one edge");
        };
        for (i, lane) in path.iter().enumerate() {
            if self.edges.get(lane.edge).lane_count() > 1 {
                fail(self, "the edges of a new boundary have at most one lane yet");
            }
            if let Some(next) = path.get(i + 1)
                && lane.end_vertex(self) != next.start_vertex(self)
            {
                fail(
                    self,
                    "in a new boundary each edge ends at the vertex at which the next begins",
                );
            }
        }
        let lanes = self.loops.get(k).lanes.clone();
        let n = lanes.len();
        let i = self.position(k, from);
        let j = self.position(k, to);
        let count = (j + n - i) % n + 1;
        let whole = count == n;
        let ring = path.len() == 1 && self.edges.get(first.edge).is_ring();
        let closed = ring || last.end_vertex(self) == first.start_vertex(self);
        let attached = self.lane_start(from) == first.start_vertex(self) && self.lane_end(to) == last.end_vertex(self);
        if (whole && !closed) || (!whole && (!attached || ring)) {
            fail(
                self,
                "a new boundary begins and ends where the rerouted run does, or replaces a whole loop closed",
            );
        }
        let replaced: Vec<LaneId> = (0..count).map(|m| lanes.get((i + m) % n)).collect();
        // The path takes the place of the run, so that the kept lanes stay in their order and the chain of the pcurves
        // keeps its jump by a period, if the loop winds about one, where it was: at the end of the list. A run that
        // wraps over the end of the list holds that end; the path follows the kept lanes then.
        let (before, after): (Vec<LaneId>, Vec<LaneId>) = if i + count <= n {
            (
                (0..i).map(|m| lanes.get(m)).collect(),
                (i + count..n).map(|m| lanes.get(m)).collect(),
            )
        } else {
            ((j + 1..i).map(|m| lanes.get(m)).collect(), Vec::new())
        };
        let mut bare = Vec::new();
        for lane in replaced {
            let edge = self.lanes.get(lane).edge;
            self.unlink_lane(lane);
            self.lanes.remove(lane);
            if self.edges.get(edge).lane_count() == 0 {
                bare.push(edge);
            }
        }
        let mut list = before;
        list.extend(path.into_iter().map(|spec| self.create_lane(k, spec)));
        list.extend(after);
        self.loops.get_mut(k).lanes = SmallList::from_slice(&list);
        for edge in bare {
            self.remove_edge(edge);
        }
    }

    /// The position of the lane in its loop, searched.
    ///
    /// # Cost
    /// O(length of the loop).
    pub(crate) fn position(&self, r#loop: LoopId, lane: LaneId) -> usize {
        self.loops
            .get(r#loop)
            .lanes
            .position(lane)
            .expect("a lane is listed in its loop, kept by every method")
    }

    /// The two arcs of the loop, cyclic: the lanes from `a` to before `b` and from `b` to before `a`. With a = b the
    /// first is empty and the second the whole loop starting at `a`.
    pub(crate) fn arcs(&self, r#loop: LoopId, a: LaneId, b: LaneId) -> (Vec<LaneId>, Vec<LaneId>) {
        let lanes = self.loops.get(r#loop).lanes.as_slice();
        let n = lanes.len();
        let i = self.position(r#loop, a);
        let j = self.position(r#loop, b);
        let cyclic = |from: usize, count: usize| (0..count).map(|k| lanes[(from + k) % n]).collect::<Vec<_>>();
        let first = (j + n - i) % n;
        (cyclic(i, first), cyclic(j, n - first))
    }

    /// Checks the preconditions shared by [`World::split_face`] (`same_loop`) and [`World::join_loops`]: both lanes in
    /// loops of `face`, in the same loop or in different ones, beginning at the ends of a chained path of edges
    /// without lanes.
    fn check_attachment(
        &self,
        face: FaceId,
        k: LoopId,
        at_start: LaneId,
        at_end: LaneId,
        path: &[LaneSpec],
        same_loop: bool,
    ) {
        let f = self.faces.get(face);
        let fail = |detail: &str| -> ! { local_invariant([&f.name], detail.to_string()) };
        let k_end = self.lanes.get(at_end).r#loop;
        if !f.loops.contains(k) || !f.loops.contains(k_end) {
            fail("a chain attaches to lanes of the face it splits");
        }
        if (k == k_end) != same_loop {
            fail(if same_loop {
                "a chain that splits a face begins and ends on the same loop"
            } else {
                "a chain that joins loops begins and ends on two different loops"
            });
        }
        let (first, last) = self.check_chain(face, path);
        if self.lane_start(at_start) != first.start_vertex(self) {
            fail("a chain begins where the lane at its start begins");
        }
        if self.lane_start(at_end) != last.end_vertex(self) {
            fail("a chain ends where the lane at its end begins");
        }
    }

    /// Checks that `path`, to be inserted into `face`, is a chain: not empty, each edge ending at the vertex at which
    /// the next begins, and without lanes. Returns its first and its last lane.
    fn check_chain<'p>(&self, face: FaceId, path: &'p [LaneSpec]) -> (&'p LaneSpec, &'p LaneSpec) {
        let fail = |detail: &str| -> ! { local_invariant([&self.faces.get(face).name], detail.to_string()) };
        let (Some(first), Some(last)) = (path.first(), path.last()) else {
            fail("a chain has at least one edge");
        };
        for (i, lane) in path.iter().enumerate() {
            if self.edges.get(lane.edge).lane_count() != 0 {
                fail("the edges of a chain have no lanes yet");
            }
            if let Some(next) = path.get(i + 1)
                && lane.end_vertex(self) != next.start_vertex(self)
            {
                fail("in a chain each edge ends at the vertex at which the next begins");
            }
        }
        (first, last)
    }

    /// The vertex at the start of a created lane, in its direction of travel.
    fn lane_start(&self, lane: LaneId) -> Option<VertexId> {
        let l: &Lane = self.lanes.get(lane);
        self.edges.get(l.edge).vertices_along(l.direction).0
    }

    /// The vertex at the end of a created lane, in its direction of travel.
    fn lane_end(&self, lane: LaneId) -> Option<VertexId> {
        let l: &Lane = self.lanes.get(lane);
        self.edges.get(l.edge).vertices_along(l.direction).1
    }

    /// True unless the ring does not separate the face: on a surface periodic in both directions, with no loop of
    /// the face winding, a winding ring leaves one piece (a band).
    fn separates(&self, face: FaceId, ring: &LoopSpec) -> bool {
        let f = self.faces.get(face);
        if !f.surface.is_doubly_periodic() || self.face(face).loops().any(|l| l.winding() != (0, 0)) {
            return true;
        }
        ring.winding(self, &f.surface, f.facing) == (0, 0)
    }

    /// A new face without loops with the shell, surface, facing, name and blend of `face`.
    fn new_face_like(&mut self, face: FaceId) -> FaceId {
        let f = self.faces.get(face);
        let new = Face {
            shell: f.shell,
            loops: SmallList::new(),
            surface: f.surface.clone(),
            facing: f.facing,
            name: f.name.clone(),
            blend: f.blend.clone(),
        };
        self.faces.insert(new)
    }

    /// A new loop of `face` holding the existing lanes `lanes`, which move into it.
    pub(crate) fn new_loop(&mut self, face: FaceId, lanes: &[LaneId]) -> LoopId {
        let r#loop = self.loops.insert(Loop {
            face,
            lanes: SmallList::from_slice(lanes),
        });
        for &lane in lanes {
            self.lanes.get_mut(lane).r#loop = r#loop;
        }
        self.faces.get_mut(face).loops.push(r#loop);
        r#loop
    }

    /// A new loop of `face` with new lanes from `spec`.
    fn add_loop(&mut self, face: FaceId, spec: LoopSpec) {
        let r#loop = self.new_loop(face, &[]);
        let lanes: Vec<LaneId> = spec
            .lanes
            .into_iter()
            .map(|lane| self.create_lane(r#loop, lane))
            .collect();
        self.loops.get_mut(r#loop).lanes = SmallList::from_slice(&lanes);
    }

    /// Moves the loops from `from` to `to`: `from` keeps its other loops in their order, `to` gets `loops` appended
    /// in their order.
    ///
    /// # Preconditions
    /// Every loop belongs to `from`, once, otherwise [`pm_errors::BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O((loops of `from` + `loops`) · log `loops`): the loops of `from` are filtered in one pass. Rejected: finding
    /// and removing each loop on its own, O(loops of `from`) per loop, which made cutting a hole into a plate with
    /// thousands of holes, whose ring leaves the plate on its left and so moves all of them, quadratic per hole.
    pub(crate) fn move_loops(&mut self, from: FaceId, to: FaceId, loops: &[LoopId]) {
        let moving: BTreeSet<LoopId> = loops.iter().copied().collect();
        let list = &self.faces.get(from).loops;
        let kept: Vec<LoopId> = list.iter().filter(|l| !moving.contains(l)).collect();
        if moving.len() != loops.len() || kept.len() + moving.len() != list.len() {
            let name = self.faces.get(from).name.clone();
            local_invariant([&name], "only loops of the face move to a piece of it".to_string());
        }
        self.faces.get_mut(from).loops = SmallList::from_slice(&kept);
        for &r#loop in loops {
            self.faces.get_mut(to).loops.push(r#loop);
            self.loops.get_mut(r#loop).face = to;
        }
    }
}
