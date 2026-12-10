//! The gaps of a skin: the faces that keep no region on their offset, drawn together to nodes and edges, and the edges
//! that collapse at a vertex that carries no shape, drawn to a point.
//!
//! A face that keeps no region on its image vanishes, and the faces beside it meet where their images cut: each grows
//! over the gap on its image until it meets the others, and the gap is drawn together to where they meet. What it is
//! drawn together to follows from its shape:
//!
//! - **A disk** (a face of one loop, or faces of one loop beside each other) is drawn together to a vertex: the face
//!   goes with every edge of its loop, and the vertices of those edges are one, a **node**. Faces that vanish beside
//!   each other are one gap with one node. Every face around the gap keeps its other edges: in its loop the edge before
//!   the gap is followed by the edge after it, which is its corner at the node. The rule of the vertices of the skin
//!   holds at the node: the faces around it meet in one point, or it splits into the points every three of them meet
//!   in, with new edges between them ([`super::split`]).
//! - **A face of two edges with a different face across each** is drawn together to one edge: the two faces across
//!   become neighbours along the branch of the intersection of their images where the face was. The edge of the lower
//!   ID stays, and the other is drawn into it: the lane of the face across it becomes a lane of the edge that stays.
//!   Two shapes have two edges: a **band between two rings** (a face of two loops, each one edge without vertices),
//!   and a **lens** (a face of one loop of two sides between the same two corners, the cap of a column where it
//!   enters a ball beside its end). The vertices of a lens stay: they are vertices of the edge that stays.
//!
//! A vertex that carries no shape ([`pm_topology::VertexRef::carries_no_shape`]) is no corner of a face: only two
//! faces meet there, and it splits the run of edges along which they meet, e.g. a circle where it runs through a pole
//! of a sphere, which no curve in the parameter plane of the sphere passes. So the corners of a loop are its vertices
//! that carry shape, and a **side** of a loop is the run of its edges between two corners, with one face across. A
//! side of several edges is one edge to a gap: the edge of the lowest ID stays, and every other edge of it is **drawn
//! to a point** ([`Gaps::with_drawn`]), its two vertices one node. So is an edge that collapses at a vertex that carries
//! no shape: a vertex of the faces moved past that vertex, which lies on the run no longer, and the edge beyond it runs
//! on from the vertex that moved. No face vanishes then.
//!
//! The plan of the skin is made on that topology. Around the gaps, the new edge a lane of the faces of the skin lies on
//! is that of its edge, or of the edge its edge is drawn into ([`Gaps::kept_of`]).
//!
//! | A face keeps no region | Told by |
//! |---|---|
//! | its surface is turned inside out everywhere by its distance (a round of a radius below the thickness) | the surface alone, before any point ([`GeometricAlgorithmsSurface::inverted_by`]) |
//! | every edge of it has moved past the corner opposite to it | where one of its edges collapses: no corner of its new loop lies on its side of all its other edges ([`keeps_no_region`]) |
//! | its loops have passed each other everywhere | once the plan is made: no point of a loop lies on the side of another it lay on before (`loop_sides` of the skin) |
//!
//! | The gap | Faces around it | The new geometry |
//! |---|---|---|
//! | a face with three neighbours | 3 | the point the three meet in |
//! | a strip between two faces with two ends | 4 | the two faces become neighbours: a point at each end and the edge between them |
//! | a face with k neighbours, or several faces that are a disk together | k | the split of a vertex with k faces |
//! | a band between two rings | 2 | the edge between the two faces across the rings |
//! | a lens: one loop of two sides between the same two corners | 2 | the edge between the two faces across its sides, between its two corners |
//! | the faces around it do not meet so | | the failure that showed the gap |
//!
//! Not covered, and failing with what showed the gap: a face of more than two loops, or of two loops that are not one
//! ring edge each; a face of two edges with the same face across both; a band whose faces across do not meet, which
//! would close each ring on its own face (the wall of a through hole moved past its axis); a gap at the boundary of the
//! faces of the skin or at a step; a gap that is no disk (a face around it loses every edge, or an edge outside it
//! joins two of its vertices).

use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, PCurveEval};
use pm_numerics::{Comparison, Vec3, classify, compare_parameters, larger_tolerance};
use pm_topology::{Direction, EdgeId, FaceId, FaceRef, LaneRef, LoopRef, VertexId, VertexRef, World};

use super::{EdgePlan, FacePlan, Image, SkinError, VertexPlan, lane_end, lanes_in, new_direction};

/// The most edges of a face that is judged by its corners ([`keeps_no_region`]): five. A region none of whose
/// corners is a corner of the old loop is bounded by at least three edges of which no two were neighbours, which a
/// loop has from six edges on; with five or fewer, the region has an old corner or is empty.
const JUDGED_EDGES_MAX: usize = 5;

/// The fewest edges of a face that is judged by its corners: three. A corner is judged against the edges it does not
/// lie on, and a loop of one or two edges has none.
const JUDGED_EDGES_MIN: usize = 3;

/// The gaps of a skin: the faces that vanish, the edges that go with them or are drawn to a point, the vertices they
/// draw together and the edges they draw into one.
///
/// Invariant: every face of `faces` is a disk or a face of two sides (a band or a lens). `edges` are the edges of the
/// loops of the disks, each with two vertices and its other face among the faces of the skin, and the edges drawn to a
/// point, each with two different vertices of which one at least carries no shape; `node` maps every vertex of those
/// edges to the vertex of the lowest ID among those it is drawn together with, itself among them. `pairs` holds per
/// face of two sides an edge of each, each with its other face one of the skin and no gap, the two faces different,
/// and either both without vertices (a band) or both between the same two different nodes (a lens, whose other edges
/// are drawn to a point): by the edge of the lower ID the one of the higher ID and the face; no such edge is in
/// `edges`. Established by [`Gaps::with`] and [`Gaps::with_drawn`].
#[derive(Clone, Debug, Default)]
pub(super) struct Gaps {
    /// Per face that vanishes, the failure that showed it.
    faces: BTreeMap<FaceId, SkinError>,
    edges: BTreeSet<EdgeId>,
    node: BTreeMap<VertexId, VertexId>,
    pairs: BTreeMap<EdgeId, (EdgeId, FaceId)>,
}

impl Gaps {
    /// Whether `face` vanishes.
    pub(super) fn holds_face(&self, face: FaceId) -> bool {
        self.faces.contains_key(&face)
    }

    /// Whether `edge` goes with a face that vanishes: an edge of a disk. The edges of a face of two edges do not go;
    /// they are drawn into one ([`Gaps::kept_of`]).
    pub(super) fn holds_edge(&self, edge: EdgeId) -> bool {
        self.edges.contains(&edge)
    }

    /// The edge whose image `edge` gets: for the edge of the higher ID of a face of two edges that vanishes, the other
    /// one, which stays; else the edge itself.
    ///
    /// # Cost
    /// O(faces of two edges).
    pub(super) fn kept_of(&self, edge: EdgeId) -> EdgeId {
        self.pairs
            .iter()
            .find(|(_, (drawn, _))| *drawn == edge)
            .map_or(edge, |(&kept, _)| kept)
    }

    /// The edge drawn into `edge`, for the edge of the lower ID of a face of two edges that vanishes; none for any
    /// other edge.
    pub(super) fn drawn_into(&self, edge: EdgeId) -> Option<EdgeId> {
        self.pairs.get(&edge).map(|&(drawn, _)| drawn)
    }

    /// The failure that showed the face of two edges whose edges are drawn into `edge`; none for an edge no edge is
    /// drawn into.
    pub(super) fn drawn_cause(&self, edge: EdgeId) -> Option<SkinError> {
        self.pairs.get(&edge).map(|(_, band)| self.faces[band])
    }

    /// The vertex that names the node of `vertex`: the one of the lowest ID among those it is drawn together with,
    /// or itself.
    pub(super) fn node_of(&self, vertex: VertexId) -> VertexId {
        self.node.get(&vertex).copied().unwrap_or(vertex)
    }

    /// The node of `vertex`: the vertices drawn together with it, the one that names it first, or the vertex alone.
    ///
    /// # Cost
    /// O(vertices of the gaps).
    pub(super) fn node<'w>(&self, world: &'w World, vertex: VertexId) -> Node<'w> {
        let name = self.node_of(vertex);
        let mut vertices = vec![world.vertex(name)];
        vertices.extend(
            self.node
                .iter()
                .filter(|&(member, of)| *of == name && *member != name)
                .map(|(member, _)| world.vertex(*member)),
        );
        Node { vertices }
    }

    /// The gaps with `face` added, which `why` showed to keep no region: as a face of two edges where it has two loops
    /// of one ring each (a band) or one loop of two sides between the same two corners (a lens, [`lens_sides`]), each
    /// side one edge with its other edges drawn to a point ([`Gaps::with_pair`], [`Gaps::with_drawn`]), as a disk where
    /// it has one loop otherwise. None where the rule does not cover it: it vanishes already, has more
    /// than two loops, or as a disk an edge of it has no two vertices or no second face among the faces of the skin
    /// (`index` by their IDs), the boundary of the skin.
    ///
    /// # Cost
    /// O(lanes of the face + vertices of the gaps + faces of two edges).
    pub(super) fn with(
        &self,
        world: &World,
        index: &BTreeMap<FaceId, usize>,
        face: FaceId,
        why: SkinError,
    ) -> Option<Gaps> {
        if self.holds_face(face) {
            return None;
        }
        let mut loops = world.face(face).loops();
        let only = match (loops.next(), loops.next(), loops.next()) {
            (Some(only), None, _) => only,
            (Some(first), Some(second), None) => {
                /// The one lane of a loop of one ring edge.
                fn ring(lane_loop: LoopRef<'_>) -> Option<LaneRef<'_>> {
                    let mut lanes = lane_loop.lanes();
                    match (lanes.next(), lanes.next()) {
                        (Some(lane), None) if lane.edge().start().is_none() && lane.edge().end().is_none() => {
                            Some(lane)
                        }
                        _ => None,
                    }
                }
                return self.with_pair(index, face, [ring(first)?, ring(second)?], why);
            }
            _ => return None,
        };
        let lanes: Vec<LaneRef<'_>> = only.lanes().collect();
        if let Some(sides) = lens_sides(&lanes) {
            // Each side is one edge: the one of the lowest ID, every other edge of it drawn to a point.
            let mut gaps = self.clone();
            let mut kept = Vec::with_capacity(sides.len());
            for side in sides {
                let first = *side.iter().min_by_key(|lane| lane.edge().id())?;
                for lane in side.iter().filter(|lane| lane.edge().id() != first.edge().id()) {
                    gaps = gaps.with_drawn(world, lane.edge().id())?;
                }
                kept.push(first);
            }
            return gaps.with_pair(index, face, [kept[0], kept[1]], why);
        }
        let mut gaps = self.clone();
        gaps.faces.insert(face, why);
        let mut drawn: Vec<VertexId> = Vec::new();
        for lane in only.lanes() {
            let edge = lane.edge();
            let (Some(start), Some(end)) = (edge.start(), edge.end()) else {
                return None;
            };
            if lanes_in(edge, index).len() != 2 {
                return None;
            }
            gaps.edges.insert(edge.id());
            drawn.extend([start.id(), end.id()]);
        }
        gaps.draw_together(drawn);
        Some(gaps)
    }

    /// The gaps with `edge` drawn to a point: the edge goes, and its two vertices are one node. For an edge one of
    /// whose vertices carries no shape ([`pm_topology::VertexRef::carries_no_shape`]): that vertex is no corner of a
    /// face, and the edge beyond it runs on from the other end of `edge`. None where `edge` goes already, has no two
    /// different vertices, or neither of them carries no shape.
    ///
    /// # Cost
    /// O(vertices of the gaps).
    pub(super) fn with_drawn(&self, world: &World, edge: EdgeId) -> Option<Gaps> {
        let edge = world.edge(edge);
        let (Some(start), Some(end)) = (edge.start(), edge.end()) else {
            return None;
        };
        if self.holds_edge(edge.id()) || start.id() == end.id() || !(start.carries_no_shape() || end.carries_no_shape())
        {
            return None;
        }
        let mut gaps = self.clone();
        gaps.edges.insert(edge.id());
        gaps.draw_together([start.id(), end.id()]);
        Some(gaps)
    }

    /// Draws the nodes of `vertices` together into one, named by the vertex of the lowest ID among all their vertices.
    ///
    /// # Cost
    /// O(vertices of the gaps).
    fn draw_together(&mut self, vertices: impl IntoIterator<Item = VertexId>) {
        let drawn: BTreeSet<VertexId> = vertices.into_iter().map(|v| self.node_of(v)).collect();
        let Some(&name) = drawn.iter().next() else {
            return;
        };
        for of in self.node.values_mut() {
            if drawn.contains(of) {
                *of = name;
            }
        }
        for vertex in drawn {
            self.node.insert(vertex, name);
        }
    }

    /// The gaps with `face`, a face of the two edges of `lanes` (a band between two rings, or a lens), added, which
    /// `why` showed to keep no region: its two edges are drawn into the one of the lower ID. None where an edge has no
    /// second face among the faces of the skin (`index` by their IDs), or the faces across the two are one face, the
    /// face itself or a gap.
    ///
    /// # Preconditions
    /// `lanes` are lanes of `face` on two different edges, both without vertices (the lanes of the face), or both
    /// between the same two different nodes of the gaps (one lane of each side of a lens).
    ///
    /// # Cost
    /// O(lanes of the two edges + faces of the gaps).
    fn with_pair(
        &self,
        index: &BTreeMap<FaceId, usize>,
        face: FaceId,
        lanes: [LaneRef<'_>; 2],
        why: SkinError,
    ) -> Option<Gaps> {
        // The edge of a lane and the face across it.
        let across = |lane: LaneRef<'_>| {
            let edge = lane.edge();
            let [first, second] = lanes_in(edge, index)[..] else {
                return None;
            };
            let across = if first.id() == lane.id() { second } else { first };
            Some((edge.id(), across.face().id()))
        };
        let [(a, beyond_a), (b, beyond_b)] = [across(lanes[0])?, across(lanes[1])?];
        let gone = |beyond: FaceId| beyond == face || self.holds_face(beyond);
        if beyond_a == beyond_b || gone(beyond_a) || gone(beyond_b) {
            return None;
        }
        let (kept, drawn) = if a < b { (a, b) } else { (b, a) };
        let mut gaps = self.clone();
        gaps.faces.insert(face, why);
        gaps.pairs.insert(kept, (drawn, face));
        Some(gaps)
    }

    /// The failure that showed the gap whose node `node` names: that of its face of the lowest ID. None for a vertex
    /// of no gap.
    ///
    /// # Cost
    /// O(lanes of the faces that vanish).
    pub(super) fn cause(&self, world: &World, node: VertexId) -> Option<SkinError> {
        self.faces
            .iter()
            .find(|&(face, _)| {
                world
                    .face(*face)
                    .lanes()
                    .filter_map(|lane| lane.end_vertex())
                    .any(|vertex| self.node_of(vertex.id()) == node)
            })
            .map(|(_, why)| *why)
    }

    /// The failure of the first gap, for a plan that fails at no node: none without a gap.
    pub(super) fn first_cause(&self) -> Option<SkinError> {
        self.faces.values().next().copied()
    }
}

/// The two sides of a loop that bounds a lens, of the lanes `lanes` in the order of the loop: the runs of its lanes
/// between its corners, the vertices that carry shape ([`pm_topology::VertexRef::carries_no_shape`]). Inside a run
/// every vertex carries no shape, so that its edges bound the same face across. None where the loop has other than two
/// corners, or both are one vertex. A loop of two edges between the same two corners has the two edges as its sides.
///
/// # Cost
/// O(lanes · edges at their end vertices); one allocation per side.
fn lens_sides<'w>(lanes: &[LaneRef<'w>]) -> Option<[Vec<LaneRef<'w>>; 2]> {
    let corner = |lane: LaneRef<'w>| lane.end_vertex().filter(|vertex| !vertex.carries_no_shape());
    let corners: Vec<usize> = (0..lanes.len()).filter(|&k| corner(lanes[k]).is_some()).collect();
    let [a, b] = corners[..] else {
        return None;
    };
    if corner(lanes[a]).map(|v| v.id()) == corner(lanes[b]).map(|v| v.id()) {
        return None;
    }
    let count = lanes.len();
    // The lanes after the one that ends at the corner `from`, up to the one that ends at the corner `to`.
    let run = |from: usize, to: usize| (from + 1..=to).map(|k| lanes[k % count]).collect::<Vec<_>>();
    Some([run(a, b), run(b, a + count)])
}

/// A vertex of a skin as its plan reads it: a vertex of its faces, or the vertices a gap draws together.
///
/// Invariant: at least one vertex; the first has the lowest ID and names the node. Established by [`Gaps::node`].
#[derive(Clone)]
pub(super) struct Node<'w> {
    vertices: Vec<VertexRef<'w>>,
}

impl<'w> Node<'w> {
    /// The vertex that names the node.
    pub(super) fn id(&self) -> VertexId {
        self.vertices[0].id()
    }

    /// The vertices of the node, the one that names it first.
    pub(super) fn vertices(&self) -> &[VertexRef<'w>] {
        &self.vertices
    }

    /// Whether `vertex` is one of the node.
    pub(super) fn holds(&self, vertex: VertexId) -> bool {
        self.vertices.iter().any(|own| own.id() == vertex)
    }

    /// Whether a gap draws several vertices together here.
    pub(super) fn is_drawn(&self) -> bool {
        self.vertices.len() > 1
    }

    /// The middle of the node: the centroid of the points of its vertices, each of the same weight. The vertex itself
    /// for a node of one; for a gap a point of the hull of its vertices, no farther from any of them than they are from
    /// each other.
    ///
    /// # Cost
    /// O(vertices of the node), no allocation.
    pub(super) fn middle(&self) -> Vec3 {
        Vec3::centroid(self.vertices.iter().map(|vertex| vertex.point()))
    }

    /// The tolerance of the node: the largest of its vertices.
    pub(super) fn tolerance(&self) -> f64 {
        self.vertices
            .iter()
            .fold(0.0, |most, vertex| larger_tolerance(most, vertex.tolerance()))
    }
}

/// Whether `face` keeps no region in the plan: none of the corners of its new loop lies on its side of all its other
/// edges. A corner is the point at which a lane ends in the plan (`vertices`, by their nodes), an edge the new curve
/// of a lane in the sense of the lane (`edges`, with the edges of `gaps` left out), and the side of the face is the
/// left of it seen along the normal of the face on its offset (`offset`): the face lies left of its lanes. A corner on
/// an edge within the tolerances of both lies on no side of it.
///
/// Where every edge has moved past the corner opposite to it, the loop still closes, each of its edges running
/// backwards, but it bounds what lies beyond the neighbours of the face (a face shrunk through a point, a band whose
/// sides have passed each other).
///
/// False where the face is not judged so: it has several loops or not [`JUDGED_EDGES_MIN`] to
/// [`JUDGED_EDGES_MAX`] edges, or a new edge, an end of one or its curve on the offset is missing.
///
/// # Cost
/// Per corner and other edge a projection onto the new curve of the edge and a normal of the offset.
pub(super) fn keeps_no_region(
    face: FaceRef<'_>,
    offset: &FacePlan,
    gaps: &Gaps,
    steps: &BTreeSet<EdgeId>,
    edges: &BTreeMap<Image, &EdgePlan>,
    vertices: &BTreeMap<VertexId, &VertexPlan>,
) -> bool {
    let mut loops = face.loops();
    let (Some(only), None) = (loops.next(), loops.next()) else {
        return false;
    };
    let lanes: Vec<LaneRef<'_>> = only.lanes().filter(|lane| !gaps.holds_edge(lane.edge().id())).collect();
    if !(JUDGED_EDGES_MIN..=JUDGED_EDGES_MAX).contains(&lanes.len()) {
        return false;
    }
    // Per lane its new edge, its curve on the offset, and whether the lane runs along the new curve.
    let mut sides = Vec::with_capacity(lanes.len());
    // Per lane the point it ends at, with its tolerance.
    let mut corners = Vec::with_capacity(lanes.len());
    for lane in &lanes {
        // The new edge of the lane and its end where the lane ends ([`lane_end`]).
        let key = lane_end(*lane, true, steps, gaps);
        let Some(plan) = edges.get(&key.0) else {
            return false;
        };
        let Some((_, pcurve)) = plan.lanes.iter().find(|(id, _)| *id == lane.id()) else {
            return false;
        };
        let along = new_direction(*lane, key.0, plan) == Direction::Along;
        sides.push((*plan, pcurve, along));
        let Some(vertex) = lane.end_vertex() else {
            return false;
        };
        let Some(found) = vertices.get(&gaps.node_of(vertex.id())) else {
            return false;
        };
        let Some(&(point, _)) = found.on.get(&key) else {
            return false;
        };
        corners.push(found.points[point]);
    }
    let count = lanes.len();
    // Whether the corner at which lane i ends lies left of every lane but i and the one after it.
    let on_its_side = |i: usize| {
        let (point, tol) = corners[i];
        (0..count).filter(|&j| j != i && j != (i + 1) % count).all(|j| {
            let (plan, pcurve, along) = sides[j];
            let (lo, hi) = plan.span.unwrap_or_else(|| {
                let [a, b] = plan.at;
                match compare_parameters(a, b) {
                    Comparison::Less | Comparison::Within => (a, b),
                    Comparison::Greater => (b, a),
                }
            });
            let t = plan.curve.project(point, lo, hi).0;
            let uv = pcurve.eval(t);
            let normal = offset.normal(uv);
            let ahead = plan.curve.derivatives(t, 1).at(1) * if along { 1.0 } else { -1.0 };
            let Some(left) = normal.cross(ahead).normalized() else {
                return false;
            };
            match classify((point - plan.curve.eval(t)).dot(left), plan.tol + tol) {
                Comparison::Greater => true,
                Comparison::Less | Comparison::Within => false,
            }
        })
    };
    !(0..count).any(on_its_side)
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;
    use pm_topology::{EdgeRef, World};

    use super::*;
    use crate::blend_tests::chamfered_hole;
    use crate::boolean_tests::block;

    /// The cube of edge 10 with all its faces as the faces of a skin, and its face whose lanes all run along z = 10.
    fn cube() -> (World, BTreeMap<FaceId, usize>, FaceId) {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
        let on_top = |edge: EdgeRef<'_>| edge.vertices().all(|vertex| (vertex.point().z - 10.0).abs() < 1e-12);
        let top = *faces
            .iter()
            .find(|face| world.face(**face).lanes().all(|lane| on_top(lane.edge())))
            .expect("the top of the cube");
        let index = faces.iter().enumerate().map(|(k, &face)| (face, k)).collect();
        (world, index, top)
    }

    #[test]
    fn a_face_that_vanishes_goes_with_its_edges_and_draws_its_vertices_together() {
        let (world, index, top) = cube();
        let none = Gaps::default();
        let any = world.face(top).lanes().next().expect("a lane").edge();
        assert!(!none.holds_face(top) && !none.holds_edge(any.id()));
        let start = any.start().expect("a vertex").id();
        assert_eq!(none.node_of(start), start);
        assert!(!none.node(&world, start).is_drawn());
        assert_eq!(none.cause(&world, start), None);
        assert_eq!(none.first_cause(), None);

        let why = SkinError::SurfaceEnds(top);
        let gaps = none
            .with(&world, &index, top, why)
            .expect("a face of one loop inside the skin");
        assert!(gaps.holds_face(top));
        let corners: Vec<VertexId> = world
            .face(top)
            .lanes()
            .filter_map(|lane| lane.end_vertex())
            .map(|v| v.id())
            .collect();
        assert_eq!(corners.len(), 4);
        let name = *corners.iter().min().expect("four corners");
        for lane in world.face(top).lanes() {
            assert!(gaps.holds_edge(lane.edge().id()));
        }
        for &corner in &corners {
            assert_eq!(gaps.node_of(corner), name);
            // A gap is asked by the vertex that names its node.
            assert_eq!(gaps.cause(&world, corner).is_some(), corner == name);
        }
        let node = gaps.node(&world, corners[2]);
        assert!(node.is_drawn());
        assert_eq!(node.id(), name);
        assert_eq!(node.vertices().len(), 4);
        assert!(corners.iter().all(|&corner| node.holds(corner)));
        assert_eq!(gaps.cause(&world, name), Some(why));
        assert_eq!(gaps.first_cause(), Some(why));
        // A vertex of the bottom is no part of it, and an edge down a side stays.
        let below = world
            .vertices()
            .iter()
            .map(|(id, _)| id)
            .find(|id| !corners.contains(id))
            .expect("a vertex of the bottom");
        assert_eq!(gaps.node_of(below), below);
        assert!(!node.holds(below));
        // The face vanishes once.
        assert!(gaps.with(&world, &index, top, why).is_none());
    }

    #[test]
    fn the_middle_of_a_node_is_its_vertex_or_the_centroid_of_the_vertices_a_gap_draws_together() {
        let (world, index, top) = cube();
        let vertex = world
            .face(top)
            .lanes()
            .next()
            .expect("a lane")
            .edge()
            .start()
            .expect("a vertex");
        // Without a gap the node is the vertex alone.
        assert_eq!(Gaps::default().node(&world, vertex.id()).middle(), vertex.point());
        // The top of the cube: its four corners are one node, whose middle lies in the plane z = 10 over the centre.
        let gaps = Gaps::default()
            .with(&world, &index, top, SkinError::SurfaceEnds(top))
            .expect("a face of one loop inside the skin");
        let node = gaps.node(&world, vertex.id());
        assert_eq!(node.vertices().len(), 4);
        assert!(
            node.middle().coincides(Vec3::new(5.0, 5.0, 10.0), 1e-12),
            "{:?}",
            node.middle()
        );
        // The node is the same whichever of its vertices asks for it, and so is its middle.
        for corner in node.vertices() {
            let named = gaps.node(&world, corner.id());
            assert_eq!(named.middle(), node.middle());
        }
    }

    #[test]
    fn faces_that_vanish_beside_each_other_are_one_gap() {
        // The top of the cube and a side of it share an edge: their six vertices are one node, named by the lowest.
        let (world, index, top) = cube();
        let beside = world
            .face(top)
            .lanes()
            .next()
            .expect("a lane")
            .edge()
            .faces()
            .map(|face| face.id())
            .find(|face| *face != top)
            .expect("the face beyond an edge of the top");
        let gaps = Gaps::default()
            .with(&world, &index, top, SkinError::SurfaceEnds(top))
            .and_then(|gaps| gaps.with(&world, &index, beside, SkinError::SurfaceEnds(beside)))
            .expect("two faces of one loop each");
        let drawn: BTreeSet<VertexId> = [top, beside]
            .into_iter()
            .flat_map(|face| {
                world
                    .face(face)
                    .lanes()
                    .filter_map(|lane| lane.end_vertex())
                    .map(|v| v.id())
                    .collect::<Vec<_>>()
            })
            .collect();
        assert_eq!(drawn.len(), 6);
        let name = *drawn.iter().next().expect("six vertices");
        assert!(drawn.iter().all(|&vertex| gaps.node_of(vertex) == name));
        assert_eq!(gaps.node(&world, name).vertices().len(), 6);
    }

    #[test]
    fn a_band_between_two_rings_draws_them_into_the_one_of_the_lower_id() {
        // The chamfer on the rim of a hole: a face of two loops, each one ring, the top across the one and the wall of
        // the hole across the other. Its rings stay, drawn into one; the top of the block, of a loop of four edges and
        // the ring, is no band.
        let mut world = World::new();
        let (body, band) = chamfered_hole(&mut world, 1.0);
        let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
        let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &face)| (face, k)).collect();
        let rings: Vec<EdgeId> = world.face(band).lanes().map(|lane| lane.edge().id()).collect();
        let [low, high] = [rings[0].min(rings[1]), rings[0].max(rings[1])];
        let none = Gaps::default();
        assert_eq!(
            (none.kept_of(high), none.drawn_into(low), none.drawn_cause(low)),
            (high, None, None)
        );
        let why = SkinError::LoopsPass(band);
        let gaps = none.with(&world, &index, band, why).expect("a band between two rings");
        assert!(gaps.holds_face(band));
        assert!(!gaps.holds_edge(low) && !gaps.holds_edge(high));
        assert_eq!((gaps.kept_of(high), gaps.kept_of(low)), (low, low));
        assert_eq!((gaps.drawn_into(low), gaps.drawn_into(high)), (Some(high), None));
        assert_eq!((gaps.drawn_cause(low), gaps.drawn_cause(high)), (Some(why), None));
        assert_eq!(gaps.first_cause(), Some(why));
        // The band vanishes once, and a face across it does not vanish beside it.
        assert!(gaps.with(&world, &index, band, why).is_none());
        let top = world
            .edge(low)
            .faces()
            .chain(world.edge(high).faces())
            .find(|face| face.id() != band && face.loops().count() == 2)
            .expect("the top, of its outer loop and the ring");
        assert!(
            none.with(&world, &index, top.id(), why).is_none(),
            "a loop of four edges is no ring"
        );
    }

    #[test]
    fn a_face_at_the_boundary_of_the_skin_is_no_gap() {
        // Without the faces beside it among the faces of the skin, an edge of the top has no second face there.
        let (world, _, top) = cube();
        let alone: BTreeMap<FaceId, usize> = [(top, 0)].into_iter().collect();
        assert!(
            Gaps::default()
                .with(&world, &alone, top, SkinError::SurfaceEnds(top))
                .is_none()
        );
    }

    /// The ball united with a column wider than it of the sweep, turned by `turn`, with its faces as the faces of a
    /// skin and its sphere: the cap of the ball outside the column is a lens between the start and the side of the
    /// column.
    fn ball_beside_a_wide_column(turn: &str) -> (World, BTreeMap<FaceId, usize>, FaceId) {
        let layout = crate::local_sweep_tests::layouts()
            .into_iter()
            .find(|(name, _)| *name == "wide")
            .expect("the wide layout")
            .1;
        let axes = crate::local_sweep_tests::orientations()
            .into_iter()
            .find(|(name, _)| *name == turn)
            .expect("an orientation")
            .1;
        let mut world = World::new();
        let bodies = layout
            .turned(axes)
            .united(&mut world)
            .expect("the ball and the column unite");
        let faces: Vec<FaceId> = world.body(bodies[0]).faces().map(|face| face.id()).collect();
        let index = faces.iter().enumerate().map(|(k, &face)| (face, k)).collect();
        let sphere = *faces
            .iter()
            .find(|&&face| matches!(world.face(face).surface(), pm_geometry::Surface::Sphere(_)))
            .expect("the sphere");
        (world, index, sphere)
    }

    #[test]
    fn a_lens_whose_side_runs_through_vertices_that_carry_no_shape_keeps_one_edge_per_side() {
        // Turned by y, the start of the column lies in the plane through the poles of the ball, and the circle in
        // which it cuts the sphere is split at the poles: the side of the cap along the start is three edges, joined
        // at the poles, which carry no shape. Turned by z, the poles lie elsewhere and each side is one edge.
        for (turn, edges_of_the_loop) in [("y", 4), ("z", 2)] {
            let (world, index, sphere) = ball_beside_a_wide_column(turn);
            let loop_edges: Vec<EdgeId> = world.face(sphere).lanes().map(|lane| lane.edge().id()).collect();
            assert_eq!(loop_edges.len(), edges_of_the_loop, "{turn}");
            let why = SkinError::SurfaceEnds(sphere);
            let gaps = Gaps::default().with(&world, &index, sphere, why).expect("a lens");
            assert!(gaps.holds_face(sphere));
            // One pair, the general case of a lens: the edge of the lower ID of the two kept, the other drawn into it.
            let kept: Vec<EdgeId> = loop_edges
                .iter()
                .copied()
                .filter(|&edge| gaps.drawn_into(edge).is_some())
                .collect();
            assert_eq!(kept.len(), 1, "{turn}");
            let drawn = gaps.drawn_into(kept[0]).expect("the edge drawn into the kept one");
            assert_eq!(gaps.kept_of(drawn), kept[0]);
            assert_eq!(gaps.drawn_cause(kept[0]), Some(why));
            // Every other edge goes, drawn to a point: the loop has two nodes, its corners.
            let held = loop_edges.iter().filter(|&&edge| gaps.holds_edge(edge)).count();
            assert_eq!(held, edges_of_the_loop - 2, "{turn}");
            let nodes: BTreeSet<VertexId> = world
                .face(sphere)
                .lanes()
                .filter_map(|lane| lane.end_vertex())
                .map(|vertex| gaps.node_of(vertex.id()))
                .collect();
            assert_eq!(nodes.len(), 2, "{turn}");
            assert!(
                nodes.iter().all(|&node| !world.vertex(node).carries_no_shape()),
                "{turn}: a node of a lens is named by a corner"
            );
        }
    }

    #[test]
    fn an_edge_is_drawn_to_a_point_only_at_a_vertex_that_carries_no_shape() {
        let (world, _, sphere) = ball_beside_a_wide_column("y");
        let none = Gaps::default();
        let lanes: Vec<LaneRef<'_>> = world.face(sphere).lanes().collect();
        // An edge from a corner to a pole: it goes, and the pole is drawn into the node of the corner.
        let to_pole = lanes
            .iter()
            .map(|lane| lane.edge())
            .find(|edge| edge.vertices().filter(|v| v.carries_no_shape()).count() == 1)
            .expect("an edge from a corner to a pole");
        let gaps = none.with_drawn(&world, to_pole.id()).expect("an edge at a pole");
        assert!(gaps.holds_edge(to_pole.id()) && gaps.first_cause().is_none());
        let [a, b] = [to_pole.start(), to_pole.end()].map(|v| v.expect("two vertices").id());
        assert_eq!(gaps.node_of(a), gaps.node_of(b));
        assert_eq!(gaps.node_of(a), a.min(b));
        // It goes once.
        assert!(gaps.with_drawn(&world, to_pole.id()).is_none());
        // An edge between two corners is no run through a point without shape.
        let between_corners = world
            .face(sphere)
            .lanes()
            .map(|lane| lane.edge())
            .find(|edge| edge.vertices().all(|v| !v.carries_no_shape()))
            .expect("the edge between the sphere and the side of the column");
        assert!(none.with_drawn(&world, between_corners.id()).is_none());
    }
}
