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
//! - **An annulus**, faces that vanish whose region has two boundary loops, its **rings** (a ring of bands around a
//!   closed run, or one face of two loops of which one has vertices), is drawn together like a disk: every edge goes
//!   and every vertex is one node. The faces around each ring are a **cycle**: faces with corners at the node, or one
//!   face whose loop lies wholly on the ring and has no corner, an **inner** face. The node is closed by a
//!   triangulation between the two cycles ([`super::split`]): its points are where the edge at each corner of one cycle
//!   meets a face of the other, and the inner face is bounded by the new edges between them alone. Where both cycles
//!   are inner faces, the annulus is the band between two rings ([`Gaps::banded`]): its vertices are gone, and an edge
//!   of each ring is drawn into one ring edge, as below.
//! - **A face of two edges with a different face across each** is drawn together to one edge: the two faces across
//!   become neighbours along the branch of the intersection of their images where the face was. The edge of the lower
//!   ID stays, and the other is drawn into it: the lane of the face across it becomes a lane of the edge that stays.
//!   Two shapes have two edges: a **band between two rings** (a face of two loops, each one edge without vertices),
//!   and a **lens** (a face of one loop of two sides between the same two corners, the cap of a column where it
//!   enters a ball beside its end). The vertices of a lens stay: they are vertices of the edge that stays.
//! - **A ring that closes**: a ring of a face whose loops are each one ring, where the face across it meets no other
//!   face across the gap (one ring, the same face across both rings, or a band whose faces across turn out not to meet
//!   where it was, [`Gaps::parted`]), goes with the gap: the loop of that ring is gone from the face across it,
//!   which covers the side of the ring away from it ([`Gaps::closing`]). Where that side is no disc of its surface
//!   ([`OrientedFaceRef::disc_loops`]) and the face has no loop left (a plane inside its ring), that face keeps no
//!   region and vanishes in turn; with a loop left (the side of a column beyond a ring) it is bounded on one side
//!   only, and the gap is not closed.
//! - **A face without loops** (a whole sphere turned inside out), or one whose every loop has closed, vanishes and
//!   draws nothing together.
//!
//! A vertex that carries no shape ([`pm_topology::VertexRef::carries_no_shape`]) is no corner of a face: only two
//! faces meet there, and it splits the run of edges along which they meet, e.g. a circle where it runs through a pole
//! of a sphere, which no curve in the parameter plane of the sphere passes. So the corners of a loop are its vertices
//! that carry shape, and a **side** of a loop is the run of its edges between two corners, with one face across. A
//! side of several Edges is one Edge to a gap. A blend contact takes precedence over an end section.
//! The lowest Edge ID breaks ties. Every other Edge of that side is **drawn
//! to a point** ([`Gaps::with_drawn`]), its two vertices one node. So is an edge that collapses at a vertex that
//! carries no shape: a vertex of the faces moved past that vertex, which lies on the run no longer, and the edge beyond
//! it runs on from the vertex that moved. No face vanishes then. Nor does one where an edge collapses between two
//! corners while each of its faces keeps a region ([`Gaps::with_collapsed`]): the vertices of the edge have passed each
//! other, the edge is drawn to a point, and the faces around its two vertices are one fan, in which two faces that were
//! not neighbours become neighbours (the split of a closed fan in `skin/split`).
//!
//! **Two vertices that meet and are gone**: where the images of the three faces at a vertex have no point near it,
//! and another vertex of the same three faces, joined to it by every edge at both, has none either, while every face
//! at the two has a loop of exactly two lanes between them, the two have met ([`Gaps::with_met`]). Every edge between
//! them closes on itself, a ring without vertices, and each such loop is two loops of one ring each
//! ([`Gaps::loops_of`]). Which ring still bounds its face is read once the plan is made (`loop_sides` of the skin): a
//! ring that bounds neither of its faces is dropped ([`Gaps::with_dropped`]) and leaves the plan, and a face that keeps
//! no region is a gap like any other. A ring of a met pair closes only together with the faces across it, when they go
//! in the same round: on a face that stays, the side of the ring away from it would be read by the old arc of the edge,
//! not by the ring, which is not built.
//!
//! Where not every edge at the two runs between them, an edge at the one either runs to the other or has its like
//! there, between the same two of the three faces. Of the edges between the two one is gone, the one whose new curve
//! lies beyond the image of the third face ([`super::vertex::met_with`]): it is drawn to a point as an edge that
//! collapses between two corners ([`Gaps::with_collapsed`]). The third face lies twice around that node. Joined to
//! itself there it parts the other two, and another edge between the two vertices closes to a ring, while two like
//! edges run on into each other as one. Where two of the edges are gone, the face between them keeps no region.
//!
//! The plan of the skin is made on that topology. Around the gaps, the new edge a lane of the faces of the skin lies on
//! is that of its edge, or of the edge its edge is drawn into ([`Gaps::kept_of`]); a lane of a ring that closes is no
//! lane of its loop.
//!
//! | A face keeps no region | Told by |
//! |---|---|
//! | its surface is turned inside out by its distance everywhere over the face, and over what its image grows by beyond the edges at which the images part (a round of a radius below the thickness) | the surface, and for one that is wider beyond the face the points the images meet in there, before any region ([`used_up`](super::reach::used_up)) |
//! | it is at rest, and a plane beside it moves over all of it | the old geometry alone, before any point ([`super::swept`]) |
//! | every edge of it has moved past the corner opposite to it | where one of its edges collapses: no point at which two of its new edges cross, its corners among them, lies on its side of all the others ([`keeps_no_region`]) |
//! | its loops have passed each other everywhere | once the plan is made: no point of a loop lies on the side of another it lay on before (`loop_sides` of the skin) |
//! | a ring of it closed, the side of the ring away from it is no disc of its surface, and it has no loop left | the topology of its surface beside the ring ([`Gaps::closing`]) |
//!
//! | The gap | Faces around it | The new geometry |
//! |---|---|---|
//! | a face with three neighbours | 3 | the point the three meet in |
//! | a strip between two faces with two ends | 4 | the two faces become neighbours: a point at each end and the edge between them |
//! | a face with k neighbours, or several faces that are a disk together | k | the split of a vertex with k faces; two faces on one surface facing one side under one image are joined by it, and are one face once the body is built |
//! | a disk with two faces around it whose edges at it run on along one curve | 2 | a point on that curve in the gap, which carries no shape: the edges are one |
//! | a disk at whose node one edge alone ends, at both of its ends | 2 | none: the edge runs on along its curve into itself, a ring |
//! | an annulus: a cycle of faces with corners around each ring, or around one of them an inner face | k + m | per corner of a cycle the point where its edge meets a face of the other cycle, and between two such points a new edge between a face of each cycle |
//! | an annulus with an inner face around each ring | 2 | the edge between the two, a ring, as for a band between two rings |
//! | a band between two rings whose faces across meet where it was | 2 | the edge between the two faces across the rings |
//! | a lens: one loop of two sides between the same two corners | 2 | the edge between the two faces across its sides, between its two corners |
//! | a face of one ring, of two rings with one face across, or a band whose faces across do not meet | 1 per ring | none: each ring closes on its face |
//! | a face without loops left | 0 | none |
//! | the faces around it do not meet so | | the failure that showed the gap |
//!
//! Not covered, and failing with what showed the gap: a face of more than two loops; a gap at the boundary of the
//! faces of the skin (a face turned inside out at the rim of a sheet beside which the others keep the images of their
//! edges leaves none, and is dropped before) or at a step; a face of two edges beside another face that vanishes,
//! unless a ring between the two closes with both (the wall of a hole and the round on its rim are together a band
//! between the two outer rings, which is not told); a gap that is neither a disk nor an annulus (a face around it loses
//! every edge at a node where no other face has a corner, more than two cycles, or an edge outside it joins two of its
//! vertices beside another edge at a node that is no annulus); an annulus whose corners do not close by the
//! triangulation between its cycles (a corner whose edge runs on into the next one without meeting the other ring).

use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, PCurveEval};
use pm_numerics::{Comparison, DisjointSets, Vec3, classify, compare_parameters, larger_tolerance};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeId, EdgeRef, FaceId, FaceRef, LaneRef, VertexId, VertexRef, World};

use super::SkinError;
use super::edge::new_direction;
use super::lanes::{lane_end, lanes_in};
use super::loops::SideLane;
use super::plan::{EdgePlan, FacePlan, Image, VertexPlan};

/// The most edges of a face that is judged by its corners ([`keeps_no_region`]): five. In a polygon of up to five
/// corners there is one from which all of it is seen, so that a region of the face has a corner on its side of every
/// edge; with six edges or more a region may have none.
const JUDGED_EDGES_MAX: usize = 5;

/// The fewest edges of a face that is judged by its corners: three. A corner is judged against the edges it does not
/// lie on, and a loop of one or two edges has none.
const JUDGED_EDGES_MIN: usize = 3;

/// The gaps of a skin: the faces that vanish, the edges that go with them or are drawn to a point, the vertices they
/// draw together and the edges they draw into one.
///
/// Invariant: every face of `faces` is a disk, an annulus, a face of two sides (a band or a lens), or a face whose
/// loops left are none once its rings have closed. `edges` are the edges of the loops of the disks and the annuli,
/// each with two vertices or none and its other face among the faces of the skin, and the edges drawn to a point, each
/// with two different vertices: one at least carries no shape, or the edge is one of `collapsed`, an edge between two
/// corners; `node` maps every vertex of those edges to the vertex of the lowest ID among those it is drawn together
/// with, itself among them. `pairs` holds per face of two sides an edge of each, each with its other
/// face one of the skin and no gap, the two faces different, and either both without vertices (a band) or both between
/// the same two different nodes (a lens, whose other edges are drawn to a point): by the edge of the lower ID the one
/// of the higher ID and the face; no such edge is in `edges`. `closed` are rings (edges without vertices) of faces of
/// `faces`, each between such a face and one face of the skin, which is either a gap as well or covers the side of the
/// ring away from it, a disc of its surface; no such edge is one of `edges` or of `pairs`. `met` maps each vertex of a
/// pair that met to the other, two different vertices of no edge of `edges` that share every edge at them; `dropped`
/// are edges between such a pair. `dissolved` are all the vertices of nodes of annuli that are bands; the two edges of
/// such a band in `pairs` run between them and are rings around the gaps. `cut` are creases whose image a plan did not
/// hold. Established by [`Gaps::with`], [`Gaps::with_drawn`], [`Gaps::with_collapsed`], [`Gaps::parted`],
/// [`Gaps::with_met`], [`Gaps::with_dropped`], [`Gaps::banded`] and [`Gaps::with_cut`].
#[derive(Clone, Debug, Default)]
pub(super) struct Gaps {
    /// Per face that vanishes, the failure that showed it.
    faces: BTreeMap<FaceId, SkinError>,
    edges: BTreeSet<EdgeId>,
    node: BTreeMap<VertexId, VertexId>,
    pairs: BTreeMap<EdgeId, (EdgeId, FaceId)>,
    closed: BTreeSet<EdgeId>,
    /// Per ring of `closed` that its face across does not cover alone ([`Gaps::closing`]): that face, and the failure
    /// that showed the gap of the ring.
    open: BTreeMap<EdgeId, (FaceId, SkinError)>,
    /// Per ring of `closed` whose face across stays and covers the side of the ring away from it, a disc of its
    /// surface ([`Gaps::closing`]): that face, and the failure that showed the gap of the ring.
    covered: BTreeMap<EdgeId, (FaceId, SkinError)>,
    /// The faces of `faces` shown to keep no region whose rings closed each on the face across it
    /// ([`Gaps::with_rings`], [`Gaps::parted`]); not the faces that went in turn.
    ringed: BTreeSet<FaceId>,
    /// Per face made one with another over the region their rings bound together ([`Gaps::closed_together`]): the
    /// face of the lowest ID among them, which keeps their loops.
    merged: BTreeMap<FaceId, FaceId>,
    /// Per vertex of a pair that met and is gone ([`Gaps::with_met`]), the other vertex of the pair.
    met: BTreeMap<VertexId, VertexId>,
    /// The rings of met pairs that bound no face of the skin ([`Gaps::with_dropped`]): they leave the plan.
    dropped: BTreeSet<EdgeId>,
    /// The vertices of the nodes of annuli that are bands between two rings ([`Gaps::banded`]): they are gone, and the
    /// edge their rings are drawn into is a ring.
    dissolved: BTreeSet<VertexId>,
    /// Per edge of `edges` drawn to a point because it collapsed between two corners ([`Gaps::with_collapsed`]): the
    /// failure that showed it.
    collapsed: BTreeMap<EdgeId, SkinError>,
    /// The creases whose image a plan did not hold ([`Gaps::with_cut`]): the offsets of their faces are intersected.
    cut: BTreeSet<EdgeId>,
}

/// A ring that closed on a face that stays ([`Gaps::closing`]).
#[derive(Clone, Copy)]
struct Lost {
    ring: EdgeId,
    /// The face across the ring, which stays.
    face: FaceId,
    /// The failure that showed the gap of the ring.
    why: SkinError,
    /// Whether the side of the ring away from `face` is a disc of its surface.
    disc: bool,
}

impl Gaps {
    /// Whether `face` vanishes.
    pub(super) fn holds_face(&self, face: FaceId) -> bool {
        self.faces.contains_key(&face)
    }

    /// Whether `edge` goes with a face that vanishes, so that its lanes are no lanes of the loops of the faces of the
    /// skin: an edge of a disk, a ring that closes ([`Gaps::closes`]), or a dropped ring of a met pair. The edges of a
    /// face of two edges do not go; they are drawn into one ([`Gaps::kept_of`]).
    pub(super) fn holds_edge(&self, edge: EdgeId) -> bool {
        self.edges.contains(&edge) || self.closes(edge)
    }

    /// Whether `edge` is a ring whose loop is gone from the faces of the skin: a ring that closes on the face across
    /// it, which covers the side of the ring away from it ([`Gaps::closing`]), or a ring of a met pair that bounds no
    /// face ([`Gaps::with_dropped`]).
    pub(super) fn closes(&self, edge: EdgeId) -> bool {
        self.closed.contains(&edge) || self.dropped.contains(&edge)
    }

    /// Whether `vertex` met another vertex and is gone with it ([`Gaps::with_met`]).
    pub(super) fn is_met(&self, vertex: VertexId) -> bool {
        self.met.contains_key(&vertex)
    }

    /// Whether a gap takes `vertex` from its place: it is drawn together with others at a node, or it met another
    /// vertex and is gone ([`Gaps::with_met`]).
    pub(super) fn takes(&self, vertex: VertexId) -> bool {
        self.node.contains_key(&vertex) || self.is_met(vertex)
    }

    /// The vertices of `edge` around the gaps, its start and its end: none for a vertex that met another and is gone,
    /// so that an edge between a met pair is a ring, nor for a vertex of an annulus that is a band
    /// ([`Gaps::banded`]), so that the edge its rings are drawn into is one.
    pub(super) fn ends<'w>(&self, edge: EdgeRef<'w>) -> [Option<VertexRef<'w>>; 2] {
        [edge.start(), edge.end()]
            .map(|end| end.filter(|vertex| !self.is_met(vertex.id()) && !self.dissolved.contains(&vertex.id())))
    }

    /// Whether `edge` closes to a ring around the gaps although it has vertices: it runs between a met pair
    /// ([`Gaps::with_met`]), or it is the edge the rings of an annulus that is a band are drawn into
    /// ([`Gaps::banded`]).
    pub(super) fn rings_anew(&self, edge: EdgeRef<'_>) -> bool {
        let gone = |vertex: Option<VertexRef<'_>>| vertex.is_some_and(|v| self.dissolved.contains(&v.id()));
        self.is_met_ring(edge) || (gone(edge.start()) && gone(edge.end()))
    }

    /// The loops across the gap at the node `node` all of whose lanes lie on edges of the gaps, and not all on rings
    /// that close: the loops of the faces of the skin (`index` by their IDs; a face that vanishes is none) across an
    /// edge of a face that vanishes into the node, each as its lanes in its order, in the order of those faces and
    /// their lanes. Each is the inner loop of an annulus at the node, a cycle of one face without corners.
    ///
    /// # Cost
    /// O(lanes of the faces that vanish + lanes of the loops across them).
    pub(super) fn inner_loops<'w>(
        &self,
        world: &'w World,
        index: &BTreeMap<FaceId, usize>,
        node: VertexId,
    ) -> Vec<Vec<LaneRef<'w>>> {
        let mut loops: Vec<Vec<LaneRef<'w>>> = Vec::new();
        for gone in self.faces_at(world, node) {
            for lane in world.face(gone).lanes() {
                for across in lane.edge().lanes() {
                    let face = across.face().id();
                    if !index.contains_key(&face) || self.holds_face(face) {
                        continue;
                    }
                    let lanes: Vec<LaneRef<'w>> = across.r#loop().lanes().collect();
                    let inner = lanes.iter().all(|l| self.holds_edge(l.edge().id()))
                        && !lanes.iter().all(|l| self.closes(l.edge().id()));
                    if inner && !loops.iter().any(|known| known[0].r#loop().id() == across.r#loop().id()) {
                        loops.push(lanes);
                    }
                }
            }
        }
        loops
    }

    /// The gaps with the annulus at the node `node` drawn together as a band between two rings: no face around it has
    /// a corner, and its two rings are each a loop of one face of the skin (`index` by their IDs, with the faces that
    /// vanish) all of whose lanes lie on edges of the gaps, a cycle of one face without corners each, of two different
    /// faces. The edge of the lowest ID of each loop stays a lane of its face, the one of the lower ID of the two takes
    /// the other in ([`Gaps::with_pair`] for a face of two edges), and the vertices of the node are gone: the edge is a
    /// ring ([`Gaps::ends`]). Every other edge of the rings goes with the gap. None where the node is no such annulus
    /// ([`Gaps::inner_loops`]).
    ///
    /// # Cost
    /// That of [`Gaps::inner_loops`].
    pub(super) fn banded(&self, world: &World, index: &BTreeMap<FaceId, usize>, node: VertexId) -> Option<Gaps> {
        let loops = self.inner_loops(world, index, node);
        let [first, second] = &loops[..] else {
            return None;
        };
        if first[0].face().id() == second[0].face().id() {
            return None;
        }
        let lowest = |lanes: &[LaneRef<'_>]| lanes.iter().map(|lane| lane.edge().id()).min();
        let (a, b) = (lowest(first)?, lowest(second)?);
        let (kept, drawn) = if a < b { (a, b) } else { (b, a) };
        let band = self.faces_at(world, node).next()?;
        let mut gaps = self.clone();
        gaps.edges.remove(&kept);
        gaps.edges.remove(&drawn);
        gaps.pairs.insert(kept, (drawn, band));
        gaps.dissolved.extend(
            self.node
                .iter()
                .filter(|&(_, of)| *of == node)
                .map(|(&vertex, _)| vertex),
        );
        Some(gaps)
    }

    /// Whether `edge` is a crease whose image a plan did not hold ([`Gaps::with_cut`]).
    pub(super) fn is_cut(&self, edge: EdgeId) -> bool {
        self.cut.contains(&edge)
    }

    /// The gaps with the creases `edges` cut: a plan did not hold their images, and the next intersects the offsets of
    /// their faces ([`super::kind::crease_kind`]).
    ///
    /// # Preconditions
    /// `edges` are not cut yet, one at least: a cut crease is planned as a sharp edge.
    ///
    /// # Cost
    /// O(log creases cut) per edge.
    pub(super) fn with_cut(&self, edges: &BTreeSet<EdgeId>) -> Gaps {
        assert!(
            !edges.is_empty() && edges.iter().all(|&edge| !self.is_cut(edge)),
            "a crease is cut once"
        );
        let mut gaps = self.clone();
        gaps.cut.extend(edges);
        gaps
    }

    /// Whether `edge` runs between the two vertices of a pair that met: it closes to a ring ([`Gaps::with_met`]).
    pub(super) fn is_met_ring(&self, edge: EdgeRef<'_>) -> bool {
        match (edge.start(), edge.end()) {
            (Some(start), Some(end)) => self.met.get(&start.id()) == Some(&end.id()),
            _ => false,
        }
    }

    /// The failure that showed the pair that met where `edge` runs between them: [`SkinError::VertexSplits`] of the
    /// vertex of the lower ID, which has no point; none for any other edge.
    pub(super) fn met_cause(&self, edge: EdgeRef<'_>) -> Option<SkinError> {
        if !self.is_met_ring(edge) {
            return None;
        }
        let (start, end) = (edge.start()?.id(), edge.end()?.id());
        Some(SkinError::VertexSplits(start.min(end)))
    }

    /// The loops of `face` around the gaps, each as its lanes in its order: a loop of the face, or for a loop of two
    /// lanes between a met pair, each of its lanes alone, a loop of one ring ([`Gaps::with_met`]). Lanes of the edges
    /// of the gaps are not left out.
    ///
    /// # Cost
    /// O(lanes of the face); one allocation per loop.
    pub(super) fn loops_of<'w>(&self, face: FaceRef<'w>) -> Vec<Vec<LaneRef<'w>>> {
        let mut loops = Vec::new();
        for lane_loop in face.loops() {
            let lanes: Vec<LaneRef<'w>> = lane_loop.lanes().collect();
            if lanes.iter().all(|lane| self.is_met_ring(lane.edge())) {
                loops.extend(lanes.into_iter().map(|lane| vec![lane]));
            } else {
                loops.push(lanes);
            }
        }
        loops
    }

    /// The pairs of rings of `face` that were one loop between a met pair ([`Gaps::loops_of`]), each as the lanes of
    /// the face on them in the order of the loop, where neither ring is an edge of the gaps.
    ///
    /// # Cost
    /// O(lanes of the face).
    pub(super) fn met_loops<'w>(&self, face: FaceRef<'w>) -> Vec<[LaneRef<'w>; 2]> {
        face.loops()
            .filter_map(|lane_loop| {
                let mut lanes = lane_loop.lanes();
                let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) else {
                    return None;
                };
                let met = |lane: LaneRef<'_>| self.is_met_ring(lane.edge()) && !self.holds_edge(lane.edge().id());
                (met(a) && met(b)).then_some([a, b])
            })
            .collect()
    }

    /// The gaps with the vertices `vertex` and `other` met and gone: every edge between them closes to a ring, and
    /// every loop of two lanes between them is two loops of one ring each ([`Gaps::loops_of`]).
    ///
    /// # Preconditions
    /// The two are different vertices of no node of the gaps and of no pair that met, and share every edge at them.
    ///
    /// # Cost
    /// O(log vertices that met).
    pub(super) fn with_met(&self, vertex: VertexId, other: VertexId) -> Gaps {
        assert!(
            vertex != other && !self.is_met(vertex) && !self.is_met(other),
            "two different vertices meet once"
        );
        let mut gaps = self.clone();
        gaps.met.insert(vertex, other);
        gaps.met.insert(other, vertex);
        gaps
    }

    /// The gaps with the rings `rings` dropped: each bounds no face of the skin, and its edge leaves the plan.
    ///
    /// # Preconditions
    /// Every ring runs between a pair that met.
    pub(super) fn with_dropped(&self, world: &World, rings: &[EdgeId]) -> Gaps {
        let mut gaps = self.clone();
        for &ring in rings {
            assert!(self.is_met_ring(world.edge(ring)), "a ring is dropped where a pair met");
            gaps.dropped.insert(ring);
        }
        gaps
    }

    /// The band between two rings whose rings are drawn into `edge`, the ring of the lower ID; none for any other edge,
    /// also for the edge a lens draws its edges into.
    ///
    /// # Cost
    /// O(log faces of two edges).
    pub(super) fn band_of(&self, world: &World, edge: EdgeId) -> Option<FaceId> {
        let &(_, face) = self.pairs.get(&edge)?;
        matches!(self.ends(world.edge(edge)), [None, None]).then_some(face)
    }

    /// The failure that showed `face` to vanish; none for a face that does not.
    pub(super) fn why(&self, face: FaceId) -> Option<SkinError> {
        self.faces.get(&face).copied()
    }

    /// The face `face` is made one with, over the region the rings closed on their faces bound together
    /// ([`Gaps::closed_together`]): the face of the lowest ID among them, `face` itself for that one; none for a face
    /// made one with no other.
    pub(super) fn merged_into(&self, face: FaceId) -> Option<FaceId> {
        self.merged.get(&face).copied()
    }

    /// The failure that showed the gap of a ring that closed on `face`, which stays; none where no ring closed on it.
    ///
    /// # Cost
    /// O(rings that closed).
    pub(super) fn ring_cause(&self, face: FaceId) -> Option<SkinError> {
        self.lost().find(|lost| lost.face == face).map(|lost| lost.why)
    }

    /// The rings that closed on a face that stays, those left open first.
    fn lost(&self) -> impl Iterator<Item = Lost> + '_ {
        let of =
            |disc: bool| move |(&ring, &(face, why)): (&EdgeId, &(FaceId, SkinError))| Lost { ring, face, why, disc };
        self.open
            .iter()
            .map(of(false))
            .chain(self.covered.iter().map(of(true)))
            .filter(|lost| !self.holds_face(lost.face))
    }

    /// The faces shown to keep no region whose rings closed ([`Gaps::with_rings`], [`Gaps::parted`]), each with a face
    /// of `kept` that lies on its surface facing the same side, and the failure that showed it. Such a face is a piece
    /// of a face of the solid that runs on beyond its rings (the side of a column through a ball, on either side of
    /// the ball): turned inside out it takes from the other piece where both have one image, which its own loops do
    /// not tell.
    ///
    /// # Cost
    /// O(such faces · `kept`) comparisons of surfaces.
    pub(super) fn pieces<'a>(
        &'a self,
        world: &'a World,
        kept: &'a [FaceId],
    ) -> impl Iterator<Item = (FaceId, FaceId, SkinError)> + 'a {
        self.ringed.iter().flat_map(move |&gone| {
            let of = world.face(gone);
            kept.iter()
                .filter(move |&&other| {
                    let other = world.face(other);
                    other.surface() == of.surface() && other.facing() == of.facing()
                })
                .map(move |&other| (gone, other, self.faces[&gone]))
        })
    }

    /// The gaps with the rings that closed on faces of one surface closed together: rings lost on faces of one surface
    /// that face one side close together where each lies on the side of every other away from its face
    /// ([`super::drawn::side_of_ring`]) and those sides meet in a region of the surface the rings bound alone. The
    /// faces across them become one face over that region, the one of the lowest ID, with all their other loops
    /// ([`Gaps::merged_into`]).
    ///
    /// | The rings that lie on each other's side away from their faces | The region their sides meet in | Result |
    /// |---|---|---|
    /// | one ring whose side is a disc (the top of a block over a hole) | the disc | its face covers it alone |
    /// | one ring whose side is no disc (the side of a column beyond its ring) | runs on without end | not closed |
    /// | several, the side of one a disc (two caps of a sphere, each beyond the other's ring) | the disc beyond the other rings | one face |
    /// | several that all wind around the surface (two pieces of the side of a column) | the band between them | one face |
    /// | several that do not all wind, no side a disc (two discs of a plane) | runs on without end | not closed |
    ///
    /// # Errors
    /// The failure that showed the gap of a ring whose region runs on without end, or of rings of which some but not
    /// all lie on each other's side away from their faces. The gap is not closed then.
    ///
    /// # Cost
    /// Per surface with r rings r² projections onto their curves; O(rings that closed · surfaces) to group them.
    pub(super) fn closed_together(&self, world: &World) -> Result<Gaps, SkinError> {
        let mut gaps = self.clone();
        gaps.merged.clear();
        // The rings grouped by the surface of their faces and the side the faces face.
        let mut groups: Vec<Vec<Lost>> = Vec::new();
        for lost in self.lost() {
            let of = world.face(lost.face);
            let same = |member: &Lost| {
                let other = world.face(member.face);
                other.surface() == of.surface() && other.facing() == of.facing()
            };
            match groups.iter_mut().find(|group| same(&group[0])) {
                Some(group) => group.push(lost),
                None => groups.push(vec![lost]),
            }
        }
        for group in &groups {
            let lane = |of: &Lost| {
                world
                    .edge(of.ring)
                    .lanes()
                    .find(|lane| lane.face().id() == of.face)
                    .expect("a ring that closed has a lane on the face across it")
            };
            // Whether the ring `b` lies on the side of the ring `a` away from the face of `a`.
            let beyond = |a: &Lost, b: &Lost| {
                let edge = world.edge(b.ring);
                let point = edge.curve().eval((edge.t0() + edge.t1()) / 2.0);
                super::drawn::side_of_ring(lane(a), point, edge.tolerance()) == std::cmp::Ordering::Less
            };
            let mut sets = DisjointSets::new(group.len());
            for a in 0..group.len() {
                for b in a + 1..group.len() {
                    if beyond(&group[a], &group[b]) && beyond(&group[b], &group[a]) {
                        sets.union(a, b);
                    }
                }
            }
            for together in sets.groups_of(group) {
                if let [alone] = together[..] {
                    if alone.disc {
                        continue;
                    }
                    return Err(alone.why);
                }
                let each = together
                    .iter()
                    .all(|a| together.iter().filter(|b| b.ring != a.ring).all(|b| beyond(a, b)));
                let bounded = together.iter().any(|lost| lost.disc)
                    || together.iter().all(|lost| lane(lost).r#loop().winding() != (0, 0));
                if !(each && bounded) {
                    return Err(together[0].why);
                }
                let keeper = together
                    .iter()
                    .map(|lost| lost.face)
                    .min()
                    .expect("rings closed together are more than one");
                for lost in &together {
                    gaps.merged.insert(lost.face, keeper);
                }
            }
        }
        Ok(gaps)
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

    /// Whether `edge` is one of the two edges of a face of two edges that vanishes: the one that stays
    /// ([`Gaps::drawn_into`]) or the one drawn into it ([`Gaps::kept_of`]).
    ///
    /// # Cost
    /// O(faces of two edges).
    fn is_of_a_pair(&self, edge: EdgeId) -> bool {
        self.pairs.contains_key(&edge) || self.kept_of(edge) != edge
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

    /// The gaps with `face` added, which `why` showed to keep no region, by its loops around the gaps
    /// ([`Gaps::loops_of`]) that are left once the rings of it that close are gone ([`Gaps::closes`]), with the faces
    /// `also` that keep no region in the same round:
    ///
    /// | Its loops left | The gap |
    /// |---|---|
    /// | none (a face without loops, or every loop closed) | the face alone, which draws nothing together |
    /// | one or two, each one ring, with two different faces across two rings | a band, a face of two edges ([`Gaps::with_pair`]) |
    /// | one or two, each one ring, otherwise (one ring, or one face across both) | each ring closes on the face across it ([`Gaps::closing`]) |
    /// | one loop of two sides between the same two corners ([`lens_sides`]) | a lens: each side one edge, its other edges drawn to a point ([`Gaps::with_pair`], [`Gaps::with_drawn`]) |
    /// | one loop otherwise | a disk |
    /// | two loops, not both one ring | an annulus: every edge of both goes, and their vertices are one node |
    ///
    /// A ring whose face across is one of `also` goes with both ([`Gaps::with_rings`]), whichever of them is added
    /// first.
    ///
    /// None where the rule does not cover it: it vanishes already, has more than two loops left, a ring has no face
    /// across it among the faces of the skin (`index` by their IDs) or the face across is the face itself or a gap of
    /// an earlier round, a ring that closes leaves the gap open ([`Gaps::closing`]), or as a disk or an annulus an edge
    /// of it has one vertex only, no second face among the faces of the skin (the boundary of the skin), or a face of
    /// two edges that vanishes across it. A face of two edges and a face beside it vanish together in neither order:
    /// the two are one gap of another shape, which is not told.
    ///
    /// # Cost
    /// O(lanes of the face + vertices of the gaps + faces of two edges); per ring that closes the topology of the
    /// surface of the face across it beside its loops ([`OrientedFaceRef::disc_loops`]), and that of the faces that
    /// vanish in turn.
    pub(super) fn with(
        &self,
        world: &World,
        index: &BTreeMap<FaceId, usize>,
        face: FaceId,
        why: SkinError,
        also: &[FaceId],
    ) -> Option<Gaps> {
        if self.holds_face(face) {
            return None;
        }
        let loops: Vec<Vec<LaneRef<'_>>> = self
            .loops_of(world.face(face))
            .into_iter()
            .filter(|lanes| !lanes.iter().all(|lane| self.closes(lane.edge().id())))
            .collect();
        let rings: Option<Vec<LaneRef<'_>>> = loops.iter().map(|lanes| self.ring_of(lanes)).collect();
        let lanes = match (loops.as_slice(), rings) {
            ([], _) => {
                let mut gaps = self.clone();
                gaps.faces.insert(face, why);
                return Some(gaps);
            }
            ([_] | [_, _], Some(rings)) => return self.with_rings(world, index, face, &rings, why, also),
            ([only], None) => only,
            ([first, second], None) => {
                let mut gaps = self.clone();
                gaps.faces.insert(face, why);
                return gaps.drawn_with(index, first.iter().chain(second));
            }
            _ => return None,
        };
        if let Some(sides) = lens_sides(lanes) {
            // The contact runs along the disappearing band. Its end sections collapse across
            // the band and supply no interior place from which to trace the new Edge.
            let mut gaps = self.clone();
            let mut kept = Vec::with_capacity(sides.len());
            for side in sides {
                let first = *side
                    .iter()
                    .min_by_key(|lane| (lane.blend_side().is_none(), lane.edge().id()))?;
                for lane in side.iter().filter(|lane| lane.edge().id() != first.edge().id()) {
                    gaps = gaps.with_drawn(world, lane.edge().id())?;
                }
                kept.push(first);
            }
            return gaps.with_pair(index, face, [kept[0], kept[1]], why);
        }
        let mut gaps = self.clone();
        gaps.faces.insert(face, why);
        gaps.drawn_with(index, lanes)
    }

    /// The gaps with the edges of `lanes`, lanes of a face that vanishes as a disk or an annulus, gone and all their
    /// vertices drawn together into one node; a ring among them, an edge without vertices, goes and draws nothing. None
    /// where an edge has one vertex only, or no second face among the faces of the skin (`index` by their IDs), the
    /// boundary of the skin, or is an edge of a face of two edges that vanishes ([`Gaps::is_of_a_pair`]): that edge
    /// stays or is drawn into the one that stays, with the face across it a face of the skin, and does not go.
    ///
    /// # Cost
    /// O(lanes × faces of two edges + vertices of the gaps).
    fn drawn_with<'w>(
        mut self,
        index: &BTreeMap<FaceId, usize>,
        lanes: impl IntoIterator<Item = &'w LaneRef<'w>>,
    ) -> Option<Gaps> {
        let mut drawn: Vec<VertexId> = Vec::new();
        for lane in lanes {
            let edge = lane.edge();
            match self.ends(edge) {
                [Some(start), Some(end)] => drawn.extend([start.id(), end.id()]),
                [None, None] => {}
                _ => return None,
            }
            if lanes_in(edge, index).len() != 2 || self.is_of_a_pair(edge.id()) {
                return None;
            }
            self.edges.insert(edge.id());
        }
        self.draw_together(drawn);
        Some(self)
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

    /// The gaps with `edge` drawn to a point because it collapsed between two corners while each of its faces keeps a
    /// region, shown by the failure `why`: the edge goes, and its two vertices are one node, around which the faces
    /// of both run as one fan. Two of them that were not neighbours become neighbours where the fan is split, e.g. a
    /// face moved until it cuts off a corner of a block and the face across that corner. None where `edge` goes
    /// already or has no two different vertices.
    ///
    /// # Cost
    /// O(vertices of the gaps).
    pub(super) fn with_collapsed(&self, world: &World, edge: EdgeId, why: SkinError) -> Option<Gaps> {
        let edge = world.edge(edge);
        let (Some(start), Some(end)) = (edge.start(), edge.end()) else {
            return None;
        };
        if self.holds_edge(edge.id()) || start.id() == end.id() {
            return None;
        }
        let mut gaps = self.clone();
        gaps.edges.insert(edge.id());
        gaps.collapsed.insert(edge.id(), why);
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

    /// The gaps with `face`, whose loops left are each one ring (the lanes `rings`, one or two), added, which `why`
    /// showed to keep no region, with the faces `also` that keep no region in the same round:
    ///
    /// | The rings | The gap |
    /// |---|---|
    /// | two, with two different faces across them, none of `also`, no ring of a met pair | a band ([`Gaps::with_pair`]) |
    /// | otherwise | each ring closes on the face across it ([`Gaps::closing`]), with it where that is one of `also` |
    ///
    /// None where a ring has no face across it among the faces of the skin (`index` by their IDs), the face across is
    /// `face` itself or a gap of an earlier round, or a ring that closes leaves the gap open.
    ///
    /// # Preconditions
    /// `rings` are the lanes of `face` on the loops it has left, each the one lane of a loop on an edge without
    /// vertices.
    ///
    /// # Cost
    /// That of [`Gaps::with_pair`] or of [`Gaps::closing`] per ring.
    fn with_rings(
        &self,
        world: &World,
        index: &BTreeMap<FaceId, usize>,
        face: FaceId,
        rings: &[LaneRef<'_>],
        why: SkinError,
        also: &[FaceId],
    ) -> Option<Gaps> {
        let across = |lane: LaneRef<'_>| match lanes_in(lane.edge(), index)[..] {
            [first, second] => Some(if first.id() == lane.id() { second } else { first }.face().id()),
            _ => None,
        };
        let beyond: Vec<FaceId> = rings.iter().map(|&lane| across(lane)).collect::<Option<_>>()?;
        if beyond
            .iter()
            .any(|&other| other == face || (self.holds_face(other) && !also.contains(&other)))
        {
            return None;
        }
        let banded =
            beyond.iter().all(|other| !also.contains(other)) && rings.iter().all(|lane| !self.is_met_ring(lane.edge()));
        if let ([first, second], [a, b], true) = (rings, beyond.as_slice(), banded)
            && a != b
        {
            return self.with_pair(index, face, [*first, *second], why);
        }
        let mut gaps = self.clone();
        gaps.faces.insert(face, why);
        gaps.ringed.insert(face);
        rings.iter().try_fold(gaps, |gaps, lane| {
            gaps.closing(world, index, lane.edge().id(), why, also)
        })
    }

    /// The gaps with the ring `ring` closed: it goes with the gap of its face, and its loop is gone from the face
    /// across it, which covers the side of the ring away from it.
    ///
    /// | The side of the ring away from the face across | The face across |
    /// |---|---|
    /// | a disc of its surface ([`OrientedFaceRef::disc_loops`]: the top of a block over a hole, the rest of a sphere beyond a patch of it) | keeps a region: it covers the disc |
    /// | no disc (a plane or the mantle of a cylinder, which run on without end), and the face has no loop left: it lay inside the ring | keeps no region: it vanishes in turn ([`Gaps::with`]), shown by `why` as well, and draws nothing together |
    /// | no disc, and the face has a loop left (the side of a column beyond its ring at a ball) | is bounded on one side only by this ring: the ring is left open, and closes only together with rings on faces of the same surface ([`Gaps::closed_together`]) |
    ///
    /// A face of `also`, which keeps no region in the same round, goes with the ring. A ring of a met pair closes only
    /// so: on a face that stays, the side of the ring away from it would be read by the old arc of its edge.
    ///
    /// None where the ring has no two lanes in the faces of the skin (`index` by their IDs), a ring of a met pair would
    /// close on a face that stays, or a face that vanishes in turn cannot ([`Gaps::with`]).
    ///
    /// # Preconditions
    /// `ring` has no vertices, and one of its two faces is a gap of `self`.
    ///
    /// # Cost
    /// The topology of the surface of the face across beside its loops.
    fn closing(
        &self,
        world: &World,
        index: &BTreeMap<FaceId, usize>,
        ring: EdgeId,
        why: SkinError,
        also: &[FaceId],
    ) -> Option<Gaps> {
        let lanes = lanes_in(world.edge(ring), index);
        if lanes.len() != 2 {
            return None;
        }
        let mut gaps = self.clone();
        gaps.closed.insert(ring);
        for lane in lanes {
            let face = lane.face();
            if gaps.holds_face(face.id()) || also.contains(&face.id()) {
                continue;
            }
            if self.is_met_ring(world.edge(ring)) {
                return None;
            }
            let at = face
                .loops()
                .position(|l| l.id() == lane.r#loop().id())
                .expect("a lane lies on a loop of its face");
            if face.disc_loops().contains(&at) {
                // Covered: alone, or together with faces of its surface whose rings lie in the disc.
                gaps.covered.insert(ring, (face.id(), why));
                continue;
            }
            let bounded = face
                .loops()
                .any(|l| !l.lanes().all(|other| gaps.closes(other.edge().id())));
            if bounded {
                // Open: the face closes the ring only together with faces of its surface that close others.
                gaps.open.insert(ring, (face.id(), why));
                continue;
            }
            gaps = gaps.with(world, index, face.id(), why, also)?;
        }
        Some(gaps)
    }

    /// The gaps with the band `band` parted: its faces across do not meet where it was, so its two rings are no
    /// longer drawn into one, and each closes on the face across it instead ([`Gaps::closing`]), shown by what showed
    /// the band. None where `band` is no band of `self`, or a ring cannot close ([`Gaps::closing`]).
    ///
    /// # Cost
    /// O(faces of two edges), and that of [`Gaps::closing`] per ring.
    pub(super) fn parted(&self, world: &World, index: &BTreeMap<FaceId, usize>, band: FaceId) -> Option<Gaps> {
        let (&kept, &(drawn, _)) = self.pairs.iter().find(|(_, (_, face))| *face == band)?;
        let why = self.why(band)?;
        let mut gaps = self.clone();
        gaps.pairs.remove(&kept);
        gaps.ringed.insert(band);
        gaps.closing(world, index, kept, why, &[])?
            .closing(world, index, drawn, why, &[])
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

    /// The failure that showed the gap whose node `node` names: that of its face of the lowest ID; for a node of no
    /// face that vanishes, that of its collapsed edge of the lowest ID. None for a vertex of no gap.
    ///
    /// # Cost
    /// O(lanes of the faces that vanish + collapsed edges).
    pub(super) fn cause(&self, world: &World, node: VertexId) -> Option<SkinError> {
        let of_a_face = self.faces_at(world, node).next().map(|face| (face, self.faces[&face]));
        let of_an_edge = || {
            self.collapsed.iter().find(|&(edge, _)| {
                world
                    .edge(*edge)
                    .vertices()
                    .any(|vertex| self.node_of(vertex.id()) == node)
            })
        };
        of_a_face
            .map(|(_, why)| why)
            .or_else(|| of_an_edge().map(|(_, why)| *why))
    }

    /// The faces that vanish into the node `node` names: those with a vertex drawn into it, in the order of their IDs.
    ///
    /// # Cost
    /// O(lanes of the faces that vanish), lazily.
    pub(super) fn faces_at<'a>(&'a self, world: &'a World, node: VertexId) -> impl Iterator<Item = FaceId> + 'a {
        self.faces.keys().copied().filter(move |&face| {
            world
                .face(face)
                .lanes()
                .filter_map(|lane| lane.end_vertex())
                .any(|vertex| self.node_of(vertex.id()) == node)
        })
    }

    /// The node of the loop `lanes` of a face of the skin all of whose lanes lie on edges of the gaps: that of a vertex
    /// of its edges, or for a loop of rings that of a vertex of a face that vanishes across one of them. None where
    /// none has a vertex.
    ///
    /// # Cost
    /// O(lanes of the loop + lanes of the faces across its rings).
    pub(super) fn node_of_loop(&self, lanes: &[LaneRef<'_>]) -> Option<VertexId> {
        let vertex = lanes
            .iter()
            .flat_map(|lane| lane.edge().vertices())
            .chain(lanes.iter().flat_map(|lane| {
                lane.edge()
                    .lanes()
                    .filter(|across| self.holds_face(across.face().id()))
                    .flat_map(|across| across.face().lanes().flat_map(|of| of.edge().vertices()))
            }))
            .next()?;
        Some(self.node_of(vertex.id()))
    }

    /// The failure of the first gap, for a plan that fails at no node: none without a gap.
    pub(super) fn first_cause(&self) -> Option<SkinError> {
        self.faces.values().next().copied()
    }
}

impl Gaps {
    /// The one lane of the loop `lanes` where it is one ring: one lane on an edge without vertices around the gaps
    /// ([`Gaps::ends`]); none otherwise.
    fn ring_of<'w>(&self, lanes: &[LaneRef<'w>]) -> Option<LaneRef<'w>> {
        match lanes {
            [lane] if matches!(self.ends(lane.edge()), [None, None]) => Some(*lane),
            _ => None,
        }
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

/// Whether `face` keeps no region in the plan: no point at which two of its new edges cross lies on its side of all the
/// others. Every region the edges bound has such points as its corners:
///
/// | The point | Where it is |
/// |---|---|
/// | the corner of two neighbours | the point at which the first of them ends in the plan (`vertices`, by their nodes) |
/// | the crossing of any two edges ([`SideLane::crossings`]) | e.g. of an arc and its chord, whose short neighbours have collapsed at both ends: they cross twice and bound what is left between them alone |
///
/// An edge is the new curve of a lane in the sense of the lane (`edges`, with the edges of `gaps` left out), as far as
/// it is known, and the side of the face is the left of it seen along the normal of the face on its offset (`offset`):
/// the face lies left of its lanes. A point on an edge within the tolerances of both lies on no side of it.
///
/// Where every edge has moved past the corner opposite to it, the loop still closes, each of its edges running
/// backwards, but it bounds what lies beyond the neighbours of the face (a face shrunk through a point, a band whose
/// sides have passed each other).
///
/// False where the face is not judged so: it has several loops or not [`JUDGED_EDGES_MIN`] to
/// [`JUDGED_EDGES_MAX`] edges, a new edge, an end of one or its curve on the offset is missing, or two of its new
/// edges cannot be intersected.
///
/// # Cost
/// Per point and other edge a projection onto the new curve of the edge and a normal of the offset; where no corner
/// lies on its side of the others, an intersection of two curves per pair of edges.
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
    // Per lane its new edge as far as its curve is known.
    let mut sides: Vec<SideLane<'_>> = Vec::with_capacity(lanes.len());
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
        let range = plan.span.unwrap_or_else(|| {
            let [a, b] = plan.at;
            match compare_parameters(a, b) {
                Comparison::Less | Comparison::Within => (a, b),
                Comparison::Greater => (b, a),
            }
        });
        sides.push(SideLane {
            curve: &plan.curve,
            pcurve,
            range,
            along: new_direction(*lane, key.0, plan) == Direction::Along,
            tol: plan.tol,
        });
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
    let count = sides.len();
    // Whether a point, of the tolerance `tol`, lies left of every lane but the two it lies on.
    let on_its_side = |point: Vec3, tol: f64, on: [usize; 2]| {
        (0..count).filter(|j| !on.contains(j)).all(|j| {
            let side = &sides[j];
            let t = side.curve.project(point, side.range.0, side.range.1).0;
            let normal = offset.normal(side.pcurve.eval(t));
            let ahead = side.curve.derivatives(t, 1).at(1) * if side.along { 1.0 } else { -1.0 };
            let Some(left) = normal.cross(ahead).normalized() else {
                return false;
            };
            match classify((point - side.curve.eval(t)).dot(left), side.tol + tol) {
                Comparison::Greater => true,
                Comparison::Less | Comparison::Within => false,
            }
        })
    };
    if (0..count).any(|i| on_its_side(corners[i].0, corners[i].1, [i, (i + 1) % count])) {
        return false;
    }
    (0..count).all(|i| {
        (i + 1..count).all(|j| {
            sides[i].crossings(&sides[j], &offset.surface).is_some_and(|points| {
                let tol = sides[i].tol + sides[j].tol;
                !points.into_iter().any(|point| on_its_side(point, tol, [i, j]))
            })
        })
    })
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;
    use pm_topology::{EdgeRef, World};

    use pm_face_algorithms::prelude::*;
    use pm_geometry::Surface;

    use super::*;
    use crate::BoolOp;
    use crate::blend_tests::chamfered_hole;
    use crate::boolean_tests::{ball, block, column};
    use crate::prelude::*;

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
            .with(&world, &index, top, why, &[])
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
        assert!(gaps.with(&world, &index, top, why, &[]).is_none());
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
            .with(&world, &index, top, SkinError::SurfaceEnds(top), &[])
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
            .with(&world, &index, top, SkinError::SurfaceEnds(top), &[])
            .and_then(|gaps| gaps.with(&world, &index, beside, SkinError::SurfaceEnds(beside), &[]))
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
        let gaps = none
            .with(&world, &index, band, why, &[])
            .expect("a band between two rings");
        assert!(gaps.holds_face(band));
        assert!(!gaps.holds_edge(low) && !gaps.holds_edge(high));
        assert_eq!((gaps.kept_of(high), gaps.kept_of(low)), (low, low));
        assert_eq!((gaps.drawn_into(low), gaps.drawn_into(high)), (Some(high), None));
        assert_eq!((gaps.drawn_cause(low), gaps.drawn_cause(high)), (Some(why), None));
        assert_eq!(gaps.first_cause(), Some(why));
        // The band vanishes once.
        assert!(gaps.with(&world, &index, band, why, &[]).is_none());
        let top = world
            .edge(low)
            .faces()
            .chain(world.edge(high).faces())
            .find(|face| face.id() != band && face.loops().count() == 2)
            .expect("the top, of its outer loop and the ring");
        // A face across the band does not vanish beside it, whatever its shape: the top, an annulus one of whose
        // edges is a ring of the band, and the wall of the hole, whose rings are that of the band and the one at the
        // bottom. The rings of the band stay, each with a face of the skin across it.
        let wall = world
            .edge(low)
            .faces()
            .chain(world.edge(high).faces())
            .find(|face| face.id() != band && face.id() != top.id())
            .expect("the wall of the hole");
        assert!(gaps.with(&world, &index, top.id(), why, &[]).is_none());
        assert!(gaps.with(&world, &index, wall.id(), why, &[]).is_none());
        // Nor the band beside a face across it that vanished before it.
        for first in [top.id(), wall.id()] {
            let before = none.with(&world, &index, first, why, &[]).expect("a gap alone");
            assert!(before.with(&world, &index, band, why, &[]).is_none());
        }
        // The top, of its outer loop of four edges and the ring, is no band but an annulus: every edge of both loops
        // goes, and the four corners are one node.
        let annulus = none
            .with(&world, &index, top.id(), why, &[])
            .expect("a face of two loops, not both rings");
        assert!(annulus.holds_face(top.id()));
        assert!(top.lanes().all(|lane| annulus.holds_edge(lane.edge().id())));
        let corners: Vec<VertexId> = top
            .lanes()
            .filter_map(|lane| lane.end_vertex())
            .map(|v| v.id())
            .collect();
        assert_eq!(corners.len(), 4);
        assert!(
            corners
                .iter()
                .all(|&corner| annulus.node_of(corner) == annulus.node_of(corners[0]))
        );
        assert_eq!(
            annulus
                .faces_at(&world, annulus.node_of(corners[0]))
                .collect::<Vec<_>>(),
            vec![top.id()]
        );
    }

    #[test]
    fn a_ring_of_two_bands_whose_rings_have_no_corners_is_drawn_together_as_a_band() {
        // The column of radius 10 and height 20 whose rim is split at x = ±10 by two vertices that carry no shape, the
        // rim rounded by 1.5: two bands, each with an edge across them at either vertex. Both vanish: one node, around
        // which the side and the end each have a loop wholly on the gap.
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
        let rim = crate::blend_tests::ring_at(&world, body, 20.0);
        for (x, t) in [(10.0, 0.0), (-10.0, std::f64::consts::PI)] {
            let vertex = world.add_vertex(Vec3::new(x, 0.0, 20.0), None, None);
            world.split_edge(rim, t, vertex);
        }
        let arcs: Vec<EdgeId> = world
            .body(body)
            .edges()
            .filter(|e| !e.is_ring())
            .map(|e| e.id())
            .collect();
        let bands = crate::blend_tests::fillet(&mut world, body, &[(arcs, 1.5)])
            .expect("the round of the rim")
            .faces;
        assert_eq!(bands.len(), 2);
        let index = index_of(&world, body);
        let why = SkinError::Unclosed(bands[0]);
        let gaps = bands
            .iter()
            .try_fold(Gaps::default(), |gaps, &band| gaps.with(&world, &index, band, why, &[]))
            .expect("two disks");
        let corner = world
            .face(bands[0])
            .lanes()
            .find_map(|lane| lane.end_vertex())
            .expect("a corner")
            .id();
        let node = gaps.node_of(corner);
        assert_eq!(gaps.faces_at(&world, node).collect::<Vec<_>>(), {
            let mut sorted = bands.clone();
            sorted.sort();
            sorted
        });
        // The loops across: the ring of the side and that of the end, each two edges of the gap.
        let across = gaps.inner_loops(&world, &index, node);
        let mut faces: Vec<Surface> = across.iter().map(|lanes| lanes[0].face().surface().clone()).collect();
        faces.sort_by_key(|surface| matches!(surface, Surface::Plane(_)));
        assert!(
            matches!(faces[..], [Surface::Cylinder(_), Surface::Plane(_)]),
            "{faces:?}"
        );
        assert!(across.iter().all(|lanes| lanes.len() == 2));
        assert_eq!(across.len(), 2);
        assert!(across.iter().all(|lanes| gaps.node_of_loop(lanes) == Some(node)));
        // Drawn together as a band: the edge of the lowest ID of each ring stays, the one of the lower ID takes the
        // other in, and its vertices are gone, so that it is a ring.
        let banded = gaps.banded(&world, &index, node).expect("the band between two rings");
        let lowest = |lanes: &[LaneRef<'_>]| lanes.iter().map(|lane| lane.edge().id()).min().expect("a lane");
        let (a, b) = (lowest(&across[0]), lowest(&across[1]));
        let (kept, drawn) = (a.min(b), a.max(b));
        assert_eq!((banded.drawn_into(kept), banded.kept_of(drawn)), (Some(drawn), kept));
        assert!(!banded.holds_edge(kept) && !banded.holds_edge(drawn));
        assert!(matches!(banded.ends(world.edge(kept)), [None, None]));
        assert!(banded.rings_anew(world.edge(kept)) && banded.rings_anew(world.edge(drawn)));
        assert!(!gaps.rings_anew(world.edge(kept)));
        assert_eq!(banded.band_of(&world, kept), banded.faces_at(&world, node).next());
        assert!(across.iter().flatten().all(|lane| {
            let edge = lane.edge().id();
            edge == kept || edge == drawn || banded.holds_edge(edge)
        }));
        // Without the faces of the skin around it, no loop lies across the node: no band.
        assert!(gaps.banded(&world, &BTreeMap::new(), node).is_none());
    }

    /// All faces of `body` as the faces of a skin, by their IDs.
    fn index_of(world: &World, body: pm_topology::BodyId) -> BTreeMap<FaceId, usize> {
        world.body(body).faces().enumerate().map(|(k, f)| (f.id(), k)).collect()
    }

    /// The face of `body` on a surface `kind` tells.
    fn face_on(world: &World, body: pm_topology::BodyId, kind: impl Fn(&Surface) -> bool) -> FaceId {
        world
            .body(body)
            .faces()
            .find(|f| kind(f.surface()))
            .expect("a face on such a surface")
            .id()
    }

    #[test]
    fn a_face_of_one_ring_closes_it_on_the_face_across_which_covers_the_disc() {
        // The ball of radius 3 about the middle of the top of the cube of edge 10: its sphere is one loop, the ring on
        // the top. Vanished, it closes the ring on the top, which lies outside the ring and covers its disc.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let bump = ball(&mut world, 2, Vec3::new(5.0, 5.0, 10.0), 3.0);
        world
            .boolean(body, &[bump], BoolOp::Unite)
            .expect("the ball on the cube");
        let index = index_of(&world, body);
        let sphere = face_on(&world, body, |s| matches!(s, Surface::Sphere(_)));
        let lanes: Vec<LaneRef<'_>> = world.face(sphere).lanes().collect();
        let [lane] = lanes[..] else {
            panic!("one ring, got {} lanes", lanes.len());
        };
        let ring = lane.edge().id();
        assert!(lane.edge().start().is_none(), "a ring without vertices");
        let top = lane
            .edge()
            .faces()
            .map(|f| f.id())
            .find(|&f| f != sphere)
            .expect("the top");
        let none = Gaps::default();
        assert!(!none.closes(ring) && !none.holds_edge(ring));
        let why = SkinError::SurfaceEnds(sphere);
        let gaps = none.with(&world, &index, sphere, why, &[]).expect("a face of one ring");
        assert!(gaps.holds_face(sphere) && !gaps.holds_face(top));
        assert!(gaps.closes(ring) && gaps.holds_edge(ring));
        assert_eq!((gaps.band_of(&world, ring), gaps.drawn_into(ring)), (None, None));
        assert_eq!((gaps.why(sphere), gaps.why(top)), (Some(why), None));
        assert_eq!(gaps.first_cause(), Some(why));
    }

    #[test]
    fn two_rings_with_one_face_across_both_close_on_it() {
        // The ball of radius 10 with a hole of radius 3 through its centre: the wall is a band between two rings, both
        // on the sphere. Vanished, both rings close on the sphere, which reaches beyond its loops and covers both
        // discs; nothing is drawn together.
        let mut world = World::new();
        let body = ball(&mut world, 1, Vec3::ZERO, 10.0);
        let tool = column(&mut world, 2, 0.0, 0.0, 3.0, -20.0, 40.0);
        world.boolean(body, &[tool], BoolOp::Subtract).expect("a hole");
        let index = index_of(&world, body);
        let wall = face_on(&world, body, |s| matches!(s, Surface::Cylinder(_)));
        let sphere = face_on(&world, body, |s| matches!(s, Surface::Sphere(_)));
        let rings: Vec<EdgeId> = world.face(wall).lanes().map(|lane| lane.edge().id()).collect();
        assert_eq!(rings.len(), 2);
        let gaps = Gaps::default()
            .with(&world, &index, wall, SkinError::SurfaceEnds(wall), &[])
            .expect("a band with one face across");
        assert!(gaps.holds_face(wall) && !gaps.holds_face(sphere));
        assert!(
            rings
                .iter()
                .all(|&ring| gaps.closes(ring) && gaps.drawn_into(ring).is_none())
        );
    }

    #[test]
    fn a_band_parted_closes_its_rings_and_a_face_inside_its_ring_on_a_plane_goes_in_turn() {
        // The column of radius 5 and height 10: the side is a band between the rims of the start and the end, two
        // different faces. As a gap it draws its rims into one; parted, each rim closes on its disc, which lies inside
        // its ring on a plane, the rest of which is no disc: the start and the end vanish in turn, and nothing is left.
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
        let index = index_of(&world, body);
        let side = face_on(&world, body, |s| matches!(s, Surface::Cylinder(_)));
        let ends: Vec<FaceId> = world
            .body(body)
            .faces()
            .map(|f| f.id())
            .filter(|&f| f != side)
            .collect();
        let rims: Vec<EdgeId> = world.face(side).lanes().map(|lane| lane.edge().id()).collect();
        let [low, high] = [rims[0].min(rims[1]), rims[0].max(rims[1])];
        let why = SkinError::LoopsPass(side);
        let gaps = Gaps::default().with(&world, &index, side, why, &[]).expect("a band");
        assert_eq!(gaps.band_of(&world, low), Some(side));
        assert_eq!(gaps.band_of(&world, high), None, "asked by the ring that stays");
        assert_eq!(gaps.drawn_into(low), Some(high));
        assert!(ends.iter().all(|&end| !gaps.holds_face(end)));
        let parted = gaps.parted(&world, &index, side).expect("the rims close");
        assert!(
            rims.iter()
                .all(|&rim| parted.closes(rim) && parted.drawn_into(rim).is_none())
        );
        assert!(
            ends.iter().all(|&end| parted.why(end) == Some(why)),
            "the ends go in turn"
        );
        assert!(parted.holds_face(side));
        // A face that is no band does not part.
        assert!(gaps.parted(&world, &index, ends[0]).is_none());
    }

    #[test]
    fn a_ring_that_closes_on_a_face_bounded_on_one_side_only_leaves_the_gap_open() {
        // The column of radius 5 from z = 0 to 20 with the ball of radius 8 about its top: the sphere is one ring on
        // the side, which winds around it, and the top lies inside the ball. Closed on the side, the ring leaves the
        // side bounded by the rim of its start alone, running on without end: the ring is left open, and no other ring
        // closes with it: the gap is not closed.
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 20.0);
        let cap = ball(&mut world, 2, Vec3::new(0.0, 0.0, 20.0), 8.0);
        world
            .boolean(body, &[cap], BoolOp::Unite)
            .expect("the ball on the column");
        let index = index_of(&world, body);
        let sphere = face_on(&world, body, |s| matches!(s, Surface::Sphere(_)));
        let side = face_on(&world, body, |s| matches!(s, Surface::Cylinder(_)));
        assert_eq!(world.face(sphere).lanes().count(), 1, "one ring");
        let why = SkinError::SurfaceEnds(sphere);
        let gaps = Gaps::default()
            .with(&world, &index, sphere, why, &[])
            .expect("the ring closes");
        assert_eq!(gaps.ring_cause(side), Some(why));
        assert_eq!(gaps.closed_together(&world).err(), Some(why));
    }

    #[test]
    fn rings_lost_on_faces_of_one_surface_close_together_over_the_band_they_bound() {
        // The column of radius 5 from z = 0 to 20 through the slab 10 < z < 12 of the block 40 × 40: the side is two
        // faces on one cylinder, above and below the slab, each with a ring on the slab. The caps of the column on the
        // top and the bottom of the slab, as faces of their own, each one ring on a piece of the side, which lies
        // beyond its ring away from the other: deleted together, the two pieces become one face over the band of the
        // cylinder between the rings. Against the general case, the whole column.
        let mut world = World::new();
        let body = block(
            &mut world,
            1,
            Vec3::new(-20.0, -20.0, 10.0),
            Vec3::new(20.0, 20.0, 12.0),
        );
        let tool = column(&mut world, 2, 0.0, 0.0, 5.0, 0.0, 20.0);
        let united = world
            .boolean(body, &[tool], BoolOp::Unite)
            .expect("the column through the slab")
            .bodies[0];
        // The stubs closed by caps: the column less the slab around it, as one body of two shells.
        let plate = block(
            &mut world,
            3,
            Vec3::new(-20.0, -20.0, 10.0),
            Vec3::new(20.0, 20.0, 12.0),
        );
        let stubs = world
            .boolean(united, &[plate], BoolOp::Subtract)
            .expect("the stubs")
            .bodies;
        let [low, high] = stubs[..] else {
            panic!("two stubs, got {stubs:?}");
        };
        // The two stubs as one body: the caps on the slab are the gaps.
        let shells: Vec<_> = world.body(high).shells().map(|s| s.id()).collect();
        for shell in shells {
            world.move_shell(shell, low);
        }
        world.remove_body(high);
        let index = index_of(&world, low);
        let caps: Vec<FaceId> = world
            .body(low)
            .faces()
            .filter(|f| {
                let z = f.point(f.inner_point()).z;
                matches!(f.surface(), Surface::Plane(_)) && ((z - 10.0).abs() < 1e-9 || (z - 12.0).abs() < 1e-9)
            })
            .map(|f| f.id())
            .collect();
        assert_eq!(caps.len(), 2, "the two caps on the slab");
        let sides: Vec<FaceId> = world
            .body(low)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .map(|f| f.id())
            .collect();
        assert_eq!(sides.len(), 2);
        let mut gaps = Gaps::default();
        for &cap in &caps {
            gaps = gaps
                .with(&world, &index, cap, SkinError::Unclosed(cap), &[])
                .expect("a face of one ring");
        }
        let together = gaps
            .closed_together(&world)
            .expect("the rings bound the band of the cylinder");
        let keeper = *sides.iter().min().expect("two sides");
        assert!(sides.iter().all(|&side| together.merged_into(side) == Some(keeper)));
    }

    #[test]
    fn rings_lost_on_two_caps_of_one_sphere_close_together_over_the_rest_of_it() {
        // The ball of radius 10 less the slab −2 < z < 2: two caps of one sphere, each closed by a disc, as one body.
        // The discs vanish; each ring closes on its cap, whose side away from it is the rest of the sphere, a disc
        // that holds the other cap: the two caps are one face, the whole sphere.
        let mut world = World::new();
        let sphere = ball(&mut world, 1, Vec3::ZERO, 10.0);
        let slab = block(&mut world, 2, Vec3::new(-20.0, -20.0, -2.0), Vec3::new(20.0, 20.0, 2.0));
        let parts = world
            .boolean(sphere, &[slab], BoolOp::Subtract)
            .expect("the two caps")
            .bodies;
        let [low, high] = parts[..] else {
            panic!("two caps, got {parts:?}");
        };
        let shells: Vec<_> = world.body(high).shells().map(|s| s.id()).collect();
        for shell in shells {
            world.move_shell(shell, low);
        }
        world.remove_body(high);
        let index = index_of(&world, low);
        let on = |sphere: bool| -> Vec<FaceId> {
            world
                .body(low)
                .faces()
                .filter(|f| matches!(f.surface(), Surface::Sphere(_)) == sphere)
                .map(|f| f.id())
                .collect()
        };
        let (caps, discs) = (on(true), on(false));
        assert_eq!((caps.len(), discs.len()), (2, 2));
        let mut gaps = Gaps::default();
        for &disc in &discs {
            gaps = gaps
                .with(&world, &index, disc, SkinError::Unclosed(disc), &[])
                .expect("a face of one ring");
        }
        assert!(caps.iter().all(|&cap| gaps.ring_cause(cap).is_some()));
        let together = gaps
            .closed_together(&world)
            .expect("the rings bound the rest of the sphere");
        let keeper = *caps.iter().min().expect("two caps");
        assert!(caps.iter().all(|&cap| together.merged_into(cap) == Some(keeper)));
        // One disc alone: its ring closes on its cap alone, which covers the rest of the sphere.
        let alone = Gaps::default()
            .with(&world, &index, discs[0], SkinError::Unclosed(discs[0]), &[])
            .expect("a face of one ring")
            .closed_together(&world)
            .expect("the cap covers the disc");
        assert!(caps.iter().all(|&cap| alone.merged_into(cap).is_none()));
    }

    #[test]
    fn rings_whose_discs_lie_apart_close_each_alone() {
        // The block 40 × 40 × 10 with two columns of radius 3 standing on its top, each closed off by a disc of its
        // own on the top: the discs are faces of one plane, each inside its ring. Vanished, each ring closes on the
        // top, which lies outside both and covers both discs: one face, with no other made one with it.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 10.0));
        let first = column(&mut world, 2, -8.0, 0.0, 3.0, 10.0, 5.0);
        let second = column(&mut world, 3, 8.0, 0.0, 3.0, 10.0, 5.0);
        let united = world
            .boolean(body, &[first, second], BoolOp::Unite)
            .expect("the two columns on the block")
            .bodies[0];
        let index = index_of(&world, united);
        let sides: Vec<FaceId> = world
            .body(united)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .map(|f| f.id())
            .collect();
        assert_eq!(sides.len(), 2);
        let top = world
            .body(united)
            .faces()
            .find(|f| f.loops().count() == 3)
            .expect("the top with the feet of both columns")
            .id();
        let mut gaps = Gaps::default();
        for &side in &sides {
            let why = SkinError::SurfaceEnds(side);
            gaps = gaps
                .with(&world, &index, side, why, &[])
                .expect("a band")
                .parted(&world, &index, side)
                .expect("its rings close");
        }
        assert!(gaps.ring_cause(top).is_some());
        let together = gaps.closed_together(&world).expect("each ring closes alone");
        assert_eq!(together.merged_into(top), None);
        assert_eq!(
            gaps.pieces(&world, &[top]).count(),
            0,
            "no other face on a cylinder of a side"
        );
    }

    #[test]
    fn a_face_that_vanishes_beside_a_piece_of_its_surface_is_a_piece() {
        // The column of radius 5 from z = 0 to 20 through the slab 10 < z < 12 of the block 40 × 40: the side is two
        // faces on one cylinder. The lower one vanishes as a band parted; the upper one, which stays, lies on its
        // surface facing the same side: the lower is a piece, with what showed it. Asked with the faces that stay
        // without the upper one, it is none.
        let mut world = World::new();
        let body = block(
            &mut world,
            1,
            Vec3::new(-20.0, -20.0, 10.0),
            Vec3::new(20.0, 20.0, 12.0),
        );
        let tool = column(&mut world, 2, 0.0, 0.0, 5.0, 0.0, 20.0);
        let united = world
            .boolean(body, &[tool], BoolOp::Unite)
            .expect("the column through the slab")
            .bodies[0];
        let index = index_of(&world, united);
        let sides: Vec<FaceId> = world
            .body(united)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .map(|f| f.id())
            .collect();
        let [gone, stays] = sides[..] else {
            panic!("two pieces of the side, got {sides:?}");
        };
        let why = SkinError::LoopsPass(gone);
        let gaps = Gaps::default()
            .with(&world, &index, gone, why, &[])
            .expect("a band")
            .parted(&world, &index, gone)
            .expect("its rings close");
        let kept: Vec<FaceId> = index.keys().copied().filter(|&face| !gaps.holds_face(face)).collect();
        assert!(kept.contains(&stays));
        assert_eq!(gaps.pieces(&world, &kept).collect::<Vec<_>>(), vec![(gone, stays, why)]);
        let without: Vec<FaceId> = kept.iter().copied().filter(|&face| face != stays).collect();
        assert_eq!(gaps.pieces(&world, &without).count(), 0);
        // A band that draws its rings into one closed no ring: no piece.
        let drawn = Gaps::default().with(&world, &index, gone, why, &[]).expect("a band");
        assert_eq!(drawn.pieces(&world, &kept).count(), 0);
    }

    #[test]
    fn a_face_without_loops_vanishes_and_draws_nothing_together() {
        let mut world = World::new();
        let body = ball(&mut world, 1, Vec3::ZERO, 10.0);
        let index = index_of(&world, body);
        let sphere = face_on(&world, body, |s| matches!(s, Surface::Sphere(_)));
        let why = SkinError::SurfaceEnds(sphere);
        let gaps = Gaps::default()
            .with(&world, &index, sphere, why, &[])
            .expect("a face without loops");
        assert!(gaps.holds_face(sphere));
        assert_eq!(gaps.first_cause(), Some(why));
        assert!(gaps.node.is_empty() && gaps.edges.is_empty() && gaps.closed.is_empty());
    }

    #[test]
    fn a_face_at_the_boundary_of_the_skin_is_no_gap() {
        // Without the faces beside it among the faces of the skin, an edge of the top has no second face there.
        let (world, _, top) = cube();
        let alone: BTreeMap<FaceId, usize> = [(top, 0)].into_iter().collect();
        assert!(
            Gaps::default()
                .with(&world, &alone, top, SkinError::SurfaceEnds(top), &[])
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
            let gaps = Gaps::default().with(&world, &index, sphere, why, &[]).expect("a lens");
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

    #[test]
    fn an_edge_that_collapsed_between_two_corners_is_drawn_to_a_point_with_what_showed_it() {
        let (world, _, sphere) = ball_beside_a_wide_column("y");
        let none = Gaps::default();
        let between_corners = world
            .face(sphere)
            .lanes()
            .map(|lane| lane.edge())
            .find(|edge| edge.vertices().all(|v| !v.carries_no_shape()))
            .expect("the edge between the sphere and the side of the column");
        let why = SkinError::Collapses(between_corners.id());
        let gaps = none
            .with_collapsed(&world, between_corners.id(), why)
            .expect("an edge between two corners");
        // The edge goes, its vertices are one node, and a failure at that node is the collapse; no face vanishes.
        assert!(gaps.holds_edge(between_corners.id()) && gaps.first_cause().is_none());
        let [a, b] = [between_corners.start(), between_corners.end()].map(|v| v.expect("two vertices").id());
        assert_eq!(gaps.node_of(a), gaps.node_of(b));
        assert_eq!(gaps.cause(&world, gaps.node_of(a)), Some(why));
        // Any other vertex is the node of no gap.
        let apart = world
            .face(sphere)
            .lanes()
            .filter_map(|lane| lane.end_vertex())
            .map(|vertex| vertex.id())
            .find(|&vertex| gaps.node_of(vertex) != gaps.node_of(a))
            .expect("a vertex of another edge");
        assert_eq!(gaps.cause(&world, apart), None);
        // The gap takes the two vertices of the edge from their places, and no other; a vertex that met another is
        // taken as well.
        assert!(gaps.takes(a) && gaps.takes(b) && !gaps.takes(apart) && !none.takes(a));
        assert!(none.with_met(apart, a).takes(apart));
        // It goes once, and an edge without two different vertices has no ends to pass each other.
        assert!(gaps.with_collapsed(&world, between_corners.id(), why).is_none());
        let ring = world
            .body(world.face(sphere).body().id())
            .edges()
            .find(|edge| edge.start().is_none())
            .expect("the ring at the end of the column");
        assert!(none.with_collapsed(&world, ring.id(), why).is_none());
    }
}
