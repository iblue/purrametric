//! Which lanes a new edge of a skin has and where they end. Around the gaps of a skin ([`super::gap`]) the new edge of
//! a lane may be that of another edge, drawn into it or taken the place of; every question for the lanes of a new edge,
//! for the end at which a lane meets a vertex, and for the corners of the faces at a node is answered here.

use std::collections::{BTreeMap, BTreeSet};

use pm_geometry::PCurveEval;
use pm_numerics::Vec2;
use pm_topology::{Direction, EdgeId, EdgeRef, FaceId, LaneRef, LoopId, VertexId, VertexRef, World};

use super::gap::{Gaps, Node};
use super::plan::Image;

/// The lanes of `edge` in the faces of the plan, in the order of the lanes of the edge.
pub(super) fn lanes_in<'w>(edge: EdgeRef<'w>, faces: &BTreeMap<FaceId, usize>) -> Vec<LaneRef<'w>> {
    edge.lanes()
        .filter(|lane| faces.contains_key(&lane.face().id()))
        .collect()
}

/// The lanes of the new edge `edge` in the faces of the plan around `gaps`: those of `edge` ([`lanes_in`]), and for the
/// edge of the lower ID of a face of two edges that vanishes, after them those of the edge drawn into it
/// ([`Gaps::drawn_into`]).
pub(super) fn lanes_around<'w>(
    world: &'w World,
    edge: EdgeRef<'w>,
    faces: &BTreeMap<FaceId, usize>,
    gaps: &Gaps,
) -> Vec<LaneRef<'w>> {
    let mut lanes = lanes_in(edge, faces);
    if let Some(drawn) = gaps.drawn_into(edge.id()) {
        lanes.extend(lanes_in(world.edge(drawn), faces));
    }
    lanes
}

/// The other lane of the new edge of `lane` in the faces of the skin (`index` by their IDs) around `gaps`
/// ([`lanes_of_new_edge`]): the lane of the face beyond the edge, which lies on the edge of `lane` or, where a face of
/// two edges vanished between them, on the other edge of that face.
///
/// # Preconditions
/// The new edge has two lanes in the faces of the skin.
pub(super) fn lane_beyond<'w>(lane: LaneRef<'w>, index: &BTreeMap<FaceId, usize>, gaps: &Gaps) -> LaneRef<'w> {
    lanes_of_new_edge(lane.edge(), index, gaps)
        .into_iter()
        .find(|other| other.id() != lane.id())
        .expect("an edge between two faces of the skin has a lane in each")
}

/// The ends at `node` of the new edges between the two faces `faces` of the skin around `gaps`: per end the lane of
/// the new edge in the first of the two and the end of the edge of that lane there (0 its start, 1 its end). Empty
/// where they share no edge there; the edges of `gaps` are none, and an edge drawn into another is that one.
pub(super) fn ends_between<'w>(
    node: &Node<'w>,
    faces: [FaceId; 2],
    index: &BTreeMap<FaceId, usize>,
    gaps: &Gaps,
) -> Vec<(LaneRef<'w>, usize)> {
    let mut found = Vec::new();
    let mut seen = BTreeSet::new();
    for vertex in node.vertices() {
        for edge in vertex.edges() {
            let kept = gaps.kept_of(edge.id());
            if gaps.holds_edge(edge.id()) || !seen.insert(kept) {
                continue;
            }
            let lanes = lanes_of_new_edge(edge, index, gaps);
            let Some(lane) = lanes.iter().find(|lane| lane.face().id() == faces[0]) else {
                continue;
            };
            if !lanes.iter().any(|lane| lane.face().id() == faces[1]) {
                continue;
            }
            let own = lane.edge();
            for (end, at) in [own.start(), own.end()].into_iter().enumerate() {
                if at.is_some_and(|at| node.holds(at.id())) {
                    found.push((*lane, end));
                }
            }
        }
    }
    found
}

/// A corner of a face of the skin at a vertex: two lanes of one of its loops, one ending at the vertex and the next
/// starting there.
#[derive(Clone, Copy)]
pub(super) struct Corner<'w> {
    pub(super) face: FaceId,
    pub(super) into: LaneRef<'w>,
    pub(super) out: LaneRef<'w>,
}

impl Corner<'_> {
    /// The parameters of the vertex on the face, at the end of the lane that arrives.
    pub(super) fn place(&self) -> Vec2 {
        place_of(self.into, true)
    }

    /// The image ends joined by the corner, in the order the lanes run through it.
    pub(super) fn ends(&self, steps: &BTreeSet<EdgeId>, gaps: &Gaps) -> [(Image, usize); 2] {
        [
            lane_end(self.into, true, steps, gaps),
            lane_end(self.out, false, steps, gaps),
        ]
    }
}

/// The corners of the faces of the skin (`index` by their IDs) at `node`, in the order of its vertices, their faces
/// and the loops of those. The lanes of the edges of `gaps` are left out of their loops: a corner across a gap runs
/// from the lane before it to the lane after it.
pub(super) fn corners_at<'w>(node: &Node<'w>, index: &BTreeMap<FaceId, usize>, gaps: &Gaps) -> Vec<Corner<'w>> {
    let here = |v: Option<VertexRef<'_>>| v.is_some_and(|v| node.holds(v.id()));
    let mut corners: Vec<Corner<'w>> = Vec::new();
    for vertex in node.vertices() {
        for face in vertex.faces().filter(|f| index.contains_key(&f.id())) {
            for l in face.loops() {
                let lanes: Vec<LaneRef<'w>> = l.lanes().filter(|lane| !gaps.holds_edge(lane.edge().id())).collect();
                for k in 0..lanes.len() {
                    let (into, out) = (lanes[k], lanes[(k + 1) % lanes.len()]);
                    if here(into.end_vertex()) && !corners.iter().any(|c| c.into.id() == into.id()) {
                        corners.push(Corner {
                            face: face.id(),
                            into,
                            out,
                        });
                    }
                }
            }
        }
    }
    corners
}

/// A loop of a face of the skin all of whose lanes lie on edges of the gaps: the loop of the inner face of an annulus
/// at a node, which a loop of new edges between the points of the node replaces ([`super::split`]).
///
/// Invariant: at least one lane, all of one loop of `face`, in the order of the loop. Established by
/// [`inner_loops_at`].
#[derive(Clone)]
pub(super) struct Inner<'w> {
    pub(super) face: FaceId,
    pub(super) lanes: Vec<LaneRef<'w>>,
}

impl Inner<'_> {
    /// The loop.
    pub(super) fn id(&self) -> LoopId {
        self.lanes[0].r#loop().id()
    }
}

/// The inner loops at `node` ([`Inner`]) among the faces of the skin (`index` by their IDs), as the gaps give them
/// ([`Gaps::inner_loops`]).
///
/// # Cost
/// That of [`Gaps::inner_loops`].
pub(super) fn inner_loops_at<'w>(node: &Node<'w>, index: &BTreeMap<FaceId, usize>, gaps: &Gaps) -> Vec<Inner<'w>> {
    let world = node.vertices()[0].world();
    gaps.inner_loops(world, index, node.id())
        .into_iter()
        .map(|lanes| Inner {
            face: lanes[0].face().id(),
            lanes,
        })
        .collect()
}

/// The end of the edge of `lane` at the vertex the lane ends at (`entering`) or starts at: 0 its start, 1 its end. The
/// end of the old edge, where its old geometry is read.
pub(super) fn own_end(lane: LaneRef<'_>, entering: bool) -> usize {
    match (lane.direction(), entering) {
        (Direction::Along, true) | (Direction::Against, false) => 1,
        (Direction::Along, false) | (Direction::Against, true) => 0,
    }
}

/// The parameter of the edge of `lane` at the vertex the lane ends at (`entering`) or starts at.
pub(super) fn end_of(lane: LaneRef<'_>, entering: bool) -> f64 {
    let edge = lane.edge();
    [edge.t0(), edge.t1()][own_end(lane, entering)]
}

/// The parameters of the vertex `lane` ends at (`entering`) or starts at on the face of the lane, by the curve of the
/// lane in its parameter plane.
pub(super) fn place_of(lane: LaneRef<'_>, entering: bool) -> Vec2 {
    lane.pcurve().eval(end_of(lane, entering))
}

/// The end of the new edge of `lane` on the face of the lane at the vertex the lane ends at (`entering`) or starts at:
/// the image of the edge, and the end of the edge of that image there (0 its start, 1 its end). Around `gaps` the new
/// edge of a lane whose edge is drawn into another ([`Gaps::kept_of`]) is that of the other, which runs between the
/// same vertices; its end is the one at the vertex of the lane.
pub(super) fn lane_end(lane: LaneRef<'_>, entering: bool, steps: &BTreeSet<EdgeId>, gaps: &Gaps) -> (Image, usize) {
    image_key(lane, own_end(lane, entering), steps, gaps)
}

/// The image of the new edge of `lane` around `gaps` and the end of its edge at the end `end` of the edge of the lane
/// (0 its start, 1 its end), as [`lane_end`] gives it for the end a lane meets a vertex at.
pub(super) fn image_key(lane: LaneRef<'_>, end: usize, steps: &BTreeSet<EdgeId>, gaps: &Gaps) -> (Image, usize) {
    let own = lane.edge();
    let kept = gaps.kept_of(own.id());
    if kept == own.id() {
        return (Image::of_lane(lane, steps), end);
    }
    let vertex = [own.start(), own.end()][end].map(|v| v.id());
    let kept_end = usize::from(lane.edge().world().edge(kept).start().map(|v| v.id()) != vertex);
    (Image::Of(kept), kept_end)
}

/// The lanes in the faces of the skin (`index` by their IDs) of the new edge that `edge` becomes around `gaps`: those
/// of the edge it is drawn into, or of itself, with those of the edge drawn into that one ([`lanes_around`]).
pub(super) fn lanes_of_new_edge<'w>(
    edge: EdgeRef<'w>,
    index: &BTreeMap<FaceId, usize>,
    gaps: &Gaps,
) -> Vec<LaneRef<'w>> {
    let world = edge.world();
    lanes_around(world, world.edge(gaps.kept_of(edge.id())), index, gaps)
}

/// The parameter of the end of the edge of `lane` at `vertex`, one of its ends; for an edge that starts and ends there,
/// the end `own` the lane is known to meet it at.
pub(super) fn at_vertex_of(lane: LaneRef<'_>, vertex: VertexId, own: usize) -> f64 {
    let edge = lane.edge();
    let end = match (edge.start().map(|v| v.id()), edge.end().map(|v| v.id())) {
        (Some(start), Some(end)) if start == end => own,
        (Some(start), _) if start == vertex => 0,
        _ => 1,
    };
    [edge.t0(), edge.t1()][end]
}
