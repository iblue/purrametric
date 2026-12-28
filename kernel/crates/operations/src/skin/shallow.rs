//! The corners of a skin at a vertex at which faces meet that are all nearly tangent to each other
//! ([`shallow_corner`]). The offsets of such faces lie within the second order of each other around the images of the
//! vertex, so where three of them meet is as open as where two of them cross
//! ([`EdgeKind::Bisector`](super::kind::EdgeKind::Bisector)). The new edges are known there without the offsets, and
//! run across each other: the vertex is the point nearest all of them.

use pm_geometric_algorithms::{EdgeImage, PROJECTION_TARGET};
use pm_geometry::{CurveContinuation, PCurveEval, SurfaceEval};
use pm_numerics::{Box2, DisjointSets, larger_tolerance};
use pm_topology::{EdgeId, FaceId, LaneRef};
use std::collections::{BTreeMap, BTreeSet};

use super::EDGE_PLACES;
use super::beside::{KnownEdges, Reaching};
use super::corner::CornerPoint;
use super::gap::{Gaps, Node};
use super::kind::{EdgeKind, FACES_OF_A_JOIN, open_sine, parted_by};
use super::lanes::{Corner, lanes_in, own_end};
use super::moving::Moving;
use crate::extend::grown_until;

/// An end at a vertex of an edge between two faces whose new curve is known without their offsets as surfaces: one that
/// keeps an image, or the crossing of two offsets by one distance.
struct ShallowEnd<'w> {
    /// The lanes of the edge in the two faces.
    lanes: [LaneRef<'w>; 2],
    /// The end of the edge at the vertex: 0 its start, 1 its end.
    end: usize,
    kind: EdgeKind,
    /// Whether the offsets of the two faces do not tell the new edge there: it keeps its image, or its crossing is
    /// open.
    joins: bool,
}

impl ShallowEnd<'_> {
    /// The parameter of the end on the edge.
    fn at(&self) -> f64 {
        let edge = self.lanes[0].edge();
        [edge.t0(), edge.t1()][self.end]
    }

    /// The new curve of the edge by the curves `along` gives for it.
    fn image<'m>(
        &self,
        along: &Reaching<'_, '_>,
        index: &BTreeMap<FaceId, usize>,
        moving: &'m [Moving],
    ) -> EdgeImage<'m> {
        let faces = self.lanes.map(|lane| &moving[index[&lane.face().id()]]);
        let pcurves = self.lanes.map(|lane| along.pcurve(lane));
        match self.kind {
            EdgeKind::Bisector | EdgeKind::Sharp => EdgeImage::Crossing {
                beside: Moving::bisector(faces, pcurves),
                open: open_sine(parted_by(along.edge)),
            },
            EdgeKind::Image | EdgeKind::Step | EdgeKind::Slide(_) => EdgeImage::Lifted(faces[0].lifted(pcurves[0])),
        }
    }
}

/// The ends at the vertex of `node` of the edges between the faces around `face` whose offsets are nearly tangent
/// there: those joined to it by edges that keep an image or whose crossing is open ([`ShallowEnd::joins`]). An edge
/// between two of them whose crossing is determined is one of them: it tells where the vertex lies along the others,
/// which may run through it nearly in one line.
///
/// # Cost
/// O(edges at the vertex), and as many sets of faces.
fn shallow_ends<'w>(
    node: &Node<'w>,
    face: FaceId,
    index: &BTreeMap<FaceId, usize>,
    known: KnownEdges<'_>,
) -> Vec<ShallowEnd<'w>> {
    let vertex = node.vertices()[0];
    let mut faces: Vec<FaceId> = vec![face];
    let mut ends = Vec::new();
    let mut seen = BTreeSet::new();
    for edge in vertex.edges().filter(|edge| seen.insert(edge.id())) {
        let Some(&kind) = known.kinds.get(&edge.id()) else {
            continue;
        };
        let lanes = lanes_in(edge, index);
        let &[first, second] = &lanes[..] else { continue };
        if lanes.len() != FACES_OF_A_JOIN || first.face().id() == second.face().id() {
            continue;
        }
        for (end, at) in [edge.start(), edge.end()].into_iter().enumerate() {
            if at.is_none_or(|at| at.id() != vertex.id()) {
                continue;
            }
            let open = || known.places[&edge.id()][end * EDGE_PLACES].is_some_and(|place| place.open);
            match kind {
                EdgeKind::Image | EdgeKind::Bisector | EdgeKind::Sharp => {}
                EdgeKind::Step | EdgeKind::Slide(_) => continue,
            }
            ends.push(ShallowEnd {
                joins: kind == EdgeKind::Image || (kind == EdgeKind::Bisector && open()),
                lanes: [first, second],
                end,
                kind,
            });
        }
        for lane in [first, second] {
            if !faces.contains(&lane.face().id()) {
                faces.push(lane.face().id());
            }
        }
    }
    let of = |face: FaceId| faces.iter().position(|&other| other == face).expect("a face of an end");
    let mut joined = DisjointSets::new(faces.len());
    for end in ends.iter().filter(|end| end.joins) {
        joined.union(of(end.lanes[0].face().id()), of(end.lanes[1].face().id()));
    }
    let group = joined.find(0);
    ends.retain(|end| end.lanes.iter().all(|lane| joined.find(of(lane.face().id())) == group));
    ends
}

/// Where the corner `corner` of a face of the skin at the vertex of `node` ends where both its edges are known without
/// the offsets ([`shallow_ends`]) and the faces joined by such edges are not all tangent to each other there: the point
/// nearest the new curves of all those edges ([`EdgeImage::common_point`]). With the parameter of the point on an edge
/// that keeps its image, its feet on the faces, and the curves of the two edges where they had to grow across the end
/// of their data to reach it.
///
/// None where the corner is no such one, all those edges run in one direction, or an edge does not reach the point.
///
/// # Cost
/// That of [`EdgeImage::common_point`], per edge at the vertex a foot on its new curve and [`parted_by`], and per edge
/// of the corner another foot.
pub(super) fn shallow_corner(
    node: &Node<'_>,
    corner: &Corner<'_>,
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    known: KnownEdges<'_>,
) -> Option<CornerPoint> {
    let grown = known.grown;
    let sides = [(corner.into, true), (corner.out, false)];
    let gap = |edge: EdgeId| gaps.kept_of(edge) != edge || gaps.drawn_into(edge).is_some();
    if node.is_drawn() || sides.iter().any(|(lane, _)| gap(lane.edge().id())) {
        return None;
    }
    let ends = shallow_ends(node, corner.face, index, known);
    // An open crossing joins faces offset on their own surfaces by one distance. A crossing beside it has to as well.
    let on_own = |end: &ShallowEnd<'_>| {
        let mut faces = end.lanes.iter().map(|lane| &moving[index[&lane.face().id()]]);
        end.kind == EdgeKind::Image || faces.all(|face| face.on_own)
    };
    let is_open = |end: &ShallowEnd<'_>| end.joins && end.kind == EdgeKind::Bisector;
    if !ends.iter().any(is_open) || !ends.iter().all(on_own) {
        return None;
    }
    let own = sides.map(|(lane, entering)| {
        ends.iter()
            .find(|end| end.lanes[0].edge().id() == lane.edge().id() && end.end == own_end(lane, entering))
    });
    let own = [own[0]?, own[1]?];
    let along = |end: &ShallowEnd<'_>| grown.get(&end.lanes[0].edge().id());
    let images: Vec<(EdgeImage<'_>, f64)> = ends
        .iter()
        .map(|end| {
            let reaching = Reaching {
                edge: end.lanes[0].edge(),
                grown: along(end),
            };
            (end.image(&reaching, index, moving), end.at())
        })
        .collect();
    let position = EdgeImage::common_point(&images).ok()?;
    let apart = images.iter().fold(0.0, |most, (image, end)| {
        // An image that does not reach the point is asked again below, where it is one of the corner.
        image
            .foot_of(position, *end)
            .map_or(most, |(_, on)| larger_tolerance(most, on.dist(position)))
    });
    let mut at = [None, None];
    let mut longer = Vec::new();
    for (k, end) in own.into_iter().enumerate() {
        let edge = end.lanes[0].edge();
        let foot = |grown: Option<&CurveContinuation>| {
            let image = end.image(&Reaching { edge, grown }, index, moving);
            image.foot_of(position, end.at()).ok()
        };
        let (t, _) = match foot(along(end)) {
            Some(found) => found,
            None => {
                let far = moving[index[&corner.face]].image_of(corner.place()).dist(position);
                let (curves, found) = grown_until(edge, end.end, far, along(end), |curves| foot(Some(curves)))?;
                longer.push((edge.id(), curves));
                found
            }
        };
        at[k] = (end.kind == EdgeKind::Image).then_some(t);
    }
    let mut feet: Vec<(FaceId, _)> = Vec::new();
    for end in own {
        for lane in end.lanes {
            let id = lane.face().id();
            if feet.iter().any(|&(face, _)| face == id) {
                continue;
            }
            let face = &moving[index[&id]];
            let near = face.carry.point(lane.pcurve().eval(end.at()));
            let region = face.surface.domain(Box2::unbounded()).range;
            feet.push((id, face.surface.foot(position, near, region, PROJECTION_TARGET).ok()?));
        }
    }
    Some(CornerPoint {
        position,
        at,
        feet,
        grown: longer,
        apart,
    })
}
