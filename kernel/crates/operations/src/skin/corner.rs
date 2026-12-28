//! Where a corner of a face of a skin ends ([`corner_point`]): the point at which its two new edges meet on the offset
//! of the face, by what the two edges are.

use crate::extend::grown_until;
use crate::merge;
use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::{AtDistance, CornerLoss, LiftedPoint, MeetingPoint, PROJECTION_TARGET};
use pm_geometry::{CurveContinuation, CurveEval, PCurveEval, Plane, Surface, SurfaceEval};
use pm_numerics::{Box2, Comparison, LINEAR_RESOLUTION, Range, Vec2, Vec3, classify};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, FaceId, LaneRef, VertexRef};
use std::collections::{BTreeMap, BTreeSet};

use super::EDGE_PLACES;
use super::beside::{KnownEdges, Reaching};
use super::edge::lever;
use super::gap::{Gaps, Node};
use super::kind::{EdgeKind, FACES_OF_A_JOIN, is_open_at};
use super::lanes::{
    Corner, at_vertex_of, corners_at, ends_between, image_key, lane_beyond, lanes_in, lanes_of_new_edge, own_end,
};
use super::moving::{Moving, largest_distance};
use super::plan::Image;
use super::shallow::shallow_corner;

/// The faces that meet in one point: a vertex with more of them has several, and with fewer none.
const FACES_OF_A_CORNER: usize = 3;

/// Where a corner of a face of a skin ends: the point at which its two new edges meet on the offset of the face.
pub(super) struct CornerPoint {
    pub(super) position: Vec3,
    /// The parameter of the point on the image of the edge that arrives and of the edge that leaves, where that edge
    /// keeps an image on the face; none for a sharp edge, whose new curve is found after its ends.
    pub(super) at: [Option<f64>; 2],
    /// (u, v) of the feet of the point on the base surfaces of the faces of the skin it lies at the distance of.
    pub(super) feet: Vec<(FaceId, Vec2)>,
    /// The edges whose curves had to grow across the end of their data to reach the point, with the grown curves; empty
    /// where the curves the edges have hold it.
    pub(super) grown: Vec<(EdgeId, CurveContinuation)>,
    /// How far the point lies from the new curves it is the point of: 0 where they meet in it, and the largest distance
    /// from one of them where they are known without the offsets and pass each other ([`shallow_corner`]).
    pub(super) apart: f64,
}

/// Whether two faces of the skin (`index`) are tangent at `vertex` across an edge of it: stored as smooth, or parting so
/// slowly that the crossing of their offsets is open there ([`is_open_at`]). Their normals are one within what the faces
/// are known to, so which way the three normals of a corner turn is noise there, and the corner cannot be followed by it.
///
/// # Cost
/// That of [`is_open_at`] per end of an edge at the vertex between two faces of the skin.
pub(super) fn has_tangent_faces(vertex: VertexRef<'_>, index: &BTreeMap<FaceId, usize>) -> bool {
    vertex.edges().any(|edge| {
        let lanes = lanes_in(edge, index);
        let [first, second] = lanes[..] else {
            return false;
        };
        let at_vertex = [(edge.start(), edge.t0()), (edge.end(), edge.t1())]
            .into_iter()
            .filter(|(end, _)| end.is_some_and(|end| end.id() == vertex.id()));
        first.face().id() != second.face().id()
            && (edge.is_smooth()
                || at_vertex
                    .into_iter()
                    .any(|(_, t)| is_open_at([first, second], t, LINEAR_RESOLUTION)))
    })
}

/// How far the face that moves farthest at `vertex` has moved, in mm, when the vertex is gone: where the common point of
/// its three faces meets another one of theirs on the way out ([`MeetingPoint::followed_corner`]). None where it has a
/// point at the distances, and where the vertex has another number of faces in the skin (`index` into `moving`), one of
/// them cannot be followed ([`Moving::is_followed`]) or two of them are tangent there ([`has_tangent_faces`]).
///
/// # Cost
/// Those of [`has_tangent_faces`] and [`MeetingPoint::followed_corner`].
pub(super) fn corner_ends(vertex: VertexRef<'_>, index: &BTreeMap<FaceId, usize>, moving: &[Moving]) -> Option<f64> {
    let gaps = Gaps::default();
    let mut corners = corners_at(&gaps.node(vertex.world(), vertex.id()), index, &gaps);
    corners.sort_by_key(|corner| corner.face);
    let faces: [&Corner<'_>; FACES_OF_A_CORNER] = corners.iter().collect::<Vec<_>>().try_into().ok()?;
    let of = faces.map(|corner| &moving[index[&corner.face]]);
    if faces[0].face == faces[1].face || faces[1].face == faces[2].face || !of.iter().all(|face| face.is_followed()) {
        return None;
    }
    if has_tangent_faces(vertex, index) {
        return None;
    }
    let sides = [0, 1, 2].map(|k| of[k].side_at(faces[k].place()));
    match MeetingPoint::followed_corner(sides, vertex.point()) {
        Err(CornerLoss::Ends { at }) => Some(at * largest_distance(of)),
        Err(CornerLoss::Undetermined) | Ok(_) => None,
    }
}

/// The point at which the corner `corner` of a face of the skin at `vertex` ends ([`CornerPoint`]), from the old
/// geometry alone, by what its two edges are and what else is known of them (`known`):
///
/// | The edge that arrives, the edge that leaves | The point |
/// |---|---|
/// | both keep an image on the face | the image of the vertex on the offset of the face |
/// | both keep an image on the face, across a gap ([`Gaps`]), with different faces beyond | where each image reaches the distance of the face beyond the other edge: the two places are one point |
/// | both keep an image on the face, across a gap, with one face beyond both | the middle of the run of the curve of the two edges through the gap: the second runs on along the curve of the first beyond the gap ([`merge::across_gap`]), or the edge into itself around a closed curve; the two faces alone lie around the gap, the point carries no shape, and the two edges are one ([`merged_at`](super::built::merged_at)) |
/// | one keeps an image, the other is sharp | where the image of the first reaches the distance of the face beyond the second (table below) |
/// | both sharp, with one face beyond both | the section across the bisector of the two directed tangents, or across the arriving Edge at a gap |
/// | both sharp, with different faces beyond | the point of the three faces: the face of the corner and the two beyond |
///
/// Where an image reaches the distance of a face is sought from the image of the vertex. In this order, the first that
/// gives a place decides:
///
/// | The image of the edge | The place |
/// |---|---|
/// | reaches the distance on its curve from the image of the vertex | that place ([`LiftedCurve::reaching`]) |
/// | does not, and its end is cut off: the image of the vertex lies on the side of the offset beyond on which the corner keeps nothing (the edge is tangent there to the foot of a wall that grows over it); also across a gap | the first place on the edge itself on the walk from the vertex to its other end ([`LiftedCurve::first_reaching`]) |
/// | does not, and its curve ends with its data (the edge of an intersection) | that place on the image of the curve grown across that end ([`grown_until`]) |
///
/// The point of three faces lies on the new curve of every edge at the vertex that joins two of them: the two edges
/// of the corner and the edges between the two faces beyond. It is sought from what is known of those curves beside
/// the vertex before any new edge (`places`, [`beside`](super::beside::beside)):
///
/// | An edge at the vertex between two of the three faces | The point of the three |
/// |---|---|
/// | sharp, the offsets of its faces touch at the image of the vertex ([`Beside::tangent`](super::beside::Beside::tangent)) | on the branch of its new curve that leaves that image along the edge ([`MeetingPoint::leaving_touch`]): the offsets cross there in two branches, each of which reaches the third face, and the edge tells which is meant |
/// | keeps its image | where that image reaches the distance of the third face |
/// | none of those | the point the vertex moves to while the three faces move out ([`MeetingPoint::followed_corner`]), one for every corner of the same three faces, also where the offsets meet more than once; none where it meets another such point on the way and is gone |
/// | none of those, across a gap, for an image that is no offset of its face, where two of the faces are tangent at the vertex across an edge ([`has_tangent_faces`]), or where the three normals lie in one plane there | the point at the three distances ([`MeetingPoint::at_distances`]), sought from the point of a new edge of the corner beside the vertex |
///
/// Curves that are known through the image of the vertex pass through one point where the corner has one; the edges
/// of the corner are asked before those between the faces beyond, and the edge that arrives before the one that
/// leaves.
///
/// None where the corner has no such point: an image reaches the offset of the face beyond nowhere, the two faces
/// beyond are joined by a step at the vertex along which their images lie apart (not where the step lies on the image
/// surface of one of them, a step on steps in the plane of the face at rest beside it, and not where the edge that
/// keeps an image is a step itself, whose image on the face ends where it meets the other face beyond, wherever the
/// face past the step lies: the mitre of two rounds that both run out into an opened face), no new edge of the corner
/// has a point beside the vertex, the faces have no point at their distances from there, or it lies beyond an end of a
/// surface; and for a corner across a gap whose two edges both keep an image on the face where an edge has no face
/// beyond it in the skin, or the two images reach the faces beyond at places apart.
///
/// # Cost
/// One point problem; a second one where the three distances have no point from the first of the two edges. Where an
/// image does not reach the face beyond, a walk along the edge or the continuation of its curve in addition.
pub(super) fn corner_point(
    node: &Node<'_>,
    gaps: &Gaps,
    corner: &Corner<'_>,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    known: KnownEdges<'_>,
) -> Option<CornerPoint> {
    if let Some(point) = shallow_corner(node, corner, gaps, index, moving, known) {
        return Some(point);
    }
    let KnownEdges { kinds, places, grown } = known;
    let none = BTreeSet::new();
    // The vertex the lane that arrives ends at: one of the node.
    let vertex = corner.into.end_vertex()?;
    let across_gap = corner.out.start_vertex().is_none_or(|start| start.id() != vertex.id());
    let lanes = [corner.into, corner.out];
    let ends = [own_end(corner.into, true), own_end(corner.out, false)];
    // The new edges of the two lanes, with their ends at the vertex: where the points beside them are known.
    let keys = corner.ends(&none, gaps);
    let at_vertex = |k: usize| {
        let edge = lanes[k].edge();
        [edge.t0(), edge.t1()][ends[k]]
    };
    // The lane beyond the new edge of lane k, with the parameter of the vertex on its own edge.
    let beyond = |k: usize| {
        kinds[&keys[k].0.edge()].is_beside_images().then(|| {
            let other = lane_beyond(lanes[k], index, gaps);
            let at = if other.edge().id() == lanes[k].edge().id() {
                at_vertex(k)
            } else {
                at_vertex_of(other, vertex.id(), ends[k])
            };
            (other, at)
        })
    };
    let own = &moving[index[&corner.face]];
    let here = lanes[0].pcurve().eval(at_vertex(0));
    let of = |lane: LaneRef<'_>| &moving[index[&lane.face().id()]];
    // The image of the edge of `lane` on the image of its face, by the curves the edge has.
    let image_of = |lane: LaneRef<'_>| of(lane).lifted(lane.pcurve());
    // The place where the image of the edge of `lane` on the image of its face reaches the distance `side`, from its
    // end `end`; with its foot on the base surface of the face of the lane, and the curves of the edge where they had
    // to grow across the end of their data to reach it. With `walks`, where the solve from that end fails, the place is
    // the first of the edge itself on the walk from that end to the other.
    let image_reaches = |lane: LaneRef<'_>, end: usize, side: AtDistance<'_>, walks: bool| {
        let edge = lane.edge();
        let own = Reaching {
            edge,
            grown: grown.get(&edge.id()),
        };
        let image_along = |along: &Reaching<'_, '_>| of(lane).lifted(along.pcurve(lane));
        let [from, to] = [[edge.t0(), edge.t1()], [edge.t1(), edge.t0()]][end];
        let image = image_along(&own);
        let direct = image.reaching(side, from).ok().or_else(|| {
            walks
                .then(|| image.first_reaching(side, (from, to), pm_numerics::CORRECTOR_TARGET))?
                .ok()?
        });
        let foot = |along: &Reaching<'_, '_>, t: f64| of(lane).carry.point(along.pcurve(lane).eval(t));
        if let Some(found) = direct {
            return Some((found, foot(&own, found.t), None));
        }
        let missed = image.miss(side, from).ok()?.abs();
        if classify(missed, LINEAR_RESOLUTION) != Comparison::Greater {
            return None;
        }
        let (curves, (found, at)) = grown_until(edge, end, missed, own.grown, |curves| {
            let along = Reaching {
                edge,
                grown: Some(curves),
            };
            let found = image_along(&along).reaching(side, from).ok()?;
            Some((found, foot(&along, found.t)))
        })?;
        Some((found, at, Some((edge.id(), curves))))
    };
    // Whether the crossing of the offsets of the two faces of a new edge is open at its end `at`.
    let is_open = |(image, at): (Image, usize)| {
        kinds[&image.edge()] == EdgeKind::Bisector
            && places
                .get(&image.edge())
                .and_then(|found| found[at * EDGE_PLACES])
                .is_some_and(|place| place.open)
    };
    // The place where the curve between the two images of the edge of `pair`, its lanes, reaches the distance `side`,
    // from its end `end`, with its feet on the base surfaces of the two faces.
    let bisector_reaches = |pair: [LaneRef<'_>; 2], end: usize, side: AtDistance<'_>| {
        let edge = pair[0].edge();
        let curve = Moving::bisector(pair.map(of), pair.map(|lane| lane.pcurve()));
        let found = curve.reaching(side, [edge.t0(), edge.t1()][end]).ok()?;
        let foot = |lane: LaneRef<'_>| {
            let face = of(lane);
            let near = face.carry.point(lane.pcurve().eval([edge.t0(), edge.t1()][end]));
            let region = face.surface.domain(Box2::unbounded()).range;
            face.surface.foot(found.position, near, region, PROJECTION_TARGET).ok()
        };
        Some((found, [foot(pair[0])?, foot(pair[1])?]))
    };
    // Whether the offset of the face of `other` cuts the end of the image of lane k off: the face of the corner lies
    // before the face of `other` at a concave edge between the two and behind it at a convex one, and the image of the
    // vertex lies on the other side of the offset. The image of the edge then enters the kept side further along the
    // edge, also where it leaves the vertex along the offset (the edge tangent to the arc the other face stands on).
    let cut_off = |k: usize, other: LaneRef<'_>, side: AtDistance<'_>| {
        let shared = lanes[1 - k].edge();
        if across_gap || other.edge().id() != shared.id() {
            return false;
        }
        let miss = image_of(lanes[k])
            .miss(side, at_vertex(k))
            .map(|miss| miss * other.face().facing().normal_sign());
        let before = miss.map_or(Comparison::Within, |miss| classify(miss, LINEAR_RESOLUTION));
        let at = at_vertex(1 - k);
        let size = lever(own.moves(here), of(other).moves(other.pcurve().eval(at)));
        match shared.convexity(at, size) {
            Convexity::Concave(_) => before == Comparison::Less,
            Convexity::Convex(_) => before == Comparison::Greater,
            Convexity::Smooth => false,
        }
    };
    // Where the solve from the end of the image fails, the meeting lies on the surviving edge if the offset beyond cuts
    // the end off. The moved boundary across a gap can also cut an edge whose tangent at the old end is parallel to the
    // cutting plane; only a change of image can introduce such a cut.
    let reaches = |k: usize, other: LaneRef<'_>, at: f64| {
        let target = of(other);
        let side = target.side_at(other.pcurve().eval(at));
        let walks = (across_gap && !(own.identity && target.identity)) || cut_off(k, other, side);
        image_reaches(lanes[k], ends[k], side, walks)
    };
    // The foot on the base surface of the face of `lane` of the place `t` of its edge.
    let foot = |lane: LaneRef<'_>, t: f64| of(lane).carry.point(lane.pcurve().eval(t));
    // Two faces beyond joined by a step at the vertex along which their images lie apart, which the face of the
    // corner does not join in a point there. The images lie apart unless the way from the image of the vertex under
    // the one to that under the other lies along the image surface of either: then the step lies on that surface (a
    // step on steps in the plane of the face at rest beside it, [`FaceImage::on_steps`]), and the two meet along its
    // far edge.
    let apart_along_step = |faces: [FaceId; 2]| {
        ends_between(node, faces, index, gaps).iter().any(|&(lane, end)| {
            if kinds[&gaps.kept_of(lane.edge().id())] != EdgeKind::Step {
                return false;
            }
            let t = [lane.edge().t0(), lane.edge().t1()][end];
            let other = lane_beyond(lane, index, gaps);
            let at_other = match [lane.edge().start(), lane.edge().end()][end] {
                Some(at) if other.edge().id() != lane.edge().id() => at_vertex_of(other, at.id(), end),
                _ => t,
            };
            let uv = [lane.pcurve().eval(t), other.pcurve().eval(at_other)];
            let way = of(other).image_of(uv[1]) - of(lane).image_of(uv[0]);
            let along = |on: LaneRef<'_>, uv: Vec2| match classify(way.dot(of(on).normal_of(uv)), LINEAR_RESOLUTION) {
                Comparison::Within => true,
                Comparison::Less | Comparison::Greater => false,
            };
            !along(lane, uv[0]) && !along(other, uv[1])
        })
    };
    match (beyond(0), beyond(1)) {
        (None, None) if across_gap => {
            // Each image runs on along its curve until it reaches the offset of the face beyond the other edge.
            let across = |k: usize| {
                let lanes_of = lanes_of_new_edge(lanes[k].edge(), index, gaps);
                (lanes_of.len() == FACES_OF_A_JOIN).then(|| lane_beyond(lanes[k], index, gaps))
            };
            // One face beyond both, or two that are one face of the image: the edges at the gap are one edge.
            if let (Some(a), Some(b)) = (across(0), across(1))
                && (a.face().id() == b.face().id() || of(a).is_one_with(of(b)))
            {
                let world = lanes[0].edge().world();
                let edges = [lanes[0].edge(), lanes[1].edge()];
                // Per edge the middle of the run of its curve through the gap, from its end to that of the other.
                let middle = |k: usize| {
                    let other = merge::across_gap(world, edges[k].id(), ends[k], edges[1 - k].id(), ends[1 - k])?;
                    let (lo, hi) = if ends[k] == 1 {
                        (at_vertex(k), other)
                    } else {
                        (other, at_vertex(k))
                    };
                    let t = Range::new(lo, hi).middle();
                    edges[k].curve().domain(t, t).range?;
                    Some(t)
                };
                let (t, s) = (middle(0)?, middle(1)?);
                let uv = lanes[0].pcurve().eval(t);
                let position = own.image_of(uv);
                if !position.coincides(own.image_of(lanes[1].pcurve().eval(s)), node.tolerance()) {
                    return None;
                }
                // The lanes beyond lie on the two edges of the corner: a on the first, b on the second.
                let mut feet = vec![(corner.face, own.carry.point(uv)), (a.face().id(), foot(a, t))];
                if a.face().id() != b.face().id() {
                    feet.push((b.face().id(), foot(b, s)));
                }
                return Some(CornerPoint {
                    position,
                    at: [Some(t), Some(s)],
                    feet,
                    grown: Vec::new(),
                    apart: 0.0,
                });
            }
            let reach = |k: usize| {
                let other = across(1 - k)?;
                let at_other = match corner.out.start_vertex() {
                    Some(start) if other.edge().id() != lanes[1 - k].edge().id() => {
                        let meets = if k == 0 { start.id() } else { vertex.id() };
                        at_vertex_of(other, meets, ends[1 - k])
                    }
                    _ => at_vertex(1 - k),
                };
                let found = reaches(k, other, at_other)?;
                Some((found, other.face().id()))
            };
            let ((first, first_foot, first_grown), beyond_out) = reach(0)?;
            let ((second, _, second_grown), beyond_into) = reach(1)?;
            if !first.position.coincides(second.position, node.tolerance()) {
                return None;
            }
            Some(CornerPoint {
                position: first.position,
                at: [Some(first.t), Some(second.t)],
                feet: vec![
                    (corner.face, first_foot),
                    (beyond_out, first.foot),
                    (beyond_into, second.foot),
                ],
                grown: first_grown.into_iter().chain(second_grown).collect(),
                apart: 0.0,
            })
        }
        (None, None) => Some(CornerPoint {
            position: own.image_of(here),
            at: [Some(at_vertex(0)), Some(at_vertex(1))],
            feet: vec![(corner.face, own.carry.point(here))],
            grown: Vec::new(),
            apart: 0.0,
        }),
        (None, Some((other, at_other))) | (Some((other, at_other)), None) => {
            let kept = usize::from(beyond(0).is_some());
            // The image of a step on the face lies on it alone: where it ends asks nothing of the face past the step.
            let joins = kinds[&keys[kept].0.edge()] != EdgeKind::Step
                && lanes_of_new_edge(lanes[kept].edge(), index, gaps).len() == FACES_OF_A_JOIN;
            if joins && apart_along_step([lane_beyond(lanes[kept], index, gaps).face().id(), other.face().id()]) {
                return None;
            }
            let (image, at_end) = keys[1 - kept];
            let (found, own_foot, grown) = if is_open((image, at_end)) {
                // The faces are too near to tangent for the image to tell where it reaches the offset of the other: it
                // meets the new edge in the plane along the edge and between the two images.
                let end = places.get(&image.edge())?[at_end * EDGE_PLACES]?;
                let along = lanes[1 - kept].tangent(at_vertex(1 - kept)).normalized()?;
                let between = own.normal_of(here) + of(other).normal_of(other.pcurve().eval(at_other));
                let through = Surface::Plane(Plane::across(end.position, along.cross(between), along)?);
                let in_plane = AtDistance {
                    surface: &through,
                    distance: 0.0,
                    near: Vec2::ZERO,
                };
                let (found, own_foot, grown) = image_reaches(lanes[kept], ends[kept], in_plane, false)?;
                let lane = lanes_of_new_edge(lanes[1 - kept].edge(), index, gaps)
                    .iter()
                    .position(|lane| lane.face().id() == other.face().id())?;
                (
                    LiftedPoint {
                        foot: end.uv[lane],
                        ..found
                    },
                    own_foot,
                    grown,
                )
            } else {
                reaches(kept, other, at_other)?
            };
            let mut at = [None, None];
            at[kept] = Some(found.t);
            Some(CornerPoint {
                position: found.position,
                at,
                feet: vec![(corner.face, own_foot), (other.face().id(), found.foot)],
                grown: grown.into_iter().collect(),
                apart: 0.0,
            })
        }
        (Some((first, at_first)), Some((second, at_second))) => {
            let faces = [corner.face, first.face().id(), second.face().id()];
            let sides = [
                own.side_at(here),
                of(first).side_at(first.pcurve().eval(at_first)),
                of(second).side_at(second.pcurve().eval(at_second)),
            ];
            if faces[1] == faces[2] || of(first).is_one_with(of(second)) {
                // Both corners must use the same section across a continuing intersection. Reversing
                // the traversal exchanges the two unit tangents and reverses the normal of this plane.
                let into = lanes[0].tangent(at_vertex(0)).normalized()?;
                let along = if across_gap {
                    into
                } else {
                    into + lanes[1].tangent(at_vertex(1)).normalized()?
                };
                let across = Surface::Plane(Plane::across(vertex.point(), along, lanes[0].face().normal(here))?);
                let in_plane = AtDistance {
                    surface: &across,
                    distance: 0.0,
                    near: Vec2::ZERO,
                };
                let found = MeetingPoint::at_distances([sides[0], sides[1], in_plane], vertex.point()).ok()?;
                return Some(CornerPoint {
                    position: found.position,
                    at: [None, None],
                    feet: vec![(faces[0], found.feet[0]), (faces[1], found.feet[1])],
                    grown: Vec::new(),
                    apart: 0.0,
                });
            }
            if apart_along_step([faces[1], faces[2]]) {
                return None;
            }
            let beyond_joined = ends_between(node, [faces[1], faces[2]], index, gaps);
            // The ends at the vertex of the edges between two of the three faces: the lane of the edge in the first
            // of its two faces, its end there, and the numbers of its two faces and of the third.
            let joining = [(lanes[0], ends[0], [0, 1, 2]), (lanes[1], ends[1], [0, 2, 1])]
                .into_iter()
                .chain(beyond_joined.into_iter().map(|(lane, end)| (lane, end, [1, 2, 0])));
            for (lane, end, [i, j, k]) in joining {
                let edge = lane.edge();
                let t = [edge.t0(), edge.t1()][end];
                // The new edge of the lane and its end there, along which the points beside it are known.
                let (image, at_end) = image_key(lane, end, &none, gaps);
                match kinds[&image.edge()] {
                    EdgeKind::Sharp => {
                        let place = places.get(&image.edge()).and_then(|found| found[at_end * EDGE_PLACES]);
                        let Some(touch) = place.filter(|place| place.tangent) else {
                            continue;
                        };
                        let along = edge.curve().derivatives(t, 1).at(1);
                        let found = MeetingPoint::leaving_touch(
                            [sides[i], sides[j]],
                            sides[k],
                            touch.position,
                            along,
                            node.tolerance(),
                        )
                        .ok()?;
                        return Some(CornerPoint {
                            position: found.position,
                            at: [None, None],
                            feet: vec![
                                (faces[i], found.feet[0]),
                                (faces[j], found.feet[1]),
                                (faces[k], found.feet[2]),
                            ],
                            grown: Vec::new(),
                            apart: 0.0,
                        });
                    }
                    EdgeKind::Image => {
                        let (found, own_foot, grown) = image_reaches(lane, end, sides[k], false)?;
                        return Some(CornerPoint {
                            position: found.position,
                            at: [None, None],
                            feet: vec![(faces[i], own_foot), (faces[k], found.foot)],
                            grown: grown.into_iter().collect(),
                            apart: 0.0,
                        });
                    }
                    EdgeKind::Bisector if !is_open((image, at_end)) => {}
                    EdgeKind::Bisector => {
                        let other = lane_beyond(lane, index, gaps);
                        let (found, feet) = bisector_reaches([lane, other], end, sides[k])?;
                        return Some(CornerPoint {
                            position: found.position,
                            at: [None, None],
                            feet: vec![(faces[i], feet[0]), (faces[j], feet[1]), (faces[k], found.foot)],
                            grown: Vec::new(),
                            apart: 0.0,
                        });
                    }
                    EdgeKind::Step | EdgeKind::Slide(_) => {}
                }
            }
            // No curve is known through the image of the vertex. The point is that of the vertex, not of the corner that
            // asks: followed from the vertex, over the three faces in the order of their IDs.
            let mut order = [0, 1, 2];
            order.sort_by_key(|&k| faces[k]);
            if !node.is_drawn()
                && faces.iter().all(|face| moving[index[face]].is_followed())
                && !has_tangent_faces(vertex, index)
            {
                match MeetingPoint::followed_corner(order.map(|k| sides[k]), vertex.point()) {
                    Ok(found) => {
                        return Some(CornerPoint {
                            position: found.position,
                            at: [None, None],
                            feet: order
                                .iter()
                                .zip(found.feet)
                                .map(|(&k, foot)| (faces[k], foot))
                                .collect(),
                            grown: Vec::new(),
                            apart: 0.0,
                        });
                    }
                    Err(CornerLoss::Ends { .. }) => return None,
                    Err(CornerLoss::Undetermined) => {}
                }
            }
            // At a gap, and where the faces do not tell which way the vertex moves: the point at the three distances,
            // sought from the points of the two new edges of the corner beside the vertex.
            [0, 1].into_iter().find_map(|own_edge| {
                let (image, at_end) = keys[own_edge];
                let start = places.get(&image.edge())?[at_end * EDGE_PLACES]?;
                let on = lanes_of_new_edge(lanes[own_edge].edge(), index, gaps);
                let near = |k: usize| {
                    (0..on.len())
                        .find(|&lane| on[lane].face().id() == faces[k])
                        .map_or(sides[k].near, |lane| start.uv[lane])
                };
                let from = [0, 1, 2].map(|k| AtDistance {
                    near: near(k),
                    ..sides[k]
                });
                let found = MeetingPoint::at_distances(from, start.position).ok()?;
                Some(CornerPoint {
                    position: found.position,
                    at: [None, None],
                    feet: vec![
                        (faces[0], found.feet[0]),
                        (faces[1], found.feet[1]),
                        (faces[2], found.feet[2]),
                    ],
                    grown: Vec::new(),
                    apart: 0.0,
                })
            })
        }
    }
}
