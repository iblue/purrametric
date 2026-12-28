//! What the new curve of an edge of a skin is ([`EdgeKind`]): by the images of its places under its two faces, and at
//! its ends by the images of the edges around them.

use pm_analysis::AnalysisEdgeRef;
use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::PROJECTION_TARGET;
use pm_geometry::{CurveEval, PCurveEval, Surface, SurfaceEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, DisjointSets, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec2, Vec3, classify,
    compare_exact, crossing_zone, exceeds_local_tolerance, floored_tolerance, larger_exact, part_bound, part_bounds,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, EdgeRef, FaceId, LaneId, LaneRef, World};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use super::EDGE_PLACES;
use super::edge::lever;
use super::gap::{Gaps, Node};
use super::lanes::{Corner, corners_at, lanes_in};
use super::moving::Moving;
use super::needed::Needed;
use super::plan::Image;
use super::vertex::{corner_images, one_image};

/// The distances whose sum bounds how far the image of a crease under its first face lies from the exact offset of the
/// second, along the plan of that image ([`crease_kind`]): from the image to the curve the plan keeps on the fitted
/// offset of the first face ([`image`](super::edge::image)), from that offset to the exact one, from that curve to the
/// curve of the feet on the fitted offset of the second face ([`feet_of`](super::edge::feet_of)), and from that offset
/// to the exact one. The plan holds each within its tolerance ([`edge_plan`](super::edge::edge_plan)).
const CREASE_PLAN_TERMS: f64 = 4.0;

/// The faces an edge joins: one on either side of it.
pub(super) const FACES_OF_A_JOIN: usize = 2;

/// What the new curve of an edge of a skin is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum EdgeKind {
    /// Its image: an edge of one face of the skin, or between two faces whose images of it agree (they are tangent
    /// along it and move by one distance, or neither moves), where the image surfaces touch along it or its stored
    /// curves hold the new edge ([`edge_kinds`]); or across a crease between two faces offset by one distance that
    /// closes at its ends, where the plan holds it ([`crease_kind`]).
    Image,
    /// The image of the Lane that moves, sliding tangentially on the stationary Face.
    Slide(LaneId),
    /// An image on each image of its two faces, whose images of it differ and whose normals there agree: an offset of
    /// two faces tangent along it by different distances.
    Step,
    /// The curve between its two images ([`BisectorCurve`](pm_geometric_algorithms::BisectorCurve)): across a crease
    /// between two faces offset by one distance that are tangent at a place of it within its tolerance and part
    /// elsewhere, where the crossing of the offsets is not determined ([`crease_kind`]).
    Bisector,
    /// The branch of the intersection of the images of its two faces that continues it.
    Sharp,
}

impl EdgeKind {
    /// Whether the new edge lies beside the images of the old one under its two faces, where the images of the faces
    /// cross.
    pub(super) fn is_beside_images(self) -> bool {
        matches!(self, EdgeKind::Bisector | EdgeKind::Sharp)
    }
}

/// How the two faces of a place of an edge take it: where each image puts the place, and how far the farther of the
/// two moves it.
pub(super) struct PlaceImages {
    /// The parameter of the place on the edge.
    pub(super) t: f64,
    /// (u, v) of the place on each face, in the order of the lanes.
    pub(super) uv: [Vec2; 2],
    /// The point of the image of each face, in the order of the lanes.
    pub(super) points: [Vec3; 2],
    /// The larger of the distances by which the two images move the place.
    lever: f64,
}

impl PlaceImages {
    /// The images of the place `t` of the edge of the lanes `lanes` under `moving`, the two faces of the lanes.
    fn at(t: f64, point: Vec3, lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]) -> PlaceImages {
        PlaceImages::of_place(t, point, [lanes[0].pcurve().eval(t), lanes[1].pcurve().eval(t)], moving)
    }

    /// The images under `moving` of the place `point`, which has the parameter `t` on its edge and lies at `uv` on the
    /// two faces.
    ///
    /// # Cost
    /// The displacement of both faces.
    pub(super) fn of_place(t: f64, point: Vec3, uv: [Vec2; 2], moving: [&Moving; 2]) -> PlaceImages {
        PlaceImages {
            t,
            uv,
            points: [0, 1].map(|k| point + moving[k].displacement(uv[k])),
            lever: lever(moving[0].moves(uv[0]), moving[1].moves(uv[1])),
        }
    }

    /// The images of the places of `edge` under `moving`, the faces of its lanes `lanes`: [`EDGE_PLACES`] parts with
    /// both ends; with the lever of the edge, the longest distance by which an image moves one of its places. The
    /// normals of the two image surfaces at a place are compared over the lever of the edge: the extent over which
    /// the new curve of the edge is sought beside it, also at a place that does not move (where an image turns about
    /// it).
    ///
    /// # Cost
    /// Per place the displacement of both faces.
    pub(super) fn along(edge: EdgeRef<'_>, lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]) -> (Vec<PlaceImages>, f64) {
        let places: Vec<PlaceImages> = (0..=EDGE_PLACES)
            .map(|k| {
                let t = part_bound(edge.t0(), edge.t1(), EDGE_PLACES, k);
                PlaceImages::at(t, edge.curve().eval(t), lanes, moving)
            })
            .collect();
        let longest = places.iter().fold(0.0, |longest, place| lever(longest, place.lever));
        (places, longest)
    }

    /// Whether the side swept along the Edge bounds the result at one of the measured places.
    pub(super) fn step_along(lanes: [LaneRef<'_>; 2], moving: [&Moving; 2], moved: usize) -> bool {
        let edge = lanes[0].edge();
        let (places, _) = Self::along(edge, lanes, moving);
        places.iter().any(|place| place.step_stands(edge, lanes, moved))
    }

    /// Whether a step stands at the place where the face of the lane `moved` (0 or 1 in `lanes`) moves on steps
    /// ([`FaceImage::on_steps`](super::image::FaceImage::on_steps)) and the face of the other lane is at rest: whether
    /// the side at the edge of what the face sweeps bounds the result. The face adds what it sweeps where the ruling
    /// from the place to its image points out of the face, and takes it away where the ruling points into it; the side
    /// bounds the result where the ruling lies outside the material at the edge for the one and inside it for the
    /// other. The material at the edge is the wedge between the faces: the side of the tangent plane of each face it
    /// bounds, both sides at a convex edge and either at a concave one; at a smooth edge the tangent planes agree, and
    /// both readings agree. A ruling along the face at rest lies on the boundary of the wedge: on the continuation of
    /// the face beyond the edge where the edge is convex for an addition or concave for a removal, a step in the plane
    /// of that face which bounds the result beside it; on the face itself otherwise, which meets the image as without
    /// steps.
    ///
    /// | Ruling against the moved face | Ruling against the face at rest | Step |
    /// |---|---|---|
    /// | out of it (adds) | out of it | stands: outside the material at any edge |
    /// | into it (takes away) | into it | stands: inside the material at any edge |
    /// | out of it (adds) | into it or along it | stands at a convex edge; at a concave one the ruling lies in the material or on the face at rest |
    /// | into it (takes away) | out of it or along it | stands at a concave edge; at a convex one the ruling lies outside the material or on the face at rest |
    /// | along it (within the linear resolution) | any | none: the place does not leave the face |
    ///
    /// # Cost
    /// The normals of both faces at the place; where the convexity decides, the convexity of the edge there.
    fn step_stands(&self, edge: EdgeRef<'_>, lanes: [LaneRef<'_>; 2], moved: usize) -> bool {
        let rest = 1 - moved;
        let ruling = self.points[moved] - self.points[rest];
        let out_of = |k: usize| match classify(ruling.dot(lanes[k].face().normal(self.uv[k])), LINEAR_RESOLUTION) {
            Comparison::Greater => Some(true),
            Comparison::Less => Some(false),
            Comparison::Within => None,
        };
        let Some(adds) = out_of(moved) else {
            return false;
        };
        // Out of both faces the ruling lies outside the material, into both inside it, at any edge; out of one and
        // into the other, or along the face at rest, the convexity of the edge decides.
        if out_of(rest) == Some(adds) {
            return true;
        }
        let convex = match edge.convexity(self.t, self.lever) {
            Convexity::Convex(_) | Convexity::Smooth => true,
            Convexity::Concave(_) => false,
        };
        convex == adds
    }

    /// Whether the two images put the place at one point within the linear resolution.
    pub(super) fn agree(&self) -> bool {
        self.points[0].coincides(self.points[1], LINEAR_RESOLUTION)
    }

    /// Whether the two image surfaces touch at a place whose images agree within `tol`, or
    /// cross there. The normals at a touch point the same way within `tol`
    /// over `room`, the longest distance by which an image moves a place of the edge ([`PlaceImages::along`]).
    /// Where no image moves a place of the edge (`room` 0), the images are the faces themselves, which touch where
    /// the solid records them so (`smooth`): over no room the normals tell nothing.
    ///
    /// # Cost
    /// The normals of both image surfaces where `room` is not 0; O(1) otherwise.
    pub(super) fn touch(&self, smooth: bool, [a, b]: [&Moving; 2], room: f64, tol: f64) -> bool {
        match compare_exact(
            room,
            0.0,
            "the room of an edge is 0 exactly where no image moves a place of it",
        ) {
            Ordering::Equal => smooth,
            Ordering::Less | Ordering::Greater => {
                a.normal_of(self.uv[0])
                    .is_same_direction_within(b.normal_of(self.uv[1]), room, tol)
            }
        }
    }

    /// Whether the place, an end of the new curve between the two faces, is a touch of theirs: both take the same
    /// offset, the images of the place agree within `tol`, and the image surfaces touch there within `tol`
    /// ([`PlaceImages::touch`], with `smooth` and `room` as there). `tol` is what the end holds: the faces may meet
    /// there no more exactly than that.
    ///
    /// # Cost
    /// That of [`PlaceImages::touch`].
    pub(super) fn is_shared_touch(&self, smooth: bool, [a, b]: [&Moving; 2], room: f64, tol: f64) -> bool {
        a.shares_offset(b) && self.points[0].coincides(self.points[1], tol) && self.touch(smooth, [a, b], room, tol)
    }
}

/// The kind of each edge around the gaps and the set of steps. A step has two images, so the ends of the other
/// edges can be checked only after all steps are known. The two sides of a step have separate ends in the skin.
///
/// # Preconditions
/// `ids` are the edges kept around the gaps. `index` maps each face of the skin to its place in `moving`.
///
/// # Cost
/// One classification along each edge and a check of each end of the edges left undecided. O(edges) storage.
pub(super) fn edge_kinds(
    world: &World,
    ids: &[EdgeId],
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    gaps: &Gaps,
) -> (BTreeMap<EdgeId, EdgeKind>, BTreeSet<EdgeId>) {
    let mut kinds = BTreeMap::new();
    let mut steps = BTreeSet::new();
    let mut pending = Vec::new();
    for &id in ids {
        let edge = world.edge(id);
        // The faces across a vanished lens and those at the ring of a met pair meet along a new branch, and so do those
        // of a crease that does not hold its image.
        let kind = if gaps.drawn_into(id).is_some() || gaps.is_met_ring(edge) || gaps.is_cut(id) {
            Some(EdgeKind::Sharp)
        } else {
            kind_along(edge, index, moving)
        };
        if let Some(kind) = kind {
            kinds.insert(id, kind);
            if kind == EdgeKind::Step {
                steps.insert(id);
            }
        } else {
            pending.push(id);
        }
    }
    for id in pending {
        let held = gaps.ends(world.edge(id)).into_iter().enumerate().all(|(end, vertex)| {
            vertex.is_none_or(|v| {
                let node = gaps.node(world, v.id());
                keeps_end(&node, (Image::Of(id), end), index, moving, &steps, gaps)
            })
        });
        kinds.insert(id, if held { EdgeKind::Image } else { EdgeKind::Sharp });
    }
    (kinds, steps)
}

/// Whether the corners connected to `end` share one image of the vertex. Corners are joined by common image ends.
/// Each side of a step has its own image, and the two ends of a closed edge have distinct keys.
///
/// # Preconditions
/// `end` belongs to the node, and `steps` holds every step at it.
///
/// # Cost
/// For k corners, O(k log k) work for the groups and O(k) temporary storage, plus collecting the corners and
/// evaluating their images.
fn keeps_end(
    node: &Node<'_>,
    end: (Image, usize),
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    steps: &BTreeSet<EdgeId>,
    gaps: &Gaps,
) -> bool {
    let corners = corners_at(node, index, gaps);
    let mut groups = DisjointSets::new(corners.len());
    let mut at = BTreeMap::new();
    for (k, corner) in corners.iter().enumerate() {
        for key in corner.ends(steps, gaps) {
            if let Some(other) = at.insert(key, k) {
                groups.union(k, other);
            }
        }
    }
    let group = groups.find(at[&end]);
    let images = corner_images(&corners, index, moving);
    let connected = images
        .iter()
        .copied()
        .enumerate()
        .filter_map(|(k, (point, _))| (groups.find(k) == group).then_some(point));
    one_image(node, connected).is_some()
        || free_crease_end(node, &corners, &images, index, moving).is_some_and(|(id, _)| id == end.0.edge())
}

/// A single crease reaching the free rim at a Vertex between two Faces, with its offset
/// Point and tolerance. Both rim Edges keep their images. Their ends can share a Vertex
/// at the midpoint if its tolerance holds both displacements and the old Vertex tolerance.
/// The crease must also qualify as an image along the Edge and its PCurves must fit.
///
/// # Preconditions
/// `images` holds the image of each corner in order.
///
/// # Cost
/// Constant space and a bounded number of Face lookups.
pub(super) fn free_crease_end(
    node: &Node<'_>,
    corners: &[Corner<'_>],
    images: &[(Vec3, f64)],
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
) -> Option<(EdgeId, (Vec3, f64))> {
    let ([first, second], [(a, _), (b, _)]) = (corners, images) else {
        return None;
    };
    if node.is_drawn() || first.face == second.face {
        return None;
    }
    let across = |corner: &Corner<'_>| {
        let paired = |lane: LaneRef<'_>| {
            lane.partner()
                .is_some_and(|other| index.contains_key(&other.face().id()))
        };
        match (paired(corner.into), paired(corner.out)) {
            (true, false) => Some(corner.into.edge().id()),
            (false, true) => Some(corner.out.edge().id()),
            _ => None,
        }
    };
    let id = across(first)?;
    if across(second)? != id || !is_crease_in(node.vertices()[0].world().edge(id), index, moving) {
        return None;
    }
    let tol = node.tolerance() + a.dist(*b) * 0.5;
    (!exceeds_local_tolerance(tol)).then_some((id, ((*a + *b) * 0.5, tol)))
}

/// The kind of `edge` where its places determine it, or none where [`edge_kinds`] must check its ends.
/// The lanes in the faces of the skin (`index` by their IDs) give the images under `moving` at
/// [`EDGE_PLACES`] + 1 places along the edge, including its ends.
///
/// | Images of the places | Normals of the image surfaces at the images | Edge |
/// |---|---|---|
/// | one face at rest (the identity), the other moved on steps ([`FaceImage::on_steps`](super::image::FaceImage::on_steps)), the step standing at a place ([`PlaceImages::step_stands`]) | – | [`EdgeKind::Step`] |
/// | agree at every place | the image surfaces touch at every place ([`PlaceImages::touch`]) | [`EdgeKind::Image`] |
/// | agree at every place | the image surfaces cross at a place | [`EdgeKind::Sharp`]; [`EdgeKind::Image`] where the stored curves hold the new edge (below) |
/// | differ at a crease | – | [`EdgeKind::Image`], [`EdgeKind::Bisector`] or [`EdgeKind::Sharp`] ([`crease_kind`]) |
/// | the moved Lane slides on the stationary Face | agree along both the old and new contact | [`EdgeKind::Slide`] |
/// | differ at a place | agree at every place, the same direction over the lever of the edge ([`PlaceImages::along`]) | [`EdgeKind::Step`] |
/// | differ at a place | differ at a place | [`EdgeKind::Sharp`] |
///
/// Where the image surfaces cross along the edge, the new edge is the branch of their intersection through the
/// images of its places. The stored curves of the edge and of its lanes are that branch over the range of the edge,
/// so its image is the special case where they hold the new edge: where they are analytic ([`EdgeRef::is_analytic`]),
/// closed forms that go on beyond the ends as the same curves, or where each end of the edge keeps its place in
/// its connected group of corners ([`keeps_end`]). A vertex that moves along a NURBS edge or a curve on a
/// surface may move past what is stored of the edge, where only the branch is known.
/// Where the image surfaces touch, no branch can be followed, and the edge is its image as far as its stored
/// curves go on: a vertex that moves along it past where they end has no point there.
///
/// An edge of one face of the skin, or of one face on both sides, is its image. Special cases that give the same
/// without an evaluation: between two faces whose images are the identity the images agree, and the image surfaces
/// are the faces, which touch where the edge is stored as smooth; along an edge stored as smooth between two faces
/// offset on their own surfaces the normals agree, and the images differ by the difference of the two distances; so
/// they do within the tolerance of an edge along one without a side over the distance ([`goes_on_over`]).
/// Between two faces offset on their own surfaces by one distance along an edge not stored as smooth whose images
/// differ at a place, a crease, they part there by the distance times the angle between the faces, and the image is
/// the new edge where the crease closes at its ends and its plan holds it ([`crease_kind`]); otherwise the offsets are
/// intersected.
///
/// # Cost
/// O(1) for the special cases; for a crease that of [`crease_kind`]; otherwise per place the displacement of both
/// faces, and where the images differ, or agree and something moves the edge, the normals of both image surfaces.
pub(super) fn kind_along(edge: EdgeRef<'_>, index: &BTreeMap<FaceId, usize>, moving: &[Moving]) -> Option<EdgeKind> {
    let lanes = lanes_in(edge, index);
    let [first, second] = lanes.as_slice() else {
        return Some(EdgeKind::Image);
    };
    if first.face().id() == second.face().id() {
        return Some(EdgeKind::Image);
    }
    let (a, b) = (&moving[index[&first.face().id()]], &moving[index[&second.face().id()]]);
    // A face moved on steps beside a face at rest: a step where it bounds the result at a place, else the images
    // meet as without steps.
    let on_steps = |on: &Moving, beside: &Moving| on.image.on_steps && !on.identity && beside.identity;
    let moved = [on_steps(a, b), on_steps(b, a)].iter().position(|&on| on);
    if let Some(moved) = moved
        && PlaceImages::step_along([*first, *second], [a, b], moved)
    {
        return Some(EdgeKind::Step);
    }
    // Images that agree at every place: the image where the image surfaces touch or the stored curves hold the edge.
    let agreeing = |touch: bool| (touch || edge.is_analytic()).then_some(EdgeKind::Image);
    if a.identity && b.identity {
        return agreeing(edge.is_smooth());
    }
    if (edge.is_smooth() || goes_on_over(edge, [a, b])) && a.on_own && b.on_own {
        return Some(match classify((a.distance - b.distance).abs(), LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => EdgeKind::Image,
            Comparison::Greater => EdgeKind::Step,
        });
    }
    let (places, lever) = PlaceImages::along(edge, [*first, *second], [a, b]);
    if places.iter().all(PlaceImages::agree) {
        return agreeing(
            places
                .iter()
                .all(|place| place.touch(edge.is_smooth(), [a, b], lever, LINEAR_RESOLUTION)),
        );
    }
    if is_crease(edge, [a, b]) {
        return crease_kind(edge, [*first, *second], [a, b], &places);
    }
    let normals_agree = places.iter().all(|place| {
        let (na, nb) = (a.normal_of(place.uv[0]), b.normal_of(place.uv[1]));
        na.is_same_direction_within(nb, lever, LINEAR_RESOLUTION)
    });
    if !normals_agree {
        return Some(EdgeKind::Sharp);
    }
    // A tangent rim can move on the neighbouring Face without sweeping out a step.
    // The full Curve still has to hold on both Faces when its PCurves are made.
    if edge.is_smooth() && a.identity != b.identity {
        let i = usize::from(a.identity);
        let [carrier, held] = [[a, b], [b, a]][i];
        let slides = |place: &PlaceImages| {
            let p = place.points[i];
            let origin = place.uv[1 - i];
            let Ok(uv) = held.surface.foot(p, origin, held.own, PROJECTION_TARGET) else {
                return false;
            };
            p.coincides(held.surface.eval(uv.x, uv.y), edge.tolerance())
                && held
                    .normal_of(uv)
                    .is_same_direction_within(carrier.normal_of(place.uv[i]), lever, LINEAR_RESOLUTION)
        };
        if places.iter().all(slides) {
            return Some(EdgeKind::Slide([first, second][i].id()));
        }
    }
    Some(EdgeKind::Step)
}

/// Whether the faces of `edge`, `a` and `b`, offset on their own surfaces by one distance ([`share_a_distance`]), go on
/// into each other over that distance along the whole edge: it has no side over it at any of its places
/// ([`FaceAlgorithmsEdgeRef::joins_smoothly_at`]). Its two images part by the distance times the angle, no more than an
/// edge may be off. Over that parting the offsets move apart by the parting times the angle. Up to [`LINEAR_RESOLUTION`],
/// the bound included, either image lies on both offsets, and the place where they cross is not known any better: the
/// image is the new edge, as along an edge stored as smooth. Above it the edge is where the offsets cross: a sharp edge
/// moved by less than an edge may be off has no side over the distance, but its offsets cross at a known place.
///
/// The angle is that across the edge ([`FaceAlgorithmsEdgeRef::opening`]). What the normals of the faces differ along
/// the edge moves its images along themselves: the edge has its image all the same, and only the images of its ends
/// part, which the new vertices hold or refuse.
///
/// # Cost
/// Four normals per place up to the first that does not go on.
fn goes_on_over(edge: EdgeRef<'_>, [a, b]: [&Moving; 2]) -> bool {
    let size = a.distance.abs();
    share_a_distance([a, b])
        && part_bounds(edge.t0(), edge.t1(), EDGE_PLACES).all(|t| {
            let angle = edge.opening(t);
            edge.joins_smoothly_at(t, size) && classify(angle * angle * size, LINEAR_RESOLUTION) != Comparison::Greater
        })
}

/// Whether the faces `a` and `b` are offset on their own surfaces by one distance beyond the linear resolution.
fn share_a_distance([a, b]: [&Moving; 2]) -> bool {
    a.on_own
        && b.on_own
        && classify(a.distance.abs(), LINEAR_RESOLUTION) == Comparison::Greater
        && matches!(
            classify((a.distance - b.distance).abs(), LINEAR_RESOLUTION),
            Comparison::Less | Comparison::Within
        )
}

/// Whether `edge` is a crease of the skin: an edge between two faces, `a` and `b`, offset on their own surfaces by one
/// distance ([`share_a_distance`]), that is not stored as smooth. Its images under the two faces part by the
/// distance times the angle between the faces; at the distance 0 they are the edge. Whether the image under one is the
/// new edge, its ends and its plan decide ([`crease_kind`]).
fn is_crease(edge: EdgeRef<'_>, pair: [&Moving; 2]) -> bool {
    !edge.is_smooth() && share_a_distance(pair)
}

/// A place of a crease ([`is_crease`]) as the image under one face lies over the other: the foot of the image on the
/// base surface of the other face, the distance of the image from the exact offset of the other face there, and how far
/// the two images of the place lie apart.
struct CreasePlace {
    /// (u, v) of the foot on the base surface of the other face.
    foot: Vec2,
    /// The distance of the image from the exact offset of the other face, along the normal at the foot.
    off: f64,
    /// The distance between the images of the place under the two faces.
    apart: f64,
}

/// The places of the crease `edge` ([`EDGE_PLACES`] parts with both ends) as its image under the face of `lanes[0]`,
/// moved by `a`, lies over the face of `lanes[1]`, moved by `b` ([`CreasePlace`]). The foot is sought on the base
/// surface of the second face wherever it is defined, from the place of its lane: across a crease that opens towards
/// the offset the image lies beyond the edge, over the continuation of the second face, which grows to it.
///
/// # Returns
/// None where a place has no foot.
///
/// # Cost
/// Per place two images and a foot on the base surface of the second face.
fn crease_places(edge: EdgeRef<'_>, lanes: [LaneRef<'_>; 2], [a, b]: [&Moving; 2]) -> Option<Vec<CreasePlace>> {
    let domain = b.surface.domain(Box2::unbounded()).range;
    (0..=EDGE_PLACES)
        .map(|k| {
            let t = part_bound(edge.t0(), edge.t1(), EDGE_PLACES, k);
            let (uv_a, uv_b) = (lanes[0].pcurve().eval(t), lanes[1].pcurve().eval(t));
            let image = a.image_of(uv_a);
            let foot = b
                .surface
                .foot(image, b.carry.point(uv_b), domain, PROJECTION_TARGET)
                .ok()?;
            let on = b.surface.eval(foot.x, foot.y) + b.surface.normal(foot.x, foot.y) * b.signed;
            Some(CreasePlace {
                foot,
                off: image.dist(on),
                apart: image.dist(b.image_of(uv_b)),
            })
        })
        .collect()
}

/// The kind of the crease `edge` ([`is_crease`]) between the faces `lanes` of it under their movements, with the images
/// of its places `places` ([`PlaceImages::along`]); none where it keeps its image, which its plan decides
/// ([`edge_kinds`]).
///
/// Across a crease at the angle α the images of a place under the two faces part by d · sin α, but the image under
/// either face lies on the offset of the other within d · (1 − cos α) and the bend of that offset over the parting:
/// second order. The image is **held** where one of the two lies off the other offset by no more than a plan may hold
/// at every place ([`crease_places`]): the tolerance of the plan holds each of four distances whose sum bounds that one
/// ([`CREASE_PLAN_TERMS`]), so beyond four times the largest local tolerance no plan holds it. A place is **open**
/// where the crossing of the offsets is not determined ([`is_open_at`]).
///
/// | Image | Ends | Places | Kind |
/// |---|---|---|---|
/// | held | keep one image of their vertices each | any | none: the image, cut where its plan does not hold it after all |
/// | held | part, or the edge is a ring | one is open, or the angle changes its sign between two | [`EdgeKind::Bisector`] |
/// | not held | any | one whose images part is open, or the angle changes its sign between two | [`EdgeKind::Bisector`] |
/// | any other | | | [`EdgeKind::Sharp`] |
///
/// The pieces of a round close at the ends of their edge, where they are tangent to its supports. Two planes creased by
/// 0.003 rad part at the ends as in the middle, and their crossing is determined.
///
/// # Cost
/// [`crease_places`] either way, per place two normals and the second derivatives of both surfaces, and [`parted_by`]
/// where the tolerance of the edge leaves the crossing open at a place; between two planes two normals of one place.
pub(super) fn crease_kind(
    edge: EdgeRef<'_>,
    lanes: [LaneRef<'_>; 2],
    [a, b]: [&Moving; 2],
    places: &[PlaceImages],
) -> Option<EdgeKind> {
    let closes = edge.start().is_some()
        && [places.first(), places.last()]
            .iter()
            .all(|end| end.is_some_and(PlaceImages::agree));
    // Where the distance at a place exceeds the sum of its terms at what a plan may hold, one of them exceeds it.
    let unheld = |lanes: [LaneRef<'_>; 2], moving: [&Moving; 2]| {
        crease_places(edge, lanes, moving).is_some_and(|places| {
            places
                .iter()
                .any(|place| exceeds_local_tolerance(place.off / CREASE_PLAN_TERMS))
        })
    };
    let held = !(unheld(lanes, [a, b]) && unheld([lanes[1], lanes[0]], [b, a]));
    if held && closes {
        return None;
    }
    // Where the images of a place agree, the crossing runs through that image however open it is.
    // Two planes have one angle and no curvature: one place tells of all, and nothing turns over.
    let is_flat = lanes
        .iter()
        .all(|lane| matches!(lane.face().surface(), Surface::Plane(_)));
    let asked = if is_flat { &places[..1] } else { places };
    let opens = |known: f64| {
        let mut parting = asked.iter().filter(|place| held || !place.agree());
        parting.any(|place| is_open_at(lanes, place.t, known))
    };
    // The tolerance of an edge bounds how far its lanes lie from it: a crossing it does not open, nothing measured does.
    let open =
        (!is_flat && turns_over(edge, lanes)) || (opens(floored_tolerance(edge.tolerance())) && opens(parted_by(edge)));
    Some(if open { EdgeKind::Bisector } else { EdgeKind::Sharp })
}

/// How far the two faces of `edge` are known to lie from each other along it, in mm: how far the curves of its lanes
/// lie from its own ([`AnalysisEdgeRef::deviation`]), at least the linear resolution. Not the tolerance of the edge,
/// which may be larger than what its faces need: an edge takes that of what it was knitted or trimmed with, and its
/// faces meet along it as exactly as before.
///
/// # Cost
/// That of [`AnalysisEdgeRef::deviation`].
pub(super) fn parted_by(edge: EdgeRef<'_>) -> f64 {
    floored_tolerance(edge.deviation())
}

/// The sine of the angle between two faces at which the crossing of their offsets begins to be determined, where the
/// faces are known to `known` ([`parted_by`]): they part by that over the largest local tolerance
/// ([`first_order_reach`](pm_numerics::first_order_reach)). At a smaller one the curve found as their crossing may lie
/// farther from the true one than a body holds.
pub(super) fn open_sine(known: f64) -> f64 {
    known / MAX_LOCAL_TOL
}

/// Whether the crossing of the offsets of the two faces of `lanes`, the two lanes of an edge, by one distance is open
/// at the place `t` of the edge: they part so slowly across it that they stay within `known`, how far the faces are
/// known ([`parted_by`]), of each other farther than the largest local tolerance ([`crossing_zone`], with the sine of
/// the angle between them and the difference of their curvatures across the edge).
///
/// # Cost
/// Two normals, a tangent and the second derivatives of both surfaces.
pub(super) fn is_open_at(lanes: [LaneRef<'_>; 2], t: f64, known: f64) -> bool {
    let [na, nb] = lanes.map(|lane| OrientedLaneRef::normal(lane, t));
    let sine = na.cross(nb).length();
    // The lanes run against each other: the curvatures across them add up to how the faces part.
    let bends = lanes.map(|lane| lane.normal_curvature_across(t));
    let parting = bends[0].zip(bends[1]).map_or(0.0, |(a, b)| a + b);
    match crossing_zone(MAX_LOCAL_TOL, sine, parting, known) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// Whether the two faces of `lanes`, the lanes of `edge`, are tangent between two of its places ([`EDGE_PLACES`] parts
/// with both ends), where the angle between them changes its sign.
///
/// # Cost
/// Per place two normals and a tangent.
fn turns_over(edge: EdgeRef<'_>, lanes: [LaneRef<'_>; 2]) -> bool {
    let (mut opens, mut closes) = (false, false);
    for t in part_bounds(edge.t0(), edge.t1(), EDGE_PLACES) {
        let [na, nb] = lanes.map(|lane| OrientedLaneRef::normal(lane, t));
        let Some(along) = lanes[0].tangent(t).normalized() else {
            continue;
        };
        match classify(na.cross(nb).dot(along), ANGULAR_RESOLUTION) {
            Comparison::Greater => opens = true,
            Comparison::Less => closes = true,
            Comparison::Within => {}
        }
    }
    opens && closes
}

/// Whether `edge` is a crease ([`is_crease`]) between two faces of the skin (`index` by their IDs) under `moving`.
///
/// # Cost
/// O(lanes of the edge · log faces).
pub(super) fn is_crease_in(edge: EdgeRef<'_>, index: &BTreeMap<FaceId, usize>, moving: &[Moving]) -> bool {
    match lanes_in(edge, index).as_slice() {
        [first, second] => {
            let faces = [first, second].map(|lane| index[&lane.face().id()]);
            faces[0] != faces[1] && is_crease(edge, [&moving[faces[0]], &moving[faces[1]]])
        }
        _ => false,
    }
}

/// Holds on each face of `edge`, an edge between two faces with one distance ([`share_a_distance`]) that is its image,
/// the feet of the image under the other face ([`crease_places`]), as [`Needed::hold_beside`] holds the points of a
/// sharp edge, with the room of how far the two images of a place lie apart: where the faces open towards the offset
/// the new edge lies beyond the old one on the continuation of the face it is not the image under, which grows to it.
/// That is so across a crease ([`is_crease`]), and across an edge stored as smooth whose faces turn a little. Nothing
/// where the two images agree within the linear resolution at every place, and for an image edge of another kind.
///
/// # Cost
/// Two images per place; where they part, [`crease_places`] either way, and per place a box of a curve in the
/// parameter plane.
pub(super) fn hold_parted_image(
    edge: EdgeRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    needed: &mut [Needed],
) {
    let [first, second] = lanes_in(edge, index)[..] else {
        return;
    };
    let lanes = [first, second];
    let faces = lanes.map(|lane| index[&lane.face().id()]);
    if faces[0] == faces[1] || !share_a_distance(faces.map(|face| &moving[face])) {
        return;
    }
    let part = |t: f64| {
        let [a, b] = [0, 1].map(|k| moving[faces[k]].image_of(lanes[k].pcurve().eval(t)));
        classify(a.dist(b), LINEAR_RESOLUTION) == Comparison::Greater
    };
    if !part_bounds(edge.t0(), edge.t1(), EDGE_PLACES).any(part) {
        return;
    }
    for (from, onto) in [(0, 1), (1, 0)] {
        let lanes = [lanes[from], lanes[onto]];
        let Some(places) = crease_places(edge, lanes, [&moving[faces[from]], &moving[faces[onto]]]) else {
            continue;
        };
        let room = places.iter().fold(0.0, |most, place| {
            larger_exact(
                most,
                place.apart,
                "distances between two images of a place, the largest of which is the room; a tie changes nothing",
            )
        });
        let carried = moving[faces[onto]].carry.pcurve(lanes[1].pcurve());
        needed[faces[onto]].hold_beside(&carried, (edge.t0(), edge.t1()), |place| Some(places[place].foot), room);
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::MAX_LOCAL_TOL;

    use super::*;
    use crate::skin::SkinError;
    use crate::skin::beside::Reaching;
    use crate::skin::edge::{KnownPoints, edge_plan};
    use crate::skin::image::FaceImage;
    use crate::skin::needed::face_plan;
    use crate::skin::plan::FacePlan;

    #[test]
    fn a_place_is_a_shared_touch_where_both_faces_have_one_normal_and_take_one_offset() {
        // The walls beside the ridge of a column become tangent at its ends and open between them.
        let mut world = World::new();
        let (_, ridge) = crate::skin_tests::ridged_column(&mut world, 2.0);
        let edge = world.edge(ridge);
        let lanes: Vec<LaneRef<'_>> = edge.lanes().collect();
        let lanes: [LaneRef<'_>; 2] = lanes.try_into().expect("an edge between two walls");
        let shared = |by: [f64; 2]| -> Vec<bool> {
            let [a, b] = [0, 1].map(|k| Moving::of(lanes[k].face(), &FaceImage::offset(by[k])));
            let (places, room) = PlaceImages::along(edge, lanes, [&a, &b]);
            let touches =
                |place: &PlaceImages| place.is_shared_touch(edge.is_smooth(), [&a, &b], room, edge.tolerance());
            places.iter().map(touches).collect()
        };
        let one = shared([-1.0, -1.0]);
        assert!(one[0] && one[EDGE_PLACES], "the ends: {one:?}");
        assert!(
            !one[1..EDGE_PLACES].contains(&true),
            "between them the walls cross: {one:?}"
        );
        assert!(
            !shared([-1.0, -2.0]).contains(&true),
            "the images of one place lie apart"
        );
        // With both walls at rest nothing measures an angle, and the edge is no smooth one.
        assert!(!shared([0.0, 0.0]).contains(&true));
    }

    #[test]
    fn a_crossing_determined_along_an_edge_stays_one_whatever_tolerance_the_edge_has_taken() {
        // A plane against a patch, 10 long: from 0.012 rad to 0.8 rad, where the crossing is determined all along, and
        // from −0.0005 rad to 0.0005 rad, where the angle passes zero. The tolerance of an edge knitted to a coarser
        // one says nothing of how its faces lie, which meet along it exactly. Over 5 the images of the second part at
        // its ends by 0.0025, more than an edge may be off, so it has a side over the distance.
        let distance = 5.0;
        for (rise, kind) in [([0.12, 10.0], EdgeKind::Sharp), ([-0.005, 0.005], EdgeKind::Bisector)] {
            for tol in [LINEAR_RESOLUTION, 0.1 * MAX_LOCAL_TOL] {
                let mut world = World::new();
                let sheet = crate::thicken_tests::ground_and_patch(&mut world, rise);
                let edge = world.body(sheet).edges().find(|edge| edge.lanes().count() == 2);
                let edge = edge.expect("the fold").id();
                world.edge_mut(edge).raise_tol(tol);
                let edge = world.edge(edge);
                let faces: Vec<FaceId> = world.body(sheet).faces().map(|f| f.id()).collect();
                let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
                let moving: Vec<Moving> = faces
                    .iter()
                    .map(|&f| Moving::of(world.face(f), &FaceImage::offset(distance)))
                    .collect();
                assert_eq!(kind_along(edge, &index, &moving), Some(kind), "{rise:?} at {tol}");
            }
        }
    }

    #[test]
    fn a_crease_cut_before_its_plan_is_one_its_plan_does_not_hold() {
        // The bands of a course from 1 to 2 and back, creased by up to 0.083 rad and closed at the ends of their edge,
        // offset outwards: the image under either band lies off the exact offset of the other by about
        // d · (1 − cos 0.083) in the middle. At the distance where that first exceeds four times what a plan may hold,
        // either way, the crease is cut before a plan, and just below it is not; just above it, the plan of the image
        // made anyway does not hold it. Measured: the bound is reached at d = 1.1678, where the plan holds the image to
        // 4.0003·10⁻³, the distance at the places itself.
        let (world, body, edge) = crate::blend_tests::creased_bands();
        let edge = world.edge(edge);
        let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
        let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
        let lanes = lanes_in(edge, &index);
        let lanes = [lanes[0], lanes[1]];
        let of = [0, 1].map(|k| index[&lanes[k].face().id()]);
        let moving_by = |distance: f64| -> Vec<Moving> {
            faces
                .iter()
                .map(|&f| Moving::of(world.face(f), &FaceImage::offset(distance)))
                .collect()
        };
        // The largest distance at a place of the image from the other offset, the smaller of the two ways.
        let off = |moving: &[Moving]| {
            let largest = |lanes: [LaneRef<'_>; 2], pair: [usize; 2]| {
                let places = crease_places(edge, lanes, [&moving[pair[0]], &moving[pair[1]]]).expect("the feet");
                places.iter().fold(0.0, |most, place| {
                    larger_exact(most, place.off, "distances, the largest of which counts")
                })
            };
            largest(lanes, of).min(largest([lanes[1], lanes[0]], [of[1], of[0]]))
        };
        let bound = CREASE_PLAN_TERMS * MAX_LOCAL_TOL;
        let (mut below, mut above) = (0.1, 3.0);
        assert!(off(&moving_by(below)) < bound && off(&moving_by(above)) > bound);
        while above - below > 1e-4 * above {
            let middle = 0.5 * (below + above);
            if off(&moving_by(middle)) > bound {
                above = middle;
            } else {
                below = middle;
            }
        }
        let kind = |distance: f64| {
            let moving = moving_by(distance);
            let (places, _) = PlaceImages::along(edge, lanes, [&moving[of[0]], &moving[of[1]]]);
            crease_kind(edge, lanes, [&moving[of[0]], &moving[of[1]]], &places)
        };
        assert_eq!(kind(below), None, "below the bound at {below}");
        assert_eq!(kind(above), Some(EdgeKind::Sharp), "above the bound at {above}");
        // The plan of the image at the distance above: the two offsets over the faces and the feet of the image, as
        // the plan of a skin holds them, and the image on them.
        let moving = moving_by(above);
        let mut needed: Vec<Needed> = moving.iter().map(Needed::of).collect();
        hold_parted_image(edge, &index, &moving, &mut needed);
        let plans: Vec<(FaceId, FacePlan)> = faces
            .iter()
            .enumerate()
            .map(|(k, &f)| {
                (
                    f,
                    face_plan(f, &moving[k], &needed[k]).expect("an offset over the face"),
                )
            })
            .collect();
        let along = Reaching { edge, grown: None };
        let planned = edge_plan(
            along,
            &lanes,
            EdgeKind::Image,
            &index,
            &plans,
            KnownPoints::default(),
            false,
        );
        match planned {
            Ok(planned) => {
                let tol = planned.edges.iter().fold(0.0, |most, (_, plan)| {
                    larger_exact(most, plan.tol, "tolerances, the largest of which is held")
                });
                assert!(
                    exceeds_local_tolerance(tol),
                    "the plan holds the image to {tol} at {above}"
                );
            }
            Err(error) => assert_eq!(error, SkinError::EdgeLost(edge.id()), "no curve of the feet at {above}"),
        }
    }

    #[test]
    fn the_image_of_an_edge_without_a_side_is_planned_beside_a_surface_that_ends_at_the_edge() {
        // Two walls that open by 3·10⁻⁴ towards the offset: over 2 the images of their edge part by 6·10⁻⁴, and the
        // image under either lies beyond the end of the other. Where the region of the offset of one wall holds the
        // image, the edge is known to the second order, whichever wall it is; where both offsets end at the edge, it is
        // on neither.
        let (angle, distance) = (3e-4, 2.0);
        let mut world = World::new();
        let body = crate::skin_tests::creased_walls(&mut world, angle);
        let edge = world.body(body).edges().find(|e| e.lanes().count() == 2);
        let edge = edge.expect("the crease");
        let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
        let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
        let moving: Vec<Moving> = faces
            .iter()
            .map(|&f| Moving::of(world.face(f), &FaceImage::offset(distance)))
            .collect();
        assert_eq!(kind_along(edge, &index, &moving), Some(EdgeKind::Image));
        let ends: Vec<Needed> = moving.iter().map(Needed::of).collect();
        let mut holds: Vec<Needed> = moving.iter().map(Needed::of).collect();
        hold_parted_image(edge, &index, &moving, &mut holds);
        let planned = |held: [bool; 2]| {
            let plans: Vec<(FaceId, FacePlan)> = (0..2)
                .map(|k| {
                    let needed = if held[k] { &holds[k] } else { &ends[k] };
                    (faces[k], face_plan(faces[k], &moving[k], needed).expect("an offset"))
                })
                .collect();
            let along = Reaching { edge, grown: None };
            let lanes = lanes_in(edge, &index);
            edge_plan(
                along,
                &lanes,
                EdgeKind::Image,
                &index,
                &plans,
                KnownPoints::default(),
                false,
            )
        };
        for held in [[true, true], [true, false], [false, true]] {
            let tol = planned(held).expect("the image").edges[0].1.tol;
            assert!(tol < 2.0 * LINEAR_RESOLUTION, "{held:?}: {tol}");
        }
        assert_eq!(planned([false, false]).map(|_| ()), Err(SkinError::EdgeLost(edge.id())));
    }
}
