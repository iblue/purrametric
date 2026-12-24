//! Mitres: where the offsets of the faces around a vertex end beside an edge whose faces part.
//!
//! Every point of the offset of faces lies above them: at the distance on a normal of a face, or, over an edge whose
//! faces part on that side, on the offsets of both faces, each run on until they meet in the new edge. So the new edge
//! between two faces that part is as long as the old one where nothing goes on beyond its end: it ends in the plane
//! across the old edge at the vertex, at its **tip**, and what stands over the edge there, in that plane, is its
//! **mitre**. No edge beside it runs on beyond its end, and nothing is asked of a face or of a curve there but the strip
//! up to the new edge.
//!
//! Nothing goes on beyond the end of an edge at two kinds of vertex:
//!
//! * At a vertex of the boundary of a sheet. The offset of a face ends at the image of its boundary edge, and the mitre
//!   is bounded by the ends of the normals of the two faces, the tip and the vertex.
//! * At the end of a step, a smooth edge whose faces move by different distances. The step face ends there with the
//!   normal of the vertex, in a ruling between the images of the vertex on its two faces. Both edges of the face across
//!   from the step run through the vertex in one line, so their mitres lie in one plane; the ruling closes them.
//!
//! The corners around the vertex are a fan ([`super::split::Around`]): an open one from the boundary edge at which the
//! first face begins to the one at which the last ends, a closed one opened at the step. Between two corners that follow
//! each other lies an edge:
//!
//! | The edge at the vertex | What ends it |
//! |---|---|
//! | its faces have one normal there | the image of the vertex, which both faces share |
//! | its faces part: the tip lies beyond the edge, seen from either face | the tip; each face ends in the plane across the edge from there on, up to its image of the vertex or to the tip of its other edge where that lies in the same plane |
//! | its faces cut into each other: the tip lies before the edge | at the boundary of a sheet the tip, where the edge is alone between two flat boundary edges; otherwise this rule gives no end |
//!
//! At the boundary of a sheet a boundary edge is **flat** beside such an edge where it and the normals of its face along
//! it lie in the plane across that edge. The side over it is that plane then, its image runs through the tip, and the
//! free edge of the face would run along it: the image ends at the tip, and the face has no corner at the image of the
//! vertex.
//!
//! | Boundary edges at the two ends of a mitre | The faces in its plane |
//! |---|---|
//! | none is flat | the mitre, a face of its own |
//! | one is flat, its image runs on to the tip (the boundary edge leaves the vertex on the side of its face) | the side over that boundary edge takes the mitre into its face |
//! | one is flat, its image ends before its end (the boundary edge leaves the vertex on the side of the mitre) | the side lies on its half of the mitre, facing it: the half beyond the line from the vertex to the tip is left, a face of its own |
//! | both are flat | the two sides, which meet in the line from the vertex to the tip |
//!
//! At the end of a step the two tips lie on the offset of the face across from it, in the plane across its edges. Where
//! each lies as seen from the image of the vertex on the face beside it decides:
//!
//! | The two tips | What ends the step |
//! |---|---|
//! | none before its edge, one beyond it | the ruling; the mitre beyond it is a face of its own |
//! | the same, and the step face lies in the plane of the mitre | the offset of the face across from it, up to which the images of the step run on ([`super::step`]): the step face takes the mitre |
//! | none beyond its edge | the offset of the face across from it, which cuts the step face ([`super::step`]) |
//! | one beyond its edge and one before | not covered by this rule |

use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::LiftedCurve;
use pm_geometry::{Carrier, Curve, CurveEval, Line, Plane, Surface};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_parameters, floored_tolerance, larger_exact,
    larger_tolerance, part_bounds,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeId, FaceId, Facing, LaneRef, VertexId};

use super::step::{StepEdge, StepPlan, section_between};
use super::{
    Corner, CornerPlan, EDGE_PLACES, EdgeKind, EdgePlan, FacePlan, Gaps, Hang, Image, KnownEdges, Moving, Node,
    PlacedEnds, SkinError, VertexPlan, corner_images, own_end, place,
};
use crate::ruled::on_side;

/// The mitre over an edge at a vertex, or over two edges that run through the vertex in one line: what lies in the
/// plane across them there between the offsets of their faces and the vertex, or the ruling that ends a step.
///
/// Invariant: at least two points, each joined to the next by a new edge of one face in the plane. Established by
/// [`mitred_plan`].
pub(crate) struct Mitre {
    /// The edge between two faces that part it stands over, the first of two in the order of the fan.
    pub(crate) edge: EdgeId,
    /// The plane across that edge at the vertex; its normal points away from the edge, out of the wall over it.
    pub(crate) across: Plane,
    /// The points of the vertex around the mitre in the order of the fan, by their indices: the end of the normal of
    /// the first face, the tips, and the end of the normal of the last face, without the one of a flat boundary edge.
    pub(crate) points: Vec<usize>,
    /// The new edges from each of those points to the next, by their indices among the new edges of the vertex.
    pub(crate) edges: Vec<usize>,
    /// What closes it from the last of its points to the first.
    pub(crate) closed: Closed,
}

/// What closes a mitre beside the offsets of the faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Closed {
    /// The vertex of the boundary it stands at, with a normal to each of its two ends.
    AtVertex,
    /// The side over the flat boundary edge at this end of the fan, which takes the mitre into its face: 0 the first,
    /// 1 the last.
    BySide(usize),
    /// The ruling that ends the step at the vertex, by its index among the new edges of the vertex.
    ByRuling(usize),
}

/// What ends the new edge between two corners of a fan that follow each other ([`joints`]).
pub(super) enum Joint {
    /// The image of the vertex on both faces.
    Shared,
    /// The tip.
    Tip {
        point: Vec3,
        /// The plane across the edge at the vertex; its normal points away from the edge.
        across: Plane,
        /// Where the tip lies in this plane, seen from the image of the vertex on the face before the edge and on the
        /// one after it: on the side of the face (`Greater`), beyond the edge (`Less`), or over it (`Within`).
        into: [Comparison; 2],
    },
}

/// Where the image of a flat boundary edge ends.
#[derive(Clone, Copy)]
struct Flat {
    /// The parameter of the tip on the image.
    at: f64,
    /// Whether the image runs on beyond the end of the boundary edge to the tip; it ends before that end otherwise.
    runs_on: bool,
}

/// Where the offsets of the faces around a vertex end by the rule of the module, found before any new edge.
///
/// Invariant: an image of the vertex per corner of the fan and a joint per two corners that follow each other, in the
/// order of the fan. An edge whose faces cut into each other is the only one, between two flat boundary edges. At the
/// end of a step the fan begins with the lane of the step that arrives at the vertex and ends with the one that leaves
/// it, and has exactly two tips, of the two edges of one face, in one plane. Established by [`rim_ends`] and
/// [`step_ends`].
pub(super) struct FanEnds<'w> {
    corners: Vec<Corner<'w>>,
    images: Vec<Vec3>,
    joints: Vec<Joint>,
    /// Per end of the fan where the image of its boundary edge ends if it is flat; it ends at the image of the vertex
    /// otherwise.
    flat: [Option<Flat>; 2],
    /// The step at which a closed fan is opened; none at the boundary of a sheet.
    step: Option<EdgeId>,
}

impl FanEnds<'_> {
    /// Whether the face of the corner at `k` ends between the tips of its two edges, in the one plane across both.
    fn joins_tips(&self, k: usize) -> bool {
        self.step.is_some()
            && [k.checked_sub(1), Some(k)]
                .iter()
                .all(|joint| matches!(joint.and_then(|j| self.joints.get(j)), Some(Joint::Tip { .. })))
    }
}

/// What ends the new edges between the corners `corners` of a fan at the vertex of `node`, each between two that follow
/// each other, with the images `images` of the vertex on their faces: the image where it is one on both faces, the
/// point of the new edge in the plane across the old one there (`known`) for an edge whose faces have different
/// normals. None where an edge between two corners is a step, or a gap draws another edge into it or it into another,
/// where the images on faces with one normal differ, or the offsets do not meet in the plane across the edge.
///
/// # Preconditions
/// An image per corner; the corners follow each other around the one vertex of `node`.
///
/// # Cost
/// Per edge between two corners two tangents and a normal.
pub(super) fn joints(
    node: &Node<'_>,
    corners: &[Corner<'_>],
    images: &[Vec3],
    gaps: &Gaps,
    known: KnownEdges<'_>,
) -> Option<Vec<Joint>> {
    let KnownEdges { kinds, places, .. } = known;
    let mut joints = Vec::with_capacity(corners.len());
    for (pair, images) in corners.windows(2).zip(images.windows(2)) {
        let edge = pair[0].out.edge();
        if gaps.kept_of(edge.id()) != edge.id() || gaps.drawn_into(edge.id()).is_some() {
            return None;
        }
        let tol = node.tolerance() + edge.tolerance();
        let place = match kinds[&edge.id()] {
            EdgeKind::Image => None,
            EdgeKind::Sharp => Some(places[&edge.id()][own_end(pair[0].out, false) * EDGE_PLACES]?),
            EdgeKind::Step | EdgeKind::Slide(_) => return None,
        };
        let Some(place) = place.filter(|place| !place.tangent) else {
            if !images[0].coincides(images[1], tol) {
                return None;
            }
            joints.push(Joint::Shared);
            continue;
        };
        // How far the tip lies from the image of the vertex into each of the two faces.
        let ends = [(pair[0].out, false), (pair[1].into, true)];
        let into = [0, 1].map(|k| {
            let (lane, entering) = ends[k];
            let inward = lane.inward(end_of(lane, entering)).normalized()?;
            Some(classify((place.position - images[k]).dot(inward), tol))
        });
        let lane = pair[0].out;
        let at = end_of(lane, false);
        // The lane leaves the vertex along the edge: against it lies what is beyond the edge.
        let across = Plane::across(
            edge.curve().eval(at),
            -lane.tangent(at),
            OrientedLaneRef::normal(lane, at),
        )?;
        joints.push(Joint::Tip {
            point: place.position,
            across,
            into: [into[0]?, into[1]?],
        });
    }
    Some(joints)
}

/// The ends of the offsets at the vertex of `node`, one of the boundary of a sheet, by the rule of the module, from the
/// images of the vertex and the points of the new edges beside it (`known`). None where the rule gives none: [`joints`]
/// has none, or the faces of an edge cut into each other there between boundary edges that are not both flat.
///
/// # Preconditions
/// `corners` are an open fan around the one vertex of `node`, in its order.
///
/// # Cost
/// Per corner its image of the vertex, [`joints`], and per boundary edge beside a tip [`EDGE_PLACES`] + 1 points of the
/// edge and of its image and one foot on the image.
pub(super) fn rim_ends<'w>(
    node: &Node<'w>,
    corners: &[Corner<'w>],
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    known: KnownEdges<'_>,
) -> Option<FanEnds<'w>> {
    let images: Vec<Vec3> = corner_images(corners, index, moving)
        .into_iter()
        .map(|(image, _)| image)
        .collect();
    let mut joints = joints(node, corners, &images, gaps, known)?;
    let mut cut = false;
    for joint in &mut joints {
        let Joint::Tip { into, .. } = joint else { continue };
        match into {
            // The tip is the image of the vertex on both faces.
            [Comparison::Within, Comparison::Within] => *joint = Joint::Shared,
            [Comparison::Less, Comparison::Less | Comparison::Within] | [Comparison::Within, Comparison::Less] => {}
            [Comparison::Greater, Comparison::Greater | Comparison::Within]
            | [Comparison::Within, Comparison::Greater] => cut = true,
            [Comparison::Less, Comparison::Greater] | [Comparison::Greater, Comparison::Less] => return None,
        }
    }
    let ends = [
        (corners[0].into, true, joints.first()),
        (corners[corners.len() - 1].out, false, joints.last()),
    ];
    let flat = ends.map(|(lane, entering, joint)| match joint {
        Some(Joint::Tip { point, across, .. }) => {
            flat_beside(node, lane, entering, &moving[index[&lane.face().id()]], across, *point)
        }
        Some(Joint::Shared) | None => None,
    });
    if cut && !(joints.len() == 1 && flat.iter().all(Option::is_some)) {
        return None;
    }
    Some(FanEnds {
        corners: corners.to_vec(),
        images,
        joints,
        flat,
        step: None,
    })
}

/// The ends of the offsets at the vertex of `node`, at which one step ends, by the rule of the module, from the images of
/// the vertex and the points of the new edges beside it (`known`). None where the rule gives none: another number of
/// steps ends there, [`joints`] has none, there are not two tips of the two edges of one face in one plane, a tip lies
/// before its edge or none beyond it, or the step face lies in the plane of the mitre.
///
/// # Preconditions
/// `corners` are a closed fan around the one vertex of `node`, in its order.
///
/// # Cost
/// That of [`joints`], and [`side_lies_in`] for the step on each of its faces.
pub(super) fn step_ends<'w>(
    node: &Node<'w>,
    corners: &[Corner<'w>],
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    known: KnownEdges<'_>,
) -> Option<FanEnds<'w>> {
    let is_step = |corner: &Corner<'_>| known.kinds.get(&corner.into.edge().id()) == Some(&EdgeKind::Step);
    let first = corners.iter().position(is_step)?;
    if corners.iter().filter(|corner| is_step(corner)).count() > 1 {
        return None;
    }
    let corners: Vec<Corner<'w>> = corners[first..].iter().chain(&corners[..first]).copied().collect();
    let images: Vec<Vec3> = corner_images(&corners, index, moving)
        .into_iter()
        .map(|(image, _)| image)
        .collect();
    let joints = joints(node, &corners, &images, gaps, known)?;
    let mut tips = joints.iter().enumerate().filter_map(|(k, joint)| match joint {
        Joint::Tip { point, across, into } => Some((k, *point, across, into)),
        Joint::Shared => None,
    });
    let (Some((k, tip, across, into)), Some((l, other_tip, other, other_into)), None) =
        (tips.next(), tips.next(), tips.next())
    else {
        return None;
    };
    // Seen from the two faces of the step, which lie on the far sides of the face between the two edges.
    match [into[0], other_into[1]] {
        [Comparison::Less, Comparison::Less | Comparison::Within] | [Comparison::Within, Comparison::Less] => {}
        [Comparison::Within, Comparison::Within] | [Comparison::Greater, _] | [_, Comparison::Greater] => return None,
    }
    // The two edges leave the vertex to opposite sides of one plane.
    let from = node.vertices()[0].point();
    let reach = larger_exact(
        tip.dist(from),
        other_tip.dist(from),
        "distances of the two tips from the vertex, over the larger of which the planes have to agree",
    );
    let (normal, against) = (across.frame().z(), -other.frame().z());
    if l != k + 1 || !Vec3::is_same_direction_within(normal, against, reach, node.tolerance()) {
        return None;
    }
    let tol = larger_tolerance(node.tolerance(), corners[0].into.edge().tolerance());
    let step_faces = [corners[0].into, corners[corners.len() - 1].out];
    if step_faces
        .iter()
        .all(|&lane| side_lies_in(lane, &moving[index[&lane.face().id()]], across, tol))
    {
        return None;
    }
    let step = corners[0].into.edge().id();
    Some(FanEnds {
        corners,
        images,
        joints,
        flat: [None; 2],
        step: Some(step),
    })
}

/// The parameter of the edge of `lane` at the vertex the lane ends at (`entering`) or starts at.
fn end_of(lane: LaneRef<'_>, entering: bool) -> f64 {
    let edge = lane.edge();
    [edge.t0(), edge.t1()][own_end(lane, entering)]
}

/// The image of the edge of `lane` on the offset of its face `of`.
fn image_along<'a>(lane: LaneRef<'_>, of: &'a Moving) -> LiftedCurve<'a> {
    LiftedCurve {
        carrier: Carrier {
            surface: &of.surface,
            pcurve: of.carry.pcurve(lane.pcurve()),
        },
        lift: of.signed,
    }
}

/// Whether the edge of `lane` and its image on the offset of its face `of` lie in the plane `across` within `tol`, and
/// with them the side between the two: at [`EDGE_PLACES`] parts of the edge.
///
/// # Cost
/// [`EDGE_PLACES`] + 1 points of the edge and as many of its image.
pub(super) fn side_lies_in(lane: LaneRef<'_>, of: &Moving, across: &Plane, tol: f64) -> bool {
    let edge = lane.edge();
    let image = image_along(lane, of);
    part_bounds(edge.t0(), edge.t1(), EDGE_PLACES).all(|t| {
        across.holds(edge.curve().eval(t), tol) && image.point(t).is_some_and(|(point, _)| across.holds(point, tol))
    })
}

/// Where the image of the boundary edge of `lane`, a lane of the face `of` that ends at the vertex of `node`
/// (`entering`) or starts there, ends at `tip`, the end of the new edge beside it in the plane `across` that edge: where
/// the boundary edge is flat beside it, that is where it and its image lie in the plane ([`side_lies_in`]), and its
/// image, run on where it has to, holds the tip and lies in the plane between it and its own end. None where it is
/// not flat.
///
/// # Cost
/// [`side_lies_in`] and one foot on the image.
fn flat_beside(
    node: &Node<'_>,
    lane: LaneRef<'_>,
    entering: bool,
    of: &Moving,
    across: &Plane,
    tip: Vec3,
) -> Option<Flat> {
    let tol = larger_tolerance(node.tolerance(), lane.edge().tolerance());
    if !side_lies_in(lane, of, across, tol) {
        return None;
    }
    let image = image_along(lane, of);
    let from = end_of(lane, entering);
    let (at, foot) = image.foot_of(tip, from).ok()?;
    let between = image.point((from + at) / 2.0);
    if !(foot.coincides(tip, tol) && between.is_some_and(|(point, _)| across.holds(point, tol))) {
        return None;
    }
    let runs_on = match compare_parameters(at, from) {
        Comparison::Greater => own_end(lane, entering) == 1,
        Comparison::Less => own_end(lane, entering) == 0,
        Comparison::Within => return None,
    };
    Some(Flat { at, runs_on })
}

/// The new points of the vertex of `node` ([`VertexPlan`]) where its corners end as `ends` tell: the tips and the images
/// of the vertex, each new edge with its parameter at its end, the new edges of the faces in the planes across the edges
/// that part, at the end of a step its ruling, and the mitres those bound.
///
/// # Preconditions
/// `ends` are those of the vertex ([`rim_ends`], [`step_ends`]); `faces` (`index` by their IDs) and `edges` the plans of
/// the same skin.
///
/// # Errors
/// [`SkinError::EdgeLost`] with a new edge that does not run through its end; [`SkinError::VertexSplits`] where a face
/// has no section with the plane across an edge between the points it ends at; [`SkinError::Steps`] with a step whose
/// two images end at one point.
///
/// # Cost
/// Per new edge its foot at the vertex; per edge in the plane of a mitre the line between its points on the offset of
/// the face, or the section of the offset with the plane ([`section_between`]).
pub(super) fn mitred_plan(
    node: &Node<'_>,
    ends: &FanEnds<'_>,
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<Image, &EdgePlan>,
    steps: &BTreeSet<EdgeId>,
) -> Result<VertexPlan, SkinError> {
    let corners = &ends.corners;
    let mut placed = PlacedEnds::default();
    let mut end_at =
        |key: (Image, usize), point: Vec3, known: Option<f64>| placed.end(node, edges[&key.0], key, point, known);
    // The first and the last edge of the fan are images. They end at the image of the vertex, or, where they are flat,
    // at the tip beside them.
    let last = corners.len() - 1;
    let outer = [
        (corners[0].ends(steps, gaps)[0], ends.images[0], ends.joints.first()),
        (
            corners[last].ends(steps, gaps)[1],
            ends.images[last],
            ends.joints.last(),
        ),
    ];
    for ((key, image, joint), flat) in outer.into_iter().zip(ends.flat) {
        match (joint, flat) {
            (Some(Joint::Tip { point, .. }), Some(flat)) => end_at(key, *point, Some(flat.at))?,
            _ => end_at(key, image, edges[&key.0].own_end(key.1))?,
        }
    }
    for (i, joint) in ends.joints.iter().enumerate() {
        let key = corners[i].ends(steps, gaps)[1];
        match joint {
            Joint::Tip { point, .. } => end_at(key, *point, None)?,
            Joint::Shared => end_at(key, ends.images[i], edges[&key.0].own_end(key.1))?,
        }
    }
    let PlacedEnds { mut points, on } = placed;
    // From the end of the edge that arrives each face goes to the end of the edge that leaves: over its image of the
    // vertex, along its sections with the planes across the two edges, or straight between two tips in one plane.
    let mut new: Vec<CornerPlan> = Vec::new();
    // Per face the new edge it has in the plane across the edge that arrives and in the one across the edge that leaves.
    let mut beside: Vec<[Option<usize>; 2]> = Vec::with_capacity(corners.len());
    let splits = SkinError::VertexSplits(node.id());
    for (i, corner) in corners.iter().enumerate() {
        let [from, to] = corner.ends(steps, gaps).map(|key| on[&key].0);
        if from == to {
            beside.push([None; 2]);
            continue;
        }
        let mut section = |a: usize, b: usize, joint: Option<&Joint>, points: &[(Vec3, f64)]| {
            if a == b {
                return Ok(None);
            }
            let Some(Joint::Tip { across, .. }) = joint else {
                return Err(splits);
            };
            let tol = larger_tolerance(points[a].1, points[b].1);
            let offset = &faces[index[&corner.face]].1;
            let plane = Surface::Plane(*across);
            let section = section_between(offset, &plane, points[a].0, points[b].0, tol).ok_or(splits)?;
            new.push(CornerPlan {
                ends: if section.reversed { [b, a] } else { [a, b] },
                curve: section.curve,
                range: section.range,
                faces: vec![(corner.face, Hang::After(corner.into.id()), section.pcurve)],
                steps: Vec::new(),
                tol: section.tol,
            });
            Ok(Some(new.len() - 1))
        };
        let (arrives, leaves) = (i.checked_sub(1).map(|before| &ends.joints[before]), ends.joints.get(i));
        beside.push(if ends.joins_tips(i) {
            [section(from, to, leaves, &points)?; 2]
        } else {
            let image = place(&mut points, ends.images[i], node.tolerance());
            [
                section(from, image, arrives, &points)?,
                section(image, to, leaves, &points)?,
            ]
        });
    }
    let ruling = match ends.step {
        None => None,
        Some(step) => {
            let ends = [
                on[&corners[0].ends(steps, gaps)[0]].0,
                on[&corners[last].ends(steps, gaps)[1]].0,
            ];
            let [(from, own), (to, other)] = ends.map(|k| points[k]);
            let (line, length) = Line::from_to(from, to).ok_or(SkinError::Steps(step))?;
            new.push(CornerPlan {
                ends,
                curve: Curve::Line(line),
                range: (0.0, length),
                faces: Vec::new(),
                steps: vec![step],
                tol: floored_tolerance(larger_tolerance(own, other)),
            });
            Some(new.len() - 1)
        }
    };
    let mut mitres: Vec<Mitre> = Vec::new();
    for (i, joint) in ends.joints.iter().enumerate() {
        let Joint::Tip { across, .. } = joint else {
            continue;
        };
        let key = corners[i].ends(steps, gaps)[1];
        let tip = on[&key].0;
        let other = |k: usize| new[k].ends[usize::from(new[k].ends[0] == tip)];
        if ends.joins_tips(i) {
            // The mitre over the edge before goes on over this one.
            let mitre = mitres.last_mut().expect("the edge before ends at a tip as well");
            let after = beside[i + 1][0];
            mitre.edges.extend(after);
            mitre.points.extend(after.map(other));
            continue;
        }
        let (before, after) = (beside[i][1], beside[i + 1][0]);
        // The flat boundary edge at an end of the fan beside this edge whose side runs on over the mitre.
        let taken = |end: usize| {
            let beside_it = if end == 0 { i == 0 } else { i + 1 == ends.joints.len() };
            beside_it && ends.flat[end].is_some_and(|flat| flat.runs_on)
        };
        let closed = match (ruling, [0, 1].into_iter().find(|&end| taken(end))) {
            (Some(ruling), _) => Closed::ByRuling(ruling),
            (None, Some(end)) => Closed::BySide(end),
            (None, None) => Closed::AtVertex,
        };
        mitres.push(Mitre {
            edge: key.0.edge(),
            across: *across,
            points: before
                .map(other)
                .into_iter()
                .chain([tip])
                .chain(after.map(other))
                .collect(),
            edges: [before, after].into_iter().flatten().collect(),
            closed,
        });
    }
    // Where both boundary edges are flat, no face has an edge in the plane of the mitre.
    mitres.retain(|mitre| !mitre.edges.is_empty());
    Ok(VertexPlan {
        points,
        on,
        corners: new,
        mitres,
    })
}

/// The face of `mitre` where a ruling closes it at the end of a step ([`Closed::ByRuling`], `ruling`), at the vertex
/// `vertex` with the plan `plan`: in its plane, bounded by the new edges of the faces there and the ruling, each run
/// against the face beside it. The faces run over the points of the mitre in their order.
///
/// # Errors
/// [`SkinError::VertexSplits`] where the mitre encloses no area or an edge of it does not lie in its plane.
///
/// # Cost
/// The curve of each of its edges in the plane.
pub(super) fn mitre_face(
    vertex: VertexId,
    plan: &VertexPlan,
    mitre: &Mitre,
    ruling: usize,
) -> Result<StepPlan, SkinError> {
    let splits = SkinError::VertexSplits(vertex);
    let corners: Vec<Vec3> = mitre.points.iter().map(|&k| plan.points[k].0).collect();
    let facing = match mitre.across.turn_of(&corners, LINEAR_RESOLUTION) {
        Comparison::Greater => Facing::Inward,
        Comparison::Less => Facing::Outward,
        Comparison::Within => return Err(splits),
    };
    let surface = Surface::Plane(mitre.across);
    // Each edge from the point the faces reach it at last to the one they reach it at first, the last edge first.
    let ways = mitre.edges.iter().zip(mitre.points.iter().skip(1)).rev();
    let first = mitre.points[0];
    let mut deviation = 0.0;
    let lanes = ways
        .chain([(&ruling, &first)])
        .map(|(&k, &from)| {
            let corner = &plan.corners[k];
            let direction = if corner.ends[0] == from {
                Direction::Along
            } else {
                Direction::Against
            };
            let (pcurve, off) = on_side(&surface, &corner.curve, corner.range, false).ok_or(splits)?;
            if classify(off, corner.tol) == Comparison::Greater {
                return Err(splits);
            }
            deviation = larger_tolerance(deviation, off);
            Ok((StepEdge::Corner(vertex, k), direction, pcurve))
        })
        .collect::<Result<_, SkinError>>()?;
    Ok(StepPlan {
        edge: mitre.edge,
        surface,
        facing,
        loops: vec![lanes],
        deviation,
    })
}
