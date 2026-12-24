//! The rim of a sheet: where the offset of its faces ends at a vertex of their boundary.
//!
//! Every point of the offset of a sheet lies above the sheet: at the distance on a normal of a face, or, over an edge
//! whose faces part on that side, on the offsets of both faces, each run on until they meet in the new edge. So the
//! offset of a face ends at the image of its boundary edge, and the new edge between two faces that part is as long as
//! the old one: it ends in the plane across the old edge at the vertex, at its **tip**. What stands over the edge there
//! is its **mitre**: the quadrilateral of the vertex, the ends of the normals of the two faces and the tip. No boundary
//! edge runs on beyond its end, and nothing is asked of a face or of a curve there but the strip up to the new edge.
//!
//! The corners around the vertex are an open fan ([`super::split::Around`]), from the boundary edge at which the first
//! face begins to the one at which the last ends. Between two corners that follow each other lies an edge of the sheet:
//!
//! | The edge at the vertex | What ends it |
//! |---|---|
//! | its faces have one normal there | the image of the vertex, which both faces share |
//! | its faces part: the tip lies beyond the edge, seen from either face | the tip; a free edge of each face, its section with the plane across the edge, runs from there to the image of the vertex on the face |
//! | its faces cut into each other: the tip lies before the edge | the tip, where the edge is alone between two flat boundary edges; otherwise this rule gives no end |
//!
//! A boundary edge is **flat** beside such an edge where it and the normals of its face along it lie in the plane across
//! that edge. The side over it is that plane then, its image runs through the tip, and the free edge of the face would
//! run along it: the image ends at the tip, and the face has no corner at the image of the vertex.
//!
//! | Boundary edges at the two ends of a mitre | The faces in its plane |
//! |---|---|
//! | none is flat | the mitre, a face of its own |
//! | one is flat, its image runs on to the tip (the boundary edge leaves the vertex on the side of its face) | the side over that boundary edge takes the mitre into its face |
//! | one is flat, its image ends before its end (the boundary edge leaves the vertex on the side of the mitre) | the side lies on its half of the mitre, facing it: the half beyond the line from the vertex to the tip is left, a face of its own |
//! | both are flat | the two sides, which meet in the line from the vertex to the tip |

use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::LiftedCurve;
use pm_geometry::{Carrier, CurveEval, Plane, Surface};
use pm_numerics::{Comparison, Vec3, classify, compare_parameters, larger_tolerance, part_bounds};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, FaceId, LaneRef};

use super::step::section_between;
use super::{
    Corner, CornerPlan, EDGE_PLACES, EdgeKind, EdgePlan, FacePlan, Gaps, Hang, Image, KnownEdges, Moving, Node,
    PlacedEnds, SkinError, VertexPlan, corner_images, own_end, place,
};

/// The mitre over an edge at a vertex of the boundary: what lies in the plane across the edge there between the vertex
/// and the offsets of the two faces.
///
/// Invariant: at least two points, each joined to the next by a new edge of one face in the plane. Established by
/// [`rim_plan`].
pub(crate) struct Mitre {
    /// The edge between the two faces that part.
    pub(crate) edge: EdgeId,
    /// The plane across the edge at the vertex; its normal points away from the edge, out of the wall over it.
    pub(crate) across: Plane,
    /// The points of the vertex around the mitre, by their indices: the end of the normal of the face before the edge,
    /// the tip, and the end of the normal of the face after it, without the one of a flat boundary edge.
    pub(crate) points: Vec<usize>,
    /// The new edges from each of those points to the next, by their indices among the new edges of the vertex.
    pub(crate) edges: Vec<usize>,
    /// The end of the fan whose flat boundary edge has a side that takes the mitre into its face: 0 the first, 1 the
    /// last.
    pub(crate) side: Option<usize>,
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

/// Where the offsets of the faces end at a vertex of the boundary, found before any new edge.
///
/// Invariant: an image of the vertex per corner of the fan and a joint per two corners that follow each other, in the
/// order of the fan. An edge whose faces cut into each other is the only one, between two flat boundary edges.
/// Established by [`rim_ends`].
pub(super) struct RimEnds {
    images: Vec<Vec3>,
    joints: Vec<Joint>,
    /// Per end of the fan where the image of its boundary edge ends if it is flat; it ends at the image of the vertex
    /// otherwise.
    flat: [Option<Flat>; 2],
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

/// The ends of the offsets at the vertex of `node`, by the rule of the module, from the images of the vertex and the
/// points of the new edges beside it (`known`). None where the rule gives none: [`joints`] has none, or the faces of an
/// edge cut into each other there between boundary edges that are not both flat.
///
/// # Preconditions
/// `corners` are an open fan around the one vertex of `node`, in its order.
///
/// # Cost
/// Per corner its image of the vertex, [`joints`], and per boundary edge beside a tip [`EDGE_PLACES`] + 1 points of the
/// edge and of its image and one foot on the image.
pub(super) fn rim_ends(
    node: &Node<'_>,
    corners: &[Corner<'_>],
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    known: KnownEdges<'_>,
) -> Option<RimEnds> {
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
    Some(RimEnds { images, joints, flat })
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

/// The new points of the vertex of `node` ([`VertexPlan`]) where its corners `corners` end as `ends` tell: the tips and
/// the images of the vertex, each new edge with its parameter at its end, the free edges of the faces in the planes
/// across the edges that part, and the mitres those bound.
///
/// # Preconditions
/// `ends` are those of `corners` ([`rim_ends`]); `faces` (`index` by their IDs) and `edges` the plans of the same skin.
///
/// # Errors
/// [`SkinError::EdgeLost`] with a new edge that does not run through its end; [`SkinError::VertexSplits`] where a face
/// has no section with the plane across an edge between the tip and its image of the vertex.
///
/// # Cost
/// Per new edge its foot at the vertex; per free edge the line between its points on the offset of the face, or the
/// section of the offset with a plane ([`section_between`]).
pub(super) fn rim_plan(
    node: &Node<'_>,
    ends: &RimEnds,
    corners: &[Corner<'_>],
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<Image, &EdgePlan>,
) -> Result<VertexPlan, SkinError> {
    let none = BTreeSet::new();
    let mut placed = PlacedEnds::default();
    let mut end_at =
        |key: (Image, usize), point: Vec3, known: Option<f64>| placed.end(node, edges[&key.0], key, point, known);
    // The images of the two boundary edges end at the tip beside them where they are flat, or where the edge does.
    let last = corners.len() - 1;
    let rims = [
        (corners[0].ends(&none, gaps)[0], ends.images[0], ends.joints.first()),
        (
            corners[last].ends(&none, gaps)[1],
            ends.images[last],
            ends.joints.last(),
        ),
    ];
    for ((key, image, joint), flat) in rims.into_iter().zip(ends.flat) {
        match (joint, flat) {
            (Some(Joint::Tip { point, .. }), Some(flat)) => end_at(key, *point, Some(flat.at))?,
            _ => end_at(key, image, edges[&key.0].own_end(key.1))?,
        }
    }
    for (i, joint) in ends.joints.iter().enumerate() {
        let key = corners[i].ends(&none, gaps)[1];
        match joint {
            Joint::Tip { point, .. } => end_at(key, *point, None)?,
            Joint::Shared => end_at(key, ends.images[i], edges[&key.0].own_end(key.1))?,
        }
    }
    let PlacedEnds { mut points, on } = placed;
    // From the end of the edge that arrives each face goes over its image of the vertex to the end of the edge that
    // leaves, along its sections with the planes across the two edges.
    let mut free: Vec<CornerPlan> = Vec::new();
    // Per face the free edge it has in the plane across the edge that arrives and in the one across the edge that
    // leaves.
    let mut beside: Vec<[Option<usize>; 2]> = Vec::with_capacity(corners.len());
    for (i, corner) in corners.iter().enumerate() {
        let [from, to] = corner.ends(&none, gaps).map(|key| on[&key].0);
        if from == to {
            beside.push([None; 2]);
            continue;
        }
        let image = place(&mut points, ends.images[i], node.tolerance());
        let ways = [
            (from, image, i.checked_sub(1).map(|before| &ends.joints[before])),
            (image, to, ends.joints.get(i)),
        ];
        let mut own = [None; 2];
        for (own, (a, b, joint)) in own.iter_mut().zip(ways) {
            if a == b {
                continue;
            }
            let splits = SkinError::VertexSplits(node.id());
            let Some(Joint::Tip { across, .. }) = joint else {
                return Err(splits);
            };
            let tol = larger_tolerance(points[a].1, points[b].1);
            let offset = &faces[index[&corner.face]].1;
            let plane = Surface::Plane(*across);
            let section = section_between(offset, &plane, points[a].0, points[b].0, tol).ok_or(splits)?;
            *own = Some(free.len());
            free.push(CornerPlan {
                ends: if section.reversed { [b, a] } else { [a, b] },
                curve: section.curve,
                range: section.range,
                faces: vec![(corner.face, Hang::After(corner.into.id()), section.pcurve)],
                steps: Vec::new(),
                tol: section.tol,
            });
        }
        beside.push(own);
    }
    let mut mitres = Vec::new();
    for (i, joint) in ends.joints.iter().enumerate() {
        let Joint::Tip { across, .. } = joint else {
            continue;
        };
        let (before, after) = (beside[i][1], beside[i + 1][0]);
        let edges: Vec<usize> = [before, after].into_iter().flatten().collect();
        if edges.is_empty() {
            continue;
        }
        let key = corners[i].ends(&none, gaps)[1];
        let tip = on[&key].0;
        let other = |k: usize| free[k].ends[usize::from(free[k].ends[0] == tip)];
        let points = before
            .map(other)
            .into_iter()
            .chain([tip])
            .chain(after.map(other))
            .collect();
        // The flat boundary edge at an end of the fan beside this edge whose side runs on over the mitre.
        let taken = |end: usize| {
            let beside_it = if end == 0 { i == 0 } else { i + 1 == ends.joints.len() };
            beside_it && ends.flat[end].is_some_and(|flat| flat.runs_on)
        };
        mitres.push(Mitre {
            edge: key.0.edge(),
            across: *across,
            points,
            edges,
            side: [0, 1].into_iter().find(|&end| taken(end)),
        });
    }
    Ok(VertexPlan {
        points,
        on,
        corners: free,
        mitres,
    })
}
