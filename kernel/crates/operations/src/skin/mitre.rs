//! Mitres: where the offsets of the faces around a vertex end beside an edge whose faces part.
//!
//! Every point of the offset of faces lies above them: at the distance on a normal of a face, or, over an edge whose
//! faces part on that side, on the offsets of both faces, each run on until they meet in the new edge. So the new edge
//! between two faces that part is as long as the old one where nothing goes on beyond its end: it ends in the plane
//! across the old edge at the vertex, at its **tip**, and what stands over the edge there, in that plane, is its
//! **mitre**. No edge beside it runs on beyond its end, and nothing is asked of a face or of a curve there but the
//! strip up to the new edge.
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
//! first face begins to the one at which the last ends, a closed one opened at the step. Between two corners that
//! follow each other lies an edge:
//!
//! | The edge at the vertex | What ends it |
//! |---|---|
//! | its faces have one normal there | the image of the vertex, which both faces share; where the normals differ by the little that an edge stored as smooth may have, and the images with them, the middle of the images ([`middle_of`]); beside an edge that is cut (below) its tip, where this edge runs in the plane across that one |
//! | its faces are so near to tangent there that the crossing of their offsets is not determined ([`EdgeKind::Bisector`]), and the images of the vertex lie as near to each other as one vertex holds | the middle of the images, as where the normals agree; one of the next two, in the plane of the two normals in place of the one across the edge, where the images lie farther apart, and at the boundary of a sheet where the edge is the only one of the vertex between two faces and both boundary edges are flat beside it and end at the tip, so that no face of the wall comes to be there |
//! | its faces part: the tip lies beyond the edge, seen from either face | the tip; each face ends in the plane across the edge from there on, up to its image of the vertex or to the tip of its other edge where that lies in the same plane |
//! | its faces cut into each other: the tip lies before the edge | at the boundary of a sheet the end of the first of its two faces that ends (below); at the end of a step this rule gives none |
//!
//! At the boundary of a sheet a boundary edge is **flat** beside such an edge where it and the normals of its face
//! along it lie in the plane across that edge. The side over it is that plane then, its image runs through the tip, and
//! the free edge of the face would run along it: the image ends at the tip, and the face has no corner at the image of
//! the vertex.
//!
//! **Faces that part.**
//!
//! | Boundary edges at the two ends of a mitre | The faces in its plane |
//! |---|---|
//! | none is flat | the mitre, a face of its own |
//! | one is flat, its image runs on to the tip (the boundary edge leaves the vertex on the side of its face) | the side over that boundary edge takes the mitre into its face |
//! | one is flat, its image ends before its end (the boundary edge leaves the vertex on the side of the mitre) | the side lies on its half of the mitre, facing it: the half beyond the line from the vertex to the tip is left, a face of its own |
//! | both are flat | the two sides, which meet in the line from the vertex to the tip |
//!
//! The wall over the edge meets the wall over the faces beside it in its mitre only. Seen from the image of the vertex
//! on a face, the offset goes on beyond the edge by a strip that ends in the mitre, a quarter of the turn around that
//! image. Where the face itself reaches over that quarter, because its boundary edge or the image of that leaves the
//! vertex over the strip, or where the strips beyond two edges of a face share a part of the turn, the two walls meet
//! again beside the mitre and hold a part of space twice: not covered ([`SkinError::OverlapsAtRim`]).
//!
//! **Faces that cut into each other.** The offset of a face lies above the face, and the new edge above both: it ends
//! where the first of the two ends. The other offset goes on there, up to the side over the boundary edge of the face
//! that has ended. A face **stops** in the plane across the edge where its boundary edge is flat beside the edge and
//! its image ends at the tip before its own end. It **goes on** beyond the plane where the line in the plane from the
//! image of the vertex on it to the tip lies above it. Where that line runs along the image of its other edge at the
//! vertex, and the face across that edge has the same normal there (a wall that goes on in a round beyond the end of
//! the edge), the wall over the first face that ends ends beside both: this one ends at the tip, and the face across
//! goes on in its place, cut by the plane up to the edge the two share, whose image begins at the tip.
//!
//! | The two faces of the edge | Their ends |
//! |---|---|
//! | both stop | the tip; the two sides lie in the plane and meet in the line from the vertex to the tip |
//! | one stops, the other goes on | the tip, and for the face that goes on the plane, from the tip to its image of the vertex; the side over the flat boundary edge ends at what the plane cuts off the other |
//! | none stops, and the images of the two boundary edges meet the new edge in one point: what that point cuts off either lies above the other face ([`end_in_one_point`]) | that point |
//! | anything else | the one ends beside a side that leans out of the plane, up to which the other goes on: the free end of [`super::free_end`], or not covered ([`SkinError::OverlapsAtRim`]) |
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

use pm_geometry::{Curve, CurveEval, Line, PCurveEval, Plane, Surface};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_parameters, exceeds_local_tolerance,
    floored_tolerance, larger_exact, larger_tolerance, part_bounds,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeId, FaceId, Facing, LaneRef, VertexId};

use super::beside::{Beside, KnownEdges};
use super::gap::{Gaps, Node};
use super::kind::{EdgeKind, FACES_OF_A_JOIN};
use super::lanes::{Corner, end_of, own_end};
use super::moving::Moving;
use super::needed::whole_domain;
use super::plan::{CornerPlan, EdgePlan, FacePlan, Hang, Image, VertexPlan};
use super::step::{OnSurface, StepEdge, StepPlan, section_between};
use super::vertex::{Ends, PlacedEnds, corner_images, middle_of, place};
use super::{EDGE_PLACES, SkinError};
use crate::ruled::on_side;

/// The mitre at an edge at a vertex, or at two edges that run through the vertex in one line: what lies in the plane
/// across them there between the offsets of their faces and the vertex, or the ruling that ends a step.
///
/// At a free end ([`super::free_end`]) it is what the side over the face that stops cuts off the offset of the other.
///
/// Invariant: at least two points, each joined to the next by a new edge of one face in the plane, at a free end in
/// that side. Established by [`mitred_plan`] and [`free_end_plan`](super::free_end::free_end_plan).
pub(crate) struct Mitre {
    /// The edge between two faces it stands at, the first of two in the order of the fan.
    pub(crate) edge: EdgeId,
    /// Whether the faces of that edge cut into each other: the mitre is then what the plane cuts off the offset of the
    /// face that goes on beyond it. They part otherwise, and the mitre stands over the edge.
    pub(crate) cut: bool,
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
    /// The tip of an edge beside it that is cut, on the image of this edge, whose faces have one normal at the vertex:
    /// the image runs in the plane across that edge up to there. The face between the two edges ends at the tip, and
    /// the one across goes on beyond the plane.
    InPlane {
        point: Vec3,
        /// The parameter of the tip on that image.
        at: f64,
        /// The plane across the edge that is cut; its normal points away from that edge.
        across: Plane,
    },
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

impl Joint {
    /// Whether the faces of the edge cut into each other: the tip lies before the edge, seen from one of them.
    fn is_cut(&self) -> bool {
        match self {
            Joint::Shared | Joint::InPlane { .. } => false,
            Joint::Tip { into, .. } => into.contains(&Comparison::Greater),
        }
    }

    /// Whether the faces of the edge have one normal at the vertex.
    fn is_smooth(&self) -> bool {
        matches!(self, Joint::Shared | Joint::InPlane { .. })
    }
}

/// Where the image of an edge that runs in the plane across another one at the vertex holds the tip of that one.
#[derive(Clone, Copy)]
struct Flat {
    /// The parameter of the tip on the image.
    at: f64,
    /// Whether the image runs on beyond the end of its edge at the vertex to the tip; it holds the tip before that end
    /// otherwise.
    runs_on: bool,
}

/// What one of two faces that cut into each other does beyond the plane across their edge at the vertex.
#[derive(Clone, Copy)]
enum Beyond {
    /// It ends in the plane, at a flat boundary edge.
    Stops,
    /// It goes on from its image of the vertex; between that and the tip the plane cuts it.
    GoesOn,
    /// It ends in the plane at its other edge, and the face across that goes on with its normal.
    HandsOn {
        /// The index of that edge in the fan.
        next: usize,
        /// The parameter of the tip on its image.
        at: f64,
    },
    /// Neither: its other edge at the vertex leans out of the plane into it.
    Leans,
}

/// What a flat boundary edge at an end of a fan does beside the mitre there.
#[derive(Clone, Copy)]
struct FlatEnd {
    /// The parameter of the tip on its image, where that ends.
    at: f64,
    /// Whether the side over it takes the mitre into its face.
    takes: bool,
}

/// Where the offsets of the faces around a vertex end by the rule of the module, found before any new edge.
///
/// Invariant: an image of the vertex per corner of the fan and a joint per two corners that follow each other, in the
/// order of the fan. An edge whose faces cut into each other lies at an end of the fan, where its face stops, and its
/// other face stops, goes on, or hands on to the next ([`Joint::InPlane`]). At the end of a step the fan begins with
/// the lane of the step that arrives at the vertex and ends with the one that leaves it, and has exactly two tips, of
/// the two edges of one face, in one plane. Established by [`rim_ends`] and [`step_ends`].
pub(super) struct FanEnds<'w> {
    corners: Vec<Corner<'w>>,
    /// Per corner the image of the vertex on its face, and how far it is known: that of all faces that share it
    /// ([`shared_images`]).
    images: Vec<(Vec3, f64)>,
    joints: Vec<Joint>,
    /// Per end of the fan the end of the image of its boundary edge where that is flat and ends at the tip; it ends at
    /// the image of the vertex otherwise.
    flat: [Option<FlatEnd>; 2],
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
/// where the images on faces with one normal differ, or the offsets do not meet in the plane across the edge. At an edge
/// whose crossing is open there ([`Beside::open`](super::beside::Beside::open)) and whose two images one vertex holds,
/// the tip ends it only where `holds_tip` says of it that the vertex ends there without a face as narrow as the images
/// lie apart, and the images otherwise.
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
    holds_tip: impl Fn(&Joint) -> bool,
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
            EdgeKind::Bisector | EdgeKind::Sharp => {
                Some(places[&edge.id()][own_end(pair[0].out, false) * EDGE_PLACES]?)
            }
            EdgeKind::Step | EdgeKind::Slide(_) => return None,
        };
        let Some(place) = place.filter(|place| !place.tangent) else {
            if !images[0].coincides(images[1], tol) {
                return None;
            }
            joints.push(Joint::Shared);
            continue;
        };
        let tip = tip_beyond(
            [(pair[0].out, false), (pair[1].into, true)],
            [images[0], images[1]],
            &place,
            tol,
        );
        let is_held = place.open && !exceeds_local_tolerance(images[0].dist(images[1]) * 0.5);
        joints.push(if is_held {
            tip.filter(&holds_tip).unwrap_or(Joint::Shared)
        } else {
            tip?
        });
    }
    Some(joints)
}

/// The tip `place` of the edge of the two lanes `ends`, one in each of its faces with whether it arrives at the vertex,
/// with the plane across the edge there and where the tip lies in it, seen from the images `images` of the vertex on the
/// two faces within `tol` ([`Joint::Tip`]). None where the edge has no direction there or the images do not tell the
/// plane.
///
/// # Cost
/// Three tangents and a normal.
fn tip_beyond(ends: [(LaneRef<'_>, bool); 2], images: [Vec3; 2], place: &Beside, tol: f64) -> Option<Joint> {
    // How far the tip lies from the image of the vertex into each of the two faces.
    let into = [0, 1].map(|k| {
        let (lane, entering) = ends[k];
        let inward = lane.inward(end_of(lane, entering)).normalized()?;
        Some(classify((place.position - images[k]).dot(inward), tol))
    });
    let (lane, entering) = ends[0];
    let at = end_of(lane, entering);
    // The lane leaves the vertex along the edge: against it lies what is beyond the edge.
    let (vertex, beyond, normal) = (
        lane.edge().curve().eval(at),
        -lane.tangent(at),
        OrientedLaneRef::normal(lane, at),
    );
    let across = if place.open {
        // The plane both normals lie in: between two faces that nearly share theirs a small error of either turns it
        // out of the plane across the edge by more than the images lie apart.
        let turned = (images[0] - vertex).cross(images[1] - vertex).normalized()?;
        match classify(turned.dot(beyond.normalized()?), ANGULAR_RESOLUTION) {
            Comparison::Greater => Plane::across(vertex, turned, normal)?,
            Comparison::Less => Plane::across(vertex, -turned, normal)?,
            Comparison::Within => return None,
        }
    } else {
        Plane::across(vertex, beyond, normal)?
    };
    Some(Joint::Tip {
        point: place.position,
        across,
        into: [into[0]?, into[1]?],
    })
}

/// Per corner of a fan the one image of the vertex for all faces around it whose joints share theirs
/// ([`Joint::Shared`]): the middle of `images`, those on the faces ([`middle_of`]), with how far they lie from it, at
/// least `tol`, the tolerance of the old vertex. None where that exceeds the largest local tolerance
/// ([`exceeds_local_tolerance`]).
///
/// # Preconditions
/// An image per corner, and a joint between every two that follow each other.
///
/// # Cost
/// That of [`middle_of`] per group of faces.
fn shared_images(images: &[Vec3], joints: &[Joint], tol: f64) -> Option<Vec<(Vec3, f64)>> {
    let mut shared = Vec::with_capacity(images.len());
    while shared.len() < images.len() {
        let first = shared.len();
        let further = joints[first..]
            .iter()
            .take_while(|joint| matches!(joint, Joint::Shared));
        let count = 1 + further.count();
        let (middle, apart) = middle_of(&images[first..first + count])?;
        let known = larger_tolerance(tol, apart);
        if exceeds_local_tolerance(known) {
            return None;
        }
        shared.resize(first + count, (middle, known));
    }
    Some(shared)
}

/// The ends of the offsets at the vertex of `node`, one of the boundary of a sheet, by the rule of the module, from the
/// images of the vertex and the points of the new edges beside it (`known`): [`Ends::Mitred`]; [`Ends::Overlapping`]
/// where the faces of an edge cut into each other and it does not lie at an end of the fan, where its face stops, while
/// its other face stops or goes on, or where the wall over an edge whose faces part meets another wall beside its mitre
/// ([`Strip`]); [`Ends::Corners`] where the rule says nothing: [`joints`] or [`shared_images`] has none, or an edge
/// parts seen from one of its faces and is cut seen from the other.
///
/// # Preconditions
/// `corners` are an open fan around the one vertex of `node`, in its order.
///
/// # Cost
/// Per corner its image of the vertex, [`joints`], per boundary edge beside a tip twice [`EDGE_PLACES`] + 1 points of
/// the edge and of its image and one foot on the image, and per edge that is cut as many feet for the face that goes
/// on.
pub(super) fn rim_ends<'w>(
    node: &Node<'w>,
    corners: &[Corner<'w>],
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    known: KnownEdges<'_>,
) -> Ends<'w> {
    let images: Vec<Vec3> = corner_images(corners, index, moving)
        .into_iter()
        .map(|(image, _)| image)
        .collect();
    let outer = [(corners[0].into, true), (corners[corners.len() - 1].out, false)];
    // The boundary edge at either end of the fan where it is flat beside the tip `tip` and its plane.
    let flat_at = |end: usize, across: &Plane, tip: Vec3| {
        let (lane, entering) = outer[end];
        flat_beside(node, lane, entering, &moving[index[&lane.face().id()]], across, tip)
    };
    // Both sides of the wall lie in the plane across the edge and end at the tip: over the edge where its faces part, in
    // front of it where they cut into each other.
    let holds_tip = |joint: &Joint| {
        let Joint::Tip { point, across, .. } = joint else {
            return false;
        };
        corners.len() == FACES_OF_A_JOIN
            && [0, 1].into_iter().all(|end| {
                let flat = flat_at(end, across, *point);
                flat.is_some_and(|flat| flat.runs_on != joint.is_cut())
            })
    };
    let Some(mut joints) = joints(node, corners, &images, gaps, known, holds_tip) else {
        return Ends::Corners;
    };
    for joint in &mut joints {
        let Joint::Tip { into, .. } = joint else { continue };
        match into {
            // The tip is the image of the vertex on both faces.
            [Comparison::Within, Comparison::Within] => *joint = Joint::Shared,
            [Comparison::Less, Comparison::Less | Comparison::Within]
            | [Comparison::Within, Comparison::Less]
            | [Comparison::Greater, Comparison::Greater | Comparison::Within]
            | [Comparison::Within, Comparison::Greater] => {}
            [Comparison::Less, Comparison::Greater] | [Comparison::Greater, Comparison::Less] => return Ends::Corners,
        }
    }
    let beside = [(0, joints.first()), (1, joints.last())].map(|(end, joint)| match joint {
        Some(Joint::Tip { point, across, .. }) => flat_at(end, across, *point),
        Some(Joint::Shared | Joint::InPlane { .. }) | None => None,
    });
    // What the face before the edge `k` does beyond the plane across the cut edge with the tip `tip` (`side` 0), or the
    // one after it.
    let beyond = |k: usize, side: usize, tip: Vec3, across: &Plane| {
        let corner = &corners[k + side];
        let (lane, next) = [(corner.into, k.checked_sub(1)), (corner.out, Some(k + 1))][side];
        let next = next.filter(|&next| next < joints.len());
        let joint = next.map(|next| &joints[next]);
        let flat = if joint.is_none() { beside[side] } else { None };
        match flat {
            Some(Flat { runs_on: false, .. }) => return Beyond::Stops,
            // The image goes along the plane up to the tip.
            Some(Flat { runs_on: true, .. }) => return Beyond::GoesOn,
            None if joint.is_some_and(Joint::is_cut) => return Beyond::Leans,
            None => {}
        }
        if let Some(next) = next.filter(|&next| joints[next].is_smooth()) {
            // The edge between two faces with one normal, seen from either.
            let across_it = &corners[next + side];
            let sides = [(lane, side == 0), ([across_it.out, across_it.into][side], side == 1)];
            let within = |(lane, entering): (LaneRef<'_>, bool)| {
                let of = &moving[index[&lane.face().id()]];
                let Flat { at, runs_on } = way_to(node, (lane, entering), of, across, tip)?;
                (!runs_on && is_past_end(lane, !entering, at) == Some(false)).then_some(at)
            };
            // Both faces lift the edge at the same parameters.
            if let [Some(at), Some(_)] = sides.map(within) {
                return Beyond::HandsOn { next, at };
            }
        }
        let of = &moving[index[&corner.face]];
        if lies_over(node, (lane, side == 0), of, images[k + side], tip) {
            Beyond::GoesOn
        } else {
            Beyond::Leans
        }
    };
    let mut handed: Vec<(usize, Joint)> = Vec::new();
    for (k, joint) in joints.iter().enumerate() {
        let Joint::Tip { point: tip, across, .. } = joint else {
            continue;
        };
        if !joint.is_cut() {
            continue;
        }
        let ends = [0, 1].map(|side| match beyond(k, side, *tip, across) {
            // The face across the edge the plane runs along goes on, or the wall ends beside a side that leans.
            hands_on @ Beyond::HandsOn { next, .. } => match beyond(next, side, *tip, across) {
                Beyond::GoesOn => hands_on,
                Beyond::Stops | Beyond::HandsOn { .. } | Beyond::Leans => Beyond::Leans,
            },
            end => end,
        });
        match ends {
            [Beyond::Stops, Beyond::Stops | Beyond::GoesOn] | [Beyond::GoesOn, Beyond::Stops] => {}
            [Beyond::Stops, Beyond::HandsOn { next, at }] | [Beyond::HandsOn { next, at }, Beyond::Stops] => {
                let (point, across) = (*tip, *across);
                handed.push((next, Joint::InPlane { point, at, across }));
            }
            [Beyond::Leans, _]
            | [_, Beyond::Leans]
            | [
                Beyond::GoesOn | Beyond::HandsOn { .. },
                Beyond::GoesOn | Beyond::HandsOn { .. },
            ] => {
                return Ends::Overlapping { cut: true };
            }
        }
    }
    for (k, joint) in handed {
        joints[k] = joint;
    }
    let flat = [(beside[0], joints.first()), (beside[1], joints.last())].map(|(found, joint)| {
        let Flat { at, runs_on } = found?;
        match (joint.is_some_and(Joint::is_cut), runs_on) {
            (false, takes) => Some(FlatEnd { at, takes }),
            (true, false) => Some(FlatEnd { at, takes: true }),
            // The face goes on beyond the plane from its image of the vertex.
            (true, true) => None,
        }
    });
    // Faces that share a normal at the vertex go around it together: per group of them what lies beyond its two ends.
    let mut first: usize = 0;
    for last in 0..corners.len() {
        if joints.get(last).is_some_and(Joint::is_smooth) {
            continue;
        }
        let strips = [
            first
                .checked_sub(1)
                .and_then(|before| Strip::beyond(joints.get(before)?, images[first])),
            joints.get(last).and_then(|joint| Strip::beyond(joint, images[last])),
        ];
        let tol = node.tolerance();
        let meets = match &strips {
            [None, None] => false,
            [Some(one), Some(other)] => one.shares_with(other, tol),
            [Some(strip), None] => {
                last + 1 == corners.len() && beside[1].is_none() && {
                    let lane = corners[last].out;
                    strip.is_left_over_by((lane, false), &moving[index[&lane.face().id()]], tol)
                }
            }
            [None, Some(strip)] => {
                first == 0 && beside[0].is_none() && {
                    let lane = corners[first].into;
                    strip.is_left_over_by((lane, true), &moving[index[&lane.face().id()]], tol)
                }
            }
        };
        if meets {
            return Ends::Overlapping { cut: false };
        }
        first = last + 1;
    }
    let Some(images) = shared_images(&images, &joints, node.tolerance()) else {
        return Ends::Corners;
    };
    Ends::Mitred(FanEnds {
        corners: corners.to_vec(),
        images,
        joints,
        flat,
        step: None,
    })
}

/// The strip by which the offset of a face goes on beyond an edge at the vertex, up to the new edge, where the faces of
/// that edge part: beside the image of the vertex on the face the quarter of its tangent plane between two directions.
struct Strip {
    /// The unit direction beyond the edge, from that image to the tip.
    out: Vec3,
    /// The unit direction of the edge, away from the vertex.
    along: Vec3,
    /// The distance of the tip from that image.
    width: f64,
}

impl Strip {
    /// The strip beyond the edge of `joint`, seen from the image `image` of the vertex on one of its faces. None where
    /// the joint has no tip apart from that image, or its faces cut into each other.
    fn beyond(joint: &Joint, image: Vec3) -> Option<Strip> {
        let Joint::Tip { point, across, .. } = joint else {
            return None;
        };
        if joint.is_cut() {
            return None;
        }
        let (line, width) = Line::from_to(image, *point)?;
        Some(Strip {
            out: line.direction(),
            along: -across.frame().z(),
            width,
        })
    }

    /// Whether the strips `self` and `other` beyond the two edges of one face at the vertex, or of faces with one
    /// normal there, share a part of the turn around the image of the vertex: whether each points to the side of the
    /// edge of the other, as where the face has more than half the turn. Also where they only touch within `tol`: the
    /// two mitres lie in one plane then and face each other.
    fn shares_with(&self, other: &Strip, tol: f64) -> bool {
        let width = larger_tolerance(self.width, other.width);
        self.out.side_within(other.along, width, tol) != Comparison::Less
    }

    /// Whether the face `of` reaches over the strip, whose other end at the vertex is the boundary edge of `lane` (it
    /// ends there where `entering`, and starts there otherwise): whether that edge or its image on the offset leaves
    /// the vertex over the strip ([`leaves_towards`]). Also where it runs along an end of the strip within `tol` and
    /// its places do not tell on which side.
    ///
    /// # Preconditions
    /// The boundary edge is not flat beside the edge of the strip.
    fn is_left_over_by(&self, (lane, entering): (LaneRef<'_>, bool), of: &Moving, tol: f64) -> bool {
        let edge = lane.edge();
        let tol = larger_tolerance(tol, edge.tolerance());
        let own = own_end(lane, entering);
        let ends = [edge.t0(), edge.t1()];
        let range = (ends[own], ends[1 - own]);
        let image = of.lifted(lane.pcurve());
        let on_edge = |t: f64| Some((edge.curve().eval(t), edge.curve().derivative(t)));
        let on_image = |t: f64| image.point(t);
        let curves: [&dyn Fn(f64) -> Option<(Vec3, Vec3)>; 2] = [&on_edge, &on_image];
        curves.into_iter().any(|curve| {
            let towards = |way: Vec3| leaves_towards(curve, range, way, self.width, tol);
            match (towards(self.out), towards(self.along)) {
                (None, _) | (_, None) => true,
                (Some(Comparison::Less), _) | (_, Some(Comparison::Less)) => false,
                (Some(Comparison::Greater | Comparison::Within), Some(Comparison::Greater | Comparison::Within)) => {
                    true
                }
            }
        })
    }
}

/// The side to which `curve`, which gives its point and its derivative at a parameter, leaves the first end of `range`
/// towards the second, seen along the unit vector `way`: that of its direction there, told over the length `size`
/// within `tol`, and where that runs across `way` the side of the first of [`EDGE_PLACES`] places along it that lies
/// off the plane across `way` through that end. `Within` where none does; none where the curve has no point or no
/// direction.
///
/// # Cost
/// Up to [`EDGE_PLACES`] + 1 points of the curve.
fn leaves_towards(
    curve: &dyn Fn(f64) -> Option<(Vec3, Vec3)>,
    range: (f64, f64),
    way: Vec3,
    size: f64,
    tol: f64,
) -> Option<Comparison> {
    let (from, velocity) = curve(range.0)?;
    let direction = match compare_parameters(range.0, range.1) {
        Comparison::Less => velocity,
        Comparison::Greater => -velocity,
        Comparison::Within => return None,
    };
    match direction.normalized()?.side_within(way, size, tol) {
        Comparison::Within => {}
        side => return Some(side),
    }
    for t in part_bounds(range.0, range.1, EDGE_PLACES).skip(1) {
        match classify((curve(t)?.0 - from).dot(way), tol) {
            Comparison::Within => {}
            side => return Some(side),
        }
    }
    Some(Comparison::Within)
}

/// Whether the offsets of the two faces of an edge that cut into each other at the vertex of `node` of the boundary end
/// where the images of their boundary edges end at the parameters `at`, of the edge that arrives at the first of the
/// `corners` and of the one that leaves the second: whether each image, between its own end there and the one given,
/// lies above the other face, and in the side over the boundary edge of the other where it runs on beyond its own end.
///
/// # Preconditions
/// The corners are the open fan around the vertex, in its order.
///
/// # Cost
/// Per boundary edge [`EDGE_PLACES`] points of its image and as many feet on the image of the other.
pub(super) fn end_in_one_point(
    node: &Node<'_>,
    corners: [&Corner<'_>; 2],
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    at: [f64; 2],
) -> bool {
    let rims = [(corners[0].into, true), (corners[1].out, false)];
    [0, 1].into_iter().all(|k| {
        let ((lane, entering), other) = (rims[k], rims[1 - k]);
        let Some(runs_on) = is_past_end(lane, entering, at[k]) else {
            return true;
        };
        let image = moving[index[&lane.face().id()]].lifted(lane.pcurve());
        part_bounds(end_of(lane, entering), at[k], EDGE_PLACES)
            .take(EDGE_PLACES)
            .all(|t| {
                let of = &moving[index[&other.0.face().id()]];
                match image.point(t).and_then(|(place, _)| side_over(node, other, of, place)) {
                    Some((_, Comparison::Within)) => true,
                    Some((_, Comparison::Greater)) => !runs_on,
                    Some((_, Comparison::Less)) | None => false,
                }
            })
    })
}

/// The ends of the offsets at the vertex of `node`, at which one step ends, by the rule of the module, from the images
/// of the vertex and the points of the new edges beside it (`known`). None where the rule gives none: another number of
/// steps ends there, [`joints`] or [`shared_images`] has none, there are not two tips of the two edges of one face in
/// one plane, a tip lies before its edge or none beyond it, or the step face lies in the plane of the mitre.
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
    let joints = joints(node, &corners, &images, gaps, known, |_| false)?;
    let mut tips = joints.iter().enumerate().filter_map(|(k, joint)| match joint {
        Joint::Tip { point, across, into } => Some((k, *point, across, into)),
        Joint::Shared | Joint::InPlane { .. } => None,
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
        images: shared_images(&images, &joints, node.tolerance())?,
        corners,
        joints,
        flat: [None; 2],
        step: Some(step),
    })
}

/// Whether the parameter `t` lies beyond the end of the edge of `lane` at the vertex the lane ends at (`entering`) or
/// starts at, where a curve along the edge runs on; none where it is that end.
pub(super) fn is_past_end(lane: LaneRef<'_>, entering: bool, t: f64) -> Option<bool> {
    match compare_parameters(t, end_of(lane, entering)) {
        Comparison::Greater => Some(own_end(lane, entering) == 1),
        Comparison::Less => Some(own_end(lane, entering) == 0),
        Comparison::Within => None,
    }
}

/// Where the point `point` lies as seen from the side over the edge of `lane`, a lane of the face `of` that ends at the
/// vertex of `node` (`entering`) or starts there: over the face (`Greater`), beyond its edge (`Less`), or in the side
/// (`Within`), which holds the normals of the face along the edge and is met nearest the point from the vertex on; with
/// the parameter of the edge there. None where the image of the edge on the offset has no foot of the point.
///
/// # Cost
/// One foot on the image and a normal of the face.
pub(super) fn side_over(
    node: &Node<'_>,
    (lane, entering): (LaneRef<'_>, bool),
    of: &Moving,
    point: Vec3,
) -> Option<(f64, Comparison)> {
    let image = of.lifted(lane.pcurve());
    let (t, foot) = image.foot_of(point, end_of(lane, entering)).ok()?;
    let (_, along) = image.point(t)?;
    let along = match lane.direction() {
        Direction::Along => along,
        Direction::Against => -along,
    };
    let inward = of.normal_of(lane.pcurve().eval(t)).cross(along).normalized()?;
    let tol = larger_tolerance(node.tolerance(), lane.edge().tolerance());
    Some((t, classify((point - foot).dot(inward), tol)))
}

/// Whether what lies between the image `image` of the vertex of `node` on the offset of the face `of` and the point
/// `tip` of that offset before its other edge at the vertex, in the plane across that edge, lies above the face, seen
/// from its edge of `lane` there ([`side_over`]): at [`EDGE_PLACES`] parts of the line between the two, whose end at
/// the tip has to lie clear of the side over the edge. A part whose nearest place on the image is the end of the edge
/// at the vertex, from which the image would run on, lies above the face: the line leaves the edge backwards there, and
/// only in a corner of more than half the turn does an edge leave the vertex away from what lies across the other.
///
/// # Cost
/// [`EDGE_PLACES`] feet on the image of the edge.
fn lies_over(node: &Node<'_>, (lane, entering): (LaneRef<'_>, bool), of: &Moving, image: Vec3, tip: Vec3) -> bool {
    part_bounds(0.0, 1.0, EDGE_PLACES).enumerate().skip(1).all(|(k, part)| {
        let Some((t, side)) = side_over(node, (lane, entering), of, image + (tip - image) * part) else {
            return false;
        };
        match (is_past_end(lane, entering, t), side) {
            (Some(true), _) | (_, Comparison::Greater) => true,
            (_, Comparison::Within) => k < EDGE_PLACES,
            (_, Comparison::Less) => false,
        }
    })
}

/// Whether the edge of `lane` and its image on the offset of its face `of` lie in the plane `across` within `tol`, and
/// with them the side between the two: at [`EDGE_PLACES`] parts of the edge.
///
/// # Cost
/// [`EDGE_PLACES`] + 1 points of the edge and as many of its image.
pub(super) fn side_lies_in(lane: LaneRef<'_>, of: &Moving, across: &Plane, tol: f64) -> bool {
    let edge = lane.edge();
    let image = of.lifted(lane.pcurve());
    part_bounds(edge.t0(), edge.t1(), EDGE_PLACES).all(|t| {
        across.holds(edge.curve().eval(t), tol) && image.point(t).is_some_and(|(point, _)| across.holds(point, tol))
    })
}

/// Where the image of the edge of `lane`, a lane of the face `of` that ends at the vertex of `node` (`entering`) or
/// starts there, holds `tip`, the end of the new edge beside it in the plane `across` that edge: where it runs in the
/// plane between the tip and its own end at the vertex, at [`EDGE_PLACES`] parts of the way. The image runs on beyond
/// its ends where it has to. None where it does not run there, or the tip is that end.
///
/// # Cost
/// One foot on the image and [`EDGE_PLACES`] + 1 points of it.
fn way_to(
    node: &Node<'_>,
    (lane, entering): (LaneRef<'_>, bool),
    of: &Moving,
    across: &Plane,
    tip: Vec3,
) -> Option<Flat> {
    let tol = larger_tolerance(node.tolerance(), lane.edge().tolerance());
    let image = of.lifted(lane.pcurve());
    let from = end_of(lane, entering);
    let (at, foot) = image.foot_of(tip, from).ok()?;
    let in_plane = |t: f64| image.point(t).is_some_and(|(point, _)| across.holds(point, tol));
    if !(foot.coincides(tip, tol) && part_bounds(from, at, EDGE_PLACES).all(in_plane)) {
        return None;
    }
    Some(Flat {
        at,
        runs_on: is_past_end(lane, entering, at)?,
    })
}

/// Where the image of the boundary edge of `lane`, a lane of the face `of` that ends at the vertex of `node`
/// (`entering`) or starts there, ends at `tip`, the end of the new edge beside it in the plane `across` that edge:
/// where the boundary edge is flat beside it, that is where it and its image lie in the plane ([`side_lies_in`]), and
/// its image, run on where it has to, holds the tip ([`way_to`]). None where it is not flat.
///
/// # Cost
/// [`side_lies_in`] and [`way_to`].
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
    way_to(node, (lane, entering), of, across, tip)
}

/// The new points of the vertex of `node` ([`VertexPlan`]) where its corners end as `ends` tell: the tips and the
/// images of the vertex, each new edge with its parameter at its end, the new edges of the faces in the planes across
/// the edges that part, at the end of a step its ruling, and the mitres those bound.
///
/// # Preconditions
/// `ends` are those of the vertex ([`rim_ends`], [`step_ends`]); `faces` (`index` by their IDs) and `edges` the plans
/// of the same skin.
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
        |key: (Image, usize), point: (Vec3, f64), known: Option<f64>| placed.end(edges[&key.0], key, point, known);
    let tol = node.tolerance();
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
            (Some(Joint::Tip { point, .. }), Some(flat)) => end_at(key, (*point, tol), Some(flat.at))?,
            _ => end_at(key, image, edges[&key.0].own_end(key.1))?,
        }
    }
    for (i, joint) in ends.joints.iter().enumerate() {
        let key = corners[i].ends(steps, gaps)[1];
        match joint {
            Joint::Tip { point, .. } => end_at(key, (*point, tol), None)?,
            Joint::InPlane { point, at, .. } => end_at(key, (*point, tol), Some(*at))?,
            Joint::Shared => end_at(key, ends.images[i], edges[&key.0].own_end(key.1))?,
        }
    }
    let PlacedEnds { mut points, on } = placed;
    // From the end of the edge that arrives each face goes to the end of the edge that leaves: over its image of the
    // vertex, along its sections with the planes across the two edges, or straight between two tips in one plane.
    let mut new: Vec<CornerPlan> = Vec::new();
    // Per face the new edge it has in the plane across the edge that arrives and in the one across the edge that
    // leaves.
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
            let Some(Joint::Tip { across, .. } | Joint::InPlane { across, .. }) = joint else {
                return Err(splits);
            };
            let tol = larger_tolerance(points[a].1, points[b].1);
            let offset = &faces[index[&corner.face]].1;
            let plane = Surface::Plane(*across);
            let everywhere = whole_domain(&plane);
            let joined = [points[a].0, points[b].0];
            let section = section_between(
                OnSurface::offset(offset, corner.place()),
                &plane,
                everywhere,
                joined,
                tol,
            )
            .ok_or(splits)?;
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
            let (image, known) = ends.images[i];
            let image = place(&mut points, image, known);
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
        // A face that ends at the tip with both its edges has no edge in the plane: the one it hands on to has.
        let hands_on = |k: Option<usize>| matches!(k.and_then(|k| ends.joints.get(k)), Some(Joint::InPlane { .. }));
        let before = beside[if hands_on(i.checked_sub(1)) { i - 1 } else { i }][1];
        let after = beside[if hands_on(Some(i + 1)) { i + 2 } else { i + 1 }][0];
        // The flat boundary edge at an end of the fan beside this edge whose side takes the mitre.
        let taken = |end: usize| {
            let beside_it = if end == 0 { i == 0 } else { i + 1 == ends.joints.len() };
            beside_it && ends.flat[end].is_some_and(|flat| flat.takes)
        };
        let closed = match (ruling, [0, 1].into_iter().find(|&end| taken(end))) {
            (Some(ruling), _) => Closed::ByRuling(ruling),
            (None, Some(end)) => Closed::BySide(end),
            (None, None) => Closed::AtVertex,
        };
        mitres.push(Mitre {
            edge: key.0.edge(),
            cut: joint.is_cut(),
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
        free_end: None,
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
