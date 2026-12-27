//! The offset of a solid ([`crate::OperationsWorld::offset_solid`]): the regularized raw offset, the points that the
//! raw offset of the solid winds around at least once. The raw offset is the image of the boundary, every face on the
//! offset of its surface ([`crate::skin`]); it may run into itself, and then winds twice around what both parts hold.
//! Only valid solids are built, and the offset follows from them by the boolean, because winding numbers add:
//!
//! 1. Where the raw offset keeps the topology of the solid and runs into nothing, it bounds the offset: the skin of
//!    the solid.
//! 2. Where that skin fails, the solid B is taken by what it is made of: decomposed into pieces whose boundaries add up
//!    to that of B, so that their raw offsets add up to that of B, and so do the winding numbers. Each piece is taken
//!    by its skin or by its own pieces, and the results are combined by the boolean, which finds every edge and vertex
//!    between them anew: a change of topology where a piece meets the rest needs no rule.
//!
//! | Decomposition | Piece M | B | Offset |
//! |---|---|---|---|
//! | at its shells | a cavity, the inner shell turned around | B₀ − M, B₀ the outer shell | O(B₀) − O(M) |
//! | at a feature standing on its feet ([`features`]), all edges at its feet convex | a depression: a hole, a pocket, a slot | B₀ − M | O(B₀) − O(M) |
//! | the same, all edges at its feet concave | a protrusion: a boss, a rib inside a face, a column standing in a ball | B₀ ∪ M | O(B₀) ∪ O(M) |
//!
//!    The solid is cut by discs. A foot is a loop of a face that bounds a disc of its surface on the side away from the
//!    face ([`OrientedFaceRef::disc_loops`]) and whose disc lies inside the solid at concave edges, outside it at
//!    convex ones ([`cut_bounds`]); the discs of one decomposition lie apart from each other ([`discs_apart`]). A feature
//!    is the part of the solid (protrusion) or of the space outside it (depression) its discs cut off, so that
//!    B = B₀ ∪ M or B₀ − M holds as sets of points and both pieces are solids. B₀ is B without the features, every face
//!    with a foot grown over its disc. A feature is closed by its own faces where they close it within the solid
//!    ([`closed_by_own_faces`]): the column standing in a ball is the whole column. Otherwise it is closed by caps on
//!    the surfaces of its feet, which lie in both B₀ and M and move like the faces they lie on, so that they cancel.
//!    Every piece has fewer faces than the solid, so that taking the pieces by the same rule ends. A solid of several
//!    shells is decomposed at its shells first, the outer shell then at its features.
//!
//! 3. Where the solid has no pieces, or a piece fails in turn, the offset is built from the raw images of the faces
//!    alone, divided where they meet ([`crate::skin::arranged`]), whatever becomes of the topology. That is no way for
//!    a local operation, in which a face moves the piece of the solid it belongs to and no other.
//!
//! 4. Where that gives nothing either, the solid fails with the failure of its own skin, which names what the caller
//!    sees. Where an offset was built but refuted, it fails with the place at which it is not the offset.
//!
//! In two cases nothing in the way an offset was built tells that it is the raw offset regularized. A skin takes a face
//! that keeps no region beside its neighbours out, whatever its image bounds elsewhere: that of the top of a boss that
//! moves down past the foot of the boss bounds a pit below it. And how the image of a face ends beside those of another
//! piece no one asks where pieces are combined. Such an offset stands only where the wall between the faces and their
//! images does not refute it ([`crate::skin::refuted`]): a refuted skin is taken by its pieces like one that fails, and
//! a refuted offset by pieces by the arrangement of its images.
//!
//! The pieces are temporary bodies of the world, removed once their offsets exist; the offset may be empty (a ring
//! thinner than twice the distance) or fall into several solids.

use std::cell::Cell;
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Convexity, EnclosedFace};
use pm_geometric_algorithms::Hints;
use pm_geometry::{Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    Box3, Comparison, DisjointSets, LINEAR_RESOLUTION, MAX_LOCAL_TOL, classify, compare_exact, floored_tolerance,
    touch_zone,
};
use pm_oriented_geometry::faces_space_box;
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BlendEdge, BlendKind, BlendSide, BodyCopy, BodyId, BodyKind, EdgeId, EdgeRef, FaceId, LaneRef, LoopSpec, VertexId,
    World,
};

use crate::boolean::{BoolOp, BooleanError};
use crate::merge;
use crate::patch;
use crate::sides;
use crate::skin::{self, FaceImage, Refuted, SkinCell, SkinError, SkinFace, Unarranged};

/// Why a solid has no offset.
#[derive(Clone, Debug, PartialEq)]
pub enum SolidOffsetError {
    /// The skin of the solid or of a piece of it fails, and no decomposition helps.
    Skin(SkinError),
    /// The boolean that combines the offsets of the pieces fails.
    Boolean(BooleanError),
    /// What was built is not the offset: over this face of the solid, or beside this edge of it
    /// ([`SkinFace::Step`]), the wall between the faces and their images would be thinner or thicker than the faces
    /// move.
    UnevenWall(SkinFace),
}

impl From<Refuted> for SolidOffsetError {
    fn from(refuted: Refuted) -> SolidOffsetError {
        SolidOffsetError::UnevenWall(match refuted {
            Refuted::EndsOver(edge) => SkinFace::Step(edge),
            Refuted::Lacks(face) | Refuted::Exceeds(face) => SkinFace::Image(face),
        })
    }
}

/// The kind of a feature standing on its feet, by the edges at its feet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FeatureKind {
    /// All edges at the feet are convex: the feature is a space the solid wraps, B = B₀ − M.
    Depression,
    /// All edges at the feet are concave: the feature stands on the solid, B = B₀ ∪ M.
    Protrusion,
}

impl FeatureKind {
    /// The boolean of a part of a feature of this kind with the solid that keeps what lies where no part of it may:
    /// what lies outside the solid for a protrusion (subtract), what lies inside it for a depression (intersect).
    fn misplaced(self) -> BoolOp {
        match self {
            FeatureKind::Protrusion => BoolOp::Subtract,
            FeatureKind::Depression => BoolOp::Intersect,
        }
    }
}

/// A feature of a solid standing on its feet ([`features`]).
///
/// Invariant: `faces` and the faces of `feet` are disjoint faces of one solid; every edge of a face of `faces` lies
/// between two faces of `faces` or on a loop of `feet`; each foot is a cut of the solid ([`cut_bounds`]): a loop of its face
/// that bounds a disc of the surface of the face on the side away from it ([`OrientedFaceRef::disc_loops`]), which lies
/// inside the solid for a protrusion and outside it for a depression. `faces` and `feet` are sets, each ascending
/// without repeats: a feature reached from two of its cuts, or joined of candidates that share a foot, is one value.
/// Established by [`features`] ([`walked`], [`joined`]).
#[derive(Clone, Debug, PartialEq, Eq)]
struct Feature {
    /// The faces beyond the feet, ascending.
    faces: Vec<FaceId>,
    /// The feet, ascending: a face of the solid and the place of one of its loops among its stored loops.
    feet: Vec<(FaceId, usize)>,
    kind: FeatureKind,
}

impl Feature {
    /// Whether this feature and `other` can be pieces of one decomposition: they share no face, and neither stands on
    /// a face of the other. A feature never holds another: its walk would cross the cut of the other from inside
    /// ([`walked`]).
    fn fits_beside(&self, other: &Feature) -> bool {
        let meets = |a: &Feature, b: &Feature| {
            a.faces.iter().any(|face| b.faces.binary_search(face).is_ok())
                || a.feet.iter().any(|(face, _)| b.faces.binary_search(face).is_ok())
        };
        !(meets(self, other) || meets(other, self))
    }
}

/// The edges of the loop at the place `index` among the loops of `face`, ascending: the ring of edges a cut there runs
/// along, the same from either face beside it.
fn ring_of(world: &World, face: FaceId, index: usize) -> Vec<EdgeId> {
    let mut edges: Vec<EdgeId> = world
        .face(face)
        .loops()
        .nth(index)
        .expect("a foot is a loop of its face")
        .lanes()
        .map(|lane| lane.edge().id())
        .collect();
    edges.sort_unstable();
    edges.dedup();
    edges
}

/// The features of `body` with their pieces: the parts of the solid (protrusions) or of the space outside it
/// (depressions) that discs cut off. A cut is a loop of a face that bounds a disc of the surface of the face on the side
/// away from it, which lies inside the solid where the edges of the loop are concave and outside it where they are
/// convex ([`cut_bounds`]). The candidates are the walks from the cuts in the order of the faces and their loops
/// ([`walked`]), with those continued into each other through the solid made one candidate, closed together, where
/// that closes ([`joined`]; `same_image` tells whether two faces have one image). A candidate is a feature where:
///
/// 1. the edges of all its feet are of one kind, concave or convex ([`kind_of`]);
/// 2. no feature taken runs along the ring of edges of one of its feet ([`ring_of`]): the two sides of one loop of
///    edges are two candidates for one cut, of which the first that holds is taken. A loop along the ring of a cap
///    (`caps`: the faces of `body` that closed it where it was cut off as a piece) is no cut at all: that cut is
///    taken already, and `body` is what lies beyond it;
/// 3. it fits beside every feature taken ([`Feature::fits_beside`]): no shared face, no foot on a face of another. A
///    feature that holds the cut of another is no candidate ([`walked`]): of a boss on a boss the upper is the feature,
///    and the lower is one of B₀, found where the image of B₀ fails in turn;
/// 4. its discs lie apart from each other and from those of the features taken ([`discs_apart`]);
/// 5. the piece of a depression ([`feature_piece`]) is bounded: turned, its normals point out of the region it
///    encloses ([`FaceAlgorithmsShellRef::points_outward`]).
///
/// Then B = B₀ ∪ M for a protrusion and B = B₀ − M for a depression as sets of points, and both are solids. Each
/// has fewer non-cap Faces than `body`. Every Loop of every cap is already excluded from the cuts.
/// Thus the Face of a foot is a non-cap Face outside the feature, absent from M. B₀ lacks the
/// non-cap Faces of the feature. Recursing over the pieces terminates.
///
/// # Cost
/// Per face the loops that bound discs, with the sign of the area of every loop that does not wind; per such loop the
/// convexity of its edges and, where they are of one kind, a copy of the body for its disc, one for the solid and one
/// boolean. Keep one box per cut. Per candidate a walk over its Faces and its piece. Per pair of its discs
/// with those after it and those taken, two box lookups and, only where the boxes meet, two copies of the
/// Body and two booleans. The candidates are joined ([`joined`]). Only
/// where the skin of the solid fails.
fn features(
    world: &mut World,
    body: BodyId,
    caps: &BTreeSet<FaceId>,
    same_image: &dyn Fn(FaceId, FaceId) -> bool,
) -> Vec<(Feature, Piece)> {
    let faces_of_body: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let cut_already: BTreeSet<Vec<EdgeId>> = caps
        .iter()
        .flat_map(|&cap| (0..world.face(cap).loops().count()).map(move |index| (cap, index)))
        .map(|(cap, index)| ring_of(world, cap, index))
        .collect();
    let mut cuts = BTreeMap::new();
    for &face in &faces_of_body {
        let mut kept = BTreeMap::new();
        for index in world.face(face).disc_loops() {
            if !cut_already.contains(&ring_of(world, face, index))
                && let Some(bounds) = cut_bounds(world, body, (face, index))
            {
                kept.insert(index, bounds);
            }
        }
        cuts.insert(face, kept);
    }
    let is_foot = |face: FaceId, index: usize| cuts[&face].contains_key(&index);
    // The candidates in the order of the cuts they start from, each once.
    let mut walks: Vec<Feature> = Vec::new();
    for &face in &faces_of_body {
        for &index in cuts[&face].keys() {
            if let Some(feature) = walked(world, face, index, &is_foot)
                && !walks.contains(&feature)
            {
                walks.push(feature);
            }
        }
    }
    let candidates = joined(world, body, walks, same_image);
    let mut found: Vec<(Feature, Piece)> = Vec::new();
    let mut rings: BTreeSet<Vec<EdgeId>> = BTreeSet::new();
    for (feature, closed) in candidates {
        let discard = |world: &mut World, closed: Option<Piece>| {
            if let Some(piece) = closed {
                world.remove_body(piece.body);
            }
        };
        if feature.feet.iter().any(|&(f, k)| rings.contains(&ring_of(world, f, k)))
            || !found.iter().all(|(other, _)| other.fits_beside(&feature))
        {
            discard(world, closed);
            continue;
        }
        // Each disc of the candidate against those after it and those of the features taken.
        let crossing = feature.feet.iter().enumerate().any(|(k, &foot)| {
            let bounds = cuts[&foot.0][&foot.1].expanded(MAX_LOCAL_TOL);
            let taken = found.iter().flat_map(|(other, _)| &other.feet);
            feature.feet[k + 1..]
                .iter()
                .chain(taken)
                .any(|&other| bounds.intersects(&cuts[&other.0][&other.1]) && !discs_apart(world, body, foot, other))
        });
        if crossing {
            discard(world, closed);
            continue;
        }
        let piece = match closed {
            Some(piece) => piece,
            None => feature_piece(world, body, &feature),
        };
        let bounded = feature.kind == FeatureKind::Protrusion
            || world.body(piece.body).shells().all(|shell| shell.points_outward(None));
        if !bounded {
            world.remove_body(piece.body);
            continue;
        }
        rings.extend(feature.feet.iter().map(|&(f, k)| ring_of(world, f, k)));
        found.push((feature, piece));
    }
    found
}

/// The candidates `walks` of `body` ([`walked`]) with those continued into each other through the solid made one
/// feature, closed together: two candidates of one kind that fit beside each other ([`Feature::fits_beside`]: not the
/// two sides of one cut) are continued into each other where a face of each across a foot of it that is one ring lies
/// on the same surface as the other, facing the same side, with the same image (`same_image`). Such candidates, and those continued into them in turn, are one feature where its faces close it
/// by themselves ([`closed_by_own_faces`]): the patch of all its caps makes those faces one face over the band of
/// their surface their rings bound together, and the solid closed lies in the solid. Then it stands in the place of
/// the first of them, with its piece; otherwise they are candidates each alone in its own place, closed later
/// ([`feature_piece`]).
///
/// # Cost
/// Per pair of candidates the surfaces of the faces across their feet; per group of more than one candidate a copy of
/// the body for its caps, their patch and one boolean ([`closed_by_own_faces`]).
fn joined(
    world: &mut World,
    body: BodyId,
    walks: Vec<Feature>,
    same_image: &dyn Fn(FaceId, FaceId) -> bool,
) -> Vec<(Feature, Option<Piece>)> {
    // Per candidate the faces of it across a foot that is one ring.
    let across_rings = |feature: &Feature| -> Vec<FaceId> {
        feature
            .feet
            .iter()
            .filter_map(|&(face, index)| {
                let foot = world
                    .face(face)
                    .loops()
                    .nth(index)
                    .expect("a foot is a loop of its face");
                let mut lanes = foot.lanes();
                let (Some(lane), None) = (lanes.next(), lanes.next()) else {
                    return None;
                };
                let ring = lane.edge();
                if ring.start().is_some() || ring.end().is_some() {
                    return None;
                }
                ring.lanes()
                    .find(|other| other.id() != lane.id())
                    .map(|other| other.face().id())
            })
            .filter(|face| feature.faces.binary_search(face).is_ok())
            .collect()
    };
    let rings: Vec<Vec<FaceId>> = walks.iter().map(across_rings).collect();
    let continued = |a: usize, b: usize| {
        walks[a].kind == walks[b].kind
            && walks[a].fits_beside(&walks[b])
            && rings[a].iter().any(|&p| {
                rings[b].iter().any(|&q| {
                    let (fp, fq) = (world.face(p), world.face(q));
                    fp.surface() == fq.surface() && fp.facing() == fq.facing() && same_image(p, q)
                })
            })
    };
    let mut sets = DisjointSets::new(walks.len());
    for a in 0..walks.len() {
        for b in a + 1..walks.len() {
            if continued(a, b) {
                sets.union(a, b);
            }
        }
    }
    let order: Vec<usize> = (0..walks.len()).collect();
    // Each candidate at the place of the first walk it holds.
    let mut placed: Vec<(usize, Feature, Option<Piece>)> = Vec::with_capacity(walks.len());
    for group in sets.groups_of(&order) {
        let first = *group.iter().min().expect("a group has a member");
        if group.len() > 1 {
            let mut faces: Vec<FaceId> = group.iter().flat_map(|&k| walks[k].faces.iter().copied()).collect();
            faces.sort_unstable();
            faces.dedup();
            let mut feet: Vec<(FaceId, usize)> = group.iter().flat_map(|&k| walks[k].feet.iter().copied()).collect();
            feet.sort_unstable();
            feet.dedup();
            let together = Feature {
                faces,
                feet,
                kind: walks[first].kind,
            };
            let capped = feature_solid(world, body, &together);
            let closed = closed_by_own_faces(world, body, &capped, &together);
            world.remove_body(capped.body);
            if let Some(piece) = closed {
                placed.push((first, together, Some(piece)));
                continue;
            }
        }
        placed.extend(group.iter().map(|&k| (k, walks[k].clone(), None)));
    }
    placed.sort_by_key(|&(at, _, _)| at);
    placed.into_iter().map(|(_, feature, piece)| (feature, piece)).collect()
}

/// The candidate feature beyond the cut at the place `index` among the loops of `face` ([`features`]): the faces across
/// it, and those collected from them across their edges up to faces they reach only at cuts (`is_foot`), with the cuts
/// reached as its feet and its kind. Across the cut it starts at, every face is beyond it and joins the feature, also
/// at a cut of its own (two balls united, each across the one loop of the other). None where its faces reach the face
/// or a face of its feet again at a loop that is no cut; where they reach a cut on one of their own faces, which then
/// lies inside the feature (the lower of a boss on a boss, whose top carries the cut of the upper); where it has no
/// face; or where its feet are of no one kind.
///
/// # Cost
/// O(lanes of its faces), and the convexity of every edge of its feet at one place.
fn walked(world: &World, face: FaceId, index: usize, is_foot: &dyn Fn(FaceId, usize) -> bool) -> Option<Feature> {
    let mut feet = vec![(face, index)];
    let mut faces: BTreeSet<FaceId> = BTreeSet::new();
    let mut queue: Vec<FaceId> = Vec::new();
    // The faces across the lanes of a loop: each joins the feature, or is a foot where its lane lies on a cut of it.
    let across = |lanes: Vec<pm_topology::LaneRef<'_>>,
                  at_start: bool,
                  faces: &mut BTreeSet<FaceId>,
                  feet: &mut Vec<(FaceId, usize)>,
                  queue: &mut Vec<FaceId>|
     -> bool {
        for lane in lanes {
            for other in lane.edge().lanes().filter(|l| l.id() != lane.id()) {
                let beyond = other.face();
                let at = beyond
                    .loops()
                    .position(|l| l.id() == other.r#loop().id())
                    .expect("a lane lies on a loop of its face");
                if !at_start && is_foot(beyond.id(), at) {
                    if faces.contains(&beyond.id()) {
                        return false;
                    }
                    if !feet.contains(&(beyond.id(), at)) {
                        feet.push((beyond.id(), at));
                    }
                } else if beyond.id() == face || feet.iter().any(|(f, _)| *f == beyond.id()) {
                    // The feature reaches a face of its feet at another loop: it is part of the rest.
                    return false;
                } else if faces.insert(beyond.id()) {
                    queue.push(beyond.id());
                }
            }
        }
        true
    };
    let start = world
        .face(face)
        .loops()
        .nth(index)
        .expect("a foot is a loop of its face")
        .lanes()
        .collect();
    if !across(start, true, &mut faces, &mut feet, &mut queue) {
        return None;
    }
    while let Some(next) = queue.pop() {
        if !across(
            world.face(next).lanes().collect(),
            false,
            &mut faces,
            &mut feet,
            &mut queue,
        ) {
            return None;
        }
    }
    if faces.is_empty() {
        return None;
    }
    let kind = kind_of(world, &feet, no_kind)?;
    feet.sort_unstable();
    Some(Feature {
        faces: faces.into_iter().collect(),
        feet,
        kind,
    })
}

/// The kind of the feature with the feet `feet` ([`FeatureKind`]), by every edge of the feet in its middle: a sharp
/// edge by its convexity, a smooth one by what `smooth` reads of its lane in the foot there. None where an edge has
/// no kind or the edges are of both kinds.
///
/// # Cost
/// Per edge its convexity at one place, and `smooth` per smooth edge.
fn kind_of(
    world: &World,
    feet: &[(FaceId, usize)],
    smooth: impl Fn(LaneRef<'_>, f64) -> Option<FeatureKind>,
) -> Option<FeatureKind> {
    let mut kind = None;
    for &(face, index) in feet {
        let foot = world
            .face(face)
            .loops()
            .nth(index)
            .expect("a foot is a loop of its face");
        for lane in foot.lanes() {
            let edge = lane.edge();
            let t = (edge.t0() + edge.t1()) / 2.0;
            let this = match edge.convexity(t) {
                Convexity::Convex(_) => FeatureKind::Depression,
                Convexity::Concave(_) => FeatureKind::Protrusion,
                Convexity::Smooth => smooth(lane, t)?,
            };
            if kind.is_some_and(|k| k != this) {
                return None;
            }
            kind = Some(this);
        }
    }
    kind
}

/// A smooth edge of a foot has no kind: the faces of a feature meet what they stand on at sharp edges
/// ([`kind_of`]).
fn no_kind(_: LaneRef<'_>, _: f64) -> Option<FeatureKind> {
    None
}

/// The kind of what stands across the lane `lane` of a loop at the parameter `t` of its smooth edge, where the face
/// across is the band of a blend ([`kind_of`]): the kind of the edge that blend rounds. A blend is the blend of the
/// edge between its supports: under it the face of the lane goes on to that edge, concave where the band bends
/// towards its normal against the face of the lane across the edge, convex where away from it. None where the face
/// across is no such band (the band of a lip lies in the disc of the face beside it), where a face has no
/// curvature there (at a pole), and where the band does not part from the face of the lane by the tolerance of the
/// edge over its own extent.
///
/// # Cost
/// The second derivatives of both surfaces at one place, and the box of the band.
fn kind_under_a_blend(lane: LaneRef<'_>, t: f64) -> Option<FeatureKind> {
    let edge = lane.edge();
    let band = edge
        .lanes()
        .find(|other| other.id() != lane.id())
        .filter(|other| matches!(other.face().blend(), Some(BlendKind::Section(_, _))))?;
    let bends = band.normal_curvature_across(t)? - lane.normal_curvature_across(t)?;
    let extent = band.face().space_box().diagonal();
    match touch_zone(extent, bends, floored_tolerance(edge.tolerance())) {
        Comparison::Within => None,
        Comparison::Greater | Comparison::Less => {
            let towards = compare_exact(
                bends,
                0.0,
                "the sign of a difference of curvatures that parts two surfaces beyond the tolerance, so not zero",
            );
            Some(match towards {
                Ordering::Greater => FeatureKind::Protrusion,
                Ordering::Less | Ordering::Equal => FeatureKind::Depression,
            })
        }
    }
}

/// A piece of a decomposed solid: a temporary body, per face of it the face of the solid it comes from, with whether
/// its normal points the other way, and per edge of it that is a copy of an edge of the solid, that edge.
///
/// Invariant: every face of the body is a key of `sources`, and every edge of it that is the image of an edge of the
/// solid a key of `edges`: a piece removes faces of a copy of the solid and rebuilds faces on the edges they had, or
/// patches such a copy, whose every face is the image of one of the copy and whose every edge is the image of one or
/// an edge where faces of the piece meet anew ([`patch::Patched`]), which the solid does not hold. Established by the
/// functions that take pieces.
struct Piece {
    body: BodyId,
    sources: BTreeMap<FaceId, (FaceId, bool)>,
    edges: BTreeMap<EdgeId, EdgeId>,
}

impl Piece {
    /// The caps of the piece: its faces that come from a cap of the solid it was taken from (`caps`), and, for the
    /// piece of `feature`, those that close it at its feet, which come from no face of the feature.
    fn caps(&self, caps: &BTreeSet<FaceId>, feature: Option<&Feature>) -> BTreeSet<FaceId> {
        self.sources
            .iter()
            .filter(|(_, (old, _))| {
                caps.contains(old) || feature.is_some_and(|feature| feature.faces.binary_search(old).is_err())
            })
            .map(|(&new, _)| new)
            .collect()
    }

    /// The cell of the skin of the solid the piece was taken from that the cell `cell` of the skin of the piece stands
    /// for: a face and a step edge of the piece as the face and the edge of the solid they come from, so that a caller
    /// of the offset of the solid names the cells of every piece by its own objects. A step edge where faces of the
    /// piece meet anew is the image of no edge of the solid and stays as it is named, an edge the solid does not hold.
    fn source_of<'a>(&self, cell: SkinCell<'a>) -> SkinCell<'a> {
        match cell {
            SkinCell::Body => SkinCell::Body,
            SkinCell::Face(face, name) => SkinCell::Face(
                self.sources
                    .get(&face)
                    .expect("every face of a piece comes from a face of its solid")
                    .0,
                name,
            ),
            SkinCell::Step(edge, name) => SkinCell::Step(self.edges.get(&edge).copied().unwrap_or(edge), name),
        }
    }
}

/// The copies of the edges of a copy of a body, each to the edge it copies.
fn copied_edges(copy: &BodyCopy) -> BTreeMap<EdgeId, EdgeId> {
    copy.edges.iter().map(|&(old, new)| (new, old)).collect()
}

/// B₀: a copy of `body` without the faces of `features`, every face with a foot closed over it ([`close_feet`]); with
/// it the faces of `body` made one with another over their feet, each with the face of the lowest ID among them,
/// which the face of the piece comes from.
///
/// # Cost
/// A copy of the body; per face with a foot its loops rebuilt.
fn without_features(world: &mut World, body: BodyId, features: &[Feature]) -> (Piece, Vec<(FaceId, FaceId)>) {
    let copy = world.copy_body_mapped(body);
    let image: BTreeMap<FaceId, FaceId> = copy.faces.iter().copied().collect();
    let mut sources: BTreeMap<FaceId, (FaceId, bool)> =
        copy.faces.iter().map(|&(old, new)| (new, (old, false))).collect();
    let feet: Vec<(FaceId, usize)> = features.iter().flat_map(|f| f.feet.iter().copied()).collect();
    let faces: Vec<FaceId> = features.iter().flat_map(|f| f.faces.iter().copied()).collect();
    for face in &faces {
        sources.remove(&image[face]);
    }
    let mut made_one: Vec<(FaceId, FaceId)> = Vec::new();
    for (face, rebuilt) in close_feet(world, &image, &feet, &faces) {
        sources.remove(&image[&face]);
        let first = sources.entry(rebuilt).or_insert((face, false)).0;
        if first != face {
            made_one.push((face, first));
        }
    }
    world.regroup_shells(copy.body);
    let piece = Piece {
        body: copy.body,
        sources,
        edges: copied_edges(&copy),
    };
    (piece, made_one)
}

/// The feet of `faces` as a feature: the loops of the other faces of the body that `faces` border, each a loop that
/// bounds a disc of the surface of its face on the side away from it ([`OrientedFaceRef::disc_loops`]) and every lane
/// of which borders a face of `faces`; each foot as its face and the place of the loop among its loops, in the order
/// the faces of `faces` and their lanes reach them. None where `faces` is empty, or a face of it borders another face
/// on a loop that is no such foot, or has an edge with no face beyond it: then `faces` stand on no feet.
///
/// # Preconditions
/// `faces` are faces of one body.
///
/// # Cost
/// O(lanes of `faces` and of their feet), and per face beyond them the loops that bound discs.
pub(crate) fn feet_of(world: &World, faces: &BTreeSet<FaceId>) -> Option<Vec<(FaceId, usize)>> {
    let mut feet: Vec<(FaceId, usize)> = Vec::new();
    for &face in faces {
        for lane in world.face(face).lanes() {
            let mut beyond_any = false;
            for other in lane.edge().lanes().filter(|l| l.id() != lane.id()) {
                beyond_any = true;
                let beyond = other.face();
                if faces.contains(&beyond.id()) {
                    continue;
                }
                let at = beyond
                    .loops()
                    .position(|l| l.id() == other.r#loop().id())
                    .expect("a lane lies on a loop of its face");
                if feet.contains(&(beyond.id(), at)) {
                    continue;
                }
                let foot = beyond.loops().nth(at).expect("the loop of a lane of the face");
                let all_border = foot.lanes().all(|l| {
                    l.edge()
                        .lanes()
                        .any(|o| o.id() != l.id() && faces.contains(&o.face().id()))
                });
                if !all_border || !beyond.disc_loops().contains(&at) {
                    return None;
                }
                feet.push((beyond.id(), at));
            }
            if !beyond_any {
                return None;
            }
        }
    }
    (!feet.is_empty()).then_some(feet)
}

/// Closes the feet `feet` over the faces `faces` of a feature in place, on the images of the faces of
/// the solid (`image`, e.g. those of a copy): the image of every face with a foot is rebuilt without the loops of its
/// feet ([`rebuilt_without`]), keeping its edges, and then the images of `faces` are removed, with the edges and
/// vertices only they used. Faces with a foot that lie on one surface facing one side, each of which holds the other
/// once it has grown over the discs of its feet ([`grown_holds`]), are rebuilt as one face with the loops both have
/// left: two caps of one sphere, each beyond the foot of the other, are the whole sphere. Returns per face with a
/// foot its rebuilt image, in the order of the faces; faces made one have the same image. The shells are not
/// regrouped.
///
/// # Preconditions
/// `feet` are the feet of `faces` ([`feet_of`]), and `image` maps every face of both to its image, whose loops are
/// those of the face in the same order.
///
/// # Cost
/// Per face with a foot its loops rebuilt; per two faces with a foot on one surface a point inside one and its
/// classification against the loops of the other; per face of `faces` its removal.
pub(crate) fn close_feet(
    world: &mut World,
    image: &BTreeMap<FaceId, FaceId>,
    feet: &[(FaceId, usize)],
    faces: &[FaceId],
) -> Vec<(FaceId, FaceId)> {
    let mut by_face: BTreeMap<FaceId, Vec<usize>> = BTreeMap::new();
    for &(face, index) in feet {
        by_face.entry(face).or_default().push(index);
    }
    // Per face with a foot its image and the places of its feet, ascending by the face.
    let grown: Vec<(FaceId, FaceId, Vec<usize>)> = by_face
        .into_iter()
        .map(|(face, closed)| (face, image[&face], closed))
        .collect();
    let parts: Vec<_> = grown
        .iter()
        .map(|(_, face, closed)| (*face, closed.as_slice()))
        .collect();
    let mut rebuilt: Vec<(FaceId, FaceId)> = Vec::with_capacity(grown.len());
    for together in grown_together(world, &parts) {
        let joined: Vec<_> = together.iter().map(|&k| parts[k]).collect();
        let new = rebuilt_without(world, &joined);
        rebuilt.extend(together.iter().map(|&k| (grown[k].0, new)));
    }
    rebuilt.sort_unstable();
    for face in faces {
        world.remove_face(image[face]);
    }
    rebuilt
}

/// Groups the indices of different Faces on the same oriented Surface that grow over each other
/// when the given Loops close. Two feet on the same Face bound separate discs.
///
/// # Cost
/// One pair of containment queries per pair on a common Surface, with O(parts) storage.
fn grown_together(world: &World, parts: &[(FaceId, &[usize])]) -> Vec<Vec<usize>> {
    let mut sets = DisjointSets::new(parts.len());
    for (a, &(first, loops)) in parts.iter().enumerate() {
        for (b, &(second, other)) in parts.iter().enumerate().skip(a + 1) {
            if first != second && grown_holds(world, first, loops, second) && grown_holds(world, second, other, first) {
                sets.union(a, b);
            }
        }
    }
    sets.groups()
}

/// Whether `face`, grown over the discs of its loops at the places `closed` (the face without those loops), holds
/// `other`: a face on the surface of `face` that faces the same side, a point inside which lies inside the grown
/// face. Faces of one solid on one surface do not overlap, so `other` lies in the grown face whole or not at all.
/// False where the classification of the point is degenerate.
///
/// # Cost
/// A point inside `other` and its classification against the loops of `face`.
fn grown_holds(world: &World, face: FaceId, closed: &[usize], other: FaceId) -> bool {
    let (face, other) = (world.face(face), world.face(other));
    if !(face.surface() == other.surface() && face.facing() == other.facing()) {
        return false;
    }
    let loops: Vec<LoopSpec> = face
        .loops()
        .enumerate()
        .filter(|(k, _)| !closed.contains(k))
        .map(|(_, l)| LoopSpec {
            lanes: l.lanes().map(|lane| lane.spec()).collect(),
        })
        .collect();
    face.try_classify_against(&loops, other.inner_point()) == Some(Containment::Inside)
}

/// Rebuilds the faces of `parts`, faces of one surface that face one side, as one face without the loops of each at
/// its places given: the faces are stripped and one face is added with their other loops, their edges kept, in the
/// shell and with the name and the blend of the first. The new face.
///
/// # Preconditions
/// At least one part.
fn rebuilt_without(world: &mut World, parts: &[(FaceId, &[usize])]) -> FaceId {
    let first = world.face(parts[0].0);
    let (shell, surface, facing, name, blend) = (
        first.shell().id(),
        first.surface().clone(),
        first.facing(),
        first.name().clone(),
        first.blend().cloned(),
    );
    let kept = || {
        parts.iter().flat_map(|&(face, closed)| {
            world
                .face(face)
                .loops()
                .enumerate()
                .filter(move |(k, _)| !closed.contains(k))
                .map(|(_, l)| l)
        })
    };
    let loops: Vec<LoopSpec> = kept()
        .map(|l| LoopSpec {
            lanes: l.lanes().map(|lane| lane.spec()).collect(),
        })
        .collect();
    let sides: Vec<Option<BlendSide>> = kept().flat_map(|l| l.lanes()).map(|lane| lane.blend_side()).collect();
    for &(face, _) in parts {
        world.strip_face(face);
    }
    let new = world.add_face(shell, surface, facing, name, blend, loops);
    world.face_mut(new).set_blend_sides(&sides);
    new
}

/// Replaces the face `face` by a cap per loop of it at the places `loops`: the disc each bounds on the surface of the
/// face on the side away from it, the face turned around and bounded by that loop alone, with its name. The face is
/// removed; an edge of it stays where a cap or another face runs along it, and is removed with it otherwise (a slit,
/// an edge to a face that was removed the same way). The caps in the order of `loops`.
///
/// # Preconditions
/// Every place of `loops` is that of a loop of `face`.
///
/// # Cost
/// The lanes of the face visited and those of the loops copied; one face added per cap.
fn caps_on(world: &mut World, face: FaceId, loops: &[usize]) -> Vec<FaceId> {
    let old = world.face(face);
    let (shell, surface, facing, name) = (
        old.shell().id(),
        old.surface().clone(),
        old.facing(),
        old.name().clone(),
    );
    let specs: Vec<LoopSpec> = loops
        .iter()
        .map(|&index| LoopSpec {
            lanes: old
                .loops()
                .nth(index)
                .expect("a foot is a loop of its face")
                .lanes()
                .map(|lane| lane.spec())
                .collect(),
        })
        .collect();
    let edges: BTreeSet<EdgeId> = old.lanes().map(|lane| lane.edge().id()).collect();
    world.strip_face(face);
    let caps = specs
        .into_iter()
        .map(|spec| {
            world.add_face(
                shell,
                surface.clone(),
                facing.reversed(),
                name.clone(),
                None,
                vec![spec],
            )
        })
        .collect();
    for edge in edges {
        if world.edge(edge).lanes().next().is_none() {
            world.remove_edge(edge);
        }
    }
    caps
}

/// The feet `feet` grouped by their faces: per face the places of its loops that are feet, in the order of the faces.
fn feet_by_face(feet: &[(FaceId, usize)]) -> BTreeMap<FaceId, Vec<usize>> {
    let mut by_face: BTreeMap<FaceId, Vec<usize>> = BTreeMap::new();
    for &(face, index) in feet {
        by_face.entry(face).or_default().push(index);
    }
    by_face
}

/// The solid of `feature` of `body`: a copy of its Faces closed on the Surfaces of its feet and turned
/// around for a depression. Where two feet grow over each other on a common Surface, their rims bound
/// one cap with both Loops. Its source is the first of those feet in Face order.
///
/// # Cost
/// A copy of the Body, the caps of its feet and their grouping ([`grown_together`]).
fn feature_solid(world: &mut World, body: BodyId, feature: &Feature) -> Piece {
    let copy = world.copy_body_mapped(body);
    let image: BTreeMap<FaceId, FaceId> = copy.faces.iter().copied().collect();
    let turned = feature.kind == FeatureKind::Depression;
    let mut sources = BTreeMap::new();
    let mut caps = Vec::with_capacity(feature.feet.len());
    for (face, loops) in feet_by_face(&feature.feet) {
        caps.extend(caps_on(world, image[&face], &loops));
    }
    let feet: Vec<_> = feature
        .feet
        .iter()
        .map(|(f, k)| (*f, std::slice::from_ref(k)))
        .collect();
    for group in grown_together(world, &feet) {
        let first = group[0];
        let cap = if group.len() == 1 {
            caps[first]
        } else {
            let parts: Vec<_> = group.iter().map(|&k| (caps[k], &[][..])).collect();
            rebuilt_without(world, &parts)
        };
        // The cap faces against its Face. A depression turns it back.
        sources.insert(cap, (feet[first].0, !turned));
    }
    for &(old, new) in &copy.faces {
        if feature.faces.binary_search(&old).is_ok() {
            sources.insert(new, (old, turned));
        } else if !feature.feet.iter().any(|(foot, _)| *foot == old) {
            world.remove_face(new);
        }
    }
    world.regroup_shells(copy.body);
    if turned {
        let shells: Vec<_> = world.body(copy.body).shells().map(|s| s.id()).collect();
        for shell in shells {
            world.reverse_shell(shell);
        }
    }
    Piece {
        body: copy.body,
        sources,
        edges: copied_edges(&copy),
    }
}

/// The discs of the feet `feet` of `body` as a sheet: a copy of the body of which only a cap on every foot is left
/// ([`caps_on`]), each the disc its loop bounds on the surface of its face, facing against the face. Returns the sheet
/// and its caps in the order of `feet` grouped by face.
///
/// # Cost
/// A copy of the body, of which all faces but the caps are removed.
fn disc_sheet(world: &mut World, body: BodyId, feet: &[(FaceId, usize)]) -> (BodyId, Vec<FaceId>) {
    let copy = world.copy_body_mapped(body);
    let image: BTreeMap<FaceId, FaceId> = copy.faces.iter().copied().collect();
    let by_face = feet_by_face(feet);
    let mut caps = Vec::new();
    for (face, loops) in &by_face {
        caps.extend(caps_on(world, image[face], loops));
    }
    for &(old, new) in &copy.faces {
        if !by_face.contains_key(&old) {
            world.remove_face(new);
        }
    }
    world.regroup_shells(copy.body);
    world.body_mut(copy.body).set_kind(BodyKind::Sheet);
    (copy.body, caps)
}

/// The box of the disc of `foot` when it cuts `body`. It lies inside the solid where the Edges of the
/// foot are concave (a protrusion stands on it), outside where they are convex (a depression opens there), apart from
/// its rim, which lies on edges of the solid. Decided by the boolean of the disc as a sheet of one face
/// ([`disc_sheet`]) with a copy of the solid: the pieces of the disc outside the solid (subtract) for a protrusion,
/// inside it (intersect) for a depression, of which there must be none. None where the edges of the foot are smooth or
/// of both kinds ([`kind_of`]), or where the boolean fails to establish the cut.
///
/// # Cost
/// The convexity of every edge of the foot at one place; a copy of the body for the sheet and one for the boolean,
/// and one boolean.
fn cut_bounds(world: &mut World, body: BodyId, foot: (FaceId, usize)) -> Option<Box3> {
    let kind = kind_of(world, &[foot], no_kind)?;
    let (sheet, discs) = disc_sheet(world, body, &[foot]);
    let bounds = world.face(discs[0]).space_box();
    let solid = world.copy_body(body);
    leaves_nothing(world, sheet, &[solid], kind.misplaced())?.then_some(bounds)
}

/// Whether the discs of the feet `a` and `b` of `body` lie apart: neither cuts through the other, so that each lies on
/// one side of the other, apart from points where they touch. For discs whose boxes meet, this is
/// decided by two booleans of the discs as sheets ([`disc_sheet`]): `a` lies on one side of `b` where nothing of it
/// lies in front of `b` (subtract) or nothing behind it (intersect). False where a boolean fails: that they lie apart is
/// not known.
///
/// # Preconditions
/// `a` and `b` run along different rings of edges ([`ring_of`]).
///
/// # Cost
/// A copy of the Body per disc, two booleans and one copy of each disc per boolean.
fn discs_apart(world: &mut World, body: BodyId, a: (FaceId, usize), b: (FaceId, usize)) -> bool {
    let (sheet_a, _) = disc_sheet(world, body, &[a]);
    let (sheet_b, _) = disc_sheet(world, body, &[b]);
    let apart = {
        let sides = [BoolOp::Subtract, BoolOp::Intersect].map(|op| {
            let (target, tool) = (world.copy_body(sheet_a), world.copy_body(sheet_b));
            leaves_nothing(world, target, &[tool], op)
        });
        match sides {
            [Some(front), Some(behind)] => front || behind,
            _ => false,
        }
    };
    world.remove_body(sheet_a);
    world.remove_body(sheet_b);
    apart
}

/// Whether the boolean `op` of `target` with `tools` leaves nothing. All bodies are used up, and whatever the boolean
/// leaves is removed. None where the boolean fails: whether anything is left is not known.
///
/// # Cost
/// One boolean.
pub(crate) fn leaves_nothing(world: &mut World, target: BodyId, tools: &[BodyId], op: BoolOp) -> Option<bool> {
    let (left, nothing) = match crate::boolean::boolean(world, target, tools, op) {
        Ok(done) => {
            let nothing = done.bodies.is_empty();
            (done.bodies, Some(nothing))
        }
        Err(_) => (Vec::new(), None),
    };
    for made in left.into_iter().chain([target]).chain(tools.iter().copied()) {
        if world.bodies().try_get(made).is_some() {
            world.remove_body(made);
        }
    }
    nothing
}

/// The solid M of `feature` of `body`, closed by its own faces where they close it within the solid
/// ([`closed_by_own_faces`]), else by caps on the surfaces of its feet ([`feature_solid`]). Before any image both are
/// the same piece of the decomposition, B = B₀ ∪ M for a protrusion and B = B₀ − M for a depression; closed by its own
/// faces, M does not hold its feet as edges, so that its image meets the image of B₀ wherever the boolean finds.
///
/// # Cost
/// That of [`feature_solid`], and of [`closed_by_own_faces`] on it.
fn feature_piece(world: &mut World, body: BodyId, feature: &Feature) -> Piece {
    let capped = feature_solid(world, body, feature);
    match closed_by_own_faces(world, body, &capped, feature) {
        Some(closed) => {
            world.remove_body(capped.body);
            closed
        }
        None => capped,
    }
}

/// The solid of `feature` of `body` closed by its own faces: the caps of `capped` ([`feature_solid`]) deleted and
/// patched ([`patch::patched_beside`]), the faces of the feature beside its feet grown on their surfaces over them until
/// they meet (the column standing in a ball, closed by its side and its start: the whole column). None where they do
/// not close so, or where the solid they bound does not lie where the feature does ([`lies_where`]): then what grew
/// would change the solid, and the caps close it. `capped` stays as it is.
///
/// # Cost
/// The patch of the caps, the skin of `capped` at distance 0 where they are no faces standing on feet; where it
/// closes, a copy of it and of `body` and one boolean.
fn closed_by_own_faces(world: &mut World, body: BodyId, capped: &Piece, feature: &Feature) -> Option<Piece> {
    let caps: Vec<FaceId> = capped
        .sources
        .iter()
        .filter(|(_, (old, _))| feature.feet.iter().any(|(foot, _)| foot == old))
        .map(|(&new, _)| new)
        .collect();
    let patched = patch::patched_beside(world, &caps).ok()?;
    if !lies_where(world, patched.body, body, feature.kind) {
        world.remove_body(patched.body);
        return None;
    }
    let sources = patched
        .faces
        .iter()
        .map(|(&new, old)| (new, capped.sources[old]))
        .collect();
    let edges = patched
        .edges
        .iter()
        .map(|(&new, old)| (new, capped.edges[old]))
        .collect();
    Some(Piece {
        body: patched.body,
        sources,
        edges,
    })
}

/// Whether the solid `piece` lies where a feature of the kind `kind` of `body` lies: within `body` for a protrusion
/// (nothing of it is left once `body` is taken away), outside it for a depression (it shares no volume with it), by a
/// boolean of copies of both. False where the boolean fails: that it lies so is not known.
///
/// # Cost
/// A copy of both bodies and one boolean.
fn lies_where(world: &mut World, piece: BodyId, body: BodyId, kind: FeatureKind) -> bool {
    let (copy, tool) = (world.copy_body(piece), world.copy_body(body));
    leaves_nothing(world, copy, &[tool], kind.misplaced()) == Some(true)
}

/// The pieces of a solid of several shells: every shell whose normals point out of the region it encloses
/// ([`FaceAlgorithmsShellRef::points_outward`]) as a solid of its own, a lump, and every other shell as the solid of
/// the cavity it bounds, turned around so that its normals point out of the cavity. A solid made here without its
/// features may be several lumps (two flanges without the neck between them); by its orientation, not by its place
/// among the shells, a shell is the one or the other. The lumps first, then the cavities, each in the order of the
/// shells.
///
/// # Cost
/// The orientation of every shell, each usually one segment against the faces of its shell, and a copy of the body
/// per shell, of which the faces of the other shells are removed.
fn shell_pieces(world: &mut World, body: BodyId) -> (Vec<Piece>, Vec<Piece>) {
    let shells: Vec<(Vec<FaceId>, bool)> = world
        .body(body)
        .shells()
        .map(|shell| (shell.faces().map(|f| f.id()).collect(), shell.points_outward(None)))
        .collect();
    let piece = |world: &mut World, keep: &[FaceId], turned: bool| {
        let copy = world.copy_body_mapped(body);
        let mut sources = BTreeMap::new();
        for &(old, new) in &copy.faces {
            if keep.contains(&old) {
                sources.insert(new, (old, turned));
            } else {
                world.remove_face(new);
            }
        }
        world.regroup_shells(copy.body);
        if turned {
            let shells: Vec<_> = world.body(copy.body).shells().map(|s| s.id()).collect();
            for shell in shells {
                world.reverse_shell(shell);
            }
        }
        Piece {
            body: copy.body,
            sources,
            edges: copied_edges(&copy),
        }
    };
    let mut pieces = |lump: bool| -> Vec<Piece> {
        shells
            .iter()
            .filter(|&&(_, outward)| outward == lump)
            .map(|(faces, _)| piece(world, faces, !lump))
            .collect()
    };
    let lumps = pieces(true);
    (lumps, pieces(false))
}

/// How a solid is read whose image is taken ([`regularized`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Reading {
    /// The solid is the set of points its boundary encloses, and its image the regularized image of that boundary:
    /// an offset of the solid, the inner side of a hollow. Its skin is its image wherever the skin holds
    /// ([`skin::solid_skin`]).
    Boundary,
    /// The solid is what it is made of: a face belongs to one piece of it and moves that piece alone (the end of a
    /// column standing in a ball shortens the column and leaves the ball whole). Its skin is its image only where the
    /// skin holds and is still the union of the images of the pieces ([`uncovered`], [`sides::not_the_union`],
    /// [`sides::skin_left_the_union`]).
    Pieces,
}

/// How far the image of a solid may reach ([`regularized`], [`decomposed`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Extent {
    /// The solid stays: its image is a solid, bounded.
    Bounded,
    /// The solid is taken away from another (a depression, a cavity, and every piece of one): its image takes away
    /// only what is there, so it may reach as far as its sides let it, bounded or not.
    AsFarAsItsSides,
}

/// See [`crate::OperationsWorld::offset_solid`]: by the skin of the solid ([`by_skin`]), unless a face is missing from
/// it and it is refuted ([`skin::refuted`]); where that gives nothing by the pieces of the solid ([`by_pieces`]),
/// unless they are refuted; and where they give nothing either by the arrangement of the raw images
/// ([`skin::arranged`]). Where that gives nothing as well, the first place at which one of them is no offset is what is
/// told, and where none is known what kept the pieces from being combined.
pub(crate) fn offset_solid(
    world: &mut World,
    body: BodyId,
    image: impl Fn(FaceId) -> FaceImage,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> Result<Vec<BodyId>, SolidOffsetError> {
    let (reading, caps) = (Reading::Boundary, BTreeSet::new());
    let images = images_of(world, body, image, &name);
    // The solids, unless they are refuted: then they go, and the place at which they are is told.
    let proven = |world: &mut World, solids: Vec<BodyId>| match skin::refuted(world, body, &images, &solids) {
        None => Ok(solids),
        Some(place) => {
            for solid in solids {
                world.remove_body(solid);
            }
            Err(SolidOffsetError::from(place))
        }
    };
    let failure = match by_skin(world, body, &images, &name, reading) {
        Ok(Ok(skin)) if skin.is_whole => return Ok(skin.solids),
        Ok(Ok(skin)) => match proven(world, skin.solids) {
            Ok(solids) => return Ok(solids),
            Err(refuted) => refuted,
        },
        Ok(Err(failure)) => SolidOffsetError::Skin(failure),
        Err(failure) => failure,
    };
    let pieces = by_pieces(
        world,
        body,
        &caps,
        &images,
        &name,
        reading,
        Extent::Bounded,
        failure.clone(),
    );
    let of_pieces = match pieces.and_then(|solids| proven(world, solids)) {
        Ok(solids) => return Ok(solids),
        Err(failure) => failure,
    };
    skin::arranged(world, body, &images, &name).map_err(|unarranged| {
        let of_arrangement = match unarranged {
            Unarranged::Refuted(place) => Some(SolidOffsetError::from(place)),
            Unarranged::NotAWall
            | Unarranged::NoImage(_)
            | Unarranged::EndsBefore(_)
            | Unarranged::Arrangement(_)
            | Unarranged::Untold(_)
            | Unarranged::Open(_)
            | Unarranged::Unsound(_) => None,
        };
        let is_place = |failure: &SolidOffsetError| matches!(failure, SolidOffsetError::UnevenWall(_));
        [Some(failure), Some(of_pieces.clone()), of_arrangement]
            .into_iter()
            .flatten()
            .find(is_place)
            .unwrap_or(of_pieces)
    })
}

/// The image of every face of the solid `body` (`image`).
///
/// # Preconditions
/// Those of [`image_of_solid`].
///
/// # Cost
/// O(faces), and the name of every face once.
fn images_of(
    world: &World,
    body: BodyId,
    image: impl Fn(FaceId) -> FaceImage,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> BTreeMap<FaceId, FaceImage> {
    assert!(
        world.body(body).kind() == BodyKind::Solid,
        "the image of a solid is taken of a solid"
    );
    let images: BTreeMap<FaceId, FaceImage> = world.body(body).faces().map(|f| (f.id(), image(f.id()))).collect();
    assert!(
        !images.values().all(FaceImage::is_identity),
        "a local operation moves a face of the solid: not every image is the identity"
    );
    let whole = name(SkinCell::Body);
    assert!(
        world
            .body(body)
            .faces()
            .all(|face| name(SkinCell::Face(face.id(), face.name())) != whole),
        "the image of a solid names the body as none of its faces: what is no face of the solid carries that name"
    );
    images
}

/// The regularized image of the solid `body` of a local operation ([`crate::OperationsWorld::local_operation`]), each
/// face under its image (`image`), the solid read as what it is made of ([`Reading::Pieces`]). The new solids, named by
/// `name`.
///
/// # Preconditions
/// `body` is a solid; not every image is the identity; `name` gives the body a name it gives no face of `body`
/// ([`SkinCell`]).
///
/// # Errors
/// Those of [`regularized`].
///
/// # Cost
/// That of [`regularized`], and the name of every face of `body` once.
pub(crate) fn image_of_solid(
    world: &mut World,
    body: BodyId,
    image: impl Fn(FaceId) -> FaceImage,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> Result<Vec<BodyId>, SolidOffsetError> {
    let images = images_of(world, body, image, &name);
    let (reading, extent) = (Reading::Pieces, Extent::Bounded);
    regularized(world, body, &BTreeSet::new(), &images, &name, reading, extent)
}

/// The edges of the skin `skin` across which it brings faces side by side on one surface where the solid given did not
/// have them: a groove that ends flush with a wall, a face moved into the plane of its neighbour. An edge of the skin
/// counts unless it is the image of an edge of the solid whose two faces already lay side by side on one surface (the
/// solid keeps them apart on purpose, as across the edge of a Split Line) or both keep their surfaces (the identity as
/// their image), and so lie side by side on one surface exactly where they did before; it is returned where its two
/// faces in the skin share their surface ([`merge::merges_faces`]). Only these edges go to the merge, which joins
/// edges only at their vertices: an edge the solid keeps split at a vertex (at a control place of the course of a
/// round) stays split beside a face that moves.
///
/// # Cost
/// O(edges of the skin · log); per edge at a face that moves one question whether its faces in the solid share their
/// surface, and one whether they do in the skin ([`crate::OperationsWorld::merges_faces`]).
fn brought_together(world: &World, skin: &skin::Skin, images: &BTreeMap<FaceId, FaceImage>) -> Vec<EdgeId> {
    let two_faces = |edge: EdgeRef<'_>| {
        let mut faces = edge.faces().map(|f| f.id());
        match (faces.next(), faces.next()) {
            (Some(a), Some(b)) if a != b => Some((a, b)),
            // A seam or an edge of one face: nothing to merge across.
            _ => None,
        }
    };
    let kept: BTreeSet<EdgeId> = skin
        .edges
        .iter()
        .filter(|&&(old, _)| match two_faces(world.edge(old)) {
            Some((a, b)) => (images[&a].is_identity() && images[&b].is_identity()) || merge::merges_faces(world, a, b),
            None => true,
        })
        .map(|&(_, new)| new)
        .collect();
    world
        .body(skin.body)
        .edges()
        .filter(|e| !kept.contains(&e.id()))
        .filter(|&e| two_faces(e).is_some_and(|(a, b)| merge::merges_faces(world, a, b)))
        .map(|e| e.id())
        .collect()
}

/// The loops of the faces of `body` that bound a disc of the surface of their face on the side away from it
/// ([`OrientedFaceRef::disc_loops`]), as (face, place among its loops), ascending: where a face goes on behind what
/// stands on the loop. A blend has none: it is the blend of the edge between its supports and ends where they do.
///
/// # Cost
/// Per face that is no blend the sign of the area of every loop that does not wind.
fn loops_with_discs(world: &World, body: BodyId) -> Vec<(FaceId, usize)> {
    let mut found: Vec<(FaceId, usize)> = world
        .body(body)
        .faces()
        .filter(|face| face.blend().is_none())
        .flat_map(|face| face.disc_loops().into_iter().map(move |index| (face.id(), index)))
        .collect();
    found.sort_unstable();
    found
}

/// The faces of `body` whose continuation beyond one of the loops `feet` is cut by another face of `body`, among the
/// pairs `asked` names: per loop the faces that cut the disc it bounds along a curve and have no edge and no vertex of
/// the loop, as (the face of the disc, the face that cuts it). The disc is where the face goes on behind what stands
/// on the loop: the part of a ball inside the column that stands in it, the top of a plate under a boss. A face that
/// cuts it runs through that part. `asked` gets the face of a disc, the faces along its loop (the face itself among
/// them) and another face, and says whether that pair is looked at.
///
/// # Preconditions
/// `feet` are loops of faces of `body` that bound discs ([`loops_with_discs`]), ascending.
///
/// # Cost
/// Nothing without feet; else one copy of the body for the discs as a sheet ([`disc_sheet`]), per disc `asked` for
/// every face of the body, the box test for the pairs it names, and an intersection of the disc with every such face
/// whose box meets its own.
fn cut_continuations(
    world: &mut World,
    body: BodyId,
    feet: &[(FaceId, usize)],
    asked: &dyn Fn(FaceId, &BTreeSet<FaceId>, FaceId) -> bool,
) -> BTreeSet<(FaceId, FaceId)> {
    if feet.is_empty() {
        return BTreeSet::new();
    }
    // Per disc the edges, the vertices and the faces of its loop: a face at one of its edges or vertices bounds the
    // disc and does not cut it.
    let rims: Vec<Rim> = feet
        .iter()
        .map(|&(face, index)| {
            let rim = world
                .face(face)
                .loops()
                .nth(index)
                .expect("a disc loop is a loop of its face");
            Rim {
                edges: rim.lanes().map(|lane| lane.edge().id()).collect(),
                vertices: rim
                    .lanes()
                    .flat_map(|lane| lane.edge().vertices())
                    .map(|v| v.id())
                    .collect(),
                faces: rim
                    .lanes()
                    .flat_map(|lane| lane.edge().faces())
                    .map(|f| f.id())
                    .collect(),
            }
        })
        .collect();
    let (sheet, discs) = disc_sheet(world, body, feet);
    let mut found = BTreeSet::new();
    {
        let mut others: Vec<(EnclosedFace<'_>, BTreeSet<EdgeId>, BTreeSet<VertexId>)> = world
            .body(body)
            .faces()
            .map(|f| {
                let edges = f.lanes().map(|l| l.edge().id()).collect();
                let vertices = f.lanes().flat_map(|l| l.edge().vertices()).map(|v| v.id()).collect();
                (EnclosedFace::new(f), edges, vertices)
            })
            .collect();
        for ((&(face, _), &disc), rim) in feet.iter().zip(&discs).zip(&rims) {
            let mut disc = EnclosedFace::new(world.face(disc));
            for (other, edges, vertices) in &mut others {
                let cuts = other.face().id() != face
                    && asked(face, &rim.faces, other.face().id())
                    && rim.edges.is_disjoint(edges)
                    && rim.vertices.is_disjoint(vertices)
                    && !disc.is_apart_from(other)
                    && disc
                        .face()
                        .intersect(other.face(), &Hints::default())
                        .is_ok_and(|x| !x.pieces.is_empty());
                if cuts {
                    found.insert((face, other.face().id()));
                }
            }
        }
    }
    world.remove_body(sheet);
    found
}

/// What runs along a loop that bounds a disc ([`cut_continuations`]): its edges, their vertices and the faces at its
/// edges, the face of the loop among them.
struct Rim {
    edges: BTreeSet<EdgeId>,
    vertices: BTreeSet<VertexId>,
    faces: BTreeSet<FaceId>,
}

/// A face of `body` whose continuation beyond a loop a feature can stand on is cut in `skin`, the skin of `body`
/// under `images`, by a face that did not cut it in `body` ([`cut_continuations`]), with that face: both by what they
/// come from. None where every such continuation is cut by the faces that cut it before.
///
/// A feature can stand on a loop that bounds a disc ([`loops_with_discs`]) and whose edges are all convex or all
/// concave ([`kind_of`]): the disc is then what closes the solid without the feature. The skin keeps the topology of
/// the solid, so it holds as the image of the solid only while what the solid hides there stays hidden: a face that
/// goes on behind what stands on it (a ball inside the column that stands in it) and comes out through a face it did
/// not touch, or is run into by one, changes the topology where the skin does not look. In the skin the loop is the
/// one on the image of its face that runs along the image of an edge of it, or of an edge of a face across it that
/// kept no region and whose other loops the skin drew to it. What stands on a loop is united with the solid across
/// concave edges and taken out of it across convex ones: a loop whose image has edges of another kind is the foot of
/// something else, and its face is returned with a face across the image, before any disc is looked at. A disc and
/// a face that cuts it are looked at only where one of them or a face along the loop of the disc moved or is a step
/// face: where all of them keep their place, the face cuts the disc exactly where it did.
///
/// # Preconditions
/// `images` holds the image of every face of `body`, and `skin` is the skin of `body` under them.
///
/// # Cost
/// The loops of `body` and of the skin that bound discs, the convexity of every edge of those of `body` and of
/// their images at one place; [`cut_continuations`] on the skin for the pairs with a face that moved, and on `body`
/// for the pairs found there.
fn uncovered(
    world: &mut World,
    body: BodyId,
    images: &BTreeMap<FaceId, FaceImage>,
    skin: &skin::Skin,
) -> Option<(SkinFace, SkinFace)> {
    let stood_on: Vec<(FaceId, usize)> = loops_with_discs(world, body)
        .into_iter()
        .filter(|&foot| kind_of(world, &[foot], kind_under_a_blend).is_some())
        .collect();
    let sources: BTreeMap<FaceId, SkinFace> = world
        .body(skin.body)
        .faces()
        .map(|face| {
            let source = skin
                .source(face.id())
                .expect("every face of the image of a solid is the image of a face or a step face");
            (face.id(), source)
        })
        .collect();
    // Per loop a feature can stand on the edges whose images run along its image: its own, and those of a face
    // across it that kept no region, whose other loops the skin drew to this one.
    let kept: BTreeSet<FaceId> = skin.faces.iter().map(|&(old, _)| old).collect();
    let feet: Vec<((FaceId, usize), BTreeSet<EdgeId>)> = stood_on
        .iter()
        .map(|&(face, index)| {
            let mut edges: BTreeSet<EdgeId> = ring_of(world, face, index).into_iter().collect();
            let gone: Vec<EdgeId> = edges
                .iter()
                .flat_map(|&edge| world.edge(edge).faces().collect::<Vec<_>>())
                .filter(|across| !kept.contains(&across.id()))
                .flat_map(|across| across.edges().map(|e| e.id()).collect::<Vec<_>>())
                .collect();
            edges.extend(gone);
            ((face, index), edges)
        })
        .collect();
    let image_of_edge: BTreeMap<EdgeId, EdgeId> = skin.edges.iter().map(|&(old, new)| (new, old)).collect();
    let foot_of = |face: FaceId, ring: &[EdgeId]| {
        feet.iter()
            .find(|((old_face, _), edges)| {
                sources[&face] == SkinFace::Image(*old_face)
                    && ring
                        .iter()
                        .any(|new| image_of_edge.get(new).is_some_and(|old| edges.contains(old)))
            })
            .map(|&(foot, _)| foot)
    };
    let along: BTreeSet<EdgeId> = skin
        .edges
        .iter()
        .filter(|(old, _)| feet.iter().any(|(_, edges)| edges.contains(old)))
        .map(|&(_, new)| new)
        .collect();
    let still: Vec<(FaceId, usize)> = loops_with_discs(world, skin.body)
        .into_iter()
        .filter(|&(face, index)| ring_of(world, face, index).iter().any(|edge| along.contains(edge)))
        .collect();
    // What stands on a loop is united with the solid across concave edges and taken out of it across convex ones:
    // a loop of the skin whose edges are of another kind than those of the loop it is the image of is the foot of
    // something else.
    for &(face, index) in &still {
        let ring = ring_of(world, face, index);
        let Some(old) = foot_of(face, &ring) else {
            continue;
        };
        if kind_of(world, &[(face, index)], kind_under_a_blend) != kind_of(world, &[old], kind_under_a_blend) {
            let across = ring
                .iter()
                .flat_map(|&edge| world.edge(edge).faces().map(|f| f.id()).collect::<Vec<_>>())
                .find(|other| *other != face)
                .expect("an edge of a solid has two faces");
            return Some((sources[&face], sources[&across]));
        }
    }
    let moved = |face: &FaceId| match sources[face] {
        SkinFace::Image(old) => !images[&old].is_identity(),
        SkinFace::Step(_) => true,
    };
    let after = cut_continuations(world, skin.body, &still, &|face, along, other| {
        moved(&face) || moved(&other) || along.iter().any(moved)
    });
    let mut cut: Vec<(FaceId, FaceId)> = Vec::new();
    for (face, other) in after {
        match (sources[&face], sources[&other]) {
            (SkinFace::Image(face), SkinFace::Image(other)) => cut.push((face, other)),
            // A step face is the image of no face: it cut nothing in the solid.
            pair @ ((SkinFace::Step(_), _) | (_, SkinFace::Step(_))) => return Some(pair),
        }
    }
    if cut.is_empty() {
        return None;
    }
    let before = cut_continuations(world, body, &stood_on, &|face, _, other| cut.contains(&(face, other)));
    cut.into_iter()
        .find(|pair| !before.contains(pair))
        .map(|(face, other)| (SkinFace::Image(face), SkinFace::Image(other)))
}

/// The regularized image of `body`, each face under its image in `images`: its skin, with the faces it brings side by
/// side on one surface merged ([`brought_together`]) and its shells combined ([`shells_combined`]), where the skin
/// holds and, for a solid read by its pieces (`reading`), is still the union of the images of its pieces
/// ([`uncovered`], [`sides::not_the_union`], and of a solid that is a union of pieces by the sides of its faces
/// [`sides::skin_left_the_union`]); else its pieces taken and combined ([`decomposed`]), each read alike. A
/// piece every face of which keeps its place is its own result ([`unchanged`]). Empty where the skin leaves nothing
/// of it ([`skin::solid_skin`]). `caps` are the faces of `body` that closed it where it was cut off as a piece, none
/// for a solid that is no piece. Either way the skin holds only where the loops of every face that changed bound a
/// region ([`skin::Skin::invalid_region`]), the first question of the skin.
///
/// # Errors
/// [`SolidOffsetError::Skin`] with the failure of the skin of `body` where it has no pieces or a piece fails in turn,
/// [`SkinError::LoopsPass`] with the face whose loops cross in the skin, [`SkinError::Crosses`] with the two faces
/// where the continuation of the first is newly cut by the second;
/// [`SolidOffsetError::Boolean`] where a boolean that combines the images of the pieces fails.
fn regularized(
    world: &mut World,
    body: BodyId,
    caps: &BTreeSet<FaceId>,
    images: &BTreeMap<FaceId, FaceImage>,
    name: &dyn Fn(SkinCell<'_>) -> Name,
    reading: Reading,
    extent: Extent,
) -> Result<Vec<BodyId>, SolidOffsetError> {
    match by_skin(world, body, images, name, reading)? {
        Ok(skin) => Ok(skin.solids),
        Err(failure) => {
            let failure = SolidOffsetError::Skin(failure);
            by_pieces(world, body, caps, images, name, reading, extent, failure)
        }
    }
}

/// The image of a solid by its skin ([`by_skin`]).
struct SkinImage {
    /// The new solids; none where nothing is left of the solid.
    solids: Vec<BodyId>,
    /// Whether every face of the solid has its image in the skin. The skin is the raw offset then: its faces lie on the
    /// images, joined as those of the solid, and no two of them cut each other. A face without one keeps no region
    /// beside its neighbours, which does not tell that its image bounds nothing.
    is_whole: bool,
}

/// The regularized image of `body` by its skin, each face under its image in `images`, with the faces it brings side by
/// side merged and its shells combined; the inner error, for which the body is as it was, where the skin does not hold.
///
/// # Errors
/// [`SolidOffsetError::Boolean`] where the shells of the skin cannot be combined.
///
/// # Cost
/// That of [`skin::solid_skin`], for a solid read by its pieces that of [`uncovered`] and of the readings by the sides,
/// and that of [`shells_combined`].
fn by_skin(
    world: &mut World,
    body: BodyId,
    images: &BTreeMap<FaceId, FaceImage>,
    name: &dyn Fn(SkinCell<'_>) -> Name,
    reading: Reading,
) -> Result<Result<SkinImage, SkinError>, SolidOffsetError> {
    if images.values().all(FaceImage::is_identity) {
        return Ok(Ok(SkinImage {
            solids: vec![unchanged(world, body, name)],
            is_whole: true,
        }));
    }
    let skin = match skin::solid_skin(world, body, |face| images[&face].clone(), name) {
        // Every face vanishes, or the image is turned inside out: nothing is left, and nothing is uncovered.
        Ok(None) => {
            return Ok(Ok(SkinImage {
                solids: Vec::new(),
                is_whole: false,
            }));
        }
        Ok(Some(skin)) => skin,
        Err(failure) => return Ok(Err(failure)),
    };
    let failure = match reading {
        Reading::Boundary => None,
        // The cells asked one by one without a boolean, then all at once of the union of the pieces.
        Reading::Pieces => uncovered(world, body, images, &skin)
            .map(|(face, other)| SkinError::Crosses(face, other))
            .or_else(|| {
                sides::not_the_union(world, body, &skin)
                    .or_else(|| sides::skin_left_the_union(world, body, images, skin.body, name))
                    .map(|(face, other)| SkinError::Crosses(SkinFace::Image(face), SkinFace::Image(other)))
            }),
    };
    if let Some(failure) = failure {
        world.remove_body(skin.body);
        return Ok(Err(failure));
    }
    let edges = brought_together(world, &skin, images);
    merge::merge_faces_along(world, &edges);
    Ok(Ok(SkinImage {
        solids: shells_combined(world, skin.body)?,
        is_whole: skin.faces.len() == images.len(),
    }))
}

/// The regularized image of `body` where its skin does not give it: that of its pieces, combined. `failure`: why the
/// skin does not, the error where no pieces do either. The other parameters are those of [`regularized`].
///
/// # Errors
/// Those of [`regularized`].
///
/// # Cost
/// That of [`decomposed`].
#[allow(clippy::too_many_arguments)]
fn by_pieces(
    world: &mut World,
    body: BodyId,
    caps: &BTreeSet<FaceId>,
    images: &BTreeMap<FaceId, FaceImage>,
    name: &dyn Fn(SkinCell<'_>) -> Name,
    reading: Reading,
    extent: Extent,
    failure: SolidOffsetError,
) -> Result<Vec<BodyId>, SolidOffsetError> {
    if let SolidOffsetError::Skin(SkinError::SurfaceEnds(wall)) = failure
        && reading == Reading::Boundary
        && caps.is_empty()
        && covered_wall(world, wall, images)
    {
        return Ok(Vec::new());
    }
    if let Some(result) = decomposed(world, body, caps, images, name, reading, extent)? {
        return Ok(result);
    }
    if let SolidOffsetError::Skin(SkinError::LoopsPass(wall)) = failure
        && let Some(result) = sides::clipped_end(world, body, wall, images, name)
    {
        return Ok(result);
    }
    Err(failure)
}

/// Whether an inward offset of a closed wall trimmed by one fixed plane leaves no cavity.
/// The wall extends through the plane to the new rim. The entire periodic Surface over one
/// period in both directions includes this continuation, even beyond the old trim.
///
/// # Preconditions
/// The images cover the Faces of one solid and include `wall`.
///
/// # Cost
/// Constant outside the two-Face case, otherwise at most one offset coverage test.
fn covered_wall(world: &World, wall: FaceId, images: &BTreeMap<FaceId, FaceImage>) -> bool {
    let image = &images[&wall];
    if images.len() != 2 || image.base().is_some() {
        return false;
    }
    match classify(image.distance(), LINEAR_RESOLUTION) {
        Comparison::Less => {}
        Comparison::Greater | Comparison::Within => return false,
    }
    let Some((&other, _)) = images.iter().find(|(_, i)| i.is_identity()) else {
        return false;
    };
    let cap = world.face(other);
    let Surface::Plane(plane) = cap.surface() else {
        return false;
    };
    let face = world.face(wall);
    let surface = face.surface();
    let (Some(u), Some(v)) = surface.periods() else {
        return false;
    };
    let start = face.uv_box().min;
    let region = pm_numerics::Box2::new(start, start + pm_numerics::Vec2::new(u, v));
    surface.offset_hidden_behind(
        region,
        image.distance() * face.facing().normal_sign(),
        plane.frame().origin(),
        plane.frame().z() * cap.facing().normal_sign(),
        LINEAR_RESOLUTION,
    )
}

/// The solid `body`, a skin as it is built, with its shells combined: itself where it has one shell. The skin keeps
/// the topology of the solid, shell by shell, and checks only faces that cut each other: a shell of the image that
/// has come to lie inside another, or on it, cuts none (a flange grown into the flange below it, of the same radius).
/// So how the shells of the image lie to each other is asked of the boolean: the lumps united, less every cavity
/// ([`shell_pieces`]). `body` is used up.
///
/// # Errors
/// [`SolidOffsetError::Boolean`] where a boolean fails; the bodies made are removed then.
///
/// # Cost
/// Nothing for a solid of one shell; else the orientation of every shell, a copy of the body per shell, and one
/// boolean per shell after the first.
fn shells_combined(world: &mut World, body: BodyId) -> Result<Vec<BodyId>, SolidOffsetError> {
    if world.body(body).shells().count() == 1 {
        return Ok(vec![body]);
    }
    let (lumps, cavities) = shell_pieces(world, body);
    world.remove_body(body);
    let pieces: Vec<(BodyId, BoolOp)> = lumps
        .iter()
        .map(|lump| (lump.body, BoolOp::Unite))
        .chain(cavities.iter().map(|cavity| (cavity.body, BoolOp::Subtract)))
        .collect();
    let mut result: Vec<BodyId> = Vec::new();
    for (k, &(piece, op)) in pieces.iter().enumerate() {
        result = match combined(world, result, vec![piece], op) {
            Ok(result) => result,
            Err(error) => {
                for &(left, _) in &pieces[k + 1..] {
                    world.remove_body(left);
                }
                return Err(error);
            }
        };
    }
    Ok(result)
}

/// The image of `body` taken by its pieces: at its shells, the images of its lumps united less the image of every
/// cavity ([`shell_pieces`]); or at its features, B₀ ([`without_features`]) united with the image of every protrusion and less that of every depression,
/// each feature closed as [`feature_piece`] closes it. Each piece gets the images of the faces it comes from, along the
/// other normal where it is turned; the caps of a feature keep their place where what B₀ hides of the feature stays
/// hidden under the image of B₀ ([`keeps_hidden`]), and take the image of their foot face otherwise (the feature
/// continued on its surfaces to the image of the foot). Each piece is taken by the same rule ([`regularized`]), with
/// its caps and those of `body` (`caps`) as the cuts taken already; a piece of which nothing is left is left out of
/// the union or the difference ([`combined`]). Without features, a cut across several faces ([`cut_across_faces`]).
/// Where neither gives an image (none is found, the image of a piece fails, their combination fails, or a cap shows
/// in it, [`shows_a_cap`]), and where a protrusion is closed by a cap, the solid read as a union of pieces each the
/// intersection of the sides of its faces ([`sides::image_as_union`]): pieces closed by their own faces are known
/// whole and are the image, and so is a depression closed by a cap, beyond which lies nothing it could take away; of
/// a protrusion closed by a cap the solid shows no more than lies beyond its foot, and the sides, where they hold,
/// tell it whole. Where no reading so far gives an image, the solid read as what the sides of the faces that hold it
/// hold, less the pieces cut out of it ([`sides::image_less_cuts`]): a notch over an edge, a step, whose cut stands on
/// no loop of one face. None where no reading gives an image: no piece helps, and the pieces made are removed; the
/// failure of the reading by features or by the cut where one was found.
///
/// `extent` tells how far the image may reach ([`Extent`]): a lump, B₀, the two parts of a cut and a protrusion reach
/// as far as `body` may; a cavity and a depression are taken away and may reach as far as their sides let them, and
/// so may every piece of them.
///
/// # Errors
/// [`SolidOffsetError::Boolean`] where a boolean that combines the images of the pieces fails; the bodies made are
/// removed then.
///
/// # Cost
/// Per piece a copy of the body and the image of the piece; per feature its closure ([`feature_piece`]) and one
/// boolean that combines it; where a feature has a cap whose foot face moves, a copy of B₀ and one boolean per kind of
/// such features. Where those give no image, the readings by the sides: a signed distance per pair of faces of a piece,
/// and the booleans of [`sides::image_as_union`] only where every face lies in the sides of its piece; then a signed
/// distance per pair of faces of the solid, and the booleans of [`sides::image_less_cuts`] only where the faces that
/// hold the solid are those of one piece and others are left.
fn decomposed(
    world: &mut World,
    body: BodyId,
    caps: &BTreeSet<FaceId>,
    images: &BTreeMap<FaceId, FaceImage>,
    name: &dyn Fn(SkinCell<'_>) -> Name,
    reading: Reading,
    extent: Extent,
) -> Result<Option<Vec<BodyId>>, SolidOffsetError> {
    // A face of a piece takes the image of the face it comes from, along the other normal where it is turned; a face
    // that comes from one of `kept` keeps its place.
    let moved = |piece: &Piece, kept: &[FaceId]| -> BTreeMap<FaceId, FaceImage> {
        piece
            .sources
            .iter()
            .map(|(&new, &(old, flipped))| {
                let image = &images[&old];
                let image = match (kept.contains(&old), flipped) {
                    (true, _) => FaceImage::identity(),
                    (false, true) => image.reversed(),
                    (false, false) => image.clone(),
                };
                (new, image)
            })
            .collect()
    };
    // The image of a piece, which is removed, its faces from `kept` in their places; none where its skin fails and
    // no piece of it helps. The image of a face that closes the piece at a foot of `feature` is named as the solid,
    // not as the foot face it comes from: it is a cap, no face of the solid ([`shows_a_cap`]).
    let image_of = |world: &mut World,
                    piece: &Piece,
                    feature: Option<&Feature>,
                    kept: &[FaceId],
                    extent: Extent|
     -> Result<Option<Vec<BodyId>>, SolidOffsetError> {
        let closing = piece.caps(&BTreeSet::new(), feature);
        let offset = regularized(
            world,
            piece.body,
            &piece.caps(caps, feature),
            &moved(piece, kept),
            &|cell| match cell {
                SkinCell::Face(face, _) if closing.contains(&face) => name(SkinCell::Body),
                cell => name(piece.source_of(cell)),
            },
            reading,
            extent,
        );
        world.remove_body(piece.body);
        match offset {
            Ok(result) => Ok(Some(result)),
            Err(SolidOffsetError::Skin(_)) => Ok(None),
            Err(error) => Err(error),
        }
    };
    let remove_all = |world: &mut World, bodies: &[BodyId]| {
        for &b in bodies {
            world.remove_body(b);
        }
    };
    if world.body(body).shells().count() > 1 {
        let (lumps, cavities) = shell_pieces(world, body);
        // The lumps united, then every cavity taken away.
        let pieces: Vec<(&Piece, BoolOp, Extent)> = lumps
            .iter()
            .map(|lump| (lump, BoolOp::Unite, extent))
            .chain(
                cavities
                    .iter()
                    .map(|cavity| (cavity, BoolOp::Subtract, Extent::AsFarAsItsSides)),
            )
            .collect();
        let mut result: Vec<BodyId> = Vec::new();
        for (k, &(piece, op, extent)) in pieces.iter().enumerate() {
            let left = |world: &mut World| {
                remove_all(
                    world,
                    &pieces[k + 1..].iter().map(|(p, _, _)| p.body).collect::<Vec<_>>(),
                );
            };
            let parts = match image_of(world, piece, None, &[], extent) {
                Ok(Some(parts)) => parts,
                failed => {
                    left(world);
                    remove_all(world, &result);
                    return failed;
                }
            };
            result = match combined(world, result, parts, op) {
                Ok(result) => result,
                Err(error) => {
                    left(world);
                    return Err(error);
                }
            };
        }
        return Ok(Some(result));
    }
    // Whether a protrusion of the solid is closed by a cap: of such a feature the solid shows no more than lies beyond
    // its foot. A depression closed by a cap is known whole: beyond its cap lies nothing it could take away.
    let capped_feature = Cell::new(false);
    // The solid taken by its features or by a cut across several faces, the pieces each moved and combined.
    let by_pieces = |world: &mut World| -> Result<Option<Vec<BodyId>>, SolidOffsetError> {
        let mut found = features(world, body, caps, &|a, b| images[&a].is_same_as(&images[&b]));
        capped_feature.set(found.iter().any(|(feature, piece)| {
            feature.kind == FeatureKind::Protrusion && !piece.caps(&BTreeSet::new(), Some(feature)).is_empty()
        }));
        if found.is_empty() {
            // Without a cut by discs, a cut along the concave edges: B = B₀ ∪ M.
            let Some((base, piece)) = cut_across_faces(world, body) else {
                return Ok(None);
            };
            let result = match image_of(world, &base, None, &[], extent) {
                Ok(Some(result)) => result,
                failed => {
                    world.remove_body(piece.body);
                    return failed;
                }
            };
            let parts = match image_of(world, &piece, None, &[], extent) {
                Ok(Some(parts)) => parts,
                failed => {
                    remove_all(world, &result);
                    return failed;
                }
            };
            return combined(world, result, parts, BoolOp::Unite).map(Some);
        }
        // Protrusions first: the images of B₀ and of a protrusion meet only where the protrusion stands on B₀.
        found.sort_by_key(|(feature, _)| feature.kind != FeatureKind::Protrusion);
        let taken: Vec<Feature> = found.iter().map(|(feature, _)| feature.clone()).collect();
        let pieces: Vec<BodyId> = found.iter().map(|(_, piece)| piece.body).collect();
        let (base, made_one) = without_features(world, body, &taken);
        // Faces made one in B₀ are one face of its image only under one image.
        if made_one
            .iter()
            .any(|(face, with)| !images[face].is_same_as(&images[with]))
        {
            remove_all(world, &pieces);
            world.remove_body(base.body);
            return Ok(None);
        }
        // B₀ as it is, for the features with a cap whose foot face moves: where their caps lie is asked of it.
        let capped = |feature: &Feature, piece: &Piece| {
            let foot = |face: &FaceId| feature.feet.iter().any(|(of, _)| of == face);
            piece
                .sources
                .values()
                .any(|(old, _)| foot(old) && !images[old].is_identity())
        };
        let asked = found.iter().any(|(feature, piece)| capped(feature, piece));
        let before = asked.then(|| world.copy_body(base.body));
        let mut result = match image_of(world, &base, None, &[], extent) {
            Ok(Some(result)) => result,
            failed => {
                remove_all(world, &pieces);
                remove_all(world, &before.into_iter().collect::<Vec<_>>());
                return failed;
            }
        };
        // Per kind of feature whether what B₀ hides of such a feature stays hidden ([`keeps_hidden`]): its caps stay.
        let hidden: Vec<(FeatureKind, bool)> = match before {
            None => Vec::new(),
            Some(before) => {
                let kinds = [FeatureKind::Protrusion, FeatureKind::Depression];
                let asked = kinds.map(|kind| {
                    let has = found.iter().any(|(f, piece)| f.kind == kind && capped(f, piece));
                    (kind, has && keeps_hidden(world, before, &result, kind))
                });
                world.remove_body(before);
                asked.to_vec()
            }
        };
        for (k, (feature, piece)) in found.iter().enumerate() {
            let stays = hidden.iter().any(|&(kind, keeps)| kind == feature.kind && keeps);
            let feet: Vec<FaceId> = feature.feet.iter().map(|&(face, _)| face).collect();
            let kept: &[FaceId] = if stays { &feet } else { &[] };
            // A protrusion stays as the solid does; a depression is taken away.
            let (op, of_feature) = match feature.kind {
                FeatureKind::Protrusion => (BoolOp::Unite, extent),
                FeatureKind::Depression => (BoolOp::Subtract, Extent::AsFarAsItsSides),
            };
            let parts = match image_of(world, piece, Some(feature), kept, of_feature) {
                Ok(Some(parts)) => parts,
                failed => {
                    remove_all(world, &pieces[k + 1..]);
                    remove_all(world, &result);
                    return failed;
                }
            };
            result = match combined(world, result, parts, op) {
                Ok(result) => result,
                Err(error) => {
                    remove_all(world, &pieces[k + 1..]);
                    return Err(error);
                }
            };
        }
        Ok(Some(result))
    };
    // A combination in which a cap shows is no image: a piece closed by caps has left the rest elsewhere than at its
    // foot. A piece with caps of its own keeps them until the solid it was taken from is combined.
    let by_pieces = match by_pieces(world) {
        Ok(Some(result)) if caps.is_empty() && shows_a_cap(world, &result, &name(SkinCell::Body)) => {
            remove_all(world, &result);
            Ok(None)
        }
        // Every piece is known whole: its own faces close it.
        Ok(Some(result)) if !capped_feature.get() => return Ok(Some(result)),
        other => other,
    };
    // A solid that is a union of pieces, each the intersection of the sides of its faces, is that of the sides of
    // their images. It is asked where the pieces give no image, and where a protrusion is closed by a cap: the sides
    // tell the feature whole, the cap only as far as its foot.
    let by_pieces = match (sides::image_as_union(world, body, images, name, extent), by_pieces) {
        (Some(result), by_pieces) => {
            if let Ok(Some(capped)) = by_pieces {
                remove_all(world, &capped);
            }
            return Ok(Some(result));
        }
        (None, by_pieces) => by_pieces,
    };
    // A solid of which no reading gives an image: what the sides of the faces that hold it hold, less the pieces cut
    // out of it.
    match by_pieces {
        Ok(Some(result)) => Ok(Some(result)),
        none => match sides::tilted_end(world, body, images, name)
            .or_else(|| sides::image_less_cuts(world, body, images, name, extent))
        {
            Some(result) => Ok(Some(result)),
            None => none,
        },
    }
}

/// Whether a face of the solids `result`, the pieces of a solid combined, is the image of a cap: it carries `solid`,
/// the name of the solid, as [`decomposed`] names the image of every face that closes a piece at a foot. A cap closes
/// what the solid shows of a feature and lies hidden in the rest of the solid at the foot; it is no face of the
/// solid. It shows where the image of the feature has left the image of the rest elsewhere than at its foot (a column
/// lying along the side of another, lengthened out of the end of the other): the combination then has a face on the
/// surface of the foot face that faces into it.
///
/// # Cost
/// The names of the faces of the result.
fn shows_a_cap(world: &World, result: &[BodyId], solid: &Name) -> bool {
    result
        .iter()
        .any(|&made| world.body(made).faces().any(|face| face.name() == solid))
}

/// The faces of `body` read along its concave edges: the shared faces, each at a vertex where a chain of concave
/// edges ends (one concave edge at the vertex) and not along that edge, and the sets the other faces fall into, which
/// hang together across edges that are not concave. Each set in the order of the faces of the body, the sets in the
/// order of their lowest face. None where the body has no concave edge. The pieces of a cut across several faces and
/// of a union of the sides of faces are read so ([`cut_across_faces`], [`crate::sides`]).
///
/// # Cost
/// Per edge its convexity at one place; per vertex its edges; a union of disjoint sets per edge.
pub(crate) fn concave_sets(world: &World, body: BodyId) -> Option<(Vec<Vec<FaceId>>, BTreeSet<FaceId>)> {
    let solid = world.body(body);
    let concave: BTreeSet<EdgeId> = solid
        .edges()
        .filter(|edge| edge.middle_convexity().is_concave())
        .map(|edge| edge.id())
        .collect();
    if concave.is_empty() {
        return None;
    }
    let mut shared: BTreeSet<FaceId> = BTreeSet::new();
    for vertex in solid.vertices() {
        let at: Vec<EdgeRef<'_>> = vertex.edges().filter(|edge| concave.contains(&edge.id())).collect();
        if let [edge] = at[..] {
            let along: Vec<FaceId> = edge.faces().map(|face| face.id()).collect();
            shared.extend(
                vertex
                    .faces()
                    .map(|face| face.id())
                    .filter(|face| !along.contains(face)),
            );
        }
    }
    let own: Vec<FaceId> = solid
        .faces()
        .map(|face| face.id())
        .filter(|face| !shared.contains(face))
        .collect();
    let index: BTreeMap<FaceId, usize> = own.iter().enumerate().map(|(k, &face)| (face, k)).collect();
    let mut sets = DisjointSets::new(own.len());
    for edge in solid.edges().filter(|edge| !concave.contains(&edge.id())) {
        let faces: Vec<usize> = edge.faces().filter_map(|face| index.get(&face.id()).copied()).collect();
        if let [a, b] = faces[..] {
            sets.union(a, b);
        }
    }
    let mut groups = sets.groups_of(&own);
    groups.sort_unstable();
    Some((groups, shared))
}

/// The cut of `body` across several faces, where it has no cut by discs: B₀ and M with B = B₀ ∪ M, the pieces a
/// protrusion that stands on the rest across a chain of concave edges whose ring runs over several faces is made of
/// (the column through the bottom of a block, its start one face with a side of the block). The faces of the body
/// without its shared faces fall into sets along its concave edges ([`concave_sets`]). Each set, in the order of its
/// lowest face, is a candidate ([`cut_at`]); the first that holds is taken. None where there are fewer than two sets
/// or no candidate holds.
///
/// # Cost
/// Per edge its convexity at one place; per candidate two patches of the body and three booleans of copies.
fn cut_across_faces(world: &mut World, body: BodyId) -> Option<(Piece, Piece)> {
    let (groups, shared) = concave_sets(world, body)?;
    if groups.len() < 2 {
        return None;
    }
    groups.iter().find_map(|group| cut_at(world, body, group, &shared))
}

/// The pieces of `body` cut across several faces with `own` the faces of one piece and `shared` the faces both
/// continue on ([`cut_across_faces`]): B₀, the body with `own` deleted and patched, and M, the body with every face
/// but `own` and `shared` deleted and patched ([`patch::patched_beside`]). None where a patch does not close or the
/// pieces are not the decomposition: M ⊂ B, B₀ ⊂ B and B ⊂ B₀ ∪ M, by booleans of copies ([`lies_where`]); a boolean
/// that fails means that is not known.
///
/// # Cost
/// Two patches of the body and three booleans of copies.
fn cut_at(world: &mut World, body: BodyId, own: &[FaceId], shared: &BTreeSet<FaceId>) -> Option<(Piece, Piece)> {
    let rest: Vec<FaceId> = world
        .body(body)
        .faces()
        .map(|face| face.id())
        .filter(|face| !own.contains(face) && !shared.contains(face))
        .collect();
    if rest.is_empty() {
        return None;
    }
    // Every face of a piece carries the name of the face of the solid it comes from: two faces the patch made one
    // carry that of the first, as the faces made one over a foot do, so that what is named after the faces of the
    // solid (the supports of its blends) finds them in the image.
    let piece = |world: &mut World, deleted: &[FaceId]| {
        let patched = patch::patched_beside(world, deleted).ok()?;
        for (&new, &old) in &patched.faces {
            let name = world.face(old).name().clone();
            world.face_mut(new).set_name(name);
        }
        Some(Piece {
            body: patched.body,
            sources: patched.faces.iter().map(|(&new, &old)| (new, (old, false))).collect(),
            edges: patched.edges,
        })
    };
    let base = piece(world, own)?;
    let Some(feature) = piece(world, &rest) else {
        world.remove_body(base.body);
        return None;
    };
    let within = lies_where(world, base.body, body, FeatureKind::Protrusion)
        && lies_where(world, feature.body, body, FeatureKind::Protrusion);
    let covered = within && {
        let (a, b, whole) = (
            world.copy_body(base.body),
            world.copy_body(feature.body),
            world.copy_body(body),
        );
        leaves_nothing(world, whole, &[a, b], BoolOp::Subtract) == Some(true)
    };
    if !covered {
        world.remove_body(base.body);
        world.remove_body(feature.body);
        return None;
    }
    Some((base, feature))
}

/// Whether `inner` less `outer` leaves nothing. Every vertex of a contained solid lies in the box of the outer
/// solid, allowing for the tolerance of the vertex and the bound on tolerances of the outer boundary. A vertex
/// beyond it proves that the difference is nonempty. The box of the inner solid can extend beyond the solid
/// itself. Where no vertex rules out containment, subtract copies of the solids. A failed subtraction leaves
/// containment unproven and returns false. Both bodies stay as they are.
///
/// # Preconditions
/// Both bodies are solids in `world`.
///
/// # Cost
/// The boxes of the outer faces and one pass over the inner lanes up to the first vertex outside. Otherwise a
/// boolean of copies of both solids.
pub(crate) fn contained_in(world: &mut World, inner: BodyId, outer: BodyId) -> bool {
    let bounds = faces_space_box(world.body(outer).faces());
    let tol = world.tolerance_bound();
    let outside = world
        .body(inner)
        .faces()
        .flat_map(|face| face.lanes())
        .filter_map(|lane| lane.start_vertex())
        .any(|v| !bounds.expanded(tol + v.tolerance()).contains(v.point()));
    if outside {
        return false;
    }
    let (target, tool) = (world.copy_body(inner), world.copy_body(outer));
    leaves_nothing(world, target, &[tool], BoolOp::Subtract) == Some(true)
}

/// Whether the part of a feature of the kind `kind` that B₀ hides stays hidden under the image of B₀: for a
/// protrusion, whose hidden part lies within B₀, where the image holds B₀ (nothing of `before`, B₀ as it was, is left
/// once `image` is taken away); for a depression, whose hidden part lies outside B₀, where B₀ holds its image. Then
/// the feature less B₀ is the feature cut off at its feet as they were, whatever the image of the foot faces, and
/// its caps keep their place. False where the image is not one solid or the boolean fails: that it stays hidden is
/// not known. `before` and `image` stay as they are.
///
/// # Cost
/// One containment test ([`contained_in`]) for a single solid.
fn keeps_hidden(world: &mut World, before: BodyId, image: &[BodyId], kind: FeatureKind) -> bool {
    let [image] = image[..] else {
        return false;
    };
    let (inner, outer) = match kind {
        FeatureKind::Protrusion => (before, image),
        FeatureKind::Depression => (image, before),
    };
    contained_in(world, inner, outer)
}

/// The result of a piece `body` every face of which keeps its place: a copy of it, with the names the skin would give
/// it (the body and each face from `name`, the edges and vertices none, for the namer at the end of the feature). The
/// skin of such a piece would be the piece itself: every face on its surface with its loops, every edge on its curve
/// between the same points.
///
/// # Cost
/// A copy of the body ([`World::copy_body_mapped`]).
fn unchanged(world: &mut World, body: BodyId, name: &dyn Fn(SkinCell<'_>) -> Name) -> BodyId {
    let copy = world.copy_body_mapped(body);
    name_copy(world, &copy, name);
    copy.body
}

/// Gives a Body copy the names of its skin, including the names referenced by blends. Clear Edge and
/// Vertex names for the feature to assign after changes to the boundary.
///
/// # Preconditions
/// The copy belongs to `world` and still bears the original names. The source IDs in `copy` are the
/// ones accepted by `name`, including when the original belongs to a different World.
///
/// # Cost
/// One pass over the cells of the copy plus the renaming of recorded blends.
pub(crate) fn name_copy(world: &mut World, copy: &BodyCopy, name: &dyn Fn(SkinCell<'_>) -> Name) {
    world.body_mut(copy.body).set_name(name(SkinCell::Body));
    let mut names: Vec<(Name, Name)> = Vec::with_capacity(copy.faces.len());
    for &(old, new) in &copy.faces {
        let source = world.face(new).name().clone();
        let renamed = name(SkinCell::Face(old, &source));
        names.push((source, renamed.clone()));
        world.face_mut(new).set_name(renamed);
    }
    // A blend records the faces of its edge by the names they had.
    let faces: Vec<FaceId> = copy.faces.iter().map(|&(_, new)| new).collect();
    world.rename_blend_edges(&faces, BlendEdge::renaming(&names));
    let edges: Vec<EdgeId> = world.body(copy.body).edges().map(|e| e.id()).collect();
    for edge in edges {
        world.edge_mut(edge).clear_name();
    }
    let vertices: Vec<VertexId> = world.body(copy.body).vertices().map(|v| v.id()).collect();
    for vertex in vertices {
        world.vertex_mut(vertex).clear_name();
    }
}

/// The bodies `target` combined with `parts` by `op`, a union or a difference, with the faces the boolean leaves side
/// by side on one surface merged; all bodies given are used up. An empty side is left out: no parts leave `target` as
/// it is, and of no target the union is `parts`, the difference nothing.
///
/// # Errors
/// [`SolidOffsetError::Boolean`] where a boolean fails; the bodies are removed then.
pub(crate) fn combined(
    world: &mut World,
    target: Vec<BodyId>,
    parts: Vec<BodyId>,
    op: BoolOp,
) -> Result<Vec<BodyId>, SolidOffsetError> {
    let remove_all = |world: &mut World, bodies: &[BodyId]| {
        for &b in bodies {
            if world.bodies().try_get(b).is_some() {
                world.remove_body(b);
            }
        }
    };
    if parts.is_empty() {
        return Ok(target);
    }
    match op {
        BoolOp::Unite if target.is_empty() => Ok(parts),
        BoolOp::Unite => {
            let mut all = target;
            all.extend(parts);
            let first = all[0];
            match crate::boolean::boolean(world, first, &all[1..], BoolOp::Unite) {
                Ok(done) => {
                    merge::merge_faces_along(world, &done.edges);
                    Ok(done.bodies)
                }
                Err(error) => {
                    remove_all(world, &all);
                    Err(SolidOffsetError::Boolean(error))
                }
            }
        }
        BoolOp::Subtract | BoolOp::Intersect => {
            let mut left = Vec::new();
            for (k, &body) in target.iter().enumerate() {
                // Every target but the last takes copies of the parts: the boolean uses up its tools.
                let tools: Vec<BodyId> = if k + 1 == target.len() {
                    parts.clone()
                } else {
                    parts.iter().map(|&p| world.copy_body(p)).collect()
                };
                match crate::boolean::boolean(world, body, &tools, op) {
                    Ok(done) => {
                        merge::merge_faces_along(world, &done.edges);
                        left.extend(done.bodies);
                    }
                    Err(error) => {
                        remove_all(world, &tools);
                        remove_all(world, &target[k..]);
                        remove_all(world, &left);
                        if k + 1 < target.len() {
                            remove_all(world, &parts);
                        }
                        return Err(SolidOffsetError::Boolean(error));
                    }
                }
            }
            if target.is_empty() {
                remove_all(world, &parts);
            }
            Ok(left)
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_analysis::prelude::*;
    use pm_geometry::{BlendSection, Frame, Law, Surface};
    use pm_numerics::{Transform, Vec3, atan};
    use pm_topology::{FaceRef, World};

    use super::*;
    use crate::blend_tests::ball_and_column;
    use crate::boolean_tests::{ball, block, column, column_on, name_all, prism_at};
    use crate::local::tests::{blended, edge, keep};
    use crate::local_face_tests::{dimpled_block, dome_on_plate, half_ball};
    use crate::local_sweep_tests::{Layout, Part, ROUND_RADIUS, layouts, rounded};
    use crate::prelude::*;

    /// The radius of the ball of [`ball_and_column`].
    const BALL_RADIUS: f64 = 30.0;

    /// The volume of the one solid of `solids`.
    fn volume_of(world: &World, solids: &[BodyId]) -> f64 {
        let &[solid] = solids else {
            panic!("one solid: {solids:?}");
        };
        world.body(solid).mass_properties(1e-6).expect("converges").volume
    }

    #[test]
    fn a_cell_of_a_piece_is_named_by_the_solid_and_a_step_where_faces_meet_anew_by_itself() {
        // A piece that is a copy of a block under other IDs: a face and a step edge stand for those of the block, and
        // a step at an edge the piece does not list, one where its faces meet anew, keeps the edge it is named by.
        let mut world = World::new();
        let solid = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let copy = world.copy_body_mapped(solid);
        let piece = Piece {
            body: copy.body,
            sources: copy.faces.iter().map(|&(old, new)| (new, (old, false))).collect(),
            edges: copy.edges.iter().skip(1).map(|&(old, new)| (new, old)).collect(),
        };
        let (old_face, new_face) = copy.faces[0];
        let name = world.face(old_face).name().clone();
        assert!(matches!(piece.source_of(SkinCell::Face(new_face, &name)), SkinCell::Face(f, _) if f == old_face));
        let (old_edge, new_edge) = copy.edges[1];
        assert!(matches!(piece.source_of(SkinCell::Step(new_edge, None)), SkinCell::Step(e, None) if e == old_edge));
        let (_, anew) = copy.edges[0];
        assert!(matches!(piece.source_of(SkinCell::Step(anew, None)), SkinCell::Step(e, None) if e == anew));
        assert!(matches!(piece.source_of(SkinCell::Body), SkinCell::Body));
    }

    #[test]
    fn a_column_standing_in_a_ball_is_a_protrusion_on_the_one_loop_of_the_sphere() {
        // The sphere has no outer loop: it reaches beyond the one loop the column cuts out of it, which bounds a disc
        // of the sphere away from it. The side, the start and the end of the column stand on it, at concave edges.
        let mut world = World::new();
        let (body, _) = ball_and_column(&mut world);
        let sphere = world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Sphere(_)))
            .expect("the sphere")
            .id();
        assert_eq!(world.face(sphere).outer_loop(), None);
        let found = features(&mut world, body, &BTreeSet::new(), &|_, _| true);
        let [(feature, piece)] = found.as_slice() else {
            panic!("one feature, got {}", found.len());
        };
        let column: Vec<FaceId> = world
            .body(body)
            .faces()
            .map(|f| f.id())
            .filter(|&f| f != sphere)
            .collect();
        assert_eq!(feature.faces, column);
        assert_eq!(feature.feet, vec![(sphere, 0)]);
        assert_eq!(feature.kind, FeatureKind::Protrusion);
        // Closed by its own faces, the side and the start grown over the cap: the whole column, three faces.
        assert_eq!(world.body(piece.body).faces().count(), 3);
        // Without the column the sphere covers the disc of its foot: the whole ball, against its area 4πr².
        let (base, _) = without_features(&mut world, body, std::slice::from_ref(feature));
        let piece = world.body(base.body);
        assert_eq!(piece.faces().count(), 1);
        assert_eq!(piece.edges().count(), 0);
        let area = piece.area(1e-9).expect("converges");
        let whole = 4.0 * PI * BALL_RADIUS * BALL_RADIUS;
        assert!((area - whole).abs() < 1e-6 * whole, "{area} against {whole}");
    }

    #[test]
    fn a_feature_is_closed_by_its_own_faces_only_where_what_grew_lies_in_the_solid() {
        // The upper half of the ball of radius 10 about (20, 20, t) on the plate 40 × 40 × t: the dome is a feature on
        // the top of the plate. Grown over its foot, the sphere closes into the whole ball, whose lower half lies in a
        // plate of 12, so that the ball is the feature; in a plate of 4 it pokes out below, and the caps close it.
        for (thickness, faces) in [(12.0, 1), (4.0, 2)] {
            let mut world = World::new();
            let body = dome_on_plate(&mut world, thickness, false, false);
            let found = features(&mut world, body, &BTreeSet::new(), &|_, _| true);
            let [(feature, piece)] = found.as_slice() else {
                panic!("one feature, got {}", found.len());
            };
            assert_eq!(feature.kind, FeatureKind::Protrusion);
            assert_eq!(feature.faces.len(), 1, "the dome");
            let made = world.body(piece.body);
            assert_eq!(made.faces().count(), faces, "{thickness}");
            let volume = made.mass_properties(1e-6).expect("converges").volume;
            let ball_volume = 4.0 / 3.0 * PI * 1000.0;
            let expected = if faces == 1 { ball_volume } else { ball_volume / 2.0 };
            assert!((volume - expected).abs() < 1e-6 * expected, "{thickness}: {volume}");
        }
    }

    #[test]
    fn the_two_stubs_of_a_column_through_a_ball_are_one_feature_closed_together() {
        // The column of radius 5 along the z axis from −40 to 40 through the ball of radius 20 about the origin: its
        // side is two faces on one cylinder, each standing in one ring on the sphere. Continued on the cylinder through
        // the ball, they meet: one feature with both rings as its feet, closed by the side made one between the start
        // and the end. Against the general case, the whole column built directly. With the two sides under different
        // images they are not one feature, and each stub is closed by its cap.
        let mut world = World::new();
        let sphere = ball(&mut world, 1, Vec3::ZERO, 20.0);
        let tool = column(&mut world, 2, 0.0, 0.0, 5.0, -40.0, 80.0);
        let body = world
            .boolean(sphere, &[tool], BoolOp::Unite)
            .expect("the column through the ball")
            .bodies[0];
        let sides: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .map(|f| f.id())
            .collect();
        assert_eq!(sides.len(), 2, "the two stubs of the side");
        let whole = {
            let alone = column(&mut world, 3, 0.0, 0.0, 5.0, -40.0, 80.0);
            world.body(alone).mass_properties(1e-6).expect("converges").volume
        };
        let found = features(&mut world, body, &BTreeSet::new(), &|_, _| true);
        let [(feature, piece)] = found.as_slice() else {
            panic!("one feature, got {}", found.len());
        };
        assert_eq!(feature.kind, FeatureKind::Protrusion);
        assert_eq!(feature.feet.len(), 2, "both rings");
        let made = world.body(piece.body);
        assert_eq!(made.faces().count(), 3, "the side, the start and the end");
        let volume = made.mass_properties(1e-6).expect("converges").volume;
        assert!((volume - whole).abs() < 1e-6 * whole, "{volume} against {whole}");
        // The sides under different images: two features, each the stub closed by its cap.
        let found = features(&mut world, body, &BTreeSet::new(), &|a, b| a == b);
        assert_eq!(found.len(), 2);
        for (feature, piece) in &found {
            assert_eq!(feature.feet.len(), 1);
            let volume = world.body(piece.body).mass_properties(1e-6).expect("converges").volume;
            assert!(volume < whole / 2.0, "a stub: {volume}");
        }
    }

    /// The block from the origin to (`width`, 40, 20) with a column of radius 5 through it along z at (20, 20), from
    /// z = −10 to 35, and a ball of radius 9 about (32, 20, 27): the ball stands on the top of the block and bulges
    /// into the side of the column above the block, in two loops that do not touch.
    fn column_through_a_block_with_a_ball_beside_it(world: &mut World, width: f64) -> BodyId {
        let base = block(world, 1, Vec3::ZERO, Vec3::new(width, 40.0, 20.0));
        let through = column(world, 2, 20.0, 20.0, 5.0, -10.0, 45.0);
        let sphere = ball(world, 3, Vec3::new(32.0, 20.0, 27.0), 9.0);
        let done = world.boolean(base, &[through, sphere], BoolOp::Unite).expect("united");
        let [body] = done.bodies[..] else {
            panic!("one solid");
        };
        name_all(world);
        body
    }

    #[test]
    fn a_feature_reached_from_two_of_its_cuts_is_one_candidate_with_each_foot_once() {
        // The part of the column above the block stands on the top of the block and on the ball: two cuts, and the
        // walk from each finds the same faces, with the two feet in the order of the walk. With the part below the
        // block it is one column through the block; joined, each of its feet is closed by one cap.
        let mut world = World::new();
        let body = column_through_a_block_with_a_ball_beside_it(&mut world, 40.0);
        let found = features(&mut world, body, &BTreeSet::new(), &|_, _| true);
        assert!(!found.is_empty());
        for (k, (feature, _)) in found.iter().enumerate() {
            let mut feet = feature.feet.clone();
            feet.sort_unstable();
            feet.dedup();
            assert_eq!(feet, feature.feet, "the feet ascending, each once");
            assert!(
                found[..k].iter().all(|(other, _)| other.faces != feature.faces),
                "a feature once: {:?}",
                feature.faces
            );
        }
    }

    #[test]
    fn a_side_moved_in_under_a_ball_beside_a_column_through_the_block_is_the_three_united() {
        // The side x = 40 of the block moved in by 4.5 passes under the ball, whose foot on the top reaches to
        // x = 37.7: the skin fails, and the solid is taken by its features, among them the column joined of its two
        // parts. The general case: the three built with the narrower block and united.
        let mut world = World::new();
        let body = column_through_a_block_with_a_ball_beside_it(&mut world, 40.0);
        let side = world
            .body(body)
            .faces()
            .find(|f| f.normal(f.inner_point()).x > 0.5 && matches!(f.surface(), Surface::Plane(_)))
            .expect("the side x = 40")
            .id();
        let made = world
            .local_operation(body, &[side], |_| FaceImage::offset(-4.5), keep)
            .expect("the three united");
        let [one] = made[..] else {
            panic!("one solid, got {made:?}");
        };
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(one)), vec![]);
        let volume = world.body(one).mass_properties(1e-6).expect("converges").volume;

        let mut anew = World::new();
        let general = column_through_a_block_with_a_ball_beside_it(&mut anew, 35.5);
        let expected = anew.body(general).mass_properties(1e-6).expect("converges").volume;
        assert!(
            (volume - expected).abs() < 1e-6 * expected,
            "{volume} against {expected}"
        );
        assert_eq!(world.body(one).faces().count(), anew.body(general).faces().count());
    }

    /// The ball crosses the side and the end of the column with a separate cap at each.
    const CAP_RADIUS: f64 = 10.0;
    /// The two caps and the part of the ball inside the column together.
    const BALL_VOLUME: f64 = 4.0 / 3.0 * PI * CAP_RADIUS * CAP_RADIUS * CAP_RADIUS;

    /// The column of radius 12 along the z axis from −20 to 10 united with the ball of radius 10 about (4, 0, 3): the
    /// ball leaves the column through its side and, apart from that, through its end, as two caps of one sphere.
    fn ball_out_of_the_side_and_the_end(world: &mut World) -> BodyId {
        let tool = column(world, 1, 0.0, 0.0, 12.0, -20.0, 30.0);
        let sphere = ball(world, 2, Vec3::new(4.0, 0.0, 3.0), CAP_RADIUS);
        world
            .boolean(tool, &[sphere], BoolOp::Unite)
            .expect("the ball in the column")
            .bodies[0]
    }

    #[test]
    fn two_caps_of_one_sphere_are_one_feature_closed_as_the_whole_ball() {
        // Each cap stands in one ring, on the side and on the end; continued on the sphere, each runs into the other.
        // One feature with both rings as its feet, closed by the two caps made one face: the ball, once. Under
        // different images each cap is a feature alone, closed over the rest of its sphere.
        let mut world = World::new();
        let body = ball_out_of_the_side_and_the_end(&mut world);
        let caps: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Sphere(_)))
            .map(|f| f.id())
            .collect();
        assert_eq!(caps.len(), 2, "the two caps of the sphere");
        let whole = BALL_VOLUME;
        let found = features(&mut world, body, &BTreeSet::new(), &|_, _| true);
        let [(feature, piece)] = found.as_slice() else {
            panic!("one feature, got {}", found.len());
        };
        assert_eq!(feature.kind, FeatureKind::Protrusion);
        assert_eq!(feature.faces, caps);
        assert_eq!(feature.feet.len(), 2, "both rings");
        let made = world.body(piece.body);
        assert_eq!(made.faces().count(), 1, "the sphere, once");
        let volume = made.mass_properties(1e-6).expect("converges").volume;
        assert!((volume - whole).abs() < 1e-6 * whole, "{volume} against {whole}");
        let found = features(&mut world, body, &BTreeSet::new(), &|a, b| a == b);
        assert_eq!(found.len(), 2);
        for (feature, piece) in &found {
            assert_eq!(feature.feet.len(), 1);
            let made = world.body(piece.body);
            assert_eq!(made.faces().count(), 1);
            let volume = made.mass_properties(1e-6).expect("converges").volume;
            assert!((volume - whole).abs() < 1e-6 * whole, "{volume} against {whole}");
        }
    }

    #[test]
    fn the_material_outside_two_caps_of_a_ball_closes_over_one_spherical_band() {
        let mut world = World::new();
        let body = ball_out_of_the_side_and_the_end(&mut world);
        let faces: BTreeSet<_> = world
            .body(body)
            .faces()
            .filter(|f| !matches!(f.surface(), Surface::Sphere(_)))
            .map(|f| f.id())
            .collect();
        let feet = feet_of(&world, &faces).expect("the column stands on the two caps");
        assert_eq!(feet.len(), 2);
        let feature = Feature {
            faces: faces.into_iter().collect(),
            feet,
            kind: FeatureKind::Protrusion,
        };
        let piece = feature_solid(&mut world, body, &feature);
        let made = world.body(piece.body);
        let bands: Vec<_> = made
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Sphere(_)))
            .collect();
        assert_eq!(bands.len(), 1);
        assert_eq!(bands[0].loops().count(), 2);
        // Relative tolerance of the volume integration in the two solids.
        const ACCURACY: f64 = 1e-6;
        let outside = made
            .mass_properties(ACCURACY)
            .expect("a closed column with a spherical recess")
            .volume;
        let whole = world.body(body).mass_properties(ACCURACY).expect("the union").volume;
        assert!((outside + BALL_VOLUME - whole).abs() < ACCURACY * whole);
    }

    #[test]
    fn faces_that_grow_over_their_feet_into_each_other_are_closed_as_one_face() {
        // The same solid with the column as what stands on the two caps: closed over their feet, each cap holds the
        // other, and both are one face, the whole sphere. Against the general case, the ball. The side of the column,
        // closed over the foot of a cap, holds no other face and stays a face alone.
        let mut world = World::new();
        let body = ball_out_of_the_side_and_the_end(&mut world);
        let on_sphere = |world: &World, face: FaceId| matches!(world.face(face).surface(), Surface::Sphere(_));
        let all: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
        let (caps, rest): (Vec<FaceId>, Vec<FaceId>) = all.iter().partition(|&&face| on_sphere(&world, face));
        let copy = world.copy_body_mapped(body);
        let image: BTreeMap<FaceId, FaceId> = copy.faces.iter().copied().collect();
        let feet = feet_of(&world, &rest.iter().copied().collect()).expect("the column stands on the caps");
        assert_eq!(feet, vec![(caps[0], 0), (caps[1], 0)]);
        let rebuilt = close_feet(&mut world, &image, &feet, &rest);
        world.regroup_shells(copy.body);
        let [(first, one), (second, other)] = rebuilt[..] else {
            panic!("two faces with a foot, got {rebuilt:?}");
        };
        assert_eq!((first, second), (caps[0], caps[1]));
        assert_eq!(one, other, "one face");
        let made = world.body(copy.body);
        assert_eq!(made.faces().count(), 1);
        let (volume, whole) = (made.mass_properties(1e-6).expect("converges").volume, BALL_VOLUME);
        assert!((volume - whole).abs() < 1e-6 * whole, "{volume} against {whole}");
        // The caps as what stands on the column: the side and the end, on two surfaces, each alone.
        let copy = world.copy_body_mapped(body);
        let image: BTreeMap<FaceId, FaceId> = copy.faces.iter().copied().collect();
        let feet = feet_of(&world, &caps.iter().copied().collect()).expect("the caps stand on the column");
        let rebuilt = close_feet(&mut world, &image, &feet, &caps);
        world.regroup_shells(copy.body);
        assert_eq!(rebuilt.len(), 2);
        assert_ne!(rebuilt[0].1, rebuilt[1].1, "two faces");
        let made = world.body(copy.body);
        assert_eq!(made.faces().count(), 3, "the column");
        let (volume, whole) = (made.mass_properties(1e-6).expect("converges").volume, PI * 144.0 * 30.0);
        assert!((volume - whole).abs() < 1e-6 * whole, "{volume} against {whole}");
    }

    #[test]
    fn two_balls_united_are_one_decomposition() {
        // Each sphere lies beyond the one loop of the other, and each is a feature of the other: the first found is
        // the feature, and the rest of the solid, the other ball, is B₀.
        let mut world = World::new();
        let a = ball(&mut world, 1, Vec3::ZERO, 10.0);
        let b = ball(&mut world, 2, Vec3::new(12.0, 0.0, 0.0), 8.0);
        let united = world.boolean(a, &[b], BoolOp::Unite).expect("two balls").bodies[0];
        let spheres: Vec<FaceId> = world.body(united).faces().map(|f| f.id()).collect();
        assert_eq!(spheres.len(), 2);
        for &sphere in &spheres {
            assert_eq!(world.face(sphere).disc_loops(), vec![0]);
        }
        let found = features(&mut world, united, &BTreeSet::new(), &|_, _| true);
        let [(feature, piece)] = found.as_slice() else {
            panic!("one feature, got {}", found.len());
        };
        assert_eq!(feature.kind, FeatureKind::Protrusion);
        assert_eq!(feature.faces.len(), 1);
        assert_eq!(feature.feet.len(), 1);
        assert_ne!(feature.faces[0], feature.feet[0].0);
        // The other ball, closed by its own sphere over the cap.
        assert_eq!(world.body(piece.body).faces().count(), 1);
    }

    /// A ball of radius 30 in a column of radius 56 and length 60 whose axis runs along −z beside the centre of the
    /// ball, its start in the plane through that centre: the ball pokes out of the start and of the side, and its part
    /// inside the column ends 30 before the end of the column.
    fn ball_in_a_wide_column() -> Layout {
        Layout {
            centre: Vec3::new(-30.0, 0.0, 0.0),
            radius: 30.0,
            start: Vec3::new(3.0, 0.0, 0.0),
            along: -Vec3::Z,
            seam: Vec3::X,
            width: 56.0,
            length: 60.0,
        }
    }

    /// The solid of [`ball_in_a_wide_column`] with its ball moved out by `distance`: the solid, the images of its
    /// faces and its skin, which holds because the sphere keeps its one loop along the start and the side.
    fn ball_moved_out(world: &mut World, distance: f64) -> (BodyId, BTreeMap<FaceId, FaceImage>, skin::Skin) {
        let layout = ball_in_a_wide_column();
        let body = layout.united(world).expect("the union")[0];
        name_all(world);
        let sphere = layout.faces(world, body, Part::Sphere)[0];
        let image = |face: FaceId| {
            if face == sphere {
                FaceImage::offset(distance)
            } else {
                FaceImage::identity()
            }
        };
        let images: BTreeMap<FaceId, FaceImage> = world.body(body).faces().map(|f| (f.id(), image(f.id()))).collect();
        let skin = skin::solid_skin(world, body, image, keep)
            .expect("the skin holds: the topology stays")
            .expect("something is left of the ball and the column");
        (body, images, skin)
    }

    /// The result of the local operation on `body` under `images`, one solid, against the general case: the ball and
    /// the column of [`ball_in_a_wide_column`] united with the ball larger by `distance`.
    fn assert_the_ball_grows(world: &mut World, body: BodyId, images: &BTreeMap<FaceId, FaceImage>, distance: f64) {
        let image = |face: FaceId| images[&face].clone();
        let [result] = image_of_solid(world, body, image, keep).expect("the ball grows")[..] else {
            panic!("one solid");
        };
        let general = ball_in_a_wide_column()
            .moved(Part::Sphere, distance)
            .united(world)
            .expect("the union")[0];
        assert_same_solid(world, result, general);
    }

    #[test]
    fn a_ball_that_stays_inside_the_column_standing_in_it_leaves_its_skin_as_the_image() {
        // The ball grown from 30 to 50: its part inside the column ends 10 before the end of the column, so nothing
        // cuts the disc of the sphere, and the skin is the result of the operation.
        let grown = 20.0;
        let mut world = World::new();
        let (body, images, skin) = ball_moved_out(&mut world, grown);
        assert_eq!(uncovered(&mut world, body, &images, &skin), None);
        world.remove_body(skin.body);
        assert_the_ball_grows(&mut world, body, &images, grown);
    }

    #[test]
    fn a_ball_that_comes_out_through_the_end_of_the_column_standing_in_it_is_taken_by_its_features() {
        // The ball grown from 30 to 61, past the end of the column 60 from its centre: the skin holds, but the part
        // of the sphere inside the column now passes through the end, which has no edge with it. The operation gives
        // the larger ball united with the column, the end cut by the ball.
        let grown = 31.0;
        let mut world = World::new();
        let (body, images, skin) = ball_moved_out(&mut world, grown);
        let layout = ball_in_a_wide_column();
        let (sphere, end) = (
            layout.faces(&world, body, Part::Sphere)[0],
            layout.faces(&world, body, Part::End)[0],
        );
        assert_eq!(
            uncovered(&mut world, body, &images, &skin),
            Some((SkinFace::Image(sphere), SkinFace::Image(end)))
        );
        world.remove_body(skin.body);
        assert_the_ball_grows(&mut world, body, &images, grown);
    }

    #[test]
    fn a_loop_along_a_blend_has_the_kind_of_the_edge_the_blend_rounds() {
        // A ball of radius 30 and a column of radius 18 standing in it, the edge between the sphere and the side
        // rounded (concave), and the rim of the end of the column (convex).
        let layout = layouts()
            .into_iter()
            .find(|(name, _)| *name == "report")
            .expect("the layout of the reports")
            .1;
        let mut world = World::new();
        let bodies = layout.united(&mut world).expect("the union");
        let body = bodies[0];
        let sharp_end = {
            let end = layout.faces(&world, body, Part::End)[0];
            kind_of(&world, &[(end, 0)], no_kind)
        };
        // The rim of the end is convex: what the end stands on across it is cut out of.
        assert_eq!(sharp_end, Some(FeatureKind::Depression));
        let rounds = [[Part::Sphere, Part::Side], [Part::Side, Part::End]];
        assert!(rounded(&mut world, layout, &bodies, &rounds, ROUND_RADIUS).expect("the rounds"));
        let end = layout.faces(&world, body, Part::End)[0];
        // A smooth edge has no kind for a feature, and the kind of the rim under its round.
        assert_eq!(kind_of(&world, &[(end, 0)], no_kind), None);
        assert_eq!(kind_of(&world, &[(end, 0)], kind_under_a_blend), sharp_end);
        // The loop of the sphere runs along the start (sharp, concave) and along the fillet of the side: concave.
        let sphere = layout.faces(&world, body, Part::Sphere)[0];
        assert_eq!(world.face(sphere).loops().count(), 1);
        assert_eq!(kind_of(&world, &[(sphere, 0)], no_kind), None);
        assert_eq!(
            kind_of(&world, &[(sphere, 0)], kind_under_a_blend),
            Some(FeatureKind::Protrusion)
        );
        // The band itself lies between its two contacts, one of each kind seen from it: no kind.
        let band = world
            .body(body)
            .faces()
            .find(|f| f.blend().is_some() && f.edges().any(|e| e.faces().any(|g| g.id() == sphere)))
            .expect("the fillet of the sphere")
            .id();
        assert_eq!(kind_of(&world, &[(band, 0)], kind_under_a_blend), None);
    }

    #[test]
    fn a_loop_along_a_blend_that_changes_its_kind_is_the_foot_of_something_else() {
        // A column of radius 28 standing in a ball of radius 30, the edge between the sphere and the side rounded,
        // the end moved into the ball by 31. The round is left in the solid; the skin of the whole solid draws the
        // end onto the loop of the sphere along the round, which was concave under the round and is convex then.
        let layout = layouts()
            .into_iter()
            .find(|(name, _)| *name == "wide")
            .expect("the layout of a wide column")
            .1;
        let mut world = World::new();
        let bodies = layout.united(&mut world).expect("the union");
        let body = bodies[0];
        assert!(rounded(&mut world, layout, &bodies, &[[Part::Sphere, Part::Side]], ROUND_RADIUS).expect("the round"));
        let (sphere, end) = (
            layout.faces(&world, body, Part::Sphere)[0],
            layout.faces(&world, body, Part::End)[0],
        );
        let image = |face: FaceId| {
            if face == end {
                FaceImage::offset(-31.0)
            } else {
                FaceImage::identity()
            }
        };
        let images: BTreeMap<FaceId, FaceImage> = world.body(body).faces().map(|f| (f.id(), image(f.id()))).collect();
        let skin = skin::solid_skin(&mut world, body, image, keep)
            .expect("the skin holds")
            .expect("something is left");
        assert_eq!(
            uncovered(&mut world, body, &images, &skin),
            Some((SkinFace::Image(sphere), SkinFace::Image(end)))
        );
    }

    #[test]
    fn a_skin_with_a_face_whose_loops_cross_between_the_places_looked_at_does_not_hold() {
        // A ball of radius 19.5 and a column of radius 19 that lies obliquely across its rim, the ball grown by 1.75:
        // the plan of the skin holds, since at the places it compares the loops of every face lie as they did, but
        // between two of them an edge of one face has come to run across another. The skin is found by that face and
        // does not hold, and the world is as it was; the solid built from its pieces is that of the general case.
        use crate::local_sweep_tests::{Case, Outcome, run};
        let layout = Layout {
            centre: Vec3::new(-57.922540343213186, -21.708691958772175, -16.93085077705311),
            radius: 19.509816517405866,
            start: Vec3::new(-18.04596074285527, -4.896932801804375, -14.3473638815782),
            along: Vec3::new(-0.7474418155726604, 0.21026616823818742, -0.6301736830651334),
            seam: Vec3::new(0.3323240062726938, 0.9397135785993197, -0.08061727513955523),
            width: 18.99677871556334,
            length: 43.69880293477388,
        };
        let distance = 1.75;
        let mut world = World::new();
        let body = layout.united(&mut world).expect("the union")[0];
        let spheres = layout.faces(&world, body, Part::Sphere);
        let image = |face: FaceId| {
            if spheres.contains(&face) {
                FaceImage::offset(distance)
            } else {
                FaceImage::identity()
            }
        };
        let bodies = world.bodies().iter().count();
        let skin = skin::solid_skin(&mut world, body, image, keep);
        assert!(matches!(skin, Err(SkinError::LoopsPass(_))), "{skin:?}");
        assert_eq!(world.bodies().iter().count(), bodies, "nothing is left behind");
        let outcome = run(&Case {
            layout,
            rounds: Vec::new(),
            radius: 0.0,
            part: Part::Sphere,
            distance,
        });
        assert!(
            matches!(outcome, Outcome::Same),
            "{} {}",
            outcome.kind(),
            outcome.detail()
        );
    }

    #[test]
    fn a_loop_whose_edges_change_their_kind_is_the_foot_of_something_else() {
        // A column of radius 5 through a ball of radius 30, 4 beside its centre, 45 to either side. The ball grown by
        // 19 covers the rims of the column: the two pieces of its side keep no region, and the skin draws the sphere
        // together with the start and with the end, a ball cut off by two planes. The column stood on the sphere
        // across concave edges, the planes cut it across convex ones: the operation gives the larger ball alone.
        let layout = layouts()
            .into_iter()
            .find(|(name, _)| *name == "through")
            .expect("the layout of a column through the ball")
            .1;
        let grown = 19.0;
        let mut world = World::new();
        let body = layout.united(&mut world).expect("the union")[0];
        name_all(&mut world);
        let sphere = layout.faces(&world, body, Part::Sphere)[0];
        let image = |face: FaceId| {
            if face == sphere {
                FaceImage::offset(grown)
            } else {
                FaceImage::identity()
            }
        };
        let images: BTreeMap<FaceId, FaceImage> = world.body(body).faces().map(|f| (f.id(), image(f.id()))).collect();
        let skin = skin::solid_skin(&mut world, body, image, keep)
            .expect("the skin holds")
            .expect("something is left");
        assert_eq!(world.body(skin.body).faces().count(), 3);
        let caps: Vec<FaceId> = [Part::Start, Part::End]
            .into_iter()
            .flat_map(|part| layout.faces(&world, body, part))
            .collect();
        let Some((SkinFace::Image(face), SkinFace::Image(other))) = uncovered(&mut world, body, &images, &skin) else {
            panic!("the feet of the column have become other feet");
        };
        assert_eq!(face, sphere);
        assert!(caps.contains(&other), "{other:?}");
        world.remove_body(skin.body);
        let [result] = image_of_solid(&mut world, body, image, keep).expect("the ball grows")[..] else {
            panic!("one solid");
        };
        let general = layout.moved(Part::Sphere, grown).united(&mut world).expect("the union")[0];
        assert_eq!(world.body(result).faces().count(), 1);
        assert_same_solid(&world, result, general);
    }

    #[test]
    fn a_face_that_meets_the_moved_face_over_one_that_vanishes_is_asked_for_loops_that_cross() {
        // A block 10 wide, 10 deep and 10 high with its edge at (10, 10) cut by a face from (10, 8) to (8, 10), and a
        // boss of radius 1.5 that stands out across the edge between its side y = 10 and its top, about the axis
        // through (6, 10, 10) along (0, 1, 1): its foot is an arc on each of the two, from x = 4.5 to x = 7.5. The
        // side x = 10 is tilted onto the plane x = 7.7 + (z − 10) / 2, about the line through (10, ·, 14.6) along y.
        // It passes the cut, which keeps no region, and meets the side y = 10 along a line from (7.7, 10, 10) down
        // to (2.7, 10, 0), which runs across the foot of the boss there below its end. The side y = 10 had no edge
        // and no vertex at the moved side, yet its loops have changed: it is asked, and its loops cross. The boss is
        // no piece of the solid (it stands on no loop of its own), so the operation fails with that face and gives no
        // solid whose loops cross.
        let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 8.0), (8.0, 10.0), (0.0, 10.0)];
        let across = Frame::new(Vec3::new(6.0, 8.0, 8.0), Vec3::new(0.0, 1.0, 1.0), Vec3::X).expect("a frame");
        let mut world = World::new();
        let block = prism_at(&mut world, 1, &corners, 0.0, 10.0);
        let boss = column_on(&mut world, 2, across, 1.5, 6.0);
        let body = world.boolean(block, &[boss], BoolOp::Unite).expect("the union").bodies[0];
        name_all(&mut world);
        let facing = |world: &World, normal: Vec3| {
            world
                .body(body)
                .faces()
                .find(|f| f.normal(f.inner_point()).coincides(normal, 1e-9))
                .expect("a face of that normal")
                .id()
        };
        let (right, back) = (facing(&world, Vec3::X), facing(&world, Vec3::Y));
        let at_back = |v: pm_topology::VertexRef<'_>| v.faces().any(|f| f.id() == back);
        assert!(world.face(right).lanes().all(|l| !l.edge().vertices().any(at_back)));
        let tilt = Transform::from_rotation_about(Vec3::new(10.0, 0.0, 14.6), Vec3::Y, atan(0.5));
        let tilted = world
            .face(right)
            .surface()
            .set_image(&tilt, world.face(right).inner_point())
            .expect("a plane has an image under a motion")
            .surface;
        let image = |face: FaceId| {
            if face == right {
                FaceImage::moved(tilted.clone())
            } else {
                FaceImage::identity()
            }
        };
        let bodies = world.bodies().iter().count();
        assert_eq!(
            skin::solid_skin(&mut world, body, image, keep),
            Err(SkinError::LoopsPass(back))
        );
        assert_eq!(world.bodies().iter().count(), bodies, "the skin leaves nothing behind");
        assert_eq!(
            image_of_solid(&mut world, body, image, keep),
            Err(SolidOffsetError::Skin(SkinError::LoopsPass(back)))
        );
        assert_eq!(world.bodies().iter().count(), bodies, "nothing is left behind");
    }

    #[test]
    fn the_offset_of_a_solid_does_not_ask_what_the_solid_hides() {
        // The same solid and images read as the set of points its boundary encloses: the skin is the image.
        let mut world = World::new();
        let (body, images, skin) = ball_moved_out(&mut world, 31.0);
        let faces = world.body(skin.body).faces().count();
        world.remove_body(skin.body);
        let image = |face: FaceId| images[&face].clone();
        let [result] = offset_solid(&mut world, body, image, keep).expect("the skin")[..] else {
            panic!("one solid");
        };
        assert_eq!(world.body(result).faces().count(), faces);
    }

    #[test]
    fn the_discs_of_faces_that_share_an_edge_leave_no_edge_behind() {
        // A block with a dimple in its top and one in the side beside it: the two faces share an edge, and both are
        // replaced by the discs of their dimples. Removed again, the sheet of the discs leaves the world as it was.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let top = ball(&mut world, 2, Vec3::new(20.0, 20.0, 20.0), 5.0);
        let side = ball(&mut world, 3, Vec3::new(40.0, 20.0, 10.0), 5.0);
        world
            .boolean(body, &[top, side], BoolOp::Subtract)
            .expect("two dimples");
        let feet = loops_with_discs(&world, body);
        // The loop of each dimple on its plane and on its sphere.
        assert_eq!(feet.len(), 4);
        let counts = |world: &World| {
            (
                world.faces().iter().count(),
                world.edges().iter().count(),
                world.vertices().iter().count(),
            )
        };
        let before = counts(&world);
        let planar: Vec<_> = feet
            .iter()
            .copied()
            .filter(|&(face, _)| matches!(world.face(face).surface(), Surface::Plane(_)))
            .collect();
        let [a, b] = planar[..] else {
            panic!("each dimple has a planar opening")
        };
        let box_a = cut_bounds(&mut world, body, a).expect("the top and side are cut");
        let box_b = cut_bounds(&mut world, body, b).expect("the top and side are cut");
        assert!(!box_a.expanded(MAX_LOCAL_TOL).intersects(&box_b));
        assert!(
            discs_apart(&mut world, body, a, b),
            "the full Boolean agrees with the boxes"
        );
        let (sheet, discs) = disc_sheet(&mut world, body, &feet);
        assert_eq!(discs.len(), feet.len());
        world.remove_body(sheet);
        assert_eq!(counts(&world), before);
    }

    /// Asserts that the solids `a` and `b` have the same numbers of faces and edges, the same volume and the same
    /// area, both within a millionth.
    fn assert_same_solid(world: &World, a: BodyId, b: BodyId) {
        let (a, b) = (world.body(a), world.body(b));
        assert_eq!(a.faces().count(), b.faces().count());
        assert_eq!(a.edges().count(), b.edges().count());
        let volume = |body: pm_topology::BodyRef<'_>| {
            let rough = body.mass_properties(1.0).expect("converges").volume;
            body.mass_properties(1e-9 * rough).expect("converges").volume
        };
        let (va, vb) = (volume(a), volume(b));
        assert!((va - vb).abs() < 1e-6 * vb, "volume {va} against {vb}");
        let (aa, ab) = (a.area(1e-9).expect("converges"), b.area(1e-9).expect("converges"));
        assert!((aa - ab).abs() < 1e-6 * ab, "area {aa} against {ab}");
    }

    /// The face of `body` on a sphere.
    fn sphere_of(world: &World, body: BodyId) -> FaceId {
        world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Sphere(_)))
            .expect("a face on a sphere")
            .id()
    }

    #[test]
    fn a_disc_is_a_cut_only_where_it_lies_inside_the_solid_at_concave_edges_and_outside_it_at_convex_ones() {
        // The disc of the loop of the dome on its sphere is the lower half of the sphere: inside the plate of 12, out
        // of the plate of 4 below. The loop of the top around the dome bounds the disc under the dome, inside both.
        for (thickness, on_sphere) in [(12.0, true), (4.0, false)] {
            let mut world = World::new();
            let body = dome_on_plate(&mut world, thickness, false, false);
            let sphere = sphere_of(&world, body);
            assert_eq!(world.face(sphere).disc_loops(), vec![0]);
            assert_eq!(
                cut_bounds(&mut world, body, (sphere, 0)).is_some(),
                on_sphere,
                "{thickness}"
            );
            let top = world
                .body(body)
                .faces()
                .find(|f| f.loops().count() == 2)
                .expect("the top")
                .id();
            let around = world.face(top).disc_loops();
            assert_eq!(around.len(), 1);
            assert!(cut_bounds(&mut world, body, (top, around[0])).is_some(), "{thickness}");
        }
        // The dimple: the disc of its sphere, the upper half of the sphere, lies above the block, outside it, at convex
        // edges.
        let mut world = World::new();
        let body = dimpled_block(&mut world, false);
        let sphere = sphere_of(&world, body);
        assert!(cut_bounds(&mut world, body, (sphere, 0)).is_some());
    }

    #[test]
    fn a_half_ball_is_the_ball_less_its_other_half_whose_cut_is_no_cut_again() {
        // The disc of the sphere, the lower half of it, lies outside the half ball at convex edges: a cut, beyond which
        // the flat face is a depression. Its piece is the lower half ball: the flat face turned, closed by a cap, the
        // lower half of the sphere. Seen by itself that piece is a half ball again, with the same cut; with its cap
        // named, the cut is taken already and the piece has no features, so that taking the pieces ends.
        let mut world = World::new();
        let half = half_ball(&mut world, Vec3::ZERO, 10.0);
        let sphere = sphere_of(&world, half);
        assert!(cut_bounds(&mut world, half, (sphere, 0)).is_some());
        let bodies = world.bodies().iter().count();
        let found = features(&mut world, half, &BTreeSet::new(), &|_, _| true);
        let [(feature, piece)] = found.as_slice() else {
            panic!("one feature, got {}", found.len());
        };
        assert_eq!(feature.kind, FeatureKind::Depression);
        assert_eq!(feature.feet, vec![(sphere, 0)]);
        assert_eq!(world.body(piece.body).faces().count(), 2);
        let volume = world.body(piece.body).mass_properties(1e-6).expect("converges").volume;
        let other_half = 2.0 / 3.0 * PI * 1000.0;
        assert!((volume - other_half).abs() < 1e-6 * other_half, "{volume}");
        let caps = piece.caps(&BTreeSet::new(), Some(feature));
        let cap: Vec<FaceId> = caps.iter().copied().collect();
        assert_eq!(cap.len(), 1, "the lower half of the sphere");
        assert_eq!(piece.sources[&cap[0]].0, sphere);
        assert!(features(&mut world, piece.body, &caps, &|_, _| true).is_empty());
        let again = features(&mut world, piece.body, &BTreeSet::new(), &|_, _| true);
        assert_eq!(
            again.len(),
            1,
            "without its cap named the piece is cut where it was cut off"
        );
        // The base keeps the caps of the solid it is taken from, a feature piece adds its own.
        let (base, _) = without_features(&mut world, half, std::slice::from_ref(feature));
        assert!(base.caps(&BTreeSet::new(), None).is_empty());
        let inherited = base.caps(&BTreeSet::from([sphere]), None);
        assert_eq!(inherited.len(), 1);
        for made in [piece.body, again[0].1.body, base.body] {
            world.remove_body(made);
        }
        assert_eq!(world.bodies().iter().count(), bodies, "every copy removed");
    }

    #[test]
    fn an_offset_by_the_pieces_that_closes_where_the_wall_does_not_is_refused_beside_the_edge() {
        // A block of 40 by 40 and 20 high with a pocket of 10 by 10, 3 deep, in its top, walls of 4 to the inside and
        // the floor of the pocket open. The offset of the block without the pocket ends 4 below its top, that of the
        // pocket 1 above there: the first less the second is a cavity that ends under the open floor. The wall over the
        // top ends below the edges of the pocket, beside no image.
        let mut world = World::new();
        let plate = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let pocket = block(&mut world, 2, Vec3::new(15.0, 15.0, 17.0), Vec3::new(25.0, 25.0, 30.0));
        let body = world
            .boolean(plate, &[pocket], BoolOp::Subtract)
            .expect("a pocket")
            .bodies[0];
        name_all(&mut world);
        let lies_at = |face: FaceId, z: f64| {
            let bounds = world.face(face).space_box();
            (bounds.min.z - z).abs() < 1e-9 && (bounds.max.z - z).abs() < 1e-9
        };
        let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
        let floor = faces
            .iter()
            .copied()
            .find(|&face| lies_at(face, 17.0))
            .expect("the floor");
        let top = faces
            .iter()
            .copied()
            .find(|&face| lies_at(face, 20.0))
            .expect("the top");
        let distance = |face: FaceId| if face == floor { 0.0 } else { -4.0 };
        let bodies = world.bodies().iter().count();

        let images: BTreeMap<FaceId, FaceImage> = faces
            .iter()
            .map(|&face| (face, FaceImage::offset(distance(face))))
            .collect();
        let mut other = world.clone();
        let (reading, extent) = (Reading::Boundary, Extent::Bounded);
        let [closed] = decomposed(&mut other, body, &BTreeSet::new(), &images, &keep, reading, extent)
            .expect("the pieces have offsets")
            .expect("the pocket is a feature")[..]
        else {
            panic!("one cavity");
        };
        let volume = other.body(closed).mass_properties(1e-6).expect("converges").volume;
        assert!((volume - 32.0 * 32.0 * 12.0).abs() < 1e-6 * volume);

        let refused = world.offset_solid(body, |face| FaceImage::offset(distance(face)), keep);
        let Err(SolidOffsetError::UnevenWall(SkinFace::Step(edge))) = refused else {
            panic!("the walls end beside an edge: {refused:?}");
        };
        let on: Vec<FaceId> = world.edge(edge).faces().map(|face| face.id()).collect();
        assert!(on.contains(&top) && !on.contains(&floor), "{on:?}");
        assert_eq!(world.bodies().iter().count(), bodies, "nothing is left behind");
    }

    #[test]
    fn an_offset_without_a_boss_is_refused_where_the_wall_below_the_boss_is_thicker_than_the_boss_is_high() {
        // A block of 40 by 40 and 20 high with a boss 3 high on its top, and a wall below the top of the boss alone.
        // The image of that top bounds a pit 1 deep below the foot for a wall of 4: a boss that is round is missing
        // from the skin, without the pit, and one of flat sides leaves nothing of itself where the pieces are combined.
        // What is told is an edge of the top, below which the side of the pit is missing. With a wall of 2 the boss is
        // lower.
        let (radius, area) = (5.0, 100.0);
        for (is_round, foot) in [(true, PI * radius * radius), (false, area)] {
            let mut world = World::new();
            let plate = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
            let boss = if is_round {
                column(&mut world, 2, 20.0, 20.0, radius, 20.0, 3.0)
            } else {
                block(&mut world, 2, Vec3::new(15.0, 15.0, 20.0), Vec3::new(25.0, 25.0, 23.0))
            };
            let body = world.boolean(plate, &[boss], BoolOp::Unite).expect("a boss").bodies[0];
            name_all(&mut world);
            let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
            let is_top = |face: &FaceId| (world.face(*face).space_box().min.z - 23.0).abs() < 1e-9;
            let top = faces.iter().copied().find(is_top).expect("the top of the boss");
            let image = |t: f64| move |face: FaceId| FaceImage::offset(if face == top { -t } else { 0.0 });

            let lower = world.offset_solid(body, image(2.0), keep).expect("a lower boss");
            let volume = volume_of(&world, &lower);
            assert!((volume - 32000.0 - foot).abs() < 1e-6 * volume, "{volume}");

            let images: BTreeMap<FaceId, FaceImage> = faces.iter().map(|&face| (face, image(4.0)(face))).collect();
            let mut other = world.clone();
            let skin = by_skin(&mut other, body, &images, &keep, Reading::Boundary).expect("one shell");
            assert_eq!(skin.is_ok_and(|skin| !skin.is_whole), is_round);
            let bodies = world.bodies().iter().count();
            let refused = world.offset_solid(body, image(4.0), keep);
            let Err(SolidOffsetError::UnevenWall(SkinFace::Step(edge))) = refused else {
                panic!("a wall uneven below an edge: {refused:?}");
            };
            assert!(world.edge(edge).faces().any(|face| face.id() == top));
            assert_eq!(world.bodies().iter().count(), bodies, "nothing is left behind");
        }
    }

    #[test]
    fn a_top_that_moves_down_past_the_floor_of_a_pocket_is_refused_where_the_floor_stays() {
        // A block of 40 by 40 and 20 high with a pocket of 20 by 20 and 10 deep, whose top alone moves down. By 9 it
        // leaves a pocket 1 deep. By 11 the pocket is gone from the block 9 high as a piece of it, but the millimeter
        // below its floor is not under the top: no piece holds that.
        let mut world = World::new();
        let plate = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let pocket = block(&mut world, 2, Vec3::new(10.0, 10.0, 10.0), Vec3::new(30.0, 30.0, 30.0));
        let body = world
            .boolean(plate, &[pocket], BoolOp::Subtract)
            .expect("a pocket")
            .bodies[0];
        name_all(&mut world);
        let lies_on_top = |face: &FaceRef<'_>| (face.space_box().min.z - 20.0).abs() < 1e-9;
        let top = world.body(body).faces().find(lies_on_top).expect("the top").id();
        let image = |t: f64| move |face: FaceId| FaceImage::offset(if face == top { -t } else { 0.0 });

        let lower = world.offset_solid(body, image(9.0), keep).expect("a shallow pocket");
        let volume = volume_of(&world, &lower);
        assert!(
            (volume - (40.0 * 40.0 * 11.0 - 20.0 * 20.0)).abs() < 1e-6 * volume,
            "{volume}"
        );

        let bodies = world.bodies().iter().count();
        let refused = world.offset_solid(body, image(11.0), keep);
        assert!(matches!(refused, Err(SolidOffsetError::UnevenWall(_))), "{refused:?}");
        assert_eq!(world.bodies().iter().count(), bodies, "nothing is left behind");
    }

    #[test]
    fn past_a_round_smaller_than_the_wall_the_image_beside_it_goes_on_up_to_the_open_face() {
        // A block of 40 by 30 and 20 high, its front open and rounded by 2 at the edge to the top, walls of 3 inside.
        // Nothing is left of the image of the round, and that of the top goes on up to the plane of the front: a
        // cavity of 34 by 27 by 14. A step beside the round would leave the wall 2 thick there.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 30.0, 20.0));
        let upper = edge(&world, body, Vec3::new(0.0, 0.0, 20.0), Vec3::new(40.0, 0.0, 20.0));
        blended(&mut world, body, &[upper], BlendSection::circular(Law::Constant(2.0)));
        let is_front = |face: &FaceId| world.face(*face).space_box().max.y < 1e-9;
        let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
        let front = faces.iter().copied().find(is_front).expect("the front");
        let image = |face: FaceId| FaceImage::offset(if face == front { 0.0 } else { -3.0 });
        let images: BTreeMap<FaceId, FaceImage> = faces.iter().map(|&face| (face, image(face))).collect();

        let cavity = world.offset_solid(body, image, keep).expect("the cavity");
        let volume = volume_of(&world, &cavity);
        assert!((volume - 34.0 * 27.0 * 14.0).abs() < 1e-6 * volume, "{volume}");
        // With the step the cavity takes 1 by 2 more below the top, along all of the front.
        let more = block(&mut world, 9, Vec3::new(3.0, 0.0, 17.0), Vec3::new(37.0, 2.0, 18.0));
        let stepped = world
            .boolean(cavity[0], &[more], BoolOp::Unite)
            .expect("one cavity")
            .bodies;
        assert!(skin::refuted(&world, body, &images, &stepped).is_some());
    }

    #[test]
    fn containment_with_a_vertex_outside_the_box_agrees_with_subtraction() {
        // Cubes about the centre of a ball. A corner of the middle cube lies outside the ball but inside its
        // box. Only the largest cube has a vertex outside the box. A concentric ball has no vertices to test.
        let mut world = World::new();
        let outer = ball(&mut world, 1, Vec3::ZERO, 10.0);
        let [small, crossing, large] = [4.0, 7.0, 12.0].map(|half| {
            let corner = Vec3::new(half, half, half);
            block(&mut world, 2, -corner, corner)
        });
        let round = ball(&mut world, 3, Vec3::ZERO, 12.0);
        let bodies = world.bodies().iter().count();
        for (inner, inside) in [
            (small, true),
            (crossing, false),
            (large, false),
            (round, false),
            (outer, true),
        ] {
            let (target, tool) = (world.copy_body(inner), world.copy_body(outer));
            let general = leaves_nothing(&mut world, target, &[tool], BoolOp::Subtract);
            assert_eq!(general, Some(inside), "{inner:?}");
            assert_eq!(contained_in(&mut world, inner, outer), inside, "{inner:?}");
            assert_eq!(world.bodies().iter().count(), bodies);
        }
    }

    #[test]
    fn what_the_base_hides_stays_hidden_where_its_image_holds_it() {
        // A ball of radius 10 and its images: the larger ball holds it, the smaller does not; for a depression, whose
        // hidden part lies outside the base, the other way around. A ball beside it, several solids or none: not known.
        let mut world = World::new();
        let before = crate::boolean_tests::ball(&mut world, 1, Vec3::ZERO, 10.0);
        let larger = crate::boolean_tests::ball(&mut world, 2, Vec3::ZERO, 12.0);
        let smaller = crate::boolean_tests::ball(&mut world, 3, Vec3::ZERO, 8.0);
        let beside = crate::boolean_tests::ball(&mut world, 4, Vec3::new(15.0, 0.0, 0.0), 10.0);
        let bodies = world.bodies().iter().count();
        assert!(keeps_hidden(&mut world, before, &[larger], FeatureKind::Protrusion));
        assert!(!keeps_hidden(&mut world, before, &[smaller], FeatureKind::Protrusion));
        assert!(!keeps_hidden(&mut world, before, &[larger], FeatureKind::Depression));
        assert!(keeps_hidden(&mut world, before, &[smaller], FeatureKind::Depression));
        for kind in [FeatureKind::Protrusion, FeatureKind::Depression] {
            assert!(!keeps_hidden(&mut world, before, &[beside], kind));
            assert!(!keeps_hidden(&mut world, before, &[larger, beside], kind));
            assert!(!keeps_hidden(&mut world, before, &[], kind));
        }
        assert_eq!(
            world.bodies().iter().count(),
            bodies,
            "the solids asked stay, every copy is removed"
        );
        // A block against itself, and against the block with one face moved out or in: every other face lies on
        // itself.
        let mut world = World::new();
        let [plate, thicker, thinner] = [10.0, 13.0, 7.0]
            .map(|height| crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, height)));
        for kind in [FeatureKind::Protrusion, FeatureKind::Depression] {
            assert!(keeps_hidden(&mut world, plate, &[plate], kind));
        }
        assert!(keeps_hidden(&mut world, plate, &[thicker], FeatureKind::Protrusion));
        assert!(!keeps_hidden(&mut world, plate, &[thinner], FeatureKind::Protrusion));
        assert!(keeps_hidden(&mut world, plate, &[thinner], FeatureKind::Depression));
        assert!(!keeps_hidden(&mut world, plate, &[thicker], FeatureKind::Depression));
    }

    #[test]
    fn the_caps_of_a_feature_stay_where_the_base_holds_what_it_hid_and_move_where_it_gives_way() {
        // The column that starts inside the ball (the layout of the sweep): the solid is the ball united with the stub
        // outside it, closed by a cap on the sphere. The ball grown past the end of the column, or over the whole
        // column: the stub as it was, united with the larger ball. The ball shrunk: the stub runs on along its side to
        // the smaller ball. Each against the two primitives built with the face moved and united.
        use crate::local_sweep_tests::{Case, Outcome, Part, layouts, run};
        let layout = layouts()
            .into_iter()
            .find(|(name, _)| *name == "start-inside")
            .expect("a layout of the sweep")
            .1;
        for distance in [12.0, 23.0, 31.0, -4.0, -8.0] {
            let outcome = run(&Case {
                layout,
                rounds: Vec::new(),
                radius: 0.0,
                part: Part::Sphere,
                distance,
            });
            assert!(
                matches!(outcome, Outcome::Same),
                "the ball by {distance}: {} {}",
                outcome.kind(),
                outcome.detail()
            );
        }
    }

    #[test]
    fn a_dimple_is_the_feature_whichever_face_comes_first() {
        // From the sphere's side the faces beyond its cut are the rest of the block, closed by the upper half of the
        // sphere: turned around for a depression, its normals point into the region it encloses, which is unbounded.
        // From the top's side, the dimple: the sphere, which grown over the disc of the top closes into the whole ball,
        // whose upper half lies above the block, outside it: the piece is the ball, closed by its own face.
        for ball_first in [false, true] {
            let mut world = World::new();
            let body = dimpled_block(&mut world, ball_first);
            let sphere = sphere_of(&world, body);
            let found = features(&mut world, body, &BTreeSet::new(), &|_, _| true);
            let [(feature, piece)] = found.as_slice() else {
                panic!("{ball_first}: one feature, got {}", found.len());
            };
            assert_eq!(feature.kind, FeatureKind::Depression);
            assert_eq!(feature.faces, vec![sphere]);
            let made = world.body(piece.body);
            assert_eq!(made.faces().count(), 1, "{ball_first}");
            let volume = made.mass_properties(1e-6).expect("converges").volume;
            let whole = 4.0 / 3.0 * PI * 1000.0;
            assert!((volume - whole).abs() < 1e-6 * whole, "{ball_first}: {volume}");
        }
    }

    #[test]
    fn of_a_boss_on_a_boss_the_upper_is_the_feature_and_the_lower_one_of_the_rest() {
        // The block 40 × 40 × 10, the boss [10, 30]² up to 20 on it, the boss [15, 25]² up to 30 on that. The loop of
        // either boss on the face below is a cut; the walk from the block's top crosses the cut of the upper boss on the
        // top of the lower from inside and is no candidate. The upper boss is the feature; B₀, the block with the lower
        // boss, has the lower boss as its feature in turn.
        use crate::boolean_tests::block;
        let mut world = World::new();
        let b = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 10.0));
        let lower = block(&mut world, 2, Vec3::new(10.0, 10.0, 10.0), Vec3::new(30.0, 30.0, 20.0));
        let upper = block(&mut world, 3, Vec3::new(15.0, 15.0, 20.0), Vec3::new(25.0, 25.0, 30.0));
        let body = world.boolean(b, &[lower, upper], BoolOp::Unite).expect("united").bodies[0];
        let volume = |world: &World, body: BodyId| world.body(body).mass_properties(1e-6).expect("converges").volume;
        let found = features(&mut world, body, &BTreeSet::new(), &|_, _| true);
        let [(feature, piece)] = found.as_slice() else {
            panic!("one feature, got {}", found.len());
        };
        assert_eq!(feature.kind, FeatureKind::Protrusion);
        assert_eq!(feature.faces.len(), 5);
        assert!((volume(&world, piece.body) - 1000.0).abs() < 1e-6 * 1000.0);
        let (base, _) = without_features(&mut world, body, std::slice::from_ref(feature));
        assert!((volume(&world, base.body) - 20000.0).abs() < 1e-6 * 20000.0);
        let inner = features(&mut world, base.body, &BTreeSet::new(), &|_, _| true);
        let [(lower_boss, lower_piece)] = inner.as_slice() else {
            panic!("one feature of B₀, got {}", inner.len());
        };
        assert_eq!(lower_boss.faces.len(), 5);
        assert!((volume(&world, lower_piece.body) - 4000.0).abs() < 1e-6 * 4000.0);
    }
}
