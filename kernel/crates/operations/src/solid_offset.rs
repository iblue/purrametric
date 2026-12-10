//! The offset of a solid ([`crate::OperationsWorld::offset_solid`]): the regularized raw offset, the points that the
//! raw offset of the solid winds around at least once. The raw offset is the image of the boundary, every face on the
//! offset of its surface ([`crate::skin`]); it may run into itself, and then winds twice around what both parts hold.
//! Only valid solids are built, and the offset follows from them by the boolean, because winding numbers add:
//!
//! 1. Where the raw offset keeps the topology of the solid and runs into nothing, it bounds the offset: the skin of
//!    the solid.
//! 2. Wherever the skin fails, with any of its failures, the solid B is taken by what it is made of: decomposed into
//!    pieces whose boundaries add up to that of B, so that their raw offsets add up to that of B, and so do the
//!    winding numbers. Each piece is offset by the same rule, and the offsets are combined by the boolean, which finds
//!    every edge and vertex between them anew: a change of topology where a piece meets the rest needs no rule.
//!
//! | Decomposition | Piece M | B | Offset |
//! |---|---|---|---|
//! | at its shells | a cavity, the inner shell turned around | B₀ − M, B₀ the outer shell | O(B₀) − O(M) |
//! | at a feature standing on its feet ([`features`]), all edges at its feet convex | a depression: a hole, a pocket, a slot | B₀ − M | O(B₀) − O(M) |
//! | the same, all edges at its feet concave | a protrusion: a boss, a rib inside a face, a column standing in a ball | B₀ ∪ M | O(B₀) ∪ O(M) |
//!
//!    The solid is cut by discs. A foot is a loop of a face that bounds a disc of its surface on the side away from the
//!    face ([`OrientedFaceRef::disc_loops`]) and whose disc lies inside the solid at concave edges, outside it at
//!    convex ones ([`is_cut`]); the discs of one decomposition lie apart from each other ([`discs_apart`]). A feature
//!    is the part of the solid (protrusion) or of the space outside it (depression) its discs cut off, so that
//!    B = B₀ ∪ M or B₀ − M holds as sets of points and both pieces are solids. B₀ is B without the features, every face
//!    with a foot grown over its disc. A feature is closed by its own faces where they close it within the solid
//!    ([`closed_by_own_faces`]): the column standing in a ball is the whole column. Otherwise it is closed by caps on
//!    the surfaces of its feet, which lie in both B₀ and M and move like the faces they lie on, so that they cancel.
//!    Every piece has fewer faces than the solid, so that taking the pieces by the same rule ends. A solid of several
//!    shells is decomposed at its shells first, the outer shell then at its features.
//!
//! 3. Where the solid has no pieces, or a piece fails in turn, it fails with the failure of its own skin, which names
//!    what the caller sees: the half ball with its flat face moved past its top has no piece with fewer faces.
//!
//! The pieces are temporary bodies of the world, removed once their offsets exist; the offset may be empty (a ring
//! thinner than twice the distance) or fall into several solids.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_naming::Name;
use pm_numerics::MAX_LOCAL_TOL;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendSide, BodyCopy, BodyId, BodyKind, EdgeId, EdgeRef, FaceId, LoopSpec, VertexId, World};

use crate::boolean::{BoolOp, BooleanError};
use crate::merge;
use crate::patch;
use crate::skin::{self, FaceImage, SkinCell, SkinError};

/// Why a solid has no offset.
#[derive(Clone, Debug, PartialEq)]
pub enum SolidOffsetError {
    /// The skin of the solid or of a piece of it fails, and no decomposition helps.
    Skin(SkinError),
    /// The boolean that combines the offsets of the pieces fails.
    Boolean(BooleanError),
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
/// between two faces of `faces` or on a loop of `feet`; each foot is a cut of the solid ([`is_cut`]): a loop of its face
/// that bounds a disc of the surface of the face on the side away from it ([`OrientedFaceRef::disc_loops`]), which lies
/// inside the solid for a protrusion and outside it for a depression. Established by [`features`].
#[derive(Clone, Debug, PartialEq, Eq)]
struct Feature {
    /// The faces beyond the feet, ascending.
    faces: Vec<FaceId>,
    /// The feet: a face of the solid and the place of one of its loops among its stored loops.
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
/// convex ([`is_cut`]). The candidates are the cuts in the order of the faces and their loops ([`walked`]). A candidate
/// is a feature where:
///
/// 1. the edges of all its feet are of one kind, concave or convex ([`kind_of`]);
/// 2. no feature taken runs along the same ring of edges ([`ring_of`]): the two sides of one loop of edges are two
///    candidates for one cut, of which the first that holds is taken;
/// 3. it fits beside every feature taken ([`Feature::fits_beside`]): no shared face, no foot on a face of another. A
///    feature that holds the cut of another is no candidate ([`walked`]): of a boss on a boss the upper is the feature,
///    and the lower is one of B₀, found where the image of B₀ fails in turn;
/// 4. its discs lie apart from each other and from those of the features taken ([`discs_apart`]);
/// 5. its piece ([`feature_piece`]) has fewer faces than the solid, so that taking every piece by the same rule ends;
///    and the piece of a depression is bounded: turned, its normals point out of the region it encloses
///    ([`FaceAlgorithmsShellRef::points_outward`]).
///
/// Then B = B₀ ∪ M for a protrusion and B = B₀ − M for a depression as sets of points, and both are solids.
///
/// # Cost
/// Per face the loops that bound discs, with the sign of the area of every loop that does not wind; per such loop the
/// convexity of its edges and, where they are of one kind, a copy of the body for its disc, one for the solid and one
/// boolean; per candidate a walk over its faces, per pair of its discs with those after it and those taken a copy of
/// the body each and, where their boxes meet, two booleans, and its piece. Only where the skin of the solid fails.
fn features(world: &mut World, body: BodyId) -> Vec<(Feature, Piece)> {
    let faces_of_body: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let mut cuts: BTreeMap<FaceId, Vec<usize>> = BTreeMap::new();
    for &face in &faces_of_body {
        let mut kept = Vec::new();
        for index in world.face(face).disc_loops() {
            if is_cut(world, body, (face, index)) {
                kept.push(index);
            }
        }
        cuts.insert(face, kept);
    }
    let is_foot = |face: FaceId, index: usize| cuts[&face].contains(&index);
    let mut found: Vec<(Feature, Piece)> = Vec::new();
    let mut rings: BTreeSet<Vec<EdgeId>> = BTreeSet::new();
    for &face in &faces_of_body {
        for &index in &cuts[&face] {
            if rings.contains(&ring_of(world, face, index)) {
                continue;
            }
            let Some(feature) = walked(world, face, index, &is_foot) else {
                continue;
            };
            if !found.iter().all(|(other, _)| other.fits_beside(&feature)) {
                continue;
            }
            // Each disc of the candidate against those after it and those of the features taken.
            let taken: Vec<(FaceId, usize)> = found.iter().flat_map(|(other, _)| other.feet.clone()).collect();
            let crossing = feature.feet.iter().enumerate().any(|(k, &foot)| {
                let others: Vec<_> = feature.feet[k + 1..].iter().chain(&taken).copied().collect();
                others.into_iter().any(|other| !discs_apart(world, body, foot, other))
            });
            if crossing {
                continue;
            }
            let piece = feature_piece(world, body, &feature);
            let smaller = world.body(piece.body).faces().count() < faces_of_body.len();
            let bounded = feature.kind == FeatureKind::Protrusion
                || world.body(piece.body).shells().all(|shell| shell.points_outward(None));
            if !(smaller && bounded) {
                world.remove_body(piece.body);
                continue;
            }
            rings.extend(feature.feet.iter().map(|&(f, k)| ring_of(world, f, k)));
            found.push((feature, piece));
        }
    }
    found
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
    let kind = kind_of(world, &feet)?;
    Some(Feature {
        faces: faces.into_iter().collect(),
        feet,
        kind,
    })
}

/// The kind of the feature with the feet `feet` ([`FeatureKind`]), by the convexity of every edge of the feet in its
/// middle; none where an edge is smooth or the edges are of both kinds.
fn kind_of(world: &World, feet: &[(FaceId, usize)]) -> Option<FeatureKind> {
    let mut kind = None;
    for &(face, index) in feet {
        let foot = world
            .face(face)
            .loops()
            .nth(index)
            .expect("a foot is a loop of its face");
        for lane in foot.lanes() {
            let edge = lane.edge();
            let this = match edge.convexity((edge.t0() + edge.t1()) / 2.0) {
                Convexity::Convex(_) => FeatureKind::Depression,
                Convexity::Concave(_) => FeatureKind::Protrusion,
                Convexity::Smooth => return None,
            };
            if kind.is_some_and(|k| k != this) {
                return None;
            }
            kind = Some(this);
        }
    }
    kind
}

/// A piece of a decomposed solid: a temporary body, per face of it the face of the solid it comes from, with whether
/// its normal points the other way, and per edge of it the edge of the solid it is a copy of.
///
/// Invariant: every face of the body is a key of `sources`, and every edge of it a key of `edges`: a piece removes
/// faces of a copy of the solid and rebuilds faces on the edges they had, or patches such a copy, whose every face and
/// edge is the image of one of the copy ([`patch::Patched`]). Established by the functions that take pieces.
struct Piece {
    body: BodyId,
    sources: BTreeMap<FaceId, (FaceId, bool)>,
    edges: BTreeMap<EdgeId, EdgeId>,
}

impl Piece {
    /// The cell of the skin of the solid the piece was taken from that the cell `cell` of the skin of the piece stands
    /// for: a face and a step edge of the piece as the face and the edge of the solid they come from, so that a caller
    /// of the offset of the solid names the cells of every piece by its own objects.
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
            SkinCell::Step(edge, name) => SkinCell::Step(
                *self
                    .edges
                    .get(&edge)
                    .expect("every edge of a piece is a copy of an edge of its solid"),
                name,
            ),
        }
    }
}

/// The copies of the edges of a copy of a body, each to the edge it copies.
fn copied_edges(copy: &BodyCopy) -> BTreeMap<EdgeId, EdgeId> {
    copy.edges.iter().map(|&(old, new)| (new, old)).collect()
}

/// B₀: a copy of `body` without the faces of `features`, every face with a foot closed over it ([`close_feet`]).
///
/// # Cost
/// A copy of the body; per face with a foot its loops rebuilt.
fn without_features(world: &mut World, body: BodyId, features: &[Feature]) -> Piece {
    let copy = world.copy_body_mapped(body);
    let image: BTreeMap<FaceId, FaceId> = copy.faces.iter().copied().collect();
    let mut sources: BTreeMap<FaceId, (FaceId, bool)> =
        copy.faces.iter().map(|&(old, new)| (new, (old, false))).collect();
    let feet: Vec<(FaceId, usize)> = features.iter().flat_map(|f| f.feet.iter().copied()).collect();
    let faces: Vec<FaceId> = features.iter().flat_map(|f| f.faces.iter().copied()).collect();
    for face in &faces {
        sources.remove(&image[face]);
    }
    for (face, rebuilt) in close_feet(world, &image, &feet, &faces) {
        sources.remove(&image[&face]);
        sources.insert(rebuilt, (face, false));
    }
    world.regroup_shells(copy.body);
    Piece {
        body: copy.body,
        sources,
        edges: copied_edges(&copy),
    }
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
/// vertices only they used. Returns per face with a foot its rebuilt image, in the order of the faces. The shells are
/// not regrouped.
///
/// # Preconditions
/// `feet` are the feet of `faces` ([`feet_of`]), and `image` maps every face of both to its image, whose loops are
/// those of the face in the same order.
///
/// # Cost
/// Per face with a foot its loops rebuilt; per face of `faces` its removal.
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
    let rebuilt: Vec<(FaceId, FaceId)> = by_face
        .into_iter()
        .map(|(face, closed)| (face, rebuilt_without(world, image[&face], &closed)))
        .collect();
    for face in faces {
        world.remove_face(image[face]);
    }
    rebuilt
}

/// Rebuilds `face` without its loops at the places `closed`: the face is stripped and added again with its other
/// loops, its edges kept. The new face.
fn rebuilt_without(world: &mut World, face: FaceId, closed: &[usize]) -> FaceId {
    let old = world.face(face);
    let (shell, surface, facing, name, blend) = (
        old.shell().id(),
        old.surface().clone(),
        old.facing(),
        old.name().clone(),
        old.blend().cloned(),
    );
    let kept = || {
        old.loops()
            .enumerate()
            .filter(|(k, _)| !closed.contains(k))
            .map(|(_, l)| l)
    };
    let loops: Vec<LoopSpec> = kept()
        .map(|l| LoopSpec {
            lanes: l.lanes().map(|lane| lane.spec()).collect(),
        })
        .collect();
    let sides: Vec<Option<BlendSide>> = kept().flat_map(|l| l.lanes()).map(|lane| lane.blend_side()).collect();
    world.strip_face(face);
    let new = world.add_face(shell, surface, facing, name, blend, loops);
    world.face_mut(new).set_blend_sides(&sides);
    new
}

/// Replaces the face `face` by a cap per loop of it at the places `loops`: the disc each bounds on the surface of the
/// face on the side away from it, the face turned around and bounded by that loop alone, with its name. The face is
/// stripped; its edges stay. The caps in the order of `loops`.
///
/// # Preconditions
/// Every place of `loops` is that of a loop of `face`.
///
/// # Cost
/// The lanes of the loops copied; one face added per cap.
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
    world.strip_face(face);
    specs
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
        .collect()
}

/// The feet `feet` grouped by their faces: per face the places of its loops that are feet, in the order of the faces.
fn feet_by_face(feet: &[(FaceId, usize)]) -> BTreeMap<FaceId, Vec<usize>> {
    let mut by_face: BTreeMap<FaceId, Vec<usize>> = BTreeMap::new();
    for &(face, index) in feet {
        by_face.entry(face).or_default().push(index);
    }
    by_face
}

/// The solid of `feature` of `body`: a copy of its faces, closed by a cap on the surface of every foot ([`caps_on`]),
/// and turned around for a depression, so that its normals point out of the space the feature is.
///
/// # Cost
/// A copy of the body, of which all faces but those of the feature and the caps are removed.
fn feature_solid(world: &mut World, body: BodyId, feature: &Feature) -> Piece {
    let copy = world.copy_body_mapped(body);
    let image: BTreeMap<FaceId, FaceId> = copy.faces.iter().copied().collect();
    let turned = feature.kind == FeatureKind::Depression;
    let mut sources = BTreeMap::new();
    for (face, loops) in feet_by_face(&feature.feet) {
        for cap in caps_on(world, image[&face], &loops) {
            // The cap faces against its face; a depression turns it back.
            sources.insert(cap, (face, !turned));
        }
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

/// Whether the disc of the foot `foot` of `body` is a cut of the solid: it lies inside the solid where the edges of the
/// foot are concave (a protrusion stands on it), outside where they are convex (a depression opens there), apart from
/// its rim, which lies on edges of the solid. Decided by the boolean of the disc as a sheet of one face
/// ([`disc_sheet`]) with a copy of the solid: the pieces of the disc outside the solid (subtract) for a protrusion,
/// inside it (intersect) for a depression, of which there must be none. None where the edges of the foot are smooth or
/// of both kinds ([`kind_of`]); false where the boolean fails: that the disc lies so is not known.
///
/// # Cost
/// The convexity of every edge of the foot at one place; a copy of the body for the sheet and one for the boolean,
/// and one boolean.
fn is_cut(world: &mut World, body: BodyId, foot: (FaceId, usize)) -> bool {
    let Some(kind) = kind_of(world, &[foot]) else {
        return false;
    };
    let (sheet, _) = disc_sheet(world, body, &[foot]);
    let solid = world.copy_body(body);
    leaves_nothing(world, sheet, solid, kind.misplaced()) == Some(true)
}

/// Whether the discs of the feet `a` and `b` of `body` lie apart: neither cuts through the other, so that each lies on
/// one side of the other, apart from points where they touch. Discs whose boxes do not meet lie apart; otherwise
/// decided by two booleans of the discs as sheets ([`disc_sheet`]): `a` lies on one side of `b` where nothing of it
/// lies in front of `b` (subtract) or nothing behind it (intersect). False where a boolean fails: that they lie apart is
/// not known.
///
/// # Preconditions
/// `a` and `b` run along different rings of edges ([`ring_of`]).
///
/// # Cost
/// A copy of the body per disc and the boxes of their faces; where the boxes meet a copy of each disc per boolean, and
/// two booleans.
fn discs_apart(world: &mut World, body: BodyId, a: (FaceId, usize), b: (FaceId, usize)) -> bool {
    let (sheet_a, caps_a) = disc_sheet(world, body, &[a]);
    let (sheet_b, caps_b) = disc_sheet(world, body, &[b]);
    let meet = world
        .face(caps_a[0])
        .space_box()
        .expanded(MAX_LOCAL_TOL)
        .intersects(&world.face(caps_b[0]).space_box());
    let apart = !meet || {
        let sides = [BoolOp::Subtract, BoolOp::Intersect].map(|op| {
            let (target, tool) = (world.copy_body(sheet_a), world.copy_body(sheet_b));
            leaves_nothing(world, target, tool, op)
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

/// Whether the boolean `op` of `target` with `tool` leaves nothing. Both bodies are used up, and whatever the boolean
/// leaves is removed. None where the boolean fails: whether anything is left is not known.
///
/// # Cost
/// One boolean.
fn leaves_nothing(world: &mut World, target: BodyId, tool: BodyId, op: BoolOp) -> Option<bool> {
    let (left, nothing) = match crate::boolean::boolean(world, target, &[tool], op) {
        Ok(done) => {
            let nothing = done.bodies.is_empty();
            (done.bodies, Some(nothing))
        }
        Err(_) => (Vec::new(), None),
    };
    for made in left.into_iter().chain([target, tool]) {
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
    leaves_nothing(world, copy, tool, kind.misplaced()) == Some(true)
}

/// The pieces of a solid of several shells: its outer shell as a solid, and every inner shell as the solid of the
/// cavity it bounds, turned around so that its normals point out of the cavity.
///
/// # Cost
/// A copy of the body per shell, of which the faces of the other shells are removed.
fn shell_pieces(world: &mut World, body: BodyId) -> (Piece, Vec<Piece>) {
    let shells: Vec<Vec<FaceId>> = world
        .body(body)
        .shells()
        .map(|shell| shell.faces().map(|f| f.id()).collect())
        .collect();
    let outer = world
        .body(body)
        .outer_shell()
        .map(|o| o.faces().map(|f| f.id()).collect::<Vec<_>>())
        .expect("a solid has an outer shell");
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
    let outer_piece = piece(world, &outer, false);
    let cavities = shells
        .iter()
        .filter(|faces| faces.first().is_some_and(|f| !outer.contains(f)))
        .map(|faces| piece(world, faces, true))
        .collect();
    (outer_piece, cavities)
}

/// See [`crate::OperationsWorld::offset_solid`].
pub(crate) fn offset_solid(
    world: &mut World,
    body: BodyId,
    image: impl Fn(FaceId) -> FaceImage,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> Result<Vec<BodyId>, SolidOffsetError> {
    assert!(
        world.body(body).kind() == BodyKind::Solid,
        "the image of a solid is taken of a solid"
    );
    let images: BTreeMap<FaceId, FaceImage> = world.body(body).faces().map(|f| (f.id(), image(f.id()))).collect();
    assert!(
        !images.values().all(FaceImage::is_identity),
        "a local operation moves a face of the solid: not every image is the identity"
    );
    regularized(world, body, &images, &name)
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

/// The regularized image of `body`, each face under its image in `images`: its skin, with the faces it brings side by
/// side on one surface merged ([`brought_together`]), or, wherever the skin fails, its pieces taken and combined
/// ([`decomposed`]). A piece every face of which keeps its place is its own result ([`unchanged`]). Empty where the
/// skin leaves nothing of it ([`skin::solid_skin`]).
///
/// # Errors
/// [`SolidOffsetError::Skin`] with the failure of the skin of `body` where it has no pieces or a piece fails in turn;
/// [`SolidOffsetError::Boolean`] where a boolean that combines the images of the pieces fails.
fn regularized(
    world: &mut World,
    body: BodyId,
    images: &BTreeMap<FaceId, FaceImage>,
    name: &dyn Fn(SkinCell<'_>) -> Name,
) -> Result<Vec<BodyId>, SolidOffsetError> {
    if images.values().all(FaceImage::is_identity) {
        return Ok(vec![unchanged(world, body, name)]);
    }
    let failure = match skin::solid_skin(world, body, |face| images[&face].clone(), name) {
        Ok(Some(skin)) => {
            let edges = brought_together(world, &skin, images);
            merge::merge_faces_along(world, &edges);
            return Ok(vec![skin.body]);
        }
        // Every face vanishes, or the image is turned inside out: nothing is left.
        Ok(None) => return Ok(Vec::new()),
        Err(error) => error,
    };
    decomposed(world, body, images, name)?.ok_or(SolidOffsetError::Skin(failure))
}

/// The image of `body` taken by its pieces: at its shells, the outer shell less the image of every cavity; or at its
/// features, B₀ ([`without_features`]) united with the image of every protrusion and less that of every depression,
/// each feature closed as [`feature_piece`] closes it. Each piece gets the images of the faces it comes from, along the
/// other normal where it is turned, and is taken by the same rule ([`regularized`]); a piece of which nothing is left
/// is left out of the union or the difference ([`combined`]). None where `body` has no pieces, or the image of a piece
/// fails with the failure of its skin: no piece helps, and the pieces made are removed.
///
/// # Errors
/// [`SolidOffsetError::Boolean`] where a boolean that combines the images of the pieces fails; the bodies made are
/// removed then.
///
/// # Cost
/// Per piece a copy of the body and the image of the piece; per feature its closure ([`feature_piece`]) and one
/// boolean that combines it.
fn decomposed(
    world: &mut World,
    body: BodyId,
    images: &BTreeMap<FaceId, FaceImage>,
    name: &dyn Fn(SkinCell<'_>) -> Name,
) -> Result<Option<Vec<BodyId>>, SolidOffsetError> {
    // A face of a piece takes the image of the face it comes from, along the other normal where it is turned.
    let moved = |piece: &Piece| -> BTreeMap<FaceId, FaceImage> {
        piece
            .sources
            .iter()
            .map(|(&new, &(old, flipped))| {
                let image = &images[&old];
                (new, if flipped { image.reversed() } else { image.clone() })
            })
            .collect()
    };
    // The image of a piece, which is removed; none where its skin fails and no piece of it helps.
    let image_of = |world: &mut World, piece: &Piece| -> Result<Option<Vec<BodyId>>, SolidOffsetError> {
        let offset = regularized(world, piece.body, &moved(piece), &|cell| name(piece.source_of(cell)));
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
        let (outer, cavities) = shell_pieces(world, body);
        let mut result = match image_of(world, &outer) {
            Ok(Some(result)) => result,
            failed => {
                remove_all(world, &cavities.iter().map(|c| c.body).collect::<Vec<_>>());
                return failed;
            }
        };
        for (k, cavity) in cavities.iter().enumerate() {
            let parts = match image_of(world, cavity) {
                Ok(Some(parts)) => parts,
                failed => {
                    remove_all(world, &cavities[k + 1..].iter().map(|c| c.body).collect::<Vec<_>>());
                    remove_all(world, &result);
                    return failed;
                }
            };
            result = match combined(world, result, parts, BoolOp::Subtract) {
                Ok(result) => result,
                Err(error) => {
                    remove_all(world, &cavities[k + 1..].iter().map(|c| c.body).collect::<Vec<_>>());
                    return Err(error);
                }
            };
        }
        return Ok(Some(result));
    }
    let mut found = features(world, body);
    if found.is_empty() {
        return Ok(None);
    }
    // Protrusions first: the images of B₀ and of a protrusion meet only where the protrusion stands on B₀.
    found.sort_by_key(|(feature, _)| feature.kind != FeatureKind::Protrusion);
    let taken: Vec<Feature> = found.iter().map(|(feature, _)| feature.clone()).collect();
    let pieces: Vec<BodyId> = found.iter().map(|(_, piece)| piece.body).collect();
    let base = without_features(world, body, &taken);
    let mut result = match image_of(world, &base) {
        Ok(Some(result)) => result,
        failed => {
            remove_all(world, &pieces);
            return failed;
        }
    };
    for (k, (feature, piece)) in found.iter().enumerate() {
        let parts = match image_of(world, piece) {
            Ok(Some(parts)) => parts,
            failed => {
                remove_all(world, &pieces[k + 1..]);
                remove_all(world, &result);
                return failed;
            }
        };
        let op = match feature.kind {
            FeatureKind::Protrusion => BoolOp::Unite,
            FeatureKind::Depression => BoolOp::Subtract,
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
    world.body_mut(copy.body).set_name(name(SkinCell::Body));
    for &(old, new) in &copy.faces {
        let renamed = name(SkinCell::Face(old, world.face(new).name()));
        world.face_mut(new).set_name(renamed);
    }
    let edges: Vec<EdgeId> = world.body(copy.body).edges().map(|e| e.id()).collect();
    for edge in edges {
        world.edge_mut(edge).clear_name();
    }
    let vertices: Vec<VertexId> = world.body(copy.body).vertices().map(|v| v.id()).collect();
    for vertex in vertices {
        world.vertex_mut(vertex).clear_name();
    }
    copy.body
}

/// The bodies `target` combined with `parts` by `op`, a union or a difference, with the faces the boolean leaves side
/// by side on one surface merged; all bodies given are used up. An empty side is left out: no parts leave `target` as
/// it is, and of no target the union is `parts`, the difference nothing.
///
/// # Errors
/// [`SolidOffsetError::Boolean`] where a boolean fails; the bodies are removed then.
fn combined(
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
    use pm_geometry::Surface;
    use pm_numerics::Vec3;
    use pm_topology::World;

    use super::*;
    use crate::blend_tests::ball_and_column;
    use crate::boolean_tests::ball;
    use crate::local_face_tests::{dimpled_block, dome_on_plate, half_ball};
    use crate::prelude::*;

    /// The radius of the ball of [`ball_and_column`].
    const BALL_RADIUS: f64 = 30.0;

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
        let found = features(&mut world, body);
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
        let base = without_features(&mut world, body, std::slice::from_ref(feature));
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
            let found = features(&mut world, body);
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
        let found = features(&mut world, united);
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
            assert_eq!(is_cut(&mut world, body, (sphere, 0)), on_sphere, "{thickness}");
            let top = world
                .body(body)
                .faces()
                .find(|f| f.loops().count() == 2)
                .expect("the top")
                .id();
            let around = world.face(top).disc_loops();
            assert_eq!(around.len(), 1);
            assert!(is_cut(&mut world, body, (top, around[0])), "{thickness}");
        }
        // The dimple: the disc of its sphere, the upper half of the sphere, lies above the block, outside it, at convex
        // edges.
        let mut world = World::new();
        let body = dimpled_block(&mut world, false);
        let sphere = sphere_of(&world, body);
        assert!(is_cut(&mut world, body, (sphere, 0)));
    }

    #[test]
    fn a_half_ball_has_no_features_because_its_one_piece_would_be_no_smaller() {
        // The disc of the sphere, the lower half of it, lies outside the half ball at convex edges: a cut, beyond which
        // the flat face is a depression. Its piece, the lower half ball, has as many faces as the half ball: taking it
        // would not end, so the half ball has no features.
        let mut world = World::new();
        let half = half_ball(&mut world, Vec3::ZERO, 10.0);
        let sphere = sphere_of(&world, half);
        assert!(is_cut(&mut world, half, (sphere, 0)));
        let bodies = world.bodies().iter().count();
        assert!(features(&mut world, half).is_empty());
        assert_eq!(world.bodies().iter().count(), bodies, "every copy removed");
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
            let found = features(&mut world, body);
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
        let found = features(&mut world, body);
        let [(feature, piece)] = found.as_slice() else {
            panic!("one feature, got {}", found.len());
        };
        assert_eq!(feature.kind, FeatureKind::Protrusion);
        assert_eq!(feature.faces.len(), 5);
        assert!((volume(&world, piece.body) - 1000.0).abs() < 1e-6 * 1000.0);
        let base = without_features(&mut world, body, std::slice::from_ref(feature));
        assert!((volume(&world, base.body) - 20000.0).abs() < 1e-6 * 20000.0);
        let inner = features(&mut world, base.body);
        let [(lower_boss, lower_piece)] = inner.as_slice() else {
            panic!("one feature of B₀, got {}", inner.len());
        };
        assert_eq!(lower_boss.faces.len(), 5);
        assert!((volume(&world, lower_piece.body) - 4000.0).abs() < 1e-6 * 4000.0);
    }
}
