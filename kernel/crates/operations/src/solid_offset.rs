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
//!    A foot is a loop of a face that bounds a disc of its surface on the side away from the face
//!    ([`OrientedFaceRef::disc_loops`]). B₀ is B without the features, every face with a foot grown over its disc. A
//!    feature is closed by its own faces where they close it within the solid ([`closed_by_own_faces`]): the column
//!    standing in a ball is the whole column. Otherwise it is closed by caps on the surfaces of its feet, which lie in
//!    both B₀ and M and move like the faces they lie on, so that they cancel. A solid of several shells is decomposed
//!    at its shells first, the outer shell then at its features.
//!
//! 3. Where the solid has no pieces, or a piece fails in turn, it fails with the failure of its own skin, which names
//!    what the caller sees.
//!
//! The pieces are temporary bodies of the world, removed once their offsets exist; the offset may be empty (a ring
//! thinner than twice the distance) or fall into several solids.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_naming::Name;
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

/// A feature of a solid standing on its feet ([`features`]).
///
/// Invariant: `faces` and the faces of `feet` are disjoint faces of one solid; every edge of a face of `faces` lies
/// between two faces of `faces` or on a loop of `feet`; each foot is a loop of its face that bounds a disc of the
/// surface of the face on the side away from it ([`OrientedFaceRef::disc_loops`]). Established by [`features`].
#[derive(Clone, Debug, PartialEq, Eq)]
struct Feature {
    /// The faces beyond the feet, ascending.
    faces: Vec<FaceId>,
    /// The feet: a face of the solid and the place of one of its loops among its stored loops.
    feet: Vec<(FaceId, usize)>,
    kind: FeatureKind,
}

impl Feature {
    /// Whether this feature and `other` are each a feature of the other: every foot of each lies on a face of the
    /// other (two balls united, each sphere beyond the one loop of the other). They are one decomposition, of which
    /// either is the feature and the other the rest of the solid.
    fn is_mutual(&self, other: &Feature) -> bool {
        let stands_on = |feature: &Feature, on: &Feature| {
            feature
                .feet
                .iter()
                .all(|(face, _)| on.faces.binary_search(face).is_ok())
        };
        stands_on(self, other) && stands_on(other, self)
    }
}

/// The features of `body` standing on its feet. A foot is a loop of a face that bounds a disc of the surface of the
/// face on the side away from it ([`OrientedFaceRef::disc_loops`]): once the loop is gone, the face covers the disc.
/// The faces beyond a foot, the faces across it and those collected from them across their edges up to faces they
/// reach only at feet (the other end of a through hole), are a feature, if they reach the face again only at feet. Its
/// kind follows from the edges of its feet: all convex a depression, all concave a protrusion; a feature with a smooth
/// edge at a foot, or with both, is none. Each feature once, in the order of the face and the loop it is first found
/// at; of two that are each a feature of the other ([`Feature::is_mutual`]) the one found first.
///
/// # Cost
/// Per face the loops that bound discs, with the sign of the area of every loop that does not wind; per foot a walk
/// over the faces of its feature and the convexity of every edge of the feet at one place.
fn features(world: &World, body: BodyId) -> Vec<Feature> {
    let discs: BTreeMap<FaceId, Vec<usize>> = world.body(body).faces().map(|f| (f.id(), f.disc_loops())).collect();
    let is_foot = |face: FaceId, index: usize| discs[&face].contains(&index);
    let mut found: Vec<Feature> = Vec::new();
    for face in world.body(body).faces() {
        let loops: Vec<_> = face.loops().collect();
        for (index, start) in loops.iter().enumerate() {
            if !is_foot(face.id(), index) || found.iter().any(|f| f.feet.contains(&(face.id(), index))) {
                continue;
            }
            let mut feet = vec![(face.id(), index)];
            let mut faces: BTreeSet<FaceId> = BTreeSet::new();
            let mut queue: Vec<FaceId> = Vec::new();
            let mut proper = true;
            // The faces across the lanes of a loop: each joins the feature, or is a foot where its lane lies on a
            // foot of it. Across the foot the feature starts at, every face is beyond it and joins the feature, also
            // at a foot of its own (two balls united, each across the one loop of the other).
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
                        } else if beyond.id() == face.id() || feet.iter().any(|(f, _)| *f == beyond.id()) {
                            // The feature reaches a face of its feet at another loop: it is part of the rest.
                            return false;
                        } else if faces.insert(beyond.id()) {
                            queue.push(beyond.id());
                        }
                    }
                }
                true
            };
            proper &= across(start.lanes().collect(), true, &mut faces, &mut feet, &mut queue);
            while let Some(next) = queue.pop() {
                if !proper {
                    break;
                }
                proper &= across(
                    world.face(next).lanes().collect(),
                    false,
                    &mut faces,
                    &mut feet,
                    &mut queue,
                );
            }
            if !proper || faces.is_empty() {
                continue;
            }
            let Some(kind) = kind_of(world, &feet) else {
                continue;
            };
            let feature = Feature {
                faces: faces.into_iter().collect(),
                feet,
                kind,
            };
            if found.iter().any(|f| f.faces == feature.faces || f.is_mutual(&feature)) {
                continue;
            }
            found.push(feature);
        }
    }
    found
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

/// The solid of `feature` of `body`: a copy of its faces, closed by a cap on the surface of every foot (the face of
/// the foot turned around, bounded by the loop of the foot alone), and turned around for a depression, so that its
/// normals point out of the space the feature is.
///
/// # Cost
/// A copy of the body, of which all faces but those of the feature and the caps are removed.
fn feature_solid(world: &mut World, body: BodyId, feature: &Feature) -> Piece {
    let copy = world.copy_body_mapped(body);
    let turned = feature.kind == FeatureKind::Depression;
    let mut sources = BTreeMap::new();
    let mut caps = BTreeSet::new();
    for &(face, index) in &feature.feet {
        let new = copy
            .faces
            .iter()
            .find(|(old, _)| *old == face)
            .expect("the copy has every face")
            .1;
        let old = world.face(new);
        let (shell, surface, facing, name) = (
            old.shell().id(),
            old.surface().clone(),
            old.facing(),
            old.name().clone(),
        );
        let foot = LoopSpec {
            lanes: old
                .loops()
                .nth(index)
                .expect("a foot is a loop of its face")
                .lanes()
                .map(|lane| lane.spec())
                .collect(),
        };
        world.strip_face(new);
        let cap = world.add_face(shell, surface, facing.reversed(), name, None, vec![foot]);
        // The cap faces against its face; a depression turns it back.
        sources.insert(cap, (face, !turned));
        caps.insert(cap);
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
    let op = match kind {
        FeatureKind::Protrusion => BoolOp::Subtract,
        FeatureKind::Depression => BoolOp::Intersect,
    };
    let (left, nothing) = match crate::boolean::boolean(world, copy, &[tool], op) {
        Ok(done) => {
            let nothing = done.bodies.is_empty();
            (done.bodies, nothing)
        }
        Err(_) => (Vec::new(), false),
    };
    for made in left.into_iter().chain([copy, tool]) {
        if world.bodies().try_get(made).is_some() {
            world.remove_body(made);
        }
    }
    nothing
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
/// ([`decomposed`]). A piece every face of which keeps its place is its own result ([`unchanged`]).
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
        Ok(skin) => {
            let edges = brought_together(world, &skin, images);
            merge::merge_faces_along(world, &edges);
            return Ok(vec![skin.body]);
        }
        Err(error) => error,
    };
    decomposed(world, body, images, name)?.ok_or(SolidOffsetError::Skin(failure))
}

/// The image of `body` taken by its pieces: at its shells, the outer shell less the image of every cavity; or at its
/// features, B₀ ([`without_features`]) united with the image of every protrusion and less that of every depression,
/// each feature closed as [`feature_piece`] closes it. Each piece gets the images of the faces it comes from, along the
/// other normal where it is turned, and is taken by the same rule ([`regularized`]). None where `body` has no pieces,
/// or the image of a piece fails with the failure of its skin: no piece helps, and the pieces made are removed.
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
    let features = features(world, body);
    if features.is_empty() {
        return Ok(None);
    }
    let base = without_features(world, body, &features);
    let Some(mut result) = image_of(world, &base)? else {
        return Ok(None);
    };
    // Protrusions first: the images of B₀ and of a protrusion meet only where the protrusion stands on B₀.
    let mut order: Vec<&Feature> = features.iter().filter(|f| f.kind == FeatureKind::Protrusion).collect();
    order.extend(features.iter().filter(|f| f.kind == FeatureKind::Depression));
    for feature in order {
        let piece = feature_piece(world, body, feature);
        let parts = match image_of(world, &piece) {
            Ok(Some(parts)) => parts,
            failed => {
                remove_all(world, &result);
                return failed;
            }
        };
        let op = match feature.kind {
            FeatureKind::Protrusion => BoolOp::Unite,
            FeatureKind::Depression => BoolOp::Subtract,
        };
        result = combined(world, result, parts, op)?;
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
/// by side on one surface merged; all bodies given are used up.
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
        let found = features(&world, body);
        let [feature] = found.as_slice() else {
            panic!("one feature, got {found:?}");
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
        // Without the column the sphere covers the disc of its foot: the whole ball, against its area 4πr².
        let base = without_features(&mut world, body, &found);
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
            let plate = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, thickness));
            let whole = ball(&mut world, 2, Vec3::new(20.0, 20.0, thickness), 10.0);
            let below = crate::boolean_tests::block(
                &mut world,
                3,
                Vec3::new(0.0, 0.0, thickness - 20.0),
                Vec3::new(40.0, 40.0, thickness),
            );
            let dome = world
                .boolean(whole, &[below], BoolOp::Subtract)
                .expect("a half ball")
                .bodies[0];
            let body = world
                .boolean(plate, &[dome], BoolOp::Unite)
                .expect("the dome on the plate")
                .bodies[0];
            let found = features(&world, body);
            let [feature] = found.as_slice() else {
                panic!("one feature, got {found:?}");
            };
            assert_eq!(feature.kind, FeatureKind::Protrusion);
            assert_eq!(feature.faces.len(), 1, "the dome");
            let piece = feature_piece(&mut world, body, feature);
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
        let found = features(&world, united);
        let [feature] = found.as_slice() else {
            panic!("one feature, got {found:?}");
        };
        assert_eq!(feature.kind, FeatureKind::Protrusion);
        assert_eq!(feature.faces.len(), 1);
        assert_eq!(feature.feet.len(), 1);
        assert_ne!(feature.faces[0], feature.feet[0].0);
    }
}
