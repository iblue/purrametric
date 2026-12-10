//! The offset of a solid ([`crate::OperationsWorld::offset_solid`]): the regularized raw offset, the points that the
//! raw offset of the solid winds around at least once. The raw offset is the image of the boundary, every face on the
//! offset of its surface ([`crate::skin`]); it may run into itself, and then winds twice around what both parts hold.
//! Only valid solids are built, and the offset follows from them by the boolean, because winding numbers add:
//!
//! 1. Where the raw offset keeps the topology of the solid and runs into nothing, it bounds the offset: the skin of
//!    the solid.
//! 2. Where it runs into itself ([`SkinError::LoopsPass`], [`SkinError::Crosses`]), the solid B is decomposed into
//!    pieces whose boundaries add up to that of B, so that their raw offsets add up to that of B, and so do the
//!    winding numbers. Each piece is offset by the same rule, and the offsets are combined:
//!
//! | Decomposition | Piece M | B | Offset |
//! |---|---|---|---|
//! | at its shells | a cavity, the inner shell turned around | B₀ − M, B₀ the outer shell | O(B₀) − O(M) |
//! | at a feature at inner loops ([`features`]), all edges at its feet convex | a depression: a hole, a pocket, a slot | B₀ − M | O(B₀) − O(M) |
//! | the same, all edges at its feet concave | a protrusion: a boss, a rib inside a face | B₀ ∪ M | O(B₀) ∪ O(M) |
//!
//!    B₀ is B without the pieces; a feature is closed by caps on the surfaces of its feet, which lie in both B₀ and
//!    M and move like the faces they lie on, so that they cancel. A solid of several shells is decomposed at its
//!    shells first, the outer shell then at its features.
//!
//! 3. Everything else fails with the error of the skin.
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
use crate::skin::{self, FaceImage, SkinCell, SkinError};

/// Why a solid has no offset.
#[derive(Clone, Debug, PartialEq)]
pub enum SolidOffsetError {
    /// The skin of the solid or of a piece of it fails, and no decomposition helps.
    Skin(SkinError),
    /// The boolean that combines the offsets of the pieces fails.
    Boolean(BooleanError),
}

/// The kind of a feature at inner loops, by the edges at its feet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FeatureKind {
    /// All edges at the feet are convex: the feature is a space the solid wraps, B = B₀ − M.
    Depression,
    /// All edges at the feet are concave: the feature stands on the solid, B = B₀ ∪ M.
    Protrusion,
}

/// A feature at inner loops ([`features`]).
///
/// Invariant: `faces` and the faces of `feet` are disjoint faces of one solid; every edge of a face of `faces` lies
/// between two faces of `faces` or on a loop of `feet`; each foot is a loop of its face other than its outer loop.
/// Established by [`features`].
#[derive(Clone, Debug, PartialEq, Eq)]
struct Feature {
    /// The faces beyond the feet, ascending.
    faces: Vec<FaceId>,
    /// The feet: a face of the solid and the place of one of its inner loops among its stored loops.
    feet: Vec<(FaceId, usize)>,
    kind: FeatureKind,
}

/// The features of `body` at inner loops. A loop of a face that is not its outer loop
/// ([`OrientedFaceRef::outer_loop`]) bounds a disc on the surface of the face beside it; the faces beyond it,
/// collected across their edges up to faces they reach only at loops of that kind (the other end of a through hole),
/// are a feature, if they reach the face again only at such loops. Its kind follows from the edges of its feet: all
/// convex a depression, all concave a protrusion; a feature with a smooth edge at a foot, or with both, is none.
/// Each feature once, in the order of the face and the loop it is first found at.
///
/// # Cost
/// Per inner loop a walk over the faces of its feature, with the outer loop of every face reached and the convexity
/// of every edge of the feet at one place.
fn features(world: &World, body: BodyId) -> Vec<Feature> {
    let outer: BTreeMap<FaceId, Option<usize>> = world.body(body).faces().map(|f| (f.id(), f.outer_loop())).collect();
    let is_foot = |face: FaceId, index: usize| is_inner_loop(outer[&face], index);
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
            // The faces across the lanes of a loop: each joins the feature, or is a foot where its lane lies on an
            // inner loop of it.
            let across = |lanes: Vec<pm_topology::LaneRef<'_>>,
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
                        if is_foot(beyond.id(), at) {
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
            proper &= across(start.lanes().collect(), &mut faces, &mut feet, &mut queue);
            while let Some(next) = queue.pop() {
                if !proper {
                    break;
                }
                proper &= across(world.face(next).lanes().collect(), &mut faces, &mut feet, &mut queue);
            }
            if !proper || faces.is_empty() {
                continue;
            }
            let Some(kind) = kind_of(world, &feet) else {
                continue;
            };
            let faces: Vec<FaceId> = faces.into_iter().collect();
            if found.iter().any(|f| f.faces == faces) {
                continue;
            }
            found.push(Feature { faces, feet, kind });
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
/// faces of a copy of the solid and rebuilds faces on the edges they had, and makes no edge. Established by the
/// functions that take pieces.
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

/// Whether the loop at the place `index` among the loops of a face is an inner loop, with `outer` the outer loop of
/// the face ([`OrientedFaceRef::outer_loop`]): the face has one, and it is another. Such a loop bounds a disc on the
/// surface of the face beside the face, which the face covers once the loop is gone.
pub(crate) fn is_inner_loop(outer: Option<usize>, index: usize) -> bool {
    outer.is_some_and(|outer| outer != index)
}

/// The feet of `faces` as a feature at inner loops: the loops of the other faces of the body that `faces` border,
/// each an inner loop of its face ([`is_inner_loop`]) every lane of which borders a face of `faces`; each foot as its
/// face and the place of the loop among its loops, in the order the faces of `faces` and their lanes reach them.
/// None where `faces` is empty, or a face of it borders another face on a loop that is no such foot, or has an edge
/// with no face beyond it: then `faces` are no feature at inner loops.
///
/// # Preconditions
/// `faces` are faces of one body.
///
/// # Cost
/// O(lanes of `faces` and of their feet), and per face beyond them its outer loop.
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
                if !all_border || !is_inner_loop(beyond.outer_loop(), at) {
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

/// Closes the feet `feet` over the faces `faces` of a feature at inner loops in place, on the images of the faces of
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
/// side on one surface merged ([`brought_together`]), or its pieces taken and combined (see the module). A piece every
/// face of which keeps its place is its own result ([`unchanged`]).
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
        Err(error @ (SkinError::LoopsPass(_) | SkinError::Crosses(..))) => error,
        Err(error) => return Err(SolidOffsetError::Skin(error)),
    };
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
    if world.body(body).shells().count() > 1 {
        let (outer, cavities) = shell_pieces(world, body);
        let offset = regularized(world, outer.body, &moved(&outer), &|cell| name(outer.source_of(cell)));
        world.remove_body(outer.body);
        let mut result = match offset {
            Ok(result) => result,
            Err(error) => {
                for cavity in &cavities {
                    world.remove_body(cavity.body);
                }
                return Err(error);
            }
        };
        for (k, cavity) in cavities.iter().enumerate() {
            let offset = regularized(world, cavity.body, &moved(cavity), &|cell| name(cavity.source_of(cell)));
            world.remove_body(cavity.body);
            let parts = match offset {
                Ok(parts) => parts,
                Err(error) => {
                    for later in &cavities[k + 1..] {
                        world.remove_body(later.body);
                    }
                    for &b in &result {
                        world.remove_body(b);
                    }
                    return Err(error);
                }
            };
            result = combined(world, result, parts, BoolOp::Subtract)?;
        }
        return Ok(result);
    }
    let features = features(world, body);
    if features.is_empty() {
        return Err(SolidOffsetError::Skin(failure));
    }
    let base = without_features(world, body, &features);
    let offset = regularized(world, base.body, &moved(&base), &|cell| name(base.source_of(cell)));
    world.remove_body(base.body);
    let mut result = offset?;
    // Protrusions first: the offsets of B₀ and of a protrusion meet only at the cap they share.
    let mut order: Vec<&Feature> = features.iter().filter(|f| f.kind == FeatureKind::Protrusion).collect();
    order.extend(features.iter().filter(|f| f.kind == FeatureKind::Depression));
    for feature in order {
        let piece = feature_solid(world, body, feature);
        let offset = regularized(world, piece.body, &moved(&piece), &|cell| name(piece.source_of(cell)));
        world.remove_body(piece.body);
        let parts = match offset {
            Ok(parts) => parts,
            Err(error) => {
                for &b in &result {
                    world.remove_body(b);
                }
                return Err(error);
            }
        };
        let op = match feature.kind {
            FeatureKind::Protrusion => BoolOp::Unite,
            FeatureKind::Depression => BoolOp::Subtract,
        };
        result = combined(world, result, parts, op)?;
    }
    Ok(result)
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
