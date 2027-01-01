//! The regularized offset of a solid by the arrangement of its raw images ([`arranged`]): where the skin of the solid
//! ([`super::solid_skin`]) does not hold, since the offset does not keep the topology of the solid.
//!
//! 1. **The raw offset** ([`raw`]): the images of the faces, each so large that together they hold all of the boundary
//!    of what the offset leaves, whatever crosses whatever.
//! 2. **The arrangement** ([`crate::arrangement`]): the raw faces divided where they meet.
//! 3. **The choice** ([`side_of`]): a piece stays where the result lies on one side of it and nothing of the result on
//!    the other. That is asked of the wall the images sweep as a set of points ([`Wall`]), one point of the piece for
//!    all of it: a piece is cut wherever another image meets it, so the answer is the same all over it. Where the
//!    result lies before the piece, on the side its normals point to, it stays turned round.
//! 4. **The solids** ([`closed`]): the pieces that stay are joined along the cuts and are the boundary of what the
//!    offset leaves, one solid per part of it.
//! 5. **The proof** ([`refuted_by`]): the answer is the same all over a piece only as long as the result ends at raw
//!    images alone. So the wall is asked again at places all over what can bound the result, as of solids that were
//!    built in another way. Solids that are not what it leaves there are refused.
//!
//! Nothing is chosen at an edge or a vertex, and nothing depends on how the raw images lie to each other: which faces
//! vanish, where edges move onto other faces and where vertices split follows from the third step alone. What is not
//! told, or not closed, is refused: the raw offset did not reach as far as the result, or two bounds lie on each other
//! within their tolerances.

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::Orientation;
use pm_naming::Name;
use pm_numerics::{Vec2, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, EdgeId, EdgeRef, FaceId, FaceRef, VertexId, World};
use std::collections::{BTreeMap, BTreeSet};

use super::moved::Moved;
use super::proof::{Refuted, refuted_by};
use super::wall::{CLEAR, Wall};
use super::{FaceImage, SkinCell, SkinFace};
use crate::arrangement::join::{join, remove_slits, seal_tolerances, separate_fans};
use crate::arrangement::stamp::{EdgePair, Stamped, Stamping};
use crate::arrangement::table::{CoincidentFaces, Neighbours, Table};
use crate::arrangement::{ArrangementError, Imprint, ParticipantSpec, Participants};
use crate::boolean::carries;
use crate::merge;
use raw::Raw;

mod raw;
#[cfg(test)]
mod tests;

/// Why the raw images of a solid give no offset of it.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Unarranged {
    /// The images do not all go along the normals to one side of the solid, so that they sweep no wall over it.
    NotAWall,
    /// The face has no image over all that is asked of it: its surface has no offset there, or the images of the faces
    /// that hang together with it do not close to a sheet.
    NoImage(FaceId),
    /// The patch of the face does not run on as far as its images meet those beside them.
    EndsBefore(FaceId),
    /// The raw images are not divided or not joined.
    Arrangement(ArrangementError),
    /// Of a piece of the image it is not told whether it bounds the result.
    Untold(SkinFace),
    /// The pieces that stay leave the boundary open beside this one: a raw image does not reach as far as the result.
    Open(SkinFace),
    /// The pieces that stay close, but bound no solid at this one: a face that is not valid
    /// ([`AnalysisWorld::check_faces`]), loops that bound no region, a shell that lies in none or encloses nothing, or
    /// faces that cut each other.
    Unsound(SkinFace),
    /// The solids the pieces close are not what the wall leaves: it ends somewhere at no raw image.
    Refuted(Refuted),
}

impl From<ArrangementError> for Unarranged {
    fn from(error: ArrangementError) -> Unarranged {
        Unarranged::Arrangement(error)
    }
}

/// What the solid `body` becomes where every face goes to its image in `images`: the solids between the images and the
/// faces that stay, by the regularized offset (see the module). Empty where nothing is left. The names of the bodies
/// and of their faces are those `name` gives them; pieces of one image share its name. `body` stays as it is.
///
/// # Preconditions
/// `body` is a solid, and `images` holds an image of each of its faces.
///
/// # Errors
/// [`Unarranged`]; the world is unchanged then.
///
/// # Cost
/// That of the raw offset ([`Raw::of`]), an arrangement of its faces, per piece a few points asked of the wall
/// ([`Wall::holds`]), those of the proof ([`refuted_by`]), and the check of the new solids, of each face
/// ([`AnalysisWorld::check_faces`]) and for faces that cut each other. A copy of the world.
pub(crate) fn arranged(
    world: &mut World,
    body: BodyId,
    images: &BTreeMap<FaceId, FaceImage>,
    name: &dyn Fn(SkinCell<'_>) -> Name,
) -> Result<Vec<BodyId>, Unarranged> {
    let moved = Moved::of(world, body, images).ok_or(Unarranged::NotAWall)?;
    let mut work = world.clone();
    let raw = Raw::of(&mut work, &moved, name)?;
    let home = work.add_body(BodyKind::Solid, name(SkinCell::Body));
    let wall = Wall::of(world, body, &moved);
    let kept = resolved(&mut work, world, &moved, &raw, &wall, home)?;
    let solids = closed(&mut work, home, &kept)?;
    if let Some(place) = refuted_by(&wall, &work, &solids) {
        return Err(Unarranged::Refuted(place));
    }
    for patch in &raw.patches {
        work.remove_body(patch.body);
    }
    debug_assert!(
        work.check_topology(CheckScope::Operation).is_empty(),
        "the solids of an arrangement hold as a topology"
    );
    *world = work;
    Ok(solids)
}

/// Divides the raw faces of `raw` where they meet, removes the pieces that do not bound the result, and joins the
/// others along the cuts, in two shells of `home`, a body without any: those that stay as they are, and those turned
/// round ([`Side`]). The pieces left with what each is of. `solid`: the world of the solid, whose faces are `moved`.
///
/// # Errors
/// [`Unarranged::Arrangement`], [`Unarranged::Untold`].
fn resolved(
    world: &mut World,
    solid: &World,
    moved: &Moved,
    raw: &Raw,
    wall: &Wall<'_>,
    home: BodyId,
) -> Result<BTreeMap<FaceId, SkinFace>, Unarranged> {
    let (coincident, stamped) = match raw.patches.as_slice() {
        [] => return Ok(BTreeMap::new()),
        // Nothing meets anything beside its common edges: every raw face is one piece.
        [alone] if alone.embedded => (Vec::new(), None),
        patches => {
            let specs = patches
                .iter()
                .map(|patch| ParticipantSpec {
                    faces: patch.faces.clone(),
                    imprint: Imprint::Faces,
                    embedded: patch.embedded,
                })
                .collect();
            let participants = Participants::new(world, specs);
            let table = Table::build(world, &participants, Neighbours::Intersected)?;
            let stamped = Stamping::plan(world, &participants, &table)?.imprint(world)?;
            (table.coincident, Some(stamped))
        }
    };
    let pieces: Vec<(FaceId, FaceId)> = match &stamped {
        Some(stamped) => stamped.root.iter().map(|(&piece, &root)| (piece, root)).collect(),
        None => raw.origin.keys().map(|&face| (face, face)).collect(),
    };
    let [shell, turned] = [world.add_shell(home), world.add_shell(home)];
    let mut gone = Vec::new();
    for &(piece, root) in &pieces {
        let of = raw.origin[&root];
        let Some((at, side)) = side_of(wall, world.face(piece)) else {
            return Err(Unarranged::Untold(of));
        };
        match side {
            Side::Neither => gone.push(piece),
            Side::Behind | Side::Before if is_doubled(world, raw, &pieces, &coincident, root, (at, side)) => {
                gone.push(piece);
            }
            Side::Behind => world.move_face(piece, shell),
            Side::Before => world.move_face(piece, turned),
        }
    }
    for piece in gone {
        world.remove_face(piece);
    }
    world.reverse_shell(turned);
    if let Some(mut stamped) = stamped {
        let halves = halves_of_slits(world, home, &stamped);
        stamped.pairs.extend(halves);
        joined(world, solid, moved, raw, &stamped)?;
    }
    let left = pieces
        .into_iter()
        .filter(|&(piece, _)| world.faces().try_get(piece).is_some());
    Ok(left.map(|(piece, root)| (piece, raw.origin[&root])).collect())
}

/// On which side of a piece of the raw offset the result lies, of which there is nothing on the other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Side {
    /// On the side its normals point away from: the piece bounds the result as the image of its face does.
    Behind,
    /// On the side its normals point to: the piece bounds the result turned round. So does the image of the top of a
    /// plate under what reaches over the side of the plate: the image of a bar that stands on it near that side.
    Before,
    /// The result lies on both sides or on neither: the piece does not bound it.
    Neither,
}

/// On which side of `piece`, a piece of the raw offset, the result lies, with the point of the piece at which that is
/// told; none where it is told at no point. Where the wall tells at every point no more than that the piece does not
/// bound the result as it is, the piece counts as one that does not bound it: were it one that does so turned round,
/// the pieces beside it would be left open there.
///
/// # Cost
/// Per point of the piece asked two questions of the wall; most pieces are told at the first.
fn side_of(wall: &Wall<'_>, piece: FaceRef<'_>) -> Option<(Vec3, Side)> {
    let mut half_told = None;
    for uv in piece.inner_points() {
        let at = piece.point(uv);
        let side = match beside(wall, piece, uv) {
            [Some(true), Some(false)] => Side::Behind,
            [Some(false), Some(true)] => Side::Before,
            [Some(_), Some(_)] => Side::Neither,
            [Some(false), None] | [None, Some(true)] => {
                half_told.get_or_insert((at, Side::Neither));
                continue;
            }
            [None, _] | [_, None] => continue,
        };
        return Some((at, side));
    }
    half_told
}

/// Whether the result holds what lies behind and what lies before `piece` at its place `uv`; none where the wall does
/// not tell.
fn beside(wall: &Wall<'_>, piece: FaceRef<'_>, uv: Vec2) -> [Option<bool>; 2] {
    let at = piece.point(uv);
    let out = piece.normal(uv) * CLEAR;
    [wall.holds(at - out), wall.holds(at + out)]
}

/// Whether another raw face lies on that of `root` at the point and bounds the result there in the place of its piece,
/// on whose side `side` the result lies: of two pieces that bound the result at one place one is enough. That is the
/// one that stays as it is before the one turned round, and of two that face the same side that of the smaller origin.
///
/// # Cost
/// Per raw face on the one of `root` a projection onto each of its pieces.
fn is_doubled(
    world: &World,
    raw: &Raw,
    pieces: &[(FaceId, FaceId)],
    coincident: &[CoincidentFaces],
    root: FaceId,
    (at, side): (Vec3, Side),
) -> bool {
    coincident
        .iter()
        .filter(|pair| pair.faces.contains(&root))
        .map(|pair| (pair.faces[usize::from(pair.faces[0] == root)], pair.orientation))
        .filter(|(other, orientation)| match orientation {
            Orientation::Same => raw.origin[other] < raw.origin[&root],
            Orientation::Opposite => side == Side::Before,
        })
        .any(|(other, _)| {
            pieces
                .iter()
                .any(|&(piece, of)| of == other && carries(world.face(piece), at))
        })
}

/// The two halves of every slit among the pieces left in `home`, as counterparts to join. Where a raw face runs on
/// around a vertex of the solid, it has a slit there along an edge that runs on into it, each of whose sides lies on an
/// edge of its own ([`raw`]). Joined, the pieces on both sides hang together along a slit, which goes with the others;
/// where the face stays on one side alone, it is joined to the face across the edge that runs on.
///
/// # Cost
/// Per edge with one lane left a lookup by its ends, and a comparison with those between the same ends.
fn halves_of_slits(world: &World, home: BodyId, stamped: &Stamped) -> Vec<EdgePair> {
    let cut: BTreeSet<EdgeId> = stamped.pairs.iter().flat_map(|pair| pair.edges).collect();
    let mut halves = Vec::new();
    let mut open: BTreeMap<[VertexId; 2], Vec<EdgeRef<'_>>> = BTreeMap::new();
    for edge in world.body(home).edges() {
        let (Some(start), Some(end)) = (edge.start(), edge.end()) else {
            continue;
        };
        if edge.lanes().count() != 1 || cut.contains(&edge.id()) {
            continue;
        }
        let beside = open.entry([start.id(), end.id()]).or_default();
        let Some(other) = beside.iter().position(|other| other.is_same_edge_as(edge)) else {
            beside.push(edge);
            continue;
        };
        let other = beside.swap_remove(other);
        halves.push(EdgePair {
            edges: [other.id(), edge.id()],
            opposite: false,
            pcurves: Vec::new(),
            tangential: other.is_smooth() || edge.is_smooth(),
            deviation: 0.0,
        });
    }
    halves
}

/// Joins the pieces left along the cuts, and makes one face of those that lie side by side on one surface where the
/// solid did not have them so: of two pieces of one raw face, and of two images the offset brings together.
///
/// # Errors
/// [`ArrangementError::NotManifold`], [`ArrangementError::ToleranceExceeded`].
fn joined(
    world: &mut World,
    solid: &World,
    moved: &Moved,
    raw: &Raw,
    stamped: &Stamped,
) -> Result<(), ArrangementError> {
    let joined = join(world, stamped);
    let fans = separate_fans(world, &joined.at)?;
    remove_slits(world, stamped);
    let mut edges: BTreeSet<EdgeId> = stamped.touched(world).into_iter().collect();
    edges.extend(joined.anew);
    edges.extend(fans.edges);
    edges.retain(|&edge| world.edges().try_get(edge).is_some());
    let across: Vec<EdgeId> = edges
        .iter()
        .copied()
        .filter(|&edge| {
            let faces: Vec<FaceId> = world.edge(edge).faces().map(|face| face.id()).collect();
            let &[a, b] = faces.as_slice() else {
                return false;
            };
            let [of_a, of_b] = [a, b].map(|face| stamped.root[&face]);
            of_a == of_b
                || (!lies_beside(solid, moved, [of_a, of_b].map(|root| raw.origin[&root]))
                    && merge::merges_faces(world, a, b))
        })
        .collect();
    merge::merge_faces_along(world, &across);
    edges.retain(|&edge| world.edges().try_get(edge).is_some());
    let edges: Vec<EdgeId> = edges.into_iter().collect();
    Ok(seal_tolerances(world, &edges)?)
}

/// Whether the two faces of the solid whose images are `of` share an edge, and lay side by side on one surface before
/// or both stay where they are: what the solid keeps apart its offset keeps apart.
///
/// # Cost
/// The edges of the first face.
fn lies_beside(solid: &World, moved: &Moved, of: [SkinFace; 2]) -> bool {
    let [SkinFace::Image(a), SkinFace::Image(b)] = of else {
        return false;
    };
    let rest = [a, b].iter().all(|face| moved.moving[moved.index[face]].identity);
    solid
        .face(a)
        .edges()
        .any(|edge| edge.faces().any(|face| face.id() == b))
        && (rest || merge::merges_faces(solid, a, b))
}

/// The solids that the faces `kept` of the body `home` close, `home` and others of its name, in the order of their
/// shells. Without a face none, and `home` goes.
///
/// # Errors
/// [`Unarranged::Open`], [`Unarranged::Unsound`].
fn closed(world: &mut World, home: BodyId, kept: &BTreeMap<FaceId, SkinFace>) -> Result<Vec<BodyId>, Unarranged> {
    if kept.is_empty() {
        world.remove_body(home);
        return Ok(Vec::new());
    }
    let name = world.body(home).name().clone();
    if let Some(open) = world.body(home).edges().find(|edge| edge.lanes().count() != 2) {
        let beside = open.faces().next().expect("an edge of a body has a face").id();
        return Err(Unarranged::Open(kept[&beside]));
    }
    if let Some(face) = world.body(home).faces().find(|face| !face.windings_cancel()) {
        return Err(Unarranged::Unsound(kept[&face.id()]));
    }
    let faces: Vec<FaceId> = world.body(home).faces().map(|face| face.id()).collect();
    if !world.check_faces(&faces).is_empty() {
        let first = faces.into_iter().find(|&face| !world.check_faces(&[face]).is_empty());
        return Err(Unarranged::Unsound(
            kept[&first.expect("what is wrong is wrong at a face")],
        ));
    }
    world.regroup_shells(home);
    let shells = world
        .body(home)
        .shells_by_solid()
        .map_err(|face| Unarranged::Unsound(kept[&face]))?;
    let mut solids = Vec::with_capacity(shells.len());
    for (outer, cavities) in shells {
        let solid = if solids.is_empty() {
            home
        } else {
            world.add_body(BodyKind::Solid, name.clone())
        };
        for shell in std::iter::once(outer).chain(cavities) {
            world.move_shell(shell, solid);
        }
        world.set_outer_shell(outer);
        solids.push(solid);
    }
    for &solid in &solids {
        if let Some((face, _)) = world.body(solid).crossing_faces() {
            return Err(Unarranged::Unsound(kept[&face]));
        }
    }
    Ok(solids)
}
