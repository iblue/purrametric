//! The skin of a solid ([`solid_skin`]): the image of all its faces as a solid, and what tells it from one: faces that
//! cut each other, faces that turned around, and shells turned inside out.

use pm_face_algorithms::prelude::*;
use pm_geometry::ParameterAxis;
use pm_naming::Name;
use pm_topology::{BodyId, BodyKind, Direction, FaceId, FaceRef, Facing, ShellId, VertexRef, World};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use super::built::built;
use super::image::FaceImage;
use super::loops::{SideLane, turn_of};
use super::plan::Plan;
use super::planned::planned;
use super::{Skin, SkinCell, SkinError, SkinFace};

/// The skin of all faces of the solid `body`, each under its own image (`image`), as a new solid: the plan
/// ([`planned`]) built ([`built`]), checked for faces apart that cut each other, of which at least one changed
/// ([`changed_faces`]), and for shells turned inside out ([`turned_shells`]). The first step of
/// [`crate::OperationsWorld::offset_solid`], which holds where the raw image keeps the topology of the solid.
///
/// A shell of the image winds around the region it encloses the way its normals point. Where the image of the outer
/// shell points into its region, against the outer shell, the raw image is turned inside out and winds around nothing
/// at least once: nothing is left of the solid. A cavity points into itself in the solid given and in its image alike.
///
/// # Preconditions
/// `body` is a solid; not every image is the identity.
///
/// # Returns
/// The skin; none where nothing is left of the solid: every face vanishes ([`Plan::nothing_left`]), or the image of
/// its outer shell is turned inside out.
///
/// # Errors
/// Those of [`planned`]; [`SkinError::LoopsPass`] with a face that changed whose loops cross or lie on each other in
/// the new solid ([`Skin::invalid_region`]), before any other question of the new solid, each of which takes points in
/// its faces; [`SkinError::SurfaceEnds`] with the first face whose image folds over itself inside its loops
/// ([`Skin::folded`]: a round whose band folds between its supports); [`SkinError::Crosses`] where two faces of the new
/// solid that share no edge and no vertex cut each other; the failure that showed the first gap of the plan where the
/// image of a cavity is turned inside out, or the faces of one shell fall apart into several shells: the skin builds
/// one solid with the shells of the solid given. The world is unchanged then.
///
/// # Cost
/// That of the plan for all faces of the solid, the loops of the faces that changed ([`Skin::invalid_region`]; for the
/// offset of a whole solid, where every face changes, the loop part of the full check over the new solid once more),
/// the fold check of those whose image may fold ([`Skin::folded`]), the check of the changed faces of the new solid
/// against every face of it ([`pm_face_algorithms::FaceAlgorithmsBodyRef::crossing_faces_of`]), and, only where a face
/// vanishes, per shell of the solid and of its image the orientation of the shell
/// ([`FaceAlgorithmsShellRef::points_outward`]): a shell turns only through a face that keeps no region.
pub(crate) fn solid_skin(
    world: &mut World,
    body: BodyId,
    image: impl Fn(FaceId) -> FaceImage,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> Result<Option<Skin>, SkinError> {
    assert!(
        world.body(body).kind() == BodyKind::Solid,
        "the image of a solid is taken of a solid"
    );
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let images: Vec<FaceImage> = faces.iter().map(|&face| image(face)).collect();
    let plan = planned(world, &faces, &images)?;
    if plan.nothing_left().is_some() {
        return Ok(None);
    }
    let skin = built(world, &plan, BodyKind::Solid, name);
    if let Some(vertex) = skin.apart {
        world.remove_body(skin.body);
        return Err(SkinError::VertexSplits(vertex));
    }
    // The plan holds every face, edge and vertex where its neighbours put it; faces apart may still run into each
    // other. Such a body is no solid: it is taken back. Two faces that did not change did not cut each other in the
    // solid given.
    let asked: Vec<FaceId> = skin
        .faces
        .iter()
        .filter(|(old, _)| skin.changed.binary_search(old).is_ok())
        .map(|&(_, new)| new)
        .chain(skin.steps.iter().map(|&(_, step)| step))
        .collect();
    // Every question below takes points in the faces of the skin, and a face whose loops cross has no inside.
    if let Some(face) = skin.invalid_region(world) {
        world.remove_body(skin.body);
        return Err(SkinError::LoopsPass(face));
    }
    if let Some(face) = skin.folded(world) {
        world.remove_body(skin.body);
        return Err(SkinError::SurfaceEnds(face));
    }
    let crossing = world.body(skin.body).crossing_faces_of(&asked);
    // In the tests of this crate every answer is compared with the one over all pairs.
    #[cfg(test)]
    assert_eq!(
        crossing,
        world.body(skin.body).crossing_faces(),
        "faces that keep their place do not cut each other"
    );
    if let Some(pair) = crossing {
        let source = |face: FaceId| {
            skin.source(face)
                .expect("every face of the image of a solid is the image of a face or a step face")
        };
        let error = SkinError::Crosses(source(pair.0), source(pair.1));
        world.remove_body(skin.body);
        return Err(error);
    }
    if let Some(face) = unwound(world, skin.faces.iter().copied()) {
        world.remove_body(skin.body);
        return Err(SkinError::LoopsPass(face));
    }
    // A shell turns or falls apart only through a face that keeps no region: without a gap every face lies on its
    // image facing the side it faced, joined to its neighbours as before, and the shells are those of the solid.
    let shells = match plan.gaps.first_cause() {
        Some(_) => turned_shells(world, body, &skin),
        None => Shells::Kept,
    };
    match shells {
        Shells::Kept => Ok(Some(skin)),
        Shells::Nothing => {
            world.remove_body(skin.body);
            Ok(None)
        }
        Shells::Unbuilt => {
            world.remove_body(skin.body);
            Err(plan
                .gaps
                .first_cause()
                .expect("the shells are asked only where a face vanishes"))
        }
    }
}

/// The first face given whose image does not bound its region as the face did: of the pairs `faces` (a face and its
/// image in `world`; faces made one share their image), an image
/// - whose loops wind in sum otherwise along a direction that no pole of its surface closes
///   ([`Surface::is_closed_by_pole`](pm_geometry::Surface::is_closed_by_pole)) than the loops of the faces it is the
///   image of: along such a direction a closed curve keeps its turns while it moves on the surface, so loops that bound
///   a region of it as before wind as before (the side of a column whose start lies in a ball, left open below where
///   the ball is taken away, winds around its surface); along a direction a pole closes the turns say nothing, as a
///   loop that passes over the pole winds once more or once less;
/// - or with more outer loops, more holes or more loops that enclose nothing than those faces: an outer loop turns
///   around what it encloses
///   ([`turn_of`]) counterclockwise seen from the side the face faces (counterclockwise in the parameter plane for a
///   face facing outward, clockwise for one facing inward), so that the face lies inside it, a hole the other way. A
///   loop keeps the region of the face on its left, so a loop that turns the other way bounds what was not the face
///   (the end of a column that vanishes, its loop drawn to the circle where it cuts the ball, bounding the disc of the
///   plane inside the ball from the other side): an outer loop that became a hole. A loop may close and vanish, and
///   none is new, so no kind grows. A loop that does not wind around the surface and turns neither way encloses
///   nothing (its two edges along one arc): it bounds no region. Loops that wind around the surface turn neither way
///   and are none of these. On a surface with a
///   pole the turn says as little as the winding: a hole around one pole is the outer loop of the face around the
///   other;
/// - or without loops on a surface that does not close by itself
///   ([`Surface::closes_by_itself`](pm_geometry::Surface::closes_by_itself)): it bounds nothing (a column whose rims at
///   both ends closed and vanished).
///
/// The windings counted the other way where the image faces the other side. None where every image bounds its region
/// as the face did. The checks of a plan see only loops that keep their lanes
/// ([`loop_sides`](super::loops::loop_sides)); this one sees the loops as they are built, also where edges of a gap are
/// drawn together.
///
/// # Preconditions
/// The faces and their images exist in `world`; the loops of the images are aligned
/// ([`LoopRef::is_aligned`](pm_topology::LoopRef::is_aligned)).
///
/// # Cost
/// Per face and image, per loop its winding ([`LoopRef::winding`](pm_topology::LoopRef::winding)) and its turn: a few
/// evaluations of the curve of each lane in the parameter plane.
pub(crate) fn unwound(world: &World, faces: impl IntoIterator<Item = (FaceId, FaceId)>) -> Option<FaceId> {
    let mut sources: BTreeMap<FaceId, Vec<FaceId>> = BTreeMap::new();
    for (face, image) in faces {
        sources.entry(image).or_default().push(face);
    }
    // Per face the sum of the windings of its loops, and the numbers of its outer loops, of its holes and of its loops
    // that enclose nothing.
    let bounds = |face: FaceRef<'_>| {
        let outer = match face.facing() {
            Facing::Outward => Ordering::Greater,
            Facing::Inward => Ordering::Less,
        };
        face.loops()
            .fold(((0, 0), [0, 0, 0]), |((u, v), [outer_loops, holes, flat]), l| {
                let (du, dv) = l.winding();
                let lanes: Vec<SideLane<'_>> = l
                    .lanes()
                    .map(|lane| {
                        let edge = lane.edge();
                        SideLane {
                            curve: edge.curve(),
                            pcurve: lane.pcurve(),
                            range: (edge.t0(), edge.t1()),
                            along: lane.direction() == Direction::Along,
                            tol: edge.tolerance(),
                        }
                    })
                    .collect();
                let turn = turn_of(&lanes, face.surface());
                let (is_outer, is_hole) = (turn == Some(outer), turn == Some(outer.reverse()));
                let is_flat = turn.is_none() && (du, dv) == (0, 0);
                (
                    (u + du, v + dv),
                    [
                        outer_loops + usize::from(is_outer),
                        holes + usize::from(is_hole),
                        flat + usize::from(is_flat),
                    ],
                )
            })
    };
    sources.into_iter().find_map(|(image, faces)| {
        let image = world.face(image);
        let (now, kinds) = bounds(image);
        let (mut was, mut kinds_were) = ((0, 0), [0, 0, 0]);
        for &face in &faces {
            let face = world.face(face);
            let ((du, dv), kinds) = bounds(face);
            for (sum, kind) in kinds_were.iter_mut().zip(kinds) {
                *sum += kind;
            }
            // Seen from the other side every loop winds the other way.
            was = if face.facing() == image.facing() {
                (was.0 + du, was.1 + dv)
            } else {
                (was.0 - du, was.1 - dv)
            };
        }
        let surface = image.surface();
        let kept = |axis: ParameterAxis, was: i32, now: i32| surface.is_closed_by_pole(axis) || was == now;
        let wound = kept(ParameterAxis::U, was.0, now.0) && kept(ParameterAxis::V, was.1, now.1);
        let poles = surface.is_closed_by_pole(ParameterAxis::U) || surface.is_closed_by_pole(ParameterAxis::V);
        let bounded = poles || kinds.iter().zip(&kinds_were).all(|(now, was)| now <= was);
        let open = image.loops().next().is_none() && !surface.closes_by_itself();
        (open || !(wound && bounded)).then(|| faces[0])
    })
}

/// How the shells of the image of a solid lie against the shells of the solid ([`turned_shells`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Shells {
    /// Every shell of the solid has at most one image shell, oriented as it is: the image is a solid.
    Kept,
    /// The image of the outer shell is turned inside out or gone: nothing is left of the solid.
    Nothing,
    /// The image of a cavity is turned inside out, or the faces of a shell fall apart into several shells: the image
    /// is no solid with the shells of the solid, and the skin does not build it.
    Unbuilt,
}

/// How the shells of the image `skin` of the solid `body` lie against those of `body` ([`Shells`]). Each image shell
/// comes from the shell of the face (or of the faces of the step edge) its first face is the image of, and is turned
/// inside out where its normals point the other way than those of that shell
/// ([`FaceAlgorithmsShellRef::points_outward`]). The outer shell of `body` is the one whose normals point out of its
/// region; a cavity's point into it. By the winding numbers, which add:
///
/// | The image of the outer shell | The images of the cavities | The image |
/// |---|---|---|
/// | none, or one turned inside out | any | [`Shells::Nothing`]: it winds around no point at least once |
/// | one, as it was | each none or one, as it was | [`Shells::Kept`] |
/// | one, as it was | one turned inside out, or several of one cavity | [`Shells::Unbuilt`] |
/// | several | any | [`Shells::Unbuilt`] |
///
/// # Preconditions
/// `skin` is the skin of `body`, built in the world as it is.
///
/// # Cost
/// The orientation of every shell of `body` and of the image, each usually one segment against the faces of its
/// shell; O(faces) to map the image shells to their sources.
fn turned_shells(world: &World, body: BodyId, skin: &Skin) -> Shells {
    let outward: BTreeMap<ShellId, bool> = world
        .body(body)
        .shells()
        .map(|shell| (shell.id(), shell.points_outward(None)))
        .collect();
    // Per shell of the solid whether each of its image shells is turned inside out.
    let mut images: BTreeMap<ShellId, Vec<bool>> = BTreeMap::new();
    for shell in world.body(skin.body).shells() {
        let first = shell.faces().next().expect("a shell of a built skin has faces");
        let source = match skin
            .source(first.id())
            .expect("every face of the image of a solid is the image of a face or a step face")
        {
            SkinFace::Image(face) => world.face(face).shell().id(),
            SkinFace::Step(edge) => world
                .edge(edge)
                .faces()
                .next()
                .expect("a step edge lies between two faces")
                .shell()
                .id(),
        };
        images
            .entry(source)
            .or_default()
            .push(outward[&source] != shell.points_outward(None));
    }
    let outer: &[bool] = outward
        .iter()
        .find(|&(_, &out)| out)
        .and_then(|(shell, _)| images.get(shell))
        .map_or(&[], Vec::as_slice);
    let cavities_kept = outward
        .iter()
        .filter(|&(_, &out)| !out)
        .all(|(shell, _)| matches!(images.get(shell).map(Vec::as_slice), None | Some([false])));
    match (outer, cavities_kept) {
        ([] | [true], _) => Shells::Nothing,
        ([false], true) => Shells::Kept,
        ([false], false) | ([_, _, ..], _) => Shells::Unbuilt,
    }
}

/// The faces of the plan whose image differs from the face as a point set, ascending: those whose image is not the
/// identity, and those with a vertex, or an edge without vertices, that is not its own image. A vertex is its own image
/// where every face at it is a face of the plan, which a face that vanishes is not, whose image is the identity, and
/// no gap takes it from its place ([`Gaps::takes`](super::gap::Gaps::takes): drawn to a node by an edge that collapses
/// between two corners, or met with another); an edge without vertices where both its faces are such faces. A face
/// whose image is the identity keeps its surface; where its vertices and its edges without vertices stay as well, each
/// of its edges is the image of itself between the same points, and the face is the set of points it was. A face beside
/// one that vanishes, or at an end of an edge that collapses, has such a vertex and is changed: it meets new neighbours
/// there.
///
/// # Cost
/// O(lanes of the faces · faces at a vertex · log faces), no geometry.
pub(super) fn changed_faces(world: &World, plan: &Plan) -> Vec<FaceId> {
    let unmoved: BTreeSet<FaceId> = plan
        .faces
        .iter()
        .filter(|(_, face)| face.identity)
        .map(|&(id, _)| id)
        .collect();
    let own_image = |vertex: VertexRef<'_>| {
        !plan.gaps.takes(vertex.id()) && vertex.faces().all(|face| unmoved.contains(&face.id()))
    };
    let stays = |face: FaceRef<'_>| {
        unmoved.contains(&face.id())
            && face.lanes().all(|lane| {
                let edge = lane.edge();
                match (edge.start(), edge.end()) {
                    (None, None) => edge.lanes().all(|other| unmoved.contains(&other.face().id())),
                    (start, end) => [start, end].into_iter().flatten().all(own_image),
                }
            })
    };
    let changed: BTreeSet<FaceId> = plan
        .faces
        .iter()
        .map(|&(id, _)| id)
        .filter(|&id| !stays(world.face(id)))
        .collect();
    changed.into_iter().collect()
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Plane, Surface};
    use pm_numerics::Vec3;

    use pm_geometry::Frame;

    use super::*;

    #[test]
    fn a_skin_may_keep_a_whole_sphere_but_must_drop_a_plane_that_lost_its_last_loop() {
        let mut world = World::new();
        let body = crate::boolean_tests::ball(&mut world, 1, Vec3::ZERO, 10.0);
        let skin = solid_skin(
            &mut world,
            body,
            |_| FaceImage::offset(1.0),
            |_| Name::numbered(None, pm_naming::Token::Body, 2),
        )
        .expect("an offset of the ball")
        .expect("the larger ball");
        let (source, image) = skin.faces[0];
        assert_eq!(world.face(image).loops().count(), 0);
        assert_eq!(skin.invalid_region(&world), None);

        // A cap whose last ring closed has the same empty boundary, but no finite interior.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
        world.face_mut(image).set_surface(Surface::Plane(Plane::new(frame)));
        assert_eq!(skin.invalid_region(&world), Some(source));
    }

    #[test]
    fn the_shells_of_a_skin_without_gaps_are_those_of_the_solid() {
        // The special case of the check of the shells: a skin without a gap keeps them. Against the check itself on
        // the cube of 20 with a cubic cavity, moved inwards by 1 (two shells) and outwards by 1.
        for distance in [-1.0, 1.0] {
            let mut world = World::new();
            let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 20.0));
            let tool =
                crate::boolean_tests::block(&mut world, 2, Vec3::new(8.0, 8.0, 8.0), Vec3::new(12.0, 12.0, 12.0));
            let hollow = crate::boolean::boolean(&mut world, body, &[tool], crate::BoolOp::Subtract)
                .expect("a cavity")
                .bodies[0];
            let faces: Vec<FaceId> = world.body(hollow).faces().map(|f| f.id()).collect();
            let plan = planned(&world, &faces, &vec![FaceImage::offset(distance); faces.len()]).expect("a plan");
            assert_eq!(plan.gaps.first_cause(), None, "no gap");
            let skin = built(&mut world, &plan, BodyKind::Solid, |_| {
                Name::numbered(None, pm_naming::Token::Body, 9)
            });
            assert_eq!(world.body(skin.body).shells().count(), 2);
            assert_eq!(turned_shells(&world, hollow, &skin), Shells::Kept, "{distance}");
        }
    }
}
