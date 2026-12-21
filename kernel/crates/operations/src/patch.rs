//! Deleting faces and patching what they leave ([`crate::OperationsWorld::delete_and_patch_faces`]): the faces around
//! the deleted ones grow on their own surfaces, and the edges at the hole along their own curves, until they close it.
//! The body keeps its kind: a solid stays a solid, a sheet a sheet. No surface and no face is created; new are only the
//! edges and vertices where faces meet that were no neighbours before.
//!
//! The deleted faces of a body fall into **regions**, the faces that hang together across edges. Each region is closed
//! by the faces around it, as its shape allows:
//!
//! | The region | The faces around it | How it closes |
//! |---|---|---|
//! | faces standing on feet of the faces around it (a hole, a pocket, a slot, a boss, a column standing in a ball): every loop it borders lies on one face and bounds a disc of its surface away from it ([`solid_offset::feet_of`]) | each covers the disc of its loop on its own surface | the loops go ([`solid_offset::close_feet`]) |
//! | a disk whose boundary has vertices and runs over several faces (a fillet, a chamfer, a face with corners) | they are drawn together at one node and meet there in one point, or in the points every three of them meet in with new edges between them | the skin of the body at distance 0 with the region as its gap ([`skin::patched`]) |
//! | a band between two rings, each one edge without vertices with a different face across (the round at the foot of a boss, a fillet on the rim of a cylinder) | the two faces across are drawn together along one ring edge, the branch of the intersection of their surfaces near the band | likewise |
//! | a lens: a face of one loop of two edges that share their two vertices, with a different face across each (the cap of a column where a ball cut it beside its start) | the two faces across are drawn together along one edge between the two vertices, the branch of the intersection of their surfaces near the lens; a vertex that then carries no shape goes, its two edges merged into one | likewise |
//! | a region with an edge of the boundary of a sheet | the hole is open on one side | [`PatchError::OpenWound`] |
//! | an annulus: a region whose boundary is two loops, its rings, each over one face without corners or over several faces with corners (a round on the rim of a column whose end is cut by a plane, a band whose rings have vertices) | per ring a cycle of faces; the edge at each corner of a cycle grows until it meets a face of the other cycle, and between two such points a face of each cycle meet along a new edge | likewise |
//! | any other shape: a region of more than two loops that are no feet | | not built: [`PatchError::NotCovered`] |
//!
//! The two ways to close follow from one rule, each face grows on its surface until it meets another: a loop on one
//! face meets no other face, so the face covers it alone; a loop over several faces is closed where they meet.
//!
//! Where the gap of one straight partition cannot close at a node, its neighbours continue across its
//! thickness on their own planes ([`partition`]).
//!
//! Every region of every body is planned before the world changes. The patched body is built new beside the old one,
//! checked for faces that cut each other ([`pm_face_algorithms::FaceAlgorithmsBodyRef::crossing_faces`]), and only
//! then replaces it, under its name; its faces keep their names, and so do the edges and vertices that stay one each.
//! If anything fails, the world is as it was.

mod partition;
pub(crate) use partition::Partition;

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::prelude::*;
use pm_naming::Name;
use pm_numerics::DisjointSets;
use pm_topology::{BodyId, EdgeId, FaceId, VertexId, World};

use crate::skin::{self, Plan, SkinCell, SkinError, Unpatched};
use crate::solid_offset;

/// Why deleted faces could not be patched. All are failures, not bugs: they depend on the model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PatchError {
    /// The faces around the deleted face do not close the gap it leaves: they meet neither in one point nor in the
    /// points every three of them meet in with edges between them (the top of a box, whose sides are parallel), the two
    /// faces across a band between two rings do not meet in a ring (the wall of a blind hole, between the top and the
    /// floor), or no face of the body is left.
    DoesNotClose(FaceId),
    /// The deleted face has an edge of the boundary of its sheet: the hole is open on one side.
    OpenWound(FaceId),
    /// The deleted faces that hang together with this one have a shape whose patch is not built: neither faces standing
    /// on feet, nor a disk whose boundary has vertices, nor an annulus, nor a band between two rings of one edge each
    /// (a face of three loops).
    NotCovered(FaceId),
    /// Two faces of the patched body that share no edge and no vertex cut each other: a face that grew runs through
    /// another one. The faces of the body given.
    Crosses(FaceId, FaceId),
    /// A face or an edge cannot grow as far as the patch needs, or the patch fails there, with the failure of the skin:
    /// [`SkinError::SurfaceEnds`] for a surface that ends before or a face that would fold over itself where it grew,
    /// [`SkinError::EdgeLost`] for an edge whose curve has no definition beyond its data, [`SkinError::Collapses`] for
    /// an edge the patch leaves without a length, [`SkinError::LoopsPass`] for a face whose loops would cross.
    Skin(SkinError),
}

/// A region of deleted faces standing on feet of the faces around it: loops that bound discs of their surfaces away
/// from their faces ([`solid_offset::feet_of`]).
struct OnFeet {
    faces: Vec<FaceId>,
    /// The feet it borders, each as its face and the place of the loop among the loops of the face.
    feet: Vec<(FaceId, usize)>,
}

/// The patch of one body: its deleted faces by the way their regions close, and the plan of the skin.
struct BodyPatch<'a> {
    body: BodyId,
    /// The regions closed by their feet.
    features: Vec<OnFeet>,
    /// The plan of the skin of the faces that stay around the deleted faces of the other regions, if there are any.
    skin: Option<Box<Plan>>,
    /// Every deleted face of the body.
    deleted: &'a BTreeSet<FaceId>,
}

/// A patched body built beside the body it patches, with where its faces, edges and vertices come from.
///
/// Invariant: every face of `body` is a key of `faces`: the patch creates no face. Every edge of `body` is a key of
/// `edges`, the image of an edge of the body given (the one of the lower ID where it is that of two: a face of two
/// edges drawn together, two edges merged at a vertex that carries no shape), or of `anew`, an edge between two points
/// of a node, where faces meet that were no neighbours. A vertex of `body` that is the image of one vertex of the body
/// given, no vertex of a deleted face, is a key of `vertices`. `nodes` holds every vertex of the deleted faces closed
/// by the skin. Established by [`build`].
pub(crate) struct Patched {
    /// The patched body.
    pub(crate) body: BodyId,
    /// Per face of the patched body the face of the body given it comes from.
    pub(crate) faces: BTreeMap<FaceId, FaceId>,
    /// Per edge of the patched body that is the image of an edge of the body given, that edge.
    pub(crate) edges: BTreeMap<EdgeId, EdgeId>,
    /// Per vertex of the patched body that is the image of one vertex of the body given, that vertex.
    pub(crate) vertices: BTreeMap<VertexId, VertexId>,
    /// Per edge of the patched body where faces meet anew, the vertex that names the node it lies at
    /// ([`skin::Plan::node_of`]).
    pub(crate) anew: BTreeMap<EdgeId, VertexId>,
    /// Per vertex of a deleted face closed by the skin, the vertex that names the node it is drawn into.
    pub(crate) nodes: BTreeMap<VertexId, VertexId>,
}

/// See [`crate::OperationsWorld::delete_and_patch_faces`].
pub(crate) fn delete_and_patch_faces(world: &mut World, faces: &[FaceId]) -> Result<Vec<BodyId>, PatchError> {
    let mut by_body: BTreeMap<BodyId, BTreeSet<FaceId>> = BTreeMap::new();
    for &face in faces {
        by_body.entry(world.face(face).body().id()).or_default().insert(face);
    }
    // Plan all Bodies first. Build the closures beside their originals until every Body is ready.
    let mut plans = Vec::with_capacity(by_body.len());
    for (&body, deleted) in &by_body {
        let plan = match planned(world, body, deleted) {
            Ok(patch) => Closure::Patch(patch),
            Err(error @ PatchError::DoesNotClose(_))
                if deleted
                    .iter()
                    .all(|&id| matches!(world.face(id).blend(), Some(pm_topology::BlendKind::Section(..)))) =>
            {
                Closure::Rounds(body, deleted, error)
            }
            Err(error @ PatchError::DoesNotClose(_)) => {
                Closure::Partition(Partition::of(world, deleted).ok_or(error)?, error)
            }
            Err(error) => return Err(error),
        };
        plans.push(plan);
    }
    let mut bodies = Vec::with_capacity(plans.len());
    for plan in plans {
        let result = match plan {
            Closure::Patch(patch) => build_checked(world, &patch).map(|made| made.body),
            Closure::Rounds(body, deleted, error) => remove_rounds(world, body, deleted, error),
            Closure::Partition(partition, error) => partition.close(world).ok_or(error),
        };
        match result {
            Ok(body) => bodies.push(body),
            Err(error) => {
                for made in bodies {
                    world.remove_body(made);
                }
                return Err(error);
            }
        }
    }
    for body in by_body.into_keys() {
        world.remove_body(body);
    }
    Ok(bodies)
}

/// How to close the selected region. A specialized closure carries the planning failure
/// for the case where it cannot reconstruct the missing boundary.
enum Closure<'a> {
    Patch(BodyPatch<'a>),
    Rounds(BodyId, &'a BTreeSet<FaceId>, PatchError),
    Partition(Partition, PatchError),
}

/// The patch of the faces `faces` of one body, built beside it ([`Patched`]): the body given stays as it is, whether
/// the patch succeeds or not.
///
/// # Preconditions
/// `faces` are faces of one body, at least one.
///
/// # Errors
/// Those of [`crate::OperationsWorld::delete_and_patch_faces`] for the body; the world is unchanged then.
///
/// # Cost
/// That of the patch of one body; the body given is not removed.
pub(crate) fn patched_beside(world: &mut World, faces: &[FaceId]) -> Result<Patched, PatchError> {
    let body = world.face(faces[0]).body().id();
    assert!(
        faces.iter().all(|&face| world.face(face).body().id() == body),
        "the faces patched beside their body are faces of one body"
    );
    let deleted = faces.iter().copied().collect();
    let patch = planned(world, body, &deleted)?;
    build_checked(world, &patch)
}

/// Builds the plan beside its source and removes the result again if the Face checks fail.
fn build_checked(world: &mut World, patch: &BodyPatch<'_>) -> Result<Patched, PatchError> {
    let made = build(world, patch)?;
    checked(world, made.body, &made.faces)?;
    Ok(made)
}

/// Restore the sharp Edges of a selection consisting entirely of blend sections.
/// The sharp construction may change its input before failing, so it works on a private Body.
///
/// # Preconditions
/// All selected Faces belong to `body` and carry section data.
///
/// # Errors
/// The original closure failure if the contacts, supports or ends cannot be recovered.
/// The same winding and crossing failures as for a patch built by the skin.
///
/// # Cost
/// Two copies of the Body sharing geometry, one traversal of the selected bands and the
/// intersections at their supports and ends. The final Face checks are those of any patch.
fn remove_rounds(
    world: &mut World,
    body: BodyId,
    deleted: &BTreeSet<FaceId>,
    error: PatchError,
) -> Result<BodyId, PatchError> {
    let mut work = World::new();
    let copy = work.copy_body_from(world, body);
    let sources: BTreeMap<_, _> = copy.faces.into_iter().map(|(old, new)| (new, old)).collect();
    let rounds: Vec<_> = sources
        .iter()
        .filter_map(|(&new, old)| deleted.contains(old).then_some(new))
        .collect();
    crate::blend::unblend(&mut work, &rounds).map_err(|_| error)?;

    let result = world.copy_body_from(&work, copy.body);
    let faces = result
        .faces
        .into_iter()
        .map(|(old, new)| (new, sources[&old]))
        .collect();
    checked(world, result.body, &faces)?;
    Ok(result.body)
}

/// Remove the patched Body if two Faces cut each other. A Face that grew may run through another
/// face of its body, which no plan sees. Before that, whether every face winds around its surface as it did
/// ([`skin::unwound`]).
///
/// # Errors
/// [`PatchError::Skin`] with [`SkinError::LoopsPass`] for a face whose image winds otherwise; [`PatchError::Crosses`]
/// with the two faces of the body given that the faces that cut each other come from.
///
/// # Cost
/// That of [`pm_face_algorithms::FaceAlgorithmsBodyRef::crossing_faces`] over the patched body.
fn checked(world: &mut World, body: BodyId, faces: &BTreeMap<FaceId, FaceId>) -> Result<(), PatchError> {
    if let Some(face) = skin::unwound(world, faces.iter().map(|(&new, &old)| (old, new))) {
        world.remove_body(body);
        return Err(PatchError::Skin(SkinError::LoopsPass(face)));
    }
    if let Some((a, b)) = world.body(body).crossing_faces() {
        world.remove_body(body);
        return Err(PatchError::Crosses(faces[&a], faces[&b]));
    }
    Ok(())
}

/// The patch of `body` without its faces `deleted` ([`BodyPatch`]), planned without changing the world.
///
/// # Errors
/// Those of [`crate::OperationsWorld::delete_and_patch_faces`] for this body.
///
/// # Cost
/// Per region its feet; for the regions closed by the skin its plan of all faces of the body.
fn planned<'a>(world: &World, body: BodyId, deleted: &'a BTreeSet<FaceId>) -> Result<BodyPatch<'a>, PatchError> {
    let all: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let mut features = Vec::new();
    let mut gone: Vec<FaceId> = Vec::new();
    for region in regions(world, deleted) {
        let faces: BTreeSet<FaceId> = region.iter().copied().collect();
        if let Some(feet) = solid_offset::feet_of(world, &faces) {
            features.push(OnFeet { faces: region, feet });
            continue;
        }
        if let Some(&open) = region.iter().find(|&&face| {
            world
                .face(face)
                .lanes()
                .any(|lane| lane.edge().lanes().all(|other| other.id() == lane.id()))
        }) {
            return Err(PatchError::OpenWound(open));
        }
        gone.extend(region);
    }
    let kept: Vec<FaceId> = all.iter().copied().filter(|face| !deleted.contains(face)).collect();
    let first = *deleted
        .iter()
        .next()
        .expect("a body is patched for at least one deleted face");
    if kept.is_empty() {
        return Err(PatchError::DoesNotClose(first));
    }
    // The faces standing on feet stay faces of the skin for now: they go once the body is built.
    let skin = if gone.is_empty() {
        None
    } else {
        let faces: Vec<FaceId> = all.iter().copied().filter(|face| !gone.contains(face)).collect();
        Some(
            skin::patched(world, &faces, &gone)
                .map(Box::new)
                .map_err(|why| match why {
                    Unpatched::NoGap(face) => PatchError::NotCovered(face),
                    Unpatched::Fails(SkinError::Unclosed(face)) => PatchError::DoesNotClose(face),
                    Unpatched::Fails(error) => PatchError::Skin(error),
                })?,
        )
    };
    Ok(BodyPatch {
        body,
        features,
        skin,
        deleted,
    })
}

/// The regions of `deleted`: the faces that hang together across edges, each in the order of the IDs, the regions in
/// the order of their first faces.
///
/// # Cost
/// O(lanes of the faces · log(faces)).
fn regions(world: &World, deleted: &BTreeSet<FaceId>) -> Vec<Vec<FaceId>> {
    let faces: Vec<FaceId> = deleted.iter().copied().collect();
    let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
    let mut sets = DisjointSets::new(faces.len());
    for (k, &face) in faces.iter().enumerate() {
        for lane in world.face(face).lanes() {
            for other in lane.edge().lanes() {
                if let Some(&m) = index.get(&other.face().id()) {
                    sets.union(k, m);
                }
            }
        }
    }
    sets.groups_of(&faces)
}

/// Builds the patched body of `patch` beside the old one: the skin of its plan, or a copy where every region closes by
/// its feet, with the feet then closed over their faces. Returns the new body with where its faces and edges come
/// from ([`Patched`]). The faces, the body and every edge and vertex that is the image of one keep their names; the
/// edges and vertices where faces meet anew have none.
///
/// A face of the skin that grew over a gap lies on its own surface, as far as its domain goes, and there beyond where
/// its creator made it regular: a round grown past a contact curve onto the rest of its balls, whose band the round
/// checked only between its contact curves. Such a face is asked whether it folds over itself, as the faces of every
/// skin are ([`skin::faces_hold`]).
///
/// # Errors
/// [`PatchError::Skin`] with [`SkinError::LoopsPass`] or [`SkinError::SurfaceEnds`] where a face of the skin that may
/// fold has loops that cross or folds; the new body is removed then.
///
/// # Cost
/// O(objects of the body); per foot its face rebuilt; for the faces of the skin that grew and may fold their loops and
/// the fold check.
fn build(world: &mut World, patch: &BodyPatch<'_>) -> Result<Patched, PatchError> {
    let kind = world.body(patch.body).kind();
    let mut vertex_sources: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    let mut anew: BTreeMap<EdgeId, VertexId> = BTreeMap::new();
    let mut nodes: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    let (made, image, edges) = match &patch.skin {
        Some(plan) => {
            let body_name = world.body(patch.body).name().clone();
            let made = skin::built(world, plan, kind, |cell| match cell {
                SkinCell::Body => body_name.clone(),
                SkinCell::Face(_, source) => source.clone(),
                SkinCell::Step(..) => {
                    panic!("a skin at distance 0 has no steps: every face moves by the same distance")
                }
            });
            skin::faces_hold(world, std::iter::once(&made)).map_err(PatchError::Skin)?;
            let names: Vec<(EdgeId, Option<Name>)> = made
                .edges
                .iter()
                .map(|&(old, new)| (new, world.edge(old).name().cloned()))
                .collect();
            for (edge, name) in names {
                if let Some(name) = name {
                    world.edge_mut(edge).set_name(name);
                }
            }
            // A vertex of a deleted face is drawn together with the others of its gap: its images are new.
            let drawn: BTreeSet<VertexId> = patch
                .deleted
                .iter()
                .flat_map(|&face| world.face(face).lanes().flat_map(|lane| lane.edge().vertices()))
                .map(|vertex| vertex.id())
                .collect();
            let names: Vec<(VertexId, Option<Name>)> = made
                .vertices
                .iter()
                .filter(|(old, _)| !drawn.contains(old))
                .map(|&(old, new)| (new, world.vertex(old).name().cloned()))
                .collect();
            for (vertex, name) in names {
                if let Some(name) = name {
                    world.vertex_mut(vertex).set_name(name);
                }
            }
            vertex_sources.extend(
                made.vertices
                    .iter()
                    .filter(|(old, _)| !drawn.contains(old))
                    .map(|&(old, new)| (new, old)),
            );
            anew.extend(made.corners.iter().map(|&((node, _), edge)| (edge, node)));
            nodes.extend(drawn.iter().map(|&vertex| (vertex, plan.node_of(vertex))));
            (
                made.body,
                made.faces.into_iter().collect::<BTreeMap<_, _>>(),
                made.edges,
            )
        }
        None => {
            let copy = world.copy_body_mapped(patch.body);
            (copy.body, copy.faces.into_iter().collect(), copy.edges)
        }
    };
    // A copy has the vertices of its edges in their order.
    if patch.skin.is_none() {
        for &(old, new) in &edges {
            let ends = |world: &World, edge: EdgeId| {
                [world.edge(edge).start(), world.edge(edge).end()].map(|v| v.map(|v| v.id()))
            };
            for (from, to) in ends(world, old).into_iter().zip(ends(world, new)) {
                if let (Some(from), Some(to)) = (from, to) {
                    vertex_sources.insert(to, from);
                }
            }
        }
    }
    // Per new edge the old one of the lower ID it is the image of.
    let mut edge_sources: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    for (old, new) in edges {
        let source = edge_sources.entry(new).or_insert(old);
        *source = (*source).min(old);
    }
    let mut sources: BTreeMap<FaceId, FaceId> = image.iter().map(|(&old, &new)| (new, old)).collect();
    // All feet at once: a face may be the foot of several regions.
    let feet: Vec<(FaceId, usize)> = patch
        .features
        .iter()
        .flat_map(|region| region.feet.iter().copied())
        .collect();
    let faces: Vec<FaceId> = patch
        .features
        .iter()
        .flat_map(|region| region.faces.iter().copied())
        .collect();
    for face in &faces {
        sources.remove(&image[face]);
    }
    // Faces made one over their feet are the image of the one of the lowest ID, which comes first.
    for (face, rebuilt) in solid_offset::close_feet(world, &image, &feet, &faces) {
        sources.remove(&image[&face]);
        sources.entry(rebuilt).or_insert(face);
    }
    world.regroup_shells(made);
    // The edges and vertices only the faces on feet used went with them, and those merged away where a vertex
    // carries no shape.
    edge_sources.retain(|&new, _| world.edges().try_get(new).is_some());
    anew.retain(|&new, _| world.edges().try_get(new).is_some());
    vertex_sources.retain(|&new, _| world.vertices().try_get(new).is_some());
    Ok(Patched {
        body: made,
        faces: sources,
        edges: edge_sources,
        vertices: vertex_sources,
        anew,
        nodes,
    })
}
