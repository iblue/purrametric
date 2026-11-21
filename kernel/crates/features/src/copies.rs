//! Copies of bodies under a motion, named after their originals: the images of a mirror and the instances of a
//! pattern. Copying, moving and naming a copy happen here and nowhere else.

use pm_naming::{Name, Token};
use pm_numerics::Transform;
use pm_topology::{BodyId, FaceId};

use crate::regeneration::Regeneration;

/// The image of `body` under `motion` as a new body of the state of `ctx`, named after its original: the body and
/// every face `Copy(original)` of the running feature, with `instance` as a second source where the feature makes
/// several copies of one original (the instance of a pattern, e.g. Linear Pattern 1 / Instance 2 / Instance 1); an
/// edge or a vertex `Copy` of its original likewise if a feature prescribed that name ([`Name::is_implicit`] false),
/// unnamed otherwise, for the naming at the end of the feature, which forms its name from the faces around.
///
/// The copy takes over the names of its original ([`pm_topology::World::copy_body`]), so the name of the original of
/// every object is read at its copy; nothing has to match the objects of the two bodies.
///
/// # Preconditions
/// `body` is a body of the state of `ctx`; `motion` is a rigid motion or a reflection.
///
/// # Examples
/// An image of a mirror has the face `Mirror 1 · Copy(f)` for the face `f` of its original; the instance (2, 1) of a
/// pattern has `Linear Pattern 1 · Copy(f, Linear Pattern 1 / Instance 2 / Instance 1)`.
///
/// # Cost
/// A copy of the body and an image of its geometry, O(objects of the body) plus O(faces of the world) to find them.
pub(crate) fn image(ctx: &mut Regeneration<'_>, body: BodyId, motion: &Transform, instance: Option<&Name>) -> BodyId {
    let feature = ctx.feature().clone();
    let copy_of = |original: &Name| {
        let sources = std::iter::once(original).chain(instance).cloned().collect();
        Name::created(feature.clone(), Token::Copy, sources)
    };
    let world = ctx.state_mut().world_mut();
    let copy = world.copy_body(body);
    world.transform_body(copy, motion);
    let name = copy_of(world.body(copy).name());
    world.body_mut(copy).set_name(name);
    let faces: Vec<FaceId> = world.body(copy).faces().map(|f| f.id()).collect();
    let (edges, vertices) = world.edges_and_vertices(&faces);
    for face in faces {
        let name = copy_of(world.face(face).name());
        world.face_mut(face).set_name(name);
    }
    // A name that follows from the faces around is formed again from their new names; a prescribed one is carried
    // over.
    let prescribed = |original: Option<&Name>| original.filter(|n| !n.is_implicit()).map(copy_of);
    for edge in edges {
        match prescribed(world.edge(edge).name()) {
            Some(name) => world.edge_mut(edge).set_name(name),
            None => world.edge_mut(edge).clear_name(),
        }
    }
    for vertex in vertices {
        match prescribed(world.vertex(vertex).name()) {
            Some(name) => world.vertex_mut(vertex).set_name(name),
            None => world.vertex_mut(vertex).clear_name(),
        }
    }
    copy
}
