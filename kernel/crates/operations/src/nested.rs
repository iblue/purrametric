//! The difference of two solids of which one lies in the other, built from their faces
//! ([`crate::OperationsWorld::subtract_nested`]): the walls of a hollowed solid, whose boundary and that of its offset
//! meet only where the solid is open.
//!
//! **The case.** The solids `outer` and `inner` have one shell each. A face of `inner` may be **shared**: it lies in
//! the interior of a face of `outer`, on the same surface with the same facing, bounded by one loop; every edge of
//! either borders a face that is not shared. Nowhere else do the boundaries meet. Then `inner` lies in `outer`, and
//! the boundary of the difference is
//!
//! - every face of `outer` that is not shared, as it is;
//! - every shared face of `outer` without the face of `inner` on it: with the loop of that face, turned around, as one
//!   more loop. It stays connected, because one loop bounds the face removed from its interior;
//! - every face of `inner` that is not shared, turned around.
//!
//! **What is proven before anything is built**, each from the geometry of the faces:
//!
//! 1. No face of `inner` that is not shared meets a face of `outer`, but along its edges on a shared face: the
//!    boxes of their surfaces part ([`EnclosedFace::is_apart_from`]), or their intersection holds nothing else
//!    ([`FaceAlgorithmsFaceRef::intersect`]).
//! 2. A shared face lies in the interior of its face of `outer`: its boundary lies on faces of `inner` that are not
//!    shared, that of the other on faces of `outer` that are not, so by 1 the two boundaries are apart, and a point of
//!    every loop of each decides. Then it meets no other face of `outer`, whose faces meet only in their boundaries.
//! 3. The faces of `inner` that are not shared run from the shared ones into the material of `outer`: the edges between
//!    them are convex. Without a shared face a point of `inner` lies in the material of `outer`. By 1 they leave it
//!    nowhere.
//!
//! The general case is the boolean ([`crate::OperationsWorld::boolean`]), which gives the same solid here.

use std::collections::BTreeMap;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Containment3, Convexity, EnclosedFace, pair_tolerance};
use pm_geometric_algorithms::{BranchEnds, Contact, Hints, IntersectionBranch};
use pm_geometry::SurfaceEval;
use pm_numerics::{BoxTree, largest_tolerance};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendSide, BodyId, FaceId, FaceRef, LoopSpec, World};
use pm_trace::{Module, map_slots_until};

/// The shared faces of `outer` and `inner` (see the module): per face of `outer` that of `inner` on it, one at most per
/// face of either.
type Shared = BTreeMap<FaceId, FaceId>;

/// See [`crate::OperationsWorld::subtract_nested`].
pub(crate) fn subtract_nested(world: &mut World, outer: BodyId, inner: BodyId) -> bool {
    let Some(shared) = nested(world, outer, inner) else {
        return false;
    };
    let shell = world.body(outer).shells().next().expect("a solid has a shell").id();
    for (&around, &on_it) in &shared {
        let face = world.face(around);
        let (surface, facing, name, blend) = (
            face.surface().clone(),
            face.facing(),
            face.name().clone(),
            face.blend().cloned(),
        );
        let spec = |face: FaceRef<'_>| -> Vec<LoopSpec> {
            face.loops()
                .map(|l| LoopSpec {
                    lanes: l.lanes().map(|lane| lane.spec()).collect(),
                })
                .collect()
        };
        let mut loops = spec(face);
        // The face keeps the sides of a blend its own lanes record; the loops of the face of `inner` it takes over are
        // none of its contact curves.
        let mut sides: Vec<Option<BlendSide>> = face.lanes().map(|lane| lane.blend_side()).collect();
        sides.extend(world.face(on_it).lanes().map(|_| None));
        loops.extend(spec(world.face(on_it)).iter().map(LoopSpec::reversed));
        world.strip_face(on_it);
        world.strip_face(around);
        let new = world.add_face(shell, surface, facing, name, blend, loops);
        world.face_mut(new).set_blend_sides(&sides);
    }
    let inside: Vec<_> = world.body(inner).shells().map(|s| s.id()).collect();
    for turned in inside {
        world.reverse_shell(turned);
    }
    let walls: Vec<FaceId> = world.body(inner).faces().map(|f| f.id()).collect();
    for face in walls {
        world.move_face(face, shell);
    }
    world.remove_body(inner);
    world.regroup_shells(outer);
    true
}

/// The shared faces of `outer` and `inner` where they are the case of the module, proven as it says; nothing where one
/// of the proofs fails, or an intersection they take.
///
/// # Cost
/// One index of n outer Faces, O(n log n) time and O(n) space. One ordered parallel slot per inner wall with
/// a query of the index and one separation or intersection per candidate, up to the first failure.
/// Each slot keeps the trees of one wall and one outer Face at a time. A few classifications per shared Face.
fn nested(world: &World, outer: BodyId, inner: BodyId) -> Option<Shared> {
    if [outer, inner].iter().any(|&b| world.body(b).shells().count() != 1) {
        return None;
    }
    let shared = shared_faces(world, outer, inner)?;
    let of_inner: Vec<FaceId> = shared.values().copied().collect();
    for (&around, &on_it) in &shared {
        // Each edge of either borders a face that is not shared.
        let borders = |face: FaceId, of: &dyn Fn(FaceId) -> bool| {
            world.face(face).lanes().all(|lane| {
                let mut others = lane.edge().lanes().filter(|l| l.id() != lane.id());
                matches!((others.next(), others.next()), (Some(other), None) if !of(other.face().id()))
            })
        };
        if world.face(on_it).loops().count() != 1
            || !borders(around, &|f| shared.contains_key(&f))
            || !borders(on_it, &|f| of_inner.contains(&f))
        {
            return None;
        }
    }
    let walls: Vec<_> = world
        .body(inner)
        .faces()
        .filter(|f| !of_inner.contains(&f.id()))
        .collect();
    let faces: Vec<_> = world
        .body(outer)
        .faces()
        .map(|f| (f, shared.get(&f.id()).map(|&id| world.face(id))))
        .collect();
    let largest = largest_tolerance(faces.iter().map(|(f, _)| f.largest_edge_tolerance()));
    // A wall that borders the shared Face must be checked along their Edges even before containment of
    // the shared Face in the outer one is established. Index the whole pair.
    let index = BoxTree::new(
        faces
            .iter()
            .map(|&(face, on_it)| {
                let space = face.space_box();
                on_it.map_or(space, |f| space.union(&f.space_box()))
            })
            .collect(),
    );
    let proven = map_slots_until(
        Module::Operations,
        &walls,
        |&wall| {
            let region = wall
                .space_box()
                .expanded(pair_tolerance(largest, wall.largest_edge_tolerance()));
            let mut wall = EnclosedFace::new(wall);
            index.query(&region).into_iter().all(|i| {
                let (face, on_it) = faces[i];
                apart_but_along_edges(&mut EnclosedFace::new(face), on_it, &mut wall)
            })
        },
        |&apart| !apart,
    );
    if !proven.into_iter().all(|apart| apart) {
        return None;
    }
    for (&around, &on_it) in &shared {
        let (around, on_it) = (world.face(around), world.face(on_it));
        let places = |face: FaceRef<'_>| -> Vec<_> {
            face.loops()
                .filter_map(|l| l.lanes().next().map(|lane| lane.start_uv()))
                .collect()
        };
        let inside = places(on_it)
            .into_iter()
            .all(|uv| matches!(around.classify(uv), Containment::Inside));
        let outside = places(around)
            .into_iter()
            .all(|uv| matches!(on_it.classify(uv), Containment::Outside));
        let into_material = on_it.lanes().all(|lane| {
            let edge = lane.edge();
            matches!(edge.convexity((edge.t0() + edge.t1()) / 2.0), Convexity::Convex(_))
        });
        if !inside || !outside || !into_material {
            return None;
        }
    }
    if shared.is_empty() {
        let face = world.body(inner).faces().next().expect("a solid has a face");
        let uv = face.inner_point();
        let point = face.surface().eval(uv.x, uv.y);
        if !matches!(world.body(outer).classify(point, None), Containment3::Inside) {
            return None;
        }
    }
    // The faces that are not shared hang together across edges of both bodies only through the shared ones: every part
    // of them reaches one, or there is none.
    Some(shared)
}

/// The pairs of a face of `outer` and one of `inner` on one surface, with the same facing, whose boxes meet; nothing
/// where a face is in two of them.
///
/// # Cost
/// A comparison of two surfaces per pair of faces.
fn shared_faces(world: &World, outer: BodyId, inner: BodyId) -> Option<Shared> {
    let mut shared = Shared::new();
    for a in world.body(outer).faces() {
        for b in world.body(inner).faces() {
            if a.facing() != b.facing() || a.surface() != b.surface() || !a.space_box().intersects(&b.space_box()) {
                continue;
            }
            let known = shared.values().any(|&f| f == b.id());
            if shared.insert(a.id(), b.id()).is_some() || known {
                return None;
            }
        }
    }
    Some(shared)
}

/// True if the face `wall` of the inner solid meets the face `face` of the outer one nowhere, or, where `on_it` is the
/// face of the inner solid shared with `face`, only along the edges it has in common with that one, which lie on
/// `face`. False where they meet elsewhere, and where their intersection fails or leaves a region undecided.
///
/// # Cost
/// The proof that they lie apart ([`EnclosedFace::is_apart_from`]); where it fails or they have edges in common an
/// intersection of two faces.
fn apart_but_along_edges(face: &mut EnclosedFace<'_>, on_it: Option<FaceRef<'_>>, wall: &mut EnclosedFace<'_>) -> bool {
    let common = |on_it: FaceRef<'_>| {
        on_it
            .lanes()
            .any(|l| l.edge().lanes().any(|o| o.face().id() == wall.face().id()))
    };
    if !on_it.is_some_and(common) && face.is_apart_from(wall) {
        return true;
    }
    let (face, wall) = (face.face(), wall.face());
    let mut hints = Hints::default();
    for lane in on_it.into_iter().flat_map(|f| f.lanes()) {
        let edge = lane.edge();
        let Some(other) = edge.lanes().find(|l| l.face().id() == wall.id()) else {
            continue;
        };
        let ends = match (edge.start(), edge.end()) {
            (Some(start), Some(end)) => {
                let first = hints.through.len();
                hints.through.extend([start.point(), end.point()]);
                BranchEnds::Open(first, first + 1)
            }
            _ => BranchEnds::Closed,
        };
        hints.known.push(IntersectionBranch {
            curve: edge.curve().clone(),
            // The shared face lies on the surface of `face`, with its parameters.
            pcurve_a: lane.pcurve().clone(),
            pcurve_b: other.pcurve().clone(),
            t0: edge.t0(),
            t1: edge.t1(),
            ends,
            contact: Contact::Transversal,
            deviation: edge.tolerance(),
        });
    }
    face.intersect(wall, &hints).is_ok_and(|x| {
        x.uncertain.is_empty()
            && x.pieces.iter().all(|piece| piece.known.is_some())
            && x.points.iter().all(|point| point.hint.is_some())
    })
}
