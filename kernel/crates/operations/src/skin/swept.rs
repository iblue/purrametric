//! The faces at rest that a moved plane sweeps over.
//!
//! A planar face that moves along its normal cuts what lies before it, or covers it. A face at rest beside it is cut
//! by the image of the plane where it reaches past it. Where the plane sweeps over all of it, it keeps no region, and
//! the edge between the two is nowhere: no new corner tells so, since the image of the plane may meet the surface of
//! that face, or its other edges, nowhere at all (the flat end of a knob whose rim is an arc, lowered past the lowest
//! place of the arc). So these faces are told from the old geometry alone, before any new point is sought
//! ([`swept_faces`]).
//!
//! A face at rest is swept where all of this holds:
//!
//! 1. **It meets the plane** at an edge that is not smooth, and every moved face beside it is one with that plane in the
//!    image. At a smooth edge a step stands between the two instead.
//! 2. **It lies between** the plane and its image, clear of the image.
//! 3. **The plane reaches all of it**, on its way through faces that are swept. A face goes on from each of its edges
//!    to one side. Where it goes on the way the plane moves, the plane has to arrive through that edge: the face
//!    across it is swept as well and lies on the side the plane comes from. At every other edge nothing is asked.
//!
//! | The face at rest beside a top that is lowered | |
//! |---|---|
//! | reaches below the image of the top | cut |
//! | ends above it at a face below, or at the arc of a groove | swept |
//! | ends above it at a face that is swept as well, a round on the rim of that groove | both swept |
//! | ends above it, but goes on beside the top, below a ledge at rest | not swept: the part below the ledge stays |

use std::collections::BTreeMap;

use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_geometry::{CurveEval, Surface, SurfaceEval};
use pm_numerics::{
    Comparison, Vec3, classify, compare_with_tolerance, larger_exact, larger_tolerance, part_bounds, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, FaceId, FaceRef, LaneRef, World};

use super::{EDGE_PLACES, Moving};

/// How a plane sweeps over a face at rest ([`swept_faces`]).
#[derive(Clone, Copy, Debug)]
struct Sweep {
    /// An edge between the face and the plane: the one of the lowest ID.
    edge: EdgeId,
    /// The direction in which the plane moves, of length 1.
    motion: Vec3,
    /// How far it moves, in mm.
    distance: f64,
}

/// The faces of `faces` that a moved plane sweeps over (see the module), ascending, each with an edge between it and
/// that plane, which collapses with it. `moving` are the images of the faces, `index` their places by their IDs.
///
/// # Preconditions
/// As many images as faces, each named once in `index`.
///
/// # Cost
/// Per face at rest O(its lanes) lookups; beside a moved plane the extents of its edges along the motion, or of its
/// surface, and per face so found the directions into it at [`EDGE_PLACES`] + 1 places of each of its edges, again
/// once per face that turns out to stay.
pub(super) fn swept_faces(
    world: &World,
    faces: &[FaceId],
    moving: &[Moving],
    index: &BTreeMap<FaceId, usize>,
) -> Vec<(FaceId, EdgeId)> {
    let mut swept: BTreeMap<FaceId, Sweep> = faces
        .iter()
        .filter_map(|&face| Some((face, passed(world.face(face), moving, index)?)))
        .collect();
    // A face that stays closes the way to the faces beyond it.
    while let Some(stays) = swept
        .iter()
        .find(|&(&face, sweep)| !is_reached(world.face(face), sweep, &swept, moving, index))
        .map(|(&face, _)| face)
    {
        swept.remove(&stays);
    }
    swept.into_iter().map(|(face, sweep)| (face, sweep.edge)).collect()
}

/// The lane of the other face at the edge of `lane`, none at the boundary of the faces of `index` or where the face
/// meets itself.
fn across<'w>(lane: LaneRef<'w>, index: &BTreeMap<FaceId, usize>) -> Option<LaneRef<'w>> {
    lane.partner()
        .filter(|other| other.face().id() != lane.face().id() && index.contains_key(&other.face().id()))
}

/// The sweep of the plane beside `face` where the first two conditions of the module hold: the face is at rest, meets
/// a moved plane at an edge that is not smooth and lies between that plane and its image, clear of the image.
///
/// # Cost
/// As [`swept_faces`] says for one face.
fn passed(face: FaceRef<'_>, moving: &[Moving], index: &BTreeMap<FaceId, usize>) -> Option<Sweep> {
    if !moving[index[&face.id()]].identity {
        return None;
    }
    let mut plane: Option<(&Moving, EdgeId)> = None;
    let mut tol = 0.0;
    for lane in face.lanes() {
        let edge = lane.edge();
        tol = larger_tolerance(tol, edge.largest_tolerance());
        let other = &moving[index[&across(lane, index)?.face().id()]];
        if other.identity {
            continue;
        }
        if !(other.on_own && matches!(other.surface, Surface::Plane(_))) || edge_is_smooth(lane) {
            return None;
        }
        plane = match plane {
            None => Some((other, edge.id())),
            Some((first, least)) if first.is_one_with(other) => Some((first, least.min(edge.id()))),
            Some(_) => return None,
        };
    }
    let (plane, edge) = plane?;
    let at = plane.surface.eval(0.0, 0.0);
    let moved = plane.surface.normal(0.0, 0.0) * plane.signed;
    let (motion, distance) = (moved.normalized()?, moved.length());
    let (near, far) = extent_of(face, motion);
    let start = at.dot(motion);
    let between = classify(near - start, tol) != Comparison::Less
        && compare_with_tolerance(far - start, distance, tol) == Comparison::Less;
    between.then_some(Sweep { edge, motion, distance })
}

/// Whether the two faces at the edge of `lane` are tangent in its middle: a step stands there between a moved face and
/// one at rest.
fn edge_is_smooth(lane: LaneRef<'_>) -> bool {
    let edge = lane.edge();
    match edge.convexity((edge.t0() + edge.t1()) / 2.0) {
        Convexity::Smooth => true,
        Convexity::Convex(_) | Convexity::Concave(_) => false,
    }
}

/// The least and the largest p · `d` over the points p of `face`: those of its edges, where its surface is nowhere
/// perpendicular to `d` and so has no extremum inside its loops; otherwise those of its surface over its box, which
/// enclose them (exact for a plane perpendicular to `d`).
///
/// # Preconditions
/// `d` has length 1; the face has a loop, or a surface that is bounded over its box.
///
/// # Cost
/// A normal cone of the surface and per edge the extent of its curve; otherwise one extent of the surface.
fn extent_of(face: FaceRef<'_>, d: Vec3) -> (f64, f64) {
    let cone = face.surface().normal_cone(face.uv_box());
    if face.lanes().next().is_none() || cone.contains(d) || cone.contains(-d) {
        return face.surface().extent_along(face.uv_box(), d);
    }
    face.lanes()
        .map(|lane| {
            let edge = lane.edge();
            edge.curve().extent_along(edge.t0(), edge.t1(), d)
        })
        .reduce(|a, b| {
            (
                smaller_exact(a.0, b.0, "the least of the extents of the edges of one face"),
                larger_exact(a.1, b.1, "the largest of the extents of the edges of one face"),
            )
        })
        .expect("the face has a lane")
}

/// Whether the plane of `sweep` reaches all of `face` through faces of `swept`, the third condition of the module: at
/// no place of its edges to faces at rest the face goes on in the direction of the motion, unless the face across is
/// one of `swept` and does not do so there as well. Directions within the resolution over the distance of the motion
/// of perpendicular to it go on neither way.
///
/// # Cost
/// Per lane [`EDGE_PLACES`] + 1 directions into the face, and as many into the face across where it goes on so.
fn is_reached(
    face: FaceRef<'_>,
    sweep: &Sweep,
    swept: &BTreeMap<FaceId, Sweep>,
    moving: &[Moving],
    index: &BTreeMap<FaceId, usize>,
) -> bool {
    // Whether the face of the lane surely does not go on from the edge in the direction of the motion at t.
    let holds_back = |lane: LaneRef<'_>, t: f64| {
        let tol = lane.edge().largest_tolerance();
        lane.inward(t)
            .normalized()
            .is_some_and(|into| match into.side_within(sweep.motion, sweep.distance, tol) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            })
    };
    face.lanes().all(|lane| {
        let other = across(lane, index).expect("a face that is passed has another face at each edge");
        if !moving[index[&other.face().id()]].identity {
            return true;
        }
        let through = swept.contains_key(&other.face().id());
        let edge = lane.edge();
        part_bounds(edge.t0(), edge.t1(), EDGE_PLACES).all(|t| holds_back(lane, t) || (through && holds_back(other, t)))
    })
}

#[cfg(test)]
mod tests {
    use pm_geometry::Frame;
    use pm_topology::BodyId;

    use super::*;
    use crate::BoolOp;
    use crate::blend_tests::fillet;
    use crate::boolean_tests::{block, column_on, name_all};
    use crate::local_face_tests::{moved, volume_of_one};
    use crate::prelude::*;
    use crate::skin::FaceImage;

    /// The bodies `parts` united, the faces that continue each other as one face.
    fn united(world: &mut World, parts: &[BodyId]) -> BodyId {
        let done = world.boolean(parts[0], &parts[1..], BoolOp::Unite).expect("they unite");
        world.merge_faces_along(&done.edges);
        name_all(world);
        done.bodies[0]
    }

    /// The cube of edge 10 with a quarter of a disc of radius 3 and thickness 2 standing on its side x = 10, whose
    /// flat sides continue its top z = 10 and its side y = 10.
    fn cube_with_knob(world: &mut World) -> BodyId {
        let cube = block(world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let frame = Frame::new(Vec3::new(0.0, 10.0, 10.0), Vec3::X, Vec3::Y).expect("not parallel");
        let disc = column_on(world, 2, frame, 3.0, 12.0);
        let within = block(world, 3, Vec3::new(-1.0, 0.0, 0.0), Vec3::new(13.0, 10.0, 10.0));
        let quarter = world
            .boolean(disc, &[within], BoolOp::Intersect)
            .expect("a quarter")
            .bodies[0];
        united(world, &[cube, quarter])
    }

    /// The planar face of `body` with the normal `normal` at the distance `at` along it.
    fn plane_at(world: &World, body: BodyId, normal: Vec3, at: f64) -> FaceId {
        world
            .body(body)
            .faces()
            .find(|face| {
                let inner = face.inner_point();
                matches!(face.surface(), Surface::Plane(_))
                    && face.normal(inner).dot(normal) > 0.9
                    && (face.surface().eval(inner.x, inner.y).dot(normal) - at).abs() < 1e-9
            })
            .expect("the plane")
            .id()
    }

    /// The faces of `body` the face `moved` sweeps over by the offset `distance`, each with the edge named.
    fn swept_by(world: &World, body: BodyId, moved: FaceId, distance: f64) -> Vec<(FaceId, EdgeId)> {
        let faces: Vec<FaceId> = world.body(body).faces().map(|face| face.id()).collect();
        let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &face)| (face, k)).collect();
        let moving: Vec<Moving> = faces
            .iter()
            .map(|&face| {
                let by = if face == moved { distance } else { 0.0 };
                Moving::of(world.face(face), &FaceImage::offset(by))
            })
            .collect();
        swept_faces(world, &faces, &moving, &index)
    }

    #[test]
    fn a_lowered_top_sweeps_the_end_and_the_side_of_a_knob_it_passes() {
        let mut world = World::new();
        let body = cube_with_knob(&mut world);
        let top = plane_at(&world, body, Vec3::Z, 10.0);
        let end = plane_at(&world, body, Vec3::X, 12.0);
        // Down to 9 both reach below the new top, down to 6 neither does.
        assert_eq!(swept_by(&world, body, top, -1.0), vec![]);
        let swept = swept_by(&world, body, top, -4.0);
        assert_eq!(swept.len(), 2, "the end and the side of the disc");
        assert!(swept.iter().any(|&(face, _)| face == end));
        for (face, edge) in swept {
            assert!(
                world.edge(edge).faces().any(|f| f.id() == top) && world.edge(edge).faces().any(|f| f.id() == face)
            );
        }
        // The image of the top meets neither of them, and closes the gap with the sides of the cube.
        let lowered = moved(&mut world, body, &[top], -4.0).expect("the top is lowered");
        assert!((volume_of_one(&world, &lowered) - 600.0).abs() < 1e-6);
        assert_eq!(world.body(lowered[0]).faces().count(), 6);
    }

    #[test]
    fn a_plane_reaches_a_round_through_the_swept_face_inside_it() {
        // The rim of the end of the knob rounded: the round goes down from the end, which the top passes first.
        let mut world = World::new();
        let body = cube_with_knob(&mut world);
        let end = plane_at(&world, body, Vec3::X, 12.0);
        let rim = world
            .face(end)
            .lanes()
            .map(|lane| lane.edge())
            .find(|edge| (edge.middle().y - 10.0).abs() > 0.1 && (edge.middle().z - 10.0).abs() > 0.1)
            .expect("the arc of the end")
            .id();
        fillet(&mut world, body, &[(vec![rim], 1.0)]).expect("the round of the rim");
        let top = plane_at(&world, body, Vec3::Z, 10.0);
        let end = plane_at(&world, body, Vec3::X, 12.0);
        let swept: Vec<FaceId> = swept_by(&world, body, top, -4.0)
            .into_iter()
            .map(|(face, _)| face)
            .collect();
        assert_eq!(swept.len(), 3, "the end, its round and the side of the disc");
        assert!(swept.contains(&end));
        // Lowered to 7.5 the top passes the end, whose arc has the radius 2 now, and cuts the round and the side.
        assert_eq!(
            swept_by(&world, body, top, -2.5)
                .into_iter()
                .map(|(face, _)| face)
                .collect::<Vec<_>>(),
            vec![end]
        );
        let lowered = moved(&mut world, body, &[top], -4.0).expect("the top is lowered");
        assert!((volume_of_one(&world, &lowered) - 600.0).abs() < 1e-6);
    }

    #[test]
    fn a_wall_that_goes_on_below_a_ledge_at_rest_is_not_swept() {
        // A terrace: a slab up to z = 8, on it at x < 10 a step up to 9 and on that at y < 10 one up to 10. The wall
        // x = 10 stands under both steps. Lowered to 7 the upper step passes the part of the wall under itself; the
        // part under the ledge at 9 stays.
        let mut world = World::new();
        let slab = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 8.0));
        let ledge = block(&mut world, 2, Vec3::ZERO, Vec3::new(10.0, 20.0, 9.0));
        let step = block(&mut world, 3, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let body = united(&mut world, &[slab, ledge, step]);
        let top = plane_at(&world, body, Vec3::Z, 10.0);
        let riser = plane_at(&world, body, Vec3::Y, 10.0);
        let swept: Vec<FaceId> = swept_by(&world, body, top, -3.0)
            .into_iter()
            .map(|(face, _)| face)
            .collect();
        assert_eq!(swept, vec![riser], "the wall between the ledge and the step alone");
    }

    #[test]
    fn a_floor_that_rises_past_the_wall_on_it_sweeps_the_wall() {
        let mut world = World::new();
        let slab = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 8.0));
        let step = block(&mut world, 2, Vec3::ZERO, Vec3::new(10.0, 20.0, 10.0));
        let body = united(&mut world, &[slab, step]);
        let floor = plane_at(&world, body, Vec3::Z, 8.0);
        let wall = plane_at(&world, body, Vec3::X, 10.0);
        assert_eq!(swept_by(&world, body, floor, 1.0), vec![]);
        let swept: Vec<FaceId> = swept_by(&world, body, floor, 3.0)
            .into_iter()
            .map(|(face, _)| face)
            .collect();
        assert_eq!(swept, vec![wall]);
        // At the height of the step the image of the floor touches the end of the wall: not clear of it.
        assert_eq!(swept_by(&world, body, floor, 2.0), vec![]);
    }

    #[test]
    fn a_round_tangent_to_the_moved_plane_is_not_swept() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = world
            .body(body)
            .edges()
            .find(|edge| edge.middle().coincides(Vec3::new(10.0, 5.0, 10.0), 1e-9))
            .expect("an edge of the top")
            .id();
        fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the round");
        let top = plane_at(&world, body, Vec3::Z, 10.0);
        assert_eq!(swept_by(&world, body, top, -3.0), vec![]);
    }
}
