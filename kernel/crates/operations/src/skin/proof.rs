//! The proof of an offset ([`refuted`]): whether solids are what the wall between a solid and the images of its faces
//! leaves ([`Wall`]), however they were built. Who builds them does not ask that everywhere: a skin takes a face that
//! keeps no region beside its neighbours out, whatever the image of it bounds elsewhere, and the offsets of the pieces
//! of a solid are combined without asking how the images of one end beside those of another. The wall tells of every
//! point whether the result holds it. So it is asked at places spread over all that can bound the result:
//!
//! | Where the wall is asked | What has to be there | Else |
//! |---|---|---|
//! | on the normals over the edges of the faces at which what an image sweeps ends ([`Wall::ends`]) | where the wall ends, a face of the result | [`Refuted::EndsOver`] |
//! | on the image of every face, all over it ([`Wall::images`]) | where the image bounds the result, a face of it | [`Refuted::Lacks`] |
//! | on every face of the result, all over it | the result behind the face and none of it before | [`Refuted::Exceeds`] |
//!
//! A place at which the wall does not tell refutes nothing, and what lies between the places is not asked: solids that
//! are not refuted may be wrong by less than a part of a face as wide and as high as a sixth of it.

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{FaceIndex, NearestFaces};
use pm_numerics::{Vec3, part_middles};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, EdgeId, FaceId, World};
use std::collections::BTreeMap;

use super::FaceImage;
use super::moved::Moved;
use super::rim::NEAR;
use super::wall::{CLEAR, End, Wall};

/// Number of lines across a face, and across its image, on which the wall is asked, and of places on a line: a part of
/// the face as wide and as high as a sixth of it holds one of them.
const LINES: usize = 6;

/// Number of normals over an edge on which the wall is asked, as many as the lines across a face ([`LINES`]).
const ENDS_ALONG: usize = LINES;

/// Number of places on such a normal at the middles of equal parts of the way on which the image ends there. Two more
/// lie beside its two ends: what covers the end over an edge from the edge on leaves the part next to the image open
/// first, and the image of a face beyond that comes down over the normal the part next to the edge.
const ENDS_UP: usize = 4;

/// What of solids is not what the wall between a solid and the images of its faces leaves, by the face or the edge of
/// that solid it lies over.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Refuted {
    /// The wall ends on the normals over the edge, and no face of the result stands there.
    EndsOver(EdgeId),
    /// The image of the face bounds the result at a place, and no face of the result stands there.
    Lacks(FaceId),
    /// A face of the result does not bound it at a place; the face nearest to that place.
    Exceeds(FaceId),
}

/// What of `solids` is not the regularized offset of the solid `body`, whose faces go to their images in `images` (the
/// table of the module), the first found in the order of the table. None where nothing refutes them, and where the
/// images sweep no wall over the solid ([`Moved::of`]), which leaves nothing to ask.
///
/// # Preconditions
/// `body` is a solid, `images` holds an image of each of its faces, and the bodies `solids` are valid solids.
///
/// # Cost
/// That of [`Moved::of`] and [`refuted_by`].
pub(crate) fn refuted(
    world: &World,
    body: BodyId,
    images: &BTreeMap<FaceId, FaceImage>,
    solids: &[BodyId],
) -> Option<Refuted> {
    let moved = Moved::of(world, body, images)?;
    refuted_by(&Wall::of(world, body, &moved), world, solids)
}

/// What of `solids`, bodies of `world`, is not what `wall` leaves of its solid, which need not be one of that world:
/// see [`refuted`].
///
/// # Preconditions
/// The bodies `solids` are valid solids.
///
/// # Cost
/// Per place asked whether a face of the result comes near it ([`NearestFaces::come_near`]), and where none stands
/// there up to two questions of the wall ([`Wall::holds`]): up to 72 places per edge of the solid at which an image
/// ends, up to 36 per face of it, and per face of the result up to 72 questions. On freeform faces, onto which every
/// question projects its point, all of them can cost several times the offset they are asked of.
pub(super) fn refuted_by(wall: &Wall<'_>, world: &World, solids: &[BodyId]) -> Option<Refuted> {
    let faces: Vec<FaceId> = solids
        .iter()
        .flat_map(|&solid| world.body(solid).faces())
        .map(|face| face.id())
        .collect();
    let result = NearestFaces::new(world, FaceIndex::of_faces(world, faces.clone()));
    let lies_open =
        |at: Vec3, off: Vec3| !result.come_near(at, CLEAR + NEAR) && wall.ends_at(at, off * CLEAR) == Some(true);
    let is_open_over = |end: &End| {
        let beside = 2.0 * CLEAR / end.way.length();
        part_middles(end.from, 1.0, ENDS_UP)
            .chain([end.from + beside, 1.0 - beside])
            .any(|share| lies_open(end.foot + end.way * share, end.out))
    };
    let exceeds = |&face: &FaceId| {
        let face = world.face(face);
        let place = face
            .spread_points(LINES)
            .find(|&uv| wall.bounds_at(face, uv) == Some(false))?;
        Some(Refuted::Exceeds(wall.nearest_face(face.point(place))))
    };
    wall.ends(ENDS_ALONG)
        .find(is_open_over)
        .map(|end| Refuted::EndsOver(end.edge))
        .or_else(|| {
            wall.images(LINES)
                .find(|image| lies_open(image.at, image.forth))
                .map(|image| Refuted::Lacks(image.face))
        })
        .or_else(|| faces.iter().find_map(exceeds))
}

#[cfg(test)]
mod tests {
    use pm_topology::FaceRef;

    use super::super::wall::tests::images_at;
    use super::*;
    use crate::boolean::BoolOp;
    use crate::boolean_tests::{block, prism_at};
    use crate::prelude::*;

    /// The corners of the rectangle from `min` to `max`.
    fn rectangle(min: (f64, f64), max: (f64, f64)) -> [(f64, f64); 4] {
        [min, (max.0, min.1), max, (min.0, max.1)]
    }

    #[test]
    fn solids_are_refuted_where_they_lack_a_face_or_have_one_too_many() {
        // An angle with arms 10 wide, 60 and 50 long and 30 high, and the wall of 1 around it.
        let mut world = World::new();
        let corners = [
            (0.0, 0.0),
            (60.0, 0.0),
            (60.0, 10.0),
            (10.0, 10.0),
            (10.0, 50.0),
            (0.0, 50.0),
        ];
        let body = prism_at(&mut world, 1, &corners, 0.0, 30.0);
        let images = images_at(&world, body, true, &|_| 1.0);
        let lacks = |world: &World, solids: &[BodyId]| match refuted(world, body, &images, solids) {
            Some(Refuted::Lacks(face)) => world.face(face).space_box(),
            told => panic!("no face lacks: {told:?}"),
        };

        // The two arms as they are with the wall, one and both of them, and the box around the angle, which lacks the
        // images of the two sides between the arms.
        let mut arm = |n: u32, max: (f64, f64)| prism_at(&mut world, n, &rectangle((-1.0, -1.0), max), -1.0, 32.0);
        let (along, up, around) = (arm(2, (61.0, 11.0)), arm(3, (11.0, 51.0)), arm(4, (61.0, 51.0)));
        assert!(lacks(&world, &[along]).max.y > 11.0);
        assert!(lacks(&world, &[up]).max.x > 11.0);
        let between = lacks(&world, &[around]);
        assert!(between.distance_to(Vec3::new(10.0, 10.0, 15.0)) < 1e-9 && between.min.x.max(between.min.y) > 9.0);
        lacks(&world, &[]);
        let whole = world.boolean(along, &[up], BoolOp::Unite).expect("an angle").bodies[0];
        assert_eq!(refuted(&world, body, &images, &[whole]), None);
        // A solid 10 before the end of the longer arm belongs to nothing.
        let apart = block(&mut world, 5, Vec3::new(70.0, 0.0, 10.0), Vec3::new(75.0, 5.0, 15.0));
        let Some(Refuted::Exceeds(face)) = refuted(&world, body, &images, &[whole, apart]) else {
            panic!("the solid apart is no part of the offset");
        };
        assert!((world.face(face).space_box().min.x - 60.0).abs() < 1e-9);
    }

    #[test]
    fn a_wall_that_ends_beside_no_image_refutes_what_the_images_alone_close() {
        // A block with a pocket 10 by 10 and 3 deep in its top, open at the floor of the pocket, and walls of 4 inside.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let pocket = block(&mut world, 2, Vec3::new(15.0, 15.0, 17.0), Vec3::new(25.0, 25.0, 30.0));
        let body = world
            .boolean(body, &[pocket], BoolOp::Subtract)
            .expect("a pocket")
            .bodies[0];
        let is_floor = |face: FaceRef<'_>| (face.space_box().max.z - 17.0).abs() < 1e-9;
        let images = images_at(&world, body, false, &|face| if is_floor(face) { 0.0 } else { 4.0 });

        // The inside of the walls up to the image of the top, and with what lies open below the pocket.
        let inside = block(&mut world, 3, Vec3::new(4.0, 4.0, 4.0), Vec3::new(36.0, 36.0, 16.0));
        let Some(Refuted::EndsOver(edge)) = refuted(&world, body, &images, &[inside]) else {
            panic!("the walls end below the edge of the pocket");
        };
        let at = world.edge(edge).middle();
        assert!(
            (at.z - 20.0).abs() < 1e-9 && at.dist(Vec3::new(20.0, 20.0, 20.0)) < 6.0,
            "{at:?}"
        );
        let below = block(&mut world, 4, Vec3::new(15.0, 15.0, 10.0), Vec3::new(25.0, 25.0, 17.0));
        let inside = world
            .boolean(inside, &[below], BoolOp::Unite)
            .expect("one solid")
            .bodies[0];
        assert_eq!(refuted(&world, body, &images, &[inside]), None);
    }

    #[test]
    fn nothing_refutes_that_nothing_is_left_of_a_plate_no_thicker_than_two_walls() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 5.0));
        let left_by = |t: f64| refuted(&world, body, &images_at(&world, body, false, &|_| t), &[]);
        assert_eq!(left_by(3.0), None);
        assert!(left_by(2.0).is_some());
    }
}
