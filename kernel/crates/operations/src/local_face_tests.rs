//! Tests of local operations on solids through [`crate::solid_offset::image_of_solid`]: chosen faces moved along their
//! normals, every other face at rest, with the volumes by hand.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Circle, Curve, CurveEval, Frame, SurfaceEval};
use pm_naming::{Name, NameBody, Token};
use pm_numerics::{Vec3, acos, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, Direction, FaceId, World};

use crate::blend_tests::{ball_and_column, ball_and_column_apart, chamfered_hole};
use crate::boolean_tests::{ball, block, column, extruded, extruded_from, name_all};
use crate::local_sweep_tests::{Case, Outcome, Part, ROUND_RADIUS, keep, layouts, orientations, round_sets, run};
use crate::prelude::*;
use crate::solid_offset::image_of_solid;
use crate::tests::{entity, segment};
use crate::{BoolOp, EdgeSplit, FaceImage, ProfileLoop, ProfileSegment, SkinCell, SkinError, SolidOffsetError};

fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

/// The face of `body` whose normal at its inner point is `normal`.
fn facing(world: &World, body: BodyId, normal: Vec3) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| f.normal(f.inner_point()).coincides(normal, 1e-9))
        .expect("a face of that normal")
        .id()
}

/// The faces `chosen` of the solid `body` moved by `distance` along their normals, the others at rest; each result
/// checked. The step faces are named `Side`, every other face `Offset` of the face it comes from.
pub(crate) fn moved(
    world: &mut World,
    body: BodyId,
    chosen: &[FaceId],
    distance: f64,
) -> Result<Vec<BodyId>, SolidOffsetError> {
    moved_by(world, body, |face| {
        if chosen.contains(&face) {
            FaceImage::offset(distance)
        } else {
            FaceImage::identity()
        }
    })
}

/// The solid `body`, each face under its image `image`; each result checked, the faces named as by [`moved`].
fn moved_by(
    world: &mut World,
    body: BodyId,
    image: impl Fn(FaceId) -> FaceImage,
) -> Result<Vec<BodyId>, SolidOffsetError> {
    name_all(world);
    let result = image_of_solid(world, body, image, |cell| match cell {
        SkinCell::Body => name(Token::Body, 9),
        SkinCell::Face(_, source) => Name::created(name(Token::MoveFace, 9), Token::Offset, vec![source.clone()]),
        SkinCell::Step(_, source) => Name::created(
            name(Token::MoveFace, 9),
            Token::Side,
            source.into_iter().cloned().collect(),
        ),
    })?;
    name_all(world);
    for &made in &result {
        assert_eq!(world.body(made).kind(), BodyKind::Solid);
        assert_eq!(world.deep_check(Some(made)), vec![], "the full check");
    }
    Ok(result)
}

/// The volume of the one solid of `bodies`.
pub(crate) fn volume_of_one(world: &World, bodies: &[BodyId]) -> f64 {
    let [one] = bodies else {
        panic!("one solid, got {bodies:?}");
    };
    world.body(*one).mass_properties(1e-9).expect("converges").volume
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

/// The block 40 × 40 × 20 with the hole of radius 5 about the vertical axis through (x, y), from the top down to
/// `bottom` (below 0: through).
pub(crate) fn holed(world: &mut World, x: f64, y: f64, bottom: f64) -> (BodyId, FaceId) {
    let body = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
    let tool = column(world, 2, x, y, 5.0, bottom, 21.0 - bottom);
    let holed = world.boolean(body, &[tool], BoolOp::Subtract).expect("a hole").bodies[0];
    let wall = world
        .body(holed)
        .faces()
        .find(|f| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
        .expect("the wall of the hole")
        .id();
    (holed, wall)
}

/// The block 40 × 40 × 20 whose vertical edge at (40, 40) is rounded with radius 5: its sides x = 40 and y = 40, and
/// the round between them.
fn rounded(world: &mut World) -> (BodyId, [FaceId; 3]) {
    let corners = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(40.0, 0.0, 0.0),
        Vec3::new(40.0, 35.0, 0.0),
        Vec3::new(35.0, 40.0, 0.0),
        Vec3::new(0.0, 40.0, 0.0),
    ];
    let round = ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::new(35.0, 35.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
            5.0,
        )),
        t0: 0.0,
        t1: PI / 2.0,
        direction: Direction::Along,
        name: entity(3),
    };
    let profile = ProfileLoop {
        segments: vec![
            segment(corners[0], corners[1], 1),
            segment(corners[1], corners[2], 2),
            round,
            segment(corners[3], corners[4], 4),
            segment(corners[4], corners[0], 5),
        ],
        corners: corners.to_vec(),
    };
    let body = extruded(world, 1, 0.0, &[profile], 20.0);
    let side = facing(world, body, Vec3::X);
    let other = facing(world, body, Vec3::Y);
    let round = world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
        .expect("the round")
        .id();
    (body, [side, round, other])
}

#[test]
fn the_top_of_a_block_moves_up_or_down_and_a_side_out() {
    // The block 20 × 10 × 10: its top up by 5 is 20 × 10 × 15, down by 5 is 20 × 10 × 5, a side out by 2 is
    // 22 × 10 × 10. The faces keep their number.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
    let (top, side) = (facing(&world, body, Vec3::Z), facing(&world, body, Vec3::X));
    for (chosen, distance, expected) in [(top, 5.0, 3000.0), (top, -5.0, 1000.0), (side, 2.0, 2200.0)] {
        let result = moved(&mut world, body, &[chosen], distance).expect("a block has the move");
        let volume = volume_of_one(&world, &result);
        assert!(near(volume, expected), "{distance}: {volume}");
        assert_eq!(world.body(result[0]).faces().count(), 6);
    }
}

#[test]
fn a_top_raised_on_steps_stands_on_its_edges_along_its_normal_and_its_neighbours_keep_their_place() {
    // The trapezoid from x = 0 to 20 at z = 0 to x = 5 to 15 at z = 10, extruded from y = 0 to y = −10: 1500. Its top
    // raised by 4 on steps stands on steps along its normal: the box 10 × 10 × 4 on it, 1900; the slanted sides keep
    // their place and size, a vertical step stands on each, and the steps on the ends lie in their planes and merge
    // with them: 8 faces. The general case, the top raised without steps, grows the slanted sides up to it, the
    // trapezoid of height 14 and top 6: 1820, 6 faces. With the end y = 0 moved out by 2 as well, the edge between
    // the end and the top meets as without steps, and both the prism and the box grow to y = 2: 1800 + 480 = 2280,
    // 8 faces.
    let mut world = World::new();
    let corners = [(0.0, 0.0), (20.0, 0.0), (15.0, 10.0), (5.0, 10.0)].map(|(x, z)| Vec3::new(x, 0.0, z));
    let profile = ProfileLoop {
        segments: (0..4)
            .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners: corners.to_vec(),
    };
    // The profile lies in the plane y = 0, counterclockwise in x and z, and is extruded along −y.
    let frame = Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).expect("not parallel");
    let body = extruded_from(&mut world, 1, frame, &[profile], 10.0);
    let (top, end) = (facing(&world, body, Vec3::Z), facing(&world, body, Vec3::Y));
    let image_of = |images: &[(FaceId, FaceImage)], face: FaceId| {
        images
            .iter()
            .find(|(chosen, _)| *chosen == face)
            .map_or_else(FaceImage::identity, |(_, image)| image.clone())
    };
    let raised = FaceImage::offset(4.0).on_steps();
    for (images, expected, faces) in [
        (vec![(top, raised.clone())], 1900.0, 8),
        (vec![(top, FaceImage::offset(4.0))], 1820.0, 6),
        (vec![(top, raised.clone()), (end, FaceImage::offset(2.0))], 2280.0, 8),
    ] {
        let result = moved_by(&mut world, body, |face| image_of(&images, face)).expect("the trapezoid has the move");
        let volume = volume_of_one(&world, &result);
        assert!(near(volume, expected), "{expected}: {volume}");
        assert_eq!(world.body(result[0]).faces().count(), faces, "{expected}");
    }
    // Sunk by 4 on steps, it takes the box 10 × 10 × 4 away: 1100. The slanted sides keep their place and size, two
    // thin ridges between them and the vertical steps: 8 faces. Without steps the slanted sides are cut down to the
    // floor, the trapezoid of height 6 and top 14: 1020, 6 faces.
    for (image, expected, faces) in [
        (FaceImage::offset(-4.0).on_steps(), 1100.0, 8),
        (FaceImage::offset(-4.0), 1020.0, 6),
    ] {
        let result = moved_by(&mut world, body, |face| {
            if face == top {
                image.clone()
            } else {
                FaceImage::identity()
            }
        })
        .expect("the trapezoid has the move");
        let volume = volume_of_one(&world, &result);
        assert!(near(volume, expected), "{expected}: {volume}");
        assert_eq!(world.body(result[0]).faces().count(), faces, "{expected}");
    }
    // Where the neighbours stand along the normal of the top, the steps lie in their planes: on a block the top
    // raised on steps is the top raised without them, 20 × 10 × 14, 6 faces.
    let block = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
    let top = facing(&world, block, Vec3::Z);
    for image in [raised, FaceImage::offset(4.0)] {
        let result = moved_by(&mut world, block, |face| {
            if face == top {
                image.clone()
            } else {
                FaceImage::identity()
            }
        })
        .expect("a block has the move");
        assert!(near(volume_of_one(&world, &result), 2800.0));
        assert_eq!(world.body(result[0]).faces().count(), 6);
    }
}

/// The prism of the polygon `corners` (x, z) in the plane y = 0, counterclockwise in x and z, extruded to y = −10.
fn prism_of(world: &mut World, corners: &[(f64, f64)]) -> BodyId {
    let corners: Vec<Vec3> = corners.iter().map(|&(x, z)| Vec3::new(x, 0.0, z)).collect();
    let count = corners.len();
    let profile = ProfileLoop {
        segments: (0..count)
            .map(|i| segment(corners[i], corners[(i + 1) % count], i as u32 + 1))
            .collect(),
        corners,
    };
    let frame = Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).expect("not parallel");
    extruded_from(world, 1, frame, &[profile], 10.0)
}

#[test]
fn a_step_on_steps_stands_where_it_bounds_what_the_face_adds_or_takes_away() {
    // Each prism 10 deep, a top of it (facing +z) moved by 4 on steps, every other face at rest; the top named by a
    // point of its plane (x, z).
    //
    // An L whose wall above the lower top leans away from it, from (10, 10) to (5, 20): 2750. The lower top raised
    // adds the box from x = 10 to 20, 10 to 14 high, and a vertical step stands at x = 10 apart from the wall: 3150,
    // 9 faces.
    //
    // The same wall leaning over the lower top, from (10, 10) to (15, 20): 3250. The step at x = 10 would lie in the
    // material under the wall: the wall is cut where the raised top meets it, at x = 12, and the top adds the region
    // right of the wall, 10 · 4 − 4² / 4 = 36: 3610, 8 faces.
    //
    // The trapezoid widening upwards, from x = 5 to 15 at z = 0 to x = 0 to 20 at z = 10: 1500. Its top sunk takes
    // the box from x = 0 to 20, 6 to 10 high, away, and the step at the edges would lie outside the material: the
    // slanted sides are cut down to the floor, the trapezoid of height 6 and top 16: 780, 6 faces.
    struct Case {
        corners: &'static [(f64, f64)],
        top: (f64, f64),
        distance: f64,
        volume: f64,
        faces: usize,
    }
    let cases = [
        Case {
            corners: &[
                (0.0, 0.0),
                (20.0, 0.0),
                (20.0, 10.0),
                (10.0, 10.0),
                (5.0, 20.0),
                (0.0, 20.0),
            ],
            top: (15.0, 10.0),
            distance: 4.0,
            volume: 3150.0,
            faces: 9,
        },
        Case {
            corners: &[
                (0.0, 0.0),
                (20.0, 0.0),
                (20.0, 10.0),
                (10.0, 10.0),
                (15.0, 20.0),
                (0.0, 20.0),
            ],
            top: (15.0, 10.0),
            distance: 4.0,
            volume: 3610.0,
            faces: 8,
        },
        Case {
            corners: &[(5.0, 0.0), (15.0, 0.0), (20.0, 10.0), (0.0, 10.0)],
            top: (10.0, 10.0),
            distance: -4.0,
            volume: 780.0,
            faces: 6,
        },
    ];
    for case in cases {
        let mut world = World::new();
        let body = prism_of(&mut world, case.corners);
        let (x, z) = case.top;
        let chosen = facing_where(&world, body, Vec3::Z, |p| {
            (p.x - x).abs() < 5.0 && (p.z - z).abs() < 1e-9
        });
        let image = FaceImage::offset(case.distance).on_steps();
        let result = moved_by(&mut world, body, |face| {
            if face == chosen {
                image.clone()
            } else {
                FaceImage::identity()
            }
        })
        .expect("the prism has the move");
        let volume = volume_of_one(&world, &result);
        assert!(near(volume, case.volume), "{}: {volume}", case.volume);
        assert_eq!(world.body(result[0]).faces().count(), case.faces, "{}", case.volume);
    }
}

/// The prism of 20 × 10 in x and z with a channel of radius 4 about the line x = 14, z = 0 along y, extruded from
/// y = −5 · `n` to y = −5 · (`n` + 1): its top is the plane z = 0 from x = 0 to 10 and from 18 to 20.
fn channelled(world: &mut World, n: u32) -> BodyId {
    let depth = 5.0;
    let y = -depth * f64::from(n);
    let corners: Vec<Vec3> = [
        (0.0, -10.0),
        (20.0, -10.0),
        (20.0, 0.0),
        (18.0, 0.0),
        (10.0, 0.0),
        (0.0, 0.0),
    ]
    .iter()
    .map(|&(x, z)| Vec3::new(x, y, z))
    .collect();
    let line = |k: usize| segment(corners[k], corners[k + 1], k as u32 + 1);
    // The lower half of the circle, from (18, 0) down to (10, 0): the angles from 2π back to π.
    let channel = ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::new(14.0, y, 0.0), -Vec3::Y, Vec3::X).expect("not parallel"),
            CHANNEL_RADIUS,
        )),
        t0: PI,
        t1: 2.0 * PI,
        direction: Direction::Against,
        name: entity(4),
    };
    let profile = ProfileLoop {
        segments: vec![
            line(0),
            line(1),
            line(2),
            channel,
            line(4),
            segment(corners[5], corners[0], 6),
        ],
        corners,
    };
    let frame = Frame::new(Vec3::new(0.0, y, 0.0), -Vec3::Y, Vec3::X).expect("not parallel");
    extruded_from(world, n + 1, frame, &[profile], depth)
}

/// The radius of the channel of [`channelled`].
const CHANNEL_RADIUS: f64 = 4.0;

#[test]
fn a_step_that_ends_on_a_curved_face_closes_along_its_section_with_that_face() {
    // Two channelled prisms side by side, y from 0 to −5 and from −5 to −10, their faces apart. The left top of the
    // first sunk by 1.1 on steps: a step stands at y = −5 beside the top at rest, and the top meets the front, the
    // left side and the channel, which stand along the move at the edges. The step ends on the channel along the arc
    // of the circle of radius 4 in the plane y = −5, from (10, −5, 0) down to where the channel reaches z = −1.1, at
    // x = 14 − √(16 − 1.21); on the left side along a line. Taken away: the box 10 × 5 × 1.1 and the sliver between
    // x = 10 and the channel, 5 · (4 · 1.1 − (0.55 · √(16 − 1.21) + 8 · asin(1.1 / 4))).
    let mut world = World::new();
    let [a, b] = [0, 1].map(|n| channelled(&mut world, n));
    let done = world
        .boolean(a, &[b], BoolOp::Unite)
        .expect("two prisms that share a face unite");
    let [body] = done.bodies[..] else {
        panic!("one solid, got {:?}", done.bodies);
    };
    let before = world.body(body).mass_properties(1e-9).expect("converges").volume;
    assert!(near(before, 10.0 * (200.0 - 8.0 * PI)), "{before}");
    let sunk = facing_where(&world, body, Vec3::Z, |p| p.x < 10.0 && p.y > -5.0 && p.z.abs() < 1e-9);
    let image = FaceImage::offset(-1.1).on_steps();
    let result = moved_by(&mut world, body, |face| {
        if face == sunk {
            image.clone()
        } else {
            FaceImage::identity()
        }
    })
    .expect("the step closes on the channel");
    let root = sqrt(16.0 - 1.21);
    let sliver = 4.0 * 1.1 - (0.55 * root + 8.0 * pm_numerics::asin(1.1 / 4.0));
    let expected = before - 10.0 * 5.0 * 1.1 - 5.0 * sliver;
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, expected), "{volume} against {expected}");
    let solid = world.body(result[0]);
    for corner in [
        Vec3::new(10.0, -5.0, 0.0),
        Vec3::new(14.0 - root, -5.0, -1.1),
        Vec3::new(0.0, -5.0, -1.1),
    ] {
        assert!(
            solid.vertices().any(|v| v.point().coincides(corner, 1e-9)),
            "{corner:?}"
        );
    }
    let arc = solid
        .edges()
        .find(|e| {
            e.vertices()
                .any(|v| v.point().coincides(Vec3::new(10.0, -5.0, 0.0), 1e-9))
                && e.vertices().any(|v| v.point().z < -1.0)
        })
        .expect("the edge from the top of the channel down to the floor of the step");
    let middle = arc.curve().eval((arc.t0() + arc.t1()) / 2.0);
    assert!(
        (middle.dist(Vec3::new(14.0, -5.0, 0.0)) - CHANNEL_RADIUS).abs() < 1e-9 && (middle.y + 5.0).abs() < 1e-9,
        "on the circle of the channel in the plane of the step: {middle:?}"
    );
}

/// The union of the blocks `boxes` (each from its first to its second corner) as the boolean leaves it, without merging:
/// the faces of the blocks that lie side by side on one surface stay apart, as a Split Line leaves them.
fn united_unmerged(world: &mut World, boxes: [[Vec3; 2]; 2]) -> BodyId {
    let [a, b] = boxes.map(|[min, max]| block(world, 1, min, max));
    let done = world
        .boolean(a, &[b], BoolOp::Unite)
        .expect("two blocks that share a face unite");
    let [body] = done.bodies[..] else {
        panic!("one solid, got {:?}", done.bodies);
    };
    body
}

/// The face of `body` whose normal at its inner point is `normal` and whose inner point satisfies `at`.
fn facing_where(world: &World, body: BodyId, normal: Vec3, at: impl Fn(Vec3) -> bool) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| {
            let inner = f.inner_point();
            f.normal(inner).coincides(normal, 1e-9) && at(f.point(inner))
        })
        .expect("a face of that normal there")
        .id()
}

#[test]
fn a_step_in_the_plane_of_the_wall_beside_it_merges_with_the_wall() {
    // The block (0, 0, 0)–(10, 10, 10) and the block (0, 10, 0)–(5, 20, 10) beside it, their faces side by side on one
    // surface left apart: an L of 11 faces. The top of the second block moved down by 2 leaves a step on the plane
    // y = 10 above the old edge between the tops, facing +y as the back wall of the first block beside it, x from 5
    // to 10, does: the two are one face of 50 + 5 · 2 = 60, named after both. The faces the solid kept apart on one
    // surface (the halves of the bottom and of the side x = 0) stay apart: 11 faces, 1500 − 5 · 10 · 2 = 1400.
    let mut world = World::new();
    let body = united_unmerged(
        &mut world,
        [
            [Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0)],
            [Vec3::new(0.0, 10.0, 0.0), Vec3::new(5.0, 20.0, 10.0)],
        ],
    );
    assert_eq!(world.body(body).faces().count(), 11);
    let top = facing_where(&world, body, Vec3::Z, |p| p.y > 10.0);
    let result = moved(&mut world, body, &[top], -2.0).expect("an L has the move");
    assert!(near(volume_of_one(&world, &result), 1400.0));
    let made = world.body(result[0]);
    assert_eq!(made.faces().count(), 11);
    let backs: Vec<FaceId> = made
        .faces()
        .filter(|f| {
            let inner = f.inner_point();
            f.normal(inner).coincides(Vec3::Y, 1e-9) && (f.point(inner).y - 10.0).abs() < 1e-9
        })
        .map(|f| f.id())
        .collect();
    let [back] = backs[..] else {
        panic!("one face on the plane y = 10 facing +y, got {backs:?}");
    };
    assert!(near(world.face(back).area().expect("converges"), 60.0));
    assert!(matches!(world.face(back).name().body(), NameBody::Merged { .. }));
    let halves = |normal: Vec3| {
        made.faces()
            .filter(|f| f.normal(f.inner_point()).coincides(normal, 1e-9))
            .count()
    };
    assert_eq!((halves(-Vec3::Z), halves(-Vec3::X)), (2, 2));
}

#[test]
fn faces_the_solid_keeps_apart_on_one_surface_stay_apart_whether_they_move_or_not() {
    // The block (0, 0, 0)–(10, 10, 10) as two halves split at x = 5, their faces side by side on one surface left
    // apart: 10 faces. Both halves of the top moved up by 1 lie side by side on one surface as before (the edge between
    // them asked), and so do they where only the side x = 10 moves out by 1 (both keep their place): 10 faces each
    // time, 1100.
    let mut world = World::new();
    let body = united_unmerged(
        &mut world,
        [
            [Vec3::ZERO, Vec3::new(5.0, 10.0, 10.0)],
            [Vec3::new(5.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 10.0)],
        ],
    );
    assert_eq!(world.body(body).faces().count(), 10);
    let tops = [
        facing_where(&world, body, Vec3::Z, |p| p.x < 5.0),
        facing_where(&world, body, Vec3::Z, |p| p.x > 5.0),
    ];
    let side = facing(&world, body, Vec3::X);
    for chosen in [&tops[..], &[side]] {
        let result = moved(&mut world, body, chosen, 1.0).expect("a block has the move");
        assert!(near(volume_of_one(&world, &result), 1100.0), "{chosen:?}");
        let made = world.body(result[0]);
        assert_eq!(made.faces().count(), 10, "{chosen:?}");
        let tops = made
            .faces()
            .filter(|f| f.normal(f.inner_point()).coincides(Vec3::Z, 1e-9))
            .count();
        assert_eq!(tops, 2, "{chosen:?}");
    }
}

#[test]
fn an_edge_the_solid_keeps_split_beside_a_moved_face_stays_split() {
    // The block 10 × 10 × 10 with the edge between its top and its front split at x = 5, as at a control place of the
    // course of a round: its top moved up by 1, the two pieces stay two edges between the same faces, the vertex
    // between them at (5, 0, 11). 13 edges, 9 vertices, 1100.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    let (top, front) = (facing(&world, body, Vec3::Z), facing(&world, body, -Vec3::Y));
    let edge = world
        .body(body)
        .edges()
        .find(|e| {
            let faces: Vec<FaceId> = e.faces().map(|f| f.id()).collect();
            faces.contains(&top) && faces.contains(&front)
        })
        .expect("the edge between top and front");
    let middle = Vec3::new(5.0, 0.0, 10.0);
    let (t, _) = edge.curve().project(middle, edge.t0(), edge.t1());
    let edge = edge.id();
    let vertex = world.add_vertex(middle, None, None);
    world.split_edges(&[EdgeSplit { edge, t, vertex }]);
    let result = moved(&mut world, body, &[top], 1.0).expect("a block has the move");
    assert!(near(volume_of_one(&world, &result), 1100.0));
    let made = world.body(result[0]);
    assert_eq!(
        (made.faces().count(), made.edges().count(), made.vertices().count()),
        (6, 13, 9)
    );
    assert!(
        made.vertices()
            .any(|v| v.point().coincides(Vec3::new(5.0, 0.0, 11.0), 1e-9))
    );
}

#[test]
fn the_wall_of_a_hole_moved_out_of_the_material_narrows_it_and_closes_it_onto_its_axis_and_past() {
    // The block 40 × 40 × 20 with a through hole of radius 5: its wall moved by 1 along its normal, into the hole,
    // leaves the radius 4. By 5 and by 6 the wall keeps no region, and the top and the bottom, parallel, do not meet:
    // each closes the ring of the hole, and the hole closes. The general case is the block without the hole, its six
    // faces, twelve edges and eight vertices.
    let mut world = World::new();
    let (body, wall) = holed(&mut world, 20.0, 20.0, -1.0);
    let result = moved(&mut world, body, &[wall], 1.0).expect("a hole narrows");
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, 32000.0 - 320.0 * PI), "{volume}");
    for distance in [5.0, 6.0] {
        let closed = moved(&mut world, body, &[wall], distance).expect("the hole closes");
        let volume = volume_of_one(&world, &closed);
        assert!(near(volume, 32000.0), "{distance}: {volume}");
        let block = world.body(closed[0]);
        let counts = (block.faces().count(), block.edges().count(), block.vertices().count());
        assert_eq!(counts, (6, 12, 8), "{distance}");
    }
}

#[test]
fn a_boss_whose_top_moves_below_its_foot_is_gone() {
    // The block 40 × 40 × 10 with the boss of radius 5 about (20, 20) up to z = 20 on it. Its top moved in by 15 lies
    // at z = 5, below the foot: the side of the boss keeps no region, and the top of the block and the top of the
    // boss, parallel, do not meet. The top of the block closes the ring of the foot and covers its disc; the top of
    // the boss lies inside its ring on its plane and goes. The general case: the block alone, 16000. By 5 the boss
    // is 5 high.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 10.0));
    let boss = column(&mut world, 2, 20.0, 20.0, 5.0, 10.0, 10.0);
    let united = world.boolean(body, &[boss], BoolOp::Unite).expect("a boss").bodies[0];
    let top = world
        .body(united)
        .faces()
        .find(|f| f.normal(f.inner_point()).coincides(Vec3::Z, 1e-9) && f.loops().count() == 1)
        .expect("the top of the boss")
        .id();
    let lower = moved(&mut world, united, &[top], -5.0).expect("a lower boss");
    assert!(near(volume_of_one(&world, &lower), 16000.0 + 125.0 * PI));
    let gone = moved(&mut world, united, &[top], -15.0).expect("the boss is gone");
    assert!(near(volume_of_one(&world, &gone), 16000.0));
    let block = world.body(gone[0]);
    assert_eq!(
        (block.faces().count(), block.edges().count(), block.vertices().count()),
        (6, 12, 8)
    );
}

#[test]
fn two_rounds_that_meet_where_one_touches_the_side_of_the_other_share_one_vertex_there() {
    // The rounds of radius 3 on the edges of the sphere with the side and with the end of a column, where the sphere
    // has grown over the rim of the end: the round of the sphere and the end (a torus) is cut with the side of the
    // column, and that cut meets the round of the sphere and the side where that round touches the side, along its
    // contact curve. There the touch is no crossing: the cut meets the round where the contact curve crosses it, one
    // vertex of the torus, the side and the other round. A crossing found within the zone of the touch, a few
    // ten-thousandths of a millimetre away, made a second vertex and a lens of the torus between them, which read as
    // the whole torus less the lens. Each case against the general case, which passes the full check: the same solid.
    use crate::local_sweep_tests::{Case, Outcome, Part, ROUND_RADIUS, layouts, orientations, round_sets, run};
    let layout = |name: &str| {
        layouts()
            .into_iter()
            .find(|(n, _)| *n == name)
            .expect("a layout of the sweep")
            .1
    };
    let rounds = round_sets()
        .into_iter()
        .find(|(n, _)| *n == "sphere-column")
        .expect("a round set of the sweep")
        .1;
    let turn = |name: &str| {
        orientations()
            .into_iter()
            .find(|(n, _)| *n == name)
            .expect("an orientation of the sweep")
            .1
    };
    // The ball on the rim of the end grown by 17 (the general case built directly had the lens), and the ball beside
    // the column grown by 19 (the operation had it).
    for (name, orientation, distance) in [("ball-on-rim", "y", 17.0), ("off-centre", "z", 19.0)] {
        let case = Case {
            layout: layout(name).turned(turn(orientation)),
            rounds: rounds.clone(),
            radius: ROUND_RADIUS,
            part: Part::Sphere,
            distance,
        };
        let outcome = run(&case);
        assert!(
            matches!(outcome, Outcome::Same | Outcome::OtherCounts(..)),
            "{name} {orientation} Sphere {distance}: {} {}",
            outcome.kind(),
            outcome.detail()
        );
    }
}

#[test]
fn the_column_through_a_ball_is_one_feature_whatever_moves() {
    // The column of width 10 through the ball of radius 30 (the layout `through` of the sweep), each case against the
    // general case: the ball and the column built apart with the face moved, united. Its two stubs are one feature,
    // closed by the side made one through the ball; the rest is the ball. The ball shrunk inside the column, or
    // gone: the column. The side grown over the ball: the column alone. The start or the end moved in past the ball.
    use crate::local_sweep_tests::{Case, Outcome, Part, layouts, run};
    let layout = |name: &str| {
        layouts()
            .into_iter()
            .find(|(n, _)| *n == name)
            .expect("a layout of the sweep")
            .1
    };
    let case = |name: &str, part: Part, distance: f64| Case {
        layout: layout(name),
        rounds: Vec::new(),
        radius: 0.0,
        part,
        distance,
    };
    for (part, distance) in [
        (Part::Sphere, -64.0),
        (Part::Sphere, -23.0),
        (Part::Sphere, -17.0),
        (Part::Sphere, 17.0),
        (Part::Side, 17.0),
        (Part::Side, 31.0),
        (Part::Start, -19.0),
        (Part::End, -17.0),
    ] {
        let outcome = run(&case("through", part, distance));
        assert!(
            matches!(outcome, Outcome::Same),
            "through {part:?} {distance}: {} {}",
            outcome.kind(),
            outcome.detail()
        );
    }
    // The column that starts inside the ball, the ball shrunk past its start: the solid does not hold the start, so it
    // does not determine the result, and the ring where the side enters the sphere has no continuation that goes
    // around the side. A clean failure, no solid.
    for distance in [-23.0, -19.0, -17.0] {
        let outcome = run(&case("start-inside", Part::Sphere, distance));
        assert!(
            matches!(&outcome, Outcome::Undetermined(part, Err(_)) if part == "Start"),
            "start-inside Sphere {distance}: {} {}",
            outcome.kind(),
            outcome.detail()
        );
    }
}

#[test]
fn a_primitive_or_a_piece_of_which_nothing_is_left_is_left_out() {
    // A ball united with a column, each case against the general case: the ball and the column built apart with the
    // face moved, one whose face moved through it left out, the two united (the sweep of the local operation).
    use crate::local_sweep_tests::{Case, Outcome, Part, layouts, run};
    let layout = |name: &str| {
        layouts()
            .into_iter()
            .find(|(n, _)| *n == name)
            .expect("a layout of the sweep")
            .1
    };
    for (name, part, distance) in [
        // The column in the ball of radius 30, its side of radius 18 moved in by 19: the ball alone. The side keeps
        // no region, and the start and the end, parallel, close their rings and go.
        ("report", Part::Side, -19.0),
        // Its end moved past its start, 60 away: the ball alone.
        ("report", Part::End, -64.0),
        // The ball of radius 12 on the side of the column moved in by its radius: the whole sphere goes, and the side
        // of the column closes the ring it stood in: the column alone.
        ("ball-on-side", Part::Sphere, -12.0),
        // The column through the ball, its start moved in past where it enters: the start and the sphere meet only
        // where the start grew away from the column, not over it, so each closes its ring, and the start goes: the
        // ball with the rest of the column below it.
        ("through", Part::Start, -23.0),
        ("through", Part::End, -64.0),
        // The column whose start lies inside the ball, its end moved in past where it enters: the ball alone.
        // The end of the column in the ball moved in by the length of the column, onto its start, and the start onto
        // the end: the column encloses nothing, and the ball is left alone.
        ("report", Part::End, -60.0),
        ("report", Part::Start, -60.0),
        ("start-inside", Part::End, -31.0),
        ("start-inside", Part::End, -64.0),
    ] {
        let case = Case {
            layout: layout(name),
            rounds: Vec::new(),
            radius: 0.0,
            part,
            distance,
        };
        let outcome = run(&case);
        assert!(
            matches!(outcome, Outcome::Same),
            "{name} {part:?} {distance}: {} {}",
            outcome.kind(),
            outcome.detail()
        );
    }
}

#[test]
fn the_wall_of_a_blind_hole_moved_out_of_the_material_cuts_back_its_floor() {
    // The blind hole of radius 5 and depth 10 in the block 40 × 40 × 20, its wall moved by 1 into it: radius 4.
    let mut world = World::new();
    let (body, wall) = holed(&mut world, 20.0, 20.0, 10.0);
    let result = moved(&mut world, body, &[wall], 1.0).expect("a hole narrows");
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, 32000.0 - 160.0 * PI), "{volume}");
}

#[test]
fn a_side_moved_beside_its_round_steps_and_with_the_round_and_the_other_side_the_round_grows() {
    // The block 40 × 40 × 20 with its vertical edge at (40, 40) rounded by 5. Its side x = 40 moved out by 1, the round
    // at rest: a step face joins the moved side to the round, 35 × 20 × 1 more. The side, the round and the other side
    // moved by 1: the block 41 × 41 × 20 with the round of radius 6, no step.
    let mut world = World::new();
    let (body, [side, round, other]) = rounded(&mut world);
    let rounded_volume = (1600.0 - (25.0 - 25.0 * PI / 4.0)) * 20.0;
    let result = moved(&mut world, body, &[side], 1.0).expect("a step");
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, rounded_volume + 700.0), "{volume}");
    let faces = world.body(result[0]).faces().count();
    assert_eq!(faces, world.body(body).faces().count() + 1, "a step face");
    let step = world
        .body(result[0])
        .faces()
        .find(|f| matches!(f.name().body(), NameBody::Created { role: Token::Side, .. }))
        .expect("a step face named after its edge");
    assert!(
        step.normal(step.inner_point()).coincides(Vec3::Y, 1e-9),
        "it faces along the side it stands on"
    );
    let result = moved(&mut world, body, &[side, round, other], 1.0).expect("the round grows");
    let volume = volume_of_one(&world, &result);
    let grown = (41.0 * 41.0 - (36.0 - 36.0 * PI / 4.0)) * 20.0;
    assert!(near(volume, grown), "{volume}");
    assert_eq!(world.body(result[0]).faces().count(), world.body(body).faces().count());
}

#[test]
fn a_chamfer_below_the_moved_top_vanishes() {
    // The block 40 × 40 × 20 whose top edge at y = 40 is chamfered by 1 × 1, extruded along x: its top moved down by 2
    // passes below the chamfer, which keeps no region, and the top meets the side y = 40 in a sharp edge: 40 × 40 × 18.
    let mut world = World::new();
    let corners = [(0.0, 0.0), (40.0, 0.0), (40.0, 19.0), (39.0, 20.0), (0.0, 20.0)].map(|(y, z)| Vec3::new(0.0, y, z));
    let profile = ProfileLoop {
        segments: (0..5)
            .map(|i| segment(corners[i], corners[(i + 1) % 5], i as u32 + 1))
            .collect(),
        corners: corners.to_vec(),
    };
    // The profile lies in the plane x = 0 and is extruded along +x.
    let frame = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
    let body = extruded_from(&mut world, 1, frame, &[profile], 40.0);
    let top = facing(&world, body, Vec3::Z);
    let faces = world.body(body).faces().count();
    let result = moved(&mut world, body, &[top], -2.0).expect("the chamfer vanishes");
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, 28800.0), "{volume}");
    assert_eq!(world.body(result[0]).faces().count(), faces - 1, "the chamfer is gone");
}

#[test]
fn the_chamfer_of_a_bore_raised_with_the_top_past_itself_drops_out_and_the_top_meets_the_bore() {
    // The block 40 × 40 × 20 with the through hole of radius 5 whose rim is chamfered by 1 × 1, the top and the chamfer
    // moved out by d. The chamfer moves into the hole and up along its normal (−1, 1)/√2 of the section: its line
    // r − z = 5 + 1 − 20 goes to r − z = −14 − d√2, which meets the raised top z = 20 + d at r = 6 − d(√2 − 1). By 2
    // a band of the width s = 3 − 2√2 is left: the block 40 × 40 × 22 less the hole and the ring of the triangle of
    // legs s at the rim. By 3 its two rings have passed each other (r = 4.757 < 5): it keeps no region and drops out,
    // and the raised top meets the bore in a sharp ring: the block 40 × 40 × 23 less the hole, one face fewer. By
    // 1 + √2 the two rings fall together at r = 5: a band of no width is no region either.
    let mut world = World::new();
    let (body, band) = chamfered_hole(&mut world, 1.0);
    let top = facing(&world, body, Vec3::Z);
    let faces = world.body(body).faces().count();
    let s = 3.0 - 2.0 * sqrt(2.0);
    let result = moved(&mut world, body, &[top, band], 2.0).expect("the band narrows");
    let volume = volume_of_one(&world, &result);
    let triangle = 2.0 * PI * (5.0 + s / 3.0) * s * s / 2.0;
    assert!(near(volume, (1600.0 - 25.0 * PI) * 22.0 - triangle), "{volume}");
    assert_eq!(world.body(result[0]).faces().count(), faces);
    for distance in [3.0, 1.0 + sqrt(2.0)] {
        let result = moved(&mut world, body, &[top, band], distance).expect("the band drops out");
        let volume = volume_of_one(&world, &result);
        assert!(
            near(volume, (1600.0 - 25.0 * PI) * (20.0 + distance)),
            "{distance}: {volume}"
        );
        let made = world.body(result[0]);
        assert_eq!(made.faces().count(), faces - 1, "{distance}: the band is gone");
        assert_eq!(
            made.edges().filter(|e| e.is_ring()).count(),
            2,
            "the bore meets the top and the bottom"
        );
        assert!(made.edges().all(|e| !e.is_smooth()));
    }
}

#[test]
fn a_plate_whose_top_moves_through_its_bottom_leaves_nothing() {
    // The plate 40 × 40 × 2, its top moved down by 3: the skin keeps the topology and does not build it, the plate is
    // the intersection of the sides of its faces, and the sides of their images hold nothing.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 2.0));
    let top = facing(&world, body, Vec3::Z);
    let left = moved(&mut world, body, &[top], -3.0).expect("nothing left");
    assert_eq!(left, vec![]);
}

#[test]
fn a_side_moved_into_a_hole_near_it_is_the_moved_block_without_the_hole() {
    // The block 40 × 40 × 20 with the through hole of radius 5 about (20, 7): its side y = 0 moved in by 3 runs into
    // the hole. Decomposed: the block without the hole, moved, is 40 × 37 × 20; the hole, whose faces all stay, is
    // its own piece and is subtracted: of its disc the segment below y = 3, 4 from the axis, lies outside.
    let mut world = World::new();
    let (body, _) = holed(&mut world, 20.0, 7.0, -1.0);
    let side = facing(&world, body, -Vec3::Y);
    let result = moved(&mut world, body, &[side], -3.0).expect("decomposed");
    let volume = volume_of_one(&world, &result);
    let segment = 25.0 * acos(0.8) - 4.0 * sqrt(9.0);
    let expected = 40.0 * 37.0 * 20.0 - (25.0 * PI - segment) * 20.0;
    assert!(near(volume, expected), "{volume} against {expected}");
}

/// A face of the ball or of the column of [`ball_and_column`], by what it is.
#[derive(Clone, Copy, Debug)]
enum OfBallAndColumn {
    /// The sphere.
    Sphere,
    /// The side of the column.
    Side,
    /// The start of the column, at y = 0, which the ball cuts.
    Start,
    /// The end of the column, at y = −60.
    End,
}

impl OfBallAndColumn {
    /// The face of `body` this is.
    fn of(self, world: &World, body: BodyId) -> FaceId {
        let on = |sphere: bool| {
            world
                .body(body)
                .faces()
                .find(|f| match sphere {
                    true => matches!(f.surface(), pm_geometry::Surface::Sphere(_)),
                    false => matches!(f.surface(), pm_geometry::Surface::Cylinder(_)),
                })
                .expect("a face on that surface")
                .id()
        };
        match self {
            OfBallAndColumn::Sphere => on(true),
            OfBallAndColumn::Side => on(false),
            OfBallAndColumn::Start => facing(world, body, Vec3::Y),
            OfBallAndColumn::End => facing(world, body, -Vec3::Y),
        }
    }
}

/// The faces, edges and vertices of a solid with its volume.
type Census = (usize, usize, usize, f64);

/// The faces, edges and vertices and the volume of each of `bodies`, ordered by the volume.
fn census(world: &World, bodies: &[BodyId]) -> Vec<Census> {
    let mut all: Vec<Census> = bodies
        .iter()
        .map(|&b| {
            let body = world.body(b);
            // To a billionth of the volume, of which a first rough one tells the size.
            let rough = body.mass_properties(1.0).expect("converges").volume;
            let volume = body.mass_properties(1e-9 * rough).expect("converges").volume;
            (
                body.faces().count(),
                body.edges().count(),
                body.vertices().count(),
                volume,
            )
        })
        .collect();
    all.sort_by(|a, b| a.3.total_cmp(&b.3));
    all
}

/// The face `which` of the ball standing in the column moved by `distance`, against the general case: the ball and the
/// column built apart, the face moved on its own primitive, the two united. Returns the census of the result.
fn moved_against_the_two_apart(which: OfBallAndColumn, distance: f64) -> Vec<Census> {
    let mut world = World::new();
    let (body, _) = ball_and_column(&mut world);
    let face = which.of(&world, body);
    let result = moved(&mut world, body, &[face], distance).expect("taken by its features");
    let got = census(&world, &result);

    let mut world = World::new();
    let (ball, column) = ball_and_column_apart(&mut world);
    let (ball, column) = match which {
        OfBallAndColumn::Sphere => {
            let sphere = which.of(&world, ball);
            (moved(&mut world, ball, &[sphere], distance).expect("a ball")[0], column)
        }
        OfBallAndColumn::Side | OfBallAndColumn::Start | OfBallAndColumn::End => {
            let face = which.of(&world, column);
            (ball, moved(&mut world, column, &[face], distance).expect("a column")[0])
        }
    };
    let united = world.boolean(ball, &[column], BoolOp::Unite).expect("united").bodies;
    let general = census(&world, &united);
    assert_eq!(
        got.len(),
        general.len(),
        "{which:?} by {distance}: {got:?} against {general:?}"
    );
    for (a, b) in got.iter().zip(&general) {
        assert_eq!(
            (a.0, a.1, a.2),
            (b.0, b.1, b.2),
            "{which:?} by {distance}: {got:?} against {general:?}"
        );
        assert!(
            (a.3 - b.3).abs() <= 1e-6 * b.3,
            "{which:?} by {distance}: {got:?} against {general:?}"
        );
    }
    got
}

#[test]
fn a_column_standing_in_a_ball_with_a_face_moved_is_the_ball_and_the_column_each_moved_and_united() {
    // The ball is B₀ and the whole column, closed by its side and its start over the cap where it entered the ball,
    // is the feature: each piece moves its own face, and the union finds every edge between them anew.
    use OfBallAndColumn::{End, Side, Sphere, Start};
    let (ball, column) = (30.0, 18.0);
    let disc = |r: f64| PI * r * r;
    let sphere = |r: f64| 4.0 / 3.0 * PI * r * r * r;
    // The end moved into the material past the lowest point where the side enters the ball (y = −26): the shorter
    // column, whose end the ball cuts. The start moved out of the material: the longer column.
    let end = moved_against_the_two_apart(End, -42.0);
    assert_eq!(end.iter().map(|c| (c.0, c.1, c.2)).collect::<Vec<_>>(), vec![(4, 6, 4)]);
    let start = moved_against_the_two_apart(Start, 10.0);
    assert_eq!(
        start.iter().map(|c| (c.0, c.1, c.2)).collect::<Vec<_>>(),
        vec![(4, 4, 2)]
    );
    // The ball moved out of the material over the whole start: the larger ball and the column, the start gone.
    let grown = moved_against_the_two_apart(Sphere, 23.0);
    assert_eq!(
        grown.iter().map(|c| (c.0, c.1, c.2)).collect::<Vec<_>>(),
        vec![(3, 2, 0)]
    );
    // The ball moved into the material off the column: the smaller ball and the whole column, two solids.
    let apart = moved_against_the_two_apart(Sphere, -19.0);
    assert_eq!(
        apart.iter().map(|c| (c.0, c.1, c.2)).collect::<Vec<_>>(),
        vec![(1, 0, 0), (3, 2, 0)]
    );
    assert!((apart[0].3 - sphere(ball - 19.0)).abs() < 1e-6 * apart[0].3);
    assert!((apart[1].3 - disc(column) * 60.0).abs() < 1e-6 * apart[1].3);
    // The side moved out of the material over the ball: the wider column, out of whose start the half of the ball
    // beyond y = 0 rises. The circle where the start cuts the ball runs through both poles of the sphere (its axis is
    // z), which split it into two edges.
    let wide = moved_against_the_two_apart(Side, 46.0);
    assert_eq!(
        wide.iter().map(|c| (c.0, c.1, c.2)).collect::<Vec<_>>(),
        vec![(4, 4, 2)]
    );
    let half = sphere(ball) / 2.0;
    assert!((wide[0].3 - (disc(column + 46.0) * 60.0 + half)).abs() < 1e-6 * wide[0].3);
    // The side moved into the material off the ball: the ball and the thinner column, two solids.
    let thin = moved_against_the_two_apart(Side, -17.0);
    assert_eq!(
        thin.iter().map(|c| (c.0, c.1, c.2)).collect::<Vec<_>>(),
        vec![(3, 2, 0), (1, 0, 0)]
    );
    assert!((thin[0].3 - disc(column - 17.0) * 60.0).abs() < 1e-6 * thin[0].3);
    assert!((thin[1].3 - sphere(ball)).abs() < 1e-6 * thin[1].3);
}

/// A face of the block with a column through its bottom ([`crate::patch_tests::block_with_a_column_through_its_bottom`]).
#[derive(Clone, Copy, Debug)]
enum OfBlockAndColumn {
    /// The side of the column.
    Side,
    /// The end of the column, at x = 70.
    End,
    /// The side of the block at x = 40, out of which the column pokes.
    Across,
    /// The bottom of the block, in two parts beside the column.
    Bottom,
    /// The top of the block, at z = 60.
    Top,
    /// The side of the block at y = 0.
    Front,
    /// The side of the block at y = 80.
    Back,
}

impl OfBlockAndColumn {
    /// The faces of `body`, the block with its column or one of the two apart, that are this face; none where `body`
    /// has none.
    fn of(self, world: &World, body: BodyId) -> Vec<FaceId> {
        let on_plane = |normal: Vec3, at: f64, axis: usize| {
            world
                .body(body)
                .faces()
                .filter(|f| f.normal(f.inner_point()).coincides(normal, 1e-9))
                .filter(|f| {
                    let uv = f.inner_point();
                    (f.surface().eval(uv.x, uv.y).component(axis) - at).abs() < 1e-9
                })
                .map(|f| f.id())
                .collect::<Vec<_>>()
        };
        match self {
            OfBlockAndColumn::Side => world
                .body(body)
                .faces()
                .filter(|f| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
                .map(|f| f.id())
                .collect(),
            OfBlockAndColumn::End => on_plane(Vec3::X, 70.0, 0),
            OfBlockAndColumn::Across => on_plane(Vec3::X, 40.0, 0),
            OfBlockAndColumn::Bottom => on_plane(-Vec3::Z, 0.0, 2),
            OfBlockAndColumn::Top => on_plane(Vec3::Z, 60.0, 2),
            OfBlockAndColumn::Front => on_plane(-Vec3::Y, 0.0, 1),
            OfBlockAndColumn::Back => on_plane(Vec3::Y, 80.0, 1),
        }
    }
}

/// The face `which` of the block with a column through its bottom moved by `distance` by the local operation, which
/// reads the solid by its pieces, against the general case: the
/// block and the column built apart, the face moved on its own primitive, the two united and their faces on one surface
/// merged. Returns the census of the result.
fn block_and_column_moved(which: OfBlockAndColumn, distance: f64) -> Vec<Census> {
    let mut world = World::new();
    let (body, ..) = crate::patch_tests::block_with_a_column_through_its_bottom(&mut world);
    let faces = which.of(&world, body);
    assert!(!faces.is_empty(), "{which:?}");
    name_all(&mut world);
    let result = world
        .local_operation(body, &faces, |_| FaceImage::offset(distance), keep)
        .unwrap_or_else(|error| panic!("{which:?} by {distance}: {error:?}"));
    name_all(&mut world);
    for &made in &result {
        assert_eq!(
            world.deep_check(Some(made)),
            vec![],
            "{which:?} by {distance}: the full check"
        );
    }
    let got = census(&world, &result);

    let mut world = World::new();
    let (block, column) = crate::patch_tests::block_and_column_through_its_bottom(&mut world);
    let moved_one = |world: &mut World, body: BodyId| {
        let faces = which.of(world, body);
        if faces.is_empty() {
            return body;
        }
        let [one] = moved(world, body, &faces, distance).expect("a primitive moved")[..] else {
            panic!("one primitive");
        };
        one
    };
    let (block, column) = (moved_one(&mut world, block), moved_one(&mut world, column));
    let done = world.boolean(block, &[column], BoolOp::Unite).expect("united");
    world.merge_faces_along(&done.edges);
    let general = census(&world, &done.bodies);
    assert_eq!(
        got.len(),
        general.len(),
        "{which:?} by {distance}: {got:?} against {general:?}"
    );
    for (a, b) in got.iter().zip(&general) {
        assert!(
            (a.3 - b.3).abs() <= 1e-6 * b.3,
            "{which:?} by {distance}: {got:?} against {general:?}"
        );
        assert_eq!(
            (a.0, a.1, a.2),
            (b.0, b.1, b.2),
            "{which:?} by {distance}: {got:?} against {general:?}"
        );
    }
    got
}

#[test]
fn a_column_through_the_bottom_of_a_block_is_cut_from_it_across_several_faces() {
    // The ring where the column meets the block runs over the two parts of the bottom, the side at x = 40 and the side
    // at x = 0, which the start of the column is one face with: no foot. The block and the column are the pieces of a
    // cut along the concave edges, and each moves its own faces.
    use OfBlockAndColumn::{Across, Back, Bottom, End, Front, Side, Top};
    // The side moved in by 0.5 touches the bottom along a line, a case of its own; every other distance is one of a
    // range of the same topology.
    // The top moved in past 30.5 and the long sides past 25, the column pokes out of them as well.
    let sweep: [(OfBlockAndColumn, &[f64]); 7] = [
        (Side, &[-14.0, -10.0, -5.0, -2.0, -0.4, 1.0, 3.0, 10.0]),
        (End, &[-65.0, -40.0, -29.0, -20.0, 10.0]),
        (Across, &[-35.0, -10.0, 10.0, 29.0, 40.0]),
        (Bottom, &[-10.0, -5.0, 1.0, 5.0]),
        (Top, &[-40.0, -20.0, 10.0]),
        (Front, &[-50.0, -30.0, -10.0, 10.0]),
        (Back, &[-50.0, -30.0, -10.0, 10.0]),
    ];
    for (which, distances) in sweep {
        for &distance in distances {
            block_and_column_moved(which, distance);
        }
    }
}

/// The ball of radius 20 about the origin united with the block from (8, −10, 6) to (`far`, 10, 36): the ball holds the
/// edge of the block along y at x = 8 and z = 6 whole, and cuts the two faces of the block at that edge and its two
/// ends.
fn ball_over_an_edge_of_a_block(world: &mut World, far: f64) -> BodyId {
    let sphere = ball(world, 1, Vec3::ZERO, 20.0);
    let slab = block(world, 2, Vec3::new(8.0, -10.0, 6.0), Vec3::new(far, 10.0, 36.0));
    let done = world.boolean(sphere, &[slab], BoolOp::Unite).expect("united");
    let [body] = done.bodies[..] else {
        panic!("one solid");
    };
    name_all(world);
    body
}

#[test]
fn the_far_side_of_a_block_moved_in_past_the_arcs_of_a_ball_over_its_edge_leaves_a_slab() {
    // The far side of the block moved in from x = 48 to 13.7. The bottom of the block shows from the ball at x = 16.2
    // on and keeps no region; on each end of the block the far edge now ends at the arc of the ball, at z = 10.6. The
    // solid is the ball united with the slab that is left.
    let mut world = World::new();
    let body = ball_over_an_edge_of_a_block(&mut world, 48.0);
    let far = world
        .body(body)
        .faces()
        .find(|f| f.normal(f.inner_point()).x > 0.5 && f.point(f.inner_point()).x > 47.0)
        .expect("the far side")
        .id();
    let made = world
        .local_operation(body, &[far], |_| FaceImage::offset(-34.3), keep)
        .expect("the ball and the slab");
    name_all(&mut world);
    for &one in &made {
        assert_eq!(world.deep_check(Some(one)), vec![]);
    }
    let got = census(&world, &made);
    let mut anew = World::new();
    let general = ball_over_an_edge_of_a_block(&mut anew, 13.7);
    let general = census(&anew, &[general]);
    assert_eq!(got.len(), general.len(), "{got:?} against {general:?}");
    for (a, b) in got.iter().zip(&general) {
        assert_eq!((a.0, a.1, a.2), (b.0, b.1, b.2), "{got:?} against {general:?}");
        assert!((a.3 - b.3).abs() <= 1e-6 * b.3, "{got:?} against {general:?}");
    }
}

#[test]
#[should_panic(expected = "names the body as none of its faces")]
fn a_solid_named_as_its_faces_is_refused_by_a_local_operation() {
    // The callback gives the solid the name it gives every face: a face that only closes a piece of the solid could
    // not be told from a face of the solid.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    let top = world
        .body(body)
        .faces()
        .find(|f| f.normal(f.inner_point()).z > 0.5)
        .expect("the top")
        .id();
    let _ = world.local_operation(body, &[top], |_| FaceImage::offset(1.0), |_| name(Token::MoveFace, 9));
}

#[test]
fn two_balls_united_with_one_moved_off_the_other_are_two_balls() {
    // The ball of radius 8 about (12, 0, 0) on the ball of radius 10 about the origin, moved into the material by 7:
    // the ball of radius 1 lies apart. Each sphere is a feature of the other: one decomposition, two balls.
    let mut world = World::new();
    let a = crate::boolean_tests::ball(&mut world, 1, Vec3::ZERO, 10.0);
    let b = crate::boolean_tests::ball(&mut world, 2, Vec3::new(12.0, 0.0, 0.0), 8.0);
    let united = world.boolean(a, &[b], BoolOp::Unite).expect("two balls").bodies[0];
    let smaller = world
        .body(united)
        .faces()
        .find(|f| f.point(f.inner_point()).x > 10.0)
        .expect("the sphere of the smaller ball")
        .id();
    let result = moved(&mut world, united, &[smaller], -7.0).expect("two balls");
    let got = census(&world, &result);
    let sphere = |r: f64| 4.0 / 3.0 * PI * r * r * r;
    assert_eq!(
        got.iter().map(|c| (c.0, c.1, c.2)).collect::<Vec<_>>(),
        vec![(1, 0, 0), (1, 0, 0)]
    );
    assert!((got[0].3 - sphere(1.0)).abs() < 1e-6 * got[0].3);
    assert!((got[1].3 - sphere(10.0)).abs() < 1e-6 * got[1].3);
}

/// The radius of the ball of the domes, the dimples and the half ball below.
const DOME_RADIUS: f64 = 10.0;

/// The upper half of the ball of radius `radius` about `centre`: the ball less the block below the plane z = `centre.z`.
pub(crate) fn half_ball(world: &mut World, centre: Vec3, radius: f64) -> BodyId {
    let whole = crate::boolean_tests::ball(world, 2, centre, radius);
    let reach = 2.0 * radius;
    let below = block(
        world,
        3,
        centre - Vec3::new(reach, reach, reach),
        centre + Vec3::new(reach, reach, 0.0),
    );
    world
        .boolean(whole, &[below], BoolOp::Subtract)
        .expect("a half ball")
        .bodies[0]
}

/// The plate 40 × 40 × `thickness` with the dome of radius [`DOME_RADIUS`] about the middle of its top on it.
/// `ball_first`: the dome is built before the plate, so that its sphere is the first face of the solid; `dome_target`:
/// the dome is the target of the union, else the plate.
pub(crate) fn dome_on_plate(world: &mut World, thickness: f64, ball_first: bool, dome_target: bool) -> BodyId {
    let centre = Vec3::new(20.0, 20.0, thickness);
    let (plate, dome) = if ball_first {
        let dome = half_ball(world, centre, DOME_RADIUS);
        (block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, thickness)), dome)
    } else {
        let plate = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, thickness));
        (plate, half_ball(world, centre, DOME_RADIUS))
    };
    let (target, tool) = if dome_target { (dome, plate) } else { (plate, dome) };
    world
        .boolean(target, &[tool], BoolOp::Unite)
        .expect("the dome on the plate")
        .bodies[0]
}

/// The block 40 × 40 × 20 less the ball of radius [`DOME_RADIUS`] about the middle of its top: a spherical dimple.
/// `ball_first`: the ball is built before the block, so that the sphere is the first face of the solid.
pub(crate) fn dimpled_block(world: &mut World, ball_first: bool) -> BodyId {
    let centre = Vec3::new(20.0, 20.0, 20.0);
    let (b, ball) = if ball_first {
        let ball = crate::boolean_tests::ball(world, 2, centre, DOME_RADIUS);
        (block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0)), ball)
    } else {
        let b = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        (b, crate::boolean_tests::ball(world, 2, centre, DOME_RADIUS))
    };
    world.boolean(b, &[ball], BoolOp::Subtract).expect("the dimple").bodies[0]
}

/// Whether the first face of `body` lies on a sphere.
fn sphere_first(world: &World, body: BodyId) -> bool {
    let first = world.body(body).faces().next().expect("a solid has faces");
    matches!(first.surface(), pm_geometry::Surface::Sphere(_))
}

/// The volume of the part of a ball of radius `r` between the planes at heights `from` and `to` above its centre,
/// −r ≤ `from` ≤ `to` ≤ r: π (r² h − (to³ − from³) / 3) with h = to − from.
fn ball_slab(r: f64, from: f64, to: f64) -> f64 {
    PI * (r * r * (to - from) - (to * to * to - from * from * from) / 3.0)
}

/// The counts of the one solid of `got` and whether its volume is `volume`.
fn one_solid_of(got: &[Census], counts: (usize, usize, usize), volume: f64, what: &str) {
    let [solid] = got else {
        panic!("{what}: one solid, got {got:?}");
    };
    assert_eq!((solid.0, solid.1, solid.2), counts, "{what}: {got:?}");
    assert!(
        (solid.3 - volume).abs() <= 1e-6 * volume,
        "{what}: {got:?} against {volume}"
    );
}

#[test]
fn a_dome_on_a_plate_with_the_top_moved_is_the_same_solid_however_it_was_built() {
    // The top moved by 3 cuts the dome at 3 above its foot. Moved by 11 it passes the top of the dome, which it
    // swallows: the plate of 12 is the dome, held in the ball the sphere closes into, and the plate 23 thick; in the
    // plate of 4 the ball pokes out below, the dome is closed by a cap on the top, and the thicker plate holds the
    // plate as it was, so the cap stays and the half ball lies within the plate 15 thick. Whichever face comes first,
    // and whichever body was the target of the union, the same.
    for thickness in [4.0, 12.0] {
        for (ball_first, dome_target) in [(false, false), (false, true), (true, false), (true, true)] {
            let what = format!("plate of {thickness}, ball first {ball_first}, dome the target {dome_target}");
            let mut world = World::new();
            let body = dome_on_plate(&mut world, thickness, ball_first, dome_target);
            assert_eq!(sphere_first(&world, body), ball_first, "{what}");
            let top = facing_where(&world, body, Vec3::Z, |p| p.z > thickness - 1e-6);
            let cut = moved(&mut world, body, &[top], 3.0).expect("the dome cut");
            let dome = ball_slab(DOME_RADIUS, 3.0, DOME_RADIUS);
            one_solid_of(
                &census(&world, &cut),
                (7, 13, 8),
                1600.0 * (thickness + 3.0) + dome,
                &what,
            );
            let mut world = World::new();
            let body = dome_on_plate(&mut world, thickness, ball_first, dome_target);
            let top = facing_where(&world, body, Vec3::Z, |p| p.z > thickness - 1e-6);
            let plate = moved(&mut world, body, &[top], 11.0).expect("the thicker plate");
            one_solid_of(&census(&world, &plate), (6, 12, 8), 1600.0 * (thickness + 11.0), &what);
        }
    }
}

#[test]
fn a_half_ball_with_its_flat_face_moved_past_its_top_leaves_nothing_and_short_of_it_is_cut() {
    // The flat face moved up by 3 cuts the half ball 3 above its centre. Moved up by 11, past the top: the half ball
    // is the ball less its other half, and that half with its flat face moved past the top of the ball is the
    // intersection of the sides of its faces, the whole ball: the ball less the whole ball leaves nothing.
    let mut world = World::new();
    let half = half_ball(&mut world, Vec3::ZERO, DOME_RADIUS);
    let flat = facing(&world, half, -Vec3::Z);
    let cut = moved(&mut world, half, &[flat], -3.0).expect("the half ball cut");
    one_solid_of(
        &census(&world, &cut),
        (2, 1, 0),
        ball_slab(DOME_RADIUS, 3.0, DOME_RADIUS),
        "by 3",
    );
    let mut world = World::new();
    let half = half_ball(&mut world, Vec3::ZERO, DOME_RADIUS);
    let flat = facing(&world, half, -Vec3::Z);
    let left = moved(&mut world, half, &[flat], -11.0).expect("nothing left");
    assert_eq!(left, vec![]);
}

#[test]
fn a_block_with_a_spherical_dimple_with_its_top_moved_is_the_same_solid_however_it_was_built() {
    // The dimple is the half ball below the top. Raised by 3 the top leaves the slab of the ball up to 3 above its
    // centre in the dimple, lowered by 3 the cap below; raised by 11 past the top of the ball, the ball is a cavity
    // (a second shell); lowered by 11 past its bottom, the dimple is gone.
    let r = DOME_RADIUS;
    let cases = [
        (3.0, (7, 13, 8), 1600.0 * 23.0 - ball_slab(r, -r, 3.0)),
        (-3.0, (7, 13, 8), 1600.0 * 17.0 - ball_slab(r, -r, -3.0)),
        (11.0, (7, 12, 8), 1600.0 * 31.0 - ball_slab(r, -r, r)),
        (-11.0, (6, 12, 8), 1600.0 * 9.0),
    ];
    for ball_first in [false, true] {
        for (distance, counts, volume) in cases {
            let what = format!("ball first {ball_first}, by {distance}");
            let mut world = World::new();
            let body = dimpled_block(&mut world, ball_first);
            assert_eq!(sphere_first(&world, body), ball_first, "{what}");
            let top = facing_where(&world, body, Vec3::Z, |p| p.z > 20.0 - 1e-6);
            let result = moved(&mut world, body, &[top], distance).expect("the block moved");
            one_solid_of(&census(&world, &result), counts, volume, &what);
        }
    }
}

/// The block 40 × 40 × 10 with the dome of radius [`DOME_RADIUS`] about the middle of its top, and the plate
/// [5, 35] × [19, 21] × [10, `height`] standing on both: the plate stands on the top and runs through the sphere.
/// `top`: the top of the block at this height instead of 10, the dome and the plate as before; `wall`: the side of the
/// plate towards −y at this y instead of 19.
fn plate_on_a_dome(world: &mut World, top: f64, wall: f64, height: f64) -> BodyId {
    let b = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, top));
    let dome = half_ball(world, Vec3::new(20.0, 20.0, 10.0), DOME_RADIUS);
    let plate = block(world, 4, Vec3::new(5.0, wall, 10.0), Vec3::new(35.0, 21.0, height));
    world.boolean(b, &[dome, plate], BoolOp::Unite).expect("united").bodies[0]
}

#[test]
fn a_thin_plate_standing_on_a_block_and_through_its_dome_moves_as_the_solid_built_moved() {
    // Against the solid built with the face where it is moved to: the top of the block, the top of the plate and its
    // side, each moved out by 3.
    let general = |top: f64, wall: f64, height: f64| {
        let mut world = World::new();
        let body = plate_on_a_dome(&mut world, top, wall, height);
        census(&world, &[body])
    };
    let cases: [(&str, Vec3, f64, Vec<Census>); 3] = [
        ("top", Vec3::Z, 3.0, general(13.0, 19.0, 25.0)),
        ("plate", Vec3::Z, 3.0, general(10.0, 19.0, 28.0)),
        ("side", -Vec3::Y, 3.0, general(10.0, 16.0, 25.0)),
    ];
    for (which, normal, distance, expected) in cases {
        let mut world = World::new();
        let body = plate_on_a_dome(&mut world, 10.0, 19.0, 25.0);
        let face = match which {
            "top" => facing_where(&world, body, normal, |p| p.z < 10.0 + 1e-6),
            "plate" => facing_where(&world, body, normal, |p| p.z > 20.0),
            _ => facing_where(&world, body, normal, |p| p.z > 10.0 + 1e-6),
        };
        let result = moved(&mut world, body, &[face], distance).expect("moved");
        let [(f, e, v, volume)] = expected.as_slice() else {
            panic!("{which}: one solid built, got {expected:?}");
        };
        one_solid_of(&census(&world, &result), (*f, *e, *v), *volume, which);
    }
    // The top moved past the top of the dome. The plate, which stands on the top and on the sphere, is no feature; the
    // dome and the plate together are one, standing on the top, closed by a cap there. The thicker block holds the
    // block as it was, so the cap stays: the block 21 high united with the dome and the plate as they were, of which
    // the plate pokes out.
    let mut world = World::new();
    let body = plate_on_a_dome(&mut world, 10.0, 19.0, 25.0);
    let top = facing_where(&world, body, Vec3::Z, |p| p.z < 10.0 + 1e-6);
    let swallowed = moved(&mut world, body, &[top], 11.0).expect("the dome swallowed");
    let expected = general(21.0, 19.0, 25.0);
    let [(f, e, v, volume)] = expected.as_slice() else {
        panic!("one solid built, got {expected:?}");
    };
    one_solid_of(
        &census(&world, &swallowed),
        (*f, *e, *v),
        *volume,
        "the top past the dome",
    );
}

/// The block 40 × 40 × 20 with the pocket [10, 30]² from z = 10 up, and in the middle of its floor the dimple of the
/// ball of radius 5 about (20, 20, 10).
pub(crate) fn pocket_with_a_dimple(world: &mut World) -> BodyId {
    let b = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
    let pocket = block(world, 2, Vec3::new(10.0, 10.0, 10.0), Vec3::new(30.0, 30.0, 30.0));
    let ball = crate::boolean_tests::ball(world, 3, Vec3::new(20.0, 20.0, 10.0), 5.0);
    world
        .boolean(b, &[pocket, ball], BoolOp::Subtract)
        .expect("pocketed")
        .bodies[0]
}

#[test]
fn a_pocket_with_a_dimple_in_its_floor_moves_its_top_and_its_floor() {
    // The top moved by ±3: the block and the pocket 3 higher or lower, the dimple as it is. The floor raised by 3: the
    // dimple is the ball below 3 above its centre. The top moved down past the floor: nothing of the pocket is left,
    // and the dimple, which the block 9 high holds as far as it reaches, is the ball below 1 under its centre.
    let dimple = ball_slab(5.0, -5.0, 0.0);
    let cases = [
        ("top", 3.0, 1600.0 * 23.0 - 400.0 * 13.0 - dimple),
        ("top", -3.0, 1600.0 * 17.0 - 400.0 * 7.0 - dimple),
        ("floor", 3.0, 1600.0 * 20.0 - 400.0 * 7.0 - ball_slab(5.0, -5.0, 3.0)),
    ];
    for (which, distance, volume) in cases {
        let mut world = World::new();
        let body = pocket_with_a_dimple(&mut world);
        let face = match which {
            "top" => facing_where(&world, body, Vec3::Z, |p| p.z > 20.0 - 1e-6),
            _ => facing_where(&world, body, Vec3::Z, |p| p.z < 10.0 + 1e-6),
        };
        let result = moved(&mut world, body, &[face], distance).expect("moved");
        one_solid_of(
            &census(&world, &result),
            (12, 25, 16),
            volume,
            &format!("{which} by {distance}"),
        );
    }
    let mut world = World::new();
    let body = pocket_with_a_dimple(&mut world);
    let top = facing_where(&world, body, Vec3::Z, |p| p.z > 20.0 - 1e-6);
    let lowered = moved(&mut world, body, &[top], -11.0).expect("the top below the floor");
    one_solid_of(
        &census(&world, &lowered),
        (7, 13, 8),
        1600.0 * 9.0 - ball_slab(5.0, -5.0, -1.0),
        "the top below the floor",
    );
}

/// The case of the sweep of a ball united with a column ([`crate::local_sweep_tests`]) in the layout `layout`, turned
/// by `turn`, without rounds: the face `part` moved by `distance`.
fn sweep_case(layout: &str, turn: &str, part: Part, distance: f64) -> Case {
    let layout = layouts()
        .into_iter()
        .find(|(name, _)| *name == layout)
        .expect("a layout of the sweep")
        .1;
    let axes = orientations()
        .into_iter()
        .find(|(name, _)| *name == turn)
        .expect("an orientation of the sweep")
        .1;
    Case {
        layout: layout.turned(axes),
        rounds: Vec::new(),
        radius: 0.0,
        part,
        distance,
    }
}

/// Asserts that the case of the sweep gives the solids of its general case.
fn as_general(layout: &str, turn: &str, part: Part, distance: f64) {
    let outcome = run(&sweep_case(layout, turn, part, distance));
    assert!(
        matches!(outcome, Outcome::Same),
        "{layout} {turn} {part:?} {distance}: {} {}",
        outcome.kind(),
        outcome.detail()
    );
}

#[test]
fn the_hole_of_a_ball_around_its_pole_that_the_pole_leaves_is_a_loop_that_no_longer_winds() {
    // A ball on the rim of the end of a column: the hole the column leaves in the sphere holds its lower pole, and
    // the loop of the hole winds once around the sphere. Grown by 4, the pole lies outside the column: the new loop
    // does not wind, and its lanes form a chain only where they are laid after each other.
    let case = sweep_case("ball-on-rim", "y", Part::Sphere, 4.0);
    let mut world = World::new();
    let body = case.layout.united(&mut world).expect("the ball and the column unite")[0];
    let chosen = case.layout.faces(&world, body, Part::Sphere);
    let old_sphere = chosen[0];
    let wound = world.face(old_sphere).loops().map(|l| l.winding()).collect::<Vec<_>>();
    assert!(
        wound.iter().all(|&w| w != (0, 0)),
        "the hole winds around the pole: {wound:?}"
    );
    let image = |face: FaceId| {
        if chosen.contains(&face) {
            FaceImage::offset(4.0)
        } else {
            FaceImage::identity()
        }
    };
    let skin = crate::skin::solid_skin(&mut world, body, image, keep)
        .expect("the skin keeps the topology")
        .expect("something is left");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(skin.body)), vec![]);
    let (_, sphere) = *skin
        .faces
        .iter()
        .find(|(old, _)| *old == old_sphere)
        .expect("the image of the sphere");
    assert!(
        world
            .face(sphere)
            .loops()
            .all(|l| l.is_aligned() && l.winding() == (0, 0))
    );
    for distance in [4.0, 8.0, 12.0, 17.0] {
        as_general("ball-on-rim", "y", Part::Sphere, distance);
    }
    as_general("report", "oblique", Part::Side, -8.0);
    as_general("off-centre", "z", Part::Side, 17.0);
}

#[test]
fn an_edge_that_would_run_on_past_a_pole_takes_the_solid_by_its_pieces() {
    // The start of the column lies in the plane through the centre and the poles of the ball. The side of the column
    // grown by 31 cuts that plane beyond both poles: the circle of the start, an edge between the ball and the start
    // that keep their places, would run on over both poles, past the domain of the sphere. The skin fails, and the
    // solid is taken by its pieces.
    for distance in [31.0, 42.0] {
        as_general("report", "y", Part::Side, distance);
        as_general("report", "x", Part::Side, distance);
    }
}

#[test]
fn the_circle_of_the_start_of_a_column_through_the_poles_of_a_ball_carries_no_shape_at_them() {
    // A column wider than the ball, whose start lies in the plane through the poles: the circle of the start is
    // split at the poles. The side narrowed by 12 moves the corners of the cap past the poles: the edges from them to
    // the poles are drawn to points, and the skin builds. The sphere shrunk by 8 lies inside the side: the cap is a
    // lens whose side along the start runs through the poles, and the column is closed by its own faces.
    for (part, distance) in [
        (Part::Side, -12.0),
        (Part::Side, -31.0),
        (Part::Sphere, -8.0),
        (Part::Sphere, 17.0),
        (Part::Start, 4.0),
        (Part::End, -42.0),
    ] {
        as_general("wide", "y", part, distance);
        as_general("wide", "x", part, distance);
    }
}

#[test]
fn an_edge_that_runs_on_beyond_its_old_end_holds_its_lanes_there_within_its_tolerance() {
    // The side of a column standing off the centre of a ball grown by 8: the circle in which the start of the column
    // cuts the ball, an edge between two faces that keep their places, runs on beyond its old start to the corner of
    // the grown side. The curve of its lane on the sphere, run on past its data, parts from the circle there by more
    // than the tolerance the edge had, which the new edge takes over.
    as_general("off-centre", "oblique", Part::Side, 8.0);
}

/// The outcome of the case of the sweep in the layout `layout`, turned by `turn`, with the edges of the round set
/// `rounds` rounded by the radius of the sweep: the face `part` moved by `distance`.
fn rounded_outcome(layout: &str, turn: &str, rounds: &str, part: Part, distance: f64) -> Outcome {
    let rounds = round_sets()
        .into_iter()
        .find(|(name, _)| *name == rounds)
        .expect("a round set of the sweep")
        .1;
    run(&Case {
        rounds,
        radius: ROUND_RADIUS,
        ..sweep_case(layout, turn, part, distance)
    })
}

#[test]
fn a_ball_beside_a_wide_column_through_its_poles_moves_as_it_does_with_its_poles_elsewhere() {
    // The start of a column wider than the ball lies in the plane through the poles of the ball when turned by y or
    // x, and the circle in which it cuts the sphere is split at the poles; turned by z, the poles lie elsewhere and
    // the circle is one edge. The rounds between the ball and the column are taken out and built again, which brings
    // the edges back with other IDs and curves than the solid built sharp. Each case gives the solids of its general
    // case in every orientation, as it does turned by z: the cap of the ball outside the column is a lens whose side
    // along the start runs through the poles and closes on the arc where the side and the start meet beside it.
    let cases = [
        ("sphere-side", Part::Sphere, -8.0),
        ("sphere-side", Part::Sphere, 17.0),
        ("sphere-side", Part::Side, 8.0),
        ("sphere-start", Part::Sphere, -23.0),
        ("sphere-column", Part::Sphere, -8.0),
        ("sphere-column", Part::Start, -12.0),
    ];
    for turn in ["z", "y", "x"] {
        for (rounds, part, distance) in cases {
            let outcome = rounded_outcome("wide", turn, rounds, part, distance);
            assert!(
                outcome.passes() && !matches!(outcome, Outcome::BothFail(..)),
                "wide {turn} {rounds} {part:?} {distance}: {} {}",
                outcome.kind(),
                outcome.detail()
            );
        }
    }
}

#[test]
fn the_circle_of_a_start_moved_off_the_poles_of_a_ball_is_one_edge_again() {
    // Turned by y, the start of the column moved by 12 no longer passes the poles of the ball: the vertices that split
    // the circle there carry no shape and nothing needs them, and the circle is one edge, as the solid built with the
    // start moved has it. Moved by a tenth, the circle still passes beside the poles and is one edge as well.
    for distance in [-12.0, -0.1, 4.0] {
        as_general("wide", "y", Part::Start, distance);
    }
}

#[test]
fn an_edge_that_keeps_a_short_part_of_a_closed_branch_runs_less_than_a_turn() {
    // A round left in the solid meets the ball in edges on the closed curve where the ball cuts its torus. Grown by
    // 12, the ball takes most of that curve: each edge keeps a short part of the old one, beside the place it was
    // followed from, and runs from its new start to its new end less than a turn, not once around and on. The other
    // cases have edges of the same kind, on the rounds of the side, the start or the end left in.
    let cases = [
        ("off-centre", "z", "side-start", Part::Sphere, 12.0),
        ("off-centre", "z", "side-start", Part::Sphere, 17.0),
        ("off-centre", "z", "sphere-start", Part::Side, 12.0),
        ("wide", "z", "sphere-side", Part::Start, -8.0),
        ("ball-on-rim", "z", "sphere-end", Part::Side, -8.0),
        ("ball-on-rim", "y", "sphere-side", Part::End, -12.0),
    ];
    for (layout, turn, rounds, part, distance) in cases {
        let outcome = rounded_outcome(layout, turn, rounds, part, distance);
        assert!(
            outcome.passes() && !matches!(outcome, Outcome::BothFail(..)),
            "{layout} {turn} {rounds} {part:?} {distance}: {} {}",
            outcome.kind(),
            outcome.detail()
        );
    }
}

/// Layouts of the fuzz of the sweep (`local_sweep_tests::fuzz`), by seed and number: a thin column whose end rim the
/// ball crosses (1/16), a column whose end and side the ball pokes out through (1/13), a column that starts in the
/// ball (2/182), a thin column on a ball that it leaves where its side moves in far enough (1/98).
fn fuzz_layout(name: &str) -> crate::local_sweep_tests::Layout {
    let v = Vec3::new;
    let (centre, radius, start, along, seam, width, length) = match name {
        "1/16" => (
            v(-12.08404603262626, 71.20280439695388, -24.534215321292933),
            15.407265303090902,
            v(10.777914067408311, -9.81312166790758, 14.195440035520505),
            v(-0.3457628566551622, 0.8298000104728536, -0.4380410820652714),
            v(-0.8045873319050423, -0.502391636520581, -0.31660996334938313),
            4.66114084398799,
            82.47160694650614,
        ),
        "1/13" => (
            v(-3.7604274797860286, -31.37809363288467, -13.586929546530774),
            21.21381591626849,
            v(7.915018545866754, -3.94541039631531, -5.872517777400933),
            v(-0.47431071363560745, -0.8529269947154103, 0.21804790440685126),
            v(-0.19782951787762654, -0.1380828140761782, -0.9704620643348764),
            16.86448128009365,
            41.899862308865615,
        ),
        "2/182" => (
            v(-21.778236761175208, 9.639433267942598, -17.884862070159166),
            23.5528356593263,
            v(-10.213237146828774, 7.435898861178419, -19.277388761470426),
            v(-0.7557099019914973, 0.14106671108605914, -0.6395332102833782),
            v(-0.5177727335636183, 0.4692574393860151, 0.7153382779908668),
            7.472224390442694,
            31.296333670543767,
        ),
        _ => panic!("a layout of the fuzz named here"),
    };
    crate::local_sweep_tests::Layout {
        centre,
        radius,
        start,
        along,
        seam,
        width,
        length,
    }
}

#[test]
fn the_edge_drawn_between_the_faces_around_a_lens_runs_along_their_branch_between_its_vertices() {
    // The lens of the ball where it covers a part of the rim of the end of a column: where a decomposition takes the
    // ball away and closes the column by its own faces, the two edges of the lens are drawn into one between the end
    // and the side, the hidden arc of the rim, 200° of the circle and far beyond the boxes of the lens. Each case
    // gives the solids of its general case.
    for (layout, part, distance) in [
        ("1/16", Part::Side, 5.431),
        ("1/16", Part::Sphere, 16.433),
        ("1/16", Part::End, 25.807),
        ("1/13", Part::End, 8.596),
    ] {
        let outcome = run(&Case {
            layout: fuzz_layout(layout),
            rounds: Vec::new(),
            radius: 0.0,
            part,
            distance,
        });
        assert!(
            matches!(outcome, Outcome::Same),
            "{layout} {part:?} {distance}: {} {}",
            outcome.kind(),
            outcome.detail()
        );
    }
}

#[test]
fn a_patch_whose_face_would_bound_no_region_fails() {
    // The column of 2/182 starts in the ball: taken away, the ball leaves the side of the column open below. The edge
    // drawn between the end and the side over the lens of the ball closes the rim of the end, and the side would wind
    // around its cylinder down to no end: the patch fails, as no patch closes the column by its own faces.
    let layout = fuzz_layout("2/182");
    let mut world = World::new();
    let body = layout.united(&mut world).expect("the ball and the column unite")[0];
    let ball: Vec<FaceId> = world
        .body(body)
        .faces()
        .filter(|f| matches!(f.surface(), pm_geometry::Surface::Sphere(_)))
        .map(|f| f.id())
        .collect();
    let failed = crate::patch::patched_beside(&mut world, &ball).err();
    assert!(
        matches!(failed, Some(crate::patch::PatchError::Skin(SkinError::LoopsPass(_)))),
        "{failed:?}"
    );
}

#[test]
fn a_column_or_a_tube_whose_top_moves_onto_its_bottom_is_gone_as_past_it() {
    // The column of radius 5 and height 10: its top moved down by its height lies on its bottom, facing the other
    // side. The side keeps no region, and the two enclose nothing between them: nothing is left, as where the top
    // has passed the bottom (by 10.1); by 9.9 a disc 0.1 thick is left. The same from the bottom, and for a tube,
    // whose bore vanishes with its side.
    let mut world = World::new();
    let lone = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
    let outer = column(&mut world, 2, 100.0, 0.0, 5.0, 0.0, 10.0);
    let bore = column(&mut world, 3, 100.0, 0.0, 2.0, -1.0, 12.0);
    let tube = world.boolean(outer, &[bore], BoolOp::Subtract).expect("a tube").bodies[0];
    for (body, area) in [(lone, 25.0 * PI), (tube, 21.0 * PI)] {
        for normal in [Vec3::Z, -Vec3::Z] {
            let end = facing(&world, body, normal);
            let thin = moved(&mut world, body, &[end], -9.9).expect("a thin disc");
            assert!(near(volume_of_one(&world, &thin), 0.1 * area));
            for distance in [-10.0, -10.1] {
                let gone = moved(&mut world, body, &[end], distance).expect("nothing is left");
                assert!(gone.is_empty(), "{normal:?} {distance}: {:?}", census(&world, &gone));
            }
        }
    }
}

/// The volume of the spool of [`a_flange_grown_into_the_flange_below_it_is_one_solid_with_it`] whose upper flange, of
/// the radius `radius`, begins at the height `under`: the lower flange, the upper one down to its top where it
/// reaches below that, the neck between them where it does not, and what the upper flange covers beside and below the
/// lower one.
fn spool_volume(radius: f64, under: f64) -> f64 {
    let (lower, upper) = (100.0 * PI * 5.0, radius * radius * PI * (13.0 - under.max(5.0)));
    let neck = 9.0 * PI * (under - 5.0).max(0.0);
    let beside = (radius * radius - 100.0).max(0.0) * PI * (5.0 - under.clamp(0.0, 5.0));
    let below = radius * radius * PI * (-under).max(0.0);
    lower + upper + neck + beside + below
}

#[test]
fn a_flange_grown_into_the_flange_below_it_is_one_solid_with_it() {
    // A spool about the z axis: a flange of radius 10 from 0 to 5, a neck of radius 3 up to 8 and a flange from 8 to
    // 13, of the radius of the lower one, a smaller and a larger one. The underside of the upper flange moved out of
    // the material comes down: by less than 3 the neck is shorter; by 3 it lies on the top of the lower flange,
    // facing it, and by more inside it or below it. The neck keeps no region, and without it the two flanges are two
    // shells that run into each other; where the radii are equal no face of the one cuts a face of the other. The
    // general case is the union of the lower flange with the upper one grown: one solid of one shell, of the volume
    // of the union.
    for radius in [10.0, 8.0, 12.0] {
        let mut world = World::new();
        let lower = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 5.0);
        let neck = column(&mut world, 2, 0.0, 0.0, 3.0, 5.0, 3.0);
        let upper = column(&mut world, 3, 0.0, 0.0, radius, 8.0, 5.0);
        let spool = world
            .boolean(lower, &[neck, upper], BoolOp::Unite)
            .expect("a spool")
            .bodies[0];
        let under = world
            .body(spool)
            .faces()
            .find(|f| f.normal(f.inner_point()).coincides(-Vec3::Z, 1e-9) && f.loops().count() == 2)
            .expect("the underside of the upper flange")
            .id();
        for distance in [-2.0, 2.9, 3.0, 3.1, 5.0, 9.0] {
            let made = moved(&mut world, spool, &[under], distance).expect("a spool or a column");
            assert_eq!(made.len(), 1, "{radius} {distance}: {:?}", census(&world, &made));
            assert_eq!(world.body(made[0]).shells().count(), 1, "{radius} {distance}");
            let (volume, expected) = (volume_of_one(&world, &made), spool_volume(radius, 8.0 - distance));
            assert!(near(volume, expected), "{radius} {distance}: {volume} for {expected}");
        }
    }
}

#[test]
fn a_solid_with_a_cavity_keeps_it_beside_a_moved_face_and_opens_it_where_the_face_cuts_it() {
    // The block 40 × 40 × 40 with a ball of radius 5 about its middle taken out of it: a solid of two shells. Its top
    // raised by 5, the cavity stays: the skin holds, and the boolean that combines its shells finds the cavity inside
    // the block as it was. Lowered by 18 to z = 22 the top cuts the cavity, whose cap above it, 3 high, is gone: the
    // block less what is left of the ball.
    let mut world = World::new();
    let outer = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 40.0));
    let hollow = ball(&mut world, 2, Vec3::new(20.0, 20.0, 20.0), 5.0);
    let body = world
        .boolean(outer, &[hollow], BoolOp::Subtract)
        .expect("a cavity")
        .bodies[0];
    assert_eq!(world.body(body).shells().count(), 2);
    let top = facing(&world, body, Vec3::Z);
    let ball_volume = 4.0 / 3.0 * PI * 125.0;
    let raised = moved(&mut world, body, &[top], 5.0).expect("a higher block");
    assert_eq!(raised.len(), 1);
    assert_eq!(world.body(raised[0]).shells().count(), 2);
    assert!(near(volume_of_one(&world, &raised), 72000.0 - ball_volume));
    let cap = PI * 9.0 * (15.0 - 3.0) / 3.0;
    let opened = moved(&mut world, body, &[top], -18.0).expect("an opened cavity");
    assert_eq!(opened.len(), 1);
    assert_eq!(world.body(opened[0]).shells().count(), 1);
    assert!(near(volume_of_one(&world, &opened), 35200.0 - (ball_volume - cap)));
}

#[test]
fn the_end_of_a_column_moved_into_a_block_lets_the_round_beside_it_run_over_the_whole_edge() {
    // The layout of report 2026-12-11-170200: the column along the bottom of the block reaches 32 out of its side at
    // x = 42 and cuts the edge of the bottom there in two, each part rounded with 18. The end moved in by 36 to x = 38:
    // the column no longer reaches the edge, and the two parts of the bottom are one face. Named alike, the two rounds
    // are one blend that runs over the whole edge; named apart, as the feature that cut the bottom names its parts, the
    // face carries the name of one of them, whose round runs over the whole edge, and the other is gone with the name
    // of its support. Both are the general case: the block with the column up to 38, its edge rounded.
    let mut general = World::new();
    let body = crate::blend_tests::block_with_a_column_along_its_bottom(&mut general, 38.0);
    let edge = crate::blend_tests::edge_between(&general, body, Vec3::new(42.0, 0.0, 0.0), Vec3::new(42.0, 80.0, 0.0));
    crate::blend_tests::fillet(&mut general, body, &[(vec![edge], 18.0)]).expect("the edge rounded");
    let expected = census(&general, &[body]);
    for apart in [false, true] {
        let mut world = World::new();
        let body = crate::blend_tests::block_with_a_column_along_its_bottom(&mut world, 74.0);
        let on_edge = |p: Vec3| near(p.x, 42.0) && near(p.z, 0.0);
        let parts: Vec<pm_topology::EdgeId> = world
            .body(body)
            .edges()
            .filter(|e| matches!(e.curve(), Curve::Line(_)))
            .filter(|e| e.start().is_some_and(|v| on_edge(v.point())) && e.end().is_some_and(|v| on_edge(v.point())))
            .map(|e| e.id())
            .collect();
        assert_eq!(parts.len(), 2, "the edge cut in two by the column");
        if apart {
            let beyond = world
                .body(body)
                .faces()
                .find(|f| {
                    let p = f.point(f.inner_point());
                    near(p.z, 0.0) && p.y > 40.0
                })
                .map(|f| f.id())
                .expect("the part of the bottom beyond the column");
            world.face_mut(beyond).set_name(name(Token::Side, 7));
        }
        crate::blend_tests::fillet(&mut world, body, &[(parts, 18.0)]).expect("both parts rounded");
        name_all(&mut world);
        let end = world
            .body(body)
            .faces()
            .find(|f| near(f.point(f.inner_point()).x, 74.0))
            .map(|f| f.id())
            .expect("the end of the column");
        let result = world
            .local_operation(body, &[end], |_| FaceImage::offset(-36.0), keep)
            .unwrap_or_else(|error| panic!("named apart {apart}: {error:?}"));
        let [moved] = result[..] else {
            panic!("named apart {apart}: one solid, got {result:?}");
        };
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(moved)), vec![], "named apart {apart}");
        assert!(
            !crate::boolean_tests::has_faces_side_by_side(&world, moved),
            "named apart {apart}"
        );
        let got = census(&world, &result);
        assert_eq!(
            (got[0].0, got[0].1, got[0].2),
            (expected[0].0, expected[0].1, expected[0].2),
            "named apart {apart}"
        );
        assert!(
            (got[0].3 - expected[0].3).abs() < 1e-6 * expected[0].3,
            "named apart {apart}: {got:?} against {expected:?}"
        );
    }
}
