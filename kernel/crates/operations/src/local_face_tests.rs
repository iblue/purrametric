//! Tests of local operations on solids through [`crate::OperationsWorld::offset_solid`]: chosen faces moved along their
//! normals, every other face at rest, with the volumes by hand.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Circle, Curve, Frame};
use pm_naming::{Name, NameBody, Token};
use pm_numerics::{Vec3, acos, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, Direction, FaceId, World};

use crate::blend_tests::chamfered_hole;
use crate::boolean_tests::{block, column, extruded, extruded_from, name_all};
use crate::prelude::*;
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
fn moved(world: &mut World, body: BodyId, chosen: &[FaceId], distance: f64) -> Result<Vec<BodyId>, SolidOffsetError> {
    name_all(world);
    let result = world.offset_solid(
        body,
        |face| {
            if chosen.contains(&face) {
                FaceImage::offset(distance)
            } else {
                FaceImage::identity()
            }
        },
        |cell| match cell {
            SkinCell::Body => name(Token::Body, 9),
            SkinCell::Face(_, source) => Name::created(name(Token::MoveFace, 9), Token::Offset, vec![source.clone()]),
            SkinCell::Step(_, source) => Name::created(
                name(Token::MoveFace, 9),
                Token::Side,
                source.into_iter().cloned().collect(),
            ),
        },
    )?;
    name_all(world);
    for &made in &result {
        assert_eq!(world.body(made).kind(), BodyKind::Solid);
        assert_eq!(world.deep_check(Some(made)), vec![], "the full check");
    }
    Ok(result)
}

/// The volume of the one solid of `bodies`.
fn volume_of_one(world: &World, bodies: &[BodyId]) -> f64 {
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
fn holed(world: &mut World, x: f64, y: f64, bottom: f64) -> (BodyId, FaceId) {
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
fn the_wall_of_a_hole_moved_out_of_the_material_narrows_it_and_fails_where_it_would_close() {
    // The block 40 × 40 × 20 with a through hole of radius 5: its wall moved by 1 along its normal, into the hole,
    // leaves the radius 4. By 5 and by 6 the hole would close, which the skin does not build: the wall is named.
    let mut world = World::new();
    let (body, wall) = holed(&mut world, 20.0, 20.0, -1.0);
    let result = moved(&mut world, body, &[wall], 1.0).expect("a hole narrows");
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, 32000.0 - 320.0 * PI), "{volume}");
    for distance in [5.0, 6.0] {
        let failed = moved(&mut world, body, &[wall], distance);
        assert_eq!(
            failed,
            Err(SolidOffsetError::Skin(SkinError::SurfaceEnds(wall))),
            "{distance}"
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
fn a_plate_whose_top_moves_through_its_bottom_collapses() {
    // The plate 40 × 40 × 2, its top moved down by 3: by the rule nothing is left, which the skin does not build.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 2.0));
    let top = facing(&world, body, Vec3::Z);
    let failed = moved(&mut world, body, &[top], -3.0);
    assert!(
        matches!(failed, Err(SolidOffsetError::Skin(SkinError::Collapses(_)))),
        "{failed:?}"
    );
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
