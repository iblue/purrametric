//! Tests of faces of solids moved by a similarity ([`crate::OperationsWorld::move_faces`]), with the volumes by hand:
//! a face moves by what the motion does to its surface as a set, and stays where the motion slides the surface along
//! itself.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::Surface;
use pm_naming::{Name, Token};
use pm_numerics::{Transform, Vec3, cos, sin, sqrt, tan};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, BodyId, BodyKind, FaceId, World};

use crate::boolean_tests::{ball, block, name_all};
use crate::draft_tests::spline_wall;
use crate::local::tests::rounded_block;
use crate::local_face_tests::holed;
use crate::prelude::*;
use crate::{BoolOp, LocalOperationError, MoveFacesError, SkinCell};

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

/// The faces `chosen` of the solid `body` moved by `motion` and offset by `distance`; each result checked. Every face
/// keeps its name, a step face is named `Side`.
fn moved(
    world: &mut World,
    body: BodyId,
    chosen: &[FaceId],
    motion: &Transform,
    distance: f64,
) -> Result<Option<Vec<BodyId>>, MoveFacesError> {
    name_all(world);
    let result = world.move_faces(body, chosen, motion, distance, |cell| match cell {
        SkinCell::Body => name(Token::Body, 9),
        SkinCell::Face(_, source) => source.clone(),
        SkinCell::Step(_, source) => Name::created(
            name(Token::MoveFace, 9),
            Token::Side,
            source.into_iter().cloned().collect(),
        ),
    })?;
    name_all(world);
    for &made in result.iter().flatten() {
        assert_eq!(world.body(made).kind(), BodyKind::Solid);
        assert_eq!(world.deep_check(Some(made)), vec![], "the full check");
    }
    Ok(result)
}

/// The volume of the one solid a motion made.
fn volume_of_one(world: &World, bodies: &Option<Vec<BodyId>>) -> f64 {
    let Some([one]) = bodies.as_deref() else {
        panic!("one solid, got {bodies:?}");
    };
    world.body(*one).mass_properties(1e-9).expect("converges").volume
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

fn shift(x: f64, y: f64, z: f64) -> Transform {
    Transform::from_translation(Vec3::new(x, y, z))
}

#[test]
fn a_plane_face_moves_by_the_part_of_a_shift_along_its_normal_and_by_its_offset() {
    // The block 20 × 10 × 10. Its top shifted askew moves by the 5 along its normal: 20 × 10 × 15. Shifted down by 5
    // and offset by 2 it lies at 7. Shifted in its plane and offset by 5 it stays on its surface, at 15.
    for (motion, distance, expected) in [
        (shift(3.0, -2.0, 5.0), 0.0, 3000.0),
        (shift(3.0, -2.0, -5.0), 2.0, 1400.0),
        (shift(3.0, -2.0, 0.0), 5.0, 3000.0),
    ] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
        let top = facing(&world, body, Vec3::Z);
        let result = moved(&mut world, body, &[top], &motion, distance).expect("a block has the move");
        let volume = volume_of_one(&world, &result);
        assert!(near(volume, expected), "{motion:?}: {volume}");
        assert_eq!(world.body(result.expect("it moves")[0]).faces().count(), 6);
    }
}

#[test]
fn a_motion_that_slides_the_surface_of_a_face_along_itself_changes_nothing() {
    // The top of a block: a shift in its plane, a turn about its normal through a point beside it, a scaling about a
    // point of its plane.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
    let top = facing(&world, body, Vec3::Z);
    let slide = shift(3.0, -2.0, 0.0)
        .then(&Transform::from_rotation_about(
            Vec3::new(40.0, 1.0, 10.0),
            Vec3::Z,
            0.8,
        ))
        .then(&Transform::from_scale_about(Vec3::new(-7.0, 3.0, 10.0), 2.5));
    assert_eq!(moved(&mut world, body, &[top], &slide, 0.0), Ok(None));
    // The wall of a hole about the vertical axis through (20, 20): a shift along the axis and a turn about it.
    let mut world = World::new();
    let (body, wall) = holed(&mut world, 20.0, 20.0, -1.0);
    let slide = shift(0.0, 0.0, 7.0).then(&Transform::from_rotation_about(
        Vec3::new(20.0, 20.0, 0.0),
        Vec3::Z,
        1.1,
    ));
    assert_eq!(moved(&mut world, body, &[wall], &slide, 0.0), Ok(None));
    // A ball: a turn about an axis through its centre.
    let mut world = World::new();
    let centre = Vec3::new(1.0, 2.0, 3.0);
    let body = ball(&mut world, 1, centre, 10.0);
    let face = world.body(body).faces().next().expect("the sphere").id();
    let slide = Transform::from_rotation_about(centre, Vec3::new(1.0, -1.0, 0.5), 0.9);
    assert_eq!(moved(&mut world, body, &[face], &slide, 0.0), Ok(None));
}

#[test]
fn a_plane_face_turned_about_an_axis_in_it_tilts_about_that_axis() {
    // The top of the block 20 × 10 × 10 turned by θ about the line along y through its middle (10, 5, 10): the plane
    // z = 10 − tan θ · (x − 10), under which the block keeps its volume 2000; its highest edge lies at x = 0, at
    // 10 + 10 · tan θ.
    let angle = 0.2;
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
    let top = facing(&world, body, Vec3::Z);
    let turn = Transform::from_rotation_about(Vec3::new(10.0, 5.0, 10.0), Vec3::Y, angle);
    let result = moved(&mut world, body, &[top], &turn, 0.0).expect("a wedge on a block");
    assert!(near(volume_of_one(&world, &result), 2000.0));
    let made = result.expect("it moves")[0];
    assert_eq!(world.body(made).faces().count(), 6);
    let tilted = facing(&world, made, Vec3::new(sin(angle), 0.0, cos(angle)));
    let highest = world
        .face(tilted)
        .edges()
        .flat_map(|edge| edge.vertices())
        .map(|vertex| vertex.point().z)
        .fold(0.0, f64::max);
    assert!(near(highest, 10.0 + 10.0 * tan(angle)), "{highest}");
    // The same turn about a point above the block: the plane also moves along its normal, by what the turn lifts the
    // middle of the top.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
    let top = facing(&world, body, Vec3::Z);
    let turn = Transform::from_rotation_about(Vec3::new(10.0, 5.0, 13.0), Vec3::Y, angle);
    let result = moved(&mut world, body, &[top], &turn, 0.0).expect("a wedge on a block");
    // The middle (10, 5, 10) goes to (10 − 3 sin θ, 5, 13 − 3 cos θ); the plane through it is at x = 10 at the height
    // 13 − 3 cos θ − 3 sin θ tan θ = 13 − 3 / cos θ.
    assert!(near(volume_of_one(&world, &result), 200.0 * (13.0 - 3.0 / cos(angle))));
}

#[test]
fn the_wall_of_a_hole_scaled_about_a_point_of_its_axis_changes_its_radius_and_shifted_across_moves() {
    // The block 40 × 40 × 20 with a through hole of radius 5 about the vertical axis through (20, 20). Scaled by 0.8
    // about a point of the axis the wall has the radius 4: 32000 − 320π.
    let mut world = World::new();
    let (body, wall) = holed(&mut world, 20.0, 20.0, -1.0);
    let scale = Transform::from_scale_about(Vec3::new(20.0, 20.0, 3.0), 0.8);
    let result = moved(&mut world, body, &[wall], &scale, 0.0).expect("a narrower hole");
    assert!(near(volume_of_one(&world, &result), 32000.0 - 320.0 * PI));
    // Shifted by (3, 0, 7) the hole stands about the axis through (23, 20), as wide as before.
    let mut world = World::new();
    let (body, wall) = holed(&mut world, 20.0, 20.0, -1.0);
    let wall_name = world.face(wall).name().clone();
    let result = moved(&mut world, body, &[wall], &shift(3.0, 0.0, 7.0), 0.0).expect("the hole moved");
    assert!(near(volume_of_one(&world, &result), 32000.0 - 500.0 * PI));
    let made = result.expect("it moves")[0];
    let moved_wall = world
        .body(made)
        .faces()
        .find(|f| *f.name() == wall_name)
        .expect("the wall");
    let Surface::Cylinder(cylinder) = moved_wall.surface() else {
        panic!("the wall stays a cylinder");
    };
    let origin = cylinder.frame().origin();
    assert!(near(origin.x, 23.0) && near(origin.y, 20.0) && near(cylinder.radius(), 5.0));
}

#[test]
fn a_ball_scaled_about_its_centre_grows_and_shifted_moves() {
    let centre = Vec3::new(1.0, 2.0, 3.0);
    let mut world = World::new();
    let body = ball(&mut world, 1, centre, 10.0);
    let face = world.body(body).faces().next().expect("the sphere").id();
    let scale = Transform::from_scale_about(centre, 1.5);
    let result = moved(&mut world, body, &[face], &scale, 0.0).expect("a larger ball");
    assert!(near(volume_of_one(&world, &result), 4.0 / 3.0 * PI * 3375.0));
    let mut world = World::new();
    let body = ball(&mut world, 1, centre, 10.0);
    let face = world.body(body).faces().next().expect("the sphere").id();
    let result = moved(&mut world, body, &[face], &shift(5.0, 0.0, 0.0), 0.0).expect("the ball moved");
    assert!(near(volume_of_one(&world, &result), 4.0 / 3.0 * PI * 1000.0));
    let made = result.expect("it moves")[0];
    let Surface::Sphere(sphere) = world.body(made).faces().next().expect("the sphere").surface() else {
        panic!("the ball stays a ball");
    };
    assert!(sphere.frame().origin().dist(Vec3::new(6.0, 2.0, 3.0)) < 1e-9);
}

#[test]
fn the_sides_of_a_block_scaled_about_their_middle_move_apart() {
    // The four sides of the block 20 × 10 × 10 scaled by 1.5 about its middle: 30 × 15 × 10.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
    let sides = [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y].map(|normal| facing(&world, body, normal));
    let scale = Transform::from_scale_about(Vec3::new(10.0, 5.0, 5.0), 1.5);
    let result = moved(&mut world, body, &sides, &scale, 0.0).expect("a wider block");
    assert!(near(volume_of_one(&world, &result), 4500.0));
}

#[test]
fn a_round_beside_a_moved_face_is_built_again_and_alone_changes_nothing() {
    // The block 40 × 40 × 20 whose vertical edge at (40, 40) a blend rounds by 5. A side beside the round shifted by 1
    // along its normal (and by more in its plane, which moves nothing): the block is 41 wide there, and the round is
    // built again with its radius, 25 (1 − π/4) · 20 less than the sharp block.
    let mut world = World::new();
    let (body, round, side) = rounded_block(&mut world);
    let round_name = world.face(round).name().clone();
    let normal = world.face(side).normal(world.face(side).inner_point());
    let along = Transform::from_translation(normal + Vec3::Z * 4.0);
    let result = moved(&mut world, body, &[side], &along, 0.0).expect("the round follows");
    assert!(near(volume_of_one(&world, &result), 32800.0 - 500.0 * (1.0 - PI / 4.0)));
    let made = result.expect("it moves")[0];
    let rebuilt = world
        .body(made)
        .faces()
        .find(|f| *f.name() == round_name)
        .expect("the round under its name");
    let Some(BlendKind::Section(section, _)) = rebuilt.blend() else {
        panic!("the round is a blend: {:?}", rebuilt.blend());
    };
    assert_eq!(section.constant_size(), Some(5.0));
    // The round alone has no image of its own; it follows the faces it stands on, none of which is chosen.
    let mut world = World::new();
    let (body, round, _) = rounded_block(&mut world);
    let alone = moved(&mut world, body, &[round], &shift(1.0, 1.0, 0.0), 0.0);
    assert_eq!(alone, Err(MoveFacesError::Offset(LocalOperationError::OnlyBlends)));
}

/// The one face of `body` whose surface `is` tells.
fn face_on(world: &World, body: BodyId, is: impl Fn(&Surface) -> bool) -> FaceId {
    let on: Vec<FaceId> = world
        .body(body)
        .faces()
        .filter(|face| is(face.surface()))
        .map(|face| face.id())
        .collect();
    assert_eq!(on.len(), 1, "one face");
    on[0]
}

#[test]
fn a_wall_over_a_spline_goes_with_its_section_shifted_and_scaled() {
    // The wall over a spline from (30, 20) to (0, 20), symmetric about x = 15, extruded 15 up. Shifted by 2 across, the
    // profile gains 30 × 2. Scaled by 2 about the origin, the part of the spline over 0 ≤ x ≤ 15 stands over the whole
    // width of 30: half the profile, four times as large.
    let height = 15.0;
    let extruded = |surface: &Surface| matches!(surface, Surface::Extrusion(_));
    let wall = || {
        let mut world = World::new();
        let body = spline_wall(&mut world, height);
        let face = face_on(&world, body, extruded);
        (world, body, face)
    };
    let (mut world, body, face) = wall();
    let before = world.body(body).mass_properties(1e-9).expect("converges").volume;
    let shifted = moved(&mut world, body, &[face], &shift(0.0, 2.0, 0.0), 0.0).expect("the wall moved");
    assert!(near(volume_of_one(&world, &shifted), before + 60.0 * height));
    let (mut world, body, face) = wall();
    let scaled = moved(&mut world, body, &[face], &Transform::from_scale(2.0), 0.0).expect("the wall scaled");
    assert!(near(volume_of_one(&world, &scaled), 2.0 * before));
}

#[test]
fn a_wall_whose_surface_has_a_length_for_a_parameter_has_no_image_under_a_scaling() {
    // The wall over the spline moved out by 1 lies on the offset of the extrusion, which knows no slide along the
    // direction: scaled, the length along it would be another parameter. A shift carries it.
    let mut world = World::new();
    let body = spline_wall(&mut world, 15.0);
    let wall = face_on(&world, body, |surface| matches!(surface, Surface::Extrusion(_)));
    let out = moved(&mut world, body, &[wall], &Transform::IDENTITY, 1.0).expect("the wall moved out");
    let body = out.expect("it moves")[0];
    let wall = face_on(&world, body, |surface| matches!(surface, Surface::Offset(_)));
    let scaled = moved(&mut world, body, &[wall], &Transform::from_scale(2.0), 0.0);
    assert_eq!(scaled, Err(MoveFacesError::NoImage(wall)));
    let shifted = moved(&mut world, body, &[wall], &shift(0.0, 2.0, 0.0), 0.0).expect("a shift");
    assert!(shifted.is_some());
}

#[test]
fn a_plane_face_turned_parallel_to_its_neighbours_meets_them_no_more() {
    // The side at x = 80 of a block of 80 x 70 x 40, turned about the vertical through its middle by the angle a:
    // its plane runs through that axis, and it cuts the top view of the block to the part of x <= 80 - (y - 35) tan a.
    // Up to the angle at which it runs through the far corner of the side at y = 70 that is half of the block either
    // way, the area 80 * 70; beyond it the side at y = 70 is gone and the top view is the triangle between the sides
    // at x = 0 and y = 0 and the plane. At a quarter turn the plane is parallel to the sides at y = 0 and y = 70:
    // the edges towards it meet it nowhere, and the motion fails at once, whichever way and about whichever axis.
    let turned = |axis: Vec3, degrees: f64| {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(80.0, 70.0, 40.0));
        let side = facing(&world, body, Vec3::X);
        let motion = Transform::from_rotation_about(Vec3::new(80.0, 35.0, 20.0), axis, degrees.to_radians());
        let result = moved(&mut world, body, &[side], &motion, 0.0);
        result.map(|made| volume_of_one(&world, &made))
    };
    assert!(near(turned(Vec3::Z, 60.0).expect("a solid"), 80.0 * 70.0 * 40.0));
    for degrees in [70.0f64, 80.0, 89.0] {
        let slope = tan(degrees.to_radians());
        let area = 0.5 * (80.0 + 35.0 * slope) * (35.0 + 80.0 / slope);
        let volume = turned(Vec3::Z, degrees).expect("a solid");
        assert!((volume - area * 40.0).abs() < 1e-9 * area * 40.0, "{degrees}: {volume}");
    }
    for (axis, degrees) in [(Vec3::Z, 90.0), (Vec3::Z, -90.0), (Vec3::Y, 90.0), (Vec3::Y, -90.0)] {
        assert!(
            matches!(
                turned(axis, degrees),
                Err(MoveFacesError::Offset(LocalOperationError::Offset(_)))
            ),
            "{axis:?} {degrees}"
        );
    }
}

#[test]
fn a_face_tilted_until_it_cuts_off_a_corner_becomes_the_neighbour_of_the_face_across_it() {
    // The bottom of the block 40 x 40 x 20 turned by the angle a about the line through the origin across the
    // diagonal of the block: it rises along the diagonal, z = k (x + y) with k = tan a / sqrt 2, to 40 k at the two
    // corners beside the diagonal and to 80 k at the corner at its end. While 80 k stays below 20 the block keeps
    // its topology, the volume 20 * 1600 less the wedge k * 64000 under the bottom. Beyond it the vertical edge at
    // (40, 40) has collapsed, with each of its two sides keeping a region: the bottom cuts off that corner and meets
    // the top along the line x + y = 20 / k, an edge of two faces that were not neighbours. The wedge then ends at
    // that line, which gives back k L^3 / 6 for the triangle of legs L = 80 - 20 / k beyond it. The general case is
    // that volume by hand, on both sides of the event.
    let across = Vec3::new(1.0, -1.0, 0.0).normalized().expect("a direction");
    let tilted = |degrees: f64| {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let bottom = facing(&world, body, -Vec3::Z);
        let motion = Transform::from_rotation_about(Vec3::ZERO, across, degrees.to_radians());
        let result = moved(&mut world, body, &[bottom], &motion, 0.0).expect("a solid");
        let made = result.as_ref().expect("it moves")[0];
        let lanes_of = |normal: Vec3| {
            let face = world
                .body(made)
                .faces()
                .find(|f| f.normal(f.inner_point()).coincides(normal, 1e-9))
                .expect("a face of that normal");
            face.lanes().count()
        };
        let counts = (
            world.body(made).faces().count(),
            world.body(made).edges().count(),
            world.body(made).vertices().count(),
            lanes_of(Vec3::Z),
        );
        (volume_of_one(&world, &result), counts)
    };
    let by_hand = |degrees: f64| {
        let k = tan(degrees.to_radians()) / sqrt(2.0);
        let beyond = (80.0 - 20.0 / k).max(0.0);
        20.0 * 1600.0 - k * 64000.0 + k * beyond * beyond * beyond / 6.0
    };
    for degrees in [10.0, 18.0] {
        let (volume, counts) = tilted(degrees);
        assert!((volume - by_hand(degrees)).abs() < 1e-6, "{degrees}: {volume}");
        assert_eq!(counts, (6, 12, 8, 4), "{degrees}");
    }
    for degrees in [21.0, 25.0, 30.0, 34.0] {
        let (volume, counts) = tilted(degrees);
        assert!((volume - by_hand(degrees)).abs() < 1e-6, "{degrees}: {volume}");
        assert_eq!(counts, (6, 12, 8, 5), "{degrees}: the top has an edge with the bottom");
    }
}

#[test]
fn a_side_moved_in_past_a_ball_hidden_in_its_block_lets_the_ball_stand_out_of_it() {
    // The block from the origin to (40, 40, 20) united with the ball of radius 12 about (20, 20, 14), which shows a
    // cap above the top and reaches to x = 8 inside. The side x = 0 moved in by 9: the skin holds and cuts the ball
    // off flush, since nothing the solid shows meets anything anew. The solid is the union of its two pieces, so its
    // image is the union of their images: the block from x = 9 with the whole ball, a cap of the ball standing out of
    // the moved side as an island. Against the same moved in by 5, short of the ball, where the skin is that union.
    let build = |world: &mut World, from_x: f64| {
        let whole = block(world, 1, Vec3::new(from_x, 0.0, 0.0), Vec3::new(40.0, 40.0, 20.0));
        let inside = ball(world, 2, Vec3::new(20.0, 20.0, 14.0), 12.0);
        let done = world.boolean(whole, &[inside], BoolOp::Unite).expect("united");
        world.merge_faces_along(&done.edges);
        name_all(world);
        done.bodies[0]
    };
    let measured = |world: &World, body: BodyId| {
        let solid = world.body(body);
        (
            (solid.faces().count(), solid.edges().count(), solid.vertices().count()),
            solid.mass_properties(1e-9).expect("converges").volume,
        )
    };
    for by in [5.0, 9.0] {
        let mut world = World::new();
        let body = build(&mut world, 0.0);
        let side = facing(&world, body, -Vec3::X);
        let made = moved(
            &mut world,
            body,
            &[side],
            &Transform::from_translation(Vec3::X * by),
            0.0,
        )
        .expect("the side moves")
        .expect("something is left");
        let [one] = made[..] else {
            panic!("{by}: one solid, got {made:?}");
        };
        let mut anew = World::new();
        let general = build(&mut anew, by);
        let (got, expected) = (measured(&world, one), measured(&anew, general));
        assert_eq!(got.0, expected.0, "{by}");
        assert!(
            (got.1 - expected.1).abs() < 1e-6,
            "{by}: {} against {}",
            got.1,
            expected.1
        );
    }
}

/// The plate 144 × 128 × 10 with a slot 116 × 22 through it about (4, 3), turned by `angle` about the vertical through
/// its middle: the plate less the box of the slot, turned.
fn slotted_plate(world: &mut World, angle: f64) -> BodyId {
    let plate = block(world, 1, Vec3::new(-72.0, -64.0, 0.0), Vec3::new(72.0, 64.0, 10.0));
    let slot = block(world, 2, Vec3::new(-54.0, -8.0, -1.0), Vec3::new(62.0, 14.0, 11.0));
    world
        .transform_body(slot, &Transform::from_rotation_about(SLOT_MIDDLE, Vec3::Z, angle))
        .expect("a box turns");
    world
        .boolean(plate, &[slot], BoolOp::Subtract)
        .expect("a slot through the plate")
        .bodies[0]
}

/// The middle of the slot of [`slotted_plate`].
const SLOT_MIDDLE: Vec3 = Vec3::new(4.0, 3.0, 5.0);

#[test]
fn the_walls_of_a_slot_turned_in_their_plate_give_the_slot_cut_turned_at_every_angle() {
    // The four walls of the slot turned about the vertical through its middle, by less than a quarter turn, a quarter
    // turn, more, half a turn (each wall comes to lie where the one across was) and three quarter turns. The general
    // case is the plate with the slot cut turned: the same counts and volume, and every corner of the turned slot a
    // vertex of the solid. The edges between the walls and the top and bottom of the plate turn with the walls, by
    // any angle against where they were.
    let half = Vec3::new(58.0, 11.0, 5.0);
    for degrees in [30.0_f64, 90.0, 135.0, 180.0, 270.0] {
        let angle = degrees.to_radians();
        let turn = Transform::from_rotation_about(SLOT_MIDDLE, Vec3::Z, angle);
        let mut world = World::new();
        let body = slotted_plate(&mut world, 0.0);
        let walls: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|face| {
                let at = face.point(face.inner_point()) - SLOT_MIDDLE;
                at.x.abs() < half.x + 1.0 && at.y.abs() < half.y + 1.0 && face.normal(face.inner_point()).z.abs() < 0.5
            })
            .map(|face| face.id())
            .collect();
        assert_eq!(walls.len(), 4, "the four walls of the slot");
        let result = moved(&mut world, body, &walls, &turn, 0.0).expect("the slot turns");
        let made = result.as_deref().expect("it moves")[0];
        let mut general = World::new();
        let cut = slotted_plate(&mut general, angle);
        let counts = |world: &World, body: BodyId| {
            let body = world.body(body);
            (body.faces().count(), body.edges().count(), body.vertices().count())
        };
        assert_eq!(counts(&world, made), (10, 24, 16), "{degrees}");
        assert_eq!(counts(&world, made), counts(&general, cut), "{degrees}");
        let volume = |world: &World, body: BodyId| world.body(body).mass_properties(1e-9).expect("converges").volume;
        assert!(near(volume(&world, made), volume(&general, cut)), "{degrees}");
        assert!(
            near(volume(&world, made), 144.0 * 128.0 * 10.0 - 116.0 * 22.0 * 10.0),
            "{degrees}"
        );
        for corner in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
            for z in [0.0, 10.0] {
                let at = turn.apply_point(SLOT_MIDDLE + Vec3::new(corner.0 * half.x, corner.1 * half.y, z - 5.0));
                for (world, body) in [(&world, made), (&general, cut)] {
                    assert!(
                        world
                            .body(body)
                            .vertices()
                            .any(|vertex| vertex.point().coincides(at, 1e-9)),
                        "{degrees}: a corner of the turned slot at {at:?}"
                    );
                }
            }
        }
    }
}
