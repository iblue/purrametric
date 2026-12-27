//! Tests of the offset by the arrangement of the raw images: against the skin where that holds, and by the closed form
//! of the volume where the offset changes the topology of the solid.

use pm_geometry::{BlendSection, Frame, Law, Surface};
use pm_naming::Token;
use pm_numerics::{cos, sin, sqrt};
use pm_topology::{BodyRef, LaneRef, LaneSpec, LoopId, LoopRef, LoopSpec};
use std::f64::consts::{PI, TAU};

use super::*;
use crate::align::chained;
use crate::boolean::BoolOp;
use crate::boolean_tests::{ball, block, column, column_on, extruded_from, name_all, prism_at};
use crate::local::tests::{blended, edge};
use crate::prelude::*;
use crate::skin::solid_skin;
use crate::sweep_tests::{by_cell, polygon, y_axis};
use crate::tests::{name, sheet};

/// The face of the loop `l` made anew with that loop from its lane `first` on.
fn begun_at(world: &mut World, l: LoopId, first: usize) {
    let face = world.r#loop(l).face();
    let (id, shell, surface, facing) = (face.id(), face.shell().id(), face.surface().clone(), face.facing());
    let (name, blend) = (face.name().clone(), face.blend().cloned());
    let lanes_of = |of: LoopRef<'_>| {
        let mut lanes: Vec<LaneSpec> = of.lanes().map(|lane| lane.spec()).collect();
        lanes.rotate_left(if of.id() == l { first } else { 0 });
        lanes
    };
    let loops = face.loops().map(|of| LoopSpec {
        lanes: chained(world, &surface, facing, lanes_of(of)),
    });
    let loops = loops.collect();
    world.strip_face(id);
    world.add_face(shell, surface, facing, name, blend, loops);
}

/// What the distance of a face is taken from.
type Distance<'a> = &'a dyn Fn(FaceRef<'_>) -> f64;

/// The names of the faces of the solid for their images.
fn as_before(cell: SkinCell<'_>) -> Name {
    match cell {
        SkinCell::Body => name(Token::Body, 9),
        SkinCell::Face(_, source) => source.clone(),
        SkinCell::Step(..) => name(Token::Side, 9),
    }
}

/// What the offset of every face of `body` by its `distance` along its normals leaves, by the arrangement.
fn arranged_at(world: &mut World, body: BodyId, distance: Distance<'_>) -> Result<Vec<BodyId>, Unarranged> {
    let images = world
        .body(body)
        .faces()
        .map(|face| (face.id(), FaceImage::offset(distance(face))))
        .collect();
    arranged(world, body, &images, &as_before)
}

/// The volume of `body`, to a billionth of it.
fn volume(body: BodyRef<'_>) -> f64 {
    let rough = body.mass_properties(1.0).expect("converges").volume;
    body.mass_properties(1e-9 * rough).expect("converges").volume
}

/// The integral of `f` over [a, b] by Simpson's rule over 512 pieces.
fn simpson(f: &dyn Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    const PIECES: usize = 512;
    let step = (b - a) / PIECES as f64;
    let inner = (1..PIECES).map(|k| if k % 2 == 1 { 4.0 } else { 2.0 } * f(a + step * k as f64));
    (f(a) + inner.sum::<f64>() + f(b)) * step / 3.0
}

/// The distance `t` of the planes that look along `axis` to either side and the distance `other` of every other face.
fn planes_along(axis: Vec3, t: f64, other: f64) -> impl Fn(FaceRef<'_>) -> f64 {
    move |face| match face.surface() {
        Surface::Plane(_) if face.normal(face.uv_box().min).dot(axis).abs() > 0.99 => t,
        _ => other,
    }
}

/// Asserts that the offset of `body` leaves solids of the volumes `volumes`, in any order, valid as a topology.
fn assert_left(world: &mut World, body: BodyId, distance: Distance<'_>, volumes: &[f64]) {
    let left = arranged_at(world, body, distance).expect("an offset");
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let mut found: Vec<f64> = left.iter().map(|&solid| volume(world.body(solid))).collect();
    let mut wanted = volumes.to_vec();
    found.sort_by(f64::total_cmp);
    wanted.sort_by(f64::total_cmp);
    assert_eq!(found.len(), wanted.len(), "{found:?} against {wanted:?}");
    for (found, wanted) in found.into_iter().zip(wanted) {
        assert!((found - wanted).abs() < 1e-6 * wanted, "{found} against {wanted}");
    }
}

/// The corners of a rectangle of 60 by 40.
const PLATE: [(f64, f64); 4] = [(0.0, 0.0), (60.0, 0.0), (60.0, 40.0), (0.0, 40.0)];

/// An L in the plane z = 0, 60 by 50 with arms 10 wide, 30 high.
fn angle(world: &mut World) -> BodyId {
    let corners = [
        (0.0, 0.0),
        (60.0, 0.0),
        (60.0, 10.0),
        (10.0, 10.0),
        (10.0, 50.0),
        (0.0, 50.0),
    ];
    prism_at(world, 1, &corners, 0.0, 30.0)
}

/// A cone about y with its base of radius 2 in the plane y = 0 and its apex at y = 3.
fn cone(world: &mut World) -> BodyId {
    let profile = polygon(&[Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 3.0, 0.0)]);
    let sheet = sheet(world, std::slice::from_ref(&profile));
    world
        .revolve(sheet, &y_axis(), TAU, name(Token::Body, 2), by_cell)
        .expect("a cone")
}

#[test]
fn where_the_skin_holds_the_arrangement_gives_the_same_solid() {
    type Solid<'a> = (&'a str, &'a dyn Fn(&mut World) -> BodyId, Vec3);
    let round = |world: &mut World| {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(60.0, 40.0, 30.0));
        let upright = edge(world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 30.0));
        let section = BlendSection::circular(Law::Constant(8.0));
        blended(world, body, &[upright], section);
        body
    };
    let drilled = |world: &mut World| {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let drill = column(world, 2, 20.0, 20.0, 8.0, -5.0, 30.0);
        world.boolean(body, &[drill], BoolOp::Subtract).expect("a hole").bodies[0]
    };
    // The uprights and the rim of the top rounded: a patch of all faces but the bottom, whose loop is free.
    let lid = |world: &mut World| {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(60.0, 40.0, 30.0));
        let uprights = PLATE.map(|(x, y)| edge(world, body, Vec3::new(x, y, 0.0), Vec3::new(x, y, 30.0)));
        blended(world, body, &uprights, BlendSection::circular(Law::Constant(8.0)));
        let rim: Vec<EdgeId> = world
            .body(body)
            .edges()
            .filter(|edge| (edge.middle().z - 30.0).abs() < 1e-9)
            .map(|edge| edge.id())
            .collect();
        blended(world, body, &rim, BlendSection::circular(Law::Constant(3.0)));
        body
    };
    let solids: [Solid<'_>; 7] = [
        (
            "a box",
            &|world| block(world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0)),
            Vec3::Z,
        ),
        ("an angle", &angle, Vec3::Z),
        ("a bar", &|world| column(world, 1, 0.0, 0.0, 5.0, 0.0, 10.0), Vec3::Z),
        ("a cone", &cone, Vec3::Y),
        ("a rounded box", &round, Vec3::Z),
        ("a drilled box", &drilled, Vec3::Z),
        ("a rounded lid", &lid, Vec3::Z),
    ];
    for (what, solid, axis) in solids {
        for t in [-0.5, 0.5] {
            // The two ends rest, move alike, or half as far as the sides.
            for end in [0.0, t, 0.5 * t] {
                let mut world = World::new();
                let body = solid(&mut world);
                let distance = planes_along(axis, end, t);
                let left = arranged_at(&mut world, body, &distance)
                    .unwrap_or_else(|why| panic!("{what} by {t} with its ends by {end}: {why:?}"));
                let &[left] = left.as_slice() else {
                    panic!("{what} by {t} with its ends by {end}: {left:?}");
                };
                assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
                let of = |world: &World, face: FaceId| FaceImage::offset(distance(world.face(face)));
                let before = world.clone();
                let skin = solid_skin(&mut world, body, |face| of(&before, face), as_before)
                    .expect("a skin")
                    .expect("something is left");
                let (by_pieces, by_rules) = (world.body(left), world.body(skin.body));
                let [counts, wanted] = [by_pieces, by_rules].map(|body| (body.faces().count(), body.edges().count()));
                assert_eq!(counts, wanted, "{what} by {t} with its ends by {end}");
                let (found, wanted) = (volume(by_pieces), volume(by_rules));
                assert!(
                    (found - wanted).abs() < 1e-6 * wanted,
                    "{what} by {t} with its ends by {end}: {found} against {wanted}"
                );
            }
        }
    }
}

#[test]
fn a_round_smaller_than_the_wall_leaves_the_sharp_edge_of_its_supports() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(60.0, 40.0, 30.0));
    let uprights = PLATE.map(|(x, y)| edge(&world, body, Vec3::new(x, y, 0.0), Vec3::new(x, y, 30.0)));
    blended(&mut world, body, &uprights, BlendSection::circular(Law::Constant(4.0)));
    let open_bottom = |face: FaceRef<'_>| {
        let is_bottom = matches!(face.surface(), Surface::Plane(_)) && face.normal(face.uv_box().min).z < -0.99;
        if is_bottom { 0.0 } else { -6.0 }
    };
    assert_left(&mut world, body, &open_bottom, &[48.0 * 28.0 * 24.0]);
}

#[test]
fn a_round_that_stands_on_a_ledge_runs_on_into_the_side_beside_it() {
    // A box of 60 by 40 by 30 with the upright edge at (60, 40) rounded above the height 15. Inwards the top of the
    // ledge sinks: the round runs on down to it, out of its own face and into the sides that go on below it.
    for t in [-3.0, 3.0] {
        let mut world = World::new();
        let upper = block(&mut world, 1, Vec3::new(0.0, 0.0, 15.0), Vec3::new(60.0, 40.0, 30.0));
        let upright = edge(&world, upper, Vec3::new(60.0, 40.0, 15.0), Vec3::new(60.0, 40.0, 30.0));
        blended(
            &mut world,
            upper,
            &[upright],
            BlendSection::circular(Law::Constant(8.0)),
        );
        let lower = block(&mut world, 2, Vec3::ZERO, Vec3::new(60.0, 40.0, 15.0));
        let body = world.boolean(lower, &[upper], BoolOp::Unite).expect("one box").bodies[0];
        let edges: Vec<EdgeId> = world.body(body).edges().map(|edge| edge.id()).collect();
        world.merge_faces_along(&edges);
        name_all(&mut world);
        assert_eq!(world.body(body).faces().count(), 8, "the sides are one face each");
        let whole = (60.0 + 2.0 * t) * (40.0 + 2.0 * t) * (30.0 + 2.0 * t);
        let radius = 8.0 + t;
        let cut = (1.0 - PI / 4.0) * radius * radius * 15.0;
        assert_left(&mut world, body, &|_| t, &[whole - cut]);
    }
}

#[test]
fn rounds_run_on_to_an_arched_top_that_is_met_beyond_an_arc() {
    // A box of 60 by 40 with its uprights rounded by 8 under an arch of radius 50 about the line x = 30, z = −20: its
    // sides end at the top in arcs, and every round between them in a curve on two cylinders.
    for t in [-3.0, 3.0] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(60.0, 40.0, 40.0));
        let uprights = PLATE.map(|(x, y)| edge(&world, body, Vec3::new(x, y, 0.0), Vec3::new(x, y, 40.0)));
        blended(&mut world, body, &uprights, BlendSection::circular(Law::Constant(8.0)));
        let axis = Frame::new(Vec3::new(30.0, -10.0, -20.0), Vec3::Y, Vec3::X).expect("not parallel");
        let arch = column_on(&mut world, 2, axis, 50.0, 60.0);
        let body = world.boolean(body, &[arch], BoolOp::Intersect).expect("a box").bodies[0];
        name_all(&mut world);
        // Over the place x the solid is `deep` in y but for the two rounds, and `high`.
        let radius = 8.0 + t;
        let high = |x: f64| sqrt((50.0 + t) * (50.0 + t) - (x - 30.0) * (x - 30.0)) - 20.0 + t;
        let deep = 40.0 + 2.0 * t;
        let between = simpson(&|x| deep * high(x), radius - t, 60.0 + t - radius);
        // Along a round by the angle of its normal, the cosine of which the place moves with.
        let round = simpson(
            &|angle| {
                let x = radius - t - radius * sin(angle);
                (deep - 2.0 * radius * (1.0 - cos(angle))) * high(x) * radius * cos(angle)
            },
            0.0,
            PI / 2.0,
        );
        assert_left(&mut world, body, &|_| t, &[between + 2.0 * round]);
    }
}

#[test]
fn a_round_in_a_corner_is_passed_by_the_wall_outside_it() {
    let mut world = World::new();
    let body = angle(&mut world);
    let inner = edge(&world, body, Vec3::new(10.0, 10.0, 0.0), Vec3::new(10.0, 10.0, 30.0));
    blended(&mut world, body, &[inner], BlendSection::circular(Law::Constant(3.0)));
    let area = 70.0 * 20.0 + 20.0 * 40.0;
    assert_left(&mut world, body, &planes_along(Vec3::Z, 0.0, 5.0), &[area * 30.0]);
}

/// The distance 0 of the plane that looks along `axis` and the distance `t` of every other face.
fn open_along(axis: Vec3, t: f64) -> impl Fn(FaceRef<'_>) -> f64 {
    move |face| match face.surface() {
        Surface::Plane(_) if face.normal(face.uv_box().min).dot(axis) > 0.99 => 0.0,
        _ => t,
    }
}

#[test]
fn the_wall_over_a_passed_round_ends_at_the_open_face_beside_it() {
    // The open top begins at the round of 2, which drops out: the wall of 3 over the side goes on up to the plane of
    // the top, and leaves 20 - 2 · 3 by 30 - 2 · 3 by 10 - 3.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 30.0, 10.0));
    let rim = edge(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(0.0, 30.0, 10.0));
    blended(&mut world, body, &[rim], BlendSection::circular(Law::Constant(2.0)));
    let volume = 14.0 * 24.0 * 7.0;
    assert_left(&mut world, body, &open_along(Vec3::Z, -3.0), &[volume]);
}

#[test]
fn the_walls_over_three_passed_rounds_and_their_corner_end_at_the_open_face_beside_them() {
    // The rounds and the ball between them drop out, and the walls over the two sides meet in a sharp edge that goes up
    // to the open top: 20 - 2 · 3 by 30 - 2 · 3 by 10 - 3 are left, as without the rounds.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 30.0, 10.0));
    let at = Vec3::new(0.0, 0.0, 10.0);
    let rims =
        [Vec3::ZERO, Vec3::new(20.0, 0.0, 10.0), Vec3::new(0.0, 30.0, 10.0)].map(|to| edge(&world, body, at, to));
    blended(&mut world, body, &rims, BlendSection::circular(Law::Constant(2.0)));
    let volume = 14.0 * 24.0 * 7.0;
    assert_left(&mut world, body, &open_along(Vec3::Z, -3.0), &[volume]);
}

#[test]
fn a_wall_outside_goes_on_over_a_passed_round_up_to_the_open_face_beside_it() {
    // A rib of 8 by 12 on a plate 4 thick, with a round of 1 in the corner, which drops out: the wall of 3 over the
    // plate goes on up to the open side of the rib. With the walls the rib is 8 + 3 by 12 + 2 · 3, the plate beside it
    // 12 + 3 by 4 + 2 · 3, and both are 30 + 2 · 3 long.
    let mut world = World::new();
    let corners = [
        (0.0, 0.0),
        (20.0, 0.0),
        (20.0, 4.0),
        (8.0, 4.0),
        (8.0, 12.0),
        (0.0, 12.0),
    ];
    let body = prism_at(&mut world, 1, &corners, 0.0, 30.0);
    let inner = edge(&world, body, Vec3::new(8.0, 4.0, 0.0), Vec3::new(8.0, 4.0, 30.0));
    blended(&mut world, body, &[inner], BlendSection::circular(Law::Constant(1.0)));
    let rib = 11.0 * 18.0;
    let plate = 15.0 * 10.0;
    let is_open = |face: FaceRef<'_>| {
        let is_rib = matches!(face.surface(), Surface::Plane(_)) && face.normal(face.uv_box().min).x > 0.99;
        if is_rib && face.point(face.uv_box().min).x < 9.0 {
            0.0
        } else {
            3.0
        }
    };
    assert_left(&mut world, body, &is_open, &[(rib + plate) * 36.0]);
}

#[test]
fn arms_thinner_than_two_walls_vanish() {
    let mut world = World::new();
    let corners = [
        (0.0, 0.0),
        (30.0, 0.0),
        (30.0, 30.0),
        (26.0, 30.0),
        (26.0, 10.0),
        (4.0, 10.0),
        (4.0, 30.0),
        (0.0, 30.0),
    ];
    let body = prism_at(&mut world, 1, &corners, 0.0, 20.0);
    assert_left(
        &mut world,
        body,
        &planes_along(Vec3::Z, 0.0, -3.0),
        &[24.0 * 4.0 * 20.0],
    );
}

#[test]
fn a_solid_with_a_thin_neck_falls_apart() {
    let mut world = World::new();
    let corners = [
        (0.0, 0.0),
        (20.0, 0.0),
        (20.0, 8.0),
        (30.0, 8.0),
        (30.0, 0.0),
        (54.0, 0.0),
        (54.0, 20.0),
        (30.0, 20.0),
        (30.0, 12.0),
        (20.0, 12.0),
        (20.0, 20.0),
        (0.0, 20.0),
    ];
    let body = prism_at(&mut world, 1, &corners, 0.0, 10.0);
    let left = [14.0 * 14.0 * 10.0, 18.0 * 14.0 * 10.0];
    assert_left(&mut world, body, &planes_along(Vec3::Z, 0.0, -3.0), &left);
}

#[test]
fn a_slot_narrower_than_two_walls_closes_and_leaves_the_chamber_behind_it() {
    let mut world = World::new();
    let corners = [
        (0.0, 0.0),
        (40.0, 0.0),
        (40.0, 30.0),
        (22.0, 30.0),
        (22.0, 25.0),
        (28.0, 25.0),
        (28.0, 10.0),
        (12.0, 10.0),
        (12.0, 25.0),
        (18.0, 25.0),
        (18.0, 30.0),
        (0.0, 30.0),
    ];
    let body = prism_at(&mut world, 1, &corners, 0.0, 20.0);
    let area = 46.0 * 36.0 - 10.0 * 9.0;
    assert_left(&mut world, body, &planes_along(Vec3::Z, 0.0, 3.0), &[area * 20.0]);
}

#[test]
fn rounds_that_end_in_a_corner_of_the_flat_face_between_them_keep_it_there() {
    // The rim of the top is rounded, the uprights are sharp: the rounds meet in mitres that end in the corners of the
    // top, where they are tangent. The top stays as wide as it is, and each round goes on from its corner.
    for t in [-3.0, -1.0, 2.0, 5.0] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(60.0, 40.0, 30.0));
        let rim: Vec<EdgeId> = world
            .body(body)
            .edges()
            .filter(|edge| (edge.middle().z - 30.0).abs() < 1e-9)
            .map(|edge| edge.id())
            .collect();
        blended(&mut world, body, &rim, BlendSection::circular(Law::Constant(4.0)));
        let radius = 4.0 + t;
        let (wide, deep) = (60.0 + 2.0 * t, 40.0 + 2.0 * t);
        // The height above the centres of the rounds, over which a section is smaller by twice `inset`.
        let rounded = simpson(
            &|angle| {
                let inset = radius * (1.0 - cos(angle));
                (wide - 2.0 * inset) * (deep - 2.0 * inset) * radius * cos(angle)
            },
            0.0,
            PI / 2.0,
        );
        let below = wide * deep * (30.0 - 4.0);
        let distance = |face: FaceRef<'_>| {
            if face.normal(face.uv_box().min).z < -0.99 {
                0.0
            } else {
                t
            }
        };
        assert_left(&mut world, body, &distance, &[below + rounded]);
    }
}

#[test]
fn a_face_goes_on_beyond_the_lanes_at_which_its_image_grows_and_no_others() {
    // A post stands on an angle, flush with the front of its long arm, one upright of it rounded. The front reaches
    // beyond the side of the short arm alone, and neither its corner at the foot of the round nor the lanes there move.
    let mut world = World::new();
    let corners = [
        (0.0, 0.0),
        (50.0, 0.0),
        (50.0, -20.0),
        (60.0, -20.0),
        (60.0, 20.0),
        (0.0, 20.0),
    ];
    let ground = prism_at(&mut world, 1, &corners, 0.0, 20.0);
    let post = [(0.0, 0.0), (30.0, 0.0), (30.0, 20.0), (0.0, 20.0)];
    let post = prism_at(&mut world, 2, &post, 10.0, 40.0);
    let body = world.boolean(ground, &[post], BoolOp::Unite).expect("one solid").bodies[0];
    let edges: Vec<EdgeId> = world.body(body).edges().map(|edge| edge.id()).collect();
    world.merge_faces_along(&edges);
    name_all(&mut world);
    let upright = edge(&world, body, Vec3::new(30.0, 0.0, 20.0), Vec3::new(30.0, 0.0, 50.0));
    blended(&mut world, body, &[upright], BlendSection::circular(Law::Constant(5.0)));
    let low = (54.0 * 14.0 + 4.0 * 20.0) * 14.0;
    let high = (24.0 * 14.0 - (1.0 - PI / 4.0) * 4.0) * 30.0;
    assert_left(&mut world, body, &|_| -3.0, &[low + high]);
}

#[test]
fn a_loop_around_a_column_that_runs_on_in_parts_closes_around_it() {
    // A column with a slot across its top, both open: the walls of the slot grow into it alone. The loop around the top
    // of the mantle holds at the two arcs of the rim and runs on along the slot, wherever the mantle has its seam. What
    // is met beside a wall of the slot at the rim lies on the rim as it runs on, or beyond it or below it where the
    // wall leans.
    let (radius, height, floor, t) = (10.0, 20.0, 12.0, 1.0);
    let wide = |half: f64| simpson(&|x| 2.0 * sqrt(radius * radius - x * x), -half, half);
    for (half_below, half_above) in [(3.0, 3.0), (2.5, 4.0), (4.0, 3.0)] {
        let lean = (half_above - half_below) / (height - floor);
        let half = |z: f64| half_below + lean * (z - floor);
        let grown = |z: f64| half(z) - t * sqrt(1.0 + lean * lean);
        let left = PI * radius * radius * height - simpson(&|z| wide(grown(z)), floor + t, height);
        for turn in 0..4 {
            let mut world = World::new();
            let angle = 0.4 + f64::from(turn) * PI / 4.0;
            let seam = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::new(cos(angle), sin(angle), 0.0)).expect("not parallel");
            let body = column_on(&mut world, 1, seam, radius, height);
            let (front, top) = (-20.0, height + 5.0);
            let across = [
                Vec3::new(-half(top), front, top),
                Vec3::new(half(top), front, top),
                Vec3::new(half(floor), front, floor),
                Vec3::new(-half(floor), front, floor),
            ];
            let along = Frame::new(Vec3::new(0.0, front, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
            let slot = extruded_from(&mut world, 2, along, &[polygon(&across)], 40.0);
            let body = world.boolean(body, &[slot], BoolOp::Subtract).expect("a slot").bodies[0];
            name_all(&mut world);
            let in_slot = |face: FaceRef<'_>| {
                let middle = face.space_box().center();
                middle.x.abs() < 5.0
                    && middle.y.abs() < 1e-9
                    && middle.z > 1.0
                    && middle.z < height - 1.0
                    && matches!(face.surface(), Surface::Plane(_))
            };
            let distance = |face: FaceRef<'_>| if in_slot(face) { t } else { 0.0 };
            assert_left(&mut world, body, &distance, &[left]);
        }
    }
}

#[test]
fn a_loop_around_a_column_is_a_chain_with_whichever_lane_it_begins() {
    // A column whose rim a fin and a notch interrupt, everything moved into the solid but the mantle and the ends. The
    // mantle runs on below the fin, which gets thinner, and keeps its lanes along the notch, whose walls move away from
    // it: a loop that begins with one of these lies there a period away from the arc of the rim before it.
    let (radius, height, floor, half, t) = (10.0, 20.0, 12.0, 3.0, 1.0);
    let (fin, notch) = (15.0, 2.0);
    let chord = |x: f64| sqrt(radius * radius - x * x);
    let taken = simpson(&|x| chord(x) - (notch - t), -half - t, half + t) * (height - floor + t);
    let grown = simpson(&|x| fin - t - chord(x), t - half, half - t) * (height - floor - t);
    let left = PI * radius * radius * height - taken + grown;
    for first in 0..8 {
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, radius, 0.0, height);
        let standing = block(
            &mut world,
            2,
            Vec3::new(-half, 0.0, floor),
            Vec3::new(half, fin, height),
        );
        let body = world
            .boolean(body, &[standing], BoolOp::Unite)
            .expect("one solid")
            .bodies[0];
        let edges: Vec<EdgeId> = world.body(body).edges().map(|edge| edge.id()).collect();
        world.merge_faces_along(&edges);
        let (from, to) = (Vec3::new(-half, -20.0, floor), Vec3::new(half, -notch, height + 5.0));
        let cut = block(&mut world, 3, from, to);
        let body = world.boolean(body, &[cut], BoolOp::Subtract).expect("a notch").bodies[0];
        name_all(&mut world);
        let around = |l: &LoopRef<'_>| matches!(l.face().surface(), Surface::Cylinder(_)) && l.lanes().count() == 8;
        let rim = world.body(body).faces().flat_map(|face| face.loops()).find(around);
        let rim = rim.expect("a loop around the column").id();
        begun_at(&mut world, rim, first);
        let distance = |face: FaceRef<'_>| {
            let middle = face.space_box().center().z;
            if matches!(face.surface(), Surface::Plane(_)) && middle > 1.0 && middle < height - 1.0 {
                -t
            } else {
                0.0
            }
        };
        assert_left(&mut world, body, &distance, &[left]);
    }
}

#[test]
fn a_wall_of_a_slot_that_stays_cuts_the_growing_pocket_above_the_floor_of_the_slot() {
    // A pocket with rounded corners and an oblique slot from the side of the block into it, half as deep. One wall of
    // the slot stays, everything else moves into the solid. The pocket grows, and the wall that stays cuts it further
    // on the side of the slot than before: there the pocket reaches up to the image of the top, above the old floor of
    // the slot, where the faces of the pocket had no region.
    let (radius, half, t) = (5.0, 5.0, 2.5);
    let (sin, cos) = (sin(PI / 6.0), cos(PI / 6.0));
    let across = Vec3::new(cos, sin, 0.0);
    // Along the slot, over a place across it: where the pocket ends, at its rounded corner about (-7, 3) and beyond it
    // at its side y = 8, and where the block does.
    let grown = radius + t;
    let (axis, height) = (-7.0 * cos + 3.0 * sin, 7.0 * sin + 3.0 * cos);
    let corner = |u: f64| height + sqrt(grown * grown - (u - axis) * (u - axis));
    let up_to = |y: f64| move |u: f64| (y - u * sin) / cos;
    let (side, end) = (up_to(8.0 + t), up_to(30.0 - t));
    let touched = axis + grown * sin;
    let pocket = (24.0 + 2.0 * t) * (16.0 + 2.0 * t) - (4.0 - PI) * grown * grown;
    for stays in [-1.0, 1.0] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::new(-40.0, -30.0, 0.0), Vec3::new(40.0, 30.0, 44.0));
        let corners = [(-12.0, -8.0), (12.0, -8.0), (12.0, 8.0), (-12.0, 8.0)];
        let cut = prism_at(&mut world, 2, &corners, 35.0, 20.0);
        let body = world.boolean(body, &[cut], BoolOp::Subtract).expect("a pocket").bodies[0];
        let uprights = corners.map(|(x, y)| edge(&world, body, Vec3::new(x, y, 35.0), Vec3::new(x, y, 44.0)));
        blended(
            &mut world,
            body,
            &uprights,
            BlendSection::circular(Law::Constant(radius)),
        );
        let at = |u: f64, v: f64| (u * cos - v * sin, u * sin + v * cos);
        let slot = [at(-half, -1.0), at(half, -1.0), at(half, 90.0), at(-half, 90.0)];
        let cut = prism_at(&mut world, 3, &slot, 40.0, 20.0);
        let body = world.boolean(body, &[cut], BoolOp::Subtract).expect("a slot").bodies[0];
        name_all(&mut world);
        let distance = |face: FaceRef<'_>| match face.surface() {
            Surface::Plane(_) if face.normal(face.uv_box().min).dot(across) * stays < -0.99 => 0.0,
            _ => -t,
        };
        let (from, to) = if stays < 0.0 {
            (-half, half + t)
        } else {
            (-half - t, half)
        };
        let along = simpson(&|u| end(u) - corner(u), from, touched) + simpson(&|u| end(u) - side(u), touched, to);
        let left = (80.0 - 2.0 * t) * (60.0 - 2.0 * t) * (44.0 - 2.0 * t) - pocket * 9.0 - along * 4.0;
        assert_left(&mut world, body, &distance, &[left]);
    }
}

#[test]
fn solids_with_a_face_that_is_not_valid_are_refused() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 30.0, 20.0));
    let kept: BTreeMap<FaceId, SkinFace> = world
        .body(body)
        .faces()
        .map(|face| (face.id(), SkinFace::Image(face.id())))
        .collect();
    assert_eq!(closed(&mut world, body, &kept), Ok(vec![body]));
    // One lane of the top runs along the side across from its edge.
    let top = world.body(body).faces().find(|face| face.space_box().min.z > 19.0);
    let lanes: Vec<LaneRef<'_>> = top.expect("a top").lanes().collect();
    let beside: Vec<FaceId> = lanes[0].edge().faces().map(|face| face.id()).collect();
    let (lane, across) = (lanes[0].id(), lanes[2].pcurve().clone());
    world.lane_mut(lane).set_pcurve(across);
    let refused = closed(&mut world, body, &kept);
    assert!(
        matches!(refused, Err(Unarranged::Unsound(SkinFace::Image(face))) if beside.contains(&face)),
        "{refused:?} beside {beside:?}"
    );
}

#[test]
fn a_bar_reaches_over_the_side_of_the_plate_it_stands_on_from_the_image_of_the_plate_up() {
    let mut world = World::new();
    let plate = prism_at(&mut world, 1, &PLATE, 0.0, 10.0);
    // A square across its corners, one of them half a millimeter before the side of the plate.
    let half = 5.0;
    let bar = [(20.0, 0.5), (25.0, 5.5), (20.0, 10.5), (15.0, 5.5)];
    let bar = prism_at(&mut world, 2, &bar, 5.0, 25.0);
    let body = world.boolean(plate, &[bar], BoolOp::Unite).expect("one solid").bodies[0];
    name_all(&mut world);
    for t in [1.0, 4.0] {
        let wide = half + t * sqrt(2.0);
        let volume = (60.0 + 2.0 * t) * (40.0 + 2.0 * t) * (10.0 + 2.0 * t) + 2.0 * wide * wide * 20.0;
        assert_left(&mut world, body, &|_| t, &[volume]);
    }
}

#[test]
fn a_hole_that_touches_the_edge_of_a_round_is_covered() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(60.0, 20.0, 40.0));
    let upright = edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 40.0));
    blended(&mut world, body, &[upright], BlendSection::circular(Law::Constant(5.0)));
    let along = Frame::new(Vec3::new(13.0, -5.0, 20.0), Vec3::Y, Vec3::X).expect("not parallel");
    let drill = column_on(&mut world, 2, along, 8.0, 30.0);
    let body = world.boolean(body, &[drill], BoolOp::Subtract).expect("a hole").bodies[0];
    name_all(&mut world);
    let around = (66.0 * 26.0 - (1.0 - PI / 4.0) * 64.0) * 46.0;
    assert_left(&mut world, body, &|_| 3.0, &[around - PI * 25.0 * 26.0]);
}

#[test]
fn a_hole_across_the_edge_of_a_round_is_covered_from_both_its_sides() {
    // A hole of radius 3 whose axis lies over the edge between a round and the side beside it.
    let radius = 8.0;
    for t in [2.0, 2.8, 3.0, 3.5] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(60.0, 20.0, 30.0));
        let upright = edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 30.0));
        blended(
            &mut world,
            body,
            &[upright],
            BlendSection::circular(Law::Constant(radius)),
        );
        let along = Frame::new(Vec3::new(radius, -5.0, 15.0), Vec3::Y, Vec3::X).expect("not parallel");
        let drill = column_on(&mut world, 2, along, 3.0, 30.0);
        let body = world.boolean(body, &[drill], BoolOp::Subtract).expect("a hole").bodies[0];
        name_all(&mut world);
        let rounded = radius + t;
        let around = ((60.0 + 2.0 * t) * (20.0 + 2.0 * t) - (1.0 - PI / 4.0) * rounded * rounded) * (30.0 + 2.0 * t);
        // What is left of the hole, by the depth of the solid at the places x of its cross section beside its axis.
        let hole = f64::max(3.0 - t, 0.0);
        let depth = |x: f64| {
            let over_round = f64::min(x, 0.0);
            20.0 + t - radius + sqrt(rounded * rounded - over_round * over_round)
        };
        let left = simpson(
            &|angle| depth(-hole * cos(angle)) * 2.0 * hole * hole * sin(angle) * sin(angle),
            0.0,
            PI,
        );
        assert_left(&mut world, body, &|_| t, &[around - left]);
    }
}

#[test]
fn a_hole_across_the_edge_of_a_round_around_a_disc_is_covered_from_both_its_sides() {
    // The edge between the round of the upper rim and the side is a circle, which the hole cuts once: its two ends are
    // those of one edge.
    let (radius, rounded, contact, hole, floor) = (20.0, 4.0, 6.0, 1.5, 10.0);
    for t in [1.0, 2.0] {
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, radius, 0.0, contact + rounded);
        let rim = world.body(body).edges().find(|edge| edge.space_box().min.z > contact);
        let rim = rim.expect("the upper rim").id();
        blended(&mut world, body, &[rim], BlendSection::circular(Law::Constant(rounded)));
        let along = Frame::new(Vec3::new(floor, 0.0, contact), Vec3::X, Vec3::Y).expect("not parallel");
        let drill = column_on(&mut world, 2, along, hole, 20.0);
        let body = world.boolean(body, &[drill], BoolOp::Subtract).expect("a hole").bodies[0];
        name_all(&mut world);
        let (inner, over) = (radius - rounded, rounded + t);
        // The radius of the offset at the height z.
        let wide = |z: f64| {
            let above = f64::max(z - contact, 0.0);
            inner + sqrt(over * over - above * above)
        };
        let around = PI * wide(0.0) * wide(0.0) * (contact + t)
            + PI * (inner * inner * over + PI / 2.0 * inner * over * over + 2.0 / 3.0 * over * over * over);
        // What is left of the hole, along rays from its axis in its cross section.
        let depth = |y: f64, z: f64| sqrt(wide(z) * wide(z) - y * y) - (floor + t);
        let ray = |angle: f64| {
            let of = |r: f64| depth(r * cos(angle), contact + r * sin(angle)) * r;
            simpson(&of, 0.0, f64::max(hole - t, 0.0))
        };
        let left = simpson(&ray, 0.0, TAU);
        assert_left(&mut world, body, &|_| t, &[around - left]);
    }
}

#[test]
fn a_hole_and_a_cavity_narrower_than_the_wall_close() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 40.0));
    let drill = column(&mut world, 2, 10.0, 10.0, 3.0, -5.0, 50.0);
    let bubble = ball(&mut world, 3, Vec3::new(25.0, 25.0, 20.0), 4.0);
    let body = world
        .boolean(body, &[drill, bubble], BoolOp::Subtract)
        .expect("a hole")
        .bodies[0];
    name_all(&mut world);
    assert_left(&mut world, body, &|_| 5.0, &[50.0 * 50.0 * 50.0]);
    let around = 4.0 / 3.0 * PI;
    let drilled = 44.0 * 44.0 * 44.0 - PI * 44.0 - around * 8.0;
    assert_left(&mut world, body, &|_| 2.0, &[drilled]);
}

#[test]
fn nothing_is_left_of_a_plate_no_thicker_than_two_walls() {
    for t in [10.0, 10.5, 11.0, 30.0] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        assert_left(&mut world, body, &|_| -t, &[]);
    }
}

#[test]
fn the_image_of_a_cone_runs_on_to_its_own_apex() {
    let mut world = World::new();
    let body = cone(&mut world);
    let slant = sqrt(13.0);
    let (height, radius) = (3.0 + slant / 2.0, 2.0 + slant / 3.0);
    let volume = PI / 3.0 * radius * radius * height;
    assert_left(&mut world, body, &planes_along(Vec3::Y, 0.0, 1.0), &[volume]);
}

#[test]
fn images_to_both_sides_or_onto_other_surfaces_are_no_wall() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
    let before = (world.faces().iter().count(), world.edges().iter().count());
    let both = arranged_at(&mut world, body, &planes_along(Vec3::Z, 1.0, -1.0));
    assert_eq!(both, Err(Unarranged::NotAWall));
    let none = arranged_at(&mut world, body, &|_| 0.0);
    assert_eq!(none, Err(Unarranged::NotAWall));
    assert_eq!((world.faces().iter().count(), world.edges().iter().count()), before);
}

#[test]
fn the_image_of_a_chamfer_that_is_gone_over_it_still_bounds_the_offset_beyond_its_edge() {
    // A ring about y, 28 high, its bore of radius 3.3 widened at the bottom by a chamfer of 45° to 4.05.
    let corners = [(3.3, 28.0), (3.3, 0.75), (4.05, 0.0), (20.0, 0.0), (20.0, 28.0)];
    for thickness in [6.7, 9.0] {
        let mut world = World::new();
        let profile = polygon(&corners.map(|(x, y)| Vec3::new(x, y, 0.0)));
        let sheet = sheet(&mut world, std::slice::from_ref(&profile));
        let ring = world
            .revolve(sheet, &y_axis(), TAU, name(Token::Body, 2), by_cell)
            .expect("a ring");
        // The bore closes, and in the bottom a cone of 45° is left where the image of the chamfer meets that of the
        // bottom.
        let rim = 4.05 - thickness * sqrt(3.0 - 2.0 * sqrt(2.0));
        let full = PI * (20.0 + thickness) * (20.0 + thickness) * (28.0 + 2.0 * thickness);
        assert_left(&mut world, ring, &|_| thickness, &[full - PI * rim * rim * rim / 3.0]);
    }
}

#[test]
fn a_pocket_less_deep_than_the_wall_whose_floor_is_open_is_refused() {
    let pocket = |world: &mut World, depth: f64| {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let pocket = block(
            world,
            2,
            Vec3::new(15.0, 15.0, 20.0 - depth),
            Vec3::new(25.0, 25.0, 30.0),
        );
        world
            .boolean(body, &[pocket], BoolOp::Subtract)
            .expect("a pocket")
            .bodies[0]
    };
    let open_floor = |depth: f64| {
        move |face: FaceRef<'_>| match face.surface() {
            Surface::Plane(_) if (face.space_box().max.z - (20.0 - depth)).abs() < 1e-9 => 0.0,
            _ => -4.0,
        }
    };
    // Deeper than the wall: the box inside the walls, and out of it the pocket with the walls around its sides down to
    // its floor, which is open.
    let mut world = World::new();
    let deep = pocket(&mut world, 6.0);
    assert_left(
        &mut world,
        deep,
        &open_floor(6.0),
        &[32.0 * 32.0 * 12.0 - 18.0 * 18.0 * 2.0],
    );
    // Less deep: the cavity goes up to the floor between the sides of the pocket, and beside them ends below the top.
    // Over the edge of the pocket no image stands from there down to the image of the top, so that the images do not
    // close.
    let shallow = pocket(&mut world, 3.0);
    let refused = arranged_at(&mut world, shallow, &open_floor(3.0));
    assert!(matches!(refused, Err(Unarranged::Open(_))), "{refused:?}");
}
