//! Tests of the draft of faces of solids ([`crate::OperationsWorld::draft_faces`]), with the volumes by hand.

use std::f64::consts::{PI, SQRT_2};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::Draft;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    BallCurve, BallSize, BlendSection, Circle, Curve, CurveEval, Frame, KnotVector, Law, NurbsCurve, Surface,
    SurfaceEval,
};
use pm_naming::{Name, Token};
use pm_numerics::{Vec3, acos, asin, sin, sqrt, tan};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, BodyId, BodyKind, Direction, FaceId, World};

use crate::boolean_tests::{ball, block, column, extruded, name_all, prism_at};
use crate::local::tests::{blended, edge, rounded_block};
use crate::prelude::*;
use crate::tests::{entity, segment};
use crate::{
    BoolOp, DraftError, LocalOperationError, ProfileLoop, ProfileSegment, SkinCell, SkinError, SolidOffsetError,
};

fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

fn radians(degrees: f64) -> f64 {
    degrees * PI / 180.0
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

/// The faces of `body` whose normal at their inner point is horizontal: the sides of a block.
fn sides(world: &World, body: BodyId) -> Vec<FaceId> {
    world
        .body(body)
        .faces()
        .filter(|f| f.normal(f.inner_point()).z.abs() < 1e-9)
        .map(|f| f.id())
        .collect()
}

/// The faces `chosen` of `body` drafted by `degrees` about the plane through `origin` across `pull`; each result
/// checked. Every face keeps the name of the face it comes from, a step face is named `Side`.
fn drafted(
    world: &mut World,
    body: BodyId,
    chosen: &[FaceId],
    (origin, pull): (Vec3, Vec3),
    degrees: f64,
) -> Result<Vec<BodyId>, DraftError> {
    name_all(world);
    let draft = Draft::new(origin, pull, radians(degrees));
    let result = world.draft_faces(body, chosen, &draft, |cell| match cell {
        SkinCell::Body => name(Token::Body, 9),
        SkinCell::Face(_, source) => source.clone(),
        SkinCell::Step(_, source) => Name::created(
            name(Token::Draft, 9),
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
fn volume_of_one(world: &World, bodies: &[BodyId]) -> f64 {
    let [one] = bodies else {
        panic!("one solid, got {bodies:?}");
    };
    world.body(*one).mass_properties(1e-9).expect("converges").volume
}

/// The volume of the frustum of a square pyramid of height `h` between the sides `a` and `b`.
fn frustum(a: f64, b: f64, h: f64) -> f64 {
    h / 3.0 * (a * a + a * b + b * b)
}

/// The volume of the frustum of a cone of height `h` between the radii `r0` and `r1`.
fn cone_frustum(r0: f64, r1: f64, h: f64) -> f64 {
    PI * h / 3.0 * (r0 * r0 + r0 * r1 + r1 * r1)
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

#[test]
fn the_sides_of_a_block_drafted_narrow_along_the_pull_and_widen_against_it() {
    let tan = tan(radians(5.0));
    for (pull, top, expected) in [(Vec3::Z, 36.50045, 29282.008), (-Vec3::Z, 43.49955, 34881.283)] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let chosen = sides(&world, body);
        let result = drafted(&mut world, body, &chosen, (Vec3::ZERO, pull), 5.0).expect("a frustum");
        let volume = volume_of_one(&world, &result);
        let b = 40.0 - pull.z * 40.0 * tan;
        assert!((b - top).abs() < 1e-5, "the top {b}");
        assert!(near(volume, frustum(40.0, b, 20.0)), "{volume}");
        assert!((volume - expected).abs() < 1e-3, "{volume} against {expected}");
        assert_eq!(world.body(result[0]).faces().count(), 6);
    }
}

#[test]
fn the_neutral_plane_at_mid_height_takes_material_away_above_and_adds_it_below() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
    let chosen = sides(&world, body);
    let result = drafted(&mut world, body, &chosen, (Vec3::new(0.0, 0.0, 10.0), Vec3::Z), 5.0).expect("a frustum");
    let tan = tan(radians(5.0));
    let (bottom, top) = (40.0 + 20.0 * tan, 40.0 - 20.0 * tan);
    assert!((bottom - 41.74977).abs() < 1e-5 && (top - 38.25023).abs() < 1e-5);
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, frustum(bottom, top, 20.0)), "{volume}");
    assert!(near(volume, 32000.0 + 8000.0 / 3.0 * tan * tan), "{volume}");
    assert!((volume - 32020.411).abs() < 1e-3);
}

#[test]
fn a_hole_drafted_widens_along_the_pull_and_a_boss_narrows() {
    // The through hole of diameter 10 in the block 40 × 40 × 20, drafted by 5° with the pull up: 13.49955 at the top.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
    let tool = column(&mut world, 2, 20.0, 20.0, 5.0, -1.0, 22.0);
    let holed = world.boolean(body, &[tool], BoolOp::Subtract).expect("a hole").bodies[0];
    let wall = world
        .body(holed)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("the wall of the hole")
        .id();
    let result = drafted(&mut world, holed, &[wall], (Vec3::ZERO, Vec3::Z), 5.0).expect("a widened hole");
    let top = 5.0 + 20.0 * tan(radians(5.0));
    assert!((2.0 * top - 13.49955).abs() < 1e-5);
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, 32000.0 - cone_frustum(5.0, top, 20.0)), "{volume}");
    assert!((volume - 29815.372).abs() < 1e-3, "{volume}");
    // The boss of radius 10 and height 20 drafted by 3° about its foot: 8.95184 at the top.
    let mut world = World::new();
    let boss = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
    let wall = world
        .body(boss)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("the wall of the boss")
        .id();
    let result = drafted(&mut world, boss, &[wall], (Vec3::ZERO, Vec3::Z), 3.0).expect("a cone");
    let top = 10.0 - 20.0 * tan(radians(3.0));
    assert!((top - 8.95184).abs() < 1e-5);
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, cone_frustum(10.0, top, 20.0)), "{volume}");
    assert!((volume - 5647.619).abs() < 1e-3, "{volume}");
}

/// The block 40 × 40 × 20 whose vertical edge at (40, 40) is rounded with radius 5 by an arc of its profile, a face
/// like any other and no blend: its sides x = 40 and y = 40, and the round between them.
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
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("the round")
        .id();
    (body, [side, round, other])
}

/// The faces of `body` whose names are those of `faces` in `before`, by name.
fn by_name(before: &[Name], world: &World, body: BodyId) -> Vec<FaceId> {
    before
        .iter()
        .map(|n| {
            world
                .body(body)
                .faces()
                .find(|f| f.name() == n)
                .expect("a face of that name")
                .id()
        })
        .collect()
}

#[test]
fn a_side_and_its_round_drafted_together_stay_tangent() {
    // The sides x = 40 and y = 40 and the round between them drafted by 3° about the bottom: the round becomes the
    // cone of radius 5 − z · tan 3° about its axis, tangent to the turned sides, and every section is the profile with
    // those three edges moved in by z · tan 3°.
    let mut world = World::new();
    let (body, chosen) = rounded(&mut world);
    let names: Vec<Name> = chosen.iter().map(|&f| world.face(f).name().clone()).collect();
    let result = drafted(&mut world, body, &chosen, (Vec3::ZERO, Vec3::Z), 3.0).expect("a drafted block");
    let k = tan(radians(3.0));
    let integral = |a: f64| (a * a * a - (a - 20.0 * k) * (a - 20.0 * k) * (a - 20.0 * k)) / (3.0 * k);
    let expected = integral(40.0) - (1.0 - PI / 4.0) * integral(5.0);
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, expected), "{volume} against {expected}");
    // The edges between the round and the sides stay smooth.
    let faces = by_name(&names, &world, result[0]);
    for side in [faces[0], faces[2]] {
        let edge = world
            .face(faces[1])
            .lanes()
            .map(|lane| lane.edge())
            .find(|e| e.lanes().any(|lane| lane.face().id() == side))
            .expect("an edge between the round and the side");
        let middle = edge.curve().eval((edge.t0() + edge.t1()) / 2.0);
        let normal = |face: FaceId| {
            let f = world.face(face);
            let (uv, _) = f.surface().project(middle, f.uv_box());
            f.normal(uv)
        };
        assert!(normal(side).dist(normal(faces[1])) < 1e-6, "smooth at {middle:?}");
    }
}

#[test]
fn a_blend_on_drafted_sides_is_built_again_with_its_radius_and_alone_changes_nothing() {
    // The block 40 × 40 × 20 whose vertical edge at (40, 40) a blend rounds by 5, both sides beside it and the round
    // drafted 3° about the bottom, the pull up: the round is taken out, the sides are drafted, and it is built again
    // with its radius along the slanted edge between them, which runs along (−t, −t, 1), t = tan 3°. The drafted sides
    // meet across that edge at the angle π − θ, θ the angle between their normals (1, 0, t) and (0, 1, t), cos θ =
    // t² / (1 + t²); the round cuts off r² (tan(θ / 2) − θ / 2) across the edge and √(1 + 2t²) times that in a
    // horizontal section. So the section at the height z is (40 − z t)² less that constant, 31061.889 over the height
    // (the sharp frustum 31168.800 less 106.910).
    let mut world = World::new();
    let (body, round, side) = rounded_block(&mut world);
    let other = facing(&world, body, Vec3::X);
    let round_name = world.face(round).name().clone();
    let result = drafted(&mut world, body, &[side, round, other], (Vec3::ZERO, Vec3::Z), 3.0).expect("drafted");
    let t = tan(radians(3.0));
    let between = acos(t * t / (1.0 + t * t));
    let corner = 25.0 * (tan(between / 2.0) - between / 2.0) * sqrt(1.0 + 2.0 * t * t);
    let sharp = (40.0 * 40.0 * 40.0 - (40.0 - 20.0 * t) * (40.0 - 20.0 * t) * (40.0 - 20.0 * t)) / (3.0 * t);
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, sharp - 20.0 * corner), "{volume}");
    assert!(near(volume, 31061.889272), "{volume}");
    let rebuilt = world
        .body(result[0])
        .faces()
        .find(|f| *f.name() == round_name)
        .expect("the round under its name");
    let Some(BlendKind::Section(section, _)) = rebuilt.blend() else {
        panic!("the round is a blend: {:?}", rebuilt.blend());
    };
    assert!(section.is_ball_arc() && section.constant_size() == Some(5.0));
    // The round alone has no drafted surface of its own; it follows the faces it stands on, none of which is chosen.
    let mut world = World::new();
    let (body, round, _) = rounded_block(&mut world);
    let alone = drafted(&mut world, body, &[round], (Vec3::ZERO, Vec3::Z), 3.0);
    assert_eq!(alone, Err(DraftError::Offset(LocalOperationError::OnlyBlends)));
}

#[test]
fn a_round_of_a_chord_width_on_drafted_sides_is_built_again_with_its_width() {
    // The vertical edge at (40, 40) of the block 40 × 40 × 20 rounded with the chord width 5√2, the radius 5 at the
    // right angle; both sides beside it and the round drafted 3° about the bottom, the pull up, as for the round of a
    // radius above. Its face records the width, not the radius it solved to, so the round is built again with its
    // contact points 5√2 apart: where the sides turn by θ, cos θ = t² / (1 + t²), its radius is 5√2 / (2 sin(θ / 2)),
    // 5.00687, and it cuts off r² (tan(θ / 2) − θ / 2) across the edge, √(1 + 2t²) times that in a horizontal section.
    // The round of the radius 5 leaves 31061.889272; this one 0.294 less.
    let width = || BlendSection::Ball {
        size: BallSize::Width(Law::Constant(5.0 * SQRT_2)),
        curve: BallCurve::Arc,
    };
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
    let vertical = edge(&world, body, Vec3::new(40.0, 40.0, 0.0), Vec3::new(40.0, 40.0, 20.0));
    let round = blended(&mut world, body, &[vertical], width())[0];
    let recorded = |world: &World, face: FaceId| match world.face(face).blend() {
        Some(BlendKind::Section(section, _)) => section.as_ref().clone(),
        other => panic!("a blend of a cross section, not {other:?}"),
    };
    assert_eq!(recorded(&world, round), width(), "the face records the width as given");
    let round_name = world.face(round).name().clone();
    let (side, other) = (facing(&world, body, Vec3::Y), facing(&world, body, Vec3::X));
    let result = drafted(&mut world, body, &[side, round, other], (Vec3::ZERO, Vec3::Z), 3.0).expect("drafted");
    let t = tan(radians(3.0));
    let between = acos(t * t / (1.0 + t * t));
    let r = 5.0 * SQRT_2 / (2.0 * sin(between / 2.0));
    assert!((r - 5.00687).abs() < 1e-5, "{r}");
    let corner = r * r * (tan(between / 2.0) - between / 2.0) * sqrt(1.0 + 2.0 * t * t);
    let sharp = (40.0 * 40.0 * 40.0 - (40.0 - 20.0 * t) * (40.0 - 20.0 * t) * (40.0 - 20.0 * t)) / (3.0 * t);
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, sharp - 20.0 * corner), "{volume}");
    assert!((volume - (31061.889272 - 0.294)).abs() < 1e-3, "{volume}");
    let rebuilt = world
        .body(result[0])
        .faces()
        .find(|f| *f.name() == round_name)
        .expect("the round under its name")
        .id();
    assert_eq!(recorded(&world, rebuilt), width(), "built again with the width");
}

/// A floor and a wall over the length 30 along z, the floor on y = 10 up to x = 40 and the wall on x = 10 up to y = 30,
/// with a round of radius 4 in the corner between them, about the axis x = y = 14; and a rib of width 2 on the floor, 3
/// high, from the wall to x = 30, between z = 14 and z = 16. The rib is lower than the round is on the wall: it crosses
/// the contact curve on the floor and ends inside the round. The solid, the face of the round and the flanks of the
/// rib.
fn rib_in_a_round(world: &mut World) -> (BodyId, FaceId, [FaceId; 2]) {
    let corners = [
        (0.0, 0.0),
        (40.0, 0.0),
        (40.0, 10.0),
        (10.0, 10.0),
        (10.0, 30.0),
        (0.0, 30.0),
    ];
    let angle = prism_at(world, 1, &corners, 0.0, 30.0);
    let corner = edge(world, angle, Vec3::new(10.0, 10.0, 0.0), Vec3::new(10.0, 10.0, 30.0));
    blended(world, angle, &[corner], BlendSection::circular(Law::Constant(4.0)));
    let rib = block(world, 2, Vec3::new(8.0, 8.0, 14.0), Vec3::new(30.0, 13.0, 16.0));
    let solid = world
        .boolean(angle, &[rib], BoolOp::Unite)
        .expect("the rib on the floor")
        .bodies[0];
    name_all(world);
    let round = world
        .body(solid)
        .faces()
        .find(|f| f.blend().is_some())
        .expect("the round, one face")
        .id();
    let flank = |z: f64| {
        world
            .body(solid)
            .faces()
            .find(|f| {
                let uv = f.inner_point();
                near(f.surface().eval(uv.x, uv.y).z, z) && near(f.normal(uv).z.abs(), 1.0)
            })
            .expect("a flank of the rib")
            .id()
    };
    let flanks = [flank(14.0), flank(16.0)];
    (solid, round, flanks)
}

#[test]
fn the_flanks_of_a_rib_that_notches_a_round_are_drafted_and_the_round_stays() {
    // The flanks of the rib drafted by 2° about the floor, the pull up: at the height h over the floor the rib is
    // 2 − 2 h tan 2° wide and 30 − x(h) long, where x(h) = 14 − √(16 − (4 − h)²) is the round. With a = 4 − h and
    // t = tan 2° the volume of the rib is ∫ (2 − 2 (4 − a) t) (16 + √(16 − a²)) da from a = 1 to 4. The round has no
    // sharp edge that could be read, as the rib interrupts its contact curve on the floor, before and after: it stays
    // the face it is, with a narrower notch.
    let mut world = World::new();
    let (body, round, flanks) = rib_in_a_round(&mut world);
    let round_name = world.face(round).name().clone();
    let result = drafted(&mut world, body, &flanks, (Vec3::new(0.0, 10.0, 0.0), Vec3::Y), 2.0).expect("drafted");
    let t = tan(radians(2.0));
    let under_arc = 4.0 * PI - sqrt(15.0) / 2.0 - 8.0 * asin(0.25);
    let moment = 15.0 * sqrt(15.0) / 3.0;
    let rib = 16.0 * (6.0 - 9.0 * t) + (2.0 - 8.0 * t) * under_arc + 2.0 * t * moment;
    let angle = 30.0 * (600.0 + 16.0 - 4.0 * PI);
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, angle + rib), "{volume} against {}", angle + rib);
    let rounds: Vec<_> = world.body(result[0]).faces().filter(|f| f.blend().is_some()).collect();
    assert_eq!(rounds.len(), 1);
    assert_eq!(*rounds[0].name(), round_name);
}

#[test]
fn a_round_drafted_alone_moves_away_from_its_side_and_loses_their_edge() {
    // Only the round by 3°, the pull up: above the bottom the drafted round lies inside the plane of the side, so the
    // images of the two faces do not meet beside their edge.
    let mut world = World::new();
    let (body, [side, round, _]) = rounded(&mut world);
    let edge = world
        .face(round)
        .lanes()
        .map(|lane| lane.edge().id())
        .find(|&e| world.edge(e).lanes().any(|lane| lane.face().id() == side))
        .expect("the edge between them");
    let failure = drafted(&mut world, body, &[round], (Vec3::ZERO, Vec3::Z), 3.0);
    assert_eq!(
        failure,
        Err(DraftError::Offset(LocalOperationError::Offset(SolidOffsetError::Skin(
            SkinError::EdgeLost(edge)
        ))))
    );
}

/// The profile of a wall: the rectangle [0, 30] × [0, 20] whose top runs as a cubic spline from (30, 20) to (0, 20)
/// over a bump, leaving both ends horizontally.
pub(crate) fn spline_wall(world: &mut World, height: f64) -> BodyId {
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(30.0, 20.0, 0.0),
        Vec3::new(25.0, 20.0, 0.0),
        Vec3::new(15.0, 28.0, 0.0),
        Vec3::new(5.0, 20.0, 0.0),
        Vec3::new(0.0, 20.0, 0.0),
    ];
    let spline = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ));
    let corners = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(30.0, 0.0, 0.0),
        Vec3::new(30.0, 20.0, 0.0),
        Vec3::new(0.0, 20.0, 0.0),
    ];
    let profile = ProfileLoop {
        segments: vec![
            segment(corners[0], corners[1], 1),
            segment(corners[1], corners[2], 2),
            ProfileSegment {
                curve: spline,
                t0: 0.0,
                t1: 1.0,
                direction: Direction::Along,
                name: entity(3),
            },
            segment(corners[3], corners[0], 4),
        ],
        corners: corners.to_vec(),
    };
    extruded(world, 1, 0.0, &[profile], height)
}

#[test]
fn a_spline_wall_drafted_is_the_sweep_of_its_ruling() {
    // The section at the height z is the profile with the spline moved in by δ = z · tan 3° along its normal; its ends
    // leave horizontally and run along the vertical sides, and the spline turns by nothing from end to end, so the
    // section loses δ · L, L the length of the spline: V = V₀ − L · tan 3° · h² / 2.
    let height = 15.0;
    let mut world = World::new();
    let body = spline_wall(&mut world, height);
    let before = world.body(body).mass_properties(1e-9).expect("converges").volume;
    let wall = world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Extrusion(_)))
        .expect("the spline wall")
        .id();
    let length = match world.face(wall).surface() {
        Surface::Extrusion(e) => e.profile().length(0.0, 1.0).expect("a length"),
        _ => unreachable!("the wall is an extrusion"),
    };
    let result = drafted(&mut world, body, &[wall], (Vec3::ZERO, Vec3::Z), 3.0).expect("a drafted wall");
    let expected = before - length * tan(radians(3.0)) * height * height / 2.0;
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, expected), "{volume} against {expected}");
    let drafted_wall = world
        .body(result[0])
        .faces()
        .find(|f| matches!(f.surface(), Surface::Sweep(_)))
        .expect("the sweep of the ruling");
    assert_eq!(drafted_wall.name(), world.face(wall).name());
}

#[test]
fn a_block_drafted_twice_is_the_block_drafted_once_by_the_second_angle() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
    let chosen = sides(&world, body);
    let names: Vec<Name> = chosen.iter().map(|&f| world.face(f).name().clone()).collect();
    let first = drafted(&mut world, body, &chosen, (Vec3::ZERO, Vec3::Z), 5.0).expect("a frustum");
    let again = by_name(&names, &world, first[0]);
    let second = drafted(&mut world, first[0], &again, (Vec3::ZERO, Vec3::Z), 3.0).expect("a frustum");
    let b = 40.0 - 40.0 * tan(radians(3.0));
    let volume = volume_of_one(&world, &second);
    assert!(near(volume, frustum(40.0, b, 20.0)), "{volume}");
}

#[test]
fn a_face_parallel_to_the_neutral_plane_and_a_sphere_are_refused_with_the_face() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
    let top = facing(&world, body, Vec3::Z);
    let refused = drafted(&mut world, body, &[top], (Vec3::ZERO, Vec3::Z), 3.0);
    assert_eq!(refused, Err(DraftError::NoNeutralCurve(top)));
    let mut world = World::new();
    let round = ball(&mut world, 1, Vec3::ZERO, 10.0);
    let face = world.body(round).faces().next().expect("a face").id();
    let refused = drafted(&mut world, round, &[face], (Vec3::ZERO, Vec3::Z), 3.0);
    assert_eq!(refused, Err(DraftError::NotDraftable(face)));
}

#[test]
fn the_walls_of_a_narrow_block_drafted_steeply_close_over_its_top() {
    // The block 10 × 10 × 20, its sides by 20°: they meet at the height 5 / tan 20° = 13.73739, below the top, which
    // vanishes: a pyramid of four triangular walls.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 20.0));
    let chosen = sides(&world, body);
    let result = drafted(&mut world, body, &chosen, (Vec3::ZERO, Vec3::Z), 20.0).expect("a pyramid");
    let apex = 5.0 / tan(radians(20.0));
    assert!((apex - 13.73739).abs() < 1e-5);
    let volume = volume_of_one(&world, &result);
    assert!(near(volume, 100.0 * apex / 3.0), "{volume}");
    assert!((volume - 457.913).abs() < 1e-3);
    assert_eq!(world.body(result[0]).faces().count(), 5);
}

#[test]
fn a_boss_drafted_past_its_apex_fails_where_the_drafted_surface_folds() {
    // The boss of radius 10 drafted by 3° about its foot narrows to its apex at the height 10 / tan 3° = 190.8: a boss
    // of height 180 is a frustum, one of height 200 needs the drafted surface beyond its fold.
    let wall_of = |world: &World, boss: BodyId| {
        world
            .body(boss)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .expect("the wall of the boss")
            .id()
    };
    let mut world = World::new();
    let boss = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 180.0);
    let wall = wall_of(&world, boss);
    let result = drafted(&mut world, boss, &[wall], (Vec3::ZERO, Vec3::Z), 3.0).expect("a frustum");
    let top = 10.0 - 180.0 * tan(radians(3.0));
    assert!(near(volume_of_one(&world, &result), cone_frustum(10.0, top, 180.0)));
    let mut world = World::new();
    let boss = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 200.0);
    let wall = wall_of(&world, boss);
    let failure = drafted(&mut world, boss, &[wall], (Vec3::ZERO, Vec3::Z), 3.0);
    assert_eq!(
        failure,
        Err(DraftError::Offset(LocalOperationError::Offset(SolidOffsetError::Skin(
            SkinError::SurfaceEnds(wall)
        ))))
    );
}
