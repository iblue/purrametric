//! Tests of the oriented quantities on the mantle of a cylinder, once `Outward` and once `Inward`, and of a planned
//! face against a created one.

use std::f64::consts::{FRAC_PI_2, TAU};

use pm_geometry::{Circle, Circle2, Curve, Cylinder, Frame, Frame2, Line2, PCurve, Plane, Sphere, Surface};
use pm_naming::{Name, Token};
use pm_numerics::{Box2, Vec2, Vec3};
use pm_topology::{BodyKind, Direction, FaceId, FaceSpec, Facing, LaneSpec, LoopSpec, World};

use crate::prelude::*;

const EPS: f64 = 1e-12;

fn frame(z: f64) -> Frame {
    Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel")
}

fn rim(v: f64) -> PCurve {
    PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)))
}

/// The mantle of a cylinder of radius 2 and height 1 with the given facing; the bottom ring is passed `bottom`, the
/// top ring the other direction.
fn mantle(world: &mut World, facing: Facing, bottom: Direction) -> (FaceId, Vec<LaneSpec>) {
    let body = world.add_body(BodyKind::Sheet, Name::numbered(None, Token::Extrude, 1));
    let shell = world.add_shell(body);
    let ring = |w: &mut World, z: f64| {
        w.add_edge(
            Curve::Circle(Circle::new(frame(z), 2.0)),
            0.0,
            TAU,
            None,
            None,
            None,
            None,
        )
    };
    let (low, high) = (ring(world, 0.0), ring(world, 1.0));
    let lanes = vec![
        LaneSpec {
            edge: low,
            direction: bottom,
            pcurve: rim(0.0),
        },
        LaneSpec {
            edge: high,
            direction: bottom.reversed(),
            pcurve: rim(1.0),
        },
    ];
    let loops = lanes.iter().map(|l| LoopSpec { lanes: vec![l.clone()] }).collect();
    let surface = Surface::Cylinder(Cylinder::new(frame(0.0), 2.0));
    let face = world.add_face(
        shell,
        surface,
        facing,
        Name::numbered(None, Token::Extrude, 2),
        None,
        loops,
    );
    (face, lanes)
}

#[test]
fn outward_along_follows_the_geometry() {
    let mut world = World::new();
    let (face, _) = mantle(&mut world, Facing::Outward, Direction::Along);
    let f = world.face(face);
    assert!((f.normal(Vec2::new(0.0, 0.5)) - Vec3::X).length() < EPS);
    assert!((f.point(Vec2::new(FRAC_PI_2, 0.5)) - Vec3::new(0.0, 2.0, 0.5)).length() < EPS);
    assert!(!f.is_uv_mirrored());
    let lane = f.lanes().next().expect("the bottom ring");
    assert!((lane.tangent(0.0) - Vec3::new(0.0, 2.0, 0.0)).length() < EPS);
    assert!((lane.uv_tangent(0.0) - Vec2::new(1.0, 0.0)).length() < EPS);
    assert_eq!(lane.uv_range(), (0.0, TAU));
    let inward = lane.inward(0.0).normalized().expect("not zero");
    assert!(
        (inward - Vec3::Z).length() < EPS,
        "the mantle lies above its bottom ring"
    );
    let k = lane.normal_curvature(0.0).expect("no pole");
    assert!(
        (k + 0.5).abs() < EPS,
        "bends away from the outward normal: −1/r, got {k}"
    );
    assert!((lane.start_point() - Vec3::new(2.0, 0.0, 0.0)).length() < EPS);
    assert!((lane.end_point() - lane.start_point()).length() < 1e-9);
    let top = f.lanes().nth(1).expect("the top ring");
    assert!((top.tangent(0.0) - Vec3::new(0.0, -2.0, 0.0)).length() < EPS);
    assert!((top.uv_tangent(0.0) - Vec2::new(-1.0, 0.0)).length() < EPS);
    assert_eq!(top.uv_range(), (TAU, 0.0));
    assert!((top.inward(0.0).normalized().expect("not zero") + Vec3::Z).length() < EPS);
    let edge = top.edge();
    assert!(
        (edge.tangent(0.0) - Vec3::new(0.0, 2.0, 0.0)).length() < EPS,
        "the edge has no orientation"
    );
    assert!((edge.point(0.0) - Vec3::new(2.0, 0.0, 1.0)).length() < EPS);
    assert!((edge.length() - 2.0 * TAU).abs() < EPS, "a full circle of radius 2");
}

#[test]
fn inward_reverses_normal_curvature_and_the_tangent_in_the_plane() {
    let mut world = World::new();
    let (face, _) = mantle(&mut world, Facing::Inward, Direction::Against);
    let f = world.face(face);
    assert!((f.normal(Vec2::new(0.0, 0.5)) + Vec3::X).length() < EPS);
    assert!(f.is_uv_mirrored());
    let lane = f.lanes().next().expect("the bottom ring");
    assert!((lane.tangent(0.0) - Vec3::new(0.0, -2.0, 0.0)).length() < EPS);
    assert!(
        (lane.uv_tangent(0.0) - Vec2::new(1.0, 0.0)).length() < EPS,
        "Inward and Against cancel"
    );
    assert_eq!(lane.uv_range(), (0.0, TAU));
    let inward = lane.inward(0.0).normalized().expect("not zero");
    assert!(
        (inward - Vec3::Z).length() < EPS,
        "the same region as before: above the bottom ring"
    );
    let k = lane.normal_curvature(0.0).expect("no pole");
    assert!((k - 0.5).abs() < EPS, "bends towards the inward normal: +1/r, got {k}");
    let top = f.lanes().nth(1).expect("the top ring");
    assert!(
        (top.uv_tangent(0.0) - Vec2::new(-1.0, 0.0)).length() < EPS,
        "Inward and Along: −pcurve′"
    );
}

#[test]
fn the_box_in_the_parameter_plane() {
    let mut world = World::new();
    let (face, _) = mantle(&mut world, Facing::Outward, Direction::Along);
    let b = world.face(face).uv_box();
    assert!(b.min.x.abs() < EPS && (b.max.x - TAU).abs() < EPS);
    assert!(b.min.y.abs() < EPS && (b.max.y - 1.0).abs() < EPS);
    let body = world.add_body(BodyKind::Solid, Name::numbered(None, Token::Extrude, 3));
    let shell = world.add_shell(body);
    let sphere = Surface::Sphere(Sphere::new(frame(0.0), 1.0));
    let ball = world.add_face(
        shell,
        sphere,
        Facing::Outward,
        Name::numbered(None, Token::Extrude, 4),
        None,
        vec![],
    );
    assert_eq!(
        world.face(ball).uv_box(),
        Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2)),
        "without a loop the domain, the periodic direction over one period"
    );
}

#[test]
fn the_boxes_of_loops_and_planned_loops_make_the_box_of_the_face() {
    let mut world = World::new();
    let (face, lanes) = mantle(&mut world, Facing::Outward, Direction::Along);
    let f = world.face(face);
    let boxes: Vec<Box2> = f.loops().map(|l| l.uv_box()).collect();
    assert_eq!(boxes.len(), 2);
    assert!(
        boxes[0].max.y.abs() < EPS && (boxes[1].min.y - 1.0).abs() < EPS,
        "the bottom and the top rim"
    );
    assert_eq!(boxes[0].union(&boxes[1]), f.uv_box());
    let planned: Vec<LoopSpec> = lanes.into_iter().map(|l| LoopSpec { lanes: vec![l] }).collect();
    assert_eq!(f.spec_uv_box(&planned), f.uv_box());
    assert_eq!(f.spec_uv_box(&planned[..1]), boxes[0]);
}

#[test]
fn a_planned_face_has_the_quantities_of_the_created_one() {
    let mut world = World::new();
    let (face, lanes) = mantle(&mut world, Facing::Inward, Direction::Along);
    let spec = FaceSpec {
        surface: world.face(face).surface().clone(),
        facing: Facing::Inward,
        loops: lanes.iter().map(|l| LoopSpec { lanes: vec![l.clone()] }).collect(),
    };
    let created = world.face(face);
    let planned = world.face_spec(&spec);
    let uv = Vec2::new(1.0, 0.25);
    assert_eq!(created.normal(uv), planned.normal(uv));
    assert_eq!(created.point(uv), planned.point(uv));
    assert_eq!(created.uv_box(), planned.uv_box());
    for (lane, spec_lane) in created.lanes().zip(&lanes) {
        assert_eq!(lane.uv_tangent(0.3), planned.spec_uv_tangent(spec_lane, 0.3));
        assert_eq!(lane.uv_tangent(0.3), created.spec_uv_tangent(spec_lane, 0.3));
    }
}

/// A disc of radius 3 on the plane z = 0, bounded by a circle, with the given facing and direction of its lane.
fn disc(world: &mut World, facing: Facing, direction: Direction) -> FaceId {
    let body = world.add_body(BodyKind::Sheet, Name::numbered(None, Token::Extrude, 1));
    let shell = world.add_shell(body);
    let circle = world.add_edge(
        Curve::Circle(Circle::new(frame(0.0), 3.0)),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let uv = Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
    let lanes = vec![LaneSpec {
        edge: circle,
        direction,
        pcurve: PCurve::Circle2(Circle2::new(uv, 3.0)),
    }];
    let plane = Surface::Plane(Plane::new(frame(0.0)));
    world.add_face(
        shell,
        plane,
        facing,
        Name::numbered(None, Token::Extrude, 2),
        None,
        vec![LoopSpec { lanes }],
    )
}

#[test]
fn a_lane_bends_towards_its_face_in_the_parameter_plane() {
    // The disc lies inside its circle: run with the disc on the left, the circle bends left, by 1/3; Inward and
    // Against describe the same disc and cancel.
    for (facing, direction) in [
        (Facing::Outward, Direction::Along),
        (Facing::Inward, Direction::Against),
    ] {
        let mut world = World::new();
        let face = disc(&mut world, facing, direction);
        let f = world.face(face);
        let lane = f.lanes().next().expect("the circle");
        let k = lane.uv_curvature(0.5).expect("a circle has a tangent");
        assert!((k - 1.0 / 3.0).abs() < EPS, "{facing:?} {direction:?}: {k}");
        let spec = LaneSpec {
            edge: lane.edge().id(),
            direction,
            pcurve: lane.pcurve().clone(),
        };
        assert_eq!(f.spec_uv_curvature(&spec, 0.5), Some(k));
    }
    // Run the other way on an outward face, the hole of a plate: the plate lies outside, the circle bends right.
    let mut world = World::new();
    let face = disc(&mut world, Facing::Outward, Direction::Against);
    let lane = world.face(face).lanes().next().expect("the circle");
    assert!((lane.uv_curvature(0.5).expect("a tangent") + 1.0 / 3.0).abs() < EPS);
}
