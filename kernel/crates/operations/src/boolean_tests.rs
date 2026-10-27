//! Tests of the boolean on extruded boxes and cylinders: holes, pockets, bosses, intersections, notches and steps,
//! cavities, touching and separate bodies, each checked for valid topology and geometry and for its volume.

use std::f64::consts::{PI, TAU};

use pm_analysis::prelude::*;
use pm_geometry::{Circle, Curve, Frame, Line, Plane};
use pm_naming::{Name, Token};
use pm_numerics::Vec3;
use pm_topology::{BodyId, CheckScope, Direction, World};

use crate::prelude::*;
use crate::{BoolOp, BooleanResult, ProfileLoop, ProfileSegment, SweepCell, SweepEnd};

/// The relative target of the volumes.
const VOLUME_TARGET: f64 = 1e-9;

fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

/// The segment of a line from `a` to `b`.
fn segment(a: Vec3, b: Vec3, n: u32) -> ProfileSegment {
    let d = b - a;
    ProfileSegment {
        curve: Curve::Line(Line::new(a, d * (1.0 / d.length()))),
        t0: 0.0,
        t1: d.length(),
        direction: Direction::Along,
        name: Name::numbered(None, Token::Line, n),
    }
}

/// Extrudes `loops` in the plane z = `z` by `height` along z into a solid named after `n`.
fn extruded(world: &mut World, n: u32, z: f64, loops: &[ProfileLoop], height: f64) -> BodyId {
    let plane = Plane::new(Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel"));
    let sheet = world
        .planar_sheet(plane, loops, name(Token::Region, n), name(Token::Body, n))
        .expect("a valid profile");
    let feature = name(Token::Extrude, n);
    let solid = world
        .extrude(sheet, Vec3::new(0.0, 0.0, height), name(Token::Body, n), |w, cell| {
            let created = |role, sources| Some(Name::created(feature.clone(), role, sources));
            match cell {
                SweepCell::Side(e) => created(Token::Side, vec![w.edge(e).name().cloned().expect("named")]),
                SweepCell::Cap(_, SweepEnd::Start) => created(Token::Start, vec![]),
                SweepCell::Cap(_, SweepEnd::End) => created(Token::End, vec![]),
                SweepCell::Rail(_) | SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => None,
            }
        })
        .expect("a solid");
    world.remove_body(sheet);
    solid
}

/// A box from (x0, y0, z0) to (x1, y1, z1).
fn block(world: &mut World, n: u32, min: Vec3, max: Vec3) -> BodyId {
    let c = [
        Vec3::new(min.x, min.y, min.z),
        Vec3::new(max.x, min.y, min.z),
        Vec3::new(max.x, max.y, min.z),
        Vec3::new(min.x, max.y, min.z),
    ];
    let loops = [ProfileLoop {
        segments: (0..4).map(|i| segment(c[i], c[(i + 1) % 4], i as u32 + 1)).collect(),
        corners: c.to_vec(),
    }];
    extruded(world, n, min.z, &loops, max.z - min.z)
}

/// A cylinder about the vertical axis through (x, y) of radius `r` from z0, `height` up (negative: down).
fn column(world: &mut World, n: u32, x: f64, y: f64, r: f64, z0: f64, height: f64) -> BodyId {
    let frame = Frame::new(Vec3::new(x, y, z0), Vec3::Z, Vec3::X).expect("not parallel");
    let loops = [ProfileLoop {
        segments: vec![ProfileSegment {
            curve: Curve::Circle(Circle::new(frame, r)),
            t0: 0.0,
            t1: TAU,
            direction: Direction::Along,
            name: Name::numbered(None, Token::Circle, n),
        }],
        corners: vec![],
    }];
    extruded(world, n, z0, &loops, height)
}

/// The cube of edge 10 at the origin.
fn cube(world: &mut World) -> BodyId {
    block(world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0))
}

/// Names every edge and vertex from the faces around it, as the feature layer does at the end of a feature.
fn name_all(world: &mut World) {
    let edges: Vec<pm_topology::EdgeId> = world.edges().iter().map(|(e, _)| e).collect();
    for e in edges {
        let faces: Vec<Name> = world.edge(e).lanes().map(|l| l.face().name().clone()).collect();
        world.edge_mut(e).set_name(Name::edge(faces));
    }
    let vertices: Vec<pm_topology::VertexId> = world.vertices().iter().map(|(v, _)| v).collect();
    for v in vertices {
        let around: Vec<Name> = world
            .vertex(v)
            .edges()
            .flat_map(|e| e.lanes().map(|l| l.face().name().clone()).collect::<Vec<_>>())
            .collect();
        world.vertex_mut(v).set_name(Name::vertex(around));
    }
}

/// Runs the boolean and checks the result: valid topology and geometry, and the volumes of the bodies.
fn run(world: &mut World, target: BodyId, tools: &[BodyId], op: BoolOp, volumes: &[f64]) -> BooleanResult {
    let result = world.boolean(target, tools, op).expect("the boolean succeeds");
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_all(world);
    for &b in &result.bodies {
        assert_eq!(world.deep_check(Some(b)), vec![], "the full check of {b:?}");
    }
    let mut got: Vec<f64> = result
        .bodies
        .iter()
        .map(|&b| {
            world
                .body(b)
                .mass_properties(VOLUME_TARGET * 1000.0)
                .expect("converges")
                .volume
        })
        .collect();
    got.sort_by(f64::total_cmp);
    let mut want = volumes.to_vec();
    want.sort_by(f64::total_cmp);
    assert_eq!(got.len(), want.len(), "bodies: {got:?} against {want:?}");
    for (g, w) in got.iter().zip(&want) {
        assert!((g - w).abs() <= 1e-6 * w.max(1.0), "volume {g} against {w}");
    }
    result
}

#[test]
fn a_hole_through_a_cube() {
    let mut world = World::new();
    let target = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 5.0, 2.0, -1.0, 12.0);
    let r = run(
        &mut world,
        target,
        &[tool],
        BoolOp::Subtract,
        &[1000.0 - PI * 4.0 * 10.0],
    );
    assert_eq!(r.bodies, vec![target], "the target keeps its ID");
    assert_eq!(r.overlaps, vec![true]);
    let shell = world.body(target).outer_shell().expect("a shell");
    assert_eq!(shell.genus(), Ok(1));
    assert_eq!(world.body(target).faces().count(), 7);
}

#[test]
fn a_pocket_from_the_top_face() {
    let mut world = World::new();
    let target = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 5.0, 2.0, 10.0, -5.0);
    run(
        &mut world,
        target,
        &[tool],
        BoolOp::Subtract,
        &[1000.0 - PI * 4.0 * 5.0],
    );
    assert_eq!(
        world.body(target).faces().count(),
        8,
        "six sides, the wall and the floor of the pocket"
    );
}

#[test]
fn a_boss_on_the_top_face() {
    let mut world = World::new();
    let target = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 5.0, 2.0, 10.0, 5.0);
    let r = run(&mut world, target, &[tool], BoolOp::Unite, &[1000.0 + PI * 4.0 * 5.0]);
    assert_eq!(r.bodies, vec![target]);
    assert_eq!(r.overlaps, vec![false], "a boss sitting on a face shares no volume");
    assert_eq!(world.body(target).faces().count(), 8);
}

#[test]
fn a_cylinder_intersected_with_a_cube() {
    let mut world = World::new();
    let target = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 5.0, 2.0, -1.0, 12.0);
    run(&mut world, target, &[tool], BoolOp::Intersect, &[PI * 4.0 * 10.0]);
}

#[test]
fn a_notch_at_a_corner_and_a_step_flush_with_the_top() {
    let mut world = World::new();
    let target = cube(&mut world);
    let notch = block(&mut world, 2, Vec3::new(5.0, 5.0, -1.0), Vec3::new(15.0, 15.0, 11.0));
    run(&mut world, target, &[notch], BoolOp::Subtract, &[750.0]);
    let mut world = World::new();
    let target = cube(&mut world);
    let step = block(&mut world, 2, Vec3::new(5.0, -5.0, 5.0), Vec3::new(15.0, 15.0, 10.0));
    run(&mut world, target, &[step], BoolOp::Subtract, &[750.0]);
}

#[test]
fn a_cavity_inside_and_tools_that_miss_or_swallow() {
    let mut world = World::new();
    let target = cube(&mut world);
    let inner = block(&mut world, 2, Vec3::new(4.0, 4.0, 4.0), Vec3::new(6.0, 6.0, 6.0));
    let r = run(&mut world, target, &[inner], BoolOp::Subtract, &[992.0]);
    assert_eq!(
        world.body(r.bodies[0]).shells().count(),
        2,
        "an outer shell and a cavity"
    );
    let mut world = World::new();
    let target = cube(&mut world);
    let far = block(&mut world, 2, Vec3::new(20.0, 0.0, 0.0), Vec3::new(30.0, 10.0, 10.0));
    let r = run(&mut world, target, &[far], BoolOp::Subtract, &[1000.0]);
    assert_eq!(r.overlaps, vec![false]);
    let mut world = World::new();
    let target = cube(&mut world);
    let all = block(&mut world, 2, Vec3::new(-1.0, -1.0, -1.0), Vec3::new(11.0, 11.0, 11.0));
    let r = run(&mut world, target, &[all], BoolOp::Subtract, &[]);
    assert!(r.bodies.is_empty());
    assert_eq!(world.bodies().live(), 0);
}

#[test]
fn united_bodies_merge_where_they_share_a_face_and_stay_apart_otherwise() {
    let mut world = World::new();
    let target = cube(&mut world);
    let stacked = block(&mut world, 2, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 10.0, 15.0));
    let r = run(&mut world, target, &[stacked], BoolOp::Unite, &[1500.0]);
    assert_eq!(r.bodies, vec![target]);
    let mut world = World::new();
    let target = cube(&mut world);
    let apart = block(&mut world, 2, Vec3::new(20.0, 0.0, 0.0), Vec3::new(30.0, 10.0, 10.0));
    let r = run(&mut world, target, &[apart], BoolOp::Unite, &[1000.0, 1000.0]);
    assert_eq!(r.bodies.len(), 2);
    assert_eq!(
        world.body(r.bodies[1]).name(),
        &name(Token::Body, 2),
        "the tool keeps its name"
    );
}

#[test]
fn several_tools_one_after_the_other() {
    let mut world = World::new();
    let target = cube(&mut world);
    let a = column(&mut world, 2, 3.0, 3.0, 1.0, -1.0, 12.0);
    let b = column(&mut world, 3, 7.0, 7.0, 1.0, -1.0, 12.0);
    let r = run(
        &mut world,
        target,
        &[a, b],
        BoolOp::Subtract,
        &[1000.0 - 2.0 * PI * 10.0],
    );
    assert_eq!(r.overlaps, vec![true, true]);
    let shell = world.body(target).outer_shell().expect("a shell");
    assert_eq!(shell.genus(), Ok(2));
}

#[test]
fn faces_lying_partly_on_each_other() {
    let mut world = World::new();
    let target = cube(&mut world);
    let flush = block(&mut world, 2, Vec3::new(5.0, 0.0, 5.0), Vec3::new(15.0, 10.0, 15.0));
    run(&mut world, target, &[flush], BoolOp::Subtract, &[750.0]);
    let mut world = World::new();
    let target = cube(&mut world);
    let over_the_edge = column(&mut world, 2, 10.0, 5.0, 2.0, 10.0, 5.0);
    run(
        &mut world,
        target,
        &[over_the_edge],
        BoolOp::Unite,
        &[1000.0 + PI * 4.0 * 5.0],
    );
}

/// The touch line is imprinted, because the transversal circles end at it, and the edge would get four lanes.
#[test]
fn a_hole_touching_a_wall_fails_because_the_wall_has_no_thickness() {
    let mut world = World::new();
    let target = cube(&mut world);
    let tool = column(&mut world, 2, 2.0, 5.0, 2.0, -1.0, 12.0);
    let error = world
        .boolean(target, &[tool], BoolOp::Subtract)
        .expect_err("the wall would have no thickness");
    assert!(matches!(error, crate::BooleanError::NotManifold(..)), "{error:?}");
}
