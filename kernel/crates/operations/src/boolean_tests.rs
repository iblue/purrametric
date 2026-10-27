//! Tests of the boolean on extruded boxes and cylinders: holes, pockets, bosses, intersections, notches and steps,
//! cavities, touching and separate bodies, each checked for valid topology and geometry and for its volume.

use std::f64::consts::{PI, TAU};

use pm_analysis::prelude::*;
use pm_geometry::{Circle, Curve, Frame, Line, Plane};
use pm_naming::{Name, Token};
use pm_numerics::{Quadrature, Vec3, sin_cos, sqrt};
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
    let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    extruded_from(world, n, frame, loops, height)
}

/// Extrudes `loops` in the plane z = 0 of `frame` by `height` along its z axis into a solid named after `n`.
fn extruded_from(world: &mut World, n: u32, frame: Frame, loops: &[ProfileLoop], height: f64) -> BodyId {
    let plane = Plane::new(frame);
    let sheet = world
        .planar_sheet(plane, loops, name(Token::Region, n), name(Token::Body, n))
        .expect("a valid profile");
    let feature = name(Token::Extrude, n);
    let solid = world
        .extrude(sheet, frame.z() * height, name(Token::Body, n), |w, cell| {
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
    column_on(world, n, frame, r, height)
}

/// A cylinder of radius `r` about the z axis of `frame`, from its origin `height` along that axis.
fn column_on(world: &mut World, n: u32, frame: Frame, r: f64, height: f64) -> BodyId {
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
    extruded_from(world, n, frame, &loops, height)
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

#[test]
fn a_cup_with_a_crossed_cylinder_cut_through_its_wall_and_bottom() {
    // A part that did not build: a cup of radius 50 (wall 5, bottom 10) about z, and a cylinder of radius 36 about x
    // through (0, −24.61, 0) in the plane of its bottom, from x = 0 to 10, removed. Its side meets the wall and the
    // bottom of the cup in curves that only tracing gives, and the loops of the split faces of the cup take their
    // new lanes from intersections in other representations of the periodic parameter plane.
    let mut world = World::new();
    let cup = column(&mut world, 1, 0.0, 0.0, 50.0, 0.0, 50.0);
    let inside = column(&mut world, 2, 0.0, 0.0, 45.0, 50.0, -40.0);
    world
        .boolean(cup, &[inside], BoolOp::Subtract)
        .expect("the pocket of the cup");
    name_all(&mut world);
    let axis = Frame::new(Vec3::new(0.0, -24.61, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let tool = column_on(&mut world, 3, axis, 36.0, 10.0);
    // The removed volume, 6965.9408437304, is the integral over x in [0, 10] and z of the length in y of the disc of
    // the tool within the cup, computed separately (adaptive quadrature split at the kinks of the integrand).
    let cup_volume = PI * 50.0 * 50.0 * 50.0 - PI * 45.0 * 45.0 * 40.0;
    run(
        &mut world,
        cup,
        &[tool],
        BoolOp::Subtract,
        &[cup_volume - 6965.9408437304],
    );
}

/// The volume the cylinder of radius `r` about the line y = `c`, z = 0 along x, over x in [0, 10], removes from the
/// cup of [`a_cup_with_a_crossed_cylinder_cut_through_its_wall_and_bottom`] (radius 50 about z, wall 5, bottom 10):
/// the integral over x and z of the length in y of the disc of the cylinder within the material of the cup, split in
/// z at the kinks of the integrand. Independent of the boolean: no topology, no tessellation.
fn removed_from_cup(c: f64, r: f64) -> f64 {
    let target = 1e-9;
    let radii = |x: f64| (sqrt(50.0 * 50.0 - x * x), sqrt(45.0 * 45.0 - x * x));
    let length = |x: f64, z: f64| {
        let h2 = r * r - z * z;
        if h2 <= 0.0 {
            return 0.0;
        }
        let h = sqrt(h2);
        let within = |radius: f64| ((c + h).min(radius) - (c - h).max(-radius)).max(0.0);
        let (outer, inner) = radii(x);
        if z < 10.0 {
            within(outer)
        } else {
            within(outer) - within(inner)
        }
    };
    let area = |x: f64| {
        let (outer, inner) = radii(x);
        let mut kinks = vec![0.0, 10.0, r];
        for radius in [outer, inner] {
            for edge in [radius - c, radius + c] {
                if edge.abs() < r {
                    kinks.push(sqrt(r * r - edge * edge));
                }
            }
        }
        kinks.retain(|&z| (0.0..=r).contains(&z));
        kinks.sort_by(f64::total_cmp);
        kinks
            .windows(2)
            .map(|w| Quadrature::integrate(|z| length(x, z), w[0], w[1], target).expect("smooth between the kinks"))
            .sum::<f64>()
    };
    Quadrature::integrate(area, 0.0, 10.0, target).expect("smooth enough")
}

#[test]
fn crossed_cylinders_cut_the_cup_in_every_position() {
    // A sweep over the depth and the radius of the crossed cylinder: through the bottom only, through the bottom and
    // one or both walls, and inside the wall as a cavity; the volume against the integral.
    let cases = [
        (-24.61, 36.0),
        (-30.0, 36.0),
        (-40.0, 36.0),
        (-40.0, 20.0),
        (-46.0, 20.0),
        (-47.5, 2.0),
    ];
    let cup_volume = PI * 50.0 * 50.0 * 50.0 - PI * 45.0 * 45.0 * 40.0;
    for (c, r) in cases {
        let mut world = World::new();
        let cup = column(&mut world, 1, 0.0, 0.0, 50.0, 0.0, 50.0);
        let inside = column(&mut world, 2, 0.0, 0.0, 45.0, 50.0, -40.0);
        world
            .boolean(cup, &[inside], BoolOp::Subtract)
            .expect("the pocket of the cup");
        name_all(&mut world);
        let axis = Frame::new(Vec3::new(0.0, c, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
        let tool = column_on(&mut world, 3, axis, r, 10.0);
        let removed = removed_from_cup(c, r);
        assert!(removed > 0.0, "the cylinder at {c} with radius {r} reaches the cup");
        run(&mut world, cup, &[tool], BoolOp::Subtract, &[cup_volume - removed]);
    }
}

/// The volume a bar along x over [0, 100] with the cross section `corners` (a convex polygon in (y, z),
/// counterclockwise) shares with the cup of [`a_cup_with_a_crossed_cylinder_cut_through_its_wall_and_bottom`]: the
/// integral over x and z of the length in y of the slice of the polygon within the material of the cup, split in z at
/// the kinks of the integrand. Independent of the boolean.
fn shared_with_cup(corners: &[(f64, f64)]) -> f64 {
    let target = 1e-9;
    let n = corners.len();
    let edges: Vec<((f64, f64), (f64, f64))> = (0..n).map(|i| (corners[i], corners[(i + 1) % n])).collect();
    // The slice of the polygon at height z: the range of y between the edges it crosses.
    let slice = |z: f64| {
        let ys: Vec<f64> = edges
            .iter()
            .filter(|((_, z0), (_, z1))| z0.min(*z1) <= z && z <= z0.max(*z1) && z0 != z1)
            .map(|((y0, z0), (y1, z1))| y0 + (y1 - y0) * (z - z0) / (z1 - z0))
            .collect();
        let lo = ys.iter().fold(f64::INFINITY, |m, &y| m.min(y));
        let hi = ys.iter().fold(f64::NEG_INFINITY, |m, &y| m.max(y));
        (lo, hi)
    };
    // Beyond x = 45 the pocket ends: no inner radius.
    let radii = |x: f64| (sqrt(50.0 * 50.0 - x * x), sqrt((45.0 * 45.0 - x * x).max(0.0)));
    let length = |x: f64, z: f64| {
        let (lo, hi) = slice(z);
        if lo > hi {
            return 0.0;
        }
        let within = |radius: f64| (hi.min(radius) - lo.max(-radius)).max(0.0);
        let (outer, inner) = radii(x);
        if z < 10.0 {
            within(outer)
        } else {
            within(outer) - within(inner)
        }
    };
    let (z_lo, z_hi) = corners
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &(_, z)| {
            (lo.min(z), hi.max(z))
        });
    let area = |x: f64| {
        let (outer, inner) = radii(x);
        let mut kinks = vec![z_lo.max(0.0), z_hi.min(50.0), 10.0];
        kinks.extend(corners.iter().map(|&(_, z)| z));
        for ((y0, z0), (y1, z1)) in &edges {
            for radius in [outer, -outer, inner, -inner] {
                if y0 != y1 && (y0.min(*y1)..=y0.max(*y1)).contains(&radius) {
                    kinks.push(z0 + (z1 - z0) * (radius - y0) / (y1 - y0));
                }
            }
        }
        kinks.retain(|&z| z >= z_lo.max(0.0) && z <= z_hi.min(50.0));
        kinks.sort_by(f64::total_cmp);
        kinks.dedup();
        kinks
            .windows(2)
            .map(|w| Quadrature::integrate(|z| length(x, z), w[0], w[1], target).expect("smooth between the kinks"))
            .sum::<f64>()
    };
    Quadrature::integrate(area, 0.0, 50.0, target).expect("smooth enough")
}

#[test]
fn bars_through_the_cup_at_angles() {
    // A bar along x from the axis of the cup to x = 100, its cross section a rectangle turned by an angle about its
    // centre: its sides cut the wall of the cup in lines when it is not turned, otherwise obliquely in ellipses, which
    // are traced. Added to the cup; the volume against the integral.
    let cup_volume = PI * 50.0 * 50.0 * 50.0 - PI * 45.0 * 45.0 * 40.0;
    for angle in [0.0, 0.3, 0.7, 1.2] {
        let (s, c) = sin_cos(angle);
        let (centre, half) = ((-38.0, 6.0), (9.0, 14.0));
        let corners: Vec<(f64, f64)> = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
            .iter()
            .map(|&(p, q)| {
                let (y, z) = (p * half.0, q * half.1);
                (centre.0 + c * y - s * z, centre.1 + s * y + c * z)
            })
            .collect();
        let mut world = World::new();
        let cup = column(&mut world, 1, 0.0, 0.0, 50.0, 0.0, 50.0);
        let inside = column(&mut world, 2, 0.0, 0.0, 45.0, 50.0, -40.0);
        world
            .boolean(cup, &[inside], BoolOp::Subtract)
            .expect("the pocket of the cup");
        name_all(&mut world);
        let frame = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
        let at = |(y, z): (f64, f64)| frame.origin() + frame.x() * y + frame.y() * z;
        let points: Vec<Vec3> = corners.iter().map(|&p| at(p)).collect();
        let loops = [ProfileLoop {
            segments: (0..4)
                .map(|i| segment(points[i], points[(i + 1) % 4], i as u32 + 1))
                .collect(),
            corners: points.clone(),
        }];
        let bar = extruded_from(&mut world, 3, frame, &loops, 100.0);
        let shared = shared_with_cup(&corners);
        let bar_volume = 100.0 * 4.0 * half.0 * half.1;
        run(
            &mut world,
            cup,
            &[bar],
            BoolOp::Unite,
            &[cup_volume + bar_volume - shared],
        );
    }
}
