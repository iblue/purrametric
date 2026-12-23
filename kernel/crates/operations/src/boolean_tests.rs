//! Tests of the boolean on extruded boxes and cylinders: holes, pockets, bosses, intersections, notches and steps,
//! cavities, touching and separate bodies, each checked for valid topology and geometry and for its volume.

use std::f64::consts::{PI, TAU};

use pm_analysis::prelude::*;
use std::sync::Arc;

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::Hints;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    ChainPiece, Circle, Curve, CurveEval, Ellipse, ExtrusionSurface, Frame, KnotVector, Line, Line2, Nurbs, PCurve,
    Plane, Surface,
};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, MAX_LOCAL_TOL, Quadrature, Transform, Vec3, asin, sin_cos, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckError, CheckScope, Direction, FaceId, Facing, LaneSpec, LoopSpec, World};

use crate::prelude::*;
use crate::tests::{faces_only, segment};
use crate::{
    BoolOp, BooleanError, BooleanResult, BoundaryEdge, BoundaryFace, BoundarySolid, BoundarySpec, ProfileContour,
    ProfileLoop, ProfileSegment, SweepCell, SweepEnd,
};

/// The relative target of the volumes.
const VOLUME_TARGET: f64 = 1e-9;

fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

/// Extrudes `loops` in the plane z = `z` by `height` along z into a solid named after `n`.
pub(crate) fn extruded(world: &mut World, n: u32, z: f64, loops: &[ProfileLoop], height: f64) -> BodyId {
    let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    extruded_from(world, n, frame, loops, height)
}

/// Extrudes `loops` in the plane z = 0 of `frame` by `height` along its z axis into a solid named after `n`.
pub(crate) fn extruded_from(world: &mut World, n: u32, frame: Frame, loops: &[ProfileLoop], height: f64) -> BodyId {
    extruded_along(world, n, frame, loops, frame.z() * height)
}

/// Extrudes `loops` in the plane z = 0 of `frame` by the vector `by` into a solid named after `n`; slanted where `by`
/// does not lie along the z axis of `frame`.
pub(crate) fn extruded_along(world: &mut World, n: u32, frame: Frame, loops: &[ProfileLoop], by: Vec3) -> BodyId {
    let plane = Plane::new(frame);
    let sheet = world
        .planar_sheet(plane, loops, name(Token::Region, n), name(Token::Body, n))
        .expect("a valid profile");
    let feature = name(Token::Extrude, n);
    let solid = world
        .extrude(sheet, by, name(Token::Body, n), |w, cell| {
            let created = |role, sources| Some(Name::created(feature.clone(), role, sources));
            match cell {
                SweepCell::Side(e, _) => created(Token::Side, vec![w.edge(e).name().cloned().expect("named")]),
                SweepCell::Cap(_, SweepEnd::Start) => created(Token::Start, vec![]),
                SweepCell::Cap(_, SweepEnd::End) => created(Token::End, vec![]),
                SweepCell::Rail(..) | SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => None,
            }
        })
        .expect("a solid");
    world.remove_body(sheet);
    solid
}

/// A box from (x0, y0, z0) to (x1, y1, z1).
pub(crate) fn block(world: &mut World, n: u32, min: Vec3, max: Vec3) -> BodyId {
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
pub(crate) fn column(world: &mut World, n: u32, x: f64, y: f64, r: f64, z0: f64, height: f64) -> BodyId {
    let frame = Frame::new(Vec3::new(x, y, z0), Vec3::Z, Vec3::X).expect("not parallel");
    column_on(world, n, frame, r, height)
}

/// A cylinder of radius `r` about the z axis of `frame`, from its origin `height` along that axis.
pub(crate) fn column_on(world: &mut World, n: u32, frame: Frame, r: f64, height: f64) -> BodyId {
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
pub(crate) fn cube(world: &mut World) -> BodyId {
    block(world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0))
}

/// Names every edge and vertex from the faces around it, as the feature layer does at the end of a feature.
pub(crate) fn name_all(world: &mut World) {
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

/// Asserts that no body of the result has a slit, an edge with both lanes in one loop.
fn assert_no_slits(world: &World, result: &BooleanResult) {
    for &b in &result.bodies {
        let slits: Vec<_> = world.body(b).edges().filter(|e| e.is_slit()).map(|e| e.id()).collect();
        assert_eq!(slits, vec![], "the slits of {b:?}");
    }
}

/// The reflection of the cross-check of [`run`], in the plane x = 0: it negates one coordinate exactly, so the images
/// of the operands meet exactly as the operands do, also where a test places them at the limit of a tolerance, and
/// only the handedness differs.
pub(crate) fn mirror() -> Transform {
    Transform::from_reflection(Vec3::ZERO, Vec3::X)
}

/// Runs the boolean and checks the result: valid topology and geometry without slits, and the volumes of the bodies.
/// The same boolean of the mirror images of the operands, in a copy of the world, must give bodies of the same
/// volumes: a reflection reverses the handedness of every frame and the facing of every face, which no result may
/// depend on.
pub(crate) fn run(world: &mut World, target: BodyId, tools: &[BodyId], op: BoolOp, volumes: &[f64]) -> BooleanResult {
    let mut mirrored = world.clone();
    for &body in std::iter::once(&target).chain(tools) {
        mirrored
            .transform_body(body, &mirror())
            .expect("a rigid motion has an image of every body");
    }
    let image = mirrored
        .boolean(target, tools, op)
        .expect("the boolean of the mirror images succeeds");
    checked(&mut mirrored, &image, volumes);
    let result = world.boolean(target, tools, op).expect("the boolean succeeds");
    checked(world, &result, volumes);
    result
}

/// Checks the result of a boolean: valid topology and geometry without slits, and the volumes of the bodies.
fn checked(world: &mut World, result: &BooleanResult, volumes: &[f64]) {
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_no_slits(world, result);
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

/// The shape of the bodies of a result: per body (sorted) its number of faces, edges and vertices and its volume.
fn shape(world: &World, bodies: &[BodyId]) -> Vec<(usize, usize, usize, f64)> {
    let mut shapes: Vec<(usize, usize, usize, f64)> = bodies
        .iter()
        .map(|&b| {
            let body = world.body(b);
            let volume = body.mass_properties(VOLUME_TARGET * 1000.0).expect("converges").volume;
            (
                body.faces().count(),
                body.edges().count(),
                body.vertices().count(),
                volume,
            )
        })
        .collect();
    shapes.sort_by(|a, b| a.partial_cmp(b).expect("finite volumes"));
    shapes
}

#[test]
fn tools_apart_taken_together_give_what_they_give_one_after_the_other() {
    // The special case (tools whose boxes lie apart, taken in one batch) against the general one (one boolean per
    // tool): two holes, a block beside the cube that misses it, a cavity, and for the union two bosses and a block
    // apart.
    let subtract = |world: &mut World| {
        let target = cube(world);
        let tools = [
            column(world, 2, 3.0, 3.0, 1.0, -1.0, 12.0),
            column(world, 3, 7.0, 7.0, 1.0, -1.0, 12.0),
            block(world, 4, Vec3::new(20.0, 0.0, 0.0), Vec3::new(30.0, 10.0, 10.0)),
            block(world, 5, Vec3::new(4.5, 0.5, 4.0), Vec3::new(5.5, 1.5, 6.0)),
        ];
        (target, tools)
    };
    let unite = |world: &mut World| {
        let target = cube(world);
        let tools = [
            column(world, 2, 3.0, 3.0, 1.0, 9.0, 3.0),
            column(world, 3, 7.0, 7.0, 1.0, 9.0, 3.0),
            block(world, 4, Vec3::new(20.0, 0.0, 0.0), Vec3::new(30.0, 10.0, 10.0)),
        ];
        (target, tools.to_vec())
    };
    let hole = 2.0 * PI * 10.0;
    let mut together = World::new();
    let (target, tools) = subtract(&mut together);
    let r = run(&mut together, target, &tools, BoolOp::Subtract, &[1000.0 - hole - 2.0]);
    assert_eq!(r.overlaps, vec![true, true, false, true]);
    let mut apart = World::new();
    let (target, tools) = subtract(&mut apart);
    let mut overlaps = Vec::new();
    for tool in tools {
        overlaps.extend(
            apart
                .boolean(target, &[tool], BoolOp::Subtract)
                .expect("succeeds")
                .overlaps,
        );
    }
    assert_eq!(overlaps, r.overlaps);
    assert_eq!(shape(&together, &r.bodies), shape(&apart, &[target]));
    let boss = 2.0 * PI * 2.0;
    let mut together = World::new();
    let (target, tools) = unite(&mut together);
    let r = run(&mut together, target, &tools, BoolOp::Unite, &[1000.0 + boss, 1000.0]);
    assert_eq!(r.overlaps, vec![true, true, false]);
    let mut apart = World::new();
    let (target, tools) = unite(&mut apart);
    let mut bodies = vec![target];
    for tool in tools {
        bodies = apart.boolean(target, &[tool], BoolOp::Unite).expect("succeeds").bodies;
        bodies.retain(|&b| b != target);
        bodies.insert(0, target);
    }
    assert_eq!(shape(&together, &r.bodies), shape(&apart, &bodies));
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

/// Names the cells of a thickening after the sheet: its front, its back, and its sides after their edges.
fn thickened_cell(cell: crate::ThickenCell<'_>) -> Name {
    let feature = name(Token::Thicken, 1);
    match cell {
        crate::ThickenCell::Front(source) => Name::created(feature, Token::Front, vec![source.clone()]),
        crate::ThickenCell::Behind(source) => Name::created(feature, Token::Back, vec![source.clone()]),
        crate::ThickenCell::Side { name, .. } => {
            Name::created(feature, Token::Side, name.into_iter().cloned().collect())
        }
    }
}

/// A sheet on `surface` bounded by the polygons `loops` in its parameters, thickened in front by `depth`.
fn slab(world: &mut World, n: u32, surface: &Surface, loops: &[Vec<pm_numerics::Vec2>], depth: f64) -> BodyId {
    let sheet = world
        .surface_sheet(
            surface.clone(),
            loops,
            Facing::Outward,
            name(Token::Face, n),
            name(Token::Body, n),
        )
        .expect("corners apart");
    name_all(world);
    let done = world
        .thicken(sheet, depth, 0.0, thickened_cell)
        .expect("the sheet thickens");
    world.merge_faces_along(&done.edges);
    name_all(world);
    done.body
}

#[test]
fn slabs_whose_ends_lie_on_one_offset_surface_and_touch_along_a_rim_unite() {
    // A saddle given as a NURBS surface, an octagon on it and the square sheet around it with the octagon as a hole,
    // each thickened by 0.5: the ends of both lie on the offset surface of the saddle by 0.5 and only touch, along the
    // rim of the hole. United, they are the slab of the whole square.
    let breaks = vec![-1.0, 0.0, 1.0];
    let (saddle, _) = pm_geometry::NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| {
        Ok(Vec3::new(10.0 * x, 10.0 * y, 2.0 * x * y))
    })
    .expect("fits");
    let saddle = Surface::Nurbs(Arc::new(saddle));
    let square = [(-0.8, -0.8), (0.8, -0.8), (0.8, 0.8), (-0.8, 0.8)]
        .map(|(u, v)| pm_numerics::Vec2::new(u, v))
        .to_vec();
    let corners = 8;
    let octagon: Vec<_> = (0..corners)
        .map(|k| {
            let (s, c) = sin_cos(TAU * (k as f64 + 0.5) / corners as f64);
            pm_numerics::Vec2::new(0.25 * c, 0.25 * s)
        })
        .collect();
    let hole: Vec<_> = octagon.iter().rev().copied().collect();
    let depth = 0.5;
    let volume = |world: &World, body: BodyId| {
        world
            .body(body)
            .mass_properties(VOLUME_TARGET * 1000.0)
            .expect("converges")
            .volume
    };
    let mut whole = World::new();
    let all = slab(&mut whole, 1, &saddle, std::slice::from_ref(&square), depth);
    let all = volume(&whole, all);
    let mut world = World::new();
    let rest = slab(&mut world, 1, &saddle, &[square, hole], depth);
    let middle = slab(&mut world, 2, &saddle, &[octagon], depth);
    let ends = |body: BodyId| {
        world
            .body(body)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Offset(_)))
            .map(|f| f.surface().clone())
            .collect::<Vec<_>>()
    };
    let (outer, inner) = (ends(rest), ends(middle));
    assert!(
        outer.len() == 1 && inner.len() == 1 && outer[0] == inner[0],
        "{outer:?} and {inner:?}"
    );
    let parts = volume(&world, rest) + volume(&world, middle);
    assert!(
        (parts - all).abs() <= 1e-6 * all,
        "the parts {parts} against the whole {all}"
    );
    run(&mut world, rest, &[middle], BoolOp::Unite, &[all]);
}

#[test]
fn a_pin_on_the_round_end_of_a_slot_shares_half_its_circle_with_the_arc() {
    // A plate 2 thick whose outline ends in a half circle of radius 1 about (4, 0), and a pin of radius 1 about the
    // same axis on its top, 3 high, then under its bottom. The circle of the pin splits at (4, ±1) into two halves between the same two
    // vertices: one lies on the arc of the plate, the other on its top. Each half pairs with its own counterpart, and
    // the curve of the arc on the mantle of the pin joins the loop there in whatever period it was found.
    let mut world = World::new();
    let (length, r, thick, high) = (4.0, 1.0, 2.0, 3.0);
    let corners = [
        Vec3::new(0.0, -r, 0.0),
        Vec3::new(length, -r, 0.0),
        Vec3::new(length, r, 0.0),
        Vec3::new(0.0, r, 0.0),
    ];
    let arc_frame = Frame::new(Vec3::new(length, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    let arc = ProfileSegment {
        curve: Curve::Circle(Circle::new(arc_frame, r)),
        t0: -PI / 2.0,
        t1: PI / 2.0,
        direction: Direction::Along,
        name: Name::numbered(None, Token::Arc, 1),
    };
    let loops = [ProfileLoop {
        segments: vec![
            segment(corners[0], corners[1], 1),
            arc,
            segment(corners[2], corners[3], 2),
            segment(corners[3], corners[0], 3),
        ],
        corners: corners.to_vec(),
    }];
    let area = 2.0 * r * length + PI * r * r / 2.0;
    let volume = area * thick + PI * r * r * high;
    let plate = extruded(&mut world, 1, 0.0, &loops, thick);
    let pin = column(&mut world, 2, length, 0.0, r, thick, high);
    run(&mut world, plate, &[pin], BoolOp::Unite, &[volume]);
    // The same pin under the plate, its axis pointing down.
    let mut world = World::new();
    let plate = extruded(&mut world, 1, 0.0, &loops, thick);
    let down = Frame::new(Vec3::new(length, 0.0, 0.0), -Vec3::Z, Vec3::X).expect("not parallel");
    let pin = column_on(&mut world, 2, down, r, high);
    run(&mut world, plate, &[pin], BoolOp::Unite, &[volume]);
}

/// Asserts that every body of `bodies` is a cube of edge 10: one shell, 6 faces, 12 edges and 8 vertices of its own.
fn assert_cubes(world: &World, bodies: &[BodyId]) {
    let mut vertices = Vec::new();
    for &b in bodies {
        assert_eq!(world.body(b).shells().count(), 1);
        assert_eq!(counts(world, b), (6, 12, 8), "the counts of {b:?}");
        vertices.extend(world.body(b).vertices().map(|v| v.id()));
    }
    let all = vertices.len();
    vertices.sort_unstable();
    vertices.dedup();
    assert_eq!(vertices.len(), all, "no vertex is shared between the bodies");
}

/// A box of 20 by 20 by 10 with the quarter at x, y ≥ 10 left, after the quarter at x ≥ 10, y ≤ 10 was removed, and
/// the tool that removes the quarter at x ≤ 10, y ≥ 10, `low` to `high` in z.
fn ell_and_quarter(world: &mut World, low: f64, high: f64) -> (BodyId, BodyId) {
    let target = block(world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
    let first = block(world, 2, Vec3::new(10.0, -10.0, -5.0), Vec3::new(30.0, 10.0, 15.0));
    let ell = run(world, target, &[first], BoolOp::Subtract, &[3000.0]).bodies[0];
    let second = block(world, 3, Vec3::new(-10.0, 10.0, low), Vec3::new(10.0, 30.0, high));
    (ell, second)
}

#[test]
fn a_subtraction_that_leaves_two_cubes_touching_along_an_edge_gives_two_bodies() {
    // The second tool leaves [0, 10]² and [10, 20]² (× [0, 10]), which touch along x = y = 10. There each operand has
    // an edge with a face of either cube; paired by the wedges of material, the cubes part.
    let mut world = World::new();
    let (ell, tool) = ell_and_quarter(&mut world, -5.0, 15.0);
    let r = run(&mut world, ell, &[tool], BoolOp::Subtract, &[1000.0, 1000.0]);
    assert_eq!(r.bodies.len(), 2);
    assert_eq!(r.bodies[0], ell, "the target keeps its ID");
    assert_eq!(r.overlaps, vec![true]);
    assert_cubes(&world, &r.bodies);
    for &b in &r.bodies {
        assert_eq!(
            world.body(b).name(),
            &name(Token::Body, 1),
            "a piece is named after the target"
        );
    }
    let along_line = |b: BodyId| {
        world
            .body(b)
            .edges()
            .filter(|e| {
                let m = e.middle();
                (m.x - 10.0).abs() < 1e-12 && (m.y - 10.0).abs() < 1e-12
            })
            .map(|e| e.id())
            .collect::<Vec<_>>()
    };
    let (a, b) = (along_line(r.bodies[0]), along_line(r.bodies[1]));
    assert_eq!((a.len(), b.len()), (1, 1), "each cube has its own edge at the line");
    assert_ne!(a, b);
    for &e in r.edges.iter() {
        assert!(world.edges().try_get(e).is_some(), "the result names live edges only");
    }
    assert!(r.edges.contains(&a[0]) && r.edges.contains(&b[0]));
}

#[test]
fn a_union_of_two_cubes_touching_along_an_edge_gives_two_bodies_without_pairing_anew() {
    // The special case against the general one above: united, each operand's edge at the line bounds its own wedge of
    // material already, and the cubes stay two bodies as they are.
    let mut world = World::new();
    let target = cube(&mut world);
    let tool = block(&mut world, 2, Vec3::new(10.0, 10.0, 0.0), Vec3::new(20.0, 20.0, 10.0));
    let r = run(&mut world, target, &[tool], BoolOp::Unite, &[1000.0, 1000.0]);
    assert_eq!(r.bodies, vec![target, tool], "each keeps its body");
    assert_eq!(r.overlaps, vec![false]);
    assert_cubes(&world, &r.bodies);
}

#[test]
fn tools_that_only_touch_the_target_are_united_with_each_other() {
    // Both tools touch the cube along x = y = 10, the lower below z = 5, the upper above: both are set aside, and they
    // share the face z = 5, so the union leaves the cube and one body of both tools.
    let mut world = World::new();
    let target = cube(&mut world);
    let lower = block(&mut world, 2, Vec3::new(10.0, 10.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
    let upper = block(&mut world, 3, Vec3::new(10.0, 10.0, 5.0), Vec3::new(20.0, 20.0, 10.0));
    let r = run(&mut world, target, &[lower, upper], BoolOp::Unite, &[1000.0, 1000.0]);
    assert_eq!(r.bodies[0], target, "the cube keeps its body");
    assert_eq!(r.overlaps, vec![false, false]);
}

#[test]
fn a_union_leaves_the_same_bodies_whatever_the_order_of_its_tools() {
    // The tools of the test above in the other order: the upper first. Both are set aside again, and the result is
    // the same.
    let mut world = World::new();
    let target = cube(&mut world);
    let lower = block(&mut world, 2, Vec3::new(10.0, 10.0, 0.0), Vec3::new(20.0, 20.0, 5.0));
    let upper = block(&mut world, 3, Vec3::new(10.0, 10.0, 5.0), Vec3::new(20.0, 20.0, 10.0));
    let r = run(&mut world, target, &[upper, lower], BoolOp::Unite, &[1000.0, 1000.0]);
    assert_eq!(r.bodies[0], target, "the cube keeps its body");
}

#[test]
fn cubes_touching_along_an_edge_that_hang_together_elsewhere_fail() {
    // The second tool removes only the lower half of the quarter at x ≤ 10, y ≥ 10: the cubes below z = 5 touch along
    // x = y = 10 and hang together through the slab above, a wall of no thickness along the line.
    let mut world = World::new();
    let (ell, tool) = ell_and_quarter(&mut world, -5.0, 5.0);
    let error = world
        .boolean(ell, &[tool], BoolOp::Subtract)
        .expect_err("one body touching itself along a line");
    assert!(matches!(error, crate::BooleanError::NotManifold(..)), "{error:?}");
}

/// The cube of 20 with the octants (x, y, z) ∈ {0, 1}³ of edge 10, of which (0, 0, 0), (1, 0, 0), (1, 1, 0) and
/// (1, 1, 1) are left: a chain of four octants, each sharing a face with the next, around the centre (10, 10, 10).
fn chain_of_octants(world: &mut World) -> BodyId {
    let target = block(world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 20.0));
    let column = block(world, 2, Vec3::new(-10.0, 10.0, -10.0), Vec3::new(10.0, 30.0, 30.0));
    let target = run(world, target, &[column], BoolOp::Subtract, &[6000.0]).bodies[0];
    let slab = block(world, 3, Vec3::new(-10.0, -10.0, 10.0), Vec3::new(30.0, 10.0, 30.0));
    run(world, target, &[slab], BoolOp::Subtract, &[4000.0]).bodies[0]
}

#[test]
fn a_subtraction_that_leaves_two_cubes_touching_at_a_corner_gives_two_bodies() {
    // Removing the octants (1, 0, 0) and (1, 1, 0) of the chain leaves (0, 0, 0) and (1, 1, 1), which touch at the
    // centre; the edges of both operands end there, so the vertices are joined, and separated again by their fans.
    let mut world = World::new();
    let chain = chain_of_octants(&mut world);
    let tool = block(
        &mut world,
        4,
        Vec3::new(10.0, -10.0, -10.0),
        Vec3::new(30.0, 30.0, 10.0),
    );
    let r = run(&mut world, chain, &[tool], BoolOp::Subtract, &[1000.0, 1000.0]);
    assert_eq!(r.bodies.len(), 2);
    assert_eq!(r.bodies[0], chain, "the target keeps its ID");
    assert_cubes(&world, &r.bodies);
    let centre = Vec3::new(10.0, 10.0, 10.0);
    let (a, b) = (
        vertex_at(&world, r.bodies[0], centre),
        vertex_at(&world, r.bodies[1], centre),
    );
    assert_ne!(a, b, "each cube has its own vertex at the centre");
}

#[test]
fn cubes_touching_at_a_corner_that_hang_together_elsewhere_fail() {
    // A bar from the outside of (0, 0, 0) over the top to (1, 1, 1) joins the two cubes of the test above: one body
    // pinched at the centre.
    let mut world = World::new();
    let chain = chain_of_octants(&mut world);
    let up = block(&mut world, 4, Vec3::new(-5.0, 0.0, 0.0), Vec3::new(0.0, 10.0, 25.0));
    let over = block(&mut world, 5, Vec3::new(-5.0, 0.0, 20.0), Vec3::new(20.0, 20.0, 25.0));
    let chain = run(&mut world, chain, &[up], BoolOp::Unite, &[5250.0]).bodies[0];
    let chain = run(&mut world, chain, &[over], BoolOp::Unite, &[5250.0 + 2500.0 - 250.0]).bodies[0];
    let tool = block(
        &mut world,
        6,
        Vec3::new(10.0, -10.0, -10.0),
        Vec3::new(30.0, 30.0, 10.0),
    );
    let error = world
        .boolean(chain, &[tool], BoolOp::Subtract)
        .expect_err("one body touching itself in a point");
    assert!(matches!(error, crate::BooleanError::NotManifold(..)), "{error:?}");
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

/// A prism about z whose cross section is the polygon `corners` in the plane z = `z`, `height` high.
pub(crate) fn prism_at(world: &mut World, n: u32, corners: &[(f64, f64)], z: f64, height: f64) -> BodyId {
    let points: Vec<Vec3> = corners.iter().map(|&(x, y)| Vec3::new(x, y, z)).collect();
    let count = points.len();
    let loops = [ProfileLoop {
        segments: (0..count)
            .map(|i| segment(points[i], points[(i + 1) % count], i as u32 + 1))
            .collect(),
        corners: points,
    }];
    extruded(world, n, z, &loops, height)
}

/// A prism about z whose cross section is the polygon `corners` in the plane z = −30, 60 high.
pub(crate) fn prism(world: &mut World, n: u32, corners: &[(f64, f64)]) -> BodyId {
    prism_at(world, n, corners, -30.0, 60.0)
}

#[test]
fn a_slanted_plane_cuts_a_cylinder_in_a_whole_ellipse() {
    // A cylinder of radius 10 about y from y = −30 to 30, and a prism whose side y = −20 + x / 2 crosses it
    // obliquely: the ellipse lies wholly in the side of the cylinder, a ring. What remains below the plane has the
    // volume ∫∫ (10 + x / 2) over the disc, 1000π. In every frame of the cylinder: with its axis along −y (as a sketch
    // on Front gives it), the curve of the ellipse in the parameter plane winds backwards, and a path of the
    // classification met its start in one copy and its end in the next, counting the crossing twice.
    for axis in [
        Frame::new(Vec3::new(0.0, -30.0, 0.0), Vec3::Y, Vec3::Z).expect("not parallel"),
        Frame::new(Vec3::new(0.0, 30.0, 0.0), -Vec3::Y, Vec3::X).expect("not parallel"),
        Frame::new(Vec3::new(0.0, 30.0, 0.0), -Vec3::Y, Vec3::Z).expect("not parallel"),
        Frame::new(Vec3::new(0.0, -30.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel"),
    ] {
        let mut world = World::new();
        let cylinder = column_on(&mut world, 1, axis, 10.0, 60.0);
        let tool = prism(
            &mut world,
            2,
            &[(-30.0, -35.0), (30.0, -5.0), (30.0, 40.0), (-30.0, 40.0)],
        );
        run(&mut world, cylinder, &[tool], BoolOp::Subtract, &[1000.0 * PI]);
    }
}

#[test]
fn a_bore_touching_the_wall_from_inside_crosses_its_own_intersection() {
    // A cylinder of radius 10 about z from z = −20 to 20 and one of radius 5 about the x-parallel axis at y = 5 from
    // x = −20 to 20: the small one touches the wall of the large one from inside at (0, 10, 0), where their
    // intersection, a figure eight, crosses itself. United, the boundary there is the upper of both surfaces, a
    // vertex with four edges; the common part is ∫ 2√(100 − y²) · 2√(25 − (y − 5)²) dy over [0, 10] =
    // 1270.66448382136 (computed separately). Removed, the material is left in two opposite wedges at the crossing,
    // which touch at their tips: a wall of no thickness.
    let common = 1270.6644838213647;
    let bodies = |world: &mut World| {
        let big = column(world, 1, 0.0, 0.0, 10.0, -20.0, 40.0);
        let axis = Frame::new(Vec3::new(-20.0, 5.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
        (big, column_on(world, 2, axis, 5.0, 40.0))
    };
    let mut world = World::new();
    let (big, small) = bodies(&mut world);
    run(
        &mut world,
        big,
        &[small],
        BoolOp::Unite,
        &[PI * 100.0 * 40.0 + PI * 25.0 * 40.0 - common],
    );
    let mut world = World::new();
    let (big, small) = bodies(&mut world);
    let error = world
        .boolean(big, &[small], BoolOp::Subtract)
        .expect_err("the wall would have no thickness at the crossing");
    assert!(matches!(error, crate::BooleanError::NotManifold(..)), "{error:?}");
}

/// A pipe of radii `outer` and `inner` about the z axis of `frame`, from its origin `height` along that axis.
pub(crate) fn pipe_on(
    world: &mut World,
    n: u32,
    frame: Frame,
    outer: f64,
    inner: f64,
    height: f64,
    seam: f64,
) -> BodyId {
    let ring = |r: f64, direction: Direction, k: u32| ProfileLoop {
        segments: vec![ProfileSegment {
            curve: Curve::Circle(Circle::new(frame, r)),
            t0: seam,
            t1: seam + TAU,
            direction,
            name: Name::numbered(None, Token::Circle, k),
        }],
        corners: vec![],
    };
    let loops = [
        ring(outer, Direction::Along, 2 * n),
        ring(inner, Direction::Against, 2 * n + 1),
    ];
    extruded_from(world, n, frame, &loops, height)
}

#[test]
fn two_pipes_of_equal_radii_crossing_enclose_a_cavity() {
    // Pipes of outer radius 10 and inner radius 8, about z and about x, 40 long, added: the outer cylinders cross in
    // two ellipses with junctions, and so do the inner ones. The wall of each pipe runs across the bore of the other,
    // so the four bores end blind at the walls, and the space inside both bores is closed all round: a cavity, the
    // second shell, bounded by four pieces of the inner cylinders that meet at the junctions of the inner ellipses.
    // The volume 2 · 1440π − 731.173830190161 is the union of the annular solids, the common part from the Steinmetz
    // solids C₁₀ ∩ D₁₀ − C₈ ∩ D₁₀ − C₁₀ ∩ D₈ + C₈ ∩ D₈ (computed separately).
    let mut world = World::new();
    let z = Frame::new(Vec3::new(0.0, 0.0, -20.0), Vec3::Z, Vec3::X).expect("not parallel");
    let x = Frame::new(Vec3::new(-20.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let a = pipe_on(&mut world, 1, z, 10.0, 8.0, 40.0, 0.0);
    let b = pipe_on(&mut world, 2, x, 10.0, 8.0, 40.0, 0.0);
    let result = run(
        &mut world,
        a,
        &[b],
        BoolOp::Unite,
        &[2.0 * 1440.0 * PI - 731.173830190161],
    );
    let body = world.body(result.bodies[0]);
    let faces: Vec<usize> = body.shells().map(|s| s.faces().count()).collect();
    assert_eq!(faces.len(), 2, "the outer shell and the cavity");
    assert!(faces.contains(&4), "the cavity has four faces: {faces:?}");
}

#[test]
fn a_slanted_cut_touching_the_end_of_a_cylinder() {
    // As in a_slanted_plane_cuts_a_cylinder_in_a_whole_ellipse, with the side y = −25 + x / 2: the ellipse touches the
    // circle at the end y = −30 at (−10, −30, 0), where the side of the cylinder that remains narrows to a point. The
    // volume ∫∫ (5 + x / 2) over the disc is 500π.
    let mut world = World::new();
    let axis = Frame::new(Vec3::new(0.0, 30.0, 0.0), -Vec3::Y, Vec3::X).expect("not parallel");
    let cylinder = column_on(&mut world, 1, axis, 10.0, 60.0);
    let tool = prism(
        &mut world,
        2,
        &[(-30.0, -40.0), (30.0, -10.0), (30.0, 40.0), (-30.0, 40.0)],
    );
    run(&mut world, cylinder, &[tool], BoolOp::Subtract, &[500.0 * PI]);
}

#[test]
fn an_end_short_of_the_tangent_plane_touches_the_column_within_the_tolerance() {
    // A column of radius 10 about z from z = 0 to 30, and a cylinder of radius 10 about the x axis from x = −10 to
    // 10 − δ, added, with δ one and a half resolutions: its end x = 10 − δ cuts the column deeper than the linear
    // resolution but within the sum of the tolerances of an edge and a face, so the end touches the column along
    // the line x = 10, y = 0, where the bottom ring of the column touches the end. The vertex there lies δ off the end
    // and needs a tolerance that holds both. The common part is the half of the Steinmetz solid above z = 0, 8/3 ·
    // 10³, less what the short end leaves out, r · 4/3 · δ · √(2 r δ) ≈ 3.5 · 10⁻⁶, below the accuracy checked.
    let delta = 1.5 * LINEAR_RESOLUTION;
    let mut world = World::new();
    let upright = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 30.0);
    let axis = Frame::new(Vec3::new(-10.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let across = column_on(&mut world, 2, axis, 10.0, 20.0 - delta);
    run(
        &mut world,
        upright,
        &[across],
        BoolOp::Unite,
        &[PI * 100.0 * 30.0 + PI * 100.0 * (20.0 - delta) - 8000.0 / 3.0],
    );
}

#[test]
fn the_end_of_an_equal_cylinder_touching_a_column_leaves_no_slit() {
    // A column of radius 10 about z from z = 0 to 30 and a cylinder of radius 10 about the x axis from x = −10 to
    // 10, added. Each flat end of the crossing cylinder touches the column along a line from its rim to its middle,
    // where the bottom ring of the column touches it; imprinting leaves that line as a slit in the end, and the
    // boolean removes it with the vertex in the middle. What remains of an end is bounded by its rim and the arcs of
    // the intersection only: every edge between two faces, and no vertex inside an end. The common part is the half
    // of the Steinmetz solid above z = 0, 8/3 · 10³.
    let mut world = World::new();
    let upright = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 30.0);
    let axis = Frame::new(Vec3::new(-10.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let across = column_on(&mut world, 2, axis, 10.0, 20.0);
    let result = run(
        &mut world,
        upright,
        &[across],
        BoolOp::Unite,
        &[PI * 100.0 * 30.0 + PI * 100.0 * 20.0 - 8000.0 / 3.0],
    );
    let body = world.body(result.bodies[0]);
    for e in body.edges() {
        let faces: Vec<_> = e.faces().map(|f| f.id()).collect();
        assert!(
            faces.len() == 2 && faces[0] != faces[1],
            "{:?} lies between two faces",
            e.id()
        );
    }
    let middle = |x: f64| Vec3::new(x, 0.0, 0.0);
    for v in body.vertices() {
        assert!(
            v.point().dist(middle(-10.0)) > 1.0 && v.point().dist(middle(10.0)) > 1.0,
            "no vertex is left in the middle of an end: {:?}",
            v.point()
        );
    }
}

#[test]
fn a_tee_of_equal_cylinders_flush_with_the_top() {
    // A cylinder of radius 10 about z from z = 0 to 30, and one of radius 10 about the x-parallel axis at z = 20 from
    // x = −30 to 30, added: the axes cross, the radii are equal, and the top of the second touches the top face of the
    // first along the line y = 0, z = 30; the two ellipses of the cylinders end on that line at (±10, 0, 30). The
    // common part is the half of the Steinmetz solid below its middle plus the part above it: of the solid of
    // 16/3 · 10³ all but nothing (the second reaches only up to the top face), so the volume is
    // π · 10² · 30 + π · 10² · 60 − 16/3 · 10³.
    let mut world = World::new();
    let upright = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 30.0);
    let axis = Frame::new(Vec3::new(-30.0, 0.0, 20.0), Vec3::X, Vec3::Y).expect("not parallel");
    let across = column_on(&mut world, 2, axis, 10.0, 60.0);
    run(
        &mut world,
        upright,
        &[across],
        BoolOp::Unite,
        &[PI * 100.0 * 30.0 + PI * 100.0 * 60.0 - 16000.0 / 3.0],
    );
}

#[test]
fn holes_flush_with_both_faces_of_a_plate() {
    // A plate 30 × 30 × 10 and a row of cylinders of radius 1 from z = 0 to 10, removed: their ends lie in the top and
    // the bottom of the plate.
    for count in [1, 2, 10] {
        let mut world = World::new();
        let plate = block(&mut world, 1, Vec3::ZERO, Vec3::new(30.0, 30.0, 10.0));
        let tools: Vec<BodyId> = (0..count)
            .map(|j| column(&mut world, 2 + j as u32, 1.5, 1.5 + 3.0 * j as f64, 1.0, 0.0, 10.0))
            .collect();
        let hole = PI * 10.0;
        run(
            &mut world,
            plate,
            &tools,
            BoolOp::Subtract,
            &[9000.0 - count as f64 * hole],
        );
    }
}

/// A square sheet of side `size` in the plane z = `z`, centred on the z axis, its normal +z; `down`: its normal −z.
fn square_sheet(world: &mut World, n: u32, z: f64, size: f64, down: bool) -> BodyId {
    let h = size / 2.0;
    let mut corners = vec![
        Vec3::new(-h, -h, z),
        Vec3::new(h, -h, z),
        Vec3::new(h, h, z),
        Vec3::new(-h, h, z),
    ];
    if down {
        corners.reverse();
    }
    let loops = [ProfileLoop {
        segments: (0..4)
            .map(|i| segment(corners[i], corners[(i + 1) % 4], 10 * n + i as u32))
            .collect(),
        corners: corners.clone(),
    }];
    let frame =
        Frame::new(Vec3::new(0.0, 0.0, z), if down { -Vec3::Z } else { Vec3::Z }, Vec3::X).expect("not parallel");
    world
        .planar_sheet(Plane::new(frame), &loops, name(Token::Region, n), name(Token::Body, n))
        .expect("a valid profile")
}

/// The checks of [`run`] for a result of sheets: valid topology and geometry without slits, and their areas.
fn run_sheets(world: &mut World, target: BodyId, tools: &[BodyId], op: BoolOp, areas: &[f64]) -> BooleanResult {
    let result = world.boolean(target, tools, op).expect("the boolean succeeds");
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_no_slits(world, &result);
    name_all(world);
    let mut got: Vec<f64> = result
        .bodies
        .iter()
        .map(|&b| {
            assert_eq!(world.deep_check(Some(b)), vec![], "the full check of {b:?}");
            assert_eq!(world.body(b).kind(), pm_topology::BodyKind::Sheet);
            world.body(b).area(VOLUME_TARGET).expect("converges")
        })
        .collect();
    got.sort_by(f64::total_cmp);
    let mut want = areas.to_vec();
    want.sort_by(f64::total_cmp);
    assert_eq!(got.len(), want.len(), "sheets: {got:?} against {want:?}");
    for (g, w) in got.iter().zip(&want) {
        assert!((g - w).abs() <= 1e-6 * w.max(1.0), "area {g} against {w}");
    }
    result
}

#[test]
fn a_sheet_through_a_box_trims_it_on_either_side() {
    // The cube of edge 10 and a square sheet of side 30 at z = 4, its normal up. Subtracting the sheet removes what
    // lies behind it (below), intersecting keeps that; with the normal down the sides swap.
    for (op, down, volume) in [
        (BoolOp::Subtract, false, 600.0),
        (BoolOp::Intersect, false, 400.0),
        (BoolOp::Subtract, true, 400.0),
        (BoolOp::Intersect, true, 600.0),
    ] {
        let mut world = World::new();
        let target = cube(&mut world);
        let sheet = square_sheet(&mut world, 2, 4.0, 30.0, down);
        let result = run(&mut world, target, &[sheet], op, &[volume]);
        assert_eq!(result.bodies, vec![target]);
        assert_eq!(
            world.body(target).faces().count(),
            6,
            "the cap is the piece of the sheet in the cube"
        );
    }
}

#[test]
fn a_sheet_through_a_cylinder_trims_it() {
    // The surfaces of the target are curved: the sheet cuts the side of a cylinder of radius 5 about z in a circle.
    let mut world = World::new();
    let target = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
    let sheet = square_sheet(&mut world, 2, 3.0, 30.0, false);
    run(&mut world, target, &[sheet], BoolOp::Subtract, &[PI * 25.0 * 7.0]);
}

#[test]
fn a_solid_cuts_a_hole_into_a_sheet_or_keeps_what_lies_in_it() {
    // A square sheet of side 30 at z = 4 and the cube of edge 10: subtracted, the sheet keeps a square hole;
    // intersected, the square inside the cube remains. A sheet without its solid tool's faces stays a sheet.
    for (op, area) in [(BoolOp::Subtract, 900.0 - 100.0), (BoolOp::Intersect, 100.0)] {
        let mut world = World::new();
        let sheet = square_sheet(&mut world, 1, 4.0, 30.0, false);
        let tool = cube(&mut world);
        let result = run_sheets(&mut world, sheet, &[tool], op, &[area]);
        assert_eq!(result.bodies, vec![sheet], "the sheet keeps its ID");
    }
}

#[test]
fn a_solid_across_a_sheet_cuts_it_into_two_sheets() {
    // A strip 30 × 4 at z = 0 and a box across its middle, subtracted: two sheets remain.
    let mut world = World::new();
    let strip = {
        let c = [
            Vec3::new(-15.0, -2.0, 0.0),
            Vec3::new(15.0, -2.0, 0.0),
            Vec3::new(15.0, 2.0, 0.0),
            Vec3::new(-15.0, 2.0, 0.0),
        ];
        let loops = [ProfileLoop {
            segments: (0..4).map(|i| segment(c[i], c[(i + 1) % 4], i as u32 + 1)).collect(),
            corners: c.to_vec(),
        }];
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        world
            .planar_sheet(Plane::new(frame), &loops, name(Token::Region, 1), name(Token::Body, 1))
            .expect("a valid profile")
    };
    let tool = block(&mut world, 2, Vec3::new(-3.0, -5.0, -1.0), Vec3::new(3.0, 5.0, 1.0));
    let result = run_sheets(&mut world, strip, &[tool], BoolOp::Subtract, &[48.0, 48.0]);
    assert_eq!(result.bodies.len(), 2);
}

/// A square sheet of side `size` in the plane of `frame`, centred on its origin, its normal that of the frame.
pub(crate) fn sheet_in(world: &mut World, n: u32, frame: Frame, size: f64) -> BodyId {
    let h = size / 2.0;
    let corners: Vec<Vec3> = [(-h, -h), (h, -h), (h, h), (-h, h)]
        .iter()
        .map(|&(x, y)| frame.origin() + frame.x() * x + frame.y() * y)
        .collect();
    let loops = [ProfileLoop {
        segments: (0..4)
            .map(|i| segment(corners[i], corners[(i + 1) % 4], 10 * n + i as u32))
            .collect(),
        corners: corners.clone(),
    }];
    world
        .planar_sheet(Plane::new(frame), &loops, name(Token::Region, n), name(Token::Body, n))
        .expect("a valid profile")
}

/// The side of a cylinder of radius `r` about z from z0, `height` up, as a sheet: the cylinder without its ends, its
/// normals pointing away from the axis.
pub(crate) fn tube(world: &mut World, n: u32, r: f64, z0: f64, height: f64) -> BodyId {
    let solid = column(world, n, 0.0, 0.0, r, z0, height);
    let ends: Vec<FaceId> = world
        .body(solid)
        .faces()
        .filter(|f| matches!(f.surface(), pm_geometry::Surface::Plane(_)))
        .map(|f| f.id())
        .collect();
    assert_eq!(world.delete_faces(&ends), vec![solid]);
    solid
}

#[test]
fn a_sheet_across_a_sheet_trims_it_on_either_side() {
    // A square sheet of side 30 at z = 0 and a sheet in the plane x = 5 that reaches beyond it. Subtracted, what lies
    // in front of the tool remains, the strip from x = 5 to 15 for a normal along +x; intersected, what lies behind.
    let (front, behind) = (10.0 * 30.0, 20.0 * 30.0);
    for (normal, op, area) in [
        (Vec3::X, BoolOp::Subtract, front),
        (Vec3::X, BoolOp::Intersect, behind),
        (-Vec3::X, BoolOp::Subtract, behind),
        (-Vec3::X, BoolOp::Intersect, front),
    ] {
        let mut world = World::new();
        let target = square_sheet(&mut world, 1, 0.0, 30.0, false);
        let frame = Frame::new(Vec3::new(5.0, 0.0, 0.0), normal, Vec3::Y).expect("not parallel");
        let tool = sheet_in(&mut world, 2, frame, 60.0);
        let result = run_sheets(&mut world, target, &[tool], op, &[area]);
        assert_eq!(result.bodies, vec![target], "the target keeps its ID");
        assert!(world.bodies().try_get(tool).is_none(), "the tool is used up");
        assert_eq!(world.body(target).faces().count(), 1, "no face of the tool remains");
    }
}

/// The four sides of the cube of edge 10 at the origin as a sheet: the cube without its bottom and its top.
fn cube_sides(world: &mut World) -> BodyId {
    let solid = cube(world);
    let ends: Vec<FaceId> = world
        .body(solid)
        .faces()
        .filter(|f| {
            let b = f.space_box();
            (b.max.z - b.min.z).abs() < 1e-9
        })
        .map(|f| f.id())
        .collect();
    assert_eq!(ends.len(), 2);
    assert_eq!(world.delete_faces(&ends), vec![solid]);
    solid
}

/// The distance of the plane of the cuts of [`cube_sides`] from the plane through two of its edges, in mm: large
/// against the linear resolution, so that the cuts cross the faces.
const OFF_THE_EDGES: f64 = 0.01;

/// The frame of the plane x − y = d · √2, `d` from the plane through the edges of [`cube_sides`] at (0, 0) and (10, 10);
/// its normal points to the side of larger x − y, its x axis along the diagonal, its y axis along z.
fn diagonal_frame(d: f64) -> Frame {
    let normal = Vec3::new(1.0, -1.0, 0.0).normalized().expect("nonzero");
    Frame::new(normal * d, normal, Vec3::new(1.0, 1.0, 0.0)).expect("not parallel")
}

#[test]
fn a_sheet_tool_through_edges_of_a_sheet_parts_the_faces_at_them_as_one_beside_them_does() {
    // The four sides of the cube of edge 10 and a plane that contains two of their edges, the vertical ones at (0, 0)
    // and (10, 10), with two sides on either side of it. In front of the plane lie the sides y = 0 and x = 10. At the
    // distance d the plane cuts the other two sides, a strip of each, and the area in front falls by 20 · √2 · d, a
    // line in d: the plane through the edges takes the middle of the strips.
    let strips = 20.0 * sqrt(2.0) * OFF_THE_EDGES;
    for (op, sign) in [(BoolOp::Subtract, -1.0), (BoolOp::Intersect, 1.0)] {
        let mut world = World::new();
        let target = cube_sides(&mut world);
        let tool = sheet_in(&mut world, 2, diagonal_frame(0.0), 60.0);
        let result = run_sheets(&mut world, target, &[tool], op, &[200.0]);
        assert_eq!(result.bodies, vec![target], "the target keeps its ID");
        assert_eq!(
            world.body(target).faces().count(),
            2,
            "the two sides on one side of the plane"
        );
        let boundary = world.body(target).edges().filter(|e| e.lanes().count() == 1).count();
        assert_eq!(
            boundary, 6,
            "the edges at the plane are boundary now, the other two edges are not"
        );
        for d in [-OFF_THE_EDGES, OFF_THE_EDGES] {
            let mut world = World::new();
            let target = cube_sides(&mut world);
            let tool = sheet_in(&mut world, 2, diagonal_frame(d), 60.0);
            run_sheets(
                &mut world,
                target,
                &[tool],
                op,
                &[200.0 + sign * (d / OFF_THE_EDGES) * strips],
            );
        }
    }
}

/// A box of 20 mm along the normal of `frame` from its plane, over a rectangle of 40 × 20 mm whose middle lies on the
/// origin of the frame, its short side along the y axis of the frame.
fn box_on(world: &mut World, n: u32, frame: Frame) -> BodyId {
    let (long, short) = (20.0, 10.0);
    let at = |x: f64, y: f64| frame.origin() + frame.x() * x + frame.y() * y;
    let c = [
        at(-long, -short),
        at(long, -short),
        at(long, short + 10.0),
        at(-long, short + 10.0),
    ];
    let loops = [ProfileLoop {
        segments: (0..4).map(|i| segment(c[i], c[(i + 1) % 4], i as u32 + 1)).collect(),
        corners: c.to_vec(),
    }];
    extruded_from(world, n, frame, &loops, 20.0)
}

#[test]
fn a_solid_tool_with_a_face_through_edges_of_a_sheet_parts_the_faces_at_them_as_one_beside_them_does() {
    // The same sides and a box whose face lies in the plane through two of their edges, the box on the side of larger
    // x − y: outside it lie the other two sides, inside it the sides y = 0 and x = 10, and at the distance d from the
    // plane the face of the box cuts a strip of each of the other two.
    let strips = 20.0 * sqrt(2.0) * OFF_THE_EDGES;
    for (op, sign) in [(BoolOp::Subtract, 1.0), (BoolOp::Intersect, -1.0)] {
        for d in [-OFF_THE_EDGES, 0.0, OFF_THE_EDGES] {
            let mut world = World::new();
            let target = cube_sides(&mut world);
            let tool = box_on(&mut world, 2, diagonal_frame(d));
            run_sheets(
                &mut world,
                target,
                &[tool],
                op,
                &[200.0 + sign * (d / OFF_THE_EDGES) * strips],
            );
        }
    }
}

#[test]
fn a_plane_through_the_seam_of_a_tube_parts_it_in_two_halves() {
    // The seam of a tube is an edge in the interior of its one face; the plane through the axis that contains it cuts
    // the face along it and along the line opposite.
    for op in [BoolOp::Subtract, BoolOp::Intersect] {
        let mut world = World::new();
        let target = tube(&mut world, 1, 5.0, 0.0, 10.0);
        let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::Z).expect("not parallel");
        let tool = sheet_in(&mut world, 2, frame, 60.0);
        run_sheets(&mut world, target, &[tool], op, &[TAU * 5.0 * 10.0 / 2.0]);
    }
}

#[test]
fn a_tube_through_a_sheet_cuts_a_hole_or_keeps_the_disc() {
    // The cut closes in the face: the square of side 30 at z = 0 and the side of a cylinder of radius 5 through it.
    // In front of the tube lies what is outside it.
    let disc = PI * 25.0;
    for (op, area) in [(BoolOp::Subtract, 900.0 - disc), (BoolOp::Intersect, disc)] {
        let mut world = World::new();
        let target = square_sheet(&mut world, 1, 0.0, 30.0, false);
        let tool = tube(&mut world, 2, 5.0, -5.0, 10.0);
        run_sheets(&mut world, target, &[tool], op, &[area]);
    }
}

#[test]
fn a_flat_sheet_trims_a_curved_one() {
    // The side of a cylinder of radius 5 from z = 0 to 10 and a square sheet at z = 3, its normal up: above it remain
    // seven of the ten in height, below it three.
    for (op, height) in [(BoolOp::Subtract, 7.0), (BoolOp::Intersect, 3.0)] {
        let mut world = World::new();
        let target = tube(&mut world, 1, 5.0, 0.0, 10.0);
        let tool = square_sheet(&mut world, 2, 3.0, 30.0, false);
        run_sheets(&mut world, target, &[tool], op, &[TAU * 5.0 * height]);
    }
}

#[test]
fn a_sheet_cut_twice_falls_into_a_body_per_piece() {
    // A strip 30 × 4 at z = 0 across a tube of radius 5: outside the tube two pieces remain, each a sheet of its own.
    let mut world = World::new();
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let c = [(-15.0, -2.0), (15.0, -2.0), (15.0, 2.0), (-15.0, 2.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let loops = [ProfileLoop {
        segments: (0..4).map(|i| segment(c[i], c[(i + 1) % 4], i as u32 + 1)).collect(),
        corners: c.to_vec(),
    }];
    let strip = world
        .planar_sheet(Plane::new(frame), &loops, name(Token::Region, 1), name(Token::Body, 1))
        .expect("a valid profile");
    let tool = tube(&mut world, 2, 5.0, -5.0, 10.0);
    // Of the strip the tube takes what lies between x = ±√(25 − y²): the middle of 40 less the two caps of the circle
    // beyond y = ±2, each 25 · (π / 2 − asin(2 / 5)) − 2 · √21.
    let inside = PI * 25.0 - 2.0 * (25.0 * (PI / 2.0 - asin(2.0 / 5.0)) - 2.0 * sqrt(21.0));
    let piece = (120.0 - inside) / 2.0;
    let result = run_sheets(&mut world, strip, &[tool], BoolOp::Subtract, &[piece, piece]);
    assert_eq!(result.bodies.len(), 2);
    assert!(result.bodies.contains(&strip), "the first piece stays the target");
}

#[test]
fn a_sheet_that_ends_in_a_sheet_or_lies_on_it_does_not_divide_it() {
    let across = Frame::new(Vec3::new(5.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let flat = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let turned = Frame::new(Vec3::ZERO, -Vec3::Z, Vec3::X).expect("not parallel");
    // Across the square of side 30 but only 10 wide, so that the cut ends in the face; and lying on its middle, with
    // either normal, so that what remains of the square lies in the plane of the tool beyond its rim.
    for frame in [across, flat, turned] {
        for op in [BoolOp::Subtract, BoolOp::Intersect] {
            let mut world = World::new();
            let target = square_sheet(&mut world, 1, 0.0, 30.0, false);
            let tool = sheet_in(&mut world, 2, frame, 10.0);
            assert_eq!(
                world.boolean(target, &[tool], op),
                Err(BooleanError::NotDividing(tool)),
                "{frame:?} {op:?}"
            );
        }
    }
}

/// A sheet bent along the polyline through `corners` (x, y) in the plane z = `z`, extruded by `height` along z: one face
/// per segment, named after `n`.
fn bent_sheet(world: &mut World, n: u32, corners: &[(f64, f64)], z: f64, height: f64) -> BodyId {
    let corners: Vec<Vec3> = corners.iter().map(|&(x, y)| Vec3::new(x, y, z)).collect();
    let contour = ProfileContour {
        segments: (0..corners.len() - 1)
            .map(|i| segment(corners[i], corners[i + 1], 10 * n + i as u32))
            .collect(),
        corners: corners.clone(),
        ends: Some([name(Token::SketchPoint, 10 * n), name(Token::SketchPoint, 10 * n + 1)]),
    };
    let plane = Plane::new(Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel"));
    let profile = world.curve_profile(plane, &[contour]).expect("a valid profile");
    let sheets = world
        .extrude_curves(&profile, Vec3::new(0.0, 0.0, height), name(Token::Body, n), faces_only)
        .expect("a height");
    world.remove_curve_profile(profile);
    assert_eq!(sheets.len(), 1, "one contour, one sheet");
    sheets[0]
}

#[test]
fn a_sheet_that_divides_a_sheet_and_ends_inside_it_elsewhere_trims_it_along_the_cut_that_divides() {
    // The square of side 30 at z = 0 and a sheet bent along (−20, 5), (20, 5), (20, 10), (10, 10), from z = −5 to 5: its
    // first face divides the square along y = 5, its last enters it at x = 15 and ends at x = 10, where the square lies
    // on both sides of it. That chain separates nothing: the square is trimmed along y = 5 alone, and no slit is left.
    let (above, below) = (30.0 * 10.0, 30.0 * 20.0);
    for op in [BoolOp::Subtract, BoolOp::Intersect] {
        let mut world = World::new();
        let target = square_sheet(&mut world, 1, 0.0, 30.0, false);
        let tool = bent_sheet(
            &mut world,
            2,
            &[(-20.0, 5.0), (20.0, 5.0), (20.0, 10.0), (10.0, 10.0)],
            -5.0,
            10.0,
        );
        let across = world
            .body(tool)
            .faces()
            .find(|f| (f.point(f.inner_point()).y - 5.0).abs() < 1e-9)
            .expect("the face along y = 5");
        // In front of the tool lies the side its normals point to.
        let facing_up = across.normal(across.inner_point()).y > 0.0;
        let area = if facing_up == (op == BoolOp::Subtract) {
            above
        } else {
            below
        };
        let result = run_sheets(&mut world, target, &[tool], op, &[area]);
        assert_eq!(result.bodies, vec![target], "{op:?}: the target keeps its ID");
        assert_eq!(
            world.body(target).faces().count(),
            1,
            "{op:?}: the square stays one face"
        );
    }
}

#[test]
fn a_sheet_that_does_not_cut_a_sheet_leaves_it_whole_or_takes_all_of_it() {
    // Beside the square, in the plane x = 50 with its normal along +x: all of the square lies behind it. Lying on all
    // of the square with the same normal, the square counts as behind too. Neither leaves a cut edge.
    let beside = Frame::new(Vec3::new(50.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let on = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    for frame in [beside, on] {
        let mut world = World::new();
        let target = square_sheet(&mut world, 1, 0.0, 30.0, false);
        let tool = sheet_in(&mut world, 2, frame, 60.0);
        let behind = run_sheets(&mut world, target, &[tool], BoolOp::Intersect, &[900.0]);
        assert_eq!(behind.bodies, vec![target]);
        let mut world = World::new();
        let target = square_sheet(&mut world, 1, 0.0, 30.0, false);
        let tool = sheet_in(&mut world, 2, frame, 60.0);
        let front = world.boolean(target, &[tool], BoolOp::Subtract).expect("succeeds");
        assert!(
            front.bodies.is_empty() && front.edges.is_empty(),
            "nothing lies in front: {front:?}"
        );
    }
}

#[test]
fn sheets_cannot_be_united_and_must_divide() {
    let mut world = World::new();
    let target = cube(&mut world);
    let sheet = square_sheet(&mut world, 2, 4.0, 30.0, false);
    assert!(matches!(
        world.boolean(target, &[sheet], BoolOp::Unite),
        Err(crate::BooleanError::SheetOperands(s)) if s == sheet
    ));
    let other = square_sheet(&mut world, 3, 6.0, 30.0, false);
    assert!(matches!(
        world.boolean(sheet, &[other], BoolOp::Unite),
        Err(crate::BooleanError::SheetOperands(_))
    ));
    // A sheet that ends inside the cube: its rim lies in it.
    let small = square_sheet(&mut world, 4, 5.0, 4.0, false);
    assert!(matches!(
        world.boolean(target, &[small], BoolOp::Subtract),
        Err(crate::BooleanError::NotDividing(s)) if s == small
    ));
}

#[test]
fn a_sheet_that_lies_on_the_floor_of_a_pocket_does_not_divide_the_solid() {
    // The cube with a pocket of 4 × 4 from the top down to z = 5, and a sheet on that floor: beyond its rim the walls
    // rise from it, so the boundary of the solid passes from its back to its front with no piece of it in the material.
    // Whatever way it faces, and whichever side is kept, nothing closes the part. Reaching through the material around
    // the pocket, the same plane divides the cube.
    for normal in [Vec3::Z, -Vec3::Z] {
        for op in [BoolOp::Subtract, BoolOp::Intersect] {
            let mut world = World::new();
            let target = cube(&mut world);
            let pocket = block(&mut world, 2, Vec3::new(3.0, 3.0, 5.0), Vec3::new(7.0, 7.0, 12.0));
            run(&mut world, target, &[pocket], BoolOp::Subtract, &[1000.0 - 80.0]);
            let floor = Frame::new(Vec3::new(5.0, 5.0, 5.0), normal, Vec3::X).expect("not parallel");
            let mut copy = world.clone();
            let on_floor = sheet_in(&mut copy, 3, floor, 4.0);
            assert_eq!(
                copy.boolean(target, &[on_floor], op),
                Err(BooleanError::NotDividing(on_floor)),
                "{normal:?} {op:?}"
            );
            let across = sheet_in(&mut world, 3, floor, 30.0);
            let above = (op == BoolOp::Subtract) == (normal == Vec3::Z);
            let left = if above { 500.0 - 80.0 } else { 500.0 };
            run(&mut world, target, &[across], op, &[left]);
        }
    }
}

#[test]
fn a_crossed_cylinder_whose_ends_touch_the_target_cuts_it_in_two_as_a_longer_one() {
    // A cylinder of radius 50 about z from z = −100 to 100, and one of radius 57.5 about x, from x = −`half` to
    // `half`, removed: wider than the first, it cuts it into an upper and a lower piece. Long, its ends lie far off; as
    // long as the first is wide, its flat ends touch the first along its lines at x = ±50 (tangent), and their rims
    // touch it where the intersection reaches furthest in x. Removed is ∫ 2√(50² − y²) · 2√(57.5² − y²) dy over
    // [−50, 50] = 806754.0934670304 (Simpson over y = 50 sin θ, computed separately); each piece keeps half the rest.
    let piece = (PI * 2500.0 * 200.0 - 806754.0934670304) / 2.0;
    for half in [500.0, 50.0] {
        let mut world = World::new();
        let target = column(&mut world, 1, 0.0, 0.0, 50.0, -100.0, 200.0);
        let axis = Frame::new(Vec3::new(-half, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
        let tool = column_on(&mut world, 2, axis, 57.5, 2.0 * half);
        run(&mut world, target, &[tool], BoolOp::Subtract, &[piece, piece]);
    }
}

/// The vertex of `body` at `p`.
fn vertex_at(world: &World, body: BodyId, p: Vec3) -> pm_topology::VertexId {
    world
        .body(body)
        .vertices()
        .find(|v| v.point().dist(p) < 1e-12)
        .expect("a vertex there")
        .id()
}

#[test]
fn a_solid_with_an_open_shell_is_no_operand() {
    let mut world = World::new();
    let target = cube(&mut world);
    let tool = block(&mut world, 2, Vec3::new(5.0, 5.0, 5.0), Vec3::new(15.0, 15.0, 15.0));
    let top = world.body(tool).faces().last().expect("faces").id();
    world.remove_face(top);
    assert_eq!(
        world.boolean(target, &[tool], BoolOp::Unite),
        Err(crate::BooleanError::OpenOperand(tool))
    );
}

#[test]
#[should_panic(expected = "distinct bodies")]
fn a_tool_given_twice_is_a_bug() {
    let mut world = World::new();
    let target = cube(&mut world);
    let tool = block(&mut world, 2, Vec3::new(5.0, 5.0, 5.0), Vec3::new(15.0, 15.0, 15.0));
    let _ = world.boolean(target, &[tool, tool], BoolOp::Unite);
}

#[test]
fn corners_that_meet_only_within_a_tolerance_above_the_largest_fail() {
    // The corner of the tool lies half the largest local tolerance beside the corner of the cube, both with nine
    // tenths of it: they fall into one group that would need 1.4 times the largest tolerance.
    let mut world = World::new();
    let target = cube(&mut world);
    let corner = Vec3::new(10.0, 10.0, 10.0);
    let offset = Vec3::new(0.5 * MAX_LOCAL_TOL, 0.0, 0.0);
    let tool = block(
        &mut world,
        2,
        corner + offset,
        corner + offset + Vec3::new(5.0, 5.0, 5.0),
    );
    for (body, p) in [(target, corner), (tool, corner + offset)] {
        let v = vertex_at(&world, body, p);
        world.vertex_mut(v).set_tol(0.9 * MAX_LOCAL_TOL);
    }
    let error = world.boolean(target, &[tool], BoolOp::Unite).expect_err("fails");
    assert!(matches!(error, crate::BooleanError::ToleranceExceeded(..)), "{error:?}");
}

/// A solid ball named after `n`: one face on a whole sphere, without loops.
pub(crate) fn ball(world: &mut World, n: u32, centre: Vec3, r: f64) -> BodyId {
    ball_in(world, n, Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel"), r)
}

#[test]
fn a_section_that_ends_short_of_a_polar_junction_is_not_imprinted() {
    // The cutter passes through the centre and misses internal tangency by a tenth of the resolution.
    // Both loops meet in one touch zone, but the traced ends are too far apart to share a Vertex.
    let mut world = World::new();
    let radius = 50.0;
    let cutter = (radius + LINEAR_RESOLUTION / 10.0) / 2.0;
    let sphere = Frame::new(Vec3::ZERO, Vec3::Z, -Vec3::Y).expect("perpendicular axes");
    let a = ball_in(&mut world, 1, sphere, radius);
    let extent = 3.0 * radius;
    let axis = Frame::new(Vec3::new(-extent, 0.0, -cutter), Vec3::X, Vec3::Y).expect("perpendicular axes");
    let b = column_on(&mut world, 2, axis, cutter, 2.0 * extent);
    let error = world
        .boolean(a, &[b], BoolOp::Subtract)
        .expect_err("the crossing is unresolved");
    assert!(
        matches!(
            error,
            BooleanError::IntersectionFailed(_, pm_geometric_algorithms::IntersectionError::NotConverged(_))
        ),
        "{error:?}"
    );
}

#[test]
fn two_balls_on_one_sphere_lie_on_each_other_whatever_their_frames() {
    // Two faces without loops on one sphere, the second in a turned frame: each is the whole sphere, and the two lie
    // on each other with the same orientation. The one less the other leaves nothing; united or intersected they are
    // one ball.
    let r = 10.0;
    let centre = Vec3::new(1.0, 2.0, 3.0);
    let turned = Frame::new(centre, Vec3::new(1.0, 1.0, 0.0), Vec3::Z).expect("not parallel");
    for (op, left) in [(BoolOp::Subtract, 0), (BoolOp::Unite, 1), (BoolOp::Intersect, 1)] {
        let mut world = World::new();
        let a = ball(&mut world, 1, centre, r);
        let b = ball_in(&mut world, 2, turned, r);
        let done = world.boolean(a, &[b], op).expect("the balls lie on each other");
        assert_eq!(done.bodies.len(), left, "{op:?}");
        for &body in &done.bodies {
            assert_eq!(world.body(body).faces().count(), 1, "{op:?}");
            let volume = world.body(body).mass_properties(1e-6).expect("converges").volume;
            assert!(
                (volume - 4.0 / 3.0 * PI * r * r * r).abs() < 1e-6 * volume,
                "{op:?}: {volume}"
            );
        }
    }
}

#[test]
fn a_ball_less_a_larger_ball_about_its_centre_leaves_nothing_and_the_other_way_a_shell() {
    // Two whole spheres apart: no face lies on the other, and the boolean cuts nothing.
    let mut world = World::new();
    let small = ball(&mut world, 1, Vec3::ZERO, 5.0);
    let large = ball(&mut world, 2, Vec3::ZERO, 8.0);
    assert_eq!(
        world.boolean(small, &[large], BoolOp::Subtract).expect("inside").bodies,
        vec![]
    );
    let mut world = World::new();
    let small = ball(&mut world, 1, Vec3::ZERO, 5.0);
    let large = ball(&mut world, 2, Vec3::ZERO, 8.0);
    let shell = world
        .boolean(large, &[small], BoolOp::Subtract)
        .expect("a shell")
        .bodies;
    assert_eq!(shell.len(), 1);
    assert_eq!(world.body(shell[0]).shells().count(), 2);
}

/// [`ball`] on the sphere of the frame `frame` about its origin: its poles on the axis of the frame.
pub(crate) fn ball_in(world: &mut World, n: u32, frame: Frame, r: f64) -> BodyId {
    let body = world.add_body(pm_topology::BodyKind::Solid, name(Token::Body, n));
    let shell = world.add_shell(body);
    let sphere = pm_geometry::Surface::Sphere(pm_geometry::Sphere::new(frame, r));
    world.add_face(
        shell,
        sphere,
        pm_topology::Facing::Outward,
        name(Token::Side, n),
        None,
        vec![],
    );
    body
}

/// A prism along y from y = 3 to 7 whose cross section is the triangle with its base from x = 2 to 8 at the height
/// `base` and its ridge at x = 5 at the height `ridge`.
fn roof(world: &mut World, n: u32, base: f64, ridge: f64) -> BodyId {
    let at = |x: f64, z: f64| Vec3::new(x, 3.0, z);
    // Counterclockwise about the direction of the extrusion, whichever way the ridge points.
    let corners = if ridge > base {
        vec![at(2.0, base), at(5.0, ridge), at(8.0, base)]
    } else {
        vec![at(2.0, base), at(8.0, base), at(5.0, ridge)]
    };
    let loops = [ProfileLoop {
        segments: (0..3)
            .map(|i| segment(corners[i], corners[(i + 1) % 3], i as u32 + 1))
            .collect(),
        corners,
    }];
    let frame = Frame::new(Vec3::new(0.0, 3.0, 0.0), Vec3::Y, Vec3::Z).expect("not parallel");
    extruded_from(world, n, frame, &loops, 4.0)
}

/// The whole faces of `body` in the plane z = `z`: those all of whose vertices lie in it.
fn faces_at_height(world: &World, body: BodyId, z: f64) -> Vec<pm_topology::FaceId> {
    world
        .body(body)
        .faces()
        .filter(|f| f.lanes().all(|l| l.start_vertex().is_some_and(|v| v.point().z == z)))
        .map(|f| f.id())
        .collect()
}

/// The ridge of a roof lies in the top of the cube from inside: an edge of one body on a face of the other, which the
/// two faces at the edge only touch. In the top the ridge is a line that ends inside it at both ends and bounds
/// nothing, a contact. The roof has its base from x = 2 to 8 at z = −2, below the cube, and its ridge at x = 5,
/// z = 10, from y = 3 to 7: its cross section is 6 · 12 / 2 = 36, of which 5 · 10 / 2 = 25 lie above z = 0, so 100 of
/// its 144 lie in the cube.
#[test]
fn an_edge_lying_in_a_face_of_the_other_body_from_inside_is_a_contact() {
    let bodies = |world: &mut World| (cube(world), roof(world, 2, -2.0, 10.0));
    // United, whichever is the target: the cube with the foot of the roof below it. The top of the cube stays whole;
    // its bottom gets the hole of 5 by 4 the roof leaves through, and the foot brings two sides, two ends and its
    // base.
    for swap in [false, true] {
        let mut world = World::new();
        let (cube, roof) = bodies(&mut world);
        let (target, tool) = if swap { (roof, cube) } else { (cube, roof) };
        let r = run(&mut world, target, &[tool], BoolOp::Unite, &[1044.0]);
        assert_eq!(r.overlaps, vec![true]);
        assert_eq!(counts(&world, r.bodies[0]), (11, 24, 16));
        let top = faces_at_height(&world, r.bodies[0], 10.0);
        assert_eq!(top.len(), 1, "one top");
        assert_eq!(world.face(top[0]).loops().count(), 1);
        assert_eq!(world.face(top[0]).lanes().count(), 4, "the top of the cube as it was");
    }
    // What both share: the roof above z = 0, with its ridge as an edge between its two sides.
    for swap in [false, true] {
        let mut world = World::new();
        let (cube, roof) = bodies(&mut world);
        let (target, tool) = if swap { (roof, cube) } else { (cube, roof) };
        let r = run(&mut world, target, &[tool], BoolOp::Intersect, &[100.0]);
        assert_eq!(counts(&world, r.bodies[0]), (5, 9, 6));
    }
    // The roof without the cube: its foot, closed by a piece of the bottom of the cube.
    let mut world = World::new();
    let (cube, roof) = bodies(&mut world);
    let r = run(&mut world, roof, &[cube], BoolOp::Subtract, &[44.0]);
    assert_eq!(counts(&world, r.bodies[0]), (6, 12, 8));
    // The cube without the roof: the notch reaches the top along the ridge, where the cube would have no thickness.
    let mut world = World::new();
    let (cube, roof) = bodies(&mut world);
    let error = world
        .boolean(cube, &[roof], BoolOp::Subtract)
        .expect_err("a wall of no thickness along the ridge");
    assert!(matches!(error, crate::BooleanError::NotManifold(..)), "{error:?}");
}

/// The roof stands on its ridge on the top of the cube, base at z = 22: the bodies touch along the ridge and share no
/// volume. The special case of bodies touching along an edge of each
/// ([`a_union_of_two_cubes_touching_along_an_edge_gives_two_bodies_without_pairing_anew`]) with the edge of one on a
/// face of the other: united they stay two bodies, they share nothing, and each without the other is itself.
#[test]
fn an_edge_standing_on_a_face_of_the_other_body_from_outside_leaves_both_as_they_are() {
    let bodies = |world: &mut World| (cube(world), roof(world, 2, 22.0, 10.0));
    for swap in [false, true] {
        let mut world = World::new();
        let (cube, roof) = bodies(&mut world);
        let (target, tool) = if swap { (roof, cube) } else { (cube, roof) };
        let r = run(&mut world, target, &[tool], BoolOp::Unite, &[1000.0, 144.0]);
        assert_eq!(r.overlaps, vec![false]);
        assert_eq!(counts(&world, cube), (6, 12, 8));
        assert_eq!(counts(&world, roof), (5, 9, 6));
        let mut world = World::new();
        let (cube, roof) = bodies(&mut world);
        let (target, tool) = if swap { (roof, cube) } else { (cube, roof) };
        let r = run(&mut world, target, &[tool], BoolOp::Intersect, &[]);
        assert_eq!(r.overlaps, vec![false]);
        let mut world = World::new();
        let (cube, roof) = bodies(&mut world);
        let (target, tool) = if swap { (roof, cube) } else { (cube, roof) };
        let (volume, count) = if swap { (144.0, (5, 9, 6)) } else { (1000.0, (6, 12, 8)) };
        let r = run(&mut world, target, &[tool], BoolOp::Subtract, &[volume]);
        assert_eq!(r.bodies, vec![target]);
        assert_eq!(counts(&world, target), count);
    }
}

#[test]
fn a_tool_joins_two_bodies_that_touch_along_a_ring() {
    // A column of radius 5 on the plane z = 0 and a pipe below that plane whose bore has the radius of the column:
    // the rim of the column and the rim of the bore are one circle, along which the two only touch, each with a ring
    // edge of its own. United they stay two bodies.
    let bodies = |world: &mut World| {
        let column = column(world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
        let below = Frame::new(Vec3::new(0.0, 0.0, -3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let pipe = pipe_on(world, 2, below, 8.0, 5.0, 3.0, 0.0);
        (column, pipe)
    };
    let (of_column, of_pipe) = (PI * 25.0 * 10.0, PI * (64.0 - 25.0) * 3.0);
    let mut world = World::new();
    let (column, pipe) = bodies(&mut world);
    let apart = run(&mut world, column, &[pipe], BoolOp::Unite, &[of_pipe, of_column]);
    assert_eq!(apart.bodies.len(), 2);
    // A plug in the bore up to the column joins all three: its top lies on the end of the column, its side on the
    // bore, and its rim on both ring edges. The pipe, which only touches the column, is set aside and united once
    // the plug has joined the column: the plug never meets the two ring edges on one side.
    let mut world = World::new();
    let (column, pipe) = bodies(&mut world);
    let plug = self::column(&mut world, 3, 0.0, 0.0, 5.0, -6.0, 6.0);
    let of_plug = PI * 25.0 * 6.0;
    let joined = run(
        &mut world,
        column,
        &[pipe, plug],
        BoolOp::Unite,
        &[of_column + of_pipe + of_plug],
    );
    assert_eq!(joined.bodies, vec![column]);
    assert_eq!(joined.overlaps, vec![false, false], "the three share faces, no volume");
}

#[test]
fn a_cavity_touching_a_face_at_its_own_inner_point_fails_as_one_that_touches() {
    // A ball of radius 2 beside the face x = 0 of the cube, touching it in the point of the sphere at the middle of
    // its range, its inner point: that point lies on the boundary of the cube and decides nothing, the next inner
    // point of the sphere lies inside the cube, and the ball is a cavity of the cube that touches its wall.
    let mut world = World::new();
    let target = cube(&mut world);
    let tool = ball(&mut world, 2, Vec3::new(2.0, 5.0, 5.0), 2.0);
    let sphere = world.body(tool).faces().next().expect("the sphere");
    let touch = sphere.point(sphere.inner_point());
    assert!(
        touch.dist(Vec3::new(0.0, 5.0, 5.0)) < 1e-12,
        "the inner point is the touch: {touch:?}"
    );
    let error = world.boolean(target, &[tool], BoolOp::Subtract).expect_err("fails");
    assert!(matches!(error, crate::BooleanError::Touching(..)), "{error:?}");
}

#[test]
fn a_ball_in_a_column_of_its_diameter_touches_it_along_its_equator() {
    // The column and the ball have one radius: the sphere touches the side of the column along its whole equator, on
    // which the inner point of the sphere lies. Subtracted, the ball would leave a wall of no thickness along that
    // circle: the faces touch in one body.
    let mut world = World::new();
    let target = column(&mut world, 1, 0.0, 0.0, 5.0, -10.0, 20.0);
    let tool = ball(&mut world, 2, Vec3::ZERO, 5.0);
    let error = world.boolean(target, &[tool], BoolOp::Subtract).expect_err("fails");
    assert!(matches!(error, crate::BooleanError::Touching(..)), "{error:?}");
}

#[test]
fn a_cavity_touching_the_top_face_from_inside_fails() {
    // A ball of radius 2 below the top of the cube, touching it in one point: the wall would have no thickness there.
    let mut world = World::new();
    let target = cube(&mut world);
    let tool = ball(&mut world, 2, Vec3::new(5.0, 5.0, 8.0), 2.0);
    let error = world.boolean(target, &[tool], BoolOp::Subtract).expect_err("fails");
    assert!(matches!(error, crate::BooleanError::Touching(..)), "{error:?}");
}

#[test]
fn a_column_whose_top_circle_is_the_equator_of_a_ball_unites_with_its_upper_half() {
    // The top circle of a column of radius 3 from z = −5 to 0 is the equator of a ball of radius 3: a line of
    // constant latitude of the sphere, the section of the edge on it exact. The lower half of the ball lies in the
    // column, its top in the ball: the column 45π with the half ball 18π on top, 63π. Three faces: the bottom, the
    // side of the column and the upper half of the sphere; the bottom circle and the equator.
    let mut world = World::new();
    let target = column(&mut world, 1, 0.0, 0.0, 3.0, -5.0, 5.0);
    let tool = ball(&mut world, 2, Vec3::ZERO, 3.0);
    let result = run(&mut world, target, &[tool], BoolOp::Unite, &[63.0 * PI]);
    assert_eq!(counts(&world, result.bodies[0]), (3, 2, 0));
}

#[test]
fn a_tool_corner_within_the_tolerance_of_two_close_vertices_of_the_target_fails() {
    // The top of the prism has a vertex half the largest local tolerance beside its corner at (5, 10), a detail
    // above the minimum size; the corner of the tool between them, with half the largest tolerance, joins both into
    // its group.
    let mut world = World::new();
    let gap = 5.0 * MAX_LOCAL_TOL / 10.0;
    let target = prism(
        &mut world,
        1,
        &[
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 10.0),
            (5.0 + gap, 10.0),
            (5.0, 10.0),
            (0.0, 10.0),
        ],
    );
    let corner = Vec3::new(5.0 + gap / 2.0, 10.0, 30.0);
    let tool = block(&mut world, 2, corner - Vec3::new(3.0, 1.0, 1.0), corner);
    let v = vertex_at(&world, tool, corner);
    world.vertex_mut(v).set_tol(MAX_LOCAL_TOL / 2.0);
    let error = world.boolean(target, &[tool], BoolOp::Subtract).expect_err("fails");
    assert!(matches!(error, crate::BooleanError::BelowMinimumSize(..)), "{error:?}");
}

#[test]
fn a_union_with_bodies_that_touch_where_the_next_tool_meets_them_sets_one_aside() {
    // Two blocks touching along the line x = y = 10 stay two bodies; the third lies beside both, with a corner on that
    // line, so that the target side has two vertices at one point.
    let mut world = World::new();
    let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    let b = block(&mut world, 2, Vec3::new(10.0, 10.0, 0.0), Vec3::new(20.0, 20.0, 10.0));
    let c = block(&mut world, 3, Vec3::new(10.0, 0.0, 0.0), Vec3::new(20.0, 10.0, 10.0));
    let result = run(&mut world, a, &[b, c], BoolOp::Unite, &[3000.0]);
    assert_eq!(
        result.overlaps,
        vec![false, false],
        "they touch or share a face, no volume"
    );
}

#[test]
fn a_union_keeps_its_target_when_the_vertex_at_the_touch_is_the_target_s() {
    // As above, with the target made last, so that of the two vertices at one point the higher is the target's.
    let mut world = World::new();
    let b = block(&mut world, 2, Vec3::new(10.0, 10.0, 0.0), Vec3::new(20.0, 20.0, 10.0));
    let c = block(&mut world, 3, Vec3::new(10.0, 0.0, 0.0), Vec3::new(20.0, 10.0, 10.0));
    let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    let result = run(&mut world, a, &[b, c], BoolOp::Unite, &[3000.0]);
    assert_eq!(result.bodies, vec![a]);
}

#[test]
fn a_union_of_bodies_that_only_touch_at_one_point_ends_with_all_of_them() {
    // The third touches the corners of the others from above, and shares no face with any: setting aside finds no
    // union.
    let mut world = World::new();
    let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    let b = block(&mut world, 2, Vec3::new(10.0, 10.0, 0.0), Vec3::new(20.0, 20.0, 10.0));
    let c = block(&mut world, 3, Vec3::new(10.0, 0.0, 10.0), Vec3::new(20.0, 10.0, 20.0));
    run(&mut world, a, &[b, c], BoolOp::Unite, &[1000.0, 1000.0, 1000.0]);
}

/// True if two different faces of `body` across one of its edges are what merging after a boolean would make one
/// ([`OperationsWorld::merges_faces`]): faces side by side on one surface, which no result leaves.
pub(crate) fn has_faces_side_by_side(world: &World, body: BodyId) -> bool {
    world.body(body).edges().any(|e| {
        let mut faces = e.faces();
        match (faces.next(), faces.next()) {
            (Some(a), Some(b)) => a.id() != b.id() && world.merges_faces(a.id(), b.id()),
            _ => false,
        }
    })
}

/// The faces, edges and vertices of the body.
fn counts(world: &World, body: BodyId) -> (usize, usize, usize) {
    let b = world.body(body);
    (b.faces().count(), b.edges().count(), b.vertices().count())
}

/// Merges along `edges` and checks the result: valid topology and geometry, and the volume of the body unchanged.
fn merge_and_check(world: &mut World, body: BodyId, edges: &[pm_topology::EdgeId]) {
    let volume = |w: &World| {
        w.body(body)
            .mass_properties(VOLUME_TARGET * 1000.0)
            .expect("converges")
            .volume
    };
    let before = volume(world);
    world.merge_faces_along(edges);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check after merging");
    assert!(
        (volume(world) - before).abs() <= 1e-9 * before,
        "merging keeps the shape"
    );
}

#[test]
fn merging_after_a_union_of_overlapping_boxes_leaves_one_box() {
    // Two boxes 10 × 10 × 5 overlapping by half in x: the boolean leaves the tops, bottoms, fronts and backs of both in
    // pieces side by side; merged, one box with the edges along x over its whole length.
    let mut world = World::new();
    let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 5.0));
    let b = block(&mut world, 2, Vec3::new(5.0, 0.0, 0.0), Vec3::new(15.0, 10.0, 5.0));
    let result = run(&mut world, a, &[b], BoolOp::Unite, &[750.0]);
    assert!(counts(&world, a).0 > 6, "the boolean does not merge");
    // The special case, along the edges the boolean touched, against the general one, along every edge.
    let mut general = world.clone();
    let every: Vec<pm_topology::EdgeId> = general.body(a).edges().map(|e| e.id()).collect();
    merge_and_check(&mut world, a, &result.edges);
    merge_and_check(&mut general, a, &every);
    assert_eq!(counts(&world, a), (6, 12, 8));
    assert_eq!(counts(&general, a), counts(&world, a));
    let top = world
        .body(a)
        .faces()
        .find(|f| matches!(f.name().body(), pm_naming::NameBody::Merged { .. }))
        .map(|f| f.name().clone());
    assert!(top.is_some(), "a face named after the faces it was merged from");
    for e in world.body(a).edges() {
        let length = e.curve().eval(e.t1()).dist(e.curve().eval(e.t0()));
        assert!(
            [5.0, 10.0, 15.0].iter().any(|l| (length - l).abs() < 1e-9),
            "an edge of the box: {length}"
        );
    }
}

#[test]
fn coaxial_cylinders_of_equal_radius_merge_their_mantles() {
    // Two cylinders of radius 5 about z overlapping in z from 5 to 10, the second with its axis reversed: their
    // mantles lie on one cylinder of other frames, so the lanes of the second get curves on the first.
    for reversed in [false, true] {
        let mut world = World::new();
        let lower = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
        let frame = if reversed {
            Frame::new(Vec3::new(0.0, 0.0, 15.0), -Vec3::Z, Vec3::X).expect("not parallel")
        } else {
            Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::X).expect("not parallel")
        };
        let upper = column_on(&mut world, 2, frame, 5.0, 10.0);
        let result = run(&mut world, lower, &[upper], BoolOp::Unite, &[PI * 25.0 * 15.0]);
        merge_and_check(&mut world, lower, &result.edges);
        assert_eq!(
            counts(&world, lower),
            (3, 2, 0),
            "one mantle between two caps, reversed: {reversed}"
        );
    }
}

#[test]
fn faces_on_different_planes_or_surfaces_stay_apart() {
    // A box with a higher one beside it: the tops lie at different heights, the fronts, backs and bottoms on one plane
    // each; a cylinder of another radius on a column stays a step.
    let mut world = World::new();
    let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 5.0));
    let b = block(&mut world, 2, Vec3::new(10.0, 0.0, 0.0), Vec3::new(20.0, 10.0, 7.0));
    let result = run(&mut world, a, &[b], BoolOp::Unite, &[1200.0]);
    merge_and_check(&mut world, a, &result.edges);
    // Bottom, front, back (each merged), the two tops, the step between them, the ends at x = 0 and x = 20.
    assert_eq!(counts(&world, a).0, 8);
    let mut world = World::new();
    let column_a = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
    let thinner = column(&mut world, 2, 0.0, 0.0, 3.0, 5.0, 10.0);
    let result = run(
        &mut world,
        column_a,
        &[thinner],
        BoolOp::Unite,
        &[PI * 25.0 * 10.0 + PI * 9.0 * 5.0],
    );
    merge_and_check(&mut world, column_a, &result.edges);
    assert_eq!(counts(&world, column_a), (5, 4, 0));
}

/// The torus of the tube of radius 1 about the y axis at the distance 3 from it, the circle of the tube in the plane
/// z = 0.
fn torus(world: &mut World, n: u32) -> BodyId {
    let profile = crate::tests::circle(Vec3::new(3.0, 0.0, 0.0), 1.0, Direction::Along);
    let sheet = crate::tests::sheet(world, std::slice::from_ref(&profile));
    let solid = world
        .revolve(
            sheet,
            &Line::new(Vec3::ZERO, Vec3::Y),
            TAU,
            name(Token::Body, n),
            |_, _| Some(name(Token::Revolve, n)),
        )
        .expect("a torus");
    world.remove_body(sheet);
    solid
}

/// The semi-axes of the path of the tube of [`slab_less_a_tube_split_at`], an ellipse in the plane y = 0 about
/// (4, 0, 0): 4 along x, so that its vertex lies at the origin, where it runs along +z, and 3 along z. Not a circle, so
/// that the circle swept along it is a sweep surface, not a torus; symmetric about z = 0, as is the cut of the tube
/// with the plane x = 0.
const TUBE_PATH_AXES: (f64, f64) = (4.0, 3.0);

/// The radius of the circle swept along the path of the tube of [`slab_less_a_tube_split_at`]; it reaches beyond the
/// face x = 0 of the slab by its radius at the vertex of the path.
const TUBE_RADIUS: f64 = 0.5;

/// The height of a seam of the face x = 0 of the slab of [`slab_less_a_tube_split_at`] beside the point of the cut
/// with the least y (at z = 0): the cut crosses it at |y| = 0.497, within the face.
const SEAM_BESIDE_THE_SEED: f64 = 0.5;

/// The places at which the curve of an edge is compared with another curve, the ends and the middles of as many
/// parts: enough to find a curve that runs another way between two of them, on a cut of a few millimetres.
const CUT_SAMPLES: usize = 32;

/// The slab −1 ≤ x ≤ 0, |y| ≤ 2, |z| ≤ 3, united from two halves that meet at z = `seam`, less a tube: the circle of
/// radius [`TUBE_RADIUS`] about the origin in the ground plane swept along the ellipse of [`TUBE_PATH_AXES`] without
/// a twist, a sweep surface that reaches beyond the face x = 0 of the slab at the vertex of its path. The boolean does
/// not merge, so that face stays two faces of one plane, side by side at the seam, and the tube cuts a pocket into it:
/// the cut of the plane and the sweep is one loop about the origin, traced (no closed form), which crosses the seam
/// twice. Checked and named; with the body and the edges the boolean touched.
pub(crate) fn slab_less_a_tube_split_at(seam: f64) -> (World, BodyId, Vec<pm_topology::EdgeId>) {
    let mut world = World::new();
    // The sketch plane is the face x = 0, the slab extruded from it towards −x; u of its planes runs along y.
    let frame = Frame::new(Vec3::ZERO, -Vec3::X, Vec3::Y).expect("not parallel");
    let mut half = |n: u32, z0: f64, z1: f64| {
        // Counterclockwise seen from −x.
        let c = [
            Vec3::new(0.0, -2.0, z1),
            Vec3::new(0.0, 2.0, z1),
            Vec3::new(0.0, 2.0, z0),
            Vec3::new(0.0, -2.0, z0),
        ];
        let loops = [ProfileLoop {
            segments: (0..4).map(|i| segment(c[i], c[(i + 1) % 4], i as u32 + 1)).collect(),
            corners: c.to_vec(),
        }];
        extruded_from(&mut world, n, frame, &loops, 1.0)
    };
    let below = half(1, -3.0, seam);
    let above = half(2, seam, 3.0);
    let slab = world
        .boolean(below, &[above], BoolOp::Unite)
        .expect("the halves meet at the seam")
        .bodies[0];
    let (a, b) = TUBE_PATH_AXES;
    let path = Frame::new(Vec3::new(a, 0.0, 0.0), Vec3::Y, -Vec3::X).expect("not parallel");
    let tube = crate::sweep_tests::swept_around(
        &mut world,
        &[crate::tests::circle(Vec3::ZERO, TUBE_RADIUS, Direction::Along)],
        ChainPiece::new(Curve::Ellipse(Ellipse::new(path, a, b)), 0.0, TAU, false),
        0.0,
    );
    let result = world
        .boolean(slab, &[tube], BoolOp::Subtract)
        .expect("the tube cuts a pocket");
    let body = result.bodies[0];
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![]);
    (world, body, result.edges)
}

/// The edges of `body` between the sweep of the tube of [`slab_less_a_tube_split_at`] and a face of the plane x = 0,
/// ascending.
pub(crate) fn cuts_of_the_tube(world: &World, body: BodyId) -> Vec<pm_topology::EdgeId> {
    world
        .body(body)
        .edges()
        .filter(|e| e.lanes().any(|l| matches!(l.face().surface(), Surface::Sweep(_))))
        .filter(|e| e.lanes().any(|l| matches!(l.face().surface(), Surface::Plane(_))))
        .map(|e| e.id())
        .collect()
}

/// The faces of `body` that lie in the plane x = 0, the face of the slab of [`slab_less_a_tube_split_at`] the tube
/// cuts.
fn faces_at_the_cut(world: &World, body: BodyId) -> usize {
    world
        .body(body)
        .faces()
        .filter(
            |f| matches!(f.surface(), Surface::Plane(p) if p.frame().origin().x == 0.0 && p.frame().z().x.abs() == 1.0),
        )
        .count()
}

#[test]
fn the_cuts_of_two_faces_of_one_plane_traced_from_one_seed_become_one_edge_across_their_seam() {
    // The seam at z = 0 runs through the point of the loop with the least y, (0, −r, 0), where the cut crosses it. The
    // start points of a cut are taken in the order of their parameters, u of the plane along y first (the plane is the
    // first surface of the pair, a face of the target), so on both faces that point comes first: either cut is traced
    // from it, at the parameter 0 there, over the range of its own face. Merging the faces leaves the two edges alone
    // at that vertex, the data of one branch from one seed: one edge across the seam, with the curves of both joined,
    // the same curve as the cut of the merged face traced in one go.
    let (mut world, body, edges) = slab_less_a_tube_split_at(0.0);
    let seed = Vec3::new(0.0, -TUBE_RADIUS, 0.0);
    let cuts = cuts_of_the_tube(&world, body);
    assert_eq!(cuts.len(), 2, "a cut on each face of the plane");
    assert_eq!(faces_at_the_cut(&world, body), 2);
    for &e in &cuts {
        let edge = world.edge(e);
        assert!(matches!(edge.curve(), Curve::Nurbs(_)), "the data of an intersection");
        let at_seed = edge.curve().eval(0.0);
        assert!(
            at_seed.coincides(seed, edge.tolerance()),
            "{e:?} traced from {at_seed:?}"
        );
    }
    merge_and_check(&mut world, body, &edges);
    assert_eq!(faces_at_the_cut(&world, body), 1, "the faces of the plane merged");
    let [merged] = cuts_of_the_tube(&world, body)[..] else {
        panic!("one edge across the seam, got {:?}", cuts_of_the_tube(&world, body));
    };
    let edge = world.edge(merged);
    let tol = edge.tolerance();
    // The loop closes at the other crossing of the seam, where the two traces end apart on their parameter line; the
    // seed lies within the edge.
    let vertex = edge.start().expect("an open edge of a loop");
    assert_eq!(edge.end().map(|v| v.id()), Some(vertex.id()));
    assert!(vertex.point().coincides(Vec3::new(0.0, TUBE_RADIUS, 0.0), tol));
    assert!(edge.t0() < 0.0 && edge.t1() > 0.0, "[{}, {}]", edge.t0(), edge.t1());
    assert!(world.body(body).vertices().all(|v| !v.point().coincides(seed, tol)));
    let plane = world.face(
        edge.faces()
            .find(|f| matches!(f.surface(), Surface::Plane(_)))
            .expect("the plane")
            .id(),
    );
    let tube = world.face(
        edge.faces()
            .find(|f| matches!(f.surface(), Surface::Sweep(_)))
            .expect("the tube")
            .id(),
    );
    let region = plane.search_region(tube, &Hints::default()).expect("the faces meet");
    let whole = plane
        .surface()
        .intersect(
            tube.surface(),
            &region,
            &Hints::default(),
            plane.intersection_tolerance(tube),
        )
        .expect("the plane cuts the tube across");
    let [loop_] = whole.branches.as_slice() else {
        panic!("one loop, got {} branches", whole.branches.len());
    };
    for k in 0..=CUT_SAMPLES {
        let p = edge
            .curve()
            .eval(pm_numerics::part_bound(edge.t0(), edge.t1(), CUT_SAMPLES, k));
        let (_, distance) = loop_.curve.project(p, loop_.t0, loop_.t1);
        assert!(distance <= tol + loop_.deviation, "{p:?} lies {distance:e} off the cut");
    }
}

#[test]
fn the_cuts_of_two_faces_of_one_plane_traced_from_different_seeds_stay_two_edges() {
    // The seam beside the point of least y: the face below holds that point and traces its cut from there, the face
    // above from the end of its cut at the seam, the least y on its side. Two traces of one branch from different seeds
    // lie on different parameter lines; merging the faces leaves both edges, as two intersection curves of different
    // seeds were left before they were data.
    let (mut world, body, edges) = slab_less_a_tube_split_at(SEAM_BESIDE_THE_SEED);
    let cuts = cuts_of_the_tube(&world, body);
    assert_eq!(cuts.len(), 2, "a cut on each face of the plane");
    let seeded_at_an_end = cuts
        .iter()
        .filter(|&&e| {
            let edge = world.edge(e);
            edge.t0() == 0.0 || edge.t1() == 0.0
        })
        .count();
    assert_eq!(
        seeded_at_an_end, 1,
        "one cut traced from the seam, the other from within its face"
    );
    merge_and_check(&mut world, body, &edges);
    assert_eq!(faces_at_the_cut(&world, body), 1, "the faces of the plane merged");
    assert_eq!(cuts_of_the_tube(&world, body), cuts, "both edges stay");
}

#[test]
fn a_box_cuts_a_torus_across_its_tube_all_round() {
    // The cut at y = c meets the tube in two circles about the axis, which wind around the torus: the first does not
    // divide its face, the second does.
    for c in [-0.2, 0.0, 0.5] {
        let mut world = World::new();
        let ring = torus(&mut world, 1);
        let tool = block(&mut world, 2, Vec3::new(-5.0, -2.0, -5.0), Vec3::new(5.0, c, 5.0));
        // Each slice across the axis at height y is an annulus of area 4π·R·√(r² − y²); below c that is 4π·R times
        // the area of the circle of the tube below c.
        let below = (c * sqrt(1.0 - c * c) + asin(c) + PI / 2.0) / 2.0;
        let kept = 6.0 * PI * PI - 12.0 * PI * below;
        let result = run(&mut world, ring, &[tool], BoolOp::Subtract, &[kept]);
        crate::tests::assert_mesh_encloses(&world, result.bodies[0], kept);
    }
}

#[test]
fn a_pin_standing_in_a_hole_of_a_plate_fills_it() {
    // A plate 30 × 30 × 10 with a hole of radius 2 about (8, 8), and a pin of radius 2 in the hole from z = 0 to 15,
    // added: the bottom ring of the pin lies on the bottom ring of the hole, the rim of the bottom of the plate and of
    // the wall of the hole. The pin fills the hole and stands out by 5.
    let mut world = World::new();
    let c = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(30.0, 0.0, 0.0),
        Vec3::new(30.0, 30.0, 0.0),
        Vec3::new(0.0, 30.0, 0.0),
    ];
    let around = Frame::new(Vec3::new(8.0, 8.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    let loops = [
        ProfileLoop {
            segments: (0..4).map(|i| segment(c[i], c[(i + 1) % 4], i as u32 + 1)).collect(),
            corners: c.to_vec(),
        },
        ProfileLoop {
            segments: vec![ProfileSegment {
                curve: Curve::Circle(Circle::new(around, 2.0)),
                t0: 0.0,
                t1: TAU,
                direction: Direction::Against,
                name: Name::numbered(None, Token::Circle, 1),
            }],
            corners: vec![],
        },
    ];
    let plate = extruded(&mut world, 1, 0.0, &loops, 10.0);
    let pin = column(&mut world, 2, 8.0, 8.0, 2.0, 0.0, 15.0);
    let hole = PI * 4.0;
    run(
        &mut world,
        plate,
        &[pin],
        BoolOp::Unite,
        &[9000.0 - hole * 10.0 + hole * 15.0],
    );
}

#[test]
fn a_column_on_the_round_end_of_a_keyhole_plate_meets_its_rim_on_either_side() {
    // A keyhole from z = -10 to 0: the arc of radius 20 about the z axis from (10, -h) over the top to (-10, -h),
    // h = √300, closed by a tail of width 20 down to y = -40. A column of radius 20 about the z axis from z = 0 to 20,
    // added. Its bottom ring is split where the tail meets the arc into two pieces between the same two points: the
    // long one lies on the arc of the plate, the short one across the tail in the top of the plate.
    let mut world = World::new();
    let h = sqrt(300.0);
    let corner = |x: f64, y: f64| Vec3::new(x, y, -10.0);
    let (a, b, bl, br) = (
        corner(10.0, -h),
        corner(-10.0, -h),
        corner(-10.0, -40.0),
        corner(10.0, -40.0),
    );
    let start = Vec3::new(0.5, -h / 20.0, 0.0);
    let frame = Frame::new(corner(0.0, 0.0), Vec3::Z, start).expect("not parallel");
    let loops = [ProfileLoop {
        segments: vec![
            ProfileSegment {
                curve: Curve::Circle(Circle::new(frame, 20.0)),
                t0: 0.0,
                t1: 5.0 * PI / 3.0,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Arc, 1),
            },
            segment(b, bl, 1),
            segment(bl, br, 2),
            segment(br, a, 3),
        ],
        corners: vec![a, b, bl, br],
    }];
    let plate = extruded(&mut world, 1, -10.0, &loops, 10.0);
    let column = column(&mut world, 2, 0.0, 0.0, 20.0, 0.0, 20.0);
    // The keyhole is the disc and the rectangle of the tail below the chord y = -h, less the segment of the disc below
    // the chord, which both cover: the segment of the angle π/3 has the area r² (π/3 − sin(π/3)) / 2.
    let below_chord = 400.0 * (PI / 3.0 - sqrt(3.0) / 2.0) / 2.0;
    let keyhole = PI * 400.0 + 20.0 * (40.0 - h) - below_chord;
    run(
        &mut world,
        plate,
        &[column],
        BoolOp::Unite,
        &[keyhole * 10.0 + PI * 400.0 * 20.0],
    );
}

/// How far the tip of [`tab_plate`] lies from the axis, in radii: outside the circle, so that the plate reaches beyond
/// a column of that radius standing on it.
const TAB_REACH: f64 = 1.6;

/// A plate of height `height` from z = 0 bounded by an arc of the circle of `radius` about the z axis, from the angle
/// `start` over `sweep`, and two lines to a tip opposite the middle of the arc, [`TAB_REACH`] radii from the axis. The
/// arc lies on a circle whose frame starts at `start`, as a sketch makes it. Returns the plate and its area.
fn tab_plate(world: &mut World, n: u32, radius: f64, start: f64, sweep: f64, height: f64) -> (BodyId, f64) {
    let (s, c) = sin_cos(start);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::new(c, s, 0.0)).expect("not parallel");
    let arc = Curve::Circle(Circle::new(frame, radius));
    let (a, b) = (arc.eval(0.0), arc.eval(sweep));
    let tip = arc.eval(sweep / 2.0 + PI) * TAB_REACH;
    let loops = [ProfileLoop {
        segments: vec![
            ProfileSegment {
                curve: arc,
                t0: 0.0,
                t1: sweep,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Arc, n),
            },
            segment(b, tip, n),
            segment(tip, a, n + 1),
        ],
        corners: vec![a, b, tip],
    }];
    // The triangle of the ends and the tip, and the segment of the circle beyond the chord.
    let triangle = (b - a).cross(tip - a).z / 2.0;
    let segment = radius * radius / 2.0 * (sweep - sin_cos(sweep).0);
    (extruded(world, n, 0.0, &loops, height), triangle + segment)
}

#[test]
fn a_column_on_a_plate_whose_rim_follows_its_circle_keeps_its_loops_chained() {
    // The column stands on the plate, whose arc lies on the circle of the column: the lanes of the bottom rim of the
    // column move to the arc of the plate with curves computed on the arc. The column runs down from its sketch, so its
    // mantle may span two periods in u, and for some positions of the arc the curve on it lies a period away from the
    // rest of the rim. The full check in `run` finds a loop that is not chained.
    const RADIUS: f64 = 5.0;
    const HEIGHT: f64 = 1.0;
    const SWEEP: f64 = 2.0;
    for start in [-2.5, -1.0, 0.5, 2.0, 3.0] {
        let mut world = World::new();
        let (plate, area) = tab_plate(&mut world, 1, RADIUS, start, SWEEP, HEIGHT);
        let down = Frame::new(Vec3::new(0.0, 0.0, 2.0 * HEIGHT), -Vec3::Z, Vec3::X).expect("not parallel");
        let column = column_on(&mut world, 3, down, RADIUS, HEIGHT);
        let volume = (area + PI * RADIUS * RADIUS) * HEIGHT;
        run(&mut world, plate, &[column], BoolOp::Unite, &[volume]);
    }
}

/// A column of height `height` over the closed curve `curve` in z = 0, which runs counterclockwise about z over
/// [t0, t1], built face by face: its side on the extrusion of the curve and its ends on planes, bounded by two ring
/// edges on the curve and on the curve moved up, without the checks of a profile, which takes a ring only over a whole
/// period of its curve.
fn column_on_curve(world: &mut World, curve: Curve, (t0, t1): (f64, f64), height: f64) -> BodyId {
    let body = world.add_body(BodyKind::Solid, name(Token::Body, 1));
    let shell = world.add_shell(body);
    let up = Vec3::new(0.0, 0.0, height);
    let raised = curve.transformed(&pm_numerics::Transform::from_translation(up));
    let bottom = world.add_edge(curve.clone(), t0, t1, None, None, None, None);
    let top = world.add_edge(raised.clone(), t0, t1, None, None, None, None);
    let plane = |z: f64| Plane::new(Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel"));
    let lane = |edge, direction, pcurve| LoopSpec {
        lanes: vec![LaneSpec {
            edge,
            direction,
            pcurve,
        }],
    };
    let side = Surface::Extrusion(std::sync::Arc::new(ExtrusionSurface::new(curve.clone(), Vec3::Z)));
    let along = |v: f64| PCurve::Line2(Line2::new(pm_numerics::Vec2::new(0.0, v), pm_numerics::Vec2::X));
    let loops = vec![
        lane(bottom, Direction::Along, along(0.0)),
        lane(top, Direction::Against, along(height)),
    ];
    world.add_face(shell, side, Facing::Outward, name(Token::Side, 1), None, loops);
    let (low, high) = (plane(0.0), plane(height));
    let loops = vec![lane(bottom, Direction::Against, curve.on_plane(&low, t0, t1).0)];
    world.add_face(
        shell,
        Surface::Plane(low),
        Facing::Inward,
        name(Token::Start, 1),
        None,
        loops,
    );
    let loops = vec![lane(top, Direction::Along, raised.on_plane(&high, t0, t1).0)];
    world.add_face(
        shell,
        Surface::Plane(high),
        Facing::Outward,
        name(Token::End, 1),
        None,
        loops,
    );
    body
}

#[test]
fn a_ring_edge_on_a_curve_closed_only_over_its_range_fails_where_it_is_cut() {
    // A smooth closed cubic around the z axis, clamped over [0, 5]: its first and last control points meet at (5, 0)
    // and the tangents there agree, but beyond its range it runs on along the tangent of its end, so the rings of a
    // column on it have a seam at their start. A block across the rim of the top cuts the ring there; closed at the
    // first cut over [t, t + 5], it would run beyond the range.
    let r = 5.0;
    let around = |degrees: f64| {
        let (s, c) = sin_cos(degrees * PI / 180.0);
        Vec3::new(6.0 * c, 6.0 * s, 0.0)
    };
    let points = vec![
        Vec3::new(r, 0.0, 0.0),
        Vec3::new(r, 3.0, 0.0),
        around(70.0),
        around(140.0),
        around(220.0),
        around(290.0),
        Vec3::new(r, -3.0, 0.0),
        Vec3::new(r, 0.0, 0.0),
    ];
    let knots = KnotVector::new(
        3,
        vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0, 5.0, 5.0],
        false,
    )
    .expect("clamped knots");
    let seamed = Curve::Nurbs(Arc::new(
        Nurbs::new(Arc::new(knots), points, Vec::new()).expect("a closed cubic"),
    ));
    let mut world = World::new();
    let column = column_on_curve(&mut world, seamed, (0.0, 5.0), 10.0);
    let ring = world
        .body(column)
        .edges()
        .find(|e| e.is_ring() && e.middle().z > 5.0)
        .expect("the ring of the top")
        .id();
    assert!(!world.edge(ring).repeats_over_range());
    // Such a column is built here by hand only: the check of the topology finds its rings, so no operation leaves it.
    let seams = world.check_topology(CheckScope::Operation);
    assert!(seams.contains(&CheckError::SeamedRing { edge: ring }), "{seams:?}");
    assert!(
        seams.iter().all(|e| matches!(e, CheckError::SeamedRing { .. })),
        "{seams:?}"
    );
    let tool = block(&mut world, 2, Vec3::new(3.0, -1.0, 8.0), Vec3::new(8.0, 1.0, 12.0));
    let failed = world.boolean(column, &[tool], BoolOp::Subtract);
    assert_eq!(failed, Err(BooleanError::SeamedRing(ring)));
    // The general case: on the circle, which repeats, the same cut succeeds.
    let mut world = World::new();
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let column = column_on_curve(&mut world, Curve::Circle(Circle::new(frame, r)), (0.0, TAU), 10.0);
    let tool = block(&mut world, 2, Vec3::new(3.0, -1.0, 8.0), Vec3::new(8.0, 1.0, 12.0));
    assert!(world.boolean(column, &[tool], BoolOp::Subtract).is_ok());
}

#[test]
fn a_tube_on_a_face_touching_its_edge_meets_it_at_a_vertex() {
    // A rib 92 × 12 × 60 and a tube of radii 11 and 8, 28 long, standing on its side face y = −6 about (81, −6, 0):
    // the outer circle of the tube touches the end edge x = 92 of that face at (92, −6, 0). United, the circle lies on
    // the face, and its loop meets the boundary of the face at the touch: both edges get a vertex there. Without it,
    // the circle moved by a rounding of 2.4e-10 towards the edge (as the sketch of bug report
    // 2026-11-01-tube-united-with-a-bored-rib solved it) crossed the edge, and the face bounded no region. The exact
    // touch and the circle that stays a rounding short of the edge give the same body. The volume is the rib and the
    // tube, 92 · 12 · 60 + π · (11² − 8²) · 28.
    let touch = Vec3::new(92.0, -6.0, 0.0);
    for shift in [0.0, 2.4e-10, -2.4e-10] {
        let mut world = World::new();
        let rib = block(&mut world, 1, Vec3::new(0.0, -6.0, -30.0), Vec3::new(92.0, 6.0, 30.0));
        let foot = Frame::new(Vec3::new(81.0 + shift, -6.0, 0.0), -Vec3::Y, Vec3::X).expect("not parallel");
        let tube = pipe_on(&mut world, 2, foot, 11.0, 8.0, 28.0, 0.0);
        let result = run(
            &mut world,
            rib,
            &[tube],
            BoolOp::Unite,
            &[92.0 * 12.0 * 60.0 + PI * (121.0 - 64.0) * 28.0],
        );
        let body = world.body(result.bodies[0]);
        let at_touch = |v: Option<pm_topology::VertexRef<'_>>| v.is_some_and(|v| v.point().dist(touch) < 1e-9);
        let circle = body
            .edges()
            .find(|e| matches!(e.curve(), Curve::Circle(c) if (c.radius() - 11.0).abs() < 1e-9) && at_touch(e.start()))
            .unwrap_or_else(|| panic!("the circle on the face starts at the touch, shifted by {shift}"));
        assert!(at_touch(circle.end()), "a ring from the touch around to it");
        let lines = body
            .edges()
            .filter(|e| matches!(e.curve(), Curve::Line(_)) && (at_touch(e.start()) || at_touch(e.end())))
            .count();
        assert_eq!(lines, 2, "the end edge is split at the touch, shifted by {shift}");
    }
}

#[test]
fn a_prism_whose_slanted_side_meets_a_wall_next_to_its_apex_edge_on_the_wall_unites_with_it() {
    // A block 20 × 25 × 40 and a triangular prism (19.5, 0), (45, 0), (20 + δ, 24) from z = −1 to 41. Its slanted side
    // crosses the wall x = 20 of the block at 1.3°, at y* = 24 · 0.5 / (0.5 + δ), δ / tan α below its apex edge, which
    // lies δ beyond the wall. Within the tolerance of the wall (δ = 3.7·10⁻⁶) the line of the two planes lies inside the
    // zone of the angle around the apex edge: it is that edge. The volume is that of the general case, whatever δ:
    // the block, the prism, less the triangle 0.5 × y* of the prism behind the wall over the 40 of the block.
    for delta in [0.0, 3.7e-6, 1e-3] {
        let mut world = World::new();
        let block = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 25.0, 40.0));
        let prism = prism_at(
            &mut world,
            2,
            &[(19.5, 0.0), (45.0, 0.0), (20.0 + delta, 24.0)],
            -1.0,
            42.0,
        );
        name_all(&mut world);
        let behind = 24.0 * 0.5 / (0.5 + delta);
        let volume = 20.0 * 25.0 * 40.0 + 25.5 * 24.0 / 2.0 * 42.0 - 0.5 * behind / 2.0 * 40.0;
        run(&mut world, block, &[prism], BoolOp::Unite, &[volume]);
    }
}

/// The cube of edge 10 at the origin as an import describes it, with its bottom, the plane z = 0, in two Faces side by
/// side that meet in the Edge from (5, 0, 0) to (5, 10, 0): a box with a split bottom, which no operation of the
/// kernel merges again, as a Body made of several Faces on one plane (a SubD solid with a flat bottom, an imported
/// part) is.
fn cube_with_a_split_bottom(world: &mut World) -> BodyId {
    use Direction::{Against, Along};
    let corner = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    // The bottom A B C D E F around, the top A′ C′ D′ F′ above A, C, D and F.
    let vertices = vec![
        corner(0.0, 0.0, 0.0),
        corner(5.0, 0.0, 0.0),
        corner(10.0, 0.0, 0.0),
        corner(10.0, 10.0, 0.0),
        corner(5.0, 10.0, 0.0),
        corner(0.0, 10.0, 0.0),
        corner(0.0, 0.0, 10.0),
        corner(10.0, 0.0, 10.0),
        corner(10.0, 10.0, 10.0),
        corner(0.0, 10.0, 10.0),
    ];
    // AB, BC, CD, DE, EF, FA, the split BE, then AA′, CC′, DD′, FF′ and the top A′C′, C′D′, D′F′, F′A′.
    let ends = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 4),
        (4, 5),
        (5, 0),
        (1, 4),
        (0, 6),
        (2, 7),
        (3, 8),
        (5, 9),
        (6, 7),
        (7, 8),
        (8, 9),
        (9, 6),
    ];
    let edges = ends
        .iter()
        .map(|&(start, end)| BoundaryEdge {
            curve: Curve::Line(Line::new(
                vertices[start],
                (vertices[end] - vertices[start]).normalized().expect("apart"),
            )),
            start,
            end,
        })
        .collect();
    let face = |origin: Vec3, normal: Vec3, x: Vec3, lanes: Vec<(usize, Direction)>| BoundaryFace {
        surface: Surface::Plane(Plane::new(Frame::new(origin, normal, x).expect("not parallel"))),
        facing: Facing::Outward,
        loops: vec![lanes],
        points: Vec::new(),
    };
    let top = corner(0.0, 0.0, 10.0);
    let faces = vec![
        face(
            Vec3::ZERO,
            -Vec3::Z,
            Vec3::X,
            vec![(5, Against), (4, Against), (6, Against), (0, Against)],
        ),
        face(
            Vec3::ZERO,
            -Vec3::Z,
            Vec3::X,
            vec![(6, Along), (3, Against), (2, Against), (1, Against)],
        ),
        face(
            top,
            Vec3::Z,
            Vec3::X,
            vec![(11, Along), (12, Along), (13, Along), (14, Along)],
        ),
        face(
            Vec3::ZERO,
            -Vec3::Y,
            Vec3::X,
            vec![(0, Along), (1, Along), (8, Along), (11, Against), (7, Against)],
        ),
        face(
            corner(10.0, 0.0, 0.0),
            Vec3::X,
            Vec3::Y,
            vec![(2, Along), (9, Along), (12, Against), (8, Against)],
        ),
        face(
            corner(0.0, 10.0, 0.0),
            Vec3::Y,
            Vec3::X,
            vec![(3, Along), (4, Along), (10, Along), (13, Against), (9, Against)],
        ),
        face(
            Vec3::ZERO,
            -Vec3::X,
            Vec3::Y,
            vec![(5, Along), (7, Along), (14, Against), (10, Against)],
        ),
    ];
    let spec = BoundarySpec {
        vertices,
        edges,
        solids: vec![BoundarySolid { shells: vec![faces] }],
        sheets: Vec::new(),
    };
    let named = |cell: crate::ImportCell| {
        let (kind, n) = match cell {
            crate::ImportCell::Body(i) => (Token::Body, i),
            crate::ImportCell::Face(i) => (Token::Face, i),
            crate::ImportCell::Edge(i) => (Token::Line, i),
            crate::ImportCell::Vertex(i) => (Token::Point, i),
        };
        Some(Name::numbered(None, kind, n as u32 + 1))
    };
    world.import_bodies(&spec, named).expect("a cube")[0]
}

#[test]
fn merging_faces_keeps_the_ends_of_the_transferred_lanes_within_their_vertices() {
    // Both the offset of the planes and the displacement of one outer Vertex are below resolution. At three
    // quarters of it in perpendicular directions their resultant exceeds it. At half it stays within.
    for (fraction, merges) in [(0.5, true), (0.75, false)] {
        let mut world = World::new();
        let cube = cube_with_a_split_bottom(&mut world);
        let (between, keep, remove) = world
            .body(cube)
            .edges()
            .find_map(|e| {
                let mut faces = e.faces();
                let (a, b) = (faces.next()?.id(), faces.next()?.id());
                world.merges_faces(a, b).then_some((e.id(), a.min(b), a.max(b)))
            })
            .expect("the two halves of the bottom");
        let shift = LINEAR_RESOLUTION * fraction;
        let plane = Frame::new(Vec3::Z * shift, -Vec3::Z, Vec3::X).expect("perpendicular axes");
        world.face_mut(keep).set_surface(Surface::Plane(Plane::new(plane)));
        let outer = world
            .face(remove)
            .edges()
            .flat_map(|e| e.vertices())
            .find(|v| v.faces().all(|f| f.id() != keep))
            .expect("an outer Vertex");
        let (id, at) = (outer.id(), outer.point());
        world.vertex_mut(id).set_point(at + Vec3::X * shift);
        assert_eq!(world.deep_check(Some(cube)), vec![]);
        assert_eq!(world.merges_faces(keep, remove), merges);
        world.merge_faces_along(&[between]);
        assert_eq!(world.faces().try_get(remove).is_none(), merges);
        assert_eq!(world.deep_check(Some(cube)), vec![]);
    }
}

#[test]
fn a_cylinder_whose_cap_lies_across_two_coplanar_faces_of_the_bottom_adds_or_takes_its_volume() {
    // The analytic counterpart of the circle of a cap across the four Faces of the flat bottom of a SubD solid. The cap
    // of a column of radius 2 lies in the plane of the bottom across the Edge between its two Faces: a circle that lies
    // on the plane over its whole range, with each Face holding its part of it. United the column is a boss under the
    // bottom, subtracted a blind bore from it. The centre of the circle is on the Edge, as the circle meets both Faces
    // alike, or beside it, as the seam of the circle lies in one Face.
    for (x, y) in [(5.0, 5.0), (4.0, 5.0), (6.5, 3.0)] {
        let (r, h) = (2.0, 3.0);
        let of_column = PI * r * r * h;
        let mut world = World::new();
        let cube = cube_with_a_split_bottom(&mut world);
        let boss = column(&mut world, 2, x, y, r, -h, h);
        let united = run(&mut world, cube, &[boss], BoolOp::Unite, &[1000.0 + of_column]);
        assert_eq!(united.bodies, vec![cube], "({x}, {y})");
        assert_eq!(
            united.overlaps,
            vec![false],
            "({x}, {y}): a boss under the bottom shares no volume"
        );
        let mut world = World::new();
        let cube = cube_with_a_split_bottom(&mut world);
        let bore = column(&mut world, 2, x, y, r, 0.0, h);
        let cut = run(&mut world, cube, &[bore], BoolOp::Subtract, &[1000.0 - of_column]);
        assert_eq!(cut.bodies, vec![cube], "({x}, {y})");
    }
}
