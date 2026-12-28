//! Tests of the boolean of two solids whose faces share an edge and touch each other at an end of it: a block whose
//! front runs out of a straight wall, and a slanted tool that stands on it over the same outline.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometry::{Circle, Curve, CurveEval, Frame, KnotVector, NurbsCurve};
use pm_naming::{Name, Token};
use pm_numerics::{Transform, Vec3};
use pm_topology::{BodyId, Direction, World};

use crate::boolean_tests::{extruded, extruded_along, run};
use crate::tests::segment;
use crate::{BoolOp, ProfileLoop, ProfileSegment};

/// The height of the block.
const HEIGHT: f64 = 25.0;

/// The edge of the front in the plane z = 0 over [0, `t1`], from the wall x = 0, which it leaves without an angle.
fn front(curve: Curve, t1: f64) -> ProfileSegment {
    ProfileSegment {
        curve,
        t0: 0.0,
        t1,
        direction: Direction::Along,
        name: Name::numbered(None, Token::Arc, 1),
    }
}

/// The front along the Bézier curve with the control points `points` (x, y).
fn bezier(points: &[(f64, f64)]) -> ProfileSegment {
    let degree = points.len() - 1;
    let mut knots = vec![0.0; degree + 1];
    knots.extend(vec![1.0; degree + 1]);
    let knots = Arc::new(KnotVector::new(degree, knots, false).expect("valid knots"));
    let points = points.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
    let curve = NurbsCurve::new(knots, points, Vec::new()).expect("a regular curve");
    front(Curve::Nurbs(Arc::new(curve)), 1.0)
}

/// The front that leaves the wall without curvature too: a touch of third order with it.
fn running_out() -> ProfileSegment {
    bezier(&[
        (0.0, 0.0),
        (0.0, 7.75),
        (0.0, 14.55),
        (6.7, 21.25),
        (13.5, 21.25),
        (21.25, 21.25),
    ])
}

/// The front that starts and ends straight along y.
fn between_two_walls() -> ProfileSegment {
    bezier(&[
        (0.0, 0.0),
        (0.0, 8.0),
        (0.0, 15.0),
        (10.0, 22.0),
        (10.0, 29.0),
        (10.0, 37.0),
    ])
}

/// The front along a quarter of a circle of radius 10: a cylinder that touches the wall.
fn quarter() -> ProfileSegment {
    let frame = Frame::new(Vec3::new(10.0, 0.0, 0.0), -Vec3::Z, -Vec3::X).expect("not parallel");
    front(Curve::Circle(Circle::new(frame, 10.0)), PI / 2.0)
}

/// The outline of the front and the lines through `corners`, from its end back to its start.
fn closed(front: ProfileSegment, corners: &[(f64, f64)]) -> ProfileLoop {
    let mut points = vec![front.curve.eval(front.t0), front.curve.eval(front.t1)];
    points.extend(corners.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)));
    let mut segments = vec![front];
    segments.extend((1..points.len()).map(|i| segment(points[i], points[(i + 1) % points.len()], i as u32)));
    ProfileLoop {
        segments,
        corners: points,
    }
}

/// `profile` run the other way round.
fn reversed(profile: ProfileLoop) -> ProfileLoop {
    let mut segments: Vec<_> = profile
        .segments
        .into_iter()
        .map(|s| ProfileSegment {
            direction: s.direction.reversed(),
            ..s
        })
        .collect();
    segments.reverse();
    let mut corners = profile.corners;
    corners[1..].reverse();
    ProfileLoop { segments, corners }
}

/// The outlines by name and width across the wall: with the material above the front, between it and the wall, which
/// end in a cusp, and with the material below it, where the wall runs on into the front.
fn outlines() -> [(&'static str, ProfileLoop, f64); 6] {
    let cusp = |front: ProfileSegment, y: f64| closed(front, &[(60.0, y), (60.0, 98.0), (0.0, 98.0)]);
    let smooth = |front: ProfileSegment, x: f64| reversed(closed(front, &[(x, -20.0), (0.0, -20.0)]));
    let walled = closed(between_two_walls(), &[(10.0, 98.0), (0.0, 98.0)]);
    [
        ("a cusp", cusp(running_out(), 21.25), 60.0),
        ("a smooth corner", smooth(running_out(), 21.25), 21.25),
        ("a cusp at a cylinder", cusp(quarter(), 10.0), 60.0),
        ("a smooth corner at a cylinder", smooth(quarter(), 10.0), 10.0),
        ("a cusp with both ends straight", walled, 10.0),
        ("smooth corners at both ends", smooth(between_two_walls(), 10.0), 10.0),
    ]
}

fn volume(world: &World, body: BodyId) -> f64 {
    world.body(body).mass_properties(1e-6).expect("converges").volume
}

/// The block over `outline` and the tool over the same outline at the top of the block, moved by `by` from there.
fn block_and_tool(outline: &ProfileLoop, by: Vec3) -> (World, BodyId, BodyId) {
    let mut world = World::new();
    let block = extruded(&mut world, 1, 0.0, std::slice::from_ref(outline), HEIGHT);
    let up = Transform::from_translation(Vec3::Z * HEIGHT);
    let raised = ProfileLoop {
        segments: outline
            .segments
            .iter()
            .map(|s| ProfileSegment {
                curve: s.curve.transformed(&up),
                ..s.clone()
            })
            .collect(),
        corners: outline.corners.iter().map(|&c| c + Vec3::Z * HEIGHT).collect(),
    };
    let frame = Frame::new(Vec3::Z * HEIGHT, Vec3::Z, Vec3::X).expect("not parallel");
    let tool = extruded_along(&mut world, 2, frame, &[raised], by);
    (world, block, tool)
}

/// How far the tool leans along the wall over its height, either way.
const LEANS: [f64; 2] = [38.9, -38.9];

#[test]
fn a_tower_leaning_along_the_wall_its_front_runs_out_of_is_united_subtracted_and_intersected() {
    for (_, outline, _) in outlines() {
        for lean in LEANS {
            let (world, block, tool) = block_and_tool(&outline, Vec3::new(0.0, lean, 37.0));
            let (below, above) = (volume(&world, block), volume(&world, tool));
            for (op, volumes) in [
                (BoolOp::Unite, vec![below + above]),
                (BoolOp::Subtract, vec![below]),
                (BoolOp::Intersect, vec![]),
            ] {
                run(&mut world.clone(), block, &[tool], op, &volumes);
                // The solids lie on opposite sides of the plane between them: neither is the first by nature.
                let volumes = if op == BoolOp::Subtract { vec![above] } else { volumes };
                run(&mut world.clone(), tool, &[block], op, &volumes);
            }
        }
    }
}

#[test]
fn a_tool_sunk_from_the_common_edge_shares_what_it_overlaps() {
    // The tool goes down into the block from the same outline: at the depth z it is the outline moved by
    // lean · z / depth along the wall, and both share the area of the outline less that way times its width. Leaning
    // by little, the fronts stay within the tolerance of each other far down along the wall.
    let depth = 20.0;
    for (_, outline, width) in outlines() {
        for lean in [15.0, -15.0, 1.0, -1.0_f64] {
            let (world, block, tool) = block_and_tool(&outline, Vec3::new(0.0, lean, -depth));
            let (whole, sunk) = (volume(&world, block), volume(&world, tool));
            let shared = sunk - width * lean.abs() * depth / 2.0;
            for (op, volume) in [
                (BoolOp::Intersect, shared),
                (BoolOp::Unite, whole + sunk - shared),
                (BoolOp::Subtract, whole - shared),
            ] {
                run(&mut world.clone(), block, &[tool], op, &[volume]);
            }
        }
    }
}
