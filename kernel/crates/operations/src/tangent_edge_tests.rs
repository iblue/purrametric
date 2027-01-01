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
use crate::prelude::*;
use crate::tests::segment;
use crate::{BoolOp, BooleanError, ProfileLoop, ProfileSegment};

/// The height of the block.
const HEIGHT: f64 = 25.0;

/// The size of an outline: scaled by `factor` about the point (0, `middle`) of the wall.
#[derive(Clone, Copy)]
struct Size {
    factor: f64,
    middle: f64,
}

impl Size {
    /// The point (x, y) of the outline in its size.
    fn point(self, (x, y): (f64, f64)) -> Vec3 {
        Vec3::new(self.factor * x, self.middle + self.factor * (y - self.middle), 0.0)
    }
}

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
fn bezier(size: Size, points: &[(f64, f64)]) -> ProfileSegment {
    let degree = points.len() - 1;
    let mut knots = vec![0.0; degree + 1];
    knots.extend(vec![1.0; degree + 1]);
    let knots = Arc::new(KnotVector::new(degree, knots, false).expect("valid knots"));
    let points = points.iter().map(|&p| size.point(p)).collect();
    let curve = NurbsCurve::new(knots, points, Vec::new()).expect("a regular curve");
    front(Curve::Nurbs(Arc::new(curve)), 1.0)
}

/// The front that leaves the wall without curvature too: a touch of third order with it.
fn running_out(size: Size) -> ProfileSegment {
    bezier(
        size,
        &[
            (0.0, 0.0),
            (0.0, 7.75),
            (0.0, 14.55),
            (6.7, 21.25),
            (13.5, 21.25),
            (21.25, 21.25),
        ],
    )
}

/// The front that starts and ends straight along y.
fn between_two_walls(size: Size) -> ProfileSegment {
    bezier(
        size,
        &[
            (0.0, 0.0),
            (0.0, 8.0),
            (0.0, 15.0),
            (10.0, 22.0),
            (10.0, 29.0),
            (10.0, 37.0),
        ],
    )
}

/// The front along a quarter of a circle of radius 10: a cylinder that touches the wall.
fn quarter(size: Size) -> ProfileSegment {
    let frame = Frame::new(size.point((10.0, 0.0)), -Vec3::Z, -Vec3::X).expect("not parallel");
    front(Curve::Circle(Circle::new(frame, 10.0 * size.factor)), PI / 2.0)
}

/// The outline of the front and the lines through `corners`, from its end back to its start.
fn closed(size: Size, front: ProfileSegment, corners: &[(f64, f64)]) -> ProfileLoop {
    let mut points = vec![front.curve.eval(front.t0), front.curve.eval(front.t1)];
    points.extend(corners.iter().map(|&p| size.point(p)));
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

/// The outlines by name and width across the wall, scaled by `factor` about a point of the wall inside them: with the
/// material above the front, between it and the wall, which end in a cusp, and with the material below it, where the
/// wall runs on into the front.
fn outlines(factor: f64) -> [(&'static str, ProfileLoop, f64); 6] {
    let (above, below) = (Size { factor, middle: 40.0 }, Size { factor, middle: -10.0 });
    let cusp = |front: fn(Size) -> ProfileSegment, y: f64| {
        closed(above, front(above), &[(60.0, y), (60.0, 98.0), (0.0, 98.0)])
    };
    let smooth =
        |front: fn(Size) -> ProfileSegment, x: f64| reversed(closed(below, front(below), &[(x, -20.0), (0.0, -20.0)]));
    let walled = closed(above, between_two_walls(above), &[(10.0, 98.0), (0.0, 98.0)]);
    [
        ("a cusp", cusp(running_out, 21.25), 60.0),
        ("a smooth corner", smooth(running_out, 21.25), 21.25),
        ("a cusp at a cylinder", cusp(quarter, 10.0), 60.0),
        ("a smooth corner at a cylinder", smooth(quarter, 10.0), 10.0),
        ("a cusp with both ends straight", walled, 10.0),
        ("smooth corners at both ends", smooth(between_two_walls, 10.0), 10.0),
    ]
    .map(|(name, outline, width)| (name, outline, factor * width))
}

fn volume(world: &World, body: BodyId) -> f64 {
    world.body(body).mass_properties(1e-6).expect("converges").volume
}

/// The block over `outline` and the tool over `on_top` at the top of the block, moved by `by` from there.
fn block_and_tool(outline: &ProfileLoop, on_top: &ProfileLoop, by: Vec3) -> (World, BodyId, BodyId) {
    let mut world = World::new();
    let block = extruded(&mut world, 1, 0.0, std::slice::from_ref(outline), HEIGHT);
    let up = Transform::from_translation(Vec3::Z * HEIGHT);
    let raised = ProfileLoop {
        segments: on_top
            .segments
            .iter()
            .map(|s| ProfileSegment {
                curve: s.curve.transformed(&up),
                ..s.clone()
            })
            .collect(),
        corners: on_top.corners.iter().map(|&c| c + Vec3::Z * HEIGHT).collect(),
    };
    let frame = Frame::new(Vec3::Z * HEIGHT, Vec3::Z, Vec3::X).expect("not parallel");
    let tool = extruded_along(&mut world, 2, frame, &[raised], by);
    (world, block, tool)
}

/// How far the tool leans along the wall over its height, either way.
const LEANS: [f64; 2] = [38.9, -38.9];

#[test]
fn a_tower_leaning_along_the_wall_its_front_runs_out_of_is_united_subtracted_and_intersected() {
    for (_, outline, _) in outlines(1.0) {
        for lean in LEANS {
            let (world, block, tool) = block_and_tool(&outline, &outline, Vec3::new(0.0, lean, 37.0));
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
    for (_, outline, width) in outlines(1.0) {
        for lean in [15.0, -15.0, 1.0, -1.0_f64] {
            let (world, block, tool) = block_and_tool(&outline, &outline, Vec3::new(0.0, lean, -depth));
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

/// The union of the block over the outline `outline` with the tool over the outline `factor` times as large at the top
/// of it, leaning by `lean`: the volumes of the bodies it leaves, and what they add up to where nothing is lost.
fn united(outline: usize, factor: f64, lean: f64) -> Result<(Vec<f64>, f64), BooleanError> {
    let [block, on_top] = [1.0, factor].map(|factor| outlines(factor)[outline].1.clone());
    let (mut world, block, tool) = block_and_tool(&block, &on_top, Vec3::new(0.0, lean, 37.0));
    let sum = volume(&world, block) + volume(&world, tool);
    let result = world.boolean(block, &[tool], BoolOp::Unite)?;
    Ok((result.bodies.iter().map(|&b| volume(&world, b)).collect(), sum))
}

#[test]
fn a_tower_on_the_arc_of_a_wall_slightly_larger_or_smaller_than_the_top_is_one_solid_with_it() {
    // By 10⁻⁵ to 10⁻² the arc of the one starts 10⁻⁴ to 0.1 mm beyond that of the other, whose start lies on the wall
    // edge within the tolerance up to 0.014 mm: √(2 · 10 mm · 10⁻⁵ mm). The body keeps the volumes of both to 10⁻⁸.
    const SMOOTH_AT_A_CYLINDER: usize = 3;
    for factor in [
        0.99, 0.998, 0.999, 0.9995, 0.9999, 0.99999, 1.00001, 1.0001, 1.0005, 1.001, 1.002, 1.003, 1.01,
    ] {
        for lean in [38.9, -38.9, 0.0] {
            let (volumes, sum) = united(SMOOTH_AT_A_CYLINDER, factor, lean)
                .unwrap_or_else(|e| panic!("{factor} times as large, leaning by {lean}: {e:?}"));
            let [volume] = volumes[..] else {
                panic!("{factor} times as large, leaning by {lean}: {volumes:?}");
            };
            assert!(
                (volume - sum).abs() < 1e-8 * sum,
                "{factor}, {lean}: {volume} against {sum}"
            );
        }
    }
}

#[test]
fn a_tower_of_any_size_is_one_solid_with_the_top_or_fails() {
    // Near its own size the outlines run beside each other within the tolerance over a stretch at which nothing tells
    // which is the outer one: there the union fails. Whatever the size, it never leaves the two solids apart.
    for outline in 0..6 {
        for factor in [0.995, 0.999, 0.9999, 0.99999, 1.00001, 1.0001, 1.001, 1.002, 1.005] {
            for lean in [38.9, 0.0] {
                if let Ok((volumes, sum)) = united(outline, factor, lean) {
                    assert_eq!(volumes.len(), 1, "outline {outline}, {factor}, {lean}");
                    assert!(
                        (volumes[0] - sum).abs() < 1e-7 * sum,
                        "outline {outline}, {factor}, {lean}"
                    );
                }
            }
        }
    }
    // The tips of two cusps are thinner than the tolerance beside each other: no side of them is told.
    const CUSP: usize = 0;
    assert!(matches!(united(CUSP, 0.999, 0.0), Err(BooleanError::Unresolved(_))));
    assert!(matches!(united(CUSP, 1.001, 0.0), Err(BooleanError::NotManifold(_))));
}
