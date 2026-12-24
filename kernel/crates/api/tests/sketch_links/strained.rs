//! Links in a sketch on Faces whose flat no formula gives: walls that are unrolled by computation, a ring of walls, and
//! Faces that cannot be unrolled and are strained. What the sketch has of the model is measured in space instead: every
//! place of a curve it has taken, carried back onto the Faces, lies on the edge the curve was taken from.

use pm_features::prelude::*;
use pm_features::{EndCondition, ToolOperation};
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, SurfaceEval};
use pm_naming::{Name, Reference};
use pm_numerics::{Box2, Vec2, Vec3};
use pm_protocol::sketch::{
    ConstraintSpec as C, DerivationKindSpec as K, EntitySpec, SketchOp, SketchRef as R, SplineEndsSpec,
};
use pm_sketch::ContentPoint;
use pm_topology::{Face, FaceId};

use crate::bench::{Bench, Ground, circle, con, created, derive, line, pt};
use crate::is_same_within;
use crate::scene::{MIDDLE, Model, Scene, block, curved_block, cylinder};

/// How far a place of a curve on the Faces may lie from the edge it was taken from, in mm: the image of an edge is
/// fitted within the linear resolution, on Faces whose flat stretches lengths by less than a half.
const ON_EDGE: f64 = 2e-5;

/// How far a point may lie from where it was when the model is again as it was, in mm: the solve of a flat of least
/// strain ends within the linear resolution.
const CAME_BACK: f64 = 1e-5;

/// The places of a curve that are measured.
const PLACES: u32 = 12;

/// How far the edges are offset, in mm.
const MOVED: f64 = 0.3;

/// The radius of a rounding, in mm.
const ROUND: f64 = 1.5;

/// The wall of the curved block that no formula unrolls.
const CURVED_WALL: &str = "Extrude 1 · Side(Sketch 1 / InterpolatingSpline 1)";

/// Where the wall of the curved block is met beside its hole along x, in mm.
const BESIDE_THE_HOLE: f64 = 30.0;

/// A part, the Faces of it that a sketch lies on, and the numbers the part takes on.
struct OnFaces {
    scene: Scene,
    /// What is done to the part of the scene before the sketch.
    change: fn(&mut Bench, &[f64]),
    /// How the names of the Faces begin.
    faces: &'static [&'static str],
    steps: &'static [&'static [f64]],
}

/// Faces with all of their edges taken into a sketch on them, and what is linked to these.
struct Linked {
    model: Model,
    sketch: Name,
    /// The edges, and the curves of the sketch that are taken from each.
    taken: Vec<(Name, Vec<Name>)>,
}

/// Draws in a sketch on the Faces: all of their edges, the offset of the first, a line that ends on the first, and one
/// that ends on the last.
fn linked(on: &OnFaces) -> Linked {
    let numbers = on.scene.start;
    let mut model = (on.scene.build)(numbers);
    (on.change)(&mut model.bench, numbers);
    let bench = &mut model.bench;
    let state = bench.part.current();
    let world = state.world();
    let is_asked = |face: &Face| on.faces.iter().any(|begin| face.name().to_text().starts_with(begin));
    let faces: Vec<FaceId> = world
        .faces()
        .iter()
        .filter(|(_, f)| is_asked(f))
        .map(|(id, _)| id)
        .collect();
    let lanes = || faces.iter().flat_map(|&id| world.face(id).lanes().collect::<Vec<_>>());
    let mut edges: Vec<Name> = lanes().map(|lane| lane.edge().name().expect("named").clone()).collect();
    edges.sort();
    edges.dedup();
    let of_first = world.face(faces[0]);
    let range = of_first
        .lanes()
        .fold(Box2::empty(), |range, lane| range.union(&lane.uv_box()));
    let middle = range.center();
    let origin = of_first.surface().eval(middle.x, middle.y);
    let references = faces.iter().map(|&id| {
        let name = world.face(id).name().clone();
        Reference::new(state, name).expect("a face")
    });
    let ground = Ground::Faces(references.collect(), origin);
    let sketch = bench.sketch_at(ground);
    let ids: Vec<_> = edges.iter().map(|edge| bench.id(edge)).collect();
    let [first, last] = [&edges[0], &edges[edges.len() - 1]].map(|edge| bench.n(edge));
    let origin = {
        let solved = bench.solved(&sketch);
        let name = solved.point(solved.origin()).name.clone();
        bench.n(&name)
    };
    let mut ops: Vec<_> = ids.iter().map(|&id| derive(K::Convert, &[id], false)).collect();
    let next = ops.len() as u32;
    let on = |point: R, curve: R| con(C::PointOnCurve { point, curve });
    ops.extend([
        derive(K::Offset { distance: MOVED }, &ids[..1], false),
        pt(Vec2::new(0.1, 0.4)),
        line(origin, created(next + 1)),
        on(created(next + 1), first),
        pt(Vec2::new(0.2, -0.4)),
        line(created(next + 1), created(next + 4)),
        on(created(next + 4), last),
    ]);
    let made = bench.edited(&sketch, &ops);
    let taken = edges.into_iter().zip(made).collect();
    Linked { model, sketch, taken }
}

impl Linked {
    /// What lies elsewhere than on its edge.
    fn measure(&self, bench: &Bench) -> Vec<String> {
        let entry = bench.part.current().sketch(&self.sketch).expect("solved");
        let edges = bench.input(&self.sketch).world().edges();
        let mut wrong = Vec::new();
        for (edge, curves) in &self.taken {
            let (_, on) = edges.iter().find(|(_, e)| e.name() == Some(edge)).expect("the edge");
            let curves = curves
                .iter()
                .filter_map(|name| entry.sketch.named_curve(name).ok().flatten());
            let curves: Vec<_> = curves.collect();
            if curves.is_empty() {
                wrong.push(format!("nothing is taken of {}", edge.to_text()));
            }
            for curve in curves {
                for k in 0..=PLACES {
                    let t = curve.t0 + (curve.t1 - curve.t0) * f64::from(k) / f64::from(PLACES);
                    let place = entry.place().point_in_space(curve.curve.eval(t));
                    let off = place.map_or(f64::INFINITY, |p| on.curve().project(p, on.t0(), on.t1()).1);
                    if off > ON_EDGE {
                        wrong.push(format!("{} at {k} of {PLACES}: {off:.1e} off", edge.to_text()));
                    }
                }
            }
        }
        wrong
    }
}

/// How far the points of a sketch lie from where they were.
fn farthest(was: &[ContentPoint], now: &[ContentPoint]) -> f64 {
    let off = |p: &ContentPoint| {
        let before = was.iter().find(|q| q.name == p.name);
        before.map_or(f64::INFINITY, |q| q.position.dist(p.position))
    };
    now.iter().map(off).fold(0.0, f64::max)
}

/// Takes a sketch on Faces through the steps of the part and back.
fn holds(on: &OnFaces) {
    let mut linked = linked(on);
    let mut wrong = linked.measure(&linked.model.bench);
    let first = linked.model.bench.solved(&linked.sketch).content();
    let free = linked.model.bench.solved(&linked.sketch).analysis().degrees_of_freedom;
    for step in on.steps.iter().copied().chain([on.scene.start]) {
        if let Err(e) = linked.model.set(step) {
            wrong.push(format!("at {step:?}: {:?}", e.error));
            continue;
        }
        let mut again = linked.model.bench.reopened();
        again.update().expect("the file regenerates");
        for (which, bench) in [("the part", &linked.model.bench), ("its file", &again)] {
            let now = bench.solved(&linked.sketch).analysis().degrees_of_freedom;
            if now != free {
                wrong.push(format!("at {step:?}, {which}: {now} degrees of freedom, not {free}"));
            }
            let found = linked.measure(bench);
            wrong.extend(found.iter().map(|w| format!("at {step:?}, {which}: {w}")));
        }
        let [now, reopened] = [&linked.model.bench, &again].map(|b| b.solved(&linked.sketch).content());
        if !is_same_within(&now, &reopened, CAME_BACK) {
            wrong.push(format!("at {step:?}: the file has another sketch"));
        }
    }
    let last = linked.model.bench.solved(&linked.sketch).content();
    if !is_same_within(&first, &last, CAME_BACK) {
        let far = farthest(&first.points, &last.points);
        wrong.push(format!("came back elsewhere, by {far:.1e}"));
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

#[test]
fn what_is_taken_of_the_rounding_of_a_column_lies_on_its_edges_while_the_column_changes() {
    holds(&OnFaces {
        scene: cylinder(),
        change: |bench, n| bench.fillet(Vec3::new(n[0], n[1] + n[2], n[3]), ROUND),
        faces: &["Fillet 1 "],
        steps: &[
            &[31.0, 12.5, 8.2, 10.0, 0.0],
            &[50.0, 14.0, 3.0, 25.0, 0.0],
            &[30.0, 12.0, 25.0, 10.0, 0.0],
        ],
    });
}

#[test]
fn what_is_taken_of_the_rounding_of_a_curved_edge_lies_on_its_edges_while_the_block_changes() {
    holds(&OnFaces {
        scene: curved_block(),
        change: |bench, n| bench.fillet(Vec3::new(MIDDLE, n[2], n[3]), ROUND),
        faces: &["Fillet 1 "],
        steps: &[&[41.0, 20.0, 27.5, 30.0], &[70.0, 35.0, 50.0, 45.0]],
    });
}

#[test]
fn what_is_taken_of_a_curved_wall_with_a_hole_lies_on_its_edges_while_the_block_changes() {
    holds(&OnFaces {
        scene: curved_block(),
        change: |_, _| (),
        faces: &[CURVED_WALL],
        steps: &[
            &[41.0, 20.0, 27.5, 30.0],
            &[40.0, 20.0, 12.0, 30.0],
            &[70.0, 35.0, 50.0, 45.0],
        ],
    });
}

/// Cuts a hole in the shape of a drop through the curved block: the loop of a spline that crosses itself, one Edge that
/// ends where it starts, with a corner.
fn drop_through(bench: &mut Bench, _: &[f64]) {
    let front = bench.plane(Vec3::ZERO, Vec3::Y).1;
    let sketch = bench.sketch_on(front);
    let at = |x: f64, z: f64| bench.solved(&sketch).frame().local(Vec3::new(x, 0.0, z)).xy();
    let points = [
        at(32.0, 21.0),
        at(27.0, 14.0),
        at(30.0, 11.0),
        at(33.0, 14.0),
        at(28.0, 21.0),
    ];
    let drop = EntitySpec::InterpolatingSpline {
        points: (0..5).map(created).collect(),
        ends: SplineEndsSpec::Open { start: None, end: None },
        nodes: None,
    };
    let mut ops: Vec<_> = points.into_iter().map(pt).collect();
    ops.push(SketchOp::AddEntity {
        geometry: drop,
        construction: false,
    });
    bench.edited(&sketch, &ops);
    let body = bench.body();
    bench.extrude(&sketch, EndCondition::ThroughAll, ToolOperation::Remove(vec![body]));
    bench.update().expect("a hole");
}

#[test]
fn what_is_taken_of_a_curved_wall_with_a_hole_with_a_corner_lies_on_its_edges_while_the_block_changes() {
    holds(&OnFaces {
        scene: curved_block(),
        change: drop_through,
        faces: &[CURVED_WALL],
        steps: &[&[41.0, 20.0, 27.5, 30.0], &[70.0, 35.0, 50.0, 45.0]],
    });
}

#[test]
fn what_is_taken_of_the_walls_all_around_a_block_lies_on_their_edges_while_the_block_changes() {
    holds(&OnFaces {
        scene: block(),
        change: |bench, n| {
            // An upright edge of the block and the ones rounded before it: each corner is there until it is rounded.
            for (x, y) in [(0.0, 0.0), (n[0], 0.0), (n[0], n[1]), (0.0, n[1])] {
                bench.fillet(Vec3::new(x, y, n[2] / 2.0), ROUND);
            }
        },
        faces: &["Extrude 1 · Side(", "Fillet "],
        steps: &[
            &[41.0, 20.0, 10.0, 0.0],
            &[90.0, 60.0, 30.0, 0.0],
            &[12.0, 9.0, 3.0, 0.0],
            &[40.0, 20.0, 80.0, 0.0],
        ],
    });
}

#[test]
fn a_circle_of_another_sketch_on_a_curved_wall_stays_a_closed_curve_wherever_a_line_ends_on_it() {
    let scene = curved_block();
    let mut model = (scene.build)(scene.start);
    let bench = &mut model.bench;
    let on_wall = |bench: &Bench| {
        let state = bench.part.current();
        let mut faces = state.world().faces().iter();
        let (_, wall) = faces
            .find(|(_, f)| f.name().to_text() == CURVED_WALL)
            .expect("the wall");
        let wall = Reference::new(state, wall.name().clone()).expect("the wall");
        Ground::Faces(
            vec![wall],
            Vec3::new(BESIDE_THE_HOLE, scene.start[2], scene.start[3] / 2.0),
        )
    };
    let ground = on_wall(bench);
    let first = bench.sketch_at(ground);
    let center = Vec2::new(0.5, 0.25);
    let made = bench.edited(&first, &[pt(center), circle(created(0), center + Vec2::X * 2.0)]);
    let taken = bench.id(&made[1][0]);
    // On every side of the circle: the piece from the point around to it runs over the start of the circle.
    for side in [Vec2::X, Vec2::Y, -Vec2::X, -Vec2::Y] {
        let ground = on_wall(bench);
        let second = bench.sketch_at(ground);
        let ops = [
            derive(K::Convert, &[taken], false),
            pt(center + side * 2.5 + Vec2::new(0.1, 0.1)),
            pt(center + side * 4.0),
            line(created(1), created(2)),
            con(C::PointOnCurve {
                point: created(1),
                curve: R::Name { name: taken },
            }),
        ];
        bench.edited(&second, &ops);
        let [drawn, regions] = [&first, &second].map(|sketch| {
            let entry = bench.part.current().sketch(sketch).expect("solved");
            entry.region_count()
        });
        assert_eq!(
            regions, drawn,
            "the regions of the circle, with a line that ends on it at {side:?}"
        );
    }
}
