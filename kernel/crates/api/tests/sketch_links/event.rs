//! What a user does to the block before a sketch that is linked to it: features inserted between the block and the
//! sketch, and edits of the sketch the block is made from, which split, shorten, join or remove what the sketch is
//! linked to, or change nothing but its name.

use pm_features::{EndCondition, FeatureFailure, ToolOperation};
use pm_numerics::{Vec2, Vec3};
use pm_protocol::sketch::{SketchOp, SplitPlaceSpec};
use pm_sketch::SketchPoint;

use crate::bench::{Bench, FOUND, TOP, circle, created, line, pt, rectangle};
use crate::scene::Model;

/// A change of the block as it is at the start of its scene, 40 × 20 × 10.
pub struct Event {
    pub name: &'static str,
    pub run: fn(&mut Model) -> Result<(), FeatureFailure>,
}

/// The features of the block: its sketch and its extrusion.
pub const BLOCK: usize = 2;

/// Inserts features right behind the block.
fn behind_the_block(m: &mut Model, build: impl FnOnce(&mut Bench)) -> Result<(), FeatureFailure> {
    m.bench.upstream(BLOCK, build)
}

/// Cuts a rectangle through everything above the Top plane.
fn cut(bench: &mut Bench, corner: Vec2, size: Vec2) {
    cut_up_to(bench, corner, size, EndCondition::ThroughAll);
}

/// Cuts a rectangle from the Top plane up to an end.
fn cut_up_to(bench: &mut Bench, corner: Vec2, size: Vec2, end: EndCondition) {
    let sketch = bench.sketch_on(TOP);
    bench.edited(&sketch, &rectangle(corner, size));
    let body = bench.body();
    bench.extrude(&sketch, end, ToolOperation::Remove(vec![body]));
    bench.update().expect("cuts");
}

/// Adds a block to the body.
fn boss(bench: &mut Bench, corner: Vec2, size: Vec2, height: f64) {
    let sketch = bench.sketch_on(TOP);
    bench.edited(&sketch, &rectangle(corner, size));
    let body = bench.body();
    bench.extrude(&sketch, EndCondition::Blind(height), ToolOperation::Add(vec![body]));
    bench.update().expect("adds");
}

/// Splits the `k`-th line of the sketch of the block at a place.
fn split(m: &mut Model, k: usize, at: Vec2) -> Result<(), FeatureFailure> {
    let sketch = m.bench.solved(&m.sketch);
    let line = sketch.entities().nth(k).expect("a line").1.name.clone();
    let place = SplitPlaceSpec::Nearest {
        position: [at.x, at.y, 0.0],
    };
    let entity = m.bench.n(&line);
    let sketch = m.sketch.clone();
    let split = m.bench.edit(&sketch, &[SketchOp::Split { entity, at: place }]);
    split.expect("splits");
    m.bench.update()
}

/// Draws into the sketch of the block.
fn draw(m: &mut Model, ops: &[SketchOp]) -> Result<(), FeatureFailure> {
    let sketch = m.sketch.clone();
    m.bench.edit(&sketch, ops).expect("draws");
    m.bench.update()
}

const fn at(x: f64, y: f64) -> Vec2 {
    Vec2 { x, y }
}

/// Every event of the tests.
pub const EVENTS: &[Event] = &[
    Event {
        name: "a slot splits the edges at the back",
        run: |m| behind_the_block(m, |b| cut(b, at(15.0, 15.0), at(10.0, 10.0))),
    },
    Event {
        name: "a slot off the middle splits the edges at the back",
        run: |m| behind_the_block(m, |b| cut(b, at(5.0, 15.0), at(10.0, 10.0))),
    },
    Event {
        name: "a slot splits the edges on the right",
        run: |m| behind_the_block(m, |b| cut(b, at(35.0, 5.0), at(10.0, 6.0))),
    },
    Event {
        name: "a notch splits the edge below on the right",
        run: |m| {
            let up = EndCondition::Blind(3.0);
            behind_the_block(m, |b| cut_up_to(b, at(35.0, 9.0), at(10.0, 4.0), up))
        },
    },
    Event {
        name: "two slots split the edges at the back in three",
        run: |m| {
            behind_the_block(m, |b| {
                cut(b, at(5.0, 15.0), at(10.0, 10.0));
                cut(b, at(25.0, 15.0), at(5.0, 10.0));
            })
        },
    },
    Event {
        name: "a pocket in the middle touches no edge",
        run: |m| behind_the_block(m, |b| cut(b, at(15.0, 5.0), at(10.0, 5.0))),
    },
    Event {
        name: "a corner is cut off",
        run: |m| behind_the_block(m, |b| cut(b, at(30.0, 12.0), at(20.0, 20.0))),
    },
    Event {
        name: "an edge elsewhere is rounded",
        run: |m| behind_the_block(m, |b| b.fillet(Vec3::Z * 5.0, 2.0)),
    },
    Event {
        name: "the upright edge at the corner is rounded",
        run: |m| behind_the_block(m, |b| b.fillet(Vec3::new(40.0, 20.0, 5.0), 2.0)),
    },
    Event {
        name: "the edge at the back on top is rounded",
        run: |m| behind_the_block(m, |b| b.fillet(Vec3::new(20.0, 20.0, 10.0), 2.0)),
    },
    Event {
        name: "the edge in front on top is rounded",
        run: |m| behind_the_block(m, |b| b.fillet(Vec3::new(20.0, 0.0, 10.0), 2.0)),
    },
    Event {
        name: "the block grows on to the right",
        run: |m| behind_the_block(m, |b| boss(b, at(40.0, 0.0), at(10.0, 20.0), 10.0)),
    },
    Event {
        name: "a lower block is added on the right",
        run: |m| behind_the_block(m, |b| boss(b, at(40.0, 0.0), at(10.0, 20.0), 5.0)),
    },
    Event {
        name: "a narrow block is added on the right",
        run: |m| behind_the_block(m, |b| boss(b, at(40.0, 5.0), at(10.0, 5.0), 10.0)),
    },
    Event {
        name: "a block is added at the back",
        run: |m| behind_the_block(m, |b| boss(b, at(10.0, 20.0), at(10.0, 10.0), 10.0)),
    },
    Event {
        name: "the line at the back of the sketch is split",
        run: |m| split(m, 2, at(15.0, 20.0)),
    },
    Event {
        name: "the line on the right of the sketch is split",
        run: |m| split(m, 1, at(40.0, 5.0)),
    },
    Event {
        name: "the corner of the sketch is rounded",
        run: |m| {
            let points = m.bench.solved(&m.sketch).points();
            let is_corner = |p: &SketchPoint| p.position.xy().coincides(at(40.0, 20.0), FOUND);
            let corner = points
                .map(|(_, p)| p)
                .find(|p| is_corner(p))
                .expect("a corner")
                .name
                .clone();
            let corner = m.bench.n(&corner);
            draw(m, &[SketchOp::Fillet { corner, radius: 2.0 }])
        },
    },
    Event {
        name: "a circle is drawn into the sketch, which makes a hole",
        run: |m| draw(m, &[pt(at(20.0, 10.0)), circle(created(0), at(23.0, 10.0))]),
    },
    Event {
        name: "a line is drawn across the sketch",
        run: |m| {
            draw(
                m,
                &[pt(at(15.0, -5.0)), pt(at(15.0, 25.0)), line(created(0), created(1))],
            )
        },
    },
];
