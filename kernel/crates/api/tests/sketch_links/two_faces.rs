//! What a sketch takes from two faces of the block at once, which have an edge and its corners in common.

use pm_features::{BasePlane, PlaneChoice};
use pm_naming::{Name, Token};
use pm_numerics::{Vec2, Vec3};
use pm_protocol::sketch::{ConstraintSpec as C, DerivationKindSpec, SketchRef as R};
use pm_sketch::{EntityGeometry, SketchContent};

use crate::bench::{FOUND, con, created, derive, edge, face, line, pt};
use crate::is_same;
use crate::scene::block;

#[test]
fn an_edge_that_two_converted_faces_share_is_one_line_however_often_the_part_regenerates() {
    let scene = block();
    for on_front in [true, false] {
        let mut model = (scene.build)(scene.start);
        let plane = if on_front { BasePlane::Front } else { BasePlane::Right };
        let sketch = model.bench.sketch_on(PlaneChoice::Base(plane));
        let input = model.bench.input(&sketch).clone();
        // The upright edge at (40, 0), which something uses, and both faces at it.
        let edge = model.bench.id(&edge(&input, Vec3::new(40.0, 0.0, 5.0)));
        let faces = [0, 1].map(|k| model.bench.id(&face(&input, Token::Side, k)));
        let start = pt(Vec2::new(-10.0, -10.0));
        let line = |at: u32| line(created(at), created(at + 1));
        let along = con(C::Parallel {
            line_a: created(2),
            line_b: R::Name { name: edge },
        });
        model
            .bench
            .edited(&sketch, &[start, pt(Vec2::new(-10.0, 5.0)), line(0), along]);
        model
            .bench
            .edited(&sketch, &[derive(DerivationKindSpec::Convert, &faces, false)]);
        let first = model.bench.solved(&sketch).content();
        // The line that is drawn, and the seven edges of the two faces.
        assert_eq!(first.entities.len(), 1 + 7, "{plane:?}");
        for step in scene.steps.iter().take(3).copied().chain([scene.start]) {
            model.set(step).expect("regenerates");
            let now = model.bench.solved(&sketch).content();
            let counts = |c: &SketchContent| (c.points.len(), c.entities.len());
            assert_eq!(counts(&now), counts(&first), "{plane:?} at {step:?}");
        }
        assert!(is_same(&model.bench.solved(&sketch).content(), &first), "{plane:?}");
    }
}

/// How far the outline of the two faces is moved, in mm.
const MOVED: f64 = 2.5;

#[test]
fn the_offset_of_two_faces_keeps_its_side_while_the_block_changes() {
    let scene = block();
    let mut model = (scene.build)(scene.start);
    // From here the bottom and the side at the back are seen, and every edge of them on its own.
    let (_, plane) = model.bench.plane(Vec3::Z * 30.0, Vec3::new(0.3, -0.5, 1.0));
    let sketch = model.bench.sketch_on(plane);
    let input = model.bench.input(&sketch).clone();
    let faces = [face(&input, Token::Side, 2), face(&input, Token::Start, 0)].map(|f| model.bench.id(&f));
    let offset = |distance| DerivationKindSpec::Offset { distance };
    model.bench.edited(
        &sketch,
        &[
            derive(offset(MOVED), &faces, false),
            derive(DerivationKindSpec::Convert, &faces, true),
        ],
    );
    // Per line of the offset the side of the converted line it runs on.
    let sides = |s: &SketchContent| -> Vec<(String, i32)> {
        let place = |name: &Name| s.points.iter().find(|p| p.name == *name).expect("a point").position;
        let lines = |by: &str| -> Vec<(String, Vec3, Vec3)> {
            let of = s.entities.iter().filter_map(|e| match &e.geometry {
                EntityGeometry::Line(l) => Some((e.name.to_text(), place(&l.start), place(&l.end))),
                _ => None,
            });
            of.filter_map(|(name, a, b)| Some((name.split_once(by)?.1.to_string(), a, b)))
                .collect()
        };
        let taken = lines("Convert 1 · ");
        let mut sides: Vec<(String, i32)> = lines("Offset 1 · ")
            .into_iter()
            .map(|(name, a, b)| {
                let (_, p, q) = taken.iter().find(|(n, ..)| *n == name).expect("the edge itself");
                let along = (*q - *p).normalized().expect("an edge has a length");
                let [from, to] = [a, b].map(|end| along.cross(end - *p).z);
                assert!((from - to).abs() < FOUND, "{name} runs askew: {from} and {to}");
                assert!((from.abs() - MOVED).abs() < FOUND, "{name} lies {from} away");
                (name, if from > 0.0 { 1 } else { -1 })
            })
            .collect();
        sides.sort();
        sides
    };
    let first = sides(&model.bench.solved(&sketch).content());
    assert_eq!(first.len(), 7, "the edges of the two faces: {first:?}");
    for step in 0..40 {
        let mut sizes = scene.start.to_vec();
        sizes[0] = 25.0 + 1.7 * f64::from(step);
        model.set(&sizes).expect("regenerates");
        let now = sides(&model.bench.solved(&sketch).content());
        assert_eq!(now, first, "at a width of {}", sizes[0]);
    }
}
