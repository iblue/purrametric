//! Tests of the mirror of a sketch whose sources and whose line come from the model, regenerated with a changed model:
//! the image follows what it is an image of, and a point that leaves the line it is held on is reported.

use std::sync::Arc;

use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{CONSTRAINT_RESOLUTION, Vec3};
use pm_sketch::{EntityGeometry, LineEntity, Sketch, SketchEdit, SketchError, SketchRef};

use crate::prelude::*;
use crate::tests::{Collect, convert_now, sketch_on, solved_sketch};
use crate::{BasePlane, Feature, FeatureError, Part, PlaneChoice, SketchFeature};

/// Two lines in a plane: the source from the first to the second place, and the line it is mirrored at.
type Lines = [Vec3; 4];

/// The place turned about the origin by a quarter turn, then moved by (3, −4).
fn turned(p: Vec3) -> Vec3 {
    Vec3::new(3.0 - p.y, p.x - 4.0, 0.0)
}

/// The place mirrored at the straight line through `a` and `b`.
fn mirrored(p: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let along = (b - a) * (1.0 / b.dist(a));
    p.nearest_on_line(a, along) * 2.0 - p
}

/// A part with a first sketch of two lines at `lines` and a second one, which takes both in and mirrors the first at the
/// second; with the index of the second sketch and the name of the image in it.
fn over_a_sketch(lines: Lines) -> (Part, usize, Name) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut edits: Vec<SketchEdit> = lines
        .iter()
        .map(|&position| SketchEdit::AddPoint { position })
        .collect();
    let created = |edit: usize, index: usize| SketchRef::Created { edit, index };
    for start in [0, 2] {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(start, 0),
                end: created(start + 1, 0),
            }),
            construction: false,
        });
    }
    let first = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let drawn: Vec<Name> = solved_sketch(&part, first)
        .entities()
        .map(|(_, e)| e.name.clone())
        .collect();
    let state = part.state_after(first).expect("computed");
    let taken = drawn
        .iter()
        .map(|line| {
            let reference = Reference::new(state, line.clone()).expect("the line exists");
            assert_eq!(reference.kind(), EntityKind::SketchEntity);
            reference
        })
        .collect();
    let taken = convert_now(&part, first, taken);
    // The derivation creates itself, then its entities in the order of their sources.
    let mirror = SketchEdit::Mirror {
        entities: vec![created(0, 1)],
        line: created(0, 2),
    };
    let second = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &[taken, mirror]);
    let sketch = solved_sketch(&part, second);
    let image = sketch
        .entities()
        .find(|(_, e)| e.derivation.is_none())
        .map(|(_, e)| e.name.clone())
        .expect("the image is of the sketch");
    (part, second, image)
}

/// Moves the points of the first sketch to `lines` and regenerates everything; the error of the first feature that
/// fails.
fn move_model(part: &mut Part, lines: Lines) -> Result<(), FeatureError> {
    let mut sketch = solved_sketch(part, 0);
    let points: Vec<Name> = sketch.points().skip(1).map(|(_, p)| p.name.clone()).collect();
    for (point, place) in points.iter().zip(lines) {
        sketch = sketch.drag(point, place).expect("a free point is dragged");
    }
    let name = part.features()[0].name().clone();
    let feature = SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, sketch);
    part.replace(0, Feature::Sketch(feature));
    part.regenerate(0).map_err(|failure| failure.error)
}

/// Checks that the image runs between the mirrored ends of the source at `lines`.
fn check(part: &Part, sketch: usize, image: &Name, lines: Lines) {
    let sketch: Sketch = solved_sketch(part, sketch);
    let (_, entity) = sketch
        .entities()
        .find(|(_, e)| e.name == *image)
        .expect("the image keeps its name");
    let EntityGeometry::Line(ends) = &entity.geometry else {
        panic!("the image of a line is a line");
    };
    let [from, to, a, b] = lines;
    for (point, source) in [(ends.start, from), (ends.end, to)] {
        let (at, expected) = (sketch.point(point).position, mirrored(source, a, b));
        assert!(at.dist(expected) < CONSTRAINT_RESOLUTION, "{at:?} against {expected:?}");
    }
}

#[test]
fn the_image_of_a_line_of_the_model_at_a_line_of_the_model_follows_both() {
    let lines = [(10.0, 2.0), (18.0, 9.0), (0.0, -5.0), (0.0, 40.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let (mut part, sketch, image) = over_a_sketch(lines);
    check(&part, sketch, &image, lines);
    // Both moved, moved apart (the source, then the line), and both turned.
    let shift = Vec3::new(6.0, -3.0, 0.0);
    let [from, to, a, b] = lines;
    for moved in [
        lines.map(|p| p + shift),
        [from + shift, to, a, b],
        [from, to, a - shift, b + shift],
        lines.map(turned),
    ] {
        move_model(&mut part, moved).expect("the sketch follows");
        check(&part, sketch, &image, moved);
    }
}

#[test]
fn a_point_of_the_model_on_the_line_stays_shared_until_the_model_takes_it_off() {
    let lines = [(0.0, 10.0), (18.0, 9.0), (0.0, -5.0), (0.0, 40.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let (mut part, sketch, image) = over_a_sketch(lines);
    // The image starts on the point the sketch took from the model, not on one of its own.
    let drawn = solved_sketch(&part, sketch);
    let (_, entity) = drawn.entities().find(|(_, e)| e.name == image).expect("the image");
    let start = entity.geometry.points()[0];
    assert!(drawn.point(start).derivation.is_some());
    move_model(&mut part, lines.map(turned)).expect("both turned, the point stays on the line");
    check(&part, sketch, &image, lines.map(turned));
    // Moved apart, the point is no image of itself any more: the relation that holds it on the line is in conflict.
    let mut apart = lines;
    apart[0] = Vec3::new(4.0, 10.0, 0.0);
    match move_model(&mut part, apart) {
        Err(FeatureError::Sketch(SketchError::Overconstrained(relations))) => assert_eq!(relations.len(), 1),
        other => panic!("the sketch reports the relation, got {other:?}"),
    }
    // Back on the line the sketch is whole again.
    move_model(&mut part, lines).expect("the point lies on the line again");
    check(&part, sketch, &image, lines);
}
