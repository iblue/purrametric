//! What becomes of a linked sketch in a feature that moves, copies or links it: in their own coordinates the results
//! have the points of their source. A moved sketch and a linked copy go on with the model, a copy stays as it was made
//! and outlives its source.

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_features::{
    BasePlane, Feature, MotionAxes, PlaneChoice, SketchMotion, SketchResult, TransformPlacement,
    TransformSketchFeature, copy_of,
};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::Vec3;
use pm_sketch::{Sketch, SketchContent, SketchSpace};

use crate::bench::said;
use crate::scene::{Scene, block};
use crate::{CAME_BACK, Linked, is_played, linked, links, report};

/// Where the results are moved to, in mm.
const SHIFT: Vec3 = Vec3 {
    x: 5.0,
    y: -7.0,
    z: 11.0,
};

/// What a feature makes of the sketch.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Making {
    Move,
    Copy,
    Link,
}

/// Inserts the feature at the end of the part and regenerates it.
fn transformed(linked: &mut Linked, making: Making) -> Result<Name, String> {
    let bench = &mut linked.model.bench;
    let name = bench.part.new_feature_name(Token::TransformSketch);
    let entry = bench.part.current().sketch(&linked.sketch).expect("the source");
    let space = entry.sketch.space();
    let result = match making {
        Making::Move => SketchResult::Move,
        Making::Copy => SketchResult::Copy(Arc::new(copy_of(entry, &name).map_err(|e| format!("no copy: {e:?}"))?)),
        Making::Link => SketchResult::Link,
    };
    // A copy lies in a place of its own, so that it needs nothing of its source.
    let placement = match (making, space) {
        (Making::Move | Making::Link, _) => TransformPlacement::Source,
        (Making::Copy, SketchSpace::Planar) => TransformPlacement::Plane {
            choice: PlaneChoice::Base(BasePlane::Right),
            flip: false,
        },
        (Making::Copy, SketchSpace::Spatial) => TransformPlacement::Space,
    };
    let motion = SketchMotion {
        shift: SHIFT,
        ..SketchMotion::NEUTRAL
    };
    let source = Reference::restore(EntityKind::Sketch, linked.sketch.clone());
    let axes = MotionAxes::World;
    let feature = TransformSketchFeature::new(name.clone(), source, result, placement, None, axes, motion);
    bench.insert(Feature::TransformSketch(feature));
    let regenerated = bench.update();
    regenerated.map_err(|e| format!("does not regenerate: {}", said(&e.error)))?;
    Ok(name)
}

/// Whether two sketches have their points at the same places of their own coordinates, whatever they are called.
fn is_alike(a: &SketchContent, b: &SketchContent) -> bool {
    let pairs = || a.points.iter().zip(&b.points);
    let is_there = pairs().all(|(p, q)| p.position.dist(q.position) < CAME_BACK);
    let counts = |c: &SketchContent| (c.points.len(), c.entities.len(), c.constraints.len());
    is_there && counts(a) == counts(b)
}

/// Takes a part with a transformed sketch through the first steps of its scene; what goes wrong.
fn goes_on(scene: &Scene, linked: &mut Linked, making: Making) -> Result<(), String> {
    let made = transformed(linked, making)?;
    let source = linked.sketch.clone();
    let result = |linked: &Linked| -> Sketch {
        let state = linked.model.bench.part.current();
        let name = if making == Making::Move { &source } else { &made };
        state.sketch(name).expect("the result").sketch.clone()
    };
    let first = linked.model.bench.solved(&source).content();
    let is_right = |linked: &Linked, at: &str| {
        let solved = linked.model.bench.solved(&source);
        let (is, now) = (result(linked), solved.content());
        let want = if making == Making::Copy { &first } else { &now };
        if !is_alike(&is.content(), want) {
            return Err(format!("{at}: its points lie elsewhere"));
        }
        // The copy starts in a place of its own.
        let from = match (making, solved.space()) {
            (Making::Move | Making::Link, _) | (_, SketchSpace::Spatial) => solved.frame().origin(),
            (Making::Copy, SketchSpace::Planar) => Vec3::ZERO,
        };
        match is.frame().origin().dist(from + SHIFT) < CAME_BACK {
            true => Ok(()),
            false => Err(format!("{at}: it lies at {:?}", is.frame().origin())),
        }
    };
    is_right(linked, "made")?;
    for step in scene.steps[..STEPS].iter().copied().chain([scene.start]) {
        let set = linked.model.set(step);
        set.map_err(|e| format!("at {step:?}: {}", said(&e.error)))?;
        is_right(linked, &format!("at {step:?}"))?;
    }
    let mut again = Linked {
        model: linked.model.clone(),
        ..linked.clone()
    };
    again.model.bench = linked.model.bench.reopened();
    let regenerated = again.model.bench.update();
    regenerated.map_err(|e| format!("reopened: {}", said(&e.error)))?;
    is_right(&again, "reopened")?;
    if making == Making::Copy {
        let at = linked.model.bench.at(&source);
        linked.model.bench.part.remove(at);
        let regenerated = linked.model.bench.update();
        regenerated.map_err(|e| format!("without its source: {}", said(&e.error)))?;
        if !is_alike(&result(linked).content(), &first) {
            return Err("without its source: its points lie elsewhere".to_string());
        }
    }
    Ok(())
}

/// How many steps of the scene follow: those in which the block keeps its planes.
const STEPS: usize = 3;

/// Of how many links one is tried every time.
const SHARE: usize = 5;

/// Transforms the sketch of the links to the block.
fn every_result_goes_on(making: Making) {
    let scene = block();
    let (mut count, mut wrong) = (0, BTreeMap::<String, Vec<String>>::new());
    for place in &scene.places {
        for source in &scene.sources {
            for link in links(place) {
                count += 1;
                if !is_played(count, SHARE) {
                    continue;
                }
                let Some(Ok(mut linked)) = linked(&scene, place, source, link) else {
                    continue;
                };
                if let Err(found) = goes_on(&scene, &mut linked, making) {
                    let of = wrong.entry(source.name.to_string()).or_default();
                    of.push(format!("{} | {}: {found}", place.name, link.name));
                }
            }
        }
    }
    report(count, &wrong);
}

#[test]
fn a_linked_sketch_that_is_moved_goes_on_with_the_model() {
    every_result_goes_on(Making::Move);
}

#[test]
fn a_linked_copy_of_a_linked_sketch_goes_on_with_the_model() {
    every_result_goes_on(Making::Link);
}

#[test]
fn a_copy_of_a_linked_sketch_stays_as_it_was_made() {
    every_result_goes_on(Making::Copy);
}
