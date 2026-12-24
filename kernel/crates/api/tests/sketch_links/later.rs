//! What stands on a linked sketch: features that take a region or a point of the sketch which it took from the model.
//! When a feature before the sketch changes what the model is called or how it is divided, they find their region and
//! their point again, and what they make is measured in space.

use std::collections::BTreeMap;

use pm_analysis::prelude::*;
use pm_features::prelude::*;
use pm_features::{
    EndCondition, Feature, HoleEnd, HoleFeature, HoleHead, HoleShape, HoleStart, PlaneChoice,
    STANDARD_DRILL_POINT_ANGLE, State, ToolOperation,
};
use pm_geometry::Surface;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_protocol::sketch::DerivationKindSpec;
use pm_sketch::SketchObject;

use crate::bench::{FOUND, derive, position, said};
use crate::event::EVENTS;
use crate::scene::{Model, block};

/// The height of the boss on the converted face, in mm.
const HEIGHT: f64 = 5.0;

/// How far a volume may be off, in mm³: the areas of the scenes times ten times the linear resolution.
const VOLUME: f64 = 1e-3;

/// The diameter of the hole at the corner, in mm.
const HOLE: f64 = 4.0;

/// The block at the start of its scene with a sketch on its end face that has the outline of the face.
fn with_outline() -> (Model, Name) {
    let scene = block();
    let mut model = (scene.build)(scene.start);
    let sketch = model.bench.sketch_on(model.bench.face_plane(Token::End, 0));
    let face = model.bench.face_plane(Token::End, 0);
    let PlaneChoice::On(face) = face else { panic!("a face") };
    let id = model.bench.id(face.name());
    model
        .bench
        .edited(&sketch, &[derive(DerivationKindSpec::Convert, &[id], false)]);
    (model, sketch)
}

/// The volume of the only body.
fn volume(state: &State) -> f64 {
    let body = state.world().body(state.bodies()[0]);
    body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume
}

/// The area of the faces of the model in the plane z = `height`, the top of the block, over which there is nothing.
fn area_at(state: &State, height: f64) -> f64 {
    let faces = state.world().faces();
    let there = faces.iter().filter(|(_, f)| match f.surface() {
        Surface::Plane(plane) => {
            let (origin, normal) = (plane.frame().origin(), plane.frame().z());
            (origin.z - height).abs() < FOUND && normal.cross(Vec3::Z).length() < FOUND
        }
        _ => false,
    });
    there
        .map(|(id, _)| state.world().face(id).area().expect("converges"))
        .sum()
}

/// Fails with every event after which something is wrong.
fn assert_none(wrong: &BTreeMap<&str, String>) {
    for (event, found) in wrong {
        eprintln!("{event}: {found}");
    }
    assert!(
        wrong.is_empty(),
        "wrong after {} of {} events",
        wrong.len(),
        EVENTS.len()
    );
}

#[test]
fn a_boss_on_a_converted_face_goes_on_over_the_whole_face() {
    let (mut model, sketch) = with_outline();
    let body = model.bench.body();
    let (end, operation) = (EndCondition::Blind(HEIGHT), ToolOperation::Add(vec![body]));
    model.bench.extrude(&sketch, end, operation);
    model.bench.update().expect("a boss");
    let mut wrong = BTreeMap::new();
    for event in EVENTS {
        let mut model = model.clone();
        let result = (event.run)(&mut model);
        let found = match result {
            Err(e) => Err(said(&e.error)),
            Ok(()) => {
                let (before, after) = (model.bench.input(&sketch), model.bench.part.current());
                let expected = volume(before) + HEIGHT * area_at(before, 10.0);
                match (volume(after) - expected).abs() < VOLUME {
                    true => Ok(()),
                    false => Err(format!("a volume of {} instead of {expected}", volume(after))),
                }
            }
        };
        if let Err(e) = found {
            wrong.insert(event.name, e);
        }
    }
    assert_none(&wrong);
}

#[test]
fn a_hole_at_a_corner_of_a_converted_face_stays_at_the_corner() {
    let (mut model, sketch) = with_outline();
    // The corner over (0, 20), at which the back of the block ends, whatever is cut out of it.
    let corner = Vec3::new(0.0, 20.0, 10.0);
    let solved = model.bench.solved(&sketch);
    let local = solved.frame().local(corner);
    let is_there =
        |n: &Name| matches!(solved.object(n), Ok(SketchObject::Point(_))) && position(solved, n).dist(local) < FOUND;
    let point = solved
        .points()
        .map(|(_, p)| p.name.clone())
        .find(is_there)
        .expect("a corner");
    let state = model.bench.part.current();
    let (location, body) = (Reference::new(state, point).expect("the corner"), model.bench.body());
    let name = model.bench.part.new_feature_name(Token::Hole);
    model.bench.insert(Feature::Hole(HoleFeature::new(
        name,
        vec![location],
        HoleShape {
            diameter: HOLE,
            head: HoleHead::Plain,
            tip_angle: STANDARD_DRILL_POINT_ANGLE,
        },
        HoleStart::Part,
        HoleEnd::ThroughAll,
        false,
        vec![body],
        None,
    )));
    model.bench.update().expect("a hole");
    let mut wrong = BTreeMap::new();
    for event in EVENTS {
        let mut model = model.clone();
        let result = (event.run)(&mut model);
        let before = model.bench.input(&sketch);
        let is_left = before
            .world()
            .vertices()
            .iter()
            .any(|(_, v)| v.point().dist(corner) < FOUND);
        let found = match result {
            Err(_) if !is_left => Ok(()),
            Err(e) => Err(said(&e.error)),
            Ok(()) if !is_left => Err("stands at a corner that is gone".to_string()),
            Ok(()) => {
                // A quarter of the hole lies in the block.
                let after = model.bench.part.current();
                let quarter = std::f64::consts::PI * HOLE * HOLE / 16.0 * 10.0;
                match (volume(before) - volume(after) - quarter).abs() < VOLUME {
                    true => Ok(()),
                    false => Err(format!("takes {} instead of {quarter}", volume(before) - volume(after))),
                }
            }
        };
        if let Err(e) = found {
            wrong.insert(event.name, e);
        }
    }
    assert_none(&wrong);
}
