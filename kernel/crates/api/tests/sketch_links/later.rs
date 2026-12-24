//! What stands on a linked sketch: features that take a region or a point of the sketch which it took from the model.
//! When a feature before the sketch changes what the model is called or how it is divided, they find their region and
//! their point again, and what they make is measured in space.

use std::collections::BTreeMap;

use pm_analysis::prelude::*;
use pm_features::prelude::*;
use pm_features::{
    BasePlane, EndCondition, ExtrudeExtent, Feature, HoleEnd, HoleFeature, HoleHead, HoleShape, HoleStart, PlaneChoice,
    STANDARD_DRILL_POINT_ANGLE, State, ToolOperation,
};
use pm_geometry::Surface;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
use pm_protocol::sketch::{ConstraintSpec as C, DerivationKindSpec, SketchRef as R};
use pm_sketch::{Region, SketchContent, SketchObject};

use crate::bench::{FOUND, con, created, derive, edge, face, line, position, pt, said};
use crate::event::EVENTS;
use crate::is_same;
use crate::link::repeat_along;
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

/// The distance between two instances of the outline, in mm: more than the block is ever long.
const APART: f64 = 80.0;

/// The middle of the third instance of the outline of the block.
const IN_THE_THIRD: Vec3 = Vec3 {
    x: 2.0 * APART + 20.0,
    y: 10.0,
    z: 10.0,
};

#[test]
fn a_boss_on_an_instance_of_a_converted_outline_stands_as_long_as_the_outline_is_closed() {
    let (mut model, sketch) = with_outline();
    let solved = model.bench.solved(&sketch);
    let frame = *solved.frame();
    let outline: Vec<Name> = solved.entities().map(|(_, e)| e.name.clone()).collect();
    let seeds: Vec<_> = outline.iter().map(|n| model.bench.n(n)).collect();
    model.bench.edited(&sketch, &[repeat_along(seeds, None, APART)]);
    model.bench.update().expect("three instances more");
    let within = frame.local(IN_THE_THIRD);
    let is_third = |r: &Region| r.contains_point(within) == Some(true);
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(HEIGHT));
    model
        .bench
        .extrude_some(&sketch, is_third, extent, ToolOperation::NewBody);
    model.bench.update().expect("a boss");
    let (mut renamed, mut wrong) = (0, BTreeMap::new());
    for event in EVENTS {
        let mut model = model.clone();
        let result = (event.run)(&mut model);
        let bench = &model.bench;
        // An edge the event takes away is lost to the pattern, and one it adds is not repeated.
        let entry = bench
            .part
            .state_after(bench.at(&sketch))
            .and_then(|s| s.sketch(&sketch));
        let is_closed = entry.is_some_and(|entry| entry.regions.iter().any(is_third));
        let found = match result {
            Err(_) if !is_closed => Ok(()),
            Err(e) => Err(said(&e.error)),
            Ok(()) if !is_closed => Err("stands on an outline that is open".to_string()),
            Ok(()) => {
                let known = |n: &Name| bench.solved(&sketch).object(n).is_ok();
                renamed += usize::from(!outline.iter().any(known));
                let state = bench.part.current();
                let bodies = state.bodies().iter().map(|&b| state.world().body(b));
                let boss = bodies
                    .map(|b| b.mass_properties(LINEAR_RESOLUTION).expect("converges"))
                    .find(|m| m.centroid.x > APART)
                    .expect("the boss");
                let expected = HEIGHT * 40.0 * 20.0;
                match (boss.volume - expected).abs() < VOLUME && (boss.centroid.x - IN_THE_THIRD.x).abs() < FOUND {
                    true => Ok(()),
                    false => Err(format!("{boss:?} instead of a volume of {expected}")),
                }
            }
        };
        if let Err(e) = found {
            wrong.insert(event.name, e);
        }
    }
    assert_none(&wrong);
    assert!(
        renamed >= 3,
        "the edges change their names under the boss, not {renamed} times"
    );
}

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
