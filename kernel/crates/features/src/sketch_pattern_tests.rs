//! Tests of what stands on the instances of a pattern of a sketch: the features after it stay on their instances when
//! the number changes, an instance is skipped and comes back, or the seed is edited, and a chain that closes is one
//! body.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometry::{CurveEval, Surface};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, sin_cos};
use pm_sketch::{
    CircleEntity, Constraint, EntityGeometry, LineEntity, LinearStep, PatternAxis, PatternDirection, PatternSpec,
    Sketch, SketchEdit, SketchRef, Spacing, StepSpec, ValueConstraint,
};

use crate::hole_tests::{located, plain};
use crate::prelude::*;
use crate::tests::{Collect, created, extrude, failure, rectangle, region_reference, sketch_feature, solved_sketch};
use crate::{
    BasePlane, Feature, FeatureError, FilletFeature, FilletSet, HoleEnd, HoleFeature, HoleShape, HoleStart, Part,
    PlaneChoice, SketchFeature,
};

/// The height of the plate.
const HEIGHT: f64 = 5.0;

/// A row of `count` instances every 20 mm, with a new step or the one there is.
fn row(new: bool, count: u32) -> PatternSpec<SketchRef, SketchRef> {
    PatternSpec::Linear {
        first: PatternDirection {
            step: if new {
                StepSpec::New(LinearStep {
                    along: None,
                    reverse: false,
                    distance: 20.0,
                })
            } else {
                StepSpec::Kept
            },
            spacing: Spacing::Step,
            count,
        },
        second: None,
    }
}

/// A plate of 200 × 20 with a row of five holes of radius 3 from (10, 10) on, extruded, the upper rim of the third hole
/// rounded, and a wider hole of a feature at the centre of the fourth: the part and the name of the first circle.
fn drilled_plate() -> (Part, Name) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut edits = rectangle(0.0, 0.0, 200.0, 20.0);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(10.0, 10.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Circle(CircleEntity {
            center: created(15),
            radius: 3.0,
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddConstraint {
        constraint: Constraint::Value(ValueConstraint::Radius {
            circle: created(16),
            value: 3.0,
        }),
    });
    edits.push(SketchEdit::AddPattern {
        seeds: vec![created(16)],
        layout: row(true, 5),
        expressions: Default::default(),
        skipped: Vec::new(),
    });
    let (feature, sketch, names) = sketch_feature(&mut part, &edits);
    part.insert(feature);
    part.regenerate(0).expect("the sketch regenerates");
    let plate = part
        .state_after(0)
        .expect("computed")
        .sketches()
        .last()
        .expect("the sketch")
        .regions
        .iter()
        .position(|r| r.loops.len() == 1 + 5)
        .expect("the plate with its holes");
    let region = region_reference(&part, 0, plate);
    let name = part.new_feature_name(Token::Extrude);
    part.insert(extrude(name, vec![region], HEIGHT));
    part.regenerate(1).expect("the extrusion regenerates");
    let rim = rim_at(&part, 1, 50.0);
    let fillet = FilletSet {
        targets: vec![rim],
        size: 1.0,
        controls: Vec::new(),
    };
    let name = part.new_feature_name(Token::Fillet);
    part.insert(Feature::Fillet(FilletFeature::new(name, vec![fillet], true)));
    part.regenerate(2).expect("the fillet regenerates");
    let fourth = sketch
        .points()
        .find(|(_, p)| p.instance.is_some_and(|i| i.steps.index() == (4, 1)))
        .map(|(_, p)| p.name.clone())
        .expect("the centre of the fourth");
    let location = located(&part, 0, &[fourth]);
    let state = part.state_after(2).expect("computed");
    let body = Reference::new(state, state.world().body(state.bodies()[0]).name().clone()).expect("the plate");
    let name = part.new_feature_name(Token::Hole);
    // The plate lies on the side of the sketch its normal points to.
    let hole = HoleFeature::new(
        name,
        location,
        HoleShape {
            diameter: 8.0,
            ..plain()
        },
        HoleStart::Part,
        HoleEnd::ThroughAll,
        true,
        vec![body],
        None,
    );
    part.insert(Feature::Hole(hole));
    part.regenerate(3).expect("the hole regenerates");
    (part, names[16][0].clone())
}

/// The upper rim of the hole about (`x`, 10) of the state after `at`.
fn rim_at(part: &Part, at: usize, x: f64) -> Reference {
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let above =
        |p: Vec3| (p.z - HEIGHT).abs() < LINEAR_RESOLUTION && (p.dist(Vec3::new(x, 10.0, HEIGHT)) - 3.0).abs() < 1e-6;
    let edge = world
        .edges()
        .iter()
        .find(|(_, e)| {
            let (t0, t1) = (e.t0(), e.t1());
            [0.0, 0.3, 0.7]
                .iter()
                .all(|f| above(e.curve().eval(t0 + (t1 - t0) * f)))
        })
        .and_then(|(_, e)| e.name().cloned())
        .expect("the rim");
    Reference::new(state, edge).expect("the edge exists")
}

/// The x of every torus and of every cylinder of a radius other than 3 of the newest state: where the round and the
/// hole of the features lie.
fn features_at(part: &Part) -> (Vec<f64>, Vec<f64>) {
    let state = part.state_after(3).expect("computed");
    let (mut rounds, mut holes) = (Vec::new(), Vec::new());
    for (_, face) in state.world().faces().iter() {
        match face.surface() {
            Surface::Torus(t) => rounds.push(t.frame().origin().x),
            Surface::Cylinder(c) if (c.radius() - 3.0).abs() > 0.1 => holes.push(c.frame().origin().x),
            _ => {}
        }
    }
    for places in [&mut rounds, &mut holes] {
        places.sort_by(f64::total_cmp);
        places.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    }
    (rounds, holes)
}

/// Puts the sketch with one more edit into the part and regenerates it.
fn edit(part: &mut Part, edit: SketchEdit) -> Result<(), (usize, FeatureError)> {
    let sketch: Sketch = solved_sketch(part, 0);
    let (sketch, _) = sketch.edit(&[edit]).expect("the sketch solves");
    let name = part.features()[0].name().clone();
    let feature = SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, sketch);
    part.replace(0, Feature::Sketch(feature));
    part.regenerate(0).map_err(|f| (f.feature, f.error))
}

/// The edit that gives the pattern another number and skips instances.
fn change(part: &Part, seed: &Name, count: u32, skipped: &[u32]) -> SketchEdit {
    let sketch = solved_sketch(part, 0);
    let (_, pattern) = sketch.patterns().next().expect("the pattern");
    SketchEdit::SetPattern {
        pattern: SketchRef::Name(pattern.name.clone()),
        seeds: vec![SketchRef::Name(seed.clone())],
        layout: row(false, count),
        expressions: Default::default(),
        skipped: skipped.iter().map(|&k| (k, 1)).collect(),
    }
}

#[test]
fn later_features_stay_on_their_instances() {
    let (mut part, seed) = drilled_plate();
    let near = |places: &[f64], expected: f64| matches!(places, [x] if (x - expected).abs() < 1e-6);
    let check = |part: &Part, what: &str| {
        let (rounds, holes) = features_at(part);
        assert!(near(&rounds, 50.0), "{what}: the round of the third at {rounds:?}");
        assert!(near(&holes, 70.0), "{what}: the hole at the fourth at {holes:?}");
        assert_eq!(part.state_after(3).expect("computed").bodies().len(), 1);
    };
    check(&part, "as built");
    for (what, count, skipped) in [
        ("eight", 8, vec![]),
        ("four", 4, vec![]),
        ("the second skipped", 4, vec![2]),
        ("six without the second and the fifth", 6, vec![2, 5]),
        ("the second back", 5, vec![]),
    ] {
        let next = change(&part, &seed, count, &skipped);
        edit(&mut part, next).unwrap_or_else(|(at, e)| panic!("{what}: feature {at}: {e:?}"));
        check(&part, what);
    }
    // What stands on an instance that is skipped fails, and is whole again when the instance comes back.
    let without = change(&part, &seed, 5, &[3]);
    let (at, _) = edit(&mut part, without).expect_err("the round has lost its edge");
    assert_eq!(at, 2);
    let back = change(&part, &seed, 5, &[]);
    edit(&mut part, back).expect("the edge is there again");
    check(&part, "the third back");
}

#[test]
fn an_edited_seed_reaches_what_is_built_on_every_instance() {
    let (mut part, seed) = drilled_plate();
    let volume = |part: &Part| {
        let state = part.state_after(1).expect("computed");
        let body = state.world().body(state.bodies()[0]);
        body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume
    };
    let plate = |r: f64| HEIGHT * (200.0 * 20.0 - 5.0 * PI * r * r);
    assert!((volume(&part) - plate(3.0)).abs() < 1e-6);
    let sketch = solved_sketch(&part, 0);
    let radius = sketch
        .constraints()
        .find(|(_, c)| matches!(c.constraint, Constraint::Value(ValueConstraint::Radius { .. })))
        .map(|(_, c)| c.name.clone())
        .expect("the radius");
    let wider = SketchEdit::SetValue {
        constraint: SketchRef::Name(radius),
        value: 3.5,
    };
    edit(&mut part, wider).expect("regenerates");
    assert!((volume(&part) - plate(3.5)).abs() < 1e-6);
    let (rounds, _) = features_at(&part);
    assert_eq!(rounds.len(), 1, "the round is on the wider third");
    // Without the seed there is no hole, and the round fails.
    let gone = SketchEdit::RemoveEntity {
        entity: SketchRef::Name(seed),
    };
    let (at, _) = edit(&mut part, gone).expect_err("the edge is gone");
    assert_eq!(at, 2);
    assert!((volume(&part) - HEIGHT * 4000.0).abs() < 1e-6);
    assert_eq!(failure(&mut part, 2).0, 2);
}

#[test]
fn a_ring_of_teeth_that_run_on_is_one_region_and_one_body() {
    let teeth = 12_u32;
    let step = TAU / f64::from(teeth);
    let polar = |r: f64, a: f64| {
        let (y, x) = sin_cos(a);
        Vec3::new(r * x, r * y, 0.0)
    };
    // Up the flank, along the top, down the flank and along the root to where the next tooth starts.
    let places = [
        polar(20.0, 0.0),
        polar(25.0, 0.2 * step),
        polar(25.0, 0.5 * step),
        polar(20.0, 0.7 * step),
        polar(20.0, step),
    ];
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut edits: Vec<SketchEdit> = places.map(|position| SketchEdit::AddPoint { position }).to_vec();
    edits.extend((0..4).map(|k| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(k),
            end: created(k + 1),
        }),
        construction: false,
    }));
    let origin = |sketch: &Name| SketchRef::Name(Sketch::origin_name(sketch));
    let name = part.new_feature_name(Token::Sketch);
    edits.push(SketchEdit::AddPattern {
        seeds: (5..9).map(created).collect(),
        layout: PatternSpec::Circular {
            axis: PatternAxis::Center(origin(&name)),
            count: teeth,
            turn: None,
        },
        expressions: Default::default(),
        skipped: Vec::new(),
    });
    let (sketch, names) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(&edits)
        .expect("the sketch solves");
    // The end of the root is where the first flank starts in the next instance.
    let next = Sketch::instance_name(&names[9][0], &names[0][0], (2, 1));
    let (sketch, _) = sketch
        .edit(&[SketchEdit::MergePoints {
            keep: SketchRef::Name(next),
            remove: SketchRef::Name(names[4][0].clone()),
        }])
        .expect("the chain runs on");
    let feature = SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, sketch);
    part.insert(Feature::Sketch(feature));
    part.regenerate(0).expect("the sketch regenerates");
    let state = part.state_after(0).expect("computed");
    let regions = state.sketches().last().expect("the sketch").regions.len();
    assert_eq!(regions, 1);
    let region = region_reference(&part, 0, 0);
    let name = part.new_feature_name(Token::Extrude);
    part.insert(extrude(name, vec![region], HEIGHT));
    part.regenerate(1).expect("the extrusion regenerates");
    let state = part.state_after(1).expect("computed");
    assert_eq!(state.bodies().len(), 1);
    assert_eq!(state.world().faces().iter().count(), 4 * teeth as usize + 2);
    // The area of the polygon about the centre, by its triangles.
    let area: f64 = places.windows(2).map(|w| 0.5 * w[0].cross(w[1]).z).sum::<f64>() * f64::from(teeth);
    let volume = state
        .world()
        .body(state.bodies()[0])
        .mass_properties(LINEAR_RESOLUTION)
        .expect("converges")
        .volume;
    assert!((volume - HEIGHT * area).abs() < 1e-6);
}
