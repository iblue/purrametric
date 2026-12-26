//! Tests of the patterns: where the instances of every kind of entity lie, what they are called, what follows what,
//! what an edit of a seed or of an instance does, and what is refused.

use std::collections::BTreeSet;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, FRAC_PI_6, PI, TAU};

use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_geometry::{CubicEnds, CurveEval};
use pm_naming::Name;
use pm_numerics::{CONSTRAINT_RESOLUTION, LINEAR_RESOLUTION, Motion2, Vec2, Vec3, sin_cos, sqrt};

use crate::chamfer::ChamferSize;
use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::count_tests::recounted;
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{
    ArcEntity, ConicEntity, ControlPointSplineEntity, EntityGeometry, InterpolatingSplineEntity, LineEntity,
};
use crate::error::SketchError;
use crate::id::{EntityId, PatternId, SketchPointId};
use crate::pattern::{
    AngularStep, LinearStep, MAX_PATTERN_INSTANCES, PatternAngle, PatternAxis, PatternDirection, PatternLayout,
    PatternSpec, SketchPattern, Spacing, StepSpec, Steps,
};
use crate::sketch::Sketch;
use crate::system::System;
use crate::test_support::{
    Mantle, Nowhere, SOLVED, arc, assert_rows_match_quotients, circle, condition, constrain, created, dimension, empty,
    entities, entity, fix, ground, line, named, of_every_kind, point, projected, sketch_name, with_model,
};

/// A direction with a new step.
fn direction(distance: f64, count: u32) -> PatternDirection<SketchRef> {
    PatternDirection {
        step: StepSpec::New(LinearStep {
            along: None,
            reverse: false,
            distance,
        }),
        spacing: Spacing::Step,
        count,
    }
}

/// A row to the right.
pub(crate) fn row(distance: f64, count: u32) -> PatternSpec<SketchRef, SketchRef> {
    PatternSpec::Linear {
        first: direction(distance, count),
        second: None,
    }
}

/// A row to the right that keeps the step it has.
pub(crate) fn kept_row(count: u32) -> PatternSpec<SketchRef, SketchRef> {
    PatternSpec::Linear {
        first: PatternDirection {
            step: StepSpec::Kept,
            spacing: Spacing::Step,
            count,
        },
        second: None,
    }
}

/// So many instances about `center`: a full turn, or one every `angle`.
pub(crate) fn about(
    s: &Sketch,
    center: SketchPointId,
    count: u32,
    angle: Option<f64>,
) -> PatternSpec<SketchRef, SketchRef> {
    PatternSpec::Circular {
        axis: PatternAxis::Center(named(&s.point(center).name)),
        count,
        turn: angle.map(|angle| PatternAngle {
            step: StepSpec::New(AngularStep { reverse: false, angle }),
            spacing: Spacing::Step,
        }),
    }
}

/// The edit that repeats `seeds`.
pub(crate) fn add(s: &Sketch, seeds: &[EntityId], layout: PatternSpec<SketchRef, SketchRef>) -> SketchEdit {
    SketchEdit::AddPattern {
        seeds: refs(s, seeds),
        layout,
        expressions: Default::default(),
        skipped: Vec::new(),
    }
}

/// The entities by name.
fn refs(s: &Sketch, entities: &[EntityId]) -> Vec<SketchRef> {
    entities.iter().map(|&e| named(&s.entity(e).name)).collect()
}

/// The sketch with one edit more.
pub(crate) fn edited(s: &Sketch, edit: SketchEdit) -> Sketch {
    s.edit(&[edit]).expect("the edit applies").0
}

/// The sketch solved, then with a pattern of `seeds`, and the pattern.
pub(crate) fn repeated(
    s: &Sketch,
    seeds: &[EntityId],
    layout: PatternSpec<SketchRef, SketchRef>,
) -> (Sketch, PatternId) {
    let (s, _) = s.edit(&[]).expect("the sketch solves");
    let after = edited(&s, add(&s, seeds, layout));
    let (id, _) = after.patterns().last().expect("the pattern");
    (after, id)
}

/// The edit that changes the only pattern of `s`: the same seeds with another layout and other skipped instances.
pub(crate) fn change(s: &Sketch, layout: PatternSpec<SketchRef, SketchRef>, skipped: &[(u32, u32)]) -> SketchEdit {
    let (_, pattern) = s.patterns().next().expect("a pattern");
    SketchEdit::SetPattern {
        pattern: named(&pattern.name),
        seeds: refs(s, &pattern.seeds),
        layout,
        expressions: Default::default(),
        skipped: skipped.to_vec(),
    }
}

/// The entity that repeats `seed` in the instance `index` of the only pattern.
pub(crate) fn instance(s: &Sketch, seed: EntityId, index: (u32, u32)) -> Option<EntityId> {
    let steps = Steps::to(index);
    s.entities()
        .find(|(_, e)| e.instance.is_some_and(|i| i.of == seed && i.steps == steps))
        .map(|(id, _)| id)
}

/// The name of every instance entity, sorted.
pub(crate) fn instances(s: &Sketch) -> Vec<Name> {
    let mut names: Vec<Name> = s
        .entities()
        .filter(|(_, e)| e.instance.is_some())
        .map(|(_, e)| e.name.clone())
        .collect();
    names.sort();
    names
}

fn at(s: &Sketch, p: SketchPointId) -> Vec2 {
    s.point(p).position.xy()
}

/// Whether the two directions lie on one straight line, within the constraint resolution at ten times their length.
fn parallel(a: Vec2, b: Vec2) -> bool {
    let unit = |v: Vec2| v.normalized().expect("a direction");
    unit(a).is_parallel_within(unit(b), 10.0, CONSTRAINT_RESOLUTION)
}

fn freedom(s: &Sketch) -> usize {
    s.analysis().degrees_of_freedom
}

/// Checks that the entity `copy` is `seed` moved by `motion`, at places along both.
fn assert_moved(s: &Sketch, seed: EntityId, copy: EntityId, motion: &Motion2) {
    let (a, b) = (s.entity(seed), s.entity(copy));
    assert_eq!(a.geometry.token(), b.geometry.token());
    assert_eq!(a.construction, b.construction);
    let name = &b.name;
    for (p, q) in a.geometry.points().into_iter().zip(b.geometry.points()) {
        let (p, q) = (motion.apply(at(s, p)), at(s, q));
        assert!(p.coincides(q, CONSTRAINT_RESOLUTION), "{name:?}: {p:?} against {q:?}");
    }
    let curve = |e| s.entity_curve(e).expect("a curve that is not degenerate");
    // A circle is the same one from any of its points on.
    let round = matches!(a.geometry, EntityGeometry::Circle(_));
    if let (Some(a), Some(b), false) = (curve(seed), curve(copy), round) {
        for k in 0..=20 {
            let of = |t0: f64, t1: f64| t0 + (t1 - t0) * f64::from(k) / 20.0;
            let (p, q) = (a.curve.eval(of(a.t0, a.t1)).xy(), b.curve.eval(of(b.t0, b.t1)).xy());
            assert!(
                motion.apply(p).coincides(q, 2.0 * CONSTRAINT_RESOLUTION),
                "{name:?} at {k}"
            );
        }
    }
}

/// A line from (0, 0) to (6, 3) as a seed away from everything, its ends free.
fn slanted(s: &mut Sketch) -> (EntityId, [SketchPointId; 2]) {
    let ends = [point(s, 1.0, 1.0), point(s, 6.0, 3.0)];
    (line(s, ends[0], ends[1]), ends)
}

#[test]
fn every_kind_is_repeated_along_a_row_a_grid_about_a_point_and_once_around() {
    let mut s = empty();
    let kinds = of_every_kind(&mut s);
    let center = point(&mut s, -20.0, -10.0);
    let seeds: Vec<EntityId> = kinds.iter().map(|&(_, e)| e).collect();
    let grid = PatternSpec::Linear {
        first: direction(100.0, 3),
        second: Some(direction(120.0, 2)),
    };
    let c = at(&s, center);
    let shift = |i: u32, j: u32| Motion2::translation(Vec2::new(100.0 * f64::from(i), 120.0 * f64::from(j)));
    let turn = |angle: f64| move |i: u32, _: u32| Motion2::rotation_about(c, angle * f64::from(i));
    type Motions = Box<dyn Fn(u32, u32) -> Motion2>;
    let layouts: Vec<(PatternSpec<SketchRef, SketchRef>, Motions)> = vec![
        (row(100.0, 3), Box::new(shift)),
        (grid, Box::new(shift)),
        (about(&s, center, 4, Some(0.3)), Box::new(turn(0.3))),
        (about(&s, center, 5, None), Box::new(turn(TAU / 5.0))),
    ];
    for (layout, motion) in layouts {
        let (after, id) = repeated(&s, &seeds, layout.clone());
        let pattern = after.pattern(id);
        let places: Vec<Steps> = pattern.places().collect();
        // The conic brings its two legs.
        assert_eq!(pattern.seeds.len(), seeds.len() + 2);
        assert_eq!(
            instances(&after).len(),
            places.len() * pattern.seeds.len(),
            "{layout:?}"
        );
        for steps in places {
            for &(kind, seed) in &kinds {
                let copy = instance(&after, seed, steps.index()).unwrap_or_else(|| panic!("a {kind} at {steps:?}"));
                assert_moved(&after, seed, copy, &motion(steps.first, steps.second));
            }
        }
        // The seeds are where they were, and only the step is new to move.
        for &seed in &seeds {
            assert_moved(&after, seed, seed, &Motion2::IDENTITY);
        }
        let before = s.edit(&[]).expect("solves").0;
        assert_eq!(
            freedom(&after),
            freedom(&before),
            "the steps are held by their dimensions"
        );
        // Moved, the seed takes its instances along.
        let first = after.entity(seeds[1]).geometry.line().start;
        let dragged = after
            .drag(
                &after.point(first).name,
                after.point(first).position + Vec3::new(2.0, 1.0, 0.0),
            )
            .expect("drags");
        let copy = instance(&dragged, seeds[1], (2, 1)).expect("the line");
        assert!(at(&dragged, first).coincides(Vec2::new(7.0, 2.0), 1e-2));
        assert_moved(&dragged, seeds[1], copy, &motion(1, 0));
    }
}

#[test]
fn a_step_is_geometry_with_its_dimension_which_moves_every_instance() {
    let mut s = empty();
    let (seed, [start, _]) = slanted(&mut s);
    let along = [point(&mut s, 0.0, 20.0), point(&mut s, 3.0, 24.0)];
    along.iter().for_each(|&p| fix(&mut s, p));
    let along = line(&mut s, along[0], along[1]);
    let name = s.entity(along).name.clone();
    let oblique = |reverse, spacing| PatternSpec::Linear {
        first: PatternDirection {
            step: StepSpec::New(LinearStep {
                along: Some(named(&name)),
                reverse,
                distance: 10.0,
            }),
            spacing,
            count: 3,
        },
        second: None,
    };
    for (reverse, spacing, share) in [
        (false, Spacing::Step, 1.0),
        (true, Spacing::Step, -1.0),
        (false, Spacing::Whole, 0.5),
    ] {
        let (after, id) = repeated(&s, &[seed], oblique(reverse, spacing));
        let step = *after.pattern(id).layout.steps().next().expect("the step");
        let ends = after.entity(step).geometry.line();
        assert_eq!(ends.start, start, "it starts at the first point of the seed");
        assert!(after.entity(step).construction && after.is_step(step));
        let way = Vec2::new(6.0, 8.0);
        let copy = |s: &Sketch, k| instance(s, seed, (k, 1)).expect("the line");
        for k in [2, 3] {
            let motion = Motion2::translation(way * (share * f64::from(k - 1)));
            assert_moved(&after, seed, copy(&after, k), &motion);
        }
        let length = after.step_dimension(step).expect("its length");
        let changed = after.set_value(&after.constraint(length).name, 5.0).expect("solves");
        assert_moved(&changed, seed, copy(&changed, 3), &Motion2::translation(way * share));
        // The direction follows the line it runs along.
        let far = s.entity(along).geometry.line().end;
        let mut turned = after.clone();
        turned.set_position(far, Vec3::new(-1.0, 25.0, 0.0));
        let fixed = turned
            .constraints()
            .find(|(_, c)| matches!(c.constraint, Constraint::Geometric(G::Fix { point }) if point == far))
            .map(|(_, c)| c.name.clone())
            .expect("the fix");
        let (turned, _) = turned
            .edit(&[SketchEdit::RemoveConstraint {
                constraint: named(&fixed),
            }])
            .expect("solves");
        let run = at(&turned, ends.end) - at(&turned, ends.start);
        let line = at(&turned, far) - at(&turned, s.entity(along).geometry.line().start);
        assert!(parallel(run, line));
    }
}

/// The dimension of the only step of the pattern, by name.
fn spacing_of(s: &Sketch, id: PatternId) -> Name {
    let step = *s.pattern(id).layout.steps().next().expect("the step");
    let dimension = s.step_dimension(step).expect("its dimension");
    s.constraint(dimension).name.clone()
}

#[test]
fn a_new_spacing_moves_the_instances_and_leaves_a_free_seed() {
    let mut s = empty();
    let c = point(&mut s, 12.0, 5.0);
    let seed = circle(&mut s, c, 2.0);
    let center = point(&mut s, 3.0, 5.0);
    for (layout, spacing, expected) in [
        (row(20.0, 3), 14.0, Vec2::new(40.0, 5.0)),
        // Twice a quarter turn is a half turn about (3, 5).
        (about(&s, center, 3, Some(1.0)), FRAC_PI_2, Vec2::new(-6.0, 5.0)),
    ] {
        let (made, id) = repeated(&s, &[seed], layout);
        let name = spacing_of(&made, id);
        let last = instance(&made, seed, (3, 1)).expect("the last");
        let place = |s: &Sketch| at(s, *s.entity(last).geometry.center().expect("a circle has a centre"));
        let stays = |s: &Sketch| {
            [(c, Vec2::new(12.0, 5.0)), (center, Vec2::new(3.0, 5.0))]
                .into_iter()
                .all(|(p, where_it_was)| at(s, p).coincides(where_it_was, SOLVED))
        };
        let changed = made.set_value(&name, spacing).expect("solves");
        assert!(stays(&changed));
        assert!(place(&changed).coincides(expected, SOLVED));
        // A variable of the part sets the value without a solve, which comes later.
        let driven = made.with_values(&[(name, spacing)]).expect("a dimension");
        let (solved, _) = driven.edit(&[]).expect("solves");
        assert!(stays(&solved));
        assert!(place(&solved).coincides(expected, SOLVED));
    }
}

#[test]
fn a_conic_on_the_end_of_a_step_is_one_after_a_variable_sets_another_spacing() {
    // The apex, an end or the shoulder of a conic is the end of the step of a row, whose spacing a variable sets
    // without a solve; the regeneration solves from there.
    let corners = [(20.0, 5.0), (50.0, 0.0), (32.0, 18.0)].map(|(x, y)| Vec2::new(x, y));
    let middle = (corners[0] + corners[1]) * 0.5;
    let rho = 0.4;
    let points = [corners[0], corners[1], corners[2], middle + (corners[2] - middle) * rho];
    for (role, on_the_step) in points.into_iter().enumerate() {
        for spacing in [6.0, 14.0, 26.0, 40.0] {
            let mut s = empty();
            let c = point(&mut s, on_the_step.x - 20.0, on_the_step.y);
            let seed = circle(&mut s, c, 2.0);
            let (mut made, id) = repeated(&s, &[seed], row(20.0, 3));
            let step = *made.pattern(id).layout.steps().next().expect("the step");
            let end = made.entity(step).geometry.line().end;
            let [start, stop, apex, shoulder] = std::array::from_fn(|k| match k == role {
                true => end,
                false => point(&mut made, points[k].x, points[k].y),
            });
            let geometry = EntityGeometry::Conic(ConicEntity {
                start,
                end: stop,
                apex,
                shoulder,
            });
            let conic = entity(&mut made, geometry);
            let (made, _) = made.edit(&[]).expect("it is solved as drawn");
            let set = [(spacing_of(&made, id), spacing)];
            let driven = made.with_values(&set).expect("a dimension");
            // As a dimension set by hand does it.
            let by_hand = made.set_value(&set[0].0, spacing);
            let solved = driven.solve();
            let what = format!("point {role} on the step, {spacing}");
            assert_eq!(solved.is_ok(), by_hand.is_ok(), "{what}");
            let (Ok(solved), Ok(by_hand)) = (solved, by_hand) else {
                continue;
            };
            assert!(solved.entity_curve(conic).is_ok(), "{what}");
            let is = crate::conic_tests::placed(&solved, conic);
            if role < 3 {
                assert!((is.fullness() - rho).abs() < 1e-7, "{what}: {}", is.fullness());
            }
            for ((_, a), (_, b)) in solved.points().zip(by_hand.points()) {
                assert!(a.position.coincides(b.position, SOLVED), "{what}: {}", a.name.to_text());
            }
            for ((_, was), (_, is)) in made.points().zip(driven.points()) {
                assert_eq!(was.position, is.position, "nothing moves before the solve");
            }
        }
    }
}

#[test]
fn a_new_spacing_moves_the_seed_where_the_step_is_held_at_its_end() {
    let mut s = empty();
    let c = point(&mut s, 12.0, 5.0);
    let seed = circle(&mut s, c, 2.0);
    let (mut made, id) = repeated(&s, &[seed], row(20.0, 3));
    let step = *made.pattern(id).layout.steps().next().expect("the step");
    let end = made.entity(step).geometry.line().end;
    fix(&mut made, end);
    let changed = made.set_value(&spacing_of(&made, id), 14.0).expect("solves");
    assert!(at(&changed, end).coincides(Vec2::new(32.0, 5.0), SOLVED));
    assert!(at(&changed, c).coincides(Vec2::new(18.0, 5.0), SOLVED));
}

#[test]
fn the_steps_are_laid_out_where_their_start_or_their_dimension_changed() {
    let mut s = empty();
    let c = point(&mut s, 12.0, 5.0);
    let seed = circle(&mut s, c, 2.0);
    let center = point(&mut s, 3.0, 5.0);
    let quarter = about(&s, center, 3, Some(FRAC_PI_2));
    for (layout, wider, ends) in [
        (row(20.0, 3), 14.0, vec![Vec2::new(26.0, 5.0)]),
        // The end of the arc and its middle.
        (quarter, PI, vec![Vec2::new(-6.0, 5.0), Vec2::new(3.0, 14.0)]),
    ] {
        let (mut made, id) = repeated(&s, &[seed], layout);
        assert!(made.steps_laid_out(&made).is_empty(), "nothing changed");
        let step = *made.pattern(id).layout.steps().next().expect("the step");
        let (_, end) = made.entity(step).geometry.ends().expect("open");
        fix(&mut made, end);
        let driven = made
            .with_values(&[(spacing_of(&made, id), wider)])
            .expect("a dimension");
        let laid = driven.steps_laid_out(&made);
        assert_eq!(laid[0].0, end, "also where it is held");
        assert_eq!(laid.len(), ends.len());
        for ((_, place), expected) in laid.iter().zip(&ends) {
            assert!(place.xy().coincides(*expected, 1e-9), "{place:?}");
        }
        // Along with the start, by its way.
        let mut along = made.clone();
        along.set_position(c, Vec3::new(14.0, 5.0, 0.0));
        assert_eq!(along.steps_laid_out(&made).len(), ends.len());
    }
}

#[test]
fn what_only_instances_use_costs_no_unknown_and_what_holds_one_two() {
    let mut s = empty();
    let (seed, _) = slanted(&mut s);
    let (after, id) = repeated(&s, &[seed], row(10.0, 50));
    let unknowns = |s: &Sketch| System::new(s).unknowns();
    // The origin, the ends of the seed and the end of the step.
    assert_eq!(unknowns(&after), 2 * (1 + 2 + 1));
    assert_eq!(
        after.points().count(),
        1 + 2 + 1 + 49 * 2 - 1,
        "the end of the step is the start of the second line"
    );
    let twentieth = instance(&after, seed, (20, 1)).expect("the line");
    let end = after.entity(twentieth).geometry.line().end;
    let held = edited(
        &after,
        dimension(V::PointPointDistance {
            a: named(&after.point(after.origin()).name),
            b: named(&after.point(end).name),
            value: at(&after, end).length(),
        }),
    );
    assert_eq!(unknowns(&held), unknowns(&after) + 2);
    assert_eq!(freedom(&held), freedom(&after) - 1);
    // Without a number of its own nothing is an instance.
    let alone = edited(&after, change(&after, kept_row(1), &[]));
    assert!(instances(&alone).is_empty());
    assert_eq!(alone.pattern(id).layout.counts(), (1, 1));
    assert_eq!(
        instances(&edited(&alone, change(&alone, kept_row(50), &[]))),
        instances(&after)
    );
}

#[test]
fn a_dimension_or_a_drag_on_an_instance_moves_the_seed_and_the_step() {
    let mut s = empty();
    let (seed, [start, end]) = slanted(&mut s);
    let (after, id) = repeated(&s, &[seed], row(10.0, 4));
    let step = *after.pattern(id).layout.steps().next().expect("the step");
    let third = instance(&after, seed, (3, 1)).expect("the line");
    let copy_end = after.entity(third).geometry.line().end;
    // Dragged with the step held, the seed follows as a whole does.
    let target = Vec3::new(30.0, 5.0, 0.0);
    let dragged = after.drag(&after.point(copy_end).name, target).expect("drags");
    assert!(at(&dragged, copy_end).coincides(target.xy(), 1e-2));
    assert!(at(&dragged, end).coincides(target.xy() - Vec2::X * 20.0, 1e-2));
    // The seed fixed and the length of the step free, the instance moves the step.
    let mut held = after.clone();
    for p in [start, end] {
        fix(&mut held, p);
    }
    let length = held.step_dimension(step).expect("the length");
    held.delete_constraint(length);
    let (held, _) = held.edit(&[]).expect("solves");
    assert_eq!(freedom(&held), 1);
    let first = instance(&held, seed, (2, 1)).expect("the line");
    assert!(
        !held.analysis().is_determined(&held.entity(first).name),
        "it slides along"
    );
    assert!(held.analysis().is_determined(&held.entity(seed).name));
    let origin = held.origin();
    let dimensioned = edited(
        &held,
        dimension(V::HorizontalDistance {
            a: named(&held.point(origin).name),
            b: named(&held.point(copy_end).name),
            value: 30.0,
        }),
    );
    assert_eq!(freedom(&dimensioned), 0);
    assert!((at(&dimensioned, copy_end).x - 30.0).abs() < SOLVED);
    let motion = Motion2::translation(Vec2::X * 12.0);
    assert_moved(&dimensioned, seed, first, &motion);
    for (_, e) in dimensioned.entities() {
        assert!(dimensioned.analysis().is_determined(&e.name), "{:?}", e.name);
    }
}

#[test]
fn a_circle_of_an_instance_has_the_radius_of_its_seed_also_when_it_is_dimensioned() {
    let mut s = empty();
    let c = point(&mut s, 5.0, 5.0);
    let seed = circle(&mut s, c, 2.0);
    let center = s.origin();
    let (after, _) = repeated(&s, &[seed], about(&s, center, 6, None));
    let third = instance(&after, seed, (3, 1)).expect("the circle");
    let held = edited(
        &after,
        dimension(V::Diameter {
            circle: named(&after.entity(third).name),
            value: 7.0,
        }),
    );
    for (_, e) in held.entities() {
        let EntityGeometry::Circle(c) = &e.geometry else {
            panic!("only circles");
        };
        assert!((c.radius - 3.5).abs() < SOLVED);
    }
    assert_eq!(freedom(&held), freedom(&after) - 1);
}

#[test]
fn the_rows_of_held_instances_are_the_derivatives() {
    let mut s = empty();
    let (seed, _) = slanted(&mut s);
    let center = point(&mut s, -8.0, 2.0);
    let whole = PatternSpec::Linear {
        first: PatternDirection {
            spacing: Spacing::Whole,
            ..direction(30.0, 4)
        },
        second: Some(direction(9.0, 3)),
    };
    let clockwise = PatternSpec::Circular {
        axis: PatternAxis::Center(named(&s.point(center).name)),
        count: 4,
        turn: Some(PatternAngle {
            step: StepSpec::New(AngularStep {
                reverse: true,
                angle: 4.0,
            }),
            spacing: Spacing::Whole,
        }),
    };
    for layout in [
        row(10.0, 4),
        whole,
        about(&s, center, 4, Some(0.4)),
        clockwise,
        about(&s, center, 7, None),
    ] {
        let (mut after, _) = repeated(&s, &[seed], layout);
        let third = instance(&after, seed, (3, 1)).expect("the line");
        constrain(&mut after, Constraint::Geometric(G::HorizontalLine { line: third }));
        assert_rows_match_quotients(&after);
        // Held as they lie, the instances meet their equations.
        let system = System::new(&after);
        let (residuals, _) = system.evaluate(&system.start());
        for row in (0..system.rows()).filter(|&row| system.owner(row).is_none()) {
            assert!(residuals[row].abs() < 1e-12, "row {row}: {}", residuals[row]);
        }
    }
}

#[test]
fn names_and_ids_stay_when_the_number_changes_or_an_instance_is_skipped_and_comes_back() {
    let mut s = empty();
    let (seed, ends) = slanted(&mut s);
    let (after, id) = repeated(&s, &[seed], row(10.0, 5));
    let of = |s: &Sketch, k| instance(s, seed, (k, 1)).map(|e| (e, s.entity(e).name.clone()));
    let fourth = of(&after, 4).expect("the fourth");
    assert_eq!(
        fourth.1,
        Sketch::instance_name(&after.pattern(id).name, &after.entity(seed).name, (4, 1))
    );
    let point_of_fourth = after.entity(fourth.0).geometry.line().end;
    assert_eq!(
        after.point(point_of_fourth).name,
        Sketch::instance_name(&after.pattern(id).name, &after.point(ends[1]).name, (4, 1))
    );
    let more = edited(&after, change(&after, kept_row(9), &[]));
    assert_eq!(of(&more, 4), Some(fourth.clone()));
    assert_eq!(instances(&more).len(), 8);
    assert!(instances(&after).iter().all(|name| instances(&more).contains(name)));
    let fewer = edited(&more, change(&more, kept_row(3), &[]));
    assert_eq!((of(&fewer, 4), instances(&fewer).len()), (None, 2));
    let again = edited(&fewer, change(&fewer, kept_row(5), &[]));
    assert_eq!(instances(&again), instances(&after));
    // Skipped, the others stay; one skipped beyond the number acts when the number grows.
    let skipped = edited(&after, change(&after, kept_row(5), &[(4, 1), (7, 1)]));
    assert_eq!(
        (of(&skipped, 4), of(&skipped, 3), of(&skipped, 5)),
        (None, of(&after, 3), of(&after, 5))
    );
    let grown = edited(&skipped, change(&skipped, kept_row(8), &[(4, 1), (7, 1)]));
    assert_eq!((of(&grown, 7), instances(&grown).len()), (None, 5));
    let back = edited(&skipped, change(&skipped, kept_row(5), &[]));
    assert_eq!(instances(&back), instances(&after));
    let places: Vec<((u32, u32), bool)> = skipped
        .pattern_places(id)
        .iter()
        .map(|p| (p.index, p.skipped))
        .collect();
    let expected = [(1, false), (2, false), (3, false), (4, true), (5, false)];
    assert_eq!(places, expected.map(|(k, skipped)| ((k, 1), skipped)));
    assert!(
        skipped.pattern_places(id)[3]
            .position
            .xy()
            .coincides(Vec2::new(31.0, 1.0), SOLVED)
    );
}

#[test]
fn what_stands_on_an_instance_that_goes_is_let_go() {
    let mut s = empty();
    let (seed, _) = slanted(&mut s);
    let free = point(&mut s, 40.0, 30.0);
    let (after, _) = repeated(&s, &[seed], row(10.0, 4));
    let line_of = |k| instance(&after, seed, (k, 1)).expect("the line");
    let (third, fourth) = (line_of(3), line_of(4));
    let end = |e: EntityId| after.entity(e).geometry.line().end;
    // A line of the user from the end of the third, a dimension of the fourth and a horizontal fourth's end.
    let mut built = after.clone();
    let mine = line(&mut built, end(third), free);
    constrain(
        &mut built,
        Constraint::Geometric(G::HorizontalPoints {
            a: free,
            b: end(fourth),
        }),
    );
    let (built, _) = built.edit(&[]).expect("solves");
    let relations = built.constraints().count();
    let before = built.point(end(third)).position;
    let fewer = edited(&built, change(&built, kept_row(2), &[]));
    let start = fewer.entity(mine).geometry.line().start;
    assert_ne!(start, end(third), "the point of the instance is gone");
    assert!(fewer.point(start).instance.is_none());
    assert_eq!(fewer.point(start).position, before);
    assert!(!fewer.has_point(end(fourth)) && !fewer.has_point(end(third)));
    assert_eq!(
        fewer.constraints().count(),
        relations - 1,
        "the relation of the fourth went with it"
    );
    // Undo is the sketch before, and to grow again makes a new point there, which the line does not end on any more.
    let again = edited(&fewer, change(&fewer, kept_row(4), &[]));
    assert_eq!(instances(&again), instances(&built));
    assert_eq!(again.entity(mine).geometry.line().start, start);
}

#[test]
fn a_chain_that_runs_on_shares_its_points_and_closes_once_around() {
    // A tooth from P = (20, 0) out to 26 and back to 20 at Q, where P lies one instance on.
    let teeth = 7;
    let step = TAU / f64::from(teeth);
    let polar = |r: f64, a: f64| {
        let (y, x) = sin_cos(a);
        (r * x, r * y)
    };
    for run_on in [false, true] {
        let mut s = empty();
        let c = s.origin();
        let places = [
            polar(20.0, 0.0),
            polar(26.0, 0.3 * step),
            polar(26.0, 0.6 * step),
            polar(20.0, step),
        ];
        let p = places.map(|(x, y)| point(&mut s, x, y));
        let tooth = [
            line(&mut s, p[0], p[1]),
            line(&mut s, p[1], p[2]),
            line(&mut s, p[2], p[3]),
        ];
        for q in &p[..3] {
            fix(&mut s, *q);
        }
        let (after, _) = repeated(&s, &tooth, about(&s, c, teeth, None));
        let after = if run_on {
            // Q becomes the image of P.
            let next = instance(&after, tooth[0], (2, 1)).expect("the first flank of the next tooth");
            let image = after.entity(next).geometry.line().start;
            let (keep, remove) = (named(&after.point(image).name), named(&after.point(p[3]).name));
            edited(&after, SketchEdit::MergePoints { keep, remove })
        } else {
            after
        };
        assert_eq!(after.regions().expect("regions").len(), 1, "one ring");
        let ends: BTreeSet<SketchPointId> = after.own_entities().flat_map(|(_, e)| e.geometry.points()).collect();
        let expected = if run_on { 3 * teeth } else { 4 * teeth };
        assert_eq!(ends.len(), usize::try_from(expected).expect("few"), "run on: {run_on}");
        if run_on {
            let last = instance(&after, tooth[2], (teeth, 1)).expect("the last flank");
            assert_eq!(
                after.entity(last).geometry.line().end,
                p[0],
                "the ring ends where it starts"
            );
            assert_eq!(freedom(&after), 0);
            // The number of the teeth changed, the chain still closes.
            let fewer = change(&after, about(&after, c, 5, None), &[]);
            let fewer = edited(&after, fewer);
            assert_eq!(fewer.regions().expect("regions").len(), 1);
        }
    }
}

#[test]
fn a_pattern_whose_centre_goes_with_an_instance_of_another_goes_with_it() {
    // A line repeated about the origin, one of the user from the start of an instance, and that one repeated about the
    // end of the instance. Without that end the instance goes, and what stands on its start gets a point of its own.
    let mut s = empty();
    let c = s.origin();
    let (seed, _) = slanted(&mut s);
    let (mut s, first) = repeated(&s, &[seed], about(&s, c, 3, None));
    let there = instance(&s, seed, (2, 1)).expect("an instance");
    let there = s.entity(there).geometry.line().clone();
    let away = point(&mut s, -20.0, 30.0);
    let hanging = line(&mut s, there.start, away);
    let (s, _) = repeated(&s, &[hanging], about(&s, there.end, 3, None));
    let end = named(&s.point(there.end).name);
    let after = edited(&s, SketchEdit::RemovePoint { point: end });
    let left: Vec<PatternId> = after.patterns().map(|(id, _)| id).collect();
    assert_eq!(left, [first]);
    let [was, is] = [&s, &after].map(|s| {
        let hanging = s.entity(hanging).geometry.line();
        [hanging.start, hanging.end].map(|p| at(s, p))
    });
    assert_eq!(was, is);
    assert_eq!(after.entities().filter(|(_, e)| e.instance.is_some()).count(), 1);
}

#[test]
fn what_would_have_one_point_twice_by_its_images_refuses_the_merge() {
    // A flank from A to B about the origin: where B becomes the image of A in the next instance, its image there
    // becomes that of A in the one after, and a spline that runs through both has one point twice.
    let mut s = empty();
    let c = s.origin();
    let ends = [point(&mut s, 20.0, 0.0), point(&mut s, 12.0, 14.0)];
    let flank = line(&mut s, ends[0], ends[1]);
    let (mut s, _) = repeated(&s, &[flank], about(&s, c, 5, None));
    let image = |s: &Sketch, index: u32| {
        let there = instance(s, flank, (index, 1)).expect("an instance");
        let line = s.entity(there).geometry.line();
        [line.start, line.end]
    };
    let (next, after_next) = (image(&s, 2), image(&s, 3));
    let [between, last] = [point(&mut s, 40.0, 40.0), point(&mut s, 50.0, -20.0)];
    let spline = entity(
        &mut s,
        EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: vec![next[1], between, after_next[0], last],
            ends: CubicEnds::Open([None, None]),
            nodes: None,
        }),
    );
    let name = |s: &Sketch, p: SketchPointId| named(&s.point(p).name);
    let (keep, remove) = (name(&s, next[0]), name(&s, ends[1]));
    assert_eq!(
        s.edit(&[SketchEdit::MergePoints { keep, remove }]).map(|_| ()),
        Err(SketchError::Degenerate(s.entity(spline).name.clone()))
    );
}

/// The sketch written and read again.
fn read_again(s: &Sketch) -> Sketch {
    Sketch::from_content(s.name().clone(), *s.frame(), s.content()).expect("it opens")
}

#[test]
fn a_chain_runs_on_over_an_instance_that_is_skipped() {
    // Six teeth about the origin, each from (20, 0) out to where the next one begins.
    let teeth = 6;
    let mut s = empty();
    let c = s.origin();
    let (y, x) = sin_cos(FRAC_PI_3);
    let p = [(20.0, 0.0), (24.0, 12.0), (20.0 * x, 20.0 * y)].map(|(x, y)| point(&mut s, x, y));
    let tooth = [line(&mut s, p[0], p[1]), line(&mut s, p[1], p[2])];
    let (after, _) = repeated(&s, &tooth, about(&s, c, teeth, None));
    let next = instance(&after, tooth[0], (2, 1)).expect("the first flank of the second tooth");
    let next = after.entity(next).geometry.line().start;
    let (keep, remove) = (named(&after.point(next).name), named(&after.point(p[2]).name));
    let chain = edited(&after, SketchEdit::MergePoints { keep, remove });
    // A dimension at the end of the second tooth, where the third one begins.
    let second = instance(&chain, tooth[1], (2, 1)).expect("the last flank of the second tooth");
    let end = chain.entity(second).geometry.line().end;
    let held = edited(
        &chain,
        dimension(V::PointPointDistance {
            a: named(&chain.point(c).name),
            b: named(&chain.point(end).name),
            value: 20.0,
        }),
    );
    // The first two of the instances are skipped, one after the other.
    let without = |s: &Sketch, skipped: &[(u32, u32)]| edited(s, change(s, about(s, c, teeth, None), skipped));
    let one = without(&held, &[(3, 1)]);
    let two = without(&one, &[(2, 1)]);
    for (s, k) in [(&one, 3), (&two, 2)] {
        assert!(instance(s, tooth[0], (k, 1)).is_none());
        assert_eq!(
            s.constraints().count(),
            held.constraints().count(),
            "{k}: the dimension stays"
        );
        assert_eq!(freedom(s), freedom(&held), "{k}");
        assert_eq!(
            s.entity(tooth[1]).geometry.line().end,
            next,
            "{k}: the seed ends where it did"
        );
        assert_eq!(read_again(s).content(), s.content(), "{k}");
    }
    let back = without(&two, &[]);
    let second = instance(&back, tooth[0], (2, 1)).expect("the first flank of the second tooth");
    assert_eq!(
        back.entity(second).geometry.line().start,
        next,
        "the chain is whole again"
    );
    assert_eq!(freedom(&back), freedom(&held));
}

#[test]
fn a_seed_that_ends_on_an_instance_keeps_its_end_when_what_is_repeated_there_is_gone() {
    // A row of circles with a line from beside them to the centre of the third one; the first circle goes.
    let mut s = empty();
    let [center, from] = [(0.0, 5.0), (3.0, 12.0)].map(|(x, y)| point(&mut s, x, y));
    let (round, along) = (circle(&mut s, center, 2.0), {
        let end = point(&mut s, 20.0, 5.0);
        line(&mut s, from, end)
    });
    let (after, id) = repeated(&s, &[round, along], row(10.0, 3));
    let third = instance(&after, round, (3, 1)).expect("the third circle");
    let EntityGeometry::Circle(c) = &after.entity(third).geometry else {
        panic!("a circle")
    };
    let (keep, remove) = (
        named(&after.point(c.center).name),
        named(&after.point(after.entity(along).geometry.line().end).name),
    );
    let joined = edited(&after, SketchEdit::MergePoints { keep, remove });
    let alone = joined
        .remove_entity(&joined.entity(round).name)
        .expect("the circle goes");
    assert_eq!(alone.pattern(id).seeds, [along]);
    for k in [1, 2, 3] {
        let line = match k {
            1 => along,
            k => instance(&alone, along, (k, 1)).expect("an instance of the line"),
        };
        let end = at(&alone, alone.entity(line).geometry.line().end);
        let x = 20.0 + 10.0 * f64::from(k - 1);
        assert!(end.coincides(Vec2::new(x, 5.0), SOLVED), "{k}: {end:?}");
    }
    assert_eq!(read_again(&alone).content(), alone.content());
}

#[test]
fn a_seed_that_is_cut_where_its_own_instance_begins_ends_there() {
    // Four lines about the origin, each running through the start of the next one, which is cut off at its own start.
    let mut s = empty();
    let ends = [(10.0, 0.0), (-5.0, 15.0)].map(|(x, y)| point(&mut s, x, y));
    let seed = line(&mut s, ends[0], ends[1]);
    let (around, id) = repeated(&s, &[seed], about(&s, s.origin(), 4, None));
    let after = edited(
        &around,
        SketchEdit::Trim {
            entity: named(&around.entity(seed).name),
            pick: Vec3::new(8.0, 2.0, 0.0),
        },
    );
    let [left] = after.pattern(id).seeds[..] else {
        panic!("one piece is left")
    };
    let segment = after.entity(left).geometry.line();
    assert!(
        after.point(segment.start).instance.is_none(),
        "what it repeated is gone"
    );
    assert!(at(&after, segment.start).coincides(Vec2::new(0.0, 10.0), SOLVED));
    assert!(at(&after, segment.end).coincides(Vec2::new(-5.0, 15.0), SOLVED));
    let next = instance(&after, left, (2, 1)).expect("the next one");
    assert_moved(&after, left, next, &Motion2::rotation_about(Vec2::ZERO, FRAC_PI_2));
    assert_eq!(read_again(&after).content(), after.content());
}

#[test]
fn a_seed_of_two_patterns_is_cut_where_its_instance_in_the_later_one_begins() {
    // The four lines about the origin as before, and an earlier pattern that repeats the seed about another point: it
    // is settled while the seed ends on an instance of its old start, which is gone.
    let mut s = empty();
    let ends = [(10.0, 0.0), (-5.0, 15.0)].map(|(x, y)| point(&mut s, x, y));
    let seed = line(&mut s, ends[0], ends[1]);
    let beside = Vec2::new(100.0, 0.0);
    let center = point(&mut s, beside.x, beside.y);
    let (once, first) = repeated(&s, &[seed], about(&s, center, 2, None));
    let (both, second) = repeated(&once, &[seed], about(&once, once.origin(), 4, None));
    let after = edited(
        &both,
        SketchEdit::Trim {
            entity: named(&both.entity(seed).name),
            pick: Vec3::new(8.0, 2.0, 0.0),
        },
    );
    for (id, center, count) in [(first, beside, 2), (second, Vec2::ZERO, 4)] {
        let [left] = after.pattern(id).seeds[..] else {
            panic!("one piece is left")
        };
        let segment = after.entity(left).geometry.line();
        assert!(
            after.point(segment.start).instance.is_none(),
            "what it repeated is gone"
        );
        assert!(at(&after, segment.start).coincides(Vec2::new(0.0, 10.0), SOLVED));
        assert!(at(&after, segment.end).coincides(Vec2::new(-5.0, 15.0), SOLVED));
        for k in 1..count {
            let steps = Steps { first: k, second: 0 };
            let copy = after.entities().find(|(_, e)| {
                e.instance
                    .is_some_and(|i| i.pattern == id && i.of == left && i.steps == steps)
            });
            let turn = Motion2::rotation_about(center, f64::from(k) * TAU / f64::from(count));
            assert_moved(&after, left, copy.expect("an instance of each step").0, &turn);
        }
    }
    assert_eq!(read_again(&after).content(), after.content());
}

#[test]
fn a_seed_is_cut_where_its_instance_ends_in_a_pattern_that_repeats_an_image_of_it_too() {
    // A line repeated to the right, and both of these repeated back along it by half of its length: the instance of the
    // line ends at its middle, at the image of the end that the upper half keeps.
    let mut s = empty();
    let ends = [(0.0, 0.0), (0.0, 20.0)].map(|(x, y)| point(&mut s, x, y));
    let seed = line(&mut s, ends[0], ends[1]);
    let (once, first) = repeated(&s, &[seed], row(10.0, 2));
    let beside = instance(&once, seed, (2, 1)).expect("the one beside");
    let mut downwards = direction(10.0, 2);
    let StepSpec::New(step) = &mut downwards.step else {
        panic!("a new step")
    };
    (step.along, step.reverse) = (Some(named(&once.entity(seed).name)), true);
    let along = PatternSpec::Linear {
        first: downwards,
        second: None,
    };
    let (both, second) = repeated(&once, &[seed, beside], along);
    for (pick, left) in [(5.0, [10.0, 20.0]), (15.0, [0.0, 10.0])] {
        let after = edited(
            &both,
            SketchEdit::Trim {
                entity: named(&both.entity(seed).name),
                pick: Vec3::new(0.0, pick, 0.0),
            },
        );
        let [piece] = after.pattern(first).seeds[..] else {
            panic!("one piece is left")
        };
        let of = |id: EntityId| {
            let segment = after.entity(id).geometry.line();
            [segment.start, segment.end].map(|p| at(&after, p))
        };
        assert!(of(piece)[0].coincides(Vec2::new(0.0, left[0]), SOLVED), "{pick}");
        assert!(of(piece)[1].coincides(Vec2::new(0.0, left[1]), SOLVED), "{pick}");
        assert_eq!(after.pattern(second).seeds.len(), 2, "{pick}");
        for (pattern, way) in [(first, Vec2::new(10.0, 0.0)), (second, Vec2::new(0.0, -10.0))] {
            for (id, e) in after.entities() {
                let Some(copy) = e.instance.filter(|copy| copy.pattern == pattern) else {
                    continue;
                };
                for (there, here) in of(id).into_iter().zip(of(copy.of)) {
                    assert!(there.coincides(here + way, SOLVED), "{pick}: {there:?} from {here:?}");
                }
            }
        }
        assert_eq!(read_again(&after).content(), after.content());
    }
}

#[test]
fn a_spline_that_all_but_turns_back_on_itself_is_not_repeated_without_a_curve() {
    // Control points on one line within a tenth of a nanometre, out and back: a curve is told where they lie, but not
    // for the instances, whose points are turned and rounded.
    let mut s = empty();
    let points = [
        (70.94849335304083, 14.243700808454669),
        (72.70761889873768, 14.243700808454616),
        (99.98605622079097, 14.243700808454648),
        (87.70534670509385, 14.243700808563982),
        (57.69586338223061, 14.243700808563997),
    ]
    .map(|(x, y)| point(&mut s, x, y));
    let spline = entity(
        &mut s,
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: points.to_vec(),
            degree: 4,
            closed: false,
            knots: None,
        }),
    );
    assert!(s.entity_curve(spline).is_ok());
    let pattern = |layout| SketchEdit::AddPattern {
        seeds: vec![named(&s.entity(spline).name)],
        layout,
        expressions: Default::default(),
        skipped: Vec::new(),
    };
    let refusal = s.edit(&[pattern(about(&s, points[3], 3, None))]).err();
    assert_eq!(refusal, Some(SketchError::Degenerate(s.entity(spline).name.clone())));
    // Shifted along itself it stays the curve it is.
    let (beside, _) = s.edit(&[pattern(row(100.0, 2))]).expect("a curve each");
    assert!(beside.entities().all(|(id, _)| beside.entity_curve(id).is_ok()));
}

#[test]
fn in_a_row_that_runs_on_the_chain_ends_one_beyond_the_last() {
    let mut s = empty();
    let p = [(0.0, 5.0), (4.0, 9.0), (10.0, 5.0)].map(|(x, y)| point(&mut s, x, y));
    let tooth = [line(&mut s, p[0], p[1]), line(&mut s, p[1], p[2])];
    let (after, id) = repeated(&s, &tooth, row(10.0, 3));
    let step = *after.pattern(id).layout.steps().next().expect("the step");
    let step_end = after.entity(step).geometry.line().end;
    // The end of the step is where the start lies one instance on: the tooth ends there.
    let merged = edited(
        &after,
        SketchEdit::MergePoints {
            keep: named(&after.point(step_end).name),
            remove: named(&after.point(p[2]).name),
        },
    );
    let line_of = |k| {
        merged
            .entity(instance(&merged, tooth[1], (k, 1)).expect("a flank"))
            .geometry
            .line()
            .clone()
    };
    let start_of = |k| {
        merged
            .entity(instance(&merged, tooth[0], (k, 1)).expect("a flank"))
            .geometry
            .line()
            .start
    };
    assert_eq!((start_of(2), line_of(2).end), (step_end, start_of(3)));
    let beyond = merged.point(line_of(3).end);
    assert_eq!(beyond.instance.map(|i| (i.of, i.steps.index())), Some((p[0], (4, 1))));
    assert!(beyond.position.xy().coincides(Vec2::new(30.0, 5.0), SOLVED));
    // Dragging the start of the seed keeps the chain whole.
    let dragged = merged
        .drag(&merged.point(p[0]).name, Vec3::new(0.0, 8.0, 0.0))
        .expect("drags");
    let y = |q: SketchPointId| at(&dragged, q).y;
    assert!((y(p[0]) - 8.0).abs() < 1e-2);
    for q in [step_end, start_of(3), line_of(3).end] {
        assert!((y(q) - y(p[0])).abs() < CONSTRAINT_RESOLUTION);
    }
}

/// A line held at x = `x`: what cuts.
fn cutter(s: &mut Sketch, x: f64) -> EntityId {
    let ends = [point(s, x, -40.0), point(s, x, 40.0)];
    ends.iter().for_each(|&p| fix(s, p));
    line(s, ends[0], ends[1])
}

#[test]
fn trimming_an_instance_makes_it_the_users_and_leaves_the_others() {
    let mut s = empty();
    let (seed, ends) = slanted(&mut s);
    cutter(&mut s, 23.0);
    let (after, id) = repeated(&s, &[seed], row(10.0, 4));
    let third = instance(&after, seed, (3, 1)).expect("the third");
    let name = after.entity(third).name.clone();
    let start = after.entity(third).geometry.line().start;
    // Its end from x = 23 to 26 goes.
    let trimmed = after.trim(&name, Vec3::new(25.0, 2.6, 0.0)).expect("trims");
    assert_eq!(instance(&trimmed, seed, (3, 1)), None);
    assert_eq!((instances(&trimmed).len(), trimmed.pattern(id).taken.len()), (2, 1));
    let (piece, entity) = trimmed.entities().last().expect("the piece");
    assert_eq!(entity.name.root(), name, "found by references to the instance");
    assert_eq!(entity.geometry.line().start, start, "on the point of the instance");
    // The piece follows the pattern: from the start, in the direction of the seed, up to the cutter.
    assert_eq!(freedom(&trimmed), freedom(&after));
    let target = Vec3::new(1.0, -3.0, 0.0);
    let dragged = trimmed.drag(&trimmed.point(ends[0]).name, target).expect("drags");
    let run = |e: EntityId| {
        let l = dragged.entity(e).geometry.line();
        at(&dragged, l.end) - at(&dragged, l.start)
    };
    assert!(parallel(run(piece), run(seed)));
    assert!((at(&dragged, dragged.entity(piece).geometry.line().end).x - 23.0).abs() < SOLVED);
    // Skipped and brought back, the instance is whole again; the piece stays as the user's.
    let skipped = edited(&trimmed, change(&trimmed, kept_row(4), &[(3, 1)]));
    assert!(skipped.has_entity(piece) && skipped.pattern(id).taken.is_empty());
    assert!(
        skipped
            .point(skipped.entity(piece).geometry.line().start)
            .instance
            .is_none()
    );
    let back = edited(&skipped, change(&skipped, kept_row(4), &[]));
    assert_eq!(instances(&back), instances(&after));
}

#[test]
fn trimming_a_seed_trims_every_instance_and_keeps_what_is_dimensioned() {
    let mut s = empty();
    let (seed, ends) = slanted(&mut s);
    let below = point(&mut s, 3.5, -10.0);
    let above = point(&mut s, 3.5, 10.0);
    line(&mut s, below, above);
    let (after, id) = repeated(&s, &[seed], row(10.0, 4));
    let second = instance(&after, seed, (2, 1)).expect("the second");
    let level = condition(G::HorizontalLine {
        line: named(&after.entity(second).name),
    });
    let level = edited(&after, level);
    let trimmed = level
        .trim(&level.entity(seed).name, Vec3::new(5.0, 2.0, 0.0))
        .expect("trims");
    let pattern = trimmed.pattern(id);
    let [piece] = pattern.seeds[..] else {
        panic!("one piece");
    };
    assert_eq!(instances(&trimmed).len(), 3);
    for k in [2, 3, 4] {
        let copy = instance(&trimmed, piece, (k, 1)).expect("the piece in the instance");
        assert_moved(
            &trimmed,
            piece,
            copy,
            &Motion2::translation(Vec2::X * (10.0 * f64::from(k - 1))),
        );
        assert_eq!(
            trimmed.entity(copy).name,
            Sketch::instance_name(&pattern.name, &trimmed.entity(piece).name, (k, 1))
        );
    }
    // The relation of the second instance is on the piece there.
    let copy = instance(&trimmed, piece, (2, 1)).expect("the piece");
    let held = trimmed
        .constraints()
        .any(|(_, c)| matches!(c.constraint, Constraint::Geometric(G::HorizontalLine { line }) if line == copy));
    assert!(held);
    assert!(
        !trimmed.has_point(ends[1]),
        "the end that was cut off is gone, and its images with it"
    );
    let left: Vec<_> = trimmed
        .points()
        .filter(|(_, p)| p.instance.is_some_and(|i| i.of == ends[1]))
        .collect();
    assert!(left.is_empty());
}

#[test]
fn a_seed_cut_in_two_is_two_seeds() {
    let mut s = empty();
    let (seed, _) = slanted(&mut s);
    let (after, id) = repeated(&s, &[seed], row(10.0, 3));
    let (split, names) = after
        .split(&after.entity(seed).name, SplitPlace::Nearest(Vec3::new(3.5, 2.0, 0.0)))
        .expect("splits");
    let pieces: Vec<EntityId> = names[..2]
        .iter()
        .map(|n| split.entity_id(n).expect("a piece"))
        .collect();
    assert_eq!(split.pattern(id).seeds, pieces);
    assert_eq!(instances(&split).len(), 4);
    let (first, second) = (instance(&split, pieces[0], (3, 1)), instance(&split, pieces[1], (3, 1)));
    let line_of = |e: Option<EntityId>| split.entity(e.expect("the piece")).geometry.line().clone();
    assert_eq!(line_of(first).end, line_of(second).start);
    // An instance of it split is two lines of the user.
    let third = after
        .entity(instance(&after, seed, (3, 1)).expect("the third"))
        .name
        .clone();
    let (own, _) = after
        .split(&third, SplitPlace::Nearest(Vec3::new(23.5, 2.0, 0.0)))
        .expect("splits");
    assert_eq!((own.pattern(id).seeds.len(), instances(&own).len()), (1, 1));
    assert_eq!(own.own_entities().filter(|(_, e)| e.name.root() == third).count(), 2);
}

#[test]
fn a_corner_of_a_seed_is_rounded_in_every_instance_and_one_of_an_instance_there() {
    let mut s = empty();
    let p = [(0.0, 8.0), (0.0, 0.0), (6.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let sides = [line(&mut s, p[1], p[0]), line(&mut s, p[1], p[2])];
    // The step starts at the corner.
    let (after, id) = repeated(&s, &sides, row(10.0, 3));
    let step = *after.pattern(id).layout.steps().next().expect("the step");
    assert_eq!(after.entity(step).geometry.line().start, p[1]);
    for fillet in [true, false] {
        let round = |corner: SketchPointId, first: EntityId| match fillet {
            true => SketchEdit::Fillet {
                corner: named(&after.point(corner).name),
                radius: 2.0,
            },
            false => SketchEdit::Chamfer {
                corner: named(&after.point(corner).name),
                first: named(&after.entity(first).name),
                size: crate::ChamferSize::Equal { distance: 2.0 },
            },
        };
        let everywhere = edited(&after, round(p[1], sides[0]));
        let seeds = &everywhere.pattern(id).seeds;
        assert_eq!((seeds.len(), instances(&everywhere).len()), (3, 6), "fillet: {fillet}");
        let joint = seeds[2];
        assert_ne!(everywhere.entity(joint).name, after.entity(sides[0]).name);
        let motion = Motion2::translation(Vec2::X * 20.0);
        assert_moved(
            &everywhere,
            joint,
            instance(&everywhere, joint, (3, 1)).expect("there"),
            &motion,
        );
        let third = instance(&after, sides[0], (3, 1)).expect("the side");
        let corner = after.entity(third).geometry.line().start;
        let there = edited(&after, round(corner, third));
        assert_eq!(there.pattern(id).seeds, sides);
        assert_eq!(instances(&there).len(), 2, "those of the second instance");
        assert_eq!(there.pattern(id).taken.len(), 2);
        assert_eq!(
            there.own_entities().count(),
            2 + 1 + 2 + 3,
            "seeds, step, second, and the third of the user"
        );
        assert_eq!(freedom(&there), freedom(&after));
        // Then the seed as well: the third keeps its own corner alone.
        let both = edited(&there, round(p[1], sides[0]));
        assert_eq!(instances(&both).len(), 3, "the second instance");
        assert_eq!(both.own_entities().count(), 3 + 1 + 3 + 3);
    }
}

#[test]
fn a_corner_where_the_chain_runs_on_is_refused_at_the_seed_and_rounded_between_instances() {
    let mut s = empty();
    let p = [(0.0, 5.0), (4.0, 9.0), (10.0, 5.0)].map(|(x, y)| point(&mut s, x, y));
    let tooth = [line(&mut s, p[0], p[1]), line(&mut s, p[1], p[2])];
    let (after, id) = repeated(&s, &tooth, row(10.0, 4));
    let step = *after.pattern(id).layout.steps().next().expect("the step");
    let step_end = after.entity(step).geometry.line().end;
    let after = edited(
        &after,
        SketchEdit::MergePoints {
            keep: named(&after.point(step_end).name),
            remove: named(&after.point(p[2]).name),
        },
    );
    let round = |corner: SketchPointId| SketchEdit::Fillet {
        corner: named(&after.point(corner).name),
        radius: 0.5,
    };
    let next = instance(&after, tooth[0], (2, 1)).expect("the next tooth");
    let refused = SketchError::FollowsSeed(after.entity(next).name.clone());
    assert_eq!(after.edit(&[round(step_end)]).err(), Some(refused));
    let seam = after
        .entity(instance(&after, tooth[1], (2, 1)).expect("a flank"))
        .geometry
        .line()
        .end;
    let there = edited(&after, round(seam));
    assert_eq!(there.pattern(id).taken.len(), 2);
    assert_eq!(instances(&there).len(), 4);
}

#[test]
fn a_length_equal_to_that_of_an_instance_stays_when_the_corner_of_the_seed_is_cut() {
    let mut s = empty();
    let [far, corner, up, from, to] =
        [(0.0, 5.0), (5.0, 5.0), (5.0, 9.0), (0.0, 0.0), (5.0, 1.0)].map(|(x, y)| point(&mut s, x, y));
    let seeds = [line(&mut s, far, corner), line(&mut s, corner, up)];
    let own = line(&mut s, from, to);
    for p in [far, corner, up, from] {
        fix(&mut s, p);
    }
    let (s, _) = repeated(&s, &seeds, row(10.0, 3));
    let second = instance(&s, seeds[0], (2, 1)).expect("the second");
    let equal = condition(G::EqualLength {
        line_a: named(&s.entity(second).name),
        line_b: named(&s.entity(own).name),
    });
    let (s, names) = s.edit(&[equal]).expect("the relation holds");
    let length = |s: &Sketch| (at(s, to) - at(s, from)).length();
    assert!((length(&s) - 5.0).abs() < SOLVED);
    let after = edited(
        &s,
        SketchEdit::Fillet {
            corner: named(&s.point(corner).name),
            radius: 1.0,
        },
    );
    assert!((length(&after) - 5.0).abs() < SOLVED, "{}", length(&after));
    assert!(after.constraint_id(&names[0][0]).is_ok());
}

#[test]
fn what_hangs_on_the_corner_of_an_instance_stays_when_the_corner_of_the_seed_is_cut() {
    let mut s = empty();
    let [far, corner, up, beside] = [(0.0, 5.0), (5.0, 5.0), (5.0, 9.0), (17.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let seeds = [line(&mut s, far, corner), line(&mut s, corner, up)];
    let (s, id) = repeated(&s, &seeds, row(10.0, 4));
    let sharp = |s: &Sketch, k: u32| {
        let steps = Steps::to((k, 1));
        s.points()
            .find(|(_, p)| p.instance.is_some_and(|i| i.of == corner && i.steps == steps))
            .map(|(p, _)| p)
    };
    let name = |p: SketchPointId| s.point(p).name.clone();
    let [second, third] = [2, 3].map(|k| sharp(&s, k).expect("the corner"));
    // A line of the user ends at the corner of the second instance, a dimension is on that of the third.
    let edits = [
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: named(&name(beside)),
                end: named(&name(second)),
            }),
            construction: false,
        },
        dimension(V::VerticalDistance {
            a: named(&name(beside)),
            b: named(&name(third)),
            value: 5.0,
        }),
    ];
    let (s, names) = s.edit(&edits).expect("applies");
    for cut in [
        SketchEdit::Fillet {
            corner: named(&name(corner)),
            radius: 1.0,
        },
        SketchEdit::Chamfer {
            corner: named(&name(corner)),
            first: named(&s.entity(seeds[0]).name),
            size: ChamferSize::Equal { distance: 1.0 },
        },
    ] {
        let after = edited(&s, cut);
        assert_eq!(freedom(&after), freedom(&s));
        assert_eq!(sharp(&after, 2), Some(second));
        assert_eq!(sharp(&after, 3), Some(third));
        assert_eq!(sharp(&after, 4), None, "nothing hangs on the corner of the fourth");
        assert!(after.constraint_id(&names[1][0]).is_ok());
        // It follows the pattern, and goes with what hangs on it.
        let dragged = after
            .drag(&name(corner), Vec3::new(4.0, 6.0, 0.0))
            .expect("the corner follows");
        let step = at(&dragged, second) - at(&dragged, corner);
        assert!(step.coincides(Vec2::new(10.0, 0.0), CONSTRAINT_RESOLUTION), "{step:?}");
        let without = after.remove_entity(&names[0][0]).expect("removes");
        assert_eq!((sharp(&without, 2), sharp(&without, 3)), (None, Some(third)));
        // It opens from its content as it is, and an instance that goes takes the point with it as before.
        let opened = Sketch::from_content(sketch_name(), ground(), after.content()).expect("opens");
        assert_eq!(opened.content(), after.content());
        let fewer = edited(&after, change(&after, kept_row(1), &[]));
        assert_eq!((sharp(&fewer, 2), fewer.pattern(id).made().count()), (None, 0));
        let own = fewer.entity_id(&names[0][0]).expect("the line of the user");
        assert!(fewer.point(fewer.entity(own).geometry.line().end).instance.is_none());
    }
}

#[test]
fn what_hangs_on_the_corner_of_an_instance_of_an_instance_stays_and_goes_with_it() {
    let mut s = empty();
    let [far, corner, up, beside] = [(0.0, 5.0), (5.0, 5.0), (5.0, 9.0), (1.0, 60.0)].map(|(x, y)| point(&mut s, x, y));
    let seeds = [line(&mut s, far, corner), line(&mut s, corner, up)];
    let (s, _) = repeated(&s, &seeds, row(10.0, 3));
    // A column of the second instance, whose third instance has a dimension on its corner.
    let second = seeds.map(|seed| instance(&s, seed, (2, 1)).expect("the second"));
    let column = PatternSpec::Circular {
        axis: PatternAxis::Center(named(&s.point(beside).name)),
        count: 4,
        turn: None,
    };
    let (s, _) = repeated(&s, &second, column);
    let there = instance(&s, second[0], (3, 1)).expect("the third of the second");
    let sharp = s.entity(there).geometry.line().end;
    let between = s.entity(second[0]).geometry.line().end;
    let length = s.point(sharp).position.dist(s.point(beside).position);
    let held = dimension(V::PointPointDistance {
        a: named(&s.point(beside).name),
        b: named(&s.point(sharp).name),
        value: length,
    });
    let (s, names) = s.edit(&[held]).expect("the dimension holds");
    let round = SketchEdit::Fillet {
        corner: named(&s.point(corner).name),
        radius: 1.0,
    };
    let after = edited(&s, round);
    assert_eq!(freedom(&after), freedom(&s));
    assert!(after.has_point(sharp) && after.has_point(between));
    assert!(after.constraint_id(&names[0][0]).is_ok());
    let opened = |s: &Sketch| Sketch::from_content(sketch_name(), ground(), s.content()).expect("opens");
    assert_eq!(opened(&after).content(), after.content());
    // Without the dimension neither the corner there nor the one it is an image of is left.
    let without = after.remove_constraint(&names[0][0]).expect("removes");
    assert!(!without.has_point(sharp) && !without.has_point(between));
    assert_eq!(opened(&without).content(), without.content());
}

#[test]
fn what_hangs_on_a_corner_of_an_instance_of_an_instance_stays_when_the_other_end_is_cut_there() {
    let mut s = empty();
    let places = [(0.0, 0.0), (0.0, 5.0), (5.0, 5.0), (5.0, 9.0), (1.0, 60.0)];
    let [low, far, corner, up, beside] = places.map(|(x, y)| point(&mut s, x, y));
    // The line on the other side of the corner is not repeated.
    let seeds = [line(&mut s, low, far), line(&mut s, far, corner)];
    line(&mut s, corner, up);
    let (s, _) = repeated(&s, &seeds, row(10.0, 3));
    let second = seeds.map(|seed| instance(&s, seed, (2, 1)).expect("the second"));
    let (s, _) = repeated(&s, &second, about(&s, beside, 4, None));
    let there = instance(&s, second[1], (3, 1)).expect("the third of the second");
    let sharp = s.entity(there).geometry.line().end;
    let between = s.entity(second[1]).geometry.line().end;
    let held = dimension(V::PointPointDistance {
        a: named(&s.point(beside).name),
        b: named(&s.point(sharp).name),
        value: s.point(sharp).position.dist(s.point(beside).position),
    });
    let (s, names) = s.edit(&[held]).expect("the dimension holds");
    // The corner is rounded, which shortens the line in every instance, and the dimension stays on the sharp one.
    let round = |corner: SketchPointId, s: &Sketch| SketchEdit::Fillet {
        corner: named(&s.point(corner).name),
        radius: 1.0,
    };
    let s = edited(&s, round(corner, &s));
    assert!(s.has_point(sharp) && s.has_point(between));
    // The other end of its line is cut in the second instance alone, which makes the line there one of the user.
    let other = s.entity(second[1]).geometry.line().start;
    let after = edited(&s, round(other, &s));
    assert!(!after.has_entity(second[1]), "the line there is the user's");
    assert!(after.has_point(sharp) && after.has_point(between));
    assert!(after.constraint_id(&names[0][0]).is_ok(), "the dimension stays");
    assert_eq!(freedom(&after), freedom(&s));
    let opened = |s: &Sketch| Sketch::from_content(sketch_name(), ground(), s.content()).expect("opens");
    assert_eq!(opened(&after).content(), after.content());
    // Cut in two there, it still has the corner beyond its end.
    let end = s.entity(second[1]).geometry.line().end;
    let is_own = |g: &EntityGeometry<SketchPointId>| matches!(g, EntityGeometry::Line(l) if l.end == end);
    let own = after.entities().find(|(_, e)| is_own(&e.geometry));
    let split = SketchEdit::Split {
        entity: named(&own.expect("the line of the user").1.name),
        at: SplitPlace::Nearest(Vec3::new(12.5, 5.0, 0.0)),
    };
    let halves = edited(&after, split);
    assert!(
        halves.constraint_id(&names[0][0]).is_ok(),
        "the dimension stays on the halves"
    );
    // Without the dimension the corner there goes. The one it repeats is held on the line of the user since, and goes
    // with that relation.
    let without = after.remove_constraint(&names[0][0]).expect("removes");
    assert!(!without.has_point(sharp) && without.has_point(between));
    let constraints = without.constraints().map(|(_, c)| c);
    let holding: Vec<Name> = constraints
        .filter(|c| c.constraint.points().contains(&between))
        .map(|c| c.name.clone())
        .collect();
    assert_eq!(holding.len(), 1, "one relation holds it: {holding:?}");
    let bare = without.remove_constraint(&holding[0]).expect("removes");
    assert!(!bare.has_point(between));
    assert_eq!(opened(&without).content(), without.content());
}

#[test]
fn what_hangs_on_a_cut_corner_of_an_instance_of_an_instance_stays_while_corner_by_corner_is_cut() {
    // The upright line of a step, repeated in a row, and the second one about a point. The step of the row starts at
    // the start of its first seed: at the corner where the line below is no seed, so that the end of the step stands
    // for the corner of the second instance. Of the last case the corner on top is that of the second instance alone.
    for (seeds_from, on_top) in [(0, 1), (1, 1), (0, 2), (1, 2)] {
        let mut s = empty();
        let places = [(0.0, 5.0), (5.0, 5.0), (5.0, 19.0), (12.0, 19.0), (1.0, 60.0)];
        let [far, corner, top, end, beside] = places.map(|(x, y)| point(&mut s, x, y));
        let lines = [(far, corner), (corner, top), (top, end)].map(|(a, b)| line(&mut s, a, b));
        let (s, _) = repeated(&s, &lines[seeds_from..], row(20.0, 3));
        let second = instance(&s, lines[1], (2, 1)).expect("the second");
        let (s, _) = repeated(&s, &[second], about(&s, beside, 4, None));
        let there = instance(&s, second, (2, 1)).expect("the second of the second");
        let sharp = s.entity(there).geometry.line().start;
        let held = dimension(V::PointPointDistance {
            a: named(&s.point(beside).name),
            b: named(&s.point(sharp).name),
            value: (at(&s, sharp) - at(&s, beside)).length(),
        });
        let (s, names) = s.edit(&[held]).expect("the dimension holds");
        let stays = |s: &Sketch, case: &str| {
            assert!(s.constraint_id(&names[0][0]).is_ok(), "{seeds_from}, {on_top}: {case}");
            let opened = Sketch::from_content(sketch_name(), ground(), s.content()).expect("opens");
            assert_eq!(opened.content(), s.content(), "{seeds_from}, {on_top}: {case}");
        };
        let below = edited(&s, uneven_chamfer(&s, corner, lines[1]));
        stays(&below, "the corner below");
        assert_eq!(freedom(&below), freedom(&s));
        let (first, corner) = match on_top {
            1 => (lines[1], top),
            _ => (second, below.entity(second).geometry.line().end),
        };
        let both = edited(&below, uneven_chamfer(&below, corner, first));
        stays(&both, "the corner on top");
        assert_eq!(freedom(&both), freedom(&s));
    }
}

/// The chamfer that cuts 2 off `first` and 1.5 off the other segment at `corner`.
fn uneven_chamfer(s: &Sketch, corner: SketchPointId, first: EntityId) -> SketchEdit {
    SketchEdit::Chamfer {
        corner: named(&s.point(corner).name),
        first: named(&s.entity(first).name),
        size: ChamferSize::Distances {
            first: 2.0,
            second: 1.5,
        },
    }
}

#[test]
fn the_cut_corner_of_an_instance_stays_cut_when_the_pattern_goes() {
    let mut s = empty();
    let [far, corner, up] = [(0.0, 5.0), (5.0, 5.0), (5.0, 19.0)].map(|(x, y)| point(&mut s, x, y));
    let seeds = [line(&mut s, far, corner), line(&mut s, corner, up)];
    let (s, id) = repeated(&s, &seeds, row(20.0, 3));
    let third = instance(&s, seeds[0], (3, 1)).expect("the third");
    let there = s.entity(third).geometry.line().end;
    let cut = edited(&s, uneven_chamfer(&s, there, third));
    let place = at(&cut, there);
    let relations = cut
        .constraints()
        .filter(|(_, c)| c.constraint.points().contains(&there));
    let names: Vec<Name> = relations.map(|(_, c)| c.name.clone()).collect();
    assert_eq!(
        names.len(),
        4,
        "on both lines, and a distance to each end of the chamfer"
    );
    let without = seeds.map(|seed| SketchEdit::RemoveEntity {
        entity: named(&cut.entity(seed).name),
    });
    let (left, _) = cut.edit(&without).expect("the seeds go");
    assert!(!left.patterns().any(|(pattern, _)| pattern == id));
    for name in &names {
        let held = &left
            .constraint(left.constraint_id(name).expect("the relation stays"))
            .constraint;
        let corner = held.points()[0];
        assert!(left.point(corner).instance.is_none(), "a point of the user");
        assert!(at(&left, corner).coincides(place, SOLVED));
    }
    assert_eq!(read_again(&left).content(), left.content());
}

#[test]
fn the_corner_of_a_seed_at_a_point_of_an_instance_follows_what_it_repeats_when_it_is_cut() {
    // The seed ends at the image of the end of another line, which was a seed once: that image is the corner.
    let mut s = empty();
    let [from, other] = [(0.0, 5.0), (8.0, 11.0)].map(|(x, y)| point(&mut s, x, y));
    let free = point(&mut s, 30.0, 9.0);
    let [along, back] = [line(&mut s, from, free), line(&mut s, free, other)];
    let (s, id) = repeated(&s, &[along, back], row(20.0, 4));
    let far = instance(&s, back, (2, 1)).expect("the second");
    let image = s.entity(far).geometry.line().end;
    let joined = edited(
        &s,
        SketchEdit::MergePoints {
            keep: named(&s.point(image).name),
            remove: named(&s.point(free).name),
        },
    );
    let (_, pattern) = joined.patterns().next().expect("the pattern");
    let alone = edited(
        &joined,
        SketchEdit::SetPattern {
            pattern: named(&pattern.name),
            seeds: refs(&joined, &[along]),
            layout: kept_row(4),
            expressions: Default::default(),
            skipped: vec![(2, 1)],
        },
    );
    assert_eq!(alone.entity(along).geometry.line().end, image);
    // A dimension on the end of the third instance, which is the image of that corner.
    let third = instance(&alone, along, (3, 1)).expect("the third");
    let hung = alone.entity(third).geometry.line().end;
    let held = dimension(V::PointPointDistance {
        a: named(&alone.point(from).name),
        b: named(&alone.point(hung).name),
        value: (at(&alone, hung) - at(&alone, from)).length(),
    });
    let (alone, names) = alone.edit(&[held]).expect("the dimension holds");
    let cut = edited(&alone, uneven_chamfer(&alone, image, along));
    assert_eq!(freedom(&cut), freedom(&alone));
    assert!(cut.has_point(image) && cut.has_point(hung));
    assert!(cut.constraint_id(&names[0][0]).is_ok());
    let step = |s: &Sketch| at(s, image) - at(s, other);
    assert!(step(&cut).coincides(step(&alone), SOLVED));
    let dragged = cut
        .drag(&cut.point(other).name, Vec3::new(6.0, 14.0, 0.0))
        .expect("it is free");
    assert!(step(&dragged).coincides(Vec2::new(20.0, 0.0), SOLVED));
    assert_eq!(cut.pattern(id).seeds, [along]);
    assert_eq!(read_again(&cut).content(), cut.content());
    // The chamfer is cut where it meets the other line: it joins the two lines no more, and what it was cut by stays.
    let end = cut.entity(back).geometry.line().start;
    let relations: Vec<Name> = cut.constraints().map(|(_, c)| c.name.clone()).collect();
    let twice = edited(
        &cut,
        SketchEdit::Fillet {
            corner: named(&cut.point(end).name),
            radius: 0.05,
        },
    );
    assert_eq!(freedom(&twice), freedom(&cut));
    for name in relations {
        assert!(twice.constraint_id(&name).is_ok(), "{name:?} stays");
    }
}

#[test]
fn what_a_cut_corner_repeats_stays_when_only_an_instance_ended_there() {
    // Once around in two: the seed ends at the image of a point, and its instance at the point itself, on which nothing
    // else stands. Another line makes the image a corner.
    let mut s = empty();
    let center = s.origin();
    let [from, other, free, aside] =
        [(-6.0, 9.0), (12.0, -2.0), (-11.0, 3.0), (-20.0, 14.0)].map(|(x, y)| point(&mut s, x, y));
    let [along, back] = [line(&mut s, from, free), line(&mut s, free, other)];
    let layout = about(&s, center, 2, None);
    let (s, id) = repeated(&s, &[along, back], layout);
    let across = instance(&s, back, (2, 1)).expect("the second");
    let image = s.entity(across).geometry.line().end;
    let mut joined = edited(
        &s,
        SketchEdit::MergePoints {
            keep: named(&s.point(image).name),
            remove: named(&s.point(free).name),
        },
    );
    let beside = line(&mut joined, image, aside);
    let alone = edited(
        &joined,
        SketchEdit::RemoveEntity {
            entity: named(&joined.entity(back).name),
        },
    );
    let second = instance(&alone, along, (2, 1)).expect("the second");
    assert_eq!(alone.entity(along).geometry.line().end, image);
    assert_eq!(alone.entity(second).geometry.line().end, other);
    let cut = edited(&alone, uneven_chamfer(&alone, image, along));
    // The chamfer leaves the seed and the instance ends of their own; the corner still repeats the point.
    assert!(cut.has_point(image) && cut.has_point(other));
    assert_ne!(cut.entity(second).geometry.line().end, other);
    assert_eq!(freedom(&cut), freedom(&alone));
    assert!(at(&cut, image).coincides(at(&alone, image), SOLVED));
    assert_eq!(read_again(&cut).content(), cut.content());
    let dragged = cut
        .drag(&cut.point(aside).name, Vec3::new(-24.0, 10.0, 0.0))
        .expect("it is free");
    assert!((at(&dragged, image) + at(&dragged, other)).coincides(at(&dragged, center) * 2.0, SOLVED));
    // Without the pattern the corner is the user's, and what only it repeated goes.
    let name = cut.pattern(id).name.clone();
    let ended = edited(&cut, SketchEdit::RemovePattern { pattern: named(&name) });
    assert!(!ended.has_point(image) && !ended.has_point(other));
    assert_eq!(freedom(&ended), freedom(&cut));
    for entity in [along, beside] {
        assert!(ended.has_entity(entity));
    }
}

#[test]
fn an_image_that_a_point_going_with_its_seed_held_becomes_the_users_at_once() {
    // Four about the origin. The image of the start of the second seed after a quarter turn lies on the first one by a
    // relation, and a line of the user ends at its image after three quarters.
    let mut s = empty();
    let center = s.origin();
    let [near, far, from, to, aside] =
        [(5.0, 0.0), (30.0, 0.0), (0.0, -12.0), (6.0, -20.0), (-25.0, 9.0)].map(|(x, y)| point(&mut s, x, y));
    let [along, second] = [line(&mut s, near, far), line(&mut s, from, to)];
    let layout = about(&s, center, 4, None);
    let (mut s, _) = repeated(&s, &[along, second], layout);
    let start = |s: &Sketch, k: u32| {
        let copy = instance(s, second, (k, 1)).expect("an instance");
        s.entity(copy).geometry.line().start
    };
    let [on_it, hung] = [start(&s, 2), start(&s, 4)];
    let mine = line(&mut s, hung, aside);
    let held = condition(G::PointOnCurve {
        point: named(&s.point(on_it).name),
        curve: named(&s.entity(along).name),
    });
    let (s, _) = s.edit(&[held]).expect("it lies there");
    let without = edited(
        &s,
        SketchEdit::RemoveEntity {
            entity: named(&s.entity(second).name),
        },
    );
    // Without the second seed nothing repeats its start any more, whatever was said of an image of it.
    assert!(!without.has_point(on_it) && !without.has_point(hung) && !without.has_point(from));
    let end = without.entity(mine).geometry.line().start;
    assert!(without.point(end).instance.is_none());
    assert!(at(&without, end).coincides(Vec2::new(-12.0, 0.0), SOLVED));
    assert_eq!(read_again(&without).content(), without.content());
}

#[test]
fn what_hangs_on_a_line_of_an_instance_of_an_instance_stays_when_that_becomes_the_users() {
    let mut s = empty();
    let [far, corner, up, beside] = [(0.0, 5.0), (5.0, 5.0), (5.0, 9.0), (1.0, 60.0)].map(|(x, y)| point(&mut s, x, y));
    let loose = point(&mut s, -20.0, 30.0);
    let seeds = [line(&mut s, far, corner), line(&mut s, corner, up)];
    let (s, _) = repeated(&s, &seeds, row(10.0, 3));
    // The second instance again about a point, and of its third instance there one more row.
    let second = seeds.map(|seed| instance(&s, seed, (2, 1)).expect("the second"));
    let (s, _) = repeated(&s, &second, about(&s, beside, 4, None));
    let there = instance(&s, second[0], (3, 1)).expect("the third of the second");
    let (s, _) = repeated(&s, &[there], row(7.0, 2));
    let last = instance(&s, there, (2, 1)).expect("the second of the third of the second");
    // A point on each of the two lines.
    let on = |line: EntityId| {
        condition(G::PointOnCurve {
            point: named(&s.point(loose).name),
            curve: named(&s.entity(line).name),
        })
    };
    for held in [there, last] {
        let (s, names) = s.edit(&[on(held)]).expect("the point goes onto the line");
        let corner = s.entity(second[0]).geometry.line().end;
        for cut in [
            SketchEdit::Fillet {
                corner: named(&s.point(corner).name),
                radius: 1.0,
            },
            SketchEdit::Split {
                entity: named(&s.entity(second[0]).name),
                at: SplitPlace::Nearest(s.point(corner).position - Vec3::new(2.0, 0.0, 0.0)),
            },
        ] {
            let after = edited(&s, cut.clone());
            assert!(after.constraint_id(&names[0][0]).is_ok(), "{cut:?}");
            let line = after.point(loose).position;
            assert!(
                line.coincides(s.point(loose).position, CONSTRAINT_RESOLUTION),
                "{cut:?}: {line:?}"
            );
            let opened = Sketch::from_content(sketch_name(), ground(), after.content()).expect("opens");
            assert_eq!(opened.content(), after.content());
        }
    }
}

#[test]
fn a_pattern_of_instances_repeats_the_pieces_of_what_a_seed_is_cut_into() {
    let mut s = empty();
    let (seed, _) = slanted(&mut s);
    let (once, first) = repeated(&s, &[seed], row(10.0, 3));
    let copy = instance(&once, seed, (2, 1)).expect("a line");
    let (twice, second) = repeated(&once, &[copy], about(&once, once.origin(), 4, None));
    let there = instance(&twice, copy, (3, 1)).expect("the copy of the copy");
    let (thrice, third) = repeated(&twice, &[there], row(7.0, 2));
    let line = thrice.entity(seed).geometry.line();
    let split = SketchEdit::Split {
        entity: named(&thrice.entity(seed).name),
        at: SplitPlace::Nearest((thrice.point(line.start).position + thrice.point(line.end).position) * 0.5),
    };
    let after = edited(&thrice, split);
    for (pattern, count) in [(first, 2), (second, 3), (third, 1)] {
        assert_eq!(
            after.pattern(pattern).seeds.len(),
            2,
            "both pieces are seeds of {pattern:?}"
        );
        let made = after
            .entities()
            .filter(|(_, e)| e.instance.is_some_and(|i| i.pattern == pattern));
        assert_eq!(made.count(), 2 * count);
    }
}

#[test]
fn a_pattern_of_instances_repeats_what_joins_two_seeds_as_well() {
    let mut s = empty();
    let [far, corner, up] = [(0.0, 5.0), (5.0, 5.0), (5.0, 9.0)].map(|(x, y)| point(&mut s, x, y));
    let seeds = [line(&mut s, far, corner), line(&mut s, corner, up)];
    let (s, first) = repeated(&s, &seeds, row(10.0, 3));
    let copies = seeds.map(|seed| instance(&s, seed, (2, 1)).expect("the second"));
    let (s, second) = repeated(&s, &copies, about(&s, s.origin(), 4, None));
    let there = copies.map(|copy| instance(&s, copy, (3, 1)).expect("the third of the second"));
    let (s, third) = repeated(&s, &there, row(7.0, 2));
    let corner = named(&s.point(corner).name);
    let chamfer = SketchEdit::Chamfer {
        corner: corner.clone(),
        first: named(&s.entity(seeds[0]).name),
        size: ChamferSize::Equal { distance: 1.0 },
    };
    for cut in [SketchEdit::Fillet { corner, radius: 1.0 }, chamfer] {
        let after = edited(&s, cut);
        for (pattern, count) in [(first, 2), (second, 3), (third, 1)] {
            assert_eq!(
                after.pattern(pattern).seeds.len(),
                3,
                "the joint is a seed of {pattern:?}"
            );
            let made = after
                .entities()
                .filter(|(_, e)| e.instance.is_some_and(|i| i.pattern == pattern));
            assert_eq!(made.count(), 3 * count);
        }
    }
}

#[test]
fn a_refused_edit_of_an_instance_names_the_instance_and_no_piece_of_it() {
    let mut s = empty();
    let [far, corner, center, mid, end] =
        [(0.0, 0.0), (5.0, 0.0), (8.0, 0.0), (8.0, 3.0), (11.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let side = line(&mut s, far, corner);
    let bow = arc(&mut s, center, corner, mid, end);
    let (after, _) = repeated(&s, &[side, bow], row(20.0, 3));
    let second = [side, bow].map(|seed| instance(&after, seed, (2, 1)).expect("the second"));
    let [line_there, arc_there] = second.map(|e| after.entity(e).name.clone());
    let corner_there = named(&after.point(after.entity(second[0]).geometry.line().end).name);
    let refused = |edits: &[SketchEdit]| after.edit(edits).expect_err("refused");
    let cut = SketchEdit::Chamfer {
        corner: corner_there.clone(),
        first: named(&line_there),
        size: ChamferSize::Equal { distance: 1.0 },
    };
    assert_eq!(refused(&[cut]), SketchError::WrongEntityKind(arc_there));
    let extend = SketchEdit::Extend {
        entity: named(&line_there),
        end: corner_there,
        target: named(&after.entity(side).name),
    };
    assert_eq!(
        refused(std::slice::from_ref(&extend)),
        SketchError::NoIntersection(line_there.clone())
    );
    // Also when an earlier edit of the batch cut the instance.
    let split = SketchEdit::Split {
        entity: named(&line_there),
        at: SplitPlace::Nearest(Vec3::new(22.0, 0.0, 0.0)),
    };
    let away = after.point(far).name.clone();
    let beside = SketchEdit::Split {
        entity: created(0, 0),
        at: SplitPlace::At(named(&away)),
    };
    assert_eq!(
        refused(&[split, beside]),
        SketchError::NotOnEntity {
            point: away,
            entity: line_there
        }
    );
}

#[test]
fn extending_an_arc_of_an_instance_leaves_the_seed_as_it_is() {
    // A quarter about the origin from (10, 0) to (0, 10) and the same 40 on, which goes on to the wall x = 35, 5 to the
    // left of its centre: to (35, √75).
    let mut s = empty();
    let half = 10.0 * std::f64::consts::FRAC_1_SQRT_2;
    let points = [(0.0, 0.0), (10.0, 0.0), (half, half), (0.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
    let seed = arc(&mut s, points[0], points[1], points[2], points[3]);
    let foot = [point(&mut s, 35.0, 0.0), point(&mut s, 35.0, 20.0)];
    let wall = line(&mut s, foot[0], foot[1]);
    let (after, id) = repeated(&s, &[seed], row(40.0, 2));
    let second = instance(&after, seed, (2, 1)).expect("the second arc");
    let end = after.entity(second).geometry.arc().end;
    let name = |e: EntityId| after.entity(e).name.clone();
    let extended = after
        .extend(&name(second), &after.point(end).name, &name(wall))
        .expect("extends");
    for p in points {
        assert!(
            at(&extended, p).coincides(at(&after, p), SOLVED),
            "{:?} moved",
            at(&after, p)
        );
    }
    assert_eq!(extended.pattern(id).taken.len(), 1);
    let (_, own) = extended.entities().last().expect("the arc of the user");
    let own = own.geometry.arc();
    let opening = FRAC_PI_2 + FRAC_PI_6;
    let on_circle = |angle: f64| {
        let (sin, cos) = sin_cos(angle);
        Vec2::new(40.0 + 10.0 * cos, 10.0 * sin)
    };
    assert!(at(&extended, own.start).coincides(on_circle(0.0), SOLVED));
    assert!(at(&extended, own.mid).coincides(on_circle(opening / 2.0), SOLVED));
    assert!(at(&extended, own.end).coincides(on_circle(opening), SOLVED));
}

#[test]
fn extending_a_seed_leaves_its_circle_where_an_instance_of_it_was_cut() {
    // A quarter about the origin from (10, 0) to (0, 10) and the same 40 on, cut in two there, whose second piece ends
    // where the instance does. The quarter goes on to the wall x = −5, 5 to the left of its centre: to (−5, √75).
    let mut s = empty();
    let half = 10.0 * std::f64::consts::FRAC_1_SQRT_2;
    let points = [(0.0, 0.0), (10.0, 0.0), (half, half), (0.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
    let seed = arc(&mut s, points[0], points[1], points[2], points[3]);
    let foot = [point(&mut s, -5.0, 0.0), point(&mut s, -5.0, 20.0)];
    let wall = line(&mut s, foot[0], foot[1]);
    let (s, _) = repeated(&s, &[seed], row(40.0, 2));
    let second = instance(&s, seed, (2, 1)).expect("the second arc");
    let split = SketchEdit::Split {
        entity: named(&s.entity(second).name),
        at: SplitPlace::Nearest(Vec3::new(40.0 + half, half, 0.0)),
    };
    let after = edited(&s, split);
    let name = |e: EntityId| after.entity(e).name.clone();
    let extended = after
        .extend(&name(seed), &after.point(points[3]).name, &name(wall))
        .expect("extends");
    let opening = FRAC_PI_2 + FRAC_PI_6;
    let on_circle = |angle: f64| {
        let (sin, cos) = sin_cos(angle);
        Vec2::new(10.0 * cos, 10.0 * sin)
    };
    let middle = extended.entity(seed).geometry.arc().mid;
    for (p, angle) in [(points[1], 0.0), (middle, opening / 2.0), (points[3], opening)] {
        let (is, want) = (at(&extended, p), on_circle(angle));
        assert!(is.coincides(want, SOLVED), "{is:?} instead of {want:?}");
    }
    assert!(at(&extended, points[0]).coincides(Vec2::ZERO, SOLVED), "the centre");
    for &p in &foot {
        assert!(at(&extended, p).coincides(at(&after, p), SOLVED), "the wall");
    }
    // The piece that ends at the end of the instance goes along with it, its middle halfway.
    let pieces: Vec<_> = extended
        .entities()
        .filter_map(|(_, e)| match &e.geometry {
            EntityGeometry::Arc(piece) if e.instance.is_none() && piece.center != points[0] => Some(piece),
            _ => None,
        })
        .collect();
    assert_eq!(pieces.len(), 2);
    let middles = pieces.iter().map(|piece| at(&extended, piece.mid) - Vec2::X * 40.0);
    let halves = [FRAC_PI_2 / 4.0, (FRAC_PI_2 / 2.0 + opening) / 2.0].map(on_circle);
    for (is, want) in middles.zip(halves) {
        assert!(is.coincides(want, SOLVED), "{is:?} instead of {want:?}");
    }
}

#[test]
fn extending_an_instance_moves_its_end_alone_and_extending_a_seed_every_end() {
    let mut s = empty();
    let (seed, ends) = slanted(&mut s);
    let wall = cutter(&mut s, 29.0);
    let near = cutter(&mut s, 8.5);
    let (after, id) = repeated(&s, &[seed], row(10.0, 3));
    let third = instance(&after, seed, (3, 1)).expect("the third");
    let end = after.entity(third).geometry.line().end;
    let name = |e: EntityId| after.entity(e).name.clone();
    let extended = after
        .extend(&name(third), &after.point(end).name, &name(wall))
        .expect("extends");
    assert_eq!((instances(&extended).len(), extended.pattern(id).taken.len()), (1, 1));
    let (_, own) = extended.entities().last().expect("the line");
    let own = own.geometry.line().clone();
    assert!((at(&extended, own.end).x - 29.0).abs() < SOLVED);
    assert!(extended.has_point(end), "it holds the direction of the line");
    assert_eq!(freedom(&extended), freedom(&after));
    let every = after
        .extend(&name(seed), &after.point(ends[1]).name, &name(near))
        .expect("extends");
    let second = every
        .entity(instance(&every, seed, (2, 1)).expect("the second"))
        .geometry
        .line()
        .end;
    assert!((at(&every, second).x - 18.5).abs() < SOLVED);
}

#[test]
fn a_seed_whose_instances_are_repeated_again_is_extended_along_itself() {
    // The instance of the second pattern makes that of the first one a part of the solve, which would hold back the end
    // of the seed if it began where the end was.
    let mut s = empty();
    let (seed, ends) = slanted(&mut s);
    let near = cutter(&mut s, 8.5);
    let (once, _) = repeated(&s, &[seed], row(20.0, 2));
    let second = instance(&once, seed, (2, 1)).expect("the second");
    let (twice, _) = repeated(&once, &[second], row(40.0, 2));
    let name = |e: EntityId| twice.entity(e).name.clone();
    let extended = twice
        .extend(&name(seed), &twice.point(ends[1]).name, &name(near))
        .expect("extends");
    let (from, was, is) = (at(&twice, ends[0]), at(&twice, ends[1]), at(&extended, ends[1]));
    assert!(at(&extended, ends[0]).coincides(from, SOLVED), "its start stays");
    assert!((is.x - 8.5).abs() < SOLVED);
    assert!(
        (is - from).cross(was - from).abs() < SOLVED,
        "it goes on where it pointed"
    );
    let again = instance(&extended, second, (2, 1)).expect("the instance of the instance");
    let end = extended.entity(again).geometry.line().end;
    assert!(at(&extended, end).coincides(is + Vec2::new(60.0, 0.0), SOLVED));
}

#[test]
fn a_seed_is_extended_in_the_edit_that_removes_another_one() {
    let mut s = empty();
    let (seed, ends) = slanted(&mut s);
    let near = cutter(&mut s, 8.5);
    let others = [point(&mut s, 1.0, 10.0), point(&mut s, 6.0, 12.0)];
    let other = line(&mut s, others[0], others[1]);
    let (after, _) = repeated(&s, &[seed, other], row(20.0, 2));
    let name = |e: EntityId| named(&after.entity(e).name);
    let (both, _) = after
        .edit(&[
            SketchEdit::Extend {
                entity: name(seed),
                end: named(&after.point(ends[1]).name),
                target: name(near),
            },
            SketchEdit::RemoveEntity { entity: name(other) },
        ])
        .expect("both hold");
    assert_eq!(instances(&both).len(), 1);
    let second = instance(&both, seed, (2, 1)).expect("the second");
    let end = both.entity(second).geometry.line().end;
    assert!(at(&both, end).coincides(at(&both, ends[1]) + Vec2::new(20.0, 0.0), SOLVED));
}

#[test]
fn what_is_dimensioned_at_the_middle_of_an_arc_stays_when_the_arc_is_extended() {
    // The quarter from (10, 0) to (0, 10) about the origin goes on to the wall x = −5; its middle, in the sketch or in
    // an instance, is 3 below a point.
    let half = 10.0 * std::f64::consts::FRAC_1_SQRT_2;
    for in_instance in [false, true] {
        let mut s = empty();
        let points = [(0.0, 0.0), (10.0, 0.0), (half, half), (0.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
        let seed = arc(&mut s, points[0], points[1], points[2], points[3]);
        let wall = cutter(&mut s, -5.0);
        let (after, _) = repeated(&s, &[seed], row(40.0, 2));
        let second = instance(&after, seed, (2, 1)).expect("the second arc");
        let of = if in_instance { second } else { seed };
        let middle = after.entity(of).geometry.arc().mid;
        let above = at(&after, middle) + Vec2::new(0.0, 3.0);
        let (held, _) = after
            .edit(&[
                SketchEdit::AddPoint {
                    position: above.with_z(0.0),
                },
                SketchEdit::AddConstraint {
                    constraint: Constraint::Value(V::PointPointDistance {
                        a: named(&after.point(middle).name),
                        b: created(0, 0),
                        value: 3.0,
                    }),
                },
            ])
            .expect("the dimension holds");
        let name = |e: EntityId| held.entity(e).name.clone();
        let extended = held
            .extend(&name(seed), &held.point(points[3]).name, &name(wall))
            .expect("extends");
        for p in [points[0], points[1], middle] {
            assert!(
                at(&extended, p).coincides(at(&held, p), SOLVED),
                "in the instance: {in_instance}"
            );
        }
        let grown = extended.entity(seed).geometry.arc();
        assert_ne!(grown.mid, points[2], "it has a new middle");
        assert!(at(&extended, grown.end).coincides(Vec2::new(-5.0, 5.0 * sqrt(3.0)), SOLVED));
        assert!(at(&extended, grown.mid).coincides(Vec2::new(5.0, 5.0 * sqrt(3.0)), SOLVED));
    }
}

#[test]
fn an_instance_is_no_target_of_its_own_extension() {
    let mut s = empty();
    let (seed, _) = slanted(&mut s);
    let (after, _) = repeated(&s, &[seed], row(10.0, 3));
    let second = after.entity(instance(&after, seed, (2, 1)).expect("the second"));
    let end = after.point(second.geometry.line().end).name.clone();
    let refused = after.extend(&second.name, &end, &second.name).err();
    assert_eq!(refused, Some(SketchError::WrongEntityKind(second.name.clone())));
}

#[test]
fn a_spline_whose_last_leg_is_a_seed_is_trimmed_and_the_seed_goes_or_stays_with_the_end_of_the_leg() {
    let mut s = empty();
    let [center, a, b, c, d, beside, from, to] = [
        (0.0, 40.0),
        (-34.0, 2.0),
        (-50.0, 38.0),
        (-50.0, 50.0),
        (17.0, 33.0),
        (-48.0, 62.0),
        (-30.0, 60.0),
        (-79.0, 65.0),
    ]
    .map(|(x, y)| point(&mut s, x, y));
    let spline = ControlPointSplineEntity {
        points: vec![a, b, c, d],
        degree: 3,
        closed: false,
        knots: None,
    };
    let (chord, along) = (line(&mut s, b, d), line(&mut s, from, to));
    let (s, created) = s
        .edit(&[SketchEdit::AddEntity {
            geometry: EntityGeometry::ControlPointSpline(spline).map(|&p| named(&s.point(p).name)),
            construction: false,
        }])
        .expect("the spline is drawn");
    let spline = s.entity_id(&created[0][0]).expect("the spline");
    let leg = s.leg([c, d]).expect("the leg");
    // The chord and the last leg of the control polygon once more about a point, with a relation on both instances:
    // one of them holds a control point that is cut off with the leg.
    let (repeated, id) = repeated(&s, &[chord, leg], about(&s, center, 2, None));
    let name = |e: EntityId| named(&repeated.entity(e).name);
    let there = |seed: EntityId| name(instance(&repeated, seed, (2, 1)).expect("the second"));
    let relations = [
        condition(G::Symmetric {
            a: named(&repeated.point(b).name),
            b: named(&repeated.point(beside).name),
            line: there(chord),
        }),
        condition(G::Parallel {
            line_a: there(leg),
            line_b: name(along),
        }),
    ];
    let (related, _) = repeated.edit(&relations).expect("they hold");
    let curve = related.entity_curve(spline).expect("valid").expect("a curve");
    let trimmed_at = |share: f64| {
        let pick = curve.curve.eval(share * curve.t1);
        related.trim(&related.entity(spline).name, pick).expect("trims")
    };
    let trimmed = trimmed_at(0.9);
    assert!(!trimmed.has_entity(leg), "a leg of the end that is gone");
    assert_eq!(trimmed.pattern(id).seeds, [chord], "the pattern goes on without it");
    assert_eq!(instances(&trimmed).len(), 1);
    // The end is left: its leg goes on, shorter, and so does its instance with the relation on it.
    let trimmed = trimmed_at(0.1);
    let short = trimmed.entity(leg).geometry.line();
    assert!(short.start == d || short.end == d);
    assert_eq!(trimmed.pattern(id).seeds, [chord, leg], "the pattern goes on with it");
    assert_eq!(instances(&trimmed).len(), 2);
    for (_, relation) in related.constraints() {
        assert!(
            trimmed.object(&relation.name).is_ok(),
            "{:?} holds on",
            relation.constraint
        );
    }
}

#[test]
fn an_instance_of_a_spline_with_handles_is_split_where_it_is_and_nothing_else_moves() {
    let mut s = empty();
    let [a, b, c, out, back] =
        [(0.0, 0.0), (6.0, 5.0), (14.0, 1.0), (3.0, 6.0), (10.0, -4.0)].map(|(x, y)| point(&mut s, x, y));
    let spline = InterpolatingSplineEntity {
        points: vec![a, b, c],
        ends: CubicEnds::Open([Some(out), Some(back)]),
        nodes: None,
    };
    let seed = entity(&mut s, EntityGeometry::InterpolatingSpline(spline));
    let (after, _) = repeated(&s, &[seed], row(20.0, 3));
    let second = instance(&after, seed, (2, 1)).expect("the second");
    let curve = |s: &Sketch, e: EntityId| s.entity_curve(e).expect("valid").expect("a curve");
    let whole = curve(&after, second);
    let split = SketchEdit::Split {
        entity: named(&after.entity(second).name),
        at: SplitPlace::Nearest(whole.curve.eval(0.3 * whole.t1)),
    };
    let (split, created) = after.edit(&[split]).expect("splits");
    let pieces: Vec<EntityId> = entities(&split, &created[0])
        .into_iter()
        .filter(|&e| matches!(split.entity(e).geometry, EntityGeometry::InterpolatingSpline(_)))
        .collect();
    assert_eq!(pieces.len(), 2);
    for piece in pieces {
        let piece = curve(&split, piece);
        for k in 0..=8 {
            let place = piece.curve.eval(piece.t0 + (piece.t1 - piece.t0) * f64::from(k) / 8.0);
            let (_, gap) = whole.curve.project(place, whole.t0, whole.t1);
            assert!(gap < LINEAR_RESOLUTION, "the piece lies {gap} off the instance");
        }
    }
    for (id, p) in after.points().filter(|(id, _)| split.has_point(*id)) {
        let moved = p.position.dist(split.point(id).position);
        assert!(moved < SOLVED, "{:?} moved by {moved}", p.name);
    }
}

#[test]
fn deleting_in_an_instance_skips_it_and_deleting_seeds_ends_in_the_pattern() {
    let mut s = empty();
    let (seed, ends) = slanted(&mut s);
    let c = point(&mut s, 3.0, 8.0);
    let round = circle(&mut s, c, 1.0);
    let (after, id) = repeated(&s, &[seed, round], row(10.0, 3));
    let second = instance(&after, seed, (2, 1)).expect("the second");
    let by_entity = after.remove_entity(&after.entity(second).name).expect("removes");
    assert_eq!(
        (instances(&by_entity).len(), by_entity.pattern(id).skipped.len()),
        (2, 1)
    );
    let corner = after.entity(second).geometry.line().end;
    let by_point = edited(
        &after,
        SketchEdit::RemovePoint {
            point: named(&after.point(corner).name),
        },
    );
    assert_eq!(by_point.content(), by_entity.content());
    // Of the seeds one after the other; all at once with instances among them.
    let one = after.remove_entity(&after.entity(seed).name).expect("removes");
    assert_eq!((instances(&one).len(), one.pattern(id).seeds.clone()), (2, vec![round]));
    assert!(!one.has_point(ends[1]));
    let none = one.remove_entity(&one.entity(round).name).expect("removes");
    assert_eq!((none.patterns().count(), instances(&none).len()), (0, 0));
    assert_eq!(none.entities().count(), 0, "the step went with its pattern");
    assert_eq!(none.constraints().count(), 0);
    let every = [seed, second, round].map(|e| SketchEdit::RemoveEntity {
        entity: named(&after.entity(e).name),
    });
    let (at_once, _) = after.edit(&every).expect("removes");
    assert_eq!((at_once.patterns().count(), at_once.entities().count()), (0, 0));
}

#[test]
fn without_its_step_or_its_centre_the_pattern_goes_and_the_seeds_stay() {
    let mut s = empty();
    let (seed, _) = slanted(&mut s);
    let center = point(&mut s, -9.0, 0.0);
    let ring = circle(&mut s, center, 1.0);
    let (row_of, id) = repeated(&s, &[seed], row(10.0, 3));
    let step = *row_of.pattern(id).layout.steps().next().expect("the step");
    let (turned, _) = repeated(&s, &[seed], about(&s, center, 3, None));
    let name = |s: &Sketch, e: EntityId| s.entity(e).name.clone();
    let removed = |s: &Sketch, id: PatternId| {
        edited(
            s,
            SketchEdit::RemovePattern {
                pattern: named(&s.pattern(id).name),
            },
        )
    };
    let without_step = row_of.remove_entity(&name(&row_of, step)).expect("removes");
    let without_center = edited(
        &turned,
        SketchEdit::RemovePoint {
            point: named(&turned.point(center).name),
        },
    );
    for (left, others) in [(without_step, 1), (removed(&row_of, id), 1), (without_center, 0)] {
        assert_eq!((left.patterns().count(), instances(&left).len()), (0, 0));
        assert!(left.has_entity(seed));
        assert_eq!(
            left.entities().count(),
            1 + others,
            "the seed and the circle about the centre"
        );
        assert!(left.points().all(|(_, p)| p.instance.is_none()));
    }
    // The circle about the centre goes without the pattern: its centre stays, which the pattern is about.
    let still = turned.remove_entity(&name(&turned, ring)).expect("removes");
    assert_eq!((still.patterns().count(), instances(&still).len()), (1, 2));
}

#[test]
fn a_merge_puts_a_free_point_on_an_instance_and_two_that_follow_are_refused() {
    let mut s = empty();
    let (seed, ends) = slanted(&mut s);
    let far = [point(&mut s, 12.0, 20.0), point(&mut s, 30.0, 20.0)];
    let mine = line(&mut s, far[0], far[1]);
    let (after, _) = repeated(&s, &[seed], row(10.0, 3));
    let end = |k: u32| {
        after
            .entity(instance(&after, seed, (k, 1)).expect("a line"))
            .geometry
            .line()
            .end
    };
    let merge = |keep: SketchPointId, remove: SketchPointId| {
        let of = |p: SketchPointId| named(&after.point(p).name);
        after.edit(&[SketchEdit::MergePoints {
            keep: of(keep),
            remove: of(remove),
        }])
    };
    for (keep, remove) in [(end(2), far[0]), (far[0], end(2))] {
        let (merged, _) = merge(keep, remove).expect("merges");
        assert_eq!(
            merged.entity(mine).geometry.line().start,
            end(2),
            "the point of the instance stays"
        );
    }
    let name = |p: SketchPointId| after.point(p).name.clone();
    assert_eq!(merge(end(2), end(3)).err(), Some(SketchError::Degenerate(name(end(3)))));
    assert_eq!(
        merge(ends[1], end(3)).err(),
        Some(SketchError::Degenerate(name(end(3))))
    );
    assert_eq!(
        merge(after.origin(), end(3)).err(),
        Some(SketchError::FollowsSeed(name(end(3))))
    );
}

#[test]
fn a_pattern_of_instances_follows_both() {
    let mut s = empty();
    let (seed, _) = slanted(&mut s);
    let (once, first) = repeated(&s, &[seed], row(10.0, 3));
    let copies: Vec<EntityId> = [2, 3]
        .iter()
        .map(|&k| instance(&once, seed, (k, 1)).expect("a line"))
        .collect();
    let up = PatternSpec::Linear {
        first: PatternDirection {
            step: StepSpec::New(LinearStep {
                along: None,
                reverse: true,
                distance: 7.0,
            }),
            spacing: Spacing::Step,
            count: 2,
        },
        second: None,
    };
    let (twice, second) = repeated(&once, &copies, up);
    assert_eq!(instances(&twice).len(), 4);
    let copy = instance(&twice, copies[1], (2, 1)).expect("the copy of the copy");
    assert_moved(&twice, seed, copy, &Motion2::translation(Vec2::new(20.0 - 7.0, 0.0)));
    let dragged = twice
        .drag(
            &twice.point(twice.entity(seed).geometry.line().end).name,
            Vec3::new(6.0, 9.0, 0.0),
        )
        .expect("drags");
    assert_moved(&dragged, seed, copy, &Motion2::translation(Vec2::new(13.0, 0.0)));
    // Where the first is made smaller, the second loses a seed.
    let smaller = SketchEdit::SetPattern {
        pattern: named(&twice.pattern(first).name),
        seeds: refs(&twice, &[seed]),
        layout: kept_row(2),
        expressions: Default::default(),
        skipped: Vec::new(),
    };
    let smaller = edited(&twice, smaller);
    assert_eq!(
        (smaller.pattern(second).seeds.clone(), instances(&smaller).len()),
        (vec![copies[0]], 2)
    );
    // The first cannot repeat what the second made of it.
    let circle = SketchEdit::SetPattern {
        pattern: named(&twice.pattern(first).name),
        seeds: refs(&twice, &[copy]),
        layout: kept_row(2),
        expressions: Default::default(),
        skipped: Vec::new(),
    };
    let name = twice.entity(copy).name.clone();
    assert_eq!(twice.edit(&[circle]).err(), Some(SketchError::PatternOfItself(name)));
}

#[test]
fn a_refused_change_of_a_pattern_names_what_holds_an_instance() {
    let mut s = empty();
    let (seed, _) = slanted(&mut s);
    let (s, _) = repeated(&s, &[seed], row(20.0, 2));
    // The step ends at the start of the instance, and a new step takes that point with it.
    let end = |entity: EntityId| s.point(s.entity(entity).geometry.line().end).name.clone();
    let of_the_instance = instance(&s, seed, (2, 1)).expect("the instance");
    let hold = |point: Name| SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(G::Fix { point: named(&point) }),
    };
    let (s, held) = s
        .edit(&[hold(end(seed)), hold(end(of_the_instance))])
        .expect("both lie there");
    let refused = s.edit(&[change(&s, row(30.0, 2), &[])]);
    let Err(SketchError::Against(names)) = refused else {
        panic!("{refused:?}");
    };
    assert!(names.contains(&held[1][0]), "the instance is held: {names:?}");
    assert!(names.iter().all(|name| s.object(name).is_ok()), "{names:?}");
}

#[test]
fn a_step_on_an_instance_of_its_own_is_refused() {
    let mut s = empty();
    let (seed, _) = slanted(&mut s);
    let (after, id) = repeated(&s, &[seed], row(10.0, 3));
    let step = *after.pattern(id).layout.steps().next().expect("the step");
    let end = after
        .entity(instance(&after, seed, (3, 1)).expect("a line"))
        .geometry
        .line()
        .end;
    let merge = SketchEdit::MergePoints {
        keep: named(&after.point(end).name),
        remove: named(&after.point(after.entity(step).geometry.line().end).name),
    };
    let circle = SketchError::PatternOfItself(after.pattern(id).name.clone());
    assert_eq!(after.edit(&[merge]).err(), Some(circle));
}

#[test]
fn what_cannot_be_repeated_is_refused_with_its_reason() {
    let mut s = empty();
    let (seed, _) = slanted(&mut s);
    let c = point(&mut s, 0.0, 9.0);
    let round = circle(&mut s, c, 2.0);
    let (s, _) = s.edit(&[]).expect("solves");
    let refused = |layout: PatternSpec<SketchRef, SketchRef>| s.edit(&[add(&s, &[seed], layout)]).err();
    let count = |count: u64| SketchError::InstanceCount {
        count,
        limit: MAX_PATTERN_INSTANCES,
    };
    assert_eq!(refused(row(10.0, 0)), Some(count(0)));
    assert_eq!(refused(row(10.0, 1001)), Some(count(1001)));
    let grid = PatternSpec::Linear {
        first: direction(10.0, 100),
        second: Some(direction(10.0, 11)),
    };
    assert_eq!(refused(grid), Some(count(1100)));
    let along = PatternSpec::Linear {
        first: PatternDirection {
            step: StepSpec::New(LinearStep {
                along: Some(named(&s.entity(round).name)),
                reverse: false,
                distance: 10.0,
            }),
            spacing: Spacing::Step,
            count: 3,
        },
        second: None,
    };
    let name = |e: EntityId| s.entity(e).name.clone();
    assert_eq!(refused(along), Some(SketchError::WrongEntityKind(name(round))));
    for distance in [0.0, -3.0, 1e-7] {
        assert_eq!(
            refused(row(distance, 3)),
            Some(SketchError::OutOfRange(crate::ValueRange::Positive))
        );
    }
    for angle in [0.0, TAU, 1e-9] {
        let range = crate::ValueRange::BelowFullTurn;
        assert_eq!(
            refused(about(&s, c, 3, Some(angle))),
            Some(SketchError::OutOfRange(range))
        );
    }
    // Every point of a circle about the centre lies on it: a step has nowhere to start, a full turn needs none.
    let on_center = |angle| s.edit(&[add(&s, &[round], about(&s, c, 3, angle))]);
    assert_eq!(
        on_center(Some(1.0)).err(),
        Some(SketchError::Degenerate(s.point(c).name.clone()))
    );
    let (rings, _) = on_center(None).expect("three circles on each other");
    assert_eq!(rings.regions().expect("regions").len(), 1);
    let skip_seed = SketchEdit::AddPattern {
        seeds: refs(&s, &[seed]),
        layout: row(10.0, 3),
        expressions: Default::default(),
        skipped: vec![(1, 1)],
    };
    assert_eq!(s.edit(&[skip_seed]).err(), Some(SketchError::SkipSeed));
}

#[test]
fn a_step_is_not_cut_and_what_only_the_seed_takes_is_refused_on_an_instance() {
    let mut s = empty();
    let kinds = of_every_kind(&mut s);
    let through = kinds
        .iter()
        .find(|(kind, _)| *kind == "spline through points")
        .expect("a spline")
        .1;
    let seeds = [kinds[1].1, through];
    let (after, id) = repeated(&s, &seeds, row(100.0, 3));
    let name = |e: EntityId| after.entity(e).name.clone();
    let step = *after.pattern(id).layout.steps().next().expect("the step");
    let place = SplitPlace::Nearest(Vec3::new(50.0, 1.0, 0.0));
    assert_eq!(
        after.split(&name(step), place).err(),
        Some(SketchError::StepOfPattern(name(step)))
    );
    let copy = name(instance(&after, through, (2, 1)).expect("the spline"));
    let near = Vec3::new(115.0, 45.0, 0.0);
    let end = after
        .entity(instance(&after, through, (2, 1)).expect("the spline"))
        .geometry
        .ends()
        .expect("open")
        .1;
    for edit in [
        SketchEdit::InsertSplinePoint {
            entity: named(&copy),
            near,
        },
        SketchEdit::ConvertSpline { entity: named(&copy) },
        SketchEdit::ShowHandle {
            entity: named(&copy),
            end: named(&after.point(end).name),
        },
    ] {
        assert_eq!(after.edit(&[edit]).err(), Some(SketchError::FollowsSeed(copy.clone())));
    }
    // On the seed every instance takes the new form.
    let (converted, _) = after
        .edit(&[SketchEdit::ConvertSpline {
            entity: named(&name(through)),
        }])
        .expect("converts");
    for k in [2, 3] {
        let e = instance(&converted, through, (k, 1)).expect("the spline");
        assert!(matches!(
            converted.entity(e).geometry,
            EntityGeometry::ControlPointSpline(_)
        ));
        assert_moved(
            &converted,
            through,
            e,
            &Motion2::translation(Vec2::X * (100.0 * f64::from(k - 1))),
        );
    }
}

#[test]
fn a_change_of_the_layout_draws_a_step_or_takes_one_away() {
    let mut s = empty();
    let (seed, _) = slanted(&mut s);
    let center = s.origin();
    let (after, id) = repeated(&s, &[seed], row(10.0, 3));
    let grid = PatternSpec::Linear {
        first: PatternDirection {
            step: StepSpec::Kept,
            spacing: Spacing::Whole,
            count: 5,
        },
        second: Some(direction(20.0, 2)),
    };
    let (gridded, created) = after.edit(&[change(&after, grid, &[(5, 2)])]).expect("changes");
    assert_eq!(
        created[0].len(),
        4,
        "the second step, its end, its direction and its length"
    );
    assert_eq!(instances(&gridded).len(), 5 * 2 - 1 - 1);
    let copy = instance(&gridded, seed, (3, 2)).expect("in the second row");
    assert_moved(&gridded, seed, copy, &Motion2::translation(Vec2::new(5.0, 20.0)));
    let back = edited(&gridded, change(&gridded, kept_row(3), &[]));
    assert_eq!(back.entities().count(), after.entities().count());
    assert_eq!(back.constraints().count(), after.constraints().count());
    // About a point: from the full turn to a step and back; never from one kind to the other.
    let (ring, of_ring) = repeated(&s, &[seed], about(&s, center, 4, None));
    let quarter = edited(&ring, change(&ring, about(&ring, center, 3, Some(FRAC_PI_3)), &[]));
    let copy = instance(&quarter, seed, (3, 1)).expect("the third");
    assert_moved(
        &quarter,
        seed,
        copy,
        &Motion2::rotation_about(Vec2::ZERO, 2.0 * FRAC_PI_3),
    );
    let full = edited(&quarter, change(&quarter, about(&quarter, center, 4, None), &[]));
    assert_eq!(full.entities().count(), ring.entities().count());
    let copy = instance(&full, seed, (2, 1)).expect("the second");
    assert_moved(&full, seed, copy, &Motion2::rotation_about(Vec2::ZERO, FRAC_PI_2));
    let wrong = |s: &Sketch, id: PatternId, layout| {
        s.edit(&[change(s, layout, &[])]).err() == Some(SketchError::WrongEntityKind(s.pattern(id).name.clone()))
    };
    assert!(wrong(&after, id, about(&after, center, 3, None)));
    assert!(wrong(&ring, of_ring, row(10.0, 3)));
}

#[test]
fn a_pattern_comes_back_from_its_content_and_goes_on_the_same() {
    let mut s = empty();
    let c = point(&mut s, 1.0, -2.0);
    fix(&mut s, c);
    let p = [(20.0, 0.0), (26.0, 3.0), (18.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
    let tooth = [line(&mut s, p[0], p[1]), line(&mut s, p[1], p[2])];
    let (after, _) = repeated(&s, &tooth, about(&s, c, 5, Some(0.6)));
    let third = after
        .entity(instance(&after, tooth[0], (3, 1)).expect("a flank"))
        .clone();
    let end = after.point(third.geometry.line().end).name.clone();
    let mut edits = vec![change(&after, about_kept(&after, c, 5), &[(4, 1), (9, 1)])];
    edits.push(SketchEdit::Split {
        entity: named(&third.name),
        at: SplitPlace::Nearest(
            after.point(third.geometry.line().start).position * 0.5
                + after.point(third.geometry.line().end).position * 0.5,
        ),
    });
    edits.push(dimension(V::PointPointDistance {
        a: named(&after.point(c).name),
        b: named(&end),
        value: 27.0,
    }));
    let (built, _) = after.edit(&edits).expect("applies");
    let content = built.content();
    assert_eq!((content.patterns.len(), content.patterns[0].taken.len()), (1, 1));
    let restored = Sketch::from_content(sketch_name(), ground(), content.clone()).expect("restores");
    assert_eq!(restored.content(), content);
    assert_eq!(restored.analysis(), built.analysis());
    // The same edit of the seed gives the same sketch.
    let next = [
        SketchEdit::Split {
            entity: named(&built.entity(tooth[1]).name),
            at: SplitPlace::Nearest(Vec3::new(22.0, 6.5, 0.0)),
        },
        change(&built, about_kept(&built, c, 7), &[(4, 1)]),
    ];
    let first = |s: &Sketch| s.edit(&next[..1]).expect("splits").0;
    let (a, b) = (first(&built), first(&restored));
    assert_eq!(a.content(), b.content());
    // Under another name everything is renamed, and the pattern still knows its own.
    let other = Name::numbered(None, pm_naming::Token::Sketch, 8);
    let copied = Sketch::from_content(other.clone(), ground(), content.renamed(built.name(), &other)).expect("builds");
    assert_eq!(copied.points().count(), built.points().count());
    let more = edited(&copied, change(&copied, about_kept(&copied, c, 7), &[]));
    assert!(instances(&more).len() > instances(&copied).len());
    assert!(more.entities().all(|(_, e)| !e.name.to_text().contains("Sketch 1 ")));
}

#[test]
fn a_content_with_an_object_that_repeats_itself_or_lies_too_far_from_its_original_is_refused() {
    let mut s = empty();
    let c = point(&mut s, 0.0, 0.0);
    let seed = circle(&mut s, c, 2.0);
    let (after, _) = repeated(&s, &[seed], row(10.0, 3));
    let copy = after
        .entity(instance(&after, seed, (3, 1)).expect("the third"))
        .name
        .clone();
    let with = |change: &dyn Fn(&mut crate::ContentInstance)| {
        let mut content = after.content();
        let entity = content.entities.iter_mut().find(|e| e.name == copy);
        change(entity.and_then(|e| e.instance.as_mut()).expect("an instance"));
        Sketch::from_content(sketch_name(), ground(), content).map(|_| ())
    };
    assert_eq!(with(&|_| ()), Ok(()));
    let refused = Err(SketchError::WrongEntityKind(copy.clone()));
    assert_eq!(with(&|i| i.steps = Steps::SEED), refused);
    assert_eq!(with(&|i| i.of = copy.clone()), refused);
    for index in [(u32::MAX, 1), (1, u32::MAX)] {
        assert_eq!(with(&|i| i.steps = Steps::to(index)), refused);
    }
}

/// The layout about `center` with the step it has.
fn about_kept(s: &Sketch, center: SketchPointId, count: u32) -> PatternSpec<SketchRef, SketchRef> {
    PatternSpec::Circular {
        axis: PatternAxis::Center(named(&s.point(center).name)),
        count,
        turn: Some(PatternAngle {
            step: StepSpec::Kept,
            spacing: Spacing::Step,
        }),
    }
}

#[test]
fn a_text_is_repeated_and_a_construction_seed_has_construction_instances() {
    let mut s = empty();
    let (origin, top) = (point(&mut s, 0.0, 0.0), point(&mut s, 0.0, 7.2));
    let content = crate::test_support::sample_text("A");
    let text = EntityGeometry::Text(crate::TextEntity { origin, top, content });
    let text = entity(&mut s, text);
    let ends = [point(&mut s, 0.0, -5.0), point(&mut s, 4.0, -5.0)];
    let name = s.new_entity_name(pm_naming::Token::Line);
    let [start, end] = ends;
    let help = s.insert_entity(name, EntityGeometry::Line(crate::LineEntity { start, end }), true);
    let half = [(8.0, -20.0), (12.0, -20.0), (8.0, -16.0), (4.0, -20.0)].map(|(x, y)| point(&mut s, x, y));
    let bow = arc(&mut s, half[0], half[1], half[2], half[3]);
    let (after, _) = repeated(&s, &[text, help, bow], row(30.0, 4));
    assert_eq!(after.regions().expect("regions").len(), 4, "a letter each");
    let copies = after
        .entities()
        .filter(|(_, e)| e.instance.is_some_and(|i| i.of == help));
    assert_eq!(copies.filter(|(_, e)| e.construction).count(), 3);
}

#[test]
fn instances_of_a_line_of_the_model_follow_the_model() {
    let edge = |x: f64| [(1, Vec3::new(x, 1.0, 0.0), Vec3::new(x + 4.0, 3.0, 0.0))];
    let (s, taken) = with_model(&edge(2.0));
    let (after, id) = repeated(&s, &taken, row(10.0, 3));
    let copy = instance(&after, taken[0], (3, 1)).expect("the third");
    assert!(!after.entity(copy).is_taken(), "it follows its seed, not the model");
    assert_moved(&after, taken[0], copy, &Motion2::translation(Vec2::X * 20.0));
    let moved = after
        .with_derived(&[projected(&edge(7.0))], &Nowhere)
        .expect("the sketch follows");
    assert!(at(&moved, moved.entity(taken[0]).geometry.line().start).coincides(Vec2::new(7.0, 1.0), SOLVED));
    assert_moved(&moved, taken[0], copy, &Motion2::translation(Vec2::X * 20.0));
    assert_eq!(moved.pattern(id), after.pattern(id));
    // Without the derivation the pattern has nothing to repeat.
    let (_, derivation) = after.derivations().next().expect("the derivation");
    let without = edited(
        &after,
        SketchEdit::RemoveDerivation {
            derivation: named(&derivation.name),
        },
    );
    assert_eq!((without.patterns().count(), without.entities().count()), (0, 0));
}

#[test]
fn the_instances_go_along_with_a_seed_the_model_moves_farther_than_a_step() {
    let edge = |by: Vec2| {
        let [from, to] = [Vec2::new(2.0, 1.0), Vec2::new(6.0, 3.0)].map(|p| (p + by).with_z(0.0));
        [(1, from, to)]
    };
    let (s, taken) = with_model(&edge(Vec2::ZERO));
    let mut turning = s.clone();
    let center = point(&mut turning, -20.0, 0.0);
    fix(&mut turning, center);
    let grid = PatternSpec::Linear {
        first: direction(3.0, 3),
        second: Some(direction(4.0, 2)),
    };
    let quarter = about(&turning, center, 3, Some(FRAC_PI_2));
    let half_turn = Motion2::rotation_about(Vec2::new(-20.0, 0.0), 2.0 * FRAC_PI_2);
    for (s, layout, to_the_third) in [
        (&s, row(10.0, 3), Motion2::translation(Vec2::X * 20.0)),
        (&s, grid, Motion2::translation(Vec2::X * 6.0)),
        (&turning, quarter, half_turn),
    ] {
        let (made, _) = repeated(s, &taken, layout);
        let third = instance(&made, taken[0], (3, 1)).expect("the third");
        for by in [Vec2::X * 50.0, Vec2::new(-700.0, 30.0), Vec2::Y * -90.0] {
            let moved = made
                .with_derived(&[projected(&edge(by))], &Nowhere)
                .expect("the sketch follows");
            assert_moved(&moved, taken[0], third, &to_the_third);
        }
    }
}

#[test]
fn the_instances_go_along_where_a_seed_is_put_onto_a_point_farther_away_than_a_step() {
    let mut s = empty();
    let c = point(&mut s, 0.0, 5.0);
    let seed = circle(&mut s, c, 2.0);
    let far = point(&mut s, 50.0, 5.0);
    fix(&mut s, far);
    let center = point(&mut s, 0.0, -30.0);
    fix(&mut s, center);
    let quarter = about(&s, center, 3, Some(FRAC_PI_2));
    let half_turn = Motion2::rotation_about(Vec2::new(0.0, -30.0), 2.0 * FRAC_PI_2);
    for (layout, to_the_third) in [
        (row(10.0, 3), Motion2::translation(Vec2::X * 20.0)),
        (quarter, half_turn),
    ] {
        let (made, _) = repeated(&s, &[seed], layout);
        let merged = edited(
            &made,
            SketchEdit::MergePoints {
                keep: named(&made.point(far).name),
                remove: named(&made.point(c).name),
            },
        );
        let third = instance(&merged, seed, (3, 1)).expect("the third");
        assert_moved(&merged, seed, third, &to_the_third);
        // A drag starts from a sketch that holds, and may go as far in one step.
        let far = Vec3::new(-400.0, 5.0, 0.0);
        let dragged = made.drag(&made.point(c).name, far).expect("a free point is dragged");
        assert_moved(&dragged, seed, third, &to_the_third);
    }
}

#[test]
fn a_fixed_curve_is_not_repeated() {
    let (mut s, _) = with_model(&[(1, Vec3::new(2.0, 1.0, 0.0), Vec3::new(6.0, 3.0, 0.0))]);
    let (derivation, _) = s.derivations().next().expect("the derivation");
    let ellipse = pm_geometry::Curve::Ellipse(pm_geometry::Ellipse::new(ground(), 6.0, 3.0));
    let curve = EntityGeometry::FixedCurve(crate::FixedCurveEntity {
        curve: std::sync::Arc::new(ellipse),
        t0: 0.0,
        t1: TAU,
        ends: None,
        on_faces: None,
    });
    let fixed = entity(&mut s, curve);
    s.set_entity_derivations(fixed, vec![derivation], false);
    let refused = SketchError::NotRepeatable(s.entity(fixed).name.clone());
    assert_eq!(s.edit(&[add(&s, &[fixed], row(10.0, 3))]).err(), Some(refused));
}

#[test]
fn on_faces_that_go_around_an_instance_has_its_copies_and_its_dimension_on_the_faces() {
    let mantle = Mantle::of(1.0);
    let on_faces = Sketch::new_on_faces(sketch_name(), ground(), mantle, &crate::Derived::default()).expect("a sketch");
    let mut s = on_faces;
    let c = point(&mut s, 0.5, 0.0);
    let seed = circle(&mut s, c, 0.2);
    let free = [point(&mut s, TAU + 1.0, 1.0), point(&mut s, TAU + 3.0, 0.4)];
    let tangent = line(&mut s, free[0], free[1]);
    let (after, _) = repeated(&s, &[seed], row(1.5, 3));
    let second = instance(&after, seed, (2, 1)).expect("the second");
    // A line tangent to the second circle one turn on.
    let related = edited(
        &after,
        SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(G::Tangent {
                curve_a: named(&after.entity(tangent).name),
                curve_b: SketchRef::OnTurn {
                    of: Box::new(named(&after.entity(second).name)),
                    turn: 1,
                },
            }),
        },
    );
    let l = related.entity(tangent).geometry.line();
    let center = at(&related, c) + Vec2::new(1.5 + TAU, 0.0);
    let across = (at(&related, l.end) - at(&related, l.start))
        .normalized()
        .expect("a direction")
        .perpendicular();
    let gap = (center - at(&related, l.start)).dot(across).abs();
    let EntityGeometry::Circle(round) = &related.entity(seed).geometry else {
        panic!("a circle");
    };
    assert!((gap - round.radius).abs() < SOLVED, "{gap} against {}", round.radius);
    // With the instance the copy and its relation go.
    let fewer = edited(&related, change(&related, kept_row(1), &[]));
    assert!(fewer.own_entities().count() == fewer.entities().count());
    assert_eq!(fewer.constraints().count(), after.constraints().count());
}

/// The arc of the step of a pattern about a centre.
fn arc_of_step(pattern: &SketchPattern) -> EntityId {
    let PatternLayout::Circular { turn: Some(turn), .. } = &pattern.layout else {
        panic!("a pattern about a centre by an angle");
    };
    turn.step
}

/// Five instances of `seed` over an angle of 55 degrees about the origin, with a line of a held length on the centre of
/// the third, and the pattern.
fn hung_on_a_turn(s: &Sketch, seed: EntityId) -> (Sketch, PatternId) {
    let layout = PatternSpec::Circular {
        axis: PatternAxis::Center(named(&s.point(s.origin()).name)),
        count: 5,
        turn: Some(PatternAngle {
            step: StepSpec::New(AngularStep {
                reverse: false,
                angle: 55_f64.to_radians(),
            }),
            spacing: Spacing::Whole,
        }),
    };
    let (mut s, id) = repeated(s, &[seed], layout);
    let third = instance(&s, seed, (3, 1)).expect("the third");
    let center = s.entity(third).geometry.points()[0];
    let far = point(&mut s, 60.0, 60.0);
    line(&mut s, center, far);
    let held = V::PointPointDistance {
        a: center,
        b: far,
        value: 40.0,
    };
    constrain(&mut s, Constraint::Value(held));
    (s.edit(&[]).expect("the line is free").0, id)
}

/// Panics unless the instances of `seed` lie on the arc of the step, from its start in even parts over all of it.
fn assert_on_the_arc(s: &Sketch, id: PatternId, seed: EntityId, case: &str) {
    let curve = s.entity_curve(arc_of_step(s.pattern(id))).expect("no degenerate");
    let curve = curve.expect("a curve");
    for index in 2..=5 {
        let copy = instance(s, seed, (index, 1)).expect("an instance");
        let place = curve.curve.eval(curve.parameter_at(f64::from(index - 1) / 4.0)).xy();
        let center = at(s, s.entity(copy).geometry.points()[0]);
        assert!(
            center.coincides(place, SOLVED),
            "{case}: instance {index} at {center:?}, not {place:?}"
        );
    }
}

#[test]
fn the_instances_about_a_centre_keep_their_sense_where_another_step_moves_the_start_of_theirs() {
    // The end of the step of a row, which goes ahead of the arc that starts there: the arc is bent the other way then.
    let mut s = empty();
    let origin = s.origin();
    let small = circle(&mut s, origin, 1.0);
    let (mut s, _) = repeated(&s, &[small], row(30.0, 2));
    let (_, along) = s.patterns().next().expect("the row");
    let step = *along.layout.steps().next().expect("its step");
    let end = s.entity(step).geometry.line().end;
    let length = s
        .constraints()
        .find(|(_, c)| matches!(c.constraint, Constraint::Value(V::PointPointDistance { .. })));
    let length = length.expect("its length").1.name.clone();
    let seed = circle(&mut s, end, 2.0);
    let (s, id) = hung_on_a_turn(&s, seed);
    assert_on_the_arc(&s, id, seed, "as made");
    for to in [31.0, 45.0, 80.0, 10.0] {
        let after = s.set_value(&length, to).expect("solves");
        assert!(at(&after, end).coincides(Vec2::new(to, 0.0), SOLVED));
        assert_on_the_arc(&after, id, seed, &format!("{to} long"));
    }
}

#[test]
fn the_instances_about_a_centre_keep_their_sense_where_their_step_loses_the_instance_it_starts_at() {
    // A grid of a line, and a turn about one of its instances whose step starts at another one, on the left of it.
    let mut s = empty();
    let ends = [(0.0, 0.0), (12.0, -24.0)].map(|(x, y)| point(&mut s, x, y));
    let seed = line(&mut s, ends[0], ends[1]);
    let grid = PatternSpec::Linear {
        first: PatternDirection {
            step: StepSpec::New(LinearStep {
                along: None,
                reverse: true,
                distance: 6.0,
            }),
            spacing: Spacing::Step,
            count: 2,
        },
        second: Some(direction(28.0, 4)),
    };
    let (s, _) = repeated(&s, &[seed], grid);
    let there = |index| instance(&s, seed, index).expect("an instance");
    let (goes, stays) = (there((2, 3)), there((1, 2)));
    let center = s.entity(there((1, 3))).geometry.line().start;
    for reverse in [false, true] {
        let turn = PatternSpec::Circular {
            axis: PatternAxis::Center(named(&s.point(center).name)),
            count: 4,
            turn: Some(PatternAngle {
                step: StepSpec::New(AngularStep { reverse, angle: 2.7 }),
                spacing: Spacing::Whole,
            }),
        };
        let (s, id) = repeated(&s, &[goes, stays], turn);
        // One column is left of the grid, over a third of its height: the centre moves far, and the step starts at a
        // point of the user where the instance was.
        let kept = |spacing, count| PatternDirection {
            step: StepSpec::Kept,
            spacing,
            count,
        };
        let column = PatternSpec::Linear {
            first: kept(Spacing::Step, 1),
            second: Some(kept(Spacing::Whole, 4)),
        };
        let after = edited(&s, change(&s, column, &[]));
        assert!(!after.has_entity(goes) && after.has_entity(stays));
        let arc = after.entity(arc_of_step(after.pattern(id))).geometry.arc();
        assert!(arc.start != s.entity(arc_of_step(s.pattern(id))).geometry.arc().start);
        let sense = if reverse { -1.0 } else { 1.0 };
        let center = at(&after, center);
        let turned = |angle: f64| Motion2::rotation_about(center, sense * angle);
        for (point, angle) in [(arc.mid, 1.35), (arc.end, 2.7)] {
            let place = turned(angle).apply(at(&after, arc.start));
            assert!(
                at(&after, point).coincides(place, SOLVED),
                "reverse {reverse}: the step"
            );
        }
        for k in 1..4 {
            let copy = instance(&after, stays, (k + 1, 1)).expect("an instance");
            assert_moved(&after, stays, copy, &turned(0.9 * f64::from(k)));
        }
    }
}

#[test]
fn another_number_of_instances_leaves_the_seed_where_an_instance_is_the_centre_of_another_pattern() {
    // More instances over the same length lie closer: the one the other pattern turns about goes, and with it what
    // turns about it, but nothing the user drew.
    let mut s = empty();
    let ends = [(0.0, 0.0), (3.0, 5.0)].map(|(x, y)| point(&mut s, x, y));
    let seed = line(&mut s, ends[0], ends[1]);
    let over = |step, count| PatternSpec::Linear {
        first: PatternDirection {
            step,
            spacing: Spacing::Whole,
            count,
        },
        second: None,
    };
    let new = StepSpec::New(LinearStep {
        along: None,
        reverse: false,
        distance: 60.0,
    });
    let (s, _) = repeated(&s, &[seed], over(new, 3));
    let center = s
        .entity(instance(&s, seed, (2, 1)).expect("an instance"))
        .geometry
        .line()
        .end;
    let about = PatternSpec::Circular {
        axis: PatternAxis::Center(named(&s.point(center).name)),
        count: 4,
        turn: None,
    };
    let (s, _) = repeated(&s, &[seed], about);
    let row = s.patterns().next().expect("the row").1.clone();
    let after = edited(
        &s,
        SketchEdit::SetPattern {
            pattern: named(&row.name),
            seeds: vec![named(&s.entity(seed).name)],
            layout: over(StepSpec::Kept, 5),
            expressions: Default::default(),
            skipped: Vec::new(),
        },
    );
    assert!(at(&after, center).coincides(Vec2::new(3.0 + 15.0, 5.0), SOLVED));
    for (id, point) in s.points().filter(|(_, p)| p.instance.is_none()) {
        let moved = after.point(id).position.dist(point.position);
        assert!(moved < SOLVED, "{:?} moved by {moved}", point.name);
    }
}

#[test]
fn the_instances_about_a_centre_keep_their_sense_where_the_start_of_their_step_is_a_new_point() {
    // The arc starts in the last instance of a row, so flat that the start moves by more than the arc is high. The row
    // gets shorter in the same change in which the centre moves.
    for reverse in [false, true] {
        let mut s = empty();
        let first = point(&mut s, 0.0, 0.0);
        let small = circle(&mut s, first, 1.0);
        let (mut s, _) = repeated(&s, &[small], row(30.0, 3));
        let third = instance(&s, small, (3, 1)).expect("the third");
        let start = s.entity(third).geometry.points()[0];
        let seed = circle(&mut s, start, 2.0);
        let center = point(&mut s, 60.0, -70.0);
        let away = V::PointPointDistance {
            a: s.origin(),
            b: center,
            value: at(&s, center).length(),
        };
        constrain(&mut s, Constraint::Value(away));
        let length = s.constraints().last().expect("the distance").1.name.clone();
        let layout = PatternSpec::Circular {
            axis: PatternAxis::Center(named(&s.point(center).name)),
            count: 5,
            turn: Some(PatternAngle {
                step: StepSpec::New(AngularStep {
                    reverse,
                    angle: 20_f64.to_radians(),
                }),
                spacing: Spacing::Whole,
            }),
        };
        let (s, id) = repeated(&s, &[seed], layout);
        assert_on_the_arc(&s, id, seed, "as made");
        for to in [50.0, 80.0, 105.0, 130.0] {
            let shorter = change(&s, kept_row(2), &[]);
            let farther = SketchEdit::SetValue {
                constraint: named(&length),
                value: to,
            };
            let (after, _) = s.edit(&[shorter, farther]).expect("solves");
            assert!(!after.has_point(start), "the instance is gone");
            assert_on_the_arc(&after, id, seed, &format!("reverse {reverse}, {to} away"));
        }
    }
}

#[test]
fn the_instances_about_a_centre_go_along_with_an_arc_whose_middle_is_dragged_to_the_other_part_of_the_circle() {
    let mut s = empty();
    let center = point(&mut s, 30.0, 0.0);
    let seed = circle(&mut s, center, 2.0);
    let (s, id) = hung_on_a_turn(&s, seed);
    let step = arc_of_step(s.pattern(id));
    let opening = s
        .constraints()
        .find(|(_, c)| matches!(c.constraint, Constraint::Value(V::ArcAngle { arc, .. }) if arc == step));
    let constraint = named(&opening.expect("the angle of the step").1.name);
    let free = edited(&s, SketchEdit::RemoveConstraint { constraint });
    let middle = free.point(free.entity(step).geometry.arc().mid).name.clone();
    for degrees in (4..36).map(|k| 10.0 * f64::from(k)) {
        let (y, x) = sin_cos(degrees.to_radians());
        let dragged = free
            .drag(&middle, Vec3::new(30.0 * x, 30.0 * y, 0.0))
            .expect("it is free");
        assert_on_the_arc(&dragged, id, seed, &format!("dragged to {degrees}°"));
    }
}

#[test]
fn two_lines_from_the_centre_of_an_instance_stay_as_they_were_drawn_when_it_goes() {
    // At a right angle, and folded back on one another: held where they meet, in a point that becomes one of the user.
    for (to, is_across) in [([30.0, 12.0], true), ([45.0, 0.0], false)] {
        let mut s = empty();
        let center = point(&mut s, 0.0, 0.0);
        let seed = circle(&mut s, center, 3.0);
        // The centre of the second one is the end of the step, that of the third one is an image.
        let (mut s, _) = repeated(&s, &[seed], row(15.0, 3));
        let hole = instance(&s, seed, (3, 1)).expect("the instance");
        let from = s.entity(hole).geometry.points()[0];
        let ends = [[50.0, 0.0], to].map(|[x, y]| point(&mut s, x, y));
        let lines = ends.map(|end| line(&mut s, from, end));
        let [line_a, line_b] = lines.map(|l| named(&s.entity(l).name));
        let held = match is_across {
            true => G::Perpendicular { line_a, line_b },
            false => G::Collinear { line_a, line_b },
        };
        let drawn = edited(&s, condition(held));
        let places = ends.map(|end| at(&drawn, end));
        let left = edited(
            &drawn,
            SketchEdit::RemoveEntity {
                entity: named(&drawn.entity(hole).name),
            },
        );
        assert_eq!(left.constraints().count(), drawn.constraints().count());
        for (line, place) in lines.into_iter().zip(places) {
            let geometry = &left.entity(line).geometry;
            let EntityGeometry::Line(l) = geometry else {
                panic!("a line");
            };
            assert!(l.start != from, "the point is one of the user now");
            assert!(at(&left, l.start).coincides(at(&drawn, from), SOLVED), "{geometry:?}");
            assert!(at(&left, l.end).coincides(place, SOLVED), "{geometry:?}");
        }
    }
}

/// A sketch in space with a line from (1, 2, 3) to (4, 2, 7), an arc that goes on from its end in a slanted plane, a
/// spline through three places and a free line along (1, 2, 2), in this order.
pub(crate) fn in_space() -> (Sketch, [EntityId; 4]) {
    let s = Sketch::new_spatial(sketch_name(), ground());
    let add = |x: f64, y: f64, z: f64| SketchEdit::AddPoint {
        position: Vec3::new(x, y, z),
    };
    let entity = |geometry| SketchEdit::AddEntity {
        geometry,
        construction: false,
    };
    let (s, made) = s
        .edit(&[
            add(1.0, 2.0, 3.0),
            add(4.0, 2.0, 7.0),
            entity(EntityGeometry::Line(LineEntity {
                start: created(0, 0),
                end: created(1, 0),
            })),
            // Of radius 5 about (4, 7, 7), from below it over the slanted way (0, 0.6, 0.8) to beside it.
            add(4.0, 7.0, 7.0),
            add(7.0, 7.0, 11.0),
            add(4.0, 12.0, 7.0),
            entity(EntityGeometry::Arc(ArcEntity {
                center: created(3, 0),
                start: created(1, 0),
                mid: created(4, 0),
                end: created(5, 0),
            })),
            add(-3.0, 0.0, 1.0),
            add(-5.0, 4.0, 2.0),
            add(-3.0, 8.0, 6.0),
            entity(EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: vec![created(7, 0), created(8, 0), created(9, 0)],
                ends: CubicEnds::Open([None, None]),
                nodes: None,
            })),
            add(20.0, 0.0, 0.0),
            add(21.0, 2.0, 2.0),
            entity(EntityGeometry::Line(LineEntity {
                start: created(11, 0),
                end: created(12, 0),
            })),
        ])
        .expect("the sketch is drawn");
    let ids = [2, 6, 10, 13].map(|k| s.entity_id(&made[k][0]).expect("drawn"));
    (s, ids)
}

/// Where the points of an entity lie.
fn places_of(s: &Sketch, entity: EntityId) -> Vec<Vec3> {
    let points = s.entity(entity).geometry.points();
    points.into_iter().map(|p| s.point(p).position).collect()
}

/// Checks that every point of the instance `index` of `seed` lies `way` from that of the seed.
fn assert_shifted(s: &Sketch, seed: EntityId, index: (u32, u32), way: Vec3) {
    let image = instance(s, seed, index).expect("the instance is there");
    let [of, images] = [seed, image].map(|e| s.entity(e).geometry.points());
    for (of, image) in of.into_iter().zip(images) {
        let (from, to) = (s.point(of).position, s.point(image).position);
        assert!(
            to.coincides(from + way, SOLVED),
            "{index:?}: {from:?} went to {to:?}, not by {way:?}"
        );
    }
}

#[test]
fn a_linear_pattern_in_space_repeats_lines_arcs_and_splines_along_any_direction() {
    let (s, [first, arc, spline, along]) = in_space();
    let seeds = [first, arc, spline];
    let slanted = PatternDirection {
        step: StepSpec::New(LinearStep {
            along: Some(named(&s.entity(along).name)),
            reverse: false,
            distance: 9.0,
        }),
        ..direction(9.0, 3)
    };
    let layout = PatternSpec::Linear {
        first: slanted,
        second: Some(direction(30.0, 2)),
    };
    let (s, id) = repeated(&s, &seeds, layout);
    let (u, v) = (Vec3::new(3.0, 6.0, 6.0), Vec3::Y * 30.0);
    for seed in seeds {
        for index in [(2, 1), (3, 1), (1, 2), (2, 2), (3, 2)] {
            let way = u * f64::from(index.0 - 1) + v * f64::from(index.1 - 1);
            assert_shifted(&s, seed, index, way);
        }
    }
    // The arc of an instance runs on from its line, as that of the seed does.
    let [line, round] = [first, arc].map(|seed| instance(&s, seed, (3, 2)).expect("the last instance"));
    assert_eq!(s.entity(line).geometry.line().end, s.entity(round).geometry.arc().start);
    // The markers lie where the step starts, at the first point of the first seed.
    let places = s.pattern_places(id);
    assert_eq!(places.len(), 6);
    assert!(
        places[5]
            .position
            .coincides(Vec3::new(1.0, 2.0, 3.0) + u * 2.0 + v, SOLVED)
    );
}

#[test]
fn a_new_spacing_in_space_moves_the_instances_and_leaves_the_seed() {
    let (s, [first, _, _, along]) = in_space();
    let before = places_of(&s, first);
    let step = LinearStep {
        along: Some(named(&s.entity(along).name)),
        reverse: true,
        distance: 9.0,
    };
    let layout = PatternSpec::Linear {
        first: PatternDirection {
            step: StepSpec::New(step),
            ..direction(9.0, 4)
        },
        second: None,
    };
    let (s, id) = repeated(&s, &[first], layout);
    let drawn = *s.pattern(id).layout.steps().next().expect("the step");
    let length = s.step_dimension(drawn).expect("its dimension");
    let s = edited(
        &s,
        SketchEdit::SetValue {
            constraint: named(&s.constraint(length).name),
            value: 15.0,
        },
    );
    assert_eq!(places_of(&s, first), before, "the seed stays");
    for k in 1..4 {
        assert_shifted(&s, first, (k + 1, 1), Vec3::new(-5.0, -10.0, -10.0) * f64::from(k));
    }
}

#[test]
fn what_holds_an_instance_in_space_holds_the_seed_and_the_step() {
    let (s, [first, ..]) = in_space();
    let (mut s, _) = repeated(&s, &[first], row(10.0, 3));
    let free = s.analysis().degrees_of_freedom;
    let last = instance(&s, first, (3, 1)).expect("the last instance");
    let end = s.entity(last).geometry.line().end;
    // Fixing a point of an instance takes the three ways the seed could go; the instance has no unknown of its own else.
    let place = s.point(end).position + Vec3::new(1.0, -2.0, 3.0);
    let name = s.point(end).name.clone();
    s = s.drag(&name, place).expect("it goes there");
    let there = s.point(end).position;
    assert!(there.coincides(place, 1e-2), "{there:?} instead of {place:?}");
    assert_shifted(&s, first, (3, 1), Vec3::X * 20.0);
    let s = edited(
        &s,
        SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(G::Fix { point: named(&name) }),
        },
    );
    assert_eq!(s.analysis().degrees_of_freedom, free - 3);
    let of = s.entity(first).geometry.line().end;
    assert!(
        s.analysis().is_determined(&s.point(of).name),
        "the seed is held through its instance"
    );
    let second = instance(&s, first, (2, 1)).expect("the second instance");
    let follower = s.entity(second).geometry.line();
    assert!(
        s.analysis().is_determined(&s.point(follower.end).name),
        "and so is what follows"
    );
    assert!(
        !s.analysis().is_determined(&s.point(follower.start).name),
        "the other end still turns"
    );
    assert_rows_match_quotients(&s);
}

#[test]
fn a_cut_in_space_reaches_every_instance_from_the_seed_and_one_from_an_instance() {
    let (s, [first, ..]) = in_space();
    let (s, _) = repeated(&s, &[first], row(10.0, 3));
    let middle = Vec3::new(2.5, 2.0, 5.0);
    let split = |s: &Sketch, entity: EntityId, at: Vec3| {
        edited(
            s,
            SketchEdit::Split {
                entity: named(&s.entity(entity).name),
                at: SplitPlace::Nearest(at),
            },
        )
    };
    let of_seed = split(&s, first, middle);
    assert_eq!(instances(&of_seed).len(), 4, "two pieces in each of two instances");
    let last = instance(&s, first, (3, 1)).expect("the last instance");
    let of_instance = split(&s, last, middle + Vec3::X * 20.0);
    assert_eq!(instances(&of_instance).len(), 1, "the last one is the user's now");
    assert!(instance(&of_instance, first, (2, 1)).is_some());
}

#[test]
fn a_conic_tangent_to_an_instance_of_an_arc_at_its_middle_stays_so_when_the_seed_is_cut() {
    // An arc about the origin over (0, 10) and the same 50 on; a conic starts at the middle of the second one.
    for is_related in [false, true] {
        let mut s = empty();
        let points = [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0), (-10.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
        let [center, start, mid, end] = points;
        let seed = arc(&mut s, center, start, mid, end);
        let ends = [point(&mut s, 0.0, 0.0), point(&mut s, 20.0, 20.0)];
        line(&mut s, ends[0], ends[1]);
        let (mut s, _) = repeated(&s, &[seed], row(50.0, 2));
        let image = instance(&s, seed, (2, 1)).expect("the second arc");
        let top = s.entity(image).geometry.arc().mid;
        let [end, apex, shoulder] = [(70.0, 30.0), (62.0, 10.0), (61.0, 15.0)].map(|(x, y)| point(&mut s, x, y));
        let conic = entity(
            &mut s,
            EntityGeometry::Conic(ConicEntity {
                start: top,
                end,
                apex,
                shoulder,
            }),
        );
        s.add_legs(conic);
        constrain(
            &mut s,
            Constraint::Geometric(G::Tangent {
                curve_a: conic,
                curve_b: image,
            }),
        );
        if is_related {
            let beside = point(&mut s, 80.0, 10.0);
            constrain(&mut s, Constraint::Geometric(G::HorizontalPoints { a: beside, b: top }));
        }
        let (s, _) = s.edit(&[]).expect("the sketch solves");
        let after = edited(
            &s,
            SketchEdit::Trim {
                entity: named(&s.entity(seed).name),
                pick: Vec3::new(9.2, 3.9, 0.0),
            },
        );
        let tangent = after.constraints().find_map(|(_, c)| match c.constraint {
            Constraint::Geometric(G::Tangent { curve_a, curve_b }) if curve_a == conic => Some(curve_b),
            _ => None,
        });
        let piece = tangent.unwrap_or_else(|| panic!("related {is_related}: the tangency stays"));
        assert!(after.entity(piece).instance.is_some(), "the piece of the second arc");
        let place = |p: SketchPointId| after.point(p).position;
        let [center, start] = [
            after.entity(piece).geometry.arc().center,
            after.entity(conic).geometry.conic().start,
        ];
        let out = place(start) - place(center);
        assert!((out.length() - 10.0).abs() < SOLVED, "related {is_related}: on the arc");
        let along = place(after.entity(conic).geometry.conic().apex) - place(start);
        assert!(
            along.dot(out).abs() < SOLVED * out.length() * along.length(),
            "related {is_related}: tangent"
        );
    }
}

#[test]
fn a_seed_is_trimmed_at_an_instance_of_an_instance() {
    // The first row repeats both lines 20 to the right, the second repeats that instance of the upper one twice, 5 to
    // the right each. The last one starts on the lower line at (30, 15).
    let mut s = empty();
    let [a, b, c, d] = [(0.0, 0.0), (40.0, 20.0), (0.0, 15.0), (-4.0, 30.0)].map(|(x, y)| point(&mut s, x, y));
    let [lower, upper] = [(a, b), (c, d)].map(|(from, to)| line(&mut s, from, to));
    let (s, _) = repeated(&s, &[lower, upper], row(20.0, 2));
    let first = instance(&s, upper, (2, 1)).expect("an instance");
    let (s, _) = repeated(&s, &[first], row(5.0, 3));
    let trim = SketchEdit::Trim {
        entity: named(&s.entity(lower).name),
        pick: Vec3::new(38.0, 19.0, 0.0),
    };
    let (after, made) = s
        .edit(&[trim])
        .expect("the end does not follow from the instance it lies at");
    let piece = after.entity_id(&made[0][0]).expect("the piece");
    let end = after.point(after.entity(piece).geometry.line().end).position;
    assert!(end.coincides(Vec3::new(30.0, 15.0, 0.0), SOLVED), "{end:?}");
    assert_eq!(after.patterns().count(), 2);
    assert_eq!(instances(&after).len(), instances(&s).len());
}

#[test]
fn the_chord_of_the_step_of_a_circular_pattern_is_not_its_angle() {
    let mut s = empty();
    let (center, start) = (point(&mut s, 0.0, 0.0), point(&mut s, 30.0, 0.0));
    let seed = circle(&mut s, start, 4.0);
    let (s, id) = repeated(&s, &[seed], about(&s, center, 3, Some(1.0)));
    let step = *s.pattern(id).layout.steps().next().expect("a step");
    let angle = s.step_dimension(step).expect("its angle");
    let (from, to) = s.entity(step).geometry.ends().expect("an arc has ends");
    let chord = dimension(V::PointPointDistance {
        a: named(&s.point(from).name),
        b: named(&s.point(to).name),
        value: s.point(from).position.dist(s.point(to).position),
    });
    let without = SketchEdit::RemoveConstraint {
        constraint: named(&s.constraint(angle).name),
    };
    let held_by_its_chord = edited(&edited(&s, without), chord);
    assert_eq!(held_by_its_chord.step_dimension(step), None);
    let (after, _) = held_by_its_chord.edit(&[]).expect("solved as before");
    assert_eq!(
        after.content(),
        held_by_its_chord.content(),
        "what is solved stays where it is"
    );
    // With an angle beside an older chord it is the angle that tells how far the step turns.
    let opening = dimension(V::ArcAngle {
        arc: named(&s.entity(step).name),
        value: 1.0,
    });
    let held_by_both = edited(&held_by_its_chord, opening);
    let measured = held_by_both.step_dimension(step).expect("the angle again");
    assert_eq!(held_by_both.constraint(measured).constraint.value(), Some(1.0));
    let (after, _) = held_by_both.edit(&[]).expect("solved as before");
    for (point, was) in held_by_its_chord.points() {
        let moved = after.point(point).position.dist(was.position);
        assert!(moved <= SOLVED, "{:?} moved by {moved}", was.name);
    }
}

#[test]
fn a_corner_on_a_seed_is_let_go_with_the_instance_that_made_it_one() {
    // Three seeds repeated to the right: a level line, an upright one that starts on it, and one that leans through
    // the same point. The start of the fourth upright line is held on the level seed and on the fourth leaning one, and
    // a line of the user starts there.
    let mut s = empty();
    let places = [
        (0.0, 0.0),
        (60.0, 0.0),
        (5.0, 0.0),
        (5.0, 8.0),
        (0.0, -5.0),
        (10.0, 5.0),
        (35.0, -20.0),
    ];
    let [a, b, c, d, e, f, below] = places.map(|(x, y)| point(&mut s, x, y));
    let [level, upright, leaning] = [(a, b), (c, d), (e, f)].map(|(from, to)| line(&mut s, from, to));
    let (s, id) = repeated(&s, &[level, upright, leaning], row(10.0, 4));
    let [last, across] = [upright, leaning].map(|seed| instance(&s, seed, (4, 1)).expect("an instance"));
    let corner = named(&s.point(s.entity(last).geometry.line().start).name);
    let on = |curve: EntityId| SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(G::PointOnCurve {
            point: corner.clone(),
            curve: named(&s.entity(curve).name),
        }),
    };
    let from_it = SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: corner.clone(),
            end: named(&s.point(below).name),
        }),
        construction: false,
    };
    let (s, made) = s
        .edit(&[on(level), on(across), from_it])
        .expect("everything lies there");
    // The number follows a variable that changes.
    let fewer = recounted(&s, &s.pattern(id).name, (2, 1)).expect("it solves");
    let of_user = fewer.entity_id(&made[2][0]).expect("the line of the user stays");
    let start = fewer.entity(of_user).geometry.line().start;
    assert!(fewer.point(start).position.coincides(Vec3::new(35.0, 0.0, 0.0), SOLVED));
    assert!(
        fewer.point(start).instance.is_none(),
        "there is no fourth instance any more"
    );
    let of_pattern = fewer
        .points()
        .filter_map(|(_, p)| p.instance)
        .filter(|i| i.pattern == id);
    assert!(of_pattern.map(|i| i.steps.index()).all(|index| index == (2, 1)));
    let read = Sketch::from_content(fewer.name().clone(), *fewer.frame(), fewer.content());
    assert_eq!(read.map(|read| read.content()), Ok(fewer.content()));
}

#[test]
fn a_cut_after_the_deletion_of_a_step_in_one_batch_goes_through() {
    // The seed with a relation on its instance is cut once its pattern has lost the step or the centre.
    for circular in [false, true] {
        let mut s = empty();
        let (seed, _) = slanted(&mut s);
        let center = point(&mut s, -20.0, 0.0);
        let layout = if circular {
            about(&s, center, 3, Some(FRAC_PI_3))
        } else {
            row(10.0, 3)
        };
        let (s, id) = repeated(&s, &[seed], layout);
        let image = instance(&s, seed, (2, 1)).expect("the second instance");
        let s = edited(
            &s,
            SketchEdit::AddConstraint {
                constraint: Constraint::Geometric(G::HorizontalLine {
                    line: named(&s.entity(image).name),
                }),
            },
        );
        let step = *s.pattern(id).layout.steps().next().expect("the step");
        let split = SketchEdit::Split {
            entity: named(&s.entity(seed).name),
            at: SplitPlace::Nearest(Vec3::new(3.0, 2.0, 0.0)),
        };
        let mut gone = vec![SketchEdit::RemoveEntity {
            entity: named(&s.entity(step).name),
        }];
        if circular {
            gone.push(SketchEdit::RemovePoint {
                point: named(&s.point(center).name),
            });
        }
        for remove in gone {
            let (after, _) = s.edit(&[remove, split.clone()]).expect("both edits");
            assert_eq!(after.patterns().count(), 0);
            assert!(instances(&after).is_empty());
        }
    }
}
