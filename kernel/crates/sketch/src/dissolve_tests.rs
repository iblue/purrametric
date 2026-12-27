//! Tests of dissolving a pattern: that everything stays where it is and under its name, which relations every instance
//! gets, that an instance goes its own way afterwards, and what becomes of what hangs on it.

use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_6};

use pm_naming::Name;
use pm_numerics::Vec3;

use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::edit::{SketchEdit, SplitPlace};
use crate::entity::{CircleEntity, ControlPointSplineEntity, EntityGeometry, LineEntity};
use crate::id::{EntityId, PatternId, SketchPointId};
use crate::pattern::{PatternAxis, PatternSpec};
use crate::pattern_tests::{about, add, change, edited, in_space, instance, instances, kept_row, repeated, row};
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{
    SOLVED, assert_rows_match_quotients, build, circle, condition, constrain, created, dimension, empty, entity,
    entity_id, ground, line, named, point, rectangle, sketch_name,
};

/// How near a drag of a few millimetres takes a point to its target, which pulls it without holding it there.
const PULLED: f64 = 1e-3;

/// The edit that dissolves a pattern.
fn dissolve(s: &Sketch, id: PatternId) -> SketchEdit {
    SketchEdit::DissolvePattern {
        pattern: named(&s.pattern(id).name),
    }
}

/// The sketch with the pattern dissolved, checked: the pattern is gone with every mark of its instances, and what was
/// repeated, the instances and all that hangs on them are where they were, with their IDs and names.
fn dissolved(s: &Sketch, id: PatternId) -> Sketch {
    let after = edited(s, dissolve(s, id));
    assert!(after.patterns_arena().try_get(id).is_none());
    assert_stays(s, &after, id, SOLVED, "dissolved");
    after
}

/// Checks that all of `s` but the steps of the pattern is in `after`, at its place within `off` and under its name,
/// every relation and dimension but those on the steps among it, and that nothing is an instance of the pattern there.
/// A step stays where another pattern repeats it or lies about it.
///
/// # Parameters
/// - `case`: what is checked, for the messages.
pub(crate) fn assert_stays(s: &Sketch, after: &Sketch, id: PatternId, off: f64, case: &str) {
    let is_needed = |step: EntityId| {
        s.patterns()
            .any(|(_, p)| p.seeds.contains(&step) || p.layout.guide() == Some(&step))
    };
    let of_pattern = s.pattern(id).layout.steps().copied();
    let steps: Vec<EntityId> = of_pattern.filter(|&step| !is_needed(step)).collect();
    for (entity, had) in s.entities().filter(|(entity, _)| !steps.contains(entity)) {
        let has = after.entity(entity);
        assert_eq!((&has.name, has.construction), (&had.name, had.construction), "{case}");
        assert_eq!(has.geometry.points(), had.geometry.points(), "{case}: {:?}", had.name);
        assert!(has.instance.is_none_or(|i| i.pattern != id));
        for point in had.geometry.points() {
            let (had, has) = (s.point(point), after.point(point));
            assert_eq!(has.name, had.name, "{case}");
            assert!(has.instance.is_none_or(|i| i.pattern != id));
            let moved = has.position.dist(had.position);
            assert!(moved <= off, "{case}: {:?} moved by {moved}", had.name);
        }
        if let (EntityGeometry::Circle(had), EntityGeometry::Circle(has)) = (&had.geometry, &has.geometry) {
            assert!(
                (has.radius - had.radius).abs() <= off,
                "{case}: {:?}",
                s.entity(entity).name
            );
        }
    }
    assert!(
        steps.iter().all(|&step| !after.has_entity(step)),
        "{case}: the steps are gone"
    );
    assert_eq!(after.entities().count() + steps.len(), s.entities().count(), "{case}");
    let ends: Vec<SketchPointId> = steps
        .iter()
        .flat_map(|&step| s.entity(step).geometry.points())
        .collect();
    for (relation, had) in s.constraints() {
        let is_of_a_step = had.constraint.entities().iter().any(|e| steps.contains(e))
            || had.constraint.points().iter().any(|p| ends.contains(p));
        let stays = after.has_constraint(relation) && after.constraint(relation) == had;
        assert!(stays || is_of_a_step, "{case}: {:?} is gone", had.name);
    }
}

/// The sketch of the rectangle from (20, 0) to (30, 5) with the relations of the rectangle tool, and its sides.
fn with_rectangle() -> (Sketch, Vec<EntityId>) {
    let (s, names) = build(&rectangle(20.0, 0.0, 30.0, 5.0));
    let sides = (4..8).map(|k| entity_id(&s, &names[k][0])).collect();
    (s, sides)
}

/// The instances of `seeds` at `index`, in their order.
fn there(s: &Sketch, seeds: &[EntityId], index: (u32, u32)) -> Vec<EntityId> {
    let there = seeds.iter().map(|&seed| instance(s, seed, index));
    there.map(|e| e.expect("the instance")).collect()
}

/// The geometric relations on any of `entities`, and how many dimensions are.
fn relations(s: &Sketch, entities: &[EntityId]) -> (Vec<G<SketchPointId, EntityId>>, usize) {
    let on = s
        .constraints()
        .map(|(_, c)| &c.constraint)
        .filter(|c| c.entities().iter().any(|e| entities.contains(e)));
    let (mut geometric, mut values) = (Vec::new(), 0);
    for c in on {
        match c {
            Constraint::Geometric(g) => geometric.push(g.clone()),
            Constraint::Value(_) => values += 1,
        }
    }
    (geometric, values)
}

fn direction(s: &Sketch, line: EntityId) -> Vec3 {
    let line = s.entity(line).geometry.line();
    let along = s.point(line.end).position - s.point(line.start).position;
    along.normalized().expect("a line")
}

/// The sketch with a point dragged to `target`.
fn dragged(s: &Sketch, point: SketchPointId, target: Vec3) -> Sketch {
    s.drag(&s.point(point).name, target).expect("the drag goes there")
}

#[test]
fn a_pattern_of_two_splines_that_were_dragged_into_a_cusp_is_dissolved() {
    // Both splines leave the point they share along the x axis, with the same curvature there: the one does not go on
    // where the other ends, and the equations of the continuity hold all the same.
    let mut s = empty();
    let places = [(15.0, 8.0), (10.0, 0.0), (0.0, 0.0), (10.0, 0.0), (20.0, 8.0)];
    let [far, leg, shared, other_leg, other_far] = places.map(|(x, y)| point(&mut s, x, y));
    let spline = |points: [SketchPointId; 3]| {
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: points.to_vec(),
            degree: 2,
            closed: false,
            knots: None,
        })
    };
    let first = entity(&mut s, spline([far, leg, shared]));
    let second = entity(&mut s, spline([shared, other_leg, other_far]));
    let continuity =
        |curve_a: EntityId, curve_b: EntityId| Constraint::Geometric(G::CurvatureContinuous { curve_a, curve_b });
    constrain(&mut s, continuity(first, second));
    let (s, id) = repeated(&s, &[first, second], row(40.0, 3));
    let copies = [2, 3].map(|k| [first, second].map(|seed| instance(&s, seed, (k, 1)).expect("an instance")));
    let after = dissolved(&s, id);
    for [a, b] in copies {
        assert!(after.constraints().any(|(_, c)| c.constraint == continuity(a, b)));
    }
}

#[test]
fn an_instance_of_a_row_keeps_the_relations_of_the_seeds_and_goes_its_own_way() {
    let (s, sides) = with_rectangle();
    let (s, id) = repeated(&s, &sides, row(15.0, 3));
    let [second, third] = [2, 3].map(|k| there(&s, &sides, (k, 1)));
    let after = dissolved(&s, id);
    for of in [&second, &third] {
        let expected = [
            G::HorizontalLine { line: of[0] },
            G::VerticalLine { line: of[1] },
            G::HorizontalLine { line: of[2] },
            G::VerticalLine { line: of[3] },
        ];
        assert_eq!(relations(&after, of), (expected.to_vec(), 0));
    }
    // Four corners and four relations each.
    assert_eq!(after.analysis().degrees_of_freedom, 3 * 4);
    let corner = after.entity(second[1]).geometry.line().end;
    let moved = dragged(&after, corner, Vec3::new(48.0, 9.0, 0.0));
    for (e, _) in after.entities().filter(|(e, _)| !second.contains(e)) {
        for p in after.entity(e).geometry.points() {
            assert_eq!(
                moved.point(p).position,
                after.point(p).position,
                "only its own instance goes along"
            );
        }
    }
    let at = moved.point(corner).position;
    assert!(at.coincides(Vec3::new(48.0, 9.0, 0.0), PULLED), "{at:?}");
    assert!(direction(&moved, second[0]).is_parallel_within(Vec3::X, 10.0, SOLVED));
    assert!(direction(&moved, second[1]).is_parallel_within(Vec3::Y, 10.0, SOLVED));
}

#[test]
fn a_turned_rectangle_stays_one_and_a_quarter_turn_makes_horizontal_vertical() {
    let (s, sides) = with_rectangle();
    let center = s.origin();
    let (tilted, id) = repeated(&s, &sides, about(&s, center, 3, Some(FRAC_PI_6)));
    let second = there(&tilted, &sides, (2, 1));
    let after = dissolved(&tilted, id);
    let expected = [
        G::Perpendicular {
            curve_a: second[0],
            curve_b: second[1],
        },
        G::Parallel {
            line_a: second[0],
            line_b: second[2],
        },
        G::Parallel {
            line_a: second[1],
            line_b: second[3],
        },
    ];
    assert_eq!(relations(&after, &second), (expected.to_vec(), 0));
    // The seed has its four, and each instance is free to turn besides.
    assert_eq!(after.analysis().degrees_of_freedom, 4 + 2 * 5);
    let corner = after.entity(second[1]).geometry.line().end;
    let at = after.point(corner).position;
    let moved = dragged(&after, corner, at + Vec3::new(-4.0, 3.0, 0.0));
    let [bottom, right, top, left] = [0, 1, 2, 3].map(|k| direction(&moved, second[k]));
    assert!(bottom.is_perpendicular_within(right, 10.0, SOLVED));
    assert!(bottom.is_parallel_within(top, 10.0, SOLVED) && right.is_parallel_within(left, 10.0, SOLVED));

    let (quarters, id) = repeated(&s, &sides, about(&s, center, 4, None));
    let [second, third] = [2, 3].map(|k| there(&quarters, &sides, (k, 1)));
    let after = dissolved(&quarters, id);
    let along = |of: &[EntityId], turned: bool| {
        let relation = |k: usize| match k.is_multiple_of(2) != turned {
            true => G::HorizontalLine { line: of[k] },
            false => G::VerticalLine { line: of[k] },
        };
        (0..4).map(relation).collect::<Vec<_>>()
    };
    assert_eq!(relations(&after, &second), (along(&second, true), 0));
    assert_eq!(relations(&after, &third), (along(&third, false), 0));
}

#[test]
fn of_the_dimensions_the_instances_keep_what_says_no_size() {
    let mut s = empty();
    let ends = [(0.0, 0.0), (8.0, 0.0), (0.0, 3.0), (9.0, 3.0), (4.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let [lower, upper] = [line(&mut s, ends[0], ends[1]), line(&mut s, ends[2], ends[3])];
    let round = circle(&mut s, ends[4], 1.5);
    for value in [
        V::LineLineDistance {
            line_a: lower,
            line_b: upper,
            value: 3.0,
        },
        V::Radius {
            circle: round,
            value: 1.5,
        },
        V::CurveFraction {
            point: ends[4],
            curve: lower,
            value: 0.5,
        },
        V::PointPointDistance {
            a: ends[0],
            b: ends[1],
            value: 8.0,
        },
    ] {
        constrain(&mut s, Constraint::Value(value));
    }
    let seeds = [lower, upper, round];
    let (s, id) = repeated(&s, &seeds, row(20.0, 2));
    let image = there(&s, &seeds, (2, 1));
    let center = s.entity(image[2]).geometry.center().copied().expect("a centre");
    let after = dissolved(&s, id);
    let parallel = G::Parallel {
        line_a: image[0],
        line_b: image[1],
    };
    assert_eq!(relations(&after, &image), (vec![parallel], 1));
    let fraction = Constraint::Value(V::CurveFraction {
        point: center,
        curve: image[0],
        value: 0.5,
    });
    assert!(after.constraints().any(|(_, c)| c.constraint == fraction));
    // The radius of the seed is no longer that of the instance.
    let radius = after
        .constraints()
        .find(|(_, c)| matches!(c.constraint, Constraint::Value(V::Radius { .. })));
    let constraint = named(&radius.expect("the radius").1.name);
    let larger = edited(&after, SketchEdit::SetValue { constraint, value: 2.5 });
    let radii = [round, image[2]].map(|e| match &larger.entity(e).geometry {
        EntityGeometry::Circle(circle) => circle.radius,
        other => panic!("a circle, not {other:?}"),
    });
    assert!(
        (radii[0] - 2.5).abs() < SOLVED && (radii[1] - 1.5).abs() < SOLVED,
        "{radii:?}"
    );
}

#[test]
fn what_hangs_on_an_instance_stays_and_the_same_relation_is_not_made_twice() {
    let (s, sides) = with_rectangle();
    let (s, id) = repeated(&s, &sides, row(15.0, 3));
    let second = there(&s, &sides, (2, 1));
    let corner = s.entity(second[2]).geometry.line().end;
    let (s, made) = s
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(37.0, 14.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: named(&s.point(corner).name),
                    end: created(0, 0),
                }),
                construction: false,
            },
            dimension(V::PointPointDistance {
                a: named(&s.point(corner).name),
                b: created(0, 0),
                value: 10.0,
            }),
            condition(G::HorizontalLine {
                line: named(&s.entity(second[0]).name),
            }),
        ])
        .expect("drawn on the instance");
    let own = entity_id(&s, &made[1][0]);
    let after = dissolved(&s, id);
    assert_eq!(after.entity(own).geometry.line().start, corner);
    let [length, horizontal] = [2, 3].map(|k| after.constraint_id(&made[k][0]).expect("it stays"));
    assert_eq!(after.constraint(length).constraint, s.constraint(length).constraint);
    let (on, _) = relations(&after, &second);
    assert_eq!(on.len(), 4, "the horizontal of the user is that of the seed: {on:?}");
    assert_eq!(
        after.constraint(horizontal).constraint,
        Constraint::Geometric(G::HorizontalLine { line: second[0] })
    );
}

#[test]
fn a_skipped_instance_leaves_nothing_and_one_taken_over_is_the_users_already() {
    let (s, sides) = with_rectangle();
    let (s, _) = repeated(&s, &sides, row(15.0, 4));
    let trimmed = instance(&s, sides[0], (2, 1)).expect("the bottom of the second");
    let s = edited(&s, change(&s, kept_row(4), &[(3, 1)]));
    let cut = SketchEdit::Split {
        entity: named(&s.entity(trimmed).name),
        at: SplitPlace::Nearest(Vec3::new(40.0, 0.0, 0.0)),
    };
    let s = edited(&s, cut);
    let (id, pattern) = s.patterns().next().expect("the pattern");
    assert_eq!(pattern.taken.len(), 1);
    let count = s.entities().count();
    let after = dissolved(&s, id);
    // The seed, two instances, one side of them in two pieces.
    assert_eq!((after.entities().count(), count), (13, 14));
    let second = instance(&s, sides[1], (2, 1)).expect("the right side of the second");
    assert_eq!(relations(&after, &[second]).0, [G::VerticalLine { line: second }]);
}

#[test]
fn a_relation_with_a_point_that_only_the_step_still_ran_to_goes_with_the_step() {
    let mut s = empty();
    let ends = [(0.0, 10.0), (20.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
    let seed = line(&mut s, ends[0], ends[1]);
    constrain(
        &mut s,
        Constraint::Geometric(G::HorizontalPoints { a: ends[0], b: ends[1] }),
    );
    let (s, id) = repeated(&s, &[seed], row(30.0, 2));
    let step = *s.pattern(id).layout.steps().next().expect("a step");
    let copy = instance(&s, seed, (2, 1)).expect("the second line");
    let (step, first) = (
        s.entity(step).geometry.line().clone(),
        s.entity(copy).geometry.line().clone(),
    );
    assert_eq!(
        (step.start, step.end),
        (ends[0], first.start),
        "the step runs to the second line"
    );
    // Of the second line the user keeps the half away from the step.
    let split = SketchEdit::Split {
        entity: named(&s.entity(copy).name),
        at: SplitPlace::Nearest(Vec3::new(40.0, 10.0, 0.0)),
    };
    let halves = edited(&s, split);
    let near = halves.entities_on_point(first.start);
    let near = near
        .into_iter()
        .find(|&e| s.patterns().all(|(_, p)| p.layout.steps().all(|&step| step != e)));
    let near = named(&halves.entity(near.expect("the half at the step")).name);
    let s = edited(&halves, SketchEdit::RemoveEntity { entity: near });
    assert!(s.has_point(first.start), "the step still ends there");
    let after = dissolved(&s, id);
    assert!(!after.has_point(first.start));
    let level =
        |c: &Constraint<SketchPointId, EntityId>| matches!(c, Constraint::Geometric(G::HorizontalPoints { .. }));
    assert_eq!(
        after.constraints().filter(|(_, c)| level(&c.constraint)).count(),
        1,
        "that of the seed"
    );
}

#[test]
fn what_repeats_an_instance_repeats_an_entity_of_the_user_from_then_on() {
    let mut s = empty();
    let ends = [point(&mut s, 1.0, 1.0), point(&mut s, 6.0, 3.0)];
    let seed = line(&mut s, ends[0], ends[1]);
    let (s, first) = repeated(&s, &[seed], row(10.0, 2));
    let image = instance(&s, seed, (2, 1)).expect("the instance");
    let center = s.origin();
    let (s, ring) = repeated(&s, &[image], about(&s, center, 3, None));
    let after = dissolved(&s, first);
    assert_eq!(after.pattern(ring).seeds, [image]);
    assert_eq!(instances(&after).len(), 2);
    // The ring follows the line that was the instance, and the seed of the row stays.
    let end = after.entity(image).geometry.line().end;
    let moved = dragged(&after, end, Vec3::new(18.0, 6.0, 0.0));
    let copy = instance(&moved, image, (2, 1)).expect("the second of the ring");
    let lengths = [image, copy].map(|e| {
        let line = moved.entity(e).geometry.line();
        moved.point(line.start).position.dist(moved.point(line.end).position)
    });
    assert!((lengths[0] - lengths[1]).abs() < SOLVED);
    assert_eq!(moved.point(ends[1]).position, after.point(ends[1]).position);
    // The other way round the row stays, and the ring is dissolved.
    let after = dissolved(&s, ring);
    assert_eq!(after.entity(image).instance.expect("of the row").pattern, first);
}

#[test]
fn a_chain_all_around_stays_closed() {
    // The side of a hexagon whose end is the image of its start.
    let mut s = empty();
    let start = point(&mut s, 10.0, 0.0);
    let aside = point(&mut s, 5.0, 8.0);
    let seed = line(&mut s, start, aside);
    let center = s.origin();
    let (s, _) = repeated(&s, &[seed], about(&s, center, 6, None));
    let image = instance(&s, seed, (2, 1)).expect("the second side");
    let next = s.entity(image).geometry.line().start;
    let merge = SketchEdit::MergePoints {
        keep: named(&s.point(next).name),
        remove: named(&s.point(aside).name),
    };
    let s = edited(&s, merge);
    let (id, _) = s.patterns().next().expect("the pattern");
    let regions = s.regions().expect("the regions").len();
    assert_eq!(regions, 1, "the hexagon is closed");
    let after = dissolved(&s, id);
    assert_eq!(after.regions().expect("the regions").len(), 1);
    assert_eq!((after.entities().count(), after.points().count()), (6, 7));
    assert_eq!(after.analysis().degrees_of_freedom, 12);
}

#[test]
fn edits_of_the_same_batch_come_first() {
    let (s, sides) = with_rectangle();
    let (s, id) = repeated(&s, &sides[..1], row(15.0, 3));
    let remove = |entity: EntityId| SketchEdit::RemoveEntity {
        entity: named(&s.entity(entity).name),
    };
    // Split first, both pieces are in every instance that is left as geometry of the user.
    let split = SketchEdit::Split {
        entity: named(&s.entity(sides[0]).name),
        at: SplitPlace::Nearest(Vec3::new(24.0, 0.0, 0.0)),
    };
    let (after, _) = s.edit(&[split, dissolve(&s, id)]).expect("both");
    assert_eq!((after.patterns().count(), instances(&after).len()), (0, 0));
    assert_eq!(after.entities().count(), 3 + 3 * 2);
    // An instance deleted first is not there.
    let second = instance(&s, sides[0], (2, 1)).expect("the second");
    let (after, _) = s.edit(&[remove(second), dissolve(&s, id)]).expect("both");
    assert!(!after.has_entity(second));
    assert_eq!(after.entities().count(), 4 + 1);
    // A pattern made in the batch, whose instances are named by the next edit.
    let layout = row(15.0, 2);
    let pattern = created(0, 0);
    let batch = [add(&s, &sides[1..2], layout), SketchEdit::DissolvePattern { pattern }];
    let (after, _) = s.edit(&batch).expect("both");
    assert_eq!(after.patterns().count(), 1);
    // A pattern that lost its last seed with the instance it repeated has nothing to dissolve.
    let (both, ring) = repeated(&s, &[second], about(&s, s.origin(), 3, None));
    let (after, _) = both.edit(&[remove(second), dissolve(&both, ring)]).expect("both");
    assert_eq!((after.patterns().count(), after.has_entity(second)), (1, false));
}

#[test]
fn a_later_pattern_gets_names_of_its_own() {
    let (s, sides) = with_rectangle();
    let (s, id) = repeated(&s, &sides, row(15.0, 2));
    let old = s.pattern(id).name.clone();
    let after = dissolved(&s, id);
    let (again, second) = repeated(&after, &sides, row(40.0, 2));
    assert_ne!(again.pattern(second).name, old);
    let names: BTreeMap<Name, usize> = again.entities().fold(BTreeMap::new(), |mut names, (_, e)| {
        *names.entry(e.name.clone()).or_default() += 1;
        names
    });
    assert!(names.values().all(|&count| count == 1));
}

#[test]
fn the_sketch_opens_again_as_it_is() {
    let (s, sides) = with_rectangle();
    let (s, id) = repeated(&s, &sides, about(&s, s.origin(), 5, Some(FRAC_PI_6)));
    let after = dissolved(&s, id);
    let opened = Sketch::from_content(sketch_name(), ground(), after.content()).expect("opens");
    assert_eq!(opened.content(), after.content());
}

#[test]
fn a_ring_in_space_keeps_what_runs_along_its_axis_and_holds_the_rest_to_it() {
    // An upright rectangle beside the z axis of the sketch.
    let s = Sketch::new_spatial(sketch_name(), ground());
    assert_eq!(s.space(), SketchSpace::Spatial);
    let corner = |x: f64, z: f64| SketchEdit::AddPoint {
        position: Vec3::new(x, 2.0, z),
    };
    let side = |start: usize, end: usize| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(start, 0),
            end: created(end, 0),
        }),
        construction: false,
    };
    let mut edits = vec![corner(5.0, 0.0), corner(9.0, 0.0), corner(9.0, 3.0), corner(5.0, 3.0)];
    edits.extend([(0, 1), (1, 2), (2, 3), (3, 0)].map(|(a, b)| side(a, b)));
    edits.extend([4, 6].map(|k| condition(G::HorizontalLine { line: created(k, 0) })));
    edits.extend([5, 7].map(|k| condition(G::DepthLine { line: created(k, 0) })));
    // The axis along z.
    edits.extend([0.0, 1.0].map(|z| SketchEdit::AddPoint {
        position: Vec3::new(0.0, 0.0, z),
    }));
    edits.push(side(12, 13));
    let (s, names) = s.edit(&edits).expect("drawn");
    let sides: Vec<EntityId> = (4..8).map(|k| entity_id(&s, &names[k][0])).collect();
    let layout = |count, angle: Option<f64>| {
        let axis = PatternAxis::Line(named(&names[14][0]));
        match about(&s, s.origin(), count, angle) {
            PatternSpec::Circular { count, turn, .. } => PatternSpec::Circular { axis, count, turn },
            linear => linear,
        }
    };
    let (ring, id) = repeated(&s, &sides, layout(3, Some(FRAC_PI_6)));
    let second = there(&ring, &sides, (2, 1));
    let after = dissolved(&ring, id);
    let expected = [
        G::DepthLine { line: second[1] },
        G::DepthLine { line: second[3] },
        G::Perpendicular {
            curve_a: second[1],
            curve_b: second[0],
        },
        G::Parallel {
            line_a: second[0],
            line_b: second[2],
        },
    ];
    assert_eq!(relations(&after, &second), (expected.to_vec(), 0));
    assert_rows_match_quotients(&after);
    // A quarter turn takes x to y.
    let (ring, id) = repeated(&s, &sides, layout(3, Some(FRAC_PI_2)));
    let second = there(&ring, &sides, (2, 1));
    let after = dissolved(&ring, id);
    assert!(
        relations(&after, &second)
            .0
            .contains(&G::VerticalLine { line: second[0] })
    );
}

#[test]
fn a_step_another_pattern_lies_about_stays() {
    // A row whose step is the axis of a ring.
    let (s, [first, _, spline, _]) = in_space();
    let (s, id) = repeated(&s, &[first], row(30.0, 3));
    let step = *s.pattern(id).layout.steps().next().expect("the step");
    let layout = PatternSpec::Circular {
        axis: PatternAxis::Line(named(&s.entity(step).name)),
        count: 3,
        turn: None,
    };
    let (s, ring) = repeated(&s, &[spline], layout);
    let after = dissolved(&s, id);
    assert!(after.has_entity(step) && !after.is_step(step));
    assert_eq!(after.pattern(ring), s.pattern(ring));
    // Once the ring is dissolved as well the line is one of the user, which stays.
    let after = dissolved(&after, ring);
    assert!(after.has_entity(step));
}

#[test]
fn every_kind_of_curve_in_space_stays_where_it_is() {
    let (s, [first, arc, spline, along]) = in_space();
    let axis = PatternAxis::Line(named(&s.entity(along).name));
    let layout = PatternSpec::Circular {
        axis,
        count: 5,
        turn: None,
    };
    let (s, id) = repeated(&s, &[first, arc, spline], layout);
    let after = dissolved(&s, id);
    // Dissolved, an arc of an instance is an arc like any other: another solve leaves it where it is.
    let (again, _) = after.edit(&[]).expect("solves");
    for (p, point) in after.points() {
        assert!(again.point(p).position.coincides(point.position, SOLVED));
    }
}

#[test]
fn a_circle_keeps_the_radius_it_has() {
    let mut s = empty();
    let center = point(&mut s, 3.0, 0.0);
    let round = circle(&mut s, center, 2.0);
    let (s, id) = repeated(&s, &[round], row(10.0, 3));
    let image = instance(&s, round, (3, 1)).expect("the third");
    let after = dissolved(&s, id);
    let EntityGeometry::Circle(CircleEntity { center, radius }) = after.entity(image).geometry else {
        panic!("a circle");
    };
    assert_eq!(radius, 2.0);
    assert!(
        after
            .point(center)
            .position
            .coincides(Vec3::new(23.0, 0.0, 0.0), SOLVED)
    );
    assert_eq!(after.analysis().degrees_of_freedom, 3 * 3);
}
