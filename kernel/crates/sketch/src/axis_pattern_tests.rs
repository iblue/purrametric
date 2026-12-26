//! Tests of the circular patterns about a line in a spatial sketch: where the instances lie, how the arc of the step
//! follows the line and the seed, what an instance that is held holds, and what becomes of the pattern when its line is
//! cut, moved by the model or deleted.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, PI, TAU};
use std::sync::Arc;

use pm_geometry::{Circle, Curve, Frame};
use pm_naming::{EntityKind, Reference, Token};
use pm_numerics::{Transform, Vec3};

use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{EntityGeometry, FixedCurveEntity, LineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, PatternId, SketchPointId};
use crate::pattern::{AngularStep, PatternAngle, PatternAxis, PatternLayout, PatternSpec, Spacing, StepSpec};
use crate::pattern_tests::{add, change, edited, in_space, instance, instances, repeated, row};
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{
    Nowhere, SOLVED, assert_rows_match_quotients, created, empty, ground, line, model, named, point, projected_in,
    sketch_name,
};

/// So many instances about the line `axis`: a full turn, or one every `angle`.
fn about(s: &Sketch, axis: EntityId, count: u32, angle: Option<f64>) -> PatternSpec<SketchRef, SketchRef> {
    PatternSpec::Circular {
        axis: PatternAxis::Line(named(&s.entity(axis).name)),
        count,
        turn: angle.map(|angle| new_step(angle, false, Spacing::Step)),
    }
}

/// A new step that opens by `angle`.
fn new_step(angle: f64, reverse: bool, spacing: Spacing) -> PatternAngle {
    PatternAngle {
        step: StepSpec::New(AngularStep { reverse, angle }),
        spacing,
    }
}

/// The ends of a line.
fn ends(s: &Sketch, line: EntityId) -> [Vec3; 2] {
    let line = s.entity(line).geometry.line();
    [line.start, line.end].map(|p| s.point(p).position)
}

/// Checks that every point of the instance `k` steps on lies where the turn by `k` times `angle` about the line takes
/// that of the seed.
fn assert_turned(s: &Sketch, seed: EntityId, axis: EntityId, k: u32, angle: f64) {
    let [from, to] = ends(s, axis);
    let turn = Transform::from_rotation_about(from, to - from, angle * f64::from(k));
    let image = instance(s, seed, (k + 1, 1)).unwrap_or_else(|| panic!("the instance {k} steps on is there"));
    let [of, images] = [seed, image].map(|e| s.entity(e).geometry.points());
    for (of, image) in of.into_iter().zip(images) {
        let (from, to) = (s.point(of).position, s.point(image).position);
        let expected = turn.apply_point(from);
        assert!(
            to.coincides(expected, SOLVED),
            "{k} steps on: {from:?} went to {to:?}, not to {expected:?}"
        );
    }
}

/// The step of a pattern about a line, an arc.
fn step(s: &Sketch, id: PatternId) -> EntityId {
    *s.pattern(id).layout.steps().next().expect("the step")
}

/// Checks that the arc of the step lies across the line, with its centre on it, and opens by `angle`.
fn assert_step_across(s: &Sketch, id: PatternId, axis: EntityId, angle: f64) {
    let [from, to] = ends(s, axis);
    let along = (to - from).normalized().expect("a line");
    let arc = s.entity(step(s, id)).geometry.arc();
    let [center, start, mid, end] = [arc.center, arc.start, arc.mid, arc.end].map(|p| s.point(p).position);
    assert!(
        center.coincides(start.nearest_on_line(from, along), SOLVED),
        "the centre {center:?} is on the line across from the start"
    );
    for (share, place) in [(0.5, mid), (1.0, end)] {
        let turned = [1.0, -1.0].map(|sense| {
            let turn = Transform::from_rotation_about(from, along, sense * angle * share);
            turn.apply_point(start).dist(place)
        });
        assert!(
            turned[0].min(turned[1]) < SOLVED,
            "{turned:?} beside its place at {share}"
        );
    }
}

/// The value of a dimension changed.
fn with_value(s: &Sketch, step: EntityId, value: f64) -> Sketch {
    let dimension = s.step_dimension(step).expect("the dimension of the step");
    let constraint = named(&s.constraint(dimension).name);
    edited(s, SketchEdit::SetValue { constraint, value })
}

#[test]
fn a_full_turn_about_a_line_repeats_every_kind_of_curve() {
    let (s, [first, arc, spline, along]) = in_space();
    let seeds = [first, arc, spline];
    let (s, id) = repeated(&s, &seeds, about(&s, along, 5, None));
    for seed in seeds {
        for k in 1..5 {
            assert_turned(&s, seed, along, k, TAU / 5.0);
        }
    }
    // The arc of an instance runs on from its line, as that of the seed does.
    let [line, round] = [first, arc].map(|seed| instance(&s, seed, (3, 1)).expect("the third instance"));
    assert_eq!(s.entity(line).geometry.line().end, s.entity(round).geometry.arc().start);
    let places = s.pattern_places(id);
    let [from, to] = ends(&s, along);
    let turn = Transform::from_rotation_about(from, to - from, TAU * 0.8);
    let start = s.point(s.entity(first).geometry.line().start).position;
    assert_eq!(places.len(), 5);
    assert!(places[4].position.coincides(turn.apply_point(start), SOLVED));
    assert_rows_match_quotients(&s);
}

#[test]
fn a_step_about_a_line_is_an_arc_across_it_with_a_centre_of_its_own() {
    let (s, [first, _, spline, along]) = in_space();
    // A small angle, a right one, half a turn, where the arc has its ends in one line with its centre, and more.
    for angle in [0.1, FRAC_PI_2, PI, 5.5] {
        for reverse in [false, true] {
            let layout = PatternSpec::Circular {
                axis: PatternAxis::Line(named(&s.entity(along).name)),
                count: 4,
                turn: Some(new_step(angle, reverse, Spacing::Step)),
            };
            let free = s.analysis().degrees_of_freedom;
            let (after, made) = s.edit(&[add(&s, &[first, spline], layout)]).expect("the pattern");
            let (id, _) = after.patterns().next().expect("the pattern");
            assert_step_across(&after, id, along, angle);
            let turned = if reverse { -angle } else { angle };
            for seed in [first, spline] {
                for k in 1..4 {
                    assert_turned(&after, seed, along, k, turned);
                }
            }
            // The pattern, the step, its centre, its middle and its end, and the dimension: nothing the user has to
            // hold, and nothing free that was not.
            assert_eq!(made[0].len(), 6, "{:?}", made[0]);
            let arc = after.entity(step(&after, id)).geometry.arc();
            let points = [arc.center, arc.mid, arc.end].map(|p| after.point(p).name.clone());
            assert_eq!(made[0][2..5], points);
            assert_eq!(after.constraints().count(), s.constraints().count() + 1);
            assert_eq!(after.analysis().degrees_of_freedom, free, "at {angle}");
            assert_rows_match_quotients(&after);
        }
    }
}

#[test]
fn an_angle_over_the_whole_range_about_a_line_is_divided() {
    let (s, [first, _, _, along]) = in_space();
    let layout = PatternSpec::Circular {
        axis: PatternAxis::Line(named(&s.entity(along).name)),
        count: 5,
        turn: Some(new_step(PI, false, Spacing::Whole)),
    };
    let (s, id) = repeated(&s, &[first], layout);
    for k in 1..5 {
        assert_turned(&s, first, along, k, PI / 4.0);
    }
    // Another number divides the same range.
    let layout = PatternSpec::Circular {
        axis: PatternAxis::Line(named(&s.entity(along).name)),
        count: 3,
        turn: Some(PatternAngle {
            step: StepSpec::Kept,
            spacing: Spacing::Whole,
        }),
    };
    let s = edited(&s, change(&s, layout, &[]));
    assert_step_across(&s, id, along, PI);
    for k in 1..3 {
        assert_turned(&s, first, along, k, PI / 2.0);
    }
    assert!(instance(&s, first, (4, 1)).is_none());
}

#[test]
fn a_new_angle_about_a_line_moves_the_instances_and_leaves_the_seed() {
    let (s, [first, _, _, along]) = in_space();
    let before = [ends(&s, first), ends(&s, along)];
    let (mut s, id) = repeated(&s, &[first], about(&s, along, 4, Some(0.5)));
    // Up to beyond a half turn, where the arc comes to lie on the other side of its chord, and back.
    for angle in [1.0, 2.5, 4.0, 6.0, 3.0, 0.2] {
        s = with_value(&s, step(&s, id), angle);
        assert_eq!([ends(&s, first), ends(&s, along)], before, "the seed and the line stay");
        assert_step_across(&s, id, along, angle);
        for k in 1..4 {
            assert_turned(&s, first, along, k, angle);
        }
    }
}

#[test]
fn without_its_dimension_the_step_about_a_line_opens_and_nothing_else() {
    let (s, [first, _, _, along]) = in_space();
    let (s, id) = repeated(&s, &[first], about(&s, along, 4, Some(FRAC_PI_3)));
    let free = s.analysis().degrees_of_freedom;
    let dimension = s.step_dimension(step(&s, id)).expect("its dimension");
    let constraint = named(&s.constraint(dimension).name);
    let s = edited(&s, SketchEdit::RemoveConstraint { constraint });
    assert_eq!(s.analysis().degrees_of_freedom, free + 1);
    // The end of the step pulled to beyond a quarter turn takes the instances along.
    let end = s.entity(step(&s, id)).geometry.arc().end;
    let [from, to] = ends(&s, along);
    let start = s.point(s.entity(first).geometry.line().start).position;
    let place = Transform::from_rotation_about(from, to - from, 1.9).apply_point(start);
    let s = s.drag(&s.point(end).name, place).expect("the step opens");
    let opened = s.point(end).position;
    assert!(opened.coincides(place, 1e-2), "{opened:?} instead of {place:?}");
    let arc = s.entity(step(&s, id)).geometry.arc();
    let [center, start, end] = [arc.center, arc.start, arc.end].map(|p| s.point(p).position);
    let axis = (ends(&s, along)[1] - ends(&s, along)[0]).normalized().expect("a line");
    let angle = (start - center).angle_about(end - center, axis);
    assert_step_across(&s, id, along, angle);
    for k in 1..4 {
        assert_turned(&s, first, along, k, angle);
    }
}

#[test]
fn a_moved_line_takes_the_step_and_the_instances_along() {
    let (s, [first, _, _, along]) = in_space();
    let far = s.entity(along).geometry.line().end;
    let name = s.point(far).name.clone();
    for angle in [None, Some(FRAC_PI_3), Some(4.0)] {
        let (mut s, id) = repeated(&s, &[first], about(&s, along, 4, angle));
        let seed = ends(&s, first);
        // The end of the line all the way around its start, past the direction it had turned over.
        for k in 1..=24 {
            let turned = TAU * f64::from(k) / 24.0;
            let around = Transform::from_rotation_about(Vec3::new(20.0, 0.0, 0.0), Vec3::new(0.3, 1.0, -0.2), turned);
            s = s
                .drag(&name, around.apply_point(Vec3::new(21.0, 2.0, 2.0)))
                .expect("the line is free");
            let share = angle.unwrap_or(TAU / 4.0);
            for k in 1..4 {
                assert_turned(&s, first, along, k, share);
            }
            if let Some(angle) = angle {
                assert_step_across(&s, id, along, angle);
            }
        }
        for (was, is) in seed.into_iter().zip(ends(&s, first)) {
            assert!(was.coincides(is, 1e-2), "{was:?} went to {is:?}");
        }
    }
}

#[test]
fn what_holds_an_instance_about_a_line_holds_the_seed() {
    let (s, [first, _, _, along]) = in_space();
    for angle in [None, Some(FRAC_PI_3)] {
        let mut s = s.clone();
        // The line held, so that an instance that is pulled takes the seed along and nothing else.
        let line = s.entity(along).geometry.line().clone();
        for p in [line.start, line.end] {
            s = edited(&s, held(&s, p));
        }
        let (s, _) = repeated(&s, &[first], about(&s, along, 4, angle));
        let free = s.analysis().degrees_of_freedom;
        let last = instance(&s, first, (4, 1)).expect("the last instance");
        let end = s.entity(last).geometry.line().end;
        let place = s.point(end).position + Vec3::new(1.0, -2.0, 3.0);
        let s = s.drag(&s.point(end).name, place).expect("it goes there");
        let there = s.point(end).position;
        assert!(there.coincides(place, 1e-2), "{there:?} instead of {place:?}");
        for k in 1..4 {
            assert_turned(&s, first, along, k, angle.unwrap_or(TAU / 4.0));
        }
        let s = edited(&s, held(&s, end));
        assert_eq!(s.analysis().degrees_of_freedom, free - 3);
        let of = s.entity(first).geometry.line().end;
        assert!(
            s.analysis().is_determined(&s.point(of).name),
            "the seed is held through its instance"
        );
        assert_rows_match_quotients(&s);
    }
}

/// The edit that holds a point where it is.
fn held(s: &Sketch, p: SketchPointId) -> SketchEdit {
    SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(G::Fix {
            point: named(&s.point(p).name),
        }),
    }
}

/// The edit that cuts the line in two halfway.
fn split(s: &Sketch, entity: EntityId) -> SketchEdit {
    let [from, to] = ends(s, entity);
    SketchEdit::Split {
        entity: named(&s.entity(entity).name),
        at: SplitPlace::Nearest((from + to) * 0.5),
    }
}

/// What the only pattern lies about.
fn axis(s: &Sketch) -> EntityId {
    let (_, pattern) = s.patterns().next().expect("the pattern");
    match pattern.layout {
        PatternLayout::Circular {
            axis: PatternAxis::Line(line),
            ..
        } => line,
        ref other => panic!("a pattern about a line: {other:?}"),
    }
}

#[test]
fn a_pattern_stays_about_what_is_left_of_a_line_that_is_cut() {
    let (s, [first, _, _, along]) = in_space();
    for angle in [None, Some(FRAC_PI_3)] {
        let (s, id) = repeated(&s, &[first], about(&s, along, 3, angle));
        let was = instances(&s);
        let s = edited(&s, split(&s, along));
        assert_eq!(instances(&s), was, "the instances keep their names");
        let piece = axis(&s);
        assert_eq!(ends(&s, piece)[0], Vec3::new(20.0, 0.0, 0.0));
        for k in 1..3 {
            assert_turned(&s, first, piece, k, angle.unwrap_or(TAU / 3.0));
        }
        if let Some(angle) = angle {
            assert_step_across(&s, id, piece, angle);
        }
    }
}

#[test]
fn a_pattern_goes_with_its_line_and_its_step() {
    let (s, [first, _, _, along]) = in_space();
    let (before, _) = s.edit(&[]).expect("the sketch solves");
    let (s, id) = repeated(&s, &[first], about(&s, along, 3, Some(1.0)));
    for (gone, entities) in [(along, 1), (step(&s, id), 0)] {
        let remove = SketchEdit::RemoveEntity {
            entity: named(&s.entity(gone).name),
        };
        let s = edited(&s, remove);
        assert_eq!(s.patterns().count(), 0);
        assert_eq!(s.entities().count(), before.entities().count() - entities);
        assert_eq!(s.points().count(), before.points().count() - 2 * entities);
        assert_eq!(s.constraints().count(), before.constraints().count());
    }
    // And with the pattern the step and its centre go.
    let (_, pattern) = s.patterns().next().expect("the pattern");
    let remove = SketchEdit::RemovePattern {
        pattern: named(&pattern.name),
    };
    let s = edited(&s, remove);
    assert_eq!(s.points().count(), before.points().count());
    assert_eq!(s.entities().count(), before.entities().count());
}

#[test]
fn a_line_can_be_repeated_about_itself_and_an_instance_can_be_a_line_to_turn_about() {
    let (s, [first, _, _, along]) = in_space();
    // The line lies on every one of its images.
    let (s, _) = repeated(&s, &[first, along], about(&s, along, 3, Some(1.0)));
    for k in 1..3 {
        assert_turned(&s, first, along, k, 1.0);
        assert_turned(&s, along, along, k, 1.0);
    }
    // The second instance of a row is what another pattern lies about: what pulls an instance of the latter reaches it.
    let (s, [first, _, spline, along]) = in_space();
    let (s, _) = repeated(&s, &[along], row(10.0, 3));
    let image = instance(&s, along, (2, 1)).expect("the second line");
    let (s, id) = {
        let after = edited(&s, add(&s, &[first, spline], about(&s, image, 3, Some(1.0))));
        let (id, _) = after.patterns().last().expect("the pattern");
        (after, id)
    };
    assert_step_across(&s, id, image, 1.0);
    assert_turned(&s, first, image, 2, 1.0);
    // Taken over by the user, it is what the pattern lies about still.
    let after = edited(&s, split(&s, image));
    let PatternLayout::Circular { axis, .. } = after.pattern(id).layout else {
        panic!("about a line")
    };
    let PatternAxis::Line(own) = axis else {
        panic!("about a line")
    };
    assert!(after.entity(own).instance.is_none());
    assert_turned(&after, first, own, 2, 1.0);
    // A cut of the seed of the row reaches it in the second instance.
    let after = edited(&s, split(&s, along));
    let PatternLayout::Circular { axis, .. } = after.pattern(id).layout else {
        panic!("about a line")
    };
    let PatternAxis::Line(piece) = axis else {
        panic!("about a line")
    };
    assert!(after.entity(piece).instance.is_some());
    assert_turned(&after, first, piece, 2, 1.0);
}

#[test]
fn a_pattern_goes_with_the_row_whose_instance_it_lies_about() {
    // A line of the user ends on an instance of the row and is repeated about another instance of it: with the row its
    // end becomes a point of the user, while the instances of the line have no axis any more.
    let (s, [first, _, spline, along]) = in_space();
    let (s, row_id) = repeated(&s, &[first, along], row(10.0, 3));
    let [image, axis] = [first, along].map(|seed| instance(&s, seed, (2, 1)).expect("the second instance"));
    let on_image = SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: named(&s.point(s.entity(image).geometry.line().start).name),
            end: named(&s.point(s.entity(spline).geometry.points()[0]).name),
        }),
        construction: false,
    };
    let (s, made) = s.edit(&[on_image]).expect("a line");
    let own = s.entity_id(&made[0][0]).expect("the line");
    for angle in [None, Some(1.0)] {
        let s = edited(&s, add(&s, &[own], about(&s, axis, 3, angle)));
        assert_eq!(s.patterns().count(), 2);
        let after = edited(
            &s,
            SketchEdit::RemovePattern {
                pattern: named(&s.pattern(row_id).name),
            },
        );
        assert_eq!(after.patterns().count(), 0);
        assert!(instances(&after).is_empty());
        assert!(after.has_entity(own), "the line stays, on a point of its own");
    }
}

#[test]
fn a_pattern_about_its_own_instance_is_refused() {
    let (s, [first, _, spline, along]) = in_space();
    let (s, _) = repeated(&s, &[first], about(&s, along, 3, None));
    let image = instance(&s, first, (2, 1)).expect("the second instance");
    let (_, pattern) = s.patterns().next().expect("the pattern");
    let of_itself = Some(SketchError::PatternOfItself(pattern.name.clone()));
    assert_eq!(s.edit(&[change(&s, about(&s, image, 3, None), &[])]).err(), of_itself);
    // Nor about a line drawn between points of its instances.
    let ends = s.entity(image).geometry.line().clone();
    let drawn = SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: named(&s.point(s.entity(spline).geometry.points()[0]).name),
            end: named(&s.point(ends.end).name),
        }),
        construction: true,
    };
    let (s, made) = s.edit(&[drawn]).expect("a line");
    let on_image = s.entity_id(&made[0][0]).expect("the line");
    assert_eq!(
        s.edit(&[change(&s, about(&s, on_image, 3, None), &[])]).err(),
        of_itself
    );
}

#[test]
fn an_axis_is_a_line_in_space_and_a_point_in_the_plane() {
    let (s, [first, arc, spline, along]) = in_space();
    let name = |e: EntityId| s.entity(e).name.clone();
    let refused = |layout| s.edit(&[add(&s, &[first], layout)]).err();
    let center = |turn| PatternSpec::Circular {
        axis: PatternAxis::Center(named(&s.point(s.origin()).name)),
        count: 3,
        turn,
    };
    for turn in [None, Some(new_step(1.0, false, Spacing::Step))] {
        assert_eq!(refused(center(turn)), Some(SketchError::PlanarOnly(None)));
    }
    for angle in [None, Some(1.0)] {
        for curve in [arc, spline] {
            assert_eq!(
                refused(about(&s, curve, 3, angle)),
                Some(SketchError::WrongEntityKind(name(curve)))
            );
        }
    }
    // A step needs a point of the seeds beside the line.
    assert_eq!(
        s.edit(&[add(&s, &[along], about(&s, along, 3, Some(1.0)))]).err(),
        Some(SketchError::Degenerate(name(along)))
    );
    // A kept step stays about its line.
    let (s, _) = repeated(&s, &[spline], about(&s, along, 3, Some(1.0)));
    let kept = PatternSpec::Circular {
        axis: PatternAxis::Line(named(&s.entity(first).name)),
        count: 3,
        turn: Some(PatternAngle {
            step: StepSpec::Kept,
            spacing: Spacing::Step,
        }),
    };
    assert!(matches!(
        s.edit(&[change(&s, kept, &[])]).err(),
        Some(SketchError::WrongEntityKind(_))
    ));
    // With a new one it goes over to another.
    let after = edited(&s, change(&s, about(&s, first, 3, Some(1.0)), &[]));
    assert_eq!(axis(&after), first);
    assert_turned(&after, spline, first, 2, 1.0);

    let mut s = empty();
    let [a, b, c, d] = [(0.0, 0.0), (5.0, 1.0), (10.0, 0.0), (10.0, 7.0)].map(|(x, y)| point(&mut s, x, y));
    let (seed, upright) = (line(&mut s, a, b), line(&mut s, c, d));
    let name = s.entity(upright).name.clone();
    for angle in [None, Some(1.0)] {
        assert_eq!(
            s.edit(&[add(&s, &[seed], about(&s, upright, 3, angle))]).err(),
            Some(SketchError::SpatialOnly(name.clone()))
        );
    }
}

/// A sketch in space with an edge of the model and a line beside it, repeated about the edge every `angle`.
fn about_an_edge(edge: [Vec3; 2], angle: Option<f64>) -> (Sketch, [EntityId; 2], PatternId) {
    let s = Sketch::new_spatial(sketch_name(), ground());
    let at = |x: f64, y: f64, z: f64| SketchEdit::AddPoint {
        position: Vec3::new(x, y, z),
    };
    let (s, made) = s
        .edit(&[
            SketchEdit::AddDerivation {
                kind: DerivationKind::Convert,
                sources: vec![Reference::restore(EntityKind::Edge, model(1))],
                construction: true,
                derived: on_edge(edge),
            },
            at(12.0, 1.0, 3.0),
            at(15.0, -2.0, 8.0),
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(1, 0),
                    end: created(2, 0),
                }),
                construction: false,
            },
        ])
        .expect("drawn");
    let axis = made[0]
        .iter()
        .find_map(|name| s.entity_id(name).ok())
        .expect("the edge");
    let seed = s.entity_id(&made[3][0]).expect("the line");
    let (s, id) = repeated(&s, &[seed], about(&s, axis, 5, angle));
    (s, [seed, axis], id)
}

/// What the edge yields where it runs between two places, in a spatial sketch.
fn on_edge([from, to]: [Vec3; 2]) -> Derived {
    projected_in(SketchSpace::Spatial, &[(1, from, to)])
}

#[test]
fn a_pattern_about_an_edge_follows_the_model() {
    let edge = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 20.0)];
    let moves: [[Vec3; 2]; 4] = [
        // Beside itself, tilted, turned over, and far away.
        [Vec3::new(3.0, -2.0, 0.0), Vec3::new(3.0, -2.0, 20.0)],
        [Vec3::new(0.0, 0.0, 0.0), Vec3::new(8.0, 3.0, 18.0)],
        [Vec3::new(0.0, 0.0, 20.0), Vec3::new(1.0, 0.0, 0.0)],
        [Vec3::new(-300.0, 200.0, 50.0), Vec3::new(-300.0, 215.0, 60.0)],
    ];
    for angle in [None, Some(FRAC_PI_3), Some(4.5)] {
        let (s, [seed, axis], id) = about_an_edge(edge, angle);
        let was = ends(&s, seed);
        for to in moves {
            let moved = s.with_derived(&[on_edge(to)], &Nowhere).expect("the sketch follows");
            let moved = moved.solve().expect("it solves");
            assert_eq!(ends(&moved, seed), was, "{to:?}: the seed stays");
            assert_eq!(ends(&moved, axis), to);
            for k in 1..5 {
                assert_turned(&moved, seed, axis, k, angle.unwrap_or(TAU / 5.0));
            }
            if let Some(angle) = angle {
                assert_step_across(&moved, id, axis, angle);
            }
        }
    }
}

#[test]
fn an_edge_that_is_straight_no_more_is_no_line_to_turn_about() {
    let (s, [_, axis], _) = about_an_edge([Vec3::ZERO, Vec3::Z * 20.0], Some(1.0));
    let round = Circle::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"), 10.0);
    let mut bent = Derived::in_space(SketchSpace::Spatial);
    let key = DerivedKey::new(Token::Projected, vec![model(1)]);
    let geometry = EntityGeometry::FixedCurve(FixedCurveEntity {
        curve: Arc::new(Curve::Circle(round)),
        t0: 0.0,
        t1: TAU,
        ends: None,
        on_faces: None,
    });
    bent.entity(key, geometry);
    let name = s.entity(axis).name.clone();
    assert_eq!(
        s.with_derived(&[bent], &Nowhere).err(),
        Some(SketchError::WrongEntityKind(name))
    );
}

#[test]
fn a_pattern_about_a_line_is_the_same_from_its_content() {
    let (s, [first, _, spline, along]) = in_space();
    for angle in [None, Some(FRAC_PI_3)] {
        let (s, _) = repeated(&s, &[first, spline], about(&s, along, 4, angle));
        let content = s.content();
        let read = Sketch::from_content(s.name().clone(), *s.frame(), content.clone()).expect("the content is sound");
        assert_eq!(read.content(), content);
        // The same change comes to the same sketch.
        let edit = |s: &Sketch| edited(s, change(s, about(s, axis(s), 6, None), &[(3, 1)]));
        assert_eq!(edit(&s).content(), edit(&read).content());
    }
}

#[test]
fn a_dimension_between_instances_about_a_line_moves_the_seed() {
    let (s, [first, _, _, along]) = in_space();
    let line = s.entity(along).geometry.line().clone();
    let (s, _) = s
        .edit(&[held(&s, line.start), held(&s, line.end)])
        .expect("the line is held");
    let (s, _) = repeated(&s, &[first], about(&s, along, 6, None));
    // Neighbours of six about a circle lie as far apart as they lie from the line.
    let ends_of = |s: &Sketch, k: u32| {
        s.entity(instance(s, first, (k, 1)).expect("there"))
            .geometry
            .line()
            .start
    };
    let (a, b) = (ends_of(&s, 3), ends_of(&s, 4));
    let distance = SketchEdit::AddConstraint {
        constraint: Constraint::Value(V::PointPointDistance {
            a: named(&s.point(a).name),
            b: named(&s.point(b).name),
            value: 9.0,
        }),
    };
    let s = edited(&s, distance);
    let start = s.point(s.entity(first).geometry.line().start).position;
    let [from, to] = ends(&s, along);
    let foot = start.nearest_on_line(from, (to - from).normalized().expect("a line"));
    assert!(
        (start.dist(foot) - 9.0).abs() < SOLVED,
        "{} from the line",
        start.dist(foot)
    );
    assert_rows_match_quotients(&s);
}
