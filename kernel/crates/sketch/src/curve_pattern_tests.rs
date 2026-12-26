//! Tests of the patterns along a curve, in the plane and in space: where the instances lie along every kind of curve,
//! how they go with the curve and the seed, what an instance that is held holds, and what becomes of the pattern when
//! its curve is cut, moved by the model or deleted.

use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use pm_expression::Expression;
use pm_geometry::{Circle, CubicEnds, Curve, CurveEval, Frame};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Transform, Vec3, cos, sin};

use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V, ValueRange};
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{
    ArcEntity, ControlPointSplineEntity, EntityGeometry, FixedCurveEntity, InterpolatingSplineEntity, LineEntity,
};
use crate::error::SketchError;
use crate::id::{EntityId, PatternId, SketchPointId};
use crate::pattern::{CurveDirection, CurveSpacing, PatternExpressions, PatternLayout, PatternNumbers, PatternSpec};
use crate::pattern_tests::{add, change, edited, instance, instances, repeated, row};
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{
    Nowhere, SOLVED, assert_rows_match_quotients, circle, created, empty, entity, ground, line, model, motion_along,
    named, point, projected_in, sketch_name,
};

/// How far an instance may lie from where the check finds it: that goes along the curve in small steps.
const NEAR: f64 = 1e-6;

/// The kinds of curves a pattern goes along.
const KINDS: [&str; 6] = [
    "line",
    "arc",
    "spline",
    "closed spline",
    "control points",
    "closed control points",
];

/// A sketch with a line, the seed, and a curve of the kind `kind`, in the plane or in space, in this order.
fn drawn(space: SketchSpace, kind: &str) -> (Sketch, [EntityId; 2]) {
    let s = match space {
        SketchSpace::Planar => Sketch::new(sketch_name(), ground()),
        SketchSpace::Spatial => Sketch::new_spatial(sketch_name(), ground()),
    };
    let z = |z: f64| match space {
        SketchSpace::Planar => 0.0,
        SketchSpace::Spatial => z,
    };
    // Those of an arc lie on the circle of radius 10 about (20, 0), in space in a plane that leans about the x axis.
    let lean = |x: f64, y: f64| match space {
        SketchSpace::Planar => Vec3::new(x, y, 0.0),
        SketchSpace::Spatial => Vec3::new(x, 0.8 * y, 0.6 * y),
    };
    let places = match kind {
        "line" => vec![Vec3::new(10.0, 0.0, 0.0), Vec3::new(22.0, 9.0, z(20.0))],
        "arc" => vec![lean(20.0, 0.0), lean(30.0, 0.0), lean(20.0, 10.0), lean(10.0, 0.0)],
        _ => vec![
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(16.0, 7.0, z(4.0)),
            Vec3::new(27.0, 5.0, z(12.0)),
            Vec3::new(31.0, -6.0, z(15.0)),
            Vec3::new(20.0, -9.0, z(8.0)),
        ],
    };
    let at = |k: usize| created(4 + k, 0);
    let all: Vec<SketchRef> = (0..places.len()).map(at).collect();
    let is_closed = kind.starts_with("closed");
    let geometry = match kind {
        "line" => EntityGeometry::Line(LineEntity {
            start: at(0),
            end: at(1),
        }),
        "arc" => EntityGeometry::Arc(ArcEntity {
            center: at(0),
            start: at(1),
            mid: at(2),
            end: at(3),
        }),
        "spline" | "closed spline" => EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: all,
            ends: match is_closed {
                true => CubicEnds::Closed,
                false => CubicEnds::Open([None, None]),
            },
            nodes: None,
        }),
        _ => EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: all,
            degree: 3,
            closed: is_closed,
            knots: None,
        }),
    };
    let entity = |geometry| SketchEdit::AddEntity {
        geometry,
        construction: false,
    };
    let mut edits = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(1.0, 1.0, z(2.0)),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(4.0, -2.0, z(5.0)),
        },
        entity(EntityGeometry::Line(LineEntity {
            start: created(0, 0),
            end: created(1, 0),
        })),
        // Keeps the places of the curve at the same numbers for every kind.
        SketchEdit::AddPoint {
            position: Vec3::new(-20.0, 0.0, 0.0),
        },
    ];
    edits.extend(places.into_iter().map(|position| SketchEdit::AddPoint { position }));
    edits.push(entity(geometry));
    let (s, made) = s.edit(&edits).expect("the sketch is drawn");
    let ids = [2, edits.len() - 1].map(|k| s.entity_id(&made[k][0]).expect("drawn"));
    (s, ids)
}

/// Every kind of curve in the plane and in space.
fn all_drawn() -> impl Iterator<Item = (String, Sketch, [EntityId; 2])> {
    [SketchSpace::Planar, SketchSpace::Spatial]
        .into_iter()
        .flat_map(|space| {
            KINDS.into_iter().map(move |kind| {
                let (s, ids) = drawn(space, kind);
                (format!("{kind} in {space:?}"), s, ids)
            })
        })
}

/// So many instances along the curve, turned with it.
fn along(s: &Sketch, path: EntityId, count: u32, spacing: CurveSpacing) -> CurveDirection<SketchRef> {
    CurveDirection {
        path: named(&s.entity(path).name),
        count,
        spacing,
        reverse: false,
        turned: true,
    }
}

/// How the pattern goes along its curve.
fn direction(s: &Sketch, id: PatternId) -> CurveDirection<EntityId> {
    match s.pattern(id).layout {
        PatternLayout::Along(along) => along,
        ref other => panic!("a pattern along a curve: {other:?}"),
    }
}

/// Checks that every instance of the pattern lies where its curve takes the seed, found another way.
fn assert_along(s: &Sketch, id: PatternId, case: &str) {
    let pattern = s.pattern(id);
    let direction = direction(s, id);
    for steps in pattern.made() {
        let motion = motion_along(s, &direction, steps.first);
        for &seed in &pattern.seeds {
            let image = instance(s, seed, steps.index()).unwrap_or_else(|| panic!("{case}: {steps:?} is there"));
            let [of, images] = [seed, image].map(|e| s.entity(e).geometry.points());
            for (of, image) in of.into_iter().zip(images) {
                let (from, to) = (s.point(of).position, s.point(image).position);
                let expected = motion.apply_point(from);
                assert!(
                    to.coincides(expected, NEAR),
                    "{case}, {steps:?}: {from:?} went to {to:?}, not to {expected:?}"
                );
            }
        }
    }
}

/// Where the points of an entity lie.
fn places(s: &Sketch, entity: EntityId) -> Vec<Vec3> {
    let points = s.entity(entity).geometry.points();
    points.into_iter().map(|p| s.point(p).position).collect()
}

/// The edit that holds a point where it is.
fn held(s: &Sketch, p: SketchPointId) -> SketchEdit {
    SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(G::Fix {
            point: named(&s.point(p).name),
        }),
    }
}

#[test]
fn along_every_curve_the_seed_is_carried_from_its_start() {
    for (case, s, [seed, path]) in all_drawn() {
        for spacing in [
            CurveSpacing::Even,
            // Within the curve, and beyond its end or on around it.
            CurveSpacing::Distance(2.5),
            CurveSpacing::Distance(21.0),
        ] {
            for (reverse, turned) in [(false, false), (false, true), (true, false), (true, true)] {
                let layout = PatternSpec::Along(CurveDirection {
                    reverse,
                    turned,
                    ..along(&s, path, 4, spacing)
                });
                let (after, id) = repeated(&s, &[seed], layout);
                let case = format!("{case}, {spacing:?}, reverse {reverse}, turned {turned}");
                assert_along(&after, id, &case);
                assert_eq!(instances(&after).len(), 3, "{case}");
                assert_eq!(places(&after, seed), places(&s, seed), "{case}");
                assert_eq!(places(&after, path), places(&s, path), "{case}");
                // Nothing but the instances is made, and nothing is free that was not.
                assert_eq!(after.constraints().count(), s.constraints().count(), "{case}");
                assert_eq!(
                    after.analysis().degrees_of_freedom,
                    s.analysis().degrees_of_freedom,
                    "{case}"
                );
            }
        }
    }
}

#[test]
fn evenly_the_last_instance_lies_at_the_end_or_as_far_from_the_first() {
    for (case, s, [seed, path]) in all_drawn() {
        let (s, id) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 5, CurveSpacing::Even)));
        let curve = s.entity_curve(path).expect("a curve").expect("a curve");
        let [from, to] = [curve.t0, curve.t1].map(|t| curve.curve.eval(t));
        let markers = s.pattern_places(id);
        assert_eq!(markers.len(), 5, "{case}");
        // The place of the curve goes with the seed, turned about it: the line of the seed starts at (1, 1).
        let last = motion_along(&s, &direction(&s, id), 4);
        assert!(
            markers[4]
                .position
                .coincides(last.apply_point(places(&s, seed)[0]), NEAR),
            "{case}"
        );
        let there = last.apply_point(from);
        match curve.closed {
            false => assert!(there.coincides(to, NEAR), "{case}: {there:?} instead of {to:?}"),
            true => {
                let around = motion_along(&s, &direction(&s, id), 5).apply_point(from);
                assert!(around.coincides(from, NEAR), "{case}: once more is around: {around:?}");
            }
        }
    }
}

#[test]
fn one_instance_is_the_seed_alone() {
    let (s, [seed, path]) = drawn(SketchSpace::Planar, "spline");
    for spacing in [CurveSpacing::Even, CurveSpacing::Distance(3.0)] {
        let (s, id) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 1, spacing)));
        assert_eq!((instances(&s).len(), s.pattern_places(id).len()), (0, 1));
    }
}

#[test]
fn a_dragged_curve_takes_the_instances_along_and_leaves_the_seed() {
    for (case, s, [seed, path]) in all_drawn() {
        for spacing in [CurveSpacing::Even, CurveSpacing::Distance(6.0)] {
            let (mut s, id) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 4, spacing)));
            let was = places(&s, seed);
            let points = s.entity(path).geometry.points();
            let name = s.point(points[points.len() - 1]).name.clone();
            let start = s.point(points[points.len() - 1]).position;
            for step in 1..=6 {
                let to = start + Vec3::new(1.5, -1.0, 0.0) * f64::from(step);
                s = s.drag(&name, to).expect("the curve is free");
                assert_along(&s, id, &format!("{case}, {spacing:?}, {step} steps on"));
            }
            assert_eq!(places(&s, seed), was, "{case}: the seed stays");
        }
    }
}

#[test]
fn what_holds_an_instance_along_a_curve_holds_the_seed() {
    for (case, s, [seed, path]) in all_drawn() {
        let mut s = s;
        for p in s.entity(path).geometry.points() {
            s = edited(&s, held(&s, p));
        }
        let (s, id) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 4, CurveSpacing::Even)));
        let free = s.analysis().degrees_of_freedom;
        let third = instance(&s, seed, (3, 1)).expect("the third instance");
        let end = s.entity(third).geometry.line().end;
        let place = s.point(end).position + Vec3::new(1.0, -2.0, 0.0);
        let s = s.drag(&s.point(end).name, place).expect("it goes there");
        assert!(s.point(end).position.coincides(place, 1e-2), "{case}");
        assert_along(&s, id, &case);
        let s = edited(&s, held(&s, end));
        let dimension = match s.space() {
            SketchSpace::Planar => 2,
            SketchSpace::Spatial => 3,
        };
        assert_eq!(s.analysis().degrees_of_freedom, free - dimension, "{case}");
        assert!(
            s.analysis()
                .is_determined(&s.point(s.entity(seed).geometry.line().end).name),
            "{case}: the seed is held through its instance"
        );
    }
}

#[test]
fn the_rows_of_an_instance_that_is_held_are_its_derivatives() {
    for (case, s, [seed, path]) in all_drawn() {
        for turned in [false, true] {
            for spacing in [CurveSpacing::Even, CurveSpacing::Distance(17.0)] {
                let layout = PatternSpec::Along(CurveDirection {
                    turned,
                    ..along(&s, path, 4, spacing)
                });
                let (s, _) = repeated(&s, &[seed], layout);
                let last = instance(&s, seed, (4, 1)).expect("the last instance");
                let end = s.entity(last).geometry.line().end;
                let s = edited(&s, held(&s, end));
                eprintln!("{case}, turned {turned}, {spacing:?}");
                assert_rows_match_quotients(&s);
            }
        }
    }
}

#[test]
fn a_dimension_between_two_instances_moves_the_curve_or_the_seed() {
    let (s, [seed, path]) = drawn(SketchSpace::Spatial, "spline");
    let (s, id) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 5, CurveSpacing::Even)));
    let start = |s: &Sketch, k: u32| {
        let there = instance(s, seed, (k, 1)).expect("there");
        s.entity(there).geometry.line().start
    };
    let (a, b) = (start(&s, 2), start(&s, 4));
    let apart = s.point(a).position.dist(s.point(b).position);
    let distance = SketchEdit::AddConstraint {
        constraint: Constraint::Value(V::PointPointDistance {
            a: named(&s.point(a).name),
            b: named(&s.point(b).name),
            value: apart * 1.2,
        }),
    };
    let s = edited(&s, distance);
    let is = s.point(a).position.dist(s.point(b).position);
    assert!((is - apart * 1.2).abs() < SOLVED, "{is}");
    assert_along(&s, id, "a dimension");
}

#[test]
fn an_instance_that_is_held_lies_along_the_curve_beside_a_continuity() {
    for kind in ["spline", "closed spline"] {
        let (s, [seed, path]) = drawn(SketchSpace::Spatial, kind);
        // The path gets nodes of its own, which go with its points.
        let more = SketchEdit::InsertSplinePoint {
            entity: named(&s.entity(path).name),
            near: Vec3::new(13.0, 4.0, 2.0),
        };
        let mut s = edited(&s, more);
        // The continuity of two splines is solved in the lengths they have where a solve begins, and solved again from
        // where they came to lie.
        let at = |k: usize| created(k, 0);
        let [first, second] = [[0, 1, 2], [2, 3, 4]].map(|points| {
            EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                points: points.map(at).to_vec(),
                degree: 2,
                closed: false,
                knots: None,
            })
        });
        let places = [(0.0, 0.0), (8.0, 5.0), (18.0, 3.0), (26.0, -4.0), (40.0, 0.0)];
        let mut edits: Vec<SketchEdit> = places
            .map(|(x, y)| SketchEdit::AddPoint {
                position: Vec3::new(x, y + 40.0, 0.0),
            })
            .into();
        edits.extend([first, second].map(|geometry| SketchEdit::AddEntity {
            geometry,
            construction: false,
        }));
        edits.push(SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(G::CurvatureContinuous {
                curve_a: at(5),
                curve_b: at(6),
            }),
        });
        s = s.edit(&edits).expect("they run on").0;
        let (s, id) = repeated(
            &s,
            &[seed],
            PatternSpec::Along(along(&s, path, 5, CurveSpacing::Distance(9.0))),
        );
        let start = |s: &Sketch, k: u32| {
            let there = instance(s, seed, (k, 1)).expect("there");
            s.entity(there).geometry.line().start
        };
        let (a, b) = (start(&s, 2), start(&s, 4));
        let apart = s.point(a).position.dist(s.point(b).position);
        let farther = SketchEdit::AddConstraint {
            constraint: Constraint::Value(V::PointPointDistance {
                a: named(&s.point(a).name),
                b: named(&s.point(b).name),
                value: apart * 1.1,
            }),
        };
        let s = edited(&s, farther);
        let is = s.point(a).position.dist(s.point(b).position);
        assert!((is - apart * 1.1).abs() < SOLVED, "{kind}: {is}");
        assert_along(&s, id, kind);
    }
}

#[test]
fn another_curve_number_distance_and_way_change_the_instances_alone() {
    let (s, [seed, path]) = drawn(SketchSpace::Spatial, "spline");
    let (s, id) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 3, CurveSpacing::Even)));
    let name = s.pattern(id).name.clone();
    assert_eq!(name, Name::numbered(Some(sketch_name()), Token::CurvePattern, 1));
    let layout = PatternSpec::Along(CurveDirection {
        reverse: true,
        turned: false,
        ..along(&s, path, 5, CurveSpacing::Distance(4.0))
    });
    let after = edited(&s, change(&s, layout, &[(3, 1)]));
    assert_eq!(after.pattern(id).name, name);
    assert_along(&after, id, "changed");
    assert!(instance(&after, seed, (3, 1)).is_none() && instance(&after, seed, (5, 1)).is_some());
    assert_eq!(places(&after, seed), places(&s, seed));
    // Along the seed itself.
    let layout = PatternSpec::Along(along(&after, seed, 4, CurveSpacing::Even));
    let itself = edited(&after, change(&after, layout, &[]));
    assert_along(&itself, id, "along the seed");
}

#[test]
fn a_pattern_goes_on_along_the_piece_it_began_on() {
    for (case, s, [seed, path]) in all_drawn().filter(|(case, ..)| !case.starts_with("closed")) {
        for reverse in [false, true] {
            let layout = PatternSpec::Along(CurveDirection {
                reverse,
                ..along(&s, path, 4, CurveSpacing::Distance(3.0))
            });
            let (s, id) = repeated(&s, &[seed], layout);
            let was = instances(&s);
            let curve = s.entity_curve(path).expect("a curve").expect("a curve");
            let begins = |s: &Sketch, path: EntityId| {
                let curve = s.entity_curve(path).expect("a curve").expect("a curve");
                curve.curve.eval(if reverse { curve.t1 } else { curve.t0 })
            };
            let start = begins(&s, path);
            let split = SketchEdit::Split {
                entity: named(&s.entity(path).name),
                at: SplitPlace::Nearest(curve.curve.eval(0.5 * (curve.t0 + curve.t1))),
            };
            let s = edited(&s, split);
            assert_eq!(instances(&s), was, "{case}: the instances keep their names");
            let piece = direction(&s, id).path;
            assert!(begins(&s, piece).coincides(start, SOLVED), "{case}, reverse {reverse}");
            assert_along(&s, id, &format!("{case}, cut, reverse {reverse}"));
            // A piece of a spline has nodes of its own, which go with its points.
            let points = s.entity(piece).geometry.points();
            let name = s.point(points[0]).name.clone();
            let to = s.point(points[0]).position + Vec3::new(-2.0, 3.0, 0.0);
            let s = s.drag(&name, to).expect("the piece is free");
            assert_along(&s, id, &format!("{case}, cut and dragged, reverse {reverse}"));
            let end = instance(&s, seed, (4, 1)).expect("the last instance");
            let end = s.entity(end).geometry.line().end;
            let s = edited(&s, held(&s, end));
            let s = s.drag(&name, to + Vec3::new(1.0, 2.0, 0.0)).expect("it goes on");
            assert_along(&s, id, &format!("{case}, cut and held, reverse {reverse}"));
        }
    }
}

#[test]
fn a_cut_curve_moves_nothing_but_instances_also_where_another_pattern_goes_along_one() {
    for space in [SketchSpace::Planar, SketchSpace::Spatial] {
        for kind in ["line", "arc", "spline"] {
            let (s, [seed, path]) = drawn(space, kind);
            let (s, _) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 4, CurveSpacing::Even)));
            let third = instance(&s, seed, (3, 1)).expect("an instance");
            let (s, _) = repeated(&s, &[path], PatternSpec::Along(along(&s, third, 3, CurveSpacing::Even)));
            let curve = s.entity_curve(path).expect("a curve").expect("a curve");
            let cut = SketchEdit::Split {
                entity: named(&s.entity(path).name),
                at: SplitPlace::Nearest(curve.curve.eval(curve.t0 + 0.45 * (curve.t1 - curve.t0))),
            };
            let after = edited(&s, cut);
            for (id, point) in s.points().filter(|(_, p)| p.instance.is_none()) {
                // The middle of an arc goes to the middle of the piece.
                let Some(now) = after.try_point(id) else { continue };
                let moved = now.position.dist(point.position);
                assert!(moved < SOLVED, "{kind} in {space:?}: {:?} moved by {moved}", point.name);
            }
            for (id, _) in after.patterns() {
                assert_along(&after, id, &format!("{kind} in {space:?}, cut"));
            }
        }
    }
}

/// Four instances along a line of length 30 from the origin or along an arc about it of radius 30, evenly or 10 apart,
/// of a line that starts at the start of the curve, so that every instance starts on the curve.
fn starting_on_the_curve(is_arc: bool, spacing: CurveSpacing) -> (Sketch, [EntityId; 2]) {
    let mut s = empty();
    let from = if is_arc { (30.0, 0.0) } else { (0.0, 0.0) };
    let [a, b, start] = [from, (from.0 + 4.0, 5.0), from].map(|(x, y)| point(&mut s, x, y));
    let seed = line(&mut s, a, b);
    let path = match is_arc {
        true => {
            // An angle of 1 has the arc as long as the line.
            let on_circle = |angle: f64| (30.0 * cos(angle), 30.0 * sin(angle));
            let [center, mid, end] = [(0.0, 0.0), on_circle(0.5), on_circle(1.0)].map(|(x, y)| point(&mut s, x, y));
            entity(
                &mut s,
                EntityGeometry::Arc(ArcEntity {
                    center,
                    start,
                    mid,
                    end,
                }),
            )
        }
        false => {
            let end = point(&mut s, 30.0, 0.0);
            line(&mut s, start, end)
        }
    };
    let (s, _) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 4, spacing)));
    (s, [seed, path])
}

/// Asserts that every point of the user in `before` that is in `after` lies where it did, and that every instance of
/// `after` lies along the curve.
fn assert_only_instances_move(before: &Sketch, after: &Sketch, case: &str) {
    for (_, was) in before.points().filter(|(_, p)| p.instance.is_none()) {
        let Ok(id) = after.point_id(&was.name) else { continue };
        let moved = after.point(id).position.dist(was.position);
        assert!(moved < SOLVED, "{case}: {:?} moved by {moved}", was.name);
    }
    assert_eq!(after.patterns().count(), before.patterns().count(), "{case}");
    for (id, _) in after.patterns() {
        assert_along(after, id, case);
    }
}

#[test]
fn a_curve_is_trimmed_at_its_own_instances_and_split_there() {
    for (is_arc, spacing) in [
        (false, CurveSpacing::Even),
        (false, CurveSpacing::Distance(10.0)),
        (true, CurveSpacing::Even),
        (true, CurveSpacing::Distance(10.0)),
    ] {
        let (s, [seed, path]) = starting_on_the_curve(is_arc, spacing);
        let curve = s.entity_curve(path).expect("a curve").expect("a curve");
        let at = |share: f64| curve.curve.eval(curve.t0 + share * (curve.t1 - curve.t0));
        let name = || named(&s.entity(path).name);
        // Between the ends and the two instances inside the curve: the lengths of what is left of it.
        for (pick, left) in [(0.1, vec![20.0]), (0.5, vec![10.0, 10.0]), (0.9, vec![20.0])] {
            let case = format!("arc {is_arc}, {spacing:?}, trimmed at {pick}");
            let trim = SketchEdit::Trim {
                entity: name(),
                pick: at(pick),
            };
            let (after, _) = s.edit(&[trim]).unwrap_or_else(|e| panic!("{case}: {e:?}"));
            assert_only_instances_move(&s, &after, &case);
            let pieces = after
                .entities()
                .filter(|&(id, e)| id != seed && e.instance.is_none())
                .map(|(id, _)| {
                    let piece = after.entity_curve(id).expect("a curve").expect("a curve");
                    piece.curve.length(piece.t0, piece.t1).expect("a length")
                });
            let pieces: Vec<f64> = pieces.collect();
            assert_eq!(pieces.len(), left.len(), "{case}");
            assert!(
                pieces.iter().zip(&left).all(|(a, b)| (a - b).abs() < SOLVED),
                "{case}: {pieces:?}"
            );
        }
        let second = instance(&s, seed, (2, 1)).expect("an instance");
        let start = s.entity(second).geometry.line().start;
        let split = SketchEdit::Split {
            entity: name(),
            at: SplitPlace::At(named(&s.point(start).name)),
        };
        let case = format!("arc {is_arc}, {spacing:?}, split");
        let (after, _) = s.edit(&[split]).unwrap_or_else(|e| panic!("{case}: {e:?}"));
        assert_only_instances_move(&s, &after, &case);
    }
}

#[test]
fn where_the_user_and_an_instance_cut_a_curve_the_end_is_held_by_the_curve_of_the_user() {
    let (mut s, [_, path]) = starting_on_the_curve(false, CurveSpacing::Even);
    let [below, above] = [(20.0, -8.0), (20.0, 8.0)].map(|(x, y)| point(&mut s, x, y));
    let across = line(&mut s, below, above);
    let trim = SketchEdit::Trim {
        entity: named(&s.entity(path).name),
        pick: Vec3::new(25.0, 0.0, 0.0),
    };
    let after = edited(&s, trim);
    assert_only_instances_move(&s, &after, "trimmed");
    let (id, _) = after.patterns().next().expect("the pattern stays");
    let end = after.entity(direction(&after, id).path).geometry.line().end;
    let held = after.constraints().any(|(_, c)| {
        c.constraint
            == Constraint::Geometric(G::PointOnCurve {
                point: end,
                curve: across,
            })
    });
    assert!(held, "the end stays on the line of the user");
}

#[test]
fn a_curve_is_extended_to_its_own_instance_and_no_further_bound() {
    // Four instances 10 apart along a line of length 12: the third starts where the line comes to when it is extended.
    let mut s = empty();
    let [a, b, start, end] = [(0.0, 0.0), (0.0, 5.0), (0.0, 0.0), (12.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let seed = line(&mut s, a, b);
    let path = line(&mut s, start, end);
    let (s, _) = repeated(
        &s,
        &[seed],
        PatternSpec::Along(along(&s, path, 4, CurveSpacing::Distance(10.0))),
    );
    let third = instance(&s, seed, (3, 1)).expect("an instance");
    let extend = SketchEdit::Extend {
        entity: named(&s.entity(path).name),
        end: named(&s.point(end).name),
        target: named(&s.entity(third).name),
    };
    let after = edited(&s, extend);
    assert!(after.point(end).position.coincides(Vec3::new(20.0, 0.0, 0.0), SOLVED));
    assert_eq!(after.constraints().count(), s.constraints().count());
    for (id, _) in after.patterns() {
        assert_along(&after, id, "extended");
    }
}

#[test]
fn a_seed_is_trimmed_where_an_instance_along_the_curve_ends_on_it() {
    // The first seed runs from (0, 0) to (30, 0), and the third instance of the second one ends on it at (16, 0).
    let mut s = empty();
    let [a, b, c, d, start, end] = [
        (0.0, 0.0),
        (30.0, 0.0),
        (0.0, -10.0),
        (-4.0, -20.0),
        (50.0, 0.0),
        (70.0, 20.0),
    ]
    .map(|(x, y)| point(&mut s, x, y));
    let [level, leaning] = [(a, b), (c, d)].map(|(from, to)| line(&mut s, from, to));
    let path = line(&mut s, start, end);
    let shifted = CurveDirection {
        turned: false,
        ..along(&s, path, 3, CurveSpacing::Even)
    };
    let (s, _) = repeated(&s, &[level, leaning], PatternSpec::Along(shifted));
    let trim = SketchEdit::Trim {
        entity: named(&s.entity(level).name),
        pick: Vec3::new(25.0, 0.0, 0.0),
    };
    let after = edited(&s, trim);
    assert_only_instances_move(&s, &after, "trimmed");
    let seeds = after.patterns().next().expect("the pattern stays").1.seeds.clone();
    let ends: Vec<Vec3> = seeds.iter().flat_map(|&seed| places(&after, seed)).collect();
    assert!(
        ends.iter().any(|p| p.coincides(Vec3::new(16.0, 0.0, 0.0), SOLVED)),
        "{ends:?}"
    );
    assert_eq!(instances(&after).len(), instances(&s).len());
}

#[test]
fn a_point_of_an_instance_along_a_curve_is_held_on_the_seed_and_another_line() {
    // Shifted along a line in the direction of the seed, all instances lie on the line of the seed.
    let mut s = empty();
    let [a, b, start, end] = [(0.0, 0.0), (4.0, 2.0), (30.0, 0.0), (50.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
    let [seed, path] = [(a, b), (start, end)].map(|(from, to)| line(&mut s, from, to));
    let shifted = CurveDirection {
        turned: false,
        ..along(&s, path, 3, CurveSpacing::Even)
    };
    let (mut s, id) = repeated(&s, &[seed], PatternSpec::Along(shifted));
    let second = instance(&s, seed, (2, 1)).expect("an instance");
    let on_both = s.entity(second).geometry.line().start;
    let [below, above] = [(10.0, 0.0), (10.0, 9.0)].map(|(x, y)| point(&mut s, x, y));
    let across = line(&mut s, below, above);
    let holds = [seed, across].map(|curve| SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(G::PointOnCurve {
            point: named(&s.point(on_both).name),
            curve: named(&s.entity(curve).name),
        }),
    });
    let (after, _) = s.edit(&holds).expect("the point is no end of the seed");
    assert_only_instances_move(&s, &after, "held on both");
    assert_along(&after, id, "held on both");
}

#[test]
fn a_pattern_goes_with_its_curve() {
    let (s, [seed, path]) = drawn(SketchSpace::Planar, "arc");
    let (s, _) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 4, CurveSpacing::Even)));
    let entity = named(&s.entity(path).name);
    let s = edited(&s, SketchEdit::RemoveEntity { entity });
    assert_eq!((s.patterns().count(), instances(&s).len()), (0, 0));
    assert!(s.try_entity(seed).is_some());
}

#[test]
fn a_dissolved_pattern_leaves_its_instances_along_the_curve() {
    let (s, [seed, path]) = drawn(SketchSpace::Spatial, "spline");
    let (s, id) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 4, CurveSpacing::Even)));
    let was: Vec<(Name, Vec<Vec3>)> = (2..=4)
        .map(|k| instance(&s, seed, (k, 1)).expect("there"))
        .map(|e| (s.entity(e).name.clone(), places(&s, e)))
        .collect();
    let pattern = named(&s.pattern(id).name);
    let s = edited(&s, SketchEdit::DissolvePattern { pattern });
    assert_eq!(s.patterns().count(), 0);
    for (name, places_there) in was {
        let e = s.entity_id(&name).expect("it stays");
        assert!(s.entity(e).instance.is_none());
        assert_eq!(places(&s, e), places_there);
    }
}

#[test]
fn what_is_no_curve_to_go_along_is_refused() {
    let mut s = empty();
    let p = [(0.0, 0.0), (10.0, 0.0), (0.0, 5.0), (3.0, 9.0), (20.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let seed = line(&mut s, p[0], p[2]);
    let path = line(&mut s, p[1], p[3]);
    let round = circle(&mut s, p[4], 3.0);
    let refused = |s: &Sketch, seeds: &[EntityId], layout| s.edit(&[add(s, seeds, PatternSpec::Along(layout))]).err();
    let kind = |e: EntityId| Some(SketchError::WrongEntityKind(s.entity(e).name.clone()));
    assert_eq!(
        refused(&s, &[seed], along(&s, round, 3, CurveSpacing::Even)),
        kind(round)
    );
    for distance in [0.0, -2.0, 1e-9] {
        assert_eq!(
            refused(&s, &[seed], along(&s, path, 3, CurveSpacing::Distance(distance))),
            Some(SketchError::OutOfRange(ValueRange::Positive)),
            "{distance}"
        );
    }
    // Its curve or its seed cannot follow from it.
    let (s, id) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 3, CurveSpacing::Even)));
    let own = instance(&s, seed, (2, 1)).expect("there");
    let layout = PatternSpec::Along(along(&s, own, 3, CurveSpacing::Even));
    assert_eq!(
        s.edit(&[change(&s, layout, &[])]).err(),
        Some(SketchError::PatternOfItself(s.pattern(id).name.clone()))
    );
    let from = s.entity(own).geometry.line().end;
    let (more, made) = s
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(-9.0, 4.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: named(&s.point(from).name),
                    end: created(0, 0),
                }),
                construction: false,
            },
        ])
        .expect("a line from an instance");
    let SketchEdit::SetPattern {
        pattern,
        mut seeds,
        expressions,
        skipped,
        ..
    } = change(&more, row(1.0, 1), &[])
    else {
        unreachable!("the change of a pattern");
    };
    seeds.push(named(&made[1][0]));
    let with_it = SketchEdit::SetPattern {
        pattern,
        seeds,
        layout: PatternSpec::Along(along(&more, path, 3, CurveSpacing::Even)),
        expressions,
        skipped,
    };
    assert_eq!(
        more.edit(&[with_it]).err(),
        Some(SketchError::PatternOfItself(more.pattern(id).name.clone()))
    );
}

#[test]
fn along_a_spline_there_and_back_on_a_line_instances_are_shifted_but_not_turned() {
    // Ten out and forty back, as far aside as the linear resolution does not tell from a straight line, but further
    // than the points of a solved sketch are known: where the spline turns round, a seed would turn over in the plane
    // or out of it.
    let mut s = empty();
    let [from, to] = [(0.0, 0.0), (4.0, 1.0)].map(|(x, y)| point(&mut s, x, y));
    let seed = line(&mut s, from, to);
    let points = [(10.0, 0.0), (10.0 + 5e-6, 10.0), (10.0 + 9e-6, -30.0)].map(|(x, y)| point(&mut s, x, y));
    let spline = EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
        points: points.to_vec(),
        degree: 2,
        closed: false,
        knots: None,
    });
    let path = entity(&mut s, spline);
    let turned = along(&s, path, 3, CurveSpacing::Even);
    let shifted = CurveDirection {
        turned: false,
        ..turned.clone()
    };
    assert_eq!(
        s.edit(&[add(&s, &[seed], PatternSpec::Along(turned))]).err(),
        Some(SketchError::Degenerate(s.entity(path).name.clone()))
    );
    let (s, _) = repeated(&s, &[seed], PatternSpec::Along(shifted));
    let last = instance(&s, seed, (3, 1)).expect("there");
    assert!(places(&s, last)[0].coincides(Vec3::new(9e-6, -30.0, 0.0), NEAR));
}

#[test]
fn an_edit_that_leaves_nothing_of_the_line_a_pattern_goes_along_is_refused() {
    // Along a line of no length nothing goes, so a solve ends where the line is as long as it has to be to be one.
    let relation = |relation| SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(relation),
    };
    let (s, [seed, path]) = drawn(SketchSpace::Planar, "line");
    let along_it = named(&s.entity(path).name);
    let (level, made) = s
        .edit(&[relation(G::HorizontalLine { line: along_it.clone() })])
        .expect("the line turns");
    let horizontal = made[0][0].clone();
    for spacing in [CurveSpacing::Even, CurveSpacing::Distance(3.0)] {
        let (s, _) = repeated(&level, &[seed], PatternSpec::Along(along(&level, path, 4, spacing)));
        // What holds an instance makes the line its place follows from a part of what is solved.
        let image = s.entity(instance(&s, seed, (3, 1)).expect("there")).geometry.points()[0];
        let held = SketchEdit::AddConstraint {
            constraint: Constraint::Value(V::PointPointDistance {
                a: named(&s.point(image).name),
                b: named(&s.point(s.entity(path).geometry.points()[0]).name),
                value: s
                    .point(image)
                    .position
                    .dist(s.point(s.entity(path).geometry.points()[0]).position),
            }),
        };
        let (s, _) = s.edit(&[held]).expect("it holds already");
        let refused = s.edit(&[relation(G::VerticalLine { line: along_it.clone() })]).err();
        let Some(SketchError::Overconstrained(names)) = &refused else {
            panic!("{spacing:?}: {refused:?}");
        };
        assert!(names.contains(&horizontal), "{spacing:?}: {names:?}");
    }
}

#[test]
fn a_kind_of_pattern_does_not_become_another() {
    let (s, [seed, path]) = drawn(SketchSpace::Planar, "line");
    let layout = PatternSpec::Along(along(&s, path, 3, CurveSpacing::Even));
    let (rowed, id) = repeated(&s, &[seed], row(5.0, 3));
    let wrong = |s: &Sketch, id| Some(SketchError::WrongEntityKind(s.pattern(id).name.clone()));
    assert_eq!(
        rowed.edit(&[change(&rowed, layout.clone(), &[])]).err(),
        wrong(&rowed, id)
    );
    let (curved, id) = repeated(&s, &[seed], layout);
    assert_eq!(
        curved.edit(&[change(&curved, row(5.0, 3), &[])]).err(),
        wrong(&curved, id)
    );
}

#[test]
fn a_pattern_along_an_instance_of_another_follows_both() {
    let (s, [seed, path]) = drawn(SketchSpace::Spatial, "spline");
    let (s, _) = repeated(&s, &[path], row(40.0, 2));
    let far = instance(&s, path, (2, 1)).expect("the second curve");
    let (s, id) = repeated(&s, &[seed], PatternSpec::Along(along(&s, far, 4, CurveSpacing::Even)));
    assert_along(&s, id, "along an instance");
    let end = s.entity(path).geometry.points()[4];
    let to = s.point(end).position + Vec3::new(4.0, 3.0, -2.0);
    let s = s.drag(&s.point(end).name, to).expect("the curve is free");
    assert_along(&s, id, "along an instance that moved");
}

#[test]
fn numbers_of_variables_come_with_the_next_solve() {
    let (s, [seed, path]) = drawn(SketchSpace::Planar, "arc");
    let layout = along(&s, path, 3, CurveSpacing::Distance(4.0));
    let of = |text| Some(Expression::parse(text).expect("an expression"));
    let expressions = PatternExpressions {
        first: of("=n"),
        second: None,
        distance: of("=d"),
    };
    let pattern = SketchEdit::AddPattern {
        seeds: vec![named(&s.entity(seed).name)],
        layout: PatternSpec::Along(layout),
        expressions: expressions.clone(),
        skipped: Vec::new(),
    };
    let s = edited(&s, pattern);
    let (id, pattern) = s.patterns().next().expect("the pattern");
    assert_eq!(pattern.expressions, expressions);
    let name = pattern.name.clone();
    let numbers = |count, distance| PatternNumbers {
        counts: (count, 1),
        distance: Some(distance),
    };
    assert_eq!(pattern.layout.numbers(), numbers(3, 4.0));
    let other = s
        .with_pattern_numbers(&[(name.clone(), numbers(5, 2.5))])
        .expect("numbers of a pattern");
    assert_eq!(
        instances(&other),
        instances(&s),
        "nothing is made before the next solve"
    );
    // The file keeps it as it stands.
    let read = Sketch::from_content(s.name().clone(), *s.frame(), other.content()).expect("the content is sound");
    assert_eq!(read.content(), other.content());
    for fresh in [other, read] {
        let solved = fresh.with_derived(&[], &Nowhere).expect("it solves");
        assert_eq!(instances(&solved).len(), 4);
        assert_along(&solved, id, "with the numbers of the variables");
    }
    assert_eq!(
        s.with_pattern_numbers(&[(name.clone(), numbers(3, 0.0))]).err(),
        Some(SketchError::OutOfRange(ValueRange::Positive))
    );
    // A pattern that lies evenly over its curve has no distance that could follow anything.
    let even = edited(
        &s,
        change(&s, PatternSpec::Along(along(&s, path, 3, CurveSpacing::Even)), &[]),
    );
    assert_eq!(
        even.with_pattern_expressions(&[(name.clone(), expressions)]).err(),
        Some(SketchError::WrongEntityKind(name))
    );
}

#[test]
fn a_pattern_along_a_curve_is_the_same_from_its_content() {
    for (case, s, [seed, path]) in all_drawn() {
        let (s, _) = repeated(
            &s,
            &[seed],
            PatternSpec::Along(along(&s, path, 4, CurveSpacing::Distance(5.0))),
        );
        let content = s.content();
        let read = Sketch::from_content(s.name().clone(), *s.frame(), content.clone()).expect("the content is sound");
        assert_eq!(read.content(), content, "{case}");
        let layout = PatternSpec::Along(along(&s, path, 6, CurveSpacing::Even));
        let edit = |s: &Sketch| edited(s, change(s, layout.clone(), &[(3, 1)]));
        assert_eq!(edit(&s).content(), edit(&read).content(), "{case}");
        // One of its numbers out of range is refused.
        let mut wrong = content;
        if let PatternLayout::Along(along) = &mut wrong.patterns[0].layout {
            along.spacing = CurveSpacing::Distance(-1.0);
        }
        assert_eq!(
            Sketch::from_content(s.name().clone(), *s.frame(), wrong).err(),
            Some(SketchError::OutOfRange(ValueRange::Positive)),
            "{case}"
        );
    }
}

/// What a round edge of the model yields where its circle has the frame given, over a quarter turn.
fn round_edge(frame: Frame) -> Derived {
    let mut derived = Derived::in_space(SketchSpace::Spatial);
    let curve = Curve::Circle(Circle::new(frame, 10.0));
    let ends = [(0.0, 2), (FRAC_PI_2, 3)].map(|(t, vertex)| {
        let key = DerivedKey::new(Token::Projected, vec![model(vertex)]);
        derived.point(key, curve.eval(t))
    });
    let geometry = EntityGeometry::FixedCurve(FixedCurveEntity {
        curve: Arc::new(curve),
        t0: 0.0,
        t1: FRAC_PI_2,
        ends: Some(ends),
        on_faces: None,
    });
    derived.entity(DerivedKey::new(Token::Projected, vec![model(1)]), geometry);
    derived
}

#[test]
fn a_pattern_along_an_edge_follows_the_model() {
    let frame = |origin: Vec3, z: Vec3| Frame::new(origin, z, Vec3::X).expect("a frame");
    let straight = projected_in(
        SketchSpace::Spatial,
        &[(1, Vec3::new(10.0, 0.0, 0.0), Vec3::new(20.0, 5.0, 9.0))],
    );
    let moved_straight = projected_in(
        SketchSpace::Spatial,
        &[(1, Vec3::new(12.0, 1.0, 0.0), Vec3::new(20.0, -5.0, 3.0))],
    );
    let round = round_edge(frame(Vec3::new(20.0, 0.0, 0.0), Vec3::Z));
    let moved_round = round_edge(frame(Vec3::new(25.0, 3.0, -1.0), Vec3::new(0.0, 0.6, 0.8)));
    for (was, is) in [(straight, moved_straight), (round, moved_round)] {
        let mut s = Sketch::new_spatial(sketch_name(), ground());
        let (a, b) = (point(&mut s, 1.0, 1.0), point(&mut s, 3.0, 4.0));
        let seed = line(&mut s, a, b);
        let (s, made) = s
            .edit(&[SketchEdit::AddDerivation {
                kind: DerivationKind::Convert,
                sources: vec![Reference::restore(EntityKind::Edge, model(1))],
                construction: true,
                derived: was,
            }])
            .expect("the edge is converted");
        let path = made[0]
            .iter()
            .find_map(|name| s.entity_id(name).ok())
            .expect("the edge");
        let (s, id) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 4, CurveSpacing::Even)));
        assert_along(&s, id, "along an edge");
        let seed_was = places(&s, seed);
        let moved = s.with_derived(&[is], &Nowhere).expect("the sketch follows");
        assert_along(&moved, id, "along an edge that moved");
        assert_eq!(places(&moved, seed), seed_was);
        // An instance that is held holds the seed, which no point of the curve does.
        let last = instance(&moved, seed, (4, 1)).expect("the last instance");
        let end = moved.entity(last).geometry.line().end;
        let held = edited(&moved, held(&moved, end));
        assert_rows_match_quotients(&held);
        assert_along(&held, id, "an instance held");
    }
}

#[test]
fn a_seed_far_from_the_curve_turns_with_it() {
    // A point on the curve where it begins follows it exactly, one beside it keeps its place against the tangent.
    let mut s = empty();
    let p = [(20.0, 0.0), (30.0, 0.0), (20.0, 10.0), (10.0, 0.0), (30.0, 100.0)].map(|(x, y)| point(&mut s, x, y));
    let path = entity(
        &mut s,
        EntityGeometry::Arc(ArcEntity {
            center: p[0],
            start: p[1],
            mid: p[2],
            end: p[3],
        }),
    );
    let seed = line(&mut s, p[1], p[4]);
    let (s, _) = repeated(&s, &[seed], PatternSpec::Along(along(&s, path, 3, CurveSpacing::Even)));
    let turn = |angle: f64| Transform::from_rotation_about(Vec3::new(20.0, 0.0, 0.0), Vec3::Z, angle);
    for k in 1..3u32 {
        let image = instance(&s, seed, (k + 1, 1)).expect("there");
        for (from, to) in places(&s, seed).into_iter().zip(places(&s, image)) {
            let expected = turn(FRAC_PI_2 * f64::from(k)).apply_point(from);
            assert!(
                to.coincides(expected, SOLVED),
                "{from:?} went to {to:?}, not to {expected:?}"
            );
        }
    }
}
