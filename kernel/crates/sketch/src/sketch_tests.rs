//! Tests of the sketch as a whole: solver, analysis and editing.

use std::f64::consts::PI;

use pm_expression::{Expression, Quantity, Value};
use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::{Vec3, Vector, cos, sin};

use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::edit::{SPLIT_PIECES, SketchEdit, SketchRef, SplitPlace};
use crate::entity::{EllipseEntity, EllipticalArcEntity, EntityGeometry, PointEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchObject, SketchPointId};
use crate::sketch::Sketch;
use crate::solve::DragPull;
use crate::system::System;
use crate::test_support::{
    SOLVED, arc, build, circle, circle_edits, condition, constrain, created, dimension, dimensioned_rectangle, empty,
    entity, entity_id, fix, ground, halved_rectangle, line, line_edits, named, point, position, rectangle, sketch_name,
};

#[test]
fn a_dimensioned_rectangle_is_fully_determined() {
    let (s, c) = build(&dimensioned_rectangle());
    assert!(position(&s, &c[2][0]).coincides(Vec3::new(20.0, 8.0, 0.0), SOLVED));
    assert!(position(&s, &c[0][0]).coincides(Vec3::ZERO, SOLVED));
    let analysis = s.analysis();
    assert_eq!(analysis.degrees_of_freedom, 0);
    for names in &c[..8] {
        assert!(
            analysis.is_determined(&names[0]),
            "{} is determined",
            names[0].to_text()
        );
    }
}

#[test]
fn the_common_point_of_two_curves_is_one_both_are_built_on_or_one_a_constraint_holds_on_a_curve() {
    let mut s = empty();
    let [a, b, c, d, e, f] = [0.0, 4.0, 8.0, 12.0, 16.0, 20.0].map(|x| point(&mut s, x, 0.5 * x));
    let (first, second, third) = (line(&mut s, a, b), line(&mut s, b, c), line(&mut s, d, e));
    // An end both lines are built on, from either side; lines apart have none, however they lie.
    assert_eq!(s.common_point(first, second), Some(b));
    assert_eq!(s.common_point(second, first), Some(b));
    assert_eq!(s.common_point(first, third), None);
    assert!(s.is_on_curve(b, first) && !s.is_on_curve(c, first) && !s.is_on_curve(f, third));
    // A point that constraints hold on both curves: on a line, in its middle or at a fraction of it.
    constrain(
        &mut s,
        Constraint::Geometric(G::PointOnCurve { point: f, curve: first }),
    );
    assert_eq!(s.common_point(first, third), None);
    constrain(&mut s, Constraint::Geometric(G::Midpoint { point: f, curve: third }));
    assert_eq!(s.common_point(first, third), Some(f));
    assert_eq!(s.common_point(third, first), Some(f));
    // An end of the one that a constraint holds on the other comes before a point that lies on both by constraints
    // only: the points a curve is built on are tried first.
    constrain(
        &mut s,
        Constraint::Value(V::CurveFraction {
            point: d,
            curve: first,
            value: 0.25,
        }),
    );
    assert_eq!(s.common_point(third, first), Some(d));
    assert_eq!(s.points_on(first).collect::<Vec<_>>(), vec![a, b, f, d]);
    // A shared end stays the common point whatever constraints hold on both.
    constrain(
        &mut s,
        Constraint::Geometric(G::PointOnCurve {
            point: f,
            curve: second,
        }),
    );
    assert_eq!(s.common_point(first, second), Some(b));
    // Also behind an end that comes first and that a constraint holds on the other.
    let fourth = line(&mut s, d, b);
    assert_eq!(s.common_point(fourth, first), Some(b));
    assert_eq!(s.common_point(first, fourth), Some(b));
}

#[test]
fn what_a_batch_adds_is_what_the_sketch_before_it_lacks() {
    let (before, c) = build(&rectangle(0.0, 0.0, 10.0, 5.0));
    assert!(before.added_since(&before).is_empty());
    // A spline through a new point with a handle: the point, the handle, the spline and the leg the sketch gives the
    // handle, which the edit of the spline makes with it. A dimension changed in the same batch is nothing new.
    let corner = named(&c[0][0]);
    let (after, made) = before
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(4.0, 8.0, 0.0),
            },
            SketchEdit::AddPoint {
                position: Vec3::new(1.0, 7.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::InterpolatingSpline(crate::InterpolatingSplineEntity {
                    points: vec![corner, created(0, 0)],
                    ends: pm_geometry::CubicEnds::Open([None, Some(created(1, 0))]),
                    nodes: None,
                }),
                construction: false,
            },
            condition(G::Fix { point: created(0, 0) }),
        ])
        .expect("the batch applies");
    let (point, handle, spline, leg, fixed) = (&made[0][0], &made[1][0], &made[2][0], &made[2][1], &made[3][0]);
    // Points first, then entities, then constraints, each in the order they were made.
    assert_eq!(
        after.added_since(&before),
        vec![
            point.clone(),
            handle.clone(),
            spline.clone(),
            leg.clone(),
            fixed.clone()
        ]
    );
    // Seen the other way round, nothing of the rectangle is missing in the larger sketch; what a batch removes is
    // what the sketch after it lacks.
    assert!(before.added_since(&after).is_empty());
    let without = after.remove_entity(spline).expect("the spline goes");
    assert!(without.added_since(&after).is_empty());
    assert!(after.added_since(&without).contains(spline));
}

#[test]
fn only_an_entity_of_construction_geometry_is_construction() {
    // The rectangle and a diagonal of construction geometry from (0, 0) to (10, 5) (edits 12–14).
    let mut edits = rectangle(0.0, 0.0, 10.0, 5.0);
    let mut diagonal = line_edits(12, 0.0, 0.0, 10.0, 5.0);
    if let Some(SketchEdit::AddEntity { construction, .. }) = diagonal.last_mut() {
        *construction = true;
    }
    edits.extend(diagonal);
    let (s, c) = build(&edits);
    assert!(s.is_construction(&c[14][0]));
    // A line of the rectangle, a point and a name of nothing are not.
    assert!(!s.is_construction(&c[4][0]));
    assert!(!s.is_construction(&c[0][0]));
    assert!(!s.is_construction(&Name::numbered(None, pm_naming::Token::Line, 99)));
}

#[test]
fn an_underdetermined_rectangle_keeps_its_freedom() {
    let (s, c) = build(&rectangle(0.0, 0.0, 10.0, 5.0));
    // 8 coordinates, 4 equations.
    assert_eq!(s.analysis().degrees_of_freedom, 4);
    assert!(!s.analysis().is_determined(&c[0][0]));
}

#[test]
fn a_contradicting_dimension_is_reported_and_changes_nothing() {
    let (s, c) = build(&dimensioned_rectangle());
    let contradiction = dimension(V::PointPointDistance {
        a: named(&c[0][0]),
        b: named(&c[1][0]),
        value: 25.0,
    });
    let error = s.edit(&[contradiction]).expect_err("contradicts the width");
    let SketchError::Overconstrained(names) = error else {
        panic!("a contradiction is overconstrained, got {error:?}");
    };
    // With what is in its way: the side is horizontal and has a width.
    let texts: Vec<String> = names.iter().map(Name::to_text).collect();
    let [across, width] = [&c[8][0], &c[13][0]].map(Name::to_text);
    assert_eq!(texts, ["Sketch 1 / Constraint 8", &across, &width]);
    assert_eq!(s.constraints().count(), 7);
    // A consistent redundant dimension is no error.
    let redundant = dimension(V::PointPointDistance {
        a: named(&c[0][0]),
        b: named(&c[1][0]),
        value: 20.0,
    });
    let (t, _) = s.edit(&[redundant]).expect("consistent");
    assert_eq!(t.analysis().degrees_of_freedom, 0);
}

#[test]
fn dragging_a_corner_keeps_the_rectangle() {
    let (s, c) = build(&rectangle(0.0, 0.0, 10.0, 5.0));
    let dragged = s.drag(&c[2][0], Vec3::new(12.0, 7.0, 0.0)).expect("solves");
    let (p1, p2, p3) = (
        position(&dragged, &c[1][0]),
        position(&dragged, &c[2][0]),
        position(&dragged, &c[3][0]),
    );
    assert!(p2.coincides(Vec3::new(12.0, 7.0, 0.0), 1e-3));
    assert!((p1.x - p2.x).abs() < 1e-7 && (p3.y - p2.y).abs() < 1e-7);
    assert_eq!(dragged.analysis(), s.analysis());
    // The end of the drag: solved and analysed as it is.
    let (ended, _) = dragged.edit(&[]).expect("solves");
    assert_eq!(ended.analysis().degrees_of_freedom, 4);
}

#[test]
fn a_fixed_point_cannot_be_dragged() {
    let (s, c) = build(&dimensioned_rectangle());
    let dragged = s.drag(&c[0][0], Vec3::new(3.0, 3.0, 0.0)).expect("solves");
    assert!(position(&dragged, &c[0][0]).coincides(Vec3::ZERO, SOLVED));
}

#[test]
fn a_line_tangent_to_a_circle_touches_it() {
    let mut edits = line_edits(0, -5.0, 0.0, 5.0, 0.0);
    edits.extend(circle_edits(3, 0.0, 3.0, 2.0));
    edits.push(condition(G::HorizontalLine { line: created(2, 0) }));
    edits.push(condition(G::Tangent {
        curve_a: created(2, 0),
        curve_b: created(4, 0),
    }));
    let (s, c) = build(&edits);
    let circle = entity_id(&s, &c[4][0]);
    let EntityGeometry::Circle(k) = &s.entity(circle).geometry else {
        panic!("a circle");
    };
    let center = position(&s, &c[3][0]);
    let y = position(&s, &c[0][0]).y;
    assert!(((center.y - y) - k.radius).abs() < 1e-8);
}

#[test]
fn an_arc_keeps_its_points_on_its_circle() {
    let mut s = empty();
    let c = point(&mut s, 0.0, 0.0);
    let a = point(&mut s, 2.0, 0.0);
    let m = point(&mut s, 0.3, 1.5);
    let b = point(&mut s, -1.8, 0.2);
    arc(&mut s, c, a, m, b);
    let (s, _) = s.edit(&[]).expect("solves");
    let r = |p: SketchPointId| s.point(p).position.dist(s.point(c).position);
    assert!((r(m) - r(a)).abs() < 1e-8 && (r(b) - r(a)).abs() < 1e-8);
    assert!(
        (s.point(m).position.dist(s.point(a).position) - s.point(m).position.dist(s.point(b).position)).abs() < 1e-8
    );
    assert_eq!(s.analysis().degrees_of_freedom, 5);
}

#[test]
fn an_arc_cannot_be_smaller_than_half_the_distance_between_its_fixed_ends() {
    for diameter in [false, true] {
        let mut s = empty();
        let c = point(&mut s, 0.0, 0.0);
        let a = point(&mut s, 2.0, 0.0);
        let m = point(&mut s, 0.0, 2.0);
        let b = point(&mut s, -2.0, 0.0);
        let circle = arc(&mut s, c, a, m, b);
        constrain(&mut s, Constraint::Geometric(G::Fix { point: a }));
        let size = |radius| {
            Constraint::Value(if diameter {
                V::Diameter {
                    circle,
                    value: 2.0 * radius,
                }
            } else {
                V::Radius { circle, value: radius }
            })
        };
        let mut free = s.clone();
        constrain(&mut free, size(1.0));
        free.edit(&[]).expect("a free end can move closer");
        constrain(&mut s, Constraint::Geometric(G::Fix { point: b }));
        let mut fits = s.clone();
        constrain(&mut fits, size(2.0));
        fits.edit(&[]).expect("a semicircle spans the chord");
        constrain(&mut s, size(1.0));
        assert_eq!(
            s.edit(&[]).err(),
            Some(SketchError::ArcDiameterTooSmall(s.entity(circle).name.clone()))
        );
    }
}

#[test]
fn the_jacobian_matches_central_differences() {
    let mut s = empty();
    let p: Vec<SketchPointId> = [
        (0.1, 0.2),
        (3.3, 0.9),
        (1.2, 2.7),
        (4.1, 3.6),
        (-1.0, 1.5),
        (2.2, -1.4),
        (0.7, 4.4),
        (5.2, 1.1),
        (-2.1, -0.6),
        (1.9, 1.3),
        (3.0, 3.0),
        (-0.4, 2.9),
    ]
    .iter()
    .map(|&(x, y)| point(&mut s, x, y))
    .collect();
    let l1 = line(&mut s, p[0], p[1]);
    let l2 = line(&mut s, p[2], p[3]);
    let l3 = line(&mut s, p[1], p[5]);
    let k1 = circle(&mut s, p[4], 1.7);
    let k2 = circle(&mut s, p[6], 0.8);
    let a1 = arc(&mut s, p[7], p[1], p[9], p[8]);
    let a2 = arc(&mut s, p[10], p[8], p[11], p[2]);
    let q: Vec<SketchPointId> = [
        (9.0, 1.0),
        (13.0, 1.5),
        (8.8, 3.1),
        (11.0, 3.2),
        (6.0, 0.7),
        (10.1, -1.4),
    ]
    .iter()
    .map(|&(x, y)| point(&mut s, x, y))
    .collect();
    let e1 = entity(
        &mut s,
        EntityGeometry::Ellipse(EllipseEntity {
            center: q[0],
            major: q[1],
            minor: q[2],
        }),
    );
    let e2 = entity(
        &mut s,
        EntityGeometry::EllipticalArc(EllipticalArcEntity {
            center: q[0],
            major: q[1],
            minor: q[2],
            start: q[3],
            mid: q[4],
            end: q[5],
        }),
    );
    let constraints: Vec<Constraint<SketchPointId, EntityId>> = vec![
        Constraint::Geometric(G::HorizontalLine { line: l1 }),
        Constraint::Geometric(G::VerticalPoints { a: p[2], b: p[3] }),
        Constraint::Geometric(G::Parallel { line_a: l1, line_b: l2 }),
        Constraint::Geometric(G::Perpendicular {
            curve_a: l2,
            curve_b: l3,
        }),
        Constraint::Geometric(G::Collinear { line_a: l1, line_b: l2 }),
        Constraint::Geometric(G::Tangent {
            curve_a: l1,
            curve_b: l2,
        }),
        Constraint::Geometric(G::Tangent {
            curve_a: l1,
            curve_b: l3,
        }),
        Constraint::Geometric(G::Tangent {
            curve_a: l2,
            curve_b: k1,
        }),
        Constraint::Geometric(G::Tangent {
            curve_a: l1,
            curve_b: a1,
        }),
        Constraint::Geometric(G::Tangent {
            curve_a: k1,
            curve_b: k2,
        }),
        Constraint::Geometric(G::Tangent {
            curve_a: k1,
            curve_b: a1,
        }),
        Constraint::Geometric(G::Tangent {
            curve_a: a1,
            curve_b: a2,
        }),
        Constraint::Geometric(G::CurvatureContinuous {
            curve_a: a1,
            curve_b: a2,
        }),
        Constraint::Geometric(G::G3 {
            curve_a: l1,
            curve_b: l3,
        }),
        Constraint::Geometric(G::Concentric { a: k1, b: a2 }),
        Constraint::Geometric(G::EqualLength { line_a: l1, line_b: l3 }),
        Constraint::Geometric(G::EqualRadius { a: k2, b: a1 }),
        Constraint::Geometric(G::Midpoint { point: p[9], curve: l2 }),
        Constraint::Geometric(G::Symmetric {
            a: p[4],
            b: p[6],
            line: l3,
        }),
        Constraint::Geometric(G::PointOnCurve { point: p[3], curve: l1 }),
        Constraint::Geometric(G::PointOnCurve { point: p[5], curve: k2 }),
        Constraint::Geometric(G::PointOnCurve { point: p[0], curve: a2 }),
        Constraint::Geometric(G::PointOnCurve { point: p[6], curve: e1 }),
        Constraint::Geometric(G::PointOnCurve { point: p[4], curve: e2 }),
        Constraint::Geometric(G::Fix { point: p[11] }),
        Constraint::Value(V::PointPointDistance {
            a: p[0],
            b: p[7],
            value: 2.0,
        }),
        Constraint::Value(V::PointLineDistance {
            point: p[4],
            line: l2,
            value: 1.0,
        }),
        Constraint::Value(V::LineLineDistance {
            line_a: l3,
            line_b: l2,
            value: 1.5,
        }),
        Constraint::Value(V::HorizontalDistance {
            a: p[3],
            b: p[8],
            value: 1.0,
        }),
        Constraint::Value(V::VerticalDistance {
            a: p[5],
            b: p[6],
            value: 2.0,
        }),
        Constraint::Value(V::Angle {
            line_a: l1,
            line_b: l2,
            value: 0.4,
            supplementary: false,
        }),
        Constraint::Value(V::Radius { circle: a1, value: 1.0 }),
        Constraint::Value(V::Diameter { circle: k1, value: 3.0 }),
        Constraint::Value(V::ArcAngle { arc: a1, value: 2.0 }),
        Constraint::Value(V::ArcAngle { arc: a2, value: 1.0 }),
    ];
    for c in constraints {
        constrain(&mut s, c);
    }
    let system = System::new(&s);
    let x = system.start();
    let (_, j) = system.evaluate(&x);
    let h = 1e-6;
    for k in 0..system.unknowns() {
        let shifted = |d: f64| {
            let mut y = x.clone();
            y[k] += d;
            system.evaluate(&y).0
        };
        let (plus, minus): (Vector, Vector) = (shifted(h), shifted(-h));
        for row in 0..system.rows() {
            let numeric = (plus[row] - minus[row]) / (2.0 * h);
            assert!(
                (j[(row, k)] - numeric).abs() <= 1e-6 * (1.0 + numeric.abs()),
                "row {row} ({:?}), unknown {k}: {} against {numeric}",
                system.owner(row),
                j[(row, k)]
            );
        }
    }
}

#[test]
fn a_failing_edit_leaves_the_batch_undone() {
    let start = empty();
    let mut edits = line_edits(0, 0.0, 0.0, 4.0, 0.0);
    edits.push(dimension(V::Radius {
        circle: created(2, 0),
        value: 1.0,
    }));
    let error = start.edit(&edits).expect_err("a line has no radius");
    assert_eq!(error, SketchError::WrongEntityKind(edits_name_of_first_line()));
    // Only the origin.
    assert_eq!(start.points().count(), 1);
    let (s, c) = start.edit(&line_edits(0, 0.0, 0.0, 4.0, 0.0)).expect("solves");
    assert_eq!(c[2][0].to_text(), "Sketch 1 / Line 1");
    assert_eq!(s.entities().count(), 1);
    let unknown = s.remove_entity(&Name::numbered(Some(s.name().clone()), pm_naming::Token::Line, 9));
    assert!(matches!(unknown, Err(SketchError::Unknown(_))));
}

fn edits_name_of_first_line() -> Name {
    Name::numbered(Some(empty().name().clone()), pm_naming::Token::Line, 1)
}

#[test]
fn splitting_a_line_gives_two_collinear_pieces() {
    let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(4.0, 0.0, 0.0),
    });
    edits.push(condition(G::PointOnCurve {
        point: created(3, 0),
        curve: created(2, 0),
    }));
    edits.push(condition(G::HorizontalLine { line: created(2, 0) }));
    let (s, c) = build(&edits);
    let (split, pieces) = s.split(&c[2][0], SplitPlace::At(c[3][0].clone())).expect("splits");
    assert_eq!(pieces.len(), 2);
    assert_eq!(pieces[0].to_text(), "Sketch 1 / Line 1 ‹Sketch 1: Piece, Stored 1›");
    assert_eq!(pieces[1].root(), c[2][0]);
    assert_eq!(split.entities().count(), 2);
    assert!(split.object(&c[2][0]).is_err());
    // The point on the line is an end of both pieces now, Horizontal went to the first, Collinear ties them.
    let kinds: Vec<String> = split
        .constraints()
        .map(|(id, _)| format!("{:?}", split.named_constraint(id)))
        .collect();
    assert_eq!(kinds.len(), 2);
    assert!(kinds[0].starts_with("Geometric(HorizontalLine"));
    assert!(kinds[1].starts_with("Geometric(Collinear"));
    assert_eq!(split.analysis().degrees_of_freedom, 4);
    let at_an_end = s.split(&c[2][0], SplitPlace::At(c[0][0].clone()));
    assert!(matches!(at_an_end, Err(SketchError::Degenerate(_))));
}

#[test]
fn a_line_is_split_at_the_point_of_it_nearest_to_a_position() {
    let (s, c) = build(&line_edits(0, 0.0, 0.0, 8.0, 6.0));
    // 5 along the line and 0.5 beside it.
    let (split, created) = s
        .edit(&[SketchEdit::Split {
            entity: named(&c[2][0]),
            at: SplitPlace::Nearest(Vec3::new(4.0 - 0.3, 3.0 + 0.4, 7.0)),
        }])
        .expect("splits");
    // Two pieces, the point between them, Collinear.
    assert_eq!(created[0].len(), SPLIT_PIECES + 2);
    assert!(position(&split, &created[0][SPLIT_PIECES]).coincides(Vec3::new(4.0, 3.0, 0.0), SOLVED));
    let between = split.point_id(&created[0][SPLIT_PIECES]).expect("a point");
    let ends: Vec<_> = created[0][..SPLIT_PIECES]
        .iter()
        .map(|name| split.entity(entity_id(&split, name)).geometry.ends().expect("a line"))
        .collect();
    assert_eq!((ends[0].1, ends[1].0), (between, between));
    // A later edit of the batch takes the new point: the split of a line at its crossing with another.
    let crossing = [line_edits(0, 0.0, 0.0, 10.0, 0.0), line_edits(3, 4.0, -2.0, 4.0, 2.0)].concat();
    let (s, c) = build(&crossing);
    let (split, created) = s
        .edit(&[
            SketchEdit::Split {
                entity: named(&c[2][0]),
                at: SplitPlace::Nearest(Vec3::new(4.01, 0.0, 0.0)),
            },
            condition(G::PointOnCurve {
                point: SketchRef::Created {
                    edit: 0,
                    index: SPLIT_PIECES,
                },
                curve: named(&c[5][0]),
            }),
        ])
        .expect("splits");
    let between = position(&split, &created[0][SPLIT_PIECES]);
    assert!((between.y - position(&split, &c[0][0]).y).abs() < SOLVED);
    assert!((between.x - position(&split, &c[3][0]).x).abs() < SOLVED);
}

#[test]
fn a_split_at_the_nearest_point_is_the_split_at_that_point() {
    let mut s = empty();
    let c = point(&mut s, 0.0, 0.0);
    let a = point(&mut s, 2.0, 0.0);
    let m = point(&mut s, 0.0, 2.0);
    let b = point(&mut s, -2.0, 0.0);
    let on = Vec3::new(2.0 * pm_numerics::cos(1.0), 2.0 * pm_numerics::sin(1.0), 0.0);
    let at = point(&mut s, on.x, on.y);
    arc(&mut s, c, a, m, b);
    let (s, _) = s.edit(&[]).expect("solves");
    let arc_name = s.entities().next().expect("the arc").1.name.clone();
    let at_point = s
        .split(&arc_name, SplitPlace::At(s.point(at).name.clone()))
        .expect("splits");
    let nearest = s.split(&arc_name, SplitPlace::Nearest(on * 1.5)).expect("splits");
    assert_eq!(at_point.1, nearest.1);
    for (one, other) in at_point.1.iter().zip(&nearest.1) {
        let curve = |s: &Sketch, name: &Name| s.entity_curve(entity_id(s, name)).expect("valid").expect("a curve");
        let (one, other) = (curve(&at_point.0, one), curve(&nearest.0, other));
        assert!((one.t0 - other.t0).abs() < SOLVED && (one.t1 - other.t1).abs() < SOLVED);
    }
}

#[test]
fn a_split_at_the_nearest_point_needs_one_between_the_ends() {
    let (s, c) = build(&line_edits(0, 0.0, 0.0, 10.0, 0.0));
    for beyond in [-3.0, 0.0, 10.0, 13.0] {
        let split = s.split(&c[2][0], SplitPlace::Nearest(Vec3::new(beyond, 1.0, 0.0)));
        assert_eq!(split.err(), Some(SketchError::Degenerate(c[2][0].clone())));
    }
    let (s, c) = build(&circle_edits(0, 0.0, 0.0, 2.0));
    let split = s.split(&c[1][0], SplitPlace::Nearest(Vec3::new(2.0, 0.0, 0.0)));
    assert_eq!(split.err(), Some(SketchError::WrongEntityKind(c[1][0].clone())));
}

#[test]
fn a_point_on_two_lines_splits_both() {
    let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
    edits.extend(line_edits(3, 3.0, -2.0, 5.0, 2.5));
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(4.1, 0.2, 0.0),
    });
    for at in [2, 5] {
        edits.push(condition(G::PointOnCurve {
            point: created(6, 0),
            curve: created(at, 0),
        }));
    }
    let (s, c) = build(&edits);
    // Where the solve put the point on both lines.
    let split = |line: usize| SketchEdit::Split {
        entity: named(&c[line][0]),
        at: SplitPlace::At(named(&c[6][0])),
    };
    let (split, _) = s.edit(&[split(2), split(5)]).expect("splits both");
    let point = split.point_id(&c[6][0]).expect("the point stays");
    assert_eq!(split.entities_on_point(point).len(), 2 * SPLIT_PIECES);
}

#[test]
fn splitting_an_arc_keeps_its_circle() {
    let mut s = empty();
    let c = point(&mut s, 0.0, 0.0);
    let a = point(&mut s, 1.0, 0.0);
    let m = point(&mut s, 0.0, 1.0);
    let b = point(&mut s, -1.0, 0.0);
    let at = point(&mut s, pm_numerics::cos(1.0), pm_numerics::sin(1.0));
    arc(&mut s, c, a, m, b);
    let (s, _) = s.edit(&[]).expect("solves");
    let arc_name = s.entities().next().expect("the arc").1.name.clone();
    let (split, pieces) = s
        .split(&arc_name, SplitPlace::At(s.point(at).name.clone()))
        .expect("splits");
    assert_eq!(pieces.len(), 2);
    assert_eq!(split.entities().count(), 2);
    // The old mid point is unused and gone; both pieces have new ones in their middle.
    assert!(split.object(&s.point(m).name).is_err());
    let lengths: Vec<f64> = split
        .entities()
        .map(|(id, _)| {
            let curve = split.entity_curve(id).expect("valid").expect("a curve");
            curve.t1 - curve.t0
        })
        .collect();
    assert!((lengths[0] - 1.0).abs() < 1e-9 && (lengths[1] - (PI - 1.0)).abs() < 1e-9);
    // Sharing centre and split point, the pieces need no tie.
    assert_eq!(split.constraints().count(), 0);
}

#[test]
fn trimming_removes_the_piece_at_the_pick() {
    let mut edits = rectangle(0.0, 0.0, 10.0, 5.0);
    edits.extend(line_edits(12, 5.0, -2.0, 5.0, 7.0));
    let (s, c) = build(&edits);
    let trimmed = s.trim(&c[14][0], Vec3::new(5.0, -1.5, 0.0)).expect("trims");
    assert_eq!(trimmed.entities().count(), 5);
    let piece = trimmed.entities().last().expect("the piece").1.clone();
    assert_eq!(piece.name.root(), c[14][0]);
    let EntityGeometry::Line(l) = piece.geometry else {
        panic!("a line piece");
    };
    assert!(
        trimmed
            .point(l.start)
            .position
            .coincides(Vec3::new(5.0, 0.0, 0.0), 1e-9)
    );
    assert!(trimmed.point(l.end).position.coincides(Vec3::new(5.0, 7.0, 0.0), 1e-9));
    // The old lower end is gone; the new end lies on the bottom line.
    assert!(trimmed.object(&c[12][0]).is_err());
    let last = trimmed.constraints().last().expect("a constraint").0;
    assert!(format!("{:?}", trimmed.named_constraint(last)).starts_with("Geometric(PointOnCurve"));
    let none = trimmed.trim(&c[4][0], Vec3::new(1.0, 0.0, 0.0));
    assert!(none.is_ok(), "the bottom line is cut by the piece");
}

#[test]
fn trimming_a_circle_leaves_an_arc() {
    let mut edits = circle_edits(0, 0.0, 0.0, 2.0);
    edits.extend(line_edits(2, 0.0, -3.0, 0.0, 3.0));
    let (s, c) = build(&edits);
    let trimmed = s.trim(&c[1][0], Vec3::new(-2.0, 0.0, 0.0)).expect("trims");
    let arc = trimmed
        .entities()
        .find(|(_, e)| matches!(e.geometry, EntityGeometry::Arc(_)))
        .expect("an arc")
        .0;
    let curve = trimmed.entity_curve(arc).expect("valid").expect("a curve");
    assert!((curve.t1 - PI).abs() < 1e-9);
    assert!(pm_geometry::CurveEval::eval(&curve.curve, PI / 2.0).coincides(Vec3::new(2.0, 0.0, 0.0), 1e-9));
    let lonely = build(&circle_edits(0, 0.0, 0.0, 2.0));
    assert_eq!(
        lonely.0.trim(&lonely.1[1][0], Vec3::ZERO).err(),
        Some(SketchError::NoIntersection(lonely.1[1][0].clone()))
    );
}

#[test]
fn extending_a_line_reaches_its_target() {
    let mut edits = line_edits(0, 0.0, 0.0, 2.0, 0.0);
    edits.extend(line_edits(3, 5.0, -1.0, 5.0, 1.0));
    let (s, c) = build(&edits);
    let extended = s.extend(&c[2][0], &c[1][0], &c[5][0]).expect("extends");
    assert!(position(&extended, &c[1][0]).coincides(Vec3::new(5.0, 0.0, 0.0), 1e-9));
    let backwards = s.extend(&c[2][0], &c[0][0], &c[5][0]);
    assert_eq!(backwards.err(), Some(SketchError::NoIntersection(c[2][0].clone())));
    let not_an_end = s.extend(&c[2][0], &c[3][0], &c[5][0]);
    assert!(matches!(not_an_end, Err(SketchError::NotOnEntity { .. })));
}

#[test]
fn an_end_held_where_it_is_is_not_extended() {
    let mut edits = line_edits(0, -3.0, 0.0, 2.0, 0.0);
    edits.extend(line_edits(3, 5.0, -1.0, 5.0, 1.0));
    let (s, c) = build(&edits);
    // The end of the line becomes the origin, which stays at (0, 0).
    let origin = s.point(s.origin()).name.clone();
    let s = s.merge_points(&origin, &c[1][0]).expect("merges");
    let held = s.extend(&c[2][0], &origin, &c[5][0]);
    assert_eq!(held.err(), Some(SketchError::Origin));
}

#[test]
fn merging_points_joins_lines_and_refuses_degenerate_ones() {
    let mut edits = line_edits(0, 0.0, 0.0, 2.0, 0.0);
    edits.extend(line_edits(3, 2.0, 0.0, 2.0, 3.0));
    let (s, c) = build(&edits);
    let merged = s.merge_points(&c[1][0], &c[3][0]).expect("merges");
    // Three points of the lines and the origin.
    assert_eq!(merged.points().count(), 4);
    assert_eq!(
        merged.entities_on_point(merged.point_id(&c[1][0]).expect("kept")).len(),
        2
    );
    let degenerate = s.merge_points(&c[0][0], &c[1][0]);
    assert_eq!(degenerate.err(), Some(SketchError::Degenerate(c[2][0].clone())));
}

#[test]
fn removing_an_entity_removes_its_constraints_and_unused_points() {
    let mut edits = line_edits(0, 0.0, 0.0, 2.0, 0.0);
    edits.push(condition(G::HorizontalLine { line: created(2, 0) }));
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(9.0, 9.0, 0.0),
    });
    let (s, c) = build(&edits);
    let removed = s.remove_entity(&c[2][0]).expect("removes");
    assert_eq!(removed.entities().count(), 0);
    assert_eq!(removed.constraints().count(), 0);
    // The point of its own and the origin.
    assert_eq!(removed.points().count(), 2);
    assert!(removed.object(&c[4][0]).is_ok());
    let constraint = s.remove_constraint(&c[3][0]).expect("removes");
    assert_eq!(constraint.constraints().count(), 0);
}

#[test]
fn a_deleted_line_takes_the_symmetric_of_its_ends_with_it() {
    // A line beside the axis, its image tied to it by `Symmetric` at both ends, and a point entity tied to a third.
    let mut s = empty();
    let (a, b) = (point(&mut s, 0.0, -10.0), point(&mut s, 0.0, 20.0));
    let axis = line(&mut s, a, b);
    let mut side = |x: f64| {
        let ends = [point(&mut s, x, 0.0), point(&mut s, 2.0 * x, 8.0)];
        (ends, line(&mut s, ends[0], ends[1]))
    };
    let ((left, _), (right, image)) = (side(-5.0), side(5.0));
    let symmetric = |a, b| Constraint::Geometric(G::Symmetric { a, b, line: axis });
    for (p, q) in left.into_iter().zip(right) {
        constrain(&mut s, symmetric(p, q));
    }
    let alone = point(&mut s, 7.0, 15.0);
    entity(&mut s, EntityGeometry::Point(PointEntity { point: alone }));
    constrain(&mut s, symmetric(left[1], alone));
    let delete = |s: &Sketch, e: EntityId| s.remove_entity(&s.entity(e).name).expect("deletes");
    let gone = delete(&s, image);
    assert!(
        !gone.has_point(right[0]) && !gone.has_point(right[1]),
        "nothing of the image stays"
    );
    // The relation of the point entity stays: its point is an entity of its own, and the end of the source a line's.
    assert_eq!(gone.constraints().count(), 1);
    assert!(gone.has_point(alone) && gone.has_point(left[1]));
    // An end that another relation or another entity uses stays, with every relation on it.
    let mut held = s.clone();
    constrain(
        &mut held,
        Constraint::Geometric(G::HorizontalPoints { a: right[0], b: a }),
    );
    let far = point(&mut held, 30.0, 30.0);
    line(&mut held, right[1], far);
    let left_over = delete(&held, image);
    assert!(left_over.has_point(right[0]) && left_over.has_point(right[1]));
    assert_eq!(left_over.constraints().count(), held.constraints().count());
    // Without its axis nothing is symmetric about it, and both lines stay whole.
    let bare = delete(&s, axis);
    assert_eq!(bare.constraints().count(), 0);
    assert!(left.into_iter().chain(right).all(|p| bare.has_point(p)));
}

#[test]
fn removing_a_point_removes_what_uses_it() {
    // As in the bug report 2026-11-18-182331: a point of its own, which nothing uses, is deleted.
    let mut edits = rectangle(0.0, 0.0, 4.0, 2.0);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(9.0, 9.0, 0.0),
    });
    edits.push(condition(G::Fix { point: created(12, 0) }));
    let (s, c) = build(&edits);
    let remove = |s: &Sketch, point: &Name| s.edit(&[SketchEdit::RemovePoint { point: named(point) }]);
    let (alone, _) = remove(&s, &c[12][0]).expect("removes");
    assert!(alone.object(&c[12][0]).is_err());
    assert!(alone.object(&c[13][0]).is_err(), "the fix on it goes with it");
    assert_eq!(alone.entities().count(), 4);
    // A corner takes the two sides on it, as removing them would, with their constraints; the other corners stay,
    // since the other sides use them.
    let (corner, _) = remove(&s, &c[0][0]).expect("removes");
    let expected = s
        .edit(&[
            SketchEdit::RemoveEntity {
                entity: named(&c[4][0]),
            },
            SketchEdit::RemoveEntity {
                entity: named(&c[7][0]),
            },
        ])
        .expect("removes")
        .0;
    assert!(corner.object(&c[0][0]).is_err());
    let names = |s: &Sketch| {
        let mut all: Vec<Name> = s.points().map(|(_, p)| p.name.clone()).collect();
        all.extend(s.entities().map(|(_, e)| e.name.clone()));
        all.extend(s.constraints().map(|(_, k)| k.name.clone()));
        all.sort();
        all
    };
    assert_eq!(names(&corner), names(&expected));
    // The origin stays.
    let origin = Sketch::origin_name(s.name());
    assert_eq!(remove(&s, &origin).err(), Some(SketchError::Origin));
}

#[test]
fn constraints_check_the_kinds_of_their_entities() {
    let mut edits = circle_edits(0, 0.0, 0.0, 2.0);
    edits.extend(line_edits(2, 3.0, 0.0, 5.0, 1.0));
    let (s, c) = build(&edits);
    let parallel = Constraint::Geometric(G::Parallel {
        line_a: c[4][0].clone(),
        line_b: c[1][0].clone(),
    });
    assert_eq!(
        s.add_constraint(parallel).err(),
        Some(SketchError::WrongEntityKind(c[1][0].clone()))
    );
    let g2 = Constraint::Geometric(G::CurvatureContinuous {
        curve_a: c[4][0].clone(),
        curve_b: c[4][0].clone(),
    });
    assert!(s.add_constraint(g2).is_ok(), "a line shares its ends with itself");
    let point_as_entity = Constraint::Geometric(G::HorizontalLine { line: c[0][0].clone() });
    assert_eq!(
        s.add_constraint(point_as_entity).err(),
        Some(SketchError::WrongEntityKind(c[0][0].clone()))
    );
    assert!(matches!(
        s.set_value(&c[0][0], 1.0),
        Err(SketchError::WrongEntityKind(_))
    ));
}

#[test]
fn solving_again_gives_the_same_points() {
    // Solved points of the solver: the same within the linear resolution.
    let (s, _) = halved_rectangle();
    let again = s.solve().expect("solves");
    for (id, p) in s.points() {
        let q = again.point(id).position;
        assert!(
            q.dist(p.position) <= pm_numerics::LINEAR_RESOLUTION,
            "{q:?} against {:?}",
            p.position
        );
    }
    let (first, c) = build(&dimensioned_rectangle());
    let (second, _) = build(&dimensioned_rectangle());
    let (p, q) = (position(&first, &c[2][0]), position(&second, &c[2][0]));
    assert!(p.dist(q) <= pm_numerics::LINEAR_RESOLUTION, "{p:?} against {q:?}");
}

#[test]
fn trimming_the_middle_of_a_line_leaves_two_collinear_pieces() {
    let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
    edits.extend(line_edits(3, 3.0, -1.0, 3.0, 1.0));
    edits.extend(line_edits(6, 7.0, -1.0, 7.0, 1.0));
    let (s, c) = build(&edits);
    let (trimmed, created) = s
        .edit(&[SketchEdit::Trim {
            entity: named(&c[2][0]),
            pick: Vec3::new(5.0, 0.2, 0.0),
        }])
        .expect("trims");
    // Two pieces, two new ends, then PointOnCurve twice and Collinear.
    assert_eq!(created[0].len(), 7);
    assert!(created[0][..2].iter().all(|n| n.root() == c[2][0]));
    let tie = trimmed.constraint_id(&created[0][6]).expect("a constraint");
    assert!(format!("{:?}", trimmed.named_constraint(tie)).starts_with("Geometric(Collinear"));
    assert!(position(&trimmed, &created[0][2]).coincides(Vec3::new(3.0, 0.0, 0.0), SOLVED));
    assert!(position(&trimmed, &created[0][3]).coincides(Vec3::new(7.0, 0.0, 0.0), SOLVED));
}

#[test]
fn extending_an_arc_grows_it_around_its_centre() {
    let mut s = empty();
    let c = point(&mut s, 0.0, 0.0);
    let a = point(&mut s, 1.0, 0.0);
    let m = point(&mut s, pm_numerics::cos(0.5), pm_numerics::sin(0.5));
    let b = point(&mut s, pm_numerics::cos(1.0), pm_numerics::sin(1.0));
    arc(&mut s, c, a, m, b);
    let p = point(&mut s, -2.0, 0.5);
    let q = point(&mut s, 2.0, 0.5);
    line(&mut s, p, q);
    let (s, _) = s.edit(&[]).expect("solves");
    let names: Vec<Name> = s.entities().map(|(_, e)| e.name.clone()).collect();
    let end = s.point(b).name.clone();
    let extended = s.extend(&names[0], &end, &names[1]).expect("extends");
    // Past 1 rad, the arc meets y = 0.5 first at π − asin(0.5).
    let reached = position(&extended, &end);
    assert!(reached.coincides(Vec3::new(-pm_numerics::sqrt(0.75), 0.5, 0.0), SOLVED));
    let curve = extended
        .entity_curve(entity_id(&extended, &names[0]))
        .expect("valid")
        .expect("a curve");
    assert!((curve.t1 - (PI - pm_numerics::asin(0.5))).abs() < SOLVED);
}

#[test]
fn an_impossible_triangle_does_not_solve() {
    let mut edits = line_edits(0, 0.0, 0.0, 4.0, 0.0);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(2.0, 1.0, 0.0),
    });
    for (a, b, value) in [(0, 1, 5.0), (1, 3, 1.0), (3, 0, 1.0)] {
        edits.push(dimension(V::PointPointDistance {
            a: created(a, 0),
            b: created(b, 0),
            value,
        }));
    }
    let error = empty()
        .edit(&edits)
        .expect_err("the sides break the triangle inequality");
    assert!(matches!(
        error,
        SketchError::NotConverged(Some(_)) | SketchError::Overconstrained(_)
    ));
}

#[test]
fn every_sketch_has_its_origin_fixed_at_zero() {
    let s = empty();
    let origin = s.point(s.origin());
    assert_eq!(origin.name.to_text(), "Sketch 1 / Origin 1");
    assert_eq!(origin.name, Sketch::origin_name(s.name()));
    assert_eq!(origin.position, Vec3::ZERO);
    let (solved, _) = s.edit(&[]).expect("solves");
    assert_eq!(solved.analysis().degrees_of_freedom, 0);
    assert!(solved.analysis().is_determined(&origin.name));
    let dragged = solved.drag(&origin.name, Vec3::new(3.0, 3.0, 0.0)).expect("solves");
    assert!(dragged.point(dragged.origin()).position.coincides(Vec3::ZERO, SOLVED));
}

#[test]
fn a_circle_centred_on_the_origin_stays_there_and_the_origin_is_never_removed() {
    let (s, c) = build(&circle_edits(0, 1.0, 1.0, 2.0));
    let origin = Sketch::origin_name(s.name());
    // Merged either way round, the origin stays and the centre becomes it.
    let merged = s.merge_points(&c[0][0], &origin).expect("merges");
    assert!(merged.object(&c[0][0]).is_err());
    let centre = merged.entities_on_point(merged.origin());
    assert_eq!(centre, vec![entity_id(&merged, &c[1][0])]);
    assert_eq!(merged.point(merged.origin()).position, Vec3::ZERO);
    // Removing the circle leaves the origin, which nothing else uses.
    let removed = merged.remove_entity(&c[1][0]).expect("removes");
    assert_eq!(
        removed.points().map(|(id, _)| id).collect::<Vec<_>>(),
        vec![removed.origin()]
    );
    // A file keeps the circle on the origin without storing the origin.
    let content = merged.content();
    assert!(content.points.is_empty());
    let restored = Sketch::from_content(s.name().clone(), *merged.frame(), content).expect("restores");
    assert_eq!(restored.entities_on_point(restored.origin()).len(), 1);
}

#[test]
fn a_constraint_that_pulls_the_origin_away_is_in_conflict() {
    let mut edits = vec![SketchEdit::AddPoint {
        position: Vec3::new(5.0, 0.0, 0.0),
    }];
    edits.push(condition(G::Fix { point: created(0, 0) }));
    let (s, c) = build(&edits);
    let origin = Sketch::origin_name(s.name());
    let error = s
        .edit(&[dimension(V::PointPointDistance {
            a: named(&origin),
            b: named(&c[0][0]),
            value: 3.0,
        })])
        .expect_err("the origin and the fixed point are 5 apart");
    assert!(matches!(error, SketchError::Overconstrained(_)), "{error:?}");
}

#[test]
fn a_dragged_line_moves_with_the_pointer_and_keeps_its_length() {
    let (s, c) = build(&line_edits(0, 0.0, 0.0, 4.0, 0.0));
    let pulls = s
        .entity_pulls(&c[2][0], Vec3::new(2.0, 0.0, 0.0), Vec3::new(3.0, 5.0, 0.0))
        .expect("a line");
    let dragged = s.drag_pulls(&pulls).expect("solves");
    assert!(position(&dragged, &c[0][0]).coincides(Vec3::new(1.0, 5.0, 0.0), SOLVED));
    assert!(position(&dragged, &c[1][0]).coincides(Vec3::new(5.0, 5.0, 0.0), SOLVED));
}

#[test]
fn a_dragged_circle_keeps_its_centre_and_takes_the_radius_to_the_pointer() {
    let (s, c) = build(&circle_edits(0, 1.0, 1.0, 2.0));
    let pulls = s
        .entity_pulls(&c[1][0], Vec3::new(3.0, 1.0, 0.0), Vec3::new(1.0, 6.0, 0.0))
        .expect("a circle");
    let dragged = s.drag_pulls(&pulls).expect("solves");
    assert!(position(&dragged, &c[0][0]).coincides(Vec3::new(1.0, 1.0, 0.0), SOLVED));
    let EntityGeometry::Circle(circle) = &dragged.entity(entity_id(&dragged, &c[1][0])).geometry else {
        panic!("a circle");
    };
    assert!((circle.radius - 5.0).abs() < SOLVED);
}

#[test]
fn a_circle_or_an_arc_whose_radius_is_held_is_dragged_as_a_whole() {
    let shift = Vec3::new(4.0, -3.0, 0.0);
    // A circle around (1, 1) with a radius of 2 that a dimension holds.
    let mut edits = circle_edits(0, 1.0, 1.0, 2.0);
    let ring = created(1, 0);
    edits.push(dimension(V::Radius {
        circle: ring,
        value: 2.0,
    }));
    let (s, c) = build(&edits);
    assert!(s.analysis().is_radius_held(&c[1][0]) && !s.analysis().is_determined(&c[1][0]));
    let grab = Vec3::new(3.0, 1.0, 0.0);
    let pulls = s.entity_pulls(&c[1][0], grab, grab + shift).expect("a circle");
    let dragged = s.drag_pulls(&pulls).expect("solves");
    assert!(position(&dragged, &c[0][0]).coincides(Vec3::new(5.0, -2.0, 0.0), SOLVED));
    // The arc of a rounded corner, whose radius the fillet holds: the lines beside it go along.
    let mut edits = line_edits(0, 0.0, 0.0, 40.0, 0.0);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(0.0, 30.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(crate::entity::LineEntity {
            start: created(0, 0),
            end: created(3, 0),
        }),
        construction: false,
    });
    edits.push(SketchEdit::Fillet {
        corner: created(0, 0),
        radius: 5.0,
    });
    let (s, _) = build(&edits);
    let round = s
        .entities()
        .find(|(_, e)| matches!(e.geometry, EntityGeometry::Arc(_)))
        .expect("the round");
    assert!(s.analysis().is_radius_held(&round.1.name));
    let points = round.1.geometry.points();
    let grab = s.point(round.1.geometry.arc().mid).position;
    let pulls = s.entity_pulls(&round.1.name, grab, grab + shift).expect("an arc");
    let dragged = s.drag_pulls(&pulls).expect("solves");
    // The far ends follow by turning the lines a little, so the arc goes on its circle by as little.
    let centre = points[0];
    assert!(dragged.point(centre).position.dist(s.point(centre).position + shift) < 0.5);
    let radius = dragged.point(points[1]).position.dist(dragged.point(centre).position);
    assert!((radius - 5.0).abs() < SOLVED);
}

#[test]
fn a_dragged_point_is_the_special_case_of_a_pull() {
    let (s, c) = build(&line_edits(0, 0.0, 0.0, 4.0, 0.0));
    let target = Vec3::new(2.0, 3.0, 0.0);
    let by_point = s.drag(&c[0][0], target).expect("solves");
    let p = s.point_id(&c[0][0]).expect("a point");
    let by_pull = s
        .drag_pulls(&[DragPull::Point {
            point: p,
            target,
            sight: None,
        }])
        .expect("solves");
    assert_eq!(position(&by_point, &c[0][0]), position(&by_pull, &c[0][0]));
}

/// The radius of a circle.
fn radius_of(s: &Sketch, circle: EntityId) -> f64 {
    let EntityGeometry::Circle(k) = &s.entity(circle).geometry else {
        panic!("a circle");
    };
    k.radius
}

#[test]
fn a_tangent_at_a_point_on_both_curves_touches_exactly_there() {
    // The end of the line lies on the circle by a constraint, not as a shared end.
    let mut s = empty();
    let c = point(&mut s, 1.0, 1.0);
    let k = circle(&mut s, c, 2.0);
    let a = point(&mut s, -6.0, 3.4);
    let b = point(&mut s, 1.2, 3.1);
    let l = line(&mut s, a, b);
    constrain(&mut s, Constraint::Geometric(G::PointOnCurve { point: b, curve: k }));
    constrain(&mut s, Constraint::Geometric(G::Tangent { curve_a: l, curve_b: k }));
    let (s, _) = s.edit(&[]).expect("solves");
    let (pc, pa, pb, r) = (
        s.point(c).position,
        s.point(a).position,
        s.point(b).position,
        radius_of(&s, k),
    );
    let d = (pb - pa).normalized().expect("a line");
    // The radius to the common point is perpendicular to the line, to the precision of the solve; "distance equal to
    // the radius" with the point on the circle would leave the angle open by about √(target / r).
    assert!((pb - pc).dot(d).abs() <= SOLVED, "{}", (pb - pc).dot(d));
    // The general condition: the line touches the circle.
    assert!(((pc - pa).cross(d).length() - r).abs() <= SOLVED);
    // The origin (2), centre (2), radius (1) and the ends of the line (4), held by the origin (2), the point on the
    // circle (1) and the tangency (1).
    assert_eq!(s.analysis().degrees_of_freedom, 5);
}

#[test]
fn circles_tangent_at_a_point_on_both_touch_there() {
    let mut s = empty();
    let (c1, c2) = (point(&mut s, 1.0, 1.0), point(&mut s, 5.2, 1.3));
    let (k1, k2) = (circle(&mut s, c1, 2.0), circle(&mut s, c2, 2.1));
    let q = point(&mut s, 3.1, 1.2);
    constrain(&mut s, Constraint::Geometric(G::PointOnCurve { point: q, curve: k1 }));
    constrain(&mut s, Constraint::Geometric(G::PointOnCurve { point: q, curve: k2 }));
    constrain(
        &mut s,
        Constraint::Geometric(G::Tangent {
            curve_a: k1,
            curve_b: k2,
        }),
    );
    let (s, _) = s.edit(&[]).expect("solves");
    let (p1, p2, pq) = (s.point(c1).position, s.point(c2).position, s.point(q).position);
    // The general condition: the circles touch from outside, at the common point.
    assert!((p1.dist(p2) - radius_of(&s, k1) - radius_of(&s, k2)).abs() <= SOLVED);
    assert!((p1 - pq).cross((p2 - pq).normalized().expect("apart")).length() <= SOLVED);
    // The origin (2), two centres (4), two radii (2) and the point (2), held by the origin (2), the point on both
    // circles (2) and the tangency (1).
    assert_eq!(s.analysis().degrees_of_freedom, 5);
}

/// A circle on a trapezoid whose slanted sides are tangent to it at their upper ends, its bottom side halved by the
/// origin and the centre above the origin: the circle, the sides and the bottom side.
fn circle_on_a_trapezoid() -> (Sketch, EntityId, [EntityId; 3]) {
    let mut s = empty();
    let o = s.origin();
    let c = point(&mut s, 0.0, 49.636);
    let k = circle(&mut s, c, 42.884);
    let p = [(-38.959, 67.559), (-70.041, 0.0), (70.041, 0.0), (38.959, 67.559)].map(|(x, y)| point(&mut s, x, y));
    let left = line(&mut s, p[0], p[1]);
    let bottom = line(&mut s, p[1], p[2]);
    let right = line(&mut s, p[2], p[3]);
    for constraint in [
        G::VerticalPoints { a: c, b: o },
        G::PointOnCurve { point: p[0], curve: k },
        G::HorizontalLine { line: bottom },
        G::PointOnCurve { point: p[3], curve: k },
        G::Tangent {
            curve_a: right,
            curve_b: k,
        },
        G::Tangent {
            curve_a: left,
            curve_b: k,
        },
        G::EqualLength {
            line_a: right,
            line_b: left,
        },
        G::Midpoint {
            point: o,
            curve: bottom,
        },
    ] {
        constrain(&mut s, Constraint::Geometric(constraint));
    }
    let (s, _) = s.edit(&[]).expect("solves");
    (s, k, [left, right, bottom])
}

#[test]
fn dragging_a_side_the_constraints_hold_moves_nothing() {
    // The origin halves the bottom side, so it cannot move sideways. Each step of the drag pulls from the sketch
    // before the drag and solves from the sketch as dragged so far; the circle must not shrink step by step.
    let (s, k, [_, _, bottom]) = circle_on_a_trapezoid();
    let name = s.entity(bottom).name.clone();
    let mut dragged = s.clone();
    for step in 1..=40 {
        let pulls = s
            .entity_pulls(&name, Vec3::ZERO, Vec3::new(0.5 * f64::from(step), 0.0, 0.0))
            .expect("a line");
        dragged = dragged.drag_pulls(&pulls).expect("solves");
    }
    assert!((radius_of(&dragged, k) - radius_of(&s, k)).abs() <= SOLVED);
    for (id, p) in s.points() {
        assert!(dragged.point(id).position.coincides(p.position, SOLVED), "{:?}", p.name);
    }
}

#[test]
fn dragging_the_circle_on_the_trapezoid_takes_its_radius_to_the_pointer() {
    let (s, k, [left, right, _]) = circle_on_a_trapezoid();
    let name = s.entity(k).name.clone();
    let EntityGeometry::Circle(circle) = &s.entity(k).geometry else {
        panic!("a circle");
    };
    let center = s.point(circle.center).position;
    let grab = center + Vec3::new(radius_of(&s, k), 0.0, 0.0);
    let mut dragged = s.clone();
    for step in 1..=20 {
        let pulls = s
            .entity_pulls(&name, grab, grab + Vec3::new(0.5 * f64::from(step), 0.0, 0.0))
            .expect("a circle");
        dragged = dragged.drag_pulls(&pulls).expect("solves");
    }
    // The centre is held, the radius follows the pointer, and the sides stay tangent at their upper ends.
    let radius = radius_of(&dragged, k);
    assert!((radius - radius_of(&s, k) - 10.0).abs() <= 1e-3, "{radius}");
    assert!(dragged.point(circle.center).position.coincides(center, 1e-3));
    for side in [left, right] {
        let l = dragged.entity(side).geometry.line();
        let (a, b) = (dragged.point(l.start).position, dragged.point(l.end).position);
        let d = (b - a).normalized().expect("a line");
        assert!(((center - a).cross(d).length() - radius).abs() <= 1e-3);
    }
}

#[test]
fn a_point_on_an_ellipse_lands_on_it_and_the_axes_stay_perpendicular() {
    let mut s = empty();
    let (c, a, b) = (
        point(&mut s, 1.0, 1.0),
        point(&mut s, 5.0, 1.2),
        point(&mut s, 0.9, 3.0),
    );
    let e = entity(
        &mut s,
        EntityGeometry::Ellipse(EllipseEntity {
            center: c,
            major: a,
            minor: b,
        }),
    );
    let p = point(&mut s, 4.0, 3.0);
    constrain(&mut s, Constraint::Geometric(G::PointOnCurve { point: p, curve: e }));
    let (s, _) = s.edit(&[]).expect("solves");
    let at = |id: SketchPointId| s.point(id).position;
    let (u, w) = (at(a) - at(c), at(b) - at(c));
    assert!(u.dot(w).abs() <= SOLVED);
    let local = at(p) - at(c);
    let (x, y) = (local.dot(u) / u.length(), local.dot(w) / w.length());
    let on = (x / u.length()) * (x / u.length()) + (y / w.length()) * (y / w.length());
    assert!((on - 1.0).abs() <= 1e-7, "{on}");
    // Centre (2), the ends of the semi-axes (4) and the point (2) with the origin (2), held by the origin (2), the
    // perpendicular axes (1) and the point on the ellipse (1).
    assert_eq!(s.analysis().degrees_of_freedom, 6);
    let curve = s.entity_curve(e).expect("valid").expect("a curve");
    assert!(curve.closed);
}

/// An ellipse around (1, 1) with the semi-axes 4 and 2, turned, its names (centre, major, minor, ellipse), and two
/// lines across it.
fn cut_ellipse() -> (Sketch, Vec<Vec<Name>>) {
    let (cos, sin) = (0.8, 0.6);
    let mut edits: Vec<SketchEdit> = [(0.0, 0.0), (4.0 * cos, 4.0 * sin), (-2.0 * sin, 2.0 * cos)]
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(1.0 + x, 1.0 + y, 0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Ellipse(EllipseEntity {
            center: created(0, 0),
            major: created(1, 0),
            minor: created(2, 0),
        }),
        construction: false,
    });
    edits.extend(line_edits(4, 2.0, -9.0, 2.0, 9.0));
    edits.extend(line_edits(7, 0.5, -9.0, 0.5, 9.0));
    build(&edits)
}

#[test]
fn curves_with_a_centre_are_made_concentric_whatever_their_kind_and_others_are_refused() {
    let (s, c) = cut_ellipse();
    let mut edits = circle_edits(0, 9.0, 4.0, 2.0);
    let (ellipse, line) = (&c[3][0], &c[6][0]);
    let concentric = |b: &Name| {
        condition(G::Concentric {
            a: created(1, 0),
            b: named(b),
        })
    };
    edits.push(concentric(ellipse));
    let (with, made) = s.edit(&edits).expect("a circle about the centre of an ellipse");
    let centre = |name: &Name| {
        let geometry = &with.entity(entity_id(&with, name)).geometry;
        with.point(*geometry.center().expect("a centre")).position
    };
    assert!(centre(ellipse).coincides(centre(&made[1][0]), SOLVED));
    *edits.last_mut().expect("the relation") = concentric(line);
    assert_eq!(s.edit(&edits).err(), Some(SketchError::WrongEntityKind(line.clone())));
}

/// How far the curve of an entity runs off the ellipse of [`cut_ellipse`], in mm at most.
fn off_the_ellipse(s: &Sketch, name: &Name) -> f64 {
    let (cos, sin) = (0.8, 0.6);
    let curve = s.entity_curve(entity_id(s, name)).expect("valid").expect("a curve");
    (0..=50)
        .map(|i| {
            let p = curve.curve.eval(curve.t0 + (curve.t1 - curve.t0) * f64::from(i) / 50.0) - Vec3::new(1.0, 1.0, 0.0);
            let (x, y) = ((p.x * cos + p.y * sin) / 4.0, (p.y * cos - p.x * sin) / 2.0);
            (x * x + y * y - 1.0).abs()
        })
        .fold(0.0, f64::max)
}

#[test]
fn an_ellipse_is_trimmed_to_arcs_of_it_which_are_split_and_trimmed_on() {
    let (s, c) = cut_ellipse();
    let ellipse = &c[3][0];
    assert_eq!(
        s.split(ellipse, SplitPlace::Nearest(Vec3::new(5.0, 4.0, 0.0))).err(),
        Some(SketchError::WrongEntityKind(ellipse.clone()))
    );
    // Right of the line at x = 2; what stays runs across the start of the parameter.
    let pick = Vec3::new(4.2, 3.4, 0.0);
    let (rest, created) = s
        .edit(&[SketchEdit::Trim {
            entity: named(ellipse),
            pick,
        }])
        .expect("trims");
    let arc = &created[0][0];
    let EntityGeometry::EllipticalArc(geometry) = &rest.entity(entity_id(&rest, arc)).geometry else {
        panic!("an arc of the ellipse");
    };
    let name = |p| rest.point(p).name.clone();
    assert_eq!(
        [name(geometry.center), name(geometry.major), name(geometry.minor)],
        [0, 1, 2].map(|i| c[i][0].clone())
    );
    assert!(off_the_ellipse(&rest, arc) < 1e-9);
    let at = |p| rest.point(p).position;
    assert!((at(geometry.start).x - 2.0).abs() < SOLVED && (at(geometry.end).x - 2.0).abs() < SOLVED);
    assert!(at(geometry.mid).x < 1.0);
    // The arc again, split and trimmed at the other line.
    let (split, pieces) = rest
        .split(arc, SplitPlace::Nearest(Vec3::new(-2.0, -1.0, 0.0)))
        .expect("splits");
    assert_eq!(pieces.len(), 2);
    assert!(pieces.iter().all(|piece| off_the_ellipse(&split, piece) < 1e-9));
    let (two, created) = rest
        .edit(&[SketchEdit::Trim {
            entity: named(arc),
            pick: Vec3::new(-2.2, -1.4, 0.0),
        }])
        .expect("trims");
    for piece in &created[0][..2] {
        assert!(off_the_ellipse(&two, piece) < 1e-9);
        let curve = two
            .entity_curve(entity_id(&two, piece))
            .expect("valid")
            .expect("a curve");
        let (a, b) = (curve.curve.eval(curve.t0).x, curve.curve.eval(curve.t1).x);
        assert!(a.min(b) > 0.5 - SOLVED && a.max(b) < 2.0 + SOLVED);
    }
}

#[test]
fn a_constraint_on_an_ellipse_stays_with_its_piece() {
    let (s, c) = cut_ellipse();
    let mut edits = vec![SketchEdit::AddPoint {
        position: Vec3::new(-2.0, -1.2, 0.0),
    }];
    edits.push(condition(G::PointOnCurve {
        point: created(0, 0),
        curve: named(&c[3][0]),
    }));
    let (s, added) = s.edit(&edits).expect("adds");
    let (rest, trimmed) = s
        .edit(&[SketchEdit::Trim {
            entity: named(&c[3][0]),
            pick: Vec3::new(4.2, 3.4, 0.0),
        }])
        .expect("trims");
    let on = rest.constraint(rest.constraint_id(&added[1][0]).expect("it stays"));
    let Constraint::Geometric(G::PointOnCurve { curve, .. }) = &on.constraint else {
        panic!("a point on a curve");
    };
    assert_eq!(*curve, entity_id(&rest, &trimmed[0][0]));
}

/// The value of the dimension `name` of `s`.
fn dimension_value(s: &Sketch, name: &Name) -> Option<f64> {
    match s.object(name) {
        Ok(SketchObject::Constraint(id)) => s.constraint(id).constraint.value(),
        _ => None,
    }
}

#[test]
fn with_values_sets_values_and_moves_no_point_until_the_sketch_is_solved() {
    let edits = dimensioned_rectangle();
    let (s, c) = build(&edits);
    let width = c[edits.len() - 2][0].clone();
    let height = c[edits.len() - 1][0].clone();
    let changed = s
        .with_values(&[(width.clone(), 30.0), (height.clone(), 9.0)])
        .expect("values in range");
    assert_eq!(dimension_value(&changed, &width), Some(30.0));
    assert_eq!(dimension_value(&changed, &height), Some(9.0));
    for (id, p) in s.points() {
        assert_eq!(changed.point(id).position, p.position);
    }
    assert_eq!(changed.analysis(), s.analysis());
    // Solved, the sketch is the one the edits of the same values give.
    let solved = changed.solve().expect("solves");
    let edited = s
        .set_value(&width, 30.0)
        .and_then(|e| e.set_value(&height, 9.0))
        .expect("solves");
    for (id, p) in edited.points() {
        assert!(solved.point(id).position.dist(p.position) <= pm_numerics::LINEAR_RESOLUTION);
    }
}

#[test]
fn with_values_refuses_what_is_no_dimension_or_out_of_its_range() {
    let edits = dimensioned_rectangle();
    let (s, c) = build(&edits);
    let width = c[edits.len() - 2][0].clone();
    let fix = c[edits.len() - 3][0].clone();
    let corner = c[0][0].clone();
    let unknown = Name::numbered(Some(s.name().clone()), pm_naming::Token::Constraint, 99);
    assert_eq!(
        s.with_values(&[(unknown.clone(), 1.0)]).err(),
        Some(SketchError::Unknown(unknown))
    );
    assert_eq!(
        s.with_values(&[(fix.clone(), 1.0)]).err(),
        Some(SketchError::WrongEntityKind(fix))
    );
    assert_eq!(
        s.with_values(&[(corner.clone(), 1.0)]).err(),
        Some(SketchError::WrongEntityKind(corner))
    );
    assert!(matches!(
        s.with_values(&[(width.clone(), 30.0), (width.clone(), -1.0)]),
        Err(SketchError::OutOfRange(_))
    ));
    assert_eq!(dimension_value(&s, &width), Some(20.0), "the sketch is left as it was");
}

#[test]
fn an_expression_sets_the_value_of_a_dimension_as_its_kind_takes_it_and_a_typed_value_replaces_it() {
    let edits = dimensioned_rectangle();
    let (s, c) = build(&edits);
    let width = c[edits.len() - 2][0].clone();
    let fix = c[edits.len() - 3][0].clone();
    let expression = Expression::parse("=w").expect("an expression");
    let length = |value: f64| Value {
        value,
        quantity: Quantity::Length,
    };
    let set = |constraint: &Name, expression: Option<Expression>, value: Value| {
        s.edit(&[SketchEdit::SetExpression {
            constraint: named(constraint),
            expression,
            value,
        }])
        .map(|(sketch, _)| sketch)
    };
    let driven = set(&width, Some(expression.clone()), length(25.0)).expect("a dimension");
    let Ok(SketchObject::Constraint(id)) = driven.object(&width) else {
        panic!("the width is a constraint");
    };
    assert_eq!(driven.constraint(id).expression, Some(expression.clone()));
    assert_eq!(dimension_value(&driven, &width), Some(25.0));
    // A plain value is a length in millimetres; an expression without a variable sets the value only.
    let plain = set(&width, None, Value::plain(30.0)).expect("a dimension");
    assert_eq!(dimension_value(&plain, &width), Some(30.0));
    assert_eq!(plain.constraint(id).expression, None);
    // An angle is no length, a constraint without a value takes no expression, a value outside the range is refused.
    let angle = Value {
        value: 30.0,
        quantity: Quantity::Angle,
    };
    assert_eq!(
        set(&width, Some(expression.clone()), angle).err(),
        Some(SketchError::WrongQuantity {
            dimension: width.clone(),
            found: Quantity::Angle
        })
    );
    assert_eq!(
        set(&fix, Some(expression.clone()), length(1.0)).err(),
        Some(SketchError::WrongEntityKind(fix))
    );
    assert!(matches!(
        set(&width, Some(expression), length(-1.0)),
        Err(SketchError::OutOfRange(_))
    ));
    // A typed value replaces the expression.
    let typed = driven.set_value(&width, 22.0).expect("solves");
    assert_eq!(typed.constraint(id).expression, None);
    assert_eq!(dimension_value(&typed, &width), Some(22.0));
}

#[test]
fn a_line_dragged_across_the_centre_of_the_circle_it_touches_touches_it_from_the_other_side() {
    // The circle about the held origin (0, 0) touches a horizontal line 5 above it.
    let mut s = empty();
    let c = point(&mut s, 0.0, 0.0);
    let ring = circle(&mut s, c, 5.0);
    let (a, b) = (point(&mut s, -20.0, 5.0), point(&mut s, 20.0, 5.0));
    let l = line(&mut s, a, b);
    constrain(&mut s, Constraint::Geometric(G::Fix { point: c }));
    let tangent = G::Tangent {
        curve_a: l,
        curve_b: ring,
    };
    constrain(&mut s, Constraint::Geometric(tangent));
    constrain(&mut s, Constraint::Geometric(G::HorizontalLine { line: l }));
    let (start, _) = s.edit(&[]).expect("the sketch solves as it is drawn");
    let radius = |s: &Sketch| match &s.entity(ring).geometry {
        EntityGeometry::Circle(circle) => circle.radius,
        other => panic!("a circle, got {other:?}"),
    };
    // In one step from the start, and in steps that go on from each other.
    let mut shown = start.clone();
    for y in [3.0, 1.0, -1.0, -3.0, -20.0, 4.0] {
        for from in [&start, &shown.clone()] {
            let pulls = [a, b].map(|p| DragPull::Point {
                point: p,
                target: Vec3::new(from.point(p).position.x, y, 0.0),
                sight: None,
            });
            shown = from.drag_pulls(&pulls).expect("the circle follows the line");
            let at = shown.point(a).position.y;
            assert!((at - y).abs() < 1e-2, "the line at {at} for {y}");
            assert!(
                (radius(&shown) - at.abs()).abs() < SOLVED,
                "{} for {at}",
                radius(&shown)
            );
            // The end of the drag leaves everything where it was dropped, and the file has it so.
            let (dropped, _) = shown.edit(&[]).expect("the dragged sketch solves");
            assert!(dropped.point(a).position.coincides(shown.point(a).position, SOLVED));
            let content = dropped.content();
            let opened = Sketch::from_content(sketch_name(), ground(), content.clone()).expect("the file opens");
            assert_eq!(opened.content(), content);
        }
    }
}

#[test]
fn a_curve_does_not_run_through_its_own_centre() {
    let mut s = empty();
    let [c, start, mid, end, rim] =
        [(0.0, 0.0), (5.0, 0.0), (0.0, 5.0), (-5.0, 0.0), (0.0, -8.0)].map(|(x, y)| point(&mut s, x, y));
    let round = arc(&mut s, c, start, mid, end);
    let ring = circle(&mut s, c, 8.0);
    constrain(
        &mut s,
        Constraint::Geometric(G::PointOnCurve {
            point: rim,
            curve: ring,
        }),
    );
    let name = |p| s.point(p).name.clone();
    for curve in [round, ring] {
        let curve = s.entity(curve).name.clone();
        let own = G::PointOnCurve {
            point: name(c),
            curve: curve.clone(),
        };
        assert_eq!(
            s.add_constraint(Constraint::Geometric(own)).err(),
            Some(SketchError::Degenerate(curve))
        );
    }
    // The point on the circle is merged with its centre, either way around.
    let refused = Some(SketchError::Degenerate(s.entity(ring).name.clone()));
    assert_eq!(s.merge_points(&name(c), &name(rim)).err(), refused);
    assert_eq!(s.merge_points(&name(rim), &name(c)).err(), refused);
}

/// An arc of radius 10 about a point in the origin that opens by `degrees` from the x axis on, held to it.
fn opened_arc(degrees: f64) -> (Sketch, EntityId, Name) {
    let mut s = empty();
    let at = |s: &mut Sketch, angle: f64| point(s, 10.0 * cos(angle.to_radians()), 10.0 * sin(angle.to_radians()));
    let center = point(&mut s, 0.0, 0.0);
    let [start, middle, end] = [0.0, degrees / 2.0, degrees].map(|angle| at(&mut s, angle));
    let arc = arc(&mut s, center, start, middle, end);
    let value = degrees.to_radians();
    let opening = constrain(&mut s, Constraint::Value(V::ArcAngle { arc, value }));
    let name = s.constraint(opening).name.clone();
    (s, arc, name)
}

/// Panics unless the arc from its start through its middle to its end opens by `degrees`.
fn assert_opens(s: &Sketch, arc: EntityId, degrees: f64, case: &str) {
    let curve = s.entity_curve(arc).expect("no degenerate").expect("a curve");
    let opening = (curve.t1 - curve.t0).to_degrees();
    assert!(
        (opening - degrees).abs() < 1e-5,
        "{case}: opens by {opening}°, not {degrees}°"
    );
}

#[test]
fn an_opening_angle_holds_on_the_arc_through_its_middle_wherever_that_is_joined() {
    // On the side of the chord on which the centre is, beyond it, and on the other side of the circle.
    for (x, y) in [
        (3.0, 3.0),
        (5.0, 5.0),
        (4.0, 5.0),
        (5.2, 5.0),
        (-7.0, -7.0),
        (2.0, -9.0),
        (9.0, -2.0),
    ] {
        for degrees in [90.0, 250.0] {
            for is_held in [false, true] {
                let (mut s, arc, _) = opened_arc(degrees);
                let to = point(&mut s, x, y);
                if is_held {
                    fix(&mut s, to);
                }
                let middle = s.entity(arc).geometry.arc().mid;
                let case = format!("{degrees}° at ({x}, {y}), held: {is_held}");
                let joined = s
                    .merge_points(&s.point(to).name, &s.point(middle).name)
                    .unwrap_or_else(|e| panic!("{case}: {e:?}"));
                assert_opens(&joined, arc, degrees, &case);
            }
        }
    }
}

#[test]
fn an_opening_angle_holds_on_the_arc_through_its_middle_when_it_changes_or_is_dragged() {
    // An arc whose start and centre are held and whose middle was drawn near its end.
    let (mut s, arc, opening) = opened_arc(300.0);
    let points = s.entity(arc).geometry.arc().clone();
    fix(&mut s, points.start);
    fix(&mut s, points.center);
    let near_the_end = 280.0_f64.to_radians();
    s.set_position(
        points.mid,
        Vec3::new(10.0 * cos(near_the_end), 10.0 * sin(near_the_end), 0.0),
    );
    let (s, _) = s.edit(&[]).expect("the middle goes to the middle");
    for degrees in [1.0_f64, 10.0, 60.0, 180.0, 350.0] {
        let changed = s.set_value(&opening, degrees.to_radians()).expect("solves");
        assert_opens(&changed, arc, degrees, "a new value");
    }
    let (s, arc, _) = opened_arc(90.0);
    let middle = s.point(s.entity(arc).geometry.arc().mid).name.clone();
    for (k, x) in (-3..=3).flat_map(|k| [-20.0, -7.0, 1.0, 4.0, 12.0].map(|x| (k, x))) {
        let target = Vec3::new(x, 6.0 * f64::from(k) + 1.0, 0.0);
        let dragged = s.drag(&middle, target).expect("the arc is free");
        assert_opens(&dragged, arc, 90.0, &format!("dragged to {target:?}"));
    }
}
