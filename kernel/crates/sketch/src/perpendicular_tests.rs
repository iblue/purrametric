//! Tests of a line at a right angle to a curve that is no line: to a circle or an arc wherever the line lies, to a fixed
//! curve, a conic and a spline by control points where it meets them, and what the relation refuses.

use std::sync::Arc;

use pm_geometric_algorithms::prelude::GeometricAlgorithmsCurve;
use pm_geometry::{Circle, CubicEnds, Curve, CurveEval, Frame};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Transform, Vec3, cos, sin};

use crate::constraint::GeometricConstraint as G;
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{FIRST_YIELDED, SketchEdit, SketchRef, SplitPlace};
use crate::entity::{
    ArcEntity, CircleEntity, ConicEntity, ControlPointSplineEntity, EllipseEntity, EntityGeometry, FixedCurveEntity,
    InterpolatingSplineEntity, LineEntity,
};
use crate::error::SketchError;
use crate::id::SketchObject;
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{
    Nowhere, SOLVED, assert_rows_match_quotients, build, condition, created, empty, entity_id, ground, model, named,
    position, sketch_name,
};

/// The part of its length a free line keeps at least where a relation turns it by a right angle: where the closest
/// solution would take it to less, the solve turns it instead.
const KEPT: f64 = 0.1;

fn at(x: f64, y: f64) -> SketchEdit {
    in_space(x, y, 0.0)
}

fn in_space(x: f64, y: f64, z: f64) -> SketchEdit {
    SketchEdit::AddPoint {
        position: Vec3::new(x, y, z),
    }
}

fn draw(geometry: EntityGeometry<SketchRef>) -> SketchEdit {
    SketchEdit::AddEntity {
        geometry,
        construction: false,
    }
}

fn line(start: usize, end: usize) -> SketchEdit {
    draw(EntityGeometry::Line(LineEntity {
        start: created(start, 0),
        end: created(end, 0),
    }))
}

fn perpendicular(curve_a: SketchRef, curve_b: SketchRef) -> SketchEdit {
    condition(G::Perpendicular { curve_a, curve_b })
}

/// An arc about (0, 80) of the radius 80 (its centre, start, middle and end the edits 0 to 3, the arc 4), which starts
/// at (−48, 16), then a line from there to (`x`, `y`), the edits 5 and 6.
fn arc_with_line_to(x: f64, y: f64) -> Vec<SketchEdit> {
    vec![
        at(0.0, 80.0),
        at(-48.0, 16.0),
        at(0.0, 0.0),
        at(48.0, 16.0),
        draw(EntityGeometry::Arc(ArcEntity {
            center: created(0, 0),
            start: created(1, 0),
            mid: created(2, 0),
            end: created(3, 0),
        })),
        at(x, y),
        line(1, 5),
    ]
}

/// The way from the point `from` to the point `to`.
fn way(s: &Sketch, from: &Name, to: &Name) -> Vec3 {
    position(s, to) - position(s, from)
}

/// How far the straight line through `a` and `b` passes `p`.
fn passes(s: &Sketch, [a, b]: [&Name; 2], p: &Name) -> f64 {
    let along = way(s, a, b);
    way(s, a, p).cross(along).length() / along.length()
}

/// The cosine of the angle between the way from `from` to `to` and the curve `curve` at the point of it nearest to
/// `from`.
fn cosine_at(s: &Sketch, curve: &Name, [from, to]: [&Name; 2]) -> f64 {
    let curve = s.entity_curve(entity_id(s, curve)).expect("valid").expect("a curve");
    let (t, away) = curve.curve.project(position(s, from), curve.t0, curve.t1);
    assert!(away < SOLVED, "the line starts on the curve, not {away} off it");
    let (tangent, along) = (curve.curve.derivative(t), way(s, from, to));
    tangent.dot(along) / (tangent.length() * along.length())
}

fn freedoms(s: &Sketch) -> usize {
    s.analysis().degrees_of_freedom
}

fn has_constraint(s: &Sketch, name: &Name) -> bool {
    matches!(s.object(name), Ok(SketchObject::Constraint(_)))
}

#[test]
fn a_line_from_the_end_of_an_arc_becomes_perpendicular_to_it() {
    let (s, c) = build(&arc_with_line_to(-61.0, -1.0));
    let [center, start, end] = [0, 1, 5].map(|k| &c[k][0]);
    let (arc, drawn) = (&c[4][0], &c[6][0]);
    for [a, b] in [[drawn, arc], [arc, drawn]] {
        let (across, made) = s.edit(&[perpendicular(named(a), named(b))]).expect("perpendicular");
        assert_eq!(made[0].len(), 1, "the relation alone");
        assert!(passes(&across, [start, end], center) < SOLVED);
        assert!(cosine_at(&across, arc, [start, end]).abs() < SOLVED);
        // It leaves the arc to the side it did, away from the centre.
        assert!(way(&across, center, start).dot(way(&across, start, end)) > 0.0);
        assert_eq!(freedoms(&across), freedoms(&s) - 1);
        assert_rows_match_quotients(&across);
    }
}

#[test]
fn a_line_along_an_arc_turns_across_it_and_does_not_vanish() {
    // Drawn on from the arc along its tangent, where turning changes the distance from the centre in second order only.
    for is_held in [false, true] {
        let mut edits = arc_with_line_to(-48.0 - 16.0, 16.0 + 12.0);
        if is_held {
            edits.extend([0, 1, 3].map(|k| condition(G::Fix { point: created(k, 0) })));
        }
        let (s, c) = build(&edits);
        let [center, start, end] = [0, 1, 5].map(|k| &c[k][0]);
        let drawn = way(&s, start, end).length();
        let relation = perpendicular(named(&c[6][0]), named(&c[4][0]));
        let across = s.edit(&[relation]).expect("it turns").0;
        assert!(passes(&across, [start, end], center) < SOLVED);
        let kept = way(&across, start, end).length() / drawn;
        // From a held arc the closest solution would be no line at all, so it turns as it is.
        let least = if is_held { 1.0 - SOLVED } else { KEPT };
        assert!(kept > least, "held {is_held}: {kept}");
    }
}

#[test]
fn a_line_that_is_perpendicular_to_an_arc_stays_where_it_is() {
    let (s, c) = build(&arc_with_line_to(-48.0 - 12.0, 16.0 - 16.0));
    let across = s
        .edit(&[perpendicular(named(&c[6][0]), named(&c[4][0]))])
        .expect("perpendicular")
        .0;
    for (_, point) in s.points() {
        assert!(position(&across, &point.name).coincides(point.position, SOLVED));
    }
    // The end moves along the radius alone.
    assert_eq!(freedoms(&across), freedoms(&s) - 1);
}

#[test]
fn a_line_from_the_centre_is_perpendicular_wherever_it_lies() {
    let circle = draw(EntityGeometry::Circle(CircleEntity {
        center: created(0, 0),
        radius: 5.0,
    }));
    for [a, b] in [[0, 2], [2, 0]] {
        let edits = [
            at(1.0, 2.0),
            circle.clone(),
            at(9.0, 7.0),
            line(a, b),
            perpendicular(created(3, 0), created(1, 0)),
        ];
        let (without, _) = build(&edits[..4]);
        let (s, c) = build(&edits);
        // The relation takes nothing from the sketch and does not contradict it.
        assert_eq!(freedoms(&s), freedoms(&without));
        assert!(position(&s, &c[2][0]).coincides(Vec3::new(9.0, 7.0, 0.0), SOLVED));
        assert!(s.edit(&[]).is_ok());
    }
}

/// What a derivation yields from the curve `geometry` of the model moved by `motion`: its points, then the curve.
fn yielded(geometry: &EntityGeometry<Vec3>, motion: &Transform) -> Derived {
    let mut derived = Derived::default();
    let mut rank = 0;
    let taken = geometry.map(|&place| {
        rank += 1;
        derived.point(
            DerivedKey::ranked(Token::Projected, vec![model(1), model(2)], rank),
            motion.apply_point(place),
        )
    });
    derived.entity(DerivedKey::new(Token::Projected, vec![model(1)]), taken);
    derived
}

/// The edit that takes such a curve, the first of a batch, whose curve is then the object [`FIRST_YIELDED`] of it.
fn take(derived: Derived) -> SketchEdit {
    SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![Reference::restore(EntityKind::Edge, model(1))],
        construction: true,
        derived,
    }
}

#[test]
fn a_line_turns_to_the_centre_of_a_circle_of_the_model() {
    let circle = EntityGeometry::Circle(CircleEntity {
        center: Vec3::new(20.0, 10.0, 0.0),
        radius: 6.0,
    });
    // The line ends well off the circle, which does not give way.
    let (s, c) = build(&[
        take(yielded(&circle, &Transform::IDENTITY)),
        at(0.0, 0.0),
        at(9.0, 1.0),
        line(1, 2),
        perpendicular(created(3, 0), created(0, FIRST_YIELDED)),
    ]);
    let center = Vec3::new(20.0, 10.0, 0.0);
    let (a, b) = (position(&s, &c[1][0]), position(&s, &c[2][0]));
    assert!((center - a).cross(b - a).length() / (b - a).length() < SOLVED);
    // The model moves the circle, and the line goes along.
    let motion = Transform::from_translation(Vec3::new(-3.0, 8.0, 0.0));
    let moved = s
        .with_derived(&[yielded(&circle, &motion)], &Nowhere)
        .expect("the circle moves");
    let center = motion.apply_point(center);
    let (a, b) = (position(&moved, &c[1][0]), position(&moved, &c[2][0]));
    assert!((center - a).cross(b - a).length() / (b - a).length() < SOLVED);
}

/// An edge of the model bent about (0, 30) from the origin on, which the sketch takes as it is: its ends, then the
/// curve.
fn bent_edge() -> Derived {
    const RADIUS: f64 = 30.0;
    const ANGLE: f64 = 1.1;
    let key = |number| DerivedKey::new(Token::Projected, vec![model(number)]);
    let frame = Frame::new(Vec3::Y * RADIUS, Vec3::Z, -Vec3::Y).expect("a frame");
    let curve = Curve::Circle(Circle::new(frame, RADIUS));
    let mut derived = Derived::default();
    let ends = [(1, 0.0), (2, ANGLE)].map(|(number, t)| derived.point(key(number), curve.eval(t)));
    let geometry = EntityGeometry::FixedCurve(FixedCurveEntity {
        curve: Arc::new(curve),
        t0: 0.0,
        t1: ANGLE,
        ends: Some(ends),
        on_faces: None,
    });
    derived.entity(key(3), geometry);
    derived
}

/// The curve of [`bent_edge`] in a batch that takes it first.
fn edge() -> SketchRef {
    created(0, FIRST_YIELDED)
}

#[test]
fn a_line_is_perpendicular_to_a_curve_of_the_model_at_a_point_on_it() {
    let on = |t: f64| (30.0 * sin(t), 30.0 - 30.0 * cos(t));
    let (x, y) = on(0.6);
    let mut edits = vec![
        take(bent_edge()),
        at(x, y),
        at(x + 4.0, y - 12.0),
        line(1, 2),
        condition(G::PointOnCurve {
            point: created(1, 0),
            curve: edge(),
        }),
    ];
    let (free, _) = build(&edits);
    edits.push(perpendicular(created(3, 0), edge()));
    let (s, c) = build(&edits);
    let curve = &c[0][FIRST_YIELDED];
    assert!(cosine_at(&s, curve, [&c[1][0], &c[2][0]]).abs() < SOLVED);
    assert_eq!(freedoms(&s), freedoms(&free) - 1);
    assert_rows_match_quotients(&s);
    // Without the point on the curve there is no place it could be perpendicular at: the relation goes with it.
    let let_go = s
        .edit(&[SketchEdit::RemoveConstraint {
            constraint: named(&c[4][0]),
        }])
        .expect("the point is let go")
        .0;
    assert!(!has_constraint(&let_go, &c[5][0]));
    // And it is refused where they do not meet.
    let apart = empty().edit(&[
        take(bent_edge()),
        at(5.0, -5.0),
        at(6.0, -20.0),
        line(1, 2),
        perpendicular(created(3, 0), edge()),
    ]);
    assert!(matches!(apart, Err(SketchError::WrongEntityKind(_))), "{apart:?}");
}

/// A conic from (0, 0) to (20, 0) with the apex (6, 12), an ellipse's arc (the edits 0 to 4), then a line from its end to
/// (`x`, `y`), the edits 5 and 6.
fn conic_with_line_to(x: f64, y: f64) -> Vec<SketchEdit> {
    const RHO: f64 = 0.4;
    let (middle, apex) = (Vec3::new(10.0, 0.0, 0.0), Vec3::new(6.0, 12.0, 0.0));
    let shoulder = middle + (apex - middle) * RHO;
    vec![
        at(0.0, 0.0),
        at(20.0, 0.0),
        at(apex.x, apex.y),
        at(shoulder.x, shoulder.y),
        draw(EntityGeometry::Conic(ConicEntity {
            start: created(0, 0),
            end: created(1, 0),
            apex: created(2, 0),
            shoulder: created(3, 0),
        })),
        at(x, y),
        line(1, 5),
    ]
}

#[test]
fn a_line_is_perpendicular_to_a_conic_at_its_end() {
    let mut edits = conic_with_line_to(33.0, 4.0);
    let (free, _) = build(&edits);
    edits.push(perpendicular(created(4, 0), created(6, 0)));
    let (s, c) = build(&edits);
    assert!(cosine_at(&s, &c[4][0], [&c[1][0], &c[5][0]]).abs() < SOLVED);
    assert_eq!(freedoms(&s), freedoms(&free) - 1);
    assert_rows_match_quotients(&s);
    // Cut in two, the conic has the relation on the piece that ends there.
    let (split, made) = s
        .edit(&[SketchEdit::Split {
            entity: named(&c[4][0]),
            at: SplitPlace::Nearest(Vec3::new(9.0, 5.0, 0.0)),
        }])
        .expect("the conic is cut");
    let Ok(SketchObject::Constraint(relation)) = split.object(&c[7][0]) else {
        panic!("the relation stays");
    };
    let [first, second] = [&made[0][0], &made[0][1]].map(|piece| entity_id(&split, piece));
    let curves = split.constraint(relation).constraint.entities();
    assert!(curves.contains(&second) && !curves.contains(&first));
    // Away from its ends the conic has no direction to stand across.
    let mut apart = conic_with_line_to(33.0, 4.0);
    apart.extend([at(40.0, 0.0), at(50.0, 5.0), line(7, 8)]);
    let (s, c) = build(&apart);
    assert_eq!(
        s.edit(&[perpendicular(named(&c[9][0]), named(&c[4][0]))]).err(),
        Some(SketchError::WrongEntityKind(c[4][0].clone()))
    );
}

/// A cubic spline by the control points (0, 0), (8, 6), (16, −4) and (26, 0) (the edits 0 to 4), then a line from its
/// end to (`x`, `y`), the edits 5 and 6.
fn spline_with_line_to(x: f64, y: f64, closed: bool) -> Vec<SketchEdit> {
    vec![
        at(0.0, 0.0),
        at(8.0, 6.0),
        at(16.0, -4.0),
        at(26.0, 0.0),
        draw(EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: (0..4).map(|k| created(k, 0)).collect(),
            degree: 3,
            closed,
            knots: None,
        })),
        at(x, y),
        line(3, 5),
    ]
}

#[test]
fn a_line_is_perpendicular_to_a_spline_by_control_points_at_an_end_they_share() {
    let mut edits = spline_with_line_to(30.0, 12.0, false);
    let (free, _) = build(&edits);
    edits.push(perpendicular(created(6, 0), created(4, 0)));
    let (s, c) = build(&edits);
    let (spline, ends) = (&c[4][0], [&c[3][0], &c[5][0]]);
    assert!(cosine_at(&s, spline, ends).abs() < SOLVED);
    assert_eq!(freedoms(&s), freedoms(&free) - 1);
    assert_rows_match_quotients(&s);
    // As one through points it keeps the relation by its leg there.
    let (through, _) = s
        .edit(&[SketchEdit::ConvertSpline { entity: named(spline) }])
        .expect("the spline goes through points");
    assert!(has_constraint(&through, &c[7][0]));
    let Ok(SketchObject::Constraint(relation)) = through.object(&c[7][0]) else {
        panic!("the relation stays");
    };
    assert!(
        !through
            .constraint(relation)
            .constraint
            .entities()
            .contains(&entity_id(&through, spline))
    );
    assert!(cosine_at(&through, spline, ends).abs() < SOLVED);
    // The leg at the end of the spline is its tangent, which it is never across.
    let leg = SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(2, 0),
            end: created(3, 0),
        }),
        construction: true,
    };
    let with_leg = [&edits[..7], &[leg, perpendicular(created(7, 0), created(4, 0))]].concat();
    assert!(matches!(empty().edit(&with_leg), Err(SketchError::WrongEntityKind(_))));
    // A closed one has no end.
    let mut closed = spline_with_line_to(30.0, 12.0, true);
    closed.push(perpendicular(created(6, 0), created(4, 0)));
    assert!(matches!(empty().edit(&closed), Err(SketchError::WrongEntityKind(_))));
}

#[test]
fn the_end_of_a_spline_through_points_stands_on_an_arc() {
    let mut edits = arc_with_line_to(-61.0, -1.0);
    edits.truncate(5);
    edits.extend([
        at(-61.0, -1.0),
        at(-80.0, 4.0),
        draw(EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: vec![created(1, 0), created(5, 0), created(6, 0)],
            ends: CubicEnds::Open([None, None]),
            nodes: None,
        })),
    ]);
    let (s, c) = build(&edits);
    let (arc, spline) = (&c[4][0], &c[7][0]);
    let (across, _) = s
        .edit(&[perpendicular(named(spline), named(arc))])
        .expect("the spline takes the relation at its start");
    let of = |name: &Name| {
        let curve = across
            .entity_curve(entity_id(&across, name))
            .expect("valid")
            .expect("a curve");
        curve.curve.derivative(curve.t0).normalized().expect("a direction")
    };
    assert!(of(spline).dot(of(arc)).abs() < SOLVED);
}

#[test]
fn a_right_angle_needs_a_line_and_a_curve_with_a_direction_there() {
    let ellipse = [
        at(0.0, 0.0),
        at(10.0, 0.0),
        at(0.0, 6.0),
        draw(EntityGeometry::Ellipse(EllipseEntity {
            center: created(0, 0),
            major: created(1, 0),
            minor: created(2, 0),
        })),
        at(20.0, 5.0),
        line(1, 4),
        draw(EntityGeometry::Circle(CircleEntity {
            center: created(0, 0),
            radius: 3.0,
        })),
        draw(EntityGeometry::Circle(CircleEntity {
            center: created(4, 0),
            radius: 3.0,
        })),
    ];
    let (s, c) = build(&ellipse);
    let [ellipse, drawn, first, second] = [3, 5, 6, 7].map(|k| &c[k][0]);
    // The solver has no direction of an ellipse at a point of it, and two circles have no line.
    for (a, b, refused) in [
        (drawn, ellipse, ellipse),
        (ellipse, drawn, ellipse),
        (first, second, second),
    ] {
        assert_eq!(
            s.edit(&[perpendicular(named(a), named(b))]).err(),
            Some(SketchError::WrongEntityKind(refused.clone()))
        );
    }
}

#[test]
fn a_line_in_space_stands_across_an_arc_at_an_end_they_share() {
    let arc = [
        in_space(0.0, 0.0, 1.0),
        in_space(5.0, 0.0, 1.0),
        in_space(3.0, 4.0, 1.0),
        in_space(-3.0, 4.0, 1.0),
        draw(EntityGeometry::Arc(ArcEntity {
            center: created(0, 0),
            start: created(1, 0),
            mid: created(2, 0),
            end: created(3, 0),
        })),
        in_space(9.0, 3.0, 6.0),
        line(1, 5),
        in_space(12.0, 3.0, 6.0),
        line(5, 7),
    ];
    let spatial = Sketch::new_spatial(sketch_name(), ground());
    assert_eq!(spatial.space(), SketchSpace::Spatial);
    let (s, c) = spatial.edit(&arc).expect("an arc and two lines");
    let (arc, first, second) = (&c[4][0], &c[6][0], &c[8][0]);
    let (across, _) = s
        .edit(&[perpendicular(named(first), named(arc))])
        .expect("across the arc");
    assert!(cosine_at(&across, arc, [&c[1][0], &c[5][0]]).abs() < SOLVED);
    // One row, as for two lines: the line turns in the plane across the arc and need not run through the centre.
    assert_eq!(freedoms(&across), freedoms(&s) - 1);
    assert!(way(&across, &c[1][0], &c[5][0]).z > 1.0);
    assert_rows_match_quotients(&across);
    let apart = s.edit(&[perpendicular(named(second), named(arc))]).err();
    assert_eq!(
        apart,
        Some(SketchError::NoSharedEnd {
            a: second.clone(),
            b: arc.clone()
        })
    );
}
