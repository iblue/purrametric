//! Tests of the tangency of lines, arcs and circles at a point that only the model puts on both: the origin or a point
//! of the model that lies on a curve of the model, without a constraint that says so.

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{Circle, Curve, CurveEval, Frame};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec3, cos, sin, sqrt};

use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{FIRST_YIELDED, SketchEdit, SketchRef, SplitPlace};
use crate::entity::{ArcEntity, CircleEntity, EntityGeometry, FixedCurveEntity, LineEntity};
use crate::error::SketchError;
use crate::id::SketchObject;
use crate::sketch::Sketch;
use crate::test_support::{
    Nowhere, SOLVED, assert_rows_match_quotients, condition, created, empty, entity_id, model, named, position,
};

/// The radius of the round curves of the model.
const RADIUS: f64 = 12.0;

/// How exactly the angle of a line that touches a circle beside the point it runs through is told: the root of twice
/// what the solver leaves of the distance, over the radius.
const TOUCH_ERROR: f64 = 1e-4;

/// What a derivation yields from the curve of the model at the points `curve` gives, moved by `motion`.
fn yielded(curve: &EntityGeometry<Vec3>, motion: &Transform) -> Derived {
    let mut derived = Derived::default();
    let mut rank = 0;
    let geometry = curve.map(|&place| {
        rank += 1;
        let key = DerivedKey::ranked(Token::Projected, vec![model(1), model(2)], rank);
        derived.point(key, motion.apply_point(place))
    });
    derived.entity(DerivedKey::new(Token::Projected, vec![model(1)]), geometry);
    derived
}

/// The edit that takes the curve of the model, the first of a batch.
fn take(curve: &EntityGeometry<Vec3>) -> SketchEdit {
    SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![Reference::restore(EntityKind::Edge, model(1))],
        construction: false,
        derived: yielded(curve, &Transform::IDENTITY),
    }
}

/// The curve of the model in such a batch.
fn taken() -> SketchRef {
    created(0, FIRST_YIELDED)
}

fn origin() -> SketchRef {
    let empty = empty();
    named(&empty.point(empty.origin()).name)
}

fn at(x: f64, y: f64) -> Vec3 {
    Vec3::new(x, y, 0.0)
}

fn draw(geometry: EntityGeometry<SketchRef>) -> SketchEdit {
    SketchEdit::AddEntity {
        geometry,
        construction: false,
    }
}

fn add(position: Vec3) -> SketchEdit {
    SketchEdit::AddPoint { position }
}

fn tangent(curve_a: SketchRef, curve_b: SketchRef) -> SketchEdit {
    condition(G::Tangent { curve_a, curve_b })
}

/// A line of the model along x whose continuation the origin lies on.
fn beside_the_origin() -> EntityGeometry<Vec3> {
    EntityGeometry::Line(LineEntity {
        start: at(5.0, 0.0),
        end: at(30.0, 0.0),
    })
}

/// A circle of the model through the origin, where it runs along x.
fn through_the_origin() -> EntityGeometry<Vec3> {
    EntityGeometry::Circle(CircleEntity {
        center: at(0.0, -RADIUS),
        radius: RADIUS,
    })
}

/// An arc of the model on that circle, away from the origin.
fn arc_beside_the_origin() -> EntityGeometry<Vec3> {
    let on = |angle: f64| at(cos(angle), sin(angle)) * RADIUS + at(0.0, -RADIUS);
    EntityGeometry::Arc(ArcEntity {
        start: on(0.4),
        mid: on(0.8),
        end: on(1.2),
        center: at(0.0, -RADIUS),
    })
}

/// A line from the origin that starts well off the direction x: its far end (edit 1), the line (edit 2).
fn line_from_the_origin() -> Vec<SketchEdit> {
    vec![
        add(at(-20.0, 5.0)),
        draw(EntityGeometry::Line(LineEntity {
            start: origin(),
            end: created(1, 0),
        })),
    ]
}

/// An arc from the origin about (3, 20): the points (edits 1–3) and the arc (edit 4).
fn arc_from_the_origin() -> Vec<SketchEdit> {
    let radius = at(3.0, 20.0).length();
    vec![
        add(at(3.0, 20.0)),
        add(at(3.0 - 0.6 * radius, 20.0 - 0.8 * radius)),
        add(at(3.0 - radius, 20.0)),
        draw(EntityGeometry::Arc(ArcEntity {
            start: origin(),
            mid: created(2, 0),
            end: created(3, 0),
            center: created(1, 0),
        })),
    ]
}

/// A circle about (−4, 15) that is held on the origin: its centre, the circle (edit 2) and the relation.
fn circle_on_the_origin() -> Vec<SketchEdit> {
    vec![
        add(at(-4.0, 15.0)),
        draw(EntityGeometry::Circle(CircleEntity {
            center: created(1, 0),
            radius: at(-4.0, 15.0).length(),
        })),
        condition(G::PointOnCurve {
            point: origin(),
            curve: created(2, 0),
        }),
    ]
}

/// The direction of the curve named `name` at the point of it nearest to `place`, a unit vector.
fn direction_at(s: &Sketch, name: &Name, place: Vec3) -> Vec3 {
    let placed = s.entity(entity_id(s, name)).geometry.map(|&p| s.point(p).position);
    let direction = match &placed {
        EntityGeometry::Line(line) => line.end - line.start,
        round => Vec3::Z.cross(place - *round.center().expect("a round curve")),
    };
    direction.normalized().expect("a direction")
}

/// The sine of the angle between the two curves at the origin.
fn angle_at_the_origin(s: &Sketch, a: &Name, b: &Name) -> f64 {
    let [a, b] = [a, b].map(|name| direction_at(s, name, Vec3::ZERO));
    a.cross(b).length()
}

/// Everything drawn from the origin with the curve of the model it is made tangent to: what it is, the curve, the edits
/// and the one of them that makes the entity.
fn drawn_from_the_origin() -> Vec<(&'static str, EntityGeometry<Vec3>, Vec<SketchEdit>, usize)> {
    vec![
        ("line and circle", through_the_origin(), line_from_the_origin(), 2),
        ("line and arc", arc_beside_the_origin(), line_from_the_origin(), 2),
        ("line and line", beside_the_origin(), line_from_the_origin(), 2),
        ("arc and line", beside_the_origin(), arc_from_the_origin(), 4),
        ("arc and circle", through_the_origin(), arc_from_the_origin(), 4),
        ("circle and line", beside_the_origin(), circle_on_the_origin(), 2),
        ("circle and arc", arc_beside_the_origin(), circle_on_the_origin(), 2),
    ]
}

/// The batch that takes `curve` and draws `edits`, whose entity edit `made` makes, tangent to it.
fn related(curve: &EntityGeometry<Vec3>, edits: &[SketchEdit], made: usize) -> Vec<SketchEdit> {
    let mut batch = vec![take(curve)];
    batch.extend_from_slice(edits);
    batch.push(tangent(created(made, 0), taken()));
    batch
}

/// The solved sketch of a batch, with the names of what each edit made.
fn solved(batch: &[SketchEdit], case: &str) -> (Sketch, Vec<Vec<Name>>) {
    empty().edit(batch).unwrap_or_else(|e| panic!("{case}: {e:?}"))
}

#[test]
fn curves_that_the_model_lets_meet_in_a_point_are_tangent_there() {
    for (case, curve, edits, made) in drawn_from_the_origin() {
        let batch = related(&curve, &edits, made);
        let (free, _) = solved(&batch[..batch.len() - 1], case);
        let (s, c) = solved(&batch, case);
        let angle = angle_at_the_origin(&s, &c[made][0], &c[0][FIRST_YIELDED]);
        assert!(angle < SOLVED, "{case}: {angle:e}");
        let freedoms = [&free, &s].map(|s| s.analysis().degrees_of_freedom);
        assert_eq!(freedoms[0], freedoms[1] + 1, "{case}: the tangency takes one freedom");
        assert_rows_match_quotients(&s);
        // Whichever of the two is named first.
        let mut turned = batch.clone();
        turned.pop();
        turned.push(tangent(taken(), created(made, 0)));
        let (s, c) = solved(&turned, case);
        let angle = angle_at_the_origin(&s, &c[made][0], &c[0][FIRST_YIELDED]);
        assert!(angle < SOLVED, "{case}, turned: {angle:e}");
    }
}

#[test]
fn a_line_between_two_points_of_the_model_is_as_fixed_as_one_of_the_model() {
    // The ends of the line of the model are the third and the second object the first edit made; the line drawn on them
    // is edit 5.
    let mut batch = vec![take(&beside_the_origin())];
    batch.extend(arc_from_the_origin());
    batch.push(draw(EntityGeometry::Line(LineEntity {
        start: created(0, FIRST_YIELDED + 2),
        end: created(0, FIRST_YIELDED + 1),
    })));
    batch.push(tangent(created(4, 0), created(5, 0)));
    let (s, c) = solved(&batch, "a line between points of the model");
    let angle = angle_at_the_origin(&s, &c[4][0], &c[5][0]);
    assert!(angle < SOLVED, "{angle:e}");
}

#[test]
fn a_tangency_that_the_model_moves_off_the_point_stays_and_moves_the_sketch_no_farther_than_it_asks() {
    // The line runs from the origin to a far end of about 20; the circle goes down by a way that leaves the origin on
    // it, beside it within the resolution, or outside.
    let batch = related(&through_the_origin(), &line_from_the_origin(), 2);
    let (s, c) = solved(&batch, "as drawn");
    let [far, line, relation] = [&c[1][0], &c[2][0], &c[3][0]];
    let moved_by = |s: &Sketch, way: f64| {
        let motion = Transform::from_translation(at(0.0, -way));
        s.with_derived(&[yielded(&through_the_origin(), &motion)], &Nowhere)
    };
    let length = position(&s, far).length();
    for share in [-0.9, 0.2, 0.9, 1.1, 3.0, 100.0, 100_000.0] {
        let way = share * LINEAR_RESOLUTION;
        let after = moved_by(&s, way).unwrap_or_else(|e| panic!("moved by {way:e}: {e:?}"));
        assert!(after.object(relation).is_ok(), "moved by {way:e}: the tangency stays");
        // The centre lies at RADIUS + way from the origin, and the line touches the circle: the sine of its angle with
        // the direction x is √(1 − (r / (r + way))²), which is 0 at the point and the first order of √(2 · way / r).
        let is_beside = share > 1.0;
        let cosine = if is_beside { RADIUS / (RADIUS + way) } else { 1.0 };
        let expected = sqrt(1.0 - cosine * cosine);
        let sine = direction_at(&after, line, Vec3::ZERO).cross(Vec3::X).length();
        // Beside the point a residual within the solver's leaves the root of it.
        let tolerance = if is_beside { TOUCH_ERROR } else { SOLVED };
        assert!(
            (sine - expected).abs() < tolerance,
            "moved by {way:e}: {sine:e}, not {expected:e}"
        );
        let went = position(&after, far).dist(position(&s, far));
        assert!(
            went < 1.5 * length * expected + way.abs(),
            "moved by {way:e}: the far end by {went:e}"
        );
        // Back on the point it is told there again.
        let back = moved_by(&after, 0.0).unwrap_or_else(|e| panic!("back by {way:e}: {e:?}"));
        let sine = direction_at(&back, line, Vec3::ZERO).cross(Vec3::X).length();
        assert!(sine < SOLVED, "back by {way:e}: {sine:e}");
    }
}

/// A line that runs from a far end (edit 1) to the origin (edit 2), tangent (edit 3) to the circle of the model there,
/// and a line across it at x = −8 (edits 4–6).
fn line_to_the_origin_with_a_cutter() -> (Sketch, Vec<Vec<Name>>) {
    let line = |start, end| draw(EntityGeometry::Line(LineEntity { start, end }));
    let batch = [
        take(&through_the_origin()),
        add(at(-20.0, 5.0)),
        line(created(1, 0), origin()),
        tangent(created(2, 0), taken()),
        add(at(-8.0, -30.0)),
        add(at(-8.0, 30.0)),
        line(created(4, 0), created(5, 0)),
    ];
    solved(&batch, "with a cutter")
}

/// The curves of the tangency named `relation`.
fn tangent_curves(s: &Sketch, relation: &Name) -> [Name; 2] {
    let Ok(SketchObject::Constraint(id)) = s.object(relation) else {
        panic!("the tangency stays")
    };
    let Constraint::Geometric(G::Tangent { curve_a, curve_b }) = s.constraint(id).constraint else {
        panic!("a tangency")
    };
    [curve_a, curve_b].map(|curve| s.entity(curve).name.clone())
}

#[test]
fn a_split_hands_the_tangency_to_the_piece_at_the_point_of_the_model() {
    let (s, c) = line_to_the_origin_with_a_cutter();
    let (split, pieces) = s
        .split(&c[2][0], SplitPlace::Nearest(at(-10.0, 0.0)))
        .expect("the line is split");
    let circle = c[0][FIRST_YIELDED].clone();
    assert_eq!(tangent_curves(&split, &c[3][0]), [pieces[1].clone(), circle.clone()]);
    assert!(angle_at_the_origin(&split, &pieces[1], &circle) < SOLVED);
    // The place where it was cut, along the line.
    let freedoms = [&s, &split].map(|s| s.analysis().degrees_of_freedom);
    assert_eq!(freedoms[1], freedoms[0] + 1);
}

#[test]
fn a_trim_at_the_point_of_the_model_leaves_the_tangency_to_what_is_left_of_the_line() {
    let (s, c) = line_to_the_origin_with_a_cutter();
    let trim = SketchEdit::Trim {
        entity: named(&c[2][0]),
        pick: at(-3.0, 0.0),
    };
    let (trimmed, made) = s.edit(&[trim]).expect("the end is trimmed off");
    let (piece, circle) = (made[0][0].clone(), c[0][FIRST_YIELDED].clone());
    assert_eq!(tangent_curves(&trimmed, &c[3][0]), [piece.clone(), circle.clone()]);
    // The origin still holds the straight line, so the tangency is told there.
    assert!(angle_at_the_origin(&trimmed, &piece, &circle) < SOLVED);
    let freedoms = [&s, &trimmed].map(|s| s.analysis().degrees_of_freedom);
    assert_eq!(freedoms[0], freedoms[1]);
}

#[test]
fn a_curve_leaves_a_turning_curve_of_the_model_at_such_a_point_to_the_side_it_did() {
    let perpendicular = |curve_a, curve_b| {
        condition(G::Perpendicular {
            line_a: curve_a,
            line_b: curve_b,
        })
    };
    let standing = [
        add(at(2.0, 15.0)),
        draw(EntityGeometry::Line(LineEntity {
            start: origin(),
            end: created(1, 0),
        })),
    ];
    let mut cases: Vec<_> = drawn_from_the_origin()
        .into_iter()
        .map(|(case, curve, edits, made)| (case, related(&curve, &edits, made), curve, made))
        .collect();
    let mut batch = vec![take(&beside_the_origin())];
    batch.extend(standing);
    batch.push(perpendicular(created(2, 0), taken()));
    cases.push(("line across a line", batch, beside_the_origin(), 2));
    for (case, batch, curve, made) in cases {
        let (s, c) = solved(&batch, case);
        // A circle has no end at the origin and leaves it to both sides.
        if case.starts_with("circle") {
            continue;
        }
        // All of them are drawn from the origin.
        let leaving = |s: &Sketch| {
            let curve = s
                .entity_curve(entity_id(s, &c[made][0]))
                .expect("valid")
                .expect("a curve");
            curve.curve.derivative(curve.t0).normalized().expect("a direction")
        };
        // Turned about the origin, and moved along itself before: the origin lies at another place of the curve then,
        // which changes nothing for what hangs there.
        let along = match &curve {
            EntityGeometry::Line(_) => Transform::from_translation(at(-60.0, 0.0)),
            _ => Transform::from_translation(at(0.0, RADIUS))
                .then(&Transform::from_rotation(Vec3::Z, 2.0))
                .then(&Transform::from_translation(at(0.0, -RADIUS))),
        };
        let far = |s: &Sketch| position(s, &c[1][0]);
        for turn in (0..24).map(|k| f64::from(k) * 15.0) {
            let motion = Transform::from_rotation(Vec3::Z, turn.to_radians());
            let [turned, moved] = [motion, along.then(&motion)].map(|motion| {
                s.with_derived(&[yielded(&curve, &motion)], &Nowhere)
                    .unwrap_or_else(|e| panic!("{case}, turned by {turn}: {e:?}"))
            });
            let (now, expected) = (leaving(&turned), motion.apply_vector(leaving(&s)));
            assert!(
                now.dist(expected) < SOLVED,
                "{case}, turned by {turn}: {now:?}, not {expected:?}"
            );
            let beside = far(&moved).dist(far(&turned));
            assert!(
                beside < SOLVED,
                "{case}, moved along and turned by {turn}: {beside:e} beside"
            );
        }
    }
}

#[test]
fn a_fixed_curve_that_passes_the_origin_is_tangent_to_nothing_there() {
    // Taken as it is, on the same circle: there is no tangency with it without a point the sketch puts on both.
    let frame = Frame::new(at(0.0, -RADIUS), Vec3::Z, Vec3::X).expect("a frame");
    let curve = EntityGeometry::FixedCurve(FixedCurveEntity {
        curve: Arc::new(Curve::Circle(Circle::new(frame, RADIUS))),
        t0: 0.0,
        t1: TAU,
        ends: None,
        on_faces: None,
    });
    let batch = related(&curve, &line_from_the_origin(), 2);
    let refused = empty().edit(&batch).err();
    assert!(
        matches!(refused, Some(SketchError::WrongEntityKind(_))),
        "a tangency without a point on both: {refused:?}"
    );
}
