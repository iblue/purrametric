//! Tests of what becomes of an end that Trim takes off: held by a constraint, the origin or the model it stays on the
//! carrier of the piece that is left, so that the piece keeps the freedom the entity had; an end that only another
//! entity ends on is let go.

use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{CONSTRAINT_RESOLUTION, Vec3, sqrt};

use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{EllipticalArcEntity, EntityGeometry, LineEntity};
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;
use crate::test_support::{arc, constrain, empty, entity, line, point};

/// What holds the end that is trimmed off.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Held {
    /// Two dimensions from the origin.
    Dimensions,
    /// A relation: the point stays where it is.
    Relation,
    /// It is the origin.
    Origin,
    /// It is a point of the model.
    Model,
    /// Only another line ends on it.
    Entity,
}

const ALL: [Held; 5] = [
    Held::Dimensions,
    Held::Relation,
    Held::Origin,
    Held::Model,
    Held::Entity,
];

/// A point at the origin of the sketch, held as `how` says.
fn end_held(s: &mut Sketch, how: Held) -> SketchPointId {
    match how {
        Held::Origin => s.origin(),
        Held::Model => {
            // A vertex of the model projected into the sketch, beside the origin, which is a point as well.
            let vertex = Name::created(
                Name::numbered(None, Token::Extrude, 1),
                Token::StartEdge,
                vec![Name::numbered(None, Token::Sketch, 9)],
            );
            let mut derived = Derived::default();
            derived.point(DerivedKey::new(Token::Projected, vec![vertex.clone()]), Vec3::ZERO);
            let (derived_sketch, names) = s
                .edit(&[SketchEdit::AddDerivation {
                    kind: DerivationKind::Convert,
                    sources: vec![Reference::restore(EntityKind::Vertex, vertex)],
                    construction: true,
                    derived,
                }])
                .expect("the vertex is taken in");
            *s = derived_sketch;
            s.point_id(&names[0][1]).expect("the point of the vertex")
        }
        Held::Dimensions | Held::Relation | Held::Entity => {
            let end = point(s, 0.0, 0.0);
            match how {
                Held::Dimensions => {
                    let from = point(s, -20.0, -30.0);
                    fix(s, from);
                    for value in [
                        V::HorizontalDistance {
                            a: from,
                            b: end,
                            value: 20.0,
                        },
                        V::VerticalDistance {
                            a: from,
                            b: end,
                            value: 30.0,
                        },
                    ] {
                        constrain(s, Constraint::Value(value));
                    }
                }
                Held::Relation => fix(s, end),
                Held::Entity => {
                    let far = point(s, 0.0, -10.0);
                    line(s, end, far);
                }
                Held::Origin | Held::Model => unreachable!("made above"),
            }
            end
        }
    }
}

/// Holds the point where it is.
fn fix(s: &mut Sketch, p: SketchPointId) {
    constrain(s, Constraint::Geometric(G::Fix { point: p }));
}

/// A line x = `x` from y = −40 to 40, held at both ends: what cuts.
fn cutter(s: &mut Sketch, x: f64) {
    let ends = [point(s, x, -40.0), point(s, x, 40.0)];
    for p in ends {
        fix(s, p);
    }
    line(s, ends[0], ends[1]);
}

/// Solves the sketch as built, trims the entity `of` at `pick` and returns the sketch before and after, with the name
/// of the piece that is left.
fn trimmed(s: &Sketch, of: EntityId, pick: Vec3) -> (Sketch, Sketch, Name) {
    let (before, _) = s.edit(&[]).expect("the sketch solves");
    let name = before.entity(of).name.clone();
    let (after, created) = before
        .edit(&[SketchEdit::Trim {
            entity: SketchRef::Name(name),
            pick,
        }])
        .expect("the end is trimmed off");
    let piece = created[0][0].clone();
    (before, after, piece)
}

/// Checks what becomes of the end `end` of an entity that was trimmed off it, and of the freedom of the sketch.
fn check(how: Held, before: &Sketch, after: &Sketch, piece: &Name, end: SketchPointId) {
    let id = after.entity_id(piece).expect("the piece");
    assert!(after.has_point(end), "{how:?}: the end stays, something uses it");
    let on = after.constraints().any(|(_, c)| {
        matches!(c.constraint, Constraint::Geometric(G::PointOnCurve { point, curve }) if point == end && curve == id)
    });
    let (freedom, then) = (
        before.analysis().degrees_of_freedom,
        after.analysis().degrees_of_freedom,
    );
    if how == Held::Entity {
        assert!(!on, "an end that only an entity ends on is let go");
    } else {
        assert!(on, "{how:?}: the end stays on the carrier of the piece");
        assert_eq!(then, freedom, "{how:?}: the piece has the freedom the entity had");
    }
}

/// How far the point lies from the carrier of the piece: the straight line of a line, the circle of an arc.
fn off_carrier(s: &Sketch, piece: &Name, end: SketchPointId) -> f64 {
    let at = |p: SketchPointId| s.point(p).position;
    match &s.entity(s.entity_id(piece).expect("the piece")).geometry {
        EntityGeometry::Line(l) => {
            let d = at(l.end) - at(l.start);
            (at(end) - at(l.start)).cross(d).length() / d.length()
        }
        EntityGeometry::Arc(a) => (at(end).dist(at(a.center)) - at(a.start).dist(at(a.center))).abs(),
        other => panic!("a line or an arc, got {other:?}"),
    }
}

#[test]
fn a_line_trimmed_off_a_held_end_stays_on_the_line_through_it() {
    for how in ALL {
        let mut s = empty();
        let end = end_held(&mut s, how);
        let far = point(&mut s, 30.0, 10.0);
        let of = entity(&mut s, EntityGeometry::Line(LineEntity { start: far, end }));
        cutter(&mut s, 12.0);
        let (before, after, piece) = trimmed(&s, of, Vec3::new(3.0, 1.0, 0.0));
        check(how, &before, &after, &piece, end);
        if how != Held::Entity {
            // The far end turned about the end that is off: the piece still points at it.
            let name = after.point(far).name.clone();
            let dragged = after.drag(&name, Vec3::new(28.0, -9.0, 0.0)).expect("drags");
            assert!(off_carrier(&dragged, &piece, end) < CONSTRAINT_RESOLUTION, "{how:?}");
        }
    }
}

#[test]
fn an_arc_trimmed_off_a_held_end_keeps_its_circle_through_it() {
    for how in ALL {
        // About (20, 0) with the radius 20, from the top over the left to the held end at (0, 0) and on to nothing.
        let mut s = empty();
        let end = end_held(&mut s, how);
        let half = 20.0 * sqrt(0.5);
        let (center, start, mid) = (
            point(&mut s, 20.0, 0.0),
            point(&mut s, 20.0, 20.0),
            point(&mut s, 20.0 - half, half),
        );
        let of = arc(&mut s, center, start, mid, end);
        cutter(&mut s, 5.0);
        let (before, after, piece) = trimmed(&s, of, Vec3::new(0.5, 4.0, 0.0));
        check(how, &before, &after, &piece, end);
        if how != Held::Entity {
            let name = after.point(center).name.clone();
            let dragged = after.drag(&name, Vec3::new(24.0, 3.0, 0.0)).expect("drags");
            assert!(off_carrier(&dragged, &piece, end) < CONSTRAINT_RESOLUTION, "{how:?}");
        }
    }
}

#[test]
fn an_arc_of_an_ellipse_trimmed_off_a_held_end_keeps_its_ellipse_through_it() {
    for how in ALL {
        // About (20, 0) with the semi-axes 20 along x and 10 along y, from the top to the held end at (0, 0).
        let mut s = empty();
        let end = end_held(&mut s, how);
        let mid = point(&mut s, 20.0 - 20.0 * sqrt(0.5), 10.0 * sqrt(0.5));
        let geometry = EllipticalArcEntity {
            center: point(&mut s, 20.0, 0.0),
            major: point(&mut s, 40.0, 0.0),
            minor: point(&mut s, 20.0, 10.0),
            start: point(&mut s, 20.0, 10.0),
            mid,
            end,
        };
        let of = entity(&mut s, EntityGeometry::EllipticalArc(geometry));
        cutter(&mut s, 5.0);
        let (before, after, piece) = trimmed(&s, of, Vec3::new(0.5, 2.0, 0.0));
        check(how, &before, &after, &piece, end);
    }
}

#[test]
fn the_ends_of_a_line_trimmed_in_its_middle_get_no_relation() {
    let mut s = empty();
    let (a, b) = (point(&mut s, -30.0, 2.0), point(&mut s, 30.0, 2.0));
    for p in [a, b] {
        fix(&mut s, p);
    }
    let of = line(&mut s, a, b);
    cutter(&mut s, -10.0);
    cutter(&mut s, 10.0);
    let (_, after, _) = trimmed(&s, of, Vec3::new(0.0, 2.0, 0.0));
    let held = |p: SketchPointId| {
        after
            .constraints()
            .any(|(_, c)| matches!(c.constraint, Constraint::Geometric(G::PointOnCurve { point, .. }) if point == p))
    };
    assert!(!held(a) && !held(b), "both ends still end a piece");
    // Each end cut stays on its cutter, and nothing else is held on a curve.
    let on_curves = after
        .constraints()
        .filter(|(_, c)| c.constraint.held_on_curve().is_some());
    assert_eq!(on_curves.count(), 2);
}
