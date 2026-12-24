//! Tests of what becomes of an end that Trim takes off: where it holds the carrier of the piece that is left (held
//! where it is, or by more than one equation) it stays on it, so that the piece keeps the freedom the entity had; what
//! says all of the carrier passes to the new end; an end that only another entity ends on is let go; everything else
//! goes.

use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{CONSTRAINT_RESOLUTION, Vec3, sqrt};

use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{EllipticalArcEntity, EntityGeometry, LineEntity};
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;
use crate::test_support::{arc, circle, constrain, empty, entity, fix, line, point, spline_edits, with_model};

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

/// What becomes of the end that is trimmed off.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Fate {
    /// It goes with its relations.
    Goes,
    /// It goes, and its relation is on the new end of the piece.
    Passes,
    /// It stays on the carrier of the piece with its relations.
    Holds,
    /// It stays for another entity, off the carrier.
    LetGo,
}

/// Checks the fate of the end `end`, which had `relations` relations, of a line that was trimmed to the line `piece`,
/// and that the piece has the freedom the line had.
fn check_fate(
    case: &str,
    fate: Fate,
    end: SketchPointId,
    relations: usize,
    (before, after, piece): &(Sketch, Sketch, Name),
) {
    let id = after.entity_id(piece).expect("the piece");
    let on_carrier = |c: &Constraint<SketchPointId, EntityId>| matches!(c, Constraint::Geometric(G::PointOnCurve { point, curve }) if *point == end && *curve == id);
    let count = |p: SketchPointId| after.constraints_on_point(p).len();
    let new_end = after.entity(id).geometry.line().end;
    // The new end is on the cutter, and on nothing else unless a relation passed to it.
    let on_new_end = usize::from(fate == Fate::Passes) * relations + 1;
    assert_eq!(count(new_end), on_new_end, "{case}: the relations of the new end");
    let stays = matches!(fate, Fate::Holds | Fate::LetGo);
    assert_eq!(after.has_point(end), stays, "{case}: whether the end stays");
    if stays {
        let held = usize::from(fate == Fate::Holds);
        assert_eq!(count(end), relations + held, "{case}: the relations of the end");
        let on = after.constraints().filter(|(_, c)| on_carrier(&c.constraint)).count();
        assert_eq!(on, held, "{case}: whether the end is on the carrier");
    }
    if fate != Fate::LetGo {
        // Where the relation says nothing of the place along the line, the end slid along it; the new one is on the
        // cutter.
        let slid = usize::from(fate == Fate::Passes);
        let freedom = |s: &Sketch| s.analysis().degrees_of_freedom;
        assert_eq!(freedom(after) + slid, freedom(before), "{case}: the freedom");
    }
}

/// A line from (x0, y0) to (x1, y1), held at both ends: what a point is put on.
fn straight(s: &mut Sketch, (x0, y0): (f64, f64), (x1, y1): (f64, f64)) -> EntityId {
    let (a, b) = (point(s, x0, y0), point(s, x1, y1));
    fix(s, a);
    fix(s, b);
    line(s, a, b)
}

/// The relation that puts `point` on `curve`.
fn on(point: SketchPointId, curve: EntityId) -> Constraint<SketchPointId, EntityId> {
    Constraint::Geometric(G::PointOnCurve { point, curve })
}

/// What a case puts on the end of a line from `far` to `end`, in a sketch that has nothing else yet: the relations of
/// the end.
type OnEnd = fn(s: &mut Sketch, far: SketchPointId, end: SketchPointId) -> usize;

#[test]
fn an_end_cut_off_a_slanted_line_stays_only_where_it_holds_the_line() {
    let cases: [(&str, Fate, OnEnd); 9] = [
        ("on a line", Fate::Goes, |s, _, end| {
            let across = straight(s, (0.0, -10.0), (0.0, 10.0));
            constrain(s, on(end, across));
            1
        }),
        ("on a circle", Fate::Goes, |s, _, end| {
            let center = point(s, -5.0, 0.0);
            let round = circle(s, center, 5.0);
            constrain(s, on(end, round));
            1
        }),
        ("on two curves", Fate::Holds, |s, _, end| {
            let across = straight(s, (0.0, -10.0), (0.0, 10.0));
            let other = straight(s, (-8.0, 8.0), (8.0, -8.0));
            constrain(s, on(end, across));
            constrain(s, on(end, other));
            2
        }),
        ("with its length", Fate::Goes, |s, far, end| {
            let value = sqrt(1000.0);
            constrain(s, Constraint::Value(V::PointPointDistance { a: far, b: end, value }));
            1
        }),
        (
            "with its length, at the height of a point",
            Fate::Holds,
            |s, far, end| {
                let beside = point(s, -10.0, 0.0);
                let value = sqrt(1000.0);
                constrain(s, Constraint::Value(V::PointPointDistance { a: far, b: end, value }));
                constrain(s, Constraint::Geometric(G::HorizontalPoints { a: beside, b: end }));
                2
            },
        ),
        ("horizontal with another point", Fate::Goes, |s, _, end| {
            let beside = point(s, -10.0, 0.0);
            constrain(s, Constraint::Geometric(G::HorizontalPoints { a: beside, b: end }));
            1
        }),
        ("the middle of another line", Fate::Holds, |s, _, end| {
            let (a, b) = (point(s, -4.0, 6.0), point(s, 4.0, -6.0));
            let curve = line(s, a, b);
            constrain(s, Constraint::Geometric(G::Midpoint { point: end, curve }));
            1
        }),
        ("an end of another line", Fate::LetGo, |s, _, end| {
            let below = point(s, 0.0, -10.0);
            line(s, end, below);
            0
        }),
        ("an end of another line, on a circle", Fate::LetGo, |s, _, end| {
            let below = point(s, 0.0, -10.0);
            line(s, end, below);
            let center = point(s, -5.0, 0.0);
            let round = circle(s, center, 5.0);
            constrain(s, on(end, round));
            1
        }),
    ];
    for (case, fate, put) in cases {
        let mut s = empty();
        let (far, end) = (point(&mut s, 30.0, 10.0), point(&mut s, 0.0, 0.0));
        let relations = put(&mut s, far, end);
        let of = line(&mut s, far, end);
        cutter(&mut s, 12.0);
        check_fate(case, fate, end, relations, &trimmed(&s, of, Vec3::new(3.0, 1.0, 0.0)));
    }
}

#[test]
fn what_holds_all_of_a_line_passes_to_its_new_end() {
    let cases: [(&str, Fate, OnEnd); 5] = [
        ("its height", Fate::Passes, |s, _, end| {
            let (a, value) = (s.origin(), 20.0);
            constrain(s, Constraint::Value(V::VerticalDistance { a, b: end, value }));
            1
        }),
        ("the height of another point", Fate::Passes, |s, _, end| {
            let beside = point(s, -10.0, 20.0);
            constrain(s, Constraint::Geometric(G::HorizontalPoints { a: end, b: beside }));
            1
        }),
        ("a line along it", Fate::Passes, |s, _, end| {
            let along = straight(s, (-50.0, 20.0), (50.0, 20.0));
            constrain(s, on(end, along));
            1
        }),
        ("a distance from a line beside it", Fate::Passes, |s, _, end| {
            let line = straight(s, (-50.0, 35.0), (50.0, 35.0));
            let value = 15.0;
            constrain(
                s,
                Constraint::Value(V::PointLineDistance {
                    point: end,
                    line,
                    value,
                }),
            );
            1
        }),
        ("its height, which another line ends at", Fate::Holds, |s, _, end| {
            let (a, value) = (s.origin(), 20.0);
            constrain(s, Constraint::Value(V::VerticalDistance { a, b: end, value }));
            let below = point(s, 5.0, 3.0);
            line(s, end, below);
            1
        }),
    ];
    for (case, fate, put) in cases {
        let mut s = empty();
        let (far, end) = (point(&mut s, 30.0, 20.0), point(&mut s, 5.0, 20.0));
        let relations = put(&mut s, far, end);
        let of = line(&mut s, far, end);
        constrain(&mut s, Constraint::Geometric(G::HorizontalLine { line: of }));
        cutter(&mut s, 12.0);
        check_fate(case, fate, end, relations, &trimmed(&s, of, Vec3::new(7.0, 20.0, 0.0)));
    }
}

#[test]
fn of_two_dimensions_of_an_end_the_height_of_the_line_passes_and_the_width_goes() {
    let mut s = empty();
    let (far, end) = (point(&mut s, 30.0, 20.0), point(&mut s, 5.0, 20.0));
    let of = line(&mut s, far, end);
    constrain(&mut s, Constraint::Geometric(G::HorizontalLine { line: of }));
    let a = s.origin();
    constrain(
        &mut s,
        Constraint::Value(V::HorizontalDistance { a, b: end, value: 5.0 }),
    );
    let height = constrain(
        &mut s,
        Constraint::Value(V::VerticalDistance { a, b: end, value: 20.0 }),
    );
    cutter(&mut s, 12.0);
    let (before, after, piece) = trimmed(&s, of, Vec3::new(7.0, 20.0, 0.0));
    assert!(!after.has_point(end));
    let new_end = after
        .entity(after.entity_id(&piece).expect("the piece"))
        .geometry
        .line()
        .end;
    let dimensions: Vec<_> = after
        .constraints()
        .filter(|(_, c)| matches!(c.constraint, Constraint::Value(_)))
        .map(|(id, c)| (id, c.constraint.clone()))
        .collect();
    let (b, value) = (new_end, 20.0);
    assert_eq!(
        dimensions,
        [(height, Constraint::Value(V::VerticalDistance { a, b, value }))]
    );
    // The piece is held as high as the line was, and only its far end moves along it.
    assert_eq!(
        after.analysis().degrees_of_freedom,
        before.analysis().degrees_of_freedom
    );
}

#[test]
fn an_end_cut_off_an_edge_of_the_model_goes_and_the_edge_stays() {
    let (mut s, taken) = with_model(&[(1, Vec3::new(0.0, -10.0, 0.0), Vec3::new(0.0, 10.0, 0.0))]);
    let (far, end) = (point(&mut s, 30.0, 10.0), point(&mut s, 0.0, 0.0));
    constrain(&mut s, on(end, taken[0]));
    let of = line(&mut s, far, end);
    cutter(&mut s, 12.0);
    let result = trimmed(&s, of, Vec3::new(3.0, 1.0, 0.0));
    check_fate("on an edge of the model", Fate::Goes, end, 1, &result);
    assert_eq!(result.1.entity(taken[0]), s.entity(taken[0]));
}

#[test]
fn the_middle_of_a_cut_arc_and_the_fit_points_of_a_cut_spline_go_by_the_same_rule() {
    // An arc about (0, 0) from (20, 0) over the top to (−20, 0), its middle on a line that crosses it or on two.
    for (second, stays) in [(false, false), (true, true)] {
        let mut s = empty();
        let points = [(0.0, 0.0), (20.0, 0.0), (0.0, 20.0), (-20.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
        let [center, start, mid, end] = points;
        let of = arc(&mut s, center, start, mid, end);
        let across = straight(&mut s, (0.0, 15.0), (0.0, 25.0));
        constrain(&mut s, on(mid, across));
        if second {
            let slanted = straight(&mut s, (-5.0, 15.0), (5.0, 25.0));
            constrain(&mut s, on(mid, slanted));
        }
        cutter(&mut s, 10.0);
        // What is left runs from x = 10 to the first of the lines through its middle, without the middle.
        let (_, after, _) = trimmed(&s, of, Vec3::new(19.0, 6.0, 0.0));
        assert_eq!(after.has_point(mid), stays, "on a second line: {second}");
    }
    // A spline whose last fit point has two dimensions: nothing holds the spline through it.
    let (s, names) = empty()
        .edit(&spline_edits(
            0,
            &[(0.0, 0.0), (10.0, 5.0), (20.0, 0.0), (30.0, 8.0)],
            pm_geometry::CubicEnds::Open([None, None]),
        ))
        .expect("the spline");
    let mut s = s;
    let end = s.point_id(&names[3][0]).expect("the last fit point");
    let a = s.origin();
    constrain(
        &mut s,
        Constraint::Value(V::HorizontalDistance { a, b: end, value: 30.0 }),
    );
    constrain(&mut s, Constraint::Value(V::VerticalDistance { a, b: end, value: 8.0 }));
    cutter(&mut s, 25.0);
    let spline = s
        .entities()
        .find(|(_, e)| matches!(e.geometry, EntityGeometry::InterpolatingSpline(_)))
        .map(|(id, _)| id)
        .expect("the spline");
    let (before, after, _) = trimmed(&s, spline, Vec3::new(29.0, 7.0, 0.0));
    assert!(before.has_point(end) && !after.has_point(end));
    assert!(
        after
            .constraints()
            .all(|(_, c)| !matches!(c.constraint, Constraint::Value(_)))
    );
}
