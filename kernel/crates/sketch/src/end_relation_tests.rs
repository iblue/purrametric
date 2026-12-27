//! Tests of the relations of direction at the ends of a spline through points: tangent and perpendicular by the leg of
//! the end that lies on the other curve, what the edit makes to hold them, and what it refuses.

use std::sync::Arc;

use pm_geometric_algorithms::prelude::GeometricAlgorithmsCurve;
use pm_geometry::{Continuity, CubicEnds, Curve, CurveEval, NurbsCurve};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, sqrt};

use crate::bridge::{BridgeContact, BridgeEnd};
use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{
    ArcEntity, CircleEntity, ControlPointSplineEntity, EllipseEntity, EntityGeometry, FixedCurveEntity,
    InterpolatingSplineEntity, LineEntity,
};
use crate::error::SketchError;
use crate::id::SketchObject;
use crate::pattern::{PatternAxis, PatternSpec};
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{
    Mantle, SOLVED, build, circle_edits, condition, created, entity_id, ground, line_edits, named, position,
    sketch_name, spline_edits,
};

/// Natural ends of an open spline.
const NATURAL: CubicEnds<SketchRef> = CubicEnds::Open([None, None]);

/// How far two unit directions may be from parallel or perpendicular after a solve: the constraint target over the
/// shortest leg of these tests, about a millimetre, with room for the rounding of the curves.
const ALIGNED: f64 = 1e-7;

/// The fit points of the spline of [`with_spline`].
const FIT: [(f64, f64); 4] = [(0.0, 0.0), (4.0, 3.0), (9.0, 1.0), (12.0, 5.0)];

/// The first and the last fit point of the spline of [`with_spline`].
const START: SketchRef = SketchRef::Created { edit: 0, index: 0 };
const END: SketchRef = SketchRef::Created { edit: 3, index: 0 };

/// An open spline with natural ends through [`FIT`] (its points the edits 0 to 3, the spline 4), then `more`, whose
/// edits count from 5.
fn with_spline(more: Vec<SketchEdit>) -> (Sketch, Vec<Vec<Name>>) {
    let mut edits = spline_edits(0, &FIT, NATURAL);
    edits.extend(more);
    build(&edits)
}

/// A line from the point `start` to a new point at (x, y): the point (edit `first`), then the line.
fn line_from(first: usize, start: SketchRef, x: f64, y: f64) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start,
                end: created(first, 0),
            }),
            construction: false,
        },
    ]
}

fn tangent(curve_a: SketchRef, curve_b: SketchRef) -> SketchEdit {
    condition(G::Tangent { curve_a, curve_b })
}

fn perpendicular(line_a: SketchRef, line_b: SketchRef) -> SketchEdit {
    condition(G::Perpendicular {
        curve_a: line_a,
        curve_b: line_b,
    })
}

/// The unit tangent of the curve of the entity `name` at the start (`at_end` false) or the end of its range.
fn tangent_at(s: &Sketch, name: &Name, at_end: bool) -> Vec3 {
    let curve = s.entity_curve(entity_id(s, name)).expect("valid").expect("a curve");
    let d = curve.curve.derivative(if at_end { curve.t1 } else { curve.t0 });
    d * (1.0 / d.length())
}

/// The unit direction from the point `from` to the point `to`.
fn direction(s: &Sketch, from: &Name, to: &Name) -> Vec3 {
    let d = position(s, to) - position(s, from);
    d * (1.0 / d.length())
}

/// The constraint named `name` on the names of its points and entities.
fn constraint_of(s: &Sketch, name: &Name) -> Constraint<Name, Name> {
    let Ok(SketchObject::Constraint(id)) = s.object(name) else {
        panic!("{} is a constraint", name.to_text());
    };
    s.constraint(id)
        .constraint
        .map(|&p| s.point(p).name.clone(), |&e| s.entity(e).name.clone())
}

/// The points of the line named `name`: its start and its end.
fn line_points(s: &Sketch, name: &Name) -> (Name, Name) {
    let EntityGeometry::Line(l) = &s.entity(entity_id(s, name)).geometry else {
        panic!("{} is a line", name.to_text());
    };
    (s.point(l.start).name.clone(), s.point(l.end).name.clone())
}

/// The handles of the spline named `name`, at its start and at its end.
fn handles(s: &Sketch, name: &Name) -> [Option<Name>; 2] {
    let EntityGeometry::InterpolatingSpline(spline) = &s.entity(entity_id(s, name)).geometry else {
        panic!("{} is a spline through points", name.to_text());
    };
    spline.handles().map(|h| h.map(|&p| s.point(p).name.clone()))
}

#[test]
fn perpendicular_to_a_line_at_a_shared_end_shows_the_handle_and_relates_its_leg() {
    // A line that leaves the end of the spline, (12, 5), to (16, 2).
    let (s, c) = with_spline(line_from(5, END, 16.0, 2.0));
    let (spline, end, line) = (&c[4][0], &c[3][0], &c[6][0]);
    let (related, made) = s
        .edit(&[perpendicular(named(spline), named(line))])
        .expect("the spline takes the relation at its end");
    // The relation, then the handle and its leg: the end is a point of the line, so nothing holds it there anew.
    let [relation, handle, leg] = &made[0][..] else {
        panic!("a relation, a handle and a leg, got {:?}", made[0]);
    };
    assert_eq!(
        constraint_of(&related, relation),
        Constraint::Geometric(G::Perpendicular {
            curve_a: leg.clone(),
            curve_b: line.clone(),
        })
    );
    assert_eq!(line_points(&related, leg), (end.clone(), handle.clone()));
    assert_eq!(handles(&related, spline), [None, Some(handle.clone())]);
    assert_eq!(related.constraints().count(), 1);
    // The spline arrives across the line, along its leg.
    let along = direction(&related, end, &line_points(&related, line).1);
    let arriving = tangent_at(&related, spline, true);
    assert!(arriving.dot(along).abs() < ALIGNED, "{arriving:?} across {along:?}");
    let leg_direction = direction(&related, handle, end);
    assert!(
        arriving.dist(leg_direction) < ALIGNED,
        "{arriving:?} along {leg_direction:?}"
    );
}

#[test]
fn tangent_to_a_line_at_a_shared_end_makes_the_leg_parallel_whichever_curve_is_named_first() {
    // A line that leaves the start of the spline, (0, 0), to (-3, -1).
    let (s, c) = with_spline(line_from(5, START, -3.0, -1.0));
    let (spline, start, line) = (&c[4][0], &c[0][0], &c[6][0]);
    for spline_first in [true, false] {
        let (a, b) = if spline_first { (spline, line) } else { (line, spline) };
        let (related, made) = s
            .edit(&[tangent(named(a), named(b))])
            .expect("the spline takes the relation at its start");
        let [relation, handle, leg] = &made[0][..] else {
            panic!("a relation, a handle and a leg, got {:?}", made[0]);
        };
        // The leg stands where the spline was named.
        let (curve_a, curve_b) = if spline_first { (leg, line) } else { (line, leg) };
        assert_eq!(
            constraint_of(&related, relation),
            Constraint::Geometric(G::Tangent {
                curve_a: curve_a.clone(),
                curve_b: curve_b.clone(),
            })
        );
        assert_eq!(handles(&related, spline), [Some(handle.clone()), None]);
        let along = direction(&related, start, &line_points(&related, line).1);
        let leaving = tangent_at(&related, spline, false);
        assert!(leaving.cross(along).length() < ALIGNED, "{leaving:?} along {along:?}");
    }
}

#[test]
fn tangent_to_a_circle_the_end_only_lies_on_holds_the_end_there_and_turns_the_leg_across_the_radius() {
    // The start of the spline, (0, 0), lies on the circle of radius 5 about (3, -4) without being a point of it.
    let (s, c) = with_spline(circle_edits(5, 3.0, -4.0, 5.0));
    let (spline, start, centre, circle) = (&c[4][0], &c[0][0], &c[5][0], &c[6][0]);
    let (related, made) = s
        .edit(&[tangent(named(spline), named(circle))])
        .expect("the spline takes the relation at its start");
    let [relation, held, handle, leg] = &made[0][..] else {
        panic!(
            "a relation, a point on the curve, a handle and a leg, got {:?}",
            made[0]
        );
    };
    assert_eq!(
        constraint_of(&related, held),
        Constraint::Geometric(G::PointOnCurve {
            point: start.clone(),
            curve: circle.clone(),
        })
    );
    assert_eq!(
        constraint_of(&related, relation),
        Constraint::Geometric(G::Tangent {
            curve_a: leg.clone(),
            curve_b: circle.clone(),
        })
    );
    assert_eq!(line_points(&related, leg), (start.clone(), handle.clone()));
    // The end stays on the circle, and the spline leaves it across the radius to the end; so it does where the end
    // is dragged along the circle, which takes the tangent with it.
    let dragged = related.drag(start, Vec3::new(-2.0, -4.0, 0.0)).expect("drags");
    for sketch in [&related, &dragged] {
        let EntityGeometry::Circle(round) = &sketch.entity(entity_id(sketch, circle)).geometry else {
            panic!("a circle");
        };
        let radius = position(sketch, start) - position(sketch, centre);
        assert!((radius.length() - round.radius).abs() < SOLVED, "{radius:?}");
        let leaving = tangent_at(sketch, spline, false);
        assert!(
            leaving.dot(radius * (1.0 / radius.length())).abs() < ALIGNED,
            "{leaving:?} across {radius:?}"
        );
    }
}

#[test]
fn tangent_to_an_arc_at_a_shared_end_needs_no_point_on_the_curve() {
    // An arc of radius 5 about (0, -5) from (-5, -5) over (-3, -1) to the start of the spline, (0, 0).
    let mut more = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(0.0, -5.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(-5.0, -5.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(-3.0, -1.0, 0.0),
        },
    ];
    more.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(5, 0),
            start: created(6, 0),
            mid: created(7, 0),
            end: START,
        }),
        construction: false,
    });
    let (s, c) = with_spline(more);
    let (spline, start, centre, arc) = (&c[4][0], &c[0][0], &c[5][0], &c[8][0]);
    let (related, made) = s
        .edit(&[tangent(named(arc), named(spline))])
        .expect("the spline takes the relation at its start");
    assert_eq!(made[0].len(), 3, "a relation, a handle and a leg, got {:?}", made[0]);
    assert_eq!(related.constraints().count(), 1);
    let radius = position(&related, start) - position(&related, centre);
    let leaving = tangent_at(&related, spline, false);
    assert!(
        leaving.dot(radius * (1.0 / radius.length())).abs() < ALIGNED,
        "{leaving:?} across {radius:?}"
    );
}

#[test]
fn an_end_with_a_handle_keeps_it_and_gets_a_leg_where_it_lost_its_own() {
    let (s, c) = with_spline(line_from(5, END, 16.0, 2.0));
    let (spline, end, line) = (&c[4][0], &c[3][0], &c[6][0]);
    let (shown, made) = s
        .edit(&[SketchEdit::ShowHandle {
            entity: named(spline),
            end: named(end),
        }])
        .expect("shows the handle");
    let (handle, leg) = (&made[0][0], &made[0][1]);
    // With its handle and its leg, the end gets the relation alone.
    let (related, made) = shown
        .edit(&[perpendicular(named(line), named(spline))])
        .expect("relates");
    let [relation] = &made[0][..] else {
        panic!("a relation alone, got {:?}", made[0]);
    };
    assert_eq!(
        constraint_of(&related, relation),
        Constraint::Geometric(G::Perpendicular {
            curve_a: line.clone(),
            curve_b: leg.clone(),
        })
    );
    assert_eq!(related.points().count(), shown.points().count());
    assert_eq!(handles(&related, spline), [None, Some(handle.clone())]);
    // Without its leg, the handle gets one again.
    let legless = shown.remove_entity(leg).expect("the leg goes, the handle stays");
    assert_eq!(handles(&legless, spline), [None, Some(handle.clone())]);
    let (related, made) = legless
        .edit(&[perpendicular(named(line), named(spline))])
        .expect("relates");
    let [_, leg] = &made[0][..] else {
        panic!("a relation and a leg, got {:?}", made[0]);
    };
    assert_eq!(line_points(&related, leg), (end.clone(), handle.clone()));
    assert!(related.entity(entity_id(&related, leg)).construction);
}

#[test]
fn both_ends_on_the_other_curve_are_related_the_start_first() {
    // A line under the spline through its first and its last fit point, from (-3, -1.25) to (15, 6.25).
    let (s, c) = with_spline(line_edits(5, -3.0, -1.25, 15.0, 6.25));
    let (spline, start, end, line) = (&c[4][0], &c[0][0], &c[3][0], &c[7][0]);
    let (related, made) = s
        .edit(&[perpendicular(named(spline), named(line))])
        .expect("the spline takes the relation at both ends");
    let [
        at_start,
        at_end,
        held_start,
        handle_start,
        leg_start,
        held_end,
        handle_end,
        leg_end,
    ] = &made[0][..]
    else {
        panic!(
            "two relations, then per end a point on the curve, a handle and a leg, got {:?}",
            made[0]
        );
    };
    for (relation, held, handle, leg, point) in [
        (at_start, held_start, handle_start, leg_start, start),
        (at_end, held_end, handle_end, leg_end, end),
    ] {
        assert_eq!(
            constraint_of(&related, relation),
            Constraint::Geometric(G::Perpendicular {
                curve_a: leg.clone(),
                curve_b: line.clone(),
            })
        );
        assert_eq!(
            constraint_of(&related, held),
            Constraint::Geometric(G::PointOnCurve {
                point: point.clone(),
                curve: line.clone(),
            })
        );
        assert_eq!(line_points(&related, leg), (point.clone(), handle.clone()));
    }
    let (from, to) = line_points(&related, line);
    let along = direction(&related, &from, &to);
    for at_end in [false, true] {
        let across = tangent_at(&related, spline, at_end);
        assert!(across.dot(along).abs() < ALIGNED, "{across:?} across {along:?}");
    }
}

#[test]
fn a_spline_none_of_whose_ends_lies_on_the_other_curve_is_refused_with_its_nearest_end() {
    // A line that passes the end of the spline, (12, 5), at a distance of 1, far from its start.
    let (s, c) = with_spline(line_edits(5, 10.0, 6.0, 14.0, 6.0));
    let (spline, end, line) = (&c[4][0], &c[3][0], &c[7][0]);
    for edit in [
        tangent(named(spline), named(line)),
        perpendicular(named(line), named(spline)),
    ] {
        let refused = s.edit(&[edit]);
        assert_eq!(
            refused.err(),
            Some(SketchError::NotOnEntity {
                point: end.clone(),
                entity: line.clone(),
            })
        );
    }
}

#[test]
fn what_a_line_does_not_take_the_end_of_a_spline_does_not_take() {
    // The solver has no direction of an ellipse, here one through the start of the spline.
    let (s, c) = with_spline(vec![
        SketchEdit::AddPoint {
            position: Vec3::new(-8.0, 0.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(-8.0, 5.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Ellipse(EllipseEntity {
                center: created(5, 0),
                major: START,
                minor: created(6, 0),
            }),
            construction: false,
        },
    ]);
    let (spline, ellipse) = (&c[4][0], &c[7][0]);
    let refused = s.edit(&[perpendicular(named(spline), named(ellipse))]);
    assert_eq!(refused.err(), Some(SketchError::WrongEntityKind(ellipse.clone())));
    // A point entity has no curve to end on.
    let (s, c) = with_spline(vec![SketchEdit::AddEntity {
        geometry: EntityGeometry::Point(crate::entity::PointEntity { point: START }),
        construction: false,
    }]);
    let (spline, point) = (&c[4][0], &c[5][0]);
    let refused = s.edit(&[tangent(named(spline), named(point))]);
    assert_eq!(refused.err(), Some(SketchError::WrongEntityKind(point.clone())));
    // The spline with itself.
    let refused = s.edit(&[tangent(named(spline), named(spline))]);
    assert_eq!(refused.err(), Some(SketchError::WrongEntityKind(spline.clone())));
}

#[test]
fn a_closed_spline_has_no_end_to_relate() {
    let mut edits = spline_edits(0, &[(0.0, 0.0), (6.0, 0.0), (6.0, 5.0), (0.0, 5.0)], CubicEnds::Closed);
    edits.extend(line_from(5, START, -3.0, -1.0));
    let (s, c) = build(&edits);
    let (spline, line) = (&c[4][0], &c[6][0]);
    let refused = s.edit(&[tangent(named(spline), named(line))]);
    assert_eq!(refused.err(), Some(SketchError::WrongEntityKind(spline.clone())));
}

#[test]
fn the_leg_of_its_own_end_is_no_curve_to_relate_the_spline_to() {
    let (s, c) = with_spline(Vec::new());
    let (spline, start) = (&c[4][0], &c[0][0]);
    let (shown, made) = s
        .edit(&[SketchEdit::ShowHandle {
            entity: named(spline),
            end: named(start),
        }])
        .expect("shows the handle");
    let leg = &made[0][1];
    for edit in [
        tangent(named(spline), named(leg)),
        perpendicular(named(leg), named(spline)),
    ] {
        assert_eq!(
            shown.edit(&[edit]).err(),
            Some(SketchError::WrongEntityKind(leg.clone()))
        );
    }
}

#[test]
fn two_splines_through_points_that_end_on_one_point_relate_by_both_legs() {
    // A second spline that goes on from the end of the first, (12, 5), through (15, 9) to (20, 8).
    let more = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(15.0, 9.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(20.0, 8.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: vec![END, created(5, 0), created(6, 0)],
                ends: NATURAL,
                nodes: None,
            }),
            construction: false,
        },
    ];
    let (s, c) = with_spline(more);
    let (first, second) = (&c[4][0], &c[7][0]);
    let (related, made) = s
        .edit(&[tangent(named(first), named(second))])
        .expect("the splines take the relation where they meet");
    // The relation, then the handle and the leg of the second spline, then those of the first.
    let [relation, _, second_leg, _, first_leg] = &made[0][..] else {
        panic!("a relation and two handles with their legs, got {:?}", made[0]);
    };
    assert_eq!(
        constraint_of(&related, relation),
        Constraint::Geometric(G::Tangent {
            curve_a: first_leg.clone(),
            curve_b: second_leg.clone(),
        })
    );
    assert!(handles(&related, first)[1].is_some() && handles(&related, second)[0].is_some());
    // The second spline goes on where the first arrives: the same direction, not a cusp.
    let (arriving, leaving) = (tangent_at(&related, first, true), tangent_at(&related, second, false));
    assert!(
        arriving.cross(leaving).length() < ALIGNED,
        "{arriving:?} along {leaving:?}"
    );
    assert!(
        arriving.dot(leaving) > 0.0,
        "the splines run on, {arriving:?} and {leaving:?}"
    );
    // Perpendicular, the legs stand across each other.
    let (related, _) = s
        .edit(&[perpendicular(named(second), named(first))])
        .expect("the splines take the relation where they meet");
    let (arriving, leaving) = (tangent_at(&related, first, true), tangent_at(&related, second, false));
    assert!(arriving.dot(leaving).abs() < ALIGNED, "{arriving:?} across {leaving:?}");
}

#[test]
fn a_spline_through_points_has_no_direction_to_relate_inside_it() {
    // A second spline that starts at the second fit point of the first, (4, 3), inside it.
    let inner = SketchRef::Created { edit: 1, index: 0 };
    let more = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(3.0, 8.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(7.0, 10.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: vec![inner, created(5, 0), created(6, 0)],
                ends: NATURAL,
                nodes: None,
            }),
            construction: false,
        },
    ];
    let (s, c) = with_spline(more);
    let (first, second) = (&c[4][0], &c[7][0]);
    // Named either way round, it is the first spline that has no leg where the second ends on it.
    for (a, b) in [(first, second), (second, first)] {
        let refused = s.edit(&[tangent(named(a), named(b))]);
        assert_eq!(refused.err(), Some(SketchError::WrongEntityKind(first.clone())));
    }
}

#[test]
fn tangent_to_a_spline_by_control_points_at_a_shared_end_continues_it() {
    // A cubic by control points that arrives at the start of the spline, (0, 0), along (1, 1).
    let more = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(-9.0, -2.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(-6.0, -6.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(-3.0, -3.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                points: vec![created(5, 0), created(6, 0), created(7, 0), START],
                degree: 3,
                closed: false,
                knots: None,
            }),
            construction: false,
        },
    ];
    let (s, c) = with_spline(more);
    let (spline, by_control_points) = (&c[4][0], &c[8][0]);
    let (related, _) = s
        .edit(&[tangent(named(spline), named(by_control_points))])
        .expect("the spline takes the relation at its start");
    let (arriving, leaving) = (
        tangent_at(&related, by_control_points, true),
        tangent_at(&related, spline, false),
    );
    assert!(
        arriving.cross(leaving).length() < ALIGNED,
        "{arriving:?} along {leaving:?}"
    );
    assert!(
        arriving.dot(leaving) > 0.0,
        "the curves run on, {arriving:?} and {leaving:?}"
    );
    // Across it as well, by the leg of each of them there.
    let (related, _) = s
        .edit(&[perpendicular(named(spline), named(by_control_points))])
        .expect("the spline takes the right angle at its start");
    let (arriving, leaving) = (
        tangent_at(&related, by_control_points, true),
        tangent_at(&related, spline, false),
    );
    assert!(arriving.dot(leaving).abs() < ALIGNED, "{arriving:?} across {leaving:?}");
}

/// The name of model object `number`, e.g. an edge or a vertex.
fn model(number: u32) -> Name {
    Name::numbered(None, Token::Import, number)
}

/// The edit of a derivation `Convert` as construction geometry from the object `source` of `kind`, which yields
/// `derived`.
fn converted(kind: EntityKind, source: &Name, derived: Derived) -> SketchEdit {
    SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![Reference::restore(kind, source.clone())],
        construction: true,
        derived,
    }
}

/// The vertex `taken` of the model taken as a point at (3, 4) moved outward by `off`, and edge 2, which ends at vertex
/// 1, taken as an arc of radius 5 about the origin from (5, 0) over its middle (2√5, √5) to (3, 4): two derivations,
/// one point at the place of vertex 1 where that is what is taken, two where it is another vertex whose image lies
/// there. A spline leaves the point of the vertex through (0, 7) to (-4, 6). Returns the sketch and the names of the
/// point of the vertex, of the arc and of the spline.
fn taken_from_the_model(taken: u32, off: f64) -> (Sketch, Name, Name, Name) {
    let (vertex, edge, end_of_edge) = (model(taken), model(2), model(1));
    let at = Vec3::new(3.0, 4.0, 0.0);
    let mut point = Derived::in_space(SketchSpace::Planar);
    point.point(
        DerivedKey::new(Token::Projected, vec![vertex.clone()]),
        at * (1.0 + off / at.length()),
    );
    let mut arc = Derived::in_space(SketchSpace::Planar);
    let center = arc.point(DerivedKey::new(Token::Center, vec![edge.clone()]), Vec3::ZERO);
    let start = arc.point(
        DerivedKey::new(Token::Start, vec![edge.clone()]),
        Vec3::new(5.0, 0.0, 0.0),
    );
    let mid = arc.point(
        DerivedKey::new(Token::Mid, vec![edge.clone()]),
        Vec3::new(2.0 * sqrt(5.0), sqrt(5.0), 0.0),
    );
    let end = arc.point(DerivedKey::new(Token::Projected, vec![end_of_edge]), at);
    arc.entity(
        DerivedKey::new(Token::Projected, vec![edge.clone()]),
        EntityGeometry::Arc(ArcEntity {
            center,
            start,
            mid,
            end,
        }),
    );
    let (s, c) = build(&[
        converted(EntityKind::Vertex, &vertex, point),
        converted(EntityKind::Edge, &edge, arc),
        SketchEdit::AddPoint {
            position: Vec3::new(0.0, 7.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(-4.0, 6.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: vec![created(0, 1), created(2, 0), created(3, 0)],
                ends: NATURAL,
                nodes: None,
            }),
            construction: false,
        },
    ]);
    (s, c[0][1].clone(), c[1][1].clone(), c[4][0].clone())
}

#[test]
fn an_end_on_a_vertex_and_an_edge_through_it_both_taken_from_the_model_are_tangent_at_the_end() {
    let (s, taken, arc, spline) = taken_from_the_model(1, 0.0);
    let (related, made) = s
        .edit(&[tangent(named(&spline), named(&arc))])
        .expect("the spline takes the relation at the vertex");
    // The sketch has one point of the vertex, so the end is a point of the arc.
    let [_, _, _] = &made[0][..] else {
        panic!("a relation, a handle and a leg, got {:?}", made[0]);
    };
    let at = Vec3::new(3.0, 4.0, 0.0);
    assert!(position(&related, &taken).dist(at) < SOLVED);
    let leaving = tangent_at(&related, &spline, false);
    let radius = at * (1.0 / at.length());
    assert!(leaving.dot(radius).abs() < ALIGNED, "{leaving:?} across {radius:?}");
}

#[test]
fn an_end_on_another_vertex_where_an_edge_ends_is_held_on_the_edge() {
    let (s, taken, arc, spline) = taken_from_the_model(3, 0.0);
    let (related, made) = s
        .edit(&[tangent(named(&spline), named(&arc))])
        .expect("the spline takes the relation at the vertex");
    // The end is no point of the arc, whose own point there is that of another vertex: it is held on it.
    let [_, held, _, _] = &made[0][..] else {
        panic!(
            "a relation, a point on the curve, a handle and a leg, got {:?}",
            made[0]
        );
    };
    assert_eq!(
        constraint_of(&related, held),
        Constraint::Geometric(G::PointOnCurve {
            point: taken.clone(),
            curve: arc.clone(),
        })
    );
    // Neither moves, and the spline leaves the vertex across the radius, along the arc.
    let at = Vec3::new(3.0, 4.0, 0.0);
    assert!(position(&related, &taken).dist(at) < SOLVED);
    let leaving = tangent_at(&related, &spline, false);
    let radius = at * (1.0 / at.length());
    assert!(leaving.dot(radius).abs() < ALIGNED, "{leaving:?} across {radius:?}");
}

#[test]
fn an_end_taken_from_the_model_off_the_curve_taken_from_it_is_refused() {
    // Within the linear resolution the end lies on the arc, but neither can move to meet the other: the point on the
    // curve contradicts where the model holds them.
    let (s, _, arc, spline) = taken_from_the_model(3, LINEAR_RESOLUTION / 2.0);
    let refused = s.edit(&[tangent(named(&spline), named(&arc))]);
    assert!(
        matches!(&refused, Err(SketchError::Overconstrained(names)) if names.len() == 1),
        "{refused:?}"
    );
    // Beyond it the end lies on no curve.
    let (s, taken, arc, spline) = taken_from_the_model(3, 2.0 * LINEAR_RESOLUTION);
    let refused = s.edit(&[tangent(named(&spline), named(&arc))]);
    assert_eq!(
        refused.err(),
        Some(SketchError::NotOnEntity {
            point: taken,
            entity: arc,
        })
    );
}

/// A curve of the model that lies in no plane, from (-6, 0, 1) over (-2, 3, -2) and (3, -1, 4) to (7, 2, 0), over
/// [0, 1].
fn curve_in_space() -> Curve {
    let points = [
        Vec3::new(-6.0, 0.0, 1.0),
        Vec3::new(-2.0, 3.0, -2.0),
        Vec3::new(3.0, -1.0, 4.0),
        Vec3::new(7.0, 2.0, 0.0),
    ];
    Curve::Nurbs(Arc::new(
        NurbsCurve::interpolating(&[0.0, 0.3, 0.7, 1.0], &points, CubicEnds::Open([None, None]))
            .expect("a regular spline"),
    ))
}

#[test]
fn a_spline_whose_end_is_held_on_a_curve_of_the_model_is_tangent_to_it_there() {
    // Edge 1 of the model taken into a 3D sketch as a fixed curve, and a spline whose start is held on it between its
    // ends, as a click on the curve leaves it.
    let curve = curve_in_space();
    let mut derived = Derived::in_space(SketchSpace::Spatial);
    let ends = [(2, 0.0), (3, 1.0)]
        .map(|(vertex, t)| derived.point(DerivedKey::new(Token::Projected, vec![model(vertex)]), curve.eval(t)));
    derived.entity(
        DerivedKey::new(Token::Projected, vec![model(1)]),
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(curve.clone()),
            t0: 0.0,
            t1: 1.0,
            ends: Some(ends),
            on_faces: None,
        }),
    );
    let on_curve = curve.eval(0.45);
    let fit = [on_curve, Vec3::new(2.0, 6.0, 5.0), Vec3::new(6.0, 9.0, 3.0)];
    let mut edits = vec![converted(EntityKind::Edge, &model(1), derived)];
    edits.extend(fit.iter().map(|&position| SketchEdit::AddPoint { position }));
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (1..=fit.len()).map(|i| created(i, 0)).collect(),
            ends: NATURAL,
            nodes: None,
        }),
        construction: false,
    });
    edits.push(condition(G::PointOnCurve {
        point: created(1, 0),
        curve: created(0, 1),
    }));
    let (s, c) = Sketch::new_spatial(sketch_name(), ground())
        .edit(&edits)
        .expect("the batch applies and solves");
    let (edge, start, spline) = (&c[0][1], &c[1][0], &c[4][0]);
    let (related, made) = s
        .edit(&[tangent(named(spline), named(edge))])
        .expect("the spline takes the relation at its start");
    // The start is held on the curve already: the relation, the handle and its leg are new.
    let [relation, _, leg] = &made[0][..] else {
        panic!("a relation, a handle and a leg, got {:?}", made[0]);
    };
    assert_eq!(
        constraint_of(&related, relation),
        Constraint::Geometric(G::Tangent {
            curve_a: leg.clone(),
            curve_b: edge.clone(),
        })
    );
    let along = |s: &Sketch| {
        let at = position(s, start);
        let (t, off) = curve.project(at, 0.0, 1.0);
        assert!(off < SOLVED, "the start lies {off} off the curve");
        let d = curve.derivatives(t, 1).at(1);
        (tangent_at(s, spline, false), d * (1.0 / d.length()))
    };
    let (leaving, there) = along(&related);
    assert!(leaving.cross(there).length() < ALIGNED, "{leaving:?} along {there:?}");
    // Dragged along the curve to where it runs another way, the spline leaves along the tangent there.
    let dragged = related.drag(start, curve.eval(0.9)).expect("drags");
    let (leaving, far) = along(&dragged);
    assert!(far.cross(there).length() > 0.1, "the curve runs another way there");
    assert!(leaving.cross(far).length() < ALIGNED, "{leaving:?} along {far:?}");
    // A spline that only ends near the curve is not on it.
    let (apart, c) = Sketch::new_spatial(sketch_name(), ground())
        .edit(&edits[..edits.len() - 1])
        .expect("the batch applies and solves");
    let moved = apart
        .drag(&c[1][0], on_curve + Vec3::new(0.0, 0.0, 1.0))
        .expect("drags");
    let refused = moved.edit(&[tangent(named(&c[4][0]), named(&c[0][1]))]);
    assert!(matches!(refused, Err(SketchError::NotOnEntity { .. })), "{refused:?}");
}

#[test]
fn in_a_spatial_sketch_the_end_of_a_spline_is_tangent_to_a_line_in_space() {
    // A spline in space and a line that leaves its start, (0, 0, 0), to (-2, -1, -3).
    let fit = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(4.0, 3.0, 2.0),
        Vec3::new(9.0, 1.0, 5.0),
        Vec3::new(12.0, 5.0, 4.0),
    ];
    let mut edits: Vec<SketchEdit> = fit.iter().map(|&position| SketchEdit::AddPoint { position }).collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..fit.len()).map(|i| created(i, 0)).collect(),
            ends: NATURAL,
            nodes: None,
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(-2.0, -1.0, -3.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: START,
            end: created(5, 0),
        }),
        construction: false,
    });
    let (s, c) = Sketch::new_spatial(sketch_name(), ground())
        .edit(&edits)
        .expect("the batch applies and solves");
    let (spline, start, far, line) = (&c[4][0], &c[0][0], &c[5][0], &c[6][0]);
    let (related, _) = s
        .edit(&[tangent(named(spline), named(line))])
        .expect("the spline takes the relation at its start");
    let along = direction(&related, start, far);
    let leaving = tangent_at(&related, spline, false);
    assert!(leaving.cross(along).length() < ALIGNED, "{leaving:?} along {along:?}");
    // Perpendicular: one row, the leg anywhere across the line.
    let (related, _) = s
        .edit(&[perpendicular(named(spline), named(line))])
        .expect("the spline takes the relation at its start");
    let along = direction(&related, start, far);
    let leaving = tangent_at(&related, spline, false);
    assert!(leaving.dot(along).abs() < ALIGNED, "{leaving:?} across {along:?}");
}

#[test]
fn the_copy_of_a_spline_on_another_turn_relates_by_the_copy_of_the_leg_of_its_original() {
    // On the mantle of radius 1 the flat repeats every 2π along x. A spline on the main turn and a line that leaves
    // the copy of its start one turn on.
    let width = Mantle::of(1.0).width();
    let faces = Mantle::of(1.0);
    let sketch = Sketch::new_on_faces(
        sketch_name(),
        pm_geometry::Frame::WORLD,
        faces,
        &Derived::in_space(SketchSpace::Planar),
    )
    .expect("no boundary to solve");
    let mut edits = spline_edits(0, &[(-2.0, 1.0), (-1.0, 2.5), (0.5, 2.0)], NATURAL);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(-2.0 + width - 1.0, 0.5, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: SketchRef::OnTurn {
                of: Box::new(created(0, 0)),
                turn: 1,
            },
            end: created(4, 0),
        }),
        construction: false,
    });
    let (s, c) = sketch.edit(&edits).expect("the batch applies and solves");
    let (spline, far, line) = (&c[3][0], &c[4][0], &c[5][0]);
    let on_turn = SketchRef::OnTurn {
        of: Box::new(named(spline)),
        turn: 1,
    };
    let (related, made) = s
        .edit(&[tangent(on_turn, named(line))])
        .expect("the copy of the spline takes the relation at its start");
    // The handle and the leg are those of the original; the relation holds the copy of the leg on the turn.
    let [relation, handle, leg] = &made[0][..] else {
        panic!("a relation, a handle and a leg, got {:?}", made[0]);
    };
    assert_eq!(handles(&related, spline), [Some(handle.clone()), None]);
    let Constraint::Geometric(G::Tangent { curve_a, curve_b }) = constraint_of(&related, relation) else {
        panic!("a tangency");
    };
    assert_eq!(&curve_b, line);
    let copy = related.entity(entity_id(&related, &curve_a)).copy.expect("a copy");
    assert_eq!((related.entity(copy.of).name.clone(), copy.turn), (leg.clone(), 1));
    // The original leaves its start along the line as it lies one turn back.
    let (from, _) = line_points(&related, line);
    let along = direction(&related, &from, far);
    let leaving = tangent_at(&related, spline, false);
    assert!(leaving.cross(along).length() < ALIGNED, "{leaving:?} along {along:?}");
    // The leg of the original is as long as its natural one, though the relation turned its copy.
    let natural = shown(&s, spline, &c[0][0]);
    let (length, natural) = (leg_length(&related, leg), leg_length(&natural.0, &natural.1));
    assert!((length - natural).abs() < SOLVED, "{length}, was {natural}");
}

#[test]
fn a_relation_without_a_spline_through_points_is_the_constraint_as_it_was() {
    let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
    edits.extend(vec![
        SketchEdit::AddPoint {
            position: Vec3::new(5.0, 3.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Circle(CircleEntity {
                center: created(3, 0),
                radius: 2.0,
            }),
            construction: false,
        },
    ]);
    let (s, c) = build(&edits);
    let (line, circle) = (&c[2][0], &c[4][0]);
    let (related, made) = s.edit(&[tangent(named(line), named(circle))]).expect("tangent");
    let [relation] = &made[0][..] else {
        panic!("the constraint alone, got {:?}", made[0]);
    };
    assert_eq!(
        constraint_of(&related, relation),
        Constraint::Geometric(G::Tangent {
            curve_a: line.clone(),
            curve_b: circle.clone(),
        })
    );
    assert_eq!(related.points().count(), s.points().count());
}

#[test]
fn a_line_normal_to_the_fit_plane_turns_the_tangent_without_collapsing_its_handle() {
    let mut edits = spline_edits(0, &[(0.0, 0.0), (-28.0, 34.0), (33.0, 39.0)], NATURAL);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(0.0, 0.0, 70.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(4, 0),
            end: START,
        }),
        construction: false,
    });
    let (s, c) = Sketch::new_spatial(sketch_name(), ground())
        .edit(&edits)
        .expect("a horizontal spline and a vertical line");
    let (spline, line, start, far) = (&c[3][0], &c[5][0], &c[0][0], &c[4][0]);
    for (a, b) in [(spline, line), (line, spline)] {
        let add = tangent(named(a), named(b));
        let (mut related, made) = s.edit(std::slice::from_ref(&add)).expect("the tangent holds");
        let handle = &made[0][1];
        let check = |sketch: &Sketch| {
            assert!(position(sketch, start).dist(position(sketch, handle)) > LINEAR_RESOLUTION);
            assert!((tangent_at(sketch, spline, false) + direction(sketch, start, far)).length() < ALIGNED);
        };
        check(&related);
        let id = related.point_id(handle).expect("a handle");
        let joint = position(&related, start);
        related.set_position(id, joint);
        let restored = related.solve().expect("restore the tangent of a collapsed leg");
        check(&restored);
        let (again, _) = restored.edit(&[add]).expect("the same relation stays satisfied");
        check(&again);
    }
}

/// The sketch with the handle of the spline at its end `end` shown, and the leg.
fn shown(s: &Sketch, spline: &Name, end: &Name) -> (Sketch, Name) {
    let show = SketchEdit::ShowHandle {
        entity: named(spline),
        end: named(end),
    };
    let (s, made) = s.edit(&[show]).expect("an open spline shows the handle");
    let leg = made[0]
        .iter()
        .rfind(|&name| s.entity_id(name).is_ok())
        .expect("a leg")
        .clone();
    (s, leg)
}

/// The length of the line named `leg`.
fn leg_length(s: &Sketch, leg: &Name) -> f64 {
    let (from, to) = line_points(s, leg);
    position(s, &from).dist(position(s, &to))
}

/// What the start of the spline of [`with_spline`] is related to, its tangent there at the angle `angle`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Partner {
    /// A line from the start of the spline.
    Line,
    /// An arc that ends on the start of the spline.
    Arc,
    /// A circle the start of the spline lies on.
    Circle,
}

/// The spline of [`with_spline`] and a curve that leaves its start at the angle `angle`, or passes it so.
/// Returns the sketch, the names of the edits' objects, and the name of the curve.
fn beside(partner: Partner, angle: f64) -> (Sketch, Vec<Vec<Name>>, Name) {
    let (sin, cos) = pm_numerics::sin_cos(angle);
    let along = Vec3::new(cos, sin, 0.0);
    let across = Vec3::new(-sin, cos, 0.0);
    let radius = 6.0;
    let more = match partner {
        Partner::Line => line_from(5, START, 7.0 * cos, 7.0 * sin),
        Partner::Circle => circle_edits(5, radius * across.x, radius * across.y, radius),
        Partner::Arc => {
            // A quarter from the start of the spline on, leaving it along `along`.
            let centre = across * radius;
            let half = sqrt(0.5);
            let on = |to: Vec3| centre + to * radius;
            let mut more: Vec<SketchEdit> = [centre, on(along), on((along - across) * half)]
                .into_iter()
                .map(|position| SketchEdit::AddPoint { position })
                .collect();
            more.push(SketchEdit::AddEntity {
                geometry: EntityGeometry::Arc(ArcEntity {
                    center: created(5, 0),
                    start: created(6, 0),
                    mid: created(7, 0),
                    end: START,
                }),
                construction: false,
            });
            more
        }
    };
    let (s, c) = with_spline(more);
    let curve = c.last().expect("the curve")[0].clone();
    (s, c, curve)
}

/// The angles at which the curves of [`beside`] are tried: all around in steps of 15°, with a degree more, so that none
/// is parallel to the leg or across it.
fn all_around() -> impl Iterator<Item = f64> {
    (0..24).map(|k| f64::from(15 * k + 1).to_radians())
}

#[test]
fn a_relation_turns_the_leg_alone_and_keeps_it_as_long_as_it_was() {
    for partner in [Partner::Line, Partner::Arc, Partner::Circle] {
        for angle in all_around() {
            let (s, c, curve) = beside(partner, angle);
            let (spline, start) = (&c[4][0], &c[0][0]);
            let (with_handle, _) = shown(&s, spline, start);
            let was = tangent_at(&s, spline, false);
            let (sin, cos) = pm_numerics::sin_cos(angle);
            let along = Vec3::new(cos, sin, 0.0);
            for across in [false, true] {
                // Only lines are perpendicular to each other.
                if across && partner != Partner::Line {
                    continue;
                }
                let expected = match (across, partner) {
                    // On from the end of the other curve.
                    (false, Partner::Line | Partner::Arc) => -along,
                    // To the side on which the leg lay.
                    (false, Partner::Circle) => along * along.dot(was).signum(),
                    (true, _) => {
                        let side = Vec3::new(-sin, cos, 0.0);
                        side * side.dot(was).signum()
                    }
                };
                for before in [&s, &with_handle] {
                    let relate = if across { perpendicular } else { tangent };
                    let (after, _) = before
                        .edit(&[relate(named(spline), named(&curve))])
                        .expect("the start takes the relation");
                    let case = format!("{partner:?} at {}°, across: {across}", angle.to_degrees());
                    let leaving = tangent_at(&after, spline, false);
                    assert!(
                        leaving.dist(expected) < ALIGNED,
                        "{case}: {leaving:?}, not {expected:?}"
                    );
                    let [Some(handle), None] = handles(&after, spline) else {
                        panic!("{case}: the handle of the start alone");
                    };
                    let length = position(&after, start).dist(position(&after, &handle));
                    let natural = leg_length(&with_handle, &shown(&s, spline, start).1);
                    assert!((length - natural).abs() < SOLVED, "{case}: {length}, was {natural}");
                    for (_, point) in s.points() {
                        let moved = position(&after, &point.name).dist(point.position);
                        assert!(moved < SOLVED, "{case}: {} moved by {moved}", point.name.to_text());
                    }
                }
            }
        }
    }
}

#[test]
fn a_leg_along_the_line_it_becomes_perpendicular_to_turns_to_the_side_of_the_spline() {
    let (s, c) = with_spline(Vec::new());
    let (spline, start) = (&c[4][0], &c[0][0]);
    let was = tangent_at(&s, spline, false);
    let (s, line) = s
        .edit(&line_from(0, named(start), -5.0 * was.x, -5.0 * was.y))
        .expect("a line against the leg");
    let (after, _) = s
        .edit(&[perpendicular(named(spline), named(&line[1][0]))])
        .expect("the start takes the relation");
    let (_, second) = FIT[1];
    let chord = Vec3::new(FIT[1].0, second, 0.0);
    let leaving = tangent_at(&after, spline, false);
    assert!(leaving.dot(was).abs() < ALIGNED);
    assert!(leaving.dot(chord) > 0.0, "{leaving:?} towards {chord:?}");
    let natural = shown(&s, spline, start);
    let [Some(handle), None] = handles(&after, spline) else {
        panic!("the handle of the start alone");
    };
    let length = position(&after, start).dist(position(&after, &handle));
    assert!((length - leg_length(&natural.0, &natural.1)).abs() < SOLVED);
}

#[test]
fn a_leg_that_an_older_relation_holds_does_not_start_anew() {
    // The leg is horizontal, so the line turns, about the start of the spline, and the leg stays.
    let (s, c, line) = beside(Partner::Line, 0.3);
    let (spline, start) = (&c[4][0], &c[0][0]);
    let (s, leg) = shown(&s, spline, start);
    let (s, _) = s
        .edit(&[condition(G::HorizontalLine { line: named(&leg) })])
        .expect("the leg turns");
    let (after, _) = s
        .edit(&[perpendicular(named(spline), named(&line))])
        .expect("the line turns");
    let along = direction(&after, start, &line_points(&after, &line).1);
    assert!(along.dot(Vec3::X).abs() < ALIGNED, "{along:?} is upright");
    assert!(tangent_at(&after, spline, false).cross(Vec3::X).length() < ALIGNED);
    assert!((leg_length(&after, &leg) - leg_length(&s, &leg)).abs() < SOLVED);
}

#[test]
fn in_space_a_leg_turns_the_shortest_way_across_a_line() {
    let place = [(0.0, 0.0, 0.0), (4.0, 3.0, 2.0), (9.0, 1.0, 5.0)];
    let mut edits: Vec<SketchEdit> = place
        .iter()
        .map(|&(x, y, z)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, z),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..place.len()).map(|k| created(k, 0)).collect(),
            ends: NATURAL,
            nodes: None,
        }),
        construction: false,
    });
    let (s, c) = Sketch::new_spatial(sketch_name(), ground())
        .edit(&edits)
        .expect("a spline in space");
    let (spline, start) = (&c[3][0], &c[0][0]);
    let was = tangent_at(&s, spline, false);
    for to in [
        Vec3::X,
        Vec3::Y,
        Vec3::Z,
        Vec3::new(-0.6, 0.0, 0.8),
        (was + Vec3::Z * 0.05).normalized().expect("long"),
    ] {
        let line = [
            SketchEdit::AddPoint { position: to * 9.0 },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: named(start),
                    end: created(0, 0),
                }),
                construction: false,
            },
        ];
        let (s, made) = s.edit(&line).expect("a line from the start");
        let (after, _) = s
            .edit(&[perpendicular(named(spline), named(&made[1][0]))])
            .expect("the start takes the relation");
        let expected = was.perpendicular_to(to).normalized().expect("not along the line");
        let leaving = tangent_at(&after, spline, false);
        assert!(
            leaving.dist(expected) < ALIGNED,
            "across {to:?}: {leaving:?}, not {expected:?}"
        );
        for (_, point) in s.points() {
            assert!(position(&after, &point.name).dist(point.position) < SOLVED);
        }
    }
}

#[test]
fn a_relation_that_goes_on_from_the_handle_does_not_turn_the_leg() {
    // The spline with the handle of its end, and a bridge from the handle on along the leg and back to a point of a
    // line beside the end of the spline, which so lies nearer to that end of the bridge than to the handle.
    let show = SketchEdit::ShowHandle {
        entity: created(4, 0),
        end: END,
    };
    let more = [vec![show], line_edits(6, 12.0, 3.0, 20.0, 1.0)].concat();
    let (s, c) = with_spline(more);
    let end = |curve: &Name, point: &Name, continuity| BridgeEnd {
        curve: named(curve),
        contact: BridgeContact::End(named(point)),
        continuity,
        tension: 1.0,
    };
    let (handle, leg) = (&c[5][0], &c[5][1]);
    let ends = [
        end(leg, handle, Continuity::G1),
        end(&c[8][0], &c[6][0], Continuity::G0),
    ];
    let (bridged, _) = s.edit(&[SketchEdit::Bridge { ends }]).expect("bridges");
    for (_, p) in s.points() {
        let moved = p.position.dist(position(&bridged, &p.name));
        assert!(moved < 1e-9, "{:?} moved by {moved}", p.name);
    }
}

#[test]
fn a_leg_that_turns_takes_its_instances_along() {
    // The spline with the handle of its end, repeated about the origin, one instance of it again about a point away,
    // and a line from its end that the leg is to run on from.
    let about = |seed: SketchRef, center: SketchRef| SketchEdit::AddPattern {
        seeds: vec![seed],
        layout: PatternSpec::Circular {
            axis: PatternAxis::Center(center),
            count: 3,
            turn: None,
        },
        expressions: Default::default(),
        skipped: Vec::new(),
    };
    let show = SketchEdit::ShowHandle {
        entity: created(4, 0),
        end: END,
    };
    let more = [vec![show], line_from(6, END, 30.0, 5.0)].concat();
    let (s, c) = with_spline(more);
    let (spline, straight) = (&c[4][0], &c[7][0]);
    let origin = named(&s.point(s.origin()).name);
    let (s, _) = s.edit(&[about(named(spline), origin)]).expect("repeats");
    let instance = s.instances_of_entity(entity_id(&s, spline))[0].0;
    let away = SketchEdit::AddPoint {
        position: Vec3::new(60.0, 40.0, 0.0),
    };
    let again = about(named(&s.entity(instance).name), created(0, 0));
    let (s, _) = s.edit(&[away, again]).expect("repeats");
    let (after, _) = s.edit(&[tangent(named(spline), named(straight))]).expect("holds");
    let handle = &c[5][0];
    for (_, p) in s.points().filter(|(_, p)| p.instance.is_none() && p.name != *handle) {
        let moved = p.position.dist(position(&after, &p.name));
        assert!(moved < 1e-9, "{:?} moved by {moved}", p.name);
    }
    let length = |s: &Sketch| position(s, handle).dist(position(s, &c[3][0]));
    assert!(
        (length(&s) - length(&after)).abs() < 1e-9,
        "{} {}",
        length(&s),
        length(&after)
    );
}
