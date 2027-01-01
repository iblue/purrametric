//! Tests that what runs on from an edge of the model, or stands on it, still does on the side it did where the edge
//! turns, by any angle at once: measured on the curves alone, by the directions in which they leave the point they
//! share.

use std::sync::Arc;

use pm_geometry::{Circle, CubicEnds, Curve, CurveEval, Frame};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Transform, Vec3};
use pm_trace::{Span, Trace, TraceItem, TraceLevel};

use crate::chamfer::ChamferSize;
use crate::constraint::{GeometricConstraint as G, ValueConstraint as V};
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{FIRST_YIELDED, SketchEdit, SketchRef};
use crate::entity::{
    ArcEntity, ControlPointSplineEntity, EntityGeometry, FixedCurveEntity, InterpolatingSplineEntity, LineEntity,
};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::runs_on::{Among, Turning};
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{Nowhere, condition, created, dimension, entity_id, ground, position, sketch_name};

/// How far two unit directions of a solved sketch may be apart.
pub(crate) const ALIKE: f64 = 1e-6;

/// The length of the edge that is a line, the radius and the angle of the one that is an arc.
pub(crate) const LENGTH: f64 = 40.0;
const RADIUS: f64 = 30.0;
const ANGLE: f64 = 1.1;

/// The edge of the model a case takes: it ends in the origin, where it runs along x.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Edge {
    /// Taken as a line.
    Line,
    /// Taken as a fixed curve, bent about a centre above.
    Bent,
}

/// What the edge yields, moved by `motion`: its end in the origin is the first point.
pub(crate) fn taken(space: SketchSpace, edge: Edge, motion: &Transform) -> Derived {
    let name = |number| Name::numbered(None, Token::Import, number);
    let key = |number| DerivedKey::new(Token::Projected, vec![name(number)]);
    let mut derived = Derived::in_space(space);
    match edge {
        Edge::Line => {
            let end = derived.point(key(1), motion.apply_point(Vec3::ZERO));
            let start = derived.point(key(2), motion.apply_point(-Vec3::X * LENGTH));
            derived.entity(key(3), EntityGeometry::Line(LineEntity { start, end }));
        }
        Edge::Bent => {
            let frame = Frame::new(Vec3::Y * RADIUS, Vec3::Z, -Vec3::Y).expect("a frame");
            let curve = Curve::Circle(Circle::new(frame.transformed(motion), RADIUS));
            let end = derived.point(key(1), curve.eval(0.0));
            let start = derived.point(key(2), curve.eval(-ANGLE));
            let geometry = EntityGeometry::FixedCurve(FixedCurveEntity {
                curve: Arc::new(curve),
                t0: -ANGLE,
                t1: 0.0,
                ends: Some([start, end]),
                on_faces: None,
            });
            derived.entity(key(3), geometry);
        }
    }
    derived
}

/// A sketch that takes `edge` and has what `edits` draw on it, solved, with the names of what each edit made; the first
/// edit takes the edge, so `edits` count from 1.
pub(crate) fn drawn(space: SketchSpace, edge: Edge, edits: Vec<SketchEdit>) -> (Sketch, Vec<Vec<Name>>) {
    let empty = match space {
        SketchSpace::Planar => Sketch::new(sketch_name(), ground()),
        SketchSpace::Spatial => Sketch::new_spatial(sketch_name(), ground()),
    };
    let source = Name::numbered(None, Token::Import, 3);
    let convert = SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![Reference::restore(EntityKind::Edge, source)],
        construction: true,
        derived: taken(space, edge, &Transform::IDENTITY),
    };
    let edits: Vec<SketchEdit> = std::iter::once(convert).chain(edits).collect();
    empty.edit(&edits).unwrap_or_else(|e| panic!("{edge:?}: {e:?}"))
}

/// Where the first edit reports the edge and its end in the origin: what a derivation yields, the entities first.
pub(crate) const EDGE: usize = FIRST_YIELDED;
pub(crate) const JOINT: usize = FIRST_YIELDED + 1;

fn joint() -> SketchRef {
    created(0, JOINT)
}

fn edge() -> SketchRef {
    created(0, EDGE)
}

pub(crate) fn at(x: f64, y: f64) -> SketchEdit {
    SketchEdit::AddPoint {
        position: Vec3::new(x, y, 0.0),
    }
}

pub(crate) fn add(geometry: EntityGeometry<SketchRef>) -> SketchEdit {
    SketchEdit::AddEntity {
        geometry,
        construction: false,
    }
}

fn line(start: SketchRef, end: SketchRef) -> SketchEdit {
    add(EntityGeometry::Line(LineEntity { start, end }))
}

fn tangent(curve_a: SketchRef, curve_b: SketchRef) -> G<SketchRef, SketchRef> {
    G::Tangent { curve_a, curve_b }
}

/// The direction in which `entity` leaves the point `from`, one of its ends, a unit vector.
fn leaving(s: &Sketch, entity: EntityId, from: SketchPointId) -> Vec3 {
    let curve = s.entity_curve(entity).expect("valid").expect("a curve");
    let along = match curve.start == Some(from) {
        true => curve.curve.derivative(curve.t0),
        false => -curve.curve.derivative(curve.t1),
    };
    along.normalized().expect("a direction")
}

/// Whether the curves `a` and `b` run on in one another at the end they share.
fn assert_runs_on(s: &Sketch, a: &Name, b: &Name, case: &str) {
    let (a, b) = (entity_id(s, a), entity_id(s, b));
    let shared = s
        .entity(a)
        .geometry
        .shared_end(&s.entity(b).geometry)
        .expect("a shared end");
    let (da, db) = (leaving(s, a, shared), leaving(s, b, shared));
    assert!((da + db).length() < ALIKE, "{case}: {da:?} and {db:?}");
}

/// The motions a case is moved by at once: about the origin by every multiple of 15°, with a shift, in the plane; in
/// space about axes in every direction, the plane of the edge tilted over included.
pub(crate) fn motions(space: SketchSpace) -> Vec<Transform> {
    let axes: &[Vec3] = match space {
        SketchSpace::Planar => &[Vec3::Z],
        SketchSpace::Spatial => &[
            Vec3::Z,
            Vec3::Y,
            Vec3 {
                x: 0.6,
                y: 0.3,
                z: -0.7,
            },
            Vec3 {
                x: -0.2,
                y: 0.9,
                z: 0.4,
            },
        ],
    };
    let shift = match space {
        SketchSpace::Planar => Vec3::new(3.0, -8.0, 0.0),
        SketchSpace::Spatial => Vec3::new(3.0, -8.0, 5.0),
    };
    let turns = axes
        .iter()
        .flat_map(|&axis| (1..24).map(move |k| (axis, f64::from(k) * 15.0)));
    turns
        .map(|(axis, degrees)| {
            Transform::from_rotation(axis, degrees.to_radians()).then(&Transform::from_translation(shift))
        })
        .collect()
}

/// Draws `edits`, moves the edge by every motion, and checks the result with `check`.
fn check_turned(edges: &[Edge], edits: &[SketchEdit], check: impl Fn(&Sketch, &[Vec<Name>], &str)) {
    for space in [SketchSpace::Planar, SketchSpace::Spatial] {
        for &edge in edges {
            let (s, c) = drawn(space, edge, edits.to_vec());
            check(&s, &c, &format!("{space:?}, {edge:?}, as drawn"));
            for (k, motion) in motions(space).iter().enumerate() {
                let case = format!("{space:?}, {edge:?}, motion {k}");
                let moved = s
                    .with_derived(&[taken(space, edge, motion)], &Nowhere)
                    .unwrap_or_else(|e| panic!("{case}: {e:?}"));
                check(&moved, &c, &case);
            }
        }
    }
}

#[test]
fn a_chain_that_runs_on_from_an_edge_turns_with_it() {
    // A line of 10, a quarter of a circle of radius 5 and a line of 10, each tangent to the one before.
    let edits = [
        at(10.0, 0.0),
        line(joint(), created(1, 0)),
        condition(tangent(edge(), created(2, 0))),
        at(10.0, 5.0),
        at(13.535_533_905_932_738, 1.464_466_094_067_262),
        at(15.0, 5.0),
        add(EntityGeometry::Arc(ArcEntity {
            center: created(4, 0),
            start: created(1, 0),
            mid: created(5, 0),
            end: created(6, 0),
        })),
        condition(tangent(created(2, 0), created(7, 0))),
        at(15.0, 15.0),
        line(created(6, 0), created(9, 0)),
        condition(tangent(created(7, 0), created(10, 0))),
    ];
    check_turned(&[Edge::Line, Edge::Bent], &edits, |s, c, case| {
        let chain = [&c[0][EDGE], &c[2][0], &c[7][0], &c[10][0]];
        for (k, pair) in chain.windows(2).enumerate() {
            assert_runs_on(s, pair[0], pair[1], &format!("{case}, joint {k}"));
        }
        // The closest solution turns the line by up to nearly a right angle and leaves the cosine of it.
        let length = position(s, &c[0][JOINT]).dist(position(s, &c[1][0]));
        assert!(length > 0.5, "{case}: {length}");
    });
}

#[test]
fn a_spline_by_control_points_runs_on_from_an_edge_with_every_continuity() {
    for level in 1..=3 {
        let geometry = EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: std::iter::once(joint()).chain((1..=5).map(|k| created(k, 0))).collect(),
            degree: 5,
            closed: false,
            knots: None,
        });
        let (curve_a, curve_b) = (created(6, 0), edge());
        let edits = [
            at(3.0, 0.4),
            at(6.0, 1.6),
            at(9.0, 3.6),
            at(12.0, 6.4),
            at(15.0, 10.0),
            add(geometry),
            condition(match level {
                1 => tangent(curve_a, curve_b),
                2 => G::CurvatureContinuous { curve_a, curve_b },
                _ => G::G3 { curve_a, curve_b },
            }),
        ];
        check_turned(&[Edge::Line, Edge::Bent], &edits, |s, c, case| {
            assert_runs_on(s, &c[0][EDGE], &c[6][0], &format!("level {level}, {case}"));
        });
    }
}

#[test]
fn a_spline_through_points_runs_on_from_an_edge() {
    let geometry = EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
        points: vec![joint(), created(1, 0), created(2, 0)],
        ends: CubicEnds::Open([None, None]),
        nodes: None,
    });
    let edits = [
        at(10.0, 1.0),
        at(20.0, 8.0),
        add(geometry),
        condition(tangent(created(3, 0), edge())),
    ];
    check_turned(&[Edge::Line], &edits, |s, c, case| {
        assert_runs_on(s, &c[0][EDGE], &c[3][0], case);
    });
}

#[test]
fn a_spline_held_inside_an_edge_stays_on_the_side_it_left_it_to() {
    for level in 1..=3 {
        let points = (1..=5).map(|k| created(k, 0)).collect();
        let (curve_a, curve_b) = (created(6, 0), edge());
        let edits = [
            at(-10.0, 0.0),
            at(-7.0, 0.4),
            at(-4.0, 1.6),
            at(-1.0, 3.6),
            at(2.0, 6.4),
            add(EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                points,
                degree: 4,
                closed: false,
                knots: None,
            })),
            dimension(V::CurveFraction {
                point: created(1, 0),
                curve: edge(),
                value: 0.7,
            }),
            condition(match level {
                1 => tangent(curve_a, curve_b),
                2 => G::CurvatureContinuous { curve_a, curve_b },
                _ => G::G3 { curve_a, curve_b },
            }),
        ];
        check_turned(&[Edge::Line, Edge::Bent], &edits, |s, c, case| {
            let edge = s
                .entity_curve(entity_id(s, &c[0][EDGE]))
                .expect("valid")
                .expect("a curve");
            let along = edge
                .curve
                .derivative(edge.parameter_at(0.7))
                .normalized()
                .expect("a direction");
            let spline = entity_id(s, &c[6][0]);
            let from = s.entity(spline).geometry.ends().expect("open").0;
            let off = (leaving(s, spline, from) - along).length();
            assert!(off < ALIKE, "level {level}, {case}: {off}");
        });
    }
}

#[test]
fn a_spline_held_inside_a_line_that_runs_on_from_an_edge_turns_with_both() {
    let points = std::iter::once(3).chain(4..=6).map(|k| created(k, 0)).collect();
    let edits = [
        at(20.0, 0.0),
        line(joint(), created(1, 0)),
        at(12.0, 0.0),
        at(15.0, 0.4),
        at(18.0, 1.6),
        at(21.0, 3.6),
        add(EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree: 3,
            closed: false,
            knots: None,
        })),
        condition(tangent(edge(), created(2, 0))),
        dimension(V::CurveFraction {
            point: created(3, 0),
            curve: created(2, 0),
            value: 0.6,
        }),
        condition(tangent(created(7, 0), created(2, 0))),
    ];
    check_turned(&[Edge::Line, Edge::Bent], &edits, |s, c, case| {
        assert_runs_on(s, &c[0][EDGE], &c[2][0], case);
        let [line, spline] = [&c[2][0], &c[7][0]].map(|name| entity_id(s, name));
        let from = |curve| s.entity(curve).geometry.ends().expect("open").0;
        let off = (leaving(s, spline, from(spline)) - leaving(s, line, from(line))).length();
        assert!(off < ALIKE, "{case}: {off}");
    });
}

#[test]
fn a_line_that_stands_on_an_edge_stays_on_its_side() {
    // Upright on the end of the edge, and on its middle, with a line across the end of that one.
    let edits = [
        at(0.0, 10.0),
        line(joint(), created(1, 0)),
        condition(G::Perpendicular {
            curve_a: created(2, 0),
            curve_b: edge(),
        }),
        at(-20.0, 0.0),
        at(-20.0, 12.0),
        line(created(4, 0), created(5, 0)),
        condition(G::Midpoint {
            point: created(4, 0),
            curve: edge(),
        }),
        condition(G::Perpendicular {
            curve_a: edge(),
            curve_b: created(6, 0),
        }),
        at(-10.0, 12.0),
        line(created(5, 0), created(9, 0)),
        condition(G::Perpendicular {
            curve_a: created(10, 0),
            curve_b: created(6, 0),
        }),
    ];
    let (s, c) = drawn(SketchSpace::Planar, Edge::Line, edits.to_vec());
    let direction = |s: &Sketch, line: &Name| {
        let geometry = &s.entity(entity_id(s, line)).geometry;
        let (a, b) = geometry.ends().expect("a line");
        (s.point(b).position - s.point(a).position)
            .normalized()
            .expect("a direction")
    };
    for (k, motion) in motions(SketchSpace::Planar).iter().enumerate() {
        let moved = s
            .with_derived(&[taken(SketchSpace::Planar, Edge::Line, motion)], &Nowhere)
            .unwrap_or_else(|e| panic!("motion {k}: {e:?}"));
        let along = motion.apply_vector(Vec3::X);
        let up = Vec3::Z.cross(along);
        for (line, expected) in [(&c[2][0], up), (&c[6][0], up), (&c[10][0], along)] {
            let off = (direction(&moved, line) - expected).length();
            assert!(off < ALIKE, "{} at motion {k}: {off}", line.to_text());
        }
    }
}

#[test]
fn a_fold_that_the_dimensions_ask_for_is_taken() {
    // The line on from the edge, whose far end is held where the turned edge comes to lie.
    let edits = [
        at(10.0, 0.0),
        line(joint(), created(1, 0)),
        condition(G::Collinear {
            line_a: edge(),
            line_b: created(2, 0),
        }),
        condition(G::Fix { point: created(1, 0) }),
    ];
    let (s, c) = drawn(SketchSpace::Planar, Edge::Line, edits.to_vec());
    let half = Transform::from_rotation(Vec3::Z, std::f64::consts::PI);
    let moved = s
        .with_derived(&[taken(SketchSpace::Planar, Edge::Line, &half)], &Nowhere)
        .expect("solves");
    assert!(position(&moved, &c[1][0]).dist(Vec3::X * 10.0) < ALIKE);
}

#[test]
fn a_start_in_which_the_constraints_contradict_each_other_is_not_solved_from() {
    // A line on from the edge and one across it, both with a length, and the far end held where only the edge as drawn
    // puts it.
    let length = |a, b, value| dimension(V::PointPointDistance { a, b, value });
    let edits = [
        at(10.0, 0.0),
        line(joint(), created(1, 0)),
        condition(tangent(edge(), created(2, 0))),
        length(joint(), created(1, 0), 10.0),
        at(10.0, 5.0),
        line(created(1, 0), created(5, 0)),
        condition(G::Perpendicular {
            curve_a: created(2, 0),
            curve_b: created(6, 0),
        }),
        length(created(1, 0), created(5, 0), 5.0),
        condition(G::Fix { point: created(5, 0) }),
    ];
    let (s, _) = drawn(SketchSpace::Planar, Edge::Line, edits.to_vec());
    for degrees in [40.0_f64, 130.0] {
        let motion = Transform::from_rotation(Vec3::Z, degrees.to_radians());
        let derived = [taken(SketchSpace::Planar, Edge::Line, &motion)];
        let solve = || s.with_derived(&derived, &Nowhere);
        let (moved, record) = Trace::record(TraceLevel::Steps, String::new(), || 0, solve);
        let entries = record.expect("recorded").entries;
        let is_solve = |item: &TraceItem| matches!(item, TraceItem::Begin(Span::SketchSolve));
        let count = entries.iter().filter(|entry| is_solve(&entry.item)).count();
        assert!(matches!(moved, Err(SketchError::Overconstrained(_))), "{degrees}°");
        assert_eq!(count, 1, "{degrees}°");
    }
}

#[test]
fn an_unchanged_sketch_with_a_fold_keeps_it() {
    // A line drawn back over the edge and made collinear with it: it is what the user asked for.
    let edits = [
        at(-10.0, 0.5),
        line(joint(), created(1, 0)),
        condition(G::Collinear {
            line_a: edge(),
            line_b: created(2, 0),
        }),
    ];
    for space in [SketchSpace::Planar, SketchSpace::Spatial] {
        let (s, c) = drawn(space, Edge::Line, edits.to_vec());
        let far = position(&s, &c[1][0]);
        assert!(far.dist(-Vec3::X * 10.0) < 0.1, "{far:?}");
        let again = s
            .with_derived(&[taken(space, Edge::Line, &Transform::IDENTITY)], &Nowhere)
            .expect("solves");
        assert_eq!(position(&again, &c[1][0]), far);
    }
}

#[test]
fn curves_that_meet_in_a_point_new_to_the_sketch_had_no_sides_before() {
    // Two lines held on one straight line, apart from each other; then a point that is drawn on both.
    let edits = vec![
        at(5.0, 5.0),
        at(15.0, 5.0),
        line(created(1, 0), created(2, 0)),
        at(25.0, 8.0),
        at(35.0, 9.0),
        line(created(4, 0), created(5, 0)),
        condition(G::Collinear {
            line_a: created(3, 0),
            line_b: created(6, 0),
        }),
    ];
    for space in [SketchSpace::Planar, SketchSpace::Spatial] {
        let (before, c) = drawn(space, Edge::Line, edits.clone());
        let line_of = |edit: usize| SketchRef::Name(c[edit][0].clone());
        let on = |edit: usize| {
            condition(G::PointOnCurve {
                point: created(0, 0),
                curve: line_of(edit),
            })
        };
        let (after, new) = before.edit(&[at(20.0, 7.0), on(3), on(6)]).expect("solves");
        assert!(after.hinges((&before).into(), Among::All).is_empty());
        let [p, a, b] = [&new[0][0], &c[1][0], &c[5][0]].map(|name| position(&after, name));
        assert!((p - a).cross(b - a).length() / (b - a).length() < ALIKE);
    }
}

#[test]
fn curves_that_meet_in_a_point_that_was_on_one_of_them_had_no_sides_before() {
    // Two parallel lines beside each other; then an end of one is put onto the other.
    let edits = vec![
        at(5.0, 5.0),
        at(15.0, 5.0),
        line(created(1, 0), created(2, 0)),
        at(12.0, 8.0),
        at(30.0, 8.0),
        line(created(4, 0), created(5, 0)),
        condition(G::Parallel {
            line_a: created(3, 0),
            line_b: created(6, 0),
        }),
    ];
    for space in [SketchSpace::Planar, SketchSpace::Spatial] {
        let (before, c) = drawn(space, Edge::Line, edits.clone());
        let [end, on] = [4, 3].map(|edit: usize| SketchRef::Name(c[edit][0].clone()));
        let onto = condition(G::PointOnCurve { point: end, curve: on });
        let (after, _) = before.edit(&[onto]).expect("solves");
        assert!(after.hinges((&before).into(), Among::All).is_empty());
        assert_eq!(
            after.hinges((&after).into(), Among::All).len(),
            1,
            "from now on they have"
        );
    }
}

#[test]
fn an_edge_that_is_new_to_the_sketch_has_not_moved() {
    let edits = vec![
        at(15.0, 0.0),
        line(joint(), created(1, 0)),
        condition(tangent(edge(), created(2, 0))),
    ];
    let (before, c) = drawn(SketchSpace::Planar, Edge::Line, edits);
    // A second edge, and a line from what runs on from the first one to it.
    let away = Transform::from_translation(Vec3::new(30.0, 25.0, 0.0));
    let second = SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![Reference::restore(
            EntityKind::Edge,
            Name::numbered(None, Token::Import, 4),
        )],
        construction: true,
        derived: taken(SketchSpace::Planar, Edge::Line, &away),
    };
    let (after, _) = before
        .edit(&[second, line(SketchRef::Name(c[1][0].clone()), joint())])
        .expect("solves");
    let hinges = after.hinges((&before).into(), Among::All);
    assert_eq!(hinges.len(), 1);
    for turning in Turning::ALL {
        assert!(
            after.turned((&before).into(), &hinges, &[], turning).is_none(),
            "{turning:?}"
        );
    }
}

/// Where the corner of a case is cut.
#[derive(Clone, Copy, Debug)]
enum CutAt {
    /// At the end of the edge, which the first line runs on from.
    Joint,
    /// At the other end of that line.
    FarEnd,
}

#[test]
fn a_curve_cut_back_from_a_joint_still_leaves_it_to_the_side_it_did() {
    // Two lines make a corner, a construction line stands there on one of them at a right angle or runs on from the
    // other one.
    // Whichever way the lines are drawn, cutting the corner moves none of the three, and turns nothing over.
    let chamfer = |corner, first| SketchEdit::Chamfer {
        corner,
        first,
        size: ChamferSize::Equal { distance: 2.0 },
    };
    let fillet = |corner, _| SketchEdit::Fillet { corner, radius: 2.0 };
    let along = |k: usize, corner: SketchRef, turned: bool| match turned {
        true => line(corner, created(k, 0)),
        false => line(created(k, 0), corner),
    };
    let relations = |[down, back, third]: [SketchRef; 3]| {
        [
            G::Perpendicular {
                curve_a: third.clone(),
                curve_b: down.clone(),
            },
            G::Collinear {
                line_a: back.clone(),
                line_b: third,
            },
            G::Perpendicular {
                curve_a: down,
                curve_b: back,
            },
        ]
    };
    for turned in [[false, false], [false, true], [true, false], [true, true]] {
        for (r, relation) in relations([4, 5, 6].map(|k| created(k, 0))).into_iter().enumerate() {
            for cut in [&chamfer as &dyn Fn(SketchRef, SketchRef) -> SketchEdit, &fillet] {
                let case = format!("{turned:?}, relation {r}");
                let edits = [
                    at(10.0, 20.0),
                    at(10.0, -3.0),
                    at(-35.0, 20.0),
                    at(50.0, 20.0),
                    along(1, created(0, 0), turned[0]),
                    along(2, created(0, 0), turned[1]),
                    SketchEdit::AddEntity {
                        geometry: EntityGeometry::Line(LineEntity {
                            start: created(0, 0),
                            end: created(3, 0),
                        }),
                        construction: true,
                    },
                    condition(relation.clone()),
                ];
                let (s, names) = Sketch::new(sketch_name(), ground())
                    .edit(&edits)
                    .expect("drawn as it is held");
                let named = |k: usize| SketchRef::Name(names[k][0].clone());
                let (after, _) = s.edit(&[cut(named(0), named(4))]).expect("the corner is cut");
                assert!(
                    after.hinges((&s).into(), Among::All).iter().all(|h| !h.has_flipped),
                    "{case}"
                );
                for (id, p) in s.points() {
                    assert!(
                        after.point(id).position.dist(p.position) < ALIKE,
                        "{case}: {:?}",
                        p.name
                    );
                }
            }
        }
    }
}

#[test]
fn a_curve_trimmed_to_a_joint_inside_it_still_leaves_it_to_the_side_it_did() {
    // A line stands inside another one, which is trimmed there on either side and ends at the joint then.
    let edits = [
        at(-20.0, 5.0),
        at(30.0, 5.0),
        at(4.0, 5.0),
        at(4.0, 25.0),
        line(created(0, 0), created(1, 0)),
        line(created(2, 0), created(3, 0)),
        condition(G::PointOnCurve {
            point: created(2, 0),
            curve: created(4, 0),
        }),
        condition(G::Perpendicular {
            curve_a: created(5, 0),
            curve_b: created(4, 0),
        }),
    ];
    let (s, names) = Sketch::new(sketch_name(), ground())
        .edit(&edits)
        .expect("drawn as it is held");
    for x in [-10.0, 20.0] {
        let trim = SketchEdit::Trim {
            entity: SketchRef::Name(names[4][0].clone()),
            pick: Vec3::new(x, 5.0, 0.0),
        };
        let (after, _) = s.edit(&[trim]).expect("trimmed");
        assert!(
            after.hinges((&s).into(), Among::All).iter().all(|h| !h.has_flipped),
            "{x}"
        );
        for k in [2, 3] {
            let place = |s: &Sketch| position(s, &names[k][0]);
            assert!(place(&after).dist(place(&s)) < ALIKE, "{x}");
        }
    }
}

#[test]
fn a_cut_corner_on_a_line_that_runs_on_turns_along_with_the_edge_however_far_it_goes() {
    let chamfer = |corner: SketchRef| SketchEdit::Chamfer {
        corner,
        first: created(4, 0),
        size: ChamferSize::Equal { distance: 2.0 },
    };
    let fillet = |corner: SketchRef| SketchEdit::Fillet { corner, radius: 2.0 };
    let shifts = [(3.0, -8.0), (15.0, 2.0), (-40.0, 60.0), (300.0, -100.0)];
    for edge_kind in [Edge::Line, Edge::Bent] {
        for cut_at in [CutAt::Joint, CutAt::FarEnd] {
            for cut in [&chamfer as &dyn Fn(SketchRef) -> SketchEdit, &fillet] {
                let corner = match cut_at {
                    CutAt::Joint => joint(),
                    CutAt::FarEnd => created(1, 0),
                };
                let edits = vec![
                    at(20.0, 0.0),
                    at(6.0, 15.0),
                    line(corner.clone(), created(2, 0)),
                    line(joint(), created(1, 0)),
                    condition(tangent(edge(), created(4, 0))),
                    cut(corner),
                ];
                let (s, c) = drawn(SketchSpace::Planar, edge_kind, edits);
                for (degrees, shift) in (0..24).flat_map(|k| shifts.map(|shift| (f64::from(k) * 15.0, shift))) {
                    let motion = Transform::from_rotation(Vec3::Z, degrees.to_radians())
                        .then(&Transform::from_translation(Vec3::new(shift.0, shift.1, 0.0)));
                    let case = format!("{edge_kind:?}, {cut_at:?}, {:?}, {degrees}° and {shift:?}", c[6][0]);
                    let moved = s
                        .with_derived(&[taken(SketchSpace::Planar, edge_kind, &motion)], &Nowhere)
                        .unwrap_or_else(|e| panic!("{case}: {e:?}"));
                    let flipped = moved
                        .hinges((&s).into(), Among::All)
                        .iter()
                        .filter(|h| h.has_flipped)
                        .count();
                    let overturned = moved.overturned_corners(&s).len();
                    assert_eq!((flipped, overturned), (0, 0), "{case}");
                    // Where the edge turns by more than a right angle and stays near, all of it goes along as drawn.
                    if shift == shifts[1] && (105.0..=255.0).contains(&degrees) {
                        for (id, p) in s.points().filter(|(id, _)| *id != s.origin()) {
                            let (there, to) = (moved.point(id).position, motion.apply_point(p.position));
                            assert!(there.dist(to) < ALIKE, "{case}: {:?} at {there:?}, not {to:?}", p.name);
                        }
                    }
                }
            }
        }
    }
}
