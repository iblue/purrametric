//! Tests of continuity at a common end with splines by control points: the rows against difference quotients for every
//! partner in the plane and in space, solved sketches whose curves then agree to the order asked, and the kinds
//! refused.

use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Circle, Continuity, CubicEnds, Curve, CurveEval, Frame};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, Vec3, sin_cos};

use crate::bridge::{BridgeContact, BridgeEnd};
use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint};
use crate::edit::{SketchEdit, SplitPlace};
use crate::entity::{
    ArcEntity, ControlPointSplineEntity, EntityGeometry, FixedCurveEntity, InterpolatingSplineEntity, LineEntity,
};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::quantity::{binormal_curvature, binormal_curvature_change};
use crate::shape::Shape;
use crate::sketch::Sketch;
use crate::test_support::{
    assert_rows_match_quotients, condition, constrain, created, dimension, empty, entity, entity_id, ground, named,
    position, sketch_name,
};

/// The kinds of partner of a spline by control points at its start.
#[derive(Clone, Copy, Debug)]
enum Partner {
    Line,
    Arc,
    Fixed,
    Spline,
}

/// A point at `p`, lifted out of the plane in a spatial sketch, without solving.
fn point(s: &mut Sketch, p: Vec3, spatial: bool) -> SketchPointId {
    let lifted = if spatial {
        Vec3::new(p.x, p.y, 0.3 * p.x - 0.2 * p.y)
    } else {
        p
    };
    s.insert_point(lifted).0
}

/// A sketch, planar or spatial, with a cubic spline by control points that starts at the joint (0, 0) and the partner
/// `partner` that ends there, and continuity of `order` between them; without solving, so that the rows are checked
/// where the curves do not yet agree.
fn joined(partner: Partner, spatial: bool, order: usize) -> (Sketch, EntityId, EntityId) {
    let mut s = if spatial {
        Sketch::new_spatial(sketch_name(), ground())
    } else {
        empty()
    };
    let joint = point(&mut s, Vec3::ZERO, spatial);
    let rest = [
        Vec3::new(2.0, 1.0, 0.0),
        Vec3::new(4.0, 3.0, 0.0),
        Vec3::new(7.0, 2.0, 0.0),
    ];
    let mut points = vec![joint];
    points.extend(rest.iter().map(|&p| point(&mut s, p, spatial)));
    let spline = entity(
        &mut s,
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree: 3,
            closed: false,
            knots: None,
        }),
    );
    let other = match partner {
        Partner::Line => {
            let start = point(&mut s, Vec3::new(-5.0, 0.5, 0.0), spatial);
            entity(&mut s, EntityGeometry::Line(LineEntity { start, end: joint }))
        }
        Partner::Arc => {
            let center = point(&mut s, Vec3::new(0.3, -5.0, 0.0), spatial);
            let start = point(&mut s, Vec3::new(-4.3, -2.6, 0.0), spatial);
            let mid = point(&mut s, Vec3::new(-2.4, -0.7, 0.0), spatial);
            entity(
                &mut s,
                EntityGeometry::Arc(ArcEntity {
                    center,
                    start,
                    mid,
                    end: joint,
                }),
            )
        }
        Partner::Fixed => {
            // A part of a circle of radius 4 ending at the joint, in the plane or, in space, in a tilted one.
            let normal = if spatial { Vec3::new(0.2, -0.1, 1.0) } else { Vec3::Z };
            let around =
                |center| Curve::Circle(Circle::new(Frame::new(center, normal, Vec3::X).expect("a frame"), 4.0));
            let curve = around(Vec3::ZERO - around(Vec3::ZERO).eval(-1.1));
            let start = s.insert_point(curve.eval(-2.3)).0;
            entity(
                &mut s,
                EntityGeometry::FixedCurve(FixedCurveEntity {
                    curve: Arc::new(curve),
                    t0: -2.3,
                    t1: -1.1,
                    ends: Some([start, joint]),
                    on_faces: None,
                }),
            )
        }
        Partner::Spline => {
            let before = [
                Vec3::new(-6.0, 2.0, 0.0),
                Vec3::new(-4.0, -1.0, 0.0),
                Vec3::new(-2.0, 0.5, 0.0),
            ];
            let mut points: Vec<SketchPointId> = before.iter().map(|&p| point(&mut s, p, spatial)).collect();
            points.push(joint);
            entity(
                &mut s,
                EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                    points,
                    degree: 3,
                    closed: false,
                    knots: None,
                }),
            )
        }
    };
    let constraint = match order {
        2 => G::CurvatureContinuous {
            curve_a: spline,
            curve_b: other,
        },
        _ => G::G3 {
            curve_a: spline,
            curve_b: other,
        },
    };
    s.check_constraint(&Constraint::Geometric(constraint.clone()))
        .expect("the kinds take continuity");
    constrain(&mut s, Constraint::Geometric(constraint));
    (s, spline, other)
}

#[test]
fn the_rows_of_continuity_with_a_spline_match_difference_quotients_with_every_partner() {
    for partner in [Partner::Line, Partner::Arc, Partner::Fixed, Partner::Spline] {
        for spatial in [false, true] {
            for order in [2, 3] {
                let (s, _, _) = joined(partner, spatial, order);
                assert_rows_match_quotients(&s);
            }
        }
    }
}

/// The curvature binormal and its change of the curve of `e` at its end `joint`, its parameter running into it.
fn jet_at(s: &Sketch, e: EntityId, joint: SketchPointId) -> [Vec3; 3] {
    let c = s.entity_curve(e).expect("valid").expect("a curve");
    let at_start = s.entity(e).geometry.ends().expect("open").0 == joint;
    let (t, sign) = if at_start { (c.t0, 1.0) } else { (c.t1, -1.0) };
    let d = c.curve.derivatives(t, 3);
    let (c1, c2, c3) = (d.at(1) * sign, d.at(2), d.at(3) * sign);
    [
        c1 * (1.0 / c1.length()),
        binormal_curvature(c1, c2),
        binormal_curvature_change(c1, c2, c3),
    ]
}

/// The sketch of `joined` solved, with its joint.
fn solved(partner: Partner, spatial: bool, order: usize) -> (Sketch, EntityId, EntityId, SketchPointId) {
    let (s, spline, other) = joined(partner, spatial, order);
    let joint = s.entity(spline).geometry.ends().expect("open").0;
    // A batch without an edit solves what is there.
    let (s, _) = s
        .edit(&[])
        .unwrap_or_else(|e| panic!("{partner:?}, spatial {spatial}, order {order}: {e:?}"));
    (s, spline, other, joint)
}

#[test]
fn a_solved_spline_continues_every_partner_to_the_order_asked() {
    for partner in [Partner::Line, Partner::Arc, Partner::Fixed, Partner::Spline] {
        for spatial in [false, true] {
            for order in [2, 3] {
                let (s, spline, other, joint) = solved(partner, spatial, order);
                let ([ta, ka, ca], [tb, kb, cb]) = (jet_at(&s, spline, joint), jet_at(&s, other, joint));
                let case = format!("{partner:?}, spatial {spatial}, order {order}");
                // Running into both curves from the joint, their tangents are opposite and their curvature binormals
                // too (it changes its sign with the sense); the change of the binormal keeps it.
                assert!((ta + tb).length() < 1e-6, "{case}: tangents {ta:?} and {tb:?}");
                assert!((ka + kb).length() < 1e-6, "{case}: curvatures {ka:?} and {kb:?}");
                if order == 3 && !matches!(partner, Partner::Line | Partner::Arc) {
                    assert!((ca - cb).length() < 1e-6, "{case}: changes {ca:?} and {cb:?}");
                }
            }
        }
    }
}

#[test]
fn a_spline_continues_a_line_without_curvature_and_an_arc_with_its_own() {
    let (s, spline, _, joint) = solved(Partner::Line, false, 2);
    assert!(jet_at(&s, spline, joint)[1].length() < 1e-6);
    let (s, spline, arc, joint) = solved(Partner::Arc, false, 3);
    let EntityGeometry::Arc(a) = &s.entity(arc).geometry else {
        unreachable!("the partner is an arc")
    };
    let radius = s.point(a.start).position.dist(s.point(a.center).position);
    let [_, k, c] = jet_at(&s, spline, joint);
    assert!((k.length() - 1.0 / radius).abs() < 1e-6);
    // G3 with an arc: its curvature does not change, so the spline's does not either at the joint.
    assert!(c.length() < 1e-6, "{c:?}");
}

#[test]
fn continuity_refuses_a_spline_through_points_and_curves_without_a_common_end() {
    let mut edits: Vec<SketchEdit> = [(0.0, 0.0), (3.0, 2.0), (6.0, 0.0), (-4.0, 1.0)]
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: vec![created(0, 0), created(1, 0), created(2, 0)],
            ends: pm_geometry::CubicEnds::Open([None, None]),
            nodes: None,
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(3, 0),
            end: created(0, 0),
        }),
        construction: false,
    });
    let (s, c) = empty().edit(&edits).expect("solves");
    let (through, line): (Name, Name) = (c[4][0].clone(), c[5][0].clone());
    let g2 = |a: &Name, b: &Name| {
        condition(G::CurvatureContinuous {
            curve_a: named(a),
            curve_b: named(b),
        })
    };
    assert_eq!(
        s.edit(&[g2(&through, &line)]).err(),
        Some(SketchError::OnlyTangent(through.clone()))
    );
    // A spline by control points from (6, 0) on, which shares no end with the line.
    let more = [
        SketchEdit::AddPoint {
            position: Vec3::new(8.0, 3.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(10.0, 0.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                points: vec![named(&c[2][0]), created(0, 0), created(1, 0)],
                degree: 2,
                closed: false,
                knots: None,
            }),
            construction: false,
        },
    ];
    let (s, made) = s.edit(&more).expect("solves");
    let by_control = made[2][0].clone();
    assert_eq!(
        s.edit(&[g2(&by_control, &line)]).err(),
        Some(SketchError::WrongEntityKind(line.clone()))
    );
}

/// Two lines, from (−8, 1) to (0, 0) and from (10, 3) to (16, 6), lifted out of the plane in a spatial sketch, and a
/// bridge from the end of the first to the start of the second with the continuities `levels`; solved. The lines and
/// the bridge, and the names the bridge made.
fn bridged(levels: [pm_geometry::Continuity; 2], spatial: bool) -> (Sketch, [EntityId; 3], Vec<Name>) {
    use crate::bridge::BridgeEnd;

    let lift = |x: f64, y: f64| Vec3::new(x, y, if spatial { 0.3 * x - 0.2 * y } else { 0.0 });
    let mut edits: Vec<SketchEdit> = [lift(-8.0, 1.0), lift(0.0, 0.0), lift(10.0, 3.0), lift(16.0, 6.0)]
        .into_iter()
        .map(|position| SketchEdit::AddPoint { position })
        .collect();
    for (start, end) in [(0, 1), (2, 3)] {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(start, 0),
                end: created(end, 0),
            }),
            construction: false,
        });
    }
    edits.push(SketchEdit::Bridge {
        ends: [
            BridgeEnd {
                curve: created(4, 0),
                contact: crate::bridge::BridgeContact::End(created(1, 0)),
                continuity: levels[0],
                tension: 1.0,
            },
            BridgeEnd {
                curve: created(5, 0),
                contact: crate::bridge::BridgeContact::End(created(2, 0)),
                continuity: levels[1],
                tension: 1.5,
            },
        ],
    });
    let space = if spatial {
        Sketch::new_spatial(sketch_name(), ground())
    } else {
        empty()
    };
    let (s, c) = space.edit(&edits).expect("bridges and solves");
    let ids = [&c[4][0], &c[5][0], &c[6][0]].map(|name| crate::test_support::entity_id(&s, name));
    (s, ids, c[6].clone())
}

#[test]
fn a_bridge_has_the_degree_of_its_continuities_and_continues_both_curves() {
    use pm_geometry::Continuity::{G0, G1, G2, G3};

    for spatial in [false, true] {
        for levels in [[G0, G0], [G1, G1], [G2, G1], [G2, G2], [G3, G0], [G3, G3]] {
            let (s, [first, second, bridge], _) = bridged(levels, spatial);
            let EntityGeometry::ControlPointSpline(spline) = &s.entity(bridge).geometry else {
                panic!("a bridge is a spline by control points")
            };
            let degree = levels[0].order() + levels[1].order() + 1;
            let case = format!("{levels:?}, spatial {spatial}");
            assert_eq!((spline.degree, spline.points.len()), (degree, degree + 1), "{case}");
            for (k, partner) in [first, second].into_iter().enumerate() {
                let joint = if k == 0 {
                    spline.points[0]
                } else {
                    spline.points[degree]
                };
                let ([ta, ka, ca], [tb, kb, cb]) = (jet_at(&s, bridge, joint), jet_at(&s, partner, joint));
                let order = levels[k].order();
                if order >= 1 {
                    assert!((ta + tb).length() < 1e-6, "{case}, end {k}: tangents {ta:?} and {tb:?}");
                }
                if order >= 2 {
                    assert!(
                        (ka + kb).length() < 1e-6,
                        "{case}, end {k}: curvatures {ka:?} and {kb:?}"
                    );
                }
                if order >= 3 {
                    assert!((ca - cb).length() < 1e-6, "{case}, end {k}: changes {ca:?} and {cb:?}");
                }
            }
        }
    }
}

#[test]
fn the_tension_sets_the_first_leg_over_the_chord_and_the_bridge_follows_its_curves() {
    use pm_geometry::Continuity::G2;

    let (s, [_, second, bridge], made) = bridged([G2, G2], false);
    // The first spline of the sketch: its number is the first.
    assert!(
        made[0].to_text().ends_with("ControlPointSpline 1"),
        "{}",
        made[0].to_text()
    );
    let EntityGeometry::ControlPointSpline(spline) = &s.entity(bridge).geometry else {
        panic!("a bridge is a spline by control points")
    };
    let at = |p: SketchPointId| s.point(p).position;
    let n = spline.points.len() - 1;
    let chord = at(spline.points[0]).dist(at(spline.points[n]));
    // Tension 1 at the start, 1.5 at the end, over the degree 5.
    assert!((at(spline.points[0]).dist(at(spline.points[1])) - chord / 5.0).abs() < 1e-6);
    assert!((at(spline.points[n]).dist(at(spline.points[n - 1])) - 1.5 * chord / 5.0).abs() < 1e-6);
    // The dimensions of the tensions measure the tensions themselves, the legs in parts of the chord by the degree.
    let mut tensions: Vec<f64> = s
        .constraints()
        .filter(|(_, c)| {
            matches!(
                c.constraint,
                Constraint::Value(crate::constraint::ValueConstraint::DistanceRatio { .. })
            )
        })
        .map(|(id, _)| s.measure(id).expect("a dimension").value)
        .collect();
    tensions.sort_by(f64::total_cmp);
    assert!(
        (tensions[0] - 1.0).abs() < 1e-6 && (tensions[1] - 1.5).abs() < 1e-6,
        "{tensions:?}"
    );
    // A ratio in no parts is refused.
    let none = crate::test_support::dimension(crate::constraint::ValueConstraint::DistanceRatio {
        a: named(&s.point(spline.points[0]).name),
        b: named(&s.point(spline.points[1]).name),
        c: named(&s.point(spline.points[0]).name),
        d: named(&s.point(spline.points[n]).name),
        parts: 0,
        value: 1.0,
    });
    assert_eq!(
        s.edit(&[none]).err(),
        Some(SketchError::OutOfRange(crate::constraint::ValueRange::Positive))
    );
    // The second line made longer: the bridge follows, still curvature continuous with it.
    let EntityGeometry::Line(line) = s.entity(second).geometry.clone() else {
        unreachable!("the second curve is a line")
    };
    let longer = crate::test_support::dimension(crate::constraint::ValueConstraint::PointPointDistance {
        a: named(&s.point(line.start).name),
        b: named(&s.point(line.end).name),
        value: 10.0,
    });
    let (moved, _) = s.edit(&[longer]).expect("solves");
    let joint = line.start;
    let ([ta, ka, _], [tb, kb, _]) = (jet_at(&moved, bridge, joint), jet_at(&moved, second, joint));
    assert!((ta + tb).length() < 1e-6 && (ka + kb).length() < 1e-6);
}

#[test]
fn a_bridge_refuses_no_tension_a_point_off_the_ends_and_one_end_twice() {
    use crate::bridge::BridgeEnd;
    use pm_geometry::Continuity::G1;

    let (s, [first, second, _], _) = bridged([G1, G1], false);
    let name = |e: EntityId| s.entity(e).name.clone();
    let (a, b) = (
        s.entity(first).geometry.ends().expect("a line"),
        s.entity(second).geometry.ends().expect("a line"),
    );
    let end = |curve: EntityId, point: SketchPointId, tension: f64| BridgeEnd {
        curve: named(&name(curve)),
        contact: crate::bridge::BridgeContact::End(named(&s.point(point).name)),
        continuity: G1,
        tension,
    };
    let bridge = |ends| s.edit(&[SketchEdit::Bridge { ends }]).err();
    assert_eq!(
        bridge([end(first, a.1, 0.0), end(second, b.0, 1.0)]),
        Some(SketchError::OutOfRange(crate::constraint::ValueRange::Positive))
    );
    assert!(matches!(
        bridge([end(first, b.0, 1.0), end(second, b.1, 1.0)]),
        Some(SketchError::NotOnEntity { .. })
    ));
    assert!(matches!(
        bridge([end(first, a.1, 1.0), end(first, a.1, 1.0)]),
        Some(SketchError::Degenerate(_))
    ));
}

/// Two splines through the points (−30, 0), (−20, 8), (−8, 1) and (10, 3), (22, 9), (30, −4), lifted out of the plane
/// in a spatial sketch; the names of the points and of the splines.
fn two_splines(spatial: bool) -> (Sketch, Vec<Name>, [Name; 2]) {
    let at = [
        (-30.0, 0.0),
        (-20.0, 8.0),
        (-8.0, 1.0),
        (10.0, 3.0),
        (22.0, 9.0),
        (30.0, -4.0),
    ];
    let lift = |(x, y): (f64, f64)| Vec3::new(x, y, if spatial { 0.3 * x - 0.02 * x * y } else { 0.0 });
    let points = at.map(|p| SketchEdit::AddPoint { position: lift(p) });
    let splines = [0..3, 3..6].map(|range| SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: range.map(|i| created(i, 0)).collect(),
            ends: CubicEnds::Open([None, None]),
            nodes: None,
        }),
        construction: false,
    });
    let space = if spatial {
        Sketch::new_spatial(sketch_name(), ground())
    } else {
        empty()
    };
    let (s, c) = space.edit(&[&points[..], &splines].concat()).expect("solves");
    let names = c[..6].iter().map(|made| made[0].clone()).collect();
    (s, names, [c[6][0].clone(), c[7][0].clone()])
}

/// The bridge with the continuity `level` from the end `points[0]` of the curve `curves[0]` to that of the other.
fn bridge_between(curves: [&Name; 2], points: [&Name; 2], level: Continuity) -> SketchEdit {
    let end = |k: usize| BridgeEnd {
        curve: named(curves[k]),
        contact: BridgeContact::End(named(points[k])),
        continuity: level,
        tension: 1.0,
    };
    SketchEdit::Bridge { ends: [end(0), end(1)] }
}

/// The sine of the angle in which the curves named `a` and `b` meet at the point they share, as measured on them; the
/// sense in which they go on through it counts.
fn bend(s: &Sketch, [a, b]: [&Name; 2], at: &Name) -> f64 {
    let place = position(s, at);
    let away = |name: &Name| {
        let id = entity_id(s, name);
        let curve = s.entity_curve(id).expect("a curve").expect("a curve");
        let from_start = curve.curve.eval(curve.t0).dist(place) < curve.curve.eval(curve.t1).dist(place);
        let along = if from_start {
            curve.curve.derivative(curve.t0)
        } else {
            -curve.curve.derivative(curve.t1)
        };
        along.normalized().expect("regular")
    };
    let (from_a, from_b) = (away(a), away(b));
    assert!(from_a.dot(from_b) < 0.0, "the curves go on and do not turn back");
    from_a.cross(from_b).length()
}

#[test]
fn a_bridge_continues_splines_through_points_by_the_legs_of_their_ends() {
    for spatial in [false, true] {
        let (s, points, [first, second]) = two_splines(spatial);
        // Between two splines, and from one end of a spline to its other.
        for (curves, ends) in [([&first, &second], [2, 3]), ([&first, &first], [0, 2])] {
            let ends = ends.map(|k| &points[k]);
            let (bridged, made) = s
                .edit(&[bridge_between(curves, ends, Continuity::G1)])
                .expect("bridges");
            let bridge = &made[0][0];
            for (_, p) in s.points() {
                let now = position(&bridged, &p.name);
                assert!(p.position.dist(now) < 1e-9, "{:?} moved", p.name);
            }
            for (curve, end) in curves.into_iter().zip(ends) {
                assert!(bend(&bridged, [bridge, curve], end) < 1e-9);
            }
            // The bridge follows the spline: a fit point moves, and both are tangent still.
            let to = position(&bridged, &points[1]) + Vec3::new(3.0, -9.0, 0.0);
            let dragged = bridged.drag(&points[1], to).expect("drags");
            for (curve, end) in curves.into_iter().zip(ends) {
                assert!(bend(&dragged, [bridge, curve], end) < 1e-6);
            }
        }
    }
}

#[test]
fn a_bridge_refuses_g2_and_g3_with_a_spline_through_points() {
    let (s, points, [first, second]) = two_splines(false);
    let ends = [&points[2], &points[3]];
    for level in [Continuity::G2, Continuity::G3] {
        let refused = s.edit(&[bridge_between([&first, &second], ends, level)]);
        assert_eq!(refused.err(), Some(SketchError::OnlyTangent(first.clone())));
    }
}

#[test]
fn the_start_of_a_bridge_already_continues_an_arc_and_a_spline_so_that_the_solve_moves_neither() {
    use crate::bridge::BridgeEnd;
    use pm_geometry::Continuity::{G2, G3};

    // An arc around (0, −5) of radius 5 ending at (0, 0), and a cubic spline by control points from (12, 2) on.
    let points = [
        Vec3::new(0.0, -5.0, 0.0),
        Vec3::new(-4.330127018922193, -2.5, 0.0),
        Vec3::new(-2.5, -0.669872981077807, 0.0),
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(12.0, 2.0, 0.0),
        Vec3::new(14.0, 4.0, 0.0),
        Vec3::new(17.0, 4.5, 0.0),
        Vec3::new(20.0, 3.0, 0.0),
    ];
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|&position| SketchEdit::AddPoint { position })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(0, 0),
            start: created(1, 0),
            mid: created(2, 0),
            end: created(3, 0),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: (4..8).map(|i| created(i, 0)).collect(),
            degree: 3,
            closed: false,
            knots: None,
        }),
        construction: false,
    });
    let (s, c) = empty().edit(&edits).expect("solves");
    let bridge = SketchEdit::Bridge {
        ends: [
            BridgeEnd {
                curve: named(&c[8][0]),
                contact: crate::bridge::BridgeContact::End(named(&c[3][0])),
                continuity: G3,
                tension: 1.0,
            },
            BridgeEnd {
                curve: named(&c[9][0]),
                contact: crate::bridge::BridgeContact::End(named(&c[4][0])),
                continuity: G2,
                tension: 1.0,
            },
        ],
    };
    let (bridged, _) = s.edit(&[bridge]).expect("bridges");
    for (k, made) in c[..8].iter().enumerate() {
        let at = |sketch: &Sketch| crate::test_support::position(sketch, &made[0]);
        assert!(
            at(&s).dist(at(&bridged)) < 1e-9,
            "point {k} moved: {:?}",
            at(&s) - at(&bridged)
        );
    }
}

/// A sketch, planar or spatial, with the partner `partner` and a cubic spline by control points that starts at a point
/// held at the fraction 0.4 of the partner, near but off it, with continuity of `order` (none for 0); without solving.
fn held_inside(partner: Partner, spatial: bool, order: usize) -> (Sketch, EntityId, EntityId) {
    use crate::constraint::ValueConstraint;

    let mut s = if spatial {
        Sketch::new_spatial(sketch_name(), ground())
    } else {
        empty()
    };
    let other = match partner {
        Partner::Line => {
            let start = point(&mut s, Vec3::new(-6.0, -1.0, 0.0), spatial);
            let end = point(&mut s, Vec3::new(4.0, 1.0, 0.0), spatial);
            entity(&mut s, EntityGeometry::Line(LineEntity { start, end }))
        }
        Partner::Arc => {
            let center = point(&mut s, Vec3::new(0.0, -6.0, 0.0), spatial);
            let start = point(&mut s, Vec3::new(-6.0, -6.0, 0.0), spatial);
            let mid = point(&mut s, Vec3::new(-4.2, -1.8, 0.0), spatial);
            let end = point(&mut s, Vec3::new(0.0, 0.0, 0.0), spatial);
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
        Partner::Fixed => {
            let normal = if spatial { Vec3::new(0.2, -0.1, 1.0) } else { Vec3::Z };
            let frame = Frame::new(Vec3::new(-1.0, -4.0, 0.0), normal, Vec3::X).expect("a frame");
            let curve = Curve::Circle(Circle::new(frame, 4.0));
            let (start, end) = (s.insert_point(curve.eval(0.3)).0, s.insert_point(curve.eval(1.9)).0);
            entity(
                &mut s,
                EntityGeometry::FixedCurve(FixedCurveEntity {
                    curve: Arc::new(curve),
                    t0: 0.3,
                    t1: 1.9,
                    ends: Some([start, end]),
                    on_faces: None,
                }),
            )
        }
        Partner::Spline => {
            let around = [
                Vec3::new(-8.0, 0.0, 0.0),
                Vec3::new(-5.0, 3.0, 0.0),
                Vec3::new(-1.0, -1.0, 0.0),
                Vec3::new(3.0, 2.0, 0.0),
                Vec3::new(6.0, 0.0, 0.0),
            ];
            let points: Vec<SketchPointId> = around.iter().map(|&p| point(&mut s, p, spatial)).collect();
            entity(
                &mut s,
                EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                    points,
                    degree: 3,
                    closed: false,
                    knots: None,
                }),
            )
        }
    };
    // The contact near the partner at 0.4 of its range, and the spline from there.
    let place = s.entity_curve(other).expect("valid").expect("a curve");
    let near = place.curve.eval(place.t0 + 0.4 * (place.t1 - place.t0)) + Vec3::new(0.05, 0.08, 0.0);
    let contact = s.insert_point(near).0;
    let rest = [
        Vec3::new(2.0, 3.0, 0.0),
        Vec3::new(5.0, 5.0, 0.0),
        Vec3::new(8.0, 4.0, 0.0),
    ];
    let mut points = vec![contact];
    points.extend(rest.iter().map(|&p| point(&mut s, near + p, spatial)));
    let spline = entity(
        &mut s,
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree: 3,
            closed: false,
            knots: None,
        }),
    );
    let held = Constraint::Value(ValueConstraint::CurveFraction {
        point: contact,
        curve: other,
        value: 0.4,
    });
    s.check_constraint(&held)
        .expect("the curve takes a point at a fraction");
    constrain(&mut s, held);
    let level = match order {
        0 => None,
        1 => Some(G::Tangent {
            curve_a: spline,
            curve_b: other,
        }),
        2 => Some(G::CurvatureContinuous {
            curve_a: spline,
            curve_b: other,
        }),
        _ => Some(G::G3 {
            curve_a: spline,
            curve_b: other,
        }),
    };
    if let Some(level) = level {
        s.check_constraint(&Constraint::Geometric(level.clone()))
            .expect("the kinds take continuity at a point held inside");
        constrain(&mut s, Constraint::Geometric(level));
    }
    (s, spline, other)
}

#[test]
fn the_rows_of_a_point_at_a_fraction_and_of_continuity_there_match_difference_quotients() {
    for partner in [Partner::Line, Partner::Arc, Partner::Fixed, Partner::Spline] {
        for spatial in [false, true] {
            for order in [0, 1, 2, 3] {
                let (s, _, _) = held_inside(partner, spatial, order);
                assert_rows_match_quotients(&s);
            }
        }
    }
}

#[test]
fn a_spline_held_inside_a_curve_continues_it_there_to_the_order_asked() {
    for partner in [Partner::Line, Partner::Arc, Partner::Fixed, Partner::Spline] {
        for spatial in [false, true] {
            for order in [0, 1, 2, 3] {
                // The point held at its fraction, then the continuity added as the sketcher adds it, by an edit, which
                // starts the spline on the smooth branch.
                let (s, spline, other) = held_inside(partner, spatial, 0);
                let case = format!("{partner:?}, spatial {spatial}, order {order}");
                let (a, b) = (named(&s.entity(spline).name), named(&s.entity(other).name));
                let level = match order {
                    0 => None,
                    1 => Some(G::Tangent { curve_a: a, curve_b: b }),
                    2 => Some(G::CurvatureContinuous { curve_a: a, curve_b: b }),
                    _ => Some(G::G3 { curve_a: a, curve_b: b }),
                };
                let edits: Vec<SketchEdit> = level.into_iter().map(condition).collect();
                let (s, _) = s.edit(&edits).unwrap_or_else(|e| panic!("{case}: {e:?}"));
                let contact = s.entity(spline).geometry.ends().expect("open").0;
                // The contact at 0.4 of the partner's range.
                let place = s.entity_curve(other).expect("valid").expect("a curve");
                let at = s.point(contact).position;
                let (t, distance) = place.curve.project(at, place.t0, place.t1);
                assert!(distance < 1e-6, "{case}: {distance}");
                assert!(
                    ((t - place.t0) / (place.t1 - place.t0) - 0.4).abs() < 1e-6,
                    "{case}: {t}"
                );
                if order == 0 {
                    continue;
                }
                // The partner's derivatives there, by its parameter, against the spline's leaving tangent.
                let d = place.curve.derivatives(t, 3);
                let [ts, ks, cs] = jet_at(&s, spline, contact);
                let sense = if d.at(1).dot(ts) > 0.0 { -1.0 } else { 1.0 };
                let (c1, c2, c3) = (d.at(1) * sense, d.at(2), d.at(3) * sense);
                let (tp, kp, cp) = (
                    c1 * (1.0 / c1.length()),
                    crate::quantity::binormal_curvature(c1, c2),
                    crate::quantity::binormal_curvature_change(c1, c2, c3),
                );
                assert!((ts + tp).length() < 1e-6, "{case}: tangents {ts:?} and {tp:?}");
                if order >= 2 {
                    assert!((ks + kp).length() < 1e-6, "{case}: curvatures {ks:?} and {kp:?}");
                }
                if order >= 3 {
                    assert!((cs - cp).length() < 1e-6, "{case}: changes {cs:?} and {cp:?}");
                }
            }
        }
    }
}

#[test]
fn a_continuity_added_to_a_spline_turned_against_its_partner_continues_it_instead_of_curling() {
    // The case of a fixed curve that arrives at the joint heading away from the spline: G1 alone would find the cusp.
    // Added by an edit, the continuity first starts the spline on the smooth branch.
    let mut s = empty();
    let joint = s.insert_point(Vec3::ZERO).0;
    let rest = [
        Vec3::new(2.0, 1.0, 0.0),
        Vec3::new(4.0, 3.0, 0.0),
        Vec3::new(7.0, 2.0, 0.0),
    ];
    let mut points = vec![joint];
    points.extend(rest.iter().map(|&p| s.insert_point(p).0));
    let spline = entity(
        &mut s,
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree: 3,
            closed: false,
            knots: None,
        }),
    );
    let around = |center| Curve::Circle(Circle::new(Frame::new(center, Vec3::Z, Vec3::X).expect("a frame"), 4.0));
    let curve = around(Vec3::ZERO - around(Vec3::ZERO).eval(1.2));
    let start = s.insert_point(curve.eval(0.0)).0;
    let fixed = entity(
        &mut s,
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(curve),
            t0: 0.0,
            t1: 1.2,
            ends: Some([start, joint]),
            on_faces: None,
        }),
    );
    let (spline_name, fixed_name) = (s.entity(spline).name.clone(), s.entity(fixed).name.clone());
    for level in [
        G::CurvatureContinuous {
            curve_a: named(&spline_name),
            curve_b: named(&fixed_name),
        },
        G::G3 {
            curve_a: named(&spline_name),
            curve_b: named(&fixed_name),
        },
    ] {
        let (solved, _) = s.edit(&[condition(level.clone())]).expect("continues the curve");
        let ([ta, ka, _], [tb, kb, _]) = (jet_at(&solved, spline, joint), jet_at(&solved, fixed, joint));
        assert!((ta + tb).length() < 1e-6, "smooth, not a cusp: {ta:?} and {tb:?}");
        assert!((ka + kb).length() < 1e-6, "{ka:?} and {kb:?}");
    }
}

#[test]
fn a_bridge_touches_a_line_inside_and_leaves_towards_the_other_contact_or_against_it() {
    use crate::bridge::{BridgeContact, BridgeEnd};
    use pm_geometry::Continuity::{G1, G2};

    let mut edits: Vec<SketchEdit> = [
        Vec3::new(-8.0, 0.0, 0.0),
        Vec3::new(8.0, 0.0, 0.0),
        Vec3::new(10.0, 6.0, 0.0),
        Vec3::new(14.0, 9.0, 0.0),
    ]
    .into_iter()
    .map(|position| SketchEdit::AddPoint { position })
    .collect();
    for (start, end) in [(0, 1), (2, 3)] {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(start, 0),
                end: created(end, 0),
            }),
            construction: false,
        });
    }
    let (s, c) = empty().edit(&edits).expect("solves");
    for flip in [false, true] {
        let bridge = SketchEdit::Bridge {
            ends: [
                BridgeEnd {
                    curve: named(&c[4][0]),
                    contact: BridgeContact::Near {
                        near: Vec3::new(1.5, 0.3, 0.0),
                        flip,
                    },
                    continuity: G2,
                    tension: 1.0,
                },
                BridgeEnd {
                    curve: named(&c[5][0]),
                    contact: BridgeContact::End(named(&c[2][0])),
                    continuity: G1,
                    tension: 1.0,
                },
            ],
        };
        let (bridged, made) = s.edit(&[bridge]).expect("bridges");
        let id = crate::test_support::entity_id(&bridged, &made[0][0]);
        let EntityGeometry::ControlPointSpline(spline) = &bridged.entity(id).geometry else {
            panic!("a bridge is a spline by control points")
        };
        // The contact lies on the line at its fraction, where the line was picked.
        let contact = bridged.point(spline.points[0]).position;
        assert!(contact.dist(Vec3::new(1.5, 0.0, 0.0)) < 1e-6, "{contact:?}");
        // It leaves along the line, towards the other contact (+x), or against it when flipped.
        let leaving = bridged.point(spline.points[1]).position - contact;
        assert!(leaving.y.abs() < 1e-6, "{leaving:?}");
        assert_eq!(leaving.x > 0.0, !flip, "{leaving:?}");
        // The continuity with the line is formulated at the contact, which the fraction holds on the line: without
        // the fraction it has no point left and goes with it; the continuity at the shared end of the other line stays.
        let holds = |c: &Constraint<SketchPointId, EntityId>| {
            matches!(
                c,
                Constraint::Value(crate::constraint::ValueConstraint::CurveFraction { .. })
            )
        };
        let relates = |s: &Sketch| {
            s.constraints()
                .filter(|(_, c)| {
                    matches!(
                        c.constraint,
                        Constraint::Geometric(G::Tangent { .. } | G::CurvatureContinuous { .. })
                    )
                })
                .count()
        };
        let (_, fraction) = bridged
            .constraints()
            .find(|(_, c)| holds(&c.constraint))
            .expect("the fraction of the contact");
        let released = bridged
            .remove_constraint(&fraction.name)
            .expect("the fraction is removed");
        assert_eq!((relates(&bridged), relates(&released)), (2, 1));
    }
}

#[test]
fn a_continuity_that_would_set_every_point_of_a_spline_raises_its_degree_first() {
    // A cubic of four points from the end of a line: G3 sets three points after the joint, which would reach its other
    // end, so the cubic becomes a quartic of the same curve first, and G2 with a parabola of three points a cubic.
    for (order, degree) in [(3, 3), (2, 2)] {
        let mut s = empty();
        let joint = s.insert_point(Vec3::ZERO).0;
        let far = s.insert_point(Vec3::new(14.0, 11.0, 0.0)).0;
        let line = entity(&mut s, EntityGeometry::Line(LineEntity { start: far, end: joint }));
        let rest = [
            Vec3::new(-6.0, 6.0, 0.0),
            Vec3::new(-8.0, 16.0, 0.0),
            Vec3::new(-4.0, 24.0, 0.0),
        ];
        let mut points = vec![joint];
        points.extend(rest[..degree].iter().map(|&p| s.insert_point(p).0));
        let spline = entity(
            &mut s,
            EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                points,
                degree,
                closed: false,
                knots: None,
            }),
        );
        let (curve_a, curve_b) = (named(&s.entity(spline).name), named(&s.entity(line).name));
        let constraint = match order {
            2 => G::CurvatureContinuous { curve_a, curve_b },
            _ => G::G3 { curve_a, curve_b },
        };
        let (solved, names) = s.edit(&[condition(constraint)]).expect("continues the line");
        let EntityGeometry::ControlPointSpline(raised) = &solved.entity(spline).geometry else {
            unreachable!("still a spline by control points")
        };
        assert_eq!(
            (raised.degree, raised.points.len()),
            (degree + 1, degree + 2),
            "order {order}"
        );
        // The constraint first, then the new points (a raise moves every inner one) and the new legs between them.
        assert_eq!(
            names[0].len(),
            1 + degree + (degree + 1),
            "order {order}: {:?}",
            names[0]
        );
        assert!(
            solved.entity_curve(spline).is_ok_and(|c| c.is_some()),
            "order {order}: a valid curve"
        );
        let ([ta, ka, ca], [tb, kb, _]) = (jet_at(&solved, spline, joint), jet_at(&solved, line, joint));
        assert!((ta + tb).length() < 1e-6, "order {order}: tangents {ta:?} and {tb:?}");
        assert!(
            ka.length() < 1e-6 && kb.length() < 1e-6,
            "order {order}: no curvature at a line"
        );
        if order == 3 {
            assert!(ca.length() < 1e-6, "no change of curvature at a line: {ca:?}");
        }
    }
}

#[test]
fn a_bridge_to_an_end_of_a_line_is_held_there_where_its_other_end_lies_on_the_line_as_well() {
    // An arc that starts on the line between its ends, bridged from there to an end of the line.
    let at = |x: f64, y: f64| SketchEdit::AddPoint {
        position: Vec3::new(x, y, 0.0),
    };
    let (start, end) = (created(0, 0), created(1, 0));
    let line = LineEntity { start, end };
    let arc = Shape::ArcThrough {
        start: created(3, 0),
        end: created(4, 0),
        through: Vec3::new(4.0, 6.0, 0.0),
    };
    let edits = [
        at(0.0, 0.0),
        at(10.0, 0.0),
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(line),
            construction: false,
        },
        at(4.0, 0.0),
        at(1.0, 8.0),
        SketchEdit::AddShape {
            shape: arc,
            construction: false,
        },
        condition(G::PointOnCurve {
            point: created(3, 0),
            curve: created(2, 0),
        }),
    ];
    let (s, names) = empty().edit(&edits).expect("an arc on a line");
    let end = |curve: usize, point: usize, continuity: Continuity| BridgeEnd {
        curve: named(&names[curve][0]),
        contact: BridgeContact::End(named(&names[point][0])),
        continuity,
        tension: 1.0,
    };
    for continuity in [Continuity::G1, Continuity::G2] {
        let ends = [end(5, 3, Continuity::G1), end(2, 1, continuity)];
        let (bridged, made) = s.edit(&[SketchEdit::Bridge { ends }]).expect("a bridge");
        let id = |name: &Name| bridged.entity_id(name).expect("an entity");
        let (spline, line) = (id(&made[0][0]), id(&names[2][0]));
        let joint = bridged.point_id(&names[1][0]).expect("the end of the line");
        let [along, bend, _] = jet_at(&bridged, spline, joint);
        assert!(along.x > 0.9 && along.y.abs() < 1e-6, "on from the line: {along:?}");
        if continuity == Continuity::G2 {
            assert!(along.cross(bend).length() < 1e-5, "straight there: {bend:?}");
        }
        assert_eq!(bridged.common_point(spline, line), Some(joint));
        assert_eq!(bridged.common_point(line, spline), Some(joint));
    }
}

#[test]
fn a_spline_that_turns_back_in_a_cusp_is_as_tangent_as_any_other() {
    // The control points lie on one line or nearly so and fold back, so the spline turns back at two places: it is no
    // curve there, or one whose length no integral reaches.
    for off in [0.0, 1e-4, 1e-2] {
        for order in [1, 2, 3] {
            let mut s = empty();
            let along = |x: f64, y: f64| Vec3::new(0.98 * x - 0.17 * y, 0.17 * x + 0.98 * y, 0.0);
            let points = [(0.0, 0.0), (26.0, off), (-103.0, -off), (-78.0, 0.0), (-40.0, 0.0)];
            let points: Vec<_> = points.map(|(x, y)| point(&mut s, along(x, y), false)).to_vec();
            let joint = points[0];
            let start = point(&mut s, along(-60.0, 0.4), false);
            let spline = entity(
                &mut s,
                EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                    points,
                    degree: 4,
                    closed: false,
                    knots: None,
                }),
            );
            let line = entity(&mut s, EntityGeometry::Line(LineEntity { start, end: joint }));
            let (curve_a, curve_b) = (spline, line);
            constrain(
                &mut s,
                Constraint::Geometric(match order {
                    1 => G::Tangent { curve_a, curve_b },
                    2 => G::CurvatureContinuous { curve_a, curve_b },
                    _ => G::G3 { curve_a, curve_b },
                }),
            );
            let (s, _) = s.edit(&[]).unwrap_or_else(|e| panic!("{off}, {order}: {e:?}"));
            // A spline agrees with a line to an order where as many of its points after the first lie on it.
            let at = |p: SketchPointId| s.point(p).position;
            let line = (at(joint) - at(start)).normalized().expect("a line");
            let EntityGeometry::ControlPointSpline(spline) = &s.entity(spline).geometry else {
                unreachable!("the spline")
            };
            for &p in &spline.points[1..=order] {
                let beside = (at(p) - at(joint)).cross(line).length();
                assert!(
                    beside < 1e-6,
                    "{off}, {order}: {:?} lies {beside} beside the line",
                    at(p)
                );
            }
        }
    }
}

/// A cubic by control points through `places`, clamped, with its legs.
fn cubic(s: &mut Sketch, places: &[(f64, f64)]) -> EntityId {
    let points = places
        .iter()
        .map(|&(x, y)| point(s, Vec3::new(x, y, 0.0), false))
        .collect();
    let spline = entity(
        s,
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree: 3,
            closed: false,
            knots: None,
        }),
    );
    s.add_legs(spline);
    spline
}

/// The control points of a spline from its start on.
fn control_points(s: &Sketch, spline: EntityId) -> Vec<Vec3> {
    let points = s.entity(spline).geometry.points();
    points.into_iter().map(|p| s.point(p).position).collect()
}

/// Every order of continuity of the curves `a` and `b`, as an edit adds it.
fn continuities(s: &Sketch, a: EntityId, b: EntityId) -> [SketchEdit; 3] {
    let name = |e: EntityId| named(&s.entity(e).name);
    let (curve_a, curve_b) = (|| name(a), || name(b));
    [
        condition(G::Tangent {
            curve_a: curve_a(),
            curve_b: curve_b(),
        }),
        condition(G::CurvatureContinuous {
            curve_a: curve_a(),
            curve_b: curve_b(),
        }),
        condition(G::G3 {
            curve_a: curve_a(),
            curve_b: curve_b(),
        }),
    ]
}

#[test]
fn a_continuity_a_spline_has_already_moves_none_of_its_points() {
    // On along a line with legs of uneven lengths: its speed changes there, which the shape does not tell.
    let mut s = empty();
    let places = [
        (0.0, 0.0),
        (3.0, 0.0),
        (14.0, 0.0),
        (19.0, 0.0),
        (40.0, 25.0),
        (60.0, 25.0),
        (70.0, 0.0),
    ];
    let spline = cubic(&mut s, &places);
    let joint = s.entity(spline).geometry.points()[0];
    let far = point(&mut s, Vec3::new(-20.0, 0.0, 0.0), false);
    let line = entity(&mut s, EntityGeometry::Line(LineEntity { start: far, end: joint }));
    let before = control_points(&s, spline);
    for relation in continuities(&s, spline, line) {
        let (after, _) = s.edit(std::slice::from_ref(&relation)).expect("it has it");
        for (was, is) in before.iter().zip(control_points(&after, spline)) {
            assert!(was.dist(is) < 1e-6, "{relation:?}: {was:?} moves to {is:?}");
        }
    }
}

#[test]
fn a_continuity_bends_the_control_polygon_and_keeps_its_legs_as_long_as_they_are() {
    for turned in [0.4, 1.5, 2.8] {
        let mut s = empty();
        let along = |t: f64, beside: f64| {
            let (sin, cos) = sin_cos(turned);
            (t * cos - beside * sin, t * sin + beside * cos)
        };
        let places = [
            along(0.0, 0.0),
            along(8.0, 0.0),
            along(20.0, 3.0),
            along(33.0, 1.0),
            along(60.0, 9.0),
            along(75.0, 0.0),
        ];
        let spline = cubic(&mut s, &places);
        let joint = s.entity(spline).geometry.points()[0];
        let far = point(&mut s, Vec3::new(-20.0, 0.0, 0.0), false);
        let line = entity(&mut s, EntityGeometry::Line(LineEntity { start: far, end: joint }));
        let before = control_points(&s, spline);
        for (k, relation) in (1..).zip(continuities(&s, spline, line)) {
            let (after, _) = s.edit(&[relation]).expect("it continues the line");
            let points = control_points(&after, spline);
            let mut reach = 0.0;
            for j in 1..=k {
                reach += before[j].dist(before[j - 1]);
                let place = Vec3::new(reach, 0.0, 0.0);
                assert!(
                    points[j].dist(place) < 1e-6,
                    "{turned}, {k}: {:?} for {place:?}",
                    points[j]
                );
            }
            for j in k + 1..before.len() {
                assert!(points[j].dist(before[j]) < 1e-6, "{turned}, {k}: point {j} moves");
            }
        }
    }
}

#[test]
fn a_curvature_too_sharp_for_the_legs_of_a_spline_bends_it_at_its_end_alone() {
    // The other spline leaves the joint in a bend of a millimetre in radius: with a first leg as long as it was, the
    // point after it would lie 45 mm aside.
    let mut s = empty();
    let sharp = cubic(&mut s, &[(7.41, 9.9), (9.05, 15.84), (65.51, -38.37), (14.09, 30.41)]);
    let joint = s.entity(sharp).geometry.points()[0];
    let rest = [(3.38, 6.75), (-1.14, 3.12), (-6.22, -1.02)].map(|(x, y)| point(&mut s, Vec3::new(x, y, 0.0), false));
    let points = vec![rest[2], rest[1], rest[0], joint];
    let spline = entity(
        &mut s,
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree: 3,
            closed: false,
            knots: None,
        }),
    );
    s.add_legs(spline);
    let before = control_points(&s, spline);
    let length: f64 = before.windows(2).map(|pair| pair[0].dist(pair[1])).sum();
    let [_, second, third] = continuities(&s, spline, sharp);
    for relation in [second, third] {
        let (after, _) = s
            .edit(std::slice::from_ref(&relation))
            .expect("it continues the other one");
        let points = control_points(&after, spline);
        let bent: f64 = points.windows(2).map(|pair| pair[0].dist(pair[1])).sum();
        assert!(
            bent < 2.0 * length,
            "{relation:?}: a polygon of {bent} from one of {length}"
        );
    }
}

#[test]
fn a_spline_drawn_as_a_zigzag_runs_into_a_continuity_without_a_hook() {
    let mut s = empty();
    let spline = cubic(
        &mut s,
        &[(0.0, 0.0), (15.0, 8.0), (32.0, -10.0), (45.0, 14.0), (60.0, 5.0)],
    );
    let joint = s.entity(spline).geometry.points()[0];
    let [start, mid, center] =
        [(-40.0, 0.0), (-20.0, 8.0), (-20.0, -21.0)].map(|(x, y)| point(&mut s, Vec3::new(x, y, 0.0), false));
    let arc = entity(
        &mut s,
        EntityGeometry::Arc(ArcEntity {
            center,
            start,
            mid,
            end: joint,
        }),
    );
    for (order, continuity) in continuities(&s, arc, spline).into_iter().enumerate().skip(1) {
        let (related, _) = s.edit(&[continuity]).expect("a continuity of an arc and a spline");
        let polygon = control_points(&related, spline);
        let legs: Vec<Vec3> = polygon
            .windows(2)
            .map(|p| (p[1] - p[0]).normalized().expect("a leg"))
            .collect();
        // At the points it places the polygon turns by at most 45 degrees; the solve moves them a little.
        for corner in 1..=order {
            let cosine = legs[corner - 1].dot(legs[corner]);
            assert!(
                cosine > 0.7,
                "order {}: corner {corner} has the cosine {cosine}",
                order + 1
            );
        }
    }
}

#[test]
fn a_continuity_holds_as_well_by_the_lengths_the_curves_have_grown_to() {
    // Two curves of a millimetre are drawn out to a hundred times their size: the row of an order is scaled by a power
    // of the length, so what was met on the scale of the small ones is not on that of the large ones.
    const LARGER: f64 = 100.0;
    for order in 1..=3 {
        let mut s = empty();
        let places = [(0.0, 0.0), (0.2, 0.05), (0.5, 0.1), (0.7, 0.4), (0.8, 0.9), (0.7, 1.2)];
        let spline = cubic(&mut s, &places);
        let mut pairs = s.entity(spline).geometry.leg_pairs();
        pairs.push([point(&mut s, Vec3::new(-1.0, 0.1, 0.0), false), pairs[0][0]]);
        let [far, joint] = pairs[pairs.len() - 1];
        let line = entity(&mut s, EntityGeometry::Line(LineEntity { start: far, end: joint }));
        let name = |p: SketchPointId| named(&s.point(p).name);
        let mut edits = vec![continuities(&s, spline, line)[order - 1].clone()];
        edits.extend(pairs.iter().map(|&[a, b]| {
            dimension(ValueConstraint::PointPointDistance {
                a: name(a),
                b: name(b),
                value: LARGER * s.point(a).position.dist(s.point(b).position),
            })
        }));
        let (after, _) = s.edit(&edits).expect("drawn out");
        let (again, _) = after.edit(&[]).expect("it holds");
        for (id, p) in after.points() {
            let moved = again.point(id).position.dist(p.position);
            assert!(moved < 1e-4, "order {order}: solved again a point moves by {moved}");
        }
    }
}

#[test]
fn a_bridge_between_both_ends_of_one_curve_continues_it_at_each() {
    let levels = [Continuity::G1, Continuity::G2, Continuity::G3];
    let at = [(0.0, 0.0), (10.0, 25.0), (35.0, 30.0), (50.0, 0.0)];
    let points = at.map(|(x, y)| SketchEdit::AddPoint {
        position: Vec3::new(x, y, 0.0),
    });
    let arc = SketchEdit::AddShape {
        shape: Shape::ArcThrough {
            start: created(0, 0),
            end: created(3, 0),
            through: Vec3::new(25.0, 30.0, 0.0),
        },
        construction: false,
    };
    let spline = SketchEdit::AddEntity {
        geometry: EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: (0..4).map(|k| created(k, 0)).collect(),
            degree: 3,
            closed: false,
            knots: None,
        }),
        construction: false,
    };
    for curve in [arc, spline] {
        let (s, c) = empty().edit(&[&points[..], &[curve]].concat()).expect("solves");
        let curve = &c[4][0];
        for [from, to] in [[0, 3], [3, 0]] {
            let ends = [&c[from][0], &c[to][0]];
            for (first, second) in levels.into_iter().flat_map(|a| levels.map(|b| (a, b))) {
                let case = format!("{} from {from} with {first:?} and {second:?}", curve.to_text());
                let end = |k: usize, continuity| BridgeEnd {
                    curve: named(curve),
                    contact: BridgeContact::End(named(ends[k])),
                    continuity,
                    tension: 1.0,
                };
                let bridge = SketchEdit::Bridge {
                    ends: [end(0, first), end(1, second)],
                };
                let (bridged, made) = s.edit(&[bridge]).expect("bridges");
                for (_, p) in s.points() {
                    let moved = p.position.dist(position(&bridged, &p.name));
                    assert!(moved < 1e-9, "{case}: {:?} moved by {moved}", p.name);
                }
                let to = position(&bridged, ends[0]) + Vec3::new(4.0, -3.0, 0.0);
                let dragged = bridged.drag(ends[0], to).expect("drags");
                for (after, near) in [(&bridged, 1e-9), (&dragged, 1e-6)] {
                    for end in ends {
                        let open = bend(after, [&made[0][0], curve], end);
                        assert!(open < near, "{case}: open by {open} at {:?}", end);
                    }
                }
            }
        }
    }
}

#[test]
fn a_bridge_from_the_corner_of_two_lines_to_the_far_end_of_one_leaves_both_where_they_are() {
    for far in [Vec3::new(50.0, -80.0, 0.0), Vec3::new(-50.0, -80.0, 0.0)] {
        let points = [Vec3::ZERO, Vec3::new(100.0, 0.0, 0.0), far];
        let line = |end: usize| SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(0, 0),
                end: created(end, 0),
            }),
            construction: false,
        };
        let points = points.map(|position| SketchEdit::AddPoint { position });
        let (s, c) = empty()
            .edit(&[&points[..], &[line(1), line(2)]].concat())
            .expect("solves");
        // From the corner on from the second line, back to the first line at its far end.
        let (curves, ends) = ([&c[4][0], &c[3][0]], [&c[0][0], &c[1][0]]);
        for level in [Continuity::G1, Continuity::G2, Continuity::G3] {
            let (bridged, made) = s.edit(&[bridge_between(curves, ends, level)]).expect("bridges");
            for (_, p) in s.points() {
                assert!(p.position.dist(position(&bridged, &p.name)) < 1e-9, "{level:?}: moved");
            }
            for (curve, end) in curves.into_iter().zip(ends) {
                assert!(bend(&bridged, [&made[0][0], curve], end) < 1e-9, "{level:?}");
            }
        }
    }
}

#[test]
fn a_bridge_from_inside_a_curve_to_its_own_end_takes_g1_there_and_no_more() {
    let points = [(0.0, 0.0), (10.0, 25.0), (35.0, 30.0), (50.0, 0.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let (s, c) = {
        let points = points.map(|position| SketchEdit::AddPoint { position });
        let spline = SketchEdit::AddEntity {
            geometry: EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                points: (0..4).map(|k| created(k, 0)).collect(),
                degree: 3,
                closed: false,
                knots: None,
            }),
            construction: false,
        };
        empty().edit(&[&points[..], &[spline]].concat()).expect("solves")
    };
    let curve = &c[4][0];
    let bridge = |inside: Continuity, at_end: Continuity| {
        let end = |contact, continuity| BridgeEnd {
            curve: named(curve),
            contact,
            continuity,
            tension: 1.0,
        };
        let near = BridgeContact::Near {
            near: Vec3::new(15.0, 20.0, 0.0),
            flip: false,
        };
        SketchEdit::Bridge {
            ends: [end(near, inside), end(BridgeContact::End(named(&c[3][0])), at_end)],
        }
    };
    let (bridged, made) = s.edit(&[bridge(Continuity::G1, Continuity::G2)]).expect("bridges");
    for (_, p) in s.points() {
        assert!(p.position.dist(position(&bridged, &p.name)) < 1e-9, "moved");
    }
    assert!(bend(&bridged, [&made[0][0], curve], &c[3][0]) < 1e-9);
    // Inside, the tangent of the bridge is that of the curve at the contact.
    let place = position(&bridged, &made[0][1]);
    let tangents = [&made[0][0], curve].map(|name| {
        let of = bridged
            .entity_curve(entity_id(&bridged, name))
            .expect("a curve")
            .expect("a curve");
        let (t, away) = of.curve.project(place, of.t0, of.t1);
        assert!(away < 1e-9);
        of.curve.derivative(t).normalized().expect("regular")
    });
    assert!(tangents[0].cross(tangents[1]).length() < 1e-9);
    let refused = s.edit(&[bridge(Continuity::G2, Continuity::G1)]);
    assert_eq!(refused.err(), Some(SketchError::MeetsTwice(curve.clone())));
}

#[test]
fn a_spline_with_a_continuity_stays_where_it_is_when_it_is_cut_or_given_a_point_close_to_a_knot() {
    // A span as short as a millionth of the spline: its first control points lie closer to each other than a
    // curvature of the size of the spline can be told by.
    let places = [
        (0.0, 0.0),
        (-30.0, 10.0),
        (-60.0, -20.0),
        (-80.0, 30.0),
        (-120.0, 25.0),
        (-150.0, 60.0),
    ];
    let shared_by = |s: &Sketch, after: &Sketch, case: &str| {
        for (_, p) in s.points() {
            if let Ok(now) = after.point_id(&p.name) {
                let moved = after.point(now).position.dist(p.position);
                assert!(
                    moved < LINEAR_RESOLUTION,
                    "{case}: {} moves by {moved}",
                    p.name.to_text()
                );
            }
        }
    };
    for spatial in [false, true] {
        let mut s = match spatial {
            true => Sketch::new_spatial(sketch_name(), ground()),
            false => empty(),
        };
        let points: Vec<SketchPointId> = places
            .iter()
            .map(|&(x, y)| point(&mut s, Vec3::new(x, y, 0.0), spatial))
            .collect();
        let end = point(&mut s, Vec3::new(40.0, -10.0, 0.0), spatial);
        let start = points[0];
        let spline = entity(
            &mut s,
            EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                points,
                degree: 5,
                closed: false,
                knots: None,
            }),
        );
        let line = entity(&mut s, EntityGeometry::Line(LineEntity { start, end }));
        let [spline, line] = [spline, line].map(|e| s.entity(e).name.clone());
        let goes_on = G::G3 {
            curve_a: named(&spline),
            curve_b: named(&line),
        };
        let s = s.edit(&[condition(goes_on)]).expect("it bends").0;
        let near = |s: &Sketch, t: f64| {
            let id = s.entity_id(&spline).expect("the spline stays");
            s.entity_curve(id).expect("a curve").expect("a curve").curve.eval(t)
        };
        for share in [1e-3, 1e-4, 1e-5, 1e-6] {
            let case = format!("spatial {spatial}, {share}");
            // Close to the end that goes on into the line.
            let insert = |s: &Sketch, t: f64| SketchEdit::InsertSplinePoint {
                entity: named(&spline),
                near: near(s, t),
            };
            let after = s.edit(&[insert(&s, share)]).expect("a point close to the end").0;
            shared_by(&s, &after, &case);
            // Close to a knot inside: the pieces go on into each other with the same curvature.
            let knotted = s.edit(&[insert(&s, 0.5)]).expect("a point in the middle").0;
            for t in [0.5 - share, 0.5 + share] {
                let split = SketchEdit::Split {
                    entity: named(&spline),
                    at: SplitPlace::Nearest(near(&knotted, t)),
                };
                let after = knotted.edit(&[split]).expect("two pieces").0;
                shared_by(&knotted, &after, &case);
            }
        }
    }
}
