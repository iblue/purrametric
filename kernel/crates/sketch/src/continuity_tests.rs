//! Tests of continuity at a common end with splines by control points: the rows against difference quotients for every
//! partner in the plane and in space, solved sketches whose curves then agree to the order asked, and the kinds
//! refused.

use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Circle, Continuity, Curve, CurveEval, Frame};
use pm_naming::Name;
use pm_numerics::Vec3;

use crate::bridge::{BridgeContact, BridgeEnd};
use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::edit::SketchEdit;
use crate::entity::{
    ArcEntity, ControlPointSplineEntity, EntityGeometry, FixedCurveEntity, InterpolatingSplineEntity, LineEntity,
};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::quantity::{binormal_curvature, binormal_curvature_change};
use crate::shape::Shape;
use crate::sketch::Sketch;
use crate::test_support::{
    assert_rows_match_quotients, condition, constrain, created, empty, entity, ground, named, sketch_name,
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
        Some(SketchError::WrongEntityKind(through.clone()))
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
