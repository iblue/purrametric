//! Tests of continuity at a common end with splines by control points: the rows against difference quotients for every
//! partner in the plane and in space, solved sketches whose curves then agree to the order asked, and the kinds
//! refused.

use std::sync::Arc;

use pm_geometry::{Circle, Curve, CurveEval, Frame};
use pm_naming::Name;
use pm_numerics::Vec3;

use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::edit::SketchEdit;
use crate::entity::{
    ArcEntity, ControlPointSplineEntity, EntityGeometry, FixedCurveEntity, InterpolatingSplineEntity, LineEntity,
};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::quantity::{binormal_curvature, binormal_curvature_change};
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
