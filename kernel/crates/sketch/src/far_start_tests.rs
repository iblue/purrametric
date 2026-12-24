//! Relations of free geometry to geometry that is held, from starts far away: what is reported as solved is a solution,
//! measured on the positions alone, without the equations.

use std::sync::Arc;

use pm_geometry::{Circle, Curve, CurveEval, Frame};
use pm_numerics::Vec3;

use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::edit::SketchEdit;
use crate::entity::{EntityGeometry, FixedCurveEntity};
use crate::shape::Shape;
use crate::sketch::Sketch;
use crate::test_support::{build, condition, constrain, created, entity, ground, sketch_name};

/// How far a relation may be off where it is measured, in mm: above what the solver leaves over the extent of a case.
const HELD: f64 = 1e-6;

#[test]
fn a_point_far_below_a_circle_in_space_comes_to_lie_on_it() {
    // The tangent at the foot of the point turns by an eighth of a turn and more on the way: whatever the direction
    // across it, the error along the axis of the circle stays in the equations.
    let center = Vec3::new(15.0, 5.0, 20.0);
    let places = [-60.0, -25.0, -10.0, 3.0, 15.0, 22.0, 40.0];
    for x in places {
        for y in places {
            for z in [-15.0, 0.0, 10.0, 19.0, 25.0] {
                let start = Vec3::new(x, y - 10.5, z);
                let mut s = Sketch::new_spatial(sketch_name(), ground());
                let point = s.insert_point(start).0;
                let frame = Frame::new(center, Vec3::Z, Vec3::X).expect("a frame");
                let curve = entity(
                    &mut s,
                    EntityGeometry::FixedCurve(FixedCurveEntity {
                        curve: Arc::new(Curve::Circle(Circle::new(frame, 8.0))),
                        t0: 0.0,
                        t1: std::f64::consts::TAU,
                        ends: None,
                        on_faces: None,
                    }),
                );
                constrain(&mut s, Constraint::Geometric(G::PointOnCurve { point, curve }));
                let (solved, _) = s.edit(&[]).expect("solves");
                let at = solved.point(point).position;
                let way = (start - center).xy().normalized().expect("a start beside the axis") * 8.0;
                assert!(
                    at.dist(center + way.with_z(0.0)) < 1e-4,
                    "from {start:?} to {at:?}, not the nearest place"
                );
                assert_eq!(solved.analysis().degrees_of_freedom, 1);
            }
        }
    }
}

#[test]
fn the_middle_of_a_free_arc_goes_to_a_held_point_wherever_that_is() {
    for (x, y) in [(30.0, 20.0), (24.0, -10.0), (0.0, 0.0), (-400.0, 300.0)] {
        let at = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let (s, names) = build(&[
            SketchEdit::AddPoint {
                position: at(20.0, -8.0),
            },
            SketchEdit::AddPoint {
                position: at(26.0, -10.0),
            },
            SketchEdit::AddShape {
                shape: Shape::ArcThrough {
                    start: created(0, 0),
                    end: created(1, 0),
                    through: at(23.0, -14.0),
                },
                construction: false,
            },
            SketchEdit::AddPoint { position: at(x, y) },
            condition(G::Fix { point: created(3, 0) }),
            condition(G::Midpoint {
                point: created(3, 0),
                curve: created(2, 0),
            }),
        ]);
        let arc = s.entity_id(&names[2][0]).expect("the arc");
        let c = s.entity_curve(arc).expect("a valid arc").expect("an arc");
        let middle = c.curve.eval((c.t0 + c.t1) / 2.0);
        assert!(middle.dist(at(x, y)) < HELD, "at ({x}, {y}): {middle:?}");
        assert_eq!(s.analysis().degrees_of_freedom, 3, "at ({x}, {y})");
    }
}
