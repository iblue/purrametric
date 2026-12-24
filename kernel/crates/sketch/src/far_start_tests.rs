//! Relations of free geometry to geometry that is held, from starts far away: what is reported as solved is a solution,
//! measured on the positions alone, without the equations.

use std::sync::Arc;

use pm_geometry::{Circle, Curve, Frame};
use pm_numerics::Vec3;

use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::entity::{EntityGeometry, FixedCurveEntity};
use crate::sketch::Sketch;
use crate::test_support::{constrain, entity, ground, sketch_name};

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
