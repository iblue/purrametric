//! Curves that run on in one another while a dimension makes them larger ([`Sketch::turned_back`]).

use pm_geometry::{CubicEnds, CurveEval};
use pm_numerics::{Vec3, sin_cos};

use crate::constraint::{GeometricConstraint as G, ValueConstraint as V};
use crate::entity::{ControlPointSplineEntity, EntityGeometry, InterpolatingSplineEntity, LineEntity};
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;
use crate::test_support::{condition, dimension, empty, entity, line, named, point};

/// The least cosine between two directions that are the same: they differ by less than 0.1 degrees.
const ALONG: f64 = 0.999_998;

/// What a dimensioned line from the left runs on into.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Next {
    /// A cubic by control points.
    ControlPoints,
    /// A spline through points with a handle.
    ThroughPoints,
    /// A short line, with a long one beside it at the joint.
    Line,
}

/// A line to a joint and a curve that leaves the joint about along it, with a first leg a fifth as long as the line,
/// turned about the joint by `turned` against each other.
///
/// # Returns
/// The far end of the line, the joint, the end that is dimensioned against the joint, the line, the curve, and the
/// line that is the direction of the curve at the joint where a relation goes to that.
fn drawn(next: Next, turned: f64) -> (Sketch, [SketchPointId; 3], [EntityId; 3]) {
    let mut s = empty();
    let (sin, cos) = sin_cos(turned);
    let far = point(&mut s, -cos - 0.1 * sin, -sin + 0.1 * cos);
    let mut at =
        |places: &[(f64, f64)]| -> Vec<SketchPointId> { places.iter().map(|&(x, y)| point(&mut s, x, y)).collect() };
    let (joint, end, geometry, handle) = match next {
        Next::ControlPoints => {
            let points = at(&[(0.0, 0.0), (0.2, 0.05), (0.5, 0.1), (0.7, 0.4), (0.8, 0.9), (0.7, 1.2)]);
            let spline = ControlPointSplineEntity {
                points: points.clone(),
                degree: 3,
                closed: false,
                knots: None,
            };
            (points[0], points[5], EntityGeometry::ControlPointSpline(spline), None)
        }
        Next::ThroughPoints => {
            let points = at(&[(0.0, 0.0), (0.5, 0.2), (0.7, 1.2), (0.2, 0.05)]);
            let spline = InterpolatingSplineEntity {
                points: points[..3].to_vec(),
                ends: CubicEnds::Open([Some(points[3]), None]),
                nodes: None,
            };
            (points[0], points[2], EntityGeometry::InterpolatingSpline(spline), None)
        }
        Next::Line => {
            let points = at(&[(0.0, 0.0), (0.7, 1.2), (0.2, 0.05)]);
            let long = LineEntity {
                start: points[0],
                end: points[1],
            };
            (points[0], points[1], EntityGeometry::Line(long), Some(points[2]))
        }
    };
    let curve = entity(&mut s, geometry);
    s.add_legs(curve);
    let into = line(&mut s, far, joint);
    let (curve, direction) = match (next, handle) {
        (Next::ControlPoints, _) => (curve, curve),
        (Next::ThroughPoints, _) => (curve, s.legs_of(curve)[0]),
        (Next::Line, handle) => {
            let short = line(&mut s, joint, handle.expect("the short line has an end"));
            (short, short)
        }
    };
    (s, [far, joint, end], [into, curve, direction])
}

/// The cosine of the angle by which the curve turns from the end of the line at the point both have.
fn cosine_at_the_joint(s: &Sketch, into: EntityId, curve: EntityId) -> f64 {
    let direction = |e: EntityId, at_end: bool| -> Vec3 {
        let c = s.entity_curve(e).expect("a regular curve").expect("a curve");
        let t = if at_end { c.t1 } else { c.t0 };
        c.curve.derivative(t).normalized().expect("a direction")
    };
    direction(into, true).dot(direction(curve, false))
}

/// The curves of `next` run on in one another in the order `order`; then the line and the distance of the ends of the
/// curve are dimensioned `factor` times as large. The curves still run on, not back in a cusp.
fn assert_run_on(next: Next, order: usize, factor: f64, turned: f64) {
    let case = format!("{next:?} of order {order}, {factor} times as large, turned by {turned}");
    let (s, [far, joint, end], [into, curve, direction]) = drawn(next, turned);
    let name = |e: EntityId| named(&s.entity(e).name);
    let (curve_a, curve_b) = (name(into), name(direction));
    let relation = match order {
        1 => G::Tangent { curve_a, curve_b },
        2 => G::CurvatureContinuous { curve_a, curve_b },
        _ => G::G3 { curve_a, curve_b },
    };
    let (s, _) = s
        .edit(&[condition(relation)])
        .expect("two curves that nearly run on in one another");
    assert!(cosine_at_the_joint(&s, into, curve) > ALONG, "{case}: as related");

    let distance = |s: &Sketch, [a, b]: [SketchPointId; 2]| s.point(a).position.dist(s.point(b).position);
    let lengths = [[far, joint], [joint, end]];
    let larger = lengths.map(|ends| {
        dimension(V::PointPointDistance {
            a: named(&s.point(ends[0]).name),
            b: named(&s.point(ends[1]).name),
            value: factor * distance(&s, ends),
        })
    });
    let (after, _) = s.edit(&larger).unwrap_or_else(|e| panic!("{case}: {e:?}"));
    let cosine = cosine_at_the_joint(&after, into, curve);
    assert!(
        cosine > ALONG,
        "{case}: the curve leaves the line with a cosine of {cosine}"
    );
    for ends in lengths {
        let (is, asked) = (distance(&after, ends), factor * distance(&s, ends));
        assert!(
            (is - asked).abs() < 1e-6,
            "{case}: a length of {is} in place of {asked}"
        );
    }
}

#[test]
fn curves_that_run_on_in_one_another_do_so_when_dimensions_make_them_larger() {
    for turned in [0.0, 0.7, 2.0] {
        for factor in [1.2, 1.5, 2.0, 3.0, 5.0, 10.0] {
            for order in 1..=3 {
                assert_run_on(Next::ControlPoints, order, factor, turned);
            }
            // The leg of a spline through points and a line take the direction alone.
            assert_run_on(Next::ThroughPoints, 1, factor, turned);
            assert_run_on(Next::Line, 1, factor, turned);
        }
    }
}
