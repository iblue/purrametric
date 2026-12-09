//! Chains of curves for the tests of the tools that take Curves: lines, circles, arcs, ellipses and splines as
//! [`CurveChain`]s, and the distance of points from a chain.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_geometric_algorithms::PreparedCurve;
use pm_geometry::{ChainPiece, Circle, CubicEnds, Curve, CurveChain, Ellipse, Frame, KnotVector, Line, NurbsCurve};
use pm_numerics::{Vec3, sqrt};

/// A frame at `origin` with the axis `z` and an x axis chosen across it.
pub(crate) fn frame_at(origin: Vec3, z: Vec3) -> Frame {
    let hint = if z.cross(Vec3::X).length() > 0.5 {
        Vec3::X
    } else {
        Vec3::Y
    };
    Frame::new(origin, z, hint).expect("a frame across its hint")
}

/// A straight chain of one piece from `from` to `to`.
pub(crate) fn line(from: Vec3, to: Vec3) -> CurveChain {
    CurveChain::new(vec![line_piece(from, to)], false)
}

/// The piece of a line from `from` to `to`.
pub(crate) fn line_piece(from: Vec3, to: Vec3) -> ChainPiece {
    let direction = (to - from).normalized().expect("two points apart");
    ChainPiece::new(Curve::Line(Line::new(from, direction)), 0.0, from.dist(to), false)
}

/// The closed chain of one circle of `radius` about `centre` in the plane with the normal `normal`, counter-clockwise
/// seen from the normal, from the x axis of the frame [`frame_at`] makes.
pub(crate) fn circle(centre: Vec3, normal: Vec3, radius: f64) -> CurveChain {
    let circle = Circle::new(frame_at(centre, normal), radius);
    CurveChain::new(vec![ChainPiece::new(Curve::Circle(circle), 0.0, TAU, false)], true)
}

/// The open arc of a circle from the angle `from` to the angle `to`, in radians.
pub(crate) fn arc(centre: Vec3, normal: Vec3, radius: f64, from: f64, to: f64) -> CurveChain {
    let circle = Circle::new(frame_at(centre, normal), radius);
    CurveChain::new(vec![ChainPiece::new(Curve::Circle(circle), from, to, false)], false)
}

/// The closed chain of an ellipse with the semi-axes `major` and `minor` about `centre`, in the plane with `normal`.
pub(crate) fn ellipse(centre: Vec3, normal: Vec3, major: f64, minor: f64) -> CurveChain {
    let ellipse = Ellipse::new(frame_at(centre, normal), major, minor);
    CurveChain::new(vec![ChainPiece::new(Curve::Ellipse(ellipse), 0.0, TAU, false)], true)
}

/// The quarter of the circle of radius 2 about (2, 0, 0) in the plane y = 0 from the origin up to (2, 0, 2): as a
/// rational quadratic NURBS curve and as a circle, in this order.
pub(crate) fn quarter_rational_and_circle() -> (CurveChain, CurveChain) {
    let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots");
    let points = vec![Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0), Vec3::new(2.0, 0.0, 2.0)];
    let weights = vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0];
    let rational = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, weights).expect("a curve"),
    ));
    let frame = Frame::new(Vec3::new(2.0, 0.0, 0.0), Vec3::Y, -Vec3::X).expect("a frame");
    let circle = Curve::Circle(Circle::new(frame, 2.0));
    (
        CurveChain::new(vec![ChainPiece::new(rational, 0.0, 1.0, false)], false),
        CurveChain::new(vec![ChainPiece::new(circle, 0.0, PI / 2.0, false)], false),
    )
}

/// The two cages have the same elements, their vertices within `tol` of each other.
pub(crate) fn assert_same_cage_within(a: &crate::Cage, b: &crate::Cage, tol: f64) {
    let (a, b) = (
        crate::ops_test_support::snapshot(a),
        crate::ops_test_support::snapshot(b),
    );
    assert_eq!((&a.edges, &a.faces), (&b.edges, &b.faces));
    assert_eq!(a.vertices.len(), b.vertices.len());
    for (u, v) in a.vertices.iter().zip(&b.vertices) {
        assert_eq!((u.0, u.2, u.3), (v.0, v.2, v.3));
        assert!(u.1.dist(v.1) < tol, "vertex {}: {:?} against {:?}", u.0, u.1, v.1);
    }
}

/// The open chain of the cubic spline through `points`, natural at its ends, as a NURBS curve.
pub(crate) fn spline(points: &[Vec3]) -> CurveChain {
    let nodes: Vec<f64> = (0..points.len()).map(|i| i as f64).collect();
    let curve = NurbsCurve::interpolating(&nodes, points, CubicEnds::Open([None, None])).expect("a regular spline");
    CurveChain::new(
        vec![ChainPiece::new(
            Curve::Nurbs(Arc::new(curve)),
            0.0,
            (points.len() - 1) as f64,
            false,
        )],
        false,
    )
}

/// The open chain of a line of length `length` from the origin along x, then a quarter circle of radius `radius` that
/// leaves it tangentially and turns towards +y.
pub(crate) fn line_then_arc(length: f64, radius: f64) -> CurveChain {
    let first = line_piece(Vec3::ZERO, Vec3::new(length, 0.0, 0.0));
    let frame = Frame::new(Vec3::new(length, radius, 0.0), Vec3::Z, -Vec3::Y).expect("a frame");
    let second = ChainPiece::new(Curve::Circle(Circle::new(frame, radius)), 0.0, PI / 2.0, false);
    CurveChain::new(vec![first, second], false)
}

/// The open chain of a line of length `length` along x, then a line of the same length along y: a corner between them.
pub(crate) fn corner(length: f64) -> CurveChain {
    let a = line_piece(Vec3::ZERO, Vec3::new(length, 0.0, 0.0));
    let b = line_piece(Vec3::new(length, 0.0, 0.0), Vec3::new(length, length, 0.0));
    CurveChain::new(vec![a, b], false)
}

/// The distance of `point` from the chain.
pub(crate) fn distance_to(chain: &CurveChain, point: Vec3) -> f64 {
    chain
        .pieces()
        .iter()
        .map(|piece| PreparedCurve::new(&piece.curve, piece.t0, piece.t1).project(point).1)
        .fold(f64::INFINITY, f64::min)
}

/// The point of the uniform cubic B-spline of the control points `points` between the knots `i` and `i + 1` at the
/// fraction `s` of the span: a cycle of points if `closed`, else a run with its end points on the curve (the phantom
/// points 2 P₀ − P₁ and 2 Pₙ − Pₙ₋₁ beyond them).
pub(crate) fn spline_point(points: &[Vec3], closed: bool, i: usize, s: f64) -> Vec3 {
    let n = points.len();
    let at = |k: isize| -> Vec3 {
        if closed {
            points[k.rem_euclid(n as isize) as usize]
        } else if k < 0 {
            points[0] * 2.0 - points[1]
        } else if k as usize >= n {
            points[n - 1] * 2.0 - points[n - 2]
        } else {
            points[k as usize]
        }
    };
    let i = i as isize;
    let (p0, p1, p2, p3) = (at(i - 1), at(i), at(i + 1), at(i + 2));
    let b0 = (1.0 - s) * (1.0 - s) * (1.0 - s) / 6.0;
    let b1 = (3.0 * s * s * s - 6.0 * s * s + 4.0) / 6.0;
    let b2 = (-3.0 * s * s * s + 3.0 * s * s + 3.0 * s + 1.0) / 6.0;
    let b3 = s * s * s / 6.0;
    p0 * b0 + p1 * b1 + p2 * b2 + p3 * b3
}

/// The distance of a point from the z axis.
pub(crate) fn radius_of(point: Vec3) -> f64 {
    sqrt(point.x * point.x + point.y * point.y)
}

/// How many points of every sharp edge of the complex the tests measure: the ends, and 127 between.
const EDGE_SAMPLES: usize = 129;

/// The result of an operation that must succeed, with the invariants of the cage and the conversion of its surface checked.
pub(crate) fn built(cage: &crate::Cage, op: crate::CageOp) -> crate::Applied {
    let applied = match cage.apply(&op, &crate::NoGeometry) {
        Ok(applied) => applied,
        Err(error) => panic!("the operation {op:?} failed: {error:?}"),
    };
    assert_eq!(applied.cage.check(), Ok(()), "{op:?}");
    let layout = applied
        .cage
        .layout(crate::SubdFaces::Merged)
        .expect("the cage has a layout");
    layout
        .surface(&applied.cage.positions())
        .expect("the cage has a surface");
    applied
}

/// The limit point of every vertex of a cage, by the dense index of the vertex.
pub(crate) fn limits(cage: &crate::Cage) -> Vec<Vec3> {
    crate::ops_surface_tests::limit_points(cage)
}

/// The points of the sharp edges of the surface of a cage (its boundaries and creases): [`EDGE_SAMPLES`] on each edge of
/// the complex.
pub(crate) fn sharp_edge_points(cage: &crate::Cage) -> Vec<Vec3> {
    let layout = cage.layout(crate::SubdFaces::Merged).expect("the cage has a layout");
    let complex = layout.surface(&cage.positions()).expect("the cage has a surface");
    let mut points = Vec::new();
    for edge in complex.edges().iter().filter(|e| e.sharp) {
        for k in 0..EDGE_SAMPLES {
            let t = edge.range.at_fraction(k as f64 / (EDGE_SAMPLES - 1) as f64);
            points.push(pm_geometry::CurveEval::eval(&edge.curve, t));
        }
    }
    points
}

/// The largest distance of a point of `points` from the nearest of the chains.
pub(crate) fn farthest_from(points: &[Vec3], chains: &[CurveChain]) -> f64 {
    points
        .iter()
        .map(|&p| chains.iter().map(|c| distance_to(c, p)).fold(f64::INFINITY, f64::min))
        .fold(0.0, f64::max)
}
