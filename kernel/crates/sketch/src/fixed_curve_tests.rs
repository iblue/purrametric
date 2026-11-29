//! Tests of the fixed curve: a point held on a curve taken as it is, in the plane and in space, and the edits that
//! take only what a derivation yields.

use std::sync::Arc;

use pm_geometric_algorithms::prelude::GeometricAlgorithmsCurve;
use pm_geometry::{Circle, CubicEnds, Curve, Ellipse, Frame, NurbsCurve};
use pm_numerics::{Vec3, Vector};

use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::edit::SketchEdit;
use crate::entity::{EntityGeometry, FixedCurveEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;
use crate::system::System;
use crate::test_support::{SOLVED, constrain, created, empty, entity, ground, sketch_name};

/// The step of the central difference quotients and how closely they match the rows: the error of the quotient is
/// of the order of the step squared times the third derivative, far below the bound for curves of radii near 1.
const STEP: f64 = 1e-6;
const QUOTIENT_ERROR: f64 = 1e-6;

/// A circle of radius 3 around (1, 2, 4), its plane tilted about x and y.
fn tilted_circle() -> Curve {
    let frame = Frame::new(Vec3::new(1.0, 2.0, 4.0), Vec3::new(0.3, -0.5, 1.0), Vec3::X).expect("a frame");
    Curve::Circle(Circle::new(frame, 3.0))
}

/// An ellipse in the plane z = 0 of the sketch, semi-axes 4 and 2 about (1, -1).
fn flat_ellipse() -> Curve {
    let frame = Frame::new(Vec3::new(1.0, -1.0, 0.0), Vec3::Z, Vec3::new(1.0, 0.5, 0.0)).expect("a frame");
    Curve::Ellipse(Ellipse::new(frame, 4.0, 2.0))
}

/// A closed fixed curve inserted into `s` as it is, without its derivation, which the solver does not need.
fn closed(s: &mut Sketch, curve: Curve) -> EntityId {
    let (t0, t1) = curve.defined_range(curve.period_start());
    entity(
        s,
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(curve),
            t0,
            t1,
            ends: None,
        }),
    )
}

/// The point `point` held on `curve` in `s`.
fn on(s: &mut Sketch, point: SketchPointId, curve: EntityId) {
    constrain(s, Constraint::Geometric(G::PointOnCurve { point, curve }));
}

/// Checks every row of the system of `s` against central difference quotients at its start.
fn assert_rows_match_quotients(s: &Sketch) {
    let system = System::new(s, s);
    let x = system.start();
    let (_, j) = system.evaluate(&x);
    for k in 0..system.unknowns() {
        let shifted = |d: f64| {
            let mut y = x.clone();
            y[k] += d;
            system.evaluate(&y).0
        };
        let (plus, minus): (Vector, Vector) = (shifted(STEP), shifted(-STEP));
        for row in 0..system.rows() {
            let numeric = (plus[row] - minus[row]) / (2.0 * STEP);
            assert!(
                (j[(row, k)] - numeric).abs() <= QUOTIENT_ERROR * (1.0 + numeric.abs()),
                "row {row}, unknown {k}: {} against {numeric}",
                j[(row, k)]
            );
        }
    }
}

#[test]
fn the_rows_of_a_point_on_a_fixed_curve_match_difference_quotients_in_the_plane_and_in_space() {
    let mut planar = empty();
    let p = planar.insert_point(Vec3::new(3.5, 2.0, 0.0)).0;
    let e = closed(&mut planar, flat_ellipse());
    on(&mut planar, p, e);
    assert_rows_match_quotients(&planar);
    // In space the point lies off the plane of the circle and off its axis: the foot turns with the tangent.
    let mut spatial = Sketch::new_spatial(sketch_name(), ground());
    let p = spatial.insert_point(Vec3::new(3.0, 4.5, 6.0)).0;
    let c = closed(&mut spatial, tilted_circle());
    on(&mut spatial, p, c);
    assert_rows_match_quotients(&spatial);
}

#[test]
fn a_point_on_a_fixed_curve_comes_to_lie_on_it_with_the_freedom_along_it() {
    for (mut s, at, curve) in [
        (empty(), Vec3::new(3.5, 2.0, 0.0), flat_ellipse()),
        (
            Sketch::new_spatial(sketch_name(), ground()),
            Vec3::new(3.0, 4.5, 6.0),
            tilted_circle(),
        ),
    ] {
        let dimension = s.dimension();
        let p = s.insert_point(at).0;
        let c = closed(&mut s, curve.clone());
        on(&mut s, p, c);
        let (solved, _) = s.edit(&[]).expect("solves");
        let q = solved.point(p).position;
        let (lo, hi) = curve.defined_range(curve.period_start());
        let (_, distance) = curve.project(q, lo, hi);
        assert!(distance < SOLVED, "{q:?} lies {distance} off the curve");
        assert_eq!(solved.analysis().degrees_of_freedom, 1, "in {dimension} dimensions");
    }
}

#[test]
fn beyond_the_end_of_an_open_fixed_curve_a_point_is_held_on_its_tangent() {
    // A B-spline from (2, 0) up and over to (-2, 0), leaving its start along y: beyond its start a point lies on
    // the tangent there, not on the continuation of its first polynomial piece.
    let points = [
        Vec3::new(2.0, 0.0, 0.0),
        Vec3::new(0.0, 2.0, 0.0),
        Vec3::new(-2.0, 0.0, 0.0),
    ];
    let along_y = CubicEnds::Open([Some(Vec3::new(0.0, 4.0, 0.0)), None]);
    let curve = Curve::Nurbs(Arc::new(
        NurbsCurve::interpolating(&[0.0, 0.5, 1.0], &points, along_y).expect("a regular spline"),
    ));
    let (t0, t1) = (0.0, 1.0);
    let mut s = empty();
    let p = s.insert_point(Vec3::new(2.3, -1.5, 0.0)).0;
    let c = entity(
        &mut s,
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(curve),
            t0,
            t1,
            ends: None,
        }),
    );
    on(&mut s, p, c);
    let (solved, _) = s.edit(&[]).expect("solves");
    let q = solved.point(p).position;
    assert!((q.x - 2.0).abs() < SOLVED && (q.y + 1.5).abs() < SOLVED, "{q:?}");
}

#[test]
fn a_fixed_curve_is_added_by_no_edit() {
    let curve = tilted_circle();
    let (t0, t1) = curve.defined_range(0.0);
    let edit = SketchEdit::AddEntity {
        geometry: EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(curve),
            t0,
            t1,
            ends: None,
        }),
        construction: false,
    };
    let _ = created(0, 0);
    assert!(matches!(
        Sketch::new_spatial(sketch_name(), ground()).edit(&[edit]),
        Err(SketchError::WrongEntityKind(_))
    ));
}
