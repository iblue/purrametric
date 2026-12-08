//! Tests of the points a sketch puts on objects outside it: held on a curve converted from one object, yielded from
//! one object, and the cases that put a point on nothing.

use std::sync::Arc;

use pm_geometric_algorithms::prelude::GeometricAlgorithmsCurve;
use pm_geometry::{Circle, Curve, CurveEval, Frame};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Vec3, cos, sin};

use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::derivation::{DerivationKind, Derived, DerivedEntity, DerivedKey};
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{EntityGeometry, FixedCurveEntity, LineEntity};
use crate::error::SketchError;
use crate::sketch::{Sketch, SketchSpace};
use crate::sources::PointOnSource;
use crate::test_support::{Mantle, SOLVED, condition, created, empty, ground, sketch_name};

/// The name of model object `number`, e.g. an edge.
fn model(number: u32) -> Name {
    Name::numbered(None, Token::Import, number)
}

/// A circle of radius 5 about the origin in the plane z = 0.
fn circle() -> Curve {
    Curve::Circle(Circle::new(ground(), 5.0))
}

/// The edit that converts `sources` together into what `derived` yields.
fn conversion(sources: &[Name], derived: Derived) -> SketchEdit {
    SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: sources
            .iter()
            .map(|s| Reference::restore(EntityKind::Edge, s.clone()))
            .collect(),
        construction: true,
        derived,
    }
}

/// The edit that converts `sources` together into a spatial sketch as the whole circle, a fixed curve without ends.
fn converted(sources: &[Name]) -> SketchEdit {
    let mut derived = Derived::in_space(SketchSpace::Spatial);
    derived.entity(
        DerivedKey::new(Token::Projected, sources.to_vec()),
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(circle()),
            t0: 0.0,
            t1: std::f64::consts::TAU,
            ends: None,
            on_faces: None,
        }),
    );
    conversion(sources, derived)
}

/// The edit that converts `sources` together into a spatial sketch as the part of the circle over [t0, t1], a fixed
/// curve with its ends, which are two points of the derivation.
fn converted_over(sources: &[Name], t0: f64, t1: f64) -> SketchEdit {
    let mut derived = Derived::in_space(SketchSpace::Spatial);
    let curve = circle();
    let start = derived.point(DerivedKey::new(Token::Start, sources.to_vec()), curve.eval(t0));
    let end = derived.point(DerivedKey::new(Token::End, sources.to_vec()), curve.eval(t1));
    derived.entity(
        DerivedKey::new(Token::Projected, sources.to_vec()),
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(curve),
            t0,
            t1,
            ends: Some([start, end]),
            on_faces: None,
        }),
    );
    conversion(sources, derived)
}

/// The edit that yields a point from `sources` together at `at` in a planar sketch, as where an edge pierces its plane.
fn pierced(sources: &[Name], at: Vec3) -> SketchEdit {
    let mut derived = Derived::in_space(SketchSpace::Planar);
    derived.point(DerivedKey::new(Token::Projected, sources.to_vec()), at);
    SketchEdit::AddDerivation {
        kind: DerivationKind::Intersection,
        sources: sources
            .iter()
            .map(|s| Reference::restore(EntityKind::Edge, s.clone()))
            .collect(),
        construction: true,
        derived,
    }
}

/// A new point at `at`.
fn point(at: Vec3) -> SketchEdit {
    SketchEdit::AddPoint { position: at }
}

/// The point `point` held on the curve `curve`.
fn on(point: SketchRef, curve: SketchRef) -> SketchEdit {
    condition(G::PointOnCurve { point, curve })
}

/// The solved spatial sketch of `edits`.
fn solved(edits: &[SketchEdit]) -> Sketch {
    Sketch::new_spatial(sketch_name(), ground())
        .edit(edits)
        .expect("solves")
        .0
}

#[test]
fn a_point_held_on_a_curve_converted_from_an_edge_lies_on_that_edge() {
    let s = solved(&[
        converted(&[model(1)]),
        point(Vec3::new(4.0, 3.5, 0.5)),
        on(created(1, 0), created(0, 1)),
    ]);
    let on = s.points_on_sources();
    assert_eq!(on.len(), 1, "{on:?}");
    assert_eq!(on[0].source, model(1));
    let at = s.point(on[0].point).position;
    assert!(circle().project(at, 0.0, std::f64::consts::TAU).1 < SOLVED, "{at:?}");
}

/// A quarter of the circle, from (5, 0) to (0, 5).
const QUARTER: f64 = std::f64::consts::FRAC_PI_2;

#[test]
fn every_condition_that_holds_a_point_on_a_converted_edge_puts_it_on_that_edge() {
    // A quarter of the circle with its two ends, which the derivation yields from the edge alone, and a point held on it
    // by a constraint of its own: the middle of the curve, the point a third along it; neither is `PointOnCurve`.
    let held = |holding: SketchEdit| {
        let s = solved(&[
            converted_over(&[model(1)], 0.0, QUARTER),
            point(Vec3::new(3.5, 3.5, 0.0)),
            holding,
        ]);
        let on = s.points_on_sources();
        assert_eq!(on.len(), 3, "the two ends and the held point: {on:?}");
        assert!(on.iter().all(|p| p.source == model(1)));
        // The points come sorted by ID: the ends of the derivation, then the point added by the edit.
        s.point(on[2].point).position
    };
    let middle = held(condition(G::Midpoint {
        point: created(1, 0),
        curve: created(0, 1),
    }));
    let expected = Vec3::new(5.0 * cos(QUARTER / 2.0), 5.0 * sin(QUARTER / 2.0), 0.0);
    assert!(middle.dist(expected) < SOLVED, "{middle:?}");
    let third = held(SketchEdit::AddConstraint {
        constraint: Constraint::Value(V::CurveFraction {
            point: created(1, 0),
            curve: created(0, 1),
            value: 1.0 / 3.0,
        }),
    });
    let expected = Vec3::new(5.0 * cos(QUARTER / 3.0), 5.0 * sin(QUARTER / 3.0), 0.0);
    assert!(third.dist(expected) < SOLVED, "{third:?}");
}

#[test]
fn the_middle_of_a_curve_converted_from_two_objects_together_lies_on_neither() {
    let s = solved(&[
        converted_over(&[model(1), model(2)], 0.0, QUARTER),
        point(Vec3::new(3.5, 3.5, 0.0)),
        condition(G::Midpoint {
            point: created(1, 0),
            curve: created(0, 1),
        }),
    ]);
    assert_eq!(s.points_on_sources(), Vec::<PointOnSource>::new());
}

#[test]
fn the_end_of_a_curve_held_on_a_converted_edge_lies_on_it() {
    // A line from (8, 0) to a point held on the circle: its end is the point held there; its start lies on nothing.
    let s = solved(&[
        converted(&[model(1)]),
        point(Vec3::new(8.0, 0.0, 0.0)),
        point(Vec3::new(4.0, 0.5, 0.0)),
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(1, 0),
                end: created(2, 0),
            }),
            construction: false,
        },
        on(created(2, 0), created(0, 1)),
    ]);
    let on = s.points_on_sources();
    assert_eq!(on.len(), 1, "{on:?}");
    let at = s.point(on[0].point).position;
    assert!((at.length() - 5.0).abs() < SOLVED, "{at:?}");
}

#[test]
fn a_point_yielded_from_one_object_lies_on_it_and_one_yielded_from_two_on_neither() {
    let planar = |edit: SketchEdit| empty().edit(&[edit]).expect("solves").0;
    let s = planar(pierced(&[model(1)], Vec3::new(5.0, 0.0, 0.0)));
    let on = s.points_on_sources();
    assert_eq!(on.len(), 1, "{on:?}");
    assert_eq!(on[0].source, model(1));
    let together = planar(pierced(&[model(1), model(2)], Vec3::new(5.0, 0.0, 0.0)));
    assert_eq!(together.points_on_sources(), Vec::<PointOnSource>::new());
}

#[test]
fn a_point_held_on_a_curve_converted_from_two_objects_together_lies_on_neither() {
    let s = solved(&[
        converted(&[model(1), model(2)]),
        point(Vec3::new(4.0, 3.5, 0.0)),
        on(created(1, 0), created(0, 1)),
    ]);
    assert_eq!(s.points_on_sources(), Vec::<PointOnSource>::new());
}

#[test]
fn a_point_only_near_a_converted_edge_lies_on_nothing() {
    // The point lies on the circle exactly, but the sketch does not hold it there.
    let s = solved(&[converted(&[model(1)]), point(circle().eval(0.7))]);
    assert_eq!(s.points_on_sources(), Vec::<PointOnSource>::new());
}

#[test]
fn a_point_held_on_two_curves_converted_from_one_edge_counts_once_and_the_points_come_sorted() {
    // Edge 1 converted twice (two derivations of one source), the point held on both; a second point on edge 2.
    let s = solved(&[
        converted(&[model(2)]),
        converted(&[model(1)]),
        converted(&[model(1)]),
        point(Vec3::new(0.0, 5.5, 0.0)),
        point(Vec3::new(3.0, 4.0, 0.0)),
        on(created(3, 0), created(1, 1)),
        on(created(3, 0), created(2, 1)),
        on(created(4, 0), created(0, 1)),
    ]);
    let on = s.points_on_sources();
    assert_eq!(on.len(), 2, "{on:?}");
    assert!(on[0].point < on[1].point);
    assert_eq!((on[0].source.clone(), on[1].source.clone()), (model(1), model(2)));
}

#[test]
fn a_sketch_on_faces_keeps_its_boundary_through_edits_and_its_content() {
    // The boundary as Faces yield it: one Edge between two points, named by the ends of a ring.
    let edge = model(1);
    let mut boundary = Derived::in_space(SketchSpace::Planar);
    let start = boundary.point(
        DerivedKey::new(Token::Start, vec![edge.clone()]),
        Vec3::new(-1.0, 0.0, 0.0),
    );
    let end = boundary.point(
        DerivedKey::new(Token::End, vec![edge.clone()]),
        Vec3::new(1.0, 0.0, 0.0),
    );
    boundary.entities.push(DerivedEntity {
        key: DerivedKey::new(Token::Projected, vec![edge]),
        geometry: EntityGeometry::Line(LineEntity { start, end }),
    });
    let sketch =
        Sketch::new_on_faces(sketch_name(), Frame::WORLD, Mantle::of(1.0), &boundary).expect("the boundary solves");
    let id = sketch.boundary().expect("a sketch on Faces has its boundary");
    let derivation = sketch.derivation(id);
    assert_eq!(derivation.kind, DerivationKind::Boundary);
    assert!(derivation.sources.is_empty());
    assert_eq!(sketch.entities().count(), 1);
    // Neither removed nor turned into another kind: the sketch keeps where its Faces end.
    let named = SketchRef::Name(derivation.name.clone());
    assert!(matches!(
        sketch.edit(&[SketchEdit::RemoveDerivation { derivation: named }]),
        Err(SketchError::Origin)
    ));
    // Read back from its content, the sketch knows its boundary again; a sketch in a plane has none.
    let again = Sketch::from_content(sketch_name(), Frame::WORLD, sketch.content()).expect("the content reads");
    let found = again.boundary().map(|id| again.derivation(id).name.clone());
    assert_eq!(found, Some(derivation.name.clone()));
    assert_eq!(empty().boundary(), None);
}

#[test]
#[should_panic(expected = "the boundary of a Surface Sketch is made with the sketch")]
fn a_boundary_is_not_added_by_an_edit() {
    let _ = empty().edit(&[SketchEdit::AddDerivation {
        kind: DerivationKind::Boundary,
        sources: Vec::new(),
        construction: false,
        derived: Derived::default(),
    }]);
}
