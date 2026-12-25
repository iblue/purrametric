use pm_geometric_algorithms::prelude::GeometricAlgorithmsCurve;
use pm_geometry::{Continuity, CubicEnds, CurveEval};
use pm_naming::Name;

use crate::bridge::{BridgeContact, BridgeEnd};
use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::curve::EntityCurve;
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{ControlPointSplineEntity, EntityGeometry, InterpolatingSplineEntity, LineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;
use crate::test_support::{condition, constrain, dimension, empty, entity, line, named, point};

/// How far a place on a curve that is to be the old one may lie beside it, in mm.
const SAME: f64 = 1e-6;

/// A cubic by control points from the end of a line along x, with its legs: the sketch, the spline and the line.
fn by_control_points() -> (Sketch, EntityId, EntityId) {
    let mut s = empty();
    let places = [(0.0, 0.0), (10.0, 0.0), (20.0, 15.0), (35.0, 15.0), (45.0, 0.0)];
    let points: Vec<SketchPointId> = places.map(|(x, y)| point(&mut s, x, y)).to_vec();
    let far = point(&mut s, -30.0, 0.0);
    let straight = line(&mut s, far, points[0]);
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
    (s, spline, straight)
}

/// A spline through three points with handles at both ends, from the end of a line along x, with its legs: the sketch,
/// the spline and the line.
fn through_points() -> (Sketch, EntityId, EntityId) {
    let mut s = empty();
    let points: Vec<SketchPointId> = [(0.0, 0.0), (25.0, 12.0), (50.0, 0.0)]
        .map(|(x, y)| point(&mut s, x, y))
        .to_vec();
    let handles = [(8.0, 0.0), (45.0, 9.0)].map(|(x, y)| Some(point(&mut s, x, y)));
    let far = point(&mut s, -30.0, 0.0);
    let straight = line(&mut s, far, points[0]);
    let spline = entity(
        &mut s,
        EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points,
            ends: CubicEnds::Open(handles),
            nodes: None,
        }),
    );
    s.add_legs(spline);
    (s, spline, straight)
}

fn name(s: &Sketch, e: EntityId) -> SketchRef {
    named(&s.entity(e).name)
}

/// The leg of the spline `spline` at the end it shares with another curve, its first one.
fn first_leg(s: &Sketch, spline: EntityId) -> EntityId {
    let [end, far] = s.entity(spline).geometry.leg_pairs()[0];
    s.leg([end, far]).expect("the leg")
}

fn curve(s: &Sketch, e: EntityId) -> EntityCurve {
    s.entity_curve(e).expect("valid").expect("a curve")
}

/// Asserts that every one of the curves `pieces` of `after` lies on that of `spline` in `before`.
fn assert_on(before: &Sketch, spline: EntityId, after: &Sketch, pieces: &[EntityId]) {
    let old = curve(before, spline);
    for &piece in pieces {
        let new = curve(after, piece);
        for k in 0..=20 {
            let p = new.curve.eval(new.t0 + (new.t1 - new.t0) * f64::from(k) / 20.0);
            let away = old.curve.project(p, old.t0, old.t1).1;
            assert!(away < SAME, "{away} beside the old curve");
        }
    }
}

/// The splines of a sketch.
fn splines(s: &Sketch) -> Vec<EntityId> {
    let is_spline = |g: &EntityGeometry<SketchPointId>| {
        matches!(
            g,
            EntityGeometry::InterpolatingSpline(_) | EntityGeometry::ControlPointSpline(_)
        )
    };
    s.entities()
        .filter(|(_, e)| is_spline(&e.geometry))
        .map(|(id, _)| id)
        .collect()
}

/// The names of the constraints of a sketch.
fn constraints(s: &Sketch) -> Vec<Name> {
    s.constraints().map(|(_, c)| c.name.clone()).collect()
}

/// Every relation of direction between two curves that a spline by control points takes.
fn smooth(curve_a: SketchRef, curve_b: SketchRef) -> [G<SketchRef, SketchRef>; 3] {
    let (a, b) = (|| curve_a.clone(), || curve_b.clone());
    [
        G::Tangent {
            curve_a: a(),
            curve_b: b(),
        },
        G::CurvatureContinuous {
            curve_a: a(),
            curve_b: b(),
        },
        G::G3 {
            curve_a: a(),
            curve_b: b(),
        },
    ]
}

#[test]
fn a_spline_takes_no_relation_with_a_leg_of_its_own() {
    let (s, spline, _) = by_control_points();
    let pairs = s.entity(spline).geometry.leg_pairs();
    for pair in [pairs[0], pairs[pairs.len() - 1]] {
        let leg = s.leg(pair).expect("the leg");
        let refused = SketchError::WrongEntityKind(s.entity(leg).name.clone());
        let pair = [name(&s, spline), name(&s, leg)];
        for [a, b] in [pair.clone(), [pair[1].clone(), pair[0].clone()]] {
            for relation in smooth(a, b) {
                assert_eq!(s.edit(&[condition(relation)]).err(), Some(refused.clone()));
            }
        }
    }
}

#[test]
fn a_file_with_a_relation_of_a_spline_and_its_own_leg_opens() {
    let (mut s, spline, _) = by_control_points();
    let leg = first_leg(&s, spline);
    constrain(
        &mut s,
        Constraint::Geometric(G::Tangent {
            curve_a: spline,
            curve_b: leg,
        }),
    );
    let content = s.content();
    let read = Sketch::from_content(s.name().clone(), *s.frame(), content.clone()).expect("it opens");
    assert_eq!(read.content(), content);
}

