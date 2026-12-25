//! Tests of the fixed curve: a point held on a curve taken as it is, in the plane and in space, tangency with it at a
//! point on it, the middle of a curve, and the edits that take only what a derivation yields.

use std::sync::Arc;

use pm_geometric_algorithms::prelude::GeometricAlgorithmsCurve;
use pm_geometry::{Circle, CubicEnds, Curve, Ellipse, Frame, NurbsCurve};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, cos, sin, sqrt};

use pm_geometry::CurveEval;
use pm_naming::{EntityKind, Name, Reference, Token};

use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{
    ArcEntity, CircleEntity, EntityGeometry, FixedCurveEntity, InterpolatingSplineEntity, LineEntity, MIDDLE_SHARE,
};
use crate::error::SketchError;
use crate::id::{EntityId, SketchObject, SketchPointId};
use crate::sketch::Sketch;
use crate::sketch::SketchSpace;
use crate::test_support::{
    SOLVED, assert_rows_match_quotients, condition, constrain, created, dimension, empty, entity, ground, named,
    position, sketch_name,
};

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
            on_faces: None,
        }),
    )
}

/// The point `point` held on `curve` in `s`.
fn on(s: &mut Sketch, point: SketchPointId, curve: EntityId) {
    constrain(s, Constraint::Geometric(G::PointOnCurve { point, curve }));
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
            on_faces: None,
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
            on_faces: None,
        }),
        construction: false,
    };
    let _ = created(0, 0);
    assert!(matches!(
        Sketch::new_spatial(sketch_name(), ground()).edit(&[edit]),
        Err(SketchError::WrongEntityKind(_))
    ));
}

/// The name of model object `number`.
fn model(number: u32) -> Name {
    Name::numbered(None, Token::Import, number)
}

/// The edit that converts edge 1 of the model as a quarter of the tilted circle, from 0 to π/2: a fixed curve with
/// its ends; the batch creates the derivation, the curve, then the points at its start and its end.
fn quarter() -> SketchEdit {
    let curve = tilted_circle();
    let mut derived = Derived::in_space(SketchSpace::Spatial);
    let key = |role| DerivedKey::new(role, vec![model(1)]);
    let start = derived.point(key(Token::Start), curve.eval(0.0));
    let end = derived.point(key(Token::End), curve.eval(std::f64::consts::FRAC_PI_2));
    derived.entity(
        key(Token::Projected),
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(curve),
            t0: 0.0,
            t1: std::f64::consts::FRAC_PI_2,
            ends: Some([start, end]),
            on_faces: None,
        }),
    );
    SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![Reference::restore(EntityKind::Edge, model(1))],
        construction: false,
        derived,
    }
}

/// A reference to the point at the start of the quarter of [`quarter`] as edit 0 creates it.
const QUARTER_START: SketchRef = SketchRef::Created { edit: 0, index: 2 };
const QUARTER: SketchRef = SketchRef::Created { edit: 0, index: 1 };

#[test]
fn a_line_from_the_end_of_a_fixed_curve_runs_along_its_tangent_there() {
    let edits = vec![
        quarter(),
        SketchEdit::AddPoint {
            position: Vec3::new(9.0, -3.0, 2.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: QUARTER_START,
                end: created(1, 0),
            }),
            construction: false,
        },
        condition(G::Tangent {
            curve_a: created(2, 0),
            curve_b: QUARTER,
        }),
    ];
    let (s, c) = Sketch::new_spatial(sketch_name(), ground())
        .edit(&edits)
        .expect("solves");
    let start = tilted_circle().eval(0.0);
    let tangent = tilted_circle().derivatives(0.0, 1).at(1);
    let along = position(&s, &c[1][0]) - start;
    assert!(
        along.cross(tangent).length() < SOLVED * along.length() * tangent.length(),
        "{along:?}"
    );
    // The end point keeps one freedom along the tangent: three coordinates less the two across it.
    assert_eq!(s.analysis().degrees_of_freedom, 1);
}

#[test]
fn an_arc_from_the_end_of_a_fixed_curve_leaves_it_along_its_tangent_in_its_plane() {
    let edits = vec![
        quarter(),
        SketchEdit::AddPoint {
            position: Vec3::new(6.0, 0.0, 4.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(6.0, 2.0, 5.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(7.5, 4.0, 4.5),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Arc(ArcEntity {
                center: created(1, 0),
                start: QUARTER_START,
                mid: created(2, 0),
                end: created(3, 0),
            }),
            construction: false,
        },
        condition(G::Tangent {
            curve_a: QUARTER,
            curve_b: created(4, 0),
        }),
    ];
    let (s, c) = Sketch::new_spatial(sketch_name(), ground())
        .edit(&edits)
        .expect("solves");
    let start = tilted_circle().eval(0.0);
    let tangent = tilted_circle().derivatives(0.0, 1).at(1);
    let (center, mid, end) = (position(&s, &c[1][0]), position(&s, &c[2][0]), position(&s, &c[3][0]));
    assert!(
        (start - center).dot(tangent).abs() < SOLVED,
        "the radius across the tangent"
    );
    let normal = (mid - start).cross(end - start);
    assert!(
        normal.dot(tangent).abs() < SOLVED * normal.length(),
        "the tangent in the plane of the arc"
    );
}

/// An open fixed curve inserted into `s` as it is over [t0, t1], without ends of its own and without its derivation.
fn open(s: &mut Sketch, curve: Curve, t0: f64, t1: f64) -> EntityId {
    entity(
        s,
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(curve),
            t0,
            t1,
            ends: None,
            on_faces: None,
        }),
    )
}

/// A B-spline in the plane z = 0 from (-6, 0) over (-2, 3) and (3, -1) to (7, 2), over [0, 1]: its tangent turns one
/// way and then the other.
fn flat_wave() -> Curve {
    let points = [
        Vec3::new(-6.0, 0.0, 0.0),
        Vec3::new(-2.0, 3.0, 0.0),
        Vec3::new(3.0, -1.0, 0.0),
        Vec3::new(7.0, 2.0, 0.0),
    ];
    Curve::Nurbs(Arc::new(
        NurbsCurve::interpolating(&[0.0, 0.3, 0.7, 1.0], &points, CubicEnds::Open([None, None]))
            .expect("a regular spline"),
    ))
}

/// The same wave lifted out of every plane: its points at the heights 1, -2, 4 and 0.
fn wave_in_space() -> Curve {
    let points = [
        Vec3::new(-6.0, 0.0, 1.0),
        Vec3::new(-2.0, 3.0, -2.0),
        Vec3::new(3.0, -1.0, 4.0),
        Vec3::new(7.0, 2.0, 0.0),
    ];
    Curve::Nurbs(Arc::new(
        NurbsCurve::interpolating(&[0.0, 0.3, 0.7, 1.0], &points, CubicEnds::Open([None, None]))
            .expect("a regular spline"),
    ))
}

/// The unit tangent of `curve` over [0, 1] at the foot of `at`.
fn tangent_at_foot(curve: &Curve, at: Vec3) -> Vec3 {
    let (t, _) = curve.project(at, 0.0, 1.0);
    let d = curve.derivatives(t, 1).at(1);
    d * (1.0 / d.length())
}

#[test]
fn the_rows_of_a_tangency_at_a_point_held_on_a_fixed_curve_match_difference_quotients() {
    // A line whose start is held on the wave away from its ends, a little off it: the tangent of the wave at the foot
    // of the start turns as the start moves along it, which the rows of the tangency take into account.
    let mut planar = empty();
    let start = planar.insert_point(Vec3::new(0.4, 1.3, 0.0)).0;
    let end = planar.insert_point(Vec3::new(4.0, 3.0, 0.0)).0;
    let line = entity(&mut planar, EntityGeometry::Line(LineEntity { start, end }));
    let wave = open(&mut planar, flat_wave(), 0.0, 1.0);
    on(&mut planar, start, wave);
    constrain(
        &mut planar,
        Constraint::Geometric(G::Tangent {
            curve_a: line,
            curve_b: wave,
        }),
    );
    assert_rows_match_quotients(&planar);
    // In space the tangency has two rows, and an arc takes the tangent as well: its radius across it, and the tangent
    // in its plane.
    let mut spatial = Sketch::new_spatial(sketch_name(), ground());
    let start = spatial.insert_point(Vec3::new(0.4, 1.3, 0.8)).0;
    let end = spatial.insert_point(Vec3::new(4.0, 3.0, 2.0)).0;
    let line = entity(&mut spatial, EntityGeometry::Line(LineEntity { start, end }));
    let wave = open(&mut spatial, wave_in_space(), 0.0, 1.0);
    on(&mut spatial, start, wave);
    constrain(
        &mut spatial,
        Constraint::Geometric(G::Tangent {
            curve_a: wave,
            curve_b: line,
        }),
    );
    let center = spatial.insert_point(Vec3::new(1.0, -2.0, 3.0)).0;
    let mid = spatial.insert_point(Vec3::new(3.5, 0.0, 3.0)).0;
    let far = spatial.insert_point(Vec3::new(4.0, -3.0, 4.0)).0;
    let arc = entity(
        &mut spatial,
        EntityGeometry::Arc(ArcEntity {
            center,
            start,
            mid,
            end: far,
        }),
    );
    constrain(
        &mut spatial,
        Constraint::Geometric(G::Tangent {
            curve_a: arc,
            curve_b: wave,
        }),
    );
    assert_rows_match_quotients(&spatial);
}

#[test]
fn a_line_whose_end_is_held_on_a_fixed_curve_is_tangent_to_it_there_wherever_the_end_goes() {
    for (sketch, curve, from, to) in [
        (empty(), flat_wave(), Vec3::new(0.4, 1.3, 0.0), Vec3::new(4.0, 3.0, 0.0)),
        (
            Sketch::new_spatial(sketch_name(), ground()),
            wave_in_space(),
            Vec3::new(0.4, 1.3, 0.8),
            Vec3::new(4.0, 3.0, 2.0),
        ),
    ] {
        let dimension = sketch.dimension();
        let mut derived = Derived::in_space(sketch.space());
        let ends = [(2, 0.0), (3, 1.0)]
            .map(|(vertex, t)| derived.point(DerivedKey::new(Token::Projected, vec![model(vertex)]), curve.eval(t)));
        derived.entity(
            DerivedKey::new(Token::Projected, vec![model(1)]),
            EntityGeometry::FixedCurve(FixedCurveEntity {
                curve: Arc::new(curve.clone()),
                t0: 0.0,
                t1: 1.0,
                ends: Some(ends),
                on_faces: None,
            }),
        );
        let wave = created(0, 1);
        let edits = vec![
            SketchEdit::AddDerivation {
                kind: DerivationKind::Convert,
                sources: vec![Reference::restore(EntityKind::Edge, model(1))],
                construction: true,
                derived,
            },
            SketchEdit::AddPoint { position: from },
            SketchEdit::AddPoint { position: to },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(1, 0),
                    end: created(2, 0),
                }),
                construction: false,
            },
            condition(G::PointOnCurve {
                point: created(1, 0),
                curve: wave.clone(),
            }),
        ];
        let (held, c) = sketch.edit(&edits).expect("solves");
        let (start, end, line, wave) = (&c[1][0], &c[2][0], &c[3][0], &c[0][1]);
        // Without a point on both, the line and the curve are not related; with the start held on the curve, they are
        // tangent there.
        let tangent = || {
            condition(G::Tangent {
                curve_a: SketchRef::Name(line.clone()),
                curve_b: SketchRef::Name(wave.clone()),
            })
        };
        let (s, _) = held.edit(&[tangent()]).expect("tangent at the point on the curve");
        let along = |s: &Sketch| {
            let (from, to) = (position(s, start), position(s, end));
            let (_, off) = curve.project(from, 0.0, 1.0);
            assert!(off < SOLVED, "the start lies {off} off the curve");
            let d = to - from;
            (d * (1.0 / d.length()), tangent_at_foot(&curve, from))
        };
        let (direction, tangent_there) = along(&s);
        assert!(
            direction.cross(tangent_there).length() < SOLVED,
            "{direction:?} along {tangent_there:?} in {dimension} dimensions"
        );
        // The start keeps its freedom along the curve, and the end its freedom along the line.
        assert_eq!(s.analysis().degrees_of_freedom, 2, "in {dimension} dimensions");
        // Dragged to where the curve runs another way, the line turns with the tangent.
        let target = curve.eval(0.85);
        let dragged = s.drag(start, target).expect("drags");
        let (direction, tangent_far) = along(&dragged);
        assert!(
            position(&dragged, start).dist(target) < 0.5,
            "the start follows the pointer"
        );
        assert!(
            tangent_far.cross(tangent_there).length() > 0.1,
            "the curve runs another way there: {tangent_far:?} against {tangent_there:?}"
        );
        assert!(
            direction.cross(tangent_far).length() < SOLVED,
            "{direction:?} along {tangent_far:?} in {dimension} dimensions"
        );
    }
}

/// The edit that converts edge 1 of the model as the flat wave over [0, 1] with its ends: the batch creates the
/// derivation, the curve, then the points at its start and its end.
fn converted_wave() -> SketchEdit {
    let curve = flat_wave();
    let mut derived = Derived::in_space(SketchSpace::Planar);
    let key = |role| DerivedKey::new(role, vec![model(1)]);
    let start = derived.point(key(Token::Start), curve.eval(0.0));
    let end = derived.point(key(Token::End), curve.eval(1.0));
    derived.entity(
        key(Token::Projected),
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(curve),
            t0: 0.0,
            t1: 1.0,
            ends: Some([start, end]),
            on_faces: None,
        }),
    );
    SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![Reference::restore(EntityKind::Edge, model(1))],
        construction: true,
        derived,
    }
}

/// The wave of [`converted_wave`] as edit 0 creates it.
const WAVE: SketchRef = SketchRef::Created { edit: 0, index: 1 };

/// A sketch with the converted wave and a line from (4, 3) to a point near the wave at its parameter 0.45, which is
/// the end of the line, held on the wave, and the line tangent to the wave there. Returns the sketch and the names
/// of the wave, the far point, the point on the wave, the line, the constraint that holds the point, and the tangency.
fn line_tangent_to_the_wave() -> (Sketch, [Name; 6]) {
    let edits = vec![
        converted_wave(),
        SketchEdit::AddPoint {
            position: Vec3::new(4.0, 3.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: flat_wave().eval(0.45) + Vec3::new(0.0, 0.2, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(1, 0),
                end: created(2, 0),
            }),
            construction: false,
        },
        condition(G::PointOnCurve {
            point: created(2, 0),
            curve: WAVE,
        }),
        condition(G::Tangent {
            curve_a: created(3, 0),
            curve_b: WAVE,
        }),
    ];
    let (s, c) = empty().edit(&edits).expect("solves");
    let names = [&c[0][1], &c[1][0], &c[2][0], &c[3][0], &c[4][0], &c[5][0]].map(Name::clone);
    (s, names)
}

/// Whether the sketch has a constraint named `name`.
fn has_constraint(s: &Sketch, name: &Name) -> bool {
    matches!(s.object(name), Ok(SketchObject::Constraint(_)))
}

/// Asserts that the line from `from` to `on` runs along the tangent of the flat wave at the foot of `on`, which lies
/// on the wave.
fn assert_along_the_wave(s: &Sketch, from: &Name, on: &Name) {
    let (from, on) = (position(s, from), position(s, on));
    let (_, off) = flat_wave().project(on, 0.0, 1.0);
    assert!(off < SOLVED, "the point lies {off} off the wave");
    let d = on - from;
    let (direction, tangent) = (d * (1.0 / d.length()), tangent_at_foot(&flat_wave(), on));
    assert!(
        direction.cross(tangent).length() < SOLVED,
        "{direction:?} along {tangent:?}"
    );
}

#[test]
fn a_tangency_at_a_point_held_on_a_fixed_curve_goes_with_what_holds_the_point() {
    let (s, [wave, far, on, line, holder, tangency]) = line_tangent_to_the_wave();
    assert_along_the_wave(&s, &far, &on);
    // Without the constraint that holds the end on the wave, the tangency has no point to be formulated at.
    let released = s.remove_constraint(&holder).expect("the holder is removed");
    assert!(!has_constraint(&released, &tangency), "the tangency goes with it");
    assert_eq!(released.constraints().count(), s.constraints().count() - 2);
    // The tangency alone goes and leaves the point on the wave.
    let kept = s.remove_constraint(&tangency).expect("the tangency is removed");
    assert!(has_constraint(&kept, &holder));
    // Held another way in the same batch, the point stays the contact and the tangency stays; the tangency then
    // stands before the constraint it rests on, and the sketch comes back from its content all the same.
    let (held_again, made) = s
        .edit(&[
            SketchEdit::RemoveConstraint {
                constraint: named(&holder),
            },
            dimension(V::CurveFraction {
                point: named(&on),
                curve: named(&wave),
                value: 0.45,
            }),
        ])
        .expect("solves");
    assert!(has_constraint(&held_again, &tangency) && has_constraint(&held_again, &made[1][0]));
    assert_along_the_wave(&held_again, &far, &on);
    let restored = Sketch::from_content(sketch_name(), ground(), held_again.content()).expect("restores");
    assert!(has_constraint(&restored, &tangency));
    assert_along_the_wave(&restored, &far, &on);
    // A free point held on both the line and the wave is their contact as well; removed, it takes both constraints
    // that held it and the tangency with it.
    let free = vec![
        SketchEdit::RemoveConstraint {
            constraint: named(&tangency),
        },
        SketchEdit::RemoveConstraint {
            constraint: named(&holder),
        },
        SketchEdit::AddPoint {
            position: flat_wave().eval(0.6),
        },
        condition(G::PointOnCurve {
            point: created(2, 0),
            curve: named(&wave),
        }),
        condition(G::PointOnCurve {
            point: created(2, 0),
            curve: named(&line),
        }),
        condition(G::Tangent {
            curve_a: named(&wave),
            curve_b: named(&line),
        }),
    ];
    let (touching, made) = s.edit(&free).expect("solves");
    let (contact, relation) = (&made[2][0], &made[5][0]);
    let (a, b) = (position(&touching, &far), position(&touching, &on));
    let along = (b - a) * (1.0 / (b - a).length());
    let tangent = tangent_at_foot(&flat_wave(), position(&touching, contact));
    assert!(along.cross(tangent).length() < SOLVED, "{along:?} along {tangent:?}");
    let (without, _) = touching
        .edit(&[SketchEdit::RemovePoint { point: named(contact) }])
        .expect("the point is removed");
    assert!(!has_constraint(&without, relation), "the tangency goes with its point");
    assert_eq!(without.constraints().count(), touching.constraints().count() - 3);
}

#[test]
fn a_split_hands_a_tangency_at_a_point_on_a_fixed_curve_to_the_piece_that_ends_there() {
    // The line runs from the far point to the point on the wave: split, its second piece ends on the wave.
    let (s, [wave, far, on, line, holder, tangency]) = line_tangent_to_the_wave();
    let middle = (position(&s, &far) + position(&s, &on)) * 0.5;
    let (split, pieces) = s.split(&line, SplitPlace::Nearest(middle)).expect("splits");
    let tangent_now = |s: &Sketch| {
        let Ok(SketchObject::Constraint(id)) = s.object(&tangency) else {
            panic!("the tangency stays")
        };
        s.constraint(id)
            .constraint
            .map(|&p| s.point(p).name.clone(), |&e| s.entity(e).name.clone())
    };
    assert_eq!(
        tangent_now(&split),
        Constraint::Geometric(G::Tangent {
            curve_a: pieces[1].clone(),
            curve_b: wave.clone(),
        })
    );
    assert!(has_constraint(&split, &holder));
    // The pieces stay on one line, which is still tangent to the wave at the point on it: the sketch has the freedoms
    // it had, the place of the point along the wave and the length of the line, and that of the new point along the
    // line.
    assert_along_the_wave(&split, &far, &on);
    assert_rows_match_quotients(&split);
    assert_eq!(
        (s.analysis().degrees_of_freedom, split.analysis().degrees_of_freedom),
        (2, 3)
    );
}

/// A sketch, planar or spatial, with a line, an arc and an open fixed curve with its ends and, on each, a point held
/// in its middle by `Midpoint`, which starts away from it. Returns the sketch before it is solved, the three curves
/// and their points.
fn middles(spatial: bool) -> (Sketch, [(EntityId, SketchPointId); 3]) {
    let mut s = if spatial {
        Sketch::new_spatial(sketch_name(), ground())
    } else {
        empty()
    };
    // Out of the plane z = 0 in space, in it in the plane.
    let lift = |p: Vec3, z: f64| if spatial { Vec3::new(p.x, p.y, z) } else { p };
    let point = |s: &mut Sketch, p: Vec3, z: f64| s.insert_point(lift(p, z)).0;
    let (a, b) = (
        point(&mut s, Vec3::new(-9.0, 8.0, 0.0), 1.0),
        point(&mut s, Vec3::new(-3.0, 12.0, 0.0), 4.0),
    );
    let line = entity(&mut s, EntityGeometry::Line(LineEntity { start: a, end: b }));
    // An arc of radius 5 about (12, 9) from 0.3 to 2.1, in space in the plane through its centre spanned by (1, 0, 0.5)
    // and (0, 1, 0).
    let on_arc = |angle: f64| {
        let (u, v) = if spatial {
            (Vec3::new(1.0, 0.0, 0.5) * (1.0 / sqrt(1.25)), Vec3::Y)
        } else {
            (Vec3::X, Vec3::Y)
        };
        lift(Vec3::new(12.0, 9.0, 0.0), 2.0) + u * (5.0 * cos(angle)) + v * (5.0 * sin(angle))
    };
    let center = s
        .insert_point(on_arc(0.0) - (on_arc(0.0) - on_arc(std::f64::consts::PI)) * 0.5)
        .0;
    let [start, mid, end] = [0.3, 1.2, 2.1].map(|angle| s.insert_point(on_arc(angle)).0);
    let arc = entity(
        &mut s,
        EntityGeometry::Arc(ArcEntity {
            center,
            start,
            mid,
            end,
        }),
    );
    // A fixed curve with its ends, which a derivation holds: through the points of the wave of the space, but passed
    // at parameters that do not run with its length, so that the middle of its range is not the middle of its length.
    let through = [(-6.0, 0.0, 1.0), (-2.0, 3.0, -2.0), (3.0, -1.0, 4.0), (7.0, 2.0, 0.0)]
        .map(|(x, y, z)| lift(Vec3::new(x, y, 0.0), z));
    let curve = Curve::Nurbs(Arc::new(
        NurbsCurve::interpolating(&[0.0, 0.1, 0.4, 1.0], &through, CubicEnds::Open([None, None]))
            .expect("a regular spline"),
    ));
    let ends = [0.0, 1.0].map(|t| s.insert_point(curve.eval(t)).0);
    let wave = entity(
        &mut s,
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(curve),
            t0: 0.0,
            t1: 1.0,
            ends: Some(ends),
            on_faces: None,
        }),
    );
    for end in ends {
        constrain(&mut s, Constraint::Geometric(G::Fix { point: end }));
    }
    let held = [
        (line, Vec3::new(-7.0, 9.0, 0.0), 2.0),
        (arc, Vec3::new(13.0, 13.5, 0.0), 2.5),
        (wave, Vec3::new(2.0, 2.0, 0.0), 1.5),
    ]
    .map(|(curve, near, z)| {
        let point = s.insert_point(lift(near, z)).0;
        constrain(&mut s, Constraint::Geometric(G::Midpoint { point, curve }));
        (curve, point)
    });
    (s, held)
}

#[test]
fn the_middle_of_a_line_an_arc_and_a_fixed_curve_is_where_the_curve_halves_its_length() {
    for spatial in [false, true] {
        let (start, held) = middles(spatial);
        assert_rows_match_quotients(&start);
        let (s, _) = start.edit(&[]).expect("solves");
        for (curve, point) in held {
            // The general case: the share of the length of the curve of the entity, whatever its kind.
            let c = s.entity_curve(curve).expect("a valid curve").expect("a curve");
            let t = c.curve.at_length_share(c.t0, c.t1, MIDDLE_SHARE).expect("a length");
            let (middle, at) = (c.curve.eval(t), s.point(point).position);
            assert!(
                at.dist(middle) < SOLVED,
                "{at:?} against {middle:?} on {:?}, spatial {spatial}",
                s.entity(curve).geometry.token()
            );
            let (before, after) = (
                c.curve.length(c.t0, t).expect("a length"),
                c.curve.length(t, c.t1).expect("a length"),
            );
            // The share of a length is found to the linear resolution along the curve, on either side of it.
            assert!(
                (before - after).abs() <= 2.0 * LINEAR_RESOLUTION,
                "{before} before and {after} after the middle"
            );
        }
        // The point on the wave is not in the middle of its range: there the middle by the parameter lies elsewhere.
        let (wave, point) = held[2];
        let c = s.entity_curve(wave).expect("a valid curve").expect("a curve");
        let by_parameter = c.curve.eval((c.t0 + c.t1) / 2.0);
        assert!(s.point(point).position.dist(by_parameter) > 0.1);
    }
}

#[test]
fn the_middle_of_a_fixed_curve_is_in_closed_form_on_a_circle_and_found_by_its_length_on_a_spline() {
    // A quarter of the tilted circle: its middle lies at half its angle, exactly.
    let quarter: FixedCurveEntity<SketchPointId> = FixedCurveEntity {
        curve: Arc::new(tilted_circle()),
        t0: 0.0,
        t1: std::f64::consts::FRAC_PI_2,
        ends: None,
        on_faces: None,
    };
    assert_eq!(quarter.middle(), Ok(std::f64::consts::FRAC_PI_4));
    // The wave in space: its middle halves its length to the linear resolution on either side, and so does the
    // middle of a part of it, which lies elsewhere.
    for (t0, t1) in [(0.0, 1.0), (0.2, 0.9)] {
        let wave: FixedCurveEntity<SketchPointId> = FixedCurveEntity {
            curve: Arc::new(wave_in_space()),
            t0,
            t1,
            ends: None,
            on_faces: None,
        };
        let middle = wave.middle().expect("a length");
        assert!(t0 < middle && middle < t1);
        let (before, after) = (
            wave.curve.length(t0, middle).expect("a length"),
            wave.curve.length(middle, t1).expect("a length"),
        );
        assert!(
            (before - after).abs() <= 2.0 * LINEAR_RESOLUTION,
            "{before} and {after}"
        );
    }
}

#[test]
fn the_middle_of_an_arc_is_the_point_at_half_its_range() {
    // The special case of the arc against the constraint that holds a point at a fraction of its range, at a half.
    for spatial in [false, true] {
        let (by_middle, held) = middles(spatial);
        let (arc, point) = held[1];
        let mut by_fraction = by_middle.clone();
        let (id, _) = by_fraction
            .constraints()
            .find(|(_, c)| c.constraint == Constraint::Geometric(G::Midpoint { point, curve: arc }))
            .expect("the midpoint of the arc");
        by_fraction.delete_constraint(id);
        constrain(
            &mut by_fraction,
            Constraint::Value(V::CurveFraction {
                point,
                curve: arc,
                value: MIDDLE_SHARE,
            }),
        );
        let (a, _) = by_middle.edit(&[]).expect("solves");
        let (b, _) = by_fraction.edit(&[]).expect("solves");
        let (p, q) = (a.point(point).position, b.point(point).position);
        assert!(p.dist(q) < SOLVED, "{p:?} against {q:?}, spatial {spatial}");
        assert_eq!(a.analysis().degrees_of_freedom, b.analysis().degrees_of_freedom);
    }
}

#[test]
fn a_curve_without_ends_or_without_a_length_in_its_points_has_no_middle() {
    let mut s = empty();
    let point = s.insert_point(Vec3::new(1.0, 1.0, 0.0)).0;
    let center = s.insert_point(Vec3::new(4.0, 0.0, 0.0)).0;
    let circle = entity(&mut s, EntityGeometry::Circle(CircleEntity { center, radius: 2.0 }));
    let ellipse = closed(&mut s, flat_ellipse());
    let fit = [(0.0, 5.0), (3.0, 7.0), (6.0, 5.0)].map(|(x, y)| s.insert_point(Vec3::new(x, y, 0.0)).0);
    let spline = entity(
        &mut s,
        EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: fit.to_vec(),
            ends: CubicEnds::Open([None, None]),
            nodes: None,
        }),
    );
    for curve in [circle, ellipse, spline] {
        let refused = s.check_constraint(&Constraint::Geometric(G::Midpoint { point, curve }));
        assert_eq!(
            refused,
            Err(SketchError::WrongEntityKind(s.entity(curve).name.clone())),
            "{:?}",
            s.entity(curve).geometry.token()
        );
    }
}

#[test]
fn a_line_from_the_middle_of_a_fixed_curve_is_tangent_to_it_there() {
    // The middle is a point the sketch holds on the curve, so the line and the curve have it in common.
    let edits = vec![
        converted_wave(),
        SketchEdit::AddPoint {
            position: Vec3::new(1.0, 1.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(4.0, 3.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(1, 0),
                end: created(2, 0),
            }),
            construction: false,
        },
        condition(G::Midpoint {
            point: created(1, 0),
            curve: WAVE,
        }),
        condition(G::Tangent {
            curve_a: created(3, 0),
            curve_b: WAVE,
        }),
    ];
    let (s, c) = empty().edit(&edits).expect("solves");
    let middle = flat_wave().eval(flat_wave().at_length_share(0.0, 1.0, MIDDLE_SHARE).expect("a length"));
    assert!(position(&s, &c[1][0]).dist(middle) < SOLVED);
    assert_along_the_wave(&s, &c[2][0], &c[1][0]);
    // The far end keeps its place along the tangent.
    assert_eq!(s.analysis().degrees_of_freedom, 1);
}

#[test]
fn a_fixed_curve_is_tangent_only_at_a_point_on_it_and_only_to_a_line_or_an_arc() {
    let apart = vec![
        quarter(),
        SketchEdit::AddPoint {
            position: Vec3::new(9.0, -3.0, 2.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(9.0, 3.0, 2.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(1, 0),
                end: created(2, 0),
            }),
            construction: false,
        },
        condition(G::Tangent {
            curve_a: created(3, 0),
            curve_b: QUARTER,
        }),
    ];
    assert!(matches!(
        Sketch::new_spatial(sketch_name(), ground()).edit(&apart),
        Err(SketchError::WrongEntityKind(_))
    ));
}

/// A curve that ends where it starts, at (1, 2), with a corner there: a drop that opens to the right, around it
/// counterclockwise.
fn drop() -> Curve {
    let at = |x: f64, y: f64| Vec3::new(1.0 + x, 2.0 + y, 0.0);
    let points = vec![at(0.0, 0.0), at(6.0, -4.0), at(6.0, 4.0), at(0.0, 0.0)];
    Curve::Nurbs(Arc::new(NurbsCurve::bezier(points).expect("a cubic")))
}

#[test]
fn a_fixed_curve_that_ends_where_it_starts_is_an_open_curve_with_one_point_at_both_ends() {
    let key = |name: u32| DerivedKey::new(Token::Projected, vec![Name::numbered(None, Token::Import, name)]);
    let mut derived = Derived::default();
    let corner = derived.point(key(1), drop().eval(0.0));
    derived.entity(
        key(2),
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(drop()),
            t0: 0.0,
            t1: 1.0,
            ends: Some([corner, corner]),
            on_faces: None,
        }),
    );
    let convert = SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![Reference::restore(
            EntityKind::Edge,
            Name::numbered(None, Token::Import, 2),
        )],
        construction: false,
        derived,
    };
    // A line that ends on it, whose end cuts it once more.
    let edits = [
        convert,
        SketchEdit::AddPoint {
            position: Vec3::new(5.5, 2.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(9.0, 2.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(1, 0),
                end: created(2, 0),
            }),
            construction: false,
        },
        condition(G::PointOnCurve {
            point: created(1, 0),
            curve: created(0, 1),
        }),
    ];
    for (edits, segments) in [(&edits[..1], 1), (&edits[..], 2)] {
        let (s, _) = empty().edit(edits).expect("solves");
        let (id, _) = s
            .entities()
            .find(|(_, e)| matches!(e.geometry, EntityGeometry::FixedCurve(_)))
            .expect("the drop");
        let curve = s.entity_curve(id).expect("valid").expect("a curve");
        assert!(!curve.closed && curve.start.is_some() && curve.start == curve.end);
        // It bounds the area inside it, with its corner as a corner of the loop.
        let regions = s.regions().expect("an arrangement");
        let [region] = &regions[..] else {
            panic!("one region: {}", regions.len())
        };
        let [outer] = &region.loops[..] else { panic!("one loop") };
        assert_eq!((outer.segments.len(), outer.corners.len()), (segments, segments));
        let at_corner = |p: &Vec3| p.coincides(Vec3::new(1.0, 2.0, 0.0), LINEAR_RESOLUTION);
        assert_eq!(outer.corners.iter().filter(|p| at_corner(p)).count(), 1);
        // The path along it closes at its corner.
        let paths = s.paths(&[id]).expect("a path");
        let [path] = &paths[..] else { panic!("one path") };
        assert!(path.chain.is_closed());
        assert_eq!(path.corners.len(), 1);
    }
}

#[test]
#[should_panic(expected = "a closed curve of a yield repeats with its range")]
fn a_curve_that_does_not_run_on_over_its_start_is_no_closed_curve_of_a_yield() {
    Derived::default().entity(
        DerivedKey::new(Token::Projected, vec![Name::numbered(None, Token::Import, 1)]),
        EntityGeometry::FixedCurve(FixedCurveEntity {
            curve: Arc::new(drop()),
            t0: 0.0,
            t1: 1.0,
            ends: None,
            on_faces: None,
        }),
    );
}

#[test]
fn a_point_on_a_closed_fixed_curve_stays_on_it_however_far_around_it_goes() {
    // The point goes along with a line that a constraint turns by any angle about the axis of the circle, in the plane
    // and in space: it is on the circle afterwards, also on the side opposite to where it was.
    let circle = |center: Vec3, normal: Vec3| {
        Curve::Circle(Circle::new(Frame::new(center, normal, Vec3::X).expect("a frame"), 3.0))
    };
    for (sketch, curve) in [
        (empty(), circle(Vec3::ZERO, Vec3::Z)),
        (
            Sketch::new_spatial(sketch_name(), ground()),
            circle(Vec3::ZERO, Vec3::new(0.3, -0.5, 1.0)),
        ),
    ] {
        for step in 1..12 {
            let mut s = sketch.clone();
            // Not exactly opposite, where the way of the pointer leads through the centre and no side is nearer.
            let turned = 0.1 + std::f64::consts::TAU * f64::from(step) / 12.0;
            let (at, to) = (curve.eval(0.4), curve.eval(0.4 + turned));
            let p = s.insert_point(at).0;
            let c = closed(&mut s, curve.clone());
            on(&mut s, p, c);
            let name = s.point(p).name.clone();
            // Beside the circle, so that the point has to find its place on it.
            let dragged = s.drag(&name, to * 1.4).expect("solves");
            let q = position(&dragged, &name);
            assert!(
                (q.length() - 3.0).abs() < SOLVED,
                "step {step}: {q:?} lies off the circle"
            );
            assert!(
                q.dist(to) < 1e-3,
                "step {step}: {q:?} is not where it is pulled, {to:?}"
            );
        }
    }
}
