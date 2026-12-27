//! Tests of the conic: its curve against its implicit equation, what the solver holds it by, how it moves, what it is
//! tangent to, its pieces, and what refuses it. The conic a test measures against is written here, from the corners of
//! its triangle and its fullness alone ([`Implicit`]).

use std::sync::Arc;

use pm_geometry::{Continuity, CubicEnds, Curve, CurveEval, Ellipse, Frame};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{CONSTRAINT_RESOLUTION, CONSTRAINT_TARGET, LINEAR_RESOLUTION, Vec2, Vec3, atan2, sin_cos, sqrt};

use crate::bridge::{BridgeContact, BridgeEnd};
use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V, ValueRange};
use crate::derivation::DerivationKind;
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{
    ConicEntity, ControlPointSplineEntity, EntityGeometry, FixedCurveEntity, InterpolatingSplineEntity, LineEntity,
};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::shape::Shape;
use crate::sketch::Sketch;
use crate::solve::DragPull;
use crate::system::System;
use crate::test_support::{
    arc, assert_rows_match_quotients, circle, constrain, created, empty, entity, fix, ground, line, model, named,
    point, projected,
};

/// The fullnesses the tests go through.
const FULLNESSES: [f64; 7] = [0.02, 0.2, 0.41421356, 0.5, 0.6, 0.9, 0.98];

/// A conic by its triangle and its fullness.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Implicit {
    start: Vec2,
    end: Vec2,
    apex: Vec2,
    rho: f64,
}

impl Implicit {
    /// The conic the points of the entity give, after checking that the shoulder lies on the way from the middle of the
    /// chord to the apex, within what a solve accepts.
    pub(crate) fn of(s: &Sketch, conic: EntityId) -> Implicit {
        let c = placed(s, conic);
        let (start, end, apex) = (c.start.xy(), c.end.xy(), c.apex.xy());
        let median = apex - (start + end) * 0.5;
        let way = c.shoulder.xy() - (start + end) * 0.5;
        let size = median.length();
        let off = way.cross(median).abs() / size;
        assert!(off < CONSTRAINT_RESOLUTION, "the shoulder lies {off} beside the median");
        Implicit {
            start,
            end,
            apex,
            rho: way.dot(median) / (size * size),
        }
    }

    /// The doubled areas of the triangles of `q` with the corners, over that of the whole: its barycentric coordinates
    /// by the start, the apex and the end.
    fn shares(&self, q: Vec2) -> [f64; 3] {
        let area = |a: Vec2, b: Vec2, c: Vec2| (b - a).cross(c - a);
        let whole = area(self.start, self.apex, self.end);
        [
            area(q, self.apex, self.end) / whole,
            area(self.start, q, self.end) / whole,
            area(self.start, self.apex, q) / whole,
        ]
    }

    /// How far `q` lies from the conic, to first order: b² = 4 w² a c holds on it for the shares (a, b, c).
    pub(crate) fn distance(&self, q: Vec2) -> f64 {
        let w = self.rho / (1.0 - self.rho);
        let f = |q: Vec2| {
            let [a, b, c] = self.shares(q);
            b * b - 4.0 * w * w * a * c
        };
        let h = 1e-6 * (self.end - self.start).length();
        let slope = |d: Vec2| (f(q + d * h) - f(q - d * h)) / (2.0 * h);
        f(q).abs() / Vec2::new(slope(Vec2::X), slope(Vec2::Y)).length()
    }

    /// The point at the parameter t of the rational quadratic of the weights 1, w, 1.
    pub(crate) fn at(&self, t: f64) -> Vec2 {
        let w = self.rho / (1.0 - self.rho);
        let (b0, b1, b2) = ((1.0 - t) * (1.0 - t), 2.0 * w * t * (1.0 - t), t * t);
        (self.start * b0 + self.apex * b1 + self.end * b2) * (1.0 / (b0 + b1 + b2))
    }
}

/// The conic with its points where they lie.
pub(crate) fn placed(s: &Sketch, conic: EntityId) -> ConicEntity<Vec3> {
    s.entity(conic).geometry.conic().map(|&p| s.point(p).position)
}

/// The fullness of the conic.
pub(crate) fn fullness(s: &Sketch, conic: EntityId) -> f64 {
    Implicit::of(s, conic).rho
}

/// A conic with its legs on new points: the ends, the apex and the shoulder at the fullness `rho`.
pub(crate) fn conic(s: &mut Sketch, start: Vec2, end: Vec2, apex: Vec2, rho: f64) -> EntityId {
    let middle = (start + end) * 0.5;
    let [start, end, apex, shoulder] = [start, end, apex, middle + (apex - middle) * rho].map(|p| point(s, p.x, p.y));
    let conic = entity(
        s,
        EntityGeometry::Conic(ConicEntity {
            start,
            end,
            apex,
            shoulder,
        }),
    );
    s.add_legs(conic);
    conic
}

/// The conic of the ends (3, 1) and (13, 4) with the apex at (6, 9).
pub(crate) fn slanted(s: &mut Sketch, rho: f64) -> EntityId {
    conic(s, Vec2::new(3.0, 1.0), Vec2::new(13.0, 4.0), Vec2::new(6.0, 9.0), rho)
}

/// The points of a conic of the sketch.
pub(crate) fn points(s: &Sketch, conic: EntityId) -> ConicEntity<SketchPointId> {
    *s.entity(conic).geometry.conic()
}

/// The sketch solved, its analysis with it.
pub(crate) fn solved(s: &Sketch) -> Sketch {
    s.edit(&[]).expect("the sketch solves").0
}

/// The entity of the same name in another version of the sketch.
pub(crate) fn again(before: &Sketch, id: EntityId, after: &Sketch) -> EntityId {
    after.entity_id(&before.entity(id).name).expect("the entity stays")
}

pub(crate) fn geometric(c: G<SketchPointId, EntityId>) -> Constraint<SketchPointId, EntityId> {
    Constraint::Geometric(c)
}

/// The constraint as an edit names it.
pub(crate) fn by_name(s: &Sketch, c: Constraint<SketchPointId, EntityId>) -> SketchEdit {
    SketchEdit::AddConstraint {
        constraint: c.map(|&p| named(&s.point(p).name), |&e| named(&s.entity(e).name)),
    }
}

/// The curve of an entity.
pub(crate) fn curve_of(s: &Sketch, e: EntityId) -> Curve {
    s.entity_curve(e).expect("valid").expect("a curve").curve
}

/// The curvature of a curve with these first three derivatives, positive to the left, and its change along the length.
pub(crate) fn bend_of([d1, d2, d3]: [Vec2; 3]) -> [f64; 2] {
    let speed = d1.length();
    let cubed = speed * speed * speed;
    let curvature = d1.cross(d2) / cubed;
    let change = (d1.cross(d3) / speed - 3.0 * curvature * d1.dot(d2)) / cubed;
    [curvature, change]
}

/// The curvature of a curve at its end `at` and its change along the length, seen from there into the curve, positive to
/// the left; none of a curve that does not end there.
fn bend(s: &Sketch, e: EntityId, at: SketchPointId) -> Option<[f64; 2]> {
    let curve = s.entity_curve(e).ok()??;
    let (t, into) = match (curve.start == Some(at), curve.end == Some(at)) {
        (true, _) => (curve.t0, 1.0),
        (false, true) => (curve.t1, -1.0),
        (false, false) => return None,
    };
    let derivatives = curve.curve.derivatives(t, 3);
    let [curvature, change] = bend_of([1, 2, 3].map(|k| derivatives.at(k).xy()));
    // Against the parameter the curve bends to the other side, and changes alike.
    Some([curvature * into, change])
}

/// How far two curves that meet at an end of both part from each other over the chord of the shorter one by what their
/// curvatures are apart there, and with `changes` by what the changes of those are, in mm. None where they do not.
pub(crate) fn apart_in_curvature(s: &Sketch, [a, b]: [EntityId; 2], changes: bool) -> Option<f64> {
    let at = s.common_point(a, b)?;
    let chord = |e: EntityId| {
        let ends = s.entity(e).geometry.ends();
        ends.map(|(start, end)| s.point(start).position.dist(s.point(end).position))
    };
    let length = chord(a)?.min(chord(b)?);
    let ([curvature_a, change_a], [curvature_b, change_b]) = (bend(s, a, at)?, bend(s, b, at)?);
    let by_curvature = (curvature_a + curvature_b).abs() * length * length / 2.0;
    let by_change = (change_a - change_b).abs() * length * length * length / 6.0;
    Some(if changes {
        by_curvature.max(by_change)
    } else {
        by_curvature
    })
}

/// The triangles the curve is tried on: slanted, very flat, very pointed, tiny, large, and far from the origin.
pub(crate) fn triangles() -> Vec<(&'static str, [Vec2; 3])> {
    let at = Vec2::new;
    vec![
        ("slanted", [at(3.0, 1.0), at(13.0, 4.0), at(6.0, 9.0)]),
        ("below", [at(3.0, 1.0), at(13.0, 4.0), at(12.0, -9.0)]),
        ("flat", [at(0.0, 0.0), at(100.0, 0.0), at(40.0, 0.05)]),
        ("pointed", [at(0.0, 0.0), at(0.1, 0.0), at(5.0, 80.0)]),
        ("leaning beyond an end", [at(0.0, 0.0), at(10.0, 0.0), at(60.0, 4.0)]),
        ("tiny", [at(0.0, 0.0), at(0.01, 0.0), at(0.004, 0.006)]),
        ("large", [at(-900.0, 0.0), at(900.0, 40.0), at(100.0, 950.0)]),
        ("far off", [at(9003.0, 9001.0), at(9013.0, 9004.0), at(9006.0, 9009.0)]),
    ]
}

#[test]
fn the_curve_is_the_conic_of_its_triangle_and_its_fullness() {
    for (what, [start, end, apex]) in triangles() {
        for rho in FULLNESSES {
            let mut s = empty();
            let id = conic(&mut s, start, end, apex, rho);
            let c = s.entity_curve(id).expect("valid").expect("a curve");
            let size = (end - start).length() + (apex - start).length();
            assert_eq!((c.t0, c.t1, c.closed), (0.0, 1.0, false));
            assert_eq!((c.start, c.end), (Some(points(&s, id).start), Some(points(&s, id).end)));
            let truth = Implicit { start, end, apex, rho };
            for k in 0..=40 {
                let q = c.curve.eval(f64::from(k) / 40.0).xy();
                let off = truth.distance(q);
                assert!(off < 1e-7 * (1.0 + size * 1e-3), "{what}, {rho}, {k}: {off} off");
                let [a, b, c] = truth.shares(q);
                assert!(a.min(b).min(c) > -1e-9, "{what}, {rho}: inside the triangle");
            }
            assert!((c.curve.eval(0.0).xy() - start).length() < 1e-10 * (1.0 + size));
            assert!((c.curve.eval(1.0).xy() - end).length() < 1e-10 * (1.0 + size));
            for (t, leg) in [(0.0, apex - start), (1.0, end - apex)] {
                let d = c.curve.derivative(t).xy();
                assert!(
                    d.cross(leg).abs() <= 1e-9 * d.length() * leg.length(),
                    "{what}, {rho}: along its leg"
                );
                assert!(d.dot(leg) > 0.0, "{what}, {rho}: from the start to the end");
            }
        }
    }
}

#[test]
fn four_points_that_give_no_conic_have_no_curve() {
    let at = Vec2::new;
    let refused = |corners: [Vec2; 3], rho: f64| {
        let mut s = empty();
        let id = conic(&mut s, corners[0], corners[1], corners[2], rho);
        match s.entity_curve(id) {
            Err(SketchError::Degenerate(name)) => assert_eq!(name, s.entity(id).name),
            other => panic!("{corners:?}, {rho}: {other:?}"),
        }
    };
    let corners = [at(0.0, 0.0), at(10.0, 0.0), at(4.0, 6.0)];
    for rho in [0.0, 1.0, -0.1, 1.1] {
        refused(corners, rho);
    }
    refused([at(0.0, 0.0), at(10.0, 0.0), at(4.0, 0.0)], 0.5);
    refused([at(0.0, 0.0), at(0.0, 0.0), at(4.0, 3.0)], 0.5);
    refused([at(0.0, 0.0), at(10.0, 0.0), at(0.0, 0.0)], 0.5);
    refused([at(0.0, 0.0), at(10.0, 0.0), at(10.0, 0.0)], 0.5);
}

/// Everything the solver holds a conic by, on a sketch in which it does not hold: the derivatives of the rows are taken
/// away from a solution.
#[test]
fn the_rows_of_a_conic_match_difference_quotients() {
    for rho in [0.1, 0.5, 0.85] {
        let mut s = empty();
        let id = slanted(&mut s, rho);
        let c = points(&s, id);
        let shoulder = s.point(c.shoulder).position;
        s.set_position(c.shoulder, shoulder + Vec3::new(0.3, 0.1, 0.0));
        let on = point(&mut s, 4.0, 6.0);
        constrain(&mut s, geometric(G::PointOnCurve { point: on, curve: id }));
        constrain(&mut s, Constraint::Value(V::Rho { conic: id, value: 0.3 }));
        let far = point(&mut s, -4.0, -3.0);
        let straight = line(&mut s, far, c.start);
        constrain(
            &mut s,
            geometric(G::Tangent {
                curve_a: straight,
                curve_b: id,
            }),
        );
        let [center, mid, tip] = [(17.0, 2.0), (18.0, 6.5), (21.0, 5.0)].map(|(x, y)| point(&mut s, x, y));
        let round = arc(&mut s, center, c.end, mid, tip);
        constrain(
            &mut s,
            geometric(G::Tangent {
                curve_a: id,
                curve_b: round,
            }),
        );
        let middle = point(&mut s, -3.0, 4.0);
        let around = circle(&mut s, middle, 6.5);
        constrain(
            &mut s,
            geometric(G::PointOnCurve {
                point: c.start,
                curve: around,
            }),
        );
        constrain(
            &mut s,
            geometric(G::Tangent {
                curve_a: around,
                curve_b: id,
            }),
        );
        let [other_end, other_apex, other_shoulder] =
            [(-2.0, 9.0), (-4.0, 1.0), (-1.7, 3.1)].map(|(x, y)| point(&mut s, x, y));
        let other = entity(
            &mut s,
            EntityGeometry::Conic(ConicEntity {
                start: other_end,
                end: c.start,
                apex: other_apex,
                shoulder: other_shoulder,
            }),
        );
        constrain(
            &mut s,
            geometric(G::Tangent {
                curve_a: id,
                curve_b: other,
            }),
        );
        for (end, away) in [(c.start, -1.0), (c.end, 1.0)] {
            let from = s.point(end).position;
            let mut on_spline = vec![end];
            for k in 1..6 {
                let k = f64::from(k);
                on_spline.push(point(&mut s, from.x + away * 2.0 * k, from.y + 0.3 * k * k - k));
            }
            let spline = entity(
                &mut s,
                EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                    points: on_spline,
                    degree: 5,
                    closed: false,
                    knots: None,
                }),
            );
            constrain(
                &mut s,
                geometric(G::Tangent {
                    curve_a: spline,
                    curve_b: id,
                }),
            );
            constrain(
                &mut s,
                geometric(G::CurvatureContinuous {
                    curve_a: id,
                    curve_b: spline,
                }),
            );
            constrain(
                &mut s,
                geometric(G::G3 {
                    curve_a: spline,
                    curve_b: id,
                }),
            );
        }
        assert_rows_match_quotients(&s);
    }
}

#[test]
fn a_conic_has_seven_degrees_of_freedom_and_its_fullness_takes_one() {
    let mut s = empty();
    let id = slanted(&mut s, 0.4);
    let free = solved(&s);
    assert_eq!(free.analysis().degrees_of_freedom, 7);
    let (held, _) = free
        .edit(&[by_name(&free, Constraint::Value(V::Rho { conic: id, value: 0.4 }))])
        .expect("the fullness is held");
    assert_eq!(held.analysis().degrees_of_freedom, 6);
    let c = points(&s, id);
    for p in [c.start, c.end, c.apex] {
        fix(&mut s, p);
    }
    constrain(&mut s, Constraint::Value(V::Rho { conic: id, value: 0.7 }));
    let all = solved(&s);
    assert_eq!(all.analysis().degrees_of_freedom, 0);
    assert!((fullness(&all, id) - 0.7).abs() < 1e-7);
    assert!(all.analysis().determined.contains(&all.entity(id).name));
    assert!((all.fullness(id).expect("a conic") - fullness(&all, id)).abs() < 1e-12);
    // Held twice it contradicts itself.
    let (_, first) = all.constraints().last().expect("the first of the two");
    let twice = by_name(&all, Constraint::Value(V::Rho { conic: id, value: 0.5 }));
    match all.edit(&[twice]) {
        Err(SketchError::Overconstrained(names)) => {
            assert!(names.len() == 2 && names.contains(&first.name), "{names:?}");
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_shape_draws_the_conic_with_its_legs_and_takes_those_that_are_there() {
    let mut s = empty();
    let [start, end, apex] = [(3.0, 1.0), (13.0, 4.0), (6.0, 9.0)].map(|(x, y)| point(&mut s, x, y));
    let shape = |s: &Sketch, shoulder: Vec2| Shape::Conic {
        start: named(&s.point(start).name),
        end: named(&s.point(end).name),
        apex: named(&s.point(apex).name),
        shoulder: shoulder.with_z(0.0),
    };
    assert_eq!(shape(&s, Vec2::ZERO).created(), None);
    // Beside the median: its foot counts.
    let aimed = Vec2::new(5.0, 5.0);
    let (drawn, names) = s.add_shape(shape(&s, aimed), false).expect("a conic");
    assert_eq!(names.len(), 4, "the conic, its shoulder and two legs");
    let id = drawn.entity_id(&names[0]).expect("the conic");
    let c = points(&drawn, id);
    assert_eq!((c.start, c.end, c.apex), (start, end, apex));
    assert_eq!(drawn.point_id(&names[1]).expect("the shoulder"), c.shoulder);
    let truth = Implicit::of(&drawn, id);
    let median = truth.apex - (truth.start + truth.end) * 0.5;
    let foot = drawn.point(c.shoulder).position.xy();
    assert!(
        (foot - aimed).dot(median).abs() < 1e-7 * median.length(),
        "the foot of the click"
    );
    for (name, from) in [(&names[2], start), (&names[3], end)] {
        let leg = drawn.entity(drawn.entity_id(name).expect("a leg"));
        assert!(leg.construction);
        assert_eq!(
            leg.geometry,
            EntityGeometry::Line(LineEntity { start: from, end: apex })
        );
    }
    // A construction line that joins two of the points is the leg there.
    let mut lined = s.clone();
    let there = line(&mut lined, apex, start);
    lined.set_construction(there, true);
    let (drawn, names) = lined.add_shape(shape(&lined, aimed), true).expect("a conic");
    assert_eq!(names.len(), 3, "the conic, its shoulder and the other leg");
    assert!(
        drawn
            .entity(drawn.entity_id(&names[0]).expect("the conic"))
            .construction
    );

    // Clicks that determine none.
    let refused = |corners: [(f64, f64); 3], shoulder: Vec2| {
        let mut s = empty();
        let [start, end, apex] = corners.map(|(x, y)| point(&mut s, x, y));
        let shape = Shape::Conic {
            start: named(&s.point(start).name),
            end: named(&s.point(end).name),
            apex: named(&s.point(apex).name),
            shoulder: shoulder.with_z(0.0),
        };
        assert_eq!(
            s.add_shape(shape, false).map(drop),
            Err(SketchError::NoShape),
            "{corners:?}"
        );
    };
    let corners = [(0.0, 0.0), (10.0, 0.0), (5.0, 8.0)];
    refused(corners, Vec2::new(5.0, 0.0));
    refused(corners, Vec2::new(5.0, -1.0));
    refused(corners, Vec2::new(5.0, 8.0));
    refused(corners, Vec2::new(2.0, 9.0));
    refused([(0.0, 0.0), (10.0, 0.0), (4.0, 0.0)], Vec2::new(4.5, 0.0));
    refused([(0.0, 0.0), (0.0, 0.0), (4.0, 3.0)], Vec2::new(2.0, 1.0));
    refused([(0.0, 0.0), (10.0, 0.0), (0.0, 0.0)], Vec2::new(2.0, 1.0));
    // One point for two corners.
    let same = Shape::Conic {
        start: named(&s.point(start).name),
        end: named(&s.point(start).name),
        apex: named(&s.point(apex).name),
        shoulder: Vec3::ZERO,
    };
    assert_eq!(s.add_shape(same, false).map(drop), Err(SketchError::NoShape));
}

#[test]
fn a_shape_whose_shoulder_is_set_at_a_point_runs_through_it() {
    // Every place inside the triangle lies on one conic of it; the point is where the pointer sets the shoulder.
    let [start, end, apex] = [(3.0, 1.0), (13.0, 4.0), (6.0, 9.0)].map(|(x, y)| Vec2::new(x, y));
    for i in 1..9 {
        for j in 1..9 - i {
            let (a, c) = (f64::from(i) / 9.0, f64::from(j) / 9.0);
            let through = start * a + end * c + apex * (1.0 - a - c);
            let mut s = empty();
            let [from, to, tip, on] = [start, end, apex, through].map(|p| {
                let id = point(&mut s, p.x, p.y);
                s.point(id).name.clone()
            });
            let shape = Shape::Conic {
                start: named(&from),
                end: named(&to),
                apex: named(&tip),
                shoulder: through.with_z(0.0),
            };
            let held = G::PointOnCurve {
                point: named(&on),
                curve: SketchRef::Created { edit: 0, index: 0 },
            };
            let edits = [
                SketchEdit::AddShape {
                    shape,
                    construction: false,
                },
                SketchEdit::AddConstraint {
                    constraint: Constraint::Geometric(held),
                },
            ];
            let (drawn, names) = s.edit(&edits).unwrap_or_else(|e| panic!("{i}, {j}: {e:?}"));
            let id = drawn.entity_id(&names[0][0]).expect("the conic");
            let truth = Implicit::of(&drawn, id);
            let now = drawn.point(drawn.point_id(&on).expect("the point")).position.xy();
            assert!(truth.distance(now) < 1e-6, "{i}, {j}: {}", truth.distance(now));
            let moved = [
                (truth.start, start),
                (truth.end, end),
                (truth.apex, apex),
                (now, through),
            ]
            .map(|(p, was)| (p - was).length());
            assert!(
                moved.iter().all(|&d| d < LINEAR_RESOLUTION),
                "{i}, {j}: moved by {moved:?}"
            );
        }
    }
}

#[test]
fn a_point_is_held_on_the_whole_conic() {
    for (what, [start, end, apex]) in triangles().into_iter().filter(|(what, _)| *what != "tiny") {
        for rho in FULLNESSES {
            // The triangle stands still; the point starts beside the curve, off it by a share of the triangle.
            let truth = Implicit { start, end, apex, rho };
            let height = (apex - start).cross(end - start).abs() / (end - start).length();
            for t in [0.0, 0.15, 0.5, 0.8, 1.0, -0.2, 1.3] {
                let mut s = empty();
                let id = conic(&mut s, start, end, apex, rho);
                let c = points(&s, id);
                for p in [c.start, c.end, c.apex, c.shoulder] {
                    fix(&mut s, p);
                }
                let w = rho / (1.0 - rho);
                if (1.0 - t) * (1.0 - t) + 2.0 * w * t * (1.0 - t) + t * t < 0.2 {
                    // Close to where a hyperbola runs to infinity, or on its other branch.
                    continue;
                }
                let beside = truth.at(t) + Vec2::new(0.03, 0.05) * height;
                let on = point(&mut s, beside.x, beside.y);
                constrain(&mut s, geometric(G::PointOnCurve { point: on, curve: id }));
                let s = match s.edit(&[]) {
                    Ok((s, _)) => s,
                    Err(e) => panic!("{what}, {rho}, {t}: {e:?}"),
                };
                let at = s.point(on).position.xy();
                assert!(
                    truth.distance(at) < 1e-6,
                    "{what}, {rho}, {t}: {} off",
                    truth.distance(at)
                );
                assert!(
                    (at - beside).length() < 0.5 * height,
                    "{what}, {rho}, {t}: near where it was"
                );
                assert_eq!(
                    s.analysis().degrees_of_freedom,
                    1,
                    "{what}, {rho}, {t}: along the conic"
                );
            }
        }
    }
}

#[test]
fn a_point_from_far_off_comes_to_lie_on_the_conic() {
    for (what, [start, end, apex]) in triangles() {
        let height = (apex - start).cross(end - start).abs() / (end - start).length();
        let width = (end - start).length();
        // The shoulder is held to its median within the target of the solve, which a flat triangle shows larger.
        let tol = 1e-6 + 1e-9 * width / height;
        for rho in FULLNESSES {
            let truth = Implicit { start, end, apex, rho };
            for share in [0.01, 0.05, 0.3, 1.0] {
                for (t, turn) in [0.0, 0.5, 0.8]
                    .into_iter()
                    .flat_map(|t| (0..5).map(move |k| (t, f64::from(k))))
                {
                    let mut s = empty();
                    let id = conic(&mut s, start, end, apex, rho);
                    let c = points(&s, id);
                    for p in [c.start, c.end, c.apex, c.shoulder] {
                        fix(&mut s, p);
                    }
                    let (sin, cos) = sin_cos(0.3 + turn * 1.257);
                    let beside = truth.at(t) + Vec2::new(sin, cos) * (share * height.max(width));
                    let on = point(&mut s, beside.x, beside.y);
                    constrain(&mut s, geometric(G::PointOnCurve { point: on, curve: id }));
                    match s.edit(&[]) {
                        Ok((s, _)) => {
                            let off = truth.distance(s.point(on).position.xy());
                            assert!(off < tol, "{what}, {rho}, {share}, {t}, {turn}: {off} off");
                        }
                        // Seen from many times its height the flat one is a line to the solve.
                        Err(e) => assert!(
                            what == "flat" && share > 0.04,
                            "{what}, {rho}, {share}, {t}, {turn}: {e:?}"
                        ),
                    }
                }
            }
        }
    }
}

#[test]
fn a_conic_keeps_its_fullness_where_nothing_holds_it() {
    for rho in FULLNESSES {
        let mut s = empty();
        let id = slanted(&mut s, rho);
        let s = solved(&s);
        let c = points(&s, id);
        // Every corner dragged far, the apex also across the chord.
        for (corner, target) in [
            (c.apex, Vec2::new(9.0, 40.0)),
            (c.apex, Vec2::new(40.0, 3.0)),
            (c.apex, Vec2::new(7.0, -30.0)),
            (c.start, Vec2::new(-60.0, 12.0)),
            (c.end, Vec2::new(9.0, -20.0)),
        ] {
            let dragged = s.drag(&s.point(corner).name, target.with_z(0.0)).expect("it follows");
            assert!((dragged.point(corner).position.xy() - target).length() < 1e-6);
            assert!(
                (fullness(&dragged, id) - rho).abs() < 1e-9,
                "{rho}: {}",
                fullness(&dragged, id)
            );
            for p in [c.start, c.end, c.apex].into_iter().filter(|&p| p != corner) {
                assert_eq!(dragged.point(p).position, s.point(p).position, "the other corners stay");
            }
        }
        // A dimension of the triangle changed by a factor.
        let distance = |a: SketchPointId, b: SketchPointId, value: f64| {
            by_name(&s, Constraint::Value(V::PointPointDistance { a, b, value }))
        };
        for (a, b) in [(c.start, c.end), (c.start, c.apex), (c.end, c.apex)] {
            let is = s.point(a).position.dist(s.point(b).position);
            for factor in [0.3, 3.0] {
                let (changed, _) = s.edit(&[distance(a, b, factor * is)]).expect("it solves");
                assert!(
                    (fullness(&changed, id) - rho).abs() < 1e-7,
                    "{rho}, {factor}: {}",
                    fullness(&changed, id)
                );
            }
        }
    }
}

/// A conic from (0, 0) to (40, 0), its ends fixed.
fn between_fixed_ends(apex: Vec2, rho: f64) -> (Sketch, EntityId) {
    let mut s = empty();
    let id = conic(&mut s, Vec2::new(0.0, 0.0), Vec2::new(40.0, 0.0), apex, rho);
    let of = points(&s, id);
    for end in [of.start, of.end] {
        fix(&mut s, end);
    }
    (s, id)
}

#[test]
fn a_conic_whose_corners_are_fixed_comes_to_a_point_by_its_fullness() {
    // The fullness alone can change. The distance of the point changes unevenly with it, so that the closest solution
    // may have the shoulder beyond the chord, where the same equation holds for the other part of the same curve.
    for apex in [(-40.0, 20.0), (15.0, 30.0), (60.0, 8.0)] {
        for rho in [0.1, 0.4, 0.8] {
            // Each lies in all three triangles.
            for (x, height) in [(18.0, 2.0), (18.0, 1.0), (18.0, 0.1), (30.0, 0.5), (8.0, 0.2)] {
                let (mut s, id) = between_fixed_ends(Vec2::new(apex.0, apex.1), rho);
                let corner = points(&s, id).apex;
                fix(&mut s, corner);
                let on = point(&mut s, x, height);
                fix(&mut s, on);
                constrain(&mut s, geometric(G::PointOnCurve { point: on, curve: id }));
                let what = format!("{apex:?}, {rho}, ({x}, {height})");
                let (after, _) = s.edit(&[]).unwrap_or_else(|e| panic!("{what}: {e:?}"));
                let left = placed(&after, id).distance_from_whole(Vec3::new(x, height, 0.0));
                assert!(left < 1e-7 && after.entity_curve(id).is_ok(), "{what}: {left}");
            }
        }
    }
}

#[test]
fn a_drag_that_would_leave_a_conic_without_a_curve_stops_before_that() {
    // Its apex is pulled down just before the start, where the conic turns back from its leg at once: a shoulder
    // between the chord and the apex is not enough for a curve. The apex goes on as far as there is one.
    for height in [3.0, 1.0, 0.1, 0.01, 1e-3] {
        let (s, id) = between_fixed_ends(Vec2::new(15.0, 30.0), 0.02);
        let s = solved(&s);
        let apex = s.point(points(&s, id).apex).name.clone();
        let to = Vec3::new(-0.5, height, 0.0);
        let after = s.drag(&apex, to).expect("a part of the way has a solution");
        assert!(after.entity_curve(id).is_ok(), "{height}: {:?}", placed(&after, id));
        let place = |s: &Sketch| s.point(points(s, id).apex).position;
        let (was, is) = (place(&s).dist(to), place(&after).dist(to));
        assert!(
            is < 0.5 * was,
            "{height}: the apex stays {is} from the pointer, {was} before"
        );
        if height > 2.0 {
            assert!(
                is < 0.01,
                "{height}: there is a curve where the pointer is, not {is} from it"
            );
        }
    }
}

#[test]
fn a_conic_that_has_to_turn_from_a_right_angle_keeps_its_fullness() {
    // At a right angle nothing tells the side to turn to: the way is sought from a place beside the start, where every
    // point lies a little elsewhere.
    for rho in FULLNESSES {
        for (upright, held) in [(true, false), (true, true), (false, false), (false, true)] {
            let mut s = empty();
            let (start, end) = (Vec2::new(3.0, 1.0), Vec2::new(13.0, 4.0));
            let apex = match upright {
                true => Vec2::new(3.0, 9.0),
                false => Vec2::new(8.0, 1.0),
            };
            let id = conic(&mut s, start, end, apex, rho);
            let of = points(&s, id);
            let leg = s.leg([of.start, of.apex]).expect("a leg");
            if held {
                fix(&mut s, of.start);
            }
            let across = geometric(match upright {
                true => G::HorizontalLine { line: leg },
                false => G::VerticalLine { line: leg },
            });
            constrain(&mut s, across);
            let after = solved(&s);
            let what = format!("{rho}, {upright}, {held}: {:?}", placed(&after, id));
            let leg = placed(&after, id).apex - placed(&after, id).start;
            assert!(leg.length() > 1.0, "{what}");
            assert!(
                (fullness(&after, id) - rho).abs() < 1e-7,
                "{} for {what}",
                fullness(&after, id)
            );
        }
    }
}

#[test]
fn a_conic_keeps_its_fullness_where_its_end_becomes_the_shoulder_of_another() {
    // The shoulder of the second comes to the origin, past its chord: that conic has to turn, and is followed from
    // where the origin takes the place its shoulder had. The first ends at the origin and turns with it.
    let mut s = empty();
    let origin = s.origin();
    let [start, apex] = [(29.0, 14.0), (59.0, -6.0)].map(|(x, y)| Vec2::new(x, y));
    let [first, last] = [start, apex].map(|p| point(&mut s, p.x, p.y));
    let shoulder = start * 0.5 + (apex - start * 0.5) * 0.66;
    let shoulder = point(&mut s, shoulder.x, shoulder.y);
    let at_the_origin = ConicEntity {
        start: first,
        end: origin,
        apex: last,
        shoulder,
    };
    let at_the_origin = entity(&mut s, EntityGeometry::Conic(at_the_origin));
    let [start, end, apex] = [(10.0, 50.0), (-30.0, -20.0), (-0.6, 43.2)].map(|(x, y)| Vec2::new(x, y));
    let turned = conic(&mut s, start, end, apex, 0.6);
    let merged = SketchEdit::MergePoints {
        keep: named(&s.point(origin).name),
        remove: named(&s.point(points(&s, turned).shoulder).name),
    };
    let after = s.edit(&[merged]).expect("the conic turns").0;
    // The shoulder of the one that turns is asked to be elsewhere, and gives way a little as well.
    for (id, was, within) in [(at_the_origin, 0.66, 1e-6), (turned, 0.6, 1e-3)] {
        let is = fullness(&after, id);
        assert!((is - was).abs() < within, "{id:?} is {is} full, was {was}");
    }
}

#[test]
fn a_conic_goes_along_with_its_shoulder_onto_a_vertex_of_the_model_taken_in_with_the_same_batch() {
    // The vertex is new in the sketch, but no point of a piece the conic was cut to.
    for vertex in [Vec3::new(40.0, -60.0, 0.0), Vec3::new(5.0, 90.0, 0.0)] {
        let mut s = empty();
        let [start, end, apex] = [(-30.0, 0.0), (30.0, 0.0), (0.0, 25.0)].map(|(x, y)| Vec2::new(x, y));
        let id = conic(&mut s, start, end, apex, 0.6);
        let was = placed(&s, id);
        let take = SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: vec![Reference::restore(EntityKind::Edge, model(1))],
            construction: false,
            derived: projected(&[(1, vertex, vertex + Vec3::X)]),
        };
        let (taken, names) = s.edit(std::slice::from_ref(&take)).expect("the edge is taken in");
        let at_vertex = taken
            .points()
            .find(|(_, p)| p.position.coincides(vertex, LINEAR_RESOLUTION));
        let at_vertex = at_vertex.expect("the vertex is a point").1.name.clone();
        let index = names[0]
            .iter()
            .position(|name| *name == at_vertex)
            .expect("a point is created");
        let merged = SketchEdit::MergePoints {
            keep: created(0, index),
            remove: named(&s.point(points(&s, id).shoulder).name),
        };
        let after = s.edit(&[take, merged]).expect("the conic goes there").0;
        let is = placed(&after, id);
        assert!(is.shoulder.coincides(vertex, LINEAR_RESOLUTION), "{is:?}");
        assert!(is.is_on_the_side_of(&was), "{is:?}");
        // The shoulder is asked to be elsewhere, and gives way a little as well.
        assert!((fullness(&after, id) - 0.6).abs() < 1e-2, "{is:?}");
    }
}

#[test]
fn a_drag_of_the_shoulder_changes_the_fullness_alone() {
    let mut s = empty();
    let id = slanted(&mut s, 0.4);
    let s = solved(&s);
    let c = points(&s, id);
    // The place at a fraction of the way from the middle of the chord to the apex, and beside it.
    let at = |s: &Sketch, rho: f64, aside: f64| {
        let truth = Implicit::of(s, id);
        let middle = (truth.start + truth.end) * 0.5;
        let median = truth.apex - middle;
        middle + median * rho + median.perpendicular() * aside
    };
    let drag = |s: &Sketch, target: Vec2| {
        let dragged = s
            .drag(&s.point(c.shoulder).name, target.with_z(0.0))
            .expect("it follows");
        for p in [c.start, c.end, c.apex] {
            assert!(
                dragged.point(p).position.dist(s.point(p).position) < 1e-9,
                "the triangle stays"
            );
        }
        assert!(
            dragged.entity_curve(id).is_ok(),
            "a conic at every place of the pointer"
        );
        fullness(&dragged, id)
    };
    for (rho, aside) in [(0.7, 0.0), (0.7, 0.8), (0.2, -2.0), (0.5, 0.1)] {
        assert!((drag(&s, at(&s, rho, aside)) - rho).abs() < 1e-8);
    }
    // Beyond the chord and beyond the apex it stops before them.
    assert!((drag(&s, at(&s, -1.0, 0.0)) - 0.01).abs() < 1e-8);
    assert!((drag(&s, at(&s, 3.0, 0.0)) - 0.99).abs() < 1e-8);
    // Fuller already than a drag takes it: it stays as it is there, and comes back.
    let (fuller, _) = s
        .edit(&[by_name(
            &s,
            Constraint::Value(V::Rho {
                conic: id,
                value: 0.996,
            }),
        )])
        .expect("a full conic");
    let held = fuller
        .constraints()
        .map(|(_, c)| c.name.clone())
        .last()
        .expect("the dimension");
    let free = fuller.remove_constraint(&held).expect("without it");
    assert!((drag(&free, at(&free, 3.0, 0.0)) - 0.996).abs() < 1e-7);
    assert!((drag(&free, at(&free, 0.5, 0.0)) - 0.5).abs() < 1e-7);
    // Where a dimension holds the fullness, the shoulder takes the triangle along.
    let (held, _) = s
        .edit(&[by_name(&s, Constraint::Value(V::Rho { conic: id, value: 0.4 }))])
        .expect("held");
    let target = s.point(c.shoulder).position + Vec3::new(4.0, 2.0, 0.0);
    let dragged = held.drag(&s.point(c.shoulder).name, target).expect("it follows");
    assert!(dragged.point(c.shoulder).position.dist(target) < 1e-2);
    assert!((fullness(&dragged, id) - 0.4).abs() < 1e-7);
}

/// The middle of the chord lies on the line from the apex through the shoulder, 1 / (1 − ρ) times as far from the apex.
#[test]
fn the_ends_go_as_far_with_the_shoulder_as_a_held_fullness_and_a_held_apex_make_them_and_come_back() {
    for rho in [0.2, 0.7, 0.9] {
        let mut s = empty();
        let id = slanted(&mut s, rho);
        let c = points(&s, id);
        fix(&mut s, c.apex);
        constrain(&mut s, Constraint::Value(V::Rho { conic: id, value: rho }));
        let s = solved(&s);
        let shoulder = s.point(c.shoulder).name.clone();
        let (from, way) = (s.point(c.shoulder).position, Vec3::new(1.5, -1.0, 0.0));
        let dragged = s.drag(&shoulder, from + way).expect("it follows");
        // It stays a little behind, the ends hold it back by how far they have to go.
        assert!(
            dragged.point(c.shoulder).position.dist(from + way) < 0.03 * way.length(),
            "{rho}"
        );
        // Both ends by the same way: the chord neither turns nor gets longer.
        let gone = dragged.point(c.shoulder).position - from;
        for end in [c.start, c.end] {
            let to = s.point(end).position + gone * (1.0 / (1.0 - rho));
            let left = dragged.point(end).position.dist(to);
            assert!(left < 1e-6, "{rho}: {left}");
        }
        assert_eq!(dragged.point(c.apex).position, s.point(c.apex).position);

        let mut back = dragged;
        for _ in 0..3 {
            back = back.drag(&shoulder, from).expect("it comes back");
        }
        for end in [c.start, c.end] {
            let left = back.point(end).position.dist(s.point(end).position);
            assert!(left < 1e-3, "{rho}: {left}");
        }
    }
}

/// Without a dimension of the fullness: the shoulder is the middle of a line from the middle of the chord to the apex,
/// so the conic is an arc of a parabola wherever its corners go.
#[test]
fn a_fullness_that_a_construction_holds_lets_a_drag_of_the_shoulder_take_the_triangle_along() {
    let mut s = empty();
    let id = slanted(&mut s, 0.5);
    let c = points(&s, id);
    let chord = line(&mut s, c.start, c.end);
    let middle = (s.point(c.start).position + s.point(c.end).position) * 0.5;
    let middle = point(&mut s, middle.x, middle.y);
    let median = line(&mut s, middle, c.apex);
    for (point, curve) in [(middle, chord), (c.shoulder, median)] {
        constrain(&mut s, geometric(G::Midpoint { point, curve }));
    }
    let s = solved(&s);
    assert!(s.analysis().is_fullness_held(&s.entity(id).name));
    let to = s.point(c.shoulder).position + Vec3::new(4.0, 2.0, 0.0);
    let dragged = s.drag(&s.point(c.shoulder).name, to).expect("it follows");
    assert!(dragged.point(c.shoulder).position.dist(to) < 1e-2);
    assert!((fullness(&dragged, id) - 0.5).abs() < 1e-7);
}

#[test]
fn a_dragged_curve_moves_by_all_its_points() {
    let mut s = empty();
    let id = slanted(&mut s, 0.6);
    let s = solved(&s);
    let shift = Vec3::new(7.0, -3.0, 0.0);
    let grab = curve_of(&s, id).eval(0.3);
    let pulls = s.entity_pulls(&s.entity(id).name, grab, grab + shift).expect("a conic");
    assert_eq!(pulls.len(), 4);
    let moved = s.drag_pulls(&pulls).expect("it follows");
    let c = points(&s, id);
    for p in [c.start, c.end, c.apex, c.shoulder] {
        assert!(moved.point(p).position.dist(s.point(p).position + shift) < 1e-9);
    }
    assert!(pulls.iter().all(|pull| matches!(pull, DragPull::Point { .. })));
}

#[test]
fn the_shoulder_of_one_conic_ends_another() {
    // A chain: the second conic starts at the shoulder of the first, the third ends there and at the second's.
    let mut s = empty();
    let first = slanted(&mut s, 0.4);
    let at = points(&s, first).shoulder;
    let [end, apex] = [(20.0, 12.0), (12.0, 16.0)].map(|(x, y)| point(&mut s, x, y));
    let (from, to) = (s.point(at).position, s.point(end).position);
    let middle = (from + to) * 0.5;
    let shoulder = middle + (s.point(apex).position - middle) * 0.7;
    let shoulder = point(&mut s, shoulder.x, shoulder.y);
    let second = entity(
        &mut s,
        EntityGeometry::Conic(ConicEntity {
            start: at,
            end,
            apex,
            shoulder,
        }),
    );
    let s = solved(&s);
    let moved = s
        .drag(&s.point(points(&s, first).apex).name, Vec3::new(2.0, 25.0, 0.0))
        .expect("it follows");
    assert!(
        (fullness(&moved, first) - 0.4).abs() < 1e-6,
        "{}",
        fullness(&moved, first)
    );
    assert!(
        (fullness(&moved, second) - 0.7).abs() < 0.05,
        "{}",
        fullness(&moved, second)
    );
}

/// How far the direction `a` is from being parallel to `b`, as a sine.
fn slant(a: Vec2, b: Vec2) -> f64 {
    a.cross(b).abs() / (a.length() * b.length())
}

#[test]
fn a_conic_is_tangent_at_its_ends_to_what_lies_there() {
    for rho in [0.05, 0.5, 0.9] {
        let mut s = empty();
        let id = slanted(&mut s, rho);
        let c = points(&s, id);
        // A line and an arc at the ends they share, a circle and a line that an end is held on.
        let far = point(&mut s, -4.0, -9.0);
        let straight = line(&mut s, far, c.start);
        let [center, mid, tip] = [(17.0, 2.0), (18.0, 6.5), (21.0, 4.0)].map(|(x, y)| point(&mut s, x, y));
        let round = arc(&mut s, center, c.end, mid, tip);
        let s = solved(&s);
        let tangent =
            |s: &Sketch, a: EntityId, b: EntityId| by_name(s, geometric(G::Tangent { curve_a: a, curve_b: b }));
        let (after, _) = s
            .edit(&[tangent(&s, straight, id), tangent(&s, id, round)])
            .expect("tangent at both ends");
        assert_eq!(
            after.analysis().degrees_of_freedom + 2,
            s.analysis().degrees_of_freedom,
            "one for each"
        );
        let curve = curve_of(&after, id);
        let along = after.point(c.start).position - after.point(far).position;
        assert!(slant(curve.derivative(0.0).xy(), along.xy()) < 1e-7);
        let arm = after.point(c.end).position - after.point(center).position;
        assert!(curve.derivative(1.0).xy().dot(arm.xy()).abs() < 1e-6 * curve.derivative(1.0).length() * arm.length());
        assert!(
            (fullness(&after, id) - rho).abs() < 1e-6,
            "{rho}: {}",
            fullness(&after, id)
        );

        let mut s = empty();
        let id = slanted(&mut s, rho);
        let c = points(&s, id);
        let center = point(&mut s, -3.0, 2.0);
        let around = circle(&mut s, center, 6.0);
        let [from, to] = [(8.0, 1.0), (20.0, 8.0)].map(|(x, y)| point(&mut s, x, y));
        let along = line(&mut s, from, to);
        let s = solved(&s);
        let on = |p: SketchPointId, e: EntityId| by_name(&s, geometric(G::PointOnCurve { point: p, curve: e }));
        let (after, _) = s
            .edit(&[
                on(c.start, around),
                on(c.end, along),
                tangent(&s, around, id),
                tangent(&s, along, id),
            ])
            .expect("tangent where the ends are held");
        let curve = curve_of(&after, id);
        let arm = after.point(c.start).position - after.point(center).position;
        assert!(curve.derivative(0.0).xy().dot(arm.xy()).abs() < 1e-6 * curve.derivative(0.0).length() * arm.length());
        let way = after.point(to).position - after.point(from).position;
        assert!(slant(curve.derivative(1.0).xy(), way.xy()) < 1e-7);
        // Without a point of both, at the shoulder, and beside a curve the conic only passes there is no tangency.
        let refused = |s: &Sketch, a: EntityId, b: EntityId, names: EntityId| {
            assert_eq!(
                s.edit(&[tangent(s, a, b)]).map(drop),
                Err(SketchError::WrongEntityKind(s.entity(names).name.clone()))
            );
        };
        refused(&s, id, along, id);
        refused(&s, around, id, id);
        let (at_shoulder, _) = s.edit(&[on(c.shoulder, along)]).expect("the shoulder is held");
        refused(&at_shoulder, along, id, id);
        let (from_on, _) = s
            .edit(&[on(from, id)])
            .expect("an end of the line is held on the conic");
        refused(&from_on, along, id, id);
    }
}

#[test]
fn a_spline_through_points_continues_a_conic_from_its_ends_alone() {
    for rho in [0.05, 0.5, 0.9] {
        let mut s = empty();
        let id = slanted(&mut s, rho);
        let c = points(&s, id);
        let [middle, tip] = [(-3.0, -4.0), (-9.0, -5.0)].map(|(x, y)| point(&mut s, x, y));
        let through = |points: Vec<SketchPointId>| {
            EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points,
                ends: CubicEnds::Open([None, None]),
                nodes: None,
            })
        };
        let spline = entity(&mut s, through(vec![c.start, middle, tip]));
        let from_inside = entity(&mut s, through(vec![c.shoulder, tip]));
        let s = solved(&s);
        let relation = |a: EntityId, b: EntityId| by_name(&s, geometric(G::Tangent { curve_a: a, curve_b: b }));
        let (after, _) = s.edit(&[relation(spline, id)]).expect("tangent at the end they share");
        let [conic, beside] = [id, spline].map(|e| curve_of(&after, e).derivative(0.0).xy());
        assert!(slant(conic, beside) < 1e-7, "{rho}");
        assert!((fullness(&after, id) - rho).abs() < 1e-6, "{rho}");
        let across = |a: EntityId, b: EntityId| by_name(&s, geometric(G::Perpendicular { curve_a: a, curve_b: b }));
        let (after, _) = s.edit(&[across(spline, id)]).expect("across at the end they share");
        let [conic, beside] = [id, spline].map(|e| curve_of(&after, e).derivative(0.0).normalized());
        let cosine = conic.expect("a direction").dot(beside.expect("a direction"));
        assert!(cosine.abs() < 1e-7, "{rho}");
        // At the shoulder the conic has no tangent to relate.
        for refused in [relation(from_inside, id), across(from_inside, id)] {
            assert_eq!(
                s.edit(&[refused]).map(drop),
                Err(SketchError::WrongEntityKind(s.entity(id).name.clone()))
            );
        }
    }
}

/// The curvature of a curve with its sign, and its change along the length, at an end of the range by one-sided
/// samples inside it.
fn curvature(curve: &Curve, t: f64) -> f64 {
    let d = curve.derivatives(t, 2);
    let speed = d.at(1).length();
    d.at(1).xy().cross(d.at(2).xy()) / (speed * speed * speed)
}

#[test]
fn a_spline_by_control_points_continues_a_conic_in_its_curvature_and_in_its_change() {
    for rho in [0.2, 0.5, 0.8] {
        for at_end in [false, true] {
            let mut s = empty();
            let id = slanted(&mut s, rho);
            let c = points(&s, id);
            let (joint, away) = if at_end { (c.end, 1.0) } else { (c.start, -1.0) };
            for p in [c.start, c.end, c.apex, c.shoulder] {
                fix(&mut s, p);
            }
            let from = s.point(joint).position;
            let mut on_spline = vec![joint];
            for k in 1..6 {
                let k = f64::from(k);
                on_spline.push(point(&mut s, from.x + away * 2.0 * k, from.y - 1.2 * k + 0.1 * k * k));
            }
            let spline = entity(
                &mut s,
                EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                    points: on_spline,
                    degree: 5,
                    closed: false,
                    knots: None,
                }),
            );
            let s = solved(&s);
            let (after, _) = s
                .edit(&[by_name(
                    &s,
                    geometric(G::G3 {
                        curve_a: id,
                        curve_b: spline,
                    }),
                )])
                .expect("it continues the conic");
            let (one, other) = (curve_of(&after, id), curve_of(&after, spline));
            let t = if at_end { 1.0 } else { 0.0 };
            let direction = one.derivative(t).xy();
            let continued = other.derivative(0.0).xy() * away;
            assert!(slant(direction, continued) < 1e-6 && direction.dot(continued) > 0.0);
            assert!(
                (curvature(&one, t) - away * curvature(&other, 0.0)).abs() < 1e-5,
                "{rho}: the curvature"
            );
            // The change of the curvature along the length, by quotients inside each curve.
            let change = |curve: &Curve, t: f64, inwards: f64| {
                let k = |h: f64| curvature(curve, t + inwards * h);
                let h = 1e-5;
                (4.0 * k(h) - k(2.0 * h) - 3.0 * k(0.0)) / (2.0 * h) / curve.derivative(t).length() * inwards
            };
            let changes = [
                change(&one, t, if at_end { -1.0 } else { 1.0 }),
                change(&other, 0.0, 1.0),
            ];
            assert!(
                (changes[0] - changes[1]).abs() < 1e-4 * (1.0 + changes[0].abs()),
                "{rho}: {changes:?}"
            );
        }
    }
}

#[test]
fn a_bridge_continues_a_conic_from_its_ends_and_takes_no_place_inside_it() {
    for rho in [0.1, 0.5, 0.9] {
        for continuity in [Continuity::G1, Continuity::G2, Continuity::G3] {
            // From the end of one conic to the start of another.
            let mut s = empty();
            let first = slanted(&mut s, rho);
            let at = Vec2::new;
            let second = conic(&mut s, at(25.0, 2.0), at(40.0, 1.0), at(34.0, 12.0), 0.6);
            let s = solved(&s);
            let end = |s: &Sketch, conic: EntityId, contact: BridgeContact<SketchPointId>| BridgeEnd {
                curve: named(&s.entity(conic).name),
                contact: match contact {
                    BridgeContact::End(p) => BridgeContact::End(named(&s.point(p).name)),
                    BridgeContact::Near { near, flip } => BridgeContact::Near { near, flip },
                },
                continuity,
                tension: 1.0,
            };
            let from = BridgeContact::End(points(&s, first).end);
            let to = BridgeContact::End(points(&s, second).start);
            let ends = [end(&s, first, from), end(&s, second, to)];
            let (after, created) = s.edit(&[SketchEdit::Bridge { ends }]).expect("bridged");
            let bridge = curve_of(&after, after.entity_id(&created[0][0]).expect("the bridge"));
            let sides = [
                (curve_of(&after, again(&s, first, &after)), 1.0, 0.0),
                (curve_of(&after, again(&s, second, &after)), 0.0, 1.0),
            ];
            for (side, t, u) in sides {
                let (d, e) = (side.derivatives(t, 2), bridge.derivatives(u, 2));
                assert!(d.at(0).dist(e.at(0)) < 1e-7);
                assert!(slant(d.at(1).xy(), e.at(1).xy()) < 1e-6 && d.at(1).dot(e.at(1)) > 0.0);
                if continuity != Continuity::G1 {
                    let (a, b) = (curvature(&side, t), curvature(&bridge, u));
                    assert!((a - b).abs() < 1e-5 * (1.0 + a.abs()), "{rho} {continuity:?}: {a} {b}");
                }
            }
            // The place nearest to an end is that end; one inside the conic holds no point at a fraction of it.
            let near = |t: f64| BridgeContact::Near {
                near: curve_of(&s, first).eval(t),
                flip: false,
            };
            let at_end = [end(&s, first, near(1.0)), end(&s, second, to)];
            assert!(s.edit(&[SketchEdit::Bridge { ends: at_end }]).is_ok());
            let inside = [end(&s, first, near(0.4)), end(&s, second, to)];
            assert_eq!(
                s.edit(&[SketchEdit::Bridge { ends: inside }]).map(drop),
                Err(SketchError::WrongEntityKind(s.entity(first).name.clone()))
            );
        }
    }
}

#[test]
fn a_part_of_a_conic_is_the_same_conic() {
    for (what, [start, end, apex]) in triangles()
        .into_iter()
        .filter(|(what, _)| *what != "tiny" && *what != "flat")
    {
        for rho in FULLNESSES {
            for at in [0.1, 0.5, 0.83] {
                let mut s = empty();
                let id = conic(&mut s, start, end, apex, rho);
                let s = solved(&s);
                let whole = curve_of(&s, id);
                let truth = Implicit::of(&s, id);
                let cut = whole.eval(at);
                let c = points(&s, id);
                let (after, names) = s
                    .split(&s.entity(id).name, SplitPlace::Nearest(cut))
                    .unwrap_or_else(|e| panic!("{what}, {rho}, {at}: {e:?}"));
                let pieces = [0, 1].map(|k| after.entity_id(&names[k]).expect("a piece"));
                let middle = points(&after, pieces[0]).end;
                assert_eq!(points(&after, pieces[1]).start, middle, "they meet at the cut");
                let moved = after.point(middle).position.dist(cut);
                assert!(moved < 1e-6, "{what}, {rho}, {at}: the cut moved by {moved}");
                assert_eq!(
                    (points(&after, pieces[0]).start, points(&after, pieces[1]).end),
                    (c.start, c.end)
                );
                let mut far = 0.0_f64;
                for piece in pieces {
                    let part = curve_of(&after, piece);
                    for k in 0..=20 {
                        far = far.max(truth.distance(part.eval(f64::from(k) / 20.0).xy()));
                    }
                }
                assert!(far < 1e-6, "{what}, {rho}, {at}: {far} off");
                // The original is gone with its apex, its shoulder and its legs; the pieces have two legs each.
                assert!(after.entity_id(&s.entity(id).name).is_err());
                assert!(!after.has_point(c.apex) && !after.has_point(c.shoulder));
                assert_eq!(after.own_entities().filter(|(_, e)| e.construction).count(), 4);
                // They stay tangent where they meet, whatever moves.
                let ties: Vec<_> = after.constraints().map(|(_, c)| c.constraint.clone()).collect();
                assert_eq!(
                    ties,
                    [geometric(G::Tangent {
                        curve_a: pieces[0],
                        curve_b: pieces[1]
                    })]
                );
            }
        }
    }
}

#[test]
fn a_trim_leaves_the_conic_up_to_the_cut_and_lets_go_of_its_fullness() {
    let mut s = empty();
    let id = slanted(&mut s, 0.7);
    constrain(&mut s, Constraint::Value(V::Rho { conic: id, value: 0.7 }));
    let [below, above] = [(8.0, -20.0), (8.0, 20.0)].map(|(x, y)| point(&mut s, x, y));
    let cutter = line(&mut s, below, above);
    let c = points(&s, id);
    // A relation at each end, one of the direction of a leg, and a point on the curve.
    let [low, right] = [(-3.0, -6.0), (20.0, 3.0)].map(|(x, y)| point(&mut s, x, y));
    let (at_start, at_end) = (line(&mut s, low, c.start), line(&mut s, c.end, right));
    constrain(
        &mut s,
        geometric(G::Tangent {
            curve_a: at_start,
            curve_b: id,
        }),
    );
    constrain(
        &mut s,
        geometric(G::Tangent {
            curve_a: id,
            curve_b: at_end,
        }),
    );
    let on = point(&mut s, 4.0, 5.0);
    constrain(&mut s, geometric(G::PointOnCurve { point: on, curve: id }));
    let s = solved(&s);
    let truth = Implicit::of(&s, id);
    let pick = curve_of(&s, id).eval(0.9);
    let after = s.trim(&s.entity(id).name, pick).expect("it is cut");
    let (piece, _) = after
        .own_entities()
        .find(|(_, e)| matches!(e.geometry, EntityGeometry::Conic(_)))
        .expect("the piece");
    let part = curve_of(&after, piece);
    for k in 0..=20 {
        assert!(truth.distance(part.eval(f64::from(k) / 20.0).xy()) < 1e-6);
    }
    let new = points(&after, piece);
    assert_eq!(new.start, c.start);
    assert!((after.point(new.end).position.x - 8.0).abs() < 1e-6, "at the cutter");
    assert!(after.has_point(c.end) && !after.has_point(c.apex) && !after.has_point(c.shoulder));
    let left: Vec<_> = after.constraints().map(|(_, c)| c.constraint.clone()).collect();
    assert!(left.contains(&geometric(G::Tangent {
        curve_a: again(&s, at_start, &after),
        curve_b: piece
    })));
    assert!(left.contains(&geometric(G::PointOnCurve {
        point: on,
        curve: piece
    })));
    assert!(left.contains(&geometric(G::PointOnCurve {
        point: new.end,
        curve: again(&s, cutter, &after)
    })));
    assert_eq!(
        left.len(),
        3,
        "the fullness and the tangency at the end that is gone went: {left:?}"
    );
}

#[test]
fn a_conic_that_runs_along_its_legs_is_cut_at_a_line_across_and_not_beside_its_ends() {
    // Beside an end the conic stays within the resolution of its leg over many times that length.
    for size in [0.1, 1.0, 30.0] {
        for rho in [0.5, 0.9, 0.98, 0.999] {
            let mut s = empty();
            let (start, end) = (Vec2::new(964.4, -1092.6) * size, Vec2::new(-1200.0, 300.0) * size);
            let id = conic(&mut s, start, end, Vec2::ZERO, rho);
            let [below, above] = [-2000.0, 2000.0].map(|y| point(&mut s, -300.0 * size, y * size));
            line(&mut s, below, above);
            let s = solved(&s);
            // Picked near the apex, right of the line, and near the end, left of it.
            for (at, kept) in [(0.5, end), (0.9999, start)] {
                let what = format!("{size}, {rho}, {at}");
                let pick = curve_of(&s, id).eval(at);
                let after = s
                    .trim(&s.entity(id).name, pick)
                    .unwrap_or_else(|e| panic!("{what}: {e:?}"));
                let pieces: Vec<EntityId> = after
                    .own_entities()
                    .filter(|(_, e)| matches!(e.geometry, EntityGeometry::Conic(_)))
                    .map(|(piece, _)| piece)
                    .collect();
                assert_eq!(pieces.len(), 1, "{what}");
                let c = placed(&after, pieces[0]);
                let [own, cut] = match kept == end {
                    true => [c.end, c.start],
                    false => [c.start, c.end],
                };
                assert!((own.xy() - kept).length() < 1e-6, "{what}: {c:?}");
                assert!((cut.x + 300.0 * size).abs() < 1e-6, "{what}: {c:?}");
            }
        }
    }
}

#[test]
fn the_middle_of_a_conic_leaves_two_pieces_that_do_not_meet() {
    let mut s = empty();
    let id = slanted(&mut s, 0.5);
    for x in [6.0, 10.0] {
        let [below, above] = [(x, -20.0), (x, 20.0)].map(|(x, y)| point(&mut s, x, y));
        line(&mut s, below, above);
    }
    let s = solved(&s);
    let truth = Implicit::of(&s, id);
    let after = s
        .trim(&s.entity(id).name, curve_of(&s, id).eval(0.5))
        .expect("it is cut");
    let pieces: Vec<EntityId> = after
        .own_entities()
        .filter(|(_, e)| matches!(e.geometry, EntityGeometry::Conic(_)))
        .map(|(id, _)| id)
        .collect();
    assert_eq!(pieces.len(), 2);
    for &piece in &pieces {
        let part = curve_of(&after, piece);
        assert!((0..=20).all(|k| truth.distance(part.eval(f64::from(k) / 20.0).xy()) < 1e-6));
    }
    assert!(
        after
            .constraints()
            .all(|(_, c)| matches!(c.constraint, Constraint::Geometric(G::PointOnCurve { .. }))),
        "nothing ties them"
    );
}

/// What holds the apex when its conic is cut.
#[test]
fn an_apex_that_is_cut_off_goes_with_what_held_it_unless_something_else_uses_it() {
    let cut = |s: &Sketch, id: EntityId| {
        let s = solved(s);
        let (after, _) = s
            .split(&s.entity(id).name, SplitPlace::Nearest(curve_of(&s, id).eval(0.4)))
            .expect("it is split");
        after
    };
    // Fixed, and by two dimensions.
    let mut s = empty();
    let id = slanted(&mut s, 0.5);
    let apex = points(&s, id).apex;
    fix(&mut s, apex);
    let after = cut(&s, id);
    assert!(!after.has_point(apex));
    assert_eq!(after.constraints().count(), 1, "the tangency of the pieces");
    // The corner of two lines of the user: it stays, and is not on the curve.
    let mut s = empty();
    let id = slanted(&mut s, 0.5);
    let apex = points(&s, id).apex;
    let far = point(&mut s, 30.0, 30.0);
    line(&mut s, apex, far);
    fix(&mut s, apex);
    let after = cut(&s, id);
    assert!(after.has_point(apex));
    assert_eq!(after.constraints().count(), 2, "its relation and the tangency");
    // The origin.
    let mut s = empty();
    let origin = s.origin();
    let [start, end] = [(-5.0, -4.0), (5.0, -6.0)].map(|(x, y)| point(&mut s, x, y));
    let shoulder = point(&mut s, 0.0, -2.5);
    let id = entity(
        &mut s,
        EntityGeometry::Conic(ConicEntity {
            start,
            end,
            apex: origin,
            shoulder,
        }),
    );
    s.add_legs(id);
    let after = cut(&s, id);
    assert!(after.has_point(origin));
    assert_eq!(after.constraints().count(), 1, "the tangency of the pieces");
}

#[test]
fn a_deleted_conic_takes_its_legs_and_its_points_with_it() {
    let mut s = empty();
    let before = s.points().count();
    let id = slanted(&mut s, 0.5);
    let s = solved(&s);
    let after = s.remove_entity(&s.entity(id).name).expect("deleted");
    assert_eq!((after.own_entities().count(), after.points().count()), (0, before));
    // Deleted by one of its points it goes as well.
    let c = points(&s, id);
    for p in [c.apex, c.shoulder, c.start] {
        let point = named(&s.point(p).name);
        let (after, _) = s.edit(&[SketchEdit::RemovePoint { point }]).expect("deleted");
        assert!(after.entity_id(&s.entity(id).name).is_err());
        assert_eq!(
            (after.own_entities().count(), after.points().count()),
            (0, before),
            "{p:?}"
        );
    }
}

#[test]
fn what_a_conic_does_not_take_names_the_right_object() {
    let mut s = empty();
    let id = slanted(&mut s, 0.5);
    let c = points(&s, id);
    let [from, to] = [(0.0, -5.0), (20.0, -6.0)].map(|(x, y)| point(&mut s, x, y));
    let straight = line(&mut s, from, to);
    let center = point(&mut s, 30.0, 10.0);
    let round = circle(&mut s, center, 4.0);
    let s = solved(&s);
    let wrong = |e: EntityId| Err(SketchError::WrongEntityKind(s.entity(e).name.clone()));
    let refused: Vec<(Constraint<SketchPointId, EntityId>, EntityId)> = vec![
        (geometric(G::Midpoint { point: from, curve: id }), id),
        (geometric(G::EqualRadius { a: round, b: id }), id),
        (geometric(G::Concentric { a: id, b: round }), id),
        (
            geometric(G::Parallel {
                line_a: straight,
                line_b: id,
            }),
            id,
        ),
        (geometric(G::HorizontalLine { line: id }), id),
        (Constraint::Value(V::Radius { circle: id, value: 3.0 }), id),
        (Constraint::Value(V::Diameter { circle: id, value: 3.0 }), id),
        (Constraint::Value(V::ArcAngle { arc: id, value: 1.0 }), id),
        (
            Constraint::Value(V::Rho {
                conic: straight,
                value: 0.5,
            }),
            straight,
        ),
        (
            Constraint::Value(V::Rho {
                conic: round,
                value: 0.5,
            }),
            round,
        ),
        (
            geometric(G::CurvatureContinuous {
                curve_a: id,
                curve_b: straight,
            }),
            id,
        ),
        // A circle has no end to go on from.
        (
            geometric(G::G3 {
                curve_a: id,
                curve_b: round,
            }),
            round,
        ),
        (
            geometric(G::Tangent {
                curve_a: id,
                curve_b: round,
            }),
            id,
        ),
    ];
    for (constraint, named) in refused {
        assert_eq!(
            s.edit(&[by_name(&s, constraint.clone())]).map(drop),
            wrong(named),
            "{constraint:?}"
        );
    }
    for value in [0.0, 1.0, -0.2, 1.5] {
        let out = s.edit(&[by_name(&s, Constraint::Value(V::Rho { conic: id, value }))]);
        assert!(
            out.map(drop) == Err(SketchError::OutOfRange(ValueRange::Fraction)),
            "{value}"
        );
    }
    // It does not grow.
    let grown = SketchEdit::Extend {
        entity: named(&s.entity(id).name),
        end: named(&s.point(c.end).name),
        target: named(&s.entity(straight).name),
    };
    assert_eq!(s.edit(&[grown]).map(drop), wrong(id));
    // An edit in space refuses it by its name.
    let spatial = Sketch::new_spatial(s.name().clone(), ground());
    let mut edits: Vec<SketchEdit> = [(0.0, 0.0), (10.0, 0.0), (4.0, 6.0), (4.5, 3.0)]
        .map(|(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 1.0),
        })
        .to_vec();
    let r = |k: usize| SketchRef::Created { edit: k, index: 0 };
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Conic(ConicEntity {
            start: r(0),
            end: r(1),
            apex: r(2),
            shoulder: r(3),
        }),
        construction: false,
    });
    assert!(matches!(spatial.edit(&edits), Err(SketchError::PlanarOnly(Some(_)))));
}

#[test]
fn the_smart_dimension_of_a_conic_is_its_fullness() {
    let mut s = empty();
    let id = slanted(&mut s, 0.35);
    let s = solved(&s);
    let name = s.entity(id).name.clone();
    let offered = s
        .dimension_candidates(std::slice::from_ref(&name))
        .expect("a known name");
    assert_eq!(offered.len(), 1);
    assert!((offered[0].measured.value - 0.35).abs() < 1e-12);
    let (dimensioned, dimension) = s.add_constraint(offered[0].constraint.clone()).expect("it holds");
    assert_eq!(placed(&dimensioned, id), placed(&s, id), "adding it moves nothing");
    // From one end of its range to the other, and back.
    let mut now = dimensioned;
    for value in [0.02, 0.98, 0.5, 0.35] {
        now = now.set_value(&dimension, value).expect("it follows");
        assert!((fullness(&now, id) - value).abs() < 1e-7);
        for p in [points(&s, id).start, points(&s, id).end, points(&s, id).apex] {
            assert!(
                now.point(p).position.dist(s.point(p).position) < LINEAR_RESOLUTION,
                "the triangle about stays"
            );
        }
    }
    // Two conics have no dimension between them, and a point none to a conic.
    let origin = s.point(s.origin()).name.clone();
    assert_eq!(s.dimension_candidates(&[origin, name]).expect("known"), Vec::new());
}

#[test]
fn ends_that_only_lie_on_others_still_do_after_another_fullness() {
    // The chord has ends of its own at the places of those of the conic, by no relation: it bounds a region with the
    // conic as long as they lie there to the resolution.
    for size in [1.0, 30.0, 1000.0] {
        let mut s = empty();
        let [start, end, apex] = [(1.0, 1.0), (-1.0, 0.1), (0.3, -1.5)].map(|(x, y)| Vec2::new(x, y) * size);
        let id = conic(&mut s, start, end, apex, 0.4);
        let [a, b] = [start, end].map(|p| point(&mut s, p.x, p.y));
        line(&mut s, a, b);
        constrain(&mut s, Constraint::Value(V::Rho { conic: id, value: 0.8 }));
        let s = solved(&s);
        assert!((fullness(&s, id) - 0.8).abs() < 1e-7);
        assert_eq!(s.regions().expect("one region").len(), 1, "a conic of {size} mm");
    }
}

#[test]
fn a_changed_dimension_does_not_turn_a_conic_over() {
    // The chord horizontal and dimensioned, the apex by its distances from the ends or by the angle of a leg.
    let sides = |s: &Sketch, id: EntityId| {
        let c = placed(s, id);
        (c.end - c.start).xy().cross((c.apex - c.start).xy())
    };
    let mut s = empty();
    let id = conic(&mut s, Vec2::ZERO, Vec2::new(10.0, 0.0), Vec2::new(5.0, 6.0), 0.5);
    let c = points(&s, id);
    fix(&mut s, c.start);
    let (chord, left, right) = (10.0, sqrt(61.0), sqrt(61.0));
    let ways = [(c.start, c.end, chord), (c.start, c.apex, left), (c.end, c.apex, right)];
    let names: Vec<Name> = ways
        .iter()
        .map(|&(a, b, value)| {
            let id = constrain(&mut s, Constraint::Value(V::PointPointDistance { a, b, value }));
            s.constraint(id).name.clone()
        })
        .collect();
    let s = solved(&s);
    let was = sides(&s, id);
    for chord in [1.0, 3.0, 14.0, 15.5] {
        let changed = s.set_value(&names[0], chord).expect("a triangle of these sides");
        assert!(sides(&changed, id) * was > 0.0, "{chord}: the apex stays on its side");
        assert!(
            (fullness(&changed, id) - 0.5).abs() < 1e-6,
            "{chord}: {}",
            fullness(&changed, id)
        );
    }
    for leg in [2.5, 5.0, 17.0] {
        let changed = s.set_value(&names[1], leg).expect("a triangle of these sides");
        assert!(sides(&changed, id) * was > 0.0, "{leg}: the apex stays on its side");
        assert!(
            (fullness(&changed, id) - 0.5).abs() < 1e-6,
            "{leg}: {}",
            fullness(&changed, id)
        );
    }
    // A leg turned by an angle against the horizontal, from steep to flat and beyond the vertical.
    let mut s = empty();
    let id = conic(&mut s, Vec2::ZERO, Vec2::new(10.0, 0.0), Vec2::new(5.0, 6.0), 0.5);
    let c = points(&s, id);
    fix(&mut s, c.start);
    fix(&mut s, c.end);
    let leg = s.leg([c.start, c.apex]).expect("the leg at the start");
    let base = line(&mut s, c.start, c.end);
    let angle = constrain(
        &mut s,
        Constraint::Value(V::Angle {
            line_a: base,
            line_b: leg,
            value: atan2(6.0, 5.0),
            supplementary: false,
        }),
    );
    let s = solved(&s);
    for degrees in [2.0_f64, 30.0, 89.0, 150.0, 178.0] {
        let changed = s
            .set_value(&s.constraint(angle).name, degrees.to_radians())
            .expect("the leg turns");
        assert!(sides(&changed, id) > 0.0, "{degrees}: the apex stays above");
        assert!(changed.entity_curve(id).is_ok(), "{degrees}: still a conic");
        assert!(
            (fullness(&changed, id) - 0.5).abs() < 1e-6,
            "{degrees}: {}",
            fullness(&changed, id)
        );
    }
}

#[test]
fn a_conic_drawn_far_off_and_very_small_is_solved_like_every_other() {
    for (what, [start, end, apex]) in triangles() {
        for rho in FULLNESSES {
            let mut s = empty();
            let id = conic(&mut s, start, end, apex, rho);
            let s = solved(&s);
            assert_eq!(s.analysis().degrees_of_freedom, 7, "{what}, {rho}");
            let (held, _) = s
                .edit(&[by_name(&s, Constraint::Value(V::Rho { conic: id, value: rho }))])
                .unwrap_or_else(|e| panic!("{what}, {rho}: {e:?}"));
            assert_eq!(held.analysis().degrees_of_freedom, 6, "{what}, {rho}");
            assert!(held.entity_curve(id).is_ok());
        }
    }
}

#[test]
fn the_circular_arc_is_a_conic() {
    // Equal legs and the fullness of w = cos(half the turn): the points lie on the circle.
    for turn in [0.3_f64, 1.5, 3.0] {
        let (sin, cos) = sin_cos(turn / 2.0);
        let (radius, w) = (20.0, cos);
        let mut s = empty();
        let id = conic(
            &mut s,
            Vec2::new(-radius * sin, radius * cos),
            Vec2::new(radius * sin, radius * cos),
            Vec2::new(0.0, radius / cos),
            w / (1.0 + w),
        );
        let curve = curve_of(&s, id);
        for k in 0..=20 {
            let off = curve.eval(f64::from(k) / 20.0).length() - radius;
            assert!(off.abs() < 1e-7 * radius, "{turn}: {off}");
        }
    }
}

/// A conic whose position is within the resolutions of the solver after an edit that changes nothing: the constants the
/// tests of this file rest on are those of the solver.
#[test]
fn a_solved_conic_stays_as_it_is() {
    let mut s = empty();
    let id = slanted(&mut s, 0.4);
    let c = points(&s, id);
    let place = s.point(c.shoulder).position;
    s.set_position(c.shoulder, place + Vec3::new(0.5 * CONSTRAINT_RESOLUTION, 0.0, 0.0));
    let once = solved(&s);
    let twice = solved(&once);
    assert!(once.point(c.shoulder).position.dist(place) < LINEAR_RESOLUTION);
    assert_eq!(placed(&once, id), placed(&twice, id));
}

#[test]
fn two_points_close_together_on_a_conic_are_met_as_closely_as_one() {
    // Both ask for nearly the same fullness: what tells their equations apart is a thousandth of a millimetre.
    let mut s = empty();
    let [start, end, apex] = [(-30.0, 0.0), (30.0, 0.0), (-26.0, 38.0)].map(|(x, y)| Vec2::new(x, y));
    let id = conic(&mut s, start, end, apex, 0.5);
    let on = [(7.0, 9.0), (7.001, 8.9998)].map(|(x, y)| point(&mut s, x, y));
    for p in on {
        fix(&mut s, p);
    }
    let edits = on.map(|point| by_name(&s, Constraint::Geometric(G::PointOnCurve { point, curve: id })));
    let after = s.edit(&edits).expect("a conic passes both").0;
    let system = System::new(&after);
    let residual = system.evaluate(&system.start()).0.max_abs();
    assert!(residual < CONSTRAINT_TARGET, "off by {residual}");
}

#[test]
fn a_residual_within_the_resolution_asks_for_no_other_fullness() {
    // A point on a leg, 0.0133 from the end where the conic touches it: there the two lie 0.7 · 10⁻⁶ apart, which
    // the fullness hardly changes. Held on both it lets the end slide along the leg, not the shoulder by a millimetre.
    let mut s = empty();
    let [start, end, apex] = [(-30.0, 60.0), (0.0, 0.0), (28.5, 13.75)].map(|(x, y)| Vec2::new(x, y));
    let id = conic(&mut s, start, end, apex, 0.665);
    let on = end + (apex - end).normalized().expect("a leg") * 0.0133;
    let held = point(&mut s, on.x, on.y);
    let is_at_the_end = |l: &LineEntity<SketchPointId>| [l.start, l.end].contains(&points(&s, id).end);
    let leg = s
        .entities()
        .find(|(_, e)| matches!(&e.geometry, EntityGeometry::Line(l) if is_at_the_end(l)));
    let leg = leg.expect("the leg at the end").0;
    let edits = [id, leg].map(|curve| SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(G::PointOnCurve {
            point: SketchRef::Name(s.point(held).name.clone()),
            curve: SketchRef::Name(s.entity(curve).name.clone()),
        }),
    });
    let after = s.edit(&edits).expect("holds already").0;
    let (was, is) = (placed(&s, id), placed(&after, id));
    assert!(
        is.shoulder.dist(was.shoulder) < 0.02,
        "moved by {}",
        is.shoulder.dist(was.shoulder)
    );
    assert!((fullness(&after, id) - 0.665).abs() < 1e-3);
}

#[test]
fn sharp_conics_that_cross_twice_within_an_eighth_bound_all_their_regions() {
    // Each pair crosses four times, twice near the tip of one, so close that the parameter of the other hardly moves:
    // a conic and its image at a line through it, and a nearly straight tip that pokes through the leg of another.
    // Four crossings and six pieces between them bound three regions.
    let pairs = [
        [
            ([(0.0, 0.0), (0.0, 9.147268917218076), (25.0, 40.0)], 0.9489),
            ([(40.0, 0.0), (40.0, 9.147268917218076), (15.0, 40.0)], 0.9489),
        ],
        [
            (
                [
                    (0.0, 0.0),
                    (0.7636725223776432, 16.855912487625414),
                    (39.96041150032329, 17.903790174093416),
                ],
                0.7364881517,
            ),
            (
                [
                    (14.999999998792253, 50.000000000455834),
                    (-2.103100309362967, 18.035054548039895),
                    (19.980205750161645, 8.951895087046708),
                ],
                0.999995,
            ),
        ],
    ];
    for (k, pair) in pairs.into_iter().enumerate() {
        let mut s = empty();
        for (points, rho) in pair {
            let [start, end, apex] = points.map(|(x, y)| Vec2::new(x, y));
            conic(&mut s, start, end, apex, rho);
        }
        assert_eq!(s.regions().map(|r| r.len()), Ok(3), "pair {k}");
    }
}

/// The closest solution leaves the start and the apex where they are and turns the conic over, and followed from the
/// start the arc in whose centre it ends comes to nothing.
#[test]
fn a_conic_whose_end_is_merged_past_its_apex_stays_on_its_side() {
    let mut s = empty();
    let ends = [Vec2::new(-40.0, -40.0), Vec2::new(26.4, 10.8)];
    let id = conic(&mut s, ends[0], ends[1], Vec2::new(10.7, 30.6), 0.45);
    let end = points(&s, id).end;
    circle(&mut s, end, 7.0);
    let [center, start, mid, stop] =
        [(-53.4, 8.9), (-10.0, 40.0), (-104.0, -8.0), (0.0, 10.0)].map(|(x, y)| point(&mut s, x, y));
    let around = arc(&mut s, center, start, mid, stop);
    let s = solved(&s);
    let merged = SketchEdit::MergePoints {
        keep: named(&s.point(center).name),
        remove: named(&s.point(end).name),
    };
    let after = s.edit(&[merged]).expect("the points come together").0;
    let was = placed(&s, id);
    let id = again(&s, id, &after);
    let is = placed(&after, id);
    assert!(is.is_on_the_side_of(&was), "{is:?}");
    assert!((fullness(&after, id) - 0.45).abs() < 1e-6, "{}", fullness(&after, id));
    assert!(
        after.entity_curve(again(&s, around, &after)).is_ok(),
        "the arc is still one"
    );
}

/// How far a place of a solved sketch may be off, in mm: five linear resolutions, because a solve ends within one per
/// equation and a place measured here depends on a few.
pub(crate) const OFF: f64 = 5.0 * LINEAR_RESOLUTION;

/// A continuity in the curvature of the two curves, or with `changes` in the change of that as well.
pub(crate) fn continues(s: &Sketch, curve_a: EntityId, curve_b: EntityId, changes: bool) -> SketchEdit {
    by_name(
        s,
        geometric(match changes {
            true => G::G3 { curve_a, curve_b },
            false => G::CurvatureContinuous { curve_a, curve_b },
        }),
    )
}

/// How far a point moved from `before` to `after`.
fn way(before: &Sketch, after: &Sketch, p: SketchPointId) -> f64 {
    before.point(p).position.dist(after.point(p).position)
}

/// A conic from the origin along +x, bending to the left, `rho` full, and an arc of the radius 20 that comes from the
/// left and ends there along +x.
fn beside_an_arc(rho: f64) -> (Sketch, EntityId, EntityId) {
    let mut s = empty();
    let id = conic(&mut s, Vec2::ZERO, Vec2::new(24.0, 14.0), Vec2::new(15.0, 0.0), rho);
    let joint = points(&s, id).start;
    let [center, middle, from] = [(0.0, 20.0), (-12.0, 4.0), (-19.2, 14.4)].map(|(x, y)| point(&mut s, x, y));
    let round = arc(&mut s, center, from, middle, joint);
    (solved(&s), id, round)
}

#[test]
fn a_conic_takes_the_curvature_of_an_arc_by_its_fullness_alone() {
    for rho in [0.1, 0.5, 0.9] {
        for order in [[0, 1], [1, 0]] {
            let (before, id, round) = beside_an_arc(rho);
            let pair = order.map(|k| [id, round][k]);
            let edit = continues(&before, pair[0], pair[1], false);
            let (after, _) = before.edit(&[edit]).expect("they bend to one side");
            assert!(
                apart_in_curvature(&after, pair, false).expect("they meet") < OFF,
                "{rho}"
            );
            let c = points(&after, id);
            let moved = after.points().filter(|&(p, _)| p != c.shoulder);
            for (p, _) in moved {
                assert!(way(&before, &after, p) < OFF, "{rho}: {p:?} moved");
            }
            // ω² = y / (2 κ a²) with y = 14, κ = 1 / 20 and a = 15.
            let weight = sqrt(14.0 * 20.0 / 2.0) / 15.0;
            assert!((fullness(&after, id) - weight / (1.0 + weight)).abs() < 1e-5, "{rho}");
        }
    }
}

#[test]
fn a_conic_that_begins_on_an_arc_goes_on_from_its_end_with_the_same_curvature() {
    // The conic comes back to the end of the arc from another place of its circle, which holds its other end.
    for order in [[0, 1], [1, 0]] {
        for changes in [false, true] {
            let mut s = empty();
            let id = conic(&mut s, Vec2::new(12.0, 4.0), Vec2::ZERO, Vec2::new(7.0, 0.0), 0.5);
            let ends = points(&s, id);
            let [center, middle, from] = [(0.0, 20.0), (-12.0, 4.0), (-19.2, 14.4)].map(|(x, y)| point(&mut s, x, y));
            let round = arc(&mut s, center, from, middle, ends.end);
            constrain(
                &mut s,
                geometric(G::PointOnCurve {
                    point: ends.start,
                    curve: round,
                }),
            );
            let before = solved(&s);
            let pair = order.map(|k| [id, round][k]);
            let (after, _) = before
                .edit(&[continues(&before, pair[0], pair[1], changes)])
                .expect("they bend to one side");
            assert_eq!(after.common_point(id, round), Some(ends.end));
            let apart = apart_in_curvature(&after, pair, changes).expect("they meet");
            assert!(apart < OFF, "{order:?}, {changes}: {apart}");
        }
    }
}

#[test]
fn a_conic_whose_fullness_is_held_takes_the_curvature_of_an_arc_by_its_triangle() {
    let (s, id, round) = beside_an_arc(0.5);
    let held = by_name(&s, Constraint::Value(V::Rho { conic: id, value: 0.5 }));
    let before = s.edit(&[held]).expect("it is as full").0;
    for changes in [false, true] {
        let edit = continues(&before, id, round, changes);
        let (after, _) = before.edit(&[edit]).expect("its triangle gives way");
        assert!(
            apart_in_curvature(&after, [id, round], changes).expect("they meet") < OFF,
            "{changes}"
        );
        assert!((fullness(&after, id) - 0.5).abs() < 1e-6, "{changes}");
    }
}

#[test]
fn a_conic_goes_on_from_a_fixed_curve_in_its_curvature_and_in_the_change_of_it() {
    // A quarter of an ellipse of the semi-axes 30 and 12 about (0, 12), which ends in the origin along +x.
    let frame = Frame::new(Vec3::new(0.0, 12.0, 0.0), Vec3::Z, Vec3::X).expect("a frame");
    let ellipse = Curve::Ellipse(Ellipse::new(frame, 30.0, 12.0));
    for (share, changes) in [(1.0, false), (1.0, true), (0.8, false), (0.8, true)] {
        let mut s = empty();
        let (t0, t1) = (std::f64::consts::PI, std::f64::consts::PI * (1.0 + 0.5 * share));
        let [from, joint] = [t0, t1].map(|t| ellipse.eval(t).xy()).map(|p| point(&mut s, p.x, p.y));
        fix(&mut s, from);
        fix(&mut s, joint);
        let taken = entity(
            &mut s,
            EntityGeometry::FixedCurve(FixedCurveEntity {
                curve: Arc::new(ellipse.clone()),
                t0,
                t1,
                ends: Some([from, joint]),
                on_faces: None,
            }),
        );
        let at = s.point(joint).position.xy();
        let id = conic(&mut s, at, at + Vec2::new(24.0, 14.0), at + Vec2::new(15.0, 0.0), 0.4);
        let c = points(&s, id);
        let before = s
            .edit(&[SketchEdit::MergePoints {
                keep: named(&s.point(joint).name),
                remove: named(&s.point(c.start).name),
            }])
            .expect("they lie on each other")
            .0;
        let (after, _) = before
            .edit(&[continues(&before, taken, id, changes)])
            .expect("the conic goes on");
        let off = apart_in_curvature(&after, [taken, id], changes).expect("they meet");
        assert!(off < OFF, "{share}, {changes}: {off}");
    }
}

#[test]
fn two_conics_meet_in_the_change_of_their_curvature_with_their_corners_about_where_they_are() {
    // The legs at the joint turn by 16°. The closest solution of the equations takes the curvature from both conics,
    // until they run along their legs; there the change of it is none, and no conic is left.
    let mut s = empty();
    let one = conic(
        &mut s,
        Vec2::ZERO,
        Vec2::new(16.79, 12.79),
        Vec2::new(26.04, 7.3),
        0.686,
    );
    let joint = points(&s, one).start;
    let (far, corner) = (Vec2::new(-46.15, 11.98), Vec2::new(-13.01, 0.0));
    let shoulder = far * 0.5 + (corner - far * 0.5) * 0.778;
    let [from, apex, shoulder] = [far, corner, shoulder].map(|p| point(&mut s, p.x, p.y));
    let other = entity(
        &mut s,
        EntityGeometry::Conic(ConicEntity {
            start: from,
            end: joint,
            apex,
            shoulder,
        }),
    );
    let before = solved(&s);
    let (after, _) = before
        .edit(&[continues(&before, one, other, true)])
        .expect("the conics go on into each other");
    assert!(apart_in_curvature(&after, [one, other], true).expect("they meet") < OFF);
    for id in [one, other] {
        let c = points(&after, id);
        for p in [c.start, c.end, c.apex] {
            let moved = way(&before, &after, p);
            assert!(moved < 8.0, "{id:?}: a corner moved by {moved}");
        }
    }
}

#[test]
fn a_conic_that_bends_to_the_other_side_than_an_arc_takes_no_curvature_from_it() {
    let (s, id, round) = beside_an_arc(0.5);
    // The arc below the tangent instead of above it.
    let geometry = s.entity(round).geometry.points();
    let mut before = s.clone();
    for p in geometry {
        let at = s.point(p).position;
        before.set_position(p, Vec3::new(at.x, -at.y, 0.0));
    }
    let before = solved(&before);
    let refused = before.edit(&[continues(&before, id, round, false)]);
    assert!(
        matches!(&refused, Err(SketchError::Degenerate(name)) if *name == before.entity(id).name),
        "{:?}",
        refused.map(drop)
    );
}

#[test]
fn a_continuity_of_the_curvature_that_holds_in_a_cusp_alone_is_refused() {
    // Two arcs of one circle that leave a point to the same side: the one lies on the other.
    let mut s = empty();
    let [center, joint] = [(0.0, 0.0), (10.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let [short, long] = [0.4, 0.9].map(|half| {
        let [middle, end] = [half, 2.0 * half].map(|a| {
            let (sin, cos) = sin_cos(a);
            point(&mut s, 10.0 * cos, 10.0 * sin)
        });
        arc(&mut s, center, joint, middle, end)
    });
    let s = solved(&s);
    let names = |refused: SketchError| matches!(refused, SketchError::NotConverged(Some(_)));
    assert!(s.edit(&[continues(&s, short, long, false)]).is_err_and(names));
}
