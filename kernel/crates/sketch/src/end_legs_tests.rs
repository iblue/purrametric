use pm_geometric_algorithms::prelude::GeometricAlgorithmsCurve;
use pm_geometry::{Continuity, CubicEnds, CurveEval};
use pm_naming::Name;
use pm_numerics::Vec3;

use crate::bridge::{BridgeContact, BridgeEnd};
use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::curve::EntityCurve;
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{ControlPointSplineEntity, EntityGeometry, InterpolatingSplineEntity, LineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::pattern::{PatternAxis, PatternSpec};
use crate::sketch::Sketch;
use crate::test_support::{condition, constrain, created, dimension, empty, entity, entity_id, line, named, point};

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

/// Two splines by control points, each drawn with its legs, that share their last point, and the points before it
/// merged: two legs join the last two points. Returns the sketch and the names of the splines.
fn with_a_common_leg() -> (Sketch, [Name; 2]) {
    let mut s = empty();
    let end = point(&mut s, 0.0, 0.0);
    let rest = [
        [(-60.0, 10.0), (-40.0, 25.0), (-20.0, 5.0)],
        [(-50.0, -30.0), (-35.0, -5.0), (-21.0, 4.0)],
    ];
    let splines = rest.map(|places| {
        let mut points: Vec<SketchPointId> = places.iter().map(|&(x, y)| point(&mut s, x, y)).collect();
        points.push(end);
        let geometry = EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree: 3,
            closed: false,
            knots: None,
        });
        let spline = entity(&mut s, geometry);
        s.add_legs(spline);
        spline
    });
    let [keep, remove] = splines.map(|e| {
        let points = s.entity(e).geometry.points();
        named(&s.point(points[points.len() - 2]).name)
    });
    let names = splines.map(|e| s.entity(e).name.clone());
    (
        s.edit(&[SketchEdit::MergePoints { keep, remove }])
            .expect("they lie close")
            .0,
        names,
    )
}

/// The construction lines on the pair of points before the end of the spline `name`.
fn last_legs(s: &Sketch, name: &Name) -> Vec<EntityId> {
    let points = s.entity(entity_id(s, name)).geometry.points();
    let pair = [points[points.len() - 2], points[points.len() - 1]];
    let joins = |e: &EntityGeometry<SketchPointId>| match e {
        EntityGeometry::Line(l) => pair == [l.start, l.end] || pair == [l.end, l.start],
        _ => false,
    };
    s.entities()
        .filter(|(_, e)| joins(&e.geometry))
        .map(|(id, _)| id)
        .collect()
}

#[test]
fn a_leg_two_splines_have_in_common_is_one_of_each_of_them() {
    let (s, splines) = with_a_common_leg();
    let legs = last_legs(&s, &splines[0]);
    assert_eq!(legs.len(), 2, "each came with its own");
    for spline in &splines {
        for &leg in &legs {
            let refused = SketchError::WrongEntityKind(s.entity(leg).name.clone());
            for relation in smooth(named(spline), name(&s, leg)) {
                assert_eq!(s.edit(&[condition(relation)]).err(), Some(refused.clone()));
            }
        }
    }
}

#[test]
fn a_leg_stays_for_the_other_spline_that_has_it() {
    let (s, [first, second]) = with_a_common_leg();
    let raise = |spline: &Name| SketchEdit::RaiseSplineDegree { entity: named(spline) };
    let split = |spline: &Name| {
        let curve = s
            .entity_curve(entity_id(&s, spline))
            .expect("a curve")
            .expect("a curve");
        SketchEdit::Split {
            entity: named(spline),
            at: SplitPlace::Nearest(curve.curve.eval(0.5)),
        }
    };
    let delete = |spline: &Name| SketchEdit::RemoveEntity { entity: named(spline) };
    for (edited, other) in [(&first, &second), (&second, &first)] {
        for edit in [raise(edited), split(edited), delete(edited)] {
            // With a leg of each, and with one leg for both.
            for alone in [false, true] {
                let line = last_legs(&s, other)[0];
                let one = SketchEdit::RemoveEntity { entity: name(&s, line) };
                let before = if alone {
                    s.edit(&[one]).expect("a leg is a line").0
                } else {
                    s.clone()
                };
                assert_eq!(last_legs(&before, other).len(), if alone { 1 } else { 2 });
                let (after, _) = before.edit(std::slice::from_ref(&edit)).expect("it is done");
                assert_eq!(last_legs(&after, other).len(), 1, "alone {alone}: {edit:?}");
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

#[test]
fn a_spline_converted_to_one_through_points_keeps_its_tangency_by_its_leg() {
    let (s, spline, straight) = by_control_points();
    for relation in smooth(name(&s, spline), name(&s, straight)) {
        let (related, made) = s.edit(&[condition(relation)]).expect("it continues the line");
        let relation = &made[0][0];
        // The start of a G2 and a G3 may raise the degree of the spline: only a cubic converts.
        let convert = SketchEdit::ConvertSpline {
            entity: name(&s, spline),
        };
        let Ok((converted, _)) = related.edit(&[convert]) else {
            continue;
        };
        assert_on(&related, spline, &converted, &[spline]);
        let leg = first_leg(&converted, spline);
        let held = converted
            .constraints()
            .find(|(_, c)| &c.name == relation)
            .expect("it stays")
            .1;
        assert_eq!(
            held.constraint,
            Constraint::Geometric(G::Tangent {
                curve_a: leg,
                curve_b: straight
            })
        );
    }
}

#[test]
fn a_relation_at_the_end_two_curves_with_both_ends_in_common_meet_first_stays_at_that_end_when_converted() {
    // Two splines from one point to another: a relation of the two is one at the point the solver takes, which the
    // conversion of either keeps.
    let (mut s, spline, _) = by_control_points();
    let (start, end) = s.entity(spline).geometry.ends().expect("open");
    let between = [(5.0, -20.0), (20.0, -30.0), (30.0, -30.0), (40.0, -20.0)].map(|(x, y)| point(&mut s, x, y));
    let other = entity(
        &mut s,
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: [vec![end], between.to_vec(), vec![start]].concat(),
            degree: 5,
            closed: false,
            knots: None,
        }),
    );
    s.add_legs(other);
    let relation = G::Tangent {
        curve_a: name(&s, other),
        curve_b: name(&s, spline),
    };
    let (related, _) = s.edit(&[condition(relation)]).expect("tangent");
    let joint = related.common_point(other, spline).expect("they meet");
    let convert = SketchEdit::ConvertSpline {
        entity: name(&s, spline),
    };
    let (converted, _) = related.edit(&[convert]).expect("converts");
    assert_on(&related, spline, &converted, &[spline]);
    let (_, held) = converted.constraints().next().expect("the relation stays");
    let ([_, leg], _) = held.constraint.smooth_joint().expect("a tangency");
    assert_eq!(converted.common_point(other, leg), Some(joint));
}

#[test]
fn what_a_spline_through_points_cannot_hold_goes_with_the_conversion() {
    // A bridge touches the spline inside it, at a fraction of its range, which one through points has no row for.
    let (mut s, spline, _) = by_control_points();
    let [from, to] = [(20.0, 60.0), (60.0, 60.0)].map(|(x, y)| point(&mut s, x, y));
    let above = line(&mut s, from, to);
    let end = |curve: EntityId, contact| BridgeEnd {
        curve: name(&s, curve),
        contact,
        continuity: Continuity::G1,
        tension: 1.0,
    };
    let near = curve(&s, spline).curve.eval(0.5);
    let ends = [
        end(above, BridgeContact::End(named(&s.point(from).name))),
        end(spline, BridgeContact::Near { near, flip: false }),
    ];
    let (bridged, _) = s.edit(&[SketchEdit::Bridge { ends }]).expect("a bridge");
    let on_spline = |s: &Sketch| s.constraints_on_entity(spline).len();
    assert_eq!(on_spline(&bridged), 2, "the contact and the tangency");
    let convert = SketchEdit::ConvertSpline {
        entity: name(&s, spline),
    };
    let (converted, _) = bridged.edit(&[convert]).expect("converts");
    assert_on(&bridged, spline, &converted, &[spline]);
    assert_eq!(on_spline(&converted), 0);
}

#[test]
fn the_leg_of_an_end_goes_on_with_its_direction_when_the_point_next_to_the_end_becomes_another() {
    let (s, spline, straight) = by_control_points();
    let leg = first_leg(&s, spline);
    let last = s
        .leg(*s.entity(spline).geometry.leg_pairs().last().expect("legs"))
        .expect("the leg");
    let (related, made) = s
        .edit(&[
            condition(G::HorizontalLine { line: name(&s, leg) }),
            condition(G::EqualLength {
                line_a: name(&s, leg),
                line_b: name(&s, last),
            }),
            condition(G::Perpendicular {
                line_a: name(&s, last),
                line_b: name(&s, straight),
            }),
        ])
        .expect("they hold");
    let near = curve(&related, spline).curve.eval(0.1);
    for edit in [
        SketchEdit::InsertSplinePoint {
            entity: name(&s, spline),
            near,
        },
        SketchEdit::RaiseSplineDegree {
            entity: name(&s, spline),
        },
        SketchEdit::ConvertSpline {
            entity: name(&s, spline),
        },
    ] {
        let (after, _) = related.edit(std::slice::from_ref(&edit)).expect("the curve stays");
        assert_on(&related, spline, &after, &[spline]);
        assert_eq!(first_leg(&after, spline), leg, "{edit:?}: the leg is the same line");
        assert_eq!(
            constraints(&after),
            [made[0][0].clone(), made[2][0].clone()],
            "{edit:?}"
        );
    }
}

#[test]
fn a_leg_that_met_a_curve_at_the_point_it_no_longer_ends_at_lets_its_relation_go() {
    // A second spline starts at the control point next to the end of the first one, on along the leg.
    let (mut s, spline, _) = by_control_points();
    let next = s.entity(spline).geometry.points()[1];
    let on = [(20.0, 0.0), (30.0, -8.0), (40.0, -20.0)].map(|(x, y)| point(&mut s, x, y));
    let second = entity(
        &mut s,
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: [vec![next], on.to_vec()].concat(),
            degree: 3,
            closed: false,
            knots: None,
        }),
    );
    s.add_legs(second);
    let leg = first_leg(&s, spline);
    let relation = G::Tangent {
        curve_a: name(&s, second),
        curve_b: name(&s, leg),
    };
    let (related, _) = s.edit(&[condition(relation)]).expect("tangent");
    let raise = SketchEdit::RaiseSplineDegree {
        entity: name(&s, spline),
    };
    let (raised, _) = related.edit(&[raise]).expect("the curve stays");
    assert_on(&related, spline, &raised, &[spline]);
    assert_on(&related, second, &raised, &[second]);
    assert_eq!(raised.constraints().count(), 0);
}

#[test]
fn a_cut_leaves_the_curve_of_a_spline_whose_handle_is_dimensioned() {
    // The handle of a piece lies nearer to its end: the length of the leg goes, its direction stays.
    let (s, spline, straight) = through_points();
    let [end, handle] = s.entity(spline).geometry.leg_pairs()[0].map(|p| named(&s.point(p).name));
    let leg = first_leg(&s, spline);
    let (held, made) = s
        .edit(&[
            condition(G::Collinear {
                line_a: name(&s, leg),
                line_b: name(&s, straight),
            }),
            dimension(V::PointPointDistance {
                a: end,
                b: handle,
                value: 8.0,
            }),
        ])
        .expect("they hold");
    let old = curve(&held, spline);
    let place = old.curve.eval(old.t0 + 0.6 * (old.t1 - old.t0));
    for edit in [
        SketchEdit::Split {
            entity: name(&s, spline),
            at: SplitPlace::Nearest(place),
        },
        SketchEdit::InsertSplinePoint {
            entity: name(&s, spline),
            near: place,
        },
    ] {
        let is_split = matches!(edit, SketchEdit::Split { .. });
        let (after, _) = held.edit(&[edit]).expect("the curve stays");
        assert_on(&held, spline, &after, &splines(&after));
        let left = constraints(&after);
        assert!(left.contains(&made[0][0]), "the direction");
        assert_eq!(
            left.contains(&made[1][0]),
            !is_split,
            "the length of the leg of a piece"
        );
    }
}

#[test]
fn a_handle_that_something_else_is_built_on_stays_and_the_piece_gets_one_of_its_own() {
    let (mut s, spline, _) = through_points();
    let [end, handle] = s.entity(spline).geometry.leg_pairs()[0];
    let away = point(&mut s, 8.0, -20.0);
    let hanging = line(&mut s, handle, away);
    let old = curve(&s, spline);
    let split = SketchEdit::Split {
        entity: name(&s, spline),
        at: SplitPlace::Nearest(old.curve.eval(0.5 * (old.t0 + old.t1))),
    };
    let (after, _) = s.edit(&[split]).expect("splits");
    assert_on(&s, spline, &after, &splines(&after));
    assert_eq!(after.entity(hanging).geometry, s.entity(hanging).geometry);
    assert!(after.point(handle).position.dist(s.point(handle).position) < SAME);
    let piece = splines(&after)
        .into_iter()
        .find(|&e| after.entity(e).geometry.ends_at(&end))
        .expect("the piece at the end");
    let [_, own] = after.entity(piece).geometry.leg_pairs()[0];
    assert_ne!(own, handle);
}

/// Three instances in all of `seed` about `center`.
fn repeated(seed: SketchRef, center: SketchRef) -> SketchEdit {
    SketchEdit::AddPattern {
        seeds: vec![seed],
        layout: PatternSpec::Circular {
            axis: PatternAxis::Center(center),
            count: 3,
            turn: None,
        },
        expressions: Default::default(),
        skipped: Vec::new(),
    }
}

/// The sketch with its spline `spline` split in the middle, whose pieces and their instances lie on the splines of
/// `s`, one instance on each.
fn split_with_its_instances(s: &Sketch, spline: EntityId) -> Sketch {
    let old = curve(s, spline);
    let split = SketchEdit::Split {
        entity: name(s, spline),
        at: SplitPlace::Nearest(old.curve.eval(0.5 * (old.t0 + old.t1))),
    };
    let (after, _) = s.edit(&[split]).expect("splits");
    let was: Vec<EntityCurve> = splines(s).into_iter().map(|e| curve(s, e)).collect();
    let is: Vec<EntityCurve> = splines(&after).into_iter().map(|e| curve(&after, e)).collect();
    assert_eq!(is.len(), 2 * was.len());
    for new in is {
        let places: Vec<_> = (0..=20)
            .map(|k| new.curve.eval(new.t0 + (new.t1 - new.t0) * f64::from(k) / 20.0))
            .collect();
        let is_on = |old: &EntityCurve| {
            let away = |&p| old.curve.project(p, old.t0, old.t1).1;
            places.iter().map(away).all(|away| away < SAME)
        };
        assert_eq!(was.iter().filter(|old| is_on(old)).count(), 1);
    }
    after
}

#[test]
fn the_instances_of_a_handle_go_with_it_when_its_spline_is_cut() {
    // An instance that is repeated itself is solved for, from where the cut puts it.
    let (s, spline, _) = through_points();
    let center = named(&s.point(s.origin()).name);
    let (s, _) = s.edit(&[repeated(name(&s, spline), center)]).expect("repeats");
    let instance = name(&s, s.instances_of_entity(spline)[0].0);
    let add = SketchEdit::AddPoint {
        position: Vec3::new(60.0, 40.0, 0.0),
    };
    let (s, _) = s.edit(&[add, repeated(instance, created(0, 0))]).expect("repeats");
    let after = split_with_its_instances(&s, spline);
    let handles: Vec<SketchPointId> = s.entity(spline).geometry.leg_pairs().iter().map(|leg| leg[1]).collect();
    for (id, point) in s
        .points()
        .filter(|(id, p)| p.instance.is_none() && !handles.contains(id))
    {
        assert!(after.point(id).position.dist(point.position) < SAME, "{:?}", point.name);
    }
}

#[test]
fn a_handle_a_pattern_turns_about_or_whose_instance_is_built_on_stays() {
    let (s, spline, _) = through_points();
    let handle = s.entity(spline).geometry.leg_pairs()[0][1];
    let center = named(&s.point(handle).name);
    let (about_it, _) = s.edit(&[repeated(name(&s, spline), center)]).expect("repeats");
    let origin = named(&s.point(s.origin()).name);
    let (repeated, _) = s.edit(&[repeated(name(&s, spline), origin)]).expect("repeats");
    let instance = repeated.instances_behind(handle)[0];
    let mut built_on = repeated.clone();
    let away = point(&mut built_on, 8.0, -60.0);
    let hanging = line(&mut built_on, instance, away);
    let after = split_with_its_instances(&about_it, spline);
    assert!(after.point(handle).position.dist(s.point(handle).position) < SAME);
    // No pattern repeats the old handle any more: the line keeps a point of its own there.
    let after = split_with_its_instances(&built_on, spline);
    let [was, is] = [&built_on, &after].map(|s| {
        let ends = s.entity(hanging).geometry.points();
        ends.into_iter().map(|p| s.point(p).position).collect::<Vec<_>>()
    });
    assert!(
        was.iter().zip(&is).all(|(was, is)| was.dist(*is) < SAME),
        "{was:?} {is:?}"
    );
}

#[test]
fn an_edit_that_would_take_a_spline_its_curve_is_refused_with_the_spline() {
    let mut s = empty();
    let points: Vec<SketchPointId> = [(0.0, 0.0), (40.0, 9.0), (20.0, 0.0)]
        .map(|(x, y)| point(&mut s, x, y))
        .to_vec();
    let bent = points[1];
    let spline = entity(
        &mut s,
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree: 2,
            closed: false,
            knots: None,
        }),
    );
    let [from, to] = [(-10.0, 0.0), (-30.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
    let axis = line(&mut s, from, to);
    for p in [from, to] {
        crate::test_support::fix(&mut s, p);
    }
    for &p in &s.entity(spline).geometry.points()[..] {
        if p != bent {
            crate::test_support::fix(&mut s, p);
        }
    }
    // The point between its ends comes on their line beyond one of them: the spline would run back on itself.
    let on_the_line = condition(G::PointOnCurve {
        point: named(&s.point(bent).name),
        curve: name(&s, axis),
    });
    let refused = SketchError::Degenerate(s.entity(spline).name.clone());
    assert_eq!(s.edit(&[on_the_line]).err(), Some(refused));
}

#[test]
fn a_bridge_that_would_run_back_on_itself_is_refused() {
    // Both ends look away from each other along one line.
    let mut s = empty();
    let ends = [(0.0, 10.0), (-10.0, -20.0)].map(|(from, to)| {
        let (start, end) = (point(&mut s, from, 0.0), point(&mut s, to, 0.0));
        let straight = entity(&mut s, EntityGeometry::Line(LineEntity { start, end }));
        (straight, end)
    });
    let ends = ends.map(|(straight, end)| BridgeEnd {
        curve: name(&s, straight),
        contact: BridgeContact::End(named(&s.point(end).name)),
        continuity: Continuity::G2,
        tension: 1.0,
    });
    let refused = s.edit(&[SketchEdit::Bridge { ends }]).err();
    assert!(matches!(refused, Some(SketchError::Degenerate(_))), "{refused:?}");
}
