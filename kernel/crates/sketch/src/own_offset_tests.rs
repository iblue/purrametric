//! Tests of offsets of entities of the sketch itself: they go with their sources in every solve and every edit, and
//! what is asked of them moves these.

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CubicEnds, Curve, CurveEval};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};

use crate::constraint::Constraint;
use crate::constraint::GeometricConstraint as G;
use crate::constraint::ValueConstraint as V;
use crate::content::ContentConstraint;
use crate::curve::placed_curve;
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{CircleEntity, EllipseEntity, Entity, EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchObject};
use crate::own_offset::own_relation;
use crate::pattern::{CurveDirection, CurveSpacing, PatternAxis, PatternExpressions, PatternSpec};
use crate::pattern_tests::row;
use crate::sketch::Sketch;
use crate::test_support::{
    SOLVED, assert_rows_match_quotients, build, circle_edits, condition, created, dimension, empty, entity_id,
    line_edits, named, of_every_kind, position, rectangle, spline_edits,
};

fn at(x: f64, y: f64) -> Vec3 {
    Vec3::new(x, y, 0.0)
}

/// The points of the spline most tests offset.
const WAVE: [(f64, f64); 4] = [(0.0, 0.0), (10.0, 6.0), (20.0, 1.0), (30.0, 5.0)];

/// A spline through [`WAVE`] with the names of its points and its own.
fn wave() -> (Sketch, Vec<Name>, Name) {
    let (s, created) = build(&spline_edits(0, &WAVE, CubicEnds::Open([None, None])));
    let points = created[..WAVE.len()].iter().map(|names| names[0].clone()).collect();
    (s, points, created[WAVE.len()][0].clone())
}

/// The names of the entities of the only offset of `s`, in their order.
fn curves(s: &Sketch) -> Vec<Name> {
    let offsets = s.own_offsets();
    assert_eq!(offsets.len(), 1, "one offset");
    s.derived_entities(offsets[0])
        .iter()
        .map(|&e| s.entity(e).name.clone())
        .collect()
}

/// Checks that every offset of the sketch is what its sources yield where they lie, and that each of its curves lies at
/// the distance from its source.
pub(crate) fn assert_follows(s: &Sketch) {
    for id in s.own_offsets() {
        let derived = s
            .own_yield(id, &s.own_sources(id))
            .expect("an offset in a solved sketch has a yield");
        let (derived, _) = s.still_yielded(id, &derived, &own_relation);
        let (points, entities) = s
            .as_yielded(id, &derived)
            .expect("the offset consists of what its sources yield");
        for (&point, now) in points.iter().zip(&derived.points) {
            let had = s.point(point).position;
            assert!(
                had.coincides(now.position, LINEAR_RESOLUTION),
                "{had:?} for {:?}",
                now.position
            );
        }
        for (&entity, now) in entities.iter().zip(&derived.entities) {
            let middle = |geometry: &EntityGeometry<Vec3>| {
                let placed = placed_curve(geometry).expect("a curve").expect("a curve");
                placed.curve.eval((placed.t0 + placed.t1) / 2.0)
            };
            let had = middle(&s.entity(entity).geometry.map(|&p| s.point(p).position));
            let now = middle(&now.geometry.map(|&p| derived.points[p].position));
            assert!(had.coincides(now, LINEAR_RESOLUTION), "{had:?} for {now:?}");
        }
        let distance = s.derivation(id).own_distance().expect("an offset").abs();
        for (entity, source) in entities.iter().zip(&derived.entities) {
            let [source] = &source.key.sources[..] else {
                continue;
            };
            let place = |entity: EntityId| {
                let geometry = s.entity(entity).geometry.map(|&p| s.point(p).position);
                placed_curve(&geometry).expect("a curve").expect("a curve")
            };
            let (moved, source) = (place(*entity), place(entity_id(s, source)));
            let middle = moved.curve.eval((moved.t0 + moved.t1) / 2.0);
            let (foot, off) = source.curve.project(middle, source.t0, source.t1);
            // At a corner a curve can be continued beyond the end of its source, and a freeform curve can come nearer to
            // the parallel of another part of it.
            let is_at_end = !source.closed && [source.t0, source.t1].iter().any(|&t| (foot - t).abs() < 1e-9);
            let is_round = matches!(source.curve, Curve::Line(_) | Curve::Circle(_));
            let is_as_far = match is_round {
                true => (off - distance).abs() < 2.0 * LINEAR_RESOLUTION,
                false => off < distance + 2.0 * LINEAR_RESOLUTION,
            };
            assert!(is_as_far || is_at_end, "{off} instead of {distance}");
        }
    }
}

/// How far the middle of the curve `of` lies from the curve `from`.
fn apart(s: &Sketch, of: &Name, from: &Name) -> f64 {
    let geometry = s.entity(entity_id(s, of)).geometry.map(|&p| s.point(p).position);
    let of = placed_curve(&geometry).expect("a curve").expect("a curve");
    distance_to(s, of.curve.eval((of.t0 + of.t1) / 2.0), from)
}

/// How far `place` lies from the curve `from`.
fn distance_to(s: &Sketch, place: Vec3, from: &Name) -> f64 {
    let geometry = s.entity(entity_id(s, from)).geometry.map(|&p| s.point(p).position);
    let from = placed_curve(&geometry).expect("a curve").expect("a curve");
    from.curve.project(place, from.t0, from.t1).1
}

#[test]
fn a_spline_of_the_sketch_is_offset_to_both_sides() {
    let (s, _, spline) = wave();
    for distance in [2.0, -2.0] {
        let (s, names) = s
            .offset_entities(std::slice::from_ref(&spline), distance)
            .expect("offsets");
        assert!((apart(&s, &names[1], &spline) - 2.0).abs() < LINEAR_RESOLUTION);
        let start = position(&s, &names[2]);
        assert_eq!(
            start.y > 0.0,
            distance > 0.0,
            "to the left for a positive distance: {start:?}"
        );
        assert_follows(&s);
        assert_eq!(
            s.analysis().degrees_of_freedom,
            2 * WAVE.len(),
            "the offset adds no freedom"
        );
    }
}

#[test]
fn a_curve_of_every_kind_is_offset() {
    let mut s = empty();
    let made = of_every_kind(&mut s);
    let s = s.solve().expect("solves");
    for (kind, id) in made {
        let name = s.entity(id).name.clone();
        let offset = s.offset_entities(std::slice::from_ref(&name), 0.5);
        if kind == "point" {
            assert_eq!(
                offset.expect_err("a point has no offset"),
                SketchError::WrongEntityKind(name)
            );
            continue;
        }
        let (s, names) = offset.unwrap_or_else(|error| panic!("{kind}: {error:?}"));
        assert!((apart(&s, &names[1], &name) - 0.5).abs() < LINEAR_RESOLUTION, "{kind}");
        assert_follows(&s);
    }
}

#[test]
fn an_offset_goes_with_a_dragged_point_of_its_spline() {
    let (s, points, spline) = wave();
    let (mut s, names) = s.offset_entities(std::slice::from_ref(&spline), 2.0).expect("offsets");
    for step in 1..=5 {
        s = s
            .drag(&points[1], at(10.0 + f64::from(step), 6.0 + f64::from(step)))
            .expect("drags");
        assert_follows(&s);
        assert!((apart(&s, &names[1], &spline) - 2.0).abs() < LINEAR_RESOLUTION);
    }
    assert!(position(&s, &points[1]).dist(at(15.0, 11.0)) < SOLVED);
}

#[test]
fn the_distance_of_an_offset_is_changed_also_to_the_other_side() {
    let (s, _, spline) = wave();
    let (s, names) = s.offset_entities(std::slice::from_ref(&spline), 2.0).expect("offsets");
    for distance in [0.5, 3.0, -1.0, 2.0] {
        let (s, _) = s.edit(&[at_distance(&names[0], distance)]).expect("another distance");
        assert!((apart(&s, &names[1], &spline) - f64::abs(distance)).abs() < LINEAR_RESOLUTION);
        assert_eq!(position(&s, &names[2]).y > 0.0, distance > 0.0);
        assert_follows(&s);
    }
}

/// The offset `name` at another distance.
fn at_distance(name: &Name, distance: f64) -> SketchEdit {
    SketchEdit::SetOffsetDistance {
        offset: named(name),
        distance,
    }
}

#[test]
fn another_distance_moves_what_the_user_took_over_and_not_what_the_offset_is_of() {
    // Of the offset inside a rectangle that nothing dimensions the left half of the top is the user's.
    let mut edits = rectangle(0.0, 0.0, 20.0, 8.0);
    edits.extend(line_edits(edits.len(), 10.0, -5.0, 10.0, 30.0));
    let (s, made) = build(&edits);
    let [corners, sides] = [0..4, 4..8].map(|of| made[of].iter().map(|names| names[0].clone()).collect::<Vec<_>>());
    let (s, names) = s.offset_entities(&sides, -2.0).expect("offsets");
    let top = curves(&s)
        .into_iter()
        .find(|name| apart(&s, name, &sides[2]) < 2.0 + SOLVED);
    let trim = SketchEdit::Trim {
        entity: named(&top.expect("the top of the offset")),
        pick: at(15.0, 6.0),
    };
    let (mut s, pieces) = s.edit(&[trim]).expect("the right half goes");
    for distance in [-3.0, -1.0, -2.0] {
        s = s.edit(&[at_distance(&names[0], distance)]).expect("another distance").0;
        for (corner, (x, y)) in corners.iter().zip([(0.0, 0.0), (20.0, 0.0), (20.0, 8.0), (0.0, 8.0)]) {
            assert!(position(&s, corner).dist(at(x, y)) < SOLVED, "{corner:?} at {distance}");
        }
        let (start, end) = s
            .entity(entity_id(&s, &pieces[0][0]))
            .geometry
            .ends()
            .expect("a line of the user");
        for (end, x) in [(start, 10.0), (end, -distance)] {
            assert!(
                s.point(end).position.dist(at(x, 8.0 + distance)) < SOLVED,
                "at {distance}"
            );
        }
        assert_follows(&s);
    }
}

#[test]
fn another_distance_moves_what_the_offset_is_of_where_the_offset_is_held() {
    let (s, made) = build(&circle_edits(0, 0.0, 0.0, 10.0));
    let circle = made[1][0].clone();
    let (s, names) = s.offset_entities(std::slice::from_ref(&circle), 2.0).expect("offsets");
    let radius = |s: &Sketch, name: &Name| match &s.entity(entity_id(s, name)).geometry {
        EntityGeometry::Circle(circle) => circle.radius,
        other => panic!("a circle and not {other:?}"),
    };
    let held = dimension(V::Radius {
        circle: named(&names[1]),
        value: 12.0,
    });
    let (s, _) = s.edit(&[held]).expect("the offset has a dimension");
    let (s, _) = s.edit(&[at_distance(&names[0], 3.0)]).expect("another distance");
    assert!((radius(&s, &names[1]) - 12.0).abs() < SOLVED);
    assert!((radius(&s, &circle) - 9.0).abs() < SOLVED);
}

/// A rectangle from (0, 0) to (40, 20), counterclockwise from the bottom, with an offset of its four sides.
fn offset_rectangle(distance: f64) -> (Sketch, Vec<Name>, Vec<Name>) {
    let (s, made) = build(&rectangle(0.0, 0.0, 40.0, 20.0));
    let lines: Vec<Name> = made
        .iter()
        .flatten()
        .filter(|name| matches!(s.object(name), Ok(SketchObject::Entity(e)) if s.entity(e).geometry.ends().is_some()))
        .cloned()
        .collect();
    assert_eq!(lines.len(), 4, "four sides");
    let (s, names) = s.offset_entities(&lines, distance).expect("offsets");
    (s, lines, names)
}

#[test]
fn a_rectangle_grows_with_arcs_at_its_corners_and_shrinks_without() {
    let (s, _, names) = offset_rectangle(3.0);
    assert_eq!(curves(&s).len(), 8, "four lines and four arcs");
    assert_follows(&s);
    assert!(names.len() > 8);
    let (s, _, _) = offset_rectangle(-3.0);
    assert_eq!(curves(&s).len(), 4, "four lines");
    let low = s
        .points()
        .map(|(_, p)| p.position)
        .filter(|p| p.coincides(at(3.0, 3.0), SOLVED))
        .count();
    assert_eq!(low, 1, "a corner cut back");
    assert_follows(&s);
}

#[test]
fn a_dimension_on_an_offset_moves_its_sources() {
    // The rectangle is 34 wide inside; asked to be 50 it is 56 outside.
    let (s, lines, _) = offset_rectangle(-3.0);
    let inner = curves(&s);
    let ends = s.entity(entity_id(&s, &inner[0])).geometry.ends().expect("a line");
    let [a, b] = [ends.0, ends.1].map(|p| named(&s.point(p).name));
    let (s, _) = s
        .edit(&[dimension(V::PointPointDistance { a, b, value: 50.0 })])
        .expect("solves");
    assert_follows(&s);
    let ends = s.entity(entity_id(&s, &lines[0])).geometry.ends().expect("a line");
    let width = s.point(ends.0).position.dist(s.point(ends.1).position);
    assert!((width - 56.0).abs() < SOLVED, "{width}");
}

#[test]
fn the_rows_of_held_points_of_an_offset_are_its_derivatives() {
    let hold = |s: &Sketch| {
        let points: Vec<Name> = s
            .points()
            .filter(|(_, p)| p.follows)
            .map(|(_, p)| p.name.clone())
            .collect();
        let mut held = s.clone();
        for point in points {
            let edits = [
                SketchEdit::AddPoint {
                    position: position(s, &point) + at(4.0, 1.0),
                },
                condition(G::HorizontalPoints {
                    a: named(&point),
                    b: created(0, 0),
                }),
            ];
            held = held.edit(&edits).expect("a relation on a point of the offset").0;
        }
        held
    };
    for distance in [3.0, -3.0] {
        let (s, _, _) = offset_rectangle(distance);
        let s = hold(&s);
        assert_rows_match_quotients(&s);
        assert_follows(&s);
    }
    let mut every = empty();
    let made = of_every_kind(&mut every);
    let every = every.solve().expect("solves");
    for (kind, id) in made.into_iter().filter(|(kind, _)| *kind != "point") {
        let (s, _) = every
            .offset_entities(&[every.entity(id).name.clone()], 0.5)
            .expect(kind);
        let s = hold(&s);
        assert_rows_match_quotients(&s);
        assert_follows(&s);
    }
}

#[test]
fn an_edit_of_a_source_reaches_its_offset() {
    let (s, lines, _) = offset_rectangle(-3.0);
    let names = |s: &Sketch| curves(s).len();
    // Split: both pieces are sources.
    let (split, _) = s.split(&lines[0], SplitPlace::Nearest(at(15.0, 0.0))).expect("splits");
    assert_eq!(names(&split), 5);
    assert_follows(&split);
    // Rounded and chamfered: the corner of the offset is as well.
    let corner = s.entity(entity_id(&s, &lines[0])).geometry.ends().expect("a line").1;
    let corner = named(&s.point(corner).name);
    let fillet = SketchEdit::Fillet {
        corner: corner.clone(),
        radius: 5.0,
    };
    let (rounded, _) = s.edit(&[fillet]).expect("rounds");
    assert_eq!(names(&rounded), 5);
    assert_follows(&rounded);
    // Deleted: the chain is open, and stays on the side it was.
    let opened = s.remove_entity(&lines[0]).expect("removes");
    assert_eq!(names(&opened), 3);
    assert_follows(&opened);
    let inside = |p: Vec3| p.x > 2.9 && p.x < 37.1;
    assert!(
        opened
            .points()
            .filter(|(_, p)| p.follows)
            .all(|(_, p)| inside(p.position))
    );
    // The last one takes the offset with it.
    let mut left = s;
    for line in &lines {
        left = left.remove_entity(line).expect("removes");
    }
    assert!(left.own_offsets().is_empty());
    assert!(left.points().all(|(_, p)| !p.follows));
}

#[test]
fn a_corner_that_turns_the_other_way_gets_its_arc() {
    // Two lines with a corner at (10, 0), offset to the left: cut back while the second one runs up, joined by an arc
    // once it runs down.
    let (s, made) = build(&[line_edits(0, 0.0, 0.0, 10.0, 0.0), line_edits(3, 10.0, 0.0, 20.0, 8.0)].concat());
    let line = |k: usize| made[k][0].clone();
    let merged = s.merge_points(&line(1), &line(3)).expect("one corner");
    let (mut s, _) = merged.offset_entities(&[line(2), line(5)], 2.0).expect("offsets");
    assert_eq!(curves(&s).len(), 2);
    for y in [4.0, -2.0, -8.0] {
        s = s.drag(&line(4), at(20.0, y)).expect("drags");
        assert_follows(&s);
    }
    assert_eq!(curves(&s).len(), 3, "an arc joins the lines");
    s = s.drag(&line(4), at(20.0, 8.0)).expect("drags");
    assert_eq!(curves(&s).len(), 2, "the arc is gone");
    assert_follows(&s);
}

#[test]
fn an_offset_that_would_follow_from_itself_is_refused() {
    let (s, lines, _) = offset_rectangle(-3.0);
    let [offset] = s.own_offsets()[..] else {
        panic!("one offset");
    };
    let side = s.entity(s.entity_id(&lines[0]).expect("a side"));
    let corner = &s.point(side.geometry.points()[0]).name;
    let mut followers = s.points().filter(|(_, p)| p.follows);
    let (_, follower) = followers.next().expect("a corner of the offset");
    let refusal = s.edit(&[SketchEdit::MergePoints {
        keep: named(&follower.name),
        remove: named(corner),
    }]);
    let of_itself = SketchError::OffsetOfItself(s.derivation(offset).name.clone());
    assert_eq!(refusal.map(|_| ()), Err(of_itself));
}

#[test]
fn a_drag_stops_at_the_last_place_with_a_parallel() {
    let (s, points, spline) = wave();
    let (s, _) = s.offset_entities(&[spline], -2.0).expect("offsets");
    // The second point far above the others: the spline turns there more sharply than the distance.
    let dragged = s.drag(&points[1], at(15.0, 60.0)).expect("drags part of the way");
    assert_follows(&dragged);
    let reached = position(&dragged, &points[1]);
    assert!(reached.y > 7.0 && reached.y < 59.0, "{reached:?}");
    // An edit that asks for it is refused, with the source.
    let far = V::PointPointDistance {
        a: named(&points[1]),
        b: named(&points[0]),
        value: 60.0,
    };
    let refusal = s.edit(&[dimension(far)]).map(|_| ()).expect_err("no parallel");
    assert!(matches!(refusal, SketchError::NotOffsettable(_)), "{refusal:?}");
}

#[test]
fn what_is_taken_over_is_the_users_and_the_rest_follows() {
    let (s, points, spline) = wave();
    let (s, names) = s.offset_entities(std::slice::from_ref(&spline), 2.0).expect("offsets");
    let hold = SketchEdit::HoldDerivation {
        derivation: named(&names[0]),
    };
    let (freed, _) = s.edit(&[hold]).expect("takes it over");
    assert!(freed.own_offsets().is_empty());
    let is_offset = |id: &EntityId| freed.entity(*id).follows;
    assert!(freed.entities().all(|(id, _)| !is_offset(&id)));
    let dragged = freed.drag(&points[1], at(12.0, 9.0)).expect("drags");
    let before = freed
        .points()
        .filter(|(_, p)| !points.contains(&p.name))
        .map(|(id, p)| (id, p.position));
    for (id, place) in before {
        assert!(
            dragged.point(id).position.dist(place) < SOLVED,
            "what was taken over stays"
        );
    }
}

#[test]
fn a_sketch_with_an_offset_is_the_same_from_its_content() {
    for distance in [3.0, -3.0] {
        let (s, _, _) = offset_rectangle(distance);
        let restored = Sketch::from_content(s.name().clone(), *s.frame(), s.content()).expect("restores");
        assert_eq!(restored.content(), s.content());
        assert_eq!(restored.own_offsets(), s.own_offsets());
        assert_follows(&restored);
    }
}

#[test]
fn an_offset_whose_parallel_a_content_takes_by_its_points_is_held_where_it_is() {
    let mut edits = spline_edits(0, &WAVE, CubicEnds::Open([None, None]));
    edits.push(SketchEdit::AddPoint {
        position: at(12.0, 9.0),
    });
    let (s, made) = build(&edits);
    let [spline, point] = [WAVE.len(), WAVE.len() + 1].map(|k| made[k][0].clone());
    let (s, first) = s.offset_entities(std::slice::from_ref(&spline), 2.0).expect("offsets");
    let (s, second) = s.offset_entities(&[first[1].clone()], 1.0).expect("offsets the offset");

    // No edit lets a point be the middle of the parallel; the content says it all the same.
    let middle = Constraint::Geometric(G::Midpoint {
        point: point.clone(),
        curve: first[1].clone(),
    });
    let mut content = s.content();
    content.constraints.push(ContentConstraint {
        name: Name::numbered(Some(s.name().clone()), Token::Constraint, 99),
        constraint: middle,
        label: None,
        expression: None,
    });
    let opened = Sketch::from_content(s.name().clone(), *s.frame(), content).expect("a sketch");
    let derivation = |s: &Sketch, name: &Name| s.derivation(s.derivation_id(name).expect("an offset")).clone();
    let held = derivation(&opened, &first[0]);
    assert!(held.held && held.own.is_empty());
    assert!(!opened.entity(entity_id(&opened, &first[1])).follows);
    for (_, there) in s.points() {
        assert_eq!(position(&opened, &there.name), there.position, "nothing moves");
    }

    // The point goes to the middle, the parallel stays; the offset of it follows, and is where it was.
    let solved = opened.solve().expect("solves");
    assert_eq!(solved.constraints().count(), 1);
    assert!((apart(&solved, &first[1], &spline) - 2.0).abs() < SOLVED);
    assert!(distance_to(&solved, position(&solved, &point), &first[1]) < SOLVED);
    assert!(!derivation(&solved, &second[0]).held);
    assert_follows(&solved);
    let dragged = solved.drag(&made[1][0], at(10.0, 3.0)).expect("drags the spline");
    let start = |s: &Sketch, names: &[Name]| position(s, &names[2]);
    assert_eq!(start(&dragged, &first), start(&s, &first), "it follows no more");
    let again = Sketch::from_content(s.name().clone(), *s.frame(), solved.content()).expect("restores");
    assert_eq!(again.content(), solved.content());
}

#[test]
fn an_offset_of_an_offset_follows_both() {
    let (s, points, spline) = wave();
    let (s, first) = s.offset_entities(std::slice::from_ref(&spline), 1.0).expect("offsets");
    let (s, second) = s.offset_entities(&[first[1].clone()], 1.0).expect("offsets the offset");
    let s = s.drag(&points[2], at(21.0, -3.0)).expect("drags");
    assert_follows(&s);
    assert!((apart(&s, &second[1], &spline) - 2.0).abs() < 2.0 * LINEAR_RESOLUTION);
}

#[test]
fn a_line_of_an_offset_turns_as_a_whole_and_does_not_shrink_to_nothing() {
    let mut edits = line_edits(0, -10.0, 30.0, -9.5, 23.0);
    edits.push(SketchEdit::AddPoint {
        position: at(10.0, -10.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(1, 0),
            end: created(edits.len() - 1, 0),
        }),
        construction: false,
    });
    let (s, _) = build(&edits);
    let lines: Vec<Name> = s.entities().map(|(_, e)| e.name.clone()).collect();
    let (s, names) = s.offset_entities(&lines, 7.0).expect("offsets");
    let line = names[1..].iter().find(|name| apart(&s, name, &lines[0]) < 7.0 + SOLVED);
    let line = line.expect("the offset of the first line").clone();
    let ends = |s: &Sketch| {
        let points = s.entity(entity_id(s, &line)).geometry.points();
        points.iter().map(|&p| s.point(p).position).collect::<Vec<_>>()
    };
    let had = ends(&s)[0].dist(ends(&s)[1]);
    let (s, _) = s
        .edit(&[condition(G::HorizontalLine { line: named(&line) })])
        .expect("turns");
    let has = ends(&s);
    assert!((has[0] - has[1]).y.abs() < SOLVED, "{has:?}");
    assert!(has[0].dist(has[1]) > had / 2.0, "{had} before, {has:?} after");
    assert_follows(&s);
}

/// The edit that repeats `seeds` in `layout`.
fn repeat(seeds: &[&Name], layout: PatternSpec<SketchRef, SketchRef>) -> SketchEdit {
    SketchEdit::AddPattern {
        seeds: seeds.iter().map(|&seed| named(seed)).collect(),
        layout,
        expressions: PatternExpressions::default(),
        skipped: Vec::new(),
    }
}

#[test]
fn a_line_from_the_centre_of_a_circle_and_the_circle_are_offset_each_its_own_way() {
    let mut edits = line_edits(0, 0.0, 0.0, 0.0, 20.0);
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Circle(CircleEntity {
            center: created(0, 0),
            radius: 5.0,
        }),
        construction: false,
    });
    let (s, made) = build(&edits);
    let (line, circle) = (made[2][0].clone(), made[3][0].clone());
    let (s, _) = s.offset_entities(&[line, circle], 2.0).expect("offsets");
    assert_follows(&s);
    // The centre of the offset circle holds the one it is taken from.
    let [offset] = s.own_offsets()[..] else {
        panic!("one offset");
    };
    let grown = s
        .derived_entities(offset)
        .into_iter()
        .find_map(|e| match &s.entity(e).geometry {
            EntityGeometry::Circle(circle) => Some(s.point(circle.center).name.clone()),
            _ => None,
        });
    let s = s.drag(&grown.expect("the circle"), at(7.0, 1.0)).expect("drags");
    // What follows the pulled point holds it back by a small share of its way.
    let center = position(&s, &made[0][0]);
    assert!(center.dist(at(7.0, 1.0)) < 1e-2, "{center:?}");
    assert_follows(&s);
}

#[test]
fn a_point_on_the_offset_of_a_spline_stays_on_it() {
    let (s, points, spline) = wave();
    let (s, first) = s.offset_entities(std::slice::from_ref(&spline), 2.0).expect("offsets");
    let (s, second) = s.offset_entities(&[first[1].clone()], 1.0).expect("offsets the offset");
    // A line from far above down to each of the two parallels.
    for (parallel, distance) in [(&first[1], 2.0), (&second[1], 3.0)] {
        let mut edits = line_edits(0, 15.0, 30.0, 14.0, 7.0);
        edits.push(condition(G::PointOnCurve {
            point: created(1, 0),
            curve: named(parallel),
        }));
        let (mut s, made) = s.edit(&edits).expect("holds the end");
        for step in 1..=4 {
            let up = f64::from(step);
            s = s.drag(&points[1], at(10.0 - up, 6.0 + up)).expect("drags");
            assert_follows(&s);
            let end = position(&s, &made[1][0]);
            let off = distance_to(&s, end, &spline);
            assert!((off - distance).abs() < 2.0 * LINEAR_RESOLUTION, "{off} for {distance}");
        }
        // What is asked of the point moves the spline.
        let far = V::PointPointDistance {
            a: named(&made[1][0]),
            b: named(&points[3]),
            value: 40.0,
        };
        let (s, _) = s.edit(&[dimension(far)]).expect("solves");
        assert_follows(&s);
        let end = position(&s, &made[1][0]);
        assert!((distance_to(&s, end, &spline) - distance).abs() < 2.0 * LINEAR_RESOLUTION);
        assert!((end.dist(position(&s, &points[3])) - 40.0).abs() < SOLVED);
    }
}

#[test]
fn a_point_on_the_offset_of_an_ellipse_stays_on_it() {
    let mut edits: Vec<SketchEdit> = [(0.0, 0.0), (12.0, 0.0), (0.0, 7.0)]
        .map(|(x, y)| SketchEdit::AddPoint { position: at(x, y) })
        .to_vec();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Ellipse(EllipseEntity {
            center: created(0, 0),
            major: created(1, 0),
            minor: created(2, 0),
        }),
        construction: false,
    });
    let (s, made) = build(&edits);
    let (major, ellipse) = (made[1][0].clone(), made[3][0].clone());
    let (s, names) = s.offset_entities(std::slice::from_ref(&ellipse), 2.0).expect("offsets");
    let mut edits = line_edits(0, 20.0, 15.0, 8.0, 8.0);
    edits.push(condition(G::PointOnCurve {
        point: created(1, 0),
        curve: named(&names[1]),
    }));
    let (s, line) = s.edit(&edits).expect("holds the end");
    let s = s.drag(&major, at(15.0, 4.0)).expect("drags");
    assert_follows(&s);
    let off = distance_to(&s, position(&s, &line[1][0]), &ellipse);
    assert!((off - 2.0).abs() < 2.0 * LINEAR_RESOLUTION, "{off}");
}

#[test]
fn what_needs_the_points_of_a_curve_is_refused_for_the_parallel_of_a_spline() {
    let (s, points, spline) = wave();
    let (s, names) = s.offset_entities(std::slice::from_ref(&spline), 2.0).expect("offsets");
    let (s, made) = s.edit(&line_edits(0, 0.0, -20.0, 5.0, -20.0)).expect("a line");
    let (parallel, line) = (&names[1], &made[2][0]);
    let along = |path: &Name| {
        PatternSpec::Along(CurveDirection {
            path: named(path),
            count: 3,
            spacing: CurveSpacing::Even,
            reverse: false,
            turned: false,
        })
    };
    let refused = [
        repeat(&[line], along(parallel)),
        repeat(&[parallel], along(line)),
        SketchEdit::Mirror {
            entities: vec![named(parallel)],
            line: named(line),
        },
        condition(G::Midpoint {
            point: named(&points[0]),
            curve: named(parallel),
        }),
    ];
    for edit in refused {
        let refusal = s.edit(std::slice::from_ref(&edit)).map(|_| ());
        assert_eq!(refusal, Err(SketchError::FollowsSource(parallel.clone())), "{edit:?}");
    }
    // Once it is the user's, a pattern goes along it.
    let hold = SketchEdit::HoldDerivation {
        derivation: named(&names[0]),
    };
    let (s, _) = s.edit(&[hold]).expect("takes it over");
    let is_new =
        |(_, e): &(EntityId, &Entity)| matches!(e.geometry, EntityGeometry::ControlPointSpline(_)) && e.name != spline;
    let own = s
        .entities()
        .find(is_new)
        .map(|(_, e)| e.name.clone())
        .expect("the spline taken over");
    s.edit(&[repeat(&[line], along(&own))]).expect("a pattern along it");
}

#[test]
fn a_solve_that_changes_what_an_offset_consists_of_keeps_the_sizes_of_the_sketch() {
    // As drawn the corner is cut back; its line turns down to a point on a line below, where an arc joins the lines.
    let first = line_edits(0, 0.0, 0.0, 10.0, 0.0);
    let (s, made) = build(
        &[
            first,
            line_edits(3, 10.0, 0.0, 20.0, 2.0),
            line_edits(6, 0.0, -5.0, 30.0, -5.0),
        ]
        .concat(),
    );
    let point = |k: usize| made[k][0].clone();
    let s = s.merge_points(&point(1), &point(3)).expect("one corner");
    let (s, _) = s.offset_entities(&[point(2), point(5)], 2.0).expect("offsets");
    assert_eq!(curves(&s).len(), 2);
    let mut edits: Vec<SketchEdit> = [0, 1, 6, 7]
        .map(|k| {
            condition(G::Fix {
                point: named(&point(k)),
            })
        })
        .to_vec();
    edits.push(condition(G::PointOnCurve {
        point: named(&point(4)),
        curve: named(&point(8)),
    }));
    let (s, _) = s.edit(&edits).expect("turns the second line down");
    assert_eq!(curves(&s).len(), 3, "an arc joins the lines");
    assert_follows(&s);
}

#[test]
fn a_fillet_whose_arc_has_no_parallel_names_a_curve_that_is_there() {
    let (s, lines, _) = offset_rectangle(-3.0);
    let corner = s.entity(entity_id(&s, &lines[0])).geometry.points()[0];
    let fillet = SketchEdit::Fillet {
        corner: named(&s.point(corner).name),
        radius: 2.0,
    };
    let Err(SketchError::NotOffsettable(source)) = s.edit(&[fillet]) else {
        panic!("an arc of the radius 2 has no parallel 3 inside");
    };
    assert!(lines.contains(&source), "{source:?}");
}

#[test]
fn a_curve_cut_at_an_image_of_its_own_offset_gets_an_end_of_its_own() {
    let (s, made) = build(&line_edits(0, 0.0, 0.0, 40.0, 0.0));
    let line = made[2][0].clone();
    let (s, names) = s.offset_entities(std::slice::from_ref(&line), 4.0).expect("offsets");
    // The offset turned by a right angle about (20, 0) crosses the line at (16, 0).
    let center = SketchEdit::AddPoint {
        position: at(20.0, 0.0),
    };
    let turned = SketchEdit::AddPattern {
        seeds: vec![named(&names[1])],
        layout: PatternSpec::Circular {
            axis: PatternAxis::Center(created(0, 0)),
            count: 4,
            turn: None,
        },
        expressions: PatternExpressions::default(),
        skipped: Vec::new(),
    };
    let (s, _) = s.edit(&[center, turned]).expect("repeats the offset");
    let trim = SketchEdit::Trim {
        entity: named(&line),
        pick: at(2.0, 0.0),
    };
    let (s, _) = s.edit(&[trim]).expect("trims");
    assert_follows(&s);
    let ends = s
        .entities()
        .filter(|(_, e)| !e.follows && e.instance.is_none())
        .filter_map(|(_, e)| e.geometry.ends().map(|(start, _)| s.point(start).position));
    assert!(ends.into_iter().any(|start| start.coincides(at(16.0, 0.0), SOLVED)));
}

#[test]
fn a_point_of_an_offset_that_a_relation_holds_stays_when_its_source_goes() {
    let (s, made) = build(&[line_edits(0, 0.0, 0.0, 10.0, 0.0), line_edits(3, 0.0, 20.0, 10.0, 20.0)].concat());
    let (first, second) = (made[2][0].clone(), made[5][0].clone());
    let (s, _) = s
        .offset_entities(&[first.clone(), second.clone()], 2.0)
        .expect("offsets");
    let of_first = curves(&s)
        .into_iter()
        .find(|name| apart(&s, name, &first) < 3.0)
        .expect("its offset");
    let end = s.entity(entity_id(&s, &of_first)).geometry.points()[0];
    let level = condition(G::HorizontalPoints {
        a: named(&s.point(end).name),
        b: named(&made[3][0]),
    });
    let (s, constraint) = s.edit(&[level]).expect("solves");
    let (s, _) = s
        .edit(&[SketchEdit::RemoveEntity { entity: named(&first) }])
        .expect("removes the source");
    assert_eq!(curves(&s).len(), 1, "the offset of the other line");
    assert!(s.object(&constraint[0][0]).is_ok(), "the relation holds on");
    assert_follows(&s);
}

/// The sketch with the curve `name` dragged from `grab` to `to`.
fn drag_curve(s: &Sketch, name: &Name, grab: Vec3, to: Vec3) -> Sketch {
    let pulls = s.entity_pulls(name, grab, to).expect("a curve");
    s.drag_pulls(&pulls).expect("drags")
}

#[test]
fn a_dragged_circle_of_an_offset_grows_with_its_source() {
    let center = SketchEdit::AddPoint { position: at(1.0, 2.0) };
    let circle = SketchEdit::AddEntity {
        geometry: EntityGeometry::Circle(CircleEntity {
            center: created(0, 0),
            radius: 5.0,
        }),
        construction: false,
    };
    let (s, made) = build(&[center, circle]);
    let (s, names) = s.offset_entities(&made[1], 2.0).expect("offsets");
    let s = drag_curve(&s, &names[1], at(8.0, 2.0), at(11.0, 2.0));
    assert_follows(&s);
    let radius = |name: &Name| match &s.entity(entity_id(&s, name)).geometry {
        EntityGeometry::Circle(circle) => circle.radius,
        other => panic!("{other:?} is no circle"),
    };
    assert!((radius(&names[1]) - 10.0).abs() < 1e-2, "{}", radius(&names[1]));
    assert!((radius(&names[1]) - radius(&made[1][0]) - 2.0).abs() < SOLVED);
    assert!(position(&s, &made[0][0]).dist(at(1.0, 2.0)) < 1e-2);
}

#[test]
fn a_dragged_parallel_of_a_spline_moves_with_the_whole_spline() {
    let closed = CubicEnds::Closed;
    for ends in [CubicEnds::Open([None, None]), closed] {
        let (s, made) = build(&spline_edits(
            0,
            &[(0.0, 0.0), (20.0, -4.0), (25.0, 15.0), (3.0, 18.0)],
            ends,
        ));
        let (s, names) = s.offset_entities(&made[4], 2.0).expect("offsets");
        let dragged = drag_curve(&s, &names[1], at(20.0, -6.0), at(23.0, -1.0));
        assert_follows(&dragged);
        for point in made[..4].iter().flatten() {
            let way = position(&dragged, point) - position(&s, point);
            assert!(way.dist(at(3.0, 5.0)) < SOLVED, "{way:?}");
        }
    }
}

#[test]
fn a_dragged_offset_takes_its_sources_along() {
    // The left side of the inner rectangle, moved outward by the pointer.
    let (s, lines, _) = offset_rectangle(-3.0);
    let inner = curves(&s);
    let left = inner.iter().find(|name| apart(&s, name, &lines[3]) < 3.0 + SOLVED);
    let left = left.expect("the offset of the left side").clone();
    let dragged = drag_curve(&s, &left, at(3.0, 10.0), at(-2.0, 10.0));
    let left = entity_id(&s, &left);
    assert_follows(&dragged);
    let x = |s: &Sketch, entity: EntityId| s.point(s.entity(entity).geometry.points()[0]).position.x;
    assert!((x(&dragged, left) + 2.0).abs() < 1e-2, "{}", x(&dragged, left));
    assert!((x(&dragged, entity_id(&dragged, &lines[3])) + 5.0).abs() < 1e-2);
    // A corner of it.
    let corner = s.point(s.entity(left).geometry.points()[0]).name.clone();
    let place = position(&s, &corner);
    let dragged = s.drag(&corner, place + at(-4.0, -1.0)).expect("drags");
    assert_follows(&dragged);
    assert!(position(&dragged, &corner).dist(place + at(-4.0, -1.0)) < 1e-2);
}

#[test]
fn an_edit_of_a_curve_of_an_offset_makes_it_the_users_and_the_others_follow_on() {
    let (s, lines, _) = offset_rectangle(-3.0);
    let inner = curves(&s);
    let bottom = inner
        .iter()
        .find(|name| apart(&s, name, &lines[0]) < 3.0 + SOLVED)
        .expect("the bottom");
    let split = SketchEdit::Split {
        entity: named(bottom),
        at: SplitPlace::Nearest(at(20.0, 3.0)),
    };
    let (s, _) = s.edit(&[split]).expect("splits");
    assert_eq!(curves(&s).len(), 3, "the other sides follow");
    let own = |s: &Sketch| {
        let lines = s
            .entities()
            .filter(|(_, e)| !e.follows && matches!(e.geometry, EntityGeometry::Line(_)));
        lines.count()
    };
    assert_eq!(own(&s), 4 + 2, "the pieces of the bottom are the user's");
    assert_follows(&s);
}

#[test]
fn the_offset_of_a_line_is_repeated_and_mirrored_as_any_line() {
    let (s, made) = build(&[line_edits(0, 0.0, 0.0, 10.0, 0.0), line_edits(3, 0.0, 30.0, 10.0, 30.0)].concat());
    let (line, axis) = (made[2][0].clone(), made[5][0].clone());
    let (s, names) = s.offset_entities(std::slice::from_ref(&line), 2.0).expect("offsets");
    let mirror = SketchEdit::Mirror {
        entities: vec![named(&names[1])],
        line: named(&axis),
    };
    let (s, _) = s.edit(&[mirror]).expect("mirrors");
    assert_follows(&s);
    let ring = PatternSpec::Circular {
        axis: PatternAxis::Line(named(&axis)),
        count: 3,
        turn: None,
    };
    let along = PatternSpec::Along(CurveDirection {
        path: named(&line),
        count: 3,
        spacing: CurveSpacing::Even,
        reverse: false,
        turned: false,
    });
    assert!(
        s.edit(&[repeat(&[&names[1]], ring)]).is_err(),
        "no turn about a line of a planar sketch"
    );
    let (s, _) = s.edit(&[repeat(&[&names[1]], along)]).expect("repeats the offset");
    let s = s.drag(&made[1][0], at(14.0, 3.0)).expect("drags");
    assert_follows(&s);
    // What is mirrored lies as far above the axis as the offset below.
    let off = apart(&s, &names[1], &axis);
    let images = s
        .entities()
        .filter(|(_, e)| !e.follows && e.instance.is_none() && e.name != line && e.name != axis);
    let images: Vec<Name> = images.map(|(_, e)| e.name.clone()).collect();
    assert_eq!(images.len(), 1, "the mirror image");
    assert!((apart(&s, &images[0], &axis) - off).abs() < LINEAR_RESOLUTION);
}

#[test]
fn the_offset_of_an_image_of_a_line_is_one_of_its_pieces_where_the_line_is_cut() {
    let (s, made) = build(&line_edits(0, 0.0, 0.0, 20.0, 0.0));
    let line = made[2][0].clone();
    let (s, _) = s.edit(&[repeat(&[&line], row(30.0, 2))]).expect("repeats the line");
    let is_image = |e: &Entity| e.instance.is_some() && matches!(e.geometry, EntityGeometry::Line(_));
    let image = s
        .entities()
        .find(|(_, e)| is_image(e))
        .expect("the image")
        .1
        .name
        .clone();
    for (sources, pieces) in [(vec![image.clone()], 2), (vec![line.clone(), image.clone()], 4)] {
        let (s, _) = s.offset_entities(&sources, 3.0).expect("offsets");
        let (s, _) = s
            .split(&line, SplitPlace::Nearest(at(8.0, 0.0)))
            .expect("the line is cut, and its image with it");
        assert_eq!(curves(&s).len(), pieces);
        assert_follows(&s);
        let s = s.drag(&made[1][0], at(20.0, 4.0)).expect("drags the end of the line");
        assert_eq!(curves(&s).len(), pieces);
        assert_follows(&s);
    }
}

#[test]
fn an_offset_is_construction_geometry_where_asked() {
    let (s, _, spline) = wave();
    let offset = SketchEdit::OffsetEntities {
        sources: vec![named(&spline)],
        distance: 2.0,
        construction: true,
    };
    let (s, _) = s.edit(&[offset]).expect("offsets");
    let parallel = curves(&s);
    assert!(s.entity(entity_id(&s, &parallel[0])).construction);
    assert!(!s.entity(entity_id(&s, &spline)).construction);
}
