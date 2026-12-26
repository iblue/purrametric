//! Tests of offsets of entities of the sketch itself: what they yield against C(t) + d · n(t) of the test's own, how
//! they follow, what is refused and what the edits of their entities make of them.

use std::f64::consts::PI;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CubicEnds, CurveEval};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, sqrt};

use crate::constraint::{GeometricConstraint as G, ValueConstraint as V};
use crate::curve::EntityCurve;
use crate::edit::{FIRST_YIELDED, SketchEdit, SketchRef, SplitPlace};
use crate::entity::{ArcEntity, ControlPointSplineEntity, EntityGeometry, LineEntity, PointEntity};
use crate::error::SketchError;
use crate::id::EntityId;
use crate::pattern_tests::{add as add_pattern, edited, row};
use crate::sketch::Sketch;
use crate::test_support::{
    SOLVED, assert_rows_match_quotients, build, circle_edits, condition, created, dimension, dimensioned_rectangle,
    empty, entity_id, ground, line_edits, named, of_every_kind, position, rectangle, sketch_name, spline_edits,
    text_edits,
};

/// How far an offset may lie from the parallel: the fit is within the linear resolution, and so are the joints.
const FITTED: f64 = 2.0 * LINEAR_RESOLUTION;

/// The number of places a curve is compared at.
const PLACES: usize = 64;

fn add_point(x: f64, y: f64) -> SketchEdit {
    SketchEdit::AddPoint {
        position: Vec3::new(x, y, 0.0),
    }
}

fn add(geometry: EntityGeometry<SketchRef>) -> SketchEdit {
    SketchEdit::AddEntity {
        geometry,
        construction: false,
    }
}

fn offset(distance: f64, entities: &[SketchRef]) -> SketchEdit {
    SketchEdit::OffsetEntities {
        distance,
        entities: entities.to_vec(),
        construction: false,
    }
}

/// The sketch with the offset of `entities`, and the names of it, of its entities and of its points.
fn with_offset(s: &Sketch, distance: f64, entities: &[&Name]) -> Result<(Sketch, Vec<Name>), SketchError> {
    let entities: Vec<SketchRef> = entities.iter().map(|n| named(n)).collect();
    let (s, mut made) = s.edit(&[offset(distance, &entities)])?;
    Ok((s, made.remove(0)))
}

fn curve(s: &Sketch, e: EntityId) -> EntityCurve {
    s.entity_curve(e).expect("not degenerate").expect("a curve")
}

/// The entities the offset `name` has.
fn yielded(s: &Sketch, name: &Name) -> Vec<EntityId> {
    let id = s.derivation_id(name).expect("the offset is there");
    s.derived_entities(id)
}

fn is_there(s: &Sketch, name: &Name) -> bool {
    s.derivation_id(name).is_ok()
}

/// Checks that `image` is the parallel of `source` at `left` to the left of its direction, by the normal of the curve
/// turned by a right angle, in both directions: no place of either is off the other.
fn assert_parallel(s: &Sketch, source: EntityId, image: EntityId, left: f64, case: &str) {
    let (of, to) = (curve(s, source), curve(s, image));
    for k in 0..=PLACES {
        let share = k as f64 / PLACES as f64;
        let t = of.t0 + (of.t1 - of.t0) * share;
        let d = of.curve.derivative(t);
        let wanted = of.curve.eval(t) + Vec3::new(-d.y, d.x, 0.0) * (left / d.length());
        let (_, off) = to.curve.project(wanted, to.t0, to.t1);
        assert!(off <= FITTED, "{case}: at the share {share} the parallel is {off} away");
        let there = to.curve.eval(to.t0 + (to.t1 - to.t0) * share);
        let (_, away) = of.curve.project(there, of.t0, of.t1);
        assert!(
            (away - left.abs()).abs() <= FITTED,
            "{case}: the place of the offset at the share {share} is {away} from its entity"
        );
    }
}

/// The spline by the control points (∓a, 0), (∓b, h) with its legs level and as long as each other, and a line from the
/// middle of the upper one down to the origin.
fn arch() -> (Sketch, Name) {
    let control = ControlPointSplineEntity {
        points: (0..4).map(|i| created(i, 0)).collect(),
        degree: 3,
        closed: false,
        knots: None,
    };
    let mut edits = vec![
        add_point(-80.0, 0.0),
        add_point(-45.0, 60.0),
        add_point(45.0, 60.0),
        add_point(80.0, 0.0),
        add(EntityGeometry::ControlPointSpline(control)),
    ];
    edits.push(condition(G::HorizontalPoints {
        a: created(0, 0),
        b: created(3, 0),
    }));
    let (s, made) = build(&edits);
    (s, made[4][0].clone())
}

/// The place and the unit normal to the left of the cubic with the control points `p` at `t`, by Bernstein's
/// polynomials.
fn bernstein(p: [Vec3; 4], t: f64) -> (Vec3, Vec3) {
    let u = 1.0 - t;
    let place = p[0] * (u * u * u) + p[1] * (3.0 * u * u * t) + p[2] * (3.0 * u * t * t) + p[3] * (t * t * t);
    let rate = (p[1] - p[0]) * (3.0 * u * u) + (p[2] - p[1]) * (6.0 * u * t) + (p[3] - p[2]) * (3.0 * t * t);
    (place, Vec3::new(-rate.y, rate.x, 0.0) * (1.0 / rate.length()))
}

/// Checks the only entity of the offset `name` against the parallel of the cubic of the four control points of
/// `spline`.
fn assert_follows_cubic(s: &Sketch, spline: &Name, name: &Name, left: f64) {
    let EntityGeometry::ControlPointSpline(c) = &s.entity(entity_id(s, spline)).geometry else {
        panic!("a spline by control points")
    };
    let p: [Vec3; 4] = std::array::from_fn(|i| s.point(c.points[i]).position);
    let images = yielded(s, name);
    assert_eq!(images.len(), 1);
    let image = curve(s, images[0]);
    for k in 0..=PLACES {
        let (place, normal) = bernstein(p, k as f64 / PLACES as f64);
        let (_, off) = image.curve.project(place + normal * left, image.t0, image.t1);
        assert!(off <= FITTED, "{off} off at {k}");
    }
    let (start, end) = s.entity(images[0]).geometry.ends().expect("it is open");
    for (point, t) in [(start, 0.0), (end, 1.0)] {
        let (place, normal) = bernstein(p, t);
        assert!(s.point(point).position.coincides(place + normal * left, FITTED));
    }
}

#[test]
fn every_kind_of_curve_is_offset_to_both_sides() {
    let mut s = empty();
    let kinds = of_every_kind(&mut s);
    let (s, _) = s.edit(&[]).expect("the kinds stand on their own");
    for (kind, e) in kinds.into_iter().filter(|&(kind, _)| kind != "point") {
        for distance in [0.4, -0.4] {
            let case = format!("{kind} by {distance}");
            let name = s.entity(e).name.clone();
            let (after, made) = with_offset(&s, distance, &[&name]).unwrap_or_else(|e| panic!("{case}: {e:?}"));
            let images = yielded(&after, &made[0]);
            assert_eq!(images.len(), 1, "{case}");
            // A closed curve moves outward, which is the right of one that runs counterclockwise.
            let source = curve(&after, e);
            let is_closed = after.entity(e).geometry.ends().is_none();
            let middle = (0..PLACES).map(|k| k as f64 / PLACES as f64);
            let area: f64 = middle
                .map(|share| {
                    let t = source.t0 + (source.t1 - source.t0) * share;
                    let (p, d) = (source.curve.eval(t), source.curve.derivative(t));
                    p.x * d.y - p.y * d.x
                })
                .sum();
            let left = if is_closed && area > 0.0 { -distance } else { distance };
            assert_parallel(&after, e, images[0], left, &case);
            assert_eq!(
                after.analysis().degrees_of_freedom,
                s.analysis().degrees_of_freedom,
                "{case}: an offset is determined by its entity"
            );
            assert_eq!(
                after.solve().expect("solves again").content(),
                after.content(),
                "{case}"
            );
        }
    }
}

#[test]
fn the_rows_of_every_kind_match_their_quotients() {
    let mut s = empty();
    let kinds = of_every_kind(&mut s);
    let mut s = s.solve().expect("the kinds stand on their own");
    for (kind, e) in kinds.into_iter().filter(|&(kind, _)| kind != "point") {
        let name = s.entity(e).name.clone();
        s = with_offset(&s, 0.4, &[&name]).expect("offset").0;
        println!("{kind}");
        assert_rows_match_quotients(&s);
    }
    let (corner, made) = build(&rectangle(0.0, 0.0, 10.0, 6.0));
    for distance in [-1.0, 1.0] {
        let (s, _) = with_offset(&corner, distance, &[&made[4][0], &made[5][0]]).expect("offset");
        assert_rows_match_quotients(&s);
    }
}

#[test]
fn the_offset_of_a_spline_follows_its_control_points_and_its_distance() {
    let (s, spline) = arch();
    let (s, made) = with_offset(&s, 5.0, &[&spline]).expect("offset");
    assert_follows_cubic(&s, &spline, &made[0], 5.0);
    let point = {
        let EntityGeometry::ControlPointSpline(c) = &s.entity(entity_id(&s, &spline)).geometry else {
            panic!("a spline by control points")
        };
        s.point(c.points[1]).name.clone()
    };
    let dragged = s.drag(&point, Vec3::new(-60.0, 75.0, 0.0)).expect("free to go");
    assert!(position(&dragged, &point).coincides(Vec3::new(-60.0, 75.0, 0.0), 1e-3));
    assert_follows_cubic(&dragged, &spline, &made[0], 5.0);
    let further = SketchEdit::SetOffsetDistance {
        derivation: named(&made[0]),
        distance: -8.0,
    };
    let (other, _) = dragged.edit(&[further]).expect("to the other side");
    assert_follows_cubic(&other, &spline, &made[0], -8.0);
    for name in &made {
        assert!(other.object(name).is_ok(), "{} is still there", name.to_text());
    }
}

#[test]
fn a_line_between_a_spline_and_its_offset_moves_both() {
    // Level from the end of the spline to that of its offset, the normal there is level and the spline starts upright.
    let (s, spline) = arch();
    let (s, made) = with_offset(&s, 5.0, &[&spline]).expect("offset");
    let ends = |s: &Sketch, e: EntityId| s.entity(e).geometry.ends().expect("it is open");
    let (from, _) = ends(&s, entity_id(&s, &spline));
    let (to, _) = ends(&s, yielded(&s, &made[0])[0]);
    let line = LineEntity {
        start: named(&s.point(from).name),
        end: named(&s.point(to).name),
    };
    let edits = [
        add(EntityGeometry::Line(line)),
        condition(G::HorizontalLine { line: created(0, 0) }),
    ];
    let (s, _) = s.edit(&edits).expect("the spline turns");
    let (a, b) = (s.point(from).position, s.point(to).position);
    assert!(
        (a.y - b.y).abs() <= SOLVED && (a.x - b.x - 5.0).abs() <= FITTED,
        "{a:?} {b:?}"
    );
    assert_follows_cubic(&s, &spline, &made[0], 5.0);
}

#[test]
fn a_point_on_the_offset_of_a_spline_stays_on_it() {
    let (s, spline) = arch();
    let (s, made) = with_offset(&s, 5.0, &[&spline]).expect("offset");
    let edits = [
        add_point(3.0, 52.0),
        condition(G::PointOnCurve {
            point: created(0, 0),
            curve: named(&made[1]),
        }),
    ];
    let (s, on) = s.edit(&edits).expect("a point on the offset");
    let EntityGeometry::ControlPointSpline(c) = &s.entity(entity_id(&s, &spline)).geometry else {
        panic!("a spline by control points")
    };
    let second = s.point(c.points[1]).name.clone();
    for to in [Vec3::new(-60.0, 75.0, 0.0), Vec3::new(-30.0, 90.0, 0.0)] {
        let s = s.drag(&second, to).expect("free to go");
        assert_follows_cubic(&s, &spline, &made[0], 5.0);
        let image = curve(&s, yielded(&s, &made[0])[0]);
        let (_, off) = image.curve.project(position(&s, &on[0][0]), image.t0, image.t1);
        assert!(off <= SOLVED, "the point is {off} off the offset");
    }
}

#[test]
fn a_rectangle_is_offset_outward_with_arcs_and_inward_with_corners() {
    let (s, made) = build(&dimensioned_rectangle());
    let sides: Vec<&Name> = (4..8).map(|i| &made[i][0]).collect();
    let (outward, names) = with_offset(&s, 2.0, &sides).expect("outward");
    let arcs = |s: &Sketch, name: &Name| {
        let is_arc = |e: &&EntityId| matches!(s.entity(**e).geometry, EntityGeometry::Arc(_));
        yielded(s, name).iter().filter(is_arc).count()
    };
    assert_eq!((yielded(&outward, &names[0]).len(), arcs(&outward, &names[0])), (8, 4));
    let (inward, names_in) = with_offset(&s, -2.0, &sides).expect("inward");
    assert_eq!(
        (yielded(&inward, &names_in[0]).len(), arcs(&inward, &names_in[0])),
        (4, 0)
    );
    let bounds = |s: &Sketch, name: &Name| {
        let places: Vec<Vec3> = yielded(s, name)
            .into_iter()
            .flat_map(|e| s.entity(e).geometry.points())
            .map(|p| s.point(p).position)
            .collect();
        let most = |f: &dyn Fn(&Vec3) -> f64| places.iter().map(f).fold(f64::MIN, f64::max);
        [most(&|p| -p.x), most(&|p| p.x), most(&|p| -p.y), most(&|p| p.y)]
    };
    let near = |a: [f64; 4], b: [f64; 4]| a.iter().zip(&b).all(|(a, b)| (a - b).abs() <= SOLVED);
    assert!(near(bounds(&outward, &names[0]), [2.0, 22.0, 2.0, 10.0]));
    assert!(near(bounds(&inward, &names_in[0]), [-2.0, 18.0, -2.0, 6.0]));
    // Its width is the second dimension from the end; the offset has none of its own and goes along.
    let width = &made[made.len() - 2][0];
    let wider = outward.set_value(width, 30.0).expect("wider");
    assert!(near(bounds(&wider, &names[0]), [2.0, 32.0, 2.0, 10.0]));
    let wider = inward.set_value(width, 30.0).expect("wider");
    assert!(near(bounds(&wider, &names_in[0]), [-2.0, 28.0, -2.0, 6.0]));
}

#[test]
fn a_dimension_on_the_offset_drives_the_entity() {
    let (s, made) = build(&circle_edits(0, 3.0, 4.0, 10.0));
    let (s, names) = with_offset(&s, 2.0, &[&made[1][0]]).expect("offset");
    let edit = dimension(V::Radius {
        circle: named(&names[1]),
        value: 7.0,
    });
    let (s, _) = s.edit(&[edit]).expect("the circle shrinks");
    let EntityGeometry::Circle(circle) = &s.entity(entity_id(&s, &made[1][0])).geometry else {
        panic!("a circle")
    };
    assert!((circle.radius - 5.0).abs() <= SOLVED);
}

#[test]
fn a_distance_that_reaches_the_curvature_is_refused() {
    let quarter = 5.0 * sqrt(0.5);
    let arc = ArcEntity {
        center: created(0, 0),
        start: created(1, 0),
        mid: created(2, 0),
        end: created(3, 0),
    };
    let (s, made) = build(&[
        add_point(0.0, 0.0),
        add_point(5.0, 0.0),
        add_point(quarter, quarter),
        add_point(0.0, 5.0),
        add(EntityGeometry::Arc(arc)),
    ]);
    let refused = SketchError::NotOffsettable(made[4][0].clone());
    // Left of the arc is its centre.
    assert_eq!(with_offset(&s, 5.0, &[&made[4][0]]).err(), Some(refused.clone()));
    assert_eq!(with_offset(&s, 6.0, &[&made[4][0]]).err(), Some(refused));
    assert!(with_offset(&s, 4.0, &[&made[4][0]]).is_ok());
    // The cubic of (0, 0), (0, 10), (2, 10), (2, 0) turns by half a turn over a width of 2 only.
    let narrow = [(0.0, 0.0), (0.0, 10.0), (2.0, 10.0), (2.0, 0.0)];
    let control = ControlPointSplineEntity {
        points: (0..4).map(|i| created(i, 0)).collect(),
        degree: 3,
        closed: false,
        knots: None,
    };
    let mut edits: Vec<SketchEdit> = narrow.iter().map(|&(x, y)| add_point(x, y)).collect();
    edits.push(add(EntityGeometry::ControlPointSpline(control)));
    let (s, made) = build(&edits);
    let spline = &made[4][0];
    let refused = SketchError::NotOffsettable(spline.clone());
    assert_eq!(with_offset(&s, -2.0, &[spline]).err(), Some(refused));
    let (s, names) = with_offset(&s, 3.0, &[spline]).expect("to the outside there is always room");
    let back = SketchEdit::SetOffsetDistance {
        derivation: named(&names[0]),
        distance: -2.0,
    };
    assert_eq!(s.edit(&[back]).err(), Some(SketchError::NotOffsettable(spline.clone())));
}

#[test]
fn a_parallel_that_crosses_itself_far_from_a_bend_is_refused() {
    // A loop with a neck of 2 that nowhere bends sharply: 1.5 to the inside its sides pass each other.
    let around = [
        (-1.0, 0.0),
        (-6.0, -8.0),
        (-10.0, -20.0),
        (0.0, -30.0),
        (10.0, -20.0),
        (6.0, -8.0),
        (1.0, 0.0),
        (6.0, 8.0),
        (10.0, 20.0),
        (0.0, 30.0),
        (-10.0, 20.0),
        (-6.0, 8.0),
    ];
    let (s, made) = build(&spline_edits(0, &around, CubicEnds::Closed));
    let spline = &made[around.len()][0];
    assert!(with_offset(&s, -0.5, &[spline]).is_ok());
    assert_eq!(
        with_offset(&s, -1.5, &[spline]).err(),
        Some(SketchError::NotOffsettable(spline.clone()))
    );
}

#[test]
fn a_drag_never_folds_the_offset() {
    let (s, spline) = arch();
    let (s, made) = with_offset(&s, -20.0, &[&spline]).expect("offset inside");
    let EntityGeometry::ControlPointSpline(c) = &s.entity(entity_id(&s, &spline)).geometry else {
        panic!("a spline by control points")
    };
    let second = s.point(c.points[1]).name.clone();
    match s.drag(&second, Vec3::new(75.0, 60.0, 0.0)) {
        Ok(there) => assert_follows_cubic(&there, &spline, &made[0], -20.0),
        Err(error) => assert_eq!(error, SketchError::NotOffsettable(spline)),
    }
}

#[test]
fn what_has_no_parallel_is_refused() {
    let mut edits = text_edits(0, (0.0, 0.0), 7.2, "A");
    edits.push(add_point(30.0, 0.0));
    edits.push(add(EntityGeometry::Point(PointEntity { point: created(3, 0) })));
    let (s, made) = build(&edits);
    for name in [&made[2][0], &made[4][0]] {
        assert_eq!(
            with_offset(&s, 1.0, &[name]).err(),
            Some(SketchError::NotOffsettable(name.clone()))
        );
    }
    let mut spatial = line_edits(0, 0.0, 0.0, 10.0, 0.0);
    spatial.push(offset(1.0, &[created(2, 0)]));
    assert!(Sketch::new_spatial(sketch_name(), ground()).edit(&spatial).is_err());
}

#[test]
fn an_offset_goes_with_its_last_entity() {
    let (s, made) = build(&rectangle(0.0, 0.0, 10.0, 6.0));
    let sides: Vec<&Name> = (4..8).map(|i| &made[i][0]).collect();
    let (mut s, names) = with_offset(&s, -1.0, &sides).expect("offset");
    for (k, side) in sides.iter().enumerate() {
        s = s.remove_entity(side).expect("it goes");
        let left = sides.len() - 1 - k;
        assert_eq!(is_there(&s, &names[0]), left > 0);
        if left > 0 {
            assert_eq!(yielded(&s, &names[0]).len(), left);
        }
    }
    assert_eq!(s.entities().filter(|(_, e)| e.is_taken()).count(), 0);
}

#[test]
fn the_pieces_of_a_split_entity_keep_its_offset_and_its_side() {
    let (s, spline) = arch();
    let (s, made) = with_offset(&s, 5.0, &[&spline]).expect("offset");
    let (s, pieces) = s
        .split(&spline, SplitPlace::Nearest(Vec3::new(0.0, 45.0, 0.0)))
        .expect("split");
    let images = yielded(&s, &made[0]);
    assert_eq!(images.len(), 2);
    for (piece, image) in pieces.iter().zip(images) {
        assert_parallel(&s, entity_id(&s, piece), image, 5.0, "a piece");
    }
    let trimmed = s.remove_entity(&pieces[0]).expect("a piece goes");
    assert_eq!(yielded(&trimmed, &made[0]).len(), 1);
}

#[test]
fn a_fillet_joins_the_offset_of_its_lines() {
    let (s, made) = build(&rectangle(0.0, 0.0, 20.0, 12.0));
    let sides: Vec<&Name> = (4..8).map(|i| &made[i][0]).collect();
    let (s, names) = with_offset(&s, -1.0, &sides).expect("offset");
    let fillet = SketchEdit::Fillet {
        corner: named(&made[1][0]),
        radius: 3.0,
    };
    let (s, joint) = s.edit(&[fillet]).expect("a fillet");
    let images = yielded(&s, &names[0]);
    assert_eq!(images.len(), 5);
    let arc = images
        .into_iter()
        .find(|&e| matches!(s.entity(e).geometry, EntityGeometry::Arc(_)))
        .expect("the parallel of the fillet");
    let placed = curve(&s, arc);
    let length = placed.curve.derivative(placed.t0).length() * (placed.t1 - placed.t0);
    assert!(
        (length - 2.0 * PI / 2.0).abs() <= FITTED,
        "a quarter of the radius 2: {length}"
    );
    let EntityGeometry::Arc(own) = &s.entity(entity_id(&s, &joint[0][0])).geometry else {
        panic!("a fillet is an arc")
    };
    let center = s.entity(arc).geometry.center().expect("an arc has a centre");
    let apart = s.point(own.center).position.dist(s.point(*center).position);
    assert!(apart <= SOLVED);
}

#[test]
fn an_offset_of_an_offset_follows_both() {
    let (s, spline) = arch();
    let (s, first) = with_offset(&s, 5.0, &[&spline]).expect("offset");
    let (s, second) = with_offset(&s, 3.0, &[&first[1]]).expect("offset of the offset");
    let EntityGeometry::ControlPointSpline(c) = &s.entity(entity_id(&s, &spline)).geometry else {
        panic!("a spline by control points")
    };
    let point = s.point(c.points[2]).name.clone();
    let s = s.drag(&point, Vec3::new(60.0, 70.0, 0.0)).expect("free to go");
    assert_follows_cubic(&s, &spline, &first[0], 5.0);
    let source = entity_id(&s, &first[1]);
    assert_parallel(&s, source, yielded(&s, &second[0])[0], 3.0, "the second offset");
    let gone = s.remove_entity(&spline).expect("it goes");
    assert!(!is_there(&gone, &first[0]) && !is_there(&gone, &second[0]));
}

#[test]
fn a_held_offset_stays_where_it_is() {
    let (s, spline) = arch();
    let (s, made) = with_offset(&s, 5.0, &[&spline]).expect("offset");
    let hold = SketchEdit::HoldDerivation {
        derivation: named(&made[0]),
    };
    let (held, _) = s.edit(&[hold]).expect("held");
    let before = curve(&held, yielded(&held, &made[0])[0]);
    let gone = held.remove_entity(&spline).expect("it goes");
    let after = curve(&gone, yielded(&gone, &made[0])[0]);
    assert!(
        before
            .curve
            .eval(before.t0)
            .coincides(after.curve.eval(after.t0), SOLVED)
    );
    let remove = SketchEdit::RemoveDerivation {
        derivation: named(&made[0]),
    };
    let (gone, _) = s.edit(&[remove]).expect("removed");
    assert!(!is_there(&gone, &made[0]) && gone.object(&spline).is_ok());
}

#[test]
fn a_content_gives_the_offset_back() {
    let (s, spline) = arch();
    let (s, made) = with_offset(&s, 5.0, &[&spline]).expect("offset");
    let content = s.content();
    let own: Vec<_> = content.derivations.iter().flat_map(|d| &d.own).collect();
    assert_eq!((own.len(), &own[0].entity, own[0].is_left), (1, &spline, true));
    let back = Sketch::from_content(sketch_name(), ground(), content.clone()).expect("the content is whole");
    assert_eq!(back.content(), content);
    assert_eq!(back.solve().expect("solves").content(), content);
    // A copy with another name has the offset of its own spline.
    let other = Name::numbered(None, Token::Sketch, 7);
    let copy = Sketch::from_content(other.clone(), ground(), content.renamed(&sketch_name(), &other)).expect("whole");
    let id = copy.derivations().next().expect("the offset").0;
    let source = copy.derivation(id).own[0].entity;
    assert_parallel(&copy, source, copy.derived_entities(id)[0], 5.0, "the copy");
    // One whose entity is missing is no content.
    let mut broken = content;
    broken.derivations[0].own[0].entity = made[1].clone();
    assert!(Sketch::from_content(sketch_name(), ground(), broken).is_err());
}

#[test]
fn an_open_chain_takes_its_side_from_its_first_entity() {
    // A corner drawn away from its point on both sides: the second line runs against the chain.
    let (s, made) = build(&[
        add_point(0.0, 0.0),
        add_point(10.0, 0.0),
        add_point(10.0, 10.0),
        add(EntityGeometry::Line(LineEntity {
            start: created(0, 0),
            end: created(1, 0),
        })),
        add(EntityGeometry::Line(LineEntity {
            start: created(2, 0),
            end: created(1, 0),
        })),
    ]);
    let (s, names) = with_offset(&s, 2.0, &[&made[3][0], &made[4][0]]).expect("offset");
    let id = s.derivation_id(&names[0]).expect("there");
    let sides: Vec<bool> = s.derivation(id).own.iter().map(|o| o.is_left).collect();
    assert_eq!(sides, [true, false]);
    let corner = Vec3::new(8.0, 2.0, 0.0);
    let is_corner = |&&p: &&crate::id::SketchPointId| s.point(p).position.coincides(corner, SOLVED);
    assert_eq!(s.derived_points(id).iter().filter(is_corner).count(), 1);
    // The corner drawn into an acute one goes along; without its first line the second keeps its side.
    let dragged = s.drag(&made[2][0], Vec3::new(2.0, 10.0, 0.0)).expect("free to go");
    for (source, image) in [&made[3][0], &made[4][0]].into_iter().zip(yielded(&dragged, &names[0])) {
        let (of, to) = (curve(&dragged, entity_id(&dragged, source)), curve(&dragged, image));
        let (_, away) = of.curve.project(to.curve.eval((to.t0 + to.t1) * 0.5), of.t0, of.t1);
        assert!((away - 2.0).abs() <= SOLVED, "{away}");
    }
    let one = s.remove_entity(&made[3][0]).expect("it goes");
    let image = curve(&one, yielded(&one, &names[0])[0]);
    assert!((image.curve.eval(image.t0).x - 8.0).abs() <= SOLVED);
}

#[test]
fn a_constraint_that_no_solution_meets_is_no_solution_with_an_offset() {
    // The offset of a line of the length 10 is as long.
    let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
    edits.push(dimension(V::PointPointDistance {
        a: created(0, 0),
        b: created(1, 0),
        value: 10.0,
    }));
    edits.push(offset(2.0, &[created(2, 0)]));
    // What it yields: the line first, then its two ends.
    edits.push(dimension(V::PointPointDistance {
        a: created(4, FIRST_YIELDED + 1),
        b: created(4, FIRST_YIELDED + 2),
        value: 12.0,
    }));
    assert!(empty().edit(&edits).is_err());
}

#[test]
fn an_offset_that_would_follow_itself_is_refused() {
    let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
    edits.extend(line_edits(3, 0.0, 20.0, 10.0, 20.0));
    let (s, made) = build(&edits);
    let (lower, upper) = (&made[2][0], &made[5][0]);
    let (s, first) = with_offset(&s, 2.0, &[lower]).expect("offset");
    let (s, second) = with_offset(&s, 2.0, &[upper]).expect("offset");
    let own = s.merge_points(&first[2], &made[0][0]).err();
    assert_eq!(own, Some(SketchError::OffsetOfItself(first[0].clone())));
    // The lower line may start on the offset of the upper one, although that was made later; not the other way as well.
    let one = s.merge_points(&second[2], &made[0][0]).expect("the second goes first");
    let start = position(&one, &second[2]);
    let (from, to) = one.entity(entity_id(&one, lower)).geometry.ends().expect("a line");
    assert!(one.point(from).position.coincides(start, SOLVED));
    let along = one.point(to).position - one.point(from).position;
    let image = yielded(&one, &first[0])[0];
    let moved = one.entity(image).geometry.ends().expect("a line").0;
    let wanted = start + Vec3::new(-along.y, along.x, 0.0) * (2.0 / along.length());
    assert!(one.point(moved).position.coincides(wanted, SOLVED));
    let both = one.merge_points(&first[3], &made[4][0]).err();
    assert!(matches!(both, Some(SketchError::OffsetOfItself(_))), "{both:?}");
}

/// The rectangle of 20 by 8 with an upright line through its middle, its offset by 2 to the inside, and the names of the
/// edits and of the offset.
fn inset() -> (Sketch, Vec<Vec<Name>>, Vec<Name>) {
    let mut edits = dimensioned_rectangle();
    edits.extend(line_edits(edits.len(), 10.0, -5.0, 10.0, 30.0));
    let (s, made) = build(&edits);
    let sides: Vec<&Name> = (4..8).map(|i| &made[i][0]).collect();
    let (s, names) = with_offset(&s, -2.0, &sides).expect("inward");
    (s, made, names)
}

fn ends(s: &Sketch, id: EntityId) -> [Vec3; 2] {
    let (a, b) = s.entity(id).geometry.ends().expect("it is open");
    [a, b].map(|p| s.point(p).position)
}

fn assert_ends(s: &Sketch, id: EntityId, wanted: [(f64, f64); 2], case: &str) {
    for (at, (x, y)) in ends(s, id).into_iter().zip(wanted) {
        assert!(at.dist(Vec3::new(x, y, 0.0)) <= SOLVED, "{case}: {at:?} for {x}, {y}");
    }
}

fn at_distance(name: &Name, distance: f64) -> SketchEdit {
    SketchEdit::SetOffsetDistance {
        derivation: named(name),
        distance,
    }
}

#[test]
fn a_line_of_the_offset_that_is_trimmed_is_the_users_and_the_corners_stay_corners() {
    let (s, made, names) = inset();
    let top = &names[3];
    assert_ends(&s, entity_id(&s, top), [(18.0, 6.0), (2.0, 6.0)], "the top");
    let trim = SketchEdit::Trim {
        entity: named(top),
        pick: Vec3::new(15.0, 6.0, 0.0),
    };
    let (trimmed, pieces) = s.edit(&[trim]).expect("the right half goes");
    let own = entity_id(&trimmed, &pieces[0][0]);
    assert!(!trimmed.entity(own).is_taken());
    // The height and the width are the last two dimensions of the rectangle.
    let [width, height] = [13, 14].map(|i| &made[i][0]);
    let check = |s: &Sketch, (w, h): (f64, f64), d: f64, case: &str| {
        let images = yielded(s, &names[0]);
        assert_eq!(images.len(), 3, "{case}: nothing comes back");
        let (x, y) = (w - d, h - d);
        assert_ends(s, images[0], [(d, d), (x, d)], case);
        // Its upper end had the trimmed line as its neighbour.
        assert_ends(s, images[1], [(x, d), (x, y)], case);
        assert_ends(s, images[2], [(d, y), (d, d)], case);
        let [cut, corner] = ends(s, entity_id(s, &pieces[0][0]));
        assert!(corner.dist(Vec3::new(d, y, 0.0)) <= SOLVED, "{case}: {corner:?}");
        assert!(
            (cut.x - 10.0).abs() <= SOLVED,
            "{case}: the cut leaves the line: {cut:?}"
        );
    };
    check(&trimmed, (20.0, 8.0), 2.0, "trimmed");
    let higher = trimmed.set_value(height, 12.0).expect("higher");
    check(&higher, (20.0, 12.0), 2.0, "higher");
    let wider = higher.set_value(width, 26.0).expect("wider");
    check(&wider, (26.0, 12.0), 2.0, "wider");
    let (further, _) = wider.edit(&[at_distance(&names[0], -3.0)]).expect("further in");
    check(&further, (26.0, 12.0), 3.0, "further in");
    // The source of what was taken over in two pieces: neither of them comes back.
    let split = SplitPlace::Nearest(Vec3::new(12.0, 12.0, 0.0));
    let (pieces_of_top, _) = further.split(&made[6][0], split).expect("split");
    check(&pieces_of_top, (26.0, 12.0), 3.0, "split");
    let back = Sketch::from_content(sketch_name(), ground(), further.content()).expect("the content is whole");
    assert_eq!(back.content(), further.content());
    check(&back.set_value(height, 9.0).expect("lower"), (26.0, 9.0), 3.0, "opened");
}

#[test]
fn another_distance_moves_what_hangs_on_the_offset_and_not_what_it_is_of() {
    let mut edits = rectangle(0.0, 0.0, 20.0, 8.0);
    edits.extend(line_edits(edits.len(), 10.0, -5.0, 10.0, 30.0));
    let (s, made) = build(&edits);
    let sides: Vec<&Name> = (4..8).map(|i| &made[i][0]).collect();
    let (s, names) = with_offset(&s, -2.0, &sides).expect("inward");
    let trim = SketchEdit::Trim {
        entity: named(&names[3]),
        pick: Vec3::new(15.0, 6.0, 0.0),
    };
    let (trimmed, pieces) = s.edit(&[trim]).expect("the right half goes");
    let (further, _) = trimmed.edit(&[at_distance(&names[0], -3.0)]).expect("further in");
    // Nothing holds the rectangle but its directions, and it does not give way to the line taken over.
    for (corner, at) in (0..4).zip([(0.0, 0.0), (20.0, 0.0), (20.0, 8.0), (0.0, 8.0)]) {
        let at = Vec3::new(at.0, at.1, 0.0);
        assert!(
            position(&further, &made[corner][0]).coincides(at, SOLVED),
            "corner {corner}"
        );
    }
    let own = entity_id(&further, &pieces[0][0]);
    assert_ends(&further, own, [(10.0, 5.0), (3.0, 5.0)], "the line taken over");
}

#[test]
fn another_distance_moves_what_an_offset_is_of_where_the_offset_is_held() {
    let (s, made) = build(&circle_edits(0, 0.0, 0.0, 10.0));
    let (s, names) = with_offset(&s, 2.0, &[&made[1][0]]).expect("offset");
    let radius = |s: &Sketch, name: &Name| match &s.entity(entity_id(s, name)).geometry {
        EntityGeometry::Circle(circle) => circle.radius,
        other => panic!("a circle and not {other:?}"),
    };
    let was = radius(&s, &names[1]);
    let (held, _) = s
        .edit(&[dimension(V::Radius {
            circle: named(&names[1]),
            value: was,
        })])
        .expect("the offset is dimensioned");
    let (further, _) = held
        .edit(&[at_distance(&names[0], 3.0)])
        .expect("the circle goes along");
    assert!((radius(&further, &names[1]) - was).abs() <= SOLVED);
    let gap = (radius(&further, &made[1][0]) - was).abs();
    assert!((gap - 3.0).abs() <= SOLVED, "{gap}");
}

#[test]
fn an_offset_with_a_line_taken_over_has_no_freedom_of_its_own() {
    let (s, _, names) = inset();
    let free = |s: &Sketch| s.analysis().degrees_of_freedom;
    let trim = SketchEdit::Trim {
        entity: named(&names[3]),
        pick: Vec3::new(15.0, 6.0, 0.0),
    };
    let (trimmed, _) = s.edit(&[trim]).expect("trimmed");
    // The cut end lies on the line across, and the corner that was cut off on the line still.
    assert_eq!(free(&trimmed), free(&s));
    assert_rows_match_quotients(&trimmed);
}

#[test]
fn a_line_of_the_offset_is_extended_alone_and_a_corner_of_it_rounded() {
    let (s, _, names) = inset();
    let mut edits = line_edits(0, 40.0, -5.0, 40.0, 30.0);
    let bottom = &names[1];
    let corner = s.entity(entity_id(&s, bottom)).geometry.ends().expect("open").1;
    edits.push(SketchEdit::Extend {
        entity: named(bottom),
        end: named(&s.point(corner).name),
        target: created(2, 0),
    });
    let (longer, _) = s.edit(&edits).expect("extended");
    let own = longer
        .entities()
        .find(|(id, e)| !e.is_taken() && ends_at(&longer, *id, Vec3::new(2.0, 2.0, 0.0)))
        .expect("the extended line")
        .0;
    assert_ends(&longer, own, [(2.0, 2.0), (40.0, 2.0)], "extended");
    let (further, _) = longer.edit(&[at_distance(&names[0], -3.0)]).expect("further in");
    let images = yielded(&further, &names[0]);
    assert_eq!(images.len(), 3);
    assert_ends(&further, images[0], [(17.0, 3.0), (17.0, 5.0)], "the neighbour");
    assert!(ends(&further, own)[0].dist(Vec3::new(3.0, 3.0, 0.0)) <= SOLVED);

    let fillet = SketchEdit::Fillet {
        corner: named(&s.point(corner).name),
        radius: 1.0,
    };
    let (rounded, _) = s.edit(&[fillet]).expect("rounded");
    assert_eq!(
        yielded(&rounded, &names[0]).len(),
        2,
        "both lines at the corner are the user's"
    );
    let (rounded, _) = rounded.edit(&[at_distance(&names[0], -2.5)]).expect("further in");
    let images = yielded(&rounded, &names[0]);
    assert_ends(&rounded, images[0], [(17.5, 5.5), (2.5, 5.5)], "the top");
    assert_ends(&rounded, images[1], [(2.5, 5.5), (2.5, 2.5)], "the left");
}

fn ends_at(s: &Sketch, id: EntityId, at: Vec3) -> bool {
    s.entity(id).geometry.ends().is_some() && ends(s, id).iter().any(|p| p.dist(at) <= SOLVED)
}

#[test]
fn a_reshaped_parallel_of_a_spline_goes_along_at_its_corner_and_the_line_beside_it_follows() {
    // A line on from the end of the arch, down and out; the offset outside has an arc about the corner, inside a
    // crossing.
    let (s, spline) = arch();
    let EntityGeometry::ControlPointSpline(c) = &s.entity(entity_id(&s, &spline)).geometry else {
        panic!("a spline by control points")
    };
    let names: Vec<Name> = c.points.iter().map(|&p| s.point(p).name.clone()).collect();
    let line = LineEntity {
        start: named(&names[3]),
        end: created(0, 0),
    };
    let (s, made) = s
        .edit(&[add_point(130.0, 10.0), add(EntityGeometry::Line(line))])
        .expect("a line");
    let line = made[1][0].clone();
    let (s, offset) = with_offset(&s, 5.0, &[&spline, &line]).expect("to the left of both");
    assert_eq!(yielded(&s, &offset[0]).len(), 2, "one crossing");
    let insert = SketchEdit::InsertSplinePoint {
        entity: named(&offset[1]),
        near: Vec3::new(0.0, 50.0, 0.0),
    };
    let (shaped, _) = s.edit(&[insert]).expect("the parallel is a spline now");
    let own = shaped
        .entities()
        .filter(|(id, e)| *id != entity_id(&shaped, &spline) && !e.is_taken())
        .find(|(_, e)| matches!(e.geometry, EntityGeometry::ControlPointSpline(_)))
        .expect("a spline of the user")
        .0;
    let check = |s: &Sketch, d: f64, case: &str| {
        let images = yielded(s, &offset[0]);
        assert_eq!(images.len(), 1, "{case}: nothing comes back");
        let (from, along) = (ends(s, entity_id(s, &line)), ends(s, images[0]));
        let way = from[1] - from[0];
        let normal = Vec3::new(-way.y, way.x, 0.0) * (1.0 / way.length());
        for at in along {
            assert!(((at - from[0]).dot(normal) - d).abs() <= FITTED, "{case}: {at:?}");
        }
        // The corner lies at the distance from the spline too, and the reshaped curve ends there.
        let of = curve(s, entity_id(s, &spline));
        let (_, away) = of.curve.project(along[0], of.t0, of.t1);
        assert!(
            (away - d).abs() <= FITTED,
            "{case}: the corner is {away} from the spline"
        );
        assert!(ends(s, own)[1].dist(along[0]) <= SOLVED, "{case}");
    };
    check(&shaped, 5.0, "reshaped");
    let dragged = shaped.drag(&names[2], Vec3::new(50.0, 72.0, 0.0)).expect("free to go");
    check(&dragged, 5.0, "dragged");
    let (further, _) = dragged.edit(&[at_distance(&offset[0], 8.0)]).expect("further");
    check(&further, 8.0, "further");
    let gone = further.remove_entity(&spline).expect("the spline goes");
    assert!(gone.try_entity(own).is_some(), "what was taken over stays");
    let (_, offset) = gone.derivations().next().expect("the line has its offset still");
    assert!(offset.released.is_empty());
}

#[test]
fn a_reshaped_offset_is_offset_on_and_the_first_one_goes_with_its_only_curve() {
    let (s, spline) = arch();
    let (s, first) = with_offset(&s, 5.0, &[&spline]).expect("offset");
    let (s, second) = with_offset(&s, 3.0, &[&first[1]]).expect("offset of the offset");
    let convert = SketchEdit::ConvertSpline {
        entity: named(&first[1]),
    };
    let own = entity_id(&s, &first[1]);
    let (s, _) = s.edit(&[convert]).expect("a spline of the user");
    assert!(!is_there(&s, &first[0]) && is_there(&s, &second[0]));
    assert_parallel(&s, own, yielded(&s, &second[0])[0], 3.0, "the second offset");
    let EntityGeometry::ControlPointSpline(c) = &s.entity(own).geometry else {
        panic!("a spline by control points")
    };
    let point = c.points[c.points.len() / 2];
    let (name, to) = (
        s.point(point).name.clone(),
        s.point(point).position + Vec3::new(0.0, 0.5, 0.0),
    );
    let s = s.drag(&name, to).expect("it can be shaped");
    assert!(s.point(point).position.coincides(to, 1e-3));
    assert_parallel(&s, own, yielded(&s, &second[0])[0], 3.0, "the second offset, reshaped");
}

#[test]
fn the_offset_of_a_line_and_its_instance_follows_the_pieces_of_both() {
    let (s, made) = build(&line_edits(0, 0.0, 0.0, 20.0, 0.0));
    let line = made[2][0].clone();
    let end = made[1][0].clone();
    let s = edited(&s, add_pattern(&s, &[entity_id(&s, &line)], row(20.0, 2)));
    let image = s
        .entities()
        .find(|(_, e)| e.instance.is_some() && matches!(e.geometry, EntityGeometry::Line(_)))
        .expect("the image")
        .1
        .name
        .clone();
    let (s, names) = with_offset(&s, 3.0, &[&line, &image]).expect("offset");
    let (s, _) = s
        .split(&line, SplitPlace::Nearest(Vec3::new(8.0, 0.0, 0.0)))
        .expect("the seed is split, and its image with it");
    assert_eq!(yielded(&s, &names[0]).len(), 4);
    let dragged = s.drag(&end, Vec3::new(20.0, 4.0, 0.0)).expect("free to go");
    assert_eq!(yielded(&dragged, &names[0]).len(), 4);
}
