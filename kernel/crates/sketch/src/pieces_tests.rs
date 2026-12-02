//! Tests of the pieces of curves and their names.

use std::f64::consts::TAU;

use pm_naming::{Name, Relation};
use pm_numerics::Vec3;

use crate::entity::{EntityGeometry, PointEntity};
use crate::id::{EntityId, SketchPointId};
use crate::pieces::SketchPiece;
use crate::sketch::Sketch;
use crate::test_support::{build, circle, empty, entity, line, line_edits, point, text_edits};

/// The pieces of `entity` in `s`, along it.
fn pieces_of(s: &Sketch, entity: EntityId) -> Vec<SketchPiece> {
    s.pieces()
        .expect("pieces")
        .into_iter()
        .filter(|p| p.entity == entity)
        .collect()
}

/// The ranges of pieces, rounded to micrometres for comparison.
fn ranges(pieces: &[SketchPiece]) -> Vec<(f64, f64)> {
    let round = |t: f64| (t * 1e6).round() / 1e6;
    pieces.iter().map(|p| (round(p.t0), round(p.t1))).collect()
}

/// A point entity at (x, y), without solving.
fn point_entity(s: &mut Sketch, x: f64, y: f64) -> (EntityId, SketchPointId) {
    let p = point(s, x, y);
    (entity(s, EntityGeometry::Point(PointEntity { point: p })), p)
}

/// A construction line from (x0, y0) to (x1, y1), without solving.
fn construction_line(s: &mut Sketch, x0: f64, y0: f64, x1: f64, y1: f64) -> EntityId {
    let (a, b) = (point(s, x0, y0), point(s, x1, y1));
    let geometry = EntityGeometry::Line(crate::entity::LineEntity { start: a, end: b });
    let name = s.new_entity_name(geometry.token());
    s.insert_entity(name, geometry, true)
}

/// Line 1 from (0, 0) to (10, 0) and Line 2 from (4, -3) to (4, 3), crossing at (4, 0).
fn crossing() -> (Sketch, EntityId, EntityId) {
    let mut s = empty();
    let (a, b) = (point(&mut s, 0.0, 0.0), point(&mut s, 10.0, 0.0));
    let first = line(&mut s, a, b);
    let (c, d) = (point(&mut s, 4.0, -3.0), point(&mut s, 4.0, 3.0));
    let second = line(&mut s, c, d);
    (s, first, second)
}

#[test]
fn two_crossing_lines_cut_each_other_into_two_pieces_named_by_their_ends() {
    let (s, first, second) = crossing();
    let pieces = pieces_of(&s, first);
    assert_eq!(ranges(&pieces), vec![(0.0, 4.0), (4.0, 10.0)]);
    assert_eq!(
        pieces[0].name.to_text(),
        "Sketch 1 / Line 1 ‹Sketch 1: Piece, Around(Sketch 1 / Line 2, Sketch 1 / SketchPoint 1)›"
    );
    assert_eq!(
        pieces[1].name.to_text(),
        "Sketch 1 / Line 1 ‹Sketch 1: Piece, Around(Sketch 1 / Line 2, Sketch 1 / SketchPoint 2)›"
    );
    assert_eq!(ranges(&pieces_of(&s, second)), vec![(0.0, 3.0), (3.0, 6.0)]);
    assert!(pieces[0].middle().coincides(Vec3::new(2.0, 0.0, 0.0), 1e-12));
    let bounds = pieces[1].bounding_box();
    assert!(bounds.min.coincides(Vec3::new(4.0, 0.0, 0.0), 1e-12));
    assert!(bounds.max.coincides(Vec3::new(10.0, 0.0, 0.0), 1e-12));
}

#[test]
fn only_a_name_of_the_form_of_a_piece_of_the_sketch_may_name_a_piece() {
    let (mut s, first, _) = crossing();
    let sketch = s.name().clone();
    let piece = pieces_of(&s, first)[0].name.clone();
    assert!(SketchPiece::may_name(&piece, &sketch));
    // The entity, a piece of it after a split (stored numbers) and a piece in another sketch do not.
    let entity = s.entity(first).name.clone();
    assert!(!SketchPiece::may_name(&entity, &sketch));
    assert!(!SketchPiece::may_name(&s.piece_name(&entity), &sketch));
    assert!(!SketchPiece::may_name(
        &piece,
        &Name::numbered(None, pm_naming::Token::Sketch, 2)
    ));
    // Nor a region, whose link is a twin.
    let mut square = empty();
    let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(x, y)| point(&mut square, x, y));
    for i in 0..corners.len() {
        line(&mut square, corners[i], corners[(i + 1) % corners.len()]);
    }
    let region = square.regions().expect("regions")[0].name.clone();
    assert!(!SketchPiece::may_name(&region, &sketch));
}

#[test]
fn a_curve_without_a_cut_has_no_pieces_and_a_line_ending_on_another_cuts_only_that_one() {
    let mut s = empty();
    let (a, b, c) = (
        point(&mut s, 0.0, 0.0),
        point(&mut s, 10.0, 0.0),
        point(&mut s, 4.0, 5.0),
    );
    let base = line(&mut s, a, b);
    let foot = point(&mut s, 4.0, 0.0);
    let stem = line(&mut s, c, foot);
    let alone = {
        let (p, q) = (point(&mut s, 0.0, 20.0), point(&mut s, 10.0, 20.0));
        line(&mut s, p, q)
    };
    assert_eq!(ranges(&pieces_of(&s, base)), vec![(0.0, 4.0), (4.0, 10.0)]);
    assert!(
        pieces_of(&s, stem).is_empty(),
        "the stem ends on the base: no cut inside its range"
    );
    assert!(pieces_of(&s, alone).is_empty());
    // The base is cut where the stem ends, and the stem is what bounds both pieces there.
    let stem_name = s.entity(stem).name.clone();
    for piece in pieces_of(&s, base) {
        assert!(
            piece.name.to_text().contains(&stem_name.to_text()),
            "{}",
            piece.name.to_text()
        );
    }
}

#[test]
fn a_point_entity_on_a_curve_cuts_it_and_one_beside_it_does_not() {
    let mut s = empty();
    let (a, b) = (point(&mut s, 0.0, 0.0), point(&mut s, 10.0, 0.0));
    let base = line(&mut s, a, b);
    let (on, _) = point_entity(&mut s, 3.0, 0.0);
    point_entity(&mut s, 6.0, 1.0);
    let pieces = pieces_of(&s, base);
    assert_eq!(ranges(&pieces), vec![(0.0, 3.0), (3.0, 10.0)]);
    let on = s.entity(on).name.to_text();
    assert!(pieces.iter().all(|p| p.name.to_text().contains(&on)));
}

#[test]
fn two_overlapping_lines_are_cut_at_both_ends_of_the_shared_stretch_which_is_a_piece_of_each() {
    let mut s = empty();
    let (a, b) = (point(&mut s, 0.0, 0.0), point(&mut s, 10.0, 0.0));
    let first = line(&mut s, a, b);
    let (c, d) = (point(&mut s, 5.0, 0.0), point(&mut s, 15.0, 0.0));
    let second = line(&mut s, c, d);
    assert_eq!(ranges(&pieces_of(&s, first)), vec![(0.0, 5.0), (5.0, 10.0)]);
    assert_eq!(ranges(&pieces_of(&s, second)), vec![(0.0, 5.0), (5.0, 10.0)]);
}

#[test]
fn a_closed_curve_cut_at_k_places_has_k_pieces_and_at_one_place_one_round_piece() {
    // Cut by a line through its centre at two places: two halves.
    let mut s = empty();
    let centre = point(&mut s, 0.0, 0.0);
    let round = circle(&mut s, centre, 2.0);
    let (a, b) = (point(&mut s, -5.0, 0.0), point(&mut s, 5.0, 0.0));
    let across = line(&mut s, a, b);
    let halves = pieces_of(&s, round);
    assert_eq!(halves.len(), 2);
    assert_eq!(pieces_of(&s, across).len(), 3);
    // Both halves are bounded by the line at both ends: equal evidence, ranked by their boxes.
    let texts: Vec<String> = halves.iter().map(|p| p.name.to_text()).collect();
    assert!(texts[0].contains("Rank") && texts[1].contains("Rank"), "{texts:?}");
    assert_ne!(halves[0].name, halves[1].name);
    let length: f64 = halves.iter().map(|p| p.t1 - p.t0).sum();
    assert!((length - TAU).abs() < 1e-9, "the halves cover the circle once");

    // Cut at one place, by a point entity on it: one piece from the cut around to it, the whole circle.
    let mut s = empty();
    let centre = point(&mut s, 0.0, 0.0);
    let round = circle(&mut s, centre, 2.0);
    point_entity(&mut s, 0.0, 2.0);
    let pieces = pieces_of(&s, round);
    assert_eq!(pieces.len(), 1);
    assert!((pieces[0].t1 - pieces[0].t0 - TAU).abs() < 1e-9);
    assert!(pieces[0].middle().coincides(Vec3::new(0.0, -2.0, 0.0), 1e-9));
}

#[test]
fn construction_curves_and_texts_neither_cut_nor_are_cut() {
    let mut s = empty();
    let (a, b) = (point(&mut s, 0.0, 0.0), point(&mut s, 10.0, 0.0));
    let base = line(&mut s, a, b);
    let helper = construction_line(&mut s, 4.0, -3.0, 4.0, 3.0);
    assert!(s.pieces().expect("pieces").is_empty());
    assert!(pieces_of(&s, helper).is_empty());
    assert!(pieces_of(&s, base).is_empty());
    assert!(s.is_cut_into_pieces(base));
    assert!(!s.is_cut_into_pieces(helper));
    let (marker, _) = point_entity(&mut s, 20.0, 20.0);
    assert!(!s.is_cut_into_pieces(marker), "a point entity cuts, it is not cut");

    // A line through the strokes of a text: neither is cut.
    let mut edits = text_edits(0, (0.0, 0.0), 7.2, "A");
    edits.extend(line_edits(3, -1.0, 2.0, 20.0, 2.0));
    let (s, c) = build(&edits);
    assert!(s.pieces().expect("pieces").is_empty());
    let text = crate::test_support::entity_id(&s, &c[2][0]);
    assert!(!s.is_cut_into_pieces(text));
}

#[test]
fn the_names_of_pieces_stay_when_the_cut_moves_and_a_reference_to_the_entity_contains_them() {
    let (s, first, _) = crossing();
    let before: Vec<Name> = pieces_of(&s, first).into_iter().map(|p| p.name).collect();
    // Line 2 moved along Line 1: the pieces change their ranges, not their names.
    let mut moved = empty();
    let (a, b) = (point(&mut moved, 0.0, 0.0), point(&mut moved, 10.0, 0.0));
    let first = line(&mut moved, a, b);
    let (c, d) = (point(&mut moved, 7.0, -3.0), point(&mut moved, 7.0, 3.0));
    line(&mut moved, c, d);
    let after = pieces_of(&moved, first);
    assert_eq!(ranges(&after), vec![(0.0, 7.0), (7.0, 10.0)]);
    assert_eq!(after.iter().map(|p| p.name.clone()).collect::<Vec<_>>(), before);
    // The entity relates to every piece as its whole, and every piece to the entity as a piece of it.
    let entity = moved.entity(first).name.clone();
    for piece in &after {
        assert_eq!(entity.relate(&piece.name, &moved_locator()).relation, Relation::Inside);
        assert_eq!(
            piece.name.relate(&entity, &moved_locator()).relation,
            Relation::Contains
        );
    }
}

/// A locator that knows no boxes: the relations of the test need none.
fn moved_locator() -> impl pm_naming::Locator {
    struct Nowhere;
    impl pm_naming::Locator for Nowhere {
        fn bounding_box(&self, _: &Name, _: &Name) -> Option<pm_numerics::Box3> {
            None
        }
    }
    Nowhere
}

/// A point at `at` of the spatial sketch `s`, without solving.
fn point_at(s: &mut Sketch, at: Vec3) -> SketchPointId {
    s.insert_point(at).0
}

/// A line of the spatial sketch `s` from `a` to `b`, without solving.
fn line_at(s: &mut Sketch, a: Vec3, b: Vec3) -> EntityId {
    let (a, b) = (point_at(s, a), point_at(s, b));
    line(s, a, b)
}

#[test]
fn a_spatial_sketch_cuts_its_curves_where_they_meet_in_space() {
    // Along the line from (0, 0, 0) to (10, 0, 0): a line ends on it at x = 4, one crosses it at x = 6, and one passes
    // 1 above it at x = 8, crossing it only seen from above. The line is cut at 4 and 6, into three pieces.
    let mut s = Sketch::new_spatial(crate::test_support::sketch_name(), crate::test_support::ground());
    let along = line_at(&mut s, Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0));
    line_at(&mut s, Vec3::new(4.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 5.0));
    line_at(&mut s, Vec3::new(6.0, -3.0, 2.0), Vec3::new(6.0, 3.0, -2.0));
    line_at(&mut s, Vec3::new(8.0, -3.0, 1.0), Vec3::new(8.0, 3.0, 1.0));
    assert_eq!(ranges(&pieces_of(&s, along)), vec![(0.0, 4.0), (4.0, 6.0), (6.0, 10.0)]);
}

#[test]
fn the_end_of_a_spline_on_a_line_in_space_cuts_the_line() {
    // A control point spline in space whose first point lies at the middle of a line from (0, 0, 0) to (10, 0, 5): the
    // line is cut there into two halves; the spline, which the line meets only at its end, stays whole.
    let mut s = Sketch::new_spatial(crate::test_support::sketch_name(), crate::test_support::ground());
    let half = Vec3::new(10.0, 0.0, 5.0).length() / 2.0;
    let along = line_at(&mut s, Vec3::ZERO, Vec3::new(10.0, 0.0, 5.0));
    let points = [
        Vec3::new(5.0, 0.0, 2.5),
        Vec3::new(5.0, 4.0, 6.0),
        Vec3::new(2.0, 8.0, 7.0),
        Vec3::new(0.0, 12.0, 3.0),
    ]
    .map(|at| point_at(&mut s, at));
    let spline = entity(
        &mut s,
        EntityGeometry::ControlPointSpline(crate::entity::ControlPointSplineEntity {
            points: points.to_vec(),
            degree: 3,
            closed: false,
            knots: None,
        }),
    );
    let cut = pieces_of(&s, along);
    assert_eq!(cut.len(), 2, "{cut:?}");
    assert!((cut[0].t1 - half).abs() < 1e-9, "{cut:?}");
    assert!(pieces_of(&s, spline).is_empty());
}
