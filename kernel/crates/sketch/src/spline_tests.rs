//! Tests of splines through fit points: their curves, the regions they bound, and the edits they refuse.

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CubicEnds, Curve, CurveEval};
use pm_naming::{Name, RegionSide};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};

use crate::constraint::{GeometricConstraint, ValueConstraint};
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{EntityGeometry, InterpolatingSplineEntity, LineEntity};
use crate::error::SketchError;
use crate::sketch::Sketch;
use crate::test_support::{
    SOLVED, build, condition, created, dimension, empty, entity_id, line_edits, named, position, spline_edits,
};

/// How far a piece may lie from the curve it was cut from, in mm: far below the linear resolution, as its nodes and its
/// derivatives are those of the curve up to rounding.
const EXACT: f64 = 1e-10;

/// The natural ends of an open spline.
const NATURAL: CubicEnds<SketchRef> = CubicEnds::Open([None, None]);

#[test]
fn the_curve_of_a_spline_runs_through_its_fit_points_with_the_derivative_its_handle_gives() {
    // The handle at (0, 4): the derivative at the start three times the leg from (0, 0) to it.
    let start = Vec3::new(0.0, 12.0, 0.0);
    let mut edits = vec![SketchEdit::AddPoint {
        position: Vec3::new(0.0, 4.0, 0.0),
    }];
    edits.extend(spline_edits(
        1,
        &[(0.0, 0.0), (4.0, 3.0), (9.0, 1.0), (12.0, 5.0)],
        CubicEnds::Open([Some(created(0, 0)), None]),
    ));
    let (s, created) = build(&edits);
    let id = entity_id(&s, &created[5][0]);
    let curve = s.entity_curve(id).expect("valid").expect("a curve");
    assert!(matches!(curve.curve, Curve::Nurbs(_)));
    assert_eq!((curve.t0, curve.t1, curve.closed), (0.0, 1.0, false));
    assert_eq!(curve.start, Some(s.entity(id).geometry.ends().expect("open").0));
    for (k, p) in [(0.0, 0.0), (4.0, 3.0), (9.0, 1.0), (12.0, 5.0)].iter().enumerate() {
        let at = position(&s, &created[k + 1][0]);
        assert!(at.dist(Vec3::new(p.0, p.1, 0.0)) < 1e-12);
    }
    assert!(curve.curve.eval(0.0).dist(Vec3::ZERO) < 1e-12);
    assert!(curve.curve.eval(1.0).dist(Vec3::new(12.0, 5.0, 0.0)) < 1e-12);
    assert!(curve.curve.derivative(0.0).dist(start) < 1e-9);
}

#[test]
fn a_spline_over_a_line_bounds_one_region() {
    // An arch from (0, 0) over (5, 4) to (10, 0), closed by the line back along the x axis.
    let mut edits = spline_edits(0, &[(0.0, 0.0), (5.0, 4.0), (10.0, 0.0)], NATURAL);
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(2, 0),
            end: created(0, 0),
        }),
        construction: false,
    });
    let (s, c) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 1);
    let r = &regions[0];
    // The arch runs clockwise over the region and the line back runs towards −x: the region lies to the right of both.
    let mut sides: Vec<(String, RegionSide)> = r.bounds.iter().map(|b| (b.entity.to_text(), b.side)).collect();
    sides.sort_by(|a, b| a.0.cmp(&b.0));
    let mut expected = vec![
        (c[3][0].to_text(), RegionSide::Right),
        (c[4][0].to_text(), RegionSide::Right),
    ];
    expected.sort_by(|a, b| a.0.cmp(&b.0));
    assert_eq!(sides, expected);
    assert_eq!(r.loops[0].segments.len(), 2);
    // The area of the arch: positive, and below that of the triangle of its points' box (40) but above the triangle
    // through them (20), as the curve bulges beyond its chords.
    let area = r.loops[0].signed_area().expect("converges");
    assert!(area > 20.0 && area < 40.0, "area {area}");
}

#[test]
fn a_closed_spline_bounds_its_inside_and_a_line_across_divides_it() {
    let points = [(0.0, 0.0), (6.0, -1.0), (8.0, 4.0), (3.0, 7.0), (-2.0, 4.0)];
    let (s, _) = build(&spline_edits(0, &points, CubicEnds::Closed));
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 1);
    assert_eq!(regions[0].loops[0].segments.len(), 1);
    assert!(regions[0].loops[0].corners.is_empty());
    let whole = regions[0].loops[0].signed_area().expect("converges");
    assert!(whole > 0.0);
    let mut edits = spline_edits(0, &points, CubicEnds::Closed);
    edits.extend(line_edits(6, -5.0, 2.0, 12.0, 2.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 2);
    let sum: f64 = regions
        .iter()
        .map(|r| r.loops[0].signed_area().expect("converges"))
        .sum();
    assert!(
        (sum - whole).abs() < 1e-6 * whole,
        "the halves {sum} make the whole {whole}"
    );
}

#[test]
fn two_splines_crossing_each_other_bound_the_lens_between_them() {
    let mut edits = spline_edits(0, &[(0.0, 0.0), (5.0, 3.0), (10.0, 0.0)], NATURAL);
    edits.extend(spline_edits(4, &[(0.0, 1.0), (5.0, -2.0), (10.0, 1.0)], NATURAL));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 1, "the lens between the two crossings");
    assert_eq!(regions[0].loops[0].segments.len(), 2);
}

#[test]
fn a_spline_that_crosses_itself_bounds_its_loop() {
    // Right, up, back to the left and down across its own first stretch: the loop between the crossing and its return
    // is a region of one edge from the crossing back to it; the tails before and after are bridges.
    let points = [(0.0, 0.0), (10.0, 2.0), (8.0, 8.0), (4.0, 6.0), (6.0, -3.0)];
    let (s, _) = build(&spline_edits(0, &points, NATURAL));
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 1, "the loop");
    let lp = &regions[0].loops[0];
    assert_eq!((lp.segments.len(), lp.corners.len()), (1, 1));
    assert!(
        lp.signed_area().expect("converges") > 10.0,
        "{}",
        lp.signed_area().expect("converges")
    );
    // A line from the end of the spline back to its start closes the tails: a second region beside the loop.
    let mut edits = spline_edits(0, &points, NATURAL);
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(4, 0),
            end: created(0, 0),
        }),
        construction: false,
    });
    let (s, _) = build(&edits);
    assert_eq!(s.regions().expect("regions").len(), 2);
}

#[test]
fn each_loop_of_a_closed_spline_that_crosses_itself_is_a_profile_with_the_crossing_as_its_corner() {
    let points = [(-10.0, -5.0), (10.0, 5.0), (10.0, -5.0), (-10.0, 5.0)];
    let (s, _) = build(&spline_edits(0, &points, CubicEnds::Closed));
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 2);
    for region in &regions {
        let profiles = s.profiles(std::slice::from_ref(&region.name)).expect("profiles");
        assert_eq!((profiles.len(), profiles[0].loops.len()), (1, 1));
        let lane = &profiles[0].loops[0];
        assert_eq!((lane.segments.len(), lane.corners.len()), (1, 1));
        assert_eq!(lane.corners, region.loops[0].corners);
    }
}

#[test]
fn a_spline_follows_a_fit_point_that_a_dimension_moves() {
    // A line from the last fit point; a horizontal distance of 20 from the first moves the shared point.
    let mut edits = spline_edits(0, &[(0.0, 0.0), (4.0, 3.0), (8.0, 0.0)], NATURAL);
    edits.extend(line_edits(4, 8.0, 0.0, 8.0, -5.0));
    let (s, c) = build(&edits);
    let line = entity_id(&s, &c[6][0]);
    let shared = s.entity(line).geometry.ends().expect("a line").0;
    let spline = entity_id(&s, &c[3][0]);
    // Share the end: merge the line's start into the spline's last point.
    let merged = s
        .edit(&[SketchEdit::MergePoints {
            keep: named(&c[2][0]),
            remove: named(&s.point(shared).name.clone()),
        }])
        .expect("merged")
        .0;
    let (moved, _) = merged
        .edit(&[
            condition(GeometricConstraint::Fix { point: named(&c[0][0]) }),
            dimension(ValueConstraint::HorizontalDistance {
                a: named(&c[0][0]),
                b: named(&c[2][0]),
                value: 20.0,
            }),
        ])
        .expect("solved");
    let curve = moved.entity_curve(spline).expect("valid").expect("a curve");
    let end = curve.curve.eval(curve.t1);
    assert!(
        (end.x - 20.0).abs() < SOLVED,
        "the spline ends at the moved point, {end:?}"
    );
}

#[test]
fn a_spline_with_a_point_twice_or_too_few_points_is_degenerate() {
    let mut edits = spline_edits(0, &[(0.0, 0.0), (4.0, 3.0)], NATURAL);
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: vec![created(0, 0), created(1, 0), created(0, 0)],
            ends: NATURAL,
            nodes: None,
        }),
        construction: false,
    });
    assert!(matches!(empty().edit(&edits), Err(SketchError::Degenerate(_))));
    let closed = spline_edits(0, &[(0.0, 0.0), (4.0, 3.0)], CubicEnds::Closed);
    assert!(matches!(empty().edit(&closed), Err(SketchError::Degenerate(_))));
}

#[test]
fn fit_points_within_the_linear_resolution_give_no_curve() {
    let close = LINEAR_RESOLUTION / 2.0;
    let (s, c) = build(&spline_edits(0, &[(0.0, 0.0), (close, 0.0), (5.0, 2.0)], NATURAL));
    let id = entity_id(&s, &c[3][0]);
    assert_eq!(s.entity_curve(id), Err(SketchError::Degenerate(c[3][0].clone())));
}

#[test]
fn a_spline_takes_no_point_on_it() {
    let (s, c) = build(&spline_edits(0, &[(0.0, 0.0), (5.0, 3.0), (10.0, 0.0)], NATURAL));
    let spline = c[3][0].clone();
    let on = s.edit(&[condition(GeometricConstraint::PointOnCurve {
        point: named(&c[0][0]),
        curve: named(&spline),
    })]);
    assert_eq!(on.err(), Some(SketchError::WrongEntityKind(spline)));
}

/// The spline the tests of pieces cut: open, with a handle at its start that gives the derivative (3, 20) there. Its
/// fit points are the edits 0 to 3, the handle 4, the spline 5.
fn bent() -> (Sketch, Vec<Vec<Name>>) {
    let points = [(0.0, 0.0), (4.0, 3.0), (9.0, 1.0), (12.0, 5.0)];
    let mut edits = spline_edits(0, &points, CubicEnds::Open([Some(created(4, 0)), None]));
    edits.insert(
        4,
        SketchEdit::AddPoint {
            position: Vec3::new(1.0, 20.0 / 3.0, 0.0),
        },
    );
    build(&edits)
}

/// The largest distance of the curve of `piece` across the curve `whole` of `of`: what a projection, exact to the linear
/// resolution along a curve, leaves along it does not count.
fn off(piece: &Sketch, name: &Name, of: &Sketch, whole: &Name) -> f64 {
    let curve = |s: &Sketch, name: &Name| s.entity_curve(entity_id(s, name)).expect("valid").expect("a curve");
    let (part, whole) = (curve(piece, name), curve(of, whole));
    (0..=200)
        .map(|i| {
            let p = part.curve.eval(part.t0 + (part.t1 - part.t0) * f64::from(i) / 200.0);
            let (t, _) = whole.curve.project(p, whole.t0, whole.t1);
            let along = whole.curve.derivative(t);
            (p - whole.curve.eval(t)).cross(along).length() / along.length()
        })
        .fold(0.0, f64::max)
}

/// A sketch with an entity trimmed at `pick`, and the names of the pieces that stay.
fn trimmed(s: &Sketch, entity: &Name, pick: Vec3) -> (Sketch, Vec<Name>) {
    let edit = SketchEdit::Trim {
        entity: named(entity),
        pick,
    };
    let (rest, created) = s.edit(&[edit]).expect("trims");
    // The pieces are the splines among what the trim made; the handles at its cuts come with legs, lines.
    let is_piece = |name: &&Name| {
        rest.entities()
            .any(|(_, e)| e.name == **name && matches!(e.geometry, EntityGeometry::InterpolatingSpline(_)))
    };
    let pieces = created[0].iter().filter(is_piece).cloned().collect();
    (rest, pieces)
}

/// The length of the curve of an entity, by a polygon fine enough to tell pieces apart.
fn length(s: &Sketch, name: &Name) -> f64 {
    let c = s.entity_curve(entity_id(s, name)).expect("valid").expect("a curve");
    let at = |i: u32| c.curve.eval(c.t0 + (c.t1 - c.t0) * f64::from(i) / 2000.0);
    (0..2000).map(|i| at(i).dist(at(i + 1))).sum()
}

#[test]
fn the_pieces_of_a_spline_are_the_spline_wherever_it_is_split() {
    let (s, c) = bent();
    let spline = &c[5][0];
    for pick in [(1.0, 2.5), (4.5, 3.5), (6.5, 2.0), (11.5, 4.0)] {
        let place = SplitPlace::Nearest(Vec3::new(pick.0, pick.1, 0.0));
        let (split, pieces) = s.split(spline, place).expect("splits");
        assert_eq!(pieces.len(), 2);
        assert!(split.object(spline).is_err());
        // The new point between the pieces and their handles there.
        assert_eq!(split.points().count(), s.points().count() + 3);
        for piece in &pieces {
            assert!(off(&split, piece, &s, spline) < EXACT, "{pick:?}");
        }
        let lengths: f64 = pieces.iter().map(|piece| length(&split, piece)).sum();
        assert!((lengths - length(&s, spline)).abs() < 1e-4);
        let (first, second) = (fit_points(&split, &pieces[0]), fit_points(&split, &pieces[1]));
        assert_eq!(first.last(), second.first(), "the pieces share the new point");
        // A piece of a piece is the spline as well.
        let place = SplitPlace::Nearest(Vec3::new(8.0, 1.2, 0.0));
        for piece in &pieces {
            if let Ok((again, parts)) = split.split(piece, place.clone()) {
                for part in &parts {
                    assert!(off(&again, part, &s, spline) < EXACT);
                }
            }
        }
    }
}

#[test]
fn a_spline_is_split_at_its_fit_point_without_a_new_one() {
    let (s, c) = bent();
    let near = Vec3::new(9.0 + 1e-9, 1.0, 0.0);
    for place in [SplitPlace::At(c[2][0].clone()), SplitPlace::Nearest(near)] {
        let (split, pieces) = s.split(&c[5][0], place).expect("splits");
        // No new point on the curve: only the handles of both pieces at the cut.
        assert_eq!(split.points().count(), s.points().count() + 2);
        assert_eq!(fit_points(&split, &pieces[0]), [0, 1, 2].map(|i| c[i][0].clone()));
        assert_eq!(fit_points(&split, &pieces[1]), [2, 3].map(|i| c[i][0].clone()));
        assert!(pieces.iter().all(|piece| off(&split, piece, &s, &c[5][0]) < EXACT));
    }
    for end in [0, 3] {
        assert_eq!(
            s.split(&c[5][0], SplitPlace::At(c[end][0].clone())).err(),
            Some(SketchError::Degenerate(c[5][0].clone()))
        );
    }
}

#[test]
fn pieces_stay_tangent_where_they_meet_when_their_point_moves() {
    let (s, c) = bent();
    let (split, pieces) = s
        .split(&c[5][0], SplitPlace::Nearest(Vec3::new(6.5, 2.0, 0.0)))
        .expect("splits");
    let joint = fit_points(&split, &pieces[0]).last().expect("an end").clone();
    let moved = split.drag(&joint, Vec3::new(7.0, 4.0, 0.0)).expect("moves");
    let curve = |name: &Name| {
        moved
            .entity_curve(entity_id(&moved, name))
            .expect("valid")
            .expect("a curve")
    };
    let (a, b) = (curve(&pieces[0]), curve(&pieces[1]));
    assert!(a.curve.eval(a.t1).dist(b.curve.eval(b.t0)) < EXACT);
    // The legs of the handles at the joint stay on one line, and the handles, which the drag holds where they are as
    // well, turn with it: the joint follows the drag of about 2 mm to within a thousandth of it.
    let target = Vec3::new(7.0, 4.0, 0.0);
    let start = s
        .entity_curve(entity_id(&s, &c[5][0]))
        .expect("valid")
        .expect("a curve");
    let moved_by = start.curve.project(target, start.t0, start.t1).1.max(1.0);
    assert!(a.curve.eval(a.t1).dist(target) < 1e-3 * moved_by);
    // Tangent as the legs at the joint lie on one line: to the accuracy of the solve at the lever of the shorter leg, a
    // third of the derivative.
    let (u, v) = (a.curve.derivative(a.t1), b.curve.derivative(b.t0));
    let shorter = u.length().min(v.length()) / 3.0;
    assert!(u.cross(v).length() < SOLVED / shorter * u.length() * v.length() && u.dot(v) > 0.0);
}

#[test]
fn a_spline_is_trimmed_at_the_line_from_its_fit_point() {
    // The half of a symmetric spline, e.g. to be revolved about its axis.
    let mut edits = spline_edits(0, &[(-30.0, 0.0), (0.0, 30.0), (30.0, 0.0)], NATURAL);
    edits.push(SketchEdit::AddPoint { position: Vec3::ZERO });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(4, 0),
            end: created(1, 0),
        }),
        construction: false,
    });
    let (s, c) = build(&edits);
    let (rest, pieces) = trimmed(&s, &c[3][0], Vec3::new(-25.0, 12.0, 0.0));
    let [piece] = &pieces[..] else {
        panic!("one piece, got {pieces:?}");
    };
    assert_eq!(fit_points(&rest, piece), [1, 2].map(|i| c[i][0].clone()));
    assert!(off(&rest, piece, &s, &c[3][0]) < EXACT);
    assert!(rest.object(&c[0][0]).is_err(), "the trimmed end goes");
}

#[test]
fn the_middle_of_a_spline_between_two_lines_is_trimmed() {
    let (s, c) = bent();
    let mut edits = line_edits(0, 2.0, -5.0, 2.0, 9.0);
    edits.extend(line_edits(3, 7.0, -5.0, 7.0, 9.0));
    let (s, _) = s.edit(&edits).expect("adds");
    let (rest, pieces) = trimmed(&s, &c[5][0], Vec3::new(4.0, 3.0, 0.0));
    assert_eq!(pieces.len(), 2);
    for piece in &pieces {
        assert!(off(&rest, piece, &s, &c[5][0]) < EXACT);
    }
    // The ends lie on the lines, which keep them there; the fit point of the deleted piece is gone.
    assert_eq!(rest.constraints().count(), s.constraints().count() + 2);
    assert!(rest.object(&c[1][0]).is_err());
}

#[test]
fn a_closed_spline_is_trimmed_also_across_its_start_and_is_not_split() {
    let points = [(10.0, 0.0), (0.0, 8.0), (-10.0, 0.0), (0.0, -6.0)];
    for (line, pick) in [
        // The piece that stays runs across the start of the spline, or not.
        ((3.0, -20.0, 3.0, 20.0), (-10.0, 0.0)),
        ((3.0, -20.0, 3.0, 20.0), (10.0, 0.0)),
        // A cut at the start itself.
        ((10.0, 0.0, -20.0, 0.5), (0.0, 8.0)),
    ] {
        let (s, c) = build(&spline_edits(0, &points, CubicEnds::Closed));
        let spline = &c[4][0];
        assert_eq!(
            s.split(spline, SplitPlace::At(c[1][0].clone())).err(),
            Some(SketchError::WrongEntityKind(spline.clone()))
        );
        let (s, _) = s.edit(&line_edits(0, line.0, line.1, line.2, line.3)).expect("adds");
        let (rest, pieces) = trimmed(&s, spline, Vec3::new(pick.0, pick.1, 0.0));
        let [piece] = &pieces[..] else {
            panic!("one piece, got {pieces:?}");
        };
        assert!(off(&rest, piece, &s, spline) < EXACT, "{line:?} {pick:?}");
        assert!(length(&rest, piece) < length(&s, spline) - 1.0);
        let id = entity_id(&rest, piece);
        let curve = rest.entity_curve(id).expect("valid").expect("a curve");
        let (_, distance) = curve.curve.project(Vec3::new(pick.0, pick.1, 0.0), curve.t0, curve.t1);
        assert!(distance > 1.0, "the picked side is gone");
    }
}

#[test]
fn a_spline_that_crosses_itself_is_trimmed_at_its_crossing() {
    let points = [(-10.0, 0.0), (6.0, 6.0), (0.0, 12.0), (-6.0, 6.0), (10.0, 0.0)];
    let (s, c) = build(&spline_edits(0, &points, NATURAL));
    let spline = &c[5][0];
    // The loop goes: the two ends meet at the crossing, in one point.
    let (rest, pieces) = trimmed(&s, spline, Vec3::new(0.0, 12.0, 0.0));
    assert_eq!(pieces.len(), 2);
    let ends = (fit_points(&rest, &pieces[0]), fit_points(&rest, &pieces[1]));
    assert_eq!(ends.0.last(), ends.1.first());
    // The common point lies on the one branch, and within the resolution on the other.
    assert!(
        pieces
            .iter()
            .all(|piece| off(&rest, piece, &s, spline) < LINEAR_RESOLUTION)
    );
    // An end goes: the rest keeps the loop, and loses the other end next. The loop is left, with two ends.
    let (one, pieces) = trimmed(&s, spline, Vec3::new(-10.0, 0.0, 0.0));
    assert_eq!(pieces.len(), 1);
    let (two, loops) = trimmed(&one, &pieces[0], Vec3::new(10.0, 0.0, 0.0));
    assert_eq!(loops.len(), 1);
    assert!(off(&two, &loops[0], &s, spline) < LINEAR_RESOLUTION);
    let points = fit_points(&two, &loops[0]);
    let at = |name: &Name| two.point(two.point_id(name).expect("a point")).position;
    let (first, last) = (points.first().expect("a start"), points.last().expect("an end"));
    assert_ne!(first, last);
    assert!(at(first).dist(at(last)) < LINEAR_RESOLUTION);
}

/// The names of the fit points of a spline.
fn fit_points(s: &Sketch, spline: &Name) -> Vec<Name> {
    let EntityGeometry::InterpolatingSpline(geometry) = &s.entity(entity_id(s, spline)).geometry else {
        panic!("a spline");
    };
    geometry.points.iter().map(|&p| s.point(p).name.clone()).collect()
}

#[test]
fn a_spline_goes_on_through_its_other_points_when_one_is_deleted() {
    let points = [(0.0, 0.0), (4.0, 3.0), (9.0, 1.0), (12.0, 5.0)];
    let mut edits = spline_edits(0, &points, NATURAL);
    edits.push(dimension(ValueConstraint::PointPointDistance {
        a: created(0, 0),
        b: created(1, 0),
        value: 5.0,
    }));
    let (s, c) = build(&edits);
    let spline = c[4][0].clone();
    let remove = |at: usize| SketchEdit::RemovePoint {
        point: named(&c[at][0]),
    };
    for (taken, left) in [(0, [1, 2, 3]), (1, [0, 2, 3]), (3, [0, 1, 2])] {
        let (rest, _) = s.edit(&[remove(taken)]).expect("goes on");
        assert!(rest.object(&c[taken][0]).is_err());
        assert_eq!(fit_points(&rest, &spline), left.map(|at| c[at][0].clone()));
        // It is the spline through the other points alone.
        let (alone, d) = build(&spline_edits(0, &left.map(|at| points[at]), NATURAL));
        let curve = |s: &Sketch, name: &Name| s.entity_curve(entity_id(s, name)).expect("valid").expect("a curve");
        let (one, other) = (curve(&rest, &spline), curve(&alone, &d[3][0]));
        for t in [0.0, 0.3, 0.7, 1.0] {
            assert!(one.curve.eval(t).dist(other.curve.eval(t)) < SOLVED);
        }
        // The dimension goes with either of its points.
        assert_eq!(rest.constraints().count(), usize::from(taken == 3));
    }
    // Two in one batch leave the two it needs; with a third it goes.
    let (two, _) = s.edit(&[remove(0), remove(2)]).expect("goes on");
    assert_eq!(fit_points(&two, &spline), [1, 3].map(|at| c[at][0].clone()));
    let (none, _) = two.edit(&[remove(3)]).expect("goes");
    assert!(none.object(&spline).is_err());
    // The origin alone remains: the last point of the spline goes with it, as an end of a deleted line does.
    assert_eq!(none.points().count(), 1);
}

#[test]
fn a_point_of_a_spline_and_a_line_takes_the_line_and_not_the_spline() {
    let mut edits = spline_edits(0, &[(0.0, 0.0), (4.0, 3.0), (9.0, 1.0)], NATURAL);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(9.0, -5.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(2, 0),
            end: created(4, 0),
        }),
        construction: false,
    });
    let (s, c) = build(&edits);
    let (rest, _) = s
        .edit(&[SketchEdit::RemovePoint { point: named(&c[2][0]) }])
        .expect("removes");
    assert_eq!(fit_points(&rest, &c[3][0]), [0, 1].map(|at| c[at][0].clone()));
    assert!(rest.object(&c[5][0]).is_err());
}

#[test]
fn a_line_is_extended_to_a_spline_and_its_end_is_free_there() {
    let mut edits = spline_edits(0, &[(5.0, -3.0), (6.0, 0.0), (5.0, 3.0)], NATURAL);
    edits.extend(line_edits(4, 0.0, 0.0, 2.0, 0.0));
    let (s, c) = build(&edits);
    let (extended, created) = s
        .edit(&[SketchEdit::Extend {
            entity: named(&c[6][0]),
            end: named(&c[5][0]),
            target: named(&c[3][0]),
        }])
        .expect("extends");
    assert!(position(&extended, &c[5][0]).dist(Vec3::new(6.0, 0.0, 0.0)) < SOLVED);
    // No constraint holds a point on a spline, so none is created.
    assert!(created[0].is_empty());
    assert_eq!(extended.constraints().count(), s.constraints().count());
}

#[test]
fn only_a_spline_is_converted() {
    let mut edits = line_edits(0, 0.0, 0.0, 9.0, 0.0);
    edits.extend(crate::test_support::circle_edits(3, 20.0, 0.0, 4.0));
    let (s, c) = build(&edits);
    for name in [&c[2][0], &c[4][0]] {
        let refused = s.edit(&[SketchEdit::ConvertSpline { entity: named(name) }]);
        assert!(
            matches!(&refused, Err(SketchError::WrongEntityKind(of)) if of == name),
            "{refused:?}"
        );
    }
}

/// An open spline with natural ends through four points: its points are the edits 0 to 3, the spline 4.
fn natural() -> (Sketch, Vec<Vec<Name>>) {
    build(&spline_edits(
        0,
        &[(0.0, 0.0), (4.0, 3.0), (9.0, 1.0), (12.0, 5.0)],
        NATURAL,
    ))
}

/// `s` with the handle of the spline `spline` shown at its end point `end`; the names of the new point and leg.
fn shown(s: &Sketch, spline: &Name, end: &Name) -> (Sketch, Vec<Name>) {
    let (s, created) = s
        .edit(&[SketchEdit::ShowHandle {
            entity: named(spline),
            end: named(end),
        }])
        .expect("shows the handle");
    (s, created[0].clone())
}

/// The curve of the entity `name` of `s`.
fn curve_of(s: &Sketch, name: &Name) -> crate::EntityCurve {
    s.entity_curve(entity_id(s, name)).expect("valid").expect("a curve")
}

#[test]
fn a_handle_shown_at_an_end_keeps_the_spline_and_lies_a_third_of_the_derivative_inside() {
    let (s, c) = natural();
    let spline = &c[4][0];
    let before = curve_of(&s, spline);
    for (end, k) in [(&c[0][0], 0), (&c[3][0], 1)] {
        let (with, new) = shown(&s, spline, end);
        let [point, leg] = &new[..] else {
            panic!("a point and its leg, got {new:?}")
        };
        let after = curve_of(&with, spline);
        for i in 0..=20 {
            let t = f64::from(i) / 20.0;
            assert!(
                after.curve.eval(t).dist(before.curve.eval(t)) < SOLVED,
                "the same curve at {t}"
            );
        }
        let (at, end_at) = (position(&with, point), position(&with, end));
        let third = before.curve.derivative(if k == 0 { 0.0 } else { 1.0 }) * (1.0 / 3.0);
        let expected = if k == 0 { end_at + third } else { end_at - third };
        assert!(at.dist(expected) < SOLVED, "{at:?} against {expected:?}");
        let leg = with.entity(entity_id(&with, leg));
        assert!(leg.construction);
        let geometry = leg.geometry.map(|&p| with.point(p).name.clone());
        assert_eq!(
            geometry.ends(),
            Some((end.clone(), point.clone())),
            "from the end to the handle"
        );
        // Shown again, nothing changes.
        let (again, none) = shown(&with, spline, end);
        assert!(none.is_empty());
        assert_eq!(again.points().count(), with.points().count());
    }
    // Only at an end of an open spline.
    let inner = s.edit(&[SketchEdit::ShowHandle {
        entity: named(spline),
        end: named(&c[1][0]),
    }]);
    assert!(matches!(inner, Err(SketchError::NotOnEntity { .. })), "{inner:?}");
}

#[test]
fn a_handle_dragged_sets_the_derivative_and_its_leg_takes_ordinary_relations() {
    let (s, c) = natural();
    let (spline, start) = (&c[4][0], &c[0][0]);
    let (with, new) = shown(&s, spline, start);
    let (handle, leg) = (&new[0], &new[1]);
    // Dragged, the handle gives the derivative three times its leg.
    let target = Vec3::new(1.0, 4.0, 0.0);
    let dragged = with.drag(handle, target).expect("drags");
    let d = curve_of(&dragged, spline).curve.derivative(0.0);
    let leg_now = position(&dragged, handle) - position(&dragged, start);
    assert!(d.dist(leg_now * 3.0) < 1e-9, "{d:?} against {leg_now:?}");
    // Tangent to a line by Parallel on the leg: G1 at the start.
    let mut edits = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(-5.0, 2.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(-1.0, 6.0, 0.0),
        },
    ];
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(0, 0),
            end: created(1, 0),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddConstraint {
        constraint: crate::Constraint::Geometric(GeometricConstraint::Parallel {
            line_a: named(leg),
            line_b: created(2, 0),
        }),
    });
    let (tangent, names) = with.edit(&edits).expect("solves");
    let d = curve_of(&tangent, spline).curve.derivative(0.0);
    let line = curve_of(&tangent, &names[2][0]).curve.derivative(0.0);
    assert!(
        d.normalized().expect("regular").cross(line).length() < SOLVED,
        "along the line as solved, {line:?}: {d:?}"
    );
}

#[test]
fn a_handle_deleted_leaves_the_end_natural_and_goes_with_its_end_point_and_its_spline() {
    let (s, c) = natural();
    let (spline, start) = (&c[4][0], &c[0][0]);
    let before = curve_of(&s, spline);
    let (with, new) = shown(&s, spline, start);
    let (handle, leg) = (new[0].clone(), new[1].clone());
    // Without the handle: the spline as it was with its natural end, and the leg gone.
    let (without, _) = with
        .edit(&[SketchEdit::RemovePoint { point: named(&handle) }])
        .expect("deletes");
    assert!(without.object(&leg).is_err());
    let after = curve_of(&without, spline);
    assert!(after.curve.eval(0.3).dist(before.curve.eval(0.3)) < SOLVED);
    // Without its first point: the spline goes on from the second, and the handle of that end goes with its leg.
    let (shorter, _) = with
        .edit(&[SketchEdit::RemovePoint { point: named(start) }])
        .expect("deletes");
    assert!(shorter.object(spline).is_ok());
    assert!(shorter.object(&handle).is_err() && shorter.object(&leg).is_err());
    // Without the spline: its handle and leg go along.
    let (empty_again, _) = with
        .edit(&[SketchEdit::RemoveEntity { entity: named(spline) }])
        .expect("deletes");
    assert!(empty_again.object(&handle).is_err() && empty_again.object(&leg).is_err());
    // A handle that a constraint holds stays as a point, as a fit point does; its leg goes with the spline.
    let (fixed, _) = with
        .edit(&[condition(GeometricConstraint::Fix { point: named(&handle) })])
        .expect("fixes");
    let (left, _) = fixed
        .edit(&[SketchEdit::RemoveEntity { entity: named(spline) }])
        .expect("deletes");
    assert!(left.object(&handle).is_ok() && left.object(&leg).is_err());
}

#[test]
fn a_handle_is_shown_in_a_spatial_sketch_as_well() {
    let fit = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(5.0, 2.0, 4.0),
        Vec3::new(9.0, -1.0, 7.0),
    ];
    let mut edits: Vec<SketchEdit> = fit.iter().map(|&position| SketchEdit::AddPoint { position }).collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..fit.len()).map(|i| created(i, 0)).collect(),
            ends: NATURAL,
            nodes: None,
        }),
        construction: false,
    });
    let spatial = Sketch::new_spatial(crate::test_support::sketch_name(), crate::test_support::ground());
    let (s, c) = spatial.edit(&edits).expect("the batch applies and solves");
    let spline = &c[3][0];
    let before = curve_of(&s, spline);
    let (with, new) = shown(&s, spline, &c[2][0]);
    let third = before.curve.derivative(1.0) * (1.0 / 3.0);
    assert!(position(&with, &new[0]).dist(fit[2] - third) < SOLVED);
    assert!(curve_of(&with, spline).curve.eval(0.5).dist(before.curve.eval(0.5)) < SOLVED);
}

/// The distance of `p` across the curve `c`: what a projection, exact to the linear resolution along a curve, leaves
/// along it does not count.
fn across(c: &crate::EntityCurve, p: Vec3) -> f64 {
    let (t, _) = c.curve.project(p, c.t0, c.t1);
    let along = c.curve.derivative(t);
    (p - c.curve.eval(t)).cross(along).length() / along.length()
}

#[test]
fn a_fit_point_inserted_keeps_the_curve_and_gives_the_spline_its_nodes_as_its_own() {
    let fit = [(0.0, 0.0), (4.0, 3.0), (9.0, 1.0), (12.0, 5.0)];
    let mut edits = spline_edits(0, &fit, NATURAL);
    // The same spline with nodes of its own.
    if let SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(spline),
        ..
    } = &mut edits[4]
    {
        spline.nodes = Some(vec![0.0, 0.3, 0.75, 1.0]);
    }
    // Of its own or centripetal, and closed.
    let ends = [NATURAL, NATURAL, CubicEnds::Closed];
    let built = [
        edits,
        spline_edits(0, &fit, NATURAL),
        spline_edits(0, &fit, CubicEnds::Closed),
    ];
    for (edits, ends) in built.into_iter().zip(ends) {
        let (s, c) = build(&edits);
        let spline = c[4][0].clone();
        let before = curve_of(&s, &spline);
        let at = before.curve.eval(0.5);
        let (more, made) = s
            .edit(&[SketchEdit::InsertSplinePoint {
                entity: named(&spline),
                near: at + Vec3::new(0.0, 0.2, 0.0),
            }])
            .expect("inserts");
        let point = made[0][0].clone();
        // The new point lies on the curve, among the fit points in their order.
        assert!(across(&before, position(&more, &point)) < EXACT);
        let mut points = fit_points(&more, &spline);
        let place = points.iter().position(|p| *p == point).expect("a fit point");
        points.remove(place);
        assert_eq!(points, (0..4).map(|k| c[k][0].clone()).collect::<Vec<_>>());
        // The parameter stays: the same point at each.
        let after = curve_of(&more, &spline);
        let largest = (0..=100)
            .map(|i| f64::from(i) / 100.0)
            .map(|t| before.curve.eval(t).dist(after.curve.eval(t)))
            .fold(0.0, f64::max);
        assert!(largest < EXACT, "the curve stays: {largest}");
        let EntityGeometry::InterpolatingSpline(new) = &more.entity(entity_id(&more, &spline)).geometry else {
            panic!("a spline through points")
        };
        let nodes = 5 + usize::from(matches!(ends, CubicEnds::Closed));
        assert_eq!(new.nodes.as_ref().map(Vec::len), Some(nodes));
    }
    // At a fit point the point would be there twice.
    let (s, c) = build(&spline_edits(0, &fit, NATURAL));
    let at = position(&s, &c[1][0]);
    assert_eq!(
        s.edit(&[SketchEdit::InsertSplinePoint {
            entity: named(&c[4][0]),
            near: at
        }])
        .err(),
        Some(SketchError::Degenerate(c[4][0].clone()))
    );
}

#[test]
fn a_closed_spline_with_its_own_nodes_returns_at_1_and_keeps_them_without_a_point() {
    let closed = |points: Vec<u32>, nodes: Vec<f64>| InterpolatingSplineEntity {
        points,
        ends: CubicEnds::Closed,
        nodes: Some(nodes),
    };
    assert!(closed(vec![1, 2, 3], vec![0.0, 0.2, 0.6, 1.0]).has_valid_nodes());
    assert!(!closed(vec![1, 2, 3], vec![0.0, 0.2, 0.6]).has_valid_nodes());
    // Without its first point it starts at the second, and returns to it a period, 1, later: the intervals between
    // the others stay, scaled to the period.
    let spline = EntityGeometry::InterpolatingSpline(closed(vec![1, 2, 3, 4], vec![0.0, 0.2, 0.6, 0.7, 1.0]));
    let EntityGeometry::InterpolatingSpline(rest) = spline.without_point(&1).expect("three are enough") else {
        unreachable!("a spline goes on as one")
    };
    let nodes = rest.nodes.expect("its own");
    for (n, expected) in nodes.iter().zip([0.0, 0.4, 0.5, 1.0]) {
        assert!((n - expected).abs() < 1e-15, "{nodes:?}");
    }
}
