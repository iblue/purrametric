//! Tests of splines through fit points: their curves, the regions they bound, and the edits they refuse.

use pm_geometry::{CubicEnds, Curve, CurveEval};
use pm_naming::RegionSide;
use pm_numerics::{LINEAR_RESOLUTION, Vec3};

use crate::constraint::{GeometricConstraint, ValueConstraint};
use crate::edit::{SketchEdit, SplitPlace};
use crate::entity::{EntityGeometry, InterpolatingSplineEntity};
use crate::error::SketchError;
use crate::test_support::{
    SOLVED, build, condition, created, dimension, empty, entity_id, line_edits, named, position, spline_edits,
};

/// The natural ends of an open spline.
const NATURAL: CubicEnds<Vec3> = CubicEnds::Open([None, None]);

#[test]
fn the_curve_of_a_spline_runs_through_its_fit_points_with_its_given_derivative() {
    let start = Vec3::new(0.0, 12.0, 0.0);
    let edits = spline_edits(
        0,
        &[(0.0, 0.0), (4.0, 3.0), (9.0, 1.0), (12.0, 5.0)],
        CubicEnds::Open([Some(start), None]),
    );
    let (s, created) = build(&edits);
    let id = entity_id(&s, &created[4][0]);
    let curve = s.entity_curve(id).expect("valid").expect("a curve");
    assert!(matches!(curve.curve, Curve::Nurbs(_)));
    assert_eq!((curve.t0, curve.t1, curve.closed), (0.0, 1.0, false));
    assert_eq!(curve.start, Some(s.entity(id).geometry.ends().expect("open").0));
    for (k, p) in [(0.0, 0.0), (4.0, 3.0), (9.0, 1.0), (12.0, 5.0)].iter().enumerate() {
        let at = position(&s, &created[k][0]);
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
        geometry: EntityGeometry::Line(crate::entity::LineEntity {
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
    let area = r.loops[0].signed_area();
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
    let whole = regions[0].loops[0].signed_area();
    assert!(whole > 0.0);
    let mut edits = spline_edits(0, &points, CubicEnds::Closed);
    edits.extend(line_edits(6, -5.0, 2.0, 12.0, 2.0));
    let (s, _) = build(&edits);
    let regions = s.regions().expect("regions");
    assert_eq!(regions.len(), 2);
    let sum: f64 = regions.iter().map(|r| r.loops[0].signed_area()).sum();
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
    assert!(lp.signed_area() > 10.0, "{}", lp.signed_area());
    // A line from the end of the spline back to its start closes the tails: a second region beside the loop.
    let mut edits = spline_edits(0, &points, NATURAL);
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(crate::entity::LineEntity {
            start: created(4, 0),
            end: created(0, 0),
        }),
        construction: false,
    });
    let (s, _) = build(&edits);
    assert_eq!(s.regions().expect("regions").len(), 2);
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
fn a_spline_takes_no_point_and_is_not_split_trimmed_or_offset() {
    let mut edits = spline_edits(0, &[(0.0, 0.0), (5.0, 3.0), (10.0, 0.0)], NATURAL);
    edits.extend(line_edits(4, 5.0, -2.0, 5.0, 6.0));
    let (s, c) = build(&edits);
    let spline = c[3][0].clone();
    let on = s.edit(&[condition(GeometricConstraint::PointOnCurve {
        point: named(&c[4][0]),
        curve: named(&spline),
    })]);
    assert_eq!(on.err(), Some(SketchError::WrongEntityKind(spline.clone())));
    assert_eq!(
        s.trim(&spline, Vec3::new(1.0, 1.0, 0.0)).err(),
        Some(SketchError::WrongEntityKind(spline.clone()))
    );
    assert_eq!(
        s.split(&spline, SplitPlace::At(c[1][0].clone())).err(),
        Some(SketchError::WrongEntityKind(spline.clone()))
    );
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
