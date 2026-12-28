//! Tests of the extension of splines: the curve stays what it was up to its old end and goes on by its prolongation, and
//! what was said of the old end stays true.

use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CubicEnds, Curve, CurveEval};
use pm_naming::Name;
use pm_numerics::Vec3;

use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{ControlPointSplineEntity, EntityGeometry, InterpolatingSplineEntity, LineEntity};
use crate::error::SketchError;
use crate::pattern_tests::row;
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{
    SOLVED, build, circle_edits, condition, created, dimension, empty, entity_id, ground, line_edits, named, position,
    sketch_name, spline_edits,
};

/// How far an extended spline may lie from what it was, in mm: far below the linear resolution, as it is the same
/// polynomials up to the rounding of the points they are made from.
const EXACT: f64 = 1e-9;

/// The points of the open spline of the tests: a wave along x.
const WAVE: [(f64, f64); 4] = [(0.0, 0.0), (4.0, 3.0), (9.0, 1.0), (12.0, 5.0)];

/// How the spline of a test is made.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Made {
    /// Through the points of [`WAVE`], with natural ends.
    Natural,
    /// Through them, with a handle at both ends, where it is curved.
    WithHandles,
    /// By them as control points, of this degree.
    ByControlPoints(usize),
}

const EVERY: [Made; 5] = [
    Made::Natural,
    Made::WithHandles,
    Made::ByControlPoints(3),
    Made::ByControlPoints(2),
    Made::ByControlPoints(1),
];

/// A sketch with the spline `made` and the names of the spline and of its first and its last point.
fn sketch_with(made: Made) -> (Sketch, Name, [Name; 2]) {
    let (s, c) = match made {
        Made::Natural => build(&spline_edits(0, &WAVE, CubicEnds::Open([None, None]))),
        Made::WithHandles => {
            let mut edits: Vec<SketchEdit> = [(1.0, 2.0), (11.0, 4.0)]
                .map(|(x, y)| SketchEdit::AddPoint {
                    position: Vec3::new(x, y, 0.0),
                })
                .into();
            let ends = CubicEnds::Open([Some(created(0, 0)), Some(created(1, 0))]);
            edits.extend(spline_edits(2, &WAVE, ends));
            let (s, c) = build(&edits);
            (s, c[2..].to_vec())
        }
        Made::ByControlPoints(degree) => {
            // One span below the cubic, as a curve is C2.
            let points = if degree < 3 { &WAVE[..=degree] } else { &WAVE[..] };
            let mut edits: Vec<SketchEdit> = points
                .iter()
                .map(|&(x, y)| SketchEdit::AddPoint {
                    position: Vec3::new(x, y, 0.0),
                })
                .collect();
            edits.push(SketchEdit::AddEntity {
                geometry: EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                    points: (0..points.len()).map(|k| created(k, 0)).collect(),
                    degree,
                    closed: false,
                    knots: None,
                }),
                construction: false,
            });
            build(&edits)
        }
    };
    let last = c.len() - 1;
    (s, c[last][0].clone(), [c[0][0].clone(), c[last - 1][0].clone()])
}

/// The curve of the entity `name` of `s`.
fn curve_of(s: &Sketch, name: &Name) -> crate::EntityCurve {
    s.entity_curve(entity_id(s, name)).expect("valid").expect("a curve")
}

/// The names of the points of the entity `name` of `s`.
fn points_of(s: &Sketch, name: &Name) -> Vec<Name> {
    let points = s.entity(entity_id(s, name)).geometry.points();
    points.into_iter().map(|p| s.point(p).name.clone()).collect()
}

/// The names of the ends of the entity `name` of `s`.
fn ends_of(s: &Sketch, name: &Name) -> [Name; 2] {
    let (start, end) = s.entity(entity_id(s, name)).geometry.ends().expect("it has ends");
    [start, end].map(|p| s.point(p).name.clone())
}

/// `s` with a line from `from` to `to`, and the name of the line.
fn with_line(s: &Sketch, from: Vec3, to: Vec3) -> (Sketch, Name) {
    let points = [from, to].map(|position| SketchEdit::AddPoint { position });
    let line = SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(0, 0),
            end: created(1, 0),
        }),
        construction: false,
    };
    let edits: Vec<SketchEdit> = points.into_iter().chain([line]).collect();
    let (s, c) = s.edit(&edits).expect("solves");
    (s, c[2][0].clone())
}

/// The extension of `spline` at its end `end` to `target`.
fn extend(spline: &Name, end: &Name, target: SketchRef) -> SketchEdit {
    SketchEdit::Extend {
        entity: named(spline),
        end: named(end),
        target,
    }
}

/// How far `p` lies across `curve` over [t0, t1]: what a projection, exact to the linear resolution along a curve, leaves
/// along it does not count.
fn beside(p: Vec3, curve: &crate::EntityCurve, t0: f64, t1: f64) -> f64 {
    let (t, _) = curve.curve.project(p, t0, t1);
    let along = curve.curve.derivative(t).normalized().expect("regular");
    let off = p - curve.curve.eval(t);
    assert!(off.length() < SOLVED, "{p:?} lies {off:?} off it");
    off.cross(along).length()
}

/// The curve of a spline prolonged beyond an end far enough for every target of the tests.
fn prolonged(curve: &crate::EntityCurve, at_end: bool) -> Curve {
    let Curve::Nurbs(nurbs) = &curve.curve else {
        panic!("a spline is a NURBS curve, got {:?}", curve.curve)
    };
    Curve::Nurbs(Arc::new(nurbs.prolonged(at_end, 500.0).expect("regular")))
}

/// Asserts that the spline `name` of `after` is that of `before` with its prolongation at its end (`at_end`) or before
/// its start: sampled over both.
fn assert_goes_on(before: &Sketch, after: &Sketch, name: &Name, at_end: bool, case: &str) {
    let (was, is) = (curve_of(before, name), curve_of(after, name));
    let curve = prolonged(&was, at_end);
    let Curve::Nurbs(nurbs) = &curve else {
        unreachable!("a spline")
    };
    let (t0, t1) = nurbs.knots().range();
    let longer = crate::EntityCurve {
        curve: curve.clone(),
        t0,
        t1,
        ..was.clone()
    };
    for k in 0..=100 {
        let p = was.curve.eval(was.parameter_at(f64::from(k) / 100.0));
        let off = beside(p, &is, is.t0, is.t1);
        assert!(off < EXACT, "{case}: what it was lies {off} beside it");
        // And all of what it is on the curve it goes on along.
        let p = is.curve.eval(is.parameter_at(f64::from(k) / 100.0));
        let off = beside(p, &longer, longer.t0, longer.t1);
        assert!(off < EXACT, "{case}: it lies {off} beside what it goes on along");
    }
}

#[test]
fn a_spline_goes_on_beyond_either_end_as_it_was_up_to_a_line() {
    for made in EVERY {
        let (s, spline, ends) = sketch_with(made);
        for at_end in [false, true] {
            let old = &ends[usize::from(at_end)];
            let curve = curve_of(&s, &spline);
            let longer = prolonged(&curve, at_end);
            // Soon after the end, where the curvature fades out, and far beyond, where it runs straight.
            for share in [0.1, 3.0] {
                let case = format!("{made:?}, at its end: {at_end}, by {share} of its range");
                let t = if at_end { curve.t1 + share } else { curve.t0 - share };
                let (goal, along) = (longer.eval(t), longer.derivative(t));
                let across = Vec3::new(-along.y, along.x, 0.0).normalized().expect("regular") * 0.5;
                let (s, line) = with_line(&s, goal - across, goal + across);
                let (after, names) = s.edit(&[extend(&spline, old, named(&line))]).expect("extends");
                assert_goes_on(&s, &after, &spline, at_end, &case);
                let new = ends_of(&after, &spline);
                assert_eq!(new[usize::from(!at_end)], ends[usize::from(!at_end)], "{case}");
                let end = &new[usize::from(at_end)];
                assert_ne!(end, old, "{case}: a new end");
                assert!(names[0].contains(end), "{case}: named among what it made");
                assert!(position(&after, end).dist(goal) < SOLVED, "{case}: at the line");
                // Held on the line, as the end of a line is.
                let on = after.constraints().filter(|(_, c)| {
                    let Constraint::Geometric(G::PointOnCurve { point, .. }) = c.constraint else {
                        return false;
                    };
                    after.point(point).name == *end
                });
                assert_eq!(on.count(), 1, "{case}");
                // Through points it still runs through its old end; by control points that is none of its points.
                let is_through_points = matches!(made, Made::Natural | Made::WithHandles);
                assert_eq!(points_of(&after, &spline).contains(old), is_through_points, "{case}");
                assert_eq!(after.point_id(old).is_ok(), is_through_points, "{case}");
                // The file with it gives the same sketch.
                let read = Sketch::from_content(after.name().clone(), *after.frame(), after.content());
                assert_eq!(read.expect("opens").content(), after.content(), "{case}");
            }
        }
    }
}

#[test]
fn an_extended_spline_has_no_more_points_than_its_curve_needs() {
    let count = |made: Made, x: f64| {
        let (s, spline, [_, end]) = sketch_with(made);
        let (s, line) = with_line(&s, Vec3::new(x, -200.0, 0.0), Vec3::new(x, 200.0, 0.0));
        let (after, _) = s.edit(&[extend(&spline, &end, named(&line))]).expect("extends");
        let more = points_of(&after, &spline).len() - points_of(&s, &spline).len();
        let legs = |s: &Sketch| s.entities().filter(|(_, e)| e.construction).count();
        (more, legs(&after) as isize - legs(&s) as isize)
    };
    // From a natural end straight on: its new end alone, near or far.
    assert_eq!(count(Made::Natural, 13.0), (1, 0));
    assert_eq!(count(Made::Natural, 60.0), (1, 0));
    // From a curved end a point more where it becomes straight; the handle moves on.
    assert_eq!(count(Made::WithHandles, 12.02), (1, 0));
    assert_eq!(count(Made::WithHandles, 60.0), (2, 0));
    // By control points one per piece of the prolongation, and the leg to each.
    assert_eq!(count(Made::ByControlPoints(3), 60.0), (2, 2));
    // A parabola has to become a cubic for it, a line stays one of two points.
    assert_eq!(count(Made::ByControlPoints(2), 60.0), (3, 3));
    assert_eq!(count(Made::ByControlPoints(1), 60.0), (0, 0));
}

#[test]
fn a_natural_end_goes_on_as_a_natural_end_and_a_handle_as_a_handle() {
    let handles = |s: &Sketch, spline: &Name| match &s.entity(entity_id(s, spline)).geometry {
        EntityGeometry::InterpolatingSpline(through) => through.handles().map(|h| h.is_some()),
        other => panic!("a spline through points, got {other:?}"),
    };
    for (made, expected) in [(Made::Natural, [false, false]), (Made::WithHandles, [true, true])] {
        let (s, spline, [_, end]) = sketch_with(made);
        let old = points_of(&s, &spline);
        let (s, line) = with_line(&s, Vec3::new(14.0, -30.0, 0.0), Vec3::new(14.0, 30.0, 0.0));
        let (after, _) = s.edit(&[extend(&spline, &end, named(&line))]).expect("extends");
        assert_eq!(handles(&after, &spline), expected, "{made:?}");
        if made == Made::WithHandles {
            // The handle of the old end and its leg are gone, that of the other end is the one it was.
            let handle = |at: usize| old[old.len() - 2 + at].clone();
            assert!(after.point_id(&handle(0)).is_ok() && after.point_id(&handle(1)).is_err());
        }
    }
}

#[test]
fn what_is_said_of_the_old_end_stays_true() {
    // A line starts at the end, the end has a dimension from the origin, and a control point spline is tangent to a line.
    let (s, spline, [_, end]) = sketch_with(Made::Natural);
    let origin = named(&s.point(s.origin()).name);
    let mut edits = vec![SketchEdit::AddPoint {
        position: Vec3::new(20.0, 0.0, 0.0),
    }];
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: named(&end),
            end: created(0, 0),
        }),
        construction: false,
    });
    edits.push(dimension(V::HorizontalDistance {
        a: origin,
        b: named(&end),
        value: 12.0,
    }));
    let (s, c) = s.edit(&edits).expect("solves");
    let (s, target) = with_line(&s, Vec3::new(18.0, -30.0, 0.0), Vec3::new(18.0, 30.0, 0.0));
    let (after, _) = s.edit(&[extend(&spline, &end, named(&target))]).expect("extends");
    assert_goes_on(&s, &after, &spline, true, "with a line at its end");
    for (id, p) in s.points() {
        let now = after
            .point(after.point_id(&p.name).expect("every point stays"))
            .position;
        assert!(now.dist(p.position) < SOLVED, "{:?} of {id:?} stays", p.name);
    }
    assert_eq!(ends_of(&after, &c[1][0])[0], end, "the line starts where it did");
    assert_eq!(after.constraints().count(), s.constraints().count() + 1);

    let (s, spline, [_, end]) = sketch_with(Made::ByControlPoints(3));
    let (s, c) = s
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(16.0, 11.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: named(&end),
                    end: created(0, 0),
                }),
                construction: false,
            },
            condition(G::Tangent {
                curve_a: named(&spline),
                curve_b: created(1, 0),
            }),
        ])
        .expect("solves");
    let (s, target) = with_line(&s, Vec3::new(18.0, -30.0, 0.0), Vec3::new(18.0, 30.0, 0.0));
    let (after, _) = s.edit(&[extend(&spline, &end, named(&target))]).expect("extends");
    assert_goes_on(&s, &after, &spline, true, "tangent to a line at its end");
    // The line stays where it is with its end; the tangency was one of an end the spline does not have any more.
    assert_eq!(ends_of(&after, &c[1][0])[0], end);
    assert!(position(&after, &end).dist(position(&s, &end)) < SOLVED);
    assert!(after.object(&c[2][0]).is_err());
}

#[test]
fn the_new_end_is_the_end_of_the_target_that_lies_there_and_held_on_a_spline() {
    let (s, spline, [_, end]) = sketch_with(Made::Natural);
    let curve = curve_of(&s, &spline);
    let goal = curve.curve.eval(curve.t1) + curve.curve.derivative(curve.t1) * 0.5;
    let (with, line) = with_line(&s, goal, goal + Vec3::new(5.0, -3.0, 0.0));
    let (after, names) = with.edit(&[extend(&spline, &end, named(&line))]).expect("extends");
    assert_eq!(ends_of(&after, &spline)[1], ends_of(&after, &line)[0]);
    assert!(names[0].is_empty(), "nothing new: {:?}", names[0]);
    // Inside a spline as the target it is a new point, held on it.
    let mut edits = spline_edits(
        0,
        &[(16.0, 0.0), (17.0, 10.0), (16.0, 30.0)],
        CubicEnds::Open([None, None]),
    );
    edits.push(extend(&spline, &end, created(3, 0)));
    let (after, names) = s.edit(&edits).expect("extends");
    assert_eq!(after.constraints().count(), s.constraints().count() + 1);
    assert_eq!(names[4].len(), 2, "its new end and what holds it");
}

#[test]
fn what_cannot_go_on_or_meets_nothing_is_refused() {
    let (s, spline, [start, end]) = sketch_with(Made::WithHandles);
    let (s, beside) = with_line(&s, Vec3::new(30.0, -50.0, 0.0), Vec3::new(31.0, -50.0, 0.0));
    let refused = |s: &Sketch, edit: SketchEdit| s.edit(&[edit]).expect_err("is refused");
    // Nothing beyond the end meets the line, no other point is an end, and a spline is not extended to itself.
    let missed = refused(&s, extend(&spline, &end, named(&beside)));
    assert!(matches!(missed, SketchError::NoIntersection(_)), "{missed:?}");
    let inner = &points_of(&s, &spline)[1];
    let inside = refused(&s, extend(&spline, inner, named(&beside)));
    assert!(matches!(inside, SketchError::NotOnEntity { .. }), "{inside:?}");
    let itself = refused(&s, extend(&spline, &start, named(&spline)));
    assert!(matches!(itself, SketchError::WrongEntityKind(_)), "{itself:?}");
    // A closed spline has no end, a circle none either.
    let mut edits = spline_edits(0, &[(0.0, 0.0), (6.0, -1.0), (8.0, 4.0), (3.0, 7.0)], CubicEnds::Closed);
    edits.extend(circle_edits(5, 20.0, 0.0, 3.0));
    edits.extend(line_edits(7, 40.0, -9.0, 40.0, 9.0));
    let (s, c) = build(&edits);
    for (entity, end) in [(4, 0), (6, 5)] {
        let closed = refused(&s, extend(&c[entity][0], &c[end][0], named(&c[9][0])));
        assert!(matches!(closed, SketchError::WrongEntityKind(_)), "{closed:?}");
    }
}

#[test]
fn a_spline_goes_on_from_the_origin_which_no_edit_moves() {
    let mut s = empty();
    let origin = named(&s.point(s.origin()).name);
    let mut edits = spline_edits(0, &[(8.0, 6.0), (4.0, 5.0)], CubicEnds::Open([None, None]));
    edits.truncate(2);
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: vec![created(0, 0), created(1, 0), origin],
            ends: CubicEnds::Open([None, None]),
            nodes: None,
        }),
        construction: false,
    });
    let c;
    (s, c) = s.edit(&edits).expect("solves");
    let (s, line) = with_line(&s, Vec3::new(-3.0, -40.0, 0.0), Vec3::new(-3.0, 40.0, 0.0));
    let origin = s.point(s.origin()).name.clone();
    let (after, _) = s.edit(&[extend(&c[2][0], &origin, named(&line))]).expect("extends");
    assert_goes_on(&s, &after, &c[2][0], true, "from the origin");
    assert!((position(&after, &ends_of(&after, &c[2][0])[1]).x + 3.0).abs() < SOLVED);
}

#[test]
fn a_spline_in_space_goes_on_to_what_it_meets_there() {
    let s = Sketch::new_spatial(sketch_name(), ground());
    let fit = [(0.0, 0.0, 0.0), (5.0, 2.0, 4.0), (9.0, -1.0, 7.0), (14.0, 1.0, 6.0)];
    let mut edits: Vec<SketchEdit> = fit
        .iter()
        .map(|&(x, y, z)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, z),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..fit.len()).map(|k| created(k, 0)).collect(),
            ends: CubicEnds::Open([None, None]),
            nodes: None,
        }),
        construction: false,
    });
    let (s, c) = s.edit(&edits).expect("solves");
    assert_eq!(s.space(), SketchSpace::Spatial);
    let (spline, end) = (&c[4][0], &c[3][0]);
    let curve = curve_of(&s, spline);
    let goal = curve.curve.eval(curve.t1 + 0.6);
    let across = Vec3::new(1.0, -2.0, 5.0);
    let (with, line) = with_line(&s, goal - across, goal + across);
    let (after, _) = with.edit(&[extend(spline, end, named(&line))]).expect("extends");
    assert_goes_on(&s, &after, spline, true, "in space");
    assert!(position(&after, &ends_of(&after, spline)[1]).dist(goal) < SOLVED);
    // One that passes it above the end is met in the view alone.
    let up = Vec3::Z * 2.0;
    let (with, line) = with_line(&s, goal - across + up, goal + across + up);
    let missed = with.edit(&[extend(spline, end, named(&line))]).expect_err("is refused");
    assert!(matches!(missed, SketchError::NoIntersection(_)), "{missed:?}");
}

#[test]
fn an_extended_seed_takes_its_instances_along_and_an_extended_instance_leaves_the_seed() {
    for made in [Made::Natural, Made::WithHandles, Made::ByControlPoints(3)] {
        let (s, spline, [_, end]) = sketch_with(made);
        let (s, near) = with_line(&s, Vec3::new(14.0, -90.0, 0.0), Vec3::new(14.0, 90.0, 0.0));
        let (s, far) = with_line(&s, Vec3::new(54.0, -90.0, 0.0), Vec3::new(54.0, 90.0, 0.0));
        let (s, _) = s
            .edit(&[SketchEdit::AddPattern {
                seeds: vec![named(&spline)],
                layout: row(40.0, 2),
                expressions: Default::default(),
                skipped: Vec::new(),
            }])
            .expect("repeats");
        let instances = |s: &Sketch| -> Vec<Name> {
            let of = s.instances_of_entity(entity_id(s, &spline));
            of.into_iter().map(|(e, _)| s.entity(e).name.clone()).collect()
        };
        let [second] = &instances(&s)[..] else {
            panic!("{made:?}: one instance")
        };
        // The seed: its instance goes on as it does.
        let (after, _) = s.edit(&[extend(&spline, &end, named(&near))]).expect("extends");
        assert_goes_on(&s, &after, &spline, true, &format!("{made:?}, the seed"));
        let [now] = &instances(&after)[..] else {
            panic!("{made:?}: one instance still")
        };
        let (seed, repeated) = (curve_of(&after, &spline), curve_of(&after, now));
        for k in 0..=20 {
            let at = |c: &crate::EntityCurve| c.curve.eval(c.parameter_at(f64::from(k) / 20.0));
            assert!(at(&repeated).dist(at(&seed) + Vec3::X * 40.0) < SOLVED, "{made:?}");
        }
        // The instance: it is a spline of the user from there on, longer than the seed, which stays.
        let its_end = &ends_of(&s, second)[1];
        let (after, _) = s.edit(&[extend(second, its_end, named(&far))]).expect("extends");
        assert!(instances(&after).is_empty(), "{made:?}: no instance is left");
        let own = after.entities().filter(|(_, e)| e.geometry.is_spline()).last();
        let own = own.expect("the spline of the user").1.name.clone();
        let end = &ends_of(&after, &own)[1];
        assert!((position(&after, end).x - 54.0).abs() < SOLVED, "{made:?}");
        let (was, is) = (curve_of(&s, &spline), curve_of(&after, &spline));
        assert!(
            was.curve.eval(0.7).dist(is.curve.eval(0.7)) < SOLVED,
            "{made:?}: the seed stays"
        );
    }
}
