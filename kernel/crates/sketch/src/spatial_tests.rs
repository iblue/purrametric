//! Tests of the spatial sketch: points with three unknowns, the rows of the constraints in space, and what exists
//! only in the plane.

use std::f64::consts::PI;

use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_geometry::{CubicEnds, CurveEval, Frame};
use pm_naming::Name;
use pm_numerics::{Vec3, cos, sin};

use crate::constraint::{GeometricConstraint as G, ValueConstraint as V};
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{ArcEntity, CircleEntity, EntityGeometry, InterpolatingSplineEntity, LineEntity};
use crate::error::SketchError;
use crate::shape::Shape;
use crate::sight::Pointer;
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{SOLVED, condition, created, dimension, entity_id, ground, named, position, sketch_name};

/// An empty spatial Sketch 1 on the ground frame.
fn spatial() -> Sketch {
    Sketch::new_spatial(sketch_name(), ground())
}

/// The edits of a line from `a` to `b`, its points first, offset by `first`.
fn line_edits(first: usize, a: Vec3, b: Vec3) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint { position: a },
        SketchEdit::AddPoint { position: b },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(first, 0),
                end: created(first + 1, 0),
            }),
            construction: false,
        },
    ]
}

/// Two lines in space that meet nowhere: edits 0–2 from (1, 2, 3) to (4, 3, 7), edits 3–5 from (-2, 5, 1) to
/// (2, 9, 2).
fn two_lines() -> Vec<SketchEdit> {
    let mut edits = line_edits(0, Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 3.0, 7.0));
    edits.extend(line_edits(3, Vec3::new(-2.0, 5.0, 1.0), Vec3::new(2.0, 9.0, 2.0)));
    edits
}

/// The lines of [`two_lines`] (edits 2 and 5).
const FIRST: SketchRef = SketchRef::Created { edit: 2, index: 0 };
const SECOND: SketchRef = SketchRef::Created { edit: 5, index: 0 };

/// Applies `edits` to an empty spatial sketch.
fn build(edits: &[SketchEdit]) -> (Sketch, Vec<Vec<Name>>) {
    spatial().edit(edits).expect("the batch applies and solves")
}

/// The direction of a line, end − start.
fn direction(s: &Sketch, line: &Name) -> Vec3 {
    let EntityGeometry::Line(l) = &s.entity(entity_id(s, line)).geometry else {
        panic!("{} is a line", line.to_text());
    };
    s.point(l.end).position - s.point(l.start).position
}

/// The start of a line.
fn start(s: &Sketch, line: &Name) -> Vec3 {
    let EntityGeometry::Line(l) = &s.entity(entity_id(s, line)).geometry else {
        panic!("{} is a line", line.to_text());
    };
    s.point(l.start).position
}

/// The distance of `p` from the straight line through `line`.
fn distance_from(s: &Sketch, p: Vec3, line: &Name) -> f64 {
    let d = direction(s, line);
    (p - start(s, line)).cross(d).length() / d.length()
}

#[test]
fn a_point_of_a_spatial_sketch_has_three_degrees_of_freedom() {
    let s = spatial();
    assert_eq!(s.space(), SketchSpace::Spatial);
    let (s, c) = s
        .edit(&[SketchEdit::AddPoint {
            position: Vec3::new(1.0, 2.0, 3.0),
        }])
        .expect("a point");
    assert_eq!(s.analysis().degrees_of_freedom, 3);
    assert!(position(&s, &c[0][0]).coincides(Vec3::new(1.0, 2.0, 3.0), SOLVED));
    // The general case of a point in the plane: its z is no unknown and dropped.
    let (p, c) = crate::test_support::empty()
        .edit(&[SketchEdit::AddPoint {
            position: Vec3::new(1.0, 2.0, 3.0),
        }])
        .expect("a point");
    assert_eq!(p.analysis().degrees_of_freedom, 2);
    assert_eq!(position(&p, &c[0][0]).z, 0.0);
}

#[test]
fn a_line_along_an_axis_takes_two_rows_in_space() {
    for (constraint, axis) in [
        (G::HorizontalLine { line: FIRST }, Vec3::X),
        (G::VerticalLine { line: FIRST }, Vec3::Y),
    ] {
        let mut edits = two_lines();
        edits.push(condition(constraint));
        let (s, c) = build(&edits);
        assert_eq!(s.analysis().degrees_of_freedom, 12 - 2);
        let d = direction(&s, &c[2][0]);
        assert!(d.cross(axis).length() < SOLVED, "{d:?} along {axis:?}");
    }
}

#[test]
fn two_points_along_an_axis_share_the_other_coordinates() {
    let mut edits = two_lines();
    edits.push(condition(G::HorizontalPoints {
        a: created(0, 0),
        b: created(3, 0),
    }));
    let (s, c) = build(&edits);
    let (a, b) = (position(&s, &c[0][0]), position(&s, &c[3][0]));
    assert!((a.y - b.y).abs() < SOLVED && (a.z - b.z).abs() < SOLVED);
    assert_eq!(s.analysis().degrees_of_freedom, 12 - 2);
}

#[test]
fn parallel_lines_in_space_take_two_rows_and_collinear_four() {
    let mut edits = two_lines();
    edits.push(condition(G::Parallel {
        line_a: FIRST,
        line_b: SECOND,
    }));
    let (s, c) = build(&edits);
    assert_eq!(s.analysis().degrees_of_freedom, 12 - 2);
    let (a, b) = (direction(&s, &c[2][0]), direction(&s, &c[5][0]));
    assert!(a.cross(b).length() / b.length() < SOLVED);

    let mut edits = two_lines();
    edits.push(condition(G::Collinear {
        line_a: FIRST,
        line_b: SECOND,
    }));
    let (s, c) = build(&edits);
    assert_eq!(s.analysis().degrees_of_freedom, 12 - 4);
    for end in [&c[3][0], &c[4][0]] {
        assert!(distance_from(&s, position(&s, end), &c[2][0]) < SOLVED);
    }
}

#[test]
fn perpendicular_lines_in_space_take_one_row() {
    let mut edits = two_lines();
    edits.push(condition(G::Perpendicular {
        curve_a: FIRST,
        curve_b: SECOND,
    }));
    let (s, c) = build(&edits);
    assert_eq!(s.analysis().degrees_of_freedom, 12 - 1);
    let (a, b) = (direction(&s, &c[2][0]), direction(&s, &c[5][0]));
    assert!(a.dot(b).abs() / b.length() < SOLVED);
}

#[test]
fn a_point_on_a_line_in_space_takes_two_rows() {
    let mut edits = two_lines();
    edits.push(condition(G::PointOnCurve {
        point: created(3, 0),
        curve: FIRST,
    }));
    let (s, c) = build(&edits);
    assert_eq!(s.analysis().degrees_of_freedom, 12 - 2);
    assert!(distance_from(&s, position(&s, &c[3][0]), &c[2][0]) < SOLVED);
}

#[test]
fn a_midpoint_and_a_mirror_image_in_space_take_three_rows() {
    let mut edits = two_lines();
    edits.push(condition(G::Midpoint {
        point: created(3, 0),
        curve: FIRST,
    }));
    let (s, c) = build(&edits);
    assert_eq!(s.analysis().degrees_of_freedom, 12 - 3);
    let middle = (position(&s, &c[0][0]) + position(&s, &c[1][0])) * 0.5;
    assert!(position(&s, &c[3][0]).coincides(middle, SOLVED));

    let mut edits = two_lines();
    edits.push(condition(G::Symmetric {
        a: created(3, 0),
        b: created(4, 0),
        line: FIRST,
    }));
    let (s, c) = build(&edits);
    assert_eq!(s.analysis().degrees_of_freedom, 12 - 3);
    let (a, b) = (position(&s, &c[3][0]), position(&s, &c[4][0]));
    // The turn by half a circle about the line: the midpoint on it, the segment perpendicular to it.
    assert!(distance_from(&s, (a + b) * 0.5, &c[2][0]) < SOLVED);
    assert!((b - a).dot(direction(&s, &c[2][0])).abs() < SOLVED);
}

#[test]
fn a_fixed_point_in_space_is_determined() {
    let mut edits = two_lines();
    edits.push(condition(G::Fix { point: created(0, 0) }));
    let (s, c) = build(&edits);
    assert_eq!(s.analysis().degrees_of_freedom, 12 - 3);
    assert!(s.analysis().is_determined(&c[0][0]));
    assert!(!s.analysis().is_determined(&c[1][0]));
}

#[test]
fn a_distance_from_a_line_in_space_has_no_side() {
    for value in [2.5, 6.0] {
        let mut edits = two_lines();
        edits.push(dimension(V::PointLineDistance {
            point: created(3, 0),
            line: FIRST,
            value,
        }));
        let (s, c) = build(&edits);
        assert_eq!(s.analysis().degrees_of_freedom, 12 - 1);
        assert!((distance_from(&s, position(&s, &c[3][0]), &c[2][0]) - value).abs() < SOLVED);
    }
}

#[test]
fn the_distance_of_lines_in_space_makes_them_parallel() {
    let mut edits = two_lines();
    edits.push(dimension(V::LineLineDistance {
        line_a: FIRST,
        line_b: SECOND,
        value: 3.0,
    }));
    let (s, c) = build(&edits);
    assert_eq!(s.analysis().degrees_of_freedom, 12 - 3);
    let (a, b) = (direction(&s, &c[2][0]), direction(&s, &c[5][0]));
    assert!(a.cross(b).length() / b.length() < SOLVED);
    for end in [&c[3][0], &c[4][0]] {
        assert!((distance_from(&s, position(&s, end), &c[2][0]) - 3.0).abs() < SOLVED);
    }
}

#[test]
fn an_angle_in_space_has_no_sense() {
    for value in [PI / 3.0, 2.0 * PI / 3.0] {
        let mut edits = two_lines();
        edits.push(dimension(V::Angle {
            line_a: FIRST,
            line_b: SECOND,
            value,
            supplementary: false,
        }));
        let (s, c) = build(&edits);
        assert_eq!(s.analysis().degrees_of_freedom, 12 - 1);
        let (a, b) = (direction(&s, &c[2][0]), direction(&s, &c[5][0]));
        let angle = pm_numerics::acos(a.dot(b) / (a.length() * b.length()));
        assert!((angle - value).abs() < 1e-6, "{angle} against {value}");
    }
}

#[test]
fn distances_and_lengths_in_space_are_measured_in_space() {
    let mut edits = two_lines();
    edits.push(dimension(V::PointPointDistance {
        a: created(0, 0),
        b: created(1, 0),
        value: 10.0,
    }));
    edits.push(condition(G::EqualLength {
        line_a: FIRST,
        line_b: SECOND,
    }));
    edits.push(dimension(V::VerticalDistance {
        a: created(3, 0),
        b: created(4, 0),
        value: 2.0,
    }));
    let (s, c) = build(&edits);
    assert_eq!(s.analysis().degrees_of_freedom, 12 - 3);
    assert!((direction(&s, &c[2][0]).length() - 10.0).abs() < SOLVED);
    assert!((direction(&s, &c[5][0]).length() - 10.0).abs() < SOLVED);
    assert!((position(&s, &c[4][0]).y - position(&s, &c[3][0]).y - 2.0).abs() < SOLVED);
}

#[test]
fn contradicting_constraints_in_space_are_reported() {
    let mut edits = two_lines();
    edits.push(dimension(V::PointPointDistance {
        a: created(0, 0),
        b: created(1, 0),
        value: 10.0,
    }));
    edits.push(dimension(V::PointPointDistance {
        a: created(0, 0),
        b: created(1, 0),
        value: 12.0,
    }));
    assert!(matches!(spatial().edit(&edits), Err(SketchError::Overconstrained(_))));
}

#[test]
fn a_dragged_point_of_a_spatial_sketch_follows_in_z() {
    let (s, c) = build(&two_lines());
    let target = Vec3::new(1.0, 2.0, 9.0);
    let dragged = s.drag(&c[0][0], target).expect("a free point follows");
    assert!(position(&dragged, &c[0][0]).coincides(target, SOLVED));
}

/// The direction in which a view from the front, the right and above sees a part.
const FROM_THE_CORNER: Vec3 = Vec3::new(-1.0, 1.0, -1.0);

/// The pointer at `at`, seen from the corner.
fn seen(at: Vec3) -> Pointer {
    Pointer::seen_along(at, FROM_THE_CORNER).expect("a direction")
}

/// How far `p` lies off the line of sight of `pointer`: what a user sees between them.
fn beside(p: Vec3, pointer: &Pointer) -> f64 {
    p.dist(p.nearest_on_line(pointer.at(), pointer.sight().expect("a pointer in space")))
}

#[test]
fn an_arc_in_space_takes_its_radius_to_where_the_pointer_is_seen_on_its_plane() {
    let (s, c) = build(&tilted_arc_edits(0, 0.0, 2.0, None));
    let arc = &c[4][0];
    assert!(!s.analysis().is_radius_held(arc));
    let [center, start, grab, end] = arc_points(&s, arc);
    // Seen from the corner, the plane of the arc stands edge-on.
    let from_above = Vec3::new(-1.0, 1.0, -3.0);
    let shifts = [
        (3.0, 0.0, 0.0),
        (0.0, 3.0, 0.0),
        (-2.0, 2.0, 0.0),
        (0.0, 0.0, 4.0),
        (-1.0, -1.0, 0.0),
    ];
    for (x, y, z) in shifts {
        let pointer = Pointer::seen_along(grab + Vec3::new(x, y, z), from_above).expect("a direction");
        let pulls = s.entity_pulls(arc, grab, pointer).expect("an arc");
        let dragged = s.drag_pulls(&pulls).expect("a free arc");
        let [c1, s1, m1, e1] = arc_points(&dragged, arc);
        assert!(c1.coincides(center, SOLVED), "the centre stays");
        let radius = m1.dist(c1);
        for (was, is) in [(start, s1), (grab, m1), (end, e1)] {
            assert!(
                is.coincides(center + (was - center) * (radius / 5.0), SOLVED),
                "along its radius"
            );
        }
        // The circle of the arc passes the pointer as it is seen.
        let n = arc_normal(&s, arc);
        let there = pointer.on_plane(center, n);
        assert!((there.dist(center) - radius).abs() < SOLVED && beside(there, &pointer) < SOLVED);
        assert!((there - center).dot(n).abs() < SOLVED);
    }
}

#[test]
fn what_the_constraints_keep_off_the_place_of_the_pointer_goes_to_its_line_of_sight() {
    // A line from (0, 0, 0) up to (0, 0, 10) along z whose start is fixed: its end can go up and down alone.
    let mut edits = line_edits(0, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0));
    edits.push(condition(G::DepthLine { line: created(2, 0) }));
    edits.push(condition(G::Fix { point: created(0, 0) }));
    let (s, c) = build(&edits);
    let (top, line) = (&c[1][0], &c[2][0]);
    // Seen from the corner, the place (−5, 5, 10) at the height of the end is seen at (0, 0, 15).
    let pointer = seen(Vec3::new(-5.0, 5.0, 10.0));
    let by_end = s.drag(top, pointer).expect("solves");
    // It is off the place by 8.7 in depth, of which it is seen beside the pointer by about a thousandth.
    assert!(position(&by_end, top).coincides(Vec3::new(0.0, 0.0, 15.0), 2e-2));
    // Without a line of sight the end is as near to the place as it can be, and stays.
    let by_place = s.drag(top, pointer.at()).expect("solves");
    assert!(position(&by_place, top).coincides(Vec3::new(0.0, 0.0, 10.0), 1e-3));
    // The line grabbed in its middle.
    let grab = Vec3::new(0.0, 0.0, 5.0);
    let pulls = s
        .entity_pulls(line, grab, seen(Vec3::new(-5.0, 5.0, 5.0)))
        .expect("a line");
    let by_line = s.drag_pulls(&pulls).expect("solves");
    assert!(
        position(&by_line, &c[0][0]).coincides(Vec3::ZERO, SOLVED),
        "the start is fixed"
    );
    assert!(position(&by_line, top).z > 14.0);
}

#[test]
fn a_line_that_cannot_get_to_the_pointer_does_not_jump_in_depth() {
    // A line in the plane x = 0 to the fixed origin, and one parallel to it from there, nearly four times as long, that
    // turns with it. Seen along y, the plane stands edge-on, and the pointer takes the line off it as a whole. The line
    // is seen as near to the pointer wherever it goes in depth.
    let near = Vec3::new(0.0, 12.08, -5.4);
    let mut edits = line_edits(0, near, Vec3::ZERO);
    edits.extend(line_edits(3, Vec3::ZERO, -near * 3.8));
    edits.push(condition(G::Fix { point: created(1, 0) }));
    edits.push(condition(G::Fix { point: created(3, 0) }));
    edits.push(condition(G::LineOnPlane {
        line: created(2, 0),
        plane: SketchRef::Name(Sketch::frame_plane_name(&sketch_name(), crate::FramePlane::Yz)),
    }));
    edits.push(condition(G::Parallel {
        line_a: created(2, 0),
        line_b: created(5, 0),
    }));
    let (s, c) = build(&edits);
    let grab = near * 0.125;
    let way = Vec3::new(4.0, -19.9, 12.9);
    let (steps, mut now) = (40, s.clone());
    for step in 1..=steps {
        let to = Pointer::seen_along(grab + way * (f64::from(step) / f64::from(steps)), Vec3::Y);
        let pulls = s
            .entity_pulls(&c[2][0], grab, to.expect("a direction"))
            .expect("a line");
        let next = now.drag_pulls(&pulls).expect("solves");
        for (name, most) in [(&c[0][0], 2.0), (&c[4][0], 12.0)] {
            let jump = position(&next, name).dist(position(&now, name));
            assert!(
                jump < most,
                "step {step}: {jump} for a step of the pointer of {}",
                way.length() / f64::from(steps)
            );
        }
        now = next;
    }
    // In depth it went along with the pointer.
    let end = position(&now, &c[0][0]);
    assert!(
        end.coincides(Vec3::new(0.0, near.y + way.y, near.z + way.z), 2.0),
        "{end:?}"
    );
}

#[test]
fn what_is_held_together_stays_in_its_plane_when_it_is_dragged_along_it() {
    // A chain of twelve points across the plane z = 0, each held to the two before it by its distances from them.
    let place = |k: usize| Vec3::new(10.0 * (k / 2) as f64, 12.0 * (k % 2) as f64, 0.0);
    let count = 12;
    let mut edits: Vec<SketchEdit> = (0..count)
        .map(|k| SketchEdit::AddPoint { position: place(k) })
        .collect();
    for k in 1..count {
        for before in k.saturating_sub(2)..k {
            edits.push(dimension(V::PointPointDistance {
                a: created(before, 0),
                b: created(k, 0),
                value: place(before).dist(place(k)),
            }));
        }
    }
    let (s, c) = build(&edits);
    let way = Vec3::new(30.0, -20.0, 0.0);
    let (steps, mut now) = (20, s.clone());
    for step in 1..=steps {
        let shift = way * (f64::from(step) / f64::from(steps));
        now = now.drag(&c[0][0], seen(place(0) + shift)).expect("nothing holds it");
    }
    assert!(position(&now, &c[0][0]).coincides(place(0) + way, 1e-2));
    for (k, names) in c.iter().take(count).enumerate() {
        let is = position(&now, &names[0]);
        assert!(
            is.z.abs() < 1e-3,
            "point {k} is at {is:?}, off the plane it was dragged along"
        );
    }
}

#[test]
fn what_is_free_in_space_goes_to_the_place_of_the_pointer_and_not_only_to_its_line_of_sight() {
    let (s, c) = build(&two_lines());
    let shift = Vec3::new(5.0, 3.0, 0.0);
    let (a, b) = (position(&s, &c[0][0]), position(&s, &c[1][0]));
    let grab = (a + b) * 0.5;
    let pulls = s.entity_pulls(&c[2][0], grab, seen(grab + shift)).expect("a line");
    let dragged = s.drag_pulls(&pulls).expect("a free line");
    assert!(position(&dragged, &c[0][0]).coincides(a + shift, SOLVED));
    assert!(position(&dragged, &c[1][0]).coincides(b + shift, SOLVED));
    let by_point = s.drag(&c[0][0], seen(a + shift)).expect("a free point");
    assert!(position(&by_point, &c[0][0]).coincides(a + shift, SOLVED));
    assert!(position(&by_point, &c[1][0]).coincides(b, SOLVED));
}

#[test]
fn a_spline_of_a_spatial_sketch_runs_through_its_points_in_space() {
    let fit = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(5.0, 2.0, 4.0),
        Vec3::new(9.0, -1.0, 7.0),
    ];
    let mut edits: Vec<SketchEdit> = fit.iter().map(|&position| SketchEdit::AddPoint { position }).collect();
    // The handle of the end a third of the derivative (0, 0, 20) before it: off the plane of the points.
    edits.push(SketchEdit::AddPoint {
        position: fit[2] - Vec3::new(0.0, 0.0, 20.0 / 3.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..fit.len()).map(|i| created(i, 0)).collect(),
            ends: CubicEnds::Open([None, Some(created(3, 0))]),
            nodes: None,
        }),
        construction: false,
    });
    let (s, c) = build(&edits);
    let curve = s
        .entity_curve(entity_id(&s, &c[4][0]))
        .expect("a valid curve")
        .expect("a spline has a curve");
    let points: Vec<Vec3> = (0..=64)
        .map(|k| curve.curve.eval(curve.t0 + (curve.t1 - curve.t0) * f64::from(k) / 64.0))
        .collect();
    for p in &fit[1..] {
        assert!(
            points.iter().any(|q| q.coincides(*p, 0.5)),
            "the spline passes near {p:?}"
        );
    }
    assert!(curve.curve.eval(curve.t1).coincides(fit[2], SOLVED));
}

#[test]
fn what_lies_in_a_plane_is_refused_in_a_spatial_sketch() {
    let (s, c) = build(&two_lines());
    let circle = [SketchEdit::AddEntity {
        geometry: EntityGeometry::Circle(CircleEntity {
            center: created(0, 0),
            radius: 3.0,
        }),
        construction: false,
    }];
    let mut with_point = vec![SketchEdit::AddPoint { position: Vec3::X }];
    with_point.extend(circle);
    assert!(matches!(
        spatial().edit(&with_point),
        Err(SketchError::PlanarOnly(Some(_)))
    ));
    let shape = SketchEdit::AddShape {
        shape: Shape::Circle {
            center: SketchRef::Name(c[0][0].clone()),
            on: Vec3::new(5.0, 2.0, 3.0),
        },
        construction: false,
    };
    assert_eq!(s.edit(&[shape]).err(), Some(SketchError::PlanarOnly(None)));
    assert_eq!(s.regions().map(|r| r.len()), Ok(0));
}

#[test]
fn lines_of_a_spatial_sketch_chain_into_a_path_in_space() {
    let mut edits = line_edits(0, Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0));
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(10.0, 0.0, 8.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(1, 0),
            end: created(3, 0),
        }),
        construction: false,
    });
    let (s, c) = build(&edits);
    let paths = s
        .paths(&[entity_id(&s, &c[2][0]), entity_id(&s, &c[4][0])])
        .expect("two lines at a common point are a chain");
    assert_eq!(paths.len(), 1);
    let last = paths[0].chain.pieces().last().expect("a piece");
    assert!(last.end().coincides(Vec3::new(10.0, 0.0, 8.0), SOLVED));
}

/// A point on the circle of radius 5 about (1, 2, 3) in the plane with the normal (0, 1, 1) / √2, at the angle `phi`
/// from its x axis (1, 0, 0).
fn on_tilted_circle(phi: f64) -> Vec3 {
    let center = Vec3::new(1.0, 2.0, 3.0);
    let v = Vec3::new(0.0, 1.0, -1.0) * (1.0 / pm_numerics::sqrt(2.0));
    center + (Vec3::X * pm_numerics::cos(phi) + v * pm_numerics::sin(phi)) * 5.0
}

/// The edits of an arc on the tilted circle from the angle `from` to `to` (its centre, start, middle and end, then
/// the arc), offset by `first`; `start` an existing point to start at instead of a new one.
fn tilted_arc_edits(first: usize, from: f64, to: f64, start: Option<SketchRef>) -> Vec<SketchEdit> {
    let mut edits = vec![SketchEdit::AddPoint {
        position: Vec3::new(1.0, 2.0, 3.0),
    }];
    let start = start.unwrap_or_else(|| {
        edits.push(SketchEdit::AddPoint {
            position: on_tilted_circle(from),
        });
        created(first + 1, 0)
    });
    let k = first + edits.len();
    edits.push(SketchEdit::AddPoint {
        position: on_tilted_circle((from + to) / 2.0),
    });
    edits.push(SketchEdit::AddPoint {
        position: on_tilted_circle(to),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(crate::entity::ArcEntity {
            center: created(first, 0),
            start,
            mid: created(k, 0),
            end: created(k + 1, 0),
        }),
        construction: false,
    });
    edits
}

/// The centre, start, middle and end of an arc.
fn arc_points(s: &Sketch, arc: &Name) -> [Vec3; 4] {
    let EntityGeometry::Arc(a) = &s.entity(entity_id(s, arc)).geometry else {
        panic!("{} is an arc", arc.to_text());
    };
    [a.center, a.start, a.mid, a.end].map(|p| s.point(p).position)
}

/// The unit normal of the plane of an arc, about which it runs counterclockwise.
fn arc_normal(s: &Sketch, arc: &Name) -> Vec3 {
    let [_, start, mid, end] = arc_points(s, arc);
    let n = (mid - start).cross(end - start);
    n * (1.0 / n.length())
}

/// The unit tangent of an arc at its point `p`, in its sense.
fn arc_tangent(s: &Sketch, arc: &Name, p: Vec3) -> Vec3 {
    let t = arc_normal(s, arc).cross(p - arc_points(s, arc)[0]);
    t * (1.0 / t.length())
}

#[test]
fn an_arc_in_space_has_eight_degrees_of_freedom_and_its_curve_in_its_plane() {
    let (s, c) = build(&tilted_arc_edits(0, 0.0, 2.0, None));
    assert_eq!(s.analysis().degrees_of_freedom, 4 * 3 - 4);
    let curve = s
        .entity_curve(entity_id(&s, &c[4][0]))
        .expect("a valid curve")
        .expect("an arc has a curve");
    let [_, start, mid, end] = arc_points(&s, &c[4][0]);
    assert!(curve.curve.eval(curve.t0).coincides(start, SOLVED));
    assert!(curve.curve.eval((curve.t0 + curve.t1) / 2.0).coincides(mid, SOLVED));
    assert!(curve.curve.eval(curve.t1).coincides(end, SOLVED));
    assert!((curve.t1 - curve.t0 - 2.0).abs() < 1e-9);
}

#[test]
fn a_centre_off_the_plane_of_its_arc_is_pulled_into_it() {
    let mut edits = tilted_arc_edits(0, 0.0, 2.0, None);
    edits[0] = SketchEdit::AddPoint {
        position: Vec3::new(1.5, 2.6, 3.4),
    };
    let (s, c) = build(&edits);
    let [center, start, mid, end] = arc_points(&s, &c[4][0]);
    let n = arc_normal(&s, &c[4][0]);
    assert!((center - start).dot(n).abs() < SOLVED);
    for p in [mid, end] {
        assert!(((p - center).length() - (start - center).length()).abs() < SOLVED);
    }
}

#[test]
fn a_line_tangent_to_an_arc_in_space_takes_two_rows_and_lies_in_its_plane() {
    let mut edits = tilted_arc_edits(0, 0.0, 2.0, None);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(4.0, -6.0, 9.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(1, 0),
            end: created(5, 0),
        }),
        construction: false,
    });
    edits.push(condition(G::Tangent {
        curve_a: created(6, 0),
        curve_b: created(4, 0),
    }));
    let (s, c) = build(&edits);
    assert_eq!(s.analysis().degrees_of_freedom, 8 + 3 - 2);
    let d = direction(&s, &c[6][0]);
    let start = arc_points(&s, &c[4][0])[1];
    assert!(d.cross(arc_tangent(&s, &c[4][0], start)).length() / d.length() < SOLVED);
}

#[test]
fn arcs_tangent_in_space_take_two_rows_and_curvature_continuous_ones_four() {
    // A second arc from the start (6, 2, 3) of the first, a quarter of the circle of radius 4 about (6, -2, 3) in the
    // plane z = 3, which is not the plane of the first.
    let mut edits = tilted_arc_edits(0, 0.0, 2.0, None);
    let half = 4.0 / pm_numerics::sqrt(2.0);
    edits.extend([
        SketchEdit::AddPoint {
            position: Vec3::new(6.0, -2.0, 3.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(6.0 + half, -2.0 + half, 3.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(10.0, -2.0, 3.0),
        },
    ]);
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(crate::entity::ArcEntity {
            center: created(5, 0),
            start: created(1, 0),
            mid: created(6, 0),
            end: created(7, 0),
        }),
        construction: false,
    });
    let first = spatial()
        .edit(&edits)
        .expect("two arcs")
        .0
        .analysis()
        .degrees_of_freedom;
    assert_eq!(first, 8 + 8 - 3);
    for (constraint, rows) in [
        (
            G::Tangent {
                curve_a: created(4, 0),
                curve_b: created(8, 0),
            },
            2,
        ),
        (
            G::CurvatureContinuous {
                curve_a: created(4, 0),
                curve_b: created(8, 0),
            },
            4,
        ),
    ] {
        let mut with = edits.clone();
        with.push(condition(constraint));
        let (s, c) = build(&with);
        assert_eq!(s.analysis().degrees_of_freedom, first - rows);
        let common = arc_points(&s, &c[4][0])[1];
        let (ta, tb) = (arc_tangent(&s, &c[4][0], common), arc_tangent(&s, &c[8][0], common));
        assert!(ta.cross(tb).length() < 1e-6, "{ta:?} and {tb:?}");
    }
}

#[test]
fn a_point_on_an_arc_in_space_takes_two_rows() {
    let mut edits = tilted_arc_edits(0, 0.0, 2.0, None);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(2.0, 9.0, 9.0),
    });
    edits.push(condition(G::PointOnCurve {
        point: created(5, 0),
        curve: created(4, 0),
    }));
    let (s, c) = build(&edits);
    assert_eq!(s.analysis().degrees_of_freedom, 8 + 3 - 2);
    let [center, start, ..] = arc_points(&s, &c[4][0]);
    let p = position(&s, &c[5][0]);
    assert!(((p - center).length() - (start - center).length()).abs() < SOLVED);
    assert!((p - center).dot(arc_normal(&s, &c[4][0])).abs() < SOLVED);
}

#[test]
fn the_radius_and_the_opening_of_an_arc_in_space_are_held() {
    for opening in [2.0 * PI / 3.0, 4.0 * PI / 3.0] {
        let mut edits = tilted_arc_edits(0, 0.0, 2.0, None);
        edits.push(dimension(V::Radius {
            circle: created(4, 0),
            value: 4.0,
        }));
        edits.push(dimension(V::ArcAngle {
            arc: created(4, 0),
            value: opening,
        }));
        let (s, c) = build(&edits);
        assert_eq!(s.analysis().degrees_of_freedom, 8 - 2);
        let [center, start, _, end] = arc_points(&s, &c[4][0]);
        assert!(((start - center).length() - 4.0).abs() < SOLVED);
        let curve = s
            .entity_curve(entity_id(&s, &c[4][0]))
            .expect("a valid curve")
            .expect("an arc has a curve");
        assert!(
            (curve.t1 - curve.t0 - opening).abs() < 1e-6,
            "{} against {opening}",
            curve.t1 - curve.t0
        );
        assert!(curve.curve.eval(curve.t1).coincides(end, SOLVED));
    }
}

#[test]
fn an_arc_in_space_is_tangent_only_at_an_end_it_shares() {
    let mut edits = tilted_arc_edits(0, 0.0, 2.0, None);
    edits.extend(line_edits(5, Vec3::new(4.0, -6.0, 9.0), Vec3::new(9.0, -6.0, 9.0)));
    let (sketch, made) = spatial().edit(&edits).expect("two curves that do not meet");
    let [line, arc] = [&made[7][0], &made[4][0]];
    let tangent = condition(G::Tangent {
        curve_a: SketchRef::Name(line.clone()),
        curve_b: SketchRef::Name(arc.clone()),
    });
    let refused = SketchError::NoSharedEnd {
        a: line.clone(),
        b: arc.clone(),
    };
    assert_eq!(sketch.edit(&[tangent]).err(), Some(refused));
}

#[test]
fn a_spline_that_ends_inside_an_arc_in_space_is_refused_with_both_and_not_with_its_leg() {
    let mut edits = tilted_arc_edits(0, 0.0, 2.0, None);
    let through = [
        on_tilted_circle(0.5),
        Vec3::new(20.0, 3.0, 9.0),
        Vec3::new(30.0, -4.0, 2.0),
    ];
    edits.extend(through.map(|position| SketchEdit::AddPoint { position }));
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (5..8).map(|edit| created(edit, 0)).collect(),
            ends: CubicEnds::Open([None, None]),
            nodes: None,
        }),
        construction: false,
    });
    let (sketch, made) = spatial().edit(&edits).expect("a spline from a place of the arc");
    let [spline, arc] = [&made[8][0], &made[4][0]];
    for (a, b) in [(spline, arc), (arc, spline)] {
        let tangent = condition(G::Tangent {
            curve_a: SketchRef::Name(a.clone()),
            curve_b: SketchRef::Name(b.clone()),
        });
        let refused = SketchError::NoSharedEnd {
            a: a.clone(),
            b: b.clone(),
        };
        assert_eq!(sketch.edit(&[tangent]).err(), Some(refused));
    }
}

#[test]
fn along_z_takes_the_two_coordinates_across_and_the_distance_in_z_one() {
    for (constraint, rows) in [
        (condition(G::DepthLine { line: FIRST }), 2),
        (
            condition(G::DepthPoints {
                a: created(0, 0),
                b: created(3, 0),
            }),
            2,
        ),
        (
            dimension(V::DepthDistance {
                a: created(0, 0),
                b: created(1, 0),
                value: 6.0,
            }),
            1,
        ),
    ] {
        let mut edits = two_lines();
        edits.push(constraint.clone());
        let (s, c) = build(&edits);
        assert_eq!(s.analysis().degrees_of_freedom, 12 - rows);
        let (a, b, d) = (position(&s, &c[0][0]), position(&s, &c[3][0]), direction(&s, &c[2][0]));
        match constraint {
            SketchEdit::AddConstraint {
                constraint: crate::constraint::Constraint::Geometric(G::DepthLine { .. }),
            } => assert!(d.cross(Vec3::Z).length() < SOLVED),
            SketchEdit::AddConstraint {
                constraint: crate::constraint::Constraint::Geometric(G::DepthPoints { .. }),
            } => assert!((a.x - b.x).abs() < SOLVED && (a.y - b.y).abs() < SOLVED),
            _ => assert!((d.z.abs() - 6.0).abs() < SOLVED),
        }
    }
}

#[test]
fn along_z_is_refused_in_a_planar_sketch() {
    let mut edits = crate::test_support::line_edits(0, 1.0, 2.0, 4.0, 3.0);
    edits.push(condition(G::DepthLine { line: created(2, 0) }));
    assert!(matches!(
        crate::test_support::empty().edit(&edits),
        Err(SketchError::SpatialOnly(_))
    ));
}

#[test]
fn the_content_of_a_spatial_sketch_keeps_its_space_and_its_heights() {
    let (s, c) = build(&two_lines());
    let again = Sketch::from_content(sketch_name(), ground(), s.content()).expect("the content builds");
    assert_eq!(again.space(), SketchSpace::Spatial);
    assert!(position(&again, &c[1][0]).coincides(Vec3::new(4.0, 3.0, 7.0), SOLVED));
}

#[test]
fn a_line_in_space_offers_its_length_and_its_distances_in_x_y_and_z() {
    let (s, c) = build(&two_lines());
    let candidates = s.dimension_candidates(&[c[2][0].clone()]).expect("known");
    let values: Vec<f64> = candidates.iter().map(|d| d.measured.value).collect();
    // From (1, 2, 3) to (4, 3, 7): aligned √26, then 3, 1 and 4.
    assert_eq!(values.len(), 4);
    assert!((values[0] - pm_numerics::sqrt(26.0)).abs() < SOLVED);
    assert_eq!(&values[1..], &[3.0, 1.0, 4.0]);
    let crate::dimension::DimensionGeometry::Linear { a, b, axis } = candidates[3].measured.geometry else {
        panic!("a distance");
    };
    assert_eq!(
        (a, b, axis),
        (Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 3.0, 7.0), Some(Vec3::Z))
    );
}

#[test]
fn skew_lines_measure_their_angle_unsigned_at_the_middle_between_their_nearest_points() {
    let mut edits = line_edits(0, Vec3::new(0.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 0.0));
    edits.extend(line_edits(3, Vec3::new(2.0, -1.0, 6.0), Vec3::new(2.0, 3.0, 6.0)));
    let (s, c) = build(&edits);
    let candidates = s
        .dimension_candidates(&[c[2][0].clone(), c[5][0].clone()])
        .expect("known");
    let crate::dimension::DimensionGeometry::Angular {
        vertex,
        from,
        sweep,
        normal,
    } = candidates[0].measured.geometry
    else {
        panic!("an angle");
    };
    assert!((candidates[0].measured.value - PI / 2.0).abs() < SOLVED);
    assert!(vertex.coincides(Vec3::new(2.0, 0.0, 3.0), SOLVED), "{vertex:?}");
    assert_eq!(from, Vec3::X);
    assert!(
        (sweep - PI / 2.0).abs() < SOLVED && normal.coincides(Vec3::Z, SOLVED),
        "{sweep} {normal:?}"
    );
}

#[test]
fn an_arc_in_space_measures_its_opening_about_its_normal_and_its_radius_in_its_plane() {
    let (s, c) = build(&tilted_arc_edits(0, 0.0, 2.0, None));
    let candidates = s.dimension_candidates(&[c[4][0].clone()]).expect("known");
    let normal = arc_normal(&s, &c[4][0]);
    let crate::dimension::DimensionGeometry::Radial { normal: across, .. } = candidates[0].measured.geometry else {
        panic!("a radius");
    };
    assert!(across.coincides(normal, SOLVED));
    let crate::dimension::DimensionGeometry::Angular {
        vertex,
        sweep,
        normal: about,
        ..
    } = candidates[2].measured.geometry
    else {
        panic!("an opening");
    };
    assert!((candidates[2].measured.value - 2.0).abs() < SOLVED && (sweep - 2.0).abs() < SOLVED);
    assert!(about.coincides(normal, SOLVED) && vertex.coincides(Vec3::new(1.0, 2.0, 3.0), SOLVED));
}

#[test]
fn a_path_of_a_spatial_sketch_carries_the_plane_of_each_piece_and_none_for_a_spline_in_space() {
    // A line up along z, and from its end a spline through three points in the plane x = 0, then one off it.
    let spline_on = |last: Vec3| {
        let mut edits = line_edits(0, Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0));
        edits.extend(
            [Vec3::new(0.0, 3.0, 6.0), Vec3::new(0.0, 6.0, 5.0), last]
                .map(|position| SketchEdit::AddPoint { position }),
        );
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: vec![created(1, 0), created(3, 0), created(4, 0), created(5, 0)],
                ends: CubicEnds::Open([None, None]),
                nodes: None,
            }),
            construction: false,
        });
        let (s, c) = build(&edits);
        let entities = [entity_id(&s, &c[2][0]), entity_id(&s, &c[6][0])];
        s.path(&entities).expect("one chain").directions
    };
    let [line, flat] = spline_on(Vec3::new(0.0, 9.0, 7.0))[..] else {
        panic!("two pieces");
    };
    let line = line.expect("a line lies in planes");
    assert!(
        line.dot(Vec3::Z).abs() < 1e-12 && (line.length() - 1.0).abs() < 1e-12,
        "{line:?}"
    );
    let flat = flat.expect("the spline lies in the plane x = 0");
    assert!(flat.cross(Vec3::X).length() < 1e-12, "{flat:?}");
    assert_eq!(
        spline_on(Vec3::new(2.0, 9.0, 7.0))[1],
        None,
        "a spline in space lies in no plane"
    );
}

#[test]
fn a_spatial_sketch_has_the_planes_of_its_frame_which_stay_and_are_not_added() {
    let s = spatial();
    for plane in crate::FramePlane::ALL {
        let id = s.frame_plane(plane);
        assert_eq!(s.entity(id).name, Sketch::frame_plane_name(&sketch_name(), plane));
        let EntityGeometry::FixedPlane(p) = s.entity(id).geometry else {
            panic!("a plane of the frame is a fixed plane");
        };
        assert_eq!((p.origin, p.normal), (Vec3::ZERO, plane.normal()));
        let removed = s.edit(&[SketchEdit::RemoveEntity {
            entity: SketchRef::Name(s.entity(id).name.clone()),
        }]);
        assert_eq!(removed.err(), Some(SketchError::Origin));
    }
    let added = s.edit(&[SketchEdit::AddEntity {
        geometry: EntityGeometry::FixedPlane(crate::FixedPlaneEntity {
            origin: Vec3::ZERO,
            normal: Vec3::Z,
        }),
        construction: false,
    }]);
    assert!(matches!(added, Err(SketchError::WrongEntityKind(_))), "{added:?}");
    // The content leaves them out, as the origin: the sketch made from it has them again.
    let (drawn, _) = build(&line_edits(0, Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 5.0, 6.0)));
    let content = drawn.content();
    assert_eq!(content.entities.len(), 1);
    let restored = Sketch::from_content(sketch_name(), ground(), content).expect("restores");
    assert_eq!(
        restored.entity(restored.frame_plane(crate::FramePlane::Zx)).name,
        Sketch::frame_plane_name(&sketch_name(), crate::FramePlane::Zx)
    );
}

#[test]
fn a_point_on_a_plane_takes_one_row_and_a_line_two() {
    let mut edits = line_edits(0, Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 5.0, 6.0));
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(7.0, -1.0, 2.0),
    });
    let (s, c) = build(&edits);
    let free = s.analysis().degrees_of_freedom;
    let plane = |s: &Sketch, p: crate::FramePlane| SketchRef::Name(s.entity(s.frame_plane(p)).name.clone());
    let (on, _) = s
        .edit(&[
            condition(G::PointOnPlane {
                point: SketchRef::Name(c[3][0].clone()),
                plane: plane(&s, crate::FramePlane::Yz),
            }),
            condition(G::LineOnPlane {
                line: SketchRef::Name(c[2][0].clone()),
                plane: plane(&s, crate::FramePlane::Xy),
            }),
        ])
        .expect("both relations solve");
    assert_eq!(on.analysis().degrees_of_freedom, free - 3);
    assert!(position(&on, &c[3][0]).x.abs() < SOLVED, "on x = 0");
    for end in [&c[0][0], &c[1][0]] {
        assert!(position(&on, end).z.abs() < SOLVED, "on z = 0");
    }
    // Only a plane takes a point.
    let wrong = s.edit(&[condition(G::PointOnPlane {
        point: SketchRef::Name(c[3][0].clone()),
        plane: SketchRef::Name(c[2][0].clone()),
    })]);
    assert!(matches!(wrong, Err(SketchError::WrongEntityKind(_))), "{wrong:?}");
}

#[test]
fn a_distance_from_a_line_is_measured_in_space_and_changes_nothing_when_it_is_added() {
    let mut edits = two_lines();
    // Beside the first line, above it, and on it: (1, 2, 3) + 2 · (3, 1, 4).
    let places = [
        Vec3::new(2.0, -7.0, 5.0),
        Vec3::new(4.0, 3.0, 20.0),
        Vec3::new(7.0, 4.0, 11.0),
    ];
    edits.extend(places.map(|position| SketchEdit::AddPoint { position }));
    let (s, c) = build(&edits);
    let line = &c[2][0];
    let along = direction(&s, line).normalized().expect("a line");
    for (k, place) in places.into_iter().enumerate() {
        let candidates = s
            .dimension_candidates(&[c[6 + k][0].clone(), line.clone()])
            .expect("known");
        let distance = (place - Vec3::new(1.0, 2.0, 3.0)).cross(along).length();
        if k == 2 {
            assert!(
                distance < SOLVED && candidates.is_empty(),
                "a point on the line has no distance to hold"
            );
            continue;
        }
        let [candidate] = &candidates[..] else {
            panic!("one distance: {candidates:?}")
        };
        assert!((candidate.measured.value - distance).abs() < SOLVED);
        let constraint = candidate.constraint.map(named, named);
        let (with, _) = s
            .edit(&[SketchEdit::AddConstraint { constraint }])
            .expect("holds already");
        assert!(position(&with, &c[6 + k][0]).dist(place) < SOLVED, "nothing moves");
    }
    // Of two parallel lines the distance is measured alike.
    let mut edits = line_edits(0, Vec3::ZERO, Vec3::new(3.0, 1.0, 4.0));
    let aside = Vec3::new(1.0, -3.0, 7.0);
    edits.extend(line_edits(3, aside, aside + Vec3::new(3.0, 1.0, 4.0)));
    let (s, c) = build(&edits);
    let candidates = s
        .dimension_candidates(&[c[2][0].clone(), c[5][0].clone()])
        .expect("known");
    let along = Vec3::new(3.0, 1.0, 4.0).normalized().expect("a direction");
    assert_eq!(candidates.len(), 1);
    assert!((candidates[0].measured.value - aside.cross(along).length()).abs() < SOLVED);
}

/// Whether `p` lies on the arc `name`: at its radius from the centre and in its plane.
fn is_on_arc(s: &Sketch, name: &Name, p: Vec3) -> bool {
    let curve = s.entity_curve(entity_id(s, name)).expect("an arc").expect("a curve");
    curve.curve.project(p, curve.t0, curve.t1).1 <= SOLVED
}

/// The edits of points at these positions.
fn points(at: &[Vec3]) -> Vec<SketchEdit> {
    at.iter().map(|&position| SketchEdit::AddPoint { position }).collect()
}

/// The edit that adds `shape`.
fn shaped(shape: Shape<SketchRef>) -> SketchEdit {
    SketchEdit::AddShape {
        shape,
        construction: false,
    }
}

/// The centre, the start, the middle and the end of an arc.
fn arc_of(s: &Sketch, name: &Name) -> [Vec3; 4] {
    let EntityGeometry::Arc(a) = &s.entity(entity_id(s, name)).geometry else {
        panic!("{} is an arc", name.to_text());
    };
    [a.center, a.start, a.mid, a.end].map(|p| s.point(p).position)
}

#[test]
fn an_arc_in_space_runs_through_three_places() {
    // On the circle about (1, 2, 3) of radius 5 in the plane across (1, 1, 1), from 0.3 to 4 rad.
    let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 1.0, 1.0), Vec3::X).expect("a frame");
    let on = |t: f64| frame.global(Vec3::new(5.0 * cos(t), 5.0 * sin(t), 0.0));
    let mut edits = points(&[on(0.3), on(4.0)]);
    edits.push(shaped(Shape::ArcThrough {
        start: created(0, 0),
        end: created(1, 0),
        through: on(1.0),
    }));
    let (s, c) = build(&edits);
    let [center, start, mid, end] = arc_of(&s, &c[2][0]);
    assert!(center.coincides(frame.origin(), SOLVED), "{center:?}");
    assert!(start.coincides(on(0.3), SOLVED) && end.coincides(on(4.0), SOLVED));
    assert!(mid.coincides(on(2.15), SOLVED), "{mid:?}");
    let straight = Shape::ArcThrough {
        start: named(&c[0][0]),
        end: named(&c[1][0]),
        through: on(0.3) * 2.0 - on(4.0),
    };
    assert_eq!(s.edit(&[shaped(straight)]).err(), Some(SketchError::NoShape));
}

#[test]
fn an_arc_in_space_leaves_its_start_along_its_tangent() {
    let (from, to, tangent) = (
        Vec3::new(1.0, 2.0, 3.0),
        Vec3::new(4.0, 8.0, 5.0),
        Vec3::new(0.0, 0.0, 2.0),
    );
    let mut edits = points(&[from, to]);
    let on = |tangent| {
        shaped(Shape::TangentArc {
            start: created(0, 0),
            end: created(1, 0),
            tangent,
        })
    };
    edits.push(on(tangent));
    let (s, c) = build(&edits);
    let [center, start, mid, end] = arc_of(&s, &c[2][0]);
    assert!(start.coincides(from, SOLVED) && end.coincides(to, SOLVED));
    assert!((start - center).dot(tangent).abs() <= SOLVED);
    // In the plane of the tangent and the chord, and off to the side of the tangent.
    let normal = tangent.cross(to - from).normalized().expect("a plane");
    assert!((center - from).dot(normal).abs() <= SOLVED && (mid - from).dot(normal).abs() <= SOLVED);
    assert!((mid - from).dot(tangent) > 0.0);
    edits[2] = on(to - from);
    assert_eq!(spatial().edit(&edits).err(), Some(SketchError::NoShape));
}

#[test]
fn an_arc_around_a_centre_in_space_lies_in_the_plane_nearest_to_the_one_it_is_drawn_in() {
    let around = |start: Vec3, counterclockwise: bool, normal: Vec3| {
        let mut edits = points(&[Vec3::new(10.0, 0.0, 0.0), start]);
        edits.push(shaped(Shape::CenterArc {
            center: created(0, 0),
            start: created(1, 0),
            towards: Vec3::new(10.0, 7.0, 0.0),
            end: None,
            counterclockwise,
            normal,
        }));
        spatial().edit(&edits)
    };
    // Its start lies above the plane z = 0, so the plane turns about the axis y.
    let start = Vec3::new(14.0, 0.0, 3.0);
    for (counterclockwise, side) in [(true, 1.0), (false, -1.0)] {
        let (s, c) = around(start, counterclockwise, Vec3::Z).expect("an arc");
        let [center, _, mid, end] = arc_of(&s, &c[2][0]);
        assert!(end.coincides(Vec3::new(10.0, 5.0, 0.0), SOLVED), "{end:?}");
        assert!(
            (mid - center).dot(end - center) * side > 0.0,
            "the short way counterclockwise"
        );
        // From below it is the other way around.
        let (below, c) = around(start, !counterclockwise, -Vec3::Z).expect("an arc");
        assert!(arc_of(&below, &c[2][0])[2].coincides(mid, SOLVED));
    }
    let upright = around(Vec3::new(10.0, 0.0, 6.0), true, Vec3::Z);
    assert_eq!(
        upright.err(),
        Some(SketchError::NoShape),
        "its start lies across the plane"
    );
}

/// An arc about (0, 0, 10) of radius 20 in a plane turned about the x axis by 0.6, over three quarters of the circle
/// from the x axis (edit 4), and the frame of its plane.
fn tilted_arc() -> (Vec<SketchEdit>, Frame) {
    let normal = Vec3::new(0.0, -sin(0.6), cos(0.6));
    let frame = Frame::new(Vec3::new(0.0, 0.0, 10.0), normal, Vec3::X).expect("a frame");
    let on = |t: f64| on_tilted(&frame, t);
    let mut edits = points(&[frame.origin(), on(0.0), on(0.75 * PI), on(1.5 * PI)]);
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(0, 0),
            start: created(1, 0),
            mid: created(2, 0),
            end: created(3, 0),
        }),
        construction: false,
    });
    (edits, frame)
}

/// The place at the angle `t` on the circle of [`tilted_arc`].
fn on_tilted(frame: &Frame, t: f64) -> Vec3 {
    frame.global(Vec3::new(20.0 * cos(t), 20.0 * sin(t), 0.0))
}

/// The edits of a line across the arc of [`tilted_arc`] at the angle `t`, along z.
fn across_tilted(first: usize, frame: &Frame, t: f64) -> Vec<SketchEdit> {
    let at = on_tilted(frame, t);
    line_edits(first, at - Vec3::Z * 5.0, at + Vec3::Z * 8.0)
}

/// Pulls the point `name` far aside in small steps and returns the sketch.
fn pulled_aside(s: &Sketch, name: &Name) -> Sketch {
    let from = position(s, name);
    (1..=20).fold(s.clone(), |s, k| {
        let to = from + Vec3::new(1.0, 0.7, -1.3) * f64::from(k);
        s.drag(name, Pointer::from(to)).expect("it is free")
    })
}

#[test]
fn a_line_and_an_arc_are_split_in_space_and_stay_on_their_carrier() {
    let (mut edits, frame) = tilted_arc();
    edits.extend(line_edits(5, Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 3.0, 7.0)));
    edits.push(SketchEdit::Split {
        entity: created(4, 0),
        at: SplitPlace::Nearest(on_tilted(&frame, 1.0)),
    });
    edits.push(SketchEdit::Split {
        entity: created(7, 0),
        at: SplitPlace::Nearest(Vec3::new(2.5, 2.5, 5.0)),
    });
    let (s, c) = build(&edits);
    let cut = position(&s, &c[8][2]);
    assert!(cut.coincides(on_tilted(&frame, 1.0), SOLVED), "{cut:?}");
    assert!(position(&s, &c[9][2]).coincides(Vec3::new(2.5, 2.5, 5.0), SOLVED));
    let dragged = pulled_aside(&pulled_aside(&s, &c[3][0]), &c[6][0]);
    let [a, b] = [0, 1].map(|piece| arc_of(&dragged, &c[8][piece]));
    let normal = |[_, start, mid, end]: [Vec3; 4]| (mid - start).cross(end - start).normalized().expect("an arc");
    assert!(normal(a).cross(normal(b)).length() <= SOLVED, "one plane");
    assert!(a[0].coincides(b[0], SOLVED) && (a[1].dist(a[0]) - b[1].dist(b[0])).abs() <= SOLVED);
    let [first, second] = [0, 1].map(|piece| direction(&dragged, &c[9][piece]).normalized().expect("a line"));
    assert!(first.cross(second).length() <= SOLVED, "one straight line");
}

#[test]
fn an_arc_is_trimmed_in_space_between_what_meets_it_and_its_pieces_stay_on_one_circle() {
    let (mut edits, frame) = tilted_arc();
    edits.extend(across_tilted(5, &frame, 1.0));
    edits.extend(across_tilted(8, &frame, 3.0));
    // One that is seen to cross it from above, but passes it 2 mm beside.
    let beside = on_tilted(&frame, 2.0) + Vec3::Z * 2.0;
    edits.extend(line_edits(11, beside, beside + Vec3::Z * 5.0));
    edits.push(SketchEdit::Trim {
        entity: created(4, 0),
        pick: on_tilted(&frame, 2.0),
    });
    let (s, c) = build(&edits);
    let arcs = s
        .entities()
        .filter(|(_, e)| matches!(e.geometry, EntityGeometry::Arc(_)))
        .count();
    assert_eq!(arcs, 2);
    let [first, second] = [0, 1].map(|piece| arc_of(&s, &c[14][piece]));
    assert!(first[1].coincides(on_tilted(&frame, 0.0), SOLVED) && first[3].coincides(on_tilted(&frame, 1.0), SOLVED));
    assert!(second[1].coincides(on_tilted(&frame, 3.0), SOLVED));
    assert!(second[3].coincides(on_tilted(&frame, 1.5 * PI), SOLVED));
    let dragged = pulled_aside(&s, &c[3][0]);
    let [center, start, mid, end] = arc_of(&dragged, &c[14][1]);
    let of = arc_of(&dragged, &c[14][0]);
    let normal = (of[2] - of[1]).cross(of[3] - of[1]).normalized().expect("an arc");
    for p in [start, mid, end] {
        assert!((p - center).dot(normal).abs() <= SOLVED, "in the plane of the first");
        assert!((p.dist(center) - of[1].dist(of[0])).abs() <= SOLVED, "of its radius");
    }
    let nothing = SketchEdit::Trim {
        entity: named(&c[13][0]),
        pick: beside,
    };
    assert!(matches!(s.edit(&[nothing]), Err(SketchError::NoIntersection(_))));
}

#[test]
fn a_line_and_an_arc_are_extended_in_space_to_what_they_meet_there() {
    let (mut edits, frame) = tilted_arc();
    edits.extend(across_tilted(5, &frame, 5.2));
    edits.push(SketchEdit::Extend {
        entity: created(4, 0),
        end: created(3, 0),
        target: created(7, 0),
    });
    // A line towards the first one, and one that misses it by 1 mm.
    let (to, along) = (on_tilted(&frame, 5.2) + Vec3::Z * 3.0, Vec3::new(1.0, 2.0, 0.5));
    edits.extend(line_edits(9, to - along * 6.0, to - along * 2.0));
    edits.push(SketchEdit::Extend {
        entity: created(11, 0),
        end: created(10, 0),
        target: created(7, 0),
    });
    let (s, c) = build(&edits);
    let [_, start, mid, end] = arc_of(&s, &c[4][0]);
    assert!(start.coincides(on_tilted(&frame, 0.0), SOLVED) && end.coincides(on_tilted(&frame, 5.2), SOLVED));
    assert!(mid.coincides(on_tilted(&frame, 2.6), SOLVED));
    assert!(is_on_arc(&s, &c[4][0], end));
    assert!(position(&s, &c[10][0]).coincides(to, SOLVED));
    let beside = Vec3::new(0.0, 0.0, 9.0);
    let mut misses = line_edits(0, to + beside - along * 6.0, to + beside - along * 2.0);
    misses.push(SketchEdit::Extend {
        entity: created(2, 0),
        end: created(1, 0),
        target: named(&c[7][0]),
    });
    assert!(matches!(s.edit(&misses), Err(SketchError::NoIntersection(_))));
}

#[test]
fn a_distance_from_a_line_that_no_length_of_it_meets_is_no_solution_with_a_line_of_none() {
    // A line up from the origin, as long as it likes, and a point beside it, 20 mm away along y and from the line.
    let mut edits = line_edits(0, Vec3::ZERO, Vec3::new(0.0, 0.0, 2.6));
    let (foot, line, beside) = (created(0, 0), created(2, 0), created(5, 0));
    let away = 20.0;
    edits.extend([
        condition(G::Fix { point: foot.clone() }),
        condition(G::DepthLine { line: line.clone() }),
        SketchEdit::AddPoint {
            position: Vec3::new(0.0, away, 0.0),
        },
        dimension(V::HorizontalDistance {
            a: foot.clone(),
            b: beside.clone(),
            value: 0.0,
        }),
        dimension(V::DepthDistance {
            a: foot.clone(),
            b: beside.clone(),
            value: 0.0,
        }),
        dimension(V::VerticalDistance {
            a: foot,
            b: beside.clone(),
            value: away,
        }),
        dimension(V::PointLineDistance {
            point: beside,
            line,
            value: away,
        }),
    ]);
    let (s, names) = build(&edits);
    let (line, along_y) = (&names[2][0], &names[8][0]);
    // From 1 mm to 41 mm, past the one value that is possible.
    for step in 0..=160 {
        let value = 1.0 + 0.25 * f64::from(step);
        match s.solved_with_values(&[(along_y.clone(), value)]) {
            Ok(solved) => {
                assert!((value - away).abs() < 1e-6, "{value} is taken");
                assert!(direction(&solved, line).length() > 1.0, "the line keeps a length");
            }
            Err(error) => assert!((value - away).abs() > 1e-6, "the possible one is refused: {error:?}"),
        }
    }
}
