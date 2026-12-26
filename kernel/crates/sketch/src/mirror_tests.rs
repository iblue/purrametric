//! Tests of the mirror: the image of every kind of entity against the reflection of its curve, what is shared and what
//! is not made again, how the image follows, and what has no image.

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{CubicEnds, CurveEval, Ellipse, Frame};
use pm_naming::{Name, Token};
use pm_numerics::{CONSTRAINT_RESOLUTION, LINEAR_RESOLUTION, Vec3, sin_cos, sqrt};

use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{
    ControlPointSplineEntity, EllipseEntity, EntityGeometry, FixedCurveEntity, InterpolatingSplineEntity, LineEntity,
};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;
use crate::test_support::{
    Nowhere, SOLVED, arc, circle, constrain, empty, entities, entity, fix, ground, line, model, named, of_every_kind,
    point, projected, sample_text, sketch_name, with_model,
};
use crate::text::TextEntity;

/// A construction line from (x0, y0) to (x1, y1), held at both ends: what is mirrored at.
fn axis(s: &mut Sketch, (x0, y0): (f64, f64), (x1, y1): (f64, f64)) -> EntityId {
    let (start, end) = (point(s, x0, y0), point(s, x1, y1));
    fix(s, start);
    fix(s, end);
    let name = s.new_entity_name(Token::Line);
    s.insert_entity(name, EntityGeometry::Line(LineEntity { start, end }), true)
}

/// The axis x = 0.
fn upright(s: &mut Sketch) -> EntityId {
    axis(s, (0.0, -60.0), (0.0, 60.0))
}

/// The edit that mirrors `sources` at `line`, by name.
fn mirror(s: &Sketch, sources: &[EntityId], line: EntityId) -> SketchEdit {
    SketchEdit::Mirror {
        entities: sources.iter().map(|&e| named(&s.entity(e).name)).collect(),
        line: named(&s.entity(line).name),
    }
}

/// The sketch solved, then mirrored: before, after, and the names the mirror created.
fn mirrored(s: &Sketch, sources: &[EntityId], line: EntityId) -> (Sketch, Sketch, Vec<Name>) {
    let (before, _) = s.edit(&[]).expect("the sketch solves");
    let (after, mut created) = before
        .edit(&[mirror(&before, sources, line)])
        .expect("the sources are mirrored");
    (before, after, created.remove(0))
}

/// The constraints among `names`.
fn relations(s: &Sketch, names: &[Name]) -> Vec<Constraint<SketchPointId, EntityId>> {
    names
        .iter()
        .filter_map(|n| s.constraint_id(n).ok())
        .map(|c| s.constraint(c).constraint.clone())
        .collect()
}

/// The place mirrored at x = 0.
fn at_x(p: Vec3) -> Vec3 {
    Vec3::new(-p.x, p.y, 0.0)
}

/// Checks that the curve of `image` is the curve of `source` mirrored at x = 0, at places along both.
fn assert_mirrored(s: &Sketch, source: EntityId, image: EntityId, tolerance: f64) {
    let curve = |e: EntityId| s.entity_curve(e).expect("valid").expect("a curve");
    let (a, b) = (curve(source), curve(image));
    for k in 0..=16 {
        let t = a.t0 + (a.t1 - a.t0) * f64::from(k) / 16.0;
        let place = at_x(a.curve.eval(t));
        let off = [b.t0, b.t1]
            .iter()
            .map(|&t| b.curve.eval(t).dist(place))
            .chain((0..=2000).map(|i| {
                let t = b.t0 + (b.t1 - b.t0) * f64::from(i) / 2000.0;
                b.curve.eval(t).dist(place)
            }))
            .fold(f64::INFINITY, f64::min);
        assert!(
            off < tolerance,
            "{:?}: the place {k} lies {off} off the image",
            s.entity(source).name
        );
    }
}

/// How close the places compared along a curve lie to each other at least: a two thousandth of the longest curve of the
/// tests (90 mm), halved.
const ALONG: f64 = 0.03;

#[test]
fn every_kind_its_points_define_has_its_image_with_the_freedom_of_the_source_alone() {
    let mut s = empty();
    let line = upright(&mut s);
    let kinds = of_every_kind(&mut s);
    for construction in [false, true] {
        for &(kind, source) in &kinds {
            let (_, after, names) = mirrored(&s, &[source], line);
            let image = entities(&after, &names)[0];
            assert_eq!(
                after.entity(image).geometry.token(),
                after.entity(source).geometry.token(),
                "{kind}"
            );
            assert_eq!(
                after.entity(image).construction,
                after.entity(source).construction,
                "{kind}"
            );
            if kind != "point" {
                assert_mirrored(&after, source, image, ALONG);
            }
            let freedom = |s: &Sketch| s.analysis().degrees_of_freedom;
            assert_eq!(freedom(&after), freedom(&s.edit(&[]).expect("solves").0), "{kind}");
            // The first point of the source dragged: its image follows.
            let moved = after.entity(source).geometry.points()[0];
            let target = after.point(moved).position + Vec3::new(1.5, -0.7, 0.0);
            let dragged = after.drag(&after.point(moved).name, target).expect("drags");
            for (p, q) in after
                .entity(source)
                .geometry
                .points()
                .into_iter()
                .zip(after.entity(image).geometry.points())
            {
                let (p, q) = (dragged.point(p).position, dragged.point(q).position);
                assert!(at_x(p).dist(q) < CONSTRAINT_RESOLUTION, "{kind}: {p:?} against {q:?}");
            }
            if kind != "point" {
                assert_mirrored(&dragged, source, image, ALONG);
            }
        }
        if !construction {
            // The same with construction geometry, which stays construction geometry.
            let content = s.content();
            let mut content = content;
            for e in &mut content.entities {
                e.construction = true;
            }
            s = Sketch::from_content(sketch_name(), ground(), content).expect("builds");
        }
    }
}

#[test]
fn an_image_keeps_the_knots_the_nodes_and_the_handles_of_its_spline() {
    let mut s = empty();
    let line = upright(&mut s);
    let kinds = of_every_kind(&mut s);
    let of = |kind: &str| kinds.iter().find(|(k, _)| *k == kind).expect("made").1;
    let (_, after, names) = mirrored(&s, &[of("spline through points")], line);
    let made = entities(&after, &names);
    assert_eq!(made.len(), 2, "the spline and the leg of its handle");
    let EntityGeometry::InterpolatingSpline(image) = &after.entity(made[0]).geometry else {
        panic!("a spline through points");
    };
    assert_eq!(image.nodes, Some(vec![0.0, 0.3, 0.8, 1.0]));
    let [Some(&handle), None] = image.handles() else {
        panic!("a handle at the start alone");
    };
    assert!(after.point(handle).position.dist(Vec3::new(-7.0, 45.0, 0.0)) < SOLVED);
    let (_, after, names) = mirrored(&s, &[of("spline by control points")], line);
    let made = entities(&after, &names);
    assert_eq!(made.len(), 6, "the spline and the five legs of its closed polygon");
    let EntityGeometry::ControlPointSpline(image) = &after.entity(made[0]).geometry else {
        panic!("a spline by control points");
    };
    assert_eq!((image.degree, image.closed), (3, true));
    assert_eq!(image.knots, Some(vec![0.0, 0.15, 0.4, 0.6, 0.85, 1.0]));
}

#[test]
fn a_spline_selected_with_its_legs_has_each_leg_of_its_image_once() {
    let mut s = empty();
    let line = upright(&mut s);
    let kinds = of_every_kind(&mut s);
    let spline = kinds.last().expect("the spline by control points").1;
    let polygon = s.entity(spline).geometry.leg_pairs();
    let mut sources = vec![spline];
    sources.extend(polygon.iter().map(|&pair| s.leg(pair).expect("a leg")));
    let (_, after, names) = mirrored(&s, &sources, line);
    assert_eq!(entities(&after, &names).len(), 6);
    let (_, alone, _) = mirrored(&s, &[spline], line);
    assert_eq!(after.entities().count(), alone.entities().count());
}

/// A cubic that ends at the origin along x with a leg of `leg`, bends away from the axis there by the control point
/// `beside` off the leg, and runs on with the same curvature in a second cubic: the sketch, the first cubic and its
/// legs, the last one, which is the axis, in front.
fn ends_along_the_axis(leg: f64, beside: f64) -> (Sketch, EntityId, Vec<EntityId>) {
    let mut s = empty();
    let end = point(&mut s, 0.0, 0.0);
    let [first, second] = [-1.0, 1.0].map(|side: f64| {
        let far = [(side * 30.0, 20.0), (side * 8.0, beside), (side * leg, 0.0)];
        let mut points: Vec<SketchPointId> = far.iter().map(|&(x, y)| point(&mut s, x, y)).collect();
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
    constrain(
        &mut s,
        Constraint::Geometric(G::CurvatureContinuous {
            curve_a: first,
            curve_b: second,
        }),
    );
    let mut legs = s.legs_of(first);
    legs.reverse();
    (s, first, legs)
}

#[test]
fn a_control_point_close_to_the_axis_is_not_pulled_onto_it() {
    /// Between what a relation holds and the linear resolution, in mm: an end this far off the axis is its own image.
    const BESIDE: f64 = 6e-6;
    const { assert!(BESIDE > CONSTRAINT_RESOLUTION && BESIDE < LINEAR_RESOLUTION) };
    let (s, spline, legs) = ends_along_the_axis(0.05, BESIDE);
    let control = s.entity(spline).geometry.points()[1];
    for sources in [vec![spline], [vec![spline], legs.clone()].concat(), vec![legs[1]]] {
        let (before, after, names) = mirrored(&s, &sources, legs[0]);
        for (id, p) in before.points() {
            assert!(
                p.position.dist(after.point(id).position) < LINEAR_RESOLUTION,
                "{}",
                p.name.to_text()
            );
        }
        let ties = relations(&after, &names);
        let tied = |c: &Constraint<SketchPointId, EntityId>| matches!(c, Constraint::Geometric(G::Symmetric { a, b, .. }) if *a == control && *b != control);
        assert_eq!(
            ties.iter().filter(|c| tied(c)).count(),
            1,
            "an image of its own: {ties:?}"
        );
    }
}

#[test]
fn a_spline_mirrored_at_an_inner_leg_of_its_own_stays_as_it_is() {
    let (mut s, spline, legs) = ends_along_the_axis(0.05, 0.0);
    // The end lies 5e-6 beside the line of the leg before the last one, which is 0.05 long.
    let points = s.entity(spline).geometry.points();
    s.set_position(points[1], Vec3::new(-0.1, 1e-5, 0.0));
    s.set_position(points[2], Vec3::new(-0.05, 7.5e-6, 0.0));
    let (before, after, _) = mirrored(&s, &[spline], legs[1]);
    for (id, p) in before.points() {
        let moved = p.position.dist(after.point(id).position);
        assert!(moved < LINEAR_RESOLUTION, "{} by {moved}", p.name.to_text());
    }
}

#[test]
fn a_control_point_on_the_axis_is_its_own_image_and_one_that_ends_a_line_within_the_linear_resolution() {
    let on_axis = |s: &Sketch, names: &[Name], point: SketchPointId| {
        let held = |c: &Constraint<SketchPointId, EntityId>| matches!(c, Constraint::Geometric(G::PointOnCurve { point: p, .. }) if *p == point);
        relations(s, names).iter().filter(|c| held(c)).count()
    };
    let (s, spline, legs) = ends_along_the_axis(5.0, 0.0);
    let control = s.entity(spline).geometry.points()[1];
    let (_, after, names) = mirrored(&s, &[spline], legs[0]);
    assert_eq!(on_axis(&after, &names, control), 1);

    let (mut s, spline, legs) = ends_along_the_axis(5.0, 6e-6);
    let control = s.entity(spline).geometry.points()[1];
    let far = point(&mut s, -10.0, 30.0);
    let wall = line(&mut s, control, far);
    let (_, after, names) = mirrored(&s, &[spline, wall], legs[0]);
    assert_eq!(on_axis(&after, &names, control), 1, "the line and its image meet there");
}

/// Half of a contour right of the axis x = 0 with both ends on it: (0, −10), (20, −10), (12, 15), (0, 15).
fn half_contour(s: &mut Sketch) -> (Vec<SketchPointId>, Vec<EntityId>) {
    let corners = [(0.0, -10.0), (20.0, -10.0), (12.0, 15.0), (0.0, 15.0)].map(|(x, y)| point(s, x, y));
    let lines = corners.windows(2).map(|w| line(s, w[0], w[1])).collect();
    (corners.to_vec(), lines)
}

#[test]
fn half_a_contour_and_its_image_close_and_bound_one_region() {
    let mut s = empty();
    let line = upright(&mut s);
    let (corners, sources) = half_contour(&mut s);
    let (before, after, names) = mirrored(&s, &sources, line);
    let made = entities(&after, &names);
    assert_eq!(made.len(), 3);
    // Two new points: the ends on the axis are shared, and the images of the shared corners are.
    assert_eq!(after.points().count(), before.points().count() + 2);
    for end in [corners[0], corners[3]] {
        assert_eq!(
            after.entities_on_point(end).len(),
            2,
            "an end is that of a source and of an image"
        );
    }
    let held = relations(&after, &names);
    let on_axis = held
        .iter()
        .filter(|c| matches!(c, Constraint::Geometric(G::PointOnCurve { .. })))
        .count();
    let ties = held
        .iter()
        .filter(|c| matches!(c, Constraint::Geometric(G::Symmetric { .. })))
        .count();
    assert_eq!((on_axis, ties, held.len()), (2, 2, 4));
    let regions = after.regions().expect("one contour");
    assert_eq!(regions.len(), 1);
    let area = regions[0].loops[0].signed_area().expect("converges");
    assert!((area - (20.0 + 12.0) * 25.0).abs() < 1e-6, "{area}");
    // The two ends lose the direction across the axis, and nothing else changes.
    let freedom = |s: &Sketch| s.analysis().degrees_of_freedom;
    assert_eq!(freedom(&after) + 2, freedom(&before));
    // Dragging the image moves the source.
    let corner = after.entity(made[1]).geometry.line().start;
    let dragged = after
        .drag(&after.point(corner).name, Vec3::new(-24.0, -12.0, 0.0))
        .expect("drags");
    let source = dragged.point(corners[1]).position;
    assert!(source.dist(Vec3::new(24.0, -12.0, 0.0)) < 0.01, "{source:?}");
    assert_eq!(dragged.regions().expect("one contour").len(), 1);
}

#[test]
fn the_order_of_the_selection_changes_nothing() {
    let mut s = empty();
    let line = upright(&mut s);
    let (_, mut sources) = half_contour(&mut s);
    let (_, one, names) = mirrored(&s, &sources, line);
    sources.reverse();
    sources.push(sources[0]);
    let (_, other, reversed) = mirrored(&s, &sources, line);
    assert_eq!(names, reversed);
    assert_eq!(one.content(), other.content());
}

#[test]
fn what_lies_symmetric_about_the_axis_is_related_and_not_doubled() {
    let mut s = empty();
    let axis = upright(&mut s);
    // A line across, a circle around a point of the axis, an arc over it, an ellipse, a spline and a line on it.
    let (a, b) = (point(&mut s, -8.0, 3.0), point(&mut s, 8.0, 3.0));
    let across = line(&mut s, a, b);
    let c = point(&mut s, 0.0, 20.0);
    let round = circle(&mut s, c, 5.0);
    let on_arc = [(0.0, -20.0), (6.0, -20.0), (0.0, -14.0), (-6.0, -20.0)];
    let [center, start, mid, end] = on_arc.map(|(x, y)| point(&mut s, x, y));
    let over = arc(&mut s, center, start, mid, end);
    let [center, major, minor] = [(0.0, 35.0), (0.0, 43.0), (4.0, 35.0)].map(|(x, y)| point(&mut s, x, y));
    let ellipse = entity(&mut s, EntityGeometry::Ellipse(EllipseEntity { center, major, minor }));
    let through = [(-9.0, -30.0), (-4.0, -34.0), (4.0, -34.0), (9.0, -30.0)].map(|(x, y)| point(&mut s, x, y));
    let spline = InterpolatingSplineEntity {
        points: through.to_vec(),
        ends: CubicEnds::Open([None, None]),
        nodes: None,
    };
    let spline = entity(&mut s, EntityGeometry::InterpolatingSpline(spline));
    let (d, e) = (point(&mut s, 0.0, -2.0), point(&mut s, 0.0, 10.0));
    let along = line(&mut s, d, e);
    let sources = [across, round, over, ellipse, spline, along, axis];
    let (before, after, names) = mirrored(&s, &sources, axis);
    assert_eq!(entities(&after, &names), Vec::new());
    assert_eq!(after.points().count(), before.points().count());
    let held = relations(&after, &names);
    let tied = |p: SketchPointId, q: SketchPointId| {
        held.iter().any(|h| {
            matches!(*h, Constraint::Geometric(G::Symmetric { a, b, line }) if line == axis && [(p, q), (q, p)].contains(&(a, b)))
        })
    };
    assert!(tied(a, b) && tied(start, end) && tied(through[0], through[3]) && tied(through[1], through[2]));
    let on = |p: SketchPointId| {
        held.iter().any(
            |h| matches!(*h, Constraint::Geometric(G::PointOnCurve { point, curve }) if point == p && curve == axis),
        )
    };
    assert!(
        [c, after.entity(over).geometry.arc().center, major, d, e]
            .into_iter()
            .all(on)
    );
    // Four pairs, and on the axis the three centres, the end of the ellipse on it and the ends of the line along it;
    // the ends of the axis itself and the middle of the arc need none.
    assert_eq!(held.len(), 4 + 3 + 1 + 2);
    assert!(!on(mid));
    // Mirrored one by one it is the same; the axis itself has everything already.
    let nothing = SketchError::AlreadyMirrored(before.entity(axis).name.clone());
    assert_eq!(before.edit(&[mirror(&before, &[axis], axis)]).err(), Some(nothing));
    for source in sources.into_iter().filter(|&source| source != axis) {
        let (_, one, names) = mirrored(&s, &[source], axis);
        assert_eq!(entities(&one, &names), Vec::new(), "{:?}", s.entity(source).name);
    }
}

#[test]
fn a_half_circle_on_the_axis_has_the_other_half_as_its_image() {
    let mut s = empty();
    let axis = upright(&mut s);
    let on_arc = [(0.0, 0.0), (0.0, -10.0), (10.0, 0.0), (0.0, 10.0)];
    let [center, start, mid, end] = on_arc.map(|(x, y)| point(&mut s, x, y));
    let half = arc(&mut s, center, start, mid, end);
    let (before, after, names) = mirrored(&s, &[half], axis);
    let made = entities(&after, &names);
    assert_eq!(made.len(), 1);
    // The centre and both ends are shared, only the middle is new, and it follows without a relation.
    assert_eq!(after.points().count(), before.points().count() + 1);
    assert_eq!(
        relations(&after, &names).len(),
        3,
        "the centre and the ends on the axis"
    );
    let middle = after.entity(made[0]).geometry.arc().mid;
    assert!(after.point(middle).position.dist(Vec3::new(-10.0, 0.0, 0.0)) < SOLVED);
    assert_eq!(after.regions().expect("a disc").len(), 1);
}

#[test]
fn an_arc_that_nearly_closes_about_the_axis_has_an_image_of_its_own() {
    // Arcs of radius 40 about a point of the axis with a gap of 0.07 rad, turned beside the axis step by step: the
    // image of each covers its gap, wherever that lies.
    let gap = 0.07;
    for turned in (2..20).map(|k| 0.07 * f64::from(k)) {
        let mut s = empty();
        let line = upright(&mut s);
        let at = |a: f64| {
            let (y, x) = sin_cos(a);
            (40.0 * x, 5.0 + 40.0 * y)
        };
        let places = [(0.0, 5.0), at(turned), at(turned + (TAU - gap) / 2.0), at(turned - gap)];
        let [center, start, mid, end] = places.map(|(x, y)| point(&mut s, x, y));
        let source = arc(&mut s, center, start, mid, end);
        let before = s.edit(&[]).expect("the sketch solves").0;
        let (after, created) = before
            .edit(&[mirror(&before, &[source], line)])
            .unwrap_or_else(|e| panic!("the arc turned by {turned} has an image: {e:?}"));
        let image = entities(&after, &created[0]);
        assert_eq!(image.len(), 1, "turned by {turned}");
        assert_mirrored(&after, source, image[0], SOLVED);
    }
}

#[test]
fn mirrored_again_nothing_is_made_and_what_was_added_hangs_on_the_image_that_is_there() {
    let mut s = empty();
    let axis = upright(&mut s);
    let (corners, mut sources) = half_contour(&mut s);
    let half = 5.0 * sqrt(0.5);
    let on_arc = [(40.0, 0.0), (45.0, 0.0), (40.0 + half, half), (40.0, 5.0)];
    let [center, start, mid, end] = on_arc.map(|(x, y)| point(&mut s, x, y));
    sources.push(arc(&mut s, center, start, mid, end));
    let c = point(&mut s, 30.0, 30.0);
    sources.push(circle(&mut s, c, 3.0));
    let (_, once, _) = mirrored(&s, &sources, axis);
    let nothing = SketchError::AlreadyMirrored(once.entity(axis).name.clone());
    assert_eq!(once.edit(&[mirror(&once, &sources, axis)]).err(), Some(nothing.clone()));
    // An entity that is its own image gets its relation, and has everything then.
    let mut about = once.clone();
    let on_axis = point(&mut about, 0.0, 50.0);
    let round = circle(&mut about, on_axis, 4.0);
    let (_, held, names) = mirrored(&about, &[round], axis);
    assert_eq!((entities(&held, &names).len(), relations(&held, &names).len()), (0, 1));
    assert_eq!(held.edit(&[mirror(&held, &[round], axis)]).err(), Some(nothing));
    // A line from a corner and one from the middle of the arc, mirrored alone.
    let mut more = once.clone();
    let far = point(&mut more, 33.0, -20.0);
    let added = [line(&mut more, corners[1], far), line(&mut more, mid, far)];
    let (_, after, names) = mirrored(&more, &added, axis);
    let made = entities(&after, &names);
    assert_eq!(made.len(), 2);
    let image_of = |p: SketchPointId| {
        after.constraints().find_map(|(_, k)| match k.constraint {
            Constraint::Geometric(G::Symmetric { a, b, .. }) if a == p => Some(b),
            _ => None,
        })
    };
    let first = after.entity(made[0]).geometry.line();
    assert_eq!(
        Some(first.start),
        image_of(corners[1]),
        "the corner of the image that was there"
    );
    let (middle, _) = after
        .entities()
        .filter_map(|(id, e)| match &e.geometry {
            EntityGeometry::Arc(a) if a.mid != mid => Some((a.mid, id)),
            _ => None,
        })
        .next()
        .expect("the image of the arc");
    // The arc is no source this time, so its middle is a point like any other.
    let second = after.entity(made[1]).geometry.line();
    assert!(after.point(second.start).position.dist(after.point(middle).position) < SOLVED);
    // Mirrored with the arc, the line starts on the middle of its image.
    let (_, with_arc, names) = mirrored(&more, &[added[1], sources[3]], axis);
    let made = entities(&with_arc, &names);
    assert_eq!(made.len(), 1);
    assert_eq!(with_arc.entity(made[0]).geometry.line().start, middle);
}

#[test]
fn an_oblique_axis_mirrors_as_well_and_another_axis_makes_another_image() {
    let mut s = empty();
    let oblique = axis(&mut s, (-10.0, -10.0), (30.0, 30.0));
    let upright = upright(&mut s);
    let (a, b) = (point(&mut s, 20.0, 5.0), point(&mut s, 28.0, 9.0));
    let source = line(&mut s, a, b);
    let (_, after, names) = mirrored(&s, &[source], oblique);
    let image = after.entity(entities(&after, &names)[0]).geometry.line();
    for (p, q) in [(a, image.start), (b, image.end)] {
        let (p, q) = (after.point(p).position, after.point(q).position);
        assert!(q.dist(Vec3::new(p.y, p.x, 0.0)) < SOLVED, "{p:?} against {q:?}");
    }
    let (_, both, names) = mirrored(&after, &[source], upright);
    assert_eq!(entities(&both, &names).len(), 1);
    assert_eq!(both.entities().count(), after.entities().count() + 1);
}

#[test]
fn a_source_and_an_axis_of_the_model_have_a_free_image_that_follows_the_model() {
    let (v, w) = (Vec3::new(10.0, 2.0, 0.0), Vec3::new(18.0, 9.0, 0.0));
    let (from, to) = (Vec3::new(0.0, -5.0, 0.0), Vec3::new(0.0, 40.0, 0.0));
    let (s, taken) = with_model(&[(1, v, w), (2, from, to)]);
    let (_, after, names) = mirrored(&s, &taken[..1], taken[1]);
    let image = entities(&after, &names)[0];
    assert!(!after.entity(image).is_taken(), "the image is of the sketch");
    let ends = |s: &Sketch| {
        let l = s.entity(image).geometry.line();
        [s.point(l.start).position, s.point(l.end).position]
    };
    let check = |s: &Sketch, expected: [Vec3; 2]| {
        for (at, expected) in ends(s).into_iter().zip(expected) {
            assert!(at.dist(expected) < CONSTRAINT_RESOLUTION, "{at:?} against {expected:?}");
        }
    };
    check(&after, [at_x(v), at_x(w)]);
    let changed = |lines: &[(u32, Vec3, Vec3)]| {
        after
            .with_derived(&[projected(lines)], &Nowhere)
            .expect("the sketch follows")
    };
    // Both moved by the same shift.
    let shift = Vec3::new(3.0, -4.0, 0.0);
    check(
        &changed(&[(1, v + shift, w + shift), (2, from + shift, to + shift)]),
        [at_x(v) + shift, at_x(w) + shift],
    );
    // Moved apart: the axis to x = −5 alone.
    let aside = Vec3::new(-5.0, 0.0, 0.0);
    check(
        &changed(&[(1, v, w), (2, from + aside, to + aside)]),
        [at_x(v) + aside * 2.0, at_x(w) + aside * 2.0],
    );
    // Both turned by a quarter about the origin: the axis then runs along y = 0.
    let turned = |p: Vec3| Vec3::new(-p.y, p.x, 0.0);
    check(
        &changed(&[(1, turned(v), turned(w)), (2, turned(from), turned(to))]),
        [turned(at_x(v)), turned(at_x(w))],
    );
}

#[test]
fn a_point_of_the_model_on_an_axis_of_the_model_is_held_there_and_leaving_it_is_reported() {
    let (v, w) = (Vec3::new(0.0, 10.0, 0.0), Vec3::new(18.0, 9.0, 0.0));
    let (from, to) = (Vec3::new(0.0, -5.0, 0.0), Vec3::new(0.0, 40.0, 0.0));
    let (s, taken) = with_model(&[(1, v, w), (2, from, to)]);
    let (_, after, names) = mirrored(&s, &taken[..1], taken[1]);
    let shared = after.entity(taken[0]).geometry.line().start;
    let image = entities(&after, &names)[0];
    assert_eq!(
        after.entity(image).geometry.line().start,
        shared,
        "the point on the axis is its own image"
    );
    let on = names
        .iter()
        .find(|n| {
            after.constraint_id(n).is_ok_and(|c| {
                matches!(after.constraint(c).constraint, Constraint::Geometric(G::PointOnCurve { point, .. }) if point == shared)
            })
        })
        .expect("a relation although neither moves in a solve");
    // Moved and turned with the axis it stays on it.
    let shift = Vec3::new(3.0, -4.0, 0.0);
    let turned = |p: Vec3| Vec3::new(-p.y, p.x, 0.0) + shift;
    let together = projected(&[(1, turned(v), turned(w)), (2, turned(from), turned(to))]);
    assert!(after.with_derived(&[together], &Nowhere).is_ok());
    // Off the axis there is no such image: the sketch says which relation the model contradicts.
    let apart = projected(&[(1, v + shift, w + shift), (2, from, to)]);
    let refused = after.with_derived(&[apart], &Nowhere).map(|_| ());
    assert_eq!(refused, Err(SketchError::Overconstrained(vec![on.clone()])));
}

#[test]
fn a_fixed_point_a_little_off_a_fixed_axis_cannot_be_held_there_and_is_refused() {
    let off = Vec3::X * (0.5 * LINEAR_RESOLUTION);
    let (from, to) = (Vec3::new(0.0, -5.0, 0.0), Vec3::new(0.0, 40.0, 0.0));
    let (s, taken) = with_model(&[(1, Vec3::Y * 10.0 + off, Vec3::new(18.0, 9.0, 0.0)), (2, from, to)]);
    let point = s.point(s.entity(taken[0]).geometry.line().start).name.clone();
    let refused = s.edit(&[mirror(&s, &taken[..1], taken[1])]).err();
    let entity = s.entity(taken[1]).name.clone();
    assert_eq!(refused, Some(SketchError::NotOnEntity { point, entity }));
}

#[test]
fn a_trimmed_image_keeps_following_its_source() {
    let mut s = empty();
    let axis = upright(&mut s);
    let (a, b) = (point(&mut s, 5.0, 0.0), point(&mut s, 40.0, 12.0));
    let source = line(&mut s, a, b);
    let (_, both, names) = mirrored(&s, &[source], axis);
    let image = both.entity(entities(&both, &names)[0]).name.clone();
    let mut cut = both.clone();
    let ends = [point(&mut cut, -20.0, -40.0), point(&mut cut, -20.0, 40.0)];
    for p in ends {
        fix(&mut cut, p);
    }
    line(&mut cut, ends[0], ends[1]);
    let (cut, _) = cut.edit(&[]).expect("solves");
    let trimmed = cut.trim(&image, Vec3::new(-35.0, 10.0, 0.0)).expect("trims");
    let freedom = |s: &Sketch| s.analysis().degrees_of_freedom;
    assert_eq!(
        freedom(&trimmed),
        freedom(&cut),
        "the piece has the direction of the image"
    );
    let dragged = trimmed
        .drag(&trimmed.point(b).name, Vec3::new(41.0, 25.0, 0.0))
        .expect("drags");
    let (piece, _) = dragged.entities().last().expect("the piece");
    let l = dragged.entity(piece).geometry.line();
    let along = |p: SketchPointId, q: SketchPointId| {
        let d = dragged.point(q).position - dragged.point(p).position;
        d * (1.0 / d.length())
    };
    let (source, piece) = (along(a, b), along(l.start, l.end));
    assert!(
        at_x(source).cross(piece).length() < 1e-6,
        "{source:?} against {piece:?}"
    );
}

#[test]
fn an_image_goes_along_when_the_end_of_its_source_is_extended_and_the_axis_stays() {
    let mut s = empty();
    // An axis at x = 0 that nothing holds, a line and an arc with their images.
    let ends = [point(&mut s, 0.0, -30.0), point(&mut s, 0.0, 30.0)];
    let mirrored_at = line(&mut s, ends[0], ends[1]);
    let [a, b, c, start, mid, end] = [
        (5.0, 0.0),
        (15.0, 4.0),
        (10.0, 20.0),
        (18.0, 20.0),
        (10.0 + 4.0 * sqrt(2.0), 20.0 + 4.0 * sqrt(2.0)),
        (10.0, 28.0),
    ]
    .map(|(x, y)| point(&mut s, x, y));
    let source = line(&mut s, a, b);
    let round = arc(&mut s, c, start, mid, end);
    let ends = [point(&mut s, 26.0, -10.0), point(&mut s, 12.0, 14.0)];
    let target = line(&mut s, ends[0], ends[1]);
    let (_, both, names) = mirrored(&s, &[source, round], mirrored_at);
    let images = entities(&both, &names);
    // The start of the arc runs clockwise into the target, or the end of the line runs on into it.
    for (entity, image, moved) in [(source, images[0], b), (round, images[1], start)] {
        let extended = both
            .extend(
                &both.entity(entity).name,
                &both.point(moved).name,
                &both.entity(target).name,
            )
            .expect("extends");
        let far = both.point(moved).position.dist(extended.point(moved).position);
        assert!(far > 1.0, "the end moves: {far}");
        assert_mirrored(&extended, entity, image, 1e-6);
        let went = [entity, image].map(|e| both.entity(e).geometry.points()).concat();
        for (id, p) in both.points().filter(|(id, _)| !went.contains(id)) {
            let now = extended.point(id).position;
            assert!(p.position.dist(now) < 1e-6, "{:?} went to {now:?}", p.name);
        }
    }
}

#[test]
fn a_deleted_image_leaves_nothing_behind() {
    let mut s = empty();
    let line = upright(&mut s);
    let kinds = of_every_kind(&mut s);
    let sources: Vec<EntityId> = kinds.iter().map(|&(_, e)| e).collect();
    let (before, after, names) = mirrored(&s, &sources, line);
    let gone: Vec<SketchEdit> = entities(&after, &names)
        .into_iter()
        // The legs go with their splines.
        .filter(|&e| !matches!(after.entity(e).geometry, EntityGeometry::Line(_)) || !after.entity(e).construction)
        .map(|e| SketchEdit::RemoveEntity {
            entity: named(&after.entity(e).name),
        })
        .collect();
    let (left, _) = after.edit(&gone).expect("deletes");
    let counts = |s: &Sketch| (s.points().count(), s.entities().count(), s.constraints().count());
    assert_eq!(counts(&left), counts(&before));
}

#[test]
fn what_has_no_image_is_refused_by_its_name() {
    let mut s = empty();
    let axis = upright(&mut s);
    let (origin, top) = (point(&mut s, 10.0, 0.0), point(&mut s, 10.0, 7.2));
    let content = sample_text("A");
    let text = entity(&mut s, EntityGeometry::Text(TextEntity { origin, top, content }));
    let frame = Frame::new(Vec3::new(30.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("a frame");
    let curve = pm_geometry::Curve::Ellipse(Ellipse::new(frame, 6.0, 3.0));
    let fixed = FixedCurveEntity {
        curve: Arc::new(curve),
        t0: 0.0,
        t1: std::f64::consts::TAU,
        ends: None,
        on_faces: None,
    };
    let fixed = entity(&mut s, EntityGeometry::FixedCurve(fixed));
    let (a, b) = (point(&mut s, 5.0, 1.0), point(&mut s, 25.0, 8.0));
    let fine = line(&mut s, a, b);
    let c = point(&mut s, 40.0, 40.0);
    let round = circle(&mut s, c, 4.0);
    let name = |e: EntityId| s.entity(e).name.clone();
    for without in [text, fixed] {
        let refused = s.edit(&[mirror(&s, &[fine, without], axis)]).err();
        assert_eq!(refused, Some(SketchError::NoImage(name(without))));
    }
    let refused = s.edit(&[mirror(&s, &[fine], round)]).err();
    assert_eq!(refused, Some(SketchError::WrongEntityKind(name(round))));
    // An object outside the sketch is taken in first, and a point is no entity.
    let outside = SketchEdit::Mirror {
        entities: vec![named(&name(fine)), named(&model(4))],
        line: named(&name(axis)),
    };
    assert_eq!(s.edit(&[outside]).err(), Some(SketchError::SourceOutside(model(4))));
    let bare = SketchEdit::Mirror {
        entities: vec![SketchRef::Name(s.point(a).name.clone())],
        line: named(&name(axis)),
    };
    let point_name = s.point(a).name.clone();
    assert_eq!(s.edit(&[bare]).err(), Some(SketchError::WrongEntityKind(point_name)));
}

#[test]
fn a_sketch_in_space_has_no_mirror() {
    let mut s = Sketch::new_spatial(sketch_name(), ground());
    let (a, b, c, d) = (
        point(&mut s, 0.0, 0.0),
        point(&mut s, 0.0, 10.0),
        point(&mut s, 5.0, 0.0),
        point(&mut s, 5.0, 8.0),
    );
    let (axis, source) = (line(&mut s, a, b), line(&mut s, c, d));
    let name = s.entity(axis).name.clone();
    let refused = s.edit(&[mirror(&s, &[source], axis)]).err();
    assert_eq!(refused, Some(SketchError::PlanarOnly(Some(name))));
}

#[test]
fn the_symmetry_at_a_line_is_a_reflection_in_the_plane_and_a_half_turn_in_space() {
    for (mut s, below) in [(empty(), 5.0), (Sketch::new_spatial(sketch_name(), ground()), -5.0)] {
        // The line x = 1; what is mirrored lies 5 above the plane, which the half turn takes below it.
        let (a, b) = (point(&mut s, 1.0, -3.0), point(&mut s, 1.0, 8.0));
        let across = line(&mut s, a, b);
        let symmetry = s.symmetry_at(across).expect("a line of length");
        let (place, image) = (Vec3::new(4.0, 2.0, 5.0), Vec3::new(-2.0, 2.0, below));
        assert!(symmetry.apply_point(place).dist(image) < 1e-12);
        let on = Vec3::new(1.0, 4.0, 0.0);
        assert!(symmetry.apply_point(on).dist(on) < 1e-12);
        let twice = symmetry.then(&symmetry);
        assert!(twice.apply_point(place).dist(place) < 1e-12);
        // Nothing to mirror at: a line of no length, and no line.
        s.set_position(b, Vec3::new(1.0, -3.0 + 0.5 * LINEAR_RESOLUTION, 0.0));
        assert_eq!(s.symmetry_at(across), None);
        let round = circle(&mut s, a, 2.0);
        assert_eq!(s.symmetry_at(round), None);
    }
}
