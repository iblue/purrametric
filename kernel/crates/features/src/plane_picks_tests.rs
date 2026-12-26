//! Tests of the planes picked objects determine: every row of the table of [`PlaneDefinition::of_picks`], that the
//! order of the picks changes only the side of the normal, that what makes no plane is left out, and where a plane and
//! its distance are drawn.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_analysis::{Element, Shape};
use pm_geometry::Curve;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Vec3, sqrt};

use crate::plane_tests::sketch_of_objects;
use crate::prelude::*;
use crate::tests::{Collect, block, circle, ellipse, extrude, face_reference, near, region_reference, sketch_on};
use crate::{
    AngleFrom, AxisChoice, BasePlane, Feature, Located, Part, PlaneChoice, PlaneDefinition, PlaneEntry, PlaneFeature,
    PlaneMiddle, PlanePick, PlanePlace, PointChoice, State,
};

/// The distance and the angle a way with a free number starts with in these tests.
const DISTANCE: f64 = 7.0;
const ANGLE: f64 = 1.25;

/// The ways to make a plane of `picks` in the state after the last feature of `part`.
fn ways(part: &Part, picks: &[PlanePick]) -> Vec<PlaneDefinition> {
    PlaneDefinition::of_picks(part.current(), picks, DISTANCE, ANGLE)
}

/// The picks of the objects of `references`.
fn picks(references: &[&Reference]) -> Vec<PlanePick> {
    references.iter().map(|&r| PlanePick::On(r.clone())).collect()
}

fn on_plane(reference: &Reference) -> PlaneChoice {
    PlaneChoice::On(reference.clone())
}

fn on_point(reference: &Reference) -> PointChoice {
    PointChoice::On(reference.clone())
}

/// The plane about `line` at `angle` from `from`.
fn about(line: &Reference, from: Option<AngleFrom>, angle: f64) -> PlaneDefinition {
    PlaneDefinition::AtAngle {
        line: AxisChoice::On(line.clone()),
        from,
        angle,
        reverse: false,
    }
}

fn normal_to_line(line: &Reference, point: &PointChoice) -> PlaneDefinition {
    PlaneDefinition::NormalToLine {
        line: line.clone(),
        point: point.clone(),
    }
}

fn of_curves(curves: &[&Reference]) -> PlaneDefinition {
    PlaneDefinition::OfCurves {
        curves: curves.iter().map(|&curve| curve.clone()).collect(),
    }
}

fn normal_to_curve(curve: &Reference, point: &PointChoice) -> PlaneDefinition {
    PlaneDefinition::NormalToCurve {
        curve: curve.clone(),
        point: point.clone(),
    }
}

/// Inserts the plane `definition` at the marker, regenerates it and returns its entry in the state.
fn inserted(part: &mut Part, definition: PlaneDefinition) -> PlaneEntry {
    let name = part.new_feature_name(Token::Plane);
    let at = part.insert(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)));
    part.regenerate(at).expect("a plane");
    part.current().plane(&name).expect("the plane").clone()
}

/// The reference to the plane `entry` in the state of `part`.
fn plane_reference(part: &Part, entry: &PlaneEntry) -> Reference {
    Reference::new(part.current(), entry.name.clone()).expect("the plane exists")
}

/// A part with a cylinder of radius 2 about (5, 0) standing on Top, 9 high.
fn cylinder() -> Part {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(5.0, 0.0, 2.0));
    let region = region_reference(&part, at, 0);
    let name = part.new_feature_name(Token::Extrude);
    let at = part.insert(extrude(name, vec![region], 9.0));
    part.regenerate(at).expect("a cylinder");
    part
}

/// The first object of `state` among the names `names` that `wanted` accepts.
fn found(state: &State, names: Vec<Name>, wanted: impl Fn(&State, Located) -> bool) -> Reference {
    let name = names
        .into_iter()
        .find(|name| wanted(state, state.locate(name).expect("an object")))
        .expect("the state has such an object");
    Reference::new(state, name).expect("the object exists")
}

/// The first face of the state of `part` whose shape `wanted` accepts.
fn face(part: &Part, wanted: impl Fn(&Shape) -> bool) -> Reference {
    let state = part.current();
    let names = state.world().faces().iter().map(|(_, f)| f.name().clone()).collect();
    found(state, names, |state, object| match object {
        Located::Face(face) => wanted(&state.world().shape(Element::Face(face))),
        _ => false,
    })
}

/// The first edge of the state of `part` whose curve `wanted` accepts.
fn edge(part: &Part, wanted: impl Fn(&Curve) -> bool) -> Reference {
    let state = part.current();
    let names = state
        .world()
        .edges()
        .iter()
        .filter_map(|(_, e)| e.name().cloned())
        .collect();
    found(state, names, |state, object| match object {
        Located::Edge(edge) => wanted(state.world().edge(edge).curve()),
        _ => false,
    })
}

#[test]
fn one_plane_gives_the_plane_at_a_distance() {
    let block = block();
    let top = face_reference(&block.part, 1, Token::End);
    for (pick, base) in [
        (PlanePick::Base(BasePlane::Right), PlaneChoice::Base(BasePlane::Right)),
        (PlanePick::On(top.clone()), on_plane(&top)),
    ] {
        assert_eq!(
            ways(&block.part, &[pick]),
            vec![PlaneDefinition::Offset {
                base,
                distance: DISTANCE,
                reverse: false
            }]
        );
    }
}

#[test]
fn one_line_gives_the_plane_about_it_and_the_one_through_its_middle_an_axis_only_the_first() {
    let (part, _, [line, _, ring]) = sketch_of_objects();
    let middle = PlaneDefinition::Middle {
        of: PlaneMiddle::Line { line: line.clone() },
    };
    assert_eq!(ways(&part, &picks(&[&line])), vec![about(&line, None, ANGLE), middle]);
    assert_eq!(
        ways(&part, &picks(&[&ring])),
        vec![of_curves(&[&ring]), about(&ring, None, ANGLE)]
    );
    let part = cylinder();
    let wall = face(&part, |shape| matches!(shape, Shape::Cylinder { .. }));
    assert_eq!(ways(&part, &picks(&[&wall])), vec![about(&wall, None, ANGLE)]);
}

#[test]
fn two_planes_give_the_one_between_them_with_the_side_of_the_first() {
    let block = block();
    let top = face_reference(&block.part, 1, Token::End);
    let bottom = face_reference(&block.part, 1, Token::Start);
    let middle = |first: PlaneChoice, second: PlaneChoice| PlaneDefinition::Middle {
        of: PlaneMiddle::Planes {
            first,
            second,
            other_bisector: false,
        },
    };
    assert_eq!(
        ways(&block.part, &picks(&[&top, &bottom])),
        vec![middle(on_plane(&top), on_plane(&bottom))]
    );
    assert_eq!(
        ways(&block.part, &picks(&[&bottom, &top])),
        vec![middle(on_plane(&bottom), on_plane(&top))]
    );
    let crossing = [PlanePick::Base(BasePlane::Front), PlanePick::On(top.clone())];
    assert_eq!(
        ways(&block.part, &crossing),
        vec![middle(PlaneChoice::Base(BasePlane::Front), on_plane(&top))]
    );
}

#[test]
fn a_plane_with_a_line_or_a_point_is_read_the_same_in_both_orders() {
    let (part, points, [line, ..]) = sketch_of_objects();
    let front = PlaneChoice::Base(BasePlane::Front);
    let from_front = about(&line, Some(AngleFrom::Plane(front.clone())), ANGLE);
    let through = PlaneDefinition::ThroughPoint {
        base: front,
        point: on_point(&points[2]),
    };
    for (object, expected) in [(&line, from_front), (&points[2], through)] {
        let (plane, object) = (PlanePick::Base(BasePlane::Front), PlanePick::On(object.clone()));
        assert_eq!(ways(&part, &[plane.clone(), object.clone()]), vec![expected.clone()]);
        assert_eq!(ways(&part, &[object, plane]), vec![expected]);
    }
}

#[test]
fn a_line_along_the_normal_of_the_picked_plane_gives_none() {
    let (part, _, [line, _, ring]) = sketch_of_objects();
    let right = PlanePick::Base(BasePlane::Right);
    assert_eq!(ways(&part, &[right, PlanePick::On(line)]), Vec::new());
    let top = PlanePick::Base(BasePlane::Top);
    assert_eq!(
        ways(&part, &[top, PlanePick::On(ring)]),
        Vec::new(),
        "the axis of a circle"
    );
}

#[test]
fn a_line_with_a_point_gives_the_plane_across_it_and_through_both_only_off_the_line() {
    let (part, points, [line, ..]) = sketch_of_objects();
    let (end, off) = (on_point(&points[1]), on_point(&points[2]));
    assert_eq!(
        ways(&part, &picks(&[&line, &points[1]])),
        vec![normal_to_line(&line, &end)],
        "the end of the line lies on it"
    );
    let both = vec![
        normal_to_line(&line, &off),
        about(&line, Some(AngleFrom::Point(off.clone())), 0.0),
    ];
    assert_eq!(ways(&part, &picks(&[&line, &points[2]])), both);
    assert_eq!(ways(&part, &picks(&[&points[2], &line])), both);
    // The origin is the start of the line.
    assert_eq!(
        ways(&part, &[PlanePick::Origin, PlanePick::On(line.clone())]),
        vec![normal_to_line(&line, &PointChoice::Origin)]
    );
}

#[test]
fn the_axis_of_a_face_of_revolution_stands_for_a_line_beside_points_and_lines() {
    let mut part = cylinder();
    let wall = face(&part, |shape| matches!(shape, Shape::Cylinder { .. }));
    let origin = PointChoice::Origin;
    assert_eq!(
        ways(&part, &[PlanePick::On(wall.clone()), PlanePick::Origin]),
        vec![
            normal_to_line(&wall, &origin),
            about(&wall, Some(AngleFrom::Point(origin.clone())), 0.0)
        ]
    );
    let across = inserted(&mut part, normal_to_line(&wall, &origin));
    assert!(across.frame.z().is_parallel_within(Vec3::Z, 1.0, 1e-12));
    let through = inserted(&mut part, about(&wall, Some(AngleFrom::Point(origin)), 0.0));
    assert!(
        through.frame.z().is_parallel_within(Vec3::Y, 1.0, 1e-12),
        "through the axis at (5, 0) and the origin: {:?}",
        through.frame
    );
}

#[test]
fn two_lines_give_the_plane_through_both_or_parallel_to_the_second_and_none_on_each_other() {
    let (part, _, [low, high, ring]) = sketch_of_objects();
    let through = |first: &Reference, second: &Reference| about(first, Some(AngleFrom::Line(second.clone())), 0.0);
    assert_eq!(
        ways(&part, &picks(&[&low, &high])),
        vec![through(&low, &high)],
        "parallel"
    );
    assert_eq!(ways(&part, &picks(&[&high, &low])), vec![through(&high, &low)]);
    assert_eq!(
        ways(&part, &picks(&[&low, &ring])),
        vec![through(&low, &ring)],
        "the axis of the circle"
    );
    let part = cylinder();
    let ring = edge(&part, |curve| matches!(curve, Curve::Circle(_)));
    let wall = face(&part, |shape| matches!(shape, Shape::Cylinder { .. }));
    assert_eq!(ways(&part, &picks(&[&ring, &wall])), Vec::new(), "one axis twice");
}

#[test]
fn a_circle_with_a_point_is_a_curve_where_the_point_lies_on_it_and_an_axis_elsewhere() {
    let (mut part, points, [_, _, ring]) = sketch_of_objects();
    let through = |point: &PointChoice| about(&ring, Some(AngleFrom::Point(point.clone())), 0.0);
    let off = on_point(&points[1]);
    assert_eq!(
        ways(&part, &picks(&[&ring, &points[1]])),
        vec![normal_to_line(&ring, &off), normal_to_curve(&ring, &off), through(&off)]
    );
    // A construction point at the start of the circle lies on it.
    let name = part.new_feature_name(Token::ConstructionPoint);
    let definition = crate::PointDefinition::OnCurve {
        curve: ring.clone(),
        share: 0.0,
    };
    let at = part.insert(Feature::Point(crate::PointFeature::new(name.clone(), definition)));
    part.regenerate(at).expect("a point");
    let start = Reference::new(part.current(), name).expect("the point exists");
    let on = on_point(&start);
    assert_eq!(
        ways(&part, &picks(&[&start, &ring])),
        vec![normal_to_curve(&ring, &on), normal_to_line(&ring, &on), through(&on)]
    );
}

#[test]
fn a_circle_with_its_centre_gives_only_the_plane_across_its_axis() {
    let mut part = Part::new(Arc::new(Collect::default()));
    sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let sketch = part.current().sketches().next().expect("the sketch");
    let name = sketch
        .sketch
        .entities()
        .find(|(_, e)| matches!(e.geometry, pm_sketch::EntityGeometry::Circle(_)))
        .map(|(_, e)| e.name.clone())
        .expect("the circle");
    let ring = Reference::new(part.current(), name).expect("the circle exists");
    assert_eq!(
        ways(&part, &[PlanePick::On(ring.clone()), PlanePick::Origin]),
        vec![normal_to_line(&ring, &PointChoice::Origin)],
        "the centre is as near to every place of the circle and lies on its axis"
    );
}

#[test]
fn another_curve_gives_the_plane_it_lies_in_and_with_a_point_the_one_across_it() {
    let mut part = Part::new(Arc::new(Collect::default()));
    sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &ellipse(0.0, 0.0, 4.0, 2.0),
    );
    let sketch = part.current().sketches().next().expect("the sketch");
    let name = sketch
        .sketch
        .entities()
        .find(|(_, e)| matches!(e.geometry, pm_sketch::EntityGeometry::Ellipse(_)))
        .map(|(_, e)| e.name.clone())
        .expect("the ellipse");
    let curve = Reference::new(part.current(), name).expect("the ellipse exists");
    let point = sketch
        .sketch
        .points()
        .map(|(_, p)| (p.name.clone(), p.position))
        .find(|(_, at)| near(at.x, 4.0))
        .map(|(name, _)| Reference::new(part.current(), name).expect("the point exists"))
        .expect("the end of the longer semi-axis");
    assert_eq!(ways(&part, &picks(&[&curve])), vec![of_curves(&[&curve])]);
    assert_eq!(
        ways(&part, &[PlanePick::On(curve.clone()), PlanePick::Base(BasePlane::Top)]),
        Vec::new()
    );
    assert_eq!(
        ways(&part, &picks(&[&curve, &point])),
        vec![normal_to_curve(&curve, &on_point(&point))]
    );
}

#[test]
fn points_give_the_plane_between_two_and_through_three_that_span_one() {
    let (part, points, _) = sketch_of_objects();
    let [a, b, c, _] = [0, 1, 2, 3].map(|i| on_point(&points[i]));
    assert_eq!(ways(&part, &picks(&[&points[1]])), Vec::new(), "one point");
    assert_eq!(
        ways(&part, &picks(&[&points[2], &points[1]])),
        vec![PlaneDefinition::Middle {
            of: PlaneMiddle::Points {
                first: c.clone(),
                second: b.clone()
            }
        }]
    );
    assert_eq!(
        ways(&part, &picks(&[&points[2], &points[0], &points[1]])),
        vec![PlaneDefinition::ThreePoints {
            points: [c, a.clone(), b]
        }]
    );
    // The point (0, 0) is the origin: two places, not three, and no way between them.
    assert_eq!(
        ways(&part, &[PlanePick::Origin, PlanePick::On(points[0].clone())]),
        Vec::new()
    );
    let twice = [
        PlanePick::Origin,
        PlanePick::On(points[0].clone()),
        PlanePick::On(points[1].clone()),
    ];
    assert_eq!(ways(&part, &twice), Vec::new());
}

#[test]
fn curves_together_give_the_plane_they_lie_in() {
    let (mut part, _, [line, high, ring]) = sketch_of_objects();
    assert_eq!(
        ways(&part, &picks(&[&line, &high, &ring])),
        vec![of_curves(&[&line, &high, &ring])],
        "three curves in one plane, in the order they were picked"
    );
    sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 20.0, 3.0));
    sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &circle(0.0, 0.0, 3.0));
    let circles: Vec<Reference> = [1, 2]
        .map(|k| {
            let sketch = &part.current().sketches().nth(k).expect("the sketch").sketch;
            let name = sketch
                .entities()
                .find(|(_, e)| matches!(e.geometry, pm_sketch::EntityGeometry::Circle(_)))
                .map(|(_, e)| e.name.clone());
            Reference::new(part.current(), name.expect("the circle")).expect("the circle exists")
        })
        .to_vec();
    assert_eq!(
        ways(&part, &picks(&[&ring, &circles[0]])),
        vec![
            about(&ring, Some(AngleFrom::Line(circles[0].clone())), 0.0),
            of_curves(&[&ring, &circles[0]])
        ],
        "two circles in one plane: through both axes, and that plane"
    );
    assert_eq!(
        ways(&part, &picks(&[&line, &high, &circles[1]])),
        Vec::new(),
        "a circle on Front lies in no plane with two lines on Top"
    );
}

#[test]
fn what_the_table_does_not_name_gives_none() {
    let (part, points, [line, high, _]) = sketch_of_objects();
    assert_eq!(ways(&part, &[]), Vec::new());
    let top = PlanePick::Base(BasePlane::Top);
    let mut three = picks(&[&line, &high]);
    three.push(top.clone());
    assert_eq!(ways(&part, &three), Vec::new(), "two lines and a plane");
    assert_eq!(
        ways(&part, &picks(&[&points[0], &points[1], &points[2], &points[3]])),
        Vec::new(),
        "four points"
    );
    let sketch = part.current().sketches().next().expect("the sketch").name.clone();
    let sketch = Reference::new(part.current(), sketch).expect("the sketch exists");
    assert_eq!(
        ways(&part, &[PlanePick::On(sketch), top]),
        Vec::new(),
        "an object that gives nothing makes the picks give nothing"
    );
}

/// Asserts that a plane is drawn about `centre` with the reach `reach`.
fn assert_place(place: Option<PlanePlace>, centre: Vec3, reach: f64) {
    let place = place.expect("a place");
    assert!(place.centre.dist(centre) < 1e-9, "{place:?}, not about {centre:?}");
    assert!((place.reach - reach).abs() < 1e-9, "{place:?}, not {reach}");
}

#[test]
fn a_plane_is_drawn_about_its_objects_and_its_frame_stays_at_the_foot_of_the_origin() {
    let mut block = block();
    let top = face_reference(&block.part, 1, Token::End);
    let offset = |base: PlaneChoice| PlaneDefinition::Offset {
        base,
        distance: 3.0,
        reverse: false,
    };
    // The top of the block spans (0, 0) to (20, 10) at 5.
    let half_diagonal = sqrt(125.0);
    let raised = inserted(&mut block.part, offset(on_plane(&top)));
    assert_eq!(raised.frame.origin(), Vec3::new(0.0, 0.0, 8.0));
    assert_place(raised.place, Vec3::new(10.0, 5.0, 8.0), half_diagonal);
    // A plane offset from a placed plane stands above it.
    let on_raised = on_plane(&plane_reference(&block.part, &raised));
    let higher = inserted(&mut block.part, offset(on_raised));
    assert_place(higher.place, Vec3::new(10.0, 5.0, 11.0), half_diagonal);
    // A base plane has no place, nor has a plane offset from it.
    let level = inserted(&mut block.part, offset(PlaneChoice::Base(BasePlane::Top)));
    assert_eq!(level.place, None);
}

#[test]
fn a_plane_by_points_and_lines_is_drawn_about_them() {
    let (mut part, points, [line, high, ring]) = sketch_of_objects();
    let across = inserted(&mut part, normal_to_line(&line, &on_point(&points[1])));
    assert_place(across.place, Vec3::new(10.0, 0.0, 0.0), 0.0);
    let both = inserted(&mut part, about(&line, Some(AngleFrom::Line(high)), 0.0));
    assert_place(both.place, Vec3::new(5.0, 2.5, 0.0), sqrt(31.25));
    let turned = about(&line, Some(AngleFrom::Plane(PlaneChoice::Base(BasePlane::Top))), 1.0);
    let turned = inserted(&mut part, turned);
    assert_place(turned.place, Vec3::new(5.0, 0.0, 0.0), 5.0);
    let three = PlaneDefinition::ThreePoints {
        points: [0, 1, 2].map(|i| on_point(&points[i])),
    };
    let three = inserted(&mut part, three);
    assert_place(three.place, Vec3::new(5.0, 2.5, 0.0), sqrt(31.25));
    // The nearest place of the circle about (20, 0) to (10, 0) is (18, 0).
    let normal = inserted(&mut part, normal_to_curve(&ring, &on_point(&points[1])));
    assert_place(normal.place, Vec3::new(14.0, 0.0, 0.0), 4.0);
    let about_ring = inserted(&mut part, about(&ring, None, 0.5));
    assert!(
        about_ring
            .place
            .expect("a place")
            .centre
            .dist(Vec3::new(20.0, 0.0, 0.0))
            < 1e-9
    );
    let about_world = PlaneDefinition::AtAngle {
        line: AxisChoice::Base(crate::BaseAxis::Y),
        from: None,
        angle: 0.5,
        reverse: false,
    };
    assert_eq!(inserted(&mut part, about_world).place, None);
}

#[test]
fn a_copy_of_a_plane_is_drawn_about_the_image_of_its_objects() {
    let mut block = block();
    let top = face_reference(&block.part, 1, Token::End);
    let definition = PlaneDefinition::Offset {
        base: on_plane(&top),
        distance: 3.0,
        reverse: false,
    };
    let seed = inserted(&mut block.part, definition);
    let reference = plane_reference(&block.part, &seed);
    let name = block.part.new_feature_name(Token::Mirror);
    let mirror = crate::MirrorFeature::new(
        name.clone(),
        PlaneChoice::Base(BasePlane::Right),
        crate::Seed::Planes(vec![reference]),
        false,
    );
    let at = block.part.insert(Feature::Mirror(mirror));
    block.part.regenerate(at).expect("the plane mirrors");
    let copy = crate::CopyOf {
        owner: name,
        instance: None,
    };
    let state = block.part.current();
    let image = state.plane(&copy.copied(&seed.name)).expect("the image");
    assert_place(image.place, Vec3::new(-10.0, 5.0, 8.0), sqrt(125.0));
}

#[test]
fn the_distance_of_a_plane_is_drawn_from_the_middle_of_its_face_and_lies_equally_far() {
    let mut block = block();
    let top = face_reference(&block.part, 1, Token::End);
    for reverse in [false, true] {
        let definition = PlaneDefinition::Offset {
            base: on_plane(&top),
            distance: 3.0,
            reverse,
        };
        let entry = inserted(&mut block.part, definition);
        let at = block.part.position(&entry.name).expect("the plane feature");
        let input = block.part.state_before(at).expect("computed");
        let feature = &block.part.features()[at];
        let marks = feature.parameter_marks(input).expect("the face resolves");
        let locations = feature.parameter_locations(input).expect("the face resolves");
        let ([mark], [location]) = (marks.as_slice(), locations.as_slice()) else {
            panic!("one number: {marks:?} {locations:?}");
        };
        assert_eq!(mark.parameter, location.parameter);
        assert!(mark.geometry.point(0.0).dist(Vec3::new(10.0, 5.0, 5.0)) < 1e-9);
        let way = mark.geometry.point(3.0) - mark.geometry.point(0.0);
        assert!(way.dist(location.geometry.point(3.0) - location.geometry.point(0.0)) < 1e-12);
        assert!(
            (mark.geometry.point(3.0) - entry.frame.origin())
                .dot(entry.frame.z())
                .abs()
                < 1e-9
        );
    }
    // Without an object with a place the mark stands where the number lies.
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Front),
        distance: 3.0,
        reverse: false,
    };
    let entry = inserted(&mut block.part, definition);
    let at = block.part.position(&entry.name).expect("the plane feature");
    let input = block.part.state_before(at).expect("computed");
    let feature = &block.part.features()[at];
    assert_eq!(
        feature.parameter_marks(input).expect("a base plane")[0].geometry,
        feature.parameter_locations(input).expect("a base plane")[0].geometry
    );
}
