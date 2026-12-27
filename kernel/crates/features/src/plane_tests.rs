//! Tests of the construction plane: its frame against that of its source, a sketch on it against the same sketch on
//! the source, an offset from a face that follows the face, its failures, references to it, and a part that sketches
//! and extrudes on a plane offset from Front.

use std::sync::Arc;

use pm_geometry::{CubicEnds, Frame};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_sketch::{CircleEntity, EntityGeometry, InterpolatingSplineEntity, LineEntity, Sketch, SketchEdit, SketchRef};

use crate::prelude::*;
use crate::tests::{
    Collect, block, circle, extrude, extrude_with, face_reference, failure, locations_at, rectangle, region_reference,
    sketch_feature, sketch_on, slanted_prism,
};
use crate::tool_tests::spatial_sketch;
use crate::{
    AngleFrom, BasePlane, EndCondition, ExtrudeExtent, Feature, FeatureError, FeatureParameter, FeatureWarning,
    Located, Need, ParameterError, ParameterGeometry, Part, PlaneChoice, PlaneDefinition, PlaneFeature, PlaneMiddle,
    PointChoice, ReferenceError, SketchFeature,
};

/// Inserts a plane offset by `distance` from `base` along its normal at the marker and regenerates from it; returns
/// its index and the failure of the regeneration, if any.
fn plane_on(part: &mut Part, base: PlaneChoice, distance: f64, flip: bool) -> (usize, Option<FeatureError>) {
    plane_on_reversed(part, base, distance, false, flip)
}

/// Inserts a plane as [`plane_on`], against the normal of `base` if `reverse`.
fn plane_on_reversed(
    part: &mut Part,
    base: PlaneChoice,
    distance: f64,
    reverse: bool,
    flip: bool,
) -> (usize, Option<FeatureError>) {
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base,
        distance,
        reverse,
    };
    let at = part.insert(Feature::Plane(PlaneFeature::new(name, definition, flip)));
    (at, part.regenerate(at).err().map(|f| f.error))
}

/// Inserts a plane as [`plane_on`] that regenerates; returns its index.
fn plane(part: &mut Part, base: PlaneChoice, distance: f64, flip: bool) -> usize {
    let (at, error) = plane_on(part, base, distance, flip);
    assert!(error.is_none(), "the plane regenerates: {error:?}");
    at
}

/// The frame of the plane the feature at `at` made.
fn plane_frame(part: &Part, at: usize) -> Frame {
    let state = part.state_after(at).expect("computed");
    state.plane(part.features()[at].name()).expect("the plane").frame
}

/// The reference to the plane the feature at `at` made, in the state after it.
fn plane_reference(part: &Part, at: usize) -> Reference {
    let state = part.state_after(at).expect("computed");
    Reference::new(state, part.features()[at].name().clone()).expect("the plane exists")
}

/// Inserts an empty sketch on `placement`, flipped as `flip` says, regenerates it and returns its frame.
fn sketch_frame_on(part: &mut Part, placement: PlaneChoice, flip: bool) -> Frame {
    let name = part.new_feature_name(Token::Sketch);
    let sketch = Sketch::new(name.clone(), BasePlane::Top.frame(false));
    let at = part.insert(Feature::Sketch(SketchFeature::new(name, placement, flip, sketch)));
    part.regenerate(at).expect("the sketch regenerates");
    *part
        .state_after(at)
        .expect("computed")
        .sketches()
        .last()
        .expect("the sketch")
        .sketch
        .frame()
}

fn near(a: Vec3, b: Vec3) -> bool {
    a.coincides(b, LINEAR_RESOLUTION)
}

#[test]
fn a_plane_at_distance_zero_is_its_base_plane_and_a_sketch_on_it_lies_as_on_the_base_plane() {
    for base in [BasePlane::Top, BasePlane::Front, BasePlane::Right] {
        for plane_flip in [false, true] {
            let mut part = Part::new(Arc::new(Collect::default()));
            let at = plane(&mut part, PlaneChoice::Base(base), 0.0, plane_flip);
            assert_eq!(
                plane_frame(&part, at),
                base.frame(plane_flip),
                "{base:?} flip {plane_flip}"
            );
            let on_plane = PlaneChoice::On(plane_reference(&part, at));
            for sketch_flip in [false, true] {
                let general = sketch_frame_on(&mut part, on_plane.clone(), sketch_flip);
                let special = sketch_frame_on(&mut part, PlaneChoice::Base(base), plane_flip != sketch_flip);
                assert_eq!(
                    general, special,
                    "{base:?} plane flip {plane_flip} sketch flip {sketch_flip}"
                );
            }
        }
    }
}

#[test]
fn a_sketch_on_a_plane_at_distance_zero_from_a_face_lies_as_on_the_face() {
    let mut part = Part::new(Arc::new(Collect::default()));
    // A vertical face: its x axis turns with a flipped normal, so the plane must carry the decision for Z.
    let slanted = slanted_prism(&mut part);
    let at = plane(&mut part, PlaneChoice::On(slanted.clone()), 0.0, false);
    let on_plane = PlaneChoice::On(plane_reference(&part, at));
    for flip in [false, true] {
        let general = sketch_frame_on(&mut part, on_plane.clone(), flip);
        let special = sketch_frame_on(&mut part, PlaneChoice::On(slanted.clone()), flip);
        assert!(general.coincides(&special), "flip {flip}: {general:?} {special:?}");
    }
    let mut block = block();
    let top = face_reference(&block.part, 1, Token::End);
    let at = plane(&mut block.part, PlaneChoice::On(top.clone()), 0.0, true);
    let on_plane = PlaneChoice::On(plane_reference(&block.part, at));
    for flip in [false, true] {
        let general = sketch_frame_on(&mut block.part, on_plane.clone(), flip);
        let special = sketch_frame_on(&mut block.part, PlaneChoice::On(top.clone()), !flip);
        assert!(
            general.coincides(&special),
            "a horizontal face, flip {flip}: {general:?} {special:?}"
        );
    }
}

#[test]
fn a_plane_at_a_distance_is_its_base_moved_along_the_unflipped_normal() {
    let mut part = Part::new(Arc::new(Collect::default()));
    for (base, flip) in [
        (BasePlane::Top, false),
        (BasePlane::Top, true),
        (BasePlane::Front, true),
    ] {
        let at = plane(&mut part, PlaneChoice::Base(base), 7.0, flip);
        let frame = plane_frame(&part, at);
        let moved = base.frame(flip);
        assert_eq!(
            frame.origin(),
            moved.origin() + base.normal() * 7.0,
            "{base:?} flip {flip}"
        );
        assert_eq!((frame.x(), frame.y(), frame.z()), (moved.x(), moved.y(), moved.z()));
    }
}

#[test]
fn a_reversed_offset_goes_against_the_normal_and_its_distance_mark_with_it() {
    let mut block = block();
    let top = face_reference(&block.part, 1, Token::End);
    for flip in [false, true] {
        let (at, error) = plane_on_reversed(&mut block.part, PlaneChoice::On(top.clone()), 3.0, true, flip);
        assert!(error.is_none(), "the plane regenerates: {error:?}");
        let frame = plane_frame(&block.part, at);
        let general = plane(&mut block.part, PlaneChoice::On(top.clone()), 0.0, flip);
        let unmoved = plane_frame(&block.part, general);
        assert!(
            near(frame.origin(), Vec3::new(0.0, 0.0, 2.0)),
            "flip {flip}: {:?}",
            frame.origin()
        );
        assert_eq!(
            (frame.x(), frame.y(), frame.z()),
            (unmoved.x(), unmoved.y(), unmoved.z()),
            "flip {flip}: reversing moves the plane into the material and turns nothing"
        );
        let locations = locations_at(&block.part, at);
        assert!(near(locations[0].geometry.point(3.0), frame.origin()));
    }
}

#[test]
fn a_plane_offset_from_a_plane_goes_along_its_normal() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let first = plane(&mut part, PlaneChoice::Base(BasePlane::Top), 3.0, false);
    let on_first = PlaneChoice::On(plane_reference(&part, first));
    let second = plane(&mut part, on_first, 4.0, false);
    assert_eq!(
        plane_frame(&part, second),
        BasePlane::Top.chosen().offset(7.0).frame(false)
    );
    let flipped = plane(&mut part, PlaneChoice::Base(BasePlane::Top), 3.0, true);
    let on_flipped = PlaneChoice::On(plane_reference(&part, flipped));
    let below = plane(&mut part, on_flipped, 4.0, false);
    assert!(near(plane_frame(&part, below).origin(), Vec3::new(0.0, 0.0, -1.0)));
    assert_eq!(
        plane_frame(&part, below).z(),
        -Vec3::Z,
        "it takes over the normal of its source"
    );
}

#[test]
fn a_plane_offset_from_a_face_follows_the_face() {
    let mut block = block();
    let top = face_reference(&block.part, 1, Token::End);
    let at = plane(&mut block.part, PlaneChoice::On(top), 3.0, false);
    assert_eq!(plane_frame(&block.part, at).origin(), Vec3::new(0.0, 0.0, 8.0));
    let region = block.part.features()[1].references()[0].clone();
    let name = block.part.features()[1].name().clone();
    block.part.replace(1, extrude(name, vec![region], 9.0));
    block
        .part
        .regenerate(1)
        .expect("the extrusion and the plane regenerate");
    let frame = plane_frame(&block.part, at);
    assert!(near(frame.origin(), Vec3::new(0.0, 0.0, 12.0)), "{:?}", frame.origin());
    assert_eq!(frame.z(), Vec3::Z);
}

#[test]
fn a_plane_on_a_curved_face_fails() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let at = extrude_with(&mut part, at, ExtrudeExtent::OneSide(EndCondition::Blind(4.0)), false).expect("extrudes");
    let mantle = face_reference(&part, at, Token::Side);
    let (_, error) = plane_on(&mut part, PlaneChoice::On(mantle.clone()), 1.0, false);
    assert!(matches!(
        error,
        Some(FeatureError::Parameter(ParameterError::NotPlanarFace { face })) if face == *mantle.name()
    ));
}

#[test]
fn a_negative_distance_fails_and_zero_does_not() {
    let mut part = Part::new(Arc::new(Collect::default()));
    for distance in [-1.0, f64::NAN] {
        let (at, error) = plane_on(&mut part, PlaneChoice::Base(BasePlane::Top), distance, false);
        assert!(
            matches!(
                error,
                Some(FeatureError::Parameter(ParameterError::DistanceNegative { distance: d }))
                    if d.to_bits() == distance.to_bits()
            ),
            "{distance}: {error:?}"
        );
        part.remove(at);
    }
    let (_, error) = plane_on(&mut part, PlaneChoice::Base(BasePlane::Top), 0.0, false);
    assert!(error.is_none());
}

#[test]
fn a_plane_on_an_edge_has_the_wrong_kind() {
    let mut block = block();
    let state = block.part.state_after(1).expect("computed");
    let (_, edge) = state.world().edges().iter().next().expect("an edge");
    let edge = Reference::new(state, edge.name().expect("named").clone()).expect("the edge exists");
    assert_eq!(edge.kind(), EntityKind::Edge);
    let (_, error) = plane_on(&mut block.part, PlaneChoice::On(edge.clone()), 1.0, false);
    assert!(matches!(
        error,
        Some(FeatureError::Reference(0, ReferenceError::WrongKind))
    ));
    let name = block.part.new_feature_name(Token::Sketch);
    let sketch = SketchFeature::new(
        name.clone(),
        PlaneChoice::On(edge),
        false,
        Sketch::new(name, BasePlane::Top.frame(false)),
    );
    let input = block.part.state_after(1).expect("computed");
    assert!(matches!(
        sketch.frame(input),
        Err(FeatureError::Reference(0, ReferenceError::WrongKind))
    ));
}

#[test]
fn a_plane_is_located_found_and_lost_with_its_feature() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = plane(&mut part, PlaneChoice::Base(BasePlane::Front), 10.0, false);
    let state = part.state_after(at).expect("computed").clone();
    let name = part.features()[at].name().clone();
    assert_eq!(state.locate(&name), Some(Located::Plane(0)));
    assert_eq!(state.name_of(Located::Plane(0)), name);
    assert_eq!(state.candidates(&name, EntityKind::Plane), vec![Located::Plane(0)]);
    assert!(state.candidates(&name, EntityKind::Sketch).is_empty());
    assert_eq!(state.bounding_box(&name, &name), None, "a plane is unbounded");
    assert_eq!(state.planes().count(), 1);
    assert_eq!(state.plane_at(0).name, name);

    let reference = Reference::new(&state, name).expect("the plane exists");
    assert_eq!(reference.kind(), EntityKind::Plane);
    let resolution = reference.resolve(&state, Need::One).expect("resolves");
    assert_eq!(resolution.hits, vec![Located::Plane(0)]);
    assert_eq!(
        reference.refreshed(&state, &resolution),
        None,
        "the name of a plane never changes"
    );

    let sketch = sketch_on(
        &mut part,
        PlaneChoice::On(reference.clone()),
        &rectangle(0.0, 0.0, 4.0, 4.0),
    );
    assert_eq!(
        part.features()[sketch].depends_on(),
        vec![part.features()[at].name().clone()]
    );
    part.suppress(at, true);
    let (failed, error) = failure(&mut part, at);
    assert_eq!(failed, sketch);
    assert!(matches!(error, FeatureError::Reference(0, ReferenceError::Lost)));
    part.suppress(at, false);
    part.regenerate(at).expect("the plane is back");
    part.remove(at);
    let (_, error) = failure(&mut part, 0);
    assert!(matches!(error, FeatureError::Reference(0, ReferenceError::Lost)));
}

#[test]
fn the_distance_lies_along_the_normal_of_the_source_from_its_origin() {
    let mut block = block();
    let top = face_reference(&block.part, 1, Token::End);
    let at = plane(&mut block.part, PlaneChoice::On(top), 3.0, true);
    let locations = locations_at(&block.part, at);
    assert_eq!(locations.len(), 1);
    assert_eq!(locations[0].parameter, FeatureParameter::Distance);
    let ParameterGeometry::Linear { rate, .. } = locations[0].geometry else {
        panic!("a distance is a length");
    };
    assert_eq!(rate, 1.0);
    assert!(near(locations[0].geometry.point(0.0), Vec3::new(0.0, 0.0, 5.0)));
    assert!(near(
        locations[0].geometry.point(3.0),
        plane_frame(&block.part, at).origin()
    ));
}

#[test]
fn a_part_sketches_and_extrudes_on_a_plane_offset_from_front_and_hides_it() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = plane(&mut part, PlaneChoice::Base(BasePlane::Front), 10.0, false);
    let on = PlaneChoice::On(plane_reference(&part, at));
    let sketch = sketch_on(&mut part, on, &rectangle(0.0, 0.0, 4.0, 2.0));
    let extruded = extrude_with(
        &mut part,
        sketch,
        ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
        false,
    )
    .expect("extrudes");
    let state = part.state_after(extruded).expect("computed");
    assert_eq!(state.bodies().len(), 1);
    let ys: Vec<f64> = state.world().vertices().iter().map(|(_, v)| v.point().y).collect();
    let (low, high) = ys
        .iter()
        .fold((f64::MAX, f64::MIN), |(lo, hi), &y| (lo.min(y), hi.max(y)));
    assert!(
        (low + 15.0).abs() <= LINEAR_RESOLUTION && (high + 10.0).abs() <= LINEAR_RESOLUTION,
        "{low} {high}"
    );
    assert_eq!(state.world().faces().iter().count(), 6);

    let revision = part.revision();
    part.hide(at, true);
    assert_eq!(part.hidden(), [part.features()[at].name()]);
    assert!(part.features()[at].is_hidden());
    assert_eq!(part.first_uncomputed(), None, "hiding drops no state");
    assert_eq!(part.revision(), revision + 1);
    part.hide(at, false);
    assert!(part.hidden().is_empty());
    assert_eq!(part.revision(), revision + 2);
}

#[test]
fn a_replaced_plane_keeps_whether_it_is_hidden() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = plane(&mut part, PlaneChoice::Base(BasePlane::Top), 2.0, false);
    part.hide(at, true);
    let name: Name = part.features()[at].name().clone();
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Right),
        distance: 1.0,
        reverse: false,
    };
    let mut new = Feature::Plane(PlaneFeature::new(name, definition.clone(), true));
    assert!(!new.is_hidden());
    new.adopt_settings(&part.features()[at]);
    assert!(new.is_hidden());
    let Feature::Plane(plane) = &new else {
        panic!("built as a plane feature");
    };
    assert_eq!((plane.definition(), plane.flip()), (&definition, true));
    assert!(plane.references().is_empty(), "a base plane is no reference");
}

#[test]
fn the_frame_of_a_sketch_on_a_plane_is_the_one_its_regeneration_places_it_in() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = plane(&mut part, PlaneChoice::Base(BasePlane::Right), 6.0, true);
    let on = PlaneChoice::On(plane_reference(&part, at));
    for flip in [false, true] {
        let regenerated = sketch_frame_on(&mut part, on.clone(), flip);
        let name = part.new_feature_name(Token::Sketch);
        let sketch = SketchFeature::new(
            name.clone(),
            on.clone(),
            flip,
            Sketch::new(name, BasePlane::Top.frame(false)),
        );
        let input = part.state_after(at).expect("computed");
        assert_eq!(sketch.frame(input).expect("the plane resolves"), regenerated);
    }
}

/// A part with a sketch on Top: the points (0, 0), (10, 0), (10, 5), (0, 5), a line from (0, 0) to (10, 0), a line from
/// (0, 5) to (10, 5), and a circle of radius 2 about (20, 0). Returns the part and the references to the four points, the
/// two lines and the circle.
pub(crate) fn sketch_of_objects() -> (Part, Vec<Reference>, [Reference; 3]) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 5.0), (0.0, 5.0), (20.0, 0.0)];
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    let created = |edit| SketchRef::Created { edit, index: 0 };
    for (start, end) in [(0, 1), (3, 2)] {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(start),
                end: created(end),
            }),
            construction: true,
        });
    }
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Circle(CircleEntity {
            center: created(4),
            radius: 2.0,
        }),
        construction: true,
    });
    let (feature, _, names) = sketch_feature(&mut part, &edits);
    let at = part.insert(feature);
    part.regenerate(at).expect("the sketch regenerates");
    let state = part.state_after(at).expect("computed");
    let of = |name: &Name| Reference::new(state, name.clone()).expect("the object exists");
    let points = (0..4).map(|edit| of(&names[edit][0])).collect();
    let objects = [of(&names[5][0]), of(&names[6][0]), of(&names[7][0])];
    (part, points, objects)
}

/// The plane `definition` in `part`: its frame, or the failure of its feature.
fn made(part: &mut Part, definition: PlaneDefinition) -> Result<Frame, FeatureError> {
    let name = part.new_feature_name(Token::Plane);
    let at = part.insert(Feature::Plane(PlaneFeature::new(name, definition, false)));
    if let Err(failure) = part.regenerate(at) {
        part.remove(at);
        return Err(failure.error);
    }
    Ok(plane_frame(part, at))
}

/// Asserts that `frame` has the unit normal `normal` and passes through `point`.
fn assert_plane(frame: &Frame, normal: Vec3, point: Vec3) {
    assert!(
        frame.z().dist(normal) < 1e-12,
        "the normal {:?}, not {normal:?}",
        frame.z()
    );
    assert!(
        (point - frame.origin()).dot(frame.z()).abs() < 1e-12,
        "{point:?} off the plane {frame:?}"
    );
    assert!(
        frame.origin().dist(frame.z() * frame.origin().dot(frame.z())) < 1e-12,
        "the origin is the projection of the origin of the world: {frame:?}"
    );
}

#[test]
fn a_plane_through_a_point_keeps_the_normal_of_its_plane_and_passes_the_point() {
    let (mut part, points, _) = sketch_of_objects();
    let frame = made(
        &mut part,
        PlaneDefinition::ThroughPoint {
            base: PlaneChoice::Base(BasePlane::Front),
            point: PointChoice::On(points[2].clone()),
        },
    )
    .expect("a plane");
    assert_plane(&frame, -Vec3::Y, Vec3::new(10.0, 5.0, 0.0));
    let frame = made(
        &mut part,
        PlaneDefinition::ThroughPoint {
            base: PlaneChoice::Base(BasePlane::Top),
            point: PointChoice::Origin,
        },
    )
    .expect("a plane");
    assert_eq!(
        frame,
        BasePlane::Top.frame(false),
        "the special case is the plane itself"
    );
}

#[test]
fn a_plane_through_three_points_has_the_side_of_their_order_and_refuses_a_line() {
    let (mut part, points, _) = sketch_of_objects();
    let on = |i: usize| PointChoice::On(points[i].clone());
    let frame = made(
        &mut part,
        PlaneDefinition::ThreePoints {
            points: [on(0), on(1), on(2)],
        },
    )
    .expect("a plane");
    assert_plane(&frame, -Vec3::Z, Vec3::new(10.0, 0.0, 0.0));
    let frame = made(
        &mut part,
        PlaneDefinition::ThreePoints {
            points: [on(0), on(2), on(1)],
        },
    )
    .expect("a plane");
    assert_plane(&frame, Vec3::Z, Vec3::new(10.0, 0.0, 0.0));
    let error = made(
        &mut part,
        PlaneDefinition::ThreePoints {
            points: [PointChoice::Origin, on(0), on(1)],
        },
    )
    .expect_err("the origin and the first point coincide");
    assert!(matches!(
        error,
        FeatureError::Parameter(ParameterError::PlaneUndetermined)
    ));
}

#[test]
fn a_plane_normal_to_a_line_runs_along_it_also_for_the_axis_of_a_circle() {
    let (mut part, points, [line, _, ring]) = sketch_of_objects();
    let frame = made(
        &mut part,
        PlaneDefinition::NormalToLine {
            line: line.clone(),
            point: PointChoice::On(points[2].clone()),
        },
    )
    .expect("a plane");
    assert_plane(&frame, Vec3::X, Vec3::new(10.0, 5.0, 0.0));
    let frame = made(
        &mut part,
        PlaneDefinition::NormalToLine {
            line: ring,
            point: PointChoice::Origin,
        },
    )
    .expect("a plane");
    assert!(frame.z().is_parallel_within(Vec3::Z, 1.0, 1e-12), "{frame:?}");
    let point = points[0].clone();
    let error = made(
        &mut part,
        PlaneDefinition::NormalToLine {
            line: point,
            point: PointChoice::Origin,
        },
    )
    .expect_err("a point is no line");
    assert!(matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)));
}

#[test]
fn a_plane_normal_to_a_curve_takes_its_tangent_at_the_nearest_place() {
    let (mut part, points, [line, _, ring]) = sketch_of_objects();
    // The special case of a straight curve gives what the plane normal to the line gives.
    let along = made(
        &mut part,
        PlaneDefinition::NormalToCurve {
            curve: line.clone(),
            point: PointChoice::On(points[1].clone()),
        },
    )
    .expect("a plane");
    let normal = made(
        &mut part,
        PlaneDefinition::NormalToLine {
            line,
            point: PointChoice::On(points[1].clone()),
        },
    )
    .expect("a plane");
    assert_eq!(along, normal);
    // On the circle about (20, 0) the place nearest to (10, 0) is (18, 0), with a tangent along Y.
    let frame = made(
        &mut part,
        PlaneDefinition::NormalToCurve {
            curve: ring,
            point: PointChoice::On(points[1].clone()),
        },
    )
    .expect("a plane");
    assert!(frame.z().is_parallel_within(Vec3::Y, 1.0, 1e-9), "{frame:?}");
    assert!((Vec3::new(10.0, 0.0, 0.0) - frame.origin()).dot(frame.z()).abs() < 1e-9);
}

#[test]
fn a_plane_in_the_middle_of_a_line_points_or_planes() {
    let (mut part, points, [line, _, ring]) = sketch_of_objects();
    let frame = made(
        &mut part,
        PlaneDefinition::Middle {
            of: PlaneMiddle::Line { line },
        },
    )
    .expect("a plane");
    assert_plane(&frame, Vec3::X, Vec3::new(5.0, 3.0, 1.0));
    let frame = made(
        &mut part,
        PlaneDefinition::Middle {
            of: PlaneMiddle::Points {
                first: PointChoice::On(points[1].clone()),
                second: PointChoice::Origin,
            },
        },
    )
    .expect("a plane");
    assert_plane(&frame, -Vec3::X, Vec3::new(5.0, 0.0, 0.0));
    let error = made(
        &mut part,
        PlaneDefinition::Middle {
            of: PlaneMiddle::Points {
                first: PointChoice::On(points[0].clone()),
                second: PointChoice::Origin,
            },
        },
    )
    .expect_err("the point is the origin");
    assert!(matches!(
        error,
        FeatureError::Parameter(ParameterError::PlaneUndetermined)
    ));
    let error = made(
        &mut part,
        PlaneDefinition::Middle {
            of: PlaneMiddle::Line { line: ring },
        },
    )
    .expect_err("a circle has no middle");
    assert!(matches!(error, FeatureError::Parameter(ParameterError::NoAxis { .. })));
    for (other_bisector, normal) in [(false, Vec3::new(0.0, 1.0, 1.0)), (true, Vec3::new(0.0, -1.0, 1.0))] {
        let frame = made(
            &mut part,
            PlaneDefinition::Middle {
                of: PlaneMiddle::Planes {
                    first: PlaneChoice::Base(BasePlane::Top),
                    second: PlaneChoice::Base(BasePlane::Front),
                    other_bisector,
                },
            },
        )
        .expect("a plane");
        assert_plane(&frame, normal.normalized().expect("not zero"), Vec3::new(7.0, 0.0, 0.0));
    }
}

#[test]
fn a_plane_at_an_angle_turns_about_its_line_from_what_it_is_measured_from() {
    let (mut part, points, [line, second, _]) = sketch_of_objects();
    let at = |from: Option<AngleFrom>, angle: f64, reverse: bool| PlaneDefinition::AtAngle {
        line: crate::AxisChoice::On(line.clone()),
        from,
        angle,
        reverse,
    };
    // A line along X lies nearest to the normal of Right: Z × X at the angle 0.
    let frame = made(&mut part, at(None, 0.0, false)).expect("a plane");
    assert_plane(&frame, Vec3::Y, Vec3::new(5.0, 0.0, 0.0));
    let quarter = std::f64::consts::FRAC_PI_2;
    let frame = made(&mut part, at(None, quarter, false)).expect("a plane");
    assert_plane(&frame, Vec3::Z, Vec3::new(5.0, 0.0, 0.0));
    let frame = made(&mut part, at(None, quarter, true)).expect("a plane");
    assert_plane(&frame, -Vec3::Z, Vec3::new(5.0, 0.0, 0.0));
    // From a plane: its normal reversed.
    let from_top = Some(AngleFrom::Plane(PlaneChoice::Base(BasePlane::Top)));
    let frame = made(&mut part, at(from_top, 0.0, false)).expect("a plane");
    assert_plane(&frame, -Vec3::Z, Vec3::new(5.0, 0.0, 0.0));
    // From a point: the plane through the line and the point; d × (p − l) = X × Y.
    let from_point = Some(AngleFrom::Point(PointChoice::On(points[2].clone())));
    let frame = made(&mut part, at(from_point, 0.0, false)).expect("a plane");
    assert_plane(&frame, Vec3::Z, Vec3::new(10.0, 5.0, 0.0));
    // From a parallel line: the plane through both.
    let frame = made(&mut part, at(Some(AngleFrom::Line(second)), 0.0, false)).expect("a plane");
    assert_plane(&frame, Vec3::Z, Vec3::new(10.0, 5.0, 0.0));
    for (from, angle) in [
        (Some(AngleFrom::Plane(PlaneChoice::Base(BasePlane::Right))), 0.0),
        (Some(AngleFrom::Point(PointChoice::Origin)), 0.0),
        (None, f64::NAN),
    ] {
        let error = made(&mut part, at(from, angle, false)).expect_err("determines no plane");
        assert!(matches!(
            error,
            FeatureError::Parameter(ParameterError::PlaneUndetermined)
        ));
    }
}

#[test]
fn a_plane_at_an_angle_about_a_base_axis_is_the_plane_about_a_line_along_it() {
    let (mut part, _, [line, _, _]) = sketch_of_objects();
    // The line of the sketch runs from the origin along X: the base axis X is the same line.
    let from_top = Some(AngleFrom::Plane(PlaneChoice::Base(BasePlane::Top)));
    for (angle, reverse) in [(0.0, false), (0.4, false), (0.4, true), (2.5, false)] {
        let about = |line: crate::AxisChoice| PlaneDefinition::AtAngle {
            line,
            from: from_top.clone(),
            angle,
            reverse,
        };
        let on_line = made(&mut part, about(crate::AxisChoice::On(line.clone()))).expect("a plane");
        let on_axis = made(&mut part, about(crate::AxisChoice::Base(crate::BaseAxis::X))).expect("a plane");
        assert!(on_axis.z().dist(on_line.z()) < 1e-12, "{on_axis:?} {on_line:?}");
        assert!(
            on_axis.origin().dist(on_line.origin()) < 1e-12,
            "{on_axis:?} {on_line:?}"
        );
    }
    // At a quarter turn from Top, its normal reversed (−Z) turned about X: X × −Z = Y.
    let frame = made(
        &mut part,
        PlaneDefinition::AtAngle {
            line: crate::AxisChoice::Base(crate::BaseAxis::X),
            from: from_top,
            angle: std::f64::consts::FRAC_PI_2,
            reverse: false,
        },
    )
    .expect("a plane");
    assert_plane(&frame, Vec3::Y, Vec3::ZERO);
}

#[test]
fn a_plane_at_an_angle_about_an_object_that_gives_no_line_fails() {
    let (mut part, _, _) = sketch_of_objects();
    let sketch = {
        let state = part.state_after(0).expect("computed");
        Reference::new(state, part.features()[0].name().clone()).expect("the sketch exists")
    };
    let error = made(
        &mut part,
        PlaneDefinition::AtAngle {
            line: crate::AxisChoice::On(sketch),
            from: None,
            angle: 0.0,
            reverse: false,
        },
    )
    .expect_err("a sketch gives only a normal");
    assert!(matches!(error, FeatureError::Parameter(ParameterError::NoAxis { .. })));
}

#[test]
fn the_angle_of_a_plane_about_a_base_axis_has_no_circle_to_lie_on() {
    let (mut part, _, _) = sketch_of_objects();
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::AtAngle {
        line: crate::AxisChoice::Base(crate::BaseAxis::Y),
        from: None,
        angle: 0.7,
        reverse: false,
    };
    let at = part.insert(Feature::Plane(PlaneFeature::new(name, definition, false)));
    part.regenerate(at).expect("a plane");
    assert!(locations_at(&part, at).is_empty());
}

#[test]
fn the_angle_of_a_plane_lies_in_the_plane_on_a_circle_about_its_line() {
    let (mut part, _, [line, _, _]) = sketch_of_objects();
    let name = part.new_feature_name(Token::Plane);
    let angle = 0.7;
    for reverse in [false, true] {
        let definition = PlaneDefinition::AtAngle {
            line: crate::AxisChoice::On(line.clone()),
            from: None,
            angle,
            reverse,
        };
        let at = part.insert(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)));
        part.regenerate(at).expect("a plane");
        let frame = plane_frame(&part, at);
        let locations = locations_at(&part, at);
        let [location] = locations.as_slice() else {
            panic!("one number: {locations:?}");
        };
        assert_eq!(location.parameter, FeatureParameter::Angle);
        let point = location.geometry.point(angle);
        assert!(
            (point - frame.origin()).dot(frame.z()).abs() < 1e-12,
            "{point:?} {frame:?}"
        );
        part.remove(at);
    }
}

/// A spline through `points` in a 3D sketch of `part`.
fn spline_through(part: &mut Part, points: &[Vec3]) -> Reference {
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|&position| SketchEdit::AddPoint { position })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..points.len())
                .map(|edit| SketchRef::Created { edit, index: 0 })
                .collect(),
            ends: CubicEnds::Open([None, None]),
            nodes: None,
        }),
        construction: false,
    });
    let names = spatial_sketch(part, &edits);
    let name = names.last().expect("the spline")[0].clone();
    Reference::new(part.current(), name).expect("the spline exists")
}

#[test]
fn a_plane_of_curves_holds_them_and_takes_the_side_of_their_sketch() {
    let (mut part, _, [line, high, ring]) = sketch_of_objects();
    let of = |curves: &[&Reference]| PlaneDefinition::OfCurves {
        curves: curves.iter().map(|&curve| curve.clone()).collect(),
    };
    for curves in [vec![&ring], vec![&line, &high], vec![&line, &ring]] {
        let at = {
            let name = part.new_feature_name(Token::Plane);
            part.insert(Feature::Plane(PlaneFeature::new(name, of(&curves), false)))
        };
        part.regenerate(at).expect("a plane");
        assert_plane(&plane_frame(&part, at), Vec3::Z, Vec3::ZERO);
        assert_eq!(part.warnings(at), &[], "the curves are flat");
    }
    // One line lies in every plane through it, and no curve gives none.
    for curves in [vec![&line], vec![]] {
        let failure = made(&mut part, of(&curves)).expect_err("no plane");
        assert!(
            matches!(failure, FeatureError::Parameter(ParameterError::PlaneUndetermined)),
            "{failure:?}"
        );
    }
}

#[test]
fn a_plane_of_the_edge_of_a_planar_face_faces_out_of_the_material() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(5.0, 0.0, 2.0));
    let region = region_reference(&part, at, 0);
    let name = part.new_feature_name(Token::Extrude);
    let at = part.insert(extrude(name, vec![region], 9.0));
    part.regenerate(at).expect("a cylinder");
    let world = part.current().world();
    let rims: Vec<Name> = world
        .edges()
        .iter()
        .filter_map(|(_, edge)| edge.name().cloned())
        .collect();
    assert_eq!(rims.len(), 2, "the two rims of a cylinder");
    let mut normals: Vec<f64> = rims
        .into_iter()
        .map(|rim| {
            let curves = vec![Reference::new(part.current(), rim).expect("the rim exists")];
            let frame = made(&mut part, PlaneDefinition::OfCurves { curves }).expect("a plane");
            assert!(frame.z().cross(Vec3::Z).length() < 1e-12, "{frame:?}");
            assert!(
                (frame.origin().z - if frame.z().z > 0.0 { 9.0 } else { 0.0 }).abs() < 1e-12,
                "{frame:?}"
            );
            frame.z().z
        })
        .collect();
    normals.sort_by(f64::total_cmp);
    assert!(
        (normals[0] + 1.0).abs() < 1e-12 && (normals[1] - 1.0).abs() < 1e-12,
        "{normals:?}"
    );
}

#[test]
fn curves_that_are_not_quite_flat_give_the_nearest_plane_with_a_warning_and_twisted_ones_none() {
    // An arch 40 long and 5 high whose middle points lie `h` to either side of z = 0.
    let arch = |h: f64| {
        [
            Vec3::ZERO,
            Vec3::new(10.0, 4.0, h),
            Vec3::new(20.0, 5.0, 0.0),
            Vec3::new(30.0, 4.0, -h),
            Vec3::new(40.0, 0.0, 0.0),
        ]
    };
    let mut part = Part::new(Arc::new(Collect::default()));
    let nearly = spline_through(&mut part, &arch(0.02));
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::OfCurves { curves: vec![nearly] };
    let at = part.insert(Feature::Plane(PlaneFeature::new(name, definition, false)));
    part.regenerate(at).expect("the nearest plane");
    let frame = plane_frame(&part, at);
    assert!((frame.z() - Vec3::Z).length() < 0.02, "it faces as Top does: {frame:?}");
    let [FeatureWarning::PlaneNearCurves { deviation }] = part.warnings(at) else {
        panic!("one warning, got {:?}", part.warnings(at));
    };
    assert!(*deviation > 0.002 && *deviation <= 0.025, "{deviation}");
    let twisted = spline_through(&mut part, &arch(4.0));
    let failure = made(&mut part, PlaneDefinition::OfCurves { curves: vec![twisted] }).expect_err("twisted");
    assert!(
        matches!(failure, FeatureError::Parameter(ParameterError::CurvesInNoPlane { deviation }) if deviation > 0.1),
        "{failure:?}"
    );
}

#[test]
fn every_reference_of_a_definition_can_be_refreshed_and_keeps_its_place() {
    let (_, points, [line, second, _]) = sketch_of_objects();
    let name = Name::numbered(None, Token::Plane, 1);
    let on = |i: usize| PointChoice::On(points[i].clone());
    let plane = PlaneChoice::On(points[3].clone());
    let definitions = [
        (
            PlaneDefinition::ThroughPoint {
                base: plane.clone(),
                point: on(0),
            },
            2,
        ),
        (
            PlaneDefinition::ThreePoints {
                points: [on(0), PointChoice::Origin, on(1)],
            },
            2,
        ),
        (
            PlaneDefinition::NormalToLine {
                line: line.clone(),
                point: on(0),
            },
            2,
        ),
        (
            PlaneDefinition::NormalToCurve {
                curve: line.clone(),
                point: PointChoice::Origin,
            },
            1,
        ),
        (
            PlaneDefinition::OfCurves {
                curves: vec![line.clone(), second.clone()],
            },
            2,
        ),
        (
            PlaneDefinition::Middle {
                of: PlaneMiddle::Planes {
                    first: plane.clone(),
                    second: PlaneChoice::Base(BasePlane::Top),
                    other_bisector: false,
                },
            },
            1,
        ),
        (
            PlaneDefinition::Middle {
                of: PlaneMiddle::Line { line: line.clone() },
            },
            1,
        ),
        (
            PlaneDefinition::Middle {
                of: PlaneMiddle::Points {
                    first: on(0),
                    second: on(1),
                },
            },
            2,
        ),
        (
            PlaneDefinition::AtAngle {
                line: crate::AxisChoice::On(line.clone()),
                from: Some(AngleFrom::Line(second.clone())),
                angle: 0.0,
                reverse: false,
            },
            2,
        ),
    ];
    for (definition, count) in definitions {
        let mut feature = PlaneFeature::new(name.clone(), definition, false);
        assert_eq!(feature.references().len(), count);
        let fresh = points[2].clone();
        for index in 0..count {
            feature.set_reference(index, fresh.clone());
            assert_eq!(feature.references()[index], &fresh);
        }
    }
}

#[test]
fn a_pattern_and_a_mirror_of_a_plane_make_planes_through_its_images() {
    let mut part = crate::tests::block().part;
    // The plane 10 behind Right, x = 10, copied twice 5 further along X, then turned a quarter about Z, then mirrored
    // in Front.
    let at = plane(&mut part, PlaneChoice::Base(BasePlane::Right), 10.0, false);
    let seed = crate::Seed::Planes(vec![plane_reference(&part, at)]);
    let linear = crate::PatternLayout::Linear {
        first: crate::LinearDirection {
            direction: crate::AxisChoice::Base(crate::BaseAxis::X),
            flip: false,
            spacing: 5.0,
            count: 3,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    };
    let name = part.new_feature_name(Token::LinearPattern);
    let pattern = crate::PatternFeature::new(name.clone(), linear, seed.clone(), Vec::new(), false);
    let patterned = part.insert(Feature::Pattern(pattern));
    part.regenerate(patterned).expect("the planes copy");
    let state = part.state_after(patterned).expect("computed");
    let plane_name = part.features()[at].name().clone();
    for (i, x) in [(2, 15.0), (3, 20.0)] {
        let copy = crate::CopyOf {
            owner: name.clone(),
            instance: Some(crate::PatternFeature::instance_name(&name, (i, 1))),
        };
        let frame = state.plane(&copy.copied(&plane_name)).expect("the copy").frame;
        assert!(near(frame.origin(), Vec3::new(x, 0.0, 0.0)), "{frame:?}");
        assert!(near(frame.z(), plane_frame(&part, at).z()));
    }
    let name = part.new_feature_name(Token::Mirror);
    let mirror = crate::MirrorFeature::new(name.clone(), PlaneChoice::Base(BasePlane::Right), seed, false);
    let mirrored = part.insert(Feature::Mirror(mirror));
    part.regenerate(mirrored).expect("the plane mirrors");
    let state = part.state_after(mirrored).expect("computed");
    let copy = crate::CopyOf {
        owner: name,
        instance: None,
    };
    let frame = state.plane(&copy.copied(&plane_name)).expect("the image").frame;
    assert!(near(frame.origin(), Vec3::new(-10.0, 0.0, 0.0)), "{frame:?}");
    assert!(!frame.is_mirrored(), "the frame of a plane is right-handed");
}

/// Inserts a fixed plane through `point` with the normal `normal` at the marker and regenerates from it; returns its
/// index and the failure of the regeneration, if any.
fn fixed_plane(part: &mut Part, point: Vec3, normal: Vec3) -> (usize, Option<FeatureError>) {
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Fixed { point, normal };
    let at = part.insert(Feature::Plane(PlaneFeature::new(name, definition, false)));
    (at, part.regenerate(at).err().map(|f| f.error))
}

#[test]
fn a_fixed_plane_has_the_frame_of_the_offset_plane_it_coincides_with() {
    // The general case, an offset from Top by 7, against the value: a plane through any point at z = 7 along Z.
    let mut part = block().part;
    let offset = plane(&mut part, PlaneChoice::Base(BasePlane::Top), 7.0, false);
    let (fixed, error) = fixed_plane(&mut part, Vec3::new(3.0, -4.0, 7.0), Vec3::Z);
    assert!(error.is_none(), "{error:?}");
    let (a, b) = (plane_frame(&part, offset), plane_frame(&part, fixed));
    assert!(a.origin().dist(b.origin()) < LINEAR_RESOLUTION);
    assert!(a.z().dist(b.z()) < LINEAR_RESOLUTION && a.x().dist(b.x()) < LINEAR_RESOLUTION);
    assert!(
        part.features()[fixed].references().is_empty(),
        "a value refers to nothing"
    );
}

#[test]
fn a_fixed_plane_whose_normal_is_no_unit_vector_is_undetermined() {
    for normal in [Vec3::Z * 2.0, Vec3::ZERO, Vec3::new(f64::NAN, 0.0, 1.0)] {
        let mut part = block().part;
        let (_, error) = fixed_plane(&mut part, Vec3::ZERO, normal);
        assert!(
            matches!(error, Some(FeatureError::Parameter(ParameterError::PlaneUndetermined))),
            "{normal:?}: {error:?}"
        );
    }
}
