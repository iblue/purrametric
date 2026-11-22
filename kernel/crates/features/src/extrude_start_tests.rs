//! Tests of the start of the extrude: an extrusion from a plane parallel to the sketch is the extrusion of the same
//! profile sketched in that plane (on a construction plane at the distance), for every extent and both directions;
//! an offset of 0 is the extrusion from the sketch; the ends up to a vertex and through all measure from the start
//! plane; the lengths lie on lines from it; a surface starts there too.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_sketch::SketchEdit;

use crate::prelude::*;
use crate::tests::{
    Collect, distance_to_role, heights_of_last, locations_at, near, rectangle, region_reference, sketch_on,
};
use crate::{
    BasePlane, EndCondition, EndObject, ExtrudeExtent, ExtrudeFeature, ExtrudeStart, Feature, FeatureError,
    FeatureParameter, ParameterError, Part, PlaneChoice, PlaneDefinition, PlaneFeature, ProfileResult, State,
    ToolOperation,
};

fn new_part() -> Part {
    Part::new(Arc::new(Collect::default()))
}

/// Extrudes the first region of the sketch at `sketch` by `extent` (`flip` against the normal) from `start`, building
/// `result`; the index of the extrusion or the error.
fn extrude_from(
    part: &mut Part,
    sketch: usize,
    extent: ExtrudeExtent,
    flip: bool,
    start: ExtrudeStart,
    result: ProfileResult,
) -> Result<usize, FeatureError> {
    let region = region_reference(part, sketch, 0);
    let name = part.new_feature_name(Token::Extrude);
    let feature = ExtrudeFeature::new(name, vec![region], extent, flip, result).with_start(start);
    let at = part.insert(Feature::Extrude(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// A new solid of the first region of the sketch at `sketch`.
fn solid_from(
    part: &mut Part,
    sketch: usize,
    extent: ExtrudeExtent,
    flip: bool,
    start: ExtrudeStart,
) -> Result<usize, FeatureError> {
    let result = ProfileResult::Solid(ToolOperation::NewBody);
    extrude_from(part, sketch, extent, flip, start, result)
}

/// The volume of the newest body of `state`.
fn volume(state: &State) -> f64 {
    let body = state.world().body(*state.bodies().last().expect("a body"));
    body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume
}

/// A sketch of `edits` on the construction plane `distance` above Top; its index.
fn sketch_above_top(part: &mut Part, distance: f64, edits: &[SketchEdit]) -> usize {
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Top),
        distance: distance.abs(),
        reverse: distance < 0.0,
    };
    let plane = part.insert(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)));
    part.regenerate(plane).expect("the plane regenerates");
    let reference = Reference::new(part.state_after(plane).expect("computed"), name).expect("the plane");
    sketch_on(part, PlaneChoice::On(reference), edits)
}

/// The extents the tests run through: one side, two sides, symmetric.
fn extents() -> [ExtrudeExtent; 3] {
    [
        ExtrudeExtent::OneSide(EndCondition::Blind(3.0)),
        ExtrudeExtent::TwoSides {
            first: EndCondition::Blind(3.0),
            second: EndCondition::Blind(2.0),
        },
        ExtrudeExtent::Symmetric(4.0),
    ]
}

#[test]
fn an_extrusion_from_an_offset_is_the_extrusion_of_the_profile_sketched_at_the_offset() {
    let square = rectangle(0.0, 0.0, 4.0, 4.0);
    for distance in [2.5, -6.0] {
        for flip in [false, true] {
            for extent in extents() {
                let mut part = new_part();
                let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &square);
                let at = solid_from(&mut part, sketch, extent.clone(), flip, ExtrudeStart::Offset(distance))
                    .expect("extrudes");
                let state = part.state_after(at).expect("computed");
                let (low, high) = heights_of_last(state);
                let offset_volume = volume(state);

                // The general case: the square sketched in the start plane, extruded from there.
                let mut part = new_part();
                let along = if flip { -distance } else { distance };
                let moved = sketch_above_top(&mut part, along, &square);
                let at = solid_from(&mut part, moved, extent.clone(), flip, ExtrudeStart::Sketch).expect("extrudes");
                let state = part.state_after(at).expect("computed");
                let (expected_low, expected_high) = heights_of_last(state);
                let case = format!("{extent:?} from {distance} flip {flip}");
                assert!(
                    near(low, expected_low) && near(high, expected_high),
                    "{case}: {low} {high}"
                );
                assert!((offset_volume - volume(state)).abs() < 1e-9, "{case}");
            }
        }
    }
}

#[test]
fn an_offset_of_0_is_the_extrusion_from_the_sketch() {
    for extent in extents() {
        let mut volumes = Vec::new();
        for start in [ExtrudeStart::Sketch, ExtrudeStart::Offset(0.0)] {
            let mut part = new_part();
            let sketch = sketch_on(
                &mut part,
                PlaneChoice::Base(BasePlane::Top),
                &rectangle(0.0, 0.0, 4.0, 4.0),
            );
            let at = solid_from(&mut part, sketch, extent.clone(), false, start).expect("extrudes");
            let state = part.state_after(at).expect("computed");
            volumes.push((heights_of_last(state), volume(state)));
        }
        assert_eq!(volumes[0], volumes[1], "{extent:?}");
    }
}

#[test]
fn the_cap_at_the_start_lies_in_the_start_plane_and_keeps_its_name() {
    let mut part = new_part();
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 4.0, 4.0),
    );
    let one = ExtrudeExtent::OneSide(EndCondition::Blind(3.0));
    let at = solid_from(&mut part, sketch, one, false, ExtrudeStart::Offset(5.0)).expect("extrudes");
    let state = part.state_after(at).expect("computed");
    let feature = part.features()[at].name();
    let start = distance_to_role(state, feature, Token::Start, Vec3::new(2.0, 2.0, 5.0));
    let end = distance_to_role(state, feature, Token::End, Vec3::new(2.0, 2.0, 8.0));
    assert!(start < LINEAR_RESOLUTION && end < LINEAR_RESOLUTION, "{start} {end}");
}

#[test]
fn the_point_at_each_length_lies_on_the_cap_where_its_side_ends_from_the_start_plane() {
    let mut part = new_part();
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 4.0, 4.0),
    );
    let cases = [
        (extents()[0].clone(), vec![(FeatureParameter::Extent, 3.0, Token::End)]),
        (
            extents()[1].clone(),
            vec![
                (FeatureParameter::First, 3.0, Token::End),
                (FeatureParameter::Second, 2.0, Token::Start),
            ],
        ),
        (extents()[2].clone(), vec![(FeatureParameter::Extent, 4.0, Token::End)]),
    ];
    for (extent, expected) in cases {
        for flip in [false, true] {
            part.set_rollback(sketch + 1);
            let at = solid_from(&mut part, sketch, extent.clone(), flip, ExtrudeStart::Offset(5.0)).expect("extrudes");
            let locations = locations_at(&part, at);
            let state = part.state_after(at).expect("computed");
            let feature = part.features()[at].name();
            assert_eq!(locations.len(), expected.len(), "{extent:?}");
            let start = if flip { -5.0 } else { 5.0 };
            for (location, &(parameter, value, role)) in locations.iter().zip(&expected) {
                assert_eq!(location.parameter, parameter);
                assert!(
                    location
                        .geometry
                        .point(0.0)
                        .coincides(Vec3::new(2.0, 2.0, start), LINEAR_RESOLUTION),
                    "{extent:?} flip {flip}: the value 0 lies in the start plane"
                );
                let distance = distance_to_role(state, feature, role, location.geometry.point(value));
                assert!(distance < LINEAR_RESOLUTION, "{extent:?} flip {flip}: {distance}");
            }
        }
    }
}

#[test]
fn an_end_up_to_a_vertex_is_measured_from_the_start_plane() {
    // A point 7 above Top: from a start 2 above Top the side is 5 long; from a start 9 above Top it lies behind.
    let mut part = new_part();
    let marks = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &[SketchEdit::AddPoint {
            position: Vec3::new(3.0, 7.0, 0.0),
        }],
    );
    let state = part.state_after(marks).expect("computed");
    let sketch = &state.sketch(part.features()[marks].name()).expect("the sketch").sketch;
    let point = sketch
        .points()
        .filter(|&(id, _)| id != sketch.origin())
        .map(|(_, p)| p.name.clone())
        .next()
        .expect("the point");
    let point = Reference::new(state, point).expect("the point exists");
    let square = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 2.0, 2.0),
    );
    let up = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Vertex(point.clone())));
    let at = solid_from(&mut part, square, up.clone(), false, ExtrudeStart::Offset(2.0)).expect("extrudes");
    let (low, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(low, 2.0) && near(high, 7.0), "{low} {high}");
    part.set_rollback(square + 1);
    let behind = solid_from(&mut part, square, up, false, ExtrudeStart::Offset(9.0)).expect_err("behind");
    assert!(
        matches!(&behind, FeatureError::Parameter(ParameterError::EndOnWrongSide { vertex, distance })
            if vertex == point.name() && near(*distance, -2.0)),
        "{behind:?}"
    );
}

#[test]
fn an_end_through_all_finds_nothing_to_go_through_beyond_the_bodies() {
    // A block 5 high on Top; a cut through all upwards from a start 8 above its bottom finds nothing ahead.
    let mut part = new_part();
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 10.0, 10.0),
    );
    let block = solid_from(
        &mut part,
        sketch,
        ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
        false,
        ExtrudeStart::Sketch,
    )
    .expect("the block");
    let state = part.state_after(block).expect("computed");
    let body = Reference::new(state, state.world().body(state.bodies()[0]).name().clone()).expect("the block");
    let hole = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(2.0, 2.0, 2.0, 2.0),
    );
    let through = ExtrudeExtent::OneSide(EndCondition::ThroughAll);
    let cut = ProfileResult::Solid(ToolOperation::Remove(vec![body.clone()]));
    let nothing = extrude_from(
        &mut part,
        hole,
        through.clone(),
        false,
        ExtrudeStart::Offset(8.0),
        cut.clone(),
    )
    .expect_err("the block lies behind the start plane");
    assert!(
        matches!(nothing, FeatureError::Parameter(ParameterError::BodiesBehindSketch { distance }) if near(distance, -3.0)),
        "{nothing:?}"
    );
    // From a start 1 above the bottom the cut goes through the rest of the block: 1 of the 5 remains below it.
    part.set_rollback(hole + 1);
    let at = extrude_from(&mut part, hole, through, false, ExtrudeStart::Offset(1.0), cut).expect("cuts");
    let left = volume(part.state_after(at).expect("computed"));
    assert!((left - (500.0 - 4.0 * 4.0)).abs() < 1e-6, "{left}");
}

#[test]
fn a_surface_starts_in_the_start_plane() {
    let mut part = new_part();
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 4.0, 4.0),
    );
    let one = ExtrudeExtent::OneSide(EndCondition::Blind(3.0));
    let at = extrude_from(
        &mut part,
        sketch,
        one,
        true,
        ExtrudeStart::Offset(2.0),
        ProfileResult::Surface,
    )
    .expect("extrudes");
    let state = part.state_after(at).expect("computed");
    let (low, high) = heights_of_last(state);
    assert!(near(low, -5.0) && near(high, -2.0), "{low} {high}");
    let sheet = state.world().body(*state.bodies().last().expect("the sheet"));
    let area = sheet.area(LINEAR_RESOLUTION).expect("converges");
    assert!((area - 4.0 * 4.0 * 3.0).abs() < 1e-9, "{area}");
}
