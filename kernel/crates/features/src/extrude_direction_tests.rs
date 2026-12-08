//! Tests of the direction of the extrude: along a line oblique to the sketch every length is measured along the line
//! and the caps stay parallel to the sketch, for a blind end, two sides, a symmetric extent, an end up to a vertex and
//! up to the next body, and for sheets; a direction along the normal, either way round, against the extrusion without
//! one; the reference of the direction among the others; and the failures of a direction in the plane of the sketch
//! and of a draft along an oblique direction.

use std::f64::consts::FRAC_1_SQRT_2;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_sketch::{EntityGeometry, LineEntity, SketchEdit};

use crate::prelude::*;
use crate::tests::{Collect, created, rectangle, region_reference, sketch_on};
use crate::{
    AxisChoice, BaseAxis, BasePlane, Draft, EndCondition, EndObject, ExtrudeExtent, ExtrudeFeature, Feature,
    FeatureError, OperationError, ParameterError, Part, PlaneChoice, ProfileResult, State, ToolOperation,
};
use pm_operations::SweepError;

fn new_part() -> Part {
    Part::new(Arc::new(Collect::default()))
}

/// A sketch on Front with the line from `from` to `to` in its coordinates (x along X, y along Z); the reference to the
/// line.
fn line_on_front(part: &mut Part, from: (f64, f64), to: (f64, f64)) -> Reference {
    let edits = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(from.0, from.1, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(to.0, to.1, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(0),
                end: created(1),
            }),
            construction: false,
        },
    ];
    let at = sketch_on(part, PlaneChoice::Base(BasePlane::Front), &edits);
    let line = Name::numbered(Some(part.features()[at].name().clone()), Token::Line, 1);
    Reference::new(part.state_after(at).expect("computed"), line).expect("the line")
}

/// Extrudes the first region of the sketch at `sketch` by `extent` along `direction` with `flip`, building `result`;
/// the index of the extrusion or the error.
fn extrude_along(
    part: &mut Part,
    sketch: usize,
    extent: ExtrudeExtent,
    direction: Option<AxisChoice>,
    flip: bool,
    result: ProfileResult,
) -> Result<usize, FeatureError> {
    let region = region_reference(part, sketch, 0);
    let name = part.new_feature_name(Token::Extrude);
    let feature = ExtrudeFeature::new(name, vec![region], extent, flip, result).with_direction(direction);
    let at = part.insert(Feature::Extrude(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// A part with the square of side 2 at the origin on Top and the line on Front from (0, 0) to (1, 1), the direction
/// (1, 0, 1) / √2; the index of the sketch of the square and the reference to the line.
fn square_and_slant() -> (Part, usize, Reference) {
    let mut part = new_part();
    let line = line_on_front(&mut part, (0.0, 0.0), (1.0, 1.0));
    let square = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 2.0, 2.0),
    );
    (part, square, line)
}

fn solid() -> ProfileResult {
    ProfileResult::Solid(ToolOperation::NewBody)
}

/// The volume, the area and the box of the newest body of `state`.
fn measured(state: &State) -> (f64, f64, pm_numerics::Box3) {
    let body = state.world().body(*state.bodies().last().expect("a body"));
    let volume = match body.kind() {
        pm_topology::BodyKind::Solid => body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume,
        pm_topology::BodyKind::Sheet => 0.0,
    };
    let area = body.area(LINEAR_RESOLUTION).expect("converges");
    (volume, area, body.bounding_box(&pm_numerics::Transform::IDENTITY))
}

fn assert_close(got: f64, expected: f64) {
    assert!(
        (got - expected).abs() <= 1e-7 * expected.abs().max(1.0),
        "{got} instead of {expected}"
    );
}

/// The names of the faces of `state` without the name of the feature `feature`, which differs between two extrusions
/// of the same sketch, sorted.
fn face_names(state: &State, feature: &Name) -> Vec<String> {
    let creator = feature.to_text();
    let mut names: Vec<String> = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().to_text().replacen(&creator, "", 1))
        .collect();
    names.sort();
    names
}

#[test]
fn a_blind_end_along_an_oblique_line_is_its_length_along_the_line() {
    // The square of side 2 along (1, 0, 1) / √2 by 5: the side edges are 5 long, the cap at the end lies 5 / √2 above
    // Top and is shifted by as much along X: the volume is 4 · 5 / √2.
    let (mut part, square, line) = square_and_slant();
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    let at = extrude_along(&mut part, square, blind, Some(AxisChoice::On(line)), false, solid()).expect("extrudes");
    let rise = 5.0 * FRAC_1_SQRT_2;
    let (volume, _, bounds) = measured(part.state_after(at).expect("computed"));
    assert_close(volume, 4.0 * rise);
    assert_close(bounds.max.z, rise);
    assert_close(bounds.max.x, 2.0 + rise);
    assert!(bounds.min.z.abs() < 1e-9 && bounds.min.x.abs() < 1e-9, "{bounds:?}");
    let roles: Vec<Token> = crate::tests::roles_of(part.state_after(at).expect("computed"), part.features()[at].name());
    assert_eq!(roles, vec![Token::Side, Token::Start, Token::End]);
}

#[test]
fn a_direction_along_the_normal_either_way_is_the_extrusion_without_one() {
    // The special case against the general one: the z axis, and a line on Front pointing down, are turned to the side
    // of the normal of Top and give the same body, faces and names as no direction; with flip all go down.
    let mut part = new_part();
    let down = line_on_front(&mut part, (5.0, 1.0), (5.0, 0.0));
    let square = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 2.0, 2.0),
    );
    for flip in [false, true] {
        let blind = ExtrudeExtent::OneSide(EndCondition::Blind(3.0));
        let plain = extrude_along(&mut part, square, blind.clone(), None, flip, solid()).expect("extrudes");
        let expected = measured(part.state_after(plain).expect("computed"));
        let expected_names = face_names(
            part.state_after(plain).expect("computed"),
            part.features()[plain].name(),
        );
        for direction in [AxisChoice::Base(BaseAxis::Z), AxisChoice::On(down.clone())] {
            part.set_rollback(square + 1);
            let at = extrude_along(&mut part, square, blind.clone(), Some(direction), flip, solid()).expect("extrudes");
            let state = part.state_after(at).expect("computed");
            let got = measured(state);
            assert_close(got.0, expected.0);
            assert_close(got.1, expected.1);
            assert!(got.2.min.dist(expected.2.min) < 1e-9 && got.2.max.dist(expected.2.max) < 1e-9);
            assert_eq!(face_names(state, part.features()[at].name()), expected_names);
        }
        part.set_rollback(square + 1);
    }
}

#[test]
fn two_sides_and_a_symmetric_extent_go_along_the_line_and_against_it() {
    let (mut part, square, line) = square_and_slant();
    let along = Some(AxisChoice::On(line));
    let two = ExtrudeExtent::TwoSides {
        first: EndCondition::Blind(4.0),
        second: EndCondition::Blind(2.0),
    };
    let at = extrude_along(&mut part, square, two, along.clone(), false, solid()).expect("extrudes");
    let (volume, _, bounds) = measured(part.state_after(at).expect("computed"));
    assert_close(volume, 4.0 * 6.0 * FRAC_1_SQRT_2);
    assert_close(bounds.max.z, 4.0 * FRAC_1_SQRT_2);
    assert_close(bounds.min.z, -2.0 * FRAC_1_SQRT_2);
    assert_close(bounds.min.x, -2.0 * FRAC_1_SQRT_2);

    part.set_rollback(square + 1);
    let symmetric = ExtrudeExtent::Symmetric(6.0);
    let at = extrude_along(&mut part, square, symmetric, along, false, solid()).expect("extrudes");
    let (volume, _, bounds) = measured(part.state_after(at).expect("computed"));
    assert_close(volume, 4.0 * 6.0 * FRAC_1_SQRT_2);
    assert_close(bounds.max.z, 3.0 * FRAC_1_SQRT_2);
    assert_close(bounds.min.z, -3.0 * FRAC_1_SQRT_2);
}

#[test]
fn an_end_up_to_a_vertex_along_an_oblique_line_ends_in_the_plane_of_the_point() {
    // The point (0, 7) on Front lies 7 above Top: the square ends there, 7 √2 along the line, its volume 4 · 7.
    let (mut part, square, _) = square_and_slant();
    let marks = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &[SketchEdit::AddPoint {
            position: Vec3::new(0.0, 7.0, 0.0),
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
    let line = line_on_front(&mut part, (0.0, 0.0), (1.0, 1.0));
    let up = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Vertex(point)));
    let at = extrude_along(&mut part, square, up, Some(AxisChoice::On(line)), false, solid()).expect("extrudes");
    let (volume, _, bounds) = measured(part.state_after(at).expect("computed"));
    assert_close(volume, 28.0);
    assert_close(bounds.max.z, 7.0);
    assert_close(bounds.max.x, 9.0);
}

#[test]
fn an_end_up_to_next_along_an_oblique_line_ends_at_the_face_ahead() {
    // A plate over x ∈ [−5, 30], y ∈ [−5, 10], z ∈ [10, 12]: the square along the line meets its bottom 10 above Top.
    let (mut part, _, line) = square_and_slant();
    let plate_on = PlaneChoice::Base(BasePlane::Top);
    let plate = sketch_on(&mut part, plate_on, &rectangle(-5.0, -5.0, 35.0, 15.0));
    let plate_extent = ExtrudeExtent::OneSide(EndCondition::Blind(2.0));
    let start = crate::ExtrudeStart::Offset(10.0);
    let region = region_reference(&part, plate, 0);
    let name = part.new_feature_name(Token::Extrude);
    let feature = ExtrudeFeature::new(name, vec![region], plate_extent, false, solid()).with_start(start);
    let at = part.insert(Feature::Extrude(feature));
    part.regenerate(at).expect("the plate regenerates");
    let square = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 2.0, 2.0),
    );
    let next = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Next));
    let at = extrude_along(&mut part, square, next, Some(AxisChoice::On(line)), false, solid()).expect("extrudes");
    let (volume, _, bounds) = measured(part.state_after(at).expect("computed"));
    assert_close(volume, 40.0);
    assert_close(bounds.max.z, 10.0);
}

#[test]
fn a_surface_along_an_oblique_line_has_sheets_as_long_as_the_line() {
    // The contour of the square along (1, 0, 1) / √2 by 5: the sides along X sweep 2 · 5 · sin 45°, those along Y
    // 2 · 5, as the cross product of the side with the direction says.
    let (mut part, square, line) = square_and_slant();
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    let at = extrude_along(
        &mut part,
        square,
        blind,
        Some(AxisChoice::On(line)),
        false,
        ProfileResult::Surface,
    )
    .expect("extrudes");
    let state = part.state_after(at).expect("computed");
    let area: f64 = state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b).area(LINEAR_RESOLUTION).expect("converges"))
        .sum();
    assert_close(area, 2.0 * 10.0 * FRAC_1_SQRT_2 + 2.0 * 10.0);
}

/// A sketch on Top with the lines from the origin to (2, 0) and to (1, 1), Line 1 and Line 2; the references to both.
fn two_lines_from_the_origin(part: &mut Part) -> (Reference, Reference) {
    let mut edits: Vec<SketchEdit> = [(0.0, 0.0), (2.0, 0.0), (1.0, 1.0)]
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for end in [1, 2] {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(0),
                end: created(end),
            }),
            construction: false,
        });
    }
    let at = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &edits);
    let sketch = part.features()[at].name().clone();
    let state = part.state_after(at).expect("computed");
    let line = |n| Reference::new(state, Name::numbered(Some(sketch.clone()), Token::Line, n)).expect("the line");
    (line(1), line(2))
}

/// The newest body of `state`: its area and the sign of the z of its normal at the middle of its first face.
fn flat_sheet(state: &State) -> (f64, f64) {
    let body = state.world().body(*state.bodies().last().expect("a body"));
    let face = body.faces().next().expect("a face");
    let uv = face.uv_box().center();
    (
        body.area(LINEAR_RESOLUTION).expect("converges"),
        face.normal(uv).z.signum(),
    )
}

#[test]
fn a_surface_along_a_direction_in_the_plane_of_its_sketch_is_the_sheet_in_the_plane() {
    // The line along X by 2 moved by 3 along (1, 1) / √2, the direction of the second line: the parallelogram of the
    // area 2 · 3 · sin 45° in the plane of Top, its front the contour × the direction, +z; reversed with `flip`, or
    // moved to both sides by a symmetric extent, it is the same sheet, its front −z or +z again.
    let area = 6.0 * FRAC_1_SQRT_2;
    for (extent, flip, front) in [
        (ExtrudeExtent::OneSide(EndCondition::Blind(3.0)), false, 1.0),
        (ExtrudeExtent::OneSide(EndCondition::Blind(3.0)), true, -1.0),
        (ExtrudeExtent::Symmetric(3.0), false, 1.0),
    ] {
        let mut part = new_part();
        let (profile, direction) = two_lines_from_the_origin(&mut part);
        let name = part.new_feature_name(Token::Extrude);
        let feature = ExtrudeFeature::new(name, vec![profile], extent, flip, ProfileResult::Surface)
            .with_direction(Some(AxisChoice::On(direction)));
        let at = part.insert(Feature::Extrude(feature));
        part.regenerate(at)
            .expect("a line moved across itself within its plane");
        let (sheet, facing) = flat_sheet(part.state_after(at).expect("computed"));
        assert_close(sheet, area);
        assert_eq!(facing, front, "{flip}");
    }
}

#[test]
fn a_direction_in_the_plane_of_the_sketch_fails_where_a_height_is_measured_and_for_a_line_along_it() {
    let extruded = |profile: usize, extent| {
        let mut part = new_part();
        let (line, direction) = two_lines_from_the_origin(&mut part);
        let profile = if profile == 1 { line } else { direction.clone() };
        let name = part.new_feature_name(Token::Extrude);
        let feature = ExtrudeFeature::new(name, vec![profile], extent, false, ProfileResult::Surface)
            .with_direction(Some(AxisChoice::On(direction)));
        let at = part.insert(Feature::Extrude(feature));
        part.regenerate(at).map_err(|f| f.error)
    };
    // An end through all measures the height over the plane, which a direction in it does not rise by.
    let error = extruded(1, ExtrudeExtent::OneSide(EndCondition::ThroughAll)).expect_err("a height over the plane");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::DirectionInSketchPlane)),
        "{error:?}"
    );
    // The line along the direction itself runs along its motion: no strip.
    let error = extruded(2, ExtrudeExtent::OneSide(EndCondition::Blind(3.0))).expect_err("a line along its motion");
    assert!(
        matches!(&error, FeatureError::Operation(failure)
            if matches!(failure.error, OperationError::Sweep(SweepError::TooShort(_)))),
        "{error:?}"
    );
}

#[test]
fn the_direction_is_a_reference_after_the_ends_and_before_the_scope() {
    let named = |token, n| Reference::restore(EntityKind::Body, Name::numbered(None, token, n));
    let (region, first, second, axis, scope) = (
        named(Token::Region, 1),
        named(Token::Body, 2),
        named(Token::Body, 3),
        named(Token::Line, 4),
        named(Token::Body, 5),
    );
    let feature = ExtrudeFeature::new(
        Name::numbered(None, Token::Extrude, 9),
        vec![region.clone()],
        ExtrudeExtent::TwoSides {
            first: EndCondition::up_to(EndObject::Body(first.clone())),
            second: EndCondition::UpTo {
                object: EndObject::Body(second.clone()),
                offset: 1.0,
            },
        },
        false,
        ProfileResult::Solid(ToolOperation::Remove(vec![scope.clone()])),
    )
    .with_direction(Some(AxisChoice::On(axis.clone())));
    assert_eq!(feature.references(), vec![&region, &first, &second, &axis, &scope]);
    let mut renamed = feature.clone();
    let other = named(Token::Line, 6);
    renamed.set_reference(3, other.clone());
    assert_eq!(renamed.direction(), Some(&AxisChoice::On(other)));
}

#[test]
fn a_direction_in_the_plane_of_the_sketch_and_a_draft_along_an_oblique_one_fail() {
    let mut part = new_part();
    let flat = line_on_front(&mut part, (0.0, 0.0), (1.0, 0.0));
    let slant = line_on_front(&mut part, (0.0, 0.0), (1.0, 1.0));
    let square = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 2.0, 2.0),
    );
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    let error = extrude_along(
        &mut part,
        square,
        blind.clone(),
        Some(AxisChoice::On(flat)),
        false,
        solid(),
    )
    .expect_err("along X");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::DirectionInSketchPlane)),
        "{error:?}"
    );
    let drafted = |part: &mut Part, direction: AxisChoice| {
        part.set_rollback(square + 1);
        let region = region_reference(part, square, 0);
        let name = part.new_feature_name(Token::Extrude);
        let draft = Draft {
            angle: 5.0_f64.to_radians(),
            outward: true,
        };
        let feature = ExtrudeFeature::new(name, vec![region], blind.clone(), false, solid())
            .with_drafts(Some(draft), None)
            .with_direction(Some(direction));
        let at = part.insert(Feature::Extrude(feature));
        part.regenerate(at).map_err(|f| f.error)
    };
    let error = drafted(&mut part, AxisChoice::On(slant)).expect_err("a draft along the slant");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::DraftOblique)),
        "{error:?}"
    );
    drafted(&mut part, AxisChoice::Base(BaseAxis::Z)).expect("a draft along the normal");
}
