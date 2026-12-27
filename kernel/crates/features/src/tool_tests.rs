//! Tests of the features Revolve and Sweep over the part: volumes and names of full and partial turns, the extents,
//! a revolved cut, a sweep along a path of another sketch, and the failures a user can cause.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::FIT_ACCURACY;
use pm_numerics::{LINEAR_RESOLUTION, Vec3, sqrt};
use pm_sketch::{ArcEntity, CircleEntity, EllipseEntity, EntityGeometry, LineEntity, Sketch, SketchEdit};

use crate::prelude::*;
use crate::tests::{Collect, created, distance_to_role, failure, locations_at, rectangle};
use crate::{
    BasePlane, Feature, FeatureError, FeatureParameter, FeatureWarning, OperationError, ParameterError, Part,
    PlaneChoice, ProfileResult, RevolveExtent, RevolveFeature, SketchFeature, SweepFeature, ToolOperation,
};
use pm_operations::SweepError;

/// A sketch on `plane` from `edits`, inserted and regenerated; the names each edit created.
pub(crate) fn sketch_on(part: &mut Part, plane: BasePlane, edits: &[SketchEdit]) -> Vec<Vec<Name>> {
    let name = part.new_feature_name(Token::Sketch);
    let (sketch, names) = Sketch::new(name.clone(), plane.frame(false))
        .edit(edits)
        .expect("the sketch solves");
    let at = part.insert(Feature::Sketch(SketchFeature::new(
        name,
        PlaneChoice::Base(plane),
        false,
        sketch,
    )));
    part.regenerate(at).expect("the sketch regenerates");
    names
}

/// A reference to the object named `name` in the state after the last feature.
pub(crate) fn reference(part: &Part, name: &Name) -> Reference {
    let state = part.state_after(part.features().len() - 1).expect("computed");
    Reference::new(state, name.clone()).expect("the object exists")
}

/// The reference to region `region` of the last sketch.
pub(crate) fn region(part: &Part, region: usize) -> Reference {
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let name = state.sketches().last().expect("a sketch").regions[region].name.clone();
    reference(part, &name)
}

/// The edits of a rectangle with its lower left corner at (x, y) (those of [`rectangle`], edits 0–14) and a
/// construction line along the y axis of the sketch from (0, 0) to (0, 1) (edits 15–17, the line at 17).
pub(crate) fn rectangle_and_axis(x: f64, y: f64, width: f64, height: f64) -> Vec<SketchEdit> {
    let mut edits = rectangle(x, y, width, height);
    edits.push(SketchEdit::AddPoint { position: Vec3::ZERO });
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(0.0, 1.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(15),
            end: created(16),
        }),
        construction: true,
    });
    edits
}

/// A part with the rectangle [x, x + width] × [y, y + height] and the axis on Top, revolved by `extent` with
/// `operation`, regenerated; the names of the edits of the sketch.
fn revolved(x: f64, width: f64, extent: RevolveExtent, flip: bool) -> (Part, Vec<Vec<Name>>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let names = sketch_on(&mut part, BasePlane::Top, &rectangle_and_axis(x, 0.0, width, 10.0));
    let name = part.new_feature_name(Token::Revolve);
    let feature = RevolveFeature::new(
        name,
        vec![region(&part, 0)],
        reference(&part, &names[17][0]),
        extent,
        flip,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    part.insert(Feature::Revolve(feature));
    (part, names)
}

/// The volume of the single body after the last feature.
fn volume(part: &Part) -> f64 {
    let state = part.state_after(part.features().len() - 1).expect("computed");
    assert_eq!(state.bodies().len(), 1);
    let body = state.world().body(state.bodies()[0]);
    body.mass_properties(1e-10).expect("converges").volume
}

fn assert_close(value: f64, exact: f64) {
    assert!((value - exact).abs() <= 1e-8 * exact, "{value} against {exact}");
}

#[test]
fn a_rectangle_off_the_axis_revolves_into_a_named_tube() {
    let (mut part, names) = revolved(5.0, 10.0, RevolveExtent::OneSide(TAU), false);
    part.regenerate(1).expect("the revolution regenerates");
    assert_close(volume(&part), PI * (225.0 - 25.0) * 10.0);
    let state = part.state_after(1).expect("computed");
    let revolve = Name::numbered(None, Token::Revolve, 1);
    let mut faces: Vec<Name> = state.world().faces().iter().map(|(_, f)| f.name().clone()).collect();
    faces.sort();
    let mut expected: Vec<Name> = (4..8)
        .map(|i| Name::created(revolve.clone(), Token::Side, vec![names[i][0].clone()]))
        .collect();
    expected.sort();
    assert_eq!(faces, expected, "a full turn has no caps");
}

#[test]
fn every_extent_turns_its_share_of_the_tube_either_way() {
    let tube = PI * (225.0 - 25.0) * 10.0;
    let cases = [
        (RevolveExtent::OneSide(FRAC_PI_2), 0.25),
        (
            RevolveExtent::TwoSides {
                first: 1.0,
                second: 2.0,
            },
            3.0 / TAU,
        ),
        (RevolveExtent::Symmetric(PI), 0.5),
        (RevolveExtent::Symmetric(TAU), 1.0),
    ];
    for (extent, share) in cases {
        for flip in [false, true] {
            let (mut part, _) = revolved(5.0, 10.0, extent.clone(), flip);
            part.regenerate(1).expect("the revolution regenerates");
            assert_close(volume(&part), tube * share);
            let state = part.state_after(1).expect("computed");
            let caps = if share < 1.0 { 2 } else { 0 };
            assert_eq!(state.world().faces().live(), 4 + caps, "{extent:?}");
        }
    }
}

#[test]
fn the_point_at_each_angle_lies_on_the_cap_where_its_side_ends() {
    let cases = [
        (
            RevolveExtent::OneSide(FRAC_PI_2),
            vec![(FeatureParameter::Extent, FRAC_PI_2, Token::End)],
        ),
        (
            RevolveExtent::TwoSides {
                first: 1.0,
                second: 2.0,
            },
            vec![
                (FeatureParameter::First, 1.0, Token::End),
                (FeatureParameter::Second, 2.0, Token::Start),
            ],
        ),
        (
            RevolveExtent::Symmetric(PI),
            vec![(FeatureParameter::Extent, PI, Token::End)],
        ),
    ];
    for (extent, expected) in cases {
        for flip in [false, true] {
            let (mut part, _) = revolved(5.0, 10.0, extent.clone(), flip);
            part.regenerate(1).expect("the revolution regenerates");
            let locations = locations_at(&part, 1);
            let state = part.state_after(1).expect("computed");
            let feature = part.features()[1].name();
            assert_eq!(locations.len(), expected.len(), "{extent:?}");
            for (location, &(parameter, value, role)) in locations.iter().zip(&expected) {
                assert_eq!(location.parameter, parameter);
                let distance = distance_to_role(state, feature, role, location.geometry.point(value));
                assert!(distance < LINEAR_RESOLUTION, "{extent:?} flip {flip}: {distance}");
            }
        }
    }
}

#[test]
fn a_profile_whose_middle_lies_on_the_axis_has_no_circle_for_its_angle() {
    let (part, _) = revolved(-5.0, 10.0, RevolveExtent::OneSide(FRAC_PI_2), false);
    assert!(locations_at(&part, 1).is_empty());
}

#[test]
fn a_revolved_cut_removes_a_groove() {
    let (mut part, _) = revolved(5.0, 10.0, RevolveExtent::OneSide(TAU), false);
    part.regenerate(1).expect("the tube regenerates");
    let tube = reference(
        &part,
        &Name::created(Name::numbered(None, Token::Revolve, 1), Token::Body, vec![]),
    );
    let groove = sketch_on(&mut part, BasePlane::Top, &rectangle_and_axis(13.0, 4.0, 4.0, 2.0));
    let name = part.new_feature_name(Token::Revolve);
    let feature = RevolveFeature::new(
        name,
        vec![region(&part, 0)],
        reference(&part, &groove[17][0]),
        RevolveExtent::OneSide(TAU),
        false,
        ProfileResult::Solid(ToolOperation::Remove(vec![tube])),
    );
    let at = part.insert(Feature::Revolve(feature));
    part.regenerate(at).expect("the cut regenerates");
    assert_close(volume(&part), PI * (225.0 - 25.0) * 10.0 - PI * (225.0 - 169.0) * 2.0);
}

#[test]
fn failures_of_the_revolution() {
    let (mut part, _) = revolved(5.0, 10.0, RevolveExtent::OneSide(-1.0), false);
    let (_, error) = failure(&mut part, 1);
    assert!(matches!(
        error,
        FeatureError::Parameter(ParameterError::AngleNotPositive { angle }) if angle == -1.0
    ));
    let (mut part, _) = revolved(
        5.0,
        10.0,
        RevolveExtent::TwoSides {
            first: 4.0,
            second: 3.0,
        },
        false,
    );
    let (_, error) = failure(&mut part, 1);
    assert!(matches!(
        error,
        FeatureError::Parameter(ParameterError::AngleAboveFullTurn { angle }) if angle == 7.0
    ));
    let (mut part, _) = revolved(-5.0, 10.0, RevolveExtent::OneSide(1.0), false);
    let (_, error) = failure(&mut part, 1);
    match error {
        FeatureError::Operation(f) => assert_eq!(f.error, OperationError::Sweep(SweepError::CrossesAxis(0))),
        other => panic!("{other:?}"),
    }
    // An ellipse as the axis gives no line.
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut edits = rectangle(5.0, 0.0, 10.0, 10.0);
    for position in [
        Vec3::new(0.0, 20.0, 0.0),
        Vec3::new(3.0, 20.0, 0.0),
        Vec3::new(0.0, 21.0, 0.0),
    ] {
        edits.push(SketchEdit::AddPoint { position });
    }
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Ellipse(EllipseEntity {
            center: created(15),
            major: created(16),
            minor: created(17),
        }),
        construction: true,
    });
    let names = sketch_on(&mut part, BasePlane::Top, &edits);
    let feature = RevolveFeature::new(
        part.new_feature_name(Token::Revolve),
        vec![region(&part, 0)],
        reference(&part, &names[18][0]),
        RevolveExtent::OneSide(1.0),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    part.insert(Feature::Revolve(feature));
    let (_, error) = failure(&mut part, 1);
    assert!(matches!(
        error,
        FeatureError::Parameter(ParameterError::NoAxisLine { .. })
    ));
}

#[test]
fn the_axis_of_a_circle_turns_a_revolution_as_the_line_through_its_centre_along_its_normal() {
    // The general case: the construction line along the y axis of Top, flipped to run along −y. The circle on Front
    // about the origin has the normal of Front, −y, through the same point.
    let (mut along_line, _) = revolved(5.0, 10.0, RevolveExtent::OneSide(1.0), true);
    along_line
        .regenerate(1)
        .expect("the revolution about the line regenerates");
    let mut part = Part::new(Arc::new(Collect::default()));
    sketch_on(&mut part, BasePlane::Top, &rectangle(5.0, 0.0, 10.0, 10.0));
    let profile = region(&part, 0);
    let circle = [
        SketchEdit::AddPoint { position: Vec3::ZERO },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Circle(CircleEntity {
                center: created(0),
                radius: 1.0,
            }),
            construction: true,
        },
    ];
    let names = sketch_on(&mut part, BasePlane::Front, &circle);
    let feature = RevolveFeature::new(
        part.new_feature_name(Token::Revolve),
        vec![profile],
        reference(&part, &names[1][0]),
        RevolveExtent::OneSide(1.0),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    part.insert(Feature::Revolve(feature));
    part.regenerate(2).expect("the revolution about the circle regenerates");
    assert_close(volume(&part), volume(&along_line));
    assert_close(volume(&part), 0.5 * (225.0 - 25.0) * 10.0);
    let bounds = |part: &Part| {
        let state = part.state_after(part.features().len() - 1).expect("computed");
        state
            .world()
            .body(state.bodies()[0])
            .bounding_box(&pm_numerics::Transform::IDENTITY)
    };
    let (a, b) = (bounds(&part), bounds(&along_line));
    assert!(
        a.min.dist(b.min) < 1e-9 && a.max.dist(b.max) < 1e-9,
        "{a:?} against {b:?}"
    );
}

/// The edits of a path on Top: a line from `start` along +y by 10, then a quarter arc of radius 5 to the right,
/// tangent to it (edits 0–4 points, 5 the line, 6 the arc); without the arc if `bend` is false.
pub(crate) fn path(start: Vec3, bend: bool) -> Vec<SketchEdit> {
    let half = sqrt(0.5);
    let mut edits: Vec<SketchEdit> = [
        start,
        start + Vec3::new(0.0, 10.0, 0.0),
        start + Vec3::new(5.0, 10.0, 0.0),
        start + Vec3::new(5.0 - 5.0 * half, 10.0 + 5.0 * half, 0.0),
        start + Vec3::new(5.0, 15.0, 0.0),
    ]
    .into_iter()
    .map(|position| SketchEdit::AddPoint { position })
    .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(0),
            end: created(1),
        }),
        construction: false,
    });
    if bend {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Arc(ArcEntity {
                center: created(2),
                start: created(1),
                mid: created(3),
                end: created(4),
            }),
            construction: false,
        });
    }
    edits
}

/// The square [−1, 1]² on Front (through the origin, normal −y) and a path on Top in `part`, swept with `operation`
/// along the entities its edits `entities` created; the reference to the region of the square and the names of the
/// edits of the path.
fn sweep_square(
    part: &mut Part,
    path_edits: &[SketchEdit],
    entities: &[usize],
    twist: f64,
    operation: ToolOperation,
) -> (Reference, Vec<Vec<Name>>) {
    sweep_square_at(part, -1.0, path_edits, entities, twist, operation)
}

/// [`sweep_square`] of the square [x, x + 2] × [−1, 1] on Front.
fn sweep_square_at(
    part: &mut Part,
    x: f64,
    path_edits: &[SketchEdit],
    entities: &[usize],
    twist: f64,
    operation: ToolOperation,
) -> (Reference, Vec<Vec<Name>>) {
    sketch_on(part, BasePlane::Front, &rectangle(x, -1.0, 2.0, 2.0));
    let profile = region(part, 0);
    let names = sketch_on(part, BasePlane::Top, path_edits);
    let entities = entities.iter().map(|&i| reference(part, &names[i][0])).collect();
    let feature = SweepFeature::new(
        part.new_feature_name(Token::Sweep),
        vec![profile.clone()],
        entities,
        twist,
        ProfileResult::Solid(operation),
    );
    part.insert(Feature::Sweep(feature));
    (profile, names)
}

/// A part with the square swept along a path as a new body ([`sweep_square`]).
fn swept(path_edits: &[SketchEdit], entities: &[usize]) -> (Part, Vec<Vec<Name>>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (_, names) = sweep_square(&mut part, path_edits, entities, 0.0, ToolOperation::NewBody);
    (part, names)
}

/// A part with the square swept along a path as a new body, twisted by the whole angle `twist`.
fn swept_twisted(path_edits: &[SketchEdit], entities: &[usize], twist: f64) -> Part {
    let mut part = Part::new(Arc::new(Collect::default()));
    sweep_square(&mut part, path_edits, entities, twist, ToolOperation::NewBody);
    part
}

/// A part with the ring [100, 110] × [0, 10] turned about the y axis of Top, far from every other tool of these tests;
/// the reference to its body.
fn distant_ring() -> (Part, Reference) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let names = sketch_on(&mut part, BasePlane::Top, &rectangle_and_axis(100.0, 0.0, 10.0, 10.0));
    let feature = RevolveFeature::new(
        part.new_feature_name(Token::Revolve),
        vec![region(&part, 0)],
        reference(&part, &names[17][0]),
        RevolveExtent::OneSide(TAU),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    let at = part.insert(Feature::Revolve(feature));
    part.regenerate(at).expect("the ring regenerates");
    let body = Name::created(Name::numbered(None, Token::Revolve, 1), Token::Body, vec![]);
    let ring = reference(&part, &body);
    (part, ring)
}

/// Fails unless the last feature of `part` regenerates to [`ParameterError::NoContact`] with exactly the region
/// `expected`, which the marker of the tool that stayed apart finds.
fn assert_no_contact(part: &mut Part, expected: &Reference) {
    let last = part.features().len() - 1;
    match failure(part, last).1 {
        FeatureError::Parameter(ParameterError::NoContact(regions)) => {
            assert_eq!(regions, vec![expected.name().clone()]);
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_revolved_tool_that_stays_apart_is_found_with_and_without_caps() {
    for angle in [FRAC_PI_2, TAU] {
        let (mut part, ring) = distant_ring();
        let names = sketch_on(&mut part, BasePlane::Top, &rectangle_and_axis(5.0, 0.0, 10.0, 10.0));
        let profile = region(&part, 0);
        let feature = RevolveFeature::new(
            part.new_feature_name(Token::Revolve),
            vec![profile.clone()],
            reference(&part, &names[17][0]),
            RevolveExtent::OneSide(angle),
            false,
            ProfileResult::Solid(ToolOperation::Add(vec![ring])),
        );
        part.insert(Feature::Revolve(feature));
        assert_no_contact(&mut part, &profile);
    }
}

#[test]
fn a_swept_tool_that_stays_apart_is_found_with_and_without_caps() {
    // An open path has caps. A closed path, the circle of radius 10 about (10, 0) through the profile, has none.
    let around = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(10.0, 0.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Circle(CircleEntity {
                center: created(0),
                radius: 10.0,
            }),
            construction: false,
        },
    ];
    for (edits, entities) in [(path(Vec3::ZERO, true), vec![5, 6]), (around, vec![1])] {
        let (mut part, ring) = distant_ring();
        let operation = ToolOperation::Add(vec![ring]);
        let (profile, _) = sweep_square(&mut part, &edits, &entities, 0.0, operation);
        assert_no_contact(&mut part, &profile);
    }
}

#[test]
fn a_square_sweeps_along_a_line_and_a_bend_with_side_faces_per_segment() {
    let (mut part, names) = swept(&path(Vec3::ZERO, true), &[5, 6]);
    part.regenerate(0).expect("the sweep regenerates");
    assert_close(volume(&part), 4.0 * (10.0 + 5.0 * FRAC_PI_2));
    let state = part.state_after(2).expect("computed");
    // A side face per edge of the square and segment of the path, but the sides of the edges at z = ±1 lie on one
    // plane along the line and around the bend, and are merged: two faces less.
    assert_eq!(state.world().faces().live(), 4 * 2 + 2 - 2);
    let line = &names[5][0];
    let names_line = |name: &Name| match name.body() {
        pm_naming::NameBody::Created { sources, .. } => sources.contains(line),
        _ => false,
    };
    let sides = state
        .world()
        .faces()
        .iter()
        .filter(|(_, f)| match f.name().body() {
            pm_naming::NameBody::Merged { parts } => parts.iter().any(names_line),
            _ => names_line(f.name()),
        })
        .count();
    assert_eq!(sides, 4, "each side face along the line names it, alone or merged");
}

#[test]
fn a_closed_path_that_is_also_the_profile_boundary_identifies_the_selected_region() {
    for (edits, ids) in [
        (circle_through_square(10.), vec![1]),
        (two_arcs_through_square(), vec![6, 4]),
    ] {
        let mut part = Part::new(Arc::new(Collect::default()));
        let names = sketch_on(&mut part, BasePlane::Top, &edits);
        let selected = region(&part, 0);
        let path = ids.into_iter().map(|i| reference(&part, &names[i][0])).collect();
        let sweep = SweepFeature::new(
            part.new_feature_name(Token::Sweep),
            vec![selected.clone()],
            path,
            0.0,
            ProfileResult::Solid(ToolOperation::NewBody),
        );
        part.insert(Feature::Sweep(sweep));
        let (_, error) = failure(&mut part, 1);
        assert!(
            matches!(error, FeatureError::Parameter(ParameterError::ProfileIsPath(ref name)) if name == selected.name()),
            "{error:?}"
        );
    }
}

#[test]
fn a_path_through_the_plane_of_the_profile_is_swept_on_both_sides_of_it() {
    // The special case of a path that starts in the plane, moved along the plane normal: the same solid, moved.
    let measured = |offset: f64| {
        let (mut part, _) = swept(&path(Vec3::new(0.0, offset, 0.0), true), &[5, 6]);
        part.regenerate(0).expect("the sweep regenerates");
        let state = part.current();
        let body = state.world().body(state.bodies()[0]);
        let volume = body.mass_properties(1e-9).expect("converges").volume;
        (
            volume,
            body.bounding_box(&pm_numerics::Transform::IDENTITY),
            body.faces().count(),
        )
    };
    let (volume, bounds, faces) = measured(0.0);
    let (through, moved, faces_through) = measured(-4.0);
    assert!((through - volume).abs() < 1e-7, "{through} against {volume}");
    assert_eq!(faces_through, faces);
    let shift = Vec3::new(0.0, -4.0, 0.0);
    assert!(
        moved.min.dist(bounds.min + shift) < 1e-9,
        "{moved:?} against {bounds:?}"
    );
    assert!(
        moved.max.dist(bounds.max + shift) < 1e-9,
        "{moved:?} against {bounds:?}"
    );
}

/// The edits of a path on Top through `corners`: a line from the first corner to the second, a half circle about the
/// middle of the second and the third, through `top`, and a line from the third to the fourth (edits 0–5 points, 6
/// and 8 the lines, 7 the arc).
fn line_half_circle_line(corners: [Vec3; 4], top: Vec3) -> Vec<SketchEdit> {
    let centre = (corners[1] + corners[2]) * 0.5;
    let mut edits: Vec<SketchEdit> = [corners[0], corners[1], corners[2], corners[3], centre, top]
        .into_iter()
        .map(|position| SketchEdit::AddPoint { position })
        .collect();
    let line = |start: usize, end: usize| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(start),
            end: created(end),
        }),
        construction: false,
    };
    edits.push(line(0, 1));
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(4),
            start: created(1),
            mid: created(5),
            end: created(2),
        }),
        construction: false,
    });
    edits.push(line(2, 3));
    edits
}

#[test]
fn a_path_with_both_ends_in_the_plane_of_the_profile_starts_at_the_end_where_the_profile_lies() {
    // Up from (0, 0) by 10, a half circle of radius 5 over to (10, 10), down to (10, 0): both ends lie in the plane
    // y = 0 of the square, which lies at one of them. Each sweep is the square of area 4 along the whole path.
    let corners = [
        Vec3::ZERO,
        Vec3::new(0.0, 10.0, 0.0),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(10.0, 0.0, 0.0),
    ];
    let edits = line_half_circle_line(corners, Vec3::new(5.0, 15.0, 0.0));
    for x in [-1.0, 9.0] {
        let mut part = Part::new(Arc::new(Collect::default()));
        sweep_square_at(&mut part, x, &edits, &[6, 7, 8], 0.0, ToolOperation::NewBody);
        part.regenerate(0).expect("the sweep regenerates");
        assert_close(volume(&part), 4.0 * (20.0 + 5.0 * PI));
    }
}

#[test]
fn an_open_path_that_starts_in_the_plane_away_from_the_profile_and_runs_through_it_there_sweeps_on_both_sides() {
    // Up from (10, 0) by 5, a half circle of radius 5 over to (0, 5), down to (0, −5) through the square at the
    // origin: the start lies in the plane y = 0 of the square, 10 away from it. The square of area 4 along the path.
    let corners = [
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 5.0, 0.0),
        Vec3::new(0.0, 5.0, 0.0),
        Vec3::new(0.0, -5.0, 0.0),
    ];
    let edits = line_half_circle_line(corners, Vec3::new(5.0, 10.0, 0.0));
    let mut part = Part::new(Arc::new(Collect::default()));
    sweep_square(&mut part, &edits, &[6, 7, 8], 0.0, ToolOperation::NewBody);
    part.regenerate(0).expect("the sweep regenerates");
    assert_close(volume(&part), 4.0 * (15.0 + 5.0 * PI));
}

/// The edits of a path on Top that runs into itself: a line from the origin along +y by 10, then an arc of radius 5
/// tangent to it to the right, by 330° around, which ends across the line (edits 0–3 points, 4 the line, 5 the arc).
pub(crate) fn path_into_itself() -> Vec<SketchEdit> {
    let on_arc = |degrees: f64| {
        let (s, c) = pm_numerics::sin_cos(degrees.to_radians());
        Vec3::new(5.0 + 5.0 * c, 10.0 + 5.0 * s, 0.0)
    };
    let mut edits: Vec<SketchEdit> = [
        Vec3::ZERO,
        Vec3::new(0.0, 10.0, 0.0),
        Vec3::new(5.0, 10.0, 0.0),
        on_arc(15.0),
        on_arc(-150.0),
    ]
    .into_iter()
    .map(|position| SketchEdit::AddPoint { position })
    .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(0),
            end: created(1),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(2),
            start: created(1),
            mid: created(3),
            end: created(4),
        }),
        construction: false,
    });
    edits
}

#[test]
fn a_sweep_that_runs_into_itself_builds_their_union_and_warns() {
    let (mut part, _) = swept(&path_into_itself(), &[5, 6]);
    part.regenerate(0).expect("the sweep regenerates");
    let at = part.features().len() - 1;
    let warnings = part.warnings(at);
    assert!(
        matches!(warnings, [FeatureWarning::SweepSelfIntersecting { regions }] if regions.len() == 1),
        "{warnings:?}"
    );
    let state = part.current();
    let body = state.world().body(state.bodies()[0]);
    // The square of area 4 along the line and the arc, less what they share: the lane through the line of width 2.
    let along = 4.0 * (10.0 + 5.0 * 330.0_f64.to_radians());
    let volume = body.mass_properties(1e-9).expect("converges").volume;
    assert!(
        volume < along - 1.0 && volume > along - 16.0,
        "{volume} against {along}"
    );
    assert!(body.edges().count() > 16, "the edges where it runs through itself");
    assert!(part.warnings(0).is_empty());
}

#[test]
fn a_sweep_clear_of_itself_says_nothing() {
    let (mut part, _) = swept(&path(Vec3::ZERO, true), &[5, 6]);
    part.regenerate(0).expect("the sweep regenerates");
    assert!(part.warnings(part.features().len() - 1).is_empty());
}

#[test]
fn a_sweep_around_a_corner_meets_itself_on_the_mitre() {
    // The line on, then a line to the right: the square of area 4 along both, mitred at the corner, the area times
    // the length 15 of the path. The sides of the two edges of the square in planes parallel to the path are one face
    // each across the mitre, the sides of the other two meet on it.
    let mut edits = path(Vec3::ZERO, false);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(5.0, 10.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(1),
            end: created(6),
        }),
        construction: false,
    });
    let (mut part, _) = swept(&edits, &[5, 7]);
    part.regenerate(0).expect("the sweep around the corner regenerates");
    let state = part.current();
    let body = state.world().body(state.bodies()[0]);
    let volume = body.mass_properties(1e-9).expect("converges").volume;
    assert!((volume - 60.0).abs() < 1e-8, "{volume}");
    assert_eq!(
        body.faces().count(),
        8,
        "two sides along each line, two across both and two caps"
    );
}

#[test]
fn a_path_off_the_profile_carries_it_at_its_distance_from_the_end_nearest_to_it() {
    // The line from (0, 5) to (0, 15) on Top never reaches the plane y = 0 of the square: the square goes along it from
    // its nearer end, by the length 10 of the line, and keeps its place 5 behind that end.
    let (mut part, _) = swept(&path(Vec3::new(0.0, 5.0, 0.0), false), &[5]);
    part.regenerate(0).expect("the sweep off the profile regenerates");
    let state = part.current();
    let body = state.world().body(state.bodies()[0]);
    let volume = body.mass_properties(1e-9).expect("converges").volume;
    assert!((volume - 40.0).abs() < 1e-8, "{volume}");
    let reach = body.bounding_box(&pm_numerics::Transform::IDENTITY);
    assert!(
        reach.min.y.abs() < 1e-9 && (reach.max.y - 10.0).abs() < 1e-9,
        "{reach:?}"
    );
}

#[test]
fn a_sweep_follows_a_path_of_two_sketches_in_different_planes() {
    // The line along y on Top, then a line up along z on Right from its end: a corner in the plane x = 0, mitred; the
    // square of area 4 along both lines of length 10, its centroid on the path.
    let mut part = Part::new(Arc::new(Collect::default()));
    sketch_on(&mut part, BasePlane::Front, &rectangle(-1.0, -1.0, 2.0, 2.0));
    let profile = region(&part, 0);
    let along = sketch_on(&mut part, BasePlane::Top, &path(Vec3::ZERO, false));
    let right = BasePlane::Right.frame(false);
    let mut up: Vec<SketchEdit> = [Vec3::new(0.0, 10.0, 0.0), Vec3::new(0.0, 10.0, 10.0)]
        .into_iter()
        .map(|p| SketchEdit::AddPoint {
            position: right.local(p),
        })
        .collect();
    up.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(0),
            end: created(1),
        }),
        construction: false,
    });
    let rising = sketch_on(&mut part, BasePlane::Right, &up);
    let feature = SweepFeature::new(
        part.new_feature_name(Token::Sweep),
        vec![profile],
        vec![reference(&part, &along[5][0]), reference(&part, &rising[2][0])],
        0.0,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    let at = part.insert(Feature::Sweep(feature));
    part.regenerate(at).expect("the sweep along two sketches regenerates");
    let state = part.current();
    let body = state.world().body(state.bodies()[0]);
    let volume = body.mass_properties(1e-9).expect("converges").volume;
    assert!((volume - 80.0).abs() < 1e-8, "{volume}");
    let reach = body.bounding_box(&pm_numerics::Transform::IDENTITY);
    // The end lies across the second line at z = 10; the mitre reaches out to y = 11.
    assert!(
        (reach.max.z - 10.0).abs() < 1e-9 && (reach.max.y - 11.0).abs() < 1e-9,
        "{reach:?}"
    );
}

/// Inserts a 3D sketch with the edits `edits` (in the coordinates of the world) and regenerates it; the names each
/// edit created.
pub(crate) fn spatial_sketch(part: &mut Part, edits: &[SketchEdit]) -> Vec<Vec<Name>> {
    let name = part.new_feature_name(Token::SpatialSketch);
    let frame = pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world");
    let (sketch, names) = Sketch::new_spatial(name.clone(), frame)
        .edit(edits)
        .expect("the sketch solves");
    let at = part.insert(Feature::Sketch(SketchFeature::spatial(name, sketch)));
    part.regenerate(at).expect("the 3D sketch regenerates");
    names
}

/// The square on Front swept along the entities `entities` of a 3D sketch of `edits`: the part, regenerated, or the
/// failure of the sweep.
fn swept_in_space(edits: &[SketchEdit], entities: &[usize]) -> (Part, Result<(), FeatureError>, Vec<Vec<Name>>) {
    swept_in_space_along(edits, entities, |_| None)
}

/// [`swept_in_space`] with the direction `direction` gives of the names of the 3D sketch for the curves in space.
fn swept_in_space_along(
    edits: &[SketchEdit],
    entities: &[usize],
    direction: impl Fn(&[Vec<Name>]) -> Option<crate::AxisChoice>,
) -> (Part, Result<(), FeatureError>, Vec<Vec<Name>>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    sketch_on(&mut part, BasePlane::Front, &rectangle(-1.0, -1.0, 2.0, 2.0));
    let profile = region(&part, 0);
    let names = spatial_sketch(&mut part, edits);
    let feature = SweepFeature::new(
        part.new_feature_name(Token::Sweep),
        vec![profile],
        entities.iter().map(|&i| reference(&part, &names[i][0])).collect(),
        0.0,
        ProfileResult::Solid(ToolOperation::NewBody),
    )
    .with_direction(direction(&names));
    let at = part.insert(Feature::Sweep(feature));
    let result = part.regenerate(at).map(|_| ()).map_err(|_| failure(&mut part, at).1);
    (part, result, names)
}

#[test]
fn a_sweep_follows_lines_and_an_arc_of_a_3d_sketch_each_in_its_own_plane() {
    // Along y by 10, a quarter of radius 5 in the plane x = 0 up into z, up by 10, a corner into x and along it by 10:
    // the centroid of the square stays on the path, so the volume is its area 4 times the length of the path.
    let half = sqrt(0.5);
    let mut edits: Vec<SketchEdit> = [
        Vec3::ZERO,
        Vec3::new(0.0, 10.0, 0.0),
        Vec3::new(0.0, 10.0, 5.0),
        Vec3::new(0.0, 10.0 + 5.0 * half, 5.0 - 5.0 * half),
        Vec3::new(0.0, 15.0, 5.0),
        Vec3::new(0.0, 15.0, 15.0),
        Vec3::new(10.0, 15.0, 15.0),
    ]
    .into_iter()
    .map(|position| SketchEdit::AddPoint { position })
    .collect();
    let line = |start, end| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(start),
            end: created(end),
        }),
        construction: false,
    };
    edits.push(line(0, 1));
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(2),
            start: created(1),
            mid: created(3),
            end: created(4),
        }),
        construction: false,
    });
    edits.push(line(4, 5));
    edits.push(line(5, 6));
    let (part, result, _) = swept_in_space(&edits, &[7, 8, 9, 10]);
    result.expect("the sweep along the 3D sketch regenerates");
    let expected = 4.0 * (30.0 + 5.0 * FRAC_PI_2);
    assert!(
        (volume(&part) - expected).abs() < 1e-8 * expected,
        "{} against {expected}",
        volume(&part)
    );
}

#[test]
fn a_spline_of_a_3d_sketch_is_swept_in_its_plane_and_in_space_by_the_frame_that_does_not_turn_about_it() {
    // Through the origin along y: four points in the plane x = 0, bending gently, then four that leave every plane. The
    // centroid of the square stays on the path, which leaves it obliquely, so either volume is the area 4 times the
    // length of the spline times the cosine of the angle between the normal y of the profile and its tangent at the
    // start, whatever the frame.
    let spline = |points: [Vec3; 4]| {
        let mut edits: Vec<SketchEdit> = points
            .into_iter()
            .map(|position| SketchEdit::AddPoint { position })
            .collect();
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::InterpolatingSpline(pm_sketch::InterpolatingSplineEntity {
                points: (0..4).map(created).collect(),
                ends: pm_geometry::CubicEnds::Open([None, None]),
                nodes: None,
            }),
            construction: false,
        });
        edits
    };
    let flat = [
        Vec3::ZERO,
        Vec3::new(0.0, 5.0, 0.5),
        Vec3::new(0.0, 10.0, 1.5),
        Vec3::new(0.0, 15.0, 3.0),
    ];
    let twisted = [
        Vec3::ZERO,
        Vec3::new(0.0, 5.0, 1.0),
        Vec3::new(3.0, 10.0, 0.0),
        Vec3::new(0.0, 15.0, 4.0),
    ];
    for points in [flat, twisted] {
        let (part, result, names) = swept_in_space(&spline(points), &[4]);
        result.expect("a spline sweeps, in a plane by its plane, in space by the frame that does not turn about it");
        let state = part.state_after(part.features().len() - 1).expect("computed");
        let sketch = &state.sketches().last().expect("the 3D sketch").sketch;
        let (id, _) = sketch
            .entities()
            .find(|(_, e)| e.name == names[4][0])
            .expect("the spline");
        let c = sketch.entity_curve(id).expect("solved").expect("a curve");
        let length = pm_geometry::CurveEval::length(&c.curve, c.t0, c.t1).expect("converges");
        let tangent = pm_geometry::CurveEval::derivative(&c.curve, c.t0)
            .normalized()
            .expect("regular");
        assert_close(volume(&part), 4.0 * length * tangent.dot(Vec3::Y).abs());
    }
}

#[test]
fn a_spline_in_space_is_swept_by_a_direction_chosen_and_not_by_an_object_without_one() {
    // The spline in space of the test before, its frame now by the z axis made perpendicular to its tangent, which
    // never runs along z: the side faces carry z as their direction, and the volume is the same, as the centroid of the
    // square stays on the path.
    let points = [
        Vec3::ZERO,
        Vec3::new(0.0, 5.0, 1.0),
        Vec3::new(3.0, 10.0, 0.0),
        Vec3::new(0.0, 15.0, 4.0),
    ];
    let mut edits: Vec<SketchEdit> = points
        .into_iter()
        .map(|position| SketchEdit::AddPoint { position })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(pm_sketch::InterpolatingSplineEntity {
            points: (0..4).map(created).collect(),
            ends: pm_geometry::CubicEnds::Open([None, None]),
            nodes: None,
        }),
        construction: false,
    });
    let z = |_: &[Vec<Name>]| Some(crate::AxisChoice::Base(crate::BaseAxis::Z));
    let (part, result, _) = swept_in_space_along(&edits, &[4], z);
    result.expect("a spline in space sweeps by the frame of the direction chosen");
    let (_, free, _) = swept_in_space(&edits, &[4]);
    free.expect("and by the frame that does not turn about it");
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let world = state.world();
    let body = world.body(state.bodies()[0]);
    let mut sides = 0;
    for face in body.faces() {
        if let pm_geometry::Surface::Sweep(s) = face.surface() {
            assert_eq!(s.motion().direction(), Vec3::Z);
            sides += 1;
        }
    }
    assert_eq!(sides, 4, "a side face per edge of the square");
    let free_volume = {
        let (free_part, _, _) = swept_in_space(&edits, &[4]);
        volume(&free_part)
    };
    assert_close(volume(&part), free_volume);
    // A spline, a free form, gives no direction.
    let along_spline = |names: &[Vec<Name>]| {
        let spline = Reference::restore(EntityKind::SketchEntity, names[4][0].clone());
        Some(crate::AxisChoice::On(spline))
    };
    let (_, refused, names) = swept_in_space_along(&edits, &[4], along_spline);
    let Err(FeatureError::Parameter(ParameterError::NoDirection { object })) = refused else {
        panic!("a spline gives no direction: {refused:?}")
    };
    assert_eq!(object, names[4][0]);
}

#[test]
fn a_closed_path_of_a_3d_sketch_whose_frames_come_back_turned_is_swept_as_two_halves() {
    // A skew quadrilateral through the centre of the square along y: the corners turn the frame about four different
    // axes, so the square comes back turned about the path and the path does not close without twist. The two halves
    // meet in the plane of the profile, one ending in the square turned against the other: the volume is the area 4
    // times the length of the path, as the mitres of a profile whose centroid lies on the path cut nothing off.
    let corners = [
        Vec3::new(0.0, -5.0, 0.0),
        Vec3::new(0.0, 5.0, 0.0),
        Vec3::new(5.0, 5.0, 8.0),
        Vec3::new(8.0, -5.0, 3.0),
    ];
    let mut edits: Vec<SketchEdit> = corners
        .into_iter()
        .map(|position| SketchEdit::AddPoint { position })
        .collect();
    for k in 0..4 {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(k),
                end: created((k + 1) % 4),
            }),
            construction: false,
        });
    }
    let (part, result, _) = swept_in_space(&edits, &[4, 5, 6, 7]);
    result.expect("the halves of a closed path that does not close");
    let length: f64 = (0..4).map(|k| corners[k].dist(corners[(k + 1) % 4])).sum();
    assert_close(volume(&part), 4.0 * length);
}

#[test]
fn a_sweep_carries_an_oblique_profile_along_an_arc() {
    // An arc that leaves the profile at an angle: its center (−3, 4) lies off the plane y = 0 of the profile, its
    // tangent at the start (0.8, 0.6) leans by acos 0.6 against the normal. The centroid of the square lies on the
    // path, so the volume is the area 4 times the length 5 · 2 atan(4/3) of the arc times 0.6.
    let mut edits: Vec<SketchEdit> = [
        Vec3::ZERO,
        Vec3::new(-3.0, 4.0, 0.0),
        Vec3::new(2.0, 4.0, 0.0),
        Vec3::new(0.0, 8.0, 0.0),
    ]
    .into_iter()
    .map(|position| SketchEdit::AddPoint { position })
    .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(1),
            start: created(0),
            mid: created(2),
            end: created(3),
        }),
        construction: false,
    });
    let (mut part, _) = swept(&edits, &[4]);
    part.regenerate(0).expect("the oblique sweep regenerates");
    let state = part.current();
    let body = state.world().body(state.bodies()[0]);
    let volume = body.mass_properties(1e-9).expect("converges").volume;
    let expected = 4.0 * 5.0 * 2.0 * pm_numerics::atan2(4.0, 3.0) * 0.6;
    assert!(
        (volume - expected).abs() < 1e-6 * expected,
        "{volume} against {expected}"
    );
}

#[test]
fn a_twisted_square_along_a_line_and_a_bend_keeps_its_volume_and_has_a_handle_for_its_twist() {
    let twist = 0.3;
    let mut part = swept_twisted(&path(Vec3::ZERO, true), &[5, 6], twist);
    part.regenerate(0).expect("the twisted sweep regenerates");
    // The square is centred on the path: every cross section has the area 4 over the length of the path.
    assert_close(volume(&part), 4.0 * (10.0 + 5.0 * FRAC_PI_2));
    let locations = locations_at(&part, part.features().len() - 1);
    let [location] = &locations[..] else {
        panic!("one handle for the twist, got {locations:?}");
    };
    assert_eq!(location.parameter, FeatureParameter::Twist);
    // The point at the twist is the corner of the square at the end of the path, turned there; untwisted it is none.
    let state = part.current();
    let body = state.world().body(state.bodies()[0]);
    let at_vertex = |p: Vec3| body.vertices().any(|v| v.point().dist(p) < 1e-9);
    assert!(at_vertex(location.geometry.point(twist)));
    assert!(!at_vertex(location.geometry.point(0.0)));
}

#[test]
fn a_twisted_sweep_that_runs_into_itself_builds_their_union_and_warns() {
    let mut part = swept_twisted(&path_into_itself(), &[5, 6], PI);
    part.regenerate(0).expect("the sweep regenerates");
    let at = part.features().len() - 1;
    assert!(
        matches!(part.warnings(at), [FeatureWarning::SweepSelfIntersecting { .. }]),
        "{:?}",
        part.warnings(at)
    );
    let along = 4.0 * (10.0 + 5.0 * 330.0_f64.to_radians());
    let v = volume(&part);
    assert!(v < along - 1.0 && v > along - 16.0, "{v} against {along}");
}

/// The volume of all bodies after the last feature, by their mass properties.
fn total_volume(part: &Part) -> f64 {
    let state = part.state_after(part.features().len() - 1).expect("computed");
    state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b).mass_properties(1e-10).expect("converges").volume)
        .sum()
}

/// The exact volume of the common part of the square along the line of [`path`] twisted by `twist` and the box from
/// y = 3 to y = 7 and z = 0 to z = 0.5: the area of the turned square within the slab, by clipping, over y by the
/// midpoint rule (20,000 steps, an error of the order of 10⁻¹⁰).
fn common_with_the_box(twist: f64) -> f64 {
    let area = |theta: f64| {
        let (s, c) = pm_numerics::sin_cos(theta);
        let mut polygon: Vec<(f64, f64)> = [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
            .iter()
            .map(|&(x, z)| (x * c - z * s, x * s + z * c))
            .collect();
        for (level, above) in [(0.0, true), (0.5, false)] {
            let inside = |q: (f64, f64)| if above { q.1 >= level } else { q.1 <= level };
            let mut clipped = Vec::new();
            for k in 0..polygon.len() {
                let (a, b) = (polygon[k], polygon[(k + 1) % polygon.len()]);
                if inside(a) {
                    clipped.push(a);
                }
                if inside(a) != inside(b) {
                    let t = (level - a.1) / (b.1 - a.1);
                    clipped.push((a.0 + t * (b.0 - a.0), level));
                }
            }
            polygon = clipped;
        }
        let twice: f64 = (0..polygon.len())
            .map(|k| {
                let (a, b) = (polygon[k], polygon[(k + 1) % polygon.len()]);
                a.0 * b.1 - b.0 * a.1
            })
            .sum();
        twice.abs() / 2.0
    };
    let steps = 20_000;
    (0..steps)
        .map(|k| {
            let y = 3.0 + 4.0 * (f64::from(k) + 0.5) / f64::from(steps);
            area(twist / 10.0 * y) * 4.0 / f64::from(steps)
        })
        .sum()
}

/// The square along the line of [`path`] twisted by `twist` and united with, subtracted from and intersected with a
/// box across the line, from y = 3 to y = 7 and up to z = 0.5: the common part has its exact volume, and the volumes
/// obey the identities of the three operations. Removing the tool cuts the box in two.
///
/// The common part against its exact volume within its area times [`FIT_ACCURACY`]: its faces are bounded by traced
/// intersections, which lie within that accuracy of the exact ones, and so does the volume they enclose per unit of
/// area. The identities alike, within the areas of both bodies: each boolean traces its intersections anew, each
/// within that accuracy.
fn twisted_tool_against_a_box(twist: f64) {
    let with = |operation: fn(Vec<Reference>) -> ToolOperation| {
        let mut part = Part::new(Arc::new(Collect::default()));
        sketch_on(&mut part, BasePlane::Top, &rectangle(-3.0, 3.0, 6.0, 4.0));
        let name = part.new_feature_name(Token::Extrude);
        let at = part.insert(crate::tests::extrude(name, vec![region(&part, 0)], 0.5));
        part.regenerate(at).expect("the box regenerates");
        let body = Name::created(Name::numbered(None, Token::Extrude, 1), Token::Body, vec![]);
        let scope = vec![reference(&part, &body)];
        sweep_square(&mut part, &path(Vec3::ZERO, false), &[5], twist, operation(scope));
        part.regenerate(0).expect("the twisted tool and the box regenerate");
        let state = part.current();
        let area: f64 = state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b).area(1e-10).expect("converges"))
            .sum();
        (total_volume(&part), area)
    };
    let (united, united_area) = with(ToolOperation::Add);
    let (removed, removed_area) = with(ToolOperation::Remove);
    let (common, area) = with(ToolOperation::Intersect);
    let exact = common_with_the_box(twist);
    assert!(
        (common - exact).abs() <= area * FIT_ACCURACY,
        "{common} against {exact}"
    );
    let (block, tool) = (6.0 * 4.0 * 0.5, 4.0 * 10.0);
    let within = |value: f64, expected: f64, areas: f64| {
        assert!(
            (value - expected).abs() <= areas * FIT_ACCURACY,
            "{value} against {expected}"
        );
    };
    within(united, block + tool - common, united_area + area);
    within(removed, block - common, removed_area + area);
}

#[test]
fn a_twisted_tool_is_united_with_and_subtracted_from_a_box() {
    // Turned by 0.09 to 0.21 over the box: no edge of the tool crosses a face of the box.
    twisted_tool_against_a_box(0.3);
}

#[test]
fn a_tool_twisted_so_that_its_edges_cross_the_box_is_united_with_and_subtracted_from_it() {
    // The branches where the box cuts the slowly twisted faces run off to infinity beyond the faces.
    for twist in [0.6, 1.0, FRAC_PI_2 * 3.0] {
        twisted_tool_against_a_box(twist);
    }
}

#[test]
fn two_squares_twisted_alike_side_by_side_unite_into_one_body_without_their_common_wall() {
    // The squares [-1, 1] and [1, 3] in x share the wall x = 1, which both carry along the same path by the same twist.
    let twist = FRAC_PI_2;
    let mut part = Part::new(Arc::new(Collect::default()));
    sweep_square(&mut part, &path(Vec3::ZERO, false), &[5], twist, ToolOperation::NewBody);
    let at = part.features().len() - 1;
    part.regenerate(at).expect("the first sweep regenerates");
    let body = Name::created(Name::numbered(None, Token::Sweep, 1), Token::Body, vec![]);
    let scope = vec![reference(&part, &body)];
    sweep_square_at(
        &mut part,
        1.0,
        &path(Vec3::ZERO, false),
        &[5],
        twist,
        ToolOperation::Add(scope),
    );
    part.regenerate(0).expect("both sweeps regenerate");
    let state = part.current();
    assert_eq!(state.bodies().len(), 1);
    assert_close(total_volume(&part), 80.0);
    // No face lies on the wall: turned back by the twist at its y, a point of the wall has x = 1.
    let body = state.world().body(state.bodies()[0]);
    let faces: Vec<_> = body.faces().map(|f| f.id()).collect();
    let meshes = state.world().meshes(&faces, pm_analysis::MeshQuality::new(1e-3, 0.1));
    for (face, mesh) in faces.iter().zip(meshes) {
        let on_wall = |sign: f64| {
            mesh.points.iter().all(|p| {
                let (s, c) = pm_numerics::sin_cos(sign * twist / 10.0 * p.y);
                (p.x * c + p.z * s - 1.0).abs() < 1e-6
            })
        };
        assert!(!on_wall(1.0) && !on_wall(-1.0), "{face:?} lies on the wall");
    }
}

/// The edits of the circle of radius `radius` about (`radius`, 0) on Top, through the square at the origin on Front; it
/// starts on the far side, in the plane of the square as well (edit 1 the circle).
pub(crate) fn circle_through_square(radius: f64) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint {
            position: Vec3::new(radius, 0.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Circle(CircleEntity {
                center: created(0),
                radius,
            }),
            construction: false,
        },
    ]
}

/// The edits of the same circle as two arcs, joined at (10, ±10): the square lies in the middle of the first arc (edits
/// 4 and 6 the arcs).
fn two_arcs_through_square() -> Vec<SketchEdit> {
    let mut edits: Vec<SketchEdit> = [
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(10.0, -10.0, 0.0),
        Vec3::ZERO,
    ]
    .into_iter()
    .map(|position| SketchEdit::AddPoint { position })
    .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(0),
            start: created(1),
            mid: created(3),
            end: created(2),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(20.0, 0.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(0),
            start: created(2),
            mid: created(5),
            end: created(1),
        }),
        construction: false,
    });
    edits
}

/// The number of faces of the only body after the last feature, and whether all four corners of the square at the origin
/// on Front are vertices of it.
fn faces_and_corners(part: &Part) -> (usize, bool) {
    let state = part.current();
    let [body] = state.bodies()[..] else {
        panic!("one body, got {:?}", state.bodies());
    };
    let body = state.world().body(body);
    let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
    let at_corners = corners.iter().all(|&(x, z)| {
        let corner = Vec3::new(x, 0.0, z);
        body.vertices().any(|v| v.point().dist(corner) < 1e-9)
    });
    (body.faces().count(), at_corners)
}

#[test]
fn whole_turns_of_twist_around_a_circle_build_a_ring_without_joints() {
    for twist in [TAU, -TAU, 2.0 * TAU] {
        let mut part = swept_twisted(&circle_through_square(10.0), &[1], twist);
        part.regenerate(0).expect("the twisted ring regenerates");
        assert_close(volume(&part), 4.0 * TAU * 10.0);
        assert_eq!(faces_and_corners(&part).0, 4);
    }
}

#[test]
fn a_whole_ellipse_as_path_builds_with_and_without_twist() {
    // The arc length of the ellipse with the half axes 10 and 5, by a sum over 2·10⁶ points.
    let length = 48.442_241_102_738_38;
    let ellipse = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(10.0, 0.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(20.0, 0.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(10.0, 5.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Ellipse(EllipseEntity {
                center: created(0),
                major: created(1),
                minor: created(2),
            }),
            construction: false,
        },
    ];
    for twist in [0.0, TAU, 1.0] {
        let mut part = swept_twisted(&ellipse, &[3], twist);
        part.regenerate(0).expect("the sweep along the ellipse regenerates");
        assert_close(volume(&part), 4.0 * length);
    }
}

#[test]
fn a_twist_that_does_not_close_steps_at_the_profile_as_drawn() {
    // Every cross section has the area 4, and the path the length of the circle, whatever the turn.
    for twist in [0.01, 1.0, FRAC_PI_2 / 2.0, -1.0, TAU + 1.0] {
        let mut part = swept_twisted(&circle_through_square(10.0), &[1], twist);
        part.regenerate(0).expect("the twisted ring regenerates");
        assert_close(volume(&part), 4.0 * TAU * 10.0);
        let (faces, corners) = faces_and_corners(&part);
        assert_eq!(
            faces, 16,
            "four sides per half and the eight flaps of the two ends, at {twist}"
        );
        assert!(corners, "the step lies at the square as drawn, at {twist}");
        assert!(part.warnings(part.features().len() - 1).is_empty());
    }
}

#[test]
fn a_twist_that_maps_the_profile_onto_itself_leaves_no_step() {
    // Half a turn takes each side of the square to the opposite one: one side face per pair. A quarter turn takes each
    // side to the next: one side face with both rims on one side edge.
    for (twist, faces) in [(FRAC_PI_2, 1), (PI, 2), (-FRAC_PI_2, 1), (TAU + PI, 2)] {
        let mut part = swept_twisted(&circle_through_square(10.0), &[1], twist);
        part.regenerate(0).expect("the twisted ring regenerates");
        assert_close(volume(&part), 4.0 * TAU * 10.0);
        assert_eq!(faces_and_corners(&part).0, faces, "no cap is left at {twist}");
    }
}

#[test]
fn a_reference_to_an_edge_of_an_untwisted_ring_finds_its_side_edge_when_half_a_turn_merges_opposite_corners() {
    let ring = |twist| {
        let mut part = swept_twisted(&circle_through_square(10.0), &[1], twist);
        part.regenerate(0).expect("the ring regenerates");
        part
    };
    let (plain, twisted) = (ring(0.0), ring(PI));
    let plain_state = plain.state_after(plain.features().len() - 1).expect("computed");
    let state = twisted.state_after(twisted.features().len() - 1).expect("computed");
    let world = plain_state.world();
    let edges: Vec<_> = world.body(plain_state.bodies()[0]).edges().collect();
    assert_eq!(edges.len(), 4);
    let hit = |edge: &pm_topology::EdgeRef<'_>| {
        let reference = Reference::restore(EntityKind::Edge, edge.name().expect("named").clone());
        let resolved = reference
            .resolve(state, crate::Need::One)
            .expect("the reference finds its side edge");
        assert_eq!(resolved.hits.len(), 1);
        resolved.hits[0]
    };
    // Two rails at the same place of the path: opposite corners of the square lie its diagonal apart, 2√2 against 2.
    for a in &edges {
        for b in edges.iter().filter(|b| b.id() != a.id()) {
            let apart =
                pm_geometry::CurveEval::eval(a.curve(), a.t0()).dist(pm_geometry::CurveEval::eval(b.curve(), b.t0()));
            assert_eq!(hit(a) == hit(b), apart > 2.5, "{apart}");
        }
    }
}

#[test]
fn a_reference_to_an_edge_of_an_untwisted_ring_finds_the_one_side_edge_when_a_quarter_turn_merges_all_corners() {
    let ring = |twist| {
        let mut part = swept_twisted(&circle_through_square(10.0), &[1], twist);
        part.regenerate(0).expect("the ring regenerates");
        part
    };
    let (plain, twisted) = (ring(0.0), ring(FRAC_PI_2));
    let plain_state = plain.state_after(plain.features().len() - 1).expect("computed");
    let state = twisted.state_after(twisted.features().len() - 1).expect("computed");
    let side_edges: Vec<_> = state.world().body(state.bodies()[0]).edges().map(|e| e.id()).collect();
    assert_eq!(side_edges.len(), 1, "one side edge through all four corners");
    for edge in plain_state.world().body(plain_state.bodies()[0]).edges() {
        let reference = Reference::restore(EntityKind::Edge, edge.name().expect("named").clone());
        let resolved = reference
            .resolve(state, crate::Need::One)
            .expect("the reference finds the side edge");
        assert_eq!(resolved.hits, vec![crate::Located::Edge(side_edges[0])]);
    }
}

#[test]
fn a_closed_chain_is_cut_open_inside_the_segment_at_the_profile() {
    let mut part = swept_twisted(&two_arcs_through_square(), &[4, 6], 1.0);
    part.regenerate(0).expect("the twisted ring regenerates");
    assert_close(volume(&part), 4.0 * TAU * 10.0);
    assert!(faces_and_corners(&part).1, "the step lies at the square as drawn");
    let untwisted = {
        let mut part = swept_twisted(&two_arcs_through_square(), &[4, 6], 0.0);
        part.regenerate(0).expect("the ring regenerates");
        volume(&part)
    };
    assert_close(untwisted, 4.0 * TAU * 10.0);
}

#[test]
fn the_handle_of_a_twist_around_a_circle_lies_at_the_profile() {
    let twist = 1.0;
    let mut part = swept_twisted(&circle_through_square(10.0), &[1], twist);
    part.regenerate(0).expect("the twisted ring regenerates");
    let locations = locations_at(&part, part.features().len() - 1);
    let [location] = &locations[..] else {
        panic!("one handle for the twist, got {locations:?}");
    };
    let state = part.current();
    let body = state.world().body(state.bodies()[0]);
    let at_vertex = |p: Vec3| body.vertices().any(|v| v.point().dist(p) < 1e-9);
    assert!(
        at_vertex(location.geometry.point(0.0)),
        "a corner of the square as drawn"
    );
    assert!(
        at_vertex(location.geometry.point(twist)),
        "the same corner turned by the twist"
    );
}

#[test]
fn a_failure_in_the_second_half_of_a_circle_names_the_circle() {
    // The radius 1 lies inside the reach of the square: the ring folds, by either half.
    for twist in [TAU, 1.0] {
        let mut part = Part::new(Arc::new(Collect::default()));
        let (_, names) = sweep_square(
            &mut part,
            &circle_through_square(1.0),
            &[1],
            twist,
            ToolOperation::NewBody,
        );
        let last = part.features().len() - 1;
        match failure(&mut part, last).1 {
            FeatureError::Operation(failure) => {
                assert!(
                    matches!(failure.error, OperationError::Sweep(SweepError::Folds(0))),
                    "{failure:?}"
                );
                assert_eq!(failure.objects, vec![names[1][0].clone()]);
            }
            other => panic!("{other:?}"),
        }
    }
}
