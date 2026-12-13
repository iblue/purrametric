//! Tests of the translation of the old planes and axes. The parts under `fixtures` are old parts written for these
//! tests and located by the earlier code base; the volumes and centroids expected are what the earlier kernel builds of
//! them.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_features::{AngleFrom, AxisChoice, BaseAxis, Feature, PlaneChoice, PlaneDefinition};
use pm_numerics::{Vec3, cos, sin, sqrt};
use serde_json::{Value, json};

use crate::tests::{NoBugs, Translated, assert_volumes, block, translate};
use crate::{Cause, End, Stop, TranslationError, translate_part};

/// Translates the located old part `text` to its end, as [`crate::tests::translate_with`] does for written features.
fn translated(text: &str) -> Translated {
    let translation = translate_part(text, Arc::new(NoBugs)).expect("a located part");
    let result = match translation.end {
        End::Complete => Ok(()),
        End::Stopped(Stop {
            cause: Cause::Failed(failure),
            ..
        }) => Err(failure),
        End::Stopped(stop) => panic!("not translated: {stop:?}"),
    };
    Translated {
        part: translation.part,
        result,
        notes: translation.notes,
    }
}

/// The definition and the frame of the plane feature at `at` of a translation.
fn plane_at(translation: &Translated, at: usize) -> (PlaneDefinition, pm_geometry::Frame) {
    let feature = &translation.part.features()[at];
    let Feature::Plane(plane) = feature else {
        panic!("a plane at {at}");
    };
    let frame = translation
        .part
        .current()
        .plane(feature.name())
        .expect("the plane is built")
        .frame;
    (plane.definition().clone(), frame)
}

/// The centroid of the one solid of a translation.
fn centroid(translation: &Translated) -> Vec3 {
    let state = translation.part.current();
    let [body] = state.bodies() else {
        panic!("one body");
    };
    let measured = state.world().body(*body).measure().expect("measurable");
    measured.mass.expect("a solid").centroid
}

/// Asserts that `frame` has the normal `normal` and passes through `point`, to 1e-9.
fn assert_plane(frame: &pm_geometry::Frame, normal: Vec3, point: Vec3) {
    assert!(
        frame.z().dist(normal) < 1e-9,
        "{frame:?} instead of the normal {normal:?}"
    );
    assert!(
        (point - frame.origin()).dot(normal).abs() < 1e-9,
        "{frame:?} off {point:?}"
    );
}

#[test]
fn an_old_plane_at_an_angle_is_the_plane_at_the_angle_about_its_world_axis_from_its_base() {
    // 30° from the old top plane (normal +Y) about X: the normal (0, cos 30°, sin 30°); a block of 6 × 6 × 4 on it.
    let translation = translated(include_str!("fixtures/angle.fwpart"));
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let (definition, frame) = plane_at(&translation, 2);
    let PlaneDefinition::AtAngle { line, from, .. } = definition else {
        panic!("a plane at an angle: {definition:?}");
    };
    assert_eq!(line, AxisChoice::Base(BaseAxis::X));
    assert!(matches!(from, Some(AngleFrom::Plane(PlaneChoice::Base(_)))));
    let (s, c) = (0.5, sqrt(0.75));
    assert_plane(&frame, Vec3::new(0.0, c, s), Vec3::ZERO);
    assert_volumes(&translation, &[1059.8756443470186]);
    let at = centroid(&translation);
    assert!(
        at.dist(Vec3::new(9.717534577446084, 4.808344063783065, 2.35074186397802)) < 1e-6,
        "{at:?}"
    );
}

#[test]
fn the_flip_of_an_old_plane_at_an_angle_turns_it_the_other_way_and_its_angle_follows_its_expression() {
    let translation = translated(include_str!("fixtures/angle-flip.fwpart"));
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let (definition, frame) = plane_at(&translation, 2);
    assert!(matches!(definition, PlaneDefinition::AtAngle { .. }), "{definition:?}");
    let (s, c) = (0.5, sqrt(0.75));
    assert_plane(&frame, Vec3::new(0.0, c, -s), Vec3::ZERO);
    let drivers: Vec<String> = translation.part.features()[2]
        .drivers()
        .iter()
        .map(|(_, expression)| expression.text().to_string())
        .collect();
    assert_eq!(drivers, ["tilt"]);
    assert_volumes(&translation, &[1099.7128129211026]);
}

#[test]
fn an_old_plane_at_an_angle_about_the_y_axis_from_the_old_front_plane_keeps_the_old_normal() {
    // 172° about Y from the plane with the normal +Z: the normal (sin 172°, 0, cos 172°).
    let translation = translated(include_str!("fixtures/angle-spring.fwpart"));
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let (_, frame) = plane_at(&translation, 0);
    let angle = 172.0_f64.to_radians();
    assert_plane(&frame, Vec3::new(sin(angle), 0.0, cos(angle)), Vec3::ZERO);
    assert_volumes(&translation, &[30.0]);
    let at = centroid(&translation);
    assert!(
        at.dist(Vec3::new(2.614843272813991, 3.5, -0.6423353163414072)) < 1e-6,
        "{at:?}"
    );
}

#[test]
fn an_old_plane_at_an_angle_about_an_axis_out_of_its_base_plane_is_unsupported() {
    // The old plane turned the normal +Z of the old front plane about Z: no plane through the axis.
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "plane", "mode": "angle", "base": {"kind": "std", "id": "front"},
        "axis": {"kind": "axis", "axis": "z"}, "angle": 20,
        "located": {"after": {"plane": {"origin": [0, 0, 0], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}}}
    }));
    assert!(matches!(
        translate(features).map(|_| ()),
        Err(TranslationError::Unsupported(what)) if what.contains("does not lie in its base plane")
    ));
}

#[test]
fn an_old_perpendicular_plane_is_the_plane_at_a_right_angle_about_its_line() {
    // Through the line of a sketch from (4, 2) to (16, 8) on the old front plane, perpendicular to it, flipped; a
    // pocket 3 deep cut from it into the box.
    let translation = translated(include_str!("fixtures/perpendicular.fwpart"));
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let (definition, frame) = plane_at(&translation, 3);
    let PlaneDefinition::AtAngle { line, angle, .. } = definition else {
        panic!("a plane at an angle: {definition:?}");
    };
    assert!(matches!(line, AxisChoice::On(_)));
    assert!((angle - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
    let along = Vec3::new(12.0, 6.0, 0.0).normalized().expect("not zero");
    assert!(
        frame.z().dot(along).abs() < 1e-12 && frame.z().z.abs() < 1e-12,
        "{frame:?}"
    );
    assert_volumes(&translation, &[974.2507764050042]);
    let at = centroid(&translation);
    assert!(
        at.dist(Vec3::new(10.13032728732907, 5.100719629774884, 2.5396446544646527)) < 1e-6,
        "{at:?}"
    );
}

#[test]
fn an_old_plane_normal_to_the_path_of_a_sketch_is_normal_to_the_entity_at_the_end_where_it_lay() {
    // The path: a line from the origin along X and an arc about (20, 0, −10) on to (30, 0, −10) on the old top plane;
    // the plane at its start, with its tangent +X, or at its end, with its tangent −Z; a circle of radius 2 on it swept
    // along the path.
    for (fixture, normal, point) in [
        (include_str!("fixtures/normal-path.fwpart"), Vec3::X, Vec3::ZERO),
        (
            include_str!("fixtures/normal-path-end.fwpart"),
            -Vec3::Z,
            Vec3::new(30.0, 0.0, -10.0),
        ),
    ] {
        let translation = translated(fixture);
        assert!(translation.result.is_ok(), "{:?}", translation.result);
        let (definition, frame) = plane_at(&translation, 1);
        assert!(
            matches!(definition, PlaneDefinition::NormalToCurve { .. }),
            "{definition:?}"
        );
        assert_plane(&frame, normal, point);
        assert_volumes(&translation, &[458.58910471006]);
    }
}

#[test]
fn an_old_plane_normal_to_a_curve_of_a_sketch_lies_at_its_end_its_normal_flipped() {
    let translation = translated(include_str!("fixtures/normal-curve.fwpart"));
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let (definition, frame) = plane_at(&translation, 1);
    assert!(
        matches!(definition, PlaneDefinition::NormalToCurve { .. }),
        "{definition:?}"
    );
    // The arc ends at (30, 0, −10) running along −Z; flipped, the normal is +Z.
    assert_plane(&frame, Vec3::Z, Vec3::new(30.0, 0.0, -10.0));
    assert_volumes(&translation, &[30.0]);
    let at = centroid(&translation);
    assert!(at.dist(Vec3::new(31.0, -1.5, -7.5)) < 1e-6, "{at:?}");
}

#[test]
fn an_old_plane_at_no_end_of_its_path_is_not_the_plane_of_the_kernel() {
    let mut document: Value = serde_json::from_str(include_str!("fixtures/normal-path.fwpart")).expect("JSON");
    document["features"][1]["located"]["after"]["plane"]["origin"] = json!([10, 0, 0]);
    let translation = translate_part(&document.to_string(), Arc::new(NoBugs)).expect("a located part");
    assert!(matches!(
        translation.end,
        End::Stopped(Stop {
            position: 1,
            cause: Cause::NotTranslated(TranslationError::Unresolved(_)),
            ..
        })
    ));
}

#[test]
fn an_old_circular_pattern_about_a_line_of_a_sketch_turns_about_the_line_as_it_runs() {
    // Four holes of radius 0.5 over a quarter turn about the line from (10, 0, 0) along +Z: turned the other way they
    // would leave the box.
    let translation = translated(include_str!("fixtures/cpattern-sketch-line.fwpart"));
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_volumes(&translation, &[984.2920367320517]);
}

#[test]
fn an_old_plane_of_a_circle_without_vertices_is_normal_to_its_axis_through_a_point_on_it() {
    // The plane of the circle of radius 10 at the end of a cylinder 10 high, moved by 5 along +Z; a block of
    // 6 × 4 × 3 on it, apart from the cylinder.
    let translation = translated(include_str!("fixtures/plane-of-circle.fwpart"));
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let (definition, frame) = plane_at(&translation, 3);
    assert!(
        matches!(definition, PlaneDefinition::NormalToLine { .. }),
        "{definition:?}"
    );
    assert_plane(&frame, Vec3::Z, Vec3::new(0.0, 0.0, 10.0));
    let (definition, frame) = plane_at(&translation, 4);
    assert!(matches!(definition, PlaneDefinition::Offset { .. }), "{definition:?}");
    assert_plane(&frame, Vec3::Z, Vec3::new(0.0, 0.0, 15.0));
    let total: f64 = crate::tests::volumes(&translation).iter().sum();
    assert!((total - 3213.5926535897925).abs() < 1e-6 * total, "{total}");
}
