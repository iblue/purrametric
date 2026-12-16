//! Tests of the import feature over the part: the bodies of a STEP file with their names, several bodies in the order
//! of the file, the files the reader refuses, a body that fails the check, and the copies of a pattern and a mirror.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_exchange::{ExchangeBody, StepError, StepHeader, write_step};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, MAX_IMPORT_TOL, MAX_LOCAL_TOL, Transform, Vec3};

use crate::Seed;
use crate::seed_tests::{mirror, pattern};
use crate::tests::{Collect, boxes};
use crate::{
    AxisChoice, BaseAxis, Feature, FeatureError, ImportFailure, ImportFeature, LinearDirection, Part, PatternLayout,
    State,
};

/// The header of the files the tests write.
const HEADER: StepHeader<'static> = StepHeader {
    file_name: "boxes.step",
    time_stamp: "2026-12-12T12:00:00",
    product: "boxes",
};

/// The text of a STEP file of the boxes `rects` (x, y, width, depth on the Top plane, each 5 high), in this order.
fn file_of(rects: &[(f64, f64, f64, f64)]) -> String {
    let (part, _) = boxes(rects);
    let state = part.current();
    let names: Vec<String> = (1..=rects.len()).map(|i| format!("box {i}")).collect();
    let bodies: Vec<ExchangeBody<'_>> = state
        .bodies()
        .iter()
        .zip(&names)
        .map(|(&body, name)| ExchangeBody { body, name })
        .collect();
    write_step(state.world(), &bodies, &HEADER)
        .expect("boxes are written")
        .text
}

/// A part with an import of `text` inserted and regenerated; its index or the error.
fn import(text: &str) -> (Part, Result<usize, FeatureError>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let result = import_into(&mut part, text);
    (part, result)
}

/// Inserts an import of `text` into `part` at the marker and regenerates it; its index or the error.
fn import_into(part: &mut Part, text: &str) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Import);
    let feature = ImportFeature::new(name, "boxes.step".to_string(), Arc::from(text));
    let at = part.insert(Feature::Import(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The volume and the centroid of every body of the state, in the order of the state.
fn solids(state: &State) -> Vec<(f64, Vec3)> {
    state
        .bodies()
        .iter()
        .map(|&b| {
            let mass = state
                .world()
                .body(b)
                .mass_properties(LINEAR_RESOLUTION)
                .expect("converges");
            (mass.volume, mass.centroid)
        })
        .collect()
}

/// Asserts that `found` are boxes of 5 high with these volumes and centroids, in this order.
fn assert_solids(found: &[(f64, Vec3)], expected: &[(f64, Vec3)]) {
    assert_eq!(found.len(), expected.len(), "{found:?}");
    for (&(volume, centroid), &(v, c)) in found.iter().zip(expected) {
        assert!((volume - v).abs() < 1e-9, "volume {volume}, expected {v}");
        assert!((centroid - c).length() < 1e-9, "centroid {centroid:?}, expected {c:?}");
    }
}

/// The name of the object `number` of `role` the import `feature` reads from its file.
fn imported(feature: &Name, role: Token, number: u32) -> Name {
    Name::created(
        feature.clone(),
        role,
        vec![Name::numbered(Some(feature.clone()), role, number)],
    )
}

/// The error of an import of `text` into an empty part.
fn import_failure(text: &str) -> ImportFailure {
    match import(text).1 {
        Err(FeatureError::Import(failure)) => failure,
        other => panic!("the import fails, not {other:?}"),
    }
}

#[test]
fn the_solid_of_a_file_becomes_a_body_with_a_face_per_face_of_the_file() {
    let (part, at) = import(&file_of(&[(0.0, 0.0, 4.0, 2.0)]));
    let at = at.expect("the box imports");
    let state = part.state_after(at).expect("computed");
    assert_solids(&solids(state), &[(40.0, Vec3::new(2.0, 1.0, 2.5))]);
    let feature = part.features()[at].name().clone();
    let world = state.world();
    let body = state.bodies()[0];
    assert_eq!(world.body(body).name(), &imported(&feature, Token::Body, 1));
    let mut faces: Vec<Name> = world.body(body).faces().map(|f| f.name().clone()).collect();
    faces.sort();
    let mut expected: Vec<Name> = (1..=6).map(|n| imported(&feature, Token::Face, n)).collect();
    expected.sort();
    assert_eq!(faces, expected);
    // Edges and vertices are named at the end of the feature, as for every feature.
    assert!(world.edges().iter().all(|(_, e)| e.name().is_some()));
}

#[test]
fn several_solids_become_bodies_in_the_order_of_the_file() {
    let text = file_of(&[(0.0, 0.0, 4.0, 2.0), (10.0, 0.0, 2.0, 2.0)]);
    let (part, at) = import(&text);
    let at = at.expect("both boxes import");
    let state = part.state_after(at).expect("computed");
    assert_solids(
        &solids(state),
        &[(40.0, Vec3::new(2.0, 1.0, 2.5)), (20.0, Vec3::new(11.0, 1.0, 2.5))],
    );
    let feature = part.features()[at].name().clone();
    let names: Vec<&Name> = state.bodies().iter().map(|&b| state.world().body(b).name()).collect();
    assert_eq!(
        names,
        [&imported(&feature, Token::Body, 1), &imported(&feature, Token::Body, 2)]
    );
}

#[test]
fn the_same_file_imported_twice_gives_bodies_of_each_feature() {
    let text = file_of(&[(0.0, 0.0, 4.0, 2.0)]);
    let (mut part, first) = import(&text);
    first.expect("the first import");
    let second = import_into(&mut part, &text).expect("the second import");
    let state = part.state_after(second).expect("computed");
    let mut owners: Vec<Name> = state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b).name().features()[0].clone())
        .collect();
    owners.sort();
    assert_eq!(
        owners,
        [
            Name::numbered(None, Token::Import, 1),
            Name::numbered(None, Token::Import, 2)
        ]
    );
}

#[test]
fn text_that_is_no_exchange_structure_fails_with_its_syntax() {
    assert!(matches!(
        import_failure("solid cube\nendsolid cube\n"),
        ImportFailure::Step(StepError::Syntax(_))
    ));
}

#[test]
fn a_file_without_a_solid_or_a_sheet_fails() {
    // The box without its solid: the representation of the product holds nothing but its frame.
    let text = file_of(&[(0.0, 0.0, 4.0, 2.0)]);
    let without: String = text
        .lines()
        .filter(|line| !line.contains("MANIFOLD_SOLID_BREP"))
        .map(|line| format!("{line}\n"))
        .collect();
    assert_ne!(without, text, "the file has a solid to remove");
    assert_eq!(import_failure(&without), ImportFailure::Step(StepError::NoBody));
}

#[test]
fn a_body_that_fails_the_check_fails_the_import() {
    // One bound of a face turned against its loop: the face runs through its edges the way its neighbours do, so the
    // faces of the shell are not oriented alike, which the reader takes as given.
    let text = file_of(&[(0.0, 0.0, 4.0, 2.0)]);
    let first = text.find("FACE_BOUND").expect("a face has a bound");
    let end = first + text[first..].find(';').expect("the instance ends");
    let turned = format!(
        "{}{}{}",
        &text[..first],
        text[first..end].replace(".T.)", ".F.)"),
        &text[end..]
    );
    assert_ne!(turned, text, "the bound was turned");
    assert!(matches!(
        import_failure(&turned),
        ImportFailure::Invalid { body: 0, .. }
    ));
}

/// The text of a file with the point of its first vertex moved by `by` along x: the vertex then lies that far beside
/// the curves of its edges across x.
fn with_a_vertex_moved(text: &str, by: f64) -> String {
    let vertex = text.find("VERTEX_POINT").expect("the file has a vertex");
    let reference = vertex + text[vertex..].find('#').expect("a vertex refers to its point");
    let end = reference + text[reference..].find(')').expect("the instance ends");
    let instance = format!("{}=CARTESIAN_POINT", &text[reference..end]);
    let point = text.find(&instance).expect("the point of the vertex");
    let first = point + text[point..].find(",(").expect("a point has coordinates") + ",(".len();
    let comma = first + text[first..].find(',').expect("three coordinates");
    let x: f64 = text[first..comma].parse().expect("a coordinate is a number");
    format!("{}{:?}{}", &text[..first], x + by, &text[comma..])
}

#[test]
fn a_file_joined_within_the_tolerance_of_a_file_is_a_valid_body_that_carries_it() {
    // A vertex half the tolerance of a file beside two of its edges, five times the largest local tolerance: the
    // body passes the check of the feature with that tolerance at the vertex, and the world of the part admits it.
    let text = file_of(&[(0.0, 0.0, 4.0, 2.0)]);
    let by = 0.5 * MAX_IMPORT_TOL;
    let (mut part, at) = import(&with_a_vertex_moved(&text, by));
    let at = at.expect("the box imports");
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let largest = world.body(state.bodies()[0]).largest_tolerance();
    assert!(largest > MAX_LOCAL_TOL && largest <= MAX_IMPORT_TOL, "{largest}");
    assert!((largest - by).abs() < 1e-9, "{largest}");
    assert_eq!(world.tolerance_bound(), largest);
    let (volume, _) = solids(state)[0];
    assert!((volume - 40.0).abs() < 4.0 * 2.0 * 5.0 * by, "{volume}");
    // Its copies carry it as well.
    let layout = PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::X),
            flip: false,
            spacing: 10.0,
            count: 2,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    };
    let seed = Seed::Features(vec![part.features()[at].name().clone()]);
    let copies = pattern(&mut part, layout, seed).expect("the import is copied");
    let state = part.state_after(copies).expect("computed");
    assert_eq!(state.bodies().len(), 2);
    for &body in state.bodies() {
        assert!((state.world().body(body).largest_tolerance() - by).abs() < 1e-9);
    }
    // Twice the tolerance of a file is no meeting of the edges of a file: the reader refuses it.
    assert!(matches!(
        import_failure(&with_a_vertex_moved(&text, 2.0 * MAX_IMPORT_TOL)),
        ImportFailure::Step(StepError::Import(_))
    ));
}

#[test]
fn a_pattern_of_the_import_moves_the_bodies_of_each_copy() {
    let (mut part, at) = import(&file_of(&[(0.0, 0.0, 4.0, 2.0)]));
    let at = at.expect("the box imports");
    let layout = PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::X),
            flip: false,
            spacing: 10.0,
            count: 3,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    };
    let seed = Seed::Features(vec![part.features()[at].name().clone()]);
    let copies = pattern(&mut part, layout, seed).expect("the import is copied");
    let state = part.state_after(copies).expect("computed");
    let mut found = solids(state);
    found.sort_by(|a, b| a.1.x.total_cmp(&b.1.x));
    let expected: Vec<(f64, Vec3)> = [2.0, 12.0, 22.0]
        .into_iter()
        .map(|x| (40.0, Vec3::new(x, 1.0, 2.5)))
        .collect();
    assert_solids(&found, &expected);
}

#[test]
fn a_mirror_of_the_import_imports_the_image() {
    let (mut part, at) = import(&file_of(&[(1.0, 0.0, 4.0, 2.0)]));
    let at = at.expect("the box imports");
    let seed = Seed::Features(vec![part.features()[at].name().clone()]);
    let image = mirror(&mut part, seed).expect("the import is mirrored");
    let state = part.state_after(image).expect("computed");
    let mut found = solids(state);
    found.sort_by(|a, b| a.1.x.total_cmp(&b.1.x));
    assert_solids(
        &found,
        &[(40.0, Vec3::new(-3.0, 1.0, 2.5)), (40.0, Vec3::new(3.0, 1.0, 2.5))],
    );
}

#[test]
fn a_copy_of_a_copy_is_moved_by_both_motions() {
    let name = Name::numbered(None, Token::Import, 1);
    let mut feature = ImportFeature::new(name, "boxes.step".to_string(), Arc::from(""));
    assert!(feature.motion().is_none());
    let first = Transform::from_translation(Vec3::X * 10.0);
    let second = Transform::from_reflection(Vec3::ZERO, Vec3::X);
    feature.moved(&first);
    feature.moved(&second);
    let motion = feature.motion().expect("moved");
    // The point at 1 goes to 11, then to -11.
    let image = motion.apply_point(Vec3::X);
    assert!((image - Vec3::X * -11.0).length() < 1e-12, "{image:?}");
}
