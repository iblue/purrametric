//! Tests of finding the objects of this kernel at the points of an old part: on the old box of the tests of the
//! translation (x from 0 to 20, y from 0 to 10, z from 0 to 5; its diagonal gives a reach of 0.0229) and on sheets.

use pm_face_algorithms::FaceAlgorithmsEdgeRef;
use pm_numerics::Vec3;
use pm_topology::FaceId;
use serde_json::json;

use super::*;
use crate::tests::{block, line_sketch, translate};

/// The face of the box `state` whose plane holds the point `on` and has the normal `normal`.
fn face_of_box(state: &State, on: Vec3, normal: Vec3) -> FaceId {
    let world = state.world();
    let faces: Vec<FaceId> = state
        .bodies()
        .iter()
        .flat_map(|&b| world.body(b).faces())
        .filter(|f| {
            let (uv, d) = pm_geometric_algorithms::GeometricAlgorithmsSurface::project(f.surface(), on, f.uv_box());
            d < 1e-9 && (f.normal(uv) - normal).length() < 1e-9
        })
        .map(|f| f.id())
        .collect();
    assert_eq!(faces.len(), 1, "one face of the box in that plane");
    faces[0]
}

#[test]
fn a_face_is_at_a_point_over_its_interior_within_the_reach_and_a_share_of_the_depth() {
    let translation = translate(block()).expect("translated");
    let state = translation.part.current();
    let top = face_of_box(state, Vec3::new(10.0, 5.0, 5.0), Vec3::Z);
    let reach = reach(state);
    assert!((reach - 1e-3 * pm_numerics::sqrt(20.0 * 20.0 + 10.0 * 10.0 + 5.0 * 5.0)).abs() < 1e-12);
    // On the face, and within the reach above it, as a face this kernel computes as the earlier one did.
    assert_eq!(face_at(state, Vec3::new(10.0, 5.0, 5.0)), Ok(top));
    assert_eq!(face_at(state, Vec3::new(3.0, 1.0, 5.0 + 0.9 * reach)), Ok(top));
    // Over the middle of the top the foot lies 5 deep: the face parts by up to a fifth of that beyond the reach, as one
    // this kernel computes by another method.
    let parted = reach + PARTING * 5.0;
    assert_eq!(face_at(state, Vec3::new(10.0, 5.0, 5.0 + 0.99 * parted)), Ok(top));
    assert!(matches!(
        face_at(state, Vec3::new(10.0, 5.0, 5.0 + 1.01 * parted)),
        Err(TranslationError::Unresolved(_))
    ));
    // The share follows the depth: 1 deep, a point as high is too far.
    assert!(matches!(
        face_at(state, Vec3::new(10.0, 1.0, 5.0 + 0.99 * parted)),
        Err(TranslationError::Unresolved(_))
    ));
    assert_eq!(
        face_at(state, Vec3::new(10.0, 1.0, 5.0 + 0.99 * (reach + PARTING))),
        Ok(top)
    );
}

#[test]
fn a_point_beside_a_face_finds_it_within_the_reach_alone() {
    // A sheet in the plane y = 0, x from 0 to 20, z from 0 to 10: beyond its rim at x = 20 the foot of a point lies
    // outside the face, whose distance is then the distance to the rim.
    let features = vec![
        line_sketch("F1", json!({"kind": "std", "id": "front"}), [0.0, 0.0], [20.0, 0.0]),
        json!({"id": "F2", "type": "surfaceExtrude", "sketch": "F1", "end": "blind", "depth": 10}),
    ];
    let translation = translate(features).expect("translated");
    let state = translation.part.current();
    let r = reach(state);
    let sheet = face_at(state, Vec3::new(10.0, 0.0, 5.0)).expect("the sheet");
    assert_eq!(face_at(state, Vec3::new(20.0 + 0.9 * r, 0.0, 5.0)), Ok(sheet));
    assert!(matches!(
        face_at(state, Vec3::new(20.0 + 1.1 * r, 0.0, 5.0)),
        Err(TranslationError::Unresolved(_))
    ));
    // On the box, a point over the side x = 20 just below the top: the top passes it beside its edge, much nearer than
    // a share of the size of the top, and is not taken.
    let translation = translate(block()).expect("translated");
    let state = translation.part.current();
    let r = reach(state);
    let side = face_of_box(state, Vec3::new(20.0, 5.0, 2.5), Vec3::X);
    assert_eq!(face_at(state, Vec3::new(20.0 + 0.5 * r, 5.0, 4.9)), Ok(side));
    assert!(matches!(
        face_at(state, Vec3::new(20.0 + 2.0 * r, 5.0, 4.9)),
        Err(TranslationError::Unresolved(_))
    ));
}

#[test]
fn an_edge_is_the_nearest_within_the_reach_or_between_the_faces_its_names_are_at_however_far() {
    let translation = translate(block()).expect("translated");
    let state = translation.part.current();
    let top = face_of_box(state, Vec3::new(10.0, 5.0, 5.0), Vec3::Z);
    let front = face_of_box(state, Vec3::new(10.0, 0.0, 2.5), -Vec3::Y);
    let back = face_of_box(state, Vec3::new(10.0, 10.0, 2.5), Vec3::Y);
    let between = |edge: EdgeId| {
        let mut faces: Vec<FaceId> = state.world().edge(edge).faces().map(|f| f.id()).collect();
        faces.sort_unstable();
        faces
    };
    let sorted = |mut faces: Vec<FaceId>| {
        faces.sort_unstable();
        faces
    };
    // A middle off the edge by more than the reach: the edges between the faces found, the nearest of them.
    let off = Vec3::new(10.0, 0.0, 6.0);
    let edge = edge_at(state, off, &[Some(vec![top]), Some(vec![front])]).expect("the edge of the top and the front");
    assert_eq!(between(edge), sorted(vec![top, front]));
    let edge = edge_at(state, off, &[Some(vec![back]), Some(vec![top])]).expect("the edge of the top and the back");
    assert_eq!(between(edge), sorted(vec![top, back]));
    // Faces that do not meet have no edge between them.
    assert!(matches!(
        edge_at(state, off, &[Some(vec![front]), Some(vec![back])]),
        Err(TranslationError::Unresolved(_))
    ));
    // An edge within the reach of the middle is a candidate whatever its faces, and the nearer one wins.
    let on = Vec3::new(10.0, 0.0, 5.0);
    let edge = edge_at(state, on, &[Some(vec![back]), Some(vec![top])]).expect("the edge at the middle");
    assert_eq!(between(edge), sorted(vec![top, front]));
    // A face not found: the edges within the reach of the middle alone.
    let edge = edge_at(state, on, &[Some(vec![top]), None]).expect("the edge at the middle");
    assert!(state.world().edge(edge).project(on).1 < 1e-9);
    assert!(matches!(
        edge_at(state, off, &[Some(vec![top]), None]),
        Err(TranslationError::Unresolved(_))
    ));
    // A box has no edge of one face.
    assert!(matches!(
        edge_at(state, on, &[None]),
        Err(TranslationError::Unresolved(_))
    ));
}

#[test]
fn two_sheets_lying_on_each_other_are_two_faces_at_a_point() {
    // Two sheets of the same line, extruded alike: a point on them names neither.
    let front = json!({"kind": "std", "id": "front"});
    let features = vec![
        line_sketch("F1", front.clone(), [0.0, 0.0], [20.0, 0.0]),
        json!({"id": "F2", "type": "surfaceExtrude", "sketch": "F1", "end": "blind", "depth": 10}),
        line_sketch("F3", front, [0.0, 0.0], [20.0, 0.0]),
        json!({"id": "F4", "type": "surfaceExtrude", "sketch": "F3", "end": "blind", "depth": 10}),
    ];
    let translation = translate(features).expect("translated");
    let state = translation.part.current();
    assert_eq!(state.bodies().len(), 2);
    let at = Vec3::new(10.0, 0.0, 5.0);
    assert!(matches!(face_at(state, at), Err(TranslationError::Unresolved(what)) if what.contains("two faces")));
}
