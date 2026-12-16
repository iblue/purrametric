//! Tests of the delete face and the delete body feature over the part: the sheets a body leaves without some of its
//! faces, with the names everything had; the patch that closes what they leave instead, and what it cannot close; the
//! bodies that go, solids and sheets; what a later feature still finds; and the references of both.

use pm_analysis::prelude::*;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_topology::{BodyKind, Closedness};

use crate::Seed;
use crate::prelude::*;
use crate::tests::{boxes, face_reference};
use crate::{
    BasePlane, DeleteBodyFeature, DeleteFaceFeature, DeleteFaceOption, Feature, FeatureError, FilletFeature, FilletSet,
    MirrorFeature, OperationError, Part, PlaneChoice, ReferenceError, State,
};
use pm_operations::PatchError;

/// A part with one box over [0, 4] × [0, 2] × [0, 5], a new body; the index of its extrusion.
fn one_box() -> (Part, usize) {
    let (part, _) = boxes(&[(0.0, 0.0, 4.0, 2.0)]);
    let at = part.features().len() - 1;
    (part, at)
}

/// The references to the faces of the state after `at` whose names have the role `role`.
fn faces_with_role(part: &Part, at: usize, role: Token) -> Vec<Reference> {
    let state = part.state_after(at).expect("computed");
    let mut names: Vec<Name> = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .filter(|n| matches!(n.body(), NameBody::Created { role: r, .. } if *r == role))
        .collect();
    names.sort();
    names
        .into_iter()
        .map(|name| Reference::new(state, name).expect("the face exists"))
        .collect()
}

/// Inserts a delete face feature of `faces` and regenerates it; its index or the error.
fn delete_faces(part: &mut Part, faces: Vec<Reference>) -> Result<usize, FeatureError> {
    delete_faces_with(part, faces, DeleteFaceOption::Delete)
}

/// Inserts a delete face feature of `faces` with `option` and regenerates it; its index or the error.
fn delete_faces_with(part: &mut Part, faces: Vec<Reference>, option: DeleteFaceOption) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::DeleteFace);
    let at = part.insert(Feature::DeleteFace(DeleteFaceFeature::new(name, faces, option)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// Inserts a delete body feature of `bodies` and regenerates it; its index or the error.
fn delete_bodies(part: &mut Part, bodies: Vec<Reference>) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::DeleteBody);
    let at = part.insert(Feature::DeleteBody(DeleteBodyFeature::new(name, bodies)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The names of the faces and of the edges of the state, each sorted.
fn names_of(state: &State) -> (Vec<Name>, Vec<Name>) {
    let world = state.world();
    let mut faces: Vec<Name> = world.faces().iter().map(|(_, f)| f.name().clone()).collect();
    let mut edges: Vec<Name> = world
        .edges()
        .iter()
        .map(|(_, e)| e.name().expect("named at the end of a feature").clone())
        .collect();
    faces.sort();
    edges.sort();
    (faces, edges)
}

/// Per body of the state its kind and the number of its faces, in the order of the state.
fn bodies_of(state: &State) -> Vec<(BodyKind, usize)> {
    let world = state.world();
    let bodies = state.bodies().iter();
    bodies
        .map(|&b| (world.body(b).kind(), world.body(b).faces().count()))
        .collect()
}

/// The reference to the body named `name` in the state after `at`.
fn body(part: &Part, at: usize, name: &Name) -> Reference {
    Reference::new(part.state_after(at).expect("computed"), name.clone()).expect("the body exists")
}

#[test]
fn a_box_without_its_top_is_an_open_sheet_that_keeps_every_name() {
    let (mut part, extrusion) = one_box();
    let before = part.state_after(extrusion).expect("computed").clone();
    let (faces, edges) = names_of(&before);
    let body_name = before.world().body(before.bodies()[0]).name().clone();
    let top = face_reference(&part, extrusion, Token::End);
    let at = delete_faces(&mut part, vec![top.clone()]).expect("the top goes");
    let state = part.state_after(at).expect("computed");
    assert_eq!(bodies_of(state), vec![(BodyKind::Sheet, 5)]);
    let sheet = state.world().body(state.bodies()[0]);
    assert_eq!(sheet.name(), &body_name, "the body stays the body it was");
    assert_eq!(sheet.outer_shell().expect("a shell").closedness(), Closedness::Open);
    // The four sides and the floor of 4 by 2 by 5.
    let area = sheet.area(1e-9).expect("converges");
    assert!((area - (2.0 * (4.0 + 2.0) * 5.0 + 8.0)).abs() < 1e-9, "{area}");
    let (remaining, kept) = names_of(state);
    let expected: Vec<Name> = faces.into_iter().filter(|name| name != top.name()).collect();
    assert_eq!(remaining, expected, "no face is renamed");
    assert_eq!(
        kept, edges,
        "the edges of the top are the boundary now, under the names they had"
    );
}

#[test]
fn faces_left_apart_are_sheets_of_their_own_and_a_body_without_faces_is_gone() {
    // Without its sides the box is its floor and its top: two sheets, told apart by their names.
    let (mut part, extrusion) = one_box();
    let sides = faces_with_role(&part, extrusion, Token::Side);
    assert_eq!(sides.len(), 4);
    let at = delete_faces(&mut part, sides).expect("the sides go");
    let state = part.state_after(at).expect("computed");
    assert_eq!(bodies_of(state), vec![(BodyKind::Sheet, 1), (BodyKind::Sheet, 1)]);
    let names: Vec<&Name> = state.bodies().iter().map(|&b| state.world().body(b).name()).collect();
    assert_ne!(names[0], names[1]);

    // Every face of the box: nothing remains of it.
    let (mut part, extrusion) = one_box();
    let all: Vec<Reference> = [Token::Start, Token::End, Token::Side]
        .into_iter()
        .flat_map(|role| faces_with_role(&part, extrusion, role))
        .collect();
    let at = delete_faces(&mut part, all).expect("every face goes");
    assert!(part.state_after(at).expect("computed").bodies().is_empty());
}

#[test]
fn a_later_feature_finds_what_remains_and_misses_what_went() {
    let (mut part, extrusion) = one_box();
    let top = face_reference(&part, extrusion, Token::End);
    let floor = face_reference(&part, extrusion, Token::Start);
    let at = delete_faces(&mut part, vec![top.clone()]).expect("the top goes");
    // The sheet mirrors in Front as a body of its own, found by the name the box had.
    let state = part.state_after(at).expect("computed");
    let sheet = body(&part, at, state.world().body(state.bodies()[0]).name());
    let name = part.new_feature_name(Token::Mirror);
    let mirror = MirrorFeature::new(
        name,
        PlaneChoice::Base(BasePlane::Front),
        Seed::bodies(vec![sheet]),
        false,
    );
    let mirrored = part.insert(Feature::Mirror(mirror));
    part.regenerate(mirrored).expect("the sheet mirrors");
    let state = part.state_after(mirrored).expect("computed");
    assert_eq!(bodies_of(state), vec![(BodyKind::Sheet, 5), (BodyKind::Sheet, 5)]);
    // The floor is still there to delete; the top is not.
    part.set_rollback(at + 1);
    let again = delete_faces(&mut part, vec![floor]).expect("the floor goes");
    assert_eq!(
        bodies_of(part.state_after(again).expect("computed")),
        vec![(BodyKind::Sheet, 4)]
    );
    part.set_rollback(at + 1);
    let error = delete_faces(&mut part, vec![top]).expect_err("the top is gone");
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::Lost)),
        "{error:?}"
    );
}

#[test]
fn bodies_are_deleted_by_name_solids_and_sheets_and_the_others_stay_as_they_are() {
    let (mut part, names) = boxes(&[(0.0, 0.0, 4.0, 2.0), (10.0, 0.0, 4.0, 2.0), (20.0, 0.0, 4.0, 2.0)]);
    let last = part.features().len() - 1;
    let kept = names_of(part.state_after(last).expect("computed"));
    let second = vec![body(&part, last, &names[1])];
    let at = delete_bodies(&mut part, second).expect("the second box goes");
    let state = part.state_after(at).expect("computed");
    assert!(state.bodies_of(BodyKind::Solid).eq(state.bodies().iter().copied()));
    assert!(state.bodies_of(BodyKind::Sheet).next().is_none());
    let remaining: Vec<Name> = state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b).name().clone())
        .collect();
    assert_eq!(remaining, vec![names[0].clone(), names[2].clone()]);
    let (faces, edges) = names_of(state);
    assert_eq!((faces.len(), edges.len()), (12, 24));
    assert!(faces.iter().all(|name| kept.0.contains(name)) && edges.iter().all(|name| kept.1.contains(name)));

    // A sheet goes as a solid does, and a part may be left without a body.
    let top = faces_with_role(&part, at, Token::End).remove(0);
    let opened = delete_faces(&mut part, vec![top]).expect("a top goes");
    let state = part.state_after(opened).expect("computed");
    assert_eq!(bodies_of(state), vec![(BodyKind::Sheet, 5), (BodyKind::Solid, 6)]);
    assert!(state.bodies_of(BodyKind::Sheet).eq([state.bodies()[0]]));
    assert!(state.bodies_of(BodyKind::Solid).eq([state.bodies()[1]]));
    let both: Vec<Reference> = [&names[0], &names[2]].map(|name| body(&part, opened, name)).to_vec();
    let at = delete_bodies(&mut part, both).expect("both go");
    assert!(part.state_after(at).expect("computed").bodies().is_empty());
    assert_eq!(part.state_after(at).expect("computed").world().faces().live(), 0);

    // A body that is gone is lost to the next feature.
    let gone = vec![body(&part, opened, &names[0])];
    let error = delete_bodies(&mut part, gone).expect_err("gone");
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::Lost)),
        "{error:?}"
    );
}

#[test]
fn the_references_are_the_faces_and_the_bodies_in_their_order() {
    let (part, names) = boxes(&[(0.0, 0.0, 4.0, 2.0), (10.0, 0.0, 4.0, 2.0)]);
    let last = part.features().len() - 1;
    let faces = vec![
        face_reference(&part, last, Token::End),
        face_reference(&part, last, Token::Start),
    ];
    let mut feature = Feature::DeleteFace(DeleteFaceFeature::new(
        Name::numbered(None, Token::DeleteFace, 1),
        faces.clone(),
        DeleteFaceOption::Delete,
    ));
    assert_eq!(feature.kind(), Token::DeleteFace);
    assert_eq!(feature.references(), faces.iter().collect::<Vec<_>>());
    feature.set_reference(1, faces[0].clone());
    assert_eq!(feature.references(), vec![&faces[0], &faces[0]]);
    assert!(feature.consumes().is_empty());

    let bodies: Vec<Reference> = names.iter().map(|name| body(&part, last, name)).collect();
    let mut feature = Feature::DeleteBody(DeleteBodyFeature::new(
        Name::numbered(None, Token::DeleteBody, 1),
        bodies.clone(),
    ));
    assert_eq!(feature.kind(), Token::DeleteBody);
    assert_eq!(feature.references(), bodies.iter().collect::<Vec<_>>());
    feature.set_reference(0, bodies[1].clone());
    assert_eq!(feature.references(), vec![&bodies[1], &bodies[1]]);
}

/// The reference to the edge of the state after `at` between the end of the box and a side of it, the first by name.
fn edge_of_the_end(part: &Part, at: usize) -> Reference {
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let role = |n: &Name| match n.body() {
        NameBody::Created { role, .. } => Some(*role),
        _ => None,
    };
    let mut edges: Vec<Name> = world
        .edges()
        .iter()
        .filter(|&(id, _)| {
            let mut roles: Vec<Option<Token>> = world.edge(id).lanes().map(|l| role(l.face().name())).collect();
            roles.sort();
            roles == vec![Some(Token::Side), Some(Token::End)]
        })
        .map(|(_, e)| e.name().expect("named").clone())
        .collect();
    edges.sort();
    Reference::new(state, edges[0].clone()).expect("the edge exists")
}

#[test]
fn a_patched_fillet_gives_the_box_back_with_every_name() {
    // The box, a fillet on an edge of its end, and the fillet deleted with its hole patched: the box again, a solid
    // of the volume 4 · 2 · 5, whose faces and edges have the names they had before the fillet. The edge where end
    // and side meet again is named after them at the end of the feature, as it was.
    let (mut part, at) = one_box();
    let before = names_of(part.state_after(at).expect("computed"));
    let edge = edge_of_the_end(&part, at);
    let name = part.new_feature_name(Token::Fillet);
    let set = FilletSet {
        targets: vec![edge],
        size: 0.5,
        controls: Vec::new(),
    };
    let fillet = part.insert(Feature::Fillet(FilletFeature::new(name, vec![set], true)));
    part.regenerate(fillet).expect("the fillet");
    let rounds = faces_with_role(&part, fillet, Token::Blend);
    assert_eq!(rounds.len(), 1);
    let patched = delete_faces_with(&mut part, rounds, DeleteFaceOption::Patch).expect("end and side meet again");
    let state = part.state_after(patched).expect("computed");
    assert_eq!(bodies_of(state), vec![(BodyKind::Solid, 6)]);
    assert_eq!(names_of(state), before);
    let body = state.bodies()[0];
    let volume = state
        .world()
        .body(body)
        .mass_properties(1e-9)
        .expect("converges")
        .volume;
    assert!((volume - 40.0).abs() < 1e-6, "{volume}");
}

#[test]
fn a_patch_that_does_not_close_names_the_face_and_keeps_the_state_before() {
    // The sides of the box are parallel in pairs: without its end, nothing closes.
    let (mut part, at) = one_box();
    let ends = faces_with_role(&part, at, Token::End);
    let error = delete_faces_with(&mut part, ends.clone(), DeleteFaceOption::Patch).expect_err("nothing closes");
    let FeatureError::Operation(failure) = error else {
        panic!("{error:?}");
    };
    assert!(
        matches!(failure.error, OperationError::Patch(PatchError::DoesNotClose(_))),
        "{failure:?}"
    );
    assert_eq!(failure.objects, vec![ends[0].name().clone()]);
}
