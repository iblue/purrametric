//! Tests of the unknit feature over the part: the names of what comes off and of what is left, a Body taken apart and
//! knit again through a reference to it, copies beside the original, and the failures a user can cause.

use pm_analysis::prelude::*;
use pm_naming::{Name, Reference, Token};
use pm_topology::BodyKind;

use crate::planar_tests::last;
use crate::reference::{FeaturesReference, Need};
use crate::tests::{Block, block, body_reference, face_reference, near};
use crate::tool_tests::reference;
use crate::{Feature, FeatureError, KnitFeature, KnitResult, ParameterError, Part, State, UnknitFeature};

/// Inserts an unknit feature of `faces` and `bodies` and regenerates it; its index or the error.
fn unknit(
    part: &mut Part,
    faces: Vec<Reference>,
    bodies: Vec<Reference>,
    together: bool,
    keep: bool,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Unknit);
    let at = part.insert(Feature::Unknit(UnknitFeature::new(name, faces, bodies, together, keep)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// Per Body of the state its name, its kind and the number of its Faces, in the order of the state.
fn bodies(state: &State) -> Vec<(Name, BodyKind, usize)> {
    let world = state.world();
    state
        .bodies()
        .iter()
        .map(|&body| world.body(body))
        .map(|body| (body.name().clone(), body.kind(), body.faces().count()))
        .collect()
}

/// The names of the Faces of the state, sorted.
fn faces(state: &State) -> Vec<Name> {
    let mut names: Vec<Name> = state.world().faces().iter().map(|(_, f)| f.name().clone()).collect();
    names.sort();
    names
}

/// The volume of the only Body of the state.
fn volume(state: &State) -> f64 {
    let [body] = state.bodies()[..] else {
        panic!("one Body, got {:?}", bodies(state))
    };
    let mass = state.world().body(body).mass_properties(1e-9);
    mass.expect("converges").volume
}

#[test]
fn a_face_comes_off_as_a_sheet_of_the_feature_and_the_body_keeps_its_name() {
    let Block { mut part, .. } = block();
    let before = last(&part).clone();
    let own = bodies(&before)[0].0.clone();
    let top = face_reference(&part, 1, Token::End);
    let at = unknit(&mut part, vec![top], Vec::new(), true, false).expect("the top comes off");
    let state = last(&part);
    let sheet = Name::created(part.features()[at].name().clone(), Token::Body, Vec::new());
    assert_eq!(bodies(state), [(own, BodyKind::Sheet, 5), (sheet, BodyKind::Sheet, 1)]);
    assert_eq!(faces(state), faces(&before), "every Face keeps its name");
    // An Edge of the rim became two; a reference to it from before names both.
    let world = before.world();
    let rim = world
        .faces()
        .iter()
        .find(|(_, f)| f.name() == part_top(&before))
        .expect("the top")
        .0;
    for edge in world.face(rim).edges() {
        let name = edge.name().expect("named").clone();
        let held = Reference::new(&before, name.clone()).expect("the Edge exists");
        let hits = held.resolve(state, Need::Many).expect("resolves").hits;
        assert_eq!(hits.len(), 2, "{name:?}");
    }
}

/// The name of the end Face of the block in `state`.
fn part_top(state: &State) -> &Name {
    let role = |name: &Name| matches!(name.body(), pm_naming::NameBody::Created { role: Token::End, .. });
    let faces = state.world().faces();
    faces
        .iter()
        .map(|(_, f)| f.name())
        .find(|n| role(n))
        .expect("an end Face")
}

#[test]
fn a_body_comes_apart_and_a_knit_of_it_gives_it_back() {
    let Block { mut part, .. } = block();
    let before = last(&part).clone();
    let body = body_reference(&part, 1);
    unknit(&mut part, Vec::new(), vec![body.clone()], true, false).expect("the block comes apart");
    let apart = last(&part).clone();
    assert_eq!(apart.bodies().len(), 6);
    assert!(
        bodies(&apart)
            .iter()
            .all(|(_, kind, faces)| (*kind, *faces) == (BodyKind::Sheet, 1))
    );
    assert_eq!(faces(&apart), faces(&before));
    // The reference to the block names its six pieces.
    let name = part.new_feature_name(Token::Knit);
    let at = part.insert(Feature::Knit(KnitFeature::new(name, vec![body], KnitResult::Solid)));
    part.regenerate(at).expect("the six Faces close");
    let again = last(&part);
    assert_eq!(faces(again), faces(&before));
    assert_eq!(bodies(again)[0].1, BodyKind::Solid);
    assert!(near(volume(again), volume(&before)));
}

#[test]
fn neighbours_stay_together_or_come_apart_and_a_chosen_body_takes_its_faces_along() {
    for (together, sheets) in [(true, vec![2]), (false, vec![1, 1])] {
        let Block { mut part, .. } = block();
        let chosen = [Token::End, Token::Side]
            .map(|role| face_reference(&part, 1, role))
            .to_vec();
        unknit(&mut part, chosen, Vec::new(), together, false).expect("two Faces come off");
        let mut sizes: Vec<usize> = bodies(last(&part)).iter().map(|(_, _, faces)| *faces).collect();
        assert_eq!(sizes.remove(0), 4, "the Body");
        assert_eq!(sizes, sheets);
    }
    let Block { mut part, .. } = block();
    let (top, body) = (face_reference(&part, 1, Token::End), body_reference(&part, 1));
    unknit(&mut part, vec![top], vec![body], true, false).expect("the block comes apart");
    assert_eq!(last(&part).bodies().len(), 6);
}

#[test]
fn a_copy_leaves_the_original_as_it_is() {
    let Block { mut part, .. } = block();
    let before = last(&part).clone();
    let top = face_reference(&part, 1, Token::End);
    let source = part_top(&before).clone();
    let at = unknit(&mut part, vec![top], Vec::new(), true, true).expect("a copy of the top");
    let state = last(&part);
    let feature = part.features()[at].name().clone();
    assert_eq!(bodies(state)[0], bodies(&before)[0], "the block is the solid it was");
    assert_eq!(
        bodies(state)[1],
        (
            Name::created(feature.clone(), Token::Body, Vec::new()),
            BodyKind::Sheet,
            1
        )
    );
    assert!(faces(state).contains(&Name::created(feature, Token::Face, vec![source])));
    // Every Face of the block as a copy of its own, and a copy of a sheet that nothing could be taken off.
    let Block { mut part, .. } = block();
    let body = body_reference(&part, 1);
    unknit(&mut part, Vec::new(), vec![body], true, true).expect("copies of all Faces");
    let made = bodies(last(&part));
    assert_eq!((made.len(), made[0].1), (7, BodyKind::Solid));
    let single = reference(&part, &made[6].0);
    unknit(&mut part, Vec::new(), vec![single], true, true).expect("a copy of a single Face");
    assert_eq!(last(&part).bodies().len(), 8);
}

#[test]
fn a_sheet_that_is_whole_already_is_refused_with_what_was_chosen() {
    let Block { mut part, .. } = block();
    let top = face_reference(&part, 1, Token::End);
    let name = part_top(last(&part)).clone();
    unknit(&mut part, vec![top], Vec::new(), true, false).expect("the top comes off");
    let made = bodies(last(&part));
    let (face, sheet) = (reference(&part, &name), reference(&part, &made[1].0));
    let refused =
        |faces: Vec<Reference>, bodies: Vec<Reference>| match unknit(&mut part.clone(), faces, bodies, false, false) {
            Err(FeatureError::Parameter(ParameterError::NothingToUnknit(names))) => names,
            other => panic!("nothing comes off: {other:?}"),
        };
    assert_eq!(refused(vec![face], Vec::new()), [name]);
    assert_eq!(refused(Vec::new(), vec![sheet]), [made[1].0.clone()]);
}
