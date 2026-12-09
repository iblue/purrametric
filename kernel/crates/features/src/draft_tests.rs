//! Tests of the draft feature over the part: the sides of the block 20 × 10 × 5 drafted about a base plane and about a
//! face of the block, with the pull reversed, a side with its tangent round by propagation (the round taken out and
//! built again), and the failures a user can cause.

use std::f64::consts::{FRAC_PI_2, PI};

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::Surface;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::Vec3;
use pm_oriented_geometry::prelude::*;
use pm_topology::BodyKind;

use crate::planar_tests::{box_walls, last};
use crate::tests::block;
use crate::tool_tests::reference;
use crate::{
    BasePlane, DraftFeature, Feature, FeatureError, FilletFeature, FilletSet, ParameterError, Part, PlaneChoice, State,
};

/// The draft angle of the tests, in rad: 5°.
fn five_degrees() -> f64 {
    5.0 * PI / 180.0
}

/// Inserts a draft feature drafting the faces named `faces` by `angle` about `neutral` and regenerates it; its index
/// or the error.
fn draft(
    part: &mut Part,
    neutral: PlaneChoice,
    faces: &[Name],
    angle: f64,
    (flip, propagate): (bool, bool),
) -> Result<usize, FeatureError> {
    let faces: Vec<Reference> = faces.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::Draft);
    let at = part.insert(Feature::Draft(DraftFeature::new(
        name, neutral, faces, angle, flip, propagate,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The name of the face of the body `k` of `state` whose normal at its inner point is `normal`.
fn face_facing(state: &State, k: usize, normal: Vec3) -> Name {
    state
        .world()
        .body(state.bodies()[k])
        .faces()
        .find(|f| f.normal(f.inner_point()).coincides(normal, 1e-9))
        .expect("a face of that normal")
        .name()
        .clone()
}

/// The names of the faces of the body `k` of `state` whose normal at their inner point is horizontal: the sides.
fn sides(state: &State, k: usize) -> Vec<Name> {
    state
        .world()
        .body(state.bodies()[k])
        .faces()
        .filter(|f| f.normal(f.inner_point()).z.abs() < 1e-9)
        .map(|f| f.name().clone())
        .collect()
}

/// The names of the faces of the body `k` of `state`, sorted.
fn face_names(state: &State, k: usize) -> Vec<Name> {
    let mut names: Vec<Name> = state
        .world()
        .body(state.bodies()[k])
        .faces()
        .map(|f| f.name().clone())
        .collect();
    names.sort();
    names
}

/// The volume of the body `k` of `state`.
fn volume(state: &State, k: usize) -> f64 {
    state
        .world()
        .body(state.bodies()[k])
        .mass_properties(1e-9)
        .expect("converges")
        .volume
}

/// The volume of the block 20 × 10 × 5 whose sides lean in by `rate` per unit of height (out where it is negative):
/// the integral of (20 − 2 · rate · z) · (10 − 2 · rate · z) over z from 0 to 5.
fn leaning_block(rate: f64) -> f64 {
    let (a, b, h) = (20.0, 10.0, 5.0);
    a * b * h - rate * (a + b) * h * h + 4.0 * rate * rate * h * h * h / 3.0
}

#[test]
fn the_sides_of_a_block_narrow_along_the_pull_or_widen_against_it_and_every_face_keeps_its_name() {
    let rate = pm_numerics::tan(five_degrees());
    for (flip, expected) in [(false, leaning_block(rate)), (true, leaning_block(-rate))] {
        let mut part = block().part;
        let before = last(&part).clone();
        let at = draft(
            &mut part,
            PlaneChoice::Base(BasePlane::Top),
            &sides(&before, 0),
            five_degrees(),
            (flip, false),
        )
        .expect("the sides are drafted");
        let state = part.state_after(at).expect("computed");
        assert_eq!(
            face_names(state, 0),
            face_names(&before, 0),
            "every face keeps its name"
        );
        let world = state.world();
        let drafted = world.body(state.bodies()[0]);
        assert_eq!(drafted.kind(), BodyKind::Solid);
        assert_eq!(
            drafted.name(),
            before.world().body(before.bodies()[0]).name(),
            "the solid keeps its name"
        );
        assert!(
            (volume(state, 0) - expected).abs() < 1e-6,
            "{flip}: {}",
            volume(state, 0)
        );
        assert!(
            drafted.edges().all(|e| e.name().is_some()),
            "named at the end of the feature"
        );
    }
}

#[test]
fn a_neutral_face_pulls_away_from_its_material_and_keeps_its_size() {
    // About the bottom the pull runs up, into the block, as about the top plane through it; about the top it runs down,
    // and the top keeps its corners while the bottom narrows.
    let rate = pm_numerics::tan(five_degrees());
    for (normal, top_corner) in [
        (-Vec3::Z, Vec3::new(20.0 - 5.0 * rate, 10.0 - 5.0 * rate, 5.0)),
        (Vec3::Z, Vec3::new(20.0, 10.0, 5.0)),
    ] {
        let mut part = block().part;
        let before = last(&part).clone();
        let neutral = reference(&part, &face_facing(&before, 0, normal));
        let at = draft(
            &mut part,
            PlaneChoice::On(neutral),
            &sides(&before, 0),
            five_degrees(),
            (false, false),
        )
        .expect("the sides are drafted");
        let state = part.state_after(at).expect("computed");
        assert!(
            (volume(state, 0) - leaning_block(rate)).abs() < 1e-6,
            "{}",
            volume(state, 0)
        );
        let world = state.world();
        assert!(
            world
                .body(state.bodies()[0])
                .vertices()
                .any(|v| v.point().dist(top_corner) < 1e-6),
            "a corner of the top at {top_corner:?}"
        );
    }
}

/// The block with its vertical edge between two sides rounded with radius 2, and the names of the round and of the
/// sides beside it.
fn rounded() -> (Part, Name, [Name; 2]) {
    let mut part = block().part;
    let state = last(&part).clone();
    let world = state.world();
    let vertical = world
        .body(state.bodies()[0])
        .edges()
        .filter(|e| e.lanes().all(|l| l.face().normal(l.face().inner_point()).z.abs() < 0.5))
        .map(|e| e.name().expect("named").clone())
        .min()
        .expect("a vertical edge");
    let name = part.new_feature_name(Token::Fillet);
    let set = FilletSet {
        targets: vec![reference(&part, &vertical)],
        radius: 2.0,
        controls: Vec::new(),
    };
    let at = part.insert(Feature::Fillet(FilletFeature::new(name, vec![set], true)));
    part.regenerate(at).expect("the edge is rounded");
    let state = last(&part);
    let world = state.world();
    let round = world
        .body(state.bodies()[0])
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("the round");
    let beside: Vec<Name> = round
        .lanes()
        .map(|l| l.edge())
        .filter(|e| e.lanes().all(|l| l.face().normal(l.face().inner_point()).z.abs() < 0.5))
        .filter_map(|e| e.lanes().map(|l| l.face()).find(|f| f.id() != round.id()))
        .map(|f| f.name().clone())
        .collect();
    let [first, second] = <[Name; 2]>::try_from(beside).expect("two sides beside the round");
    let round = round.name().clone();
    (part, round, [first, second])
}

#[test]
fn propagation_drafts_the_round_and_the_side_beyond_it_as_choosing_them_does() {
    // One side beside the round with propagation drafts its smooth closure, the round and the other side; that is the
    // same as choosing the three. The round is a fillet: it is taken out, the two sides are drafted, and it is built
    // again with its radius 2 along the slanted edge between them. Every section is the rectangle with the two sides
    // moved in by d = z · tan 5°, less the corner the round cuts off: across the edge the drafted sides meet at the
    // angle π − θ, θ the angle between their normals (1, 0, t) and (0, 1, t) with cos θ = t² / (1 + t²), so the round
    // cuts off r² (tan(θ / 2) − θ / 2) across the edge, and √(1 + 2t²) times that in a horizontal section, since the
    // edge runs along (−t, −t, 1). The volume is the integral of the area of the section, a quadratic in z, by
    // Simpson's rule, which is exact for it.
    let (part, round, [side, other]) = rounded();
    let (mut propagated, mut chosen) = (part.clone(), part);
    let before = last(&propagated).clone();
    let top = PlaneChoice::Base(BasePlane::Top);
    let at = draft(
        &mut propagated,
        top.clone(),
        std::slice::from_ref(&side),
        five_degrees(),
        (false, true),
    )
    .expect("propagated");
    let by_propagation = propagated.state_after(at).expect("computed").clone();
    let at = draft(&mut chosen, top, &[side, round, other], five_degrees(), (false, false)).expect("chosen");
    let by_choice = chosen.state_after(at).expect("computed");
    assert!((volume(&by_propagation, 0) - volume(by_choice, 0)).abs() < 1e-9);
    assert_eq!(face_names(&by_propagation, 0), face_names(&before, 0));
    let rate = pm_numerics::tan(five_degrees());
    let between = pm_numerics::acos(rate * rate / (1.0 + rate * rate));
    let corner = 4.0 * (pm_numerics::tan(between / 2.0) - between / 2.0) * pm_numerics::sqrt(1.0 + 2.0 * rate * rate);
    let area = |z: f64| {
        let d = z * rate;
        (20.0 - d) * (10.0 - d) - corner
    };
    let expected = 5.0 / 6.0 * (area(0.0) + 4.0 * area(2.5) + area(5.0));
    assert!(
        (volume(&by_propagation, 0) - expected).abs() < 1e-6,
        "{}",
        volume(&by_propagation, 0)
    );
}

#[test]
fn a_face_across_the_pull_is_refused_with_the_face() {
    // The top lies in a plane parallel to the neutral plane: its rulings never meet it.
    let mut part = block().part;
    let top = face_facing(last(&part), 0, Vec3::Z);
    let failed = draft(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        std::slice::from_ref(&top),
        five_degrees(),
        (false, false),
    );
    assert!(
        matches!(&failed, Err(FeatureError::Parameter(ParameterError::NoNeutralCurve { face })) if *face == top),
        "{failed:?}"
    );
}

#[test]
fn a_fillet_chosen_alone_is_refused_since_it_follows_its_faces() {
    // A round along a top edge, made by a fillet: a cylinder across the pull, which would have no drafted surface. As a
    // blend it gets none; it follows the faces it stands on, and with none of them chosen nothing changes.
    let mut part = block().part;
    let state = last(&part).clone();
    let world = state.world();
    let horizontal = world
        .body(state.bodies()[0])
        .edges()
        .filter(|e| e.lanes().any(|l| l.face().normal(l.face().inner_point()).z > 0.5))
        .map(|e| e.name().expect("named").clone())
        .min()
        .expect("a top edge");
    let name = part.new_feature_name(Token::Fillet);
    let set = FilletSet {
        targets: vec![reference(&part, &horizontal)],
        radius: 1.0,
        controls: Vec::new(),
    };
    let at = part.insert(Feature::Fillet(FilletFeature::new(name, vec![set], false)));
    part.regenerate(at).expect("the edge is rounded");
    let state = last(&part);
    let round = state
        .world()
        .body(state.bodies()[0])
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("the round")
        .name()
        .clone();
    let failed = draft(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        std::slice::from_ref(&round),
        five_degrees(),
        (false, false),
    );
    assert!(
        matches!(&failed, Err(FeatureError::Parameter(ParameterError::OnlyBlends { faces })) if *faces == [round]),
        "{failed:?}"
    );
}

#[test]
fn an_angle_outside_its_range_a_face_of_a_sheet_and_a_curved_neutral_face_are_refused() {
    for angle in [0.0, -0.1, FRAC_PI_2, f64::INFINITY] {
        let mut part = block().part;
        let faces = sides(last(&part), 0);
        let failed = draft(
            &mut part,
            PlaneChoice::Base(BasePlane::Top),
            &faces,
            angle,
            (false, false),
        );
        assert!(
            matches!(failed, Err(FeatureError::Parameter(ParameterError::DraftAngleOutOfRange { angle: a })) if a == angle),
            "{angle}: {failed:?}"
        );
    }
    let mut part = block().part;
    let faces = sides(last(&part), 0);
    let failed = draft(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &faces,
        f64::NAN,
        (false, false),
    );
    assert!(matches!(
        failed,
        Err(FeatureError::Parameter(ParameterError::DraftAngleOutOfRange { .. }))
    ));
    let mut sheets = box_walls();
    let state = last(&sheets).clone();
    let wall = state
        .world()
        .body(state.bodies()[0])
        .faces()
        .next()
        .expect("a wall")
        .name()
        .clone();
    let failed = draft(
        &mut sheets,
        PlaneChoice::Base(BasePlane::Top),
        &[wall],
        five_degrees(),
        (false, false),
    );
    assert!(
        matches!(failed, Err(FeatureError::Parameter(ParameterError::NotSolid { .. }))),
        "{failed:?}"
    );
    let (mut part, round, [side, _]) = rounded();
    let neutral = PlaneChoice::On(reference(&part, &round));
    let failed = draft(&mut part, neutral, &[side], five_degrees(), (false, false));
    assert!(
        matches!(&failed, Err(FeatureError::Parameter(ParameterError::NotPlanarFace { face })) if *face == round),
        "{failed:?}"
    );
}

#[test]
fn a_suppressed_draft_leaves_the_block_and_its_names() {
    let mut part = block().part;
    let before = last(&part).clone();
    let faces = sides(&before, 0);
    let at = draft(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &faces,
        five_degrees(),
        (false, false),
    )
    .expect("the sides are drafted");
    part.suppress(at, true);
    part.regenerate(at).expect("a suppressed feature does nothing");
    let state = part.state_after(at).expect("computed");
    assert!((volume(state, 0) - 1000.0).abs() < 1e-6);
    assert_eq!(face_names(state, 0), face_names(&before, 0));
    assert!(matches!(
        part.features()[at].header().name().body(),
        NameBody::Numbered { kind: Token::Draft, .. }
    ));
}
