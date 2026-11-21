//! Tests of features as the seed of a pattern and a mirror, on the block of the part tests (20 × 10 × 5 in the corner
//! of the axes): a sketch a seed feature uses moves with the copy, an object of an earlier seed feature is replaced by
//! its copy, a reflection takes a feature into the mirror image, the copies are named after the objects of the seed,
//! and what cannot be a seed fails.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};

use crate::Seed;
use crate::prelude::*;
use crate::tests::{block, body_reference, circle, extrude_into, rectangle, sketch_on};
use crate::{
    AppearanceTarget, AxisChoice, BaseAxis, BasePlane, CopyOf, EndCondition, ExtrudeExtent, Feature, FeatureError,
    FeatureWarning, FilletFeature, FilletSet, LinearDirection, Look, MirrorFeature, ParameterError, Part,
    PatternFeature, PatternLayout, PlaneChoice, State, ToolOperation,
};

/// A linear pattern along X with `count` instances `spacing` apart.
fn along_x(spacing: f64, count: u32) -> PatternLayout {
    PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::X),
            flip: false,
            spacing,
            count,
            up_to: None,
            increment: 0.0,
        },
        second: None,
        seed_only: false,
    }
}

/// Inserts a pattern of `seed` with `layout` at the marker and regenerates it; returns its index.
fn pattern(part: &mut Part, layout: PatternLayout, seed: Seed) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(layout.kind());
    let at = part.insert(Feature::Pattern(PatternFeature::new(
        name,
        layout,
        seed,
        Vec::new(),
        false,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// Inserts a mirror of `seed` in the Right plane (x = 0) at the marker and regenerates it; returns its index.
fn mirror(part: &mut Part, seed: Seed) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Mirror);
    let plane = PlaneChoice::Base(BasePlane::Right);
    let at = part.insert(Feature::Mirror(MirrorFeature::new(name, plane, seed, false, false)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The volume and the centroid of every body of the state, sorted by the centroid along x.
fn solids(state: &State) -> Vec<(f64, Vec3)> {
    let mut solids: Vec<(f64, Vec3)> = state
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
        .collect();
    solids.sort_by(|a, b| a.1.x.partial_cmp(&b.1.x).expect("finite"));
    solids
}

/// The name of the feature at `at`.
fn name_at(part: &Part, at: usize) -> Name {
    part.features()[at].name().clone()
}

/// The reference to the face of the state after `at` that `feature` created in the role `role`.
fn face_of(part: &Part, at: usize, feature: &Name, role: Token) -> Reference {
    let state = part.state_after(at).expect("computed");
    let face = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .find(|n| matches!(n.body(), NameBody::Created { creator, role: r, .. } if creator == feature && *r == role))
        .expect("a face of the feature in the role");
    Reference::new(state, face).expect("the face exists")
}

/// A cut of the circle of radius 1 about (3, 5) through the block from its bottom; returns its index.
fn hole(part: &mut Part) -> usize {
    let body = body_reference(part, 1);
    let sketch = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &circle(3.0, 5.0, 1.0));
    let extent = ExtrudeExtent::OneSide(EndCondition::ThroughAll);
    extrude_into(part, sketch, &[0], extent, false, ToolOperation::Remove(vec![body])).expect("the hole cuts")
}

/// A cube of 4 standing on the Top plane at x 30 … 34, y 0 … 4, a body of its own; returns its index.
fn cube(part: &mut Part) -> usize {
    let sketch = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &rectangle(30.0, 0.0, 4.0, 4.0));
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(4.0));
    extrude_into(part, sketch, &[0], extent, false, ToolOperation::NewBody).expect("the cube extrudes")
}

#[test]
fn a_pattern_of_a_cut_cuts_again_at_every_instance_and_names_the_walls_after_the_seed() {
    let mut block = block();
    let cut = hole(&mut block.part);
    let seed = name_at(&block.part, cut);
    let at = pattern(&mut block.part, along_x(5.0, 3), Seed::Features(vec![seed.clone()])).expect("patterns");
    let state = block.part.state_after(at).expect("computed");
    let solids = solids(state);
    assert_eq!(solids.len(), 1, "the cuts change the block, they make no body");
    let expected = 20.0 * 10.0 * 5.0 - 3.0 * PI * 5.0;
    assert!(
        (solids[0].0 - expected).abs() < 1e-3,
        "three holes: {} for {expected}",
        solids[0].0
    );
    // The wall of the second hole is the copy of the wall of the first.
    let wall = face_of(&block.part, cut, &seed, Token::Side).name().clone();
    let feature = name_at(&block.part, at);
    let copy = CopyOf {
        owner: feature.clone(),
        instance: Some(PatternFeature::instance_name(&feature, (2, 1))),
    };
    let names: Vec<Name> = state.world().faces().iter().map(|(_, f)| f.name().clone()).collect();
    assert!(
        names.contains(&copy.copied(&wall)),
        "the wall of (2, 1) is {:?}",
        copy.copied(&wall)
    );
    // The pattern stays behind the cut it copies.
    assert!(block.part.features()[at].depends_on().contains(&seed));
}

#[test]
fn a_fillet_of_a_seed_feature_rounds_the_copy_of_its_edges_in_every_instance() {
    let mut block = block();
    let boss = cube(&mut block.part);
    let boss_name = name_at(&block.part, boss);
    let top = face_of(&block.part, boss, &boss_name, Token::End);
    let name = block.part.new_feature_name(Token::Fillet);
    let set = FilletSet {
        targets: vec![top],
        radius: 0.5,
    };
    let fillet = block
        .part
        .insert(Feature::Fillet(FilletFeature::new(name, vec![set], true)));
    block.part.regenerate(fillet).expect("the top of the cube is rounded");
    let rounded = solids(block.part.state_after(fillet).expect("computed"))[1].0;
    assert!(rounded < 64.0, "the fillet takes material: {rounded}");
    let seeds = Seed::Features(vec![boss_name, name_at(&block.part, fillet)]);
    let at = pattern(&mut block.part, along_x(10.0, 3), seeds).expect("patterns");
    let solids = solids(block.part.state_after(at).expect("computed"));
    assert_eq!(solids.len(), 4, "the block and three cubes");
    for (k, (volume, centroid)) in solids[1..].iter().enumerate() {
        assert!(
            (volume - rounded).abs() < 1e-6,
            "cube {k} is rounded alike: {volume} for {rounded}"
        );
        let x = 32.0 + 10.0 * k as f64;
        assert!((centroid.x - x).abs() < 1e-6, "cube {k} at {x}: {centroid:?}");
    }
}

#[test]
fn a_mirror_of_an_extrusion_extrudes_its_image_to_the_same_side_of_the_sketch() {
    let mut block = block();
    let boss = cube(&mut block.part);
    let seed = Seed::Features(vec![name_at(&block.part, boss)]);
    let at = mirror(&mut block.part, seed).expect("mirrors");
    let solids = solids(block.part.state_after(at).expect("computed"));
    assert_eq!(solids.len(), 3);
    let (volume, centroid) = solids[0];
    assert!((volume - 64.0).abs() < 1e-6);
    assert!(
        centroid.dist(Vec3::new(-32.0, 2.0, 2.0)) < 1e-6,
        "the image stands on the Top plane as the cube does: {centroid:?}"
    );
}

#[test]
fn what_cannot_be_a_seed_fails() {
    // Each case on a block of its own: a failed pattern stays in its part.
    let failure = |seed: Seed| pattern(&mut block().part, along_x(30.0, 2), seed);
    let sketch = name_at(&block().part, 0);
    let error = failure(Seed::Features(vec![sketch.clone()]));
    assert!(
        matches!(error, Err(FeatureError::Parameter(ParameterError::NotPatternable { ref feature })) if *feature == sketch),
        "a sketch changes no body: {error:?}"
    );
    let later = Name::numbered(None, Token::Extrude, 9);
    let error = failure(Seed::Features(vec![later.clone()]));
    assert!(
        matches!(error, Err(FeatureError::Parameter(ParameterError::SeedNotBefore { ref feature })) if *feature == later),
        "{error:?}"
    );
    let error = failure(Seed::Features(Vec::new()));
    assert!(
        matches!(
            error,
            Err(FeatureError::Parameter(ParameterError::TooFewFeatures { count: 0 }))
        ),
        "{error:?}"
    );
}

#[test]
fn a_fillet_alone_has_nothing_that_moves() {
    let mut block = block();
    let extrude = name_at(&block.part, 1);
    let top = face_of(&block.part, 1, &extrude, Token::End);
    let name = block.part.new_feature_name(Token::Fillet);
    let set = FilletSet {
        targets: vec![top],
        radius: 0.5,
    };
    let fillet = block
        .part
        .insert(Feature::Fillet(FilletFeature::new(name.clone(), vec![set], true)));
    block.part.regenerate(fillet).expect("rounds");
    let error = pattern(&mut block.part, along_x(30.0, 2), Seed::Features(vec![name.clone()]));
    assert!(
        matches!(error, Err(FeatureError::Parameter(ParameterError::NotPatternable { ref feature })) if *feature == name),
        "{error:?}"
    );
}

#[test]
fn the_sketches_a_copy_moved_are_back_in_place_after_the_pattern() {
    let mut block = block();
    let cut = hole(&mut block.part);
    let sketch = name_at(&block.part, cut - 1);
    let before = *block
        .part
        .state_after(cut)
        .expect("computed")
        .sketch(&sketch)
        .expect("solved")
        .sketch
        .frame();
    let seed = Seed::Features(vec![name_at(&block.part, cut)]);
    let at = pattern(&mut block.part, along_x(5.0, 3), seed).expect("patterns");
    let after = *block
        .part
        .state_after(at)
        .expect("computed")
        .sketch(&sketch)
        .expect("solved")
        .sketch
        .frame();
    assert_eq!(after, before);
}

#[test]
fn an_instance_in_which_a_seed_feature_has_no_effect_is_not_made_and_the_pattern_warns() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    // A boss on the block near its end at x = 20: its copy 10 further stands beside the block and unites with nothing,
    // the one 5 further still overlaps the block.
    let sketch = sketch_on(
        &mut block.part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(15.0, 2.0, 2.0, 2.0),
    );
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(8.0));
    let boss = extrude_into(
        &mut block.part,
        sketch,
        &[0],
        extent,
        false,
        ToolOperation::Add(vec![body]),
    )
    .expect("the boss unites with the block");
    let before = solids(block.part.state_after(boss).expect("computed"))[0].0;
    let seed = name_at(&block.part, boss);
    let layout = PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::X),
            flip: true,
            spacing: 5.0,
            count: 2,
            up_to: None,
            increment: 0.0,
        },
        second: None,
        seed_only: false,
    };
    let near = pattern(&mut block.part, layout, Seed::Features(vec![seed.clone()])).expect("patterns");
    let state = block.part.state_after(near).expect("computed");
    assert!(state.warnings().is_empty());
    let grown = solids(state)[0].0;
    assert!(
        (grown - before - 2.0 * 2.0 * 3.0).abs() < 1e-6,
        "the copy at x 10 adds its 3 above the block"
    );
    let far = pattern(&mut block.part, along_x(10.0, 2), Seed::Features(vec![seed.clone()])).expect("patterns");
    let state = block.part.state_after(far).expect("computed");
    assert_eq!(
        state.warnings(),
        &[FeatureWarning::CopyWithoutEffect {
            index: Some((2, 1)),
            feature: seed,
        }]
    );
    assert_eq!(solids(state).len(), 1, "the copy beside the block is not made");
    assert!((solids(state)[0].0 - grown).abs() < 1e-9);
}

/// The materials the faces of every body of the state after `at` show, per body in the order of the bodies, sorted.
fn materials(part: &Part, at: usize) -> Vec<Vec<String>> {
    let state = part.state_after(at).expect("computed");
    let looks = part.appearance().resolve(state);
    state
        .bodies()
        .iter()
        .map(|&b| {
            let mut shown: Vec<String> = state
                .world()
                .body(b)
                .faces()
                .filter_map(|f| looks.iter().find(|(face, _)| *face == f.id()))
                .map(|(_, look)| look.material.clone())
                .collect();
            shown.sort();
            shown
        })
        .collect()
}

#[test]
fn copies_take_the_looks_of_their_originals_only_where_the_pattern_propagates_them() {
    // The lid of the block in chrome, the cube in the look of its extrusion; copies of the block as bodies and of the
    // cube as a feature.
    for propagate in [false, true] {
        let mut block = block();
        let lid = face_of(&block.part, 1, &name_at(&block.part, 1), Token::End);
        let boss = cube(&mut block.part);
        let cube_name = name_at(&block.part, boss);
        block
            .part
            .set_appearance(&AppearanceTarget::Faces(vec![lid]), Some(&Look::of("chrome")))
            .expect("valid");
        block
            .part
            .set_appearance(
                &AppearanceTarget::Features(vec![cube_name.clone()]),
                Some(&Look::of("abs")),
            )
            .expect("valid");
        let body = body_reference(&block.part, 1);
        let name = block.part.new_feature_name(Token::LinearPattern);
        let bodies = PatternFeature::new(name, along_y(20.0), Seed::Bodies(vec![body]), Vec::new(), propagate);
        let at = block.part.insert(Feature::Pattern(bodies));
        block.part.regenerate(at).expect("patterns the block");
        let name = block.part.new_feature_name(Token::LinearPattern);
        let features = PatternFeature::new(
            name,
            along_y(20.0),
            Seed::Features(vec![cube_name]),
            Vec::new(),
            propagate,
        );
        let at = block.part.insert(Feature::Pattern(features));
        block.part.regenerate(at).expect("patterns the cube");
        let shown = materials(&block.part, at);
        assert_eq!(shown.len(), 4, "the block, the cube and their copies");
        let lid_only = vec!["chrome".to_string()];
        let all_abs = vec!["abs".to_string(); 6];
        if propagate {
            assert!(
                shown.contains(&lid_only) && shown.iter().filter(|s| **s == lid_only).count() == 2,
                "{shown:?}"
            );
            assert_eq!(shown.iter().filter(|s| **s == all_abs).count(), 2, "{shown:?}");
        } else {
            assert_eq!(shown.iter().filter(|s| **s == lid_only).count(), 1, "{shown:?}");
            assert_eq!(shown.iter().filter(|s| **s == all_abs).count(), 1, "{shown:?}");
            assert_eq!(shown.iter().filter(|s| s.is_empty()).count(), 2, "{shown:?}");
        }
    }
}

/// A linear pattern along Y with two instances `spacing` apart.
fn along_y(spacing: f64) -> PatternLayout {
    PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::Y),
            flip: false,
            spacing,
            count: 2,
            up_to: None,
            increment: 0.0,
        },
        second: None,
        seed_only: false,
    }
}
