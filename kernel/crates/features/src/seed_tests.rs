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
pub(crate) fn along_x(spacing: f64, count: u32) -> PatternLayout {
    PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::X),
            flip: false,
            spacing,
            count,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    }
}

/// Inserts a pattern of `seed` with `layout` at the marker and regenerates it; returns its index.
pub(crate) fn pattern(part: &mut Part, layout: PatternLayout, seed: Seed) -> Result<usize, FeatureError> {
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
pub(crate) fn mirror(part: &mut Part, seed: Seed) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Mirror);
    let plane = PlaneChoice::Base(BasePlane::Right);
    let at = part.insert(Feature::Mirror(MirrorFeature::new(name, plane, seed, false)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The volume and the centroid of every body of the state, sorted by the centroid along x.
pub(crate) fn solids(state: &State) -> Vec<(f64, Vec3)> {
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
pub(crate) fn name_at(part: &Part, at: usize) -> Name {
    part.features()[at].name().clone()
}

/// The reference to the face of the state after `at` that `feature` created in the role `role`.
pub(crate) fn face_of(part: &Part, at: usize, feature: &Name, role: Token) -> Reference {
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
pub(crate) fn hole(part: &mut Part) -> usize {
    let body = body_reference(part, 1);
    let sketch = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &circle(3.0, 5.0, 1.0));
    let extent = ExtrudeExtent::OneSide(EndCondition::ThroughAll);
    extrude_into(part, sketch, &[0], extent, false, ToolOperation::Remove(vec![body])).expect("the hole cuts")
}

/// A cube of 4 standing on the Top plane at x 30 … 34, y 0 … 4, a body of its own; returns its index.
pub(crate) fn cube(part: &mut Part) -> usize {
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
        size: 0.5,
        controls: Vec::new(),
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
        size: 0.5,
        controls: Vec::new(),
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
            vary_sketch: false,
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
        let bodies = PatternFeature::new(name, along_y(20.0), Seed::bodies(vec![body]), Vec::new(), propagate);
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
pub(crate) fn along_y(spacing: f64) -> PatternLayout {
    PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::Y),
            flip: false,
            spacing,
            count: 2,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    }
}

#[test]
fn a_feature_lists_the_numbers_it_has_with_their_values() {
    let mut block = block();
    let boss = cube(&mut block.part);
    assert_eq!(
        block.part.features()[boss].parameters(),
        vec![(
            crate::FeatureParameter::Extent,
            pm_expression::NumberKind::Length,
            pm_expression::Number::Real(4.0)
        )]
    );
    assert!(block.part.features()[0].parameters().is_empty(), "a sketch has none");
}

#[test]
fn a_count_is_no_number_a_pattern_varies() {
    let mut block = block();
    let name = block.part.new_feature_name(Token::LinearPattern);
    let body = body_reference(&block.part, 1);
    let pattern = Feature::Pattern(PatternFeature::new(
        name.clone(),
        along_x(30.0, 3),
        Seed::bodies(vec![body]),
        Vec::new(),
        false,
    ));
    let state = block.part.state_after(1).expect("computed");
    let count = crate::FeatureParameter::Count(crate::OfTwo::First);
    assert!(
        pattern.parameters().iter().any(|(p, _, _)| *p == count),
        "the pattern has a count"
    );
    let numbers: Vec<_> = crate::seed_numbers(&[&pattern], state)
        .into_iter()
        .map(|n| n.number)
        .collect();
    assert_eq!(
        numbers,
        [
            crate::VariedNumber::Parameter(crate::FeatureParameter::Spacing(crate::OfTwo::First)),
            crate::VariedNumber::Parameter(crate::FeatureParameter::Increment(crate::OfTwo::First)),
        ],
        "the real numbers only"
    );
    let value = crate::seed::seed_value(&[&pattern], state, &name, &crate::VariedNumber::Parameter(count));
    assert!(
        matches!(value, Err(ParameterError::NoSuchParameter { .. })),
        "{value:?}"
    );
}

#[test]
fn a_varied_length_grows_from_instance_to_instance_and_a_modified_instance_has_its_own() {
    // The cube 4 × 4 × 4 copied twice 10 along X, its extrusion 2 longer per instance; the third 5 long instead.
    let run = |vary: crate::Vary| {
        let mut block = block();
        let boss = cube(&mut block.part);
        let seed = name_at(&block.part, boss);
        let name = block.part.new_feature_name(Token::LinearPattern);
        let feature = PatternFeature::new(
            name,
            along_x(10.0, 3),
            Seed::Features(vec![seed.clone()]),
            Vec::new(),
            false,
        )
        .with_vary(vary);
        let at = block.part.insert(Feature::Pattern(feature));
        block
            .part
            .regenerate(at)
            .map(|()| (block, at, seed))
            .map_err(|f| f.error)
    };
    let seed = {
        let mut block = block();
        let boss = cube(&mut block.part);
        name_at(&block.part, boss)
    };
    let grow = crate::Variation {
        feature: seed.clone(),
        number: crate::VariedNumber::Parameter(crate::FeatureParameter::Extent),
        increments: (2.0, 0.0),
    };
    let (block, at, _) = run(crate::Vary {
        variations: vec![grow.clone()],
        modified: Vec::new(),
    })
    .expect("patterns");
    let volumes: Vec<f64> = solids(block.part.state_after(at).expect("computed"))[1..]
        .iter()
        .map(|(v, _)| *v)
        .collect();
    let expected = [64.0, 96.0, 128.0];
    assert!(
        volumes.iter().zip(expected).all(|(v, e)| (v - e).abs() < 1e-6),
        "{volumes:?}"
    );
    let modified = crate::ModifiedInstance {
        index: (3, 1),
        values: vec![(
            seed.clone(),
            crate::VariedNumber::Parameter(crate::FeatureParameter::Extent),
            5.0,
        )],
        place: (None, None),
    };
    let (block, at, _) = run(crate::Vary {
        variations: vec![grow.clone()],
        modified: vec![modified],
    })
    .expect("patterns");
    let last = solids(block.part.state_after(at).expect("computed"))[3].0;
    assert!((last - 80.0).abs() < 1e-6, "{last}");
    // A parameter the extrusion has not, and a feature that is no seed.
    let second = crate::Variation {
        number: crate::VariedNumber::Parameter(crate::FeatureParameter::Second),
        ..grow.clone()
    };
    let error = run(crate::Vary {
        variations: vec![second],
        modified: Vec::new(),
    })
    .err();
    assert!(
        matches!(
            error,
            Some(FeatureError::Parameter(ParameterError::NoSuchParameter { .. }))
        ),
        "{error:?}"
    );
    let other = crate::Variation {
        feature: Name::numbered(None, Token::Extrude, 1),
        ..grow
    };
    let error = run(crate::Vary {
        variations: vec![other],
        modified: Vec::new(),
    })
    .err();
    assert!(
        matches!(
            error,
            Some(FeatureError::Parameter(ParameterError::VariedNotSeed { .. }))
        ),
        "{error:?}"
    );
}

#[test]
fn a_varied_dimension_solves_the_sketch_of_each_instance_again_before_it_moves() {
    // The cube 4 × 4 × 4 copied twice 10 along X, a side of its rectangle 1 longer per instance.
    let mut block = block();
    let boss = cube(&mut block.part);
    let seed = name_at(&block.part, boss);
    let state = block.part.state_after(boss).expect("computed");
    let feature = &block.part.features()[boss];
    let numbers = crate::seed_numbers(&[feature], state);
    assert_eq!(
        numbers[0].number,
        crate::VariedNumber::Parameter(crate::FeatureParameter::Extent)
    );
    let side = numbers
        .iter()
        .find(|n| matches!(n.number, crate::VariedNumber::Dimension(_)))
        .expect("a dimension of the rectangle")
        .clone();
    assert_eq!((side.value, side.kind), (4.0, pm_expression::NumberKind::Length));
    let name = block.part.new_feature_name(Token::LinearPattern);
    let vary = crate::Vary {
        variations: vec![crate::Variation {
            feature: side.feature.clone(),
            number: side.number.clone(),
            increments: (1.0, 0.0),
        }],
        modified: Vec::new(),
    };
    let feature =
        PatternFeature::new(name, along_x(10.0, 3), Seed::Features(vec![seed]), Vec::new(), false).with_vary(vary);
    let at = block.part.insert(Feature::Pattern(feature));
    block.part.regenerate(at).expect("patterns");
    let state = block.part.state_after(at).expect("computed");
    let volumes: Vec<f64> = solids(state)[1..].iter().map(|(v, _)| *v).collect();
    assert!(
        volumes
            .iter()
            .zip([64.0, 80.0, 96.0])
            .all(|(v, e)| (v - e).abs() < 1e-6),
        "{volumes:?}"
    );
    // The sketch of the seed stays as it was.
    let sketch = state.sketch(&side.feature).expect("the sketch");
    let width = sketch
        .sketch
        .constraints()
        .find_map(|(_, c)| {
            (crate::VariedNumber::Dimension(c.name.clone()) == side.number).then(|| c.constraint.value())
        })
        .flatten();
    assert_eq!(width, Some(4.0));
}

/// The cube of [`cube`] with the first dimension of its rectangle, its width from x 30 to 34.
fn cube_with_width(part: &mut Part) -> (usize, Name) {
    let boss = cube(part);
    let state = part.state_after(boss).expect("computed");
    let numbers = crate::seed_numbers(&[&part.features()[boss]], state);
    let width = numbers
        .into_iter()
        .find_map(|n| match n.number {
            crate::VariedNumber::Dimension(dimension) => Some(dimension),
            crate::VariedNumber::Parameter(_) => None,
        })
        .expect("a dimension of the rectangle");
    (boss, width)
}

/// A linear pattern along the dimension `dimension` with three instances 10 apart, varying the sketch if `vary`.
fn along_dimension(dimension: Name, vary: bool) -> PatternLayout {
    PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Dimension(dimension),
            flip: false,
            spacing: 10.0,
            count: 3,
            up_to: None,
            increment: 0.0,
            vary_sketch: vary,
        },
        second: None,
        seed_only: false,
    }
}

#[test]
fn a_dimension_gives_the_direction_it_measures_and_with_vary_sketch_grows_instead_of_moving() {
    let mut block = block();
    let (boss, width) = cube_with_width(&mut block.part);
    let seed = Seed::Features(vec![name_at(&block.part, boss)]);
    let at = pattern(&mut block.part, along_dimension(width.clone(), false), seed.clone()).expect("patterns");
    let cubes = solids(block.part.state_after(at).expect("computed"));
    let xs: Vec<f64> = cubes[1..].iter().map(|(_, c)| c.x).collect();
    assert!(
        xs.iter().zip([32.0, 42.0, 52.0]).all(|(x, e)| (x - e).abs() < 1e-6),
        "{xs:?}"
    );
    let sketch = width.owning_feature().expect("a dimension belongs to its sketch");
    assert!(block.part.features()[at].depends_on().contains(&sketch));
    // Vary sketch: the width grows by 10 per instance, the rectangle keeps its fixed corner.
    let mut block = self::block();
    let (boss, width) = cube_with_width(&mut block.part);
    let seed = Seed::Features(vec![name_at(&block.part, boss)]);
    let at = pattern(&mut block.part, along_dimension(width, true), seed).expect("patterns");
    let volumes: Vec<f64> = solids(block.part.state_after(at).expect("computed"))[1..]
        .iter()
        .map(|(v, _)| *v)
        .collect();
    let mut sorted = volumes.clone();
    sorted.sort_by(|a, b| a.partial_cmp(b).expect("finite"));
    assert!(
        sorted
            .iter()
            .zip([64.0, 224.0, 384.0])
            .all(|(v, e)| (v - e).abs() < 1e-6),
        "{volumes:?}"
    );
}

#[test]
fn vary_sketch_needs_a_dimension_as_its_direction() {
    let mut block = block();
    let boss = cube(&mut block.part);
    let layout = PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::X),
            flip: false,
            spacing: 10.0,
            count: 3,
            up_to: None,
            increment: 0.0,
            vary_sketch: true,
        },
        second: None,
        seed_only: false,
    };
    let seed = Seed::Features(vec![name_at(&block.part, boss)]);
    let error = pattern(&mut block.part, layout, seed);
    assert!(
        matches!(
            error,
            Err(FeatureError::Parameter(ParameterError::VarySketchWithoutDimension))
        ),
        "{error:?}"
    );
}
