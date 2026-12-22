//! Tests of the transform feature on the block of the part tests: a body moved in place keeps its names and later
//! references find it, a copy is named after its original, every way of giving the motion against the motion it gives,
//! and the failures of the parameters.

use std::f64::consts::FRAC_PI_2;

use pm_analysis::prelude::*;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_topology::BodyId;

use crate::held_references::HoldsReferences;
use crate::prelude::*;
use crate::tests::{block, body_reference, face_reference, sketch_on};
use crate::{
    AxisChoice, BaseAxis, CopyOf, Feature, FeatureError, Motion, ParameterError, Part, PlaneChoice, PointChoice, State,
    TransformFeature,
};

/// Inserts a transform of `bodies` by `motion` at the marker and regenerates it; returns its index.
fn transform(part: &mut Part, bodies: Vec<Reference>, motion: Motion, copy: bool) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Transform);
    let at = part.insert(Feature::Transform(TransformFeature::new(name, bodies, motion, copy)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The volume and the centroid of `body` of `state`.
fn solid(state: &State, body: BodyId) -> (f64, Vec3) {
    let mass = state
        .world()
        .body(body)
        .mass_properties(LINEAR_RESOLUTION)
        .expect("converges");
    (mass.volume, mass.centroid)
}

/// Asserts the block's volume 1000 and the centroid `centroid` within the target of the mass properties.
fn assert_block_at(got: (f64, Vec3), centroid: Vec3) {
    assert!((got.0 - 1000.0).abs() < 1e-6, "the volume {}", got.0);
    assert!(got.1.dist(centroid) < 1e-6, "the centroid {:?} for {centroid:?}", got.1);
}

/// The centroid of the block 20 × 10 × 5 in the corner of the axes.
const CENTROID: Vec3 = Vec3::new(10.0, 5.0, 2.5);

/// The names of the faces of `body` of `state`, sorted.
fn face_names(state: &State, body: BodyId) -> Vec<Name> {
    let mut names: Vec<Name> = state.world().body(body).faces().map(|f| f.name().clone()).collect();
    names.sort();
    names
}

/// The parameter error of a failed transform.
fn parameter_error(result: Result<Vec3, FeatureError>) -> ParameterError {
    match result {
        Err(FeatureError::Parameter(error)) => error,
        other => panic!("a parameter error, got {other:?}"),
    }
}

/// The centroid of the one body of the block moved by `motion` in place.
fn moved_centroid(motion: Motion) -> Result<Vec3, FeatureError> {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let at = transform(&mut block.part, vec![body], motion, false)?;
    let state = block.part.state_after(at).expect("computed");
    Ok(solid(state, state.bodies()[0]).1)
}

#[test]
fn a_moved_body_keeps_its_id_and_every_name_and_lies_where_the_motion_puts_it() {
    let mut block = block();
    let before = block.part.state_after(1).expect("computed").clone();
    let body = body_reference(&block.part, 1);
    let at = transform(
        &mut block.part,
        vec![body],
        Motion::Translate(Vec3::new(0.0, 30.0, 0.0)),
        false,
    )
    .expect("moves");
    let state = block.part.state_after(at).expect("computed");
    assert_eq!(state.bodies(), before.bodies(), "the same body, in its place");
    let id = state.bodies()[0];
    assert_block_at(solid(state, id), CENTROID + Vec3::new(0.0, 30.0, 0.0));
    assert_eq!(state.world().body(id).name(), before.world().body(id).name());
    assert_eq!(face_names(state, id), face_names(&before, id));
    let names = |s: &State| {
        let mut edges: Vec<Name> = s
            .world()
            .body(id)
            .edges()
            .map(|e| e.name().expect("named").clone())
            .collect();
        edges.sort();
        edges
    };
    assert_eq!(names(state), names(&before));
}

#[test]
fn a_later_reference_to_a_face_of_a_moved_body_finds_it_where_it_went() {
    // A sketch on the top of the block after the block moved up by 7 lies at z = 12.
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let at = transform(
        &mut block.part,
        vec![body],
        Motion::Translate(Vec3::new(0.0, 0.0, 7.0)),
        false,
    )
    .expect("moves");
    let top = face_reference(&block.part, at, Token::End);
    let sketch = sketch_on(&mut block.part, PlaneChoice::On(top), &[]);
    let state = block.part.state_after(sketch).expect("computed");
    let frame = *state.sketches().last().expect("the sketch").sketch.frame();
    assert!((frame.origin().z - 12.0).abs() < 1e-9, "{frame:?}");
}

#[test]
fn a_copy_is_a_new_body_named_after_its_original_and_the_original_stays() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let at = transform(
        &mut block.part,
        vec![body],
        Motion::Translate(Vec3::new(30.0, 0.0, 0.0)),
        true,
    )
    .expect("copies");
    let state = block.part.state_after(at).expect("computed");
    let [original, copy] = state.bodies() else {
        panic!("two bodies, got {}", state.bodies().len());
    };
    assert_block_at(solid(state, *original), CENTROID);
    assert_block_at(solid(state, *copy), CENTROID + Vec3::new(30.0, 0.0, 0.0));
    let of = CopyOf {
        owner: Name::numbered(None, Token::Transform, 1),
        instance: None,
    };
    let world = state.world();
    assert_eq!(world.body(*copy).name(), &of.copied(world.body(*original).name()));
    let mut expected: Vec<Name> = face_names(state, *original).iter().map(|n| of.copied(n)).collect();
    expected.sort();
    assert_eq!(face_names(state, *copy), expected);
    for edge in world.body(*copy).edges() {
        let between: Vec<Name> = edge.faces().map(|f| f.name().clone()).collect();
        assert_eq!(edge.name().expect("named"), &Name::edge(between));
    }
}

#[test]
fn a_copy_in_place_lies_on_its_original_and_stays_a_body_of_its_own() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let at = transform(&mut block.part, vec![body], Motion::Translate(Vec3::ZERO), true).expect("copies");
    let state = block.part.state_after(at).expect("computed");
    assert_eq!(state.bodies().len(), 2);
    for &body in state.bodies() {
        assert_block_at(solid(state, body), CENTROID);
    }
}

#[test]
fn a_translation_along_a_direction_goes_the_distance_along_it_or_against_it() {
    // The normal of the top of the block is +Z.
    for (flip, z) in [(false, 7.0), (true, -7.0)] {
        let mut block = block();
        let body = body_reference(&block.part, 1);
        let top = face_reference(&block.part, 1, Token::End);
        let motion = Motion::Along {
            direction: AxisChoice::On(top),
            distance: 7.0,
            flip,
        };
        let at = transform(&mut block.part, vec![body], motion, false).expect("moves");
        let state = block.part.state_after(at).expect("computed");
        assert_block_at(solid(state, state.bodies()[0]), CENTROID + Vec3::new(0.0, 0.0, z));
    }
    let along_y = Motion::Along {
        direction: AxisChoice::Base(BaseAxis::Y),
        distance: 3.0,
        flip: false,
    };
    assert!(moved_centroid(along_y).expect("moves").dist(CENTROID + Vec3::Y * 3.0) < 1e-6);
}

#[test]
fn a_translation_between_two_points_goes_from_the_first_to_the_second() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let state = block.part.state_after(1).expect("computed");
    // The corner of the block at (20, 10, 5), the vertex with the largest coordinates.
    let corner = state
        .world()
        .vertices()
        .iter()
        .find(|(_, v)| v.point().dist(Vec3::new(20.0, 10.0, 5.0)) < 1e-9)
        .map(|(_, v)| v.name().expect("named").clone())
        .expect("the corner");
    let corner = Reference::new(state, corner).expect("the vertex exists");
    let motion = Motion::Between {
        from: PointChoice::On(corner),
        to: PointChoice::Origin,
    };
    let at = transform(&mut block.part, vec![body], motion, false).expect("moves");
    let state = block.part.state_after(at).expect("computed");
    assert_block_at(solid(state, state.bodies()[0]), CENTROID - Vec3::new(20.0, 10.0, 5.0));
}

#[test]
fn a_rotation_turns_right_handed_about_its_axis_or_the_other_way_with_flip() {
    // A quarter turn about Z takes (10, 5) to (−5, 10); the other way to (5, −10).
    for (flip, x, y) in [(false, -5.0, 10.0), (true, 5.0, -10.0)] {
        let motion = Motion::Rotate {
            axis: AxisChoice::Base(BaseAxis::Z),
            angle: FRAC_PI_2,
            flip,
        };
        let centroid = moved_centroid(motion).expect("turns");
        assert!(centroid.dist(Vec3::new(x, y, 2.5)) < 1e-6, "{centroid:?}");
    }
    // A negative angle turns the other way as flip does.
    let negative = Motion::Rotate {
        axis: AxisChoice::Base(BaseAxis::Z),
        angle: -FRAC_PI_2,
        flip: false,
    };
    assert!(
        moved_centroid(negative)
            .expect("turns")
            .dist(Vec3::new(5.0, -10.0, 2.5))
            < 1e-6
    );
}

#[test]
fn a_rotation_about_an_object_without_a_line_fails() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let top = face_reference(&block.part, 1, Token::End);
    let motion = Motion::Rotate {
        axis: AxisChoice::On(top.clone()),
        angle: FRAC_PI_2,
        flip: false,
    };
    let result = transform(&mut block.part, vec![body], motion, false).map(|_| Vec3::ZERO);
    assert_eq!(
        parameter_error(result),
        ParameterError::NoAxisLine {
            object: top.name().clone()
        }
    );
}

#[test]
fn numbers_that_determine_no_motion_and_a_missing_body_fail() {
    let along = |distance| Motion::Along {
        direction: AxisChoice::Base(BaseAxis::X),
        distance,
        flip: false,
    };
    let undetermined = ParameterError::MotionUndetermined;
    let cases = [
        (along(-1.0), ParameterError::DistanceNegative { distance: -1.0 }),
        (along(f64::NAN), undetermined.clone()),
        (
            Motion::Translate(Vec3::new(0.0, f64::INFINITY, 0.0)),
            undetermined.clone(),
        ),
        (
            Motion::Rotate {
                axis: AxisChoice::Base(BaseAxis::Z),
                angle: f64::NAN,
                flip: false,
            },
            undetermined,
        ),
    ];
    for (motion, expected) in cases {
        assert_eq!(parameter_error(moved_centroid(motion)), expected);
    }
    let mut block = block();
    let result = transform(&mut block.part, Vec::new(), Motion::Translate(Vec3::X), false).map(|_| Vec3::ZERO);
    assert_eq!(parameter_error(result), ParameterError::TooFewBodies { count: 0 });
}

#[test]
fn the_references_are_the_bodies_then_those_of_the_motion_and_a_reflection_turns_a_rotation_back() {
    let block = block();
    let body = body_reference(&block.part, 1);
    let top = face_reference(&block.part, 1, Token::End);
    let rotate = Motion::Rotate {
        axis: AxisChoice::On(top.clone()),
        angle: 1.0,
        flip: false,
    };
    let name = Name::numbered(None, Token::Transform, 1);
    let mut feature = Feature::Transform(TransformFeature::new(name, vec![body.clone()], rotate, false));
    assert_eq!(feature.references(), vec![&body, &top]);
    feature.set_reference(1, body.clone());
    assert_eq!(feature.references(), vec![&body, &body]);
    feature.reflect(block.part.state_after(0).expect("the block regenerates"));
    let Feature::Transform(reflected) = &feature else {
        panic!("a transform");
    };
    assert!(matches!(reflected.motion(), Motion::Rotate { flip: true, .. }));
    let between = Motion::Between {
        from: PointChoice::Origin,
        to: PointChoice::On(top.clone()),
    };
    assert_eq!(between.references(), vec![&top]);
    assert!(Motion::Translate(Vec3::X).references().is_empty());
    let scale = Motion::Scale {
        centre: PointChoice::On(top.clone()),
        factor: 2.0,
    };
    assert_eq!(scale.references(), vec![&top]);
}

/// The volumes of the bodies of the block after a transform of it by `motion`, copied or not.
fn volumes_after(motion: Motion, copy: bool) -> Result<Vec<f64>, FeatureError> {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let at = transform(&mut block.part, vec![body], motion, copy)?;
    let state = block.part.state_after(at).expect("computed");
    Ok(state.bodies().iter().map(|&b| solid(state, b).0).collect())
}

#[test]
fn a_scaling_about_a_point_scales_every_length_and_keeps_the_point() {
    let half = Motion::Scale {
        centre: PointChoice::Origin,
        factor: 0.5,
    };
    let centroid = moved_centroid(half.clone()).expect("a block of planes and lines scales");
    assert!(centroid.dist(CENTROID * 0.5) < 1e-6, "{centroid:?}");
    let volumes = volumes_after(half, false).expect("scales");
    assert!(
        (volumes[0] - 125.0).abs() < 1e-6,
        "an eighth of the volume, {volumes:?}"
    );
    // As a copy the original stays beside its image.
    let twice = Motion::Scale {
        centre: PointChoice::Origin,
        factor: 2.0,
    };
    let volumes = volumes_after(twice, true).expect("scales");
    assert!(
        (volumes[0] - 1000.0).abs() < 1e-6 && (volumes[1] - 8000.0).abs() < 1e-6,
        "{volumes:?}"
    );
    // The factor 1 moves nothing: the special case of the rigid motion that is the identity.
    let unit = Motion::Scale {
        centre: PointChoice::Origin,
        factor: 1.0,
    };
    assert_block_at((1000.0, moved_centroid(unit).expect("moves")), CENTROID);
}

#[test]
fn a_factor_not_above_zero_fails() {
    for factor in [0.0, -2.0, f64::NAN, f64::INFINITY] {
        let error = parameter_error(moved_centroid(Motion::Scale {
            centre: PointChoice::Origin,
            factor,
        }));
        assert!(matches!(error, ParameterError::ScaleNotPositive { .. }), "{error:?}");
    }
}
