//! Tests of the linear and the circular pattern on the block of the part tests (20 × 10 × 5 in the corner of the
//! axes): where the instances lie in every layout, the directions and axes every kind of object gives, the names of
//! the copies and their stability when a count changes, skipping, and the failures of the parameters.

use std::f64::consts::TAU;

use pm_analysis::prelude::*;
use pm_geometry::{Curve, Surface};
use std::sync::Arc;

use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_topology::BodyKind;

use crate::Seed;
use crate::prelude::*;
use crate::surface_tests::polyline;
use crate::tests::{Collect, block, body_reference, circle, extrude_into, face_reference, rectangle, sketch_on};
use crate::tool_tests::{reference, region, sketch_on as sketch_in};
use crate::{
    AngularSpacing, AxisChoice, BaseAxis, BasePlane, CircularDirection, CircularSecond, EndCondition, ExtrudeExtent,
    ExtrudeFeature, Feature, FeatureError, LinearDirection, ParameterError, Part, PatternFeature, PatternLayout,
    PlaneChoice, ProfileResult, State, ToolOperation,
};

/// The error of the parameters a failed pattern reports.
fn parameter_error(result: Result<usize, FeatureError>) -> ParameterError {
    match result {
        Err(FeatureError::Parameter(error)) => error,
        other => panic!("a failure of the parameters, got {other:?}"),
    }
}

/// Inserts a pattern of `bodies` with `layout` and `skip` at the marker and regenerates it; returns its index.
fn pattern(
    part: &mut Part,
    layout: PatternLayout,
    bodies: Vec<Reference>,
    skip: Vec<(u32, u32)>,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(layout.kind());
    let at = part.insert(Feature::Pattern(PatternFeature::new(
        name,
        layout,
        Seed::bodies(bodies),
        skip,
        false,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// A direction of a linear pattern along `direction`, not reversed.
fn along(direction: AxisChoice, spacing: f64, count: u32) -> LinearDirection {
    LinearDirection {
        direction,
        flip: false,
        spacing,
        count,
        up_to: None,
        increment: 0.0,
        vary_sketch: false,
    }
}

/// A linear pattern along one direction.
fn linear(first: LinearDirection) -> PatternLayout {
    PatternLayout::Linear {
        first,
        second: None,
        seed_only: false,
    }
}

/// A circular pattern about `axis` with one arm.
fn circular(axis: AxisChoice, spacing: AngularSpacing, count: u32) -> PatternLayout {
    PatternLayout::Circular {
        axis,
        flip: false,
        first: CircularDirection {
            spacing,
            count,
            increment: 0.0,
        },
        second: None,
    }
}

/// The volume and the centroid of every body of the state, sorted by the centroid.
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
    solids.sort_by(|a, b| {
        (a.1.x, a.1.y, a.1.z)
            .partial_cmp(&(b.1.x, b.1.y, b.1.z))
            .expect("finite")
    });
    solids
}

/// Asserts the centroids of the bodies of the state, each of the volume of the block, in the order of `centroids`
/// sorted as [`solids`] sorts.
fn assert_blocks_at(state: &State, centroids: &[Vec3]) {
    let mut expected = centroids.to_vec();
    expected.sort_by(|a, b| (a.x, a.y, a.z).partial_cmp(&(b.x, b.y, b.z)).expect("finite"));
    let solids = solids(state);
    assert_eq!(solids.len(), expected.len(), "{solids:?}");
    for ((volume, centroid), want) in solids.iter().zip(&expected) {
        assert!((volume - 1000.0).abs() < 1e-6 * 1000.0, "the volume {volume}");
        assert!(centroid.dist(*want) < 1e-6, "the centroid {centroid:?} for {want:?}");
    }
}

/// The centroid of the block, (10, 5, 2.5), moved by `offset`.
fn block_at(offset: Vec3) -> Vec3 {
    Vec3::new(10.0, 5.0, 2.5) + offset
}

/// The reference to the first straight edge of the state after `at`, by name, that runs along `direction` either way.
fn straight_edge(part: &Part, at: usize, direction: Vec3) -> Reference {
    let state = part.state_after(at).expect("computed");
    let mut edges: Vec<Name> = state
        .world()
        .edges()
        .iter()
        .filter(|(_, e)| matches!(e.curve(), Curve::Line(l) if l.direction().cross(direction).length() < 1e-12))
        .map(|(_, e)| e.name().expect("named").clone())
        .collect();
    edges.sort();
    Reference::new(state, edges[0].clone()).expect("the edge exists")
}

/// The reference to the first face of the state after `at`, by name, on a cylinder.
fn cylinder_face(part: &Part, at: usize) -> Reference {
    let state = part.state_after(at).expect("computed");
    let mut faces: Vec<Name> = state
        .world()
        .faces()
        .iter()
        .filter(|(_, f)| matches!(f.surface(), Surface::Cylinder(_)))
        .map(|(_, f)| f.name().clone())
        .collect();
    faces.sort();
    Reference::new(state, faces[0].clone()).expect("the face exists")
}

#[test]
fn a_linear_pattern_copies_the_block_along_a_base_axis_and_names_the_copies_by_instance() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let layout = linear(along(AxisChoice::Base(BaseAxis::X), 30.0, 3));
    let at = pattern(&mut block.part, layout, vec![body.clone()], Vec::new()).expect("patterns");
    let state = block.part.state_after(at).expect("computed");
    assert_blocks_at(state, &[0.0, 30.0, 60.0].map(|x| block_at(Vec3::new(x, 0.0, 0.0))));
    let feature = Name::numbered(None, Token::LinearPattern, 1);
    let world = state.world();
    let original = world.body(state.bodies()[0]);
    assert_eq!(original.name(), body.name(), "the seed is the original");
    for (k, i) in [2, 3].into_iter().enumerate() {
        let instance = PatternFeature::instance_name(&feature, (i, 1));
        let copy = world.body(state.bodies()[k + 1]);
        assert_eq!(
            copy.name(),
            &Name::created(
                feature.clone(),
                Token::Copy,
                vec![original.name().clone(), instance.clone()]
            )
        );
        let mut expected: Vec<Name> = original
            .faces()
            .map(|f| Name::created(feature.clone(), Token::Copy, vec![f.name().clone(), instance.clone()]))
            .collect();
        expected.sort();
        let mut faces: Vec<Name> = copy.faces().map(|f| f.name().clone()).collect();
        faces.sort();
        assert_eq!(faces, expected);
        for edge in copy.edges() {
            let between: Vec<Name> = edge.faces().map(|f| f.name().clone()).collect();
            assert_eq!(edge.name().expect("named"), &Name::edge(between));
        }
    }
}

#[test]
fn two_linear_directions_make_a_grid_or_with_seed_only_a_cross() {
    let grid = |seed_only: bool| {
        let mut block = block();
        let body = body_reference(&block.part, 1);
        let layout = PatternLayout::Linear {
            first: along(AxisChoice::Base(BaseAxis::X), 30.0, 3),
            second: Some(along(AxisChoice::Base(BaseAxis::Y), 20.0, 2)),
            seed_only,
        };
        let at = pattern(&mut block.part, layout, vec![body], Vec::new()).expect("patterns");
        solids(block.part.state_after(at).expect("computed"))
    };
    let offsets =
        |pairs: &[(f64, f64)]| -> Vec<Vec3> { pairs.iter().map(|&(x, y)| block_at(Vec3::new(x, y, 0.0))).collect() };
    let all = offsets(&[
        (0.0, 0.0),
        (30.0, 0.0),
        (60.0, 0.0),
        (0.0, 20.0),
        (30.0, 20.0),
        (60.0, 20.0),
    ]);
    let cross = offsets(&[(0.0, 0.0), (30.0, 0.0), (60.0, 0.0), (0.0, 20.0)]);
    for (got, want) in [(grid(false), all), (grid(true), cross)] {
        let got: Vec<Vec3> = got.into_iter().map(|(_, c)| c).collect();
        let mut want = want;
        want.sort_by(|a, b| (a.x, a.y, a.z).partial_cmp(&(b.x, b.y, b.z)).expect("finite"));
        assert_eq!(got.len(), want.len());
        assert!(got.iter().zip(&want).all(|(a, b)| a.dist(*b) < 1e-6), "{got:?}");
    }
}

#[test]
fn a_planar_face_gives_its_normal_out_of_the_material() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let top = face_reference(&block.part, 1, Token::End);
    let at = pattern(
        &mut block.part,
        linear(along(AxisChoice::On(top), 8.0, 2)),
        vec![body],
        Vec::new(),
    )
    .expect("patterns");
    assert_blocks_at(
        block.part.state_after(at).expect("computed"),
        &[block_at(Vec3::ZERO), block_at(Vec3::new(0.0, 0.0, 8.0))],
    );
}

#[test]
fn flipping_an_edge_moves_the_copy_to_the_other_side() {
    let place = |flip: bool| {
        let mut block = block();
        let body = body_reference(&block.part, 1);
        let edge = straight_edge(&block.part, 1, Vec3::Y);
        let mut direction = along(AxisChoice::On(edge), 12.0, 2);
        direction.flip = flip;
        let at = pattern(&mut block.part, linear(direction), vec![body], Vec::new()).expect("patterns");
        let state = block.part.state_after(at).expect("computed");
        let world = state.world();
        world
            .body(state.bodies()[1])
            .mass_properties(LINEAR_RESOLUTION)
            .expect("converges")
            .centroid
    };
    let (ahead, back) = (place(false), place(true));
    assert!((ahead - block_at(Vec3::ZERO)).dist(block_at(Vec3::ZERO) - back) < 1e-6);
    assert!((ahead.y - back.y).abs() > 23.0, "{ahead:?} {back:?}");
}

#[test]
fn a_circular_pattern_with_equal_spacing_over_a_full_turn_divides_it_by_the_count() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let layout = circular(AxisChoice::Base(BaseAxis::Z), AngularSpacing::Equal(TAU), 4);
    let at = pattern(&mut block.part, layout, vec![body], Vec::new()).expect("patterns");
    // The centroid (10, 5) turned by quarter turns about Z, right-handed.
    assert_blocks_at(
        block.part.state_after(at).expect("computed"),
        &[
            Vec3::new(10.0, 5.0, 2.5),
            Vec3::new(-5.0, 10.0, 2.5),
            Vec3::new(-10.0, -5.0, 2.5),
            Vec3::new(5.0, -10.0, 2.5),
        ],
    );
}

#[test]
fn equal_spacing_over_a_full_turn_is_instance_spacing_by_the_count_divided() {
    // The special case of the closed arc against the general rule of an angle between neighbours.
    let centroids = |spacing: AngularSpacing| {
        let mut block = block();
        let body = body_reference(&block.part, 1);
        let layout = circular(AxisChoice::Base(BaseAxis::Z), spacing, 5);
        let at = pattern(&mut block.part, layout, vec![body], Vec::new()).expect("patterns");
        solids(block.part.state_after(at).expect("computed"))
    };
    let (equal, instance) = (
        centroids(AngularSpacing::Equal(TAU)),
        centroids(AngularSpacing::Instance(TAU / 5.0)),
    );
    assert_eq!(equal.len(), 5);
    assert!(equal.iter().zip(&instance).all(|(a, b)| a.1.dist(b.1) < 1e-9));
    // An open arc puts the last instance at its end.
    let half = centroids(AngularSpacing::Equal(TAU / 2.0));
    let quarter = centroids(AngularSpacing::Instance(TAU / 8.0));
    assert!(half.iter().zip(&quarter).all(|(a, b)| a.1.dist(b.1) < 1e-9));
}

#[test]
fn a_symmetric_second_arm_turns_the_other_way() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let layout = PatternLayout::Circular {
        axis: AxisChoice::Base(BaseAxis::Z),
        flip: false,
        first: CircularDirection {
            spacing: AngularSpacing::Instance(TAU / 4.0),
            count: 2,
            increment: 0.0,
        },
        second: Some(CircularSecond::Symmetric),
    };
    let at = pattern(&mut block.part, layout, vec![body], Vec::new()).expect("patterns");
    assert_blocks_at(
        block.part.state_after(at).expect("computed"),
        &[
            Vec3::new(10.0, 5.0, 2.5),
            Vec3::new(-5.0, 10.0, 2.5),
            Vec3::new(5.0, -10.0, 2.5),
        ],
    );
}

#[test]
fn a_cylindrical_face_and_a_circular_edge_give_their_axis() {
    // A cylinder of radius 3 about (40, 5); half a turn about its axis moves the block to x from 60 to 80.
    for use_edge in [false, true] {
        let mut block = block();
        let body = body_reference(&block.part, 1);
        let sketch = sketch_on(
            &mut block.part,
            PlaneChoice::Base(BasePlane::Top),
            &circle(40.0, 5.0, 3.0),
        );
        let post = extrude_into(
            &mut block.part,
            sketch,
            &[0],
            ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
            false,
            ToolOperation::NewBody,
        )
        .expect("extrudes");
        let axis = if use_edge {
            let state = block.part.state_after(post).expect("computed");
            let mut circles: Vec<Name> = state
                .world()
                .edges()
                .iter()
                .filter(|(_, e)| matches!(e.curve(), Curve::Circle(_)))
                .map(|(_, e)| e.name().expect("named").clone())
                .collect();
            circles.sort();
            Reference::new(state, circles[0].clone()).expect("the edge exists")
        } else {
            cylinder_face(&block.part, post)
        };
        let layout = circular(AxisChoice::On(axis), AngularSpacing::Instance(TAU / 2.0), 2);
        let at = pattern(&mut block.part, layout, vec![body], Vec::new()).expect("patterns");
        let state = block.part.state_after(at).expect("computed");
        let centroids: Vec<Vec3> = solids(state).into_iter().map(|(_, c)| c).collect();
        assert_eq!(centroids.len(), 3, "the block, the post and the copy");
        assert!(
            centroids.iter().any(|c| c.dist(Vec3::new(70.0, 5.0, 2.5)) < 1e-6),
            "{centroids:?}"
        );
    }
}

#[test]
fn a_skipped_instance_is_not_made_and_its_neighbours_keep_their_names() {
    let names_of = |count: u32, skip: Vec<(u32, u32)>| {
        let mut block = block();
        let body = body_reference(&block.part, 1);
        let layout = linear(along(AxisChoice::Base(BaseAxis::X), 30.0, count));
        let at = pattern(&mut block.part, layout, vec![body], skip).expect("patterns");
        let state = block.part.state_after(at).expect("computed");
        let mut names: Vec<Name> = state
            .bodies()
            .iter()
            .map(|&b| state.world().body(b).name().clone())
            .collect();
        names.sort();
        names
    };
    let three = names_of(3, Vec::new());
    let five = names_of(5, Vec::new());
    assert_eq!(five.len(), 5);
    assert!(
        three.iter().all(|n| five.contains(n)),
        "a larger count keeps the names of the instances"
    );
    let skipped = names_of(4, vec![(2, 1), (9, 1)]);
    let feature = Name::numbered(None, Token::LinearPattern, 1);
    let seed = body_reference(&block().part, 1).name().clone();
    let copy = |i: u32| {
        let instance = PatternFeature::instance_name(&feature, (i, 1));
        Name::created(feature.clone(), Token::Copy, vec![seed.clone(), instance])
    };
    let mut expected = vec![seed.clone(), copy(3), copy(4)];
    expected.sort();
    assert_eq!(
        skipped, expected,
        "(2, 1) is skipped, (9, 1) is no instance and is ignored"
    );
}

#[test]
fn a_reference_to_a_face_of_an_instance_survives_a_larger_count() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let layout = linear(along(AxisChoice::Base(BaseAxis::X), 30.0, 2));
    let at = pattern(&mut block.part, layout, vec![body.clone()], Vec::new()).expect("patterns");
    let state = block.part.state_after(at).expect("computed");
    let copy = state.world().body(state.bodies()[1]);
    let face = copy.faces().map(|f| f.name().clone()).min().expect("a face");
    let reference = Reference::new(state, face.clone()).expect("the face exists");
    let name = block.part.features()[at].name().clone();
    let bigger = PatternFeature::new(
        name,
        linear(along(AxisChoice::Base(BaseAxis::X), 30.0, 4)),
        Seed::bodies(vec![body]),
        Vec::new(),
        false,
    );
    block.part.replace(at, Feature::Pattern(bigger));
    block.part.regenerate(at).expect("patterns");
    let state = block.part.state_after(at).expect("computed");
    assert!(state.locate(reference.name()).is_some(), "{}", face.to_text());
}

#[test]
fn a_sheet_is_patterned_like_a_solid() {
    let mut part = Part::new(Arc::new(Collect::default()));
    sketch_in(&mut part, BasePlane::Top, &rectangle(0.0, 0.0, 20.0, 10.0));
    let profile = region(&part, 0);
    let name = part.new_feature_name(Token::Extrude);
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    let at = part.insert(Feature::Extrude(ExtrudeFeature::new(
        name,
        vec![profile],
        extent,
        false,
        ProfileResult::Surface,
    )));
    part.regenerate(at).expect("a surface");
    let body = body_reference(&part, at);
    let at = pattern(
        &mut part,
        linear(along(AxisChoice::Base(BaseAxis::Z), 10.0, 2)),
        vec![body],
        Vec::new(),
    )
    .expect("patterns");
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    assert_eq!(state.bodies().len(), 2);
    for &body in state.bodies() {
        assert_eq!(world.body(body).kind(), BodyKind::Sheet);
        assert!((world.body(body).area(1e-9).expect("converges") - 60.0 * 5.0).abs() < 1e-8);
    }
}

#[test]
fn coinciding_instances_are_united_into_the_one_of_the_smaller_index() {
    // A fifth quarter turn lies on the seed; two arms of three quarter turns meet half a turn away.
    let bodies_after = |layout: PatternLayout| {
        let mut block = block();
        let body = body_reference(&block.part, 1);
        let at = pattern(&mut block.part, layout, vec![body], Vec::new()).expect("patterns");
        block.part.state_after(at).expect("computed").bodies().len()
    };
    let quarter = AngularSpacing::Instance(TAU / 4.0);
    assert_eq!(bodies_after(circular(AxisChoice::Base(BaseAxis::Z), quarter, 5)), 4);
    let arms = PatternLayout::Circular {
        axis: AxisChoice::Base(BaseAxis::Z),
        flip: false,
        first: CircularDirection {
            spacing: quarter,
            count: 3,
            increment: 0.0,
        },
        second: Some(CircularSecond::Symmetric),
    };
    assert_eq!(bodies_after(arms), 4, "(1, 3) is (3, 1)");
    // The same as the four quarter turns without the fifth.
    assert_eq!(bodies_after(circular(AxisChoice::Base(BaseAxis::Z), quarter, 4)), 4);
}

#[test]
fn wrong_numbers_and_objects_fail() {
    let fails = |layout: PatternLayout, skip: Vec<(u32, u32)>, with_body: bool| {
        let mut block = block();
        let bodies = if with_body {
            vec![body_reference(&block.part, 1)]
        } else {
            Vec::new()
        };
        parameter_error(pattern(&mut block.part, layout, bodies, skip))
    };
    let x = || AxisChoice::Base(BaseAxis::X);
    assert_eq!(
        fails(linear(along(x(), 10.0, 0)), Vec::new(), true),
        ParameterError::InstanceCountZero
    );
    assert_eq!(
        fails(linear(along(x(), 0.0, 2)), Vec::new(), true),
        ParameterError::LengthNotPositive { length: 0.0 }
    );
    assert_eq!(
        fails(linear(along(x(), 10.0, 2)), vec![(1, 1)], true),
        ParameterError::SkipSeed
    );
    assert_eq!(
        fails(linear(along(x(), 10.0, 2)), Vec::new(), false),
        ParameterError::TooFewBodies { count: 0 }
    );
    let parallel = PatternLayout::Linear {
        first: along(x(), 30.0, 2),
        second: Some(LinearDirection {
            flip: true,
            ..along(x(), 10.0, 2)
        }),
        seed_only: false,
    };
    assert_eq!(fails(parallel, Vec::new(), true), ParameterError::DirectionsParallel);
    assert_eq!(
        fails(circular(x(), AngularSpacing::Equal(7.0), 3), Vec::new(), true),
        ParameterError::AngleAboveFullTurn { angle: 7.0 }
    );
    // More instances than a pattern may have: along one direction, by both together, or of both arms.
    let too_many = |count: u64| ParameterError::TooManyInstances {
        count,
        limit: crate::MAX_INSTANCES,
    };
    assert_eq!(
        fails(linear(along(x(), 10.0, 1_000_000_000)), Vec::new(), true),
        too_many(1_000_000_000)
    );
    let y = || AxisChoice::Base(BaseAxis::Y);
    let grid = |rows: u32, columns: u32, seed_only: bool| PatternLayout::Linear {
        first: along(x(), 100.0, rows),
        second: Some(along(y(), 100.0, columns)),
        seed_only,
    };
    assert_eq!(fails(grid(101, 100, false), Vec::new(), true), too_many(10_100));
    assert_eq!(
        fails(grid(u32::MAX, u32::MAX, false), Vec::new(), true),
        too_many(u64::from(u32::MAX).pow(2))
    );
    assert_eq!(fails(grid(9_000, 1_002, true), Vec::new(), true), too_many(10_001));
    assert_eq!(
        fails(circular(x(), AngularSpacing::Equal(TAU), 10_001), Vec::new(), true),
        too_many(10_001)
    );
    let arms = PatternLayout::Circular {
        axis: x(),
        flip: false,
        first: CircularDirection {
            spacing: AngularSpacing::Instance(1e-4),
            count: 5_001,
            increment: 0.0,
        },
        second: Some(CircularSecond::Symmetric),
    };
    assert_eq!(fails(arms, Vec::new(), true), too_many(10_001));
    // A planar face gives a normal, no line for an axis.
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let top = face_reference(&block.part, 1, Token::End);
    let layout = circular(AxisChoice::On(top.clone()), AngularSpacing::Equal(TAU), 3);
    assert_eq!(
        parameter_error(pattern(&mut block.part, layout, vec![body], Vec::new())),
        ParameterError::NoAxisLine {
            object: top.name().clone()
        }
    );
}

#[test]
fn a_count_of_one_copies_nothing() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let layout = linear(along(AxisChoice::Base(BaseAxis::X), 30.0, 1));
    let at = pattern(&mut block.part, layout, vec![body], Vec::new()).expect("patterns");
    assert_blocks_at(block.part.state_after(at).expect("computed"), &[block_at(Vec3::ZERO)]);
}

#[test]
fn a_line_of_a_sketch_gives_its_direction() {
    // The line from (0, 0) to (3, 4) in Top: the copy at 10 along it lies (6, 8) away.
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let names = sketch_in(&mut block.part, BasePlane::Top, &polyline(&[(0.0, 0.0), (3.0, 4.0)]));
    let line = reference(&block.part, &names[2][0]);
    let at = pattern(
        &mut block.part,
        linear(along(AxisChoice::On(line), 10.0, 2)),
        vec![body],
        Vec::new(),
    )
    .expect("patterns");
    assert_blocks_at(
        block.part.state_after(at).expect("computed"),
        &[block_at(Vec3::ZERO), block_at(Vec3::new(6.0, 8.0, 0.0))],
    );
}

#[test]
fn the_markers_lie_at_the_centre_of_every_instance_but_the_seed_skipped_or_united_ones_included() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let layout = PatternLayout::Linear {
        first: along(AxisChoice::Base(BaseAxis::X), 30.0, 2),
        second: Some(along(AxisChoice::Base(BaseAxis::Y), 20.0, 2)),
        seed_only: false,
    };
    let at = pattern(&mut block.part, layout, vec![body.clone()], vec![(2, 1)]).expect("patterns");
    let input = block.part.state_before(at).expect("computed");
    let markers = block.part.features()[at]
        .pattern_markers(input, block.part.features())
        .expect("resolves")
        .expect("a pattern");
    let indices: Vec<(u32, u32)> = markers.iter().map(|m| m.index).collect();
    assert_eq!(
        indices,
        vec![(1, 2), (2, 1), (2, 2)],
        "the skipped (2, 1) has its marker"
    );
    let centre = block_at(Vec3::ZERO);
    for (marker, offset) in markers.iter().zip([
        Vec3::new(0.0, 20.0, 0.0),
        Vec3::new(30.0, 0.0, 0.0),
        Vec3::new(30.0, 20.0, 0.0),
    ]) {
        assert!(marker.point.dist(centre + offset) < 1e-9, "{marker:?}");
    }
    // An instance united with the one it coincides with keeps its marker.
    let mut block = self::block();
    let layout = circular(AxisChoice::Base(BaseAxis::Z), AngularSpacing::Instance(TAU / 4.0), 5);
    let at = pattern(&mut block.part, layout, vec![body], Vec::new()).expect("patterns");
    let input = block.part.state_before(at).expect("computed");
    let markers = block.part.features()[at]
        .pattern_markers(input, block.part.features())
        .expect("resolves")
        .expect("a pattern");
    assert_eq!(markers.len(), 4);
    assert!(
        markers[3].point.dist(centre) < 1e-9,
        "(5, 1) turns a full turn back onto the seed"
    );
    // Other kinds have no markers.
    assert!(
        block.part.features()[0]
            .pattern_markers(input, block.part.features())
            .expect("no failure")
            .is_none()
    );
}

/// Inserts a construction plane `distance` behind Right, at x = `distance`; returns the reference to it.
fn plane_at_x(part: &mut Part, distance: f64) -> Reference {
    let name = part.new_feature_name(Token::Plane);
    let definition = crate::PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Right),
        distance,
        reverse: false,
    };
    let at = part.insert(Feature::Plane(crate::PlaneFeature::new(
        name.clone(),
        definition,
        false,
    )));
    part.regenerate(at).expect("the plane");
    Reference::new(part.state_after(at).expect("computed"), name).expect("the plane exists")
}

/// A linear pattern along X up to `reference` with `offset`, giving `given` with `spacing` and `count`.
fn up_to_x(
    reference: Reference,
    offset: f64,
    given: crate::UpToGiven,
    spacing: f64,
    count: u32,
    from: Option<Reference>,
) -> PatternLayout {
    linear(LinearDirection {
        up_to: Some(crate::UpTo {
            reference,
            offset,
            reverse_offset: false,
            given,
            from,
        }),
        ..along(AxisChoice::Base(BaseAxis::X), spacing, count)
    })
}

#[test]
fn up_to_a_reference_the_spacing_gives_the_count_and_the_count_gives_the_spacing() {
    // The block from x 0 to 20, its centre at 10; a plane at x = 100, offset 5: the last instance at most 85 further.
    let pattern_up_to = |given, spacing, count| {
        let mut block = block();
        let body = body_reference(&block.part, 1);
        let plane = plane_at_x(&mut block.part, 100.0);
        let layout = up_to_x(plane, 5.0, given, spacing, count, None);
        let at = pattern(&mut block.part, layout, vec![body], Vec::new()).expect("patterns");
        let state = block.part.state_after(at).expect("computed");
        solids(state).iter().map(|(_, c)| c.x).collect::<Vec<f64>>()
    };
    let by_spacing = pattern_up_to(crate::UpToGiven::Spacing, 20.0, 0);
    let expected = [10.0, 30.0, 50.0, 70.0, 90.0];
    assert_eq!(by_spacing.len(), expected.len(), "{by_spacing:?}");
    assert!(by_spacing.iter().zip(expected).all(|(x, e)| (x - e).abs() < 1e-6));
    let by_count = pattern_up_to(crate::UpToGiven::Count, 0.0, 4);
    assert_eq!(by_count.len(), 4);
    assert!(
        (by_count[3] - 95.0).abs() < 1e-6,
        "the last centre exactly at the reference less the offset"
    );
    // An instance that ends exactly at the end counts.
    let exact = pattern_up_to(crate::UpToGiven::Spacing, 85.0 / 2.0, 0);
    assert_eq!(exact.len(), 3, "{exact:?}");
    // A spacing far too small asks for more instances than a pattern may have, also for more than a count holds.
    for (spacing, least) in [(1e-3, 85_000), (1e-30, u64::MAX)] {
        let mut block = block();
        let body = body_reference(&block.part, 1);
        let plane = plane_at_x(&mut block.part, 100.0);
        let layout = up_to_x(plane, 5.0, crate::UpToGiven::Spacing, spacing, 0, None);
        let refused = parameter_error(pattern(&mut block.part, layout, vec![body], Vec::new()));
        assert!(
            matches!(refused, ParameterError::TooManyInstances { count, limit }
                if count >= least && limit == crate::MAX_INSTANCES),
            "{refused:?}"
        );
    }
}

#[test]
fn up_to_a_reference_from_a_chosen_point_of_the_seed() {
    // From the corner of the block at x = 20 up to the vertex of a sketch point at x = 80: 60, by 20 three steps.
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let state = block.part.state_after(1).expect("computed");
    let corner = state
        .world()
        .vertices()
        .iter()
        .find(|(_, v)| (v.point() - Vec3::new(20.0, 10.0, 5.0)).length() < 1e-9)
        .map(|(_, v)| v.name().expect("named").clone())
        .expect("the corner");
    let corner = Reference::new(state, corner).expect("the corner exists");
    let target = state
        .world()
        .vertices()
        .iter()
        .find(|(_, v)| (v.point() - Vec3::new(0.0, 0.0, 0.0)).length() < 1e-9)
        .map(|(_, v)| v.name().expect("named").clone())
        .expect("the origin corner");
    let target = Reference::new(state, target).expect("the vertex exists");
    // Reversed: from the corner at x 20 back to x 0 is −20 along X, so the direction is flipped.
    let layout = linear(LinearDirection {
        flip: true,
        up_to: Some(crate::UpTo {
            reference: target,
            offset: 0.0,
            reverse_offset: false,
            given: crate::UpToGiven::Spacing,
            from: Some(corner),
        }),
        ..along(AxisChoice::Base(BaseAxis::X), 10.0, 0)
    });
    let at = pattern(&mut block.part, layout, vec![body], Vec::new()).expect("patterns");
    let xs: Vec<f64> = solids(block.part.state_after(at).expect("computed"))
        .iter()
        .map(|(_, c)| c.x)
        .collect();
    assert_eq!(
        xs.len(),
        3,
        "20 from the corner to the vertex, by 10: two steps: {xs:?}"
    );
    assert!((xs[0] - -10.0).abs() < 1e-6);
}

#[test]
fn a_reference_behind_the_seed_or_along_the_direction_fails() {
    let failure = |plane_x: f64, direction: BaseAxis| {
        let mut block = block();
        let body = body_reference(&block.part, 1);
        let plane = plane_at_x(&mut block.part, plane_x);
        let layout = linear(LinearDirection {
            up_to: Some(crate::UpTo {
                reference: plane,
                offset: 0.0,
                reverse_offset: false,
                given: crate::UpToGiven::Spacing,
                from: None,
            }),
            ..along(AxisChoice::Base(direction), 10.0, 0)
        });
        parameter_error(pattern(&mut block.part, layout, vec![body], Vec::new()))
    };
    assert!(matches!(
        failure(5.0, BaseAxis::X),
        ParameterError::ReferenceBehind { .. }
    ));
    assert_eq!(failure(100.0, BaseAxis::Y), ParameterError::ReferenceParallel);
}

#[test]
fn an_increment_widens_every_gap_by_it_and_applies_only_where_the_spacing_is_given() {
    // Gaps 30, 35: the copies 30 and 65 along X.
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let layout = linear(LinearDirection {
        increment: 5.0,
        ..along(AxisChoice::Base(BaseAxis::X), 30.0, 3)
    });
    let at = pattern(&mut block.part, layout, vec![body.clone()], Vec::new()).expect("patterns");
    assert_blocks_at(
        block.part.state_after(at).expect("computed"),
        &[
            block_at(Vec3::ZERO),
            block_at(Vec3::new(30.0, 0.0, 0.0)),
            block_at(Vec3::new(65.0, 0.0, 0.0)),
        ],
    );
    // Angles 0, a quarter turn, then a quarter more and an eighth: the third copy at three eighths.
    let mut block = self::block();
    let layout = PatternLayout::Circular {
        axis: AxisChoice::Base(BaseAxis::Z),
        flip: false,
        first: CircularDirection {
            spacing: AngularSpacing::Instance(TAU / 4.0),
            count: 3,
            increment: TAU / 8.0,
        },
        second: None,
    };
    let at = pattern(&mut block.part, layout, vec![body.clone()], Vec::new()).expect("patterns");
    let turn = |angle: f64| {
        let motion = pm_numerics::Transform::from_rotation_about(Vec3::ZERO, Vec3::Z, angle);
        motion.apply_point(block_at(Vec3::ZERO))
    };
    assert_blocks_at(
        block.part.state_after(at).expect("computed"),
        &[turn(0.0), turn(TAU / 4.0), turn(TAU * 5.0 / 8.0)],
    );
    // A gap that shrinks to 0 or below fails; equal spacing takes no increment.
    let mut block = self::block();
    let layout = linear(LinearDirection {
        increment: -15.0,
        ..along(AxisChoice::Base(BaseAxis::X), 30.0, 4)
    });
    assert_eq!(
        parameter_error(pattern(&mut block.part, layout, vec![body.clone()], Vec::new())),
        ParameterError::LengthNotPositive { length: 0.0 }
    );
    let mut block = self::block();
    let layout = PatternLayout::Circular {
        axis: AxisChoice::Base(BaseAxis::Z),
        flip: false,
        first: CircularDirection {
            spacing: AngularSpacing::Equal(TAU),
            count: 4,
            increment: 0.1,
        },
        second: None,
    };
    assert_eq!(
        parameter_error(pattern(&mut block.part, layout, vec![body], Vec::new())),
        ParameterError::IncrementNotApplicable
    );
}

#[test]
fn a_modified_instance_lies_where_its_own_place_puts_it_along_its_direction() {
    // Bodies copied 30 apart along X, the third at 45 instead of 60.
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let name = block.part.new_feature_name(Token::LinearPattern);
    let layout = linear(along(AxisChoice::Base(BaseAxis::X), 30.0, 3));
    let vary = crate::Vary {
        variations: Vec::new(),
        modified: vec![crate::ModifiedInstance {
            index: (3, 1),
            values: Vec::new(),
            place: (Some(45.0), None),
        }],
    };
    let feature = PatternFeature::new(name, layout, Seed::bodies(vec![body]), Vec::new(), false).with_vary(vary);
    let at = block.part.insert(Feature::Pattern(feature));
    block.part.regenerate(at).expect("patterns");
    assert_blocks_at(
        block.part.state_after(at).expect("computed"),
        &[
            block_at(Vec3::ZERO),
            block_at(Vec3::new(30.0, 0.0, 0.0)),
            block_at(Vec3::new(45.0, 0.0, 0.0)),
        ],
    );
}

#[test]
fn the_copies_of_bodies_are_the_tools_of_the_operation_of_the_seed() {
    // The block 20 × 10 × 5 copied twice along x by 10: the copies reach from x = 10 to 40. Added to the block they
    // make one body 40 long; removed from it, the block keeps x < 10; intersected with it, x from 10 to 20.
    let run = |operation: fn(Vec<Reference>) -> ToolOperation| {
        let mut block = block();
        let body = body_reference(&block.part, 1);
        let name = block.part.new_feature_name(Token::LinearPattern);
        let seed = Seed::Bodies {
            bodies: vec![body.clone()],
            operation: operation(vec![body]),
        };
        let layout = linear(along(AxisChoice::Base(BaseAxis::X), 10.0, 3));
        let at = block.part.insert(Feature::Pattern(PatternFeature::new(
            name,
            layout,
            seed,
            Vec::new(),
            false,
        )));
        block.part.regenerate(at).map_err(|f| f.error)?;
        let volumes: Vec<f64> = solids(block.part.current()).iter().map(|(v, _)| *v).collect();
        Ok::<Vec<f64>, FeatureError>(volumes)
    };
    let close = |got: Vec<f64>, want: &[f64]| {
        assert_eq!(got.len(), want.len(), "{got:?}");
        for (g, w) in got.iter().zip(want) {
            assert!((g - w).abs() < 1e-6 * w, "{got:?} instead of {want:?}");
        }
    };
    close(run(ToolOperation::Add).expect("added"), &[2000.0]);
    close(run(ToolOperation::Remove).expect("removed"), &[500.0]);
    close(run(ToolOperation::Intersect).expect("intersected"), &[500.0]);
    close(run(|_| ToolOperation::NewBody).expect("new bodies"), &[1000.0; 3]);
}

#[test]
fn copies_that_touch_no_body_of_the_scope_fail_to_be_added() {
    // Copies 30 apart from the block of length 20 touch it nowhere: both would stay bodies of their own.
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let name = block.part.new_feature_name(Token::LinearPattern);
    let seed = Seed::merged(vec![body]);
    let layout = linear(along(AxisChoice::Base(BaseAxis::X), 30.0, 3));
    let at = block.part.insert(Feature::Pattern(PatternFeature::new(
        name,
        layout,
        seed,
        Vec::new(),
        false,
    )));
    match parameter_error(block.part.regenerate(at).map(|()| at).map_err(|f| f.error)) {
        ParameterError::NoContact(copies) => assert_eq!(copies.len(), 2, "{copies:?}"),
        other => panic!("the copies touch nothing, got {other:?}"),
    }
}
