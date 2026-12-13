//! Tests of the Geometry pattern on the block of the part tests (20 × 10 × 5 in the corner of the axes): the copies of
//! the tools of a seed feature against the seed features regenerated again (the general case where nothing a seed
//! feature stands on differs between the instances), a feature regenerated on the copies, a pattern and a mirror of a
//! Geometry pattern and their names, the scope of a copy, the operation of all copies as a whole, the threads of the
//! copies of a hole, the markers of the instances, and what cannot be a seed.

use std::f64::consts::PI;

use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::Vec3;

use crate::hole_tests::{located, plain, points_on};
use crate::seed_tests::{along_x, along_y, cube, face_of, hole, mirror, name_at, pattern, solids};
use crate::tests::{block, body_reference, circle, extrude_into, rectangle, sketch_on};
use crate::{
    AxisChoice, BaseAxis, BasePlane, CopyOf, EndCondition, ExtrudeExtent, Feature, FeatureError, FeatureParameter,
    FeatureWarning, FeaturesReference, FilletFeature, FilletSet, HoleEnd, HoleFeature, HoleStart, LinearDirection,
    MirrorFeature, ModifiedInstance, ParameterError, Part, PatternFeature, PatternLayout, PlaneChoice, Seed, State,
    Thread, ThreadExtent, ToolOperation, Variation, VariedNumber, Vary,
};

/// The bound of the difference of two volumes or two centroids computed from the same geometry in two ways.
const SAME: f64 = 1e-6;

/// The names of every face of the state, sorted.
fn face_names(state: &State) -> Vec<Name> {
    let mut names: Vec<Name> = state.world().faces().iter().map(|(_, f)| f.name().clone()).collect();
    names.sort();
    names
}

/// The names of every body of the state, sorted.
fn body_names(state: &State) -> Vec<Name> {
    let mut names: Vec<Name> = state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b).name().clone())
        .collect();
    names.sort();
    names
}

/// The copy the instance `index` of the pattern at `at` makes.
fn instance(part: &Part, at: usize, index: (u32, u32)) -> CopyOf {
    let owner = name_at(part, at);
    CopyOf {
        instance: Some(PatternFeature::instance_name(&owner, index)),
        owner,
    }
}

/// Asserts that the bodies of `a` and `b` have the same volumes and centroids, in the order of their centroids along x.
fn assert_same_solids(a: &[(f64, Vec3)], b: &[(f64, Vec3)]) {
    assert_eq!(a.len(), b.len(), "{a:?} against {b:?}");
    for (x, y) in a.iter().zip(b) {
        assert!((x.0 - y.0).abs() < SAME && x.1.dist(y.1) < SAME, "{x:?} against {y:?}");
    }
}

/// The part after a pattern along X of the features `seeds` builds on the block; the seed features are given as
/// `seed` of their names. Returns the part and the index of the pattern.
fn patterned(
    build: impl Fn(&mut Part) -> Vec<usize>,
    seed: fn(Vec<Name>) -> Seed,
    spacing: f64,
    count: u32,
) -> (Part, usize) {
    let mut block = block();
    let seeds = build(&mut block.part);
    let names = seeds.iter().map(|&at| name_at(&block.part, at)).collect();
    let at = pattern(&mut block.part, along_x(spacing, count), seed(names)).expect("patterns");
    (block.part, at)
}

/// Asserts that a Geometry pattern of the features `build` makes the solids and the names of the faces the same
/// pattern makes regenerating them again: the general case where nothing the seed features stand on differs between
/// the instances.
fn assert_as_regenerated(build: impl Fn(&mut Part) -> Vec<usize> + Copy, spacing: f64, count: u32) {
    let (again, at) = patterned(build, Seed::Features, spacing, count);
    let again = again.state_after(at).expect("computed");
    let (copied, at) = patterned(build, Seed::Geometry, spacing, count);
    let copied = copied.state_after(at).expect("computed");
    assert_same_solids(&solids(copied), &solids(again));
    assert_eq!(face_names(copied), face_names(again));
    assert_eq!(body_names(copied), body_names(again));
}

#[test]
fn a_geometry_pattern_of_a_cut_removes_the_copies_of_its_tool_as_the_cut_regenerated_again_does() {
    assert_as_regenerated(|part| vec![hole(part)], 5.0, 3);
    let (part, at) = patterned(|part| vec![hole(part)], Seed::Geometry, 5.0, 3);
    let state = part.state_after(at).expect("computed");
    let solids = solids(state);
    assert_eq!(solids.len(), 1, "the copies change the block, they make no body");
    let expected = 20.0 * 10.0 * 5.0 - 3.0 * PI * 5.0;
    assert!(
        (solids[0].0 - expected).abs() < 1e-3,
        "three holes: {} for {expected}",
        solids[0].0
    );
    let cut = at - 1;
    let wall = face_of(&part, cut, &name_at(&part, cut), Token::Side).name().clone();
    assert!(face_names(state).contains(&instance(&part, at, (3, 1)).copied(&wall)));
    // The pattern stays behind the cut it copies.
    assert!(part.features()[at].depends_on().contains(&name_at(&part, cut)));
}

#[test]
fn a_geometry_pattern_of_new_bodies_makes_each_copy_a_body_of_its_own() {
    assert_as_regenerated(|part| vec![cube(part)], 10.0, 3);
    let (part, at) = patterned(|part| vec![cube(part)], Seed::Geometry, 10.0, 3);
    let solids = solids(part.state_after(at).expect("computed"));
    assert_eq!(solids.len(), 4, "the block and three cubes");
    for (k, (volume, centroid)) in solids[1..].iter().enumerate() {
        assert!((volume - 64.0).abs() < SAME);
        assert!(
            centroid.dist(Vec3::new(32.0 + 10.0 * k as f64, 2.0, 2.0)) < SAME,
            "{centroid:?}"
        );
    }
}

/// A cube and the fillet of the edges of its top; the indices of both.
fn rounded_cube(part: &mut Part) -> Vec<usize> {
    let boss = cube(part);
    let top = face_of(part, boss, &name_at(part, boss), Token::End);
    let name = part.new_feature_name(Token::Fillet);
    let set = FilletSet {
        targets: vec![top],
        size: 0.5,
        controls: Vec::new(),
    };
    let fillet = part.insert(Feature::Fillet(FilletFeature::new(name, vec![set], true)));
    part.regenerate(fillet).expect("the top of the cube is rounded");
    vec![boss, fillet]
}

#[test]
fn a_fillet_among_the_seeds_rounds_the_copies_of_the_edges_of_the_tools() {
    assert_as_regenerated(rounded_cube, 10.0, 3);
    let (part, at) = patterned(rounded_cube, Seed::Geometry, 10.0, 3);
    let solids = solids(part.state_after(at).expect("computed"));
    let rounded = solids[1].0;
    assert!(rounded < 64.0, "the fillet takes material: {rounded}");
    assert!(
        solids[2..].iter().all(|(volume, _)| (volume - rounded).abs() < SAME),
        "{solids:?}"
    );
}

/// The reference to the body of the state after `at` that the feature at `at` created.
fn body_of(part: &Part, at: usize) -> Reference {
    let state = part.state_after(at).expect("computed");
    let feature = name_at(part, at);
    let body = state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b).name().clone())
        .find(|name| name.owning_feature().as_ref() == Some(&feature))
        .expect("a body of the feature");
    Reference::new(state, body).expect("the body exists")
}

/// A cube and a cut of the circle of radius 1 about (32, 2) through it alone; the indices of both.
fn cut_cube(part: &mut Part) -> Vec<usize> {
    let boss = cube(part);
    let body = body_of(part, boss);
    let sketch = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &circle(32.0, 2.0, 1.0));
    let extent = ExtrudeExtent::OneSide(EndCondition::ThroughAll);
    let cut = extrude_into(part, sketch, &[0], extent, false, ToolOperation::Remove(vec![body])).expect("cuts");
    vec![boss, cut]
}

#[test]
fn the_scope_of_a_copy_is_the_copy_of_a_body_an_earlier_seed_feature_made() {
    assert_as_regenerated(cut_cube, 10.0, 2);
    let (part, at) = patterned(cut_cube, Seed::Geometry, 10.0, 2);
    let solids = solids(part.state_after(at).expect("computed"));
    assert_eq!(solids.len(), 3, "the block and two cubes");
    let expected = 64.0 - PI * 4.0;
    assert!(
        solids[1..].iter().all(|(volume, _)| (volume - expected).abs() < 1e-3),
        "each cube has its hole: {solids:?}"
    );
}

#[test]
fn a_pattern_of_a_geometry_pattern_copies_its_seeds_and_their_copies_named_copy_by_copy() {
    // The cut, its copy 5 along X by Q, and both copied 3 along Y by P; with the cut among the seeds of P as well,
    // which Q copies already, the same.
    let run = |with_cut: bool| {
        let mut block = block();
        let cut = hole(&mut block.part);
        let seed = name_at(&block.part, cut);
        let inner = pattern(&mut block.part, along_x(5.0, 2), Seed::Geometry(vec![seed.clone()])).expect("Q");
        let mut seeds = vec![name_at(&block.part, inner)];
        if with_cut {
            seeds.push(seed);
        }
        let outer = pattern(&mut block.part, along_y(3.0), Seed::Geometry(seeds)).expect("P");
        (block.part, cut, inner, outer)
    };
    let (part, cut, inner, outer) = run(false);
    let state = part.state_after(outer).expect("computed");
    let solids = solids(state);
    assert_eq!(solids.len(), 1);
    let expected = 20.0 * 10.0 * 5.0 - 4.0 * PI * 5.0;
    assert!(
        (solids[0].0 - expected).abs() < 1e-3,
        "four holes: {} for {expected}",
        solids[0].0
    );
    let wall = face_of(&part, cut, &name_at(&part, cut), Token::Side).name().clone();
    let (q, p) = (instance(&part, inner, (2, 1)), instance(&part, outer, (2, 1)));
    let names = face_names(state);
    for copy in [p.copied(&wall), p.copied(&q.copied(&wall))] {
        assert!(names.contains(&copy), "{copy:?}");
    }
    let (twice, _, _, at) = run(true);
    let twice = twice.state_after(at).expect("computed");
    assert_same_solids(&self::solids(twice), &solids);
    assert_eq!(
        face_names(twice),
        names,
        "a seed of P that Q copies too is copied once by each copy"
    );
}

#[test]
fn a_mirror_of_a_geometry_pattern_mirrors_its_seeds_and_their_copies() {
    let mut block = block();
    let boss = cube(&mut block.part);
    let seed = name_at(&block.part, boss);
    let inner = pattern(&mut block.part, along_x(10.0, 2), Seed::Geometry(vec![seed])).expect("Q");
    let q = name_at(&block.part, inner);
    let at = mirror(&mut block.part, Seed::Geometry(vec![q])).expect("mirrors");
    let state = block.part.state_after(at).expect("computed");
    let solids = solids(state);
    let centres: Vec<f64> = solids.iter().map(|(_, centroid)| centroid.x).collect();
    for (centre, expected) in centres.iter().zip([-42.0, -32.0, 10.0, 32.0, 42.0]) {
        assert!((centre - expected).abs() < SAME, "{centres:?}");
    }
    let body = body_of(&block.part, boss).name().clone();
    let image = CopyOf {
        owner: name_at(&block.part, at),
        instance: None,
    };
    let names = body_names(state);
    let q = instance(&block.part, inner, (2, 1));
    for copy in [image.copied(&body), image.copied(&q.copied(&body))] {
        assert!(names.contains(&copy), "{copy:?} among {names:?}");
    }
}

#[test]
fn the_copies_of_tools_act_as_one_operation_and_fail_together_where_one_stays_apart() {
    // A boss on the block near its end at x = 20: its copy 10 further stands beside the block. Regenerated again, the
    // copy is left out with a warning; copied, the union of all copies fails and names the copy that stays apart.
    let run = |seed: fn(Vec<Name>) -> Seed| {
        let mut block = block();
        let body = body_reference(&block.part, 1);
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
        let name = name_at(&block.part, boss);
        let result = pattern(&mut block.part, along_x(10.0, 2), seed(vec![name.clone()]));
        (block.part, name, result)
    };
    let (part, boss, result) = run(Seed::Features);
    let at = result.expect("patterns");
    assert_eq!(
        part.state_after(at).expect("computed").warnings(),
        &[FeatureWarning::CopyWithoutEffect {
            index: Some((2, 1)),
            feature: boss,
        }]
    );
    let (part, boss, result) = run(Seed::Geometry);
    // The failed pattern stays in the part, its last feature.
    let copy = instance(&part, part.features().len() - 1, (2, 1));
    let tool = Name::created(boss, Token::Body, Vec::new());
    match result {
        Err(FeatureError::Parameter(error)) => assert_eq!(error, ParameterError::NoContact(vec![copy.copied(&tool)])),
        other => panic!("the copy apart fails the pattern, got {other:?}"),
    }
}

/// A pattern along X of the cut with `vary`, regenerated.
fn varied(vary: Vary, seed: fn(Vec<Name>) -> Seed) -> Result<(Part, usize), FeatureError> {
    let mut block = block();
    let cut = hole(&mut block.part);
    let name = block.part.new_feature_name(Token::LinearPattern);
    let feature = PatternFeature::new(
        name,
        along_x(5.0, 3),
        seed(vec![name_at(&block.part, cut)]),
        Vec::new(),
        false,
    )
    .with_vary(vary);
    let at = block.part.insert(Feature::Pattern(feature));
    block
        .part
        .regenerate(at)
        .map(|()| (block.part, at))
        .map_err(|f| f.error)
}

#[test]
fn a_geometry_pattern_takes_places_of_its_own_but_varies_no_number() {
    let cut = {
        let mut block = block();
        let at = hole(&mut block.part);
        name_at(&block.part, at)
    };
    let longer = Variation {
        feature: cut.clone(),
        number: VariedNumber::Parameter(FeatureParameter::Extent),
        increments: (2.0, 0.0),
    };
    let error = varied(
        Vary {
            variations: vec![longer],
            modified: Vec::new(),
        },
        Seed::Geometry,
    );
    assert!(
        matches!(error, Err(FeatureError::Parameter(ParameterError::GeometryVaried))),
        "{:?}",
        error.map(|_| ())
    );
    let modified = |values| ModifiedInstance {
        index: (3, 1),
        values,
        place: (Some(15.0), None),
    };
    let error = varied(
        Vary {
            variations: Vec::new(),
            modified: vec![modified(vec![(
                cut.clone(),
                VariedNumber::Parameter(FeatureParameter::Extent),
                1.0,
            )])],
        },
        Seed::Geometry,
    );
    assert!(
        matches!(error, Err(FeatureError::Parameter(ParameterError::GeometryVaried))),
        "a value of a modified instance is a number: {:?}",
        error.map(|_| ())
    );
    // A place of its own is a position: the third hole at 15 instead of 10 from the seed, as regenerated again.
    let place = || Vary {
        variations: Vec::new(),
        modified: vec![modified(Vec::new())],
    };
    let (copied, at) = varied(place(), Seed::Geometry).expect("patterns");
    let (again, again_at) = varied(place(), Seed::Features).expect("patterns");
    let copied = copied.state_after(at).expect("computed");
    assert_same_solids(&solids(copied), &solids(again.state_after(again_at).expect("computed")));
    assert_eq!(
        face_names(copied),
        face_names(again.state_after(again_at).expect("computed"))
    );
}

#[test]
fn what_cannot_be_a_seed_of_a_geometry_pattern_fails() {
    // A pattern of features regenerates its seeds again: it built nothing of its own to copy.
    let mut block = block();
    let cut = hole(&mut block.part);
    let seed = name_at(&block.part, cut);
    let again = pattern(&mut block.part, along_x(5.0, 2), Seed::Features(vec![seed])).expect("Q");
    let q = name_at(&block.part, again);
    let error = pattern(&mut block.part, along_y(3.0), Seed::Geometry(vec![q.clone()]));
    assert!(
        matches!(error, Err(FeatureError::Parameter(ParameterError::NotPatternable { ref feature })) if *feature == q),
        "{error:?}"
    );
    // A Geometry pattern copies what its seeds built in their own inputs, which no copy of a pattern of features moves.
    let mut block = self::block();
    let cut = hole(&mut block.part);
    let seed = name_at(&block.part, cut);
    let copied = pattern(&mut block.part, along_x(5.0, 2), Seed::Geometry(vec![seed])).expect("Q");
    let q = name_at(&block.part, copied);
    let error = pattern(&mut block.part, along_y(3.0), Seed::Features(vec![q.clone()]));
    assert!(
        matches!(error, Err(FeatureError::Parameter(ParameterError::NotPatternable { ref feature })) if *feature == q),
        "{error:?}"
    );
    // A sketch changes no body.
    let block = self::block();
    let sketch = name_at(&block.part, 0);
    let error = pattern(
        &mut self::block().part,
        along_x(30.0, 2),
        Seed::Geometry(vec![sketch.clone()]),
    );
    assert!(
        matches!(error, Err(FeatureError::Parameter(ParameterError::NotPatternable { ref feature })) if *feature == sketch),
        "{error:?}"
    );
    // A fillet of the block alone has nothing that moves with a copy.
    let mut block = self::block();
    let top = face_of(&block.part, 1, &name_at(&block.part, 1), Token::End);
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
    let error = pattern(&mut block.part, along_x(30.0, 2), Seed::Geometry(vec![name.clone()]));
    assert!(
        matches!(error, Err(FeatureError::Parameter(ParameterError::NotPatternable { ref feature })) if *feature == name),
        "{error:?}"
    );
    let error = pattern(&mut self::block().part, along_x(30.0, 2), Seed::Geometry(Vec::new()));
    assert!(
        matches!(
            error,
            Err(FeatureError::Parameter(ParameterError::TooFewFeatures { count: 0 }))
        ),
        "{error:?}"
    );
}

#[test]
fn the_markers_of_a_geometry_pattern_need_no_regeneration() {
    let mut block = block();
    let cut = hole(&mut block.part);
    let seed = name_at(&block.part, cut);
    let at = pattern(&mut block.part, along_x(5.0, 3), Seed::Geometry(vec![seed])).expect("patterns");
    let input = block.part.state_before(at).expect("computed");
    let markers = block.part.features()[at]
        .pattern_markers(input, &block.part.features()[..at])
        .expect("resolves")
        .expect("a pattern");
    // The wall of the cut about (3, 5) from z = 0 to 5, moved by 5 and by 10.
    let points: Vec<Vec3> = markers.iter().map(|m| m.point).collect();
    assert_eq!(points.len(), 2);
    for (point, expected) in points.iter().zip([Vec3::new(8.0, 5.0, 2.5), Vec3::new(13.0, 5.0, 2.5)]) {
        assert!(point.dist(expected) < SAME, "{points:?}");
    }
}

/// A threaded hole through the block at (5, 5) and a Geometry pattern of it 10 along X with `propagate`; the part and
/// the indices of the hole and of the pattern.
fn threaded_holes(propagate: bool) -> (Part, usize, usize) {
    let mut block = block();
    let (sketch, names) = points_on(&mut block.part, PlaneChoice::Base(BasePlane::Top), &[(5.0, 5.0)]);
    let locations = located(&block.part, sketch, &names);
    let scope = vec![body_reference(&block.part, 1)];
    let name = block.part.new_feature_name(Token::Hole);
    let thread = Thread {
        major_diameter: 2.5,
        pitch: 0.45,
        extent: ThreadExtent::Full,
        designation: None,
    };
    let feature = HoleFeature::new(
        name.clone(),
        locations,
        plain(),
        HoleStart::Part,
        HoleEnd::ThroughAll,
        false,
        scope,
        Some(thread),
    );
    let hole = block.part.insert(Feature::Hole(feature));
    block.part.regenerate(hole).expect("the hole");
    let pattern_name = block.part.new_feature_name(Token::LinearPattern);
    let feature = PatternFeature::new(
        pattern_name,
        along_x(10.0, 2),
        Seed::Geometry(vec![name]),
        Vec::new(),
        propagate,
    );
    let at = block.part.insert(Feature::Pattern(feature));
    block.part.regenerate(at).expect("patterns the hole");
    (block.part, hole, at)
}

#[test]
fn the_copies_of_a_threaded_hole_keep_their_threads_where_the_pattern_propagates_them() {
    let (part, _, at) = threaded_holes(false);
    let state = part.state_after(at).expect("computed");
    assert_eq!(state.threads().count(), 1, "only the seed has its thread");
    let (part, hole, at) = threaded_holes(true);
    let state = part.state_after(at).expect("computed");
    let threads: Vec<_> = state.threads().collect();
    assert_eq!(threads.len(), 2);
    let copy = threads[1];
    assert_eq!(copy.creator.owner(), &name_at(&part, at));
    assert_eq!(copy.thread, threads[0].thread);
    let holes = copy.holes(state);
    assert_eq!(holes.len(), 1);
    let (placement, faces) = &holes[0];
    assert!(
        placement.axis.origin().dist(Vec3::new(15.0, 5.0, 5.0)) < SAME,
        "{:?}",
        placement.axis
    );
    assert_eq!(faces.len(), 1, "the bore of the copy");
    assert!(matches!(
        state.world().face(faces[0]).name().body(),
        NameBody::Created { creator, role: Token::Copy, .. } if *creator == name_at(&part, at)
    ));
    assert!(part.features()[at].depends_on().contains(&name_at(&part, hole)));
}

#[test]
fn a_mirror_with_geometry_pattern_mirrors_the_tools_of_its_seeds() {
    // The cube 30 … 34 mirrored in the plane x = 0 copies its tool into -34 … -30, as regenerated again it extrudes
    // its image.
    let run = |seed: fn(Vec<Name>) -> Seed| {
        let mut block = block();
        let boss = cube(&mut block.part);
        let name = block.part.new_feature_name(Token::Mirror);
        let plane = PlaneChoice::Base(BasePlane::Right);
        let feature = MirrorFeature::new(name, plane, seed(vec![name_at(&block.part, boss)]), false);
        let at = block.part.insert(Feature::Mirror(feature));
        block.part.regenerate(at).expect("mirrors");
        let state = block.part.state_after(at).expect("computed");
        (solids(state), face_names(state))
    };
    let (copied, copied_names) = run(Seed::Geometry);
    let (again, again_names) = run(Seed::Features);
    assert_same_solids(&copied, &again);
    assert_eq!(copied_names, again_names);
    assert!(copied[0].1.dist(Vec3::new(-32.0, 2.0, 2.0)) < SAME, "{copied:?}");
}

/// Two instances `spacing` apart along the base axis `axis`.
fn direction(axis: BaseAxis, spacing: f64) -> LinearDirection {
    LinearDirection {
        direction: AxisChoice::Base(axis),
        flip: false,
        spacing,
        count: 2,
        up_to: None,
        increment: 0.0,
        vary_sketch: false,
    }
}

#[test]
fn a_layout_of_two_directions_copies_into_every_instance() {
    let layout = PatternLayout::Linear {
        first: direction(BaseAxis::X, 5.0),
        second: Some(direction(BaseAxis::Y, 3.0)),
        seed_only: false,
    };
    let run = |seed: fn(Vec<Name>) -> Seed| {
        let mut block = block();
        let cut = hole(&mut block.part);
        let cut = name_at(&block.part, cut);
        let at = pattern(&mut block.part, layout.clone(), seed(vec![cut])).expect("patterns");
        let state = block.part.state_after(at).expect("computed");
        (solids(state), face_names(state))
    };
    let (copied, copied_names) = run(Seed::Geometry);
    let (again, again_names) = run(Seed::Features);
    assert_same_solids(&copied, &again);
    assert_eq!(copied_names, again_names);
    let expected = 20.0 * 10.0 * 5.0 - 4.0 * PI * 5.0;
    assert!((copied[0].0 - expected).abs() < 1e-3, "four holes: {}", copied[0].0);
}
