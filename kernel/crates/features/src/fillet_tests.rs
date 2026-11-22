//! Tests of the fillet feature on the block of the part tests: the lid of the example, a chosen edge that survives a
//! new length, the names of the faces, and the failures of the parameters.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_naming::{EntityKind, Name, NameBody, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, sqrt};

use crate::prelude::*;
use crate::tests::{block, circle, extrude_with, face_reference, sketch_on};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, Feature, FeatureError, FeatureParameter, FilletCrossSection, FilletFeature,
    FilletSet, OperationError, Overflow, ParameterError, ParameterGeometry, Part, PlaneChoice, ReferenceError,
};
use pm_operations::OverflowPolicy;

/// The area (1 − π/4)·r² a blend of radius `r` takes from the cross section of a right-angled edge.
fn spandrel(r: f64) -> f64 {
    (1.0 - PI / 4.0) * r * r
}

/// Inserts a fillet with `sets` (references and radius) at the marker and regenerates it; returns its index.
fn fillet(part: &mut Part, sets: Vec<(Vec<Reference>, f64)>) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Fillet);
    let sets = sets
        .into_iter()
        .map(|(targets, radius)| FilletSet { targets, radius })
        .collect();
    let at = part.insert(Feature::Fillet(FilletFeature::new(name, sets, true)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The volume of the only body of the state after `at`.
fn volume(part: &Part, at: usize) -> f64 {
    let state = part.state_after(at).expect("computed");
    let body = state.bodies()[0];
    state
        .world()
        .body(body)
        .mass_properties(LINEAR_RESOLUTION)
        .expect("converges")
        .volume
}

/// The reference to the edge of the state after `at` between the faces with the roles `a` and `b`, the first by name.
fn edge_reference(part: &Part, at: usize, a: Token, b: Token) -> Reference {
    let state = part.state_after(at).expect("computed");
    let role = |n: &Name| match n.body() {
        NameBody::Created { role, .. } => Some(*role),
        _ => None,
    };
    let mut edges: Vec<Name> = state
        .world()
        .edges()
        .iter()
        .filter(|&(id, _)| {
            let lanes = state.world().edge(id).lanes();
            let mut roles: Vec<Option<Token>> = lanes.map(|l| role(l.face().name())).collect();
            roles.sort();
            let mut want = vec![Some(a), Some(b)];
            want.sort();
            roles == want
        })
        .map(|(_, e)| e.name().expect("named").clone())
        .collect();
    edges.sort();
    Reference::new(state, edges[0].clone()).expect("the edge exists")
}

#[test]
fn the_lid_of_the_block_is_rounded_with_mitres_at_its_corners() {
    // The example of the documentation: the face End of the 20 × 10 × 5 block with r = 2. Four chains of one edge,
    // mitres at the corners: the block loses the spandrel along the perimeter 60, and the overlaps at the four corners,
    // r³·(5/3 − π/2) each, are counted twice. 10 faces: the smaller lid, 4 shortened sides, 4 blends.
    let mut block = block();
    let lid = face_reference(&block.part, 1, Token::End);
    let at = fillet(&mut block.part, vec![(vec![lid], 2.0)]).expect("the fillet regenerates");
    let state = block.part.state_after(at).expect("computed");
    assert_eq!(state.world().faces().live(), 10);
    let fillet = Name::numbered(None, Token::Fillet, 1);
    let blends = state
        .world()
        .faces()
        .iter()
        .filter(|(_, f)| matches!(f.name().body(), NameBody::Created { role: Token::Blend, .. }))
        .filter(|(_, f)| f.name().features().contains(&fillet))
        .count();
    assert_eq!(blends, 4);
    let r: f64 = 2.0;
    let exact = 1000.0 - 60.0 * spandrel(r) + 4.0 * r * r * r * (5.0 / 3.0 - PI / 2.0);
    assert!(
        (volume(&block.part, at) - exact).abs() < 1e-6,
        "{}",
        volume(&block.part, at)
    );
}

#[test]
fn equal_radius_fillets_in_separate_features_match_one_feature_after_regeneration() {
    let mut together = block().part;
    let targets = {
        let state = together.current();
        state
            .world()
            .body(state.bodies()[0])
            .edges()
            .map(|e| Reference::new(state, e.name().expect("named").clone()).expect("the edge exists"))
            .collect::<Vec<_>>()
    };
    assert_eq!(targets.len(), 12);
    let mut separate = block().part;
    fillet(&mut together, vec![(targets.clone(), 1.0)]).expect("one fillet of all twelve edges");
    fillet(&mut separate, vec![(targets[..6].to_vec(), 1.0)]).expect("the first six edges");
    let remaining = {
        let state = separate.current();
        state
            .world()
            .body(state.bodies()[0])
            .edges()
            .filter(|e| e.faces().all(|f| matches!(f.surface(), pm_geometry::Surface::Plane(_))))
            .map(|e| Reference::new(state, e.name().expect("named").clone()).expect("the edge exists"))
            .collect::<Vec<_>>()
    };
    assert_eq!(remaining.len(), 6);
    fillet(&mut separate, vec![(remaining, 1.0)]).expect("the second six edges");
    let expected = {
        let state = together.current();
        state
            .world()
            .body(state.bodies()[0])
            .area_and_mass_properties(LINEAR_RESOLUTION, LINEAR_RESOLUTION)
            .expect("measurable")
    };
    // Rebuilding the whole history must reproduce the corner completion and its persistent names as well.
    separate.regenerate(0).expect("both fillets regenerate");
    let state = separate.current();
    assert_eq!(state.bodies().len(), 1);
    let body = state.world().body(state.bodies()[0]);
    assert_eq!(state.world().deep_check(Some(body.id())), vec![]);
    assert_eq!(
        body.faces()
            .filter(|f| matches!(f.surface(), pm_geometry::Surface::Sphere(_)))
            .count(),
        8
    );
    let actual = body
        .area_and_mass_properties(LINEAR_RESOLUTION, LINEAR_RESOLUTION)
        .expect("measurable");
    assert!((actual.0 - expected.0).abs() < 1e-6, "the same area");
    assert!((actual.1.volume - expected.1.volume).abs() < 1e-6, "the same volume");
    assert!(actual.1.centroid.coincides(expected.1.centroid, LINEAR_RESOLUTION));
}

#[test]
fn a_chosen_edge_is_rounded_again_after_a_new_length() {
    // One edge between a side and the lid with r = 1: the block loses the spandrel over the length of the edge.
    let mut block = block();
    let edge = edge_reference(&block.part, 1, Token::Side, Token::End);
    let at = fillet(&mut block.part, vec![(vec![edge], 1.0)]).expect("the fillet regenerates");
    let before = volume(&block.part, at);
    let length = 1000.0 - before;
    assert!(
        (length - spandrel(1.0) * 10.0).abs() < 1e-9 || (length - spandrel(1.0) * 20.0).abs() < 1e-9,
        "the spandrel over a side of 10 or 20: {length}"
    );
    let Feature::Extrude(extrude) = block.part.features()[1].clone() else {
        panic!("the second feature is the extrusion");
    };
    let longer = crate::ExtrudeFeature::new(
        extrude.header().name().clone(),
        extrude.profile().to_vec(),
        ExtrudeExtent::OneSide(EndCondition::Blind(8.0)),
        false,
        extrude.result().clone(),
    );
    block.part.replace(1, Feature::Extrude(longer));
    block.part.regenerate(1).expect("the part regenerates");
    assert!((volume(&block.part, at) - (1600.0 - length)).abs() < 1e-9);
}

#[test]
fn a_radius_not_above_zero_fails() {
    let mut block = block();
    let lid = face_reference(&block.part, 1, Token::End);
    let error = fillet(&mut block.part, vec![(vec![lid], 0.0)]).expect_err("no radius");
    assert!(matches!(
        error,
        FeatureError::Parameter(ParameterError::LengthNotPositive { length }) if length == 0.0
    ));
}

#[test]
fn an_edge_in_two_sets_with_different_radii_fails_and_with_the_same_counts_once() {
    let mut block = block();
    let lid = face_reference(&block.part, 1, Token::End);
    let edge = edge_reference(&block.part, 1, Token::Side, Token::End);
    let error = fillet(
        &mut block.part,
        vec![(vec![lid.clone()], 1.0), (vec![edge.clone()], 2.0)],
    )
    .expect_err("two radii for one edge");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::EdgeInTwoSets { edge: e, sets })
            if e == edge.name() && sets == &vec![0, 1]),
        "{error:?}"
    );
    let at = block.part.features().len() - 1;
    block.part.remove(at);
    fillet(&mut block.part, vec![(vec![lid], 1.0), (vec![edge], 1.0)]).expect("one radius for the edge");
}

#[test]
fn a_reference_to_a_body_is_of_the_wrong_kind() {
    let mut block = block();
    let state = block.part.state_after(1).expect("computed");
    let body = state.world().body(state.bodies()[0]).name().clone();
    let body = Reference::new(state, body).expect("the body exists");
    assert_eq!(body.kind(), EntityKind::Body);
    let error = fillet(&mut block.part, vec![(vec![body], 1.0)]).expect_err("a body");
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)),
        "{error:?}"
    );
}

#[test]
fn a_face_with_only_smooth_edges_has_nothing_to_round() {
    // The rim of a cylinder rounded, then the torus of that round chosen: both its edges are smooth.
    let mut part = Part::new(std::sync::Arc::new(crate::tests::Collect::default()));
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 10.0));
    let cylinder = extrude_with(
        &mut part,
        sketch,
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
        false,
    )
    .expect("a cylinder");
    let rim = edge_reference(&part, cylinder, Token::Side, Token::End);
    let first = fillet(&mut part, vec![(vec![rim], 2.0)]).expect("the rim rounded");
    let torus = face_reference(&part, first, Token::Blend);
    let error = fillet(&mut part, vec![(vec![torus.clone()], 1.0)]).expect_err("nothing to round");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::NothingToBlend)),
        "{error:?}"
    );
    let at = part.features().len() - 1;
    part.remove(at);
    let smooth = edge_reference(&part, first, Token::Blend, Token::End);
    let error = fillet(&mut part, vec![(vec![smooth], 1.0)]).expect_err("a smooth edge chosen");
    assert!(
        matches!(&error, FeatureError::Operation(failure) if matches!(&failure.error, OperationError::Blend(e) if matches!(**e, pm_operations::BlendError::SmoothEdge(_)))),
        "{error:?}"
    );
}

#[test]
fn the_radius_of_a_set_lies_from_the_middle_of_its_first_edge_away_from_the_material() {
    // The block is 20 × 10 × 5 from the origin; every edge of its lid is convex with the lid's normal +z and a side's
    // normal horizontal and outwards, so the direction between them leans up and out at 45°.
    let block = block();
    let edge = edge_reference(&block.part, 1, Token::Side, Token::End);
    let lid = face_reference(&block.part, 1, Token::End);
    let name = Name::numbered(None, Token::Fillet, 1);
    let sets = vec![
        FilletSet {
            targets: vec![edge],
            radius: 1.0,
        },
        FilletSet {
            targets: Vec::new(),
            radius: 2.0,
        },
        FilletSet {
            targets: vec![lid],
            radius: 3.0,
        },
    ];
    let feature = Feature::Fillet(FilletFeature::new(name, sets, true));
    let input = block.part.state_after(1).expect("computed");
    let locations = feature.parameter_locations(input).expect("the targets resolve");
    let parameters: Vec<FeatureParameter> = locations.iter().map(|l| l.parameter).collect();
    assert_eq!(
        parameters,
        [FeatureParameter::Radius(0), FeatureParameter::Radius(2)],
        "a set without targets has no location"
    );
    let middle = Vec3::new(10.0, 5.0, 5.0);
    for location in &locations {
        let ParameterGeometry::Linear { frame, rate } = location.geometry else {
            panic!("a radius lies on a line");
        };
        let (origin, direction) = (frame.origin(), frame.x());
        assert_eq!(rate, 1.0);
        assert!((origin.z - 5.0).abs() < LINEAR_RESOLUTION, "on the rim of the lid");
        let outwards = origin - middle;
        let edge_middle = origin.x == 10.0 || origin.y == 5.0;
        assert!(edge_middle, "the middle of an edge of the lid: {origin:?}");
        let half = 1.0 / sqrt(2.0);
        assert!((direction.z - half).abs() < LINEAR_RESOLUTION, "{direction:?}");
        let horizontal = Vec3::new(direction.x, direction.y, 0.0);
        assert!((horizontal.length() - half).abs() < LINEAR_RESOLUTION);
        assert!(horizontal.dot(outwards) > 0.0, "away from the material");
    }
}

#[test]
fn a_fillet_with_another_radius_keeps_everything_else() {
    let name = Part::new(std::sync::Arc::new(crate::tests::Collect::default())).new_feature_name(Token::Fillet);
    let set = |radius: f64| FilletSet {
        targets: Vec::new(),
        radius,
    };
    let fillet = FilletFeature::new(name.clone(), vec![set(1.0), set(2.0)], false).with_overflow(Overflow::KeepSurface);
    let changed = fillet.with_radius(3.0);
    assert_eq!(
        changed,
        FilletFeature::new(name, vec![set(3.0), set(3.0)], false).with_overflow(Overflow::KeepSurface)
    );
    assert_eq!(changed.with_radius(1.0).sets()[1].radius, 1.0);
}

#[test]
fn a_fillet_overflows_by_convexity_unless_asked_to_keep_the_edge_or_the_surface() {
    let name = Part::new(std::sync::Arc::new(crate::tests::Collect::default())).new_feature_name(Token::Fillet);
    let sets = vec![FilletSet {
        targets: Vec::new(),
        radius: 1.0,
    }];
    let plain = FilletFeature::new(name, sets, true);
    assert_eq!(plain.overflow(), Overflow::ByConvexity);
    for overflow in [Overflow::KeepEdge, Overflow::KeepEdgeOrFallback, Overflow::KeepSurface] {
        let chosen = plain.clone().with_overflow(overflow);
        assert_eq!(chosen.overflow(), overflow);
        assert_eq!(chosen.with_overflow(Overflow::ByConvexity), plain);
    }
}

#[test]
fn the_overflow_by_convexity_is_the_default_of_the_blend_and_the_others_resolve_every_edge_alike() {
    assert_eq!(Overflow::ByConvexity.policy(), OverflowPolicy::default());
    let edge = Overflow::KeepEdge.policy();
    assert!(edge.cliff && !edge.notch && edge.keep, "{edge:?}");
    let fallback = Overflow::KeepEdgeOrFallback.policy();
    assert!(fallback.cliff && fallback.notch && fallback.keep, "{fallback:?}");
    let surface = Overflow::KeepSurface.policy();
    assert!(!surface.cliff && surface.notch && !surface.keep, "{surface:?}");
}

#[test]
fn the_lid_of_the_block_is_the_same_whatever_the_overflow() {
    // A round of 2 on the block of 20 × 10 × 5 overflows no edge: the choice changes nothing.
    let volumes = [
        Overflow::ByConvexity,
        Overflow::KeepEdge,
        Overflow::KeepEdgeOrFallback,
        Overflow::KeepSurface,
    ]
    .map(|overflow| {
        let mut block = block();
        let lid = face_reference(&block.part, 1, Token::End);
        let name = block.part.new_feature_name(Token::Fillet);
        let sets = vec![FilletSet {
            targets: vec![lid],
            radius: 2.0,
        }];
        let fillet = FilletFeature::new(name, sets, true).with_overflow(overflow);
        let at = block.part.insert(Feature::Fillet(fillet));
        block.part.regenerate(at).expect("the fillet regenerates");
        let faces = block.part.state_after(at).expect("computed").world().faces().live();
        (faces, volume(&block.part, at))
    });
    assert_eq!(volumes[0].0, 10);
    for other in &volumes[1..] {
        assert_eq!(other.0, volumes[0].0);
        assert!((other.1 - volumes[0].1).abs() < LINEAR_RESOLUTION, "{volumes:?}");
    }
}

#[test]
fn a_conic_fillet_takes_its_shoulder_from_rho_and_refuses_one_outside_the_open_range() {
    // The lid of the block of 20 × 10 × 5 rounded with the parabola of r = 2: each of its four edges loses r²/6 instead
    // of the spandrel of the circle, and a shoulder at 0 or 1 is no conic.
    let build = |section: FilletCrossSection| {
        let mut block = block();
        let lid = face_reference(&block.part, 1, Token::End);
        let name = block.part.new_feature_name(Token::Fillet);
        let sets = vec![FilletSet {
            targets: vec![lid],
            radius: 2.0,
        }];
        let fillet = FilletFeature::new(name, sets, true).with_cross_section(section);
        let at = block.part.insert(Feature::Fillet(fillet));
        block.part.regenerate(at).map(|()| volume(&block.part, at))
    };
    let circle = build(FilletCrossSection::Circular).expect("the circle builds");
    let parabola = build(FilletCrossSection::Conic { rho: 0.5 }).expect("the parabola builds");
    assert!(
        parabola > circle,
        "a parabola is fuller than the circle at a right angle: {parabola} {circle}"
    );
    for rho in [0.0, 1.0, -0.5, f64::NAN] {
        let failure = build(FilletCrossSection::Conic { rho }).expect_err("no conic");
        assert!(
            matches!(
                failure.error,
                FeatureError::Parameter(ParameterError::ConicShapeOutOfRange { .. })
            ),
            "{rho}: {:?}",
            failure.error
        );
    }
}

#[test]
fn a_fillet_keeps_its_cross_section_with_another_radius() {
    let name = Part::new(std::sync::Arc::new(crate::tests::Collect::default())).new_feature_name(Token::Fillet);
    let sets = vec![FilletSet {
        targets: Vec::new(),
        radius: 1.0,
    }];
    let plain = FilletFeature::new(name, sets, true);
    assert_eq!(plain.cross_section(), FilletCrossSection::Circular);
    let conic = plain.clone().with_cross_section(FilletCrossSection::Conic { rho: 0.4 });
    assert_eq!(
        conic.with_radius(2.0).cross_section(),
        FilletCrossSection::Conic { rho: 0.4 }
    );
    assert_eq!(conic.with_cross_section(FilletCrossSection::Circular), plain);
}
