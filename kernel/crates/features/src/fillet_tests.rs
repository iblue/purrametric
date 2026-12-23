//! Tests of the fillet feature on the block of the part tests: the lid of the example, a chosen edge that survives a
//! new length, the names of the faces, and the failures of the parameters.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_expression::{Number, NumberKind};
use pm_naming::{EntityKind, Name, NameBody, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, sqrt};

use crate::prelude::*;
use crate::tests::{block, circle, convert, extrude_with, face_reference, sketch_on};
use crate::{
    BasePlane, CURVATURE_SHAPE_MAX, CURVATURE_SHAPE_MIN, ControlPlace, DEFAULT_CURVATURE_SHAPE, EndCondition,
    ExtrudeExtent, Feature, FeatureError, FeatureParameter, FilletControl, FilletCrossSection, FilletFeature,
    FilletSet, OperationError, Overflow, ParameterError, ParameterGeometry, Part, PlaneChoice, ReferenceError,
    SizeKind, Transition,
};
use pm_geometry::{BallCurve, BallSize, BlendSection, Curve, Law, Surface, curvature_spring_ratio};
use pm_operations::OverflowPolicy;
use pm_sketch::EntityGeometry;

/// The area (1 − π/4)·r² a blend of radius `r` takes from the cross section of a right-angled edge.
fn spandrel(r: f64) -> f64 {
    (1.0 - PI / 4.0) * r * r
}

/// Inserts a fillet with `sets` (references and radius) at the marker and regenerates it; returns its index.
fn fillet(part: &mut Part, sets: Vec<(Vec<Reference>, f64)>) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Fillet);
    let sets = sets
        .into_iter()
        .map(|(targets, radius)| FilletSet {
            targets,
            size: radius,
            controls: Vec::new(),
        })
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
            size: 1.0,
            controls: Vec::new(),
        },
        FilletSet {
            targets: Vec::new(),
            size: 2.0,
            controls: Vec::new(),
        },
        FilletSet {
            targets: vec![lid],
            size: 3.0,
            controls: Vec::new(),
        },
    ];
    let feature = Feature::Fillet(FilletFeature::new(name, sets, true));
    let input = block.part.state_after(1).expect("computed");
    let locations = feature.parameter_locations(input).expect("the targets resolve");
    let parameters: Vec<FeatureParameter> = locations.iter().map(|l| l.parameter).collect();
    assert_eq!(
        parameters,
        [FeatureParameter::Size(0), FeatureParameter::Size(2)],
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
        size: radius,
        controls: Vec::new(),
    };
    let fillet = FilletFeature::new(name.clone(), vec![set(1.0), set(2.0)], false).with_overflow(Overflow::KeepSurface);
    let changed = fillet.with_size(3.0);
    assert_eq!(
        changed,
        FilletFeature::new(name, vec![set(3.0), set(3.0)], false).with_overflow(Overflow::KeepSurface)
    );
    assert_eq!(changed.with_size(1.0).sets()[1].size, 1.0);
}

#[test]
fn a_fillet_overflows_by_convexity_unless_asked_to_keep_the_edge_or_the_surface() {
    let name = Part::new(std::sync::Arc::new(crate::tests::Collect::default())).new_feature_name(Token::Fillet);
    let sets = vec![FilletSet {
        targets: Vec::new(),
        size: 1.0,
        controls: Vec::new(),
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
            size: 2.0,
            controls: Vec::new(),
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
            size: 2.0,
            controls: Vec::new(),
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

/// The block of 20 × 10 × 5 with one edge of its lid rounded by a conic of radius `radius` with its shoulder at `rho`,
/// and the face at an end of that edge, which the conic bounds: the part, the index of the fillet and the face.
fn block_with_a_conic_edge(radius: f64, rho: f64) -> (Part, usize, Reference) {
    let mut part = block().part;
    let edge = edge_reference(&part, 1, Token::End, Token::Side);
    let name = part.new_feature_name(Token::Fillet);
    let sets = vec![FilletSet {
        targets: vec![edge],
        size: radius,
        controls: Vec::new(),
    }];
    let fillet = FilletFeature::new(name, sets, true).with_cross_section(FilletCrossSection::Conic { rho });
    let at = part.insert(Feature::Fillet(fillet));
    part.regenerate(at).expect("the fillet regenerates");
    let state = part.state_after(at).expect("computed");
    let face = state
        .world()
        .faces()
        .iter()
        .map(|(id, _)| state.world().face(id))
        .find(|f| {
            matches!(f.surface(), Surface::Plane(_))
                && f.edges()
                    .any(|e| matches!(e.curve(), Curve::Nurbs(n) if n.is_rational()))
        })
        .map(|f| f.name().clone())
        .expect("a planar face at the end of the round, which a curve with weights bounds");
    let face = Reference::new(state, face).expect("the face exists");
    (part, at, face)
}

#[test]
fn a_face_bounded_by_a_conic_edge_converts_into_a_region_with_its_area() {
    // The end face of 10 × 5 less the corner between the two sides and the conic: of a triangle of legs r the conic
    // with the shoulder at rho leaves the triangle less the segment between the conic and its chord.
    let radius = 2.0;
    for rho in [0.3, 0.5, 0.75] {
        let (mut part, _, face) = block_with_a_conic_edge(radius, rho);
        let at = sketch_on(&mut part, PlaneChoice::On(face.clone()), &[convert(vec![face], false)]);
        let state = part.state_after(at).expect("computed");
        let entry = state.sketches().last().expect("the sketch");
        let conics = entry.sketch.entities().filter(
            |(_, e)| matches!(&e.geometry, EntityGeometry::FixedCurve(f) if matches!(&*f.curve, Curve::Nurbs(n) if n.is_rational())),
        );
        assert_eq!(conics.count(), 1, "the conic comes as it is, with its weights");
        assert_eq!(
            entry.regions.len(),
            1,
            "rho {rho}: the outline of the face bounds one region"
        );
        // Against the face itself, whose area the analysis integrates over its surface.
        let extruded = extrude_with(&mut part, at, ExtrudeExtent::OneSide(EndCondition::Blind(3.0)), false)
            .expect("the region extrudes");
        let state = part.state_after(extruded).expect("computed");
        let prism = *state.bodies().last().expect("the prism");
        let volume = state
            .world()
            .body(prism)
            .mass_properties(LINEAR_RESOLUTION)
            .expect("converges")
            .volume;
        // The weight of the middle control point, and the segment of the conic over its chord by Simpson's rule.
        let weight = rho / (1.0 - rho);
        let steps = 2000;
        let part_of = |t: f64| {
            let d = (1.0 - t) * (1.0 - t) + 2.0 * weight * t * (1.0 - t) + t * t;
            weight * t * t / (d * d)
        };
        let h = 1.0 / f64::from(steps);
        let sum: f64 = (0..=steps)
            .map(|i| {
                let factor = if i == 0 || i == steps {
                    1.0
                } else if i % 2 == 0 {
                    2.0
                } else {
                    4.0
                };
                factor * part_of(f64::from(i) * h)
            })
            .sum();
        let segment = radius * radius * sum * h / 3.0;
        let expected = 50.0 - (radius * radius / 2.0 - segment);
        assert!(
            (volume - 3.0 * expected).abs() < 1e-6,
            "rho {rho}: {volume} against {}",
            3.0 * expected
        );
    }
}

#[test]
fn a_fillet_keeps_its_cross_section_with_another_radius() {
    let name = Part::new(std::sync::Arc::new(crate::tests::Collect::default())).new_feature_name(Token::Fillet);
    let sets = vec![FilletSet {
        targets: Vec::new(),
        size: 1.0,
        controls: Vec::new(),
    }];
    let plain = FilletFeature::new(name, sets, true);
    assert_eq!(plain.cross_section(), FilletCrossSection::Circular);
    let conic = plain.clone().with_cross_section(FilletCrossSection::Conic { rho: 0.4 });
    assert_eq!(
        conic.with_size(2.0).cross_section(),
        FilletCrossSection::Conic { rho: 0.4 }
    );
    assert_eq!(conic.with_cross_section(FilletCrossSection::Circular), plain);
}

/// The references to the edge of the block's top at y = 0 and to its vertices at x = 0 and x = 20, in the state after
/// `at`.
fn top_edge_and_its_vertices(part: &Part, at: usize) -> (Reference, [Reference; 2]) {
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let edge = world
        .edges()
        .iter()
        .map(|(id, _)| world.edge(id))
        .find(|e| {
            let on = |v: Option<pm_topology::VertexRef<'_>>, p: Vec3| v.is_some_and(|v| v.point().dist(p) < 1e-9);
            let (a, b) = (Vec3::new(0.0, 0.0, 5.0), Vec3::new(20.0, 0.0, 5.0));
            (on(e.start(), a) && on(e.end(), b)) || (on(e.start(), b) && on(e.end(), a))
        })
        .expect("the top edge at y = 0");
    let vertex = |p: Vec3| {
        let v = [edge.start(), edge.end()]
            .into_iter()
            .flatten()
            .find(|v| v.point().dist(p) < 1e-9)
            .expect("an end of the edge");
        Reference::new(state, v.name().expect("named").clone()).expect("the vertex exists")
    };
    (
        Reference::new(state, edge.name().expect("named").clone()).expect("the edge exists"),
        [vertex(Vec3::new(0.0, 0.0, 5.0)), vertex(Vec3::new(20.0, 0.0, 5.0))],
    )
}

/// Inserts a fillet of the top edge at y = 0 with radius 1 and `controls`, by `transition`, and regenerates it.
fn variable(
    part: &mut Part,
    controls: impl FnOnce(&Reference, &[Reference; 2]) -> Vec<FilletControl>,
    transition: Transition,
) -> (usize, Result<(), FeatureError>) {
    insert_top_edge_fillet(
        part,
        SizeKind::Radius,
        FilletCrossSection::Circular,
        transition,
        controls,
    )
}

/// A Fillet on the upper Edge, with controls located by the Edge and its two Vertices.
fn insert_top_edge_fillet(
    part: &mut Part,
    kind: SizeKind,
    section: FilletCrossSection,
    transition: Transition,
    controls: impl FnOnce(&Reference, &[Reference; 2]) -> Vec<FilletControl>,
) -> (usize, Result<(), FeatureError>) {
    let (edge, vertices) = top_edge_and_its_vertices(part, 1);
    let set = FilletSet {
        targets: vec![edge.clone()],
        size: 1.0,
        controls: controls(&edge, &vertices),
    };
    let name = part.new_feature_name(Token::Fillet);
    let feature = FilletFeature::new(name, vec![set], true)
        .with_size_kind(kind)
        .with_cross_section(section)
        .with_transition(transition);
    let at = part.insert(Feature::Fillet(feature));
    let result = part.regenerate(at).map_err(|f| f.error);
    (at, result)
}

/// A control at `place` with the size `size`.
fn control(place: ControlPlace, size: f64) -> FilletControl {
    FilletControl {
        place,
        size: Some(size),
        rho: None,
    }
}

#[test]
fn a_radius_from_one_vertex_to_the_other_removes_the_integral_of_its_spandrel() {
    // The cross sections lie in the planes across the edge: the removed volume is the integral of (1 − π/4)·r² over
    // the edge of 20, with r from 1 to 2: straight (1 − π/4)·20·(1 + 2 + 4)/3, smooth (1 − π/4)·20·(1 + 1 + 13/35).
    for (transition, integral) in [
        (Transition::Straight, 7.0 / 3.0),
        (Transition::Smooth, 2.0 + 13.0 / 35.0),
    ] {
        // A right angle has chord width √2 times the radius.
        for (kind, factor) in [
            (SizeKind::Radius, 1.0),
            (SizeKind::ChordWidth, std::f64::consts::SQRT_2),
        ] {
            let mut block = block();
            let (at, result) = insert_top_edge_fillet(
                &mut block.part,
                kind,
                FilletCrossSection::Circular,
                transition,
                |_, [a, b]| {
                    vec![
                        control(ControlPlace::Vertex(a.clone()), factor),
                        control(ControlPlace::Vertex(b.clone()), 2.0 * factor),
                    ]
                },
            );
            result.expect("the variable fillet regenerates");
            let removed = 1000.0 - volume(&block.part, at);
            assert!(
                (removed - spandrel(1.0) * 20.0 * integral).abs() < 1e-6,
                "{kind:?} {transition:?} {removed}"
            );
        }
    }
}

#[test]
fn equal_values_at_both_vertices_are_the_constant_fillet() {
    let mut block = block();
    let (at, result) = variable(
        &mut block.part,
        |_, [a, b]| {
            vec![
                control(ControlPlace::Vertex(a.clone()), 1.5),
                control(ControlPlace::Vertex(b.clone()), 1.5),
            ]
        },
        Transition::Straight,
    );
    result.expect("the constant course regenerates");
    let mut constant = self::block();
    let (edge, _) = top_edge_and_its_vertices(&constant.part, 1);
    let plain = fillet(&mut constant.part, vec![(vec![edge], 1.5)]).expect("the constant fillet regenerates");
    assert!((volume(&block.part, at) - volume(&constant.part, plain)).abs() < 1e-9);
}

#[test]
fn a_place_inside_the_edge_splits_its_band_at_the_fraction() {
    let mut block = block();
    let (at, result) = variable(
        &mut block.part,
        |edge, [a, b]| {
            vec![
                control(ControlPlace::Vertex(a.clone()), 1.0),
                control(
                    ControlPlace::Along {
                        edge: edge.clone(),
                        from: Some(a.clone()),
                        fraction: 0.5,
                    },
                    2.0,
                ),
                control(ControlPlace::Vertex(b.clone()), 1.0),
            ]
        },
        Transition::Straight,
    );
    result.expect("regenerates");
    let state = block.part.state_after(at).expect("computed");
    // The block's 6 faces and two faces of the band.
    assert_eq!(state.world().faces().live(), 8);
    // Two halves of the straight course from 1 to 2 over 10 remove what the course over 20 removes.
    let removed = 1000.0 - volume(&block.part, at);
    assert!((removed - spandrel(1.0) * 20.0 * 7.0 / 3.0).abs() < 1e-6, "{removed}");
    // The markers: both vertices and the place inside, each with its control and the radius there.
    let feature = &block.part.features()[at];
    let input = block.part.state_before(at).expect("computed");
    let mut markers = feature
        .fillet_markers(input, &block.part.features()[..at])
        .expect("placed")
        .expect("a fillet");
    markers.sort_by(|a, b| a.point.x.total_cmp(&b.point.x));
    let seen: Vec<(f64, Option<usize>, f64)> = markers.iter().map(|m| (m.point.x, m.control, m.size)).collect();
    assert_eq!(seen.len(), 3, "{seen:?}");
    for ((x, control, size), (want_x, want_control, want_size)) in
        seen.iter()
            .zip([(0.0, Some(0), 1.0), (10.0, Some(1), 2.0), (20.0, Some(2), 1.0)])
    {
        assert!(
            (x - want_x).abs() < 1e-9 && *control == want_control && (size - want_size).abs() < 1e-12,
            "{seen:?}"
        );
    }
}

#[test]
fn the_values_of_the_controls_are_checked_before_anything_is_resolved() {
    let fails = |controls: Vec<FilletControl>, conic: bool| {
        let mut block = block();
        let (edge, _) = top_edge_and_its_vertices(&block.part, 1);
        let set = FilletSet {
            targets: vec![edge],
            size: 1.0,
            controls,
        };
        let name = block.part.new_feature_name(Token::Fillet);
        let mut feature = FilletFeature::new(name, vec![set], true);
        if conic {
            feature = feature.with_cross_section(FilletCrossSection::Conic { rho: 0.5 });
        }
        let at = block.part.insert(Feature::Fillet(feature));
        block.part.regenerate(at).map_err(|f| f.error).expect_err("fails")
    };
    let (_, [a, _]) = top_edge_and_its_vertices(&block().part, 1);
    let vertex = ControlPlace::Vertex(a.clone());
    let empty = FilletControl {
        place: vertex.clone(),
        size: None,
        rho: None,
    };
    assert!(matches!(
        fails(vec![empty], false),
        FeatureError::Parameter(ParameterError::ControlWithoutValue { set: 0, control: 0 })
    ));
    assert!(matches!(
        fails(vec![control(vertex.clone(), -1.0)], false),
        FeatureError::Parameter(ParameterError::LengthNegative { .. })
    ));
    let bad_rho = FilletControl {
        place: vertex.clone(),
        size: None,
        rho: Some(1.0),
    };
    assert!(matches!(
        fails(vec![bad_rho], true),
        FeatureError::Parameter(ParameterError::ConicShapeOutOfRange { .. })
    ));
    let (edge, _) = top_edge_and_its_vertices(&block().part, 1);
    // From a vertex the share lies in (0, 1); without one, on a ring, in [0, 1).
    for (from, fraction) in [
        (Some(&a), 0.0),
        (Some(&a), 1.0),
        (Some(&a), f64::NAN),
        (None, -0.25),
        (None, 1.0),
        (None, f64::NAN),
    ] {
        let along = ControlPlace::Along {
            edge: edge.clone(),
            from: from.cloned(),
            fraction,
        };
        assert!(matches!(
            fails(vec![control(along, 1.0)], false),
            FeatureError::Parameter(ParameterError::ControlFractionOutOfRange { .. })
        ));
    }
    assert!(matches!(
        fails(vec![control(vertex.clone(), 1.0), control(vertex, 2.0)], false),
        FeatureError::Parameter(ParameterError::ControlsCoincide { set: 0, .. })
    ));
}

#[test]
fn a_ring_takes_control_places_from_the_start_of_its_range_and_its_course_goes_on_around() {
    // The top rim of a cylinder of radius 10, a ring: the radius 1 at the start of its range (the fraction 0) and 3
    // half a turn further. Every cross section lies in a plane through the axis, where the spandrel of radius r has
    // the area k·r², k = 1 − π/4, and its centroid at R − r + r / (6k) from the axis: it removes k·R·r² + (1/6 − k)·r³
    // per radian (Pappus). Over half a turn π on which r runs straight from 1 to 3, ∫r² = π·(1 + 3 + 9)/3 and
    // ∫r³ = π·(1 + 3)·(1 + 9)/4; the course goes on around from 3 back to 1 over the other half.
    let mut part = Part::new(std::sync::Arc::new(crate::tests::Collect::default()));
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 10.0));
    let cylinder = extrude_with(
        &mut part,
        sketch,
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
        false,
    )
    .expect("a cylinder");
    let before = volume(&part, cylinder);
    let rim = edge_reference(&part, cylinder, Token::Side, Token::End);
    let at = |fraction: f64, size: f64| {
        let place = ControlPlace::Along {
            edge: rim.clone(),
            from: None,
            fraction,
        };
        control(place, size)
    };
    let set = FilletSet {
        targets: vec![rim.clone()],
        size: 1.0,
        controls: vec![at(0.0, 1.0), at(0.5, 3.0)],
    };
    let name = part.new_feature_name(Token::Fillet);
    let feature = FilletFeature::new(name, vec![set], true);
    let index = part.insert(Feature::Fillet(feature));
    part.regenerate(index)
        .map_err(|f| f.error)
        .expect("the ring regenerates");
    let k = 1.0 - PI / 4.0;
    let half = k * 10.0 * PI * 13.0 / 3.0 + (1.0 / 6.0 - k) * PI * 4.0 * 10.0 / 4.0;
    let removed = before - volume(&part, index);
    // The surface of a varying band is fitted within the linear resolution: the volume within that times the area of
    // the band, 2π·10 around by an arc of about π/2·2 across.
    let band = 2.0 * PI * 10.0 * PI;
    assert!(
        (removed - 2.0 * half).abs() < band * LINEAR_RESOLUTION,
        "{removed} against {}",
        2.0 * half
    );
}

#[test]
fn a_control_off_the_run_is_named_by_its_vertex() {
    let mut block = block();
    let state = block.part.state_after(1).expect("computed");
    // A vertex of the block that is no end of the top edge.
    let far = state
        .world()
        .vertices()
        .iter()
        .find(|(_, v)| v.point().dist(Vec3::new(0.0, 10.0, 0.0)) < 1e-9)
        .map(|(_, v)| Reference::new(state, v.name().expect("named").clone()).expect("exists"))
        .expect("the vertex");
    let (_, result) = variable(
        &mut block.part,
        |_, [a, _]| {
            vec![
                control(ControlPlace::Vertex(a.clone()), 1.0),
                control(ControlPlace::Vertex(far.clone()), 2.0),
            ]
        },
        Transition::Straight,
    );
    let Err(FeatureError::Operation(crate::OperationFailure { objects, .. })) = result else {
        panic!("the blend fails: {result:?}");
    };
    assert_eq!(objects, vec![far.name().clone()]);
}

#[test]
fn a_fillet_lists_and_sets_the_numbers_of_its_controls() {
    // A control at a vertex with a radius, and one inside the edge with a rho only: on a circle the rho is no number,
    // on a conic it is a share, as the fraction is.
    let (edge, [a, _]) = top_edge_and_its_vertices(&block().part, 1);
    let set = FilletSet {
        targets: vec![edge.clone()],
        size: 1.0,
        controls: vec![
            control(ControlPlace::Vertex(a.clone()), 2.0),
            FilletControl {
                place: ControlPlace::Along {
                    edge,
                    from: Some(a),
                    fraction: 0.25,
                },
                size: None,
                rho: Some(0.3),
            },
        ],
    };
    let name = Name::numbered(None, Token::Fillet, 1);
    let circle = Feature::Fillet(FilletFeature::new(name, vec![set], true));
    assert_eq!(
        circle.parameters(),
        [
            (FeatureParameter::Size(0), NumberKind::Length, Number::Real(1.0)),
            (
                FeatureParameter::ControlSize(0, 0),
                NumberKind::Length,
                Number::Real(2.0)
            ),
            (
                FeatureParameter::ControlFraction(0, 1),
                NumberKind::Percent,
                Number::Real(0.25)
            ),
        ]
    );
    let Feature::Fillet(f) = &circle else {
        panic!("a fillet");
    };
    let conic = Feature::Fillet(f.clone().with_cross_section(FilletCrossSection::Conic { rho: 0.5 }));
    let numbers: Vec<FeatureParameter> = conic.parameters().into_iter().map(|(p, _, _)| p).collect();
    assert_eq!(
        numbers,
        [
            FeatureParameter::Size(0),
            FeatureParameter::ControlSize(0, 0),
            FeatureParameter::ControlRho(0, 1),
            FeatureParameter::ControlFraction(0, 1),
            FeatureParameter::ConicShape,
        ]
    );
    let changed = conic
        .with_number(FeatureParameter::ControlFraction(0, 1), Number::Real(0.75))
        .with_number(FeatureParameter::ControlRho(0, 1), Number::Real(0.4));
    assert_eq!(changed.number(FeatureParameter::ControlSize(0, 1)), None);
    assert_eq!(changed.number(FeatureParameter::ControlFraction(0, 0)), None);
    let Feature::Fillet(f) = &changed else {
        panic!("a fillet");
    };
    assert!(matches!(
        f.sets()[0].controls[1].place,
        ControlPlace::Along { fraction: 0.75, .. }
    ));
    assert_eq!(f.sets()[0].controls[1].rho, Some(0.4));
}

#[test]
fn a_place_inside_the_edge_splits_it_whatever_the_values_and_one_value_throughout_is_one_face() {
    // Values on one line, 1, 1.5 and 2, still split the band at the place; the same value at all three places gives
    // the one face of the constant fillet.
    for (values, faces) in [([1.0, 1.5, 2.0], 8), ([1.5, 1.5, 1.5], 7)] {
        let mut block = block();
        let (at, result) = variable(
            &mut block.part,
            |edge, [a, b]| {
                let inside = ControlPlace::Along {
                    edge: edge.clone(),
                    from: Some(a.clone()),
                    fraction: 0.5,
                };
                vec![
                    control(ControlPlace::Vertex(a.clone()), values[0]),
                    control(inside, values[1]),
                    control(ControlPlace::Vertex(b.clone()), values[2]),
                ]
            },
            Transition::Straight,
        );
        result.expect("regenerates");
        let state = block.part.state_after(at).expect("computed");
        assert_eq!(state.world().faces().live(), faces, "{values:?}");
    }
}

#[test]
fn the_ball_of_a_curvature_section_by_its_radius_is_the_spring_ball_and_every_other_size_is_the_ball_itself() {
    let curvature = FilletCrossSection::Curvature { shape: 0.5, g3: false };
    assert_eq!(curvature.ball_scale(SizeKind::Radius), curvature_spring_ratio(0.5));
    for section in [
        FilletCrossSection::Circular,
        FilletCrossSection::Conic { rho: 0.3 },
        curvature,
    ] {
        assert_eq!(section.ball_scale(SizeKind::ChordWidth), 1.0, "{section:?}");
    }
    assert_eq!(FilletCrossSection::Circular.ball_scale(SizeKind::Radius), 1.0);
    assert_eq!(FilletCrossSection::Conic { rho: 0.3 }.ball_scale(SizeKind::Radius), 1.0);
    // The section of the blend: the spring ball by the radius, the width itself by the chord width.
    let q = curvature_spring_ratio(0.3);
    let section = FilletCrossSection::Curvature { shape: 0.3, g3: true };
    assert_eq!(
        section.section(SizeKind::Radius, 2.0).expect("in range"),
        BlendSection::Ball {
            size: BallSize::Radius(Law::Constant(2.0 * q)),
            curve: BallCurve::Curvature { shape: 0.3, g3: true },
        }
    );
    assert_eq!(
        section.section(SizeKind::ChordWidth, 2.0).expect("in range"),
        BlendSection::Ball {
            size: BallSize::Width(Law::Constant(2.0)),
            curve: BallCurve::Curvature { shape: 0.3, g3: true },
        }
    );
}

#[test]
fn a_curvature_section_takes_its_shape_from_its_whole_range_and_refuses_one_outside() {
    for shape in [CURVATURE_SHAPE_MIN, DEFAULT_CURVATURE_SHAPE, CURVATURE_SHAPE_MAX] {
        let section = FilletCrossSection::Curvature { shape, g3: false };
        assert!(section.section(SizeKind::Radius, 1.0).is_ok(), "{shape}");
    }
    for shape in [0.0, CURVATURE_SHAPE_MIN / 2.0, 1.5, -0.5, f64::NAN] {
        let section = FilletCrossSection::Curvature { shape, g3: false };
        assert!(
            matches!(
                section.section(SizeKind::Radius, 1.0),
                Err(ParameterError::CurvatureShapeOutOfRange { .. })
            ),
            "{shape}"
        );
    }
}

/// Inserts a fillet of the top edge of the block at y = 0 with the size 1 measured as `kind`, the cross section
/// `section` and `controls`, and regenerates it.
fn top_edge_fillet(
    part: &mut Part,
    kind: SizeKind,
    section: FilletCrossSection,
    controls: impl FnOnce(&[Reference; 2]) -> Vec<FilletControl>,
) -> (usize, Result<(), FeatureError>) {
    insert_top_edge_fillet(part, kind, section, Transition::default(), |_, vertices| {
        controls(vertices)
    })
}

#[test]
fn the_controls_of_a_curvature_fillet_scale_to_its_spring_ball_as_its_size_does() {
    // The size 1 at both vertices is the constant fillet of the size 1: the controls are sizes of the feature, the
    // radius of the middle at a right angle, as the size of the set is.
    let curvature = FilletCrossSection::Curvature { shape: 0.5, g3: false };
    let mut constant = block();
    let (at, result) = top_edge_fillet(&mut constant.part, SizeKind::Radius, curvature, |_| Vec::new());
    result.expect("the constant curvature fillet regenerates");
    let constant = volume(&constant.part, at);
    let mut controlled = block();
    let (at, result) = top_edge_fillet(&mut controlled.part, SizeKind::Radius, curvature, |[a, b]| {
        vec![
            control(ControlPlace::Vertex(a.clone()), 1.0),
            control(ControlPlace::Vertex(b.clone()), 1.0),
        ]
    });
    result.expect("the curvature fillet with controls regenerates");
    assert!((volume(&controlled.part, at) - constant).abs() < 1e-6);
    // Its springs lie farther out than the contacts of the circle of the same radius: it takes more.
    let mut circle = block();
    let (at, result) = top_edge_fillet(&mut circle.part, SizeKind::Radius, FilletCrossSection::Circular, |_| {
        Vec::new()
    });
    result.expect("the circular fillet regenerates");
    assert!(constant < volume(&circle.part, at), "{constant}");
}

#[test]
fn the_springs_of_a_curvature_fillet_lie_at_its_spring_ball_from_the_middle_of_its_first_edge() {
    // At the right angle of the block the contacts of the spring ball lie its radius r · q(shape) from the edge.
    let mut block = block();
    let curvature = FilletCrossSection::Curvature { shape: 0.5, g3: false };
    let (at, result) = top_edge_fillet(&mut block.part, SizeKind::Radius, curvature, |_| Vec::new());
    result.expect("regenerates");
    let features = block.part.features();
    let input = block.part.state_before(at).expect("computed");
    let springs = features[at]
        .fillet_springs(input, &features[..at])
        .expect("measured")
        .expect("a fillet");
    assert_eq!(springs.len(), 1);
    assert_eq!(springs[0].set, 0);
    assert!(
        (springs[0].distance - curvature_spring_ratio(0.5)).abs() < 1e-9,
        "{springs:?}"
    );
    assert!((springs[0].angle - PI / 2.0).abs() < 1e-9, "{springs:?}");
    // A circle has no springs to show, nor a chord width, which says itself how far apart they lie; another feature
    // has none at all.
    for (kind, section) in [
        (SizeKind::Radius, FilletCrossSection::Circular),
        (SizeKind::ChordWidth, curvature),
    ] {
        let mut other = crate::tests::block();
        let (at, result) = top_edge_fillet(&mut other.part, kind, section, |_| Vec::new());
        result.expect("regenerates");
        let features = other.part.features();
        let input = other.part.state_before(at).expect("computed");
        let springs = features[at].fillet_springs(input, &features[..at]).expect("measured");
        assert_eq!(springs, Some(Vec::new()), "{kind:?} {section:?}");
    }
    let input = block.part.state_before(1).expect("computed");
    assert_eq!(
        features[1].fillet_springs(input, &features[..1]).expect("no fillet"),
        None
    );
}

#[test]
fn a_curvature_fillet_lists_and_sets_its_shape() {
    let name = Name::numbered(None, Token::Fillet, 1);
    let set = FilletSet {
        targets: Vec::new(),
        size: 1.0,
        controls: Vec::new(),
    };
    let curvature = FilletCrossSection::Curvature { shape: 0.5, g3: true };
    let fillet = Feature::Fillet(FilletFeature::new(name, vec![set], true).with_cross_section(curvature));
    assert_eq!(
        fillet.parameters(),
        [
            (FeatureParameter::Size(0), NumberKind::Length, Number::Real(1.0)),
            (FeatureParameter::CurvatureShape, NumberKind::Percent, Number::Real(0.5)),
        ]
    );
    let changed = fillet.with_number(FeatureParameter::CurvatureShape, Number::Real(0.25));
    let Feature::Fillet(f) = &changed else {
        panic!("a fillet");
    };
    assert_eq!(
        f.cross_section(),
        FilletCrossSection::Curvature { shape: 0.25, g3: true }
    );
    assert_eq!(changed.number(FeatureParameter::ConicShape), None);
}

#[test]
fn the_markers_show_the_size_as_the_fillet_measures_it_and_the_rho_of_a_conic() {
    // The blend rolls the spring ball of a curvature section; its markers show the radius of the middle as typed. A
    // conic shows its rho at each place as well, a circle none. Markers precede the build, so the unsupported
    // varying conic retains its markers too.
    let markers = |section: FilletCrossSection, rhos: [Option<f64>; 2]| {
        let mut block = block();
        let (at, result) = top_edge_fillet(&mut block.part, SizeKind::Radius, section, |[a, b]| {
            [(a, 1.0, rhos[0]), (b, 2.0, rhos[1])]
                .into_iter()
                .map(|(place, size, rho)| FilletControl {
                    place: ControlPlace::Vertex(place.clone()),
                    size: Some(size),
                    rho,
                })
                .collect()
        });
        let features = block.part.features();
        let input = block.part.state_before(at).expect("computed");
        let mut markers = features[at]
            .fillet_markers(input, &features[..at])
            .expect("placed")
            .expect("a fillet");
        markers.sort_by(|a, b| a.point.x.total_cmp(&b.point.x));
        (markers.iter().map(|m| (m.size, m.rho)).collect::<Vec<_>>(), result)
    };
    let unsupported = |built: Result<(), FeatureError>| {
        let error = built.expect_err("the varying profile has no Surface");
        assert!(
            matches!(&error, FeatureError::Operation(failure) if matches!(&failure.error, OperationError::Blend(e) if matches!(**e, pm_operations::BlendError::Unsupported(pm_operations::BlendUnsupported::Surface(_))))),
            "{error:?}"
        );
    };
    let (curvature, built) = markers(FilletCrossSection::Curvature { shape: 0.5, g3: false }, [None; 2]);
    built.expect("the fitted G2 band regenerates with both end controls");
    assert_eq!(curvature.len(), 2, "{curvature:?}");
    for ((size, rho), want) in curvature.iter().zip([1.0, 2.0]) {
        assert!((size - want).abs() < 1e-12 && rho.is_none(), "{curvature:?}");
    }
    let (conic, built) = markers(FilletCrossSection::Conic { rho: 0.5 }, [Some(0.3), Some(0.6)]);
    unsupported(built);
    assert_eq!(conic, [(1.0, Some(0.3)), (2.0, Some(0.6))]);
    let (circle, built) = markers(FilletCrossSection::Circular, [None; 2]);
    built.expect("the circular fillet regenerates");
    assert_eq!(circle, [(1.0, None), (2.0, None)]);
}
