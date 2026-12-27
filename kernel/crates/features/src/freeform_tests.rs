//! Tests of the Freeform feature over the part: the top of a block rebuilt with the names that stay, its entries and
//! their warnings, and the failures a user can cause.

use std::collections::BTreeSet;
use std::f64::consts::FRAC_PI_3;
use std::sync::Arc;

use pm_geometric_algorithms::{EditLayer, Evening, NetSpace};
use pm_geometry::{Continuity, JOINT_LIMITS, Surface, SurfaceEval};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{MAX_LOCAL_TOL, Vec2, Vec3, cos, sin};
use pm_operations::{FreeformError, FreeformSpace, TargetPart};
use pm_sketch::{ArcEntity, EntityGeometry, LineEntity, SketchEdit};
use pm_topology::BodyKind;

use crate::reference::{FeaturesReference, Need};
use crate::split_line_tests::{faces_of_solid, split_line};
use crate::surface_sketch_tests::{line_edits, middle_of, surface_sketch};
use crate::tests::{
    Collect, block, created, extrude, face_reference, failure, rectangle, region_reference, sketch_feature, sketch_on,
    top,
};
use crate::{
    BasePlane, Coordinate, Feature, FeatureError, FeatureParameter, FeatureWarning, FilletFeature, FilletSet,
    FreeformCondition, FreeformEntry, FreeformFeature, FreeformFrame, FreeformLayer, FreeformMotion,
    FreeformParameters, FreeformStroke, FreeformTarget, FreeformTransform, Located, OperationError, ParameterError,
    Part, PlaneChoice, State,
};

/// A space of `degree` and `spans` in both directions.
fn space(degree: usize, spans: usize) -> NetSpace {
    NetSpace {
        degree: [degree; 2],
        spans: [spans; 2],
    }
}

/// An enabled entry in `space` that moves `points` by `offset` in the axes of the world, without falloff or mirror.
fn entry(space: NetSpace, points: Vec<[usize; 2]>, offset: Vec3) -> FreeformEntry {
    FreeformEntry {
        face: 0,
        space,
        points,
        frame: FreeformFrame::World,
        offset,
        radius: 0.0,
        symmetric: None,
        enabled: true,
    }
}

/// A turn of `points` of the first Face by `angle` about the third axis of the world through their middle.
fn turn(space: NetSpace, points: Vec<[usize; 2]>, angle: f64) -> FreeformTransform {
    FreeformTransform {
        face: 0,
        space,
        at: points.first().copied().unwrap_or([0, 0]),
        points,
        frame: FreeformFrame::World,
        centre: None,
        radius: 0.0,
        motion: FreeformMotion::Turn {
            axis: Coordinate::Z,
            angle,
        },
    }
}

/// The block of the tests with a Freeform of `faces` (roles of the faces of the extrusion) in `net` with `edges` and
/// `edits` inserted after it, not regenerated; returns the part and the index of the Freeform.
fn freeform(
    faces: &[Token],
    net: impl Into<FreeformSpace>,
    edges: Vec<FreeformCondition>,
    edits: Vec<FreeformEntry>,
) -> (Part, usize) {
    let mut part = block().part;
    let faces = faces.iter().map(|&role| face_reference(&part, 1, role)).collect();
    let name = part.new_feature_name(Token::Freeform);
    let parameters = FreeformParameters {
        edges,
        edits,
        ..FreeformParameters::new(faces, net)
    };
    let at = part.insert(Feature::Freeform(FreeformFeature::new(name, parameters)));
    (part, at)
}

/// The names of every Face, Edge and Vertex of the state, sorted.
fn names(state: &State) -> Vec<Name> {
    let world = state.world();
    let mut names: Vec<Name> = world.faces().iter().map(|(_, f)| f.name().clone()).collect();
    names.extend(world.edges().iter().filter_map(|(_, e)| e.name().cloned()));
    names.extend(world.vertices().iter().filter_map(|(_, v)| v.name().cloned()));
    names.sort();
    names
}

/// The highest point of the net of the top of the block, at the middle of the square.
fn middle_of_top(state: &State) -> f64 {
    let world = state.world();
    let top = world
        .faces()
        .iter()
        .find(|(_, f)| matches!(f.surface(), Surface::Nurbs(_)))
        .map(|(id, _)| id)
        .expect("a rebuilt face");
    world.face(top).surface().eval(0.5, 0.5).z
}

#[test]
fn the_top_of_a_block_is_rebuilt_in_its_plane_and_every_name_stays() {
    let (mut part, at) = freeform(&[Token::End], space(5, 1), Vec::new(), Vec::new());
    part.regenerate(at).expect("the top rebuilt");
    let (before, after) = (
        part.state_after(at - 1).expect("computed"),
        part.state_after(at).expect("computed"),
    );
    assert_eq!(names(before), names(after));
    assert!((middle_of_top(after) - 5.0).abs() < 1e-12);
    assert!((top(after) - 5.0).abs() < 1e-12);
    assert!(part.warnings(at).is_empty());
    // The report of the feature in the state it made, none in the one before: its Edges are sharp, G0 by default, and
    // its frames are the plane's.
    assert!(before.freeform().is_none());
    let report = after.freeform().expect("a Freeform reports");
    let face = &report.report.faces[0];
    assert_eq!(face.edges.len(), 4);
    assert!(face.edges.iter().all(|e| e.used == Some(Continuity::G0)));
    assert_eq!(report.frames[0].len(), 36);
    assert!(
        report.frames[0]
            .iter()
            .all(|[_, _, normal]| normal.coincides(Vec3::Z, 1e-12))
    );
    // Suppressed, it passes its input on, without a report.
    part.suppress(at, true);
    part.regenerate(at).expect("suppressed");
    let passed = part.state_after(at).expect("computed");
    assert!(
        passed
            .world()
            .faces()
            .iter()
            .all(|(_, f)| !matches!(f.surface(), Surface::Nurbs(_)))
    );
    assert!(passed.freeform().is_none());
}

#[test]
fn an_entry_moves_the_free_control_points_and_its_warnings_name_what_it_could_not() {
    // A bicubic net of three spans: the middle 4 × 4 of its 6 × 6 control points are free.
    let net = space(3, 3);
    let middle = (1..5).flat_map(|i| (1..5).map(move |j| [i, j])).collect();
    let (mut part, at) = freeform(&[Token::End], net, Vec::new(), vec![entry(net, middle, Vec3::Z)]);
    part.regenerate(at).expect("an edited top");
    let lifted = middle_of_top(part.state_after(at).expect("computed"));
    assert!(lifted > 5.5 && lifted < 6.0 + 1e-9, "{lifted}");
    assert!(part.warnings(at).is_empty());
    // An entry on the bound rim moves nothing; one made on a net of two spans is fitted into three.
    let rim = (0..6).map(|i| [i, 0]).collect();
    let other = space(3, 2);
    let edits = vec![entry(net, rim, Vec3::Z), entry(other, vec![[2, 2]], Vec3::Z)];
    let (mut part, at) = freeform(&[Token::End], net, Vec::new(), edits);
    part.regenerate(at).expect("an edited top");
    assert_eq!(
        part.warnings(at),
        &[
            FeatureWarning::EditsBound { entry: 0 },
            FeatureWarning::EditsReplaced { entry: 1 }
        ][..]
    );
}

#[test]
fn a_disabled_entry_is_left_out_and_the_errors_name_entries_of_the_feature() {
    let net = space(3, 1);
    let mut off = entry(net, vec![[1, 1]], Vec3::Z * 100.0);
    off.enabled = false;
    // In the plane, the control point (1, 1) pulled across its neighbours folds the net.
    let folding = entry(net, vec![[1, 1]], Vec3::X * 100.0);
    let (mut part, at) = freeform(&[Token::End], net, Vec::new(), vec![off.clone(), folding]);
    let (failed, error) = failure(&mut part, at);
    assert_eq!(failed, at);
    let FeatureError::Operation(failure) = error else {
        panic!("the operation fails, got {error:?}");
    };
    assert!(matches!(
        failure.error,
        OperationError::Freeform(FreeformError::Folds { entry: Some(1), .. })
    ));
    // Disabled alone, the top stays flat.
    let (mut part, at) = freeform(&[Token::End], net, Vec::new(), vec![off]);
    part.regenerate(at).expect("nothing moves");
    assert!((middle_of_top(part.state_after(at).expect("computed")) - 5.0).abs() < 1e-12);
}

#[test]
fn conditions_on_edges_of_other_faces_are_unused_and_free_on_a_shared_edge_fails() {
    let mut part = block().part;
    let bottom_edge = {
        let state = part.state_after(1).expect("computed");
        let world = state.world();
        let edge = world
            .edges()
            .iter()
            .find(|(id, _)| world.edge(*id).vertices().all(|v| v.point().z.abs() < 1e-12))
            .map(|(_, e)| e.name().expect("named").clone())
            .expect("an edge at the bottom");
        Reference::new(state, edge).expect("the edge exists")
    };
    let top_face = face_reference(&part, 1, Token::End);
    let name = part.new_feature_name(Token::Freeform);
    let conditions = vec![FreeformCondition::new(bottom_edge.clone(), Some(Continuity::G1))];
    let with = |face: Reference, edges: Vec<FreeformCondition>| {
        let parameters = FreeformParameters {
            edges,
            ..FreeformParameters::new(vec![face], space(3, 1))
        };
        Feature::Freeform(FreeformFeature::new(name.clone(), parameters))
    };
    let at = part.insert(with(top_face, conditions));
    part.regenerate(at).expect("the top rebuilt");
    assert!(matches!(part.warnings(at), [FeatureWarning::ConditionUnused { .. }]));
    // The bottom rebuilt with that Edge free: it is shared.
    let bottom_face = face_reference(&part, 1, Token::Start);
    let free = vec![FreeformCondition::new(bottom_edge, None)];
    part.replace(at, with(bottom_face, free));
    let (_, error) = failure(&mut part, at);
    let FeatureError::Operation(failure) = error else {
        panic!("the operation fails, got {error:?}");
    };
    assert!(matches!(
        failure.error,
        OperationError::Freeform(FreeformError::FreeOnSharedEdge { .. })
    ));
    assert_eq!(failure.objects.len(), 1);
}

/// A Freeform of the top of the block within `tolerance` at the degree 5 with `edits`, and the spans of its net.
fn within(tolerance: f64, edits: Vec<FreeformEntry>) -> (Part, usize, [usize; 2]) {
    let space = FreeformSpace::Tolerance {
        degree: [5, 5],
        tolerance,
    };
    let (mut part, at) = freeform(&[Token::End], space, Vec::new(), edits);
    part.regenerate(at).expect("the top rebuilt");
    let report = part.state_after(at).expect("computed").freeform().expect("a report");
    let base = &report.report.faces[0].base;
    let spans = [base.u_knots(), base.v_knots()].map(|knots| knots.intervals().count());
    (part, at, spans)
}

#[test]
fn a_net_within_a_tolerance_keeps_its_spans_from_the_first_entry_on() {
    // The top is flat: a tolerance finds one span.
    let (part, at, spans) = within(0.01, Vec::new());
    assert_eq!(spans, [1, 1]);
    assert!(part.warnings(at).is_empty());
    // An entry made on a net of three spans and two keeps the net at these, disabled or not, and a later entry on
    // another net does not change it.
    let made_on = NetSpace {
        degree: [5, 5],
        spans: [3, 2],
    };
    let first = entry(made_on, vec![[3, 3]], Vec3::Z);
    let disabled = FreeformEntry {
        enabled: false,
        ..first.clone()
    };
    let later = entry(space(5, 1), vec![[2, 2]], Vec3::Z);
    assert_eq!(within(0.01, vec![first.clone()]).2, [3, 2]);
    assert_eq!(within(0.01, vec![disabled]).2, [3, 2]);
    assert_eq!(within(0.01, vec![first, later]).2, [3, 2]);
}

#[test]
fn a_face_shaped_within_a_tolerance_keeps_its_spans_and_leaves_the_others_theirs() {
    let made_on = NetSpace {
        degree: [5, 5],
        spans: [3, 2],
    };
    let within = FreeformSpace::Tolerance {
        degree: [5, 5],
        tolerance: 0.01,
    };
    // The top and the bottom are flat: a tolerance finds one span for each.
    let spans = |layers: Vec<FreeformLayer>, strokes: Vec<FreeformStroke>| {
        let (mut part, at) = freeform(&[Token::End, Token::Start], within, Vec::new(), Vec::new());
        let shaped = FreeformParameters {
            layers,
            strokes,
            ..parameters(&part, at)
        };
        set(&mut part, at, shaped);
        part.regenerate(at).expect("both rebuilt");
        let report = part.state_after(at).expect("computed").freeform().expect("a report");
        let of =
            |net: &pm_geometry::NurbsSurface| [net.u_knots(), net.v_knots()].map(|knots| knots.intervals().count());
        let faces: Vec<[usize; 2]> = report.report.faces.iter().map(|face| of(&face.base)).collect();
        faces
    };
    assert_eq!(spans(Vec::new(), Vec::new()), [[1, 1], [1, 1]]);
    let [rows, columns] = made_on.counts();
    let layer = FreeformLayer {
        face: 1,
        layer: EditLayer {
            space: made_on,
            displacements: vec![Vec3::ZERO; rows * columns],
        },
    };
    assert_eq!(spans(vec![layer], Vec::new()), [[1, 1], [3, 2]]);
    let stroke = FreeformStroke::Move(entry(made_on, vec![[3, 3]], Vec3::Z));
    assert_eq!(spans(Vec::new(), vec![stroke]), [[3, 2], [1, 1]]);
}

#[test]
fn a_tolerance_is_a_number_of_the_feature_and_lies_above_the_linear_resolution() {
    let (part, at, _) = within(0.01, Vec::new());
    let Feature::Freeform(rebuild) = part.features()[at].clone() else {
        panic!("the Freeform of the test");
    };
    let feature = Feature::Freeform(rebuild);
    let numbers: Vec<FeatureParameter> = feature.parameters().into_iter().map(|(which, ..)| which).collect();
    assert_eq!(numbers, [FeatureParameter::Tolerance, FeatureParameter::Softness]);
    let cases = [
        (0.0, ParameterError::LengthNotPositive { length: 0.0 }),
        (1e-7, ParameterError::NetToleranceTooFine { value: 1e-7 }),
    ];
    for (tolerance, expected) in cases {
        let degree = [5, 5];
        let (mut part, at) = freeform(
            &[Token::End],
            FreeformSpace::Tolerance { degree, tolerance },
            Vec::new(),
            Vec::new(),
        );
        let (_, error) = failure(&mut part, at);
        assert!(
            matches!(&error, FeatureError::Parameter(e) if *e == expected),
            "{error:?}"
        );
    }
}

#[test]
fn a_net_whose_control_points_are_all_bound_is_named() {
    // Held in position on four sides, a net of degree 2 has one control point of nine left, one of degree 1 none.
    let (mut part, at) = freeform(&[Token::End], space(2, 1), Vec::new(), Vec::new());
    part.regenerate(at).expect("the top rebuilt");
    assert!(part.warnings(at).is_empty());
    let (mut part, at) = freeform(&[Token::End], space(1, 1), Vec::new(), Vec::new());
    part.regenerate(at).expect("the top rebuilt");
    assert!(
        matches!(part.warnings(at), [FeatureWarning::NetBound { .. }]),
        "{:?}",
        part.warnings(at)
    );
}

#[test]
fn parameters_out_of_range_fail_before_anything_is_resolved() {
    let net = space(3, 1);
    let cases = [
        (space(0, 1), Vec::new(), ParameterError::DegreeOutOfRange { value: 0 }),
        (space(12, 1), Vec::new(), ParameterError::DegreeOutOfRange { value: 12 }),
        (space(3, 51), Vec::new(), ParameterError::SpansOutOfRange { value: 51 }),
        (
            space(2, 2),
            Vec::new(),
            ParameterError::SpansBelowCubic { degree: 2, spans: 2 },
        ),
        (
            net,
            vec![entry(net, Vec::new(), Vec3::Z)],
            ParameterError::EntryWithoutPoints { entry: 0 },
        ),
        (
            net,
            vec![entry(net, vec![[1, 1]], Vec3::Z), entry(net, vec![[4, 0]], Vec3::Z)],
            ParameterError::EntryPointOutside {
                entry: 1,
                point: [4, 0],
            },
        ),
        (
            net,
            vec![FreeformEntry {
                radius: -1.0,
                ..entry(net, vec![[1, 1]], Vec3::Z)
            }],
            ParameterError::RadiusOutOfRange { entry: 0, value: -1.0 },
        ),
    ];
    for (net, edits, expected) in cases {
        let (mut part, at) = freeform(&[Token::End], net, Vec::new(), edits);
        let (failed, error) = failure(&mut part, at);
        assert_eq!(failed, at);
        assert!(
            matches!(&error, FeatureError::Parameter(e) if *e == expected),
            "{error:?}"
        );
    }
    // An entry names a Face among those chosen.
    let nowhere = FreeformEntry {
        face: 2,
        ..entry(net, vec![[1, 1]], Vec3::Z)
    };
    let (mut part, at) = freeform(&[Token::End, Token::Start], net, Vec::new(), vec![nowhere]);
    let (_, error) = failure(&mut part, at);
    assert!(
        matches!(
            error,
            FeatureError::Parameter(ParameterError::EditsNeedOneFace { count: 0 })
        ),
        "{error:?}"
    );
    // Without entries both are rebuilt, each on its own.
    let (mut part, at) = freeform(&[Token::End, Token::Start], net, Vec::new(), Vec::new());
    part.regenerate(at).expect("two faces rebuilt");
    let rebuilt = part
        .state_after(at)
        .expect("computed")
        .world()
        .faces()
        .iter()
        .filter(|(_, f)| matches!(f.surface(), Surface::Nurbs(_)))
        .count();
    assert_eq!(rebuilt, 2);
}

#[test]
fn the_references_are_the_faces_the_direction_the_edges_and_the_planes_of_the_entries() {
    let face = |n| Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, n));
    let edge = |n| Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Line, n));
    let plane = |n| {
        crate::PlaneChoice::On(Reference::restore(
            EntityKind::Face,
            Name::numbered(None, Token::Face, n),
        ))
    };
    let net = space(3, 1);
    let framed = FreeformEntry {
        frame: FreeformFrame::Plane(plane(10)),
        symmetric: Some(crate::PlaneChoice::Base(crate::BasePlane::Right)),
        ..entry(net, vec![[1, 1]], Vec3::Z)
    };
    let mirrored = FreeformEntry {
        symmetric: Some(plane(11)),
        ..entry(net, vec![[1, 1]], Vec3::Z)
    };
    let turned = FreeformTransform {
        frame: FreeformFrame::Plane(plane(14)),
        ..turn(net, vec![[1, 1]], 0.1)
    };
    let vertex = |n| Reference::restore(EntityKind::Vertex, Name::numbered(None, Token::Line, n));
    let brought = FreeformCondition {
        target: Some(FreeformTarget {
            edge: edge(3),
            part: TargetPart::Whole,
        }),
        ..FreeformCondition::new(edge(2), Some(Continuity::G2))
    };
    let mut feature = FreeformFeature::new(
        Name::numbered(None, Token::Freeform, 1),
        FreeformParameters {
            direction: Some(edge(1)),
            corners: (1..5).map(vertex).collect(),
            edges: vec![brought, FreeformCondition::new(edge(4), None)],
            edits: vec![framed],
            symmetric: Some(plane(13)),
            strokes: vec![FreeformStroke::Move(mirrored), FreeformStroke::Transform(turned)],
            ..FreeformParameters::new(vec![face(1)], net)
        },
    );
    let expected = [
        face(1),
        edge(1),
        vertex(1),
        vertex(2),
        vertex(3),
        vertex(4),
        edge(2),
        edge(3),
        edge(4),
        face(10),
        face(13),
        face(11),
        face(14),
    ];
    assert_eq!(feature.references(), expected.iter().collect::<Vec<_>>());
    feature.set_reference(11, face(12));
    let FreeformStroke::Move(stroke) = &feature.parameters().strokes[0] else {
        panic!("a move")
    };
    assert_eq!(stroke.symmetric, Some(plane(12)));
    // The softness, the tension and the fullness of both conditions, and the offset and the falloff of the entry.
    let feature = Feature::Freeform(feature);
    assert_eq!(feature.parameters().len(), 1 + 2 * 2 + 4);
}

/// The parameters of the Freeform at `at`.
fn parameters(part: &Part, at: usize) -> FreeformParameters {
    match &part.features()[at] {
        Feature::Freeform(freeform) => freeform.parameters().clone(),
        other => panic!("a Freeform, not {}", other.name().to_text()),
    }
}

/// Replaces the parameters of the Freeform at `at`.
fn set(part: &mut Part, at: usize, parameters: FreeformParameters) {
    let name = part.features()[at].name().clone();
    part.replace(at, Feature::Freeform(FreeformFeature::new(name, parameters)));
}

#[test]
fn strokes_become_one_layer_that_gives_the_same_net_and_turns_with_the_face() {
    let net = space(3, 3);
    let middle: Vec<[usize; 2]> = (1..5).flat_map(|i| (1..5).map(move |j| [i, j])).collect();
    let (mut part, at) = freeform(&[Token::End, Token::Start], net, Vec::new(), Vec::new());
    let plain = parameters(&part, at);
    let up = FreeformStroke::Move(entry(net, middle.clone(), Vec3::Z));
    let even = FreeformStroke::Even {
        face: 0,
        space: net,
        points: middle.clone(),
        part: Evening::Full,
        share: 0.5,
    };
    let below = FreeformStroke::Move(FreeformEntry {
        face: 1,
        ..entry(net, middle, -Vec3::Z * 0.5)
    });
    let stroked = FreeformParameters {
        strokes: vec![up, even, below],
        ..plain.clone()
    };
    set(&mut part, at, stroked);
    part.regenerate(at).expect("two faces shaped");
    let state = part.state_after(at).expect("computed");
    let report = &state.freeform().expect("a report").report;
    let nets: Vec<_> = report.faces.iter().map(|face| face.surface.clone()).collect();
    let layers: Vec<EditLayer> = report
        .faces
        .iter()
        .map(|face| face.layer.clone().expect("a layer"))
        .collect();
    // On the underside the normal points down: the layer holds the way along it, not the way in space.
    assert!(layers[1].displacements.iter().any(|d| (d.z - 0.5).abs() < 1e-9));
    let folded = FreeformParameters {
        layers: layers
            .into_iter()
            .enumerate()
            .map(|(face, layer)| FreeformLayer { face, layer })
            .collect(),
        ..plain.clone()
    };
    set(&mut part, at, folded.clone());
    part.regenerate(at).expect("the same from the layers");
    let state = part.state_after(at).expect("computed");
    for (face, net) in state.freeform().expect("a report").report.faces.iter().zip(nets) {
        for (a, b) in face.surface.points().iter().zip(net.points()) {
            assert!(a.coincides(*b, 1e-12));
        }
    }
    // Two layers of one Face, a layer of another size, a stroke of another net.
    let mut twice = folded.clone();
    twice.layers[1].face = 0;
    let mut short = folded.clone();
    short.layers[0].layer.displacements.pop();
    let mut other = plain;
    other.strokes = vec![FreeformStroke::Even {
        face: 0,
        space: space(3, 2),
        points: vec![[1, 1]],
        part: Evening::Full,
        share: 1.0,
    }];
    let expected = [
        (twice, ParameterError::InvalidLayer { layer: 1 }),
        (short, ParameterError::InvalidLayer { layer: 0 }),
        (other, ParameterError::InvalidStroke { stroke: 0 }),
    ];
    for (parameters, expected) in expected {
        set(&mut part, at, parameters);
        let (_, error) = failure(&mut part, at);
        assert!(
            matches!(&error, FeatureError::Parameter(e) if *e == expected),
            "{error:?}"
        );
    }
}

#[test]
fn the_moves_of_strokes_are_mirrored_about_the_plane_of_the_feature() {
    // A block whose lid lies evenly about the plane x = 0.
    let mut part = Part::new(Arc::new(Collect::default()));
    let (sketch, _, _) = sketch_feature(&mut part, &rectangle(-10.0, -5.0, 20.0, 10.0));
    part.insert(sketch);
    part.regenerate(0).expect("the sketch regenerates");
    let region = region_reference(&part, 0, 0);
    let name = part.new_feature_name(Token::Extrude);
    part.insert(extrude(name, vec![region], 5.0));
    part.regenerate(1).expect("the extrusion regenerates");
    let net = space(3, 3);
    let one = entry(net, vec![[1, 2]], Vec3::new(0.5, 0.0, 1.0));
    let parameters = FreeformParameters {
        symmetric: Some(crate::PlaneChoice::Base(crate::BasePlane::Right)),
        strokes: vec![FreeformStroke::Move(one)],
        ..FreeformParameters::new(vec![face_reference(&part, 1, Token::End)], net)
    };
    let name = part.new_feature_name(Token::Freeform);
    let at = part.insert(Feature::Freeform(FreeformFeature::new(name, parameters)));
    part.regenerate(at).expect("a lid shaped evenly");
    let state = part.state_after(at).expect("computed");
    let shaped = &state.freeform().expect("a report").report.faces[0];
    let moved: Vec<Vec3> = shaped
        .surface
        .points()
        .iter()
        .zip(shaped.base.points())
        .map(|(after, before)| *after - *before)
        .filter(|d| d.length() > 1e-9)
        .collect();
    // The point moved outwards and its image as far the other way, both up.
    assert_eq!(moved.len(), 2, "{moved:?}");
    assert!(moved.iter().all(|d| (d.z - 1.0).abs() < 1e-12 && d.y.abs() < 1e-12));
    assert!((moved[0].x + moved[1].x).abs() < 1e-12 && (moved[0].x.abs() - 0.5).abs() < 1e-12);
}

#[test]
fn numbers_of_joints_corners_and_the_softness_are_checked() {
    let (mut part, at) = freeform(&[Token::End], space(3, 1), Vec::new(), Vec::new());
    let plain = parameters(&part, at);
    let edge = Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Line, 1));
    let corner = Reference::restore(EntityKind::Vertex, Name::numbered(None, Token::Line, 1));
    let slack = FreeformCondition {
        tension: 0.0,
        ..FreeformCondition::new(edge, Some(Continuity::G1))
    };
    let cases = [
        (
            FreeformParameters {
                softness: -0.1,
                ..plain.clone()
            },
            ParameterError::SoftnessOutOfRange { value: -0.1 },
        ),
        (
            FreeformParameters {
                corners: vec![corner],
                ..plain.clone()
            },
            ParameterError::CornersNotFour { count: 1 },
        ),
        (
            FreeformParameters {
                edges: vec![slack],
                ..plain
            },
            ParameterError::JointOutOfRange {
                condition: 0,
                value: 0.0,
            },
        ),
    ];
    for (parameters, expected) in cases {
        set(&mut part, at, parameters);
        let (_, error) = failure(&mut part, at);
        assert!(
            matches!(&error, FeatureError::Parameter(e) if *e == expected),
            "{error:?}"
        );
    }
}

#[test]
fn the_lightest_net_of_a_plane_is_a_single_bilinear_span() {
    let (part, at) = freeform(&[Token::End], space(5, 2), Vec::new(), Vec::new());
    let input = part.state_before(at).expect("computed");
    let feature = &part.features()[at];
    let (net, direction) = feature.lightest_net(input, 0, 0.01).expect("a face").expect("a net");
    assert_eq!(net.space, space(1, 1));
    assert!(direction.is_some());
    let refused = feature.lightest_net(input, 0, 0.0).err();
    let expected = ParameterError::SoftnessOutOfRange { value: 0.0 };
    assert!(
        matches!(&refused, Some(FeatureError::Parameter(e)) if *e == expected),
        "{refused:?}"
    );
}

#[test]
fn a_turn_and_a_scaling_keep_the_held_edges_and_are_told_with_the_share_kept_and_the_rows() {
    let net = space(3, 3);
    let middle: Vec<[usize; 2]> = (1..5).flat_map(|i| (1..5).map(move |j| [i, j])).collect();
    let (mut part, at) = freeform(&[Token::End], net, Vec::new(), Vec::new());
    let plain = parameters(&part, at);
    let up = FreeformStroke::Move(entry(net, vec![[2, 2]], Vec3::Z));
    // A view that looks along x: its third axis is x, along which nothing of a lid that is flat but for one point bulges.
    let view = FreeformFrame::Axes {
        x: Vec3::Y * 2.0,
        y: Vec3::Z + Vec3::Y,
    };
    let flat = FreeformStroke::Transform(FreeformTransform {
        frame: view,
        motion: FreeformMotion::Scale {
            axis: Some(Coordinate::Y),
            factor: 0.0,
        },
        ..turn(net, middle.clone(), 0.0)
    });
    let turned = FreeformStroke::Transform(FreeformTransform {
        frame: FreeformFrame::Rows,
        radius: 1.0,
        ..turn(net, middle.clone(), 0.05)
    });
    let mut shaped = |strokes: Vec<FreeformStroke>| {
        set(
            &mut part,
            at,
            FreeformParameters {
                strokes,
                ..plain.clone()
            },
        );
        part.regenerate(at).expect("a lid shaped");
        let report = part.state_after(at).expect("computed").freeform().expect("a report");
        (report.report.faces[0].clone(), report.rows[0].clone())
    };
    // The second axis of the view is z: the bump of one of the 16 points spreads evenly over all.
    let (face, rows) = shaped(vec![up.clone(), flat]);
    let raised: Vec<f64> = face
        .surface
        .points()
        .iter()
        .zip(face.base.points())
        .map(|(s, b)| s.z - b.z)
        .collect();
    for (k, z) in raised.iter().enumerate() {
        let expected = if face.bound[k] { 0.0 } else { 1.0 / 16.0 };
        assert!((z - expected).abs() < 1e-12, "control point {k}: {z}");
    }
    assert_eq!(face.stroke_kept, Some(1.0));
    assert_eq!(rows.len(), raised.len());
    let along = (face.surface.points()[6 + 2] - face.surface.points()[6]).normalized();
    assert!(rows[6 + 1][1].dist(along.expect("a row")) < 1e-12);
    // With a falloff the edges hold what follows.
    let (face, _) = shaped(vec![up, turned]);
    assert!(face.stroke_kept.is_some_and(|kept| kept > 0.0 && kept < 1.0));
}

#[test]
fn a_turn_or_a_scaling_out_of_range_is_named() {
    let net = space(3, 1);
    let good = turn(net, vec![[1, 1]], 0.1);
    let scaled = |factor| FreeformTransform {
        motion: FreeformMotion::Scale { axis: None, factor },
        ..good.clone()
    };
    let cases = [
        turn(net, Vec::new(), 0.1),
        turn(net, vec![[4, 0]], 0.1),
        turn(net, vec![[1, 1]], f64::NAN),
        turn(space(3, 2), vec![[1, 1]], 0.1),
        FreeformTransform {
            face: 1,
            ..good.clone()
        },
        FreeformTransform {
            at: [0, 4],
            ..good.clone()
        },
        FreeformTransform {
            centre: Some([4, 4]),
            ..good.clone()
        },
        FreeformTransform {
            radius: -1.0,
            ..good.clone()
        },
        scaled(-0.5),
        scaled(f64::INFINITY),
    ];
    for case in cases {
        let (mut part, at) = freeform(&[Token::End], net, Vec::new(), Vec::new());
        let own = parameters(&part, at);
        let strokes = vec![FreeformStroke::Transform(case.clone())];
        // The net is kept by its numbers, so that a stroke of another one does not change it.
        set(&mut part, at, FreeformParameters { strokes, ..own });
        let (_, error) = failure(&mut part, at);
        assert!(
            matches!(
                error,
                FeatureError::Parameter(ParameterError::InvalidStroke { stroke: 0 })
            ),
            "{case:?}: {error:?}"
        );
    }
}

/// A block of 20 × 10 × 5 whose side at y = 0 bulges out to y = −4 as an arc, with a Freeform of its top in a net of
/// `net`, regenerated, and the index of the Freeform.
fn bulged(net: NetSpace) -> (Part, usize) {
    let mut edits: Vec<SketchEdit> = [
        (0.0, 0.0),
        (20.0, 0.0),
        (20.0, 10.0),
        (0.0, 10.0),
        (10.0, 10.5),
        (10.0, -4.0),
    ]
    .iter()
    .map(|&(x, y)| SketchEdit::AddPoint {
        position: Vec3::new(x, y, 0.0),
    })
    .collect();
    let line = |start: usize, end: usize| {
        EntityGeometry::Line(LineEntity {
            start: created(start),
            end: created(end),
        })
    };
    let arc = EntityGeometry::Arc(ArcEntity {
        center: created(4),
        start: created(0),
        mid: created(5),
        end: created(1),
    });
    edits.extend(
        [arc, line(1, 2), line(2, 3), line(3, 0)].map(|geometry| SketchEdit::AddEntity {
            geometry,
            construction: false,
        }),
    );
    let mut part = Part::new(Arc::new(Collect::default()));
    let (feature, ..) = sketch_feature(&mut part, &edits);
    part.insert(feature);
    part.regenerate(0).expect("the sketch regenerates");
    let region = region_reference(&part, 0, 0);
    let name = part.new_feature_name(Token::Extrude);
    part.insert(extrude(name, vec![region], 5.0));
    part.regenerate(1).expect("the extrusion regenerates");
    let parameters = FreeformParameters::new(vec![face_reference(&part, 1, Token::End)], net);
    let name = part.new_feature_name(Token::Freeform);
    let at = part.insert(Feature::Freeform(FreeformFeature::new(name, parameters)));
    part.regenerate(at).expect("the top rebuilt");
    (part, at)
}

/// Per Body of the state its name, its kind and the number of its Faces, in the order of the state.
fn bodies(state: &State) -> Vec<(Name, BodyKind, usize)> {
    let bodies = state.bodies().iter().map(|&body| state.world().body(body));
    bodies
        .map(|body| (body.name().clone(), body.kind(), body.faces().count()))
        .collect()
}

#[test]
fn a_face_whose_net_misses_an_edge_comes_off_with_its_names_and_goes_back_when_its_net_holds() {
    // A straight row lies at least half the sagitta of the arc of the top, 4, off it somewhere, and the nearest one less
    // than all of it.
    let (mut part, at) = bulged(space(1, 1));
    // A later feature names the top as it was in the block.
    let top = face_reference(&part, 1, Token::End);
    let name = part.new_feature_name(Token::Freeform);
    let later = FreeformParameters::new(vec![top.clone()], space(3, 1));
    let later = part.insert(Feature::Freeform(FreeformFeature::new(name, later)));
    part.regenerate(later).expect("the sheet rebuilt again");
    let before = part.state_after(1).expect("computed").clone();
    let [(block, BodyKind::Solid, 6)] = &bodies(&before)[..] else {
        panic!("one block, got {:?}", bodies(&before));
    };
    let off = part.state_after(at).expect("computed").clone();
    let [
        FeatureWarning::TakenOff {
            face,
            edge: missed,
            gap,
            most,
            jumps_both_ways: false,
        },
    ] = part.warnings(at)
    else {
        panic!("one warning, got {:?}", part.warnings(at));
    };
    assert_eq!(face, top.name());
    assert!(*gap > 2.0 && *gap < 4.0, "{gap}");
    assert_eq!(*most, MAX_LOCAL_TOL);
    let sheet = Name::created(part.features()[at].name().clone(), Token::Body, Vec::new());
    let parted = [(block.clone(), BodyKind::Sheet, 5), (sheet, BodyKind::Sheet, 1)];
    assert_eq!(bodies(&off), parted);
    // References of the block find the Face, and at the rim the Edges of both Bodies.
    assert_eq!(top.resolve(&off, Need::One).expect("the top").hits.len(), 1);
    let rim = Reference::new(&before, missed.clone()).expect("an Edge of the block");
    assert_eq!(rim.resolve(&off, Need::Many).expect("the rim").hits.len(), 2);
    // With degree and spans enough the net holds: the names are those of the block, and the warning goes.
    let set_space = |part: &mut Part, net: NetSpace| {
        let changed = FreeformParameters {
            space: net.into(),
            ..parameters(part, at)
        };
        set(part, at, changed);
        part.regenerate(at).expect("the top rebuilt");
    };
    set_space(&mut part, space(5, 12));
    let held = part.state_after(at).expect("computed").clone();
    assert_eq!((names(&held), bodies(&held)), (names(&before), bodies(&before)));
    assert!(
        !part
            .warnings(at)
            .iter()
            .any(|w| matches!(w, FeatureWarning::TakenOff { .. }))
    );
    // And off again as before.
    set_space(&mut part, space(1, 1));
    let again = part.state_after(at).expect("computed");
    assert_eq!((names(again), bodies(again)), (names(&off), bodies(&off)));
}

#[test]
fn every_control_point_of_a_face_that_came_off_is_shaped_and_its_layer_waits_while_it_is_held() {
    let net = space(1, 1);
    let (mut part, at) = bulged(net);
    let lift = FreeformEntry {
        frame: FreeformFrame::Surface,
        ..entry(net, vec![[0, 0]], Vec3::Z)
    };
    let shaped = FreeformParameters {
        strokes: vec![FreeformStroke::Move(lift)],
        ..parameters(&part, at)
    };
    set(&mut part, at, shaped.clone());
    part.regenerate(at).expect("a corner lifted");
    let highest = |part: &Part| {
        let vertices = part.state_after(at).expect("computed").world().vertices().clone();
        let heights = vertices.iter().map(|(_, v)| v.point().z).collect::<Vec<_>>();
        heights.into_iter().fold(0.0, f64::max)
    };
    assert!((highest(&part) - 6.0).abs() < 1e-9);
    assert!(matches!(part.warnings(at), [FeatureWarning::TakenOff { .. }]));
    let report = part.state_after(at).expect("computed").freeform().expect("a report");
    let layer = report.report.faces[0].layer.clone().expect("the stroke as a layer");
    // The layer stands where the net holds its Edges and binds the corner; there it moves nothing.
    let layered = |space: NetSpace| FreeformParameters {
        space: space.into(),
        layers: vec![FreeformLayer {
            face: 0,
            layer: layer.clone(),
        }],
        strokes: Vec::new(),
        ..shaped.clone()
    };
    for (net, height) in [(space(5, 12), 5.0), (net, 6.0)] {
        set(&mut part, at, layered(net));
        part.regenerate(at).expect("the top rebuilt");
        assert!((highest(&part) - height).abs() < 1e-6, "{}", highest(&part));
    }
}

/// The edits of a profile of four sides, one of which runs 120 along y = 0 and then through the angle `turn` of an arc of
/// `radius` tangent to it, above the line y = −20: the lines at the bottom (its entity 0), at the end and at the start,
/// the line along y = 0 and the arc.
fn line_into_arc(radius: f64, turn: f64) -> Vec<SketchEdit> {
    let start = 120.0;
    let on_arc = |angle: f64| (start + radius * sin(angle), radius * (1.0 - cos(angle)));
    let corners = [(0.0, -20.0), (180.0, -20.0), on_arc(turn), (start, 0.0), (0.0, 0.0)];
    let points = corners.into_iter().chain([(start, radius), on_arc(turn / 2.0)]);
    let mut edits: Vec<SketchEdit> = points
        .map(|(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for (a, b) in [(0, 1), (1, 2), (4, 0), (3, 4)] {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(a),
                end: created(b),
            }),
            construction: false,
        });
    }
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(5),
            start: created(3),
            mid: created(6),
            end: created(2),
        }),
        construction: false,
    });
    edits
}

/// The profile of [`line_into_arc`] extruded by 10 and its upper end, rebuilt within 0.01 with the choice to cut it: the
/// part and the index of the rebuild.
fn rebuilt_prism(radius: f64, turn: f64) -> (Part, usize) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let profile = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &line_into_arc(radius, turn),
    );
    let region = region_reference(&part, profile, 0);
    let name = part.new_feature_name(Token::Extrude);
    let prism = part.insert(extrude(name, vec![region], 10.0));
    part.regenerate(prism).expect("extrudes");
    let upper = face_reference(&part, prism, Token::End);
    let name = part.new_feature_name(Token::Freeform);
    let space = FreeformSpace::Tolerance {
        degree: [5, 5],
        tolerance: 0.01,
    };
    let parameters = FreeformParameters {
        split: true,
        ..FreeformParameters::new(vec![upper], space)
    };
    let at = part.insert(Feature::Freeform(FreeformFeature::new(name, parameters)));
    part.regenerate(at).expect("the upper end rebuilt");
    (part, at)
}

/// The Edge between the upper end of the prism of [`rebuilt_prism`] and its side at y = −20, chosen before the rebuild.
fn lower_edge(part: &Part, prism: usize) -> Reference {
    let state = part.state_after(prism).expect("computed");
    let world = state.world();
    let is_lower = |id: pm_topology::EdgeId| {
        let ends = world.edge(id).vertices().map(|v| v.point());
        ends.map(|p| p - Vec3::new(0.0, -20.0, 10.0))
            .all(|p| p.y.abs() < 1e-9 && p.z.abs() < 1e-9)
    };
    let edge = world.edges().iter().map(|(id, _)| id).find(|&id| is_lower(id));
    let name = world.edge_name(edge.expect("the Edge")).expect("named");
    Reference::new(state, name).expect("the Edge exists")
}

#[test]
fn a_face_cut_in_two_keeps_its_name_and_so_do_the_parts_of_a_divided_edge() {
    let (part, at) = rebuilt_prism(22.0, FRAC_PI_3);
    let [before, after] = [at - 1, at].map(|k| part.state_after(k).expect("computed").world());
    let report = &part
        .state_after(at)
        .expect("computed")
        .freeform()
        .expect("a report")
        .report;
    let [cut] = &report.cuts[..] else {
        panic!("one cut: {:?}", report.cuts);
    };
    assert_eq!(report.faces.len(), 2);
    assert!(
        cut.missed.is_none_or(|missed| missed.is_within(&JOINT_LIMITS)),
        "{cut:?}"
    );
    // References to the upper end and to its lower Edge from before find both parts of each.
    let upper = before.face_name(cut.face).expect("named");
    let state = part.state_after(at).expect("computed");
    let hits = |reference: &Reference| reference.resolve(state, Need::Many).expect("found").hits;
    let pieces: BTreeSet<_> = report.faces.iter().map(|face| face.face).collect();
    let found = hits(&Reference::restore(EntityKind::Face, upper.clone()));
    assert_eq!(found.len(), 2);
    assert!(
        found
            .iter()
            .all(|hit| matches!(hit, Located::Face(face) if pieces.contains(face)))
    );
    let edge = lower_edge(&part, at - 1);
    assert_eq!(hits(&edge).len(), 2);
    let divided = report
        .faces
        .iter()
        .flat_map(|face| &face.edges)
        .filter(|edge| edge.edge != edge.whole);
    assert_eq!(divided.count(), 1, "the first part keeps the ID");
    // The new Edge is named after the Face and the Vertex where the line meets the arc.
    let joint = before.vertex_name(cut.jumps[0]).expect("named");
    let owner = part.features()[at].name().clone();
    let named = Name::created(owner, Token::SplitLine, vec![upper.clone(), joint]);
    assert_eq!(after.edge_name(cut.edge), Some(named));
    // The Face beside the divided Edge is the one it was, with its Surface.
    for (id, face) in before.faces().iter().filter(|(id, _)| *id != cut.face) {
        assert!(*after.face(id).surface() == *face.surface());
        assert_eq!(after.face_name(id), before.face_name(id));
    }
    assert!(part.warnings(at).is_empty());
}

#[test]
fn a_fillet_and_a_split_line_follow_a_face_that_is_cut_by_a_change_upstream_and_whole_again() {
    // The arc of 60° at a radius of 22 jumps too far for one net, that of 1° at a radius of 2000 does not.
    let shapes = [(22.0, FRAC_PI_3), (2000.0, FRAC_PI_3 / 60.0)];
    let (mut part, at) = rebuilt_prism(shapes[0].0, shapes[0].1);
    let edge = lower_edge(&part, at - 1);
    let name = part.new_feature_name(Token::Fillet);
    let set = FilletSet {
        targets: vec![edge],
        size: 2.0,
        controls: Vec::new(),
    };
    let fillet = part.insert(Feature::Fillet(FilletFeature::new(name, vec![set], true)));
    part.regenerate(fillet).expect("both parts of the Edge are rounded");
    // A sketch on the rebuilt upper end, chosen by its name from before, holds a line along its middle.
    let upper = face_reference(&part, at - 1, Token::End);
    let state = part.state_after(fillet).expect("computed");
    let Located::Face(piece) = upper.resolve(state, Need::Many).expect("found").hits[0] else {
        panic!("a Face")
    };
    let piece = Reference::new(state, state.world().face_name(piece).expect("named")).expect("the piece exists");
    let origin = middle_of(&part, fillet, &piece, 0);
    let across = line_edits(Vec2::new(-300.0, 0.0), Vec2::new(300.0, 0.0));
    let (sketch, _) = surface_sketch(&mut part, vec![upper], origin, &across).expect("flat");
    let split = split_line(&mut part, sketch).expect("both pieces are split");
    let counts = |part: &Part| [at, fillet, split].map(|k| faces_of_solid(part, k));
    // The prism has seven Faces. Cut: a piece more; the round in three parts, as the cut leans and is smooth: the ball
    // leaves the first piece where its contact crosses the cut, before it reaches the Vertex between the two parts of
    // the Edge; a part more per piece.
    assert_eq!(counts(&part), [8, 11, 13]);
    let profile = |radius: f64, turn: f64| {
        let mut other = Part::new(Arc::new(Collect::default()));
        sketch_on(
            &mut other,
            PlaneChoice::Base(BasePlane::Top),
            &line_into_arc(radius, turn),
        );
        other.features()[0].clone()
    };
    for (shape, expected) in [(shapes[1], [7, 8, 9]), (shapes[0], [8, 11, 13])] {
        part.replace(0, profile(shape.0, shape.1));
        part.regenerate(0).expect("everything follows");
        assert_eq!(counts(&part), expected, "{shape:?}");
    }
}

/// The edits of a profile of four sides: a line of 45 along y = 0 that runs into an arc of radius 40 about as long (its
/// entities 3 and 4), opposite them an arc of radius 60 through 2 radians below y = −20 (entity 0), and lines between
/// their ends.
fn jump_over_an_arc() -> Vec<SketchEdit> {
    let (start, small, large) = (45.0, 40.0, 60.0);
    let (turn, half) = (1.1, 1.0);
    let on_small = |angle: f64| (start + small * sin(angle), small * (1.0 - cos(angle)));
    let across = 2.0 * large * sin(half);
    let middle = (across / 2.0, -20.0 + large * cos(half));
    let points = [
        (0.0, -20.0),
        (across, -20.0),
        on_small(turn),
        (start, 0.0),
        (0.0, 0.0),
        (start, small),
        on_small(turn / 2.0),
        middle,
        (middle.0, middle.1 - large),
    ];
    let points = points.map(|(x, y)| SketchEdit::AddPoint {
        position: Vec3::new(x, y, 0.0),
    });
    let line = |a: usize, b: usize| {
        EntityGeometry::Line(LineEntity {
            start: created(a),
            end: created(b),
        })
    };
    let arc = |[center, start, mid, end]: [usize; 4]| {
        EntityGeometry::Arc(ArcEntity {
            center: created(center),
            start: created(start),
            mid: created(mid),
            end: created(end),
        })
    };
    let sides = [arc([7, 0, 8, 1]), line(1, 2), line(4, 0), line(3, 4), arc([5, 3, 6, 2])];
    let sides = sides.map(|geometry| SketchEdit::AddEntity {
        geometry,
        construction: false,
    });
    points.into_iter().chain(sides).collect()
}

#[test]
fn a_face_that_comes_off_beside_one_that_is_cut_keeps_its_names_and_every_part_has_one() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &jump_over_an_arc());
    let region = region_reference(&part, profile, 0);
    let name = part.new_feature_name(Token::Extrude);
    let prism = part.insert(extrude(name, vec![region], 10.0));
    part.regenerate(prism).expect("extrudes");
    let upper = face_reference(&part, prism, Token::End);
    let before = part.state_after(prism).expect("computed").clone();
    let is_wall = |surface: &Surface| matches!(surface, Surface::Cylinder(c) if c.radius() > 50.0);
    let faces = before.world().faces();
    let wall = faces.iter().find(|(_, face)| is_wall(face.surface())).map(|(id, _)| id);
    let wall = wall.expect("the wall over the wide arc");
    let shared = before.world().face(wall).lanes().map(|lane| lane.edge());
    let shared = shared.filter(|edge| edge.vertices().all(|v| (v.point().z - 10.0).abs() < 1e-9));
    let shared: Vec<Reference> = shared
        .map(|edge| Reference::new(&before, before.world().edge_name(edge.id()).expect("named")).expect("there"))
        .collect();
    let wall = Reference::new(&before, before.world().face_name(wall).expect("named")).expect("there");
    // One span of degree 5 follows half of the wide arc and the narrow one, but not the whole wide arc.
    let name = part.new_feature_name(Token::Freeform);
    let parameters = FreeformParameters {
        split: true,
        ..FreeformParameters::new(vec![upper.clone(), wall.clone()], space(5, 1))
    };
    let at = part.insert(Feature::Freeform(FreeformFeature::new(name, parameters)));
    part.regenerate(at).expect("one cut, one off");
    let state = part.state_after(at).expect("computed");
    let report = state.freeform().expect("a report");
    assert_eq!((report.report.cuts.len(), report.report.faces.len()), (1, 3));
    let off: Vec<bool> = report.report.faces.iter().map(|face| face.off.is_some()).collect();
    assert_eq!(off, [false, false, true]);
    // The pieces take no edits; the wall does, by the second reference of the feature.
    assert_eq!(report.edited_by, [None, None, Some(1)]);
    let warned = part.warnings(at).iter().find_map(|warning| match warning {
        FeatureWarning::TakenOff { face, edge, .. } => Some((face.clone(), edge.clone())),
        _ => None,
    });
    let (face, edge) = warned.expect("the wall came off");
    assert_eq!(&face, wall.name());
    assert!(
        before
            .world()
            .edges()
            .iter()
            .any(|(id, _)| before.world().edge_name(id) == Some(edge.clone()))
    );
    // Every Face, Edge and Vertex has a name of its own.
    let world = state.world();
    let count = world.faces().iter().count() + world.edges().iter().count() + world.vertices().iter().count();
    let mut found = names(state);
    assert_eq!(found.len(), count);
    found.dedup();
    assert_eq!(found.len(), count);
    // The Edge between the two is in two parts at the cut, and each of them at either Face.
    let [shared] = &shared[..] else {
        panic!("one Edge between them");
    };
    assert_eq!(shared.resolve(state, Need::Many).expect("found").hits.len(), 4);
    assert_eq!(upper.resolve(state, Need::Many).expect("found").hits.len(), 2);
    assert_eq!(wall.resolve(state, Need::One).expect("found").hits.len(), 1);
}

#[test]
fn an_entry_on_a_face_that_is_cut_is_refused() {
    let (mut part, at) = rebuilt_prism(22.0, FRAC_PI_3);
    let Feature::Freeform(rebuild) = part.features()[at].clone() else {
        panic!("the Freeform of the test");
    };
    let edited = FreeformParameters {
        edits: vec![entry(space(5, 1), vec![[2, 2]], Vec3::Z)],
        ..rebuild.parameters().clone()
    };
    let name = rebuild.header().name().clone();
    part.replace(at, Feature::Freeform(FreeformFeature::new(name, edited)));
    let (_, error) = failure(&mut part, at);
    let FeatureError::Operation(failure) = error else {
        panic!("the operation fails, got {error:?}");
    };
    assert!(matches!(
        failure.error,
        OperationError::Freeform(FreeformError::EditsOnPieces { .. })
    ));
    assert_eq!(failure.objects.len(), 1);
}
