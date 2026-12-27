//! Tests of the Freeform feature over the part: the top of a block rebuilt with the names that stay, its entries and
//! their warnings, and the failures a user can cause.

use pm_geometric_algorithms::NetSpace;
use pm_geometry::{Continuity, Surface, SurfaceEval};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::Vec3;
use pm_operations::{FreeformError, FreeformSpace};

use crate::prelude::*;
use crate::tests::{block, face_reference, failure, top};
use crate::{
    Feature, FeatureError, FeatureWarning, FreeformCondition, FreeformEntry, FreeformFeature, FreeformFrame,
    OperationError, ParameterError, Part, State,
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
        space,
        points,
        frame: FreeformFrame::World,
        offset,
        radius: 0.0,
        symmetric: None,
        enabled: true,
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
    let at = part.insert(Feature::Freeform(FreeformFeature::new(
        name,
        faces,
        net.into(),
        None,
        edges,
        edits,
    )));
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
    let conditions = vec![FreeformCondition {
        edge: bottom_edge.clone(),
        condition: Some(Continuity::G1),
    }];
    let at = part.insert(Feature::Freeform(FreeformFeature::new(
        name.clone(),
        vec![top_face.clone()],
        space(3, 1).into(),
        None,
        conditions,
        Vec::new(),
    )));
    part.regenerate(at).expect("the top rebuilt");
    assert!(matches!(part.warnings(at), [FeatureWarning::ConditionUnused { .. }]));
    // The bottom rebuilt with that Edge free: it is shared.
    let bottom_face = face_reference(&part, 1, Token::Start);
    let free = vec![FreeformCondition {
        edge: bottom_edge,
        condition: None,
    }];
    part.replace(
        at,
        Feature::Freeform(FreeformFeature::new(
            name,
            vec![bottom_face],
            space(3, 1).into(),
            None,
            free,
            Vec::new(),
        )),
    );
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
fn a_tolerance_is_a_number_of_the_feature_and_lies_above_the_linear_resolution() {
    let (part, at, _) = within(0.01, Vec::new());
    let Feature::Freeform(rebuild) = part.features()[at].clone() else {
        panic!("the Freeform of the test");
    };
    let feature = Feature::Freeform(rebuild);
    assert_eq!(feature.parameters().len(), 1);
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
    // Entries name control points of one net.
    let (mut part, at) = freeform(
        &[Token::End, Token::Start],
        net,
        Vec::new(),
        vec![entry(net, vec![[1, 1]], Vec3::Z)],
    );
    let (_, error) = failure(&mut part, at);
    assert!(
        matches!(
            error,
            FeatureError::Parameter(ParameterError::EditsNeedOneFace { count: 2 })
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
    let conditions = vec![FreeformCondition {
        edge: edge(2),
        condition: None,
    }];
    let mut feature = FreeformFeature::new(
        Name::numbered(None, Token::Freeform, 1),
        vec![face(1)],
        net.into(),
        Some(edge(1)),
        conditions,
        vec![framed, mirrored],
    );
    let expected = [
        face(1),
        edge(1),
        edge(2),
        plane(10).reference().cloned().expect("a reference"),
        face(11),
    ];
    assert_eq!(feature.references(), expected.iter().collect::<Vec<_>>());
    feature.set_reference(4, face(12));
    assert_eq!(feature.edits()[1].symmetric, Some(plane(12)));
    let feature = Feature::Freeform(feature);
    assert_eq!(feature.parameters().len(), 8);
}
