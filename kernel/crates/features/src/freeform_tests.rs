//! Tests of the Freeform feature over the part: the top of a block rebuilt with the names that stay, its entries and
//! their warnings, and the failures a user can cause.

use std::collections::BTreeSet;
use std::f64::consts::FRAC_PI_3;
use std::sync::Arc;

use pm_geometric_algorithms::NetSpace;
use pm_geometry::{Continuity, Surface, SurfaceEval};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Vec2, Vec3, cos, sin};
use pm_operations::{FREEFORM_JOINT_LIMITS, FreeformError, FreeformSpace};
use pm_sketch::{ArcEntity, EntityGeometry, LineEntity, SketchEdit};

use crate::prelude::*;
use crate::split_line_tests::{faces_of_solid, split_line};
use crate::surface_sketch_tests::{line_edits, middle_of, surface_sketch};
use crate::tests::{Collect, block, created, extrude, face_reference, failure, region_reference, sketch_on, top};
use crate::{
    BasePlane, Feature, FeatureError, FeatureWarning, FilletFeature, FilletSet, FreeformCondition, FreeformEntry,
    FreeformFeature, FreeformFrame, Located, Need, OperationError, ParameterError, Part, PlaneChoice, State,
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
    let rebuild = FreeformFeature::new(name, vec![upper], space, None, Vec::new(), Vec::new());
    let at = part.insert(Feature::Freeform(rebuild.with_split(true)));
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
        cut.missed.is_none_or(|missed| missed.is_within(&FREEFORM_JOINT_LIMITS)),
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

#[test]
fn an_entry_on_a_face_that_is_cut_is_refused() {
    let (mut part, at) = rebuilt_prism(22.0, FRAC_PI_3);
    let Feature::Freeform(rebuild) = part.features()[at].clone() else {
        panic!("the Freeform of the test");
    };
    let edits = vec![entry(space(5, 1), vec![[2, 2]], Vec3::Z)];
    let (name, faces) = (rebuild.header().name().clone(), rebuild.faces().to_vec());
    let edited = FreeformFeature::new(name, faces, rebuild.space(), None, Vec::new(), edits);
    part.replace(at, Feature::Freeform(edited.with_split(true)));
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
