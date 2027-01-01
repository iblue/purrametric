//! Tests of the meowNURBS feature over the part: its parameters and references, what it consumes, the checks before
//! the operation (the strength, a point entity in the boundary or as a guide, guides of a fill by the thin plate), that a
//! failure of the fill reaches the part as the error of the operation, the dome the thin plate puts on open walls, and the cap on
//! a chosen net with what it misses.

use pm_geometric_algorithms::NetSpace;
use pm_geometry::Continuity;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_operations::{GapClosing, MEOW_STRENGTH_DEFAULT};
use pm_sketch::{EntityGeometry, PointEntity, SketchEdit, SketchError};

use crate::piece_tests::{hash, middles};
use crate::planar_tests::{at_height, box_walls, edges_where, last, new_part};
use crate::tests::{created, rectangle};
use crate::tool_tests::{reference, sketch_on};
use crate::{
    BasePlane, Fairing, Feature, FeatureError, FeatureWarning, MeowBoundary, MeowNurbsFeature, OperationError,
    OperationKind, ParameterError, Part, State,
};

/// Every reference of `references` with the continuity `continuity`.
fn pieces(references: Vec<Reference>, continuity: Continuity) -> Vec<MeowBoundary> {
    references
        .into_iter()
        .map(|piece| MeowBoundary { piece, continuity })
        .collect()
}

/// Inserts a meowNURBS fill and regenerates it; its index or the error.
fn meow(
    part: &mut Part,
    boundary: Vec<MeowBoundary>,
    guides: Vec<Reference>,
    strength: f64,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::MeowNurbs);
    let at = part.insert(Feature::MeowNurbs(MeowNurbsFeature::new(
        name, boundary, guides, strength,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The rim of the open box of walls, 10 high: its four boundary edges at the top, sorted by name.
fn rim(part: &Part) -> Vec<Name> {
    let rim = edges_where(last(part), |e| e.lanes().count() == 1 && at_height(e, 10.0));
    assert_eq!(rim.len(), 4);
    rim
}

#[test]
fn the_feature_holds_its_pieces_with_their_continuity_then_its_guides() {
    let name = Name::numbered(None, Token::MeowNurbs, 1);
    let edge = |n| Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Line, n));
    let boundary = vec![
        MeowBoundary {
            piece: edge(1),
            continuity: Continuity::G2,
        },
        MeowBoundary {
            piece: edge(2),
            continuity: Continuity::G0,
        },
    ];
    let mut feature = Feature::MeowNurbs(MeowNurbsFeature::new(
        name.clone(),
        boundary.clone(),
        vec![edge(3)],
        0.25,
    ));
    assert_eq!(feature.kind(), Token::MeowNurbs);
    assert_eq!(feature.name(), &name);
    assert_eq!(feature.references(), vec![&edge(1), &edge(2), &edge(3)]);
    // A refreshed reference takes its place among the pieces, keeping the continuity, or among the guides.
    feature.set_reference(1, edge(4));
    feature.set_reference(2, edge(5));
    let Feature::MeowNurbs(meow) = &feature else {
        panic!("a meowNURBS feature");
    };
    assert_eq!(meow.boundary()[1].piece, edge(4));
    assert_eq!(meow.boundary()[1].continuity, Continuity::G0);
    assert_eq!(meow.boundary()[0], boundary[0]);
    assert_eq!(meow.guides(), &[edge(5)][..]);
    assert_eq!(meow.strength(), 0.25);
    assert!(!feature.is_hideable());
    assert_eq!(
        feature.parameters(),
        [(
            crate::FeatureParameter::Strength,
            pm_expression::NumberKind::Percent,
            pm_expression::Number::Real(0.25)
        )]
    );
}

#[test]
fn the_rim_of_open_walls_gets_a_curved_cap_of_its_own() {
    let mut part = box_walls();
    let rim = rim(&part);
    let bodies = last(&part).bodies().len();
    let boundary = pieces(rim.iter().map(|name| reference(&part, name)).collect(), Continuity::G1);
    let at = meow(&mut part, boundary, Vec::new(), MEOW_STRENGTH_DEFAULT).expect("a cap");
    let state = part.state_after(at).expect("computed");
    assert_eq!(state.bodies().len(), bodies + 1, "the cap is a sheet of its own");
    let world = state.world();
    let cap = *state.bodies().last().expect("the cap");
    let face = world.body(cap).faces().next().expect("a face");
    assert!(matches!(face.surface(), pm_geometry::Surface::Nurbs(_)));
    assert_eq!(world.body(cap).edges().count(), 4);
}

#[test]
fn a_chosen_net_lays_the_cap_on_it_and_warns_of_what_it_misses() {
    let mut part = box_walls();
    let rim = rim(&part);
    let boundary = pieces(rim.iter().map(|name| reference(&part, name)).collect(), Continuity::G1);
    let name = part.new_feature_name(Token::MeowNurbs);
    let on = |degree| {
        MeowNurbsFeature::new(name.clone(), boundary.clone(), Vec::new(), 0.0)
            .with_net(Some(NetSpace { degree, spans: [1, 1] }))
    };
    let at = part.insert(Feature::MeowNurbs(on([5, 5])));
    part.regenerate(at).expect("a cap");
    let state = part.state_after(at).expect("computed");
    let cap = *state.bodies().last().expect("the cap");
    let face = state.world().body(cap).faces().next().expect("a face");
    assert_eq!(NetSpace::of(face.surface()).map(|space| space.degree), Some([5, 5]));
    // At a corner of the rim the net is to stand upright along both walls, which no regular net does.
    let warned = part.warnings(at);
    assert!(!warned.is_empty(), "the net misses the walls at the corners");
    for warning in warned {
        let FeatureWarning::ContinuityMissed { edge, order, measured } = warning else {
            panic!("{warning:?}")
        };
        assert!(rim.contains(edge) && *order == Continuity::G1 && *measured > 0.0);
    }
    // The space is checked as that of a Freeform.
    part.replace(at, Feature::MeowNurbs(on([0, 5])));
    let error = part.regenerate(at).expect_err("a net has a degree").error;
    let FeatureError::Parameter(ParameterError::DegreeOutOfRange { value: 0 }) = error else {
        panic!("{error:?}")
    };
}

#[test]
fn a_gap_the_fill_closes_by_itself_is_a_warning_with_its_length_and_the_two_pieces() {
    let mut part = box_walls();
    let names = rim(&part);
    let length_of = |state: &State, name: &Name| {
        let world = state.world();
        let mut edges = state.bodies().iter().flat_map(|&body| world.body(body).edges());
        let edge = edges.find(|e| e.name() == Some(name)).expect("an edge of the rim");
        edge.start()
            .expect("open")
            .point()
            .dist(edge.end().expect("open").point())
    };
    let left_out = length_of(last(&part), &names[3]);
    let sides: Vec<Reference> = names.iter().map(|name| reference(&part, name)).collect();
    let whole = meow(&mut part, pieces(sides.clone(), Continuity::G0), Vec::new(), 0.5).expect("a fill");
    assert_eq!(part.state_after(whole).expect("computed").warnings(), &[]);
    let at = meow(&mut part, pieces(sides[..3].to_vec(), Continuity::G0), Vec::new(), 0.5).expect("a fill");
    let [FeatureWarning::BoundaryGapClosed(gap)] = part.state_after(at).expect("computed").warnings() else {
        panic!("one warning of a gap");
    };
    assert_eq!(gap.closing, GapClosing::Line);
    assert!((gap.length - left_out).abs() < LINEAR_RESOLUTION);
    assert!(gap.between[0] != gap.between[1] && gap.between.iter().all(|name| names[..3].contains(name)));
}

#[test]
fn a_boundary_that_branches_fails_in_the_operation_with_the_names_it_reports() {
    let mut part = box_walls();
    let rim = rim(&part);
    // The rim and an upright edge between two walls: three edges meet at its top.
    let upright = edges_where(last(&part), |e| e.lanes().count() == 2)[0].clone();
    let boundary = pieces(
        rim.iter()
            .chain([&upright])
            .map(|name| reference(&part, name))
            .collect(),
        Continuity::G0,
    );
    let error = meow(&mut part, boundary, Vec::new(), MEOW_STRENGTH_DEFAULT).expect_err("the boundary branches");
    let FeatureError::Operation(failure) = error else {
        panic!("{error:?}");
    };
    assert_eq!(failure.operation, OperationKind::MeowFill);
    let OperationError::Meow(meow) = &failure.error else {
        panic!("{failure:?}");
    };
    // The objects are the names the error carries, translated by nothing: they are names of the input already.
    match meow {
        pm_operations::MeowError::NotClosed(open) => {
            assert!(failure.objects.iter().eq(open.sources()));
            assert_eq!(failure.position, Some(open.at));
        }
        pm_operations::MeowError::OverGap(gap, _) => {
            assert_eq!(failure.objects, gap.between);
            assert_eq!(failure.position, Some(gap.at));
        }
        pm_operations::MeowError::NotAChain(sources) => {
            assert_eq!(&failure.objects, sources);
            assert!(sources.contains(&upright), "{sources:?}");
        }
        pm_operations::MeowError::TooManyChains
        | pm_operations::MeowError::Fill(_)
        | pm_operations::MeowError::Net(_) => {
            assert!(failure.objects.is_empty())
        }
    }
}

#[test]
fn a_strength_outside_zero_to_one_fails_before_the_operation() {
    for strength in [-0.1, 1.5, f64::NAN, f64::INFINITY] {
        let mut part = box_walls();
        let rim = rim(&part);
        let boundary = pieces(rim.iter().map(|name| reference(&part, name)).collect(), Continuity::G0);
        let error = meow(&mut part, boundary, Vec::new(), strength).expect_err("out of range");
        assert!(
            matches!(
                error,
                FeatureError::Parameter(ParameterError::StrengthOutOfRange { .. })
            ),
            "{strength}: {error:?}"
        );
    }
    // Both ends of the range pass the check and reach the operation.
    for strength in [0.0, 1.0] {
        let mut part = box_walls();
        let rim = rim(&part);
        let boundary = pieces(rim.iter().map(|name| reference(&part, name)).collect(), Continuity::G0);
        if let Err(error) = meow(&mut part, boundary, Vec::new(), strength) {
            assert!(matches!(error, FeatureError::Operation(_)), "{strength}: {error:?}");
        }
    }
}

#[test]
fn the_curves_of_a_sketch_bound_the_fill_and_their_sketch_is_consumed() {
    let mut part = new_part();
    let names = sketch_on(&mut part, BasePlane::Top, &rectangle(0.0, 0.0, 20.0, 10.0));
    let lines: Vec<Reference> = names[4..8]
        .iter()
        .map(|created| reference(&part, &created[0]))
        .collect();
    let result = meow(&mut part, pieces(lines, Continuity::G0), Vec::new(), 0.5);
    if let Err(error) = &result {
        assert!(matches!(error, FeatureError::Operation(_)), "{error:?}");
    }
    let at = part.features().len() - 1;
    let sketch = part.features()[0].header().name().clone();
    assert_eq!(part.features()[at].consumes(), vec![sketch]);
}

#[test]
fn a_point_entity_bounds_nothing_and_guides_nothing() {
    // The rectangle on Top and a point entity at its first corner.
    let mut part = new_part();
    let mut edits = rectangle(0.0, 0.0, 20.0, 10.0);
    let first = edits.len();
    edits.push(SketchEdit::AddPoint { position: Vec3::ZERO });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Point(PointEntity { point: created(first) }),
        construction: false,
    });
    let names = sketch_on(&mut part, BasePlane::Top, &edits);
    let point = names.last().expect("the point entity")[0].clone();
    let lines: Vec<Reference> = names[4..8]
        .iter()
        .map(|created| reference(&part, &created[0]))
        .collect();
    // In the boundary.
    let mut boundary = pieces(lines.clone(), Continuity::G0);
    boundary.push(MeowBoundary {
        piece: reference(&part, &point),
        continuity: Continuity::G0,
    });
    let error = meow(&mut part, boundary, Vec::new(), 0.5).expect_err("a point");
    assert!(
        matches!(&error, FeatureError::Sketch(SketchError::WrongEntityKind(name)) if *name == point),
        "{error:?}"
    );
    part.remove(part.features().len() - 1);
    // As a guide.
    let guides = vec![reference(&part, &point)];
    let error = meow(&mut part, pieces(lines, Continuity::G0), guides, 0.5).expect_err("a point");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::GuideNotCurve { guide }) if *guide == point),
        "{error:?}"
    );
}

#[test]
fn the_pieces_of_sides_that_run_on_beyond_the_corners_bound_the_fill_between_the_corners() {
    let mut part = new_part();
    sketch_on(&mut part, BasePlane::Top, &hash());
    let middles = middles(&part);
    let boundary = pieces(
        middles.iter().map(|name| reference(&part, name)).collect(),
        Continuity::G0,
    );
    assert!(boundary.iter().all(|b| b.piece.kind() == EntityKind::SketchPiece));
    let at = meow(&mut part, boundary, Vec::new(), MEOW_STRENGTH_DEFAULT).expect("a fill between the corners");
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let fill = world.body(*state.bodies().last().expect("the fill"));
    let face = fill.faces().next().expect("a face");
    // The face is named after the pieces, each edge after one of them: two pieces of one side are no twins.
    let text = face.name().to_text();
    assert!(middles.iter().all(|piece| text.contains(&piece.to_text())), "{text}");
    assert_eq!(fill.edges().count(), 4);
    for edge in fill.edges() {
        let text = edge.name().expect("named").to_text();
        assert_eq!(
            middles.iter().filter(|piece| text.contains(&piece.to_text())).count(),
            1,
            "{text}"
        );
    }
    // The fill spans the square between the corners, not the sides beyond them: its corners are those of the square.
    let frame = BasePlane::Top.frame(false);
    let mut corners: Vec<Vec3> = fill.vertices().map(|v| frame.local(v.point())).collect();
    corners.sort_by(|a, b| (a.x, a.y).partial_cmp(&(b.x, b.y)).expect("finite"));
    let square = [(0.0, 0.0), (0.0, 10.0), (20.0, 0.0), (20.0, 10.0)];
    assert_eq!(corners.len(), square.len());
    for (corner, (x, y)) in corners.iter().zip(square) {
        assert!(corner.coincides(Vec3::new(x, y, 0.0), 1e-9), "{corners:?}");
    }
}

/// Inserts a fill faired by `fairing` and regenerates it; its index or the error.
fn faired(
    part: &mut Part,
    boundary: Vec<MeowBoundary>,
    guides: Vec<Reference>,
    fairing: Fairing,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::MeowNurbs);
    let fill = MeowNurbsFeature::new(name, boundary, guides, MEOW_STRENGTH_DEFAULT).with_fairing(fairing);
    let at = part.insert(Feature::MeowNurbs(fill));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

#[test]
fn the_rim_of_open_walls_gets_a_dome_by_the_thin_plate() {
    // The walls stand round the gap below its rim: the thin plate closes it with a dome tangent to them, higher in its
    // middle than the rim.
    let mut part = box_walls();
    let rim = rim(&part);
    let boundary = pieces(rim.iter().map(|name| reference(&part, name)).collect(), Continuity::G1);
    let at = faired(&mut part, boundary, Vec::new(), Fairing::ThinPlate).expect("a dome");
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let cap = *state.bodies().last().expect("the cap");
    assert_eq!(world.body(cap).edges().count(), 4);
    let face = world.body(cap).faces().next().expect("a face");
    let pm_geometry::Surface::Nurbs(surface) = face.surface() else {
        panic!("a NURBS surface");
    };
    let top = surface.points().iter().fold(f64::MIN, |m, p| m.max(p.z));
    assert!(top > 10.5, "the dome's highest control point at {top}");
}

#[test]
fn a_fill_by_the_thin_plate_takes_no_guides() {
    let mut part = box_walls();
    let rim = rim(&part);
    let boundary = pieces(rim.iter().map(|name| reference(&part, name)).collect(), Continuity::G0);
    let guide = reference(&part, &rim[0]);
    let error = faired(&mut part, boundary, vec![guide], Fairing::ThinPlate).expect_err("guides");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::GuidesWithThinPlate)),
        "{error:?}"
    );
}
