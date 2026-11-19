//! Tests of the trim surface feature over the part: a sheet trimmed at a plane, at another sheet and at a solid, on
//! either side of the tool; the tool that stays; the names the pieces keep; and the failures a user can cause.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{Name, Reference, Token};
use pm_operations::BooleanError;
use pm_sketch::SketchEdit;
use pm_topology::{BodyId, BodyKind};

use crate::surface_tests::polyline;
use crate::tests::{Collect, rectangle};
use crate::tool_tests::{reference, region, sketch_on};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, OperationError, ParameterError,
    Part, PlaneChoice, ProfileResult, State, ToolOperation, TrimKeep, TrimSurfaceFeature, TrimTool,
};
use pm_face_algorithms::prelude::*;
use pm_oriented_geometry::prelude::*;

/// Inserts an extrusion of `profile` by `length` that builds `result` and regenerates it; the name of its body.
fn extruded(part: &mut Part, profile: Vec<Reference>, length: f64, result: ProfileResult) -> Name {
    let name = part.new_feature_name(Token::Extrude);
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(length));
    let at = part.insert(Feature::Extrude(ExtrudeFeature::new(
        name, profile, extent, false, result,
    )));
    part.regenerate(at).expect("the extrusion regenerates");
    let state = part.state_after(at).expect("computed");
    let body = *state.bodies().last().expect("a new body");
    state.world().body(body).name().clone()
}

/// Adds a flat sheet over the line from `from` to `to` on Top, `height` high along z; the name of its body.
fn add_sheet(part: &mut Part, from: (f64, f64), to: (f64, f64), height: f64) -> Name {
    let edits: Vec<SketchEdit> = polyline(&[from, to]);
    let names = sketch_on(part, BasePlane::Top, &edits);
    let line = reference(part, &names[2][0]);
    extruded(part, vec![line], height, ProfileResult::Surface)
}

/// A part with the wall: a sheet in the plane y = 0 over x from −15 to 15 and z from 0 to 10; and its name.
fn wall_part() -> (Part, Name) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let name = add_sheet(&mut part, (-15.0, 0.0), (15.0, 0.0), 10.0);
    (part, name)
}

/// Inserts a trim of `targets` at `tool` that keeps `keep` and regenerates it; its index or the error.
fn trim(part: &mut Part, targets: &[&Name], tool: TrimTool, keep: TrimKeep) -> Result<usize, FeatureError> {
    let targets = targets.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::TrimSurface);
    let at = part.insert(Feature::TrimSurface(TrimSurfaceFeature::new(name, targets, tool, keep)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The tool of the bodies named `names` in the current state.
fn bodies(part: &Part, names: &[&Name]) -> TrimTool {
    TrimTool::Bodies(names.iter().map(|name| reference(part, name)).collect())
}

/// The bodies of `state` named `name`.
fn named(state: &State, name: &Name) -> Vec<BodyId> {
    let world = state.world();
    let bodies = state.bodies().iter().copied();
    bodies.filter(|&b| world.body(b).name() == name).collect()
}

/// The area of `body` and the range of x over its vertices.
fn extent(state: &State, body: BodyId) -> (f64, f64, f64) {
    let b = state.world().body(body);
    let (lo, hi) = b
        .vertices()
        .map(|v| v.point().x)
        .fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(x), hi.max(x)));
    (b.area(1e-9).expect("converges"), lo, hi)
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-8
}

#[test]
fn a_plane_trims_a_sheet_on_either_side_and_the_piece_keeps_its_names() {
    // The wall and the plane Right, x = 0: in front of it lies the side of its normal.
    let ahead = BasePlane::Right.normal().x > 0.0;
    for keep in [TrimKeep::Front, TrimKeep::Behind] {
        let (mut part, wall) = wall_part();
        let before = part.state_after(part.features().len() - 1).expect("computed");
        let body = named(before, &wall)[0];
        let face = before.world().body(body).faces().next().expect("a face").name().clone();
        let tool = TrimTool::Plane(PlaneChoice::Base(BasePlane::Right));
        let at = trim(&mut part, &[&wall], tool, keep).expect("the plane cuts the wall");
        let state = part.state_after(at).expect("computed");
        assert_eq!(state.bodies().len(), 1, "the sheet in the plane is used up");
        let [piece] = named(state, &wall)[..] else {
            panic!("the wall keeps its name: {:?}", state.bodies());
        };
        let world = state.world();
        assert_eq!(world.body(piece).kind(), BodyKind::Sheet);
        let faces: Vec<&Name> = world.body(piece).faces().map(|f| f.name()).collect();
        assert_eq!(faces, vec![&face], "the piece is the face it was cut from");
        assert!(
            world.body(piece).edges().all(|e| e.name().is_some()),
            "named at the end"
        );
        let (area, lo, hi) = extent(state, piece);
        assert!(near(area, 150.0), "{area}");
        let positive = ahead == (keep == TrimKeep::Front);
        let expected = if positive { (0.0, 15.0) } else { (-15.0, 0.0) };
        assert!(near(lo, expected.0) && near(hi, expected.1), "{keep:?}: {lo} to {hi}");
    }
}

#[test]
fn a_sheet_trims_a_sheet_and_stays_as_it_is() {
    // A sheet across the wall in the plane x = 5, higher than the wall: in front of it lies the side its normal
    // points to.
    let mut kept = Vec::new();
    for keep in [TrimKeep::Front, TrimKeep::Behind] {
        let (mut part, wall) = wall_part();
        let across = add_sheet(&mut part, (5.0, -10.0), (5.0, 10.0), 12.0);
        let before = part.state_after(part.features().len() - 1).expect("computed");
        let face = before
            .world()
            .body(named(before, &across)[0])
            .faces()
            .next()
            .expect("a face");
        let ahead = face.normal(face.inner_point()).x > 0.0;
        let tool = bodies(&part, &[&across]);
        let at = trim(&mut part, &[&wall], tool, keep).expect("the sheet cuts the wall");
        let state = part.state_after(at).expect("computed");
        assert_eq!(state.bodies().len(), 2);
        let (tool_area, ..) = extent(state, named(state, &across)[0]);
        assert!(near(tool_area, 20.0 * 12.0), "the tool is whole: {tool_area}");
        let (area, lo, hi) = extent(state, named(state, &wall)[0]);
        let positive = ahead == (keep == TrimKeep::Front);
        let expected = if positive {
            (100.0, 5.0, 15.0)
        } else {
            (200.0, -15.0, 5.0)
        };
        assert!(
            near(area, expected.0) && near(lo, expected.1) && near(hi, expected.2),
            "{keep:?}: {area} from {lo} to {hi}"
        );
        kept.push(positive);
    }
    assert_ne!(kept[0], kept[1], "the two sides are the two pieces");
}

#[test]
fn a_solid_trims_a_sheet_to_what_lies_outside_or_inside_it() {
    // A block over [−5, 5] × [−5, 5] × [0, 20] around the middle of the wall.
    for (keep, areas) in [(TrimKeep::Front, vec![100.0, 100.0]), (TrimKeep::Behind, vec![100.0])] {
        let (mut part, wall, block) = wall_and_block();
        let tool = bodies(&part, &[&block]);
        let at = trim(&mut part, &[&wall], tool, keep).expect("the block cuts the wall");
        let state = part.state_after(at).expect("computed");
        let world = state.world();
        let solid = named(state, &block)[0];
        let volume = world.body(solid).mass_properties(1e-9).expect("converges").volume;
        assert!(near(volume, 2000.0), "the block is whole: {volume}");
        let mut got: Vec<f64> = state
            .bodies()
            .iter()
            .filter(|&&b| world.body(b).kind() == BodyKind::Sheet)
            .map(|&b| extent(state, b).0)
            .collect();
        got.sort_by(f64::total_cmp);
        assert_eq!(got.len(), areas.len(), "{keep:?}: {got:?}");
        assert!(got.iter().zip(&areas).all(|(g, a)| near(*g, *a)), "{keep:?}: {got:?}");
    }
}

#[test]
fn a_trim_names_what_it_cannot_trim() {
    let parameter = |result: Result<usize, FeatureError>| match result {
        Err(FeatureError::Parameter(error)) => error,
        other => panic!("a parameter error, got {other:?}"),
    };
    let right = || TrimTool::Plane(PlaneChoice::Base(BasePlane::Right));

    // Nothing to trim, and nothing to trim at.
    let (mut part, _) = wall_part();
    assert_eq!(
        parameter(trim(&mut part, &[], right(), TrimKeep::Front)),
        ParameterError::TooFewBodies { count: 0 }
    );
    let (mut part, wall) = wall_part();
    assert_eq!(
        parameter(trim(&mut part, &[&wall], TrimTool::Bodies(Vec::new()), TrimKeep::Front)),
        ParameterError::TooFewBodies { count: 0 }
    );

    // A solid is not trimmed, and a body is not its own tool.
    let (mut part, _, block) = wall_and_block();
    assert_eq!(
        parameter(trim(&mut part, &[&block], right(), TrimKeep::Front)),
        ParameterError::NotSheet { body: block.clone() }
    );
    let (mut part, wall, _) = wall_and_block();
    let tool = bodies(&part, &[&wall]);
    assert_eq!(
        parameter(trim(&mut part, &[&wall], tool, TrimKeep::Front)),
        ParameterError::BodyInBothRoles { body: wall.clone() }
    );

    // A sheet beside the wall cuts nothing, on either side.
    for keep in [TrimKeep::Front, TrimKeep::Behind] {
        let (mut part, wall) = wall_part();
        let beside = add_sheet(&mut part, (50.0, -10.0), (50.0, 10.0), 12.0);
        let tool = bodies(&part, &[&beside]);
        assert_eq!(
            parameter(trim(&mut part, &[&wall], tool, keep)),
            ParameterError::NothingTrimmed(vec![wall.clone()])
        );
    }

    // A sheet that ends in the wall does not divide it.
    let (mut part, wall) = wall_part();
    let low = add_sheet(&mut part, (5.0, -10.0), (5.0, 10.0), 4.0);
    let tool = bodies(&part, &[&low]);
    match trim(&mut part, &[&wall], tool, TrimKeep::Front) {
        Err(FeatureError::Operation(failure)) => {
            assert!(
                matches!(&failure.error, OperationError::Boolean(e) if matches!(**e, BooleanError::NotDividing(_))),
                "{failure:?}"
            );
        }
        other => panic!("the boolean fails, got {other:?}"),
    }
}

/// A part with the wall and a block over [−5, 5] × [−5, 5] × [0, 20]; the names of the wall and of the block.
fn wall_and_block() -> (Part, Name, Name) {
    let (mut part, wall) = wall_part();
    sketch_on(&mut part, BasePlane::Top, &rectangle(-5.0, -5.0, 10.0, 10.0));
    let profile = vec![region(&part, 0)];
    let block = extruded(&mut part, profile, 20.0, ProfileResult::Solid(ToolOperation::NewBody));
    (part, wall, block)
}

#[test]
fn the_references_of_a_trim_are_those_of_its_tool_and_then_its_sheets() {
    let (mut part, wall) = wall_part();
    let across = add_sheet(&mut part, (5.0, -10.0), (5.0, 10.0), 12.0);
    let (target, tool) = (reference(&part, &wall), reference(&part, &across));
    let name = part.new_feature_name(Token::TrimSurface);
    let mut by_body = TrimSurfaceFeature::new(
        name.clone(),
        vec![target.clone()],
        TrimTool::Bodies(vec![tool.clone()]),
        TrimKeep::Behind,
    );
    assert_eq!(by_body.references(), vec![&tool, &target]);
    // Refreshed, each reference lands where it was read from.
    by_body.set_reference(0, target.clone());
    by_body.set_reference(1, tool.clone());
    assert_eq!(by_body.references(), vec![&target, &tool]);
    assert_eq!(by_body.keep(), TrimKeep::Behind);

    let by_plane = TrimSurfaceFeature::new(
        name,
        vec![target.clone()],
        TrimTool::Plane(PlaneChoice::Base(BasePlane::Right)),
        TrimKeep::Front,
    );
    assert_eq!(by_plane.references(), vec![&target], "a base plane is no reference");
}
