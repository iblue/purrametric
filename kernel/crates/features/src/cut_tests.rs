//! Tests of the cut with surface feature over the part: a block cut by a sheet, by a plane and by a solid, on either
//! side of the tool; the tool that stays; a block that falls apart into pieces; and the failures a user can cause.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{Name, Reference, Token};
use pm_numerics::Vec3;
use pm_operations::BooleanError;
use pm_topology::{BodyId, BodyKind};

use crate::surface_tests::polyline;
use crate::tests::{Collect, rectangle};
use crate::tool_tests::{reference, region, sketch_on};
use crate::trim_tests::{add_sheet, bodies, extruded, named};
use crate::{
    BasePlane, BooleanFeature, BooleanSpec, CutWithSurfaceFeature, Feature, FeatureError, OperationError,
    ParameterError, Part, PlaneChoice, ProfileResult, State, ToolOperation, TrimKeep, TrimTool,
};
use pm_face_algorithms::prelude::*;
use pm_oriented_geometry::prelude::*;

/// A part with the block over [−5, 5] × [−5, 5] × [0, 20], 2000 mm³; and its name.
fn block_part() -> (Part, Name) {
    let mut part = Part::new(Arc::new(Collect::default()));
    sketch_on(&mut part, BasePlane::Top, &rectangle(-5.0, -5.0, 10.0, 10.0));
    let profile = vec![region(&part, 0)];
    let block = extruded(&mut part, profile, 20.0, ProfileResult::Solid(ToolOperation::NewBody));
    (part, block)
}

/// Inserts a cut of `targets` at `tool` that keeps `keep` and regenerates it; its index or the error.
fn cut(part: &mut Part, targets: &[&Name], tool: TrimTool, keep: TrimKeep) -> Result<usize, FeatureError> {
    let targets = targets.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::CutWithSurface);
    let at = part.insert(Feature::CutWithSurface(CutWithSurfaceFeature::new(
        name, targets, tool, keep,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The volume and the centroid of the solid `body` of `state`.
fn mass(state: &State, body: BodyId) -> (f64, Vec3) {
    let properties = state.world().body(body).mass_properties(1e-9).expect("converges");
    (properties.volume, properties.centroid)
}

/// The x of the normal of the one face of the sheet `sheet` in the state after the last feature of `part`.
fn normal_x(part: &Part, sheet: &Name) -> f64 {
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let face = state
        .world()
        .body(named(state, sheet)[0])
        .faces()
        .next()
        .expect("a face");
    face.normal(face.inner_point()).x
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

#[test]
fn a_sheet_cuts_a_solid_on_either_side_and_stays_as_it_is() {
    // A wall in the plane x = 2, beyond the block on every side: in front of it lies the side its normal points to.
    let mut kept = Vec::new();
    for keep in [TrimKeep::Front, TrimKeep::Behind] {
        let (mut part, block) = block_part();
        let wall = add_sheet(&mut part, (2.0, -10.0), (2.0, 10.0), 30.0);
        let ahead = normal_x(&part, &wall) > 0.0;
        let tool = bodies(&part, &[&wall]);
        let at = cut(&mut part, &[&block], tool, keep).expect("the wall divides the block");
        let state = part.state_after(at).expect("computed");
        let world = state.world();
        let [solid] = named(state, &block)[..] else {
            panic!("the block keeps its name: {:?}", state.bodies());
        };
        assert_eq!(world.body(solid).kind(), BodyKind::Solid);
        assert_eq!(
            world.body(solid).faces().count(),
            6,
            "five pieces of its faces and the piece of the wall"
        );
        let wall_body = named(state, &wall)[0];
        let area = world.body(wall_body).area(1e-9).expect("converges");
        assert!(near(area, 20.0 * 30.0), "the wall is whole: {area}");
        let (volume, centroid) = mass(state, solid);
        let positive = ahead == (keep == TrimKeep::Front);
        let (expected, x) = if positive { (600.0, 3.5) } else { (1400.0, -1.5) };
        assert!(
            near(volume, expected) && near(centroid.x, x),
            "{keep:?}: {volume} at {centroid:?}"
        );
        kept.push(positive);
    }
    assert_ne!(kept[0], kept[1], "the two sides are the two parts");
}

#[test]
fn a_plane_cuts_a_solid_as_a_sheet_in_it_does() {
    // The plane Right, x = 0, against a wall in it that reaches beyond the block.
    for keep in [TrimKeep::Front, TrimKeep::Behind] {
        let (mut part, block) = block_part();
        let tool = TrimTool::Plane(PlaneChoice::Base(BasePlane::Right));
        let at = cut(&mut part, &[&block], tool, keep).expect("the plane divides the block");
        let by_plane = mass(
            part.state_after(at).expect("computed"),
            named(part.current(), &block)[0],
        );
        let plane_bodies = part.current().bodies().len();

        let (mut part, block) = block_part();
        let wall = add_sheet(&mut part, (0.0, -10.0), (0.0, 10.0), 30.0);
        let same = (normal_x(&part, &wall) > 0.0) == (BasePlane::Right.normal().x > 0.0);
        let side = match (same, keep) {
            (true, k) => k,
            (false, TrimKeep::Front) => TrimKeep::Behind,
            (false, TrimKeep::Behind) => TrimKeep::Front,
        };
        let tool = bodies(&part, &[&wall]);
        let at = cut(&mut part, &[&block], tool, side).expect("the wall divides the block");
        let by_sheet = mass(
            part.state_after(at).expect("computed"),
            named(part.current(), &block)[0],
        );
        assert!(near(by_plane.0, 1000.0), "{keep:?}: {}", by_plane.0);
        assert!(
            near(by_plane.0, by_sheet.0) && by_plane.1.coincides(by_sheet.1, 1e-6),
            "{keep:?}: {by_plane:?} against {by_sheet:?}"
        );
        assert_eq!(plane_bodies, 1, "the sheet in the plane is used up");
    }
}

#[test]
fn a_solid_cut_into_pieces_becomes_a_solid_per_piece() {
    // A U of walls on Top, (−2, 10) to (−2, −10) to (2, −10) to (2, 10), 30 high: its legs cross the block, its bottom
    // lies beside it. Outside the U lie two parts of the block, x < −2 and x > 2.
    let (mut part, block) = block_part();
    let names = sketch_on(
        &mut part,
        BasePlane::Top,
        &polyline(&[(-2.0, 10.0), (-2.0, -10.0), (2.0, -10.0), (2.0, 10.0)]),
    );
    let legs: Vec<Reference> = names[4..7].iter().map(|n| reference(&part, &n[0])).collect();
    let u = extruded(&mut part, legs, 30.0, ProfileResult::Surface);
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let left = state
        .world()
        .body(named(state, &u)[0])
        .faces()
        .find(|f| (f.point(f.inner_point()).x + 2.0).abs() < 1e-9)
        .expect("the left leg");
    let outside = if left.normal(left.inner_point()).x < 0.0 {
        TrimKeep::Front
    } else {
        TrimKeep::Behind
    };
    let tool = bodies(&part, &[&u]);
    let at = cut(&mut part, &[&block], tool, outside).expect("the U divides the block");
    let state = part.state_after(at).expect("computed");
    // The pieces are told apart at the end of the feature: one keeps the name of the block.
    let world = state.world();
    let pieces: Vec<BodyId> = state
        .bodies()
        .iter()
        .copied()
        .filter(|&b| world.body(b).kind() == BodyKind::Solid)
        .collect();
    assert_eq!(pieces.len(), 2, "{pieces:?}");
    assert_eq!(named(state, &block).len(), 1);
    for piece in pieces {
        let (volume, centroid) = mass(state, piece);
        assert!(
            near(volume, 600.0) && near(centroid.x.abs(), 3.5),
            "{volume} at {centroid:?}"
        );
    }
}

#[test]
fn several_tools_keep_what_lies_on_the_chosen_side_of_every_tool() {
    // Walls at x = −2 and x = 2 that face opposite ways: the slab between them lies in front of both where they face
    // each other and behind both where they face away; on the other side nothing lies on that side of both.
    let walls = || {
        let (mut part, block) = block_part();
        let left = add_sheet(&mut part, (-2.0, -10.0), (-2.0, 10.0), 30.0);
        let right = add_sheet(&mut part, (2.0, 10.0), (2.0, -10.0), 30.0);
        let toward = normal_x(&part, &left) > 0.0;
        assert_eq!(toward, normal_x(&part, &right) < 0.0, "the walls face opposite ways");
        let tool = bodies(&part, &[&left, &right]);
        (part, block, tool, toward)
    };
    let (mut part, block, tool, toward) = walls();
    let (slab, apart) = if toward {
        (TrimKeep::Front, TrimKeep::Behind)
    } else {
        (TrimKeep::Behind, TrimKeep::Front)
    };
    let at = cut(&mut part, &[&block], tool, slab).expect("the walls cut the block");
    let state = part.state_after(at).expect("computed");
    let [piece] = named(state, &block)[..] else {
        panic!("one piece: {:?}", state.bodies());
    };
    let (volume, centroid) = mass(state, piece);
    assert!(near(volume, 800.0) && near(centroid.x, 0.0), "{volume} at {centroid:?}");

    let (mut part, block, tool, _) = walls();
    match cut(&mut part, &[&block], tool, apart) {
        Err(FeatureError::Parameter(error)) => assert_eq!(error, ParameterError::NothingTrimmed(vec![block])),
        other => panic!("nothing lies on that side of both, got {other:?}"),
    }
}

#[test]
fn a_solid_tool_cuts_as_a_subtraction_that_keeps_the_tool() {
    // A second block over [0, 10] × [−5, 5] × [0, 20]: in front of it lies its outside.
    let second = |part: &mut Part| {
        sketch_on(part, BasePlane::Top, &rectangle(0.0, -5.0, 10.0, 10.0));
        let profile = vec![region(part, 0)];
        extruded(part, profile, 20.0, ProfileResult::Solid(ToolOperation::NewBody))
    };
    let (mut part, block) = block_part();
    let other = second(&mut part);
    let tool = bodies(&part, &[&other]);
    let at = cut(&mut part, &[&block], tool, TrimKeep::Front).expect("the second block overlaps");
    let state = part.state_after(at).expect("computed");
    let by_cut = mass(state, named(state, &block)[0]);
    assert!(
        near(mass(state, named(state, &other)[0]).0, 2000.0),
        "the tool is whole"
    );

    let (mut part, block) = block_part();
    let other = second(&mut part);
    let spec = BooleanSpec::Subtract {
        targets: vec![reference(&part, &block)],
        tools: vec![reference(&part, &other)],
        keep_tools: true,
    };
    let name = part.new_feature_name(Token::Boolean);
    let at = part.insert(Feature::Boolean(BooleanFeature::new(name, spec)));
    part.regenerate(at).expect("the subtraction regenerates");
    let state = part.state_after(at).expect("computed");
    let by_boolean = mass(state, named(state, &block)[0]);
    assert!(near(by_cut.0, 1000.0), "{by_cut:?}");
    assert!(near(by_cut.0, by_boolean.0) && by_cut.1.coincides(by_boolean.1, 1e-6));
}

#[test]
fn a_cut_names_what_it_cannot_cut() {
    let parameter = |result: Result<usize, FeatureError>| match result {
        Err(FeatureError::Parameter(error)) => error,
        other => panic!("a parameter error, got {other:?}"),
    };
    let right = || TrimTool::Plane(PlaneChoice::Base(BasePlane::Right));

    // Nothing to cut, and nothing to cut at.
    let (mut part, _) = block_part();
    assert_eq!(
        parameter(cut(&mut part, &[], right(), TrimKeep::Front)),
        ParameterError::TooFewBodies { count: 0 }
    );
    let (mut part, block) = block_part();
    assert_eq!(
        parameter(cut(&mut part, &[&block], TrimTool::Bodies(Vec::new()), TrimKeep::Front)),
        ParameterError::TooFewBodies { count: 0 }
    );

    // A sheet is not cut, and a body is not its own tool.
    let (mut part, _) = block_part();
    let wall = add_sheet(&mut part, (2.0, -10.0), (2.0, 10.0), 30.0);
    assert_eq!(
        parameter(cut(&mut part, &[&wall], right(), TrimKeep::Front)),
        ParameterError::NotSolid { body: wall.clone() }
    );
    let (mut part, block) = block_part();
    let tool = bodies(&part, &[&block]);
    assert_eq!(
        parameter(cut(&mut part, &[&block], tool, TrimKeep::Front)),
        ParameterError::BodyInBothRoles { body: block.clone() }
    );

    // A wall beside the block cuts nothing, on either side: the block would stay whole or go whole.
    for keep in [TrimKeep::Front, TrimKeep::Behind] {
        let (mut part, block) = block_part();
        let beside = add_sheet(&mut part, (50.0, -10.0), (50.0, 10.0), 30.0);
        let tool = bodies(&part, &[&beside]);
        assert_eq!(
            parameter(cut(&mut part, &[&block], tool, keep)),
            ParameterError::NothingTrimmed(vec![block.clone()])
        );
    }

    // A wall that ends inside the block does not divide it.
    let (mut part, block) = block_part();
    let low = add_sheet(&mut part, (2.0, -10.0), (2.0, 10.0), 10.0);
    let tool = bodies(&part, &[&low]);
    match cut(&mut part, &[&block], tool, TrimKeep::Front) {
        Err(FeatureError::Operation(failure)) => {
            assert!(
                matches!(&failure.error, OperationError::Boolean(e) if matches!(**e, BooleanError::NotDividing(_))),
                "{failure:?}"
            );
        }
        other => panic!("the boolean fails, got {other:?}"),
    }
}

#[test]
fn the_references_of_a_cut_are_those_of_its_tool_and_then_its_solids() {
    let (mut part, block) = block_part();
    let wall = add_sheet(&mut part, (2.0, -10.0), (2.0, 10.0), 30.0);
    let (target, tool) = (reference(&part, &block), reference(&part, &wall));
    let name = part.new_feature_name(Token::CutWithSurface);
    let mut by_body = CutWithSurfaceFeature::new(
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

    let by_plane = CutWithSurfaceFeature::new(
        name,
        vec![target.clone()],
        TrimTool::Plane(PlaneChoice::Base(BasePlane::Right)),
        TrimKeep::Front,
    );
    assert_eq!(by_plane.references(), vec![&target], "a base plane is no reference");
}
