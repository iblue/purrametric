//! Tests of the trim surface feature over the part: a sheet trimmed at a plane, at another sheet and at a solid, on
//! either side of the tool; the tool that stays; the names the pieces keep; and the failures a user can cause.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Vec3, asin, sqrt};
use pm_operations::BooleanError;
use pm_sketch::{CircleEntity, EntityGeometry, SketchEdit};
use pm_topology::{BodyId, BodyKind};

use crate::seed_tests::{along_x, pattern};
use crate::surface_tests::polyline;
use crate::tests::{Collect, created, rectangle};
use crate::tool_tests::{reference, region, sketch_on};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, FeatureWarning, OperationError,
    ParameterError, Part, PlaneChoice, ProfileResult, Seed, State, ToolOperation, TrimKeep, TrimSurfaceFeature,
    TrimTool,
};
use pm_face_algorithms::prelude::*;
use pm_oriented_geometry::prelude::*;

/// Inserts an extrusion of `profile` by `length` that builds `result` and regenerates it; the name of its body.
pub(crate) fn extruded(part: &mut Part, profile: Vec<Reference>, length: f64, result: ProfileResult) -> Name {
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
pub(crate) fn add_sheet(part: &mut Part, from: (f64, f64), to: (f64, f64), height: f64) -> Name {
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
pub(crate) fn bodies(part: &Part, names: &[&Name]) -> TrimTool {
    TrimTool::Bodies(names.iter().map(|name| reference(part, name)).collect())
}

/// The bodies of `state` named `name`.
pub(crate) fn named(state: &State, name: &Name) -> Vec<BodyId> {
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
fn an_open_tube_cuts_a_patch_out_of_a_cylinder_sheet_that_reaches_beyond_its_rim() {
    // A cylinder of radius 10 about the normal of Front, 20 long, and a tube of rectangular section 6 × 8 from Top
    // along z, which ends at z = 0 above the lower half of the cylinder. There the nearest point of the tube says
    // nothing about a side of the sheet; the cuts decide both pieces.
    let (radius, length, half, depth): (f64, f64, f64, f64) = (10.0, 20.0, 3.0, 8.0);
    let patch = depth * 2.0 * radius * asin(half / radius);
    let whole = std::f64::consts::TAU * radius * length;
    for (keep, area) in [(TrimKeep::Behind, patch), (TrimKeep::Front, whole - patch)] {
        let mut part = Part::new(Arc::new(Collect::default()));
        let circle = [
            SketchEdit::AddPoint { position: Vec3::ZERO },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Circle(CircleEntity {
                    center: created(0),
                    radius,
                }),
                construction: false,
            },
        ];
        let names = sketch_on(&mut part, BasePlane::Front, &circle);
        let profile = vec![reference(&part, &names[1][0])];
        let cylinder = extruded(&mut part, profile, length, ProfileResult::Surface);
        // The cylinder runs from Front along its normal; the tube lies in the middle of its length.
        let middle = BasePlane::Front.normal().y * length / 2.0;
        let section = rectangle(-half, middle - depth / 2.0, 2.0 * half, depth);
        sketch_on(&mut part, BasePlane::Top, &section);
        let profile = vec![region(&part, 0)];
        let tube = extruded(&mut part, profile, 2.0 * radius, ProfileResult::Surface);
        let tool = bodies(&part, &[&tube]);
        let at = trim(&mut part, &[&cylinder], tool, keep).expect("the tube cuts the cylinder");
        let state = part.state_after(at).expect("computed");
        let [piece] = named(state, &cylinder)[..] else {
            panic!("{keep:?}: one piece of the cylinder remains: {:?}", state.bodies());
        };
        let got = state.world().body(piece).area(1e-9).expect("converges");
        assert!((got - area).abs() < 1e-6, "{keep:?}: {got} instead of {area}");
    }
}

#[test]
fn a_bent_sheet_whose_kink_lies_in_the_target_trims_it() {
    // A tool of two faces that meet at an angle along a line in the wall, at x = 5.
    let mut kept = Vec::new();
    for keep in [TrimKeep::Front, TrimKeep::Behind] {
        let (mut part, wall) = wall_part();
        let edits = polyline(&[(5.0, -10.0), (5.0, 0.0), (12.0, 10.0)]);
        let names = sketch_on(&mut part, BasePlane::Top, &edits);
        // Three points, then the two lines.
        let lines = vec![reference(&part, &names[3][0]), reference(&part, &names[4][0])];
        let bent = extruded(&mut part, lines, 12.0, ProfileResult::Surface);
        let tool = bodies(&part, &[&bent]);
        let at = trim(&mut part, &[&wall], tool, keep).expect("the bent sheet cuts the wall");
        let state = part.state_after(at).expect("computed");
        kept.push(extent(state, named(state, &wall)[0]).0);
    }
    kept.sort_by(f64::total_cmp);
    assert!(near(kept[0], 100.0) && near(kept[1], 200.0), "{kept:?}");
}

#[test]
fn a_plane_along_the_kink_of_a_bent_sheet_trims_it() {
    // A sheet of two faces that meet at an angle along the line x = 0, y = 0, and the plane Right through that line,
    // which the faces lie on either side of.
    let ahead = BasePlane::Right.normal().x > 0.0;
    for keep in [TrimKeep::Front, TrimKeep::Behind] {
        let mut part = Part::new(Arc::new(Collect::default()));
        let edits = polyline(&[(-10.0, -5.0), (0.0, 0.0), (10.0, -5.0)]);
        let names = sketch_on(&mut part, BasePlane::Top, &edits);
        let lines = vec![reference(&part, &names[3][0]), reference(&part, &names[4][0])];
        let bent = extruded(&mut part, lines, 10.0, ProfileResult::Surface);
        let tool = TrimTool::Plane(PlaneChoice::Base(BasePlane::Right));
        let at = trim(&mut part, &[&bent], tool, keep).expect("the plane divides the bent sheet at its kink");
        let state = part.state_after(at).expect("computed");
        let [piece] = named(state, &bent)[..] else {
            panic!("the sheet keeps its name: {:?}", state.bodies());
        };
        let (area, lo, hi) = extent(state, piece);
        let face = 10.0 * sqrt(125.0);
        assert!(near(area, face), "{area}");
        let positive = ahead == (keep == TrimKeep::Front);
        let expected = if positive { (0.0, 10.0) } else { (-10.0, 0.0) };
        assert!(near(lo, expected.0) && near(hi, expected.1), "{keep:?}: {lo} to {hi}");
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

    // A plane through the rim of the sheet, which lies on one side of it, cuts nothing, on either side: the rim stays a
    // rim.
    for keep in [TrimKeep::Front, TrimKeep::Behind] {
        let mut part = Part::new(Arc::new(Collect::default()));
        let wall = add_sheet(&mut part, (0.0, 0.0), (30.0, 0.0), 10.0);
        assert_eq!(
            parameter(trim(&mut part, &[&wall], right(), keep)),
            ParameterError::NothingTrimmed(vec![wall.clone()])
        );
    }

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

#[test]
fn a_copy_of_a_trim_whose_moved_tool_cuts_no_sheet_is_not_made_and_the_pattern_warns() {
    // The wall trimmed at a sheet across it in the plane x = −5, the part beyond x = −5 kept; the tool and the trim
    // patterned along x, 12 apart: the copy at x = 7 trims the wall again, the one at x = 19 lies beside it.
    let (mut part, wall) = wall_part();
    let across = add_sheet(&mut part, (-5.0, -10.0), (-5.0, 10.0), 12.0);
    let tool_feature = part.features().last().expect("the extrusion").name().clone();
    let before = part.state_after(part.features().len() - 1).expect("computed");
    let face = before
        .world()
        .body(named(before, &across)[0])
        .faces()
        .next()
        .expect("a face");
    let keep = if face.normal(face.inner_point()).x > 0.0 {
        TrimKeep::Front
    } else {
        TrimKeep::Behind
    };
    let tool = bodies(&part, &[&across]);
    let at = trim(&mut part, &[&wall], tool, keep).expect("the sheet cuts the wall");
    let trimmed = part.features()[at].name().clone();
    let at = pattern(
        &mut part,
        along_x(12.0, 3),
        Seed::Features(vec![tool_feature, trimmed.clone()]),
    )
    .expect("the copies are made where they cut");
    let state = part.state_after(at).expect("computed");
    assert_eq!(
        state.warnings(),
        &[FeatureWarning::CopyWithoutEffect {
            index: Some((3, 1)),
            feature: trimmed,
        }]
    );
    let (area, lo, hi) = extent(state, named(state, &wall)[0]);
    assert!(
        near(area, 80.0) && near(lo, 7.0) && near(hi, 15.0),
        "{area} from {lo} to {hi}"
    );
    assert_eq!(state.bodies().len(), 3, "the wall, the tool and its copy at x = 7");
}

#[test]
fn the_copies_of_a_trim_that_cut_one_sheet_again_name_what_they_split_apart_from_the_seed() {
    // Notches 4 wide cut 5 deep into the bottom of the wall by a block, the block and the trim patterned along x, 6
    // apart: three notches in the one wall, each copy splitting the rim the seed and the copies before it left.
    let (mut part, wall) = wall_part();
    sketch_on(&mut part, BasePlane::Top, &rectangle(-2.0, -5.0, 4.0, 10.0));
    let profile = vec![region(&part, 0)];
    let name = part.new_feature_name(Token::Extrude);
    let solid = ProfileResult::Solid(ToolOperation::NewBody);
    let extrude = ExtrudeFeature::new(name.clone(), profile, ExtrudeExtent::Symmetric(10.0), false, solid);
    let at = part.insert(Feature::Extrude(extrude));
    part.regenerate(at).expect("the block regenerates");
    let state = part.state_after(at).expect("computed");
    let block = state
        .world()
        .body(*state.bodies().last().expect("the block"))
        .name()
        .clone();
    let tool = bodies(&part, &[&block]);
    let at = trim(&mut part, &[&wall], tool, TrimKeep::Front).expect("the block cuts a notch");
    let trimmed = part.features()[at].name().clone();
    let at = pattern(&mut part, along_x(6.0, 3), Seed::Features(vec![name, trimmed])).expect("three notches");
    let state = part.state_after(at).expect("computed");
    let (area, lo, hi) = extent(state, named(state, &wall)[0]);
    assert!(
        near(area, 300.0 - 3.0 * 20.0) && near(lo, -15.0) && near(hi, 15.0),
        "{area} from {lo} to {hi}"
    );
}
