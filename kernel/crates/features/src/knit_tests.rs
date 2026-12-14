//! Tests of the knit feature over the part: walls, a bottom and a lid knit into a solid; an open result as a sheet;
//! the names that stay; faces side by side on one surface merged; and the failures a user can cause.

use pm_analysis::prelude::*;
use pm_naming::{Name, Reference, Token};
use pm_numerics::MAX_LOCAL_TOL;
use pm_operations::KnitError;
use pm_operations::MAX_KNIT_TOLERANCE;
use pm_topology::BodyKind;

use crate::parameter::FeatureParameter;
use crate::planar_tests::{at_height, box_walls, edges_where, last, new_part, planar};
use crate::tests::rectangle;
use crate::tool_tests::{reference, region, sketch_on};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, KnitFeature, KnitResult,
    OperationError, ParameterError, Part, ProfileResult, State, ToolOperation,
};

/// Inserts a knit feature of the bodies named `sheets` and regenerates it; its index or the error.
fn knit(part: &mut Part, sheets: &[Name], result: KnitResult) -> Result<usize, FeatureError> {
    knit_within(part, sheets, result, None)
}

/// Inserts a knit feature of the bodies named `sheets` with the tolerance of its own `tolerance` and regenerates it;
/// its index or the error.
fn knit_within(
    part: &mut Part,
    sheets: &[Name],
    result: KnitResult,
    tolerance: Option<f64>,
) -> Result<usize, FeatureError> {
    let sheets: Vec<Reference> = sheets.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::Knit);
    let at = part.insert(Feature::Knit(
        KnitFeature::new(name, sheets, result).with_tolerance(tolerance),
    ));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The names of the bodies of the state, in its order.
fn bodies(state: &State) -> Vec<Name> {
    let world = state.world();
    state
        .bodies()
        .iter()
        .map(|&body| world.body(body).name().clone())
        .collect()
}

/// A part with the walls over the rectangle of 20 by 10 on Top, 10 high, and planar surfaces on the edges of their
/// rim at the ground and, with `lid`, at the top: the bodies in this order.
fn box_of_sheets(lid: bool) -> Part {
    let mut part = box_walls();
    let heights: &[f64] = if lid { &[0.0, 10.0] } else { &[0.0] };
    for &height in heights {
        let rim = edges_where(last(&part), |e| e.lanes().count() == 1 && at_height(e, height));
        assert_eq!(rim.len(), 4);
        let boundary = rim.iter().map(|name| reference(&part, name)).collect();
        planar(&mut part, boundary).expect("the rim closes");
    }
    part
}

#[test]
fn walls_a_bottom_and_a_lid_become_a_solid_under_the_name_of_the_first() {
    let mut part = box_of_sheets(true);
    let before = last(&part).clone();
    let sheets = bodies(&before);
    assert_eq!(sheets.len(), 3);
    let faces_before: Vec<Name> = {
        let world = before.world();
        let mut names: Vec<Name> = before
            .bodies()
            .iter()
            .flat_map(|&body| world.body(body).faces())
            .map(|f| f.name().clone())
            .collect();
        names.sort();
        names
    };
    let at = knit(&mut part, &sheets, KnitResult::Solid).expect("the sheets close");
    let state = part.state_after(at).expect("computed");
    assert_eq!(
        bodies(state),
        vec![sheets[0].clone()],
        "one body, that of the first sheet"
    );
    let world = state.world();
    let body = world.body(state.bodies()[0]);
    assert_eq!(body.kind(), BodyKind::Solid);
    assert_eq!(
        (body.faces().count(), body.edges().count(), body.vertices().count()),
        (6, 12, 8)
    );
    let volume = body.mass_properties(1e-9).expect("converges").volume;
    assert!((volume - 2000.0).abs() < 1e-6, "{volume}");
    let mut faces: Vec<Name> = body.faces().map(|f| f.name().clone()).collect();
    faces.sort();
    assert_eq!(faces, faces_before, "every face is the face it was, by its name");
    assert!(body.edges().all(|e| e.name().is_some()) && body.vertices().all(|v| v.name().is_some()));
}

#[test]
fn two_planar_surfaces_side_by_side_on_one_plane_become_one_face_with_both_names() {
    // The squares 10 by 10 at x 0 and 10 on Top, each a planar surface of the region of its own sketch: they share the
    // edge at x = 10.
    let mut part = new_part();
    let mut faces = Vec::new();
    for x in [0.0, 10.0] {
        sketch_on(&mut part, BasePlane::Top, &rectangle(x, 0.0, 10.0, 10.0));
        let boundary = vec![region(&part, 0)];
        planar(&mut part, boundary).expect("a region bounds a face");
        let state = last(&part);
        let world = state.world();
        let body = world.body(*state.bodies().last().expect("a sheet"));
        faces.extend(body.faces().map(|f| f.name().clone()));
    }
    let sheets = bodies(last(&part));
    assert_eq!(sheets.len(), 2);
    let at = knit(&mut part, &sheets, KnitResult::Sheet).expect("the sheets share an edge");
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    assert_eq!(bodies(state), vec![sheets[0].clone()]);
    let body = world.body(state.bodies()[0]);
    // One face over both squares, its rim four edges: the two pieces of each long side join at the vertex between
    // them, which stays alone on one line.
    assert_eq!(
        (body.faces().count(), body.edges().count(), body.vertices().count()),
        (1, 4, 4)
    );
    let area = body.area(1e-9).expect("converges");
    assert!((area - 200.0).abs() < 1e-6, "{area}");
    let face = body.faces().next().expect("a face");
    assert_eq!(face.name(), &Name::merged(faces), "the face is named after both");
}

#[test]
fn an_open_result_is_a_sheet_and_fails_as_a_solid_with_its_rim() {
    let mut part = box_of_sheets(false);
    let sheets = bodies(last(&part));
    assert_eq!(sheets.len(), 2);
    let rim = edges_where(last(&part), |e| e.lanes().count() == 1 && at_height(e, 10.0));
    let at = knit(&mut part, &sheets, KnitResult::Sheet).expect("the bottom hangs on the walls");
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let body = world.body(state.bodies()[0]);
    assert_eq!((state.bodies().len(), body.kind()), (1, BodyKind::Sheet));
    assert_eq!(
        (body.faces().count(), body.edges().count(), body.vertices().count()),
        (5, 12, 8)
    );
    assert_eq!(
        edges_where(state, |e| e.lanes().count() == 1),
        rim,
        "the rim at the top is what it was"
    );
    // As a solid the same sheets fail, and the failure names the edges of the open rim.
    part.remove(at);
    let error = knit(&mut part, &sheets, KnitResult::Solid).expect_err("an open shell is no solid");
    let FeatureError::Operation(failure) = error else {
        panic!("{error:?}");
    };
    assert!(
        matches!(&failure.error, OperationError::Knit(e) if matches!(**e, KnitError::NotClosed(_))),
        "{failure:?}"
    );
    let mut named = failure.objects.clone();
    named.sort();
    assert_eq!(named, rim);
}

#[test]
fn a_solid_among_the_sheets_and_a_sheet_apart_are_refused_by_name() {
    // The walls and a block beside them.
    let mut part = box_walls();
    let walls = bodies(last(&part));
    sketch_on(&mut part, BasePlane::Top, &rectangle(50.0, 0.0, 10.0, 10.0));
    let name = part.new_feature_name(Token::Extrude);
    let profile = vec![region(&part, 0)];
    let at = part.insert(Feature::Extrude(ExtrudeFeature::new(
        name,
        profile,
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(at).expect("the block regenerates");
    let block = bodies(last(&part))
        .into_iter()
        .find(|b| !walls.contains(b))
        .expect("the block");
    let error = knit(&mut part, &[walls[0].clone(), block.clone()], KnitResult::Sheet).expect_err("a solid");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::NotSheet { body }) if *body == block),
        "{error:?}"
    );
    part.remove(part.features().len() - 1);
    // The walls and a planar surface far from them.
    sketch_on(&mut part, BasePlane::Top, &rectangle(100.0, 0.0, 10.0, 10.0));
    let boundary = vec![region(&part, 0)];
    planar(&mut part, boundary).expect("a region bounds a face");
    let far = bodies(last(&part))
        .into_iter()
        .rfind(|b| !walls.contains(b))
        .expect("the planar surface");
    let error = knit(&mut part, &[walls[0].clone(), far.clone()], KnitResult::Sheet).expect_err("apart");
    let FeatureError::Operation(failure) = error else {
        panic!("{error:?}");
    };
    assert!(
        matches!(&failure.error, OperationError::Knit(e) if matches!(**e, KnitError::Apart(_))),
        "{failure:?}"
    );
    assert_eq!(failure.objects, vec![far]);
}

/// The gap between the bottom and the walls of [`box_with_a_gap`], 3 · 10⁻⁴ mm.
const GAP: f64 = 3e-4;

/// A part with the walls of [`box_walls`], a lid on their rim at the top and a bottom sketched on Top [`GAP`] beside
/// their rim along x: the bodies in this order.
fn box_with_a_gap() -> Part {
    let mut part = box_walls();
    let rim = edges_where(last(&part), |e| e.lanes().count() == 1 && at_height(e, 10.0));
    let boundary = rim.iter().map(|name| reference(&part, name)).collect();
    planar(&mut part, boundary).expect("the rim closes");
    // From GAP to 20: the gap lies along the wall at x = 0, and the bottom meets the wall at x = 20.
    sketch_on(&mut part, BasePlane::Top, &rectangle(GAP, 0.0, 20.0 - GAP, 10.0));
    let gap = region(&part, 0);
    planar(&mut part, vec![gap]).expect("a region");
    part
}

#[test]
fn a_knit_with_a_tolerance_of_its_own_closes_a_gap_within_it() {
    // Without a tolerance the bottom stays apart where it lies beside the walls; with 4.1 · 10⁻⁴ the box closes.
    let mut part = box_with_a_gap();
    let sheets = bodies(last(&part));
    assert_eq!(sheets.len(), 3);
    assert!(knit(&mut part, &sheets, KnitResult::Solid).is_err());
    let failed = part.features().len() - 1;
    part.remove(failed);
    let at = knit_within(&mut part, &sheets, KnitResult::Solid, Some(4.1e-4)).expect("the box closes");
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let body = world.body(state.bodies()[0]);
    assert_eq!((body.kind(), body.faces().count()), (BodyKind::Solid, 6));
    let volume = body.mass_properties(1e-9).expect("converges").volume;
    assert!((volume - 2000.0).abs() < 1e-2, "{volume}");
}

#[test]
fn a_knit_at_the_largest_tolerance_keeps_every_tolerance_within_the_bound_of_the_world() {
    // The box with the gap knit at the largest tolerance a knit takes: the vertices it merges across the gap carry
    // their share and the gap, within the bound of every stored tolerance.
    let mut part = box_with_a_gap();
    let sheets = bodies(last(&part));
    let at = knit_within(&mut part, &sheets, KnitResult::Solid, Some(MAX_KNIT_TOLERANCE)).expect("the box closes");
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let body = world.body(state.bodies()[0]);
    assert!(body.vertices().all(|v| v.tolerance() <= MAX_LOCAL_TOL));
    assert!(body.edges().all(|e| e.tolerance() <= MAX_LOCAL_TOL));
}

#[test]
fn the_tolerance_of_a_knit_is_its_number_and_lies_within_the_bound() {
    let sheet = Reference::restore(pm_naming::EntityKind::Body, Name::numbered(None, Token::Body, 1));
    let mut feature = KnitFeature::new(Name::numbered(None, Token::Knit, 1), vec![sheet], KnitResult::Sheet);
    assert!(feature.numbers().is_empty());
    let mut feature = feature.with_tolerance(Some(4e-4));
    let numbers: Vec<FeatureParameter> = feature.numbers().into_iter().map(|(p, _)| p).collect();
    assert_eq!(numbers, vec![FeatureParameter::Tolerance]);
    for (tolerance, expected) in [
        (0.0, ParameterError::LengthNotPositive { length: 0.0 }),
        (
            0.01,
            ParameterError::ToleranceAboveBound {
                tolerance: 0.01,
                bound: MAX_KNIT_TOLERANCE,
            },
        ),
        // At the bound of every stored tolerance a knit would raise a merged vertex past it.
        (
            MAX_LOCAL_TOL,
            ParameterError::ToleranceAboveBound {
                tolerance: MAX_LOCAL_TOL,
                bound: MAX_KNIT_TOLERANCE,
            },
        ),
    ] {
        let mut part = box_with_a_gap();
        let sheets = bodies(last(&part));
        match knit_within(&mut part, &sheets, KnitResult::Sheet, Some(tolerance)) {
            Err(FeatureError::Parameter(error)) => assert_eq!(error, expected),
            other => panic!("{tolerance}: refused, got {other:?}"),
        }
    }
}
