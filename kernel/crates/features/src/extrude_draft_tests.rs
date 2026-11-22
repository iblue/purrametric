//! Tests of the drafts of the extrude: a drafted side is a frustum from the start plane, the same names as the straight
//! extrusion, for one side, two sides of their own drafts and a symmetric extent whose halves both taper away from the
//! sketch, from a start offset, a cut through all and up to the next body; the failures of the angle, of a surface,
//! and of a draft that moves an edge to nothing.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::Token;
use pm_numerics::{LINEAR_RESOLUTION, tan};
use pm_operations::SweepError;

use crate::tests::{
    Collect, body_reference, circle, heights_of_last, near, rectangle, region_reference, roles_of, sketch_on,
};
use crate::{
    BasePlane, Draft, EndCondition, EndObject, ExtrudeExtent, ExtrudeFeature, ExtrudeStart, Feature, FeatureError,
    OperationError, ParameterError, Part, PlaneChoice, ProfileResult, State, ToolOperation,
};

fn new_part() -> Part {
    Part::new(Arc::new(Collect::default()))
}

/// The draft of the angle in degrees, outward or inward.
fn draft(degrees: f64, outward: bool) -> Draft {
    Draft {
        angle: degrees.to_radians(),
        outward,
    }
}

/// Extrudes the first region of the sketch at `sketch` by `extent` with the drafts and the start, building `result`;
/// the index of the extrusion or the error.
fn extrude_drafted(
    part: &mut Part,
    sketch: usize,
    extent: ExtrudeExtent,
    drafts: (Option<Draft>, Option<Draft>),
    start: ExtrudeStart,
    result: ProfileResult,
) -> Result<usize, FeatureError> {
    let region = region_reference(part, sketch, 0);
    let name = part.new_feature_name(Token::Extrude);
    let feature = ExtrudeFeature::new(name, vec![region], extent, false, result)
        .with_start(start)
        .with_drafts(drafts.0, drafts.1);
    let at = part.insert(Feature::Extrude(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// A new solid of the square of side 4 on Top extruded so.
fn square_extruded(
    extent: ExtrudeExtent,
    drafts: (Option<Draft>, Option<Draft>),
    start: ExtrudeStart,
) -> (Part, usize) {
    let mut part = new_part();
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 4.0, 4.0),
    );
    let result = ProfileResult::Solid(ToolOperation::NewBody);
    let at = extrude_drafted(&mut part, sketch, extent, drafts, start, result).expect("extrudes");
    (part, at)
}

/// The volume of the newest body of `state`.
fn volume(state: &State) -> f64 {
    let body = state.world().body(*state.bodies().last().expect("a body"));
    body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume
}

/// The volume of the frustum of a pyramid over the square of side `a`, `h` high, each side moving by `d` at the top.
fn frustum(a: f64, h: f64, d: f64) -> f64 {
    let b = a + 2.0 * d;
    h / 3.0 * (a * a + b * b + a * b)
}

fn assert_close(got: f64, expected: f64) {
    assert!((got - expected).abs() <= 1e-8 * expected, "{got} instead of {expected}");
}

#[test]
fn a_drafted_side_is_a_frustum_from_the_start_plane_with_the_names_of_the_straight_one() {
    let k = tan(10.0_f64.to_radians());
    let one = ExtrudeExtent::OneSide(EndCondition::Blind(3.0));
    for outward in [true, false] {
        let (part, at) = square_extruded(one.clone(), (Some(draft(10.0, outward)), None), ExtrudeStart::Sketch);
        let state = part.state_after(at).expect("computed");
        let d = if outward { 3.0 * k } else { -3.0 * k };
        assert_close(volume(state), frustum(4.0, 3.0, d));
        let feature = part.features()[at].name();
        assert_eq!(roles_of(state, feature), vec![Token::Side, Token::Start, Token::End]);
        let (straight, plain) = square_extruded(one.clone(), (None, None), ExtrudeStart::Sketch);
        let names = |part: &Part, at: usize| {
            let state = part.state_after(at).expect("computed");
            let mut names: Vec<String> = state.world().faces().iter().map(|(_, f)| f.name().to_text()).collect();
            names.sort();
            names
        };
        assert_eq!(
            names(&part, at),
            names(&straight, plain),
            "the faces keep their names under a draft"
        );
    }
}

#[test]
fn two_sides_have_drafts_of_their_own_and_a_symmetric_extent_tapers_both_halves_away_from_the_sketch() {
    let k = tan(10.0_f64.to_radians());
    let two = ExtrudeExtent::TwoSides {
        first: EndCondition::Blind(3.0),
        second: EndCondition::Blind(2.0),
    };
    let drafts = (Some(draft(10.0, true)), Some(draft(10.0, false)));
    let (part, at) = square_extruded(two.clone(), drafts, ExtrudeStart::Sketch);
    let state = part.state_after(at).expect("computed");
    assert_close(volume(state), frustum(4.0, 3.0, 3.0 * k) + frustum(4.0, 2.0, -2.0 * k));
    let (low, high) = heights_of_last(state);
    assert!(near(low, -2.0) && near(high, 3.0), "{low} {high}");
    // Only the first side drafted: the second is the straight prism.
    let (part, at) = square_extruded(two, (Some(draft(10.0, true)), None), ExtrudeStart::Sketch);
    let state = part.state_after(at).expect("computed");
    assert_close(volume(state), frustum(4.0, 3.0, 3.0 * k) + 32.0);

    let (part, at) = square_extruded(
        ExtrudeExtent::Symmetric(4.0),
        (Some(draft(10.0, false)), None),
        ExtrudeStart::Sketch,
    );
    let state = part.state_after(at).expect("computed");
    assert_close(volume(state), 2.0 * frustum(4.0, 2.0, -2.0 * k));
}

#[test]
fn a_draft_from_a_start_offset_has_the_start_plane_as_its_neutral_plane() {
    let k = tan(10.0_f64.to_radians());
    let one = ExtrudeExtent::OneSide(EndCondition::Blind(3.0));
    let (part, at) = square_extruded(one, (Some(draft(10.0, true)), None), ExtrudeStart::Offset(2.0));
    let state = part.state_after(at).expect("computed");
    assert_close(volume(state), frustum(4.0, 3.0, 3.0 * k));
    let (low, high) = heights_of_last(state);
    assert!(near(low, 2.0) && near(high, 5.0), "{low} {high}");
}

#[test]
fn a_drafted_cut_through_all_or_up_to_next_tapers_through_the_block() {
    // A block 10 × 10 × 5 on Top and a hole of radius 2 cut from Top up through it with a draft of 10°: a frustum of a
    // cone from radius 2 at the bottom to 2 ± 5·tan 10° at the top. The draft goes on to the reach of the side, beyond
    // the block: through all far enough to shrink an inward one to nothing, up to next just beyond the top.
    let k = tan(10.0_f64.to_radians());
    for (end, outward) in [
        (EndCondition::ThroughAll, true),
        (EndCondition::up_to(EndObject::Next), false),
    ] {
        let r = if outward { 2.0 + 5.0 * k } else { 2.0 - 5.0 * k };
        let hole = PI * 5.0 / 3.0 * (4.0 + 2.0 * r + r * r);
        let mut part = new_part();
        let base = sketch_on(
            &mut part,
            PlaneChoice::Base(BasePlane::Top),
            &rectangle(-5.0, -5.0, 10.0, 10.0),
        );
        let block = extrude_drafted(
            &mut part,
            base,
            ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
            (None, None),
            ExtrudeStart::Sketch,
            ProfileResult::Solid(ToolOperation::NewBody),
        )
        .expect("the block");
        let scope = vec![body_reference(&part, block)];
        let disc = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 2.0));
        let cut = extrude_drafted(
            &mut part,
            disc,
            ExtrudeExtent::OneSide(end.clone()),
            (Some(draft(10.0, outward)), None),
            ExtrudeStart::Sketch,
            ProfileResult::Solid(ToolOperation::Remove(scope)),
        )
        .expect("the hole");
        let state = part.state_after(cut).expect("computed");
        assert_close(volume(state), 500.0 - hole);
    }
}

#[test]
fn a_draft_angle_outside_a_right_angle_a_surface_and_a_draft_to_nothing_fail() {
    let mut part = new_part();
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 4.0, 4.0),
    );
    let one = ExtrudeExtent::OneSide(EndCondition::Blind(3.0));
    let solid = ProfileResult::Solid(ToolOperation::NewBody);
    for degrees in [0.0, 90.0, -5.0] {
        part.set_rollback(sketch + 1);
        let failed = extrude_drafted(
            &mut part,
            sketch,
            one.clone(),
            (Some(draft(degrees, true)), None),
            ExtrudeStart::Sketch,
            solid.clone(),
        )
        .expect_err("out of range");
        assert!(
            matches!(failed, FeatureError::Parameter(ParameterError::DraftAngleOutOfRange { angle })
                if angle == degrees.to_radians()),
            "{failed:?}"
        );
    }
    part.set_rollback(sketch + 1);
    let surface = extrude_drafted(
        &mut part,
        sketch,
        one.clone(),
        (Some(draft(5.0, true)), None),
        ExtrudeStart::Sketch,
        ProfileResult::Surface,
    )
    .expect_err("a contour has no outside");
    assert!(
        matches!(surface, FeatureError::Parameter(ParameterError::DraftOnSurface)),
        "{surface:?}"
    );
    // Inward by 45° over 3: the square of side 4 closes at the height 2 in a pyramid without a cap at the end, while
    // a rectangle 4 × 6 would end in a ridge, which the draft does not build.
    part.set_rollback(sketch + 1);
    let pyramid = extrude_drafted(
        &mut part,
        sketch,
        one.clone(),
        (Some(draft(45.0, false)), None),
        ExtrudeStart::Sketch,
        solid.clone(),
    )
    .expect("a pyramid");
    let state = part.state_after(pyramid).expect("computed");
    assert_close(volume(state), 16.0 * 2.0 / 3.0);
    assert_eq!(
        roles_of(state, part.features()[pyramid].name()),
        vec![Token::Side, Token::Start]
    );
    let long = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 4.0, 6.0),
    );
    let collapsed = extrude_drafted(
        &mut part,
        long,
        one,
        (Some(draft(45.0, false)), None),
        ExtrudeStart::Sketch,
        solid,
    )
    .expect_err("the rectangle ends in a ridge");
    assert!(
        matches!(&collapsed, FeatureError::Operation(failure)
            if matches!(failure.error, OperationError::Sweep(SweepError::DraftCollapses(_)))),
        "{collapsed:?}"
    );
}
