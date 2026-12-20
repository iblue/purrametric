//! Tests of the end condition through all of the extrude over the part: where the end lies (the far side of the box of
//! the bodies plus the margin) in each direction and on both sides, which bodies it goes through for each result
//! kind, a cut through all against a blind cut long enough, and the failures without a body or with the part behind
//! the sketch.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{NameBody, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, sqrt};
use pm_sketch::SketchEdit;

use crate::prelude::*;
use crate::tests::{
    Collect, body_reference, circle, extrude_into, heights_of_last, locations_at, near, rectangle, roles_of, sketch_on,
};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, FeatureError, ParameterError, Part, PlaneChoice, State, THROUGH_ALL_MARGIN,
    ToolOperation,
};

/// A box from the rectangle (x, y, width, depth) on Top, extruded by `extent` into a new body of `part`; the index of
/// the extrusion.
fn box_on_top(part: &mut Part, (x, y, width, depth): (f64, f64, f64, f64), extent: ExtrudeExtent) -> usize {
    let sketch = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &rectangle(x, y, width, depth));
    extrude_into(part, sketch, &[0], extent, false, ToolOperation::NewBody).expect("the box extrudes")
}

/// A box 5 high from the rectangle (x, y, width, depth) on Top.
fn box_5_high(part: &mut Part, rect: (f64, f64, f64, f64)) -> usize {
    box_on_top(part, rect, ExtrudeExtent::OneSide(EndCondition::Blind(5.0)))
}

/// One side through all, along the normal of the sketch or against it.
fn through_all() -> ExtrudeExtent {
    ExtrudeExtent::OneSide(EndCondition::ThroughAll)
}

/// The length of a side through all where the bodies and the regions have a box with the edges `edges`, by the rule of
/// the feature.
fn through_length(edges: [f64; 3]) -> f64 {
    sqrt(edges.iter().map(|e| e * e).sum()) + THROUGH_ALL_MARGIN
}

/// The volume of the first body of `state`.
fn volume(state: &State) -> f64 {
    let body = state.world().body(state.bodies()[0]);
    body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume
}

/// The reference to the face `End` of the extrusion at `at`, its cap at the end.
fn end_face(part: &Part, at: usize) -> Reference {
    let state = part.state_after(at).expect("computed");
    let feature = part.features()[at].name();
    let face = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .find(|n| matches!(n.body(), NameBody::Created { creator, role: Token::End, .. } if creator == feature))
        .expect("the extrusion has its end cap");
    Reference::new(state, face).expect("the face exists")
}

/// Extrudes the first region of the sketch `edits` on the plane `placement` by `extent` (`flip` against the normal)
/// with `operation`, into `part`; the index of the extrusion or the error.
fn extrude_sketch(
    part: &mut Part,
    placement: PlaneChoice,
    edits: &[SketchEdit],
    extent: ExtrudeExtent,
    flip: bool,
    operation: ToolOperation,
) -> Result<usize, FeatureError> {
    let sketch = sketch_on(part, placement, edits);
    extrude_into(part, sketch, &[0], extent, flip, operation)
}

#[test]
fn a_cut_through_all_goes_through_the_block_as_a_blind_cut_long_enough() {
    // The block 20 × 10 × 5, a circle of radius 2 on its top cut downwards: a hole through it. The cut through all is
    // the special case of a blind cut longer than the block, and gives the same.
    let hole = 1000.0 - PI * 4.0 * 5.0;
    for extent in [through_all(), ExtrudeExtent::OneSide(EndCondition::Blind(50.0))] {
        let mut part = Part::new(Arc::new(Collect::default()));
        let block = box_5_high(&mut part, (0.0, 0.0, 20.0, 10.0));
        let scope = vec![body_reference(&part, block)];
        let top = PlaneChoice::On(end_face(&part, block));
        let at = extrude_sketch(
            &mut part,
            top,
            &circle(5.0, 5.0, 2.0),
            extent.clone(),
            true,
            ToolOperation::Remove(scope),
        )
        .expect("the hole is cut");
        let state = part.state_after(at).expect("computed");
        let feature = part.features()[at].name().clone();
        assert_eq!(state.bodies().len(), 1, "{extent:?}");
        assert_eq!(state.world().body(state.bodies()[0]).faces().count(), 7, "{extent:?}");
        assert_eq!(
            roles_of(state, &feature),
            vec![Token::Side],
            "{extent:?}: the start lay on the top and the end below the floor, both fell away"
        );
        assert!(
            (volume(state) - hole).abs() < 1e-6 * hole,
            "{extent:?}: {}",
            volume(state)
        );
    }
}

#[test]
fn an_end_through_all_lies_at_the_diagonal_of_the_box_of_the_part_and_the_regions() {
    let mut part = Part::new(Arc::new(Collect::default()));
    box_5_high(&mut part, (0.0, 0.0, 20.0, 10.0));
    // A new body beside the block, from Top upwards: the box of both is 45 × 10 × 5.
    let top = PlaneChoice::Base(BasePlane::Top);
    let beside = rectangle(40.0, 0.0, 5.0, 5.0);
    let at = extrude_sketch(
        &mut part,
        top.clone(),
        &beside,
        through_all(),
        false,
        ToolOperation::NewBody,
    )
    .expect("extrudes");
    let (low, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(low, 0.0), "{low}");
    assert!(near(high, through_length([45.0, 10.0, 5.0])), "{high}");
    assert!(
        matches!(
            locations_at(&part, at).as_slice(),
            [crate::ParameterLocation {
                geometry: crate::ParameterGeometry::Direction { .. },
                ..
            }]
        ),
        "an end through all shows its direction alone"
    );

    // Downwards from Top the block lies in the plane of the sketch, on no side the end goes to.
    part.set_rollback(at);
    let flat = extrude_sketch(&mut part, top, &beside, through_all(), true, ToolOperation::NewBody)
        .expect_err("nothing to go through");
    assert!(
        matches!(flat, FeatureError::Parameter(ParameterError::BodiesBehindSketch { distance }) if near(distance, 0.0)),
        "{flat:?}"
    );
}

#[test]
fn a_side_through_all_with_nothing_on_it_ends_at_the_sketch_beside_another_side() {
    // The block 20 × 10 × 5 lies above Top; below it there is nothing.
    let mut part = Part::new(Arc::new(Collect::default()));
    box_5_high(&mut part, (0.0, 0.0, 20.0, 10.0));
    let marker = part.features().len();
    let top = PlaneChoice::Base(BasePlane::Top);
    let beside = rectangle(40.0, 0.0, 5.0, 5.0);
    let m = through_length([45.0, 10.0, 5.0]);
    let cases = [
        (EndCondition::ThroughAll, EndCondition::ThroughAll, false, (0.0, m)),
        (EndCondition::ThroughAll, EndCondition::ThroughAll, true, (0.0, m)),
        (EndCondition::Blind(1.0), EndCondition::ThroughAll, false, (0.0, 1.0)),
        (EndCondition::ThroughAll, EndCondition::Blind(1.0), true, (0.0, 1.0)),
        (EndCondition::Blind(1.0), EndCondition::ThroughAll, true, (-1.0, m)),
    ];
    for (first, second, flip, (low, high)) in cases {
        part.set_rollback(marker);
        let extent = ExtrudeExtent::TwoSides {
            first: first.clone(),
            second: second.clone(),
        };
        let at =
            extrude_sketch(&mut part, top.clone(), &beside, extent, flip, ToolOperation::NewBody).expect("extrudes");
        let (got_low, got_high) = heights_of_last(part.state_after(at).expect("computed"));
        assert!(
            near(got_low, low) && near(got_high, high),
            "{first:?} {second:?} flip {flip}: {got_low} {got_high}"
        );
    }
}

#[test]
fn a_region_beyond_the_part_widens_the_box_of_an_end_through_all() {
    // A small block and a new body from a rectangle that sticks out of it far to the side: the rectangle counts.
    let mut part = Part::new(Arc::new(Collect::default()));
    box_on_top(
        &mut part,
        (0.0, 0.0, 0.3, 0.3),
        ExtrudeExtent::OneSide(EndCondition::Blind(0.3)),
    );
    let wide = rectangle(-50.0, 0.0, 100.0, 40.0);
    let top = PlaneChoice::Base(BasePlane::Top);
    let at = extrude_sketch(&mut part, top, &wide, through_all(), false, ToolOperation::NewBody).expect("extrudes");
    let (low, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(low, 0.0), "{low}");
    assert!(near(high, through_length([100.0, 40.0, 0.3])), "{high}");
}

#[test]
fn through_all_on_both_sides_reaches_past_both_far_sides_and_cuts_as_a_long_symmetric_cut() {
    // A block 20 × 10 from z = −5 to 5, cut by Top in its middle.
    let both = ExtrudeExtent::TwoSides {
        first: EndCondition::ThroughAll,
        second: EndCondition::ThroughAll,
    };
    let mut part = Part::new(Arc::new(Collect::default()));
    let block = box_on_top(&mut part, (0.0, 0.0, 20.0, 10.0), ExtrudeExtent::Symmetric(10.0));
    let m = through_length([45.0, 10.0, 10.0]);
    let top = PlaneChoice::Base(BasePlane::Top);
    let beside = rectangle(40.0, 0.0, 5.0, 5.0);
    let at = extrude_sketch(
        &mut part,
        top.clone(),
        &beside,
        both.clone(),
        false,
        ToolOperation::NewBody,
    )
    .expect("extrudes");
    let (low, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(low, -m) && near(high, m), "{low} {high}");

    part.set_rollback(at);
    let at = extrude_sketch(
        &mut part,
        top.clone(),
        &beside,
        through_all(),
        true,
        ToolOperation::NewBody,
    )
    .expect("extrudes");
    let (low, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(low, -m) && near(high, 0.0), "against the normal: {low} {high}");

    // Through all on both sides is the special case of a symmetric cut longer than the block.
    let hole = 2000.0 - PI * 4.0 * 10.0;
    for extent in [both, ExtrudeExtent::Symmetric(100.0)] {
        part.set_rollback(block + 1);
        let scope = vec![body_reference(&part, block)];
        let at = extrude_sketch(
            &mut part,
            top.clone(),
            &circle(5.0, 5.0, 2.0),
            extent.clone(),
            false,
            ToolOperation::Remove(scope),
        )
        .expect("the hole is cut");
        let state = part.state_after(at).expect("computed");
        assert!(
            (volume(state) - hole).abs() < 1e-6 * hole,
            "{extent:?}: {}",
            volume(state)
        );
        assert_eq!(state.world().body(state.bodies()[0]).faces().count(), 7, "{extent:?}");
    }
}

#[test]
fn an_end_through_all_has_the_length_of_every_body_whichever_it_changes() {
    // The block A 20 × 10 × 5 and a tower B 5 × 5 × 10 beside it.
    let mut part = Part::new(Arc::new(Collect::default()));
    let a = box_5_high(&mut part, (0.0, 0.0, 20.0, 10.0));
    box_on_top(
        &mut part,
        (40.0, 0.0, 5.0, 5.0),
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
    );
    let top = PlaneChoice::Base(BasePlane::Top);
    let boss = rectangle(4.0, 4.0, 3.0, 3.0);
    let marker = part.features().len();

    // Added to A: the length holds the tower too, though the boss is not united with it. The box is 45 × 10 × 10.
    let scope = vec![body_reference(&part, a)];
    let at = extrude_sketch(
        &mut part,
        top.clone(),
        &boss,
        through_all(),
        false,
        ToolOperation::Add(scope),
    )
    .expect("the boss is added");
    let state = part.state_after(at).expect("computed");
    assert_eq!(state.bodies().len(), 2);
    let high = state
        .world()
        .vertices()
        .iter()
        .map(|(_, v)| v.point())
        .filter(|p| p.x < 30.0)
        .fold(f64::MIN, |high, p| high.max(p.z));
    let length = through_length([45.0, 10.0, 10.0]);
    assert!(near(high, length), "the highest vertex of A: {high}");

    // A new body has the same length.
    part.set_rollback(marker);
    let at = extrude_sketch(&mut part, top, &boss, through_all(), false, ToolOperation::NewBody).expect("extrudes");
    let (_, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(high, length), "{high}");
}

#[test]
fn a_sketch_above_the_part_cuts_through_it_towards_it_and_fails_away_from_it() {
    // The block A 20 × 10 × 5, and a tower B 5 × 5 × 10 beside it whose top carries the sketch, 5 above A.
    let mut part = Part::new(Arc::new(Collect::default()));
    let a = box_5_high(&mut part, (0.0, 0.0, 20.0, 10.0));
    let b = box_on_top(
        &mut part,
        (40.0, 0.0, 5.0, 5.0),
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
    );
    let above = PlaneChoice::On(end_face(&part, b));
    let hole = circle(5.0, 5.0, 2.0);
    let marker = part.features().len();

    let scope = vec![body_reference(&part, a)];
    let at = extrude_sketch(
        &mut part,
        above.clone(),
        &hole,
        through_all(),
        true,
        ToolOperation::Remove(scope),
    )
    .expect("the hole is cut from above");
    let state = part.state_after(at).expect("computed");
    let a_body = state
        .bodies()
        .iter()
        .map(|&body| state.world().body(body))
        .find(|body| body.faces().count() == 7)
        .expect("A with a hole through it");
    let volume = a_body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume;
    let expected = 1000.0 - PI * 4.0 * 5.0;
    assert!((volume - expected).abs() < 1e-6 * expected, "{volume}");

    part.set_rollback(marker);
    let scope = vec![body_reference(&part, a)];
    let away = extrude_sketch(
        &mut part,
        above,
        &hole,
        through_all(),
        false,
        ToolOperation::Remove(scope),
    )
    .expect_err("A lies behind the sketch");
    assert!(
        matches!(away, FeatureError::Parameter(ParameterError::BodiesBehindSketch { distance }) if near(distance, -5.0)),
        "{away:?}"
    );
}

#[test]
fn an_end_through_all_without_a_body_fails() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let top = PlaneChoice::Base(BasePlane::Top);
    let lone = extrude_sketch(
        &mut part,
        top,
        &circle(0.0, 0.0, 2.0),
        through_all(),
        false,
        ToolOperation::NewBody,
    )
    .expect_err("nothing to go through");
    assert!(
        matches!(lone, FeatureError::Parameter(ParameterError::NoBodyToGoThrough)),
        "{lone:?}"
    );
}
