//! Tests of the copies made in one operation, on the block of the part tests (20 × 10 × 5 in the corner of the axes):
//! when they are and when the copies are made one after the other. That both give the same is asserted wherever they
//! are made at once, in every test of the crate ([`crate::seed_at_once::verify_at_once`]).

use std::cell::Cell;
use std::f64::consts::PI;

use pm_naming::Reference;
use pm_numerics::{asin, sqrt};
use pm_sketch::SketchEdit;

use crate::regeneration::Regeneration;
use crate::seed::Seeds;
use crate::seed_at_once::copies_at_once;
use crate::seed_tests::{along_x, hole, name_at, pattern, solids};
use crate::tests::{block, body_reference, circle, extrude_into, rectangle, sketch_on};
use crate::{
    AngularSpacing, AxisChoice, BaseAxis, BasePlane, CircularDirection, EndCondition, ExtrudeExtent, Feature,
    FeatureError, FeatureParameter, FeatureWarning, Part, PatternFeature, PatternLayout, PlaneChoice, Seed, State,
    ToolOperation, Variation, VariedNumber, Vary,
};

/// The copies of the pattern `pattern`, as the last feature of `part` would make them, in one operation.
fn at_once(part: &Part, pattern: &PatternFeature) -> Option<State> {
    let count = part.features().len();
    let inputs: Vec<State> = (0..count)
        .map(|at| part.state_before(at).expect("computed").clone())
        .collect();
    let feature = Feature::Pattern(pattern.clone());
    let input = part.state_after(count - 1).expect("computed");
    let operation = Cell::new(None);
    let mut ctx = Regeneration::new(&feature, input, part.features(), &inputs, &operation);
    let (seeds, copies) = pattern.copies(&mut ctx).expect("the pattern has copies");
    let Seeds::Features(seeds) = seeds else {
        panic!("a pattern of features")
    };
    let [seed] = seeds[..] else { panic!("one seed feature") };
    copies_at_once(&ctx, seed, &copies, false)
}

/// The pattern of the feature at `seed` with `layout`, not yet a feature of `part`.
fn pattern_of(part: &mut Part, seed: usize, layout: PatternLayout) -> PatternFeature {
    let seed = Seed::Features(vec![name_at(part, seed)]);
    let name = part.new_feature_name(layout.kind());
    PatternFeature::new(name, layout, seed, Vec::new(), false)
}

/// The block with an extrusion of `edits` on the Top plane to `end`, applied with `operation` to the block; the part
/// and the index of the extrusion.
fn block_with(
    edits: &[SketchEdit],
    end: EndCondition,
    operation: impl Fn(Vec<Reference>) -> ToolOperation,
) -> (Part, usize) {
    let mut part = block().part;
    let body = body_reference(&part, 1);
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), edits);
    let at = extrude_into(
        &mut part,
        sketch,
        &[0],
        ExtrudeExtent::OneSide(end),
        false,
        operation(vec![body]),
    )
    .expect("extrudes");
    (part, at)
}

#[test]
fn holes_apart_from_each_other_are_cut_in_one_operation() {
    let mut part = block().part;
    let seed = hole(&mut part);
    let row = pattern_of(&mut part, seed, along_x(5.0, 4));
    let state = at_once(&part, &row).expect("the holes lie apart");
    assert!(state.warnings().is_empty());
    let left = solids(&state);
    assert_eq!(left.len(), 1);
    let expected = 20.0 * 10.0 * 5.0 - 4.0 * PI * 5.0;
    assert!((left[0].0 - expected).abs() < 1e-3, "{} for {expected}", left[0].0);
}

#[test]
fn holes_side_by_side_oblique_to_the_axes_are_cut_in_one_operation() {
    // The hole of diameter 2 at (3, 5) and two copies towards the X axis on the circle about Z, 2.1 from one middle to
    // the next: along the line between two of them they lie apart, their boxes in space overlap.
    let mut part = block().part;
    let seed = hole(&mut part);
    let radius = sqrt(34.0);
    let row = PatternLayout::Circular {
        axis: AxisChoice::Base(BaseAxis::Z),
        flip: true,
        first: CircularDirection {
            spacing: AngularSpacing::Instance(2.0 * asin(2.1 / (2.0 * radius))),
            count: 3,
            increment: 0.0,
        },
        second: None,
    };
    let row = pattern_of(&mut part, seed, row);
    let state = at_once(&part, &row).expect("the holes lie apart");
    let left = solids(&state);
    assert_eq!(left.len(), 1);
    let expected = 20.0 * 10.0 * 5.0 - 3.0 * PI * 5.0;
    assert!((left[0].0 - expected).abs() < 1e-3, "{} for {expected}", left[0].0);
}

#[test]
fn one_copy_alone_is_made_the_general_way() {
    let mut part = block().part;
    let seed = hole(&mut part);
    let pair = pattern_of(&mut part, seed, along_x(5.0, 2));
    assert!(at_once(&part, &pair).is_none());
}

#[test]
fn copies_that_add_material_are_made_one_after_the_other() {
    let (mut part, seed) = block_with(
        &rectangle(2.0, 2.0, 2.0, 2.0),
        EndCondition::Blind(8.0),
        ToolOperation::Add,
    );
    let row = pattern_of(&mut part, seed, along_x(5.0, 3));
    assert!(at_once(&part, &row).is_none());
}

#[test]
fn holes_that_meet_or_touch_are_cut_one_after_the_other() {
    for spacing in [1.5, 2.0] {
        let mut part = block().part;
        let seed = hole(&mut part);
        let row = pattern_of(&mut part, seed, along_x(spacing, 3));
        assert!(at_once(&part, &row).is_none(), "spacing {spacing}");
    }
}

#[test]
fn copies_beside_the_body_are_left_out_and_the_others_cut_in_one_operation() {
    let mut part = block().part;
    let seed = hole(&mut part);
    // At x 3, 9 and 15 in the block, which ends at 20; at 21 touching its end from outside, at 27 and 33 beside it.
    let row = pattern_of(&mut part, seed, along_x(6.0, 6));
    let state = at_once(&part, &row).expect("the holes lie apart");
    let without: Vec<Option<(u32, u32)>> = state
        .warnings()
        .iter()
        .map(|warning| match warning {
            FeatureWarning::CopyWithoutEffect { index, feature } if *feature == name_at(&part, seed) => *index,
            other => panic!("{other:?}"),
        })
        .collect();
    assert_eq!(without, [Some((4, 1)), Some((5, 1)), Some((6, 1))]);
    let expected = 20.0 * 10.0 * 5.0 - 3.0 * PI * 5.0;
    let left = solids(&state)[0].0;
    assert!((left - expected).abs() < 1e-3, "{left} for {expected}");
}

#[test]
fn copies_that_all_lie_beside_the_body_leave_it_as_it_is() {
    let mut part = block().part;
    let seed = hole(&mut part);
    let before = solids(part.state_after(seed).expect("computed"))[0].0;
    let row = pattern_of(&mut part, seed, along_x(30.0, 3));
    let state = at_once(&part, &row).expect("nothing to cut");
    assert_eq!(state.warnings().len(), 2);
    assert!((solids(&state)[0].0 - before).abs() < 1e-9);
}

#[test]
fn copies_that_cut_a_body_in_two_or_divide_an_edge_are_made_one_after_the_other() {
    // A slot across the whole block, and a notch into its long edge at y = 0.
    for (y, depth) in [(-1.0, 12.0), (-1.0, 2.0)] {
        let (mut part, seed) = block_with(
            &rectangle(2.0, y, 1.0, depth),
            EndCondition::ThroughAll,
            ToolOperation::Remove,
        );
        let row = pattern_of(&mut part, seed, along_x(4.0, 4));
        assert!(at_once(&part, &row).is_none(), "depth {depth}");
        let seeds = Seed::Features(vec![name_at(&part, seed)]);
        let at = pattern(&mut part, along_x(4.0, 4), seeds).expect("patterns");
        let volume: f64 = solids(part.state_after(at).expect("computed"))
            .iter()
            .map(|(v, _)| v)
            .sum();
        let expected = 20.0 * 10.0 * 5.0 - 4.0 * 5.0 * (y + depth).min(10.0);
        assert!((volume - expected).abs() < 1e-6, "{volume} for {expected}");
    }
}

#[test]
fn a_copy_that_fails_is_told_by_its_index() {
    // A blind hole of depth 2, 1 less per instance: the third has no depth.
    let (mut part, seed) = block_with(&circle(3.0, 5.0, 1.0), EndCondition::Blind(2.0), ToolOperation::Remove);
    let row = pattern_of(&mut part, seed, along_x(5.0, 3)).with_vary(Vary {
        variations: vec![Variation {
            feature: name_at(&part, seed),
            number: VariedNumber::Parameter(FeatureParameter::Extent),
            increments: (-1.0, 0.0),
        }],
        modified: Vec::new(),
    });
    assert!(at_once(&part, &row).is_none());
    let at = part.insert(Feature::Pattern(row));
    let error = part.regenerate(at).expect_err("the third hole has no depth").error;
    assert!(
        matches!(
            &error,
            FeatureError::Instance {
                index: Some((3, 1)),
                ..
            }
        ),
        "{error:?}"
    );
}

#[test]
fn a_varied_depth_is_that_of_each_copy_cut_in_one_operation() {
    let (mut part, seed) = block_with(&circle(3.0, 5.0, 1.0), EndCondition::Blind(1.0), ToolOperation::Remove);
    let row = pattern_of(&mut part, seed, along_x(5.0, 3)).with_vary(Vary {
        variations: vec![Variation {
            feature: name_at(&part, seed),
            number: VariedNumber::Parameter(FeatureParameter::Extent),
            increments: (1.0, 0.0),
        }],
        modified: Vec::new(),
    });
    let state = at_once(&part, &row).expect("the holes lie apart");
    let left = solids(&state)[0].0;
    let expected = 20.0 * 10.0 * 5.0 - PI * (1.0 + 2.0 + 3.0);
    assert!((left - expected).abs() < 1e-3, "{left} for {expected}");
}
