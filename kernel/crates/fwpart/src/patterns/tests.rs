//! Tests of the translation of old mirrors and patterns: small old parts on the block of the translation tests
//! (20 × 10 × 5 in the corner of the axes), translated and measured against the volumes the earlier kernel built of
//! the same parts.

use pm_expression::Number;
use pm_features::{AngularSpacing, Feature, FeatureParameter, OfTwo, PatternLayout, Seed};
use serde_json::{Value, json};

use super::skipped;
use crate::TranslationError;
use crate::document::OldFeature;
use crate::tests::{Translated, assert_volumes, block, drivers, translate, translate_with, volumes};

/// The old sketch `F3` of the circle of radius 1 about (`x`, `y`) on the old front plane, and the old cut `F4` of it
/// through the part along +Z.
fn hole(x: f64, y: f64) -> Vec<Value> {
    vec![
        json!({
            "id": "F3", "type": "sketch", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": x, "y": y}], "entities": [{"id": "e1", "type": "circle", "c": "c", "r": 1}],
            "constraints": []
        }),
        json!({"id": "F4", "type": "extrude", "op": "cut", "end": "through", "flip": true, "sketch": "F3"}),
    ]
}

/// The old plate: the square from (−10, −10) to (10, 10) on the old front plane extruded by 5 along +Z, the features
/// `F1`, `F2`.
fn plate() -> Vec<Value> {
    vec![
        json!({
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
            "points": [
                {"id": "p1", "x": -10, "y": -10}, {"id": "p2", "x": 10, "y": -10},
                {"id": "p3", "x": 10, "y": 10}, {"id": "p4", "x": -10, "y": 10}
            ],
            "entities": [
                {"id": "e1", "type": "line", "p1": "p1", "p2": "p2"}, {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"},
                {"id": "e3", "type": "line", "p1": "p3", "p2": "p4"}, {"id": "e4", "type": "line", "p1": "p4", "p2": "p1"}
            ],
            "constraints": []
        }),
        json!({"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": 5, "sketch": "F1"}),
    ]
}

/// The old reference to the base axis `axis`.
fn axis(axis: &str) -> Value {
    json!({"kind": "axis", "axis": axis})
}

/// The old part of the block and `features`, translated to its end without a failure.
fn on_block(features: Vec<Value>) -> Translated {
    let mut all = block();
    all.extend(features);
    let translation = translate(all).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    translation
}

/// The seed of the mirror or the pattern `feature`.
fn seed_of(feature: &Feature) -> &Seed {
    match feature {
        Feature::Pattern(pattern) => pattern.seed(),
        Feature::Mirror(mirror) => mirror.seed(),
        other => panic!("a mirror or a pattern, not {other:?}"),
    }
}

/// The layout of the pattern at `at` of a translation.
fn layout(translation: &Translated, at: usize) -> &PatternLayout {
    let Feature::Pattern(pattern) = &translation.part.features()[at] else {
        panic!("a pattern at {at}")
    };
    pattern.layout()
}

#[test]
fn a_linear_pattern_of_a_feature_copies_its_tools_along_both_directions() {
    let pattern = |dir2: Value| {
        let mut features = hole(3.0, 3.0);
        features.push(json!({
            "id": "F5", "type": "lpattern", "seeds": ["F4"], "dir": axis("x"), "spacing": 5, "count": 3,
            "dir2": dir2, "spacing2": 4, "count2": 2
        }));
        on_block(features)
    };
    let both = pattern(axis("y"));
    // The earlier kernel: six holes, 1000 − 30π.
    assert_volumes(&both, &[905.7522203923068]);
    let cut = both.part.features()[3].name().clone();
    assert_eq!(seed_of(&both.part.features()[4]), &Seed::Geometry(vec![cut]));
    let PatternLayout::Linear {
        second: Some(second), ..
    } = layout(&both, 4)
    else {
        panic!("two directions")
    };
    assert_eq!((second.spacing, second.count, second.flip), (4.0, 2, false));
    // Without `dir2` the old pattern had one direction, whatever its count and spacing: three holes, 1000 − 15π.
    let one = pattern(Value::Null);
    assert_volumes(&one, &[952.8761101961536]);
    assert!(matches!(layout(&one, 4), PatternLayout::Linear { second: None, .. }));
}

#[test]
fn a_part_pattern_keeps_its_sketch_line_as_the_direction() {
    let along = |dir: Value| {
        let mut features = hole(3.0, 3.0);
        features.push(json!({"id":"F5", "type":"lpattern", "seeds":["F4"], "dir":dir, "spacing":5, "count":3}));
        on_block(features)
    };
    let line = along(json!({"kind":"sketchLine", "sketch":"F1", "entity":"e1"}));
    assert_volumes(&line, &volumes(&along(axis("x"))));
    let PatternLayout::Linear { first, .. } = layout(&line, 4) else {
        panic!("a linear pattern")
    };
    assert!(matches!(first.direction, pm_features::AxisChoice::On(_)));
}

#[test]
fn a_negative_spacing_runs_the_other_way() {
    let pattern = |spacing: f64, reverse: bool| {
        let mut features = block();
        features.extend(hole(17.0, 5.0));
        features.push(json!({
            "id": "F5", "type": "lpattern", "seeds": ["F4"], "dir": axis("x"), "spacing": spacing, "count": 3,
            "reverse": reverse
        }));
        translate(features).expect("translated")
    };
    let back = pattern(-5.0, false);
    assert!(back.result.is_ok(), "{:?}", back.result);
    // The earlier kernel: the holes at 17, 12 and 7, 1000 − 15π.
    assert_volumes(&back, &[952.8761101961535]);
    let PatternLayout::Linear { first, .. } = layout(&back, 4) else {
        panic!("a linear pattern")
    };
    assert_eq!((first.spacing, first.flip), (5.0, true));
    // The same as the spacing reversed; reversed and negative, along the axis again.
    assert_eq!(layout(&pattern(5.0, true), 4), layout(&back, 4));
    let forth = pattern(-5.0, true);
    let PatternLayout::Linear { first, .. } = layout(&forth, 4) else {
        panic!("a linear pattern")
    };
    assert_eq!((first.spacing, first.flip), (5.0, false));
}

#[test]
fn a_negative_angle_turns_the_other_way() {
    let pattern = |angle: f64, reverse: bool| {
        let mut features = block();
        features.push(json!({
            "id": "F3", "type": "cpattern", "seeds": ["F2"], "axis": axis("z"), "count": 2, "angle": angle,
            "reverse": reverse
        }));
        translate(features).expect("translated")
    };
    let flip = |angle: f64, reverse: bool| {
        let translation = pattern(angle, reverse);
        let PatternLayout::Circular { flip, first, .. } = layout(&translation, 2) else {
            panic!("a circular pattern")
        };
        (*flip, first.spacing)
    };
    let (back, spacing) = flip(-90.0, false);
    assert!(back);
    assert_eq!(spacing, AngularSpacing::Equal(90.0_f64.to_radians()));
    assert_eq!(flip(90.0, true), flip(-90.0, false));
    assert!(!flip(-90.0, true).0);
}

#[test]
fn the_instances_skipped_are_those_whose_keys_the_old_pattern_matched() {
    let mut features = hole(3.0, 5.0);
    features.push(json!({
        "id": "F5", "type": "lpattern", "seeds": ["F4"], "dir": axis("x"), "spacing": 5, "count": 3,
        "skip": ["2:1", "1:1", "02:1", "3:2", "x:1", "2"]
    }));
    let translation = on_block(features);
    // The seed's key, which the old pattern never placed, and the keys written otherwise than it wrote them are left
    // out; an index beyond the layout stays, as the old key did.
    let Feature::Pattern(pattern) = &translation.part.features()[4] else {
        panic!("a pattern")
    };
    assert_eq!(pattern.skip(), &[(2, 1), (3, 2)]);
    // The earlier kernel: the holes at 3 and 13, 1000 − 10π.
    assert_volumes(&translation, &[968.5840734641025]);
}

#[test]
fn skipped_keys_are_read_as_the_old_pattern_wrote_them() {
    let keys = |skip: Value| {
        let json = json!({"id": "F5", "type": "lpattern", "skip": skip});
        skipped(&OldFeature::new(&json).expect("an old feature"))
    };
    assert_eq!(keys(json!(["4:2", "2:1"])), [(4, 2), (2, 1)]);
    // The seed, an index from 0, signs, leading zeros, spaces and other texts matched no instance.
    let none = json!([
        "1:1", "0:2", "2:0", "+2:1", "2:-1", "02:1", "2: 1", " 2:1", "2:1:1", "2", "", 2
    ]);
    assert!(keys(none).is_empty());
    assert!(keys(Value::Null).is_empty());
}

#[test]
fn the_copies_of_a_feature_that_made_a_solid_of_its_own_join_the_solids_they_touch() {
    let pattern = |spacing: f64| {
        on_block(vec![json!({
            "id": "F3", "type": "lpattern", "seeds": ["F2"], "dir": axis("x"), "spacing": spacing, "count": 2
        })])
    };
    // The earlier kernel: the copy 10 along overlaps the block and is united with it, 1500.
    let overlapping = pattern(10.0);
    assert_volumes(&overlapping, &[1500.0]);
    assert!(matches!(overlapping.part.features().last(), Some(Feature::Boolean(_))));
    // The copy 30 along stays a lump of its own.
    let apart = pattern(30.0);
    assert_volumes(&apart, &[1000.0, 1000.0]);
    assert!(matches!(apart.part.features().last(), Some(Feature::Pattern(_))));
}

#[test]
fn a_mirror_of_the_solid_joins_its_image_with_merge_and_keeps_it_apart_without() {
    let mirror = |merge: Value| {
        on_block(vec![json!({
            "id": "F3", "type": "mirror", "body": true, "merge": merge, "plane": {"kind": "std", "id": "right"}
        })])
    };
    // The earlier kernel: the image touches the block in the right plane and is united with it, also where `merge` is
    // missing; without it, the image stays a lump of its own.
    assert_volumes(&mirror(Value::Null), &[2000.0]);
    assert_volumes(&mirror(json!(true)), &[2000.0]);
    assert_volumes(&mirror(json!(false)), &[1000.0, 1000.0]);
    // A mirror of the solid reads neither seeds nor bodies.
    let ignoring = on_block(vec![json!({
        "id": "F3", "type": "mirror", "body": true, "seeds": ["F2"],
        "bodies": [{"face": "F2.C1", "at": [10, 5, 5]}], "plane": {"kind": "std", "id": "right"}
    })]);
    assert_volumes(&ignoring, &[2000.0]);
}

#[test]
fn a_mirror_of_a_mirror_copies_the_seed_of_the_first_and_its_image() {
    let translation = on_block(vec![
        json!({"id": "F3", "type": "mirror", "seeds": ["F2"], "plane": {"kind": "std", "id": "right"}}),
        json!({"id": "F4", "type": "mirror", "seeds": ["F3"], "plane": {"kind": "std", "id": "top"}}),
    ]);
    // The earlier kernel: the four blocks about the origin, united.
    assert_volumes(&translation, &[4000.0]);
    // The second mirror copies the first, not the union that joined its image to the block.
    let features = translation.part.features();
    let mirrors: Vec<&Feature> = features.iter().filter(|f| matches!(f, Feature::Mirror(_))).collect();
    assert_eq!(mirrors.len(), 2);
    assert_eq!(seed_of(mirrors[1]), &Seed::Geometry(vec![mirrors[0].name().clone()]));
}

#[test]
fn a_pattern_of_a_pattern_copies_its_seeds_and_their_copies() {
    let mut features = plate();
    features.extend(hole(3.0, 3.0));
    features.push(json!({"id": "F5", "type": "lpattern", "seeds": ["F4"], "dir": axis("x"), "spacing": 4, "count": 2}));
    features
        .push(json!({"id": "F6", "type": "cpattern", "seeds": ["F5"], "axis": axis("z"), "count": 4, "angle": 360}));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    // The earlier kernel: two holes in each quarter of the plate, 2000 − 40π.
    assert_volumes(&translation, &[1874.33629385641]);
}

#[test]
fn a_pattern_of_bodies_copies_each_as_a_body_of_its_own() {
    let translation = on_block(vec![json!({
        "id": "F3", "type": "lpattern", "seeds": [], "bodies": [{"face": "F2.C1", "at": [10, 5, 5]}],
        "dir": axis("x"), "spacing": 20, "count": 3
    })]);
    // The earlier kernel: three lumps that touch and stay apart.
    assert_volumes(&translation, &[1000.0, 1000.0, 1000.0]);
}

#[test]
fn the_fields_the_old_feature_did_not_read_in_its_case_pass() {
    // A mirror of features: the old one merged only images of sheets and of the solid, and its seeds named as copied
    // instead of trimmed again change nothing where none lies on its image.
    let mirror = on_block(vec![json!({
        "id": "F3", "type": "mirror", "seeds": ["F2"], "plane": {"kind": "std", "id": "right"}, "merge": false,
        "imagesNamed": ["F2"]
    })]);
    assert_volumes(&mirror, &[2000.0]);
    // Without `dir2` the old pattern read nothing of a second direction.
    let pattern = on_block(vec![json!({
        "id": "F3", "type": "lpattern", "seeds": ["F2"], "dir": axis("x"), "spacing": 30, "count": 2,
        "count2": 3, "spacing2": 7, "reverse2": true
    })]);
    assert_volumes(&pattern, &[1000.0, 1000.0]);
    // A field the old feature read in no case is not translated.
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "lpattern", "seeds": ["F2"], "dir": axis("x"), "spacing": 30, "count": 2, "twist": 1
    }));
    assert!(matches!(translate(features), Err(TranslationError::Unsupported(text)) if text.contains("twist")));
}

#[test]
fn seeds_of_more_than_one_kind_and_seeds_of_nothing_are_not_translated() {
    let pattern = |seeds: Value, bodies: Value| {
        let mut features = block();
        features.push(json!({
            "id": "F3", "type": "lpattern", "seeds": seeds, "bodies": bodies, "dir": axis("x"), "spacing": 30,
            "count": 2
        }));
        translate(features)
    };
    let body = json!([{"face": "F2.C1", "at": [10, 5, 5]}]);
    assert!(matches!(
        pattern(json!(["F2"]), body),
        Err(TranslationError::Unsupported(_))
    ));
    assert!(matches!(
        pattern(json!([]), json!([])),
        Err(TranslationError::Unresolved(_))
    ));
}

#[test]
fn the_count_of_a_pattern_follows_its_expression_and_a_count_that_is_not_whole_is_unsupported() {
    let variables = json!([{"name": "n", "expr": "3"}, {"name": "rows", "expr": "2"}, {"name": "half", "expr": "n/2"}]);
    let linear = |count: &str| {
        let mut features = block();
        features.push(json!({
            "id": "F3", "type": "lpattern", "seeds": ["F2"], "dir": {"kind": "axis", "axis": "x"},
            "spacing": 30, "count": count
        }));
        features
    };
    let translation = translate_with(variables.clone(), linear("=n")).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(
        drivers(&translation, 2),
        [(FeatureParameter::Count(OfTwo::First), "n".to_string())]
    );
    assert_eq!(
        translation.part.features()[2].number(FeatureParameter::Count(OfTwo::First)),
        Some(Number::Count(3))
    );
    let total: f64 = volumes(&translation).iter().sum();
    assert!((total - 3000.0).abs() < 1e-6 * 3000.0, "{total}");
    // The old code base rounded 1.5; the kernel takes no count that is not whole.
    assert!(matches!(
        translate_with(variables.clone(), linear("=half")),
        Err(TranslationError::Unsupported(_))
    ));
    // The count of the second direction is the second Count.
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "lpattern", "seeds": ["F2"], "dir": axis("x"), "spacing": 30, "count": "=n",
        "dir2": axis("y"), "spacing2": 20, "count2": "=rows"
    }));
    let translation = translate_with(variables.clone(), features).expect("translated");
    assert_eq!(
        drivers(&translation, 2),
        [
            (FeatureParameter::Count(OfTwo::First), "n".to_string()),
            (FeatureParameter::Count(OfTwo::Second), "rows".to_string())
        ]
    );
    // The count of a circular pattern is its first.
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "cpattern", "seeds": ["F2"], "axis": {"kind": "axis", "axis": "z"}, "count": "=n"
    }));
    let translation = translate_with(variables, features).expect("translated");
    assert_eq!(
        drivers(&translation, 2),
        [(FeatureParameter::Count(OfTwo::First), "n".to_string())]
    );
}
