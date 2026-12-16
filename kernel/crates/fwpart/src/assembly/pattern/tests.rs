//! Tests of the translation of old patterns of components: a box copied about the z axis, its copies located where
//! the old regeneration left them.

use std::f64::consts::FRAC_PI_2;

use pm_assembly::{ExplodeMotion, Origin, Pose};
use pm_features::PatternLayout;
use pm_numerics::{Vec3, sin_cos};
use serde_json::{Value, json};

use super::super::tests::{X, Y, frame, old_box, old_insert, own_stop, translate};
use crate::TranslationError;
use crate::document::LOCATED_VERSION;

/// The placement of the box at x = 50 turned by `quarters` quarter turns about the z axis.
fn turned(quarters: f64) -> Value {
    let (s, c) = sin_cos(quarters * FRAC_PI_2);
    frame([50.0 * c, 50.0 * s, 0.0], [c, s, 0.0], [-s, c, 0.0])
}

/// The box F1 at x = 50 and the old circular pattern F2 of it, 4 about the z axis, with the further fields `extra`
/// and its copies located at `copies`.
fn ring(copies: Value, extra: Value) -> Vec<Value> {
    let mut pattern = json!({
        "id": "F2", "type": "cpattern", "name": "Ring", "seeds": [], "bodies": [{"face": "F2.C1@F1.1"}],
        "axis": {"kind": "axis", "axis": "z"}, "angle": 360, "count": 4, "equal": true,
        "located": {"copies": copies}
    });
    if let (Some(fields), Some(target)) = (extra.as_object(), pattern.as_object_mut()) {
        target.extend(fields.clone());
    }
    vec![old_insert("F1", "Box", old_box(5.0), [50.0, 0.0, 0.0], X, Y), pattern]
}

/// The copies of the ring where the old pattern put them: the copy k turned by k quarters.
fn copies_in_place() -> Value {
    json!({"F1.1@F2.1": turned(1.0), "F1.1@F2.2": turned(2.0), "F1.1@F2.3": turned(3.0)})
}

#[test]
fn an_old_pattern_of_a_component_is_a_component_pattern_where_its_copies_stand() {
    let translated = translate(ring(copies_in_place(), Value::Null), Value::Null).expect("translated");
    assert!(translated.stops.is_empty(), "{:?}", translated.stops);
    let document = &translated.document;
    let assembly = document.root_assembly();
    assert_eq!((assembly.components().len(), assembly.patterns().len()), (1, 1));
    let members = document.members(document.root()).0;
    let mut instances: Vec<(u32, u32)> = members
        .iter()
        .filter_map(|m| match m.origin {
            Origin::PatternInstance { index, .. } => Some(index),
            _ => None,
        })
        .collect();
    instances.sort_unstable();
    assert_eq!(instances, [(2, 1), (3, 1), (4, 1)]);
    let third = members
        .iter()
        .find(|m| matches!(m.origin, Origin::PatternInstance { index: (3, 1), .. }));
    let third = third.expect("the instance of the copy 2");
    assert!(third.pose.origin().dist(Vec3::new(-50.0, 0.0, 0.0)) < 1e-9);
}

#[test]
fn a_translated_ring_follows_the_seed_and_the_edited_count() {
    let mut document = translate(ring(copies_in_place(), Value::Null), Value::Null)
        .expect("translated")
        .document;
    let mut pattern = document.root_assembly().patterns()[0].clone();
    let seed = &pattern.seeds[0];
    let instance = document
        .members(document.root())
        .0
        .into_iter()
        .find(|m| matches!(m.origin, Origin::PatternInstance { index: (2, 1), .. }))
        .expect("the first copy")
        .name;
    document
        .move_component(seed, Pose::translation(Vec3::X * 60.0))
        .expect("moved");
    document.regenerate();
    let member = |d: &pm_assembly::AssemblyDocument| {
        d.members(d.root())
            .0
            .into_iter()
            .find(|m| m.name == instance)
            .expect("the same copy")
    };
    assert!(member(&document).pose.origin().dist(Vec3::Y * 60.0) < 1e-9);
    let PatternLayout::Circular { first, .. } = &mut pattern.layout else {
        panic!("a ring")
    };
    first.count = 2;
    document
        .edit_pattern(
            &pattern.name,
            pattern.seeds,
            pattern.layout,
            pattern.carriers,
            pattern.skipped,
        )
        .expect("edited");
    document.regenerate();
    assert_eq!(document.members(document.root()).0.len(), 2);
    assert!(member(&document).pose.origin().dist(-Vec3::X * 60.0) < 1e-9);
}

#[test]
fn a_moved_copy_keeps_all_seeds_at_every_index_as_fixed_components() {
    let mut copies = copies_in_place();
    for k in 1..=3 {
        let mut other = turned(f64::from(k));
        other["origin"][2] = json!(20);
        copies[format!("F3.1@F2.{k}")] = other;
    }
    let assembly = |copies| {
        let mut features = ring(copies, json!({"bodies":[{"face":"F2.C1@F1.1"},{"face":"F2.C1@F3.1"}]}));
        features.insert(1, old_insert("F3", "Plate", old_box(1.0), [50.0, 0.0, 20.0], X, Y));
        let result = translate(features, Value::Null).expect("translated");
        assert!(result.stops.is_empty(), "{:?}", result.stops);
        result.document
    };
    let patterned = assembly(copies.clone());
    assert_eq!(patterned.root_assembly().patterns()[0].seeds.len(), 2);
    let reference = patterned.members(patterned.root()).0;
    copies["F1.1@F2.2"]["origin"][2] = json!(30);
    let independent = assembly(copies);
    let root = independent.root_assembly();
    assert!(root.patterns().is_empty());
    assert_eq!(root.components().len(), reference.len());
    for (actual, original) in root.components()[2..].iter().zip(&reference[2..]) {
        assert!(actual.fixed);
        assert_eq!(actual.definition, original.definition);
        let mut expected = original.pose.origin();
        if matches!(&original.origin, Origin::PatternInstance { seed, index: (3,1), .. }
            if *seed == root.components()[0].name)
        {
            expected.z = 30.0;
        }
        assert!(actual.pose.origin().dist(expected) < 1e-9);
    }
}

#[test]
fn a_copy_turned_about_its_own_origin_keeps_the_turn() {
    let mut copies = copies_in_place();
    copies["F1.1@F2.1"] = frame([0.0, 50.0, 0.0], X, Y);
    let translated = translate(ring(copies, Value::Null), Value::Null).expect("translated");
    assert!(translated.stops.is_empty());
    let root = translated.document.root_assembly();
    assert!(root.patterns().is_empty());
    let first = &root.components()[1];
    assert!(first.fixed);
    assert!(first.pose.origin().dist(Vec3::Y * 50.0) < 1e-9);
    assert!(first.pose.apply_direction(Vec3::X).dist(Vec3::X) < 1e-9);
}

#[test]
fn a_linear_grid_keeps_skipped_numbers_and_the_sign_of_each_direction() {
    let shift = |x, y| frame([x, y, 0.0], X, Y);
    let pattern = json!({
        "id":"F2", "type":"lpattern", "bodies":[{"face":"F2.C1@F1.1"}],
        "dir":{"kind":"axis","axis":"x"}, "spacing":-30, "count":3,
        "dir2":{"kind":"axis","axis":"y"}, "spacing2":20, "count2":2, "reverse2":true,
        "skip":["2:1"], "located":{"copies":{
            "F1.1@F2.2":shift(-60.0,0.0), "F1.1@F2.3":shift(0.0,-20.0),
            "F1.1@F2.4":shift(-30.0,-20.0), "F1.1@F2.5":shift(-60.0,-20.0)
        }}
    });
    let features = vec![old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y), pattern];
    let spread = json!({"exploded":{"frozen":false,"factor":1.5}});
    let translated = translate(features, spread).expect("translated");
    assert!(translated.stops.is_empty(), "{:?}", translated.stops);
    let assembly = translated.document.root_assembly();
    assert_eq!(assembly.patterns()[0].skipped, [(2, 1)]);
    assert_eq!(assembly.explodes()[0].steps[0].moved.len(), 5);
}

#[test]
fn a_mate_and_an_exploded_key_reach_the_copies_through_their_marks() {
    let mut features = ring(copies_in_place(), Value::Null);
    // A lock of the copy 1 to the seed: the occurrences as a whole.
    features.push(json!({
        "id": "F3", "type": "mate", "kind": "lock", "a": "F2.C1@F1.1@F2.1", "b": "F2.C1@F1.1",
        "located": {"applied": {"swapped": false, "sign": 1, "held": {"kind": "lock"}}}
    }));
    let lumps = json!({
        "S:F1": {"name": "F2.C1@F1.1", "at": [60, 5, 5], "normal": [0, 0, 1]},
        "S:F2[1]": {"name": "F2.C1@F1.1@F2.1", "at": [-5, 60, 5], "normal": [0, 0, 1]},
        "S:F2[2]": {"name": "F2.C1@F1.1@F2.2", "at": [-60, -5, 5], "normal": [0, 0, 1]},
        "S:F2[3]": {"name": "F2.C1@F1.1@F2.3", "at": [5, -60, 5], "normal": [0, 0, 1]}
    });
    let extra = json!({
        "exploded": {"frozen": true, "offsets": {"S:F2[2]": [0, 0, 10]}},
        "located": {"version": LOCATED_VERSION, "lumps": lumps}
    });
    let translated = translate(features, extra).expect("translated");
    assert!(translated.stops.is_empty(), "{:?}", translated.stops);
    let document = &translated.document;
    let [mate] = document.root_assembly().mates() else {
        panic!("the lock");
    };
    let members = document.members(document.root()).0;
    let first = members
        .iter()
        .find(|m| matches!(m.origin, Origin::PatternInstance { index: (2, 1), .. }));
    let first = &first.expect("the instance of the copy 1").name;
    assert_eq!(mate.kind.pair()[0].path().map(|p| p.first()), Some(first));
    let view = &document.root_assembly().explodes()[0];
    let ExplodeMotion::Translate { distance, .. } = view.steps[0].motion else {
        panic!("a translation");
    };
    assert!((distance - 10.0).abs() < 1e-12);
    let second = members
        .iter()
        .find(|m| matches!(m.origin, Origin::PatternInstance { index: (3, 1), .. }));
    assert_eq!(
        view.steps[0].moved[0].path.first(),
        &second.expect("the instance of the copy 2").name
    );
}

#[test]
fn a_wrong_copy_key_or_frame_leaves_the_assembly_at_the_seed() {
    let mut wrong = copies_in_place();
    let entries = wrong.as_object_mut().expect("an object");
    let last = entries.remove("F1.1@F2.3").expect("the third copy");
    entries.insert("F1.1@F2.4".into(), last);
    let mut malformed = copies_in_place();
    malformed["F1.1@F2.3"]["x"] = malformed["F1.1@F2.3"]["y"].clone();
    for copies in [wrong, malformed] {
        let translated = translate(ring(copies, Value::Null), Value::Null).expect("translated up to the pattern");
        assert_eq!(own_stop(&translated).1, "F2");
        let root = translated.document.root_assembly();
        assert_eq!(root.components().len(), 1);
        assert!(root.patterns().is_empty());
    }
}

#[test]
fn a_pattern_without_its_copies_located_or_of_features_ends_the_assembly() {
    let mut copies = copies_in_place();
    copies.as_object_mut().expect("an object").remove("F1.1@F2.3");
    let translated = translate(ring(copies, Value::Null), Value::Null).expect("translated as far as it goes");
    let (position, id, error) = own_stop(&translated);
    assert_eq!((position, id), (1, "F2"));
    assert!(matches!(error, TranslationError::Unresolved(_)), "{error:?}");
    let translated = translate(ring(copies_in_place(), json!({"seeds": ["F7"]})), Value::Null)
        .expect("translated as far as it goes");
    assert!(matches!(own_stop(&translated).2, TranslationError::Unsupported(_)));
    // A field the old pattern does not have.
    let translated =
        translate(ring(copies_in_place(), json!({"scale": 2})), Value::Null).expect("translated as far as it goes");
    assert!(matches!(own_stop(&translated).2, TranslationError::Unsupported(text) if text.contains("scale")));
}
