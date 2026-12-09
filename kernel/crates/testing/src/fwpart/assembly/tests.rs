//! Tests of the translation of old assembly files: small old assemblies written here, with the located placements the
//! earlier code base adds, translated and measured.

use std::sync::Arc;

use pm_assembly::{BomStructure, Content, ExplodeMotion};
use pm_numerics::Vec3;
use serde_json::{Value, json};

use super::super::document::FORMAT;
use super::*;
use crate::translator::tests::NoBugs;

/// The old box of 20 × 10 × 5: a rectangle on the old front plane extruded along +Z.
fn old_box(depth: f64) -> Value {
    json!({"format": FORMAT, "version": 1, "features": [
        {
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
            "points": [
                {"id": "p1", "x": 0, "y": 0}, {"id": "p2", "x": 20, "y": 0},
                {"id": "p3", "x": 20, "y": 10}, {"id": "p4", "x": 0, "y": 10}
            ],
            "entities": [
                {"id": "e1", "type": "line", "p1": "p1", "p2": "p2"},
                {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"},
                {"id": "e3", "type": "line", "p1": "p3", "p2": "p4"},
                {"id": "e4", "type": "line", "p1": "p4", "p2": "p1"}
            ],
            "constraints": []
        },
        {"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": depth, "sketch": "F1"}
    ]})
}

/// The old insert `id` of `part` named `name`, placed after the old regeneration at `origin` with the axes `x` and
/// `y`; `dx` is where the old mates started, which the translation does not take.
fn old_insert(id: &str, name: &str, part: Value, origin: [f64; 3], x: [f64; 3], y: [f64; 3]) -> Value {
    json!({
        "id": id, "type": "insertPart", "name": name, "part": part.to_string(), "dx": 999,
        "located": {"placed": {"origin": origin, "x": x, "y": y}}
    })
}

/// Translates the old assembly of `features` and the further fields `extra`.
fn translate(features: Vec<Value>, extra: Value) -> Result<AssemblyTranslation, TranslationError> {
    let mut document = json!({"format": FORMAT, "version": 1, "kind": "assembly", "features": features});
    if let (Some(fields), Some(target)) = (extra.as_object(), document.as_object_mut()) {
        target.extend(fields.clone());
    }
    translate_fwassembly(&document.to_string(), "Old", Arc::new(NoBugs))
}

const X: [f64; 3] = [1.0, 0.0, 0.0];
const Y: [f64; 3] = [0.0, 1.0, 0.0];

#[test]
fn two_inserts_of_one_part_are_one_definition_at_their_located_placements() {
    let translated = translate(
        vec![
            old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y),
            old_insert("F2", "Box", old_box(5.0), [0.0, 0.0, 30.0], Y, [-1.0, 0.0, 0.0]),
            old_insert("F3", "Plate", old_box(1.0), [50.0, 0.0, 0.0], X, Y),
        ],
        json!({"stdRefs": {"front": true}}),
    )
    .expect("translated");
    let document = &translated.document;
    let parts = document
        .definitions()
        .filter(|(_, d)| matches!(d.content, Content::Part(_)))
        .count();
    assert_eq!(parts, 2, "equal contents are one definition");
    let components = document.root_assembly().components();
    assert_eq!(components.len(), 3);
    assert_eq!(components[0].definition, components[1].definition);
    assert_eq!((components[0].instance, components[1].instance), (1, 2));
    let turned = components[1].pose;
    assert!(
        turned.origin().dist(Vec3::new(0.0, 0.0, 30.0)) < 1e-12,
        "the located placement, not dx"
    );
    assert!(turned.apply_direction(Vec3::X).dist(Vec3::Y) < 1e-12);
    let rows = document.bom(BomStructure::PartsOnly);
    assert_eq!(rows[0].quantity, 2);
    let volume = rows[0].volume.expect("a volume");
    assert!((volume - 1000.0).abs() < 1e-6, "{volume}");
    assert!(translated.notes.iter().any(|n| n.contains("stdRefs")));
}

#[test]
fn an_insert_the_old_regeneration_failed_is_suppressed() {
    let mut failed = old_insert("F1", "Gone", Value::Null, [0.0; 3], X, Y);
    failed["part"] = Value::Null;
    failed["located"]["after"] = json!({"error": "InsertPartMissing"});
    let translated = translate(
        vec![failed, old_insert("F2", "Box", old_box(5.0), [0.0; 3], X, Y)],
        Value::Null,
    )
    .expect("translated");
    let components = translated.document.root_assembly().components();
    assert!(components[0].suppressed && !components[1].suppressed);
    let occurrences = translated.document.occurrences();
    assert!(occurrences.list[0].suppressed);
}

#[test]
fn a_nested_old_assembly_is_an_assembly_definition_sharing_its_part() {
    let inner = json!({"format": FORMAT, "version": 1, "features": [
        old_insert("F1", "Box", old_box(5.0), [0.0, 20.0, 0.0], X, Y)
    ]});
    let translated = translate(
        vec![
            old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y),
            old_insert("F2", "Inner", inner, [100.0, 0.0, 0.0], X, Y),
        ],
        Value::Null,
    )
    .expect("translated");
    let document = &translated.document;
    let kinds: Vec<&str> = document
        .definitions()
        .map(|(_, d)| match d.content {
            Content::Part(_) => "part",
            Content::Assembly(_) => "assembly",
            Content::Mirror { .. } => "mirror",
        })
        .collect();
    assert_eq!(
        kinds,
        vec!["assembly", "part", "assembly"],
        "the box is one definition at both levels"
    );
    let occurrences = document.occurrences();
    let nested = occurrences.list.last().expect("the box inside");
    assert!(nested.pose.origin().dist(Vec3::new(100.0, 20.0, 0.0)) < 1e-12);
}

#[test]
fn an_old_exploded_view_is_a_view_of_translations_or_of_one_spread() {
    let inserts = || {
        vec![
            old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y),
            old_insert("F2", "Plate", old_box(1.0), [0.0, 0.0, 10.0], X, Y),
        ]
    };
    let frozen = translate(
        inserts(),
        json!({"exploded": {"frozen": true, "offsets": {"S:F2": [0, 0, 25], "S:F1": [0, 0, 0]}}}),
    )
    .expect("translated");
    let view = &frozen.document.root_assembly().explodes()[0];
    assert_eq!(view.steps.len(), 1, "a zero offset moves nothing");
    let ExplodeMotion::Translate { direction, distance } = view.steps[0].motion else {
        panic!("a translation");
    };
    assert!(direction.dist(Vec3::Z) < 1e-12 && (distance - 25.0).abs() < 1e-12);
    let shown = frozen.document.shown(&view.name).expect("shown");
    assert!(shown.shown[1].pose.origin().dist(Vec3::new(0.0, 0.0, 35.0)) < 1e-12);
    let spread = translate(inserts(), json!({"exploded": {"frozen": false, "factor": 1.5}})).expect("translated");
    let view = &spread.document.root_assembly().explodes()[0];
    assert!(matches!(view.steps[0].motion, ExplodeMotion::Spread { factor } if (factor - 1.5).abs() < 1e-12));
    assert_eq!(view.steps[0].moved.len(), 2);
}

#[test]
fn what_the_translation_leaves_out_makes_the_assembly_unsupported() {
    let mate = json!({"id": "F3", "type": "mate", "kind": "coincident"});
    let refused = translate(
        vec![old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y), mate],
        Value::Null,
    );
    assert!(matches!(refused, Err(TranslationError::Unsupported(_))));
    let lump = translate(
        vec![old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y)],
        json!({"exploded": {"frozen": true, "offsets": {"S:F1[2]": [0, 0, 5]}}}),
    );
    assert!(matches!(lump, Err(TranslationError::Unsupported(_))));
    let mut unlocated = old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y);
    unlocated["located"] = Value::Null;
    assert!(matches!(
        translate(vec![unlocated], Value::Null),
        Err(TranslationError::Syntax(_))
    ));
    let skewed = old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, [0.1, 1.0, 0.0]);
    assert!(matches!(
        translate(vec![skewed], Value::Null),
        Err(TranslationError::Syntax(_))
    ));
}

#[test]
fn an_old_assembly_is_told_by_its_kind_or_by_its_features() {
    let inferred = json!({"format": FORMAT, "features": [{"id": "F1", "type": "insertPart"}]});
    assert!(is_fwassembly(&inferred));
    assert!(!is_fwassembly(&old_box(5.0)));
    let mixed = json!({"features": [{"id": "F1", "type": "insertPart"}, {"id": "F2", "type": "extrude"}]});
    assert!(!is_fwassembly(&mixed), "a part with an insert is no assembly");
    assert!(is_fwassembly(&json!({"kind": "assembly", "features": []})));
}
