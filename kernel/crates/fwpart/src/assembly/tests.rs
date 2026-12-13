//! Tests of the translation of old assembly files: small old assemblies written here, with the located placements the
//! earlier code base adds, translated and measured.

use std::sync::Arc;

use pm_assembly::{BomStructure, Content, ExplodeMotion};
use pm_numerics::Vec3;
use serde_json::{Value, json};

use super::super::document::{FORMAT, LOCATED_VERSION};
use super::*;
use crate::Cause;
use crate::tests::NoBugs;

/// The canonical bytes of a content for the tests: what the features, the assembly or the original are.
fn canonical(content: &Content) -> Vec<u8> {
    match content {
        Content::Part(part) => format!("{:?}", part.features()),
        Content::Assembly(assembly) => format!("{assembly:?}"),
        Content::Mirror { of } => format!("{of:?}"),
    }
    .into_bytes()
}

/// The located old file of `kind` with `features`, as the earlier code base writes it.
fn located(kind: &str, features: Vec<Value>) -> Value {
    json!({
        "format": FORMAT, "version": 1, "kind": kind, "located": {"version": LOCATED_VERSION}, "features": features
    })
}

/// The old box of 20 × 10 × `depth`: a rectangle on the old front plane extruded along +Z.
fn old_box(depth: f64) -> Value {
    located(
        "part",
        vec![
            json!({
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
            }),
            json!({"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": depth, "sketch": "F1"}),
        ],
    )
}

/// The old insert `id` of `part` named `name`, placed after the old regeneration at `origin` with the axes `x` and
/// `y`; `dx` is where the old mates started, which the translation does not take.
fn old_insert(id: &str, name: &str, part: Value, origin: [f64; 3], x: [f64; 3], y: [f64; 3]) -> Value {
    json!({
        "id": id, "type": "insertPart", "name": name, "part": part.to_string(), "dx": 999,
        "located": {"placed": {"origin": origin, "x": x, "y": y}}
    })
}

/// Translates the located old assembly of `features` and the further fields `extra`.
fn translate(features: Vec<Value>, extra: Value) -> Result<AssemblyTranslation, TranslationError> {
    let mut document = located("assembly", features);
    if let (Some(fields), Some(target)) = (extra.as_object(), document.as_object_mut()) {
        target.extend(fields.clone());
    }
    translate_assembly(&document.to_string(), Arc::new(NoBugs), &canonical)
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
    let inner = located(
        "assembly",
        vec![old_insert("F1", "Box", old_box(5.0), [0.0, 20.0, 0.0], X, Y)],
    );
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
        Err(TranslationError::Malformed(_))
    ));
    let skewed = old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, [0.1, 1.0, 0.0]);
    assert!(matches!(
        translate(vec![skewed], Value::Null),
        Err(TranslationError::Malformed(_))
    ));
}

#[test]
fn a_part_or_a_file_that_is_not_located_is_no_assembly() {
    let part = translate_assembly(&old_box(5.0).to_string(), Arc::new(NoBugs), &canonical);
    assert!(matches!(part, Err(TranslationError::Malformed(_))));
    // An assembly as the earlier application saved it: no marker, its kind told by its features there.
    let saved = json!({"format": FORMAT, "version": 1, "features": [{"id": "F1", "type": "insertPart"}]});
    let unlocated = translate_assembly(&saved.to_string(), Arc::new(NoBugs), &canonical);
    assert!(matches!(unlocated, Err(TranslationError::NotLocated)));
    // An embedded part that is not located refuses the assembly as a whole.
    let mut embedded = old_box(5.0);
    embedded.as_object_mut().expect("an object").remove("located");
    let refused = translate(vec![old_insert("F1", "Box", embedded, [0.0; 3], X, Y)], Value::Null);
    assert!(matches!(refused, Err(TranslationError::NotLocated)));
}

#[test]
fn an_embedded_part_whose_translation_stops_is_in_the_assembly_as_far_as_it_went() {
    let mut part = old_box(5.0);
    part["features"]
        .as_array_mut()
        .expect("a list")
        .push(json!({"id": "F3", "type": "pipeCut", "name": "Groove", "radius": 1, "edges": [], "faces": []}));
    let translated = translate(vec![old_insert("F1", "Box", part, [0.0; 3], X, Y)], Value::Null).expect("translated");
    let [stopped] = translated.stops.as_slice() else {
        panic!("one part stopped, got {:?}", translated.stops);
    };
    assert_eq!(stopped.part, "Box");
    assert_eq!(
        (stopped.stop.position, stopped.stop.id.as_str(), stopped.stop.left),
        (2, "F3", 0)
    );
    assert_eq!(stopped.stop.label.as_deref(), Some("Groove"));
    assert!(matches!(
        stopped.stop.cause,
        Cause::NotTranslated(TranslationError::Unsupported(_))
    ));
    // The box is there, built by the two features before the one that is not translated.
    let rows = translated.document.bom(BomStructure::PartsOnly);
    let volume = rows[0].volume.expect("a volume");
    assert!((volume - 1000.0).abs() < 1e-6, "{volume}");
}

#[test]
fn a_located_file_is_translated_by_its_kind_and_an_assembly_is_labelled_by_the_name_of_its_file() {
    let mut assembly = located("assembly", vec![old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y)]);
    assembly["name"] = json!("Frame");
    let crate::Translated::Assembly(translated) =
        crate::translate(&assembly.to_string(), Arc::new(NoBugs), &canonical).expect("translated")
    else {
        panic!("an assembly file is an assembly");
    };
    let document = &translated.document;
    assert_eq!(document.definition(document.root()).label, "Frame");
    let crate::Translated::Part(part) =
        crate::translate(&old_box(5.0).to_string(), Arc::new(NoBugs), &canonical).expect("translated")
    else {
        panic!("a part file is a part");
    };
    assert_eq!(part.part.features().len(), 2);
    // A file without a name gives a document without a label.
    let unnamed = translate(vec![old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y)], Value::Null)
        .expect("translated")
        .document;
    assert_eq!(unnamed.definition(unnamed.root()).label, "");
    assert!(matches!(
        crate::translate("{", Arc::new(NoBugs), &canonical),
        Err(TranslationError::Malformed(_))
    ));
}
