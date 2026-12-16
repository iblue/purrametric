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
pub(super) fn canonical(content: &Content) -> Vec<u8> {
    match content {
        Content::Part(part) => format!("{:?}", part.features()),
        Content::Assembly(assembly) => format!("{assembly:?}"),
        Content::Mirror { of } => format!("{of:?}"),
    }
    .into_bytes()
}

/// The located old file of `kind` with `features`, as the earlier code base writes it.
pub(super) fn located(kind: &str, features: Vec<Value>) -> Value {
    json!({
        "format": FORMAT, "version": 1, "kind": kind, "located": {"version": LOCATED_VERSION}, "features": features
    })
}

/// The old part of the rectangles `rectangles` (`[x, y, width, depth]`) and the circles `circles` (`[x, y, radius]`)
/// of one sketch on the old front plane, extruded along +Z by `depth`: the extrude F2, its caps `F2.C0` at z = 0 and
/// `F2.C1` at z = `depth`.
pub(super) fn old_part(rectangles: &[[f64; 4]], circles: &[[f64; 3]], depth: f64) -> Value {
    let (mut points, mut entities) = (Vec::new(), Vec::new());
    for (k, &[x, y, w, d]) in rectangles.iter().enumerate() {
        let corners = [[x, y], [x + w, y], [x + w, y + d], [x, y + d]];
        for (i, [px, py]) in corners.iter().enumerate() {
            points.push(json!({"id": format!("p{k}_{i}"), "x": px, "y": py}));
        }
        for i in 0..4 {
            entities.push(json!({
                "id": format!("e{k}_{i}"), "type": "line", "p1": format!("p{k}_{i}"), "p2": format!("p{k}_{}", (i + 1) % 4)
            }));
        }
    }
    for (k, &[x, y, r]) in circles.iter().enumerate() {
        points.push(json!({"id": format!("c{k}"), "x": x, "y": y}));
        entities.push(json!({"id": format!("o{k}"), "type": "circle", "c": format!("c{k}"), "r": r}));
    }
    located(
        "part",
        vec![
            json!({
                "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
                "points": points, "entities": entities, "constraints": []
            }),
            json!({"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": depth, "sketch": "F1"}),
        ],
    )
}

/// The old box of 20 × 10 × `depth`: a rectangle on the old front plane extruded along +Z.
pub(super) fn old_box(depth: f64) -> Value {
    old_part(&[[0.0, 0.0, 20.0, 10.0]], &[], depth)
}

/// The located frame at `origin` with the axes `x` and `y`.
pub(super) fn frame(origin: [f64; 3], x: [f64; 3], y: [f64; 3]) -> Value {
    let z = Vec3::from(x).cross(Vec3::from(y));
    json!({"origin": origin, "x": x, "y": y, "z": [z.x, z.y, z.z]})
}

/// The old insert `id` of `part` named `name`, placed after the old regeneration at `origin` with the axes `x` and
/// `y`; `dx` is where the old mates started, which the translation does not take.
pub(super) fn old_insert(id: &str, name: &str, part: Value, origin: [f64; 3], x: [f64; 3], y: [f64; 3]) -> Value {
    json!({
        "id": id, "type": "insertPart", "name": name, "part": part.to_string(), "dx": 999,
        "located": {"placed": {"origin": origin, "x": x, "y": y}}
    })
}

/// Translates the located old assembly of `features` and the further fields `extra`.
pub(super) fn translate(features: Vec<Value>, extra: Value) -> Result<AssemblyTranslation, TranslationError> {
    let mut document = located("assembly", features);
    if let (Some(fields), Some(target)) = (extra.as_object(), document.as_object_mut()) {
        target.extend(fields.clone());
    }
    translate_assembly(&document.to_string(), Arc::new(NoBugs), &canonical)
}

/// The one stop of the assembly of the file in `translated`: the position, the id and the cause of the old feature.
pub(super) fn own_stop(translated: &AssemblyTranslation) -> (usize, &str, &TranslationError) {
    let own: Vec<&PartStop> = translated.stops.iter().filter(|s| s.part.is_none()).collect();
    let [stop] = own.as_slice() else {
        panic!("one stop of the assembly, got {:?}", translated.stops);
    };
    let Cause::NotTranslated(error) = &stop.stop.cause else {
        panic!("a feature of an assembly is not translated, got {:?}", stop.stop.cause);
    };
    (stop.stop.position, stop.stop.id.as_str(), error)
}

pub(super) const X: [f64; 3] = [1.0, 0.0, 0.0];
pub(super) const Y: [f64; 3] = [0.0, 1.0, 0.0];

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
    assert!(translated.stops.is_empty());
}

#[test]
fn an_insert_the_old_regeneration_failed_is_suppressed_at_its_placement_or_at_the_origin() {
    // Without its part (`InsertPartMissing`) and without a placement: an empty part at the origin.
    let mut missing = old_insert("F1", "Gone", Value::Null, [0.0; 3], X, Y);
    missing["part"] = Value::Null;
    missing["located"] = json!({"after": {"error": "insertPartMissing"}});
    // With its part, whose old regeneration failed (`InsertPartErrors`): the part as far as it translates.
    let mut erring = old_insert("F2", "Housing", old_box(2.0), [0.0; 3], X, Y);
    erring["located"] = json!({"after": {"error": "insertPartErrors"}});
    let mut suppressed = old_insert("F4", "Aside", old_box(3.0), [0.0, 40.0, 0.0], X, Y);
    suppressed["suppressed"] = json!(true);
    let translated = translate(
        vec![
            missing,
            erring,
            old_insert("F3", "Box", old_box(5.0), [7.0, 0.0, 0.0], X, Y),
            suppressed,
        ],
        json!({
            "exploded": {"frozen": true, "offsets": {"S:F2": [0, 0, 25], "S:F3": [0, 0, 25]}},
            "located": {"version": LOCATED_VERSION, "lumps": {
                "S:F3": {"name": "F2.C1@F3.1", "at": [17, 5, 5], "normal": [0, 0, 1]}
            }}
        }),
    )
    .expect("translated");
    assert!(translated.stops.is_empty(), "{:?}", translated.stops);
    let document = &translated.document;
    let components = document.root_assembly().components();
    let suppressed: Vec<bool> = components.iter().map(|c| c.suppressed).collect();
    assert_eq!(suppressed, [true, true, false, true]);
    assert!(components[0].pose.origin().dist(Vec3::ZERO) < 1e-12);
    assert!(components[3].pose.origin().dist(Vec3::new(0.0, 40.0, 0.0)) < 1e-12);
    let housing = document.definition(components[1].definition);
    let Content::Part(part) = &housing.content else {
        panic!("a part");
    };
    assert_eq!(part.features().len(), 2, "the part the failed insert held");
    let occurrences = document.occurrences();
    assert!(occurrences.list[0].suppressed && !occurrences.list[2].suppressed);
    let view = &document.root_assembly().explodes()[0];
    assert_eq!(view.steps.len(), 2);
    for (step, component) in view.steps.iter().zip(&components[1..=2]) {
        assert_eq!(step.moved[0].path.first(), &component.name);
        assert!(step.moved[0].body.is_none());
    }
    let shown = document.shown(&view.name).expect("shown");
    assert_eq!(shown.missing.len(), 1);
    assert_eq!(shown.missing[0].1.path.first(), &components[1].name);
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
    // The lumps of the old solid by their keys, each with a face of it, as the earlier code base locates them.
    let lumps = json!({
        "S:F1": {"name": "F2.C1@F1.1", "at": [10, 5, 5], "normal": [0, 0, 1]},
        "S:F2": {"name": "F2.C1@F2.1", "at": [10, 5, 11], "normal": [0, 0, 1]}
    });
    let frozen = translate(
        inserts(),
        json!({
            "exploded": {"frozen": true, "offsets": {"S:F2": [0, 0, 25], "S:F1": [0, 0, 0]}},
            "located": {"version": LOCATED_VERSION, "lumps": lumps}
        }),
    )
    .expect("translated");
    let view = &frozen.document.root_assembly().explodes()[0];
    let whole = translate(
        inserts(),
        json!({"exploded": {"frozen": true, "offsets": {"S:F2": [0, 0, 25], "S:F1": [0, 0, 0]}}}),
    )
    .expect("whole inserts also resolve without a lump table");
    assert_eq!(view.steps, whole.document.root_assembly().explodes()[0].steps);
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
fn an_exploded_key_moves_only_the_solid_of_its_located_face() {
    let part = old_part(&[[0.0, 0.0, 10.0, 10.0], [20.0, 0.0, 10.0, 10.0]], &[], 5.0);
    let insert = old_insert("F1", "Pair", part, [10.0, 0.0, 0.0], X, Y);
    let face = json!({"name": "F2.C1@F1.1", "at": [35, 5, 5], "normal": [0, 0, 1]});
    let view = json!({
        "exploded": {"frozen": true, "offsets": {"S:F1[2]": [0, 0, 25]}},
        "located": {"version": LOCATED_VERSION, "lumps": {"S:F1[2]": face}}
    });
    let translated = translate(vec![insert], view).expect("translated");
    let document = translated.document;
    let assembly = document.root_assembly();
    let moved = &assembly.explodes()[0].steps[0].moved[0];
    let component = &assembly.components()[0];
    assert_eq!(moved.path.first(), &component.name);
    let state = document.state(component.definition).expect("a regenerated part");
    let second = state.world().body(state.bodies()[1]);
    assert_eq!(moved.body.as_ref(), Some(second.name()));
}

#[test]
fn a_feature_that_is_not_translated_ends_the_assembly_before_it_and_its_exploded_view() {
    let pattern = json!({
        "id": "F3", "type": "cpattern", "name": "Ring", "seeds": [], "bodies": [{"face": "F2.C1@F2.1"}],
        "axis": {"kind": "axis", "axis": "z"}, "angle": 360, "count": 4, "equal": true
    });
    let translated = translate(
        vec![
            old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y),
            old_insert("F2", "Plate", old_box(1.0), [0.0, 0.0, 10.0], X, Y),
            pattern,
            old_insert("F4", "Late", old_box(2.0), [0.0, 0.0, 20.0], X, Y),
        ],
        json!({"exploded": {"frozen": true, "offsets": {"S:F2": [0, 0, 25], "S:F3[1]": [0, 0, 5]}}}),
    )
    .expect("translated as far as it goes");
    let (position, id, error) = own_stop(&translated);
    assert_eq!((position, id), (2, "F3"));
    assert!(matches!(error, TranslationError::Unresolved(_)), "{error:?}");
    assert_eq!(translated.stops[0].stop.left, 1);
    assert_eq!(translated.stops[0].stop.label.as_deref(), Some("Ring"));
    let document = &translated.document;
    assert_eq!(
        document.root_assembly().components().len(),
        2,
        "the inserts before the pattern"
    );
    assert!(document.root_assembly().explodes().is_empty());
    assert!(translated.notes.iter().any(|n| n.contains("exploded view")));
    // The same pattern suppressed did nothing in the old assembly: left out with a note, and the translation goes on.
    let mut aside = json!({"id": "F3", "type": "cpattern", "suppressed": true, "bodies": []});
    aside["located"] = json!({});
    let translated = translate(
        vec![
            old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y),
            aside,
            old_insert("F4", "Late", old_box(2.0), [0.0, 0.0, 20.0], X, Y),
        ],
        Value::Null,
    )
    .expect("translated");
    assert!(translated.stops.is_empty(), "{:?}", translated.stops);
    assert_eq!(translated.document.root_assembly().components().len(), 2);
    assert!(translated.notes.iter().any(|n| n.contains("did nothing")));
}

#[test]
fn an_insert_without_its_placement_or_with_an_unread_field_ends_the_assembly() {
    let mut unlocated = old_insert("F2", "Box", old_box(5.0), [0.0; 3], X, Y);
    unlocated["located"] = Value::Null;
    let skewed = old_insert("F2", "Box", old_box(5.0), [0.0; 3], X, [0.1, 1.0, 0.0]);
    let mut unread = old_insert("F2", "Box", old_box(5.0), [0.0; 3], X, Y);
    unread["scale"] = json!(2);
    for (insert, malformed) in [(unlocated, true), (skewed, true), (unread, false)] {
        let translated = translate(
            vec![old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y), insert],
            Value::Null,
        )
        .expect("translated as far as it goes");
        let (position, _, error) = own_stop(&translated);
        assert_eq!(position, 1);
        match (malformed, error) {
            (true, TranslationError::Malformed(_)) | (false, TranslationError::Unsupported(_)) => {}
            other => panic!("{other:?}"),
        }
        assert_eq!(translated.document.root_assembly().components().len(), 1);
    }
}

#[test]
fn what_is_wrong_before_any_feature_or_an_exploded_offset_not_placed_refuses_the_assembly() {
    let one = || vec![old_insert("F1", "Box", old_box(5.0), [0.0; 3], X, Y)];
    // A key the file does not locate.
    let lump = translate(
        one(),
        json!({"exploded": {"frozen": true, "offsets": {"S:F1[2]": [0, 0, 5]}}}),
    );
    assert!(matches!(lump, Err(TranslationError::Unsupported(_))));
    // An offset with a turn.
    let face = json!({"name": "F2.C1@F1.1", "at": [10, 5, 5], "normal": [0, 0, 1]});
    let turned = translate(
        one(),
        json!({
            "exploded": {"frozen": true, "offsets": {"S:F1": {"t": [0, 0, 5], "q": [0, 0, 1, 0]}}},
            "located": {"version": LOCATED_VERSION, "lumps": {"S:F1": face}}
        }),
    );
    assert!(matches!(turned, Err(TranslationError::Unsupported(text)) if text.contains("turn")));
    let rolled_back = translate(one(), json!({"rollback": 0}));
    assert!(matches!(rolled_back, Err(TranslationError::Unsupported(_))));
    let unknown = translate(one(), json!({"variables": [{"name": "w", "expr": "5"}]}));
    assert!(matches!(unknown, Err(TranslationError::Unsupported(text)) if text.contains("variables")));
    // The fields the translation judges without taking: an assembly with them translates.
    let judged = json!({"seq": 4, "counters": {"insertPart": 1}, "rollback": null, "material": "steel", "name": "A"});
    assert!(translate(one(), judged).is_ok());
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
        .push(json!({"id": "F3", "type": "dome", "name": "Cap", "faces": ["F2.C1"], "height": 1}));
    let translated = translate(vec![old_insert("F1", "Box", part, [0.0; 3], X, Y)], Value::Null).expect("translated");
    let [stopped] = translated.stops.as_slice() else {
        panic!("one part stopped, got {:?}", translated.stops);
    };
    assert_eq!(stopped.part.as_deref(), Some("Box"));
    assert_eq!(
        (stopped.stop.position, stopped.stop.id.as_str(), stopped.stop.left),
        (2, "F3", 0)
    );
    assert_eq!(stopped.stop.label.as_deref(), Some("Cap"));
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
