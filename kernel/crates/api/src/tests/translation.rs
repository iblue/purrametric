//! The tests of the files of the earlier application in the session: a located part or assembly file opened or
//! inserted as its translation, what the reply reports of it, and what is refused.

use pm_protocol::assembly::{AssemblyRequest, AssemblyView, ComponentSource};
use pm_protocol::translation::TranslationView;
use serde_json::{Value, json};

use super::*;
use crate::file::FileFormat;

/// The located file of the earlier application of `kind` with `features`, as the earlier code base writes it.
fn located(kind: &str, features: Vec<Value>) -> Value {
    json!({"format": "formwerk-part", "version": 1, "kind": kind, "located": {"version": 1}, "features": features})
}

/// The features of the old box of 20 × 10 × 5: a rectangle on the old front plane, extruded along +Z.
fn old_box() -> Vec<Value> {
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
        json!({"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": 5, "sketch": "F1"}),
    ]
}

/// The old fillet `id` of `radius` of the edge between the top of the box and its side from `e1`.
fn old_fillet(id: &str, radius: f64) -> Value {
    json!({
        "id": id, "type": "fillet", "radius": radius,
        "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]
    })
}

/// An old feature the kernel has no counterpart for, named "Groove".
fn old_pipe_cut(id: &str) -> Value {
    json!({"id": id, "type": "pipeCut", "name": "Groove", "radius": 1, "edges": [], "faces": []})
}

/// Opens `document` as the part of the session: the part and the report of its translation.
fn opened(ui: &mut Ui, document: &Value) -> (PartView, Option<TranslationView>) {
    let reply = ui.send(RequestBody::OpenPart {
        content: document.to_string(),
        quality: None,
    });
    match reply {
        ReplyBody::Part { part, translated, .. } => (part, translated.map(|report| *report)),
        other => panic!("not a part: {other:?}"),
    }
}

/// The assembly and the report of the translation of a reply of an assembly.
fn assembly_reply(body: ReplyBody) -> (AssemblyView, Option<TranslationView>) {
    match body {
        ReplyBody::Assembly {
            assembly, translated, ..
        } => (*assembly, translated.map(|report| *report)),
        other => panic!("not an assembly: {other:?}"),
    }
}

/// The code of the error a refused request of the model gives.
fn refused_code(error: RequestError) -> String {
    match error {
        RequestError::Refused { error } => error.code,
        other => panic!("not refused for a reason of the model: {other:?}"),
    }
}

#[test]
fn a_located_part_file_of_the_earlier_application_opens_as_its_translation_and_is_saved_as_a_part_of_the_kernel() {
    let mut ui = Ui::new();
    let (part, translated) = opened(&mut ui, &located("part", old_box()));
    assert_eq!(part.features.len(), 2);
    assert!(part.features.iter().all(|feature| feature.status == FeatureStatus::Ok));
    assert_eq!(part.rollback, 2);
    assert!(!part.can_undo, "an opened file is the first step of the history");
    // Every feature is in the part: the reply reports a translation without a stop.
    let report = translated.expect("the reply of a translated file carries the report");
    assert!(report.stops.is_empty() && report.notes.is_empty(), "{report:?}");
    // The part is saved in the format of the kernel, and that file opens without a translation.
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a part file");
    };
    assert_eq!(FileFormat::of(&content), Some(FileFormat::Part));
    let reply = Ui::new().send(RequestBody::OpenPart { content, quality: None });
    let ReplyBody::Part { part, translated, .. } = reply else {
        panic!("a part");
    };
    assert_eq!(part.features.len(), 2);
    assert_eq!(translated, None);
}

#[test]
fn a_translation_that_stops_opens_the_part_as_far_as_it_went_and_the_reply_says_where_and_why() {
    let mut features = old_box();
    features.push(old_pipe_cut("F3"));
    features.push(old_fillet("F4", 1.0));
    let mut ui = Ui::new();
    let (part, translated) = opened(&mut ui, &located("part", features));
    assert_eq!(part.features.len(), 2, "the box of the two features before the stop");
    assert!(part.features.iter().all(|feature| feature.status == FeatureStatus::Ok));
    let report = translated.expect("a report");
    let [stop] = report.stops.as_slice() else {
        panic!("one stop, got {report:?}");
    };
    assert_eq!(stop.part, None, "the part of the file is the document");
    assert_eq!(stop.label.as_deref(), Some("Groove"));
    assert_eq!(stop.cause.code, "Translation.Unsupported");
    // The third feature of the file, with one more behind it.
    assert_eq!(stop.cause.numbers, vec![3.0, 1.0]);
    assert!(stop.cause.objects.is_empty());
    assert!(
        stop.detail.contains("F3") && stop.detail.contains("pipeCut"),
        "{}",
        stop.detail
    );
    // The other reasons a feature is not translated for: a face the file does not locate, and a feature without a type.
    let code = |feature: Value| {
        let mut features = old_box();
        features.push(feature);
        let (_, translated) = opened(&mut Ui::new(), &located("part", features));
        let report = translated.expect("a report");
        report.stops[0].cause.code.clone()
    };
    let unlocated = json!({"id": "F3", "type": "deleteFace", "faces": ["F2.C1"], "mode": "delete"});
    assert_eq!(code(unlocated), "Translation.Unresolved");
    assert_eq!(code(json!({"id": "F3"})), "Translation.Malformed");
}

#[test]
fn a_feature_of_the_kernel_that_fails_is_in_the_tree_failed_and_the_cause_of_the_stop_names_it() {
    let mut features = old_box();
    features.push(old_fillet("F3", 100.0));
    features.push(old_fillet("F4", 1.0));
    let mut ui = Ui::new();
    let (part, translated) = opened(&mut ui, &located("part", features));
    assert_eq!(
        part.features.len(),
        3,
        "the box and the round that fails; the round behind it is not translated"
    );
    assert!(matches!(part.features[2].status, FeatureStatus::Failed { .. }));
    let report = translated.expect("a report");
    let [stop] = report.stops.as_slice() else {
        panic!("one stop, got {report:?}");
    };
    assert_eq!(stop.cause.code, "Translation.Failed");
    assert_eq!(stop.cause.objects, vec![part.features[2].name], "the round of the tree");
    assert_eq!(stop.cause.numbers, vec![3.0, 1.0]);
    assert_eq!(stop.label, None, "the file gives the round no name");
}

#[test]
fn a_file_that_is_not_located_or_holds_the_other_kind_is_refused_with_the_code_of_the_reason() {
    let mut ui = Ui::new();
    ui.send(RequestBody::NewPart { quality: None });
    let open = |ui: &mut Ui, document: &Value| {
        refused_code(ui.refused(RequestBody::OpenPart {
            content: document.to_string(),
            quality: None,
        }))
    };
    // As the earlier application saved it: no marker of a located file.
    let mut saved = located("part", old_box());
    saved.as_object_mut().expect("an object").remove("located");
    assert_eq!(open(&mut ui, &saved), "Translation.NotLocated");
    // Located as a version this kernel does not read.
    let mut later = located("part", old_box());
    later["located"]["version"] = json!(2);
    assert_eq!(open(&mut ui, &later), "Translation.Unsupported");
    // An assembly opened as a part, and a part opened as an assembly.
    assert_eq!(open(&mut ui, &located("assembly", Vec::new())), "Translation.Malformed");
    let as_assembly = ui.refused(RequestBody::Assembly {
        request: AssemblyRequest::OpenAssembly {
            content: located("part", old_box()).to_string(),
            quality: None,
        },
    });
    assert_eq!(refused_code(as_assembly), "Translation.Malformed");
    // The session still holds the empty part it had.
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a part file");
    };
    let reply = Ui::new().send(RequestBody::OpenPart { content, quality: None });
    let (part, _) = super::part(reply);
    assert!(part.features.is_empty());
}

/// The old insert `id` of the part of `features` named `name`, placed with its origin at `origin`.
fn old_insert(id: &str, name: &str, features: Vec<Value>, origin: [f64; 3]) -> Value {
    json!({
        "id": id, "type": "insertPart", "name": name, "part": located("part", features),
        "located": {"placed": {"origin": origin, "x": [1, 0, 0], "y": [0, 1, 0]}}
    })
}

#[test]
fn a_located_assembly_file_opens_as_its_translation_and_reports_the_parts_whose_translation_stopped() {
    let mut stopping = old_box();
    stopping.push(old_pipe_cut("F3"));
    let mut document = located(
        "assembly",
        vec![
            old_insert("F1", "Box", old_box(), [0.0; 3]),
            old_insert("F2", "Bracket", stopping, [0.0, 30.0, 0.0]),
        ],
    );
    document["name"] = json!("Frame");
    let mut ui = Ui::new();
    let reply = ui.send(RequestBody::Assembly {
        request: AssemblyRequest::OpenAssembly {
            content: document.to_string(),
            quality: None,
        },
    });
    let (view, translated) = assembly_reply(reply);
    assert_eq!(view.occurrences.len(), 2);
    let report = translated.expect("a report");
    let [stop] = report.stops.as_slice() else {
        panic!("one part stopped, got {report:?}");
    };
    assert_eq!(stop.part.as_deref(), Some("Bracket"));
    assert_eq!(stop.label.as_deref(), Some("Groove"));
    assert_eq!(stop.cause.code, "Translation.Unsupported");
    assert_eq!(stop.cause.numbers, vec![3.0, 0.0]);
    // The assembly is saved in the format of the kernel.
    let ReplyBody::AssemblyFile { content } = ui.send(RequestBody::Assembly {
        request: AssemblyRequest::SaveAssembly,
    }) else {
        panic!("an assembly file");
    };
    assert_eq!(FileFormat::of(&content), Some(FileFormat::Assembly));
    // An assembly that is not located is refused as a part is.
    let mut saved = located("assembly", Vec::new());
    saved.as_object_mut().expect("an object").remove("located");
    let refused = ui.refused(RequestBody::Assembly {
        request: AssemblyRequest::OpenAssembly {
            content: saved.to_string(),
            quality: None,
        },
    });
    assert_eq!(refused_code(refused), "Translation.NotLocated");
}

#[test]
fn a_file_of_the_earlier_application_inserted_as_a_component_is_translated_and_its_stop_lies_under_its_label() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Assembly {
        request: AssemblyRequest::NewAssembly {
            label: "Top".to_string(),
            quality: None,
        },
    });
    let insert = |ui: &mut Ui, content: String, label: &str| {
        assembly_reply(ui.send(RequestBody::Assembly {
            request: AssemblyRequest::InsertComponent {
                source: ComponentSource::File {
                    content,
                    label: label.to_string(),
                    library: None,
                },
                at: [0.0, 0.0, 0.0],
                quality: None,
            },
        }))
    };
    // A part whose translation stops: the component is the box, and the stop is that of the component.
    let mut stopping = old_box();
    stopping.push(old_pipe_cut("F3"));
    let (view, translated) = insert(&mut ui, located("part", stopping).to_string(), "Bracket");
    assert_eq!(view.occurrences.len(), 1);
    let report = translated.expect("a report");
    assert_eq!(report.stops.len(), 1);
    assert_eq!(report.stops[0].part.as_deref(), Some("Bracket"));
    assert!(
        report.stops[0].cause.objects.is_empty(),
        "a part inside an assembly has its own names"
    );
    // An old assembly brings its components. Its box lies elsewhere than the bracket, which became the same box: an
    // assembly of that box at the origin would be the root itself.
    let inner = located("assembly", vec![old_insert("F1", "Box", old_box(), [0.0, 0.0, 50.0])]);
    let (view, translated) = insert(&mut ui, inner.to_string(), "ignored for an assembly");
    assert_eq!(view.occurrences.len(), 3, "the bracket, the inner assembly and its box");
    assert!(translated.expect("a report").stops.is_empty());
    // A file of the kernel inserts without a report.
    let mut other = Ui::new();
    opened(&mut other, &located("part", old_box()));
    let ReplyBody::PartFile { content } = other.send(RequestBody::SavePart) else {
        panic!("a part file");
    };
    let (_, translated) = insert(&mut ui, content, "Plate");
    assert_eq!(translated, None);
}

#[test]
fn the_format_of_a_file_tells_who_reads_it() {
    assert_eq!(
        FileFormat::of(&located("part", Vec::new()).to_string()),
        Some(FileFormat::Earlier)
    );
    assert_eq!(
        FileFormat::of(r#"{"format": "purrametric-part", "features": 3}"#),
        Some(FileFormat::Part)
    );
    assert_eq!(
        FileFormat::of(r#"{"format": "purrametric-assembly"}"#),
        Some(FileFormat::Assembly)
    );
    // Another format, no format, and what is no JSON object.
    for other in [
        r#"{"format": "purrametric-bug"}"#,
        r#"{"features": []}"#,
        "[1, 2]",
        "{",
        "",
    ] {
        assert_eq!(FileFormat::of(other), None, "{other}");
    }
}
