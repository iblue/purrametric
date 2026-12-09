//! The tests of an assembly document in the session: inserting and placing components, the meshes sent per
//! definition, patterns, mirrors, exploded views, the bill of materials, editing a part in context, and undo across
//! all of it.

use pm_protocol::assembly::{
    AssemblyRequest, AssemblyView, BomRowView, BomStructureView, ComponentMirrorSpec, ComponentMotion,
    ComponentPatternLayout, ComponentPatternSpec, ComponentSource, DefinitionKind, DefinitionMeshes, ExplodeMotionView,
    MirrorPlaneSpec, MovedView, OccurrenceReferenceView, OccurrenceView, OriginView,
};

use super::*;

/// The file of a part with one block 20 × 10 × `length` on the Top plane, and the name of the block's top face.
fn block_file(length: f64) -> (String, String) {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, length);
    let top = ui.text(face_named(&ui, &views[0], "· End("));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a part file");
    };
    (content, top)
}

/// Sends a request of an assembly.
fn assembly_request(ui: &mut Ui, request: AssemblyRequest) -> ReplyBody {
    ui.send(RequestBody::Assembly { request })
}

/// The assembly and the meshes of a reply.
fn assembly(body: ReplyBody) -> (AssemblyView, Vec<DefinitionMeshes>) {
    match body {
        ReplyBody::Assembly { assembly, meshes } => (*assembly, meshes),
        other => panic!("not an assembly: {other:?}"),
    }
}

/// A session with an empty assembly.
fn new_assembly() -> Ui {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (view, meshes) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::NewAssembly {
            label: "Top".to_string(),
            quality: None,
        },
    ));
    assert!(view.occurrences.is_empty() && meshes.is_empty());
    assert_eq!(view.definitions.len(), 1);
    ui
}

/// Inserts the part file `content` labelled `label` with its origin at `at`.
fn insert(ui: &mut Ui, content: &str, label: &str, at: [f64; 3]) -> (AssemblyView, Vec<DefinitionMeshes>) {
    assembly(assembly_request(
        ui,
        AssemblyRequest::InsertComponent {
            source: ComponentSource::File {
                content: content.to_string(),
                label: label.to_string(),
                library: None,
            },
            at,
            quality: None,
        },
    ))
}

/// The occurrence of `view` whose path ends in the component of `text`.
fn occurrence<'a>(ui: &Ui, view: &'a AssemblyView, text: &str) -> &'a OccurrenceView {
    view.occurrences
        .iter()
        .find(|o| o.path.last().is_some_and(|&n| ui.text(n) == text))
        .unwrap_or_else(|| panic!("an occurrence {text}"))
}

#[test]
fn a_part_inserted_twice_is_one_definition_whose_meshes_are_sent_once() {
    let (content, _) = block_file(10.0);
    let mut ui = new_assembly();
    let (first, meshes) = insert(&mut ui, &content, "Block", [0.0; 3]);
    assert_eq!(meshes.len(), 1, "the meshes of the new definition");
    assert_eq!(meshes[0].view.bodies.len(), 1);
    assert!(
        meshes[0].view.sketches.is_empty(),
        "an assembly shows the bodies of its parts"
    );
    let (second, meshes) = insert(&mut ui, &content, "Block", [50.0, 0.0, 0.0]);
    assert!(
        meshes.is_empty(),
        "the same content reuses the definition, whose meshes the UI holds"
    );
    assert_eq!(first.definitions.len(), 2);
    assert_eq!(second.definitions.len(), 2);
    assert_eq!(second.occurrences.len(), 2);
    let instances: Vec<OriginView> = second.occurrences.iter().map(|o| o.origin).collect();
    assert_eq!(
        instances,
        vec![
            OriginView::Component { instance: 1 },
            OriginView::Component { instance: 2 }
        ]
    );
    assert_eq!(second.occurrences[1].pose.origin, [50.0, 0.0, 0.0]);
    assert!(!second.occurrences[1].fixed, "an inserted component is placed");
    assert!(second.can_undo);
    let (undone, _) = assembly(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(undone.occurrences.len(), 1);
    let (redone, _) = assembly(ui.send(RequestBody::Redo { quality: None }));
    assert_eq!(redone, second);
}

#[test]
fn a_saved_assembly_opens_as_it_was() {
    let (content, _) = block_file(10.0);
    let mut ui = new_assembly();
    insert(&mut ui, &content, "Block", [0.0; 3]);
    let (saved_view, _) = insert(&mut ui, &content, "Block", [0.0, 30.0, 0.0]);
    let ReplyBody::AssemblyFile { content: saved } = assembly_request(&mut ui, AssemblyRequest::SaveAssembly) else {
        panic!("an assembly file");
    };
    let mut other = Ui::new();
    let (opened, meshes) = assembly(assembly_request(
        &mut other,
        AssemblyRequest::OpenAssembly {
            content: saved,
            quality: None,
        },
    ));
    assert_eq!(meshes.len(), 1);
    assert_eq!(opened.occurrences.len(), 2);
    assert_eq!(opened.occurrences[1].pose, saved_view.occurrences[1].pose);
    assert!(!opened.can_undo, "an opened document starts its history");
}

#[test]
fn a_component_moves_by_a_shift_and_a_turn_after_its_pose() {
    let (content, _) = block_file(10.0);
    let mut ui = new_assembly();
    let (view, _) = insert(&mut ui, &content, "Block", [5.0, 0.0, 0.0]);
    let component = view.occurrences[0].path[0];
    let (moved, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::MoveComponent {
            component,
            motion: ComponentMotion::Rotate {
                origin: [0.0; 3],
                axis: [0.0, 0.0, 1.0],
                angle: std::f64::consts::FRAC_PI_2,
            },
            quality: None,
        },
    ));
    let pose = moved.occurrences[0].pose;
    assert!((pose.origin[0]).abs() < 1e-12 && (pose.origin[1] - 5.0).abs() < 1e-12);
    assert!((pose.x[1] - 1.0).abs() < 1e-12, "the x axis turned onto y");
    let refused = ui.refused(RequestBody::Assembly {
        request: AssemblyRequest::MoveComponent {
            component,
            motion: ComponentMotion::Rotate {
                origin: [0.0; 3],
                axis: [0.0; 3],
                angle: 1.0,
            },
            quality: None,
        },
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }));
}

#[test]
fn the_requests_of_a_part_are_refused_in_an_assembly_outside_an_edit_in_context() {
    let mut ui = new_assembly();
    let refused = ui.refused(RequestBody::SavePart);
    assert_eq!(
        refused,
        RequestError::WrongState {
            code: "PartOpen".to_string()
        }
    );
    let mut part_ui = Ui::new();
    let refused = part_ui.refused(RequestBody::Assembly {
        request: AssemblyRequest::SaveAssembly,
    });
    assert_eq!(
        refused,
        RequestError::WrongState {
            code: "AssemblyOpen".to_string()
        }
    );
}

#[test]
fn a_part_edited_in_context_is_shown_edited_in_every_occurrence_and_undo_crosses_the_edit() {
    let (content, _) = block_file(10.0);
    let mut ui = new_assembly();
    insert(&mut ui, &content, "Block", [0.0; 3]);
    let (view, _) = insert(&mut ui, &content, "Block", [0.0, 40.0, 0.0]);
    let path = view.occurrences[1].path.clone();
    let (part_view, views) = match assembly_request(&mut ui, AssemblyRequest::EditInContext { path, quality: None }) {
        ReplyBody::Part {
            part,
            views,
            around: Some(around),
        } => {
            assert!(around.assembly.editing.is_some());
            let origins: Vec<[f64; 3]> = around.assembly.occurrences.iter().map(|o| o.pose.origin).collect();
            assert_eq!(
                origins,
                vec![[0.0, -40.0, 0.0], [0.0; 3]],
                "the poses are in the frame of the occurrence edited"
            );
            (part, views)
        }
        other => panic!("not in context: {other:?}"),
    };
    assert_eq!(part_view.features.len(), 2);
    assert!(!part_view.can_undo, "nothing was made in the edit yet");
    assert_eq!(views[0].bodies.len(), 1);
    let refused = ui.refused(RequestBody::Assembly {
        request: AssemblyRequest::AddExplodedView { quality: None },
    });
    assert_eq!(
        refused,
        RequestError::WrongState {
            code: "InContextClosed".to_string()
        }
    );
    let extrude = part_view.features[1].name;
    let ReplyBody::Part {
        part: edited,
        around: Some(around),
        ..
    } = ui.send(RequestBody::Edit {
        edit: FeatureEdit::Suppress {
            feature: extrude,
            suppressed: true,
        },
        quality: None,
    })
    else {
        panic!("the part and the assembly around it");
    };
    assert!(edited.can_undo, "a step made in the edit");
    assert_eq!(around.meshes.len(), 1, "the definition of both components changed");
    assert!(
        around.meshes[0].view.bodies.is_empty(),
        "the block is suppressed in both"
    );
    let (undone, _) = part(ui.send(RequestBody::Undo { quality: None }));
    assert!(!undone.can_undo, "undo stays within the edit");
    let (redone, _) = part(ui.send(RequestBody::Redo { quality: None }));
    assert!(redone.can_undo);
    let (exited, meshes) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::ExitInContext { quality: None },
    ));
    assert!(exited.editing.is_none());
    assert!(meshes.is_empty(), "the meshes of the redone step were sent in the edit");
    let origins: Vec<[f64; 3]> = exited.occurrences.iter().map(|o| o.pose.origin).collect();
    assert_eq!(
        origins,
        vec![[0.0; 3], [0.0, 40.0, 0.0]],
        "the poses are in the root again"
    );
    let (undone, meshes) = assembly(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(
        undone.occurrences.len(),
        2,
        "undo crosses the edit to the step before it"
    );
    assert_eq!(meshes[0].view.bodies.len(), 1);
}

#[test]
fn a_plane_taken_in_context_is_fixed_where_the_face_of_the_other_occurrence_lies() {
    let (content, top) = block_file(10.0);
    let mut ui = new_assembly();
    let (view, _) = insert(&mut ui, &content, "Block", [0.0, 0.0, 25.0]);
    let other = view.occurrences[0].path.clone();
    let (view, _) = insert(&mut ui, &content, "Block", [0.0, 40.0, 0.0]);
    let path = view.occurrences[1].path.clone();
    assembly_request(&mut ui, AssemblyRequest::EditInContext { path, quality: None });
    let face = ui
        .nodes
        .iter()
        .map(|n| n.id)
        .find(|&id| ui.text(id) == top)
        .expect("the top face was sent with the meshes");
    let ReplyBody::Part { part: edited, .. } = assembly_request(
        &mut ui,
        AssemblyRequest::AddInContextPlane {
            source: OccurrenceReferenceView {
                path: other,
                reference: Some(face),
            },
            quality: None,
        },
    ) else {
        panic!("in context");
    };
    let FeatureSpec::Plane { definition, .. } = &edited.features[2].spec else {
        panic!("a plane feature");
    };
    let PlaneDefinition::Fixed { point, normal } = definition else {
        panic!("a fixed plane: {definition:?}");
    };
    assert!(
        (point[2] - 35.0).abs() < 1e-9,
        "the top of the block at 25 lies at 35 in the part too"
    );
    assert!((normal[2] - 1.0).abs() < 1e-12);
    assert!(edited.can_undo);
}

#[test]
fn a_component_pattern_a_mirror_and_an_exploded_view_place_and_show_occurrences() {
    let (content, _) = block_file(10.0);
    let mut ui = new_assembly();
    let (view, _) = insert(&mut ui, &content, "Block", [0.0; 3]);
    let seed = view.occurrences[0].path[0];
    let direction = LinearDirection {
        direction: AxisChoice::Base { axis: BaseAxis::X },
        flip: false,
        spacing: 30.0,
        count: 3,
        up_to: None,
        vary_sketch: false,
        increment: 0.0,
    };
    let (patterned, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::AddComponentPattern {
            spec: ComponentPatternSpec {
                seeds: vec![seed],
                layout: ComponentPatternLayout::Linear {
                    first: direction,
                    second: None,
                    seed_only: false,
                },
                carriers: vec![None],
                skip: Vec::new(),
            },
            quality: None,
        },
    ));
    assert_eq!(patterned.patterns.len(), 1);
    let xs: Vec<f64> = patterned.occurrences.iter().map(|o| o.pose.origin[0]).collect();
    assert_eq!(xs, vec![0.0, 30.0, 60.0]);
    assert!(matches!(
        patterned.occurrences[2].origin,
        OriginView::PatternInstance { .. }
    ));
    let (mirrored, meshes) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::AddComponentMirror {
            spec: ComponentMirrorSpec {
                seeds: vec![seed],
                plane: MirrorPlaneSpec::Base {
                    plane: BasePlane::Front,
                },
            },
            quality: None,
        },
    ));
    assert!(
        mirrored
            .definitions
            .iter()
            .any(|d| matches!(d.kind, DefinitionKind::Mirror { .. }))
    );
    assert_eq!(meshes.len(), 1, "the meshes of the mirror image");
    assert_eq!(mirrored.occurrences.len(), 4);
    let (exploded, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::AddExplodedView { quality: None },
    ));
    let view = exploded.explodes[0].name;
    assembly_request(
        &mut ui,
        AssemblyRequest::EditExplodeStep {
            view,
            step: None,
            moved: vec![MovedView {
                path: vec![seed],
                body: None,
            }],
            motion: ExplodeMotionView::Translate {
                direction: [0.0, 0.0, 1.0],
                distance: 15.0,
            },
            quality: None,
        },
    );
    let (shown, meshes) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::ShowExploded {
            view: Some(view),
            quality: None,
        },
    ));
    assert!(meshes.is_empty(), "showing an exploded view changes no mesh");
    assert_eq!(shown.exploded, Some(view));
    assert_eq!(shown.occurrences[0].pose.origin, [0.0, 0.0, 15.0]);
    assert_eq!(
        shown.occurrences[1].pose.origin,
        [30.0, 0.0, 0.0],
        "only the seed moves"
    );
    let ReplyBody::Bom { rows } = assembly_request(
        &mut ui,
        AssemblyRequest::Bom {
            structure: BomStructureView::PartsOnly,
        },
    ) else {
        panic!("a bill of materials");
    };
    let quantities: Vec<(u32, u32)> = rows.iter().map(|r: &BomRowView| (r.definition, r.quantity)).collect();
    let block = shown.occurrences[0].definition;
    let image = shown.occurrences[3].definition;
    assert_eq!(quantities, vec![(block, 3), (image, 1)]);
    let volume = rows[0].volume.expect("a volume");
    assert!((volume - 2000.0).abs() < 1e-6, "{volume}");
}

#[test]
fn a_definition_exports_as_the_file_of_its_kind() {
    let (content, _) = block_file(10.0);
    let mut ui = new_assembly();
    let (view, _) = insert(&mut ui, &content, "Block", [0.0; 3]);
    let definition = view.occurrences[0].definition;
    let ReplyBody::DefinitionFile {
        content: exported,
        assembly: false,
    } = assembly_request(&mut ui, AssemblyRequest::ExportDefinition { definition })
    else {
        panic!("a part file");
    };
    assert_eq!(exported, content, "a part leaves an assembly as the file it came as");
    let root = view.root;
    let ReplyBody::DefinitionFile { assembly: true, .. } =
        assembly_request(&mut ui, AssemblyRequest::ExportDefinition { definition: root })
    else {
        panic!("an assembly file");
    };
    let _ = occurrence(&ui, &view, "Component 1");
}
