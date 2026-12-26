//! The tests of an assembly document in the session: inserting and placing components, the meshes sent per
//! definition, patterns, mirrors, exploded views, the bill of materials, the check of interference, editing a part in
//! context, and undo across all of it.

use pm_protocol::assembly::{
    AlignmentView, AssemblyRequest, AssemblyView, BaseGeometryView, BomRowView, BomStructureView, ComponentMirrorSpec,
    ComponentMotion, ComponentPatternLayout, ComponentPatternSpec, ComponentSource, ComponentStateView, DefinitionKind,
    DefinitionMeshes, ExplodeMotionView, MateKindCode, MateKindView, MateReferenceView, MateSpec, MateStatusView,
    MateView, MirrorPlaneSpec, MovedView, OccurrenceReferenceView, OccurrenceView, OriginView,
};
use pm_protocol::interference::InterferenceOptionsView;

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
        ReplyBody::Assembly { assembly, meshes, .. } => (*assembly, meshes),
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

/// The id of the name `text`, which the session sent before (with the meshes of a face's definition, for a face).
fn sent_name(ui: &Ui, text: &str) -> NameId {
    ui.nodes
        .iter()
        .map(|n| n.id)
        .find(|&id| ui.text(id) == text)
        .unwrap_or_else(|| panic!("the name {text} was sent"))
}

/// A session with two blocks 20 × 10 × 10, the first fixed at the origin, the second free at y = 30, and the
/// references to their top faces.
fn two_blocks() -> (Ui, [MateReferenceView; 2]) {
    let (content, top) = block_file(10.0);
    let mut ui = new_assembly();
    insert(&mut ui, &content, "Block", [0.0; 3]);
    let (view, _) = insert(&mut ui, &content, "Block", [0.0, 30.0, 0.0]);
    let paths = [view.occurrences[0].path.clone(), view.occurrences[1].path.clone()];
    assembly_request(
        &mut ui,
        AssemblyRequest::SetComponent {
            component: paths[0][0],
            fixed: Some(true),
            suppressed: None,
            hidden: None,
            look: None,
            quality: None,
        },
    );
    let face = sent_name(&ui, &top);
    let on = |path: Vec<NameId>| MateReferenceView::On {
        source: OccurrenceReferenceView {
            path,
            reference: Some(face),
        },
    };
    let [first, second] = paths;
    (ui, [on(first), on(second)])
}

/// A distance mate of `distance` between the two references, the kernel choosing its side.
fn distance_mate(references: &[MateReferenceView; 2], distance: f64) -> MateSpec {
    MateSpec {
        kind: MateKindView::Distance { distance },
        a: references[0].clone(),
        b: references[1].clone(),
        alignment: None,
        side: None,
        limits: None,
    }
}

/// The occurrences and the mates of a reply that places without a step.
fn placed(body: ReplyBody) -> (Vec<OccurrenceView>, Vec<MateView>) {
    match body {
        ReplyBody::Placed { occurrences, mates } => (occurrences, mates),
        other => panic!("not placed: {other:?}"),
    }
}

/// How near a solved position lies to where its mates put it, in mm: the solve's resolution with room for the rounding
/// of the poses sent.
const MATED_PRECISION: f64 = 1e-6;

/// How far a dragged component may stay behind the pointer, relative to its motion: `DRAG_WEIGHT` leaves the grab
/// point about 10⁻⁴ behind, and the turn that lag gives a grab point off the centre of the component adds to it.
const DRAG_LAG: f64 = 1e-3;

#[test]
fn a_mate_places_its_component_and_the_view_shows_the_states() {
    let (mut ui, tops) = two_blocks();
    let (added, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::AddMate {
            spec: distance_mate(&tops, 5.0),
            quality: None,
        },
    ));
    assert_eq!(added.mates.len(), 1);
    assert_eq!(added.mates[0].status, MateStatusView::Holds);
    assert_eq!(
        added.mates[0].spec.alignment,
        Some(AlignmentView::Aligned),
        "completed as the tops lie"
    );
    let moved = added.occurrences[1].pose.origin;
    assert!((moved[2].abs() - 5.0).abs() < MATED_PRECISION, "{moved:?}");
    assert!(
        moved[0].abs() < MATED_PRECISION && (moved[1] - 30.0).abs() < MATED_PRECISION,
        "least motion"
    );
    assert_eq!(added.occurrences[0].state, Some(ComponentStateView::Fixed));
    assert_eq!(
        added.occurrences[1].state,
        Some(ComponentStateView::Free { freedom: 3 })
    );
    let mate = added.mates[0].name;
    let (previewed, mates) = placed(assembly_request(
        &mut ui,
        AssemblyRequest::PreviewMate {
            mate: Some(mate),
            spec: distance_mate(&tops, 8.0),
        },
    ));
    assert!((previewed[1].pose.origin[2].abs() - 8.0).abs() < MATED_PRECISION);
    assert_eq!(mates[0].spec.kind, MateKindView::Distance { distance: 8.0 });
    ui.send(RequestBody::Undo { quality: None });
    let (redone, _) = assembly(ui.send(RequestBody::Redo { quality: None }));
    assert_eq!(redone, added, "a preview changes nothing and takes no step");
}

#[test]
fn a_drag_slides_a_mated_component_and_its_end_is_one_step() {
    let (mut ui, tops) = two_blocks();
    let (added, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::AddMate {
            spec: distance_mate(&tops, 5.0),
            quality: None,
        },
    ));
    let path = added.occurrences[1].path.clone();
    let at = added.occurrences[1].pose.origin;
    let shift = 10.0;
    let ray = |path: Vec<NameId>| AssemblyRequest::Drag {
        path,
        grab: [0.0; 3],
        origin: [at[0] + shift, at[1], at[2] + 50.0],
        direction: [0.0, 0.0, -2.0],
    };
    for _ in 0..2 {
        let (dragged, mates) = placed(assembly_request(&mut ui, ray(path.clone())));
        let origin = dragged[1].pose.origin;
        assert!((origin[0] - shift).abs() < shift * DRAG_LAG, "{origin:?}");
        assert!(
            (origin[2] - at[2]).abs() < MATED_PRECISION,
            "the mate holds: {origin:?}"
        );
        assert_eq!(mates[0].status, MateStatusView::Holds);
    }
    let (ended, _) = assembly(assembly_request(&mut ui, AssemblyRequest::EndDrag { quality: None }));
    assert!((ended.occurrences[1].pose.origin[0] - shift).abs() < shift * DRAG_LAG);
    let (undone, _) = assembly(ui.send(RequestBody::Undo { quality: None }));
    assert!(undone.can_redo);
    assert_eq!(
        AssemblyView {
            can_redo: false,
            ..undone
        },
        added,
        "the drag is one step"
    );
    let refused = ui.refused(RequestBody::Assembly {
        request: AssemblyRequest::Drag {
            path,
            grab: [0.0; 3],
            origin: [0.0; 3],
            direction: [0.0; 3],
        },
    });
    assert!(
        matches!(refused, RequestError::BadRequest { .. }),
        "a ray needs a direction"
    );
}

#[test]
fn a_deleted_component_takes_its_mates_along_or_leaves_them_failed() {
    let (mut ui, tops) = two_blocks();
    let (added, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::AddMate {
            spec: distance_mate(&tops, 5.0),
            quality: None,
        },
    ));
    let first = added.occurrences[0].path[0];
    let delete = |with_mates| AssemblyRequest::DeleteComponents {
        components: vec![first],
        with_mates,
        quality: None,
    };
    let (kept, _) = assembly(assembly_request(&mut ui, delete(false)));
    assert_eq!(kept.mates.len(), 1);
    assert_eq!(kept.mates[0].status, MateStatusView::Failed, "its reference is lost");
    assert!(kept.mates[0].error.is_some());
    ui.send(RequestBody::Undo { quality: None });
    let (taken, _) = assembly(assembly_request(&mut ui, delete(true)));
    assert!(taken.mates.is_empty());
}

#[test]
fn a_hinge_with_stops_and_a_gear_go_through_the_session_with_their_further_roles_and_values() {
    let (mut ui, tops) = two_blocks();
    let path = |reference: &MateReferenceView| match reference {
        MateReferenceView::On { source } => source.path.clone(),
        other => panic!("a reference on a component: {other:?}"),
    };
    let (fixed, free) = (path(&tops[0]), path(&tops[1]));
    let base = |path: &Vec<NameId>, base: BaseGeometryView| MateReferenceView::Base {
        path: path.clone(),
        base,
    };
    let z = BaseGeometryView::Axis { axis: BaseAxis::Z };
    let front = BaseGeometryView::Plane {
        plane: BasePlane::Front,
    };
    // The free block turns about the fixed one's z axis, its top on the fixed one's top, between their fronts.
    let hinge = MateSpec {
        kind: MateKindView::Hinge {
            a2: tops[1].clone(),
            b2: tops[0].clone(),
            stops: Some([base(&free, front), base(&fixed, front)]),
            planes: None,
        },
        a: base(&free, z),
        b: base(&fixed, z),
        alignment: None,
        side: None,
        limits: Some([0.0, 1.0]),
    };
    let (added, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::AddMate {
            spec: hinge.clone(),
            quality: None,
        },
    ));
    assert_eq!(added.mates[0].status, MateStatusView::Holds);
    assert_eq!(
        added.occurrences[1].state,
        Some(ComponentStateView::Free { freedom: 1 })
    );
    let MateKindView::Hinge { stops, planes, .. } = &added.mates[0].spec.kind else {
        panic!("a hinge: {:?}", added.mates[0].spec.kind);
    };
    assert_eq!(stops, &Some([base(&free, front), base(&fixed, front)]));
    assert_eq!(*planes, Some(AlignmentView::Aligned), "the tops face the same way");
    assert_eq!(added.mates[0].spec.limits, Some([0.0, 1.0]));
    // A gear between the same axes: its ratio and its sense come back as they were sent.
    let gear = MateSpec {
        kind: MateKindView::Gear {
            ratio: 2.5,
            reverse: true,
        },
        limits: None,
        ..hinge
    };
    let (geared, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::AddMate {
            spec: gear,
            quality: None,
        },
    ));
    assert_eq!(
        geared.mates[1].spec.kind,
        MateKindView::Gear {
            ratio: 2.5,
            reverse: true
        }
    );
}

#[test]
fn a_mate_is_suppressed_edited_and_deleted_and_a_refused_one_is_an_error() {
    let (mut ui, tops) = two_blocks();
    let (added, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::AddMate {
            spec: distance_mate(&tops, 5.0),
            quality: None,
        },
    ));
    let mate = added.mates[0].name;
    let (suppressed, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::SuppressMate {
            mate,
            suppressed: true,
            quality: None,
        },
    ));
    assert_eq!(suppressed.mates[0].status, MateStatusView::Suppressed);
    assert_eq!(
        suppressed.occurrences[1].state,
        Some(ComponentStateView::Free { freedom: 6 })
    );
    let (edited, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::EditMate {
            mate,
            spec: distance_mate(&tops, 7.0),
            quality: None,
        },
    ));
    assert!(edited.mates[0].suppressed, "an edit keeps the suppression");
    assert_eq!(edited.mates[0].name, mate);
    let refused = ui.refused(RequestBody::Assembly {
        request: AssemblyRequest::AddMate {
            spec: distance_mate(&tops, -1.0),
            quality: None,
        },
    });
    let RequestError::Refused { error } = refused else {
        panic!("a refused mate is an error of the kernel: {refused:?}");
    };
    assert_eq!(error.code, "Parameter.DistanceNegative");

    // The kinds two top faces support, coincident first, the advanced kinds of two planar faces among them;
    // both on one component: none, and why.
    let [a, b] = tops.clone();
    let asked = assembly_request(&mut ui, AssemblyRequest::MateKinds { a: a.clone(), b });
    let ReplyBody::MateKinds { kinds, first } = asked else {
        panic!("not the kinds: {asked:?}");
    };
    use MateKindCode::{Angle, Coincident, Distance, LinearCoupler, Lock, Parallel, Perpendicular, ProfileCentre};
    assert_eq!(
        kinds,
        [
            Coincident,
            Parallel,
            Perpendicular,
            Distance,
            Angle,
            Lock,
            ProfileCentre,
            LinearCoupler
        ]
    );
    assert_eq!(first, Coincident);
    let same = ui.refused(RequestBody::Assembly {
        request: AssemblyRequest::MateKinds { a: a.clone(), b: a },
    });
    let RequestError::Refused { error } = same else {
        panic!("a pair on one component is an error of the kernel: {same:?}");
    };
    assert_eq!(error.code, "Mate.SameOccurrence");

    let (deleted, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::DeleteMates {
            mates: vec![mate],
            quality: None,
        },
    ));
    assert!(deleted.mates.is_empty());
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
            ..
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
fn an_assembly_saved_while_a_sketch_is_open_in_context_holds_the_sketch_as_it_is() {
    let saved = |ui: &mut Ui| match assembly_request(ui, AssemblyRequest::SaveAssembly) {
        ReplyBody::AssemblyFile { content } => content,
        other => panic!("not an assembly file: {other:?}"),
    };
    let (content, _) = block_file(10.0);
    let mut ui = new_assembly();
    let (view, _) = insert(&mut ui, &content, "Block", [0.0; 3]);
    let path = view.occurrences[0].path.clone();
    let before = saved(&mut ui);
    let ReplyBody::Part { part: edited, .. } =
        assembly_request(&mut ui, AssemblyRequest::EditInContext { path, quality: None })
    else {
        panic!("the part in context")
    };
    let feature = edited.features[0].name;
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [3.0, 4.0, 0.0],
        }],
    });
    let content = saved(&mut ui);
    let mut again = Ui::new();
    let (read, _) = assembly(assembly_request(
        &mut again,
        AssemblyRequest::OpenAssembly { content, quality: None },
    ));
    let path = read.occurrences[0].path.clone();
    let ReplyBody::Part { part: edited, .. } =
        assembly_request(&mut again, AssemblyRequest::EditInContext { path, quality: None })
    else {
        panic!("the part in context")
    };
    let feature = edited.features[0].name;
    let (reopened, _) = sketch(again.send(RequestBody::OpenSketch { feature, quality: None }));
    assert_eq!(reopened.points.len(), opened.points.len() + 1);
    ui.send(RequestBody::CancelSketch);
    assert_eq!(saved(&mut ui), before);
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
    let face = sent_name(&ui, &top);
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
fn a_part_is_edited_in_context_among_the_components_where_they_are_assembled() {
    let (content, _) = block_file(10.0);
    let mut ui = new_assembly();
    insert(&mut ui, &content, "Block", [0.0; 3]);
    let (view, _) = insert(&mut ui, &content, "Block", [0.0, 40.0, 0.0]);
    let [other, edited] = [0, 1].map(|at: usize| view.occurrences[at].path.clone());
    let (exploded, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::AddExplodedView { quality: None },
    ));
    let view = exploded.explodes[0].name;
    let motion = ExplodeMotionView::Translate {
        direction: [0.0, 0.0, 1.0],
        distance: 15.0,
    };
    let step = AssemblyRequest::EditExplodeStep {
        view,
        step: None,
        moved: vec![MovedView {
            path: other,
            body: None,
        }],
        motion,
        quality: None,
    };
    assembly_request(&mut ui, step);
    let show = AssemblyRequest::ShowExploded {
        view: Some(view),
        quality: None,
    };
    assembly_request(&mut ui, show);
    let edit = AssemblyRequest::EditInContext {
        path: edited,
        quality: None,
    };
    let ReplyBody::Part {
        around: Some(around), ..
    } = assembly_request(&mut ui, edit)
    else {
        panic!("in context");
    };
    assert_eq!(around.assembly.occurrences[0].pose.origin, [0.0, -40.0, 0.0]);
    assert_eq!(around.assembly.exploded, None);
    let (exited, _) = assembly(assembly_request(
        &mut ui,
        AssemblyRequest::ExitInContext { quality: None },
    ));
    assert_eq!(exited.exploded, Some(view), "the view shown before is shown again");
    assert_eq!(exited.occurrences[0].pose.origin, [0.0, 0.0, 15.0]);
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

#[test]
fn interference_lists_overlapping_occurrences_by_their_solids_and_draws_the_region_of_a_pair() {
    let (content, _) = block_file(10.0);
    let mut ui = new_assembly();
    let (_, meshes) = insert(&mut ui, &content, "Block", [0.0; 3]);
    // The second block 12 mm along x: the two share 8 × 10 × 10 mm³.
    let (view, _) = insert(&mut ui, &content, "Block", [12.0, 0.0, 0.0]);
    let check = |ui: &mut Ui, scope: Vec<Vec<NameId>>| {
        let request = AssemblyRequest::Interference {
            scope,
            options: InterferenceOptionsView::default(),
        };
        match assembly_request(ui, request) {
            ReplyBody::AssemblyInterference { interference } => interference,
            other => panic!("not a check of interference: {other:?}"),
        }
    };
    let all = check(&mut ui, Vec::new());
    assert_eq!(all.solids.len(), 2);
    let [pair] = all.pairs.as_slice() else {
        panic!("one pair, got {:?}", all.pairs);
    };
    let paths = [&view.occurrences[0].path, &view.occurrences[1].path];
    assert_eq!([&pair.a.path, &pair.b.path], paths);
    // A solid is named by the body the meshes of its definition carry.
    let body = meshes[0].view.bodies[0].name;
    assert_eq!((pair.a.body, pair.b.body), (body, body));
    let MeetingView::Interference { volume, .. } = pair.meeting else {
        panic!("they share volume, not {:?}", pair.meeting);
    };
    assert!((volume - 800.0).abs() < 1e-6, "{volume}");
    assert!(
        check(&mut ui, vec![paths[1].clone()]).pairs.is_empty(),
        "one block alone has no pair"
    );

    let region = assembly_request(
        &mut ui,
        AssemblyRequest::InterferenceRegion {
            a: pair.a.clone(),
            b: pair.b.clone(),
            quality: None,
        },
    );
    let ReplyBody::InterferenceRegion { region } = region else {
        panic!("a region, got {region:?}");
    };
    assert_eq!(region.shared.len(), 6, "the box both share has six faces");
    assert!(region.areas.is_empty() && region.curves.is_empty());

    let lost = ui.refused(RequestBody::Assembly {
        request: AssemblyRequest::Interference {
            scope: vec![vec![body]],
            options: InterferenceOptionsView::default(),
        },
    });
    let RequestError::Refused { error } = lost else {
        panic!("a path naming no occurrence is an error of the kernel: {lost:?}");
    };
    assert_eq!(error.code, "Reference.Lost");
    let twice = ui.refused(RequestBody::Assembly {
        request: AssemblyRequest::InterferenceRegion {
            a: pair.a.clone(),
            b: pair.a.clone(),
            quality: None,
        },
    });
    assert!(matches!(twice, RequestError::BadRequest { .. }), "{twice:?}");
}
