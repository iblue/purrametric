//! Tests of the open cage over the session, request by request as the UI sends them: opening, editing, previewing,
//! undo and redo, finishing and cancelling, the refusals, the views as differences that add up to the full view,
//! symmetric cages, the selection queries, Check, the export, and the targets of a Pull.

use std::collections::BTreeMap;

use pm_naming::Name;
use pm_protocol::envelope::{F32Buffer, U32Buffer};
use pm_protocol::feature::{BasePlane, PlaneChoice};
use pm_protocol::part::{ReplyBody, ReplyResult};
use pm_protocol::sketch::FrameView;
use pm_protocol::subd::{
    SubdAnchor, SubdElement, SubdExport, SubdFaceKind, SubdGrouping, SubdKind, SubdKinds, SubdLoopSpacing, SubdMotion,
    SubdMoved, SubdOp, SubdPlacement, SubdSelectQuery, SubdSimilar, SubdSpace, SubdView,
};
use pm_trace::counter_bound;

use super::*;

/// The frame of the world as the wire has it.
pub(super) const WORLD: FrameView = FrameView {
    origin: [0.0, 0.0, 0.0],
    x: [1.0, 0.0, 0.0],
    y: [0.0, 1.0, 0.0],
    z: [0.0, 0.0, 1.0],
};

pub(super) fn element(kind: SubdKind, number: u32) -> SubdElement {
    SubdElement { kind, number, image: 0 }
}

pub(super) fn vertex(number: u32) -> SubdElement {
    element(SubdKind::Vertex, number)
}

pub(super) fn edge(number: u32) -> SubdElement {
    element(SubdKind::Edge, number)
}

pub(super) fn face(number: u32) -> SubdElement {
    element(SubdKind::Face, number)
}

/// A box of `faces` faces per direction and the size 4, centred on the origin.
pub(super) fn box_op(faces: [u32; 3]) -> SubdOp {
    SubdOp::Box {
        placement: SubdPlacement {
            frame: WORLD,
            anchor: SubdAnchor::Centre,
        },
        length: 4.0,
        width: 4.0,
        height: 4.0,
        faces,
    }
}

pub(super) fn translation(elements: Vec<SubdElement>, offset: [f64; 3]) -> SubdOp {
    SubdOp::Transform {
        elements: SubdMoved::Elements { elements },
        motion: SubdMotion::Translation { offset },
        soft: None,
        space: SubdSpace::World,
    }
}

/// The mesh of a face of the surface as the UI holds it.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct HeldMesh {
    pub(super) key: [u32; 2],
    pub(super) kind: SubdFaceKind,
    pub(super) positions: Vec<f32>,
    pub(super) normals: Vec<f32>,
    pub(super) triangles: Vec<u32>,
    pub(super) cage_faces: Vec<(u32, u32)>,
}

/// The ends of an edge, its sharpness and its flags as the UI holds them.
pub(super) type HeldEdge = ([(u32, u32); 2], f32, u32);

/// What the UI holds of the open cage, which it keeps by applying the views in order.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct Held {
    pub(super) vertices: BTreeMap<(u32, u32), ([f32; 3], u32)>,
    pub(super) edges: BTreeMap<(u32, u32), HeldEdge>,
    pub(super) faces: BTreeMap<(u32, u32), Vec<(u32, u32)>>,
    pub(super) surface: BTreeMap<u32, HeldMesh>,
}

/// The values of a buffer of the envelope.
pub(super) struct Buffers<'a>(pub(super) &'a [u8]);

impl Buffers<'_> {
    fn range(&self, buffer: &impl serde::Serialize) -> (usize, usize) {
        let json = serde_json::to_value(buffer).expect("a buffer");
        let at = |key: &str| json[key].as_u64().expect("a number") as usize;
        (at("offset"), at("len"))
    }

    pub(super) fn u32s(&self, buffer: &U32Buffer) -> Vec<u32> {
        let (offset, len) = self.range(buffer);
        (0..len)
            .map(|k| {
                u32::from_le_bytes(
                    self.0[offset + 4 * k..offset + 4 * k + 4]
                        .try_into()
                        .expect("four bytes"),
                )
            })
            .collect()
    }

    pub(super) fn f32s(&self, buffer: &F32Buffer) -> Vec<f32> {
        let (offset, len) = self.range(buffer);
        (0..len)
            .map(|k| {
                f32::from_le_bytes(
                    self.0[offset + 4 * k..offset + 4 * k + 4]
                        .try_into()
                        .expect("four bytes"),
                )
            })
            .collect()
    }
}

impl Held {
    /// Applies a view as the UI does: the reset, the removals, the new and changed elements, the surface.
    fn apply(&mut self, view: &SubdView, envelope: &[u8]) {
        let buffers = Buffers(pm_protocol::split_envelope(envelope).expect("an envelope").buffers);
        if view.reset {
            self.vertices.clear();
            self.edges.clear();
            self.faces.clear();
        }
        for gone in &view.removed {
            let key = (gone.number, u32::from(gone.image));
            let removed = match gone.kind {
                SubdKind::Vertex => self.vertices.remove(&key).is_some(),
                SubdKind::Edge => self.edges.remove(&key).is_some(),
                SubdKind::Face => self.faces.remove(&key).is_some(),
            };
            assert!(removed, "the view removes an element the UI holds: {gone:?}");
        }
        let v = &view.vertices;
        let (numbers, images) = (buffers.u32s(&v.numbers), buffers.u32s(&v.images));
        let (positions, flags) = (buffers.f32s(&v.positions), buffers.u32s(&v.flags));
        for k in 0..numbers.len() {
            let at = [positions[3 * k], positions[3 * k + 1], positions[3 * k + 2]];
            self.vertices.insert((numbers[k], images[k]), (at, flags[k]));
        }
        let e = &view.edges;
        let (numbers, images) = (buffers.u32s(&e.numbers), buffers.u32s(&e.images));
        let (ends, end_images) = (buffers.u32s(&e.vertices), buffers.u32s(&e.vertex_images));
        let (sharpness, flags) = (buffers.f32s(&e.sharpness), buffers.u32s(&e.flags));
        for k in 0..numbers.len() {
            let both = [
                (ends[2 * k], end_images[2 * k]),
                (ends[2 * k + 1], end_images[2 * k + 1]),
            ];
            self.edges
                .insert((numbers[k], images[k]), (both, sharpness[k], flags[k]));
        }
        let f = &view.faces;
        let (numbers, images) = (buffers.u32s(&f.numbers), buffers.u32s(&f.images));
        let (offsets, corners, corner_images) = (
            buffers.u32s(&f.offsets),
            buffers.u32s(&f.corners),
            buffers.u32s(&f.corner_images),
        );
        assert_eq!(offsets.len(), numbers.len() + 1);
        for k in 0..numbers.len() {
            let range = offsets[k] as usize..offsets[k + 1] as usize;
            let corner = range.map(|c| (corners[c], corner_images[c])).collect();
            self.faces.insert((numbers[k], images[k]), corner);
        }
        for id in &view.removed_surface {
            assert!(self.surface.remove(id).is_some(), "the view drops a face the UI holds");
        }
        for mesh in &view.surface {
            let triangles = buffers.u32s(&mesh.triangles);
            let (faces, face_images) = (buffers.u32s(&mesh.cage_faces), buffers.u32s(&mesh.cage_face_images));
            assert_eq!(faces.len() * 3, triangles.len(), "a cage face per triangle");
            self.surface.insert(
                mesh.id,
                HeldMesh {
                    key: mesh.key,
                    kind: mesh.kind,
                    positions: buffers.f32s(&mesh.positions),
                    normals: buffers.f32s(&mesh.normals),
                    triangles,
                    cage_faces: faces.into_iter().zip(face_images).collect(),
                },
            );
        }
    }

    /// True if both hold the same cage and the same surface, whatever ids the meshes of the surface are held under: the
    /// ids are the identity of a face for as long as the UI holds it, and a fresh view numbers them anew.
    pub(super) fn same_as(&self, other: &Held) -> bool {
        let meshes = |held: &Held| {
            let mut meshes: Vec<String> = held.surface.values().map(|mesh| format!("{mesh:?}")).collect();
            meshes.sort();
            meshes
        };
        self.vertices == other.vertices
            && self.edges == other.edges
            && self.faces == other.faces
            && meshes(self) == meshes(other)
    }

    /// The numbers of the elements of a kind, image 0, in ascending order.
    pub(super) fn numbers(&self, kind: SubdKind) -> Vec<u32> {
        match kind {
            SubdKind::Vertex => self.vertices.keys().filter(|k| k.1 == 0).map(|k| k.0).collect(),
            SubdKind::Edge => self.edges.keys().filter(|k| k.1 == 0).map(|k| k.0).collect(),
            SubdKind::Face => self.faces.keys().filter(|k| k.1 == 0).map(|k| k.0).collect(),
        }
    }
}

/// A session with the UI's view of one open cage.
pub(super) struct Cage3 {
    pub(super) ui: Ui,
    pub(super) feature: NameId,
    pub(super) held: Held,
    pub(super) last: SubdView,
}

/// The view and the elements of an answer, with the bytes it came in.
pub(super) struct Answer {
    pub(super) view: SubdView,
    pub(super) created: Vec<SubdElement>,
    pub(super) selection: Vec<SubdElement>,
    pub(super) deviation: Option<f64>,
    pub(super) views: Vec<ModelView>,
    pub(super) envelope: Vec<u8>,
}

impl Cage3 {
    /// A session with a Subd feature inserted (a draft, as the mode inserts it) and its cage opened.
    pub(super) fn open() -> Cage3 {
        let mut ui = Ui::new();
        ui.send(RequestBody::Hello {
            version: PROTOCOL_VERSION,
        });
        Cage3::open_in(ui).0
    }

    /// A Subd feature inserted at the end of the part of `ui` (a draft, as the mode inserts it) and its cage opened;
    /// the answer to the opening, which carries the base view of the feature.
    pub(super) fn open_in(ui: Ui) -> (Cage3, Answer) {
        let mut ui = ui;
        let (part, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec: FeatureSpec::Subd {
                    faces: pm_protocol::feature::SubdFaces::Merged,
                },
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let feature = part.features.last().expect("the feature").name;
        let mut cage = Cage3 {
            ui,
            feature,
            held: Held::default(),
            last: dummy_view(),
        };
        let answer = cage.open_again();
        (cage, answer)
    }

    /// Opens the cage of the feature.
    pub(super) fn open_again(&mut self) -> Answer {
        let answer = self.answer(RequestBody::OpenSubd {
            thickness: None,
            feature: self.feature,
            quality: None,
        });
        self.held = Held::default();
        self.held.apply(&answer.view, &answer.envelope);
        self.last = answer.view.clone();
        answer
    }

    /// Sends a request that is answered with a view.
    pub(super) fn answer(&mut self, body: RequestBody) -> Answer {
        match self.try_answer(body) {
            Ok(answer) => answer,
            Err(error) => panic!("refused: {error:?}"),
        }
    }

    /// Sends a request that is answered with a view or refused.
    pub(super) fn try_answer(&mut self, body: RequestBody) -> Result<Answer, RequestError> {
        let (reply, _, envelope) = self.ui.send_raw(body);
        match reply.result {
            ReplyResult::Ok {
                body:
                    ReplyBody::Subd {
                        subd,
                        created,
                        selection,
                        deviation,
                        views,
                    },
            } => Ok(Answer {
                view: *subd,
                created,
                selection,
                deviation,
                views,
                envelope,
            }),
            ReplyResult::Ok { body } => panic!("not a view of the cage: {body:?}"),
            ReplyResult::Failed { error } => Err(error),
        }
    }

    /// Sends a request whose answer the UI applies to what it holds.
    pub(super) fn apply(&mut self, body: RequestBody) -> Answer {
        let answer = self.answer(body);
        self.held.apply(&answer.view, &answer.envelope);
        self.last = answer.view.clone();
        answer
    }

    pub(super) fn edit(&mut self, ops: Vec<SubdOp>) -> Answer {
        self.apply(RequestBody::EditSubd { ops, quality: None })
    }

    pub(super) fn preview(&mut self, ops: Vec<SubdOp>) -> Answer {
        self.apply(RequestBody::PreviewSubd { ops })
    }

    /// The error of a request that is refused.
    pub(super) fn refused(&mut self, body: RequestBody) -> RequestError {
        self.ui.refused(body)
    }
}

/// An operation of the wire converted for a cage, against a model that has nothing in it; the error is the one the
/// cage itself caused, as the wire shows it.
fn convert(cage: &pm_subd::Cage, op: &SubdOp) -> Result<crate::subd::CageRequest, pm_protocol::subd::SubdErrorView> {
    let state = pm_features::State::empty();
    let names = crate::names::NameTable::new();
    crate::subd::cage_operation(cage, crate::subd::ModelRefs::new(&state, &names), op, None).map_err(|refusal| {
        match refusal {
            crate::errors::Refusal::Subd(view) => view,
            other => panic!("an error of the cage, not {other:?}"),
        }
    })
}

fn dummy_view() -> SubdView {
    // Replaced by the first answer; a view of an empty cage.
    let mut writer = pm_protocol::EnvelopeWriter::new();
    SubdView {
        feature: NameId(0),
        reset: true,
        vertices: pm_protocol::subd::SubdVertices {
            numbers: writer.push_u32(&[]),
            images: writer.push_u32(&[]),
            positions: writer.push_f32(&[]),
            flags: writer.push_u32(&[]),
        },
        edges: pm_protocol::subd::SubdEdges {
            numbers: writer.push_u32(&[]),
            images: writer.push_u32(&[]),
            vertices: writer.push_u32(&[]),
            vertex_images: writer.push_u32(&[]),
            sharpness: writer.push_f32(&[]),
            flags: writer.push_u32(&[]),
        },
        faces: pm_protocol::subd::SubdCageFaces {
            numbers: writer.push_u32(&[]),
            images: writer.push_u32(&[]),
            offsets: writer.push_u32(&[0]),
            corners: writer.push_u32(&[]),
            corner_images: writer.push_u32(&[]),
        },
        removed: Vec::new(),
        surface: Vec::new(),
        removed_surface: Vec::new(),
        density: 1,
        can_undo: false,
        can_redo: false,
        previewing: false,
        findings: pm_protocol::subd::SubdCounts {
            irregular_vertices: 0,
            highest_valence: 0,
            non_quad_faces: 0,
            boundary_loops: 0,
            automatic_corners: 0,
            corner_frames: 0,
            refused: false,
        },
        error: None,
        matches: Vec::new(),
    }
}

/// Finishes the open cage; the part and the changes of its views.
pub(super) fn finish(ui: &mut Ui) -> (PartView, Vec<ModelView>) {
    match ui.send(RequestBody::FinishSubd { quality: None }) {
        ReplyBody::SubdClosed {
            part: Some(part),
            views,
            ..
        } => (part, views),
        other => panic!("a closed cage and the part, not {other:?}"),
    }
}

pub(super) fn subd_error(error: RequestError) -> pm_protocol::subd::SubdErrorView {
    match error {
        RequestError::Subd { error } => error,
        other => panic!("an error of the cage, not {other:?}"),
    }
}

#[test]
fn a_new_cage_opens_empty_and_every_answer_is_a_difference_that_adds_up_to_the_full_view() {
    let mut cage = Cage3::open();
    assert!(cage.last.reset && cage.held.vertices.is_empty() && cage.held.surface.is_empty());
    assert!(!cage.last.can_undo && !cage.last.can_redo && cage.last.error.is_none());

    let boxed = cage.edit(vec![box_op([2, 2, 2])]);
    assert!(!boxed.view.reset, "a new component is a difference");
    assert_eq!(cage.held.numbers(SubdKind::Face).len(), 24);
    assert!(!cage.held.surface.is_empty());
    assert!(boxed.view.can_undo && !boxed.view.can_redo);
    assert_eq!(boxed.created.len(), 26 + 48 + 24, "26 vertices, 48 edges and 24 faces");

    // An Extrude of a face, an Insert Loop on an edge, a Crease on two edges, a move of one vertex.
    let top = *cage.held.numbers(SubdKind::Face).last().expect("a face");
    let extruded = cage.edit(vec![SubdOp::ExtrudeFaces {
        faces: vec![face(top)],
        grouping: SubdGrouping::Region,
        direction: pm_protocol::subd::SubdExtrudeDirection::Normal,
        distance: 0.5,
    }]);
    assert!(
        !extruded.selection.is_empty(),
        "the extruded faces stay selected for the next drag"
    );
    let ring = cage.held.numbers(SubdKind::Edge)[3];
    cage.edit(vec![SubdOp::InsertLoop {
        edge: edge(ring),
        count: 1,
        spacing: SubdLoopSpacing::Equal,
    }]);
    let edges = cage.held.numbers(SubdKind::Edge);
    cage.edit(vec![SubdOp::Crease {
        edges: vec![edge(edges[0]), edge(edges[5])],
        vertices: Vec::new(),
    }]);
    let first_vertex = cage.held.numbers(SubdKind::Vertex)[0];
    let moved = cage.edit(vec![translation(vec![vertex(first_vertex)], [0.0, 0.0, 0.25])]);
    // A move of one vertex lists that vertex, no edge and no face, and not the whole surface.
    let writer = Buffers(
        pm_protocol::split_envelope(&moved.envelope)
            .expect("an envelope")
            .buffers,
    );
    assert_eq!(writer.u32s(&moved.view.vertices.numbers), vec![first_vertex]);
    assert!(writer.u32s(&moved.view.edges.numbers).is_empty() && writer.u32s(&moved.view.faces.numbers).is_empty());
    assert!(!moved.view.surface.is_empty() && moved.view.surface.len() < cage.held.surface.len());

    // Finish, open again: the full view of the final state equals what the differences added up to.
    let before = cage.held.clone();
    let density = cage.last.density;
    finish(&mut cage.ui);
    let fresh = cage.open_again();
    assert!(fresh.view.reset);
    assert_eq!(fresh.view.density, density);
    assert!(
        cage.held.same_as(&before),
        "the full view is what the differences added up to"
    );
}

#[test]
fn a_preview_changes_what_is_shown_and_its_end_restores_it_exactly_with_the_density_kept() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([2, 2, 2])]);
    let start = cage.held.clone();
    let density = cage.last.density;
    let vertices = cage.held.numbers(SubdKind::Vertex);
    // A drag: previews of a move of three vertices, each from the state before the drag.
    for step in 1..=3 {
        let answer = cage.preview(vec![translation(
            vertices[..3].iter().map(|&n| vertex(n)).collect(),
            [0.0, 0.0, 0.1 * f64::from(step)],
        )]);
        assert!(
            answer.view.previewing && answer.view.density == density,
            "the density stays"
        );
        assert!(answer.view.can_undo, "a preview makes no step of the history");
        assert_ne!(cage.held, start);
    }
    let ended = cage.apply(RequestBody::EndSubdPreview);
    assert!(!ended.view.previewing);
    assert_eq!(
        cage.held, start,
        "the end of the preview shows the cage exactly as it was"
    );
    // The history is the same: one step (the box).
    cage.apply(RequestBody::UndoSubd { quality: None });
    assert!(cage.held.vertices.is_empty());
    assert!(cage.refused(RequestBody::UndoSubd { quality: None }) != RequestError::SessionLost);
}

#[test]
fn undo_and_redo_move_between_the_states_and_refuse_at_the_ends() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([1, 1, 1])]);
    let boxed = cage.held.clone();
    let vertices = cage.held.numbers(SubdKind::Vertex);
    cage.edit(vec![translation(vec![vertex(vertices[0])], [0.0, 0.0, 1.0])]);
    let moved = cage.held.clone();
    assert_ne!(boxed, moved);
    let undone = cage.apply(RequestBody::UndoSubd { quality: None });
    assert!(undone.view.can_undo && undone.view.can_redo);
    assert_eq!(cage.held, boxed);
    let redone = cage.apply(RequestBody::RedoSubd { quality: None });
    assert!(!redone.view.can_redo);
    assert_eq!(cage.held, moved);
    assert!(matches!(
        cage.refused(RequestBody::RedoSubd { quality: None }),
        RequestError::WrongState { code } if code == "SubdCanRedo"
    ));
    cage.apply(RequestBody::UndoSubd { quality: None });
    cage.apply(RequestBody::UndoSubd { quality: None });
    assert!(matches!(
        cage.refused(RequestBody::UndoSubd { quality: None }),
        RequestError::WrongState { code } if code == "SubdCanUndo"
    ));
    assert!(cage.held.vertices.is_empty());
}

#[test]
fn finish_builds_the_bodies_as_one_step_of_the_part_and_a_reopened_cage_is_the_one_finished() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([2, 2, 2])]);
    let held = cage.held.clone();
    // Nothing of the cage is in the part until it is finished.
    let (closed, views) = finish(&mut cage.ui);
    assert_eq!(closed.features[0].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies.len(), 1);
    assert!(closed.can_undo);
    // One step: the part before is the part with the empty feature.
    let (undone, views) = part(cage.ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(undone.features.len(), 1);
    assert!(views[0].bodies.is_empty(), "the empty cage makes no body");
    let (redone, views) = part(cage.ui.send(RequestBody::Redo { quality: None }));
    assert_eq!(redone.features.len(), 1);
    assert_eq!(views[0].bodies.len(), 1);
    cage.open_again();
    assert_eq!(cage.held, held);
}

#[test]
fn a_cage_finished_as_it_was_opened_leaves_the_history_of_the_part() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([1, 1, 1])]);
    finish(&mut cage.ui);
    part(cage.ui.send(RequestBody::Undo { quality: None }));
    part(cage.ui.send(RequestBody::Redo { quality: None }));
    cage.open_again();
    let closed = cage.ui.send(RequestBody::FinishSubd { quality: None });
    assert!(matches!(closed, ReplyBody::SubdClosed { part: None, .. }));
    // The step undone is the one that made the box.
    let (_, views) = part(cage.ui.send(RequestBody::Undo { quality: None }));
    assert!(views[0].bodies.is_empty());
}

#[test]
fn a_part_saved_while_its_cage_is_open_holds_the_cage_as_it_is() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([1, 1, 1])]);
    let ReplyBody::PartFile { content } = cage.ui.send(RequestBody::SavePart) else {
        panic!("a part file")
    };
    let mut again = Ui::new();
    let (_, views) = part(again.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(views[0].bodies.len(), 1, "the box of the cage");
}

#[test]
fn cancel_drops_the_edits_and_a_draft_is_removed_with_its_cage() {
    // A feature with a cage: cancel keeps it as it was and answers without a part.
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([1, 1, 1])]);
    finish(&mut cage.ui);
    cage.open_again();
    let finished = cage.held.clone();
    cage.edit(vec![translation(vec![vertex(1)], [0.0, 0.0, 3.0])]);
    assert_ne!(cage.held, finished);
    let ReplyBody::SubdClosed {
        part: closed, views, ..
    } = cage.ui.send(RequestBody::CancelSubd { quality: None })
    else {
        panic!("the cage is closed")
    };
    assert!(closed.is_none() && views.is_empty());
    cage.open_again();
    assert_eq!(cage.held, finished, "the edits were dropped");
    cage.ui.send(RequestBody::CancelSubd { quality: None });

    // A draft that was never finished is gone with its cage, as a step of the part.
    let mut draft = Cage3::open();
    draft.edit(vec![box_op([1, 1, 1])]);
    let ReplyBody::SubdClosed { part: Some(after), .. } = draft.ui.send(RequestBody::CancelSubd { quality: None })
    else {
        panic!("a draft is removed and the part answered")
    };
    assert!(after.features.is_empty());
    assert!(after.can_undo, "the removal is a step the user can undo");
    let (back, _) = part(draft.ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(back.features.len(), 1);
}

#[test]
fn while_a_cage_is_open_the_part_cannot_change_and_nothing_else_opens() {
    let mut cage = Cage3::open();
    let wrong = |error: RequestError, expected: &str| {
        assert!(
            matches!(&error, RequestError::WrongState { code } if code == expected),
            "{error:?}"
        );
    };
    wrong(
        cage.refused(RequestBody::Edit {
            edit: FeatureEdit::Remove { feature: cage.feature },
            quality: None,
        }),
        "SubdClosed",
    );
    wrong(cage.refused(RequestBody::Undo { quality: None }), "SubdClosed");
    wrong(
        cage.refused(RequestBody::OpenSubd {
            thickness: None,
            feature: cage.feature,
            quality: None,
        }),
        "SubdClosed",
    );
    wrong(
        cage.refused(RequestBody::OpenSketch {
            feature: cage.feature,
            quality: None,
        }),
        "SubdClosed",
    );
    // The refusals changed nothing: the cage still edits.
    cage.edit(vec![box_op([1, 1, 1])]);
    // Without an open cage the requests of the mode are refused.
    finish(&mut cage.ui);
    wrong(
        cage.refused(RequestBody::EditSubd {
            ops: Vec::new(),
            quality: None,
        }),
        "SubdOpen",
    );
    wrong(cage.refused(RequestBody::CheckSubd), "SubdOpen");
    wrong(cage.refused(RequestBody::FinishSubd { quality: None }), "SubdOpen");
}

#[test]
fn a_sketch_open_refuses_the_cage_and_a_cage_open_refuses_a_sketch() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let insert = |ui: &mut Ui, spec: FeatureSpec| {
        part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }))
        .0
    };
    let sketch_spec = FeatureSpec::Sketch {
        placement: PlaneChoice::Base { plane: BasePlane::Top },
        flip: false,
    };
    let subd_spec = FeatureSpec::Subd {
        faces: pm_protocol::feature::SubdFaces::Merged,
    };
    let sketch_feature = insert(&mut ui, sketch_spec).features[0].name;
    let subd_feature = insert(&mut ui, subd_spec).features[1].name;
    ui.send(RequestBody::OpenSketch {
        feature: sketch_feature,
        quality: None,
    });
    let error = ui.refused(RequestBody::OpenSubd {
        thickness: None,
        feature: subd_feature,
        quality: None,
    });
    assert!(
        matches!(&error, RequestError::WrongState { code } if code == "SketchClosed"),
        "{error:?}"
    );
    ui.send(RequestBody::CancelSketch);
    ui.send(RequestBody::OpenSubd {
        thickness: None,
        feature: subd_feature,
        quality: None,
    });
    let error = ui.refused(RequestBody::OpenSketch {
        feature: sketch_feature,
        quality: None,
    });
    assert!(
        matches!(&error, RequestError::WrongState { code } if code == "SubdClosed"),
        "{error:?}"
    );
}

#[test]
fn a_request_that_names_what_the_cage_does_not_have_or_fails_is_refused_with_the_elements_and_changes_nothing() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([2, 2, 2])]);
    let held = cage.held.clone();
    // An element the cage does not have, and an element of the wrong kind.
    let unknown = subd_error(cage.refused(RequestBody::EditSubd {
        ops: vec![SubdOp::Delete {
            elements: vec![face(9999)],
        }],
        quality: None,
    }));
    assert_eq!(
        (unknown.code.as_str(), unknown.elements.clone()),
        ("Request.UnknownElement", vec![face(9999)])
    );
    let wrong = subd_error(cage.refused(RequestBody::EditSubd {
        ops: vec![SubdOp::Collapse { edges: vec![vertex(1)] }],
        quality: None,
    }));
    assert_eq!(
        (wrong.code.as_str(), wrong.elements.clone()),
        ("Request.WrongKind.Edge", vec![vertex(1)])
    );
    // An operation that fails names the elements: an inner edge is no boundary edge.
    let inner = cage.held.numbers(SubdKind::Edge)[0];
    let failed = subd_error(cage.refused(RequestBody::EditSubd {
        ops: vec![SubdOp::ExtrudeEdges {
            edges: vec![edge(inner)],
            direction: pm_protocol::subd::SubdEdgeDirection::Outward,
            distance: 1.0,
        }],
        quality: None,
    }));
    assert_eq!(
        (failed.code.as_str(), failed.elements.clone()),
        ("Cage.NotBoundary", vec![edge(inner)])
    );
    // A length that is no length, with the parameter it is about.
    let size = subd_error(cage.refused(RequestBody::EditSubd {
        ops: vec![SubdOp::Box {
            placement: SubdPlacement {
                frame: WORLD,
                anchor: SubdAnchor::Corner,
            },
            length: -1.0,
            width: 1.0,
            height: 1.0,
            faces: [1, 1, 1],
        }],
        quality: None,
    }));
    assert_eq!(size.code, "Cage.SizeNotPositive.Length");
    // A batch is all or none: the first operation is good and the second fails.
    cage.refused(RequestBody::EditSubd {
        ops: vec![
            translation(vec![vertex(1)], [0.0, 0.0, 2.0]),
            SubdOp::Delete {
                elements: vec![face(9999)],
            },
        ],
        quality: None,
    });
    cage.apply(RequestBody::EndSubdPreview);
    assert_eq!(cage.held, held, "nothing of a refused request is kept");
    // The text of an OBJ file that is no mesh.
    let obj = subd_error(cage.refused(RequestBody::EditSubd {
        ops: vec![SubdOp::ImportMesh {
            text: "v 0 0 0\nf 1 2 3\n".to_string(),
            creases_at_unwelded_edges: false,
        }],
        quality: None,
    }));
    assert_eq!(obj.code, "Obj.IndexOutOfRange");
}

#[test]
fn the_image_of_every_element_follows_the_order_the_operation_lists_its_elements_not_the_order_of_the_request() {
    use pm_subd::{Anchor, BoxParameters, CageOp, Element, NoGeometry, Placement};
    let boxed = BoxParameters {
        placement: Placement {
            frame: pm_geometry::Frame::WORLD,
            anchor: Anchor::Centre,
        },
        length: 1.0,
        width: 1.0,
        height: 1.0,
        faces: [1, 1, 1],
    };
    let cage = pm_subd::Cage::new()
        .apply(&CageOp::Box(boxed), &NoGeometry)
        .expect("a box")
        .cage;
    let on = |kind, number, image| SubdElement { kind, number, image };
    // The request names a face (image 2) before two vertices (images 5 and 7); the operation lists its vertices first.
    let op = SubdOp::Transform {
        elements: SubdMoved::Elements {
            elements: vec![
                on(SubdKind::Face, 1, 2),
                on(SubdKind::Vertex, 3, 5),
                on(SubdKind::Vertex, 1, 7),
            ],
        },
        motion: SubdMotion::Translation { offset: [0.0; 3] },
        soft: None,
        space: SubdSpace::World,
    };
    let request = convert(&cage, &op).expect("converts");
    assert_eq!(request.images, vec![5, 7, 2]);
    let listed = request.op.elements();
    assert_eq!(listed.len(), 3);
    assert!(matches!(listed[0], Element::Vertex(_)) && matches!(listed[2], Element::Face(_)));
    // A vertex named twice with different images keeps each its own.
    let twice = SubdOp::Weld {
        vertices: vec![
            on(SubdKind::Vertex, 1, 0),
            on(SubdKind::Vertex, 1, 1),
            on(SubdKind::Vertex, 2, 3),
        ],
        target: pm_protocol::subd::SubdWeldTarget::First,
    };
    assert_eq!(convert(&cage, &twice).expect("converts").images, vec![0, 1, 3]);
    // An operation that names nothing has no image.
    assert!(convert(&cage, &box_op([1, 1, 1])).expect("converts").images.is_empty());
}

#[test]
fn a_number_that_is_not_finite_never_reaches_the_kernel() {
    // JSON has no NaN, so the wire cannot carry one; the mapping refuses it all the same.
    let cage = pm_subd::Cage::new();
    let nan = translation(vec![vertex(1)], [f64::NAN, 0.0, 0.0]);
    assert_eq!(
        convert(&cage, &nan).expect_err("not finite").code,
        "Request.NotFinite.offset"
    );
    let flat = SubdOp::Flatten {
        vertices: Vec::new(),
        plane: Some(FrameView {
            z: [0.0, 0.0, 0.0],
            ..WORLD
        }),
    };
    assert_eq!(
        convert(&cage, &flat).expect_err("no axis").code,
        "Request.BadFrame.plane"
    );
    let line = SubdOp::Straighten {
        vertices: Vec::new(),
        line: Some(pm_protocol::subd::SubdLine {
            origin: [0.0; 3],
            direction: [0.0; 3],
        }),
    };
    assert_eq!(
        convert(&cage, &line).expect_err("no direction").code,
        "Request.ZeroDirection.direction"
    );
}

#[test]
fn a_cage_that_folds_answers_with_the_error_and_keeps_the_last_surface() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([2, 2, 2])]);
    let surface = cage.held.surface.clone();
    let positions: Vec<([f32; 3], u32)> = cage.held.vertices.values().copied().collect();
    assert!(cage.last.error.is_none());
    // Two vertices of one face on one spot: the cell has no extent.
    let ids = cage.held.numbers(SubdKind::Vertex);
    let first = cage.held.vertices[&(ids[0], 0)].0;
    let target = cage.held.vertices[&(ids[1], 0)].0;
    let offset = [
        f64::from(first[0] - target[0]),
        f64::from(first[1] - target[1]),
        f64::from(first[2] - target[2]),
    ];
    let answer = cage.edit(vec![translation(vec![vertex(ids[1])], offset)]);
    let error = answer.view.error.as_ref().expect("the cage is refused");
    assert!(error.code.starts_with("Surface."), "{}", error.code);
    assert!(!error.elements.is_empty() && error.elements.iter().all(|e| e.kind == SubdKind::Face));
    assert!(answer.view.findings.refused);
    assert!(
        answer.view.surface.is_empty() && answer.view.removed_surface.is_empty(),
        "no surface change"
    );
    assert_eq!(cage.held.surface, surface, "the last surface stays");
    assert_ne!(
        cage.held.vertices.values().copied().collect::<Vec<_>>(),
        positions,
        "the cage did change"
    );
    // The cage can be repaired by undo, and the findings say so.
    let undone = cage.apply(RequestBody::UndoSubd { quality: None });
    assert!(undone.view.error.is_none() && !undone.view.findings.refused);
    assert_eq!(cage.held.surface, surface);
    // Check on a cage that folds names the same.
    cage.edit(vec![translation(vec![vertex(ids[1])], offset)]);
    let ReplyBody::SubdFindings { findings } = cage.ui.send(RequestBody::CheckSubd) else {
        panic!("findings")
    };
    assert_eq!(
        findings.error.as_ref().map(|e| e.code.as_str()),
        cage.last.error.as_ref().map(|e| e.code.as_str())
    );
}

/// The cage of a box of 4 × 2 × 2 faces made symmetric at the plane x = 0: the half with x ≥ 0 is the domain.
pub(super) fn symmetric() -> Cage3 {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([4, 2, 2])]);
    let faces = cage.held.numbers(SubdKind::Face);
    let plane = FrameView {
        origin: [0.0, 0.0, 0.0],
        x: [0.0, 1.0, 0.0],
        y: [0.0, 0.0, 1.0],
        z: [1.0, 0.0, 0.0],
    };
    cage.edit(vec![SubdOp::MirrorSymmetry {
        faces: vec![face(faces[0])],
        planes: vec![plane],
    }]);
    cage
}

#[test]
fn a_symmetric_cage_shows_every_image_and_an_element_addressed_by_its_image_edits_the_right_side() {
    let mut cage = symmetric();
    // Every element of the domain with x > 0 has an image 1 on the other side.
    let images: Vec<u32> = cage.held.vertices.keys().filter(|k| k.1 == 1).map(|k| k.0).collect();
    assert!(!images.is_empty());
    let source = images
        .iter()
        .copied()
        .find(|&n| cage.held.vertices[&(n, 0)].0[0] > 0.5)
        .expect("a vertex off the plane");
    let (at_source, at_image) = (cage.held.vertices[&(source, 0)].0, cage.held.vertices[&(source, 1)].0);
    assert!((at_source[0] + at_image[0]).abs() < 1e-6, "mirror images");
    // Move the image outwards (to smaller x) and up: the source follows mirrored.
    let image = SubdElement {
        kind: SubdKind::Vertex,
        number: source,
        image: 1,
    };
    cage.edit(vec![translation(vec![image], [-0.25, 0.0, 0.5])]);
    let (now_source, now_image) = (cage.held.vertices[&(source, 0)].0, cage.held.vertices[&(source, 1)].0);
    assert!(
        (now_image[0] - (at_image[0] - 0.25)).abs() < 1e-5,
        "the image moved outwards"
    );
    assert!(
        (now_source[0] - (at_source[0] + 0.25)).abs() < 1e-5,
        "the source moved outwards on its side"
    );
    assert!((now_source[2] - (at_source[2] + 0.5)).abs() < 1e-5 && (now_image[2] - (at_image[2] + 0.5)).abs() < 1e-5);
    // The surface is that of the whole cage: its triangles lie in faces of both sides, by image.
    let sides: std::collections::BTreeSet<u32> = cage
        .held
        .surface
        .values()
        .flat_map(|mesh| mesh.cage_faces.iter().map(|&(_, image)| image))
        .collect();
    assert_eq!(sides, std::collections::BTreeSet::from([0, 1]));
    // A symmetric cage opens again as it was finished, with the symmetry.
    let held = cage.held.clone();
    finish(&mut cage.ui);
    cage.open_again();
    assert!(cage.held.same_as(&held));
    let ReplyBody::PartFile { content } = cage.ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let json: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    assert_eq!(
        json["features"][0]["content"]["cage"]["symmetries"][0]["kind"]["type"],
        "mirror"
    );
    // The file round trip keeps the symmetry: the cage of the opened part shows the same images.
    let mut again = Ui::new();
    again.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (opened, views) = part(again.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[0].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies.len(), 1, "the body of the whole cage");
}

#[test]
fn the_selection_queries_answer_with_elements_of_the_shown_cage() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([2, 2, 2])]);
    let select = |cage: &mut Cage3, query: SubdSelectQuery| match cage.ui.send(RequestBody::SelectSubd { query }) {
        ReplyBody::SubdSelection { elements } => elements,
        other => panic!("a selection, not {other:?}"),
    };
    let every = |kinds: SubdKinds| SubdSelectQuery::All { kinds };
    let faces = select(
        &mut cage,
        every(SubdKinds {
            vertices: false,
            edges: false,
            faces: true,
        }),
    );
    assert_eq!(faces.len(), 24);
    assert!(faces.iter().all(|f| f.kind == SubdKind::Face && f.image == 0));
    // The edge loop through an edge of the box: 8 edges around it.
    let first_edge = cage.held.numbers(SubdKind::Edge)[0];
    let around = select(&mut cage, SubdSelectQuery::Loop { edge: edge(first_edge) });
    assert!(!around.is_empty() && around.iter().any(|e| e.kind == SubdKind::Edge));
    let ring = select(&mut cage, SubdSelectQuery::Ring { edge: edge(first_edge) });
    assert!(ring.iter().all(|e| e.kind == SubdKind::Edge));
    // The irregular vertices of a box are its eight corners.
    let irregular = select(
        &mut cage,
        SubdSelectQuery::Similar {
            kind: SubdSimilar::IrregularVertices,
        },
    );
    assert_eq!(irregular.len(), 8);
    // Crease two edges and ask for every creased edge.
    let edges = cage.held.numbers(SubdKind::Edge);
    cage.edit(vec![SubdOp::Crease {
        edges: vec![edge(edges[0]), edge(edges[1])],
        vertices: Vec::new(),
    }]);
    let creased = select(
        &mut cage,
        SubdSelectQuery::Similar {
            kind: SubdSimilar::CreasedEdges,
        },
    );
    assert_eq!(creased, vec![edge(edges[0]), edge(edges[1])]);
    // Grow, invert and linked.
    let grown = select(
        &mut cage,
        SubdSelectQuery::Grow {
            elements: vec![face(1)],
        },
    );
    assert!(grown.len() > 1);
    let inverted = select(
        &mut cage,
        SubdSelectQuery::Invert {
            elements: vec![face(1)],
            kinds: SubdKinds {
                vertices: false,
                edges: false,
                faces: true,
            },
        },
    );
    assert_eq!(inverted.len(), 23);
    let linked = select(
        &mut cage,
        SubdSelectQuery::Linked {
            elements: vec![face(1)],
        },
    );
    assert!(linked.iter().filter(|e| e.kind == SubdKind::Face).count() == 24);
    // A query that names an element the cage does not have is refused.
    let error = subd_error(cage.refused(RequestBody::SelectSubd {
        query: SubdSelectQuery::Loop { edge: edge(9999) },
    }));
    assert_eq!(error.code, "Request.UnknownElement");
}

#[test]
fn check_lists_what_the_cage_will_make_of_its_surface_and_every_view_carries_the_numbers() {
    let mut cage = Cage3::open();
    let boxed = cage.edit(vec![box_op([1, 1, 1])]);
    let ReplyBody::SubdFindings { findings } = cage.ui.send(RequestBody::CheckSubd) else {
        panic!("findings")
    };
    assert_eq!(findings.counts, boxed.view.findings);
    assert_eq!(findings.irregular_vertices.len(), 8);
    assert!(
        findings
            .irregular_vertices
            .iter()
            .all(|v| v.valence == 3 && v.vertex.kind == SubdKind::Vertex)
    );
    assert!(findings.non_quad_faces.is_empty() && findings.boundary_loops.is_empty() && findings.error.is_none());
    assert_eq!(
        (findings.counts.irregular_vertices, findings.counts.highest_valence),
        (8, 3)
    );
    // A plane has a boundary loop and four automatic corners.
    cage.edit(vec![SubdOp::Plane {
        placement: SubdPlacement {
            frame: WORLD,
            anchor: SubdAnchor::Corner,
        },
        length: 1.0,
        width: 1.0,
        faces: [2, 2],
    }]);
    let ReplyBody::SubdFindings { findings } = cage.ui.send(RequestBody::CheckSubd) else {
        panic!("findings")
    };
    assert_eq!(findings.boundary_loops.len(), 1);
    assert_eq!(findings.automatic_corners.len(), 4);
    assert_eq!(cage.last.findings.boundary_loops, 1);
}

#[test]
fn the_cage_and_the_shown_surface_export_as_obj_text() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([1, 1, 1])]);
    let ReplyBody::SubdMesh { content } = cage.ui.send(RequestBody::ExportSubdMesh { what: SubdExport::Cage }) else {
        panic!("a mesh")
    };
    assert!(content.starts_with("# purrametric cage"));
    assert_eq!(content.lines().filter(|l| l.starts_with("v ")).count(), 8);
    assert_eq!(content.lines().filter(|l| l.starts_with("f ")).count(), 6);
    let ReplyBody::SubdMesh { content } = cage.ui.send(RequestBody::ExportSubdMesh {
        what: SubdExport::Surface,
    }) else {
        panic!("a mesh")
    };
    assert!(content.starts_with("# purrametric surface"));
    let triangles = content.lines().filter(|l| l.starts_with("f ")).count();
    let held: usize = cage.held.surface.values().map(|m| m.triangles.len() / 3).sum();
    assert_eq!(triangles, held, "the triangles the UI holds");
    // Nothing to export from an empty cage's surface.
    let mut empty = Cage3::open();
    assert!(matches!(
        empty.refused(RequestBody::ExportSubdMesh { what: SubdExport::Surface }),
        RequestError::WrongState { code } if code == "SubdSurface"
    ));
    // Import Mesh adds the faces of a file as a component; the cage written reads back.
    let ReplyBody::SubdMesh { content } = cage.ui.send(RequestBody::ExportSubdMesh { what: SubdExport::Cage }) else {
        panic!("a mesh")
    };
    empty.edit(vec![SubdOp::ImportMesh {
        text: content,
        creases_at_unwelded_edges: false,
    }]);
    assert_eq!(empty.held.numbers(SubdKind::Face).len(), 6);
}

#[test]
fn the_kinds_of_the_surface_faces_tell_what_they_lie_on() {
    let mut cage = Cage3::open();
    cage.edit(vec![box_op([3, 3, 3])]);
    let kinds: std::collections::BTreeSet<String> =
        cage.held.surface.values().map(|m| format!("{:?}", m.kind)).collect();
    // The corners are caps of three cells, the rest rectangles.
    assert_eq!(
        kinds,
        ["Rectangle", "VertexCap"].map(String::from).into_iter().collect()
    );
}

/// The state of the part in the file of the session.
pub(super) fn state_of(ui: &mut Ui) -> pm_features::Part {
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let opened = crate::file::read_part(&content, &pm_font::NoFonts).expect("reads");
    let mut part = pm_features::Part::restore(
        std::sync::Arc::new(Count::default()),
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables apply");
    part.regenerate(0).expect("regenerates");
    part
}

#[test]
fn the_targets_of_a_pull_give_the_nearest_point_and_the_normal_of_a_planar_and_of_a_cylindrical_face() {
    use pm_numerics::Vec3;
    use pm_subd::GeometrySource;
    // A cylinder of radius 20 about the y axis, from y = 0 to y = 10 (the rectangle of the sketch turned about its side).
    let mut ui = Ui::new();
    cylinder(&mut ui);
    let part = state_of(&mut ui);
    let state = part.current();
    let world = state.world();
    let body = world.body(state.bodies()[0]);
    let body_name = body.name().clone();
    let targets = pm_features::SurfaceTargets::new(state, &[body_name]).expect("a body is a target");
    // Above the end face at y = 10: the nearest point is straight below, the normal points along +y.
    let (point, normal) = targets
        .nearest(Vec3::new(3.0, 15.0, 1.0))
        .expect("a single nearest point");
    assert!(point.coincides(Vec3::new(3.0, 10.0, 1.0), 1e-6), "{point:?}");
    assert!(normal.coincides(Vec3::Y, 1e-6), "{normal:?}");
    // Beside the mantle at mid height: the nearest point is on the cylinder, the normal points away from the axis.
    let (point, normal) = targets
        .nearest(Vec3::new(30.0, 5.0, 0.0))
        .expect("a single nearest point");
    assert!(point.coincides(Vec3::new(20.0, 5.0, 0.0), 1e-6), "{point:?}");
    assert!(normal.coincides(Vec3::X, 1e-6), "{normal:?}");
    // Inside, near the mantle: the mantle is nearer than the end faces, the normal still points away from the axis.
    let (point, normal) = targets
        .nearest(Vec3::new(0.0, 5.0, 18.0))
        .expect("a single nearest point");
    assert!(point.coincides(Vec3::new(0.0, 5.0, 20.0), 1e-6), "{point:?}");
    assert!(normal.coincides(Vec3::Z, 1e-6), "{normal:?}");
    // On the axis all points of the mantle are nearest to a point, but the end faces are nearer: a single point.
    let (point, _) = targets
        .nearest(Vec3::new(0.0, 1.0, 0.0))
        .expect("the end face is nearest");
    assert!(point.coincides(Vec3::new(0.0, 0.0, 0.0), 1e-6), "{point:?}");
    // A name that is no face or body is no target.
    assert!(pm_features::SurfaceTargets::new(state, &[Name::numbered(None, pm_naming::Token::Subd, 7)]).is_err());
    // The same for a planar face of a block.
    let mut ui = Ui::new();
    block(&mut ui, 10.0);
    let part = state_of(&mut ui);
    let state = part.current();
    let faces: Vec<Name> = state.world().faces().iter().map(|(_, f)| f.name().clone()).collect();
    let all = pm_features::SurfaceTargets::new(state, &faces).expect("faces are targets");
    let (point, normal) = all.nearest(Vec3::new(5.0, 5.0, 30.0)).expect("a nearest point");
    assert!(point.coincides(Vec3::new(5.0, 5.0, 10.0), 1e-6), "{point:?}");
    assert!(normal.coincides(Vec3::Z, 1e-6), "{normal:?}");
}

/// The counters of an answer to a request about a cage: what a change of the algorithm moves and a change of the
/// machine does not.
#[derive(Clone, Copy)]
struct Counters {
    /// The faces of the surface the answer carries, each with its mesh.
    faces: usize,
    /// The bytes of the envelope of the answer.
    bytes: usize,
}

impl Counters {
    /// The counters of `answer`.
    fn of(answer: &Answer) -> Counters {
        Counters {
            faces: answer.view.surface.len(),
            bytes: answer.envelope.len(),
        }
    }

    /// Asserts that every counter is within the bound of `request`.
    #[track_caller]
    fn assert_within(self, request: &str, bounds: Counters) {
        assert!(
            self.faces <= bounds.faces,
            "{request}: {} faces of the surface sent, above their bound {}: the update is no longer local",
            self.faces,
            bounds.faces
        );
        assert!(
            self.bytes <= bounds.bytes,
            "{request}: {} bytes sent, above their bound {}",
            self.bytes,
            bounds.bytes
        );
    }
}

/// The bounds of the counters of the requests of a drag and an edit of a cage of 100 × 100 faces, each the value
/// measured with the margin of [`pm_trace::counter_bound`].
struct Bounds {
    /// `OpenSubd`: the whole surface.
    open: Counters,
    /// `PreviewSubd` of 100 neighbouring vertices: the faces that use the points they reach.
    preview: Counters,
    /// `EditSubd` with an Insert Loop across the cage.
    insert_loop: Counters,
}

/// What a request costs on a cage of 100 × 100 faces: its time, printed for the report and never asserted, and its
/// counters, asserted against `bounds`.
fn cost_of(option: pm_protocol::feature::SubdFaces, bounds: &Bounds) {
    use std::time::Instant;
    let mut cage = Cage3::open();
    cage.edit(vec![SubdOp::Plane {
        placement: SubdPlacement {
            frame: WORLD,
            anchor: SubdAnchor::Corner,
        },
        length: 100.0,
        width: 100.0,
        faces: [100, 100],
    }]);
    finish(&mut cage.ui);
    part(cage.ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: cage.feature,
            spec: FeatureSpec::Subd { faces: option },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let started = Instant::now();
    let opened = cage.open_again();
    println!(
        "{option:?}: OpenSubd {:?}, {} bytes, {} faces of the surface, density {}",
        started.elapsed(),
        opened.envelope.len(),
        opened.view.surface.len(),
        opened.view.density
    );
    Counters::of(&opened).assert_within("OpenSubd", bounds.open);
    // A preview that moves 100 neighbouring vertices, twice from the state before, as a drag sends them.
    let vertices = cage.held.numbers(SubdKind::Vertex);
    let moved: Vec<SubdElement> = vertices[5050..5150].iter().map(|&n| vertex(n)).collect();
    for height in [0.5, 0.6] {
        let started = Instant::now();
        let answer = cage.preview(vec![translation(moved.clone(), [0.0, 0.0, height])]);
        println!(
            "{option:?}: PreviewSubd of 100 vertices {:?}, {} bytes, {} faces of the surface",
            started.elapsed(),
            answer.envelope.len(),
            answer.view.surface.len()
        );
        Counters::of(&answer).assert_within("PreviewSubd of 100 vertices", bounds.preview);
    }
    cage.apply(RequestBody::EndSubdPreview);
    // An Insert Loop across the cage.
    let ring = cage.held.numbers(SubdKind::Edge)[500];
    let started = Instant::now();
    let answer = cage.edit(vec![SubdOp::InsertLoop {
        edge: edge(ring),
        count: 1,
        spacing: SubdLoopSpacing::Equal,
    }]);
    println!(
        "{option:?}: EditSubd with an Insert Loop {:?}, {} bytes, {} faces of the surface",
        started.elapsed(),
        answer.envelope.len(),
        answer.view.surface.len()
    );
    Counters::of(&answer).assert_within("EditSubd with an Insert Loop", bounds.insert_loop);
}

#[test]
fn a_cage_of_ten_thousand_faces_merged_costs_in_time_and_bytes() {
    // The values measured. With `Merged` a regular grid is one Face, so every request rebuilds and sends all of it: the
    // bound pins that the cost of a request is that of one Face.
    cost_of(
        pm_protocol::feature::SubdFaces::Merged,
        &Bounds {
            open: Counters {
                faces: 1,
                bytes: counter_bound(11_592_328),
            },
            preview: Counters {
                faces: 1,
                bytes: counter_bound(10_267_416),
            },
            insert_loop: Counters {
                faces: 1,
                bytes: counter_bound(10_424_360),
            },
        },
    );
}

#[test]
fn a_cage_of_ten_thousand_faces_with_a_face_per_cage_face_costs_in_time_and_bytes() {
    // The values measured. A drag and an Insert Loop send the 400 Faces around what changed, not the 10⁴ of the cage.
    cost_of(
        pm_protocol::feature::SubdFaces::PerCageFace,
        &Bounds {
            open: Counters {
                faces: 10_000,
                bytes: counter_bound(17_144_808),
            },
            preview: Counters {
                faces: counter_bound(400),
                bytes: counter_bound(637_416),
            },
            insert_loop: Counters {
                faces: counter_bound(400),
                bytes: counter_bound(690_896),
            },
        },
    );
}
