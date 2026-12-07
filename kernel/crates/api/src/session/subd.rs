//! The open cage of the session: the requests that open it, edit it, preview its edits, select in it, step through its
//! history, check it, export it and close it, by the pattern of the open sketch.
//!
//! The cage is the content of a `Subd` feature, edited on its own with a history of its own ([`History<Cage>`]); the part
//! does not change while it is open, and requests that would change the part are refused. Every request works on a clone
//! of the session's state, which replaces it only if the request is carried out, so an operation that fails leaves the
//! cage as it was.
//!
//! **A batch is all or none.** The operations of a request are applied in order to the cage the history has as its
//! current state; the first that fails fails the request, with the elements it names, and nothing is kept.
//!
//! **Preview and kept changes.** A preview is the result of a batch on the current state, shown in place of it and
//! dropped by the end of the preview, an edit, an undo or a redo; it makes no step of the history and keeps the density of
//! the meshes. A kept change (opening, an edit, an undo, a redo) chooses the density for the quality of the session.
//!
//! **A draft.** A `Subd` feature that had no cage when it was opened is a draft: the part it was inserted into holds it
//! empty, and the mode was started for it. Cancelling the cage removes it, as a step of the history of the part. Closing
//! the cage with a finished feature, or finishing a draft, keeps the feature.

use std::sync::Arc;

use pm_analysis::MeshQuality;
use pm_arena::History;
use pm_errors::Bug;
use pm_features::{Feature, Part, State, SubdFeature};
use pm_naming::Name;
use pm_protocol::model::ModelView;
use pm_protocol::part::{FeatureEdit, ReplyBody};
use pm_protocol::subd::{SubdElement, SubdExport, SubdOp, SubdSelectQuery};
use pm_protocol::{EnvelopeWriter, NameId};
use pm_subd::{Applied, Cage, Element, Elements, GeometrySource, NoGeometry, SubdFaces};

use super::{RegenerationScope, SessionState, Step, regenerate};
use crate::errors::Refusal;
use crate::features::{Input, feature_at};
use crate::subd::{SurfaceTargets, cage_operation, select_query, target_name_list, target_names, wire_elements};
use crate::subd_errors::{Numbering, cage_error_view};
use crate::subd_view::{ShownSubd, ViewParts, findings_view, subd_view};
use crate::views::mesh_quality;

/// The cage open for editing.
///
/// Invariant: `feature` names a `Subd` feature of the current part, which does not change while the cage is open
/// (requests that change the part are refused); `previewed` is the current state of the history with a batch applied, if
/// a preview is shown; `shown` is what the UI holds of the cage and its surface.
#[derive(Clone)]
pub(super) struct OpenSubd {
    feature: Name,
    /// Whether the feature had no cage when it was opened: the mode was started for it, and cancelling removes it.
    draft: bool,
    history: Arc<History<Cage>>,
    previewed: Option<Cage>,
    /// The state before the feature: what is drawn around the cage and what the tools take geometry from.
    input: State,
    faces: SubdFaces,
    /// The chord the density of the meshes is chosen for, in mm.
    chord: f64,
    shown: ShownSubd,
}

impl OpenSubd {
    /// The cage the UI sees: the previewed one, or the current state of the history.
    fn shown_cage(&self) -> &Cage {
        self.previewed.as_ref().unwrap_or_else(|| self.history.current())
    }
}

/// What a batch of operations made of a cage: the cage, and what the operations created and left selected.
struct Batch {
    cage: Cage,
    created: Vec<SubdElement>,
    selection: Vec<SubdElement>,
}

impl SessionState {
    /// Refuses a request while a sketch or a cage is open: the part does not change then.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `SketchClosed` while a sketch is open, `SubdClosed` while a cage is.
    pub(super) fn modes_closed(&self) -> Result<(), Refusal> {
        match (&self.sketch, &self.subd) {
            (Some(_), _) => Err(Refusal::WrongState("SketchClosed")),
            (None, Some(_)) => Err(Refusal::WrongState("SubdClosed")),
            (None, None) => Ok(()),
        }
    }

    /// The open cage.
    fn open_cage(&mut self) -> Result<&mut OpenSubd, Refusal> {
        self.subd.as_mut().ok_or(Refusal::WrongState("SubdOpen"))
    }

    /// The geometry the operation takes from other features: its targets in the state before the feature.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a target that is no Face or Body of that state.
    fn geometry_for(&self, op: &SubdOp, input: &State) -> Result<Box<dyn GeometrySource>, Refusal> {
        let targets = target_names(op);
        if targets.is_empty() {
            return Ok(Box::new(NoGeometry));
        }
        let names = target_name_list(&targets, &self.names)?;
        Ok(Box::new(SurfaceTargets::new(input, &names)?))
    }

    /// The operations applied in order to the cage `from`: the cage after them, the elements they created that still
    /// exist and the elements the last of them leaves selected.
    ///
    /// # Errors
    /// [`Refusal::Subd`] for an element the cage does not have, a number that is no number, the failure of an operation
    /// with the elements it names; the cage the open history holds is not changed.
    fn apply_batch(&self, from: &Cage, input: &State, ops: &[SubdOp]) -> Result<Batch, Refusal> {
        let mut cage = from.clone();
        let mut created: Vec<SubdElement> = Vec::new();
        let mut selection: Vec<SubdElement> = Vec::new();
        for op in ops {
            let request = cage_operation(&cage, op).map_err(|mismatch| Refusal::Subd(mismatch.view()))?;
            let context = self.geometry_for(op, input)?;
            let applied: Applied = cage
                .apply_images(&request.op, &request.images, context.as_ref())
                .map_err(|error| Refusal::Subd(cage_error_view(&error, Numbering::of_domain(&cage))))?;
            let numbering = Numbering::of_domain(&applied.cage);
            created.extend(listed(numbering, &applied.created));
            selection = listed(numbering, &applied.selection);
            cage = applied.cage;
        }
        // What a later operation removed again is not created.
        created.retain(|element| exists(&cage, element));
        Ok(Batch {
            cage,
            created,
            selection,
        })
    }

    /// The view of the open cage and the elements the last request created and selected, as the reply of a request that
    /// changes what the UI shows.
    ///
    /// # Parameters
    /// - `commit`: whether the change is kept, so that the density of the meshes is chosen anew.
    /// - `created`, `selection`: what the operations of the request made and left selected.
    /// - `views`: the changes of the model views to send along.
    fn subd_body(
        &mut self,
        commit: bool,
        created: Vec<SubdElement>,
        selection: Vec<SubdElement>,
        views: Vec<ModelView>,
        writer: &mut EnvelopeWriter,
    ) -> ReplyBody {
        let feature = {
            let open = self.subd.as_ref().expect("a cage is open");
            self.names.id(&open.feature)
        };
        let open = self.subd.as_mut().expect("a cage is open");
        let parts = ViewParts {
            feature,
            cage: open.previewed.as_ref().unwrap_or_else(|| open.history.current()),
            option: open.faces,
            chord: open.chord,
            commit,
            can_undo: open.history.has_previous(),
            can_redo: open.history.has_next(),
            previewing: open.previewed.is_some(),
        };
        let subd = subd_view(&mut open.shown, parts, writer);
        ReplyBody::Subd {
            subd: Box::new(subd),
            created,
            selection,
            views,
        }
    }

    /// Opens the cage of a `Subd` feature, refusing while a sketch or a cage is open. The base view shows what the cage
    /// is drawn among, at `quality`.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `SketchClosed` or `SubdClosed` if a sketch or a cage is open, and with
    /// `InputComputed` if a feature before it fails; [`Refusal::BadRequest`] if `feature` is no `Subd` feature of the
    /// part.
    pub(super) fn open_subd(
        &mut self,
        feature: NameId,
        quality: Option<pm_protocol::model::MeshQualityView>,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        self.modes_closed()?;
        let quality = mesh_quality(quality)?;
        let part = self.history.current().part.clone();
        let at = feature_at(&part, feature, &self.names)?;
        let subd = subd_feature(&part, at)?;
        let base = Input::new(&part, at).state()?.clone();
        self.subd = Some(OpenSubd {
            feature: subd.header().name().clone(),
            draft: subd.cage().is_empty(),
            history: Arc::new(History::new(Cage::clone(subd.cage()))),
            previewed: None,
            input: base.clone(),
            faces: subd.faces(),
            chord: quality.chord(),
            shown: ShownSubd::default(),
        });
        let base = self.base.update(
            &base,
            &part.hidden(),
            part.appearance(),
            quality,
            &mut self.names,
            writer,
        );
        Ok(self.subd_body(true, Vec::new(), Vec::new(), vec![base], writer))
    }

    /// Applies a batch to the current state of the history and pushes the result as one step; none if the batch is empty.
    ///
    /// # Errors
    /// As [`SessionState::apply_batch`]; [`Refusal::WrongState`] with `SubdOpen` without an open cage.
    pub(super) fn edit_subd(
        &mut self,
        ops: &[SubdOp],
        quality: Option<pm_protocol::model::MeshQualityView>,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        let chord = quality.map(|q| mesh_quality(Some(q))).transpose()?.map(|q| q.chord());
        let open = self.open_cage()?;
        let (from, input) = (open.history.current().clone(), open.input.clone());
        let batch = if ops.is_empty() {
            Batch {
                cage: from,
                created: Vec::new(),
                selection: Vec::new(),
            }
        } else {
            self.apply_batch(&from, &input, ops)?
        };
        let open = self.open_cage()?;
        if let Some(chord) = chord {
            open.chord = chord;
        }
        if !ops.is_empty() {
            Arc::make_mut(&mut open.history).push(batch.cage);
        }
        open.previewed = None;
        Ok(self.subd_body(true, batch.created, batch.selection, Vec::new(), writer))
    }

    /// Shows a batch applied to the current state without a step of the history.
    ///
    /// # Errors
    /// As [`SessionState::edit_subd`].
    pub(super) fn preview_subd(&mut self, ops: &[SubdOp], writer: &mut EnvelopeWriter) -> Result<ReplyBody, Refusal> {
        let open = self.open_cage()?;
        let (from, input) = (open.history.current().clone(), open.input.clone());
        let batch = self.apply_batch(&from, &input, ops)?;
        self.open_cage()?.previewed = Some(batch.cage);
        Ok(self.subd_body(false, batch.created, batch.selection, Vec::new(), writer))
    }

    /// Drops the preview: the cage as its history has it is shown again.
    pub(super) fn end_subd_preview(&mut self, writer: &mut EnvelopeWriter) -> Result<ReplyBody, Refusal> {
        self.open_cage()?.previewed = None;
        Ok(self.subd_body(false, Vec::new(), Vec::new(), Vec::new(), writer))
    }

    /// Moves in the history of the cage: back, or forward.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `SubdCanUndo` or `SubdCanRedo` at the end of the history.
    pub(super) fn step_subd(
        &mut self,
        back: bool,
        quality: Option<pm_protocol::model::MeshQualityView>,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        let chord = quality.map(|q| mesh_quality(Some(q))).transpose()?.map(|q| q.chord());
        let open = self.open_cage()?;
        if let Some(chord) = chord {
            open.chord = chord;
        }
        open.previewed = None;
        let history = Arc::make_mut(&mut open.history);
        let moved = if back {
            history.undo().is_some()
        } else {
            history.redo().is_some()
        };
        if !moved {
            return Err(Refusal::WrongState(if back { "SubdCanUndo" } else { "SubdCanRedo" }));
        }
        Ok(self.subd_body(true, Vec::new(), Vec::new(), Vec::new(), writer))
    }

    /// The elements a query finds in the cage as shown.
    ///
    /// # Errors
    /// [`Refusal::Subd`] for an element the shown cage does not have or of a kind the query does not take.
    pub(super) fn select_subd(&mut self, query: &SubdSelectQuery) -> Result<ReplyBody, Refusal> {
        let open = self.open_cage()?;
        let cage = open.shown_cage();
        let expansion = cage.expansion().unwrap_or_else(|error| {
            Bug::raise(
                pm_errors::BugKind::Check,
                pm_trace::Module::Subd,
                Vec::new(),
                format!("the expansion of a shown cage failed: {error:?}"),
            )
        });
        let numbering = if cage.symmetries().is_empty() {
            Numbering::of_domain(cage)
        } else {
            Numbering::of_expansion(cage, &expansion)
        };
        let lookup = |element: &SubdElement| -> Option<Element> {
            let source = match element.kind {
                pm_protocol::subd::SubdKind::Vertex => Element::Vertex(cage.vertex_by_number(element.number)?),
                pm_protocol::subd::SubdKind::Edge => Element::Edge(cage.edge_by_number(element.number)?),
                pm_protocol::subd::SubdKind::Face => Element::Face(cage.face_by_number(element.number)?),
            };
            expansion.image(source, u32::from(element.image))
        };
        let query = select_query(&lookup, query).map_err(|mismatch| Refusal::Subd(mismatch.view()))?;
        let found: Elements = expansion.cage().select(&query);
        Ok(ReplyBody::SubdSelection {
            elements: wire_elements(numbering, &found),
        })
    }

    /// What Check finds in the cage as shown.
    pub(super) fn check_subd(&mut self) -> Result<ReplyBody, Refusal> {
        let open = self.open_cage()?;
        Ok(ReplyBody::SubdFindings {
            findings: findings_view(open.shown_cage(), open.faces),
        })
    }

    /// The cage as shown, or the mesh of the surface the UI holds, as the text of an OBJ file.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `SubdSurface` for the surface of a cage that has none to show.
    pub(super) fn export_subd(&mut self, what: SubdExport) -> Result<ReplyBody, Refusal> {
        let open = self.open_cage()?;
        let content = match what {
            SubdExport::Cage => {
                let cage = open.shown_cage();
                cage.expansion()
                    .unwrap_or_else(|error| {
                        Bug::raise(
                            pm_errors::BugKind::Check,
                            pm_trace::Module::Subd,
                            Vec::new(),
                            format!("the expansion of a shown cage failed: {error:?}"),
                        )
                    })
                    .cage()
                    .to_obj()
            }
            SubdExport::Surface => open
                .shown
                .meshes()
                .map(pm_subd::SurfaceMesh::to_obj)
                .ok_or(Refusal::WrongState("SubdSurface"))?,
        };
        Ok(ReplyBody::SubdMesh { content })
    }

    /// Closes the open cage: its feature takes the cage the history has (a preview is dropped) and the part regenerates
    /// as one step of its history. The main view changes at `quality`.
    pub(super) fn finish_subd(
        &mut self,
        quality: Option<pm_protocol::model::MeshQualityView>,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        let quality = mesh_quality(quality)?;
        let open = self.open_cage()?.clone();
        let mut part = with_open_cage(&self.history.current().part, &open);
        let failure = regenerate(&mut part);
        self.history.push(Step { part, failure });
        self.subd = None;
        let main = self.main_view(quality, writer);
        Ok(ReplyBody::SubdClosed {
            part: Some(self.part_view()),
            views: vec![main],
        })
    }

    /// Closes the open cage and drops its changes. A draft feature is removed with it, as a step of the history of the
    /// part; the reply then carries the part.
    pub(super) fn cancel_subd(
        &mut self,
        quality: Option<pm_protocol::model::MeshQualityView>,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        let quality: MeshQuality = mesh_quality(quality)?;
        let open = self.open_cage()?.clone();
        self.subd = None;
        if !open.draft {
            return Ok(ReplyBody::SubdClosed {
                part: None,
                views: Vec::new(),
            });
        }
        let feature = self.names.id(&open.feature);
        let step = self.edited(&FeatureEdit::Remove { feature }, RegenerationScope::Part)?;
        self.history.push(step);
        let main = self.main_view(quality, writer);
        Ok(ReplyBody::SubdClosed {
            part: Some(self.part_view()),
            views: vec![main],
        })
    }
}

/// The wire elements of a set the operation made, vertices first.
fn listed(numbering: Numbering<'_>, elements: &Elements) -> Vec<SubdElement> {
    crate::subd::wire_elements(numbering, elements)
}

/// True if the cage has the element a wire element names (by number).
fn exists(cage: &Cage, element: &SubdElement) -> bool {
    match element.kind {
        pm_protocol::subd::SubdKind::Vertex => cage.vertex_by_number(element.number).is_some(),
        pm_protocol::subd::SubdKind::Edge => cage.edge_by_number(element.number).is_some(),
        pm_protocol::subd::SubdKind::Face => cage.face_by_number(element.number).is_some(),
    }
}

/// The `Subd` feature at `at`.
///
/// # Errors
/// [`Refusal::BadRequest`] if the feature is of another kind.
fn subd_feature(part: &Part, at: usize) -> Result<&SubdFeature, Refusal> {
    match &part.features()[at] {
        Feature::Subd(f) => Ok(f),
        other => Err(Refusal::BadRequest(format!(
            "{} is no Subd feature",
            other.name().to_text()
        ))),
    }
}

/// A clone of `part` whose feature of the open cage has the cage as the history has it now, not regenerated.
///
/// # Preconditions
/// The feature of `open` is a `Subd` feature of `part`: the part does not change while a cage is open.
pub(super) fn with_open_cage(part: &Part, open: &OpenSubd) -> Part {
    let mut part = part.clone();
    let at = part
        .position(&open.feature)
        .expect("the feature of the open cage is in the part, which does not change while it is open");
    let Feature::Subd(old) = &part.features()[at] else {
        panic!("the feature of the open cage is a Subd feature");
    };
    let feature = Feature::Subd(old.with_cage(Arc::new(open.history.current().clone())));
    part.replace(at, feature);
    part
}
