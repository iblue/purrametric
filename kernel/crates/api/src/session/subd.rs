//! The open cage of the session: the requests that open it, edit it, preview its edits, select in it, step through its
//! history, check it, export it and close it, by the pattern of the open sketch.
//!
//! A SubD feature or optimization result owns the cage, edited on its own with a history of its own. The part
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
use pm_features::{Feature, Part, State, SubdDefinition, SubdMatch};
use pm_naming::Name;
use pm_numerics::larger_exact;
use pm_protocol::model::ModelView;
use pm_protocol::part::{FeatureEdit, ReplyBody};
use pm_protocol::subd::{
    SubdElement, SubdErrorView, SubdExport, SubdKind, SubdMatchContinuity, SubdMatchView, SubdOp, SubdSelectQuery,
    SubdSoftSelection,
};
use pm_protocol::{EnvelopeWriter, NameId};
use pm_subd::{Applied, Cage, Element, Elements, Expansion, MatchContinuity, SubdFaces};

use super::{RegenerationScope, SessionState, Step};
use crate::errors::Refusal;
use crate::features::{Input, feature_at};
use crate::sketch::frame_view;
use crate::subd::{ModelRefs, cage_operation, element_set, geometry_of, select_query, soft_selection, wire_elements};
use crate::subd_errors::{Numbering, RequestMismatch, cage_error_view};
use crate::subd_view::{ShownSubd, ViewParts, findings_view, subd_view};
use crate::views::mesh_quality;

/// The cage open for editing.
///
/// Invariant: `feature` names the owner of the cage in the current part, which stays fixed while the cage is open
/// (requests that change the part are refused); `previewed` is the current state of the history with a batch applied, if
/// a preview is shown; `shown` is what the UI holds of the cage and its surface.
#[derive(Clone)]
pub(super) struct OpenSubd {
    feature: Name,
    /// True for the second cage of a variable-thickness result.
    thickness: bool,
    /// Whether the feature had no cage when it was opened: the mode was started for it, and cancelling removes it.
    draft: bool,
    history: Arc<History<Draft>>,
    previewed: Option<Draft>,
    /// The state before the feature: what is drawn around the cage and what the tools take geometry from.
    input: State,
    faces: SubdFaces,
    /// The chord the density of the meshes is chosen for, in mm.
    chord: f64,
    shown: ShownSubd,
}

/// What each state of the history of the open cage holds: the cage and the matches the feature keeps with it. An undo
/// takes back a match recorded by the edit it undoes, as it takes back its cage.
///
/// Invariant: none beyond those of its parts; the chains of the matches name vertices of the cage as they were numbered
/// when the match was recorded, and a later edit may remove them (the feature then fails with `MatchChainGone`).
///
/// # Cost
/// A cage (O(1) to clone) and a shared list of matches.
#[derive(Clone)]
pub(super) struct Draft {
    cage: Cage,
    matches: Arc<Vec<SubdMatch>>,
}

impl OpenSubd {
    /// The state the UI sees: the previewed one, or the current state of the history.
    fn shown(&self) -> &Draft {
        self.previewed.as_ref().unwrap_or_else(|| self.history.current())
    }

    /// The cage the UI sees.
    fn shown_cage(&self) -> &Cage {
        &self.shown().cage
    }
}

/// What a request made: the elements it created and left selected, and the largest deviation it measured.
#[derive(Default)]
struct Made {
    created: Vec<SubdElement>,
    selection: Vec<SubdElement>,
    deviation: Option<f64>,
}

/// What a batch of operations made of the open state: the state, what the operations created and left selected, and the
/// largest deviation one of them measured.
struct Batch {
    draft: Draft,
    created: Vec<SubdElement>,
    selection: Vec<SubdElement>,
    deviation: Option<f64>,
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

    /// The operations applied in order to the state `from`: the state after them, the elements they created that still
    /// exist, the elements the last of them leaves selected, the largest deviation one of them measured, and the matches
    /// the associative Matches among them add to the list the state holds.
    ///
    /// # Errors
    /// [`Refusal::Subd`] for an element the cage does not have, a number that is no number, the failure of an operation
    /// with the elements it names; [`Refusal::Model`] for geometry of the model that cannot be had; the state the open
    /// history holds is not changed.
    fn apply_batch(&self, from: &Draft, input: &State, ops: &[SubdOp]) -> Result<Batch, Refusal> {
        let model = ModelRefs::new(input, &self.names);
        let mut cage = from.cage.clone();
        let mut matches: Vec<SubdMatch> = from.matches.as_ref().clone();
        let mut created: Vec<SubdElement> = Vec::new();
        let mut selection: Vec<SubdElement> = Vec::new();
        // What the operation before left selected, as handles of `cage`: what a Transform may name instead of elements.
        let mut left: Option<Elements> = None;
        let mut deviation: Option<f64> = None;
        for op in ops {
            let request = cage_operation(&cage, model, op, left.as_ref())?;
            let context = geometry_of(model, op)?;
            let applied: Applied = cage
                .apply_images(&request.op, &request.images, context.as_ref())
                .map_err(|error| {
                    let names = error.position().map(|at| model.chosen_at(op, at));
                    Refusal::Subd(SubdErrorView {
                        names: names.unwrap_or_default(),
                        ..cage_error_view(&error, Numbering::of_domain(&cage))
                    })
                })?;
            let numbering = Numbering::of_domain(&applied.cage);
            created.extend(listed(numbering, &applied.created));
            selection = listed(numbering, &applied.selection);
            left = Some(applied.selection.clone());
            deviation = match (deviation, applied.deviation) {
                (Some(a), Some(b)) => Some(larger_exact(
                    a,
                    b,
                    "distances measured by two matches, the largest is reported",
                )),
                (a, b) => a.or(b),
            };
            matches.extend(request.kept);
            cage = applied.cage;
        }
        // What a later operation removed again is not created.
        created.retain(|element| exists(&cage, element));
        Ok(Batch {
            draft: Draft {
                cage,
                matches: Arc::new(matches),
            },
            created,
            selection,
            deviation,
        })
    }

    /// The matches of a state as the UI lists them.
    fn match_views(&mut self, matches: &[SubdMatch]) -> Vec<SubdMatchView> {
        matches
            .iter()
            .map(|stored| SubdMatchView {
                chain: stored.chain.clone(),
                target: self
                    .names
                    .ids(&stored.target.iter().map(|r| r.name().clone()).collect::<Vec<_>>()),
                continuity: match stored.continuity {
                    MatchContinuity::G0 => SubdMatchContinuity::G0,
                    MatchContinuity::G1 => SubdMatchContinuity::G1,
                },
            })
            .collect()
    }

    /// The view of the open cage and the elements the last request created and selected, as the reply of a request that
    /// changes what the UI shows.
    ///
    /// # Parameters
    /// - `commit`: whether the change is kept, so that the density of the meshes is chosen anew.
    /// - `made`: what the operations of the request made, left selected and measured.
    /// - `views`: the changes of the model views to send along.
    fn subd_body(&mut self, commit: bool, made: Made, views: Vec<ModelView>, writer: &mut EnvelopeWriter) -> ReplyBody {
        let Made {
            created,
            selection,
            deviation,
        } = made;
        let feature = {
            let open = self.subd.as_ref().expect("a cage is open");
            self.names.id(&open.feature)
        };
        let matches = {
            let shown = self.subd.as_ref().expect("a cage is open").shown().matches.clone();
            self.match_views(&shown)
        };
        let open = self.subd.as_mut().expect("a cage is open");
        let parts = ViewParts {
            feature,
            matches,
            cage: open
                .previewed
                .as_ref()
                .map_or_else(|| &open.history.current().cage, |draft| &draft.cage),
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
            deviation,
            views,
        }
    }

    /// Opens a SubD cage, refusing while a sketch or a cage is open. The base view shows what the cage
    /// is drawn among, at `quality`.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `SketchClosed` or `SubdClosed` if a sketch or a cage is open, and with
    /// `InputComputed` if a feature before it fails. [`Refusal::BadRequest`] if the feature lacks the requested cage.
    pub(super) fn open_subd(
        &mut self,
        feature: NameId,
        thickness: bool,
        quality: Option<pm_protocol::model::MeshQualityView>,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        self.modes_closed()?;
        let quality = mesh_quality(quality)?;
        let part = self.step().part;
        let at = feature_at(&part, feature, &self.names)?;
        let owner = &part.features()[at];
        let base = Input::new(&part, at).state()?.clone();
        let optimized;
        let (cage, matches, faces, draft) = match owner {
            Feature::Subd(f) if !thickness => (f.cage(), f.matches(), f.faces(), f.cage().is_empty()),
            _ => {
                let missing = || Refusal::BadRequest(format!("{} has no such SubD cage", owner.name().to_text()));
                optimized = crate::optimization::cages(&part, at).ok_or_else(missing)?;
                let definition = if thickness {
                    optimized.thickness.as_ref().ok_or_else(missing)?
                } else {
                    &optimized.profile
                };
                (
                    &definition.cage,
                    definition.matches.as_slice(),
                    SubdFaces::Merged,
                    false,
                )
            }
        };
        self.subd = Some(OpenSubd {
            feature: owner.name().clone(),
            thickness,
            draft,
            history: Arc::new(History::new(Draft {
                cage: Cage::clone(cage),
                matches: Arc::new(matches.to_vec()),
            })),
            previewed: None,
            input: base.clone(),
            faces,
            chord: quality.chord(),
            shown: ShownSubd::default(),
        });
        let base = self.base.update_using(
            &base,
            &part.hidden(),
            part.appearance(),
            quality,
            Some(&self.main),
            (&mut self.names, writer),
        );
        Ok(self.subd_body(true, Made::default(), vec![base], writer))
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
                draft: from,
                created: Vec::new(),
                selection: Vec::new(),
                deviation: None,
            }
        } else {
            self.apply_batch(&from, &input, ops)?
        };
        let open = self.open_cage()?;
        if let Some(chord) = chord {
            open.chord = chord;
        }
        if !ops.is_empty() {
            Arc::make_mut(&mut open.history).push(batch.draft);
        }
        open.previewed = None;
        let made = Made {
            created: batch.created,
            selection: batch.selection,
            deviation: batch.deviation,
        };
        Ok(self.subd_body(true, made, Vec::new(), writer))
    }

    /// Applies a batch to the state before the current step of the history and puts the result in the place of that step; an
    /// empty batch takes the step back.
    ///
    /// # Errors
    /// As [`SessionState::edit_subd`]; [`Refusal::WrongState`] with `SubdCanUndo` where the history has no step.
    pub(super) fn replace_subd_edit(
        &mut self,
        ops: &[SubdOp],
        quality: Option<pm_protocol::model::MeshQualityView>,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        let open = self.open_cage()?;
        if Arc::make_mut(&mut open.history).undo().is_none() {
            return Err(Refusal::WrongState("SubdCanUndo"));
        }
        self.edit_subd(ops, quality, writer)
    }

    /// Shows a batch applied to the current state without a step of the history.
    ///
    /// # Errors
    /// As [`SessionState::edit_subd`].
    pub(super) fn preview_subd(&mut self, ops: &[SubdOp], writer: &mut EnvelopeWriter) -> Result<ReplyBody, Refusal> {
        let open = self.open_cage()?;
        let (from, input) = (open.history.current().clone(), open.input.clone());
        let batch = self.apply_batch(&from, &input, ops)?;
        self.open_cage()?.previewed = Some(batch.draft);
        let made = Made {
            created: batch.created,
            selection: batch.selection,
            deviation: batch.deviation,
        };
        Ok(self.subd_body(false, made, Vec::new(), writer))
    }

    /// Drops the preview: the cage as its history has it is shown again.
    pub(super) fn end_subd_preview(&mut self, writer: &mut EnvelopeWriter) -> Result<ReplyBody, Refusal> {
        self.open_cage()?.previewed = None;
        Ok(self.subd_body(false, Made::default(), Vec::new(), writer))
    }

    /// Removes an associative match of the open cage as one step of its history: the cage stays as it is and the
    /// feature no longer applies the match when it regenerates.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a position beyond the matches the current state holds.
    pub(super) fn remove_subd_match(
        &mut self,
        index: u32,
        quality: Option<pm_protocol::model::MeshQualityView>,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        let chord = quality.map(|q| mesh_quality(Some(q))).transpose()?.map(|q| q.chord());
        let open = self.open_cage()?;
        let mut draft = open.history.current().clone();
        let at = index as usize;
        if at >= draft.matches.len() {
            return Err(Refusal::BadRequest(format!(
                "the open cage has {} matches, none at {index}",
                draft.matches.len()
            )));
        }
        let mut matches = draft.matches.as_ref().clone();
        matches.remove(at);
        draft.matches = Arc::new(matches);
        if let Some(chord) = chord {
            open.chord = chord;
        }
        Arc::make_mut(&mut open.history).push(draft);
        open.previewed = None;
        Ok(self.subd_body(true, Made::default(), Vec::new(), writer))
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
        Ok(self.subd_body(true, Made::default(), Vec::new(), writer))
    }

    /// The elements a query finds in the cage as shown.
    ///
    /// # Errors
    /// [`Refusal::Subd`] for an element the shown cage does not have or of a kind the query does not take.
    pub(super) fn select_subd(&mut self, query: &SubdSelectQuery) -> Result<ReplyBody, Refusal> {
        let open = self.open_cage()?;
        let cage = open.shown_cage();
        let expansion = shown_expansion(cage);
        let numbering = shown_numbering(cage, &expansion);
        let lookup = |element: &SubdElement| expanded_element(cage, &expansion, element);
        let query = select_query(&lookup, query).map_err(|mismatch| Refusal::Subd(mismatch.view()))?;
        let found: Elements = expansion.cage().select(&query);
        Ok(ReplyBody::SubdSelection {
            elements: wire_elements(numbering, &found),
        })
    }

    /// The frame of the surface at a selection of the cage as shown: see [`Cage::selection_frame`].
    ///
    /// # Errors
    /// [`Refusal::Subd`] for an element the shown cage does not have, for a selection without a vertex, and for a cage
    /// without a surface.
    pub(super) fn subd_frame(&mut self, elements: &[SubdElement]) -> Result<ReplyBody, Refusal> {
        let open = self.open_cage()?;
        let cage = open.shown_cage();
        let expansion = shown_expansion(cage);
        let lookup = |element: &SubdElement| expanded_element(cage, &expansion, element);
        let selection = element_set(&lookup, elements).map_err(|mismatch| Refusal::Subd(mismatch.view()))?;
        let frame = expansion
            .cage()
            .selection_frame(&selection)
            .map_err(|error| Refusal::Subd(cage_error_view(&error, shown_numbering(cage, &expansion))))?;
        Ok(ReplyBody::SubdFrame {
            frame: frame_view(&frame),
        })
    }

    /// The share of its motion each vertex takes in a Transform of a selection with a soft selection: see
    /// [`Cage::transform_weights`].
    ///
    /// # Errors
    /// [`Refusal::Subd`] for an element or an image the shown cage does not have, for a selection without a vertex and
    /// for a reach that is none.
    pub(super) fn subd_influence(
        &mut self,
        elements: &[SubdElement],
        soft: &SubdSoftSelection,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        let open = self.open_cage()?;
        let cage = open.shown_cage();
        let refused = |mismatch: RequestMismatch| Refusal::Subd(mismatch.view());
        let soft = soft_selection(soft).map_err(refused)?;
        let selection = element_set(&|element| domain_element(cage, element), elements).map_err(refused)?;
        // The images in the order of the set: by kind, each kind in the order of the list.
        let images: Vec<u32> = [SubdKind::Vertex, SubdKind::Edge, SubdKind::Face]
            .into_iter()
            .flat_map(|kind| elements.iter().filter(move |element| element.kind == kind))
            .map(|element| u32::from(element.image))
            .collect();
        let weights = cage
            .transform_weights(&selection, &images, Some(&soft))
            .map_err(|error| Refusal::Subd(cage_error_view(&error, Numbering::of_domain(cage))))?;
        let mut shares: Vec<(u32, f32)> = weights
            .into_iter()
            .map(|(vertex, weight)| (cage.vertex(vertex).number(), weight as f32))
            .collect();
        shares.sort_by_key(|&(number, _)| number);
        let (numbers, weights): (Vec<u32>, Vec<f32>) = shares.into_iter().unzip();
        Ok(ReplyBody::SubdInfluence {
            numbers: writer.push_u32(&numbers),
            weights: writer.push_f32(&weights),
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
            SubdExport::Cage => shown_expansion(open.shown_cage()).cage().to_obj(),
            SubdExport::Surface => open
                .shown
                .meshes()
                .map(pm_subd::SurfaceMesh::to_obj)
                .ok_or(Refusal::WrongState("SubdSurface"))?,
        };
        Ok(ReplyBody::SubdMesh { content })
    }

    /// Closes the open cage: its feature takes the cage the history has (a preview is dropped) and the part regenerates
    /// as one step of its history. The main view changes at `quality`. A cage that is as it was opened leaves the part
    /// and its history as they are, unless its feature is a draft, which finishing keeps.
    pub(super) fn finish_subd(
        &mut self,
        quality: Option<pm_protocol::model::MeshQualityView>,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        let quality = mesh_quality(quality)?;
        let open = self.open_cage()?.clone();
        if open.history.is_as_opened() && !open.draft {
            self.subd = None;
            return Ok(SUBD_CLOSED_UNCHANGED);
        }
        let mut part = with_open_cage(&self.step().part, &open);
        let failure = part.update().err();
        self.push_step(Step { part, failure });
        self.subd = None;
        let main = self.main_view(quality, writer);
        Ok(ReplyBody::SubdClosed {
            part: Some(self.part_view()),
            views: vec![main],
            around: self.around(quality, writer),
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
            return Ok(SUBD_CLOSED_UNCHANGED);
        }
        let feature = self.names.id(&open.feature);
        let step = self.edited(&FeatureEdit::Remove { feature }, RegenerationScope::Part)?;
        self.push_step(step);
        let main = self.main_view(quality, writer);
        Ok(ReplyBody::SubdClosed {
            part: Some(self.part_view()),
            views: vec![main],
            around: self.around(quality, writer),
        })
    }
}

/// The reply to closing the open cage where the part stays as it is.
const SUBD_CLOSED_UNCHANGED: ReplyBody = ReplyBody::SubdClosed {
    part: None,
    views: Vec::new(),
    around: None,
};

/// The expansion of the cage as shown.
///
/// # Preconditions
/// The cage is one the session holds, which expands (a bug otherwise).
fn shown_expansion(cage: &Cage) -> Expansion {
    cage.expansion().unwrap_or_else(|error| {
        Bug::raise(
            pm_errors::BugKind::Check,
            pm_trace::Module::Subd,
            Vec::new(),
            format!("the expansion of a shown cage failed: {error:?}"),
        )
    })
}

/// How the elements of the expansion of the shown cage are numbered on the wire.
fn shown_numbering<'a>(cage: &'a Cage, expansion: &'a Expansion) -> Numbering<'a> {
    if cage.symmetries().is_empty() {
        Numbering::of_domain(cage)
    } else {
        Numbering::of_expansion(cage, expansion)
    }
}

/// The element of the cage a wire element names by its number, whatever its image: the source of the image.
fn domain_element(cage: &Cage, element: &SubdElement) -> Option<Element> {
    Some(match element.kind {
        SubdKind::Vertex => Element::Vertex(cage.vertex_by_number(element.number)?),
        SubdKind::Edge => Element::Edge(cage.edge_by_number(element.number)?),
        SubdKind::Face => Element::Face(cage.face_by_number(element.number)?),
    })
}

/// The element of the expanded cage a wire element names: the image of its source.
fn expanded_element(cage: &Cage, expansion: &Expansion, element: &SubdElement) -> Option<Element> {
    expansion.image(domain_element(cage, element)?, u32::from(element.image))
}

/// The wire elements of a set the operation made, vertices first.
fn listed(numbering: Numbering<'_>, elements: &Elements) -> Vec<SubdElement> {
    crate::subd::wire_elements(numbering, elements)
}

/// True if the cage has the element a wire element names (by number).
fn exists(cage: &Cage, element: &SubdElement) -> bool {
    domain_element(cage, element).is_some()
}

/// A clone of `part` whose feature of the open cage has the cage and the matches as the history has them now, not
/// regenerated.
///
/// # Preconditions
/// The part does not change while a cage is open. Its owner still holds the requested cage.
pub(super) fn with_open_cage(part: &Part, open: &OpenSubd) -> Part {
    let mut part = part.clone();
    let at = part
        .position(&open.feature)
        .expect("the feature of the open cage is in the part, which does not change while it is open");
    let draft = open.history.current();
    let definition = SubdDefinition {
        cage: Arc::new(draft.cage.clone()),
        matches: draft.matches.as_ref().clone(),
    };
    let feature = match &part.features()[at] {
        Feature::Subd(old) => Feature::Subd(old.with_cage(definition.cage).with_matches(definition.matches)),
        Feature::OptimizeTopology(old) => {
            if open.history.is_as_opened() {
                return part;
            }
            let mut cages = crate::optimization::cages(&part, at)
                .expect("the opened optimization still has its cages")
                .into_owned();
            if open.thickness {
                cages.thickness = Some(definition);
            } else {
                cages.profile = definition;
            }
            let mut study = old.clone();
            study.set_edited_cages(cages);
            Feature::OptimizeTopology(study)
        }
        _ => unreachable!("only a SubD feature or optimization owns an open cage"),
    };
    part.replace(at, feature);
    part
}
