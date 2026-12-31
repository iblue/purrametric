//! The session: one document (a part, or an assembly whose parts can be edited in context), its history for undo and
//! redo, the open sketch with its own history, the names and views sent so far, and the handling of one request from
//! its JSON to the envelope of its reply.

use std::collections::BTreeMap;
use std::ops::RangeInclusive;
use std::sync::Arc;

use pm_analysis::MeshQuality;
use pm_arena::HISTORY_DEPTH;
use pm_assembly::{AssemblyDocument, OccurrencePath, Surroundings};
use pm_errors::Bug;
use pm_expression::VariableValues;
use pm_features::{
    BugSink, FeatureFailure, KERNEL_VERSION, LaidFaces, Located, Part, SketchPlace, State, SurfacePlacement,
    copy_losses,
};
use pm_naming::Name;
use pm_protocol::error::RequestError;
use pm_protocol::model::{ModelView, ViewKind};
use pm_protocol::part::{
    CapturedName, CapturedObject, FeatureEdit, PartView, Reply, ReplyBody, ReplyResult, Request, RequestBody,
};
use pm_protocol::sketch::{SketchOp, SurroundingObjectView};
use pm_protocol::{EnvelopeWriter, NameId, PROTOCOL_VERSION};
use pm_sketch::{Followed, Sketch, SketchHistory, SnapCurve};
use pm_trace::{Stop, StopToken, Stopped, TraceObject};
use serde::Deserialize;

use crate::debug::{inspection, inspection_fields};
use crate::errors::{Refusal, error_view, request_error};
use crate::evaluate::{
    comb_views, continuity_view, curvature_at_view, curvature_map_view, direction_view, measure_view, normal_map_view,
    open_tangent_chain_view, smooth_neighbours_view, tangent_chain_view,
};
use crate::export::{step_file, stl_file};
use crate::features::{
    Input, apply_edit, base_plane_views, connector_views, curve_preview_view, feature_at, fillet_preview_view,
    freeform_edge_views, freeform_preview_view, lightest_freeform_view, manipulator_view, marker_views, names_in_edit,
    parameter_views, part_view, plane_ways, seed_parameter_views, shown_in_edit, sketch_feature, trim_piece_views,
};
use crate::file::{FileFormat, open_part, write_part};
use crate::interference::{body_interference_view, body_region_view};
use crate::measure::mass_properties_view;
use crate::names::NameTable;
use crate::sketch::{
    BesidePlane, SketchScope, SketchViewParts, SurfaceViewParts, copy_loss_view, curve_image_views,
    dimension_candidates, known, measure_beside, pointer, sketch_edits, sketch_view, snap_point_views,
    unwrap_stage_view,
};
use crate::translation::{TranslationReport, translated_part, translation_view};
use crate::views::{ViewCache, mesh_quality};
use crate::xray::xray_view;
use pm_font::FontSet;
use pm_operations::InterferenceCache;

mod assembly;
mod optimization;
mod previews;
mod subd;
use assembly::{AssemblyState, occurrence_path};
use previews::{Preview, Previews};
use subd::OpenSubd;

/// Whether an edit regenerates the whole rollback range or stops immediately after the feature being edited.
#[derive(Clone, Copy)]
enum RegenerationScope {
    Part,
    EditedFeature,
}

/// The number of the reply to a request whose number cannot be read: the UI numbers its requests from 1, so 0
/// answers none of them, and the UI treats the reply as a broken exchange.
pub const UNKNOWN_REQUEST_ID: u32 = 0;

/// What the transport gives the session: where reproduction files go and the version of the build.
///
/// A session records no trace of its features: the protocol has no request that delivers recordings, so nothing
/// would read them, and without a trace the kernel reads no clock, which WebAssembly without a host does not have.
#[derive(Clone)]
pub struct SessionConfig {
    /// Writes the reproduction file of a bug in a feature.
    pub sink: Arc<dyn BugSink>,
    /// The version of the build, for the handshake and bug reports.
    pub build: String,
}

impl SessionConfig {
    /// The configuration of a transport: its sink of reproduction files and the build of this kernel
    /// ([`KERNEL_VERSION`]).
    pub fn new(sink: Arc<dyn BugSink>) -> SessionConfig {
        SessionConfig {
            sink,
            build: KERNEL_VERSION.to_string(),
        }
    }
}

/// A part and the failure of its last regeneration, which the part does not keep.
#[derive(Clone)]
struct Step {
    part: Part,
    failure: Option<FeatureFailure>,
}

/// The history of a document: clones of it, which share what is unchanged.
///
/// Invariant: `steps` is not empty, `current` < its length, and it holds at most [`HISTORY_DEPTH`] + 1 steps.
/// Established by [`History::new`] and kept by every method.
#[derive(Clone)]
struct History<S> {
    steps: Arc<Vec<S>>,
    current: usize,
}

impl<S: Clone> History<S> {
    /// A history with one step.
    fn new(step: S) -> History<S> {
        History {
            steps: Arc::new(vec![step]),
            current: 0,
        }
    }

    /// The current step.
    fn current(&self) -> &S {
        &self.steps[self.current]
    }

    /// The step after the current one, if there is one.
    fn next(&self) -> Option<&S> {
        self.steps.get(self.current + 1)
    }

    /// Drops the steps after the current one, appends `step` and makes it current; the oldest step goes when there
    /// are more than [`HISTORY_DEPTH`] before it.
    fn push(&mut self, step: S) {
        let steps = Arc::make_mut(&mut self.steps);
        steps.truncate(self.current + 1);
        steps.push(step);
        if steps.len() > HISTORY_DEPTH + 1 {
            steps.remove(0);
        }
        self.current = steps.len() - 1;
    }

    /// True if there is a step to go back to.
    fn can_undo(&self) -> bool {
        self.current > 0
    }

    /// True if there is a step to go forward to.
    fn can_redo(&self) -> bool {
        self.current + 1 < self.steps.len()
    }

    /// Makes the step before the current one current; false, and nothing changes, if there is none.
    fn undo(&mut self) -> bool {
        let can = self.can_undo();
        if can {
            self.current -= 1;
        }
        can
    }

    /// Makes the step after the current one current; false, and nothing changes, if there is none.
    fn redo(&mut self) -> bool {
        let can = self.can_redo();
        if can {
            self.current += 1;
        }
        can
    }
}

/// The reply to closing the open sketch where the part stays as it is.
const SKETCH_CLOSED_UNCHANGED: ReplyBody = ReplyBody::SketchClosed {
    part: None,
    views: Vec::new(),
    around: None,
};

/// The sketch open for editing.
///
/// Invariant: `feature` names a sketch feature of the current part, which does not change while the sketch is open
/// (requests that change the part are refused); `dragged` is the result of the drag in progress, if one is;
/// `previewed` is the current state of the history with the batch of a preview applied, if one is shown, and then no
/// drag is in progress.
#[derive(Clone)]
struct OpenSketch {
    feature: Name,
    history: Arc<SketchHistory>,
    dragged: Option<Sketch>,
    previewed: Option<Sketch>,
    /// The state before the sketch: what its derivations take geometry from.
    input: State,
    /// The Faces of a Surface Sketch laid flat on `input`; none for a sketch in a plane or in space.
    faces: Option<OpenFaces>,
    /// The edges and the curves of the shown sketches of `input` as the sketch takes them, which the pointer snaps
    /// to, once they were asked for, with the hidden features they leave out. Neither the input nor the frame changes
    /// while a sketch is open, and projecting every curve is the costly part of the question that is asked again at
    /// every click; hiding or showing a sketch meanwhile makes them anew.
    snap_curves: Option<(Vec<Name>, Arc<Vec<SnapCurve>>)>,
    /// The assembly around the part while it is edited in context, which does not change while a sketch is open.
    around: Option<Surroundings>,
    /// The edges of the components around as the sketch takes them, as `snap_curves`, of those asked for so far.
    snap_curves_around: BTreeMap<OccurrencePath, Arc<Vec<SnapCurve>>>,
    /// How far what the derivations of the sketch take lies beside its plane, measured once per derivation: neither the
    /// input nor the frame nor the components around change while a sketch is open.
    beside: BesidePlane,
    /// The turns of the flat of a Surface Sketch that the last view of the sketch showed, on which the points to snap to
    /// are offered, so that they lie on the turns the pointer sees; turn 0 alone for a sketch in a plane or in space.
    turns_shown: RangeInclusive<i32>,
}

/// The Faces of an open Surface Sketch: their placement, which places the sketch, and the Faces laid into the flat for
/// drawing it. Both are made once when the sketch opens: neither the input nor the Faces change while it is open.
#[derive(Clone)]
struct OpenFaces {
    placement: Arc<SurfacePlacement>,
    laid: Arc<LaidFaces>,
    /// The quality `laid` was laid at.
    quality: MeshQuality,
}

impl OpenSketch {
    /// What the UI sees of the sketch: the previewed state during a preview, the dragged state during a drag, the
    /// current state of the history otherwise.
    fn shown(&self) -> &Sketch {
        self.previewed.as_ref().unwrap_or_else(|| self.as_dragged())
    }

    /// The dragged state during a drag, the current state of the history otherwise.
    fn as_dragged(&self) -> &Sketch {
        self.dragged.as_ref().unwrap_or_else(|| self.settled())
    }

    /// The current state of the history.
    fn settled(&self) -> &Sketch {
        self.history.current()
    }

    /// The components around the part.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `InContextOpen` outside an edit in context.
    fn surroundings(&self) -> Result<&Surroundings, Refusal> {
        self.around.as_ref().ok_or(Refusal::WrongState("InContextOpen"))
    }

    /// The curves outside the sketch that the pointer snaps to, as the sketch takes them: those of the part, whose
    /// features `hidden` are hidden, and the edges of the components `around`.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `InContextOpen` for a component outside an edit in context; [`Refusal::Assembly`]
    /// for a path to no part around ([`Surroundings::neighbour`]).
    ///
    /// # Cost
    /// The projection of every curve asked for the first time, else a copy of the list.
    fn curves_outside(&mut self, hidden: &[&Name], around: &[OccurrencePath]) -> Result<Vec<SnapCurve>, Refusal> {
        // The curves of the model lie in the flat of a Surface Sketch only as its boundary, which is geometry of the
        // sketch.
        if self.faces.is_some() {
            return Ok(Vec::new());
        }
        let sketch = self.history.current();
        let (frame, space) = (*sketch.frame(), sketch.space());
        let is_made = |made_with: &[Name]| made_with.iter().eq(hidden.iter().copied());
        let own = match &self.snap_curves {
            Some((made_with, curves)) if is_made(made_with) => curves.clone(),
            _ => {
                let curves = Arc::new(self.input.snap_curves(&frame, space, hidden));
                self.snap_curves = Some((hidden.iter().copied().cloned().collect(), curves.clone()));
                curves
            }
        };
        let mut curves = (*own).clone();
        for path in around {
            if !self.snap_curves_around.contains_key(path) {
                let neighbour = self.surroundings()?.neighbour(path).map_err(Refusal::Assembly)?;
                let edges = Arc::new(neighbour.snap_curves(&frame, space));
                self.snap_curves_around.insert(path.clone(), edges);
            }
            curves.extend(self.snap_curves_around[path].iter().cloned());
        }
        Ok(curves)
    }
}

/// The document of a session.
#[derive(Clone)]
enum Document {
    /// A part and its history.
    Part(History<Step>),
    /// An assembly, its history and what is shown of it.
    Assembly(Box<AssemblyState>),
}

/// Everything a request can change. Cloned for every request, which then works on the clone: a request that is
/// refused or stopped by a bug leaves the session as it was.
///
/// # Cost
/// A clone is O(1) for a part: the history, the sketch's history, the name table, the views and the fonts share their
/// contents; for an assembly O(definitions) for the meshes sent per definition.
#[derive(Clone)]
struct SessionState {
    document: Document,
    sketch: Option<OpenSketch>,
    /// The cage open for editing; never while a sketch is open.
    subd: Option<OpenSubd>,
    names: NameTable,
    main: ViewCache,
    preview: ViewCache,
    base: ViewCache,
    /// The state the preview view shows, as sent with it: the inspections of the Evaluate tab act on it while a page
    /// is open. None before the first preview and after its end.
    previewed: Option<State>,
    /// What the last previews computed, for the edit that confirms one of them; also after the end of the preview, which
    /// comes before the edit.
    previews: Previews,
    /// Partial work of one interactive optimization, dropped when the input or edit changes.
    optimizing: Option<Arc<optimization::Pending>>,
    /// The fonts the UI gave the session: the outline of a text is set from them when a request adds or changes it and
    /// when a part file is read.
    fonts: Arc<FontSet>,
    /// The results of the last check of interference, which the next one reuses for the pairs of unchanged worlds.
    interference: Arc<InterferenceCache>,
}

/// The session of one UI: it holds the part, the UI shows what the session reports.
///
/// Invariants: no sketch of the session has a constraint the protocol cannot express (opening a file with one is
/// refused); the views sent are those of [`ViewCache`] per kind. Established by [`Session::new`] and kept by
/// [`Session::handle`].
pub struct Session {
    config: SessionConfig,
    state: SessionState,
}

/// The part of a request that is read when the rest does not decode.
#[derive(Deserialize)]
struct RequestNumber {
    id: u32,
}

impl Session {
    /// A session with an empty part.
    pub fn new(config: SessionConfig) -> Session {
        let part = new_part(&config);
        Session {
            state: SessionState {
                document: Document::Part(History::new(Step { part, failure: None })),
                sketch: None,
                subd: None,
                names: NameTable::new(),
                main: ViewCache::new(ViewKind::Main),
                preview: ViewCache::new(ViewKind::Preview),
                base: ViewCache::new(ViewKind::Base),
                previewed: None,
                previews: Previews::default(),
                optimizing: None,
                fonts: Arc::default(),
                interference: Arc::default(),
            },
            config,
        }
    }

    /// Handles one request: the JSON of a [`Request`] in, the envelope of its [`Reply`] out, unless `stop` is set
    /// while it works. A transport that cannot stop a request in place passes a token it never sets.
    ///
    /// The request works on a clone of the session's state, which replaces the state only if the request is carried
    /// out. A refused request, a bug of the kernel (caught at this boundary, as at every feature) and a request
    /// stopped by `stop` leave the session as it was; the reply then carries the [`RequestError`]. A stop takes
    /// effect at the next check of the kernel ([`Stop`]); a request that passes none before it ends is carried out.
    ///
    /// # Cost
    /// The work of the request; the clone is O(1).
    pub fn handle(&mut self, request: &[u8], stop: &StopToken) -> Vec<u8> {
        let request: Request = match serde_json::from_slice(request) {
            Ok(request) => request,
            Err(error) => {
                let id = serde_json::from_slice::<RequestNumber>(request).map_or(UNKNOWN_REQUEST_ID, |r| r.id);
                let error = RequestError::BadRequest {
                    detail: format!("the request does not decode: {error}"),
                };
                return failure(id, Vec::new(), error);
            }
        };
        let mut work = self.state.clone();
        let mut writer = EnvelopeWriter::new();
        let config = &self.config;
        let outcome = Stop::run(stop, || {
            Bug::guard(|| work.dispatch(&request.body, config, &mut writer))
        });
        let result = match outcome {
            Err(Stopped) => {
                writer = EnvelopeWriter::new();
                ReplyResult::Failed {
                    error: RequestError::Stopped,
                }
            }
            Ok(Ok(Ok(body))) => {
                self.state = work;
                ReplyResult::Ok { body }
            }
            Ok(Ok(Err(refusal))) => {
                writer = EnvelopeWriter::new();
                ReplyResult::Failed {
                    error: request_error(&refusal, &mut self.state.names),
                }
            }
            Ok(Err(payload)) => {
                writer = EnvelopeWriter::new();
                ReplyResult::Failed {
                    error: RequestError::Internal {
                        error: error_view(&payload, &mut self.state.names),
                    },
                }
            }
        };
        let reply = Reply {
            id: request.id,
            names: self.state.names.take_fresh(),
            result,
        };
        writer.finish(&reply)
    }

    /// True if the request opens a session: the handshake. A transport that keeps sessions by an ID starts a new one
    /// for it when the ID is unknown.
    ///
    /// # Cost
    /// Decoding the request.
    pub fn opens_session(request: &[u8]) -> bool {
        matches!(
            serde_json::from_slice::<Request>(request),
            Ok(Request {
                body: RequestBody::Hello { .. },
                ..
            })
        )
    }

    /// The reply of a transport to a request for a session it does not know: [`RequestError::SessionLost`].
    pub fn lost(request: &[u8]) -> Vec<u8> {
        let id = serde_json::from_slice::<RequestNumber>(request).map_or(UNKNOWN_REQUEST_ID, |r| r.id);
        failure(id, Vec::new(), RequestError::SessionLost)
    }
}

/// The envelope of a failed reply.
fn failure(id: u32, names: Vec<pm_protocol::NameNode>, error: RequestError) -> Vec<u8> {
    EnvelopeWriter::new().finish(&Reply {
        id,
        names,
        result: ReplyResult::Failed { error },
    })
}

/// An empty part with the session's sink.
fn new_part(config: &SessionConfig) -> Part {
    Part::new(config.sink.clone())
}

/// The features of `part` whose sketches, planes or points the views of an edit leave out: the hidden ones except
/// those in `shown`, the edited feature and the sketches and planes it consumes ([`shown_in_edit`]). While the user
/// edits a feature, what it makes and what it is made of are shown, also where the model hides them as consumed, so
/// that the user sees what changes and picks what the feature is made of; the part keeps whether they are hidden.
///
/// # Cost
/// O(features · shown).
fn hidden_except<'a>(part: &'a Part, shown: &[Name]) -> Vec<&'a Name> {
    part.hidden().into_iter().filter(|name| !shown.contains(name)).collect()
}

/// A step as the feature tree shows it, with whether undo and redo can go back and forward (`can`): the applied step
/// or the step of a preview.
fn step_view(step: &Step, can: (bool, bool), names: &mut NameTable) -> PartView {
    part_view(&step.part, step.failure.as_ref(), can.0, can.1, names)
}

/// Whether a request acts on a part: the part document, or the part edited in context of an assembly.
fn needs_part(body: &RequestBody) -> bool {
    !matches!(
        body,
        RequestBody::Hello { .. }
            | RequestBody::NewPart { .. }
            | RequestBody::OpenPart { .. }
            | RequestBody::Undo { .. }
            | RequestBody::Redo { .. }
            | RequestBody::Refresh { .. }
            | RequestBody::Resync { .. }
            | RequestBody::AddFont { .. }
            | RequestBody::Evaluate { .. }
            | RequestBody::EvaluateVariables { .. }
            | RequestBody::Assembly { .. }
    )
}

impl SessionState {
    /// Carries out a request on this state.
    fn dispatch(
        &mut self,
        body: &RequestBody,
        config: &SessionConfig,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        if needs_part(body) && !self.part_open() {
            return Err(Refusal::WrongState("PartOpen"));
        }
        match body {
            RequestBody::Hello { version } if *version != PROTOCOL_VERSION => Err(Refusal::ProtocolVersion),
            RequestBody::Hello { .. } => Ok(ReplyBody::Hello {
                version: PROTOCOL_VERSION,
                build: config.build.clone(),
                base_planes: base_plane_views(),
            }),
            RequestBody::NewPart { quality } => {
                let quality = mesh_quality(*quality)?;
                self.sketch = None;
                self.subd = None;
                self.document = Document::Part(History::new(Step {
                    part: new_part(config),
                    failure: None,
                }));
                Ok(self.part_changed(quality, writer))
            }
            RequestBody::SavePart => Ok(ReplyBody::PartFile {
                content: write_part(&self.drawn_part()),
            }),
            RequestBody::ExportStep {
                file_name,
                time_stamp,
                product,
                bodies,
            } => {
                let step = self.step();
                let state = step.part.current();
                let content = step_file(state, file_name, time_stamp, product, bodies, &mut self.names)?;
                Ok(ReplyBody::StepFile { content })
            }
            RequestBody::ExportStl {
                bodies,
                accuracy,
                format,
            } => {
                let step = self.step();
                let state = step.part.current();
                let written = stl_file(state, bodies, accuracy, *format, &mut self.names)?;
                Ok(ReplyBody::StlFile {
                    content: writer.push_u8(&written.bytes),
                    triangles: written.triangles,
                    deviation: written.deviation,
                })
            }
            RequestBody::OpenPart { content, quality } => {
                let quality = mesh_quality(*quality)?;
                let (mut part, report) = match FileFormat::of(content) {
                    Some(FileFormat::Earlier) => {
                        let (part, report) = translated_part(content, config.sink.clone())?;
                        (part, Some(report))
                    }
                    Some(FileFormat::Part | FileFormat::Assembly) | None => {
                        (open_part(content, self.fonts.as_ref(), config.sink.clone())?, None)
                    }
                };
                let failure = part.update().err();
                self.sketch = None;
                self.subd = None;
                self.document = Document::Part(History::new(Step { part, failure }));
                let reply = self.part_changed(quality, writer);
                Ok(self.reported(reply, report.as_ref(), true))
            }
            RequestBody::Edit { edit, quality } => {
                let quality = mesh_quality(*quality)?;
                self.closed()?;
                let step = self.edited(edit, RegenerationScope::Part)?;
                self.push_step(step);
                Ok(self.part_changed(quality, writer))
            }
            RequestBody::Preview { edit, quality } => {
                let quality = mesh_quality(*quality)?;
                self.closed()?;
                self.preview(edit, quality, writer)
            }
            RequestBody::OptimizationGuides { edit } => {
                self.closed()?;
                self.optimization_guides(edit)
            }
            RequestBody::AdvanceOptimization { edit, quality, section } => {
                self.closed()?;
                self.advance_optimization(
                    edit,
                    mesh_quality(*quality)?,
                    crate::optimization::section(*section)?,
                    writer,
                )
            }
            RequestBody::OptimizationMap { view, feature } => self.optimization_map(*view, *feature, writer),
            RequestBody::FeatureInput { feature, quality } => {
                self.closed()?;
                let quality = mesh_quality(*quality)?;
                let step = self.step();
                let part = &step.part;
                let at = feature_at(part, *feature, &self.names)?;
                let input = part.state_before(at).ok_or(Refusal::WrongState("InputComputed"))?;
                let hidden = hidden_except(part, &part.features()[at].consumes());
                let base = self.base.update_using(
                    input,
                    &hidden,
                    part.appearance(),
                    quality,
                    Some(&self.main),
                    (&mut self.names, writer),
                );
                let references = crate::views::reference_view(input, quality, &mut self.names, writer);
                Ok(ReplyBody::Views {
                    views: vec![base, references],
                })
            }
            RequestBody::EndPreview => {
                self.optimizing = None;
                self.previewed = None;
                Ok(self.part_body(Vec::new()))
            }
            RequestBody::Undo { quality } => {
                let quality = mesh_quality(*quality)?;
                self.closed()?;
                if !self.step_back() {
                    return Err(Refusal::WrongState("CanUndo"));
                }
                Ok(self.document_changed(quality, writer))
            }
            RequestBody::Redo { quality } => {
                let quality = mesh_quality(*quality)?;
                self.closed()?;
                if !self.step_forward() {
                    return Err(Refusal::WrongState("CanRedo"));
                }
                Ok(self.document_changed(quality, writer))
            }
            RequestBody::Refresh { quality } => {
                let quality = mesh_quality(Some(*quality))?;
                match &self.document {
                    Document::Assembly(assembly) if assembly.editing().is_none() => {
                        Ok(self.assembly_body(quality, writer))
                    }
                    Document::Part(_) | Document::Assembly(_) => Ok(self.refreshed(quality, writer)),
                }
            }
            RequestBody::Assembly { request } => self.assembly_request(request, config, writer),
            RequestBody::OpenSketch { feature, quality } => {
                if self.subd.is_some() {
                    return Err(Refusal::WrongState("SubdClosed"));
                }
                let quality = mesh_quality(*quality)?;
                self.open_sketch(*feature, quality, writer)
            }
            RequestBody::OpenSubd {
                feature,
                thickness,
                quality,
            } => self.open_subd(*feature, thickness.unwrap_or(false), *quality, writer),
            RequestBody::EditSubd { ops, quality } => self.edit_subd(ops, *quality, writer),
            RequestBody::ReplaceSubdEdit { ops, quality } => self.replace_subd_edit(ops, *quality, writer),
            RequestBody::PreviewSubd { ops } => self.preview_subd(ops, writer),
            RequestBody::EndSubdPreview => self.end_subd_preview(writer),
            RequestBody::SelectSubd { query } => self.select_subd(query),
            RequestBody::SubdFrame { elements } => self.subd_frame(elements),
            RequestBody::SubdInfluence { elements, soft } => self.subd_influence(elements, soft, writer),
            RequestBody::RemoveSubdMatch { index, quality } => self.remove_subd_match(*index, *quality, writer),
            RequestBody::UndoSubd { quality } => self.step_subd(true, *quality, writer),
            RequestBody::RedoSubd { quality } => self.step_subd(false, *quality, writer),
            RequestBody::CheckSubd => self.check_subd(),
            RequestBody::ExportSubdMesh { what } => self.export_subd(*what),
            RequestBody::FinishSubd { quality } => self.finish_subd(*quality, writer),
            RequestBody::CancelSubd { quality } => self.cancel_subd(*quality, writer),
            RequestBody::EditSketch { ops } => {
                let (sketch, created) = self.edited_sketch(ops, OpenSketch::settled)?;
                Ok(self.push_sketch(sketch, &created, writer))
            }
            RequestBody::PreviewSketch { ops } => {
                let (sketch, created) = self.edited_sketch(ops, OpenSketch::settled)?;
                let open = self.open()?;
                open.dragged = None;
                open.previewed = Some(sketch);
                // A preview follows the pointer as a drag does: its regions come with the step that commits it.
                Ok(self.sketch_body(&created, false, false, Vec::new(), writer))
            }
            RequestBody::EndSketchPreview => {
                self.open()?.previewed = None;
                Ok(self.sketch_body(&[], true, false, Vec::new(), writer))
            }
            RequestBody::DragSketch { point, target, sight } => {
                let point = known(*point, &self.names)?;
                let open = self.open()?;
                // A drag starts from the sketch as its history has it.
                open.previewed = None;
                let to = pointer(*target, *sight)?;
                let dragged = open.shown().drag(&point, to).map_err(Refusal::Sketch)?;
                open.dragged = Some(dragged);
                Ok(self.sketch_body(&[], false, false, Vec::new(), writer))
            }
            RequestBody::DragSketchEntity {
                entity,
                grab,
                target,
                sight,
            } => {
                let entity = known(*entity, &self.names)?;
                let open = self.open()?;
                open.previewed = None;
                let to = pointer(*target, *sight)?;
                // The pulls start from the sketch before the drag, the solve from the sketch as dragged so far.
                let pulls = open
                    .history
                    .current()
                    .entity_pulls(&entity, pm_numerics::Vec3::from(*grab), to)
                    .map_err(Refusal::Sketch)?;
                let dragged = open.shown().drag_pulls(&pulls).map_err(Refusal::Sketch)?;
                open.dragged = Some(dragged);
                Ok(self.sketch_body(&[], false, false, Vec::new(), writer))
            }
            RequestBody::EndDrag { ops } => {
                if self.open()?.dragged.is_none() && ops.is_empty() {
                    return Ok(self.sketch_body(&[], true, false, Vec::new(), writer));
                }
                let (sketch, created) = self.edited_sketch(ops, OpenSketch::as_dragged)?;
                Ok(self.push_sketch(sketch, &created, writer))
            }
            RequestBody::UndoSketch => {
                let open = self.open()?;
                open.dragged = None;
                open.previewed = None;
                Arc::make_mut(&mut open.history)
                    .undo()
                    .ok_or(Refusal::WrongState("SketchCanUndo"))?;
                Ok(self.sketch_body(&[], true, false, Vec::new(), writer))
            }
            RequestBody::RedoSketch => {
                let open = self.open()?;
                open.dragged = None;
                open.previewed = None;
                Arc::make_mut(&mut open.history)
                    .redo()
                    .ok_or(Refusal::WrongState("SketchCanRedo"))?;
                Ok(self.sketch_body(&[], true, false, Vec::new(), writer))
            }
            RequestBody::FinishSketch { quality } => {
                let quality = mesh_quality(*quality)?;
                self.finish_sketch(quality, writer)
            }
            RequestBody::Inspect { object } => self.inspect(*object, writer),
            RequestBody::MassProperties { bodies, density } => {
                let step = self.step();
                let state = step.part.current();
                let properties = mass_properties_view(state, bodies, *density, &mut self.names)?;
                Ok(ReplyBody::MassProperties { properties })
            }
            RequestBody::LightestFreeform { edit, face, tolerance } => {
                let mut part = self.step().part;
                apply_edit(&mut part, edit, &self.names)?;
                let net = lightest_freeform_view(&part, edit, *face, *tolerance, &mut self.names)?;
                Ok(ReplyBody::LightestFreeform { net })
            }
            RequestBody::Interference { bodies, contacts } => {
                let step = self.step();
                let state = step.part.current();
                let cache = Arc::make_mut(&mut self.interference);
                let interference = body_interference_view(state, bodies, *contacts, cache, &mut self.names)?;
                Ok(ReplyBody::Interference { interference })
            }
            RequestBody::InterferenceRegion { a, b, quality } => {
                let quality = mesh_quality(*quality)?;
                let step = self.step();
                let state = step.part.current();
                let region = body_region_view(state, (*a, *b), quality, &mut self.names, writer)?;
                Ok(ReplyBody::InterferenceRegion { region })
            }
            RequestBody::Measure { view, objects } => {
                let (state, _) = self.shown(*view)?;
                let measure = measure_view(&state, objects, &mut self.names)?;
                Ok(ReplyBody::Measure { measure })
            }
            RequestBody::TangentChain { view, object } => {
                let objects = match self.sketch.as_ref() {
                    Some(open) => open_tangent_chain_view(open.shown(), *object, &mut self.names)?,
                    None => {
                        let (state, _) = self.shown(*view)?;
                        tangent_chain_view(&state, *object, &mut self.names)?
                    }
                };
                Ok(ReplyBody::TangentChain { objects })
            }
            RequestBody::SketchCopyLosses { source, link } => {
                let name = known(*source, &self.names)?;
                let step = self.step();
                let entry = step.part.current().sketch(&name).ok_or(Refusal::NotInInput(name))?;
                let losses = copy_losses(entry, *link)
                    .iter()
                    .map(|loss| copy_loss_view(loss, &mut self.names))
                    .collect();
                Ok(ReplyBody::SketchCopyLosses { losses })
            }
            RequestBody::SmoothNeighbours { feature, faces } => {
                self.closed()?;
                let step = self.step();
                let part = &step.part;
                let input = match feature {
                    Some(feature) => {
                        let at = feature_at(part, *feature, &self.names)?;
                        part.state_before(at).ok_or(Refusal::WrongState("InputComputed"))?
                    }
                    None => part.current(),
                };
                let (adjacent, reachable) = smooth_neighbours_view(input, faces, &mut self.names)?;
                Ok(ReplyBody::SmoothNeighbours { adjacent, reachable })
            }
            RequestBody::PlaneWays {
                feature,
                picks,
                distance,
                angle,
            } => {
                self.closed()?;
                let step = self.step();
                let ways = plane_ways(&step.part, *feature, picks, (*distance, *angle), &mut self.names)?;
                Ok(ReplyBody::PlaneWays { ways })
            }
            RequestBody::Direction { view, target } => {
                let (state, _) = self.shown(*view)?;
                Ok(ReplyBody::Direction {
                    direction: direction_view(&state, target, &self.names)?,
                })
            }
            RequestBody::Continuity {
                view,
                scope,
                required,
                tolerances,
                segments,
            } => {
                let (state, _) = self.shown(*view)?;
                let continuity = continuity_view(&state, scope, *required, tolerances, *segments, &mut self.names)?;
                Ok(ReplyBody::Continuity { continuity })
            }
            RequestBody::Comb {
                view,
                objects,
                density,
                lines,
                directions,
            } => {
                let (state, _) = self.shown(*view)?;
                let open = self.sketch.as_ref().map(|open| {
                    let sketch = open.shown();
                    let placement = open.faces.as_ref().map(|faces| &*faces.placement);
                    (sketch, SketchPlace::of(sketch.frame(), placement))
                });
                let combs = comb_views(
                    &state,
                    open,
                    objects,
                    *density,
                    *lines,
                    *directions,
                    &self.names,
                    writer,
                )?;
                Ok(ReplyBody::Comb { combs })
            }
            RequestBody::CurvatureMap { view, faces, scale } => {
                let (state, cache) = self.shown(*view)?;
                let held = cache.held(state.world());
                let map = curvature_map_view(&state, held, faces, *scale, &mut self.names, writer)?;
                Ok(ReplyBody::CurvatureMap { map })
            }
            RequestBody::NormalMap { view, faces } => {
                let (state, cache) = self.shown(*view)?;
                let held = cache.held(state.world());
                let map = normal_map_view(&state, held, faces, &mut self.names, writer)?;
                Ok(ReplyBody::NormalMap { map })
            }
            RequestBody::Xray { view, object, mesh } => {
                let (state, cache) = self.shown(*view)?;
                let held = cache.held(state.world());
                let xray = xray_view(&state, held, *object, *mesh, &mut self.names, writer)?;
                Ok(ReplyBody::Xray { xray })
            }
            RequestBody::CurvatureAt { view, face, point } => {
                let (state, _) = self.shown(*view)?;
                Ok(ReplyBody::CurvatureAt {
                    curvature: curvature_at_view(&state, *face, *point, &self.names)?,
                })
            }
            RequestBody::DimensionCandidates { picks } => {
                let open = self.sketch.as_ref().ok_or(Refusal::WrongState("SketchOpen"))?;
                let applied = self.step();
                let scope = SketchScope {
                    sketch: open.shown(),
                    input: &open.input,
                    around: open.around.as_ref(),
                    faces: open.faces.as_ref().map(|faces| &*faces.placement),
                    fonts: self.fonts.as_ref(),
                    values: applied.part.variable_values(),
                };
                Ok(ReplyBody::DimensionCandidates {
                    candidates: dimension_candidates(scope, picks, &mut self.names)?,
                })
            }
            RequestBody::UnwrapStage { stage } => {
                let open = self.sketch.as_ref().ok_or(Refusal::WrongState("SketchOpen"))?;
                let faces = open.faces.as_ref().ok_or(Refusal::WrongState("SurfaceSketchOpen"))?;
                let turns = open.turns_shown.clone().filter(|&k| k != 0).collect();
                Ok(ReplyBody::UnwrapStage {
                    stage: unwrap_stage_view(&faces.placement, &faces.laid, turns, *stage, writer)?,
                })
            }
            RequestBody::SnapPoints { anchor, around } => {
                let step = self.step();
                let around = around
                    .iter()
                    .map(|path| occurrence_path(path, &self.names))
                    .collect::<Result<Vec<_>, _>>()?;
                let open = self.sketch.as_mut().ok_or(Refusal::WrongState("SketchOpen"))?;
                let outside = open.curves_outside(&step.part.hidden(), &around)?;
                let (sketch, turns) = (open.history.current(), open.turns_shown.clone());
                let points = snap_point_views(sketch, &outside, *anchor, turns, &mut self.names)?;
                let images = curve_image_views(&outside, &mut self.names);
                Ok(ReplyBody::SnapPoints { points, images })
            }
            RequestBody::SketchSurroundings { path } => {
                let path = occurrence_path(path, &self.names)?;
                let open = self.sketch.as_ref().ok_or(Refusal::WrongState("SketchOpen"))?;
                let neighbour = open.surroundings()?.neighbour(&path).map_err(Refusal::Assembly)?;
                let names = &mut self.names;
                let view = |(object, known): (Name, Name)| SurroundingObjectView {
                    object: names.id(&object),
                    known: names.id(&known),
                };
                Ok(ReplyBody::SketchSurroundings {
                    objects: neighbour.objects().into_iter().map(view).collect(),
                })
            }
            RequestBody::AddFont { name, data } => {
                Arc::make_mut(&mut self.fonts)
                    .add(name, data.0.clone())
                    .map_err(Refusal::Font)?;
                Ok(ReplyBody::FontAdded)
            }
            RequestBody::Evaluate { text, kind } => {
                // Outside a part, as on a page of an assembly, an expression has no variables.
                let step = self.part_open().then(|| self.step());
                let none = VariableValues::default();
                let values = step.as_ref().map_or(&none, |step| step.part.variable_values());
                Ok(crate::variables::evaluated(text, *kind, values, &mut self.names))
            }
            RequestBody::EvaluateVariables { variables, renames } => Ok(crate::variables::variables_evaluated(
                variables,
                renames,
                &mut self.names,
            )),
            RequestBody::Resync { nodes, names } => Ok(ReplyBody::Resynced {
                names: self.names.resync(nodes, names)?,
            }),
            RequestBody::CaptureBug { edit, objects } => {
                let step = self.step();
                let part = &step.part;
                let (attempted, refused) = match (&self.sketch, edit) {
                    (Some(open), _) => (Some(with_open_sketch(part, open).0), None),
                    (None, Some(edit)) => {
                        let mut attempted = part.clone();
                        match apply_edit(&mut attempted, edit, &self.names) {
                            Ok(()) => (Some(attempted), None),
                            // The edit that cannot be applied may be the bug: the capture keeps why.
                            Err(refusal) => (None, Some(request_error(&refusal, &mut self.names))),
                        }
                    }
                    (None, None) => (None, None),
                };
                let names = match (&self.sketch, edit) {
                    (None, Some(edit)) => names_in_edit(edit).into_iter().map(|id| self.captured(id)).collect(),
                    _ => Vec::new(),
                };
                let state = part.current();
                let objects = objects
                    .iter()
                    .map(|&id| CapturedObject {
                        name: self.captured(id),
                        fields: self
                            .names
                            .name(id)
                            .and_then(|name| traced_object(state, name))
                            .and_then(|object| inspection_fields(state.world(), object))
                            .unwrap_or_default(),
                    })
                    .collect();
                Ok(ReplyBody::BugCapture {
                    part: write_part(part),
                    attempted: attempted.as_ref().map(write_part),
                    refused,
                    names,
                    objects,
                })
            }
            RequestBody::CancelSketch => {
                self.open()?;
                self.sketch = None;
                Ok(SKETCH_CLOSED_UNCHANGED)
            }
        }
    }

    /// What the kernel knows about a face, an edge or a vertex of the state the main view shows, with the meshes the
    /// main view holds of it.
    fn inspect(&self, object: NameId, writer: &mut EnvelopeWriter) -> Result<ReplyBody, Refusal> {
        let name = known(object, &self.names)?;
        let step = self.step();
        let state = step.part.current();
        if state.locate(&name).is_none() {
            return Err(Refusal::BadRequest(format!(
                "{} is not in the state shown",
                name.to_text()
            )));
        }
        let traced = traced_object(state, &name).ok_or(Refusal::Unsupported("Inspect.Kind"))?;
        let shown = self.main.held(state.world());
        let inspection = inspection(state.world(), shown, traced, writer)
            .expect("an object the state locates is an object of its world");
        Ok(ReplyBody::Inspection { inspection })
    }

    /// The state the view `view` shows and the cache of the meshes the UI holds of it, for the inspections of the
    /// Evaluate tab: the applied part for the main view, the last preview for the preview view. Cloned, because the
    /// inspections number names while they read it.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `Previewing` for the preview view while no preview is shown;
    /// [`Refusal::Unsupported`] with `Evaluate.View` for the base and the reference view, which show the input of a
    /// feature for picking, not a state to inspect.
    ///
    /// # Cost
    /// The clone of a state: O(bodies + sketches), the world shared.
    fn shown(&self, view: ViewKind) -> Result<(State, ViewCache), Refusal> {
        match view {
            ViewKind::Main => Ok((self.step().part.current().clone(), self.main.clone())),
            ViewKind::Preview => {
                let state = self.previewed.clone().ok_or(Refusal::WrongState("Previewing"))?;
                Ok((state, self.preview.clone()))
            }
            ViewKind::Base | ViewKind::Reference => Err(Refusal::Unsupported("Evaluate.View")),
        }
    }

    /// A name of the session with its text, for a bug report; a number the session never gave has no text.
    fn captured(&self, id: NameId) -> CapturedName {
        CapturedName {
            id,
            text: self.names.name(id).map(Name::to_text),
        }
    }

    /// Refuses a change of the part while a sketch or a cage is open: they belong to a feature of the part.
    fn closed(&self) -> Result<(), Refusal> {
        self.modes_closed()
    }

    /// The open sketch.
    fn open(&mut self) -> Result<&mut OpenSketch, Refusal> {
        self.sketch.as_mut().ok_or(Refusal::WrongState("SketchOpen"))
    }

    /// The current part with `edit` applied and regenerated. What a preview of the same edit computed from the same part
    /// is taken over ([`Previews`]); what is computed for a preview is kept for the edit that confirms it.
    ///
    /// # Errors
    /// Those of [`apply_edit`].
    ///
    /// # Cost
    /// The regeneration from the edited feature on, up to the end of `scope`; after a preview of the edit only that of
    /// the features behind the edited one.
    fn edited(&mut self, edit: &FeatureEdit, scope: RegenerationScope) -> Result<Step, Refusal> {
        let applied = self.step().part;
        if let Some(preview) = self.previews.of(&applied, edit) {
            return Ok(match scope {
                RegenerationScope::EditedFeature => preview.step.clone(),
                RegenerationScope::Part => preview.applied(),
            });
        }
        let (mut part, marker) = self.prepare_edit(&applied, edit, scope)?;
        let solve = self
            .optimizing
            .take()
            .filter(|p| p.matches(&applied, edit))
            .map(|p| Arc::unwrap_or_clone(p).into_run());
        let failure = part.update_with_optimization(solve).err();
        let step = Step { part, failure };
        match scope {
            RegenerationScope::EditedFeature => self.previews.keep(
                &applied,
                Preview {
                    edit: edit.clone(),
                    step: step.clone(),
                    marker,
                },
            ),
            RegenerationScope::Part => {}
        }
        Ok(step)
    }

    /// Updates the feature list and stops a preview at the edited feature. Returns the
    /// original marker so confirming the edit can regenerate the remaining features.
    fn prepare_edit(
        &self,
        applied: &Part,
        edit: &FeatureEdit,
        scope: RegenerationScope,
    ) -> Result<(Part, usize), Refusal> {
        let mut part = applied.clone();
        apply_edit(&mut part, edit, &self.names)?;
        let marker = part.rollback();
        if let RegenerationScope::EditedFeature = scope
            && let FeatureEdit::Replace { feature, .. } = edit
        {
            let at = feature_at(&part, *feature, &self.names)?;
            part.set_rollback(at + 1);
        }
        Ok((part, marker))
    }

    /// `reply` with the report of the translation of the file of the earlier application that the request opened or
    /// inserted; `reply` as it is without a report.
    ///
    /// # Parameters
    /// - `of_document`: whether the report is of the part the session holds as its document
    ///   ([`translation_view`]).
    ///
    /// # Preconditions
    /// With a report, `reply` is a reply of the part or of the assembly, which carry one.
    fn reported(&mut self, reply: ReplyBody, report: Option<&TranslationReport>, of_document: bool) -> ReplyBody {
        let Some(report) = report else {
            return reply;
        };
        let translated = Some(Box::new(translation_view(report, of_document, &mut self.names)));
        match reply {
            ReplyBody::Part {
                part, views, around, ..
            } => ReplyBody::Part {
                part,
                views,
                around,
                translated,
            },
            ReplyBody::Assembly { assembly, meshes, .. } => ReplyBody::Assembly {
                assembly,
                meshes,
                translated,
            },
            other => panic!(
                "a reply that carries the report of a translation is one of the part or the assembly, got {other:?}"
            ),
        }
    }

    /// The reply after the applied part changed: the part and the change of the main view at `quality`. The previews of
    /// the part before the change are dropped.
    fn part_changed(&mut self, quality: MeshQuality, writer: &mut EnvelopeWriter) -> ReplyBody {
        self.previews = Previews::default();
        self.optimizing = None;
        let main = self.main_view(quality, writer);
        ReplyBody::Part {
            part: self.part_view(),
            views: vec![main],
            around: self.around(quality, writer),
            translated: None,
        }
    }

    /// The change of the main view to the state the applied part shows, at `quality`. The meshes the preview view has of
    /// that state, of a preview that was confirmed, are taken over.
    fn main_view(&mut self, quality: MeshQuality, writer: &mut EnvelopeWriter) -> ModelView {
        let step = self.step();
        let part = &step.part;
        self.main.update_using(
            part.current(),
            &part.hidden(),
            part.appearance(),
            quality,
            Some(&self.preview),
            (&mut self.names, writer),
        )
    }

    /// The views the session shows at `quality`: the main view, and while a sketch is open the base view, which shows
    /// what the sketch builds on.
    fn refreshed(&mut self, quality: MeshQuality, writer: &mut EnvelopeWriter) -> ReplyBody {
        let mut views = vec![self.main_view(quality, writer)];
        if let Some(open) = &self.sketch {
            let step = self.step();
            let part = &step.part;
            let hidden = part.hidden();
            views.push(self.base.update_using(
                &open.input,
                &hidden,
                part.appearance(),
                quality,
                Some(&self.main),
                (&mut self.names, writer),
            ));
        }
        ReplyBody::Views { views }
    }

    /// The applied part with the changes of the views, for a request that changed neither the part nor the assembly
    /// around it.
    fn part_body(&mut self, views: Vec<ModelView>) -> ReplyBody {
        ReplyBody::Part {
            part: self.part_view(),
            views,
            around: None,
            translated: None,
        }
    }

    /// The applied part as the feature tree shows it.
    fn part_view(&mut self) -> PartView {
        let step = self.step();
        let can = self.can_step();
        step_view(&step, can, &mut self.names)
    }

    /// Whether a part is open for the requests of a part: the session holds a part, or edits one in context.
    fn part_open(&self) -> bool {
        match &self.document {
            Document::Part(_) => true,
            Document::Assembly(assembly) => assembly.editing().is_some(),
        }
    }

    /// The applied step of the part the requests of a part act on: the part document's, or that of the part edited
    /// in context.
    ///
    /// # Preconditions
    /// A part is open ([`SessionState::part_open`]): the dispatch refuses the requests of a part otherwise.
    ///
    /// # Cost
    /// O(1): a clone of the part and of its failure.
    fn step(&self) -> Step {
        match &self.document {
            Document::Part(history) => history.current().clone(),
            Document::Assembly(assembly) => assembly
                .edited_step()
                .expect("a request of a part acts on a part: the dispatch refuses it in an assembly outside an edit"),
        }
    }

    /// The part as the user has it before them: the applied part, with the open sketch or the open cage as its history
    /// has it now in place of that of its feature. Not regenerated; a drag in progress and a preview are left out.
    ///
    /// # Preconditions
    /// A part is open ([`SessionState::part_open`]).
    fn drawn_part(&self) -> Part {
        let part = self.step().part;
        match (&self.sketch, &self.subd) {
            (Some(open), _) => with_open_sketch(&part, open).0,
            (None, Some(open)) => subd::with_open_cage(&part, open),
            (None, None) => part,
        }
    }

    /// Makes `step` the applied step of the part: a step of the part's history, or of the assembly's while the part
    /// is edited in context, where the assembly regenerates with it.
    ///
    /// # Preconditions
    /// A part is open ([`SessionState::part_open`]).
    fn push_step(&mut self, step: Step) {
        match &mut self.document {
            Document::Part(history) => history.push(step),
            Document::Assembly(assembly) => assembly.push_edited(step, None),
        }
    }

    /// Whether undo and redo can go back and forward in the history of the document.
    fn can_step(&self) -> (bool, bool) {
        match &self.document {
            Document::Part(history) => (history.can_undo(), history.can_redo()),
            Document::Assembly(assembly) => (assembly.can_undo(), assembly.can_redo()),
        }
    }

    /// Goes back one step in the history of the document; false, and nothing changes, if there is none.
    fn step_back(&mut self) -> bool {
        match &mut self.document {
            Document::Part(history) => history.undo(),
            Document::Assembly(assembly) => assembly.undo(),
        }
    }

    /// Goes forward one step in the history of the document; false, and nothing changes, if there is none.
    fn step_forward(&mut self) -> bool {
        match &mut self.document {
            Document::Part(history) => history.redo(),
            Document::Assembly(assembly) => assembly.redo(),
        }
    }

    /// The reply after a step of the history: the part and its main view, or the assembly and its meshes.
    fn document_changed(&mut self, quality: MeshQuality, writer: &mut EnvelopeWriter) -> ReplyBody {
        if self.part_open() {
            self.part_changed(quality, writer)
        } else {
            self.assembly_body(quality, writer)
        }
    }

    /// The preview of an edit: the part with the edit applied, on a clone, and its state in the preview view; for a
    /// change of an existing feature also the state before it in the base view; and the hidden reference geometry of
    /// the input for hover. All views at `quality`; the preview and the base view show the sketch, plane or point of
    /// the edited feature and the sketches and planes it consumes, hidden or not ([`hidden_except`]).
    ///
    /// # Cost
    /// The regeneration of the edit and the updates of the views ([`ViewCache::update`]). The base view does not
    /// change while the user drags a value of the feature, but it changes its quality with the preview: the first
    /// coarse step of a drag tessellates it at the coarse quality and sends all its faces, and the fine preview after
    /// the drag sends all its faces again from the fine tessellation the view keeps, without tessellating them.
    fn preview(
        &mut self,
        edit: &FeatureEdit,
        quality: MeshQuality,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        let step = self.edited(edit, RegenerationScope::EditedFeature)?;
        let applied = self.step();
        let shown = shown_in_edit(&applied.part, &step.part, edit, &self.names);
        let hidden = hidden_except(&step.part, &shown);
        // A replaced feature's input lies before it; the input of an inserted one is what the main view shows already.
        let replaced = match edit {
            FeatureEdit::Replace { feature, .. } => feature_at(&step.part, *feature, &self.names)
                .ok()
                .and_then(|at| step.part.state_before(at)),
            _ => None,
        };
        let input = replaced.unwrap_or_else(|| applied.part.current());
        let appearance = step.part.appearance();
        let mut views = vec![self.preview.update_using(
            step.part.current(),
            &hidden,
            appearance,
            quality,
            Some(&self.main),
            (&mut self.names, writer),
        )];
        if let Some(base) = replaced {
            views.push(self.base.update_using(
                base,
                &hidden,
                appearance,
                quality,
                Some(&self.main),
                (&mut self.names, writer),
            ));
        }
        views.push(crate::views::reference_view(input, quality, &mut self.names, writer));
        let changed_objects = crate::views::changed_preview_objects(input, step.part.current(), &mut self.names);
        self.previewed = Some(step.part.current().clone());
        Ok(ReplyBody::Previewed {
            changed_objects,
            part: step_view(&step, self.can_step(), &mut self.names),
            views,
            parameters: parameter_views(&step.part, edit, &self.names),
            manipulator: manipulator_view(&step.part, edit, &self.names).map(Box::new),
            connectors: connector_views(&step.part, edit, &mut self.names).map(Box::new),
            instances: marker_views(&step.part, edit, &self.names),
            pieces: trim_piece_views(&step.part, edit, &mut self.names),
            seed_parameters: seed_parameter_views(&step.part, edit, &mut self.names),
            fillet: fillet_preview_view(&step.part, edit, &mut self.names),
            curve: curve_preview_view(&step.part, edit, &self.names).map(Box::new),
            freeform: freeform_preview_view(&step.part, edit, &mut self.names).map(Box::new),
            freeform_edges: freeform_edge_views(&step.part, edit, &mut self.names),
        })
    }

    /// Opens the sketch of a sketch feature, cancelling an open one; the base view shows what the sketch builds on, at
    /// `quality`, and the Faces of a Surface Sketch are laid into the flat at it.
    ///
    /// The sketch of a sketch feature or of a copy (a Transform Sketch that makes one) opens in the frame its last
    /// regeneration placed it in. A sketch that was not computed (e.g. because a derivation lost its source) opens as
    /// it was stored, where its feature places it on its input and on Faces laid on them there
    /// ([`Feature::edited_sketch_placed`]), so that the user can repair it.
    ///
    /// # Errors
    /// Those of finding the feature ([`sketch_feature`]); [`Refusal::WrongState`] with `InputComputed` if a feature
    /// before it fails, and with `SketchPlaced` if the sketch was not computed and its placement fails in the input
    /// (its face is lost, unclear or not planar, its Faces cannot be laid flat, the source of a copy is gone): no frame
    /// places it then, and the user chooses a new placement on the page of the feature, whose status names the
    /// cause.
    fn open_sketch(
        &mut self,
        feature: NameId,
        quality: MeshQuality,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        let part = self.step().part;
        let at = feature_at(&part, feature, &self.names)?;
        let f = sketch_feature(&part, at)?;
        let mut input = Input::new(&part, at);
        let base = input.state()?.clone();
        // The solved sketch has its derivations up to date with the model.
        let (sketch, faces) = part
            .edited_sketch_in_place(at)
            .expect("the input of the feature is computed")
            .map_err(|_| Refusal::WrongState("SketchPlaced"))?;
        let around = match &self.document {
            Document::Part(_) => None,
            Document::Assembly(assembly) => assembly.surroundings(),
        };
        let sketch = around
            .as_ref()
            .map_or(sketch.clone(), |around| around.sketch_in_context(&sketch));
        let faces = faces.map(|placement| OpenFaces {
            laid: Arc::new(placement.laid_faces(&base, quality)),
            placement,
            quality,
        });
        self.sketch = Some(OpenSketch {
            feature: f.name().clone(),
            history: Arc::new(SketchHistory::new(sketch)),
            dragged: None,
            previewed: None,
            input: base.clone(),
            faces,
            snap_curves: None,
            around,
            snap_curves_around: BTreeMap::new(),
            beside: BesidePlane::new(),
            turns_shown: 0..=0,
        });
        let base = self.base.update_using(
            &base,
            &part.hidden(),
            part.appearance(),
            quality,
            Some(&self.main),
            (&mut self.names, writer),
        );
        Ok(self.sketch_body(&[], true, true, vec![base], writer))
    }

    /// The reply with the open sketch as the UI draws it, with its regions if `regions` and the Faces of a Surface
    /// Sketch laid into the flat if `laid`: when the sketch opens, since they do not change while it is open.
    ///
    /// # Preconditions
    /// A sketch is open.
    fn sketch_body(
        &mut self,
        created: &[Vec<Name>],
        regions: bool,
        laid: bool,
        views: Vec<ModelView>,
        writer: &mut EnvelopeWriter,
    ) -> ReplyBody {
        let mut beside = std::mem::take(&mut self.sketch.as_mut().expect("a sketch is open").beside);
        let open = self.sketch.as_ref().expect("a sketch is open");
        let applied = self.step();
        let scope = SketchScope {
            sketch: open.shown(),
            input: &open.input,
            around: open.around.as_ref(),
            faces: open.faces.as_ref().map(|faces| &*faces.placement),
            fonts: self.fonts.as_ref(),
            values: applied.part.variable_values(),
        };
        measure_beside(scope, &mut beside);
        let feature = self.names.id(&open.feature);
        let parts = SketchViewParts {
            feature,
            created,
            previewed_over: open.previewed.as_ref().map(|_| open.history.current()),
            regions,
            can_undo: open.history.has_previous(),
            can_redo: open.history.has_next(),
            revision: open.history.revision(),
            around: open.around.as_ref(),
            surface: open.faces.as_ref().map(|faces| SurfaceViewParts {
                placement: &faces.placement,
                input: &open.input,
                laid: &faces.laid,
                quality: faces.quality,
                send_laid: laid,
            }),
            beside: &beside,
        };
        let sketch = sketch_view(open.shown(), parts, &mut self.names, writer);
        // The view lists the turns it shows in order, a range of them.
        let shown = sketch.surface.as_ref().map(|surface| &surface.turns);
        let open = self.sketch.as_mut().expect("a sketch is open");
        open.beside = beside;
        open.turns_shown = match shown.map(|turns| (turns.first(), turns.last())) {
            Some((Some(first), Some(last))) => first.turn..=last.turn,
            _ => 0..=0,
        };
        ReplyBody::Sketch {
            sketch: Box::new(sketch),
            views,
        }
    }

    /// Makes an edited state of the open sketch one step of its history, which ends a drag in progress and a preview, and
    /// replies with it; `created` are the names each operation of the request created.
    ///
    /// # Preconditions
    /// A sketch is open.
    fn push_sketch(&mut self, sketch: Sketch, created: &[Vec<Name>], writer: &mut EnvelopeWriter) -> ReplyBody {
        let open = self.sketch.as_mut().expect("the edited sketch is the open one");
        Arc::make_mut(&mut open.history).push(sketch);
        open.dragged = None;
        open.previewed = None;
        self.sketch_body(created, true, false, Vec::new(), writer)
    }

    /// The state `from` of the open sketch with a batch of operations applied, and the names each operation created.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] without an open sketch; those of the translation of the batch ([`sketch_edits`]) and
    /// of the edit ([`Refusal::Sketch`]).
    fn edited_sketch(
        &self,
        ops: &[SketchOp],
        from: fn(&OpenSketch) -> &Sketch,
    ) -> Result<(Sketch, Vec<Vec<Name>>), Refusal> {
        let open = self.sketch.as_ref().ok_or(Refusal::WrongState("SketchOpen"))?;
        let current = from(open);
        let applied = self.step();
        let scope = SketchScope {
            sketch: current,
            input: &open.input,
            around: open.around.as_ref(),
            faces: open.faces.as_ref().map(|faces| &*faces.placement),
            fonts: self.fonts.as_ref(),
            values: applied.part.variable_values(),
        };
        let batch = sketch_edits(ops, &self.names, scope)?;
        let (sketch, mut created) = current.edit(&batch.edits).map_err(Refusal::Sketch)?;
        // The implicit derivations at the front are no operation of the request.
        created.drain(..batch.implicit);
        Ok((sketch, created))
    }

    /// Closes the open sketch: its feature takes the edited sketch (a drag in progress or a preview is dropped) and
    /// the part regenerates as one step of the history. The main view changes at `quality`. A sketch that is as it was
    /// opened leaves the part and its history as they are.
    fn finish_sketch(&mut self, quality: MeshQuality, writer: &mut EnvelopeWriter) -> Result<ReplyBody, Refusal> {
        let open = self.open()?.clone();
        if open.history.is_as_opened() {
            self.sketch = None;
            return Ok(SKETCH_CLOSED_UNCHANGED);
        }
        let (mut part, followed) = with_open_sketch(&self.step().part, &open);
        let failure = part.update().err();
        let step = Step { part, failure };
        match &mut self.document {
            Document::Part(history) => history.push(step),
            Document::Assembly(assembly) => assembly.push_edited(step, Some((open.history.current(), &followed))),
        }
        self.sketch = None;
        let main = self.main_view(quality, writer);
        Ok(ReplyBody::SketchClosed {
            part: Some(self.part_view()),
            views: vec![main],
            around: self.around(quality, writer),
        })
    }
}

/// A clone of `part` whose feature of the open sketch has the sketch as it is now, not regenerated, and what the sketch
/// follows in the assembly around it, which the part holds ([`AssemblyDocument::set_edited_sketch`]).
///
/// # Preconditions
/// The feature of `open` is a feature of `part` that edits a sketch ([`Feature::edited_sketch`]): the part does not
/// change while a sketch is open.
fn with_open_sketch(part: &Part, open: &OpenSketch) -> (Part, Vec<Followed>) {
    let mut part = part.clone();
    let at = part
        .position(&open.feature)
        .expect("the feature of the open sketch is in the part, which does not change while it is open");
    let followed = AssemblyDocument::set_edited_sketch(&mut part, at, open.history.current());
    (part, followed)
}

/// The face, edge or vertex named `name` in `state`, as the trace names objects; none for another kind or a name the
/// state does not have.
fn traced_object(state: &State, name: &Name) -> Option<TraceObject> {
    match state.locate(name)? {
        Located::Face(f) => Some(TraceObject::from(f)),
        Located::Edge(e) => Some(TraceObject::from(e)),
        Located::Vertex(v) => Some(TraceObject::from(v)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use pm_features::{FeatureError, ParameterError};
    use pm_naming::Token;

    use super::*;
    use crate::{BugFile, BugId};

    /// A sink for parts that never fail with a bug.
    struct Unused;

    impl BugSink for Unused {
        fn write(&self, _file: BugFile) -> BugId {
            panic!("no bug in these tests")
        }
    }

    /// A step told apart by the index of the feature its failure names.
    fn step(index: usize) -> Step {
        Step {
            part: Part::new(Arc::new(Unused)),
            failure: Some(FeatureFailure {
                feature: index,
                feature_name: Name::numbered(None, Token::Extrude, 1),
                error: FeatureError::Parameter(ParameterError::LengthNotPositive { length: 0.0 }),
            }),
        }
    }

    /// The index the current step of `history` was made with.
    fn current(history: &History<Step>) -> usize {
        history.current().failure.as_ref().expect("made by step").feature
    }

    #[test]
    fn undo_and_redo_move_between_the_steps_and_refuse_at_the_ends() {
        let mut history = History::new(step(0));
        assert!(!history.undo() && !history.redo());
        history.push(step(1));
        history.push(step(2));
        assert!(history.undo());
        assert_eq!(current(&history), 1);
        assert!(history.undo());
        assert!(!history.undo(), "the first step");
        assert_eq!(current(&history), 0);
        assert!(history.redo() && history.redo());
        assert!(!history.redo(), "the last step");
        assert_eq!(current(&history), 2);
        // A new step after an undo drops the steps that were undone.
        assert!(history.undo());
        history.push(step(3));
        assert!(!history.can_redo());
        assert!(history.undo());
        assert_eq!(current(&history), 1);
    }

    #[test]
    fn the_oldest_step_goes_beyond_the_depth_of_the_history() {
        let mut history = History::new(step(0));
        let pushed = HISTORY_DEPTH + 3;
        for i in 1..=pushed {
            history.push(step(i));
        }
        assert_eq!(history.steps.len(), HISTORY_DEPTH + 1);
        assert_eq!(current(&history), pushed);
        let mut undone = 0;
        while history.undo() {
            undone += 1;
        }
        assert_eq!(undone, HISTORY_DEPTH);
        assert_eq!(current(&history), pushed - HISTORY_DEPTH, "the oldest step kept");
    }
}
