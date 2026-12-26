//! The assembly document of a session: its history of documents, the part edited in context, the exploded view shown
//! and the meshes sent per definition; and the requests of an assembly, from the wire to the document and back.
//!
//! A change of the assembly is a new document (a cheap clone) regenerated and pushed as a step of the history. While a
//! part is edited in context, the requests of a part act on its definition and every change of the part is a step of
//! the assembly's history, which undo and redo walk within the edit and across it once it ended.

use std::collections::BTreeMap;
use std::sync::Arc;

use super::{Document, History, SessionConfig, SessionState, Step, new_part};
use crate::appearance::{kernel_look, look_view};
use crate::errors::{ExplodeMissing, Refusal, error_view};
use crate::file::assembly::{AssemblyFileError, canonical, read_assembly, write_assembly};
use crate::file::{FileFormat, open_part, write_part};
use crate::form::{
    kernel_base_axis, kernel_layout, kernel_linear, kernel_plane, layout_view, wire_base_axis, wire_plane,
};
use crate::interference::{assembly_interference_view, assembly_region_view};
use crate::names::NameTable;
use crate::sketch::known;
use crate::translation::{TranslatedDocument, TranslationReport, translated, translated_assembly};
use crate::views::{ViewCache, mesh_quality};
use pm_analysis::MeshQuality;
use pm_assembly::{
    Alignment, Along, AssemblyDocument, AssemblyError, BaseGeometry, BomStructure, Built, ComponentSettings,
    ComponentState, Content, DefinitionId, ExplodeMotion, Incoming, Mate, MateCode, MateKind, MateReference,
    MateSettings, MateStatus, MirrorPlane, Moved, Occurrence, OccurrencePath, OccurrenceReference, OccurrenceSolid,
    Origin, Pose, Shown, Side, Source, Surroundings,
};
use pm_features::{AxisChoice as KernelAxisChoice, FeaturesReference, Need, Part, PatternLayout};
use pm_naming::{Name, Reference};
use pm_numerics::{Transform, Vec3};
use pm_protocol::assembly::{
    AlignmentView, AlongView, AssemblyRequest, AssemblyView, BaseGeometryView, BomRowView, BomStructureView,
    ComponentMirrorSpec, ComponentMirrorView, ComponentMotion, ComponentPatternLayout, ComponentPatternSpec,
    ComponentPatternView, ComponentSource, ComponentStateView, DefinitionFailureView, DefinitionKind, DefinitionMeshes,
    DefinitionView, ExplodeMotionView, ExplodeStepView, ExplodedViewView, InContextAround, InContextView,
    LibrarySource, MateKindCode, MateKindView, MateReferenceView, MateSpec, MateStatusView, MateView, MirrorPlaneSpec,
    MovedView, OccurrenceReferenceView, OccurrenceView, OriginView, PoseView, ShownBodyView, SideView,
};
use pm_protocol::feature::{AxisChoice, InstanceIndex};
use pm_protocol::interference::OccurrenceSolidView;
use pm_protocol::model::ViewKind;
use pm_protocol::part::ReplyBody;
use pm_protocol::{EnvelopeWriter, NameId};
use pm_sketch::{Followed, Sketch};

/// A step of the assembly's history: the document, and for a step made editing a part in context that definition
/// and its part with the failure of its regeneration up to its rollback marker; for an update of in-context values what
/// it could not bring up to date.
#[derive(Clone)]
struct AssemblyStep {
    document: AssemblyDocument,
    edited: Option<(DefinitionId, Step)>,
    lost: Vec<AssemblyError>,
}

/// A part edited in context.
///
/// Invariant: the last `made` steps of the history up to the current one were made editing `definition`; with none
/// made, `start` is the part as the current step holds it. Established by the request that starts the edit and kept
/// by [`AssemblyState::push_edited`], [`AssemblyState::undo`] and [`AssemblyState::redo`].
#[derive(Clone)]
pub(super) struct InContext {
    path: OccurrencePath,
    definition: DefinitionId,
    start: Step,
    made: usize,
}

/// What the UI holds of the meshes of a definition: the build they show, at which quality, and the view's cache.
#[derive(Clone)]
struct Sent {
    built: Arc<Built>,
    quality: MeshQuality,
    cache: ViewCache,
}

/// The assembly of a session.
///
/// Invariants: every document of the history is regenerated; `exploded` names an exploded view of the current root or
/// none; `dragging` is the current document moved by the frames of a drag, its parts built, or none outside a drag.
/// Established by [`AssemblyState::new`] and kept by every request.
///
/// # Cost
/// A clone is O(1): the history, the meshes sent and the document of a drag are shared.
#[derive(Clone)]
pub(super) struct AssemblyState {
    history: History<AssemblyStep>,
    editing: Option<InContext>,
    exploded: Option<Name>,
    sent: Arc<BTreeMap<DefinitionId, Sent>>,
    dragging: Option<AssemblyDocument>,
}

impl AssemblyState {
    /// The state of an assembly that was just regenerated, without an edit in context.
    fn new(document: AssemblyDocument) -> AssemblyState {
        AssemblyState {
            history: History::new(AssemblyStep {
                document,
                edited: None,
                lost: Vec::new(),
            }),
            editing: None,
            exploded: None,
            sent: Arc::default(),
            dragging: None,
        }
    }

    /// The current document.
    fn document(&self) -> &AssemblyDocument {
        &self.history.current().document
    }

    /// The current document with `part` in the definition `definition`, not regenerated.
    ///
    /// # Preconditions
    /// `definition` is a part of the document.
    fn with_part(&self, definition: DefinitionId, part: Part) -> AssemblyDocument {
        let mut document = self.document().clone();
        document
            .set_part(definition, part)
            .expect("the definition is a part of the document");
        document
    }

    /// The part edited in context, if one is.
    pub(super) fn editing(&self) -> Option<&InContext> {
        self.editing.as_ref()
    }

    /// The applied step of the part edited in context; none outside an edit.
    pub(super) fn edited_step(&self) -> Option<Step> {
        let editing = self.editing.as_ref()?;
        Some(match editing.made {
            0 => editing.start.clone(),
            _ => {
                let (_, step) = self
                    .history
                    .current()
                    .edited
                    .as_ref()
                    .expect("a step made in the edit holds its part");
                step.clone()
            }
        })
    }

    /// The exploded view the assembly is drawn in; none while a part is edited in context: what the part takes from the
    /// components around it lies where they are assembled, and so they are drawn there.
    fn exploded_shown(&self) -> Option<&Name> {
        self.exploded.as_ref().filter(|_| self.editing.is_none())
    }

    /// The assembly around the part edited in context, if one is.
    ///
    /// # Cost
    /// That of [`Surroundings::new`].
    pub(super) fn surroundings(&self) -> Option<Surroundings> {
        let editing = self.editing.as_ref()?;
        let around = Surroundings::new(self.document(), &editing.path);
        Some(around.expect("the assembly does not change while the part of the occurrence is edited"))
    }

    /// Makes `step` the applied part of the edit: the current document with that part in its definition, regenerated,
    /// as a new step of the history. After an edit of a sketch of the part with `sketch`: the sketch as it was edited
    /// and what its derivations follow around, which the document records ([`AssemblyDocument::follow`]).
    ///
    /// # Preconditions
    /// A part is edited in context.
    pub(super) fn push_edited(&mut self, step: Step, sketch: Option<(&Sketch, &[Followed])>) {
        let editing = self.editing.as_ref().expect("a part is edited in context");
        let definition = editing.definition;
        let mut document = self.with_part(definition, step.part.clone());
        if let Some((sketch, followed)) = sketch {
            document.follow(definition, sketch, followed, &editing.path);
        }
        document.regenerate();
        self.history.push(AssemblyStep {
            document,
            edited: Some((definition, step)),
            lost: Vec::new(),
        });
        self.editing.as_mut().expect("a part is edited in context").made += 1;
    }

    /// Pushes a regenerated document made outside an edit in context, with what an update of in-context values could
    /// not bring up to date; a drag that was not ended is dropped.
    fn push(&mut self, document: AssemblyDocument, lost: Vec<AssemblyError>) {
        self.history.push(AssemblyStep {
            document,
            edited: None,
            lost,
        });
        self.dragging = None;
        self.keep_exploded();
    }

    /// Pushes a regenerated document whose part `definition` changed in the edit in context, with its part step, and
    /// with what an update of in-context values could not bring up to date.
    fn push_in_edit(&mut self, document: AssemblyDocument, definition: DefinitionId, lost: Vec<AssemblyError>) {
        let mut part = document
            .definition(definition)
            .part()
            .expect("the definition edited in context is a part")
            .clone();
        let failure = part.update().err();
        let editing = self.editing.as_mut().expect("a part is edited in context");
        self.history.push(AssemblyStep {
            document,
            edited: Some((definition, Step { part, failure })),
            lost,
        });
        editing.made += 1;
    }

    /// Drops the exploded view shown if the current root has it no longer.
    fn keep_exploded(&mut self) {
        let root = self.history.current().document.root_assembly();
        if self
            .exploded
            .as_ref()
            .is_some_and(|view| !root.explodes().iter().any(|v| v.name == *view))
        {
            self.exploded = None;
        }
    }

    /// Whether undo can go back: in an edit in context, to the step before one made in it.
    pub(super) fn can_undo(&self) -> bool {
        match &self.editing {
            Some(editing) => editing.made > 0 && self.history.can_undo(),
            None => self.history.can_undo(),
        }
    }

    /// Whether redo can go forward: in an edit in context, to a step made editing the same definition.
    pub(super) fn can_redo(&self) -> bool {
        match &self.editing {
            Some(editing) => self
                .history
                .next()
                .is_some_and(|next| next.edited.as_ref().is_some_and(|(d, _)| *d == editing.definition)),
            None => self.history.can_redo(),
        }
    }

    /// Goes back one step; false, and nothing changes, if [`AssemblyState::can_undo`] is false.
    pub(super) fn undo(&mut self) -> bool {
        let can = self.can_undo();
        if can {
            self.dragging = None;
            self.history.undo();
            if let Some(editing) = &mut self.editing {
                editing.made -= 1;
            }
            self.keep_exploded();
        }
        can
    }

    /// Goes forward one step; false, and nothing changes, if [`AssemblyState::can_redo`] is false.
    pub(super) fn redo(&mut self) -> bool {
        let can = self.can_redo();
        if can {
            self.dragging = None;
            self.history.redo();
            if let Some(editing) = &mut self.editing {
                editing.made += 1;
            }
            self.keep_exploded();
        }
        can
    }
}

impl SessionState {
    /// Carries out a request of an assembly.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `AssemblyOpen` for a request of an assembly while the session holds a part, with
    /// `InContextClosed` for a change of the assembly while a part is edited in context, with `InContextOpen` for a
    /// request of the edit outside one; [`Refusal::Assembly`] for an edit the document refuses; those of reading a
    /// file and of the names and numbers of the request.
    pub(super) fn assembly_request(
        &mut self,
        request: &AssemblyRequest,
        config: &SessionConfig,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        match request {
            AssemblyRequest::NewAssembly { label, quality } => {
                let quality = mesh_quality(*quality)?;
                let mut document = AssemblyDocument::new(label.clone());
                document.regenerate();
                self.open_assembly(document);
                Ok(self.assembly_body(quality, writer))
            }
            AssemblyRequest::OpenAssembly { content, quality } => {
                let quality = mesh_quality(*quality)?;
                let (document, report) = match FileFormat::of(content) {
                    Some(FileFormat::Earlier) => {
                        let (document, report) = translated_assembly(content, config.sink.clone())?;
                        (document, Some(report))
                    }
                    Some(FileFormat::Part | FileFormat::Assembly) | None => {
                        let mut document = read_assembly(content, self.fonts.as_ref(), config.sink.clone())?;
                        document.regenerate();
                        (document, None)
                    }
                };
                self.open_assembly(document);
                let reply = self.assembly_body(quality, writer);
                Ok(self.reported(reply, report.as_ref(), false))
            }
            AssemblyRequest::SaveAssembly => {
                let assembly = self.assembly()?;
                let content = match assembly.editing() {
                    Some(editing) => write_assembly(&assembly.with_part(editing.definition, self.drawn_part())),
                    None => write_assembly(assembly.document()),
                };
                Ok(ReplyBody::AssemblyFile { content })
            }
            AssemblyRequest::InsertComponent { source, at, quality } => {
                let (incoming, report) = self.incoming(source, config)?;
                let reply = self.change(*quality, writer, |document, _| {
                    document
                        .insert_component(incoming, Pose::translation(Vec3::from(*at)), &canonical)
                        .map(|_| ())
                        .map_err(Refusal::Assembly)
                })?;
                Ok(self.reported(reply, report.as_ref(), false))
            }
            AssemblyRequest::NewComponent { label, at, quality } => {
                let quality = mesh_quality(*quality)?;
                let mut document = self.unedited()?.clone();
                let incoming = Incoming::Part {
                    part: Box::new(new_part(config)),
                    label: label.clone(),
                    source: None,
                };
                let name = document
                    .insert_component(incoming, Pose::translation(Vec3::from(*at)), &canonical)
                    .map_err(Refusal::Assembly)?;
                let fixed = ComponentSettings {
                    fixed: Some(true),
                    ..ComponentSettings::default()
                };
                document.set_component(&name, fixed).map_err(Refusal::Assembly)?;
                document.regenerate();
                self.assembly_mut()?.push(document, Vec::new());
                self.edit_in_context(OccurrencePath::top(name))?;
                Ok(self.in_context_body(quality, writer))
            }
            AssemblyRequest::MakeIndependent { component, quality } => {
                let name = known(*component, &self.names)?;
                self.change(*quality, writer, |document, _| {
                    document.make_independent(&name).map(|_| ()).map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::SetComponent {
                component,
                fixed,
                suppressed,
                hidden,
                look,
                quality,
            } => {
                let name = known(*component, &self.names)?;
                let appearance = match look {
                    Some(change) => Some(match &change.look {
                        Some(view) => {
                            let look = kernel_look(view);
                            look.check().map_err(Refusal::Look)?;
                            Some(look)
                        }
                        None => None,
                    }),
                    None => None,
                };
                let settings = ComponentSettings {
                    fixed: *fixed,
                    suppressed: *suppressed,
                    hidden: *hidden,
                    appearance,
                };
                self.change(*quality, writer, |document, _| {
                    document.set_component(&name, settings).map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::DeleteComponents {
                components,
                with_mates,
                quality,
            } => {
                let names = components
                    .iter()
                    .map(|&id| known(id, &self.names))
                    .collect::<Result<Vec<_>, _>>()?;
                self.change(*quality, writer, |document, _| {
                    document
                        .delete_components(&names, *with_mates)
                        .map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::ReplaceDefinition {
                component,
                source,
                quality,
            } => {
                let name = known(*component, &self.names)?;
                let (incoming, report) = self.incoming(source, config)?;
                let reply = self.change(*quality, writer, |document, _| {
                    document
                        .replace_definition(&name, incoming, &canonical)
                        .map(|_| ())
                        .map_err(Refusal::Assembly)
                })?;
                Ok(self.reported(reply, report.as_ref(), false))
            }
            AssemblyRequest::MoveComponent {
                component,
                motion,
                quality,
            } => {
                let name = known(*component, &self.names)?;
                let motion = Pose::new(component_motion(motion)?);
                self.change(*quality, writer, |document, _| {
                    let pose = document.component(&name).map_err(Refusal::Assembly)?.pose;
                    document
                        .move_by_mates(&name, pose.then(&motion))
                        .map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::AddComponentPattern { spec, quality } => {
                self.change(*quality, writer, |document, names| {
                    let (seeds, layout, carriers, skipped) = kernel_pattern(spec, document, names)?;
                    document
                        .add_pattern(seeds, layout, carriers, skipped)
                        .map(|_| ())
                        .map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::EditComponentPattern { pattern, spec, quality } => {
                let pattern = known(*pattern, &self.names)?;
                self.change(*quality, writer, |document, names| {
                    let (seeds, layout, carriers, skipped) = kernel_pattern(spec, document, names)?;
                    document
                        .edit_pattern(&pattern, seeds, layout, carriers, skipped)
                        .map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::AddComponentMirror { spec, quality } => {
                self.change(*quality, writer, |document, names| {
                    let (seeds, plane) = kernel_mirror(spec, document, names)?;
                    document.add_mirror(seeds, plane).map(|_| ()).map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::EditComponentMirror { mirror, spec, quality } => {
                let mirror = known(*mirror, &self.names)?;
                self.change(*quality, writer, |document, names| {
                    let (seeds, plane) = kernel_mirror(spec, document, names)?;
                    document.edit_mirror(&mirror, seeds, plane).map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::DeleteAssemblyObject { name, quality } => {
                let name = known(*name, &self.names)?;
                self.change(*quality, writer, |document, _| {
                    document.delete_object(&name).map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::AddExplodedView { quality } => self.change(*quality, writer, |document, _| {
                document.add_exploded_view();
                Ok(())
            }),
            AssemblyRequest::EditExplodeStep {
                view,
                step,
                moved,
                motion,
                quality,
            } => {
                let view = known(*view, &self.names)?;
                let step = step.map(|id| known(id, &self.names)).transpose()?;
                let moved = moved
                    .iter()
                    .map(|m| kernel_moved(m, &self.names))
                    .collect::<Result<Vec<_>, _>>()?;
                let motion = kernel_explode_motion(motion);
                self.change(*quality, writer, |document, _| {
                    document
                        .set_explode_step(&view, step.as_ref(), moved, motion)
                        .map(|_| ())
                        .map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::ShowExploded { view, quality } => {
                let quality = mesh_quality(*quality)?;
                let view = view.map(|id| known(id, &self.names)).transpose()?;
                let assembly = self.assembly_mut()?;
                if let Some(view) = &view
                    && !assembly
                        .document()
                        .root_assembly()
                        .explodes()
                        .iter()
                        .any(|v| v.name == *view)
                {
                    return Err(Refusal::Assembly(AssemblyError::UnknownName { name: view.clone() }));
                }
                assembly.exploded = view;
                Ok(self.assembly_body(quality, writer))
            }
            AssemblyRequest::Bom { structure } => {
                let structure = match structure {
                    BomStructureView::TopLevel => BomStructure::TopLevel,
                    BomStructureView::PartsOnly => BomStructure::PartsOnly,
                    BomStructureView::Indented => BomStructure::Indented,
                };
                let rows = self
                    .assembly()?
                    .document()
                    .bom(structure)
                    .into_iter()
                    .map(|row| BomRowView {
                        level: row.level,
                        definition: row.definition.0,
                        quantity: row.quantity,
                        volume: row.volume,
                    })
                    .collect();
                Ok(ReplyBody::Bom { rows })
            }
            AssemblyRequest::Interference { scope, options } => {
                let scope = scope
                    .iter()
                    .map(|path| occurrence_path(path, &self.names))
                    .collect::<Result<Vec<_>, _>>()?;
                // A clone of the document (a few reference counts), so that the cache and the names can change
                // beside it.
                let document = self.assembly()?.document().clone();
                let cache = Arc::make_mut(&mut self.interference);
                let interference = assembly_interference_view(&document, &scope, *options, cache, &mut self.names)?;
                Ok(ReplyBody::AssemblyInterference { interference })
            }
            AssemblyRequest::InterferenceRegion { a, b, quality } => {
                let quality = mesh_quality(*quality)?;
                let (a, b) = (occurrence_solid(a, &self.names)?, occurrence_solid(b, &self.names)?);
                let region = assembly_region_view(self.assembly()?.document(), (&a, &b), quality, writer)?;
                Ok(ReplyBody::InterferenceRegion { region })
            }
            AssemblyRequest::EditInContext { path, quality } => {
                let quality = mesh_quality(*quality)?;
                let path = occurrence_path(path, &self.names)?;
                self.edit_in_context(path)?;
                Ok(self.in_context_body(quality, writer))
            }
            AssemblyRequest::ExitInContext { quality } => {
                let quality = mesh_quality(*quality)?;
                self.closed()?;
                let assembly = self.assembly_mut()?;
                if assembly.editing.take().is_none() {
                    return Err(Refusal::WrongState("InContextOpen"));
                }
                Ok(self.assembly_body(quality, writer))
            }
            AssemblyRequest::AddInContextPlane { source, quality } => {
                let quality = mesh_quality(*quality)?;
                self.closed()?;
                let assembly = self.assembly()?;
                let editing = assembly.editing.as_ref().ok_or(Refusal::WrongState("InContextOpen"))?;
                let (path, definition) = (editing.path.clone(), editing.definition);
                let mut document = assembly.document().clone();
                let source = occurrence_reference(source, &document, &self.names)?;
                document
                    .add_in_context_plane(&path, &source)
                    .map_err(Refusal::Assembly)?;
                document.regenerate();
                self.assembly_mut()?.push_in_edit(document, definition, Vec::new());
                Ok(self.in_context_body(quality, writer))
            }
            AssemblyRequest::UpdateInContext { definition, quality } => {
                let quality = mesh_quality(*quality)?;
                self.closed()?;
                let definition = DefinitionId(*definition);
                let assembly = self.assembly()?;
                let mut document = assembly.document().clone();
                let editing = assembly.editing.as_ref().map(|e| e.definition);
                if editing.is_some_and(|edited| edited != definition) {
                    return Err(Refusal::WrongState("InContextClosed"));
                }
                let lost = document.update_in_context(definition).map_err(Refusal::Assembly)?;
                document.regenerate();
                let assembly = self.assembly_mut()?;
                match editing {
                    Some(edited) => {
                        assembly.push_in_edit(document, edited, lost);
                        Ok(self.in_context_body(quality, writer))
                    }
                    None => {
                        assembly.push(document, lost);
                        Ok(self.assembly_body(quality, writer))
                    }
                }
            }
            AssemblyRequest::UpdateFromLibrary {
                definition,
                content,
                hash,
                quality,
            } => {
                let library = self
                    .assembly()?
                    .document()
                    .find(DefinitionId(*definition))
                    .and_then(|d| d.source.as_ref())
                    .map(|s| s.library.clone())
                    .ok_or(Refusal::Assembly(AssemblyError::DefinitionMissing {
                        definition: DefinitionId(*definition),
                    }))?;
                let source = kernel_source(&LibrarySource {
                    library,
                    hash: hash.clone(),
                })?;
                let (incoming, report) = self.incoming_file(content, String::new(), None, config)?;
                let reply = self.change(*quality, writer, |document, _| {
                    document
                        .update_from_library(DefinitionId(*definition), incoming, source, &canonical)
                        .map_err(Refusal::Assembly)
                })?;
                Ok(self.reported(reply, report.as_ref(), false))
            }
            AssemblyRequest::AddMate { spec, quality } => self.change(*quality, writer, |document, names| {
                let settings = kernel_mate(spec, document, names)?;
                document.add_mate(settings).map(|_| ()).map_err(Refusal::Assembly)
            }),
            AssemblyRequest::EditMate { mate, spec, quality } => {
                let mate = known(*mate, &self.names)?;
                self.change(*quality, writer, |document, names| {
                    let settings = kernel_mate(spec, document, names)?;
                    document.edit_mate(&mate, settings).map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::DeleteMates { mates, quality } => {
                let mates = mates
                    .iter()
                    .map(|&id| known(id, &self.names))
                    .collect::<Result<Vec<_>, _>>()?;
                self.change(*quality, writer, |document, _| {
                    document.delete_mates(&mates).map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::SuppressMate {
                mate,
                suppressed,
                quality,
            } => {
                let mate = known(*mate, &self.names)?;
                self.change(*quality, writer, |document, _| {
                    document.suppress_mate(&mate, *suppressed).map_err(Refusal::Assembly)
                })
            }
            AssemblyRequest::PreviewMate { mate, spec } => {
                let mate = mate.map(|id| known(id, &self.names)).transpose()?;
                let mut document = self.unedited()?.clone();
                let settings = kernel_mate(spec, &document, &self.names)?;
                match &mate {
                    Some(mate) => document.edit_mate(mate, settings),
                    None => document.add_mate(settings).map(|_| ()),
                }
                .map_err(Refusal::Assembly)?;
                document.regenerate();
                Ok(placed(&document, &mut self.names))
            }
            AssemblyRequest::MateKinds { a, b } => {
                let document = self.unedited()?;
                let a = kernel_mate_reference(a, document, &self.names)?;
                let b = kernel_mate_reference(b, document, &self.names)?;
                let kinds = document.mate_kinds(&a, &b).map_err(Refusal::Assembly)?;
                Ok(ReplyBody::MateKinds {
                    kinds: kinds.kinds.into_iter().map(mate_code_view).collect(),
                    first: mate_code_view(kinds.first),
                })
            }
            AssemblyRequest::Drag {
                path,
                grab,
                origin,
                direction,
            } => {
                let path = occurrence_path(path, &self.names)?;
                let direction = Vec3::from(*direction)
                    .normalized()
                    .ok_or_else(|| Refusal::BadRequest("a ray of direction zero".to_string()))?;
                let mut document = match &self.assembly()?.dragging {
                    Some(dragged) => dragged.clone(),
                    None => self.unedited()?.clone(),
                };
                // The grabbed point in the coordinates of the root's component, and where it is now in the root.
                let component = document.component(path.first()).map_err(Refusal::Assembly)?.pose;
                let whole = OccurrenceReference {
                    path: path.clone(),
                    reference: None,
                };
                let occurrence = document.resolve(&whole, Need::One).map_err(Refusal::Assembly)?.pose;
                let at = occurrence.apply_point(Vec3::from(*grab));
                let target = at.nearest_on_line(Vec3::from(*origin), direction);
                document
                    .drag(path.first(), component.inverse().apply_point(at), target)
                    .map_err(Refusal::Assembly)?;
                let reply = placed(&document, &mut self.names);
                self.assembly_mut()?.dragging = Some(document);
                Ok(reply)
            }
            AssemblyRequest::EndDrag { quality } => {
                let quality = mesh_quality(*quality)?;
                self.unedited()?;
                let assembly = self.assembly_mut()?;
                if let Some(mut document) = assembly.dragging.take() {
                    document.regenerate();
                    assembly.push(document, Vec::new());
                }
                Ok(self.assembly_body(quality, writer))
            }
            AssemblyRequest::ExportDefinition { definition } => {
                let document = self.assembly()?.document();
                let id = DefinitionId(*definition);
                let found = document
                    .find(id)
                    .ok_or(Refusal::Assembly(AssemblyError::DefinitionMissing { definition: id }))?;
                match &found.content {
                    Content::Part(part) => Ok(ReplyBody::DefinitionFile {
                        content: write_part(part),
                        assembly: false,
                    }),
                    Content::Assembly(_) => Ok(ReplyBody::DefinitionFile {
                        content: write_assembly(&document.extract(id)),
                        assembly: true,
                    }),
                    Content::Mirror { .. } => Err(Refusal::Assembly(AssemblyError::ContentKind { definition: id })),
                }
            }
        }
    }

    /// Replaces the session's document by the regenerated assembly `document`.
    fn open_assembly(&mut self, document: AssemblyDocument) {
        self.sketch = None;
        self.subd = None;
        self.previewed = None;
        self.document = Document::Assembly(Box::new(AssemblyState::new(document)));
    }

    /// The session's assembly.
    ///
    /// # Errors
    /// [`Refusal::WrongState`] with `AssemblyOpen` while the session holds a part.
    fn assembly(&self) -> Result<&AssemblyState, Refusal> {
        match &self.document {
            Document::Assembly(assembly) => Ok(assembly),
            Document::Part(_) => Err(Refusal::WrongState("AssemblyOpen")),
        }
    }

    /// The session's assembly, to change.
    ///
    /// # Errors
    /// As [`SessionState::assembly`].
    fn assembly_mut(&mut self) -> Result<&mut AssemblyState, Refusal> {
        match &mut self.document {
            Document::Assembly(assembly) => Ok(assembly),
            Document::Part(_) => Err(Refusal::WrongState("AssemblyOpen")),
        }
    }

    /// The current document, which a change of the assembly starts from.
    ///
    /// # Errors
    /// As [`SessionState::assembly`]; [`Refusal::WrongState`] with `InContextClosed` while a part is edited in
    /// context.
    fn unedited(&self) -> Result<&AssemblyDocument, Refusal> {
        let assembly = self.assembly()?;
        if assembly.editing.is_some() {
            return Err(Refusal::WrongState("InContextClosed"));
        }
        Ok(assembly.document())
    }

    /// Applies `change` to a copy of the current document, regenerates it, makes it a step of the history and
    /// replies with the assembly at `quality`.
    ///
    /// # Errors
    /// Those of [`SessionState::unedited`], of the quality, and of `change`.
    fn change(
        &mut self,
        quality: Option<pm_protocol::model::MeshQualityView>,
        writer: &mut EnvelopeWriter,
        change: impl FnOnce(&mut AssemblyDocument, &NameTable) -> Result<(), Refusal>,
    ) -> Result<ReplyBody, Refusal> {
        let quality = mesh_quality(quality)?;
        let mut document = self.unedited()?.clone();
        change(&mut document, &self.names)?;
        document.regenerate();
        self.assembly_mut()?.push(document, Vec::new());
        Ok(self.assembly_body(quality, writer))
    }

    /// Starts editing the part at the end of `path` in context. The part's own views (main, preview, base) start anew, so
    /// that the first reply of the edit resets them in the UI.
    ///
    /// # Errors
    /// Those of [`SessionState::unedited`]; [`Refusal::Assembly`] if the path does not end in a part.
    fn edit_in_context(&mut self, path: OccurrencePath) -> Result<(), Refusal> {
        let document = self.unedited()?;
        let (definition, _) = document.part_occurrence(&path).map_err(Refusal::Assembly)?;
        let mut part = document
            .definition(definition)
            .part()
            .expect("a part occurrence places a part")
            .clone();
        let failure = part.update().err();
        self.assembly_mut()?.editing = Some(InContext {
            path,
            definition,
            start: Step { part, failure },
            made: 0,
        });
        // The part's own views begin afresh with each edit: the UI shows none of them outside an edit.
        self.main = ViewCache::new(ViewKind::Main);
        self.preview = ViewCache::new(ViewKind::Preview);
        self.base = ViewCache::new(ViewKind::Base);
        Ok(())
    }

    /// The definition a request brings, and for a file of the earlier application the report of its translation.
    ///
    /// # Errors
    /// Those of reading the file; [`Refusal::BadRequest`] for a hash that is no 16 hexadecimal digits.
    fn incoming(
        &self,
        source: &ComponentSource,
        config: &SessionConfig,
    ) -> Result<(Incoming, Option<TranslationReport>), Refusal> {
        match source {
            ComponentSource::File {
                content,
                label,
                library,
            } => {
                let source = library.as_ref().map(kernel_source).transpose()?;
                self.incoming_file(content, label.clone(), source, config)
            }
            ComponentSource::Existing { definition } => Ok((Incoming::Existing(DefinitionId(*definition)), None)),
        }
    }

    /// The definition a part or an assembly file brings, labelled `label` (an assembly keeps its root's label) and
    /// taken from `source`: of a file of this kernel as it reads it, of a located file of the earlier application its
    /// translation, with the report of where that ended (the stops of a part under `label`).
    ///
    /// # Errors
    /// [`Refusal::AssemblyFile`] with [`AssemblyFileError::Format`] for content that is neither; those of reading
    /// or translating the file.
    fn incoming_file(
        &self,
        content: &str,
        label: String,
        source: Option<Source>,
        config: &SessionConfig,
    ) -> Result<(Incoming, Option<TranslationReport>), Refusal> {
        /// The assembly `document` taken from `source` as what a request brings.
        fn sourced(mut document: AssemblyDocument, source: Option<Source>) -> Result<Incoming, Refusal> {
            let root = document.root();
            document.set_source(root, source).map_err(Refusal::Assembly)?;
            Ok(Incoming::Document(document))
        }
        match FileFormat::of(content) {
            Some(FileFormat::Part) => {
                let part = open_part(content, self.fonts.as_ref(), config.sink.clone())?;
                let incoming = Incoming::Part {
                    part: Box::new(part),
                    label,
                    source,
                };
                Ok((incoming, None))
            }
            Some(FileFormat::Assembly) => {
                let document = read_assembly(content, self.fonts.as_ref(), config.sink.clone())?;
                Ok((sourced(document, source)?, None))
            }
            Some(FileFormat::Earlier) => {
                let (document, mut report) = translated(content, config.sink.clone())?;
                let incoming = match document {
                    TranslatedDocument::Part(part) => {
                        for (part, _) in &mut report.stops {
                            *part = Some(label.clone());
                        }
                        Incoming::Part { part, label, source }
                    }
                    TranslatedDocument::Assembly(document) => sourced(document, source)?,
                };
                Ok((incoming, Some(report)))
            }
            None => Err(Refusal::AssemblyFile(AssemblyFileError::Format)),
        }
    }

    /// The reply of a change of the assembly: the assembly and the meshes of definitions that changed, at `quality`.
    pub(super) fn assembly_body(&mut self, quality: MeshQuality, writer: &mut EnvelopeWriter) -> ReplyBody {
        let meshes = self.definition_meshes(quality, writer);
        ReplyBody::Assembly {
            assembly: Box::new(self.assembly_view()),
            meshes,
            translated: None,
        }
    }

    /// The reply in an edit in context: the assembly, its meshes, the part and its main view, at `quality`.
    fn in_context_body(&mut self, quality: MeshQuality, writer: &mut EnvelopeWriter) -> ReplyBody {
        let views = vec![self.main_view(quality, writer)];
        ReplyBody::Part {
            part: self.part_view(),
            views,
            around: self.around(quality, writer),
            translated: None,
        }
    }

    /// The assembly around the part edited in context, with the meshes of the definitions whose build or quality
    /// changed since they were sent; none outside an edit in context, where a part reply is that of a part document.
    ///
    /// # Cost
    /// That of [`Self::definition_meshes`] and the assembly view: O(definitions + occurrences) besides the meshes.
    pub(super) fn around(&mut self, quality: MeshQuality, writer: &mut EnvelopeWriter) -> Option<Box<InContextAround>> {
        match &self.document {
            Document::Assembly(assembly) if assembly.editing.is_some() => {}
            _ => return None,
        }
        let meshes = self.definition_meshes(quality, writer);
        Some(Box::new(InContextAround {
            assembly: self.assembly_view(),
            meshes,
        }))
    }

    /// The changes of the meshes of every definition whose build or quality differs from what the UI holds; what the
    /// UI holds of a definition the document no longer has is forgotten.
    ///
    /// # Cost
    /// The update of the view of each changed definition ([`ViewCache::update`]); O(definitions) for the others.
    fn definition_meshes(&mut self, quality: MeshQuality, writer: &mut EnvelopeWriter) -> Vec<DefinitionMeshes> {
        let Document::Assembly(assembly) = &mut self.document else {
            panic!("the meshes of definitions are sent for an assembly");
        };
        let document = &assembly.history.current().document;
        let sent = Arc::make_mut(&mut assembly.sent);
        sent.retain(|id, _| document.find(*id).is_some());
        let mut meshes = Vec::new();
        for (id, definition) in document.definitions() {
            let Some(built) = document.built(id) else {
                continue;
            };
            let held = sent.get(&id);
            // A quality is positive and finite, so `==` meets no NaN and no zero of either sign.
            if held.is_some_and(|held| Arc::ptr_eq(&held.built, built) && held.quality == quality) {
                continue;
            }
            let part: Option<&Part> = match definition.content {
                Content::Part(_) => definition.part(),
                Content::Mirror { of } => document.definition(of).part(),
                Content::Assembly(_) => None,
            };
            let Some(part) = part else {
                continue;
            };
            // Only the bodies are shown in an assembly: the sketches, planes and points of a part are its own.
            let hidden: Vec<&Name> = match definition.content {
                Content::Part(_) => part.features().iter().map(|f| f.name()).collect(),
                Content::Mirror { .. } | Content::Assembly(_) => Vec::new(),
            };
            let mut cache = held.map_or_else(|| ViewCache::new(ViewKind::Main), |held| held.cache.clone());
            let view = cache.update(
                &built.state,
                &hidden,
                part.appearance(),
                quality,
                &mut self.names,
                writer,
            );
            sent.insert(
                id,
                Sent {
                    built: built.clone(),
                    quality,
                    cache,
                },
            );
            meshes.push(DefinitionMeshes { definition: id.0, view });
        }
        meshes
    }

    /// The assembly as the tree and the views show it.
    ///
    /// # Preconditions
    /// The session holds an assembly.
    ///
    /// # Cost
    /// The occurrences of the root ([`AssemblyDocument::occurrences`]) and, with an exploded view shown, its poses
    /// ([`AssemblyDocument::shown`]); a resolution per in-context link.
    fn assembly_view(&mut self) -> AssemblyView {
        let Document::Assembly(assembly) = &self.document else {
            panic!("the view of an assembly is made of an assembly");
        };
        let names = &mut self.names;
        let document = assembly.document();
        let root = document.root_assembly();
        let mut problems = Vec::new();
        let definitions = document
            .definitions()
            .map(|(id, definition)| DefinitionView {
                id: id.0,
                label: definition.label.clone(),
                kind: match definition.content {
                    Content::Part(_) => DefinitionKind::Part,
                    Content::Assembly(_) => DefinitionKind::Assembly,
                    Content::Mirror { of } => DefinitionKind::Mirror { of: of.0 },
                },
                source: definition.source.as_ref().map(|s| LibrarySource {
                    library: s.library.clone(),
                    hash: format!("{:016x}", s.hash),
                }),
                failure: document
                    .built(id)
                    .and_then(|b| b.failure.as_ref())
                    .map(|failure| DefinitionFailureView {
                        feature: match failure {
                            pm_assembly::BuildFailure::Feature(f) => Some(names.id(&f.feature_name)),
                            pm_assembly::BuildFailure::Image(_) => None,
                        },
                        error: error_view(failure, names),
                    }),
            })
            .collect();
        let occurrences = document.occurrences();
        problems.extend(occurrences.problems.iter().map(|p| error_view(p, names)));
        let exploded = match assembly.exploded_shown() {
            Some(view) => match document.shown(view) {
                Ok(exploded) => {
                    for (step, moved) in &exploded.missing {
                        problems.push(error_view(&ExplodeMissing { step, moved }, names));
                    }
                    Some(exploded.shown)
                }
                Err(error) => {
                    problems.push(error_view(&error, names));
                    None
                }
            },
            None => None,
        };
        let mut shown = exploded.iter().flatten();
        let placed: Vec<(&Occurrence, Option<&Shown>)> = occurrences
            .list
            .iter()
            .map(|occurrence| {
                let at = match occurrence.suppressed {
                    true => None,
                    false => exploded.as_ref().map(|_| {
                        let at = shown
                            .next()
                            .expect("an exploded view shows every occurrence not suppressed");
                        debug_assert!(at.path == occurrence.path);
                        at
                    }),
                };
                (occurrence, at)
            })
            .collect();
        // While a part is edited in context, every pose is in the frame of the occurrence it is edited from, the
        // frame of the part's own view.
        let frame = assembly.editing.as_ref().map(|editing| {
            placed
                .iter()
                .find(|(occurrence, _)| occurrence.path == editing.path)
                .map_or(Pose::IDENTITY, |(occurrence, at)| {
                    at.map_or(&occurrence.pose, |s| &s.pose).inverse()
                })
        });
        let states = occurrence_states(document, &occurrences.list);
        let occurrence_views = placed
            .iter()
            .zip(states)
            .map(|((occurrence, at), state)| occurrence_view(occurrence, *at, frame.as_ref(), state, names))
            .collect();
        // A source that no longer resolves is a problem as long as it is lost, also one the update that made this step
        // told of; the others it told of are problems of the step.
        for lost in document.lost_links().iter().chain(&assembly.history.current().lost) {
            let problem = error_view(lost, names);
            if !problems.contains(&problem) {
                problems.push(problem);
            }
        }
        AssemblyView {
            root: document.root().0,
            definitions,
            occurrences: occurrence_views,
            patterns: root
                .patterns()
                .iter()
                .map(|p| ComponentPatternView {
                    name: names.id(&p.name),
                    spec: pattern_spec(p, names),
                })
                .collect(),
            mirrors: root
                .mirrors()
                .iter()
                .map(|m| ComponentMirrorView {
                    name: names.id(&m.name),
                    spec: ComponentMirrorSpec {
                        seeds: names.ids(&m.seeds),
                        plane: match &m.plane {
                            MirrorPlane::Base(plane) => pm_protocol::assembly::MirrorPlaneSpec::Base {
                                plane: wire_plane(*plane),
                            },
                            MirrorPlane::On(on) => MirrorPlaneSpec::On {
                                source: OccurrenceReferenceView {
                                    path: names.ids(on.path.names()),
                                    reference: on.reference.as_ref().map(|r| names.id(r.name())),
                                },
                            },
                        },
                    },
                })
                .collect(),
            mates: mate_views(document, names),
            explodes: root
                .explodes()
                .iter()
                .map(|v| ExplodedViewView {
                    name: names.id(&v.name),
                    steps: v
                        .steps
                        .iter()
                        .map(|s| ExplodeStepView {
                            name: names.id(&s.name),
                            moved: s
                                .moved
                                .iter()
                                .map(|m| MovedView {
                                    path: names.ids(m.path.names()),
                                    body: m.body.as_ref().map(|b| names.id(b)),
                                })
                                .collect(),
                            motion: explode_motion_view(&s.motion),
                        })
                        .collect(),
                })
                .collect(),
            exploded: assembly.exploded_shown().map(|v| names.id(v)),
            problems,
            editing: assembly.editing.as_ref().map(|e| InContextView {
                path: names.ids(e.path.names()),
                definition: e.definition.0,
            }),
            can_undo: assembly.can_undo(),
            can_redo: assembly.can_redo(),
        }
    }
}

/// The reply of a drag or a preview: the occurrences of the root of `document` and its mates, as its last solve left
/// them.
fn placed(document: &AssemblyDocument, names: &mut NameTable) -> ReplyBody {
    let occurrences = document.occurrences();
    let states = occurrence_states(document, &occurrences.list);
    ReplyBody::Placed {
        occurrences: occurrences
            .list
            .iter()
            .zip(states)
            .map(|(occurrence, state)| occurrence_view(occurrence, None, None, state, names))
            .collect(),
        mates: mate_views(document, names),
    }
}

/// Per occurrence of `list` (depth first, a component before the components inside it) the state of a component in
/// the last solve of the assembly it lies in; none for a pattern instance, a mirrored component, and an assembly not
/// solved.
///
/// # Cost
/// O(occurrences × components of an assembly): a component is found by name in its assembly's solution.
fn occurrence_states(document: &AssemblyDocument, list: &[Occurrence]) -> Vec<Option<ComponentStateView>> {
    // The definitions of the occurrences above the current one, by the length of their paths.
    let mut above: Vec<DefinitionId> = Vec::new();
    list.iter()
        .map(|occurrence| {
            let depth = occurrence.path.names().len();
            above.truncate(depth - 1);
            let parent = above.last().copied().unwrap_or(document.root());
            above.push(occurrence.member.definition);
            // A mirror image of an assembly places the components of its original, solved there.
            let solved = match document.definition(parent).content {
                Content::Mirror { of } => of,
                Content::Part(_) | Content::Assembly(_) => parent,
            };
            match occurrence.member.origin {
                Origin::Component { .. } => document.mate_solution(solved).and_then(|solution| {
                    solution
                        .components
                        .iter()
                        .find(|(name, _)| name == occurrence.path.last())
                        .map(|(_, state)| match *state {
                            ComponentState::Fixed => ComponentStateView::Fixed,
                            ComponentState::Free(freedom) => ComponentStateView::Free {
                                freedom: u32::try_from(freedom).expect("at most six degrees of freedom"),
                            },
                            ComponentState::Conflict => ComponentStateView::Conflict,
                        })
                }),
                Origin::PatternInstance { .. } | Origin::Mirrored { .. } => None,
            }
        })
        .collect()
}

/// The mates of the root of `document` with their states and errors from the last solve of the root.
fn mate_views(document: &AssemblyDocument, names: &mut NameTable) -> Vec<MateView> {
    let solution = document.mate_solution(document.root());
    document
        .root_assembly()
        .mates()
        .iter()
        .map(|mate| {
            let status = solution
                .and_then(|s| s.mates.iter().find(|(n, _)| *n == mate.name))
                .map_or(MateStatusView::Unsolved, |(_, status)| match status {
                    MateStatus::Holds => MateStatusView::Holds,
                    MateStatus::Redundant => MateStatusView::Redundant,
                    MateStatus::Conflict => MateStatusView::Conflict,
                    MateStatus::Unsolved => MateStatusView::Unsolved,
                    MateStatus::Suppressed => MateStatusView::Suppressed,
                    MateStatus::Failed => MateStatusView::Failed,
                });
            let error = solution
                .and_then(|s| s.errors.iter().find(|e| e.mates().contains(&mate.name)))
                .map(|error| error_view(error, names));
            MateView {
                name: names.id(&mate.name),
                spec: mate_spec(mate, names),
                suppressed: mate.suppressed,
                status,
                error,
            }
        })
        .collect()
}

/// The wire form of what a mate relates and how.
fn mate_spec(mate: &Mate, names: &mut NameTable) -> MateSpec {
    let base = |base: &BaseGeometry| match base {
        BaseGeometry::Plane(plane) => BaseGeometryView::Plane {
            plane: wire_plane(*plane),
        },
        BaseGeometry::Axis(axis) => BaseGeometryView::Axis {
            axis: wire_base_axis(*axis),
        },
        BaseGeometry::Origin => BaseGeometryView::Origin,
    };
    let mut side = |reference: &MateReference| match reference {
        MateReference::Assembly(b) => MateReferenceView::Assembly { base: base(b) },
        MateReference::Base { path, base: b } => MateReferenceView::Base {
            path: names.ids(path.names()),
            base: base(b),
        },
        MateReference::On(on) => MateReferenceView::On {
            source: OccurrenceReferenceView {
                path: names.ids(on.path.names()),
                reference: on.reference.as_ref().map(|r| names.id(r.name())),
            },
        },
    };
    let [a, b] = mate.kind.pair();
    let (a, b) = (side(a), side(b));
    let kind = match &mate.kind {
        MateKind::Coincident { .. } => MateKindView::Coincident,
        MateKind::Concentric { .. } => MateKindView::Concentric,
        MateKind::Parallel { .. } => MateKindView::Parallel,
        MateKind::Perpendicular { .. } => MateKindView::Perpendicular,
        MateKind::Tangent { .. } => MateKindView::Tangent,
        MateKind::Distance { distance, .. } => MateKindView::Distance { distance: *distance },
        MateKind::Angle { angle, .. } => MateKindView::Angle { angle: *angle },
        MateKind::Lock { .. } => MateKindView::Lock,
        MateKind::Symmetric { plane, .. } => MateKindView::Symmetric { plane: side(plane) },
        MateKind::Width { a2, b2, .. } => MateKindView::Width {
            a2: a2.as_ref().map(&mut side),
            b2: side(b2),
        },
        MateKind::ProfileCentre { offset, .. } => MateKindView::ProfileCentre { offset: *offset },
        MateKind::Path { further, along, .. } => MateKindView::Path {
            further: further.iter().map(&mut side).collect(),
            along: along_view(*along),
        },
        MateKind::LinearCoupler {
            a_reference,
            b_reference,
            ratio,
            ..
        } => MateKindView::LinearCoupler {
            ratio: *ratio,
            a_reference: a_reference.as_ref().map(&mut side),
            b_reference: b_reference.as_ref().map(&mut side),
        },
        MateKind::Hinge {
            a2, b2, stops, planes, ..
        } => MateKindView::Hinge {
            a2: side(a2),
            b2: side(b2),
            stops: stops.as_ref().map(|[a3, b3]| [side(a3), side(b3)]),
            planes: planes.map(alignment_view),
        },
        MateKind::Slot { b2, along, .. } => MateKindView::Slot {
            b2: side(b2),
            along: along_view(*along),
        },
        MateKind::Cam { further, .. } => MateKindView::Cam {
            further: further.iter().map(&mut side).collect(),
        },
        MateKind::Gear { ratio, reverse, .. } => MateKindView::Gear {
            ratio: *ratio,
            reverse: *reverse,
        },
        MateKind::RackPinion {
            per_revolution,
            reverse,
            ..
        } => MateKindView::RackPinion {
            per_revolution: *per_revolution,
            reverse: *reverse,
        },
        MateKind::Screw { pitch, reverse, .. } => MateKindView::Screw {
            pitch: *pitch,
            reverse: *reverse,
        },
        MateKind::UniversalJoint { .. } => MateKindView::UniversalJoint,
    };
    MateSpec {
        kind,
        a,
        b,
        alignment: mate.alignment.map(alignment_view),
        side: mate.side.map(|s| match s {
            Side::Positive => SideView::Positive,
            Side::Negative => SideView::Negative,
        }),
        limits: mate.limits.map(|(min, max)| [min, max]),
    }
}

/// The wire form of an alignment.
fn alignment_view(alignment: Alignment) -> AlignmentView {
    match alignment {
        Alignment::Aligned => AlignmentView::Aligned,
        Alignment::AntiAligned => AlignmentView::AntiAligned,
    }
}

/// The kernel's alignment of its wire form.
fn kernel_alignment(view: AlignmentView) -> Alignment {
    match view {
        AlignmentView::Aligned => Alignment::Aligned,
        AlignmentView::AntiAligned => Alignment::AntiAligned,
    }
}

/// The wire form of a place along a path or a slot.
fn along_view(along: Along) -> AlongView {
    match along {
        Along::Free => AlongView::Free,
        Along::Distance(distance) => AlongView::Distance { distance },
        Along::Share(share) => AlongView::Share { share },
    }
}

/// The kernel's place along a path or a slot of its wire form.
fn kernel_along(view: AlongView) -> Along {
    match view {
        AlongView::Free => Along::Free,
        AlongView::Distance { distance } => Along::Distance(distance),
        AlongView::Share { share } => Along::Share(share),
    }
}

/// The kernel's reference of a side of a mate.
///
/// # Errors
/// Those of [`occurrence_path`] and [`occurrence_reference`].
fn kernel_mate_reference(
    view: &MateReferenceView,
    document: &AssemblyDocument,
    names: &NameTable,
) -> Result<MateReference, Refusal> {
    let base = |base: &BaseGeometryView| match base {
        BaseGeometryView::Plane { plane } => BaseGeometry::Plane(kernel_plane(*plane)),
        BaseGeometryView::Axis { axis } => BaseGeometry::Axis(kernel_base_axis(*axis)),
        BaseGeometryView::Origin => BaseGeometry::Origin,
    };
    Ok(match view {
        MateReferenceView::Assembly { base: b } => MateReference::Assembly(base(b)),
        MateReferenceView::Base { path, base: b } => MateReference::Base {
            path: occurrence_path(path, names)?,
            base: base(b),
        },
        MateReferenceView::On { source } => MateReference::On(occurrence_reference(source, document, names)?),
    })
}

/// The protocol's code of a kind of mate.
fn mate_code_view(code: MateCode) -> MateKindCode {
    match code {
        MateCode::Coincident => MateKindCode::Coincident,
        MateCode::Concentric => MateKindCode::Concentric,
        MateCode::Parallel => MateKindCode::Parallel,
        MateCode::Perpendicular => MateKindCode::Perpendicular,
        MateCode::Tangent => MateKindCode::Tangent,
        MateCode::Distance => MateKindCode::Distance,
        MateCode::Angle => MateKindCode::Angle,
        MateCode::Lock => MateKindCode::Lock,
        MateCode::Symmetric => MateKindCode::Symmetric,
        MateCode::Width => MateKindCode::Width,
        MateCode::ProfileCentre => MateKindCode::ProfileCentre,
        MateCode::Path => MateKindCode::Path,
        MateCode::LinearCoupler => MateKindCode::LinearCoupler,
        MateCode::Hinge => MateKindCode::Hinge,
        MateCode::Slot => MateKindCode::Slot,
        MateCode::Cam => MateKindCode::Cam,
        MateCode::Gear => MateKindCode::Gear,
        MateCode::RackPinion => MateKindCode::RackPinion,
        MateCode::Screw => MateKindCode::Screw,
        MateCode::UniversalJoint => MateKindCode::UniversalJoint,
    }
}

/// The kernel's settings of a mate of `spec`; a lock's relative pose and a universal joint's pins are taken when the
/// mate is added.
///
/// # Errors
/// Those of [`kernel_mate_reference`].
fn kernel_mate(spec: &MateSpec, document: &AssemblyDocument, names: &NameTable) -> Result<MateSettings, Refusal> {
    let reference = |view: &MateReferenceView| kernel_mate_reference(view, document, names);
    let optional = |view: &Option<MateReferenceView>| view.as_ref().map(reference).transpose();
    let (a, b) = (reference(&spec.a)?, reference(&spec.b)?);
    Ok(MateSettings {
        kind: match &spec.kind {
            MateKindView::Coincident => MateKind::Coincident { a, b },
            MateKindView::Concentric => MateKind::Concentric { a, b },
            MateKindView::Parallel => MateKind::Parallel { a, b },
            MateKindView::Perpendicular => MateKind::Perpendicular { a, b },
            MateKindView::Tangent => MateKind::Tangent { a, b },
            MateKindView::Distance { distance } => MateKind::Distance {
                a,
                b,
                distance: *distance,
            },
            MateKindView::Angle { angle } => MateKind::Angle { a, b, angle: *angle },
            MateKindView::Lock => MateKind::Lock {
                a,
                b,
                relative: Pose::IDENTITY,
            },
            MateKindView::Symmetric { plane } => MateKind::Symmetric {
                a,
                b,
                plane: reference(plane)?,
            },
            MateKindView::Width { a2, b2 } => MateKind::Width {
                a,
                a2: optional(a2)?,
                b,
                b2: reference(b2)?,
            },
            MateKindView::ProfileCentre { offset } => MateKind::ProfileCentre { a, b, offset: *offset },
            MateKindView::Path { further, along } => MateKind::Path {
                a,
                b,
                further: further.iter().map(reference).collect::<Result<_, _>>()?,
                along: kernel_along(*along),
            },
            MateKindView::LinearCoupler {
                ratio,
                a_reference,
                b_reference,
            } => MateKind::LinearCoupler {
                a,
                b,
                a_reference: optional(a_reference)?,
                b_reference: optional(b_reference)?,
                ratio: *ratio,
            },
            MateKindView::Hinge { a2, b2, stops, planes } => MateKind::Hinge {
                a,
                b,
                a2: reference(a2)?,
                b2: reference(b2)?,
                stops: match stops {
                    Some([a3, b3]) => Some([reference(a3)?, reference(b3)?]),
                    None => None,
                },
                planes: planes.map(kernel_alignment),
            },
            MateKindView::Slot { b2, along } => MateKind::Slot {
                a,
                b,
                b2: reference(b2)?,
                along: kernel_along(*along),
            },
            MateKindView::Cam { further } => MateKind::Cam {
                a,
                b,
                further: further.iter().map(reference).collect::<Result<_, _>>()?,
            },
            MateKindView::Gear { ratio, reverse } => MateKind::Gear {
                a,
                b,
                ratio: *ratio,
                reverse: *reverse,
            },
            MateKindView::RackPinion {
                per_revolution,
                reverse,
            } => MateKind::RackPinion {
                a,
                b,
                per_revolution: *per_revolution,
                reverse: *reverse,
            },
            MateKindView::Screw { pitch, reverse } => MateKind::Screw {
                a,
                b,
                pitch: *pitch,
                reverse: *reverse,
            },
            MateKindView::UniversalJoint => MateKind::UniversalJoint {
                a,
                b,
                pins: [Vec3::X, Vec3::Y],
            },
        },
        alignment: spec.alignment.map(kernel_alignment),
        side: spec.side.map(|s| match s {
            SideView::Positive => Side::Positive,
            SideView::Negative => Side::Negative,
        }),
        limits: spec.limits.map(|[min, max]| (min, max)),
    })
}

/// The wire form of an occurrence, at its shown pose in an exploded view if one is shown, with the state of its
/// component.
fn occurrence_view(
    occurrence: &Occurrence,
    shown: Option<&Shown>,
    frame: Option<&Pose>,
    state: Option<ComponentStateView>,
    names: &mut NameTable,
) -> OccurrenceView {
    let member = &occurrence.member;
    let placed = |pose: &Pose| match frame {
        Some(frame) => pose_view(&pose.then(frame)),
        None => pose_view(pose),
    };
    OccurrenceView {
        path: names.ids(occurrence.path.names()),
        definition: member.definition.0,
        pose: placed(shown.map_or(&occurrence.pose, |s| &s.pose)),
        origin: match &member.origin {
            Origin::Component { instance } => OriginView::Component { instance: *instance },
            Origin::PatternInstance { pattern, seed, index } => OriginView::PatternInstance {
                pattern: names.id(pattern),
                seed: names.id(seed),
                index: InstanceIndex {
                    first: index.0,
                    second: index.1,
                },
            },
            Origin::Mirrored { mirror, seed } => OriginView::Mirrored {
                mirror: names.id(mirror),
                seed: names.id(seed),
            },
        },
        fixed: member.fixed,
        state,
        suppressed: occurrence.suppressed,
        hidden: occurrence.hidden,
        look: occurrence.appearance.as_ref().map(look_view),
        bodies: shown.map_or_else(Vec::new, |s| {
            s.bodies
                .iter()
                .map(|(body, pose)| ShownBodyView {
                    body: names.id(body),
                    pose: placed(pose),
                })
                .collect()
        }),
    }
}

/// The wire form of a pose: the columns of its matrix.
fn pose_view(pose: &Pose) -> PoseView {
    PoseView {
        origin: pose.origin().into(),
        x: pose.apply_direction(Vec3::X).into(),
        y: pose.apply_direction(Vec3::Y).into(),
        z: pose.apply_direction(Vec3::Z).into(),
    }
}

/// The rigid motion the UI asks a component to make.
///
/// # Errors
/// [`Refusal::BadRequest`] for a rotation about an axis of length zero.
fn component_motion(motion: &ComponentMotion) -> Result<Transform, Refusal> {
    match *motion {
        ComponentMotion::Translate { shift } => Ok(Transform::from_translation(Vec3::from(shift))),
        ComponentMotion::Rotate { origin, axis, angle } => {
            let axis = Vec3::from(axis)
                .normalized()
                .ok_or_else(|| Refusal::BadRequest("a rotation about an axis of length zero".to_string()))?;
            Ok(Transform::from_rotation_about(Vec3::from(origin), axis, angle))
        }
    }
}

/// The kernel's source of a definition from the library.
///
/// # Errors
/// [`Refusal::BadRequest`] for a hash that is no 16 hexadecimal digits.
fn kernel_source(source: &LibrarySource) -> Result<Source, Refusal> {
    let hash = match source.hash.len() {
        16 => u64::from_str_radix(&source.hash, 16).ok(),
        _ => None,
    }
    .ok_or_else(|| Refusal::BadRequest(format!("{} is no hash of 16 hexadecimal digits", source.hash)))?;
    Ok(Source {
        library: source.library.clone(),
        hash,
    })
}

/// The occurrence path of the names `path`.
///
/// # Errors
/// [`Refusal::BadRequest`] for an empty path; those of [`known`].
pub(super) fn occurrence_path(path: &[NameId], names: &NameTable) -> Result<OccurrencePath, Refusal> {
    if path.is_empty() {
        return Err(Refusal::BadRequest("an empty occurrence path".to_string()));
    }
    Ok(OccurrencePath::new(
        path.iter().map(|&id| known(id, names)).collect::<Result<_, _>>()?,
    ))
}

/// The solid of an occurrence `view` names.
///
/// # Errors
/// As [`occurrence_path`]; [`Refusal::BadRequest`] for a number of a body the session never gave.
fn occurrence_solid(view: &OccurrenceSolidView, names: &NameTable) -> Result<OccurrenceSolid, Refusal> {
    Ok(OccurrenceSolid {
        path: occurrence_path(&view.path, names)?,
        body: known(view.body, names)?,
    })
}

/// The reference to the object `id` of the definition at the end of `path`, made in its final state.
///
/// # Errors
/// [`Refusal::Assembly`] if the path does not reach a built definition or the object is not in it; those of
/// [`known`].
fn reference_in(
    document: &AssemblyDocument,
    path: &OccurrencePath,
    id: NameId,
    names: &NameTable,
) -> Result<Reference, Refusal> {
    let occurrence = OccurrenceReference {
        path: path.clone(),
        reference: None,
    };
    let resolved = document.resolve(&occurrence, Need::One).map_err(Refusal::Assembly)?;
    let state = resolved
        .state
        .ok_or_else(|| Refusal::Assembly(AssemblyError::NotAPart { path: path.clone() }))?;
    Reference::new(state, known(id, names)?).map_err(|error| {
        Refusal::Assembly(AssemblyError::Reference {
            path: path.clone(),
            error,
        })
    })
}

/// The kernel's reference through an occurrence.
///
/// # Errors
/// Those of [`occurrence_path`] and [`reference_in`].
fn occurrence_reference(
    view: &OccurrenceReferenceView,
    document: &AssemblyDocument,
    names: &NameTable,
) -> Result<OccurrenceReference, Refusal> {
    let path = occurrence_path(&view.path, names)?;
    let reference = view
        .reference
        .map(|id| reference_in(document, &path, id, names))
        .transpose()?;
    Ok(OccurrenceReference { path, reference })
}

/// The kernel's choice of a direction or an axis of a component pattern, chosen in the definition at the end of
/// `carrier`, or among the assembly's base axes without one.
///
/// # Errors
/// [`Refusal::BadRequest`] for an object without a carrier and for a dimension, which names a sketch of a part; those
/// of [`reference_in`].
fn carried_axis(
    choice: &AxisChoice,
    carrier: Option<&OccurrencePath>,
    document: &AssemblyDocument,
    names: &NameTable,
) -> Result<KernelAxisChoice, Refusal> {
    match (choice, carrier) {
        (AxisChoice::Base { axis }, _) => Ok(KernelAxisChoice::Base(kernel_base_axis(*axis))),
        (AxisChoice::On { reference }, Some(path)) => {
            Ok(KernelAxisChoice::On(reference_in(document, path, *reference, names)?))
        }
        (AxisChoice::On { .. }, None) => Err(Refusal::BadRequest(
            "a component pattern chooses an object in an occurrence".to_string(),
        )),
        (AxisChoice::Dimension { .. }, _) => Err(Refusal::BadRequest(
            "a component pattern has no dimension as its direction".to_string(),
        )),
    }
}

/// The parts of a component pattern: its seeds, its layout, the carriers of its directions and its skipped
/// instances.
type KernelPattern = (Vec<Name>, PatternLayout, Vec<Option<OccurrencePath>>, Vec<(u32, u32)>);

/// The kernel's component pattern of `spec`.
///
/// # Errors
/// [`Refusal::BadRequest`] for a direction up to a reference, which names objects of a part, and for carriers that
/// do not match the directions; those of [`carried_axis`].
fn kernel_pattern(
    spec: &ComponentPatternSpec,
    document: &AssemblyDocument,
    names: &NameTable,
) -> Result<KernelPattern, Refusal> {
    let seeds = spec
        .seeds
        .iter()
        .map(|&id| known(id, names))
        .collect::<Result<Vec<_>, _>>()?;
    let carriers = spec
        .carriers
        .iter()
        .map(|c| c.as_deref().map(|path| occurrence_path(path, names)).transpose())
        .collect::<Result<Vec<_>, _>>()?;
    let directions = match &spec.layout {
        ComponentPatternLayout::Linear { second: Some(_), .. } => 2,
        ComponentPatternLayout::Linear { second: None, .. } | ComponentPatternLayout::Circular { .. } => 1,
    };
    if carriers.len() != directions {
        return Err(Refusal::BadRequest(format!(
            "a component pattern of {directions} directions with {} carriers",
            carriers.len()
        )));
    }
    let layout = kernel_layout(
        &spec.layout,
        |d, k| {
            if d.up_to.is_some() {
                return Err(Refusal::BadRequest(
                    "a component pattern has no direction up to a reference".to_string(),
                ));
            }
            let direction = carried_axis(&d.direction, carriers[k].as_ref(), document, names)?;
            Ok(kernel_linear(d, direction, None))
        },
        |axis| carried_axis(axis, carriers[0].as_ref(), document, names),
    )?;
    let skipped = spec.skip.iter().map(|i| (i.first, i.second)).collect();
    Ok((seeds, layout, carriers, skipped))
}

/// The wire form of a component pattern.
fn pattern_spec(pattern: &pm_assembly::ComponentPattern, names: &mut NameTable) -> ComponentPatternSpec {
    ComponentPatternSpec {
        seeds: names.ids(&pattern.seeds),
        layout: layout_view(&pattern.layout, names),
        carriers: pattern
            .carriers
            .iter()
            .map(|c| c.as_ref().map(|path| names.ids(path.names())))
            .collect(),
        skip: pattern
            .skipped
            .iter()
            .map(|&(first, second)| InstanceIndex { first, second })
            .collect(),
    }
}

/// The kernel's component mirror of `spec`: its seeds and its plane.
///
/// # Errors
/// Those of [`known`] and [`occurrence_reference`].
fn kernel_mirror(
    spec: &ComponentMirrorSpec,
    document: &AssemblyDocument,
    names: &NameTable,
) -> Result<(Vec<Name>, MirrorPlane), Refusal> {
    let seeds = spec
        .seeds
        .iter()
        .map(|&id| known(id, names))
        .collect::<Result<Vec<_>, _>>()?;
    let plane = match &spec.plane {
        MirrorPlaneSpec::Base { plane } => MirrorPlane::Base(kernel_plane(*plane)),
        MirrorPlaneSpec::On { source } => MirrorPlane::On(occurrence_reference(source, document, names)?),
    };
    Ok((seeds, plane))
}

/// The kernel's object of an explode step.
///
/// # Errors
/// Those of [`occurrence_path`] and [`known`].
fn kernel_moved(moved: &MovedView, names: &NameTable) -> Result<Moved, Refusal> {
    Ok(Moved {
        path: occurrence_path(&moved.path, names)?,
        body: moved.body.map(|id| known(id, names)).transpose()?,
    })
}

/// The kernel's motion of an explode step.
fn kernel_explode_motion(motion: &ExplodeMotionView) -> ExplodeMotion {
    match *motion {
        ExplodeMotionView::Translate { direction, distance } => ExplodeMotion::Translate {
            direction: Vec3::from(direction),
            distance,
        },
        ExplodeMotionView::Rotate { origin, axis, angle } => ExplodeMotion::Rotate {
            origin: Vec3::from(origin),
            axis: Vec3::from(axis),
            angle,
        },
        ExplodeMotionView::Spread { factor } => ExplodeMotion::Spread { factor },
    }
}

/// The wire form of the motion of an explode step.
fn explode_motion_view(motion: &ExplodeMotion) -> ExplodeMotionView {
    match *motion {
        ExplodeMotion::Translate { direction, distance } => ExplodeMotionView::Translate {
            direction: direction.into(),
            distance,
        },
        ExplodeMotion::Rotate { origin, axis, angle } => ExplodeMotionView::Rotate {
            origin: origin.into(),
            axis: axis.into(),
            angle,
        },
        ExplodeMotion::Spread { factor } => ExplodeMotionView::Spread { factor },
    }
}
