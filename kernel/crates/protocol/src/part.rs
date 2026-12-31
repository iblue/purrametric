//! Requests and replies: the part, its features, the open sketch.
//!
//! The kernel's session holds the part. The UI changes it with [`FeatureEdit`]s, previews an edit without applying
//! it, steps back and forth through the session's history, and opens the sketch of a sketch feature for editing.
//! Every reply that changes what the UI shows carries the new [`PartView`] and the changes of the model views.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::appearance::{AppearanceTarget, AppearanceView, LookView};
use crate::assembly::{
    AssemblyRequest, AssemblyView, BomRowView, DefinitionMeshes, InContextAround, MateKindCode, MateView,
    OccurrenceView,
};
use crate::bytes::Bytes;
use crate::debug::{DebugField, DebugInspection};
use crate::envelope::{F32Buffer, U8Buffer, U32Buffer};
use crate::error::{ErrorView, RequestError};
use crate::feature::{
    BasePlane, CurvePreviewView, FeatureSpec, FilletPreviewView, FreeformEdgeChoiceView, FreeformView,
    InstanceMarkerView, LightestNetView, LoftConnectorsView, ParameterView, PlaneDefinition, PlanePick,
    SeedParameterView, TrimPieceView,
};
use crate::interference::{AssemblyInterferenceView, BodyInterferenceView, InterferenceRegionView};
use crate::measure::{
    CombView, ContinuityLevel, ContinuityScope, ContinuityTolerancesView, ContinuityView, CurvatureAtView,
    CurvatureMapView, CurvatureScaleView, DirectionTarget, DirectionView, IsolineDirections, MassPropertiesView,
    MeasureView, NormalMapView,
};
use crate::model::{MeshQualityView, ModelView, ViewKind};
use crate::name::{NameId, NameNode};
use crate::sketch::{
    CopyLossView, CurveImageView, DimensionCandidate, DimensionPick, FrameView, SketchOp, SketchView, SnapPointView,
    SurroundingObjectView, UnwrapStageView,
};
use crate::subd::{SubdElement, SubdExport, SubdFindingsView, SubdOp, SubdSelectQuery, SubdSoftSelection, SubdView};
use crate::translation::TranslationView;
use crate::variables::{DriverView, EvaluationView, NumberKindView, VariableValueView, VariableView};
use crate::xray::XrayView;

/// A request of the UI. The UI numbers its requests; the reply carries the same number.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct Request {
    /// The number of the request, chosen by the UI.
    pub id: u32,
    /// What is asked.
    pub body: RequestBody,
}

/// What the UI asks.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum RequestBody {
    /// The first request of a connection: the versions are compared.
    Hello {
        /// The UI's [`crate::PROTOCOL_VERSION`].
        version: u32,
    },
    /// Replace the session's part by an empty one.
    NewPart {
        /// The quality of the meshes of the views the reply changes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Write the session's part in the kernel's file format, with the open sketch or the open cage as it is now in
    /// place of that of its feature; a drag in progress and a preview are left out.
    SavePart,
    /// Write solids of the part in the state the main view shows as a STEP file (AP214, in millimetres), for other
    /// systems. Changes nothing. The reply is [`ReplyBody::StepFile`].
    ExportStep {
        /// The name of the file, which its header records, e.g. `bracket.step`.
        file_name: String,
        /// When the file is written, as ISO 8601, which its header records: the kernel has no clock.
        time_stamp: String,
        /// The name of the product that holds the solids, e.g. the name of the part.
        product: String,
        /// The solids, each with the name the file gives it (as the user sees it), in the order of the file.
        bodies: Vec<NamedBody>,
    },
    /// Write solids of the part in the state the main view shows as an STL file of triangles (in millimetres), closed
    /// and within the deviation asked for, e.g. for 3D printing. Changes nothing. The reply is [`ReplyBody::StlFile`].
    ExportStl {
        /// The solids, each with the name an ASCII file gives it (as the user sees it), in the order of the file.
        bodies: Vec<NamedBody>,
        /// The largest deviation of the file from the solids, and the largest angle between neighbouring normals.
        accuracy: StlAccuracyView,
        /// Binary or ASCII.
        format: StlFormatView,
    },
    /// Replace the session's part by one read from the kernel's file format and regenerate it, or by the translation
    /// of a located part file of the earlier application, whose reply says where the translation ended
    /// ([`ReplyBody::Part`], `translated`). A file of the earlier application that is not located, or that the
    /// translation refuses as a whole, is refused with `Translation.<variant>`
    /// ([`crate::error::RequestError::Refused`]).
    OpenPart {
        /// The content of a file written by [`RequestBody::SavePart`], or of a located part file of the earlier
        /// application.
        content: String,
        /// The quality of the meshes of the views the reply changes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Change the part and regenerate.
    Edit {
        /// The change.
        edit: FeatureEdit,
        /// The quality of the meshes of the views the reply changes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Regenerate the part with a change, without applying it. The reply is [`ReplyBody::Previewed`]. Its views show
    /// the construction features the changed feature consumes, also those hidden in the part.
    Preview {
        /// The change.
        edit: FeatureEdit,
        /// The quality of the meshes of the views the reply changes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Draw the conditions of a study before running it.
    OptimizationGuides {
        /// An insertion or replacement, possibly still without loads and fixtures.
        edit: FeatureEdit,
    },
    /// Compute one equilibrium of an optimization preview. Repeating the same edit advances
    /// the solve. The final reply is [`ReplyBody::Previewed`] and can be committed as an edit.
    AdvanceOptimization {
        /// An insertion or replacement of an optimization.
        edit: FeatureEdit,
        /// Mesh quality of the completed preview.
        quality: Option<MeshQualityView>,
        /// Plane through the elements to show with the reply; none for their number alone.
        section: Option<crate::optimization::ElementSection>,
    },
    /// Sample the displayed optimization Body on its current triangles.
    OptimizationMap {
        /// Main or preview.
        view: ViewKind,
        /// The optimization feature.
        feature: NameId,
    },
    /// Read the visible input of an existing feature, without applying or previewing an edit. The reply carries the
    /// Base view, which shows the construction features the feature consumes also where they are hidden, and
    /// hidden reference geometry. Reading this input creates no history step and regenerates nothing.
    FeatureInput {
        /// The feature whose original input is requested.
        feature: NameId,
        /// The display quality; none for the default.
        quality: Option<MeshQualityView>,
    },
    /// Drop the preview: the UI shows the main view again.
    EndPreview,
    /// Go back one step in the session's history of the document. While a part is edited in context, only the
    /// steps made in that edit.
    Undo {
        /// The quality of the meshes of the views the reply changes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Go forward one step in the session's history of the document. While a part is edited in context, only to a
    /// step made editing that part.
    Redo {
        /// The quality of the meshes of the views the reply changes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Send the views the session shows again at another quality of meshes, e.g. after the UI zoomed in: the main
    /// view, and while a sketch is open the base view. Nothing else changes. The UI asks for the preview of its draft
    /// again itself: the session does not keep the previewed part. The reply is [`ReplyBody::Views`].
    Refresh {
        /// The quality of the meshes.
        quality: MeshQualityView,
    },
    /// Open the sketch of a sketch feature for editing. Another open sketch is cancelled.
    OpenSketch {
        /// The sketch feature.
        feature: NameId,
        /// The quality of the meshes of the views the reply changes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Apply a batch of operations to the open sketch, as one step of its history.
    EditSketch {
        /// The operations, in order.
        ops: Vec<SketchOp>,
    },
    /// Show what a batch of operations would make of the open sketch, without a step in its history, e.g. the offset
    /// of Offset Entities while the user chooses its distance. The reply is the sketch with the batch applied, without
    /// its regions, which follow the pointer as little as those of a drag; it stays shown until `EndSketchPreview`,
    /// another preview, an edit, a drag, an undo or a redo of the sketch.
    PreviewSketch {
        /// The operations, in order.
        ops: Vec<SketchOp>,
    },
    /// End the preview of the open sketch; the reply is the sketch as its history has it.
    EndSketchPreview,
    /// Pull a point of the open sketch towards a target and solve, without analysis and without a step in the
    /// history. Sent many times per second while the pointer moves.
    DragSketch {
        /// The point.
        point: NameId,
        /// Where the pointer is, in the sketch's coordinates.
        target: [f64; 3],
        /// In a 3D sketch the direction in which the pointer is seen, of any length but 0: where the constraints keep
        /// the point off the target, it goes to the line of sight through it. None in every other sketch.
        sight: Option<[f64; 3]>,
    },
    /// Drag an entity of the open sketch from where it was grabbed to where the pointer is, and solve, as
    /// [`RequestBody::DragSketch`] does for a point: a line moves with the pointer, a circle or an arc takes the radius
    /// out to it, or moves with it where the constraints hold its radius. Every request of one drag gives the same
    /// `grab`.
    DragSketchEntity {
        /// The entity.
        entity: NameId,
        /// Where the drag began, in the sketch's coordinates.
        grab: [f64; 3],
        /// Where the pointer is, in the sketch's coordinates.
        target: [f64; 3],
        /// As for [`RequestBody::DragSketch`].
        sight: Option<[f64; 3]>,
    },
    /// End a drag: the sketch as dragged, with a batch of operations applied to it, becomes one step of the history and
    /// is analysed. The operations are what letting go means, e.g. the relation with what the point was dropped on.
    /// Without a drag in progress, e.g. where the solver reached no position of it, they apply to the sketch as its
    /// history has it, and without operations either nothing becomes a step. The reply is [`ReplyBody::Sketch`], whose
    /// `created` tells what each operation created. If the batch is refused, the drag stays in progress: the same
    /// request without operations ends it where it is.
    EndDrag {
        /// The operations, in order.
        ops: Vec<SketchOp>,
    },
    /// Go back one step in the open sketch's history.
    UndoSketch,
    /// Go forward one step in the open sketch's history.
    RedoSketch,
    /// Close the open sketch; its feature takes the edited sketch and the part regenerates. A sketch that is as it was
    /// opened changes nothing.
    FinishSketch {
        /// The quality of the meshes of the views the reply changes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Close the open sketch and drop its changes.
    CancelSketch,
    /// Open a SubD cage for editing. The reply is [`ReplyBody::Subd`] with the
    /// whole cage and its surface. Refused while a sketch or another cage is open.
    OpenSubd {
        /// The SubD feature or the optimization owning the result.
        feature: NameId,
        /// True to open the thickness cage of an optimization. Otherwise open the main cage.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        #[ts(optional)]
        thickness: Option<bool>,
        /// The quality the surface is meshed at (the chord decides the density, see
        /// [`crate::subd::SubdView::density`]); none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Apply a batch of operations to the open cage, all or none, as one step of its history. The reply is
    /// [`ReplyBody::Subd`] with what changed, the elements the batch created and those it leaves selected.
    EditSubd {
        /// The operations, in order.
        ops: Vec<SubdOp>,
        /// The quality the density of the meshes is chosen for from now on; none keeps the quality of the last request
        /// that gave one.
        quality: Option<MeshQualityView>,
    },
    /// Apply a batch of operations to the open cage as it was before the current step of its history and put the result in
    /// the place of that step, e.g. the last drag with the length typed instead. An undo then goes back to before the
    /// step replaced. An empty batch only takes the step back. If one operation fails, nothing changes. Refused as in the
    /// wrong state (`SubdCanUndo`) where the history has no step. The reply is that of [`RequestBody::EditSubd`].
    ReplaceSubdEdit {
        /// The operations, in order, on the elements as they were before the step.
        ops: Vec<SubdOp>,
        /// The quality the density of the meshes is chosen for from now on; none keeps the quality of the last request
        /// that gave one.
        quality: Option<MeshQualityView>,
    },
    /// Show what a batch of operations would make of the open cage, without a step in its history, e.g. the moves of a
    /// drag. The density of the meshes stays. It stays shown until `EndSubdPreview`, another preview, an edit, an undo
    /// or a redo. The reply is [`ReplyBody::Subd`].
    PreviewSubd {
        /// The operations, in order, applied to the current state of the history.
        ops: Vec<SubdOp>,
    },
    /// Drop the preview of the open cage; the reply is [`ReplyBody::Subd`] with the cage as its history has it.
    EndSubdPreview,
    /// The elements a selection query finds in the cage as shown (the preview if there is one). Changes nothing. The
    /// reply is [`ReplyBody::SubdSelection`].
    SelectSubd {
        /// The query.
        query: SubdSelectQuery,
    },
    /// The frame of the surface at a selection of the cage as shown (the preview if there is one): where the manipulator of
    /// the spaces Selection and Normal stands and which way its axes point. Changes nothing. The reply is
    /// [`ReplyBody::SubdFrame`].
    SubdFrame {
        /// The selection; its vertices are the vertices of its elements. The first edge of the list gives the x axis.
        elements: Vec<SubdElement>,
    },
    /// The share of its motion each vertex takes in a Transform of a selection with a soft selection, on the cage as shown
    /// (the preview if there is one), e.g. to show it before the drag. Changes nothing. The reply is
    /// [`ReplyBody::SubdInfluence`].
    SubdInfluence {
        /// The selection.
        elements: Vec<SubdElement>,
        /// The soft selection.
        soft: SubdSoftSelection,
    },
    /// Remove an associative match of the open cage, as one step of its history. The reply is [`ReplyBody::Subd`].
    RemoveSubdMatch {
        /// The position of the match in [`crate::subd::SubdView::matches`].
        index: u32,
        /// The quality the density of the meshes is chosen for from now on; none keeps the quality of the last request
        /// that gave one.
        quality: Option<MeshQualityView>,
    },
    /// Go back one step in the open cage's history.
    UndoSubd {
        /// The quality the density of the meshes is chosen for from now on; none keeps the quality of the last request
        /// that gave one.
        quality: Option<MeshQualityView>,
    },
    /// Go forward one step in the open cage's history.
    RedoSubd {
        /// The quality the density of the meshes is chosen for from now on; none keeps the quality of the last request
        /// that gave one.
        quality: Option<MeshQualityView>,
    },
    /// What Check finds in the cage as shown, with the elements. Changes nothing. The reply is
    /// [`ReplyBody::SubdFindings`].
    CheckSubd,
    /// The cage as shown, or the mesh of its surface as shown, as the text of an OBJ file. Changes nothing. The reply is
    /// [`ReplyBody::SubdMesh`].
    ExportSubdMesh {
        /// What is exported.
        what: SubdExport,
    },
    /// Close the open cage; its feature takes the edited cage (a preview is dropped) and the part regenerates as one
    /// step of its history. A cage that is as it was opened changes nothing, unless its feature had none before.
    FinishSubd {
        /// The quality of the meshes of the views the reply changes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Close the open cage and drop its changes. A `Subd` feature that had no cage when it was opened, which the mode
    /// was started for, is removed with it, as a step of the part's history.
    CancelSubd {
        /// The quality of the meshes of the views the reply changes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// The dimensions one or two objects of the open sketch allow, measured, for the smart dimension of the UI.
    DimensionCandidates {
        /// The objects, in the order the user picked them, each on the turn it was picked on.
        picks: Vec<DimensionPick>,
    },
    /// The Faces of the open Surface Sketch at a stage of the movement between the Faces and its flat, shown by Unwrap
    /// and Wrap. Changes nothing. The reply is [`ReplyBody::UnwrapStage`].
    UnwrapStage {
        /// The stage, from 0 (on the Faces) to 1 (in the flat, in the plane of the sketch).
        stage: f64,
    },
    /// The points of the open sketch's curves and of the edges of the model before it that the pointer snaps to, as
    /// the current state of the sketch's history has them: not a preview or a drag, whose own objects are no targets.
    /// In a 3D sketch only the middles and the centres of the curves outside it. The reply is [`ReplyBody::SnapPoints`],
    /// which also says what those curves become in the sketch.
    SnapPoints {
        /// Where a line being drawn starts, in the sketch's coordinates, if one is: it adds the tangent points and the
        /// feet from there. Without effect in a 3D sketch.
        anchor: Option<[f64; 3]>,
        /// The components of the assembly around the part, each by its path from the root, whose edges the pointer
        /// snaps to as well; none outside an edit in context.
        around: Vec<Vec<NameId>>,
    },
    /// The names by which the open sketch of a part edited in context knows the faces, the edges and the vertices of
    /// another component, by which every operation on the sketch takes them. Changes nothing. The reply is
    /// [`ReplyBody::SketchSurroundings`].
    SketchSurroundings {
        /// The component: an occurrence of a part, by its path from the root.
        path: Vec<NameId>,
    },
    /// Tell what the kernel knows about an object of the model in the state the main view shows (a face, an edge or
    /// a vertex), for the inspector of the debug tools.
    Inspect {
        /// The object.
        object: NameId,
    },
    /// Measure bodies of the part in the state the main view shows, taken together: their area and, of the solids
    /// among them, the volume, the mass, the centre of mass and the moments of inertia. Changes nothing. The reply is
    /// [`ReplyBody::MassProperties`].
    MassProperties {
        /// The bodies; empty for every body of the part.
        bodies: Vec<NameId>,
        /// The density of every solid: a mass per mm³, above 0, in a unit of mass of the UI's choice, in which the
        /// masses and the moments of inertia of the reply come (e.g. 0.001 g/mm³ for water, and grams back).
        density: f64,
    },
    /// The net with the fewest control points that stays within a tolerance of a face of a Freeform, with the
    /// directions, corners and conditions of the Freeform; its softness and its edits do not count. Changes nothing.
    /// The reply is [`ReplyBody::LightestFreeform`]. A Freeform whose references do not resolve or whose face has no
    /// net is refused with the code of that failure.
    LightestFreeform {
        /// The edit that inserts or replaces the Freeform.
        edit: FeatureEdit,
        /// The index of the face in its faces.
        face: u32,
        /// The tolerance, above 0, in millimetres.
        tolerance: f64,
    },
    /// Which solids of the part in the state the main view shows share volume, by how much and where, and with
    /// `contacts` which touch: every pair of them, decided by the boolean's classification of the pair. Changes
    /// nothing. The reply is [`ReplyBody::Interference`]. A sheet among `bodies` is refused with
    /// `Interference.NotSolid` and the body.
    Interference {
        /// The bodies; empty for every solid of the part (its sheets passed over).
        bodies: Vec<NameId>,
        /// Whether pairs that only touch are listed too, and the contacts of pairs that share volume.
        contacts: bool,
    },
    /// The region two solids of the part in the state the main view shows share and where they touch, as meshes and
    /// polylines for the view of their pair. Changes nothing. The reply is [`ReplyBody::InterferenceRegion`]. A sheet
    /// is refused with `Interference.NotSolid`, a pair whose classification fails with the code of the undecided pair
    /// (`Interference.Undecided.…`).
    InterferenceRegion {
        /// The first body.
        a: NameId,
        /// The second body.
        b: NameId,
        /// The quality of the meshes and polylines; the default if none.
        quality: Option<MeshQualityView>,
    },
    /// Measure one or two faces, edges or vertices of the state the view `view` shows: what each measures (its kind,
    /// length or area, radius, centre, axis, normal or direction, point) and, for two, their minimum distance with its
    /// feet, the angle between planes and lines, the distance of parallel planes and of centres or axes. Changes
    /// nothing. The reply is [`ReplyBody::Measure`].
    Measure {
        /// The view whose state is measured: `main` or `preview`.
        view: ViewKind,
        /// One or two faces, edges or vertices, in the order the user picked them.
        objects: Vec<NameId>,
    },
    /// What a copy of the sketch `source` would not keep of it as it is
    /// ([`crate::feature::FeatureSpec::TransformSketch`]), in the state the main view shows: for a copy the derivations
    /// it holds, the boundary of a Surface Sketch and the relations across its turns; for a linked copy only the
    /// boundary and the turns. Changes nothing. The reply is [`ReplyBody::SketchCopyLosses`].
    SketchCopyLosses {
        /// The sketch to copy: a sketch feature, or a Transform Sketch that makes a copy or a linked copy.
        source: NameId,
        /// Whether the copy is linked: it follows its source.
        link: bool,
    },
    /// The tangent chain of an edge or a curve of a sketch: the object and, from each of its ends on, the edges (the
    /// curves of its sketch, of its kind) that continue it tangentially where exactly one does, until the chain ends at
    /// a corner, a free end or a branch, runs into itself or closes. While a sketch is open among its curves, otherwise
    /// in the state the view `view` shows. Changes nothing. The reply is [`ReplyBody::TangentChain`].
    TangentChain {
        /// The view whose state is asked while no sketch is open: `main` or `preview`.
        view: ViewKind,
        /// The edge or the curve.
        object: NameId,
    },
    /// The Faces a Surface Sketch on the Faces `faces` can take next: those joined to them along a smooth Edge, and
    /// every Face joined to them through a chain of smooth Edges. In the input of the Surface Sketch `feature`, whose
    /// Faces lie there, or in the applied part for a new one. Changes nothing. The reply is
    /// [`ReplyBody::SmoothNeighbours`].
    SmoothNeighbours {
        /// The Surface Sketch whose Faces are edited; none for a new one.
        feature: Option<NameId>,
        /// The Faces of the sketch.
        faces: Vec<NameId>,
    },
    /// The ways to make a construction plane of the objects `picks`, picked in any order without saying which plays
    /// which part: in the input of the plane `feature`, or of a plane inserted at the marker for a new one. Changes
    /// nothing. The reply is [`ReplyBody::PlaneWays`].
    PlaneWays {
        /// The plane that is edited; none for a new one.
        feature: Option<NameId>,
        /// The objects, each once, in the order the user picked them.
        picks: Vec<PlanePick>,
        /// The distance of a way at a distance, in millimetres.
        distance: f64,
        /// The angle of a way whose angle the objects leave free, in radians.
        angle: f64,
    },
    /// The direction of a planar face, a straight edge, a construction plane, a line of a sketch or a base plane, e.g.
    /// the light of the zebra stripes or the pull direction of a draft analysis. Changes nothing. The reply is
    /// [`ReplyBody::Direction`].
    Direction {
        /// The view whose state the object is taken from: `main` or `preview`.
        view: ViewKind,
        /// What the direction is taken from.
        target: DirectionTarget,
    },
    /// The continuity of faces across edges of the state the view `view` shows, sampled along each edge and judged up
    /// to a level. Changes nothing. The reply is [`ReplyBody::Continuity`].
    Continuity {
        /// The view whose state is checked: `main` or `preview`.
        view: ViewKind,
        /// The edges checked.
        scope: ContinuityScope,
        /// The highest level judged.
        required: ContinuityLevel,
        /// The tolerance of each level.
        tolerances: ContinuityTolerancesView,
        /// The number of segments each edge is sampled in, from 1 to 1000.
        segments: u32,
    },
    /// The curvature combs of edges, of the parameter lines of faces, of entities of sketches and of construction curves
    /// of the state the view `view` shows. Changes nothing. The reply is [`ReplyBody::Comb`].
    Comb {
        /// The view whose state is combed: `main` or `preview`.
        view: ViewKind,
        /// The edges, faces, entities of sketches and construction curves.
        objects: Vec<NameId>,
        /// The teeth per curve, from 1 to 1000.
        density: u32,
        /// The parameter lines of a face per direction, from 1 to 100.
        lines: u32,
        /// Which parameter lines of a face.
        directions: IsolineDirections,
    },
    /// The principal curvatures over the meshes the UI holds of the view `view`, dense enough for a map of colours of
    /// every quantity over its automatic range, with these ranges. Changes nothing. The reply is
    /// [`ReplyBody::CurvatureMap`].
    CurvatureMap {
        /// The view whose meshes are mapped: `main` or `preview`.
        view: ViewKind,
        /// The faces; empty for every face of the view.
        faces: Vec<NameId>,
        /// The colours shown where they are not those over an automatic range: the values are dense enough for them as
        /// well.
        scale: Option<CurvatureScaleView>,
    },
    /// The unit normals over the meshes the UI holds of the view `view`, dense enough for stripes, isophotes and the
    /// draft against a direction. Changes nothing. The reply is [`ReplyBody::NormalMap`].
    NormalMap {
        /// The view whose meshes are mapped: `main` or `preview`.
        view: ViewKind,
        /// The faces; empty for every face of the view.
        faces: Vec<NameId>,
    },
    /// The principal curvatures and directions of a face at the point nearest to a point, e.g. under the pointer.
    /// Changes nothing. The reply is [`ReplyBody::CurvatureAt`].
    CurvatureAt {
        /// The view whose state the face is taken from: `main` or `preview`.
        view: ViewKind,
        /// The face.
        face: NameId,
        /// A point on or near the face.
        point: [f64; 3],
    },
    /// What the kernel holds about a face, an edge or a vertex, as data: its geometry in the form the kernel holds it,
    /// its control points, its neighbours, tolerances and mesh. Changes nothing. The reply is [`ReplyBody::Xray`].
    Xray {
        /// The view whose state the object is taken from: `main` or `preview`.
        view: ViewKind,
        /// The face, edge or vertex.
        object: NameId,
        /// Whether the mesh comes along drawn ([`XrayView::shapes`]).
        mesh: bool,
    },
    /// The numbers in this session of names the UI held in a session that ended (after a reload of the page or a
    /// restart of the kernel), given in their wire form: the numbers of a session mean nothing in another one, the
    /// names do. Changes nothing but the numbering of names.
    Resync {
        /// The nodes of the names and of every name they embed, by the numbers of the session that sent them.
        nodes: Vec<NameNode>,
        /// The names to number, by the numbers of the session that sent them.
        names: Vec<NameId>,
    },
    /// Give the session a font, which the texts of its sketches and of the parts it opens are set in by this name. A
    /// session starts without fonts, so the UI gives it every font it has before it opens a part; giving a font again
    /// changes nothing.
    AddFont {
        /// The name texts refer to the font by, e.g. `OpenSans-Regular.ttf`.
        name: String,
        /// The file of the font (TrueType).
        data: Bytes,
    },
    /// Evaluate an expression under the variables of the part, as a number of a kind would take it. Changes nothing.
    /// The reply is [`ReplyBody::Evaluated`].
    Evaluate {
        /// The expression as typed, with or without a leading `=`.
        text: String,
        /// The kind of the number it is typed for.
        kind: NumberKindView,
    },
    /// Evaluate a table of variables as the equations dialog has it, after renaming variables in its expressions.
    /// Changes nothing. The reply is [`ReplyBody::VariablesEvaluated`].
    EvaluateVariables {
        /// The table, with the names as the dialog shows them.
        variables: Vec<VariableView>,
        /// Variables renamed since the expressions of `variables` were written, as pairs (old name, new name): every
        /// expression that names the first names the second afterwards, where the second is the valid name of exactly
        /// one row.
        renames: Vec<[String; 2]>,
    },
    /// Capture the part for a bug report: the applied part and, if the user is trying something, the part with that
    /// attempt in it, both in the kernel's file format. Changes nothing.
    CaptureBug {
        /// The change of the feature list the user is drafting on a page of a feature, if any. Ignored while a sketch
        /// is open: then the attempt is the open sketch.
        edit: Option<FeatureEdit>,
        /// The faces, edges and vertices the user marked in the report, in the user's order.
        objects: Vec<NameId>,
    },
    /// A request of an assembly document.
    Assembly {
        /// What is asked.
        request: AssemblyRequest,
    },
}

/// A body with the name a file written for other systems gives it, e.g. in [`RequestBody::ExportStep`]: the text the
/// user sees for the body, which the UI words, as the kernel has no text for the user.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct NamedBody {
    /// The body.
    pub body: NameId,
    /// Its name in the file.
    pub name: String,
}

/// How accurately an STL file holds the solids ([`RequestBody::ExportStl`]).
///
/// Invariant (checked by the kernel, which refuses a request that violates it as a bad request): the fraction or the
/// deviation and the angle are positive and finite.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct StlAccuracyView {
    /// The largest deviation of the file from the solids.
    pub deviation: StlDeviationView,
    /// The largest angle between the normals of neighbouring points of a mesh, in rad.
    pub angle: f64,
}

/// The largest deviation of an STL file from the solids.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum StlDeviationView {
    /// A fraction of the diagonal of the box of the solids of the file, e.g. 1/2500.
    Relative {
        /// The fraction.
        fraction: f64,
    },
    /// A length.
    Absolute {
        /// The length in mm.
        mm: f64,
    },
}

/// The form of an STL file.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum StlFormatView {
    /// Binary: 50 bytes per triangle.
    Binary,
    /// ASCII text, a block per solid with its name.
    Ascii,
}

/// A name of the session with its text, as a bug report keeps it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CapturedName {
    /// Its number in the session.
    pub id: NameId,
    /// Its text as the logs of the kernel write it, e.g. `Extrude 1 · End(…)`; none for a number the session never
    /// gave, which the capture keeps because it reports what it was asked about.
    pub text: Option<String>,
}

/// An object a user marked in a bug report, with what the kernel knows about it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CapturedObject {
    /// Its name with its text.
    pub name: CapturedName,
    /// What the kernel knows about it in the state the main view shows, as the inspector of the debug tools shows it;
    /// empty if it is not there (e.g. an object of a preview).
    pub fields: Vec<DebugField>,
}

/// A change of the part's feature list.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum FeatureEdit {
    /// Insert a new feature at the rollback marker; the marker moves behind it.
    Insert {
        /// The feature's parameters.
        spec: FeatureSpec,
        /// The expressions typed for numbers of the spec, at most one per number. Each is evaluated under the
        /// variables of the part, and its value replaces the number in the spec; one that names a variable is kept as
        /// the driver of the number ([`FeatureView::drivers`]).
        expressions: Vec<DriverView>,
    },
    /// Replace the parameters of a feature; its name stays.
    Replace {
        /// The feature.
        feature: NameId,
        /// Its new parameters, of the same kind.
        spec: FeatureSpec,
        /// The expressions typed for numbers of the spec, as for [`FeatureEdit::Insert`]. They replace the drivers of
        /// the feature as a whole: a number without an expression here has none afterwards.
        expressions: Vec<DriverView>,
    },
    /// Delete a feature.
    Remove {
        /// The feature.
        feature: NameId,
    },
    /// Move a feature to another position in the list.
    Move {
        /// The feature.
        feature: NameId,
        /// Its position afterwards, counted in the list without it.
        to: u32,
    },
    /// Suppress a feature or bring it back.
    Suppress {
        /// The feature.
        feature: NameId,
        /// Whether it is suppressed afterwards.
        suppressed: bool,
    },
    /// Hide the sketch of a sketch feature or the plane of a plane feature in the views, or show it again. Nothing is
    /// regenerated: a hidden sketch keeps its regions, which features go on using, and sketches go on lying on a
    /// hidden plane.
    Hide {
        /// The sketch or plane feature.
        feature: NameId,
        /// Whether its sketch or plane is hidden afterwards.
        hidden: bool,
    },
    /// Several changes as one, e.g. deleting every selected feature: each is applied to the list the one before left,
    /// and the part regenerates once after the last. If one of them is refused, none is applied.
    Several {
        /// The changes, in order; at least one.
        edits: Vec<FeatureEdit>,
    },
    /// Set a look for the part, features or faces, or clear their looks. Nothing is regenerated: a look changes how
    /// faces show, not what they are.
    SetAppearance {
        /// What the look is set for.
        target: AppearanceTarget,
        /// The look; none to clear the looks of the target.
        look: Option<LookView>,
    },
    /// Clear every look of the part. Nothing is regenerated.
    ResetAppearance,
    /// Move the rollback marker: the features behind it are not computed.
    SetRollback {
        /// The number of features before the marker.
        position: u32,
    },
    /// Replace the table of variables and set the values of every number and dimension that follows an expression of
    /// them; the part regenerates from the first feature whose values changed. Refused while a sketch or a cage is
    /// open, and with the error of the table or of a value that is no value of its number.
    SetVariables {
        /// The new table, in the order the user gave it, with the new names.
        variables: Vec<VariableView>,
        /// The variables renamed, as pairs (name in the table of the part, name in `variables`): every driver and
        /// every expression of a dimension that names the first names the second afterwards.
        renames: Vec<[String; 2]>,
    },
}

/// The reply to a request.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct Reply {
    /// The number of the request.
    pub id: u32,
    /// The name nodes the reply refers to that the session has not sent before.
    pub names: Vec<NameNode>,
    /// The answer.
    pub result: ReplyResult,
}

/// The answer to a request: what happened, or why the request failed as a whole.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ReplyResult {
    /// The request was carried out.
    Ok {
        /// What changed.
        body: ReplyBody,
    },
    /// The request failed; nothing changed.
    Failed {
        /// Why.
        error: RequestError,
    },
}

/// What changed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ReplyBody {
    /// The answer to [`RequestBody::Hello`].
    Hello {
        /// The kernel's [`crate::PROTOCOL_VERSION`].
        version: u32,
        /// The version of the kernel's build, e.g. its commit, for bug reports.
        build: String,
        /// The base planes a sketch can be placed on.
        base_planes: Vec<BasePlaneView>,
    },
    /// The part in the kernel's file format. The UI stores it as it is; only the kernel reads it.
    PartFile {
        /// The content of the file.
        content: String,
    },
    /// The answer to [`RequestBody::ExportStep`]: the STEP file. The UI saves it as it is.
    StepFile {
        /// The content of the file.
        content: String,
    },
    /// The answer to [`RequestBody::ExportStl`]: the STL file. The UI saves it as it is.
    StlFile {
        /// The bytes of the file, in the envelope.
        content: U8Buffer,
        /// The number of its triangles.
        triangles: u32,
        /// The largest deviation of the file from the solids, in mm: as asked, or resolved from a fraction of the size.
        deviation: f64,
    },
    /// The answer to [`RequestBody::AddFont`]: the session has the font.
    FontAdded,
    /// The answer to [`RequestBody::Resync`].
    Resynced {
        /// The numbers of the names in this session, in the order asked for.
        names: Vec<NameId>,
    },
    /// The answer to [`RequestBody::CaptureBug`].
    BugCapture {
        /// The applied part, as [`ReplyBody::PartFile`] writes it.
        part: String,
        /// The part with the attempt in it: the open sketch as it is now in place of its feature's sketch, or the
        /// drafted edit applied; none if the user tries nothing, or if the edit could not be applied. Not
        /// regenerated: whoever opens it regenerates it.
        attempted: Option<String>,
        /// Why the drafted edit could not be applied to the part, if it could not; the bug may be just that.
        refused: Option<RequestError>,
        /// The text of every name the drafted edit refers to, for developers: the edit names objects by the numbers
        /// of this session, which mean nothing outside of it.
        names: Vec<CapturedName>,
        /// The objects the user marked, in the order asked for.
        objects: Vec<CapturedObject>,
    },
    /// The part changed (or was regenerated); the views changed with it.
    Part {
        /// The part.
        part: PartView,
        /// The changes of the views.
        views: Vec<ModelView>,
        /// While the part is edited in context and the request changed it or began the edit: the assembly around it.
        around: Option<Box<InContextAround>>,
        /// After the request opened a file of the earlier application: how its translation went; none for every
        /// other reply. Boxed, because almost no reply has it.
        translated: Option<Box<TranslationView>>,
    },
    /// Fitted grid and study marks. An invalid definition reports its error before solving.
    OptimizationGuides {
        /// Geometry of the study, if valid.
        guides: Option<crate::optimization::OptimizationGuidesView>,
        /// The unresolved reference or incompatible study choices, if any.
        error: Option<ErrorView>,
    },
    /// The latest step of an optimization. Request the next one to continue.
    OptimizationProgress {
        /// Current equilibrium and remaining work.
        progress: crate::optimization::OptimizationProgress,
        /// Operation in flight after this preview.
        stage: crate::optimization::OptimizationStage,
        /// Control net being fitted, reduced or checked.
        net: Option<crate::optimization::OptimizationNet>,
        /// The elements of the next equilibrium from the largest size to the smallest, none while no density is
        /// being optimized.
        elements: Option<Vec<crate::optimization::ElementSizeView>>,
        /// One subdivision of the last solved design, absent if its cage could not be displayed.
        mesh: Option<crate::interference::RegionMeshView>,
    },
    /// Samples on the shown meshes, with stress in MPa followed by displacement in mm at each node.
    OptimizationMap {
        /// A lattice on every Face of the result Body.
        faces: Vec<crate::measure::FaceValuesView>,
    },
    /// The answer to [`RequestBody::Preview`]: the part with the change, and where the lengths and angles of the
    /// changed or inserted feature lie.
    Previewed {
        /// The objects that show what the edited feature adds to its input: faces on new surfaces, new construction
        /// planes, points and Curves, and the sketches that are new or lie elsewhere (each by its feature), or the
        /// Faces whose boundary changed if it adds no Surface. Trimming alone leaves a Face out if a new Surface
        /// exists. Later features and mesh quality have no influence.
        changed_objects: Vec<NameId>,
        /// The part with the change, as the feature tree shows it.
        part: PartView,
        /// The changes of the views: the preview view, and for a change of an existing feature the base view.
        views: Vec<ModelView>,
        /// The lengths and angles of the changed or inserted feature with where they lie in the state before it, also
        /// if the feature fails; empty for other changes, for a feature without such numbers, and where the state
        /// before the feature is not computed or the references the locations need do not resolve.
        parameters: Vec<ParameterView>,
        /// Where the manipulator of the motion of a changed or inserted move of faces stands in the state before it:
        /// the frame of the motion at the middle of the faces, moved by the shift. A drag along one of its axes
        /// changes that coordinate of the shift, a turn about one the angle about that axis, a scaling about its
        /// origin the factor. None for other changes and other features, and where the state before the feature is
        /// not computed, its faces do not resolve or their middle is not found. Boxed, because it is larger than the
        /// rest of a reply needs to be for the many replies without it.
        manipulator: Option<Box<FrameView>>,
        /// The connectors of a changed or inserted loft in the state before it, also if the loft fails after its
        /// matching; none for other changes and other features, and where the state before the loft is not computed or
        /// its sections cannot be matched. Boxed, because almost no reply has them.
        connectors: Option<Box<LoftConnectorsView>>,
        /// The markers of the instances of a changed or inserted pattern in the state before it, in the order of their
        /// indices, also if the pattern fails after placing them (e.g. for coinciding instances); empty for other
        /// changes and other features, and where the state before the pattern is not computed or its instances cannot
        /// be placed.
        instances: Vec<InstanceMarkerView>,
        /// The pieces the sheets of a changed or inserted mutual trim cut each other into, those of a sheet one after
        /// the other, or the regions the sheets of a changed or inserted enclose enclose, also if the feature fails
        /// because of what is picked; empty for other changes and other features, and where the state before the
        /// feature is not computed or its sheets cannot be cut.
        pieces: Vec<TrimPieceView>,
        /// The numbers of the seed features of a changed or inserted pattern of features, in the order of the part and
        /// of their numbers, for the user to pick those to vary; empty for other changes, other features and other
        /// seeds.
        seed_parameters: Vec<SeedParameterView>,
        /// The control places of a changed or inserted fillet with courses in the state before it; none for other
        /// changes, other features, a fillet without controls, and where the state before the fillet is not computed
        /// or its controls cannot be placed.
        fillet: Option<FilletPreviewView>,
        /// What a changed or inserted curve feature reports, with the direction of a projection, also if the curve
        /// fails where the direction resolves; none for other changes and other features. Boxed, because it is larger
        /// than the rest of a reply needs to be for the many replies without it.
        curve: Option<Box<CurvePreviewView>>,
        /// The nets of a changed or inserted Freeform, from the state before it; none for other changes, other
        /// features, and where the state before it is not computed or it fails. Boxed, because it is larger than the
        /// rest of a reply needs to be for the many replies without it.
        freeform: Option<Box<FreeformView>>,
        /// The edges of the faces a changed or inserted Freeform rebuilds with their conditions, each once, also where
        /// it fails, so that the user can change what it asks for; empty for other changes and other features, and
        /// where the state before it is not computed.
        freeform_edges: Vec<FreeformEdgeChoiceView>,
    },
    /// The open sketch changed.
    Sketch {
        /// The sketch. Boxed, because it is far larger than the other variants.
        sketch: Box<SketchView>,
        /// The changes of the views; after [`RequestBody::OpenSketch`] the base view of the sketch's feature.
        views: Vec<ModelView>,
    },
    /// The open cage changed (or was opened).
    Subd {
        /// The cage and its surface, as a difference. Boxed, because it is far larger than the other variants.
        subd: Box<SubdView>,
        /// The elements the operations of the request created; empty for a request without operations.
        created: Vec<SubdElement>,
        /// The elements the last tool of the request leaves selected, so that the next drag continues the tool.
        selection: Vec<SubdElement>,
        /// The largest distance, in mm, between the surface of the cage and the geometry a tool of the request put it
        /// on: measured by Match between the boundary curve of the surface and the target; none if no operation of the
        /// request measured one.
        deviation: Option<f64>,
        /// The changes of the views; after [`RequestBody::OpenSubd`] the base view of the feature, which shows what the
        /// cage is drawn among.
        views: Vec<ModelView>,
    },
    /// The answer to [`RequestBody::SelectSubd`].
    SubdSelection {
        /// The elements found, each kind in ascending order of the numbers and images.
        elements: Vec<SubdElement>,
    },
    /// The answer to [`RequestBody::SubdFrame`].
    SubdFrame {
        /// The frame: its origin the centre of the limit points of the selected vertices, its z axis the mean of the normals
        /// of the surface there (the z axis of the world where they cancel), its x axis along the first selected edge
        /// projected into the normal plane (the x axis of the world where there is none), y right-handed.
        frame: FrameView,
    },
    /// The answer to [`RequestBody::SubdInfluence`].
    SubdInfluence {
        /// The numbers of the vertices that move, in ascending order: the selected ones and those that follow. Every image
        /// of a vertex moves with it. Frozen vertices stay and are not listed.
        numbers: U32Buffer,
        /// The share of each, above 0 and at most 1; 1 for the selected ones.
        weights: F32Buffer,
    },
    /// The answer to [`RequestBody::CheckSubd`].
    SubdFindings {
        /// What Check finds.
        findings: SubdFindingsView,
    },
    /// The answer to [`RequestBody::ExportSubdMesh`].
    SubdMesh {
        /// The text of the OBJ file. The UI saves it as it is.
        content: String,
    },
    /// The open cage was closed. After [`RequestBody::FinishSubd`] of an edited cage, and after
    /// [`RequestBody::CancelSubd`] of a feature that is removed with it, the part changed as well.
    SubdClosed {
        /// The part, if it changed.
        part: Option<PartView>,
        /// The changes of the views.
        views: Vec<ModelView>,
        /// While the part is edited in context and it changed: the assembly around it.
        around: Option<Box<InContextAround>>,
    },
    /// The answer to [`RequestBody::Refresh`]: the views again, at the quality asked for.
    Views {
        /// The changes of the views.
        views: Vec<ModelView>,
    },
    /// The answer to [`RequestBody::DimensionCandidates`].
    DimensionCandidates {
        /// The dimensions, in the order the kernel offers them: the first is the one to show first.
        candidates: Vec<DimensionCandidate>,
    },
    /// The answer to [`RequestBody::UnwrapStage`].
    UnwrapStage {
        /// The Faces at the stage asked.
        stage: UnwrapStageView,
    },
    /// The answer to [`RequestBody::SnapPoints`].
    SnapPoints {
        /// The points, in the order the kernel offers them.
        points: Vec<SnapPointView>,
        /// What the curves outside the sketch that were asked about become in it, first those of the model before it,
        /// then those around it; without a curve the sketch takes none of or sees as a point. None for a Surface
        /// Sketch, which has what it takes of the model as its boundary.
        images: Vec<CurveImageView>,
    },
    /// The answer to [`RequestBody::SketchSurroundings`].
    SketchSurroundings {
        /// The faces, the edges and the vertices of the component.
        objects: Vec<SurroundingObjectView>,
    },
    /// The answer to [`RequestBody::Inspect`].
    Inspection {
        /// What the kernel knows about the object.
        inspection: DebugInspection,
    },
    /// The answer to [`RequestBody::MassProperties`].
    MassProperties {
        /// What the bodies measure.
        properties: MassPropertiesView,
    },
    /// The answer to [`RequestBody::Interference`].
    Interference {
        /// The solids checked and the pairs found.
        interference: BodyInterferenceView,
    },
    /// The answer to [`crate::assembly::AssemblyRequest::Interference`].
    AssemblyInterference {
        /// The solids checked and the pairs found.
        interference: AssemblyInterferenceView,
    },
    /// The answer to [`RequestBody::LightestFreeform`].
    LightestFreeform {
        /// The net; none where the finest one the search takes does not stay within the tolerance.
        net: Option<LightestNetView>,
    },
    /// The answer to [`RequestBody::InterferenceRegion`] and to
    /// [`crate::assembly::AssemblyRequest::InterferenceRegion`].
    InterferenceRegion {
        /// The region and the contacts of the pair.
        region: InterferenceRegionView,
    },
    /// The answer to [`RequestBody::Measure`].
    Measure {
        /// What the objects measure.
        measure: MeasureView,
    },
    /// The answer to [`RequestBody::TangentChain`].
    TangentChain {
        /// The objects of the chain in its order, the one asked among them.
        objects: Vec<NameId>,
    },
    /// The answer to [`RequestBody::SketchCopyLosses`].
    SketchCopyLosses {
        /// What the copy would not keep: the derivations held in their order, then the boundary, then the turns; empty
        /// where it keeps everything.
        losses: Vec<CopyLossView>,
    },
    /// The answer to [`RequestBody::SmoothNeighbours`].
    SmoothNeighbours {
        /// The Faces joined to one of the Faces asked along a smooth Edge, none of those asked.
        adjacent: Vec<NameId>,
        /// Every Face joined to the Faces asked through a chain of smooth Edges, nearest first: `adjacent`, then the
        /// Faces one Edge farther, and so on.
        reachable: Vec<NameId>,
    },
    /// The answer to [`RequestBody::PlaneWays`].
    PlaneWays {
        /// Every way, complete and making a plane, at most one of each kind, the one meant first in front; empty if the
        /// objects determine no plane together.
        ways: Vec<PlaneDefinition>,
    },
    /// The answer to [`RequestBody::Direction`].
    Direction {
        /// The direction.
        direction: DirectionView,
    },
    /// The answer to [`RequestBody::Continuity`].
    Continuity {
        /// The continuity of each edge.
        continuity: ContinuityView,
    },
    /// The answer to [`RequestBody::Comb`].
    Comb {
        /// The comb of each object, in the order asked for.
        combs: Vec<CombView>,
    },
    /// The answer to [`RequestBody::CurvatureMap`].
    CurvatureMap {
        /// The curvatures and their ranges.
        map: CurvatureMapView,
    },
    /// The answer to [`RequestBody::NormalMap`].
    NormalMap {
        /// The normals.
        map: NormalMapView,
    },
    /// The answer to [`RequestBody::CurvatureAt`].
    CurvatureAt {
        /// The curvature at the point.
        curvature: CurvatureAtView,
    },
    /// The answer to [`RequestBody::Xray`].
    Xray {
        /// What the kernel holds about the object.
        xray: XrayView,
    },
    /// The answer to [`RequestBody::Evaluate`].
    Evaluated {
        /// The value of the expression as the number stores it, or its error.
        result: EvaluationView,
        /// Whether the expression names a variable, so that a number it is typed for follows it.
        names_variable: bool,
    },
    /// The answer to [`RequestBody::EvaluateVariables`].
    VariablesEvaluated {
        /// Per row its value or its error, in the order of the rows.
        rows: Vec<EvaluationView>,
        /// Per row its expression after the renames.
        expressions: Vec<String>,
    },
    /// The open sketch was closed. After [`RequestBody::FinishSketch`] of an edited sketch the part changed as well.
    SketchClosed {
        /// The part, if it changed.
        part: Option<PartView>,
        /// The changes of the views.
        views: Vec<ModelView>,
        /// While the part is edited in context and it changed: the assembly around it.
        around: Option<Box<InContextAround>>,
    },
    /// The assembly changed, or what is shown of it.
    Assembly {
        /// The assembly.
        assembly: Box<AssemblyView>,
        /// The changes of the meshes of definitions whose geometry or quality changed.
        meshes: Vec<DefinitionMeshes>,
        /// After the request opened or inserted a file of the earlier application: how its translation went; none for
        /// every other reply. Boxed, because almost no reply has it.
        translated: Option<Box<TranslationView>>,
    },
    /// The answer to [`crate::assembly::AssemblyRequest::Drag`] and [`crate::assembly::AssemblyRequest::PreviewMate`]:
    /// the occurrences of the root at the poses of the drag or the preview, and the mates as that solve finds them
    /// (a mate previewed for adding last). The views show them in place of the assembly's until the next reply of the
    /// assembly; the meshes are those sent.
    Placed {
        /// Every occurrence of the root, as in [`AssemblyView::occurrences`].
        occurrences: Vec<OccurrenceView>,
        /// The mates of the root.
        mates: Vec<MateView>,
    },
    /// The answer to [`crate::assembly::AssemblyRequest::MateKinds`].
    MateKinds {
        /// The kinds whose case tables have equations for the pair, in the order of [`MateKindCode`]; never empty.
        kinds: Vec<MateKindCode>,
        /// The kind a new mate of the pair takes: one of `kinds`.
        first: MateKindCode,
    },
    /// The assembly in the kernel's file format. The UI stores it as it is; only the kernel reads it.
    AssemblyFile {
        /// The content of the file.
        content: String,
    },
    /// The answer to [`RequestBody::ExportDefinition`].
    DefinitionFile {
        /// The content of the file.
        content: String,
        /// True for an assembly file, false for a part file.
        assembly: bool,
    },
    /// The answer to [`RequestBody::Bom`]: the rows in the order of the structure.
    Bom {
        /// The rows.
        rows: Vec<BomRowView>,
    },
}

/// The part as the feature tree shows it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct PartView {
    /// The features in the order of regeneration.
    pub features: Vec<FeatureView>,
    /// The number of features before the rollback marker.
    pub rollback: u32,
    /// Whether the session's history has a step to go back to.
    pub can_undo: bool,
    /// Whether the session's history has a step to go forward to.
    pub can_redo: bool,
    /// The looks the part keeps for itself, its features and its faces. Boxed, because it is far larger than the
    /// other fields and the part is in many replies.
    pub appearance: Box<AppearanceView>,
    /// The variables of the part with their values, in the order of its table.
    pub variables: Vec<VariableValueView>,
}

/// A feature in the tree.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FeatureView {
    /// Its name, e.g. `Extrude 1`.
    pub name: NameId,
    /// Its parameters.
    pub spec: FeatureSpec,
    /// Current measurements and iteration history, only for a successfully regenerated optimization.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[ts(optional)]
    pub optimization: Option<Box<crate::optimization::OptimizationReportView>>,
    /// Editable SubD geometry, including a failed edit that can be corrected.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[ts(optional)]
    pub optimization_cages: Option<crate::optimization::OptimizationCagesView>,
    /// The expressions its numbers follow, sorted by the number; the values in `spec` are theirs.
    pub drivers: Vec<DriverView>,
    /// Whether it is suppressed.
    pub suppressed: bool,
    /// Whether the model views omit this construction feature. False for features that cannot be hidden.
    pub hidden: bool,
    /// The first later feature that consumes this input, e.g. the sweep along a Helix. The tree nests the input
    /// inside that feature. None if no feature consumes it.
    pub consumed_by: Option<NameId>,
    /// How its last regeneration went.
    pub status: FeatureStatus,
    /// What it said about its result, as data: codes such as `Sweep.SelfIntersecting`, which the UI's translations look
    /// up under `warning.`. Empty for almost every feature, and for one not computed.
    pub warnings: Vec<ErrorView>,
}

/// How a feature's last regeneration went.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum FeatureStatus {
    /// It was computed.
    Ok,
    /// It failed; the features after it were not computed.
    Failed {
        /// Why, as data.
        error: ErrorView,
    },
    /// It was not computed: it is behind the rollback marker, or behind a failed feature.
    NotComputed,
}

/// A base plane with its coordinate system, for drawing and picking it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct BasePlaneView {
    /// Which plane.
    pub plane: BasePlane,
    /// Its coordinate system; the plane is z = 0.
    pub frame: FrameView,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_request_carries_the_quality_of_its_meshes_or_null_for_the_default() {
        let quality = MeshQualityView {
            chord: 0.125,
            angle: 0.2,
        };
        let request = Request {
            id: 7,
            body: RequestBody::Preview {
                edit: FeatureEdit::Remove { feature: NameId(3) },
                quality: Some(quality),
            },
        };
        let json = serde_json::to_string(&request).expect("serializes");
        assert!(json.contains(r#""quality":{"chord":0.125,"angle":0.2}"#), "{json}");
        assert_eq!(serde_json::from_str::<Request>(&json).expect("parses"), request);
        let undo = RequestBody::Undo { quality: None };
        let json = serde_json::to_string(&undo).expect("serializes");
        assert_eq!(json, r#"{"type":"undo","quality":null}"#);
        assert_eq!(serde_json::from_str::<RequestBody>(&json).expect("parses"), undo);
        let refresh = RequestBody::Refresh { quality };
        let json = serde_json::to_string(&refresh).expect("serializes");
        assert_eq!(json, r#"{"type":"refresh","quality":{"chord":0.125,"angle":0.2}}"#);
        assert_eq!(serde_json::from_str::<RequestBody>(&json).expect("parses"), refresh);
        let views = ReplyBody::Views { views: Vec::new() };
        let json = serde_json::to_string(&views).expect("serializes");
        assert_eq!(json, r#"{"type":"views","views":[]}"#);
    }

    #[test]
    fn an_stl_request_names_its_deviation_by_its_type_and_its_format_in_lower_case() {
        let request = RequestBody::ExportStl {
            bodies: vec![NamedBody {
                body: NameId(4),
                name: "Body 1".to_string(),
            }],
            accuracy: StlAccuracyView {
                deviation: StlDeviationView::Relative { fraction: 0.0004 },
                angle: 0.3,
            },
            format: StlFormatView::Ascii,
        };
        let json = serde_json::to_string(&request).expect("serializes");
        assert_eq!(
            json,
            concat!(
                r#"{"type":"exportStl","bodies":[{"body":4,"name":"Body 1"}],"#,
                r#""accuracy":{"deviation":{"type":"relative","fraction":0.0004},"angle":0.3},"format":"ascii"}"#
            )
        );
        assert_eq!(serde_json::from_str::<RequestBody>(&json).expect("parses"), request);
        let absolute = StlDeviationView::Absolute { mm: 0.01 };
        let json = serde_json::to_string(&absolute).expect("serializes");
        assert_eq!(json, r#"{"type":"absolute","mm":0.01}"#);
        assert_eq!(
            serde_json::to_string(&StlFormatView::Binary).expect("serializes"),
            r#""binary""#
        );
    }
}
