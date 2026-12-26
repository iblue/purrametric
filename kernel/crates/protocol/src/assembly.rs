//! The assembly document on the wire: what the requests of an assembly carry and what its replies show.
//!
//! An assembly places definitions (parts, assemblies and the mirror images of parts and assemblies) by poses. A
//! definition is sent by its id, which is unique in the session's document; an object of an assembly (a component, a
//! pattern, a mirror, an exploded view, a step) by the [`NameId`] of its name, and an occurrence by the path of the
//! component names from the root assembly down. The meshes of a definition are sent once per revision and shown once
//! per occurrence under its pose. A mate relates two objects of occurrences (or base objects of the assembly); the
//! kernel solves the mates at every change and reports the state of every mate and component.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::appearance::LookView;
use crate::error::ErrorView;
use crate::feature::{
    AxisChoice, BaseAxis, BasePlane, CircularDirection, CircularSecond, InstanceIndex, LinearDirection,
};
use crate::interference::{InterferenceOptionsView, OccurrenceSolidView};
use crate::model::{MeshQualityView, ModelView};
use crate::name::NameId;

/// What the UI asks of an assembly document. Every request that changes the assembly or what is shown of it is
/// answered by [`crate::part::ReplyBody::Assembly`]; while a part is edited in context, the requests that change the
/// assembly are refused but those of the edit.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum AssemblyRequest {
    /// Replace the session's document by an assembly without components. The reply is [`crate::part::ReplyBody::Assembly`], as
    /// for every request of an assembly that changes it.
    NewAssembly {
        /// The name the user gives the assembly.
        label: String,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Replace the session's document by an assembly read from the kernel's file format, and regenerate it, or by
    /// the translation of a located assembly file of the earlier application, whose reply says where the translations
    /// of its parts ended ([`crate::part::ReplyBody::Assembly`], `translated`). A file of the earlier application
    /// that is not located, or that the translation refuses as a whole, is refused with `Translation.<variant>`
    /// ([`crate::error::RequestError::Refused`]).
    OpenAssembly {
        /// The content of a file written by [`AssemblyRequest::SaveAssembly`], or of a located assembly file of the
        /// earlier application.
        content: String,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Write the session's assembly in the kernel's file format, the part edited in context as
    /// [`crate::part::RequestBody::SavePart`] writes a part. The reply is [`crate::part::ReplyBody::AssemblyFile`].
    SaveAssembly,
    /// Add a component to the root assembly, placed (not fixed) with its origin at a point.
    InsertComponent {
        /// Its definition.
        source: ComponentSource,
        /// Where its origin goes, in mm.
        at: [f64; 3],
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Add an empty part as a new definition and a fixed component of it with its origin at a point, and edit it in
    /// context. The reply is [`crate::part::ReplyBody::Part`] with the assembly around it.
    NewComponent {
        /// The name the user gives the part.
        label: String,
        /// Where its origin goes, in mm.
        at: [f64; 3],
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Give a component of the root a definition of its own with the content of its old one.
    MakeIndependent {
        /// The component.
        component: NameId,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Change the flags or the look of a component of the root; what is none stays.
    SetComponent {
        /// The component.
        component: NameId,
        /// Fixed or placed.
        fixed: Option<bool>,
        /// Suppressed.
        suppressed: Option<bool>,
        /// Hidden.
        hidden: Option<bool>,
        /// The look.
        look: Option<LookChange>,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Delete components of the root, and with them the patterns and mirrors of which they were all the seeds.
    DeleteComponents {
        /// The components.
        components: Vec<NameId>,
        /// Delete the mates with a reference in them as well; else they stay with their references lost.
        with_mates: bool,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Let a component of the root place another definition; references to it are resolved again by name.
    ReplaceDefinition {
        /// The component.
        component: NameId,
        /// The definition.
        source: ComponentSource,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Move a component of the root by a motion after its pose, as far as its mates allow; the other free components
    /// move least.
    MoveComponent {
        /// The component.
        component: NameId,
        /// The motion.
        motion: ComponentMotion,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Add a component pattern to the root.
    AddComponentPattern {
        /// What it is made of.
        spec: ComponentPatternSpec,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Change a component pattern of the root; its kind stays.
    EditComponentPattern {
        /// The pattern.
        pattern: NameId,
        /// What it is made of now.
        spec: ComponentPatternSpec,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Add a component mirror to the root.
    AddComponentMirror {
        /// What it is made of.
        spec: ComponentMirrorSpec,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Change a component mirror of the root.
    EditComponentMirror {
        /// The mirror.
        mirror: NameId,
        /// What it is made of now.
        spec: ComponentMirrorSpec,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Delete a component pattern, a component mirror, an exploded view or a step of one, of the root.
    DeleteAssemblyObject {
        /// Its name.
        name: NameId,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Add an exploded view without steps to the root.
    AddExplodedView {
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Add a step at the end of an exploded view, or change one of its steps.
    EditExplodeStep {
        /// The exploded view.
        view: NameId,
        /// The step to change; none to add one.
        step: Option<NameId>,
        /// What it moves; at least one.
        moved: Vec<MovedView>,
        /// How.
        motion: ExplodeMotionView,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Show an exploded view, or none for the assembled poses. Only what is shown changes.
    ShowExploded {
        /// The exploded view.
        view: Option<NameId>,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// The bill of materials of the assembly. Changes nothing. The reply is [`crate::part::ReplyBody::Bom`].
    Bom {
        /// Its structure.
        structure: BomStructureView,
    },
    /// Which solids of the occurrences of `scope` share volume and, with the option, which touch, at their poses in
    /// the root. Changes nothing. The reply is [`crate::part::ReplyBody::AssemblyInterference`]. A path of `scope`
    /// that names no occurrence is refused with `Reference.Lost` and the path up to its first name that names none.
    Interference {
        /// The occurrences checked, each with those under it, as paths of component names from the root; none for
        /// every occurrence.
        scope: Vec<Vec<NameId>>,
        /// What is listed and which solids are taken.
        options: InterferenceOptionsView,
    },
    /// The region two solids of occurrences share and where they touch, as meshes and polylines in the root's
    /// coordinates for the view of their pair. Changes nothing. The reply is
    /// [`crate::part::ReplyBody::InterferenceRegion`]. A path that does not reach an occurrence of a part is refused
    /// as a reference through it is (`Reference.Lost`, `Reference.Suppressed`, `Component.NotAPart`), a body its
    /// definition does not have with `Reference.Lost`, a sheet with `Reference.WrongKind`, and a pair whose
    /// classification fails with the code of the undecided pair (`Interference.Undecided.…`).
    InterferenceRegion {
        /// The first solid.
        a: OccurrenceSolidView,
        /// The second solid.
        b: OccurrenceSolidView,
        /// The quality of the meshes and polylines; the default if none.
        quality: Option<MeshQualityView>,
    },
    /// Edit the part at the end of an occurrence in context: the requests of a part act on its definition, and
    /// every change is a step of the assembly's history. The reply is [`crate::part::ReplyBody::Part`] with the assembly around it.
    EditInContext {
        /// The occurrence.
        path: Vec<NameId>,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// End the edit in context.
    ExitInContext {
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// While a part is edited in context: add a construction plane fixed where a planar face or a plane of another
    /// occurrence lies, in the part's coordinates, and link it to its source. The reply is
    /// [`crate::part::ReplyBody::Part`] with the assembly around it.
    AddInContextPlane {
        /// The face or plane.
        source: OccurrenceReferenceView,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Take the in-context values of a definition from their sources again, at the current poses: its planes, and what
    /// its sketches took from other components. What cannot be brought up to date stays as it is and is among the
    /// problems of the view ([`AssemblyView::problems`], `InContext.Lost.…`) as long as this step is shown.
    UpdateInContext {
        /// The definition.
        definition: u32,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Replace the content of a definition taken from the library by the library's content now.
    UpdateFromLibrary {
        /// The definition.
        definition: u32,
        /// The content of the library entry, a file of the definition's kind.
        content: String,
        /// The hash of that content, as 16 hexadecimal digits.
        hash: String,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Add a mate to the root. Where the alignment or the side is none, the kernel chooses the one under which the
    /// mate is nearer to holding as the components lie.
    AddMate {
        /// What it relates and how.
        spec: MateSpec,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Change a mate of the root; it keeps its name and its suppression.
    EditMate {
        /// The mate.
        mate: NameId,
        /// What it relates and how now.
        spec: MateSpec,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Delete mates of the root.
    DeleteMates {
        /// The mates.
        mates: Vec<NameId>,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Suppress a mate of the root or take its suppression back.
    SuppressMate {
        /// The mate.
        mate: NameId,
        /// Suppressed.
        suppressed: bool,
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Where the components would go with a mate added or edited, without changing the assembly. The reply is
    /// [`crate::part::ReplyBody::Placed`].
    PreviewMate {
        /// The mate to change; none to add one.
        mate: Option<NameId>,
        /// What it relates and how.
        spec: MateSpec,
    },
    /// The kinds a mate between two references can have, by the case tables of the kinds, and the kind a new mate
    /// between them takes first. Changes nothing. The reply is [`crate::part::ReplyBody::MateKinds`].
    MateKinds {
        /// The first reference.
        a: MateReferenceView,
        /// The second reference.
        b: MateReferenceView,
    },
    /// Pull a point of an occurrence towards the pointer as far as the mates allow, the other free components moving
    /// least: one frame of a drag. The poses are kept for the next frame but are no step of the history until
    /// [`AssemblyRequest::EndDrag`]. The reply is [`crate::part::ReplyBody::Placed`].
    Drag {
        /// The occurrence grabbed; its first name is the component of the root that moves.
        path: Vec<NameId>,
        /// The point grabbed, in the coordinates of the occurrence's definition, in mm.
        grab: [f64; 3],
        /// A point of the pointer's ray, in mm.
        origin: [f64; 3],
        /// The direction of the pointer's ray; not zero.
        direction: [f64; 3],
    },
    /// End a drag: its last poses become a step of the history. Without a drag, nothing changes.
    EndDrag {
        /// The quality of the meshes; none for the kernel's default.
        quality: Option<MeshQualityView>,
    },
    /// Write a definition as a file of its own: a part file, or an assembly file with the definition as its root.
    /// Changes nothing. The reply is [`crate::part::ReplyBody::DefinitionFile`].
    ExportDefinition {
        /// The definition.
        definition: u32,
    },
}

/// A pose: the rigid motion from the coordinates of a definition into those of the assembly, as the columns of its
/// matrix. `x`, `y` and `z` are orthonormal and right-handed.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct PoseView {
    /// Where the origin of the definition lies, in mm.
    pub origin: [f64; 3],
    /// The direction of the definition's x axis.
    pub x: [f64; 3],
    /// The direction of the definition's y axis.
    pub y: [f64; 3],
    /// The direction of the definition's z axis.
    pub z: [f64; 3],
}

/// A rigid motion the UI asks to apply to a component after its pose, e.g. by the handles of the move gizmo.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ComponentMotion {
    /// A shift, in mm.
    Translate {
        /// The vector of the shift.
        shift: [f64; 3],
    },
    /// A turn about an axis, right-handed.
    Rotate {
        /// A point of the axis, in mm.
        origin: [f64; 3],
        /// The direction of the axis; not zero.
        axis: [f64; 3],
        /// In rad.
        angle: f64,
    },
}

/// Where the definition of a new component comes from.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ComponentSource {
    /// A part or an assembly file. A content the document already has reuses that definition.
    File {
        /// The content of the file, as the kernel wrote it, or of a located file of the earlier application, which is
        /// translated: the reply says where its translation ended ([`crate::part::ReplyBody::Assembly`],
        /// `translated`).
        content: String,
        /// The name the user gives the part, shown as it is typed; for an assembly file its own root's label is kept.
        label: String,
        /// Where the file was taken from, if from the library.
        library: Option<LibrarySource>,
    },
    /// A definition of the document.
    Existing {
        /// Its id.
        definition: u32,
    },
}

/// Where a definition was taken from: an entry of the library and the hash of its content then.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct LibrarySource {
    /// The name of the entry in the library.
    pub library: String,
    /// The hash of the content, as 16 hexadecimal digits.
    pub hash: String,
}

/// A reference through an occurrence: the path of component names from the root down, and an object of the
/// definition at its end; no object names the occurrence as a whole.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct OccurrenceReferenceView {
    /// The path, at least one name.
    pub path: Vec<NameId>,
    /// The object in the definition at the end of the path.
    pub reference: Option<NameId>,
}

/// A base object of a definition or of the assembly.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum BaseGeometryView {
    /// A base plane.
    Plane {
        /// Which.
        plane: BasePlane,
    },
    /// A base axis.
    Axis {
        /// Which.
        axis: BaseAxis,
    },
    /// The origin.
    Origin,
}

/// What a side of a mate refers to.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum MateReferenceView {
    /// A base object of the root assembly.
    Assembly {
        /// Which.
        base: BaseGeometryView,
    },
    /// A base object of the definition of an occurrence.
    Base {
        /// The occurrence.
        path: Vec<NameId>,
        /// Which.
        base: BaseGeometryView,
    },
    /// An object of an occurrence; for a lock, the occurrence as a whole.
    On {
        /// The occurrence and the object.
        source: OccurrenceReferenceView,
    },
}

/// The kind of a mate with its parameters and its references beyond the first two.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum MateKindView {
    /// The lower-dimensional element lies in the other; elements of the same dimension coincide.
    Coincident,
    /// The centres or axes coincide.
    Concentric,
    /// The directions are parallel.
    Parallel,
    /// The directions are perpendicular.
    Perpendicular,
    /// The surfaces touch.
    Tangent,
    /// The elements lie at a distance.
    Distance {
        /// In mm, at least 0.
        distance: f64,
    },
    /// The directions enclose an angle.
    Angle {
        /// In rad, in [0, π].
        angle: f64,
    },
    /// The relative pose of the two occurrences stays as it is when the mate is added.
    Lock,
    /// B coincides with the mirror image of A in the plane.
    Symmetric {
        /// The plane of symmetry: a plane or a planar face of any occurrence, or a base plane.
        plane: MateReferenceView,
    },
    /// The tab (A, or the faces A and A2) is centred in the groove between the faces B and B2.
    Width {
        /// The second face of a tab of two faces, in the occurrence of A.
        a2: Option<MateReferenceView>,
        /// The second face of the groove, in the occurrence of B.
        b2: MateReferenceView,
    },
    /// The centre of A's profile lies on the normal through the centre of B's profile at the offset.
    ProfileCentre {
        /// In mm, of any sign.
        offset: f64,
    },
    /// The point A lies on the path that begins with B.
    Path {
        /// The further pieces of the path, in the occurrence of B.
        further: Vec<MateReferenceView>,
        /// Where along the path the point is.
        along: AlongView,
    },
    /// The travel of B along its direction is the ratio times the travel of A, each from where the solve starts.
    LinearCoupler {
        /// Not 0.
        ratio: f64,
        /// The occurrence A's travel is measured in; the assembly where none.
        a_reference: Option<MateReferenceView>,
        /// The occurrence B's travel is measured in; the assembly where none.
        b_reference: Option<MateReferenceView>,
    },
    /// The axes A and B are concentric and the planes A2 and B2 coincide: A turns about B's axis.
    Hinge {
        /// The plane of A, in the occurrence of A.
        a2: MateReferenceView,
        /// The plane of B, in the occurrence of B.
        b2: MateReferenceView,
        /// The faces or planes across the axis, of A and of B, whose angle the limits hold; none without limits.
        stops: Option<[MateReferenceView; 2]>,
        /// Whether the planes face the same way or each other; chosen as they lie where none.
        planes: Option<AlignmentView>,
    },
    /// The pin A stands in the slot between the end faces B and B2.
    Slot {
        /// The second end of the slot, in the occurrence of B.
        b2: MateReferenceView,
        /// Where along the slot the pin is.
        along: AlongView,
    },
    /// The follower A touches the cam whose faces begin with B.
    Cam {
        /// The further faces of the cam, in the occurrence of B.
        further: Vec<MateReferenceView>,
    },
    /// A turns the ratio times as far as B, the other way about aligned axes.
    Gear {
        /// Teeth of B over teeth of A, > 0.
        ratio: f64,
        /// The same way instead.
        reverse: bool,
    },
    /// The rack B travels the distance per revolution of the pinion A.
    RackPinion {
        /// In mm, > 0.
        per_revolution: f64,
        /// The other way along the rack's direction.
        reverse: bool,
    },
    /// A advances along B's axis by the pitch per turn about it, right-handed.
    Screw {
        /// In mm per revolution, > 0.
        pitch: f64,
        /// Left-handed instead.
        reverse: bool,
    },
    /// The pins of a cross between the shafts A and B stay perpendicular; the pins are taken when the mate is added.
    UniversalJoint,
}

/// Where along its path the point of a path mate is, or a pin along its slot.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum AlongView {
    /// Anywhere between the ends.
    Free,
    /// At this length of the path from its start, or from the slot's first end.
    Distance {
        /// In mm, at least 0.
        distance: f64,
    },
    /// At this share of the length of the path or the slot.
    Share {
        /// In [0, 1].
        share: f64,
    },
}

/// The kind of a mate without its parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum MateKindCode {
    /// [`MateKindView::Coincident`].
    Coincident,
    /// [`MateKindView::Concentric`].
    Concentric,
    /// [`MateKindView::Parallel`].
    Parallel,
    /// [`MateKindView::Perpendicular`].
    Perpendicular,
    /// [`MateKindView::Tangent`].
    Tangent,
    /// [`MateKindView::Distance`].
    Distance,
    /// [`MateKindView::Angle`].
    Angle,
    /// [`MateKindView::Lock`].
    Lock,
    /// [`MateKindView::Symmetric`].
    Symmetric,
    /// [`MateKindView::Width`].
    Width,
    /// [`MateKindView::ProfileCentre`].
    ProfileCentre,
    /// [`MateKindView::Path`].
    Path,
    /// [`MateKindView::LinearCoupler`].
    LinearCoupler,
    /// [`MateKindView::Hinge`].
    Hinge,
    /// [`MateKindView::Slot`].
    Slot,
    /// [`MateKindView::Cam`].
    Cam,
    /// [`MateKindView::Gear`].
    Gear,
    /// [`MateKindView::RackPinion`].
    RackPinion,
    /// [`MateKindView::Screw`].
    Screw,
    /// [`MateKindView::UniversalJoint`].
    UniversalJoint,
}

/// Whether two directions a mate relates point the same way or opposite ways.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum AlignmentView {
    /// The same way.
    Aligned,
    /// Opposite ways.
    AntiAligned,
}

/// The side of a signed distance, or outside and inside of a tangency of two round surfaces.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SideView {
    /// The positive side; outside.
    Positive,
    /// The negative side; inside.
    Negative,
}

/// What a mate relates and how.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct MateSpec {
    /// The kind, its parameters and its further references.
    pub kind: MateKindView,
    /// The first side.
    pub a: MateReferenceView,
    /// The second side.
    pub b: MateReferenceView,
    /// The alignment; none for the kernel to choose it, or where the kind relates no directions.
    pub alignment: Option<AlignmentView>,
    /// The side; none for the kernel to choose it, or where the kind has none.
    pub side: Option<SideView>,
    /// For a distance or an angle: the range its measure is kept in instead of its value, [min, max].
    pub limits: Option<[f64; 2]>,
}

/// The state of a mate after the solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum MateStatusView {
    /// It holds.
    Holds,
    /// It holds, and the other mates hold what it holds.
    Redundant,
    /// No motion makes it hold together with the mates it conflicts with.
    Conflict,
    /// The solve stopped before it held, without a proven conflict.
    Unsolved,
    /// Suppressed, itself or by an occurrence it refers to.
    Suppressed,
    /// Not solved: a reference is lost, or its pair of objects is one it cannot relate.
    Failed,
}

/// A mate of the root assembly.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct MateView {
    /// Its name.
    pub name: NameId,
    /// What it relates and how, with the alignment and side the kernel chose.
    pub spec: MateSpec,
    /// Suppressed by the user.
    pub suppressed: bool,
    /// Its state after the solve.
    pub status: MateStatusView,
    /// Why it fails or is in conflict, if it does.
    pub error: Option<ErrorView>,
}

/// The state of a component after the solve of the assembly it lies in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ComponentStateView {
    /// Fixed or suppressed: the solve does not move it.
    Fixed,
    /// Free with this many degrees of freedom; 0 is fully defined.
    Free {
        /// The degrees of freedom, 0 to 6.
        freedom: u32,
    },
    /// In a group of components whose mates conflict or did not solve: it kept its pose.
    Conflict,
}

/// The layout of a component pattern: that of the pattern feature, its directions and axis chosen in the definition
/// at the end of their carrier paths.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId, N = NameId))]
pub enum ComponentPatternLayout<R = NameId, N = NameId> {
    /// Along one or two directions.
    Linear {
        /// The first direction.
        first: LinearDirection<R, N>,
        /// The second direction, if any.
        second: Option<LinearDirection<R, N>>,
        /// With a second direction: copy only the seeds along it.
        seed_only: bool,
    },
    /// About an axis.
    Circular {
        /// The axis.
        axis: AxisChoice<R, N>,
        /// Reverses the sense of the turn.
        flip: bool,
        /// The first arm.
        first: CircularDirection,
        /// The second arm, if any.
        second: Option<CircularSecond>,
    },
}

/// What a component pattern is made of.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ComponentPatternSpec {
    /// The components it copies, components of the root assembly; at least one.
    pub seeds: Vec<NameId>,
    /// The layout.
    pub layout: ComponentPatternLayout,
    /// Per direction of the layout (the first, the second; the axis of a circular one), the occurrence whose
    /// definition holds the object it is chosen on; none for a base axis.
    pub carriers: Vec<Option<Vec<NameId>>>,
    /// The instances not to place; the seeds are the instance (1, 1).
    pub skip: Vec<InstanceIndex>,
}

/// The plane of a component mirror.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum MirrorPlaneSpec {
    /// A base plane of the assembly.
    Base {
        /// Which.
        plane: BasePlane,
    },
    /// A planar face or a construction plane of an occurrence.
    On {
        /// The occurrence and the object.
        source: OccurrenceReferenceView,
    },
}

/// What a component mirror is made of.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ComponentMirrorSpec {
    /// The components it mirrors, components of the root assembly; at least one.
    pub seeds: Vec<NameId>,
    /// The plane.
    pub plane: MirrorPlaneSpec,
}

/// How a step of an exploded view moves what it moves.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ExplodeMotionView {
    /// Along a direction.
    Translate {
        /// The direction, a unit vector.
        direction: [f64; 3],
        /// The distance, in mm.
        distance: f64,
    },
    /// About an axis, right-handed.
    Rotate {
        /// A point of the axis, in mm.
        origin: [f64; 3],
        /// The direction of the axis, a unit vector.
        axis: [f64; 3],
        /// In rad.
        angle: f64,
    },
    /// Every moved occurrence away from the centre of all of them, by the factor times its distance; above 0.
    Spread {
        /// The factor.
        factor: f64,
    },
}

/// What a step of an exploded view moves: an occurrence, or one body of it.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct MovedView {
    /// The occurrence.
    pub path: Vec<NameId>,
    /// A body of the part at its end; none for the whole occurrence.
    pub body: Option<NameId>,
}

/// A change of a component's look: a look of its own, or none to show its definition's.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct LookChange {
    /// The look.
    pub look: Option<LookView>,
}

/// The structure of a bill of materials.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum BomStructureView {
    /// The definitions the root places directly, a sub-assembly as one row.
    TopLevel,
    /// Every part definition, counted through all levels.
    PartsOnly,
    /// The tree of definitions, each row counted in its parent.
    Indented,
}

/// A row of a bill of materials.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct BomRowView {
    /// The level of nesting, 0 at the top; always 0 but in the indented structure.
    pub level: u32,
    /// The definition.
    pub definition: u32,
    /// How many occurrences that are not suppressed it has, as the structure counts them.
    pub quantity: u32,
    /// The volume of one occurrence's solids, in mm³; none for an assembly or where it does not converge.
    pub volume: Option<f64>,
}

/// What a definition is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum DefinitionKind {
    /// A part.
    Part,
    /// An assembly.
    Assembly,
    /// The mirror image (opposite hand) of a definition.
    Mirror {
        /// The original.
        of: u32,
    },
}

/// A definition of the document.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DefinitionView {
    /// Its id.
    pub id: u32,
    /// The name the user gave it (user data, not i18n).
    pub label: String,
    /// What it is.
    pub kind: DefinitionKind,
    /// Where it was taken from, if from the library.
    pub source: Option<LibrarySource>,
    /// Why its part does not regenerate completely, or why its mirror image is not made: the component shows what
    /// it builds.
    pub failure: Option<DefinitionFailureView>,
}

/// Why a definition does not build completely.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DefinitionFailureView {
    /// The first failing feature of the part; none for a mirror image.
    pub feature: Option<NameId>,
    /// The error.
    pub error: ErrorView,
}

/// Where an occurrence comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum OriginView {
    /// A component, placed by its stored pose.
    Component {
        /// Its instance number, the `k` of `Label<k>`.
        instance: u32,
    },
    /// An instance of a component pattern.
    PatternInstance {
        /// The pattern.
        pattern: NameId,
        /// The seed it copies.
        seed: NameId,
        /// Its index.
        index: InstanceIndex,
    },
    /// A mirrored component.
    Mirrored {
        /// The mirror.
        mirror: NameId,
        /// The seed it mirrors.
        seed: NameId,
    },
}

/// An occurrence of the root assembly: a component at any level of nesting, with its pose in the root.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct OccurrenceView {
    /// The path of component names from the root down.
    pub path: Vec<NameId>,
    /// What it places.
    pub definition: u32,
    /// Its pose in the root, or in the exploded view shown; while a part is edited in context, in the frame of the
    /// occurrence it is edited from (that occurrence's pose inverted, after this one).
    pub pose: PoseView,
    /// Where it comes from.
    pub origin: OriginView,
    /// Fixed: its pose is not moved by a solve.
    pub fixed: bool,
    /// For a component, at any level: its state after the solve of the assembly it lies in; none for a pattern
    /// instance or a mirrored component, whose pose follows its seed's, and before the first solve.
    pub state: Option<ComponentStateView>,
    /// Suppressed, or under a suppressed component: not shown, not counted.
    pub suppressed: bool,
    /// Hidden, or under a hidden component.
    pub hidden: bool,
    /// The look that overrides its definition's, its own or that of a component above it.
    pub look: Option<LookView>,
    /// In the exploded view shown: bodies of its part moved on their own, with their poses in the root.
    pub bodies: Vec<ShownBodyView>,
}

/// A body of an occurrence moved on its own by an exploded view.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ShownBodyView {
    /// The body in the definition.
    pub body: NameId,
    /// Its pose in the root.
    pub pose: PoseView,
}

/// A component pattern of the root assembly.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ComponentPatternView {
    /// Its name.
    pub name: NameId,
    /// What it is made of.
    pub spec: ComponentPatternSpec,
}

/// A component mirror of the root assembly.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ComponentMirrorView {
    /// Its name.
    pub name: NameId,
    /// What it is made of.
    pub spec: ComponentMirrorSpec,
}

/// A step of an exploded view.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ExplodeStepView {
    /// Its name.
    pub name: NameId,
    /// What it moves.
    pub moved: Vec<MovedView>,
    /// How.
    pub motion: ExplodeMotionView,
}

/// An exploded view of the root assembly.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ExplodedViewView {
    /// Its name.
    pub name: NameId,
    /// Its steps, in the order they apply.
    pub steps: Vec<ExplodeStepView>,
}

/// The part edited in context.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct InContextView {
    /// The occurrence it is edited from; its pose is the frame of the part, the frame every pose of the view is in.
    /// The part's own view shows this occurrence.
    pub path: Vec<NameId>,
    /// The part's definition.
    pub definition: u32,
}

/// The assembly document as the tree and the views show it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct AssemblyView {
    /// The root assembly's definition.
    pub root: u32,
    /// Every definition of the document, by id.
    pub definitions: Vec<DefinitionView>,
    /// Every occurrence of the root, depth first: a component before the components inside it.
    pub occurrences: Vec<OccurrenceView>,
    /// The component patterns of the root.
    pub patterns: Vec<ComponentPatternView>,
    /// The component mirrors of the root.
    pub mirrors: Vec<ComponentMirrorView>,
    /// The mates of the root, in their order.
    pub mates: Vec<MateView>,
    /// The exploded views of the root.
    pub explodes: Vec<ExplodedViewView>,
    /// The exploded view shown, if one is.
    pub exploded: Option<NameId>,
    /// Why patterns, mirrors or the exploded view shown place or move nothing, and which in-context values lost their
    /// source or were not brought up to date.
    pub problems: Vec<ErrorView>,
    /// The part edited in context, if one is.
    pub editing: Option<InContextView>,
    /// Whether the session's history has a step to go back to.
    pub can_undo: bool,
    /// Whether the session's history has a step to go forward to.
    pub can_redo: bool,
}

/// The assembly around a part edited in context, as it changed with the part: the occurrences in the frame of the
/// occurrence the part is edited from, and the meshes of the definitions whose build changed, among them the edited
/// part's, so that every other occurrence of it and every mirror image of it shows it as it is now.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct InContextAround {
    /// The assembly.
    pub assembly: AssemblyView,
    /// The changes of the meshes of definitions.
    pub meshes: Vec<DefinitionMeshes>,
}

/// The meshes of a definition: a change of the model view of its bodies in its own coordinates, against what the
/// session sent last for the same definition.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DefinitionMeshes {
    /// The definition.
    pub definition: u32,
    /// The change of its view.
    pub view: ModelView,
}
