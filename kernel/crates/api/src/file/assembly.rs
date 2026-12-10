//! The kernel's file format of an assembly document.
//!
//! An assembly file is JSON:
//!
//! ```text
//! { "format": "purrametric-assembly", "version": 1,
//!   "root": id,                    the assembly the document shows
//!   "next": id,                    the id the next new definition gets
//!   "definitions": [{ "id", "label", "source"?: {library, hash},
//!                     "part": <part file> | "assembly": {…} | "mirror": {"of": id} }, …] }   sorted by id
//!
//! assembly:  { "names", "groups", "counters",           its own table of names, as a part file has one
//!              "components": [{ "name", "definition", "instance", "pose": {"origin", "x", "y"},
//!                               "fixed"?, "suppressed"?, "hidden"?, "appearance"? }],
//!              "patterns"?, "mirrors"?, "mates"?, "explodes"?, "links"?,
//!              "instances": [{definition, next}] }
//!
//! mate:      { "name", "kind", "a": side, "b": side, "distance"? | "angle"? | "relative"?: pose,
//!              "alignment"?: "aligned" | "antiAligned", "side"?: "positive" | "negative",
//!              "limits"?: [min, max], "suppressed"? }
//! side:      { "path"?: [name, …], "reference"?, "base"?: {"type": "plane" | "axis" | "origin", …} }
//! ```
//!
//! A side of a mate is an object of an occurrence (path and reference), an occurrence as a whole (path alone), a base
//! object of an occurrence (path and base) or a base object of the assembly (base alone). A mate has the parameter
//! of its kind and no other: a distance its distance in mm, an angle its angle in radians, a lock the relative pose
//! of its occurrences.
//!
//! The definitions are one table for the whole document: a sub-assembly is an entry of it, not a file inside a file,
//! and a part placed at several levels is stored once. A part definition's content is a complete part file, the same
//! text the part has on its own. A pose stores its origin and its x and y axes as they are (z = x × y); reading checks
//! that they are orthonormal within the angular resolution and does not make them so. The canonical bytes of a
//! content ([`canonical`]) are how two contents compare.

use std::sync::Arc;

use pm_assembly::{
    Alignment, Assembly, AssemblyDocument, AssemblyError, AssemblyObjects, BaseGeometry, Component, ComponentMirror,
    ComponentPattern, Content, Definition, DefinitionId, ExplodeMotion, ExplodeStep, ExplodedView, InContextLink, Mate,
    MateKind, MateReference, MirrorPlane, Moved, OccurrencePath, OccurrenceReference, Pose, Side, Source,
};
use pm_features::BugSink;
use pm_font::FontSource;
use pm_naming::Name;
use pm_numerics::Vec3;
use serde::{Deserialize, Serialize};

use super::{
    AxisFile, CounterFile, FILE_VERSION, GroupFile, LookFile, NameIndex, NameReader, NameWriter, NodeFile, PartFile,
    PatternLayoutFile, PlaneFile, ReferenceFile, counter_files, counters, layout_file, open_part_file, part_file_of,
    reference_file,
};
use crate::errors::Refusal;

/// The value of `format` in an assembly file.
pub const ASSEMBLY_FORMAT: &str = "purrametric-assembly";

/// Why an assembly file is refused, where the reason is the user's to know: codes with data.
#[derive(Clone, Debug)]
pub enum AssemblyFileError {
    /// Not an assembly file: not JSON, or another format.
    Format,
    /// An assembly file of a version this kernel does not read.
    Version {
        /// The version of the file.
        version: u32,
    },
    /// A stored pose that is not a rigid motion without a reflection within the angular resolution, or whose origin
    /// lies outside the model space.
    PoseNotRigid {
        /// The component.
        component: Name,
    },
    /// The definitions break the invariant of a document: a cycle, a missing or an unused definition.
    Document(AssemblyError),
}

/// An assembly file.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct AssemblyDocumentFile {
    format: String,
    version: u32,
    root: u32,
    next: u32,
    definitions: Vec<DefinitionFile>,
}

/// A definition: exactly one of `part`, `assembly` and `mirror`.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct DefinitionFile {
    id: u32,
    label: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    source: Option<SourceFile>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    part: Option<PartFile>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    assembly: Option<AssemblyFile>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    mirror: Option<MirrorFile>,
}

/// Where a definition was taken from.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct SourceFile {
    library: String,
    hash: u64,
}

/// The original of a mirror image.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct MirrorFile {
    of: u32,
}

/// An assembly with its own table of names.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct AssemblyFile {
    names: Vec<NodeFile>,
    groups: Vec<GroupFile>,
    counters: Vec<CounterFile>,
    components: Vec<ComponentFile>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    patterns: Vec<PatternFile>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    mirrors: Vec<ComponentMirrorFile>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    mates: Vec<MateFile>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    explodes: Vec<ExplodedViewFile>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    links: Vec<LinkFile>,
    instances: Vec<InstanceFile>,
}

/// A component.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ComponentFile {
    name: NameIndex,
    definition: u32,
    instance: u32,
    pose: PoseFile,
    #[serde(default, skip_serializing_if = "is_false")]
    fixed: bool,
    #[serde(default, skip_serializing_if = "is_false")]
    suppressed: bool,
    #[serde(default, skip_serializing_if = "is_false")]
    hidden: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    appearance: Option<LookFile>,
}

/// Whether a flag is off, the value it has when absent.
fn is_false(flag: &bool) -> bool {
    !flag
}

/// A pose: the origin and the x and y axes of the definition in the assembly.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct PoseFile {
    origin: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
}

impl PoseFile {
    /// The file form of `pose`.
    fn of(pose: &Pose) -> PoseFile {
        PoseFile {
            origin: pose.origin().into(),
            x: pose.x_axis().into(),
            y: pose.y_axis().into(),
        }
    }

    /// The pose; none if it is not rigid and proper within the angular resolution ([`Pose::from_axes`]).
    fn pose(&self) -> Option<Pose> {
        Pose::from_axes(Vec3::from(self.origin), Vec3::from(self.x), Vec3::from(self.y))
    }
}

/// A mate.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct MateFile {
    name: NameIndex,
    kind: MateKindFile,
    a: MateSideFile,
    b: MateSideFile,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    distance: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    angle: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    relative: Option<PoseFile>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    alignment: Option<AlignmentFile>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    side: Option<SideFile>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    limits: Option<[f64; 2]>,
    #[serde(default, skip_serializing_if = "is_false")]
    suppressed: bool,
}

/// The kind of a mate.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum MateKindFile {
    Coincident,
    Concentric,
    Parallel,
    Perpendicular,
    Tangent,
    Distance,
    Angle,
    Lock,
}

/// A side of a mate: an object of an occurrence (path and reference), an occurrence as a whole (path), a base object
/// of an occurrence (path and base) or of the assembly (base).
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct MateSideFile {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    path: Vec<NameIndex>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    reference: Option<ReferenceFile>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    base: Option<BaseFile>,
}

/// A base object: a base plane, a base axis or the origin.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum BaseFile {
    Plane { plane: PlaneFile },
    Axis { axis: AxisFile },
    Origin,
}

impl BaseFile {
    /// The file form of `base`.
    fn of(base: BaseGeometry) -> BaseFile {
        match base {
            BaseGeometry::Plane(plane) => BaseFile::Plane {
                plane: PlaneFile::of(plane),
            },
            BaseGeometry::Axis(axis) => BaseFile::Axis {
                axis: AxisFile::of(axis),
            },
            BaseGeometry::Origin => BaseFile::Origin,
        }
    }

    /// The base object.
    fn base(self) -> BaseGeometry {
        match self {
            BaseFile::Plane { plane } => BaseGeometry::Plane(plane.plane()),
            BaseFile::Axis { axis } => BaseGeometry::Axis(axis.axis()),
            BaseFile::Origin => BaseGeometry::Origin,
        }
    }
}

/// The alignment of a mate.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum AlignmentFile {
    Aligned,
    AntiAligned,
}

/// The side of a mate.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum SideFile {
    Positive,
    Negative,
}

/// A component pattern.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct PatternFile {
    name: NameIndex,
    seeds: Vec<NameIndex>,
    layout: PatternLayoutFile,
    carriers: Vec<Option<Vec<NameIndex>>>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    skipped: Vec<[u32; 2]>,
}

/// A component mirror.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ComponentMirrorFile {
    name: NameIndex,
    seeds: Vec<NameIndex>,
    plane: MirrorPlaneFile,
}

/// The plane of a component mirror.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum MirrorPlaneFile {
    Base {
        plane: PlaneFile,
    },
    On {
        path: Vec<NameIndex>,
        reference: ReferenceFile,
    },
}

/// An exploded view.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ExplodedViewFile {
    name: NameIndex,
    steps: Vec<ExplodeStepFile>,
}

/// A step of an exploded view.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ExplodeStepFile {
    name: NameIndex,
    moved: Vec<MovedFile>,
    motion: ExplodeMotionFile,
}

/// What a step moves.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct MovedFile {
    path: Vec<NameIndex>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    body: Option<NameIndex>,
}

/// How a step moves.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum ExplodeMotionFile {
    Translate {
        direction: [f64; 3],
        distance: f64,
    },
    Rotate {
        origin: [f64; 3],
        axis: [f64; 3],
        angle: f64,
    },
    Spread {
        factor: f64,
    },
}

/// A link of an in-context value.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct LinkFile {
    definition: u32,
    feature: NameIndex,
    source: Vec<NameIndex>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    reference: Option<ReferenceFile>,
    edited_from: Vec<NameIndex>,
}

/// The next instance number of a definition.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct InstanceFile {
    definition: u32,
    next: u32,
}

/// The content of an assembly file of `document`, as this kernel writes it.
///
/// # Cost
/// O(size of the definitions): every part file and assembly written once.
pub fn write_assembly(document: &AssemblyDocument) -> String {
    let file = AssemblyDocumentFile {
        format: ASSEMBLY_FORMAT.to_string(),
        version: FILE_VERSION,
        root: document.root().0,
        next: document.next_id().0,
        definitions: document
            .definitions()
            .map(|(id, definition)| definition_file(id, definition))
            .collect(),
    };
    serde_json::to_string(&file).expect("an assembly file serializes to JSON")
}

/// The canonical bytes of a content: how this kernel writes it, without the id, label and source of its
/// definition. Two contents are the same if these bytes are equal.
///
/// # Cost
/// As writing the content.
pub fn canonical(content: &Content) -> Vec<u8> {
    let (part, assembly, mirror) = content_files(content);
    let file = DefinitionFile {
        id: 0,
        label: String::new(),
        source: None,
        part,
        assembly,
        mirror,
    };
    serde_json::to_vec(&file).expect("a definition serializes to JSON")
}

/// The file of the definition `definition` of id `id`.
fn definition_file(id: DefinitionId, definition: &Definition) -> DefinitionFile {
    let (part, assembly, mirror) = content_files(&definition.content);
    DefinitionFile {
        id: id.0,
        label: definition.label.clone(),
        source: definition.source.as_ref().map(|s| SourceFile {
            library: s.library.clone(),
            hash: s.hash,
        }),
        part,
        assembly,
        mirror,
    }
}

/// The file of a content: one of the three set.
fn content_files(content: &Content) -> (Option<PartFile>, Option<AssemblyFile>, Option<MirrorFile>) {
    match content {
        Content::Part(part) => (Some(part_file_of(part)), None, None),
        Content::Assembly(assembly) => (None, Some(assembly_file(assembly)), None),
        Content::Mirror { of } => (None, None, Some(MirrorFile { of: of.0 })),
    }
}

/// The file of an assembly.
fn assembly_file(assembly: &Assembly) -> AssemblyFile {
    let mut table = NameWriter::default();
    let path = |p: &OccurrencePath, table: &mut NameWriter| p.names().iter().map(|n| table.name(n)).collect();
    let components = assembly
        .components()
        .iter()
        .map(|c| ComponentFile {
            name: table.name(&c.name),
            definition: c.definition.0,
            instance: c.instance,
            pose: PoseFile::of(&c.pose),
            fixed: c.fixed,
            suppressed: c.suppressed,
            hidden: c.hidden,
            appearance: c.appearance.as_ref().map(LookFile::of),
        })
        .collect();
    let patterns = assembly
        .patterns()
        .iter()
        .map(|p| PatternFile {
            name: table.name(&p.name),
            seeds: p.seeds.iter().map(|s| table.name(s)).collect(),
            layout: layout_file(&p.layout, &mut table),
            carriers: p
                .carriers
                .iter()
                .map(|c| c.as_ref().map(|c| path(c, &mut table)))
                .collect(),
            skipped: p.skipped.iter().map(|&(i, j)| [i, j]).collect(),
        })
        .collect();
    let mirrors = assembly
        .mirrors()
        .iter()
        .map(|m| ComponentMirrorFile {
            name: table.name(&m.name),
            seeds: m.seeds.iter().map(|s| table.name(s)).collect(),
            plane: match &m.plane {
                MirrorPlane::Base(plane) => MirrorPlaneFile::Base {
                    plane: PlaneFile::of(*plane),
                },
                MirrorPlane::On(on) => MirrorPlaneFile::On {
                    path: path(&on.path, &mut table),
                    reference: reference_file(
                        on.reference.as_ref().expect("a plane on an occurrence has a reference"),
                        &mut table,
                    ),
                },
            },
        })
        .collect();
    let mates = assembly.mates().iter().map(|m| mate_file(m, &mut table)).collect();
    let explodes = assembly
        .explodes()
        .iter()
        .map(|v| ExplodedViewFile {
            name: table.name(&v.name),
            steps: v
                .steps
                .iter()
                .map(|s| ExplodeStepFile {
                    name: table.name(&s.name),
                    moved: s
                        .moved
                        .iter()
                        .map(|m| MovedFile {
                            path: path(&m.path, &mut table),
                            body: m.body.as_ref().map(|b| table.name(b)),
                        })
                        .collect(),
                    motion: match s.motion {
                        ExplodeMotion::Translate { direction, distance } => ExplodeMotionFile::Translate {
                            direction: direction.into(),
                            distance,
                        },
                        ExplodeMotion::Rotate { origin, axis, angle } => ExplodeMotionFile::Rotate {
                            origin: origin.into(),
                            axis: axis.into(),
                            angle,
                        },
                        ExplodeMotion::Spread { factor } => ExplodeMotionFile::Spread { factor },
                    },
                })
                .collect(),
        })
        .collect();
    let links = assembly
        .links()
        .iter()
        .map(|l| LinkFile {
            definition: l.definition.0,
            feature: table.name(&l.feature),
            source: path(&l.source.path, &mut table),
            reference: l.source.reference.as_ref().map(|r| reference_file(r, &mut table)),
            edited_from: path(&l.edited_from, &mut table),
        })
        .collect();
    let (names, groups) = table.finish();
    AssemblyFile {
        names,
        groups,
        counters: counter_files(assembly.counters()),
        components,
        patterns,
        mirrors,
        mates,
        explodes,
        links,
        instances: assembly
            .instances()
            .iter()
            .map(|&(definition, next)| InstanceFile {
                definition: definition.0,
                next,
            })
            .collect(),
    }
}

/// The file of the mate `mate`, its names written to `table`.
fn mate_file(mate: &Mate, table: &mut NameWriter) -> MateFile {
    let side = |r: &MateReference, table: &mut NameWriter| {
        let path = |p: &OccurrencePath, table: &mut NameWriter| p.names().iter().map(|n| table.name(n)).collect();
        match r {
            MateReference::Assembly(base) => MateSideFile {
                path: Vec::new(),
                reference: None,
                base: Some(BaseFile::of(*base)),
            },
            MateReference::Base { path: p, base } => MateSideFile {
                path: path(p, table),
                reference: None,
                base: Some(BaseFile::of(*base)),
            },
            MateReference::On(on) => MateSideFile {
                path: path(&on.path, table),
                reference: on.reference.as_ref().map(|r| reference_file(r, table)),
                base: None,
            },
        }
    };
    let name = table.name(&mate.name);
    let [a, b] = mate.kind.references();
    let (a, b) = (side(a, table), side(b, table));
    let (kind, distance, angle, relative) = match &mate.kind {
        MateKind::Coincident { .. } => (MateKindFile::Coincident, None, None, None),
        MateKind::Concentric { .. } => (MateKindFile::Concentric, None, None, None),
        MateKind::Parallel { .. } => (MateKindFile::Parallel, None, None, None),
        MateKind::Perpendicular { .. } => (MateKindFile::Perpendicular, None, None, None),
        MateKind::Tangent { .. } => (MateKindFile::Tangent, None, None, None),
        MateKind::Distance { distance, .. } => (MateKindFile::Distance, Some(*distance), None, None),
        MateKind::Angle { angle, .. } => (MateKindFile::Angle, None, Some(*angle), None),
        MateKind::Lock { relative, .. } => (MateKindFile::Lock, None, None, Some(PoseFile::of(relative))),
    };
    MateFile {
        name,
        kind,
        a,
        b,
        distance,
        angle,
        relative,
        alignment: mate.alignment.map(|a| match a {
            Alignment::Aligned => AlignmentFile::Aligned,
            Alignment::AntiAligned => AlignmentFile::AntiAligned,
        }),
        side: mate.side.map(|s| match s {
            Side::Positive => SideFile::Positive,
            Side::Negative => SideFile::Negative,
        }),
        limits: mate.limits.map(|(min, max)| [min, max]),
        suppressed: mate.suppressed,
    }
}

/// Reads an assembly file: every part definition is opened as a part file is ([`super::open_part`]), every assembly
/// with its own table of names; nothing is regenerated yet.
///
/// # Errors
/// [`Refusal::AssemblyFile`] with [`AssemblyFileError::Format`] for content that is no assembly file,
/// [`AssemblyFileError::Version`] for another version, [`AssemblyFileError::PoseNotRigid`] for a pose that is not
/// rigid and proper, [`AssemblyFileError::Document`] for definitions that break the invariant of a document (a cycle,
/// a missing or an unused definition); [`Refusal::BadRequest`] for other content that breaks the format: a definition
/// with no or several contents, ids out of order, an assembly whose objects break its invariant, an index that refers
/// to nothing; those of reading a part file.
///
/// # Cost
/// O(size of the file), plus what reading each part file costs.
pub fn read_assembly(
    content: &str,
    fonts: &dyn FontSource,
    sink: Arc<dyn BugSink>,
) -> Result<AssemblyDocument, Refusal> {
    let file: AssemblyDocumentFile =
        serde_json::from_str(content).map_err(|_| Refusal::AssemblyFile(AssemblyFileError::Format))?;
    if file.format != ASSEMBLY_FORMAT {
        return Err(Refusal::AssemblyFile(AssemblyFileError::Format));
    }
    if file.version != FILE_VERSION {
        return Err(Refusal::AssemblyFile(AssemblyFileError::Version {
            version: file.version,
        }));
    }
    let mut definitions = Vec::with_capacity(file.definitions.len());
    for entry in &file.definitions {
        let content = match (&entry.part, &entry.assembly, &entry.mirror) {
            (Some(part), None, None) => Content::Part(Box::new(open_part_file(part, fonts, sink.clone())?)),
            (None, Some(assembly), None) => Content::Assembly(Box::new(read_assembly_content(assembly, fonts)?)),
            (None, None, Some(mirror)) => Content::Mirror {
                of: DefinitionId(mirror.of),
            },
            _ => {
                return Err(Refusal::BadRequest(format!(
                    "the definition {} has not exactly one content",
                    entry.id
                )));
            }
        };
        let mut definition = Definition::new(content, entry.label.clone());
        definition.source = entry.source.as_ref().map(|s| Source {
            library: s.library.clone(),
            hash: s.hash,
        });
        definitions.push((DefinitionId(entry.id), definition));
    }
    AssemblyDocument::restore(definitions, DefinitionId(file.next), DefinitionId(file.root)).map_err(
        |error| match error {
            AssemblyError::Malformed(malformed) => Refusal::BadRequest(format!(
                "the definitions break the invariant of a document: {malformed:?}"
            )),
            error => Refusal::AssemblyFile(AssemblyFileError::Document(error)),
        },
    )
}

/// An assembly of its file.
///
/// # Errors
/// As [`read_assembly`].
fn read_assembly_content(file: &AssemblyFile, fonts: &dyn FontSource) -> Result<Assembly, Refusal> {
    let reader = NameReader::read(&file.names, &file.groups, fonts)?;
    let path = |indices: &[NameIndex]| -> Result<OccurrencePath, Refusal> {
        if indices.is_empty() {
            return Err(Refusal::BadRequest("an empty occurrence path".to_string()));
        }
        Ok(OccurrencePath::new(reader.all(indices)?))
    };
    let vector = |v: [f64; 3]| Vec3::from(v);
    let mut components = Vec::with_capacity(file.components.len());
    for c in &file.components {
        let name = reader.at(c.name)?;
        let pose = c.pose.pose().ok_or_else(|| {
            Refusal::AssemblyFile(AssemblyFileError::PoseNotRigid {
                component: name.clone(),
            })
        })?;
        components.push(Component {
            name,
            definition: DefinitionId(c.definition),
            instance: c.instance,
            pose,
            fixed: c.fixed,
            suppressed: c.suppressed,
            hidden: c.hidden,
            appearance: c.appearance.as_ref().map(LookFile::look).transpose()?,
        });
    }
    let mut patterns = Vec::with_capacity(file.patterns.len());
    for p in &file.patterns {
        patterns.push(ComponentPattern {
            name: reader.at(p.name)?,
            seeds: reader.all(&p.seeds)?,
            layout: reader.layout(&p.layout)?,
            carriers: p
                .carriers
                .iter()
                .map(|c| c.as_deref().map(path).transpose())
                .collect::<Result<_, _>>()?,
            skipped: p.skipped.iter().map(|&[i, j]| (i, j)).collect(),
        });
    }
    let mut mirrors = Vec::with_capacity(file.mirrors.len());
    for m in &file.mirrors {
        mirrors.push(ComponentMirror {
            name: reader.at(m.name)?,
            seeds: reader.all(&m.seeds)?,
            plane: match &m.plane {
                MirrorPlaneFile::Base { plane } => MirrorPlane::Base(plane.plane()),
                MirrorPlaneFile::On { path: on, reference } => MirrorPlane::On(OccurrenceReference {
                    path: path(on)?,
                    reference: Some(reader.reference(reference)?),
                }),
            },
        });
    }
    let mut mates = Vec::with_capacity(file.mates.len());
    for m in &file.mates {
        let side = |f: &MateSideFile| -> Result<MateReference, Refusal> {
            match (f.path.is_empty(), &f.reference, f.base) {
                (true, None, Some(base)) => Ok(MateReference::Assembly(base.base())),
                (false, None, Some(base)) => Ok(MateReference::Base {
                    path: path(&f.path)?,
                    base: base.base(),
                }),
                (false, reference, None) => Ok(MateReference::On(OccurrenceReference {
                    path: path(&f.path)?,
                    reference: reference.as_ref().map(|r| reader.reference(r)).transpose()?,
                })),
                _ => Err(Refusal::BadRequest(
                    "a side of a mate is no object, occurrence or base object".to_string(),
                )),
            }
        };
        let (a, b) = (side(&m.a)?, side(&m.b)?);
        let kind = match (m.kind, m.distance, m.angle, &m.relative) {
            (MateKindFile::Coincident, None, None, None) => MateKind::Coincident { a, b },
            (MateKindFile::Concentric, None, None, None) => MateKind::Concentric { a, b },
            (MateKindFile::Parallel, None, None, None) => MateKind::Parallel { a, b },
            (MateKindFile::Perpendicular, None, None, None) => MateKind::Perpendicular { a, b },
            (MateKindFile::Tangent, None, None, None) => MateKind::Tangent { a, b },
            (MateKindFile::Distance, Some(distance), None, None) => MateKind::Distance { a, b, distance },
            (MateKindFile::Angle, None, Some(angle), None) => MateKind::Angle { a, b, angle },
            (MateKindFile::Lock, None, None, Some(relative)) => MateKind::Lock {
                a,
                b,
                relative: relative
                    .pose()
                    .ok_or_else(|| Refusal::BadRequest("the relative pose of a lock is not rigid".to_string()))?,
            },
            _ => {
                return Err(Refusal::BadRequest(
                    "the parameters of a mate do not fit its kind".to_string(),
                ));
            }
        };
        mates.push(Mate {
            name: reader.at(m.name)?,
            kind,
            alignment: m.alignment.map(|a| match a {
                AlignmentFile::Aligned => Alignment::Aligned,
                AlignmentFile::AntiAligned => Alignment::AntiAligned,
            }),
            side: m.side.map(|s| match s {
                SideFile::Positive => Side::Positive,
                SideFile::Negative => Side::Negative,
            }),
            limits: m.limits.map(|[min, max]| (min, max)),
            suppressed: m.suppressed,
        });
    }
    let mut explodes = Vec::with_capacity(file.explodes.len());
    for v in &file.explodes {
        let mut steps = Vec::with_capacity(v.steps.len());
        for s in &v.steps {
            let motion = match s.motion {
                ExplodeMotionFile::Translate { direction, distance } => ExplodeMotion::Translate {
                    direction: vector(direction),
                    distance,
                },
                ExplodeMotionFile::Rotate { origin, axis, angle } => ExplodeMotion::Rotate {
                    origin: vector(origin),
                    axis: vector(axis),
                    angle,
                },
                ExplodeMotionFile::Spread { factor } => ExplodeMotion::Spread { factor },
            };
            if !motion.is_valid() || s.moved.is_empty() {
                return Err(Refusal::BadRequest("an explode step out of its range".to_string()));
            }
            let moved = s
                .moved
                .iter()
                .map(|m| {
                    Ok(Moved {
                        path: path(&m.path)?,
                        body: m.body.map(|b| reader.at(b)).transpose()?,
                    })
                })
                .collect::<Result<_, Refusal>>()?;
            steps.push(ExplodeStep {
                name: reader.at(s.name)?,
                moved,
                motion,
            });
        }
        explodes.push(ExplodedView {
            name: reader.at(v.name)?,
            steps,
        });
    }
    let mut links = Vec::with_capacity(file.links.len());
    for l in &file.links {
        links.push(InContextLink {
            definition: DefinitionId(l.definition),
            feature: reader.at(l.feature)?,
            source: OccurrenceReference {
                path: path(&l.source)?,
                reference: l.reference.as_ref().map(|r| reader.reference(r)).transpose()?,
            },
            edited_from: path(&l.edited_from)?,
        });
    }
    let instances = file
        .instances
        .iter()
        .map(|i| (DefinitionId(i.definition), i.next))
        .collect();
    Assembly::restore(AssemblyObjects {
        components,
        patterns,
        mirrors,
        mates,
        explodes,
        links,
        counters: counters(&file.counters)?,
        instances,
    })
    .map_err(|malformed| Refusal::BadRequest(format!("an assembly breaks its invariant: {malformed:?}")))
}

#[cfg(test)]
mod tests;
