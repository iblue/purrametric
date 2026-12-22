//! The kernel's file format of a part, and the reproduction file of a bug.
//!
//! A part file is JSON:
//!
//! ```text
//! { "format": "purrametric-part", "version": 1,
//!   "names":    [node, …]        every name once, embedded names as indices into this table, before the names that
//!                                embed them
//!   "groups":   [group, …]       the split groups of links, each once, as indices from the links
//!   "counters": [{kind, next}]   the next number of every kind of feature that has drawn one
//!   "features": [feature, …]     the features with their parameters, references and sketches, names as indices
//!   "rollback": n,               the number of features before the rollback marker
//!   "appearance": {…}            the looks of the part, of features and of faces; absent where there is none
//!   "variables": [{name, expression}] }  the variables of the part in the order of its table; absent where there is
//!                                none
//! ```
//!
//! The truth of a part is its list of features, so the file holds only that; the states are computed again when
//! the file is opened. Tokens are stored as their fixed values
//! ([`Token::value`]), which never change; the variants of this module's types are stored by their names, which are
//! the file's own and do not follow renamings in the kernel. Hashes of names are computed again when they are read.
//!
//! The file of an assembly document, which embeds part files, is read and written by the submodule [`assembly`].
//!
//! Content a kernel did not write may also break preconditions this module does not check (e.g. a dimension out of
//! its range); the boundary of the request reports that as an internal error and the session stays as it was.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_arena::PersistentMap;
use pm_expression::{Expression, Variable, VariableTable};
use pm_features::{
    AngleFrom, AngularSpacing, Appearance, AxisChoice, BaseAxis, BasePlane, BooleanFeature, BooleanSpec, BugFile,
    BugSink, BuildDirection, ChamferCorner, ChamferFeature, ChamferMeasure, ChamferSet, CircularDirection,
    CircularSecond, ControlMove, ControlPlace, Coordinate, CutWithSurfaceFeature, DeleteBodyFeature, DeleteFaceFeature,
    DeleteFaceOption, Draft, DraftFeature, EditCurveFeature, EndCondition, EndObject, ExtendEnd, ExtendShape,
    ExtendSurfaceFeature, ExtrudeExtent, ExtrudeFeature, ExtrudeStart, FaceMotion, FaceScope, Fairing, Feature,
    FeatureParameter, FilletControl, FilletCrossSection, FilletFeature, FilletSet, FreeformCondition, FreeformEntry,
    FreeformFeature, FreeformFrame, HelixFeature, HelixSize, HoleEnd, HoleFeature, HoleHead, HoleShape, HoleStart,
    HollowFeature, HollowSide, ImportFeature, KnitFeature, KnitResult, LinearDirection, LipFeature, LipKind,
    LoftConnection, LoftFeature, LoftPoints, Look, LookAxis, MeowBoundary, MeowNurbsFeature, MirrorFeature,
    ModifiedInstance, Motion, MotionAxes, MotionSpace, MoveFaceFeature, MoveFrame, OfTwo, OffsetSurfaceFeature,
    Overflow, Part, PatternFeature, PatternLayout, PipeCutFeature, PlanarSurfaceFeature, PlaneChoice, PlaneDefinition,
    PlaneFeature, PlaneMiddle, PointChoice, PointDefinition, PointFeature, ProfilePoint, ProfileResult,
    ProjectCurveFeature, ProjectionSense, RevolveExtent, RevolveFeature, RibFeature, Seed, SizeKind, SketchFeature,
    SketchMotion, SketchPlacement, SketchResult, SplitLineFeature, SubdFeature, SubdMatch, SweepFeature,
    ThickenFeature, ThickenSide, ThinWall, Thread, ThreadDesignation, ThreadExtent, ThreadStandard, ToolOperation,
    TransformFeature, TransformPlacement, TransformSketchFeature, Transition, TrimKeep, TrimSurfaceFeature, TrimTool,
    UpTo, UpToGiven, Variation, VariedNumber, Vary,
};
use pm_font::FontSource;
use pm_geometric_algorithms::{NetSpace, Rebuild, RebuildMethod};
use pm_geometry::Continuity;
use pm_geometry::{CarriedParameters, Circle, CubicEnds, Curve, Ellipse, Frame, KnotVector, Line, NurbsCurve, Plane};
use pm_naming::{
    Bound, EntityKind, Evidence, FIRST_NUMBER, Key, Link, LinkKind, Name, NameBody, NameCounters, Reference,
    RegionSide, SplitGroup, Token,
};
use pm_numerics::{ANGULAR_RESOLUTION, Box3, Motion2, Vec2, Vec3, compare_exact};
use pm_operations::{GuideInfluence, Propagation};
use pm_sketch::{
    ArcEntity, CircleEntity, Constraint, ContentConstraint, ContentDerivation, ContentEntity, ContentFaces,
    ContentPoint, ControlPointSplineEntity, DerivationKind, EllipseEntity, EllipticalArcEntity, EntityGeometry,
    FixedCurveEntity, FixedPlaneEntity, GeometricConstraint as G, InterpolatingSplineEntity, LineEntity, PointEntity,
    PointPlace, Sketch, SketchContent, SketchSpace, SurfacePlace, TextEntity, TurnCopy, ValueConstraint as V,
};
use pm_subd::{
    Cage, CageContent, EdgeContent, FaceContent, MatchContinuity, Sharpness, SubdFaces, Symmetry, SymmetryKind,
    VertexContent,
};
use serde::{Deserialize, Serialize};

use crate::errors::Refusal;
use crate::features::carried_parameters;
use crate::sketch::{label_of, text_content};

pub mod assembly;

/// The value of `format` in a part file, so that another JSON file is recognised as none.
pub const PART_FORMAT: &str = "purrametric-part";

/// The value of `format` in a reproduction file of a bug.
pub const BUG_FORMAT: &str = "purrametric-bug";

/// What a file holds, told by its `format`, which is read before the rest of the file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FileFormat {
    /// A part file of this kernel ([`PART_FORMAT`]).
    Part,
    /// An assembly file of this kernel ([`assembly::ASSEMBLY_FORMAT`]).
    Assembly,
    /// A part or assembly file of the earlier application ([`pm_fwpart::FORMAT`]), which is translated.
    Earlier,
}

impl FileFormat {
    /// The format of the file `content`; none for content that is no JSON object with one of these as its `format`.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Cost
    /// One pass over the content, which builds nothing but the text of the format.
    pub fn of(content: &str) -> Option<FileFormat> {
        /// The `format` of a file; every other field is skipped.
        #[derive(Deserialize)]
        struct Format {
            format: String,
        }
        let Format { format } = serde_json::from_str(content).ok()?;
        match format.as_str() {
            PART_FORMAT => Some(FileFormat::Part),
            assembly::ASSEMBLY_FORMAT => Some(FileFormat::Assembly),
            pm_fwpart::FORMAT => Some(FileFormat::Earlier),
            _ => None,
        }
    }
}

/// The version of the file format, counted up with every change an older kernel could misread. Files of another
/// version are refused.
pub const FILE_VERSION: u32 = 1;

/// The index of a name in the table of a file.
type NameIndex = u32;

/// A part file.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct PartFile {
    format: String,
    version: u32,
    names: Vec<NodeFile>,
    groups: Vec<GroupFile>,
    counters: Vec<CounterFile>,
    features: Vec<FeatureFile>,
    rollback: usize,
    /// Absent in files written before parts had looks, and in files of parts without any.
    #[serde(default, skip_serializing_if = "AppearanceFile::is_empty")]
    appearance: AppearanceFile,
    /// The variables of the part, in the order of its table. Absent in files written before parts had variables, and
    /// in files of parts without any.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    variables: Vec<VariableFile>,
}

/// The looks of a part.
#[derive(Debug, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct AppearanceFile {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    part: Option<LookFile>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    features: Vec<FeatureLookFile>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    faces: Vec<FaceLookFile>,
}

impl AppearanceFile {
    /// True if the part has no look.
    fn is_empty(&self) -> bool {
        self.part.is_none() && self.features.is_empty() && self.faces.is_empty()
    }
}

/// The look of a feature.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct FeatureLookFile {
    feature: NameIndex,
    look: LookFile,
}

/// The look of a face, by a reference.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct FaceLookFile {
    face: ReferenceFile,
    look: LookFile,
}

/// A look.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct LookFile {
    material: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    color: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    roughness: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    layer: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    build_direction: Option<BuildDirectionFile>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    axis: Option<LookAxisFile>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    tool_diameter: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    scale: Option<f64>,
}

/// A direction a print was built in.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
enum BuildDirectionFile {
    PlusX,
    MinusX,
    PlusY,
    MinusY,
    PlusZ,
    MinusZ,
}

/// An axis of a look.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
enum LookAxisFile {
    X,
    Y,
    Z,
}

impl LookFile {
    /// The file form of a look.
    fn of(look: &Look) -> LookFile {
        LookFile {
            material: look.material.clone(),
            color: look.color,
            roughness: look.roughness,
            layer: look.layer,
            build_direction: look.build_direction.map(|d| match d {
                BuildDirection::PlusX => BuildDirectionFile::PlusX,
                BuildDirection::MinusX => BuildDirectionFile::MinusX,
                BuildDirection::PlusY => BuildDirectionFile::PlusY,
                BuildDirection::MinusY => BuildDirectionFile::MinusY,
                BuildDirection::PlusZ => BuildDirectionFile::PlusZ,
                BuildDirection::MinusZ => BuildDirectionFile::MinusZ,
            }),
            axis: look.axis.map(|a| match a {
                LookAxis::X => LookAxisFile::X,
                LookAxis::Y => LookAxisFile::Y,
                LookAxis::Z => LookAxisFile::Z,
            }),
            tool_diameter: look.tool_diameter,
            scale: look.scale,
        }
    }

    /// The look of the file, checked.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] if the look is not valid ([`Look::check`]).
    fn look(&self) -> Result<Look, Refusal> {
        let look = Look {
            material: self.material.clone(),
            color: self.color,
            roughness: self.roughness,
            layer: self.layer,
            build_direction: self.build_direction.map(|d| match d {
                BuildDirectionFile::PlusX => BuildDirection::PlusX,
                BuildDirectionFile::MinusX => BuildDirection::MinusX,
                BuildDirectionFile::PlusY => BuildDirection::PlusY,
                BuildDirectionFile::MinusY => BuildDirection::MinusY,
                BuildDirectionFile::PlusZ => BuildDirection::PlusZ,
                BuildDirectionFile::MinusZ => BuildDirection::MinusZ,
            }),
            axis: self.axis.map(|a| match a {
                LookAxisFile::X => LookAxis::X,
                LookAxisFile::Y => LookAxis::Y,
                LookAxisFile::Z => LookAxis::Z,
            }),
            tool_diameter: self.tool_diameter,
            scale: self.scale,
        };
        look.check()
            .map_err(|error| Refusal::BadRequest(format!("a look of the file is not valid: {error:?}")))?;
        Ok(look)
    }
}

/// The next number of a kind.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct CounterFile {
    kind: u16,
    next: u32,
}

/// A node of a name.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum NodeFile {
    Numbered {
        owner: Option<NameIndex>,
        kind: u16,
        number: u32,
    },
    Created {
        creator: NameIndex,
        role: u16,
        sources: Vec<NameIndex>,
    },
    Edge {
        faces: Vec<NameIndex>,
    },
    Vertex {
        around: Vec<NameIndex>,
    },
    Merged {
        parts: Vec<NameIndex>,
    },
    Linked {
        base: NameIndex,
        link: LinkFile,
    },
}

/// A link.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct LinkFile {
    kind: LinkKindFile,
    feature: NameIndex,
    key: KeyFile,
    group: Option<u32>,
}

/// The kind of a link.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
enum LinkKindFile {
    Piece,
    Twin,
}

/// A key of a link.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct KeyFile {
    evidence: EvidenceFile,
    rank: u32,
    ambiguous: bool,
}

/// The evidence of a key.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum EvidenceFile {
    Stored { numbers: Vec<u32> },
    Bounded { bounds: Vec<BoundFile> },
    Around { names: Vec<NameIndex> },
}

/// A bound of a region.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct BoundFile {
    entity: NameIndex,
    side: SideFile,
}

/// The side of a bound.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
enum SideFile {
    Left,
    Right,
}

/// A split group: the keys and boxes of its members; an empty box is `null`.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct GroupFile {
    keys: Vec<KeyFile>,
    boxes: Vec<Option<[[f64; 3]; 2]>>,
}

/// What a sketch read from a file belongs to: a sketch in a plane, in space or on Faces, which decides its space and
/// whether it has a boundary; or the copy of a Transform Sketch, planar or spatial as its source, with the boundary of
/// its Faces where it was edited on them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SketchKindFile {
    Plane,
    Space,
    Faces,
    Copy,
}

/// A feature.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum FeatureFile {
    Sketch {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        /// Absent in files written before sketches could be hidden, whose sketches are all shown.
        #[serde(default)]
        hidden: bool,
        placement: PlaneChoiceFile,
        flip: bool,
        sketch: SketchFile,
    },
    /// A sketch in the space of the part, whose sketch is spatial.
    SpatialSketch {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        hidden: bool,
        sketch: SketchFile,
    },
    /// A sketch on Faces (a Surface Sketch), whose sketch is planar and has the boundary of its Faces.
    SurfaceSketch {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        hidden: bool,
        faces: Vec<ReferenceFile>,
        origin: SurfacePlaceFile,
        sketch: SketchFile,
    },
    /// A sketch moved, copied or linked by a rigid motion (Transform Sketch).
    TransformSketch {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow, not written where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        /// Whether its copy is hidden; not written where it is shown or where the feature moves its source.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        hidden: bool,
        source: ReferenceFile,
        result: SketchResultFile,
        placement: TransformPlacementFile,
        /// The origin of the motion frame; not written where it is the origin of the sketch.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        origin: Option<PointChoiceFile>,
        axes: MotionAxesFile,
        motion: SketchMotionFile,
    },
    Extrude {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        /// The profile: regions, and for a surface also entities of the sketch. Named after what it held before
        /// features built surfaces.
        regions: Vec<ReferenceFile>,
        extent: ExtentFile,
        flip: bool,
        operation: OperationFile,
        /// Where the extrusion starts. Absent in files written before an extrusion could start elsewhere than at its
        /// sketch, and not written where it starts there, so that such files stay as they were; an older kernel
        /// refuses a file with it as an unknown field instead of misreading it.
        #[serde(default, skip_serializing_if = "StartFile::is_sketch")]
        start: StartFile,
        /// The draft of the side along the direction. Absent in files written before an extrusion could have drafts,
        /// and not written where it has none, as the start.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        draft: Option<DraftFile>,
        /// The draft of the second of two sides, absent as `draft`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        second_draft: Option<DraftFile>,
        /// The object whose direction the extrusion goes along. Absent in files written before an extrusion could go
        /// along another direction than the normal of its sketch, and not written where it goes along the normal, as
        /// the start.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        direction: Option<AxisChoiceFile>,
        /// The wall of a thin extrusion. Absent in files written before features could build walls, and not written
        /// for a solid or a surface, as the start.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        thin: Option<ThinFile>,
    },
    Revolve {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        /// The profile, as for an extrusion.
        regions: Vec<ReferenceFile>,
        axis: ReferenceFile,
        extent: RevolveExtentFile,
        flip: bool,
        operation: OperationFile,
        /// The wall of a thin revolution, as for an extrusion.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        thin: Option<ThinFile>,
    },
    Sweep {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        /// The profile, as for an extrusion.
        regions: Vec<ReferenceFile>,
        path: Vec<ReferenceFile>,
        /// The whole angle of the twist in radians. Absent in files written before a sweep could twist, whose sweeps
        /// have none, and not written where it is 0, so that such files stay as they were.
        #[serde(default, skip_serializing_if = "is_zero")]
        twist: f64,
        operation: OperationFile,
        /// The object whose direction carries the profile along the curves of the path in space without one of their
        /// own. Absent in files written before a sweep could take one, and not written where it takes none, as the
        /// twist.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        direction: Option<AxisChoiceFile>,
        /// The wall of a thin sweep, as for an extrusion.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        thin: Option<ThinFile>,
    },
    Loft {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        /// The profile, as for an extrusion.
        regions: Vec<ReferenceFile>,
        /// The point where the matching begins; not written where the loft has none.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        start: Option<ReferenceFile>,
        /// The connections of the sections. Absent in files written before a loft could have connections, and not
        /// written where it has none, so that such files stay as they were.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        connections: Vec<ConnectionFile>,
        /// The guides. Absent in files written before a loft could have guides, and not written where it has none, as
        /// the connections.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        guides: Vec<ReferenceFile>,
        /// How far the move of a guide reaches. Absent in files written before a loft had a choice, and not written
        /// for the default, to the next sharp side edge, which those files build.
        #[serde(default, skip_serializing_if = "InfluenceFile::is_default")]
        influence: InfluenceFile,
        /// Match a circle by the directions of the corners. Absent for equal parameter intervals.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        radial: bool,
        /// The point the loft begins in. Absent in files written before a loft could begin in a point, and not
        /// written where it has none, as the connections.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        first_point: Option<PointChoiceFile>,
        /// The point the loft ends in, as the first.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        last_point: Option<PointChoiceFile>,
        operation: OperationFile,
        /// The wall of a loft, which fails with one but keeps it as the user chose it; as for an extrusion.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        thin: Option<ThinFile>,
    },
    Boolean {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        spec: BooleanFile,
    },
    Fillet {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        sets: Vec<FilletSetFile>,
        propagate: bool,
        #[serde(default, skip_serializing_if = "PropagatesOverFile::is_default")]
        propagates_over: PropagatesOverFile,
        /// Read from files written while keeping every overflowed edge was a flag beside the overflow, never written:
        /// with the defaults of the blend it is [`Overflow::KeepEdge`], with [`Overflow::KeepSurface`] it had no
        /// effect.
        #[serde(default, skip_serializing)]
        keeps_edges: bool,
        #[serde(default, skip_serializing_if = "OverflowFile::is_default")]
        overflow: OverflowFile,
        #[serde(default, skip_serializing_if = "SizeKindFile::is_default")]
        size_kind: SizeKindFile,
        #[serde(default, skip_serializing_if = "FilletCrossSectionFile::is_default")]
        cross_section: FilletCrossSectionFile,
        #[serde(default, skip_serializing_if = "TransitionFile::is_default")]
        transition: TransitionFile,
    },
    Chamfer {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        sets: Vec<ChamferSetFile>,
        propagate: bool,
        #[serde(default, skip_serializing_if = "PropagatesOverFile::is_default")]
        propagates_over: PropagatesOverFile,
        #[serde(default, skip_serializing_if = "ChamferCornerFile::is_default")]
        corner: ChamferCornerFile,
    },
    Plane {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        hidden: bool,
        definition: PlaneDefinitionFile,
        flip: bool,
    },
    Point {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        hidden: bool,
        definition: PointDefinitionFile,
    },
    /// Added without a new version of the format: an older kernel refuses a file with a helix as an unknown feature.
    Helix {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        hidden: bool,
        circle: ReferenceFile,
        size: HelixSizeFile,
        taper: f64,
        left_handed: bool,
        start_angle: f64,
        reverse: bool,
    },
    /// Added without a new version of the format: an older kernel refuses a file with a projection as an unknown
    /// feature. `faces` absent is every Face of the part; `rebuild` absent is the exact curve, as in files written
    /// before the rebuild.
    ProjectCurve {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow: the degree and the tolerance of its rebuild. Not written where the
        /// feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        hidden: bool,
        source: Vec<ReferenceFile>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        along: Option<PlaneChoiceFile>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        faces: Option<Vec<ReferenceFile>>,
        sense: ProjectionSenseFile,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rebuild: Option<ProjectionRebuildFile>,
    },
    /// Added without a new version of the format: an older kernel refuses a file with an Edit Curve as an unknown
    /// feature. `flatten_onto` absent leaves the control points in space.
    EditCurve {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Not written where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        hidden: bool,
        inputs: Vec<ReferenceFile>,
        rebuild: RebuildFile,
        moves: Vec<ControlMoveFile>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        flatten_onto: Option<PlaneChoiceFile>,
    },
    /// The seed is `bodies` with the operation of their copies, or the features of `features` or the planes of
    /// `planes` if one of them holds any ([`NameReader::seed`]); files before features and planes as seeds have
    /// neither. `merge`, every body united with its image, is what files before the operation of the copies hold
    /// instead of it: `Add` with the bodies as the scope. A kernel writes no `merge`, so that an older one refuses a
    /// file whose operation it would not see.
    Mirror {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        plane: PlaneChoiceFile,
        bodies: Vec<ReferenceFile>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        features: Vec<NameIndex>,
        /// Geometry pattern for the features of `features`. Absent in files written before it, and not written where
        /// it is off, so that an older kernel refuses a file whose copies it would regenerate again instead.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        geometry: bool,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        planes: Vec<ReferenceFile>,
        #[serde(default, skip_serializing)]
        merge: bool,
        #[serde(
            default = "OperationFile::new_body",
            skip_serializing_if = "OperationFile::is_new_body"
        )]
        operation: OperationFile,
        #[serde(default)]
        propagate: bool,
    },
    /// The seed as for [`FeatureFile::Mirror`], without `merge`.
    Pattern {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        layout: PatternLayoutFile,
        bodies: Vec<ReferenceFile>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        features: Vec<NameIndex>,
        /// Geometry pattern for the features of `features`, as for [`FeatureFile::Mirror`].
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        geometry: bool,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        planes: Vec<ReferenceFile>,
        #[serde(
            default = "OperationFile::new_body",
            skip_serializing_if = "OperationFile::is_new_body"
        )]
        operation: OperationFile,
        skip: Vec<[u32; 2]>,
        #[serde(default)]
        propagate: bool,
        #[serde(default, skip_serializing_if = "VaryFile::is_empty")]
        vary: VaryFile,
    },
    DeleteFace {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        faces: Vec<ReferenceFile>,
        #[serde(default, skip_serializing_if = "DeleteFaceOptionFile::is_delete")]
        option: DeleteFaceOptionFile,
    },
    DeleteBody {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        bodies: Vec<ReferenceFile>,
    },
    Transform {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        bodies: Vec<ReferenceFile>,
        motion: MotionFile,
        copy: bool,
    },
    TrimSurface {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        targets: Vec<ReferenceFile>,
        tool: TrimToolFile,
        keep: TrimKeepFile,
    },
    /// Added without a new version of the format: an older kernel refuses a file with a cut with surface as an
    /// unknown feature.
    CutWithSurface {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow; it has none, so it is never written.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        targets: Vec<ReferenceFile>,
        tool: TrimToolFile,
        keep: TrimKeepFile,
    },
    ExtendSurface {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        edges: Vec<ReferenceFile>,
        /// How the sheet runs on beyond the edges. Absent in files written before the shapes, which extended on the
        /// same surface, and not written for it; added without a new version of the format, an older kernel refuses a
        /// file with it as an unknown field.
        #[serde(default, skip_serializing_if = "ExtendShapeFile::is_same_surface")]
        shape: ExtendShapeFile,
        /// The distance of an end at a distance; absent for an end up to a surface.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        distance: Option<f64>,
        /// The plane of an end up to a surface, written instead of the distance; an older kernel refuses it as an
        /// unknown field.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        up_to: Option<PlaneChoiceFile>,
    },
    OffsetSurface {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        faces: Vec<ReferenceFile>,
        distance: f64,
        flip: bool,
    },
    PlanarSurface {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        boundary: Vec<ReferenceFile>,
    },
    MeowNurbs {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        boundary: Vec<MeowPieceFile>,
        /// The guides; not written where the fill has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        guides: Vec<ReferenceFile>,
        strength: f64,
        #[serde(default, skip_serializing_if = "FairingFile::is_default")]
        fairing: FairingFile,
    },
    /// Added without a new version of the format: an older kernel refuses a file with a Freeform as an unknown
    /// feature. `direction` absent takes the default direction; `edges` and `edits` absent are empty.
    Freeform {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow: the offsets and falloffs of its entries. Not written where the feature
        /// has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        faces: Vec<ReferenceFile>,
        degree: [usize; 2],
        spans: [usize; 2],
        #[serde(default, skip_serializing_if = "Option::is_none")]
        direction: Option<ReferenceFile>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        edges: Vec<FreeformEdgeFile>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        edits: Vec<FreeformEntryFile>,
    },
    Knit {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        bodies: Vec<ReferenceFile>,
        result: KnitResultFile,
        /// The tolerance of its own, its gap control; absent without one, as in files written before it existed.
        /// Added without a new version of the format: an older kernel refuses a file with it as an unknown field.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tolerance: Option<f64>,
    },
    Thicken {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        bodies: Vec<ReferenceFile>,
        thickness: f64,
        side: ThickenSideFile,
    },
    Hollow {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        faces: Vec<ReferenceFile>,
        bodies: Vec<ReferenceFile>,
        thickness: f64,
        side: HollowSideFile,
    },
    MoveFace {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        faces: Vec<ReferenceFile>,
        distance: f64,
        /// Into the material; not written where the faces move out of it.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        flip: bool,
        /// The motion of the faces before they move by the distance. Absent in files written before a move of faces
        /// had one, and not written where it moves nothing in the frame of the face.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        motion: Option<FaceMotionFile>,
    },
    Lip {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow; not written where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        kind: LipKindFile,
        rim: Vec<ReferenceFile>,
        edges: Vec<ReferenceFile>,
        /// In mm.
        width: f64,
        /// In mm.
        height: f64,
        propagate: bool,
    },
    PipeCut {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow; not written where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        edges: Vec<ReferenceFile>,
        faces: Vec<ReferenceFile>,
        /// In mm.
        radius: f64,
    },
    Draft {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        neutral: PlaneChoiceFile,
        faces: Vec<ReferenceFile>,
        /// In rad.
        angle: f64,
        /// The pull reversed; not written where it runs by its rule.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        flip: bool,
        /// The smooth closure drafted as well; not written where only the faces chosen are.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        propagate: bool,
    },
    SplitLine {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        sketch: ReferenceFile,
    },
    Subd {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        #[serde(default, skip_serializing_if = "SubdFacesFile::is_merged")]
        faces: SubdFacesFile,
        cage: CageFile,
        /// The matches the feature applies to its cage when it regenerates; none for a feature without, which is not
        /// written.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        matches: Vec<SubdMatchFile>,
    },
    Import {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        /// The name of the file the text was read from.
        file: String,
        /// The content of the file, so that the part is whole without it.
        text: String,
    },
    Hole {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        locations: Vec<ReferenceFile>,
        diameter: f64,
        head: HoleHeadFile,
        tip_angle: f64,
        start: HoleStartFile,
        end: HoleEndFile,
        flip: bool,
        scope: Vec<ReferenceFile>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        thread: Option<ThreadFile>,
    },
    Rib {
        name: NameIndex,
        suppressed: bool,
        /// The expressions its numbers follow. Absent in files written before parts had variables, and not written
        /// where the feature has none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        drivers: Vec<DriverFile>,
        profile: Vec<ReferenceFile>,
        wall: ThinFile,
        /// To the back of the chains; not written where the ribs grow to their front.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        flip: bool,
        scope: Vec<ReferenceFile>,
    },
}

/// What widens a hole at its start, the variants of the kernel's head.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum HoleHeadFile {
    Plain,
    Counterbore { diameter: f64, depth: f64 },
    Countersink { diameter: f64, angle: f64 },
}

/// Where holes start.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum HoleStartFile {
    Part,
    Sketch,
}

/// Where holes end.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum HoleEndFile {
    Blind { depth: f64 },
    ThroughAll,
}

/// A cosmetic thread.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ThreadFile {
    major_diameter: f64,
    pitch: f64,
    /// The depth from the start of the hole; absent for a thread over the whole bore.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    depth: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    designation: Option<ThreadDesignationFile>,
}

/// Which standard thread a thread is.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ThreadDesignationFile {
    standard: ThreadStandardFile,
    size: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    engagement: Option<f64>,
}

/// The standards of thread tables.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
enum ThreadStandardFile {
    Iso,
    Ansi,
}

/// The file form of the thread of a hole.
fn thread_file(thread: &Thread) -> ThreadFile {
    ThreadFile {
        major_diameter: thread.major_diameter,
        pitch: thread.pitch,
        depth: match thread.extent {
            ThreadExtent::Full => None,
            ThreadExtent::Depth(depth) => Some(depth),
        },
        designation: thread.designation.as_ref().map(|d| ThreadDesignationFile {
            standard: match d.standard {
                ThreadStandard::Iso => ThreadStandardFile::Iso,
                ThreadStandard::Ansi => ThreadStandardFile::Ansi,
            },
            size: d.size.clone(),
            engagement: d.engagement,
        }),
    }
}

/// The kernel's thread of the file form.
fn thread_of(file: &ThreadFile) -> Thread {
    Thread {
        major_diameter: file.major_diameter,
        pitch: file.pitch,
        extent: match file.depth {
            None => ThreadExtent::Full,
            Some(depth) => ThreadExtent::Depth(depth),
        },
        designation: file.designation.as_ref().map(|d| ThreadDesignation {
            standard: match d.standard {
                ThreadStandardFile::Iso => ThreadStandard::Iso,
                ThreadStandardFile::Ansi => ThreadStandard::Ansi,
            },
            size: d.size.clone(),
            engagement: d.engagement,
        }),
    }
}

/// A set of a fillet: its edges or faces, its size and its control places. Without control places they are not
/// written, so that files written before courses existed read as they were. The size is read as `radius` from files
/// written before a fillet had a chord width.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct FilletSetFile {
    targets: Vec<ReferenceFile>,
    #[serde(alias = "radius")]
    size: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    controls: Vec<FilletControlFile>,
}

/// A control of the courses of a set of a fillet: its place and its values, a value that is none not written.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct FilletControlFile {
    place: ControlPlaceFile,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    size: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    rho: Option<f64>,
}

/// The place of a control: a vertex, or a fraction of an edge from one of its vertices.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum ControlPlaceFile {
    Vertex {
        vertex: ReferenceFile,
    },
    Along {
        edge: ReferenceFile,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        from: Option<ReferenceFile>,
        fraction: f64,
    },
}

/// How far the move of a guide of a loft reaches ([`GuideInfluence`]). The default, to the next sharp side edge, is
/// not written.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum InfluenceFile {
    #[default]
    ToNextSharp,
    ToNextGuide,
}

impl InfluenceFile {
    /// Whether it is the default, which is not written.
    fn is_default(&self) -> bool {
        matches!(self, InfluenceFile::ToNextSharp)
    }

    /// The influence of a loft as written.
    fn of(influence: GuideInfluence) -> InfluenceFile {
        match influence {
            GuideInfluence::ToNextSharp => InfluenceFile::ToNextSharp,
            GuideInfluence::ToNextGuide => InfluenceFile::ToNextGuide,
        }
    }

    /// The influence of a loft it writes.
    fn influence(self) -> GuideInfluence {
        match self {
            InfluenceFile::ToNextSharp => GuideInfluence::ToNextSharp,
            InfluenceFile::ToNextGuide => GuideInfluence::ToNextGuide,
        }
    }
}

/// How the courses of a fillet go between control places. The default, straight, is not written.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum TransitionFile {
    #[default]
    Straight,
    Smooth,
}

impl TransitionFile {
    /// Whether it is the default, which is not written.
    fn is_default(&self) -> bool {
        matches!(self, TransitionFile::Straight)
    }
}

/// A set of a chamfer: its edges or faces and its measure.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ChamferSetFile {
    targets: Vec<ReferenceFile>,
    measure: ChamferMeasureFile,
}

/// How far a chamfer cuts, the variants of the kernel's measure.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum ChamferMeasureFile {
    Equal { width: f64 },
    TwoOffsets { first: f64, second: f64, flip: bool },
    OffsetAngle { width: f64, angle: f64, flip: bool },
}

/// Which body the tangential edges of a fillet or chamfer with propagation are read from. The default, the body as
/// the rounds of the feature leave it, is not written, so that files written before the choice existed read as the
/// application means them, and files that keep the default stay as they were.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
enum PropagatesOverFile {
    #[default]
    BodyAsRounded,
    BodyAsGiven,
}

impl PropagatesOverFile {
    /// Whether this is the default, which is not written.
    fn is_default(&self) -> bool {
        *self == PropagatesOverFile::BodyAsRounded
    }

    /// The choice of a feature for the file; a feature without propagation names the default.
    fn of(propagation: Propagation) -> PropagatesOverFile {
        match propagation {
            Propagation::BodyAsGiven => PropagatesOverFile::BodyAsGiven,
            Propagation::None | Propagation::BodyAsRounded => PropagatesOverFile::BodyAsRounded,
        }
    }

    /// The propagation of a feature with the flag `propagate` and this choice.
    fn propagation(self, propagate: bool) -> Propagation {
        match (propagate, self) {
            (false, _) => Propagation::None,
            (true, PropagatesOverFile::BodyAsGiven) => Propagation::BodyAsGiven,
            (true, PropagatesOverFile::BodyAsRounded) => Propagation::BodyAsRounded,
        }
    }
}

/// What a fill is faired by. The default, meowNURBS, is not written, so that files written before the choice existed
/// read as they were, and files that keep the default stay as they were.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum FairingFile {
    #[default]
    MeowNurbs,
    ThinPlate,
}

impl FairingFile {
    /// Whether it is the default, which is not written.
    fn is_default(&self) -> bool {
        *self == FairingFile::MeowNurbs
    }

    /// The fairing of a feature for the file.
    fn of(fairing: Fairing) -> FairingFile {
        match fairing {
            Fairing::MeowNurbs => FairingFile::MeowNurbs,
            Fairing::ThinPlate => FairingFile::ThinPlate,
        }
    }

    /// The fairing of the feature this file names.
    fn fairing(self) -> Fairing {
        match self {
            FairingFile::MeowNurbs => Fairing::MeowNurbs,
            FairingFile::ThinPlate => Fairing::ThinPlate,
        }
    }
}

/// What a chamfer builds where three of its chamfers close a corner. The default, the flat face, is not written, so
/// that files written before the choice existed read as they were, and files that keep the default stay as they were.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum ChamferCornerFile {
    #[default]
    Face,
    Mitre,
}

impl ChamferCornerFile {
    /// Whether it is the default, which is not written.
    fn is_default(&self) -> bool {
        *self == ChamferCornerFile::Face
    }

    /// The choice of a feature for the file.
    fn of(corner: ChamferCorner) -> ChamferCornerFile {
        match corner {
            ChamferCorner::Face => ChamferCornerFile::Face,
            ChamferCorner::Mitre => ChamferCornerFile::Mitre,
        }
    }

    /// The choice of the feature this file names.
    fn corner(self) -> ChamferCorner {
        match self {
            ChamferCornerFile::Face => ChamferCorner::Face,
            ChamferCornerFile::Mitre => ChamferCorner::Mitre,
        }
    }
}

/// What a fillet does where a round overflows a sharp edge. The default is not written, so
/// that files written before the choice existed read as they were, and files that keep the default stay as they were.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
enum OverflowFile {
    #[default]
    ByConvexity,
    KeepEdge,
    KeepEdgeOrFallback,
    KeepSurface,
}

/// The cross section of the rounds of a fillet. The default, the circle, is not written, so that files written before
/// the choice existed read as they were, and files that keep the default stay as they were.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum FilletCrossSectionFile {
    #[default]
    Circular,
    Conic {
        rho: f64,
    },
    Curvature {
        shape: f64,
        g3: bool,
    },
}

impl FilletCrossSectionFile {
    /// Whether it is the default, which is not written.
    fn is_default(&self) -> bool {
        matches!(self, FilletCrossSectionFile::Circular)
    }
}

/// What the size of the sets of a fillet measures. The default, the radius, is not written, so that files written
/// before a fillet had a chord width read as they were.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum SizeKindFile {
    #[default]
    Radius,
    ChordWidth,
}

impl SizeKindFile {
    /// Whether it is the default, which is not written.
    fn is_default(&self) -> bool {
        matches!(self, SizeKindFile::Radius)
    }
}

/// Whether a number is exactly 0, the default of a number that is not written then.
fn is_zero(value: &f64) -> bool {
    compare_exact(*value, 0.0, "a number as the user gave it: exactly 0 is the default") == Ordering::Equal
}

impl OverflowFile {
    /// Whether it is the default, which is not written.
    fn is_default(&self) -> bool {
        *self == OverflowFile::default()
    }
}

/// What a trim surface feature trims at.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum TrimToolFile {
    Bodies { bodies: Vec<ReferenceFile> },
    Plane { plane: PlaneChoiceFile },
}

/// Which pieces of a trimmed sheet, or which part of a cut solid, remain.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum TrimKeepFile {
    Front,
    Behind,
}

/// What a delete face feature does with the hole the faces leave; a file without it deletes, as all did before the
/// option existed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum DeleteFaceOptionFile {
    #[default]
    Delete,
    Patch,
}

impl DeleteFaceOptionFile {
    /// Whether the option is the one a file without it means.
    fn is_delete(&self) -> bool {
        *self == DeleteFaceOptionFile::Delete
    }
}

/// How an extend surface feature runs its sheet on; a file without it extends on the same surface, as all did before
/// the shapes existed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum ExtendShapeFile {
    #[default]
    SameSurface,
    Linear,
    Soft,
}

impl ExtendShapeFile {
    /// Whether the shape is the one a file without it means.
    fn is_same_surface(&self) -> bool {
        *self == ExtendShapeFile::SameSurface
    }
}

/// What a knit feature makes of its sheets.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum KnitResultFile {
    Sheet,
    Solid,
}

/// On which side of its sheets a thicken feature adds its thickness.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum ThickenSideFile {
    Front,
    Behind,
    Both,
}

/// On which side of the faces of its solids a hollow feature lays its walls.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum HollowSideFile {
    Inside,
    Outside,
}

/// Whether the band of a lip feature rises or sinks.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum LipKindFile {
    Lip,
    Groove,
}

/// What a boolean feature does with which bodies.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum BooleanFile {
    Unite {
        bodies: Vec<ReferenceFile>,
    },
    Subtract {
        targets: Vec<ReferenceFile>,
        tools: Vec<ReferenceFile>,
        keep_tools: bool,
    },
    Intersect {
        bodies: Vec<ReferenceFile>,
    },
}

/// A piece of the boundary of a meowNURBS fill: the edge or curve of a sketch and its continuity.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct MeowPieceFile {
    piece: ReferenceFile,
    continuity: ContinuityFile,
}

/// Whether the rectangles of cells of a Subd feature may reach across the edges of its cage.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum SubdFacesFile {
    #[default]
    Merged,
    PerCageFace,
}

impl SubdFacesFile {
    /// True for the default, which is not written.
    fn is_merged(&self) -> bool {
        matches!(self, SubdFacesFile::Merged)
    }
}

/// A Match a Subd feature keeps: the numbers of the vertices of its chain, the references to the curves of its target and
/// its continuity.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct SubdMatchFile {
    chain: Vec<u32>,
    target: Vec<ReferenceFile>,
    continuity: SubdMatchContinuityFile,
}

/// How the surface of a cage continues from a matched chain.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum SubdMatchContinuityFile {
    G0,
    G1,
}

/// The cage of a Subd feature: every element with its number, and the next number of each kind, so that a number is
/// never given twice, also not after elements were removed.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct CageFile {
    vertices: Vec<CageVertexFile>,
    edges: Vec<CageEdgeFile>,
    faces: Vec<CageFaceFile>,
    next_vertex: u32,
    next_edge: u32,
    next_face: u32,
    /// The symmetries of the components of the cage; none for a cage without any, which is not written.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    symmetries: Vec<CageSymmetryFile>,
}

/// The symmetry of one component of a cage: the number of its anchor face and its group.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct CageSymmetryFile {
    component: u32,
    kind: SymmetryKindFile,
}

/// The group and the fundamental domain of a symmetry.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum SymmetryKindFile {
    /// One to three mutually perpendicular planes, the normal of each pointing into the domain.
    Mirror { planes: Vec<AxesFile> },
    /// A turn about an axis by 2π / `count`: the frame whose z axis is the axis and whose x axis points along the first
    /// bounding half-plane.
    Radial { axis: AxesFile, count: u32 },
}

/// A frame as its origin and its three axes, written as they are held, so that what lies exactly on a plane of a
/// symmetry still does after a file.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct AxesFile {
    origin: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
    z: [f64; 3],
}

impl AxesFile {
    /// The file form of a frame.
    fn of(frame: &Frame) -> AxesFile {
        AxesFile {
            origin: frame.origin().into(),
            x: frame.x().into(),
            y: frame.y().into(),
            z: frame.z().into(),
        }
    }

    /// The frame with exactly these axes.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for numbers that are not finite, axes that are no unit vectors or not at a right angle.
    fn frame(&self) -> Result<Frame, Refusal> {
        let [origin, x, y, z] = [self.origin, self.x, self.y, self.z].map(Vec3::from);
        let unit = |v: &Vec3| v.is_finite() && v.is_unit();
        let right = |a: &Vec3, b: &Vec3| a.is_perpendicular_within(*b, 1.0, ANGULAR_RESOLUTION);
        if !(origin.is_finite() && unit(&x) && unit(&y) && unit(&z) && right(&x, &y) && right(&y, &z) && right(&z, &x))
        {
            return Err(Refusal::BadRequest(
                "a frame of a symmetry of a cage has axes that are no unit vectors at a right angle".to_string(),
            ));
        }
        Ok(Frame::from_axes(origin, x, y, z))
    }
}

/// A vertex of a cage.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct CageVertexFile {
    number: u32,
    position: [f64; 3],
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    corner: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    frozen: bool,
}

/// An edge of a cage with its two vertices by number and its tag.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct CageEdgeFile {
    number: u32,
    vertices: [u32; 2],
    #[serde(default, skip_serializing_if = "SharpnessFile::is_smooth")]
    sharpness: SharpnessFile,
}

/// A face of a cage with its vertices by number, in order.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct CageFaceFile {
    number: u32,
    vertices: Vec<u32>,
}

/// The tag of an edge of a cage.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum SharpnessFile {
    #[default]
    Smooth,
    Semi(f32),
    Crease,
}

impl SharpnessFile {
    /// True for the default, which is not written.
    fn is_smooth(&self) -> bool {
        matches!(self, SharpnessFile::Smooth)
    }
}

/// A level of geometric continuity.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
enum ContinuityFile {
    G0,
    G1,
    G2,
    G3,
}

impl ContinuityFile {
    /// The file form of a level of continuity.
    fn of(continuity: Continuity) -> ContinuityFile {
        match continuity {
            Continuity::G0 => ContinuityFile::G0,
            Continuity::G1 => ContinuityFile::G1,
            Continuity::G2 => ContinuityFile::G2,
            Continuity::G3 => ContinuityFile::G3,
        }
    }

    /// The level of continuity of the file form.
    fn continuity(self) -> Continuity {
        match self {
            ContinuityFile::G0 => Continuity::G0,
            ContinuityFile::G1 => Continuity::G1,
            ContinuityFile::G2 => Continuity::G2,
            ContinuityFile::G3 => Continuity::G3,
        }
    }
}

/// The condition a Freeform asks for edges; `condition` absent is free.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct FreeformEdgeFile {
    edge: ReferenceFile,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    condition: Option<ContinuityFile>,
}

/// An entry of a Freeform; `symmetric` absent mirrors nothing.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct FreeformEntryFile {
    degree: [usize; 2],
    spans: [usize; 2],
    points: Vec<[usize; 2]>,
    frame: FreeformFrameFile,
    offset: [f64; 3],
    radius: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    symmetric: Option<PlaneChoiceFile>,
    enabled: bool,
}

/// The axes of the offset of an entry of a Freeform.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
enum FreeformFrameFile {
    World,
    Surface,
    Plane(PlaneChoiceFile),
}

impl FreeformEntryFile {
    /// The file form of an entry.
    fn of(entry: &FreeformEntry, table: &mut NameWriter) -> FreeformEntryFile {
        FreeformEntryFile {
            degree: entry.space.degree,
            spans: entry.space.spans,
            points: entry.points.clone(),
            frame: match &entry.frame {
                FreeformFrame::World => FreeformFrameFile::World,
                FreeformFrame::Surface => FreeformFrameFile::Surface,
                FreeformFrame::Plane(plane) => FreeformFrameFile::Plane(choice_file(plane, table)),
            },
            offset: entry.offset.into(),
            radius: entry.radius,
            symmetric: entry.symmetric.as_ref().map(|plane| choice_file(plane, table)),
            enabled: entry.enabled,
        }
    }
}

/// A connection of a loft: per section its point.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ConnectionFile {
    points: Vec<ProfilePointFile>,
}

/// A point on the profile of a section of a loft: the entity and the fraction of the range of its curve.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ProfilePointFile {
    entity: ReferenceFile,
    at: f64,
}

/// A place on the Faces of a Surface Sketch: the index of the reference of the Face among its Faces, the parameters on
/// the Surface, and per direction the range of the data of the Surface in which the parameter keeps its share
/// ([`CarriedParameters`]); missing where both keep their values.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct SurfacePlaceFile {
    face: u32,
    uv: [f64; 2],
    #[serde(default, skip_serializing_if = "keeps_values")]
    ranges: [Option<[f64; 2]>; 2],
}

/// Whether carried parameters keep their values along both directions: no range to write.
fn keeps_values(ranges: &[Option<[f64; 2]>; 2]) -> bool {
    ranges.iter().all(Option::is_none)
}

/// The place of a point of a Surface Sketch on its Faces ([`PointPlace`]): the place on the main turn and the turn,
/// missing for the main turn.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct PointPlaceFile {
    face: u32,
    uv: [f64; 2],
    #[serde(default, skip_serializing_if = "keeps_values")]
    ranges: [Option<[f64; 2]>; 2],
    #[serde(default, skip_serializing_if = "is_main_turn")]
    turn: i32,
}

/// Whether a turn is the main turn, which the file leaves out.
fn is_main_turn(turn: &i32) -> bool {
    *turn == 0
}

/// A rigid motion of the plane: the angle of its rotation and its shift after it.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct PlaneMotionFile {
    angle: f64,
    shift: [f64; 2],
}

/// The file of a place on the Faces.
fn surface_place_file(place: &SurfacePlace) -> SurfacePlaceFile {
    SurfacePlaceFile {
        face: place.face,
        uv: place.parameters.uv.into(),
        ranges: ranges_file(&place.parameters),
    }
}

/// The ranges of carried parameters as the file writes them.
fn ranges_file(parameters: &CarriedParameters) -> [Option<[f64; 2]>; 2] {
    parameters.ranges.map(|r| r.map(|r| [r.lo(), r.hi()]))
}

/// A reference.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ReferenceFile {
    kind: KindFile,
    name: NameIndex,
}

/// The kind of object a reference points at.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
enum KindFile {
    Body,
    Face,
    Edge,
    Vertex,
    Sketch,
    SketchEntity,
    SketchPoint,
    Region,
    Plane,
    Point,
    /// Added without a new version of the format, as the helix that makes the curve.
    Curve,
    /// Added without a new version of the format, as the pieces of the curves of sketches.
    SketchPiece,
    /// Added without a new version of the format, as the pieces of edges.
    EdgePiece,
    /// Added without a new version of the format, as the points of construction curves.
    CurvePoint,
}

/// Which heights over the plane of a projection count.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum ProjectionSenseFile {
    Both,
    Along,
    Against,
}

/// The rebuild of a projection: its degree and its tolerance ([`ProjectCurveFeature::rebuild_within`]).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ProjectionRebuildFile {
    degree: u32,
    tolerance: f64,
}

/// The rebuild of the base of an Edit Curve.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct RebuildFile {
    degree: u32,
    method: RebuildMethodFile,
    hold_ends: bool,
    hold_tangents: bool,
    keep_corners: bool,
}

/// How many control points a rebuild has.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum RebuildMethodFile {
    Count { count: u32 },
    Tolerance { tolerance: f64 },
}

impl RebuildFile {
    /// The file form of a rebuild.
    fn of(rebuild: &Rebuild) -> RebuildFile {
        RebuildFile {
            degree: rebuild.degree,
            method: match rebuild.method {
                RebuildMethod::Count(count) => RebuildMethodFile::Count { count },
                RebuildMethod::Tolerance(tolerance) => RebuildMethodFile::Tolerance { tolerance },
            },
            hold_ends: rebuild.hold_ends,
            hold_tangents: rebuild.hold_tangents,
            keep_corners: rebuild.keep_corners,
        }
    }

    /// The kernel's form. The degree and the count are checked when the feature regenerates.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a tolerance that is not finite.
    fn rebuild(self) -> Result<Rebuild, Refusal> {
        let method = match self.method {
            RebuildMethodFile::Count { count } => RebuildMethod::Count(count),
            RebuildMethodFile::Tolerance { tolerance } => RebuildMethod::Tolerance(finite_tolerance(tolerance)?),
        };
        Ok(Rebuild {
            degree: self.degree,
            method,
            hold_ends: self.hold_ends,
            hold_tangents: self.hold_tangents,
            keep_corners: self.keep_corners,
        })
    }
}

/// A tolerance of a rebuild of the file, which must be finite; whether it lies above the linear resolution the feature
/// decides when it regenerates.
///
/// # Errors
/// [`Refusal::BadRequest`] for a tolerance that is not finite.
fn finite_tolerance(tolerance: f64) -> Result<f64, Refusal> {
    match tolerance.is_finite() {
        true => Ok(tolerance),
        false => Err(Refusal::BadRequest(format!("a rebuild of the file within {tolerance}"))),
    }
}

/// A move of a control point of an Edit Curve.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ControlMoveFile {
    index: u32,
    of: u32,
    share: f64,
    frame: MoveFrameFile,
    offset: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    to: Option<ReferenceFile>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    weight: Option<f64>,
    active: bool,
}

/// The axes of the offset of a move.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum MoveFrameFile {
    World,
    Curve,
}

impl ControlMoveFile {
    /// The file form of a move.
    fn of(m: &ControlMove, table: &mut NameWriter) -> ControlMoveFile {
        ControlMoveFile {
            index: m.index(),
            of: m.of(),
            share: m.share(),
            frame: match m.frame() {
                MoveFrame::World => MoveFrameFile::World,
                MoveFrame::Curve => MoveFrameFile::Curve,
            },
            offset: m.offset().into(),
            to: m.to().map(|r| reference_file(r, table)),
            weight: m.weight(),
            active: m.is_active(),
        }
    }
}

/// The plane a sketch lies on or a construction plane is offset from.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum PlaneChoiceFile {
    Base {
        plane: PlaneFile,
    },
    On {
        reference: ReferenceFile,
    },
    /// Read only: a planar face as files wrote it before a sketch could lie on a construction plane. Read as `On`
    /// with the reference to the face; never written.
    #[serde(skip_serializing)]
    OnFace {
        face: ReferenceFile,
    },
}

/// Where the instances of a pattern lie.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum PatternLayoutFile {
    Linear {
        first: LinearDirectionFile,
        second: Option<LinearDirectionFile>,
        seed_only: bool,
    },
    Circular {
        axis: AxisChoiceFile,
        flip: bool,
        first: CircularDirectionFile,
        second: Option<CircularSecondFile>,
    },
}

/// One direction of a linear pattern.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct LinearDirectionFile {
    direction: AxisChoiceFile,
    flip: bool,
    spacing: f64,
    count: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    up_to: Option<UpToFile>,
    #[serde(default)]
    increment: f64,
    #[serde(default)]
    vary_sketch: bool,
}

/// Instances to vary of a pattern of features.
#[derive(Debug, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct VaryFile {
    variations: Vec<VariationFile>,
    modified: Vec<ModifiedFile>,
}

impl VaryFile {
    /// Whether nothing varies, the default of a file without it.
    fn is_empty(&self) -> bool {
        self.variations.is_empty() && self.modified.is_empty()
    }
}

/// A number of a seed feature that changes from instance to instance.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct VariationFile {
    feature: NameIndex,
    number: NumberFile,
    increments: [f64; 2],
}

/// A number of a seed that can vary: a parameter of a seed feature, or a dimension of a sketch by its constraint.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
enum NumberFile {
    Parameter(ParameterFile),
    Dimension(NameIndex),
}

/// An instance with numbers of its own.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ModifiedFile {
    index: [u32; 2],
    values: Vec<(NameIndex, NumberFile, f64)>,
    #[serde(default)]
    place: [Option<f64>; 2],
}

/// A number of a feature's parameters; a set by its index.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
enum ParameterFile {
    Extent,
    First,
    Second,
    /// Read as `radius` from files written before a fillet had a chord width.
    #[serde(alias = "radius")]
    Size(usize),
    ChamferFirst(usize),
    ChamferSecond(usize),
    ChamferAngle(usize),
    ControlSize(usize, usize),
    ControlRho(usize, usize),
    ControlFraction(usize, usize),
    Distance,
    Angle,
    Twist,
    HoleDiameter,
    HoleDepth,
    HeadDiameter,
    HeadDepth,
    EndOffset(OfTwoFile),
    StartOffset,
    Draft,
    SecondDraft,
    ConicShape,
    CurvatureShape,
    HeadAngle,
    TipAngle,
    ThreadDiameter,
    ThreadPitch,
    ThreadDepth,
    Engagement,
    Pitch,
    Height,
    Revolutions,
    Taper,
    StartAngle,
    Spacing(OfTwoFile),
    Count(OfTwoFile),
    Increment(OfTwoFile),
    UpToOffset(OfTwoFile),
    ModifiedPlace(usize, OfTwoFile),
    Thickness,
    SecondThickness,
    Strength,
    Vector(CoordinateFile),
    Factor,
    Share,
    Degree,
    ControlPoints,
    Tolerance,
    MoveOffset(usize, CoordinateFile),
    MoveWeight(usize),
    Width,
    MoveRadius(usize),
}

/// Which of two sides, ends, directions or arms.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
enum OfTwoFile {
    First,
    Second,
}

impl OfTwoFile {
    /// The file form.
    fn of(which: OfTwo) -> OfTwoFile {
        match which {
            OfTwo::First => OfTwoFile::First,
            OfTwo::Second => OfTwoFile::Second,
        }
    }

    /// The kernel's form.
    fn which(self) -> OfTwo {
        match self {
            OfTwoFile::First => OfTwo::First,
            OfTwoFile::Second => OfTwo::Second,
        }
    }
}

/// A coordinate axis of the world.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
enum CoordinateFile {
    X,
    Y,
    Z,
}

impl CoordinateFile {
    /// The file form of a coordinate.
    fn of(axis: Coordinate) -> CoordinateFile {
        match axis {
            Coordinate::X => CoordinateFile::X,
            Coordinate::Y => CoordinateFile::Y,
            Coordinate::Z => CoordinateFile::Z,
        }
    }

    /// The kernel's form.
    fn coordinate(self) -> Coordinate {
        match self {
            CoordinateFile::X => Coordinate::X,
            CoordinateFile::Y => Coordinate::Y,
            CoordinateFile::Z => Coordinate::Z,
        }
    }
}

/// What a Transform Sketch makes, in the file: a copy with its sketch.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum SketchResultFile {
    Move,
    Copy { sketch: SketchFile },
    Link,
}

/// Where the copy of a Transform Sketch lies before the motion, in the file.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum TransformPlacementFile {
    Source,
    Plane {
        placement: PlaneChoiceFile,
        flip: bool,
    },
    Faces {
        faces: Vec<ReferenceFile>,
        origin: SurfacePlaceFile,
    },
    Space,
}

/// The axes of the motion frame of a Transform Sketch, in the file.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
enum MotionAxesFile {
    Sketch,
    World,
}

/// The motion of a Transform Sketch, in the file: the shift along the axes of its frame in mm, the axis and the angle
/// of the turn in rad.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct SketchMotionFile {
    shift: [f64; 3],
    axis: CoordinateFile,
    angle: f64,
}

/// The frame of the motion of a move of faces, in the file.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
enum MotionSpaceFile {
    World,
    Face,
}

/// The motion of a move of faces, in the file: its frame, the shift along the axes of the frame in mm, the axis and
/// the angle of the turn in rad, and the factor of the scaling.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct FaceMotionFile {
    space: MotionSpaceFile,
    shift: [f64; 3],
    axis: CoordinateFile,
    angle: f64,
    factor: f64,
}

impl FaceMotionFile {
    /// The file form of a motion.
    fn of(motion: &FaceMotion) -> FaceMotionFile {
        FaceMotionFile {
            space: match motion.space {
                MotionSpace::World => MotionSpaceFile::World,
                MotionSpace::Face => MotionSpaceFile::Face,
            },
            shift: motion.shift.into(),
            axis: CoordinateFile::of(motion.axis),
            angle: motion.angle,
            factor: motion.factor,
        }
    }

    /// The kernel's form.
    fn motion(&self) -> FaceMotion {
        FaceMotion {
            space: match self.space {
                MotionSpaceFile::World => MotionSpace::World,
                MotionSpaceFile::Face => MotionSpace::Face,
            },
            shift: Vec3::from(self.shift),
            axis: self.axis.coordinate(),
            angle: self.angle,
            factor: self.factor,
        }
    }
}

/// The expression a number of a feature follows.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct DriverFile {
    number: ParameterFile,
    expression: String,
}

/// A variable of the part.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct VariableFile {
    name: String,
    expression: String,
}

/// The drivers of a feature in the file.
fn drivers_file(feature: &Feature) -> Vec<DriverFile> {
    feature
        .drivers()
        .iter()
        .map(|(number, expression)| DriverFile {
            number: ParameterFile::of(*number),
            expression: expression.text().to_string(),
        })
        .collect()
}

/// The file form of a number of a seed that can vary.
fn number_file(number: &VariedNumber, table: &mut NameWriter) -> NumberFile {
    match number {
        VariedNumber::Parameter(parameter) => NumberFile::Parameter(ParameterFile::of(*parameter)),
        VariedNumber::Dimension(dimension) => NumberFile::Dimension(table.name(dimension)),
    }
}

impl ParameterFile {
    /// The file form of a number of a feature's parameters.
    fn of(parameter: FeatureParameter) -> ParameterFile {
        match parameter {
            FeatureParameter::Extent => ParameterFile::Extent,
            FeatureParameter::First => ParameterFile::First,
            FeatureParameter::Second => ParameterFile::Second,
            FeatureParameter::Size(set) => ParameterFile::Size(set),
            FeatureParameter::ChamferFirst(set) => ParameterFile::ChamferFirst(set),
            FeatureParameter::ChamferSecond(set) => ParameterFile::ChamferSecond(set),
            FeatureParameter::ChamferAngle(set) => ParameterFile::ChamferAngle(set),
            FeatureParameter::ControlSize(set, c) => ParameterFile::ControlSize(set, c),
            FeatureParameter::ControlRho(set, c) => ParameterFile::ControlRho(set, c),
            FeatureParameter::ControlFraction(set, c) => ParameterFile::ControlFraction(set, c),
            FeatureParameter::Distance => ParameterFile::Distance,
            FeatureParameter::Angle => ParameterFile::Angle,
            FeatureParameter::Twist => ParameterFile::Twist,
            FeatureParameter::HoleDiameter => ParameterFile::HoleDiameter,
            FeatureParameter::HoleDepth => ParameterFile::HoleDepth,
            FeatureParameter::HeadDiameter => ParameterFile::HeadDiameter,
            FeatureParameter::HeadDepth => ParameterFile::HeadDepth,
            FeatureParameter::EndOffset(side) => ParameterFile::EndOffset(OfTwoFile::of(side)),
            FeatureParameter::StartOffset => ParameterFile::StartOffset,
            FeatureParameter::Draft => ParameterFile::Draft,
            FeatureParameter::SecondDraft => ParameterFile::SecondDraft,
            FeatureParameter::ConicShape => ParameterFile::ConicShape,
            FeatureParameter::CurvatureShape => ParameterFile::CurvatureShape,
            FeatureParameter::HeadAngle => ParameterFile::HeadAngle,
            FeatureParameter::TipAngle => ParameterFile::TipAngle,
            FeatureParameter::ThreadDiameter => ParameterFile::ThreadDiameter,
            FeatureParameter::ThreadPitch => ParameterFile::ThreadPitch,
            FeatureParameter::ThreadDepth => ParameterFile::ThreadDepth,
            FeatureParameter::Engagement => ParameterFile::Engagement,
            FeatureParameter::Pitch => ParameterFile::Pitch,
            FeatureParameter::Height => ParameterFile::Height,
            FeatureParameter::Width => ParameterFile::Width,
            FeatureParameter::Revolutions => ParameterFile::Revolutions,
            FeatureParameter::Taper => ParameterFile::Taper,
            FeatureParameter::StartAngle => ParameterFile::StartAngle,
            FeatureParameter::Spacing(direction) => ParameterFile::Spacing(OfTwoFile::of(direction)),
            FeatureParameter::Count(direction) => ParameterFile::Count(OfTwoFile::of(direction)),
            FeatureParameter::Increment(direction) => ParameterFile::Increment(OfTwoFile::of(direction)),
            FeatureParameter::UpToOffset(direction) => ParameterFile::UpToOffset(OfTwoFile::of(direction)),
            FeatureParameter::ModifiedPlace(entry, direction) => {
                ParameterFile::ModifiedPlace(entry, OfTwoFile::of(direction))
            }
            FeatureParameter::Thickness => ParameterFile::Thickness,
            FeatureParameter::SecondThickness => ParameterFile::SecondThickness,
            FeatureParameter::Strength => ParameterFile::Strength,
            FeatureParameter::Vector(axis) => ParameterFile::Vector(CoordinateFile::of(axis)),
            FeatureParameter::Factor => ParameterFile::Factor,
            FeatureParameter::Share => ParameterFile::Share,
            FeatureParameter::Degree => ParameterFile::Degree,
            FeatureParameter::ControlPoints => ParameterFile::ControlPoints,
            FeatureParameter::Tolerance => ParameterFile::Tolerance,
            FeatureParameter::MoveOffset(entry, axis) => ParameterFile::MoveOffset(entry, CoordinateFile::of(axis)),
            FeatureParameter::MoveWeight(entry) => ParameterFile::MoveWeight(entry),
            FeatureParameter::MoveRadius(entry) => ParameterFile::MoveRadius(entry),
        }
    }

    /// The kernel's form.
    fn parameter(self) -> FeatureParameter {
        match self {
            ParameterFile::Extent => FeatureParameter::Extent,
            ParameterFile::First => FeatureParameter::First,
            ParameterFile::Second => FeatureParameter::Second,
            ParameterFile::Size(set) => FeatureParameter::Size(set),
            ParameterFile::ChamferFirst(set) => FeatureParameter::ChamferFirst(set),
            ParameterFile::ChamferSecond(set) => FeatureParameter::ChamferSecond(set),
            ParameterFile::ChamferAngle(set) => FeatureParameter::ChamferAngle(set),
            ParameterFile::ControlSize(set, c) => FeatureParameter::ControlSize(set, c),
            ParameterFile::ControlRho(set, c) => FeatureParameter::ControlRho(set, c),
            ParameterFile::ControlFraction(set, c) => FeatureParameter::ControlFraction(set, c),
            ParameterFile::Distance => FeatureParameter::Distance,
            ParameterFile::Angle => FeatureParameter::Angle,
            ParameterFile::Twist => FeatureParameter::Twist,
            ParameterFile::HoleDiameter => FeatureParameter::HoleDiameter,
            ParameterFile::HoleDepth => FeatureParameter::HoleDepth,
            ParameterFile::HeadDiameter => FeatureParameter::HeadDiameter,
            ParameterFile::HeadDepth => FeatureParameter::HeadDepth,
            ParameterFile::EndOffset(side) => FeatureParameter::EndOffset(side.which()),
            ParameterFile::StartOffset => FeatureParameter::StartOffset,
            ParameterFile::Draft => FeatureParameter::Draft,
            ParameterFile::SecondDraft => FeatureParameter::SecondDraft,
            ParameterFile::ConicShape => FeatureParameter::ConicShape,
            ParameterFile::CurvatureShape => FeatureParameter::CurvatureShape,
            ParameterFile::HeadAngle => FeatureParameter::HeadAngle,
            ParameterFile::TipAngle => FeatureParameter::TipAngle,
            ParameterFile::ThreadDiameter => FeatureParameter::ThreadDiameter,
            ParameterFile::ThreadPitch => FeatureParameter::ThreadPitch,
            ParameterFile::ThreadDepth => FeatureParameter::ThreadDepth,
            ParameterFile::Engagement => FeatureParameter::Engagement,
            ParameterFile::Pitch => FeatureParameter::Pitch,
            ParameterFile::Height => FeatureParameter::Height,
            ParameterFile::Width => FeatureParameter::Width,
            ParameterFile::Revolutions => FeatureParameter::Revolutions,
            ParameterFile::Taper => FeatureParameter::Taper,
            ParameterFile::StartAngle => FeatureParameter::StartAngle,
            ParameterFile::Spacing(direction) => FeatureParameter::Spacing(direction.which()),
            ParameterFile::Count(direction) => FeatureParameter::Count(direction.which()),
            ParameterFile::Increment(direction) => FeatureParameter::Increment(direction.which()),
            ParameterFile::UpToOffset(direction) => FeatureParameter::UpToOffset(direction.which()),
            ParameterFile::ModifiedPlace(entry, direction) => FeatureParameter::ModifiedPlace(entry, direction.which()),
            ParameterFile::Thickness => FeatureParameter::Thickness,
            ParameterFile::SecondThickness => FeatureParameter::SecondThickness,
            ParameterFile::Strength => FeatureParameter::Strength,
            ParameterFile::Vector(axis) => FeatureParameter::Vector(axis.coordinate()),
            ParameterFile::Factor => FeatureParameter::Factor,
            ParameterFile::Share => FeatureParameter::Share,
            ParameterFile::Degree => FeatureParameter::Degree,
            ParameterFile::ControlPoints => FeatureParameter::ControlPoints,
            ParameterFile::Tolerance => FeatureParameter::Tolerance,
            ParameterFile::MoveOffset(entry, axis) => FeatureParameter::MoveOffset(entry, axis.coordinate()),
            ParameterFile::MoveWeight(entry) => FeatureParameter::MoveWeight(entry),
            ParameterFile::MoveRadius(entry) => FeatureParameter::MoveRadius(entry),
        }
    }
}

/// Where the last instance of a linear direction lies: at a reference, less an offset.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct UpToFile {
    reference: ReferenceFile,
    offset: f64,
    reverse_offset: bool,
    /// The count is given; otherwise the spacing.
    count_given: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    from: Option<ReferenceFile>,
}

/// One arm of a circular pattern.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct CircularDirectionFile {
    spacing: AngularSpacingFile,
    count: u32,
    #[serde(default)]
    increment: f64,
}

/// How the instances of an arm of a circular pattern are spaced.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum AngularSpacingFile {
    Instance { angle: f64 },
    Equal { total: f64 },
}

/// The second arm of a circular pattern.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum CircularSecondFile {
    Symmetric,
    Own { direction: CircularDirectionFile },
}

/// The choice of a direction or an axis.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum AxisChoiceFile {
    Base { axis: AxisFile },
    On { reference: ReferenceFile },
    Dimension { dimension: NameIndex },
}

/// A base axis.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
enum AxisFile {
    X,
    Y,
    Z,
}

impl AxisFile {
    /// The file form of `axis`.
    fn of(axis: BaseAxis) -> AxisFile {
        match axis {
            BaseAxis::X => AxisFile::X,
            BaseAxis::Y => AxisFile::Y,
            BaseAxis::Z => AxisFile::Z,
        }
    }

    /// The base axis.
    fn axis(self) -> BaseAxis {
        match self {
            AxisFile::X => BaseAxis::X,
            AxisFile::Y => BaseAxis::Y,
            AxisFile::Z => BaseAxis::Z,
        }
    }
}

/// How a transform moves its bodies.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum MotionFile {
    Translate {
        vector: [f64; 3],
    },
    Along {
        direction: AxisChoiceFile,
        distance: f64,
        flip: bool,
    },
    Between {
        from: PointChoiceFile,
        to: PointChoiceFile,
    },
    Rotate {
        axis: AxisChoiceFile,
        angle: f64,
        flip: bool,
    },
    Scale {
        centre: PointChoiceFile,
        factor: f64,
    },
}

/// How a construction point is made.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum PointDefinitionFile {
    OnCurve { curve: ReferenceFile, share: f64 },
}

/// The size of a helix by two of its pitch, height and revolutions.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum HelixSizeFile {
    PitchRevolutions { pitch: f64, revolutions: f64 },
    HeightRevolutions { height: f64, revolutions: f64 },
    HeightPitch { height: f64, pitch: f64 },
}

/// How a construction plane is made.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum PlaneDefinitionFile {
    Offset {
        base: PlaneChoiceFile,
        distance: f64,
        reverse: bool,
    },
    ThroughPoint {
        base: PlaneChoiceFile,
        point: PointChoiceFile,
    },
    ThreePoints {
        points: [PointChoiceFile; 3],
    },
    NormalToLine {
        line: ReferenceFile,
        point: PointChoiceFile,
    },
    NormalToCurve {
        curve: ReferenceFile,
        point: PointChoiceFile,
    },
    Middle {
        of: PlaneMiddleFile,
    },
    AtAngle {
        line: PlaneLineFile,
        from: Option<AngleFromFile>,
        angle: f64,
        reverse: bool,
    },
    Fixed {
        point: [f64; 3],
        normal: [f64; 3],
    },
}

/// The line a construction plane turns about: an object as a reference, as files wrote it before a plane turned about
/// an axis of the world; a base axis or a dimension as the choice of an axis. Added without a new version of the
/// format: an older kernel refuses a file with a choice here as a reference without its kind.
#[derive(Debug, Serialize, Deserialize)]
#[serde(untagged)]
enum PlaneLineFile {
    Reference(ReferenceFile),
    Choice(AxisChoiceFile),
}

/// A point something passes through.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum PointChoiceFile {
    Origin,
    On { reference: ReferenceFile },
}

/// What a construction plane lies in the middle of.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum PlaneMiddleFile {
    Planes {
        first: PlaneChoiceFile,
        second: PlaneChoiceFile,
        other_bisector: bool,
    },
    Line {
        line: ReferenceFile,
    },
    Points {
        first: PointChoiceFile,
        second: PointChoiceFile,
    },
}

/// What the angle of a plane about a line is measured from.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum AngleFromFile {
    Plane { plane: PlaneChoiceFile },
    Point { point: PointChoiceFile },
    Line { line: ReferenceFile },
}

/// A base plane.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
enum PlaneFile {
    Top,
    Front,
    Right,
}

impl PlaneFile {
    /// The file form of `plane`.
    fn of(plane: BasePlane) -> PlaneFile {
        match plane {
            BasePlane::Top => PlaneFile::Top,
            BasePlane::Front => PlaneFile::Front,
            BasePlane::Right => PlaneFile::Right,
        }
    }

    /// The base plane.
    fn plane(self) -> BasePlane {
        match self {
            PlaneFile::Top => BasePlane::Top,
            PlaneFile::Front => BasePlane::Front,
            PlaneFile::Right => BasePlane::Right,
        }
    }
}

/// How far an extrusion goes.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum ExtentFile {
    OneSide { end: EndFile },
    TwoSides { first: EndFile, second: EndFile },
    Symmetric { length: f64 },
}

/// The draft of one side of an extrusion: the angle in radians and whether the profile grows.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct DraftFile {
    angle: f64,
    outward: bool,
}

impl DraftFile {
    /// The draft as the file holds it.
    fn of(draft: Draft) -> DraftFile {
        DraftFile {
            angle: draft.angle,
            outward: draft.outward,
        }
    }

    /// The draft of the kernel.
    fn draft(self) -> Draft {
        Draft {
            angle: self.angle,
            outward: self.outward,
        }
    }
}

/// The thickness of the wall of a thin feature on each side of its contours, in mm.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", rename_all_fields = "camelCase", deny_unknown_fields)]
enum ThinFile {
    /// The whole thickness in front of the contours.
    Front(f64),
    /// The whole thickness behind the contours.
    Back(f64),
    /// Half the thickness on each side.
    Symmetric(f64),
    /// A thickness of its own on each side.
    TwoSides { front: f64, back: f64 },
}

impl ThinFile {
    /// The file form of the wall of a feature: none for a solid or a surface.
    fn of(result: &ProfileResult) -> Option<ThinFile> {
        match result {
            ProfileResult::Thin { wall, .. } => Some(ThinFile::of_wall(*wall)),
            ProfileResult::Solid(_) | ProfileResult::Surface => None,
        }
    }

    /// The file form of `wall`.
    fn of_wall(wall: ThinWall) -> ThinFile {
        match wall {
            ThinWall::Front(t) => ThinFile::Front(t),
            ThinWall::Back(t) => ThinFile::Back(t),
            ThinWall::Symmetric(t) => ThinFile::Symmetric(t),
            ThinWall::TwoSides { front, back } => ThinFile::TwoSides { front, back },
        }
    }

    /// The wall this file form holds.
    fn wall(self) -> ThinWall {
        match self {
            ThinFile::Front(t) => ThinWall::Front(t),
            ThinFile::Back(t) => ThinWall::Back(t),
            ThinFile::Symmetric(t) => ThinWall::Symmetric(t),
            ThinFile::TwoSides { front, back } => ThinWall::TwoSides { front, back },
        }
    }
}

/// Where an extrusion starts.
#[derive(Debug, Default, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum StartFile {
    /// In the plane of the sketch.
    #[default]
    Sketch,
    /// In the plane parallel to the sketch at the distance in mm along the direction of the extrusion.
    Offset { distance: f64 },
}

impl StartFile {
    /// Whether the extrusion starts at its sketch, which is not written.
    fn is_sketch(&self) -> bool {
        matches!(self, StartFile::Sketch)
    }
}

/// How far a revolution turns, the angles in radians.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum RevolveExtentFile {
    OneSide { angle: f64 },
    TwoSides { first: f64, second: f64 },
    Symmetric { angle: f64 },
}

/// Where one side of an extrusion ends.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum EndFile {
    Blind {
        length: f64,
    },
    /// Up to a vertex. The offset of every end up to an object is absent in files written before an end could lie
    /// before or beyond its object, and not written where it is 0, so that such files stay as they were; an older
    /// kernel refuses a file with it as an unknown field instead of misreading it.
    UpToVertex {
        vertex: ReferenceFile,
        #[serde(default, skip_serializing_if = "is_zero")]
        offset: f64,
    },
    /// Up to a face, a base plane or a construction plane. Added without a new version of the format, as
    /// `ThroughAll`. Read also as `plane`, its name while the end took only planes.
    UpToFace {
        #[serde(alias = "plane")]
        face: PlaneChoiceFile,
        #[serde(default, skip_serializing_if = "is_zero")]
        offset: f64,
    },
    /// Up to the next solid. Added as `UpToFace`.
    UpToNext {
        #[serde(default, skip_serializing_if = "is_zero")]
        offset: f64,
    },
    /// Up to one solid. Added as `UpToFace`.
    UpToBody {
        body: ReferenceFile,
        #[serde(default, skip_serializing_if = "is_zero")]
        offset: f64,
    },
    /// Without a length: the feature derives it at every regeneration. Added without a new version of the format:
    /// the files written before read as they did, and an older kernel refuses a file with it as an unknown variant
    /// instead of misreading it.
    ThroughAll,
}

/// What an extrusion, a revolution, a sweep or a loft builds: what happens to its tool bodies, the others than a new
/// body with the references of their scope; or a surface, whose sheets are new bodies. `Surface` was added without a
/// new version of the format: a file with it is one an older kernel cannot misread, it refuses the unknown variant.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum OperationFile {
    NewBody,
    Add(Vec<ReferenceFile>),
    Remove(Vec<ReferenceFile>),
    Intersect(Vec<ReferenceFile>),
    Surface,
}

impl OperationFile {
    /// A new body, what the copies of a seed of bodies are where a file holds no operation for them.
    fn new_body() -> OperationFile {
        OperationFile::NewBody
    }

    /// True for a new body, which a file leaves out for the copies of a seed of bodies.
    fn is_new_body(&self) -> bool {
        matches!(self, OperationFile::NewBody)
    }
}

/// The content of a sketch.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct SketchFile {
    /// The space of the sketch; missing for a planar sketch, as in files written before sketches could be spatial.
    #[serde(default, skip_serializing_if = "SpaceFile::is_planar")]
    space: SpaceFile,
    counters: Vec<CounterFile>,
    next_piece: u32,
    /// The derivations; missing in files written before sketches had them.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    derivations: Vec<DerivationFile>,
    /// R of a Surface Sketch, the motion by which its flat goes around; missing in every other sketch and where the
    /// flat does not go around.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    turn_motion: Option<PlaneMotionFile>,
    points: Vec<PointFile>,
    entities: Vec<EntityFile>,
    constraints: Vec<ConstraintFile>,
}

/// The space a sketch lies in.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum SpaceFile {
    /// The plane z = 0 of its frame.
    #[default]
    Planar,
    /// The space of its frame.
    Spatial,
}

impl SpaceFile {
    /// True for a planar sketch, whose file leaves its space out.
    fn is_planar(&self) -> bool {
        *self == SpaceFile::Planar
    }
}

/// A point of a sketch, at (x, y) in its plane, or at (x, y, z) in its space.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct PointFile {
    name: NameIndex,
    position: [f64; 2],
    /// The z of a point of a spatial sketch; missing in a planar sketch, whose points have z = 0.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    z: Option<f64>,
    /// The derivation the point belongs to; missing for a point of the user.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    derivation: Option<NameIndex>,
    /// The place of a point of a Surface Sketch on its Faces; missing in every other sketch, for a point of a
    /// derivation or a copy and where the Faces had no place for it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    place: Option<PointPlaceFile>,
    /// The point this one is the copy of on another turn of a Surface Sketch; missing for every other point.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    copy: Option<TurnCopyFile>,
}

/// The original of a copy on another turn of a Surface Sketch and the turn, counted from the original.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct TurnCopyFile {
    of: NameIndex,
    turn: i32,
}

/// A derivation of a sketch.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct DerivationFile {
    name: NameIndex,
    kind: DerivationKindFile,
    sources: Vec<ReferenceFile>,
    construction: bool,
    /// Whether it is held: it has no sources and keeps what it yields. Absent in files written before derivations were
    /// held, and not written where it is not.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    held: bool,
}

/// What a derivation does.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum DerivationKindFile {
    Convert,
    Offset {
        distance: f64,
    },
    Intersection,
    Silhouette,
    /// Added without a new version of the format, as the fixed plane it yields.
    Plane,
    /// The boundary of the Faces of a Surface Sketch, without sources. Added without a new version of the format, as
    /// the Surface Sketch.
    Boundary,
}

/// An entity of a sketch.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct EntityFile {
    name: NameIndex,
    geometry: GeometryFile,
    construction: bool,
    /// The derivation the entity belongs to; missing for an entity of the user.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    derivation: Option<NameIndex>,
    /// The entity this one is the copy of on another turn of a Surface Sketch; missing for every other entity.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    copy: Option<TurnCopyFile>,
}

/// The kind of an entity on its points.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum GeometryFile {
    Point {
        point: NameIndex,
    },
    Line {
        start: NameIndex,
        end: NameIndex,
    },
    Circle {
        center: NameIndex,
        radius: f64,
    },
    Arc {
        center: NameIndex,
        start: NameIndex,
        mid: NameIndex,
        end: NameIndex,
    },
    Ellipse {
        center: NameIndex,
        major: NameIndex,
        minor: NameIndex,
    },
    EllipticalArc {
        center: NameIndex,
        major: NameIndex,
        minor: NameIndex,
        start: NameIndex,
        mid: NameIndex,
        end: NameIndex,
    },
    /// Added without a new version of the format: an older kernel refuses a file with it as an unknown variant
    /// instead of misreading it.
    InterpolatingSpline {
        points: Vec<NameIndex>,
        ends: SplineEndsFile,
        /// Added without a new version of the format: an older kernel refuses a file with it as an unknown field.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        nodes: Option<Vec<f64>>,
    },
    /// Added without a new version of the format, as the spline through points. The control points, the degree, the
    /// periodicity and the knots of a spline that has its own; the control polygon is kept as the lines it is.
    ControlPointSpline {
        points: Vec<NameIndex>,
        degree: usize,
        closed: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        knots: Option<Vec<f64>>,
    },
    /// Added without a new version of the format, as the spline. The string and the name of the font; the outline is
    /// set again from the font when the file is read.
    Text {
        origin: NameIndex,
        top: NameIndex,
        text: String,
        font: String,
    },
    /// Added without a new version of the format, as the spline. The curve as the sketch holds it, its range and the
    /// points at its ends (none for a closed curve). The Curve on the Faces a fixed curve of a Surface Sketch was
    /// converted from is not kept: its derivation yields it anew with the curve when the sketch regenerates.
    FixedCurve {
        curve: CurveFile,
        t0: f64,
        t1: f64,
        ends: Option<[NameIndex; 2]>,
    },
    /// Added without a new version of the format, as the fixed curve. A plane a derivation took into a 3D sketch: a
    /// point of it and its unit normal, in the coordinates of the sketch.
    FixedPlane {
        origin: [f64; 3],
        normal: [f64; 3],
    },
}

/// A curve of the geometry as the file keeps it, exactly: a line, a circle or an ellipse by its frame (x and y; z is
/// their cross product) and its sizes, a NURBS curve by its knots, control points, weights and winding.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum CurveFile {
    Line {
        origin: [f64; 3],
        direction: [f64; 3],
    },
    Circle {
        center: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        radius: f64,
    },
    Ellipse {
        center: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        major: f64,
        minor: f64,
    },
    Nurbs {
        degree: usize,
        knots: Vec<f64>,
        periodic: bool,
        points: Vec<[f64; 3]>,
        /// Empty for a curve that is not rational.
        weights: Vec<f64>,
        winding: [f64; 3],
    },
}

impl CurveFile {
    /// The file form of a curve.
    ///
    /// # Preconditions
    /// The curve is no curve on a surface: a fixed curve of a sketch holds a line, a circle, an ellipse or a NURBS
    /// curve, its derivation fits a curve on a surface.
    fn of(curve: &Curve) -> CurveFile {
        match curve {
            Curve::Line(l) => CurveFile::Line {
                origin: l.origin().into(),
                direction: l.direction().into(),
            },
            Curve::Circle(c) => CurveFile::Circle {
                center: c.frame().origin().into(),
                x: c.frame().x().into(),
                y: c.frame().y().into(),
                radius: c.radius(),
            },
            Curve::Ellipse(e) => CurveFile::Ellipse {
                center: e.frame().origin().into(),
                x: e.frame().x().into(),
                y: e.frame().y().into(),
                major: e.major(),
                minor: e.minor(),
            },
            Curve::Nurbs(n) => CurveFile::Nurbs {
                degree: n.knots().degree(),
                knots: n.knots().knots().to_vec(),
                periodic: n.knots().is_periodic(),
                points: n.points().iter().map(|&p| p.into()).collect(),
                weights: n.weights().to_vec(),
                winding: n.winding().into(),
            },
            Curve::Surface(_) => {
                panic!("a fixed curve holds no curve on a surface: its derivation fits one")
            }
        }
    }

    /// The curve of the file form.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for data that make no curve: a direction of a line that is no unit vector, axes of a
    /// frame that are no unit vectors at a right angle, a radius or semi-axes that are not finite and positive (the major one not below the
    /// minor one), knots, control points or weights that make no NURBS curve.
    fn curve(&self) -> Result<Curve, Refusal> {
        let bad = |what: &str| Refusal::BadRequest(format!("a fixed curve of the file is not valid: {what}"));
        // Two unit vectors whose cross product is one are at a right angle.
        let frame = |center: &[f64; 3], x: &[f64; 3], y: &[f64; 3]| {
            let (x, y) = (Vec3::from(*x), Vec3::from(*y));
            let z = x.cross(y);
            if !(x.is_unit() && y.is_unit() && z.is_unit()) {
                return Err(bad("the axes of its frame are no unit vectors at a right angle"));
            }
            Frame::new(Vec3::from(*center), z, x).ok_or_else(|| bad("the axes of its frame are parallel"))
        };
        let positive = |v: f64| {
            v.is_finite()
                && compare_exact(v, 0.0, "a size as read, checked against the precondition") == Ordering::Greater
        };
        Ok(match self {
            CurveFile::Line { origin, direction } => {
                let direction = Vec3::from(*direction);
                if !direction.is_unit() {
                    return Err(bad("the direction of a line is no unit vector"));
                }
                Curve::Line(Line::new(Vec3::from(*origin), direction))
            }
            CurveFile::Circle { center, x, y, radius } => {
                if !positive(*radius) {
                    return Err(bad("the radius of a circle is not positive"));
                }
                Curve::Circle(Circle::new(frame(center, x, y)?, *radius))
            }
            CurveFile::Ellipse {
                center,
                x,
                y,
                major,
                minor,
            } => {
                let ordered = compare_exact(*major, *minor, "semi-axes as read, checked against the precondition")
                    != Ordering::Less;
                if !positive(*major) || !positive(*minor) || !ordered {
                    return Err(bad(
                        "the semi-axes of an ellipse are not positive with the major one first",
                    ));
                }
                Curve::Ellipse(Ellipse::new(frame(center, x, y)?, *major, *minor))
            }
            CurveFile::Nurbs {
                degree,
                knots,
                periodic,
                points,
                weights,
                winding,
            } => {
                let knots = KnotVector::new(*degree, knots.clone(), *periodic).map_err(|e| bad(&format!("{e:?}")))?;
                let points = points.iter().map(|&p| Vec3::from(p)).collect();
                let curve = NurbsCurve::wound(Arc::new(knots), points, weights.clone(), Vec3::from(*winding))
                    .map_err(|e| bad(&format!("{e:?}")))?;
                Curve::Nurbs(Arc::new(curve))
            }
        })
    }
}

/// How the ends of a spline through fit points are fixed: open, with the derivative at each end where one is given (x
/// and y in a planar sketch, x, y and z in a spatial one), or closed.
/// The ends of a spline as the file keeps them.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum SplineEndsFile {
    Open {
        start: Option<SplineEndFile>,
        end: Option<SplineEndFile>,
    },
    Closed,
}

/// An end of a spline as the file keeps it: the name of its handle; in a file written before a spline had handles, the
/// derivative there by its parameter, in the coordinates of its sketch, which is read as a handle with its leg where it
/// puts it ([`Reading::spline_handles`]).
#[derive(Debug, Serialize, Deserialize)]
#[serde(untagged)]
enum SplineEndFile {
    Handle(NameIndex),
    Derivative(Vec<f64>),
}

impl SplineEndsFile {
    /// The file form of the ends `ends` of a spline, with `name` the number of a handle in the table of names.
    fn of<P>(ends: &CubicEnds<P>, mut name: impl FnMut(&P) -> NameIndex) -> SplineEndsFile {
        match ends {
            CubicEnds::Open([start, end]) => SplineEndsFile::Open {
                start: start.as_ref().map(|h| SplineEndFile::Handle(name(h))),
                end: end.as_ref().map(|h| SplineEndFile::Handle(name(h))),
            },
            CubicEnds::Closed => SplineEndsFile::Closed,
        }
    }
}

/// Gives the splines of the content of the sketch `sketch` that a file read with a derivative at an end, a file written
/// before a spline had handles, the handles of those ends: a point H = P + D/3 at the start and P − D/3 at the end, P
/// the end point and D the derivative, where the second control point of one cubic Bézier span would lie, and its leg,
/// a construction line from the end to it, as the edit that shows a handle puts them; named by the next numbers of
/// their kinds, so that the spline keeps its shape.
///
/// # Errors
/// [`Refusal::BadRequest`] for a spline whose end point is no point of the content.
fn spline_handles(
    sketch: &Name,
    derivatives: &[(usize, usize, Vec3)],
    points: &mut Vec<ContentPoint>,
    entities: &mut Vec<ContentEntity>,
    counters: &mut NameCounters,
) -> Result<(), Refusal> {
    for &(index, k, derivative) in derivatives {
        let EntityGeometry::InterpolatingSpline(spline) = &entities[index].geometry else {
            unreachable!("a derivative was read for a spline")
        };
        let end = if k == 0 {
            spline.points.first()
        } else {
            spline.points.last()
        };
        let end = end
            .cloned()
            .ok_or_else(|| Refusal::BadRequest("a spline without fit points".to_string()))?;
        let at = points
            .iter()
            .find(|p| p.name == end)
            .map(|p| p.position)
            .ok_or_else(|| Refusal::BadRequest(format!("{} is no point of its sketch", end.to_text())))?;
        let third = derivative * (1.0 / 3.0);
        let handle = Name::numbered(
            Some(sketch.clone()),
            Token::SketchPoint,
            counters.next(Token::SketchPoint),
        );
        let leg = Name::numbered(Some(sketch.clone()), Token::Line, counters.next(Token::Line));
        points.push(ContentPoint {
            name: handle.clone(),
            position: if k == 0 { at + third } else { at - third },
            derivation: None,
            // A handle of an older file: the solve after the next regeneration gives it its place.
            place: None,
            copy: None,
        });
        entities.push(ContentEntity {
            name: leg,
            geometry: EntityGeometry::Line(LineEntity {
                start: end,
                end: handle.clone(),
            }),
            construction: true,
            derivation: None,
            copy: None,
        });
        let EntityGeometry::InterpolatingSpline(spline) = &mut entities[index].geometry else {
            unreachable!("a derivative was read for a spline")
        };
        if let CubicEnds::Open(handles) = &mut spline.ends {
            handles[k] = Some(handle);
        }
    }
    Ok(())
}

/// A vector of a sketch of `space` as the file keeps it: x and y in a planar sketch, x, y and z in a spatial one.
fn sketch_coordinates(v: Vec3, space: SketchSpace) -> Vec<f64> {
    match space {
        SketchSpace::Planar => vec![v.x, v.y],
        SketchSpace::Spatial => vec![v.x, v.y, v.z],
    }
}

/// The vector of a sketch of `space` from its coordinates in the file, the inverse of [`sketch_coordinates`].
///
/// # Errors
/// [`Refusal::BadRequest`] for coordinates that are not two in a planar sketch and three in a spatial one.
fn sketch_vector(coordinates: &[f64], space: SketchSpace) -> Result<Vec3, Refusal> {
    match (space, coordinates) {
        (SketchSpace::Planar, &[x, y]) => Ok(Vec3::new(x, y, 0.0)),
        (SketchSpace::Spatial, &[x, y, z]) => Ok(Vec3::new(x, y, z)),
        _ => Err(Refusal::BadRequest(format!(
            "the vector {coordinates:?} of a sketch of the file has not the coordinates of its sketch"
        ))),
    }
}

/// A constraint of a sketch.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ConstraintFile {
    name: NameIndex,
    condition: ConditionFile,
    /// Where its label is, relative to the anchor of the dimension, in the coordinates of its sketch
    /// ([`sketch_coordinates`]); missing for a label never placed, and in files written before labels were kept.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    label: Option<Vec<f64>>,
    /// The expression of variables of the part the dimension follows; missing where it follows none, and in files
    /// written before parts had variables.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    expression: Option<String>,
}

/// The condition of a constraint, one variant per constraint of the kernel's sketch, on indices of names.
#[derive(Debug, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
enum ConditionFile {
    HorizontalLine {
        line: NameIndex,
    },
    HorizontalPoints {
        a: NameIndex,
        b: NameIndex,
    },
    VerticalLine {
        line: NameIndex,
    },
    VerticalPoints {
        a: NameIndex,
        b: NameIndex,
    },
    DepthLine {
        line: NameIndex,
    },
    DepthPoints {
        a: NameIndex,
        b: NameIndex,
    },
    /// Added without a new version of the format, as the plane it refers to.
    PointOnPlane {
        point: NameIndex,
        plane: NameIndex,
    },
    /// Added without a new version of the format, as the plane it refers to.
    LineOnPlane {
        line: NameIndex,
        plane: NameIndex,
    },
    Parallel {
        line_a: NameIndex,
        line_b: NameIndex,
    },
    Perpendicular {
        line_a: NameIndex,
        line_b: NameIndex,
    },
    Collinear {
        line_a: NameIndex,
        line_b: NameIndex,
    },
    Tangent {
        curve_a: NameIndex,
        curve_b: NameIndex,
    },
    CurvatureContinuous {
        curve_a: NameIndex,
        curve_b: NameIndex,
    },
    G3 {
        curve_a: NameIndex,
        curve_b: NameIndex,
    },
    Concentric {
        a: NameIndex,
        b: NameIndex,
    },
    EqualLength {
        line_a: NameIndex,
        line_b: NameIndex,
    },
    EqualRadius {
        a: NameIndex,
        b: NameIndex,
    },
    /// Read also with `line` for the curve, its name while the middle was that of a line only.
    Midpoint {
        point: NameIndex,
        #[serde(alias = "line")]
        curve: NameIndex,
    },
    Symmetric {
        a: NameIndex,
        b: NameIndex,
        line: NameIndex,
    },
    PointOnCurve {
        point: NameIndex,
        curve: NameIndex,
    },
    Fix {
        point: NameIndex,
    },
    PointPointDistance {
        a: NameIndex,
        b: NameIndex,
        value: f64,
    },
    PointLineDistance {
        point: NameIndex,
        line: NameIndex,
        value: f64,
    },
    LineLineDistance {
        line_a: NameIndex,
        line_b: NameIndex,
        value: f64,
    },
    HorizontalDistance {
        a: NameIndex,
        b: NameIndex,
        value: f64,
    },
    VerticalDistance {
        a: NameIndex,
        b: NameIndex,
        value: f64,
    },
    DepthDistance {
        a: NameIndex,
        b: NameIndex,
        value: f64,
    },
    Angle {
        line_a: NameIndex,
        line_b: NameIndex,
        value: f64,
        /// Missing in files written before the supplementary angle existed, which have none.
        #[serde(default)]
        supplementary: bool,
    },
    Radius {
        circle: NameIndex,
        value: f64,
    },
    Diameter {
        circle: NameIndex,
        value: f64,
    },
    ArcAngle {
        arc: NameIndex,
        value: f64,
    },
    /// Added without a new version of the format, as the spline by control points: |b − a| over a `parts`-th of
    /// |d − c|.
    DistanceRatio {
        a: NameIndex,
        b: NameIndex,
        c: NameIndex,
        d: NameIndex,
        parts: u32,
        value: f64,
    },
    /// Added without a new version of the format, as the spline by control points: a point at a fraction of a curve.
    CurveFraction {
        point: NameIndex,
        curve: NameIndex,
        value: f64,
    },
}

/// A reproduction file of a bug: everything to build the model from the start and run the failed feature again.
/// The input state of the feature is not stored: it is computed again from the features before.
#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
struct BugFileJson {
    format: &'static str,
    version: u32,
    kernel: String,
    feature: usize,
    kind: &'static str,
    module: Option<&'static str>,
    objects: Vec<String>,
    detail: String,
    part: PartFile,
}

/// The content of a part file for the features of `part`.
///
/// # Cost
/// O(features + objects of their sketches + nodes of their names).
pub fn write_part(part: &Part) -> String {
    serde_json::to_string(&part_file_of(part)).expect("a part file serializes to JSON")
}

/// The file of `part`, as [`write_part`] writes it, to be embedded in another file.
///
/// # Cost
/// As [`write_part`].
fn part_file_of(part: &Part) -> PartFile {
    part_file(
        part.features(),
        part.rollback(),
        part.counters(),
        part.appearance(),
        part.variables(),
    )
}

/// The content of the reproduction file of a bug: the part up to and with the failed feature, which feature, what
/// kind of bug, where in the kernel, the objects it named (as text, for developers) and the detail with place and
/// stack. Opening its `part` as a part file regenerates up to the bug.
///
/// # Cost
/// As [`write_part`].
pub fn write_bug(file: &BugFile) -> String {
    let mut counters = NameCounters::new();
    for feature in &file.features {
        if let NameBody::Numbered { kind, number, .. } = feature.name().body() {
            counters.raise(*kind, number.saturating_add(1));
        }
    }
    let json = BugFileJson {
        format: BUG_FORMAT,
        version: FILE_VERSION,
        kernel: file.version.clone(),
        feature: file.feature,
        kind: file.payload.kind.name(),
        module: file.payload.module.map(|m| m.name()),
        objects: file.payload.objects.iter().map(Name::to_text).collect(),
        detail: file.payload.detail.clone(),
        part: part_file(
            &file.features,
            (file.feature + 1).min(file.features.len()),
            &counters,
            &Appearance::default(),
            &file.variables,
        ),
    };
    serde_json::to_string_pretty(&json).expect("a bug file serializes to JSON")
}

/// The file of a list of features with the looks and the variables of the part.
fn part_file(
    features: &[Feature],
    rollback: usize,
    counters: &NameCounters,
    appearance: &Appearance,
    variables: &VariableTable,
) -> PartFile {
    let mut table = NameWriter::default();
    let features = features.iter().map(|f| feature_file(f, &mut table)).collect();
    let appearance = AppearanceFile {
        part: appearance.part().map(LookFile::of),
        features: appearance
            .features()
            .iter()
            .map(|(feature, look)| FeatureLookFile {
                feature: table.name(feature),
                look: LookFile::of(look),
            })
            .collect(),
        faces: appearance
            .faces()
            .iter()
            .map(|(face, look)| FaceLookFile {
                face: reference_file(face, &mut table),
                look: LookFile::of(look),
            })
            .collect(),
    };
    PartFile {
        format: PART_FORMAT.to_string(),
        version: FILE_VERSION,
        names: table.nodes,
        groups: table.groups,
        counters: counter_files(counters),
        features,
        rollback,
        appearance,
        variables: variables
            .rows()
            .iter()
            .map(|v| VariableFile {
                name: v.name.clone(),
                expression: v.expression.clone(),
            })
            .collect(),
    }
}

/// The counters that have drawn a number, in the order of the tokens.
fn counter_files(counters: &NameCounters) -> Vec<CounterFile> {
    Token::ALL
        .iter()
        .filter(|&&t| counters.peek(t) > FIRST_NUMBER)
        .map(|&t| CounterFile {
            kind: t.value(),
            next: counters.peek(t),
        })
        .collect()
}

/// The table of names of a file being written.
///
/// Invariant: `index` holds the index of every node in `nodes`, `groups_at` the index of every group in `groups` by
/// the address of its shared value (the same group is shared by all links of its members).
#[derive(Default)]
struct NameWriter {
    nodes: Vec<NodeFile>,
    index: PersistentMap<Name, NameIndex>,
    groups: Vec<GroupFile>,
    groups_at: BTreeMap<usize, u32>,
}

impl NameWriter {
    /// The table of names and the split groups written, for the file.
    fn finish(self) -> (Vec<NodeFile>, Vec<GroupFile>) {
        (self.nodes, self.groups)
    }

    /// The index of a name, writing its node after those of its embedded names if it has none yet.
    fn name(&mut self, name: &Name) -> NameIndex {
        if let Some(&i) = self.index.get(name) {
            return i;
        }
        let node = match name.body() {
            NameBody::Numbered { owner, kind, number } => NodeFile::Numbered {
                owner: owner.as_ref().map(|o| self.name(o)),
                kind: kind.value(),
                number: *number,
            },
            NameBody::Created { creator, role, sources } => NodeFile::Created {
                creator: self.name(creator),
                role: role.value(),
                sources: self.names(sources),
            },
            NameBody::Edge { faces } => NodeFile::Edge {
                faces: self.names(faces),
            },
            NameBody::Vertex { around } => NodeFile::Vertex {
                around: self.names(around),
            },
            NameBody::Merged { parts } => NodeFile::Merged {
                parts: self.names(parts),
            },
            NameBody::Linked { base, link } => NodeFile::Linked {
                base: self.name(base),
                link: LinkFile {
                    kind: match link.kind() {
                        LinkKind::Piece => LinkKindFile::Piece,
                        LinkKind::Twin => LinkKindFile::Twin,
                    },
                    feature: self.name(link.feature()),
                    key: self.key(link.key()),
                    group: link.group().map(|g| self.group(g)),
                },
            },
        };
        let i = u32::try_from(self.nodes.len()).expect("a file has fewer than u32::MAX names");
        self.nodes.push(node);
        self.index.set(name.clone(), i);
        i
    }

    /// The indices of names.
    fn names(&mut self, names: &[Name]) -> Vec<NameIndex> {
        names.iter().map(|n| self.name(n)).collect()
    }

    /// A key.
    fn key(&mut self, key: &Key) -> KeyFile {
        KeyFile {
            evidence: match &key.evidence {
                Evidence::Stored(numbers) => EvidenceFile::Stored {
                    numbers: numbers.clone(),
                },
                Evidence::Bounded(bounds) => EvidenceFile::Bounded {
                    bounds: bounds
                        .iter()
                        .map(|b| BoundFile {
                            entity: self.name(&b.entity),
                            side: match b.side {
                                RegionSide::Left => SideFile::Left,
                                RegionSide::Right => SideFile::Right,
                            },
                        })
                        .collect(),
                },
                Evidence::Around(names) => EvidenceFile::Around {
                    names: self.names(names),
                },
            },
            rank: key.rank,
            ambiguous: key.ambiguous,
        }
    }

    /// The index of a group, writing it after the names of its keys if it has none yet.
    fn group(&mut self, group: &Arc<SplitGroup>) -> u32 {
        let address = Arc::as_ptr(group) as usize;
        if let Some(&i) = self.groups_at.get(&address) {
            return i;
        }
        let file = GroupFile {
            keys: group.keys().iter().map(|k| self.key(k)).collect(),
            boxes: group
                .boxes()
                .iter()
                .map(|b| (!b.is_empty()).then(|| [b.min.into(), b.max.into()]))
                .collect(),
        };
        let i = u32::try_from(self.groups.len()).expect("a file has fewer than u32::MAX groups");
        self.groups.push(file);
        self.groups_at.insert(address, i);
        i
    }
}

/// The file form of a feature.
fn feature_file(feature: &Feature, table: &mut NameWriter) -> FeatureFile {
    let reference = reference_file;
    match feature {
        Feature::Sketch(f) => match f.placement() {
            SketchPlacement::Plane { choice, flip } => FeatureFile::Sketch {
                name: table.name(f.header().name()),
                suppressed: f.header().is_suppressed(),
                drivers: drivers_file(feature),
                hidden: feature.is_hidden(),
                placement: choice_file(choice, table),
                flip: *flip,
                sketch: sketch_file(f.sketch(), table),
            },
            SketchPlacement::Space => FeatureFile::SpatialSketch {
                name: table.name(f.header().name()),
                suppressed: f.header().is_suppressed(),
                drivers: drivers_file(feature),
                hidden: feature.is_hidden(),
                sketch: sketch_file(f.sketch(), table),
            },
            SketchPlacement::Faces { faces, origin } => FeatureFile::SurfaceSketch {
                name: table.name(f.header().name()),
                suppressed: f.header().is_suppressed(),
                drivers: drivers_file(feature),
                hidden: feature.is_hidden(),
                faces: faces.iter().map(|r| reference(r, table)).collect(),
                origin: surface_place_file(origin),
                sketch: sketch_file(f.sketch(), table),
            },
        },
        Feature::TransformSketch(f) => FeatureFile::TransformSketch {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            hidden: feature.is_hidden(),
            source: reference(f.source(), table),
            result: match f.result() {
                SketchResult::Move => SketchResultFile::Move,
                SketchResult::Copy(sketch) => SketchResultFile::Copy {
                    sketch: sketch_file(sketch, table),
                },
                SketchResult::Link => SketchResultFile::Link,
            },
            placement: match f.placement() {
                TransformPlacement::Source => TransformPlacementFile::Source,
                TransformPlacement::Plane { choice, flip } => TransformPlacementFile::Plane {
                    placement: choice_file(choice, table),
                    flip: *flip,
                },
                TransformPlacement::Faces { faces, origin } => TransformPlacementFile::Faces {
                    faces: faces.iter().map(|r| reference(r, table)).collect(),
                    origin: surface_place_file(origin),
                },
                TransformPlacement::Space => TransformPlacementFile::Space,
            },
            origin: f.origin().map(|p| point_file(p, table)),
            axes: match f.axes() {
                MotionAxes::Sketch => MotionAxesFile::Sketch,
                MotionAxes::World => MotionAxesFile::World,
            },
            motion: {
                let motion = f.motion();
                SketchMotionFile {
                    shift: motion.shift.into(),
                    axis: CoordinateFile::of(motion.axis),
                    angle: motion.angle,
                }
            },
        },
        Feature::Extrude(f) => {
            let end = |end: &EndCondition, table: &mut NameWriter| match end {
                EndCondition::Blind(length) => EndFile::Blind { length: *length },
                EndCondition::UpTo { object, offset } => {
                    let offset = *offset;
                    match object {
                        EndObject::Vertex(vertex) => EndFile::UpToVertex {
                            vertex: reference(vertex, table),
                            offset,
                        },
                        EndObject::Face(face) => EndFile::UpToFace {
                            face: choice_file(face, table),
                            offset,
                        },
                        EndObject::Next => EndFile::UpToNext { offset },
                        EndObject::Body(body) => EndFile::UpToBody {
                            body: reference(body, table),
                            offset,
                        },
                    }
                }
                EndCondition::ThroughAll => EndFile::ThroughAll,
            };
            FeatureFile::Extrude {
                name: table.name(f.header().name()),
                suppressed: f.header().is_suppressed(),
                drivers: drivers_file(feature),
                regions: f.profile().iter().map(|r| reference(r, table)).collect(),
                extent: match f.extent() {
                    ExtrudeExtent::OneSide(e) => ExtentFile::OneSide { end: end(e, table) },
                    ExtrudeExtent::TwoSides { first, second } => ExtentFile::TwoSides {
                        first: end(first, table),
                        second: end(second, table),
                    },
                    ExtrudeExtent::Symmetric(length) => ExtentFile::Symmetric { length: *length },
                },
                flip: f.flip(),
                operation: result_file(f.result(), table),
                start: match f.start() {
                    ExtrudeStart::Sketch => StartFile::Sketch,
                    ExtrudeStart::Offset(distance) => StartFile::Offset { distance },
                },
                draft: f.draft().map(DraftFile::of),
                second_draft: f.second_draft().map(DraftFile::of),
                direction: f.direction().map(|d| axis_file(d, table)),
                thin: ThinFile::of(f.result()),
            }
        }
        Feature::Revolve(f) => FeatureFile::Revolve {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            regions: f.profile().iter().map(|r| reference(r, table)).collect(),
            axis: reference(f.axis(), table),
            extent: match *f.extent() {
                RevolveExtent::OneSide(angle) => RevolveExtentFile::OneSide { angle },
                RevolveExtent::TwoSides { first, second } => RevolveExtentFile::TwoSides { first, second },
                RevolveExtent::Symmetric(angle) => RevolveExtentFile::Symmetric { angle },
            },
            flip: f.flip(),
            operation: result_file(f.result(), table),
            thin: ThinFile::of(f.result()),
        },
        Feature::Sweep(f) => FeatureFile::Sweep {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            regions: f.profile().iter().map(|r| reference(r, table)).collect(),
            path: f.path().iter().map(|r| reference(r, table)).collect(),
            twist: f.twist(),
            operation: result_file(f.result(), table),
            direction: f.direction().map(|d| axis_file(d, table)),
            thin: ThinFile::of(f.result()),
        },
        Feature::Loft(f) => FeatureFile::Loft {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            regions: f.profile().iter().map(|r| reference(r, table)).collect(),
            start: f.start().map(|r| reference(r, table)),
            connections: f
                .connections()
                .iter()
                .map(|c| ConnectionFile {
                    points: c
                        .points
                        .iter()
                        .map(|p| ProfilePointFile {
                            entity: reference(&p.entity, table),
                            at: p.at,
                        })
                        .collect(),
                })
                .collect(),
            guides: f.guides().iter().map(|r| reference(r, table)).collect(),
            influence: InfluenceFile::of(f.influence()),
            radial: f.radial_alignment(),
            first_point: f.points().first.as_ref().map(|p| point_file(p, table)),
            last_point: f.points().last.as_ref().map(|p| point_file(p, table)),
            operation: result_file(f.result(), table),
            thin: ThinFile::of(f.result()),
        },
        Feature::Boolean(f) => {
            let mut list = |refs: &[Reference]| refs.iter().map(|r| reference(r, table)).collect::<Vec<_>>();
            let spec = match f.spec() {
                BooleanSpec::Unite(bodies) => BooleanFile::Unite { bodies: list(bodies) },
                BooleanSpec::Subtract {
                    targets,
                    tools,
                    keep_tools,
                } => BooleanFile::Subtract {
                    targets: list(targets),
                    tools: list(tools),
                    keep_tools: *keep_tools,
                },
                BooleanSpec::Intersect(bodies) => BooleanFile::Intersect { bodies: list(bodies) },
            };
            FeatureFile::Boolean {
                name: table.name(f.header().name()),
                suppressed: f.header().is_suppressed(),
                drivers: drivers_file(feature),
                spec,
            }
        }
        Feature::Fillet(f) => FeatureFile::Fillet {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            sets: f
                .sets()
                .iter()
                .map(|s| FilletSetFile {
                    targets: s.targets.iter().map(|r| reference(r, table)).collect(),
                    size: s.size,
                    controls: s
                        .controls
                        .iter()
                        .map(|c| FilletControlFile {
                            place: match &c.place {
                                ControlPlace::Vertex(v) => ControlPlaceFile::Vertex {
                                    vertex: reference(v, table),
                                },
                                ControlPlace::Along { edge, from, fraction } => ControlPlaceFile::Along {
                                    edge: reference(edge, table),
                                    from: from.as_ref().map(|r| reference(r, table)),
                                    fraction: *fraction,
                                },
                            },
                            size: c.size,
                            rho: c.rho,
                        })
                        .collect(),
                })
                .collect(),
            propagate: f.propagate(),
            propagates_over: PropagatesOverFile::of(f.propagation()),
            keeps_edges: false,
            overflow: match f.overflow() {
                Overflow::ByConvexity => OverflowFile::ByConvexity,
                Overflow::KeepEdge => OverflowFile::KeepEdge,
                Overflow::KeepEdgeOrFallback => OverflowFile::KeepEdgeOrFallback,
                Overflow::KeepSurface => OverflowFile::KeepSurface,
            },
            size_kind: match f.size_kind() {
                SizeKind::Radius => SizeKindFile::Radius,
                SizeKind::ChordWidth => SizeKindFile::ChordWidth,
            },
            cross_section: match f.cross_section() {
                FilletCrossSection::Circular => FilletCrossSectionFile::Circular,
                FilletCrossSection::Conic { rho } => FilletCrossSectionFile::Conic { rho },
                FilletCrossSection::Curvature { shape, g3 } => FilletCrossSectionFile::Curvature { shape, g3 },
            },
            transition: match f.transition() {
                Transition::Straight => TransitionFile::Straight,
                Transition::Smooth => TransitionFile::Smooth,
            },
        },
        Feature::Chamfer(f) => FeatureFile::Chamfer {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            sets: f
                .sets()
                .iter()
                .map(|s| ChamferSetFile {
                    targets: s.targets.iter().map(|r| reference(r, table)).collect(),
                    measure: match s.measure {
                        ChamferMeasure::Equal { width } => ChamferMeasureFile::Equal { width },
                        ChamferMeasure::TwoOffsets { first, second, flip } => {
                            ChamferMeasureFile::TwoOffsets { first, second, flip }
                        }
                        ChamferMeasure::OffsetAngle { width, angle, flip } => {
                            ChamferMeasureFile::OffsetAngle { width, angle, flip }
                        }
                    },
                })
                .collect(),
            propagate: f.propagate(),
            propagates_over: PropagatesOverFile::of(f.propagation()),
            corner: ChamferCornerFile::of(f.corner()),
        },
        Feature::Plane(f) => FeatureFile::Plane {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            hidden: feature.is_hidden(),
            definition: definition_file(f.definition(), table),
            flip: f.flip(),
        },
        Feature::Point(f) => FeatureFile::Point {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            hidden: feature.is_hidden(),
            definition: match f.definition() {
                PointDefinition::OnCurve { curve, share } => PointDefinitionFile::OnCurve {
                    curve: reference_file(curve, table),
                    share: *share,
                },
            },
        },
        Feature::Helix(f) => FeatureFile::Helix {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            hidden: feature.is_hidden(),
            circle: reference_file(f.circle(), table),
            size: match f.size() {
                HelixSize::PitchRevolutions { pitch, revolutions } => {
                    HelixSizeFile::PitchRevolutions { pitch, revolutions }
                }
                HelixSize::HeightRevolutions { height, revolutions } => {
                    HelixSizeFile::HeightRevolutions { height, revolutions }
                }
                HelixSize::HeightPitch { height, pitch } => HelixSizeFile::HeightPitch { height, pitch },
            },
            taper: f.taper(),
            left_handed: f.is_left_handed(),
            start_angle: f.start_angle(),
            reverse: f.is_reversed(),
        },
        Feature::ProjectCurve(f) => FeatureFile::ProjectCurve {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            hidden: feature.is_hidden(),
            source: f.source().iter().map(|r| reference_file(r, table)).collect(),
            along: f.along().map(|choice| choice_file(choice, table)),
            faces: match f.faces() {
                FaceScope::Every => None,
                FaceScope::Chosen(faces) => Some(faces.iter().map(|r| reference_file(r, table)).collect()),
            },
            rebuild: f
                .rebuild_degree_and_tolerance()
                .map(|(degree, tolerance)| ProjectionRebuildFile { degree, tolerance }),
            sense: match f.sense() {
                ProjectionSense::Both => ProjectionSenseFile::Both,
                ProjectionSense::Along => ProjectionSenseFile::Along,
                ProjectionSense::Against => ProjectionSenseFile::Against,
            },
        },
        Feature::EditCurve(f) => FeatureFile::EditCurve {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            hidden: feature.is_hidden(),
            inputs: f.inputs().iter().map(|r| reference_file(r, table)).collect(),
            rebuild: RebuildFile::of(f.rebuild()),
            moves: f.moves().iter().map(|m| ControlMoveFile::of(m, table)).collect(),
            flatten_onto: f.flatten_onto().map(|choice| choice_file(choice, table)),
        },
        Feature::Mirror(f) => FeatureFile::Mirror {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            plane: choice_file(f.plane(), table),
            bodies: seed_bodies_file(f.seed(), table),
            features: f.seed().features().iter().map(|n| table.name(n)).collect(),
            geometry: matches!(f.seed(), Seed::Geometry(_)),
            planes: seed_planes_file(f.seed(), table),
            merge: false,
            operation: seed_operation_file(f.seed(), table),
            propagate: f.propagate(),
        },
        Feature::Pattern(f) => FeatureFile::Pattern {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            layout: layout_file(f.layout(), table),
            bodies: seed_bodies_file(f.seed(), table),
            features: f.seed().features().iter().map(|n| table.name(n)).collect(),
            geometry: matches!(f.seed(), Seed::Geometry(_)),
            planes: seed_planes_file(f.seed(), table),
            operation: seed_operation_file(f.seed(), table),
            skip: f.skip().iter().map(|&(i, j)| [i, j]).collect(),
            propagate: f.propagate(),
            vary: VaryFile {
                variations: f
                    .vary()
                    .variations
                    .iter()
                    .map(|v| VariationFile {
                        feature: table.name(&v.feature),
                        number: number_file(&v.number, table),
                        increments: [v.increments.0, v.increments.1],
                    })
                    .collect(),
                modified: f
                    .vary()
                    .modified
                    .iter()
                    .map(|m| ModifiedFile {
                        index: [m.index.0, m.index.1],
                        place: [m.place.0, m.place.1],
                        values: m
                            .values
                            .iter()
                            .map(|(feature, parameter, value)| {
                                (table.name(feature), number_file(parameter, table), *value)
                            })
                            .collect(),
                    })
                    .collect(),
            },
        },
        Feature::DeleteFace(f) => FeatureFile::DeleteFace {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            faces: f.faces().iter().map(|r| reference(r, table)).collect(),
            option: match f.option() {
                DeleteFaceOption::Delete => DeleteFaceOptionFile::Delete,
                DeleteFaceOption::Patch => DeleteFaceOptionFile::Patch,
            },
        },
        Feature::DeleteBody(f) => FeatureFile::DeleteBody {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            bodies: f.bodies().iter().map(|r| reference(r, table)).collect(),
        },
        Feature::Transform(f) => FeatureFile::Transform {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            bodies: f.bodies().iter().map(|r| reference(r, table)).collect(),
            motion: match f.motion() {
                Motion::Translate(vector) => MotionFile::Translate {
                    vector: (*vector).into(),
                },
                Motion::Along {
                    direction,
                    distance,
                    flip,
                } => MotionFile::Along {
                    direction: axis_file(direction, table),
                    distance: *distance,
                    flip: *flip,
                },
                Motion::Between { from, to } => MotionFile::Between {
                    from: point_file(from, table),
                    to: point_file(to, table),
                },
                Motion::Rotate { axis, angle, flip } => MotionFile::Rotate {
                    axis: axis_file(axis, table),
                    angle: *angle,
                    flip: *flip,
                },
                Motion::Scale { centre, factor } => MotionFile::Scale {
                    centre: point_file(centre, table),
                    factor: *factor,
                },
            },
            copy: f.copy(),
        },
        Feature::TrimSurface(f) => FeatureFile::TrimSurface {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            targets: f.targets().iter().map(|r| reference(r, table)).collect(),
            tool: trim_tool_file(f.tool(), table),
            keep: trim_keep_file(f.keep()),
        },
        Feature::CutWithSurface(f) => FeatureFile::CutWithSurface {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            targets: f.targets().iter().map(|r| reference(r, table)).collect(),
            tool: trim_tool_file(f.tool(), table),
            keep: trim_keep_file(f.keep()),
        },
        Feature::ExtendSurface(f) => FeatureFile::ExtendSurface {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            edges: f.edges().iter().map(|r| reference(r, table)).collect(),
            shape: match f.shape() {
                ExtendShape::SameSurface => ExtendShapeFile::SameSurface,
                ExtendShape::Linear => ExtendShapeFile::Linear,
                ExtendShape::Soft => ExtendShapeFile::Soft,
            },
            distance: match f.end() {
                ExtendEnd::Distance(distance) => Some(*distance),
                ExtendEnd::UpToSurface(_) => None,
            },
            up_to: match f.end() {
                ExtendEnd::Distance(_) => None,
                ExtendEnd::UpToSurface(plane) => Some(choice_file(plane, table)),
            },
        },
        Feature::OffsetSurface(f) => FeatureFile::OffsetSurface {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            faces: f.faces().iter().map(|r| reference(r, table)).collect(),
            distance: f.distance(),
            flip: f.flip(),
        },
        Feature::PlanarSurface(f) => FeatureFile::PlanarSurface {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            boundary: f.boundary().iter().map(|r| reference(r, table)).collect(),
        },
        Feature::MeowNurbs(f) => FeatureFile::MeowNurbs {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            boundary: f
                .boundary()
                .iter()
                .map(|b| MeowPieceFile {
                    piece: reference(&b.piece, table),
                    continuity: ContinuityFile::of(b.continuity),
                })
                .collect(),
            guides: f.guides().iter().map(|r| reference(r, table)).collect(),
            strength: f.strength(),
            fairing: FairingFile::of(f.fairing()),
        },
        Feature::Freeform(f) => FeatureFile::Freeform {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            faces: f.faces().iter().map(|r| reference(r, table)).collect(),
            degree: f.space().degree,
            spans: f.space().spans,
            direction: f.direction().map(|r| reference(r, table)),
            edges: f
                .edges()
                .iter()
                .map(|c| FreeformEdgeFile {
                    edge: reference(&c.edge, table),
                    condition: c.condition.map(ContinuityFile::of),
                })
                .collect(),
            edits: f.edits().iter().map(|e| FreeformEntryFile::of(e, table)).collect(),
        },
        Feature::Knit(f) => FeatureFile::Knit {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            bodies: f.sheets().iter().map(|r| reference(r, table)).collect(),
            result: match f.result() {
                KnitResult::Sheet => KnitResultFile::Sheet,
                KnitResult::Solid => KnitResultFile::Solid,
            },
            tolerance: f.tolerance(),
        },
        Feature::Thicken(f) => FeatureFile::Thicken {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            bodies: f.sheets().iter().map(|r| reference(r, table)).collect(),
            thickness: f.thickness(),
            side: match f.side() {
                ThickenSide::Front => ThickenSideFile::Front,
                ThickenSide::Behind => ThickenSideFile::Behind,
                ThickenSide::Both => ThickenSideFile::Both,
            },
        },
        Feature::Hollow(f) => FeatureFile::Hollow {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            faces: f.faces().iter().map(|r| reference(r, table)).collect(),
            bodies: f.bodies().iter().map(|r| reference(r, table)).collect(),
            thickness: f.thickness(),
            side: match f.side() {
                HollowSide::Inside => HollowSideFile::Inside,
                HollowSide::Outside => HollowSideFile::Outside,
            },
        },
        Feature::MoveFace(f) => FeatureFile::MoveFace {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            faces: f.faces().iter().map(|r| reference(r, table)).collect(),
            distance: f.distance(),
            flip: f.flip(),
            motion: (*f.motion() != FaceMotion::NEUTRAL).then(|| FaceMotionFile::of(f.motion())),
        },
        Feature::Lip(f) => FeatureFile::Lip {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            kind: match f.kind() {
                LipKind::Lip => LipKindFile::Lip,
                LipKind::Groove => LipKindFile::Groove,
            },
            rim: f.rim().iter().map(|r| reference(r, table)).collect(),
            edges: f.edges().iter().map(|r| reference(r, table)).collect(),
            width: f.width(),
            height: f.height(),
            propagate: f.propagate(),
        },
        Feature::PipeCut(f) => FeatureFile::PipeCut {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            edges: f.edges().iter().map(|r| reference(r, table)).collect(),
            faces: f.faces().iter().map(|r| reference(r, table)).collect(),
            radius: f.radius(),
        },
        Feature::Draft(f) => FeatureFile::Draft {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            neutral: choice_file(f.neutral(), table),
            faces: f.faces().iter().map(|r| reference(r, table)).collect(),
            angle: f.angle(),
            flip: f.flip(),
            propagate: f.propagate(),
        },
        Feature::SplitLine(f) => FeatureFile::SplitLine {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            sketch: reference(f.sketch(), table),
        },
        Feature::Subd(f) => FeatureFile::Subd {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            faces: match f.faces() {
                SubdFaces::Merged => SubdFacesFile::Merged,
                SubdFaces::PerCageFace => SubdFacesFile::PerCageFace,
            },
            cage: cage_file(&f.cage().content()),
            matches: f
                .matches()
                .iter()
                .map(|m| SubdMatchFile {
                    chain: m.chain.clone(),
                    target: m.target.iter().map(|r| reference(r, table)).collect(),
                    continuity: match m.continuity {
                        MatchContinuity::G0 => SubdMatchContinuityFile::G0,
                        MatchContinuity::G1 => SubdMatchContinuityFile::G1,
                    },
                })
                .collect(),
        },
        Feature::Import(f) => FeatureFile::Import {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            file: f.file().to_string(),
            text: f.text().to_string(),
        },
        Feature::Hole(f) => FeatureFile::Hole {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            locations: f.locations().iter().map(|r| reference(r, table)).collect(),
            diameter: f.shape().diameter,
            head: match f.shape().head {
                HoleHead::Plain => HoleHeadFile::Plain,
                HoleHead::Counterbore { diameter, depth } => HoleHeadFile::Counterbore { diameter, depth },
                HoleHead::Countersink { diameter, angle } => HoleHeadFile::Countersink { diameter, angle },
            },
            tip_angle: f.shape().tip_angle,
            start: match f.start() {
                HoleStart::Part => HoleStartFile::Part,
                HoleStart::Sketch => HoleStartFile::Sketch,
            },
            end: match f.end() {
                HoleEnd::Blind(depth) => HoleEndFile::Blind { depth },
                HoleEnd::ThroughAll => HoleEndFile::ThroughAll,
            },
            flip: f.flip(),
            scope: f.scope().iter().map(|r| reference(r, table)).collect(),
            thread: f.thread().map(thread_file),
        },
        Feature::Rib(f) => FeatureFile::Rib {
            name: table.name(f.header().name()),
            suppressed: f.header().is_suppressed(),
            drivers: drivers_file(feature),
            profile: f.profile().iter().map(|r| reference(r, table)).collect(),
            wall: ThinFile::of_wall(f.wall()),
            flip: f.flip(),
            scope: f.scope().iter().map(|r| reference(r, table)).collect(),
        },
    }
}

/// The file form of how a construction plane is made.
fn definition_file(definition: &PlaneDefinition, table: &mut NameWriter) -> PlaneDefinitionFile {
    match definition {
        PlaneDefinition::Offset {
            base,
            distance,
            reverse,
        } => PlaneDefinitionFile::Offset {
            base: choice_file(base, table),
            distance: *distance,
            reverse: *reverse,
        },
        PlaneDefinition::ThroughPoint { base, point } => PlaneDefinitionFile::ThroughPoint {
            base: choice_file(base, table),
            point: point_file(point, table),
        },
        PlaneDefinition::ThreePoints { points } => PlaneDefinitionFile::ThreePoints {
            points: [
                point_file(&points[0], table),
                point_file(&points[1], table),
                point_file(&points[2], table),
            ],
        },
        PlaneDefinition::NormalToLine { line, point } => PlaneDefinitionFile::NormalToLine {
            line: reference_file(line, table),
            point: point_file(point, table),
        },
        PlaneDefinition::NormalToCurve { curve, point } => PlaneDefinitionFile::NormalToCurve {
            curve: reference_file(curve, table),
            point: point_file(point, table),
        },
        PlaneDefinition::Middle { of } => PlaneDefinitionFile::Middle {
            of: match of {
                PlaneMiddle::Planes {
                    first,
                    second,
                    other_bisector,
                } => PlaneMiddleFile::Planes {
                    first: choice_file(first, table),
                    second: choice_file(second, table),
                    other_bisector: *other_bisector,
                },
                PlaneMiddle::Line { line } => PlaneMiddleFile::Line {
                    line: reference_file(line, table),
                },
                PlaneMiddle::Points { first, second } => PlaneMiddleFile::Points {
                    first: point_file(first, table),
                    second: point_file(second, table),
                },
            },
        },
        PlaneDefinition::AtAngle {
            line,
            from,
            angle,
            reverse,
        } => PlaneDefinitionFile::AtAngle {
            line: match line {
                AxisChoice::On(on) => PlaneLineFile::Reference(reference_file(on, table)),
                AxisChoice::Base(_) | AxisChoice::Dimension(_) => PlaneLineFile::Choice(axis_file(line, table)),
            },
            from: from.as_ref().map(|from| match from {
                AngleFrom::Plane(plane) => AngleFromFile::Plane {
                    plane: choice_file(plane, table),
                },
                AngleFrom::Point(point) => AngleFromFile::Point {
                    point: point_file(point, table),
                },
                AngleFrom::Line(line) => AngleFromFile::Line {
                    line: reference_file(line, table),
                },
            }),
            angle: *angle,
            reverse: *reverse,
        },
        PlaneDefinition::Fixed { point, normal } => PlaneDefinitionFile::Fixed {
            point: (*point).into(),
            normal: (*normal).into(),
        },
    }
}

/// The file form of the choice of a point.
fn point_file(choice: &PointChoice, table: &mut NameWriter) -> PointChoiceFile {
    match choice {
        PointChoice::Origin => PointChoiceFile::Origin,
        PointChoice::On(on) => PointChoiceFile::On {
            reference: reference_file(on, table),
        },
    }
}

/// The file form of the layout of a pattern.
fn layout_file(layout: &PatternLayout, table: &mut NameWriter) -> PatternLayoutFile {
    let mut linear = |d: &LinearDirection| LinearDirectionFile {
        direction: axis_file(&d.direction, table),
        flip: d.flip,
        spacing: d.spacing,
        count: d.count,
        up_to: d.up_to.as_ref().map(|u| UpToFile {
            reference: reference_file(&u.reference, table),
            offset: u.offset,
            reverse_offset: u.reverse_offset,
            count_given: u.given == UpToGiven::Count,
            from: u.from.as_ref().map(|r| reference_file(r, table)),
        }),
        increment: d.increment,
        vary_sketch: d.vary_sketch,
    };
    let circular = |d: &CircularDirection| CircularDirectionFile {
        spacing: match d.spacing {
            AngularSpacing::Instance(angle) => AngularSpacingFile::Instance { angle },
            AngularSpacing::Equal(total) => AngularSpacingFile::Equal { total },
        },
        count: d.count,
        increment: d.increment,
    };
    match layout {
        PatternLayout::Linear {
            first,
            second,
            seed_only,
        } => PatternLayoutFile::Linear {
            first: linear(first),
            second: second.as_ref().map(linear),
            seed_only: *seed_only,
        },
        PatternLayout::Circular {
            axis,
            flip,
            first,
            second,
        } => PatternLayoutFile::Circular {
            axis: axis_file(axis, table),
            flip: *flip,
            first: circular(first),
            second: second.map(|second| match second {
                CircularSecond::Symmetric => CircularSecondFile::Symmetric,
                CircularSecond::Own(direction) => CircularSecondFile::Own {
                    direction: circular(&direction),
                },
            }),
        },
    }
}

/// The file form of the choice of a direction or an axis.
fn axis_file(choice: &AxisChoice, table: &mut NameWriter) -> AxisChoiceFile {
    match choice {
        AxisChoice::Base(axis) => AxisChoiceFile::Base {
            axis: AxisFile::of(*axis),
        },
        AxisChoice::On(on) => AxisChoiceFile::On {
            reference: reference_file(on, table),
        },
        AxisChoice::Dimension(dimension) => AxisChoiceFile::Dimension {
            dimension: table.name(dimension),
        },
    }
}

/// The file form of the content of a cage: its elements by number in ascending order.
fn cage_file(content: &CageContent) -> CageFile {
    CageFile {
        vertices: content
            .vertices
            .iter()
            .map(|v| CageVertexFile {
                number: v.number,
                position: v.position.into(),
                corner: v.corner,
                frozen: v.frozen,
            })
            .collect(),
        edges: content
            .edges
            .iter()
            .map(|e| CageEdgeFile {
                number: e.number,
                vertices: e.vertices,
                sharpness: match e.sharpness {
                    Sharpness::Smooth => SharpnessFile::Smooth,
                    Sharpness::Semi(s) => SharpnessFile::Semi(s),
                    Sharpness::Crease => SharpnessFile::Crease,
                },
            })
            .collect(),
        faces: content
            .faces
            .iter()
            .map(|f| CageFaceFile {
                number: f.number,
                vertices: f.vertices.clone(),
            })
            .collect(),
        next_vertex: content.next[0],
        next_edge: content.next[1],
        next_face: content.next[2],
        symmetries: content
            .symmetries
            .iter()
            .map(|symmetry| CageSymmetryFile {
                component: symmetry.component(),
                kind: match symmetry.kind() {
                    SymmetryKind::Mirror { planes } => SymmetryKindFile::Mirror {
                        planes: planes.iter().map(|plane| AxesFile::of(plane.frame())).collect(),
                    },
                    SymmetryKind::Radial { axis, count } => SymmetryKindFile::Radial {
                        axis: AxesFile::of(axis),
                        count: *count,
                    },
                },
            })
            .collect(),
    }
}

/// The cage of the Subd feature `feature` from its file form, checked: every invariant of a cage holds, and a file that
/// violates one is refused with the element that violates it, named as in the feature (`Subd 1 / Face 12`).
///
/// # Errors
/// [`Refusal::BadRequest`] for a number given twice or not below the next number of its kind, a vertex an edge or a
/// face names that is not in the file, and every violation of the invariants of a cage ([`Cage::check`]).
fn read_cage(feature: &Name, file: &CageFile) -> Result<Cage, Refusal> {
    use pm_subd::{ContentError, Element, ElementKind};
    let element =
        |kind: ElementKind, number: u32| Name::numbered(Some(feature.clone()), kind.token(), number).to_text();
    let content = CageContent {
        vertices: file
            .vertices
            .iter()
            .map(|v| VertexContent {
                number: v.number,
                position: Vec3::from(v.position),
                corner: v.corner,
                frozen: v.frozen,
            })
            .collect(),
        edges: file
            .edges
            .iter()
            .map(|e| EdgeContent {
                number: e.number,
                vertices: e.vertices,
                sharpness: match e.sharpness {
                    SharpnessFile::Smooth => Sharpness::Smooth,
                    SharpnessFile::Semi(s) => Sharpness::Semi(s),
                    SharpnessFile::Crease => Sharpness::Crease,
                },
            })
            .collect(),
        faces: file
            .faces
            .iter()
            .map(|f| FaceContent {
                number: f.number,
                vertices: f.vertices.clone(),
            })
            .collect(),
        next: [file.next_vertex, file.next_edge, file.next_face],
        symmetries: file
            .symmetries
            .iter()
            .map(|symmetry| {
                let bad = |error: pm_subd::CageError| {
                    Refusal::BadRequest(format!(
                        "the symmetry of the cage of {} is not valid: {error:?}",
                        feature.to_text()
                    ))
                };
                let kind = match &symmetry.kind {
                    SymmetryKindFile::Mirror { planes } => {
                        let planes = planes
                            .iter()
                            .map(|axes| axes.frame().map(Plane::new))
                            .collect::<Result<Vec<_>, _>>()?;
                        SymmetryKind::mirror(&planes).map_err(bad)?
                    }
                    SymmetryKindFile::Radial { axis, count } => {
                        SymmetryKind::radial(axis.frame()?, *count).map_err(bad)?
                    }
                };
                Ok(Symmetry::new(symmetry.component, kind))
            })
            .collect::<Result<Vec<_>, Refusal>>()?,
    };
    let cage = Cage::from_content(&content).map_err(|error| {
        Refusal::BadRequest(match error {
            ContentError::DuplicateNumber { kind, number } => {
                format!("the cage of {} has {} twice", feature.to_text(), element(kind, number))
            }
            ContentError::NumberNotBelowNext { kind, number } => format!(
                "the cage of {} has {}, whose number is not below the next number of its kind",
                feature.to_text(),
                element(kind, number)
            ),
            ContentError::VertexMissing { kind, number, vertex } => format!(
                "the cage of {}: {} names {}, which the cage does not have",
                feature.to_text(),
                element(kind, number),
                element(ElementKind::Vertex, vertex)
            ),
        })
    })?;
    cage.check().map_err(|error| {
        let at = error.element().map(|e: Element| cage.name_of(feature, e).to_text());
        Refusal::BadRequest(format!(
            "the cage of {} violates {:?} at {}",
            feature.to_text(),
            error.invariant(),
            at.unwrap_or_else(|| "no element".to_string())
        ))
    })?;
    Ok(cage)
}

/// The file form of the tool of a trim surface or a cut with surface feature.
fn trim_tool_file(tool: &TrimTool, table: &mut NameWriter) -> TrimToolFile {
    match tool {
        TrimTool::Bodies(bodies) => TrimToolFile::Bodies {
            bodies: bodies.iter().map(|r| reference_file(r, table)).collect(),
        },
        TrimTool::Plane(plane) => TrimToolFile::Plane {
            plane: choice_file(plane, table),
        },
    }
}

/// The file form of the side a trim surface or a cut with surface feature keeps.
fn trim_keep_file(keep: TrimKeep) -> TrimKeepFile {
    match keep {
        TrimKeep::Front => TrimKeepFile::Front,
        TrimKeep::Behind => TrimKeepFile::Behind,
    }
}

/// The side a trim surface or a cut with surface feature keeps, as the file gives it.
fn trim_keep(keep: TrimKeepFile) -> TrimKeep {
    match keep {
        TrimKeepFile::Front => TrimKeep::Front,
        TrimKeepFile::Behind => TrimKeep::Behind,
    }
}

/// The file form of the choice of a plane.
fn choice_file(choice: &PlaneChoice, table: &mut NameWriter) -> PlaneChoiceFile {
    match choice {
        PlaneChoice::Base(plane) => PlaneChoiceFile::Base {
            plane: PlaneFile::of(*plane),
        },
        PlaneChoice::On(on) => PlaneChoiceFile::On {
            reference: reference_file(on, table),
        },
    }
}

/// The file form of the bodies of a seed, none for features and planes.
fn seed_bodies_file(seed: &Seed, table: &mut NameWriter) -> Vec<ReferenceFile> {
    match seed {
        Seed::Bodies { bodies, .. } => bodies.iter().map(|r| reference_file(r, table)).collect(),
        Seed::Features(_) | Seed::Geometry(_) | Seed::Planes(_) => Vec::new(),
    }
}

/// The file form of the planes of a seed, none for bodies and features.
fn seed_planes_file(seed: &Seed, table: &mut NameWriter) -> Vec<ReferenceFile> {
    match seed {
        Seed::Planes(planes) => planes.iter().map(|r| reference_file(r, table)).collect(),
        Seed::Bodies { .. } | Seed::Features(_) | Seed::Geometry(_) => Vec::new(),
    }
}

/// The file form of the operation of the copies of a seed of bodies; a new body for features and planes.
fn seed_operation_file(seed: &Seed, table: &mut NameWriter) -> OperationFile {
    match seed {
        Seed::Bodies { operation, .. } => operation_file(operation, table),
        Seed::Features(_) | Seed::Geometry(_) | Seed::Planes(_) => OperationFile::NewBody,
    }
}

/// The file form of what a feature builds from its profile: the operation of a solid or a wall, whose wall is written
/// apart ([`ThinFile::of`]), or a surface.
fn result_file(result: &ProfileResult, table: &mut NameWriter) -> OperationFile {
    match result {
        ProfileResult::Solid(operation) | ProfileResult::Thin { operation, .. } => operation_file(operation, table),
        ProfileResult::Surface => OperationFile::Surface,
    }
}

/// The file form of the result kind of a feature with tools.
fn operation_file(operation: &ToolOperation, table: &mut NameWriter) -> OperationFile {
    let mut scope = |refs: &[Reference]| refs.iter().map(|r| reference_file(r, table)).collect();
    match operation {
        ToolOperation::NewBody => OperationFile::NewBody,
        ToolOperation::Add(refs) => OperationFile::Add(scope(refs)),
        ToolOperation::Remove(refs) => OperationFile::Remove(scope(refs)),
        ToolOperation::Intersect(refs) => OperationFile::Intersect(scope(refs)),
    }
}

/// The file form of a reference.
fn reference_file(r: &Reference, table: &mut NameWriter) -> ReferenceFile {
    ReferenceFile {
        kind: kind_file(r.kind()),
        name: table.name(r.name()),
    }
}

/// The file form of a kind of reference.
fn kind_file(kind: EntityKind) -> KindFile {
    match kind {
        EntityKind::Body => KindFile::Body,
        EntityKind::Face => KindFile::Face,
        EntityKind::Edge => KindFile::Edge,
        EntityKind::Vertex => KindFile::Vertex,
        EntityKind::Sketch => KindFile::Sketch,
        EntityKind::SketchEntity => KindFile::SketchEntity,
        EntityKind::SketchPoint => KindFile::SketchPoint,
        EntityKind::Region => KindFile::Region,
        EntityKind::Plane => KindFile::Plane,
        EntityKind::Point => KindFile::Point,
        EntityKind::Curve => KindFile::Curve,
        EntityKind::SketchPiece => KindFile::SketchPiece,
        EntityKind::EdgePiece => KindFile::EdgePiece,
        EntityKind::CurvePoint => KindFile::CurvePoint,
    }
}

/// The file form of the content of a sketch.
fn sketch_file(sketch: &Sketch, table: &mut NameWriter) -> SketchFile {
    let content = sketch.content();
    SketchFile {
        space: match content.space {
            SketchSpace::Planar => SpaceFile::Planar,
            SketchSpace::Spatial => SpaceFile::Spatial,
        },
        counters: counter_files(&content.counters),
        next_piece: content.next_piece,
        turn_motion: content.faces.and_then(|f| f.turn_motion).map(|r| PlaneMotionFile {
            angle: r.angle(),
            shift: r.shift().into(),
        }),
        derivations: content
            .derivations
            .iter()
            .map(|d| DerivationFile {
                name: table.name(&d.name),
                kind: match d.kind {
                    DerivationKind::Convert => DerivationKindFile::Convert,
                    DerivationKind::Offset { distance } => DerivationKindFile::Offset { distance },
                    DerivationKind::Intersection => DerivationKindFile::Intersection,
                    DerivationKind::Silhouette => DerivationKindFile::Silhouette,
                    DerivationKind::Plane => DerivationKindFile::Plane,
                    DerivationKind::Boundary => DerivationKindFile::Boundary,
                },
                sources: d.sources.iter().map(|r| reference_file(r, table)).collect(),
                construction: d.construction,
                held: d.held,
            })
            .collect(),
        points: content
            .points
            .iter()
            .map(|p| PointFile {
                name: table.name(&p.name),
                position: p.position.xy().into(),
                z: match content.space {
                    SketchSpace::Planar => None,
                    SketchSpace::Spatial => Some(p.position.z),
                },
                derivation: p.derivation.as_ref().map(|d| table.name(d)),
                place: p.place.map(|place| PointPlaceFile {
                    face: place.place.face,
                    uv: place.place.parameters.uv.into(),
                    ranges: ranges_file(&place.place.parameters),
                    turn: place.turn,
                }),
                copy: p.copy.as_ref().map(|c| TurnCopyFile {
                    of: table.name(&c.of),
                    turn: c.turn,
                }),
            })
            .collect(),
        entities: content
            .entities
            .iter()
            .map(|e| EntityFile {
                name: table.name(&e.name),
                geometry: match &e.geometry {
                    EntityGeometry::Point(p) => GeometryFile::Point {
                        point: table.name(&p.point),
                    },
                    EntityGeometry::Line(l) => GeometryFile::Line {
                        start: table.name(&l.start),
                        end: table.name(&l.end),
                    },
                    EntityGeometry::Circle(c) => GeometryFile::Circle {
                        center: table.name(&c.center),
                        radius: c.radius,
                    },
                    EntityGeometry::Arc(a) => GeometryFile::Arc {
                        center: table.name(&a.center),
                        start: table.name(&a.start),
                        mid: table.name(&a.mid),
                        end: table.name(&a.end),
                    },
                    EntityGeometry::Ellipse(el) => GeometryFile::Ellipse {
                        center: table.name(&el.center),
                        major: table.name(&el.major),
                        minor: table.name(&el.minor),
                    },
                    EntityGeometry::EllipticalArc(el) => GeometryFile::EllipticalArc {
                        center: table.name(&el.center),
                        major: table.name(&el.major),
                        minor: table.name(&el.minor),
                        start: table.name(&el.start),
                        mid: table.name(&el.mid),
                        end: table.name(&el.end),
                    },
                    EntityGeometry::InterpolatingSpline(s) => GeometryFile::InterpolatingSpline {
                        points: s.points.iter().map(|p| table.name(p)).collect(),
                        ends: SplineEndsFile::of(&s.ends, |h| table.name(h)),
                        nodes: s.nodes.clone(),
                    },
                    EntityGeometry::ControlPointSpline(s) => GeometryFile::ControlPointSpline {
                        points: s.points.iter().map(|p| table.name(p)).collect(),
                        degree: s.degree,
                        closed: s.closed,
                        knots: s.knots.clone(),
                    },
                    EntityGeometry::Text(t) => GeometryFile::Text {
                        origin: table.name(&t.origin),
                        top: table.name(&t.top),
                        text: t.content.text().to_string(),
                        font: t.content.font().to_string(),
                    },
                    EntityGeometry::FixedCurve(f) => GeometryFile::FixedCurve {
                        curve: CurveFile::of(&f.curve),
                        t0: f.t0,
                        t1: f.t1,
                        ends: f.ends.as_ref().map(|[a, b]| [table.name(a), table.name(b)]),
                    },
                    EntityGeometry::FixedPlane(p) => GeometryFile::FixedPlane {
                        origin: p.origin.into(),
                        normal: p.normal.into(),
                    },
                },
                construction: e.construction,
                derivation: e.derivation.as_ref().map(|d| table.name(d)),
                copy: e.copy.as_ref().map(|c| TurnCopyFile {
                    of: table.name(&c.of),
                    turn: c.turn,
                }),
            })
            .collect(),
        constraints: content
            .constraints
            .iter()
            .map(|c| ConstraintFile {
                name: table.name(&c.name),
                condition: condition_file(&c.constraint, &mut |n| table.name(n)),
                label: c.label.map(|l| sketch_coordinates(l, content.space)),
                expression: c.expression.as_ref().map(|e| e.text().to_string()),
            })
            .collect(),
    }
}

/// The file form of a condition.
fn condition_file(c: &Constraint<Name, Name>, r: &mut impl FnMut(&Name) -> NameIndex) -> ConditionFile {
    use ConditionFile as F;
    match c {
        Constraint::Geometric(g) => match g {
            G::HorizontalLine { line } => F::HorizontalLine { line: r(line) },
            G::HorizontalPoints { a, b } => F::HorizontalPoints { a: r(a), b: r(b) },
            G::VerticalLine { line } => F::VerticalLine { line: r(line) },
            G::VerticalPoints { a, b } => F::VerticalPoints { a: r(a), b: r(b) },
            G::DepthLine { line } => F::DepthLine { line: r(line) },
            G::DepthPoints { a, b } => F::DepthPoints { a: r(a), b: r(b) },
            G::PointOnPlane { point, plane } => F::PointOnPlane {
                point: r(point),
                plane: r(plane),
            },
            G::LineOnPlane { line, plane } => F::LineOnPlane {
                line: r(line),
                plane: r(plane),
            },
            G::Parallel { line_a, line_b } => F::Parallel {
                line_a: r(line_a),
                line_b: r(line_b),
            },
            G::Perpendicular { line_a, line_b } => F::Perpendicular {
                line_a: r(line_a),
                line_b: r(line_b),
            },
            G::Collinear { line_a, line_b } => F::Collinear {
                line_a: r(line_a),
                line_b: r(line_b),
            },
            G::Tangent { curve_a, curve_b } => F::Tangent {
                curve_a: r(curve_a),
                curve_b: r(curve_b),
            },
            G::CurvatureContinuous { curve_a, curve_b } => F::CurvatureContinuous {
                curve_a: r(curve_a),
                curve_b: r(curve_b),
            },
            G::G3 { curve_a, curve_b } => F::G3 {
                curve_a: r(curve_a),
                curve_b: r(curve_b),
            },
            G::Concentric { a, b } => F::Concentric { a: r(a), b: r(b) },
            G::EqualLength { line_a, line_b } => F::EqualLength {
                line_a: r(line_a),
                line_b: r(line_b),
            },
            G::EqualRadius { a, b } => F::EqualRadius { a: r(a), b: r(b) },
            G::Midpoint { point, curve } => F::Midpoint {
                point: r(point),
                curve: r(curve),
            },
            G::Symmetric { a, b, line } => F::Symmetric {
                a: r(a),
                b: r(b),
                line: r(line),
            },
            G::PointOnCurve { point, curve } => F::PointOnCurve {
                point: r(point),
                curve: r(curve),
            },
            G::Fix { point } => F::Fix { point: r(point) },
        },
        Constraint::Value(v) => match v {
            V::PointPointDistance { a, b, value } => F::PointPointDistance {
                a: r(a),
                b: r(b),
                value: *value,
            },
            V::PointLineDistance { point, line, value } => F::PointLineDistance {
                point: r(point),
                line: r(line),
                value: *value,
            },
            V::LineLineDistance { line_a, line_b, value } => F::LineLineDistance {
                line_a: r(line_a),
                line_b: r(line_b),
                value: *value,
            },
            V::HorizontalDistance { a, b, value } => F::HorizontalDistance {
                a: r(a),
                b: r(b),
                value: *value,
            },
            V::VerticalDistance { a, b, value } => F::VerticalDistance {
                a: r(a),
                b: r(b),
                value: *value,
            },
            V::DepthDistance { a, b, value } => F::DepthDistance {
                a: r(a),
                b: r(b),
                value: *value,
            },
            V::Angle {
                line_a,
                line_b,
                value,
                supplementary,
            } => F::Angle {
                line_a: r(line_a),
                line_b: r(line_b),
                value: *value,
                supplementary: *supplementary,
            },
            V::Radius { circle, value } => F::Radius {
                circle: r(circle),
                value: *value,
            },
            V::Diameter { circle, value } => F::Diameter {
                circle: r(circle),
                value: *value,
            },
            V::ArcAngle { arc, value } => F::ArcAngle {
                arc: r(arc),
                value: *value,
            },
            V::CurveFraction { point, curve, value } => F::CurveFraction {
                point: r(point),
                curve: r(curve),
                value: *value,
            },
            V::DistanceRatio {
                a,
                b,
                c,
                d,
                parts,
                value,
            } => F::DistanceRatio {
                a: r(a),
                b: r(b),
                c: r(c),
                d: r(d),
                parts: *parts,
                value: *value,
            },
        },
    }
}

/// What a part file holds: the features, the rollback marker and the counters, ready for [`Part::restore`].
pub struct OpenedPart {
    /// The features with their parameters, references and sketches.
    pub features: Vec<Feature>,
    /// The number of features before the rollback marker.
    pub rollback: usize,
    /// The counters the numbers of the features were drawn from.
    pub counters: NameCounters,
    /// The looks of the part, its features and its faces.
    pub appearance: Appearance,
    /// The table of variables of the part, which [`Part::restore`] applies.
    pub variables: VariableTable,
}

/// Reads a part file. Every check whose violation would break a precondition of the kernel is made here, so that a
/// broken file is refused instead of aborting.
///
/// A sketch is read as it is stored, without a solve ([`Sketch::from_content`]): whether it solves is found when the
/// part regenerates.
///
/// # Errors
/// [`Refusal::BadRequest`] for content that is no part file of this version: invalid JSON, another format or
/// version, an index that refers to nothing or to a later name, an unknown token, a set of the wrong size, two
/// features or objects of a sketch with the same name, a feature number not below its counter, a marker outside the
/// list, an extrusion without regions, a sketch whose content does not build (see [`Sketch::from_content`]), an
/// expression that does not parse, two drivers of one number, or a table of variables with an error;
/// [`Refusal::Font`] for a text whose font `fonts` lacks or cannot set it.
///
/// # Cost
/// O(size of the file), plus one analysis per sketch, the outline of every text and the evaluation of the table.
pub fn read_part(content: &str, fonts: &dyn FontSource) -> Result<OpenedPart, Refusal> {
    let file: PartFile =
        serde_json::from_str(content).map_err(|e| Refusal::BadRequest(format!("not a part file: {e}")))?;
    read_part_file(&file, fonts)
}

/// Reads a part file that was parsed already, e.g. as the content of a definition of an assembly file.
///
/// # Errors
/// As [`read_part`], but for the JSON.
///
/// # Cost
/// As [`read_part`].
fn read_part_file(file: &PartFile, fonts: &dyn FontSource) -> Result<OpenedPart, Refusal> {
    if file.format != PART_FORMAT || file.version != FILE_VERSION {
        return Err(Refusal::BadRequest(format!(
            "a file of format {} version {}, not {PART_FORMAT} version {FILE_VERSION}",
            file.format, file.version
        )));
    }
    let reader = NameReader::read(&file.names, &file.groups, fonts)?;
    let counters = counters(&file.counters)?;
    let mut features = Vec::with_capacity(file.features.len());
    for feature in &file.features {
        let feature = reader.feature(feature)?;
        if features.iter().any(|f: &Feature| f.name() == feature.name()) {
            return Err(Refusal::BadRequest(format!(
                "the feature {} occurs twice",
                feature.name().to_text()
            )));
        }
        match feature.name().body() {
            NameBody::Numbered {
                owner: None,
                kind,
                number,
            } if *kind == feature.kind() => {
                if *number >= counters.peek(*kind) {
                    return Err(Refusal::BadRequest(format!(
                        "{} lies above its counter",
                        feature.name().to_text()
                    )));
                }
            }
            _ => {
                return Err(Refusal::BadRequest(format!(
                    "{} is no name of a feature",
                    feature.name().to_text()
                )));
            }
        }
        features.push(feature);
    }
    if file.rollback > features.len() {
        return Err(Refusal::BadRequest(format!(
            "the marker {} lies outside the list",
            file.rollback
        )));
    }
    let appearance = &file.appearance;
    let mut feature_looks: Vec<(Name, Look)> = Vec::with_capacity(appearance.features.len());
    for entry in &appearance.features {
        let feature = reader.at(entry.feature)?;
        if !features.iter().any(|f| *f.name() == feature) || feature_looks.iter().any(|(n, _)| *n == feature) {
            return Err(Refusal::BadRequest(format!(
                "the look of {} names no feature or one with a look",
                feature.to_text()
            )));
        }
        feature_looks.push((feature, entry.look.look()?));
    }
    let mut face_looks: Vec<(Reference, Look)> = Vec::with_capacity(appearance.faces.len());
    for entry in &appearance.faces {
        let face = reader.reference(&entry.face)?;
        if face.kind() != EntityKind::Face || face_looks.iter().any(|(r, _)| r.name() == face.name()) {
            return Err(Refusal::BadRequest(format!(
                "the look of {} is no look of one face",
                face.name().to_text()
            )));
        }
        face_looks.push((face, entry.look.look()?));
    }
    let part_look = appearance.part.as_ref().map(LookFile::look).transpose()?;
    let variables = VariableTable::new(
        file.variables
            .iter()
            .map(|v| Variable {
                name: v.name.clone(),
                expression: v.expression.clone(),
            })
            .collect(),
    );
    if let Err(errors) = variables.evaluate() {
        return Err(Refusal::BadRequest(format!(
            "the table of variables has errors: {errors:?}"
        )));
    }
    Ok(OpenedPart {
        features,
        rollback: file.rollback,
        counters,
        appearance: Appearance::restore(part_look, feature_looks, face_looks),
        variables,
    })
}

/// An expression of a file.
///
/// # Errors
/// [`Refusal::BadRequest`] for a text that is no expression.
fn expression(text: &str) -> Result<Expression, Refusal> {
    Expression::parse(text).map_err(|e| Refusal::BadRequest(format!("the expression {text} does not parse: {e:?}")))
}

/// Opens a part file as a part, nothing computed yet: the features with the values of the variables of the file
/// applied to their drivers and dimensions ([`Part::restore`]), the looks set. The application regenerates it
/// afterwards.
///
/// # Parameters
/// - `content`: the content of the file.
/// - `fonts`: where the fonts of texts come from.
/// - `sink`: where the part writes the reproduction files of bugs.
///
/// # Errors
/// Those of [`read_part`]; [`Refusal::BadRequest`] for a table of variables with an error, a driver of a number its
/// feature lacks or with no value of its number, and a driven dimension out of its range: content a kernel did not
/// write.
///
/// # Cost
/// That of [`read_part`] and of the evaluation of the table and of every driver and driven dimension.
pub fn open_part(content: &str, fonts: &dyn FontSource, sink: Arc<dyn BugSink>) -> Result<Part, Refusal> {
    restored(read_part(content, fonts)?, sink)
}

/// The part of a parsed part file, as [`open_part`] makes it.
///
/// # Errors
/// As [`open_part`], but for the JSON.
fn open_part_file(file: &PartFile, fonts: &dyn FontSource, sink: Arc<dyn BugSink>) -> Result<Part, Refusal> {
    restored(read_part_file(file, fonts)?, sink)
}

/// The part of what a part file holds.
///
/// # Errors
/// [`Refusal::BadRequest`] if the variables of the file do not apply.
fn restored(opened: OpenedPart, sink: Arc<dyn BugSink>) -> Result<Part, Refusal> {
    let mut part = Part::restore(
        sink,
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .map_err(|refusal| Refusal::BadRequest(format!("the variables of the file do not apply: {refusal:?}")))?;
    part.replace_appearance(opened.appearance);
    Ok(part)
}

/// The counters of a file.
fn counters(files: &[CounterFile]) -> Result<NameCounters, Refusal> {
    let mut counters = NameCounters::new();
    for c in files {
        counters.raise(token(c.kind)?, c.next);
    }
    Ok(counters)
}

/// The token of a stored value.
fn token(value: u16) -> Result<Token, Refusal> {
    Token::from_value(value).ok_or_else(|| Refusal::BadRequest(format!("no token has the value {value}")))
}

/// The names of a file being read, in the order of the table, and its groups as far as they are built.
struct NameReader<'f> {
    groups: &'f [GroupFile],
    built_groups: Vec<Option<Arc<SplitGroup>>>,
    names: Vec<Name>,
    /// Where the fonts of the texts of the sketches come from.
    fonts: &'f dyn FontSource,
}

impl<'f> NameReader<'f> {
    /// The reader of the names `names` with the split groups `groups`, every name read in the order of the table.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for an index that refers to nothing or to a later name, or an unknown token.
    fn read(names: &[NodeFile], groups: &'f [GroupFile], fonts: &'f dyn FontSource) -> Result<NameReader<'f>, Refusal> {
        let mut reader = NameReader {
            groups,
            built_groups: vec![None; groups.len()],
            names: Vec::with_capacity(names.len()),
            fonts,
        };
        for node in names {
            let name = reader.node(node)?;
            reader.names.push(name);
        }
        Ok(reader)
    }

    /// The seed of a pattern or a mirror: the features of `features` if it holds any, with `geometry` as a Geometry
    /// pattern; else the planes of `planes` if it holds any, else the bodies of `bodies` with the operation `operation`
    /// of their copies, or with `merge` (of a mirror of an older file) `Add` with the bodies as the scope.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a name not in the table, a reference that cannot be read, a surface as the operation,
    /// `merge` together with an operation, or `geometry` without features.
    fn seed(
        &self,
        bodies: &[ReferenceFile],
        (features, geometry): (&[NameIndex], bool),
        planes: &[ReferenceFile],
        operation: &OperationFile,
        merge: bool,
    ) -> Result<Seed, Refusal> {
        let references =
            |files: &[ReferenceFile]| files.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>();
        match (features.is_empty(), geometry) {
            (false, true) => return Ok(Seed::Geometry(self.all(features)?)),
            (false, false) => return Ok(Seed::Features(self.all(features)?)),
            (true, true) => return Err(Refusal::BadRequest("a geometry pattern without features".to_string())),
            (true, false) => {}
        }
        if !planes.is_empty() {
            return Ok(Seed::Planes(references(planes)?));
        }
        let bodies = references(bodies)?;
        let operation = match (merge, operation) {
            (false, operation) => self.operation(operation, "the copies of bodies")?,
            (true, OperationFile::NewBody) => ToolOperation::Add(bodies.clone()),
            (true, _) => return Err(Refusal::BadRequest("a mirror with merge and an operation".to_string())),
        };
        Ok(Seed::Bodies { bodies, operation })
    }

    /// The operation on the tools of a feature, `what` (e.g. "the copies of bodies") in a refusal.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a surface, which is no operation; those of the references of the scope.
    fn operation(&self, operation: &OperationFile, what: &str) -> Result<ToolOperation, Refusal> {
        let scope = |refs: &[ReferenceFile]| refs.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>();
        Ok(match operation {
            OperationFile::NewBody => ToolOperation::NewBody,
            OperationFile::Add(refs) => ToolOperation::Add(scope(refs)?),
            OperationFile::Remove(refs) => ToolOperation::Remove(scope(refs)?),
            OperationFile::Intersect(refs) => ToolOperation::Intersect(scope(refs)?),
            OperationFile::Surface => return Err(Refusal::BadRequest(format!("a surface as the operation of {what}"))),
        })
    }

    /// A number of a seed that can vary.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a name not in the table.
    fn number(&self, number: NumberFile) -> Result<VariedNumber, Refusal> {
        Ok(match number {
            NumberFile::Parameter(parameter) => VariedNumber::Parameter(parameter.parameter()),
            NumberFile::Dimension(dimension) => VariedNumber::Dimension(self.at(dimension)?),
        })
    }

    fn at(&self, i: NameIndex) -> Result<Name, Refusal> {
        self.names
            .get(i as usize)
            .cloned()
            .ok_or_else(|| Refusal::BadRequest(format!("name {i} is not in the table before it is used")))
    }

    /// The names at indices.
    fn all(&self, indices: &[NameIndex]) -> Result<Vec<Name>, Refusal> {
        indices.iter().map(|&i| self.at(i)).collect()
    }

    /// The name of a node.
    fn node(&mut self, node: &NodeFile) -> Result<Name, Refusal> {
        Ok(match node {
            NodeFile::Numbered { owner, kind, number } => {
                let owner = owner.map(|o| self.at(o)).transpose()?;
                Name::numbered(owner, token(*kind)?, *number)
            }
            NodeFile::Created { creator, role, sources } => {
                Name::created(self.at(*creator)?, token(*role)?, self.all(sources)?)
            }
            NodeFile::Edge { faces } => Name::try_edge(self.all(faces)?)?,
            NodeFile::Vertex { around } => Name::try_vertex(self.all(around)?)?,
            NodeFile::Merged { parts } => Name::try_merged(self.all(parts)?)?,
            NodeFile::Linked { base, link } => {
                let base = self.at(*base)?;
                let kind = match link.kind {
                    LinkKindFile::Piece => LinkKind::Piece,
                    LinkKindFile::Twin => LinkKind::Twin,
                };
                let feature = self.at(link.feature)?;
                let key = self.key(&link.key)?;
                let group = link.group.map(|g| self.group(g)).transpose()?;
                let link = Link::try_new(kind, feature, key, group).ok_or_else(|| {
                    Refusal::BadRequest(
                        "a link whose key is not a member of its group, or stored numbers with a group".to_string(),
                    )
                })?;
                Name::linked(base, link)
            }
        })
    }

    /// A key.
    fn key(&self, key: &KeyFile) -> Result<Key, Refusal> {
        Ok(Key {
            evidence: match &key.evidence {
                EvidenceFile::Stored { numbers } => Evidence::Stored(numbers.clone()),
                EvidenceFile::Bounded { bounds } => Evidence::bounded(
                    bounds
                        .iter()
                        .map(|b| {
                            Ok(Bound {
                                entity: self.at(b.entity)?,
                                side: match b.side {
                                    SideFile::Left => RegionSide::Left,
                                    SideFile::Right => RegionSide::Right,
                                },
                            })
                        })
                        .collect::<Result<_, Refusal>>()?,
                ),
                EvidenceFile::Around { names } => Evidence::around(self.all(names)?),
            },
            rank: key.rank,
            ambiguous: key.ambiguous,
        })
    }

    /// The group at an index, built from the names read so far the first time it is used.
    fn group(&mut self, g: u32) -> Result<Arc<SplitGroup>, Refusal> {
        let i = g as usize;
        let Some(file) = self.groups.get(i) else {
            return Err(Refusal::BadRequest(format!("group {g} is not in the file")));
        };
        if let Some(built) = &self.built_groups[i] {
            return Ok(built.clone());
        }
        if file.keys.len() != file.boxes.len() {
            return Err(Refusal::BadRequest(format!("group {g} has not one box per key")));
        }
        let keys = file.keys.iter().map(|k| self.key(k)).collect::<Result<Vec<_>, _>>()?;
        let mut boxes = Vec::with_capacity(file.boxes.len());
        for b in &file.boxes {
            boxes.push(match b {
                None => Box3::empty(),
                Some([min, max]) => {
                    let above = |k: usize| {
                        compare_exact(
                            min[k],
                            max[k],
                            "the corners of a box as the file stores them: a box is one exactly where no minimum \
                             lies above its maximum",
                        ) == Ordering::Greater
                    };
                    if (0..3).any(above) {
                        return Err(Refusal::BadRequest(format!("group {g} has a box with min above max")));
                    }
                    Box3::new(Vec3::from(*min), Vec3::from(*max))
                }
            });
        }
        let group = Arc::new(
            SplitGroup::try_new(keys, boxes)
                .ok_or_else(|| Refusal::BadRequest(format!("group {g} has two members with one key")))?,
        );
        self.built_groups[i] = Some(group.clone());
        Ok(group)
    }

    /// An entry of a Freeform.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for an offset that is not finite; those of the planes of its frame and its mirror.
    fn freeform_entry(&self, e: &FreeformEntryFile) -> Result<FreeformEntry, Refusal> {
        let offset = Vec3::from(e.offset);
        if !offset.is_finite() {
            return Err(Refusal::BadRequest(format!(
                "an entry of a Freeform with the offset {:?} in the file",
                e.offset
            )));
        }
        let frame = match &e.frame {
            FreeformFrameFile::World => FreeformFrame::World,
            FreeformFrameFile::Surface => FreeformFrame::Surface,
            FreeformFrameFile::Plane(plane) => FreeformFrame::Plane(self.choice(plane)?),
        };
        Ok(FreeformEntry {
            space: NetSpace {
                degree: e.degree,
                spans: e.spans,
            },
            points: e.points.clone(),
            frame,
            offset,
            radius: e.radius,
            symmetric: e.symmetric.as_ref().map(|plane| self.choice(plane)).transpose()?,
            enabled: e.enabled,
        })
    }

    /// A move of a control point of an Edit Curve.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for an index not below the count, a share outside [0, 1], an offset or a weight that is
    /// not finite (the invariant of [`ControlMove`]); the errors of the reference to its point.
    fn control_move(&self, m: &ControlMoveFile) -> Result<ControlMove, Refusal> {
        let offset = Vec3::from(m.offset);
        if !ControlMove::holds(m.index, m.of, m.share) || !offset.is_finite() || !m.weight.is_none_or(f64::is_finite) {
            return Err(Refusal::BadRequest(format!(
                "a move of control point {} of {} at the share {} in the file",
                m.index, m.of, m.share
            )));
        }
        let to = m.to.as_ref().map(|r| self.reference(r)).transpose()?;
        let frame = match m.frame {
            MoveFrameFile::World => MoveFrame::World,
            MoveFrameFile::Curve => MoveFrame::Curve,
        };
        Ok(ControlMove::new(m.index, m.of, m.share)
            .with_offset(frame, offset)
            .with_to(to)
            .with_weight(m.weight)
            .with_active(m.active))
    }

    /// A reference.
    fn reference(&self, r: &ReferenceFile) -> Result<Reference, Refusal> {
        let kind = match r.kind {
            KindFile::Body => EntityKind::Body,
            KindFile::Face => EntityKind::Face,
            KindFile::Edge => EntityKind::Edge,
            KindFile::Vertex => EntityKind::Vertex,
            KindFile::Sketch => EntityKind::Sketch,
            KindFile::SketchEntity => EntityKind::SketchEntity,
            KindFile::SketchPoint => EntityKind::SketchPoint,
            KindFile::Region => EntityKind::Region,
            KindFile::Plane => EntityKind::Plane,
            KindFile::Point => EntityKind::Point,
            KindFile::Curve => EntityKind::Curve,
            KindFile::CurvePoint => EntityKind::CurvePoint,
            KindFile::SketchPiece => EntityKind::SketchPiece,
            KindFile::EdgePiece => EntityKind::EdgePiece,
        };
        Ok(Reference::restore(kind, self.at(r.name)?))
    }

    /// How a construction plane is made.
    fn definition(&self, definition: &PlaneDefinitionFile) -> Result<PlaneDefinition, Refusal> {
        Ok(match definition {
            PlaneDefinitionFile::Offset {
                base,
                distance,
                reverse,
            } => PlaneDefinition::Offset {
                base: self.choice(base)?,
                distance: *distance,
                reverse: *reverse,
            },
            PlaneDefinitionFile::ThroughPoint { base, point } => PlaneDefinition::ThroughPoint {
                base: self.choice(base)?,
                point: self.point(point)?,
            },
            PlaneDefinitionFile::ThreePoints { points: [a, b, c] } => PlaneDefinition::ThreePoints {
                points: [self.point(a)?, self.point(b)?, self.point(c)?],
            },
            PlaneDefinitionFile::NormalToLine { line, point } => PlaneDefinition::NormalToLine {
                line: self.reference(line)?,
                point: self.point(point)?,
            },
            PlaneDefinitionFile::NormalToCurve { curve, point } => PlaneDefinition::NormalToCurve {
                curve: self.reference(curve)?,
                point: self.point(point)?,
            },
            PlaneDefinitionFile::Middle { of } => PlaneDefinition::Middle {
                of: match of {
                    PlaneMiddleFile::Planes {
                        first,
                        second,
                        other_bisector,
                    } => PlaneMiddle::Planes {
                        first: self.choice(first)?,
                        second: self.choice(second)?,
                        other_bisector: *other_bisector,
                    },
                    PlaneMiddleFile::Line { line } => PlaneMiddle::Line {
                        line: self.reference(line)?,
                    },
                    PlaneMiddleFile::Points { first, second } => PlaneMiddle::Points {
                        first: self.point(first)?,
                        second: self.point(second)?,
                    },
                },
            },
            PlaneDefinitionFile::AtAngle {
                line,
                from,
                angle,
                reverse,
            } => PlaneDefinition::AtAngle {
                line: match line {
                    PlaneLineFile::Reference(on) => AxisChoice::On(self.reference(on)?),
                    PlaneLineFile::Choice(choice) => self.axis(choice)?,
                },
                from: match from {
                    None => None,
                    Some(AngleFromFile::Plane { plane }) => Some(AngleFrom::Plane(self.choice(plane)?)),
                    Some(AngleFromFile::Point { point }) => Some(AngleFrom::Point(self.point(point)?)),
                    Some(AngleFromFile::Line { line }) => Some(AngleFrom::Line(self.reference(line)?)),
                },
                angle: *angle,
                reverse: *reverse,
            },
            PlaneDefinitionFile::Fixed { point, normal } => PlaneDefinition::Fixed {
                point: Vec3::from(*point),
                normal: Vec3::from(*normal),
            },
        })
    }

    /// The choice of a point.
    fn point(&self, choice: &PointChoiceFile) -> Result<PointChoice, Refusal> {
        Ok(match choice {
            PointChoiceFile::Origin => PointChoice::Origin,
            PointChoiceFile::On { reference } => PointChoice::On(self.reference(reference)?),
        })
    }

    /// The bodies to trim and the tool of a trim surface or a cut with surface feature, `what` for the refusals.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for no body to trim or a tool of no bodies; those of [`NameReader::reference`] and
    /// [`NameReader::choice`].
    fn trim_at_tool(
        &self,
        targets: &[ReferenceFile],
        tool: &TrimToolFile,
        what: &str,
    ) -> Result<(Vec<Reference>, TrimTool), Refusal> {
        let all = |references: &[ReferenceFile]| {
            references
                .iter()
                .map(|r| self.reference(r))
                .collect::<Result<Vec<_>, _>>()
        };
        if targets.is_empty() {
            return Err(Refusal::BadRequest(format!("{what} without a body to trim")));
        }
        let tool = match tool {
            TrimToolFile::Bodies { bodies } if bodies.is_empty() => {
                return Err(Refusal::BadRequest(format!("{what} without a tool")));
            }
            TrimToolFile::Bodies { bodies } => TrimTool::Bodies(all(bodies)?),
            TrimToolFile::Plane { plane } => TrimTool::Plane(self.choice(plane)?),
        };
        Ok((all(targets)?, tool))
    }

    /// The choice of a plane; the old form of a planar face as the reference to it.
    fn choice(&self, choice: &PlaneChoiceFile) -> Result<PlaneChoice, Refusal> {
        Ok(match choice {
            PlaneChoiceFile::Base { plane } => PlaneChoice::Base(plane.plane()),
            PlaneChoiceFile::On { reference } | PlaneChoiceFile::OnFace { face: reference } => {
                PlaneChoice::On(self.reference(reference)?)
            }
        })
    }

    /// The layout of a pattern.
    ///
    /// # Errors
    /// Those of the references.
    fn layout(&self, layout: &PatternLayoutFile) -> Result<PatternLayout, Refusal> {
        let linear = |d: &LinearDirectionFile| -> Result<LinearDirection, Refusal> {
            let up_to = match &d.up_to {
                Some(u) => Some(UpTo {
                    reference: self.reference(&u.reference)?,
                    offset: u.offset,
                    reverse_offset: u.reverse_offset,
                    given: if u.count_given {
                        UpToGiven::Count
                    } else {
                        UpToGiven::Spacing
                    },
                    from: u.from.as_ref().map(|r| self.reference(r)).transpose()?,
                }),
                None => None,
            };
            Ok(LinearDirection {
                direction: self.axis(&d.direction)?,
                flip: d.flip,
                spacing: d.spacing,
                count: d.count,
                up_to,
                increment: d.increment,
                vary_sketch: d.vary_sketch,
            })
        };
        let circular = |d: &CircularDirectionFile| CircularDirection {
            spacing: match d.spacing {
                AngularSpacingFile::Instance { angle } => AngularSpacing::Instance(angle),
                AngularSpacingFile::Equal { total } => AngularSpacing::Equal(total),
            },
            count: d.count,
            increment: d.increment,
        };
        Ok(match layout {
            PatternLayoutFile::Linear {
                first,
                second,
                seed_only,
            } => PatternLayout::Linear {
                first: linear(first)?,
                second: second.as_ref().map(linear).transpose()?,
                seed_only: *seed_only,
            },
            PatternLayoutFile::Circular {
                axis,
                flip,
                first,
                second,
            } => PatternLayout::Circular {
                axis: self.axis(axis)?,
                flip: *flip,
                first: circular(first),
                second: second.as_ref().map(|second| match second {
                    CircularSecondFile::Symmetric => CircularSecond::Symmetric,
                    CircularSecondFile::Own { direction } => CircularSecond::Own(circular(direction)),
                }),
            },
        })
    }

    /// The choice of a direction or an axis.
    ///
    /// # Errors
    /// Those of the reference.
    fn axis(&self, choice: &AxisChoiceFile) -> Result<AxisChoice, Refusal> {
        Ok(match choice {
            AxisChoiceFile::Base { axis } => AxisChoice::Base(axis.axis()),
            AxisChoiceFile::On { reference } => AxisChoice::On(self.reference(reference)?),
            AxisChoiceFile::Dimension { dimension } => AxisChoice::Dimension(self.at(*dimension)?),
        })
    }

    /// The profile of a feature and what it builds from it: a surface, or a solid with its operation. `feature` names
    /// the feature in a refusal, e.g. "an extrusion".
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a profile without a reference, and for a wall with a surface as the operation;
    /// those of the references.
    fn profile(
        &self,
        profile: &[ReferenceFile],
        operation: &OperationFile,
        thin: Option<ThinFile>,
        feature: &str,
    ) -> Result<(Vec<Reference>, ProfileResult), Refusal> {
        if profile.is_empty() {
            return Err(Refusal::BadRequest(format!("{feature} without a profile")));
        }
        let result = match (operation, thin) {
            (OperationFile::Surface, None) => ProfileResult::Surface,
            (solid, None) => ProfileResult::Solid(self.operation(solid, feature)?),
            (solid, Some(thin)) => ProfileResult::Thin {
                operation: self.operation(solid, feature)?,
                wall: thin.wall(),
            },
        };
        let profile = profile.iter().map(|r| self.reference(r)).collect::<Result<_, _>>()?;
        Ok((profile, result))
    }

    /// An end condition.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for an offset that is not finite; those of the references.
    fn end(&self, end: &EndFile) -> Result<EndCondition, Refusal> {
        let (object, offset) = match end {
            EndFile::Blind { length } => return Ok(EndCondition::Blind(*length)),
            EndFile::ThroughAll => return Ok(EndCondition::ThroughAll),
            EndFile::UpToVertex { vertex, offset } => (EndObject::Vertex(self.reference(vertex)?), *offset),
            EndFile::UpToFace { face, offset } => (EndObject::Face(self.choice(face)?), *offset),
            EndFile::UpToNext { offset } => (EndObject::Next, *offset),
            EndFile::UpToBody { body, offset } => (EndObject::Body(self.reference(body)?), *offset),
        };
        if !offset.is_finite() {
            return Err(Refusal::BadRequest(
                "the offset of an end of an extrusion is not finite".to_string(),
            ));
        }
        Ok(EndCondition::UpTo { object, offset })
    }

    /// The Faces and the origin of a sketch on Faces of the feature named `name`.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for no Faces, an origin on no Face of them or at no place; those of the references.
    fn faces_placement(
        &self,
        name: &Name,
        faces: &[ReferenceFile],
        origin: &SurfacePlaceFile,
    ) -> Result<(Vec<Reference>, SurfacePlace), Refusal> {
        if faces.is_empty() || origin.face as usize >= faces.len() {
            return Err(Refusal::BadRequest(format!(
                "the sketch of {} has {} Faces and its origin on Face {}",
                name.to_text(),
                faces.len(),
                origin.face
            )));
        }
        let faces = faces.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>()?;
        let parameters = carried_parameters(origin.uv, origin.ranges).ok_or_else(|| {
            Refusal::BadRequest(format!(
                "the origin of the sketch of {} lies at no place",
                name.to_text()
            ))
        })?;
        Ok((
            faces,
            SurfacePlace {
                face: origin.face,
                parameters,
            },
        ))
    }

    /// A feature.
    fn feature(&self, feature: &FeatureFile) -> Result<Feature, Refusal> {
        let mut built = match feature {
            FeatureFile::Sketch {
                name,
                hidden,
                placement,
                flip,
                sketch,
                ..
            } => {
                let name = self.at(*name)?;
                let placement = self.choice(placement)?;
                let sketch = self.sketch(name.clone(), sketch, SketchKindFile::Plane)?;
                let feature = SketchFeature::new(name, placement, *flip, sketch);
                let mut feature = Feature::Sketch(feature);
                feature.set_hidden(*hidden);
                feature
            }
            FeatureFile::SpatialSketch {
                name, hidden, sketch, ..
            } => {
                let name = self.at(*name)?;
                let sketch = self.sketch(name.clone(), sketch, SketchKindFile::Space)?;
                let feature = SketchFeature::spatial(name, sketch);
                let mut feature = Feature::Sketch(feature);
                feature.set_hidden(*hidden);
                feature
            }
            FeatureFile::SurfaceSketch {
                name,
                hidden,
                faces,
                origin,
                sketch,
                ..
            } => {
                let name = self.at(*name)?;
                let (faces, origin) = self.faces_placement(&name, faces, origin)?;
                let sketch = self.sketch(name.clone(), sketch, SketchKindFile::Faces)?;
                let feature = SketchFeature::placed(name, SketchPlacement::Faces { faces, origin }, sketch);
                let mut feature = Feature::Sketch(feature);
                feature.set_hidden(*hidden);
                feature
            }
            FeatureFile::TransformSketch {
                name,
                hidden,
                source,
                result,
                placement,
                origin,
                axes,
                motion,
                ..
            } => {
                let name = self.at(*name)?;
                let source = self.reference(source)?;
                if source.kind() != EntityKind::Sketch {
                    return Err(Refusal::BadRequest(format!(
                        "the Transform Sketch {} transforms no sketch",
                        name.to_text()
                    )));
                }
                let placement = match placement {
                    TransformPlacementFile::Source => TransformPlacement::Source,
                    TransformPlacementFile::Plane { placement, flip } => TransformPlacement::Plane {
                        choice: self.choice(placement)?,
                        flip: *flip,
                    },
                    TransformPlacementFile::Faces { faces, origin } => {
                        let (faces, origin) = self.faces_placement(&name, faces, origin)?;
                        TransformPlacement::Faces { faces, origin }
                    }
                    TransformPlacementFile::Space => TransformPlacement::Space,
                };
                let result = match result {
                    SketchResultFile::Move if !matches!(placement, TransformPlacement::Source) => {
                        return Err(Refusal::BadRequest(format!(
                            "the Transform Sketch {} moves its sketch away from where it lies",
                            name.to_text()
                        )));
                    }
                    SketchResultFile::Move => SketchResult::Move,
                    SketchResultFile::Copy { sketch } => {
                        let sketch = self.sketch(name.clone(), sketch, SketchKindFile::Copy)?;
                        let space = match placement {
                            TransformPlacement::Source => sketch.space(),
                            TransformPlacement::Plane { .. } | TransformPlacement::Faces { .. } => SketchSpace::Planar,
                            TransformPlacement::Space => SketchSpace::Spatial,
                        };
                        if sketch.space() != space {
                            return Err(Refusal::BadRequest(format!(
                                "the copy of {} lies in the space {:?}, its placement needs {space:?}",
                                name.to_text(),
                                sketch.space()
                            )));
                        }
                        SketchResult::Copy(Arc::new(sketch))
                    }
                    SketchResultFile::Link => SketchResult::Link,
                };
                let origin = origin.as_ref().map(|p| self.point(p)).transpose()?;
                let axes = match axes {
                    MotionAxesFile::Sketch => MotionAxes::Sketch,
                    MotionAxesFile::World => MotionAxes::World,
                };
                let motion = SketchMotion {
                    shift: Vec3::from(motion.shift),
                    axis: motion.axis.coordinate(),
                    angle: motion.angle,
                };
                let feature = TransformSketchFeature::new(name, source, result, placement, origin, axes, motion);
                let mut feature = Feature::TransformSketch(feature);
                if feature.is_hideable() {
                    feature.set_hidden(*hidden);
                } else if *hidden {
                    return Err(Refusal::BadRequest(format!(
                        "the Transform Sketch {} moves its sketch and has nothing of its own to hide",
                        feature.name().to_text()
                    )));
                }
                feature
            }
            FeatureFile::Extrude {
                name,
                regions,
                extent,
                flip,
                operation,
                start,
                draft,
                second_draft,
                direction,
                thin,
                ..
            } => {
                let (regions, result) = self.profile(regions, operation, *thin, "an extrusion")?;
                let extent = match extent {
                    ExtentFile::OneSide { end } => ExtrudeExtent::OneSide(self.end(end)?),
                    ExtentFile::TwoSides { first, second } => ExtrudeExtent::TwoSides {
                        first: self.end(first)?,
                        second: self.end(second)?,
                    },
                    ExtentFile::Symmetric { length } => ExtrudeExtent::Symmetric(*length),
                };
                let start = match *start {
                    StartFile::Sketch => ExtrudeStart::Sketch,
                    StartFile::Offset { distance } => ExtrudeStart::Offset(distance),
                };
                if second_draft.is_some() && !matches!(extent, ExtrudeExtent::TwoSides { .. }) {
                    return Err(Refusal::BadRequest(
                        "a second draft of an extrusion without two sides".to_string(),
                    ));
                }
                let direction = direction.as_ref().map(|d| self.axis(d)).transpose()?;
                let feature = ExtrudeFeature::new(self.at(*name)?, regions, extent, *flip, result)
                    .with_start(start)
                    .with_drafts(draft.map(DraftFile::draft), second_draft.map(DraftFile::draft))
                    .with_direction(direction);
                Feature::Extrude(feature)
            }
            FeatureFile::Revolve {
                name,
                regions,
                axis,
                extent,
                flip,
                operation,
                thin,
                ..
            } => {
                let (regions, result) = self.profile(regions, operation, *thin, "a revolution")?;
                let extent = match *extent {
                    RevolveExtentFile::OneSide { angle } => RevolveExtent::OneSide(angle),
                    RevolveExtentFile::TwoSides { first, second } => RevolveExtent::TwoSides { first, second },
                    RevolveExtentFile::Symmetric { angle } => RevolveExtent::Symmetric(angle),
                };
                let axis = self.reference(axis)?;
                Feature::Revolve(RevolveFeature::new(
                    self.at(*name)?,
                    regions,
                    axis,
                    extent,
                    *flip,
                    result,
                ))
            }
            FeatureFile::Sweep {
                name,
                regions,
                path,
                twist,
                operation,
                direction,
                thin,
                ..
            } => {
                let (regions, result) = self.profile(regions, operation, *thin, "a sweep")?;
                if path.is_empty() {
                    return Err(Refusal::BadRequest("a sweep without a path".to_string()));
                }
                let path = path.iter().map(|r| self.reference(r)).collect::<Result<_, _>>()?;
                let direction = direction.as_ref().map(|d| self.axis(d)).transpose()?;
                let feature = SweepFeature::new(self.at(*name)?, regions, path, *twist, result);
                Feature::Sweep(feature.with_direction(direction))
            }
            FeatureFile::Loft {
                name,
                regions,
                start,
                connections,
                guides,
                influence,
                radial,
                first_point,
                last_point,
                operation,
                thin,
                ..
            } => {
                let (profile, result) = self.profile(regions, operation, *thin, "a loft")?;
                let start = start.as_ref().map(|r| self.reference(r)).transpose()?;
                let connections = connections
                    .iter()
                    .map(|c| {
                        let points = c
                            .points
                            .iter()
                            .map(|p| {
                                Ok(ProfilePoint {
                                    entity: self.reference(&p.entity)?,
                                    at: p.at,
                                })
                            })
                            .collect::<Result<_, Refusal>>()?;
                        Ok(LoftConnection { points })
                    })
                    .collect::<Result<_, Refusal>>()?;
                let guides = guides.iter().map(|r| self.reference(r)).collect::<Result<_, _>>()?;
                let points = LoftPoints {
                    first: first_point.as_ref().map(|p| self.point(p)).transpose()?,
                    last: last_point.as_ref().map(|p| self.point(p)).transpose()?,
                };
                Feature::Loft(
                    LoftFeature::new(self.at(*name)?, profile, start, connections, guides, points, result)
                        .with_influence(influence.influence())
                        .with_radial_alignment(*radial),
                )
            }
            FeatureFile::Boolean { name, spec, .. } => {
                let list =
                    |refs: &[ReferenceFile]| refs.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>();
                let spec = match spec {
                    BooleanFile::Unite { bodies } => BooleanSpec::Unite(list(bodies)?),
                    BooleanFile::Subtract {
                        targets,
                        tools,
                        keep_tools,
                    } => BooleanSpec::Subtract {
                        targets: list(targets)?,
                        tools: list(tools)?,
                        keep_tools: *keep_tools,
                    },
                    BooleanFile::Intersect { bodies } => BooleanSpec::Intersect(list(bodies)?),
                };
                Feature::Boolean(BooleanFeature::new(self.at(*name)?, spec))
            }
            FeatureFile::Fillet {
                name,
                sets,
                propagate,
                propagates_over,
                keeps_edges,
                overflow,
                size_kind,
                cross_section,
                transition,
                ..
            } => {
                if sets.is_empty() {
                    return Err(Refusal::BadRequest("a fillet without sets".to_string()));
                }
                let sets = sets
                    .iter()
                    .map(|s| {
                        let targets = s.targets.iter().map(|r| self.reference(r)).collect::<Result<_, _>>()?;
                        let controls = s
                            .controls
                            .iter()
                            .map(|c| {
                                Ok(FilletControl {
                                    place: match &c.place {
                                        ControlPlaceFile::Vertex { vertex } => {
                                            ControlPlace::Vertex(self.reference(vertex)?)
                                        }
                                        ControlPlaceFile::Along { edge, from, fraction } => ControlPlace::Along {
                                            edge: self.reference(edge)?,
                                            from: from.as_ref().map(|r| self.reference(r)).transpose()?,
                                            fraction: *fraction,
                                        },
                                    },
                                    size: c.size,
                                    rho: c.rho,
                                })
                            })
                            .collect::<Result<_, Refusal>>()?;
                        Ok(FilletSet {
                            targets,
                            size: s.size,
                            controls,
                        })
                    })
                    .collect::<Result<_, Refusal>>()?;
                Feature::Fillet(
                    FilletFeature::new(self.at(*name)?, sets, *propagate)
                        .with_propagation(propagates_over.propagation(*propagate))
                        .with_overflow(match overflow {
                            OverflowFile::ByConvexity if *keeps_edges => Overflow::KeepEdge,
                            OverflowFile::ByConvexity => Overflow::ByConvexity,
                            OverflowFile::KeepEdge => Overflow::KeepEdge,
                            OverflowFile::KeepEdgeOrFallback => Overflow::KeepEdgeOrFallback,
                            OverflowFile::KeepSurface => Overflow::KeepSurface,
                        })
                        .with_size_kind(match size_kind {
                            SizeKindFile::Radius => SizeKind::Radius,
                            SizeKindFile::ChordWidth => SizeKind::ChordWidth,
                        })
                        .with_cross_section(match *cross_section {
                            FilletCrossSectionFile::Circular => FilletCrossSection::Circular,
                            FilletCrossSectionFile::Conic { rho } => FilletCrossSection::Conic { rho },
                            FilletCrossSectionFile::Curvature { shape, g3 } => {
                                FilletCrossSection::Curvature { shape, g3 }
                            }
                        })
                        .with_transition(match transition {
                            TransitionFile::Straight => Transition::Straight,
                            TransitionFile::Smooth => Transition::Smooth,
                        }),
                )
            }
            FeatureFile::Chamfer {
                name,
                sets,
                propagate,
                propagates_over,
                corner,
                ..
            } => {
                if sets.is_empty() {
                    return Err(Refusal::BadRequest("a chamfer without sets".to_string()));
                }
                let sets = sets
                    .iter()
                    .map(|s| {
                        let targets = s.targets.iter().map(|r| self.reference(r)).collect::<Result<_, _>>()?;
                        Ok(ChamferSet {
                            targets,
                            measure: match s.measure {
                                ChamferMeasureFile::Equal { width } => ChamferMeasure::Equal { width },
                                ChamferMeasureFile::TwoOffsets { first, second, flip } => {
                                    ChamferMeasure::TwoOffsets { first, second, flip }
                                }
                                ChamferMeasureFile::OffsetAngle { width, angle, flip } => {
                                    ChamferMeasure::OffsetAngle { width, angle, flip }
                                }
                            },
                        })
                    })
                    .collect::<Result<_, Refusal>>()?;
                Feature::Chamfer(
                    ChamferFeature::new(self.at(*name)?, sets, *propagate)
                        .with_propagation(propagates_over.propagation(*propagate))
                        .with_corner(corner.corner()),
                )
            }
            FeatureFile::Plane {
                name,
                hidden,
                definition,
                flip,
                ..
            } => {
                let definition = self.definition(definition)?;
                let feature = PlaneFeature::new(self.at(*name)?, definition, *flip);
                let mut feature = Feature::Plane(feature);
                feature.set_hidden(*hidden);
                feature
            }
            FeatureFile::Point {
                name,
                hidden,
                definition,
                ..
            } => {
                let definition = match definition {
                    PointDefinitionFile::OnCurve { curve, share } => PointDefinition::OnCurve {
                        curve: self.reference(curve)?,
                        share: *share,
                    },
                };
                let feature = PointFeature::new(self.at(*name)?, definition);
                let mut feature = Feature::Point(feature);
                feature.set_hidden(*hidden);
                feature
            }
            FeatureFile::Helix {
                name,
                hidden,
                circle,
                size,
                taper,
                left_handed,
                start_angle,
                reverse,
                ..
            } => {
                let size = match *size {
                    HelixSizeFile::PitchRevolutions { pitch, revolutions } => {
                        HelixSize::PitchRevolutions { pitch, revolutions }
                    }
                    HelixSizeFile::HeightRevolutions { height, revolutions } => {
                        HelixSize::HeightRevolutions { height, revolutions }
                    }
                    HelixSizeFile::HeightPitch { height, pitch } => HelixSize::HeightPitch { height, pitch },
                };
                if !start_angle.is_finite() {
                    return Err(Refusal::BadRequest(format!(
                        "the start angle {start_angle} of a helix of the file"
                    )));
                }
                let feature = HelixFeature::new(
                    self.at(*name)?,
                    self.reference(circle)?,
                    size,
                    *taper,
                    *left_handed,
                    *start_angle,
                    *reverse,
                );
                let mut feature = Feature::Helix(feature);
                feature.set_hidden(*hidden);
                feature
            }
            FeatureFile::ProjectCurve {
                name,
                hidden,
                source,
                along,
                faces,
                sense,
                rebuild,
                ..
            } => {
                if source.is_empty() {
                    return Err(Refusal::BadRequest(
                        "a projection of the file without a source".to_string(),
                    ));
                }
                let source = source
                    .iter()
                    .map(|r| self.reference(r))
                    .collect::<Result<Vec<_>, _>>()?;
                let along = along.as_ref().map(|choice| self.choice(choice)).transpose()?;
                let faces = match faces {
                    None => FaceScope::Every,
                    Some(faces) => {
                        FaceScope::Chosen(faces.iter().map(|r| self.reference(r)).collect::<Result<_, _>>()?)
                    }
                };
                let sense = match sense {
                    ProjectionSenseFile::Both => ProjectionSense::Both,
                    ProjectionSenseFile::Along => ProjectionSense::Along,
                    ProjectionSenseFile::Against => ProjectionSense::Against,
                };
                let rebuild = rebuild
                    .map(|r| {
                        Ok::<_, Refusal>(ProjectCurveFeature::rebuild_within(
                            r.degree,
                            finite_tolerance(r.tolerance)?,
                        ))
                    })
                    .transpose()?;
                let feature =
                    ProjectCurveFeature::new(self.at(*name)?, source, along, faces, sense).with_rebuild(rebuild);
                let mut feature = Feature::ProjectCurve(feature);
                feature.set_hidden(*hidden);
                feature
            }
            FeatureFile::EditCurve {
                name,
                hidden,
                inputs,
                rebuild,
                moves,
                flatten_onto,
                ..
            } => {
                let inputs = inputs
                    .iter()
                    .map(|r| self.reference(r))
                    .collect::<Result<Vec<_>, _>>()?;
                let moves = moves.iter().map(|m| self.control_move(m)).collect::<Result<_, _>>()?;
                let flatten_onto = flatten_onto.as_ref().map(|choice| self.choice(choice)).transpose()?;
                let feature =
                    EditCurveFeature::new(self.at(*name)?, inputs, rebuild.rebuild()?, moves, flatten_onto);
                let mut feature = Feature::EditCurve(feature);
                feature.set_hidden(*hidden);
                feature
            }
            FeatureFile::Mirror {
                name,
                plane,
                bodies,
                features,
                geometry,
                planes,
                merge,
                operation,
                propagate,
                ..
            } => {
                let plane = self.choice(plane)?;
                let seed = self.seed(bodies, (features, *geometry), planes, operation, *merge)?;
                Feature::Mirror(MirrorFeature::new(self.at(*name)?, plane, seed, *propagate))
            }
            FeatureFile::Pattern {
                name,
                layout,
                bodies,
                features,
                geometry,
                planes,
                operation,
                skip,
                propagate,
                vary,
                ..
            } => {
                let layout = self.layout(layout)?;
                let seed = self.seed(bodies, (features, *geometry), planes, operation, false)?;
                let skip = skip.iter().map(|&[i, j]| (i, j)).collect();
                let vary = Vary {
                    variations: vary
                        .variations
                        .iter()
                        .map(|v| {
                            Ok(Variation {
                                feature: self.at(v.feature)?,
                                number: self.number(v.number)?,
                                increments: (v.increments[0], v.increments[1]),
                            })
                        })
                        .collect::<Result<_, Refusal>>()?,
                    modified: vary
                        .modified
                        .iter()
                        .map(|m| {
                            Ok(ModifiedInstance {
                                index: (m.index[0], m.index[1]),
                                place: (m.place[0], m.place[1]),
                                values: m
                                    .values
                                    .iter()
                                    .map(|(feature, parameter, value)| {
                                        Ok((self.at(*feature)?, self.number(*parameter)?, *value))
                                    })
                                    .collect::<Result<_, Refusal>>()?,
                            })
                        })
                        .collect::<Result<_, Refusal>>()?,
                };
                Feature::Pattern(PatternFeature::new(self.at(*name)?, layout, seed, skip, *propagate).with_vary(vary))
            }
            FeatureFile::DeleteFace {
                name, faces, option, ..
            } => {
                if faces.is_empty() {
                    return Err(Refusal::BadRequest("a delete face feature without a face".to_string()));
                }
                let faces = faces.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>()?;
                let option = match option {
                    DeleteFaceOptionFile::Delete => DeleteFaceOption::Delete,
                    DeleteFaceOptionFile::Patch => DeleteFaceOption::Patch,
                };
                Feature::DeleteFace(DeleteFaceFeature::new(self.at(*name)?, faces, option))
            }
            FeatureFile::DeleteBody { name, bodies, .. } => {
                if bodies.is_empty() {
                    return Err(Refusal::BadRequest("a delete body feature without a body".to_string()));
                }
                let bodies = bodies
                    .iter()
                    .map(|r| self.reference(r))
                    .collect::<Result<Vec<_>, _>>()?;
                Feature::DeleteBody(DeleteBodyFeature::new(self.at(*name)?, bodies))
            }
            FeatureFile::Transform {
                name,
                bodies,
                motion,
                copy,
                ..
            } => {
                let bodies = bodies
                    .iter()
                    .map(|r| self.reference(r))
                    .collect::<Result<Vec<_>, _>>()?;
                let motion = match motion {
                    MotionFile::Translate { vector } => Motion::Translate(Vec3::from(*vector)),
                    MotionFile::Along {
                        direction,
                        distance,
                        flip,
                    } => Motion::Along {
                        direction: self.axis(direction)?,
                        distance: *distance,
                        flip: *flip,
                    },
                    MotionFile::Between { from, to } => Motion::Between {
                        from: self.point(from)?,
                        to: self.point(to)?,
                    },
                    MotionFile::Rotate { axis, angle, flip } => Motion::Rotate {
                        axis: self.axis(axis)?,
                        angle: *angle,
                        flip: *flip,
                    },
                    MotionFile::Scale { centre, factor } => Motion::Scale {
                        centre: self.point(centre)?,
                        factor: *factor,
                    },
                };
                Feature::Transform(TransformFeature::new(self.at(*name)?, bodies, motion, *copy))
            }
            FeatureFile::TrimSurface {
                name,
                targets,
                tool,
                keep,
                ..
            } => {
                let (targets, tool) = self.trim_at_tool(targets, tool, "a trim surface feature")?;
                Feature::TrimSurface(TrimSurfaceFeature::new(
                    self.at(*name)?,
                    targets,
                    tool,
                    trim_keep(*keep),
                ))
            }
            FeatureFile::CutWithSurface {
                name,
                targets,
                tool,
                keep,
                ..
            } => {
                let (targets, tool) = self.trim_at_tool(targets, tool, "a cut with surface feature")?;
                Feature::CutWithSurface(CutWithSurfaceFeature::new(
                    self.at(*name)?,
                    targets,
                    tool,
                    trim_keep(*keep),
                ))
            }
            FeatureFile::ExtendSurface {
                name,
                edges,
                shape,
                distance,
                up_to,
                ..
            } => {
                if edges.is_empty() {
                    return Err(Refusal::BadRequest(
                        "an extend surface feature without an edge".to_string(),
                    ));
                }
                let edges = edges.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>()?;
                let shape = match shape {
                    ExtendShapeFile::SameSurface => ExtendShape::SameSurface,
                    ExtendShapeFile::Linear => ExtendShape::Linear,
                    ExtendShapeFile::Soft => ExtendShape::Soft,
                };
                let end = match (distance, up_to) {
                    (Some(distance), None) => ExtendEnd::Distance(*distance),
                    (None, Some(plane)) => ExtendEnd::UpToSurface(self.choice(plane)?),
                    _ => {
                        return Err(Refusal::BadRequest(
                            "an extend surface feature with neither or both of a distance and a plane".to_string(),
                        ));
                    }
                };
                Feature::ExtendSurface(ExtendSurfaceFeature::new(self.at(*name)?, edges, shape, end))
            }
            FeatureFile::OffsetSurface {
                name,
                faces,
                distance,
                flip,
                ..
            } => {
                if faces.is_empty() {
                    return Err(Refusal::BadRequest(
                        "an offset surface feature without a face".to_string(),
                    ));
                }
                let faces = faces.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>()?;
                Feature::OffsetSurface(OffsetSurfaceFeature::new(self.at(*name)?, faces, *distance, *flip))
            }
            FeatureFile::PlanarSurface { name, boundary, .. } => {
                if boundary.is_empty() {
                    return Err(Refusal::BadRequest(
                        "a planar surface feature without a boundary".to_string(),
                    ));
                }
                let boundary = boundary
                    .iter()
                    .map(|r| self.reference(r))
                    .collect::<Result<Vec<_>, _>>()?;
                Feature::PlanarSurface(PlanarSurfaceFeature::new(self.at(*name)?, boundary))
            }
            FeatureFile::MeowNurbs {
                name,
                boundary,
                guides,
                strength,
                fairing,
                ..
            } => {
                if boundary.is_empty() {
                    return Err(Refusal::BadRequest(
                        "a meowNURBS feature without a boundary".to_string(),
                    ));
                }
                let boundary = boundary
                    .iter()
                    .map(|p| {
                        Ok(MeowBoundary {
                            piece: self.reference(&p.piece)?,
                            continuity: p.continuity.continuity(),
                        })
                    })
                    .collect::<Result<Vec<_>, Refusal>>()?;
                let guides = guides
                    .iter()
                    .map(|r| self.reference(r))
                    .collect::<Result<Vec<_>, _>>()?;
                Feature::MeowNurbs(
                    MeowNurbsFeature::new(self.at(*name)?, boundary, guides, *strength).with_fairing(fairing.fairing()),
                )
            }
            FeatureFile::Freeform {
                name,
                faces,
                degree,
                spans,
                direction,
                edges,
                edits,
                ..
            } => {
                if faces.is_empty() {
                    return Err(Refusal::BadRequest("a Freeform without a face".to_string()));
                }
                let faces = faces.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>()?;
                let direction = direction.as_ref().map(|r| self.reference(r)).transpose()?;
                let edges = edges
                    .iter()
                    .map(|c| {
                        Ok(FreeformCondition {
                            edge: self.reference(&c.edge)?,
                            condition: c.condition.map(ContinuityFile::continuity),
                        })
                    })
                    .collect::<Result<Vec<_>, Refusal>>()?;
                let edits = edits
                    .iter()
                    .map(|e| self.freeform_entry(e))
                    .collect::<Result<Vec<_>, _>>()?;
                let space = NetSpace {
                    degree: *degree,
                    spans: *spans,
                };
                Feature::Freeform(FreeformFeature::new(
                    self.at(*name)?,
                    faces,
                    space,
                    direction,
                    edges,
                    edits,
                ))
            }
            FeatureFile::Knit {
                name,
                bodies,
                result,
                tolerance,
                ..
            } => {
                if bodies.is_empty() {
                    return Err(Refusal::BadRequest("a knit feature without a surface body".to_string()));
                }
                let sheets = bodies
                    .iter()
                    .map(|r| self.reference(r))
                    .collect::<Result<Vec<_>, _>>()?;
                let result = match result {
                    KnitResultFile::Sheet => KnitResult::Sheet,
                    KnitResultFile::Solid => KnitResult::Solid,
                };
                Feature::Knit(KnitFeature::new(self.at(*name)?, sheets, result).with_tolerance(*tolerance))
            }
            FeatureFile::Thicken {
                name,
                bodies,
                thickness,
                side,
                ..
            } => {
                if bodies.is_empty() {
                    return Err(Refusal::BadRequest(
                        "a thicken feature without a surface body".to_string(),
                    ));
                }
                let sheets = bodies
                    .iter()
                    .map(|r| self.reference(r))
                    .collect::<Result<Vec<_>, _>>()?;
                let side = match side {
                    ThickenSideFile::Front => ThickenSide::Front,
                    ThickenSideFile::Behind => ThickenSide::Behind,
                    ThickenSideFile::Both => ThickenSide::Both,
                };
                Feature::Thicken(ThickenFeature::new(self.at(*name)?, sheets, *thickness, side))
            }
            FeatureFile::Hollow {
                name,
                faces,
                bodies,
                thickness,
                side,
                ..
            } => {
                if faces.is_empty() && bodies.is_empty() {
                    return Err(Refusal::BadRequest(
                        "a hollow feature without a face or a solid".to_string(),
                    ));
                }
                let faces = faces.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>()?;
                let bodies = bodies
                    .iter()
                    .map(|r| self.reference(r))
                    .collect::<Result<Vec<_>, _>>()?;
                let side = match side {
                    HollowSideFile::Inside => HollowSide::Inside,
                    HollowSideFile::Outside => HollowSide::Outside,
                };
                Feature::Hollow(HollowFeature::new(self.at(*name)?, faces, bodies, *thickness, side))
            }
            FeatureFile::MoveFace {
                name,
                faces,
                distance,
                flip,
                motion,
                ..
            } => {
                if faces.is_empty() {
                    return Err(Refusal::BadRequest("a move face feature without a face".to_string()));
                }
                let faces = faces.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>()?;
                let motion = motion.as_ref().map_or(FaceMotion::NEUTRAL, FaceMotionFile::motion);
                Feature::MoveFace(MoveFaceFeature::new(self.at(*name)?, faces, *distance, *flip).with_motion(motion))
            }
            FeatureFile::Lip {
                name,
                kind,
                rim,
                edges,
                width,
                height,
                propagate,
                ..
            } => {
                let rim = rim.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>()?;
                let edges = edges.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>()?;
                let kind = match kind {
                    LipKindFile::Lip => LipKind::Lip,
                    LipKindFile::Groove => LipKind::Groove,
                };
                Feature::Lip(LipFeature::new(
                    self.at(*name)?,
                    kind,
                    rim,
                    edges,
                    *width,
                    *height,
                    *propagate,
                ))
            }
            FeatureFile::PipeCut {
                name,
                edges,
                faces,
                radius,
                ..
            } => {
                let edges = edges.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>()?;
                let faces = faces.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>()?;
                Feature::PipeCut(PipeCutFeature::new(self.at(*name)?, edges, faces, *radius))
            }
            FeatureFile::Draft {
                name,
                neutral,
                faces,
                angle,
                flip,
                propagate,
                ..
            } => {
                if faces.is_empty() {
                    return Err(Refusal::BadRequest("a draft feature without a face".to_string()));
                }
                let neutral = self.choice(neutral)?;
                let faces = faces.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>()?;
                Feature::Draft(DraftFeature::new(
                    self.at(*name)?,
                    neutral,
                    faces,
                    *angle,
                    *flip,
                    *propagate,
                ))
            }
            FeatureFile::SplitLine { name, sketch, .. } => {
                Feature::SplitLine(SplitLineFeature::new(self.at(*name)?, self.reference(sketch)?))
            }
            FeatureFile::Subd {
                name,
                faces,
                cage,
                matches,
                ..
            } => {
                let name = self.at(*name)?;
                let faces = match faces {
                    SubdFacesFile::Merged => SubdFaces::Merged,
                    SubdFacesFile::PerCageFace => SubdFaces::PerCageFace,
                };
                let cage = read_cage(&name, cage)?;
                let matches = matches
                    .iter()
                    .map(|m| {
                        if m.chain.len() < 2 || m.target.is_empty() {
                            return Err(Refusal::BadRequest(format!(
                                "a match of {} needs a chain of two vertices and a target",
                                name.to_text()
                            )));
                        }
                        Ok(SubdMatch {
                            chain: m.chain.clone(),
                            target: m.target.iter().map(|r| self.reference(r)).collect::<Result<_, _>>()?,
                            continuity: match m.continuity {
                                SubdMatchContinuityFile::G0 => MatchContinuity::G0,
                                SubdMatchContinuityFile::G1 => MatchContinuity::G1,
                            },
                        })
                    })
                    .collect::<Result<Vec<_>, Refusal>>()?;
                Feature::Subd(SubdFeature::new(name, Arc::new(cage), faces).with_matches(matches))
            }
            FeatureFile::Import { name, file, text, .. } => Feature::Import(ImportFeature::new(
                self.at(*name)?,
                file.clone(),
                Arc::from(text.as_str()),
            )),
            FeatureFile::Hole {
                name,
                locations,
                diameter,
                head,
                tip_angle,
                start,
                end,
                flip,
                scope,
                thread,
                ..
            } => {
                if locations.is_empty() {
                    return Err(Refusal::BadRequest("a hole without locations".to_string()));
                }
                let references =
                    |list: &[ReferenceFile]| list.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>();
                let shape = HoleShape {
                    diameter: *diameter,
                    head: match *head {
                        HoleHeadFile::Plain => HoleHead::Plain,
                        HoleHeadFile::Counterbore { diameter, depth } => HoleHead::Counterbore { diameter, depth },
                        HoleHeadFile::Countersink { diameter, angle } => HoleHead::Countersink { diameter, angle },
                    },
                    tip_angle: *tip_angle,
                };
                Feature::Hole(HoleFeature::new(
                    self.at(*name)?,
                    references(locations)?,
                    shape,
                    match start {
                        HoleStartFile::Part => HoleStart::Part,
                        HoleStartFile::Sketch => HoleStart::Sketch,
                    },
                    match *end {
                        HoleEndFile::Blind { depth } => HoleEnd::Blind(depth),
                        HoleEndFile::ThroughAll => HoleEnd::ThroughAll,
                    },
                    *flip,
                    references(scope)?,
                    thread.as_ref().map(thread_of),
                ))
            }
            FeatureFile::Rib {
                name,
                profile,
                wall,
                flip,
                scope,
                ..
            } => {
                if profile.is_empty() {
                    return Err(Refusal::BadRequest("a rib without curves".to_string()));
                }
                let references =
                    |list: &[ReferenceFile]| list.iter().map(|r| self.reference(r)).collect::<Result<Vec<_>, _>>();
                Feature::Rib(RibFeature::new(
                    self.at(*name)?,
                    references(profile)?,
                    wall.wall(),
                    *flip,
                    references(scope)?,
                ))
            }
        };
        let (FeatureFile::Sketch {
            suppressed, drivers, ..
        }
        | FeatureFile::SpatialSketch {
            suppressed, drivers, ..
        }
        | FeatureFile::SurfaceSketch {
            suppressed, drivers, ..
        }
        | FeatureFile::TransformSketch {
            suppressed, drivers, ..
        }
        | FeatureFile::Extrude {
            suppressed, drivers, ..
        }
        | FeatureFile::Revolve {
            suppressed, drivers, ..
        }
        | FeatureFile::Sweep {
            suppressed, drivers, ..
        }
        | FeatureFile::Loft {
            suppressed, drivers, ..
        }
        | FeatureFile::Boolean {
            suppressed, drivers, ..
        }
        | FeatureFile::Fillet {
            suppressed, drivers, ..
        }
        | FeatureFile::Chamfer {
            suppressed, drivers, ..
        }
        | FeatureFile::Plane {
            suppressed, drivers, ..
        }
        | FeatureFile::Point {
            suppressed, drivers, ..
        }
        | FeatureFile::Helix {
            suppressed, drivers, ..
        }
        | FeatureFile::ProjectCurve {
            suppressed, drivers, ..
        }
        | FeatureFile::EditCurve {
            suppressed, drivers, ..
        }
        | FeatureFile::Mirror {
            suppressed, drivers, ..
        }
        | FeatureFile::Pattern {
            suppressed, drivers, ..
        }
        | FeatureFile::DeleteFace {
            suppressed, drivers, ..
        }
        | FeatureFile::DeleteBody {
            suppressed, drivers, ..
        }
        | FeatureFile::Transform {
            suppressed, drivers, ..
        }
        | FeatureFile::TrimSurface {
            suppressed, drivers, ..
        }
        | FeatureFile::CutWithSurface {
            suppressed, drivers, ..
        }
        | FeatureFile::ExtendSurface {
            suppressed, drivers, ..
        }
        | FeatureFile::OffsetSurface {
            suppressed, drivers, ..
        }
        | FeatureFile::PlanarSurface {
            suppressed, drivers, ..
        }
        | FeatureFile::MeowNurbs {
            suppressed, drivers, ..
        }
        | FeatureFile::Freeform {
            suppressed, drivers, ..
        }
        | FeatureFile::Knit {
            suppressed, drivers, ..
        }
        | FeatureFile::Thicken {
            suppressed, drivers, ..
        }
        | FeatureFile::Hollow {
            suppressed, drivers, ..
        }
        | FeatureFile::MoveFace {
            suppressed, drivers, ..
        }
        | FeatureFile::Lip {
            suppressed, drivers, ..
        }
        | FeatureFile::PipeCut {
            suppressed, drivers, ..
        }
        | FeatureFile::Draft {
            suppressed, drivers, ..
        }
        | FeatureFile::SplitLine {
            suppressed, drivers, ..
        }
        | FeatureFile::Subd {
            suppressed, drivers, ..
        }
        | FeatureFile::Import {
            suppressed, drivers, ..
        }
        | FeatureFile::Hole {
            suppressed, drivers, ..
        }
        | FeatureFile::Rib {
            suppressed, drivers, ..
        }) = feature;
        built.set_suppressed(*suppressed);
        let mut numbers: Vec<(FeatureParameter, Expression)> = Vec::with_capacity(drivers.len());
        for driver in drivers {
            let number = driver.number.parameter();
            if numbers.iter().any(|(n, _)| *n == number) {
                return Err(Refusal::BadRequest(format!(
                    "{} has two drivers of {number:?}",
                    built.name().to_text()
                )));
            }
            numbers.push((number, expression(&driver.expression)?));
        }
        built.set_drivers(numbers);
        Ok(built)
    }

    /// The sketch of a sketch feature named `name`, solved from its content, which lies in `space` as its feature
    /// needs. Its frame does not matter: the feature places the sketch at every regeneration.
    fn sketch(&self, name: Name, file: &SketchFile, kind: SketchKindFile) -> Result<Sketch, Refusal> {
        let found = match file.space {
            SpaceFile::Planar => SketchSpace::Planar,
            SpaceFile::Spatial => SketchSpace::Spatial,
        };
        let (space, most) = match kind {
            SketchKindFile::Plane => (SketchSpace::Planar, 0),
            SketchKindFile::Faces => (SketchSpace::Planar, 1),
            SketchKindFile::Space => (SketchSpace::Spatial, 0),
            SketchKindFile::Copy => (found, usize::from(found == SketchSpace::Planar)),
        };
        let least = usize::from(kind == SketchKindFile::Faces);
        let boundaries = file
            .derivations
            .iter()
            .filter(|d| matches!(d.kind, DerivationKindFile::Boundary))
            .count();
        if !(least..=most).contains(&boundaries) {
            return Err(Refusal::BadRequest(format!(
                "the sketch of {} has {boundaries} boundaries, its feature needs {least} to {most}",
                name.to_text()
            )));
        }
        // A sketch lies on Faces exactly when it has their boundary.
        let on_faces = boundaries == 1;
        if found != space {
            return Err(Refusal::BadRequest(format!(
                "the sketch of {} lies in the space {found:?}, its feature needs {space:?}",
                name.to_text()
            )));
        }
        let mut seen = Vec::new();
        let mut unique = |n: Name| -> Result<Name, Refusal> {
            if seen.contains(&n) {
                return Err(Refusal::BadRequest(format!(
                    "{} occurs twice in its sketch",
                    n.to_text()
                )));
            }
            seen.push(n.clone());
            Ok(n)
        };
        let points = file
            .points
            .iter()
            .map(|p| {
                let name = unique(self.at(p.name)?)?;
                let place = match &p.place {
                    None => None,
                    Some(_) if !on_faces || p.derivation.is_some() || p.copy.is_some() => {
                        return Err(Refusal::BadRequest(format!(
                            "{} has a place on Faces, but is no point of the user in a Surface Sketch",
                            name.to_text()
                        )));
                    }
                    Some(place) => {
                        let parameters = carried_parameters(place.uv, place.ranges)
                            .ok_or_else(|| Refusal::BadRequest(format!("{} lies at no place", name.to_text())))?;
                        Some(PointPlace {
                            place: SurfacePlace {
                                face: place.face,
                                parameters,
                            },
                            turn: place.turn,
                        })
                    }
                };
                let copy = match &p.copy {
                    None => None,
                    Some(_) if !on_faces => {
                        return Err(Refusal::BadRequest(format!(
                            "{} is a copy on another turn, but its sketch is no Surface Sketch",
                            name.to_text()
                        )));
                    }
                    Some(c) => Some(TurnCopy {
                        of: self.at(c.of)?,
                        turn: c.turn,
                    }),
                };
                Ok(ContentPoint {
                    name,
                    position: Vec2::from(p.position).with_z(p.z.unwrap_or(0.0)),
                    derivation: p.derivation.map(|d| self.at(d)).transpose()?,
                    place,
                    copy,
                })
            })
            .collect::<Result<Vec<_>, Refusal>>()?;
        let mut points = points;
        // The ends of splines read with a derivative, as (entity, end, derivative): they get handles below.
        let mut derivatives: Vec<(usize, usize, Vec3)> = Vec::new();
        let entities = file
            .entities
            .iter()
            .enumerate()
            .map(|(index, e)| {
                let r = |i: &NameIndex| self.at(*i);
                Ok(ContentEntity {
                    name: unique(self.at(e.name)?)?,
                    geometry: match &e.geometry {
                        GeometryFile::Point { point } => EntityGeometry::Point(PointEntity { point: r(point)? }),
                        GeometryFile::Line { start, end } => EntityGeometry::Line(LineEntity {
                            start: r(start)?,
                            end: r(end)?,
                        }),
                        GeometryFile::Circle { center, radius } => EntityGeometry::Circle(CircleEntity {
                            center: r(center)?,
                            radius: *radius,
                        }),
                        GeometryFile::Arc {
                            center,
                            start,
                            mid,
                            end,
                        } => EntityGeometry::Arc(ArcEntity {
                            center: r(center)?,
                            start: r(start)?,
                            mid: r(mid)?,
                            end: r(end)?,
                        }),
                        GeometryFile::Ellipse { center, major, minor } => EntityGeometry::Ellipse(EllipseEntity {
                            center: r(center)?,
                            major: r(major)?,
                            minor: r(minor)?,
                        }),
                        GeometryFile::EllipticalArc {
                            center,
                            major,
                            minor,
                            start,
                            mid,
                            end,
                        } => EntityGeometry::EllipticalArc(EllipticalArcEntity {
                            center: r(center)?,
                            major: r(major)?,
                            minor: r(minor)?,
                            start: r(start)?,
                            mid: r(mid)?,
                            end: r(end)?,
                        }),
                        GeometryFile::InterpolatingSpline { points, ends, nodes } => {
                            let mut handle = |k: usize, end: &Option<SplineEndFile>| match end {
                                None => Ok(None),
                                Some(SplineEndFile::Handle(h)) => r(h).map(Some),
                                Some(SplineEndFile::Derivative(d)) => {
                                    derivatives.push((index, k, sketch_vector(d, space)?));
                                    Ok(None)
                                }
                            };
                            let ends = match ends {
                                SplineEndsFile::Open { start, end } => {
                                    CubicEnds::Open([handle(0, start)?, handle(1, end)?])
                                }
                                SplineEndsFile::Closed => CubicEnds::Closed,
                            };
                            EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                                points: points.iter().map(r).collect::<Result<_, _>>()?,
                                ends,
                                nodes: nodes.clone(),
                            })
                        }
                        GeometryFile::ControlPointSpline {
                            points,
                            degree,
                            closed,
                            knots,
                        } => EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                            points: points.iter().map(r).collect::<Result<_, _>>()?,
                            degree: *degree,
                            closed: *closed,
                            knots: knots.clone(),
                        }),
                        GeometryFile::Text {
                            origin,
                            top,
                            text,
                            font,
                        } => EntityGeometry::Text(TextEntity {
                            origin: r(origin)?,
                            top: r(top)?,
                            content: text_content(text, font, self.fonts)?,
                        }),
                        GeometryFile::FixedPlane { origin, normal } => {
                            let (origin, normal) = (Vec3::from(*origin), Vec3::from(*normal));
                            if !origin.is_finite() || !normal.is_unit() {
                                return Err(Refusal::BadRequest(format!(
                                    "the plane through {origin:?} across {normal:?} of the file is no plane"
                                )));
                            }
                            EntityGeometry::FixedPlane(FixedPlaneEntity { origin, normal })
                        }
                        GeometryFile::FixedCurve { curve, t0, t1, ends } => {
                            let ascending = t0.is_finite()
                                && t1.is_finite()
                                && compare_exact(*t0, *t1, "the ends of a range as read, checked as its invariant")
                                    == Ordering::Less;
                            if !ascending {
                                return Err(Refusal::BadRequest(format!(
                                    "the range [{t0}, {t1}] of a fixed curve of the file is no range"
                                )));
                            }
                            EntityGeometry::FixedCurve(FixedCurveEntity {
                                curve: Arc::new(curve.curve()?),
                                t0: *t0,
                                t1: *t1,
                                ends: match ends {
                                    Some([a, b]) => Some([r(a)?, r(b)?]),
                                    None => None,
                                },
                                on_faces: None,
                            })
                        }
                    },
                    construction: e.construction,
                    derivation: e.derivation.map(|d| self.at(d)).transpose()?,
                    copy: match &e.copy {
                        None => None,
                        Some(_) if !on_faces => {
                            return Err(Refusal::BadRequest(format!(
                                "{} is a copy on another turn, but its sketch is no Surface Sketch",
                                self.at(e.name)?.to_text()
                            )));
                        }
                        Some(c) => Some(TurnCopy {
                            of: self.at(c.of)?,
                            turn: c.turn,
                        }),
                    },
                })
            })
            .collect::<Result<_, Refusal>>()?;
        let constraints = file
            .constraints
            .iter()
            .map(|c| {
                let label = c
                    .label
                    .as_deref()
                    .map(|l| label_of(sketch_vector(l, space)?.into(), space))
                    .transpose()?;
                Ok(ContentConstraint {
                    name: unique(self.at(c.name)?)?,
                    constraint: self.condition(&c.condition)?,
                    label,
                    expression: c.expression.as_deref().map(expression).transpose()?,
                })
            })
            .collect::<Result<_, Refusal>>()?;
        let derivations = file
            .derivations
            .iter()
            .map(|d| {
                let boundary = matches!(d.kind, DerivationKindFile::Boundary);
                if d.sources.is_empty() != (boundary || d.held) || (boundary && d.held) {
                    return Err(Refusal::BadRequest(
                        "a derivation without sources, a boundary or a held derivation with sources, or a held boundary"
                            .to_string(),
                    ));
                }
                let kind = match d.kind {
                    DerivationKindFile::Convert => DerivationKind::Convert,
                    DerivationKindFile::Offset { distance } => DerivationKind::offset(distance)
                        .ok_or_else(|| Refusal::BadRequest(format!("an offset by {distance}")))?,
                    DerivationKindFile::Intersection => DerivationKind::Intersection,
                    DerivationKindFile::Silhouette => DerivationKind::Silhouette,
                    DerivationKindFile::Plane => DerivationKind::Plane,
                    DerivationKindFile::Boundary => DerivationKind::Boundary,
                };
                Ok(ContentDerivation {
                    name: unique(self.at(d.name)?)?,
                    kind,
                    sources: d.sources.iter().map(|r| self.reference(r)).collect::<Result<_, _>>()?,
                    construction: d.construction,
                    held: d.held,
                })
            })
            .collect::<Result<_, Refusal>>()?;
        let mut counters = counters(&file.counters)?;
        let mut entities: Vec<ContentEntity> = entities;
        spline_handles(&name, &derivatives, &mut points, &mut entities, &mut counters)?;
        let turn_motion = match &file.turn_motion {
            None => None,
            Some(_) if !on_faces => {
                return Err(Refusal::BadRequest(format!(
                    "the sketch of {} goes around Faces, but lies on none",
                    name.to_text()
                )));
            }
            Some(PlaneMotionFile { angle, shift }) => {
                let shift = Vec2::from(*shift);
                if !angle.is_finite() || !shift.is_finite() {
                    return Err(Refusal::BadRequest(format!(
                        "the sketch of {} goes around by no motion",
                        name.to_text()
                    )));
                }
                Some(Motion2::new(*angle, shift))
            }
        };
        let content = SketchContent {
            space,
            faces: on_faces.then_some(ContentFaces { turn_motion }),
            counters,
            next_piece: file.next_piece.max(FIRST_NUMBER),
            derivations,
            points,
            entities,
            constraints,
        };
        Sketch::from_content(name, BasePlane::Top.frame(false), content)
            .map_err(|e| Refusal::BadRequest(format!("a sketch does not build: {e:?}")))
    }

    /// A condition.
    fn condition(&self, c: &ConditionFile) -> Result<Constraint<Name, Name>, Refusal> {
        use ConditionFile as F;
        let r = |i: &NameIndex| self.at(*i);
        Ok(match c {
            F::HorizontalLine { line } => Constraint::Geometric(G::HorizontalLine { line: r(line)? }),
            F::HorizontalPoints { a, b } => Constraint::Geometric(G::HorizontalPoints { a: r(a)?, b: r(b)? }),
            F::VerticalLine { line } => Constraint::Geometric(G::VerticalLine { line: r(line)? }),
            F::VerticalPoints { a, b } => Constraint::Geometric(G::VerticalPoints { a: r(a)?, b: r(b)? }),
            F::DepthLine { line } => Constraint::Geometric(G::DepthLine { line: r(line)? }),
            F::DepthPoints { a, b } => Constraint::Geometric(G::DepthPoints { a: r(a)?, b: r(b)? }),
            F::PointOnPlane { point, plane } => Constraint::Geometric(G::PointOnPlane {
                point: r(point)?,
                plane: r(plane)?,
            }),
            F::LineOnPlane { line, plane } => Constraint::Geometric(G::LineOnPlane {
                line: r(line)?,
                plane: r(plane)?,
            }),
            F::Parallel { line_a, line_b } => Constraint::Geometric(G::Parallel {
                line_a: r(line_a)?,
                line_b: r(line_b)?,
            }),
            F::Perpendicular { line_a, line_b } => Constraint::Geometric(G::Perpendicular {
                line_a: r(line_a)?,
                line_b: r(line_b)?,
            }),
            F::Collinear { line_a, line_b } => Constraint::Geometric(G::Collinear {
                line_a: r(line_a)?,
                line_b: r(line_b)?,
            }),
            F::Tangent { curve_a, curve_b } => Constraint::Geometric(G::Tangent {
                curve_a: r(curve_a)?,
                curve_b: r(curve_b)?,
            }),
            F::CurvatureContinuous { curve_a, curve_b } => Constraint::Geometric(G::CurvatureContinuous {
                curve_a: r(curve_a)?,
                curve_b: r(curve_b)?,
            }),
            F::G3 { curve_a, curve_b } => Constraint::Geometric(G::G3 {
                curve_a: r(curve_a)?,
                curve_b: r(curve_b)?,
            }),
            F::Concentric { a, b } => Constraint::Geometric(G::Concentric { a: r(a)?, b: r(b)? }),
            F::EqualLength { line_a, line_b } => Constraint::Geometric(G::EqualLength {
                line_a: r(line_a)?,
                line_b: r(line_b)?,
            }),
            F::EqualRadius { a, b } => Constraint::Geometric(G::EqualRadius { a: r(a)?, b: r(b)? }),
            F::Midpoint { point, curve } => Constraint::Geometric(G::Midpoint {
                point: r(point)?,
                curve: r(curve)?,
            }),
            F::Symmetric { a, b, line } => Constraint::Geometric(G::Symmetric {
                a: r(a)?,
                b: r(b)?,
                line: r(line)?,
            }),
            F::PointOnCurve { point, curve } => Constraint::Geometric(G::PointOnCurve {
                point: r(point)?,
                curve: r(curve)?,
            }),
            F::Fix { point } => Constraint::Geometric(G::Fix { point: r(point)? }),
            F::PointPointDistance { a, b, value } => Constraint::Value(V::PointPointDistance {
                a: r(a)?,
                b: r(b)?,
                value: *value,
            }),
            F::PointLineDistance { point, line, value } => Constraint::Value(V::PointLineDistance {
                point: r(point)?,
                line: r(line)?,
                value: *value,
            }),
            F::LineLineDistance { line_a, line_b, value } => Constraint::Value(V::LineLineDistance {
                line_a: r(line_a)?,
                line_b: r(line_b)?,
                value: *value,
            }),
            F::HorizontalDistance { a, b, value } => Constraint::Value(V::HorizontalDistance {
                a: r(a)?,
                b: r(b)?,
                value: *value,
            }),
            F::VerticalDistance { a, b, value } => Constraint::Value(V::VerticalDistance {
                a: r(a)?,
                b: r(b)?,
                value: *value,
            }),
            F::DepthDistance { a, b, value } => Constraint::Value(V::DepthDistance {
                a: r(a)?,
                b: r(b)?,
                value: *value,
            }),
            F::Angle {
                line_a,
                line_b,
                value,
                supplementary,
            } => Constraint::Value(V::Angle {
                line_a: r(line_a)?,
                line_b: r(line_b)?,
                value: *value,
                supplementary: *supplementary,
            }),
            F::Radius { circle, value } => Constraint::Value(V::Radius {
                circle: r(circle)?,
                value: *value,
            }),
            F::Diameter { circle, value } => Constraint::Value(V::Diameter {
                circle: r(circle)?,
                value: *value,
            }),
            F::ArcAngle { arc, value } => Constraint::Value(V::ArcAngle {
                arc: r(arc)?,
                value: *value,
            }),
            F::CurveFraction { point, curve, value } => Constraint::Value(V::CurveFraction {
                point: r(point)?,
                curve: r(curve)?,
                value: *value,
            }),
            F::DistanceRatio {
                a,
                b,
                c,
                d,
                parts,
                value,
            } => Constraint::Value(V::DistanceRatio {
                a: r(a)?,
                b: r(b)?,
                c: r(c)?,
                d: r(d)?,
                parts: *parts,
                value: *value,
            }),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pm_geometry::CurveEval;

    #[test]
    fn the_size_of_a_fillet_is_written_as_size_and_read_also_as_the_radius_of_older_files() {
        let set = FilletSetFile {
            targets: Vec::new(),
            size: 2.0,
            controls: Vec::new(),
        };
        assert_eq!(
            serde_json::to_string(&set).expect("serializes"),
            r#"{"targets":[],"size":2.0}"#
        );
        let old: FilletSetFile = serde_json::from_str(r#"{"targets":[],"radius":3.0}"#).expect("deserializes");
        assert_eq!(old.size, 3.0);
        // The number of a set: `size` now, `radius` in older files.
        let written = serde_json::to_string(&ParameterFile::Size(1)).expect("serializes");
        assert_eq!(written, r#"{"size":1}"#);
        let old: ParameterFile = serde_json::from_str(r#"{"radius":1}"#).expect("deserializes");
        assert!(matches!(old, ParameterFile::Size(1)));
        // The size kind: the radius is the default and is not written.
        assert!(SizeKindFile::default().is_default());
        assert_eq!(
            serde_json::to_string(&SizeKindFile::ChordWidth).expect("serializes"),
            r#""chordWidth""#
        );
    }

    #[test]
    fn the_ends_of_a_spline_are_written_as_their_handles_and_read_also_as_derivatives() {
        let written = SplineEndsFile::of(&CubicEnds::Open([Some(7u32), None]), |&h| h + 1);
        let json = serde_json::to_string(&written).expect("serializes");
        assert_eq!(json, r#"{"type":"open","start":8,"end":null}"#);
        let read: SplineEndsFile = serde_json::from_str(&json).expect("deserializes");
        assert!(matches!(
            read,
            SplineEndsFile::Open {
                start: Some(SplineEndFile::Handle(8)),
                end: None
            }
        ));
        // A file written before a spline had handles keeps the derivative.
        let old: SplineEndsFile =
            serde_json::from_str(r#"{"type":"open","start":null,"end":[0.0,12.0]}"#).expect("deserializes");
        let SplineEndsFile::Open {
            start: None,
            end: Some(SplineEndFile::Derivative(d)),
        } = old
        else {
            panic!("a derivative at the end: {old:?}")
        };
        assert_eq!(d, vec![0.0, 12.0]);
    }

    #[test]
    fn a_curve_of_a_fixed_curve_comes_back_from_the_file_as_it_was() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.2, -0.4, 1.0), Vec3::X).expect("a frame");
        let points = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 2.0, 1.0),
            Vec3::new(3.0, 1.0, -1.0),
        ];
        let spline =
            NurbsCurve::interpolating(&[0.0, 0.4, 1.0], &points, CubicEnds::Open([None, None])).expect("a spline");
        for curve in [
            Curve::Line(Line::new(Vec3::new(1.0, 0.0, 2.0), Vec3::Y)),
            Curve::Circle(Circle::new(frame, 2.5)),
            Curve::Ellipse(Ellipse::new(frame, 3.0, 1.5)),
            Curve::Nurbs(Arc::new(spline)),
        ] {
            let again = CurveFile::of(&curve).curve().expect("a valid curve");
            for t in [0.0, 0.3, 0.9] {
                assert!(
                    again.eval(t).dist(curve.eval(t)) < 1e-12,
                    "{} at {t}",
                    curve.variant_name()
                );
            }
        }
    }

    #[test]
    fn a_curve_of_the_file_that_makes_no_curve_is_refused() {
        let flat = CurveFile::Circle {
            center: [0.0; 3],
            x: [1.0, 0.0, 0.0],
            y: [2.0, 0.0, 0.0],
            radius: 1.0,
        };
        let shrunk = CurveFile::Ellipse {
            center: [0.0; 3],
            x: [1.0, 0.0, 0.0],
            y: [0.0, 1.0, 0.0],
            major: 1.0,
            minor: 2.0,
        };
        let slanted = CurveFile::Line {
            origin: [0.0; 3],
            direction: [1.0, 1.0, 0.0],
        };
        for bad in [flat, shrunk, slanted] {
            assert!(matches!(bad.curve(), Err(Refusal::BadRequest(_))), "{bad:?}");
        }
    }
}
