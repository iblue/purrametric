//! The kernel's file format of a part, and the reproduction file of a bug.
//!
//! A part file is JSON:
//!
//! ```text
//! { "format": "purrametric-part", "version": 2,
//!   "names":    [node, …]        every name once, embedded names as indices into this table, before the names that
//!                                embed them
//!   "groups":   [group, …]       the split groups of links, each once, as indices from the links
//!   "counters": [{kind, next}]   the next number of every kind of feature that has drawn one
//!   "features": [{ "name", "suppressed", "hidden", "drivers",
//!                  "spec": {…}, "content": {…} | null }, …]
//!   "rollback": n,               the number of features before the rollback marker
//!   "appearance": {…}            the looks of the part, of features and of faces; absent where there is none
//!   "variables": [{name, expression}] }  the variables of the part in the order of its table; absent where there is
//!                                none
//! ```
//!
//! The list of features defines the part. Opening recomputes every state. An optional optimizationResult
//! carries the material distribution and equilibrium. The solver checks them against the regenerated input
//! before reusing them, and builds the Body and fields again. Tokens are stored as their fixed values
//! ([`Token::value`]), which never change. Hashes of names are computed again when they are read.
//!
//! The parameters of a feature, `spec`, are those of the wire ([`FeatureSpec`]) with a reference and a name of the file in
//! place of the numbers of a session ([`crate::form`]). `content` is what the UI edits by other requests and the
//! parameters do not hold: the sketch of a sketch feature or of a copy, the cage of a Subd feature. The variants and
//! fields of the types of this module and of the wire are stored by their names, so a name that changes needs a new
//! version. A field or a variant that is added needs none: a file from before lacks the field, which then stands for
//! what held before it, and a kernel from before refuses a file that has one it does not know. E.g. an offset without
//! `awayFromAreas` moves its open chains to the left of their order, one without `released` has everything it yields,
//! and a Surface Sketch with `turnMotion` in place of `turns` counts its turns the shorter way round. A file of version
//! 1 is brought to the current version before it is read ([`version_1`]).
//!
//! The file of an assembly document, which embeds part files, is read and written by the submodule [`assembly`].
//!
//! Content a kernel did not write may also break preconditions this module does not check (e.g. a dimension out of
//! its range); the boundary of the request reports that as an internal error and the session stays as it was.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_expression::{Expression, Variable, VariableTable};
use pm_features::optimization::OptimizationCages;
use pm_features::{
    Appearance, BasePlane, BugFile, BugSink, BuildDirection, Feature, ImportFeature, Look, LookAxis, Part,
    SketchFeature, SketchPlacement, SketchResult, SubdDefinition, SubdFeature, SubdMatch, TransformPlacement,
};
use pm_font::FontSource;
use pm_geometric_algorithms::Turns;
use pm_geometry::{CarriedParameters, Circle, CubicEnds, Curve, Ellipse, Frame, KnotVector, Line, NurbsCurve, Plane};
use pm_naming::{
    Bound, EntityKind, Evidence, FIRST_NUMBER, Key, Link, LinkKind, Name, NameBody, NameCounters, Reference,
    RegionSide, SplitGroup, Token,
};
use pm_numerics::{ANGULAR_RESOLUTION, Box3, Motion2, Vec2, Vec3, compare_exact, total_order_key};
use pm_protocol::feature::{FeatureParameter, FeatureSpec, SketchResult as WireSketchResult, SurfaceOrigin};
use pm_protocol::sketch::ConstraintSpec;
use pm_sketch::{
    ArcEntity, CircleEntity, ConicEntity, ContentConstraint, ContentDerivation, ContentEntity, ContentFaces,
    ContentPoint, ControlPointSplineEntity, DerivationKind, EllipseEntity, EllipticalArcEntity, EntityGeometry,
    FixedCurveEntity, FixedPlaneEntity, InterpolatingSplineEntity, KeptTurns, LineEntity, OffsetSides, OffsetSource,
    PointEntity, PointPlace, ReleasedEntity, Sketch, SketchContent, SketchSpace, SurfacePlace, TextEntity, TurnCopy,
};
use pm_subd::{
    Cage, CageContent, EdgeContent, FaceContent, MatchContinuity, Sharpness, Symmetry, SymmetryKind, VertexContent,
};
use serde::{Deserialize, Serialize};

use crate::errors::Refusal;
use crate::features::carried_parameters;
use crate::form::{
    ReadObjects, WriteObjects, feature_of, feature_spec, kernel_choice, kernel_parameter, kernel_subd_faces,
    sketch_transform, transformed_sketch, wire_parameter,
};
use crate::sketch::{constraint_of, constraint_spec, label_of, text_content};
use pattern::{InstanceFile, PatternFile};

pub mod assembly;
mod pattern;
mod version_1;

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
pub const FILE_VERSION: u32 = 2;

/// The first version, which [`version_1`] brings to the current one.
const VERSION_1: u32 = 1;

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
#[derive(Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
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
#[derive(Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct LinkFile {
    kind: LinkKindFile,
    feature: NameIndex,
    key: KeyFile,
    group: Option<u32>,
}

/// The kind of a link.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
enum LinkKindFile {
    Piece,
    Twin,
}

/// A key of a link.
#[derive(Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct KeyFile {
    evidence: EvidenceFile,
    rank: u32,
    ambiguous: bool,
}

/// The evidence of a key.
#[derive(Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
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
#[derive(Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct BoundFile {
    entity: NameIndex,
    side: SideFile,
}

/// The side of a bound.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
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

impl GroupFile {
    /// The numbers of the boxes, each as its key in the total order, so that boxes are equal only number by number.
    fn numbers(&self) -> impl Iterator<Item = Option<[[i64; 3]; 2]>> + '_ {
        let keys = |corners: [[f64; 3]; 2]| corners.map(|corner| corner.map(total_order_key));
        self.boxes.iter().map(move |corners| corners.map(keys))
    }
}

impl Ord for GroupFile {
    /// By the keys, then by the numbers of the boxes.
    fn cmp(&self, other: &GroupFile) -> Ordering {
        let by_keys = self.keys.cmp(&other.keys);
        by_keys.then_with(|| self.numbers().cmp(other.numbers()))
    }
}

impl PartialOrd for GroupFile {
    fn partial_cmp(&self, other: &GroupFile) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl PartialEq for GroupFile {
    fn eq(&self, other: &GroupFile) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}

impl Eq for GroupFile {}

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

/// A feature: its header, its parameters in the form of the wire with the references of the file, and what lies beside
/// them.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct FeatureFile {
    name: NameIndex,
    suppressed: bool,
    hidden: bool,
    drivers: Vec<DriverFile>,
    spec: FeatureSpec<ReferenceFile, NameIndex>,
    content: Option<ContentFile>,
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        deserialize_with = "read_checkpoint"
    )]
    optimization_result: Option<pm_protocol::Bytes>,
}

/// An unreadable optional result leaves the model definition available for regeneration.
fn read_checkpoint<'de, D: serde::Deserializer<'de>>(input: D) -> Result<Option<pm_protocol::Bytes>, D::Error> {
    let value = serde_json::Value::deserialize(input)?;
    Ok(serde_json::from_value(value).ok())
}

/// What a feature holds that is no parameter, because the UI edits it by other requests.
#[derive(Debug, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
enum ContentFile {
    /// The sketch of a sketch feature, or the copy a Transform Sketch makes.
    Sketch { sketch: SketchFile },
    /// The cage of a Subd feature, and the matches it applies to the cage when it regenerates.
    Cage(SubdDefinitionFile),
    /// An edited optimization keeps both envelopes independently of its solver checkpoint.
    Optimization {
        profile: SubdDefinitionFile,
        thickness: Option<SubdDefinitionFile>,
    },
}

/// The control cage and the matches stored alongside it, in application order.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct SubdDefinitionFile {
    cage: CageFile,
    matches: Vec<SubdMatchFile>,
}

/// The driver of a number of a feature: the text of the expression whose value the number holds.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct DriverFile {
    number: FeatureParameter,
    expression: String,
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

/// How the flat of a Surface Sketch goes around ([`Turns`]).
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
enum TurnsFile {
    /// By a translation, whose angle is 0 up to the rounding of its construction.
    Beside(PlaneMotionFile),
    /// By a rotation, whose angle is unrolled: the way around turns the flat by it, by more than half a revolution
    /// where the turn is that wide.
    About(PlaneMotionFile),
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

/// A variable of the part.
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct VariableFile {
    name: String,
    expression: String,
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
    /// How the flat of a Surface Sketch goes around; missing in every other sketch and where the flat does not.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    turns: Option<TurnsFile>,
    /// What files written before `turns` have in its place, and a sketch read from one until it is edited: the motion
    /// by which the flat goes around, its angle the shorter way round ([`KeptTurns::Shorter`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    turn_motion: Option<PlaneMotionFile>,
    points: Vec<PointFile>,
    entities: Vec<EntityFile>,
    constraints: Vec<ConstraintFile>,
    /// The patterns; missing in a sketch without any, as in files written before sketches had them.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    patterns: Vec<PatternFile>,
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
    /// The derivation that took the point first; missing for a point of the user.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    derivation: Option<NameIndex>,
    /// The further derivations that yield the point, in the order in which they took it; missing where there are none.
    /// Added without a new version of the format: an older kernel refuses a file with it as an unknown field.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    shared_with: Vec<NameIndex>,
    /// The place of a point of a Surface Sketch on its Faces; missing in every other sketch, for a copy or a point of
    /// an instance, where the Faces had no place for it, and for a point of a derivation in files written before those
    /// kept theirs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    place: Option<PointPlaceFile>,
    /// The point this one is the copy of on another turn of a Surface Sketch; missing for every other point.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    copy: Option<TurnCopyFile>,
    /// What this point repeats in an instance of a pattern; missing for every other point.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    instance: Option<InstanceFile>,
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
    /// The entities of the sketch itself an offset is taken from, which has no other sources then. Missing where there
    /// are none, as in every file from before entities of a sketch were offset in it.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    own: Vec<OwnSourceFile>,
    /// What the user took over from an offset, which it yields no more. Missing where that is nothing, as in every file
    /// from before entities of an offset were taken over.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    released: Vec<ReleasedFile>,
}

/// An entity of the sketch itself that an offset is taken from ([`OffsetSource`]).
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct OwnSourceFile {
    entity: NameIndex,
    /// Whether the offset lies to the right of it for a positive distance. Missing where it does not.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    right: bool,
    /// The same said the other way round, as files of version 2 can have it in place of `right`. Read, never written.
    #[serde(default, skip_serializing)]
    is_left: Option<bool>,
}

impl OwnSourceFile {
    /// Whether the offset lies to the right of the entity for a positive distance, whichever way the file says it.
    fn is_right(&self) -> bool {
        self.is_left.map_or(self.right, |is_left| !is_left)
    }
}

/// An entity of an offset that the user took over ([`ReleasedEntity`]).
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct ReleasedFile {
    name: NameIndex,
    /// Where the offset yielded it: three points of the plane of the sketch.
    place: [[f64; 2]; 3],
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
        /// Whether an open chain moves away from the faces and regions taken ([`OffsetSides::AwayFromAreas`]). Missing
        /// for an offset that moves it to the left of its order, as every offset of a file from before this field does.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        away_from_areas: bool,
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
    /// The derivation that took the entity first; missing for an entity of the user.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    derivation: Option<NameIndex>,
    /// The further derivations that yield the entity, as for a point ([`PointFile::shared_with`]).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    shared_with: Vec<NameIndex>,
    /// The entity this one is the copy of on another turn of a Surface Sketch; missing for every other entity.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    copy: Option<TurnCopyFile>,
    /// What this entity repeats in an instance of a pattern; missing for every other entity.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    instance: Option<InstanceFile>,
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
    /// Added without a new version of the format, as the spline.
    Conic {
        start: NameIndex,
        end: NameIndex,
        apex: NameIndex,
        shoulder: NameIndex,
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
            derivations: Vec::new(),
            // A handle of an older file: the solve after the next regeneration gives it its place.
            place: None,
            copy: None,
            instance: None,
        });
        entities.push(ContentEntity {
            name: leg,
            geometry: EntityGeometry::Line(LineEntity {
                start: end,
                end: handle.clone(),
            }),
            construction: true,
            derivations: Vec::new(),
            copy: None,
            instance: None,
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
    condition: ConstraintSpec<NameIndex>,
    /// Where its label is, relative to the anchor of the dimension, in the coordinates of its sketch
    /// ([`sketch_coordinates`]); missing for a label never placed, and in files written before labels were kept.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    label: Option<Vec<f64>>,
    /// The expression of variables of the part the dimension follows; missing where it follows none, and in files
    /// written before parts had variables.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    expression: Option<String>,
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

/// The content of `feature` as a part file holds it, with the names and the groups it refers to and nothing of the part
/// around it: two features are the same, whatever parts they are of, where their texts are. A driven number is written
/// with its expression and its value.
///
/// # Cost
/// O(objects of its sketch + nodes of its names).
pub fn write_feature(feature: &Feature) -> String {
    let file = part_file(
        std::slice::from_ref(feature),
        1,
        &NameCounters::new(),
        &Appearance::default(),
        &VariableTable::default(),
    );
    serde_json::to_string(&file).expect("a feature serializes to JSON")
}

/// The file of `part`, as [`write_part`] writes it, to be embedded in another file.
///
/// # Cost
/// As [`write_part`].
fn part_file_of(part: &Part) -> PartFile {
    let mut file = part_file(
        part.features(),
        part.rollback(),
        part.counters(),
        part.appearance(),
        part.variables(),
    );
    for (definition, item) in part.features().iter().zip(&mut file.features) {
        if let Feature::OptimizeTopology(study) = definition
            && let Some(data) = study.checkpoint()
        {
            item.optimization_result = Some(pm_protocol::Bytes(data.to_vec()));
        }
    }
    file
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
    let (names, groups) = table.finish();
    PartFile {
        format: PART_FORMAT.to_string(),
        version: FILE_VERSION,
        names,
        groups,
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

/// The table of names of a file being written: every node and every split group once, as it is written. Names that are
/// equal but hold other evidence of a group ([`Name`]'s `==` leaves it out) are nodes of their own, so that every name
/// comes back from the file with the evidence it had, and is found in the model as it was.
///
/// Invariant: `nodes` and `groups` hold what is written with its index, counted from 0 in the order of writing;
/// `nodes_at` holds the index of every node of a name that was written, by its address, with the name, which keeps the
/// address and those of its groups their own; `groups_at` that of every group by the address of its shared value.
#[derive(Default)]
struct NameWriter {
    nodes: BTreeMap<NodeFile, NameIndex>,
    nodes_at: BTreeMap<usize, (Name, NameIndex)>,
    groups: BTreeMap<GroupFile, u32>,
    groups_at: BTreeMap<usize, u32>,
}

/// The index of `written` in a table that holds every entry once, a new one after all others.
///
/// # Cost
/// O(log entries) comparisons.
fn index_in<T: Ord>(table: &mut BTreeMap<T, u32>, written: T) -> u32 {
    let next = u32::try_from(table.len()).expect("a file has fewer than u32::MAX names and groups");
    *table.entry(written).or_insert(next)
}

/// The entries of a table in the order of their indices.
fn in_order<T>(table: BTreeMap<T, u32>) -> Vec<T> {
    let mut entries: Vec<(T, u32)> = table.into_iter().collect();
    entries.sort_by_key(|(_, i)| *i);
    entries.into_iter().map(|(entry, _)| entry).collect()
}

impl NameWriter {
    /// The table of names and the split groups written, for the file.
    fn finish(self) -> (Vec<NodeFile>, Vec<GroupFile>) {
        (in_order(self.nodes), in_order(self.groups))
    }

    /// The index of a name, writing its node after those of its embedded names if it has none yet.
    fn name(&mut self, name: &Name) -> NameIndex {
        if let Some((_, i)) = self.nodes_at.get(&name.address()) {
            return *i;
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
        let i = index_in(&mut self.nodes, node);
        self.nodes_at.insert(name.address(), (name.clone(), i));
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
        let i = index_in(&mut self.groups, file);
        self.groups_at.insert(address, i);
        i
    }
}

/// Names the objects of a form by the table of names of the file.
impl WriteObjects for NameWriter {
    type Reference = ReferenceFile;
    type Name = NameIndex;

    fn reference(&mut self, reference: &Reference) -> ReferenceFile {
        reference_file(reference, self)
    }

    fn name(&mut self, name: &Name) -> NameIndex {
        NameWriter::name(self, name)
    }
}

/// The file form of a feature.
fn feature_file(feature: &Feature, table: &mut NameWriter) -> FeatureFile {
    let name = table.name(feature.name());
    let mut spec = feature_spec(feature, table);
    if let (FeatureSpec::Import { text, .. }, Feature::Import(f)) = (&mut spec, feature) {
        *text = Some(f.text().to_string());
    }
    FeatureFile {
        name,
        optimization_result: None,
        suppressed: feature.is_suppressed(),
        hidden: feature.is_hidden(),
        drivers: feature
            .drivers()
            .iter()
            .map(|(number, expression)| DriverFile {
                number: wire_parameter(*number),
                expression: expression.text().to_string(),
            })
            .collect(),
        spec,
        content: content_file(feature, table),
    }
}

/// What lies beside the parameters of a feature; none for a feature that is its parameters.
fn content_file(feature: &Feature, table: &mut NameWriter) -> Option<ContentFile> {
    if let Some(sketch) = feature.edited_sketch() {
        return Some(ContentFile::Sketch {
            sketch: sketch_file(sketch, table),
        });
    }
    match feature {
        Feature::Subd(f) => Some(ContentFile::Cage(subd_file(f.cage(), f.matches(), table))),
        Feature::OptimizeTopology(study) => {
            let cages = study.edited_cages()?;
            let mut store = |d: &SubdDefinition| subd_file(&d.cage, &d.matches, table);
            Some(ContentFile::Optimization {
                profile: store(&cages.profile),
                thickness: cages.thickness.as_ref().map(store),
            })
        }
        _ => None,
    }
}

/// Both kinds of cage owner store the same editor data with the same numbering.
fn subd_file(cage: &Cage, matches: &[SubdMatch], table: &mut NameWriter) -> SubdDefinitionFile {
    SubdDefinitionFile {
        cage: cage_file(&cage.content()),
        matches: matches
            .iter()
            .map(|m| SubdMatchFile {
                chain: m.chain.clone(),
                target: m.target.iter().map(|r| reference_file(r, table)).collect(),
                continuity: match m.continuity {
                    MatchContinuity::G0 => SubdMatchContinuityFile::G0,
                    MatchContinuity::G1 => SubdMatchContinuityFile::G1,
                },
            })
            .collect(),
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

/// A motion of the plane with its angle, unrolled or not.
fn motion_file(motion: Motion2, angle: f64) -> PlaneMotionFile {
    PlaneMotionFile {
        angle,
        shift: motion.shift().into(),
    }
}

/// How the flat of a Surface Sketch goes around as the file writes it; none where it does not, and where only the
/// motion is known, which the file keeps as it is.
fn turns_file(turns: &KeptTurns) -> Option<TurnsFile> {
    match *turns {
        KeptTurns::Known(Turns::Beside(motion)) => Some(TurnsFile::Beside(motion_file(motion, motion.angle()))),
        KeptTurns::Known(Turns::About { motion, angle, .. }) => Some(TurnsFile::About(motion_file(motion, angle))),
        KeptTurns::Known(Turns::None) | KeptTurns::Shorter(_) => None,
    }
}

/// How the flat of the sketch named `name` goes around, as its file says.
///
/// # Errors
/// [`Refusal::BadRequest`] for a motion that is none, and for a rotation that does not rotate.
fn kept_turns(file: &SketchFile, name: &Name) -> Result<KeptTurns, Refusal> {
    let no_motion = || Refusal::BadRequest(format!("the sketch of {} goes around by no motion", name.to_text()));
    let motion = |&PlaneMotionFile { angle, shift }: &PlaneMotionFile| {
        let shift = Vec2::from(shift);
        let is_motion = angle.is_finite() && shift.is_finite();
        is_motion.then(|| Motion2::new(angle, shift)).ok_or_else(no_motion)
    };
    let turns = match (&file.turns, &file.turn_motion) {
        (None, None) => Turns::None,
        (Some(TurnsFile::Beside(by)), None) => Turns::Beside(motion(by)?),
        (Some(TurnsFile::About(by)), None) => Turns::about(motion(by)?, by.angle).ok_or_else(no_motion)?,
        (None, Some(by)) => return Ok(KeptTurns::Shorter(motion(by)?)),
        (Some(_), Some(_)) => return Err(no_motion()),
    };
    Ok(KeptTurns::Known(turns))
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
        turns: content.faces.and_then(|f| turns_file(&f.turns)),
        turn_motion: match content.faces.map(|f| f.turns) {
            Some(KeptTurns::Shorter(r)) => Some(motion_file(r, r.angle())),
            Some(KeptTurns::Known(_)) | None => None,
        },
        derivations: content
            .derivations
            .iter()
            .map(|d| DerivationFile {
                name: table.name(&d.name),
                kind: match d.kind {
                    DerivationKind::Convert => DerivationKindFile::Convert,
                    DerivationKind::Offset { distance, sides } => DerivationKindFile::Offset {
                        distance,
                        away_from_areas: sides == OffsetSides::AwayFromAreas,
                    },
                    DerivationKind::Intersection => DerivationKindFile::Intersection,
                    DerivationKind::Silhouette => DerivationKindFile::Silhouette,
                    DerivationKind::Plane => DerivationKindFile::Plane,
                    DerivationKind::Boundary => DerivationKindFile::Boundary,
                },
                sources: d.sources.iter().map(|r| reference_file(r, table)).collect(),
                construction: d.construction,
                held: d.held,
                own: d
                    .own
                    .iter()
                    .map(|source| OwnSourceFile {
                        entity: table.name(&source.entity),
                        right: source.right,
                        is_left: None,
                    })
                    .collect(),
                released: d
                    .released
                    .iter()
                    .map(|r| ReleasedFile {
                        name: table.name(&r.name),
                        place: r.place.map(|p| p.xy().into()),
                    })
                    .collect(),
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
                derivation: p.derivations.first().map(|d| table.name(d)),
                shared_with: p.derivations.iter().skip(1).map(|d| table.name(d)).collect(),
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
                instance: p.instance.as_ref().map(|i| InstanceFile::of(i, |n| table.name(n))),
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
                    EntityGeometry::Conic(c) => GeometryFile::Conic {
                        start: table.name(&c.start),
                        end: table.name(&c.end),
                        apex: table.name(&c.apex),
                        shoulder: table.name(&c.shoulder),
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
                derivation: e.derivations.first().map(|d| table.name(d)),
                shared_with: e.derivations.iter().skip(1).map(|d| table.name(d)).collect(),
                copy: e.copy.as_ref().map(|c| TurnCopyFile {
                    of: table.name(&c.of),
                    turn: c.turn,
                }),
                instance: e.instance.as_ref().map(|i| InstanceFile::of(i, |n| table.name(n))),
            })
            .collect(),
        constraints: content
            .constraints
            .iter()
            .map(|c| ConstraintFile {
                name: table.name(&c.name),
                condition: constraint_spec(&c.constraint, |n| table.name(n)),
                label: c.label.map(|l| sketch_coordinates(l, content.space)),
                expression: c.expression.as_ref().map(|e| e.text().to_string()),
            })
            .collect(),
        patterns: content
            .patterns
            .iter()
            .map(|p| PatternFile::of(p, |n| table.name(n)))
            .collect(),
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
    let not_a_part = |e| Refusal::BadRequest(format!("not a part file: {e}"));
    let file: PartFile = if version_of(content) == Some(VERSION_1) {
        let mut file = serde_json::from_str(content).map_err(not_a_part)?;
        version_1::upgrade_part(&mut file);
        serde_json::from_value(file).map_err(not_a_part)?
    } else {
        serde_json::from_str(content).map_err(not_a_part)?
    };
    read_part_file(&file, fonts)
}

/// The version of the file `content`; none for content that is no JSON object with a number as its `version`.
///
/// # Cost
/// One pass over the content, which builds nothing.
fn version_of(content: &str) -> Option<u32> {
    /// The `version` of a file; every other field is skipped.
    #[derive(Deserialize)]
    struct Version {
        version: u32,
    }
    serde_json::from_str(content).ok().map(|Version { version }| version)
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

    /// A feature.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a content that does not belong to the parameters, a hidden feature that shows nothing
    /// of its own, or two drivers of one number; those of [`feature_of`] and of the content.
    fn feature(&self, file: &FeatureFile) -> Result<Feature, Refusal> {
        let name = self.at(file.name)?;
        let mut read = self;
        let mut feature = match (&file.spec, &file.content) {
            (FeatureSpec::Sketch { placement, flip }, Some(ContentFile::Sketch { sketch })) => {
                let choice = kernel_choice(placement, &mut read)?;
                let sketch = self.sketch(name.clone(), sketch, SketchKindFile::Plane)?;
                Feature::Sketch(SketchFeature::new(name, choice, *flip, sketch))
            }
            (FeatureSpec::SpatialSketch, Some(ContentFile::Sketch { sketch })) => {
                let sketch = self.sketch(name.clone(), sketch, SketchKindFile::Space)?;
                Feature::Sketch(SketchFeature::spatial(name, sketch))
            }
            (FeatureSpec::SurfaceSketch { faces, origin }, Some(ContentFile::Sketch { sketch })) => {
                let (faces, origin) = read.placed_faces(faces, origin)?;
                let sketch = self.sketch(name.clone(), sketch, SketchKindFile::Faces)?;
                Feature::Sketch(SketchFeature::placed(
                    name,
                    SketchPlacement::Faces { faces, origin },
                    sketch,
                ))
            }
            (FeatureSpec::TransformSketch { .. }, content) => {
                self.transform_sketch(name, &file.spec, content.as_ref())?
            }
            (FeatureSpec::Subd { faces }, Some(ContentFile::Cage(stored))) => {
                let definition = self.subd_definition(&name, stored)?;
                Feature::Subd(
                    SubdFeature::new(name, definition.cage, kernel_subd_faces(*faces)).with_matches(definition.matches),
                )
            }
            (FeatureSpec::OptimizeTopology { study }, Some(ContentFile::Optimization { profile, thickness }))
                if !study.deferred =>
            {
                let cages = OptimizationCages {
                    profile: self.subd_definition(&name, profile)?,
                    thickness: thickness.as_ref().map(|d| self.subd_definition(&name, d)).transpose()?,
                };
                let Feature::OptimizeTopology(mut feature) = feature_of(&file.spec, name, &mut read)? else {
                    unreachable!("an optimization spec makes an optimization feature")
                };
                feature.set_edited_cages(cages);
                Feature::OptimizeTopology(feature)
            }
            (FeatureSpec::Import { file, text: Some(text) }, None) => {
                Feature::Import(ImportFeature::new(name, file.clone(), Arc::from(text.as_str())))
            }
            (
                FeatureSpec::Sketch { .. }
                | FeatureSpec::SpatialSketch
                | FeatureSpec::SurfaceSketch { .. }
                | FeatureSpec::Subd { .. }
                | FeatureSpec::Import { .. },
                _,
            )
            | (_, Some(_)) => {
                return Err(Refusal::BadRequest(format!(
                    "the content of {} does not belong to its parameters",
                    name.to_text()
                )));
            }
            (spec, None) => feature_of(spec, name, &mut read)?,
        };
        if let Feature::OptimizeTopology(study) = &mut feature {
            if let Some(bytes) = &file.optimization_result {
                study.set_checkpoint(Arc::from(bytes.0.as_slice()));
            } else if study.edited_cages().is_none() {
                study.defer();
            }
        }
        if feature.is_hideable() {
            feature.set_hidden(file.hidden);
        } else if file.hidden {
            return Err(Refusal::BadRequest(format!(
                "{} has nothing of its own to hide",
                feature.name().to_text()
            )));
        }
        feature.set_suppressed(file.suppressed);
        let mut drivers: Vec<(_, Expression)> = Vec::with_capacity(file.drivers.len());
        for driver in &file.drivers {
            let number = kernel_parameter(driver.number);
            if drivers.iter().any(|(n, _)| *n == number) {
                return Err(Refusal::BadRequest(format!(
                    "{} has two drivers of {number:?}",
                    feature.name().to_text()
                )));
            }
            drivers.push((number, expression(&driver.expression)?));
        }
        feature.set_drivers(drivers);
        Ok(feature)
    }

    /// The Transform Sketch named `name` with the parameters `spec` and, for a copy, the sketch of `content`.
    ///
    /// # Preconditions
    /// `spec` is that of a Transform Sketch.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a source that is no sketch, a move away from where the sketch lies, a copy without a
    /// sketch or with one in another space than its placement needs, and a move or a link with one; those of the
    /// references and of the sketch.
    fn transform_sketch(
        &self,
        name: Name,
        spec: &FeatureSpec<ReferenceFile, NameIndex>,
        content: Option<&ContentFile>,
    ) -> Result<Feature, Refusal> {
        let mut read = self;
        let transform = sketch_transform(spec, &mut read)?;
        let result = match (transform.result, content) {
            (WireSketchResult::Move, None) => SketchResult::Move,
            (WireSketchResult::Link, None) => SketchResult::Link,
            (WireSketchResult::Copy, Some(ContentFile::Sketch { sketch })) => {
                let sketch = self.sketch(name.clone(), sketch, SketchKindFile::Copy)?;
                let space = match transform.placement {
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
            (result, _) => {
                return Err(Refusal::BadRequest(format!(
                    "the content of {} does not belong to its result {result:?}",
                    name.to_text()
                )));
            }
        };
        let source = transformed_sketch(self.reference(transform.source)?)?;
        Ok(transform.feature(name, source, result))
    }

    /// Restores the checked cage and all of its associative targets.
    ///
    /// # Errors
    /// The failures of [`read_cage`] and [`Self::subd_match`].
    fn subd_definition(&self, name: &Name, file: &SubdDefinitionFile) -> Result<SubdDefinition, Refusal> {
        let cage = Arc::new(read_cage(name, &file.cage)?);
        let matches = file
            .matches
            .iter()
            .map(|m| self.subd_match(name, m))
            .collect::<Result<_, _>>()?;
        Ok(SubdDefinition { cage, matches })
    }

    /// A match of the Subd feature named `name`.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a chain of fewer than two vertices or no target; those of the references.
    fn subd_match(&self, name: &Name, m: &SubdMatchFile) -> Result<SubdMatch, Refusal> {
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
    }

    /// Refuses a sketch that names two of its objects alike.
    ///
    /// # Cost
    /// O(n log n) comparisons of names for n objects.
    fn refuse_repeated(&self, file: &SketchFile) -> Result<(), Refusal> {
        let points = file.points.iter().map(|p| p.name);
        let entities = file.entities.iter().map(|e| e.name);
        let constraints = file.constraints.iter().map(|c| c.name);
        let derivations = file.derivations.iter().map(|d| d.name);
        let patterns = file.patterns.iter().map(|p| p.name);
        let mut names = points
            .chain(entities)
            .chain(constraints)
            .chain(derivations)
            .chain(patterns)
            .map(|i| self.at(i))
            .collect::<Result<Vec<Name>, Refusal>>()?;
        names.sort_unstable();
        match names.windows(2).find(|w| w[0] == w[1]) {
            None => Ok(()),
            Some(twice) => Err(Refusal::BadRequest(format!(
                "{} occurs twice in its sketch",
                twice[0].to_text()
            ))),
        }
    }

    /// The names of the derivations of a point or an entity: the one that took it first and those it is shared with.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for an object that is shared but was taken by none, or twice by one.
    fn derivations(&self, first: Option<NameIndex>, shared_with: &[NameIndex]) -> Result<Vec<Name>, Refusal> {
        let all: Vec<NameIndex> = first.iter().chain(shared_with).copied().collect();
        let distinct: BTreeSet<NameIndex> = all.iter().copied().collect();
        if (first.is_none() && !shared_with.is_empty()) || distinct.len() != all.len() {
            return Err(Refusal::BadRequest(
                "an object of a sketch is shared by derivations of which none took it, or one twice".to_string(),
            ));
        }
        all.into_iter().map(|d| self.at(d)).collect()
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
        self.refuse_repeated(file)?;
        let points = file
            .points
            .iter()
            .map(|p| {
                let name = self.at(p.name)?;
                let place = match &p.place {
                    None => None,
                    Some(_) if !on_faces || p.copy.is_some() || p.instance.is_some() => {
                        return Err(Refusal::BadRequest(format!(
                            "{} has a place on Faces, but lies in no Surface Sketch or follows another point",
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
                    derivations: self.derivations(p.derivation, &p.shared_with)?,
                    place,
                    copy,
                    instance: p.instance.as_ref().map(|i| i.content(|n| self.at(n))).transpose()?,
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
                    name: self.at(e.name)?,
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
                        GeometryFile::Conic {
                            start,
                            end,
                            apex,
                            shoulder,
                        } => EntityGeometry::Conic(ConicEntity {
                            start: r(start)?,
                            end: r(end)?,
                            apex: r(apex)?,
                            shoulder: r(shoulder)?,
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
                    derivations: self.derivations(e.derivation, &e.shared_with)?,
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
                    instance: e.instance.as_ref().map(|i| i.content(|n| self.at(n))).transpose()?,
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
                    name: self.at(c.name)?,
                    constraint: constraint_of(&c.condition, |i| self.at(*i))?,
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
                let from_sketch = !d.own.is_empty();
                if d.sources.is_empty() != (boundary || d.held || from_sketch) || (boundary && d.held) {
                    return Err(Refusal::BadRequest(
                        "a derivation without sources, a boundary or a held derivation with sources, or a held boundary"
                            .to_string(),
                    ));
                }
                let is_offset = matches!(d.kind, DerivationKindFile::Offset { .. });
                if !is_offset && !(d.released.is_empty() && d.own.is_empty()) {
                    return Err(Refusal::BadRequest(
                        "a derivation other than an offset with entities of its sketch".to_string(),
                    ));
                }
                let given: BTreeSet<NameIndex> = d.own.iter().map(|source| source.entity).collect();
                if given.len() != d.own.len() || (from_sketch && d.held) {
                    return Err(Refusal::BadRequest(
                        "an offset of one entity of its sketch twice, or a held one".to_string(),
                    ));
                }
                let kind = match d.kind {
                    DerivationKindFile::Convert => DerivationKind::Convert,
                    DerivationKindFile::Offset {
                        distance,
                        away_from_areas,
                    } => {
                        let sides = match away_from_areas {
                            true => OffsetSides::AwayFromAreas,
                            false => OffsetSides::LeftOfOrder,
                        };
                        DerivationKind::offset(distance, sides)
                            .ok_or_else(|| Refusal::BadRequest(format!("an offset by {distance}")))?
                    }
                    DerivationKindFile::Intersection => DerivationKind::Intersection,
                    DerivationKindFile::Silhouette => DerivationKind::Silhouette,
                    DerivationKindFile::Plane => DerivationKind::Plane,
                    DerivationKindFile::Boundary => DerivationKind::Boundary,
                };
                Ok(ContentDerivation {
                    name: self.at(d.name)?,
                    kind,
                    sources: d.sources.iter().map(|r| self.reference(r)).collect::<Result<_, _>>()?,
                    construction: d.construction,
                    held: d.held,
                    own: d
                        .own
                        .iter()
                        .map(|source| {
                            Ok(OffsetSource {
                                entity: self.at(source.entity)?,
                                right: source.is_right(),
                            })
                        })
                        .collect::<Result<_, Refusal>>()?,
                    released: d
                        .released
                        .iter()
                        .map(|r| {
                            Ok(ReleasedEntity {
                                name: self.at(r.name)?,
                                place: r.place.map(|[x, y]| Vec3::new(x, y, 0.0)),
                            })
                        })
                        .collect::<Result<_, Refusal>>()?,
                })
            })
            .collect::<Result<_, Refusal>>()?;
        let patterns = file
            .patterns
            .iter()
            .map(|p| p.content(self.at(p.name)?, |n| self.at(n)))
            .collect::<Result<_, Refusal>>()?;
        let mut counters = counters(&file.counters)?;
        let mut entities: Vec<ContentEntity> = entities;
        spline_handles(&name, &derivatives, &mut points, &mut entities, &mut counters)?;
        let turns = kept_turns(file, &name)?;
        if !on_faces && turns != KeptTurns::Known(Turns::None) {
            return Err(Refusal::BadRequest(format!(
                "the sketch of {} goes around Faces, but lies on none",
                name.to_text()
            )));
        }
        let content = SketchContent {
            space,
            faces: on_faces.then_some(ContentFaces { turns }),
            counters,
            next_piece: file.next_piece.max(FIRST_NUMBER),
            derivations,
            points,
            entities,
            constraints,
            patterns,
        };
        Sketch::from_content(name, BasePlane::Top.frame(false), content)
            .map_err(|e| Refusal::BadRequest(format!("a sketch does not build: {e:?}")))
    }
}

/// Reads the objects of a form of the file by its table of names.
impl ReadObjects for &NameReader<'_> {
    type Reference = ReferenceFile;
    type Name = NameIndex;

    fn reference(&mut self, form: &ReferenceFile) -> Result<Reference, Refusal> {
        NameReader::reference(self, form)
    }

    fn piece(&mut self, form: &ReferenceFile) -> Result<Reference, Refusal> {
        NameReader::reference(self, form)
    }

    fn name(&mut self, form: &NameIndex) -> Result<Name, Refusal> {
        self.at(*form)
    }

    /// None: a file names the vertex wherever the Edge has one.
    fn first_vertex(&mut self, _: &ReferenceFile) -> Result<Option<Reference>, Refusal> {
        Ok(None)
    }

    fn placed_faces(
        &mut self,
        faces: &[ReferenceFile],
        origin: &SurfaceOrigin,
    ) -> Result<(Vec<Reference>, SurfacePlace), Refusal> {
        let no_place = || {
            Refusal::BadRequest(format!(
                "the origin {origin:?} lies at no place of {} Faces",
                faces.len()
            ))
        };
        let SurfaceOrigin::Place { face, uv, ranges } = *origin else {
            return Err(no_place());
        };
        if face as usize >= faces.len() {
            return Err(no_place());
        }
        let parameters = carried_parameters(uv, ranges).ok_or_else(no_place)?;
        let faces = faces.iter().map(|r| self.reference(r)).collect::<Result<_, _>>()?;
        Ok((faces, SurfacePlace { face, parameters }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pm_geometry::CurveEval;

    /// The name of the first of two edges a feature left with one name, told from the other by where it lay, with both
    /// boxes `by` along x.
    fn first_of_two(by: f64) -> Name {
        let numbered = |kind, number| Name::numbered(None, kind, number);
        let face = |role| Name::created(numbered(Token::Extrude, 1), role, vec![numbered(Token::Sketch, 1)]);
        let member = |at: f64| {
            let corner = Vec3::new(by + at, 0.0, 0.0);
            Box3::new(corner, corner + Vec3::new(1.0, 1.0, 1.0))
        };
        let alike = vec![Evidence::Around(Vec::new()); 2];
        let group = Arc::new(SplitGroup::ranked(alike, vec![member(0.0), member(5.0)]));
        let link = Link::new(
            LinkKind::Twin,
            numbered(Token::Extrude, 2),
            group.keys()[0].clone(),
            Some(group),
        );
        Name::linked(Name::edge(vec![face(Token::Start), face(Token::End)]), link)
    }

    #[test]
    fn a_name_comes_back_with_its_own_evidence_beside_an_equal_name_with_other_evidence() {
        let (was, is) = (first_of_two(0.0), first_of_two(30.0));
        assert_eq!(was, is, "the evidence is not part of the name");
        let mut table = NameWriter::default();
        let of_was = table.name(&was);
        let written = table.nodes.len();
        let of_is = table.name(&is);
        assert_eq!(
            table.nodes.len(),
            written + 1,
            "only the node with the link is another one"
        );
        // Made anew, a name with the same evidence is the same in the file.
        assert_eq!(table.name(&first_of_two(30.0)), of_is);
        let (nodes, groups) = table.finish();
        assert_eq!((nodes.len(), groups.len()), (written + 1, 2));
        let fonts = pm_font::NoFonts;
        let reader = NameReader::read(&nodes, &groups, &fonts).expect("a valid table");
        for (name, index) in [(&was, of_was), (&is, of_is)] {
            let back = reader.at(index).expect("a name of the table");
            assert_eq!(back, *name);
            let boxes = |name: &Name| match name.body() {
                NameBody::Linked { link, .. } => link.group().expect("a group").boxes().to_vec(),
                _ => panic!("a name with a link"),
            };
            assert_eq!(boxes(&back), boxes(name));
        }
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
