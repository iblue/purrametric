//! Editable analysis choices shared by the wire and the file, and results displayed by the UI.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::NameId;
use crate::feature::{AxisChoice, PlaneChoice};

/// Control cages available to edit on an optimization. The main cage is always present.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct OptimizationCagesView {
    /// Whether a second cage controls the thickness.
    pub thickness: bool,
    /// Whether the user has replaced the generated shape with an edited one.
    pub edited: bool,
}

/// One solid, one static load case and a maximum stiffness objective.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId, N = NameId))]
pub struct OptimizationSpec<R = NameId, N = NameId> {
    /// Store the inputs in the feature tree without running the solver or producing a Body.
    #[serde(default)]
    pub deferred: bool,
    /// Design domain. Absent in an incomplete setup awaiting a pick.
    pub source: Option<R>,
    /// Adaptive mesh or an existing definition with a prescribed lattice.
    #[serde(default)]
    pub resolution: VoxelResolution,
    /// Work budget in seconds of a reference processor, or automatic sizing from the grid.
    #[serde(default)]
    pub time_seconds: Option<u32>,
    /// Allowed compliance increase in percent during cage reduction.
    #[serde(default = "default_stiffness_loss")]
    pub stiffness_loss: f64,
    /// Filter length in mm. Absent for a length scaled to the stock and grid.
    #[serde(default)]
    pub minimum_feature: Option<f64>,
    /// Read an earlier load offset as an ordinary keep-in region on import.
    #[serde(default, skip_serializing, rename = "loadSkin")]
    #[ts(skip)]
    pub legacy_load_offset: f64,
    /// Mass density in kg/m³.
    pub density: f64,
    /// Ultimate tensile strength in MPa.
    pub strength: f64,
    /// Elastic properties and their axes.
    pub elasticity: ElasticitySpec,
    /// Keep-in and keep-out volumes.
    pub regions: Vec<MaterialRegionSpec<R>>,
    /// Symmetries and manufacturing constraints.
    pub shapes: Vec<ShapeConstraintSpec<R, N>>,
    /// Groups of fixed Faces of the design domain.
    pub fixtures: Vec<Vec<R>>,
    /// Loads on Faces of the design domain.
    pub loads: Vec<LoadSpec<R>>,
    /// Simultaneous upper bounds.
    pub limits: Vec<OptimizationLimit>,
}

/// Older studies use the three percent initial allowance for smoothing.
fn default_stiffness_loss() -> f64 {
    3.0
}

/// Adaptive refinement and the two sampling modes of older parts.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all_fields = "camelCase",
    rename_all = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum VoxelResolution {
    /// Refine on demand within the computing budget.
    #[default]
    Adaptive,
    /// From coarse (zero) to ultra fine (four).
    Automatic {
        /// Slider position.
        level: u32,
    },
    /// Prescribed target.
    Manual {
        /// Volume in mm³.
        volume: f64,
    },
}

/// Elastic properties. The bead is projected onto the plane normal to the build direction.
/// For orthotropy, X follows the bead and Z follows the build direction.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all_fields = "camelCase",
    rename_all = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum ElasticitySpec {
    /// The same law in every direction.
    Isotropic {
        /// Young's modulus in MPa.
        young: f64,
        /// Poisson's ratio.
        poisson: f64,
    },
    /// Principal properties in the material axes.
    Orthotropic {
        /// Build direction in World coordinates.
        build: [f64; 3],
        /// In-layer reference direction.
        bead: [f64; 3],
        /// Young's moduli in MPa along X, Y, Z.
        young: [f64; 3],
        /// Poisson ratios xy, yz, zx.
        poisson: [f64; 3],
        /// Shear moduli in MPa in xy, yz, zx.
        shear: [f64; 3],
    },
}

/// A volume required or excluded in the source.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all_fields = "camelCase",
    rename_all = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum MaterialRegionSpec<R = NameId> {
    /// A set of solid masks.
    Bodies {
        /// True to retain material.
        keep: bool,
        /// The other Bodies.
        bodies: Vec<R>,
    },
    /// A band along selected trimmed Faces.
    Faces {
        /// True to retain material.
        keep: bool,
        /// The Faces.
        faces: Vec<R>,
        /// The thickness of the band in mm.
        offset: f64,
    },
}

/// Direction of manufacture.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all_fields = "camelCase",
    rename_all = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId, N = NameId))]
pub enum ManufacturingDirection<R = NameId, N = NameId> {
    /// A vector in model coordinates.
    Vector {
        /// Direction, any nonzero length.
        vector: [f64; 3],
    },
    /// A model axis or plane normal.
    Axis {
        /// The reference.
        axis: AxisChoice<R, N>,
        /// Whether to reverse the direction.
        flip: bool,
    },
}

/// One geometric restriction on the generated Body.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all_fields = "camelCase",
    rename_all = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId, N = NameId))]
pub enum ShapeConstraintSpec<R = NameId, N = NameId> {
    /// Reflection about a plane.
    Mirror {
        /// The symmetry plane.
        plane: PlaneChoice<R>,
    },
    /// Equal angular sectors about an axis.
    Rotation {
        /// A line through the centre of rotation.
        axis: AxisChoice<R, N>,
        /// Number of repeats in a full turn.
        count: u32,
    },
    /// Constant cross section.
    Extrude {
        /// The extrusion direction.
        direction: ManufacturingDirection<R, N>,
    },
    /// Layer-by-layer construction.
    Print {
        /// The build direction away from the bed.
        direction: ManufacturingDirection<R, N>,
        /// Maximum angle from vertical in radians.
        overhang: f64,
    },
}

/// A load and its selected Faces. Magnitude includes the unit and sign.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export, concrete(R = NameId))]
pub struct LoadSpec<R = NameId> {
    /// The Faces carrying the load.
    pub faces: Vec<R>,
    /// Type of load and orientation.
    pub loading: LoadingSpec<R>,
    /// Total force, pressure or torque.
    pub magnitude: EngineeringValue,
}

/// Force, pressure or torque.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all_fields = "camelCase",
    rename_all = "camelCase",
    deny_unknown_fields
)]
#[ts(export, concrete(R = NameId))]
pub enum LoadingSpec<R = NameId> {
    /// Force along the vector.
    Force {
        /// Direction in model axes.
        vector: [f64; 3],
    },
    /// Force along the outward normal of a planar Face.
    Normal,
    /// Inward normal pressure.
    Pressure,
    /// Torque along the vector.
    Torque {
        /// Right-hand direction in model axes.
        vector: [f64; 3],
    },
    /// Torque along the axis of a model circle.
    Circle {
        /// A circular Edge of the source. Absent only in drafts awaiting a pick.
        edge: Option<R>,
    },
}

/// The unit is retained so a feature can be edited in the units entered.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct EngineeringValue {
    /// Signed value as entered.
    pub value: f64,
    /// Unit of the value.
    pub unit: EngineeringUnit,
}

/// Standard units for loads and optimization limits.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum EngineeringUnit {
    /// N.
    Newton,
    /// kN.
    Kilonewton,
    /// lbf.
    PoundForce,
    /// Pa.
    Pascal,
    /// kPa.
    Kilopascal,
    /// MPa, equivalent to N/mm².
    Megapascal,
    /// bar.
    Bar,
    /// lbf/in².
    Psi,
    /// Thousands of lbf/in².
    Ksi,
    /// N m.
    NewtonMetre,
    /// N mm.
    NewtonMillimetre,
    /// lbf ft.
    PoundFoot,
    /// lbf in.
    PoundInch,
    /// kg.
    Kilogram,
    /// g.
    Gram,
    /// lb.
    Pound,
    /// oz.
    Ounce,
    /// mm.
    Millimetre,
    /// cm.
    Centimetre,
    /// m.
    Metre,
    /// in.
    Inch,
    /// Hundredths of the corresponding reference value.
    Percent,
}

/// One upper bound. Percentages apply to source mass and ultimate tensile strength respectively.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(
    tag = "type",
    rename_all_fields = "camelCase",
    rename_all = "camelCase",
    deny_unknown_fields
)]
#[ts(export)]
pub enum OptimizationLimit {
    /// Mass in physical units or percent.
    Mass {
        /// Upper bound.
        maximum: EngineeringValue,
    },
    /// Equivalent stress in physical units or percent.
    Stress {
        /// Upper bound.
        maximum: EngineeringValue,
    },
    /// Displacement magnitude.
    Displacement {
        /// Upper bound.
        maximum: EngineeringValue,
    },
}

/// Measurements of one equilibrium solve. The mass is the integrated element mass.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct OptimizationProgress {
    /// Completed equilibrium solves, starting at one.
    pub iteration: u32,
    /// Estimated number of solves.
    pub total: u32,
    /// Linear iterations for this step.
    pub rounds: u32,
    /// Occupied elements.
    pub cells: u32,
    /// Parent elements split after this equilibrium.
    pub splits: u32,
    /// Sibling groups merged after this equilibrium.
    pub merges: u32,
    /// Work in N mm.
    pub compliance: f64,
    /// Original mass in kg.
    pub original_mass: f64,
    /// Current mass in kg.
    pub mass: f64,
    /// Peak equivalent stress in MPa.
    pub stress: f64,
    /// Maximum displacement in mm.
    pub displacement: f64,
    /// Whether surface construction can begin.
    pub done: bool,
}

/// Results kept with the feature after successful regeneration.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct OptimizationReportView {
    /// Name of the added solid.
    pub body: NameId,
    /// Measured mass of that solid in kg.
    pub mass: f64,
    /// Control points across the editable nets.
    pub control_points: u32,
    /// Measured volume in mm³.
    pub volume: f64,
    /// End of the density phase in the history, absent on a cage edit.
    pub density_iteration: Option<u32>,
    /// Volume-weighted 99.9th percentile of element stresses in MPa.
    pub stress_999: f64,
    /// Total clamped surface area in mm².
    pub fixture_area: f64,
    /// Area-weighted 98th percentile of positive normal traction in MPa.
    pub fixture_pull: f64,
    /// Maximum displacement at a load application node in mm.
    pub load_displacement: f64,
    /// The accepted iteration.
    pub best: OptimizationProgress,
    /// All iterations, in order.
    pub history: Vec<OptimizationProgress>,
    /// Intervals along each of the three grid directions.
    pub dimensions: [u32; 3],
}

/// Work that the next incremental request will perform.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum OptimizationStage {
    /// Distribute material on the adaptive mesh.
    Layout,
    /// Sharpen and refine the density field.
    Sharpen,
    /// Fit a smooth subdivision surface to the layout.
    Fit,
    /// Intersect the cage with stock and prescribed regions.
    Trim,
    /// Adjust the material budget against response limits.
    Size,
    /// Measure the response on the finished solid.
    Verify,
    /// Publish the final Body and analysis.
    Build,
}

/// A transient control net. Edges address the positions in the same reply.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct OptimizationNet {
    /// Points in model coordinates, in control order.
    pub points: Vec<[f64; 3]>,
    /// Endpoints of every control edge.
    pub edges: Vec<[u32; 2]>,
}

/// Side of the design space that a section through the elements is normal to.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum ElementSide {
    /// Gives the largest section.
    Shortest,
    /// The side between the other two.
    Middle,
    /// Gives the smallest section.
    Longest,
}

/// Where to cut the mesh of a running optimization for display.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
#[ts(export)]
pub struct ElementSection {
    /// The normal of the plane.
    pub side: ElementSide,
    /// Share of that side in front of the plane, from zero to one.
    pub position: f64,
}

/// The finite elements of one size in a running optimization.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ElementSizeView {
    /// Longest side of an undivided element in mm.
    pub size: f64,
    /// Elements of this size in the whole mesh.
    pub count: u32,
    /// One tile for each element that the section meets and that is at least half full.
    pub solid: crate::interference::RegionMeshView,
    /// One tile for each emptier element that the section meets.
    pub void: crate::interference::RegionMeshView,
}

/// Role of a study marker. Styling belongs to the viewer.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum OptimizationMark {
    /// Mirror plane.
    Symmetry,
    /// Centre of a rotational pattern.
    Axis,
    /// One repeat.
    Sector,
    /// Manufacturing direction.
    Direction,
    /// Print bed and limiting angle.
    Bed,
    /// Through-layer material axis.
    Build,
    /// In-plane material axis.
    Bead,
    /// Fixed Face.
    Fixed,
    /// Force, pressure or moment.
    Load,
}

/// One preview polyline.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct OptimizationLine {
    /// How to draw the line.
    pub mark: OptimizationMark,
    /// The line's vertices in World coordinates.
    pub points: Vec<[f64; 3]>,
}

/// A study diagram and fitted grid, before the first solve.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct OptimizationGuidesView {
    /// Spacing before fitting whole intervals.
    pub pitch: f64,
    /// Suggested filter length for this stock and grid in mm.
    pub suggested_radius: f64,
    /// Smallest feature in mm that the computing time resolves in a free volume. A smaller
    /// request is raised to it.
    pub least_feature: Option<f64>,
    /// Number of cells in each direction.
    pub dimensions: [u32; 3],
    /// Axis markers and load symbols.
    pub lines: Vec<OptimizationLine>,
}
