//! Resolved study parameters. Validation takes place once at the entrance to a solve.

use std::cmp::Ordering;

use pm_geometry::{Frame, Line};
use pm_numerics::{Vec3, compare_exact};
use pm_topology::{BodyId, FaceId};

/// What prevents the study from returning a single admissible solid.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Failure {
    /// The design domain or a mask is a sheet, or a mask names the source itself.
    Solid,
    /// A selected Face or circle does not belong to the design domain.
    ForeignFace,
    /// An axis is missing, a direction is zero or an angle is outside the physical range.
    Direction,
    /// Elasticity is not positive definite or a material property is invalid.
    Material,
    /// An offset, resolution, magnitude or bound is outside its domain.
    Quantity,
    /// The requested grid exceeds the element budget or cannot resolve a selected region.
    Resolution,
    /// The group actions cannot coexist on one grid.
    Shapes,
    /// Required material lies in a forbidden region, including images under a shape constraint.
    Conflict,
    /// A prescribed support is missing or cannot restrain rigid motion.
    Fixture,
    /// Loads are missing, have no free component or cannot be transferred to the selected Faces.
    Load,
    /// Normal force needs one plane.
    FlatFace,
    /// The selected moment axis is not circular.
    Circle,
    /// No connected load path could be found.
    Disconnected,
    /// The force residual did not converge.
    Equilibrium,
    /// Refinement exhausted its work budget before the stiffness and material changes settled.
    Convergence,
    /// No admissible design was found within the requested mass.
    Mass,
    /// The accepted stress would be exceeded.
    Stress,
    /// The accepted displacement would be exceeded.
    Displacement,
    /// Required material would have no path to the print bed.
    Unsupported,
    /// A selected material tool cannot be formed or combined with the subdivision Body.
    Region,
    /// The grid does not give one manifold subdivision surface.
    Surface,
}

/// The target cell volume or one of the automatic levels. The grid fits the bounds in whole intervals.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Resolution {
    /// The time budget bounds the address lattice. The adaptive solver selects the active cells.
    Adaptive,
    /// Index from coarse (zero) to ultra fine (four).
    Automatic(u32),
    /// Target volume in mm³.
    Volume(f64),
}

/// Young's moduli and shear moduli in MPa. Axes of an orthotropic material rotate with the material.
/// Reciprocal Poisson ratios follow from symmetry of the compliance matrix.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Elasticity {
    /// A homogeneous material independent of direction.
    Isotropic {
        /// Young's modulus.
        young: f64,
        /// Poisson ratio.
        poisson: f64,
    },
    /// Principal axes X (bead), Y (transverse) and Z (build).
    Orthotropic {
        /// Layer normal.
        build: Vec3,
        /// Bead direction projected into the layer.
        bead: Vec3,
        /// Eₓ, Eᵧ, E_z.
        young: Vec3,
        /// ν_xy, ν_yz, ν_zx. The first subscript is the applied stress direction.
        poisson: Vec3,
        /// G_xy, G_yz, G_zx.
        shear: Vec3,
    },
}

/// Mechanical properties in engineering units. A study uses one homogeneous material.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    /// Mass density in kg/m³.
    pub density: f64,
    /// Ultimate tensile strength in MPa.
    pub strength: f64,
    /// Small-strain elastic law.
    pub elasticity: Elasticity,
}

/// One material restriction. The union of the selected regions is taken within the source.
#[derive(Clone, Debug, PartialEq)]
pub enum Region {
    /// The part inside another solid.
    Body(BodyId),
    /// Material within an offset (mm) of the bounded Faces, including their rims.
    Faces(Vec<FaceId>, f64),
}

/// A restriction on the geometry of the design. Directions need not have unit length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    /// The plane normal to the frame's Z direction.
    Mirror(Frame),
    /// A complete number of identical sectors about the line.
    Rotation(Line, u32),
    /// A single section across the full depth.
    Extrude(Vec3),
    /// Build direction away from the bed and maximum inclination from vertical in radians.
    Print(Vec3, f64),
}

/// One load shared by its Faces. All loads act simultaneously.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Action {
    /// Total force in N, shared in proportion to surface area.
    Force(Vec3),
    /// Signed force along the outward normal of a planar Face, in N.
    Normal(f64),
    /// Positive inward, in MPa.
    Pressure(f64),
    /// Pure couple in N mm.
    Torque(Vec3),
}

/// An upper bound. Repeated bounds are simultaneous.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Limit {
    /// Mass in kg.
    Mass(f64),
    /// Fraction of the original mass.
    MassFraction(f64),
    /// Von Mises equivalent stress in MPa.
    Stress(f64),
    /// Stress as a fraction of the material's ultimate tensile strength.
    StrengthFraction(f64),
    /// Length of the displacement vector in mm.
    Displacement(f64),
}

impl Limit {
    /// Whether the bound applies to the elastic response instead of the mass.
    pub(crate) fn of_response(&self) -> bool {
        match self {
            Self::Mass(_) | Self::MassFraction(_) => false,
            Self::Stress(_) | Self::StrengthFraction(_) | Self::Displacement(_) => true,
        }
    }
}

/// A study resolved against a single World. The caller establishes the validity of the IDs.
/// The solver checks ownership, all values and compatibility before use.
#[derive(Clone, Debug, PartialEq)]
pub struct Study {
    /// The design domain.
    pub source: BodyId,
    /// Cell sizing.
    pub resolution: Resolution,
    /// Work budget in seconds of a reference processor, or automatic sizing from the grid.
    /// The steps of a run follow from it alone, however fast the machine is.
    pub time_seconds: Option<u32>,
    /// Allowed compliance increase in percent during cage reduction.
    pub stiffness_loss: f64,
    /// Filter length in mm. Absent for a length scaled to the stock and grid.
    pub minimum_feature: Option<f64>,
    /// Elastic properties and mass data.
    pub material: Material,
    /// Material that must stay.
    pub retain: Vec<Region>,
    /// Material that must be absent.
    pub exclude: Vec<Region>,
    /// Shape restrictions.
    pub shapes: Vec<Shape>,
    /// Faces with all three displacements fixed.
    pub fixed: Vec<FaceId>,
    /// External loads.
    pub loads: Vec<(Vec<FaceId>, Action)>,
    /// Simultaneous upper bounds.
    pub limits: Vec<Limit>,
}

/// The sign of a user-supplied physical property, before any measurement.
pub(crate) fn positive(value: f64) -> bool {
    value.is_finite() && compare_exact(value, 0.0, "domain of a supplied property") == Ordering::Greater
}
