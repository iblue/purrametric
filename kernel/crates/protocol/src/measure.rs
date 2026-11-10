//! What a part measures: the answers to the measuring requests of the tools of the UI's Evaluate tab.
//!
//! Lengths are millimetres. A mass has the unit the density was given in: the request names a density as a mass per
//! cubic millimetre in a unit of the UI's choice, and every mass and every moment of inertia of the answer comes in
//! that unit of mass (times mm² for a moment).

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::name::NameId;

/// The mass properties of bodies of a part taken together, the answer to
/// [`crate::RequestBody::MassProperties`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct MassPropertiesView {
    /// The bodies measured, in the order of the state: those asked for, or every body of the part.
    pub bodies: Vec<NameId>,
    /// The density the masses are computed with, as the request gave it: a mass per mm³.
    pub density: f64,
    /// The area of the faces of all measured bodies, solids and sheets, in mm².
    pub area: f64,
    /// What the solids among the bodies weigh, taken together; none if there is no solid among them: a sheet bounds
    /// no material and has an area only.
    pub solids: Option<SolidPropertiesView>,
}

/// The volume, the mass and the moments of inertia of solids taken together.
///
/// Every tensor of inertia is given by its three moments and its three products. A moment is that about an axis:
/// xx = ∫ (y² + z²) dm, and so on. A product is the integral of the two coordinates, xy = ∫ x y dm, positive as
/// written; the tensor of physics has it negated beside its diagonal.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SolidPropertiesView {
    /// The volume, in mm³. Solids that overlap count twice where they do.
    pub volume: f64,
    /// The mass: the density times the volume.
    pub mass: f64,
    /// The centre of mass, in world coordinates.
    pub center: [f64; 3],
    /// The principal moments of inertia at the centre of mass, in ascending order, in mass · mm².
    pub principal_moments: [f64; 3],
    /// The principal axes of inertia, unit vectors in world coordinates, in the order of their moments; right-handed.
    /// Where two moments are equal, every axis in their plane is principal, and these are two of them.
    pub principal_axes: [[f64; 3]; 3],
    /// The moments of inertia at the centre of mass about axes along those of the world: xx, yy, zz, in mass · mm².
    pub center_moments: [f64; 3],
    /// The products of inertia at the centre of mass along the axes of the world: xy, yz, zx, in mass · mm².
    pub center_products: [f64; 3],
    /// The moments of inertia about the axes of the world through its origin: xx, yy, zz, in mass · mm².
    pub origin_moments: [f64; 3],
    /// The products of inertia at the origin of the world: xy, yz, zx, in mass · mm².
    pub origin_products: [f64; 3],
}
