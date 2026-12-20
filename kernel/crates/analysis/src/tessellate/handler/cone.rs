//! The handler of a cone: the step about the axis is that of the radius of the parallel, along a generator there is
//! none, and it has no lattice; at the apex the triangles are the fan the rim gives.
//!
//! A side meets the quality if the middle of its chord lies within the chord of the cone and the normals at its ends
//! within the angle. A triangle whose sides do meets it by the foot of the centre of its facet: towards the apex a
//! facet between two generators is wider about the axis at its middle than the sagittas of its sides tell. The feet
//! are closed forms.

use pm_geometry::Cone;

use super::{Handler, closed_facet_meets, closed_side_error};
use crate::mesh::MeshQuality;
use crate::tessellate::{Corner, Meshed};

/// The handler of a cone whose distance is a distance near its half.
#[derive(Clone)]
pub(crate) struct OnCone(Cone);

impl OnCone {
    /// The handler of `cone`.
    ///
    /// # Preconditions
    /// The cone has a distance in closed form ([`AnalyticSurface::is_implicit`]).
    pub(crate) fn new(cone: &Cone) -> OnCone {
        OnCone(*cone)
    }
}

impl Handler for OnCone {
    fn side_error<M: Meshed>(&self, _on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
        closed_side_error(&self.0, quality, a, b)
    }

    fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        closed_facet_meets(&self.0, on, quality, corners)
    }
}
