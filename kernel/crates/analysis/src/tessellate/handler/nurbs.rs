//! The handler of a NURBS surface. Its steps are those of the largest curvatures along its parameter lines, an
//! estimate where they are no lines of curvature; the measured quality is the judge. It has no lattice: its curvature
//! varies over a face, and a lattice by its largest value puts more points than the refinement alone.

use pm_geometry::Surface;

use super::Handler;
use super::measured::Measure;
use crate::mesh::MeshQuality;
use crate::tessellate::{Corner, Meshed};

/// The handler of a NURBS surface.
#[derive(Clone)]
pub(crate) struct OnNurbs(Measure);

impl OnNurbs {
    /// The handler of `surface`.
    pub(crate) fn new(surface: &Surface) -> OnNurbs {
        OnNurbs(Measure::on(surface))
    }
}

impl Handler for OnNurbs {
    fn side_error<M: Meshed>(&self, on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
        self.0.side(on, quality, a, b)
    }

    fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        self.0.triangle(on, quality, corners)
    }
}
