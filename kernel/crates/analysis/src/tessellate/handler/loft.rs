//! The handler of a loft, with or without guides. Its steps are those of the largest curvatures along its parameter
//! lines, an estimate; the measured quality is the judge. It has no lattice: its curvature varies over a face, and a
//! lattice by its largest value puts more points than the refinement alone.

use pm_geometry::Surface;

use super::Handler;
use super::measured::Measure;
use crate::mesh::MeshQuality;
use crate::tessellate::{Corner, Meshed};

/// The handler of a loft, with or without guides.
#[derive(Clone)]
pub(crate) struct OnLoft(Measure);

impl OnLoft {
    /// The handler of `surface`.
    pub(crate) fn new(surface: &Surface) -> OnLoft {
        OnLoft(Measure::on(surface))
    }
}

impl Handler for OnLoft {
    fn side_error<M: Meshed>(&self, on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
        self.0.side(on, quality, a, b)
    }

    fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        self.0.triangle(on, quality, corners)
    }
}
