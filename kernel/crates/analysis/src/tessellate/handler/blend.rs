//! The handler of a blend: the step about a cross section is that of its radius, the step along the guide that of the
//! curvature along it, none along a straight guide, where the triangles run from rim to rim. Both are taken from the
//! largest curvatures along the parameter lines; the measured quality is the judge. It has no lattice: where a blend
//! passes a hole or a corner its curvature is far larger than along the rest of it, and a lattice by its largest
//! value puts many times the points of the refinement alone.

use pm_geometry::Surface;

use super::Handler;
use super::measured::Measure;
use crate::mesh::MeshQuality;
use crate::tessellate::{Corner, Meshed};

/// The handler of a blend.
#[derive(Clone)]
pub(crate) struct OnBlend(Measure);

impl OnBlend {
    /// The handler of `surface`.
    pub(crate) fn new(surface: &Surface) -> OnBlend {
        OnBlend(Measure::on(surface))
    }
}

impl Handler for OnBlend {
    fn side_error<M: Meshed>(&self, on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
        self.0.side(on, quality, a, b)
    }

    fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        self.0.triangle(on, quality, corners)
    }
}
