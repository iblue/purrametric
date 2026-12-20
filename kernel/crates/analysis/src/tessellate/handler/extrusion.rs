//! The handler of an extrusion: the step along the profile is that of the curvature of the profile seen along the
//! direction, along the direction there is none, and it has no lattice.
//!
//! A side and a triangle meet the quality as measured: the middle of a chord against the surface is the profile
//! against its own chord over what the side spans of it.

use pm_geometry::Surface;

use super::Handler;
use super::measured::Measure;
use crate::mesh::MeshQuality;
use crate::tessellate::{Corner, Meshed};

/// The handler of an extrusion.
#[derive(Clone)]
pub(crate) struct OnExtrusion(Measure);

impl OnExtrusion {
    /// The handler of `surface`.
    pub(crate) fn new(surface: &Surface) -> OnExtrusion {
        OnExtrusion(Measure::on(surface))
    }
}

impl Handler for OnExtrusion {
    fn side_error<M: Meshed>(&self, on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
        self.0.side(on, quality, a, b)
    }

    fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        self.0.triangle(on, quality, corners)
    }
}
