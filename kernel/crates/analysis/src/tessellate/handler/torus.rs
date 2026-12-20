//! The handler of a ring torus: the step about the tube is that of its minor radius, the step about the axis that of
//! the curvature of the parallel as the surface sees it, |cos v| / (R + r·cos v), which vanishes on the two circles on
//! top of and below the tube. Its lattice is circles of the tube.
//!
//! A side meets the quality if the middle of its chord lies within the chord of the torus and the normals at its ends
//! within the angle. A triangle whose sides do meets it by the foot of the centre of its facet: a chord of a circle
//! about the axis on top of or below the tube cuts inside it, and the triangle on it lies over the flank of the tube,
//! where the normal has turned away though it is the same at both ends of the chord. The feet are closed forms. A
//! torus whose distance is no distance near the whole of it (the major radius not above the minor) is measured
//! instead.

use pm_geometry::Torus;
use pm_numerics::{cos, part_bounds, smallest_exact};

use super::{Handler, closed_facet_meets, closed_side_error};
use crate::mesh::MeshQuality;
use crate::tessellate::lattice::{ROW_HEIGHT, Rows};
use crate::tessellate::lay::{Lay, lattice_step_for};
use crate::tessellate::{Corner, Meshed};

/// The places about the tube at which the step about the axis is taken for the distance of the rows: the step varies
/// with the place about the tube, and the rows, circles of the tube, are as far apart as its least value allows.
/// 32 pieces put a place every 11° of a whole tube, between which the step changes by a few percent. Depends on
/// nothing else.
const TUBE_PROBES: usize = 32;

/// The handler of a ring torus.
#[derive(Clone)]
pub(crate) struct OnTorus(Torus);

impl OnTorus {
    /// The handler of `torus`.
    ///
    /// # Preconditions
    /// The torus has a distance in closed form ([`AnalyticSurface::is_implicit`]).
    pub(crate) fn new(torus: &Torus) -> OnTorus {
        OnTorus(*torus)
    }
}

impl Handler for OnTorus {
    fn side_error<M: Meshed>(&self, _on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
        closed_side_error(&self.0, quality, a, b)
    }

    fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        closed_facet_meets(&self.0, on, quality, corners)
    }

    fn rows(&self, lay: &Lay, quality: MeshQuality) -> Option<Rows> {
        let (major, minor) = (self.0.major(), self.0.minor());
        let region = lay.region();
        // Per place about the tube the distance in u of two rows: the lattice step of the curvature about the axis
        // there over the radius of the parallel. Where the curvature vanishes there is none.
        let rows_apart = part_bounds(region.min.y, region.max.y, TUBE_PROBES).filter_map(|v| {
            let parallel = major + minor * cos(v);
            let step = lattice_step_for(cos(v).abs() / parallel, quality)?;
            Some(step / parallel)
        });
        let between_rows = smallest_exact(
            rows_apart,
            f64::INFINITY,
            "distances the quality allows, the smallest of which holds; a tie changes nothing",
        );
        if !between_rows.is_finite() {
            return None;
        }
        let between_points = lattice_step_for(1.0 / minor, quality)? / minor;
        Rows::evenly(1, region, ROW_HEIGHT * between_rows, move |_| Some(between_points))
    }
}
