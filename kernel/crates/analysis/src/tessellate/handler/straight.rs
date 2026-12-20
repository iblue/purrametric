//! The handler of a surface that runs straight on beside a box of its base: inside the box its steps are those of its
//! base, along the continuation beside it there is none. Both follow from the largest curvatures along its parameter
//! lines; the measured quality is the judge. Its lattice is that of its base: the rows by its scales where the base
//! has a lattice.

use pm_geometry::{StraightSurface, Surface};

use super::measured::Measure;
use super::{Handler, rows_by_scales};
use crate::mesh::MeshQuality;
use crate::tessellate::lattice::Rows;
use crate::tessellate::lay::Lay;
use crate::tessellate::{Corner, Meshed};

/// The handler of a surface that runs straight on beside its base.
#[derive(Clone)]
pub(crate) struct OnStraight {
    base: Surface,
    measure: Measure,
}

impl OnStraight {
    /// The handler of `surface`, which is `straight`.
    pub(crate) fn new(surface: &Surface, straight: &StraightSurface) -> OnStraight {
        OnStraight {
            base: straight.base().clone(),
            measure: Measure::on(surface),
        }
    }
}

impl Handler for OnStraight {
    fn side_error<M: Meshed>(&self, on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
        self.measure.side(on, quality, a, b)
    }

    fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        self.measure.triangle(on, quality, corners)
    }

    fn rows(&self, lay: &Lay, quality: MeshQuality) -> Option<Rows> {
        super::has_lattice(&self.base)
            .then(|| rows_by_scales(lay, quality))
            .flatten()
    }
}
