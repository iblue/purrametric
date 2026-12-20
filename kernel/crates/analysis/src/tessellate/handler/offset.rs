//! The handler of an offset: its steps are those of its own curvatures, which are those of its base at the distance of
//! the offset. Where its base has a distance in closed form, so has the offset: the distance from the base less the
//! distance of the offset, with the same gradient. Otherwise it is measured. Its lattice is that of its base: the
//! rows by the scales of the offset where the base has a lattice.

use pm_geometry::{OffsetSurface, Surface};
use pm_numerics::Vec3;

use super::measured::Measure;
use super::{Foot, Handler, chord_middle, error_of_side, facet_centre, facet_meets, rows_by_scales};
use crate::mesh::MeshQuality;
use crate::tessellate::lattice::Rows;
use crate::tessellate::lay::Lay;
use crate::tessellate::{Corner, Meshed};

/// The handler of an offset.
#[derive(Clone)]
pub(crate) struct OnOffset {
    base: Surface,
    distance: f64,
    measure: Measure,
}

impl OnOffset {
    /// The handler of `surface`, which is `offset`.
    pub(crate) fn new(surface: &Surface, offset: &OffsetSurface) -> OnOffset {
        OnOffset {
            base: offset.base().clone(),
            distance: offset.distance(),
            measure: Measure::on(surface),
        }
    }

    /// The foot of the point `p` of the mesh of `on` on the offset, where its base has a distance in closed form: the
    /// distance from the base less the distance of the offset, and the gradient of the former.
    fn foot<M: Meshed>(&self, on: &M, p: Vec3) -> Option<Foot> {
        let base = self.base.implicit()?;
        let (distance, gradient) = base.signed_distance(p);
        Some(Foot {
            distance: (distance - self.distance).abs(),
            normal: on.turned(gradient),
        })
    }
}

impl Handler for OnOffset {
    fn side_error<M: Meshed>(&self, on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
        match self.foot(on, chord_middle(a, b)) {
            Some(foot) => error_of_side(foot.distance, quality, a, b),
            None => self.measure.side(on, quality, a, b),
        }
    }

    fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        match self.foot(on, facet_centre(corners)) {
            Some(foot) => facet_meets(on, foot, quality, corners),
            None => self.measure.triangle(on, quality, corners),
        }
    }

    fn rows(&self, lay: &Lay, quality: MeshQuality) -> Option<Rows> {
        super::has_lattice(&self.base)
            .then(|| rows_by_scales(lay, quality))
            .flatten()
    }
}
