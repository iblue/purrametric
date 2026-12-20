//! The handler of a cylinder: the step about the axis is that of its radius, along the axis there is none, and it has
//! no lattice: every side along a ruling lies on the surface, so the rim supplies every point, and the triangulation
//! in the chart of the steps is the strip from rim to rim.
//!
//! A side meets the quality if the middle of its chord lies within the chord of the cylinder (the sagitta of what it
//! spans about the axis) and the normals at its ends within the angle. A triangle whose sides do meets it by the foot
//! of the centre of its facet: a facet with a side that spans a step about the axis and its third corner a little way
//! along the axis is tilted against the cylinder. The feet are closed forms.

use pm_geometry::Cylinder;

use super::{Handler, closed_facet_meets, closed_side_error};
use crate::mesh::MeshQuality;
use crate::tessellate::{Corner, Meshed};

/// The handler of a cylinder.
#[derive(Clone)]
pub(crate) struct OnCylinder(Cylinder);

impl OnCylinder {
    /// The handler of `cylinder`.
    pub(crate) fn new(cylinder: &Cylinder) -> OnCylinder {
        OnCylinder(*cylinder)
    }
}

impl Handler for OnCylinder {
    fn side_error<M: Meshed>(&self, _on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
        closed_side_error(&self.0, quality, a, b)
    }

    fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
        closed_facet_meets(&self.0, on, quality, corners)
    }
}
