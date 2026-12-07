//! The geometry of other features as an operation sees it: values and one trait, no topology.

use pm_numerics::Vec3;

/// What an operation may ask of the model around the cage, through the layer that knows it.
///
/// An operation that needs geometry of other features (Pull onto Faces and Bodies, for instance) asks for it here. The
/// cage does not remember the geometry: an operation stores positions only.
pub trait GeometrySource {
    /// The point of the targets nearest to `point`, and the normal of the target there; empty if there is no target.
    ///
    /// # Parameters
    /// - `point`: the place to measure from, in model space.
    ///
    /// # Returns
    /// The nearest point and the unit normal of the target at it.
    fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)>;
}

/// The source without geometry: there is no target, so every question is answered with nothing.
///
/// # Examples
/// ```
/// use pm_numerics::Vec3;
/// use pm_subd::{GeometrySource, NoGeometry};
///
/// assert_eq!(NoGeometry.nearest(Vec3::X), None);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NoGeometry;

impl GeometrySource for NoGeometry {
    fn nearest(&self, _point: Vec3) -> Option<(Vec3, Vec3)> {
        None
    }
}
