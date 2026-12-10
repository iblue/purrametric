//! The images of curves moved along a direction onto a plane, one rule for whoever reads curves over a plane along a
//! direction ([`crate::GeometricAlgorithmsCurve::image_along`]): the exact image where the curve has one (a line, a
//! conic whose plane the direction leaves, a NURBS curve with a provably regular image), else the image of its fit in
//! space, with its ends held as the spine of a sweep holds them, so that the images of the curves of a chain meet as
//! the curves do.

use std::sync::Arc;

use pm_geometry::{Curve, Plane};
use pm_numerics::Vec3;

use crate::create::{FitEnds, fitted_curve};
use crate::result::IntersectionError;

/// The image of a curve over a range moved along a direction onto a plane, with the map of its parameter.
///
/// Invariant: for t in the range the image was taken over, `curve` at [`CurveImage::at`] of t lies within
/// `deviation` of the image of the point of the curve at t; scale > 0, so that the map keeps the order of
/// parameters; `deviation` is 0 for an exact image. Established by [`crate::GeometricAlgorithmsCurve::image_along`].
#[derive(Clone, Debug)]
pub struct CurveImage {
    /// The image, a curve in the plane.
    pub curve: Curve,
    /// The factor of the map t′ = scale · t + shift from a parameter of the curve to one of the image.
    pub scale: f64,
    /// The shift of that map.
    pub shift: f64,
    /// How far the image lies at most from the image of the curve: 0 for an exact image, the deviation of the fit
    /// otherwise.
    pub deviation: f64,
}

impl CurveImage {
    /// The parameter of the image at the parameter `t` of the curve.
    ///
    /// # Cost
    /// O(1).
    pub fn at(&self, t: f64) -> f64 {
        self.scale * t + self.shift
    }

    /// The parameter of the curve at the parameter `u` of the image: the inverse of [`CurveImage::at`].
    ///
    /// # Cost
    /// O(1).
    pub fn source(&self, u: f64) -> f64 {
        (u - self.shift) / self.scale
    }
}

/// See [`crate::GeometricAlgorithmsCurve::image_along`].
pub(crate) fn image_along(
    curve: &Curve,
    t0: f64,
    t1: f64,
    direction: Vec3,
    plane: &Plane,
) -> Result<Option<CurveImage>, IntersectionError> {
    if let Some((image, scale, shift)) = curve.projected_along(direction, plane) {
        return Ok(Some(CurveImage {
            curve: image,
            scale,
            shift,
            deviation: 0.0,
        }));
    }
    let (fit, deviation) = fitted_curve(curve, t0, t1, FitEnds::Held)?;
    Ok(Curve::Nurbs(Arc::new(fit))
        .projected_along(direction, plane)
        .map(|(image, scale, shift)| CurveImage {
            curve: image,
            scale,
            shift,
            deviation,
        }))
}
