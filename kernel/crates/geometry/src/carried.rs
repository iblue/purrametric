//! Parameters of a Surface carried to the Surface that replaces it, e.g. when a feature upstream changes a radius and
//! the Face that held a point gets a new Surface: the point is to stay where it was on the Face, as far as the
//! parameters tell.
//!
//! **Rule.** Along a direction in which the Surface measures its parameter by the geometry (the angle and the height
//! of a cylinder, a cone, a sphere or a torus, a periodic direction of any Surface), the parameter keeps its value.
//! Along a direction in which the parameter is that of the data of the Surface over a bounded range (the knots of a
//! NURBS Surface, the range of a curve an extrusion or a sweep is built on, the data of a blend:
//! [`SurfaceEval::defined_region`]), it keeps its share of that range, because the data are refitted with the Surface
//! and keep their share. A direction bounded on the old Surface and measured on the new one, or the other way round,
//! keeps the value: there is no second range to take a share of.
//!
//! **Contract.** The rule holds where the parameters of a Surface follow the geometry it is built on, so that the same
//! parameters denote the same place on the Face after the change. Every Surface that an operation rebuilds from its
//! input keeps that contract: the cylinder and the cone of a circle take the frame of the circle (the angle from its x
//! axis, the height over its plane), the plane of a straight edge lies at the middle of the edge with its axes along
//! the edge and the ruling, a blend runs u along its edge over the range of its data and v across its cross section,
//! and a fit spans its knots over the range of its data. A Surface is never reversed: a Face that turns over keeps its
//! Surface and its parameters and changes its facing.

use std::cmp::Ordering;

use pm_numerics::{Range, Vec2, compare_exact};

use crate::eval::SurfaceEval;
use crate::surface::Surface;

/// Parameters of a Surface in the form in which they are carried to the Surface that replaces it (module doc): the
/// parameters, and per direction the range of the data of the Surface in which they keep their share.
///
/// Invariant: a range is finite and wider than a point. Established by [`Surface::carried`].
///
/// # Cost
/// 64 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarriedParameters {
    /// The parameters (u, v) on the Surface they were taken on.
    pub uv: Vec2,
    /// Per direction (u, v): the range of the data of that Surface along it, in which the parameter keeps its share;
    /// none where it keeps its value.
    pub ranges: [Option<Range>; 2],
}

impl CarriedParameters {
    /// Parameters that keep their values along both directions, e.g. those of a Surface without data of its own.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::CarriedParameters;
    /// use pm_numerics::Vec2;
    ///
    /// let carried = CarriedParameters::values(Vec2::new(1.0, 2.0));
    /// assert_eq!(carried.ranges, [None, None]);
    /// ```
    pub fn values(uv: Vec2) -> CarriedParameters {
        CarriedParameters {
            uv,
            ranges: [None, None],
        }
    }
}

impl Surface {
    /// The parameters `uv` of the Surface in the form in which they are carried to a Surface that replaces it (module
    /// doc).
    ///
    /// # Parameters
    /// - `uv`: the parameters.
    ///
    /// # Returns
    /// `uv` with, per direction that is not periodic and along which the Surface defines its parameters over a finite
    /// range of its data ([`SurfaceEval::defined_region`]), that range.
    ///
    /// # Preconditions
    /// `uv` is finite.
    ///
    /// # Cost
    /// One call of [`SurfaceEval::defined_region`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Frame, Surface};
    /// use pm_numerics::Vec2;
    ///
    /// let cylinder = Surface::Cylinder(Cylinder::new(Frame::WORLD, 2.0));
    /// assert_eq!(cylinder.carried(Vec2::new(1.0, 3.0)).ranges, [None, None], "angle and height keep their values");
    /// ```
    pub fn carried(&self, uv: Vec2) -> CarriedParameters {
        assert!(uv.is_finite(), "carried parameters are finite, not {uv:?}");
        let Some(region) = self.defined_region() else {
            return CarriedParameters::values(uv);
        };
        let (pu, pv) = self.periods();
        let range = |periodic: bool, lo: f64, hi: f64| {
            let bounded = !periodic
                && lo.is_finite()
                && hi.is_finite()
                && compare_exact(
                    lo,
                    hi,
                    "the ends of the range of the data of a Surface, as it defines them",
                ) == Ordering::Less;
            bounded.then(|| Range::new(lo, hi))
        };
        CarriedParameters {
            uv,
            ranges: [
                range(pu.is_some(), region.min.x, region.max.x),
                range(pv.is_some(), region.min.y, region.max.y),
            ],
        }
    }

    /// The parameters on this Surface of parameters `carried` from the Surface it replaces (module doc): per direction
    /// the share of the range of the data where both Surfaces have one along it, the value otherwise.
    ///
    /// # Parameters
    /// - `carried`: the parameters as [`Surface::carried`] took them on the Surface this one replaces.
    ///
    /// # Returns
    /// The parameters on this Surface.
    ///
    /// # Cost
    /// That of [`Surface::carried`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CarriedParameters, Cylinder, Frame, Surface};
    /// use pm_numerics::Vec2;
    ///
    /// let wider = Surface::Cylinder(Cylinder::new(Frame::WORLD, 5.0));
    /// let uv = Vec2::new(1.0, 3.0);
    /// assert_eq!(wider.parameters_of(&CarriedParameters::values(uv)), uv);
    /// ```
    pub fn parameters_of(&self, carried: &CarriedParameters) -> Vec2 {
        let here = self.carried(Vec2::ZERO).ranges;
        let coordinate = |k: usize, value: f64| match (carried.ranges[k], here[k]) {
            (Some(old), Some(new)) => new.at_fraction(old.fraction_of(value)),
            (None, _) | (_, None) => value,
        };
        Vec2::new(coordinate(0, carried.uv.x), coordinate(1, carried.uv.y))
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_numerics::{Vec2, Vec3};

    use super::*;
    use crate::{Cone, Cylinder, Frame, KnotVector, NurbsSurface, Plane, Sphere, Torus};

    /// A bilinear NURBS patch over the knots [lo, hi] in both directions, spanning the square of side 2 in the plane
    /// z = 0.
    fn patch(lo: f64, hi: f64) -> Surface {
        let knots = || Arc::new(KnotVector::new(1, vec![lo, lo, hi, hi], false).expect("clamped knots"));
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 2.0, 0.0),
        ];
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(knots(), knots(), points, Vec::new()).expect("a patch"),
        ))
    }

    #[test]
    fn the_analytic_surfaces_keep_their_values() {
        let uv = Vec2::new(0.7, -1.5);
        for surface in [
            Surface::Plane(Plane::new(Frame::WORLD)),
            Surface::Cylinder(Cylinder::new(Frame::WORLD, 2.0)),
            Surface::Cone(Cone::new(Frame::WORLD, 2.0, 0.3)),
            Surface::Sphere(Sphere::new(Frame::WORLD, 2.0)),
            Surface::Torus(Torus::new(Frame::WORLD, 5.0, 1.0)),
        ] {
            let carried = surface.carried(uv);
            assert_eq!(carried, CarriedParameters::values(uv), "{surface}");
            assert_eq!(surface.parameters_of(&carried), uv, "{surface}");
        }
    }

    #[test]
    fn a_refitted_nurbs_surface_keeps_the_share_of_its_knots() {
        let old = patch(0.0, 1.0);
        let carried = old.carried(Vec2::new(0.25, 0.5));
        assert_eq!(carried.ranges, [Some(Range::new(0.0, 1.0)), Some(Range::new(0.0, 1.0))]);
        // The same square over the knots [0, 4]: the place stays at the same point.
        let new = patch(0.0, 4.0);
        let uv = new.parameters_of(&carried);
        assert_eq!(uv, Vec2::new(1.0, 2.0));
        assert!((new.eval(uv.x, uv.y) - old.eval(0.25, 0.5)).length() < 1e-12);
    }

    #[test]
    fn a_direction_bounded_on_one_surface_only_keeps_its_value() {
        // From a NURBS patch to a plane, which has no data: the share has no second range.
        let carried = patch(0.0, 4.0).carried(Vec2::new(1.0, 3.0));
        let plane = Surface::Plane(Plane::new(Frame::WORLD));
        assert_eq!(plane.parameters_of(&carried), Vec2::new(1.0, 3.0));
        // From a plane to the patch: the values.
        let carried = plane.carried(Vec2::new(1.0, 3.0));
        assert_eq!(patch(0.0, 4.0).parameters_of(&carried), Vec2::new(1.0, 3.0));
    }
}
