//! The conic sections of a blend surface as a strip.
//!
//! A blend surface holds a conic of a constant weight ω as S(u, v) = M(u) + a(v) X(u) + b(v) Y(u) with quintic pieces
//! M, X, Y ([`crate::SectionProfile::Conic`]). Its numerator and denominator are quadratics of v, so the same Surface is
//! a rational net, quintic along u and quadratic across, whose weights do not change along u. As a net it can close in
//! a pole, where its supports touch.

use std::sync::Arc;

use super::{CurvatureStrip, SpringOrder};
use crate::blend_surface::{BlendSurface, SectionProfile};
use crate::pieces::{Coefficients, Pieces};
use crate::{DomainLimit, KnotVector, NurbsCurve2, NurbsSurface, SectionPoint, SectionRejection};
use pm_numerics::{Transform, Vec2, Vec3, equal_exact};

/// The control of a conic across v for the two arguments of the blossom at `a` and `b`: the factors of X and Y in
/// M + α X + β Y, and the weight.
///
/// The denominator is D(v) = 1 + (ω − 1)(1 − v²) / 2, the numerator D M + v X + ω (1 − v²) / 2 · Y; the blossom of v² is
/// a · b, that of v the mean of both.
fn control(weight: f64, a: f64, b: f64) -> [f64; 3] {
    let bulge = (1.0 - a * b) / 2.0;
    let lower = 1.0 + (weight - 1.0) * bulge;
    [(a + b) / (2.0 * lower), weight * bulge / lower, lower]
}

impl CurvatureStrip {
    /// The band of a conic section on the blend surface `surface`, over all of its data: the same Surface to the
    /// rounding, with the same parameters, the springs at v = −1 and +1.
    ///
    /// # Parameters
    /// - `surface` holds the conic sections.
    /// - `centres` is the path of the centre of the ball over the same interval.
    ///
    /// # Returns
    /// A strip that meets its supports with the normal ([`SpringOrder::Normal`]), without motion bounds, its open sides
    /// ending with the data.
    ///
    /// # Preconditions
    /// The profile of `surface` is a conic, its Edge is open and it is not placed.
    ///
    /// # Errors
    /// [`SectionRejection::Interpolation`] where the net or a spring is not regular.
    ///
    /// # Cost
    /// O(n) for n pieces of the fit, and the proof that the net is regular.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{BlendSurface, CurvatureStrip, Pieces, SurfaceEval};
    /// # fn strip(surface: &BlendSurface, centres: Pieces<pm_numerics::Vec3>) {
    /// let strip = CurvatureStrip::of_conic(surface, centres).unwrap();
    /// let u = surface.range().0;
    /// assert!(strip.net.eval(u, 0.5).dist(surface.eval(u, 0.5)) < pm_numerics::CORRECTOR_TARGET);
    /// # }
    /// ```
    pub fn of_conic(surface: &BlendSurface, centres: Pieces<Vec3>) -> Result<Self, SectionRejection> {
        let SectionProfile::Conic { weight, .. } = surface.profile() else {
            panic!("a conic section, got {:?}", surface.profile());
        };
        assert!(
            !surface.is_closed() && *surface.placement() == Transform::IDENTITY,
            "an open blend surface in the space of its definition"
        );
        let (lo, hi) = surface.profile().place_range().expect("a conic ends at its reach");
        let mut breaks = Vec::new();
        let mut pieces: Vec<Coefficients<SectionPoint>> = Vec::new();
        for chunk in surface.data().chunks() {
            let spline = chunk.spline();
            // Consecutive chunks share the break between them.
            breaks.pop();
            breaks.extend_from_slice(spline.breaks());
            pieces.extend((0..spline.coefficients().len()).map(|i| spline.bezier(i)));
        }
        assert!(
            equal_exact(
                &centres.range(),
                &(breaks[0], breaks[breaks.len() - 1]),
                "the interval of the data, copied from them"
            ),
            "the centres run over the data of the surface"
        );
        let interpolation = SectionRejection::Interpolation;
        let along = Arc::new(KnotVector::c2_quintics(&breaks, false).map_err(interpolation)?);
        let across = Arc::new(KnotVector::new(2, vec![lo, lo, lo, hi, hi, hi], false).map_err(interpolation)?);
        let controls = [(lo, lo), (lo, hi), (hi, hi)].map(|(a, b)| control(weight, a, b));
        let columns = controls.map(|[x, y, _]| {
            let column: Vec<Coefficients<Vec3>> = pieces
                .iter()
                .map(|piece| piece.map(|p| p.centre + p.x * x + p.y * y))
                .collect();
            crate::NurbsCurve::c2_quintic_controls(&breaks, &column, None).map(|(_, points)| points)
        });
        let [a, b, c] = columns;
        let (a, b, c) = (
            a.map_err(interpolation)?,
            b.map_err(interpolation)?,
            c.map_err(interpolation)?,
        );
        let points = (0..along.count()).flat_map(|i| [a[i], b[i], c[i]]).collect();
        let weights = controls.map(|[.., w]| w).repeat(along.count());
        let net = NurbsSurface::new(along, across, points, weights).map_err(interpolation)?;
        let data = net.knot_range();
        let net = net.limited_to_data(data);
        let spring = |of: fn(&SectionPoint) -> Vec2| {
            let path: Vec<Coefficients<Vec2>> = pieces.iter().map(|piece| piece.each_ref().map(of)).collect();
            let curve = NurbsCurve2::from_c2_quintics(&breaks, &path, None).map_err(interpolation)?;
            let curve = curve.bounded([DomainLimit::EndOfData; 2]);
            Ok::<_, SectionRejection>(Arc::new(curve.on_knots(net.u_knots())))
        };
        Ok(Self {
            springs: [spring(|p| p.left)?, spring(|p| p.right)?],
            net: Arc::new(net),
            order: SpringOrder::Normal,
            centres: Arc::new(centres),
            motion: None,
            contacts: Arc::default(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pm_numerics::CORRECTOR_TARGET;

    #[test]
    fn the_controls_of_a_conic_give_its_factors_and_its_denominator() {
        for weight in [0.25, 1.0, 4.0] {
            let controls = [(-1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)].map(|(a, b)| control(weight, a, b));
            for v in [-1.0, -0.4, 0.0, 0.7, 1.0] {
                let s = (v + 1.0) / 2.0;
                let bernstein = [(1.0 - s) * (1.0 - s), 2.0 * s * (1.0 - s), s * s];
                let sum = |of: &dyn Fn(&[f64; 3]) -> f64| -> f64 {
                    controls.iter().zip(bernstein).map(|(c, b)| b * of(c)).sum()
                };
                let lower = 1.0 + (weight - 1.0) * (1.0 - v * v) / 2.0;
                for (value, expected) in [
                    (sum(&|c| c[2]), lower),
                    (sum(&|c| c[2] * c[0]), v),
                    (sum(&|c| c[2] * c[1]), weight * (1.0 - v * v) / 2.0),
                ] {
                    assert!(
                        (value - expected).abs() < CORRECTOR_TARGET,
                        "{weight} at {v}: {value} for {expected}"
                    );
                }
            }
        }
    }
}
