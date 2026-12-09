//! The spines of sweeps: the curve along which a sweep carries a profile in place of a curve it is given, one rule for
//! every sweep ([`crate::GeometricAlgorithmsCurve::spine`], [`GeometricAlgorithmsChain::spines`]).
//!
//! The frame that carries a profile along a curve turns with its tangent, and the third and fourth derivatives of the
//! surface it sweeps need the fourth and fifth derivative of the curve in closed form
//! ([`Curve::has_higher_derivatives`]). Every curve has them but a curve on a surface, unless it runs along a straight
//! line in the parameter plane of a cylinder or a cone (a helix, a circle, a generator): its derivatives of those
//! orders would need the partial derivatives of its surface up to the fifth order, which the procedural surfaces (an
//! offset, a blend, a sweep) do not have, as each order asked of one asks a higher one of what it is built from. Such a curve is replaced by its fit in space, with the same parameter, the point and the first derivative of
//! the curve at both ends of an open range and periodic over a closed one ([`FitEnds`]). What a sweep builds along the
//! fit starts and ends as along the curve, and lies within the deviation of the fit of it between the ends.

use std::sync::Arc;

use pm_geometry::{ChainPiece, Curve, CurveChain};

use crate::GeometricAlgorithmsCurve;
use crate::create::{FitEnds, fitted_curve};
use crate::result::IntersectionError;

/// See [`crate::GeometricAlgorithmsCurve::spine`].
pub(crate) fn spine(curve: &Curve, t0: f64, t1: f64, closed: bool) -> Result<(Curve, f64), IntersectionError> {
    if curve.has_higher_derivatives() {
        return Ok((curve.clone(), 0.0));
    }
    let ends = if closed { FitEnds::Closed } else { FitEnds::Held };
    let (fit, deviation) = fitted_curve(curve, t0, t1, ends)?;
    Ok((Curve::Nurbs(Arc::new(fit)), deviation))
}

/// The extension of the geometric algorithms on [`CurveChain`]: the chain as a sweep carries something along it.
pub trait GeometricAlgorithmsChain {
    /// The chain with every piece the spine of a sweep over its range ([`GeometricAlgorithmsCurve::spine`]), in the
    /// same order and direction of travel and with the same ranges: what a sweep along the chain carries its profile
    /// along, for every sweep (of a profile, of a control cage). A piece whose curve is its own spine stays as it is; a
    /// curve on a surface without its higher derivatives in closed form becomes its fit with its ends held, or a
    /// periodic fit where it is the lone piece of a closed chain. The joints of the chain, decided by the points and the
    /// tangents of the pieces there, are those of the chain given.
    ///
    /// # Returns
    /// The chain of spines.
    ///
    /// # Errors
    /// The position in the chain of the first piece whose fit does not reach its accuracy.
    ///
    /// # Cost
    /// A clone of every curve (a pointer for a NURBS curve and a curve on a surface); per piece that is fitted, the fit
    /// of [`GeometricAlgorithmsCurve::spine`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // A line is its own spine: the chain stays as it is.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let chain = CurveChain::new(vec![ChainPiece::new(line, 0.0, 2.0, false)], false);
    /// assert_eq!(chain.spines().expect("a line"), chain);
    /// ```
    fn spines(&self) -> Result<CurveChain, usize>;
}

impl GeometricAlgorithmsChain for CurveChain {
    fn spines(&self) -> Result<CurveChain, usize> {
        let pieces = self.pieces();
        let lone = self.is_closed() && pieces.len() == 1;
        let spines = pieces
            .iter()
            .enumerate()
            .map(|(k, p)| {
                let (curve, _) = p.curve.spine(p.t0, p.t1, lone).map_err(|_| k)?;
                Ok(ChainPiece::new(curve, p.t0, p.t1, p.reversed))
            })
            .collect::<Result<Vec<ChainPiece>, usize>>()?;
        Ok(CurveChain::new(spines, self.is_closed()))
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;
    use std::sync::Arc;

    use pm_geometry::{
        Circle, CurveEval, Cylinder, ExtrusionSurface, Frame, JointKind, Line, Line2, NurbsCurve, OffsetSurface,
        PCurve, Surface, SurfaceCurve,
    };
    use pm_numerics::{FIT_ACCURACY, LINEAR_RESOLUTION, Vec2, Vec3};

    use super::*;

    /// The frame at the origin with z up.
    fn ground() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    /// The offset by 0.5 of the circle of radius 2 about z extruded along z: a procedural surface, the cylinder of
    /// radius 2.5, parametrized by the angle and the height.
    fn offset_cylinder() -> Surface {
        let base = Surface::Extrusion(Arc::new(ExtrusionSurface::new(
            Curve::Circle(Circle::new(ground(), 2.0)),
            Vec3::Z,
        )));
        Surface::Offset(Arc::new(
            OffsetSurface::on(base, 0.5).expect("an extrusion of a circle carries an offset"),
        ))
    }

    /// The curve on `surface` along the line from `from` in the direction `direction` of its parameter plane.
    fn along(surface: Surface, from: Vec2, direction: Vec2) -> Curve {
        Curve::Surface(Arc::new(SurfaceCurve::new(
            surface,
            PCurve::Line2(Line2::new(from, direction)),
        )))
    }

    #[test]
    fn a_curve_with_its_higher_derivatives_is_its_own_spine() {
        // A line, a rational quarter circle and a helix on a cylinder: the spine is the curve, at no deviation.
        let knots = pm_geometry::KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let points = vec![Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y];
        let rational = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0]).expect("regular"),
        ));
        let helix = along(
            Surface::Cylinder(Cylinder::new(ground(), 2.5)),
            Vec2::ZERO,
            Vec2::new(1.0, 0.4),
        );
        for curve in [Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), rational, helix] {
            let (spine, deviation) = curve.spine(0.0, 1.0, false).expect("its own spine");
            assert_eq!((spine, deviation), (curve.clone(), 0.0), "{curve}");
        }
    }

    #[test]
    fn a_curve_on_a_procedural_surface_has_its_fit_with_held_ends_as_its_spine() {
        // The helix on the offset cylinder, which has no fourth derivative in closed form: the spine against the exact
        // helix on a cylinder of the same radius, within the accuracy of the fit, exact in its ends and tangents.
        let on_offset = along(offset_cylinder(), Vec2::ZERO, Vec2::new(1.0, 0.4));
        let exact = along(
            Surface::Cylinder(Cylinder::new(ground(), 2.5)),
            Vec2::ZERO,
            Vec2::new(1.0, 0.4),
        );
        assert!(!on_offset.has_higher_derivatives());
        let (t0, t1) = (0.3, 2.9);
        let (spine, deviation) = on_offset.spine(t0, t1, false).expect("a smooth curve");
        assert!(matches!(spine, Curve::Nurbs(_)) && spine.has_higher_derivatives());
        assert!(deviation <= FIT_ACCURACY, "{deviation}");
        for t in [t0, t1] {
            assert!(spine.eval(t).dist(on_offset.eval(t)) < 1e-12, "at {t}");
            assert!(spine.derivative(t).dist(on_offset.derivative(t)) < 1e-12, "at {t}");
        }
        for k in 0..=40 {
            let t = t0 + (t1 - t0) * f64::from(k) / 40.0;
            assert!(spine.eval(t).dist(exact.eval(t)) < 2.0 * FIT_ACCURACY, "at {t}");
        }
    }

    #[test]
    fn a_closed_curve_on_a_procedural_surface_has_a_periodic_spine() {
        // The circle at the height 1 around the offset cylinder: periodic over its turn, within the accuracy.
        let ring = along(offset_cylinder(), Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0));
        let (spine, deviation) = ring.spine(0.0, TAU, true).expect("a smooth curve");
        let Curve::Nurbs(n) = &spine else {
            panic!("a fit is a NURBS curve, got {spine}")
        };
        assert_eq!(n.knots().period(), Some(TAU));
        assert!(deviation <= FIT_ACCURACY, "{deviation}");
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::Z, Vec3::Z, Vec3::X).expect("not parallel"),
            2.5,
        ));
        for k in 0..=40 {
            let t = TAU * f64::from(k) / 40.0;
            assert!(spine.eval(t).dist(circle.eval(t)) < 2.0 * FIT_ACCURACY, "at {t}");
        }
    }

    #[test]
    fn the_spines_of_a_chain_keep_its_pieces_and_its_joints() {
        // A line tangent to a helix on the offset cylinder and on to a line again: the helix becomes its fit, the
        // lines stay, and the joints stay smooth, as the fit starts and ends with the tangents of the helix.
        let helix = along(offset_cylinder(), Vec2::ZERO, Vec2::new(1.0, 0.4));
        let (t0, t1) = (0.0, 2.0);
        let line_to = |t: f64, back: bool| {
            let tangent = helix.derivative(t).normalized().expect("a regular curve");
            let origin = if back { helix.eval(t) - tangent } else { helix.eval(t) };
            ChainPiece::new(Curve::Line(Line::new(origin, tangent)), 0.0, 1.0, false)
        };
        let chain = CurveChain::new(
            vec![
                line_to(t0, true),
                ChainPiece::new(helix.clone(), t0, t1, false),
                line_to(t1, false),
            ],
            false,
        );
        let spines = chain.spines().expect("a smooth curve");
        assert_eq!(spines.pieces().len(), 3);
        assert_eq!(spines.pieces()[0], chain.pieces()[0]);
        assert_eq!(spines.pieces()[2], chain.pieces()[2]);
        assert!(matches!(spines.pieces()[1].curve, Curve::Nurbs(_)));
        assert_eq!(
            (spines.pieces()[1].t0, spines.pieces()[1].t1),
            (chain.pieces()[1].t0, chain.pieces()[1].t1)
        );
        for joint in 1..3 {
            assert_eq!(chain.joint(joint, LINEAR_RESOLUTION), JointKind::Tangent);
            assert_eq!(spines.joint(joint, LINEAR_RESOLUTION), JointKind::Tangent);
        }
        // The parameter of the chain runs at the speeds of the pieces at their ends, which the fit keeps.
        let ((a0, a1), (b0, b1)) = (spines.range(), chain.range());
        assert!(
            (a0 - b0).abs() < 1e-12 && (a1 - b1).abs() < 1e-12,
            "{a0}, {a1} against {b0}, {b1}"
        );
    }
}
