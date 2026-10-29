//! A curve on a surface: the curve that a curve in the parameter plane of a surface describes, surface(pcurve(t)). It
//! lies exactly on its surface.
//!
//! Where a curve on a surface folds to an analytic curve (a line in the parameter plane of a plane is a line), the
//! geometric algorithms fold it when they create it; what remains are curves without such an image, e.g. a side of an
//! intersection curve carried onto a plane to be intersected there.

use std::fmt;
use std::hash::Hasher;
use std::sync::Arc;

use pm_numerics::{BitHash, Box3, SolveError, Transform, Vec2, Vec3};

use crate::curve::Curve;
use crate::derivatives::CurveDerivatives;
use crate::domain::CurveDomain;
use crate::eval::{CurveEval, PCurveEval, SurfaceEval};
use crate::normal_cone::NormalCone;
use crate::pcurve::PCurve;
use crate::span_parts::{part_at, part_bound};
use crate::surface::Surface;

/// The curve surface(pcurve(t)).
///
/// Invariant: the curve in the parameter plane lies in the domain of the surface wherever it is evaluated (unrolled on
/// a periodic surface). Established by the creator, who passes it to [`SurfaceCurve::new`].
///
/// # Cost
/// The surface and the curve in the parameter plane, both cheap to clone.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceCurve {
    surface: Surface,
    pcurve: PCurve,
}

impl SurfaceCurve {
    /// The curve `pcurve` describes on `surface`.
    ///
    /// # Preconditions
    /// `pcurve` lies in the domain of `surface` over the range in which the curve is used.
    pub fn new(surface: Surface, pcurve: PCurve) -> SurfaceCurve {
        SurfaceCurve { surface, pcurve }
    }

    /// The surface.
    pub fn surface(&self) -> &Surface {
        &self.surface
    }

    /// The curve in the parameter plane of the surface.
    pub fn pcurve(&self) -> &PCurve {
        &self.pcurve
    }

    /// How many spans of the surface the box of the curve in the parameter plane over [s0, s1] meets, the larger
    /// number of u and v: into so many equal parts a span of the curve is divided. A plane has a single span, so its
    /// curves need no box (the curves of the parameter planes carried onto a plane to be intersected there).
    fn parts(&self, s0: f64, s1: f64) -> usize {
        if let Surface::Plane(_) = self.surface {
            return 1;
        }
        let (us, vs) = self.surface.spans(self.pcurve.bounding_box(s0, s1));
        us.len().max(vs.len()).saturating_sub(1).max(1)
    }
}

impl CurveEval for SurfaceCurve {
    fn eval(&self, t: f64) -> Vec3 {
        let uv = self.pcurve.eval(t);
        self.surface.eval(uv.x, uv.y)
    }

    /// The chain rule up to the order 3: C′ = S_u u′ + S_v v′; C″ = S_uu u′² + 2 S_uv u′ v′ + S_vv v′² + S_u u″ +
    /// S_v v″; C‴ = S_uuu u′³ + 3 S_uuv u′² v′ + 3 S_uvv u′ v′² + S_vvv v′³ + 3 (S_uu u′ u″ + S_uv (u′ v″ + u″ v′) +
    /// S_vv v′ v″) + S_u u‴ + S_v v‴.
    fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        let c = self.pcurve.derivatives(t, order);
        let uv = c.at(0);
        let s = self.surface.derivatives(uv.x, uv.y, order);
        let mut d = CurveDerivatives::new(order);
        d.set(0, s.at(0, 0));
        let at = |k: usize| if k <= order { c.at(k) } else { Vec2::ZERO };
        let (d1, d2, d3) = (at(1), at(2), at(3));
        let (u1, v1, u2, v2, u3, v3) = (d1.x, d1.y, d2.x, d2.y, d3.x, d3.y);
        if order >= 1 {
            d.set(1, s.at(1, 0) * u1 + s.at(0, 1) * v1);
        }
        if order >= 2 {
            d.set(
                2,
                s.at(2, 0) * (u1 * u1)
                    + s.at(1, 1) * (2.0 * u1 * v1)
                    + s.at(0, 2) * (v1 * v1)
                    + s.at(1, 0) * u2
                    + s.at(0, 1) * v2,
            );
        }
        if order >= 3 {
            d.set(
                3,
                s.at(3, 0) * (u1 * u1 * u1)
                    + s.at(2, 1) * (3.0 * u1 * u1 * v1)
                    + s.at(1, 2) * (3.0 * u1 * v1 * v1)
                    + s.at(0, 3) * (v1 * v1 * v1)
                    + (s.at(2, 0) * (u1 * u2) + s.at(1, 1) * (u1 * v2 + u2 * v1) + s.at(0, 2) * (v1 * v2)) * 3.0
                    + s.at(1, 0) * u3
                    + s.at(0, 1) * v3,
            );
        }
        d
    }

    /// The period of the curve in the parameter plane if it is closed there; otherwise the repeat of a curve wound
    /// by whole periods of the surface ([`PCurveEval::repeat_shift`]), which closes on it: the contact curve of a blend
    /// around a closed edge, wound once along u on the blend surface. Exact: a winding that is a whole multiple of a
    /// period only up to rounding is no closure.
    fn period(&self) -> Option<f64> {
        if let Some(period) = self.pcurve.period() {
            return Some(period);
        }
        let repeat = self.pcurve.repeat()?;
        let winding = self.pcurve.repeat_shift()?;
        let (pu, pv) = self.surface.periods();
        let whole = |w: f64, period: Option<f64>| {
            w == 0.0 || period.is_some_and(|p| (w / p).round() != 0.0 && w == (w / p).round() * p)
        };
        (whole(winding.x, pu) && whole(winding.y, pv)).then_some(repeat)
    }

    /// That of the curve in the parameter plane: a wound one repeats on a periodic surface.
    fn repeat(&self) -> Option<f64> {
        self.pcurve.repeat()
    }

    /// No statement: C′ mixes the directions of the surface with those of the curve in its parameter plane, and the
    /// traits bound only the lengths of the derivatives of a surface over a region, not their directions. A curve on
    /// a surface is therefore no profile of an extrusion.
    fn tangent_cone(&self, _t0: f64, _t1: f64) -> NormalCone {
        NormalCone::all()
    }

    /// The chain rule: C′ = S_u · u′ + S_v · v′, so |C′| ≤ L_u · U + L_v · V with the bounds L_u, L_v of the surface
    /// over the box of the curve in the parameter plane and U, V those of |u′|, |v′| of that curve. A direction in
    /// which the curve does not move (U or V zero, a line along an axis) contributes nothing, also where the surface
    /// has no finite bound across it (its box has no width there). Empty where the surface or the curve in the
    /// parameter plane has no bound.
    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<f64> {
        let surface = self.surface.derivative_bounds(self.pcurve.bounding_box(t0, t1))?;
        let pcurve = self.pcurve.derivative_bound(t0, t1)?;
        Some(weighed(surface.x, pcurve.x) + weighed(surface.y, pcurve.y))
    }

    /// The domain of the curve in the parameter plane.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        self.pcurve.domain(t0, t1)
    }

    /// The box of the surface over the box of the curve in the parameter plane: conservative.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box3 {
        self.surface.bounding_box(self.pcurve.bounding_box(t0, t1))
    }

    /// The spans of the curve in the parameter plane, each divided into as many equal parts as its box there meets
    /// spans of the surface (the larger number of u and v), so that a curve that crosses many spans of a surface does
    /// not lie in one span.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        let own = self.pcurve.spans(t0, t1);
        let mut spans = vec![t0];
        for w in own.windows(2) {
            let n = self.parts(w[0], w[1]);
            spans.extend((1..=n).map(|k| part_bound(w[0], w[1], n, k)));
        }
        spans
    }

    /// The part of the span of the curve in the parameter plane that holds t, as [`CurveEval::spans`] divides it; a
    /// span without bounds is not divided.
    fn span_at(&self, t: f64) -> (f64, f64) {
        let (s0, s1) = self.pcurve.span_at(t);
        if !s0.is_finite() || !s1.is_finite() {
            return (s0, s1);
        }
        part_at(s0, s1, self.parts(s0, s1), t)
    }

    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        self.quadrature_length(t0, t1)
    }

    /// The same curve in the parameter plane on the transformed surface.
    fn transformed(&self, t: &Transform) -> Curve {
        Curve::Surface(Arc::new(SurfaceCurve {
            surface: self.surface.transformed(t),
            pcurve: self.pcurve.clone(),
        }))
    }
}

/// The bound `surface` of a partial derivative of the surface weighed by the bound `pcurve` of the rate of its
/// parameter: their product, 0 if either is 0 (a direction the curve does not move in adds nothing, also against an
/// infinite bound, where the product would be NaN).
fn weighed(surface: f64, pcurve: f64) -> f64 {
    if surface == 0.0 || pcurve == 0.0 {
        0.0
    } else {
        surface * pcurve
    }
}

impl BitHash for SurfaceCurve {
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.surface.bit_hash(state);
        self.pcurve.bit_hash(state);
    }
}

impl fmt::Display for SurfaceCurve {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} on {}", self.pcurve, self.surface)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;
    use crate::test_support::{
        check_curve_bounds, check_curve_derivative_bound, check_curve_derivatives, check_curve_transform, motion,
    };
    use crate::{Circle2, Cylinder, Frame, Frame2, Line2, Plane, Sphere};

    fn helix() -> SurfaceCurve {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.6, 0.8)));
        SurfaceCurve::new(Surface::Cylinder(Cylinder::new(frame, 2.0)), line)
    }

    #[test]
    fn a_line_on_a_cylinder_is_a_helix() {
        let h = helix();
        let p = h.eval(5.0);
        let local = Vec3::new(p.x - 1.0, p.y - 2.0, p.z - 3.0);
        assert!((local.x * local.x + local.y * local.y - 4.0).abs() < 1e-12);
        assert!((local.z - 4.0).abs() < 1e-12, "v = 0.8 · 5");
        for t in [0.0, 1.3, 7.0] {
            check_curve_derivatives(&h, t);
        }
        check_curve_bounds(&h, 0.0, 9.0);
        check_curve_transform(&h, &motion(), 2.5);
    }

    #[test]
    fn a_curve_wound_by_whole_periods_of_its_surface_is_closed_on_it() {
        // An oblique plane section of a cylinder, u = rate·t: once around (rate 1) and twice (rate 2) it closes on the
        // cylinder after 2π; half around (rate 0.5) it winds by π, no period of the cylinder, and does not close.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let on = |surface: &Surface, rate: f64| {
            let wave = PCurve::Sinusoid2(crate::Sinusoid2::new(Vec2::new(0.3, 1.0), rate, 0.5, -0.2));
            SurfaceCurve::new(surface.clone(), wave)
        };
        for rate in [1.0, 2.0, -1.0] {
            let c = on(&cylinder, rate);
            assert_eq!(c.period(), Some(TAU), "wound {rate} times");
            assert_eq!(c.repeat(), Some(TAU));
            for t in [0.0, 1.3, 4.0] {
                assert!(c.eval(t + TAU).dist(c.eval(t)) < 1e-12, "closed at {t}");
            }
        }
        let half = on(&cylinder, 0.5);
        assert_eq!(half.period(), None);
        assert_eq!(half.repeat(), Some(TAU));
        let plane = Surface::Plane(Plane::new(frame));
        assert_eq!(
            on(&plane, 1.0).period(),
            None,
            "a plane has no period to close a winding"
        );
        let ring = SurfaceCurve::new(
            cylinder.clone(),
            PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, 1.0), Vec2::X, Vec2::Y), 0.5)),
        );
        assert_eq!(ring.period(), Some(TAU), "closed in the parameter plane");
        assert_eq!(helix().period(), None, "a line does not repeat");
    }

    #[test]
    fn a_circle_on_a_sphere_has_its_derivatives_by_the_chain_rule() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::Z).expect("not parallel");
        let around = Frame2::new(Vec2::new(0.4, 0.2), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let c = SurfaceCurve::new(
            Surface::Sphere(Sphere::new(frame, 3.0)),
            PCurve::Circle2(Circle2::new(around, 0.5)),
        );
        for t in [0.1, 2.0, 4.5] {
            check_curve_derivatives(&c, t);
        }
        assert_eq!(c.period(), Some(TAU));
        check_curve_bounds(&c, 0.0, TAU);
    }

    #[test]
    fn the_spans_of_the_curve_are_divided_by_those_of_the_surface() {
        // The line of a helix is one span; over a whole turn it meets the four spans of the cylinder in u.
        let h = helix();
        let turn = TAU / 0.6;
        let spans = h.spans(0.0, turn);
        assert_eq!(spans.len(), 1 + 4, "{spans:?}");
        assert_eq!((spans[0], spans[4]), (0.0, turn));
        let (s0, s1) = h.span_at(1.0);
        assert_eq!(
            (s0, s1),
            (f64::NEG_INFINITY, f64::INFINITY),
            "a span without bounds is not divided"
        );
    }

    #[test]
    fn on_a_plane_the_spans_are_those_of_the_curve_in_the_parameter_plane() {
        // A plane has one span over every region: the shortcut gives the spans the division by the surface gives.
        let plane = Plane::new(Frame::new(Vec3::new(1.0, 0.0, 2.0), Vec3::Y, Vec3::Z).expect("not parallel"));
        let around = Frame2::new(Vec2::new(30.0, -4.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let pcurve = PCurve::Circle2(Circle2::new(around, 50.0));
        let c = SurfaceCurve::new(Surface::Plane(plane), pcurve.clone());
        for (t0, t1) in [(0.0, TAU), (-1.0, 2.5)] {
            assert_eq!(c.spans(t0, t1), pcurve.spans(t0, t1));
            let (us, vs) = plane.spans(pcurve.bounding_box(t0, t1));
            assert_eq!((us.len(), vs.len()), (2, 2));
        }
        assert_eq!(c.span_at(1.0), pcurve.span_at(1.0));
    }

    #[test]
    fn the_derivative_bound_is_the_chain_rule_over_the_bounds_of_surface_and_curve() {
        // On the cylinder of radius 2, u′ = 0.6 and v′ = 0.8: the bound 2 · 0.6 + 1 · 0.8 against the speed
        // √(1.2² + 0.8²). S_u and S_v are perpendicular there, so the sum of their terms is at most √2 times the speed.
        let h = helix();
        let bound = check_curve_derivative_bound(&h, -1.0, 4.0, std::f64::consts::SQRT_2);
        assert!((bound - 2.0).abs() < 1e-15, "{bound}");
    }

    #[test]
    fn a_line_along_u_needs_no_bound_of_the_surface_across_it() {
        // A bilinear NURBS patch: its box over a line of constant v has no width in v, where the patches carry no
        // derivative (∞); the line does not move in v, so only S_u = (2, 0, 1) counts.
        let k = std::sync::Arc::new(crate::KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(2.0, 0.0, 1.0),
            Vec3::new(2.0, 1.0, 1.0),
        ];
        let patch = crate::NurbsSurface::new(k.clone(), k, points, Vec::new()).expect("a regular patch");
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.5), Vec2::new(1.0, 0.0)));
        let surface = Surface::Nurbs(Arc::new(patch));
        assert_eq!(
            surface.derivative_bounds(line.bounding_box(0.2, 0.8)).map(|b| b.y),
            Some(f64::INFINITY)
        );
        let on = SurfaceCurve::new(surface, line);
        let bound = check_curve_derivative_bound(&on, 0.2, 0.8, 1.0 + 1e-12);
        assert!((bound - pm_numerics::sqrt(5.0)).abs() < 1e-14, "{bound}");
    }
}
